#include "rover_chassis/chassis_drive.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace {

constexpr int kWaitLimit = 80;

class ChassisDriveTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }

  static void TearDownTestSuite() { rclcpp::shutdown(); }

  void start(const std::vector<rclcpp::Parameter>& extra) {
    rclcpp::NodeOptions options;
    std::vector<rclcpp::Parameter> parameters{
        rclcpp::Parameter("layout", "ackermann"),
        rclcpp::Parameter("use_stamped_cmd_vel", true),
        rclcpp::Parameter("publish_rate", 50.0),
        rclcpp::Parameter("cmd_vel_timeout", 0.5),
        rclcpp::Parameter("joint_states_timeout", 1.0),
        rclcpp::Parameter("wheel_command_topic", wheel_topic_),
        rclcpp::Parameter("steering_command_topic", steer_topic_),
        rclcpp::Parameter("enable_odom_tf", false),
    };
    for (std::size_t i = 0; i < extra.size() && i < 8; ++i) {
      parameters.push_back(extra[i]);
    }
    options.parameter_overrides(parameters);
    drive_ = std::make_shared<rover_chassis::ChassisDrive>(options);
    ASSERT_TRUE(drive_->ok());
    helper_ = std::make_shared<rclcpp::Node>("chassis_drive_test_helper");
    wheel_sub_ = helper_->create_subscription<std_msgs::msg::Float64MultiArray>(
        wheel_topic_, 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          if (msg == nullptr) {
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          last_wheels_ = *msg;
          have_wheels_ = true;
        });
    steer_sub_ = helper_->create_subscription<std_msgs::msg::Float64MultiArray>(
        steer_topic_, 10, [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          if (msg == nullptr) {
            return;
          }
          std::lock_guard<std::mutex> lock(mutex_);
          last_steer_ = *msg;
          have_steer_ = true;
        });
    cmd_pub_ = helper_->create_publisher<geometry_msgs::msg::TwistStamped>("/chassis_drive/cmd_vel", 10);
    joint_pub_ = helper_->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
    executor_.add_node(drive_);
    executor_.add_node(helper_);
    spinning_ = true;
    spinner_ = std::thread([this]() { spin_until_stopped(); });
  }

  void TearDown() override {
    spinning_ = false;
    if (spinner_.joinable()) {
      spinner_.join();
    }
    if (drive_ != nullptr) {
      executor_.remove_node(drive_);
    }
    if (helper_ != nullptr) {
      executor_.remove_node(helper_);
    }
    drive_.reset();
    helper_.reset();
  }

  void spin_until_stopped() {
    for (int i = 0; spinning_ && i < 100000; ++i) {
      executor_.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  bool wait_for_commands() {
    for (int i = 0; i < kWaitLimit; ++i) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (have_wheels_ && have_steer_) {
          return true;
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
  }

  sensor_msgs::msg::JointState aligned_joints(double front_left_steer) const {
    sensor_msgs::msg::JointState msg;
    msg.name = {"front_left_wheel_joint", "front_right_wheel_joint", "back_left_wheel_joint",
                "back_right_wheel_joint", "front_left_steering_joint", "front_right_steering_joint",
                "back_left_steering_joint", "back_right_steering_joint"};
    msg.position = {0.0, 0.0, 0.0, 0.0, front_left_steer, 0.0, 0.0, 0.0};
    msg.velocity = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    return msg;
  }

  sensor_msgs::msg::JointState feedback_from_last_steer() {
    sensor_msgs::msg::JointState msg = aligned_joints(0.0);
    std::lock_guard<std::mutex> lock(mutex_);
    if (have_steer_ && last_steer_.data.size() == 4) {
      msg.position[4] = last_steer_.data[0];
      msg.position[5] = last_steer_.data[1];
      msg.position[6] = last_steer_.data[2];
      msg.position[7] = last_steer_.data[3];
    }
    return msg;
  }

  std::string wheel_topic_{"/chassis_drive_test/wheel_commands"};
  std::string steer_topic_{"/chassis_drive_test/steer_commands"};
  std::shared_ptr<rover_chassis::ChassisDrive> drive_;
  std::shared_ptr<rclcpp::Node> helper_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr steer_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_pub_;
  std::mutex mutex_;
  std_msgs::msg::Float64MultiArray last_wheels_;
  std_msgs::msg::Float64MultiArray last_steer_;
  bool have_wheels_{false};
  bool have_steer_{false};
  std::atomic<bool> spinning_{false};
  std::thread spinner_;
};

}  // namespace

TEST_F(ChassisDriveTest, unknown_steering_keeps_wheel_commands_at_zero) {
  start({});
  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 0.4;
  cmd_pub_->publish(cmd);
  ASSERT_TRUE(wait_for_commands());
  std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_EQ(last_wheels_.data.size(), 4u);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(last_wheels_.data[i], 0.0, 1e-9);
  }
}

TEST_F(ChassisDriveTest, flipped_steering_sign_is_applied_to_command_and_feedback) {
  start({rclcpp::Parameter("signs.front_left_steering", -1.0)});
  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 0.4;
  cmd.twist.angular.z = 0.1;
  for (int i = 0; i < 20 && i < kWaitLimit; ++i) {
    cmd_pub_->publish(cmd);
    joint_pub_->publish(aligned_joints(0.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(wait_for_commands());
  double commanded_left = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ASSERT_EQ(last_steer_.data.size(), 4u);
    commanded_left = last_steer_.data[0];
  }
  EXPECT_GT(std::abs(commanded_left), 0.0);
  for (int i = 0; i < 25 && i < kWaitLimit; ++i) {
    cmd_pub_->publish(cmd);
    joint_pub_->publish(feedback_from_last_steer());
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_EQ(last_wheels_.data.size(), 4u);
  EXPECT_LT(last_wheels_.data[0], 0.0);
  EXPECT_GT(std::abs(last_wheels_.data[1]), 0.05);
}

TEST_F(ChassisDriveTest, stale_joint_states_stop_the_wheels) {
  start({rclcpp::Parameter("joint_states_timeout", 0.2)});
  geometry_msgs::msg::TwistStamped cmd;
  cmd.twist.linear.x = 0.4;
  for (int i = 0; i < 25 && i < kWaitLimit; ++i) {
    cmd_pub_->publish(cmd);
    joint_pub_->publish(aligned_joints(0.0));
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ASSERT_TRUE(wait_for_commands());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ASSERT_EQ(last_wheels_.data.size(), 4u);
    EXPECT_GT(std::abs(last_wheels_.data[1]), 0.05);
  }
  for (int i = 0; i < 30 && i < kWaitLimit; ++i) {
    cmd_pub_->publish(cmd);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_EQ(last_wheels_.data.size(), 4u);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_NEAR(last_wheels_.data[i], 0.0, 1e-6);
  }
}

TEST_F(ChassisDriveTest, invalid_joint_states_are_ignored) {
  start({});
  sensor_msgs::msg::JointState bad;
  bad.name = {"front_left_wheel_joint"};
  bad.position = {0.0};
  joint_pub_->publish(bad);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_TRUE(drive_->ok());
}
