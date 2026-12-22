#include "rover_chassis/chassis_drive.hpp"

#include "rover_chassis/geometry.hpp"
#include "rover_chassis/signs.hpp"
#include "helpers/helpers.hpp"

#include <chrono>
#include <cmath>
#include <cstdint>

namespace rover_chassis {
namespace {

constexpr std::size_t kMaxJointNames = 64;
constexpr double kLateralWarn = 1.0e-3;
constexpr double kMaxCommandDt = 1.0;
constexpr int kLogThrottleMs = 2000;

const Wheels kZeroWheels{0.0, 0.0, 0.0, 0.0};

bool find_joints(const std::vector<std::string>& names, const std::array<std::string, kWheelCount>& wanted,
                 std::array<int, kWheelCount>* index_out) {
  if (index_out == nullptr || names.size() > kMaxJointNames) {
    return false;
  }
  std::array<int, kWheelCount>& found = *index_out;
  for (std::size_t slot = 0; slot < kWheelCount; ++slot) {
    found[slot] = -1;
  }
  const std::size_t count = names.size();
  for (std::size_t index = 0; index < kMaxJointNames; ++index) {
    if (index >= count) {
      break;
    }
    for (std::size_t slot = 0; slot < kWheelCount; ++slot) {
      if (names[index] == wanted[slot]) {
        found[slot] = static_cast<int>(index);
      }
    }
  }
  for (std::size_t slot = 0; slot < kWheelCount; ++slot) {
    if (found[slot] < 0) {
      return false;
    }
  }
  return true;
}

}  // namespace

ChassisDrive::ChassisDrive(const rclcpp::NodeOptions& options)
    : rclcpp::Node("chassis_drive", options),
      ok_(false),
      odometry_(kRoverGeometry),
      last_steering_(kZeroWheels) {
  declare_chassis_parameters(*this);
  if (!read_chassis_parameters(*this, &config_)) {
    return;
  }
  cmd_timeout_ = rclcpp::Duration::from_seconds(config_.cmd_vel_timeout);
  joint_timeout_ = rclcpp::Duration::from_seconds(config_.joint_states_timeout);
  if (!configure_drive()) {
    return;
  }
  wheel_msg_.data.assign(kWheelCount, 0.0);
  steer_msg_.data.assign(kWheelCount, 0.0);
  odom_msg_.header.frame_id = config_.odom_frame_id;
  odom_msg_.child_frame_id = config_.base_frame_id;
  tf_msg_.header.frame_id = config_.odom_frame_id;
  tf_msg_.child_frame_id = config_.base_frame_id;
  if (!create_io()) {
    return;
  }
  ok_ = true;
  RCLCPP_INFO(get_logger(), "Chassis drive ready: layout %s, odometry %s -> %s",
              config_.layout == Layout::Diff ? "diff" : "ackermann", config_.odom_frame_id.c_str(),
              config_.base_frame_id.c_str());
}

bool ChassisDrive::ok() const { return ok_; }

bool ChassisDrive::configure_drive() {
  if (config_.layout == Layout::Diff) {
    if (!diff_.configure(kRoverGeometry, config_.diff)) {
      RCLCPP_ERROR(get_logger(), "diff drive limits are outside the chassis range");
      return false;
    }
    return true;
  }
  if (!ackermann_.configure(kRoverGeometry, config_.ackermann)) {
    RCLCPP_ERROR(get_logger(), "turning radius or steering angle is outside the chassis limit");
    return false;
  }
  return true;
}

bool ChassisDrive::create_io() {
  wheel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(config_.wheel_command_topic, 10);
  steer_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(config_.steering_command_topic, 10);
  odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odom", 10);
  if (!wheel_pub_ || !steer_pub_ || !odom_pub_) {
    RCLCPP_ERROR(get_logger(), "failed to create chassis publishers");
    return false;
  }
  if (config_.enable_odom_tf) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  }
  if (config_.use_stamped_cmd_vel) {
    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "~/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
          on_stamped(msg);
        });
  } else {
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "~/cmd_vel", 10, [this](const geometry_msgs::msg::Twist::SharedPtr msg) { on_twist_msg(msg); });
  }
  mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "~/drive_mode", 10, [this](const std_msgs::msg::UInt8::SharedPtr msg) { on_drive_mode(msg); });
  joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "/joint_states", 10,
      [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_states(msg); });
  timer_ = create_timer(std::chrono::duration<double>(1.0 / config_.publish_rate), [this]() { update(); });
  if (!cmd_sub_ || !mode_sub_ || !joint_sub_ || !timer_) {
    RCLCPP_ERROR(get_logger(), "failed to create chassis subscriptions");
    return false;
  }
  return true;
}

void ChassisDrive::on_stamped(const geometry_msgs::msg::TwistStamped::SharedPtr msg) {
  if (msg == nullptr) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring empty cmd_vel");
    return;
  }
  accept_twist(msg->twist);
}

void ChassisDrive::on_twist_msg(const geometry_msgs::msg::Twist::SharedPtr msg) {
  if (msg == nullptr) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring empty cmd_vel");
    return;
  }
  accept_twist(*msg);
}

void ChassisDrive::accept_twist(const geometry_msgs::msg::Twist& twist) {
  const double linear = twist.linear.x;
  const double lateral = twist.linear.y;
  const double angular = twist.angular.z;
  if (!helpers::finite(linear) || !helpers::finite(lateral) ||
      !helpers::finite(angular)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring non-finite cmd_vel");
    return;
  }
  if (std::abs(lateral) > kLateralWarn) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "linear.y is not used by this layout");
  }
  command_v_ = linear;
  command_w_ = angular;
  last_command_ = now();
  have_command_ = true;
}

void ChassisDrive::on_drive_mode(const std_msgs::msg::UInt8::SharedPtr msg) {
  if (msg == nullptr) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring empty drive_mode");
    return;
  }
  if (msg->data > static_cast<uint8_t>(DriveMode::PivotRight)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring unknown drive_mode");
    return;
  }
  drive_mode_ = static_cast<DriveMode>(msg->data);
}

void ChassisDrive::on_joint_states(const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (msg == nullptr || msg->name.empty() || msg->name.size() > kMaxJointNames ||
      msg->position.size() != msg->name.size()) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Ignoring invalid joint_states");
    return;
  }
  std::array<int, kWheelCount> wheels{};
  std::array<int, kWheelCount> steering{};
  if (!find_joints(msg->name, config_.wheel_joints, &wheels) ||
      !find_joints(msg->name, config_.steering_joints, &steering)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "joint_states is missing a chassis joint");
    return;
  }
  if (!accept_joint_sample(*msg, wheels, steering)) {
    return;
  }
  have_measured_ = true;
  last_joint_ = now();
  joint_sec_ = msg->header.stamp.sec;
  joint_nsec_ = msg->header.stamp.nanosec;
  have_joint_stamp_ = true;
}

bool ChassisDrive::accept_joint_sample(const sensor_msgs::msg::JointState& msg,
                                       const std::array<int, kWheelCount>& wheels,
                                       const std::array<int, kWheelCount>& steering) {
  Wheels joint_steering{};
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    joint_steering[i] = msg.position[static_cast<std::size_t>(steering[i])];
  }
  Wheels body_steering{};
  if (!apply_signs(joint_steering, config_.signs.steering, &body_steering)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "Ignoring non-finite steering measurement");
    return false;
  }
  if (!integrate_rear(msg.position, wheels)) {
    return false;
  }
  if (!set_rear_speed(msg, wheels)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "joint_states velocity is missing or non-finite");
  }
  measured_ = body_steering;
  return true;
}

bool ChassisDrive::integrate_rear(const std::vector<double>& position,
                                  const std::array<int, kWheelCount>& wheels) {
  const double left =
      config_.signs.wheel[kRearLeft] * position[static_cast<std::size_t>(wheels[kRearLeft])];
  const double right =
      config_.signs.wheel[kRearRight] * position[static_cast<std::size_t>(wheels[kRearRight])];
  if (!helpers::finite_pair(left, right)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "Ignoring non-finite rear-wheel position");
    return false;
  }
  if (have_rear_) {
    const double radius = kRoverGeometry.wheel_radius;
    if (!odometry_.update((left - rear_left_) * radius, (right - rear_right_) * radius)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Odometry update failed");
      return false;
    }
  }
  rear_left_ = left;
  rear_right_ = right;
  have_rear_ = true;
  return true;
}

bool ChassisDrive::set_rear_speed(const sensor_msgs::msg::JointState& msg,
                                  const std::array<int, kWheelCount>& wheels) {
  if (msg.velocity.size() != msg.name.size()) {
    return false;
  }
  const double radius = kRoverGeometry.wheel_radius;
  const double left =
      config_.signs.wheel[kRearLeft] * msg.velocity[static_cast<std::size_t>(wheels[kRearLeft])] * radius;
  const double right = config_.signs.wheel[kRearRight] *
                       msg.velocity[static_cast<std::size_t>(wheels[kRearRight])] * radius;
  return odometry_.set_velocity(left, right);
}

void ChassisDrive::update() {
  const rclcpp::Time stamp = now();
  const double dt = command_dt(stamp);
  last_update_ = stamp;
  have_update_ = true;
  if (have_measured_ && !feedback_fresh(stamp)) {
    stop_drive("joint_states timeout");
    publish_odometry();
    return;
  }
  double linear = 0.0;
  double angular = 0.0;
  request(stamp, &linear, &angular);
  ChassisCommand command{kZeroWheels, kZeroWheels};
  const Wheels* measured = have_measured_ ? &measured_ : nullptr;
  bool solved = false;
  if (config_.layout == Layout::Diff) {
    solved = diff_.command(linear, angular, drive_mode_, measured, dt, &command);
  } else {
    solved = ackermann_.command(linear, angular, measured, dt, &command);
  }
  if (!solved || !helpers::finite_wheels(command.speeds, command.steering)) {
    stop_drive("chassis command failed");
    publish_odometry();
    return;
  }
  if (!slew_steering(command.steering, dt)) {
    stop_drive("steering slew failed");
    publish_odometry();
    return;
  }
  write_commands(command.speeds, last_steering_);
  publish_odometry();
}

bool ChassisDrive::slew_steering(const Wheels& target, double dt) {
  Wheels next{};
  if (!helpers::slew_wheels(last_steering_, target, config_.max_steering_rate, dt, &next)) {
    return false;
  }
  last_steering_ = next;
  return helpers::finite_wheels(kZeroWheels, last_steering_);
}

bool ChassisDrive::feedback_fresh(const rclcpp::Time& stamp) const {
  if (!have_measured_) {
    return false;
  }
  return (stamp - last_joint_) <= joint_timeout_;
}

double ChassisDrive::command_dt(const rclcpp::Time& stamp) const {
  if (!have_update_) {
    return 0.0;
  }
  const double dt = (stamp - last_update_).seconds();
  if (dt <= 0.0 || dt > kMaxCommandDt) {
    return 0.0;
  }
  return dt;
}

void ChassisDrive::request(const rclcpp::Time& stamp, double* linear, double* angular) const {
  if (linear == nullptr || angular == nullptr) {
    return;
  }
  if (!have_command_ || (stamp - last_command_) > cmd_timeout_) {
    *linear = 0.0;
    *angular = 0.0;
    return;
  }
  *linear = command_v_;
  *angular = command_w_;
}

void ChassisDrive::stop_drive(const char* reason) {
  if (reason != nullptr) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "%s; stopping", reason);
  }
  diff_.stop();
  ackermann_.stop();
  write_commands(kZeroWheels, last_steering_);
}

void ChassisDrive::write_commands(const Wheels& speeds, const Wheels& steering) {
  if (wheel_msg_.data.size() != kWheelCount || steer_msg_.data.size() != kWheelCount) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                          "chassis command buffers have the wrong size");
    return;
  }
  Wheels joint_speeds{};
  Wheels joint_steering{};
  if (!apply_signs(speeds, config_.signs.wheel, &joint_speeds) ||
      !apply_signs(steering, config_.signs.steering, &joint_steering)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                          "failed to apply chassis joint signs");
    return;
  }
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    wheel_msg_.data[i] = joint_speeds[i];
    steer_msg_.data[i] = joint_steering[i];
  }
  wheel_pub_->publish(wheel_msg_);
  steer_pub_->publish(steer_msg_);
}

void ChassisDrive::publish_odometry() {
  if (!have_joint_stamp_) {
    return;
  }
  if (have_odom_stamp_ && joint_sec_ == odom_sec_ && joint_nsec_ == odom_nsec_) {
    return;
  }
  odom_sec_ = joint_sec_;
  odom_nsec_ = joint_nsec_;
  have_odom_stamp_ = true;
  odom_msg_.header.stamp.sec = joint_sec_;
  odom_msg_.header.stamp.nanosec = joint_nsec_;
  fill_odometry_pose();
  odom_pub_->publish(odom_msg_);
  if (tf_broadcaster_ == nullptr) {
    return;
  }
  tf_msg_.header.stamp = odom_msg_.header.stamp;
  tf_msg_.transform.translation.x = odom_msg_.pose.pose.position.x;
  tf_msg_.transform.translation.y = odom_msg_.pose.pose.position.y;
  tf_msg_.transform.translation.z = 0.0;
  tf_msg_.transform.rotation = odom_msg_.pose.pose.orientation;
  tf_broadcaster_->sendTransform(tf_msg_);
}

void ChassisDrive::fill_odometry_pose() {
  const double half_yaw = 0.5 * odometry_.heading();
  odom_msg_.pose.pose.position.x = odometry_.x();
  odom_msg_.pose.pose.position.y = odometry_.y();
  odom_msg_.pose.pose.position.z = 0.0;
  odom_msg_.pose.pose.orientation.x = 0.0;
  odom_msg_.pose.pose.orientation.y = 0.0;
  odom_msg_.pose.pose.orientation.z = std::sin(half_yaw);
  odom_msg_.pose.pose.orientation.w = std::cos(half_yaw);
  odom_msg_.twist.twist.linear.x = odometry_.linear_x();
  odom_msg_.twist.twist.linear.y = odometry_.lateral_velocity();
  odom_msg_.twist.twist.linear.z = 0.0;
  odom_msg_.twist.twist.angular.x = 0.0;
  odom_msg_.twist.twist.angular.y = 0.0;
  odom_msg_.twist.twist.angular.z = odometry_.angular_z();
  for (std::size_t i = 0; i < kCovarianceRank; ++i) {
    odom_msg_.pose.covariance[7 * i] = config_.pose_covariance[i];
    odom_msg_.twist.covariance[7 * i] = config_.twist_covariance[i];
  }
}

}  // namespace rover_chassis
