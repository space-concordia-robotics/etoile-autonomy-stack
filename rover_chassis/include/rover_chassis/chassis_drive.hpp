#ifndef ROVER_CHASSIS_CHASSIS_DRIVE_HPP_
#define ROVER_CHASSIS_CHASSIS_DRIVE_HPP_

#include "rover_chassis/ackermann.hpp"
#include "rover_chassis/chassis_config.hpp"
#include "rover_chassis/diff.hpp"
#include "rover_chassis/odometry.hpp"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/u_int8.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace rover_chassis {

// ROS glue: timeout, joint feedback, and publishing. Drive math lives in
// DiffDrive and Ackermann. Parameters live in ChassisConfig. Signs live in
// JointSigns. Odometry lives in RearAxleOdometry.
class ChassisDrive : public rclcpp::Node {
 public:
  explicit ChassisDrive(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
  bool ok() const;

 private:
  bool configure_drive();
  bool create_io();
  void on_stamped(const geometry_msgs::msg::TwistStamped::SharedPtr msg);
  void on_twist_msg(const geometry_msgs::msg::Twist::SharedPtr msg);
  void accept_twist(const geometry_msgs::msg::Twist& twist);
  void on_drive_mode(const std_msgs::msg::UInt8::SharedPtr msg);
  void on_joint_states(const sensor_msgs::msg::JointState::SharedPtr msg);
  bool accept_joint_sample(const sensor_msgs::msg::JointState& msg,
                           const std::array<int, kWheelCount>& wheels,
                           const std::array<int, kWheelCount>& steering);
  bool integrate_rear(const std::vector<double>& position, const std::array<int, kWheelCount>& wheels);
  bool set_rear_speed(const sensor_msgs::msg::JointState& msg,
                      const std::array<int, kWheelCount>& wheels);
  void update();
  bool feedback_fresh(const rclcpp::Time& stamp) const;
  double command_dt(const rclcpp::Time& stamp) const;
  void request(const rclcpp::Time& stamp, double* linear, double* angular) const;
  void stop_drive(const char* reason);
  bool slew_steering(const Wheels& target, double dt);
  void write_commands(const Wheels& speeds, const Wheels& steering);
  void publish_odometry();
  void fill_odometry_pose();

  bool ok_;
  ChassisConfig config_;
  DiffDrive diff_;
  Ackermann ackermann_;
  RearAxleOdometry odometry_;
  rclcpp::Duration cmd_timeout_{0, 0};
  rclcpp::Duration joint_timeout_{0, 0};
  bool have_rear_{false};
  double rear_left_{0.0};
  double rear_right_{0.0};
  bool have_measured_{false};
  Wheels measured_{};
  Wheels last_steering_{};
  bool have_joint_stamp_{false};
  int32_t joint_sec_{0};
  uint32_t joint_nsec_{0};
  rclcpp::Time last_joint_{0, 0, RCL_ROS_TIME};
  bool have_odom_stamp_{false};
  int32_t odom_sec_{0};
  uint32_t odom_nsec_{0};
  double command_v_{0.0};
  double command_w_{0.0};
  DriveMode drive_mode_{DriveMode::Normal};
  bool have_command_{false};
  rclcpp::Time last_command_{0, 0, RCL_ROS_TIME};
  bool have_update_{false};
  rclcpp::Time last_update_{0, 0, RCL_ROS_TIME};
  std_msgs::msg::Float64MultiArray wheel_msg_;
  std_msgs::msg::Float64MultiArray steer_msg_;
  nav_msgs::msg::Odometry odom_msg_;
  geometry_msgs::msg::TransformStamped tf_msg_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steer_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::SubscriptionBase::SharedPtr cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace rover_chassis

#endif
