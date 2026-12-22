#ifndef ROVER_CHASSIS_CONFIG_HPP_
#define ROVER_CHASSIS_CONFIG_HPP_

#include "rover_chassis/ackermann.hpp"
#include "rover_chassis/diff.hpp"
#include "rover_chassis/signs.hpp"

#include <array>
#include <string>

#include "rclcpp/rclcpp.hpp"

namespace rover_chassis {

constexpr std::size_t kCovarianceRank = 6;

enum class Layout { Diff, Ackermann };

struct ChassisConfig {
  Layout layout;
  JointSigns signs;
  AckermannLimits ackermann;
  DiffLimits diff;
  double cmd_vel_timeout;
  double joint_states_timeout;
  double publish_rate;
  double max_steering_rate;
  bool use_stamped_cmd_vel;
  bool enable_odom_tf;
  std::string odom_frame_id;
  std::string base_frame_id;
  std::string wheel_command_topic;
  std::string steering_command_topic;
  std::array<std::string, kWheelCount> wheel_joints;
  std::array<std::string, kWheelCount> steering_joints;
  std::array<double, kCovarianceRank> pose_covariance;
  std::array<double, kCovarianceRank> twist_covariance;
};

void declare_chassis_parameters(rclcpp::Node& node);
bool read_chassis_parameters(rclcpp::Node& node, ChassisConfig* config);

}  // namespace rover_chassis

#endif
