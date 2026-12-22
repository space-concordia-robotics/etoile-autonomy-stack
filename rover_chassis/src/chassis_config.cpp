#include "rover_chassis/chassis_config.hpp"

#include "helpers/helpers.hpp"

#include <cmath>
#include <vector>

namespace rover_chassis {
namespace {

constexpr double kSignTolerance = 1.0e-6;

bool positive(rclcpp::Node& node, const char* name, double* out) {
  const double value = node.get_parameter(name).as_double();
  if (out == nullptr || !helpers::finite(value) || !(value > 0.0)) {
    RCLCPP_ERROR(node.get_logger(), "%s must be finite and positive", name);
    return false;
  }
  *out = value;
  return true;
}

bool non_negative(rclcpp::Node& node, const char* name, double* out) {
  const double value = node.get_parameter(name).as_double();
  if (out == nullptr || !helpers::finite(value) || value < 0.0) {
    RCLCPP_ERROR(node.get_logger(), "%s must be finite and non-negative", name);
    return false;
  }
  *out = value;
  return true;
}

bool finite_param(rclcpp::Node& node, const char* name, double* out) {
  const double value = node.get_parameter(name).as_double();
  if (out == nullptr || !helpers::finite(value)) {
    RCLCPP_ERROR(node.get_logger(), "%s must be finite", name);
    return false;
  }
  *out = value;
  return true;
}

bool read_names(rclcpp::Node& node, const char* name, std::array<std::string, kWheelCount>* out) {
  const std::vector<std::string> values = node.get_parameter(name).as_string_array();
  if (out == nullptr || values.size() != kWheelCount) {
    RCLCPP_ERROR(node.get_logger(), "%s needs four entries", name);
    return false;
  }
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (values[i].empty()) {
      RCLCPP_ERROR(node.get_logger(), "%s entries must be non-empty", name);
      return false;
    }
    (*out)[i] = values[i];
  }
  return true;
}

bool read_sign(rclcpp::Node& node, const char* name, double* out) {
  if (out == nullptr) {
    return false;
  }
  const double value = node.get_parameter(name).as_double();
  if (!helpers::finite(value) || std::abs(std::abs(value) - 1.0) > kSignTolerance) {
    RCLCPP_ERROR(node.get_logger(), "%s must be 1 or -1", name);
    return false;
  }
  *out = value < 0.0 ? -1.0 : 1.0;
  return true;
}

bool read_covariance(rclcpp::Node& node, const char* name, std::array<double, kCovarianceRank>* out) {
  const std::vector<double> values = node.get_parameter(name).as_double_array();
  if (out == nullptr || values.size() != kCovarianceRank) {
    RCLCPP_ERROR(node.get_logger(), "%s needs 6 diagonal entries", name);
    return false;
  }
  for (std::size_t i = 0; i < kCovarianceRank; ++i) {
    if (!helpers::finite(values[i]) || values[i] < 0.0) {
      RCLCPP_ERROR(node.get_logger(), "%s entries must be finite and non-negative", name);
      return false;
    }
    (*out)[i] = values[i];
  }
  return true;
}

bool read_layout(rclcpp::Node& node, Layout* layout) {
  if (layout == nullptr) {
    return false;
  }
  const std::string value = node.get_parameter("layout").as_string();
  if (value == "diff") {
    *layout = Layout::Diff;
    return true;
  }
  if (value == "ackermann") {
    *layout = Layout::Ackermann;
    return true;
  }
  RCLCPP_ERROR(node.get_logger(), "layout must be diff or ackermann");
  return false;
}

bool read_limits(rclcpp::Node& node, ChassisConfig* config) {
  double min_radius = 0.0;
  double max_steer = 0.0;
  if (!positive(node, "min_turning_radius", &min_radius) ||
      !finite_param(node, "max_steering_angle", &max_steer) ||
      !positive(node, "max_linear_velocity", &config->ackermann.max_linear_velocity) ||
      !non_negative(node, "max_linear_acceleration", &config->ackermann.max_linear_acceleration) ||
      !positive(node, "max_angular_velocity", &config->diff.max_angular_velocity) ||
      !non_negative(node, "max_angular_acceleration", &config->diff.max_angular_acceleration) ||
      !positive(node, "max_wheel_velocity", &config->ackermann.max_wheel_velocity) ||
      !non_negative(node, "steering_tolerance", &config->ackermann.steering_tolerance)) {
    return false;
  }
  double steering_rpm = 0.0;
  if (!positive(node, "max_steering_rpm", &steering_rpm)) {
    return false;
  }
  config->max_steering_rate = helpers::rad_s_from_rpm(steering_rpm);
  if (!helpers::finite(config->max_steering_rate) || !(config->max_steering_rate > 0.0)) {
    RCLCPP_ERROR(node.get_logger(), "max_steering_rpm produced an invalid steering rate");
    return false;
  }
  config->ackermann.min_turning_radius = min_radius;
  config->ackermann.max_steering_angle = max_steer;
  config->diff.max_linear_velocity = config->ackermann.max_linear_velocity;
  config->diff.max_linear_acceleration = config->ackermann.max_linear_acceleration;
  config->diff.max_wheel_velocity = config->ackermann.max_wheel_velocity;
  config->diff.steering_tolerance = config->ackermann.steering_tolerance;
  return true;
}

bool read_signs(rclcpp::Node& node, JointSigns* signs) {
  if (signs == nullptr) {
    return false;
  }
  return read_sign(node, "signs.front_left_wheel", &signs->wheel[kFrontLeft]) &&
         read_sign(node, "signs.front_right_wheel", &signs->wheel[kFrontRight]) &&
         read_sign(node, "signs.back_left_wheel", &signs->wheel[kRearLeft]) &&
         read_sign(node, "signs.back_right_wheel", &signs->wheel[kRearRight]) &&
         read_sign(node, "signs.front_left_steering", &signs->steering[kFrontLeft]) &&
         read_sign(node, "signs.front_right_steering", &signs->steering[kFrontRight]) &&
         read_sign(node, "signs.back_left_steering", &signs->steering[kRearLeft]) &&
         read_sign(node, "signs.back_right_steering", &signs->steering[kRearRight]);
}

bool read_topics(rclcpp::Node& node, ChassisConfig* config) {
  config->wheel_command_topic = node.get_parameter("wheel_command_topic").as_string();
  config->steering_command_topic = node.get_parameter("steering_command_topic").as_string();
  config->odom_frame_id = node.get_parameter("odom_frame_id").as_string();
  config->base_frame_id = node.get_parameter("base_frame_id").as_string();
  if (config->wheel_command_topic.empty() || config->steering_command_topic.empty() ||
      config->odom_frame_id.empty() || config->base_frame_id.empty()) {
    RCLCPP_ERROR(node.get_logger(), "topics and frame ids must be non-empty");
    return false;
  }
  return true;
}

}  // namespace

void declare_chassis_parameters(rclcpp::Node& node) {
  node.declare_parameter<std::string>("layout", "ackermann");
  node.declare_parameter<double>("signs.front_left_wheel", -1.0);
  node.declare_parameter<double>("signs.front_right_wheel", 1.0);
  node.declare_parameter<double>("signs.back_left_wheel", -1.0);
  node.declare_parameter<double>("signs.back_right_wheel", 1.0);
  node.declare_parameter<double>("signs.front_left_steering", 1.0);
  node.declare_parameter<double>("signs.front_right_steering", 1.0);
  node.declare_parameter<double>("signs.back_left_steering", 1.0);
  node.declare_parameter<double>("signs.back_right_steering", 1.0);
  node.declare_parameter<double>("min_turning_radius", 2.0);
  node.declare_parameter<double>("max_steering_angle", 1.5);
  node.declare_parameter<double>("max_linear_velocity", 1.0);
  node.declare_parameter<double>("max_linear_acceleration", 0.75);
  node.declare_parameter<double>("max_angular_velocity", 1.0);
  node.declare_parameter<double>("max_angular_acceleration", 1.0);
  // 160 rpm at the wheel after the 64:1 drive gearbox.
  node.declare_parameter<double>("max_wheel_velocity", helpers::rad_s_from_rpm(160.0));
  node.declare_parameter<double>("max_steering_rpm", 9.0);
  node.declare_parameter<double>("steering_tolerance", 0.70);
  node.declare_parameter<double>("cmd_vel_timeout", 0.5);
  node.declare_parameter<double>("joint_states_timeout", 0.5);
  node.declare_parameter<bool>("use_stamped_cmd_vel", true);
  node.declare_parameter<double>("publish_rate", 50.0);
  node.declare_parameter<std::string>("odom_frame_id", "odom");
  node.declare_parameter<std::string>("base_frame_id", "rover_origin");
  node.declare_parameter<bool>("enable_odom_tf", true);
  node.declare_parameter<std::vector<std::string>>(
      "wheel_joints", std::vector<std::string>{"front_left_wheel_joint", "front_right_wheel_joint",
                                               "back_left_wheel_joint", "back_right_wheel_joint"});
  node.declare_parameter<std::vector<std::string>>(
      "steering_joints",
      std::vector<std::string>{"front_left_steering_joint", "front_right_steering_joint",
                               "back_left_steering_joint", "back_right_steering_joint"});
  node.declare_parameter<std::string>("wheel_command_topic", "/wheel_velocity_controller/commands");
  node.declare_parameter<std::string>("steering_command_topic", "/steering_hold_controller/commands");
  node.declare_parameter<std::vector<double>>(
      "pose_covariance_diagonal", std::vector<double>{0.001, 0.001, 0.001, 0.001, 0.001, 0.01});
  node.declare_parameter<std::vector<double>>(
      "twist_covariance_diagonal", std::vector<double>{0.001, 0.001, 0.001, 0.001, 0.001, 0.01});
}

bool read_chassis_parameters(rclcpp::Node& node, ChassisConfig* config) {
  if (config == nullptr) {
    return false;
  }
  if (!read_layout(node, &config->layout) || !read_limits(node, config) ||
      !positive(node, "cmd_vel_timeout", &config->cmd_vel_timeout) ||
      !positive(node, "joint_states_timeout", &config->joint_states_timeout) ||
      !positive(node, "publish_rate", &config->publish_rate)) {
    return false;
  }
  config->use_stamped_cmd_vel = node.get_parameter("use_stamped_cmd_vel").as_bool();
  config->enable_odom_tf = node.get_parameter("enable_odom_tf").as_bool();
  return read_topics(node, config) && read_names(node, "wheel_joints", &config->wheel_joints) &&
         read_names(node, "steering_joints", &config->steering_joints) &&
         read_signs(node, &config->signs) &&
         read_covariance(node, "pose_covariance_diagonal", &config->pose_covariance) &&
         read_covariance(node, "twist_covariance_diagonal", &config->twist_covariance);
}

}  // namespace rover_chassis
