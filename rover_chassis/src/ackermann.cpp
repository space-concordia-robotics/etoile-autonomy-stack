#include "rover_chassis/ackermann.hpp"

#include "helpers/helpers.hpp"

#include <cmath>

namespace rover_chassis {
namespace {

constexpr double kCurvatureEpsilon = 1.0e-3;

double fold_steering(double angle) {
  const double half_pi = 0.5 * kPi;
  if (angle > half_pi) {
    return angle - kPi;
  }
  if (angle < -half_pi) {
    return angle + kPi;
  }
  return angle;
}

bool limits_ok(const AckermannLimits& limits) {
  if (!helpers::finite(limits.min_turning_radius) || !(limits.min_turning_radius > 0.0)) {
    return false;
  }
  if (!helpers::finite(limits.max_steering_angle)) {
    return false;
  }
  if (!helpers::finite(limits.max_linear_velocity) || !(limits.max_linear_velocity > 0.0)) {
    return false;
  }
  if (!helpers::finite(limits.max_linear_acceleration) || limits.max_linear_acceleration < 0.0) {
    return false;
  }
  if (!helpers::finite(limits.max_wheel_velocity) || !(limits.max_wheel_velocity > 0.0)) {
    return false;
  }
  return helpers::finite(limits.steering_tolerance) && limits.steering_tolerance >= 0.0;
}

}  // namespace

bool Ackermann::max_curvature(const Geometry& geometry, double min_turning_radius,
                              double max_steering_angle, double* curvature) {
  if (curvature == nullptr || !helpers::geometry_ok(geometry)) {
    return false;
  }
  const double half = 0.5 * geometry.track_width;
  if (!helpers::finite(min_turning_radius) || !(min_turning_radius > half)) {
    return false;
  }
  if (!helpers::finite(max_steering_angle) || !(max_steering_angle > 0.0) ||
      !(max_steering_angle < 0.5 * kPi)) {
    return false;
  }
  const double steering_bound =
      1.0 / (half + geometry.wheelbase / std::tan(max_steering_angle));
  const double radius_bound = 1.0 / min_turning_radius;
  *curvature = steering_bound < radius_bound ? steering_bound : radius_bound;
  return helpers::finite(*curvature);
}

bool Ackermann::curvature_from_twist(double linear_x, double angular_z, double previous_curvature,
                                     double max_curvature, double* curvature) {
  if (curvature == nullptr || !helpers::finite_pair(linear_x, angular_z) ||
      !helpers::finite(previous_curvature) || !helpers::finite(max_curvature) ||
      max_curvature < 0.0) {
    return false;
  }
  double requested = previous_curvature;
  if (std::abs(linear_x) > kCurvatureEpsilon) {
    requested = angular_z / linear_x;
  } else if (std::abs(angular_z) > kCurvatureEpsilon) {
    requested = std::copysign(max_curvature, angular_z);
  }
  return helpers::clamp_symmetric(requested, max_curvature, curvature);
}

bool Ackermann::steering_angles(double curvature, const Geometry& geometry, double* left,
                                double* right) {
  if (left == nullptr || right == nullptr || !helpers::geometry_ok(geometry) ||
      !helpers::finite(curvature)) {
    return false;
  }
  const double half = 0.5 * geometry.track_width;
  const double left_angle =
      fold_steering(std::atan2(curvature * geometry.wheelbase, 1.0 - curvature * half));
  const double right_angle =
      fold_steering(std::atan2(curvature * geometry.wheelbase, 1.0 + curvature * half));
  *left = left_angle;
  *right = right_angle;
  return true;
}

bool Ackermann::front_steering(double curvature, const Geometry& geometry, Wheels* steering) {
  if (steering == nullptr) {
    return false;
  }
  double left = 0.0;
  double right = 0.0;
  if (!steering_angles(curvature, geometry, &left, &right)) {
    return false;
  }
  Wheels& out = *steering;
  out[kFrontLeft] = left;
  out[kFrontRight] = right;
  out[kRearLeft] = 0.0;
  out[kRearRight] = 0.0;
  return true;
}

bool Ackermann::wheel_speeds(double linear_x, double curvature, const Geometry& geometry,
                             Wheels* speeds) {
  if (speeds == nullptr || !helpers::geometry_ok(geometry) ||
      !helpers::finite_pair(linear_x, curvature)) {
    return false;
  }
  const double half = 0.5 * geometry.track_width;
  const double scale = linear_x / geometry.wheel_radius;
  const double rear_left = 1.0 - curvature * half;
  const double rear_right = 1.0 + curvature * half;
  const double front_left =
      std::copysign(std::hypot(rear_left, curvature * geometry.wheelbase), rear_left);
  const double front_right =
      std::copysign(std::hypot(rear_right, curvature * geometry.wheelbase), rear_right);
  Wheels& out = *speeds;
  out[kFrontLeft] = scale * front_left;
  out[kFrontRight] = scale * front_right;
  out[kRearLeft] = scale * rear_left;
  out[kRearRight] = scale * rear_right;
  return true;
}

bool Ackermann::speed_limit(double curvature, const Geometry& geometry, double max_wheel_speed,
                            double* linear_limit) {
  if (linear_limit == nullptr || !helpers::finite(max_wheel_speed)) {
    return false;
  }
  if (max_wheel_speed <= 0.0) {
    *linear_limit = 0.0;
    return true;
  }
  Wheels unit{};
  double fastest = 0.0;
  if (!wheel_speeds(1.0, curvature, geometry, &unit) || !helpers::peak_speed(unit, &fastest)) {
    return false;
  }
  if (fastest == 0.0) {
    *linear_limit = 0.0;
    return true;
  }
  *linear_limit = max_wheel_speed / fastest;
  return helpers::finite(*linear_limit);
}

bool Ackermann::configure(const Geometry& geometry, const AckermannLimits& limits) {
  ready_ = false;
  if (!helpers::geometry_ok(geometry) || !limits_ok(limits)) {
    return false;
  }
  if (!max_curvature(geometry, limits.min_turning_radius, limits.max_steering_angle,
                     &max_curvature_)) {
    return false;
  }
  geometry_ = geometry;
  limits_ = limits;
  curvature_ = 0.0;
  linear_x_ = 0.0;
  ready_ = true;
  return true;
}

bool Ackermann::command(double linear, double angular, const Wheels* measured, double dt,
                        ChassisCommand* out) {
  if (!ready_ || out == nullptr) {
    return false;
  }
  double curvature = curvature_;
  if (!curvature_from_twist(linear, angular, curvature_, max_curvature_, &curvature) ||
      !front_steering(curvature, geometry_, &out->steering)) {
    return false;
  }
  double scale = 0.0;
  double target = 0.0;
  double wheel_limit = 0.0;
  if (!helpers::steering_scale(out->steering, measured, limits_.steering_tolerance, &scale) ||
      !helpers::clamp_symmetric(linear, limits_.max_linear_velocity, &target) ||
      !speed_limit(curvature, geometry_, limits_.max_wheel_velocity, &wheel_limit) ||
      !helpers::clamp_symmetric(target, wheel_limit, &target)) {
    return false;
  }
  target *= scale;
  if (!helpers::slew(linear_x_, target, limits_.max_linear_acceleration, dt, &linear_x_)) {
    return false;
  }
  curvature_ = curvature;
  return wheel_speeds(linear_x_, curvature_, geometry_, &out->speeds);
}

void Ackermann::stop() {
  linear_x_ = 0.0;
}

}  // namespace rover_chassis
