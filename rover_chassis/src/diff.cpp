#include "rover_chassis/diff.hpp"

#include "helpers/helpers.hpp"

#include <cmath>

namespace rover_chassis {
namespace {

bool limits_ok(const DiffLimits& limits) {
  if (!helpers::finite(limits.max_linear_velocity) || !(limits.max_linear_velocity > 0.0)) {
    return false;
  }
  if (!helpers::finite(limits.max_linear_acceleration) || limits.max_linear_acceleration < 0.0) {
    return false;
  }
  if (!helpers::finite(limits.max_angular_velocity) || !(limits.max_angular_velocity > 0.0)) {
    return false;
  }
  if (!helpers::finite(limits.max_angular_acceleration) ||
      limits.max_angular_acceleration < 0.0) {
    return false;
  }
  if (!helpers::finite(limits.max_wheel_velocity) || !(limits.max_wheel_velocity > 0.0)) {
    return false;
  }
  return helpers::finite(limits.steering_tolerance) && limits.steering_tolerance >= 0.0;
}

}  // namespace

bool DiffDrive::side_speeds(double linear_x, double angular_z, const Geometry& geometry, DriveMode mode,
                            double* left, double* right) {
  if (left == nullptr || right == nullptr || !helpers::geometry_ok(geometry) ||
      !helpers::finite_pair(linear_x, angular_z)) {
    return false;
  }
  const double half = 0.5 * geometry.track_width;
  if (mode == DriveMode::PivotLeft) {
    *left = 0.0;
    *right = angular_z * geometry.track_width;
    return helpers::finite_pair(*left, *right);
  }
  if (mode == DriveMode::PivotRight) {
    *left = -angular_z * geometry.track_width;
    *right = 0.0;
    return helpers::finite_pair(*left, *right);
  }
  if (mode != DriveMode::Normal) {
    return false;
  }
  *left = linear_x - angular_z * half;
  *right = linear_x + angular_z * half;
  return helpers::finite_pair(*left, *right);
}

bool DiffDrive::wheel_speeds(double linear_x, double angular_z, const Geometry& geometry,
                             Wheels* speeds) {
  return wheel_speeds(linear_x, angular_z, geometry, DriveMode::Normal, speeds);
}

bool DiffDrive::wheel_speeds(double linear_x, double angular_z, const Geometry& geometry, DriveMode mode,
                             Wheels* speeds) {
  if (speeds == nullptr) {
    return false;
  }
  double left_v = 0.0;
  double right_v = 0.0;
  if (!side_speeds(linear_x, angular_z, geometry, mode, &left_v, &right_v)) {
    return false;
  }
  const double left = left_v / geometry.wheel_radius;
  const double right = right_v / geometry.wheel_radius;
  Wheels& out = *speeds;
  out[kFrontLeft] = left;
  out[kFrontRight] = right;
  out[kRearLeft] = left;
  out[kRearRight] = right;
  return helpers::finite_pair(left, right);
}

bool DiffDrive::limit(double linear_x, double angular_z, const Geometry& geometry,
                      double max_wheel_speed, DriveMode mode, double* limited_linear,
                      double* limited_angular) {
  if (limited_linear == nullptr || limited_angular == nullptr ||
      !helpers::finite(max_wheel_speed)) {
    return false;
  }
  if (max_wheel_speed <= 0.0) {
    *limited_linear = 0.0;
    *limited_angular = 0.0;
    return true;
  }
  Wheels speeds{};
  double peak = 0.0;
  if (!wheel_speeds(linear_x, angular_z, geometry, mode, &speeds) ||
      !helpers::peak_speed(speeds, &peak)) {
    return false;
  }
  if (peak <= max_wheel_speed || peak == 0.0) {
    *limited_linear = linear_x;
    *limited_angular = angular_z;
    return true;
  }
  const double scale = max_wheel_speed / peak;
  *limited_linear = linear_x * scale;
  *limited_angular = angular_z * scale;
  return true;
}

bool DiffDrive::configure(const Geometry& geometry, const DiffLimits& limits) {
  ready_ = false;
  if (!helpers::geometry_ok(geometry) || !limits_ok(limits)) {
    return false;
  }
  geometry_ = geometry;
  limits_ = limits;
  linear_x_ = 0.0;
  angular_z_ = 0.0;
  ready_ = true;
  return true;
}

bool DiffDrive::command(double linear, double angular, DriveMode mode, const Wheels* measured, double dt,
                        ChassisCommand* out) {
  if (!ready_ || out == nullptr) {
    return false;
  }
  const Wheels straight{0.0, 0.0, 0.0, 0.0};
  double scale = 0.0;
  double capped_v = 0.0;
  double capped_w = 0.0;
  double next_linear = linear_x_;
  double next_angular = angular_z_;
  if (mode != DriveMode::Normal) {
    linear = 0.0;
  }
  if (!helpers::steering_scale(straight, measured, limits_.steering_tolerance, &scale) ||
      !helpers::clamp_symmetric(linear, limits_.max_linear_velocity, &capped_v) ||
      !helpers::clamp_symmetric(angular, limits_.max_angular_velocity, &capped_w) ||
      !limit(capped_v * scale, capped_w * scale, geometry_, limits_.max_wheel_velocity, mode, &capped_v,
             &capped_w) ||
      !helpers::slew(linear_x_, capped_v, limits_.max_linear_acceleration, dt, &next_linear) ||
      !helpers::slew(angular_z_, capped_w, limits_.max_angular_acceleration, dt, &next_angular)) {
    return false;
  }
  linear_x_ = next_linear;
  angular_z_ = next_angular;
  out->steering = straight;
  return wheel_speeds(linear_x_, angular_z_, geometry_, mode, &out->speeds);
}

void DiffDrive::stop() {
  linear_x_ = 0.0;
  angular_z_ = 0.0;
}

}  // namespace rover_chassis
