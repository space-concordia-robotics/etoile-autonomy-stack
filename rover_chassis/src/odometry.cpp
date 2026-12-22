#include "rover_chassis/odometry.hpp"

#include "helpers/helpers.hpp"

#include <cmath>

namespace rover_chassis {
namespace {

constexpr double kYawEpsilon = 1.0e-9;

}  // namespace

RearAxleOdometry::RearAxleOdometry(const Geometry& geometry)
    : geometry_(geometry), rear_x_(0.0), rear_y_(0.0), heading_(0.0), linear_x_(0.0), angular_z_(0.0) {
  reset();
}

bool RearAxleOdometry::twist(double rear_left_speed, double rear_right_speed, const Geometry& geometry,
                             double* linear_x, double* angular_z) {
  if (linear_x == nullptr || angular_z == nullptr || !helpers::geometry_ok(geometry) ||
      !helpers::finite_pair(rear_left_speed, rear_right_speed)) {
    return false;
  }
  *linear_x = 0.5 * (rear_left_speed + rear_right_speed);
  *angular_z = (rear_right_speed - rear_left_speed) / geometry.track_width;
  return helpers::finite_pair(*linear_x, *angular_z);
}

void RearAxleOdometry::reset() {
  rear_x_ = geometry_.rear_axle_x;
  rear_y_ = 0.0;
  heading_ = 0.0;
  linear_x_ = 0.0;
  angular_z_ = 0.0;
}

bool RearAxleOdometry::update(double rear_left_distance, double rear_right_distance) {
  if (!helpers::finite_pair(rear_left_distance, rear_right_distance)) {
    return false;
  }
  double distance = 0.0;
  double yaw_change = 0.0;
  if (!twist(rear_left_distance, rear_right_distance, geometry_, &distance, &yaw_change)) {
    return false;
  }
  const double heading = heading_;
  if (std::abs(yaw_change) < kYawEpsilon) {
    const double mid_heading = heading + 0.5 * yaw_change;
    rear_x_ += distance * std::cos(mid_heading);
    rear_y_ += distance * std::sin(mid_heading);
  } else {
    const double radius = distance / yaw_change;
    const double new_heading = heading + yaw_change;
    rear_x_ += radius * (std::sin(new_heading) - std::sin(heading));
    rear_y_ -= radius * (std::cos(new_heading) - std::cos(heading));
  }
  heading_ = std::atan2(std::sin(heading + yaw_change), std::cos(heading + yaw_change));
  return true;
}

bool RearAxleOdometry::set_velocity(double rear_left_speed, double rear_right_speed) {
  return twist(rear_left_speed, rear_right_speed, geometry_, &linear_x_, &angular_z_);
}

double RearAxleOdometry::x() const {
  return rear_x_ - geometry_.rear_axle_x * std::cos(heading_);
}

double RearAxleOdometry::y() const {
  return rear_y_ - geometry_.rear_axle_x * std::sin(heading_);
}

double RearAxleOdometry::heading() const { return heading_; }

double RearAxleOdometry::linear_x() const { return linear_x_; }

double RearAxleOdometry::angular_z() const { return angular_z_; }

double RearAxleOdometry::lateral_velocity() const {
  return -angular_z_ * geometry_.rear_axle_x;
}

}  // namespace rover_chassis
