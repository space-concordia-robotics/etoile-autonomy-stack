#ifndef HELPERS_TYPES_HPP_
#define HELPERS_TYPES_HPP_

#include <array>
#include <cstddef>

// Shared chassis vocabulary. Wheel order is front_left, front_right,
// rear_left, rear_right. Speeds are rad/s, positive when the wheel rolls
// forward. Steering is rad, positive to the left. Joint-axis signs are not
// applied here.

namespace helpers {

constexpr std::size_t kWheelCount = 4;
constexpr std::size_t kFrontLeft = 0;
constexpr std::size_t kFrontRight = 1;
constexpr std::size_t kRearLeft = 2;
constexpr std::size_t kRearRight = 3;
constexpr double kPi = 3.14159265358979323846;

using Wheels = std::array<double, kWheelCount>;

struct Geometry {
  double wheelbase;
  double track_width;
  double rear_axle_x;
  double wheel_radius;
};

struct ChassisCommand {
  Wheels speeds;
  Wheels steering;
};

}  // namespace helpers

#endif
