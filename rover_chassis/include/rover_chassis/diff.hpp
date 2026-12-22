#ifndef ROVER_CHASSIS_DIFF_HPP_
#define ROVER_CHASSIS_DIFF_HPP_

#include "rover_chassis/types.hpp"

namespace rover_chassis {

struct DiffLimits {
  double max_linear_velocity;
  double max_linear_acceleration;
  double max_angular_velocity;
  double max_angular_acceleration;
  double max_wheel_velocity;
  double steering_tolerance;
};

// Drive modes match the working rover skid-steer mux:
// 0 normal mix, 1 pivot about the left side, 2 pivot about the right side.
enum class DriveMode : unsigned char { Normal = 0, PivotLeft = 1, PivotRight = 2 };

// Skid steer. Every steering joint is held at zero. Both left wheels share
// one speed and both right wheels share the other.
class DiffDrive {
 public:
  static bool side_speeds(double linear_x, double angular_z, const Geometry& geometry, DriveMode mode,
                          double* left, double* right);
  static bool wheel_speeds(double linear_x, double angular_z, const Geometry& geometry, Wheels* speeds);
  static bool wheel_speeds(double linear_x, double angular_z, const Geometry& geometry, DriveMode mode,
                           Wheels* speeds);
  static bool limit(double linear_x, double angular_z, const Geometry& geometry, double max_wheel_speed,
                    DriveMode mode, double* limited_linear, double* limited_angular);

  bool configure(const Geometry& geometry, const DiffLimits& limits);
  bool command(double linear, double angular, DriveMode mode, const Wheels* measured, double dt,
               ChassisCommand* out);
  void stop();

 private:
  Geometry geometry_{};
  DiffLimits limits_{};
  double linear_x_{0.0};
  double angular_z_{0.0};
  bool ready_{false};
};

}  // namespace rover_chassis

#endif
