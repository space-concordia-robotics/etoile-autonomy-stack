#ifndef ROVER_CHASSIS_ACKERMANN_HPP_
#define ROVER_CHASSIS_ACKERMANN_HPP_

#include "rover_chassis/types.hpp"

namespace rover_chassis {

struct AckermannLimits {
  double min_turning_radius;
  double max_steering_angle;
  double max_linear_velocity;
  double max_linear_acceleration;
  double max_wheel_velocity;
  double steering_tolerance;
};

// Front-axle Ackermann. The rear wheels stay straight, so the centre of
// rotation lies on the rear-axle line. A later counter-steer layout replaces
// the rear zeros written by front_steering.
class Ackermann {
 public:
  static bool max_curvature(const Geometry& geometry, double min_turning_radius,
                            double max_steering_angle, double* curvature);
  static bool curvature_from_twist(double linear_x, double angular_z, double previous_curvature,
                                   double max_curvature, double* curvature);
  static bool steering_angles(double curvature, const Geometry& geometry, double* left, double* right);
  static bool front_steering(double curvature, const Geometry& geometry, Wheels* steering);
  static bool wheel_speeds(double linear_x, double curvature, const Geometry& geometry, Wheels* speeds);
  static bool speed_limit(double curvature, const Geometry& geometry, double max_wheel_speed,
                          double* linear_limit);

  bool configure(const Geometry& geometry, const AckermannLimits& limits);
  bool command(double linear, double angular, const Wheels* measured, double dt, ChassisCommand* out);
  void stop();

 private:
  Geometry geometry_{};
  AckermannLimits limits_{};
  double max_curvature_{0.0};
  double curvature_{0.0};
  double linear_x_{0.0};
  bool ready_{false};
};

}  // namespace rover_chassis

#endif
