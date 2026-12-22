#ifndef ROVER_CHASSIS_ODOMETRY_HPP_
#define ROVER_CHASSIS_ODOMETRY_HPP_

#include "rover_chassis/types.hpp"

namespace rover_chassis {

// Dead reckoning from the unsteered rear wheels. The reported pose is
// rover_origin, which sits ahead of the rear axle and slides sideways in a
// turn. Both active layouts leave the rear wheels unsteered.
class RearAxleOdometry {
 public:
  explicit RearAxleOdometry(const Geometry& geometry);

  static bool twist(double rear_left_speed, double rear_right_speed, const Geometry& geometry,
                    double* linear_x, double* angular_z);

  void reset();
  bool update(double rear_left_distance, double rear_right_distance);
  bool set_velocity(double rear_left_speed, double rear_right_speed);

  double x() const;
  double y() const;
  double heading() const;
  double linear_x() const;
  double angular_z() const;
  double lateral_velocity() const;

 private:
  Geometry geometry_;
  double rear_x_;
  double rear_y_;
  double heading_;
  double linear_x_;
  double angular_z_;
};

}  // namespace rover_chassis

#endif
