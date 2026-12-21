#ifndef HELPERS_HELPERS_HPP_
#define HELPERS_HELPERS_HPP_

#include "helpers/types.hpp"

namespace helpers {

bool finite(double value);
bool finite_pair(double a, double b);
bool finite_wheels(const Wheels& speeds, const Wheels& steering);
bool geometry_ok(const Geometry& geometry);
bool peak_speed(const Wheels& speeds, double* peak);

bool clamp_symmetric(double value, double limit, double* out);
bool unit_interval(double value, double* out);
bool slew(double current, double target, double max_rate, double dt, double* out);
bool slew_wheels(const Wheels& current, const Wheels& target, double max_rate, double dt, Wheels* out);
double rad_s_from_rpm(double rpm);

// Full scale while every joint is within tolerance of its target, zero scale
// at twice that error. A null measured pose means the joints are unknown, so
// the scale is zero and the wheels stay stopped.
bool steering_scale(const Wheels& target, const Wheels* measured, double tolerance, double* scale);

}  // namespace helpers

#endif
