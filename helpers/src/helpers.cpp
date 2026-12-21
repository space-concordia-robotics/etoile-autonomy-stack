#include "helpers/helpers.hpp"

#include <cmath>

namespace helpers {

bool finite(double value) {
  return std::isfinite(value);
}

bool finite_pair(double a, double b) {
  return finite(a) && finite(b);
}

bool finite_wheels(const Wheels& speeds, const Wheels& steering) {
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!finite(speeds[i]) || !finite(steering[i])) {
      return false;
    }
  }
  return true;
}

bool geometry_ok(const Geometry& geometry) {
  if (!finite(geometry.wheelbase) || !(geometry.wheelbase > 0.0)) {
    return false;
  }
  if (!finite(geometry.track_width) || !(geometry.track_width > 0.0)) {
    return false;
  }
  if (!finite(geometry.wheel_radius) || !(geometry.wheel_radius > 0.0)) {
    return false;
  }
  return finite(geometry.rear_axle_x);
}

bool peak_speed(const Wheels& speeds, double* peak) {
  if (peak == nullptr) {
    return false;
  }
  double highest = 0.0;
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!finite(speeds[i])) {
      return false;
    }
    const double magnitude = std::abs(speeds[i]);
    if (magnitude > highest) {
      highest = magnitude;
    }
  }
  *peak = highest;
  return true;
}

bool clamp_symmetric(double value, double limit, double* out) {
  if (out == nullptr || !finite(value) || !finite(limit) || limit < 0.0) {
    return false;
  }
  if (value > limit) {
    *out = limit;
  } else if (value < -limit) {
    *out = -limit;
  } else {
    *out = value;
  }
  return true;
}

bool unit_interval(double value, double* out) {
  if (out == nullptr || !finite(value)) {
    return false;
  }
  if (value > 1.0) {
    *out = 1.0;
  } else if (value < 0.0) {
    *out = 0.0;
  } else {
    *out = value;
  }
  return true;
}

bool slew(double current, double target, double max_rate, double dt, double* out) {
  if (out == nullptr || !finite_pair(current, target) || !finite(max_rate) || !finite(dt) ||
      max_rate < 0.0) {
    return false;
  }
  if (dt <= 0.0 || max_rate == 0.0) {
    *out = current;
    return true;
  }
  const double step = max_rate * dt;
  if (target > current + step) {
    *out = current + step;
  } else if (target < current - step) {
    *out = current - step;
  } else {
    *out = target;
  }
  return true;
}

bool slew_wheels(const Wheels& current, const Wheels& target, double max_rate, double dt, Wheels* out) {
  if (out == nullptr) {
    return false;
  }
  Wheels next{};
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    if (!slew(current[i], target[i], max_rate, dt, &next[i])) {
      return false;
    }
  }
  *out = next;
  return true;
}

double rad_s_from_rpm(double rpm) {
  return rpm * (2.0 * kPi / 60.0);
}

bool steering_scale(const Wheels& target, const Wheels* measured, double tolerance, double* scale) {
  if (scale == nullptr || !finite(tolerance) || tolerance < 0.0) {
    return false;
  }
  if (measured == nullptr) {
    *scale = 0.0;
    return true;
  }
  if (!(tolerance > 0.0)) {
    *scale = 1.0;
    return true;
  }
  double error = 0.0;
  for (std::size_t i = 0; i < kWheelCount; ++i) {
    const double delta = std::abs(target[i] - (*measured)[i]);
    if (!finite(delta)) {
      *scale = 0.0;
      return true;
    }
    if (delta > error) {
      error = delta;
    }
  }
  return unit_interval(2.0 - error / tolerance, scale);
}

}  // namespace helpers
