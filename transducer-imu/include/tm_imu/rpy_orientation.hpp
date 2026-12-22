#pragma once

#include <cmath>

#include <tf2/LinearMath/Quaternion.h>

namespace tm_imu {

struct Quaternion {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};
};

// Convert device roll/pitch/yaw in degrees to a ROS quaternion.
// Signs are applied before the degree-to-radian conversion.
inline bool DeviceRpyDegToQuaternion(
    double roll_deg,
    double pitch_deg,
    double yaw_deg,
    double roll_sign,
    double pitch_sign,
    double yaw_sign,
    Quaternion* out) {
    if (out == nullptr) {
        return false;
    }
    if (!std::isfinite(roll_deg) || !std::isfinite(pitch_deg) || !std::isfinite(yaw_deg)) {
        return false;
    }
    if (!std::isfinite(roll_sign) || !std::isfinite(pitch_sign) || !std::isfinite(yaw_sign)) {
        return false;
    }

    constexpr double kDegToRad = M_PI / 180.0;
    tf2::Quaternion q;
    q.setRPY(
        roll_sign * roll_deg * kDegToRad,
        pitch_sign * pitch_deg * kDegToRad,
        yaw_sign * yaw_deg * kDegToRad);
    out->w = q.w();
    out->x = q.x();
    out->y = q.y();
    out->z = q.z();
    return std::isfinite(out->w) && std::isfinite(out->x) && std::isfinite(out->y) &&
           std::isfinite(out->z);
}

}  // namespace tm_imu
