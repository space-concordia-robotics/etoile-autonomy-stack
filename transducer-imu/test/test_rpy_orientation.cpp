#include "tm_imu/rpy_orientation.hpp"

#include <cmath>
#include <limits>

#include "gtest/gtest.h"

namespace {

constexpr double kTol = 1e-9;

}  // namespace

TEST(RpyOrientation, zero_rpy_is_identity) {
    tm_imu::Quaternion q;
    ASSERT_TRUE(tm_imu::DeviceRpyDegToQuaternion(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, &q));
    EXPECT_NEAR(q.w, 1.0, kTol);
    EXPECT_NEAR(q.x, 0.0, kTol);
    EXPECT_NEAR(q.y, 0.0, kTol);
    EXPECT_NEAR(q.z, 0.0, kTol);
}

TEST(RpyOrientation, roll_90_deg_matches_half_angle) {
    tm_imu::Quaternion q;
    ASSERT_TRUE(tm_imu::DeviceRpyDegToQuaternion(90.0, 0.0, 0.0, 1.0, 1.0, 1.0, &q));
    const double half = std::sqrt(0.5);
    EXPECT_NEAR(q.w, half, kTol);
    EXPECT_NEAR(q.x, half, kTol);
    EXPECT_NEAR(q.y, 0.0, kTol);
    EXPECT_NEAR(q.z, 0.0, kTol);
}

TEST(RpyOrientation, pitch_and_yaw_signs_match_negated_angles) {
    tm_imu::Quaternion from_signs;
    tm_imu::Quaternion from_negated_angles;
    ASSERT_TRUE(tm_imu::DeviceRpyDegToQuaternion(0.0, 20.0, 30.0, 1.0, -1.0, -1.0, &from_signs));
    ASSERT_TRUE(tm_imu::DeviceRpyDegToQuaternion(0.0, -20.0, -30.0, 1.0, 1.0, 1.0, &from_negated_angles));
    EXPECT_NEAR(from_signs.w, from_negated_angles.w, kTol);
    EXPECT_NEAR(from_signs.x, from_negated_angles.x, kTol);
    EXPECT_NEAR(from_signs.y, from_negated_angles.y, kTol);
    EXPECT_NEAR(from_signs.z, from_negated_angles.z, kTol);
}

TEST(RpyOrientation, rejects_non_finite_input_and_null_output) {
    tm_imu::Quaternion q;
    EXPECT_FALSE(tm_imu::DeviceRpyDegToQuaternion(
        std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 1.0, 1.0, 1.0, &q));
    EXPECT_FALSE(tm_imu::DeviceRpyDegToQuaternion(0.0, 0.0, 0.0, 1.0, 1.0, 1.0, nullptr));
}
