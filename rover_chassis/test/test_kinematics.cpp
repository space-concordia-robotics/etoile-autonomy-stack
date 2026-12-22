#include "rover_chassis/ackermann.hpp"
#include "rover_chassis/diff.hpp"
#include "rover_chassis/geometry.hpp"
#include "rover_chassis/odometry.hpp"
#include "rover_chassis/signs.hpp"
#include "helpers/helpers.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "gtest/gtest.h"

namespace {

constexpr rover_chassis::Geometry kGeometry = rover_chassis::kRoverGeometry;

double half_track() { return 0.5 * kGeometry.track_width; }

rover_chassis::Wheels speeds_of(double linear_x, double curvature) {
  rover_chassis::Wheels speeds{};
  EXPECT_TRUE(rover_chassis::Ackermann::wheel_speeds(linear_x, curvature, kGeometry, &speeds));
  return speeds;
}

}  // namespace

TEST(Kinematics, straight_line_has_no_steering_and_equal_wheel_speeds) {
  double left = 1.0;
  double right = 1.0;
  ASSERT_TRUE(rover_chassis::Ackermann::steering_angles(0.0, kGeometry, &left, &right));
  EXPECT_DOUBLE_EQ(left, 0.0);
  EXPECT_DOUBLE_EQ(right, 0.0);
  const rover_chassis::Wheels speeds = speeds_of(1.0, 0.0);
  const double expected = 1.0 / kGeometry.wheel_radius;
  for (std::size_t i = 0; i < rover_chassis::kWheelCount; ++i) {
    EXPECT_NEAR(speeds[i], expected, 1e-12);
  }
}

TEST(Kinematics, front_layout_holds_the_rear_axle_straight) {
  rover_chassis::Wheels steering{};
  ASSERT_TRUE(rover_chassis::Ackermann::front_steering(0.4, kGeometry, &steering));
  EXPECT_DOUBLE_EQ(steering[rover_chassis::kRearLeft], 0.0);
  EXPECT_DOUBLE_EQ(steering[rover_chassis::kRearRight], 0.0);
  double left = 0.0;
  double right = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::steering_angles(0.4, kGeometry, &left, &right));
  EXPECT_NEAR(steering[rover_chassis::kFrontLeft], left, 1e-12);
  EXPECT_NEAR(steering[rover_chassis::kFrontRight], right, 1e-12);
}

TEST(Kinematics, front_wheels_point_perpendicular_to_the_rear_axle_centre) {
  const double radii[] = {2.0, -2.0, 5.0, -0.9};
  for (std::size_t i = 0; i < 4; ++i) {
    const double radius = radii[i];
    double left = 0.0;
    double right = 0.0;
    ASSERT_TRUE(rover_chassis::Ackermann::steering_angles(1.0 / radius, kGeometry, &left, &right));
    EXPECT_NEAR(std::tan(left), kGeometry.wheelbase / (radius - half_track()), 1e-9);
    EXPECT_NEAR(std::tan(right), kGeometry.wheelbase / (radius + half_track()), 1e-9);
    const double inner = radius > 0.0 ? left : right;
    const double outer = radius > 0.0 ? right : left;
    EXPECT_GT(std::abs(inner), std::abs(outer));
  }
}

TEST(Kinematics, every_wheel_rolls_without_slip) {
  const double cases[][2] = {{1.0, 2.0}, {0.6, -3.0}, {-0.5, 2.5}, {-0.8, -1.2}};
  const double front_x = kGeometry.rear_axle_x + kGeometry.wheelbase;
  const double x_pos[] = {front_x, front_x, kGeometry.rear_axle_x, kGeometry.rear_axle_x};
  const double y_pos[] = {half_track(), -half_track(), half_track(), -half_track()};
  for (std::size_t c = 0; c < 4; ++c) {
    const double linear_x = cases[c][0];
    const double radius = cases[c][1];
    const double curvature = 1.0 / radius;
    const double angular_z = linear_x * curvature;
    double left = 0.0;
    double right = 0.0;
    ASSERT_TRUE(rover_chassis::Ackermann::steering_angles(curvature, kGeometry, &left, &right));
    const double headings[] = {left, right, 0.0, 0.0};
    const rover_chassis::Wheels speeds = speeds_of(linear_x, curvature);
    for (std::size_t i = 0; i < rover_chassis::kWheelCount; ++i) {
      const double vx = linear_x - angular_z * y_pos[i];
      const double vy = angular_z * (x_pos[i] - kGeometry.rear_axle_x);
      const double rolling = vx * std::cos(headings[i]) + vy * std::sin(headings[i]);
      const double lateral = -vx * std::sin(headings[i]) + vy * std::cos(headings[i]);
      EXPECT_NEAR(lateral, 0.0, 1e-12);
      EXPECT_NEAR(speeds[i] * kGeometry.wheel_radius, rolling, 1e-9);
    }
  }
}

TEST(Kinematics, curvature_follows_the_command_and_clamps) {
  double curvature = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(1.0, 0.25, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, 0.25, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(-1.0, 0.25, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, -0.25, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(0.5, 2.0, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, 0.5, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(0.5, -2.0, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, -0.5, 1e-12);
}

TEST(Kinematics, rotation_in_place_pre_steers_and_zero_holds) {
  double curvature = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(0.0, 0.3, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, 0.5, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(0.0, -0.3, 0.0, 0.5, &curvature));
  EXPECT_NEAR(curvature, -0.5, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::curvature_from_twist(0.0, 0.0, 0.2, 0.5, &curvature));
  EXPECT_NEAR(curvature, 0.2, 1e-12);
}

TEST(Kinematics, max_curvature_respects_radius_and_steering_limit) {
  double curvature = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::max_curvature(kGeometry, 2.0, 1.5, &curvature));
  EXPECT_NEAR(curvature, 0.5, 1e-12);
  ASSERT_TRUE(rover_chassis::Ackermann::max_curvature(kGeometry, 0.6, 30.0 * rover_chassis::kPi / 180.0,
                                                      &curvature));
  double inner = 0.0;
  double outer = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::steering_angles(curvature, kGeometry, &inner, &outer));
  EXPECT_NEAR(inner, 30.0 * rover_chassis::kPi / 180.0, 1e-9);
  EXPECT_FALSE(rover_chassis::Ackermann::max_curvature(kGeometry, half_track(), 1.5, &curvature));
}

TEST(Kinematics, wheel_speed_limit_caps_the_outer_front_wheel) {
  double limit = 0.0;
  ASSERT_TRUE(rover_chassis::Ackermann::speed_limit(0.5, kGeometry, 10.0, &limit));
  const rover_chassis::Wheels speeds = speeds_of(limit, 0.5);
  double peak = 0.0;
  for (std::size_t i = 0; i < rover_chassis::kWheelCount; ++i) {
    peak = std::max(peak, std::abs(speeds[i]));
  }
  EXPECT_NEAR(peak, 10.0, 1e-9);
  EXPECT_NEAR(std::abs(speeds[rover_chassis::kFrontRight]), 10.0, 1e-9);
}

TEST(Kinematics, rear_wheel_twist_inverts_wheel_speeds) {
  const double linear_x = 0.7;
  const double curvature = -0.4;
  const rover_chassis::Wheels speeds = speeds_of(linear_x, curvature);
  double forward = 0.0;
  double yaw = 0.0;
  ASSERT_TRUE(rover_chassis::RearAxleOdometry::twist(
      speeds[rover_chassis::kRearLeft] * kGeometry.wheel_radius,
      speeds[rover_chassis::kRearRight] * kGeometry.wheel_radius, kGeometry, &forward, &yaw));
  EXPECT_NEAR(forward, linear_x, 1e-12);
  EXPECT_NEAR(yaw, linear_x * curvature, 1e-12);
}

TEST(Kinematics, spin_in_place_reverses_the_two_sides) {
  rover_chassis::Wheels speeds{};
  ASSERT_TRUE(rover_chassis::DiffDrive::wheel_speeds(0.0, 0.5, kGeometry, &speeds));
  EXPECT_NEAR(speeds[rover_chassis::kFrontLeft], -speeds[rover_chassis::kFrontRight], 1e-12);
  EXPECT_NEAR(speeds[rover_chassis::kRearLeft], speeds[rover_chassis::kFrontLeft], 1e-12);
  EXPECT_NEAR(speeds[rover_chassis::kRearRight], speeds[rover_chassis::kFrontRight], 1e-12);
  EXPECT_LT(speeds[rover_chassis::kFrontLeft], 0.0);
  EXPECT_GT(speeds[rover_chassis::kFrontRight], 0.0);
}

TEST(Kinematics, skid_steer_locks_each_side_to_one_speed) {
  rover_chassis::Wheels speeds{};
  ASSERT_TRUE(rover_chassis::DiffDrive::wheel_speeds(0.4, -0.3, kGeometry, &speeds));
  EXPECT_NEAR(speeds[rover_chassis::kFrontLeft], speeds[rover_chassis::kRearLeft], 1e-12);
  EXPECT_NEAR(speeds[rover_chassis::kFrontRight], speeds[rover_chassis::kRearRight], 1e-12);
  double forward = 0.0;
  double yaw = 0.0;
  ASSERT_TRUE(rover_chassis::RearAxleOdometry::twist(
      speeds[rover_chassis::kRearLeft] * kGeometry.wheel_radius,
      speeds[rover_chassis::kRearRight] * kGeometry.wheel_radius, kGeometry, &forward, &yaw));
  EXPECT_NEAR(forward, 0.4, 1e-12);
  EXPECT_NEAR(yaw, -0.3, 1e-12);
}

TEST(Kinematics, pivot_left_holds_the_left_side) {
  rover_chassis::Wheels speeds{};
  ASSERT_TRUE(rover_chassis::DiffDrive::wheel_speeds(
      0.0, 0.4, kGeometry, rover_chassis::DriveMode::PivotLeft, &speeds));
  EXPECT_NEAR(speeds[rover_chassis::kFrontLeft], 0.0, 1e-12);
  EXPECT_NEAR(speeds[rover_chassis::kRearLeft], 0.0, 1e-12);
  EXPECT_GT(speeds[rover_chassis::kFrontRight], 0.0);
  EXPECT_NEAR(speeds[rover_chassis::kFrontRight], speeds[rover_chassis::kRearRight], 1e-12);
}

TEST(Kinematics, pivot_right_holds_the_right_side) {
  rover_chassis::Wheels speeds{};
  ASSERT_TRUE(rover_chassis::DiffDrive::wheel_speeds(
      0.0, -0.4, kGeometry, rover_chassis::DriveMode::PivotRight, &speeds));
  EXPECT_NEAR(speeds[rover_chassis::kFrontRight], 0.0, 1e-12);
  EXPECT_NEAR(speeds[rover_chassis::kRearRight], 0.0, 1e-12);
  EXPECT_GT(speeds[rover_chassis::kFrontLeft], 0.0);
  EXPECT_NEAR(speeds[rover_chassis::kFrontLeft], speeds[rover_chassis::kRearLeft], 1e-12);
}

TEST(Kinematics, skid_speed_limit_preserves_curvature) {
  double limited_v = 0.0;
  double limited_w = 0.0;
  ASSERT_TRUE(rover_chassis::DiffDrive::limit(2.0, 1.0, kGeometry, 10.0, rover_chassis::DriveMode::Normal,
                                              &limited_v, &limited_w));
  rover_chassis::Wheels speeds{};
  ASSERT_TRUE(rover_chassis::DiffDrive::wheel_speeds(limited_v, limited_w, kGeometry, &speeds));
  double peak = 0.0;
  for (std::size_t i = 0; i < rover_chassis::kWheelCount; ++i) {
    peak = std::max(peak, std::abs(speeds[i]));
  }
  EXPECT_NEAR(peak, 10.0, 1e-9);
  EXPECT_NEAR(limited_w / limited_v, 0.5, 1e-12);
}

TEST(Kinematics, slew_and_unit_interval_stay_inside_their_bounds) {
  double out = 0.0;
  ASSERT_TRUE(helpers::slew(0.0, 1.0, 0.5, 0.2, &out));
  EXPECT_NEAR(out, 0.1, 1e-12);
  ASSERT_TRUE(helpers::slew(0.0, 1.0, 0.5, 0.0, &out));
  EXPECT_NEAR(out, 0.0, 1e-12);
  ASSERT_TRUE(helpers::unit_interval(2.0, &out));
  EXPECT_DOUBLE_EQ(out, 1.0);
  ASSERT_TRUE(helpers::unit_interval(-0.2, &out));
  EXPECT_DOUBLE_EQ(out, 0.0);
  ASSERT_TRUE(helpers::unit_interval(0.4, &out));
  EXPECT_NEAR(out, 0.4, 1e-12);
  EXPECT_FALSE(helpers::clamp_symmetric(0.0, -1.0, &out));
}

TEST(Kinematics, ackermann_command_holds_speed_until_steering_is_known) {
  rover_chassis::Ackermann drive;
  const rover_chassis::AckermannLimits limits{2.0, 1.5, 1.0, 10.0, 15.0, 0.15};
  ASSERT_TRUE(drive.configure(kGeometry, limits));
  rover_chassis::ChassisCommand command{};
  ASSERT_TRUE(drive.command(0.5, 0.0, nullptr, 1.0, &command));
  for (std::size_t i = 0; i < rover_chassis::kWheelCount; ++i) {
    EXPECT_NEAR(command.speeds[i], 0.0, 1e-12);
  }
}

TEST(Kinematics, ackermann_command_slews_and_stop_clears_speed) {
  rover_chassis::Ackermann drive;
  const rover_chassis::AckermannLimits limits{2.0, 1.5, 1.0, 0.5, 15.0, 0.15};
  ASSERT_TRUE(drive.configure(kGeometry, limits));
  const rover_chassis::Wheels straight{0.0, 0.0, 0.0, 0.0};
  rover_chassis::ChassisCommand command{};
  ASSERT_TRUE(drive.command(1.0, 0.0, &straight, 0.2, &command));
  EXPECT_NEAR(command.speeds[rover_chassis::kFrontRight] * kGeometry.wheel_radius, 0.1, 1e-9);
  drive.stop();
  ASSERT_TRUE(drive.command(0.0, 0.0, &straight, 0.0, &command));
  EXPECT_NEAR(command.speeds[rover_chassis::kFrontRight], 0.0, 1e-12);
}

TEST(Kinematics, ackermann_configure_rejects_a_tight_turning_radius) {
  rover_chassis::Ackermann drive;
  const rover_chassis::AckermannLimits limits{0.1, 1.5, 1.0, 0.75, 15.0, 0.15};
  EXPECT_FALSE(drive.configure(kGeometry, limits));
  rover_chassis::ChassisCommand command{};
  EXPECT_FALSE(drive.command(0.2, 0.0, nullptr, 0.1, &command));
}

TEST(Kinematics, diff_command_slews_both_axes_together) {
  rover_chassis::DiffDrive drive;
  const rover_chassis::DiffLimits limits{1.0, 0.5, 1.0, 0.5, 15.0, 0.15};
  ASSERT_TRUE(drive.configure(kGeometry, limits));
  const rover_chassis::Wheels straight{0.0, 0.0, 0.0, 0.0};
  rover_chassis::ChassisCommand command{};
  ASSERT_TRUE(drive.command(1.0, 1.0, rover_chassis::DriveMode::Normal, &straight, 0.2, &command));
  EXPECT_NEAR(command.speeds[rover_chassis::kRearLeft], command.speeds[rover_chassis::kFrontLeft], 1e-12);
  EXPECT_LT(command.speeds[rover_chassis::kRearLeft], command.speeds[rover_chassis::kRearRight]);
  drive.stop();
  ASSERT_TRUE(drive.command(0.0, 0.0, rover_chassis::DriveMode::Normal, &straight, 0.0, &command));
  EXPECT_NEAR(command.speeds[rover_chassis::kRearLeft], 0.0, 1e-12);
}

TEST(Kinematics, signs_convert_body_and_joint_values) {
  const rover_chassis::Wheels body{1.0, 2.0, 3.0, 4.0};
  const rover_chassis::Wheels signs{-1.0, 1.0, -1.0, 1.0};
  rover_chassis::Wheels joint{};
  rover_chassis::Wheels recovered{};
  ASSERT_TRUE(rover_chassis::apply_signs(body, signs, &joint));
  EXPECT_DOUBLE_EQ(joint[rover_chassis::kFrontLeft], -1.0);
  EXPECT_DOUBLE_EQ(joint[rover_chassis::kFrontRight], 2.0);
  ASSERT_TRUE(rover_chassis::apply_signs(joint, signs, &recovered));
  EXPECT_DOUBLE_EQ(recovered[rover_chassis::kRearLeft], 3.0);
  const rover_chassis::Wheels bad{0.0, 1.0, 1.0, 1.0};
  EXPECT_FALSE(rover_chassis::signs_ok(bad));
}

TEST(Kinematics, odometry_full_circle_returns_to_the_start) {
  constexpr int kSteps = 400;
  const double turn_radius = 2.0;
  rover_chassis::RearAxleOdometry odometry{kGeometry};
  const double rear_left_arc = 2.0 * rover_chassis::kPi * (turn_radius - half_track());
  const double rear_right_arc = 2.0 * rover_chassis::kPi * (turn_radius + half_track());
  const double base_frame_radius = std::hypot(turn_radius, kGeometry.rear_axle_x);
  for (int step = 0; step < kSteps; ++step) {
    ASSERT_TRUE(odometry.update(rear_left_arc / kSteps, rear_right_arc / kSteps));
    const double dx = odometry.x() - kGeometry.rear_axle_x;
    const double dy = odometry.y() - turn_radius;
    EXPECT_NEAR(std::hypot(dx, dy), base_frame_radius, 1e-9);
    if (step == kSteps / 4 - 1) {
      EXPECT_NEAR(odometry.heading(), 0.5 * rover_chassis::kPi, 1e-9);
    }
  }
  EXPECT_NEAR(odometry.x(), 0.0, 1e-9);
  EXPECT_NEAR(odometry.y(), 0.0, 1e-9);
  EXPECT_NEAR(odometry.heading(), 0.0, 1e-9);
}

TEST(Kinematics, odometry_base_frame_slides_sideways_while_turning) {
  rover_chassis::RearAxleOdometry odometry{kGeometry};
  ASSERT_TRUE(odometry.set_velocity(0.75, 1.25));
  double forward = 0.0;
  double yaw = 0.0;
  ASSERT_TRUE(rover_chassis::RearAxleOdometry::twist(0.75, 1.25, kGeometry, &forward, &yaw));
  EXPECT_NEAR(odometry.linear_x(), forward, 1e-12);
  EXPECT_NEAR(odometry.angular_z(), yaw, 1e-12);
  EXPECT_NEAR(odometry.lateral_velocity(), -yaw * kGeometry.rear_axle_x, 1e-12);
  EXPECT_GT(odometry.lateral_velocity(), 0.0);
}

TEST(Kinematics, parameter_file_matches_the_measured_geometry) {
  std::ifstream input(CHASSIS_DRIVE_YAML);
  ASSERT_TRUE(input.good());
  std::stringstream buffer;
  buffer << input.rdbuf();
  const std::string text = buffer.str();
  EXPECT_NE(text.find("layout: ackermann"), std::string::npos);
  EXPECT_NE(text.find("joint_states_timeout:"), std::string::npos);
  EXPECT_NE(text.find("max_steering_rpm: 9.0"), std::string::npos);
  EXPECT_NE(text.find("max_wheel_velocity: 16.7551608191"), std::string::npos);
  EXPECT_NE(text.find("steering_tolerance: 0.70"), std::string::npos);
  EXPECT_NE(text.find("front_left_wheel: -1.0"), std::string::npos);
  EXPECT_NE(text.find("back_left_wheel: -1.0"), std::string::npos);
  EXPECT_NE(text.find("front_right_wheel: 1.0"), std::string::npos);
  EXPECT_NE(text.find("back_right_wheel: 1.0"), std::string::npos);
  EXPECT_EQ(text.find("wheelbase:"), std::string::npos);
  EXPECT_EQ(text.find("track_width:"), std::string::npos);
  EXPECT_EQ(text.find("wheel_radius:"), std::string::npos);
  EXPECT_EQ(text.find("rear_axle_x:"), std::string::npos);
  EXPECT_DOUBLE_EQ(rover_chassis::kRoverGeometry.wheelbase, rover_chassis::kWheelbase);
  EXPECT_DOUBLE_EQ(rover_chassis::kRoverGeometry.track_width, rover_chassis::kTrackWidth);
  EXPECT_DOUBLE_EQ(rover_chassis::kRoverGeometry.wheel_radius, rover_chassis::kWheelRadius);
  EXPECT_DOUBLE_EQ(rover_chassis::kRoverGeometry.rear_axle_x, rover_chassis::kRearAxleX);
}
