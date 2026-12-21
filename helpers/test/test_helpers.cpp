#include "helpers/helpers.hpp"

#include <cmath>
#include <limits>

#include "gtest/gtest.h"

TEST(Helpers, finite_checks_reject_nan_and_inf) {
  EXPECT_TRUE(helpers::finite(0.0));
  EXPECT_FALSE(helpers::finite(std::numeric_limits<double>::quiet_NaN()));
  EXPECT_FALSE(helpers::finite_pair(1.0, std::numeric_limits<double>::infinity()));
}

TEST(Helpers, geometry_ok_requires_positive_sizes) {
  helpers::Geometry geometry{0.89, 1.0, -0.44, 0.15};
  EXPECT_TRUE(helpers::geometry_ok(geometry));
  geometry.wheelbase = 0.0;
  EXPECT_FALSE(helpers::geometry_ok(geometry));
}

TEST(Helpers, peak_speed_returns_the_largest_magnitude) {
  const helpers::Wheels speeds{1.0, -4.0, 2.0, 0.5};
  double peak = 0.0;
  ASSERT_TRUE(helpers::peak_speed(speeds, &peak));
  EXPECT_DOUBLE_EQ(peak, 4.0);
  EXPECT_FALSE(helpers::peak_speed(speeds, nullptr));
}

TEST(Helpers, slew_and_unit_interval_stay_inside_their_bounds) {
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

TEST(Helpers, unknown_steering_holds_wheel_speed_at_zero) {
  const helpers::Wheels target{0.0, 0.0, 0.0, 0.0};
  double scale = 1.0;
  ASSERT_TRUE(helpers::steering_scale(target, nullptr, 0.15, &scale));
  EXPECT_DOUBLE_EQ(scale, 0.0);
}

TEST(Helpers, aligned_steering_keeps_full_scale) {
  const helpers::Wheels target{0.2, -0.1, 0.0, 0.0};
  const helpers::Wheels measured{0.2, -0.1, 0.0, 0.0};
  double scale = 0.0;
  ASSERT_TRUE(helpers::steering_scale(target, &measured, 0.15, &scale));
  EXPECT_DOUBLE_EQ(scale, 1.0);
}

TEST(Helpers, large_steering_error_stops_the_wheels) {
  const helpers::Wheels target{0.0, 0.0, 0.0, 0.0};
  const helpers::Wheels measured{0.4, 0.0, 0.0, 0.0};
  double scale = 1.0;
  ASSERT_TRUE(helpers::steering_scale(target, &measured, 0.15, &scale));
  EXPECT_DOUBLE_EQ(scale, 0.0);
}

TEST(Helpers, wide_steering_gate_keeps_a_zigzag_moving) {
  const helpers::Wheels target{0.54, 0.40, 0.0, 0.0};
  const helpers::Wheels measured{-0.54, -0.40, 0.0, 0.0};
  double scale = 0.0;
  ASSERT_TRUE(helpers::steering_scale(target, &measured, 0.70, &scale));
  EXPECT_GT(scale, 0.0);
  EXPECT_LT(scale, 1.0);
}

TEST(Helpers, slew_wheels_and_rpm_conversion) {
  const helpers::Wheels current{0.0, 0.0, 0.0, 0.0};
  const helpers::Wheels target{1.0, -1.0, 0.5, 0.0};
  helpers::Wheels next{};
  ASSERT_TRUE(helpers::slew_wheels(current, target, 0.5, 0.2, &next));
  EXPECT_NEAR(next[0], 0.1, 1e-12);
  EXPECT_NEAR(next[1], -0.1, 1e-12);
  EXPECT_NEAR(helpers::rad_s_from_rpm(9.0), 9.0 * 2.0 * helpers::kPi / 60.0, 1e-12);
  EXPECT_NEAR(helpers::rad_s_from_rpm(160.0), 16.755160819145562, 1e-12);
  EXPECT_FALSE(helpers::slew_wheels(current, target, 0.5, 0.2, nullptr));
}

TEST(Helpers, non_finite_steering_error_stops_the_wheels) {
  const helpers::Wheels target{0.0, 0.0, 0.0, 0.0};
  helpers::Wheels measured{0.0, 0.0, 0.0, 0.0};
  measured[0] = std::numeric_limits<double>::quiet_NaN();
  double scale = 1.0;
  ASSERT_TRUE(helpers::steering_scale(target, &measured, 0.15, &scale));
  EXPECT_DOUBLE_EQ(scale, 0.0);
}
