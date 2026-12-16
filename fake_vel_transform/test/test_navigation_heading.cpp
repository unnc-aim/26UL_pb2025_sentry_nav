#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "fake_vel_transform/navigation_heading.hpp"

namespace
{
using fake_vel_transform::NavigationHeading;
constexpr int64_t start = 1000000000;
constexpr int64_t dt = 10000000;
constexpr double pi = 3.141592653589793;

double difference(double a, double b) { return std::atan2(std::sin(a - b), std::cos(a - b)); }

TEST(NavigationHeading, FixedOdometryAxesAndProfile)
{
  for (double goal : {0., pi / 2., -pi / 2., pi}) {
    NavigationHeading f;
    double previous = 0.;
    double rate = 0.;
    for (int i = 0; i <= 220; ++i) {
      const auto now = start + i * dt;
      if (i % 5 == 0) {
        f.observe(now, now, 0.05 * i);
        f.command(now, std::cos(goal), std::sin(goal));
      }
      double value;
      if (i == 0) {
        EXPECT_FALSE(f.sample(now, value));
        continue;
      }
      ASSERT_TRUE(f.sample(now, value));
      const double next = difference(value, previous) / 0.01;
      EXPECT_LE(std::abs(next), 3.0 + 1e-9);
      EXPECT_LE(std::abs(next - rate), 0.08 + 1e-9);
      if (i == 1 && goal == pi / 2.) {
        EXPECT_NEAR(value, 0.0008, 1e-10);
      }
      previous = value;
      rate = next;
    }
    EXPECT_LE(std::abs(difference(previous, goal)), 0.02);
  }
}

TEST(NavigationHeading, LowSpeedAndRepeatedSamplesKeepLastDirection)
{
  NavigationHeading f;
  double value;
  f.observe(start, start, 0.);
  f.command(start, 0.01, 0.);
  ASSERT_FALSE(f.sample(start + dt, value));
  for (int i = 1; i <= 180; ++i) {
    const auto now = start + i * dt;
    f.observe(now, now, 0.);
    f.command(now, 0., i == 1 ? 1. : 0.);
    f.command(now, -1., 0.);
    if (i > 1) {
      ASSERT_TRUE(f.sample(now, value));
      ASSERT_FALSE(f.sample(now, value));
    }
  }
  EXPECT_NEAR(value, pi / 2., 0.02);
}

TEST(NavigationHeading, WrapAndReversal)
{
  NavigationHeading f;
  double value;
  f.observe(start, start, pi - 0.03);
  f.command(start, -1., -0.08);
  ASSERT_TRUE(f.sample(start + dt, value));
  EXPECT_GT(difference(value, pi - 0.03), 0.);
  const double previous = value;
  f.command(start + dt, -1., 0.5);
  ASSERT_TRUE(f.sample(start + 2 * dt, value));
  EXPECT_NEAR(value, previous, 1e-10);
}

TEST(NavigationHeading, StaleAndClockResetRequireNewInputs)
{
  NavigationHeading f;
  double value;
  f.observe(start, start, 0.);
  f.command(start, 0., 1.);
  ASSERT_TRUE(f.sample(start + dt, value));
  ASSERT_FALSE(f.sample(start - dt, value));
  f.command(start, 0., 1.);
  EXPECT_FALSE(f.sample(start + dt, value));
  f.observe(start, start, 0.);
  f.command(start, 1., 0.);
  f.observe(start + 20 * dt, start + 20 * dt, 0.);
  ASSERT_TRUE(f.sample(start + 24 * dt, value));
  EXPECT_FALSE(f.sample(start + 25 * dt, value));
  f.observe(start + 30 * dt, start + 30 * dt, 1.);
  f.command(start + 30 * dt, 1., 0.);
  ASSERT_TRUE(f.sample(start + 31 * dt, value));
  EXPECT_NEAR(value, 0.9992, 1e-10);
  f.command(start + 32 * dt, std::numeric_limits<double>::quiet_NaN(), 0.);
  ASSERT_FALSE(f.sample(start + 33 * dt, value));
}
}  // namespace
