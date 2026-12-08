#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "l1w_driver/contract.hpp"

using l1w_driver::StickMap;
using l1w_driver::Velocity;

TEST(ClampVelocity, ClampsEachComponentToItsLimit)
{
  const auto v = l1w_driver::clamp_velocity({2.0, -1.0, 3.0}, {1.0, 0.5, 1.5});
  EXPECT_DOUBLE_EQ(v.vx, 1.0);
  EXPECT_DOUBLE_EQ(v.vy, -0.5);
  EXPECT_DOUBLE_EQ(v.wz, 1.5);
}

TEST(ClampVelocity, KeepsValuesInsideTheLimits)
{
  const auto v = l1w_driver::clamp_velocity({0.3, -0.2, 0.1}, {1.0, 0.5, 1.5});
  EXPECT_DOUBLE_EQ(v.vx, 0.3);
  EXPECT_DOUBLE_EQ(v.vy, -0.2);
  EXPECT_DOUBLE_EQ(v.wz, 0.1);
}

TEST(ClampVelocity, NonFiniteAndZeroLimitGiveZero)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  const auto v = l1w_driver::clamp_velocity({nan, inf, 0.5}, {1.0, 0.5, 0.0});
  EXPECT_DOUBLE_EQ(v.vx, 0.0);
  EXPECT_DOUBLE_EQ(v.vy, 0.0);
  EXPECT_DOUBLE_EQ(v.wz, 0.0);
}

TEST(ToStick, ScalesAndSaturates)
{
  EXPECT_FLOAT_EQ(l1w_driver::to_stick(0.5, 1.0), 0.5F);
  EXPECT_FLOAT_EQ(l1w_driver::to_stick(-3.0, 1.0), -1.0F);
  EXPECT_FLOAT_EQ(l1w_driver::to_stick(1.0, 0.0), 0.0F);
}

TEST(VelocityToSticks, DefaultChannels)
{
  StickMap map;  // yaw on 2, lateral on 1
  const auto joy = l1w_driver::velocity_to_sticks({0.5, 0.25, 0.75}, map);
  EXPECT_FLOAT_EQ(joy[0], 0.5F);
  EXPECT_FLOAT_EQ(joy[1], 0.5F);   // 0.25 / 0.5
  EXPECT_FLOAT_EQ(joy[2], 0.5F);   // 0.75 / 1.5
  EXPECT_FLOAT_EQ(joy[3], 0.0F);   // head never moves
}

TEST(VelocityToSticks, ClampBelowFullScale)
{
  StickMap map;
  map.max = {0.5, 0.25, 0.75};  // the clamp is half the stick scale
  const auto joy = l1w_driver::velocity_to_sticks({2.0, -2.0, 2.0}, map);
  EXPECT_FLOAT_EQ(joy[0], 0.5F);
  EXPECT_FLOAT_EQ(joy[1], -0.5F);
  EXPECT_FLOAT_EQ(joy[2], 0.5F);
}

TEST(VelocityToSticks, SwappedAndInvertedChannels)
{
  StickMap map;
  map.yaw_axis = 1;
  map.lateral_axis = 2;
  map.yaw_sign = -1.0F;
  const auto joy = l1w_driver::velocity_to_sticks({0.0, 0.5, 1.5}, map);
  EXPECT_FLOAT_EQ(joy[1], -1.0F);
  EXPECT_FLOAT_EQ(joy[2], 1.0F);
}

TEST(Diagnostics, Levels)
{
  using l1w_driver::DiagLevel;
  using l1w_driver::driver_level;
  EXPECT_EQ(driver_level(false, false, false), DiagLevel::kError);
  EXPECT_EQ(driver_level(false, true, false), DiagLevel::kError);
  EXPECT_EQ(driver_level(true, true, true), DiagLevel::kError);
  EXPECT_EQ(driver_level(true, false, true), DiagLevel::kError);
  EXPECT_EQ(driver_level(true, false, false), DiagLevel::kWarn);
  EXPECT_EQ(driver_level(true, true, false), DiagLevel::kOk);
}

TEST(Diagnostics, LevelValuesMatchDiagnosticStatus)
{
  // diagnostic_msgs/DiagnosticStatus: OK 0, WARN 1, ERROR 2
  EXPECT_EQ(static_cast<int>(l1w_driver::DiagLevel::kOk), 0);
  EXPECT_EQ(static_cast<int>(l1w_driver::DiagLevel::kWarn), 1);
  EXPECT_EQ(static_cast<int>(l1w_driver::DiagLevel::kError), 2);
}

TEST(Diagnostics, Messages)
{
  EXPECT_EQ(l1w_driver::driver_message(false, true, 3), "no link to the robot");
  EXPECT_EQ(l1w_driver::driver_message(true, true, 2), "2 fault(s)");
  EXPECT_EQ(l1w_driver::driver_message(true, false, 0), "control not held");
  EXPECT_EQ(l1w_driver::driver_message(true, true, 0), "ok");
}

TEST(Diagnostics, StatusName)
{
  EXPECT_EQ(l1w_driver::diagnostic_name("/l1w"), "l1w/driver");
  EXPECT_EQ(l1w_driver::diagnostic_name("/robots/l1w/"), "robots/l1w/driver");
  EXPECT_EQ(l1w_driver::diagnostic_name("/"), "driver");
  EXPECT_EQ(l1w_driver::diagnostic_name(""), "driver");
}

TEST(StateWatchdog, StaleWithoutSamples)
{
  l1w_driver::StateWatchdog w;
  EXPECT_FALSE(w.fresh(0.0, 1.0));
}

TEST(StateWatchdog, FreshWhileSamplesChange)
{
  l1w_driver::StateWatchdog w;
  l1w_driver::StateWatchdog::Sample s{};
  w.observe(s, 0.0);
  EXPECT_TRUE(w.fresh(0.5, 1.0));
  s[4] = 0.01F;
  w.observe(s, 0.9);
  EXPECT_TRUE(w.fresh(1.5, 1.0));
}

TEST(StateWatchdog, StaleWhenTheSampleRepeats)
{
  l1w_driver::StateWatchdog w;
  const l1w_driver::StateWatchdog::Sample s{1.0F};
  w.observe(s, 0.0);
  w.observe(s, 0.5);
  w.observe(s, 0.99);
  EXPECT_TRUE(w.fresh(0.99, 1.0));
  w.observe(s, 1.0);
  EXPECT_FALSE(w.fresh(1.0, 1.0));
}

TEST(Battery, FractionFromPercent)
{
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(0), 0.0F);
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(57), 0.57F);
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(100), 1.0F);
  EXPECT_TRUE(std::isnan(l1w_driver::battery_fraction(-1)));
  EXPECT_TRUE(std::isnan(l1w_driver::battery_fraction(101)));
}

TEST(OdomCovariance, DiagonalSetAndSymmetric)
{
  for (const auto & cov : {l1w_driver::odom_pose_covariance(),
      l1w_driver::odom_twist_covariance()})
  {
    for (std::size_t r = 0; r < 6; ++r) {
      EXPECT_GT(cov[r * 6 + r], 0.0);
      for (std::size_t c = 0; c < 6; ++c) {
        EXPECT_DOUBLE_EQ(cov[r * 6 + c], cov[c * 6 + r]);
      }
    }
  }
}

TEST(VelocityToSticks, ZeroCommandIsZeroSticks)
{
  const auto joy = l1w_driver::velocity_to_sticks({}, StickMap{});
  for (const float j : joy) {
    EXPECT_FLOAT_EQ(j, 0.0F);
  }
}
