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

TEST(LinkMonitor, DownBeforeTheFirstPacket)
{
  l1w_driver::LinkMonitor m;
  m.observe(false, 0.0);
  EXPECT_FALSE(m.up(0.0, 5.0));
}

TEST(LinkMonitor, FollowsIsConnectedAtTheSdkTimeout)
{
  l1w_driver::LinkMonitor m;
  m.observe(true, 10.0);
  EXPECT_TRUE(m.up(10.0, 5.0));
  m.observe(false, 10.02);  // IsConnected() false: 5 s without a packet already
  EXPECT_FALSE(m.up(10.02, 5.0));
  m.observe(true, 20.0);  // the robot is back
  EXPECT_TRUE(m.up(20.0, 5.0));
}

TEST(LinkMonitor, ShorterStateTimeoutCannotBeatTheSdk)
{
  l1w_driver::LinkMonitor m;
  m.observe(true, 0.0);
  m.observe(true, 3.0);  // IsConnected() stays true for 5 s after a packet
  EXPECT_TRUE(m.up(3.0, 1.0));
  EXPECT_DOUBLE_EQ(l1w_driver::effective_link_timeout(1.0), 5.0);
}

TEST(LinkMonitor, LongerStateTimeoutWaitsTheRest)
{
  l1w_driver::LinkMonitor m;
  m.observe(true, 0.0);  // IsConnected() turns false at 0.02: last packet at about -4.98
  m.observe(false, 0.02);
  EXPECT_TRUE(m.up(0.02, 8.0));
  EXPECT_TRUE(m.up(2.9, 8.0));
  EXPECT_FALSE(m.up(3.1, 8.0));
  EXPECT_DOUBLE_EQ(l1w_driver::effective_link_timeout(8.0), 8.0);
}

TEST(Battery, FractionFromPercent)
{
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(0), 0.0F);
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(57), 0.57F);
  EXPECT_FLOAT_EQ(l1w_driver::battery_fraction(100), 1.0F);
  EXPECT_TRUE(std::isnan(l1w_driver::battery_fraction(-1)));
  EXPECT_TRUE(std::isnan(l1w_driver::battery_fraction(101)));
}

TEST(Battery, RosCurrentSign)
{
  EXPECT_DOUBLE_EQ(l1w_driver::ros_battery_current(2.0, 1), 2.0);
  EXPECT_DOUBLE_EQ(l1w_driver::ros_battery_current(2.0, -1), -2.0);
  EXPECT_DOUBLE_EQ(l1w_driver::ros_battery_current(-1.5, -1), 1.5);
}

TEST(Battery, SupplyStatusFromCurrent)
{
  using l1w_driver::SupplyStatus;
  using l1w_driver::supply_status;
  EXPECT_EQ(supply_status(3.0, 50, 0.2), SupplyStatus::kCharging);
  EXPECT_EQ(supply_status(0.3, 100, 0.2), SupplyStatus::kCharging);
  EXPECT_EQ(supply_status(0.1, 100, 0.2), SupplyStatus::kFull);
  EXPECT_EQ(supply_status(-0.1, 100, 0.2), SupplyStatus::kFull);
  EXPECT_EQ(supply_status(-4.0, 100, 0.2), SupplyStatus::kDischarging);
  EXPECT_EQ(supply_status(0.1, 99, 0.2), SupplyStatus::kDischarging);
  EXPECT_EQ(supply_status(-2.0, 40, 0.2), SupplyStatus::kDischarging);
}

TEST(Battery, SupplyStatusValuesMatchBatteryState)
{
  // sensor_msgs/BatteryState: CHARGING 1, DISCHARGING 2, FULL 4
  EXPECT_EQ(static_cast<int>(l1w_driver::SupplyStatus::kCharging), 1);
  EXPECT_EQ(static_cast<int>(l1w_driver::SupplyStatus::kDischarging), 2);
  EXPECT_EQ(static_cast<int>(l1w_driver::SupplyStatus::kFull), 4);
}

TEST(Battery, SupplyStatusWithPile)
{
  using l1w_driver::SupplyStatus;
  using l1w_driver::supply_status_with_pile;
  EXPECT_EQ(supply_status_with_pile(true, -3.0, 40, 0.2), SupplyStatus::kCharging);
  EXPECT_EQ(supply_status_with_pile(false, 3.0, 40, 0.2), SupplyStatus::kDischarging);
  EXPECT_EQ(supply_status_with_pile(false, 0.1, 100, 0.2), SupplyStatus::kFull);
}

namespace
{
const l1w_driver::PileInputs kPileIdle{true, true, false};
const l1w_driver::PileInputs kPileCharging{true, true, true};

std::string charge_state(
  l1w_driver::ChargeTracker & t, const l1w_driver::PileInputs & in,
  double now)
{
  return t.update(in, now, 60.0, 3.0, 15.0);
}
}  // namespace

TEST(ChargeTracker, IdleOrChargingWithoutCalls)
{
  l1w_driver::ChargeTracker t;
  EXPECT_EQ(charge_state(t, kPileIdle, 0.0), "idle");
  EXPECT_EQ(charge_state(t, kPileCharging, 1.0), "charging");  // put on the pile by hand
}

TEST(ChargeTracker, ErrorWithoutBridgeOrPile)
{
  l1w_driver::ChargeTracker t;
  EXPECT_EQ(charge_state(t, {false, true, true}, 0.0), "error");
  EXPECT_EQ(charge_state(t, {true, false, false}, 0.0), "error");
}

TEST(ChargeTracker, DockThenCharge)
{
  l1w_driver::ChargeTracker t;
  t.dock(10.0);
  EXPECT_EQ(charge_state(t, kPileIdle, 12.0), "docking");
  EXPECT_EQ(charge_state(t, kPileCharging, 15.0), "charging");
  EXPECT_EQ(t.phase(), l1w_driver::ChargeTracker::Phase::kOnDock);
  EXPECT_EQ(charge_state(t, kPileIdle, 600.0), "idle");  // on the dock, no longer charging
}

TEST(ChargeTracker, DockTimesOut)
{
  l1w_driver::ChargeTracker t;
  t.dock(0.0);
  EXPECT_EQ(charge_state(t, kPileIdle, 59.0), "docking");
  EXPECT_EQ(charge_state(t, kPileIdle, 61.0), "error");
  EXPECT_EQ(charge_state(t, kPileCharging, 62.0), "error");  // until the next dock or undock
}

TEST(ChargeTracker, UndockSettlesToIdle)
{
  l1w_driver::ChargeTracker t;
  t.dock(0.0);
  charge_state(t, kPileCharging, 5.0);
  t.undock(100.0);
  EXPECT_EQ(charge_state(t, kPileCharging, 100.5), "undocking");
  EXPECT_EQ(charge_state(t, kPileIdle, 101.0), "undocking");  // settling
  EXPECT_EQ(charge_state(t, kPileIdle, 103.0), "idle");
}

TEST(ChargeTracker, UndockStillChargingIsAnError)
{
  l1w_driver::ChargeTracker t;
  t.undock(0.0);
  EXPECT_EQ(charge_state(t, kPileCharging, 10.0), "undocking");
  EXPECT_EQ(charge_state(t, kPileCharging, 16.0), "error");
}

TEST(ChargeTracker, FailIsErrorUntilTheNextCall)
{
  l1w_driver::ChargeTracker t;
  t.fail(0.0);
  EXPECT_EQ(charge_state(t, kPileIdle, 1.0), "error");
  t.undock(2.0);
  EXPECT_EQ(charge_state(t, kPileIdle, 6.0), "idle");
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
