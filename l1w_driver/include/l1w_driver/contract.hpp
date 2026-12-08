#pragma once

// Pure logic of the Dharma robot driver contract v1, without the SDK and without ROS, so it is
// unit tested on its own (test/test_contract.cpp).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>

namespace l1w_driver
{

/// A body-frame velocity command: m/s forward and left, rad/s yaw (CCW).
struct Velocity
{
  double vx{0.0};
  double vy{0.0};
  double wz{0.0};
};

/// Clamp `v` to [-limit, limit]; a non-finite value or a limit <= 0 gives 0.
inline double clamp_abs(double v, double limit)
{
  if (!std::isfinite(v) || !(limit > 0.0)) {
    return 0.0;
  }
  return std::clamp(v, -limit, limit);
}

/// Clamp each component of a command to the driver's limits (max_vx, max_vy, max_wz).
inline Velocity clamp_velocity(const Velocity & cmd, const Velocity & max)
{
  return {clamp_abs(cmd.vx, max.vx), clamp_abs(cmd.vy, max.vy), clamp_abs(cmd.wz, max.wz)};
}

/// Scale a velocity to a joystick value in [-1, 1]; `full_scale` maps to a full stick.
inline float to_stick(double v, double full_scale)
{
  if (!std::isfinite(v) || !(full_scale > 1e-6)) {
    return 0.0F;
  }
  return static_cast<float>(std::clamp(v / full_scale, -1.0, 1.0));
}

/// Level of the driver's diagnostic status; the values of diagnostic_msgs/DiagnosticStatus.
enum class DiagLevel : std::uint8_t {kOk = 0, kWarn = 1, kError = 2};

/// ERROR when the link is lost or a fault is active, WARN when control is not held, else OK.
inline DiagLevel driver_level(bool connected, bool control_held, bool fault_active)
{
  if (!connected || fault_active) {
    return DiagLevel::kError;
  }
  return control_held ? DiagLevel::kOk : DiagLevel::kWarn;
}

/// Summary text for the driver's diagnostic status.
inline std::string driver_message(bool connected, bool control_held, std::size_t faults)
{
  if (!connected) {
    return "no link to the robot";
  }
  if (faults > 0) {
    return std::to_string(faults) + " fault(s)";
  }
  return control_held ? "ok" : "control not held";
}

/// Name of the driver's diagnostic status, `<ns>/driver`: "/l1w" gives "l1w/driver".
inline std::string diagnostic_name(const std::string & ns)
{
  std::string n = ns;
  while (!n.empty() && n.front() == '/') {
    n.erase(n.begin());
  }
  while (!n.empty() && n.back() == '/') {
    n.pop_back();
  }
  return n.empty() ? "driver" : n + "/driver";
}

/// The zsibot SDK's IsConnected() is true while a packet of any type arrived from the robot
/// within 5 s: a hard-coded timeout in libzsibot, measured from the last received packet. The SDK
/// exposes no finer liveness signal (no receive time, sequence or callback).
constexpr double kSdkLinkTimeout = 5.0;

/// Seconds without a packet before the link counts as lost: state_timeout, at least the SDK's.
inline double effective_link_timeout(double state_timeout_s)
{
  return std::max(state_timeout_s, kSdkLinkTimeout);
}

/// The link to the robot from the SDK's IsConnected(): lost once no packet arrived for
/// effective_link_timeout(state_timeout).
class LinkMonitor
{
public:
  /// Record IsConnected() at `now_s` (seconds).
  void observe(bool connected, double now_s)
  {
    if (connected) {
      last_connected_s_ = now_s;
      seen_ = true;
    }
  }

  /// True while the link is up at `now_s`. IsConnected() turns false kSdkLinkTimeout after the
  /// last packet; a longer state_timeout waits the rest on top of that.
  bool up(double now_s, double state_timeout_s) const
  {
    const double extra = std::max(0.0, state_timeout_s - kSdkLinkTimeout);
    return seen_ && (now_s - last_connected_s_) <= extra;
  }

private:
  double last_connected_s_{0.0};
  bool seen_{false};
};

/// Battery charge as a fraction 0..1 from the SDK's percentage; NaN when it is out of 0..100.
inline float battery_fraction(std::int32_t percent)
{
  if (percent < 0 || percent > 100) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(percent) / 100.0F;
}

/// Charge state of the battery, as sensor_msgs/BatteryState's power_supply_status values.
enum class SupplyStatus : std::uint8_t {kCharging = 1, kDischarging = 2, kFull = 4};

/// Battery current in the ROS convention (positive while charging) from the SDK's current;
/// `charging_sign` is the sign the SDK's current has while charging (+1 or -1).
inline double ros_battery_current(double sdk_current_a, int charging_sign)
{
  return charging_sign < 0 ? -sdk_current_a : sdk_current_a;
}

/// The SDK reports no charger state over UDP, so it comes from the current: CHARGING while
/// more than `threshold_a` flows into the battery, FULL at 100 % with about no current,
/// DISCHARGING otherwise. `ros_current_a` is positive while charging (ros_battery_current).
inline SupplyStatus supply_status(double ros_current_a, std::int32_t percent, double threshold_a)
{
  if (ros_current_a > threshold_a) {
    return SupplyStatus::kCharging;
  }
  if (percent >= 100 && std::abs(ros_current_a) <= threshold_a) {
    return SupplyStatus::kFull;
  }
  return SupplyStatus::kDischarging;
}

/// Row-major 6x6 covariance with `diag` on its diagonal (x, y, z, roll, pitch, yaw).
inline std::array<double, 36> diagonal_covariance(const std::array<double, 6> & diag)
{
  std::array<double, 36> cov{};
  for (std::size_t i = 0; i < 6; ++i) {
    cov[i * 6 + i] = diag[i];
  }
  return cov;
}

/// Pose covariance of the SDK odometry: the leg odometry drifts in x, y and yaw; roll and pitch
/// come from the IMU.
inline std::array<double, 36> odom_pose_covariance()
{
  return diagonal_covariance({0.05, 0.05, 0.1, 0.01, 0.01, 0.05});
}

/// Twist covariance of the SDK odometry (body velocities and the gyro's yaw rate).
inline std::array<double, 36> odom_twist_covariance()
{
  return diagonal_covariance({0.01, 0.01, 0.02, 0.01, 0.01, 0.005});
}

/// How a velocity command becomes the four joystick channels of the zsibot SDK.
struct StickMap
{
  Velocity max{1.0, 0.5, 1.5};         ///< the driver's clamp (max_vx, max_vy, max_wz)
  Velocity full_scale{1.0, 0.5, 1.5};  ///< velocity at a full stick (stick_max_*)
  std::size_t yaw_axis{2};             ///< channel of the yaw rate (1 or 2)
  std::size_t lateral_axis{1};         ///< channel of the lateral speed (2 or 1)
  float yaw_sign{1.0F};
  float lateral_sign{1.0F};
};

/// Joystick values [forward, channel 1, channel 2, head] for a command: clamped, then scaled.
inline std::array<float, 4> velocity_to_sticks(const Velocity & cmd, const StickMap & map)
{
  const Velocity v = clamp_velocity(cmd, map.max);
  std::array<float, 4> joy{0.F, 0.F, 0.F, 0.F};
  joy[0] = to_stick(v.vx, map.full_scale.vx);
  joy[map.yaw_axis] = map.yaw_sign * to_stick(v.wz, map.full_scale.wz);
  joy[map.lateral_axis] = map.lateral_sign * to_stick(v.vy, map.full_scale.vy);
  return joy;
}

}  // namespace l1w_driver
