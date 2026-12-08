#pragma once

// Pure logic of the Dharma robot driver contract v1, without the SDK and without ROS, so it is
// unit tested on its own (test/test_contract.cpp).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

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

/// Battery charge as a fraction 0..1 from the SDK's percentage; NaN when it is out of 0..100.
inline float battery_fraction(std::int32_t percent)
{
  if (percent < 0 || percent > 100) {
    return std::numeric_limits<float>::quiet_NaN();
  }
  return static_cast<float>(percent) / 100.0F;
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
