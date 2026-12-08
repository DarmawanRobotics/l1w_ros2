# Changelog

All notable changes to this repository are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the packages use
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

The driver follows the Dharma robot driver contract v1.

### Added

- `l1w_driver`: `control_right` service, the contract's name for taking motion control from the
  vendor remote.
- `l1w_driver`: `max_vx`, `max_vy`, `max_wz` clamp `cmd_vel` (m/s, rad/s) before the
  `stick_max_*` scaling; by default equal to `stick_max_*`.
- `l1w_driver`: `publish_tf` (default `false`) broadcasts `odom` → `base_link` from the SDK
  odometry; `imu_frame` (default `base_link`) names the frame of `imu`.
- `l1w_driver`: `state_timeout` (default 5 s): with no packet from the robot for that long the
  link counts as lost: zero command, diagnostics ERROR, control requested again once the robot is
  back. The link comes from the SDK's `IsConnected()`, which cannot tell sooner than 5 s.
- `l1w_driver`: `battery` `power_supply_status` from the battery current: CHARGING above
  `charging_current_threshold` (0.2 A) into the battery, FULL at 100 % with about no current,
  DISCHARGING otherwise; `charging_current_sign` (default +1) is the sign of the SDK's current
  while charging. `current` is published positive while charging.
- README: a Charging section: what the charging pile needs and a design for an RK3588S-side
  bridge that would give the driver `charge_state`, `dock` and `undock`.
- `l1w_driver`: `release_to_remote_on_exit` (default `true`): on shutdown, after the zero
  command, one request hands control back to the vendor remote (best effort, logged).
- `l1w_driver`: unit tests (gtest) of the contract logic: clamp and stick mapping, diagnostics
  levels, link monitor, battery fraction, odometry covariances.
- CI: the driver without a robot must publish `l1w/driver` diagnostics (connected false, ERROR),
  offer `control_right` and stop within 2 s of SIGINT.

### Changed

- `l1w_driver`: diagnostics publish one status `<ns>/driver` (was `l1w_driver`) with the keys
  `connected`, `control`, `mode`, `faults`, `model`, `firmware` first; ERROR on a lost link or an
  active fault (faults were WARN), WARN while control is not held. Faults are one `faults` text
  instead of `fault_<i>` keys.
- `l1w_driver`: the SDK client is created on its own thread, so the driver starts without the
  robot: services and diagnostics (connected false) are up at once, the state topics once the
  robot answers. Commands and `set_wifi` answer `rejected: no link to the robot` meanwhile.
- `l1w_driver`: `odom` carries pose and twist covariances and the full body angular velocity.
- `l1w_driver`: `battery` `percentage` is NaN when the SDK's value is outside 0..100.
- `l1w_driver`: on SIGINT or SIGTERM the driver sends zero, hands control back to the vendor
  remote and closes the SDK within 2 s.
- README: the robot runs Dharma with the config folder `dharma_robots/l1w`; the Pashupati section
  is replaced by a Dharma one and a driver contract section.

### Deprecated

- `l1w_driver`: `sdk_control_right`, an alias of `control_right`.

### Known gaps

- `l1w_driver`: a lost link shows after 5 s, not the contract's 1 s. The zsibot SDK's only
  liveness signal is `IsConnected()` (a packet within 5 s, hard-coded in `libzsibot.a`; no
  receive time, sequence or callback), and the protocol leaves no room for a second heartbeat
  socket next to the SDK's.
- `l1w_driver`: the charging status comes from the sign of the battery current; the default
  `charging_current_sign` (+1) is not yet verified on the robot. Neither the zsibot UDP SDK nor
  the vendor's ROS stack carries a charger state (the BMS `work_state` stays in shared memory on
  the RK3588S).
- `l1w_driver`: no `charge_state`, `dock` or `undock`. The charging pile talks Bluetooth
  (MAVLink) to the RK3588S's `/dev/ttyUSB0` only, and charges only after the dog sends
  `dog_lying_down` from there; the RK3588S-side bridge in the README's Charging section is the
  planned way in. It needs the vendor's `charge_pile_xg_lib_v1.0.3b.zip`.

## [0.1.0]

First release: the SDK driver (`cmd_vel`, `odom`, `imu`, `joint_states`, `battery`,
`diagnostics`, `motor_temperature`, one Trigger service per robot command, `set_wifi`), the URDF
with the calibrated sensors, and the bringup with the Livox MID-360 and the RealSense D435i.
