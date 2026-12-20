# Changelog

All notable changes to this repository are documented here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the packages use
[Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

The driver follows the Dharma robot driver contract v1.

### Added

- `l1w_bringup`: `config/MID360_config.json` also has a `Mid360s` section, so an L1W that carries
  a Livox Mid-360S is found too: the Livox-SDK2 on the Jetson discovers a Mid-360S only from that
  section (`host_net_info` as a list), and without it `/livox/lidar` stays silent.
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
- `l1w_pile_bridge`: new package (plain CMake, no ROS) for the motion computer. It owns the
  charging pile's link through the vendor's pile SDK (not in this repository; built with
  `-DCHARGE_PILE_SDK_DIR`), sends the pile's state to the driver as UDP JSON at 10 Hz and takes
  the dog's state (`returning`, `lying_down`, `unknown`) from the driver's address only, with an
  ack; `--fake` runs a simulated pile. systemd unit, unit tests (gtest).
- `l1w_driver`: `charge_pile_bridge` (default `false`): with it, a latched `charge_state`
  (`idle`, `docking`, `charging`, `undocking`, `error`), `dock` (sit down, then `lying_down` to
  the pile), `undock` (`unknown` to the pile, then stand up), `pile_returning`, the pile in
  diagnostics, and `battery` `power_supply_status` from the pile's charging pin. Without it there
  is no `dock` or `undock`, as the contract has them only with `charge_state`.
- README: a Charging section: the pile, the bridge, building it on the RK3588S, the driver side
  and the hooks of Dharma's docking.
- `l1w_driver`: `release_to_remote_on_exit` (default `true`): on shutdown, after the zero
  command, one request hands control back to the vendor remote (best effort, logged).
- `l1w_driver`: unit tests (gtest) of the contract logic: clamp and stick mapping, diagnostics
  levels, link monitor, battery fraction, odometry covariances.
- CI: the driver without a robot must publish `l1w/driver` diagnostics (connected false, ERROR),
  offer `control_right` but no `dock`, and stop within 2 s of SIGINT; with
  `l1w_pile_bridge --fake`, `charge_state` must be `idle` and `pile_returning` reach the bridge.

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

### Fixed

- `l1w_driver`: an SDK that cannot open its sockets (e.g. the port in use) no longer ends the
  driver: the error shows in diagnostics (`sdk_error`) and the SDK is tried again every 5 s.

### Deprecated

- `l1w_driver`: `sdk_control_right`, an alias of `control_right`.

### Known gaps

- `l1w_driver`: a lost link shows after 5 s, not the contract's 1 s. The zsibot SDK's only
  liveness signal is `IsConnected()` (a packet within 5 s, hard-coded in `libzsibot.a`; no
  receive time, sequence or callback), and the protocol leaves no room for a second heartbeat
  socket next to the SDK's.
- `l1w_driver`: without the pile bridge the charging status comes from the sign of the battery
  current; the default `charging_current_sign` (+1) is not yet verified on the robot. Neither
  the zsibot UDP SDK nor the vendor's ROS stack carries a charger state.
- `l1w_pile_bridge`: not yet run on the robot. The vendor's pile SDK stops `arc_platform`
  (`robot-launch stop arc_platform`) when the bridge starts; whether the motion stack and the
  zsibot UDP SDK keep working without it is to be checked. `dock` waits for the robot to report
  `sit_down` as its control mode before telling the pile `lying_down`; also to be checked.

## [0.1.0]

First release: the SDK driver (`cmd_vel`, `odom`, `imu`, `joint_states`, `battery`,
`diagnostics`, `motor_temperature`, one Trigger service per robot command, `set_wifi`), the URDF
with the calibrated sensors, and the bringup with the Livox MID-360 and the RealSense D435i.
