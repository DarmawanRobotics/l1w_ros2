<div align="center">

<img src="docs/l1w.png" width="340" alt="Genisom L1W model, rendered from l1w_description">

# l1w_ros2

**ROS 2 Humble packages for the ZSBot Genisom L1W wheel-legged quadruped: an SDK driver for speed
commands, odometry, IMU, joints and battery, a URDF with the calibrated sensors, and one bringup
launch for the robot with its Livox MID-360 and RealSense D435i.**

[![CI](https://github.com/DarmawanRobotics/l1w_ros2/actions/workflows/ci.yml/badge.svg?branch=main)](https://github.com/DarmawanRobotics/l1w_ros2/actions/workflows/ci.yml)
[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)](https://releases.ubuntu.com/22.04/)
![C++](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![Arch](https://img.shields.io/badge/arch-aarch64%20%7C%20x86__64-555555)
![Robot](https://img.shields.io/badge/robot-ZSBot%20Genisom%20L1W-1F9E93)
[![Dharma](https://img.shields.io/badge/runs-Dharma-4FD1C5)](https://github.com/DarmawanRobotics/Dharma)
[![Driver contract](https://img.shields.io/badge/Dharma%20driver%20contract-v1-4FD1C5)](#dharma-driver-contract-v1)
[![License](https://img.shields.io/badge/license-Apache%202.0-blue)](LICENSE)

[Features](#features) · [System](#system) · [Install](#install) · [Usage](#usage) ·
[Interfaces](#interfaces) · [Driver contract](#dharma-driver-contract-v1) · [Dharma](#dharma) ·
[Develop](#develop)

</div>

---

Use it as a git submodule, or a clone, inside your own workspace. The driver follows the
[Dharma driver contract v1](#dharma-driver-contract-v1): the
[Dharma](https://github.com/DarmawanRobotics/Dharma) stack drives the L1W exactly as it drives any
other robot, through `cmd_vel`, `odom`, `battery`, `diagnostics` and one Trigger service per
robot command.

## Features

**Driver** (`l1w_driver`)
- Talks to the robot's motion computer over UDP through the zsibot SDK (`genisom_L1_sdk`), as
  `ROLE_SDK`. Prebuilt SDK libraries for aarch64 (the Jetson) and x86_64.
- Turns `cmd_vel` into joystick values on the channels the L1W really uses: clamped to
  `max_vx`, `max_vy`, `max_wz`, then scaled by `stick_max_*`. Without a new command for
  `cmd_timeout` the sticks go back to zero.
- Publishes IMU, odometry (with covariances, no TF unless `publish_tf`) and joint states at
  50 Hz, motor temperatures, and battery and diagnostics at 1 Hz.
- Every robot command is its own `std_srvs/Trigger` service: stand up, sit down, gaits, speed
  gears, emergency stop, control right.
- Takes motion control from the vendor remote when it connects. The remote can take it back at
  any time, and `control_right` returns it to the driver.
- Starts without the robot and waits for it; no packet from the robot for `state_timeout`
  (5 s) counts as a lost link: zero command, diagnostics ERROR, control requested again when the
  robot is back.

**Description** (`l1w_description`)
- xacro URDF from the SolidWorks export: 16 joints (abad, hip, knee, wheel per leg) with meshes.
- Livox MID-360, RealSense D435i and front camera frames from the robot's calibration.
- `check_frames.py` plots the sensor frames over the meshes, to check a calibration.

**Bringup** (`l1w_bringup`)
- One launch for the driver, the description, the Livox MID-360 and the RealSense D435i.
- The camera node respawns when the camera drops out. Color and depth 640 × 480 at 15 fps; the
  depth as a point cloud (decimated to 160 × 120, no texture) for the obstacles below the
  LiDAR. On the Jetson its parameters are `pointcloud__neon_.*` (librealsense's NEON block).

## System

| Part | Address |
|---|---|
| Jetson Orin NX, runs these packages | `192.168.234.234` on the robot network |
| Motion computer (Firefly RK3588) | `192.168.234.1`, UDP `8081` (commands) and `8080` (state) |
| Livox MID-360 | `192.168.123.20`; the Jetson is `192.168.123.19` on that cable |
| RealSense D435i | USB, librealsense's libusb backend |

## Packages

| Package | Holds |
|---|---|
| [`l1w_driver`](l1w_driver) | `l1w_driver_node`, the bridge to the zsibot SDK, and `srv/SetWifi` |
| [`l1w_description`](l1w_description) | xacro URDF (body, Livox MID-360, RealSense D435i, front camera), meshes, RViz view, `check_frames.py` |
| [`l1w_bringup`](l1w_bringup) | `bringup.launch.py`, the Livox and RealSense settings |

`livox_ros_driver2` and `realsense2_camera` are not vendored here. They live in the parent
workspace (the RealSense driver from apt), so every robot package there shares one copy of each.

## Install

Ubuntu 22.04 with ROS 2 Humble (JetPack 6 on the Jetson).

**1. zsibot SDK.** Headers go to `/usr/local/include/zsibot_sdk`, `libzsibot.a` to
`/usr/local/lib`:

```bash
script/setup.sh install   # clone, build and install genisom_L1_sdk
script/setup.sh check     # installed? robot reachable?
```

For another prefix: `ZSIBOT_SDK_ROOT=<prefix> script/setup.sh install`, then
`colcon build --cmake-args -DZSIBOT_SDK_ROOT=<prefix>`.

**2. Workspace.** `livox_ros_driver2` (with Livox-SDK2) must be in the workspace for the bringup:

```bash
cd <your_ws>/src
git submodule add https://github.com/DarmawanRobotics/l1w_ros2.git   # or git clone
cd .. && rosdep install --from-paths src --ignore-src -y --skip-keys livox_ros_driver2
colcon build --packages-up-to l1w_bringup
```

## Usage

```bash
# the whole robot: driver, URDF, Livox, RealSense
ros2 launch l1w_bringup bringup.launch.py
ros2 launch l1w_bringup bringup.launch.py use_camera:=false lidar_xfer_format:=0

# driver and robot_state_publisher only
ros2 launch l1w_driver l1w_driver.launch.py namespace:=l1w robot_ip:=192.168.234.1

# the URDF in RViz, no robot
ros2 launch l1w_description display.launch.py

# sensor frames against the meshes: PNG and a distance table
ros2 run l1w_description check_frames.py --out /tmp/l1w_frames.png
```

Try it in an open area, with the hardware e-stop in reach:

```bash
ros2 service call /l1w/stand_up std_srvs/srv/Trigger
ros2 topic pub -r 20 /l1w/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"   # Ctrl-C: stops
ros2 service call /l1w/sit_down std_srvs/srv/Trigger
```

| `bringup.launch.py` argument | Default | |
|---|---|---|
| `namespace` | `l1w` | namespace of the driver's topics and services |
| `robot_ip` | `192.168.234.1` | motion computer |
| `use_base`, `use_lidar`, `use_camera` | `true` | start the driver, the Livox, the RealSense |
| `lidar_xfer_format` | `1` | `1` Livox CustomMsg (FAST-LIO), `0` PointCloud2 |
| `lidar_config`, `camera_config` | `config/MID360_config.json`, `config/realsense_params.yaml` | sensor settings |

## Interfaces

**Interface contract.** Every `<robot>_bringup` exposes the same names, so the application stack
stays robot-agnostic:

| | Topics | Frame |
|---|---|---|
| base | `<ns>/cmd_vel`, `<ns>/odom`, `<ns>/imu`, `<ns>/joint_states`, `<ns>/battery` | `base_link` |
| lidar | `/livox/lidar`, `/livox/imu` | `livox_frame` |
| camera | `/camera/camera/color/...`, `/camera/camera/depth/color/points` | `camera_link` (TF from the URDF) |

<details>
<summary><b>l1w_driver_node: topics and services</b></summary>

Relative to the namespace (default `l1w`).

| Name | Type | Notes |
|---|---|---|
| `cmd_vel` (sub) | `geometry_msgs/Twist` | scaled to joystick values; zero after `cmd_timeout` |
| `imu`, `imu/rpy` | `sensor_msgs/Imu`, `geometry_msgs/Vector3Stamped` | 50 Hz |
| `odom`, `odom/world_velocity` | `nav_msgs/Odometry`, `geometry_msgs/Vector3Stamped` | SDK odometry with covariances; TF only with `publish_tf` |
| `joint_states` | `sensor_msgs/JointState` | 16 joints, names match the URDF |
| `motor_temperature` | `std_msgs/Float32MultiArray` | 16 motors |
| `battery` | `sensor_msgs/BatteryState` | 1 Hz, `percentage` 0..1, `current` positive while charging, `power_supply_status` CHARGING / FULL / DISCHARGING from the current |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz, status `<ns>/driver`: the contract keys, then modes, versions, speed, Wi-Fi |
| `<command>` (srv) | `std_srvs/Trigger` | `stand_up`, `sit_down`, `move_mode`, `balance_stand_mode`, `lock_mode`, `emergency_stop`, `slow_speed`, `normal_speed`, `fast_speed`, `crawl_forward`, `climbing_high_platform`, `hand_stand`, `unload_squat`, `enter_lab_mode`, `exit_lab_mode`, `enter_entertainment_mode`, `exit_entertainment_mode`, `control_right`, `*_control_right` |
| `set_wifi` (srv) | `l1w_driver/srv/SetWifi` | the result shows in `diagnostics` |

</details>

<details>
<summary><b>l1w_driver_node: parameters</b> (<a href="l1w_driver/config/l1w_driver.yaml">l1w_driver.yaml</a>)</summary>

| Parameter | Default | Meaning |
|---|---|---|
| `robot_ip` | `192.168.234.1` | motion computer |
| `send_port`, `recv_port` | `8081`, `8080` | SDK ports: commands to the robot, state from it |
| `max_vx`, `max_vy`, `max_wz` | `1.0`, `0.5`, `1.5` | m/s and rad/s, the driver's clamp of `cmd_vel` |
| `stick_max_vx`, `stick_max_vy`, `stick_max_wz` | `1.0`, `0.5`, `1.5` | m/s and rad/s that map to a full stick |
| `stick_yaw_axis`, `stick_lateral_axis` | `2`, `1` | joystick channels of turning and strafing (the SDK documentation has them the other way round) |
| `stick_invert_yaw`, `stick_invert_lateral` | `false` | true when the robot turns or strafes the wrong way |
| `cmd_timeout` | `0.5` | s without `cmd_vel` before the sticks return to zero |
| `charging_current_sign`, `charging_current_threshold` | `1`, `0.2` | sign of the SDK's battery current while charging (verify on the robot) and the A below which 100 % counts as FULL; `battery` `power_supply_status` comes from them |
| `release_to_remote_on_exit` | `true` | on shutdown, after the zero command, hand control back to the vendor remote (one request, best effort) |
| `state_timeout` | `5.0` | s without a packet from the robot before the link counts as lost; the SDK cannot tell sooner than 5 s, so a smaller value acts as 5 |
| `auto_control_right` | `true` | request SDK control on connect until the robot confirms it |
| `control_right_retry` | `1.0` | s between those requests |
| `odom_frame`, `base_frame` | `odom`, `base_link` | frames of the odometry message |
| `imu_frame` | `base_link` | frame of `imu` (the SDK's IMU reports in the body frame) |
| `publish_tf` | `false` | broadcast `odom_frame` → `base_frame` from the SDK odometry |
| `control_frequency` | `50` | Hz, joystick updates to the robot |
| `fast_state_rate`, `slow_state_rate` | `50`, `1` | Hz: IMU, odometry and joints; battery and diagnostics |
| `joint_names` | 16 names | SDK order [LF, RF, LR, RR] × [abad, hip, knee, foot], as in the URDF |

</details>

**Control right.** The driver runs as `ROLE_SDK`. The robot streams its state to any client, but
ignores commands and `cmd_vel` until it reports `function_mode=sdk` (see `diagnostics`). With
`auto_control_right` the driver requests control on connect and retries until the robot confirms,
then stops asking, so the vendor remote can still take over. `control_right` (or its older name
`sdk_control_right`) takes control back. Commands other than `emergency_stop` and
`*control_right` are refused while the driver does not hold control.

The SDK accepts one control connection only: never run two nodes that create a `ZsibotExecutor`.
Until the motion computer answers, the SDK logs `model is empty, please wait..`; the driver's
services and `diagnostics` (connected false) are there already, the state topics start once the
robot is.

## Dharma driver contract v1

`l1w_driver_node` gives the [Dharma](https://github.com/DarmawanRobotics/Dharma) stack the
interface of its driver contract v1, relative to the namespace (`robot.driver.namespace`, `l1w`):

| Name | Type | |
|---|---|---|
| `cmd_vel` (sub) | `geometry_msgs/Twist` | body frame; clamped to `max_vx`, `max_vy`, `max_wz`; zero after `cmd_timeout` (0.5 s); ignored while the driver does not hold control |
| `odom` | `nav_msgs/Odometry` | `odom` → `base_link`, body-frame twist, covariances set, 50 Hz; no TF unless `publish_tf: true` |
| `imu` | `sensor_msgs/Imu` | 50 Hz |
| `battery` | `sensor_msgs/BatteryState` | 1 Hz; `percentage` 0..1 (NaN unknown), `voltage`, `current`, `power_supply_status`, `present` |
| `joint_states` | `sensor_msgs/JointState` | 16 joints, names match the URDF |
| `diagnostics` | `diagnostic_msgs/DiagnosticArray` | 1 Hz; status `<ns>/driver` with `connected`, `control`, `mode`, `faults`, `model`, `firmware`; ERROR on a lost link or an active fault, WARN while control is not held |
| `stand_up`, `sit_down` (srv) | `std_srvs/Trigger` | stand ready for `cmd_vel`; lie down |
| `emergency_stop` (srv) | `std_srvs/Trigger` | soft stop; accepted without control |
| `control_right` (srv) | `std_srvs/Trigger` | take motion control from the vendor remote |
| others (srv) | `std_srvs/Trigger` | robot-specific: gaits, speed gears, `sdk_control_right` (alias of `control_right`), `remote_control_right`, ... |

Every service answers `success: false` with the reason (no link, no control). The driver starts
without the robot and waits for it; with no packet from the robot for 5 s it commands zero,
reports ERROR and reconnects by itself; on SIGINT or SIGTERM it sends zero, hands control back
to the vendor remote (`release_to_remote_on_exit`) and exits within 2 s. `charge_state`, `dock`
and `undock` are not offered yet: the charging pile is out of the driver's reach (see
[Charging](#charging)).

**Deviation: link loss after 5 s, not 1 s.** The zsibot SDK's only liveness signal is
`IsConnected()`: true while a packet of any type arrived within 5 s, a timeout hard-coded in
`libzsibot.a`. It exposes no receive time, sequence or callback. A driver-side heartbeat would
need a second UDP socket on the SDK's ports, which the protocol does not provide for (the SDK
already binds the state port, and a second heartbeat sender would be a second client). So the
driver uses `IsConnected()`, and a lost link shows after 5 s.

## Charging

The L1W has a charging pile, but nothing of it reaches the Jetson today:

- The pile talks Bluetooth to the motion computer (RK3588S, `/dev/ttyUSB0`), MAVLink every
  100 ms: charging-pin status (0 not charging, 1 charging), the negative and positive electrode
  contacts, the QR `tag_id`, the fill light. The vendor's platform process (`arc_platform`)
  holds that port.
- The pile charges only after the dog sends `dog_lying_down`; `dog_returning` switches its
  power off and its QR fill lights on (back to unknown after 5 min without `dog_lying_down`);
  `dog_status_unknown` switches lights and power off. The vendor sends these with the scripts
  and the SDK library of `charge_pile_xg_lib_v1.0.3b.zip` (pile hardware V1.1), run on the
  RK3588S; a running script stops the platform's own use of the port.
- The zsibot UDP SDK has none of it: no charge command, and its battery state is current,
  error, percentage, temperature and voltage only. The BMS `work_state` (charging, charger
  inserted) is in shared memory on the RK3588S (`lowlevel.h`, `/bms_shm`), not on the network.
  The vendor's navigation stack (roamerx) publishes `/battery_status` with the status UNKNOWN.

So the driver reports `battery` `power_supply_status` from the sign of the battery current
(`charging_current_sign`, to verify on the robot) and offers no `charge_state`, `dock` or
`undock`: a current sign alone cannot tell docking from charging, and the pile needs commands
only the RK3588S can send.

**Design: a pile bridge on the RK3588S.** A small process on the motion computer, built on the
vendor's pile SDK library, owns `/dev/ttyUSB0` in place of the platform's pile handling and
talks to the Jetson over UDP JSON on the robot network (like the zsibot SDK, its own port):

- out, 10 Hz: `{"type": "pile", "charging": 0|1, "contact_neg": 0|1, "contact_pos": 0|1,
  "tag_id": n, "light": 0|1, "connected": true|false}`;
- in: `{"type": "pile_cmd", "state": "returning" | "lying_down" | "unknown"}`, repeated by the
  bridge to the pile until the next command.

The driver would then, behind a `charge_pile_bridge` parameter (default off):

- publish `charge_state` (latched): `docking` after `dock` until the pile charges, `charging`
  while the charging pin is 1 and both contacts close, `undocking` after `undock` until the dog
  stands, `idle` otherwise, `error` on a lost bridge or a pile that does not charge within a
  timeout after `lying_down`;
- `dock`: send `returning` (the pile lights its tag), Dharma docks on the tag with its own
  docking, then the driver sits the dog down and sends `lying_down`;
- `undock`: send `unknown` (the pile cuts power), then stand the dog up;
- set `battery` `power_supply_status` from the charging pin instead of the current sign.

Still needed from the vendor or the robot: `charge_pile_xg_lib_v1.0.3b.zip` (not in this
repository), whether `arc_platform` may give up `/dev/ttyUSB0` while it runs the motion stack,
and the pile's MAVLink message definition.

## Dharma

The robot runs [Dharma](https://github.com/DarmawanRobotics/Dharma), built at a release tag, with
the config folder `dharma_robots/l1w` (footprint, limits, frames, the driver namespace `l1w`, the
Livox MID-360 and the odometry):

```bash
ros2 launch dharma_bringup robot.launch.py config:=<folder>   # e.g. ~/dharma_robots/l1w
```

This workspace (the driver, the URDF, the Livox and RealSense drivers) builds on its own, next to
Dharma. Start `l1w_bringup` yourself, or let Dharma start it: `robot_driver:=l1w_bringup` (or
`ROBOT_DRIVER=l1w_bringup`) runs its `bringup.launch.py` with the folder's namespace.

- For boot, `scripts/setup.sh install service` (in Dharma) installs `dharma.service`. Point
  `VENDOR_SETUP` at this workspace's `install/setup.bash`, written as an absolute path:
  `DHARMA_ROBOT_CONFIG=~/dharma_robots/l1w VENDOR_SETUP=~/l1w_ws/install/setup.bash scripts/setup.sh install service`.
- DharmaController talks to `dharma_bridge` on the robot. The vendor remote is not needed; keep
  a hardware e-stop. Its action menu lists the folder's `teleop_udp_node.robot_commands`, e.g.
  `[stand_up, sit_down, balance_stand_mode, move_mode, lock_mode, slow_speed, normal_speed,
  fast_speed, control_right, emergency_stop]`.
- The vendor remote can still take control back; **Take control** in DharmaController's action
  menu (`control_right`) hands it to the driver again.
- The vendor autostart runs its own Livox driver and motion stack: stop them before Dharma
  (`/usr/local/bin/robot-launch stop driver-livox forward`). The vendor stack talks `rmw_zenoh`
  on its own domain, apart from the driver and Dharma.
- The RealSense runs through librealsense's libusb backend: the kernel `uvcvideo` module must not
  bind it as well: blacklist `uvcvideo` on the Jetson.
- `scripts/check_driver.py --namespace l1w` (in Dharma) checks the contract on the running robot.

## Develop

CI ([ci.yml](.github/workflows/ci.yml)) runs on every push and pull request:
- builds the three packages with the zsibot SDK in ROS 2 Humble, on x86_64 and on aarch64 like
  the Jetson;
- runs `colcon test`: the ament linters of `l1w_driver` (uncrustify, flake8, pep257, lint_cmake,
  xmllint);
- expands the URDF with several argument sets and checks it with `check_urdf`, and parses every
  launch file;
- runs the unit tests of the driver's contract logic (gtest: clamp and stick mapping,
  diagnostics levels, link watchdog, battery, odometry covariances);
- starts the driver without a robot: it must publish diagnostics (`l1w/driver`, connected
  false), offer `control_right`, and stop within 2 s of SIGINT;
- runs shellcheck on `script/`, flake8 on every Python file, and parses the XML, YAML and JSON
  files.

Work happens on `dev`; `main` follows it. Commits follow
[Conventional Commits](https://www.conventionalcommits.org): `feat(l1w_driver): ...`,
`fix(l1w_bringup): ...`. Format C++ with `ament_uncrustify --reformat l1w_driver`.

The picture at the top is rendered from the URDF and its meshes.

## License

[Apache License 2.0](LICENSE)
