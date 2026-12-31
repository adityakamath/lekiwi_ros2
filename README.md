# Kiwi

[![ROS 2](https://img.shields.io/badge/ROS_2-Kilted-blue?logo=ros)](https://docs.ros.org)
[![CI](https://github.com/adityakamath/lekiwi_ros2/actions/workflows/ci.yml/badge.svg)](https://github.com/adityakamath/lekiwi_ros2/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)

ROS 2 software stack for the Kiwi 3-wheel omnidirectional mobile robot. It provides holonomic drive with odometry, joystick teleoperation, SLAM and Nav2 navigation, motor diagnostics, battery monitoring, spoken status announcements and a MuJoCo simulation.

<img width="1008" height="629" alt="Screenshot 2026-11-24 at 02 19 50" src="https://github.com/user-attachments/assets/4ddb07ce-d0cd-4c84-a147-4717f0dbadfc" />

## ⚠️ Safety and Warnings

**This is a real, motorized robot with no hardwired physical emergency stop.**

The emergency stop is a software service, `/emergency_stop`. Toggle it with the joystick button (**B**) or Foxglove. It tells the hardware interface to stop sending motor commands.

While the emergency stop is on:

- No velocity command is forwarded to the motors.
- `/twist_switch` refuses a mode change.
- `/waypoint_follow` refuses a start.
- `/nav2_send_goal` refuses a goal (`success: false`, with the reason).

The state is the latched topic `emergency_stop_active`.

It is **not** a hardware kill switch. It does not help if the software has hung or crashed, or if the robot lost the connection to the joystick.

This repository is a work in progress and includes experimental and AI-generated content. Expect breaking changes. No warranty, express or implied — see [LICENSE](LICENSE).

## Hardware configuration

The supported robot is the mobile base with its tray, fixed Gemini 2 and optional
sensor assemblies. The default hardware profile enables every assembly.

Edit [`kiwi_bringup/config/hardware.yaml`](kiwi_bringup/config/hardware.yaml)
to match the fitted hardware, then launch normally. All switches default to `true`:

| Setting | Controls |
|---------|----------|
| `lidar` | LD19/LD06 LiDAR; `false` also skips SLAM, Nav2 and the collision monitor, which need `/scan`, so only the EKF runs |
| `imu` | BNO055 IMU; `false` needs `fusion_mode:=odom` |
| `battery_monitor` | INA260 battery monitor and events (real robot only) |
| `rpi5` | Raspberry Pi 5 case mesh |
| `respeaker` | Microphone, control board, speaker, mounts and real-robot audio announcements |
| `vl53l5cx` | VL53L5CX and ToF processing; the shared mounting plate stays while the LiDAR is on |
| `gemini2` | Gemini 2, mount and camera processing |
| `shelf` | Tray and shelf spacers together |

The switches are independent. Bringup passes the selected file to control, Xacro and
MuJoCo generation:

```mermaid
flowchart LR
    H[("hardware.yaml")] --> BR["kiwi_bringup"]
    BR -->|"which drivers and nodes to start"| ST["LiDAR, ToF imager, audio,<br/>battery monitor, Gemini 2, navigation"]
    BR -->|"passes the file"| CT["kiwi_control"]
    CT --> XA["Xacro: the URDF with only<br/>the fitted assemblies"]
    CT --> CTL["which controllers start"]
    CT -->|"sim:=true"| MJ["MuJoCo model generation"]
```

Missing keys use defaults; unknown keys and non-boolean values
are rejected. For another profile, use `hardware_config:=/path/to/hardware.yaml`.
Runtime options such as `sim`, `mission`, `pointcloud` and `joy` remain launch arguments.
An explicit pre-built `mujoco_model` must already match the hardware profile.

## How it fits together

The velocity path. Both sources pass the twist switch and the collision monitor, so the monitor limits teleop as well as Nav2:

```mermaid
flowchart LR
    J["joystick /joy"] --> JT["joy_teleop"]
    JT -->|"/cmd_vel_teleop"| TS["twist_switch_node"]
    N2["Nav2<br/>planner, MPPI, velocity smoother"] -->|"/cmd_vel_smoothed"| TS
    TS -->|"/cmd_vel_presafety"| CM["collision_monitor"]
    CM -->|"/base_controller/cmd_vel"| OD["omni_wheel_drive_controller"]
    OD --> RC["ros2_control"]
    RC --> STS["sts_hardware_interface"]
    STS --> SV["3 STS3215 wheel servos"]
```

Without a LiDAR there is no collision monitor, and the twist switch publishes straight to `/base_controller/cmd_vel`.

Sensors, odometry and frames:

```mermaid
flowchart LR
    WO["wheels<br/>/base_controller/odom"] --> EKF["ekf_node"]
    IMU["BNO055<br/>/imu_sensor_broadcaster/imu"] --> EKF
    EKF -->|"odom -> base_footprint TF<br/>/odometry/filtered"| N2["Nav2"]
    LD["LD06 LiDAR<br/>/scan"] --> SL["slam_toolbox or AMCL<br/>map -> odom TF"]
    LD --> N2
    LD --> CM["collision_monitor"]
    G["Gemini 2<br/>/gemini2/*: color, registered depth<br/>(colored cloud and camera IMU: off by default)"]
    T["VL53L5CX ToF imager<br/>/tof/pointcloud<br/>8x8 points in tof_frame, facing up"]
```

| Term | Meaning |
|------|---------|
| Twist switch | `twist_switch_node` picks the velocity source: joystick (teleop, the start-up state) or Nav2; the **X** button toggles it |
| Collision monitor | Nav2's `collision_monitor`, placed after the switch.<br>It limits both teleop and Nav2 commands.<br>The polygon depends on the direction of travel (see [kiwi_navigation](kiwi_navigation/README.md#collision-monitor)).<br>Hold **R1** to disable its predictive stop |
| Deadman | Hold **L1** for joystick drive commands to be sent |
| `mission` | Navigation mode: `map` (build a map), `slam` or `amcl` (localize on a saved map, `map_name`).<br>With `map` or `slam`, R5 switches between mapping and localization at run time |
| `fusion_mode` | Which sensors the EKF fuses: `base` (wheel odometry and IMU), `imu` or `odom` |
| Tray | Removable shelf and spacers |

## Contents

| Package | Purpose |
|---------|---------|
| [`kiwi_bringup`](kiwi_bringup/README.md) | Top-level launch files that bring up the whole system, the udev rules and the boot services |
| [`kiwi_control`](kiwi_control/README.md) | `ros2_control` setup, controllers, joystick teleop, diagnostics and emergency-stop handling |
| [`kiwi_description`](kiwi_description/README.md) | URDF models and meshes for the mobile base |
| [`kiwi_mujoco`](kiwi_mujoco/README.md) | MuJoCo models generated from the URDF, and a standalone (no ROS) viewer |
| [`kiwi_navigation`](kiwi_navigation/README.md) | Nav2, SLAM (slam_toolbox), localization (AMCL), EKF sensor fusion, maps and waypoint patrol |
| [`kiwi_audio`](kiwi_audio/README.md) | Spoken status announcements (e-stop, mode switching, waypoints, battery) |

The hardware drivers and simulation plugins are submodules under `modules/`.

| Repository | Purpose |
|------------|---------|
| [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) | `ros2_control` interface for the Feetech STS servos |
| [`bno055_hardware_interface`](https://github.com/adityakamath/bno055_hardware_interface) | `ros2_control` interface for the BNO055 IMU |
| [`ldlidar_ros2`](https://github.com/adityakamath/ldlidar_ros2) | LD06 LiDAR driver with bug fixes |
| [`ina260_battery_monitor`](https://github.com/adityakamath/ina260_battery_monitor) | INA260 battery monitor, with threshold events |
| [`ros2_launch_manager`](https://github.com/adityakamath/ros2_launch_manager) | Starts and stops launch files through ROS services. It runs the `mapping` and `amcl` entries in `kiwi_bringup/config/launch_manager.yaml` |
| [`tof_imager_ros`](https://github.com/adityakamath/tof_imager_ros) | VL53L5CX ToF imager driver, a lifecycle node.<br>Its `vl53l5cx_python` library is a nested submodule, installed with pip. It needs I2C, see its README |
| [`mujoco_ros2_plugins`](https://github.com/adityakamath/mujoco_ros2_plugins) | `mujoco_ros2_control` plugins: the simulated `/emergency_stop` service (`sim:=true` only) |
| [`OrbbecSDK_ROS2`](https://github.com/adityakamath/OrbbecSDK_ROS2/tree/lyrical) | Orbbec's ROS 2 driver for the Gemini 2. Needed only for the real camera.<br>It is the `lyrical` branch of a fork of [the upstream driver](https://github.com/orbbec/OrbbecSDK_ROS2). See [`kiwi_bringup`](kiwi_bringup/README.md#gemini-2-driver-real-robot-only) |

## Hardware

| Component | Details |
|-----------|---------|
| Drive | Three Feetech STS3215 servo motors (IDs 7 left, 8 back, 9 right) on one serial bus at 1 Mbaud |
| LiDAR | LD06 (the same device as the LD19; the driver's product name is `LDLiDAR_LD19`) |
| IMU | BNO055 |
| Battery monitor | INA260 current and voltage sensor |
| Microphone array | reSpeaker Flex (XVF3800), for the announcements |
| Camera | Orbbec Gemini 2 on the front bracket (USB) |
| ToF imager | SparkFun VL53L5CX (8×8 zones, 45° field of view), facing up from the rear plate, on the Raspberry Pi's I2C bus |

### udev rules

The real robot needs stable device names for the LiDAR, the servo bus and the reSpeaker (details in [`kiwi_bringup`](kiwi_bringup/README.md#stable-device-names-udev)). Install the rules once per robot, then reconnect the devices or reboot:

```bash
sudo cp kiwi_bringup/udev/99-kiwi.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### Boot services

To start the Zenoh routers and the launch manager at boot, run `kiwi_bringup/systemd/install-services.sh` once ([details](kiwi_bringup/README.md#boot-services-systemd)).

## Installation

Requires ROS 2 Kilted (`ros2_control`, Nav2, slam_toolbox, robot_localization, laser_filters, `joy` and `joy_teleop` are installed by `rosdep` below).

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
cd ~/ros2_ws/src
git clone --branch kilted https://github.com/adityakamath/lekiwi_ros2.git
cd lekiwi_ros2
git submodule update --init modules/sts_hardware_interface modules/bno055_hardware_interface \
  modules/ldlidar_ros2 modules/ina260_battery_monitor modules/ros2_launch_manager
git submodule update --init --recursive modules/tof_imager_ros    # includes its vl53l5cx_python library
git submodule update --init modules/mujoco_ros2_plugins    # only for sim:=true
cd ~/ros2_ws
rosdep install --from-paths src/lekiwi_ros2 --ignore-src -r -y --rosdistro $ROS_DISTRO
colcon build --symlink-install --packages-up-to kiwi_bringup
source install/setup.bash
```

- `rosdep` needs `sudo rosdep init && rosdep update` once. With `-r` it continues past two messages: `ament_python` has no rosdep rule, and `orbbec_camera` is unresolved until you build the driver (below).
- `--symlink-install` links the installed URDF, meshes and configs to the source tree. Edits take effect without a rebuild. Always build with it.
  - Without it, a later `--symlink-install` build fails. `orbbec_camera_msgs` reports `failed to create symbolic link ... Is a directory`.
  - Fix: delete the directory the error names (`build/<pkg>/ament_cmake_python/<pkg>/<pkg>`) and build again.
- **ToF imager (real robot):**
  - Enable I2C on the Raspberry Pi.
  - Install the sensor library into the system Python that ROS uses, for example:

    ```bash
    pip3 install --break-system-packages ./src/lekiwi_ros2/modules/tof_imager_ros/vl53l5cx_python
    ```

    Details are in the [`tof_imager_ros` README](https://github.com/adityakamath/tof_imager_ros#how-to-use).
  - Without it, the ToF node exits at start with `No module named 'vl53l5cx'`. Set `vl53l5cx: false` in `hardware.yaml` to skip it.
  - Not needed for `sim:=true`.
- **Real camera:** build the Orbbec Gemini 2 driver, see [`kiwi_bringup`](kiwi_bringup/README.md#gemini-2-driver-real-robot-only). Initialize `modules/OrbbecSDK_ROS2` as given there, or a workspace-wide `colcon build` fails on it.
- **Simulation (`sim:=true`):** `sudo apt install ros-kilted-mujoco-ros2-control ros-kilted-mujoco-ros2-control-plugins` and `pip install -r kiwi_mujoco/requirements.txt`; see [`kiwi_mujoco`](kiwi_mujoco/README.md#requirements).

Windows is not supported yet.

## Running

Try it in simulation first (no hardware, no camera driver):

```bash
ros2 launch kiwi_bringup kiwi.launch.py sim:=true      # add mujoco_gui:=true for the viewer, mujoco_scene:=home for a furnished apartment
```

Then check it is up and drive it, from a second terminal (`source install/setup.bash` first). The command publishes the same message the joystick sends, and has to repeat because the controller stops after 0.5 s without a command:

```bash
ros2 topic hz /scan                                         # LiDAR; also try /odometry/filtered and /imu_sensor_broadcaster/imu
ros2 topic pub -r 10 /cmd_vel_teleop geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: base_link}, twist: {linear: {x: 0.1}}}"
ros2 topic echo /odometry/filtered --field pose.pose.position   # x increases while it drives
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"   # stop all motors (false releases)
```

On the real robot, install the udev rules above, check the wiring and ports in the [`kiwi_control` configuration](kiwi_control/README.md#configuration), and keep the emergency-stop button (**B**) within reach.

```bash
ros2 launch kiwi_bringup kiwi.launch.py                                   # real robot: base with tray and Gemini 2
ros2 launch kiwi_bringup kiwi.launch.py enable_camera:=false              # same, without the camera driver
ros2 launch kiwi_bringup kiwi.launch.py mission:=map                      # SLAM mapping
ros2 launch kiwi_bringup kiwi.launch.py mission:=amcl map_name:=livingroom1   # localize on a saved map
```

### Launch arguments

The most common arguments for `kiwi.launch.py` (`--show-arguments` lists them all):

| Argument | Default | Description |
|----------|---------|-------------|
| `hardware_config` | `kiwi_bringup/config/hardware.yaml` | Hardware profile; edit the default file or select another YAML |
| `mission` | `""` | Navigation mode: `map` (SLAM mapping), `slam` or `amcl` (localization, needs `map_name`). Empty maps from scratch, or uses AMCL if `map_name` is set |
| `map_name` | `""` | Map to load, e.g. `livingroom1` |
| `wp_loops` | `0` | Waypoint patrol passes per start: `0` loops forever, `N>0` runs `N` passes |
| `use_composition` | `false` | Load the Nav2 nodes into one container (`nav2_container`) instead of one process each. Same node names, parameters and remappings.<br>Off by default on Lyrical: with Nav2 1.5.3 the container hangs on shutdown |
| `fusion_mode` | `base` | Wheel odometry plus IMU; runtime debugging alternatives: `imu`, `odom` |
| `sim` | `false` | Run in MuJoCo instead of on hardware |
| `mujoco_scene` | `flat` | `sim` only: `flat`, `arena`, `home` (furnished apartment with pushable props), `maze`, `none` or a scene file |
| `mujoco_gui` | `false` | `sim` only: show the MuJoCo viewer (headless otherwise, no display or GPU needed) |
| `diagnostics` | `false` | Launch the motor and IMU diagnostics nodes |
| `joy` | `false` | Launch `joy_node` on this device (set `true` if the joystick is plugged in locally) |
| `namespace` | `""` | Robot namespace, e.g. `robot1`; see [Running with a namespace](#running-with-a-namespace) |

Which sensors are fitted comes from `hardware.yaml`:

- With the default profile, bringup starts full navigation and the collision-monitor velocity path. Real sensor drivers and battery monitoring are skipped in simulation.
- Without a LiDAR (`lidar: false`), only the EKF runs and commands go straight to the base.
- Without an IMU (`imu: false`), use `fusion_mode:=odom`.

Camera arguments:

- `enable_camera:=false` skips the real or simulated camera.
- `pointcloud:=true` adds a colored point cloud (off by default).
- `depth_costmap:=true` and `ceiling_costmap:=true` add display-only 3D octomaps. The first uses the depth cloud (needs `pointcloud:=true`), the second the ToF imager.
  - Both are off by default.
  - Nav2 does not use them (see [`kiwi_navigation`](kiwi_navigation/README.md#display-only-3d-maps)).
- Real camera rates are set in `kiwi_bringup/config/gemini2.yaml`: color 10 FPS, depth 5 FPS, camera IMU off. Simulation renders at 5 Hz. See [`kiwi_bringup`](kiwi_bringup/README.md#camera).

### Running with a namespace

```bash
ros2 launch kiwi_bringup kiwi.launch.py namespace:=robot1
```

Every node, topic, service and action moves under `/robot1/`. Every TF frame gets a `robot1/` prefix.

| Without a namespace | With `namespace:=robot1` |
|---|---|
| `/cmd_vel_teleop` | `/robot1/cmd_vel_teleop` |
| `/emergency_stop` | `/robot1/emergency_stop` |
| `/scan` | `/robot1/scan` |
| frame `odom` | frame `robot1/odom` |
| frame `base_footprint` | frame `robot1/base_footprint` |
| frame `map` | frame `robot1/map` |

- All robots share the one global `/tf`, so units on the same network no longer collide.
- With `namespace` empty (the default), nothing changes: same names, same frames.
- Point your tools at the namespaced names. For example: `ros2 service call /robot1/emergency_stop std_srvs/srv/SetBool "{data: true}"`.
- The Foxglove bridge and any remote joystick publisher must use `/robot1/joy` and the other prefixed names too.
- `controller_manager` keeps its status on the global `/diagnostics`, because ros2_control warns about remapping that node.
- In simulation, the sensor frames are prefixed as well.
- The Gemini 2 driver publishes its own TF for the RGB, depth, point cloud and IMU frames. Its `tf_prefix` comes from `namespace`, so they all sit under `robot1/gemini2_link`.

### Joystick

Teleoperation uses a **Steam Deck** as a generic joystick (not through Steam Input). The button and axis numbers below are for that interface.

| Control | Action |
|---------|--------|
| L1 (hold) | Deadman: drive commands are only sent while it is held |
| Left stick | Forward, back and strafe |
| Right stick | Rotate in place |
| B | Toggle emergency stop |
| X | Toggle between teleop and Nav2 control |
| R1 (hold) | Disable the collision monitor's predictive stop |
| Screenshot | Save the current SLAM map |
| Right joystick button (8) | Submit the edited Nav2 target via `/nav2_send_goal` (Nav2 mode only) |
| Y / A / Settings | Record / toggle / reset a waypoint patrol |

`kiwi_audio` announces these (unless `respeaker: false` in `hardware.yaml`).

`joy_teleop` reads `/joy`. To provide it:

- Start `joy_node` on this machine with `joy:=true`.
- Or run `ros2 run joy joy_node` on the machine the joystick is plugged into (same `ROS_DOMAIN_ID`).

For another gamepad:

1. Run `ros2 topic echo /joy`.
2. Note which axis or button each control changes.
3. Edit the numbers in [`base_teleop.yaml`](kiwi_control/config/base_teleop.yaml).

## Simulation

`sim:=true` runs the same launch files against MuJoCo instead of the hardware, headless by default.

- [`kiwi_mujoco`](kiwi_mujoco/README.md) generates the model from the URDF.
- It covers the wheels, IMU, LiDAR, ToF imager, emergency stop and the Gemini 2.
- The battery monitor and audio are not simulated.

## Development

| To do this | Look here |
|------------|-----------|
| Change the launch or add a launch argument | `kiwi_bringup/launch/kiwi.launch.py` (forwards to `kiwi_control/launch/control.launch.py` and `kiwi_navigation/launch/navigation.launch.py`) |
| Change the robot model | `kiwi_description/urdf/` (`base.urdf.xacro`, `base.module.xacro`, the per-sensor `*.module.xacro` files, `base.common.xacro`) |
| Move or re-orient a sensor (LiDAR, IMU, microphones, ToF imager, camera) | the offsets in `kiwi_description/urdf/base.common.xacro`, then regenerate (below) |
| Change joystick buttons or speed limits | `kiwi_control/config/base_teleop.yaml`; `kiwi_navigation/launch/nav2.launch.py` derives the Nav2 overrides from it |

After editing the URDF, regenerate the pre-built files:

```bash
python3 kiwi_description/test/test_urdf_xacro.py --write       # urdf/base.urdf
cd kiwi_mujoco && python3 -m kiwi_mujoco.build_mujoco_models  # MuJoCo models
```

### Tests and lint

Build and source the workspace, then install the test dependencies into the Python environment
used by ROS and colcon:

```bash
# From the workspace root
python3 -m pip install -r src/lekiwi_ros2/requirements-dev.txt
python3 -m pip install -r src/lekiwi_ros2/kiwi_mujoco/requirements.txt
python3 -m pip install -r src/lekiwi_ros2/kiwi_audio/requirements-build.txt
pytest src/lekiwi_ros2/kiwi_*/test -q
```

Keep the ROS `launch_testing` pytest plugin enabled for the full suite. Build the pinned
`sts_hardware_interface` submodule too: mock mode uses that driver, rather than a separate mock
hardware plugin. The control launch test starts the STS driver in mock mode and headless MuJoCo, with physical sensors, camera, diagnostics and the joystick device disabled.

The tests also cover launch wiring, profiles, namespaces, controller startup failure, invalid
velocity commands, navigation services, generated URDF/MJCF consistency and standalone dynamics.
They do not validate physical devices. Missing optional driver packages may skip their specific
checks; review the reported skips.

From the repository root, run the Python and ROS style checks (the ROS tools come from the matching
distro's `ament_flake8`, `ament_pep257` and `ament_lint_cmake` packages):

```bash
ruff check .
ament_flake8 kiwi_*
ament_pep257 kiwi_*
ament_lint_cmake kiwi_*/CMakeLists.txt
```

Ruff excludes the `modules/` submodules, which keep their own lint policies. ROS lint owns import
ordering and class-body spacing. Install `requirements-dev.txt` before linting so local flake8
loads `flake8-class-newline` and checks `CNL100`, as CI does. Use `ruff check` for linting;
`ruff format` removes the blank line before a class's first method and conflicts with this ROS
check. Preserve those blank lines when editing. CI runs the suite and ROS style checks in this branch's matching ROS distro; see
[`.github/workflows/ci.yml`](.github/workflows/ci.yml) for its build and dependency setup.

## License

Apache License 2.0 - See [LICENSE](LICENSE) file.
