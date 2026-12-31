# LeKiwi Bringup

The top-level launch files for LeKiwi. One command starts the whole system (control, navigation, sensors, audio, and the Gemini 2 camera) on the real robot or in the MuJoCo simulation. This package owns `hardware.yaml`, sensor settings, point-cloud compression and the udev rules.

## Contents

| Path | Purpose |
|------|---------|
| `launch/lekiwi.launch.py` | The whole system; includes the other packages' launch files |
| `launch/laser.launch.py` | The LD06 LiDAR driver, with an optional custom scan filter |
| `launch/tof.launch.py` | The VL53L5CX ToF imager (`tof_imager_ros`), configured and activated on start (`lekiwi.launch.py` starts it 20 s after launch) |
| `launch/gemini2.launch.py` | The Orbbec Gemini 2 driver for the base (calls the driver's `reboot_device` if no depth frame arrives within 10 s of start) |
| `config/hardware.yaml` | Fitted assemblies and sensor switches |
| `config/laser.yaml` | LiDAR serial port and settings |
| `config/gemini2.yaml`, `src/pcl_compressor_node.cpp` | Real camera stream settings (resolution, frame rates, depth registration, filters, laser power, optional IMU) and Cloudini compression for the camera cloud |
| `config/tof.yaml` | ToF imager resolution, ranging rate, frame and publish period |
| `config/battery_overrides.yaml` | LeKiwi's overrides on top of the battery monitor's defaults (state file, 5 Hz rate) |
| `config/diagnostic_aggregator.yaml` | The single top-level health view on `/diagnostics_agg` |
| `config/launch_manager.yaml` | The `mapping` and `amcl` entries that `ros2_launch_manager` starts and stops (readiness node, e-stop before stop, battery guard) |
| `udev/99-lekiwi.rules` | Stable device names for the LiDAR and servo bus |
| `systemd/` | Zenoh router and web WebSocket router services, and `install-services.sh` |

## Requirements

Build the packages and drivers described in the [repository installation instructions](../README.md#installation). The C++ point-cloud compressor requires `cloudini_lib`, `cloudini_ros`, `point_cloud_interfaces`, `rclcpp` and `rclcpp_components`; make these packages available in the workspace or underlay before building bringup. Use Cloudini 1.4.0 or newer: it writes the V6 wire format, so the Foxglove Cloudini extension must be 1.4.0 or newer too. The real Gemini 2 driver is built separately below.

## Stable device names (udev)

Real hardware (not `sim:=true`) uses these USB devices at fixed paths:

| Symlink | Device | Used by |
|---------|--------|---------|
| `/dev/ttyLIDAR` | LD06 LiDAR (CP210x USB-UART) | `lekiwi_bringup/config/laser.yaml` (`port_name`) |
| `/dev/ttySERVO` | Feetech STS servo bus | `lekiwi_control/config/urdf_config.yaml` (`serial_port`) |
| reSpeaker Flex ALSA nodes | XVF3800 USB audio | `lekiwi_audio` selects it by ALSA card name; the rule only grants non-root permission and does not rename the card |

Install `udev/99-lekiwi.rules` once per robot (command in the [repository README](../README.md#udev-rules)), then reconnect the devices or reboot. Without it, `/dev/ttyLIDAR` and `/dev/ttySERVO` do not exist and the default serial ports fail to open.

## Running

```bash
ros2 launch lekiwi_bringup lekiwi.launch.py                                       # base with tray and Gemini 2
ros2 launch lekiwi_bringup lekiwi.launch.py mission:=map                          # SLAM mapping
ros2 launch lekiwi_bringup lekiwi.launch.py mission:=amcl map_name:=livingroom1   # localize on a saved map
ros2 launch lekiwi_bringup lekiwi.launch.py sim:=true mujoco_scene:=home         # MuJoCo simulation
ros2 launch lekiwi_bringup laser.launch.py                                        # LiDAR alone
ros2 launch lekiwi_bringup tof.launch.py                                          # ToF imager alone
```

### Launch arguments

The main arguments are in the [repository README](../README.md#launch-arguments). `--show-arguments` lists them all. These are the ones it does not cover:

| Argument | Default | Meaning |
|----------|---------|---------|
| `hardware_config` | `config/hardware.yaml` in this package | Hardware composition profile, forwarded to control and model generation |
| `enable_camera` | `true` | Real or simulated camera publishing on/off; camera geometry remains selected |
| `pointcloud` | `false` | One colored cloud in hardware or simulation; the real driver also starts Cloudini compression. Off by default |
| `depth_costmap` | `false` | Build a 3D octomap from the depth camera cloud, for display (`/depth_costmap/occupied_cells_vis_array`). Starts only when `depth_costmap:=true` and `pointcloud:=true` with the camera. Nav2 does not use it |
| `ceiling_costmap` | `false` | Build a 3D octomap from the ToF imager, for display (`/ceiling_costmap/occupied_cells_vis_array`). Starts only when `ceiling_costmap:=true` and the ToF is enabled (`vl53l5cx: true`, the default); its subscription keeps the sensor ranging. Nav2 does not use it |
| `sts_serial_port`, `use_mock` | `""` | Servo serial port and mock mode; empty uses `lekiwi_control`'s `urdf_config.yaml` |
| `mujoco_model` | `""` | `sim` only: a pre-built MJCF; empty generates one at launch |
| `use_sim_time` | `false` | Use `/clock`; forced on with `sim:=true` |
| `namespace` | `""` | Put the whole robot under `/<namespace>/` with `<namespace>/`-prefixed TF frames; only `lekiwi.launch.py` takes it (see the [repository README](../README.md#running-with-a-namespace)) |

## Configuration

| File | What it sets |
|------|--------------|
| `config/hardware.yaml` | Independent hardware switches; defaults enable every group |
| `config/gemini2.yaml` | The real camera stream: color (10 FPS) and depth (5 FPS) profiles, depth registration, filters, laser power and the optional IMU, plus the Cloudini topics, XYZ resolution (1 cm) and point filtering |
| `config/laser.yaml` | LD06 serial port (`/dev/ttyLIDAR`), baud rate, range and the angle crop. `product_name` is `LDLiDAR_LD19` (the LD06 and LD19 are the same device) |
| `config/tof.yaml` | `tof_imager_ros` parameters: 8x8 or 4x4 resolution, continuous or autonomous mode, ranging rate (10 Hz; max 15 Hz at 8x8), publish period and `frame_id: tof_frame` |
| `config/battery_overrides.yaml` | Only what differs from the battery monitor's own defaults: where the service keeps the persisted charge, and a 5 Hz `battery_state` rate with the charger-detection windows scaled to it (the battery service itself keeps sampling at 20 Hz) |
| `config/diagnostic_aggregator.yaml` | How motor, IMU, patrol and battery diagnostics roll up (with `diagnostics:=true`) |

The rest of the system is configured in the packages that own it; see their READMEs.

## How it works

`lekiwi.launch.py` includes the other packages' launch files and passes the shared arguments on, so each keeps its own defaults. The conditions come from `hardware.yaml` and the launch arguments:

```mermaid
flowchart TD
    L["lekiwi.launch.py<br/>reads hardware.yaml"] --> C["lekiwi_control<br/>control and teleop<br/>(MuJoCo model with sim:=true)"]
    L --> Q{"lidar?"}
    Q -- "true" --> N["lekiwi_navigation<br/>EKF, SLAM or AMCL, Nav2,<br/>waypoint patrol, target tracker"]
    Q -- "false" --> E["EKF only"]
    L -->|"diagnostics:=true"| D["diagnostic aggregator"]
    L --> SQ{"sim:=true?"}
    SQ -- "yes" --> S["nothing more: the sensors come from<br/>MuJoCo plugins, and there is no LiDAR driver,<br/>ToF imager, audio, battery monitor or camera driver"]
    SQ -- "no: real hardware" --> R(("real robot"))
    R -->|"lidar: true"| LD["laser.launch.py<br/>LD06 LiDAR"]
    R -->|"vl53l5cx: true<br/>after 20 s"| T["tof.launch.py<br/>ToF imager"]
    R -->|"respeaker: true"| A["lekiwi_audio"]
    R -->|"battery_monitor: true"| B["ina260_battery_monitor<br/>(battery_nodes, one process)"]
    R -->|"gemini2: true<br/>streaming follows enable_camera"| G["gemini2.launch.py<br/>Gemini 2 driver"]
```

The battery nodes only publish what the `ina260-battery-monitor` systemd service measured (see that package's README); without the service `/battery_state` stays silent. The ToF imager waits 20 s because its start-up stalls the shared I2C bus until the controllers are active.

In simulation, control, the selected navigation path and optional diagnostics run. Enabled simulated sensors come from MuJoCo plugins; real sensor drivers, audio and the battery monitor are skipped. `sim:=true` also forces simulation time and mock hardware. The launch file turns off the controller's own `odom -> base_footprint`; the EKF publishes it.

## Gemini 2 driver (real robot only)

Build [OrbbecSDK_ROS2](https://github.com/adityakamath/OrbbecSDK_ROS2/tree/kilted) from source (Kilted has no apt package). It is the submodule `modules/OrbbecSDK_ROS2`, pinned to a tested commit of a fork that adds a Kilted build fix and the `tf_prefix` parameter this robot's launch file passes. A plain `colcon build` of the workspace builds it.

```bash
sudo apt-get update
sudo apt-get install libgflags-dev nlohmann-json3-dev libgoogle-glog-dev libdw-dev libssl-dev \
  ros-kilted-backward-ros ros-kilted-image-transport ros-kilted-image-transport-plugins \
  ros-kilted-image-publisher ros-kilted-camera-info-manager ros-kilted-diagnostic-updater \
  ros-kilted-statistics-msgs ros-kilted-xacro

cd ~/ros2_ws/src/lekiwi_ros2
git submodule update --init modules/OrbbecSDK_ROS2
cd ~/ros2_ws
rosdep install --from-paths src/lekiwi_ros2/modules/OrbbecSDK_ROS2 --ignore-src -r -y --rosdistro kilted
CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build \
  --packages-select orbbec_camera_msgs orbbec_description orbbec_camera \
  --executor sequential --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
source install/setup.bash
```

Then install the [Orbbec USB rules](https://github.com/orbbec/OrbbecSDK_ROS2#registration-script-required) and reconnect the camera:

```bash
sudo cp src/lekiwi_ros2/modules/OrbbecSDK_ROS2/orbbec_camera/scripts/99-obsensor-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb
```

The real camera is started by `gemini2.launch.py`; `sim:=true` and `enable_camera:=false` do not need the driver.

## ToF imager

The SparkFun VL53L5CX (8×8 zones, 45° field of view) faces up from the rear plate. `tof.launch.py` runs [`tof_imager_ros`](https://github.com/adityakamath/tof_imager_ros) as a lifecycle node with `config/tof.yaml`, configures it and activates it once configured. The 8×8 point cloud is `tof/pointcloud` (`sensor_msgs/PointCloud2`, ranging at the 10 Hz set in `config/tof.yaml`) in `tof_frame`: +z along the sensor's boresight (up), +x to the robot's right and +y forward. The frame's yaw is set in the URDF (see the [description README](../lekiwi_description/README.md#tof-imager)). In simulation the same topic comes from the MuJoCo model (see [`lekiwi_mujoco`](../lekiwi_mujoco/README.md#tof-imager)); the same `vl53l5cx` hardware setting selects it there.

Real robot only, once per robot: enable I2C on the Raspberry Pi and install the sensor library into the system Python that ROS uses (`pip3 install --break-system-packages ./modules/tof_imager_ros/vl53l5cx_python`; the [`tof_imager_ros` README](https://github.com/adityakamath/tof_imager_ros#how-to-use) has the I2C steps). If the node exits at start, `ros2 launch` shows why: `No module named 'vl53l5cx'` means the library is missing from that Python, and `Sensor not alive` means wiring or the I2C address. Check it with:

```bash
ros2 lifecycle get /tof_imager         # active
ros2 topic hz /tof/pointcloud          # published only while something subscribes
```

Set `vl53l5cx: false` in `hardware.yaml` if no sensor is fitted.

The ToF imager starts 20 s after launch, once the controllers are active. It reads the sensor only while `tof/pointcloud` has a subscriber.

## Boot services (systemd)

Three services bring the robot to a state where the web page and clients can start the stack. The battery monitor has its own unit in [`ina260_battery_monitor`](../modules/ina260_battery_monitor/README.md) and the MCP server in [ros2-skill](https://github.com/adityakamath/ros2-skill).

| Service | Runs | Notes |
|---------|------|-------|
| `zenohd.service` | `zenohd`, the router of the ROS 2 graph (`rmw_zenoh_cpp`) | skipped if you already installed a unit of that name |
| `lekiwi-web-router.service` | `systemd/web_router.sh`: an `rmw_zenohd` with WebSocket listeners on port 7582, joined to `zenohd` | listens on the Tailscale address and localhost only, and waits until Tailscale has an address |
| `ros2-launch-manager.service` | [`ros2_launch_manager`](https://github.com/adityakamath/ros2_launch_manager) with `config/launch_manager.yaml`, installed by the manager's own installer | starts and stops `/launch_manager/mapping` and `/launch_manager/amcl`; it has **no authentication**, so anyone who reaches the router can start the stack |

Install once per robot (needs `sudo`; the services run as the user who runs `sudo`, or the user you name):

```bash
sudo lekiwi_bringup/systemd/install-services.sh
sudo -E ros2 run ros2_launch_manager cli install --config $PWD/lekiwi_bringup/config/launch_manager.yaml --env ROS_LOG_DIR=/dev/shm/ros_log --env LEKIWI_ROS2=$PWD
```

Run both from the `lekiwi_ros2` checkout, wherever it is: `LEKIWI_ROS2` tells the `amcl` entry where `lekiwi_navigation/maps` is (set it too when you start the manager by hand). The second command needs the workspace sourced and `RMW_IMPLEMENTATION=rmw_zenoh_cpp` set. Add `--dry-run` to see the unit first. Then remove the old `@reboot` lines for the web router and the launch manager from the crontab (`crontab -e`), or the processes start twice. Check with `systemctl status lekiwi-web-router ros2-launch-manager`. The web router script reads `ROS_DISTRO` (default `kilted`).

## Raspberry Pi 5 system settings

Per-robot operating-system settings (not part of the repository) used on the reference robot, a Raspberry Pi 5 with Ubuntu 24.04 and Kilted:

| Setting | Where | Purpose |
|---------|-------|---------|
| `dtparam=i2c_arm_baudrate=400000` | `/boot/firmware/config.txt` | 400 kHz I2C bus shared by the BNO055, the battery monitor and the ToF imager |
| `usb_max_current_enable=1` | `/boot/firmware/config.txt` | Full USB current for the Gemini 2; use a 5 V / 5 A supply |
| `dtparam=audio=off`, `camera_auto_detect=0` | `/boot/firmware/config.txt` | Disable unused interfaces |
| `rtprio 99` and `memlock unlimited` for the `realtime` group | `/etc/security/limits.d/` | Real-time scheduling for the control loop; for sessions started through Tailscale SSH also set `LimitRTPRIO` and `LimitMEMLOCK` in a systemd drop-in for `tailscaled` |

`config.txt` changes take effect after a reboot. Optionally `export ROS_LOG_DIR=/dev/shm/ros_log` keeps ROS logs in RAM (they are lost on reboot).

## Camera

`gemini2: false` in `hardware.yaml` removes the camera, mount and processing.
`enable_camera:=false` keeps the fitted camera geometry but skips streaming.
The real wrapper requests 640×360 color and 640×400 depth, with color at 10 FPS and depth at 5 FPS, all from `config/gemini2.yaml`;
simulation uses the plugin YAML rate (5 Hz).
`config/gemini2.yaml` also sets `depth_registration` (on: depth is aligned to color; off: depth keeps its own size), `enable_noise_removal_filter`, `enable_frame_sync`, `enable_ldp`, `enable_imu` and `laser_energy_level` (IR projector power, -1 = device default); all are required. `pointcloud:=true` needs `depth_registration: true` and the launch stops with an error otherwise.

The Gemini 2 also has an accelerometer and gyroscope, off by default. Set `enable_imu: true` in `config/gemini2.yaml` and relaunch to get raw samples (`sensor_msgs/Imu`, no orientation) on `/gemini2/gyro_accel/sample`, in `gemini2_accel_gyro_optical_frame`.

`pointcloud:=true` enables `/gemini2/depth_registered/points`. On real hardware
it also starts `PCLCompressorNode`, which drops invalid/duplicate voxel points,
compresses XYZ at 1 cm resolution while preserving RGB, and publishes Cloudini
messages on `/gemini2/depth_registered/points/compressed`. One encoder serves the whole stream, so it reuses its choices between clouds. Its settings are in
`config/gemini2.yaml`. Simulation publishes the raw colored cloud without
this compressor. Direct `gemini2.launch.py` calls additionally accept
`pointcloud_decimation` (default 2), `serial_number` and `usb_port`.

Stop the launch with a single Ctrl-C and let it exit. The driver lists 1280×800, 640×400, 424×266 and 320×200 as depth sizes, and the published depth is the color size either way.

To run LeKiwi with the default Gemini 2 geometry but no real camera streaming:

```bash
ros2 launch lekiwi_bringup lekiwi.launch.py enable_camera:=false
```

## Checking CPU use

A bare `lekiwi.launch.py` command reads `hardware.yaml` and starts the configured hardware plus navigation. The default file enables every group. `fusion_mode` defaults to `base` (wheel odometry and IMU); set `fusion_mode:=odom` when `imu: false`.

On the robot, wait for startup to settle, then list the busiest processes and the running nodes:

```bash
ps -eo pid,pcpu,comm,args --sort=-pcpu | head -30
ros2 node list
```

Look for `orbbec_camera`, `slam_toolbox`, `nav2_container` (all the Nav2 nodes with the default `use_composition:=true`, or the separate Nav2 processes with `false`), `battery_nodes` and `laser_scan_filter_chain`. To compare configurations, launch the same navigation stack, camera driver, laser filter, audio and battery components at the same camera rate.

## Tests

```bash
pytest test -q
```

The tests inspect launch arguments, profile forwarding, namespaces, LiDAR/IMU/battery selection,
navigation and battery startup wiring, camera processing and explicit LiDAR filter paths without
starting physical drivers. `test/launch_snapshot.py` is test support only and uses the public ROS
parameter-file API. Boolean launch options use ROS launch conditions (`true`/`false` or `1`/`0`);
invalid values fail during launch setup. See [Tests and lint](../README.md#tests-and-lint) for the
workspace setup and lint commands, and [control tests](../lekiwi_control/README.md#tests) for live
mock/simulator startup coverage.

Configure robot composition only in
[`config/hardware.yaml`](config/hardware.yaml).
It selects the fitted assemblies. Launch normally after editing it; no hardware flags are needed. See
[Configure the robot](../lekiwi_description/README.md#configure-the-robot).

With the default profile, the LiDAR, BNO055 IMU and (on the real robot) battery monitoring run, and the velocity
path passes through the collision monitor. `lidar: false` skips the LiDAR driver, SLAM, Nav2 and the collision monitor, leaving only the EKF; commands then go straight to the base. `imu: false` needs `fusion_mode:=odom`. `battery_monitor: false` skips the battery nodes.

The SparkFun sensor and Gemini 2 currently have one supported model each. To add
another sensor on the shared plate, replace its sensor mesh/frame and driver
integration together. A replacement camera needs its own mesh, mount, frames and
driver configuration; disabling `gemini2` removes both camera and mount. No
replacement model choices are exposed until their assets and drivers are added.
