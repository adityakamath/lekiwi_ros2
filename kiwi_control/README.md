# Kiwi Control

The `ros2_control` setup for Kiwi: the wheel and IMU controllers, joystick teleop, the small nodes that make the joystick buttons and Nav2 share the drive safely, and the launch files that bring it all up on real hardware or in the MuJoCo simulation.

## Contents

| Path | Purpose |
|------|---------|
| `launch/control.launch.py` | The control stack: `robot_state_publisher`, the controller manager, the controllers, teleop and the support nodes; simulation extras with `ros2_control_hardware_type:=mujoco` |
| `launch/teleop.launch.py` | Joystick teleop (`joy_teleop`) on its own |
| `config/base_teleop.yaml` | Joystick mappings and speed scales shared with Nav2 |
| `config/urdf_config.yaml` | Servo serial port, motor IDs, mock mode, servo speed profile |
| `config/control.yaml` | Controller manager (20 Hz), the drive controller and its wheel geometry |
| `config/twist_switch.yaml`, `toggles.yaml`, `collision_toggle.yaml` | The support nodes below |
| `config/bno055_diagnostics.yaml` | IMU diagnostics |
| `kiwi_control/` | The support nodes: `twist_switch_node`, `bool_toggle_node`, `collision_toggle_node`, run together as `control_support_node` |

## Requirements

- ROS 2 Kilted with `ros2_control`, `ros2_controllers` (`omni_wheel_drive_controller`, `joint_state_broadcaster`, `imu_sensor_broadcaster`), `joy` and `joy_teleop`.
- The hardware interfaces [`sts_hardware_interface`](https://github.com/adityakamath/sts_hardware_interface) and [`bno055_hardware_interface`](https://github.com/adityakamath/bno055_hardware_interface), from `modules/`.
- For `ros2_control_hardware_type:=mujoco`: `kiwi_mujoco` and the [simulation packages](../kiwi_mujoco/README.md#requirements).

## Running

```bash
ros2 launch kiwi_control control.launch.py                                   # base with tray and Gemini 2, real hardware
ros2 launch kiwi_control control.launch.py use_mock:=true                    # mock wheel motors; sensors still follow hardware.yaml
ros2 launch kiwi_control control.launch.py ros2_control_hardware_type:=mujoco   # MuJoCo (normally started through kiwi_bringup with sim:=true)
ros2 launch kiwi_control teleop.launch.py                                    # joystick teleop alone
```

`kiwi_bringup` normally starts this for you. Control alone publishes `odom -> base_footprint` from wheel odometry; `kiwi_bringup` turns it off (`enable_odom_tf:=false`); the EKF publishes it then. The `joy` node is only started with `joy:=true`; otherwise run `ros2 run joy joy_node` on whichever machine has the joystick.

### Launch arguments

| Argument | Default | Meaning |
|----------|---------|---------|
| `hardware_config` | bringup hardware profile | Fitted assemblies and interfaces; passed to Xacro and MuJoCo |
| `enable_camera` | `true` | Start simulated camera plugin and processing nodes; geometry stays in URDF/MJCF |
| `pointcloud` | `false` | Publish one colored simulation cloud (off by default) |
| `sts_serial_port` | `""` | Servo serial port; empty uses `urdf_config.yaml` |
| `use_mock` | `""` | `true` or `false`; empty uses `urdf_config.yaml` |
| `diagnostics` | `false` | Also start the motor and IMU diagnostics nodes |
| `enable_odom_tf` | `true` | Publish `odom -> base_footprint` from wheel odometry |
| `joy` | `false` | Start `joy_node` on this device |
| `use_sim_time` | `true` for `mujoco`, otherwise `false` | Use `/clock` instead of system time; may be overridden explicitly |
| `ros2_control_hardware_type` | `real` | `real` or `mujoco` |
| `mujoco_scene`, `mujoco_model`, `mujoco_headless` | `flat`, `""`, `false` | `mujoco` only: scene (`flat`, `arena`, `home`, `maze`, `none` or a file), a pre-built MJCF (empty generates one at launch), and whether to skip the viewer |

## Configuration

Robot composition comes from [`hardware.yaml`](../kiwi_bringup/config/hardware.yaml).
Control loads that file, expands `kiwi_description/urdf/base.urdf.xacro` and
starts the wheel controller and joint-state broadcaster. The BNO055 broadcaster
runs when `imu: true`; the simulated Gemini IMU broadcaster requires the camera
and streaming to be enabled. Motor/IMU hardware diagnostics run only on real hardware.

**`urdf_config.yaml`** sets the serial port, wheel IDs (7/8/9), mock mode and
servo profile. Its `internal_control_period` is 10; direct Xacro has a default of 20.
`sts_serial_port` and `use_mock` can override the file at launch.

`proportional_acc_max` is the wheel servos' acceleration, and also their deceleration:

| Value | Stop from 0.2 m/s | 90° spin |
|---|---|---|
| 25 | takes 0.9 s and coasts 11 cm (a deceleration of 0.2 m/s²) | overshoots by 17° |
| 100 (about 0.8 m/s²) | coasts 4 cm | overshoots by 10° at 0.8 rad/s |

**`base_teleop.yaml`** maps `/joy` to drive commands and services. Its axis-scale
magnitudes supply the base speed limits to Nav2 and standalone simulation.
Teleop loads this single file. `joy:=true` starts a local `joy_node`; otherwise
run the joystick publisher externally.

**`gemini2_imu_broadcaster.yaml`** configures the simulation-only camera IMU broadcaster. It reads sensor interfaces supplied by `mujoco_ros2_control`, separately from the base BNO055 broadcaster. With streaming enabled, it publishes `/gemini2/gyro_accel/sample`.

**Start-up.** `control.launch.py` registers the startup handlers before starting the control host.
Controllers start one after another, each only when the previous spawner exits successfully
(concurrent loads race in the controller manager). Any spawner failure shuts down the launch
stack, including a parent launch that included `control.launch.py`, even if the final spawner
fails. Exits during an already requested shutdown do not start more controllers:

```mermaid
flowchart LR
    CM["controller manager<br/>starts"] --> J["joint_state_broadcaster"]
    J --> B["base_controller"]
    B --> I["imu_sensor_broadcaster<br/>if imu: true"]
    I --> G["gemini2_imu_broadcaster<br/>MuJoCo with the camera enabled"]
    G --> SI["state_interfaces_broadcaster<br/>real hardware with diagnostics:=true"]
```

With `diagnostics:=true` on the real-hardware path, motor diagnostics (and IMU diagnostics with
`imu: true`) start alongside the control stack, without a fixed delay. Their data arrives as the
hardware and broadcasters become available.

**`control.yaml`** sets the controller manager and the `OmniWheelDriveController`: three wheels at 60°, 180° and 300°, robot radius and wheel radius. The MuJoCo model reads its wheel geometry from here too. The controller enforces no speed limits.

Button **8 (right joystick press)** calls `/nav2_send_goal` (`std_srvs/srv/SetBool`, `data: true`), with no L1 modifier. The target node accepts it only in Nav2 mode with an initialized target and no pending or active goal, and not while the emergency stop is on.

## How it works

### If the computer stops talking

The wheel servos run with a dead man's switch (`velocity_deadman`, 0.4 s, in `kiwi_description/urdf/base.control.xacro`; see the `sts_hardware_interface` README). Each keeps only that much travel queued, so the wheels stop by themselves if the computer hangs or browns out, or `ros2_control_node` freezes or dies. This is besides the controller's `cmd_vel_timeout` and the emergency stop, which both need that program to be running. Tested with the program frozen and killed, not with a hung or unpowered computer. It does not replace a power switch.

Velocity commands take one path:

- `joy_teleop` publishes on `/cmd_vel_teleop`.
- Nav2 publishes on `/cmd_vel_smoothed`.
- `twist_switch_node` forwards whichever is selected to `/cmd_vel_presafety`.
- Nav2's collision monitor sits after it and forwards to the controller. It covers teleop and autonomous goals.
- Control-only runs still need the separately launched collision monitor.

The support nodes run together in one process:

| Node | What it does |
|------|--------------|
| `twist_switch_node` | Selects between teleop and Nav2 commands through the `/twist_switch` service, and drops commands containing NaN or infinity.<br>While the emergency stop is on (the latched `emergency_stop_active` topic, parameter `estop_status_topic`; empty switches the check off), it refuses a switch (`success: false`) and forwards nothing, so no command waits for the release |
| `bool_toggle_node` | Turns a joystick button press into a toggle: `/emergency_stop`, `/twist_switch`, `/waypoint_follow` and `/localization` flip on each press, and stay in sync when the services are called from elsewhere.<br>A toggle with `publish_status_topic` also publishes its state as a latched `Bool` (`toggles.yaml` sets `emergency_stop_active` for the e-stop).<br>Once a target service is up and has not been called, it sends its `initial_state` once, so the state is readable at start-up (`<service>/service_event` replays it). `send_initial_state: false` skips this where a call has an effect, as for `/localization`.<br>A slow target does not hold up the other toggles |
| `collision_toggle_node` | While the R1 button is held, disables the collision monitor's predictive stop; releasing it re-enables it |

What the joystick buttons call. Four of them go through `bool_toggle_node`; the others call the target service directly; R1 only acts while held:

```mermaid
flowchart LR
    subgraph via["through bool_toggle_node: each press flips the state"]
        direction LR
        B["B"] --> TB["emergency_stop_toggle"] --> ES["/emergency_stop<br/>hardware interface"]
        X["X"] --> TX["twist_switch_toggle"] --> TW["/twist_switch<br/>twist_switch_node"]
        A["A"] --> TA["waypoint_follow_toggle"] --> WF["/waypoint_follow<br/>waypoint_recorder_node"]
        R5["R5"] --> TL["localization_toggle"] --> LO["/localization<br/>map_saver_node"]
    end
    subgraph direct["called directly by joy_teleop"]
        direction LR
        Y["Y"] --> RW["/record_waypoint"]
        SE["Settings"] --> RS["/reset_waypoints"]
        RJ["Right joystick press (8)"] --> SG["/nav2_send_goal"]
        L5["L5"] --> SM["/save_map"]
    end
    R1["R1 (held)"] --> CT["collision_toggle_node"]
    CT -->|"FootprintApproach.enabled = false<br/>back to true on release"| CMON["collision_monitor"]
```

Service events are visible:

- ROS publishes the calls and results of a service on the hidden topic `<service>/_service_event`. Clients such as the Foxglove bridge skip it unless started with `include_hidden:=true`.
- The launch files remap every event topic of the stack to `<service>/service_event`, on the nodes that publish them and on those that read them. The services are `/emergency_stop`, `/twist_switch`, `/waypoint_follow`, `/record_waypoint`, `/reset_waypoints`, `/save_map`, `/nav2_send_goal` and the battery services.
- The rule is relative, so it follows the robot's namespace. The names are in `kiwi_control/service_events.py`.
- A node you start by hand needs `-r <service>/_service_event:=<service>/service_event`.

In `mujoco` mode the launch file uses `mujoco_ros2_control`'s own control node, which runs the simulation in the same process, generates the model with `kiwi_mujoco` and adds the simulated LiDAR filter, the ToF cloud rotation, the camera helpers and the ground-truth pose. See the [`kiwi_mujoco` README](../kiwi_mujoco/README.md).

## Tests

```bash
pytest test -q
```

`test/test_mock_control_launch.py` launches the actual control stack with both STS mock and headless MuJoCo.
It disables physical sensors and checks active controllers and wheel joint feedback. Other tests
cover profile forwarding, simulation-clock defaults, spawner success/failure and nonfinite velocity
commands. Mock wheel mode alone does not disable physical sensors: their selection still comes
from the hardware profile. See [Tests and lint](../README.md#tests-and-lint) for the required build,
ROS pytest plugin and lint commands.

Configure robot composition only in
[`kiwi_bringup/config/hardware.yaml`](../kiwi_bringup/config/hardware.yaml).
It selects the fitted assemblies. Launch normally after editing it; no hardware flags are needed. See
[Configure the robot](../kiwi_description/README.md#configure-the-robot).
