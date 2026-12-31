# Kiwi Navigation

Navigation for Kiwi: sensor fusion, mapping, localization, path planning and patrol. It runs:

- [robot_localization](https://github.com/cra-ros-pkg/robot_localization) for the odometry
- [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) or AMCL for the map
- [Nav2](https://docs.nav2.org/) for planning and control
- a service-driven waypoint patrol, a map saver and an editable [Nav2 target](#nav2-target-tracker)

## Contents

| Path | Purpose |
|------|---------|
| `launch/navigation.launch.py` | The entry point: forwards the shared arguments to the three launch files below, and starts the display-only 3D maps |
| `launch/ekf.launch.py` | The EKF that publishes `odom -> base_footprint` and `/odometry/filtered` |
| `launch/slam.launch.py` | slam_toolbox (mapping or localization), or a map server with AMCL |
| `launch/nav2.launch.py` | The Nav2 nodes, waypoint nodes and zone-filter mask servers; derives MPPI, behavior-server and velocity-smoother speed limits from `kiwi_control/config/base_teleop.yaml` and applies them after the base parameters |
| `config/robot_localization/` | EKF settings, one file per fusion mode |
| `config/nav2/` | Nav2 (`nav2.yaml`), AMCL, slam_toolbox, map saver, waypoint recorder, Nav2 target and display-only octomap (`sensor_octomaps.yaml`) settings |
| `kiwi_navigation/` | `map_saver_node`, `waypoint_recorder_node` and `nav2_target_node` |
| `kiwi_navigation/util_tf_on_demand.py` | `lookup_transform()`: one `map` <- `base_footprint` lookup through a short-lived TF listener, used by the map saver and waypoint recorder so idle nodes do not decode every `/tf` message (the EKF alone publishes at 30 Hz) |
| `maps/` | Saved maps, one folder each (not committed) |

## Requirements

ROS 2 Kilted with `navigation2`, `nav2_bringup`, `slam_toolbox` and `robot_localization`, and Pillow (`python3-pil`) for the map saver. Full navigation expects `/scan`, `/base_controller/odom` and the BNO055 IMU, and sends velocity commands through `kiwi_control`'s twist switch and collision monitor path.

## Running

`kiwi_bringup` starts full navigation when the profile has a LiDAR, and only the EKF when `lidar: false`. The default EKF fuses wheel odometry and IMU; with `imu: false` set `fusion_mode:=odom`, and `fusion_mode` remains a runtime override. [`hardware.yaml`](../kiwi_bringup/config/hardware.yaml) selects the fitted assemblies.

To run full navigation on its own:

```bash
ros2 launch kiwi_navigation navigation.launch.py mission:=map                        # map the room with SLAM
ros2 launch kiwi_navigation navigation.launch.py mission:=amcl map_name:=livingroom  # localize on a saved map
ros2 launch kiwi_navigation navigation.launch.py mission:=slam map_name:=livingroom  # localize, and keep extending the map
```

### Launch arguments

| Argument | Default | Meaning |
|----------|---------|---------|
| `fusion_mode` | `base` | `base`: wheel odometry and IMU; `imu`: IMU only; `odom`: wheel odometry only (needed without an IMU) |
| `mission` | `""` | `map`: map from scratch; `slam`: localize with slam_toolbox on a saved map; `amcl`: localize with AMCL on a saved map. Empty maps from scratch, or uses AMCL if `map_name` is set |
| `map_name` | `""` | Folder under `maps/`; also loads that map's zone masks |
| `wp_loops` | `0` | Waypoint patrol passes per start: `0` loops forever, `N>0` runs `N` passes |
| `use_composition` | `true` | Load the Nav2 nodes into one container (`nav2_container`) instead of one process each (`false` runs them separately); same node names, parameters and remappings |
| `diagnostics` | `false` | Publish the patrol status on `/diagnostics` |
| `costmaps` | `""` | Display-only 3D maps to start, comma-separated: `depth_costmap`, `ceiling_costmap` (see [Display-only 3D maps](#display-only-3d-maps)); `kiwi.launch.py` sets it from its `depth_costmap` and `ceiling_costmap` arguments |
| `frame_prefix` | `""` | TF frame prefix of those maps, e.g. `robot1/` |
| `use_sim_time` | `false` | Use `/clock` instead of system time |

`nav2.launch.py` also takes `params_file` (default `config/nav2/nav2.yaml`), `autostart` and `log_level`.

## Configuration

| File | What it sets |
|------|--------------|
| `config/nav2/nav2.yaml` | Controller (MPPI), planner (SmacPlanner2D), recoveries, costmaps and inflation, the velocity smoother and the collision monitor |
| `config/nav2/slam_toolbox.yaml`, `amcl.yaml` | Mapping and localization |
| `config/nav2/waypoint_recorder.yaml` | Patrol loops and how often a failing waypoint is retried before it is dropped |
| `config/nav2/map_saver.yaml` | The map saver's timeout |
| `config/nav2/nav2_target.yaml` | The Nav2 target's frames, publish rate, command timeout, 2× motion scales and marker |
| `config/robot_localization/ekf*.yaml` | Which measurements the EKF fuses in each `fusion_mode` |

**Speed limits.**

- The joystick axis scales in `kiwi_control/config/base_teleop.yaml` set the speed limits.
- `nav2.launch.py` reads their absolute values from the installed `kiwi_control` package. It overrides the MPPI, behavior-server rotation and velocity smoother limits after loading `params_file`. This also applies to custom parameter files, so launch through `nav2.launch.py`.
- `nav2.yaml` may lower the spin speed below the yaw limit with `behavior_server.max_rotational_vel` (0.4 rad/s). The launch applies the smaller of the two. A spin stops late by about its speed times 0.25 s: at 0.8 rad/s a 90° spin overshot by 10°, at 0.4 rad/s by 3 to 5°.
- Keep acceleration and controller tuning in `nav2.yaml`.
- After changing the teleop scales, rebuild `kiwi_control` (if you use a copied install) and restart the stack.
- Negative scales invert axes. Zero or non-finite scales and nonzero offsets are rejected.

**Update rates.**

| Component | Rate |
|---|---|
| EKF | 30 Hz, with `predict_to_current_time: true` |
| Nav2 controller (MPPI) | 10 Hz (`model_dt` 0.1; 20 Hz with 0.05 stalled it at about 0.01 m/s) |
| Behavior server and waypoint follower | 20 Hz |
| Local costmap | 10 Hz |
| `nav2_target_node` | 30 Hz while the target or the robot moves, 5 Hz at rest |

**Composition.** With `use_composition:=true` the container loads `params_file`, so the nodes have the same parameters as when run separately; `waypoint_recorder_node` and `nav2_target_node` always run as their own processes.

**Inflation.** The local and global inflation radii are 0.20 m and 0.25 m, and the robot radius is 0.17 m. `inflation_radius` is measured from the obstacle to the robot centre. At start-up Nav2 Kilted's SmacPlanner2D may log an optimization warning about non-circular footprints; this is expected.

### Maps and zones

Saving a map (the `/save_map` service, bound to L5):

- It writes over the current map. If there is no current map, it writes a new timestamped folder under `maps/`.
- A map folder holds the map, the SLAM pose graph, the robot's pose for localization start-up, and a `filters/` folder with placeholder masks.
- Use the folder name as `map_name`. Rename it first if you like.
- No-go and speed-limited zones are the images `filters/keepout_mask.pgm` and `speed_mask.pgm`. They start as no-op placeholders. Edit them in an image editor to add zones.
- Maps are not committed to the repository.

When `/save_map` writes over a map, the old files move to `<map>/previous/<timestamp>/`. To start another map, clear the current one and save.

### Mapping, localization and clearing at run time

With `mission:=map` or `mission:=slam`, `map_saver_node` can change what slam_toolbox does without a restart of the stack. Only one slam_toolbox process runs at a time. These services do not exist with AMCL.

| Interface | Type | What it does |
|---|---|---|
| `/localization` | `std_srvs/SetBool` | `true`: saves the map, then replaces the mapping node with the localization node at the current pose. `false`: goes back to mapping on the same map. R5 toggles it |
| `/clear_map` | `std_srvs/Trigger` | While mapping: starts an empty map; saved files stay. While localizing: loads the saved map again and drops the recent scans |
| `/map_status` | `std_msgs/String`, latched | Mode, current map name, last result and its time |

Each of these stops navigation first where the map changes. `/save_map` works while mapping only; while localizing it answers that it cannot save. A pose graph from an older slam_toolbox release may not load; slam_toolbox then starts with an empty map, so check the map before you save over it.

## How it works

```mermaid
flowchart LR
    W["wheel odometry<br/>/base_controller/odom"] --> EKF["EKF<br/>robot_localization"]
    I["BNO055 IMU"] --> EKF
    EKF -->|"odom -> base_footprint TF<br/>/odometry/filtered"| N2["Nav2<br/>planner, MPPI, velocity smoother"]
    L["LiDAR /scan"] --> SL["slam_toolbox or AMCL"]
    SL -->|"map -> odom TF"| N2
    L --> N2
    N2 -->|"/cmd_vel_smoothed"| SAFE["twist switch, then collision monitor<br/>(kiwi_control)"]
```

Which of slam_toolbox and AMCL runs, and what it needs, follows from `mission` and `map_name`:

```mermaid
flowchart TD
    S["mission, map_name"] --> E{"mission empty?"}
    E -- "yes, map_name set" --> AMCL
    E -- "yes, no map_name" --> MAP
    E -- "no" --> W{"mission"}
    W -- "map" --> MAP["slam_toolbox mapping from scratch<br/>+ map_saver_node"]
    W -- "slam" --> NS["needs map_name and a saved<br/>.posegraph, or the launch stops"]
    NS --> LOC["slam_toolbox localization on the saved map,<br/>keeps extending it + map_saver_node"]
    W -- "amcl" --> NA["needs map_name and a saved map,<br/>or the launch stops"]
    NA --> AMCL["map_server + AMCL<br/>static map, no extension, no map_saver_node"]
```

With the default hardware profile:

- The EKF fuses wheel odometry and the IMU into `/odometry/filtered`.
- With no map, slam_toolbox builds one and publishes `map -> odom`. With a saved map, slam_toolbox (which can keep extending it) or AMCL localizes on it.
- Nav2 then plans and drives. Its velocity commands go through the safety path described in the [`kiwi_control` README](../kiwi_control/README.md#how-it-works): the twist switch, then the collision monitor.

### Collision monitor

The `collision_monitor` in `config/nav2/nav2.yaml` is the last stop before the base: it sits after the twist switch, so it limits both teleop and Nav2. Its one polygon, `FootprintApproach`, is a holonomic `velocity_polygon` with the `approach` action: it predicts 0.8 s ahead and slows or stops the robot before a scan point enters the polygon.

The polygon depends on the direction of travel, so an obstacle beside or behind the robot cannot block a move away from it (a strafe to the left with an obstacle on the right works):

| Travel direction (45° sectors) | Polygon checked |
|---|---|
| forward, left, backward, right | the half of the robot square that leads |
| forward left, forward right, backward left, backward right | an L-shape: both leading halves |
| no linear motion (below 0.03 m/s) | a tiny square (±0.03 m) at the robot centre, so the robot can turn in place in a tight space |

A turn in place is therefore not checked against obstacles beside the robot; the corners of the robot square sweep about 0.24 m. The polygon keeps the name `FootprintApproach` because the R1 bypass in `kiwi_control` toggles `FootprintApproach.enabled`. `test/test_navigation_config.py` checks the sectors and that each reaches the robot's edge.

The waypoint patrol is driven by three `SetBool` services, bound to joystick buttons in `kiwi_control`:

| Service | What it does |
|---------|--------------|
| `/record_waypoint` | Records the robot's current pose as the next waypoint; while patrolling, it joins at the start of the next loop. The markers are latched, so a late viewer also gets them |
| `/waypoint_follow` | `true` starts or resumes the patrol (looping per `wp_loops`), `false` pauses it. A start is refused while the emergency stop is on (`emergency_stop_active`); a pause is always accepted |
| `/reset_waypoints` | Cancels the patrol and clears all waypoints |

```mermaid
stateDiagram-v2
    [*] --> Stopped
    Stopped --> Patrolling: /waypoint_follow true (needs waypoints)
    Patrolling --> Stopped: /waypoint_follow false, all passes done, or /reset_waypoints
    Patrolling --> WaitingToResume: a leg fails, or another goal takes /navigate_to_pose
    WaitingToResume --> Patrolling: /navigate_to_pose is free again
    WaitingToResume --> Stopped: /waypoint_follow false, or /reset_waypoints
```

- A list with one waypoint is driven to once, not looped.
- Stopping keeps the waypoints and the position, so the next start continues at the same waypoint. `/reset_waypoints` forgets both.
- A goal sent from RViz or Foxglove during a patrol is treated as a detour. The patrol resumes afterwards.
- A waypoint that fails repeatedly is dropped.
- With `diagnostics:=true`, the patrol's progress is published on `/diagnostics`.

## Display-only 3D maps

`depth_costmap` and `ceiling_costmap` are launch arguments of `kiwi.launch.py`. Both are `false` by default, so pass `depth_costmap:=true` or `ceiling_costmap:=true`.

- They start from `navigation.launch.py` (its `costmaps` argument): one `octomap_server` per map, building a 3D occupancy map (OctoMap) in `odom` from a point cloud.
- Nav2's planner, controller and collision monitor read neither. They use the LiDAR scan and the EKF only (`test_sensor_costmaps.py` checks this).
- Settings are in `config/nav2/sensor_octomaps.yaml`.

Each map publishes, under its namespace (`/depth_costmap`, `/ceiling_costmap`):

| Topic | Type | Use |
|---|---|---|
| `occupied_cells_vis_array` | `visualization_msgs/MarkerArray` | the voxels as cubes (Foxglove 3D panel) |
| `octomap_point_cloud_centers` | `sensor_msgs/PointCloud2` | the occupied voxel centres |
| `octomap_binary`, `octomap_full` | `octomap_msgs` | the octree, for other nodes |
| `projected_map` | `nav_msgs/OccupancyGrid` | a flat view of the same map |

- **depth_costmap** is built from `gemini2/depth_registered/points` out to 2 m at 5 cm voxels (about a fifth of one Pi core). Started when `depth_costmap:=true` and `pointcloud:=true` with the camera.
- **ceiling_costmap** is built from `tof/pointcloud` (the VL53L5CX, up to 4 m) at 10 cm voxels. Started when `ceiling_costmap:=true` and the ToF is enabled (`vl53l5cx: true`, the default); its subscription keeps the sensor ranging.

**Moving the ToF imager.** Points are placed through TF, so only the sensor's mount changes.

- Edit `tof_base_offset_x/y/z` and `tof_offset_rx/ry/rz` (roll, pitch, yaw; pitch `-pi/2` faces forward) in `kiwi_description/urdf/base.common.xacro`.
- The cloud's frame is `tof_frame` with +z along the boresight. If the pixel axes then appear mirrored, adjust `tof_frame_offset_rz`.
- The map is 3D, so no height band needs changing. A forward-facing sensor simply builds a map of what is ahead.

The maps start with `navigation.launch.py`, so a robot without a LiDAR (EKF only) does not get them. The `octomap_server` package is released for Jazzy, Kilted and Lyrical.

## Nav2 target tracker

`nav2_target_node` shows and edits a planar target, and sends it to Nav2 as a goal.

- It starts with `nav2.launch.py` (so with normal navigation and robot bringup). It inherits `use_sim_time` and the log level.
- It is configured in `config/nav2/nav2_target.yaml`.
- To see it, display `nav2_target_marker` as a Marker in Foxglove or RViz, and enable TF axes for `nav2_target`.

The node's status follows the drive mode:

```mermaid
stateDiagram-v2
    [*] --> waiting_for_mode
    waiting_for_mode --> teleop_attached: switch set to teleop
    waiting_for_mode --> waiting_for_map_transform: switch set to Nav2
    teleop_attached --> waiting_for_map_transform: switch set to Nav2
    waiting_for_map_transform --> teleop_attached: switch set to teleop
    waiting_for_map_transform --> waiting_for_mode: twist_switch_node gone
    waiting_for_map_transform --> editing: map to base_footprint TF found, target pose set once
    editing --> teleop_attached: switch set to teleop
    teleop_attached --> waiting_for_mode: twist_switch_node gone
    editing --> waiting_for_mode: twist_switch_node gone
```

**Teleop mode.** The target is attached to the robot (`base_footprint -> nav2_target`, identity) and no map TF is needed.

**Nav2 mode.**

- On the switch to Nav2, the node converts the target to a map pose once and publishes `map -> nav2_target`.
- It then edits the target from `/cmd_vel_teleop`: X/Y are translation relative to the target's heading, and angular Z rotates it. The limits are 2× the base teleop limits (0.4 m/s in X/Y, 1.6 rad/s in yaw).
- Commands expire after `command_timeout`. A mode change clears held input.
- Returning to teleop reattaches the target without changing navigation.

- While the emergency stop is on (the latched `emergency_stop_active` topic), `/nav2_send_goal` and a goal on `nav2_target_goal_input` are refused with `success: false`.
- The node follows the mode from `/twist_switch/_service_event`.
- Until it has seen a successful mode change, it shows the target but does not edit (`waiting_for_mode`). It does not call the switch service.
- If the map TF is missing at the switch, it waits (`waiting_for_map_transform`).

**Topics.**

| Topic | Content |
|-------|---------|
| `nav2_target_marker` | Sphere marker for the target, in one constant colour (`marker_color`) |
| `nav2_target_pose` | The draft pose in its current parent frame (base in teleop, map in Nav2); check `header.frame_id` |
| `nav2_target_status` | `waiting_for_mode`, `teleop_attached`, `waiting_for_map_transform` or `editing` |
| `nav2_target_goal_status` | Goal state: `idle`, `sending`, `active`, `rejected`, `succeeded`, `failed`, `canceled` or `unknown`, with error details when available |
| `nav2_target_submitted_pose` | The last submitted pose; later edits do not change that goal |
| `nav2_target_goal_input` | Input: a one-shot `geometry_msgs/PoseStamped` in `map` that is submitted as a goal and moves the marker there |
| `nav2_target_goal_input_status` | Whether that input was submitted or rejected |

Goals sent directly to `/navigate_to_pose`, including the waypoint patrol, do not move the marker.

### Sending the target to Nav2

In Nav2 mode, edit the target with the joystick (or Foxglove) and submit it with the right joystick button (button 8), or by calling the service:

```bash
ros2 service call /nav2_send_goal std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /nav2_target_goal_status
```

To submit a pose chosen elsewhere, publish its final map pose once. For example, `(x=1.0, y=2.0, yaw=90°)`:

```bash
ros2 topic pub --once /nav2_target_goal_input geometry_msgs/msg/PoseStamped \
   "{header: {frame_id: map}, pose: {position: {x: 1.0, y: 2.0}, orientation: {z: 0.70710678, w: 0.70710678}}}"
```

The goal's own state, on `nav2_target_goal_status`:

```mermaid
stateDiagram-v2
    [*] --> idle
    idle --> sending: submitted
    sending --> active: Nav2 accepts
    sending --> rejected: Nav2 rejects
    sending --> unknown: transport error
    active --> succeeded
    active --> failed
    active --> canceled
    active --> unknown: transport error or unexpected status
    unknown --> idle: /nav2_send_goal false, after inspecting Nav2
    rejected --> sending: submitted again
    succeeded --> sending: submitted again
    failed --> sending: submitted again
    canceled --> sending: submitted again
```

- A successful service response means the submission started, not that Nav2 accepted or reached the goal. With audio enabled it announces "Sending navigation goal", or "Navigation goal rejected".
- Only one goal from this node can be pending or active at a time. A rejection or a terminal result frees the slot. The request is rejected if mode confirmation or the map pose is missing, the coordinates are not finite, or the action server is unavailable.
- If a transport error leaves the outcome unknown, the slot stays reserved. Inspect or cancel the goal in Nav2, then call `/nav2_send_goal` with `data: false` to clear it. Clearing does not cancel the earlier goal. `data: false` is otherwise a no-op.
- A pose input is a one-shot goal; edit continuously with the target controls and commit with the button.

## Tests

```bash
pytest test -q
```

The tests check Nav2, EKF and SLAM configuration, speed-limit derivation and parameter ordering in
`launch/nav2.launch.py`, launch arguments, and navigation nodes and services. The speed-limit
function lives in that launch file; the shared TF lookup remains in `util_tf_on_demand.py` because
the map saver and waypoint recorder both use it. Keep the ROS `launch_testing` pytest plugin
enabled for the service launch tests. See [Tests and lint](../README.md#tests-and-lint) for the
workspace setup and checks.
