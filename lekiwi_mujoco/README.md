# LeKiwi MuJoCo

Simulation of the mobile base, tray and configured sensors, generated from the base URDF.

- **Standalone:** a native viewer, a model builder and a benchmark, with no ROS needed.
- **ROS simulation:** unsupported on Jazzy; `mujoco_3d_lidar` is not released for this distro.
  ROS helper modules and configuration remain in the source, but the tools below run standalone.

## Contents

| Path | Purpose |
|------|---------|
| `lekiwi_mujoco/build_mujoco_models.py` | Builds the model from the URDF and controller config |
| `lekiwi_mujoco/mujoco_parameters.py` | Applies the physics and servo parameters from `config/mujoco.yaml` to the model |
| `lekiwi_mujoco/simulation.py` | The simulation without ROS: reset, command, step |
| `lekiwi_mujoco/mujoco_preview.py`, `benchmark_mujoco.py` | Native viewer and motion benchmark |
| `lekiwi_mujoco/gemini2_depth.py`, `gemini2_cloud.py` | ROS helper nodes for the simulated Gemini 2: registered depth, and the optional colored cloud |
| `lekiwi_mujoco/tof_pointcloud.py` | ROS helper node for the simulated ToF imager: rotates the plugin's cloud into `tof_frame` as `/tof/pointcloud` |
| `lekiwi_mujoco/paths.py` | Locates the sibling packages' files, with `*_SHARE` environment overrides |
| `lekiwi_mujoco/hardware_config.py` | Shared hardware-profile validation for launch files and model generation |
| `config/` | Physics and servo parameters, ROS plugin configuration, camera rate, laser filters |
| `mjcf/` | MJCF sources, the `scenes/` and the pre-built `lekiwi_base.xml` model |

## How it fits together

The model is generated from the robot description, then used by the standalone tools or by the ROS simulation:

```mermaid
flowchart LR
    HW["hardware.yaml"] --> BM["build_mujoco_models"]
    XA["base.urdf.xacro<br/>lekiwi_description"] --> BM
    CY["control.yaml<br/>wheel geometry"] --> BM
    MY["config/mujoco.yaml<br/>physics, servos, sensors"] --> BM
    BM --> MJ["MJCF robot model<br/>+ the selected scene"]
    MJ --> SA["standalone, no ROS<br/>simulation.py, mujoco_preview,<br/>benchmark_mujoco"]
    MJ --> RN["ROS: mujoco_ros2_control node<br/>sim:=true"]
    RN --> RAW["plugin outputs<br/>/scan_raw, /tof/pointcloud_raw, camera images,<br/>ground-truth pose, emergency stop"]
    RAW --> HP["helper nodes<br/>laser_filters, tof_pointcloud,<br/>gemini2_depth, gemini2_cloud"]
    HP --> OUT["/scan, /tof/pointcloud,<br/>/gemini2/depth/image_raw, colored cloud"]
```

## Simplified meshes

MuJoCo's STL loader accepts at most 200,000 faces per mesh. The chassis now uses
`lekiwi_base.stl` directly (75,602 faces), with the Pi case, sensor mounts,
speaker and top-plate spacers drawn as separate fixed components from the URDF.
Superseded combined base and tray STLs have been removed.

Only the wheel needs a separate simplified visual copy:

| Original | Faces | MuJoCo copy | Faces |
| --- | ---: | --- | ---: |
| `omni_wheel.stl` | 543,010 | `omni_wheel_mujoco.stl` | 196,710 |

`respeaker_board_assembly.stl` combines the control board and its mounts and is
reduced to 150,000 faces. Both URDF and MuJoCo use that same file.
`speaker_assembly.stl` combines the speaker and mount; it and the shelf meshes fit
MuJoCo's limit without simplification.

Every part mesh (sensors, plates, case, spacers) is also its own collision shape, as in
the URDF. MuJoCo collides meshes as convex hulls, so the concave tray's collision is
generated from `shelf_tray.stl` itself: the mesh is cut at the plate's top and the rim
into small cells (`tray` in `config/mujoco.yaml`), and each piece is a convex hull of the
mesh inside it. The chassis cylinder covers only the chassis (z -0.007 to 0.0525 m), so
the parts above it collide as themselves. The wheels keep their passive rollers. Part
meshes collide with scene objects only, never with each other or the chassis. Masses and
inertia come from the selected
URDF, including its lumped base estimate.

## Optional hardware

ROS launch, direct Xacro expansion and the standalone builder load the same
[`hardware.yaml`](../lekiwi_bringup/config/hardware.yaml). All hardware switches
default to true. Disabled assemblies lose their geometry and corresponding ROS
nodes and sensor interfaces. `shelf` controls the tray and its spacers together.

```bash
ros2 launch lekiwi_bringup lekiwi.launch.py sim:=true hardware_config:=/path/to/hardware.yaml
python3 -m lekiwi_mujoco.build_mujoco_models --output /tmp/robot.xml --hardware-config /path/to/hardware.yaml
```

An explicit `mujoco_model` must already match the hardware configuration.

## Camera model

```bash
python3 -m lekiwi_mujoco.build_mujoco_models # rebuild the robot selected in hardware.yaml
python3 -m lekiwi_mujoco.mujoco_preview
python3 -m lekiwi_mujoco.benchmark_mujoco --output motion.json
ros2 launch lekiwi_bringup lekiwi.launch.py sim:=true                        # base with Gemini 2
```

The camera assembly is built from the base URDF. Generated MJCF assets keep the existing relative filesystem paths. Gemini simulation uses `/gemini2/*`. The Gemini profile follows [Orbbec's specifications](https://www.orbbec.com/products/stereo-vision-camera/gemini-2/), [datasheet](https://www.orbbec.com/wp-content/uploads/2023/04/ORBBEC_Datasheet_Gemini-2.pdf), and the [ROS SDK launch configuration](https://github.com/orbbec/OrbbecSDK_ROS2/blob/v2-main/orbbec_camera/launch/gemini2.launch.py):

- RGB: 640×360, nominal 55° vertical / approximately 86° horizontal field of view, upright at the home pose. Rendering runs at 5 Hz, configured in the camera plugin YAML.
- Registered depth: ideal depth rendered into the RGB view, with the same intrinsics and `gemini2_color_optical_frame`. `/gemini2/depth/image_raw` is `16UC1` in millimeters; invalid values and depths outside 0.15–10 m are zero. Both color and depth camera-info topics are published.
- Optional point cloud: `pointcloud:=true` starts one colored XYZRGB cloud at `/gemini2/depth_registered/points`. The helper removes invalid XYZ points while preserving valid RGB data. No cloud converters run by default.

An explicit `--model` or `mujoco_model` selects an existing model and must match the chosen camera.

## ToF imager

The VL53L5CX is simulated in the ROS simulation only, with the same plugin as the LiDAR: `build_mujoco_models --lidar plugin` (what the launch uses) adds a second `mujoco.plugin.lidar` instance, `tof`, on a site in `tof_frame`. It casts 8×8 rays, one per zone centre, over the sensor's 45° square field of view, to 4 m at 15 Hz (`tof:` in `config/mujoco.yaml`). The standalone tools (`--lidar rangefinder`) have no ToF, because 64 more rangefinders would be cast on every physics step.

- **Axes.** The plugin publishes `/tof/pointcloud_raw` in the site's axes (x along the rays' centre, no transform), so `tof_pointcloud` maps them onto `tof_frame` (+z along the boresight) and republishes `/tof/pointcloud`, as the real driver does. The frame's yaw comes from the URDF (`tof_frame_offset_rz`), so the model and the real sensor agree.
- **Ray origin.** The plugin excludes no body, and the sensor sits inside the chassis collision cylinder's volume, which every ray would hit from inside. The ray origin is `site_height` (11 mm) above `tof_frame`, over the cylinder's top, and the node adds that offset back to the points.
- **No-hits** are NaN. The real driver writes zeros for them.
- **Not simulated:** target status, multiple targets per zone, crosstalk, reflectivity and the 4×4 mode.

## Requirements

- Python packages installed into your active Python environment (for ROS simulation, use the interpreter that ROS and colcon use): `pip install -r requirements.txt` (`mujoco` 3.13.0, `numpy`, `xacro`, `PyYAML`). Add `pytest<8` to run the tests.
- The ROS simulation (`sim:=true`) is not supported on this branch: `mujoco_3d_lidar` is not released for Jazzy. The standalone tools below work.

## Running

### Standalone

Run these from this directory. `mujoco_preview` opens a GUI window, so on macOS run it with
`mjpython`; everything else (including `mujoco_preview` on Linux) runs with plain `python3`.

Activate the environment containing MuJoCo first; `mjpython` is installed with
MuJoCo. If your shell reports `command not found: mjpython`, check that this
environment is active. In a Pixi workspace, run `pixi shell` from the directory
containing `pixi.toml`, then return to `lekiwi_mujoco` before running these commands.
Standalone use does not require a ROS launch or sourcing a ROS workspace.

```sh
# macOS
mjpython -m lekiwi_mujoco.mujoco_preview      # native viewer

# Linux
python3 -m lekiwi_mujoco.mujoco_preview       # native viewer

# Any platform
python3 -m lekiwi_mujoco.build_mujoco_models --output /tmp/robot.xml --absolute
python3 -m lekiwi_mujoco.benchmark_mujoco --output motion.json
```

In the viewer, use arrow keys to translate, Shift+Left/Right to rotate,
Space to toggle emergency stop, X to reset and P to pause. The on-screen panel
lists the controls. The same tools are also installed as commands (`ros2 run lekiwi_mujoco <tool>` or
`pip install -e .`) - `build_mujoco_models` and `benchmark_mujoco` work fine that way on any
platform. The installed `mujoco_preview` command only works on Linux; on macOS, always launch it
as `mjpython -m lekiwi_mujoco.mujoco_preview` instead.

The viewer draws native LiDAR rays only when they hit geometry. In open space
(such as outside the maze entrance), missing yellow rays represent no-hit readings,
not disabled sensors.

From Python:

```python
import mujoco
from lekiwi_mujoco.build_mujoco_models import build
from lekiwi_mujoco.simulation import Simulation

sim = Simulation(mujoco.MjModel.from_xml_path(str(build("/tmp/lekiwi.xml", absolute=True))))
sim.reset()
sim.step(10, action=[1.0, 0.0, 0.0])  # normalized forward, lateral and yaw commands
```

### Scenes

`--scene <name>` (standalone) or `mujoco_scene:=<name>` (ROS) selects the environment. Layouts, objects and fixed cameras are described in the [scenes README](mjcf/scenes/README.md).

| Scene | What it is | Preview |
|-------|------------|---------|
| `flat` | Standard floor (default) | `mjpython -m lekiwi_mujoco.mujoco_preview` |
| `arena` | 4 × 4 m test course with gates, a slalom, a docking pocket and pushable props | `... --scene arena` |
| `home` | 8 × 8 m furnished apartment with pushable props | `... --scene home` |
| `maze` | 7 × 7-cell maze with dead ends and clearings | `... --scene maze` |
| `none` | No scene, or pass a scene MJCF path | |

### ROS simulation

`sim:=true` and the native ROS MuJoCo control host are unsupported on Jazzy. Use the standalone
viewer, model builder and benchmark above. This branch's live control test covers STS mock mode;
its MuJoCo tests validate standalone models and dynamics.

## Configuration

The retained ROS plugin configuration describes namespaced sensor topics and services, but that
path is unsupported on Jazzy. Standalone tools use `hardware_config.py` to validate the selected
profile, and `paths.py` resolves package assets without requiring a ROS installation.


Geometry is expanded from `lekiwi_description/urdf/base.urdf.xacro`; the base and each sensor assembly come from their own `*.module.xacro` files. Rebuild `mjcf/lekiwi_base.xml` after changing URDF, physics or robot MJCF sources. Scene-only changes are loaded when a viewer or launch rebuilds its selected scene.

| File | What it sets |
|------|--------------|
| `config/mujoco.yaml` | Timestep and solver, contact and roller parameters, wheel actuator gains, wheel servo armature and friction (BAM-identified STS3215), the LiDAR, the ToF imager, and the standalone base speed |
| `config/mujoco_ros2_control_plugins.yaml` | ROS plugins: LiDAR and ToF topics, ground-truth pose, emergency stop and external wrench |
| `config/mujoco_camera_plugin.yaml`, `mujoco_camera_gemini2.yaml` | The camera plugin and the Gemini 2 render camera's topics, for the base |
| `mjcf/` | Robot MJCF sources and generated models. Robot geometry, masses and limits are derived from the URDF at build time |
| `mjcf/scenes/` | `flat.xml` (standard floor), `arena.xml` (4 × 4 m test course), `home.xml` (8 × 8 m apartment), and `maze.xml` (7 × 7 cells). Scene geometry is authored in these files |

## Limitations

Contact, friction, servo dynamics and inertias are uncalibrated approximations, with no torque-speed curves, backlash or sensor noise. The model supports one unprefixed robot only.

## Tests

```sh
# From this package directory
python3 -m pytest test -q

# The simulated ToF imager: plugin instance, plugin parameters and the cloud rotation
python3 -m pytest test/test_tof.py -q

# Scene checks: pushing/reset behavior and maze connectivity/clearance
python3 -m pytest test/test_arena.py test/test_home.py test/test_maze.py -q
```

If unrelated ROS pytest plugins fail during collection, disable automatic plugin
loading for these standalone tests:

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest test -q
```

These are standalone model, geometry, dynamics and sensor-conversion checks. Live controller
startup tests live in [`lekiwi_control/test/test_mock_control_launch.py`](../lekiwi_control/test/test_mock_control_launch.py).
Keep ROS pytest plugins enabled when running the full workspace suite; the autoload override
above applies only to standalone tests. See [Tests and lint](../README.md#tests-and-lint).
