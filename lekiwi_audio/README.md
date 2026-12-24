# LeKiwi Audio

Spoken status announcements for LeKiwi. A node watches the robot's services and Nav2 goals and plays a short pre-rendered voice clip for each event, such as "Emergency stop enabled", "Waypoint recorded" or "Battery low".

## Contents

| Path | Purpose |
|------|---------|
| `launch/audio.launch.py` | Starts the indicator node (respawns if it dies) |
| `lekiwi_audio/indicator_node.py` | Watches services and goal status, and plays the matching clip |
| `config/phrases.yaml` | What is said for each event |
| `sounds/` | The rendered clips, one WAV per phrase |
| `voices/kokoro/` | Where the Kokoro voice model files are downloaded on the first render (not committed) |
| `lekiwi_audio/render_phrases.py`, `tts.py` | Build-time tools that render `phrases.yaml` to `sounds/` with the Kokoro voice model |

## Requirements

- ROS 2 Kilted with `rclpy`, `std_srvs`, `action_msgs` and `service_msgs`, and `aplay` (`sudo apt install alsa-utils`).
- `pip install -r requirements.txt` (PyYAML) into the interpreter that ROS uses.
- A speaker. On LeKiwi this is the reSpeaker Flex; install the udev rule as described in the [repository README](../lekiwi_bringup/README.md#stable-device-names-udev).
- Only to re-render the clips after editing `phrases.yaml`: `pip install -r requirements-build.txt` (`kokoro-onnx`, `onnxruntime`, `soundfile`, `numpy`). The Kokoro model files (about 116 MB) are downloaded on the first render and are not committed.

## Running

```bash
ros2 launch lekiwi_audio audio.launch.py
```

`lekiwi_bringup` starts this on real hardware when `respeaker: true` in [`hardware.yaml`](../lekiwi_bringup/config/hardware.yaml). Set it to `false` to skip audio and remove the associated meshes. Simulation does not start audio automatically; you can launch this package separately. With the robot or simulation running, calling a service the node watches triggers its phrase, for example:

```bash
ros2 service call /emergency_stop std_srvs/srv/SetBool "{data: true}"
```

## Configuration

**Speaker.** The node plays clips with `aplay` on the ALSA device `plughw:CARD=C16K6Ch,DEV=0`, which is the reSpeaker Flex. For another speaker, find its name with `aplay -L` and run the node directly:

```bash
ros2 run lekiwi_audio indicator_node --ros-args -p speaker_device:=plughw:CARD=<name>,DEV=0
```

**Phrases.** `config/phrases.yaml` maps each service and outcome to what is said. The defaults:

| Event | Says |
|-------|------|
| `/emergency_stop` on / off | "Emergency stop enabled" / "disabled" |
| `/twist_switch` on / off | "Navigation mode" / "Tele-op mode" |
| `/record_waypoint` | "Waypoint recorded" (or "Error") |
| `/nav2_send_goal` | "Sending navigation goal" (or "Navigation goal rejected"); false is silent |
| `/reset_waypoints` | "Waypoints reset" |
| `/waypoint_follow` on / off | "Waypoint following enabled" (or "No waypoints found") / "disabled" |
| `/save_map` | "Saving map" (or "Error") |
| `/localization` on / off | "Localization mode" / "Mapping mode" (or "Localization failed" / "Mapping failed") |
| `/battery_low`, `/battery_critical`, `/battery_full` | "Battery low", "Battery critical", "Battery full" |
| Nav2 goal | "Goal reached", "Goal failed" or "Goal canceled" |

A goal that is replaced by a newer one is not announced.

To change what is said, edit the text in `phrases.yaml` and rebuild the package (`colcon build --packages-select lekiwi_audio`). The build renders any new or changed phrase and removes clips that are no longer used. To announce a new service, add it under `services:` in `phrases.yaml` and to the node's `services` parameter.

## How it works

```mermaid
flowchart LR
    subgraph build["at colcon build"]
        P["config/phrases.yaml"] --> RP["render_phrases<br/>Kokoro voice"]
        RP --> WAV["sounds/<br/>one WAV per phrase, named by a short hash<br/>unused clips removed"]
    end
    subgraph run["indicator_node at run time"]
        SE["service events<br/>/emergency_stop, /twist_switch, ...<br/>via each service's service_event topic"] --> PH["phrase for the outcome"]
        GS["Nav2 goal status<br/>navigate_to_pose/_action/status"] --> PH
        PH --> CL["clip with the phrase's hash"]
        CL --> AP["aplay on the speaker"]
    end
    WAV -.->|"installed with the package"| CL
```

The node listens to each service's introspection topic (`<service>/service_event`, which the launch file remaps from ROS's hidden `_service_event`) and to the Nav2 `_action/status` topics, and plays the clip for the phrase configured for that outcome. When it starts it announces the current state of the e-stop, mode, waypoint and battery services. Clips are named after a short hash of the phrase text; rendering skips clips that already exist.

## Tests

```bash
pytest test -q
```

Run these tests in a sourced ROS workspace. They stub out the voice model and audio playback,
but still import the packages in `requirements-build.txt`, so install those first. They check
phrase lookup, event watchers, rendering and pruning; they do not exercise a physical speaker.
See [Tests and lint](../README.md#tests-and-lint) for the shared environment and style checks.

The navigation-goal announcement confirms the submission request, not Nav2 acceptance.
The existing Nav2 action-status watcher announces goal reached, failed, or canceled.
Rebuild `lekiwi_audio` after changing the phrase text; its build renders the updated clip using the build-time dependencies listed above.
