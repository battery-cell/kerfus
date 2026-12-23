# Kerfus — Commands, Python Files & Variables

## General Commands

```bash
# Build & source
source /opt/ros/humble/setup.bash
cd ~/freecadprojects/kerfus/ros2_ws
colcon build --symlink-install
source install/setup.bash

# Tkinter Quick Start Wizard (select/create map -> define/edit areas -> start navigation)
./quick_start.py
# or via ROS 2 after building:
ros2 run kerfus_nav quick_start

# Keyboard teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Send a voice/text navigation command over ROS 2 topic
ros2 topic pub --once /kerfus/voice_command std_msgs/msg/String "{data: 'go to the kitchen'}"

# Control patrol over ROS 2 topic (pause | stop | resume | patrol_zone:<zone_id_or_name>)
ros2 topic pub --once /kerfus/patrol_control std_msgs/msg/String "{data: 'stop'}"

# Run unit tests
pytest ~/freecadprojects/kerfus/ros2_ws/src/kerfus_nav/test/test_zones_and_voice.py
```

---

## Launch Files (`ros2_ws/src/kerfus_nav/launch/`)

### `sim.launch.py`

```bash
ros2 launch kerfus_nav sim.launch.py [var:=value ...]
```

| Variable | Default | Description |
|---|---|---|
| `cad_file` | `''` | Optional FreeCAD (`.FCStd`) or `.step` assembly to import before launching |
| `sensor_type` | `auto` | Primary sensor: `auto` (from `cad_metadata.yaml`, defaults to `kinect`), `kinect`, or `lidar` |
| `scan_height` | `20` | Depth image rows projected into `/scan` in Kinect mode |
| `range_min` | `0.45` | Minimum valid Kinect depth/scan range (m) |
| `range_max` | `4.5` | Maximum valid Kinect depth/scan range (m) |
| `world` | `<pkg>/worlds/kerfus_arena.world` | Gazebo world file |
| `headless` | `false` | Run `gzserver` without GUI |
| `x_pose` | `0.0` | Initial X spawn pose |
| `y_pose` | `0.0` | Initial Y spawn pose |
| `yaw_pose` | `0.0` | Initial yaw spawn pose |

### `hardware.launch.py`

```bash
ros2 launch kerfus_nav hardware.launch.py [var:=value ...]
```

| Variable | Default | Description |
|---|---|---|
| `cad_file` | `''` | Optional FreeCAD (`.FCStd`) or `.step` assembly to import before launching |
| `sensor_type` | `auto` | Primary sensor: `auto` (USB auto-detect: Kinect vs `/dev/kerfus_lidar`, fallback `cad_metadata.yaml`), `kinect`, or `lidar` |
| `serial_port` | `/dev/kerfus_mcu` | Motor MCU serial port |
| `baud_rate` | `115200` | Motor MCU baud rate |
| `dry_run` | `false` | Run open-loop without MCU |
| `launch_kinect` | `true` | Launch `kinect_driver` + `depthimage_to_laserscan` (when `sensor_type:=kinect`) |
| `kinect_backend` | `auto` | Kinect backend: `auto`, `freenect_sync`, or `python_freenect` |
| `kinect_fps` | `15.0` | Xbox 360 Kinect capture rate (Hz) |
| `kinect_flip_180` | `true` | Rotate Kinect RGB & depth frames 180° for upside-down sensor mounting (set `false` if right-side-up) |
| `kinect_publish_rgb` | `true` | Publish 640×480 RGB camera images on `/camera/image_raw` |
| `kinect_use_builtin_scan` | `false` | Use `kinect_driver` built-in `/scan` publisher instead of `depthimage_to_laserscan` |
| `scan_height` | `20` | Depth image rows projected into `/scan` in Kinect mode |
| `range_min` | `0.45` | Minimum valid Kinect depth/scan range (m) |
| `range_max` | `4.5` | Maximum valid Kinect depth/scan range (m) |
| `launch_lidar` | `true` | *(RPLIDAR mode)* Launch `rplidar_ros` node |
| `lidar_port` | `/dev/kerfus_lidar` | *(RPLIDAR mode)* RPLIDAR USB port |
| `lidar_baudrate` | `115200` | *(RPLIDAR mode)* RPLIDAR baud rate (`115200` A1/A2, `256000` A3/S1) |
| `use_lidar_odom` | `true` | Use `rf2o_laser_odometry` on `/scan` instead of wheel odometry |
| `lidar_odom_freq` | `10.0` | `rf2o_laser_odometry` update frequency in Hz (match `/scan` rate) |

### `mapping.launch.py`

```bash
ros2 launch kerfus_nav mapping.launch.py [var:=value ...]
```

| Variable | Default | Description |
|---|---|---|
| `use_sim` | `true` | Use Gazebo simulation (`false` for real RPi4 hardware) |
| `sensor_type` | `auto` | Primary sensor: `auto` (USB auto-detect on HW / CAD metadata in sim), `kinect`, or `lidar` |
| `use_lidar_odom` | `true` | Use `rf2o_laser_odometry` on `/scan` instead of wheel odometry (hardware mode) |
| `lidar_odom_freq` | `10.0` | `rf2o_laser_odometry` update frequency in Hz (match `/scan` rate) |
| `cad_file` | `''` | Optional FreeCAD (`.FCStd`) or `.step` assembly to import before launching |
| `headless` | `false` | Run Gazebo without GUI |
| `rviz` | `true` | Launch RViz2 visualization |
| `auto_explore` | `true` | Autonomously explore and map unknown areas |
| `save_map_path` | `''` | Optional map path prefix to auto-save when exploration finishes |
| `world` | `<pkg>/worlds/kerfus_arena.world` | Gazebo world file |
| `nav2_params_file` | `''` | Optional Nav2 YAML override (blank auto-selects `nav2_params_kinect.yaml` or `nav2_params_lidar.yaml`) |
| `slam_params_file` | `''` | Optional SLAM YAML override (blank auto-selects `mapper_params_kinect.yaml` or `mapper_params_lidar.yaml`) |

### `traverse.launch.py`

```bash
ros2 launch kerfus_nav traverse.launch.py map:=/path/to/map.yaml [var:=value ...]
```

| Variable | Default | Description |
|---|---|---|
| `map` | *(required)* | Full path to saved map `.yaml` file |
| `zones_file` | `''` | Optional semantic areas `.zones.yaml` (blank = auto-detect `<map>.zones.yaml`) |
| `use_sim` | `true` | Use Gazebo simulation (`false` for real RPi4 hardware) |
| `use_lidar_odom` | `true` | Use `rf2o_laser_odometry` on `/scan` instead of wheel odometry (hardware mode) |
| `lidar_odom_freq` | `10.0` | `rf2o_laser_odometry` update frequency in Hz (match `/scan` rate) |
| `cad_file` | `''` | Optional FreeCAD (`.FCStd`) or `.step` assembly to import before launching |
| `headless` | `false` | Run Gazebo without GUI |
| `rviz` | `true` | Launch RViz2 visualization |
| `auto_patrol` | `true` | Autonomously traverse the mapped area |
| `loop_patrol` | `true` | Continuously loop the traversal tour |
| `waypoints_file` | `''` | Optional custom waypoints YAML (blank = auto coverage tour) |
| `waypoint_spacing_m` | `1.6` | Spacing between auto-generated coverage waypoints (m) |
| `voice_control` | `true` | Launch `voice_navigator` node |
| `voice_backend` | `auto` | STT backend: `auto`, `vosk`, `faster_whisper`, `whisper`, `google`, `sphinx`, `none` |
| `vosk_model_path` | `''` | Optional path to unpacked Vosk model directory |
| `whisper_model` | `tiny.en` | Whisper model size (`tiny.en`, `base.en`, `small.en`, ...) |
| `wake_word` | `''` | Optional wake word (e.g. `kerfus`) before spoken commands |
| `enable_microphone` | `true` | Enable live microphone voice recognition |
| `enable_tts` | `true` | Enable spoken confirmation feedback |
| `map_editor` | `false` | Also launch the interactive PyQt5 semantic map editor |
| `world` | `<pkg>/worlds/kerfus_arena.world` | Gazebo world file |
| `nav2_params_file` | `<pkg>/config/nav2_params.yaml` | Nav2 parameters YAML |

---

## Python Executables (`ros2_ws/src/kerfus_nav/kerfus_nav/`)

### `kinect_driver.py`

```bash
ros2 run kerfus_nav kinect_driver --ros-args [-p var:=value ...]
```

| Variable (ROS 2 param) | Default | Description |
|---|---|---|
| `backend` | `auto` | Capture backend: `auto`, `freenect_sync` (`libfreenect_sync.so`), or `python_freenect` |
| `device_index` | `0` | Kinect USB device index |
| `frame_rate_hz` | `15.0` | Capture & publish loop rate (Hz) |
| `depth_registered` | `False` | Use RGB-registered depth (`FREENECT_DEPTH_REGISTERED`) vs native IR (`FREENECT_DEPTH_MM`) |
| `flip_180` | `True` | Rotate RGB & depth frames 180° for upside-down mounting (un-mirrors `/scan` & video) |
| `publish_rgb` | `True` | Publish 640×480 `rgb8` color images on `/camera/image_raw` |
| `publish_scan` | `False` | Also publish `/scan` directly via built-in NumPy projection |
| `scan_height` | `20` | Center depth rows projected into `/scan` when `publish_scan:=true` |
| `range_min` | `0.45` | Minimum valid depth/scan range (m) |
| `range_max` | `4.5` | Maximum valid depth/scan range (m) |

### `serial_diff_drive.py`

```bash
ros2 run kerfus_nav serial_diff_drive --ros-args [-p var:=value ...]
```

| Variable (ROS 2 param) | Default | Description |
|---|---|---|
| `serial_port` | `/dev/ttyACM0` | Motor controller serial port |
| `baud_rate` | `115200` | Serial baud rate |
| `wheel_radius` | `0.022` | Drive wheel radius (m) |
| `wheel_separation` | `0.300` | Wheel track separation (m) |
| `cmd_vel_timeout` | `0.5` | Safety watchdog timeout for `/cmd_vel` (s) |
| `publish_rate_hz` | `50.0` | Control/publish loop rate (Hz) |
| `odom_frame` | `odom` | Odometry frame ID |
| `base_frame` | `base_footprint` | Robot base frame ID |
| `dry_run` | `False` | Run open-loop without opening serial port |
| `publish_odom` | `True` | Publish `/odom` (`False` when using external odometry) |
| `publish_tf` | `True` | Broadcast `odom -> base_footprint` TF (`False` when using external odometry) |

### `frontier_explorer.py`

```bash
ros2 run kerfus_nav frontier_explorer --ros-args [-p var:=value ...]
```

| Variable (ROS 2 param) | Default | Description |
|---|---|---|
| `min_frontier_size` | `6` | Minimum connected cells for a valid frontier cluster |
| `clearance_m` | `0.25` | Required obstacle clearance around frontier goal (m) |
| `min_goal_distance_m` | `0.40` | Minimum distance from robot to select a frontier (m) |
| `blacklist_radius_m` | `0.55` | Radius around failed/timed-out goals to skip (m) |
| `goal_timeout_sec` | `45.0` | Timeout before canceling and blacklisting a frontier goal (s) |
| `gain_weight` | `0.15` | Score weight for frontier cluster size |
| `distance_weight` | `1.0` | Score penalty weight for distance to frontier |
| `auto_save_map_path` | `''` | Optional output prefix to auto-save map when exploration finishes |
| `robot_frame` | `base_footprint` | Robot TF frame |
| `map_frame` | `map` | Map TF frame |

### `area_traverser.py`

```bash
ros2 run kerfus_nav area_traverser --ros-args [-p var:=value ...]
```

| Variable (ROS 2 param) | Default | Description |
|---|---|---|
| `waypoints_file` | `''` | YAML file containing custom waypoints (blank = auto coverage tour) |
| `zones_file` | `''` | Path to `.zones.yaml` for zone-restricted patrols |
| `map_file` | `''` | Path to `.yaml` map used to auto-detect `<map>.zones.yaml` if `zones_file` is blank |
| `waypoint_spacing_m` | `1.6` | Grid spacing for auto-generated coverage waypoints (m) |
| `clearance_m` | `0.42` | Required obstacle clearance for generated waypoints (m) |
| `loop_patrol` | `True` | Continuously repeat patrol tour |
| `pause_at_waypoint_sec` | `1.0` | Pause duration at each reached waypoint (s) |
| `goal_timeout_sec` | `60.0` | Timeout before skipping an unreachable waypoint (s) |
| `robot_frame` | `base_footprint` | Robot TF frame |
| `map_frame` | `map` | Map TF frame |

### `voice_navigator.py`

```bash
ros2 run kerfus_nav voice_navigator --ros-args [-p var:=value ...]
```

| Variable (ROS 2 param) | Default | Description |
|---|---|---|
| `zones_file` | `''` | Path to `.zones.yaml` semantic areas file |
| `map_file` | `''` | Path to `.yaml` map (auto-detects `<map>.zones.yaml` if `zones_file` is blank) |
| `voice_backend` | `auto` | STT backend: `auto`, `vosk`, `faster_whisper`, `whisper`, `google`, `sphinx`, `none` |
| `vosk_model_path` | `''` | Path to unpacked Vosk model directory (also reads env var `KERFUS_VOSK_MODEL`) |
| `whisper_model` | `tiny.en` | Whisper model name/size |
| `language` | `en` | Recognition language code |
| `audio_device` | `''` | Audio input device name/index (blank = system default) |
| `energy_threshold` | `0.015` | Voice Activity Detection RMS energy threshold (`0.0`–`1.0`) |
| `silence_sec` | `0.85` | Trailing silence duration to end an utterance (s) |
| `wake_word` | `''` | Required wake word prefix for microphone commands |
| `min_confidence` | `0.55` | Minimum match confidence to execute a voice command |
| `enable_microphone` | `True` | Listen on live microphone |
| `enable_tts` | `True` | Speak status confirmations via TTS |
| `enable_cli` | `False` | Also read typed commands from stdin |
| `map_frame` | `map` | Map TF frame |
| `robot_frame` | `base_footprint` | Robot TF frame |

### `import_cad.py`

```bash
ros2 run kerfus_nav import_cad <cad_path> [--pkg-root DIR] [--scale FLOAT] [--no-nav2-update]
```

| Variable (CLI arg) | Default | Description |
|---|---|---|
| `cad_path` | *(required)* | Path to `.FCStd` file, `.step`/`.stp` file, or directory of CAD files |
| `--pkg-root` | `None` | Override `kerfus_nav` package root directory |
| `--scale` | `None` | Override unit scale factor (default: auto mm→m) |
| `--no-nav2-update` | `False` | Do not update robot footprint in `config/nav2_params.yaml` |

### `map_editor.py`

```bash
ros2 run kerfus_nav map_editor [map_yaml] [--zones PATH] [--no-ros]
```

| Variable (CLI arg) | Default | Description |
|---|---|---|
| `map_yaml` | `''` | Optional path to ROS 2 map `.yaml` file |
| `--zones` | `''` | Optional explicit path to `.zones.yaml` file |
| `--no-ros` | `False` | Disable live ROS 2 bridge (offline editor mode) |

### `quick_start.py`

Interactive Tkinter Quick Start wizard: select from saved maps or create a new map via SLAM (`mapping.launch.py` + `save_map`), define semantic areas on the map (or prompts to edit them if the map already has areas), configure navigation and ESP32 CYD Wi-Fi HUD streaming options, launch/control `traverse.launch.py` + `kerfus_cyd_bridge.py`, and send live voice commands or `/kerfus/thought` messages.

```bash
# Run directly from the repository root (auto-sources ROS 2 when launching navigation)
./quick_start.py [--maps-dir DIR]

# Or via ROS 2
ros2 run kerfus_nav quick_start [--maps-dir DIR]
```

| Variable (CLI arg) | Default | Description |
|---|---|---|
| `--maps-dir` | `<repo>/maps` | Directory containing saved ROS 2 map `.yaml` files |

### `save_map.py`

```bash
ros2 run kerfus_nav save_map <output_path_prefix>
```

| Variable (CLI arg) | Default | Description |
|---|---|---|
| `output_path_prefix` | *(required)* | Output path prefix (writes `<prefix>.yaml` and `<prefix>.pgm`) |

---

## Support / Library Python Files

| File | Role | Variables / Environment |
|---|---|---|
| `kerfus_nav/map_zones.py` | Library imported by `map_editor.py`, `voice_navigator.py`, `area_traverser.py` | None (not run directly) |
| `kerfus_nav/speech_engine.py` | Library imported by `voice_navigator.py` and `map_editor.py` | `KERFUS_VOSK_MODEL` (optional env var for Vosk model directory) |
| `test/test_zones_and_voice.py` | `pytest` unit/GUI test suite | None |
