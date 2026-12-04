# Kerfus Autonomous Navigation (ROS 2 Humble + Nav2 + SLAM)

Autonomous mapping and area-traversal stack built directly from `Kerfus_corpus.FCStd` for **Gazebo Classic 11 simulation** and **Raspberry Pi 4 + RPLIDAR hardware**.

## Robot Geometry (extracted from `Kerfus_corpus.FCStd`)

| Parameter | Value |
|---|---|
| Chassis (`chassis.stl`) | `346.1 mm × 280.0 mm × 85.0 mm` |
| Drive wheels (`wheel.stl`) | `44.0 mm` diameter (`r = 0.022 m`), `20.0 mm` width |
| Wheel separation | `300.0 mm` (`0.300 m`) |
| RPLIDAR (`lidar.stl`) | Mounted at `(+0.055, 0.0, +0.115) m` in `base_link` (`laser_frame`) |

## Workspace Structure

```text
kerfus/
├── Kerfus_corpus.FCStd            # Original FreeCAD CAD assembly
├── maps/                          # Saved maps (includes sample kerfus_arena.yaml)
└── ros2_ws/src/kerfus_nav/
    ├── urdf/                      # kerfus.urdf.xacro + kerfus_gazebo.xacro
    ├── meshes/                    # Exported chassis.stl, wheel.stl, lidar.stl (meters)
    ├── worlds/                    # kerfus_arena.world (10m x 8m multi-room arena)
    ├── config/                    # nav2_params.yaml, mapper_params_online_async.yaml, sample_waypoints.yaml
    ├── rviz/                      # kerfus_nav.rviz
    ├── launch/                    # mapping.launch.py, traverse.launch.py, sim.launch.py, hardware.launch.py
    └── kerfus_nav/
        ├── import_cad.py          # FreeCAD (.FCStd) & STEP (.step/.stp) assembly importer
        ├── frontier_explorer.py   # Autonomous SLAM frontier exploration node
        ├── area_traverser.py      # Autonomous map-coverage & waypoint traversal node
        ├── map_zones.py           # Semantic map area storage & natural-language matcher
        ├── map_editor.py          # Interactive PyQt5 map & area editor GUI
        ├── speech_engine.py       # Multi-backend STT (Vosk/Whisper/Google) + VAD + TTS
        ├── voice_navigator.py     # ROS 2 voice & semantic area navigation node
        ├── save_map.py            # Fast Nav2-compatible map saver
        └── serial_diff_drive.py   # Real-hardware motor controller + odometry bridge
```

---

## Importing FreeCAD (`.FCStd`) or STEP (`.step`/`.stp`) Assemblies

Kerfus can ingest **any FreeCAD assembly (`.FCStd`)**, **exported `.step`/`.stp` assembly**, or a **folder of `.step` parts** directly. The importer automatically extracts all assembly sub-parts with their hierarchical placements (chassis, wheels, RPLIDAR, gearmotors, Raspberry Pi 4, plates, upper body, etc.), exports scaled STL meshes, regenerates `urdf/cad_geometry.xacro` & `config/cad_metadata.yaml`, and updates Nav2's costmap footprint.

### Option 1 — Import Once via CLI

```bash
ros2 run kerfus_nav import_cad /home/lemon/freecadprojects/kerfus/Kerfus_corpus.FCStd
# Or from a STEP assembly or folder of STEP files:
ros2 run kerfus_nav import_cad /path/to/my_kerfus_assembly.step
```

### Option 2 — Pass `cad_file:=` Directly at Launch Time

```bash
ros2 launch kerfus_nav mapping.launch.py \
  cad_file:=/home/lemon/freecadprojects/kerfus/Kerfus_corpus.FCStd \
  use_sim:=true auto_explore:=true

# Works identically with .step assemblies and traverse.launch.py:
ros2 launch kerfus_nav traverse.launch.py \
  cad_file:=/path/to/my_kerfus_assembly.step \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml
```

**Part naming hints** (matched case-insensitively on FreeCAD Labels or STEP part names):
- `body` / `corpus` / `chassis` / `frame` → main chassis & collision bounds
- `wheel` / `kolo` / `tire` → drive wheel mesh, radius, width & track separation
- `lidar` / `rplidar` / `laser` / `scanner` → LiDAR mesh & `laser_frame` optical height
- Everything else (e.g. `Getriebe Motor`, `Raspberry Pi 4`, `connector_plate`, upper body, head, trays) → automatically exported to `meshes/parts/` and rendered on `base_link` in Gazebo & RViz2.

---

## Quick Start (Build & Source)

Run this once (or whenever you edit files):

```bash
source /opt/ros/humble/setup.bash
cd ~/freecadprojects/kerfus/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

*(In every new terminal, run `source /opt/ros/humble/setup.bash && source ~/freecadprojects/kerfus/ros2_ws/install/setup.bash`.)*

---

## Mode 1: Mapping Mode (Map Out Areas)

### Option A — Autonomous Mapping (Kerfus explores and maps on its own)

```bash
ros2 launch kerfus_nav mapping.launch.py \
  use_sim:=true \
  auto_explore:=true \
  save_map_path:=/home/lemon/freecadprojects/kerfus/maps/my_area
```

- Launches Gazebo Classic 11 + `slam_toolbox` + Nav2 + RViz2 + `frontier_explorer`.
- Orange spheres in RViz show detected unexplored frontiers; the green sphere is the current target.
- When all reachable areas are mapped, Kerfus automatically saves `my_area.yaml` and `my_area.pgm`.

### Save a Map Manually at Any Time

Open a second terminal while mapping is running:

```bash
source /opt/ros/humble/setup.bash
source ~/freecadprojects/kerfus/ros2_ws/install/setup.bash
ros2 run kerfus_nav save_map ~/freecadprojects/kerfus/maps/my_area
```

### Option B — Manual / Teleop Mapping

```bash
ros2 launch kerfus_nav mapping.launch.py use_sim:=true auto_explore:=false
```

Then drive with keyboard in another terminal (or click **Nav2 Goal** in RViz2):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

---

## Mode 2: Traversal Mode (Traverse Mapped Areas)

A sample map from our test run is already saved at `maps/kerfus_arena.yaml`.

### Option A — Automatic Full-Area Coverage Traversal

```bash
ros2 launch kerfus_nav traverse.launch.py \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml \
  use_sim:=true \
  auto_patrol:=true \
  loop_patrol:=true
```

- Launches Gazebo + `map_server` + `amcl` + Nav2 + RViz2 + `area_traverser`.
- `area_traverser` automatically computes an obstacle-cleared coverage tour over all reachable space in the map (shown as cyan markers and path in RViz2) and patrols it continuously.
- Add `loop_patrol:=false` for a single full pass, or adjust spacing with `waypoint_spacing_m:=1.6`.

### Option B — Custom Waypoint List

```bash
ros2 launch kerfus_nav traverse.launch.py \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml \
  waypoints_file:=$(ros2 pkg prefix kerfus_nav)/share/kerfus_nav/config/sample_waypoints.yaml
```

### Option C — Interactive RViz2 Goals Only

```bash
ros2 launch kerfus_nav traverse.launch.py \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml \
  auto_patrol:=false
```

Use **2D Pose Estimate** (if starting away from `(0, 0)`) and **Nav2 Goal** in RViz2 to send Kerfus anywhere on the map.

---

## Mode 3: Semantic Map Editor & Voice Navigation

Describe rooms and areas directly on any saved map, then tell Kerfus where to go by voice (or text/topic)!

### 1. Describe Areas with the Interactive Map Editor

Launch the PyQt5 Map Editor on any saved `.yaml` map (works both standalone offline and live-connected to ROS 2):

```bash
ros2 run kerfus_nav map_editor /home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml
# Or launch it right alongside simulation + RViz2:
ros2 launch kerfus_nav traverse.launch.py \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml \
  auto_patrol:=false map_editor:=true
```

**Map Editor Features:**
- **Draw Polygon (`P`) / Draw Rectangle (`R`)**: Outline rooms or regions directly on the occupancy grid; Kerfus automatically places the target goal pose on a safe obstacle-free spot inside the area.
- **Describe Each Area**: Assign a **Name** (e.g. `Kitchen`), spoken **Aliases** (e.g. `snacks, pantry`), a free-text **Description** (e.g. `"North-west room with coffee station and snack shelves"`), color, and arrival heading (`G`).
- **Edit Map Pixels (`B`)**: Optionally clean up SLAM noise or paint virtual keep-out walls on the `.pgm` map.
- **Hot Reload**: Pressing `Ctrl+S` saves `<map_name>.zones.yaml` next to your map (e.g. `maps/kerfus_arena.zones.yaml`); `voice_navigator` automatically detects changes and updates RViz2 markers (`Named Areas`) live!
- **Built-in Voice / Command Tester**: Type a phrase or click **🎤 Speak Command** inside the editor to verify matching and dispatch goals immediately.

### 2. Enable Microphone Voice Recognition

Microphone capture uses built-in Linux `parec`/`arecord` + adaptive Voice Activity Detection (no PyAudio compilation required). Install **any one** Speech-to-Text engine:

```bash
# Option A — Offline Vosk (fast & lightweight, recommended for Raspberry Pi 4 + desktop)
pip install vosk
mkdir -p ~/.cache/kerfus && cd ~/.cache/kerfus
wget https://alphacephei.com/vosk/models/vosk-model-small-en-us-0.15.zip
unzip vosk-model-small-en-us-0.15.zip

# Option B — Offline faster-whisper (highest accuracy for natural descriptions)
pip install faster-whisper

# Option C — Online Google Web Speech API (quickest setup)
pip install SpeechRecognition
```

### 3. Tell Kerfus Where to Go

Launch traversal mode with voice control (enabled by default in `traverse.launch.py`, auto-loading `<map>.zones.yaml`):

```bash
ros2 launch kerfus_nav traverse.launch.py \
  map:=/home/lemon/freecadprojects/kerfus/maps/kerfus_arena.yaml \
  auto_patrol:=false \
  voice_control:=true
```

*(Optional flags: `wake_word:=kerfus`, `voice_backend:=vosk|faster_whisper|google`, `enable_tts:=true`.)*

**Example Voice Commands** (also works via ROS 2 topic without a mic!):
- `"Go to the kitchen"` / `"Drive to the charging dock"` (matches **name** or **aliases**)
- `"Take me where the coffee station is"` (matches keywords in your **area descriptions**!)
- `"Go to kitchen then office then home"` (multi-stop route sequence)
- `"Patrol the lounge"` (generates a coverage tour restricted to that area's polygon)
- `"Start patrol"` / `"Stop"` / `"Where are you?"` / `"List areas"`

Send a command from any terminal or external app via `/kerfus/voice_command`:

```bash
ros2 topic pub --once /kerfus/voice_command std_msgs/msg/String "{data: 'go to the kitchen'}"
```

---

## Running on Real Hardware (Raspberry Pi 4 + RPLIDAR)

The exact same launch files work on the physical robot by setting `use_sim:=false` (and `rviz:=false` if running headless over SSH on the Pi):

1. **Install hardware dependencies on the Pi (Ubuntu 22.04 + ROS 2 Humble):**
   ```bash
   sudo apt install ros-humble-rplidar-ros python3-serial
   ```
2. **Copy `ros2_ws` to the Pi and build with `colcon build --symlink-install`.**
3. **Motor controller MCU serial protocol (`serial_diff_drive.py`, 115200 baud, `/dev/ttyACM0`):**
   - Pi sends target wheel angular speeds: `V <left_rad_s> <right_rad_s>\n`
   - MCU replies with cumulative wheel encoder angles: `E <left_rad> <right_rad>\n`
   - *(If no encoders/MCU are attached yet, `serial_diff_drive` falls back to open-loop dead-reckoning for bench testing.)*
4. **Launch Mapping or Traversal on the Pi:**
   ```bash
   # Autonomous mapping on real hardware
   ros2 launch kerfus_nav mapping.launch.py use_sim:=false rviz:=false auto_explore:=true

   # Autonomous traversal on real hardware
   ros2 launch kerfus_nav traverse.launch.py use_sim:=false rviz:=false map:=/path/to/your_map.yaml
   ```
   *(To customize USB ports—e.g. RPLIDAR on `/dev/ttyUSB0` or A3/S1 at `256000` baud—adjust defaults in `launch/hardware.launch.py` or launch `hardware.launch.py` directly with `lidar_port:=... lidar_baudrate:=... serial_port:=...`.)*
