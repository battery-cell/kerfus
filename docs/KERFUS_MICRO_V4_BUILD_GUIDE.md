# Kerfus Micro v4 — Shared Top-Cover Build Guide (Xbox 360 Kinect & RPLIDAR A1M8)

**Kerfus Micro v4** uses the **EXACT SAME unchanged original top shell (`03_Top_Cover_PrintUpsideDown.stl`)** for BOTH a **base-detached Xbox 360 Kinect v1 (Model 1414 / 1473)** and an **RPLIDAR A1M8** — **zero reprinting of ANY base chassis part (`01` through `05`) and no extra RPLIDAR adapter plate!**

- **Single-Part Drop-In Upgrade (`06_Kinect_Bar_Cradle.stl` only!):**
  - `01_Lower_Tub.stl`, `02_Electronics_Deck.stl`, `03_Top_Cover_PrintUpsideDown.stl`, `04_Rear_Battery_Door.stl`, and `05_Wheel_77mm_Print_x2.stl` are **100% unchanged** from the base RPLIDAR Micro v4 build!
  - The unchanged `03_Top_Cover`'s existing **4× M2.5 mounting holes** (`(-28, ±28)` and `(+42, ±20) mm`, all with `11.6–30.5 mm` of underside clearance) and **`10 × 20 mm` rear cable slot** (`X[-50..-40]`) serve BOTH sensors directly:
    - **Config A — Xbox 360 Kinect v1** on `06_Kinect_Bar_Cradle.stl` (`218 × 280 × 143.5 mm`, 58°×43° RGB-D, CG dead-center over drive axle, unobstructed FOV). Twin rear mounting ears capture `(-28, ±28)` while leaving a `39 mm` open bay straight into the rear cable slot.
    - **Config B — RPLIDAR A1M8** bolted **directly** onto `03_Top_Cover` (`218 × 182 × 153.1 mm`, 100% open 360° laser scan — no adapter plate needed!).
  - Both configurations fit well inside **`350 × 350 × 600 mm`**, and every printable part fits flat on any `220 × 220 mm` printer with **ZERO supports**.
- **Automatic Sensor Switching in ROS 2:**
  - On the Raspberry Pi 4, `sensor_type:=auto` (default) **auto-detects over USB** whether the Xbox 360 Kinect or RPLIDAR A1M8 is plugged in, automatically loading the matching URDF/meshes, driver (`kinect_driver` + `depthimage_to_laserscan` OR `rplidar_ros`), and SLAM/Nav2 parameter profile (`*_kinect.yaml` vs `*_lidar.yaml`)!
  - In Gazebo simulation, switch anytime with `sensor_type:=kinect` or `sensor_type:=lidar`.
- **Moving & Power (Unchanged Lower Tub & Electronics Deck!):**
  - **ESP32 DOIT DevKit V1** (USB FreeRTOS motor controller) + **L298N Dual H-Bridge** + 2× **12V JGY-370** 200 RPM motors + `Ø77 mm` wheels + 2× **Pololu 1/2" casters**.
  - **12V 3S 18650 battery pack** (AMASS XT60) + **XY-3606** (`9–36 V → 5 V 5 A`) buck + **2× WAGO 221-415** buses (free ports power Kinect 12V via an optional 2-pin XT30/JST quick-disconnect tucked inside the rear cable slot!) + **10 A fuse** + **4010 top-rear cooling fan**.

---

## 1. Visual Overview

| Config A — Xbox 360 Kinect (`218 × 280 × 143.5 mm`) | Config B — RPLIDAR A1M8 Direct (`218 × 182 × 153.1 mm`) |
|---|---|
| ![Config A Kinect Front 3/4](renders_micro/01_micro_front_iso.png) | ![Config B RPLIDAR Front 3/4](renders_micro/09_micro_rplidar_config.png) |

| Shared Original `03_Top_Cover` + `06_Kinect_Bar_Cradle` | Exploded Stack (Unchanged `01–05` + Direct LiDAR & Kinect Cradle) |
|---|---|
| ![Shared Top Cover and Kinect Cradle](renders_micro/08_micro_kinect_mount.png) | ![Exploded Stack](renders_micro/06_micro_exploded.png) |

| Rear 3/4 (Shared `10 × 20 mm` Cable Slot, 4010 Fan & Battery Door) | Side Profile (`143.5 mm` Kinect, CG Centered Over Drive Axle) |
|---|---|
| ![Rear 3/4 Isometric](renders_micro/02_micro_rear_iso.png) | ![Side Profile](renders_micro/03_micro_side_profile.png) |

| Unchanged Internals + Shared 4× M2.5 Bolt Clearance | Rear Power & Free 12V WAGO Ports for Kinect Tap |
|---|---|
| ![Internals Front Iso](renders_micro/04_micro_internals_iso.png) | ![Internals Rear Iso](renders_micro/05_micro_internals_rear.png) |

---

## 2. Power Architecture & Quick-Swap Wiring

```mermaid
flowchart LR
    BAT["Small 12V Battery<br/>3S 18650 Pack (11.1-12.6V)<br/>3S 20A BMS + XT60"] -->|16 AWG +12V| FUSE["10A Mini ATO<br/>Blade Fuse"]
    FUSE -->|16 AWG| W12["WAGO 221-415<br/>+12V Bus (5 ports)"]
    BAT -->|16 AWG GND| WGND["WAGO 221-415<br/>GND Bus (5 ports)"]

    W12 -->|18 AWG| XY["XY-3606 Buck<br/>9-36V -> 5V 5A"]
    WGND -->|18 AWG| XY
    XY -->|USB-A -> USB-C| RPI["Raspberry Pi 4<br/>Model B (ROS 2)"]
    XY -->|5V Screw Term| FAN["4010 5V Top-Rear<br/>Cooling Fan"]

    W12 -->|18 AWG + XT30/JST| KIN["Config A: Xbox 360 Kinect<br/>(12V ~0.7A + USB-A)"]
    WGND -->|18 AWG + XT30/JST| KIN
    RPI <-->|USB-A (swap)| KIN
    RPI <-->|USB /dev/kerfus_lidar (swap)| LID["Config B: RPLIDAR A1M8<br/>(5V USB-powered)"]

    W12 -->|18 AWG| L298["L298N Dual<br/>H-Bridge Driver"]
    WGND -->|18 AWG| L298
    L298 -->|OUT1/OUT2| ML["Left JGY-370<br/>12V 200RPM Motor"]
    L298 -->|OUT3/OUT4| MR["Right JGY-370<br/>12V 200RPM Motor"]

    RPI <-->|USB /dev/kerfus_mcu| ESP["ESP32 DOIT DevKit V1<br/>FreeRTOS Motor MCU"]
    ESP -->|D32-D14 straight ribbon + GND| L298
```

### Sensor Swap Workflow (Shared 4× M2.5 Holes on Unchanged `03_Top_Cover`)
- Terminate a short 18 AWG 12V pigtail from the free ports on `WAGO 221-415` (`+12V` and `GND`) to a **2-pin XT30 or JST-SM female plug** right under `03_Top_Cover`'s existing `10 × 20 mm` rear cable slot (`X[-50..-40]`), alongside the sensor USB cable routed to RPi 4.
- Both sensors share the exact same **4× M2.5 holes** (`(-28, ±28)` and `(+42, ±20) mm`) on the unchanged `03_Top_Cover`:
  - **RPLIDAR A1M8:** Bolts directly onto `03_Top_Cover` with **4× M2.5×8 mm screws** from underneath into the RPLIDAR's threaded legs.
  - **Xbox 360 Kinect:** Drop **4× DIN 934 M2.5 hex nuts** into the open-top hex pockets of `06_Kinect_Bar_Cradle` (recessed below the `Z = 92 mm` Kinect seat) and fasten with the **exact same 4× M2.5×8 or M2.5×10 mm screws** from underneath `03_Top_Cover` — OR drop **4× M2.5×10/12 mm socket/pan-head screws** in from the top with M2.5 nuts underneath `03_Top_Cover`.

### Power Budget
- **Config A (Xbox 360 Kinect, tilt base removed):** RPi 4 + ESP32 + 4010 Fan (`~10.5 W`) + Kinect 12V (`~7.5 W`) + 2× JGY-370 cruising (`~7.2 W`) → **`~25.2 W` (~2.25 A @ 11.1 V, ~1.3–1.5 hr)**. *(A 3S 18650 pack powers the Kinect directly down to ~10.5 V; recharge around 10.6–10.8 V.)*
- **Config B (RPLIDAR A1M8):** RPi 4 + RPLIDAR + ESP32 + 4010 Fan (`~12.9 W`) + 2× JGY-370 (`~7.2 W`) → **`~20.1 W` (~1.81 A @ 11.1 V, ~1.6–1.8 hr)**.

### ESP32 DOIT DevKit V1 ↔ L298N Easy-Wire Pinout (`firmware/kerfus_motor_esp32/include/config.h`)
| Function | ESP32 Left Header | L298N Pin | Notes |
|---|---|---|---|
| Left PWM | **D32** (`GPIO 32`, Pin 6) | `ENA` | **Remove ENA jumper cap** (20 kHz LEDC PWM) |
| Left Dir 1 | **D33** (`GPIO 33`, Pin 7) | `IN1` | Boot-safe digital output |
| Left Dir 2 | **D25** (`GPIO 25`, Pin 8) | `IN2` | Boot-safe digital output |
| Right Dir 1 | **D26** (`GPIO 26`, Pin 9) | `IN3` | Boot-safe digital output |
| Right Dir 2 | **D27** (`GPIO 27`, Pin 10) | `IN4` | Boot-safe digital output |
| Right PWM | **D14** (`GPIO 14`, Pin 11) | `ENB` | **Remove ENB jumper cap** (20 kHz LEDC PWM) |
| Common Ground | **GND** (Pin 14) | `GND` | Tie to L298N GND & WAGO GND |

---

## 3. 3D Printing Guide (`printable_stls_micro/`)

Every part fits flat on any **`220 × 220 mm`** printer with **ZERO support material**.
**Settings:** `0.20 mm` layer height, 3 walls, 20% gyroid infill, PETG (recommended) or PLA+.

| STL File | Qty | Dimensions (X × Y × Z mm) | Est. Filament | Status / Print Orientation |
|---|---:|---|---:|---|
| `01_Lower_Tub.stl` | 1 | `218.0 × 144.0 × 48.0` | ~95 g | **UNCHANGED** *(no reprint!)* / Flat, zero supports |
| `02_Electronics_Deck.stl` | 1 | `210.4 × 136.4 × 14.7` | ~31 g | **UNCHANGED** *(no reprint!)* / Flat, zero supports |
| `03_Top_Cover_PrintUpsideDown.stl` | 1 | `218.0 × 144.0 × 37.0` | ~60 g | **UNCHANGED** *(shared by BOTH sensors — no reprint!)* / Flat roof-down, zero supports |
| `04_Rear_Battery_Door.stl` | 1 | `35.7 × 84.2 × 3.4` | ~2 g | **UNCHANGED** *(no reprint!)* / Flat, zero supports |
| `05_Wheel_77mm_Print_x2.stl` | **2** | `77.0 × 77.0 × 18.0` | ~23 g ea | **UNCHANGED** *(no reprint!)* / Flat, zero supports |
| `06_Kinect_Bar_Cradle.stl` | 1 | `96.0 × 184.0 × 23.0` | ~34 g | **NEW** (Config A Kinect Cradle — only part to print!) / Flat right-side-up, zero supports |
| **KINECT UPGRADE ONLY** | **1 part** | **96 × 184 × 23 mm** | **~34 g** | **ZERO supports, ZERO lid reprint!** |

---

## 4. Hardware & Fasteners for the Shared Top Shell
- **4× M2.5 × 8 mm (or M2.5 × 10 mm) screws** — shared fasteners for BOTH RPLIDAR A1M8 (direct into threaded legs) AND `06_Kinect_Bar_Cradle` (into captive top hex nuts; or use M2.5×10/12 top-down with nuts under `03_Top_Cover`)!
- **4× M2.5 hex nuts (DIN 934, 5.0 mm AF)** — drop into `06_Kinect_Bar_Cradle`'s open-top `5.25 mm AF` hex pockets (recessed below the `Z = 92 mm` Kinect seat) for bottom-up mounting, or install underneath `03_Top_Cover` for top-down mounting.
- **2× 15 mm Velcro straps or 4.8 mm zip ties** — lock the base-detached Xbox 360 Kinect bar onto the `Y = ±80 mm` outer cradle wings (16+ mm clear of all 3 optical lenses).
- *(Optional)* **1 pr XT30 or JST-SM 2-pin connector** on free WAGO 221-415 ports for easy 12V Kinect disconnect through the `10 × 20 mm` rear cable slot.
- *(All lower tub, deck, top cover, fan, caster, motor, and wheel fasteners are 100% unchanged from the base Micro v4 build.)*

---

## 5. Assembly & ROS 2 Runbook

### A. Sensor Mounting on the Unchanged `03_Top_Cover`
1. **Route Wiring Once:** Bolt the 4010 cooling fan under `03_Top_Cover`'s rear grille and route an optional 12V XT30/JST pigtail (from free WAGO ports) plus USB cable up to the existing `10 × 20 mm` rear cable slot (`X[-50..-40]`).
2. **Config A — Xbox 360 Kinect (Upside-Down or Right-Side-Up):**
   - Drop **4× M2.5 hex nuts** into `06_Kinect_Bar_Cradle`'s 4 open-top hex pockets (`(-28, ±28)` on the twin rear ears and `(+42, ±20)` in the bed), then bolt the cradle onto `03_Top_Cover`'s existing 4× M2.5 RPLIDAR holes from underneath with **4× M2.5×8 or M2.5×10 mm screws** (or insert 4× M2.5×10/12 mm screws top-down with nuts underneath — all 4 holes have `11.6–30.5 mm` of underside clearance!).
   - Remove the Kinect's 4× T6 & 4× PH0 base screws, unplug/clip & insulate the 2-wire tilt motor, detach the motorized foot/neck keeping the main USB+12V cable intact, seat the Kinect bar **upside-down** (smooth flat top resting flush on the cradle bed, cable looping cleanly between the twin rear ears into the rear slot — `kinect_flip_180:=true` is enabled by default in `hardware.launch.py` so RGB, depth, and `/scan` are automatically un-mirrored; the symmetric cradle with Ø32 mm circular pivot well also fits right-side-up if you pass `kinect_flip_180:=false`), and strap at `Y = ±80 mm`.
3. **Config B — RPLIDAR A1M8 (Direct Mount, Zero Adapter Plate):**
   - Undo the 4× M2.5 screws to lift off `06_Kinect_Bar_Cradle`, drop the RPLIDAR A1M8 directly onto the exact same 4× M2.5 holes on `03_Top_Cover`, fasten with the same 4× M2.5×8 mm screws from underneath, and plug its USB cable through the rear slot!

### B. Raspberry Pi 4 Software Setup & Launch Commands
```bash
# 1. Install Kinect + depth-to-scan + RPLIDAR packages once on Raspberry Pi 4
sudo apt update
sudo apt install libfreenect0.5 libfreenect-dev ros-humble-depthimage-to-laserscan ros-humble-rplidar-ros

# 2. Install dual-sensor udev rules (Kinect 1414/1473 + /dev/kerfus_lidar + /dev/kerfus_mcu)
sudo cp ~/freecadprojects/kerfus/firmware/kerfus_motor_esp32/99-kerfus-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

# 3. Build workspace
source /opt/ros/humble/setup.bash
cd ~/freecadprojects/kerfus/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

```bash
# --- GAZEBO SIMULATION (switch sensor anytime with one flag!) ---
ros2 launch kerfus_nav sim.launch.py sensor_type:=kinect    # Xbox 360 Kinect + cradle
ros2 launch kerfus_nav sim.launch.py sensor_type:=lidar     # RPLIDAR A1M8 direct on 03_Top_Cover
ros2 launch kerfus_nav mapping.launch.py sensor_type:=kinect
ros2 launch kerfus_nav mapping.launch.py sensor_type:=lidar

# --- REAL HARDWARE (Raspberry Pi 4 — auto-detects plugged-in USB sensor!) ---
ros2 launch kerfus_nav hardware.launch.py                   # sensor_type:=auto detects Kinect or RPLIDAR!
ros2 launch kerfus_nav mapping.launch.py use_sim:=false
ros2 launch kerfus_nav traverse.launch.py use_sim:=false map:=~/freecadprojects/kerfus/maps/my_area.yaml
```
