# Kerfus Micro v4 — Bare-Essentials Compact Rover Build Guide (ESP32 FreeRTOS Edition)

**Kerfus Micro v4** strips out the shelves, tall body tower, and head screen to give you an **ultra-compact, bare-essentials autonomous ROS 2 rover** strictly built for **moving and seeing**:
- **Compact Envelope (`350 × 350 × 600 mm` Verified):**
  - Body: **`218 × 144 × 85 mm`** (`218 × 182 mm` over wheels — lower-profile `37 mm` top shell!)
  - Total Standing Height (floor to top of RPLIDAR A1M8): **`153.1 mm`**
  - Margin inside `350 × 350 × 600 mm`: **`132 mm` (X), `168 mm` (Y), `447 mm` (Z)** — every printable part fits flat on any `220 × 220 mm` or `350 × 350 mm` build plate with **ZERO supports** (`~236 g` total filament!).
- **Moving (USB FreeRTOS ESP32 Motor Control):**
  - **ESP32 DOIT DevKit V1** connected via USB to the Raspberry Pi 4 (powered directly from RPi 4 USB) running real multi-core **FreeRTOS** motor control (`firmware/kerfus_motor_esp32/` — 50 Hz `vTaskDelayUntil` control task on Core 1, serial parser & LED/VBAT telemetry on Core 0, 20 kHz LEDC hardware PWM, 500 ms safety watchdog, slew-rate limiter).
  - **L298N Dual H-Bridge**, 2× **12V JGY-370** 200 RPM worm-gear motors, `Ø77 mm` spoked wheels (`2.90 km/h` max, `164 mm` track), and 2× **Pololu 1/2" metal ball casters** (`13.5 mm` ground clearance).
- **Seeing:**
  - **100% unobstructed 360° RPLIDAR A1M8** mounted directly on top (`Z = 126 mm` scan plane).
  - Optional front **Raspberry Pi Camera v2/v3 pinhole mount** (`Ø8 mm` lens + `21 × 12.5 mm` M2 pattern) on the front nose.
- **Streamlined 12V Battery & Single XY-3606 Buck Architecture:**
  - Small **12V 3S 18650 battery pack** (rear slide-out door + **AMASS XT60** quick disconnect — unchanged `01_Lower_Tub`!)
  - **Single Buck Converter — XY-3606** (`9–36 V → 5 V 5 A` DC-DC buck with USB-A + screw terminal outputs) feeding the **Raspberry Pi 4** (which powers the **ESP32** and **RPLIDAR A1M8** via USB) plus the **4010 top-rear cooling fan**.
  - **2× WAGO 221-415** 5-port lever buses and **10 A mini blade fuse** (no rear rocker switch, voltmeter, or charge jack — disconnect via XT60 in the rear battery hatch).

---

## 1. Visual Overview

| Front 3/4 Standing View (`218 × 182 × 153 mm`) | Rear 3/4 (Clean Rear Wall & Top-Rear 4010 Fan) |
|---|---|
| ![Front 3/4 Isometric](renders_micro/01_micro_front_iso.png) | ![Rear 3/4 Isometric](renders_micro/02_micro_rear_iso.png) |

| Side Profile (`153 mm` Standing, 100% Open 360° LiDAR) | Exploded 4-Part Assembly (`~188 g` Frame!) |
|---|---|
| ![Side Profile](renders_micro/03_micro_side_profile.png) | ![Exploded Assembly](renders_micro/06_micro_exploded.png) |

| Compact Internals (12V 3S Pack, XY-3606, L298N, RPi 4, ESP32) | Rear Power Distribution (XY-3606, WAGOs, 10A Fuse, Top-Rear Fan) |
|---|---|
| ![Internals Front Iso](renders_micro/04_micro_internals_iso.png) | ![Internals Rear Iso](renders_micro/05_micro_internals_rear.png) |

---

## 2. Power Architecture, XY-3606 Converter & Wiring

```mermaid
flowchart LR
    BAT["Small 12V Battery<br/>3S 18650 Pack (11.1-12.6V)<br/>3S 20A BMS + XT60"] -->|16 AWG +12V| FUSE["10A Mini ATO<br/>Blade Fuse"]
    FUSE -->|16 AWG| W12["WAGO 221-415<br/>+12V Bus"]
    BAT -->|16 AWG GND| WGND["WAGO 221-415<br/>GND Bus"]

    W12 -->|18 AWG| XY["XY-3606 Buck<br/>9-36V -> 5V 5A"]
    WGND -->|18 AWG| XY
    XY -->|USB-A -> USB-C| RPI["Raspberry Pi 4<br/>Model B (ROS 2)"]
    XY -->|5V Screw Term| FAN["4010 5V Top-Rear<br/>Cooling Fan"]

    W12 -->|18 AWG| L298["L298N Dual<br/>H-Bridge Driver"]
    WGND -->|18 AWG| L298
    L298 -->|OUT1/OUT2| ML["Left JGY-370<br/>12V 200RPM Motor"]
    L298 -->|OUT3/OUT4| MR["Right JGY-370<br/>12V 200RPM Motor"]

    RPI <-->|USB /dev/kerfus_lidar| LIDAR["RPLIDAR A1M8<br/>Top 360° Scanner"]
    RPI <-->|USB /dev/kerfus_mcu| ESP["ESP32 DOIT DevKit V1<br/>FreeRTOS Motor MCU"]
    ESP -->|D32-D14 straight ribbon + GND| L298
```

### Power Budget & Runtime
- **5V Rail (XY-3606 `5V 5A` Buck):** RPi 4 (`~8 W`) + RPLIDAR A1M8 (`~2.3 W`) + ESP32 via RPi USB (`~0.6 W`) + 4010 5V Cooling Fan (`~0.75 W`) → `~12.9 W` from 12V bus (`~1.16 A` avg, `~2.3 A` peak).
- **12V Motor Drive (`L298N`):** 2× JGY-370 cruising (`~7.2 W` avg, `~3.6 A` stall peak).
- **Total Average Draw:** **`~20.1 W` (`~1.81 A` @ 11.1 V)** → **~1.6–1.8 hours** continuous runtime on 3× 3500 mAh 18650 cells (~34 Wh usable), protected by a **10 A** mini blade fuse.

### ESP32 DOIT DevKit V1 ↔ L298N Easy-Wire Pinout (`firmware/kerfus_motor_esp32/include/config.h`)
Uses a **straight 1-to-1 6-wire ribbon** across ESP32 left header pins 6–11 (`D32..D14` → `ENA..ENB`) with **zero crossed wires**, plus `GND` on the same header (Pin 14):

| Function | ESP32 Left Header | L298N Pin | Notes |
|---|---|---|---|
| Left PWM | **D32** (`GPIO 32`, Pin 6) | `ENA` | **Remove ENA jumper cap** (20 kHz LEDC PWM) |
| Left Dir 1 | **D33** (`GPIO 33`, Pin 7) | `IN1` | Boot-safe digital output (or FWD PWM in 4-wire `DUAL_PWM`) |
| Left Dir 2 | **D25** (`GPIO 25`, Pin 8) | `IN2` | Boot-safe digital output (or REV PWM in 4-wire `DUAL_PWM`) |
| Right Dir 1 | **D26** (`GPIO 26`, Pin 9) | `IN3` | Boot-safe digital output (or FWD PWM in 4-wire `DUAL_PWM`) |
| Right Dir 2 | **D27** (`GPIO 27`, Pin 10) | `IN4` | Boot-safe digital output (or REV PWM in 4-wire `DUAL_PWM`) |
| Right PWM | **D14** (`GPIO 14`, Pin 11) | `ENB` | **Remove ENB jumper cap** (20 kHz LEDC PWM) |
| Common Ground | **GND** (Pin 14) | `GND` | Tie to L298N GND & WAGO GND; do **NOT** tie L298N `+5V` to ESP32 `3V3`/`VIN` |
| *(Optional)* Left Encoder A / B | **RX2 / TX2** (`GPIO 16 / 17`) | Hall Ch A / B | Set `HAS_ENCODERS 1` in `config.h` |
| *(Optional)* Right Encoder A / B | **D18 / D19** (`GPIO 18 / 19`) | Hall Ch A / B | Set `HAS_ENCODERS 1` in `config.h` |
| *(Optional)* Battery Sense | **D34** (`GPIO 34`, ADC1) | 47kΩ / 10kΩ divider | Set `ENABLE_VBAT_SENSE 1` in `config.h` |
| Onboard Status LED | **D2** (`GPIO 2`) | Onboard Blue LED | 1 Hz = idle, Solid = driving, 5 Hz = watchdog/low-bat |

> **4-Wire Shortcut:** Set `DRIVER_MODE` to `DRIVER_MODE_DUAL_PWM` in `config.h`, leave the `ENA`/`ENB` jumpers **ON**, and wire only `D33..D27` → `IN1..IN4` + `GND`. If you plug the ribbon in flipped 180° or swap Left/Right motor leads, flip `L298N_RIBBON_REVERSED` or `SWAP_LEFT_RIGHT_MOTORS` to `1` without rewiring.

> **USB Port Tip (`udev`):** Both RPLIDAR A1M8 and ESP32 DevKit commonly enumerate as `/dev/ttyUSB0` & `/dev/ttyUSB1`. Install [`firmware/kerfus_motor_esp32/99-kerfus-usb.rules`](../firmware/kerfus_motor_esp32/99-kerfus-usb.rules) on the Raspberry Pi 4 so they always bind to `/dev/kerfus_lidar` and `/dev/kerfus_mcu`.

---

## 3. 3D Printing Guide (`printable_stls_micro/`)

Every part fits comfortably inside **`350 × 350 × 600 mm`** (and even on a **`220 × 220 mm`** Ender-3!) with **ZERO support material**.
**Settings:** `0.20 mm` layer height, 3 walls, 20% gyroid infill, PETG (recommended) or PLA+.

| STL File | Qty | Dimensions (X × Y × Z mm) | Est. Filament | Supports? |
|---|---:|---|---:|---|
| `01_Lower_Tub.stl` | 1 | `218.0 × 144.0 × 48.0` | ~95 g | **None** *(unchanged)* |
| `02_Electronics_Deck.stl` | 1 | `210.4 × 136.4 × 14.7` | ~31 g | **None** |
| `03_Top_Cover_PrintUpsideDown.stl` | 1 | `218.0 × 144.0 × 37.0` | ~60 g | **None** (prints flat roof-down!) |
| `04_Rear_Battery_Door.stl` | 1 | `35.7 × 84.2 × 3.4` | ~2 g | **None** *(unchanged)* |
| `05_Wheel_77mm_Print_x2.stl` | **2** | `77.0 × 77.0 × 18.0` | ~23 g ea | **None** (100% support-free flat base, 45° grooves & captive M4 nut hub!) |
| **TOTAL** | **6 prints** | **Max 218 × 144 × 48 mm** | **~234 g** *(¼ spool!)* | **ZERO!** |

> **Wheel Print & Hub Highlight:** `05_Wheel_77mm_Print_x2.stl` prints flat on the inner face with **zero overhangs > 45°** (solid Ø26 mm hub, 6 flush spokes, 45° trapezoidal O-ring grooves, open D-shaft through-bore, drop-in captive M4 hex nut pocket, and a pure 45° teardrop through-rim access port). See [`07_micro_wheel_clamp.png`](renders_micro/07_micro_wheel_clamp.png).

---

## 4. Bill of Materials (BOM)

### Core Parts Already Owned (`Kerfus_corpus.FCStd`)
- 1× **Raspberry Pi 4 Model B** + 32 GB microSD (Ubuntu 22.04 + ROS 2 Humble)
- 1× **RPLIDAR A1M8** (with USB UART board)
- 2× **12V JGY-370 Worm-Gear DC Motors** (200 RPM, 8 mm D-shaft)

### Add-On Parts Needed (~$77 total)
| Qty | Part | Exact Model / Spec | Est. Cost |
|---:|---|---|---:|
| 1 | **5V 5A Buck Converter** | **XY-3606** (`9–36 V → 5 V 5 A`, `63 × 27 mm`, USB-A + screw terminals) | $3.50 |
| 1 | **Dual H-Bridge Motor Driver** | **L298N Module** (`43 × 43 mm`) | $3.50 |
| 1 | **FreeRTOS Motor MCU** | **ESP32 DOIT DevKit V1** (30-pin) + 15 cm micro-USB data cable | $6.00 |
| 1 | **Small 12V Battery** | **3× 18650 3500 mAh cells + 3S holder + 3S 20A BMS** + 12.6V charger | $28.00 |
| 1 pr | **Battery Disconnect** | **AMASS XT60-M / XT60-F** pair | $2.00 |
| 2 | **Power Distribution Buses** | **WAGO 221-415** (5-port lever nuts) | $2.50 |
| 1 | **Main Fuse** | Inline mini ATO blade fuse holder + **10 A fuse** | $2.00 |
| 1 | **Cooling Fan** | **4010 5V** axial fan (`40 × 40 × 10 mm`, mounted flat under rear roof) | $3.50 |
| 2 | **Balance Casters** | **Pololu 1/2" Metal Ball Caster** (`#951`, `13.53 mm` tall) | $7.00 |
| 4 | **Wheel Traction O-Rings** | `Ø71 mm ID × 3.5 mm CS` rubber O-rings (2 per wheel) | $3.00 |
| 1 | **Cables, Straps & Filament** | Short USB-A→USB-C cable, 16/18/22 AWG wire, Dupont jumpers, zip ties, Velcro straps, ~236 g PETG/PLA | $16.00 |
| | **Add-On Subtotal** | | **~$77.00** |

### Fastener List
- **M4 × 10 mm** (×8): Left & Right JGY-370 motors into `01_Lower_Tub` bulkheads
- **M4 × 10–16 mm** (×2) + **M4 hex nuts** (×2): Left & Right wheel solid-hub captive-nut D-shaft lock bolts (`M4×10`, `M4×12`, `M4×14`, `M4×16`, or `M4×20` all fit!)
- **M3 × 40 mm** (×4): Corner top-down tie-down screws locking `03_Top_Cover` + `02_Electronics_Deck` + `01_Lower_Tub`
- **M3 × 10 mm** (×10): Electronics Deck mid/bulkhead mounts (4), L298N (4), Rear Battery Door (2)
- **M3 × 14 mm** (×4) + **M3 nuts** (×4): Top-rear horizontal 4010 Cooling Fan onto `03_Top_Cover` roof
- **M2.5 × 8 mm** (×8): Raspberry Pi 4 (4), RPLIDAR A1M8 (4)
- **M2 × 6 mm** (×4): Front & Rear Pololu 1/2" Casters (4)

---

## 5. Quick Assembly & Runbook

1. **Bench Pre-Check:** Verify **XY-3606** outputs a clean `5.0–5.2 V` on a multimeter BEFORE connecting the Raspberry Pi 4. Flash the FreeRTOS firmware from [`firmware/kerfus_motor_esp32/`](../firmware/kerfus_motor_esp32/) onto the ESP32 (`pio run -t upload`).
2. **Lower Tub (`01_Lower_Tub`):** Bolt on front/rear Pololu 1/2" casters, mount both JGY-370 motors (cans pointing rearward `-X`, shafts emerging through side portals), fit O-rings & `Ø77 mm` wheels (drop an **M4 hex nut** into the open-top V-pocket in the solid hub, start an **M4×10–16 mm** bolt loosely, slide onto the 8 mm D-shaft aligning the flat — Left `-Z`, Right `+Z` — and tighten straight onto the D-flat through the outer-rim tool access port!), and strap the 3S 18650 pack inside the central tunnel (XT60 facing rear `-X`).
3. **Electronics Deck (`02_Electronics_Deck`):** Bolt the deck down with 4× M3×10 screws first, then populate RPi 4, snap the **XY-3606** into its open-end cradle (with USB-A / 5V OUT facing `+X` toward the front wiring channel and optional zip-tie retention), mount L298N (remove ENA/ENB jumpers!), snap the **ESP32 DOIT DevKit V1** into its raised pin-safe cradle (plugging female Dupont jumpers onto its underneath pins through the twin deck slots), snap in the rotated WAGO buses & 10A fuse, wire per Section 2, and plug the USB cables (XY-3606 → RPi 4 USB-C, RPi 4 → ESP32 micro-USB).
4. **Top Cover & RPLIDAR (`03_Top_Cover` + `04_Rear_Battery_Door`):** Bolt the 4010 cooling fan flat underneath the rear roof grille (exhausting upward pulls cool intake air through the front louvers straight across the L298N heatsink, XY-3606, and RPi 4), connect fan leads to XY-3606 5V screw terminals, lower the low-profile lid, secure with 4× M3×40 corner screws, bolt the RPLIDAR A1M8 on top (feeding USB through the rear slot into RPi 4), plug in the battery XT60, and screw on the rear battery door.
5. **Boot & Run ROS 2:**
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/freecadprojects/kerfus/ros2_ws/install/setup.bash

   # Gazebo Simulation (uses Kerfus Micro v4 CAD automatically!)
   ros2 launch kerfus_nav sim.launch.py

   # Real Hardware Mode (on Raspberry Pi 4 with USB ESP32 + RPLIDAR)
   ros2 launch kerfus_nav hardware.launch.py serial_port:=/dev/kerfus_mcu lidar_port:=/dev/kerfus_lidar

   # Autonomous SLAM Mapping (real hardware)
   ros2 launch kerfus_nav mapping.launch.py use_sim:=false
   ```
