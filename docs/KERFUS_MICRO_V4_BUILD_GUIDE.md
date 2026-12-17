# Kerfus Micro v4 — Bare-Essentials Compact Rover Build Guide (ESP32 FreeRTOS Edition)

**Kerfus Micro v4** strips out the shelves, tall body tower, and head screen to give you an **ultra-compact, bare-essentials autonomous ROS 2 rover** strictly built for **moving and seeing**:
- **Compact Envelope (`350 × 350 × 600 mm` Verified):**
  - Body: **`218 × 144 × 92 mm`** (`218 × 182 mm` over wheels)
  - Total Standing Height (floor to top of RPLIDAR A1M8): **`160.1 mm`**
  - Margin inside `350 × 350 × 600 mm`: **`132 mm` (X), `168 mm` (Y), `440 mm` (Z)** — every printable part fits flat on any `220 × 220 mm` or `350 × 350 mm` build plate with **ZERO supports** (`~255 g` total filament!).
- **Moving (USB FreeRTOS ESP32 Motor Control):**
  - **ESP32 DOIT DevKit V1** connected via USB to the Raspberry Pi 4 running real multi-core **FreeRTOS** motor control (`firmware/kerfus_motor_esp32/` — 50 Hz `vTaskDelayUntil` control task on Core 1, serial parser & LED/VBAT telemetry on Core 0, 20 kHz LEDC hardware PWM, 500 ms safety watchdog, slew-rate limiter).
  - **L298N Dual H-Bridge**, 2× **12V JGY-370** 200 RPM worm-gear motors, `Ø77 mm` spoked wheels (`2.90 km/h` max, `164 mm` track), and 2× **Pololu 1/2" metal ball casters** (`13.5 mm` ground clearance).
- **Seeing:**
  - **100% unobstructed 360° RPLIDAR A1M8** mounted directly on top (`Z = 133 mm` scan plane).
  - Optional front **Raspberry Pi Camera v2/v3 pinhole mount** (`Ø8 mm` lens + `21 × 12.5 mm` M2 pattern) on the front nose.
- **Small 12V Battery & Dual Isolated Current Converters:**
  - Small **12V 3S 18650 battery pack** (rear slide-out door + **AMASS XT60** quick disconnect)
  - **Converter #1 — Pololu D36V50F5** (`5.5–50 V → 5 V 5.5 A` synchronous buck) dedicated to **Raspberry Pi 4 + RPLIDAR A1M8 + ESP32** (zero brownouts, and transfers straight to a funded 24V full-size Kerfus!).
  - **Converter #2 — LM2596S** (`12 V → 5.00 V 3 A` adjustable buck) dedicated to the **4010 front cooling fan** + optional aux camera/sensors.
  - **2× WAGO 221-415** 5-port lever buses, **10 A mini blade fuse**, **KCD1-101 10 A rocker switch**, **0.36" LED voltmeter**, and **DC 5.5×2.1 mm charge jack**.

---

## 1. Visual Overview

| Front 3/4 Standing View (`218 × 182 × 160 mm`) | Rear 3/4 (Slide-Out Battery Door & Power I/O) |
|---|---|
| ![Front 3/4 Isometric](renders_micro/01_micro_front_iso.png) | ![Rear 3/4 Isometric](renders_micro/02_micro_rear_iso.png) |

| Side Profile (`160 mm` Standing, 100% Open 360° LiDAR) | Exploded 4-Part Assembly (`~208 g` Frame!) |
|---|---|
| ![Side Profile](renders_micro/03_micro_side_profile.png) | ![Exploded Assembly](renders_micro/06_micro_exploded.png) |

| Compact Internals (12V 3S Pack, Dual Bucks, L298N, RPi 4, ESP32) | Rear Power Distribution (WAGO, 10A Fuse, Switch, Voltmeter) |
|---|---|
| ![Internals Front Iso](renders_micro/04_micro_internals_iso.png) | ![Internals Rear Iso](renders_micro/05_micro_internals_rear.png) |

---

## 2. Power Architecture, Current Converters & Wiring

```mermaid
flowchart LR
    BAT["Small 12V Battery<br/>3S 18650 Pack (11.1-12.6V)<br/>3S 20A BMS + XT60"] -->|16 AWG +12V| FUSE["10A Mini ATO<br/>Blade Fuse"]
    FUSE -->|16 AWG| SW["KCD1-101 10A<br/>Rear Rocker Switch"]
    SW -->|16 AWG| W12["WAGO 221-415<br/>+12V Bus"]
    BAT -->|16 AWG GND| WGND["WAGO 221-415<br/>GND Bus"]

    DC["DC 5.5x2.1mm<br/>Rear Charge Jack"] -.->|12.6V Charger<br/>to BMS P+/P-| BAT

    W12 -->|22 AWG| VM["0.36in LED<br/>Voltmeter"]
    WGND -->|22 AWG| VM

    W12 -->|18 AWG| B1["Converter #1<br/>Pololu D36V50F5<br/>12V -> 5.0V 5.5A"]
    WGND -->|18 AWG| B1
    B1 -->|18 AWG USB-C| RPI["Raspberry Pi 4<br/>Model B (ROS 2)"]

    W12 -->|20 AWG| B2["Converter #2<br/>LM2596S Buck<br/>Set to 5.00V (3A)"]
    WGND -->|20 AWG| B2
    B2 -->|24 AWG| FAN["4010 5V Front<br/>Cooling Fan"]
    B2 -.->|Optional 5V| AUX["Optional USB Cam<br/>or Aux Sensor"]

    W12 -->|18 AWG| L298["L298N Dual<br/>H-Bridge Driver"]
    WGND -->|18 AWG| L298
    L298 -->|OUT1/OUT2| ML["Left JGY-370<br/>12V 200RPM Motor"]
    L298 -->|OUT3/OUT4| MR["Right JGY-370<br/>12V 200RPM Motor"]

    RPI <-->|USB /dev/kerfus_lidar| LIDAR["RPLIDAR A1M8<br/>Top 360° Scanner"]
    RPI <-->|USB /dev/kerfus_mcu| ESP["ESP32 DOIT DevKit V1<br/>FreeRTOS Motor MCU"]
    ESP -->|GPIO 25-27, 32, 33, 14 + GND| L298
```

### Power Budget & Runtime
- **Compute Rail (Converter #1 — Pololu D36V50F5 `5V 5.5A`):** RPi 4 (`~8 W`) + RPLIDAR A1M8 (`~2.3 W`) + ESP32 via USB (`~0.6 W`) → `~12.1 W` from 12V bus (`~1.09 A` avg, `~2.1 A` peak).
- **Aux Rail (Converter #2 — LM2596S `5.00V 3A`):** 4010 5V Cooling Fan (`~0.75 W`) + spare headroom for front camera/sensors → `~1.0 W` from 12V bus.
- **12V Motor Drive (`L298N`):** 2× JGY-370 cruising (`~7.2 W` avg, `~3.6 A` stall peak) + voltmeter (`~0.5 W`).
- **Total Average Draw:** **`~20.8 W` (`~1.87 A` @ 11.1 V)** → **~1.5–1.7 hours** continuous runtime on 3× 3500 mAh 18650 cells (~34 Wh usable), protected by a **10 A** mini blade fuse.

### ESP32 DOIT DevKit V1 ↔ L298N Pinout (`firmware/kerfus_motor_esp32/include/config.h`)
| Function | ESP32 GPIO | L298N Pin | Notes |
|---|---:|---|---|
| Left PWM | **GPIO 25** | `ENA` | **Remove ENA jumper cap** (20 kHz LEDC PWM) |
| Left Dir 1 / 2 | **GPIO 26 / 27** | `IN1 / IN2` | Boot-safe digital outputs |
| Right PWM | **GPIO 32** | `ENB` | **Remove ENB jumper cap** (20 kHz LEDC PWM) |
| Right Dir 1 / 2 | **GPIO 33 / 14** | `IN3 / IN4` | Boot-safe digital outputs |
| Common Ground | **GND** | `GND` | Tie to L298N GND & WAGO GND; do **NOT** tie L298N `+5V` to ESP32 `3V3`/`VIN` |
| *(Optional)* Left Encoder A / B | **GPIO 16 / 17** | Hall Ch A / B | Set `HAS_ENCODERS 1` in `config.h` |
| *(Optional)* Right Encoder A / B | **GPIO 18 / 19** | Hall Ch A / B | Set `HAS_ENCODERS 1` in `config.h` |
| *(Optional)* Battery Sense | **GPIO 34** (ADC1) | 47kΩ / 10kΩ divider | Set `ENABLE_VBAT_SENSE 1` in `config.h` |
| Onboard Status LED | **GPIO 2** | Onboard Blue LED | 1 Hz = idle, Solid = driving, 5 Hz = watchdog/low-bat |

> **USB Port Tip (`udev`):** Both RPLIDAR A1M8 and ESP32 DevKit commonly enumerate as `/dev/ttyUSB0` & `/dev/ttyUSB1`. Install [`firmware/kerfus_motor_esp32/99-kerfus-usb.rules`](../firmware/kerfus_motor_esp32/99-kerfus-usb.rules) on the Raspberry Pi 4 so they always bind to `/dev/kerfus_lidar` and `/dev/kerfus_mcu`.

---

## 3. 3D Printing Guide (`printable_stls_micro/`)

Every part fits comfortably inside **`350 × 350 × 600 mm`** (and even on a **`220 × 220 mm`** Ender-3!) with **ZERO support material**.
**Settings:** `0.20 mm` layer height, 3 walls, 20% gyroid infill, PETG (recommended) or PLA+.

| STL File | Qty | Dimensions (X × Y × Z mm) | Est. Filament | Supports? |
|---|---:|---|---:|---|
| `01_Lower_Tub.stl` | 1 | `218.0 × 144.0 × 48.0` | ~95 g | **None** |
| `02_Electronics_Deck.stl` | 1 | `210.4 × 136.4 × 16.2` | ~39 g | **None** |
| `03_Top_Cover_PrintUpsideDown.stl` | 1 | `218.0 × 144.0 × 44.0` | ~71 g | **None** (prints flat roof-down!) |
| `04_Rear_Battery_Door.stl` | 1 | `35.7 × 84.2 × 3.4` | ~2 g | **None** |
| `05_Wheel_77mm_Print_x2.stl` | **2** | `77.0 × 77.0 × 18.0` | ~24 g ea | **None** |
| **TOTAL** | **6 prints** | **Max 218 × 144 × 48 mm** | **~256 g** *(¼ spool!)* | **ZERO!** |

---

## 4. Bill of Materials (BOM)

### Core Parts Already Owned (`Kerfus_corpus.FCStd`)
- 1× **Raspberry Pi 4 Model B** + 32 GB microSD (Ubuntu 22.04 + ROS 2 Humble)
- 1× **RPLIDAR A1M8** (with USB UART board)
- 2× **12V JGY-370 Worm-Gear DC Motors** (200 RPM, 8 mm D-shaft)

### Add-On Parts Needed (~$96 total)
| Qty | Part | Exact Model / Spec | Est. Cost |
|---:|---|---|---:|
| 1 | **Converter #1 (5V 5.5A Buck)** | **Pololu D36V50F5** (`5.5–50 V → 5 V 5.5 A`) | $15.00 |
| 1 | **Converter #2 (5V 3A Aux Buck)** | **LM2596S** (`43 × 21 mm`, set pot to `5.00 V`!) | $2.50 |
| 1 | **Dual H-Bridge Motor Driver** | **L298N Module** (`43 × 43 mm`) | $3.50 |
| 1 | **FreeRTOS Motor MCU** | **ESP32 DOIT DevKit V1** (30-pin) + 15 cm micro-USB data cable | $6.00 |
| 1 | **Small 12V Battery** | **3× 18650 3500 mAh cells + 3S holder + 3S 20A BMS** + 12.6V charger | $28.00 |
| 1 pr | **Battery Disconnect** | **AMASS XT60-M / XT60-F** pair | $2.00 |
| 2 | **Power Distribution Buses** | **WAGO 221-415** (5-port lever nuts) | $2.50 |
| 1 | **Main Fuse** | Inline mini ATO blade fuse holder + **10 A fuse** | $2.00 |
| 1 | **Power Switch, Voltmeter, Charge Jack** | **KCD1-101** 10A switch, **DSN-DVM-368** 0.36" LED voltmeter, `5.5×2.1 mm` panel barrel jack | $5.00 |
| 1 | **Cooling Fan** | **4010 5V** axial fan (`40 × 40 × 10 mm`) | $3.50 |
| 2 | **Balance Casters** | **Pololu 1/2" Metal Ball Caster** (`#951`, `13.53 mm` tall) | $7.00 |
| 4 | **Wheel Traction O-Rings** | `Ø71 mm ID × 3.5 mm CS` rubber O-rings (2 per wheel) | $3.00 |
| 1 | **Cables, Straps & Filament** | USB-C bare-wire pigtail, 16/18/22 AWG wire, Dupont jumpers, 2× Velcro straps, ~256 g PETG/PLA | $16.00 |
| | **Add-On Subtotal** | | **~$96.00** |

### Fastener List
- **M4 × 10 mm** (×8): Left & Right JGY-370 motors into `01_Lower_Tub` bulkheads
- **M4 × 12 mm** (×2): Wheel D-shaft set screws (tightening onto flat!)
- **M3 × 45 mm** (×4): Corner top-down tie-down screws locking `03_Top_Cover` + `02_Electronics_Deck` + `01_Lower_Tub`
- **M3 × 10 mm** (×16): Electronics Deck mid/bulkhead mounts (4), L298N (4), LM2596S (2), Rear Battery Door (2), 4010 Fan (4× M3×14)
- **M2.5 × 8 mm** (×8): Raspberry Pi 4 (4), RPLIDAR A1M8 (4)
- **M2 × 6 mm** (×7): Pololu D36V50F5 (3), Front & Rear Pololu 1/2" Casters (4)

---

## 5. Quick Assembly & Runbook

1. **Bench Pre-Check:** Adjust the **LM2596S** trim pot to **`5.00 V`** using a multimeter BEFORE wiring the fan/camera. Flash the FreeRTOS firmware from [`firmware/kerfus_motor_esp32/`](../firmware/kerfus_motor_esp32/) onto the ESP32 (`pio run -t upload`).
2. **Lower Tub (`01_Lower_Tub`):** Bolt on front/rear Pololu 1/2" casters, mount both JGY-370 motors (cans pointing rearward `-X`, shafts emerging through side portals), fit O-rings & `Ø77 mm` wheels (Left flat `-Z`, Right flat `+Z`), and strap the 3S 18650 pack inside the central tunnel (XT60 facing rear `-X`).
3. **Electronics Deck (`02_Electronics_Deck`):** Populate RPi 4, Pololu D36V50F5, LM2596S, L298N (remove ENA/ENB jumpers!), snap the **ESP32 DOIT DevKit V1** into its raised pin-safe cradle (plugging female Dupont jumpers onto its underneath pins through the twin deck slots), snap in the WAGO buses & 10A fuse, wire per Section 2, plug the short micro-USB cable between ESP32 and RPi 4, and bolt the deck down with 4× M3×10 screws.
4. **Top Cover & RPLIDAR (`03_Top_Cover` + `04_Rear_Battery_Door`):** Mount the 4010 fan (blowing inward behind the front louvers), snap in the KCD1 switch, voltmeter & DC charge jack on the flat rear wall, connect them to the WAGO/LM2596S, lower the lid, secure with 4× M3×45 corner screws, bolt the RPLIDAR A1M8 on top (feeding USB through the rear slot into RPi 4), plug in the battery XT60, and screw on the rear battery door.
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
