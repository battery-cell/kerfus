# Kerfus Mini v3 — Complete Prototype Design, Power, BOM & Assembly Guide

**Kerfus Mini v3** is a compact, 3D-printable, fully autonomous ROS 2 differential-drive prototype robot (`Ø250 mm × 486 mm` standing height, `~2.4 kg` assembled) engineered to faithfully represent the future full-size funded **Kerfus** delivery robot at **~1:2.1 scale** — using real off-the-shelf 12V battery & dual current-converter power electronics, zero-support modular printed tiers, and the exact same ROS 2 Nav2 + SLAM + Voice + ESP32 CYD HUD software stack.

---

## 1. Visual Overview

| Front 3/4 Standing View | Rear 3/4 (Service Doors & Power I/O) |
|---|---|
| ![Front 3/4 Isometric](renders/01_hero_front_iso.png) | ![Rear 3/4 Isometric](renders/02_rear_iso.png) |

| Side Profile (486 mm Standing) | Exploded Modular Assembly (8 Tiers) |
|---|---|
| ![Side Profile](renders/03_side_profile.png) | ![Exploded Modular View](renders/06_exploded_modular.png) |

| Lower Drive, 12V Battery & Current Converters Bay | Power Bay Rear View (WAGO Bus, Fuse, Bucks, RPi 4) |
|---|---|
| ![Electronics Bay Front Iso](renders/04_electronics_bay_top_iso.png) | ![Electronics Bay Rear Iso](renders/05_electronics_bay_rear_iso.png) |

---

## 2. Mechanical Summary & Scale-Up Path to Full-Size Kerfus

| Subsystem | **Kerfus Mini v3 (This Prototype)** | **Funded Full-Size Kerfus (Future Scale-Up)** |
|---|---|---|
| **Footprint & Height** | `Ø250 mm × 486 mm` (`H/D = 1.94`, fits 256×256 mm printer bed) | `Ø450–520 mm × 1100–1250 mm` (`H/D ≈ 2.2`) |
| **Structure** | 8 bolted modular PETG/PLA tiers (`~1.07 kg` filament, ~1 spool!) | Aluminum extrusion / sheet-metal chassis + thermoformed panels |
| **Delivery Trays** | 2 circular trays (`Ø250 mm`, `92–100 mm` clear height, `8 mm` anti-slide rims) | 3–4 trays (`Ø450 mm`, `170–200 mm` clear height) |
| **Drivetrain** | 2× 12V JGY-370 200 RPM worm-gear motors, `Ø96 mm` wheels, `178 mm` track (`3.62 km/h` max), 2× Pololu 3/4" steel ball casters | 2× 24V BLDC hub motors + dual ODrive/VESC + industrial swivel casters |
| **Battery** | Small **12V 3S 18650 Li-ion Pack** (`11.1V` nom / `12.6V` full, `3.0–3.5 Ah`, `33–39 Wh`, XT60 quick-swap; bay fits up to `136 × 78 × 44 mm`, incl. TalentCell 3000mAh or 3S 2200–3300mAh LiPo) | 24V `20–40 Ah` LiFePO4 pack with docking charge contacts |
| **Current Converters** | **Dual isolated buck architecture**:<br>1) **Pololu D36V50F5** (`5.5–50V → 5V 5.5A`) dedicated to RPi 4 + USB<br>2) **LM2596S** (`12V → 5.0V 3A`) dedicated to ESP32 CYD + 4010 Fan<br>3) **L298N** Dual H-Bridge (`12V` motor current stage) | **Exact same isolated dual-rail topology** (Pololu D36V50F5 literally transfers straight over to 24V!) + higher-amp BLDC drivers |
| **Compute & Navigation** | Raspberry Pi 4 Model B + RPLIDAR A1M8 (360° open waist, 94% clear FOV) + Raspberry Pi Pico motor MCU | Identical ROS 2 `kerfus_nav` + SLAM + Nav2 + Voice stack |
| **Interactive Face** | 2.8" ESP32-2432S028R (CYD) behind 15° tilted visor + camera pinhole | 7"–10" touchscreen running the same HUD protocol |

---

## 3. Electrical Architecture, Current Converters & Power Budget

### 3.1 Why Dual Isolated Current Converters?

A common failure mode on Raspberry Pi robots is powering the Pi, motors, display, and cooling fan from one cheap converter: motor/fan startup spikes drop the 5V rail below `4.65 V`, triggering RPi 4 under-voltage throttling or sudden reboots.

**Kerfus Mini v3 isolates power into 3 clean fused branches off a central WAGO 221-415 12V/GND distribution bus:**

1. **Branch A — Unregulated 12V Motor Drive (`L298N Dual H-Bridge`)**: Pulls motor current straight from the fused 12V bus so inductive spikes stay off the 5V rails.
2. **Branch B — Dedicated Compute Converter #1 (`Pololu D36V50F5`, `5V 5.5A` synchronous buck, ~90% efficient)**: Clean, rock-solid 5V power strictly for **Raspberry Pi 4 Model B**, which powers **RPLIDAR A1M8** and **Raspberry Pi Pico** via USB. Supports `5.5–50 V` input, so you can reuse this exact regulator in a future 24V/36V full-size Kerfus!
3. **Branch C — Dedicated Auxiliary Converter #2 (`LM2596S`, `12V → 5.00 V 3A` adjustable buck)**: Dedicated 5V rail for the **ESP32-2432S028R (CYD)** face screen (routed up the internal rear spine cable chase) and the **4010 Front Intake Cooling Fan** (plus optional USB webcam / LEDs).

### 3.2 Wiring Schematic

```mermaid
flowchart LR
    BAT["Small 12V Battery<br/>3S 18650 Pack (11.1-12.6V)<br/>3S 20A BMS + XT60"] -->|16 AWG Red +12V| FUSE["10A Mini ATO<br/>Blade Fuse"]
    FUSE -->|16 AWG| SW["KCD1-101 10A<br/>Main Rocker Switch"]
    SW -->|16 AWG| W12["WAGO 221-415<br/>+12V Bus (5-port)"]
    BAT -->|16 AWG Black GND| WGND["WAGO 221-415<br/>GND Bus (5-port)"]

    DC["DC 5.5x2.1mm<br/>Charge Jack<br/>(12.6V 3S Charger)"] -.->|Charge Input<br/>to BMS P+/P-| BAT

    W12 -->|22 AWG| VM["0.36in LED<br/>Voltmeter"]
    WGND -->|22 AWG| VM

    W12 -->|18 AWG| B1["Converter #1<br/>Pololu D36V50F5<br/>12V -> 5.0V 5.5A"]
    WGND -->|18 AWG| B1
    B1 -->|18 AWG 5V/GND<br/>USB-C Pigtail| RPI["Raspberry Pi 4<br/>Model B (ROS 2)"]

    W12 -->|20 AWG| B2["Converter #2<br/>LM2596S Buck<br/>Set to 5.00V (3A)"]
    WGND -->|20 AWG| B2
    B2 -->|22 AWG via Rear Spine| CYD["ESP32-2432S028R<br/>2.8in CYD Screen"]
    B2 -->|24 AWG| FAN["4010 5V Front<br/>Cooling Fan"]

    W12 -->|18 AWG| L298["L298N Dual<br/>H-Bridge Driver"]
    WGND -->|18 AWG| L298
    L298 -->|OUT1/OUT2 18 AWG| ML["Left JGY-370<br/>12V 200RPM Motor"]
    L298 -->|OUT3/OUT4 18 AWG| MR["Right JGY-370<br/>12V 200RPM Motor"]

    RPI <-->|USB /dev/ttyUSB0| LIDAR["RPLIDAR A1M8<br/>360° Scanner"]
    RPI <-->|USB /dev/ttyACM0| PICO["Raspberry Pi Pico<br/>Motor MCU"]
    PICO -->|GP2-GP7 + GND| L298
```

### 3.3 Power Budget & Runtime Estimate

| Load | Rail | Typical Current | Peak Current | Avg Power (W) |
|---|---|---:|---:|---:|
| Raspberry Pi 4 Model B (ROS 2 + Nav2 + SLAM) | 5V (Buck #1) | 1.60 A | 2.80 A | 8.0 W |
| RPLIDAR A1M8 (spinning + laser, via RPi USB) | 5V (Buck #1) | 0.45 A | 1.10 A | 2.25 W |
| Raspberry Pi Pico (via RPi USB) | 5V (Buck #1) | 0.08 A | 0.15 A | 0.40 W |
| *Buck #1 Subtotal (at ~90% eff. from 11.1V)* | *12V Bus* | *1.07 A* | *2.03 A* | *11.8 W* |
| ESP32-2432S028R CYD Display (Wi-Fi + Backlight) | 5V (Buck #2) | 0.25 A | 0.40 A | 1.25 W |
| 4010 5V Intake Cooling Fan | 5V (Buck #2) | 0.15 A | 0.20 A | 0.75 W |
| *Buck #2 Subtotal (at ~82% eff. from 11.1V)* | *12V Bus* | *0.22 A* | *0.33 A* | *2.4 W* |
| 2× JGY-370 12V 200RPM Motors (50% active cruise) | 12V Direct | 0.65 A | 3.60 A (stall) | 7.2 W |
| Mini LED Voltmeter + L298N quiescent | 12V Direct | 0.05 A | 0.08 A | 0.6 W |
| **TOTAL DRAW FROM 12V BATTERY** | **11.1V nom** | **~1.99 A** | **~6.04 A** | **~22.0 W** |

- **Main Fuse**: **10 A** Mini ATO Blade Fuse (comfortably handles 6 A peak motor stall while protecting 16–18 AWG wiring against dead shorts).
- **Estimated Runtime**:
  - `3S 18650 3500 mAh` (`38.8 Wh` usable ~34 Wh): **~1.5 hours** continuous autonomous patrol!
  - `TalentCell YB1203000-USB` (`33.3 Wh`): **~1.3 hours** (drop-in fit in the same `136 × 78 × 44 mm` battery bay!).
  - `3S 2200 mAh LiPo` (`24.4 Wh`): **~1.0 hour** (drop-in fit!).

### 3.4 Raspberry Pi Pico ↔ L298N Pinout (Matches `firmware/kerfus_motor_pico/config.py`)

| Function | Pico GPIO | Physical Pin | L298N Pin | Notes |
|---|---:|---:|---|---|
| Left Motor PWM | **GP2** | Pin 4 | `ENA` | **Remove ENA jumper cap** (20 kHz PWM) |
| Left Dir 1 | **GP3** | Pin 5 | `IN1` | Digital output |
| Left Dir 2 | **GP4** | Pin 6 | `IN2` | Digital output |
| Right Motor PWM | **GP5** | Pin 7 | `ENB` | **Remove ENB jumper cap** (20 kHz PWM) |
| Right Dir 1 | **GP6** | Pin 9 | `IN3` | Digital output |
| Right Dir 2 | **GP7** | Pin 10 | `IN4` | Digital output |
| Logic Common Ground | **GND** | Pin 3 or 8 | `GND` | **Required** shared reference with 12V GND |
| *(Optional)* Left Encoder A / B | **GP10 / GP11** | Pin 14 / 15 | Hall Ch A / B | Set `HAS_ENCODERS = True` in `config.py` |
| *(Optional)* Right Encoder A / B | **GP12 / GP13** | Pin 16 / 17 | Hall Ch A / B | Set `HAS_ENCODERS = True` in `config.py` |
| *(Optional)* Battery Sense | **GP26 (ADC0)** | Pin 31 | 47kΩ / 10kΩ divider | Set `ENABLE_VBAT_SENSE = True` in `config.py` |

> **Important**: Leave the **L298N onboard 5V regulator jumper ON** (so the L298N logic IC powers itself cleanly from 12V), and **DO NOT** connect the L298N `+5V` terminal to the Raspberry Pi Pico or Raspberry Pi 4! Only tie `GND` together.

---

## 4. Complete Bill of Materials (BOM)

### 4.1 Core Hardware Already Owned (Modeled from `Kerfus_corpus.FCStd`)

| Qty | Component | Spec / Notes | Est. New Cost |
|---:|---|---|---:|
| 1 | **Raspberry Pi 4 Model B** (4GB/8GB) | Main ROS 2 compute + 32GB microSD (Ubuntu 22.04 + ROS 2 Humble) | $55 |
| 1 | **RPLIDAR A1M8** (with USB UART adapter) | 360° 2D laser scanner (`/dev/ttyUSB0`, 115200 baud) | $99 |
| 2 | **12V JGY-370 Worm-Gear DC Motors** | 200 RPM, 8 mm D-shaft (`4× M4` mount) | $24 |
| 1 | **ESP32-2432S028R (2.8" CYD)** | Sunton Cheap Yellow Display (`86×50 mm`, `78×42 mm` M3 holes) | $12 |

### 4.2 Power, Converters, Battery, Drive & Mechanical Parts (New / Add-On BOM)

| Qty | Component | Exact Model / Spec (Matches CAD STEP) | Est. Cost |
|---:|---|---|---:|
| 1 | **Converter #1 — 5V 5.5A Buck** | **Pololu D36V50F5** (`5.5–50V → 5V 5.5A` sync buck, `25.4×25.4 mm`) | $15.00 |
| 1 | **Converter #2 — 5V 3A Aux Buck** | **LM2596S DC-DC Buck Module** (`43×21 mm`, adjust to `5.00 V`!) | $2.50 |
| 1 | **Dual H-Bridge Motor Driver** | **L298N Module** (`43×43 mm`, 2A/ch cont, 3A peak, screw terminals) | $3.50 |
| 1 | **Motor Controller MCU** | **Raspberry Pi Pico** (RP2040, USB `/dev/ttyACM0`) + 15 cm micro-USB data cable | $5.50 |
| 1 | **Small 12V Battery Pack** | **3× 18650 3500mAh Li-ion cells** + **3S 18650 Holder** + **3S 20A BMS** *(OR drop-in **TalentCell YB1203000-USB** 12V 3000mAh pack — no soldering!)* | $22.00 |
| 1 | **12.6V 3S Li-ion Charger** | 12.6V 1A–2A wall charger with `5.5×2.1 mm` barrel plug | $8.00 |
| 1 pr | **AMASS XT60 Connector Pair** | Male + Female quick battery disconnect (`16 AWG` silicone wire) | $2.00 |
| 2 | **WAGO 221-415 Lever Connectors** | 5-port tool-free distribution bus (1× `+12V`, 1× `GND`) | $2.50 |
| 1 | **Inline Mini Blade Fuse Holder + 10A Fuse** | Standard 10A mini ATO blade fuse + 16 AWG holder | $2.00 |
| 1 | **Main Power Rocker Switch** | **KCD1-101** 10A 2-pin/3-pin snap-in (`19×13 mm` cutout) | $1.50 |
| 1 | **Mini Digital LED Voltmeter** | **DSN-DVM-368** 0.36" 2-wire DC `4.5–30V` (`23×15 mm` cutout) | $2.00 |
| 1 | **Panel-Mount DC Charge Jack** | `5.5×2.1 mm` metal barrel jack (`Ø11.5 mm` panel thread) | $1.50 |
| 1 | **Front Intake Cooling Fan** | **4010 5V Axial Fan** (`40×40×10 mm`, `32×32 mm` mounting holes) | $3.50 |
| 2 | **Steel Ball Casters** | **Pololu 3/4" Metal Ball Caster** (`#955`, `20.95 mm` height) | $9.00 |
| 4 | **Drive Wheel Traction O-Rings** | `Ø90 mm ID × 3.5 mm CS` rubber O-rings (2 per wheel) *or print TPU tread* | $4.00 |
| 1 | **USB-C Power Pigtail (Bare Wire)** | 18 AWG USB-C male pigtail (Pololu D36V50F5 `VOUT/GND` → RPi 4 USB-C) | $2.50 |
| 2 | **Velcro Battery Straps** | `15 mm × 250 mm` hook-and-loop cinch straps | $2.00 |
| 1 | **Wire & Jumper Kit** | `16 AWG` & `18 AWG` silicone wire (red/black), `22 AWG` hookup wire, Female-Female Dupont jumpers (Pico → L298N) | $8.00 |
| 1 | **3D Printing Filament** | **1× 1 kg spool PETG or PLA+** (entire robot frame + wheels uses ~1.1 kg total; PETG recommended for electronics base/shroud thermal resilience) | $20.00 |
| | **Add-On Parts Subtotal** | *(if you already own RPi 4, RPLIDAR, motors & CYD)* | **~$117** |
| | **Full From-Scratch Robot Total** | *(every component purchased brand-new)* | **~$307** |

### 4.3 Fasteners & Hardware Kit

| Fastener | Qty | Where Used |
|---|---:|---|
| **M4 × 10 mm** socket cap screws | 8 | Left & Right JGY-370 motors into `01_Drive_Base` bulkheads (4 each) |
| **M4 × 12 mm** socket cap screws | 2 | `09_Wheel_96mm` D-shaft set screws (1 per wheel, tightening onto flat!) |
| **M4 × 16 mm** socket cap screws | 2 | Outer waist pillars (135°, 225°) bolting `04_Shelf1_Waist` down to `03_Lower_Shroud` |
| **M3 × 10 mm** socket cap screws | 26 | `02_Electronics_Deck` to Base (10), `03_Lower_Shroud` to Base (4), L298N (4), LM2596S (2), CYD display (4), Center waist pillar (2) |
| **M3 × 14 mm** socket cap screws | 16 | `05_Shelf2_Tower` to Shelf 1 (4), `06_Head_Crown` to Shelf 2 (4), `07_Base_Service_Door` (2), `08_Head_Back_Cover` (2), `4010 Fan` (4) |
| **M2.5 × 8 mm** screws + nuts | 12 | Raspberry Pi 4 (4), RPLIDAR A1M8 (4), Front & Rear Pololu 3/4" Casters (4) |
| **M2 × 6 mm** screws | 7 | Pololu D36V50F5 Buck (3), Raspberry Pi Pico R3 (4) |

*(All printed blind holes are sized for direct self-tapping with M2/M2.5/M3/M4 machine screws in PETG/PLA, or can be drilled out for brass heat-set inserts if desired.)*

---

## 5. 3D Printing Guide (`printable_stls/`)

All 9 STL files in [`printable_stls/`](../printable_stls/) are **already pre-oriented flat on `Z = 0`** for direct slicing on any standard `256 × 256 mm` printer (Bambu Lab A1/P1S/X1C, Prusa Core One, Creality K1C).

**Recommended Slicer Settings**: `0.20 mm` layer height, **3 wall perimeters**, **20% gyroid infill**, PETG (preferred for base/shroud near motors/regulators) or PLA+.

| STL File | Qty | Dimensions (X × Y × Z mm) | Est. Filament | Supports Needed? |
|---|---:|---|---:|---|
| `01_Drive_Base.stl` | 1 | `250.0 × 225.5 × 54.0` | ~115 g | **None** |
| `02_Electronics_Deck.stl` | 1 | `239.0 × 213.2 × 12.5` | ~62 g | **None** |
| `03_Lower_Shroud_PrintUpsideDown.stl` | 1 | `250.0 × 250.0 × 100.0` | ~170 g | **None** (printed deck-down!) |
| `04_Shelf1_Waist_PrintUpsideDown.stl` | 1 | `250.0 × 250.0 × 80.0` | ~139 g | **None** (printed shelf-down!) |
| `05_Shelf2_Tower_PrintUpsideDown.stl` | 1 | `250.0 × 250.0 × 114.0` | ~198 g | **None** (printed shelf-down!) |
| `06_Head_Crown.stl` | 1 | `237.8 × 250.0 × 181.0` | ~368 g | Minimal tree support inside rear hatch & crown ceiling only |
| `07_Base_Service_Door.stl` | 1 | `16.5 × 116.0 × 78.7` | ~8 g | **None** |
| `08_Head_Back_Cover.stl` | 1 | `15.5 × 112.0 × 58.7` | ~8 g | **None** |
| `09_Wheel_96mm_Print_x2.stl` | **2** | `96.0 × 96.0 × 20.0` | ~42 g ea | **None** (printed flat!) |
| **TOTAL** | **10 prints** | | **~1.15 kg** | |

---

## 6. Step-by-Step Assembly & First-Boot Runbook

### Phase A — Pre-Assembly Bench Check (CRITICAL!)
1. **Adjust Converter #2 (`LM2596S`) BEFORE wiring any electronics**:
   - Connect your 12V battery/bench supply to `LM2596S IN+ / IN-`.
   - Measure `OUT+ / OUT-` with a multimeter and turn the brass multi-turn potentiometer counter-clockwise until it reads **`5.00 V ± 0.05 V`**. Put a drop of hot glue/nail polish on the trim screw so vibration never shifts it!
2. **Verify Converter #1 (`Pololu D36V50F5`)**: Confirm steady **`5.00 V`** output on `VOUT / GND` (fixed factory-regulated 5V 5.5A).
3. **Flash the Raspberry Pi Pico**: Follow [`firmware/kerfus_motor_pico/README.md`](../firmware/kerfus_motor_pico/README.md) to flash MicroPython and copy `config.py`, `motor_core.py`, and `main.py` onto the Pico. Confirm the onboard LED blinks slowly (1 Hz idle).

### Phase B — Mechanical & Power Assembly
1. **Drive Base (`01_Drive_Base`)**:
   - Bolt the front & rear **Pololu 3/4" Metal Ball Casters** onto the flat underside (`Z = 0`, `X = ±96 mm`) with 4× M2.5 screws.
   - Bolt Left & Right **JGY-370 Worm-Gear Motors** into the vertical bulkheads using 8× M4×10 screws (motor cans pointing backward `-X`, resting in their rear cradles).
   - Stretch two traction O-rings onto each **Ø96 mm Wheel** (`09_Wheel_96mm_Print_x2`), slide onto the 8 mm D-shafts (left D-flat faces down `-Z`, right D-flat faces up `+Z`), and lock with M4×12 set screws directly onto the shaft flats.
   - Thread two Velcro straps through the base floor slots, drop in the **12V 3S Battery Pack** (XT60 lead pointing rearward `-X`), and cinch snugly.
2. **Electronics & Current-Converter Deck (`02_Electronics_Deck`)**:
   - Mount all boards onto their dedicated standoffs **while the deck is still on your workbench** (super comfortable!):
     - **Raspberry Pi 4** (4× M2.5, microSD facing rear `-X`, USB-A facing front `+X`)
     - **Pololu D36V50F5** (3× M2, right next to RPi 4 USB-C power)
     - **LM2596S** (2× M3, adjacent to D36V50F5)
     - **L298N Motor Driver** (4× M3, heatsink facing front `+X`, **remove ENA & ENB jumper caps!**)
     - **Raspberry Pi Pico** (4× M2, micro-USB facing center toward RPi 4)
   - Snap the two **WAGO 221-415** lever blocks (`+12V` and `GND`) and **10A Fuse Holder** into their printed cradles at the rear.
   - Wire all deck connections per Section 3.2 & 3.4 (tie Pico `GND` to L298N `GND` & WAGO `GND`, connect Pico `GP2–GP7` → L298N `ENA/IN1/IN2/ENB/IN3/IN4`, connect RPi 4 USB-A ↔ Pico micro-USB).
   - Route the motor leads up through the left/right deck slots into L298N `OUT1–OUT4`, lower `02_Electronics_Deck` onto `01_Drive_Base`, and secure with 10× M3×10 screws.
3. **Lower Shroud, Cooling Fan & Rear Power I/O (`03_Lower_Shroud`)**:
   - Bolt the **4010 5V Cooling Fan** inside the front nose behind the louvered grille (arrow blowing **INWARD** across the L298N heatsink & RPi 4!) with 4× M3×14 screws.
   - Snap the **KCD1-101 Rocker Switch** (left rear, 148°), tighten the **DC Charge Jack** nut (left rear, 134°), and snap in the **0.36" Mini LED Voltmeter** (right rear, 212°).
   - Connect switch/fuse/voltmeter/fan wires to the WAGO buses & LM2596S 5V output, drop `03_Lower_Shroud` over the base alignment lip, and secure from underneath with 4× M3×10 screws.
   - Bolt **RPLIDAR A1M8** onto the top deck with 4× M2.5 screws and feed its USB cable through the rear slot straight into a RPi 4 USB-A port.
4. **Upper Modular Tower (`04_Shelf1_Waist` → `05_Shelf2_Tower` → `06_Head_Crown`)**:
   - Feed a 2-conductor `22 AWG` 5V power pair (from `LM2596S` 5V output) up through the rear spine cable chase at 180°.
   - Bolt `04_Shelf1_Waist` to `03_Lower_Shroud` from underneath (2× M4×16 on outer pillars + 2× M3×10 flanking the rear cable chase).
   - Bolt `05_Shelf2_Tower` onto Shelf 1 (4× M3×14 from beneath Shelf 1), then bolt `06_Head_Crown` onto Shelf 2 (4× M3×14 from beneath Shelf 2).
   - Through the rear head opening, mount the **ESP32-2432S028R (CYD)** screen onto its 4× M3 internal bosses (`78×42 mm` pitch), plug in the 5V power wire from the spine chase, and attach `08_Head_Back_Cover` (2× M3×14).
   - Plug the battery **XT60** together through the lower rear service opening and attach `07_Base_Service_Door` (2× M3×14).

### Phase C — First Power-On & Running ROS 2

1. **Elevate wheels off the table** on a small box/book.
2. Flip the rear red **KCD1-101 Rocker Switch** ON:
   - Rear voltmeter lights up (`~11.1–12.6 V`).
   - Front 4010 fan spins quietly.
   - CYD face display boots and joins Wi-Fi.
   - RPi 4 boots Ubuntu/ROS 2, Pico LED blinks 1 Hz (idle/safe).
3. **Run Motor Bench Test** (via SSH into RPi 4):
   - Follow [`firmware/kerfus_motor_pico/README.md`](../firmware/kerfus_motor_pico/README.md#bench-testing) to spin both wheels forward and verify direction (flip `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT` in `config.py` if needed).
4. **Launch Kerfus ROS 2 Stack**:
   ```bash
   source /opt/ros/humble/setup.bash
   source ~/freecadprojects/kerfus/ros2_ws/install/setup.bash

   # 1) Simulation in Gazebo (uses the newly imported Kerfus Mini v3 CAD automatically!)
   ros2 launch kerfus_nav sim.launch.py

   # 2) Real Hardware Mode (on Raspberry Pi 4)
   ros2 launch kerfus_nav hardware.launch.py serial_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0

   # 3) Autonomous SLAM Mapping (real hardware)
   ros2 launch kerfus_nav mapping.launch.py use_sim:=false

   # 4) Quick Start Wizard (map selection, semantic zones, patrol, voice & CYD HUD)
   cd ~/freecadprojects/kerfus && ./quick_start.py
   ```
