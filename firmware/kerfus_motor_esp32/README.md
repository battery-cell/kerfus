# Kerfus Motor Controller Firmware — ESP32 DOIT DevKit V1 (FreeRTOS C++17)

Production dual-core **FreeRTOS C++17** motor controller firmware for the **DOIT ESP32 DevKit V1 (30-pin, ESP-WROOM-32)** connected over USB UART0 to the Raspberry Pi 4 running ROS 2 (`kerfus_nav/serial_diff_drive.py`).

Drives **2× 12V JGY-370 200 RPM worm-gear DC motors** (`MAX_WHEEL_RAD_S = 20.943951 rad/s`) on **Ø77 mm wheels** (`r = 0.0385 m`) through an **L298N Dual H-Bridge** (default) or a dual-PWM H-bridge (`DRIVER_MODE_DUAL_PWM`: Cytron MDD3A, XY-160D, DRV8871).

---

## USB Serial Protocol (115200 baud, ASCII)

Matches `ros2_ws/src/kerfus_nav/kerfus_nav/serial_diff_drive.py` verbatim:

| Direction | Frame | Meaning |
|---|---|---|
| Pi → ESP32 | `V <left_rad_s> <right_rad_s>\n` | Set target wheel angular speeds (`rad/s`), clamped to `±20.944 rad/s`, resets 500 ms watchdog |
| Pi → ESP32 | `STOP\n` | Immediate hard stop (bypasses slew ramp, `< 1 ms` latency) |
| Pi → ESP32 | `PING\n` | Connectivity check → replies `PONG\n` |
| Pi → ESP32 | `S\n` | Diagnostic query → replies `# VBAT <volts\|NA> drv=<L298N\|DUAL_PWM> enc=<0\|1> wd=<0\|1> lb=<0\|1>\n` |
| ESP32 → Pi | `E <left_rad> <right_rad>\n` | Deterministic **50 Hz** cumulative wheel angle telemetry (`rad`) |

> **Protocol hygiene:** No unsolicited startup banner or debug logs are emitted on UART0 (`-DCORE_DEBUG_LEVEL=0`), and a dedicated FreeRTOS TX mutex prevents Core 0 replies from ever interleaving with Core 1's 50 Hz `E` stream.

---

## ESP32 DOIT DevKit V1 (30-Pin) Easy-Wire Pinout

The 6 L298N motor pins map **1-to-1 straight across pins 6–11 of the ESP32 left header** (`D32..D14` → `ENA..ENB`) with **zero crossed wires** — just peel off one 6-wire female-to-female Dupont ribbon strip plus one `GND` wire on the same side. All GPIOs below are **boot-strap-safe** — avoiding UART0 (`GPIO 1, 3`), boot straps (`GPIO 0, 2, 5, 12, 15`), internal SPI flash (`GPIO 6–11`), and input-only pins (`GPIO 34–39`) for outputs.

```text
ESP32 Left Header (antenna UP, USB DOWN)       L298N 6-Pin Logic Header
────────────────────────────────────────       ────────────────────────
Pin  6: D32 (GPIO 32)  ─────────────────────►  ENA  (Left PWM)
Pin  7: D33 (GPIO 33)  ─────────────────────►  IN1  (Left Dir 1)
Pin  8: D25 (GPIO 25)  ─────────────────────►  IN2  (Left Dir 2)
Pin  9: D26 (GPIO 26)  ─────────────────────►  IN3  (Right Dir 1)
Pin 10: D27 (GPIO 27)  ─────────────────────►  IN4  (Right Dir 2)
Pin 11: D14 (GPIO 14)  ─────────────────────►  ENB  (Right PWM)
Pin 14: GND            ─────────────────────►  GND  (L298N GND terminal)
```

> **4-wire shortcut (no jumper removal):** Set `#define DRIVER_MODE DRIVER_MODE_DUAL_PWM` in `include/config.h`, leave the L298N `ENA`/`ENB` jumpers **ON**, and plug a 4-wire ribbon straight across the middle 4 pins (`D33..D27` → `IN1..IN4`) plus `GND`.

| Function | ESP32 Silkscreen / GPIO | Direction / Peripheral | L298N / Hardware Connection | Notes |
|---|---|---|---|---|
| **Left Motor Enable** | `D32` (`GPIO 32`) | Out / LEDC 20 kHz (10-bit) | L298N `ENA` | Remove L298N `ENA` jumper; driven LOW first at boot |
| **Left Motor IN1** | `D33` (`GPIO 33`) | Out (or LEDC in `DUAL_PWM`) | L298N `IN1` | Forward direction / FWD PWM |
| **Left Motor IN2** | `D25` (`GPIO 25`) | Out (or LEDC in `DUAL_PWM`) | L298N `IN2` | Reverse direction / REV PWM |
| **Right Motor IN1** | `D26` (`GPIO 26`) | Out (or LEDC in `DUAL_PWM`) | L298N `IN3` | Forward direction / FWD PWM |
| **Right Motor IN2** | `D27` (`GPIO 27`) | Out (or LEDC in `DUAL_PWM`) | L298N `IN4` | Reverse direction / REV PWM |
| **Right Motor Enable** | `D14` (`GPIO 14`) | Out / LEDC 20 kHz (10-bit) | L298N `ENB` | Remove L298N `ENB` jumper; driven LOW first at boot |
| **Common Ground** | `GND` (Left Pin 14) | Ground | L298N `GND` & 12V Battery `-` | **Required** shared logic reference (same side as motor pins) |
| **Left Encoder A / B** *(opt.)* | `RX2` / `TX2` (`GPIO 16` / `17`) | In (`INPUT_PULLUP`, ISR) | Left Hall Ch A / B | Enable `HAS_ENCODERS 1` in `include/config.h` |
| **Right Encoder A / B** *(opt.)* | `D18` / `D19` (`GPIO 18` / `19`) | In (`INPUT_PULLUP`, ISR) | Right Hall Ch A / B | Enable `HAS_ENCODERS 1` in `include/config.h` |
| **12V Battery Sense** *(opt.)* | `D34` (`GPIO 34`) | In (`ADC1_CH6`) | 47 kΩ (+12V) / 10 kΩ (GND) | ~2.11 V @ 12.0 V, ~2.21 V @ 12.6 V; Wi-Fi safe (ADC1) |
| **Status LED** | `D2` (`GPIO 2`) | Out (onboard blue LED) | Built-in LED (active HIGH) | 1 Hz = idle, solid = driving, 5 Hz = watchdog/low-bat |

> **Powering the L298N:** Keep the L298N 12V input connected to the 12V battery and share `GND` with the ESP32. Do **not** connect L298N `+5V` to ESP32 `3V3` or `VIN` when the ESP32 is powered via USB from the Raspberry Pi 4.

---

## Dual-Core FreeRTOS Architecture

Arduino's default `loopTask` deletes itself (`vTaskDelete(nullptr)`) on startup so the deterministic motor loop owns **Core 1** without contention.

| Task / ISR | Core | Priority | Rate / Trigger | Stack | Responsibility |
|---|---|---|---|---|---|
| `MotorControlTask` | **Core 1** | **3** (highest) | Exact **50 Hz** (`vTaskDelayUntil`, 20 ms) | 4096 B | Snapshots encoder ticks, runs `MotorCore::step()` (watchdog, slew limiter, PI or open-loop), updates 20 kHz LEDC PWM, emits `E <l> <r>\n` |
| `SerialRxTask` | **Core 0** | **2** | Event / 1 ms poll | 4096 B | Non-blocking UART0 line assembly (`LineAssembler`), parses `V`/`STOP`/`PING`/`S`, applies hard stops in `< 1 ms`, sends replies atomically |
| `TelemetryLedTask` | **Core 0** | **1** | **20 Hz** (`vTaskDelayUntil`, 50 ms) | 3072 B | Averages 4 calibrated `ADC1` battery samples at 10 Hz (if enabled) and updates GPIO 2 status LED |
| `isr_left_encoder` / `isr_right_encoder` | HW ISR | Interrupt | `CHANGE` on GPIO 16–19 | IRAM | Register-only `IRAM_ATTR` 4× quadrature decoder (when `HAS_ENCODERS == 1`), SMP-protected by `portMUX_TYPE` |

Shared state is synchronized via `g_state_mtx`, and UART0 output lines are serialized via `g_serial_tx_mtx`. Zero heap allocations occur after `setup()`.

---

## Building & Flashing

### Option 1: PlatformIO (Recommended)

```bash
cd /home/lemon/freecadprojects/kerfus/firmware/kerfus_motor_esp32

# Compile firmware
pio run

# Flash to ESP32 DOIT DevKit V1 over USB
pio run -t upload

# Optional: open 115200 baud serial monitor
pio device monitor
```

> If your DOIT DevKit V1 does not auto-enter bootloader mode, hold the onboard **BOOT** button while `Connecting.....` appears, then release once upload starts.

### Option 2: Arduino IDE 2.x (ESP32 Core v2.x & v3.x Supported)

`src/main.cpp` automatically adapts to both **Arduino-ESP32 v2.x** (`ledcSetup`/`ledcAttachPin`) and **v3.x** (`ledcAttach`).

1. Install the **esp32** board package by Espressif Systems via *Boards Manager*.
2. Select **Board → DOIT ESP32 DEVKIT V1**, Upload Speed **460800**.
3. Create a sketch folder `kerfus_motor_esp32` containing `include/config.h`, `include/motor_core.h`, and `src/main.cpp` renamed to `kerfus_motor_esp32.ino` (all in the same folder).
4. Click **Upload**.

---

## Persistent USB Symlinks on Raspberry Pi 4 (`99-kerfus-usb.rules`)

Because both the **RPLIDAR A1M8** and the **ESP32 DevKit** appear as `/dev/ttyUSB*`, Linux can swap `ttyUSB0` and `ttyUSB1` between reboots. Install the provided udev rules to lock them to `/dev/kerfus_lidar` and `/dev/kerfus_mcu`:

```bash
# 1. Inspect both plugged-in USB devices first:
udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct|serial|KERNELS'
udevadm info -a -n /dev/ttyUSB1 | grep -E 'idVendor|idProduct|serial|KERNELS'

# 2. If BOTH devices use CP2102 (10c4:ea60), edit 99-kerfus-usb.rules to enable
#    Option B1 (by ATTRS{serial}) or Option B2 (by Pi 4 USB port KERNELS).

# 3. Install & reload udev rules on the Raspberry Pi 4:
sudo cp 99-kerfus-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger

# 4. Verify persistent symlinks:
ls -l /dev/kerfus_lidar /dev/kerfus_mcu
```

Then launch the ROS 2 hardware stack using the stable symlinks:

```bash
ros2 launch kerfus_nav hardware.launch.py \
    serial_port:=/dev/kerfus_mcu \
    lidar_port:=/dev/kerfus_lidar
```

---

## Configuration Options (`include/config.h`)

| Macro | Default | Description |
|---|---|---|
| `DRIVER_MODE` | `DRIVER_MODE_L298N` | Switch to `DRIVER_MODE_DUAL_PWM` for Cytron MDD3A / XY-160D / DRV8871 |
| `PWM_FREQ_HZ` / `PWM_RES_BITS` | `20000` / `10` | 20 kHz ultrasonic LEDC PWM, `0..1023` duty steps |
| `PWM_MIN_DUTY` | `0.18f` | Deadband floor to break worm-gear stiction & L298N ~2V drop |
| `MAX_WHEEL_ACCEL_RAD_S2` | `20.0f` | Slew-rate acceleration cap (~0.77 m/s² on Ø77 mm wheels) |
| `WATCHDOG_TIMEOUT_MS` | `500` | Cuts motors if no valid `V` arrives within 500 ms |
| `L298N_RIBBON_REVERSED` | `0` | Set `1` if the 6-wire (or 4-wire) ribbon is plugged in flipped 180° (`D32→ENB..D14→ENA`) |
| `SWAP_LEFT_RIGHT_MOTORS` | `0` | Set `1` if Left/Right motors are swapped on `OUT1/2` vs `OUT3/4` |
| `LEFT_MOTOR_INVERT` / `RIGHT_MOTOR_INVERT` | `0` / `0` | Flip a wheel's spin direction in software without rewiring |
| `HAS_ENCODERS` | `0` | Set `1` to enable `IRAM_ATTR` 4× quadrature ISRs + closed-loop PI |
| `ENABLE_VBAT_SENSE` | `0` | Set `1` once the 47 kΩ / 10 kΩ divider is wired to `GPIO 34` |

---

## Running Host Unit Tests (Native C++17)

`include/motor_core.h` has zero Arduino/ESP-IDF dependencies and compiles directly with strict `-Wall -Wextra -Werror`:

```bash
cd /home/lemon/freecadprojects/kerfus/firmware/kerfus_motor_esp32
g++ -std=c++17 -Wall -Wextra -Werror -pedantic -Iinclude \
    test/test_motor_core.cpp -o /tmp/test_motor_core
/tmp/test_motor_core
```

---

## Bench Test Script (Wheels Off the Ground!)

Run on the Raspberry Pi 4 (or host PC) with the robot propped up so the wheels spin freely:

```python
#!/usr/bin/env python3
"""Interactive bench verification for Kerfus ESP32 motor controller."""
import sys
import time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/kerfus_mcu"
ser = serial.Serial(PORT, 115200, timeout=0.1)
time.sleep(1.5)  # Wait for ESP32 auto-reset on serial open
ser.reset_input_buffer()

def send(cmd: str):
    ser.write((cmd + "\n").encode("ascii"))

def drain(duration_s: float, show_prefix=None):
    end = time.monotonic() + duration_s
    e_count = 0
    while time.monotonic() < end:
        line = ser.readline().decode("ascii", errors="ignore").strip()
        if not line:
            continue
        if line.startswith("E "):
            e_count += 1
        if show_prefix is None or line.startswith(show_prefix):
            print("  RX:", line)
    return e_count

print("1. PING check:")
send("PING")
drain(0.25, show_prefix="PONG")

print("2. Status query (S):")
send("S")
drain(0.25, show_prefix="# ")

print("3. Verify 50 Hz telemetry rate (1.0 s idle):")
n = drain(1.0, show_prefix="__none__")
print(f"  Received {n} E-frames in 1.0 s (expected ~50)")

print("4. Forward spin at 5.0 rad/s for 1.5 s:")
for _ in range(15):
    send("V 5.000 5.000")
    time.sleep(0.1)
drain(0.1, show_prefix="E ")

print("5. Watchdog test (stop sending for 0.8 s -> LED should fast-blink 5 Hz):")
time.sleep(0.8)
send("S")
drain(0.25, show_prefix="# ")

print("6. Immediate STOP & clean exit:")
send("STOP")
send("S")
drain(0.25, show_prefix="# ")
ser.close()
```
