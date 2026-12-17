# Kerfus Mini v3 — Raspberry Pi Pico Motor Controller Firmware

Production-ready MicroPython motor controller firmware for the **Kerfus Mini v3** differential-drive robot, designed to pair directly over USB CDC (`/dev/ttyACM0`, 115200 baud) with ROS 2's [`serial_diff_drive.py`](../../ros2_ws/src/kerfus_nav/kerfus_nav/serial_diff_drive.py).

## Hardware Target & Features

- **MCU**: Raspberry Pi Pico (RP2040, MicroPython)
- **Motors**: 2× 12V JGY-370 200 RPM worm-gear DC motors (`max = 20.944 rad/s`)
- **Motor Driver**:
  - Default: **L298N Dual H-Bridge** (`DRIVER_MODE = "L298N"`, 20 kHz silent ultrasonic PWM on ENA/ENB)
  - Swappable with one line in `config.py`: **`DRIVER_MODE = "DUAL_PWM"`** for **Cytron MDD3A**, **DRV8871**, **XY-160D**, or **BTS7960**
- **Safety & Smooth Motion**:
  - **500 ms command watchdog** — immediately halts motors if ROS 2 / USB commands stall
  - **Slew-rate / acceleration limiter** (`MAX_WHEEL_ACCEL_RAD_S2 = 20.0 rad/s²`) so the tall vertical Kerfus Mini accelerates smoothly without pitching or tipping
  - **Deadband PWM compensation** (`PWM_MIN_DUTY = 0.18`) to overcome worm-gear static friction smoothly at low speeds
  - Immediate stop via `STOP\n` or `V 0 0\n`
- **Optional Encoders**: Set `HAS_ENCODERS = True` in `config.py` for 4× IRQ quadrature decoding + closed-loop Feedforward/PI speed control. When `HAS_ENCODERS = False` (default), the controller integrates ramped wheel velocity and emits clean `E <l> <r>` telemetry so ROS 2 odometry works out-of-the-box.
- **Optional Battery Voltage Sense**: 12V via 47 kΩ / 10 kΩ divider on `GP26` (`ADC0`), reported cleanly as `# VBAT <volts> ...` only when queried with `S\n` (never corrupting the 50 Hz `E` stream).

---

## Files

| File | Purpose |
|---|---|
| `config.py` | Pinout, driver mode (`L298N` / `DUAL_PWM`), motor RPM, deadband, accel limit, watchdog, encoder & battery settings |
| `motor_core.py` | Hardware-independent pure-Python control core (protocol parser, slew-rate limiter, PWM mapper, quadrature decoder, PI loop, watchdog) — runs on both MicroPython and CPython |
| `main.py` | MicroPython entrypoint (`machine.Pin`/`PWM`/`ADC`, non-blocking `uselect.poll()` on USB CDC, drift-free 50 Hz control loop) |
| `test_firmware.py` | CPython `pytest` unit test suite (protocol, watchdog, ramping, L298N & DUAL_PWM mapping, encoders/PI, battery sense, `serial_diff_drive.py` compatibility) |
| `README.md` | Wiring, flashing, and bench testing guide |

---

## Pinout Table (Matches `config.py`)

| Function | `config.py` Constant | Pico GPIO | Physical Pin | L298N Connection | DUAL_PWM (MDD3A / DRV8871 / XY-160D) |
|---|---|---:|---:|---|---|
| Left Enable / PWM | `PIN_LEFT_EN` | **GP2** | Pin 4 | `ENA` (20 kHz PWM — **remove jumper**) | Optional `EN` (HIGH when active) |
| Left Dir / Fwd PWM | `PIN_LEFT_IN1` | **GP3** | Pin 5 | `IN1` (digital) | `M1A` / `IN1` (20 kHz FWD PWM) |
| Left Dir / Rev PWM | `PIN_LEFT_IN2` | **GP4** | Pin 6 | `IN2` (digital) | `M1B` / `IN2` (20 kHz REV PWM) |
| Right Enable / PWM | `PIN_RIGHT_EN` | **GP5** | Pin 7 | `ENB` (20 kHz PWM — **remove jumper**) | Optional `EN` (HIGH when active) |
| Right Dir / Fwd PWM | `PIN_RIGHT_IN1` | **GP6** | Pin 9 | `IN3` (digital) | `M2A` / `IN3` (20 kHz FWD PWM) |
| Right Dir / Rev PWM | `PIN_RIGHT_IN2` | **GP7** | Pin 10 | `IN4` (digital) | `M2B` / `IN4` (20 kHz REV PWM) |
| Left Encoder A *(opt.)* | `PIN_LEFT_ENC_A` | **GP10** | Pin 14 | Hall Ch A (`PULL_UP`) | Hall Ch A (`PULL_UP`) |
| Left Encoder B *(opt.)* | `PIN_LEFT_ENC_B` | **GP11** | Pin 15 | Hall Ch B (`PULL_UP`) | Hall Ch B (`PULL_UP`) |
| Right Encoder A *(opt.)* | `PIN_RIGHT_ENC_A` | **GP12** | Pin 16 | Hall Ch A (`PULL_UP`) | Hall Ch A (`PULL_UP`) |
| Right Encoder B *(opt.)* | `PIN_RIGHT_ENC_B` | **GP13** | Pin 17 | Hall Ch B (`PULL_UP`) | Hall Ch B (`PULL_UP`) |
| Battery Sense *(opt.)* | `PIN_VBAT_ADC` | **GP26 (ADC0)** | Pin 31 | 47 kΩ / 10 kΩ divider midpoint | 47 kΩ / 10 kΩ divider midpoint |
| Onboard Status LED | `PIN_LED` | **GP25** | Onboard | Status indicator (`"LED"` on Pico W) | Status indicator (`"LED"` on Pico W) |
| Common Ground | — | **GND** | Pin 3 / 8 / 38 | **MUST tie to L298N GND & 12V GND** | **MUST tie to driver GND & 12V GND** |

### Important Wiring Notes

1. **Common Ground**: Always connect Pico `GND` (e.g. Pin 3 or Pin 8) to the motor driver logic `GND` and 12V battery `-`.
2. **L298N Jumpers**: Remove the plastic jumper caps on `ENA` and `ENB` so `GP2` and `GP5` can drive 20 kHz PWM cleanly.
3. **Power Isolation**: Power the Pico from the Raspberry Pi 4 over USB. Do **not** connect the L298N `+5V` terminal to the Pico `3V3` pin.
4. **Motor Polarity**: If either wheel spins backwards during bench testing, flip `LEFT_MOTOR_INVERT = True` or `RIGHT_MOTOR_INVERT = True` in `config.py` (no rewiring needed).
5. **Optional 12V Battery Sense Divider** (enable with `ENABLE_VBAT_SENSE = True` in `config.py`):
   ```text
   +12V Battery (12.6V max) ──[ 47 kΩ ]──┬── GP26 / ADC0 (Pin 31)  (~2.11V @ 12.0V, ~2.21V @ 12.6V)
                                         │
                                      [ 10 kΩ ]
                                         │
                                       AGND (Pin 33) / Battery GND
   ```

---

## Status LED (`GP25`) Patterns

| Pattern | Meaning |
|---|---|
| **Slow blink** (1 Hz) | Idle / safe (motors stopped, no faults) |
| **Solid ON** | Actively driving (non-zero wheel velocity) |
| **Fast blink** (5 Hz) | Fault: **500 ms watchdog triggered** or **low battery** (`< 10.2 V`) |

---

## Serial Protocol (USB CDC `/dev/ttyACM0`, 115200 baud, ASCII)

| Direction | Frame | Description |
|---|---|---|
| Pi → Pico | `V <left_rad_s> <right_rad_s>\n` | Set target wheel angular velocities in rad/s (clamped to `±20.944 rad/s`, feeds 500 ms watchdog) |
| Pi → Pico | `STOP\n` or `V 0 0\n` | Immediate motor stop |
| Pi → Pico | `PING\n` | Connectivity check → Pico replies `PONG\n` |
| Pi → Pico | `S\n` | Diagnostic query → Pico replies `# VBAT <volts\|NA> drv=<mode> enc=<0\|1> wd=<0\|1> lb=<0\|1>\n` |
| Pico → Pi | `E <left_rad> <right_rad>\n` | Cumulative wheel angles in radians, streamed continuously at **50 Hz** |

---

## Flashing Guide

### Step 1 — Flash MicroPython UF2 to Raspberry Pi Pico

1. Download the latest official MicroPython UF2 for **Raspberry Pi Pico** (`RPI_PICO-*.uf2`) from [micropython.org/download/RPI_PICO/](https://micropython.org/download/RPI_PICO/).
2. Hold the **BOOTSEL** button on the Pico, plug it into your computer/Pi via USB, then release **BOOTSEL**. A mass-storage drive named `RPI-RP2` will appear.
3. Copy the `.uf2` file onto the `RPI-RP2` drive:
   ```bash
   cp ~/Downloads/RPI_PICO-*.uf2 /media/$USER/RPI-RP2/
   ```
4. The Pico reboots automatically and enumerates as `/dev/ttyACM0`.

### Step 2 — Upload Firmware Files

#### Option A: `mpremote` (Recommended CLI)

```bash
pip install mpremote

cd /home/lemon/freecadprojects/kerfus/firmware/kerfus_motor_pico
mpremote connect /dev/ttyACM0 fs cp config.py motor_core.py main.py :
mpremote connect /dev/ttyACM0 reset
```

#### Option B: Thonny IDE

1. Open **Thonny** → **Tools → Options → Interpreter** → select **MicroPython (Raspberry Pi Pico)** on `/dev/ttyACM0`.
2. Open `config.py`, `motor_core.py`, and `main.py` in Thonny and **File → Save copy… → Raspberry Pi Pico** for each file (keeping the exact filenames in the root directory).
3. Press the reset button or unplug/replug USB; `main.py` starts automatically on boot and the onboard LED begins slow-blinking.

---

## Bench Testing

> **Safety**: Elevate Kerfus Mini v3 on blocks so both drive wheels spin freely in the air before running motor tests!

### 1. Run Host Unit Tests (No Hardware Required)

```bash
python3 -m pytest /home/lemon/freecadprojects/kerfus/firmware/kerfus_motor_pico/test_firmware.py -v
```

### 2. Quick Interactive Serial Bench Test (on Raspberry Pi 4 / Host)

```bash
python3 - <<'EOF'
import serial, time

ser = serial.Serial('/dev/ttyACM0', 115200, timeout=0.2)
time.sleep(0.2)
ser.reset_input_buffer()

# 1. Connectivity & status check
ser.write(b'PING\n')
ser.write(b'S\n')
time.sleep(0.1)
while ser.in_waiting:
    print('RX:', ser.readline().decode('ascii', errors='ignore').strip())

# 2. Gentle forward spin for 1.0 s (feed watchdog at 20 Hz)
print('Spinning forward at 4.0 rad/s...')
for _ in range(20):
    ser.write(b'V 4.000 4.000\n')
    time.sleep(0.05)

# 3. Immediate stop & read latest encoder frame
ser.write(b'STOP\n')
time.sleep(0.05)
lines = []
while ser.in_waiting:
    lines.append(ser.readline().decode('ascii', errors='ignore').strip())
print('Latest telemetry:', lines[-3:])

# 4. Verify 500 ms watchdog: send ONE velocity command and pause 0.7 s
print('Testing 500 ms watchdog (motors should stop after 0.5 s and LED fast-blink)...')
ser.write(b'V 3.000 3.000\n')
time.sleep(0.7)
ser.write(b'S\n')
time.sleep(0.05)
while ser.in_waiting:
    line = ser.readline().decode('ascii', errors='ignore').strip()
    if line.startswith('#'):
        print('Watchdog status:', line)

ser.write(b'STOP\n')
ser.close()
EOF
```

### 3. Run with ROS 2 Hardware Launch

```bash
source /opt/ros/humble/setup.bash
source ~/freecadprojects/kerfus/ros2_ws/install/setup.bash
ros2 launch kerfus_nav hardware.launch.py serial_port:=/dev/ttyACM0 baud_rate:=115200
```
