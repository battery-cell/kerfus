"""Configuration for Kerfus Mini v3 Raspberry Pi Pico motor controller.

Edit this file to match your wiring, motor driver, optional encoders, and
optional battery sense divider, then upload `config.py`, `motor_core.py`, and
`main.py` to the Raspberry Pi Pico.

Compatible with MicroPython (RP2040) and CPython (for unit testing).
"""

import math

# =============================================================================
# Motor Driver Selection
# =============================================================================

# Supported modes:
#   "L298N"    - Enable PWM + 2 direction pins per motor (ENA/IN1/IN2, ENB/IN3/IN4)
#   "DUAL_PWM" - 2 PWM pins per motor (IN1/IN2, IN3/IN4), e.g. Cytron MDD3A,
#                DRV8871, XY-160D, BTS7960 (ENA/ENB driven HIGH when active).
DRIVER_MODE = "L298N"

# 20 kHz ultrasonic PWM eliminates audible motor whine on 12V DC worm-gear motors.
# Note: If a clone L298N module runs warm at 20 kHz, try 10000-15000 Hz.
PWM_FREQ_HZ = 20000

# False = coast on stop (recommended for self-locking worm-gear motors; keeps
# the H-bridge cool). True = active electrical short-brake on stop.
BRAKE_ON_STOP = False

# =============================================================================
# Raspberry Pi Pico GPIO Pinout (GP numbers)
# =============================================================================

# Left Motor (L298N Channel A)
PIN_LEFT_EN = 2     # GP2 (Physical Pin 4)  - ENA (PWM in L298N, EN in DUAL_PWM)
PIN_LEFT_IN1 = 3    # GP3 (Physical Pin 5)  - IN1 (DIR in L298N, FWD PWM in DUAL_PWM)
PIN_LEFT_IN2 = 4    # GP4 (Physical Pin 6)  - IN2 (DIR in L298N, REV PWM in DUAL_PWM)

# Right Motor (L298N Channel B)
PIN_RIGHT_EN = 5    # GP5 (Physical Pin 7)  - ENB (PWM in L298N, EN in DUAL_PWM)
PIN_RIGHT_IN1 = 6   # GP6 (Physical Pin 9)  - IN3 (DIR in L298N, FWD PWM in DUAL_PWM)
PIN_RIGHT_IN2 = 7   # GP7 (Physical Pin 10) - IN4 (DIR in L298N, REV PWM in DUAL_PWM)

# Flip a wheel's spin direction in software without rewiring.
LEFT_MOTOR_INVERT = False
RIGHT_MOTOR_INVERT = False

# =============================================================================
# Motors: 2x 12V JGY-370 200 RPM Worm-Gear DC Motors
# =============================================================================

MOTOR_MAX_RPM = 200.0
MAX_WHEEL_RAD_S = MOTOR_MAX_RPM * 2.0 * math.pi / 60.0  # 20.943951 rad/s

# Minimum PWM duty fraction applied to any non-zero velocity command so the
# worm-gear motors smoothly break static friction (and overcome L298N ~2V drop).
PWM_MIN_DUTY = 0.18
PWM_MAX_DUTY = 1.00

# Speeds / efforts within this threshold are treated as exact zero.
ZERO_VEL_EPS = 1e-3

# =============================================================================
# Control Loop, Watchdog & Slew-Rate Limiter
# =============================================================================

CONTROL_LOOP_HZ = 50
LOOP_PERIOD_MS = 1000 // CONTROL_LOOP_HZ  # 20 ms (matches serial_diff_drive.py)

# Immediately stop motors if no valid V command arrives within this window.
WATCHDOG_TIMEOUT_MS = 500

# Maximum wheel angular acceleration (rad/s^2) so the tall vertical Kerfus Mini
# accelerates smoothly without pitching or tipping.
# At r = 0.0385 m (Ø77 mm Kerfus Micro v4 wheel), 20.0 rad/s^2 is ~0.77 m/s^2 (~1.05 s 0->max).
MAX_WHEEL_ACCEL_RAD_S2 = 20.0

# True: both "STOP" and "V 0 0" immediately cut PWM to 0 (hard stop).
# False: "V 0 0" ramps smoothly to 0 via MAX_WHEEL_ACCEL_RAD_S2, while "STOP"
# still performs an immediate hard stop.
IMMEDIATE_STOP_ON_ZERO_V = True

# =============================================================================
# Optional Quadrature Encoders & Closed-Loop PI Control
# =============================================================================

# False: open-loop control; integrates ramped angular velocity to report
#        E <left_rad> <right_rad> so ROS 2 odometry works out-of-the-box.
# True:  enables IRQ 4x quadrature decoding on GP10..GP13 and PI velocity loop.
HAS_ENCODERS = False

PIN_LEFT_ENC_A = 10   # GP10 (Physical Pin 14)
PIN_LEFT_ENC_B = 11   # GP11 (Physical Pin 15)
PIN_RIGHT_ENC_A = 12  # GP12 (Physical Pin 16)
PIN_RIGHT_ENC_B = 13  # GP13 (Physical Pin 17)

LEFT_ENC_INVERT = False
RIGHT_ENC_INVERT = False

# 4x quadrature counts per full output wheel revolution (PPR * 4 * gear_ratio).
# Example: 11 PPR Hall sensor * 4x * 30:1 JGY-370 gearbox = 1320 counts/rev.
ENCODER_COUNTS_PER_REV = 1320

# Feedforward + PI velocity controller gains (active when HAS_ENCODERS = True).
PI_KP = 0.04          # Proportional gain [effort / (rad/s)]
PI_KI = 0.15          # Integral gain [effort / rad]
PI_I_MAX = 0.45       # Anti-windup integrator clamp [effort]
VEL_LPF_ALPHA = 0.70  # Measured velocity EMA weight (1.0 = unfiltered)

# =============================================================================
# Optional Battery Voltage Sense (12V via 47k / 10k divider -> GP26 / ADC0)
# =============================================================================

# Set True once the 47k / 10k resistive divider is wired to GP26 (ADC0).
# Kept False by default so a floating GP26 pin never triggers false low-battery.
ENABLE_VBAT_SENSE = False

PIN_VBAT_ADC = 26         # GP26 / ADC0 (Physical Pin 31)
VBAT_R1_OHM = 47000.0     # Upper resistor (+12V to GP26)
VBAT_R2_OHM = 10000.0     # Lower resistor (GP26 to AGND) -> ~2.11V at 12.0V, ~2.21V at 12.6V
VBAT_ADC_VREF = 3.3       # Pico ADC reference voltage (V)
VBAT_LOW_THRESHOLD_V = 10.2  # 3S Li-ion / LiPo low-battery threshold (V)
VBAT_HYSTERESIS_V = 0.3      # Recovery hysteresis above low threshold (V)
VBAT_LPF_ALPHA = 0.10        # Smoothing factor for ADC readings

# =============================================================================
# Onboard Status LED & Serial Framing
# =============================================================================

# Raspberry Pi Pico onboard LED is GP25. (Use "LED" on Raspberry Pi Pico W.)
PIN_LED = 25

LED_SLOW_BLINK_MS = 500  # Idle / safe: 1 Hz blink (500 ms on, 500 ms off)
LED_FAST_BLINK_MS = 100  # Watchdog tripped or low battery: 5 Hz blink

# Maximum buffered ASCII command line length before discarding corrupt noise.
RX_LINE_MAX_LEN = 128
