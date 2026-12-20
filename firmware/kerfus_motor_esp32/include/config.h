#pragma once

#include <cstddef>
#include <cstdint>

// =============================================================================
// Kerfus Motor Controller Configuration — ESP32 DOIT DevKit V1 (30-pin)
// =============================================================================
// Edit this file (or pass -D overrides in platformio.ini build_flags) to match
// your H-bridge driver, optional quadrature encoders, and optional 12V battery
// voltage divider.

// =============================================================================
// Motor Driver Selection
// =============================================================================
// DRIVER_MODE_L298N    : Enable PWM (ENA/ENB) + 2 direction pins per motor
// DRIVER_MODE_DUAL_PWM : 2 PWM pins per motor (IN1/IN2, IN3/IN4), e.g. Cytron
//                        MDD3A, XY-160D, DRV8871, BTS7960 (EN driven HIGH/LOW)

#define DRIVER_MODE_L298N    0
#define DRIVER_MODE_DUAL_PWM 1

#ifndef DRIVER_MODE
#define DRIVER_MODE DRIVER_MODE_L298N
#endif

// 20 kHz ultrasonic LEDC PWM eliminates audible whine on 12V JGY-370 motors.
// At 80 MHz APB clock and 10-bit resolution (0..1023), max LEDC freq is 78.1 kHz,
// so 20 kHz is exact and glitch-free. If a clone L298N runs warm, try 10000-15000.
#ifndef PWM_FREQ_HZ
#define PWM_FREQ_HZ 20000u
#endif

#ifndef PWM_RES_BITS
#define PWM_RES_BITS 10u
#endif

static constexpr uint16_t PWM_MAX_DUTY_COUNTS =
    static_cast<uint16_t>((1u << PWM_RES_BITS) - 1u);  // 1023 for 10-bit

// LEDC channels (used by Arduino-ESP32 v2.x; v3.x assigns channels per pin).
static constexpr uint8_t LEDC_CH_LEFT_EN   = 0;
static constexpr uint8_t LEDC_CH_RIGHT_EN  = 1;
static constexpr uint8_t LEDC_CH_LEFT_IN1  = 2;  // DUAL_PWM mode
static constexpr uint8_t LEDC_CH_LEFT_IN2  = 3;  // DUAL_PWM mode
static constexpr uint8_t LEDC_CH_RIGHT_IN1 = 4;  // DUAL_PWM mode
static constexpr uint8_t LEDC_CH_RIGHT_IN2 = 5;  // DUAL_PWM mode

// 0 = coast on stop (recommended for self-locking worm-gear motors; keeps the
// H-bridge cool). 1 = active electrical short-brake on stop.
#ifndef BRAKE_ON_STOP
#define BRAKE_ON_STOP 0
#endif

// =============================================================================
// Easy-Wire Contiguous ESP32 DOIT DevKit V1 (30-pin) <-> L298N Pinout
// =============================================================================
// Matches the L298N 6-pin logic header (ENA, IN1, IN2, IN3, IN4, ENB) 1-to-1
// straight across pins 6..11 of the ESP32 LEFT header — ZERO crossed wires!
//
//   ESP32 Left Header (antenna UP, USB DOWN)     L298N 6-Pin Logic Header
//   ----------------------------------------     ------------------------
//   Pin  6: D32 (GPIO 32)  ===================>  ENA  (Left PWM)
//   Pin  7: D33 (GPIO 33)  ===================>  IN1  (Left Dir 1)
//   Pin  8: D25 (GPIO 25)  ===================>  IN2  (Left Dir 2)
//   Pin  9: D26 (GPIO 26)  ===================>  IN3  (Right Dir 1)
//   Pin 10: D27 (GPIO 27)  ===================>  IN4  (Right Dir 2)
//   Pin 11: D14 (GPIO 14)  ===================>  ENB  (Right PWM)
//   Pin 14: GND            ===================>  GND  (L298N GND terminal)
//
// Use one flat 6-wire female-to-female Dupont ribbon strip from D32..D14 to
// ENA..ENB (with ENA/ENB jumpers removed), plus one GND wire on the same side.
//
// Optional 4-wire shortcut (keep L298N ENA & ENB jumpers ON!):
//   Set DRIVER_MODE to DRIVER_MODE_DUAL_PWM above and plug a 4-wire ribbon
//   straight across the middle 4 pins: D33->IN1, D25->IN2, D26->IN3, D27->IN4
//   plus GND.
//
// Boot-strap-safe: avoids UART0 (1, 3), boot straps (0, 2, 5, 12, 15),
// internal SPI flash (6..11), and input-only pins (34..39) for outputs.

// Set to 1 if you plugged the 6-wire (or 4-wire) ribbon in flipped 180 deg
// (D32->ENB, D33->IN4, D25->IN3, D26->IN2, D27->IN1, D14->ENA) — no rewiring!
#ifndef L298N_RIBBON_REVERSED
#define L298N_RIBBON_REVERSED 0
#endif

// Set to 1 if the Left motor is wired to L298N OUT3/OUT4 and Right to OUT1/OUT2.
#ifndef SWAP_LEFT_RIGHT_MOTORS
#define SWAP_LEFT_RIGHT_MOTORS 0
#endif

#if L298N_RIBBON_REVERSED
  // Flipped 180 deg ribbon: D32=ENB, D33=IN4, D25=IN3, D26=IN2, D27=IN1, D14=ENA
  #ifndef PIN_LEFT_EN
  #define PIN_LEFT_EN   14  // D14 -> ENA (PWM in L298N, optional EN in DUAL_PWM)
  #endif
  #ifndef PIN_LEFT_IN1
  #define PIN_LEFT_IN1  27  // D27 -> IN1 (DIR in L298N, FWD PWM in DUAL_PWM)
  #endif
  #ifndef PIN_LEFT_IN2
  #define PIN_LEFT_IN2  26  // D26 -> IN2 (DIR in L298N, REV PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_IN1
  #define PIN_RIGHT_IN1 25  // D25 -> IN3 (DIR in L298N, FWD PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_IN2
  #define PIN_RIGHT_IN2 33  // D33 -> IN4 (DIR in L298N, REV PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_EN
  #define PIN_RIGHT_EN  32  // D32 -> ENB (PWM in L298N, optional EN in DUAL_PWM)
  #endif
#else
  // Straight 1-to-1 ribbon (default): D32=ENA, D33=IN1, D25=IN2, D26=IN3, D27=IN4, D14=ENB
  #ifndef PIN_LEFT_EN
  #define PIN_LEFT_EN   32  // D32 -> ENA (PWM in L298N, optional EN in DUAL_PWM)
  #endif
  #ifndef PIN_LEFT_IN1
  #define PIN_LEFT_IN1  33  // D33 -> IN1 (DIR in L298N, FWD PWM in DUAL_PWM)
  #endif
  #ifndef PIN_LEFT_IN2
  #define PIN_LEFT_IN2  25  // D25 -> IN2 (DIR in L298N, REV PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_IN1
  #define PIN_RIGHT_IN1 26  // D26 -> IN3 (DIR in L298N, FWD PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_IN2
  #define PIN_RIGHT_IN2 27  // D27 -> IN4 (DIR in L298N, REV PWM in DUAL_PWM)
  #endif
  #ifndef PIN_RIGHT_EN
  #define PIN_RIGHT_EN  14  // D14 -> ENB (PWM in L298N, optional EN in DUAL_PWM)
  #endif
#endif

// Flip a wheel's direction in software without rewiring.
#ifndef LEFT_MOTOR_INVERT
#define LEFT_MOTOR_INVERT 0
#endif
#ifndef RIGHT_MOTOR_INVERT
#define RIGHT_MOTOR_INVERT 0
#endif

// =============================================================================
// Motors: 2x 12V JGY-370 200 RPM Worm-Gear DC Motors on Ø77 mm Wheels
// =============================================================================

static constexpr float WHEEL_RADIUS_M   = 0.0385f;      // Ø77 mm wheel
static constexpr float MOTOR_MAX_RPM    = 200.0f;
static constexpr float MAX_WHEEL_RAD_S  = 20.943951f;   // 200 * 2*pi / 60

// Minimum PWM duty fraction applied to any non-zero command so the worm-gear
// motors smoothly break static friction and overcome the L298N ~2V drop.
#ifndef PWM_MIN_DUTY
#define PWM_MIN_DUTY 0.18f
#endif
#ifndef PWM_MAX_DUTY
#define PWM_MAX_DUTY 1.00f
#endif

// Velocities / normalized efforts within this epsilon are treated as exact zero.
static constexpr float ZERO_VEL_EPS = 1e-3f;

// =============================================================================
// Serial Protocol, Control Loop, Watchdog & Slew-Rate Limiter
// =============================================================================

static constexpr uint32_t SERIAL_BAUD_RATE       = 115200u;
static constexpr uint32_t CONTROL_LOOP_HZ        = 50u;
static constexpr uint32_t CONTROL_PERIOD_MS      = 1000u / CONTROL_LOOP_HZ;  // 20 ms
static constexpr uint32_t WATCHDOG_TIMEOUT_MS    = 500u;

// Maximum wheel angular acceleration (rad/s^2) so the tall vertical Kerfus
// accelerates smoothly without pitching (~0.77 m/s^2 at r = 0.0385 m).
#ifndef MAX_WHEEL_ACCEL_RAD_S2
#define MAX_WHEEL_ACCEL_RAD_S2 20.0f
#endif

// 1: both "STOP" and "V 0 0" immediately cut PWM to 0 (hard stop).
// 0: "V 0 0" ramps smoothly down via MAX_WHEEL_ACCEL_RAD_S2, while "STOP"
//    still performs an immediate hard stop.
#ifndef IMMEDIATE_STOP_ON_ZERO_V
#define IMMEDIATE_STOP_ON_ZERO_V 1
#endif

// Maximum buffered ASCII command line length before discarding corrupt noise.
static constexpr size_t RX_LINE_MAX_LEN = 128u;

// =============================================================================
// Optional Quadrature Encoders & Closed-Loop PI Control
// =============================================================================
// 0: open-loop control; integrates ramped angular velocity to emit
//    E <left_rad> <right_rad> at 50 Hz so ROS 2 serial_diff_drive works out of the box.
// 1: enables IRAM_ATTR 4x quadrature ISRs on GPIO 16..19 and PI velocity control.

#ifndef HAS_ENCODERS
#define HAS_ENCODERS 0
#endif

#ifndef PIN_LEFT_ENC_A
#define PIN_LEFT_ENC_A  16
#endif
#ifndef PIN_LEFT_ENC_B
#define PIN_LEFT_ENC_B  17
#endif
#ifndef PIN_RIGHT_ENC_A
#define PIN_RIGHT_ENC_A 18
#endif
#ifndef PIN_RIGHT_ENC_B
#define PIN_RIGHT_ENC_B 19
#endif

#ifndef LEFT_ENC_INVERT
#define LEFT_ENC_INVERT  0
#endif
#ifndef RIGHT_ENC_INVERT
#define RIGHT_ENC_INVERT 0
#endif

// 4x quadrature counts per full output wheel revolution (PPR * 4 * gear_ratio).
// Example: 11 PPR Hall sensor * 4x * 30:1 JGY-370 gearbox = 1320 counts/rev.
#ifndef ENCODER_COUNTS_PER_REV
#define ENCODER_COUNTS_PER_REV 1320
#endif

// Feedforward + PI velocity controller gains (active when HAS_ENCODERS == 1).
#ifndef PI_KP
#define PI_KP         0.04f   // Proportional gain [effort / (rad/s)]
#endif
#ifndef PI_KI
#define PI_KI         0.15f   // Integral gain [effort / rad]
#endif
#ifndef PI_I_MAX
#define PI_I_MAX      0.45f   // Anti-windup integrator clamp [effort]
#endif
#ifndef VEL_LPF_ALPHA
#define VEL_LPF_ALPHA 0.70f   // Measured velocity EMA weight (1.0 = unfiltered)
#endif

// =============================================================================
// Optional 12V Battery Voltage Sense (47k / 10k divider -> GPIO 34 / ADC1_CH6)
// =============================================================================
// ADC1 is completely unaffected by ESP32 Wi-Fi/BT radio activity.
// Kept disabled by default so a floating GPIO 34 pin never trips low-battery.

#ifndef ENABLE_VBAT_SENSE
#define ENABLE_VBAT_SENSE 0
#endif

#ifndef PIN_VBAT_ADC
#define PIN_VBAT_ADC 34       // ADC1_CH6 (input-only, Wi-Fi safe)
#endif

static constexpr float    VBAT_R1_OHM           = 47000.0f;  // +12V to GPIO 34
static constexpr float    VBAT_R2_OHM           = 10000.0f;  // GPIO 34 to GND (~2.11V @ 12.0V, ~2.21V @ 12.6V)
static constexpr float    VBAT_ADC_VREF         = 3.3f;      // Nominal full-scale reference (raw conversion fallback)
static constexpr uint32_t VBAT_ADC_MAX_RAW      = 4095u;     // 12-bit ESP32 ADC
static constexpr float    VBAT_LOW_THRESHOLD_V  = 10.2f;     // 3S Li-ion / LiPo low-battery threshold (V)
static constexpr float    VBAT_HYSTERESIS_V     = 0.3f;      // Recovery hysteresis above low threshold (V)
static constexpr float    VBAT_LPF_ALPHA        = 0.10f;     // EMA smoothing weight
static constexpr uint32_t VBAT_SAMPLE_PERIOD_MS = 100u;      // 10 Hz battery sampling

// =============================================================================
// Onboard Blue Status LED (DOIT ESP32 DevKit V1: GPIO 2, active HIGH)
// =============================================================================

#ifndef PIN_LED
#define PIN_LED 2
#endif

static constexpr uint32_t LED_SLOW_BLINK_MS     = 500u;  // 1 Hz blink: idle / safe
static constexpr uint32_t LED_FAST_BLINK_MS     = 100u;  // 5 Hz blink: watchdog or low battery
static constexpr uint32_t TELEM_LED_PERIOD_MS   = 50u;   // 20 Hz status LED / telemetry task

// =============================================================================
// Dual-Core FreeRTOS Task Allocation
// =============================================================================

static constexpr int      CORE_SERIAL_RX    = 0;
static constexpr uint32_t PRIO_SERIAL_RX    = 2;
static constexpr uint32_t STACK_SERIAL_RX   = 4096;

static constexpr int      CORE_MOTOR_CTRL   = 1;
static constexpr uint32_t PRIO_MOTOR_CTRL   = 3;
static constexpr uint32_t STACK_MOTOR_CTRL  = 4096;

static constexpr int      CORE_TELEM_LED    = 0;
static constexpr uint32_t PRIO_TELEM_LED    = 1;
static constexpr uint32_t STACK_TELEM_LED   = 3072;
