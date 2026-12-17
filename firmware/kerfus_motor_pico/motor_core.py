"""Pure-Python motor control core for Kerfus Mini v3 (Raspberry Pi Pico).

This module has ZERO hardware/MicroPython-only dependencies (`machine`,
`uselect`, etc. are kept strictly in `main.py`). It runs identically on:
  - MicroPython (RP2040 / Raspberry Pi Pico)
  - CPython 3.8+ (for pytest unit testing and offline simulation)

Serial protocol (115200 baud / USB CDC, newline-terminated ASCII):
  RX (Pi -> Pico):
    V <left_rad_s> <right_rad_s>  Set target wheel angular velocities (rad/s)
    STOP                          Immediate hard stop (bypasses slew ramp)
    PING                          Connectivity check -> replies "PONG\\n"
    S                             Diagnostic query -> replies "# VBAT ...\\n"
  TX (Pico -> Pi, 50 Hz):
    E <left_rad> <right_rad>\\n    Cumulative wheel angles in radians
"""

import math

try:
    from time import ticks_diff as _ticks_diff
except ImportError:
    def _ticks_diff(now_ms, past_ms):
        return now_ms - past_ms


try:
    _is_finite = math.isfinite
except AttributeError:
    def _is_finite(val):
        return not math.isnan(val) and not math.isinf(val)


# Full 4x quadrature transition table indexed by ((prev_ab << 2) | curr_ab),
# where ab = (pin_a << 1) | pin_b.
# Forward sequence (A leads B): 00 -> 10 -> 11 -> 01 -> 00 (+1 per edge)
# Reverse sequence (B leads A): 00 -> 01 -> 11 -> 10 -> 00 (-1 per edge)
# Invalid double-edge jumps and unchanged states return 0.
QUAD_TABLE = (
    0, -1,  1,  0,
    1,  0,  0, -1,
   -1,  0,  0,  1,
    0,  1, -1,  0,
)

MAX_DUTY_U16 = 65535
DRIVER_L298N = "L298N"
DRIVER_DUAL_PWM = "DUAL_PWM"
VALID_DRIVER_MODES = (DRIVER_L298N, DRIVER_DUAL_PWM)

LED_MODE_SLOW_BLINK = "SLOW_BLINK"
LED_MODE_SOLID = "SOLID"
LED_MODE_FAST_BLINK = "FAST_BLINK"


def _clamp(val, lo, hi):
    """Clamp numeric value `val` into [lo, hi]."""
    if val < lo:
        return lo
    if val > hi:
        return hi
    return val


def _clean_zero(val, eps=1e-9):
    """Avoid formatting negative zero (-0.0000) in ASCII telemetry."""
    if abs(val) < eps:
        return 0.0
    return val


class MotorConfig:
    """Runtime configuration container decoupled from `config.py` globals."""

    def __init__(
        self,
        driver_mode=DRIVER_L298N,
        pwm_freq_hz=20000,
        brake_on_stop=False,
        left_motor_invert=False,
        right_motor_invert=False,
        motor_max_rpm=200.0,
        max_wheel_rad_s=None,
        pwm_min_duty=0.18,
        pwm_max_duty=1.00,
        zero_vel_eps=1e-3,
        control_loop_hz=50,
        watchdog_timeout_ms=500,
        max_wheel_accel_rad_s2=20.0,
        immediate_stop_on_zero_v=True,
        has_encoders=False,
        left_enc_invert=False,
        right_enc_invert=False,
        encoder_counts_per_rev=1320,
        pi_kp=0.04,
        pi_ki=0.15,
        pi_i_max=0.45,
        vel_lpf_alpha=0.70,
        enable_vbat_sense=False,
        vbat_r1_ohm=47000.0,
        vbat_r2_ohm=10000.0,
        vbat_adc_vref=3.3,
        vbat_low_threshold_v=10.2,
        vbat_hysteresis_v=0.3,
        vbat_lpf_alpha=0.10,
        led_slow_blink_ms=500,
        led_fast_blink_ms=100,
        rx_line_max_len=128,
    ):
        mode = str(driver_mode).upper()
        if mode not in VALID_DRIVER_MODES:
            raise ValueError(
                "Unsupported DRIVER_MODE {!r}; expected one of {}".format(
                    driver_mode, VALID_DRIVER_MODES
                )
            )
        self.driver_mode = mode
        self.pwm_freq_hz = int(pwm_freq_hz)
        self.brake_on_stop = bool(brake_on_stop)
        self.left_motor_invert = bool(left_motor_invert)
        self.right_motor_invert = bool(right_motor_invert)

        self.motor_max_rpm = float(motor_max_rpm)
        if max_wheel_rad_s is None:
            self.max_wheel_rad_s = self.motor_max_rpm * 2.0 * math.pi / 60.0
        else:
            self.max_wheel_rad_s = float(max_wheel_rad_s)
        if self.max_wheel_rad_s <= 0.0:
            raise ValueError("max_wheel_rad_s must be positive")

        self.pwm_min_duty = _clamp(float(pwm_min_duty), 0.0, 1.0)
        self.pwm_max_duty = _clamp(float(pwm_max_duty), self.pwm_min_duty, 1.0)
        self.zero_vel_eps = max(0.0, float(zero_vel_eps))

        self.control_loop_hz = max(1, int(control_loop_hz))
        self.watchdog_timeout_ms = max(1, int(watchdog_timeout_ms))
        self.max_wheel_accel_rad_s2 = max(0.0, float(max_wheel_accel_rad_s2))
        self.immediate_stop_on_zero_v = bool(immediate_stop_on_zero_v)

        self.has_encoders = bool(has_encoders)
        self.left_enc_invert = bool(left_enc_invert)
        self.right_enc_invert = bool(right_enc_invert)
        self.encoder_counts_per_rev = int(encoder_counts_per_rev)
        if self.encoder_counts_per_rev <= 0:
            raise ValueError("encoder_counts_per_rev must be positive")

        self.pi_kp = float(pi_kp)
        self.pi_ki = float(pi_ki)
        self.pi_i_max = max(0.0, float(pi_i_max))
        self.vel_lpf_alpha = _clamp(float(vel_lpf_alpha), 0.01, 1.0)

        self.enable_vbat_sense = bool(enable_vbat_sense)
        self.vbat_r1_ohm = float(vbat_r1_ohm)
        self.vbat_r2_ohm = float(vbat_r2_ohm)
        self.vbat_adc_vref = float(vbat_adc_vref)
        self.vbat_low_threshold_v = float(vbat_low_threshold_v)
        self.vbat_hysteresis_v = max(0.0, float(vbat_hysteresis_v))
        self.vbat_lpf_alpha = _clamp(float(vbat_lpf_alpha), 0.01, 1.0)

        self.led_slow_blink_ms = max(1, int(led_slow_blink_ms))
        self.led_fast_blink_ms = max(1, int(led_fast_blink_ms))
        self.rx_line_max_len = max(16, int(rx_line_max_len))

    @classmethod
    def from_module(cls, mod):
        """Construct a MotorConfig from a `config.py` module."""
        return cls(
            driver_mode=getattr(mod, "DRIVER_MODE", DRIVER_L298N),
            pwm_freq_hz=getattr(mod, "PWM_FREQ_HZ", 20000),
            brake_on_stop=getattr(mod, "BRAKE_ON_STOP", False),
            left_motor_invert=getattr(mod, "LEFT_MOTOR_INVERT", False),
            right_motor_invert=getattr(mod, "RIGHT_MOTOR_INVERT", False),
            motor_max_rpm=getattr(mod, "MOTOR_MAX_RPM", 200.0),
            max_wheel_rad_s=getattr(mod, "MAX_WHEEL_RAD_S", None),
            pwm_min_duty=getattr(mod, "PWM_MIN_DUTY", 0.18),
            pwm_max_duty=getattr(mod, "PWM_MAX_DUTY", 1.00),
            zero_vel_eps=getattr(mod, "ZERO_VEL_EPS", 1e-3),
            control_loop_hz=getattr(mod, "CONTROL_LOOP_HZ", 50),
            watchdog_timeout_ms=getattr(mod, "WATCHDOG_TIMEOUT_MS", 500),
            max_wheel_accel_rad_s2=getattr(mod, "MAX_WHEEL_ACCEL_RAD_S2", 20.0),
            immediate_stop_on_zero_v=getattr(mod, "IMMEDIATE_STOP_ON_ZERO_V", True),
            has_encoders=getattr(mod, "HAS_ENCODERS", False),
            left_enc_invert=getattr(mod, "LEFT_ENC_INVERT", False),
            right_enc_invert=getattr(mod, "RIGHT_ENC_INVERT", False),
            encoder_counts_per_rev=getattr(mod, "ENCODER_COUNTS_PER_REV", 1320),
            pi_kp=getattr(mod, "PI_KP", 0.04),
            pi_ki=getattr(mod, "PI_KI", 0.15),
            pi_i_max=getattr(mod, "PI_I_MAX", 0.45),
            vel_lpf_alpha=getattr(mod, "VEL_LPF_ALPHA", 0.70),
            enable_vbat_sense=getattr(mod, "ENABLE_VBAT_SENSE", False),
            vbat_r1_ohm=getattr(mod, "VBAT_R1_OHM", 47000.0),
            vbat_r2_ohm=getattr(mod, "VBAT_R2_OHM", 10000.0),
            vbat_adc_vref=getattr(mod, "VBAT_ADC_VREF", 3.3),
            vbat_low_threshold_v=getattr(mod, "VBAT_LOW_THRESHOLD_V", 10.2),
            vbat_hysteresis_v=getattr(mod, "VBAT_HYSTERESIS_V", 0.3),
            vbat_lpf_alpha=getattr(mod, "VBAT_LPF_ALPHA", 0.10),
            led_slow_blink_ms=getattr(mod, "LED_SLOW_BLINK_MS", 500),
            led_fast_blink_ms=getattr(mod, "LED_FAST_BLINK_MS", 100),
            rx_line_max_len=getattr(mod, "RX_LINE_MAX_LEN", 128),
        )


class ChannelCommand:
    """Hardware-agnostic output command for one H-bridge motor channel.

    In L298N mode:
      - `en_duty`: 16-bit PWM duty (0..65535) applied to ENA / ENB
      - `in1`:     digital logic level (0 or 1) applied to IN1 / IN3
      - `in2`:     digital logic level (0 or 1) applied to IN2 / IN4

    In DUAL_PWM mode (Cytron MDD3A / DRV8871 / XY-160D):
      - `en_duty`: 65535 when channel enabled, 0 when coast/disabled (optional EN pin)
      - `in1`:     16-bit forward PWM duty (0..65535) applied to IN1 / IN3
      - `in2`:     16-bit reverse PWM duty (0..65535) applied to IN2 / IN4
    """

    __slots__ = ("mode", "en_duty", "in1", "in2")

    def __init__(self, mode, en_duty, in1, in2):
        self.mode = mode
        self.en_duty = int(en_duty)
        self.in1 = int(in1)
        self.in2 = int(in2)

    def __eq__(self, other):
        if not isinstance(other, ChannelCommand):
            return False
        return (
            self.mode == other.mode
            and self.en_duty == other.en_duty
            and self.in1 == other.in1
            and self.in2 == other.in2
        )

    def __repr__(self):
        return "ChannelCommand(mode={!r}, en_duty={}, in1={}, in2={})".format(
            self.mode, self.en_duty, self.in1, self.in2
        )


class QuadratureDecoder:
    """Glitch-free 4x quadrature state-machine decoder."""

    __slots__ = ("_state", "ticks")

    def __init__(self, init_a=0, init_b=0):
        self._state = ((1 if init_a else 0) << 1) | (1 if init_b else 0)
        self.ticks = 0

    def update(self, pin_a, pin_b):
        """Process a new (A, B) digital state and return the updated tick count."""
        curr = ((1 if pin_a else 0) << 1) | (1 if pin_b else 0)
        self.ticks += QUAD_TABLE[(self._state << 2) | curr]
        self._state = curr
        return self.ticks


class PIVelocityController:
    """Feedforward + PI wheel angular velocity controller with anti-windup."""

    __slots__ = (
        "max_wheel_rad_s",
        "kp",
        "ki",
        "i_max",
        "zero_vel_eps",
        "integrator",
        "_last_sign",
    )

    def __init__(
        self,
        max_wheel_rad_s,
        kp=0.04,
        ki=0.15,
        i_max=0.45,
        zero_vel_eps=1e-3,
    ):
        self.max_wheel_rad_s = float(max_wheel_rad_s)
        self.kp = float(kp)
        self.ki = float(ki)
        self.i_max = max(0.0, float(i_max))
        self.zero_vel_eps = max(0.0, float(zero_vel_eps))
        self.integrator = 0.0
        self._last_sign = 0

    def reset(self):
        """Clear integral state."""
        self.integrator = 0.0
        self._last_sign = 0

    def update(self, setpoint_rad_s, measured_rad_s, dt_s):
        """Return normalized motor effort in [-1.0, 1.0]."""
        if abs(setpoint_rad_s) <= self.zero_vel_eps:
            self.reset()
            return 0.0

        sign = 1 if setpoint_rad_s > 0.0 else -1
        if self._last_sign != 0 and sign != self._last_sign:
            self.integrator = 0.0
        self._last_sign = sign

        ff = _clamp(setpoint_rad_s / self.max_wheel_rad_s, -1.0, 1.0)
        err = setpoint_rad_s - measured_rad_s
        p_term = self.kp * err
        pre_out = ff + p_term + self.integrator

        if dt_s > 0.0 and self.ki > 0.0:
            # Conditional integration prevents windup when saturated.
            if not ((pre_out >= 1.0 and err > 0.0) or (pre_out <= -1.0 and err < 0.0)):
                self.integrator = _clamp(
                    self.integrator + self.ki * err * dt_s,
                    -self.i_max,
                    self.i_max,
                )

        return _clamp(ff + p_term + self.integrator, -1.0, 1.0)


def slew_limit(current, target, max_rate, dt_s):
    """Move `current` toward `target` by at most `max_rate * dt_s`."""
    if max_rate <= 0.0:
        return target
    if dt_s <= 0.0:
        return current
    max_delta = max_rate * dt_s
    diff = target - current
    if diff > max_delta:
        return current + max_delta
    if diff < -max_delta:
        return current - max_delta
    return target


def effort_to_duty_u16(effort, min_duty=0.18, max_duty=1.0, eps=1e-3):
    """Map normalized effort magnitude in [0, 1] to 16-bit PWM duty with deadband compensation."""
    mag = abs(effort)
    if mag <= eps:
        return 0
    mag = _clamp(mag, 0.0, 1.0)
    duty_frac = _clamp(min_duty + mag * (max_duty - min_duty), 0.0, 1.0)
    return int(round(duty_frac * MAX_DUTY_U16))


def map_channel_output(
    effort,
    driver_mode=DRIVER_L298N,
    min_duty=0.18,
    max_duty=1.0,
    invert=False,
    brake_on_stop=False,
    eps=1e-3,
):
    """Translate normalized effort in [-1.0, 1.0] into L298N or DUAL_PWM pin outputs."""
    mode = str(driver_mode).upper()
    if mode not in VALID_DRIVER_MODES:
        raise ValueError("Unsupported driver_mode {!r}".format(driver_mode))

    eff = -effort if invert else effort
    duty = effort_to_duty_u16(eff, min_duty=min_duty, max_duty=max_duty, eps=eps)

    if duty == 0:
        if brake_on_stop:
            if mode == DRIVER_L298N:
                return ChannelCommand(mode, MAX_DUTY_U16, 1, 1)
            return ChannelCommand(mode, MAX_DUTY_U16, MAX_DUTY_U16, MAX_DUTY_U16)
        return ChannelCommand(mode, 0, 0, 0)

    if eff > 0.0:
        if mode == DRIVER_L298N:
            return ChannelCommand(mode, duty, 1, 0)
        return ChannelCommand(mode, MAX_DUTY_U16, duty, 0)

    # Reverse (eff < 0.0)
    if mode == DRIVER_L298N:
        return ChannelCommand(mode, duty, 0, 1)
    return ChannelCommand(mode, MAX_DUTY_U16, 0, duty)


def adc_u16_to_volts(raw_u16, vref=3.3, r1_ohm=47000.0, r2_ohm=10000.0):
    """Convert RP2040 16-bit ADC reading through an R1/R2 divider to battery voltage (V)."""
    clamped = _clamp(float(raw_u16), 0.0, float(MAX_DUTY_U16))
    adc_volts = (clamped / float(MAX_DUTY_U16)) * float(vref)
    scale = (float(r1_ohm) + float(r2_ohm)) / float(r2_ohm)
    return adc_volts * scale


def parse_command(line):
    """Parse one ASCII command line into `(cmd_type, payload)`.

    Returns one of:
      ("EMPTY", None)
      ("PING", None)
      ("STOP", None)
      ("STATUS", None)
      ("VEL", (left_rad_s, right_rad_s))
      ("INVALID", stripped_line)
    """
    if line is None:
        return ("EMPTY", None)
    text = line.strip()
    if not text:
        return ("EMPTY", None)

    parts = text.split()
    cmd = parts[0].upper()

    if cmd == "V":
        if len(parts) != 3:
            return ("INVALID", text)
        try:
            wl = float(parts[1])
            wr = float(parts[2])
        except ValueError:
            return ("INVALID", text)
        if not (_is_finite(wl) and _is_finite(wr)):
            return ("INVALID", text)
        return ("VEL", (wl, wr))

    if cmd == "STOP" and len(parts) == 1:
        return ("STOP", None)

    if cmd == "PING" and len(parts) == 1:
        return ("PING", None)

    if cmd == "S" and len(parts) == 1:
        return ("STATUS", None)

    return ("INVALID", text)


class LineAssembler:
    """Incrementally assembles newline-delimited ASCII lines with overflow protection."""

    __slots__ = ("max_len", "_buf", "_overflow")

    def __init__(self, max_len=128):
        self.max_len = max(16, int(max_len))
        self._buf = []
        self._overflow = False

    def feed(self, text):
        """Feed one or more characters and return a list of completed lines."""
        lines = []
        for ch in text:
            if ch == "\n" or ch == "\r":
                if self._overflow:
                    self._overflow = False
                    self._buf = []
                elif self._buf:
                    lines.append("".join(self._buf))
                    self._buf = []
            else:
                if self._overflow:
                    continue
                if len(self._buf) >= self.max_len:
                    self._overflow = True
                    self._buf = []
                else:
                    self._buf.append(ch)
        return lines


class MotorController:
    """Complete Kerfus Mini v3 differential-drive motor controller state machine."""

    def __init__(self, cfg=None):
        self.cfg = cfg if cfg is not None else MotorConfig()

        # Velocity targets and slew-rate-limited setpoints (rad/s)
        self.target_left = 0.0
        self.target_right = 0.0
        self.ramped_left = 0.0
        self.ramped_right = 0.0

        # Measured (or open-loop integrated) wheel positions (rad) & speeds (rad/s)
        self.left_pos_rad = 0.0
        self.right_pos_rad = 0.0
        self.meas_left_vel = 0.0
        self.meas_right_vel = 0.0
        self._prev_enc_left_rad = None
        self._prev_enc_right_rad = None
        self._rad_per_count = (2.0 * math.pi) / float(self.cfg.encoder_counts_per_rev)

        # Normalized efforts [-1, 1] and last hardware outputs
        self.left_effort = 0.0
        self.right_effort = 0.0
        self.last_left_cmd = ChannelCommand(self.cfg.driver_mode, 0, 0, 0)
        self.last_right_cmd = ChannelCommand(self.cfg.driver_mode, 0, 0, 0)

        # Closed-loop PI velocity controllers (used when HAS_ENCODERS=True)
        self.left_pi = PIVelocityController(
            max_wheel_rad_s=self.cfg.max_wheel_rad_s,
            kp=self.cfg.pi_kp,
            ki=self.cfg.pi_ki,
            i_max=self.cfg.pi_i_max,
            zero_vel_eps=self.cfg.zero_vel_eps,
        )
        self.right_pi = PIVelocityController(
            max_wheel_rad_s=self.cfg.max_wheel_rad_s,
            kp=self.cfg.pi_kp,
            ki=self.cfg.pi_ki,
            i_max=self.cfg.pi_i_max,
            zero_vel_eps=self.cfg.zero_vel_eps,
        )

        # Timing, safety watchdog, and stop notification flag
        self.last_cmd_ms = None
        self.last_step_ms = None
        self.motion_active = False
        self.watchdog_triggered = False
        self.immediate_stop_requested = False

        # Optional battery voltage monitor state
        self.vbat_volts = None
        self.low_battery = False

    def immediate_stop(self, clear_watchdog=True):
        """Immediately halt both motors, zeroing targets, slew ramp, and PI state."""
        self.target_left = 0.0
        self.target_right = 0.0
        self.ramped_left = 0.0
        self.ramped_right = 0.0
        self.left_effort = 0.0
        self.right_effort = 0.0
        self.left_pi.reset()
        self.right_pi.reset()
        self.motion_active = False
        if clear_watchdog:
            self.watchdog_triggered = False
        self.last_left_cmd = map_channel_output(
            0.0,
            driver_mode=self.cfg.driver_mode,
            min_duty=self.cfg.pwm_min_duty,
            max_duty=self.cfg.pwm_max_duty,
            invert=self.cfg.left_motor_invert,
            brake_on_stop=self.cfg.brake_on_stop,
            eps=self.cfg.zero_vel_eps,
        )
        self.last_right_cmd = map_channel_output(
            0.0,
            driver_mode=self.cfg.driver_mode,
            min_duty=self.cfg.pwm_min_duty,
            max_duty=self.cfg.pwm_max_duty,
            invert=self.cfg.right_motor_invert,
            brake_on_stop=self.cfg.brake_on_stop,
            eps=self.cfg.zero_vel_eps,
        )
        self.immediate_stop_requested = True

    def handle_line(self, line, now_ms):
        """Process one incoming ASCII command line and return an optional reply string."""
        self.immediate_stop_requested = False
        cmd_type, payload = parse_command(line)

        if cmd_type == "VEL":
            wl, wr = payload
            max_w = self.cfg.max_wheel_rad_s
            wl = _clamp(wl, -max_w, max_w)
            wr = _clamp(wr, -max_w, max_w)
            self.last_cmd_ms = now_ms
            self.watchdog_triggered = False

            eps = self.cfg.zero_vel_eps
            if abs(wl) <= eps and abs(wr) <= eps:
                self.target_left = 0.0
                self.target_right = 0.0
                self.motion_active = False
                if self.cfg.immediate_stop_on_zero_v:
                    self.immediate_stop(clear_watchdog=True)
            else:
                self.target_left = wl
                self.target_right = wr
                self.motion_active = True
            return None

        if cmd_type == "STOP":
            self.last_cmd_ms = now_ms
            self.immediate_stop(clear_watchdog=True)
            return None

        if cmd_type == "PING":
            return "PONG\n"

        if cmd_type == "STATUS":
            return self.format_status_line()

        # EMPTY and INVALID lines are silently ignored so the E stream stays clean.
        return None

    def update_battery_volts(self, volts):
        """Update smoothed battery voltage (V) and low-battery fault flag."""
        if not _is_finite(volts):
            return
        if self.vbat_volts is None:
            self.vbat_volts = float(volts)
        else:
            alpha = self.cfg.vbat_lpf_alpha
            self.vbat_volts = (1.0 - alpha) * self.vbat_volts + alpha * float(volts)

        if self.cfg.enable_vbat_sense:
            if not self.low_battery and self.vbat_volts < self.cfg.vbat_low_threshold_v:
                self.low_battery = True
            elif self.low_battery and self.vbat_volts >= (
                self.cfg.vbat_low_threshold_v + self.cfg.vbat_hysteresis_v
            ):
                self.low_battery = False

    def update_battery_raw(self, raw_u16):
        """Convert raw RP2040 ADC u16 sample via divider constants and update battery state."""
        volts = adc_u16_to_volts(
            raw_u16,
            vref=self.cfg.vbat_adc_vref,
            r1_ohm=self.cfg.vbat_r1_ohm,
            r2_ohm=self.cfg.vbat_r2_ohm,
        )
        self.update_battery_volts(volts)
        return self.vbat_volts

    def step(self, now_ms, left_ticks=None, right_ticks=None):
        """Advance control loop by one tick and return `(left_cmd, right_cmd)`."""
        if self.last_step_ms is None:
            dt_s = 0.0
        else:
            dt_ms = _ticks_diff(now_ms, self.last_step_ms)
            if dt_ms < 0:
                dt_ms = 0
            # Cap dt to protect integrators if the loop was paused during REPL/debug.
            dt_s = min(dt_ms * 0.001, 0.20)
        self.last_step_ms = now_ms

        # --- Watchdog Check ---
        if (
            self.motion_active
            and self.last_cmd_ms is not None
            and _ticks_diff(now_ms, self.last_cmd_ms) > self.cfg.watchdog_timeout_ms
        ):
            self.immediate_stop(clear_watchdog=False)
            self.watchdog_triggered = True

        # --- Encoder Feedback (if enabled) ---
        using_hw_enc = (
            self.cfg.has_encoders
            and left_ticks is not None
            and right_ticks is not None
        )
        if using_hw_enc:
            l_counts = -left_ticks if self.cfg.left_enc_invert else left_ticks
            r_counts = -right_ticks if self.cfg.right_enc_invert else right_ticks
            l_rad = l_counts * self._rad_per_count
            r_rad = r_counts * self._rad_per_count

            if self._prev_enc_left_rad is None or dt_s <= 0.0:
                inst_l_vel = 0.0
                inst_r_vel = 0.0
            else:
                inst_l_vel = (l_rad - self._prev_enc_left_rad) / dt_s
                inst_r_vel = (r_rad - self._prev_enc_right_rad) / dt_s

            alpha = self.cfg.vel_lpf_alpha
            self.meas_left_vel = (1.0 - alpha) * self.meas_left_vel + alpha * inst_l_vel
            self.meas_right_vel = (1.0 - alpha) * self.meas_right_vel + alpha * inst_r_vel
            self._prev_enc_left_rad = l_rad
            self._prev_enc_right_rad = r_rad
            self.left_pos_rad = l_rad
            self.right_pos_rad = r_rad

        # --- Slew-Rate / Acceleration Limiter ---
        max_accel = self.cfg.max_wheel_accel_rad_s2
        self.ramped_left = slew_limit(self.ramped_left, self.target_left, max_accel, dt_s)
        self.ramped_right = slew_limit(self.ramped_right, self.target_right, max_accel, dt_s)

        eps = self.cfg.zero_vel_eps
        if abs(self.ramped_left) <= eps and abs(self.target_left) <= eps:
            self.ramped_left = 0.0
        if abs(self.ramped_right) <= eps and abs(self.target_right) <= eps:
            self.ramped_right = 0.0

        # --- Open-Loop Odometry Integration (when HAS_ENCODERS=False) ---
        if not using_hw_enc:
            self.left_pos_rad += self.ramped_left * dt_s
            self.right_pos_rad += self.ramped_right * dt_s
            self.meas_left_vel = self.ramped_left
            self.meas_right_vel = self.ramped_right

        # --- Velocity Effort Calculation ---
        if using_hw_enc:
            self.left_effort = self.left_pi.update(
                self.ramped_left, self.meas_left_vel, dt_s
            )
            self.right_effort = self.right_pi.update(
                self.ramped_right, self.meas_right_vel, dt_s
            )
        else:
            max_w = self.cfg.max_wheel_rad_s
            self.left_effort = _clamp(self.ramped_left / max_w, -1.0, 1.0)
            self.right_effort = _clamp(self.ramped_right / max_w, -1.0, 1.0)

        # --- H-Bridge Channel Mapping ---
        self.last_left_cmd = map_channel_output(
            self.left_effort,
            driver_mode=self.cfg.driver_mode,
            min_duty=self.cfg.pwm_min_duty,
            max_duty=self.cfg.pwm_max_duty,
            invert=self.cfg.left_motor_invert,
            brake_on_stop=self.cfg.brake_on_stop,
            eps=eps,
        )
        self.last_right_cmd = map_channel_output(
            self.right_effort,
            driver_mode=self.cfg.driver_mode,
            min_duty=self.cfg.pwm_min_duty,
            max_duty=self.cfg.pwm_max_duty,
            invert=self.cfg.right_motor_invert,
            brake_on_stop=self.cfg.brake_on_stop,
            eps=eps,
        )
        return (self.last_left_cmd, self.last_right_cmd)

    def format_encoder_line(self):
        """Format the exact ROS 2 `serial_diff_drive.py` encoder telemetry frame."""
        return "E {:.4f} {:.4f}\n".format(
            _clean_zero(self.left_pos_rad),
            _clean_zero(self.right_pos_rad),
        )

    def format_status_line(self):
        """Format diagnostic comment line returned ONLY on explicit `S` query."""
        if self.vbat_volts is not None:
            vbat_str = "{:.2f}".format(self.vbat_volts)
        else:
            vbat_str = "NA"
        return "# VBAT {} drv={} enc={} wd={} lb={}\n".format(
            vbat_str,
            self.cfg.driver_mode,
            1 if self.cfg.has_encoders else 0,
            1 if self.watchdog_triggered else 0,
            1 if self.low_battery else 0,
        )

    def led_mode(self):
        """Return onboard LED indication mode: FAST_BLINK, SOLID, or SLOW_BLINK."""
        if self.watchdog_triggered or self.low_battery:
            return LED_MODE_FAST_BLINK
        eps = self.cfg.zero_vel_eps
        if (
            abs(self.ramped_left) > eps
            or abs(self.ramped_right) > eps
            or abs(self.target_left) > eps
            or abs(self.target_right) > eps
        ):
            return LED_MODE_SOLID
        return LED_MODE_SLOW_BLINK

    def led_state(self, now_ms):
        """Return boolean ON/OFF state for the onboard LED at `now_ms`."""
        mode = self.led_mode()
        if mode == LED_MODE_SOLID:
            return True
        if mode == LED_MODE_FAST_BLINK:
            half_period = self.cfg.led_fast_blink_ms
        else:
            half_period = self.cfg.led_slow_blink_ms
        return ((int(now_ms) // half_period) % 2) == 0
