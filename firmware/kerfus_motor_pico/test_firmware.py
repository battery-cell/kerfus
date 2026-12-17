"""Unit tests for the Kerfus Mini v3 Raspberry Pi Pico motor controller firmware.

Run with:
  pytest /home/lemon/freecadprojects/kerfus/firmware/kerfus_motor_pico/test_firmware.py
"""

import math
import os
import sys
import types

import pytest

FIRMWARE_DIR = os.path.dirname(os.path.abspath(__file__))
if FIRMWARE_DIR not in sys.path:
    sys.path.insert(0, FIRMWARE_DIR)

import config
from motor_core import (
    DRIVER_DUAL_PWM,
    DRIVER_L298N,
    LED_MODE_FAST_BLINK,
    LED_MODE_SLOW_BLINK,
    LED_MODE_SOLID,
    MAX_DUTY_U16,
    ChannelCommand,
    LineAssembler,
    MotorConfig,
    MotorController,
    PIVelocityController,
    QuadratureDecoder,
    adc_u16_to_volts,
    effort_to_duty_u16,
    map_channel_output,
    parse_command,
    slew_limit,
)


# =============================================================================
# 1. Config & Pinout Verification
# =============================================================================


def test_default_config_specs_and_pinout_non_conflicting():
    assert config.DRIVER_MODE == DRIVER_L298N
    assert config.PWM_FREQ_HZ == 20000
    assert config.CONTROL_LOOP_HZ == 50
    assert config.LOOP_PERIOD_MS == 20
    assert config.WATCHDOG_TIMEOUT_MS == 500
    assert config.MOTOR_MAX_RPM == 200.0
    assert config.MAX_WHEEL_RAD_S == pytest.approx(200.0 * 2.0 * math.pi / 60.0, rel=1e-6)
    assert config.MAX_WHEEL_RAD_S == pytest.approx(20.943951, abs=1e-5)

    # Verify exact default GPIO pinout
    assert (config.PIN_LEFT_EN, config.PIN_LEFT_IN1, config.PIN_LEFT_IN2) == (2, 3, 4)
    assert (config.PIN_RIGHT_EN, config.PIN_RIGHT_IN1, config.PIN_RIGHT_IN2) == (5, 6, 7)
    assert (config.PIN_LEFT_ENC_A, config.PIN_LEFT_ENC_B) == (10, 11)
    assert (config.PIN_RIGHT_ENC_A, config.PIN_RIGHT_ENC_B) == (12, 13)
    assert config.PIN_VBAT_ADC == 26
    assert config.PIN_LED == 25

    all_pins = [
        config.PIN_LEFT_EN,
        config.PIN_LEFT_IN1,
        config.PIN_LEFT_IN2,
        config.PIN_RIGHT_EN,
        config.PIN_RIGHT_IN1,
        config.PIN_RIGHT_IN2,
        config.PIN_LEFT_ENC_A,
        config.PIN_LEFT_ENC_B,
        config.PIN_RIGHT_ENC_A,
        config.PIN_RIGHT_ENC_B,
        config.PIN_VBAT_ADC,
        config.PIN_LED,
    ]
    assert len(all_pins) == len(set(all_pins)), "Duplicate GP pin assignment detected!"

    cfg = MotorConfig.from_module(config)
    assert cfg.driver_mode == DRIVER_L298N
    assert cfg.max_wheel_rad_s == pytest.approx(config.MAX_WHEEL_RAD_S)


def test_invalid_driver_mode_raises():
    with pytest.raises(ValueError):
        MotorConfig(driver_mode="UNKNOWN_DRIVER")


# =============================================================================
# 2. Serial Protocol Parsing & Line Framing
# =============================================================================


@pytest.mark.parametrize(
    "raw,expected_type,expected_payload",
    [
        ("V 1.500 -2.250\n", "VEL", (1.5, -2.25)),
        ("V 0 0", "VEL", (0.0, 0.0)),
        ("  v   +3.5   -4.25 \r\n", "VEL", (3.5, -4.25)),
        ("STOP\n", "STOP", None),
        ("stop", "STOP", None),
        ("PING\n", "PING", None),
        ("S\n", "STATUS", None),
        ("", "EMPTY", None),
        ("   \r\n", "EMPTY", None),
        ("V 1.0", "INVALID", "V 1.0"),
        ("V 1.0 2.0 3.0", "INVALID", "V 1.0 2.0 3.0"),
        ("V abc 1.0", "INVALID", "V abc 1.0"),
        ("V nan 0.0", "INVALID", "V nan 0.0"),
        ("V inf -inf", "INVALID", "V inf -inf"),
        ("STOP NOW", "INVALID", "STOP NOW"),
        ("PING 123", "INVALID", "PING 123"),
        ("GARBAGE", "INVALID", "GARBAGE"),
    ],
)
def test_parse_command(raw, expected_type, expected_payload):
    cmd_type, payload = parse_command(raw)
    assert cmd_type == expected_type
    if expected_type == "VEL":
        assert payload[0] == pytest.approx(expected_payload[0])
        assert payload[1] == pytest.approx(expected_payload[1])
    else:
        assert payload == expected_payload


def test_line_assembler_chunks_and_overflow():
    asm = LineAssembler(max_len=32)
    assert asm.feed("V 1.") == []
    assert asm.feed("25 -3.50\r\nPI") == ["V 1.25 -3.50"]
    assert asm.feed("NG\nSTOP\n") == ["PING", "STOP"]

    # Oversized line without newline must be discarded completely, including tail
    assert asm.feed("X" * 40 + "STOP\n") == []
    # Next normal line works cleanly
    assert asm.feed("PING\n") == ["PING"]


def test_ping_and_status_replies_do_not_corrupt_encoder_stream():
    cfg = MotorConfig.from_module(config)
    ctrl = MotorController(cfg)

    assert ctrl.handle_line("PING\n", now_ms=0) == "PONG\n"
    status = ctrl.handle_line("S\n", now_ms=10)
    assert status is not None
    assert status.startswith("# VBAT ")
    assert not status.startswith("E ")
    assert status.endswith("\n")

    # Malformed lines return None and never alter target or emit noise
    assert ctrl.handle_line("V nan 1.0\n", now_ms=20) is None
    assert ctrl.target_left == 0.0
    assert ctrl.target_right == 0.0


# =============================================================================
# 3. Watchdog Timeout & Safety Stop
# =============================================================================


def test_watchdog_stops_motors_after_500ms_and_recovers():
    cfg = MotorConfig(watchdog_timeout_ms=500, max_wheel_accel_rad_s2=100.0)
    ctrl = MotorController(cfg)

    # Boot idle: no watchdog fault
    l_cmd, r_cmd = ctrl.step(0)
    assert l_cmd == ChannelCommand(DRIVER_L298N, 0, 0, 0)
    assert not ctrl.watchdog_triggered
    assert ctrl.led_mode() == LED_MODE_SLOW_BLINK

    # Start driving at t=100 ms
    ctrl.handle_line("V 10.0 10.0\n", now_ms=100)
    for t in range(120, 601, 20):
        l_cmd, r_cmd = ctrl.step(t)
    # At t=600 ms (elapsed == 500 ms): still within timeout
    assert not ctrl.watchdog_triggered
    assert l_cmd.en_duty > 0
    assert r_cmd.en_duty > 0
    assert ctrl.led_mode() == LED_MODE_SOLID

    # At t=620 ms (elapsed == 520 ms > 500 ms): watchdog MUST trigger!
    l_cmd, r_cmd = ctrl.step(620)
    assert ctrl.watchdog_triggered
    assert ctrl.target_left == 0.0 and ctrl.target_right == 0.0
    assert ctrl.ramped_left == 0.0 and ctrl.ramped_right == 0.0
    assert l_cmd == ChannelCommand(DRIVER_L298N, 0, 0, 0)
    assert r_cmd == ChannelCommand(DRIVER_L298N, 0, 0, 0)
    assert ctrl.led_mode() == LED_MODE_FAST_BLINK

    # Sending valid V command clears watchdog and resumes driving
    ctrl.handle_line("V 5.0 5.0\n", now_ms=700)
    assert not ctrl.watchdog_triggered
    l_cmd, r_cmd = ctrl.step(720)
    assert l_cmd.en_duty > 0
    assert ctrl.led_mode() == LED_MODE_SOLID


def test_watchdog_fed_continuously_never_triggers():
    cfg = MotorConfig(watchdog_timeout_ms=500)
    ctrl = MotorController(cfg)
    ctrl.step(0)
    for t in range(20, 2000, 20):
        if t % 200 == 0:
            ctrl.handle_line("V 6.0 6.0\n", now_ms=t)
        l_cmd, r_cmd = ctrl.step(t)
        assert not ctrl.watchdog_triggered
    assert l_cmd.en_duty > 0 and r_cmd.en_duty > 0


def test_intentional_stop_does_not_false_trigger_watchdog():
    cfg = MotorConfig(watchdog_timeout_ms=500)
    ctrl = MotorController(cfg)
    ctrl.step(0)
    ctrl.handle_line("V 8.0 8.0\n", now_ms=20)
    ctrl.step(40)
    ctrl.handle_line("STOP\n", now_ms=60)
    assert ctrl.immediate_stop_requested

    # Silence for 2 seconds after intentional STOP -> stays idle/safe, no fault
    for t in range(80, 2000, 20):
        l_cmd, r_cmd = ctrl.step(t)
        assert l_cmd.en_duty == 0 and r_cmd.en_duty == 0
        assert not ctrl.watchdog_triggered
    assert ctrl.led_mode() == LED_MODE_SLOW_BLINK


# =============================================================================
# 4. Slew-Rate / Acceleration Limiter & Immediate Stops
# =============================================================================


def test_slew_limit_helper():
    assert slew_limit(0.0, 10.0, 20.0, 0.02) == pytest.approx(0.4)
    assert slew_limit(0.4, 10.0, 20.0, 0.02) == pytest.approx(0.8)
    assert slew_limit(9.9, 10.0, 20.0, 0.02) == pytest.approx(10.0)
    assert slew_limit(5.0, -5.0, 20.0, 0.02) == pytest.approx(4.6)
    assert slew_limit(0.0, 10.0, 0.0, 0.02) == pytest.approx(10.0)


def test_slew_rate_ramping_and_reversal():
    cfg = MotorConfig(max_wheel_accel_rad_s2=20.0, watchdog_timeout_ms=5000)
    ctrl = MotorController(cfg)
    ctrl.step(0)

    # Command full speed (exceeds max -> clamped to MAX_WHEEL_RAD_S)
    ctrl.handle_line("V 999.0 -999.0\n", now_ms=0)
    assert ctrl.target_left == pytest.approx(cfg.max_wheel_rad_s)
    assert ctrl.target_right == pytest.approx(-cfg.max_wheel_rad_s)

    prev_l, prev_r = 0.0, 0.0
    for step_idx in range(1, 30):
        t = step_idx * 20
        ctrl.step(t)
        dl = ctrl.ramped_left - prev_l
        dr = ctrl.ramped_right - prev_r
        assert dl == pytest.approx(20.0 * 0.02, abs=1e-6)
        assert dr == pytest.approx(-20.0 * 0.02, abs=1e-6)
        prev_l, prev_r = ctrl.ramped_left, ctrl.ramped_right

    # Reverse direction smoothly through zero
    ctrl.handle_line("V -5.0 5.0\n", now_ms=580)
    crossed_zero = False
    for step_idx in range(30, 100):
        t = step_idx * 20
        before = ctrl.ramped_left
        ctrl.step(t)
        assert abs(ctrl.ramped_left - before) <= 20.0 * 0.02 + 1e-6
        if before > 0.0 and ctrl.ramped_left <= 0.0:
            crossed_zero = True
    assert crossed_zero
    assert ctrl.ramped_left == pytest.approx(-5.0)
    assert ctrl.ramped_right == pytest.approx(5.0)


def test_v_zero_immediate_vs_ramped_stop():
    # Default: V 0 0 stops immediately
    ctrl_imm = MotorController(MotorConfig(max_wheel_accel_rad_s2=20.0, immediate_stop_on_zero_v=True))
    ctrl_imm.step(0)
    ctrl_imm.handle_line("V 10.0 10.0\n", now_ms=0)
    for t in range(20, 220, 20):
        ctrl_imm.step(t)
    assert ctrl_imm.ramped_left > 3.0

    ctrl_imm.handle_line("V 0 0\n", now_ms=200)
    assert ctrl_imm.immediate_stop_requested
    assert ctrl_imm.ramped_left == 0.0 and ctrl_imm.ramped_right == 0.0
    l_cmd, r_cmd = ctrl_imm.step(220)
    assert l_cmd.en_duty == 0 and r_cmd.en_duty == 0

    # Optional smooth ramp on V 0 0, while STOP still hard-stops
    ctrl_ramp = MotorController(MotorConfig(max_wheel_accel_rad_s2=20.0, immediate_stop_on_zero_v=False))
    ctrl_ramp.step(0)
    ctrl_ramp.handle_line("V 10.0 10.0\n", now_ms=0)
    for t in range(20, 220, 20):
        ctrl_ramp.step(t)
    speed_before = ctrl_ramp.ramped_left
    ctrl_ramp.handle_line("V 0 0\n", now_ms=200)
    ctrl_ramp.step(220)
    assert ctrl_ramp.ramped_left == pytest.approx(speed_before - 0.4, abs=1e-6)
    ctrl_ramp.handle_line("STOP\n", now_ms=240)
    assert ctrl_ramp.ramped_left == 0.0


# =============================================================================
# 5. Direction, Deadband & PWM Mapping (L298N and DUAL_PWM)
# =============================================================================


def test_deadband_duty_mapping():
    assert effort_to_duty_u16(0.0, min_duty=0.18, max_duty=1.0) == 0
    assert effort_to_duty_u16(0.0005, min_duty=0.18, max_duty=1.0, eps=1e-3) == 0

    tiny = effort_to_duty_u16(0.01, min_duty=0.18, max_duty=1.0)
    mid = effort_to_duty_u16(0.5, min_duty=0.18, max_duty=1.0)
    full = effort_to_duty_u16(1.0, min_duty=0.18, max_duty=1.0)
    assert tiny >= int(0.18 * MAX_DUTY_U16)
    assert tiny < mid < full
    assert full == MAX_DUTY_U16
    assert effort_to_duty_u16(-0.5, min_duty=0.18, max_duty=1.0) == mid


def test_l298n_channel_mapping_forward_reverse_stop_brake_invert():
    # Forward
    fwd = map_channel_output(0.5, driver_mode=DRIVER_L298N, min_duty=0.18, max_duty=1.0)
    assert fwd.mode == DRIVER_L298N
    assert (fwd.in1, fwd.in2) == (1, 0)
    assert fwd.en_duty == effort_to_duty_u16(0.5, 0.18, 1.0)

    # Reverse
    rev = map_channel_output(-0.5, driver_mode=DRIVER_L298N, min_duty=0.18, max_duty=1.0)
    assert (rev.in1, rev.in2) == (0, 1)
    assert rev.en_duty == fwd.en_duty

    # Inverted forward -> acts like reverse
    inv = map_channel_output(0.5, driver_mode=DRIVER_L298N, min_duty=0.18, max_duty=1.0, invert=True)
    assert (inv.in1, inv.in2) == (0, 1)
    assert inv.en_duty == fwd.en_duty

    # Coast stop
    coast = map_channel_output(0.0, driver_mode=DRIVER_L298N, brake_on_stop=False)
    assert coast == ChannelCommand(DRIVER_L298N, 0, 0, 0)

    # Active brake stop
    brake = map_channel_output(0.0, driver_mode=DRIVER_L298N, brake_on_stop=True)
    assert brake == ChannelCommand(DRIVER_L298N, MAX_DUTY_U16, 1, 1)


def test_dual_pwm_channel_mapping_forward_reverse_stop_brake_invert():
    # Forward: PWM on IN1, 0 on IN2, EN active
    fwd = map_channel_output(0.5, driver_mode=DRIVER_DUAL_PWM, min_duty=0.18, max_duty=1.0)
    assert fwd.mode == DRIVER_DUAL_PWM
    assert fwd.en_duty == MAX_DUTY_U16
    assert fwd.in1 == effort_to_duty_u16(0.5, 0.18, 1.0)
    assert fwd.in2 == 0

    # Reverse: 0 on IN1, PWM on IN2, EN active
    rev = map_channel_output(-0.5, driver_mode=DRIVER_DUAL_PWM, min_duty=0.18, max_duty=1.0)
    assert rev.en_duty == MAX_DUTY_U16
    assert rev.in1 == 0
    assert rev.in2 == fwd.in1

    # Inverted forward -> PWM on IN2
    inv = map_channel_output(0.5, driver_mode=DRIVER_DUAL_PWM, min_duty=0.18, max_duty=1.0, invert=True)
    assert inv.in1 == 0 and inv.in2 == fwd.in1

    # Coast stop
    coast = map_channel_output(0.0, driver_mode=DRIVER_DUAL_PWM, brake_on_stop=False)
    assert coast == ChannelCommand(DRIVER_DUAL_PWM, 0, 0, 0)

    # Active brake stop
    brake = map_channel_output(0.0, driver_mode=DRIVER_DUAL_PWM, brake_on_stop=True)
    assert brake == ChannelCommand(DRIVER_DUAL_PWM, MAX_DUTY_U16, MAX_DUTY_U16, MAX_DUTY_U16)


# =============================================================================
# 6. Open-Loop Integration, Quadrature Decoding & Closed-Loop PI Control
# =============================================================================


def test_open_loop_encoder_integration():
    # No slew delay (max_accel=0) makes exact analytical check trivial
    cfg = MotorConfig(has_encoders=False, max_wheel_accel_rad_s2=0.0, watchdog_timeout_ms=5000)
    ctrl = MotorController(cfg)
    ctrl.step(0)
    ctrl.handle_line("V 4.0 -2.0\n", now_ms=0)

    # Step 50 times at 20 ms = 1.0 s total
    for i in range(1, 51):
        ctrl.step(i * 20)

    assert ctrl.left_pos_rad == pytest.approx(4.0, abs=1e-6)
    assert ctrl.right_pos_rad == pytest.approx(-2.0, abs=1e-6)
    assert ctrl.format_encoder_line() == "E 4.0000 -2.0000\n"


def test_quadrature_decoder_forward_reverse_and_bounce():
    dec = QuadratureDecoder(0, 0)
    # 2 full forward cycles (A leads B): 00 -> 10 -> 11 -> 01 -> 00
    fwd_seq = [(1, 0), (1, 1), (0, 1), (0, 0)]
    for _ in range(2):
        for a, b in fwd_seq:
            dec.update(a, b)
    assert dec.ticks == 8

    # Contact bounce on A (00 -> 10 -> 00 -> 10 -> 00) nets zero
    for a, b in [(1, 0), (0, 0), (1, 0), (0, 0)]:
        dec.update(a, b)
    assert dec.ticks == 8

    # Invalid double-edge jump (00 -> 11) is ignored (0 delta)
    dec.update(1, 1)
    assert dec.ticks == 8

    # Reverse cycle from 11: 11 -> 10 -> 00 -> 01 -> 11 (-4 ticks)
    for a, b in [(1, 0), (0, 0), (0, 1), (1, 1)]:
        dec.update(a, b)
    assert dec.ticks == 4


def test_closed_loop_pi_tracks_load_and_resets_on_stop():
    cpr = 1320
    cfg = MotorConfig(
        has_encoders=True,
        encoder_counts_per_rev=cpr,
        max_wheel_accel_rad_s2=0.0,  # instant setpoint for clean PI check
        vel_lpf_alpha=1.0,
        pi_kp=0.04,
        pi_ki=0.20,
        pi_i_max=0.45,
        watchdog_timeout_ms=5000,
    )
    ctrl = MotorController(cfg)
    ctrl.step(0, left_ticks=0, right_ticks=0)
    ctrl.handle_line("V 10.0 10.0\n", now_ms=0)

    # Simulate heavy load: actual wheel only rotates at 5.0 rad/s (half setpoint)
    left_ticks_f = 0.0
    right_ticks_f = 0.0
    ff_only = 10.0 / cfg.max_wheel_rad_s
    efforts = []
    for i in range(1, 26):
        dt = 0.02
        left_ticks_f += 5.0 * dt * (cpr / (2.0 * math.pi))
        right_ticks_f += 10.0 * dt * (cpr / (2.0 * math.pi))
        ctrl.step(i * 20, left_ticks=int(round(left_ticks_f)), right_ticks=int(round(right_ticks_f)))
        efforts.append(ctrl.left_effort)

    # Left wheel (lagging at 5 rad/s vs 10 rad/s target) gets boosted above feedforward
    assert efforts[-1] > ff_only + 0.15
    assert efforts[-1] > efforts[0]
    # Right wheel (right on target at 10 rad/s) stays close to pure feedforward
    assert ctrl.right_effort == pytest.approx(ff_only, abs=0.03)
    # Encoder position reported in E line reflects actual ticks, not commanded speed
    assert ctrl.left_pos_rad == pytest.approx(5.0 * 0.5, abs=0.02)
    assert ctrl.right_pos_rad == pytest.approx(10.0 * 0.5, abs=0.02)

    # STOP resets PI integrators immediately
    ctrl.handle_line("STOP\n", now_ms=520)
    assert ctrl.left_pi.integrator == 0.0
    assert ctrl.right_pi.integrator == 0.0


def test_pi_anti_windup_clamp():
    pi = PIVelocityController(max_wheel_rad_s=20.0, kp=0.05, ki=1.0, i_max=0.4)
    # Stalled wheel at max setpoint for 10 seconds should NOT wind up unbounded
    for _ in range(500):
        out = pi.update(20.0, 0.0, 0.02)
    assert out == pytest.approx(1.0)
    assert abs(pi.integrator) <= 0.4 + 1e-9


# =============================================================================
# 7. Battery Voltage Sense & Onboard LED Modes
# =============================================================================


def test_battery_voltage_divider_and_low_battery_led():
    # 47k / 10k divider -> scale = 5.7
    # At 12.6V, Vadc = 12.6 / 5.7 = 2.2105V -> raw_u16 = (2.2105 / 3.3) * 65535
    raw_12v6 = int(round((12.6 / 5.7) / 3.3 * MAX_DUTY_U16))
    assert adc_u16_to_volts(raw_12v6, vref=3.3, r1_ohm=47000.0, r2_ohm=10000.0) == pytest.approx(
        12.6, abs=0.02
    )

    cfg = MotorConfig(
        enable_vbat_sense=True,
        vbat_low_threshold_v=10.2,
        vbat_hysteresis_v=0.3,
        vbat_lpf_alpha=1.0,
    )
    ctrl = MotorController(cfg)
    ctrl.update_battery_raw(raw_12v6)
    assert not ctrl.low_battery
    assert ctrl.led_mode() == LED_MODE_SLOW_BLINK

    # Query status with S\n -> "# VBAT 12.60 ..."
    status = ctrl.handle_line("S\n", now_ms=100)
    parts = status.strip().split()
    assert parts[0] == "#"
    assert parts[1] == "VBAT"
    assert float(parts[2]) == pytest.approx(12.6, abs=0.02)
    assert "lb=0" in parts

    # Drop below 10.2V -> low battery fault + fast LED blink
    raw_9v8 = int(round((9.8 / 5.7) / 3.3 * MAX_DUTY_U16))
    ctrl.update_battery_raw(raw_9v8)
    assert ctrl.low_battery
    assert ctrl.led_mode() == LED_MODE_FAST_BLINK
    assert "lb=1" in ctrl.handle_line("S\n", now_ms=200)

    # Hysteresis: 10.3V (< 10.2 + 0.3) stays in low_battery; 10.6V clears it
    ctrl.update_battery_volts(10.3)
    assert ctrl.low_battery
    ctrl.update_battery_volts(10.6)
    assert not ctrl.low_battery
    assert ctrl.led_mode() == LED_MODE_SLOW_BLINK


def test_led_blink_timing():
    cfg = MotorConfig(led_slow_blink_ms=500, led_fast_blink_ms=100)
    ctrl = MotorController(cfg)

    # Idle slow blink: ON 0..499, OFF 500..999, ON 1000..1499
    assert ctrl.led_state(0) is True
    assert ctrl.led_state(499) is True
    assert ctrl.led_state(500) is False
    assert ctrl.led_state(1000) is True

    # Active driving: solid ON
    ctrl.handle_line("V 4.0 4.0\n", now_ms=1000)
    assert ctrl.led_state(1000) is True
    assert ctrl.led_state(1500) is True

    # Watchdog fast blink: ON 0..99, OFF 100..199, ON 200..299
    ctrl.step(1000)
    ctrl.step(1600)
    assert ctrl.watchdog_triggered
    assert ctrl.led_state(1600) is True
    assert ctrl.led_state(1700) is False
    assert ctrl.led_state(1800) is True


# =============================================================================
# 8. Compatibility with ROS 2 `serial_diff_drive.py`
# =============================================================================


def _parse_as_serial_diff_drive(serial_lines):
    """Exact mirror of `SerialDiffDrive._read_encoders()` parsing logic."""
    latest = None
    for raw in serial_lines:
        line = raw.decode("ascii", errors="ignore").strip()
        if line.startswith("E "):
            parts = line.split()
            if len(parts) == 3:
                latest = (float(parts[1]), float(parts[2]))
    return latest


def test_serial_diff_drive_exact_protocol_roundtrip():
    """Verify exact wire compatibility and differential-drive kinematics with serial_diff_drive.py."""
    r = 0.0663
    L = 0.350
    v_cmd = 0.40   # m/s forward
    w_cmd = 0.30   # rad/s yaw rate

    # Inverse kinematics exactly as in serial_diff_drive.py
    wl_cmd = (v_cmd - 0.5 * w_cmd * L) / r
    wr_cmd = (v_cmd + 0.5 * w_cmd * L) / r

    cfg = MotorConfig(
        has_encoders=False,
        max_wheel_accel_rad_s2=0.0,
        enable_vbat_sense=True,
        vbat_lpf_alpha=1.0,
    )
    ctrl = MotorController(cfg)
    ctrl.update_battery_volts(12.20)
    ctrl.step(0)

    prev_enc = None
    total_s = 0.0
    total_theta = 0.0

    # Run 50 ticks (1.0 s) at 50 Hz, interleaving PING and S diagnostic queries
    for step_idx in range(1, 51):
        now_ms = step_idx * 20
        tx_bytes = f"V {wl_cmd:.3f} {wr_cmd:.3f}\n".encode("ascii")
        ctrl.handle_line(tx_bytes.decode("ascii"), now_ms=now_ms)
        ctrl.step(now_ms)

        wire_frames = [ctrl.format_encoder_line().encode("ascii")]
        if step_idx == 10:
            wire_frames.append(ctrl.handle_line("PING\n", now_ms).encode("ascii"))
        if step_idx == 25:
            wire_frames.append(ctrl.handle_line("S\n", now_ms).encode("ascii"))

        enc = _parse_as_serial_diff_drive(wire_frames)
        assert enc is not None
        if prev_enc is not None:
            d_left = enc[0] - prev_enc[0]
            d_right = enc[1] - prev_enc[1]
            total_s += 0.5 * r * (d_left + d_right)
            total_theta += r * (d_right - d_left) / L
        prev_enc = enc

    # 49 intervals of 0.02 s = 0.98 s of measured delta after first baseline frame
    assert total_s == pytest.approx(v_cmd * 0.98, abs=2e-3)
    assert total_theta == pytest.approx(w_cmd * 0.98, abs=2e-3)

    # Shutdown command sent by SerialDiffDrive.destroy_node()
    ctrl.handle_line(b"V 0.000 0.000\n".decode("ascii"), now_ms=1020)
    l_cmd, r_cmd = ctrl.step(1040)
    assert l_cmd.en_duty == 0 and r_cmd.en_duty == 0


# =============================================================================
# 9. MicroPython `main.py` Hardware Driver Smoke Test (Mocked `machine`)
# =============================================================================


def test_main_hardware_wrapper_both_modes(monkeypatch):
    """Verify `main.py` imports and drives mocked RP2040 Pin/PWM cleanly in both modes."""
    created_pins = {}
    created_pwms = {}

    class FakePin:
        OUT = 1
        IN = 0
        PULL_UP = 2
        IRQ_RISING = 4
        IRQ_FALLING = 8

        def __init__(self, pin_id, mode=None, pull=None, value=0):
            self.pin_id = pin_id
            self.mode = mode
            self.pull = pull
            self._val = value
            self.irq_handler = None
            created_pins[pin_id] = self

        def value(self, v=None):
            if v is None:
                return self._val
            self._val = int(bool(v))
            return None

        def irq(self, trigger=0, handler=None):
            self.irq_handler = handler

    class FakePWM:
        def __init__(self, pin):
            self.pin = pin
            self.frequency = 0
            self.duty = 0
            created_pwms[pin.pin_id] = self

        def freq(self, f):
            self.frequency = f

        def duty_u16(self, d):
            self.duty = d

    class FakeADC:
        def __init__(self, pin):
            self.pin = pin

        def read_u16(self):
            return 42000

    fake_machine = types.ModuleType("machine")
    fake_machine.Pin = FakePin
    fake_machine.PWM = FakePWM
    fake_machine.ADC = FakeADC
    monkeypatch.setitem(sys.modules, "machine", fake_machine)

    # Ensure fresh import of main.py with mocked machine module
    sys.modules.pop("main", None)
    import main as pico_main

    # Test L298N mode hardware apply & stop
    created_pins.clear()
    created_pwms.clear()
    hw_l298 = pico_main.PicoMotorHardware(MotorConfig(driver_mode=DRIVER_L298N, pwm_freq_hz=20000))
    assert created_pwms[config.PIN_LEFT_EN].frequency == 20000
    assert created_pwms[config.PIN_RIGHT_EN].frequency == 20000

    hw_l298.apply(
        ChannelCommand(DRIVER_L298N, 32000, 1, 0),
        ChannelCommand(DRIVER_L298N, 28000, 0, 1),
    )
    assert created_pwms[config.PIN_LEFT_EN].duty == 32000
    assert (created_pins[config.PIN_LEFT_IN1].value(), created_pins[config.PIN_LEFT_IN2].value()) == (1, 0)
    assert created_pwms[config.PIN_RIGHT_EN].duty == 28000
    assert (created_pins[config.PIN_RIGHT_IN1].value(), created_pins[config.PIN_RIGHT_IN2].value()) == (0, 1)

    hw_l298.stop_motors()
    assert created_pwms[config.PIN_LEFT_EN].duty == 0
    assert created_pwms[config.PIN_RIGHT_EN].duty == 0

    # Test DUAL_PWM mode hardware apply & stop
    created_pins.clear()
    created_pwms.clear()
    hw_dual = pico_main.PicoMotorHardware(MotorConfig(driver_mode=DRIVER_DUAL_PWM, pwm_freq_hz=20000))
    for p in (config.PIN_LEFT_IN1, config.PIN_LEFT_IN2, config.PIN_RIGHT_IN1, config.PIN_RIGHT_IN2):
        assert created_pwms[p].frequency == 20000

    hw_dual.apply(
        ChannelCommand(DRIVER_DUAL_PWM, MAX_DUTY_U16, 40000, 0),
        ChannelCommand(DRIVER_DUAL_PWM, MAX_DUTY_U16, 0, 35000),
    )
    assert created_pwms[config.PIN_LEFT_IN1].duty == 40000
    assert created_pwms[config.PIN_LEFT_IN2].duty == 0
    assert created_pins[config.PIN_LEFT_EN].value() == 1
    assert created_pwms[config.PIN_RIGHT_IN1].duty == 0
    assert created_pwms[config.PIN_RIGHT_IN2].duty == 35000
    assert created_pins[config.PIN_RIGHT_EN].value() == 1

    hw_dual.stop_motors()
    assert created_pwms[config.PIN_LEFT_IN1].duty == 0
    assert created_pwms[config.PIN_RIGHT_IN2].duty == 0
    assert created_pins[config.PIN_LEFT_EN].value() == 0

    # Test PicoEncoder IRQ callback
    enc = pico_main.PicoEncoder(config.PIN_LEFT_ENC_A, config.PIN_LEFT_ENC_B)
    assert enc.ticks == 0
    created_pins[config.PIN_LEFT_ENC_A].value(1)
    enc._isr(None)
    assert enc.ticks == 1
    enc.deinit()
    assert created_pins[config.PIN_LEFT_ENC_A].irq_handler is None

    # Clean up temporary import
    sys.modules.pop("main", None)
