"""MicroPython entrypoint for the Kerfus Mini v3 Raspberry Pi Pico motor controller.

Upload `config.py`, `motor_core.py`, and `main.py` to the Raspberry Pi Pico root
filesystem. On power-up MicroPython automatically executes `main.py`, exposing
the USB CDC serial protocol (`/dev/ttyACM0`, 115200 baud) expected by ROS 2's
`serial_diff_drive.py` node.
"""

import sys
import time

try:
    import uselect as select
except ImportError:
    import select

from machine import ADC, PWM, Pin

import config
from motor_core import (
    DRIVER_L298N,
    QUAD_TABLE,
    LineAssembler,
    MotorConfig,
    MotorController,
)


class PicoEncoder:
    """IRQ-driven 4x quadrature encoder reader for one wheel."""

    def __init__(self, pin_a_num, pin_b_num):
        self._pin_a = Pin(pin_a_num, Pin.IN, Pin.PULL_UP)
        self._pin_b = Pin(pin_b_num, Pin.IN, Pin.PULL_UP)
        self._table = QUAD_TABLE
        self._state = (self._pin_a.value() << 1) | self._pin_b.value()
        self.ticks = 0

        trig = Pin.IRQ_RISING | Pin.IRQ_FALLING
        self._pin_a.irq(trigger=trig, handler=self._isr)
        self._pin_b.irq(trigger=trig, handler=self._isr)

    def _isr(self, _pin):
        curr = (self._pin_a.value() << 1) | self._pin_b.value()
        self.ticks += self._table[(self._state << 2) | curr]
        self._state = curr

    def deinit(self):
        self._pin_a.irq(handler=None)
        self._pin_b.irq(handler=None)


class PicoMotorHardware:
    """RP2040 GPIO/PWM driver supporting both L298N and DUAL_PWM H-bridges."""

    def __init__(self, cfg):
        self.mode = cfg.driver_mode
        freq = cfg.pwm_freq_hz

        if self.mode == DRIVER_L298N:
            # Initialize direction pins LOW before enabling PWM outputs.
            self._l_in1 = Pin(config.PIN_LEFT_IN1, Pin.OUT, value=0)
            self._l_in2 = Pin(config.PIN_LEFT_IN2, Pin.OUT, value=0)
            self._r_in1 = Pin(config.PIN_RIGHT_IN1, Pin.OUT, value=0)
            self._r_in2 = Pin(config.PIN_RIGHT_IN2, Pin.OUT, value=0)

            self._l_en = PWM(Pin(config.PIN_LEFT_EN))
            self._r_en = PWM(Pin(config.PIN_RIGHT_EN))
            self._l_en.freq(freq)
            self._r_en.freq(freq)
            self._l_en.duty_u16(0)
            self._r_en.duty_u16(0)
        else:
            # DUAL_PWM mode (Cytron MDD3A / DRV8871 / XY-160D / BTS7960):
            # IN1/IN2 and IN3/IN4 carry forward/reverse 20 kHz PWM; optional
            # ENA/ENB pins are driven as digital enables.
            self._l_en = Pin(config.PIN_LEFT_EN, Pin.OUT, value=0)
            self._r_en = Pin(config.PIN_RIGHT_EN, Pin.OUT, value=0)

            self._l_in1 = PWM(Pin(config.PIN_LEFT_IN1))
            self._l_in2 = PWM(Pin(config.PIN_LEFT_IN2))
            self._r_in1 = PWM(Pin(config.PIN_RIGHT_IN1))
            self._r_in2 = PWM(Pin(config.PIN_RIGHT_IN2))
            for pwm in (self._l_in1, self._l_in2, self._r_in1, self._r_in2):
                pwm.freq(freq)
                pwm.duty_u16(0)

    def _apply_l298n(self, en_pwm, in1_pin, in2_pin, cmd):
        if cmd.en_duty == 0:
            en_pwm.duty_u16(0)
            in1_pin.value(cmd.in1)
            in2_pin.value(cmd.in2)
        else:
            in1_pin.value(cmd.in1)
            in2_pin.value(cmd.in2)
            en_pwm.duty_u16(cmd.en_duty)

    def _apply_dual_pwm(self, en_pin, in1_pwm, in2_pwm, cmd):
        # Always zero the inactive leg first to guarantee zero shoot-through.
        if cmd.in1 == 0 and cmd.in2 == 0:
            in1_pwm.duty_u16(0)
            in2_pwm.duty_u16(0)
            en_pin.value(0)
        elif cmd.in1 == 0:
            in1_pwm.duty_u16(0)
            in2_pwm.duty_u16(cmd.in2)
            en_pin.value(1 if cmd.en_duty > 0 else 0)
        elif cmd.in2 == 0:
            in2_pwm.duty_u16(0)
            in1_pwm.duty_u16(cmd.in1)
            en_pin.value(1 if cmd.en_duty > 0 else 0)
        else:
            # Active brake (both legs high)
            in1_pwm.duty_u16(cmd.in1)
            in2_pwm.duty_u16(cmd.in2)
            en_pin.value(1 if cmd.en_duty > 0 else 0)

    def apply(self, left_cmd, right_cmd):
        """Write left and right ChannelCommands to hardware pins."""
        if self.mode == DRIVER_L298N:
            self._apply_l298n(self._l_en, self._l_in1, self._l_in2, left_cmd)
            self._apply_l298n(self._r_en, self._r_in1, self._r_in2, right_cmd)
        else:
            self._apply_dual_pwm(self._l_en, self._l_in1, self._l_in2, left_cmd)
            self._apply_dual_pwm(self._r_en, self._r_in1, self._r_in2, right_cmd)

    def stop_motors(self):
        """Immediately force both H-bridge channels to safe zero-duty coast."""
        if self.mode == DRIVER_L298N:
            self._l_en.duty_u16(0)
            self._r_en.duty_u16(0)
            self._l_in1.value(0)
            self._l_in2.value(0)
            self._r_in1.value(0)
            self._r_in2.value(0)
        else:
            self._l_in1.duty_u16(0)
            self._l_in2.duty_u16(0)
            self._r_in1.duty_u16(0)
            self._r_in2.duty_u16(0)
            self._l_en.value(0)
            self._r_en.value(0)


def _drain_serial(poll_obj, assembler, controller, hardware, max_bytes=256):
    """Read available USB CDC bytes without blocking and dispatch complete lines."""
    count = 0
    while count < max_bytes and poll_obj.poll(0):
        ch = sys.stdin.read(1)
        if not ch:
            break
        count += 1
        lines = assembler.feed(ch)
        if lines:
            now_ms = time.ticks_ms()
            for line in lines:
                reply = controller.handle_line(line, now_ms)
                if controller.immediate_stop_requested:
                    hardware.apply(controller.last_left_cmd, controller.last_right_cmd)
                if reply is not None:
                    sys.stdout.write(reply)


def run():
    """Initialize Pico peripherals and execute the 50 Hz motor control loop."""
    cfg = MotorConfig.from_module(config)
    controller = MotorController(cfg)
    hardware = PicoMotorHardware(cfg)
    hardware.stop_motors()

    led = Pin(config.PIN_LED, Pin.OUT, value=0)

    left_enc = None
    right_enc = None
    if cfg.has_encoders:
        left_enc = PicoEncoder(config.PIN_LEFT_ENC_A, config.PIN_LEFT_ENC_B)
        right_enc = PicoEncoder(config.PIN_RIGHT_ENC_A, config.PIN_RIGHT_ENC_B)

    vbat_adc = None
    if cfg.enable_vbat_sense:
        vbat_adc = ADC(Pin(config.PIN_VBAT_ADC))

    poll_obj = select.poll()
    poll_obj.register(sys.stdin, select.POLLIN)
    assembler = LineAssembler(max_len=cfg.rx_line_max_len)

    period_ms = max(1, 1000 // cfg.control_loop_hz)
    next_tick = time.ticks_ms()

    try:
        while True:
            # Wait until the next 50 Hz tick while servicing incoming serial
            # commands with ~1-2 ms latency (keeps STOP/PING snappy).
            while True:
                remaining = time.ticks_diff(next_tick, time.ticks_ms())
                if remaining <= 0:
                    break
                wait_ms = 2 if remaining > 2 else remaining
                if poll_obj.poll(wait_ms):
                    _drain_serial(poll_obj, assembler, controller, hardware)

            now_ms = time.ticks_ms()
            next_tick = time.ticks_add(next_tick, period_ms)
            # Resync scheduler if a pause caused drift > 2 periods.
            if time.ticks_diff(next_tick, now_ms) < -period_ms:
                next_tick = time.ticks_add(now_ms, period_ms)

            # Drain any bytes that arrived right at the tick boundary.
            _drain_serial(poll_obj, assembler, controller, hardware)

            # Optional battery sense (ADC0 / GP26)
            if vbat_adc is not None:
                controller.update_battery_raw(vbat_adc.read_u16())

            # Optional quadrature encoder snapshot
            if left_enc is not None and right_enc is not None:
                l_ticks = left_enc.ticks
                r_ticks = right_enc.ticks
            else:
                l_ticks = None
                r_ticks = None

            # Run 50 Hz control step and drive H-bridge
            left_cmd, right_cmd = controller.step(now_ms, l_ticks, r_ticks)
            hardware.apply(left_cmd, right_cmd)

            # Publish cumulative wheel angles in exact serial_diff_drive.py format
            sys.stdout.write(controller.format_encoder_line())

            # Update onboard status LED
            led.value(1 if controller.led_state(now_ms) else 0)
    finally:
        hardware.stop_motors()
        led.value(0)
        if left_enc is not None:
            left_enc.deinit()
        if right_enc is not None:
            right_enc.deinit()


if __name__ == "__main__":
    run()
