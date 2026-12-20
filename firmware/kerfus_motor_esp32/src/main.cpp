// =============================================================================
// Kerfus Dual-Core FreeRTOS Motor Controller Firmware — ESP32 DOIT DevKit V1
// =============================================================================
// Connects to Raspberry Pi 4 over USB UART0 (115200 baud, /dev/kerfus_mcu) and
// implements the exact ROS 2 `serial_diff_drive.py` protocol:
//   RX: V <left_rad_s> <right_rad_s>\n | STOP\n | PING\n | S\n
//   TX: E <left_rad> <right_rad>\n (deterministic 50 Hz)
//
// FreeRTOS Dual-Core Architecture:
//   - Core 0, Prio 2: SerialRxTask     — non-blocking UART0 RX & command parsing
//   - Core 1, Prio 3: MotorControlTask — deterministic 50 Hz control + LEDC PWM + E TX
//   - Core 0, Prio 1: TelemetryLedTask — optional ADC1 VBAT sampling + GPIO 2 status LED
//   - Hardware ISRs : IRAM_ATTR 4x quadrature decoders (when HAS_ENCODERS == 1)

#include <Arduino.h>
#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <soc/gpio_reg.h>

#include "config.h"
#include "motor_core.h"

namespace {

// =============================================================================
// Shared Controller State & Synchronization Primitives
// =============================================================================

kerfus::MotorCore g_core;
SemaphoreHandle_t g_state_mtx     = nullptr;
SemaphoreHandle_t g_serial_tx_mtx = nullptr;

// =============================================================================
// Arduino-ESP32 v2.x & v3.x Compatible Hardware LEDC PWM Helpers
// =============================================================================

void pwm_attach(uint8_t pin, uint8_t channel, uint32_t freq_hz, uint8_t res_bits) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcAttach(pin, freq_hz, res_bits);
    ledcWrite(pin, 0u);
#else
    ledcSetup(channel, freq_hz, res_bits);
    ledcAttachPin(pin, channel);
    ledcWrite(channel, 0u);
#endif
}

void pwm_write(uint8_t pin, uint8_t channel, uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    (void)channel;
    ledcWrite(pin, duty);
#else
    (void)pin;
    ledcWrite(channel, duty);
#endif
}

// =============================================================================
// Safe Boot GPIO & H-Bridge Hardware Output Layer
// =============================================================================

void hw_init_pin_low(uint8_t pin) {
    // Preload output latch LOW before enabling OUTPUT driver to avoid boot glitches.
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
}

void hw_init_motors() {
    // Drive EN and direction pins LOW immediately so H-bridge outputs stay
    // safely disabled at boot (also clears GPIO 14's weak ROM pull-up).
    hw_init_pin_low(PIN_LEFT_EN);
    hw_init_pin_low(PIN_RIGHT_EN);
    hw_init_pin_low(PIN_LEFT_IN1);
    hw_init_pin_low(PIN_LEFT_IN2);
    hw_init_pin_low(PIN_RIGHT_IN1);
    hw_init_pin_low(PIN_RIGHT_IN2);

#if DRIVER_MODE == DRIVER_MODE_DUAL_PWM
    pwm_attach(PIN_LEFT_IN1,  LEDC_CH_LEFT_IN1,  PWM_FREQ_HZ, PWM_RES_BITS);
    pwm_attach(PIN_LEFT_IN2,  LEDC_CH_LEFT_IN2,  PWM_FREQ_HZ, PWM_RES_BITS);
    pwm_attach(PIN_RIGHT_IN1, LEDC_CH_RIGHT_IN1, PWM_FREQ_HZ, PWM_RES_BITS);
    pwm_attach(PIN_RIGHT_IN2, LEDC_CH_RIGHT_IN2, PWM_FREQ_HZ, PWM_RES_BITS);
#else
    pwm_attach(PIN_LEFT_EN,  LEDC_CH_LEFT_EN,  PWM_FREQ_HZ, PWM_RES_BITS);
    pwm_attach(PIN_RIGHT_EN, LEDC_CH_RIGHT_EN, PWM_FREQ_HZ, PWM_RES_BITS);
#endif
}

void hw_apply_channel(
    const kerfus::ChannelCommand& cmd,
    uint8_t pin_en,
    uint8_t ch_en,
    uint8_t pin_in1,
    uint8_t ch_in1,
    uint8_t pin_in2,
    uint8_t ch_in2
) {
#if DRIVER_MODE == DRIVER_MODE_DUAL_PWM
    (void)ch_en;
    if (cmd.en_duty == 0u) {
        pwm_write(pin_in1, ch_in1, 0u);
        pwm_write(pin_in2, ch_in2, 0u);
        digitalWrite(pin_en, LOW);
    } else {
        digitalWrite(pin_en, HIGH);
        // Zero the inactive leg before raising the active leg on reversals.
        if (cmd.in1 == 0u) {
            pwm_write(pin_in1, ch_in1, 0u);
            pwm_write(pin_in2, ch_in2, cmd.in2);
        } else if (cmd.in2 == 0u) {
            pwm_write(pin_in2, ch_in2, 0u);
            pwm_write(pin_in1, ch_in1, cmd.in1);
        } else {
            pwm_write(pin_in1, ch_in1, cmd.in1);
            pwm_write(pin_in2, ch_in2, cmd.in2);
        }
    }
#else
    (void)ch_in1;
    (void)ch_in2;
    if (cmd.en_duty == 0u) {
        pwm_write(pin_en, ch_en, 0u);
        digitalWrite(pin_in1, LOW);
        digitalWrite(pin_in2, LOW);
    } else {
        digitalWrite(pin_in1, cmd.in1 ? HIGH : LOW);
        digitalWrite(pin_in2, cmd.in2 ? HIGH : LOW);
        pwm_write(pin_en, ch_en, cmd.en_duty);
    }
#endif
}

// Must be called while holding `g_state_mtx`.
void hw_apply_outputs(const kerfus::ChannelCommand& left, const kerfus::ChannelCommand& right) {
#if SWAP_LEFT_RIGHT_MOTORS
    const kerfus::ChannelCommand& ch_a = right;
    const kerfus::ChannelCommand& ch_b = left;
#else
    const kerfus::ChannelCommand& ch_a = left;
    const kerfus::ChannelCommand& ch_b = right;
#endif
    hw_apply_channel(
        ch_a,
        PIN_LEFT_EN, LEDC_CH_LEFT_EN,
        PIN_LEFT_IN1, LEDC_CH_LEFT_IN1,
        PIN_LEFT_IN2, LEDC_CH_LEFT_IN2
    );
    hw_apply_channel(
        ch_b,
        PIN_RIGHT_EN, LEDC_CH_RIGHT_EN,
        PIN_RIGHT_IN1, LEDC_CH_RIGHT_IN1,
        PIN_RIGHT_IN2, LEDC_CH_RIGHT_IN2
    );
}

// =============================================================================
// Atomic UART0 Line Transmission (Prevents Interleaving Between Core 0 & Core 1)
// =============================================================================

void serial_write_atomic(const char* data, size_t len) {
    if (data == nullptr || len == 0u) return;
    if (xSemaphoreTake(g_serial_tx_mtx, portMAX_DELAY) == pdTRUE) {
        Serial.write(reinterpret_cast<const uint8_t*>(data), len);
        xSemaphoreGive(g_serial_tx_mtx);
    }
}

// =============================================================================
// Optional Hardware IRAM_ATTR 4x Quadrature Encoder ISRs (HAS_ENCODERS == 1)
// =============================================================================

#if HAS_ENCODERS

portMUX_TYPE g_enc_mux = portMUX_INITIALIZER_UNLOCKED;

volatile int64_t g_left_ticks  = 0;
volatile int64_t g_right_ticks = 0;
volatile uint8_t g_left_ab     = 0;
volatile uint8_t g_right_ab    = 0;

// Direct register read is single-cycle and 100% IRAM-safe (no flash cache hit).
IRAM_ATTR inline uint8_t fast_gpio_read(uint8_t pin) {
    if (pin < 32u) {
        return static_cast<uint8_t>((REG_READ(GPIO_IN_REG) >> pin) & 1u);
    }
    return static_cast<uint8_t>((REG_READ(GPIO_IN1_REG) >> (pin - 32u)) & 1u);
}

IRAM_ATTR void isr_left_encoder() {
    const uint8_t curr = static_cast<uint8_t>(
        (fast_gpio_read(PIN_LEFT_ENC_A) << 1u) | fast_gpio_read(PIN_LEFT_ENC_B)
    );
    portENTER_CRITICAL_ISR(&g_enc_mux);
    g_left_ticks += static_cast<int64_t>(kerfus::quad_delta(g_left_ab, curr));
    g_left_ab = curr;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

IRAM_ATTR void isr_right_encoder() {
    const uint8_t curr = static_cast<uint8_t>(
        (fast_gpio_read(PIN_RIGHT_ENC_A) << 1u) | fast_gpio_read(PIN_RIGHT_ENC_B)
    );
    portENTER_CRITICAL_ISR(&g_enc_mux);
    g_right_ticks += static_cast<int64_t>(kerfus::quad_delta(g_right_ab, curr));
    g_right_ab = curr;
    portEXIT_CRITICAL_ISR(&g_enc_mux);
}

void hw_init_encoders() {
    pinMode(PIN_LEFT_ENC_A, INPUT_PULLUP);
    pinMode(PIN_LEFT_ENC_B, INPUT_PULLUP);
    pinMode(PIN_RIGHT_ENC_A, INPUT_PULLUP);
    pinMode(PIN_RIGHT_ENC_B, INPUT_PULLUP);

    g_left_ab = static_cast<uint8_t>(
        (fast_gpio_read(PIN_LEFT_ENC_A) << 1u) | fast_gpio_read(PIN_LEFT_ENC_B)
    );
    g_right_ab = static_cast<uint8_t>(
        (fast_gpio_read(PIN_RIGHT_ENC_A) << 1u) | fast_gpio_read(PIN_RIGHT_ENC_B)
    );

    attachInterrupt(digitalPinToInterrupt(PIN_LEFT_ENC_A), isr_left_encoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_LEFT_ENC_B), isr_left_encoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_RIGHT_ENC_A), isr_right_encoder, CHANGE);
    attachInterrupt(digitalPinToInterrupt(PIN_RIGHT_ENC_B), isr_right_encoder, CHANGE);
}

void hw_read_encoders(int64_t& left_out, int64_t& right_out) {
    portENTER_CRITICAL(&g_enc_mux);
    left_out = g_left_ticks;
    right_out = g_right_ticks;
    portEXIT_CRITICAL(&g_enc_mux);
}

#endif  // HAS_ENCODERS

// =============================================================================
// FreeRTOS Task 1: SerialRxTask (Core 0, Priority 2)
// =============================================================================
// Non-blocking ASCII command assembly and parsing into mutex-protected state.
// Emergency STOP / V 0 0 hard stops apply to hardware immediately (< 1 ms).

void serial_rx_task(void* /*pvParameters*/) {
    kerfus::LineAssembler<RX_LINE_MAX_LEN> assembler;
    char line_buf[RX_LINE_MAX_LEN + 1];
    char reply_buf[96];

    for (;;) {
        bool rx_any = false;
        while (Serial.available() > 0) {
            rx_any = true;
            const int ch = Serial.read();
            if (ch < 0) break;

            if (assembler.feed_char(static_cast<char>(ch), line_buf, sizeof(line_buf))) {
                size_t reply_len = 0u;
                if (xSemaphoreTake(g_state_mtx, portMAX_DELAY) == pdTRUE) {
                    reply_len = g_core.handle_line(line_buf, millis(), reply_buf, sizeof(reply_buf));
                    if (g_core.immediate_stop_requested()) {
                        hw_apply_outputs(g_core.last_left_cmd(), g_core.last_right_cmd());
                    }
                    xSemaphoreGive(g_state_mtx);
                }
                if (reply_len > 0u) {
                    serial_write_atomic(reply_buf, reply_len);
                }
            }
        }

        // Yield 1 ms when FIFO is drained so Core 0 IDLE task & USB stay responsive.
        vTaskDelay(rx_any ? 1 : pdMS_TO_TICKS(1));
    }
}

// =============================================================================
// FreeRTOS Task 2: MotorControlTask (Core 1, Priority 3, Exact 50 Hz)
// =============================================================================
// Runs deterministic 20 ms control loop via vTaskDelayUntil, drives 20 kHz
// LEDC PWM outputs, and emits "E <left_rad> <right_rad>\n" at 50 Hz.

void motor_control_task(void* /*pvParameters*/) {
    const TickType_t period_ticks = pdMS_TO_TICKS(CONTROL_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();
    char tx_buf[64];

    for (;;) {
        vTaskDelayUntil(&last_wake, period_ticks);

        int64_t left_ticks = 0;
        int64_t right_ticks = 0;
#if HAS_ENCODERS
        const bool has_hw_enc = true;
        hw_read_encoders(left_ticks, right_ticks);
#else
        const bool has_hw_enc = false;
#endif

        size_t tx_len = 0u;
        if (xSemaphoreTake(g_state_mtx, portMAX_DELAY) == pdTRUE) {
            const kerfus::StepOutput out = g_core.step(millis(), has_hw_enc, left_ticks, right_ticks);
            hw_apply_outputs(out.left, out.right);
            tx_len = g_core.format_encoder_line(tx_buf, sizeof(tx_buf));
            xSemaphoreGive(g_state_mtx);
        }

        if (tx_len > 0u) {
            serial_write_atomic(tx_buf, tx_len);
        }
    }
}

// =============================================================================
// FreeRTOS Task 3: TelemetryLedTask (Core 0, Priority 1)
// =============================================================================
// Samples optional 12V battery divider on ADC1 (GPIO 34) and drives the onboard
// blue status LED on GPIO 2 (1 Hz idle, solid driving, 5 Hz watchdog/low-bat).

void telemetry_led_task(void* /*pvParameters*/) {
    const TickType_t period_ticks = pdMS_TO_TICKS(TELEM_LED_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();
#if ENABLE_VBAT_SENSE
    uint32_t last_vbat_ms = 0u;
    bool vbat_primed = false;
#endif

    for (;;) {
        vTaskDelayUntil(&last_wake, period_ticks);
        const uint32_t now_ms = millis();

#if ENABLE_VBAT_SENSE
        if (!vbat_primed ||
            kerfus::elapsed_ms(now_ms, last_vbat_ms) >= static_cast<int32_t>(VBAT_SAMPLE_PERIOD_MS)) {
            vbat_primed = true;
            last_vbat_ms = now_ms;
            // Average 4 quick factory-calibrated ADC1 samples to reject PWM ripple.
            uint32_t mv_sum = 0u;
            for (int i = 0; i < 4; ++i) {
                mv_sum += analogReadMilliVolts(PIN_VBAT_ADC);
            }
            const uint32_t avg_mv = mv_sum / 4u;
            if (xSemaphoreTake(g_state_mtx, portMAX_DELAY) == pdTRUE) {
                g_core.update_battery_mv(avg_mv);
                xSemaphoreGive(g_state_mtx);
            }
        }
#endif

        bool led_on = false;
        if (xSemaphoreTake(g_state_mtx, portMAX_DELAY) == pdTRUE) {
            led_on = g_core.led_state(now_ms);
            xSemaphoreGive(g_state_mtx);
        }
        digitalWrite(PIN_LED, led_on ? HIGH : LOW);
    }
}

}  // namespace

// =============================================================================
// Arduino Entry Point — Boots Hardware & Launches Dual-Core FreeRTOS Tasks
// =============================================================================

void setup() {
    // 1. Force H-bridge outputs into safe coast/off immediately on boot.
    hw_init_motors();

    // 2. Status LED (GPIO 2, active HIGH on DOIT ESP32 DevKit V1).
    pinMode(PIN_LED, OUTPUT);
    digitalWrite(PIN_LED, LOW);

#if ENABLE_VBAT_SENSE
    pinMode(PIN_VBAT_ADC, INPUT);
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_VBAT_ADC, ADC_11db);
#endif

#if HAS_ENCODERS
    hw_init_encoders();
#endif

    // 3. USB UART0 at 115200 baud (no unsolicited startup banner so E stream stays clean).
    Serial.setRxBufferSize(512);
    Serial.begin(SERIAL_BAUD_RATE);

    // 4. Synchronization mutexes.
    g_state_mtx = xSemaphoreCreateMutex();
    g_serial_tx_mtx = xSemaphoreCreateMutex();
    configASSERT(g_state_mtx != nullptr);
    configASSERT(g_serial_tx_mtx != nullptr);

    // 5. Launch dual-core FreeRTOS tasks.
    xTaskCreatePinnedToCore(
        serial_rx_task, "SerialRxTask",
        STACK_SERIAL_RX, nullptr, PRIO_SERIAL_RX, nullptr, CORE_SERIAL_RX
    );
    xTaskCreatePinnedToCore(
        motor_control_task, "MotorControlTask",
        STACK_MOTOR_CTRL, nullptr, PRIO_MOTOR_CTRL, nullptr, CORE_MOTOR_CTRL
    );
    xTaskCreatePinnedToCore(
        telemetry_led_task, "TelemetryLedTask",
        STACK_TELEM_LED, nullptr, PRIO_TELEM_LED, nullptr, CORE_TELEM_LED
    );
}

void loop() {
    // Delete Arduino's default loopTask on Core 1 so MotorControlTask owns Core 1
    // cleanly without scheduler contention or wasted 8 KB loopTask stack.
    vTaskDelete(nullptr);
}
