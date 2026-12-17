#pragma once

// =============================================================================
// Hardware-Independent Pure C++17 Motor Control Core for Kerfus ESP32
// =============================================================================
// Zero Arduino / ESP-IDF / heap dependencies so the exact same control logic
// compiles and runs identically on:
//   - ESP32 DOIT DevKit V1 (FreeRTOS, Xtensa GCC)
//   - Native Linux host unit tests (g++ -std=c++17 -Wall -Wextra -Werror)
//
// USB Serial Protocol (115200 baud, newline-terminated ASCII):
//   RX (Pi -> ESP32):
//     V <left_rad_s> <right_rad_s>\n   Set target wheel velocities (rad/s)
//     STOP\n                           Immediate hard stop (bypasses ramp)
//     PING\n                           Connectivity check -> "PONG\n"
//     S\n                              Status query -> "# VBAT <v|NA> drv=<m> enc=<0|1> wd=<0|1> lb=<0|1>\n"
//   TX (ESP32 -> Pi, deterministic 50 Hz):
//     E <left_rad> <right_rad>\n       Cumulative wheel angles in radians

#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "config.h"

namespace kerfus {

static constexpr double kTwoPi = 6.28318530717958647692;

// =============================================================================
// Core Enumerations & Data Structures
// =============================================================================

enum class DriverMode : uint8_t {
    L298N   = DRIVER_MODE_L298N,
    DualPwm = DRIVER_MODE_DUAL_PWM,
};

inline const char* driver_mode_name(DriverMode mode) {
    return (mode == DriverMode::DualPwm) ? "DUAL_PWM" : "L298N";
}

enum class LedMode : uint8_t {
    SlowBlink = 0,  // Idle / safe (1 Hz)
    Solid     = 1,  // Active driving
    FastBlink = 2,  // Watchdog tripped or low battery (5 Hz)
};

enum class CommandType : uint8_t {
    Empty = 0,
    Velocity,
    Stop,
    Ping,
    Status,
    Invalid,
};

struct ParsedCommand {
    CommandType type = CommandType::Empty;
    float left_rad_s = 0.0f;
    float right_rad_s = 0.0f;
};

// Hardware-agnostic H-bridge output command for a single motor channel.
//   L298N mode:
//     en_duty : 0..max_duty_counts PWM applied to ENA / ENB
//     in1     : digital level (0 or 1) applied to IN1 / IN3
//     in2     : digital level (0 or 1) applied to IN2 / IN4
//   DUAL_PWM mode (Cytron MDD3A / XY-160D / DRV8871):
//     en_duty : max_duty_counts when active, 0 when coast/disabled
//     in1     : 0..max_duty_counts forward PWM applied to IN1 / IN3
//     in2     : 0..max_duty_counts reverse PWM applied to IN2 / IN4
struct ChannelCommand {
    DriverMode mode = DriverMode::L298N;
    uint16_t en_duty = 0;
    uint16_t in1 = 0;
    uint16_t in2 = 0;

    bool operator==(const ChannelCommand& rhs) const {
        return mode == rhs.mode && en_duty == rhs.en_duty &&
               in1 == rhs.in1 && in2 == rhs.in2;
    }
    bool operator!=(const ChannelCommand& rhs) const { return !(*this == rhs); }
};

struct StepOutput {
    ChannelCommand left;
    ChannelCommand right;
};

struct MotorConfig {
    DriverMode driver_mode          = (DRIVER_MODE == DRIVER_MODE_DUAL_PWM)
                                          ? DriverMode::DualPwm
                                          : DriverMode::L298N;
    uint16_t   pwm_max_duty_counts  = PWM_MAX_DUTY_COUNTS;
    bool       brake_on_stop        = (BRAKE_ON_STOP != 0);
    bool       left_motor_invert    = (LEFT_MOTOR_INVERT != 0);
    bool       right_motor_invert   = (RIGHT_MOTOR_INVERT != 0);

    float      max_wheel_rad_s      = MAX_WHEEL_RAD_S;
    float      pwm_min_duty         = PWM_MIN_DUTY;
    float      pwm_max_duty         = PWM_MAX_DUTY;
    float      zero_vel_eps         = ZERO_VEL_EPS;

    uint32_t   watchdog_timeout_ms  = WATCHDOG_TIMEOUT_MS;
    float      max_wheel_accel      = MAX_WHEEL_ACCEL_RAD_S2;
    bool       immediate_stop_zero  = (IMMEDIATE_STOP_ON_ZERO_V != 0);

    bool       has_encoders         = (HAS_ENCODERS != 0);
    bool       left_enc_invert      = (LEFT_ENC_INVERT != 0);
    bool       right_enc_invert     = (RIGHT_ENC_INVERT != 0);
    int32_t    enc_counts_per_rev   = ENCODER_COUNTS_PER_REV;

    float      pi_kp                = PI_KP;
    float      pi_ki                = PI_KI;
    float      pi_i_max             = PI_I_MAX;
    float      vel_lpf_alpha        = VEL_LPF_ALPHA;

    bool       enable_vbat_sense    = (ENABLE_VBAT_SENSE != 0);
    float      vbat_r1_ohm          = VBAT_R1_OHM;
    float      vbat_r2_ohm          = VBAT_R2_OHM;
    float      vbat_adc_vref        = VBAT_ADC_VREF;
    uint32_t   vbat_adc_max_raw     = VBAT_ADC_MAX_RAW;
    float      vbat_low_threshold_v = VBAT_LOW_THRESHOLD_V;
    float      vbat_hysteresis_v    = VBAT_HYSTERESIS_V;
    float      vbat_lpf_alpha       = VBAT_LPF_ALPHA;

    uint32_t   led_slow_blink_ms    = LED_SLOW_BLINK_MS;
    uint32_t   led_fast_blink_ms    = LED_FAST_BLINK_MS;
};

// =============================================================================
// Pure Utility Math & Quadrature Helpers
// =============================================================================

inline float clampf(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

inline double clean_zero(double val, double eps = 1e-9) {
    return (std::fabs(val) < eps) ? 0.0 : val;
}

// Wrap-safe signed millisecond difference across 32-bit millis() rollover.
inline int32_t elapsed_ms(uint32_t now_ms, uint32_t past_ms) {
    return static_cast<int32_t>(now_ms - past_ms);
}

// Move `current` toward `target` by at most `max_rate * dt_s`.
inline float slew_limit(float current, float target, float max_rate, float dt_s) {
    if (max_rate <= 0.0f) return target;
    if (dt_s <= 0.0f) return current;
    const float max_delta = max_rate * dt_s;
    const float diff = target - current;
    if (diff > max_delta) return current + max_delta;
    if (diff < -max_delta) return current - max_delta;
    return target;
}

// Map normalized effort magnitude in [0, 1] to PWM counts with deadband floor.
inline uint16_t effort_to_duty(
    float effort,
    uint16_t max_duty_counts = PWM_MAX_DUTY_COUNTS,
    float min_duty = PWM_MIN_DUTY,
    float max_duty = PWM_MAX_DUTY,
    float eps = ZERO_VEL_EPS
) {
    const float mag = std::fabs(effort);
    if (mag <= eps || max_duty_counts == 0u) {
        return 0u;
    }
    const float clamped_min = clampf(min_duty, 0.0f, 1.0f);
    const float clamped_max = clampf(max_duty, clamped_min, 1.0f);
    const float clamped_mag = clampf(mag, 0.0f, 1.0f);
    const float duty_frac = clampf(
        clamped_min + clamped_mag * (clamped_max - clamped_min), 0.0f, 1.0f
    );
    const long counts = std::lround(duty_frac * static_cast<float>(max_duty_counts));
    if (counts <= 0) return 0u;
    if (counts >= static_cast<long>(max_duty_counts)) return max_duty_counts;
    return static_cast<uint16_t>(counts);
}

// Translate normalized effort in [-1.0, 1.0] into L298N or DUAL_PWM pin commands.
inline ChannelCommand map_channel_output(
    float effort,
    DriverMode mode = DriverMode::L298N,
    uint16_t max_duty_counts = PWM_MAX_DUTY_COUNTS,
    float min_duty = PWM_MIN_DUTY,
    float max_duty = PWM_MAX_DUTY,
    bool invert = false,
    bool brake_on_stop = false,
    float eps = ZERO_VEL_EPS
) {
    const float eff = invert ? -effort : effort;
    const uint16_t duty = effort_to_duty(eff, max_duty_counts, min_duty, max_duty, eps);

    if (duty == 0u) {
        if (brake_on_stop) {
            if (mode == DriverMode::L298N) {
                return ChannelCommand{mode, max_duty_counts, 1u, 1u};
            }
            return ChannelCommand{mode, max_duty_counts, max_duty_counts, max_duty_counts};
        }
        return ChannelCommand{mode, 0u, 0u, 0u};
    }

    if (eff > 0.0f) {
        if (mode == DriverMode::L298N) {
            return ChannelCommand{mode, duty, 1u, 0u};
        }
        return ChannelCommand{mode, max_duty_counts, duty, 0u};
    }

    // Reverse (eff < 0.0f)
    if (mode == DriverMode::L298N) {
        return ChannelCommand{mode, duty, 0u, 1u};
    }
    return ChannelCommand{mode, max_duty_counts, 0u, duty};
}

// Convert calibrated ADC millivolts through an R1/R2 divider to battery voltage (V).
inline float adc_mv_to_volts(
    uint32_t adc_mv,
    float r1_ohm = VBAT_R1_OHM,
    float r2_ohm = VBAT_R2_OHM
) {
    if (r2_ohm <= 0.0f) return 0.0f;
    const float adc_v = static_cast<float>(adc_mv) * 0.001f;
    return adc_v * ((r1_ohm + r2_ohm) / r2_ohm);
}

// Convert raw 12-bit ADC sample through an R1/R2 divider to battery voltage (V).
inline float adc_raw_to_volts(
    uint32_t raw,
    uint32_t max_raw = VBAT_ADC_MAX_RAW,
    float vref = VBAT_ADC_VREF,
    float r1_ohm = VBAT_R1_OHM,
    float r2_ohm = VBAT_R2_OHM
) {
    if (max_raw == 0u || r2_ohm <= 0.0f) return 0.0f;
    const float clamped = clampf(static_cast<float>(raw), 0.0f, static_cast<float>(max_raw));
    const float adc_v = (clamped / static_cast<float>(max_raw)) * vref;
    return adc_v * ((r1_ohm + r2_ohm) / r2_ohm);
}

// Glitch-free 4x quadrature transition delta computed purely in registers
// (zero .rodata lookup table, so 100% IRAM_ATTR-safe inside ESP32 ISRs).
// Forward (A leads B): 00 -> 10 -> 11 -> 01 -> 00 (+1 per edge)
// Reverse (B leads A): 00 -> 01 -> 11 -> 10 -> 00 (-1 per edge)
// Unchanged or invalid double-edge jumps return 0.
inline constexpr int8_t quad_delta(uint8_t prev_ab, uint8_t curr_ab) {
    const int8_t p_a = static_cast<int8_t>((prev_ab >> 1u) & 1u);
    const int8_t p_b = static_cast<int8_t>(prev_ab & 1u);
    const int8_t c_a = static_cast<int8_t>((curr_ab >> 1u) & 1u);
    const int8_t c_b = static_cast<int8_t>(curr_ab & 1u);
    return static_cast<int8_t>((c_a ^ p_b) - (p_a ^ c_b));
}

class QuadratureDecoder {
public:
    explicit QuadratureDecoder(bool init_a = false, bool init_b = false)
        : state_(encode_ab(init_a, init_b)), ticks_(0) {}

    int64_t update(bool pin_a, bool pin_b) {
        const uint8_t curr = encode_ab(pin_a, pin_b);
        ticks_ += static_cast<int64_t>(quad_delta(state_, curr));
        state_ = curr;
        return ticks_;
    }

    int64_t ticks() const { return ticks_; }
    uint8_t state() const { return state_; }
    void reset(bool init_a = false, bool init_b = false) {
        state_ = encode_ab(init_a, init_b);
        ticks_ = 0;
    }

private:
    static uint8_t encode_ab(bool a, bool b) {
        return static_cast<uint8_t>(((a ? 1u : 0u) << 1u) | (b ? 1u : 0u));
    }

    uint8_t state_;
    int64_t ticks_;
};

// =============================================================================
// Feedforward + Anti-Windup PI Velocity Controller
// =============================================================================

class PIVelocityController {
public:
    PIVelocityController(
        float max_wheel_rad_s = MAX_WHEEL_RAD_S,
        float kp = PI_KP,
        float ki = PI_KI,
        float i_max = PI_I_MAX,
        float zero_vel_eps = ZERO_VEL_EPS
    )
        : max_wheel_rad_s_(max_wheel_rad_s > 0.0f ? max_wheel_rad_s : MAX_WHEEL_RAD_S),
          kp_(kp),
          ki_(ki),
          i_max_(i_max > 0.0f ? i_max : 0.0f),
          zero_vel_eps_(zero_vel_eps > 0.0f ? zero_vel_eps : 0.0f),
          integrator_(0.0f),
          last_sign_(0) {}

    void reset() {
        integrator_ = 0.0f;
        last_sign_ = 0;
    }

    float integrator() const { return integrator_; }

    float update(float setpoint_rad_s, float measured_rad_s, float dt_s) {
        if (std::fabs(setpoint_rad_s) <= zero_vel_eps_) {
            reset();
            return 0.0f;
        }

        const int8_t sign = (setpoint_rad_s > 0.0f) ? 1 : -1;
        if (last_sign_ != 0 && sign != last_sign_) {
            integrator_ = 0.0f;
        }
        last_sign_ = sign;

        const float ff = clampf(setpoint_rad_s / max_wheel_rad_s_, -1.0f, 1.0f);
        const float err = setpoint_rad_s - measured_rad_s;
        const float p_term = kp_ * err;
        const float pre_out = ff + p_term + integrator_;

        if (dt_s > 0.0f && ki_ > 0.0f) {
            // Conditional integration stops windup when output is saturated.
            const bool saturated_hi = (pre_out >= 1.0f && err > 0.0f);
            const bool saturated_lo = (pre_out <= -1.0f && err < 0.0f);
            if (!saturated_hi && !saturated_lo) {
                integrator_ = clampf(integrator_ + ki_ * err * dt_s, -i_max_, i_max_);
            }
        }

        return clampf(ff + p_term + integrator_, -1.0f, 1.0f);
    }

private:
    float  max_wheel_rad_s_;
    float  kp_;
    float  ki_;
    float  i_max_;
    float  zero_vel_eps_;
    float  integrator_;
    int8_t last_sign_;
};

// =============================================================================
// Re-Entrant ASCII Serial Protocol Parser & Fixed-Buffer Line Assembler
// =============================================================================

namespace detail {

inline bool is_ascii_space(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

inline const char* skip_spaces(const char* p) {
    while (*p != '\0' && is_ascii_space(*p)) {
        ++p;
    }
    return p;
}

inline bool token_equals_ci(const char* start, size_t len, const char* expected) {
    if (std::strlen(expected) != len) return false;
    for (size_t i = 0; i < len; ++i) {
        const unsigned char a = static_cast<unsigned char>(start[i]);
        const unsigned char b = static_cast<unsigned char>(expected[i]);
        if (std::toupper(a) != std::toupper(b)) return false;
    }
    return true;
}

inline bool parse_float_token(const char*& p, float& out) {
    p = skip_spaces(p);
    if (*p == '\0') return false;
    char* end = nullptr;
    const float val = std::strtof(p, &end);
    if (end == p) return false;
    // Reject trailing non-whitespace characters attached to number (e.g. "1.5abc").
    if (*end != '\0' && !is_ascii_space(*end)) return false;
    if (!std::isfinite(val)) return false;
    out = val;
    p = end;
    return true;
}

}  // namespace detail

inline ParsedCommand parse_command(const char* line) {
    ParsedCommand res{};
    if (line == nullptr) {
        res.type = CommandType::Empty;
        return res;
    }

    const char* p = detail::skip_spaces(line);
    if (*p == '\0') {
        res.type = CommandType::Empty;
        return res;
    }

    const char* tok_start = p;
    while (*p != '\0' && !detail::is_ascii_space(*p)) {
        ++p;
    }
    const size_t tok_len = static_cast<size_t>(p - tok_start);

    if (detail::token_equals_ci(tok_start, tok_len, "V")) {
        float wl = 0.0f;
        float wr = 0.0f;
        if (!detail::parse_float_token(p, wl)) {
            res.type = CommandType::Invalid;
            return res;
        }
        if (!detail::parse_float_token(p, wr)) {
            res.type = CommandType::Invalid;
            return res;
        }
        p = detail::skip_spaces(p);
        if (*p != '\0') {
            res.type = CommandType::Invalid;
            return res;
        }
        res.type = CommandType::Velocity;
        res.left_rad_s = wl;
        res.right_rad_s = wr;
        return res;
    }

    // Single-token commands must have no trailing arguments.
    p = detail::skip_spaces(p);
    if (*p != '\0') {
        res.type = CommandType::Invalid;
        return res;
    }

    if (detail::token_equals_ci(tok_start, tok_len, "STOP")) {
        res.type = CommandType::Stop;
        return res;
    }
    if (detail::token_equals_ci(tok_start, tok_len, "PING")) {
        res.type = CommandType::Ping;
        return res;
    }
    if (detail::token_equals_ci(tok_start, tok_len, "S")) {
        res.type = CommandType::Status;
        return res;
    }

    res.type = CommandType::Invalid;
    return res;
}

template <size_t MaxLen = RX_LINE_MAX_LEN>
class LineAssembler {
public:
    static_assert(MaxLen >= 16u, "LineAssembler MaxLen must be >= 16");

    LineAssembler() : len_(0), overflow_(false) { buf_[0] = '\0'; }

    // Feed one received byte. Returns true and copies a NUL-terminated line
    // into `out_line` when a complete, non-empty, non-overflowed line finishes.
    bool feed_char(char ch, char* out_line, size_t out_size) {
        if (ch == '\n' || ch == '\r') {
            if (overflow_) {
                overflow_ = false;
                len_ = 0;
                return false;
            }
            if (len_ == 0) {
                return false;
            }
            if (out_line != nullptr && out_size > 0) {
                const size_t copy_len = (len_ < out_size - 1u) ? len_ : (out_size - 1u);
                std::memcpy(out_line, buf_, copy_len);
                out_line[copy_len] = '\0';
            }
            len_ = 0;
            return true;
        }

        if (overflow_) {
            return false;
        }

        if (len_ >= MaxLen) {
            overflow_ = true;
            len_ = 0;
            return false;
        }

        // Replace embedded NUL bytes with DEL so C-string parsing cannot truncate
        // a malformed frame into a falsely valid prefix.
        buf_[len_++] = (ch == '\0') ? '\x7f' : ch;
        return false;
    }

    void reset() {
        len_ = 0;
        overflow_ = false;
    }

private:
    char   buf_[MaxLen + 1];
    size_t len_;
    bool   overflow_;
};

// =============================================================================
// Complete Differential-Drive Motor Controller State Machine
// =============================================================================

class MotorCore {
public:
    explicit MotorCore(const MotorConfig& cfg = MotorConfig{})
        : cfg_(sanitize_config(cfg)),
          rad_per_count_(kTwoPi / static_cast<double>(cfg_.enc_counts_per_rev)),
          left_pi_(cfg_.max_wheel_rad_s, cfg_.pi_kp, cfg_.pi_ki, cfg_.pi_i_max, cfg_.zero_vel_eps),
          right_pi_(cfg_.max_wheel_rad_s, cfg_.pi_kp, cfg_.pi_ki, cfg_.pi_i_max, cfg_.zero_vel_eps) {
        last_left_cmd_.mode = cfg_.driver_mode;
        last_right_cmd_.mode = cfg_.driver_mode;
    }

    // Immediately halt both motors, zeroing targets, slew ramp, and PI state.
    void immediate_stop(bool clear_watchdog = true) {
        target_left_ = 0.0f;
        target_right_ = 0.0f;
        ramped_left_ = 0.0f;
        ramped_right_ = 0.0f;
        left_effort_ = 0.0f;
        right_effort_ = 0.0f;
        left_pi_.reset();
        right_pi_.reset();
        motion_active_ = false;
        if (clear_watchdog) {
            watchdog_triggered_ = false;
        }
        last_left_cmd_ = map_channel_output(
            0.0f, cfg_.driver_mode, cfg_.pwm_max_duty_counts,
            cfg_.pwm_min_duty, cfg_.pwm_max_duty,
            cfg_.left_motor_invert, cfg_.brake_on_stop, cfg_.zero_vel_eps
        );
        last_right_cmd_ = map_channel_output(
            0.0f, cfg_.driver_mode, cfg_.pwm_max_duty_counts,
            cfg_.pwm_min_duty, cfg_.pwm_max_duty,
            cfg_.right_motor_invert, cfg_.brake_on_stop, cfg_.zero_vel_eps
        );
        immediate_stop_requested_ = true;
    }

    // Process one incoming ASCII command line.
    // Writes any reply ("PONG\n" or "# VBAT ...\n") into `reply_buf` and returns
    // the reply byte length (0 if no reply should be sent).
    size_t handle_line(
        const char* line,
        uint32_t now_ms,
        char* reply_buf = nullptr,
        size_t reply_buf_size = 0
    ) {
        immediate_stop_requested_ = false;
        if (reply_buf != nullptr && reply_buf_size > 0) {
            reply_buf[0] = '\0';
        }

        const ParsedCommand cmd = parse_command(line);
        switch (cmd.type) {
            case CommandType::Velocity: {
                const float wl = clampf(cmd.left_rad_s, -cfg_.max_wheel_rad_s, cfg_.max_wheel_rad_s);
                const float wr = clampf(cmd.right_rad_s, -cfg_.max_wheel_rad_s, cfg_.max_wheel_rad_s);
                has_cmd_ = true;
                last_cmd_ms_ = now_ms;
                watchdog_triggered_ = false;

                if (std::fabs(wl) <= cfg_.zero_vel_eps && std::fabs(wr) <= cfg_.zero_vel_eps) {
                    target_left_ = 0.0f;
                    target_right_ = 0.0f;
                    motion_active_ = false;
                    if (cfg_.immediate_stop_zero) {
                        immediate_stop(true);
                    }
                } else {
                    target_left_ = wl;
                    target_right_ = wr;
                    motion_active_ = true;
                }
                return 0u;
            }

            case CommandType::Stop: {
                has_cmd_ = true;
                last_cmd_ms_ = now_ms;
                immediate_stop(true);
                return 0u;
            }

            case CommandType::Ping: {
                if (reply_buf == nullptr || reply_buf_size == 0) return 0u;
                const int n = std::snprintf(reply_buf, reply_buf_size, "PONG\n");
                return (n > 0) ? clamped_len(n, reply_buf_size) : 0u;
            }

            case CommandType::Status: {
                return format_status_line(reply_buf, reply_buf_size);
            }

            case CommandType::Empty:
            case CommandType::Invalid:
            default:
                // Silently ignore malformed lines so E telemetry stream stays clean.
                return 0u;
        }
    }

    // Update smoothed battery voltage (V) and hysteresis low-battery fault flag.
    void update_battery_volts(float volts) {
        if (!std::isfinite(volts)) return;
        if (!has_vbat_) {
            vbat_volts_ = volts;
            has_vbat_ = true;
        } else {
            const float a = cfg_.vbat_lpf_alpha;
            vbat_volts_ = (1.0f - a) * vbat_volts_ + a * volts;
        }

        if (cfg_.enable_vbat_sense) {
            if (!low_battery_ && vbat_volts_ < cfg_.vbat_low_threshold_v) {
                low_battery_ = true;
            } else if (low_battery_ &&
                       vbat_volts_ >= (cfg_.vbat_low_threshold_v + cfg_.vbat_hysteresis_v)) {
                low_battery_ = false;
            }
        }
    }

    // Update battery state from calibrated ESP32 ADC millivolts.
    float update_battery_mv(uint32_t adc_mv) {
        const float volts = adc_mv_to_volts(adc_mv, cfg_.vbat_r1_ohm, cfg_.vbat_r2_ohm);
        update_battery_volts(volts);
        return vbat_volts_;
    }

    // Update battery state from raw 12-bit ADC sample.
    float update_battery_raw(uint32_t raw_adc) {
        const float volts = adc_raw_to_volts(
            raw_adc, cfg_.vbat_adc_max_raw, cfg_.vbat_adc_vref,
            cfg_.vbat_r1_ohm, cfg_.vbat_r2_ohm
        );
        update_battery_volts(volts);
        return vbat_volts_;
    }

    // Advance control loop by one deterministic tick (50 Hz).
    StepOutput step(
        uint32_t now_ms,
        bool has_hw_enc = false,
        int64_t left_ticks = 0,
        int64_t right_ticks = 0
    ) {
        float dt_s = 0.0f;
        if (has_step_) {
            int32_t dt_ms = elapsed_ms(now_ms, last_step_ms_);
            if (dt_ms < 0) dt_ms = 0;
            dt_s = static_cast<float>(dt_ms) * 0.001f;
            if (dt_s > 0.20f) dt_s = 0.20f;  // Guard against debug pauses
        }
        has_step_ = true;
        last_step_ms_ = now_ms;

        // --- Watchdog Safety Check ---
        if (motion_active_ && has_cmd_ &&
            elapsed_ms(now_ms, last_cmd_ms_) > static_cast<int32_t>(cfg_.watchdog_timeout_ms)) {
            immediate_stop(false);
            watchdog_triggered_ = true;
        }

        // --- Quadrature Encoder Feedback (when enabled) ---
        const bool using_hw_enc = cfg_.has_encoders && has_hw_enc;
        if (using_hw_enc) {
            const int64_t l_counts = cfg_.left_enc_invert ? -left_ticks : left_ticks;
            const int64_t r_counts = cfg_.right_enc_invert ? -right_ticks : right_ticks;
            const double l_rad = static_cast<double>(l_counts) * rad_per_count_;
            const double r_rad = static_cast<double>(r_counts) * rad_per_count_;

            float inst_l_vel = 0.0f;
            float inst_r_vel = 0.0f;
            if (has_prev_enc_ && dt_s > 0.0f) {
                inst_l_vel = static_cast<float>((l_rad - prev_enc_left_rad_) / static_cast<double>(dt_s));
                inst_r_vel = static_cast<float>((r_rad - prev_enc_right_rad_) / static_cast<double>(dt_s));
            }
            const float a = cfg_.vel_lpf_alpha;
            meas_left_vel_ = (1.0f - a) * meas_left_vel_ + a * inst_l_vel;
            meas_right_vel_ = (1.0f - a) * meas_right_vel_ + a * inst_r_vel;

            prev_enc_left_rad_ = l_rad;
            prev_enc_right_rad_ = r_rad;
            has_prev_enc_ = true;
            left_pos_rad_ = l_rad;
            right_pos_rad_ = r_rad;
        }

        // --- Slew-Rate / Acceleration Limiter ---
        ramped_left_ = slew_limit(ramped_left_, target_left_, cfg_.max_wheel_accel, dt_s);
        ramped_right_ = slew_limit(ramped_right_, target_right_, cfg_.max_wheel_accel, dt_s);

        if (std::fabs(ramped_left_) <= cfg_.zero_vel_eps &&
            std::fabs(target_left_) <= cfg_.zero_vel_eps) {
            ramped_left_ = 0.0f;
        }
        if (std::fabs(ramped_right_) <= cfg_.zero_vel_eps &&
            std::fabs(target_right_) <= cfg_.zero_vel_eps) {
            ramped_right_ = 0.0f;
        }

        // --- Open-Loop Odometry Integration (when HAS_ENCODERS == 0) ---
        if (!using_hw_enc) {
            left_pos_rad_ += static_cast<double>(ramped_left_) * static_cast<double>(dt_s);
            right_pos_rad_ += static_cast<double>(ramped_right_) * static_cast<double>(dt_s);
            meas_left_vel_ = ramped_left_;
            meas_right_vel_ = ramped_right_;
        }

        // --- Motor Effort Calculation ---
        if (using_hw_enc) {
            left_effort_ = left_pi_.update(ramped_left_, meas_left_vel_, dt_s);
            right_effort_ = right_pi_.update(ramped_right_, meas_right_vel_, dt_s);
        } else {
            left_effort_ = clampf(ramped_left_ / cfg_.max_wheel_rad_s, -1.0f, 1.0f);
            right_effort_ = clampf(ramped_right_ / cfg_.max_wheel_rad_s, -1.0f, 1.0f);
        }

        // --- H-Bridge Output Mapping ---
        last_left_cmd_ = map_channel_output(
            left_effort_, cfg_.driver_mode, cfg_.pwm_max_duty_counts,
            cfg_.pwm_min_duty, cfg_.pwm_max_duty,
            cfg_.left_motor_invert, cfg_.brake_on_stop, cfg_.zero_vel_eps
        );
        last_right_cmd_ = map_channel_output(
            right_effort_, cfg_.driver_mode, cfg_.pwm_max_duty_counts,
            cfg_.pwm_min_duty, cfg_.pwm_max_duty,
            cfg_.right_motor_invert, cfg_.brake_on_stop, cfg_.zero_vel_eps
        );

        return StepOutput{last_left_cmd_, last_right_cmd_};
    }

    // Format exact ROS 2 serial_diff_drive.py telemetry frame: "E <l> <r>\n".
    size_t format_encoder_line(char* out, size_t out_size) const {
        if (out == nullptr || out_size == 0) return 0u;
        const int n = std::snprintf(
            out, out_size, "E %.4f %.4f\n",
            clean_zero(left_pos_rad_),
            clean_zero(right_pos_rad_)
        );
        return (n > 0) ? clamped_len(n, out_size) : 0u;
    }

    // Format diagnostic status frame returned ONLY on explicit "S\n" query.
    size_t format_status_line(char* out, size_t out_size) const {
        if (out == nullptr || out_size == 0) return 0u;
        int n = 0;
        if (has_vbat_) {
            n = std::snprintf(
                out, out_size, "# VBAT %.2f drv=%s enc=%d wd=%d lb=%d\n",
                static_cast<double>(vbat_volts_),
                driver_mode_name(cfg_.driver_mode),
                cfg_.has_encoders ? 1 : 0,
                watchdog_triggered_ ? 1 : 0,
                low_battery_ ? 1 : 0
            );
        } else {
            n = std::snprintf(
                out, out_size, "# VBAT NA drv=%s enc=%d wd=%d lb=%d\n",
                driver_mode_name(cfg_.driver_mode),
                cfg_.has_encoders ? 1 : 0,
                watchdog_triggered_ ? 1 : 0,
                low_battery_ ? 1 : 0
            );
        }
        return (n > 0) ? clamped_len(n, out_size) : 0u;
    }

    LedMode led_mode() const {
        if (watchdog_triggered_ || low_battery_) {
            return LedMode::FastBlink;
        }
        if (std::fabs(ramped_left_) > cfg_.zero_vel_eps ||
            std::fabs(ramped_right_) > cfg_.zero_vel_eps ||
            std::fabs(target_left_) > cfg_.zero_vel_eps ||
            std::fabs(target_right_) > cfg_.zero_vel_eps) {
            return LedMode::Solid;
        }
        return LedMode::SlowBlink;
    }

    bool led_state(uint32_t now_ms) const {
        const LedMode mode = led_mode();
        if (mode == LedMode::Solid) {
            return true;
        }
        const uint32_t half_period = (mode == LedMode::FastBlink)
                                         ? cfg_.led_fast_blink_ms
                                         : cfg_.led_slow_blink_ms;
        return ((now_ms / half_period) % 2u) == 0u;
    }

    // --- State Accessors ---
    const MotorConfig&    config() const { return cfg_; }
    float                 target_left() const { return target_left_; }
    float                 target_right() const { return target_right_; }
    float                 ramped_left() const { return ramped_left_; }
    float                 ramped_right() const { return ramped_right_; }
    double                left_pos_rad() const { return left_pos_rad_; }
    double                right_pos_rad() const { return right_pos_rad_; }
    float                 meas_left_vel() const { return meas_left_vel_; }
    float                 meas_right_vel() const { return meas_right_vel_; }
    float                 left_effort() const { return left_effort_; }
    float                 right_effort() const { return right_effort_; }
    const ChannelCommand& last_left_cmd() const { return last_left_cmd_; }
    const ChannelCommand& last_right_cmd() const { return last_right_cmd_; }
    bool                  motion_active() const { return motion_active_; }
    bool                  watchdog_triggered() const { return watchdog_triggered_; }
    bool                  immediate_stop_requested() const { return immediate_stop_requested_; }
    bool                  has_vbat() const { return has_vbat_; }
    float                 vbat_volts() const { return vbat_volts_; }
    bool                  low_battery() const { return low_battery_; }

private:
    static MotorConfig sanitize_config(MotorConfig c) {
        if (c.max_wheel_rad_s <= 0.0f) c.max_wheel_rad_s = MAX_WHEEL_RAD_S;
        c.pwm_min_duty = clampf(c.pwm_min_duty, 0.0f, 1.0f);
        c.pwm_max_duty = clampf(c.pwm_max_duty, c.pwm_min_duty, 1.0f);
        if (c.zero_vel_eps < 0.0f) c.zero_vel_eps = 0.0f;
        if (c.watchdog_timeout_ms == 0u) c.watchdog_timeout_ms = 1u;
        if (c.max_wheel_accel < 0.0f) c.max_wheel_accel = 0.0f;
        if (c.enc_counts_per_rev <= 0) c.enc_counts_per_rev = ENCODER_COUNTS_PER_REV;
        c.vel_lpf_alpha = clampf(c.vel_lpf_alpha, 0.01f, 1.0f);
        c.vbat_lpf_alpha = clampf(c.vbat_lpf_alpha, 0.01f, 1.0f);
        if (c.vbat_hysteresis_v < 0.0f) c.vbat_hysteresis_v = 0.0f;
        if (c.led_slow_blink_ms == 0u) c.led_slow_blink_ms = 1u;
        if (c.led_fast_blink_ms == 0u) c.led_fast_blink_ms = 1u;
        return c;
    }

    static size_t clamped_len(int snprintf_ret, size_t buf_size) {
        const size_t n = static_cast<size_t>(snprintf_ret);
        return (n < buf_size) ? n : (buf_size - 1u);
    }

    MotorConfig          cfg_;
    double               rad_per_count_;

    float                target_left_ = 0.0f;
    float                target_right_ = 0.0f;
    float                ramped_left_ = 0.0f;
    float                ramped_right_ = 0.0f;

    double               left_pos_rad_ = 0.0;
    double               right_pos_rad_ = 0.0;
    float                meas_left_vel_ = 0.0f;
    float                meas_right_vel_ = 0.0f;
    double               prev_enc_left_rad_ = 0.0;
    double               prev_enc_right_rad_ = 0.0;
    bool                 has_prev_enc_ = false;

    float                left_effort_ = 0.0f;
    float                right_effort_ = 0.0f;
    ChannelCommand       last_left_cmd_{};
    ChannelCommand       last_right_cmd_{};

    PIVelocityController left_pi_;
    PIVelocityController right_pi_;

    bool                 has_cmd_ = false;
    uint32_t             last_cmd_ms_ = 0u;
    bool                 has_step_ = false;
    uint32_t             last_step_ms_ = 0u;
    bool                 motion_active_ = false;
    bool                 watchdog_triggered_ = false;
    bool                 immediate_stop_requested_ = false;

    bool                 has_vbat_ = false;
    float                vbat_volts_ = 0.0f;
    bool                 low_battery_ = false;
};

}  // namespace kerfus
