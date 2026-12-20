// =============================================================================
// Native C++17 Host Unit Test Suite for Kerfus ESP32 Motor Controller Core
// =============================================================================
// Build & run:
//   g++ -std=c++17 -Wall -Wextra -Werror -pedantic -Iinclude test/test_motor_core.cpp -o /tmp/test_motor_core && /tmp/test_motor_core

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "motor_core.h"

namespace {

int g_tests_run = 0;
int g_tests_failed = 0;

void fail_msg(const char* file, int line, const char* expr) {
    std::fprintf(stderr, "  FAIL %s:%d: %s\n", file, line, expr);
    ++g_tests_failed;
}

#define EXPECT_TRUE(cond)                                    \
    do {                                                     \
        if (!(cond)) {                                       \
            fail_msg(__FILE__, __LINE__, #cond);             \
            return false;                                    \
        }                                                    \
    } while (0)

#define EXPECT_FALSE(cond) EXPECT_TRUE(!(cond))

#define EXPECT_EQ(a, b)                                      \
    do {                                                     \
        if (!((a) == (b))) {                                 \
            fail_msg(__FILE__, __LINE__, #a " == " #b);      \
            return false;                                    \
        }                                                    \
    } while (0)

#define EXPECT_NEAR(a, b, tol)                               \
    do {                                                     \
        const double _va = static_cast<double>(a);           \
        const double _vb = static_cast<double>(b);           \
        if (std::fabs(_va - _vb) > static_cast<double>(tol)) { \
            std::fprintf(stderr,                             \
                         "  FAIL %s:%d: |%.6f - %.6f| > %.6f\n", \
                         __FILE__, __LINE__, _va, _vb, static_cast<double>(tol)); \
            ++g_tests_failed;                                \
            return false;                                    \
        }                                                    \
    } while (0)

#define EXPECT_STREQ(a, b)                                   \
    do {                                                     \
        if (std::strcmp((a), (b)) != 0) {                    \
            std::fprintf(stderr,                             \
                         "  FAIL %s:%d: \"%s\" != \"%s\"\n", \
                         __FILE__, __LINE__, (a), (b));      \
            ++g_tests_failed;                                \
            return false;                                    \
        }                                                    \
    } while (0)

void run_test(const char* name, bool (*fn)()) {
    ++g_tests_run;
    if (fn()) {
        std::printf("[PASS] %s\n", name);
    } else {
        std::printf("[FAIL] %s\n", name);
    }
}

// =============================================================================
// 1. ASCII Protocol Parser Tests
// =============================================================================

bool test_parser_valid_commands() {
    using namespace kerfus;

    {
        auto c = parse_command("V 1.500 -2.250\n");
        EXPECT_EQ(c.type, CommandType::Velocity);
        EXPECT_NEAR(c.left_rad_s, 1.5f, 1e-5f);
        EXPECT_NEAR(c.right_rad_s, -2.25f, 1e-5f);
    }
    {
        auto c = parse_command("  v\t+3.25   1.5e-1 \r\n");
        EXPECT_EQ(c.type, CommandType::Velocity);
        EXPECT_NEAR(c.left_rad_s, 3.25f, 1e-5f);
        EXPECT_NEAR(c.right_rad_s, 0.15f, 1e-5f);
    }
    {
        auto c = parse_command("V 0 0");
        EXPECT_EQ(c.type, CommandType::Velocity);
        EXPECT_NEAR(c.left_rad_s, 0.0f, 1e-6f);
        EXPECT_NEAR(c.right_rad_s, 0.0f, 1e-6f);
    }
    EXPECT_EQ(parse_command("STOP").type, CommandType::Stop);
    EXPECT_EQ(parse_command("  stop \r\n").type, CommandType::Stop);
    EXPECT_EQ(parse_command("PING\n").type, CommandType::Ping);
    EXPECT_EQ(parse_command("ping").type, CommandType::Ping);
    EXPECT_EQ(parse_command("S\n").type, CommandType::Status);
    EXPECT_EQ(parse_command(" s ").type, CommandType::Status);
    EXPECT_EQ(parse_command("").type, CommandType::Empty);
    EXPECT_EQ(parse_command("   \t \r\n ").type, CommandType::Empty);
    EXPECT_EQ(parse_command(nullptr).type, CommandType::Empty);
    return true;
}

bool test_parser_invalid_commands() {
    using namespace kerfus;

    const char* bad_lines[] = {
        "V",
        "V 1.0",
        "V 1.0 2.0 3.0",
        "V nan 1.0",
        "V 1.0 NaN",
        "V inf 0.0",
        "V 0.0 -inf",
        "V 1.5abc 2.0",
        "V 1.0 2.0xyz",
        "V foo bar",
        "STOP now",
        "PING 1",
        "S extra",
        "STATUS",
        "E 1.0 2.0",
        "???###",
    };
    for (const char* line : bad_lines) {
        EXPECT_EQ(parse_command(line).type, CommandType::Invalid);
    }
    return true;
}

// =============================================================================
// 2. LineAssembler Framing & Overflow Defense Tests
// =============================================================================

bool test_line_assembler() {
    using namespace kerfus;

    LineAssembler<32> asm_buf;
    char out[64];
    std::vector<std::string> lines;

    const char* stream = "PING\r\n\r\nV 1.0 -1.0\nS\r";
    for (size_t i = 0; stream[i] != '\0'; ++i) {
        if (asm_buf.feed_char(stream[i], out, sizeof(out))) {
            lines.emplace_back(out);
        }
    }
    EXPECT_EQ(lines.size(), 3u);
    EXPECT_STREQ(lines[0].c_str(), "PING");
    EXPECT_STREQ(lines[1].c_str(), "V 1.0 -1.0");
    EXPECT_STREQ(lines[2].c_str(), "S");

    // Overlong line (> 32 chars) must be dropped cleanly, and next valid line recovered.
    lines.clear();
    std::string huge(50, 'A');
    huge += "\nPING\n";
    for (char ch : huge) {
        if (asm_buf.feed_char(ch, out, sizeof(out))) {
            lines.emplace_back(out);
        }
    }
    EXPECT_EQ(lines.size(), 1u);
    EXPECT_STREQ(lines[0].c_str(), "PING");

    // Embedded NUL byte should NOT truncate into a valid command.
    const char nul_frame[] = {'P', 'I', 'N', 'G', '\0', 'X', '\n'};
    bool got_line = false;
    for (char ch : nul_frame) {
        if (asm_buf.feed_char(ch, out, sizeof(out))) {
            got_line = true;
        }
    }
    EXPECT_TRUE(got_line);
    EXPECT_EQ(parse_command(out).type, CommandType::Invalid);
    return true;
}

// =============================================================================
// 3. Slew-Rate Ramping, Clamping & Hard-Stop Tests
// =============================================================================

bool test_slew_rate_and_stops() {
    using namespace kerfus;

    MotorConfig cfg;
    cfg.max_wheel_accel = 20.0f;  // 0.4 rad/s per 20 ms tick
    cfg.immediate_stop_zero = true;
    MotorCore core(cfg);

    // Velocity target exceeding MAX_WHEEL_RAD_S is clamped.
    core.handle_line("V 100.0 -100.0", 0);
    EXPECT_NEAR(core.target_left(), MAX_WHEEL_RAD_S, 1e-4f);
    EXPECT_NEAR(core.target_right(), -MAX_WHEEL_RAD_S, 1e-4f);

    // Step at t = 0 initializes dt = 0; t = 20 ms advances by +0.4 / -0.4 rad/s.
    core.step(0);
    EXPECT_NEAR(core.ramped_left(), 0.0f, 1e-6f);
    core.step(20);
    EXPECT_NEAR(core.ramped_left(), 0.4f, 1e-5f);
    EXPECT_NEAR(core.ramped_right(), -0.4f, 1e-5f);
    core.step(40);
    EXPECT_NEAR(core.ramped_left(), 0.8f, 1e-5f);
    EXPECT_NEAR(core.ramped_right(), -0.8f, 1e-5f);

    // V 0 0 performs immediate hard stop when immediate_stop_zero = true.
    core.handle_line("V 0.000 0.000", 50);
    EXPECT_TRUE(core.immediate_stop_requested());
    EXPECT_NEAR(core.ramped_left(), 0.0f, 1e-6f);
    EXPECT_NEAR(core.ramped_right(), 0.0f, 1e-6f);
    EXPECT_EQ(core.last_left_cmd().en_duty, 0u);
    EXPECT_EQ(core.last_right_cmd().en_duty, 0u);

    // With immediate_stop_zero = false, V 0 0 ramps smoothly, while STOP hard stops.
    cfg.immediate_stop_zero = false;
    MotorCore smooth(cfg);
    smooth.step(0);
    smooth.handle_line("V 2.0 2.0", 0);
    for (uint32_t t = 20; t <= 100; t += 20) {
        smooth.step(t);
    }
    EXPECT_NEAR(smooth.ramped_left(), 2.0f, 1e-4f);

    smooth.handle_line("V 0 0", 100);
    EXPECT_FALSE(smooth.immediate_stop_requested());
    smooth.step(120);
    EXPECT_NEAR(smooth.ramped_left(), 1.6f, 1e-4f);

    smooth.handle_line("STOP", 130);
    EXPECT_TRUE(smooth.immediate_stop_requested());
    EXPECT_NEAR(smooth.ramped_left(), 0.0f, 1e-6f);
    EXPECT_EQ(smooth.last_left_cmd().en_duty, 0u);
    return true;
}

// =============================================================================
// 4. Deadband & L298N / DUAL_PWM Mapping Tests
// =============================================================================

bool test_driver_mapping_and_deadband() {
    using namespace kerfus;

    // Coast on zero effort
    auto c0 = map_channel_output(0.0f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(c0, (ChannelCommand{DriverMode::L298N, 0, 0, 0}));

    // Below eps treated as zero
    auto ceps = map_channel_output(0.0005f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, false, 1e-3f);
    EXPECT_EQ(ceps, (ChannelCommand{DriverMode::L298N, 0, 0, 0}));

    // Active brake on stop
    auto brk_l298n = map_channel_output(0.0f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, true);
    EXPECT_EQ(brk_l298n, (ChannelCommand{DriverMode::L298N, 1023, 1, 1}));
    auto brk_dual = map_channel_output(0.0f, DriverMode::DualPwm, 1023, 0.18f, 1.0f, false, true);
    EXPECT_EQ(brk_dual, (ChannelCommand{DriverMode::DualPwm, 1023, 1023, 1023}));

    // Deadband compensation: tiny positive effort > eps jumps to >= ~18% of 1023 (~185)
    auto low_fwd = map_channel_output(0.002f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(low_fwd.in1, 1u);
    EXPECT_EQ(low_fwd.in2, 0u);
    EXPECT_TRUE(low_fwd.en_duty >= 184u && low_fwd.en_duty <= 187u);

    // Full forward & reverse in L298N
    auto full_fwd = map_channel_output(1.0f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(full_fwd, (ChannelCommand{DriverMode::L298N, 1023, 1, 0}));
    auto full_rev = map_channel_output(-1.0f, DriverMode::L298N, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(full_rev, (ChannelCommand{DriverMode::L298N, 1023, 0, 1}));

    // Inversion flips direction cleanly
    auto inv_fwd = map_channel_output(0.5f, DriverMode::L298N, 1023, 0.18f, 1.0f, true, false);
    EXPECT_EQ(inv_fwd.in1, 0u);
    EXPECT_EQ(inv_fwd.in2, 1u);
    // 0.18 + 0.5 * 0.82 = 0.59 -> round(0.59 * 1023) = 604
    EXPECT_EQ(inv_fwd.en_duty, 604u);

    // DUAL_PWM forward & reverse
    auto dual_fwd = map_channel_output(0.5f, DriverMode::DualPwm, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(dual_fwd, (ChannelCommand{DriverMode::DualPwm, 1023, 604, 0}));
    auto dual_rev = map_channel_output(-0.5f, DriverMode::DualPwm, 1023, 0.18f, 1.0f, false, false);
    EXPECT_EQ(dual_rev, (ChannelCommand{DriverMode::DualPwm, 1023, 0, 604}));
    return true;
}

// =============================================================================
// 5. Watchdog Timeout, Recovery & 32-Bit Rollover Tests
// =============================================================================

bool test_watchdog_and_rollover() {
    using namespace kerfus;

    MotorCore core;
    core.step(1000);

    // Idle robot must NOT falsely trip watchdog after 2 seconds.
    core.step(3000);
    EXPECT_FALSE(core.watchdog_triggered());
    EXPECT_EQ(core.led_mode(), LedMode::SlowBlink);

    // Drive forward at t = 3000.
    core.handle_line("V 5.0 5.0", 3000);
    core.step(3020);
    EXPECT_TRUE(core.motion_active());
    EXPECT_EQ(core.led_mode(), LedMode::Solid);

    // At exact 500 ms boundary (t = 3500): must NOT trip yet.
    core.step(3500);
    EXPECT_FALSE(core.watchdog_triggered());
    EXPECT_TRUE(core.motion_active());

    // At 501 ms (t = 3501): MUST trip watchdog and cut PWM to zero!
    auto out = core.step(3501);
    EXPECT_TRUE(core.watchdog_triggered());
    EXPECT_FALSE(core.motion_active());
    EXPECT_EQ(out.left.en_duty, 0u);
    EXPECT_EQ(out.right.en_duty, 0u);
    EXPECT_EQ(core.led_mode(), LedMode::FastBlink);

    // Recovery via fresh V command.
    core.handle_line("V 4.0 4.0", 3600);
    EXPECT_FALSE(core.watchdog_triggered());
    EXPECT_TRUE(core.motion_active());
    out = core.step(3620);
    EXPECT_TRUE(out.left.en_duty > 0u);
    EXPECT_EQ(core.led_mode(), LedMode::Solid);

    // 32-bit millis() wrap-around near UINT32_MAX.
    MotorCore wrap_core;
    const uint32_t t0 = 0xFFFFFF00u;
    wrap_core.step(t0);
    wrap_core.handle_line("V 6.0 6.0", t0);
    wrap_core.step(t0 + 20u);
    EXPECT_FALSE(wrap_core.watchdog_triggered());
    wrap_core.step(t0 + 500u);  // wrapped past 0!
    EXPECT_FALSE(wrap_core.watchdog_triggered());
    wrap_core.step(t0 + 501u);  // 501 ms after t0 across wrap
    EXPECT_TRUE(wrap_core.watchdog_triggered());
    return true;
}

// =============================================================================
// 6. Open-Loop Integration & ROS 2 serial_diff_drive.py Compatibility Tests
// =============================================================================

bool test_open_loop_odometry_and_ros_protocol() {
    using namespace kerfus;

    MotorConfig cfg;
    cfg.max_wheel_accel = 1000.0f;  // Instant step to target for exact analytical check
    MotorCore core(cfg);

    core.step(0);
    core.handle_line("V 2.500 -1.250", 0);

    // Simulate 50 Hz loop for exactly 1.000 s (50 ticks of 20 ms), refreshing cmd every 100 ms.
    for (uint32_t i = 1; i <= 50; ++i) {
        const uint32_t t = i * 20u;
        if (i % 5u == 0u) {
            core.handle_line("V 2.500 -1.250", t);
        }
        core.step(t);
    }

    EXPECT_NEAR(core.left_pos_rad(), 2.5000, 1e-4);
    EXPECT_NEAR(core.right_pos_rad(), -1.2500, 1e-4);

    // Verify exact serial_diff_drive.py telemetry format: "E <left_rad> <right_rad>\n"
    char buf[64];
    const size_t len = core.format_encoder_line(buf, sizeof(buf));
    EXPECT_TRUE(len > 0u);
    EXPECT_STREQ(buf, "E 2.5000 -1.2500\n");

    // Mirror serial_diff_drive.py's exact parsing check:
    //   line.startswith('E ') and len(line.split()) == 3
    EXPECT_TRUE(std::strncmp(buf, "E ", 2) == 0);
    EXPECT_EQ(buf[len - 1], '\n');
    double parsed_l = 0.0, parsed_r = 0.0;
    char extra = '\0';
    const int matched = std::sscanf(buf, "E %lf %lf %c", &parsed_l, &parsed_r, &extra);
    EXPECT_EQ(matched, 2);
    EXPECT_NEAR(parsed_l, 2.5, 1e-4);
    EXPECT_NEAR(parsed_r, -1.25, 1e-4);

    // Ensure negative zero is never printed.
    MotorCore zero_core;
    zero_core.format_encoder_line(buf, sizeof(buf));
    EXPECT_STREQ(buf, "E 0.0000 0.0000\n");

    // Verify PING -> PONG\n.
    char reply[64];
    const size_t pong_len = zero_core.handle_line("PING", 10, reply, sizeof(reply));
    EXPECT_EQ(pong_len, 5u);
    EXPECT_STREQ(reply, "PONG\n");
    return true;
}

// =============================================================================
// 7. 4x Quadrature Decoder & Closed-Loop PI Velocity Tracking Tests
// =============================================================================

bool test_quadrature_and_closed_loop_pi() {
    using namespace kerfus;

    // Exhaustively verify all 16 transitions against canonical 4x lookup table.
    static constexpr int8_t kExpectedTable[16] = {
        0, -1,  1,  0,
        1,  0,  0, -1,
       -1,  0,  0,  1,
        0,  1, -1,  0,
    };
    for (uint8_t prev = 0; prev < 4; ++prev) {
        for (uint8_t curr = 0; curr < 4; ++curr) {
            const int8_t expected = kExpectedTable[(prev << 2u) | curr];
            EXPECT_EQ(quad_delta(prev, curr), expected);
        }
    }

    // Sequence check: 10 forward cycles (+40 ticks), 1 double-edge glitch (0), 4 reverse cycles (-16 ticks).
    QuadratureDecoder dec(false, false);
    for (int i = 0; i < 10; ++i) {
        dec.update(true, false);
        dec.update(true, true);
        dec.update(false, true);
        dec.update(false, false);
    }
    EXPECT_EQ(dec.ticks(), 40);
    dec.update(true, true);  // invalid double-edge 00 -> 11: ignored
    EXPECT_EQ(dec.ticks(), 40);
    dec.reset(false, false);
    for (int i = 0; i < 4; ++i) {
        dec.update(false, true);
        dec.update(true, true);
        dec.update(true, false);
        dec.update(false, false);
    }
    EXPECT_EQ(dec.ticks(), -16);

    // Closed-loop PI tracking on simulated first-order DC motor with load drag.
    MotorConfig cfg;
    cfg.has_encoders = true;
    cfg.enc_counts_per_rev = 1320;
    cfg.max_wheel_accel = 40.0f;
    cfg.pi_kp = 0.05f;
    cfg.pi_ki = 0.25f;
    cfg.pi_i_max = 0.45f;
    cfg.vel_lpf_alpha = 0.80f;
    MotorCore core(cfg);

    const double counts_per_rad = static_cast<double>(cfg.enc_counts_per_rev) / kTwoPi;
    double plant_w_l = 0.0, plant_w_r = 0.0;
    double plant_pos_l = 0.0, plant_pos_r = 0.0;
    const double tau = 0.08;   // 80 ms mechanical time constant
    const double dt = 0.02;    // 50 Hz loop

    core.step(0, true, 0, 0);
    core.handle_line("V 10.0 -8.0", 0);

    for (uint32_t step_idx = 1; step_idx <= 150; ++step_idx) {  // 3.0 s simulation
        const uint32_t t = step_idx * 20u;
        if (step_idx % 10u == 0u) {
            core.handle_line("V 10.0 -8.0", t);
        }
        // Advance plant over the past 20 ms interval using previous motor effort,
        // with 25% load drag so feedforward alone would under-shoot!
        const double ss_l = static_cast<double>(core.left_effort()) * cfg.max_wheel_rad_s * 0.75;
        const double ss_r = static_cast<double>(core.right_effort()) * cfg.max_wheel_rad_s * 0.75;
        plant_w_l += (ss_l - plant_w_l) * (dt / tau);
        plant_w_r += (ss_r - plant_w_r) * (dt / tau);
        plant_pos_l += plant_w_l * dt;
        plant_pos_r += plant_w_r * dt;

        const int64_t l_ticks = static_cast<int64_t>(std::llround(plant_pos_l * counts_per_rad));
        const int64_t r_ticks = static_cast<int64_t>(std::llround(plant_pos_r * counts_per_rad));
        core.step(t, true, l_ticks, r_ticks);
    }

    // PI must eliminate the 25% load disturbance and converge tightly to setpoint.
    EXPECT_NEAR(plant_w_l, 10.0, 0.35);
    EXPECT_NEAR(plant_w_r, -8.0, 0.35);
    EXPECT_NEAR(core.left_pos_rad(), plant_pos_l, 0.005);
    EXPECT_NEAR(core.right_pos_rad(), plant_pos_r, 0.005);

    // Anti-windup check under rotor stall.
    PIVelocityController pi(20.943951f, 0.04f, 0.50f, 0.45f, 1e-3f);
    for (int i = 0; i < 500; ++i) {
        (void)pi.update(10.0f, 0.0f, 0.02f);
    }
    EXPECT_TRUE(pi.integrator() <= 0.4501f);
    // Direction reversal clears integrator.
    (void)pi.update(-10.0f, 0.0f, 0.02f);
    EXPECT_TRUE(pi.integrator() <= 0.0f);
    // Zero setpoint resets integrator.
    EXPECT_NEAR(pi.update(0.0f, 0.0f, 0.02f), 0.0f, 1e-6f);
    EXPECT_NEAR(pi.integrator(), 0.0f, 1e-6f);

    // Encoder inversion check.
    cfg.left_enc_invert = true;
    MotorCore inv_enc(cfg);
    inv_enc.step(0, true, 0, 0);
    inv_enc.step(20, true, 1320, 1320);
    EXPECT_NEAR(inv_enc.left_pos_rad(), -kTwoPi, 1e-4);
    EXPECT_NEAR(inv_enc.right_pos_rad(), kTwoPi, 1e-4);
    return true;
}

// =============================================================================
// 8. Battery Voltage Sense, Hysteresis & Status Query Tests
// =============================================================================

bool test_vbat_hysteresis_and_status() {
    using namespace kerfus;

    // 47k / 10k divider: 12.0V -> 12.0 * (10 / 57) = 2.10526V -> 2105 mV.
    EXPECT_NEAR(adc_mv_to_volts(2105u, 47000.0f, 10000.0f), 11.9985f, 0.01f);
    // Raw 12-bit check: 2.10526 / 3.3 * 4095 = 2612.4
    EXPECT_NEAR(adc_raw_to_volts(2612u, 4095u, 3.3f, 47000.0f, 10000.0f), 11.998f, 0.02f);

    MotorConfig cfg;
    cfg.driver_mode = DriverMode::DualPwm;
    cfg.has_encoders = true;
    cfg.enable_vbat_sense = true;
    cfg.vbat_low_threshold_v = 10.2f;
    cfg.vbat_hysteresis_v = 0.3f;
    cfg.vbat_lpf_alpha = 1.0f;  // Immediate response for deterministic hysteresis test
    MotorCore core(cfg);

    // Before first VBAT sample -> VBAT NA.
    char status[96];
    core.handle_line("S", 0, status, sizeof(status));
    EXPECT_STREQ(status, "# VBAT NA drv=DUAL_PWM enc=1 wd=0 lb=0\n");

    // Nominal 12.0 V -> healthy.
    core.update_battery_volts(12.0f);
    EXPECT_FALSE(core.low_battery());
    core.handle_line("S", 10, status, sizeof(status));
    EXPECT_STREQ(status, "# VBAT 12.00 drv=DUAL_PWM enc=1 wd=0 lb=0\n");

    // Dip below 10.2 V -> low_battery latches true.
    core.update_battery_volts(10.10f);
    EXPECT_TRUE(core.low_battery());
    EXPECT_EQ(core.led_mode(), LedMode::FastBlink);

    // Rise to 10.40 V (inside [10.2, 10.5) hysteresis band) -> stays latched!
    core.update_battery_volts(10.40f);
    EXPECT_TRUE(core.low_battery());

    // Rise to 10.50 V (>= threshold + hysteresis) -> clears cleanly.
    core.update_battery_volts(10.50f);
    EXPECT_FALSE(core.low_battery());
    EXPECT_EQ(core.led_mode(), LedMode::SlowBlink);

    // Disabled VBAT sense never trips low_battery even at 0V.
    MotorConfig dis_cfg;
    dis_cfg.enable_vbat_sense = false;
    dis_cfg.vbat_lpf_alpha = 1.0f;
    MotorCore dis_core(dis_cfg);
    dis_core.update_battery_volts(0.0f);
    EXPECT_FALSE(dis_core.low_battery());
    return true;
}

// =============================================================================
// 9. Status LED Pattern State Machine Tests
// =============================================================================

bool test_led_state_machine() {
    using namespace kerfus;

    MotorConfig cfg;
    cfg.enable_vbat_sense = true;
    cfg.vbat_lpf_alpha = 1.0f;
    MotorCore core(cfg);

    // Idle: 1 Hz slow blink (500 ms ON, 500 ms OFF).
    EXPECT_EQ(core.led_mode(), LedMode::SlowBlink);
    EXPECT_TRUE(core.led_state(0));
    EXPECT_TRUE(core.led_state(499));
    EXPECT_FALSE(core.led_state(500));
    EXPECT_FALSE(core.led_state(999));
    EXPECT_TRUE(core.led_state(1000));

    // Active driving: solid ON regardless of timestamp.
    core.handle_line("V 3.0 3.0", 1000);
    core.step(1000);
    EXPECT_EQ(core.led_mode(), LedMode::Solid);
    EXPECT_TRUE(core.led_state(1000));
    EXPECT_TRUE(core.led_state(1550));

    // Low battery overrides solid driving -> 5 Hz fast blink (100 ms ON, 100 ms OFF).
    core.update_battery_volts(9.8f);
    EXPECT_EQ(core.led_mode(), LedMode::FastBlink);
    EXPECT_TRUE(core.led_state(0));
    EXPECT_TRUE(core.led_state(99));
    EXPECT_FALSE(core.led_state(100));
    EXPECT_FALSE(core.led_state(199));
    EXPECT_TRUE(core.led_state(200));
    return true;
}

// =============================================================================
// 10. Easy-Wire Pinout & Boot-Safety Invariant Tests
// =============================================================================

bool test_easy_wire_pinout() {
    const int motor_pins[6] = {
        PIN_LEFT_EN, PIN_LEFT_IN1, PIN_LEFT_IN2,
        PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN,
    };

#if L298N_RIBBON_REVERSED
    // Reversed 180 deg ribbon: D14=ENA, D27=IN1, D26=IN2, D25=IN3, D33=IN4, D32=ENB
    EXPECT_EQ(PIN_LEFT_EN,   14);
    EXPECT_EQ(PIN_LEFT_IN1,  27);
    EXPECT_EQ(PIN_LEFT_IN2,  26);
    EXPECT_EQ(PIN_RIGHT_IN1, 25);
    EXPECT_EQ(PIN_RIGHT_IN2, 33);
    EXPECT_EQ(PIN_RIGHT_EN,  32);
#else
    // Straight 1-to-1 ribbon across ESP32 left header pins 6..11 -> L298N ENA..ENB
    EXPECT_EQ(PIN_LEFT_EN,   32);
    EXPECT_EQ(PIN_LEFT_IN1,  33);
    EXPECT_EQ(PIN_LEFT_IN2,  25);
    EXPECT_EQ(PIN_RIGHT_IN1, 26);
    EXPECT_EQ(PIN_RIGHT_IN2, 27);
    EXPECT_EQ(PIN_RIGHT_EN,  14);
#endif

    // Every motor pin must be a valid output GPIO (<= 33) and avoid flash/UART0/straps.
    for (int i = 0; i < 6; ++i) {
        const int p = motor_pins[i];
        EXPECT_TRUE(p >= 0 && p <= 33);
        EXPECT_FALSE(p >= 6 && p <= 11);  // Internal SPI flash
        EXPECT_FALSE(p == 0 || p == 1 || p == 2 || p == 3 || p == 5 || p == 12 || p == 15);
    }

    // All assigned pins (6 motor + 4 encoder + 1 VBAT ADC + 1 LED) must be distinct.
    const int all_pins[12] = {
        PIN_LEFT_EN, PIN_LEFT_IN1, PIN_LEFT_IN2,
        PIN_RIGHT_IN1, PIN_RIGHT_IN2, PIN_RIGHT_EN,
        PIN_LEFT_ENC_A, PIN_LEFT_ENC_B, PIN_RIGHT_ENC_A, PIN_RIGHT_ENC_B,
        PIN_VBAT_ADC, PIN_LED,
    };
    for (int i = 0; i < 12; ++i) {
        for (int j = i + 1; j < 12; ++j) {
            EXPECT_FALSE(all_pins[i] == all_pins[j]);
        }
    }
    return true;
}

}  // namespace

int main() {
    std::printf("=== Kerfus ESP32 MotorCore Native C++17 Unit Tests ===\n");
    run_test("parser_valid_commands", test_parser_valid_commands);
    run_test("parser_invalid_commands", test_parser_invalid_commands);
    run_test("line_assembler", test_line_assembler);
    run_test("slew_rate_and_stops", test_slew_rate_and_stops);
    run_test("driver_mapping_and_deadband", test_driver_mapping_and_deadband);
    run_test("watchdog_and_rollover", test_watchdog_and_rollover);
    run_test("open_loop_odometry_and_ros_protocol", test_open_loop_odometry_and_ros_protocol);
    run_test("quadrature_and_closed_loop_pi", test_quadrature_and_closed_loop_pi);
    run_test("vbat_hysteresis_and_status", test_vbat_hysteresis_and_status);
    run_test("led_state_machine", test_led_state_machine);
    run_test("easy_wire_pinout", test_easy_wire_pinout);

    std::printf("\nSummary: %d/%d tests passed.\n", g_tests_run - g_tests_failed, g_tests_run);
    return (g_tests_failed == 0) ? 0 : 1;
}
