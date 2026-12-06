#include "test_suite.h"
#include "config.h"
#include "encoder.h"
#include "i2c_bus.h"
#include "line_sensor.h"
#include "motor.h"
#include "oled_ui.h"
#include "pins.h"
#include "tof_sensor.h"
#include <Arduino.h>
#include <math.h>
#include <stdio.h>

namespace {

struct PinCheckInfo {
    const char* name;
    const char* mcu_name;
    const char* header_name;
    uint32_t    pin;
    bool        is_output_driver;
};

constexpr PinCheckInfo ALL_PINS[] = {
    { "LED_PC13",  "PC13", "LED",  PIN_LED_STATUS, true  },
    { "BTN_USER",  "PA2",  "OPT",  PIN_BTN_USER,   false },
    { "MOT_STBY",  "PB0",  "PB0",  PIN_MOTOR_STBY, true  },
    { "MOT_PWMA",  "PB6",  "TIM4", PIN_MOTOR_PWMA, true  },
    { "MOT_AIN1",  "PB12", "PB12", PIN_MOTOR_AIN1, true  },
    { "MOT_AIN2",  "PB13", "PB13", PIN_MOTOR_AIN2, true  },
    { "MOT_PWMB",  "PB7",  "TIM4", PIN_MOTOR_PWMB, true  },
    { "MOT_BIN1",  "PB14", "PB14", PIN_MOTOR_BIN1, true  },
    { "MOT_BIN2",  "PB15", "PB15", PIN_MOTOR_BIN2, true  },
    { "ENC_L_A",   "PA0",  "TIM2", PIN_ENC_L_A,    false },
    { "ENC_L_B",   "PA1",  "TIM2", PIN_ENC_L_B,    false },
    { "ENC_R_A",   "PA6",  "TIM3", PIN_ENC_R_A,    false },
    { "ENC_R_B",   "PA7",  "TIM3", PIN_ENC_R_B,    false },
    { "LINE_S1",   "PB5",  "FT",   PIN_LINE_S1,    false },
    { "LINE_S2",   "PB8",  "FT",   PIN_LINE_S2,    false },
    { "LINE_S3",   "PB9",  "FT",   PIN_LINE_S3,    false },
    { "LINE_S4",   "PB10", "FT",   PIN_LINE_S4,    false },
    { "LINE_S5",   "PB11", "FT",   PIN_LINE_S5,    false },
    { "LINE_SLP",  "PA8",  "FT",   PIN_LINE_SLP,   false },
    { "LINE_NEAR", "PB1",  "3V3",  PIN_LINE_NEAR,  false },
};

void drain_serial_input() {
    delay(30);
    while (Serial.available() > 0) {
        (void)Serial.read();
    }
}

bool user_requested_abort() {
    if (Serial.available() > 0) {
        drain_serial_input();
        return true;
    }
    return false;
}

bool delay_or_abort(uint32_t ms) {
    const uint32_t start = millis();
    while ((millis() - start) < ms) {
        if (user_requested_abort()) {
            return true;
        }
        delay(5);
    }
    return false;
}

void format_bits_str(const bool s[5], char* out_buf) {
    for (uint8_t i = 0U; i < 5U; ++i) {
        out_buf[i] = s[i] ? '1' : '0';
    }
    out_buf[5] = '\0';
}

void restore_all_peripherals() {
    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
    pinMode(PIN_BTN_USER, INPUT_PULLUP);
    motor_init();
    encoder_init();
    line_sensor_init();
    i2c_bus_init();
    (void)tof_init();
    (void)oled_init();
}

void run_single_motor_sweep(const char* label, bool is_left) {
    constexpr int8_t STEPS[] = { 15, 25, 35, 50, 65, 0, -25, -45, -65 };
    char line_buf[128];

    Serial.print("\r\n--- Sweeping ");
    Serial.print(label);
    Serial.println(" Motor (send any key to abort) ---");

    for (size_t i = 0; i < sizeof(STEPS) / sizeof(STEPS[0]); ++i) {
        const float cmd = static_cast<float>(STEPS[i]);
        encoder_reset();

        if (is_left) {
            motor_set_pwm(cmd, 0.0f);
        } else {
            motor_set_pwm(0.0f, cmd);
        }

        if (delay_or_abort(500U)) {
            motor_coast();
            Serial.println("[ABORTED]");
            return;
        }

        encoder_update(500U);
        const int32_t cnt = is_left ? encoder_get_count_left() : encoder_get_count_right();
        const float   rpm = is_left ? encoder_get_rpm_left()   : encoder_get_rpm_right();

        snprintf(line_buf, sizeof(line_buf),
                 "  Cmd=%+4d%% (applied %+6.1f%%) -> dTicks=%+6ld | RPM=%+7.1f",
                 static_cast<int>(STEPS[i]),
                 static_cast<double>(is_left ? motor_get_last_left() : motor_get_last_right()),
                 static_cast<long>(cnt),
                 static_cast<double>(rpm));
        Serial.println(line_buf);
    }

    Serial.println("  Applying active SHORT BRAKE for 300 ms...");
    motor_brake();
    delay(300);
    motor_coast();
}

}  // namespace

void test_print_info() {
    char buf[160];
    const TofData& tof = tof_get_data();
    const char* fmode = (g_cfg.finish_mode == FINISH_MODE_SOLID) ? "SOLID"
                        : ((g_cfg.finish_mode == FINISH_MODE_BORDER) ? "BORDER" : "AUTO");

    Serial.println("\r\n================ SYSTEM INFO ================");
    Serial.println("Board        : STM32F103C8T6 Blue Pill (128 KiB Flash / 20 KiB RAM)");
    Serial.println("Battery      : LiPo 2S 7.4V (8.4V full) -> Buck 3.3V logic + TB6612 VM");
    snprintf(buf, sizeof(buf), "CPU Clock    : %.2f MHz | Loop: %lu ms (%lu Hz)",
             static_cast<double>(SystemCoreClock) / 1000000.0,
             static_cast<unsigned long>(CONTROL_PERIOD_MS),
             static_cast<unsigned long>(1000UL / CONTROL_PERIOD_MS));
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Motor PWM    : %lu Hz (TIM4 PB6/PB7) | STBY=%s | Max=%.0f%%",
             static_cast<unsigned long>(PWM_FREQ_HZ),
             motor_get_stby() ? "ON" : "OFF",
             static_cast<double>(g_cfg.pwm_max_percent));
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Encoders     : CPR=%.1f | Wheel=%.1f mm | Inv L=%d R=%d | RPM win=20ms",
             static_cast<double>(g_cfg.enc_cpr),
             static_cast<double>(g_cfg.wheel_diameter_mm),
             g_cfg.enc_l_invert ? 1 : 0, g_cfg.enc_r_invert ? 1 : 0);
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Line BFD1000 : S1..S5=PB5,PB8,PB9,PA4,PA5 | SLP=PA8 NEAR=PB1");
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Sensor Polar : Line=%s | SLP=%s | NEAR=%s",
             g_cfg.line_active_high ? "ACTIVE_HIGH" : "ACTIVE_LOW",
             g_cfg.slp_active_high  ? "ACTIVE_HIGH" : "ACTIVE_LOW",
             g_cfg.near_active_high ? "ACTIVE_HIGH" : "ACTIVE_LOW");
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "I2C2 PB10/11 : VL53L1X=%s (%umm) | OLED=%s (%s)",
             tof.online ? "ONLINE" : "OFFLINE",
             static_cast<unsigned>(tof.distance_mm),
             oled_is_online() ? "ONLINE" : "OFFLINE",
             g_cfg.oled_sh1106 ? "SH1106" : "SSD1306");
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "PID (D=20ms) : Base=%.1f%% | Kp=%.2f Ki=%.2f Kd=%.2f",
             static_cast<double>(g_cfg.base_pwm),
             static_cast<double>(g_cfg.kp),
             static_cast<double>(g_cfg.ki),
             static_cast<double>(g_cfg.kd));
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Thresholds   : Gap=%.0fmm | Inv=%.0fmm/%ucy | Fin=%s(%.0f/%.0fmm) | Obs=%umm(%s)",
             static_cast<double>(g_cfg.gap_hold_dist_mm),
             static_cast<double>(g_cfg.invert_confirm_mm),
             static_cast<unsigned>(g_cfg.invert_confirm_cycles),
             fmode,
             static_cast<double>(g_cfg.finish_solid_mm),
             static_cast<double>(g_cfg.finish_enter_mm),
             static_cast<unsigned>(g_cfg.obs_trigger_mm),
             g_cfg.obs_avoid_enabled ? (g_cfg.obs_avoid_side < 0 ? "AVOID-L" : "AVOID-R") : "STOP");
    Serial.println(buf);

    snprintf(buf, sizeof(buf), "Sim Mode     : Virtual=%s | BenchMotors=%s | Log=%s",
             line_sensor_is_sim() ? "ON" : "OFF",
             g_cfg.sim_bench_motors ? "ON" : "OFF",
             g_cfg.log_enabled ? "ON" : "OFF");
    Serial.println(buf);
    Serial.println("=============================================");
}

void test_scan_pins() {
    char buf[128];

    motor_coast();
    motor_set_stby(false);
    delay(10);

    Serial.println("\r\n================== GPIO & PIN HEALTH SCAN (22 PINS) ==================");
    Serial.println("Pin Name   | MCU  | Note   | Probe Result     | Assessment");
    Serial.println("-----------+------+--------+------------------+-----------------------------");

    for (size_t i = 0; i < sizeof(ALL_PINS) / sizeof(ALL_PINS[0]); ++i) {
        const PinCheckInfo& p = ALL_PINS[i];

        if (p.is_output_driver) {
            pinMode(p.pin, OUTPUT);
            digitalWrite(p.pin, LOW);
            delayMicroseconds(50);
            const int rd_low = digitalRead(p.pin);

            digitalWrite(p.pin, HIGH);
            delayMicroseconds(50);
            const int rd_high = digitalRead(p.pin);

            digitalWrite(p.pin, LOW);

            const char* assess = "OK (Output toggles L/H)";
            if (rd_low != LOW && rd_high != HIGH) {
                assess = "FAULT (Read mismatch)";
            } else if (rd_low != LOW) {
                assess = "FAULT: Shorted to 3V3/5V";
            } else if (rd_high != HIGH) {
                assess = "FAULT: Shorted to GND";
            }

            snprintf(buf, sizeof(buf), "%-10s | %-4s | %-6s | OUT L=%d H=%d      | %s",
                     p.name, p.mcu_name, p.header_name, rd_low, rd_high, assess);
            Serial.println(buf);
        } else {
            pinMode(p.pin, INPUT_PULLUP);
            delayMicroseconds(100);
            const int rd_pu = digitalRead(p.pin);

            pinMode(p.pin, INPUT_PULLDOWN);
            delayMicroseconds(100);
            const int rd_pd = digitalRead(p.pin);

            const char* assess = "OK (GPIO High-Z / Float)";
            if (rd_pu == HIGH && rd_pd == LOW) {
                assess = "OK (Free High-Z, PU/PD ok)";
            } else if (rd_pu == LOW && rd_pd == LOW) {
                assess = "Ext Driven LOW (or GND)";
            } else if (rd_pu == HIGH && rd_pd == HIGH) {
                assess = "Ext Driven HIGH (Pull-up/3V3)";
            } else {
                assess = "WARN: Oscillating / Conflict";
            }

            snprintf(buf, sizeof(buf), "%-10s | %-4s | %-6s | PU=%d  PD=%d       | %s",
                     p.name, p.mcu_name, p.header_name, rd_pu, rd_pd, assess);
            Serial.println(buf);
        }
    }

    restore_all_peripherals();

    Serial.println("======================================================================");
    Serial.println("Note: 'Ext Driven HIGH' is normal on I2C2 PB10/PB11 (external pull-up)");
    Serial.println("or attached sensors. Timers, I2C2, VL53L1X & OLED restored.");
}

#ifdef SWD_PIN_TEST
volatile char g_swd_report[2048] = {0};

void test_run_swd_diag() {
    motor_coast();
    motor_set_stby(false);
    delay(10);

    char* dst = const_cast<char*>(g_swd_report);
    size_t rem = sizeof(g_swd_report) - 1U;
    int n = snprintf(dst, rem,
                     "DIAG_OK\n=== BLUE PILL PIN HEALTH SCAN (22 PINS) ===\n"
                     "Pin Name   | MCU  | Note   | Probe Result     | Assessment\n"
                     "-----------+------+--------+------------------+-----------------------------\n");
    if (n > 0 && static_cast<size_t>(n) < rem) {
        dst += n;
        rem -= static_cast<size_t>(n);
    }

    for (size_t i = 0; i < sizeof(ALL_PINS) / sizeof(ALL_PINS[0]); ++i) {
        const PinCheckInfo& p = ALL_PINS[i];
        if (p.is_output_driver) {
            pinMode(p.pin, OUTPUT);
            digitalWrite(p.pin, LOW);
            delayMicroseconds(50);
            const int rd_low = digitalRead(p.pin);
            digitalWrite(p.pin, HIGH);
            delayMicroseconds(50);
            const int rd_high = digitalRead(p.pin);
            digitalWrite(p.pin, LOW);

            const char* assess = "OK (Output toggles L/H)";
            if (rd_low != LOW && rd_high != HIGH) {
                assess = "FAULT (Read mismatch)";
            } else if (rd_low != LOW) {
                assess = "FAULT: Shorted to 3V3/5V";
            } else if (rd_high != HIGH) {
                assess = "FAULT: Shorted to GND";
            }
            n = snprintf(dst, rem, "%-10s | %-4s | %-6s | OUT L=%d H=%d      | %s\n",
                         p.name, p.mcu_name, p.header_name, rd_low, rd_high, assess);
        } else {
            pinMode(p.pin, INPUT_PULLUP);
            delayMicroseconds(100);
            const int rd_pu = digitalRead(p.pin);
            pinMode(p.pin, INPUT_PULLDOWN);
            delayMicroseconds(100);
            const int rd_pd = digitalRead(p.pin);

            const char* assess = "OK (Free High-Z, PU/PD ok)";
            if (rd_pu == LOW && rd_pd == LOW) {
                assess = "Ext Driven LOW (or GND)";
            } else if (rd_pu == HIGH && rd_pd == HIGH) {
                assess = "Ext Driven HIGH (Pull-up/3V3)";
            } else if (rd_pu != HIGH || rd_pd != LOW) {
                assess = "WARN: Oscillating / Conflict";
            }
            n = snprintf(dst, rem, "%-10s | %-4s | %-6s | PU=%d  PD=%d       | %s\n",
                         p.name, p.mcu_name, p.header_name, rd_pu, rd_pd, assess);
        }
        if (n > 0 && static_cast<size_t>(n) < rem) {
            dst += n;
            rem -= static_cast<size_t>(n);
        }
    }

    restore_all_peripherals();

    const LineSensorData sen = line_sensor_read(false);
    const TofData& tof       = tof_get_data();
    snprintf(dst, rem,
             "LINE RAW: S1=%d S2=%d S3=%d S4=%d S5=%d SLP=%d NEAR=%d | TOF=%d OLED=%d\n"
             "DIAG_END\n",
             sen.raw_s[0] ? 1 : 0, sen.raw_s[1] ? 1 : 0, sen.raw_s[2] ? 1 : 0,
             sen.raw_s[3] ? 1 : 0, sen.raw_s[4] ? 1 : 0,
             (digitalRead(PIN_LINE_SLP) == HIGH) ? 1 : 0,
             (digitalRead(PIN_LINE_NEAR) == HIGH) ? 1 : 0,
             tof.online ? 1 : 0,
             oled_is_online() ? 1 : 0);
}
#endif

void test_monitor_button() {
    drain_serial_input();
    Serial.println("\r\n[BTN TEST] Press user button (PA2->GND) or bumper SLP (PA8).");
    Serial.println("Send ANY key over Serial to exit.");

    int prev_btn = digitalRead(PIN_BTN_USER);
    int prev_slp = digitalRead(PIN_LINE_SLP);
    Serial.print("Initial -> BTN(PA2)=");
    Serial.print(prev_btn == LOW ? "PRESSED" : "RELEASED");
    Serial.print(" | SLP_RAW(PA8)=");
    Serial.println(prev_slp);

    while (!user_requested_abort()) {
        const int btn = digitalRead(PIN_BTN_USER);
        const int slp = digitalRead(PIN_LINE_SLP);

        if (btn != prev_btn) {
            delay(20);
            if (digitalRead(PIN_BTN_USER) == btn) {
                prev_btn = btn;
                Serial.print("[EVENT] BTN (PA2): ");
                Serial.println(btn == LOW ? "PRESSED" : "RELEASED");
            }
        }
        if (slp != prev_slp) {
            delay(20);
            if (digitalRead(PIN_LINE_SLP) == slp) {
                prev_slp = slp;
                Serial.print("[EVENT] SLP (PA8) raw=");
                Serial.println(slp);
            }
        }
        delay(5);
    }
    Serial.println("[BTN TEST] Exited.");
}

void test_monitor_line() {
    drain_serial_input();
    Serial.println("\r\n[LINE TEST] Slide a black line across S1..S5 (PB5,PB8,PB9,PA4,PA5), test SLP & NEAR.");
    Serial.println("Send ANY key over Serial to exit.");

    char raw_str[6];
    char norm_str[6];
    char buf[128];

    while (!user_requested_abort()) {
        const LineSensorData sen = line_sensor_read(false);
        format_bits_str(sen.raw_s, raw_str);
        format_bits_str(sen.s, norm_str);

        float err = 0.0f;
        if (sen.active_count > 0U) {
            float sum = 0.0f;
            for (uint8_t i = 0U; i < 5U; ++i) {
                if (sen.s[i]) {
                    sum += LINE_WEIGHTS[i];
                }
            }
            err = sum / static_cast<float>(sen.active_count);
        }

        snprintf(buf, sizeof(buf),
                 "RAW:[%s] LINE:[%s] | SLP=%d NEAR=%d | cnt=%u | pos=%+5.2f%s",
                 raw_str, norm_str,
                 sen.slp_triggered ? 1 : 0,
                 sen.near_triggered ? 1 : 0,
                 static_cast<unsigned>(sen.active_count),
                 static_cast<double>(err),
                 sen.is_simulated ? " [SIM]" : "");
        Serial.println(buf);

        if (delay_or_abort(100U)) {
            break;
        }
    }
    Serial.println("[LINE TEST] Exited.");
}

void test_monitor_tof() {
    drain_serial_input();
    i2c_bus_scan();

    if (!tof_get_data().online) {
        Serial.println("[TOF TEST] Initializing VL53L1X (TOF400C) on I2C2 (PB10/PB11)...");
        if (!tof_init()) {
            Serial.println("[TOF TEST] VL53L1X not responding at 0x29. Check 3.3V/GND/SCL=PB10/SDA=PB11.");
            return;
        }
    }

    Serial.println("[TOF TEST] Live VL53L1X stream (10 Hz). Place 20x20x50mm target in front.");
    Serial.println("Send ANY key over Serial to exit.");

    char buf[128];
    while (!user_requested_abort()) {
        const uint32_t now_ms = millis();
        tof_poll_step(now_ms);
        const TofData& tof = tof_get_data();

        snprintf(buf, sizeof(buf),
                 "[TOF400C] online=%d valid=%d | dist=%4u mm (raw=%4u mm) | status=%2u | poll=%lu us | trig(%umm)=%d",
                 tof.online ? 1 : 0,
                 tof.valid ? 1 : 0,
                 static_cast<unsigned>(tof.distance_mm),
                 static_cast<unsigned>(tof.raw_mm),
                 static_cast<unsigned>(tof.range_status),
                 static_cast<unsigned long>(tof.last_poll_us),
                 static_cast<unsigned>(g_cfg.obs_trigger_mm),
                 tof_obstacle_detected(g_cfg.obs_trigger_mm) ? 1 : 0);
        Serial.println(buf);

        if (delay_or_abort(100U)) {
            break;
        }
    }
    Serial.println("[TOF TEST] Exited.");
}

void test_motor_sweep() {
    drain_serial_input();
    Serial.println("\r\n[MOTOR SWEEP] WARNING: Lift robot off ground! Motors will spin.");
    Serial.println("Starting in 2 seconds (send any key to cancel)...");
    if (delay_or_abort(2000U)) {
        Serial.println("[MOTOR SWEEP] Cancelled.");
        return;
    }

    motor_set_stby(true);
    run_single_motor_sweep("LEFT (TB6612 Ch A)", true);
    if (!user_requested_abort()) {
        run_single_motor_sweep("RIGHT (TB6612 Ch B)", false);
    }
    motor_coast();
    motor_set_stby(false);
    Serial.println("[MOTOR SWEEP] Done. STBY set to OFF.");
}

void test_monitor_encoder() {
    drain_serial_input();
    encoder_reset();
    Serial.println("\r\n[ENCODER TEST] Rotate left & right wheels 1 full turn by hand.");
    Serial.println("Send ANY key over Serial to exit.");

    char buf[160];
    uint32_t last_ms = millis();

    while (!user_requested_abort()) {
        if (delay_or_abort(100U)) {
            break;
        }
        const uint32_t now_ms = millis();
        const uint32_t dt_ms  = now_ms - last_ms;
        last_ms = now_ms;

        encoder_update(dt_ms);
        const int32_t cl = encoder_get_count_left();
        const int32_t cr = encoder_get_count_right();
        const float   rl = (g_cfg.enc_cpr > 0.0f) ? (static_cast<float>(cl) / g_cfg.enc_cpr) : 0.0f;
        const float   rr = (g_cfg.enc_cpr > 0.0f) ? (static_cast<float>(cr) / g_cfg.enc_cpr) : 0.0f;

        snprintf(buf, sizeof(buf),
                 "L:%+7ld (%+5.2frev %+6.1fmm %+6.1fRPM) | R:%+7ld (%+5.2frev %+6.1fmm %+6.1fRPM)",
                 static_cast<long>(cl), static_cast<double>(rl),
                 static_cast<double>(encoder_get_distance_left_mm()),
                 static_cast<double>(encoder_get_rpm_left()),
                 static_cast<long>(cr), static_cast<double>(rr),
                 static_cast<double>(encoder_get_distance_right_mm()),
                 static_cast<double>(encoder_get_rpm_right()));
        Serial.println(buf);
    }
    Serial.println("[ENCODER TEST] Exited.");
}

void test_rpm_balance() {
    drain_serial_input();
    Serial.println("\r\n[RPM BALANCE] WARNING: Lift robot off ground! Testing 30%, 50%, 75% PWM.");
    Serial.println("Starting in 2 seconds (send any key to cancel)...");
    if (delay_or_abort(2000U)) {
        Serial.println("[RPM BALANCE] Cancelled.");
        return;
    }

    constexpr float LEVELS[] = { 30.0f, 50.0f, 75.0f };
    char buf[128];

    motor_set_stby(true);
    Serial.println("PWM%  | Ticks_L | Ticks_R | RPM_L   | RPM_R   | Diff (L-R)%");
    Serial.println("------+---------+---------+---------+---------+------------");

    for (size_t i = 0; i < sizeof(LEVELS) / sizeof(LEVELS[0]); ++i) {
        const float target = (LEVELS[i] > g_cfg.pwm_max_percent)
                                 ? g_cfg.pwm_max_percent
                                 : LEVELS[i];

        motor_set_pwm(target, target);
        if (delay_or_abort(500U)) {
            motor_coast();
            motor_set_stby(false);
            Serial.println("[ABORTED]");
            return;
        }

        encoder_reset();
        const uint32_t t0 = millis();
        if (delay_or_abort(1000U)) {
            motor_coast();
            motor_set_stby(false);
            Serial.println("[ABORTED]");
            return;
        }
        const uint32_t dt_ms = millis() - t0;
        encoder_update(dt_ms);

        const int32_t tl    = encoder_get_count_left();
        const int32_t tr    = encoder_get_count_right();
        const float   rpm_l = encoder_get_rpm_left();
        const float   rpm_r = encoder_get_rpm_right();
        const float   avg   = 0.5f * (fabsf(rpm_l) + fabsf(rpm_r));
        const float   diff  = (avg > 1.0f) ? (((rpm_l - rpm_r) / avg) * 100.0f) : 0.0f;

        snprintf(buf, sizeof(buf),
                 "%4.0f%% | %+7ld | %+7ld | %+7.1f | %+7.1f | %+6.1f%%",
                 static_cast<double>(target),
                 static_cast<long>(tl),
                 static_cast<long>(tr),
                 static_cast<double>(rpm_l),
                 static_cast<double>(rpm_r),
                 static_cast<double>(diff));
        Serial.println(buf);
    }

    motor_brake();
    delay(250);
    motor_coast();
    motor_set_stby(false);
    Serial.println("[RPM BALANCE] Done. STBY set to OFF.");
}

namespace {

void run_single_one_rev(bool is_left, int32_t target_ticks) {
    const char* name = is_left ? "LEFT" : "RIGHT";
    constexpr float TEST_PWM = 30.0f;
    constexpr uint32_t TIMEOUT_MS = 3000U;

    encoder_reset();
    motor_set_stby(true);
    if (is_left) {
        motor_set_pwm(TEST_PWM, 0.0f);
    } else {
        motor_set_pwm(0.0f, TEST_PWM);
    }

    const uint32_t start_ms = millis();
    uint32_t last_ms = start_ms;
    bool reached = false;
    bool aborted = false;

    while ((millis() - start_ms) < TIMEOUT_MS) {
        if (delay_or_abort(5U)) {
            aborted = true;
            break;
        }
        const uint32_t now_ms = millis();
        const uint32_t dt_ms  = now_ms - last_ms;
        last_ms = now_ms;

        encoder_update(dt_ms);
        const int32_t cnt = is_left ? encoder_get_count_left() : encoder_get_count_right();
        const int32_t abs_cnt = (cnt < 0) ? -cnt : cnt;
        if (abs_cnt >= target_ticks) {
            reached = true;
            break;
        }
    }

    const uint32_t elapsed_ms = millis() - start_ms;
    motor_brake();
    delay(150);
    encoder_update(150U);
    motor_coast();
    motor_set_stby(false);

    const int32_t final_cnt = is_left ? encoder_get_count_left() : encoder_get_count_right();
    const float actual_rev = (g_cfg.enc_cpr > 0.0f)
                                 ? (static_cast<float>(final_cnt) / g_cfg.enc_cpr)
                                 : 0.0f;

    char buf[160];
    if (aborted) {
        snprintf(buf, sizeof(buf), "[1-REV %s] ABORTED at %ld ticks (%.2f rev).",
                 name, static_cast<long>(final_cnt), static_cast<double>(actual_rev));
    } else if (reached) {
        const int32_t abs_final = (final_cnt < 0) ? -final_cnt : final_cnt;
        snprintf(buf, sizeof(buf),
                 "[1-REV %s] OK in %lu ms | ticks=%+ld / %ld (%.2f rev, overshoot=%+ld ticks)",
                 name, static_cast<unsigned long>(elapsed_ms),
                 static_cast<long>(final_cnt), static_cast<long>(target_ticks),
                 static_cast<double>(actual_rev),
                 static_cast<long>(abs_final - target_ticks));
    } else {
        snprintf(buf, sizeof(buf),
                 "[1-REV %s] TIMEOUT (%lu ms) | ticks=%+ld / %ld (%.2f rev) - check encoder/VM!",
                 name, static_cast<unsigned long>(TIMEOUT_MS),
                 static_cast<long>(final_cnt), static_cast<long>(target_ticks),
                 static_cast<double>(actual_rev));
    }
    Serial.println(buf);
}

}  // namespace

void test_one_rev(char which) {
    drain_serial_input();
    const int32_t target_ticks = static_cast<int32_t>(lroundf(g_cfg.enc_cpr));
    if (target_ticks <= 0) {
        Serial.println("[1-REV] Invalid enc_cpr.");
        return;
    }

    Serial.print("\r\n[1-REV TEST] WARNING: Lift robot off ground! Target = ");
    Serial.print(target_ticks);
    Serial.println(" ticks (1.00 rev) at 30% PWM.");
    Serial.println("Mark wheel with tape to verify 1 full turn. Starting in 2s (any key to cancel)...");
    if (delay_or_abort(2000U)) {
        Serial.println("[1-REV TEST] Cancelled.");
        return;
    }

    if (which == 'L' || which == 'B') {
        run_single_one_rev(true, target_ticks);
    }
    if (!user_requested_abort() && (which == 'R' || which == 'B')) {
        if (which == 'B') {
            delay_or_abort(400U);
        }
        if (!user_requested_abort()) {
            run_single_one_rev(false, target_ticks);
        }
    }
    Serial.println("[1-REV TEST] Done. STBY set to OFF.");
}
