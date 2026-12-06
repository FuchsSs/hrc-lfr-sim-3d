#include <Arduino.h>
#include <ctype.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bringup_test.h"
#include "config.h"
#include "controller.h"
#include "encoder.h"
#include "flight_log.h"
#include "i2c_bus.h"
#include "line_sensor.h"
#include "motor.h"
#include "oled_ui.h"
#include "pins.h"
#include "sim_scenarios.h"
#include "test_suite.h"
#include "tof_sensor.h"

RuntimeConfig g_cfg;

#ifdef RUN_ONLY_64K

volatile uint32_t g_swd_cmd = 0U;          // 1=START, 2=STOP, 3=ZERO, 4..8=REV/TURN, 9=SPD, 10=KP*10, 11=KD*10, 12=PIV, 13=INV_LINE, 14=TOG_FIN
volatile uint32_t g_swd_pwm = 10U;         // % PWM lenh cho REV / TURN / BASE_PWM
volatile uint32_t g_swd_cpr = 808U;        // Muc tieu so xung cho 1 vong (808)
volatile uint32_t g_swd_deg = 90U;         // Goc quay muc tieu (do) cho TURN_L / TURN_R
volatile uint32_t g_swd_arg = 0U;          // Tham so bo sung cho KP*10, KD*10, PIVOT_PWM
volatile char     g_swd_tel[160] = {0};    // Live telemetry line readable over SWD

namespace {
uint32_t s_last_ctrl_ms      = 0U;
uint32_t s_last_tel_ms       = 0U;
uint32_t s_hold_tel_until_ms = 0U;
uint32_t s_run_start_ms      = 0U;

void run_one_rev_64k(bool do_left, bool do_right) {
    controller_stop();
    encoder_reset();
    s_hold_tel_until_ms = 0U;
    snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
             "REV_RUN|S=00000|err=0|L=0|R=0|rpmL=0|rpmR=0|d=0");

    float pwm = static_cast<float>(g_swd_pwm);
    if (pwm < 5.0f) pwm = 5.0f;
    if (pwm > 65.0f) pwm = 65.0f;
    const int32_t target = (g_swd_cpr > 50U) ? static_cast<int32_t>(g_swd_cpr)
                                             : static_cast<int32_t>(CAL_ENC_CPR);

    motor_set_stby(true);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);

    const uint32_t t_start = millis();
    uint32_t last_enc      = t_start;
    bool done_l            = !do_left;
    bool done_r            = !do_right;
    bool aborted           = false;

    while ((!done_l || !done_r) && ((millis() - t_start) < 4500U)) {
        const uint32_t now = millis();
        if ((now - last_enc) >= CONTROL_PERIOD_MS) {
            encoder_update(now - last_enc);
            last_enc = now;
        }
        const int32_t cl = labs(encoder_get_count_left());
        const int32_t cr = labs(encoder_get_count_right());
        if (do_left && cl >= target)  done_l = true;
        if (do_right && cr >= target) done_r = true;

        motor_set_pwm(done_l ? 0.0f : pwm, done_r ? 0.0f : pwm);
        if (g_swd_cmd == 2U) {
            g_swd_cmd = 0U;
            aborted = true;
            break;
        }
        delay(2);
    }

    motor_brake();
    delay(150);
    // Cap nhat not xung quan tinh luc phanh
    encoder_update(150U);
    motor_coast();
    motor_set_stby(false);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);

    const char* tag = aborted ? "REV_STOP" : ((done_l && done_r) ? "REV_DONE" : "REV_TOUT");
    snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
             "%s|S=00000|err=0|L=%d|R=%d|rpmL=%ld|rpmR=%ld|d=%ld",
             tag,
             static_cast<int>(pwm * 10.0f), static_cast<int>(target),
             static_cast<long>(encoder_get_count_left()),
             static_cast<long>(encoder_get_count_right()),
             static_cast<long>(encoder_get_distance_avg_mm()));
    s_hold_tel_until_ms = millis() + 2500U;
}

void run_turn_64k(int8_t dir) {
    controller_stop();
    encoder_reset();
    s_hold_tel_until_ms = 0U;
    snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
             "TURN_RUN|S=00000|err=0|L=0|R=0|rpmL=0|rpmR=0|d=0");

    float pwm = static_cast<float>(g_swd_pwm);
    if (pwm < 5.0f) pwm = 5.0f;
    if (pwm > 50.0f) pwm = 50.0f;
    const float target_deg = (g_swd_deg >= 5U && g_swd_deg <= 720U)
                                 ? static_cast<float>(g_swd_deg)
                                 : 90.0f;

    motor_set_stby(true);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);

    const uint32_t t_start = millis();
    uint32_t last_enc      = t_start;
    bool aborted           = false;
    bool reached           = false;

    while ((millis() - t_start) < 6000U) {
        const uint32_t now = millis();
        if ((now - last_enc) >= CONTROL_PERIOD_MS) {
            encoder_update(now - last_enc);
            last_enc = now;
        }
        const float dl = encoder_get_distance_left_mm();
        const float dr = encoder_get_distance_right_mm();
        // +CCW (left) when dr > dl, -CW (right) when dl > dr
        const float yaw_deg = (dr - dl) / ROBOT_TRACK_WIDTH_MM * 57.29578f;
        const float progress_deg = (dir < 0) ? yaw_deg : -yaw_deg;
        if (progress_deg >= target_deg) {
            reached = true;
            break;
        }

        motor_set_pwm((dir < 0) ? -pwm : pwm, (dir < 0) ? pwm : -pwm);
        if (g_swd_cmd == 2U) {
            g_swd_cmd = 0U;
            aborted = true;
            break;
        }
        delay(2);
    }

    motor_brake();
    delay(150);
    encoder_update(150U);
    motor_coast();
    motor_set_stby(false);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);

    const float final_yaw = (encoder_get_distance_right_mm() - encoder_get_distance_left_mm()) /
                            ROBOT_TRACK_WIDTH_MM * 57.29578f;
    const char* tag = aborted ? "TURN_STOP"
                              : (!reached ? "TURN_TOUT" : ((dir < 0) ? "TURN_L_OK" : "TURN_R_OK"));
    snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
             "%s|S=00000|err=%d|L=%d|R=%d|rpmL=%ld|rpmR=%ld|d=%d",
             tag,
             static_cast<int>(final_yaw * 100.0f),
             static_cast<int>(pwm * 10.0f),
             static_cast<int>(target_deg * 10.0f),
             static_cast<long>(encoder_get_count_left()),
             static_cast<long>(encoder_get_count_right()),
             static_cast<int>(ROBOT_TRACK_WIDTH_MM + 0.5f));
    s_hold_tel_until_ms = millis() + 2500U;
}

void run_wheel_pid_test_64k() {
    controller_stop();
    encoder_reset();
    motor_wheel_pid_reset();
    s_hold_tel_until_ms = 0U;

    float cmd = static_cast<float>(g_swd_pwm);
    if (cmd < 5.0f) cmd = 5.0f;
    if (cmd > 40.0f) cmd = 40.0f;

    const bool prev_wpid = g_cfg.wheel_pid_enabled;
    g_cfg.wheel_pid_enabled = true;
    motor_set_stby(true);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);

    const uint32_t t_start = millis();
    uint32_t last_ctrl     = t_start;
    bool aborted           = false;

    while ((millis() - t_start) < 2500U) {
        const uint32_t now = millis();
        if ((now - last_ctrl) >= CONTROL_PERIOD_MS) {
            const uint32_t dt = now - last_ctrl;
            last_ctrl = now;
            encoder_update(dt);
            motor_set_pwm(cmd, cmd);
        }
        if (g_swd_cmd == 2U) {
            g_swd_cmd = 0U;
            aborted = true;
            break;
        }
        delay(1);
    }

    const int rpm_l = static_cast<int>(encoder_get_rpm_left());
    const int rpm_r = static_cast<int>(encoder_get_rpm_right());
    const int app_l = static_cast<int>(motor_get_applied_left() * 10.0f);
    const int app_r = static_cast<int>(motor_get_applied_right() * 10.0f);
    const long cl   = static_cast<long>(encoder_get_count_left());
    const long cr   = static_cast<long>(encoder_get_count_right());

    motor_brake();
    delay(150);
    motor_coast();
    motor_set_stby(false);
    g_cfg.wheel_pid_enabled = prev_wpid;
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);

    const int tgt_rpm = static_cast<int>(cmd * (g_cfg.wheel_max_rpm / g_cfg.pwm_max_percent));
    snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
             "%s|RAW=00000|S=00000|e=%d|H=-|L=%d|R=%d|rpmL=%d|rpmR=%d|d=%ld|p=%ld,%ld",
             aborted ? "WPID_STOP" : "WPID_OK",
             tgt_rpm, app_l, app_r, rpm_l, rpm_r,
             static_cast<long>(cl - cr), cl, cr);
    s_hold_tel_until_ms = millis() + 3000U;
}

void update_led_64k(uint32_t now_ms) {
    const RobotState st = controller_get_telemetry().state;
    bool led_on = false;
    if (st == STATE_IDLE) {
        led_on = ((now_ms % 1000U) < 500U);
    } else if (st == STATE_FOLLOW || st == STATE_INVERTED_FOLLOW ||
               st == STATE_CROSS_OR_FINISH || st == STATE_FINISH_APPROACH) {
        led_on = true;
    } else if (st == STATE_GAP_HOLD || st == STATE_SEARCH_LEFT || st == STATE_SEARCH_RIGHT) {
        led_on = ((now_ms % 200U) < 100U);
    } else {
        const uint32_t phase = now_ms % 1000U;
        led_on = (phase < 100U) || (phase >= 200U && phase < 300U);
    }
    digitalWrite(PIN_LED_STATUS, led_on ? LED_STATUS_ON : LED_STATUS_OFF);
}
}  // namespace

void setup() {
    config_init_defaults();
    g_cfg.tof_enabled           = false;
    g_cfg.oled_enabled          = false;
    g_cfg.ignore_obs_sensors    = true;
    // v5: 5 cam bien S1..S5 + nhanh hon nhe (base_pwm 12%) + dung giua o 220mm + hop den 125s
    g_cfg.ignore_s5             = false;
    g_cfg.wheel_pid_enabled     = true;    // Closed-loop PI theo encoder RPM cho tung banh (di thang & quay chuan)
    g_cfg.base_pwm              = 12.0f;   // Nhanh hon ~20% so voi 10%, van dam bao bam muot cua R80
    g_cfg.kp                    = 8.5f;    // Can doi cho toc do 12%
    g_cfg.kd                    = 6.5f;    // Giam chan chong lac
    g_cfg.pivot_pwm             = 11.0f;   // Xoay goc nhanh gon, phanh ham 30ms bat chac vach 18mm
    g_cfg.search_timeout_ms     = 0U;      // Keep U-turn / corner search active until line reacquired
    g_cfg.finish_stop_enabled   = true;    // Stop in hollow Finish box after finish_arm_mm (4500 mm)
    g_cfg.finish_mode           = static_cast<uint8_t>(FINISH_MODE_BORDER);
    g_cfg.finish_arm_mm         = DEFAULT_TRACK_FINISH_ARM;

    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
    pinMode(PIN_BTN_USER, INPUT_PULLUP);

    motor_init();
    encoder_init();
    line_sensor_init();
    controller_init();

    // Bam RESET hoac bat nguon: nhay LED PC13 2 giay roi tu dong chay do line
    for (int i = 0; i < 4; ++i) {
        digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);
        delay(250);
        digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
        delay(250);
    }

    encoder_reset();
    flight_log_reset();
    controller_start(true);

    s_run_start_ms = millis();
    s_last_ctrl_ms = s_run_start_ms;
    s_last_tel_ms  = s_last_ctrl_ms;
}

void loop() {
    const uint32_t now_ms = millis();

    if (g_swd_cmd == 1U) {
        g_swd_cmd = 0U;
        s_hold_tel_until_ms = 0U;
        encoder_reset();
        flight_log_reset();
        s_run_start_ms = now_ms;
        controller_start(true);
    } else if (g_swd_cmd == 2U) {
        g_swd_cmd = 0U;
        s_hold_tel_until_ms = 0U;
        controller_stop();
    } else if (g_swd_cmd == 3U) {
        g_swd_cmd = 0U;
        s_hold_tel_until_ms = 0U;
        encoder_reset();
    } else if (g_swd_cmd == 4U) {
        g_swd_cmd = 0U;
        run_one_rev_64k(true, true);
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 5U) {
        g_swd_cmd = 0U;
        run_one_rev_64k(true, false);
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 6U) {
        g_swd_cmd = 0U;
        run_one_rev_64k(false, true);
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 7U) {
        g_swd_cmd = 0U;
        run_turn_64k(-1);
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 8U) {
        g_swd_cmd = 0U;
        run_turn_64k(1);
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 9U) {
        g_swd_cmd = 0U;
        float sp = static_cast<float>(g_swd_pwm);
        if (sp < 5.0f) sp = 5.0f;
        if (sp > 50.0f) sp = 50.0f;
        g_cfg.base_pwm = sp;
    } else if (g_swd_cmd == 10U) {
        g_swd_cmd = 0U;
        float kp = static_cast<float>(g_swd_arg) * 0.1f;
        if (kp < 0.0f) kp = 0.0f;
        if (kp > 40.0f) kp = 40.0f;
        g_cfg.kp = kp;
    } else if (g_swd_cmd == 11U) {
        g_swd_cmd = 0U;
        float kd = static_cast<float>(g_swd_arg) * 0.1f;
        if (kd < 0.0f) kd = 0.0f;
        if (kd > 40.0f) kd = 40.0f;
        g_cfg.kd = kd;
    } else if (g_swd_cmd == 12U) {
        g_swd_cmd = 0U;
        float pv = static_cast<float>(g_swd_arg);
        if (pv < 8.0f) pv = 8.0f;
        if (pv > 45.0f) pv = 45.0f;
        g_cfg.pivot_pwm = pv;
    } else if (g_swd_cmd == 13U) {
        g_swd_cmd = 0U;
        g_cfg.line_active_high = !g_cfg.line_active_high;
    } else if (g_swd_cmd == 14U) {
        g_swd_cmd = 0U;
        g_cfg.finish_stop_enabled = !g_cfg.finish_stop_enabled;
    } else if (g_swd_cmd == 15U) {
        g_swd_cmd = 0U;
        run_wheel_pid_test_64k();
        s_last_ctrl_ms = millis();
        s_last_tel_ms  = s_last_ctrl_ms;
        return;
    } else if (g_swd_cmd == 16U) {
        g_swd_cmd = 0U;
        float wkp = static_cast<float>(g_swd_arg) * 0.01f;
        if (wkp < 0.0f) wkp = 0.0f;
        if (wkp > 1.0f) wkp = 1.0f;
        g_cfg.wheel_kp = wkp;
    } else if (g_swd_cmd == 17U) {
        g_swd_cmd = 0U;
        float wki = static_cast<float>(g_swd_arg) * 0.01f;
        if (wki < 0.0f) wki = 0.0f;
        if (wki > 5.0f) wki = 5.0f;
        g_cfg.wheel_ki = wki;
    } else if (g_swd_cmd == 18U) {
        g_swd_cmd = 0U;
        g_cfg.wheel_pid_enabled = !g_cfg.wheel_pid_enabled;
        motor_wheel_pid_reset();
    }

    update_led_64k(now_ms);

    if ((now_ms - s_last_ctrl_ms) >= CONTROL_PERIOD_MS) {
        const uint32_t dt_ms = now_ms - s_last_ctrl_ms;
        s_last_ctrl_ms = now_ms;
        encoder_update(dt_ms);
        controller_update(dt_ms, now_ms);
        flight_log_record(now_ms - s_run_start_ms, controller_get_telemetry());
    }

    if ((now_ms - s_last_tel_ms) >= 100U) {
        s_last_tel_ms = now_ms;
        if (s_hold_tel_until_ms != 0U &&
            static_cast<int32_t>(now_ms - s_hold_tel_until_ms) < 0) {
            return;
        }
        s_hold_tel_until_ms = 0U;
        const ControllerTelemetry& tel = controller_get_telemetry();
        const LineSensorData sen = (tel.state == STATE_IDLE) ? line_sensor_read(false) : tel.sensor;
        char rb[6];
        char sb[6];
        for (uint8_t i = 0U; i < 5U; ++i) {
            rb[i] = sen.raw_s[i] ? '1' : '0';
            sb[i] = sen.s[i] ? '1' : '0';
        }
        rb[5] = '\0';
        sb[5] = '\0';
        const char hch     = (tel.corner_hint_dir < 0) ? 'L' : ((tel.corner_hint_dir > 0) ? 'R' : '-');
        const int err_x100 = static_cast<int>(tel.position_error * 100.0f);
        const int pwm_l10  = static_cast<int>(tel.pwm_left * 10.0f);
        const int pwm_r10  = static_cast<int>(tel.pwm_right * 10.0f);
        const int dist_mm  = static_cast<int>(encoder_get_distance_avg_mm());
        snprintf(const_cast<char*>(g_swd_tel), sizeof(g_swd_tel),
                 "%s|RAW=%s|S=%s|e=%d|H=%c|L=%d|R=%d|d=%d|p=%d,%d,%d,%d",
                 controller_state_name(tel.state), rb, sb, err_x100, hch,
                 pwm_l10, pwm_r10, dist_mm,
                 static_cast<int>(g_cfg.base_pwm),
                 static_cast<int>(g_cfg.kp * 10.0f),
                 static_cast<int>(g_cfg.kd * 10.0f),
                 static_cast<int>(g_cfg.pivot_pwm));
    }
}

#else
namespace {

constexpr size_t CLI_BUF_SIZE = 96U;
char   s_cli_buf[CLI_BUF_SIZE];
size_t s_cli_len = 0U;

uint32_t s_last_ctrl_ms        = 0U;
uint32_t s_last_log_ms         = 0U;
uint32_t s_last_line_stream_ms = 0U;
uint32_t s_last_mon_ms         = 0U;
uint8_t  s_i2c_slot            = 0U;  // Staggers VL53L1X (slot 0) and OLED (slots 1..3)
uint32_t s_last_tof_retry_ms   = 0U;

#ifdef AUTO_STREAM_LINE_TEST
bool     s_line_stream         = true;
#else
bool     s_line_stream         = false;
#endif
bool     s_mon_stream          = false;

// Debounce state for User Button (PA2, Active LOW to GND)
int      s_btn_stable      = HIGH;
int      s_btn_last_raw    = HIGH;
uint32_t s_btn_change_ms   = 0U;

void print_banner() {
    Serial.println("\r\n============================================================");
    Serial.println("  HRC 2026 Line Follower - STM32F103C8T6 Blue Pill (128K)");
    Serial.println("  Battery: LiPo 2S 7.4V | I2C2 (PB10/PB11): VL53L1X + OLED");
    Serial.println("  Startup Mode: SAFE IDLE (TB6612 STBY = OFF)");
#ifdef AUTO_STREAM_LINE_TEST
    Serial.println("  [AUTO-STREAM] Reading 9-Pin Line Module every 200 ms:");
    Serial.println("   S1->PB5  S2->PB8  S3->PB9  S4->PA4  S5->PA5");
    Serial.println("   SLP->PA8  NEAR->PB1  |  I2C2: SCL->PB10  SDA->PB11");
    Serial.println("  Commands: 'stop' (pause), 'stream 1' (resume), 'line invert'");
#else
    Serial.println("  Type 'help' for Serial CLI commands.");
#endif
    Serial.println("============================================================");
    Serial.print("> ");
}

void print_help() {
    Serial.println("\r\n--- SERIAL CLI COMMANDS (115200 baud, USART1 PA9/PA10) ---");
    Serial.println(" [Phase 0: Board, Pins & I2C2]");
    Serial.println("  ping                     - Check MCU & Serial link");
    Serial.println("  info                     - Show clock, pins, I2C2, PID & thresholds");
    Serial.println("  test pins                - Scan all 22 GPIO pins (incl. PA4/5, PB10/11)");
    Serial.println("  test btn                 - Monitor BTN (PA2) & SLP (PA8) live");
    Serial.println("  i2c scan                 - Scan I2C2 (PB10/PB11) for VL53L1X & OLED");
    Serial.println(" [Phase 1: Line BFD-1000, VL53L1X TOF400C & OLED]");
    Serial.println("  test line                - Monitor S1..S5, SLP, NEAR, position");
    Serial.println("  test tof                 - Monitor VL53L1X (TOF400C) distance @ 10 Hz");
    Serial.println("  test oled                - Draw diagnostic test frame on I2C OLED");
    Serial.println("  tof init                 - Re-initialize VL53L1X on I2C2");
    Serial.println("  oled <0|1>               - Enable/Disable live OLED telemetry");
    Serial.println("  oled sh1106 <0|1>        - 0=SSD1306 (offset 0), 1=SH1106 (offset 2)");
    Serial.println("  stream <0|1>             - Start/Stop continuous 5 Hz pin stream");
    Serial.println("  stop                     - Pause stream & stop motors");
    Serial.println("  line invert              - Toggle S1..S5 polarity (Active LOW/HIGH)");
    Serial.println("  line slp|near invert     - Toggle SLP or NEAR active polarity");
    Serial.println(" [Phase 2: TB6612FNG & Motors]");
    Serial.println("  m stby <0|1>             - Enable/Disable TB6612 STBY (PB0)");
    Serial.println("  m L|R <pwm>              - Drive Left or Right motor (-78..+78%)");
    Serial.println("  m both <L> <R>           - Drive both motors");
    Serial.println("  m brake | m stop         - Active short-brake / coast stop");
    Serial.println("  m inv <L|R>              - Invert Left or Right motor direction");
    Serial.println("  test motor               - Auto sweep Left & Right motors + Enc");
    Serial.println(" [Phase 3: Encoders (mm & 20 ms RPM)]");
    Serial.println("  enc zero                 - Zero TIM2/TIM3 encoder counters");
    Serial.println("  enc inv <L|R>            - Invert Left or Right encoder sign");
    Serial.println("  enc cpr <val>            - Set encoder counts/rev (default 440)");
    Serial.println("  enc wheel <mm>           - Set wheel diameter in mm (default 44)");
    Serial.println("  test enc                 - Monitor ticks, mm & RPM (turn by hand)");
    Serial.println("  test rpm                 - Compare Left vs Right RPM at 30/50/75%");
    Serial.println("  test rev [L|R|both]      - Spin wheel 1 full rev (enc_cpr) & brake");
    Serial.println(" [Phase 4: HIL Simulation]");
    Serial.println("  sim bench <0|1>          - 0=Dry-run (STBY=0), 1=Spin motors on stand");
    Serial.println("  sim run <1..13|all>      - Run automated HIL test scenario(s)");
    Serial.println("  sim set <5bit> [s] [n]   - Inject virtual sensor (e.g. sim set 01000 0 0)");
    Serial.println("  sim off                  - Exit simulation override -> IDLE");
    Serial.println(" [Phase 5: Live Run, Finish & Obstacle Config]");
    Serial.println("  mode run | mode idle     - Start/Stop real line following (or BTN PA2)");
    Serial.println("  pid <kp> <ki> <kd>       - Update PID gains live (20 ms D window)");
    Serial.println("  speed <pwm>              - Update base speed PWM % (0..78)");
    Serial.println("  finish mode <solid|border|auto> - Select 300x300mm finish detection");
    Serial.println("  finish enter <mm>        - Set travel distance inside finish box (220mm)");
    Serial.println("  obs dist <mm>            - Set VL53L1X obstacle trigger distance (180mm)");
    Serial.println("  obs avoid <0|1>          - 0=Brake Stop, 1=Encoder Bypass Maneuver");
    Serial.println("  obs side <L|R>           - Preferred bypass side (other side tried if blocked)");
    Serial.println("  obs pwm <pct>            - PWM on straight legs of the bypass (default 30)");
    Serial.println("  route <SLR...> | route clear - Junction plan, 1 char per 11111 junction");
    Serial.println("  finish arm <mm>          - Allow finish only after this run distance (0=off)");
    Serial.println("  tof roi <4..16>          - VL53L1X ROI size (smaller = narrower cone)");
    Serial.println("  m dz <pct>               - Motor deadzone compensation (0 = off, measure raw)");
    Serial.println("  cfg dump                 - Print calibration as C++ lines for include/config.h");
    Serial.println("  log <0|1>                - Toggle 10 Hz runtime telemetry log");
    Serial.println("  mon <0|1>                - Live 5 Hz monitor: Line + TOF + TB6612FNG");
    Serial.println("-----------------------------------------------------------");
}

bool eq_ignore_case(const char* a, const char* b) {
    if (a == nullptr || b == nullptr) return false;
    while (*a != '\0' && *b != '\0') {
        if (tolower(static_cast<unsigned char>(*a)) != tolower(static_cast<unsigned char>(*b))) {
            return false;
        }
        ++a;
        ++b;
    }
    return (*a == '\0' && *b == '\0');
}

void print_cfg_dump() {
    char buf[112];
    Serial.println("\r\n// ---- Dan cac dong sau vao include/config.h (muc B va C) roi nap lai ----");
    snprintf(buf, sizeof(buf), "constexpr float CAL_ENC_CPR            = %.1ff;", static_cast<double>(g_cfg.enc_cpr));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float CAL_WHEEL_DIAM_MM      = %.1ff;", static_cast<double>(g_cfg.wheel_diameter_mm));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float CAL_PWM_DEADZONE       = %.1ff;", static_cast<double>(g_cfg.pwm_deadzone));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_MOTOR_L_INVERT     = %s;", g_cfg.motor_l_invert ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_MOTOR_R_INVERT     = %s;", g_cfg.motor_r_invert ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_ENC_L_INVERT       = %s;", g_cfg.enc_l_invert ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_ENC_R_INVERT       = %s;", g_cfg.enc_r_invert ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_LINE_ACTIVE_HIGH   = %s;", g_cfg.line_active_high ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_SLP_ACTIVE_HIGH    = %s;", g_cfg.slp_active_high ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool  CAL_NEAR_ACTIVE_HIGH   = %s;", g_cfg.near_active_high ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr char     DEFAULT_ROUTE_PLAN[]      = \"%s\";", g_cfg.route_plan);
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float    DEFAULT_FINISH_ARM_MM     = %.0ff;", static_cast<double>(g_cfg.finish_arm_mm));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr bool     DEFAULT_OBS_AVOID_ENABLED = %s;", g_cfg.obs_avoid_enabled ? "true" : "false");
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr int8_t   DEFAULT_OBS_PREFERRED_SIDE = %d;", static_cast<int>(g_cfg.obs_avoid_side));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float    DEFAULT_BASE_PWM          = %.1ff;", static_cast<double>(g_cfg.base_pwm));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float    DEFAULT_KP                = %.2ff;", static_cast<double>(g_cfg.kp));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float    DEFAULT_KI                = %.2ff;", static_cast<double>(g_cfg.ki));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "constexpr float    DEFAULT_KD                = %.2ff;", static_cast<double>(g_cfg.kd));
    Serial.println(buf);
    snprintf(buf, sizeof(buf), "// (finish_mode=%u, finish_enter=%.0f mm, tof_roi=%u, obs_pwm=%.0f%% -> sua trong code neu can)",
             static_cast<unsigned>(g_cfg.finish_mode), static_cast<double>(g_cfg.finish_enter_mm),
             static_cast<unsigned>(g_cfg.tof_roi), static_cast<double>(g_cfg.obs_pwm));
    Serial.println(buf);
}

// Common start sequence for the button and 'mode run'.
void start_run() {
    line_sensor_set_sim(false, 0U, false, false);
    tof_set_sim(false, 0xFFFFU);
    encoder_set_sim_mode(false);
    if (g_cfg.tof_enabled && !tof_get_data().online) {
        (void)tof_init();   // blocking (<~250 ms) but we are still IDLE here
    }
    if (g_cfg.obs_avoid_enabled && !tof_get_data().online) {
        Serial.println("\r\n[WARN] VL53L1X OFFLINE -> chi con NEAR/SLP phat hien vat can!");
    }
    if (g_cfg.finish_mode == FINISH_MODE_AUTO && g_cfg.route_plan[0] == '\0' && g_cfg.finish_arm_mm <= 0.0f) {
        Serial.println("[WARN] Chua dat 'route' hoac 'finish arm': o dich KHUNG VIEN se khong duoc nhan (chi nhan o den kin).");
    }
    encoder_reset();
    controller_start(true);
}

void handle_command(char* cmd_line) {
    char* tokens[6] = { nullptr };
    size_t argc = 0U;

    char* tok = strtok(cmd_line, " \t\r\n");
    while (tok != nullptr && argc < 6U) {
        tokens[argc++] = tok;
        tok = strtok(nullptr, " \t\r\n");
    }
    if (argc == 0U) {
        return;
    }

    const char* c0 = tokens[0];

    if (eq_ignore_case(c0, "help") || strcmp(c0, "?") == 0) {
        s_line_stream = false;
        print_help();
    } else if (eq_ignore_case(c0, "stop")) {
        s_line_stream = false;
        s_mon_stream = false;
        g_cfg.log_enabled = false;
        controller_stop();
        Serial.println("[STREAM] Paused. Motors IDLE.");
    } else if (eq_ignore_case(c0, "stream") && argc >= 2U) {
        s_line_stream = (atoi(tokens[1]) != 0);
        Serial.print("[STREAM] 5 Hz line pin stream = ");
        Serial.println(s_line_stream ? "ON" : "OFF");
    } else if (eq_ignore_case(c0, "mon") && argc >= 2U) {
        s_mon_stream = (atoi(tokens[1]) != 0);
        if (s_mon_stream) {
            s_line_stream = false;
        }
        Serial.print("[MON] 5 Hz Line + TOF + TB6612FNG monitor = ");
        Serial.println(s_mon_stream ? "ON" : "OFF");
    } else if (eq_ignore_case(c0, "ping")) {
        char buf[112];
        snprintf(buf, sizeof(buf), "PONG! BluePill-F103C8 (128K) @ %.1f MHz | loop=%lu ms | TOF=%d OLED=%d",
                 static_cast<double>(SystemCoreClock) / 1000000.0,
                 static_cast<unsigned long>(CONTROL_PERIOD_MS),
                 tof_get_data().online ? 1 : 0,
                 oled_is_online() ? 1 : 0);
        Serial.println(buf);
    } else if (eq_ignore_case(c0, "info")) {
        test_print_info();
    } else if (eq_ignore_case(c0, "i2c") && argc >= 2U && eq_ignore_case(tokens[1], "scan")) {
        i2c_bus_scan();
    } else if (eq_ignore_case(c0, "tof") && argc >= 2U && eq_ignore_case(tokens[1], "init")) {
        const bool ok = tof_init();
        Serial.println(ok ? "[TOF] VL53L1X initialized OK @ 0x29 (Short Mode 15ms/50Hz)."
                          : "[TOF] VL53L1X init FAILED (check PB10/PB11 & 3.3V).");
    } else if (eq_ignore_case(c0, "oled") && argc >= 2U) {
        if (eq_ignore_case(tokens[1], "sh1106") && argc >= 3U) {
            g_cfg.oled_sh1106 = (atoi(tokens[2]) != 0);
            oled_force_refresh();
            Serial.print("[OLED] Driver mode = ");
            Serial.println(g_cfg.oled_sh1106 ? "SH1106 (col offset 2)" : "SSD1306 (col offset 0)");
        } else {
            g_cfg.oled_enabled = (atoi(tokens[1]) != 0);
            if (g_cfg.oled_enabled && !oled_is_online()) {
                (void)oled_init();
            }
            Serial.print("[OLED] Live telemetry = ");
            Serial.println(g_cfg.oled_enabled ? "ON" : "OFF");
        }
    } else if (eq_ignore_case(c0, "test") && argc >= 2U) {
        s_line_stream = false;
        controller_stop();
        if (eq_ignore_case(tokens[1], "pins")) {
            test_scan_pins();
        } else if (eq_ignore_case(tokens[1], "btn")) {
            test_monitor_button();
        } else if (eq_ignore_case(tokens[1], "line")) {
            test_monitor_line();
        } else if (eq_ignore_case(tokens[1], "tof")) {
            test_monitor_tof();
        } else if (eq_ignore_case(tokens[1], "oled")) {
            oled_run_test_pattern();
        } else if (eq_ignore_case(tokens[1], "motor")) {
            test_motor_sweep();
        } else if (eq_ignore_case(tokens[1], "enc")) {
            test_monitor_encoder();
        } else if (eq_ignore_case(tokens[1], "rpm")) {
            test_rpm_balance();
        } else if (eq_ignore_case(tokens[1], "rev")) {
            char which = 'B';
            if (argc >= 3U) {
                if (eq_ignore_case(tokens[2], "L")) which = 'L';
                else if (eq_ignore_case(tokens[2], "R")) which = 'R';
            }
            test_one_rev(which);
        } else {
            Serial.println("[ERR] Unknown test. Try: pins, btn, line, tof, oled, motor, enc, rpm, rev");
        }
    } else if (eq_ignore_case(c0, "line") && argc >= 2U) {
        if (eq_ignore_case(tokens[1], "invert")) {
            g_cfg.line_active_high = !g_cfg.line_active_high;
            Serial.print("[LINE] S1..S5 polarity -> ");
            Serial.println(g_cfg.line_active_high ? "ACTIVE_HIGH (1=black)" : "ACTIVE_LOW (0=black)");
        } else if (eq_ignore_case(tokens[1], "slp") && argc >= 3U && eq_ignore_case(tokens[2], "invert")) {
            g_cfg.slp_active_high = !g_cfg.slp_active_high;
            Serial.print("[LINE] SLP polarity -> ");
            Serial.println(g_cfg.slp_active_high ? "ACTIVE_HIGH" : "ACTIVE_LOW");
        } else if (eq_ignore_case(tokens[1], "near") && argc >= 3U && eq_ignore_case(tokens[2], "invert")) {
            g_cfg.near_active_high = !g_cfg.near_active_high;
            Serial.print("[LINE] NEAR polarity -> ");
            Serial.println(g_cfg.near_active_high ? "ACTIVE_HIGH" : "ACTIVE_LOW");
        } else {
            Serial.println("[ERR] Usage: line invert | line slp invert | line near invert");
        }
    } else if (eq_ignore_case(c0, "m") && argc >= 2U) {
        if (eq_ignore_case(tokens[1], "stby") && argc >= 3U) {
            const bool en = (atoi(tokens[2]) != 0);
            motor_set_stby(en);
            Serial.print("[MOTOR] STBY = ");
            Serial.println(en ? "ON (1)" : "OFF (0)");
        } else if (eq_ignore_case(tokens[1], "L") && argc >= 3U) {
            controller_stop();
            motor_set_stby(true);
            const float val = static_cast<float>(atof(tokens[2]));
            motor_set_pwm(val, 0.0f);
            Serial.print("[MOTOR] Left PWM = ");
            Serial.println(motor_get_last_left(), 1);
        } else if (eq_ignore_case(tokens[1], "R") && argc >= 3U) {
            controller_stop();
            motor_set_stby(true);
            const float val = static_cast<float>(atof(tokens[2]));
            motor_set_pwm(0.0f, val);
            Serial.print("[MOTOR] Right PWM = ");
            Serial.println(motor_get_last_right(), 1);
        } else if (eq_ignore_case(tokens[1], "both") && argc >= 4U) {
            controller_stop();
            motor_set_stby(true);
            const float vl = static_cast<float>(atof(tokens[2]));
            const float vr = static_cast<float>(atof(tokens[3]));
            motor_set_pwm(vl, vr);
            Serial.print("[MOTOR] L=");
            Serial.print(motor_get_last_left(), 1);
            Serial.print("%, R=");
            Serial.print(motor_get_last_right(), 1);
            Serial.println("%");
        } else if (eq_ignore_case(tokens[1], "brake")) {
            motor_brake();
            Serial.println("[MOTOR] Active SHORT BRAKE.");
        } else if (eq_ignore_case(tokens[1], "stop")) {
            motor_coast();
            motor_set_stby(false);
            Serial.println("[MOTOR] Coast STOP & STBY=OFF.");
        } else if (eq_ignore_case(tokens[1], "dz") && argc >= 3U) {
            float dz = static_cast<float>(atof(tokens[2]));
            if (dz < 0.0f) dz = 0.0f;
            if (dz > 40.0f) dz = 40.0f;
            g_cfg.pwm_deadzone = dz;
            Serial.print("[MOTOR] deadzone compensation = ");
            Serial.print(g_cfg.pwm_deadzone, 1);
            Serial.println(dz > 0.0f ? "% (lenh % da duoc bu)" : "% (TAT - lenh % = PWM that)");
        } else if (eq_ignore_case(tokens[1], "inv") && argc >= 3U) {
            if (eq_ignore_case(tokens[2], "L")) {
                g_cfg.motor_l_invert = !g_cfg.motor_l_invert;
                Serial.print("[MOTOR] motor_l_invert = ");
                Serial.println(g_cfg.motor_l_invert ? "TRUE" : "FALSE");
            } else if (eq_ignore_case(tokens[2], "R")) {
                g_cfg.motor_r_invert = !g_cfg.motor_r_invert;
                Serial.print("[MOTOR] motor_r_invert = ");
                Serial.println(g_cfg.motor_r_invert ? "TRUE" : "FALSE");
            } else {
                Serial.println("[ERR] Usage: m inv L | m inv R");
            }
        } else {
            Serial.println("[ERR] Usage: m stby <0|1> | m L|R <pwm> | m both <L> <R> | m brake | m stop | m inv L|R");
        }
    } else if (eq_ignore_case(c0, "enc") && argc >= 2U) {
        if (eq_ignore_case(tokens[1], "zero")) {
            encoder_reset();
            Serial.println("[ENC] Counters zeroed.");
        } else if (eq_ignore_case(tokens[1], "inv") && argc >= 3U) {
            if (eq_ignore_case(tokens[2], "L")) {
                g_cfg.enc_l_invert = !g_cfg.enc_l_invert;
                Serial.print("[ENC] enc_l_invert = ");
                Serial.println(g_cfg.enc_l_invert ? "TRUE" : "FALSE");
            } else if (eq_ignore_case(tokens[2], "R")) {
                g_cfg.enc_r_invert = !g_cfg.enc_r_invert;
                Serial.print("[ENC] enc_r_invert = ");
                Serial.println(g_cfg.enc_r_invert ? "TRUE" : "FALSE");
            } else {
                Serial.println("[ERR] Usage: enc inv L | enc inv R");
            }
        } else if (eq_ignore_case(tokens[1], "cpr") && argc >= 3U) {
            const float cpr = static_cast<float>(atof(tokens[2]));
            if (cpr > 1.0f) {
                g_cfg.enc_cpr = cpr;
                Serial.print("[ENC] enc_cpr = ");
                Serial.println(g_cfg.enc_cpr, 1);
            } else {
                Serial.println("[ERR] CPR must be > 1.");
            }
        } else if (eq_ignore_case(tokens[1], "wheel") && argc >= 3U) {
            const float diam = static_cast<float>(atof(tokens[2]));
            if (diam >= 10.0f && diam <= 150.0f) {
                g_cfg.wheel_diameter_mm = diam;
                Serial.print("[ENC] wheel_diameter_mm = ");
                Serial.print(g_cfg.wheel_diameter_mm, 1);
                Serial.println(" mm");
            } else {
                Serial.println("[ERR] Wheel diameter must be 10..150 mm.");
            }
        } else {
            Serial.println("[ERR] Usage: enc zero | enc inv L|R | enc cpr <val> | enc wheel <mm>");
        }
    } else if (eq_ignore_case(c0, "finish") && argc >= 3U) {
        if (eq_ignore_case(tokens[1], "mode")) {
            if (eq_ignore_case(tokens[2], "solid")) {
                g_cfg.finish_mode = static_cast<uint8_t>(FINISH_MODE_SOLID);
                Serial.println("[FINISH] Mode = SOLID (continuous 11111 >= 80mm -> 220mm)");
            } else if (eq_ignore_case(tokens[2], "border")) {
                g_cfg.finish_mode = static_cast<uint8_t>(FINISH_MODE_BORDER);
                Serial.println("[FINISH] Mode = BORDER (11111 entry bar -> 00000 -> 220mm / far bar)");
            } else if (eq_ignore_case(tokens[2], "auto")) {
                g_cfg.finish_mode = static_cast<uint8_t>(FINISH_MODE_AUTO);
                Serial.println("[FINISH] Mode = AUTO (supports both SOLID & BORDER boxes)");
            } else {
                Serial.println("[ERR] Usage: finish mode solid|border|auto");
            }
        } else if (eq_ignore_case(tokens[1], "enter")) {
            const float dist = static_cast<float>(atof(tokens[2]));
            if (dist >= 80.0f && dist <= 290.0f) {
                g_cfg.finish_enter_mm = dist;
                Serial.print("[FINISH] finish_enter_mm = ");
                Serial.print(g_cfg.finish_enter_mm, 0);
                Serial.println(" mm");
            } else {
                Serial.println("[ERR] Enter distance must be 80..290 mm.");
            }
        } else if (eq_ignore_case(tokens[1], "arm")) {
            const float d = static_cast<float>(atof(tokens[2]));
            g_cfg.finish_arm_mm = (d > 0.0f) ? d : 0.0f;
            Serial.print("[FINISH] finish_arm_mm = ");
            Serial.print(g_cfg.finish_arm_mm, 0);
            Serial.println(" mm (dich chi duoc nhan sau quang nay VA khi da het route)");
        } else {
            Serial.println("[ERR] Usage: finish mode <solid|border|auto> | finish enter <mm> | finish arm <mm>");
        }
    } else if (eq_ignore_case(c0, "obs") && argc >= 3U) {
        if (eq_ignore_case(tokens[1], "dist")) {
            const int d = atoi(tokens[2]);
            if (d >= 40 && d <= 1000) {
                g_cfg.obs_trigger_mm = static_cast<uint16_t>(d);
                Serial.print("[OBS] VL53L1X trigger distance = ");
                Serial.print(g_cfg.obs_trigger_mm);
                Serial.println(" mm");
            } else {
                Serial.println("[ERR] Distance must be 40..1000 mm.");
            }
        } else if (eq_ignore_case(tokens[1], "avoid")) {
            g_cfg.obs_avoid_enabled = (atoi(tokens[2]) != 0);
            Serial.print("[OBS] Mode = ");
            Serial.println(g_cfg.obs_avoid_enabled ? "ENCODER BYPASS AVOIDANCE" : "IMMEDIATE SHORT-BRAKE STOP");
        } else if (eq_ignore_case(tokens[1], "side")) {
            if (eq_ignore_case(tokens[2], "L")) {
                g_cfg.obs_avoid_side = -1;
                Serial.println("[OBS] Bypass side = LEFT");
            } else if (eq_ignore_case(tokens[2], "R")) {
                g_cfg.obs_avoid_side = 1;
                Serial.println("[OBS] Bypass side = RIGHT");
            } else {
                Serial.println("[ERR] Usage: obs side L|R");
            }
        } else if (eq_ignore_case(tokens[1], "pwm")) {
            float v = static_cast<float>(atof(tokens[2]));
            if (v < 10.0f) v = 10.0f;
            if (v > g_cfg.pwm_max_percent) v = g_cfg.pwm_max_percent;
            g_cfg.obs_pwm = v;
            Serial.print("[OBS] obs_pwm = ");
            Serial.print(g_cfg.obs_pwm, 1);
            Serial.println("%");
        } else {
            Serial.println("[ERR] Usage: obs dist <mm> | obs avoid <0|1> | obs side <L|R> | obs pwm <pct>");
        }
    } else if (eq_ignore_case(c0, "sim") && argc >= 2U) {
        s_line_stream = false;
        if (eq_ignore_case(tokens[1], "run") && argc >= 3U) {
            if (eq_ignore_case(tokens[2], "all")) {
                sim_run_scenario(0U);
            } else {
                sim_run_scenario(static_cast<uint8_t>(atoi(tokens[2])));
            }
        } else if (eq_ignore_case(tokens[1], "bench") && argc >= 3U) {
            g_cfg.sim_bench_motors = (atoi(tokens[2]) != 0);
            Serial.print("[SIM] Bench motors = ");
            Serial.println(g_cfg.sim_bench_motors ? "ON (STBY=1 during sim)" : "OFF (Dry-Run STBY=0)");
        } else if (eq_ignore_case(tokens[1], "set") && argc >= 3U) {
            const bool slp  = (argc >= 4U) ? (atoi(tokens[3]) != 0) : false;
            const bool near = (argc >= 5U) ? (atoi(tokens[4]) != 0) : false;
            sim_manual_inject(tokens[2], slp, near);
        } else if (eq_ignore_case(tokens[1], "off")) {
            sim_disable();
        } else {
            Serial.println("[ERR] Usage: sim run <1..13|all> | sim bench <0|1> | sim set <5bit> [slp] [near] | sim off");
        }
    } else if (eq_ignore_case(c0, "pid") && argc >= 4U) {
        g_cfg.kp = static_cast<float>(atof(tokens[1]));
        g_cfg.ki = static_cast<float>(atof(tokens[2]));
        g_cfg.kd = static_cast<float>(atof(tokens[3]));
        Serial.print("[PID] Kp=");
        Serial.print(g_cfg.kp, 2);
        Serial.print(" Ki=");
        Serial.print(g_cfg.ki, 2);
        Serial.print(" Kd=");
        Serial.println(g_cfg.kd, 2);
    } else if (eq_ignore_case(c0, "speed") && argc >= 2U) {
        float sp = static_cast<float>(atof(tokens[1]));
        if (sp < 0.0f) sp = 0.0f;
        if (sp > g_cfg.pwm_max_percent) sp = g_cfg.pwm_max_percent;
        g_cfg.base_pwm = sp;
        Serial.print("[SPEED] base_pwm = ");
        Serial.print(g_cfg.base_pwm, 1);
        Serial.println("%");
    } else if (eq_ignore_case(c0, "mode") && argc >= 2U) {
        if (eq_ignore_case(tokens[1], "run")) {
            s_line_stream = false;
            start_run();
            Serial.println("[MODE] RUN active (real sensors, motors ENABLED).");
        } else if (eq_ignore_case(tokens[1], "idle")) {
            line_sensor_set_sim(false, 0U, false, false);
            tof_set_sim(false, 0xFFFFU);
            encoder_set_sim_mode(false);
            controller_stop();
            Serial.println("[MODE] IDLE (motors OFF).");
        } else {
            Serial.println("[ERR] Usage: mode run | mode idle");
        }
    } else if (eq_ignore_case(c0, "cfg") && argc >= 2U && eq_ignore_case(tokens[1], "dump")) {
        print_cfg_dump();
    } else if (eq_ignore_case(c0, "route")) {
        if (argc >= 2U) {
            config_set_route(eq_ignore_case(tokens[1], "clear") ? "" : tokens[1]);
        }
        Serial.print("[ROUTE] plan = \"");
        Serial.print(g_cfg.route_plan);
        Serial.print("\" (");
        Serial.print(strlen(g_cfg.route_plan));
        Serial.println(" junctions; S=thang L=trai R=phai)");
    } else if (eq_ignore_case(c0, "tof") && argc >= 3U && eq_ignore_case(tokens[1], "roi")) {
        int n = atoi(tokens[2]);
        if (n < 4) n = 4;
        if (n > 16) n = 16;
        g_cfg.tof_roi = static_cast<uint8_t>(n);
        const bool ok = tof_set_roi(g_cfg.tof_roi);
        Serial.print("[TOF] ROI = ");
        Serial.print(n);
        Serial.println(ok ? " (applied)" : " (saved, applied at next 'tof init')");
    } else if (eq_ignore_case(c0, "log") && argc >= 2U) {
        g_cfg.log_enabled = (atoi(tokens[1]) != 0);
        Serial.print("[LOG] Telemetry logging = ");
        Serial.println(g_cfg.log_enabled ? "ON (10 Hz)" : "OFF");
    } else {
        Serial.println("[ERR] Unknown command. Type 'help' to see available commands.");
    }
}

void poll_serial_cli() {
    while (Serial.available() > 0) {
        const char ch = static_cast<char>(Serial.read());
        if (ch == '\r' || ch == '\n') {
            if (s_cli_len > 0U) {
                Serial.println();
                s_cli_buf[s_cli_len] = '\0';
                handle_command(s_cli_buf);
                s_cli_len = 0U;
                Serial.print("> ");
            }
        } else if (ch == '\b' || ch == 0x7F) {
            if (s_cli_len > 0U) {
                --s_cli_len;
                Serial.print("\b \b");
            }
        } else if (isprint(static_cast<unsigned char>(ch))) {
            if (s_cli_len < (CLI_BUF_SIZE - 1U)) {
                s_cli_buf[s_cli_len++] = ch;
                Serial.print(ch);
            }
        }
    }
}

void poll_user_button(uint32_t now_ms) {
    const int raw = digitalRead(PIN_BTN_USER);
    if (raw != s_btn_last_raw) {
        s_btn_last_raw  = raw;
        s_btn_change_ms = now_ms;
    }

    if ((now_ms - s_btn_change_ms) >= 30U && raw != s_btn_stable) {
        s_btn_stable = raw;
        if (s_btn_stable == LOW) {
            const RobotState st = controller_get_telemetry().state;
            if (st == STATE_IDLE) {
                start_run();
                Serial.println("\r\n[BTN] Started RUN mode!");
            } else {
                line_sensor_set_sim(false, 0U, false, false);
                tof_set_sim(false, 0xFFFFU);
                encoder_set_sim_mode(false);
                controller_stop();
                Serial.println("\r\n[BTN] Emergency/Manual STOP -> IDLE.");
            }
            Serial.print("> ");
        }
    }
}

void update_status_led(uint32_t now_ms) {
    const RobotState st = controller_get_telemetry().state;
    bool led_on = false;

    if (st == STATE_IDLE) {
        led_on = ((now_ms % 1000U) < 500U);          // 1 Hz heartbeat
    } else if (st == STATE_FOLLOW || st == STATE_INVERTED_FOLLOW ||
               st == STATE_CROSS_OR_FINISH || st == STATE_FINISH_APPROACH ||
               st == STATE_JUNCTION_TURN) {
        led_on = line_sensor_is_sim() ? ((now_ms % 200U) < 100U) : true;
    } else if (st == STATE_GAP_HOLD || st == STATE_SEARCH_LEFT ||
               st == STATE_SEARCH_RIGHT || st == STATE_OBSTACLE_AVOID) {
        led_on = ((now_ms % 200U) < 100U);           // 5 Hz searching / avoiding blink
    } else {
        const uint32_t phase = now_ms % 1000U;
        led_on = (phase < 100U) || (phase >= 200U && phase < 300U);
    }

    digitalWrite(PIN_LED_STATUS, led_on ? LED_STATUS_ON : LED_STATUS_OFF);
}

void print_line_stream_row() {
    const LineSensorData sen = line_sensor_read(false);
    const TofData& tof       = tof_get_data();
    const int slp_raw  = (digitalRead(PIN_LINE_SLP) == HIGH) ? 1 : 0;
    const int near_raw = (digitalRead(PIN_LINE_NEAR) == HIGH) ? 1 : 0;

    char line_bits[6];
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
    for (uint8_t i = 0U; i < 5U; ++i) {
        line_bits[i] = sen.s[i] ? '1' : '0';
    }
    line_bits[5] = '\0';

    char buf[180];
    snprintf(buf, sizeof(buf),
             "RAW: S1(PB5)=%d S2(PB8)=%d S3(PB9)=%d S4(PA4)=%d S5(PA5)=%d | SLP(PA8)=%d NEAR(PB1)=%d | TOF=%umm || LINE:[%s] pos=%+5.2f",
             sen.raw_s[0] ? 1 : 0, sen.raw_s[1] ? 1 : 0, sen.raw_s[2] ? 1 : 0,
             sen.raw_s[3] ? 1 : 0, sen.raw_s[4] ? 1 : 0,
             slp_raw, near_raw,
             static_cast<unsigned>(tof.distance_mm),
             line_bits,
             static_cast<double>(err));
    Serial.println(buf);
}

void print_runtime_telemetry() {
    const ControllerTelemetry& tel = controller_get_telemetry();
    char s_str[6];
    for (uint8_t i = 0U; i < 5U; ++i) {
        s_str[i] = tel.sensor.s[i] ? '1' : '0';
    }
    s_str[5] = '\0';

    char buf[192];
    snprintf(buf, sizeof(buf),
             "[TEL] %-10s J%u%c | S=%s TOF=%4umm SLP=%d NEAR=%d | d=%5.0fmm err=%+5.2f | PWM L=%+5.1f R=%+5.1f | RPM L=%+5.1f R=%+5.1f",
             controller_state_name(tel.state),
             static_cast<unsigned>(tel.junction_count),
             tel.last_junction_action,
             s_str,
             static_cast<unsigned>(tel.tof_mm),
             tel.sensor.slp_triggered ? 1 : 0,
             tel.sensor.near_triggered ? 1 : 0,
             static_cast<double>(tel.distance_mm),
             static_cast<double>(tel.position_error),
             static_cast<double>(tel.pwm_left),
             static_cast<double>(tel.pwm_right),
             static_cast<double>(encoder_get_rpm_left()),
             static_cast<double>(encoder_get_rpm_right()));
    Serial.println(buf);
}

void print_mon_row() {
    const ControllerTelemetry& tel = controller_get_telemetry();
    const LineSensorData sen = (tel.state == STATE_IDLE) ? line_sensor_read(false) : tel.sensor;
    const TofData& tof       = tof_get_data();

    char s_str[6];
    for (uint8_t i = 0U; i < 5U; ++i) {
        s_str[i] = sen.s[i] ? '1' : '0';
    }
    s_str[5] = '\0';

    float err = tel.position_error;
    if (tel.state == STATE_IDLE) {
        err = 0.0f;
        if (sen.active_count > 0U) {
            float sum = 0.0f;
            for (uint8_t i = 0U; i < 5U; ++i) {
                if (sen.s[i]) sum += LINE_WEIGHTS[i];
            }
            err = sum / static_cast<float>(sen.active_count);
        }
    }

    const int stby = (digitalRead(PIN_MOTOR_STBY) == HIGH) ? 1 : 0;
    const int ain1 = (digitalRead(PIN_MOTOR_AIN1) == HIGH) ? 1 : 0;
    const int ain2 = (digitalRead(PIN_MOTOR_AIN2) == HIGH) ? 1 : 0;
    const int bin1 = (digitalRead(PIN_MOTOR_BIN1) == HIGH) ? 1 : 0;
    const int bin2 = (digitalRead(PIN_MOTOR_BIN2) == HIGH) ? 1 : 0;
    const unsigned long ccr1 = static_cast<unsigned long>(MOTOR_PWM_TIM->CCR1);
    const unsigned long ccr2 = static_cast<unsigned long>(MOTOR_PWM_TIM->CCR2);
    const unsigned long arr  = static_cast<unsigned long>(MOTOR_PWM_TIM->ARR);

    char buf[220];
    snprintf(buf, sizeof(buf),
             "[%-9s] LINE[%s] TOF=%4umm SLP=%d NEAR=%d err=%+5.2f | STBY=%d | A(L):%d/%d %+5.1f%%(%lu/%lu) | B(R):%d/%d %+5.1f%%(%lu/%lu)",
             controller_state_name(tel.state),
             s_str,
             static_cast<unsigned>(tof.distance_mm),
             sen.slp_triggered ? 1 : 0,
             sen.near_triggered ? 1 : 0,
             static_cast<double>(err),
             stby,
             ain1, ain2, static_cast<double>(motor_get_last_left()), ccr1, arr,
             bin1, bin2, static_cast<double>(motor_get_last_right()), ccr2, arr);
    Serial.println(buf);
}

}  // namespace

void setup() {
#ifdef HARDWARE_BRINGUP_TEST
    bringup_test_init();
    return;
#endif
    config_init_defaults();

    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
    pinMode(PIN_BTN_USER, INPUT_PULLUP);

    motor_init();
    encoder_init();
    line_sensor_init();
    i2c_bus_init();
    (void)tof_init();
    (void)oled_init();
    controller_init();

    Serial.begin(115200);
    delay(300);

    print_banner();
#ifdef SWD_PIN_TEST
    test_run_swd_diag();
#endif
    s_last_ctrl_ms        = millis();
    s_last_log_ms         = s_last_ctrl_ms;
    s_last_line_stream_ms = s_last_ctrl_ms;
    s_last_mon_ms         = s_last_ctrl_ms;
}

void loop() {
#ifdef HARDWARE_BRINGUP_TEST
    bringup_test_loop();
    return;
#endif
    poll_serial_cli();

    const uint32_t now_ms = millis();
    poll_user_button(now_ms);
    update_status_led(now_ms);

    if ((now_ms - s_last_ctrl_ms) >= CONTROL_PERIOD_MS) {
        const uint32_t dt_ms = now_ms - s_last_ctrl_ms;
        s_last_ctrl_ms = now_ms;

        // 1. Deterministic 200 Hz (5 ms) control core runs FIRST with zero I2C latency
        encoder_update(dt_ms);
        controller_update(dt_ms, now_ms);

        // 2. Staggered non-blocking I2C2 timeslice (max 1 tiny transaction per 5 ms slot):
        //    - Slot 0 (every 20 ms / 50 Hz): VL53L1X non-blocking poll (< 0.7 ms)
        //    - Slots 1..3: OLED 16-byte chunk flush (< 0.45 ms each)
        s_i2c_slot = static_cast<uint8_t>((s_i2c_slot + 1U) & 0x03U);
        if (s_i2c_slot == 0U) {
            tof_poll_step(now_ms);
        } else {
            oled_service_step(now_ms);
        }
    }

    // VL53L1X went offline (or was absent at boot): retry only while IDLE, never during a run
    if (g_cfg.tof_enabled && !tof_get_data().online &&
        controller_get_telemetry().state == STATE_IDLE &&
        (now_ms - s_last_tof_retry_ms) >= TOF_RETRY_IDLE_MS) {
        s_last_tof_retry_ms = now_ms;
        (void)tof_init();
    }

    if (s_line_stream && (now_ms - s_last_line_stream_ms) >= 200U) {
        s_last_line_stream_ms = now_ms;
        print_line_stream_row();
    }

    if (s_mon_stream && (now_ms - s_last_mon_ms) >= 200U) {
        s_last_mon_ms = now_ms;
        print_mon_row();
    }

    if (g_cfg.log_enabled && (now_ms - s_last_log_ms) >= 100U) {
        s_last_log_ms = now_ms;
        print_runtime_telemetry();
    }
}
#endif
