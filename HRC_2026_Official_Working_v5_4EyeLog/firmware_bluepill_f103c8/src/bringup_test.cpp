#include "bringup_test.h"

#ifdef HARDWARE_BRINGUP_TEST

#include "config.h"
#include "encoder.h"
#include "line_sensor.h"
#include "motor.h"
#include "pins.h"
#include "test_suite.h"
#include <Arduino.h>
#include <stdio.h>

volatile char     g_bringup_live[256]      = {0};
volatile char     g_bringup_motor_log[512] = {0};
volatile uint32_t g_bringup_trigger        = 0U;

namespace {

int      s_btn_stable    = HIGH;
int      s_btn_last_raw  = HIGH;
uint32_t s_btn_change_ms = 0U;
uint32_t s_last_poll_ms  = 0U;
uint32_t s_last_print_ms = 0U;
uint32_t s_test_runs     = 0U;

bool button_pressed_event(uint32_t now_ms) {
    const int raw = digitalRead(PIN_BTN_USER);
    if (raw != s_btn_last_raw) {
        s_btn_last_raw  = raw;
        s_btn_change_ms = now_ms;
    }
    if ((now_ms - s_btn_change_ms) >= 35U && raw != s_btn_stable) {
        s_btn_stable = raw;
        if (s_btn_stable == LOW) {
            return true;
        }
    }
    return false;
}

bool wait_with_abort(uint32_t duration_ms) {
    const uint32_t start = millis();
    uint32_t last_enc    = start;
    while ((millis() - start) < duration_ms) {
        const uint32_t now = millis();
        if ((now - last_enc) >= CONTROL_PERIOD_MS) {
            encoder_update(now - last_enc);
            last_enc = now;
        }
        if (button_pressed_event(now)) {
            return true;  // aborted by user
        }
        delay(2);
    }
    return false;
}

void run_tb6612_motor_sequence() {
    ++s_test_runs;
    Serial.println("\r\n[BRINGUP] Starting TB6612FNG + 2 Motors test in 1s (LIFT WHEELS!). Press PA2 to abort.");

    // 3 quick blinks as 1-second warning
    for (int i = 0; i < 3; ++i) {
        digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);
        if (wait_with_abort(160U)) {
            motor_coast();
            motor_set_stby(false);
            Serial.println("[BRINGUP] Aborted before start.");
            return;
        }
        digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
        if (wait_with_abort(160U)) {
            motor_coast();
            motor_set_stby(false);
            Serial.println("[BRINGUP] Aborted before start.");
            return;
        }
    }

    constexpr float TEST_PWM = 35.0f;
    struct Step {
        const char* name;
        float       pwm_l;
        float       pwm_r;
        int32_t     dl;
        int32_t     dr;
    };
    Step steps[5] = {
        { "L_FWD",  TEST_PWM,  0.0f,     0, 0 },
        { "L_REV", -TEST_PWM,  0.0f,     0, 0 },
        { "R_FWD",  0.0f,      TEST_PWM, 0, 0 },
        { "R_REV",  0.0f,     -TEST_PWM, 0, 0 },
        { "BOTH",   TEST_PWM,  TEST_PWM, 0, 0 },
    };

    bool aborted = false;
    motor_set_stby(true);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_ON);

    for (int i = 0; i < 5; ++i) {
        encoder_reset();
        motor_set_pwm(steps[i].pwm_l, steps[i].pwm_r);
        if (wait_with_abort(1200U)) {
            aborted = true;
            break;
        }
        steps[i].dl = encoder_get_count_left();
        steps[i].dr = encoder_get_count_right();

        motor_brake();
        if (wait_with_abort(350U)) {
            aborted = true;
            break;
        }
    }

    motor_brake();
    delay(120);
    motor_coast();
    motor_set_stby(false);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);

    char* dst = const_cast<char*>(g_bringup_motor_log);
    snprintf(dst, sizeof(g_bringup_motor_log),
             "MOTOR_TEST #%lu %s\n"
             "L_FWD (+35%%): encL=%ld encR=%ld\n"
             "L_REV (-35%%): encL=%ld encR=%ld\n"
             "R_FWD (+35%%): encL=%ld encR=%ld\n"
             "R_REV (-35%%): encL=%ld encR=%ld\n"
             "BOTH  (+35%%): encL=%ld encR=%ld\n",
             static_cast<unsigned long>(s_test_runs),
             aborted ? "ABORTED" : "DONE",
             static_cast<long>(steps[0].dl), static_cast<long>(steps[0].dr),
             static_cast<long>(steps[1].dl), static_cast<long>(steps[1].dr),
             static_cast<long>(steps[2].dl), static_cast<long>(steps[2].dr),
             static_cast<long>(steps[3].dl), static_cast<long>(steps[3].dr),
             static_cast<long>(steps[4].dl), static_cast<long>(steps[4].dr));

    Serial.println(dst);
}

}  // namespace

void bringup_test_init() {
    config_init_defaults();
    // Keep raw PWM predictable during bringup (disable deadzone boost)
    g_cfg.pwm_deadzone = 0.0f;

    pinMode(PIN_LED_STATUS, OUTPUT);
    digitalWrite(PIN_LED_STATUS, LED_STATUS_OFF);
    pinMode(PIN_BTN_USER, INPUT_PULLUP);

    motor_init();
    encoder_init();
    line_sensor_init();

    Serial.begin(115200);
    delay(250);

#ifdef SWD_PIN_TEST
    test_run_swd_diag();
#endif

    snprintf(const_cast<char*>(g_bringup_motor_log), sizeof(g_bringup_motor_log),
             "MOTOR_TEST: READY (Press PA2 button to spin L/R motors at 35%% PWM)");

    Serial.println("\r\n========================================================");
    Serial.println("  HARDWARE BRINGUP TEST (STM32 Blue Pill + TB6612 + NewWay)");
    Serial.println("  - NewWay BFD-1000: LED PC13 SOLID ON when S1..S5/SLP/NEAR active");
    Serial.println("  - TB6612 + 2 Motors: LIFT WHEELS & press PA2 button (or send 'm')");
    Serial.println("========================================================");

    s_last_poll_ms  = millis();
    s_last_print_ms = s_last_poll_ms;
}

void bringup_test_loop() {
    const uint32_t now_ms = millis();

    // Trigger motor sequence via PA2 button, Serial 'm', OR SWD g_bringup_trigger
    bool run_motors = button_pressed_event(now_ms);
    if (g_bringup_trigger != 0U) {
        g_bringup_trigger = 0U;
        run_motors        = true;
    }
    while (Serial.available() > 0) {
        const int ch = Serial.read();
        if (ch == 'm' || ch == 'M') {
            run_motors = true;
        }
    }
    if (run_motors) {
        run_tb6612_motor_sequence();
        s_last_poll_ms  = millis();
        s_last_print_ms = s_last_poll_ms;
        return;
    }

    if ((now_ms - s_last_poll_ms) >= 20U) {
        const uint32_t dt = now_ms - s_last_poll_ms;
        s_last_poll_ms    = now_ms;
        encoder_update(dt);

        const LineSensorData sen = line_sensor_read(false);
        const bool any_active = (sen.active_count > 0U) || sen.slp_triggered || sen.near_triggered;

        // Visual feedback on PC13: solid ON when NewWay detects line/SLP/NEAR; 1 Hz heartbeat otherwise
        const bool led_on = any_active ? true : ((now_ms % 1000U) < 500U);
        digitalWrite(PIN_LED_STATUS, led_on ? LED_STATUS_ON : LED_STATUS_OFF);

        snprintf(const_cast<char*>(g_bringup_live), sizeof(g_bringup_live),
                 "NEWWAY RAW: S1(PB5)=%d S2(PB8)=%d S3(PB9)=%d S4(PB10)=%d S5(PB11)=%d SLP(PA8)=%d NEAR(PB1)=%d | "
                 "ACTIVE=%u | ENC L=%ld R=%ld",
                 sen.raw_s[0] ? 1 : 0, sen.raw_s[1] ? 1 : 0, sen.raw_s[2] ? 1 : 0,
                 sen.raw_s[3] ? 1 : 0, sen.raw_s[4] ? 1 : 0,
                 (digitalRead(PIN_LINE_SLP) == HIGH) ? 1 : 0,
                 (digitalRead(PIN_LINE_NEAR) == HIGH) ? 1 : 0,
                 static_cast<unsigned>(sen.active_count),
                 static_cast<long>(encoder_get_count_left()),
                 static_cast<long>(encoder_get_count_right()));

        if ((now_ms - s_last_print_ms) >= 250U) {
            s_last_print_ms = now_ms;
            Serial.println(const_cast<const char*>(g_bringup_live));
        }
    }
}

#endif
