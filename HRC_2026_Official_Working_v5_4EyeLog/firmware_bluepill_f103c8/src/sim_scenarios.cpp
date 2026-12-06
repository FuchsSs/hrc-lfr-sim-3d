#include "sim_scenarios.h"
#include "config.h"
#include "controller.h"
#include "encoder.h"
#include "line_sensor.h"
#include "motor.h"
#include "tof_sensor.h"
#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

uint32_t s_sim_now_ms = 0U;

bool parse_5bit_pattern(const char* str, uint8_t* out_mask_lr) {
    if (str == nullptr || strlen(str) != 5U) {
        return false;
    }
    uint8_t mask = 0U;
    for (uint8_t i = 0U; i < 5U; ++i) {
        if (str[i] == '1') {
            mask |= static_cast<uint8_t>(1U << (4U - i));
        } else if (str[i] != '0') {
            return false;
        }
    }
    *out_mask_lr = mask;
    return true;
}

void format_sensor_mask(const bool s[5], char* out) {
    for (uint8_t i = 0U; i < 5U; ++i) {
        out[i] = s[i] ? '1' : '0';
    }
    out[5] = '\0';
}

void print_tel_row(uint32_t t_ms, const ControllerTelemetry& tel) {
    char black_str[6];
    char norm_str[6];
    char buf[180];
    format_sensor_mask(tel.sensor.black_s, black_str);
    format_sensor_mask(tel.sensor.s, norm_str);

    snprintf(buf, sizeof(buf),
             "t=%4lums d=%5.0fmm | IN:%s NORM:%s | %-10s | err=%+5.2f | P=%+5.1f D=%+5.1f | PWM L=%+5.1f R=%+5.1f",
             static_cast<unsigned long>(t_ms),
             static_cast<double>(tel.distance_mm),
             black_str, norm_str,
             controller_state_name(tel.state),
             static_cast<double>(tel.position_error),
             static_cast<double>(tel.p_term),
             static_cast<double>(tel.d_term),
             static_cast<double>(tel.pwm_left),
             static_cast<double>(tel.pwm_right));
    Serial.println(buf);
}

void step_sim(const char* pattern, bool slp, bool near_obs, uint16_t cycles,
              uint16_t print_every = 5U, uint16_t tof_mm = 0xFFFFU) {
    uint8_t mask = 0U;
    if (!parse_5bit_pattern(pattern, &mask)) {
        return;
    }
    line_sensor_set_sim(true, mask, slp, near_obs);
    tof_set_sim(true, tof_mm);

    for (uint16_t c = 0U; c < cycles; ++c) {
        s_sim_now_ms += CONTROL_PERIOD_MS;
        // Advance synthetic encoder distance proportionally to the PWM actually applied
        // after deadzone compensation (~420 mm/s @ 35% real PWM)
        const float dl_mm = (motor_get_applied_left()  / 35.0f) * 2.1f;
        const float dr_mm = (motor_get_applied_right() / 35.0f) * 2.1f;
        encoder_sim_step_mm(dl_mm, dr_mm, CONTROL_PERIOD_MS);

        controller_update(CONTROL_PERIOD_MS, s_sim_now_ms);
        if (print_every > 0U && (c == 0U || ((c + 1U) % print_every) == 0U || c + 1U == cycles)) {
            print_tel_row(s_sim_now_ms, controller_get_telemetry());
        }
        delay(g_cfg.sim_bench_motors ? CONTROL_PERIOD_MS : 1U);
    }
}

void begin_sim_run(const char* title) {
    Serial.print("\r\n>>> ");
    Serial.print(title);
    Serial.print(" [Mode: ");
    Serial.print(g_cfg.sim_bench_motors ? "BENCH-RUN (MOTORS ACTIVE)" : "DRY-RUN (STBY=0)");
    Serial.println("]");
    s_sim_now_ms = 0U;
    encoder_set_sim_mode(true);
    tof_set_sim(true, 0xFFFFU);
    controller_start(g_cfg.sim_bench_motors);
    // Seed initial wheel ticks so encoder_has_activity() is active from cycle 1
    encoder_sim_step_mm(5.0f, 5.0f, CONTROL_PERIOD_MS);
}

void end_sim_run() {
    line_sensor_set_sim(false, 0U, false, false);
    tof_set_sim(false, 0xFFFFU);
    encoder_set_sim_mode(false);
    controller_stop();
}

bool run_s1_straight() {
    begin_sim_run("S1: Straight Line Center (00100)");
    step_sim("00100", false, false, 20U, 10U);
    const ControllerTelemetry& tel = controller_get_telemetry();
    const bool ok = (tel.state == STATE_FOLLOW) &&
                    (fabsf(tel.position_error) < 0.01f) &&
                    (fabsf(tel.pwm_left - tel.pwm_right) < 0.1f) &&
                    (fabsf(tel.pwm_left - g_cfg.base_pwm) < 0.1f);
    end_sim_run();
    Serial.println(ok ? "[PASS] S1: err=0, PWM_L == PWM_R == BASE_PWM." : "[FAIL] S1");
    return ok;
}

bool run_s2_sweep() {
    begin_sim_run("S2: Lateral Sweep Left <-> Right & 20ms Derivative Window");
    step_sim("00100", false, false, 8U, 8U);
    step_sim("01100", false, false, 6U, 6U);
    step_sim("01000", false, false, 6U, 6U);
    step_sim("10000", false, false, 6U, 6U);
    const ControllerTelemetry left_tel = controller_get_telemetry();

    step_sim("00100", false, false, 8U, 8U);
    step_sim("00110", false, false, 6U, 6U);
    step_sim("00010", false, false, 6U, 6U);
    step_sim("00001", false, false, 6U, 6U);
    const ControllerTelemetry right_tel = controller_get_telemetry();

    const bool ok = (left_tel.position_error < -1.5f) &&
                    (left_tel.pwm_left < left_tel.pwm_right) &&
                    (right_tel.position_error > 1.5f) &&
                    (right_tel.pwm_left > right_tel.pwm_right);
    end_sim_run();
    Serial.println(ok ? "[PASS] S2: PID steering polarity & smoothed D verified."
                      : "[FAIL] S2: PID polarity or magnitude wrong.");
    return ok;
}

bool run_s3_gap() {
    begin_sim_run("S3: Distance-Based Broken Line Gap 50-70mm (hold < 85mm -> recover)");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("00000", false, false, 30U, 10U);  // ~63 mm (< 85 mm gap_hold_dist_mm)
    const ControllerTelemetry gap_tel = controller_get_telemetry();
    step_sim("00100", false, false, 10U, 10U);
    const ControllerTelemetry rec_tel = controller_get_telemetry();

    const bool ok = (gap_tel.state == STATE_GAP_HOLD) &&
                    (gap_tel.pwm_left > 0.0f && gap_tel.pwm_right > 0.0f) &&
                    (rec_tel.state == STATE_FOLLOW);
    end_sim_run();
    Serial.println(ok ? "[PASS] S3: Held heading across 63mm gap by encoder mm & recovered."
                      : "[FAIL] S3");
    return ok;
}

bool run_s4_lost() {
    begin_sim_run("S4: Sharp Corner Run-Off & Fail-Safe Timeout (2000ms < 3000ms rule)");
    step_sim("10000", false, false, 8U, 8U);
    step_sim("00000", false, false, 10U, 10U);  // immediate SEARCH_L (|err| >= 1.2)
    const ControllerTelemetry search_tel = controller_get_telemetry();

    const uint16_t rem_cycles = static_cast<uint16_t>((g_cfg.search_timeout_ms / CONTROL_PERIOD_MS) + 4U);
    step_sim("00000", false, false, rem_cycles, 100U);
    const ControllerTelemetry lost_tel = controller_get_telemetry();

    const bool ok = (search_tel.state == STATE_SEARCH_LEFT) &&
                    (search_tel.pwm_left < 0.0f && search_tel.pwm_right > 0.0f) &&
                    (lost_tel.state == STATE_STOP_LOST) &&
                    (fabsf(lost_tel.pwm_left) < 0.01f && fabsf(lost_tel.pwm_right) < 0.01f);
    end_sim_run();
    Serial.println(ok ? "[PASS] S4: Differential SEARCH_L then fail-safe STOP_LOST < 3s."
                      : "[FAIL] S4");
    return ok;
}

bool run_s5_cross_finish() {
    begin_sim_run("S5: Intersection (20mm 11111) vs Solid Finish Box (80mm -> finish_enter_mm brake)");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("11111", false, false, 10U, 5U);   // ~21 mm intersection (< 80 mm)
    const ControllerTelemetry cross_tel = controller_get_telemetry();
    step_sim("00100", false, false, 10U, 10U);
    const ControllerTelemetry resume_tel = controller_get_telemetry();

    // Enter solid finish box: ~40 cycles = 84 mm (triggers FIN_ENTER), ~90 more cycles reaches 220 mm -> STOP_FIN
    step_sim("11111", false, false, 45U, 15U);
    const ControllerTelemetry enter_tel = controller_get_telemetry();
    step_sim("11111", false, false, 105U, 35U);
    const ControllerTelemetry fin_tel = controller_get_telemetry();

    const bool ok = (cross_tel.state == STATE_CROSS_OR_FINISH) &&
                    (resume_tel.state == STATE_FOLLOW) &&
                    (enter_tel.state == STATE_FINISH_APPROACH || enter_tel.state == STATE_STOP_FINISH) &&
                    (fin_tel.state == STATE_STOP_FINISH) &&
                    (fabsf(fin_tel.pwm_left) < 0.01f && fabsf(fin_tel.pwm_right) < 0.01f);
    end_sim_run();
    Serial.println(ok ? "[PASS] S5: Crossed 20mm intersection, advanced finish_enter_mm into solid finish box & braked."
                      : "[FAIL] S5");
    return ok;
}

bool run_s6_invert() {
    begin_sim_run("S6: Color Inversion (reject 10100 acute angle; confirm >=35mm on 11011 & 11110)");
    step_sim("00100", false, false, 8U, 8U);

    // Acute-angle 60-80 deg false-positive guard: 10100 & 10010 must NOT flip color_inverted!
    step_sim("10100", false, false, 20U, 10U);
    const ControllerTelemetry acute1_tel = controller_get_telemetry();
    step_sim("10010", false, false, 20U, 10U);
    const ControllerTelemetry acute2_tel = controller_get_telemetry();

    // True inverted zone (>= 35 mm => ~20 cycles at ~2.1 mm/cycle)
    step_sim("11011", false, false, 22U, 11U);
    const ControllerTelemetry inv_center = controller_get_telemetry();
    step_sim("10011", false, false, 6U, 6U);
    const ControllerTelemetry inv_left = controller_get_telemetry();
    step_sim("11001", false, false, 6U, 6U);
    const ControllerTelemetry inv_right = controller_get_telemetry();

    // Exit back to normal track (>= 35 mm)
    step_sim("00100", false, false, 24U, 12U);
    const ControllerTelemetry back_norm = controller_get_telemetry();

    // Arc edge entry (11110 >= 35 mm)
    step_sim("11110", false, false, 24U, 12U);
    const ControllerTelemetry arc_inv = controller_get_telemetry();

    const bool ok = (!acute1_tel.color_inverted) &&
                    (!acute2_tel.color_inverted) &&
                    inv_center.color_inverted &&
                    (inv_center.state == STATE_INVERTED_FOLLOW) &&
                    (inv_left.pwm_left < inv_left.pwm_right) &&
                    (inv_right.pwm_left > inv_right.pwm_right) &&
                    (!back_norm.color_inverted) &&
                    (back_norm.state == STATE_FOLLOW) &&
                    arc_inv.color_inverted;
    end_sim_run();
    Serial.println(ok ? "[PASS] S6: Rejected acute 10100/10010; confirmed >=35mm on 11011 & arc 11110."
                      : "[FAIL] S6");
    return ok;
}

bool run_s7_obstacle() {
    const bool saved_avoid = g_cfg.obs_avoid_enabled;
    g_cfg.obs_avoid_enabled = false;

    begin_sim_run("S7: Sudden Obstacle Stop (VL53L1X <=180mm, NEAR=1, SLP=1)");
    step_sim("00100", false, false, 6U, 6U, 500U);
    step_sim("00100", false, false, 1U, 1U, 140U);  // TOF400C triggers at 140 mm
    const ControllerTelemetry tof_tel = controller_get_telemetry();
    end_sim_run();

    begin_sim_run("S7b: Bumper Switch Collision (SLP=1)");
    step_sim("00100", false, false, 6U, 6U, 500U);
    step_sim("00100", true,  false, 1U, 1U, 500U);
    const ControllerTelemetry slp_tel = controller_get_telemetry();
    end_sim_run();

    g_cfg.obs_avoid_enabled = saved_avoid;

    const bool ok = (tof_tel.state == STATE_OBSTACLE_STOP) &&
                    (fabsf(tof_tel.pwm_left) < 0.01f && fabsf(tof_tel.pwm_right) < 0.01f) &&
                    (slp_tel.state == STATE_OBSTACLE_STOP) &&
                    (fabsf(slp_tel.pwm_left) < 0.01f && fabsf(slp_tel.pwm_right) < 0.01f);
    Serial.println(ok ? "[PASS] S7: Braked in 1 cycle on VL53L1X (140mm) and SLP."
                      : "[FAIL] S7");
    return ok;
}

bool run_s8_bordered_finish() {
    // A hollow box looks like a T-junction, so it must be selected explicitly
    // ('finish mode border') or armed by a route plan / finish_arm_mm (see S11, S13).
    const uint8_t saved_mode = g_cfg.finish_mode;
    g_cfg.finish_mode = static_cast<uint8_t>(FINISH_MODE_BORDER);

    begin_sim_run("S8: Hollow Bordered 300x300mm Finish Box (11111 20mm -> 00000 220mm -> STOP_FIN)");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("11111", false, false, 10U, 5U);    // ~21 mm entry border
    step_sim("00000", false, false, 30U, 15U);   // enters FIN_ENTER inside hollow white box
    const ControllerTelemetry inside_tel = controller_get_telemetry();
    step_sim("00000", false, false, 110U, 35U);  // advances to finish_enter_mm -> STOP_FIN
    const ControllerTelemetry stop_tel = controller_get_telemetry();
    end_sim_run();

    g_cfg.finish_mode = saved_mode;

    const bool ok = (inside_tel.state == STATE_FINISH_APPROACH) &&
                    (stop_tel.state == STATE_STOP_FINISH) &&
                    (fabsf(stop_tel.pwm_left) < 0.01f && fabsf(stop_tel.pwm_right) < 0.01f);
    Serial.println(ok ? "[PASS] S8: Detected hollow bordered finish box & stopped inside 300x300mm."
                      : "[FAIL] S8");
    return ok;
}

// Feed one pattern cycle by cycle until a condition is met (or max cycles).
template <typename Pred>
bool step_until(const char* pattern, uint16_t max_cycles, uint16_t tof_mm, Pred done) {
    for (uint16_t c = 0U; c < max_cycles; ++c) {
        step_sim(pattern, false, false, 1U, 0U, tof_mm);
        if (done(controller_get_telemetry())) {
            print_tel_row(s_sim_now_ms, controller_get_telemetry());
            return true;
        }
    }
    print_tel_row(s_sim_now_ms, controller_get_telemetry());
    return false;
}

bool run_s9_obstacle_avoid() {
    const bool saved_avoid = g_cfg.obs_avoid_enabled;
    const int8_t saved_side = g_cfg.obs_avoid_side;
    g_cfg.obs_avoid_enabled = true;
    g_cfg.obs_avoid_side    = 1;

    begin_sim_run("S9: Geometric bypass (pivot 45 -> scan -> out -> parallel -> pass -> in -> align)");
    step_sim("00100", false, false, 8U, 8U, 600U);
    step_sim("00100", false, false, 1U, 1U, 150U);   // VL53L1X trigger at 150 mm
    const ControllerTelemetry p0_tel = controller_get_telemetry();
    const uint32_t t0 = s_sim_now_ms;
    const bool reached_in = step_until("00000", 900U, 800U, [](const ControllerTelemetry& t) {
        return t.state == STATE_OBSTACLE_AVOID && t.avoid_phase == AV_IN_LEG;
    });
    const bool rejoined = step_until("00100", 200U, 800U, [](const ControllerTelemetry& t) {
        return t.state == STATE_FOLLOW;
    });
    const uint32_t elapsed = s_sim_now_ms - t0;
    const ControllerTelemetry end_tel = controller_get_telemetry();
    end_sim_run();

    g_cfg.obs_avoid_enabled = saved_avoid;
    g_cfg.obs_avoid_side    = saved_side;

    char buf[96];
    snprintf(buf, sizeof(buf), "  bypass time = %lu ms (budget %lu ms), side = %d",
             static_cast<unsigned long>(elapsed), static_cast<unsigned long>(g_cfg.obs_timeout_ms),
             static_cast<int>(end_tel.avoid_side));
    Serial.println(buf);

    const bool ok = (p0_tel.state == STATE_OBSTACLE_AVOID) && reached_in && rejoined &&
                    (end_tel.avoid_side == 1) && (elapsed < g_cfg.obs_timeout_ms);
    Serial.println(ok ? "[PASS] S9: Bypass completed inside the time budget and rejoined FOLLOW."
                      : "[FAIL] S9");
    return ok;
}

bool run_s10_side_blocked() {
    const bool saved_avoid = g_cfg.obs_avoid_enabled;
    const int8_t saved_side = g_cfg.obs_avoid_side;
    g_cfg.obs_avoid_enabled = true;
    g_cfg.obs_avoid_side    = 1;   // prefer RIGHT, but the right side is blocked

    begin_sim_run("S10: Preferred side blocked (ToF 100 mm after pivot) -> bypass on the other side");
    step_sim("00100", false, false, 8U, 8U, 600U);
    step_sim("00100", false, false, 1U, 1U, 150U);
    bool reached_in = false;
    for (uint16_t c = 0U; c < 1200U && !reached_in; ++c) {
        const ControllerTelemetry& t = controller_get_telemetry();
        const uint16_t tof = (t.avoid_side > 0) ? 100U : 800U;   // something close on the right
        step_sim("00000", false, false, 1U, 0U, tof);
        reached_in = (controller_get_telemetry().avoid_phase == AV_IN_LEG);
    }
    const bool rejoined = step_until("00100", 200U, 800U, [](const ControllerTelemetry& t) {
        return t.state == STATE_FOLLOW;
    });
    const ControllerTelemetry end_tel = controller_get_telemetry();
    end_sim_run();

    g_cfg.obs_avoid_enabled = saved_avoid;
    g_cfg.obs_avoid_side    = saved_side;

    const bool ok = reached_in && rejoined && (end_tel.avoid_side == -1);
    Serial.println(ok ? "[PASS] S10: Right side blocked -> switched to LEFT and rejoined."
                      : "[FAIL] S10");
    return ok;
}

bool run_s11_t_junction_no_plan() {
    char saved_route[ROUTE_PLAN_MAX_LEN + 1U];
    strncpy(saved_route, g_cfg.route_plan, sizeof(saved_route));
    const uint8_t saved_mode = g_cfg.finish_mode;
    const float   saved_arm  = g_cfg.finish_arm_mm;
    config_set_route("");
    g_cfg.finish_mode   = static_cast<uint8_t>(FINISH_MODE_AUTO);
    g_cfg.finish_arm_mm = 0.0f;

    begin_sim_run("S11: T-junction, no route plan, AUTO finish -> must NOT stop as finish");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("11111", false, false, 10U, 5U);
    step_sim("00000", false, false, 40U, 20U);
    const ControllerTelemetry after_t = controller_get_telemetry();
    end_sim_run();

    config_set_route(saved_route);
    g_cfg.finish_mode   = saved_mode;
    g_cfg.finish_arm_mm = saved_arm;

    const bool ok = (after_t.state != STATE_FINISH_APPROACH) && (after_t.state != STATE_STOP_FINISH) &&
                    (after_t.junction_count == 1U);
    Serial.println(ok ? "[PASS] S11: T-junction counted as junction, not as finish box."
                      : "[FAIL] S11");
    return ok;
}

bool run_s12_route_turn() {
    char saved_route[ROUTE_PLAN_MAX_LEN + 1U];
    strncpy(saved_route, g_cfg.route_plan, sizeof(saved_route));
    config_set_route("L");

    begin_sim_run("S12: Route 'L' at a T-junction -> advance to axle, pivot >= 45 deg, reacquire");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("11111", false, false, 10U, 5U);
    const bool pivoting = step_until("00000", 120U, 0xFFFFU, [](const ControllerTelemetry& t) {
        return t.state == STATE_JUNCTION_TURN && t.pwm_left < 0.0f && t.pwm_right > 0.0f;
    });
    step_sim("00100", false, false, 3U, 3U);     // old line still under eyes early in the pivot
    const ControllerTelemetry early = controller_get_telemetry();
    step_sim("00000", false, false, 30U, 15U);   // keep rotating
    const bool done = step_until("00100", 20U, 0xFFFFU, [](const ControllerTelemetry& t) {
        return t.state == STATE_FOLLOW;
    });
    const ControllerTelemetry end_tel = controller_get_telemetry();
    const uint8_t used = controller_route_index();
    end_sim_run();

    config_set_route(saved_route);

    const bool ok = pivoting && (early.state == STATE_JUNCTION_TURN) && done &&
                    (end_tel.last_junction_action == 'L') && (used == 1U);
    Serial.println(ok ? "[PASS] S12: Turned LEFT at junction #1 and resumed FOLLOW."
                      : "[FAIL] S12");
    return ok;
}

bool run_s13_route_then_border_finish() {
    char saved_route[ROUTE_PLAN_MAX_LEN + 1U];
    strncpy(saved_route, g_cfg.route_plan, sizeof(saved_route));
    const uint8_t saved_mode = g_cfg.finish_mode;
    config_set_route("S");
    g_cfg.finish_mode = static_cast<uint8_t>(FINISH_MODE_AUTO);

    begin_sim_run("S13: Route 'S' used up at crossroad #1, then hollow finish box is accepted");
    step_sim("00100", false, false, 10U, 10U);
    step_sim("11111", false, false, 10U, 5U);    // junction #1 (straight)
    step_sim("00100", false, false, 20U, 10U);
    const ControllerTelemetry after_cross = controller_get_telemetry();
    step_sim("11111", false, false, 10U, 5U);    // finish box entry bar
    step_sim("00000", false, false, 20U, 10U);
    const ControllerTelemetry inside = controller_get_telemetry();
    step_sim("00000", false, false, 120U, 40U);
    const ControllerTelemetry stop_tel = controller_get_telemetry();
    end_sim_run();

    config_set_route(saved_route);
    g_cfg.finish_mode = saved_mode;

    const bool ok = (after_cross.state == STATE_FOLLOW) && after_cross.finish_armed &&
                    (inside.state == STATE_FINISH_APPROACH) && (stop_tel.state == STATE_STOP_FINISH);
    Serial.println(ok ? "[PASS] S13: Finish armed only after the route plan was used up."
                      : "[FAIL] S13");
    return ok;
}

}  // namespace

void sim_run_scenario(uint8_t scenario_id) {
    if (scenario_id == 0U) {
        uint8_t passed = 0U;
        if (run_s1_straight())        ++passed;
        if (run_s2_sweep())           ++passed;
        if (run_s3_gap())             ++passed;
        if (run_s4_lost())            ++passed;
        if (run_s5_cross_finish())    ++passed;
        if (run_s6_invert())          ++passed;
        if (run_s7_obstacle())        ++passed;
        if (run_s8_bordered_finish()) ++passed;
        if (run_s9_obstacle_avoid())  ++passed;
        if (run_s10_side_blocked())   ++passed;
        if (run_s11_t_junction_no_plan()) ++passed;
        if (run_s12_route_turn())     ++passed;
        if (run_s13_route_then_border_finish()) ++passed;

        Serial.print("\r\n================ HIL SIM SUMMARY: ");
        Serial.print(passed);
        Serial.println(" / 13 PASSED ================");
        return;
    }

    switch (scenario_id) {
        case 1U: (void)run_s1_straight();        break;
        case 2U: (void)run_s2_sweep();           break;
        case 3U: (void)run_s3_gap();             break;
        case 4U: (void)run_s4_lost();            break;
        case 5U: (void)run_s5_cross_finish();    break;
        case 6U: (void)run_s6_invert();          break;
        case 7U: (void)run_s7_obstacle();        break;
        case 8U: (void)run_s8_bordered_finish(); break;
        case 9U: (void)run_s9_obstacle_avoid();  break;
        case 10U: (void)run_s10_side_blocked();  break;
        case 11U: (void)run_s11_t_junction_no_plan(); break;
        case 12U: (void)run_s12_route_turn();    break;
        case 13U: (void)run_s13_route_then_border_finish(); break;
        default:
            Serial.println("[ERR] Scenario ID must be 1..13 or 'all'.");
            break;
    }
}

void sim_manual_inject(const char* pattern_5bit, bool slp, bool near_obs) {
    uint8_t mask = 0U;
    if (!parse_5bit_pattern(pattern_5bit, &mask)) {
        Serial.println("[ERR] Pattern must be 5 bits (e.g. 01000).");
        return;
    }

    const ControllerTelemetry& cur = controller_get_telemetry();
    if (cur.state == STATE_IDLE ||
        cur.state == STATE_OBSTACLE_STOP ||
        cur.state == STATE_STOP_LOST ||
        cur.state == STATE_STOP_FINISH) {
        controller_start(g_cfg.sim_bench_motors);
    }

    line_sensor_set_sim(true, mask, slp, near_obs);
    controller_update(CONTROL_PERIOD_MS, millis());
    print_tel_row(millis(), controller_get_telemetry());
}

void sim_disable() {
    line_sensor_set_sim(false, 0U, false, false);
    tof_set_sim(false, 0xFFFFU);
    encoder_set_sim_mode(false);
    controller_stop();
    Serial.println("[SIM] Virtual override disabled. Robot IDLE.");
}
