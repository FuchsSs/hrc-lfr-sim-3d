#include "controller.h"
#include "config.h"
#include "encoder.h"
#include "motor.h"
#include "tof_sensor.h"
#include <Arduino.h>
#include <math.h>
#include <string.h>

namespace {

constexpr float DEG_PER_RAD = 57.29578f;

ControllerTelemetry s_tel{};
uint32_t            s_state_enter_ms       = 0U;
uint32_t            s_lost_start_ms        = 0U;
float               s_last_error           = 0.0f;
float               s_integral             = 0.0f;
bool                s_first_follow_cycle   = true;

// 4-sample (20 ms) sliding window for digital-sensor derivative smoothing
float               s_err_hist[DERIV_WINDOW_SAMPLES];
uint32_t            s_dt_hist[DERIV_WINDOW_SAMPLES];
uint8_t             s_err_hist_idx         = 0U;

// Color inversion distance + multi-cycle confirmation
uint8_t             s_invert_confirm_cnt   = 0U;
float               s_invert_start_dist_mm = 0.0f;
uint32_t            s_invert_start_ms      = 0U;

// Encoder-distance anchors for gap hold and finish zone
float               s_run_start_dist_mm    = 0.0f;
float               s_gap_start_dist_mm    = 0.0f;
float               s_cross_start_dist_mm  = 0.0f;
float               s_finish_entry_dist_mm = 0.0f;
bool                s_finish_is_border     = false;
uint32_t            s_s3_stable_ms         = 0U;    // v4: thoi gian S3 dang bam thang on dinh
bool                s_s3_finish_mode       = false; // v4: vao dich theo S3 mat line -> chay them 1s roi phanh

// Route plan / junction turn
uint8_t             s_route_idx            = 0U;
int8_t              s_jt_dir               = 0;     // -1 = left, +1 = right
uint8_t             s_jt_phase             = 0U;    // 0 = advance, 1 = pivot
uint32_t            s_jt_start_ms          = 0U;
uint32_t            s_jt_phase_ms          = 0U;
float               s_jt_l0                = 0.0f;
float               s_jt_r0                = 0.0f;

// Obstacle bypass
uint8_t             s_av_phase             = AV_PIVOT_OUT;
int8_t              s_av_side              = 1;
uint8_t             s_av_sides_tried       = 0U;
uint8_t             s_av_scan_ray          = 0U;    // 0 = corridor centre, 1 = corridor outer edge
uint32_t            s_av_start_ms          = 0U;
uint32_t            s_av_phase_ms          = 0U;
float               s_av_seg_start_mm      = 0.0f;
float               s_av_l0                = 0.0f;
float               s_av_r0                = 0.0f;
float               s_av_obs_dist_mm       = 0.0f;

// Corner hint latch (90 deg L-corners & 60-80 deg acute V-corners)
int8_t              s_corner_hint_dir      = 0;     // -1 = left, +1 = right, 0 = none
float               s_corner_hint_dist_mm  = 0.0f;
uint32_t            s_corner_hint_ms       = 0U;
bool                s_center_clear_active  = false;
float               s_center_clear_dist_mm = 0.0f;
bool                s_peek_active          = false;
float               s_peek_start_dist_mm   = 0.0f;
uint8_t             s_start_exit_phase     = 0U;    // 0=done, 1=white inside Start box, 2=crossing bottom border straight
float               s_start_border_dist_mm = 0.0f;
uint32_t            s_start_border_ms      = 0U;
uint8_t             s_capture_brake_cycles = 0U;    // brief Short-Brake when catching line from SEARCH

// ---------------------------------------------------------------------------
// Small helpers
// ---------------------------------------------------------------------------
// Classify sharp corner patterns on 5-eye sensor bar:
//  -2 / +2 : acute 60-80 deg V-corner (10100, 10010, 11010 / mirror)
//  -1 / +1 : 90 deg L-corner (11100, 11110 / mirror) or hard outer edge (10000 / 00001)
//   0      : straight or gentle curve
int8_t detect_corner_pattern(const bool s[5], uint8_t active_count) {
    if (active_count == 0U || active_count == 5U) {
        return 0;
    }
    // Acute V-corner: outer eye + separated inner eye, opposite outer eye clear
    const bool acute_left  = s[0] && !s[4] &&
                             ((!s[1] && (s[2] || s[3])) || (s[1] && !s[2] && s[3]));
    const bool acute_right = s[4] && !s[0] &&
                             ((!s[3] && (s[2] || s[1])) || (s[3] && !s[2] && s[1]));
    if (acute_left)  return -2;
    if (acute_right) return  2;

    // 90 deg L-corner (3 or 4 contiguous eyes anchored at outer edge) or hard outer edge (S1 / S5)
    const bool l90_left  = (s[0] && s[1] && s[2] && !s[4]) || (s[0] && active_count == 1U);
    const bool l90_right = (s[4] && s[3] && s[2] && !s[0]) || (s[4] && active_count == 1U);
    if (l90_left)  return -1;
    if (l90_right) return  1;

    return 0;
}

void latch_corner_hint(int8_t dir, float avg_dist, uint32_t now_ms) {
    s_corner_hint_dir      = (dir < 0) ? -1 : 1;
    s_corner_hint_dist_mm  = avg_dist;
    s_corner_hint_ms       = now_ms;
    s_center_clear_active  = false;
}

bool corner_hint_active(float avg_dist, uint32_t now_ms, bool has_enc) {
    if (s_corner_hint_dir == 0) {
        return false;
    }
    const bool valid = has_enc ? ((avg_dist - s_corner_hint_dist_mm) <= CORNER_HINT_WINDOW_MM)
                               : ((now_ms - s_corner_hint_ms) <= CORNER_HINT_WINDOW_MS);
    if (!valid) {
        s_corner_hint_dir = 0;
        return false;
    }
    return true;
}
void reset_derivative_window(float seed_error) {
    for (uint8_t i = 0U; i < DERIV_WINDOW_SAMPLES; ++i) {
        s_err_hist[i] = seed_error;
        s_dt_hist[i]  = CONTROL_PERIOD_MS;
    }
    s_err_hist_idx = 0U;
}

float clampf(float v, float lo, float hi) {
    return (v < lo) ? lo : ((v > hi) ? hi : v);
}

// Heading change (deg, +CCW = left) since the reference wheel distances l0/r0.
float yaw_deg_since(float l0, float r0) {
    const float dl = encoder_get_distance_left_mm()  - l0;
    const float dr = encoder_get_distance_right_mm() - r0;
    return (dr - dl) / ROBOT_TRACK_WIDTH_MM * DEG_PER_RAD;
}

uint8_t route_len() {
    return static_cast<uint8_t>(strlen(g_cfg.route_plan));
}

char route_take() {
    if (s_route_idx < route_len()) {
        return g_cfg.route_plan[s_route_idx++];
    }
    return 'S';
}

// Finish detection is only allowed once the whole route plan has been used AND
// (optionally) a minimum run distance has been covered. This stops every T-junction
// or crossroad on the course from being mistaken for the 300x300 mm finish box.
bool finish_armed(float avg_dist) {
    const bool route_done = (s_route_idx >= route_len());
    const bool dist_ok    = (g_cfg.finish_arm_mm <= 0.0f) ||
                            ((avg_dist - s_run_start_dist_mm) >= g_cfg.finish_arm_mm);
    return route_done && dist_ok;
}

bool solid_finish_allowed(float avg_dist) {
    return g_cfg.finish_stop_enabled && finish_armed(avg_dist) &&
           ((g_cfg.finish_mode == FINISH_MODE_SOLID) || (g_cfg.finish_mode == FINISH_MODE_AUTO));
}

// A hollow (bordered) box looks exactly like a T-junction to 5 line eyes
// ("11111" then "00000"). In AUTO mode it is therefore only accepted when the team
// has told the robot where the finish is (route plan or finish_arm_mm).
bool border_finish_allowed(float avg_dist) {
    if (!g_cfg.finish_stop_enabled || !finish_armed(avg_dist)) {
        return false;
    }
    if (g_cfg.finish_mode == FINISH_MODE_BORDER) {
        return true;
    }
    if (g_cfg.finish_mode == FINISH_MODE_AUTO) {
        return (route_len() > 0U) || (g_cfg.finish_arm_mm > 0.0f);
    }
    return false;
}

bool is_inverted_pattern(const bool s[5], uint8_t active_count) {
    // Require active_count >= 3 to reject acute-angle (60-80 deg) V-corner patterns
    // such as 10100, 10010, 01010, 10001 (which only have 2 active sensors).
    if (active_count < 3U || active_count >= 5U) {
        return false;
    }

    // Case A: White line (0) flanked on both sides by black background (1):
    // matches 11011, 10011, 11001, 10111, 11101.
    for (uint8_t i = 0U; i < 3U; ++i) {
        if (!s[i]) {
            continue;
        }
        for (uint8_t j = i + 1U; j < 4U; ++j) {
            if (s[j]) {
                continue;
            }
            for (uint8_t k = j + 1U; k < 5U; ++k) {
                if (s[k]) {
                    return true;
                }
            }
        }
    }

    // Case B: Curved/arc entry into inverted zone where white line hugs outer sensor:
    // matches 11110 or 01111. Protected against intersections by >= 35 mm encoder confirm.
    const bool arc_right = s[0] && s[1] && s[2] && s[3] && !s[4];
    const bool arc_left  = !s[0] && s[1] && s[2] && s[3] && s[4];
    return arc_right || arc_left;
}

void set_state(RobotState next_state, uint32_t now_ms) {
    if (s_tel.state != next_state) {
        s_tel.state            = next_state;
        s_state_enter_ms       = now_ms;
        s_tel.state_elapsed_ms = 0U;
    } else {
        s_tel.state_elapsed_ms = now_ms - s_state_enter_ms;
    }
}

bool is_stopped_state(RobotState state) {
    return (state == STATE_IDLE) ||
           (state == STATE_OBSTACLE_STOP) ||
           (state == STATE_STOP_LOST) ||
           (state == STATE_STOP_FINISH);
}

void finish_output(uint32_t start_us) {
    s_tel.pwm_left         = motor_get_last_left();
    s_tel.pwm_right        = motor_get_last_right();
    s_tel.reaction_time_us = micros() - start_us;
}

// Command both wheels directly (no PID) and record telemetry.
void output_open_loop(float left, float right, uint32_t start_us, float shown_error = 0.0f) {
    motor_set_pwm(left, right);
    s_tel.position_error = shown_error;
    s_tel.p_term         = 0.0f;
    s_tel.i_term         = 0.0f;
    s_tel.d_term         = 0.0f;
    s_tel.pid_out        = 0.0f;
    finish_output(start_us);
}

void brake_and_record(RobotState stop_state, uint32_t now_ms, uint32_t start_us) {
    motor_brake();
    set_state(stop_state, now_ms);
    s_tel.p_term   = 0.0f;
    s_tel.i_term   = 0.0f;
    s_tel.d_term   = 0.0f;
    s_tel.pid_out  = 0.0f;
    finish_output(start_us);
    s_tel.pwm_left  = 0.0f;
    s_tel.pwm_right = 0.0f;
}

void enter_follow(uint32_t now_ms) {
    s_first_follow_cycle = true;
    s_integral           = 0.0f;
    set_state(s_tel.color_inverted ? STATE_INVERTED_FOLLOW : STATE_FOLLOW, now_ms);
}

void enter_search(int8_t dir, uint32_t lost_since_ms, uint32_t now_ms) {
    s_lost_start_ms = lost_since_ms;
    s_last_error    = (dir < 0) ? -2.0f : 2.0f;
    set_state((dir < 0) ? STATE_SEARCH_LEFT : STATE_SEARCH_RIGHT, now_ms);
}

// ---------------------------------------------------------------------------
// Junction turn (route plan 'L' / 'R')
// ---------------------------------------------------------------------------
void start_junction_turn(int8_t dir, uint32_t now_ms) {
    s_jt_dir      = (dir < 0) ? -1 : 1;
    s_jt_phase    = 0U;
    s_jt_start_ms = now_ms;
    s_jt_phase_ms = now_ms;
    set_state(STATE_JUNCTION_TURN, now_ms);
}

// Returns true when it produced the motor command for this cycle.
// Returns false after switching to FOLLOW so the caller runs the PID immediately.
bool run_junction_turn(const LineSensorData& sen, uint32_t now_ms, float avg_dist,
                       bool has_enc, uint32_t start_us) {
    if ((now_ms - s_jt_start_ms) >= JUNCTION_TIMEOUT_MS) {
        enter_search(s_jt_dir, now_ms, now_ms);
        const float p = PIVOT_PWM;
        output_open_loop((s_jt_dir < 0) ? -p : p, (s_jt_dir < 0) ? p : -p, start_us);
        return true;
    }

    if (s_jt_phase == 0U) {
        // Phase 0: keep going straight until the wheel axle is over the junction centre
        const bool done = has_enc ? ((avg_dist - s_cross_start_dist_mm) >= JUNCTION_ADVANCE_MM)
                                  : ((now_ms - s_jt_phase_ms) >= 150U);
        if (!done) {
            const float v = 0.75f * g_cfg.base_pwm;
            output_open_loop(v, v, start_us);
            return true;
        }
        s_jt_phase    = 1U;
        s_jt_phase_ms = now_ms;
        s_jt_l0       = encoder_get_distance_left_mm();
        s_jt_r0       = encoder_get_distance_right_mm();
    }

    // Phase 1: pivot in place. The line we came on (or the straight branch of a "+")
    // is under the eyes at the start, so a minimum rotation is required first.
    const float yaw_abs = fabsf(yaw_deg_since(s_jt_l0, s_jt_r0));
    const bool  min_ok  = has_enc ? (yaw_abs >= JUNCTION_MIN_YAW_DEG)
                                  : ((now_ms - s_jt_phase_ms) >= 250U);
    const bool  line_ok = sen.s[1] || sen.s[2] || sen.s[3];

    if (min_ok && line_ok) {
        s_last_error = 0.0f;
        enter_follow(now_ms);
        return false;
    }
    if (has_enc && yaw_abs >= JUNCTION_MAX_YAW_DEG) {
        enter_search(s_jt_dir, now_ms, now_ms);
    }
    const float p = PIVOT_PWM;
    output_open_loop((s_jt_dir < 0) ? -p : p, (s_jt_dir < 0) ? p : -p, start_us,
                     (s_jt_dir < 0) ? -2.5f : 2.5f);
    return true;
}

// Called on the first cycle after a full-width bar (11111) ends.
// Returns true when it produced the motor command for this cycle.
bool handle_junction_exit(const LineSensorData& sen, uint32_t now_ms, float avg_dist,
                          bool has_enc, uint32_t start_us) {
    const bool to_white = (sen.active_count == 0U);

    // 1. Hollow 300x300 mm finish box (only when armed, see border_finish_allowed)
    if (to_white && border_finish_allowed(avg_dist)) {
        const float bar_mm = avg_dist - s_cross_start_dist_mm;
        const bool  bar_ok = has_enc ? (bar_mm >= DEFAULT_FINISH_BORDER_MIN)
                                     : ((now_ms - s_state_enter_ms) >= 15U);
        if (bar_ok) {
            s_finish_is_border = true;
            set_state(STATE_FINISH_APPROACH, now_ms);
            const float v = 0.75f * g_cfg.base_pwm;
            output_open_loop(v, v, start_us);
            return true;
        }
    }

    // 2. Otherwise it is a junction: consume the next route action
    if (s_tel.junction_count < 255U) {
        ++s_tel.junction_count;
    }
    const char act = route_take();
    s_tel.last_junction_action = act;

    if (act == 'L' || act == 'R') {
        start_junction_turn((act == 'L') ? -1 : 1, now_ms);
        return run_junction_turn(sen, now_ms, avg_dist, has_enc, start_us);
    }

    // 'S': a crossroad continues straight (normal tracking below). A T-junction has no
    // straight branch -> falls through to the 00000 handling (GAP_HOLD then SEARCH).
    return false;
}

// ---------------------------------------------------------------------------
// Obstacle bypass
// ---------------------------------------------------------------------------
float av_yaw() {
    return yaw_deg_since(s_av_l0, s_av_r0);
}

// A search started at the end of a bypass must stop no later than
// avoid_start + obs_timeout_ms (the search fail-safe is now - lost_since >= search_timeout).
uint32_t av_search_lost_since() {
    return s_av_start_ms + g_cfg.obs_timeout_ms - g_cfg.search_timeout_ms;
}

void av_set_phase(uint8_t phase, uint32_t now_ms) {
    s_av_phase        = phase;
    s_av_phase_ms     = now_ms;
    s_av_seg_start_mm = encoder_get_distance_avg_mm();
    s_tel.avoid_phase = phase;
}

// Pivot in place toward an absolute heading (deg, relative to the heading at trigger).
bool av_pivot_to(float target_deg, uint32_t start_us) {
    const float err = target_deg - av_yaw();
    if (fabsf(err) <= OBS_PIVOT_LEAD_DEG) {
        return true;
    }
    const float p = PIVOT_PWM;
    if (err > 0.0f) {
        output_open_loop(-p, p, start_us);    // turn left (CCW)
    } else {
        output_open_loop(p, -p, start_us);    // turn right (CW)
    }
    return false;
}

// Straight leg holding a heading with a small P correction on encoder yaw.
void av_drive_hold(float target_deg, uint32_t start_us) {
    const float err  = target_deg - av_yaw();
    const float corr = clampf(OBS_YAW_KP * err, -15.0f, 15.0f);
    const float v    = g_cfg.obs_pwm;
    output_open_loop(v - corr, v + corr, start_us);
}

void start_obstacle_avoid(const TofData& tof, bool tof_hit, uint32_t now_ms) {
    s_av_start_ms     = now_ms;
    s_av_side         = (g_cfg.obs_avoid_side < 0) ? -1 : 1;
    s_av_sides_tried  = 1U;
    s_av_scan_ray     = 0U;
    s_av_l0           = encoder_get_distance_left_mm();
    s_av_r0           = encoder_get_distance_right_mm();
    s_av_obs_dist_mm  = (tof_hit && tof.distance_mm < 2000U) ? static_cast<float>(tof.distance_mm)
                                                             : static_cast<float>(OBS_NEAR_ASSUMED_MM);
    s_tel.avoid_side  = s_av_side;
    av_set_phase(AV_PIVOT_OUT, now_ms);
    set_state(STATE_OBSTACLE_AVOID, now_ms);
}

void run_obstacle_avoid(const LineSensorData& sen, uint32_t now_ms, bool has_enc, uint32_t start_us) {
    // Whole manoeuvre budget. The line leaves the gap between the wheels only during
    // part of it, so finishing inside obs_timeout_ms (3 s) keeps the 3 s rule safe.
    if ((now_ms - s_av_start_ms) >= g_cfg.obs_timeout_ms) {
        brake_and_record(STATE_STOP_LOST, now_ms, start_us);
        return;
    }
    // The manoeuvre is geometric: without encoders it cannot be done safely.
    if (!has_enc) {
        brake_and_record(STATE_OBSTACLE_STOP, now_ms, start_us);
        return;
    }

    const float th_rad   = OBS_TURN_DEG / DEG_PER_RAD;
    const float out_len  = OBS_LATERAL_MM / sinf(th_rad);              // hypotenuse of the out-leg
    const float fwd_out  = OBS_LATERAL_MM / tanf(th_rad);              // forward progress of out-leg
    const float pass_len = fmaxf(0.0f, ROBOT_FRONT_FROM_AXLE + s_av_obs_dist_mm + OBS_RADIUS_MM +
                                       ROBOT_REAR_FROM_AXLE + OBS_PASS_MARGIN_MM - fwd_out);
    const float seg      = encoder_get_distance_avg_mm() - s_av_seg_start_mm;
    const float side     = static_cast<float>(s_av_side);              // +1 = bypass on the right
    const float out_hdg  = -side * OBS_TURN_DEG;                       // right bypass -> turn right (negative yaw)
    const float in_hdg   =  side * OBS_TURN_DEG;
    // Side scan with 2 rays from the axle toward the corridor the robot will use beside
    // the obstacle: ray 0 -> where the robot CENTRE passes (lateral OBS_LATERAL_MM),
    // ray 1 -> where the robot OUTER EDGE passes (lateral + half width). Anything the ToF
    // sees closer than that point (+margin) along a ray is inside the corridor -> blocked.
    const float pass_x   = ROBOT_FRONT_FROM_AXLE + s_av_obs_dist_mm;
    const float ray_lat  = (s_av_scan_ray == 0U) ? OBS_LATERAL_MM : (OBS_LATERAL_MM + ROBOT_WIDTH_MM * 0.5f);
    const float scan_hdg = -side * atan2f(ray_lat, pass_x) * DEG_PER_RAD;
    const float scan_clear_mm = sqrtf(ray_lat * ray_lat + pass_x * pass_x) - ROBOT_FRONT_FROM_AXLE +
                                ((s_av_scan_ray == 0U) ? 100.0f : 60.0f);

    switch (s_av_phase) {
        case AV_PIVOT_OUT:
            if (av_pivot_to(scan_hdg, start_us)) {
                av_set_phase(AV_SCAN, now_ms);
                output_open_loop(0.0f, 0.0f, start_us);
            }
            return;

        case AV_SCAN: {
            // Stand still and look along the out-leg with the ToF. The rule guarantees at
            // least one side is clear; if this one is blocked, try the other side once.
            output_open_loop(0.0f, 0.0f, start_us);
            const bool tof_usable = g_cfg.tof_enabled && tof_is_fresh(now_ms);
            bool decided = !tof_usable;               // no ToF -> keep preferred side
            bool blocked = false;
            if (tof_usable) {
                if (tof_sample_since(s_av_phase_ms + 25U)) {
                    blocked = tof_path_blocked(static_cast<uint16_t>(scan_clear_mm));
                    decided = true;
                } else if ((now_ms - s_av_phase_ms) >= OBS_SCAN_WAIT_MS) {
                    decided = true;                   // no fresh sample in time -> assume clear
                }
            }
            if (!decided) {
                return;
            }
            if (!blocked && s_av_scan_ray == 0U && tof_usable) {
                s_av_scan_ray = 1U;                       // centre clear -> check outer edge
                av_set_phase(AV_PIVOT_OUT, now_ms);
            } else if (!blocked) {
                av_set_phase(AV_TURN_OUT, now_ms);
            } else if (s_av_sides_tried < 2U) {
                s_av_side        = static_cast<int8_t>(-s_av_side);
                s_tel.avoid_side = s_av_side;
                s_av_sides_tried = 2U;
                s_av_scan_ray    = 0U;
                av_set_phase(AV_PIVOT_OUT, now_ms);
            } else {
                brake_and_record(STATE_OBSTACLE_STOP, now_ms, start_us);   // both sides blocked
            }
            return;
        }

        case AV_TURN_OUT:
            if (av_pivot_to(out_hdg, start_us)) {
                av_set_phase(AV_OUT_LEG, now_ms);
                av_drive_hold(out_hdg, start_us);
            }
            return;

        case AV_OUT_LEG:
            if (seg >= out_len) {
                av_set_phase(AV_PIVOT_PAR, now_ms);
            } else {
                av_drive_hold(out_hdg, start_us);
            }
            return;

        case AV_PIVOT_PAR:
            if (av_pivot_to(0.0f, start_us)) {
                av_set_phase(AV_PASS, now_ms);
                av_drive_hold(0.0f, start_us);
            }
            return;

        case AV_PASS:
            if (seg >= pass_len) {
                av_set_phase(AV_PIVOT_IN, now_ms);
            } else {
                av_drive_hold(0.0f, start_us);
            }
            return;

        case AV_PIVOT_IN:
            if (av_pivot_to(in_hdg, start_us)) {
                av_set_phase(AV_IN_LEG, now_ms);
                av_drive_hold(in_hdg, start_us);
            }
            return;

        case AV_IN_LEG:
            if (sen.active_count >= 1U) {
                av_set_phase(AV_ALIGN_ADV, now_ms);
                av_drive_hold(in_hdg, start_us);
            } else if (seg >= out_len + 100.0f) {
                // Missed the line: turn toward the track direction and search
                enter_search(s_av_side, av_search_lost_since(), now_ms);
                output_open_loop(0.0f, 0.0f, start_us);
            } else {
                av_drive_hold(in_hdg, start_us);
            }
            return;

        case AV_ALIGN_ADV:
            // First eye touched the line with the axle still S*sin(45) away from it.
            // Advancing S along the heading puts the axle on the line; then pivot.
            if (seg >= SENSOR_FROM_AXLE_MM) {
                av_set_phase(AV_ALIGN_PIVOT, now_ms);
                output_open_loop(0.0f, 0.0f, start_us);
            } else {
                av_drive_hold(in_hdg, start_us);
            }
            return;

        case AV_ALIGN_PIVOT:
        default: {
            const bool near_track = fabsf(av_yaw()) <= 20.0f;
            const bool line_ok    = sen.s[1] || sen.s[2] || sen.s[3];
            if (near_track && line_ok) {
                s_last_error = 0.0f;
                enter_follow(now_ms);
                output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us);
                return;
            }
            if (av_pivot_to(0.0f, start_us)) {
                // Heading restored but centre eyes do not see the line -> search toward track
                enter_search(s_av_side, av_search_lost_since(), now_ms);
                output_open_loop(0.0f, 0.0f, start_us);
            }
            return;
        }
    }
}

}  // namespace

void controller_init() {
    s_tel = ControllerTelemetry{};
    s_tel.state                = STATE_IDLE;
    s_tel.tof_mm               = 0xFFFFU;
    s_tel.last_junction_action = '-';
    s_state_enter_ms       = millis();
    s_lost_start_ms        = s_state_enter_ms;
    s_last_error           = 0.0f;
    s_integral             = 0.0f;
    s_invert_confirm_cnt   = 0U;
    s_invert_start_dist_mm = 0.0f;
    s_invert_start_ms      = 0U;
    s_run_start_dist_mm    = 0.0f;
    s_gap_start_dist_mm    = 0.0f;
    s_cross_start_dist_mm  = 0.0f;
    s_finish_entry_dist_mm = 0.0f;
    s_finish_is_border     = false;
    s_s3_stable_ms         = 0U;
    s_s3_finish_mode       = false;
    s_route_idx            = 0U;
    s_av_phase             = AV_PIVOT_OUT;
    s_corner_hint_dir      = 0;
    s_corner_hint_dist_mm  = 0.0f;
    s_corner_hint_ms       = 0U;
    s_center_clear_active  = false;
    s_center_clear_dist_mm = 0.0f;
    s_peek_active          = false;
    s_peek_start_dist_mm   = 0.0f;
    s_start_exit_phase     = 0U;
    s_start_border_dist_mm = 0.0f;
    s_start_border_ms      = 0U;
    s_capture_brake_cycles = 0U;
    s_first_follow_cycle   = true;
    reset_derivative_window(0.0f);
    motor_coast();
    motor_set_stby(false);
}

void controller_start(bool enable_motors) {
    const uint32_t now_ms  = millis();
    const float avg_dist   = encoder_get_distance_avg_mm();
    s_tel.color_inverted   = false;
    s_tel.position_error   = 0.0f;
    s_tel.p_term           = 0.0f;
    s_tel.i_term           = 0.0f;
    s_tel.d_term           = 0.0f;
    s_tel.pid_out          = 0.0f;
    s_tel.pwm_left         = 0.0f;
    s_tel.pwm_right        = 0.0f;
    s_tel.distance_mm      = avg_dist;
    s_tel.junction_count       = 0U;
    s_tel.last_junction_action = '-';
    s_tel.avoid_phase          = AV_PIVOT_OUT;
    s_tel.avoid_side           = 0;
    s_tel.corner_hint_dir      = 0;
    s_last_error           = 0.0f;
    s_integral             = 0.0f;
    s_invert_confirm_cnt   = 0U;
    s_invert_start_dist_mm = avg_dist;
    s_invert_start_ms      = now_ms;
    s_run_start_dist_mm    = avg_dist;
    s_gap_start_dist_mm    = avg_dist;
    s_cross_start_dist_mm  = avg_dist;
    s_finish_entry_dist_mm = avg_dist;
    s_finish_is_border     = false;
    s_s3_stable_ms         = 0U;
    s_s3_finish_mode       = false;
    s_route_idx            = 0U;
    s_av_phase             = AV_PIVOT_OUT;
    s_corner_hint_dir      = 0;
    s_corner_hint_dist_mm  = avg_dist;
    s_corner_hint_ms       = now_ms;
    s_center_clear_active  = false;
    s_center_clear_dist_mm = avg_dist;
    s_peek_active          = false;
    s_peek_start_dist_mm   = avg_dist;
    s_start_exit_phase     = 1U;
    s_start_border_dist_mm = avg_dist;
    s_start_border_ms      = now_ms;
    s_capture_brake_cycles = 0U;
    s_first_follow_cycle   = true;
    reset_derivative_window(0.0f);
    s_state_enter_ms       = now_ms;
    s_lost_start_ms        = now_ms;
    s_tel.state            = STATE_FOLLOW;
    s_tel.state_elapsed_ms = 0U;
    s_tel.finish_armed     = finish_armed(avg_dist);
    motor_coast();
    motor_set_stby(enable_motors);
}

void controller_stop() {
    motor_brake();
    motor_set_stby(false);
    s_tel.state            = STATE_IDLE;
    s_state_enter_ms       = millis();
    s_tel.state_elapsed_ms = 0U;
    s_tel.position_error   = 0.0f;
    s_tel.p_term           = 0.0f;
    s_tel.i_term           = 0.0f;
    s_tel.d_term           = 0.0f;
    s_tel.pwm_left         = 0.0f;
    s_tel.pwm_right        = 0.0f;
    s_tel.pid_out          = 0.0f;
}

void controller_update(uint32_t dt_ms, uint32_t now_ms) {
    const uint32_t start_us = micros();

    LineSensorData sen = line_sensor_read(s_tel.color_inverted);
    if (g_cfg.ignore_s5 && sen.s[4]) {
        sen.s[4]       = false;
        sen.norm_bits &= static_cast<uint8_t>(~0x10U);
        if (sen.active_count > 0U) {
            --sen.active_count;
        }
    }
    const TofData& tof = tof_get_data();
    const float avg_dist = encoder_get_distance_avg_mm();
    const bool  has_enc  = encoder_has_activity();

    s_tel.sensor           = sen;
    s_tel.tof_mm           = tof.distance_mm;
    s_tel.distance_mm      = avg_dist;
    s_tel.state_elapsed_ms = now_ms - s_state_enter_ms;
    s_tel.finish_armed     = finish_armed(avg_dist);
    s_tel.corner_hint_dir  = s_corner_hint_dir;

    if (is_stopped_state(s_tel.state)) {
        if (s_tel.state == STATE_IDLE) {
            float err = 0.0f;
            if (sen.active_count > 0U) {
                float wsum = 0.0f;
                for (uint8_t i = 0U; i < 5U; ++i) {
                    if (sen.s[i]) {
                        wsum += LINE_WEIGHTS[i];
                    }
                }
                err = wsum / static_cast<float>(sen.active_count);
            }
            s_tel.position_error = err;
        }
        s_tel.pwm_left         = 0.0f;
        s_tel.pwm_right        = 0.0f;
        s_tel.reaction_time_us = micros() - start_us;
        return;
    }

    // 0. 2-Phase Start-box exit (for hollow white Start box with black border):
    //    Phase 1: If launched on white (00000), drive dead-straight until touching the bottom border.
    //             If launched already centered on a narrow line (1..2 eyes, S3 active), exit immediately.
    //    Phase 2: Once the horizontal border is touched, keep driving DEAD STRAIGHT for
    //             START_BORDER_CROSS_MM (55 mm) so PID NEVER turns sideways along the Start border!
    if (s_start_exit_phase == 1U) {
        if (sen.active_count == 0U) {
            const bool within_box = has_enc
                                        ? ((avg_dist - s_run_start_dist_mm) < START_BOX_EXIT_MAX_MM)
                                        : ((now_ms - s_state_enter_ms) < 2500U);
            if (within_box) {
                set_state(STATE_FOLLOW, now_ms);
                output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us, 0.0f);
                return;
            }
            s_start_exit_phase = 0U;
        } else if ((avg_dist - s_run_start_dist_mm) < 15.0f &&
                   sen.s[2] && sen.active_count <= 2U) {
            // Started directly on the main line outside the box -> follow immediately
            s_start_exit_phase = 0U;
        } else {
            // Touched the Start box bottom border -> enter Phase 2 dead-straight crossing
            s_start_exit_phase     = 2U;
            s_start_border_dist_mm = avg_dist;
            s_start_border_ms      = now_ms;
            set_state(STATE_FOLLOW, now_ms);
            output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us, 0.0f);
            return;
        }
    }
    if (s_start_exit_phase == 2U) {
        const bool crossed = has_enc
                                 ? ((avg_dist - s_start_border_dist_mm) >= START_BORDER_CROSS_MM)
                                 : ((now_ms - s_start_border_ms) >= 300U);
        if (!crossed) {
            set_state(STATE_FOLLOW, now_ms);
            output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us, 0.0f);
            return;
        }
        s_start_exit_phase   = 0U;
        s_first_follow_cycle = true;
    }

    // 0b. Spin-capture brake: brief 30 ms Short-Brake when reacquiring line from SEARCH
    //     so rotational inertia doesn't carry the 130 mm sensor bar right past the 18 mm line.
    if (s_capture_brake_cycles > 0U) {
        --s_capture_brake_cycles;
        motor_brake();
        finish_output(start_us);
        s_tel.pwm_left  = 0.0f;
        s_tel.pwm_right = 0.0f;
        return;
    }

    // 1. Highest priority: physical bumper collision (SLP) ALWAYS immediate Short-Brake
    if (!g_cfg.ignore_obs_sensors && sen.slp_triggered) {
        brake_and_record(STATE_OBSTACLE_STOP, now_ms, start_us);
        return;
    }

    // Continue active obstacle bypass manoeuvre if already avoiding
    if (s_tel.state == STATE_OBSTACLE_AVOID) {
        run_obstacle_avoid(sen, now_ms, has_enc, start_us);
        return;
    }

    // Obstacle trigger from VL53L1X (TOF400C) or BFD-1000 NEAR sensor
    const bool tof_hit = (!g_cfg.ignore_obs_sensors) && tof_obstacle_detected(g_cfg.obs_trigger_mm);
    if ((!g_cfg.ignore_obs_sensors && sen.near_triggered) || tof_hit) {
        if (!g_cfg.obs_avoid_enabled) {
            brake_and_record(STATE_OBSTACLE_STOP, now_ms, start_us);
            return;
        }
        start_obstacle_avoid(tof, tof_hit, now_ms);
        run_obstacle_avoid(sen, now_ms, has_enc, start_us);
        return;
    }

    // 2. Junction turn in progress (route plan 'L' / 'R')
    if (s_tel.state == STATE_JUNCTION_TURN) {
        if (run_junction_turn(sen, now_ms, avg_dist, has_enc, start_us)) {
            return;
        }
        // switched to FOLLOW -> run normal tracking below in the same cycle
    }

    // 3. Active Finish Box Approach: drive straight until the robot is centred in the box
    if (s_tel.state == STATE_FINISH_APPROACH) {
        if (s_s3_finish_mode) {
            // v5 (No-border Finish): after running stably straight on S3 (>=200ms) & armed (>=5600mm),
            // S3 & S4 lost into the white Finish box -> advance straight FINISH_CENTER_ADV_MM (220mm)
            // by encoder so the 205mm robot parks dead-center (+48mm rear / +47mm front) in the 300mm box!
            // If ANY sensor sees the black line again within < 150 mm (still on track/curve), ABORT immediately!
            const uint32_t el      = now_ms - s_state_enter_ms;
            const float    adv_mm  = avg_dist - s_finish_entry_dist_mm;
            const bool     reached = has_enc ? ((adv_mm >= FINISH_CENTER_ADV_MM) || (el >= 3500U))
                                             : (el >= 1800U);
            const bool     rehit   = (sen.active_count > 0U) &&
                                     (has_enc ? (adv_mm < 150.0f) : (el < 1000U));
            if (rehit) {
                // Still on track (e.g. thin line slipped between S3/S4) -> abort Finish & resume FOLLOW!
                s_s3_finish_mode = false;
                enter_follow(now_ms);
            } else if (reached) {
                s_s3_finish_mode = false;
                brake_and_record(STATE_STOP_FINISH, now_ms, start_us);
                return;
            } else {
                output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us, 0.0f);
                return;
            }
        }

        const float box_dist_mm = avg_dist - s_finish_entry_dist_mm;

        if (s_finish_is_border) {
            // Abort bordered finish approach if a normal track reappears:
            //   - Any narrow 1..3-eye line immediately after entry bar (< 45 mm) -> crossroad noise
            //   - Centered 1..2-eye line (S3 active) before 120 mm -> crossroad followed by 50-70 mm gap
            const bool abort_enc = has_enc &&
                                   (((sen.active_count >= 1U && sen.active_count <= 3U) && box_dist_mm < 45.0f) ||
                                    (sen.s[2] && sen.active_count <= 2U && box_dist_mm < 120.0f));
            const bool abort_noenc = (!has_enc) &&
                                     (sen.active_count >= 1U && sen.active_count <= 3U) &&
                                     ((now_ms - s_state_enter_ms) < 80U);
            if (abort_enc || abort_noenc) {
                s_finish_is_border = false;
                enter_follow(now_ms);
                // Fall through to normal line tracking below
            } else {
                // Geometric proof of closed 300x300 mm hollow Finish box vs open 600 mm T-bar:
                // - Hitting far border (>=3 eyes) between 160..330 mm => 100% closed Finish box -> STOP_FIN!
                // - Passing > 330 mm of white with NO far border => open dead-end T-bar -> abort & U-turn SEARCH!
                const bool far_border_hit = (sen.active_count >= 3U) &&
                                            (has_enc ? (box_dist_mm >= DEFAULT_FINISH_FAR_MIN_MM)
                                                     : ((now_ms - s_state_enter_ms) >= 200U));
                if (far_border_hit) {
                    brake_and_record(STATE_STOP_FINISH, now_ms, start_us);
                    return;
                }
                const bool open_tbar = has_enc
                                           ? (box_dist_mm >= DEFAULT_FINISH_FAR_MAX_MM)
                                           : ((now_ms - s_state_enter_ms) >= 1800U);
                if (open_tbar) {
                    s_finish_is_border = false;
                    enter_search(-1, now_ms, now_ms);
                    const float p = g_cfg.pivot_pwm;
                    output_open_loop(-0.60f * p, p, start_us, -2.5f);
                    return;
                }
                const float v = 0.75f * g_cfg.base_pwm;
                output_open_loop(v, v, start_us);
                return;
            }
        } else {
            const bool dist_reached = has_enc ? (box_dist_mm >= g_cfg.finish_enter_mm)
                                              : ((now_ms - s_state_enter_ms) >= g_cfg.finish_fallback_ms);
            if (dist_reached) {
                brake_and_record(STATE_STOP_FINISH, now_ms, start_us);
                return;
            }
            const float v = 0.75f * g_cfg.base_pwm;
            output_open_loop(v, v, start_us);
            return;
        }
    }

    // 4. Color inversion zone detection (350-500 mm white line on black floor, straight or arc)
    //    Requires active_count >= 3 (rejects 60-80 deg acute corners like 10100/10010),
    //    plus >= 4 consecutive cycles AND >= 35 mm encoder distance (rejects 18 mm intersections).
    //    While ALREADY inverted, seeing s == 11111 means all-white floor (black_s == 00000):
    //    never treat that as a solid black finish box - exit inverted mode after >= 35 mm instead.
    const bool inv_all_white_exit = s_tel.color_inverted && (sen.active_count >= (g_cfg.ignore_s5 ? 4U : 5U));
    const bool finish_4eye_entry  = (sen.active_count >= (g_cfg.ignore_s5 ? 4U : 4U)) && border_finish_allowed(avg_dist);
    if ((!finish_4eye_entry && is_inverted_pattern(sen.s, sen.active_count)) || inv_all_white_exit) {
        if (s_invert_confirm_cnt == 0U) {
            s_invert_start_dist_mm = avg_dist;
            s_invert_start_ms      = now_ms;
        }
        ++s_invert_confirm_cnt;

        const float inv_dist_mm = avg_dist - s_invert_start_dist_mm;
        const bool  dist_ok     = has_enc ? (inv_dist_mm >= g_cfg.invert_confirm_mm)
                                          : ((now_ms - s_invert_start_ms) >= DEFAULT_INVERT_FALLBACK_MS);

        if (s_invert_confirm_cnt >= g_cfg.invert_confirm_cycles && dist_ok) {
            s_tel.color_inverted = !s_tel.color_inverted;
            s_invert_confirm_cnt = 0U;
            s_last_error         = 0.0f;
            s_integral           = 0.0f;
            s_first_follow_cycle = true;
            reset_derivative_window(0.0f);

            sen          = line_sensor_read(s_tel.color_inverted);
            s_tel.sensor = sen;
            set_state(s_tel.color_inverted ? STATE_INVERTED_FOLLOW : STATE_FOLLOW, now_ms);
        } else {
            // Preserve directional memory on 01111/11110 so 90 deg L-corners (< 35 mm -> 00000)
            // immediately search in the correct direction instead of running straight into GAP_HOLD.
            if (!inv_all_white_exit) {
                const bool edge_right_turn = !sen.s[0] && sen.s[1] && sen.s[2] && sen.s[3] && sen.s[4];
                const bool edge_left_turn  = sen.s[0] && sen.s[1] && sen.s[2] && sen.s[3] && !sen.s[4];
                if (edge_right_turn) {
                    s_last_error = 1.8f;
                    latch_corner_hint(1, avg_dist, now_ms);
                    s_tel.corner_hint_dir = s_corner_hint_dir;
                } else if (edge_left_turn) {
                    s_last_error = -1.8f;
                    latch_corner_hint(-1, avg_dist, now_ms);
                    s_tel.corner_hint_dir = s_corner_hint_dir;
                }
            }
            // Hold straight briefly during distance confirmation to avoid D-kick or intersection swerve
            output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us);
            return;
        }
    } else {
        s_invert_confirm_cnt = 0U;
    }

    // 5. Full-width bar: 4 eyes S1..S4 (ignore_s5) or 5 eyes (normal)
    const bool finish_bar_entry = (sen.active_count >= (g_cfg.ignore_s5 ? 4U : 5U)) || finish_4eye_entry;
    if (finish_bar_entry) {
        if (s_tel.state != STATE_CROSS_OR_FINISH) {
            s_cross_start_dist_mm  = avg_dist;
            s_finish_entry_dist_mm = avg_dist;
            set_state(STATE_CROSS_OR_FINISH, now_ms);
        } else {
            s_tel.state_elapsed_ms = now_ms - s_state_enter_ms;
        }

        const float cross_dist_mm = avg_dist - s_cross_start_dist_mm;
        const bool  solid_hit     = solid_finish_allowed(avg_dist) &&
                                    (has_enc ? (cross_dist_mm >= g_cfg.finish_solid_mm)
                                             : ((now_ms - s_state_enter_ms) >= g_cfg.finish_fallback_ms));

        if (solid_hit) {
            if (has_enc && (cross_dist_mm < g_cfg.finish_enter_mm)) {
                // Confirmed solid finish box -> continue advancing to finish_enter_mm
                s_finish_is_border = false;
                set_state(STATE_FINISH_APPROACH, now_ms);
                const float v = 0.75f * g_cfg.base_pwm;
                output_open_loop(v, v, start_us);
                return;
            }
            brake_and_record(STATE_STOP_FINISH, now_ms, start_us);
            return;
        }

        output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us);
        return;
    }

    // 6. First cycle after a full-width bar: junction (route plan) or hollow finish box
    if (s_tel.state == STATE_CROSS_OR_FINISH) {
        if (handle_junction_exit(sen, now_ms, avg_dist, has_enc, start_us)) {
            return;
        }
    }

    // 7. All sensors off line (00000): broken-line gap vs corner / dead-end search
    if (sen.active_count == 0U) {
        s_peek_active = false;
        const bool has_hint = corner_hint_active(avg_dist, now_ms, has_enc);
        s_tel.corner_hint_dir = s_corner_hint_dir;

        // v4: if armed (>=4500mm), running stably centered on S3 (00100, |last_error| < 0.25, >=200ms),
        // no corner hint, and BOTH S3 & S4 lost line (00000 in white Finish box) -> advance 220mm & brake!
        // Requiring |last_error| < 0.25 blocks 90-deg corner #2 even if S5 is blinded (00110 -> err=+0.5)!
        if (!has_hint && border_finish_allowed(avg_dist) &&
            (s_s3_stable_ms >= 200U) && (fabsf(s_last_error) < 0.25f) &&
            !sen.s[2] && !sen.s[3]) {
            s_s3_stable_ms         = 0U;
            s_s3_finish_mode       = true;
            s_finish_is_border     = false;
            s_finish_entry_dist_mm = avg_dist;
            set_state(STATE_FINISH_APPROACH, now_ms);
            output_open_loop(g_cfg.base_pwm, g_cfg.base_pwm, start_us, 0.0f);
            return;
        }
        s_s3_stable_ms = 0U;

        if (s_tel.state == STATE_FOLLOW ||
            s_tel.state == STATE_INVERTED_FOLLOW ||
            s_tel.state == STATE_CROSS_OR_FINISH) {
            s_lost_start_ms     = now_ms;
            s_gap_start_dist_mm = avg_dist;
            if (has_hint) {
                // Corner hint active (90 deg L or 60-80 deg acute) -> bypass GAP_HOLD and pivot immediately
                s_last_error = (s_corner_hint_dir < 0) ? -2.0f : 2.0f;
                set_state((s_corner_hint_dir < 0) ? STATE_SEARCH_LEFT : STATE_SEARCH_RIGHT, now_ms);
            } else if (fabsf(s_last_error) < 1.0f) {
                set_state(STATE_GAP_HOLD, now_ms);
            } else {
                set_state((s_last_error < 0.0f) ? STATE_SEARCH_LEFT : STATE_SEARCH_RIGHT, now_ms);
            }
        }

        // Fail-safe stop at search_timeout_ms (0 = disabled for continuous bench/track tuning)
        if (g_cfg.search_timeout_ms > 0U && (now_ms - s_lost_start_ms) >= g_cfg.search_timeout_ms) {
            brake_and_record(STATE_STOP_LOST, now_ms, start_us);
            return;
        }

        if (s_tel.state == STATE_GAP_HOLD) {
            const float gap_dist_mm = avg_dist - s_gap_start_dist_mm;
            const bool  gap_done    = has_enc
                                          ? ((gap_dist_mm >= g_cfg.gap_hold_dist_mm) ||
                                             ((now_ms - s_state_enter_ms) >= DEFAULT_GAP_STALL_MS))
                                          : ((now_ms - s_state_enter_ms) >= g_cfg.gap_timeout_ms);
            if (gap_done) {
                set_state((s_last_error <= 0.0f) ? STATE_SEARCH_LEFT : STATE_SEARCH_RIGHT, now_ms);
            } else {
                const float bias = s_last_error * 2.0f;
                motor_set_pwm(g_cfg.base_pwm + bias, g_cfg.base_pwm - bias);
                s_tel.position_error = s_last_error;
                s_tel.p_term         = 0.0f;
                s_tel.i_term         = 0.0f;
                s_tel.d_term         = 0.0f;
                s_tel.pid_out        = bias;
                finish_output(start_us);
                return;
            }
        }

        // STATE_SEARCH_LEFT or STATE_SEARCH_RIGHT: controlled counter-rotation
        // (+10% / -6% -> ~23.1% / -19.8% real PWM) - reliable without stalling, slow enough to catch 18mm line.
        const float search_fwd = g_cfg.pivot_pwm;
        const float search_rev = -0.60f * search_fwd;
        if (s_tel.state == STATE_SEARCH_LEFT) {
            output_open_loop(search_rev, search_fwd, start_us, -2.5f);
            s_tel.pid_out = search_rev - search_fwd;
        } else {
            output_open_loop(search_fwd, search_rev, start_us, 2.5f);
            s_tel.pid_out = search_fwd - search_rev;
        }
        return;
    }

    // 8. Normal / Inverted line tracking (1 <= active_count <= 4)
    const RobotState target_follow = s_tel.color_inverted ? STATE_INVERTED_FOLLOW : STATE_FOLLOW;
    const bool from_search = (s_tel.state == STATE_SEARCH_LEFT) || (s_tel.state == STATE_SEARCH_RIGHT);
    const bool reacquired  = (s_tel.state != target_follow);
    set_state(target_follow, now_ms);

    // Kill spin inertia for 30 ms (6 cycles) on the first hit after SEARCH so we lock onto the line
    if (from_search) {
        s_capture_brake_cycles = 5U;  // this cycle + next 5 cycles = 30 ms
        s_corner_hint_dir      = 0;
        s_first_follow_cycle   = true;
        motor_brake();
        finish_output(start_us);
        s_tel.pwm_left  = 0.0f;
        s_tel.pwm_right = 0.0f;
        return;
    }

    // Suppress corner-hint latching during the first 200 mm (crossing Start box border at an angle)
    const bool past_start_zone = (!has_enc) || ((avg_dist - s_run_start_dist_mm) >= 200.0f);
    const int8_t cp = past_start_zone ? detect_corner_pattern(sen.s, sen.active_count) : 0;
    if (cp != 0) {
        latch_corner_hint(cp, avg_dist, now_ms);
        s_s3_stable_ms = 0U;
    } else if (sen.s[2] && !sen.s[0] && !sen.s[4]) {
        // Centered on straight line: accumulate S3 stability timer & clear stale corner hint
        if (s_corner_hint_dir == 0 && s_s3_stable_ms < 2000U) {
            s_s3_stable_ms += (dt_ms > 0U) ? dt_ms : CONTROL_PERIOD_MS;
        }
        if (!s_center_clear_active) {
            s_center_clear_active  = true;
            s_center_clear_dist_mm = avg_dist;
        } else if (has_enc && ((avg_dist - s_center_clear_dist_mm) >= CORNER_CLEAR_DIST_MM)) {
            s_corner_hint_dir = 0;
        }
    } else {
        s_center_clear_active = false;
        if (sen.s[0] || sen.s[4]) {
            s_s3_stable_ms = 0U;
        }
    }
    s_tel.corner_hint_dir = s_corner_hint_dir;

    float weighted_sum = 0.0f;
    for (uint8_t i = 0U; i < 5U; ++i) {
        if (sen.s[i]) {
            weighted_sum += LINE_WEIGHTS[i];
        }
    }
    float error = weighted_sum / static_cast<float>(sen.active_count);
    // Corner / T-junction disambiguation:
    // - Acute 60-80 deg V-corner (10100/00101): immediate strong steering (+-2.0)
    // - Wide 3-4 eye branch (11100/00111): hold straight for PEEK_AHEAD_DIST_MM (25 mm) so
    //   a T-junction with straight continuation glides straight past the false branch, while
    //   a true 90 deg L-corner drops to 00000 and immediately pivots via Corner Hint Latch!
    if (cp == -2) {
        s_peek_active = false;
        error = -2.0f;
    } else if (cp == 2) {
        s_peek_active = false;
        error = 2.0f;
    } else if ((cp == -1 || cp == 1) && sen.active_count >= 3U) {
        if (!s_peek_active) {
            s_peek_active        = true;
            s_peek_start_dist_mm = avg_dist;
        }
        const bool peek_done = has_enc && ((avg_dist - s_peek_start_dist_mm) >= PEEK_AHEAD_DIST_MM);
        if (!peek_done) {
            error = 0.0f;  // Straight priority across T-branch; 90-deg corner triggers pivot on 00000
        } else {
            error = (cp < 0) ? -1.8f : 1.8f;
        }
    } else if (g_cfg.ignore_s5 && sen.active_count == 1U && sen.s[3]) {
        // S4 alone boost only when S5 is disabled
        s_peek_active = false;
        error = 1.8f;
    } else {
        s_peek_active = false;
    }

    if (s_first_follow_cycle || reacquired) {
        reset_derivative_window(error);
        s_first_follow_cycle = false;
    }

    const uint32_t eff_dt_ms = (dt_ms > 0U) ? dt_ms : CONTROL_PERIOD_MS;
    const float    dt_norm   = static_cast<float>(eff_dt_ms) / static_cast<float>(CONTROL_PERIOD_MS);

    s_integral += error * dt_norm;
    if (s_integral > 50.0f) {
        s_integral = 50.0f;
    } else if (s_integral < -50.0f) {
        s_integral = -50.0f;
    }

    // 4-sample (20 ms) sliding-window derivative suppresses step spikes on binary BFD-1000 sensors
    const float oldest_err     = s_err_hist[s_err_hist_idx];
    s_err_hist[s_err_hist_idx] = error;
    s_dt_hist[s_err_hist_idx]  = eff_dt_ms;
    s_err_hist_idx = static_cast<uint8_t>((s_err_hist_idx + 1U) % DERIV_WINDOW_SAMPLES);

    uint32_t win_dt_ms = 0U;
    for (uint8_t i = 0U; i < DERIV_WINDOW_SAMPLES; ++i) {
        win_dt_ms += s_dt_hist[i];
    }
    const float win_norm   = (win_dt_ms > 0U)
                                 ? (static_cast<float>(win_dt_ms) / static_cast<float>(CONTROL_PERIOD_MS))
                                 : static_cast<float>(DERIV_WINDOW_SAMPLES);
    const float derivative = (error - oldest_err) / win_norm;
    s_last_error           = error;

    const float p_term  = g_cfg.kp * error;
    const float i_term  = g_cfg.ki * s_integral;
    const float d_term  = g_cfg.kd * derivative;
    const float pid_out = p_term + i_term + d_term;

    // Differential mixing with tight-curve slowdown (R80 S-curves / 45-deg bends):
    // Clamp inner wheel reverse to -5% during normal FOLLOW so the 130 mm arm never snaps off line.
    const float eff_base = (fabsf(error) >= 1.5f) ? (0.75f * g_cfg.base_pwm) : g_cfg.base_pwm;
    const float cmd_l    = clampf(eff_base + pid_out, -5.0f, 35.0f);
    const float cmd_r    = clampf(eff_base - pid_out, -5.0f, 35.0f);
    motor_set_pwm(cmd_l, cmd_r);

    s_tel.position_error   = error;
    s_tel.p_term           = p_term;
    s_tel.i_term           = i_term;
    s_tel.d_term           = d_term;
    s_tel.pid_out          = pid_out;
    finish_output(start_us);
}

const ControllerTelemetry& controller_get_telemetry() {
    return s_tel;
}

uint8_t controller_route_index() {
    return s_route_idx;
}

const char* controller_state_name(RobotState state) {
    switch (state) {
        case STATE_IDLE:            return "IDLE";
        case STATE_FOLLOW:          return "FOLLOW";
        case STATE_GAP_HOLD:        return "GAP_HOLD";
        case STATE_SEARCH_LEFT:     return "SEARCH_L";
        case STATE_SEARCH_RIGHT:    return "SEARCH_R";
        case STATE_INVERTED_FOLLOW: return "INV_FOLLOW";
        case STATE_CROSS_OR_FINISH: return "CROSS_CHK";
        case STATE_FINISH_APPROACH: return "FIN_ENTER";
        case STATE_JUNCTION_TURN:   return "JUNC_TURN";
        case STATE_OBSTACLE_AVOID:  return "OBS_AVOID";
        case STATE_OBSTACLE_STOP:   return "OBS_STOP";
        case STATE_STOP_LOST:       return "STOP_LOST";
        case STATE_STOP_FINISH:     return "STOP_FIN";
        default:                    return "UNKNOWN";
    }
}
