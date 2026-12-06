#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "line_sensor.h"

enum RobotState {
    STATE_IDLE = 0,
    STATE_FOLLOW,
    STATE_GAP_HOLD,
    STATE_SEARCH_LEFT,
    STATE_SEARCH_RIGHT,
    STATE_INVERTED_FOLLOW,
    STATE_CROSS_OR_FINISH,
    STATE_FINISH_APPROACH,
    STATE_JUNCTION_TURN,
    STATE_OBSTACLE_AVOID,
    STATE_OBSTACLE_STOP,
    STATE_STOP_LOST,
    STATE_STOP_FINISH
};

struct ControllerTelemetry {
    RobotState     state;
    LineSensorData sensor;
    uint16_t       tof_mm;
    float          distance_mm;
    float          position_error;
    float          p_term;
    float          i_term;
    float          d_term;
    float          pid_out;
    float          pwm_left;
    float          pwm_right;
    bool           color_inverted;
    uint32_t       state_elapsed_ms;
    uint32_t       reaction_time_us;
    uint8_t        junction_count;        // full-width (11111) junctions passed this run
    char           last_junction_action;  // 'S', 'L', 'R' or '-' (none yet)
    bool           finish_armed;          // finish detection currently allowed
    uint8_t        avoid_phase;           // AvoidPhase while in STATE_OBSTACLE_AVOID
    int8_t         avoid_side;            // side being used for the bypass (-1 L, +1 R)
    int8_t         corner_hint_dir;       // active corner memory (-1 L, 0 none, +1 R)
};

// Phases of the obstacle bypass (STATE_OBSTACLE_AVOID)
enum AvoidPhase : uint8_t {
    AV_PIVOT_OUT = 0,   // pivot in place so the ToF looks at the corridor beside the obstacle
    AV_SCAN,            // stop, read ToF along that heading: blocked -> try the other side
    AV_TURN_OUT,        // pivot on to the out-leg heading (-side*45 deg)
    AV_OUT_LEG,         // straight until lateral offset = OBS_LATERAL_MM
    AV_PIVOT_PAR,       // pivot back parallel to the track
    AV_PASS,            // straight until the rear has passed the obstacle
    AV_PIVOT_IN,        // pivot toward the line (+side*45 deg)
    AV_IN_LEG,          // straight until any eye sees the line
    AV_ALIGN_ADV,       // advance SENSOR_FROM_AXLE_MM so the axle is on the line
    AV_ALIGN_PIVOT      // pivot back to the track heading, then FOLLOW
};

/**
 * @brief Reset controller state machine and PID internal memory to IDLE.
 */
void controller_init();

/**
 * @brief Start active control loop (transitions from IDLE/STOP to STATE_FOLLOW).
 * @param enable_motors When true, sets TB6612 STBY = HIGH. Keep false for dry-run simulation.
 */
void controller_start(bool enable_motors);

/**
 * @brief Immediately stop robot (sets IDLE, brakes and disables STBY).
 */
void controller_stop();

/**
 * @brief Run one control cycle (PID + state transitions + motor output).
 * @param dt_ms Time delta since last control update (nominally CONTROL_PERIOD_MS = 5 ms).
 * @param now_ms Current monotonic timestamp in milliseconds (allows deterministic sim timing).
 */
void controller_update(uint32_t dt_ms, uint32_t now_ms);

/**
 * @brief Return snapshot of latest controller state and telemetry.
 */
const ControllerTelemetry& controller_get_telemetry();

/**
 * @brief Index of the next route-plan character that will be used at a junction.
 */
uint8_t controller_route_index();

/**
 * @brief Return human-readable name string for a RobotState enum value.
 */
const char* controller_state_name(RobotState state);
