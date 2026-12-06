#pragma once

#include <stdint.h>
#include "controller.h"

struct FlightLogEntry {
    uint16_t t_10ms;      // time since controller_start in 10ms units (max 655.3s)
    int16_t  dist_mm;     // encoder avg distance in mm
    uint8_t  state;       // RobotState
    uint8_t  norm_bits;   // bits 0..4: S1..S5 logical; bit 5..6: hint (0=-,1=L,2=R); bit 7: finish_armed
    uint8_t  raw_bits;    // bits 0..4: S1..S5 raw physical pin levels
    int8_t   err_x10;     // position_error * 10
    int8_t   pwm_l;       // commanded left %
    int8_t   pwm_r;       // commanded right %
    uint16_t reserved;
};

constexpr uint16_t FLIGHT_LOG_CAP        = 500U;         // 500 * 12B = 6000B RAM (~70s @ 150ms + transitions)
constexpr uint32_t FLIGHT_LOG_FLASH_ADDR = 0x0800F000U;  // Last 4 KiB of 64 KiB Flash (pages 60..63)
constexpr uint32_t FLIGHT_LOG_MAGIC      = 0x48524334U;  // "HRC4"

struct FlightLogBuffer {
    uint32_t       magic;
    uint16_t       count;
    uint16_t       head;
    uint32_t       total_samples;
    FlightLogEntry entries[FLIGHT_LOG_CAP];
};

extern volatile FlightLogBuffer g_flight_log;

void flight_log_reset();
void flight_log_record(uint32_t elapsed_ms, const ControllerTelemetry& tel);
void flight_log_save_to_flash();
