#pragma once

#include <stdbool.h>
#include <stdint.h>

struct TofData {
    bool     online;          // True when VL53L1X initialized and responding on I2C2
    bool     valid;           // True when latest distance reading passed range status check
    bool     is_simulated;    // True when HIL simulation override is active
    uint16_t distance_mm;     // Filtered distance in mm (0xFFFF if invalid/offline)
    uint16_t raw_mm;          // Unfiltered latest raw reading in mm
    uint8_t  range_status;    // Raw VL53L1X status (9 = valid in ST ULD register map)
    uint32_t last_update_ms;  // Timestamp of most recent valid measurement
    uint32_t last_poll_us;    // Execution time of most recent non-blocking I2C poll
};

/**
 * @brief Probe and initialize VL53L1X (TOF400C) on I2C2 (PB10/PB11) in Short Mode
 *        (15 ms timing budget / 20 ms inter-measurement period = 50 Hz) with ST ULD VHV init.
 *        Bounded boot timeout; returns false cleanly without blocking if sensor is absent.
 */
bool tof_init();

/**
 * @brief Perform ONE non-blocking poll step (check data-ready, read 16-bit mm if ready).
 *        Designed to run in < 0.7 ms every 20 ms outside the critical PID calculation.
 */
void tof_poll_step(uint32_t now_ms);

/**
 * @brief Return snapshot of latest VL53L1X measurement and health status.
 */
const TofData& tof_get_data();

/**
 * @brief Return true if VL53L1X is enabled, valid (or simulated), and distance <= threshold_mm.
 */
bool tof_obstacle_detected(uint16_t threshold_mm);

/** True when the latest ToF sample is newer than TOF_STALE_MS (always true in sim). */
bool tof_is_fresh(uint32_t now_ms);

/** True when a new ToF measurement was read after t_ms (used to scan a side). */
bool tof_sample_since(uint32_t t_ms);

/** True when the ToF currently sees something closer than clear_mm. */
bool tof_path_blocked(uint16_t clear_mm);

/** Re-program the ROI (4..16 SPADs) on a running sensor. */
bool tof_set_roi(uint8_t size);

/**
 * @brief Enable/disable HIL simulated distance injection for VL53L1X.
 */
void tof_set_sim(bool enable, uint16_t dist_mm);
