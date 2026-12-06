#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Initialize TIM2 (PA0/PA1, 16-bit) and TIM3 (PA6/PA7, 16-bit)
 *        in Hardware Quadrature Encoder Mode 3 (4x edge counting).
 */
void encoder_init();

/**
 * @brief Update accumulated tick counts and 20 ms sliding-window RPM for both wheels.
 * @param dt_ms Elapsed time in milliseconds since previous update.
 */
void encoder_update(uint32_t dt_ms);

/**
 * @brief Zero both hardware counters, accumulated totals, and RPM sliding window.
 */
void encoder_reset();

int32_t encoder_get_count_left();
int32_t encoder_get_count_right();
float   encoder_get_rpm_left();
float   encoder_get_rpm_right();

/**
 * @brief Cumulative traveled distance in millimeters derived from encoder ticks,
 *        wheel_diameter_mm, and enc_cpr.
 */
float   encoder_get_distance_left_mm();
float   encoder_get_distance_right_mm();
float   encoder_get_distance_avg_mm();

/**
 * @brief True if either encoder has recorded >= 4 ticks since last encoder_reset().
 *        Allows controller to detect unconnected encoders during static bench tests.
 */
bool    encoder_has_activity();

/**
 * @brief Enable/disable synthetic encoder updates for deterministic HIL simulation.
 */
void    encoder_set_sim_mode(bool enable);

/**
 * @brief Advance synthetic wheel distances (in mm) during HIL simulation.
 */
void    encoder_sim_step_mm(float delta_l_mm, float delta_r_mm, uint32_t dt_ms);
