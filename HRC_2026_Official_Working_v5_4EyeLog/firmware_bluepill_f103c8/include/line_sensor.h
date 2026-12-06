#pragma once

#include <stdbool.h>
#include <stdint.h>

struct LineSensorData {
    uint8_t raw_bits;       // Bit 0=S1 .. Bit 4=S5: raw physical GPIO pin levels
    uint8_t black_bits;     // Bit 0=S1 .. Bit 4=S5: 1=black surface detected
    uint8_t norm_bits;      // Bit 0=S1 .. Bit 4=S5: 1=track line (after color_inverted)
    bool    s[5];           // s[0]=S1 .. s[4]=S5: true=track line detected
    bool    raw_s[5];       // raw_s[0]=S1 .. raw_s[4]=S5: raw physical pin voltage
    bool    black_s[5];     // black_s[0]=S1 .. black_s[4]=S5: 1=black surface
    uint8_t active_count;   // Count of active track sensors (0..5)
    bool    slp_triggered;  // Front bumper / collision switch triggered
    bool    near_triggered; // Front obstacle IR sensor triggered
    bool    is_simulated;   // True when virtual sensor injection is active
};

/**
 * @brief Configure all 7 BFD-1000 input pins (S1..S5, SLP, NEAR) as INPUT_PULLUP.
 */
void line_sensor_init();

/**
 * @brief Read sensor array (either real GPIO or simulated injection).
 * @param color_inverted When true, treats white line on black background as active line.
 */
LineSensorData line_sensor_read(bool color_inverted);

/**
 * @brief Enable/disable virtual sensor override for Hardware-in-the-Loop simulation.
 * @param enable True to inject virtual data instead of reading GPIO pins.
 * @param s_mask_left_to_right 5-bit pattern where bit 4 = S1 (far left) .. bit 0 = S5 (far right).
 * @param slp Virtual bumper switch state.
 * @param near_obs Virtual front obstacle sensor state.
 */
void line_sensor_set_sim(bool enable, uint8_t s_mask_left_to_right, bool slp, bool near_obs);

bool line_sensor_is_sim();
