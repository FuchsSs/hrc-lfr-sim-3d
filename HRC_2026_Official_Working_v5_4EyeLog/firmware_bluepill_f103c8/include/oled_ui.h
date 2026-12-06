#pragma once

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Probe and initialize square I2C OLED (SSD1306/SH1106 128x64 @ 0x3C/0x3D) on I2C2.
 *        Returns false cleanly if no OLED is connected.
 */
bool oled_init();

/**
 * @brief Return true if OLED is online on I2C2.
 */
bool oled_is_online();

/**
 * @brief Non-blocking incremental OLED flush step.
 *        Renders telemetry into RAM buffer periodically and transmits only 16 bytes
 *        per call (< 0.45 ms @ 400 kHz I2C) so the 200 Hz (5 ms) PID loop is never delayed.
 */
void oled_service_step(uint32_t now_ms);

/**
 * @brief Force an immediate re-render and flush on the next service cycles
 *        (e.g. after toggling SSD1306/SH1106 column offset).
 */
void oled_force_refresh();

/**
 * @brief Draw a self-test banner on the OLED and flush synchronously (for CLI 'test oled' only).
 */
void oled_run_test_pattern();
