#pragma once

#include <stdint.h>

/**
 * @brief Phase 0.1: Print MCU clock, system info, I2C2 devices, and current runtime config.
 */
void test_print_info();

/**
 * @brief Phase 0.3: Electrical pin scan across all 22 configured pins (incl. PA4/PA5, PB10/PB11).
 *        Uses internal Pull-Up vs Pull-Down comparison on inputs to detect
 *        shorts to GND, shorts to 3V3, or floating lines, and verifies output drivers.
 */
void test_scan_pins();

/**
 * @brief Phase 0.2: Interactive monitor for user button (PA2) and SLP bumper (PA8).
 *        Runs until user sends any character over Serial.
 */
void test_monitor_button();

/**
 * @brief Phase 1: Live 10 Hz monitor for 9-pin line sensor module (S1..S5, SLP, NEAR).
 *        Runs until user sends any character over Serial.
 */
void test_monitor_line();

/**
 * @brief Phase 1.5: Live 10 Hz monitor for VL53L1X (TOF400C) on I2C2 (PB10/PB11).
 *        Runs until user sends any character over Serial.
 */
void test_monitor_tof();

/**
 * @brief Phase 2.3: Automated progressive motor sweep (Left fwd/rev, Right fwd/rev)
 *        with live encoder count & RPM feedback to verify deadzone and polarity.
 */
void test_motor_sweep();

/**
 * @brief Phase 3.1: Live 10 Hz encoder monitor for manual wheel rotation CPR & distance check.
 *        Runs until user sends any character over Serial.
 */
void test_monitor_encoder();

/**
 * @brief Phase 3.2: Run both motors at 30%, 50%, 75% PWM and report Left/Right RPM
 *        and wheel-to-wheel mismatch percentage.
 */
void test_rpm_balance();

/**
 * @brief Phase 3.3: Spin Left, Right, or Both wheels for exactly 1 revolution
 *        (g_cfg.enc_cpr ticks) at low PWM and active-brake to verify CPR & wiring.
 * @param which 'L' for Left, 'R' for Right, 'B' for Both sequentially.
 */
void test_one_rev(char which);

#ifdef SWD_PIN_TEST
extern volatile char g_swd_report[2048];
void test_run_swd_diag();
#endif
