#pragma once

#include <stdint.h>

/**
 * @brief Run one of the 9 automated Hardware-in-the-Loop scenarios (1..9),
 *        or 0 to run all 9 scenarios sequentially with a PASS/FAIL summary.
 */
void sim_run_scenario(uint8_t scenario_id);

/**
 * @brief Inject a custom manual virtual sensor state and execute one
 *        controller step to inspect PID/State output.
 * @param pattern_5bit String of 5 '0'/'1' chars (S1..S5, left to right), e.g. "01000".
 * @param slp Virtual bumper switch (0 or 1).
 * @param near_obs Virtual front obstacle sensor (0 or 1).
 */
void sim_manual_inject(const char* pattern_5bit, bool slp, bool near_obs);

/**
 * @brief Disable virtual sensor simulation override and stop controller safely.
 */
void sim_disable();
