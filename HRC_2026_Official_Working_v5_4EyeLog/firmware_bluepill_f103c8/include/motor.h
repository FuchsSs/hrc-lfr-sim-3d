#pragma once

#include <stdbool.h>

/**
 * @brief Initialize TIM4 (20 kHz PWM on PB6/PB7) and TB6612FNG GPIO pins.
 *        Starts safely with STBY = LOW and both channels coasting at 0%.
 */
void motor_init();

/**
 * @brief Enable or disable TB6612FNG driver via STBY pin (PB0).
 */
void motor_set_stby(bool enabled);

/**
 * @brief Return current STBY pin state.
 */
bool motor_get_stby();

/**
 * @brief Command left and right motor speeds in percent [-100.0, +100.0].
 *        Clamped to +/- g_cfg.pwm_max_percent and polarity-adjusted.
 */
void motor_set_pwm(float left_percent, float right_percent);

/**
 * @brief Active short-brake on both motors (IN1=HIGH, IN2=HIGH, PWM=100%).
 */
void motor_brake();

/**
 * @brief Freewheel coast stop on both motors (IN1=LOW, IN2=LOW, PWM=0%).
 */
void motor_coast();

/**
 * @brief Return last logical PWM % commanded to left/right motors (before polarity invert).
 */
float motor_get_last_left();
float motor_get_last_right();

/** % actually written to TIM4 after deadzone compensation (0 when braking/coasting). */
float motor_get_applied_left();
float motor_get_applied_right();

/** Reset closed-loop wheel-speed PI integrators. */
void motor_wheel_pid_reset();
