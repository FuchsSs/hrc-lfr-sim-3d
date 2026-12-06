#include "fw_bridge.h"

#include <Arduino.h>
#include <Wire.h>
#include <stdio.h>
#include <string.h>

#include "config.h"
#include "controller.h"
#include "encoder.h"
#include "i2c_bus.h"
#include "line_sensor.h"
#include "motor.h"
#include "pins.h"
#include "tof_sensor.h"

/* ------------------------------------------------------------------------- */
/* Mock STM32F103C8T6 peripherals & global firmware singletons               */
/* ------------------------------------------------------------------------- */
GPIO_TypeDef g_sim_gpioa{};
GPIO_TypeDef g_sim_gpiob{};
GPIO_TypeDef g_sim_gpioc{};

TIM_TypeDef g_sim_tim2{};
TIM_TypeDef g_sim_tim3{};
TIM_TypeDef g_sim_tim4{};

RCC_TypeDef g_sim_rcc{};

RuntimeConfig g_cfg{};
TwoWire       g_i2c2{};

namespace {

uint32_t s_sim_now_ms = 0U;
uint32_t s_sim_now_us = 0U;
uint8_t  s_pin_mode[SIM_NUM_PINS]{};
uint8_t  s_pin_val[SIM_NUM_PINS]{};

void reset_mock_hal() {
    memset(&g_sim_gpioa, 0, sizeof(g_sim_gpioa));
    memset(&g_sim_gpiob, 0, sizeof(g_sim_gpiob));
    memset(&g_sim_gpioc, 0, sizeof(g_sim_gpioc));
    memset(&g_sim_tim2, 0, sizeof(g_sim_tim2));
    memset(&g_sim_tim3, 0, sizeof(g_sim_tim3));
    memset(&g_sim_tim4, 0, sizeof(g_sim_tim4));
    memset(&g_sim_rcc, 0, sizeof(g_sim_rcc));

    /* PCLK1 = 36 MHz (APB1 prescaler /2 -> TIM4 clock = 72 MHz, matching Blue Pill). */
    g_sim_rcc.CFGR = RCC_CFGR_PPRE1_DIV2;

    s_sim_now_ms = 0U;
    s_sim_now_us = 0U;
    memset(s_pin_mode, 0, sizeof(s_pin_mode));
    memset(s_pin_val, 0, sizeof(s_pin_val));
}

uint8_t decode_tb6612_mode(uint32_t in1_pin, uint32_t in2_pin, bool invert) {
    if (in1_pin >= SIM_NUM_PINS || in2_pin >= SIM_NUM_PINS) {
        return FW_MOTOR_COAST;
    }
    const bool in1 = (s_pin_val[in1_pin] != LOW);
    const bool in2 = (s_pin_val[in2_pin] != LOW);

    if (!in1 && !in2) {
        return FW_MOTOR_COAST;
    }
    if (in1 && in2) {
        return FW_MOTOR_BRAKE;
    }
    const bool raw_fwd = in1 && !in2;
    const bool logical_fwd = invert ? !raw_fwd : raw_fwd;
    return logical_fwd ? FW_MOTOR_FWD : FW_MOTOR_REV;
}

void fill_telemetry(FwTelemetryC* out_tel) {
    if (out_tel == nullptr) {
        return;
    }
    const ControllerTelemetry& tel = controller_get_telemetry();
    memset(out_tel, 0, sizeof(*out_tel));

    out_tel->state             = static_cast<int32_t>(tel.state);
    out_tel->raw_bits          = tel.sensor.raw_bits;
    out_tel->black_bits        = tel.sensor.black_bits;
    out_tel->norm_bits         = tel.sensor.norm_bits;
    out_tel->left_mode         = decode_tb6612_mode(PIN_MOTOR_AIN1, PIN_MOTOR_AIN2, g_cfg.motor_l_invert);
    out_tel->right_mode        = decode_tb6612_mode(PIN_MOTOR_BIN1, PIN_MOTOR_BIN2, g_cfg.motor_r_invert);
    out_tel->stby              = motor_get_stby() ? 1U : 0U;
    out_tel->color_inverted    = tel.color_inverted ? 1U : 0U;
    out_tel->junction_count    = tel.junction_count;
    out_tel->finish_armed      = tel.finish_armed ? 1U : 0U;
    out_tel->avoid_phase       = tel.avoid_phase;
    out_tel->avoid_side        = tel.avoid_side;
    out_tel->corner_hint_dir   = tel.corner_hint_dir;
    out_tel->tof_mm            = tel.tof_mm;
    out_tel->distance_mm       = tel.distance_mm;
    out_tel->position_error    = tel.position_error;
    out_tel->p_term            = tel.p_term;
    out_tel->i_term            = tel.i_term;
    out_tel->d_term            = tel.d_term;
    out_tel->pid_out           = tel.pid_out;
    out_tel->pwm_left_cmd      = tel.pwm_left;
    out_tel->pwm_right_cmd     = tel.pwm_right;
    out_tel->pwm_left_applied  = motor_get_applied_left();
    out_tel->pwm_right_applied = motor_get_applied_right();
    out_tel->state_elapsed_ms  = tel.state_elapsed_ms;

    snprintf(out_tel->state_name, sizeof(out_tel->state_name), "%s",
             controller_state_name(tel.state));
}

}  // namespace

/* ------------------------------------------------------------------------- */
/* Arduino / STM32 HAL stubs                                                 */
/* ------------------------------------------------------------------------- */
extern "C" {

uint32_t HAL_RCC_GetPCLK1Freq(void) {
    return 36000000U;
}

uint32_t millis(void) {
    return s_sim_now_ms;
}

uint32_t micros(void) {
    return s_sim_now_us;
}

void delay(uint32_t ms) {
    s_sim_now_ms += ms;
    s_sim_now_us += ms * 1000U;
}

void delayMicroseconds(uint32_t us) {
    s_sim_now_us += us;
    s_sim_now_ms = s_sim_now_us / 1000U;
}

void pinMode(uint32_t pin, uint8_t mode) {
    if (pin >= SIM_NUM_PINS) {
        return;
    }
    s_pin_mode[pin] = mode;
    if (mode == INPUT_PULLUP) {
        s_pin_val[pin] = HIGH;
    }
}

void digitalWrite(uint32_t pin, uint8_t val) {
    if (pin >= SIM_NUM_PINS) {
        return;
    }
    s_pin_val[pin] = (val != LOW) ? HIGH : LOW;
}

int digitalRead(uint32_t pin) {
    if (pin >= SIM_NUM_PINS) {
        return LOW;
    }
    return static_cast<int>(s_pin_val[pin]);
}

}  // extern "C"

void i2c_bus_init() {}

bool i2c_bus_probe(uint8_t) {
    return false;
}

void i2c_bus_scan() {}

/* ------------------------------------------------------------------------- */
/* Public C ABI (fw_bridge.h)                                                */
/* ------------------------------------------------------------------------- */
extern "C" {

void fw_init(void) {
    reset_mock_hal();
    config_init_defaults();
    g_cfg.oled_enabled = false;
#ifdef RUN_ONLY_64K
    g_cfg.wheel_pid_enabled = true;
#endif

    motor_init();
    encoder_init();
    line_sensor_init();
    controller_init();

    encoder_set_sim_mode(true);
    line_sensor_set_sim(true, 0U, false, false);
    tof_set_sim(true, 0xFFFFU);
}

void fw_start(uint8_t enable_motors) {
    encoder_reset();
    controller_start(enable_motors != 0U);
}

void fw_stop(void) {
    controller_stop();
}

void fw_get_config(FwConfigPatchC* out_cfg) {
    if (out_cfg == nullptr) {
        return;
    }
    memset(out_cfg, 0, sizeof(*out_cfg));
    out_cfg->base_pwm            = g_cfg.base_pwm;
    out_cfg->kp                  = g_cfg.kp;
    out_cfg->ki                  = g_cfg.ki;
    out_cfg->kd                  = g_cfg.kd;
    out_cfg->pivot_pwm           = g_cfg.pivot_pwm;
    out_cfg->pwm_max_percent     = g_cfg.pwm_max_percent;
    out_cfg->pwm_deadzone        = g_cfg.pwm_deadzone;
    out_cfg->wheel_pid_enabled   = g_cfg.wheel_pid_enabled ? 1U : 0U;
    out_cfg->wheel_max_rpm       = g_cfg.wheel_max_rpm;
    out_cfg->wheel_kp            = g_cfg.wheel_kp;
    out_cfg->wheel_ki            = g_cfg.wheel_ki;
    out_cfg->gap_hold_dist_mm    = g_cfg.gap_hold_dist_mm;
    out_cfg->gap_timeout_ms      = g_cfg.gap_timeout_ms;
    out_cfg->search_timeout_ms   = g_cfg.search_timeout_ms;
    out_cfg->finish_arm_mm       = g_cfg.finish_arm_mm;
    out_cfg->finish_solid_mm     = g_cfg.finish_solid_mm;
    out_cfg->finish_enter_mm     = g_cfg.finish_enter_mm;
    out_cfg->finish_mode         = g_cfg.finish_mode;
    out_cfg->finish_stop_enabled = g_cfg.finish_stop_enabled ? 1U : 0U;
    out_cfg->ignore_s5           = g_cfg.ignore_s5 ? 1U : 0U;
    out_cfg->tof_enabled         = g_cfg.tof_enabled ? 1U : 0U;
    out_cfg->ignore_obs_sensors  = g_cfg.ignore_obs_sensors ? 1U : 0U;
    out_cfg->obs_avoid_enabled   = g_cfg.obs_avoid_enabled ? 1U : 0U;
    out_cfg->obs_avoid_side      = g_cfg.obs_avoid_side;
    out_cfg->obs_trigger_mm      = g_cfg.obs_trigger_mm;
    out_cfg->obs_pwm             = g_cfg.obs_pwm;
    out_cfg->obs_timeout_ms      = g_cfg.obs_timeout_ms;
    snprintf(out_cfg->route_plan, sizeof(out_cfg->route_plan), "%s", g_cfg.route_plan);
}

void fw_apply_config(const FwConfigPatchC* cfg) {
    if (cfg == nullptr) {
        return;
    }
    g_cfg.base_pwm            = cfg->base_pwm;
    g_cfg.kp                  = cfg->kp;
    g_cfg.ki                  = cfg->ki;
    g_cfg.kd                  = cfg->kd;
    g_cfg.pivot_pwm           = cfg->pivot_pwm;
    g_cfg.pwm_max_percent     = cfg->pwm_max_percent;
    g_cfg.pwm_deadzone        = cfg->pwm_deadzone;
    g_cfg.wheel_pid_enabled   = (cfg->wheel_pid_enabled != 0U);
    g_cfg.wheel_max_rpm       = cfg->wheel_max_rpm;
    g_cfg.wheel_kp            = cfg->wheel_kp;
    g_cfg.wheel_ki            = cfg->wheel_ki;
    g_cfg.gap_hold_dist_mm    = cfg->gap_hold_dist_mm;
    g_cfg.gap_timeout_ms      = cfg->gap_timeout_ms;
    g_cfg.search_timeout_ms   = cfg->search_timeout_ms;
    g_cfg.finish_arm_mm       = cfg->finish_arm_mm;
    g_cfg.finish_solid_mm     = cfg->finish_solid_mm;
    g_cfg.finish_enter_mm     = cfg->finish_enter_mm;
    g_cfg.finish_mode         = cfg->finish_mode;
    g_cfg.finish_stop_enabled = (cfg->finish_stop_enabled != 0U);
    g_cfg.ignore_s5           = (cfg->ignore_s5 != 0U);
    g_cfg.tof_enabled         = (cfg->tof_enabled != 0U);
    g_cfg.ignore_obs_sensors  = (cfg->ignore_obs_sensors != 0U);
    g_cfg.obs_avoid_enabled   = (cfg->obs_avoid_enabled != 0U);
    g_cfg.obs_avoid_side      = (cfg->obs_avoid_side < 0) ? -1 : 1;
    g_cfg.obs_trigger_mm      = cfg->obs_trigger_mm;
    g_cfg.obs_pwm             = cfg->obs_pwm;
    g_cfg.obs_timeout_ms      = cfg->obs_timeout_ms;
    config_set_route(cfg->route_plan);
}

void fw_get_telemetry(FwTelemetryC* out_tel) {
    fill_telemetry(out_tel);
}

void fw_step(uint8_t  s_mask_left_to_right,
             uint8_t  slp,
             uint8_t  near_obs,
             uint16_t tof_mm,
             float    delta_l_mm,
             float    delta_r_mm,
             uint32_t dt_ms,
             FwTelemetryC* out_tel) {
    s_sim_now_ms += dt_ms;
    s_sim_now_us += dt_ms * 1000U;

    line_sensor_set_sim(true, s_mask_left_to_right, slp != 0U, near_obs != 0U);
    tof_set_sim(true, tof_mm);
    tof_poll_step(s_sim_now_ms);
    encoder_sim_step_mm(delta_l_mm, delta_r_mm, dt_ms);
    controller_update(dt_ms, s_sim_now_ms);

    fill_telemetry(out_tel);
}

}  // extern "C"
