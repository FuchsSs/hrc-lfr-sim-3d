#include "motor.h"
#include "config.h"
#include "encoder.h"
#include "pins.h"
#include <math.h>

namespace {

uint32_t s_pwm_period_ticks = 3600U;
bool     s_stby_enabled     = false;
float    s_last_left        = 0.0f;   // commanded % (before deadzone compensation)
float    s_last_right       = 0.0f;
float    s_applied_left     = 0.0f;   // % actually written to TIM4 (after compensation)
float    s_applied_right    = 0.0f;
float    s_wi_l             = 0.0f;   // wheel-speed PI integral (left)
float    s_wi_r             = 0.0f;   // wheel-speed PI integral (right)

float clamp_float(float val, float lo, float hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

void configure_pwm_gpio() {
    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN;

    // Configure PB6 (TIM4_CH1) and PB7 (TIM4_CH2) as Alternate Function Push-Pull, 50 MHz (0xB)
    constexpr uint32_t crl_mask = (0xFU << (6U * 4U)) | (0xFU << (7U * 4U));
    constexpr uint32_t crl_afpp = (0xBU << (6U * 4U)) | (0xBU << (7U * 4U));
    GPIOB->CRL = (GPIOB->CRL & ~crl_mask) | crl_afpp;
}

void configure_pwm_timer() {
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    uint32_t tim4_clk = HAL_RCC_GetPCLK1Freq();
    if ((RCC->CFGR & RCC_CFGR_PPRE1) != RCC_CFGR_PPRE1_DIV1) {
        tim4_clk *= 2U;
    }

    uint32_t period = tim4_clk / PWM_FREQ_HZ;
    if (period < 100U) {
        period = 3600U;
    }
    s_pwm_period_ticks = period;

    TIM4->CR1   = 0;
    TIM4->PSC   = 0;
    TIM4->ARR   = period - 1U;
    TIM4->CCR1  = 0;
    TIM4->CCR2  = 0;

    // PWM Mode 1 (110b) + Preload Enable on CH1 and CH2
    TIM4->CCMR1 = TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE |
                  TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE;

    TIM4->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM4->CR1   = TIM_CR1_ARPE;
    TIM4->EGR   = TIM_EGR_UG;
    TIM4->CR1  |= TIM_CR1_CEN;
}

void drive_channel(uint32_t in1_pin, uint32_t in2_pin, volatile uint32_t* ccr,
                   float percent, bool invert) {
    if (invert) {
        percent = -percent;
    }

    if (fabsf(percent) < 0.05f) {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, LOW);
        *ccr = 0U;
        return;
    }

    if (percent > 0.0f) {
        digitalWrite(in1_pin, HIGH);
        digitalWrite(in2_pin, LOW);
    } else {
        digitalWrite(in1_pin, LOW);
        digitalWrite(in2_pin, HIGH);
    }

    const float duty = clamp_float(fabsf(percent), 0.0f, 100.0f) / 100.0f;
    uint32_t ticks = static_cast<uint32_t>(duty * static_cast<float>(s_pwm_period_ticks) + 0.5f);
    if (ticks > s_pwm_period_ticks) {
        ticks = s_pwm_period_ticks;
    }
    *ccr = ticks;
}

// Deadzone compensation: map command u in (0, max] onto (dz, max] so that a small
// steering command still turns the wheel instead of being swallowed by gearbox friction.
//   applied = sign(u) * (dz + |u| * (max - dz) / max),   |u| < 0.5 % -> 0 (stop)
float compensate_deadzone(float u, float max_lim) {
    const float dz = clamp_float(g_cfg.pwm_deadzone, 0.0f, max_lim * 0.5f);
    const float mag = fabsf(u);
    if (mag < 0.5f) {
        return 0.0f;
    }
    if (dz <= 0.0f || max_lim <= 0.0f) {
        return u;
    }
    const float out = dz + mag * (max_lim - dz) / max_lim;
    return (u > 0.0f) ? out : -out;
}

}  // namespace

void motor_init() {
    pinMode(PIN_MOTOR_STBY, OUTPUT);
    digitalWrite(PIN_MOTOR_STBY, LOW);
    s_stby_enabled = false;

    pinMode(PIN_MOTOR_AIN1, OUTPUT);
    pinMode(PIN_MOTOR_AIN2, OUTPUT);
    pinMode(PIN_MOTOR_BIN1, OUTPUT);
    pinMode(PIN_MOTOR_BIN2, OUTPUT);

    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);

    configure_pwm_gpio();
    configure_pwm_timer();

    s_last_left  = 0.0f;
    s_last_right = 0.0f;
}

void motor_set_stby(bool enabled) {
    s_stby_enabled = enabled;
    digitalWrite(PIN_MOTOR_STBY, enabled ? HIGH : LOW);
    if (!enabled) {
        s_wi_l = 0.0f;
        s_wi_r = 0.0f;
    }
}

bool motor_get_stby() {
    return s_stby_enabled;
}

void motor_wheel_pid_reset() {
    s_wi_l = 0.0f;
    s_wi_r = 0.0f;
}

void motor_set_pwm(float left_percent, float right_percent) {
    const float max_lim = clamp_float(g_cfg.pwm_max_percent, 0.0f, 100.0f);
    const float cmd_l   = clamp_float(left_percent, -max_lim, max_lim);
    const float cmd_r   = clamp_float(right_percent, -max_lim, max_lim);

    s_last_left  = cmd_l;
    s_last_right = cmd_r;

    float u_l = cmd_l;
    float u_r = cmd_r;
    if (g_cfg.wheel_pid_enabled && s_stby_enabled && max_lim > 1.0f && g_cfg.wheel_max_rpm > 10.0f) {
        constexpr float dt_s = static_cast<float>(CONTROL_PERIOD_MS) * 0.001f;
        const float rpm_per_pct = g_cfg.wheel_max_rpm / max_lim;
        const float rpm_l       = encoder_get_rpm_left();
        const float rpm_r       = encoder_get_rpm_right();

        // Cross-coupling L/R sync when driving straight (cmd_l ~= cmd_r):
        // trims faster wheel and boosts slower wheel simultaneously so robot tracks laser-straight.
        float sync = 0.0f;
        if (fabsf(cmd_l - cmd_r) < 0.5f && fabsf(cmd_l) >= 0.5f) {
            sync = clamp_float(0.06f * (rpm_r - rpm_l), -6.0f, 6.0f);
        }

        if (fabsf(cmd_l) < 0.5f) {
            s_wi_l = 0.0f;
            u_l    = 0.0f;
        } else {
            const float err_l = (cmd_l * rpm_per_pct) - rpm_l;
            s_wi_l = clamp_float(s_wi_l + err_l * dt_s, -15.0f, 15.0f);
            const float raw_l = cmd_l + g_cfg.wheel_kp * err_l + g_cfg.wheel_ki * s_wi_l + sync;
            // Never flip sign opposite to cmd_l (avoids violent +-15% deadzone chatter)
            u_l = (cmd_l > 0.0f) ? clamp_float(raw_l, 0.6f, max_lim)
                                 : clamp_float(raw_l, -max_lim, -0.6f);
        }

        if (fabsf(cmd_r) < 0.5f) {
            s_wi_r = 0.0f;
            u_r    = 0.0f;
        } else {
            const float err_r = (cmd_r * rpm_per_pct) - rpm_r;
            s_wi_r = clamp_float(s_wi_r + err_r * dt_s, -15.0f, 15.0f);
            const float raw_r = cmd_r + g_cfg.wheel_kp * err_r + g_cfg.wheel_ki * s_wi_r - sync;
            u_r = (cmd_r > 0.0f) ? clamp_float(raw_r, 0.6f, max_lim)
                                 : clamp_float(raw_r, -max_lim, -0.6f);
        }
    }

    s_applied_left  = compensate_deadzone(u_l, max_lim);
    s_applied_right = compensate_deadzone(u_r, max_lim);

    drive_channel(PIN_MOTOR_AIN1, PIN_MOTOR_AIN2, &MOTOR_PWM_TIM->CCR1, s_applied_left, g_cfg.motor_l_invert);
    drive_channel(PIN_MOTOR_BIN1, PIN_MOTOR_BIN2, &MOTOR_PWM_TIM->CCR2, s_applied_right, g_cfg.motor_r_invert);
}

void motor_brake() {
    digitalWrite(PIN_MOTOR_AIN1, HIGH);
    digitalWrite(PIN_MOTOR_AIN2, HIGH);
    digitalWrite(PIN_MOTOR_BIN1, HIGH);
    digitalWrite(PIN_MOTOR_BIN2, HIGH);
    MOTOR_PWM_TIM->CCR1 = s_pwm_period_ticks;
    MOTOR_PWM_TIM->CCR2 = s_pwm_period_ticks;
    s_last_left  = 0.0f;
    s_last_right = 0.0f;
    s_applied_left  = 0.0f;
    s_applied_right = 0.0f;
    s_wi_l = 0.0f;
    s_wi_r = 0.0f;
}

void motor_coast() {
    digitalWrite(PIN_MOTOR_AIN1, LOW);
    digitalWrite(PIN_MOTOR_AIN2, LOW);
    digitalWrite(PIN_MOTOR_BIN1, LOW);
    digitalWrite(PIN_MOTOR_BIN2, LOW);
    MOTOR_PWM_TIM->CCR1 = 0U;
    MOTOR_PWM_TIM->CCR2 = 0U;
    s_last_left  = 0.0f;
    s_last_right = 0.0f;
    s_applied_left  = 0.0f;
    s_applied_right = 0.0f;
    s_wi_l = 0.0f;
    s_wi_r = 0.0f;
}

float motor_get_last_left() {
    return s_last_left;
}

float motor_get_last_right() {
    return s_last_right;
}

float motor_get_applied_left() {
    return s_applied_left;
}

float motor_get_applied_right() {
    return s_applied_right;
}
