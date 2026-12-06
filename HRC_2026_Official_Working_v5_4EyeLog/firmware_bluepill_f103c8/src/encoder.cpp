#include "encoder.h"
#include "config.h"
#include <Arduino.h>
#include <math.h>

namespace {

constexpr float PI_F = 3.14159265f;

struct RpmSample {
    int32_t  dl;
    int32_t  dr;
    uint32_t dt_ms;
};

uint16_t  s_prev_raw_l       = 0U;
uint16_t  s_prev_raw_r       = 0U;
int32_t   s_count_l          = 0;
int32_t   s_count_r          = 0;
uint32_t  s_total_abs_ticks  = 0U;
float     s_rpm_l            = 0.0f;
float     s_rpm_r            = 0.0f;

RpmSample s_win[ENC_RPM_WINDOW_SAMPLES];
uint8_t   s_win_idx          = 0U;
uint8_t   s_win_count        = 0U;

bool      s_sim_mode         = false;
float     s_sim_frac_l       = 0.0f;
float     s_sim_frac_r       = 0.0f;

void configure_gpio_input_pullup(GPIO_TypeDef* port, uint8_t pin) {
    // STM32F1: CNF=10b (Input with pull-up/pull-down), MODE=00b -> 0x8
    // Set ODR bit to select pull-up.
    const uint32_t shift = static_cast<uint32_t>(pin) * 4U;
    port->CRL  = (port->CRL & ~(0xFU << shift)) | (0x8U << shift);
    port->ODR |= (1U << pin);
}

void configure_quad_timer(TIM_TypeDef* tim, uint32_t arr_val) {
    tim->CR1   = 0;
    tim->PSC   = 0;
    tim->ARR   = arr_val;

    // Encoder Mode 3 (SMS = 011b): count on both TI1FP1 and TI2FP2 edges (x4)
    tim->SMCR  = TIM_SMCR_SMS_0 | TIM_SMCR_SMS_1;

    // Map TI1->IC1, TI2->IC2 with digital filter IC1F=3, IC2F=3
    tim->CCMR1 = (1U << TIM_CCMR1_CC1S_Pos) | (3U << TIM_CCMR1_IC1F_Pos) |
                 (1U << TIM_CCMR1_CC2S_Pos) | (3U << TIM_CCMR1_IC2F_Pos);

    tim->CCER  = TIM_CCER_CC1E | TIM_CCER_CC2E;
    tim->CNT   = 0;
    tim->CR1   = TIM_CR1_CEN;
}

void push_rpm_window(int32_t dl, int32_t dr, uint32_t dt_ms) {
    if (dt_ms == 0U || g_cfg.enc_cpr <= 0.0f) {
        return;
    }

    // Long measurement windows (e.g., 500 ms or 1000 ms in test_rpm / test_motor)
    // bypass the 20 ms sliding buffer to report exact window RPM.
    if (dt_ms >= 50U) {
        s_win_idx   = 0U;
        s_win_count = 0U;
        const float factor = 60000.0f / (g_cfg.enc_cpr * static_cast<float>(dt_ms));
        s_rpm_l = static_cast<float>(dl) * factor;
        s_rpm_r = static_cast<float>(dr) * factor;
        return;
    }

    s_win[s_win_idx].dl    = dl;
    s_win[s_win_idx].dr    = dr;
    s_win[s_win_idx].dt_ms = dt_ms;
    s_win_idx = static_cast<uint8_t>((s_win_idx + 1U) % ENC_RPM_WINDOW_SAMPLES);
    if (s_win_count < ENC_RPM_WINDOW_SAMPLES) {
        ++s_win_count;
    }

    int32_t  sum_l  = 0;
    int32_t  sum_r  = 0;
    uint32_t sum_dt = 0U;
    for (uint8_t i = 0U; i < s_win_count; ++i) {
        sum_l  += s_win[i].dl;
        sum_r  += s_win[i].dr;
        sum_dt += s_win[i].dt_ms;
    }

    if (sum_dt > 0U) {
        const float factor = 60000.0f / (g_cfg.enc_cpr * static_cast<float>(sum_dt));
        s_rpm_l = static_cast<float>(sum_l) * factor;
        s_rpm_r = static_cast<float>(sum_r) * factor;
    }
}

float ticks_to_mm(int32_t ticks) {
    if (g_cfg.enc_cpr <= 0.0f || g_cfg.wheel_diameter_mm <= 0.0f) {
        return 0.0f;
    }
    const float mm_per_tick = (PI_F * g_cfg.wheel_diameter_mm) / g_cfg.enc_cpr;
    return static_cast<float>(ticks) * mm_per_tick;
}

}  // namespace

void encoder_init() {
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_AFIOEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN | RCC_APB1ENR_TIM3EN;

    // Left encoder: PA0 (TIM2_CH1), PA1 (TIM2_CH2)
    configure_gpio_input_pullup(GPIOA, 0U);
    configure_gpio_input_pullup(GPIOA, 1U);

    // Right encoder: PA6 (TIM3_CH1), PA7 (TIM3_CH2)
    configure_gpio_input_pullup(GPIOA, 6U);
    configure_gpio_input_pullup(GPIOA, 7U);

    configure_quad_timer(TIM2, 0x0000FFFFU);  // 16-bit timer on STM32F103
    configure_quad_timer(TIM3, 0x0000FFFFU);  // 16-bit timer on STM32F103

    encoder_reset();
}

void encoder_update(uint32_t dt_ms) {
    if (s_sim_mode) {
        return;
    }

    const uint16_t curr_l = static_cast<uint16_t>(TIM2->CNT & 0xFFFFU);
    const uint16_t curr_r = static_cast<uint16_t>(TIM3->CNT & 0xFFFFU);

    int32_t delta_l = static_cast<int32_t>(static_cast<int16_t>(curr_l - s_prev_raw_l));
    int32_t delta_r = static_cast<int32_t>(static_cast<int16_t>(curr_r - s_prev_raw_r));

    s_prev_raw_l = curr_l;
    s_prev_raw_r = curr_r;

    if (g_cfg.enc_l_invert) {
        delta_l = -delta_l;
    }
    if (g_cfg.enc_r_invert) {
        delta_r = -delta_r;
    }

    s_count_l += delta_l;
    s_count_r += delta_r;
    s_total_abs_ticks += static_cast<uint32_t>(delta_l < 0 ? -delta_l : delta_l);
    s_total_abs_ticks += static_cast<uint32_t>(delta_r < 0 ? -delta_r : delta_r);

    push_rpm_window(delta_l, delta_r, dt_ms);
}

void encoder_reset() {
    if (!s_sim_mode) {
        TIM2->CNT = 0U;
        TIM3->CNT = 0U;
    }
    s_prev_raw_l      = 0U;
    s_prev_raw_r      = 0U;
    s_count_l         = 0;
    s_count_r         = 0;
    s_total_abs_ticks = 0U;
    s_rpm_l           = 0.0f;
    s_rpm_r           = 0.0f;
    s_win_idx         = 0U;
    s_win_count       = 0U;
    s_sim_frac_l      = 0.0f;
    s_sim_frac_r      = 0.0f;
    for (uint8_t i = 0U; i < ENC_RPM_WINDOW_SAMPLES; ++i) {
        s_win[i] = RpmSample{ 0, 0, 0U };
    }
}

int32_t encoder_get_count_left() {
    return s_count_l;
}

int32_t encoder_get_count_right() {
    return s_count_r;
}

float encoder_get_rpm_left() {
    return s_rpm_l;
}

float encoder_get_rpm_right() {
    return s_rpm_r;
}

float encoder_get_distance_left_mm() {
    return ticks_to_mm(s_count_l);
}

float encoder_get_distance_right_mm() {
    return ticks_to_mm(s_count_r);
}

float encoder_get_distance_avg_mm() {
    return 0.5f * (ticks_to_mm(s_count_l) + ticks_to_mm(s_count_r));
}

bool encoder_has_activity() {
    return s_total_abs_ticks >= 4U;
}

void encoder_set_sim_mode(bool enable) {
    s_sim_mode = enable;
    encoder_reset();
}

void encoder_sim_step_mm(float delta_l_mm, float delta_r_mm, uint32_t dt_ms) {
    if (!s_sim_mode || g_cfg.enc_cpr <= 0.0f || g_cfg.wheel_diameter_mm <= 0.0f) {
        return;
    }
    const float ticks_per_mm = g_cfg.enc_cpr / (PI_F * g_cfg.wheel_diameter_mm);
    s_sim_frac_l += delta_l_mm * ticks_per_mm;
    s_sim_frac_r += delta_r_mm * ticks_per_mm;

    const int32_t dl = static_cast<int32_t>(s_sim_frac_l);
    const int32_t dr = static_cast<int32_t>(s_sim_frac_r);
    s_sim_frac_l -= static_cast<float>(dl);
    s_sim_frac_r -= static_cast<float>(dr);

    s_count_l += dl;
    s_count_r += dr;
    s_total_abs_ticks += static_cast<uint32_t>(dl < 0 ? -dl : dl);
    s_total_abs_ticks += static_cast<uint32_t>(dr < 0 ? -dr : dr);

    push_rpm_window(dl, dr, dt_ms);
}
