#pragma once

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    volatile uint32_t CRL;
    volatile uint32_t CRH;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
} GPIO_TypeDef;

typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    volatile uint32_t RCR;
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    volatile uint32_t BDTR;
    volatile uint32_t DCR;
    volatile uint32_t DMAR;
} TIM_TypeDef;

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
    volatile uint32_t APB1ENR;
    volatile uint32_t BDCR;
    volatile uint32_t CSR;
} RCC_TypeDef;

extern GPIO_TypeDef g_sim_gpioa;
extern GPIO_TypeDef g_sim_gpiob;
extern GPIO_TypeDef g_sim_gpioc;

extern TIM_TypeDef g_sim_tim2;
extern TIM_TypeDef g_sim_tim3;
extern TIM_TypeDef g_sim_tim4;

extern RCC_TypeDef g_sim_rcc;

#define GPIOA (&g_sim_gpioa)
#define GPIOB (&g_sim_gpiob)
#define GPIOC (&g_sim_gpioc)

#define TIM2  (&g_sim_tim2)
#define TIM3  (&g_sim_tim3)
#define TIM4  (&g_sim_tim4)

#define RCC   (&g_sim_rcc)

/* RCC bit definitions */
#define RCC_APB2ENR_AFIOEN  (1U << 0)
#define RCC_APB2ENR_IOPAEN  (1U << 2)
#define RCC_APB2ENR_IOPBEN  (1U << 3)
#define RCC_APB2ENR_IOPCEN  (1U << 4)

#define RCC_APB1ENR_TIM2EN  (1U << 0)
#define RCC_APB1ENR_TIM3EN  (1U << 1)
#define RCC_APB1ENR_TIM4EN  (1U << 2)

#define RCC_CFGR_PPRE1_Pos  8U
#define RCC_CFGR_PPRE1      (0x7U << RCC_CFGR_PPRE1_Pos)
#define RCC_CFGR_PPRE1_DIV1 (0x0U << RCC_CFGR_PPRE1_Pos)
#define RCC_CFGR_PPRE1_DIV2 (0x4U << RCC_CFGR_PPRE1_Pos)

/* TIM bit definitions */
#define TIM_CR1_CEN         (1U << 0)
#define TIM_CR1_ARPE        (1U << 7)

#define TIM_EGR_UG          (1U << 0)

#define TIM_SMCR_SMS_0      (1U << 0)
#define TIM_SMCR_SMS_1      (1U << 1)
#define TIM_SMCR_SMS_2      (1U << 2)

#define TIM_CCMR1_CC1S_Pos  0U
#define TIM_CCMR1_OC1PE     (1U << 3)
#define TIM_CCMR1_IC1F_Pos  4U
#define TIM_CCMR1_OC1M_0    (1U << 4)
#define TIM_CCMR1_OC1M_1    (1U << 5)
#define TIM_CCMR1_OC1M_2    (1U << 6)

#define TIM_CCMR1_CC2S_Pos  8U
#define TIM_CCMR1_OC2PE     (1U << 11)
#define TIM_CCMR1_IC2F_Pos  12U
#define TIM_CCMR1_OC2M_0    (1U << 12)
#define TIM_CCMR1_OC2M_1    (1U << 13)
#define TIM_CCMR1_OC2M_2    (1U << 14)

#define TIM_CCER_CC1E       (1U << 0)
#define TIM_CCER_CC2E       (1U << 4)

uint32_t HAL_RCC_GetPCLK1Freq(void);

#ifdef __cplusplus
}
#endif
