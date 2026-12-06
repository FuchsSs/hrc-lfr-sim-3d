#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "stm32f1xx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LOW          0U
#define HIGH         1U

#define INPUT        0U
#define OUTPUT       1U
#define INPUT_PULLUP 2U

/* STM32F103C8T6 Blue Pill pin numbers */
#define PA0   0U
#define PA1   1U
#define PA2   2U
#define PA3   3U
#define PA4   4U
#define PA5   5U
#define PA6   6U
#define PA7   7U
#define PA8   8U
#define PA9   9U
#define PA10 10U
#define PA11 11U
#define PA12 12U
#define PA13 13U
#define PA14 14U
#define PA15 15U

#define PB0  16U
#define PB1  17U
#define PB2  18U
#define PB3  19U
#define PB4  20U
#define PB5  21U
#define PB6  22U
#define PB7  23U
#define PB8  24U
#define PB9  25U
#define PB10 26U
#define PB11 27U
#define PB12 28U
#define PB13 29U
#define PB14 30U
#define PB15 31U

#define PC0  32U
#define PC1  33U
#define PC2  34U
#define PC3  35U
#define PC4  36U
#define PC5  37U
#define PC6  38U
#define PC7  39U
#define PC8  40U
#define PC9  41U
#define PC10 42U
#define PC11 43U
#define PC12 44U
#define PC13 45U
#define PC14 46U
#define PC15 47U

#define SIM_NUM_PINS 48U

uint32_t millis(void);
uint32_t micros(void);
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);

void pinMode(uint32_t pin, uint8_t mode);
void digitalWrite(uint32_t pin, uint8_t val);
int digitalRead(uint32_t pin);

#ifdef __cplusplus
}
#endif
