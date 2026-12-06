#pragma once

#include <Arduino.h>

// ============================================================================
// Pin mapping for STM32F103C8T6 Blue Pill (72 MHz, 128 KiB Flash, 20 KiB RAM)
// ============================================================================
// Reserved pins (do not reassign):
//   PA9 / PA10        : USART1 TX / RX (Serial CLI @ 115200 baud)
//   PA11 / PA12       : USB D- / D+
//   PA13 / PA14       : SWDIO / SWCLK (ST-LINK/V2)
//   PA15 / PB3 / PB4  : JTAG (left untouched)
//   PC14 / PC15       : 32.768 kHz LSE crystal
//   PA3               : Spare (available for optional VL53L1X XSHUT or VBAT ADC)

// On-board system peripherals
constexpr uint32_t PIN_LED_STATUS = PC13;  // Onboard LED (Active LOW)
constexpr uint32_t PIN_BTN_USER   = PA2;   // External Start/Stop button to GND (INPUT_PULLUP)
constexpr uint8_t  LED_STATUS_ON  = LOW;
constexpr uint8_t  LED_STATUS_OFF = HIGH;

// Motor Driver TB6612FNG
// PWMA/PWMB are driven directly via TIM4 CH1/CH2 hardware registers at 20 kHz.
#define MOTOR_PWM_TIM TIM4
constexpr uint32_t PIN_MOTOR_PWMA = PB6;   // TIM4_CH1 - Left motor PWM (5V-tolerant)
constexpr uint32_t PIN_MOTOR_AIN1 = PB12;  // Left motor direction 1
constexpr uint32_t PIN_MOTOR_AIN2 = PB13;  // Left motor direction 2

constexpr uint32_t PIN_MOTOR_PWMB = PB7;   // TIM4_CH2 - Right motor PWM (5V-tolerant)
constexpr uint32_t PIN_MOTOR_BIN1 = PB14;  // Right motor direction 1
constexpr uint32_t PIN_MOTOR_BIN2 = PB15;  // Right motor direction 2

constexpr uint32_t PIN_MOTOR_STBY = PB0;   // Driver Standby (HIGH=Run, LOW=Off)

// Quadrature Encoders (Hardware Timer Encoder Interface, x4 mode)
constexpr uint32_t PIN_ENC_L_A    = PA0;   // TIM2_CH1 - Left Encoder C1
constexpr uint32_t PIN_ENC_L_B    = PA1;   // TIM2_CH2 - Left Encoder C2
constexpr uint32_t PIN_ENC_R_A    = PA6;   // TIM3_CH1 - Right Encoder C1
constexpr uint32_t PIN_ENC_R_B    = PA7;   // TIM3_CH2 - Right Encoder C2

// Shared Hardware I2C2 Bus (400 kHz): VL53L1X (TOF400C @ 0x29) + OLED (@ 0x3C)
constexpr uint32_t PIN_I2C2_SCL   = PB10;  // I2C2_SCL (5V-tolerant, external pull-up to 3.3V)
constexpr uint32_t PIN_I2C2_SDA   = PB11;  // I2C2_SDA (5V-tolerant, external pull-up to 3.3V)

// 9-Pin Line Sensor Module (BFD-1000: S1..S5, SLP, NEAR)
// S1 is far-left, S3 is center, S5 is far-right (looking forward).
// S4/S5 placed on PB10/PB11 (5V-tolerant FT) since I2C2 ToF/OLED are unused.
constexpr uint32_t PIN_LINE_S1    = PB5;   // Far left IR (5V-tolerant)
constexpr uint32_t PIN_LINE_S2    = PB8;   // Mid left IR (5V-tolerant)
constexpr uint32_t PIN_LINE_S3    = PB9;   // Center IR (5V-tolerant)
constexpr uint32_t PIN_LINE_S4    = PB10;  // Mid right IR (5V-tolerant)
constexpr uint32_t PIN_LINE_S5    = PB11;  // Far right IR (5V-tolerant)
constexpr uint32_t PIN_LINE_SLP   = PA8;   // Front bumper / collision switch (5V-tolerant)
constexpr uint32_t PIN_LINE_NEAR  = PB1;   // Front obstacle IR sensor (3.3V logic)
