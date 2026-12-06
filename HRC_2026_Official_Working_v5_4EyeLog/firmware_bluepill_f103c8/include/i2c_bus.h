#pragma once

#include <Wire.h>
#include <stdbool.h>
#include <stdint.h>

extern TwoWire g_i2c2;

/**
 * @brief Initialize shared hardware I2C2 bus on PB10 (SCL) and PB11 (SDA) at 400 kHz.
 *        Performs a 9-clock bus recovery sequence if SDA is held low before enabling I2C2.
 */
void i2c_bus_init();

/**
 * @brief Probe a 7-bit I2C address on I2C2. Returns true on ACK.
 */
bool i2c_bus_probe(uint8_t addr_7bit);

/**
 * @brief Scan all 7-bit addresses (0x08..0x77) on I2C2 and report found devices to Serial.
 */
void i2c_bus_scan();
