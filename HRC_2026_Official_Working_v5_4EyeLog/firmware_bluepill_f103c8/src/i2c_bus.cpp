#include "i2c_bus.h"
#include "config.h"
#include "pins.h"
#include <Arduino.h>
#include <stdio.h>

TwoWire g_i2c2(PIN_I2C2_SDA, PIN_I2C2_SCL);

namespace {

bool s_bus_initialized = false;

void recover_i2c_bus() {
    pinMode(PIN_I2C2_SDA, INPUT_PULLUP);
    pinMode(PIN_I2C2_SCL, INPUT_PULLUP);
    delayMicroseconds(20);

    if (digitalRead(PIN_I2C2_SDA) == LOW) {
        pinMode(PIN_I2C2_SCL, OUTPUT_OPEN_DRAIN);
        for (uint8_t i = 0U; i < 9U; ++i) {
            digitalWrite(PIN_I2C2_SCL, LOW);
            delayMicroseconds(10);
            digitalWrite(PIN_I2C2_SCL, HIGH);
            delayMicroseconds(10);
            if (digitalRead(PIN_I2C2_SDA) == HIGH) {
                break;
            }
        }
        // Generate STOP condition
        pinMode(PIN_I2C2_SDA, OUTPUT_OPEN_DRAIN);
        digitalWrite(PIN_I2C2_SDA, LOW);
        delayMicroseconds(10);
        digitalWrite(PIN_I2C2_SCL, HIGH);
        delayMicroseconds(10);
        digitalWrite(PIN_I2C2_SDA, HIGH);
        delayMicroseconds(10);
    }
}

}  // namespace

void i2c_bus_init() {
    if (s_bus_initialized) {
        g_i2c2.end();
    }
    recover_i2c_bus();
    g_i2c2.begin();
    g_i2c2.setClock(I2C2_CLOCK_HZ);
    s_bus_initialized = true;
}

bool i2c_bus_probe(uint8_t addr_7bit) {
    g_i2c2.beginTransmission(addr_7bit);
    return (g_i2c2.endTransmission() == 0U);
}

void i2c_bus_scan() {
    Serial.println("\r\n[I2C2 SCAN] Scanning PB10 (SCL) / PB11 (SDA) @ 400 kHz...");
    uint8_t found = 0U;
    char buf[96];

    for (uint8_t addr = 0x08U; addr <= 0x77U; ++addr) {
        if (i2c_bus_probe(addr)) {
            const char* label = "Unknown device";
            if (addr == I2C_ADDR_VL53L1X) {
                label = "VL53L1X (TOF400C)";
            } else if (addr == 0x3CU || addr == 0x3DU) {
                label = "OLED I2C (SSD1306/SH1106)";
            }
            snprintf(buf, sizeof(buf), "  Found 0x%02X -> %s", static_cast<unsigned>(addr), label);
            Serial.println(buf);
            ++found;
        }
    }

    if (found == 0U) {
        Serial.println("  No I2C2 devices detected (check 3.3V, GND, PB10=SCL, PB11=SDA).");
    } else {
        snprintf(buf, sizeof(buf), "[I2C2 SCAN] Total: %u device(s).", static_cast<unsigned>(found));
        Serial.println(buf);
    }
}
