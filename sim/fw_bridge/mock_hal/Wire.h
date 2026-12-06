#pragma once

#include <stddef.h>
#include <stdint.h>

class TwoWire {
public:
    void begin() {}
    void setClock(uint32_t) {}
    void beginTransmission(uint8_t) {}
    size_t write(uint8_t) { return 1U; }
    uint8_t endTransmission(bool = true) { return 1U; }
    uint8_t requestFrom(uint8_t, uint8_t) { return 0U; }
    int available() { return 0; }
    int read() { return -1; }
};
