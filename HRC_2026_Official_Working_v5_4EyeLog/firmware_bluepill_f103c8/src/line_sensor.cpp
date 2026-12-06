#include "line_sensor.h"
#include "config.h"
#include "pins.h"
#include <Arduino.h>

namespace {

constexpr uint32_t LINE_PINS[5] = {
    PIN_LINE_S1,
    PIN_LINE_S2,
    PIN_LINE_S3,
    PIN_LINE_S4,
    PIN_LINE_S5
};

bool    s_sim_enabled = false;
uint8_t s_sim_mask_lr = 0U;   // bit 4 = S1 (far left) .. bit 0 = S5 (far right)
bool    s_sim_slp     = false;
bool    s_sim_near    = false;

}  // namespace

void line_sensor_init() {
    for (uint8_t i = 0; i < 5U; ++i) {
        pinMode(LINE_PINS[i], INPUT_PULLUP);
    }
    pinMode(PIN_LINE_SLP, INPUT_PULLUP);
    pinMode(PIN_LINE_NEAR, INPUT_PULLUP);
}

LineSensorData line_sensor_read(bool color_inverted) {
    LineSensorData data{};
    data.is_simulated = s_sim_enabled;

    if (s_sim_enabled) {
        for (uint8_t i = 0; i < 5U; ++i) {
            const bool black = ((s_sim_mask_lr >> (4U - i)) & 0x01U) != 0U;
            const bool raw_v = g_cfg.line_active_high ? black : !black;
            data.raw_s[i]   = raw_v;
            data.black_s[i] = black;
            if (raw_v) {
                data.raw_bits |= static_cast<uint8_t>(1U << i);
            }
            if (black) {
                data.black_bits |= static_cast<uint8_t>(1U << i);
            }
        }
        data.slp_triggered  = s_sim_slp;
        data.near_triggered = s_sim_near;
    } else {
        for (uint8_t i = 0; i < 5U; ++i) {
            const bool raw_v = (digitalRead(LINE_PINS[i]) == HIGH);
            const bool black = g_cfg.line_active_high ? raw_v : !raw_v;
            data.raw_s[i]   = raw_v;
            data.black_s[i] = black;
            if (raw_v) {
                data.raw_bits |= static_cast<uint8_t>(1U << i);
            }
            if (black) {
                data.black_bits |= static_cast<uint8_t>(1U << i);
            }
        }
        const bool slp_raw  = (digitalRead(PIN_LINE_SLP) == HIGH);
        const bool near_raw = (digitalRead(PIN_LINE_NEAR) == HIGH);
        data.slp_triggered  = g_cfg.slp_active_high  ? slp_raw  : !slp_raw;
        data.near_triggered = g_cfg.near_active_high ? near_raw : !near_raw;
    }

    data.active_count = 0U;
    for (uint8_t i = 0; i < 5U; ++i) {
        const bool active = color_inverted ? !data.black_s[i] : data.black_s[i];
        data.s[i] = active;
        if (active) {
            data.norm_bits |= static_cast<uint8_t>(1U << i);
            ++data.active_count;
        }
    }

    return data;
}

void line_sensor_set_sim(bool enable, uint8_t s_mask_left_to_right, bool slp, bool near_obs) {
    s_sim_enabled = enable;
    s_sim_mask_lr = s_mask_left_to_right & 0x1FU;
    s_sim_slp     = slp;
    s_sim_near    = near_obs;
}

bool line_sensor_is_sim() {
    return s_sim_enabled;
}
