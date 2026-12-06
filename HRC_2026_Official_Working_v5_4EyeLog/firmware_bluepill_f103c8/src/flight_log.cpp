#include "flight_log.h"
#include <Arduino.h>
#include <string.h>

volatile FlightLogBuffer g_flight_log{};

namespace {
uint32_t s_last_log_ms   = 0U;
uint8_t  s_last_state    = 255U;
bool     s_flushed_flash = false;

int8_t clamp_i8(float v) {
    if (v > 127.0f) return 127;
    if (v < -128.0f) return -128;
    return static_cast<int8_t>(v);
}
}  // namespace

void flight_log_reset() {
    g_flight_log.magic         = FLIGHT_LOG_MAGIC;
    g_flight_log.count         = 0U;
    g_flight_log.head          = 0U;
    g_flight_log.total_samples = 0U;
    s_last_log_ms   = 0U;
    s_last_state    = 255U;
    s_flushed_flash = false;
}

void flight_log_record(uint32_t elapsed_ms, const ControllerTelemetry& tel) {
    const uint8_t st = static_cast<uint8_t>(tel.state);
    const bool state_changed = (st != s_last_state);
    if (!state_changed && (elapsed_ms - s_last_log_ms) < 250U) {
        return;
    }
    s_last_log_ms = elapsed_ms;
    s_last_state  = st;

    const uint16_t idx = g_flight_log.head;
    volatile FlightLogEntry& e = g_flight_log.entries[idx];

    const uint32_t t10 = elapsed_ms / 10U;
    e.t_10ms = (t10 > 65535U) ? 65535U : static_cast<uint16_t>(t10);

    float d = tel.distance_mm;
    if (d > 32767.0f) d = 32767.0f;
    if (d < -32768.0f) d = -32768.0f;
    e.dist_mm = static_cast<int16_t>(d);

    e.state = st;

    uint8_t hint_bits = 0U;
    if (tel.corner_hint_dir < 0) hint_bits = 1U;
    else if (tel.corner_hint_dir > 0) hint_bits = 2U;

    e.norm_bits = (tel.sensor.norm_bits & 0x1FU) |
                  static_cast<uint8_t>(hint_bits << 5U) |
                  (tel.finish_armed ? 0x80U : 0x00U);
    e.raw_bits  = (tel.sensor.raw_bits & 0x1FU);
    e.err_x10   = clamp_i8(tel.position_error * 10.0f);
    e.pwm_l     = clamp_i8(tel.pwm_left);
    e.pwm_r     = clamp_i8(tel.pwm_right);
    e.reserved  = 0U;

    g_flight_log.head = static_cast<uint16_t>((idx + 1U) % FLIGHT_LOG_CAP);
    if (g_flight_log.count < FLIGHT_LOG_CAP) {
        ++g_flight_log.count;
    }
    ++g_flight_log.total_samples;

    if (!s_flushed_flash && tel.state == STATE_STOP_FINISH) {
        s_flushed_flash = true;
        flight_log_save_to_flash();
    }
}

void flight_log_save_to_flash() {
    // Save header (12B) + up to last 330 entries (3960B) into last 4 KiB of Flash (0x0800F000..0x0800FFFF)
    // Only called when robot is already stopped (STATE_STOP_FINISH).
    constexpr uint16_t MAX_FLASH_ENTRIES = 330U;
    const uint16_t n = (g_flight_log.count < MAX_FLASH_ENTRIES) ? g_flight_log.count : MAX_FLASH_ENTRIES;
    const uint16_t start_idx = (g_flight_log.count < FLIGHT_LOG_CAP)
                                   ? static_cast<uint16_t>(g_flight_log.count - n)
                                   : static_cast<uint16_t>((g_flight_log.head + FLIGHT_LOG_CAP - n) % FLIGHT_LOG_CAP);

    HAL_FLASH_Unlock();
    FLASH_EraseInitTypeDef erase{};
    erase.TypeErase   = FLASH_TYPEERASE_PAGES;
    erase.PageAddress = FLIGHT_LOG_FLASH_ADDR;
    erase.NbPages     = 4U;
    uint32_t page_err = 0U;
    if (HAL_FLASHEx_Erase(&erase, &page_err) == HAL_OK) {
        // Write 12-byte header: magic (4B), count (2B), head=n (2B), total_samples (4B)
        const uint32_t hdr[3] = {
            FLIGHT_LOG_MAGIC,
            static_cast<uint32_t>(n) | (static_cast<uint32_t>(n) << 16U),
            g_flight_log.total_samples
        };
        uint32_t addr = FLIGHT_LOG_FLASH_ADDR;
        for (uint8_t i = 0U; i < 3U; ++i) {
            HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, hdr[i]);
            addr += 4U;
        }
        for (uint16_t i = 0U; i < n; ++i) {
            const uint16_t idx = static_cast<uint16_t>((start_idx + i) % FLIGHT_LOG_CAP);
            uint32_t words[3];
            memcpy(words, const_cast<const FlightLogEntry*>(&g_flight_log.entries[idx]), 12U);
            for (uint8_t w = 0U; w < 3U; ++w) {
                HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, words[w]);
                addr += 4U;
            }
        }
    }
    HAL_FLASH_Lock();
}
