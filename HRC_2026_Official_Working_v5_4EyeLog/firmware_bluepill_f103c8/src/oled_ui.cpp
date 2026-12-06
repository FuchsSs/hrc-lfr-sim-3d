#include "oled_ui.h"
#include "config.h"
#include "controller.h"
#include "encoder.h"
#include "i2c_bus.h"
#include "tof_sensor.h"
#include <Arduino.h>
#include <stdio.h>
#include <string.h>

namespace {

constexpr uint8_t OLED_W            = 128U;
constexpr uint8_t OLED_PAGES        = 8U;
constexpr uint8_t OLED_CHUNK_BYTES  = 16U;  // <= 31 bytes Wire TX buffer; ~0.42 ms @ 400 kHz
constexpr uint8_t CHUNKS_PER_PAGE   = OLED_W / OLED_CHUNK_BYTES;  // 8 chunks/page

uint8_t  s_oled_addr       = I2C_ADDR_OLED;
bool     s_online          = false;
uint8_t  s_err_streak      = 0U;
uint8_t  s_fb[OLED_PAGES][OLED_W];
uint8_t  s_flush_page      = 0U;
uint8_t  s_flush_chunk     = 0U;
bool     s_flush_active    = false;
uint32_t s_last_render_ms  = 0U;

// Compact 5x7 uppercase ASCII bitmap font (0x20 ' ' .. 0x5F '_') -> 320 bytes Flash
const uint8_t FONT5X7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, // ' '
    {0x00,0x00,0x5F,0x00,0x00}, // '!'
    {0x00,0x07,0x00,0x07,0x00}, // '"'
    {0x14,0x7F,0x14,0x7F,0x14}, // '#'
    {0x24,0x2A,0x7F,0x2A,0x12}, // '$'
    {0x23,0x13,0x08,0x64,0x62}, // '%'
    {0x36,0x49,0x55,0x22,0x50}, // '&'
    {0x00,0x05,0x03,0x00,0x00}, // '''
    {0x00,0x1C,0x22,0x41,0x00}, // '('
    {0x00,0x41,0x22,0x1C,0x00}, // ')'
    {0x14,0x08,0x3E,0x08,0x14}, // '*'
    {0x08,0x08,0x3E,0x08,0x08}, // '+'
    {0x00,0x50,0x30,0x00,0x00}, // ','
    {0x08,0x08,0x08,0x08,0x08}, // '-'
    {0x00,0x60,0x60,0x00,0x00}, // '.'
    {0x20,0x10,0x08,0x04,0x02}, // '/'
    {0x3E,0x51,0x49,0x45,0x3E}, // '0'
    {0x00,0x42,0x7F,0x40,0x00}, // '1'
    {0x42,0x61,0x51,0x49,0x46}, // '2'
    {0x21,0x41,0x45,0x4B,0x31}, // '3'
    {0x18,0x14,0x12,0x7F,0x10}, // '4'
    {0x27,0x45,0x45,0x45,0x39}, // '5'
    {0x3C,0x4A,0x49,0x49,0x30}, // '6'
    {0x01,0x71,0x09,0x05,0x03}, // '7'
    {0x36,0x49,0x49,0x49,0x36}, // '8'
    {0x06,0x49,0x49,0x29,0x1E}, // '9'
    {0x00,0x36,0x36,0x00,0x00}, // ':'
    {0x00,0x56,0x36,0x00,0x00}, // ';'
    {0x08,0x14,0x22,0x41,0x00}, // '<'
    {0x14,0x14,0x14,0x14,0x14}, // '='
    {0x00,0x41,0x22,0x14,0x08}, // '>'
    {0x02,0x01,0x51,0x09,0x06}, // '?'
    {0x32,0x49,0x79,0x41,0x3E}, // '@'
    {0x7E,0x11,0x11,0x11,0x7E}, // 'A'
    {0x7F,0x49,0x49,0x49,0x36}, // 'B'
    {0x3E,0x41,0x41,0x41,0x22}, // 'C'
    {0x7F,0x41,0x41,0x22,0x1C}, // 'D'
    {0x7F,0x49,0x49,0x49,0x41}, // 'E'
    {0x7F,0x09,0x09,0x09,0x01}, // 'F'
    {0x3E,0x41,0x49,0x49,0x7A}, // 'G'
    {0x7F,0x08,0x08,0x08,0x7F}, // 'H'
    {0x00,0x41,0x7F,0x41,0x00}, // 'I'
    {0x20,0x40,0x41,0x3F,0x01}, // 'J'
    {0x7F,0x08,0x14,0x22,0x41}, // 'K'
    {0x7F,0x40,0x40,0x40,0x40}, // 'L'
    {0x7F,0x02,0x0C,0x02,0x7F}, // 'M'
    {0x7F,0x04,0x08,0x10,0x7F}, // 'N'
    {0x3E,0x41,0x41,0x41,0x3E}, // 'O'
    {0x7F,0x09,0x09,0x09,0x06}, // 'P'
    {0x3E,0x41,0x51,0x21,0x5E}, // 'Q'
    {0x7F,0x09,0x19,0x29,0x46}, // 'R'
    {0x46,0x49,0x49,0x49,0x31}, // 'S'
    {0x01,0x01,0x7F,0x01,0x01}, // 'T'
    {0x3F,0x40,0x40,0x40,0x3F}, // 'U'
    {0x1F,0x20,0x40,0x20,0x1F}, // 'V'
    {0x3F,0x40,0x38,0x40,0x3F}, // 'W'
    {0x63,0x14,0x08,0x14,0x63}, // 'X'
    {0x07,0x08,0x70,0x08,0x07}, // 'Y'
    {0x61,0x51,0x49,0x45,0x43}, // 'Z'
    {0x00,0x7F,0x41,0x41,0x00}, // '['
    {0x02,0x04,0x08,0x10,0x20}, // '\'
    {0x00,0x41,0x41,0x7F,0x00}, // ']'
    {0x04,0x02,0x01,0x02,0x04}, // '^'
    {0x40,0x40,0x40,0x40,0x40}, // '_'
};

bool send_cmd(uint8_t cmd) {
    g_i2c2.beginTransmission(s_oled_addr);
    g_i2c2.write(0x00U);  // Control byte: Co=0, D/C#=0 (command)
    g_i2c2.write(cmd);
    return (g_i2c2.endTransmission() == 0U);
}

bool set_page_col(uint8_t page, uint8_t col) {
    const uint8_t adj_col = static_cast<uint8_t>(col + (g_cfg.oled_sh1106 ? 2U : 0U));
    g_i2c2.beginTransmission(s_oled_addr);
    g_i2c2.write(0x00U);
    g_i2c2.write(static_cast<uint8_t>(0xB0U | (page & 0x07U)));
    g_i2c2.write(static_cast<uint8_t>(0x00U | (adj_col & 0x0FU)));
    g_i2c2.write(static_cast<uint8_t>(0x10U | ((adj_col >> 4) & 0x0FU)));
    return (g_i2c2.endTransmission() == 0U);
}

bool send_chunk(uint8_t page, uint8_t col, const uint8_t* data, uint8_t len) {
    if (!set_page_col(page, col)) {
        return false;
    }
    g_i2c2.beginTransmission(s_oled_addr);
    g_i2c2.write(0x40U);  // Control byte: data stream
    g_i2c2.write(data, len);
    return (g_i2c2.endTransmission() == 0U);
}

void fb_clear() {
    memset(s_fb, 0, sizeof(s_fb));
}

void fb_draw_text(uint8_t page, uint8_t x, const char* str, bool invert = false) {
    if (page >= OLED_PAGES || str == nullptr) {
        return;
    }
    while (*str != '\0' && (x + 5U) <= OLED_W) {
        char ch = *str++;
        if (ch >= 'a' && ch <= 'z') {
            ch = static_cast<char>(ch - 'a' + 'A');
        }
        uint8_t idx = 0U;
        if (ch >= 0x20 && ch <= 0x5F) {
            idx = static_cast<uint8_t>(ch - 0x20);
        }
        for (uint8_t c = 0U; c < 5U; ++c) {
            const uint8_t col_bits = FONT5X7[idx][c];
            s_fb[page][x + c] = invert ? static_cast<uint8_t>(~col_bits) : col_bits;
        }
        if ((x + 5U) < OLED_W) {
            s_fb[page][x + 5U] = invert ? 0xFFU : 0x00U;
        }
        x = static_cast<uint8_t>(x + 6U);
    }
}

void render_telemetry_frame() {
    fb_clear();

    const ControllerTelemetry& tel = controller_get_telemetry();
    const TofData& tof             = tof_get_data();
    char line[24];

    // Row 0: Header + State (full-width inverted banner)
    memset(s_fb[0], 0xFF, OLED_W);
    snprintf(line, sizeof(line), "%-10s %s",
             controller_state_name(tel.state),
             tel.color_inverted ? "[INV]" : "HRC26");
    fb_draw_text(0U, 2U, line, true);

    // Row 1: 5-eye line bar + error
    char bar[6];
    for (uint8_t i = 0U; i < 5U; ++i) {
        bar[i] = tel.sensor.s[i] ? '#' : '.';
    }
    bar[5] = '\0';
    snprintf(line, sizeof(line), "S:[%s] E:%+4.1f", bar, static_cast<double>(tel.position_error));
    fb_draw_text(1U, 2U, line);

    // Row 2: VL53L1X TOF + NEAR + SLP
    if (tof.online && tof.valid) {
        snprintf(line, sizeof(line), "TOF:%4uMM N:%d S:%d",
                 static_cast<unsigned>(tof.distance_mm),
                 tel.sensor.near_triggered ? 1 : 0,
                 tel.sensor.slp_triggered ? 1 : 0);
    } else if (tof.online) {
        snprintf(line, sizeof(line), "TOF: ---   N:%d S:%d",
                 tel.sensor.near_triggered ? 1 : 0,
                 tel.sensor.slp_triggered ? 1 : 0);
    } else {
        snprintf(line, sizeof(line), "TOF: OFF   N:%d S:%d",
                 tel.sensor.near_triggered ? 1 : 0,
                 tel.sensor.slp_triggered ? 1 : 0);
    }
    fb_draw_text(2U, 2U, line);

    // Row 3: Motor PWM L/R
    snprintf(line, sizeof(line), "PWM L:%+4.0f R:%+4.0f%%",
             static_cast<double>(tel.pwm_left),
             static_cast<double>(tel.pwm_right));
    fb_draw_text(3U, 2U, line);

    // Row 4: Encoder RPM (20 ms window)
    snprintf(line, sizeof(line), "RPM L:%+4.0f R:%+4.0f",
             static_cast<double>(encoder_get_rpm_left()),
             static_cast<double>(encoder_get_rpm_right()));
    fb_draw_text(4U, 2U, line);

    // Row 5: Distance in mm
    snprintf(line, sizeof(line), "DIST: %+7.0f MM",
             static_cast<double>(encoder_get_distance_avg_mm()));
    fb_draw_text(5U, 2U, line);

    // Row 6: PID parameters
    snprintf(line, sizeof(line), "P:%4.1f I:%3.1f D:%4.1f",
             static_cast<double>(g_cfg.kp),
             static_cast<double>(g_cfg.ki),
             static_cast<double>(g_cfg.kd));
    fb_draw_text(6U, 2U, line);

    // Row 7: Modes (Finish & Obstacle)
    const char* fmode = (g_cfg.finish_mode == FINISH_MODE_SOLID) ? "SOL"
                        : ((g_cfg.finish_mode == FINISH_MODE_BORDER) ? "BRD" : "AUT");
    snprintf(line, sizeof(line), "FIN:%s OBS:%s",
             fmode,
             g_cfg.obs_avoid_enabled ? (g_cfg.obs_avoid_side < 0 ? "AVD-L" : "AVD-R") : "STOP");
    fb_draw_text(7U, 2U, line);
}

}  // namespace

bool oled_init() {
    s_online = false;
    if (i2c_bus_probe(I2C_ADDR_OLED)) {
        s_oled_addr = I2C_ADDR_OLED;
    } else if (i2c_bus_probe(0x3DU)) {
        s_oled_addr = 0x3DU;
    } else {
        return false;
    }

    // Standard SSD1306/SH1106 128x64 Page-Addressing init sequence
    static constexpr uint8_t INIT_CMDS[] = {
        0xAEU,        // Display OFF
        0xD5U, 0x80U, // Clock divide ratio
        0xA8U, 0x3FU, // Multiplex 1/64
        0xD3U, 0x00U, // Display offset = 0
        0x40U,        // Start line = 0
        0x8DU, 0x14U, // Enable charge pump (SSD1306)
        0x20U, 0x02U, // Page addressing mode (works on BOTH SSD1306 & SH1106!)
        0xA1U,        // Segment remap
        0xC8U,        // COM scan direction remapped
        0xDAU, 0x12U, // COM pins hardware config
        0x81U, 0xCFU, // Contrast
        0xD9U, 0xF1U, // Pre-charge period
        0xDBU, 0x40U, // VCOMH deselect
        0xA4U,        // Entire display ON follows RAM
        0xA6U,        // Normal display (not inverted)
        0xAFU         // Display ON
    };

    for (size_t i = 0U; i < sizeof(INIT_CMDS); ++i) {
        if (!send_cmd(INIT_CMDS[i])) {
            return false;
        }
    }

    s_online         = true;
    s_err_streak     = 0U;
    s_flush_page     = 0U;
    s_flush_chunk    = 0U;
    s_flush_active   = true;
    s_last_render_ms = millis();
    render_telemetry_frame();
    return true;
}

bool oled_is_online() {
    return s_online;
}

void oled_force_refresh() {
    if (!s_online) {
        return;
    }
    render_telemetry_frame();
    s_flush_page     = 0U;
    s_flush_chunk    = 0U;
    s_flush_active   = true;
    s_last_render_ms = millis();
}

void oled_service_step(uint32_t now_ms) {
    if (!g_cfg.oled_enabled || !s_online) {
        return;
    }

    if (!s_flush_active) {
        // Re-render into RAM every 150 ms (~6.6 Hz), then stream out in tiny 16-byte slices
        if ((now_ms - s_last_render_ms) >= 150U) {
            s_last_render_ms = now_ms;
            render_telemetry_frame();
            s_flush_page   = 0U;
            s_flush_chunk  = 0U;
            s_flush_active = true;
        }
        return;
    }

    // Transmit ONLY ONE 16-byte chunk per 5 ms control slot (~0.42 ms @ 400 kHz I2C)
    const uint8_t col = static_cast<uint8_t>(s_flush_chunk * OLED_CHUNK_BYTES);
    if (!send_chunk(s_flush_page, col, &s_fb[s_flush_page][col], OLED_CHUNK_BYTES)) {
        ++s_err_streak;
        if (s_err_streak >= 5U) {
            s_online       = false;
            s_flush_active = false;
        }
        return;
    }
    s_err_streak = 0U;

    ++s_flush_chunk;
    if (s_flush_chunk >= CHUNKS_PER_PAGE) {
        s_flush_chunk = 0U;
        ++s_flush_page;
        if (s_flush_page >= OLED_PAGES) {
            s_flush_page   = 0U;
            s_flush_active = false;
        }
    }
}

void oled_run_test_pattern() {
    if (!s_online && !oled_init()) {
        Serial.println("[OLED] Not detected on I2C2 (PB10=SCL, PB11=SDA, addr 0x3C/0x3D).");
        return;
    }
    fb_clear();
    memset(s_fb[0], 0xFF, OLED_W);
    fb_draw_text(0U, 2U, "  HRC 2026 OLED OK  ", true);
    fb_draw_text(2U, 2U, "TEAM: NEWBT4PC0DE");
    fb_draw_text(3U, 2U, "MCU : STM32F103C8");
    fb_draw_text(4U, 2U, "BUS : I2C2 PB10/11");
    fb_draw_text(5U, 2U, "PWR : LIPO 2S 7.4V");
    fb_draw_text(7U, 2U, g_cfg.oled_sh1106 ? "DRV : SH1106 (OFF=2)" : "DRV : SSD1306 (OFF=0)");

    for (uint8_t p = 0U; p < OLED_PAGES; ++p) {
        for (uint8_t c = 0U; c < CHUNKS_PER_PAGE; ++c) {
            const uint8_t col = static_cast<uint8_t>(c * OLED_CHUNK_BYTES);
            (void)send_chunk(p, col, &s_fb[p][col], OLED_CHUNK_BYTES);
        }
    }
    Serial.println("[OLED] Test pattern rendered on I2C2.");
}
