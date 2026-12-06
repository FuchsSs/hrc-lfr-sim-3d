#include "tof_sensor.h"
#include "config.h"
#include "i2c_bus.h"
#include <Arduino.h>

namespace {

// Key VL53L1X 16-bit register addresses (ST ULD / Pololu)
constexpr uint16_t REG_SOFT_RESET                    = 0x0000U;
constexpr uint16_t REG_VHV_CONFIG_TIMEOUT_LOOP_BOUND = 0x0008U;
constexpr uint16_t REG_VHV_CONFIG_INIT               = 0x000BU;
constexpr uint16_t REG_PAD_I2C_HV_EXTSUP_CONFIG      = 0x002EU;
constexpr uint16_t REG_GPIO_HV_MUX_CTRL              = 0x0030U;
constexpr uint16_t REG_GPIO_TIO_HV_STATUS            = 0x0031U;
constexpr uint16_t REG_PHASECAL_CONFIG_TIMEOUT       = 0x004BU;
constexpr uint16_t REG_RANGE_TIMEOUT_MACROP_A_HI     = 0x005EU;
constexpr uint16_t REG_RANGE_VCSEL_PERIOD_A          = 0x0060U;
constexpr uint16_t REG_RANGE_TIMEOUT_MACROP_B_HI     = 0x0061U;
constexpr uint16_t REG_RANGE_VCSEL_PERIOD_B          = 0x0063U;
constexpr uint16_t REG_RANGE_VALID_PHASE_HIGH        = 0x0069U;
constexpr uint16_t REG_INTERMEASUREMENT_PERIOD       = 0x006CU;
constexpr uint16_t REG_SD_CONFIG_WOI_SD0             = 0x0078U;
constexpr uint16_t REG_SD_CONFIG_INITIAL_PHASE_SD0   = 0x007AU;
constexpr uint16_t REG_SYSTEM_INTERRUPT_CLEAR        = 0x0086U;
constexpr uint16_t REG_SYSTEM_MODE_START             = 0x0087U;
constexpr uint16_t REG_RESULT_RANGE_STATUS           = 0x0089U;
constexpr uint16_t REG_RESULT_FINAL_RANGE_MM         = 0x0096U;
constexpr uint16_t REG_RESULT_OSC_CALIBRATE_VAL      = 0x00DEU;
constexpr uint16_t REG_FIRMWARE_SYSTEM_STATUS        = 0x00E5U;
constexpr uint16_t REG_IDENTIFICATION_MODEL_ID       = 0x010FU;
constexpr uint16_t REG_ROI_CENTRE_SPAD               = 0x007FU;  // ROI_CONFIG__USER_ROI_CENTRE_SPAD
constexpr uint16_t REG_ROI_XY_SIZE                   = 0x0080U;  // ROI_CONFIG__USER_ROI_REQUESTED_GLOBAL_XY_SIZE
constexpr uint16_t REG_ROI_MODE_CENTRE_SPAD          = 0x013EU;  // factory optical centre

// STSW-IMG009 Ultra Lite Driver default configuration (0x002D .. 0x0087, 91 bytes)
constexpr uint8_t VL53L1X_DEFAULT_CFG[91] = {
    0x00, 0x00, 0x00, 0x01, 0x02, 0x00, 0x02, 0x08, 0x00, 0x08,
    0x10, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00, 0x0F,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x20, 0x0B, 0x00, 0x00, 0x02,
    0x0A, 0x21, 0x00, 0x00, 0x05, 0x00, 0x00, 0x00, 0x00, 0xC8,
    0x00, 0x00, 0x38, 0xFF, 0x01, 0x00, 0x08, 0x00, 0x00, 0x01,
    0xCC, 0x0F, 0x01, 0xF1, 0x0D, 0x01, 0x68, 0x00, 0x80, 0x08,
    0xB8, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x89, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x01, 0x0F, 0x0D, 0x0E, 0x0E, 0x00,
    0x00, 0x02, 0xC7, 0xFF, 0x9B, 0x00, 0x00, 0x00, 0x01, 0x00,
    0x00
};

TofData  s_tof{};
uint8_t  s_int_polarity = 1U;
uint8_t  s_err_streak   = 0U;
uint16_t s_med_buf[3]   = { 0xFFFFU, 0xFFFFU, 0xFFFFU };
uint8_t  s_med_idx      = 0U;
uint8_t  s_med_cnt      = 0U;

bool     s_sim_enabled  = false;
uint16_t s_sim_dist_mm  = 0xFFFFU;

bool write_reg8(uint16_t reg, uint8_t val) {
    g_i2c2.beginTransmission(I2C_ADDR_VL53L1X);
    g_i2c2.write(static_cast<uint8_t>((reg >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(reg & 0xFFU));
    g_i2c2.write(val);
    return (g_i2c2.endTransmission() == 0U);
}

bool write_reg16(uint16_t reg, uint16_t val) {
    g_i2c2.beginTransmission(I2C_ADDR_VL53L1X);
    g_i2c2.write(static_cast<uint8_t>((reg >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(reg & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>((val >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(val & 0xFFU));
    return (g_i2c2.endTransmission() == 0U);
}

bool write_reg32(uint16_t reg, uint32_t val) {
    g_i2c2.beginTransmission(I2C_ADDR_VL53L1X);
    g_i2c2.write(static_cast<uint8_t>((reg >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(reg & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>((val >> 24) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>((val >> 16) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>((val >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(val & 0xFFU));
    return (g_i2c2.endTransmission() == 0U);
}

bool read_reg8(uint16_t reg, uint8_t* out) {
    g_i2c2.beginTransmission(I2C_ADDR_VL53L1X);
    g_i2c2.write(static_cast<uint8_t>((reg >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(reg & 0xFFU));
    // Standard STOP+START avoids STM32F1 I2C_OTHER_FRAME sequential-state lockups (matches Pololu VL53L1X)
    if (g_i2c2.endTransmission(true) != 0U) {
        return false;
    }
    if (g_i2c2.requestFrom(I2C_ADDR_VL53L1X, static_cast<uint8_t>(1U)) != 1U) {
        return false;
    }
    *out = static_cast<uint8_t>(g_i2c2.read());
    return true;
}

bool read_reg16(uint16_t reg, uint16_t* out) {
    g_i2c2.beginTransmission(I2C_ADDR_VL53L1X);
    g_i2c2.write(static_cast<uint8_t>((reg >> 8) & 0xFFU));
    g_i2c2.write(static_cast<uint8_t>(reg & 0xFFU));
    if (g_i2c2.endTransmission(true) != 0U) {
        return false;
    }
    if (g_i2c2.requestFrom(I2C_ADDR_VL53L1X, static_cast<uint8_t>(2U)) != 2U) {
        return false;
    }
    const uint16_t hi = static_cast<uint16_t>(g_i2c2.read());
    const uint16_t lo = static_cast<uint16_t>(g_i2c2.read());
    *out = static_cast<uint16_t>((hi << 8) | lo);
    return true;
}

uint16_t median3(uint16_t a, uint16_t b, uint16_t c) {
    if (a > b) { const uint16_t t = a; a = b; b = t; }
    if (b > c) { const uint16_t t = b; b = c; c = t; }
    if (a > b) { const uint16_t t = a; a = b; b = t; }
    return b;
}

// Same sequence as ST ULD VL53L1X_SetROI(X, Y): narrower ROI = narrower cone.
// With the full 16x16 ROI (27 deg cone) a sensor mounted ~25-30 mm above the
// floor sees the white PVC at ~115 mm, which is closer than the 180 mm trigger.
bool apply_roi(uint8_t size) {
    if (size < 4U)  size = 4U;
    if (size > 16U) size = 16U;
    uint8_t centre = 199U;
    if (size <= 10U) {
        uint8_t factory = 0U;
        if (read_reg8(REG_ROI_MODE_CENTRE_SPAD, &factory)) {
            centre = factory;
        }
    }
    const uint8_t xy = static_cast<uint8_t>(((size - 1U) << 4) | (size - 1U));
    return write_reg8(REG_ROI_CENTRE_SPAD, centre) && write_reg8(REG_ROI_XY_SIZE, xy);
}

}  // namespace

bool tof_init() {
    s_tof              = TofData{};
    s_tof.distance_mm  = 0xFFFFU;
    s_tof.raw_mm       = 0xFFFFU;
    s_err_streak       = 0U;
    s_med_idx          = 0U;
    s_med_cnt          = 0U;

    if (!i2c_bus_probe(I2C_ADDR_VL53L1X)) {
        return false;
    }

    uint16_t model_id = 0U;
    if (!read_reg16(REG_IDENTIFICATION_MODEL_ID, &model_id) || model_id != 0xEACCU) {
        return false;
    }

    // Soft reset and wait for boot (bounded <= 50 ms)
    if (!write_reg8(REG_SOFT_RESET, 0x00U)) return false;
    delay(2);
    if (!write_reg8(REG_SOFT_RESET, 0x01U)) return false;
    delay(2);

    const uint32_t boot_t0 = millis();
    uint8_t boot_state = 0U;
    while ((millis() - boot_t0) < 50U) {
        if (read_reg8(REG_FIRMWARE_SYSTEM_STATUS, &boot_state) && ((boot_state & 0x01U) != 0U)) {
            break;
        }
        delay(2);
    }
    if ((boot_state & 0x01U) == 0U) {
        return false;
    }

    // Load ST ULD 91-byte default configuration (0x002D .. 0x0087)
    for (uint16_t i = 0U; i < 91U; ++i) {
        if (!write_reg8(static_cast<uint16_t>(0x002DU + i), VL53L1X_DEFAULT_CFG[i])) {
            return false;
        }
    }

    // Enable 2.8V I2C interface mode for TOF400C 3.3V breakout compatibility
    uint8_t extsup = 0U;
    if (read_reg8(REG_PAD_I2C_HV_EXTSUP_CONFIG, &extsup)) {
        (void)write_reg8(REG_PAD_I2C_HV_EXTSUP_CONFIG, static_cast<uint8_t>(extsup | 0x01U));
    }

    // Read interrupt polarity bit for data-ready checks
    uint8_t mux_ctrl = 0U;
    if (read_reg8(REG_GPIO_HV_MUX_CTRL, &mux_ctrl)) {
        s_int_polarity = ((mux_ctrl & 0x10U) == 0U) ? 1U : 0U;
    }

    // Mandatory STSW-IMG009 initial dummy range to run VHV calibration and populate
    // RESULT__OSC_CALIBRATE_VAL (0x00DE) before setting inter-measurement period.
    bool ok = write_reg8(REG_SYSTEM_MODE_START, 0x40U);
    if (ok) {
        const uint32_t cal_t0 = millis();
        bool cal_ready = false;
        while ((millis() - cal_t0) < 160U) {
            uint8_t hv_st = 0U;
            if (read_reg8(REG_GPIO_TIO_HV_STATUS, &hv_st) && ((hv_st & 0x01U) == s_int_polarity)) {
                cal_ready = true;
                break;
            }
            delay(2);
        }
        ok &= cal_ready;
        ok &= write_reg8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01U);
        ok &= write_reg8(REG_SYSTEM_MODE_START, 0x00U);
        ok &= write_reg8(REG_VHV_CONFIG_TIMEOUT_LOOP_BOUND, 0x09U);
        ok &= write_reg8(REG_VHV_CONFIG_INIT, 0x00U);
    }

    // Configure Short Distance Mode (up to ~1.3 m, best ambient light immunity)
    // and 15 ms timing budget (ST ULD requires InterMeasurement >= Budget + 4 ms -> 20 ms = 50 Hz)
    ok &= write_reg8(REG_PHASECAL_CONFIG_TIMEOUT, 0x14U);
    ok &= write_reg8(REG_RANGE_VCSEL_PERIOD_A, 0x07U);
    ok &= write_reg8(REG_RANGE_VCSEL_PERIOD_B, 0x05U);
    ok &= write_reg8(REG_RANGE_VALID_PHASE_HIGH, 0x38U);
    ok &= write_reg16(REG_SD_CONFIG_WOI_SD0, 0x0705U);
    ok &= write_reg16(REG_SD_CONFIG_INITIAL_PHASE_SD0, 0x0606U);
    ok &= write_reg16(REG_RANGE_TIMEOUT_MACROP_A_HI, 0x001DU);  // 15 ms Short
    ok &= write_reg16(REG_RANGE_TIMEOUT_MACROP_B_HI, 0x0027U);  // 15 ms Short

    // Narrow the field of view (default 8x8 SPADs) to keep the floor out of the cone
    ok &= apply_roi(g_cfg.tof_roi);

    // Intermeasurement period = 20 ms (50 Hz), guarded against zero oscillator cal
    uint16_t osc_cal = 0U;
    if (ok && read_reg16(REG_RESULT_OSC_CALIBRATE_VAL, &osc_cal)) {
        osc_cal &= 0x03FFU;
        if (osc_cal == 0U) {
            osc_cal = 0x01E8U;  // Nominal ~488 fallback if register reads 0
        }
        const uint32_t inter_meas = static_cast<uint32_t>(20.0f * static_cast<float>(osc_cal) * 1.075f);
        ok &= write_reg32(REG_INTERMEASUREMENT_PERIOD, inter_meas);
    }

    // Clear interrupt and start continuous timed ranging
    ok &= write_reg8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01U);
    ok &= write_reg8(REG_SYSTEM_MODE_START, 0x40U);

    s_tof.online = ok;
    return ok;
}

void tof_poll_step(uint32_t now_ms) {
    if (s_sim_enabled) {
        s_tof.is_simulated   = true;
        s_tof.online         = true;
        s_tof.valid          = (s_sim_dist_mm < 4000U);
        s_tof.raw_mm         = s_sim_dist_mm;
        s_tof.distance_mm    = s_sim_dist_mm;
        s_tof.range_status   = s_tof.valid ? 9U : 255U;
        s_tof.last_update_ms = now_ms;
        s_tof.last_poll_us   = 0U;
        return;
    }

    s_tof.is_simulated = false;
    if (!g_cfg.tof_enabled || !s_tof.online) {
        return;
    }

    const uint32_t t0 = micros();
    uint8_t hv_status = 0U;
    if (!read_reg8(REG_GPIO_TIO_HV_STATUS, &hv_status)) {
        ++s_err_streak;
        if (s_err_streak >= 5U) {
            s_tof.online      = false;
            s_tof.valid       = false;
            s_tof.distance_mm = 0xFFFFU;
        }
        s_tof.last_poll_us = micros() - t0;
        return;
    }
    s_err_streak = 0U;

    // Non-blocking: exit immediately if new measurement is not ready yet (~120 us)
    if ((hv_status & 0x01U) != s_int_polarity) {
        s_tof.last_poll_us = micros() - t0;
        return;
    }

    uint8_t  status_raw = 0U;
    uint16_t range_mm   = 0xFFFFU;
    const bool ok = read_reg8(REG_RESULT_RANGE_STATUS, &status_raw) &&
                    read_reg16(REG_RESULT_FINAL_RANGE_MM, &range_mm) &&
                    write_reg8(REG_SYSTEM_INTERRUPT_CLEAR, 0x01U);

    if (ok) {
        const uint8_t st = status_raw & 0x1FU;
        s_tof.range_status   = st;
        s_tof.raw_mm         = range_mm;
        s_tof.last_update_ms = now_ms;

        // Raw status 9 == valid range; 6 == sigma fail (still usable at short range if <1300mm)
        if ((st == 9U || st == 6U) && range_mm > 15U && range_mm < 4000U) {
            s_med_buf[s_med_idx] = range_mm;
            s_med_idx = static_cast<uint8_t>((s_med_idx + 1U) % 3U);
            if (s_med_cnt < 3U) {
                ++s_med_cnt;
            }
            s_tof.distance_mm = (s_med_cnt == 3U)
                                    ? median3(s_med_buf[0], s_med_buf[1], s_med_buf[2])
                                    : range_mm;
            s_tof.valid = true;
        } else {
            // Reset median filter so stale close-range values from prior obstacles
            // cannot poison future readings after passing through open space.
            s_med_cnt         = 0U;
            s_med_idx         = 0U;
            s_tof.valid       = false;
            s_tof.distance_mm = 0xFFFFU;
        }
    } else {
        ++s_err_streak;
        if (s_err_streak >= 5U) {
            s_tof.online      = false;
            s_tof.valid       = false;
            s_tof.distance_mm = 0xFFFFU;
        }
    }

    s_tof.last_poll_us = micros() - t0;
}

const TofData& tof_get_data() {
    return s_tof;
}

bool tof_is_fresh(uint32_t now_ms) {
    if (s_sim_enabled) {
        return true;
    }
    return g_cfg.tof_enabled && s_tof.online && ((now_ms - s_tof.last_update_ms) <= TOF_STALE_MS);
}

bool tof_obstacle_detected(uint16_t threshold_mm) {
    if (s_sim_enabled) {
        return (s_sim_dist_mm > 0U) && (s_sim_dist_mm <= threshold_mm);
    }
    // Ignore stale data: if the sensor stopped answering, the last value must not
    // keep the robot "seeing" (or "not seeing") an obstacle forever.
    if (!tof_is_fresh(millis()) || !s_tof.valid) {
        return false;
    }
    return (s_tof.distance_mm <= threshold_mm);
}

bool tof_sample_since(uint32_t t_ms) {
    if (s_sim_enabled) {
        return true;
    }
    return s_tof.online && (static_cast<int32_t>(s_tof.last_update_ms - t_ms) > 0);
}

bool tof_path_blocked(uint16_t clear_mm) {
    if (s_sim_enabled) {
        return (s_sim_dist_mm > 0U) && (s_sim_dist_mm < clear_mm);
    }
    return s_tof.online && s_tof.valid && (s_tof.distance_mm < clear_mm);
}

bool tof_set_roi(uint8_t size) {
    if (s_sim_enabled || !s_tof.online) {
        return false;
    }
    return apply_roi(size);
}

void tof_set_sim(bool enable, uint16_t dist_mm) {
    s_sim_enabled = enable;
    s_sim_dist_mm = dist_mm;
    if (enable) {
        s_tof.is_simulated = true;
        s_tof.online       = true;
        s_tof.valid        = (dist_mm < 4000U);
        s_tof.distance_mm  = dist_mm;
        s_tof.raw_mm       = dist_mm;
        s_tof.range_status = s_tof.valid ? 9U : 255U;
    } else {
        s_tof.is_simulated = false;
    }
}
