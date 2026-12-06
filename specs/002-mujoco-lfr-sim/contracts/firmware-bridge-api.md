# Contract: Firmware v5 C ABI (`libhrc_v5_fw.so`)

**Header**: `sim/fw_bridge/fw_bridge.h`  
**Implementation**: `sim/fw_bridge/sim_hal_shim.cpp` + `sim/fw_bridge/mock_hal/{Arduino.h, stm32f1xx.h, Wire.h}`  
**Compiled Binary**: `sim/build/libhrc_v5_fw.so` (`g++ -std=gnu++17 -O2 -shared -fPIC -DRUN_ONLY_64K`)  
**Python Binding**: `sim/core/fw_ctypes.py`

All functions use `extern "C"` linkage with C99 fixed-width types (`stdint.h`) so `ctypes` can call them directly without C++ name mangling or ABI drift.

---

## 1. Constants & Enums

### Motor Bridge Mode (`FwMotorMode`: `left_mode`, `right_mode`)
Decoded directly from TB6612FNG `digitalWrite` pins (`PB12/PB13` for Left, `PB14/PB15` for Right) captured by `mock_hal/Arduino.h` and normalized to logical wheel direction:

| Value | Name | TB6612 Pins (`IN1`, `IN2`) | Electrical Behavior |
|---|---|---|---|
| `0` | `FW_MOTOR_COAST` | `LOW`, `LOW` | Freewheel open-circuit (`motor_coast()` or `|pwm| < 0.05%`) |
| `1` | `FW_MOTOR_FWD` | `HIGH`, `LOW` | Forward drive with duty `pwm_*_applied` |
| `2` | `FW_MOTOR_REV` | `LOW`, `HIGH` | Reverse drive with duty `pwm_*_applied` |
| `3` | `FW_MOTOR_BRAKE` | `HIGH`, `HIGH` | Active electromagnetic Short-Brake (`motor_brake()`) |

### `FwRobotState` (`state` field)
Matches `enum RobotState` in `include/controller.h`:
`0=FW_STATE_IDLE`, `1=FW_STATE_FOLLOW`, `2=FW_STATE_GAP_HOLD`, `3=FW_STATE_SEARCH_LEFT`, `4=FW_STATE_SEARCH_RIGHT`, `5=FW_STATE_INVERTED_FOLLOW`, `6=FW_STATE_CROSS_OR_FINISH`, `7=FW_STATE_FINISH_APPROACH`, `8=FW_STATE_JUNCTION_TURN`, `9=FW_STATE_OBSTACLE_AVOID`, `10=FW_STATE_OBSTACLE_STOP`, `11=FW_STATE_STOP_LOST`, `12=FW_STATE_STOP_FINISH`.

### `FwFinishMode` (`finish_mode` field)
Matches `enum FinishDetectMode` in `include/config.h`:
`0=FW_FINISH_SOLID`, `1=FW_FINISH_BORDER`, `2=FW_FINISH_AUTO`.

---

## 2. Struct Definitions

### `FwTelemetryC`
Populated by `fw_step()` and `fw_get_telemetry()`.

```c
typedef struct {
    int32_t  state;             // FwRobotState enum (0..12)
    uint8_t  raw_bits;          // Bit 0=S1 .. Bit 4=S5: raw GPIO pin voltage
    uint8_t  black_bits;        // Bit 0=S1 .. Bit 4=S5: 1=black surface detected
    uint8_t  norm_bits;         // Bit 0=S1 .. Bit 4=S5: 1=active track line (after color_inverted)
    uint8_t  left_mode;         // 0=COAST, 1=FWD, 2=REV, 3=BRAKE (logical wheel direction)
    uint8_t  right_mode;        // 0=COAST, 1=FWD, 2=REV, 3=BRAKE (logical wheel direction)
    uint8_t  stby;              // 0=disabled, 1=enabled (PB0)
    uint8_t  color_inverted;    // 0=normal black-on-white, 1=inverted white-on-black
    uint8_t  junction_count;    // Full-width (11111) junctions passed this run
    uint8_t  finish_armed;      // 0=locked, 1=finish detection armed
    uint8_t  avoid_phase;       // AvoidPhase while in STATE_OBSTACLE_AVOID (0..9)
    int8_t   avoid_side;        // -1=Left, +1=Right
    int8_t   corner_hint_dir;   // -1=Left, 0=None, +1=Right
    uint16_t tof_mm;            // Latest VL53L1X distance in mm (0xFFFF if none/invalid)
    float    distance_mm;       // Average encoder distance in mm
    float    position_error;    // Weighted error [-2.0 .. +2.0]
    float    p_term;
    float    i_term;
    float    d_term;
    float    pid_out;
    float    pwm_left_cmd;      // Commanded PWM % before deadzone compensation
    float    pwm_right_cmd;
    float    pwm_left_applied;  // Applied PWM % after deadzone compensation (0 on brake/coast)
    float    pwm_right_applied;
    uint32_t state_elapsed_ms;
    char     state_name[24];    // NUL-terminated state name
} FwTelemetryC;
```

### `FwConfigPatchC`
Mirrors runtime-tunable fields of `RuntimeConfig g_cfg` (`include/config.h`). Used by `fw_get_config()` and `fw_apply_config()`.

```c
typedef struct {
    float    base_pwm;
    float    kp;
    float    ki;
    float    kd;
    float    pivot_pwm;
    float    pwm_max_percent;
    float    pwm_deadzone;
    uint8_t  wheel_pid_enabled;
    float    wheel_max_rpm;
    float    wheel_kp;
    float    wheel_ki;
    float    gap_hold_dist_mm;
    uint32_t gap_timeout_ms;
    uint32_t search_timeout_ms;
    float    finish_arm_mm;
    float    finish_solid_mm;
    float    finish_enter_mm;
    uint8_t  finish_mode;       // 0=SOLID, 1=BORDER, 2=AUTO
    uint8_t  finish_stop_enabled;
    uint8_t  ignore_s5;
    uint8_t  tof_enabled;
    uint8_t  ignore_obs_sensors;
    uint8_t  obs_avoid_enabled;
    int8_t   obs_avoid_side;    // -1=Left, +1=Right
    uint16_t obs_trigger_mm;
    float    obs_pwm;
    uint32_t obs_timeout_ms;
    char     route_plan[25];    // Up to 24 chars of 'S','L','R' + NUL
} FwConfigPatchC;
```

---

## 3. Exported C Functions

```c
#ifdef __cplusplus
extern "C" {
#endif

/** Initialize mock HAL, default config, motor/encoder/sensor/controller modules. */
void fw_init(void);

/** Transition controller from IDLE/STOP to FOLLOW and set TB6612 STBY. */
void fw_start(uint8_t enable_motors);

/** Immediately stop robot (sets IDLE, active Short-Brake, STBY=0). */
void fw_stop(void);

/** Snapshot current g_cfg into out_cfg. */
void fw_get_config(FwConfigPatchC* out_cfg);

/** Hot-patch g_cfg from cfg without rebuilding. */
void fw_apply_config(const FwConfigPatchC* cfg);

/** Snapshot current telemetry and decoded TB6612 modes without advancing time. */
void fw_get_telemetry(FwTelemetryC* out_tel);

/**
 * Advance deterministic sim clock by dt_ms, inject sensor & encoder steps,
 * run controller_update(dt_ms, now_ms), and write telemetry to out_tel.
 *
 * s_mask_left_to_right: 5-bit pattern where bit 4 = S1 (far-left) .. bit 0 = S5 (far-right),
 *                       1 = black surface detected.
 */
void fw_step(uint8_t  s_mask_left_to_right,
             uint8_t  slp,
             uint8_t  near_obs,
             uint16_t tof_mm,
             float    delta_l_mm,
             float    delta_r_mm,
             uint32_t dt_ms,
             FwTelemetryC* out_tel);

#ifdef __cplusplus
}
#endif
```

---

## 4. Behavioral Guarantees & Bit-Order Note

- **Bit-order mapping**: `line_sensor_set_sim` expects `s_mask_left_to_right` with **bit 4 = S1 (far-left)** down to **bit 0 = S5 (far-right)**, whereas `LineSensorData.black_bits` / `norm_bits` store **bit 0 = S1** up to **bit 4 = S5**. `fw_step` passes `s_mask_left_to_right` straight to `line_sensor_set_sim`, and `FwTelemetryC` reports `LineSensorData`'s bit fields unmodified.
- **Polarity respect**: When `s_mask_left_to_right` indicates black (`1`), `line_sensor.cpp` automatically derives `raw_bits` using `g_cfg.line_active_high` (`false` in `config.h`) and applies `color_inverted` in `controller.cpp`.
- **Short-Brake vs. Coast**: In `motor.cpp`, `motor_brake()` sets `AIN1=HIGH, AIN2=HIGH, BIN1=HIGH, BIN2=HIGH` and `applied = 0%`, which `sim_hal_shim.cpp` reports as `left_mode = 3 (FW_MOTOR_BRAKE)` and `right_mode = 3 (FW_MOTOR_BRAKE)`. The Python `motor_model.py` uses this mode to engage active electromagnetic braking torque.
