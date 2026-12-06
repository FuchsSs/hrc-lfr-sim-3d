#pragma once

#include <stdint.h>

// ============================================================================
//  HRC 2026 - newBt4pc0de - STM32F103C8T6 Blue Pill + LiPo 2S 7.4V
// ============================================================================
//
//  CACH DUNG FILE NAY
//  ------------------
//  Muc A va B la SO DO THUC TE cua xe. Gia tri hien tai chi la GIA DINH de
//  bien dich duoc. Doi phai do / hieu chuan roi sua truc tiep o day, sau do
//  nap lai firmware. Moi lenh CLI (enc cpr, m inv, line invert, route ...)
//  chi luu trong RAM va MAT KHI RESET. Sau khi chinh bang CLI, go 'cfg dump'
//  de in ra cac dong constexpr va dan de len muc A/B/C ben duoi.
//
// ============================================================================

// ---------------------------------------------------------------------------
// A. SO DO HINH HOC CUA XE  [DOI TU DO - don vi mm]
// ---------------------------------------------------------------------------
constexpr float ROBOT_TRACK_WIDTH_MM   = 135.0f;  // [DO] khoang cach tam banh trai -> tam banh phai
constexpr float ROBOT_WIDTH_MM         = 165.0f;  // [DO] be rong lon nhat cua ca xe (16.5 cm)
constexpr float ROBOT_FRONT_FROM_AXLE  = 145.0f;  // [DO] tu truc banh chu dong -> mep truoc nhat
constexpr float ROBOT_REAR_FROM_AXLE   =  60.0f;  // [DO] tu truc banh chu dong -> mep sau nhat
constexpr float SENSOR_FROM_AXLE_MM    = 130.0f;  // [DO] tu truc banh chu dong -> hang mat BFD-1000 (13 cm)
constexpr float BRAKE_SLIDE_MM         =  20.0f;  // [DO] quang truot sau Short-Brake o toc do vao dich

// ---------------------------------------------------------------------------
// B. HIEU CHUAN PHAN CUNG  [DOI TU DO - dung 'test rev', 'test line', 'test motor']
// ---------------------------------------------------------------------------
constexpr float CAL_ENC_CPR            = 808.0f;  // [DO] so xung x4 / 1 vong banh (do thuc te: L=808, R=808 o 25% PWM)
constexpr float CAL_WHEEL_DIAM_MM      =  40.0f;  // [DO] duong kinh banh xe thuc te (40 mm)
constexpr float CAL_PWM_DEADZONE       =  15.0f;  // [DO] % PWM nho nhat de banh bat dau quay ('m dz 0' roi 'm L <pwm>')
constexpr bool  CAL_MOTOR_L_INVERT     = true;    // [DO] dao chieu dong co trai (test +35% quay lui -1073 -> true)
constexpr bool  CAL_MOTOR_R_INVERT     = false;   // [DO] dong co phai quay dung chieu tien (+1028)
constexpr bool  CAL_ENC_L_INVERT       = true;    // [DO] dao dau encoder trai (quay tien bi am -789)
constexpr bool  CAL_ENC_R_INVERT       = false;   // [DO] dao dau encoder phai (+861)
constexpr bool  CAL_LINE_ACTIVE_HIGH   = false;   // [DO] 150-mau SWD 21Hz: 1 = nen trang, 0 = vach den (01111/11011)
constexpr bool  CAL_SLP_ACTIVE_HIGH    = true;    // [DO] NewWay BFD-1000 thuc te: 0 khi nha, 1 khi nhan
constexpr bool  CAL_NEAR_ACTIVE_HIGH   = true;    // [DO] NewWay BFD-1000 thuc te: 0 khi trong, 1 khi thay vat

// ---------------------------------------------------------------------------
// C. CAU HINH THI DAU  [CHINH THEO SA BAN]
// ---------------------------------------------------------------------------
// Lo trinh: moi ky tu ung voi 1 lan gap nut giao full-width (11111), theo thu tu:
//   'S' = di thang, 'L' = re trai, 'R' = re phai.   Vi du: "SLRS"
// Chuoi rong = khong co ke hoach (nga tu di thang, nga ba T -> tim line theo mac dinh).
constexpr char     DEFAULT_ROUTE_PLAN[]      = "";
constexpr uint8_t  ROUTE_PLAN_MAX_LEN        = 24U;

// Chi cho phep nhan dich sau khi da di it nhat quang nay (mm) VA da dung het lo trinh.
// Dat ~80% chieu dai lo trinh sau khi xem sa ban. 0 = khong khoa theo quang duong.
constexpr float    DEFAULT_FINISH_ARM_MM     = 0.0f;

constexpr bool     DEFAULT_OBS_AVOID_ENABLED = false;  // false: phanh dung truoc vat can khi test do line co ban
constexpr int8_t   DEFAULT_OBS_PREFERRED_SIDE = 1;     // +1 = uu tien ne ben PHAI, -1 = ben TRAI

constexpr float    DEFAULT_BASE_PWM          = 10.0f;  // % lenh (sau bu vung chet 15% -> ~23.1% PWM that, cham ma chac)
constexpr float    DEFAULT_KP                = 8.0f;   // giu banh trong tien (+2% lenh) khi err=+-1, tranh giat nguoc qua deadzone
constexpr float    DEFAULT_KI                = 0.0f;
constexpr float    DEFAULT_KD                = 4.0f;   // khau D tinh tren cua so 4 mau (20 ms)

// ============================================================================
//  Tu day tro xuong la hang so ky thuat - thuong khong can sua
// ============================================================================
constexpr uint32_t CONTROL_PERIOD_MS         = 5U;      // 200 Hz control loop
constexpr uint32_t PWM_FREQ_HZ               = 20000U;  // 20 kHz silent motor PWM
constexpr uint32_t I2C2_CLOCK_HZ             = 400000U; // 400 kHz Fast Mode I2C2

constexpr uint8_t  I2C_ADDR_VL53L1X          = 0x29U;   // TOF400C default 7-bit I2C addr
constexpr uint8_t  I2C_ADDR_OLED             = 0x3CU;   // Square SSD1306/SH1106 default addr

// Power & Drivetrain (LiPo 2S 7.4V nominal / 8.4V full -> 6V 500 RPM DC motors)
constexpr float    DEFAULT_PWM_MAX_PERCENT   = 78.0f;   // Caps ~7.4-8.4V 2S LiPo to ~6V motor avg
constexpr float    DEFAULT_WHEEL_MAX_RPM     = 350.0f;  // Toc do toi da quy doi o pwm_max_percent (78% -> ~350 RPM)
constexpr float    DEFAULT_WHEEL_KP          =   0.12f; // % PWM / RPM sai so toc do banh
constexpr float    DEFAULT_WHEEL_KI          =   1.40f; // % PWM / (RPM * s) triet tieu lech 2 banh & ma sat san
constexpr uint8_t  ENC_RPM_WINDOW_SAMPLES    = 4U;      // 4 x 5 ms = 20 ms sliding RPM window
constexpr uint8_t  DERIV_WINDOW_SAMPLES      = 4U;      // 4 x 5 ms = 20 ms smoothing window for D term

// Distance-Based Challenge Thresholds (independent of robot speed)
constexpr float    DEFAULT_GAP_HOLD_DIST_MM  = 85.0f;   // Cross 50-70 mm broken line reliably
constexpr uint32_t DEFAULT_GAP_TIMEOUT_MS    = 350U;    // Fallback time if encoders are unattached
constexpr uint32_t DEFAULT_GAP_STALL_MS      = 900U;    // Stall cap when encoders are active
constexpr uint32_t DEFAULT_SEARCH_TIMEOUT_MS = 2000U;   // Fail-safe stop before 3000 ms rule limit

constexpr float    DEFAULT_INVERT_CONFIRM_MM = 35.0f;   // Confirm >= 35 mm (> 18 mm intersection)
constexpr uint8_t  DEFAULT_INVERT_CONFIRM_CY = 4U;      // Minimum 4 cycles (20 ms) debounce
constexpr uint32_t DEFAULT_INVERT_FALLBACK_MS = 60U;    // Fallback if encoders are unattached on bench

// Finish Zone (300 x 300 mm box). The stop point is computed from section A so the
// robot is CENTRED in the box (equal margin front/rear) after the brake slide:
//   rear  = E + slide - (SENSOR + REAR)       front = E + slide + (FRONT - SENSOR)
//   rear margin == front margin  ->  E = (300 + 2*SENSOR + REAR - FRONT)/2 - slide
constexpr float    FINISH_BOX_MM             = 300.0f;
constexpr float    DEFAULT_FINISH_SOLID_MM   = 80.0f;   // Continuous 11111 > 80 mm => solid finish box
constexpr float    DEFAULT_FINISH_ENTER_MM   =
    (FINISH_BOX_MM + 2.0f * SENSOR_FROM_AXLE_MM + ROBOT_REAR_FROM_AXLE - ROBOT_FRONT_FROM_AXLE) * 0.5f
    - BRAKE_SLIDE_MM;
constexpr float    FINISH_MARGIN_EACH_SIDE_MM =
    (FINISH_BOX_MM - (ROBOT_FRONT_FROM_AXLE + ROBOT_REAR_FROM_AXLE)) * 0.5f;
static_assert(ROBOT_FRONT_FROM_AXLE + ROBOT_REAR_FROM_AXLE < FINISH_BOX_MM,
              "Xe dai hon o dich 300 mm - kiem tra lai muc A");
constexpr float    DEFAULT_FINISH_BORDER_MIN = 10.0f;   // Min entry border thickness (18 mm line)
constexpr float    DEFAULT_FINISH_FAR_MIN_MM = 160.0f;  // Min distance before far border triggers brake (300mm box)
constexpr float    DEFAULT_FINISH_FAR_MAX_MM = 330.0f;  // Past 330mm with no far border => open T-bar, abort & U-turn!
constexpr uint32_t DEFAULT_FINISH_FALLBACK_MS = 250U;   // Fallback if encoders have no ticks

// Junction turn: drive forward until the AXLE is over the junction centre, then pivot.
constexpr float    JUNCTION_ADVANCE_MM       = SENSOR_FROM_AXLE_MM + 9.0f;  // + half of 18 mm line
constexpr float    JUNCTION_MIN_YAW_DEG      = 45.0f;   // must rotate at least this before accepting line
constexpr float    JUNCTION_MAX_YAW_DEG      = 160.0f;  // give up -> SEARCH
constexpr uint32_t JUNCTION_TIMEOUT_MS       = 1500U;
constexpr float    PIVOT_PWM                 = 12.0f;   // % lenh quay tai cho (~24.7% PWM that sau bu deadzone)
constexpr float    CORNER_HINT_WINDOW_MM     = 120.0f;  // Ghi nho goc vuong/nhon trong 120 mm quang duong
constexpr uint32_t CORNER_HINT_WINDOW_MS     = 600U;    // Fallback thoi gian khi chua co encoder
constexpr float    CORNER_CLEAR_DIST_MM      = 40.0f;   // Di thang giua line >= 40 mm -> xoa corner hint
constexpr float    PEEK_AHEAD_DIST_MM        = 25.0f;   // Di thang nhe 25 mm (> vach 18+-2mm) de phan biet Nga 3 vs Goc 90
constexpr float    START_BOX_EXIT_MAX_MM     = 320.0f;  // Khi dat trong o Start (00000), di thang toi da 320 mm de cham vien
constexpr float    START_BORDER_CROSS_MM     =  55.0f;  // Di thang xuyen vien duoi o Start 55 mm (tranh re doc theo vien o)
constexpr float    DEFAULT_TRACK_FINISH_ARM  = 5600.0f; // v5: do tu flight_log (R500 o 4524mm -> qua het R500 + canh tren moi mo khoa!)
constexpr float    FINISH_CENTER_ADV_MM      =  220.0f; // v5: mat S3&S4 vao long o trang -> tien thang 220mm bang Encoder -> dung giua o 300mm!

// Obstacle Detection (VL53L1X TOF400C + BFD-1000 NEAR/SLP) & Bypass Avoidance
constexpr uint16_t DEFAULT_OBS_TRIGGER_MM    = 180U;    // ToF distance (from front) that starts the manoeuvre
constexpr uint16_t OBS_NEAR_ASSUMED_MM       = 40U;     // assumed distance when only NEAR fires
constexpr float    OBS_RADIUS_MM             = 15.0f;   // half-diagonal of 20x20 box (14.1) rounded up
constexpr float    OBS_LATERAL_MARGIN_MM     = 35.0f;   // extra side clearance beyond robot half-width
constexpr float    OBS_PASS_MARGIN_MM        = 30.0f;   // extra forward clearance before turning back
constexpr float    OBS_TURN_DEG              = 45.0f;   // heading used for out-leg and in-leg
constexpr float    OBS_PIVOT_LEAD_DEG        = 4.0f;    // stop pivot this early (inertia)
constexpr float    OBS_YAW_KP                = 1.2f;    // % PWM per degree heading error on straight legs
constexpr float    DEFAULT_OBS_PWM           = 12.0f;   // % lenh tren doan thang ne vat can (~24.7% PWM that)
constexpr uint32_t DEFAULT_OBS_TIMEOUT_MS    = 3000U;   // whole manoeuvre budget (line-out time < this)
constexpr uint32_t OBS_SCAN_WAIT_MS          = 90U;     // max wait for a fresh ToF sample when scanning a side
// Required lateral offset of the robot centre line from the obstacle centre:
constexpr float    OBS_LATERAL_MM            = ROBOT_WIDTH_MM * 0.5f + OBS_RADIUS_MM + OBS_LATERAL_MARGIN_MM;

// VL53L1X
constexpr uint8_t  DEFAULT_TOF_ROI           = 8U;      // ROI 8x8 SPAD (16 = full 27 deg FoV). Narrow -> fewer floor hits
constexpr uint32_t TOF_STALE_MS              = 100U;    // reading older than this is ignored
constexpr uint32_t TOF_RETRY_IDLE_MS         = 2000U;   // re-init attempt period while IDLE

// Sensor weights from S1 (far-left) to S5 (far-right)
constexpr float LINE_WEIGHTS[5] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };

enum FinishDetectMode : uint8_t {
    FINISH_MODE_SOLID  = 0U,  // Solid black finish pad
    FINISH_MODE_BORDER = 1U,  // Hollow 300x300 mm framed box
    FINISH_MODE_AUTO   = 2U   // Solid always; border only when route plan or finish_arm_mm is configured
};

struct RuntimeConfig {
    // Motor parameters
    float    pwm_max_percent;
    float    pwm_deadzone;       // 0 = no deadzone compensation
    bool     motor_l_invert;
    bool     motor_r_invert;
    bool     wheel_pid_enabled;  // true: closed-loop PI theo encoder RPM cho tung banh
    float    wheel_max_rpm;
    float    wheel_kp;
    float    wheel_ki;

    // Encoder parameters
    float    enc_cpr;
    float    wheel_diameter_mm;
    bool     enc_l_invert;
    bool     enc_r_invert;

    // Sensor polarity (BFD-1000)
    bool     line_active_high;
    bool     slp_active_high;
    bool     near_active_high;
    bool     ignore_s5;          // v5: bo qua S5, chay thuan 4 mat S1..S4

    // PID & State machine parameters
    float    base_pwm;
    float    kp;
    float    ki;
    float    kd;
    float    pivot_pwm;

    float    gap_hold_dist_mm;
    uint32_t gap_timeout_ms;
    uint32_t search_timeout_ms;  // 0 = khong dung khi mat line (che do tune)

    float    invert_confirm_mm;
    uint8_t  invert_confirm_cycles;

    uint8_t  finish_mode;        // FinishDetectMode
    bool     finish_stop_enabled;
    float    finish_solid_mm;
    float    finish_enter_mm;
    float    finish_arm_mm;
    uint32_t finish_fallback_ms;

    // Route plan (junction actions 'S','L','R')
    char     route_plan[ROUTE_PLAN_MAX_LEN + 1U];

    // VL53L1X & Obstacle Avoidance
    bool     tof_enabled;
    bool     ignore_obs_sensors; // true: bo qua SLP/NEAR khi test do line khong gan vat can
    uint8_t  tof_roi;
    uint16_t obs_trigger_mm;
    bool     obs_avoid_enabled;  // false: immediate Short-Brake; true: bypass manoeuvre
    int8_t   obs_avoid_side;     // preferred side: -1 = Left, +1 = Right (other side tried if blocked)
    float    obs_pwm;
    uint32_t obs_timeout_ms;

    // OLED Display
    bool     oled_enabled;
    bool     oled_sh1106;        // false: SSD1306 (col offset 0); true: SH1106 (col offset 2)

    // Telemetry & Simulation options
    bool     log_enabled;
    bool     sim_bench_motors;   // true: spin motors during sim; false: dry-run (STBY=0)
};

extern RuntimeConfig g_cfg;

inline void config_set_route(const char* plan) {
    uint8_t n = 0U;
    if (plan != nullptr) {
        for (const char* p = plan; *p != '\0' && n < ROUTE_PLAN_MAX_LEN; ++p) {
            char c = *p;
            if (c >= 'a' && c <= 'z') c = static_cast<char>(c - 'a' + 'A');
            if (c == 'S' || c == 'L' || c == 'R') {
                g_cfg.route_plan[n++] = c;
            }
        }
    }
    g_cfg.route_plan[n] = '\0';
}

inline void config_init_defaults() {
    g_cfg.pwm_max_percent       = DEFAULT_PWM_MAX_PERCENT;
    g_cfg.pwm_deadzone          = CAL_PWM_DEADZONE;
    g_cfg.motor_l_invert        = CAL_MOTOR_L_INVERT;
    g_cfg.motor_r_invert        = CAL_MOTOR_R_INVERT;
    g_cfg.wheel_pid_enabled     = false;  // bat true trong RUN_ONLY_64K de giu host_test tuong thich
    g_cfg.wheel_max_rpm         = DEFAULT_WHEEL_MAX_RPM;
    g_cfg.wheel_kp              = DEFAULT_WHEEL_KP;
    g_cfg.wheel_ki              = DEFAULT_WHEEL_KI;

    g_cfg.enc_cpr               = CAL_ENC_CPR;
    g_cfg.wheel_diameter_mm     = CAL_WHEEL_DIAM_MM;
    g_cfg.enc_l_invert          = CAL_ENC_L_INVERT;
    g_cfg.enc_r_invert          = CAL_ENC_R_INVERT;

    g_cfg.line_active_high      = CAL_LINE_ACTIVE_HIGH;
    g_cfg.slp_active_high       = CAL_SLP_ACTIVE_HIGH;
    g_cfg.near_active_high      = CAL_NEAR_ACTIVE_HIGH;
    g_cfg.ignore_s5             = false;

    g_cfg.base_pwm              = DEFAULT_BASE_PWM;
    g_cfg.kp                    = DEFAULT_KP;
    g_cfg.ki                    = DEFAULT_KI;
    g_cfg.kd                    = DEFAULT_KD;
    g_cfg.pivot_pwm             = PIVOT_PWM;

    g_cfg.gap_hold_dist_mm      = DEFAULT_GAP_HOLD_DIST_MM;
    g_cfg.gap_timeout_ms        = DEFAULT_GAP_TIMEOUT_MS;
    g_cfg.search_timeout_ms     = DEFAULT_SEARCH_TIMEOUT_MS;

    g_cfg.invert_confirm_mm     = DEFAULT_INVERT_CONFIRM_MM;
    g_cfg.invert_confirm_cycles = DEFAULT_INVERT_CONFIRM_CY;

    g_cfg.finish_mode           = static_cast<uint8_t>(FINISH_MODE_AUTO);
    g_cfg.finish_stop_enabled   = true;
    g_cfg.finish_solid_mm       = DEFAULT_FINISH_SOLID_MM;
    g_cfg.finish_enter_mm       = DEFAULT_FINISH_ENTER_MM;
    g_cfg.finish_arm_mm         = DEFAULT_FINISH_ARM_MM;
    g_cfg.finish_fallback_ms    = DEFAULT_FINISH_FALLBACK_MS;

    config_set_route(DEFAULT_ROUTE_PLAN);

    g_cfg.tof_enabled           = true;
    g_cfg.ignore_obs_sensors    = false;
    g_cfg.tof_roi               = DEFAULT_TOF_ROI;
    g_cfg.obs_trigger_mm        = DEFAULT_OBS_TRIGGER_MM;
    g_cfg.obs_avoid_enabled     = DEFAULT_OBS_AVOID_ENABLED;
    g_cfg.obs_avoid_side        = (DEFAULT_OBS_PREFERRED_SIDE < 0) ? -1 : 1;
    g_cfg.obs_pwm               = DEFAULT_OBS_PWM;
    g_cfg.obs_timeout_ms        = DEFAULT_OBS_TIMEOUT_MS;

    g_cfg.oled_enabled          = true;
    g_cfg.oled_sh1106           = false;

    g_cfg.log_enabled           = false;
    g_cfg.sim_bench_motors      = false;
}
