# Research & Architecture Decisions: HRC LFR Sim (3D MuJoCo)

**Feature**: `002-mujoco-lfr-sim` | **Date**: 2026-12-06

## 1. 3D MuJoCo Rigid-Body Physics vs. 2D Kinematic Simulation

- **Decision**: Use **MuJoCo >= 4.0.1** (`1000 Hz`, `dt = 0.001 s`) rigid-body physics as the primary simulator, replacing any 2D-only differential-drive kinematics.
- **Rationale**:
  - HRC 2026 introduces **3D mechanical challenges** that 2D kinematics cannot capture: clusters of three `100 × 18 × 6 mm` speed bumps spaced `100 mm` apart, chassis ground-clearance (`10 mm` nominal) scraping against bumps, front sensor bar pitch oscillation (`h_i` varying vertically during bump impact causing transient line loss), lateral tire slip (`wheel_slip_pct`) when centrifugal force $m v^2 / R$ approaches Coulomb grip $\mu F_z$ on `R100` curves, and `50 Hz` VL53L1X ToF cone raycasting against `Ø20×50 mm` / `20×20×50 mm` obstacles and `300 mm` off-line penalty props.
  - Headless MuJoCo stepping for a minimal rigid-body robot (~12 DOFs, 1 plane + 3–15 simple geoms) runs in ~20–60 µs per `1 ms` step on Linux x86_64, comfortably exceeding `>= 10x` realtime (`< 100 µs/step` budget) for CLI batch sweeps while preserving full 3D contact dynamics.
- **Alternatives Rejected**: Pure 2D Python/JS kinematic stepper (like `rnest-lfr-sim` alone) — rejected because it cannot simulate 6 mm bump bounce, chassis scrape, load transfer, or 3D specular reflection geometry.

## 2. Parametric `mujoco.MjSpec` Model Generation (No CAD Required)

- **Decision**: Build the entire 3D robot, textured PVC track mat, speed bumps, obstacles, penalty props, and lights programmatically using **`mujoco.MjSpec`** (`sim/core/mjcf_builder.py`), with optional custom STL chassis mesh attachment.
- **Rationale**:
  - No 3D CAD exists for the robot (`spec.md` assumption); all exact dimensions live in `HRC_2026_Official_Working_v5_4EyeLog/firmware_bluepill_f103c8/include/config.h`:
    - Track width (`ROBOT_TRACK_WIDTH_MM`): `135.0 mm`
    - Max chassis width (`ROBOT_WIDTH_MM`): `165.0 mm`
    - Front edge from axle (`ROBOT_FRONT_FROM_AXLE`): `145.0 mm`
    - Rear edge from axle (`ROBOT_REAR_FROM_AXLE`): `60.0 mm`
    - Sensor bar from axle (`SENSOR_FROM_AXLE_MM`): `130.0 mm`
    - Wheel diameter (`CAL_WHEEL_DIAM_MM`): `40.0 mm` (radius `20.0 mm`)
  - `mujoco.MjSpec` enforces programmatic API construction (avoiding brittle raw XML string concatenation), supports live parameter mutation (e.g., slider changes to `mass_g`, `com_x_mm`, `sensor_height_mm`, `friction_mu`) followed by `spec.compile()`, and supports named binding (`data.body("chassis")`, `data.site("s1")`, etc.) without deprecated `mj_name2id` lookups.
  - Explicit inertial properties (`mass`, `pos` for CoM offset, diagonal inertia tensor) are assigned on the `chassis` body and each `wheel_l` / `wheel_r` cylinder so `mujoco-audit` mass/inertia checks pass cleanly. The front caster is modeled as a low-friction (`sliding_friction ~ 0.005`) contact sphere positioned to support the front overhang at the configured chassis clearance (`10 mm` default).
- **Alternatives Rejected**: Hand-authored static XML with `string.format()` — rejected per `spec_editing` rules and poor support for dynamic track obstacle/bump counts.

## 3. Unmodified Firmware v5 Shared Library Shim (`libhrc_v5_fw.so`)

- **Decision**: Compile the untouched firmware files (`controller.cpp`, `encoder.cpp`, `line_sensor.cpp`, `motor.cpp`, `tof_sensor.cpp`) with `g++ -std=gnu++17 -O2 -shared -fPIC -DRUN_ONLY_64K` against a minimal STM32F103/Arduino mock HAL (`sim/fw_bridge/mock_hal/`), exposing a flat C ABI (`sim/fw_bridge/fw_bridge.h`) loaded via Python `ctypes`.
- **Rationale**:
  - Reading `motor.cpp`, `encoder.cpp`, `line_sensor.cpp`, and `controller.h` confirms that the firmware already contains built-in virtual injection hooks:
    - `line_sensor_set_sim(bool enable, uint8_t s_mask_left_to_right, bool slp, bool near_obs)`
    - `tof_set_sim(bool enable, uint16_t dist_mm)`
    - `encoder_set_sim_mode(bool enable)` & `encoder_sim_step_mm(float delta_l_mm, float delta_r_mm, uint32_t dt_ms)`
    - `controller_init()`, `controller_start(bool enable_motors)`, `controller_stop()`, `controller_update(uint32_t dt_ms, uint32_t now_ms)`, `controller_get_telemetry()`
  - Register-level accesses inside `motor.cpp` and `encoder.cpp` (`RCC->APB2ENR`, `RCC->APB1ENR`, `RCC->CFGR`, `GPIOB->CRL`, `GPIOA->CRL/ODR`, `TIM2/3/4->CR1/PSC/ARR/SMCR/CCMR1/CCER/CCR1/CCR2/CNT/EGR`, `HAL_RCC_GetPCLK1Freq()`) are isolated to `init`/drive routines and can be backed by lightweight POD structs in `mock_hal/stm32f1xx.h`.
  - Capturing `digitalWrite(PB12..PB15, PB0)` inside `mock_hal/Arduino.h` lets `sim_hal_shim.cpp` decode the exact TB6612FNG truth table (`IN1=L, IN2=L` -> `COAST`; `IN1=H, IN2=L` -> `FWD`; `IN1=L, IN2=H` -> `REV`; `IN1=H, IN2=H` -> `BRAKE` with `applied_pwm = 0` during `motor_brake()`), preserving exact deadzone compensation and Short-Brake behavior.
  - Exposing `FwConfigPatchC` writes directly into `g_cfg` (`RuntimeConfig`), satisfying User Story 1 Acceptance 2 without rebuilding `.so`.
- **Alternatives Rejected**: Re-implementing the FSM in Python — rejected because it would diverge from real STM32 firmware edge cases (`CORNER_HINT`, `PEEK_AHEAD_DIST_MM`, `AV_*` 10-phase obstacle bypass, `FINISH_CENTER_ADV_MM`).

## 4. BFD-1000 Glossy PVC Specular Glare, Ambient IR & Height-Dependent Optics

- **Decision**: Model each of the 5 BFD-1000 eyes (`s1..s5`, nominal pitch `16 mm`, `130 mm` forward of axle) via `mujoco.mj_ray` down from each site along its local `-Z` axis, combined with 1 px/mm track albedo lookup, Blinn-Phong specular glare, ambient IR leakage, Gaussian sensor noise, and per-eye comparator hysteresis.
- **Rationale**:
  - Real BFD-1000 modules emit modulated/continuous 940 nm IR from a TCRT5000-style emitter-phototransistor pair and output a digital bit via an LM393 comparator against a physical potentiometer threshold.
  - When a glossy PVC banner (`SurfaceOptics.glossiness > 0`) is lit by overhead halogen/sunlight lamps (`LightingEnv.lamps` with `ir_ratio > 0`), the specular half-vector $\mathbf{h} = \text{normalize}(\mathbf{l} + \mathbf{v})$ aligned with the floor/bump normal $\mathbf{n}$ injects reflected IR flux:
    $$I_{\text{spec}, i} = \sum_k I_{k,\text{IR}} \cdot \text{atten}(d_k) \cdot \text{glossiness} \cdot \max(0, \mathbf{n}_i \cdot \mathbf{h}_k)^{\alpha}$$
    where $\alpha$ maps `shininess` (`16..256`). Even over matte-black tape (`albedo ~ 0.05`), sufficient specular glare pushes the phototransistor voltage past the comparator threshold, causing **glare false-white** (`black_bit = 0`).
  - As sensor height $h_i$ increases (from `sensor_height_mm` slider or pitching over a `6 mm` speed bump), the emitter return signal falls off approximately as $1 / (1 + (h_i / h_0)^2)$ while unshielded `ambient_ir` leakage increases with clearance, drifting the effective switching point.
  - Averaging the rasterized `1 px = 1 mm` albedo across a circular/Gaussian IR spot footprint whose radius scales with $h_i$ captures soft edges and speed-bump surface color (`black` vs `white` bumps).
  - **VL53L1X (TOF400C)**: Updated every `20 ms` (`50 Hz`) using a multi-ray cone cast (`5`–`9` rays across `tof_roi` FoV from `tof_vl53` site up to `1300 mm` Short Mode limit), returning the minimum hit distance + Gaussian range noise (`~2 mm`), matching `DEFAULT_TOF_ROI = 8` (`~13.5°` half-angle / narrow floor-rejection cone).

## 5. DC Motor + TB6612 + 2S LiPo Model & 3D Physics Metrics

- **Decision**: Implement an electromechanical drivetrain model (`sim/core/motor_model.py`) paired with full 3D contact/kinematic extraction (`sim/core/physics_metrics.py`).
- **Rationale**:
  - **Drivetrain**: Real hardware uses 6 V, 500 RPM nominal brushed DC gearmotors (freewheel speed scaled by `DEFAULT_PWM_MAX_PERCENT = 78%` -> `DEFAULT_WHEEL_MAX_RPM = 350 RPM` on 2S LiPo `7.4–8.4 V`, `CAL_PWM_DEADZONE = 15%`). Using armature resistance $R_a$, torque constant $K_t$, back-EMF constant $K_e$, battery internal resistance $R_{\text{bat}}$ (`V_bus = V_oc - (I_L + I_R) R_bat`), and TB6612 modes:
    - `FWD` / `REV`: $V_{\text{eff}} = \text{sign} \cdot \text{duty} \cdot V_{\text{bus}}$, $I_a = (V_{\text{eff}} - K_e \omega) / R_a$, $\tau = K_t I_a - \tau_{\text{coulomb}}$
    - `BRAKE` (Short-Brake, `IN1=IN2=H`): motor terminals shorted ($V_{\text{eff}} = 0$), yielding strong electromagnetic braking torque $\tau = -K_t (K_e \omega / R_a)$ consistent with `BRAKE_SLIDE_MM = 20 mm`!
    - `COAST` (`IN1=IN2=L`): open circuit ($I_a = 0$), only viscous/bearing drag acts on the wheel.
  - **3D Physics Metrics**: Extracted each step via named access (`data.contact`, `mj_contactForce`, `data.cvel`, `data.energy`):
    - Normal forces $F_{z,L}, F_{z,R}, F_{z,\text{caster}}$ from contact normal impulses
    - Longitudinal wheel slip `%`: $|v_{\text{wheel\_rim}} - v_{\text{contact}}| / \max(|v_{\text{wheel\_rim}}|, v_{\min}) \times 100$
    - Centrifugal demand $F_c = m \cdot v \cdot |\omega_z|$ vs. lateral tire friction capacity $F_{\text{grip,max}} = \mu (F_{z,L} + F_{z,R})$ and `grip_utilization_pct`
    - Attitude (`roll_deg`, `pitch_deg`, `yaw_deg`, `gyro_dps`)
    - Per-eye `sensor_heights_mm[5]`, `bump_max_dz_mm`, and `chassis_scrape` / `scrape_force_n` from chassis/sensor-bar contact pairs against floor or speed bumps
    - `motor_torque_nm[2]`, `motor_current_a[2]`, `battery_v`, `kinetic_energy_j`
  - **SysID**: `sim/cli.py sysid` fits motor constants ($K_t, R_a, \tau_{\text{coulomb}}$) and tire friction $\mu$ using `scipy.optimize` / `mujoco.sysid` against `motor_tune_log.csv` (`time_s,state,raw,sensors,err,hint,pwm_L_pct,pwm_R_pct,dist_mm,params`) and `flight_log_dump.csv`, targeting `<= 10%` steady-state velocity RMSE (`SC-003`).

## 6. MuJoCo Studio Sidecar + Web 2D Track Editor Architecture

- **Decision**: Separate **3D simulation/inspection** into **MuJoCo Studio Sidecar** (`sim/studio_app/`) and **2D track authoring** into a dedicated **FastAPI Web Editor** (`sim/editor_web/`, port `8766`), connected via `sim/tracks/active.json`.
- **Rationale**:
  - **MuJoCo Studio Sidecar (`mujoco>=4.0.1`)**: Provides native WASM 3D viewport + Dear ImGui/ImPlot docking panels out of the box via `studiod.py`. Following `mujoco-studio-sidecar` best practices:
    - `SimPlugin` loads `MjSpec` with `self.handle.set_model(spec, watch=[ACTIVE_TRACK_PATH])` and handles `HotReloadEvent` via `self.handle.reload()` whenever `active.json` changes.
    - `ViewerPlugin` renders Dear ImGui controls (Start/Pause/Reset, Speed, Track selector), 5-eye BFD-1000 analog + bit bars showing threshold & glare, ToF indicator, Firmware State + HRC 2026 score, Live Tuning sliders (Optics, Robot 3D, Firmware `g_cfg`), and ImPlot graphs (centrifugal vs. max grip, L/R slip, 5-eye $z_i$ over bumps, motor torque/PWM, tracking error) plus `viewer.extra_geoms` 3D overlays (ToF laser cone, speed-colored trajectory ribbon, scrape/collision markers).
  - **Web 2D Editor (`sim/editor_web/`)**: Inspired by `rnest-lfr-sim`, a dark-theme 2D HTML5 canvas (`1 px = 1 mm`) lets the user draw/edit tracks in `<= 15 min` (`SC-004`): straight lines (Shift 15° snap), arcs ($R \ge 100$ mm), freehand pen, erase, dashed segments, invert zones, start/finish markers (`thin_line`, `border_box`, `solid_box`), drag-and-drop speed bump groups (`100×18×6 mm × 3 @ 100 mm`), obstacles (`Ø20×50` / `20×20×50` + penalty props), lamps, and surface optics. Saving writes `sim/tracks/<name>.json` and updates `sim/tracks/active.json`, instantly hot-reloading MuJoCo Studio's 3D scene.
