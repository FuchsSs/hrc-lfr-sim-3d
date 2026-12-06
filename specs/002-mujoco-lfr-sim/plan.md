# Implementation Plan: HRC LFR Sim — MuJoCo 3D Line-Follower Simulator

**Branch**: `002-mujoco-lfr-sim` | **Date**: 2026-12-06 | **Spec**: [spec.md](file:///home/fuchs/Documents/HRC_LINE_FOLLOWER/specs/002-mujoco-lfr-sim/spec.md)

**Input**: Feature specification from `/specs/002-mujoco-lfr-sim/spec.md`

## Summary

Build a 3D physics-accurate Hardware-in-the-Loop (HIL) simulator for the HRC 2026 STM32F103C8T6 (`HRC_2026_Official_Working_v5_4EyeLog`) line-following robot without modifying any production firmware logic. The architecture compiles the untouched C++ firmware (`src/*.cpp`) into a native shared library (`sim/build/libhrc_v5_fw.so`) via a deterministic STM32/Arduino mock HAL (`sim/fw_bridge/`), couples it at 200 Hz inside a 1000 Hz `mujoco >= 4.0.1` rigid-body simulation built parametrically via `mujoco.MjSpec` (no CAD required), and renders a real-time 3D interactive workspace through **MuJoCo Studio Sidecar** (`SimPlugin` + `ViewerPlugin` with Dear ImGui/ImPlot telemetry and 3D `extra_geoms` overlays) paired with a lightweight FastAPI **2D Track Editor** on port `8766` that hot-reloads `sim/tracks/active.json`. Full 3D physics metrics (normal forces, centrifugal vs. friction grip limit, wheel slip, 5-eye sensor height oscillation over 6 mm speed bumps, chassis scrape detection, motor torque/current, and 2S LiPo sag) plus headless `batch` sweeps (`>= 10x` realtime) and `sysid` calibration against `motor_tune_log.csv` / `flight_log_dump.csv` complete the loop.

## Technical Context

**Language/Version**: Python 3.12 (`sim/.venv`), C++17 (`g++ -std=gnu++17 -O2 -shared -fPIC -DRUN_ONLY_64K`), HTML5/CSS3/ES6 JS (2D Track Editor)  
**Primary Dependencies**: `mujoco>=4.0.1` (verified on `4.1.0`: `mujoco.studio`, `mujoco_studio_wasm`, `mujoco.sysid`), `numpy`, `pillow`, `pydantic>=2.0`, `fastapi`, `uvicorn`, `scipy`, `pytest`  
**Storage**: File-based JSON tracks (`sim/tracks/*.json`, `sim/tracks/active.json`), 1 px/mm rasterized PNG/arrays in memory, CSV batch/SysID outputs, existing hardware logs (`motor_tune_log.csv`, `flight_log_dump.csv`)  
**Testing**: `pytest` (`sim/.venv/bin/pytest -v sim/tests/`) covering `test_fw_bridge.py`, `test_optics.py`, `test_physics_bump.py`, `test_tof_obstacle.py`, `test_headless_run.py`, plus `mujoco-audit` scene checks and live Studio `/_studio/status` verification  
**Target Platform**: Linux desktop/laptop (x86_64, Python 3.12, GCC/G++)  
**Project Type**: Multi-module simulation platform (C++ shared-library firmware shim + Python 3D physics core + MuJoCo Studio Sidecar + FastAPI 2D web editor + headless CLI)  
**Performance Goals**: Interactive MuJoCo Studio UI `>= 1.0x` realtime (1000 Hz physics / 200 Hz firmware, 60 Hz UI snapshots); headless simulation `>= 10x` realtime for batch parameter sweeps  
**Constraints**: Zero modifications inside `HRC_2026_Official_Working_v5_4EyeLog/`; no raw XML string concatenation (must use `mujoco.MjSpec`); no `mj_name2id` in simulation code (use named access/binding); no `import mujoco` inside `.pth` startup hooks; deterministic `dt = 0.001 s` physics and `5 ms` firmware ticks  
**Scale/Scope**: Full 8-challenge HRC 2026 field (up to ~3500×2500 mm at 1 px = 1 mm rasterization), 5-eye BFD-1000 IR array + VL53L1X 50 Hz ToF, 13 firmware FSM states, 10 obstacle-avoidance subphases, 20+ real-time 3D physics telemetry channels

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

Evaluating against [constitution.md](file:///home/fuchs/Documents/HRC_LINE_FOLLOWER/.specify/memory/constitution.md):

1. **Principle I — Hardware Budget & Safety First**:
   - *Pass*: Firmware v5 under `HRC_2026_Official_Working_v5_4EyeLog/` is compiled unmodified with `-DRUN_ONLY_64K`. Physical geometry (`ROBOT_TRACK_WIDTH_MM=135`, `ROBOT_WIDTH_MM=165`, `ROBOT_FRONT_FROM_AXLE=145`, `ROBOT_REAR_FROM_AXLE=60`, `SENSOR_FROM_AXLE_MM=130`, `CAL_WHEEL_DIAM_MM=40`, `CAL_ENC_CPR=808`) and safety caps (`DEFAULT_PWM_MAX_PERCENT=78%`, `CAL_PWM_DEADZONE=15%`) are read directly from `include/config.h` as the single source of truth.
2. **Principle II — Deterministic Real-Time Control (200 Hz)**:
   - *Pass*: `sim_hal_shim.cpp` drives `controller_update(5, now_ms)` strictly every `5 ms` (`5` MuJoCo 1000 Hz steps per firmware tick) using simulated `millis()`/`micros()` with zero wall-clock sleep or drift. Encoder distance (`encoder_sim_step_mm`) is fed directly from physical MuJoCo wheel hinge rotation.
3. **Principle III — Observable & Tunable Over Debug Port**:
   - *Pass*: `fw_bridge.h` exposes full `FwTelemetryC` (matching `ControllerTelemetry` + TB6612 pin states) and `FwConfigPatchC` (live tuning of `g_cfg` fields including `base_pwm`, `kp`, `ki`, `kd`, `pivot_pwm`, `route_plan`, `obs_avoid_enabled`, `finish_mode`) without recompiling `libhrc_v5_fw.so`.
4. **Principle IV — Test-Verified Before Track Deployment**:
   - *Pass*: Five dedicated `pytest` suites verify C ABI bridge fidelity, IR optics/glare physics, 6 mm speed-bump 3D suspension/scrape dynamics, VL53L1X ToF obstacle detection/avoidance, and headless `STOP_FINISH` + `>= 10x` speed, alongside `mujoco-audit` checks.
5. **Principle V — Simplicity & Collaborative Iteration**:
   - *Pass*: Modular separation between `fw_bridge`, `core`, `studio_app`, `editor_web`, and `cli` lets each physical layer (optics, 3D bump mechanics, motor/SysID, firmware tuning) be tuned independently via live UI sliders or swept via CLI.

*Post-Phase-1 Re-check*: All contracts (`contracts/firmware-bridge-api.md`, `contracts/ws-and-track-schema.md`) and data models (`data-model.md`) preserve unmodified `config.h` constants and `200 Hz` deterministic stepping. Zero constitution violations.

## Project Structure

### Documentation (this feature)

```text
specs/002-mujoco-lfr-sim/
├── spec.md                            # Feature specification
├── plan.md                            # This implementation plan
├── research.md                        # Phase 0 technical decisions & physics derivations
├── data-model.md                      # Phase 1 Pydantic schemas & 3D telemetry entities
├── quickstart.md                      # Phase 1 setup, build, Studio, Editor & CLI guide
└── contracts/
    ├── firmware-bridge-api.md         # C ABI contract for libhrc_v5_fw.so
    └── ws-and-track-schema.md         # TrackSpec JSON schema & FastAPI 2D Editor HTTP API
```

### Source Code (repository root)

```text
HRC_2026_Official_Working_v5_4EyeLog/  # READ-ONLY production firmware (never modified)
motor_tune_log.csv                     # Real hardware motor/PWM log for SysID
flight_log_dump.csv                    # Real hardware run telemetry log for SysID & validation

sim/
├── requirements.txt                   # Python dependencies (mujoco>=4.0.1, fastapi, pydantic>=2.0, etc.)
├── .venv/                             # Isolated Python 3.12 virtual environment
├── build/
│   └── libhrc_v5_fw.so                # Compiled shared library of firmware v5 + mock HAL
├── scripts/
│   ├── build_fw_bridge.sh             # Builds sim/build/libhrc_v5_fw.so with g++ -std=gnu++17
│   └── launch_studio.sh               # Launches MuJoCo Studio studiod.py daemon for sim/studio_app/
├── fw_bridge/
│   ├── mock_hal/
│   │   ├── Arduino.h                  # Deterministic millis/micros, pinMode, digitalRead/Write
│   │   ├── stm32f1xx.h                # Dummy TIM2/3/4, GPIOA/B, RCC structs & HAL_RCC_GetPCLK1Freq
│   │   └── Wire.h                     # Stub I2C Wire header if needed by build
│   ├── fw_bridge.h                    # C ABI structs (FwTelemetryC, FwConfigPatchC) & functions
│   └── sim_hal_shim.cpp               # Bridges C ABI to firmware v5 & captures TB6612 pin modes
├── core/
│   ├── __init__.py
│   ├── models.py                      # Pydantic v2 models (TrackSpec, RobotParams, Physics3DMetrics, etc.)
│   ├── track_raster.py                # 1 px = 1 mm albedo, line_mask, and MuJoCo floor RGBA generator
│   ├── mjcf_builder.py                # Parametric mujoco.MjSpec builder (robot, floor, bumps, obstacles, lights)
│   ├── motor_model.py                 # 6V 500 RPM DC motor + TB6612 Short-Brake/Coast + 2S LiPo sag
│   ├── optics.py                      # BFD-1000 IR raycast/glare/ambient model + 50 Hz VL53L1X cone raycast
│   ├── physics_metrics.py             # 3D contact forces, slip, centrifugal/grip, scrape, energy metrics
│   ├── scorer.py                      # HRC 2026 rule scorer (off-line >=3s, penalty props, 4-corner finish)
│   └── fw_ctypes.py                   # ctypes wrapper around sim/build/libhrc_v5_fw.so
├── studio_app/
│   ├── __init__.py
│   ├── messages.py                    # Studio sidecar message payloads (SimSnapshot, TuningCommand, etc.)
│   ├── sim_plugin.py                  # MuJoCo Studio SimPlugin (1000 Hz physics + 200 Hz FW + hot-reload)
│   └── viewer_plugin.py               # Dear ImGui + ImPlot panels & viewer.extra_geoms 3D overlays
├── editor_web/
│   ├── __init__.py
│   ├── server.py                      # FastAPI 2D Field Editor backend (port 8766)
│   ├── index.html                     # Dark-theme 2D canvas editor UI (1 px = 1 mm)
│   ├── style.css                      # Editor styling
│   └── app.js                         # Drawing tools (line, arc, dash, invert, bumps, obstacles, lamps)
├── tracks/
│   ├── oval_basic.json                # Smoke-test oval + 60 mm dashed gap + 300x300 finish box
│   ├── hrc_2026_full.json             # Full 8-challenge HRC 2026 competition field
│   └── active.json                    # Active track watched by MuJoCo Studio for live hot-reload
├── cli.py                             # Headless CLI (`batch` parameter sweeps & `sysid` log fitting)
└── tests/
    ├── test_fw_bridge.py              # C ABI, state transitions, BRAKE/COAST, config hot-patching
    ├── test_optics.py                 # BFD-1000 specular glare, ambient IR drift, height footprint
    ├── test_physics_bump.py           # 6 mm speed bump dynamics, sensor z oscillation, chassis scrape
    ├── test_tof_obstacle.py           # VL53L1X cone range, avoidance trigger, penalty prop contact
    └── test_headless_run.py           # >=10x realtime oval finish, batch & sysid smoke checks
```

**Structure Decision**: Modular multi-package layout under `sim/` alongside read-only `HRC_2026_Official_Working_v5_4EyeLog/`. Separating `fw_bridge/` (C++ ABI), `core/` (pure Python/MuJoCo physics engine with zero UI dependency), `studio_app/` (MuJoCo Studio Sidecar plugins), and `editor_web/` (FastAPI 2D canvas editor) enables `cli.py` and `pytest` to execute headless runs at `>= 10x` realtime while Studio and the 2D Editor share `sim/tracks/active.json` for zero-friction map iteration.

## Complexity Tracking

No constitution violations requiring justification.
