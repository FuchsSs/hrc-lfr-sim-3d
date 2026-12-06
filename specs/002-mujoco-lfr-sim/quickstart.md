# Quickstart: HRC LFR Sim (3D MuJoCo)

Verify and run the 3D simulator, firmware bridge, 2D Track Editor, and headless CLI tools.

---

## 1. Environment Setup (`sim/.venv`)

Create the isolated Python 3.12 virtual environment and install dependencies:

```bash
cd /home/fuchs/Documents/HRC_LINE_FOLLOWER
python3 -m venv sim/.venv
sim/.venv/bin/pip install --upgrade pip
sim/.venv/bin/pip install -r sim/requirements.txt
```

Quick import check:

```bash
sim/.venv/bin/python -c "import mujoco, mujoco.studio, mujoco_studio_wasm, fastapi, pydantic; print(mujoco.__version__)"
```

---

## 2. Build the Firmware v5 Shared Library (`libhrc_v5_fw.so`)

Compile the unmodified `HRC_2026_Official_Working_v5_4EyeLog` C++ sources with the mock STM32/Arduino HAL:

```bash
bash sim/scripts/build_fw_bridge.sh
```

Expected output artifact: `sim/build/libhrc_v5_fw.so` (0 compiler errors).

---

## 3. Run the Verification Test Suite

Run all 5 `pytest` suites (firmware C ABI, BFD-1000 glare/ambient optics, 6 mm speed bump dynamics, VL53L1X obstacle detection, and headless `>= 10x` run):

```bash
sim/.venv/bin/pytest -v sim/tests/
```

---

## 4. Launch MuJoCo Studio 3D Simulator (Sidecar)

Ensure `sim/tracks/active.json` exists (defaults to `hrc_2026_full.json`), then launch the Studio daemon:

```bash
bash sim/scripts/launch_studio.sh
```

- Check daemon health: `curl -s http://localhost:8765/_studio/status` (must show `"ok": true` across scene, messages, `sim_plugin`, `viewer_plugin`).
- Open the printed MuJoCo Studio URL in your browser to interact with:
  - **3D Viewport**: Live 3D robot, textured mat, 6 mm speed bumps, obstacles/penalty props, ToF laser cone, speed-colored trajectory ribbon, and chassis scrape markers.
  - **Dear ImGui + ImPlot Panels**: Simulation controls (`Start/Pause/Reset`, speed, track selector), 5-eye BFD-1000 analog + bit gauges, live Optics/Robot-3D/Firmware tuning sliders, and real-time 3D physics charts (centrifugal vs. max grip, L/R wheel slip, 5-eye bump height $z_i$, motor torque/PWM).

---

## 5. Launch the 2D Track Editor (Hot-Reloads Studio)

In a second terminal, start the FastAPI 2D Field Editor on port `8766`:

```bash
sim/.venv/bin/uvicorn sim.editor_web.server:app --host 0.0.0.0 --port 8766
```

Open `http://localhost:8766`:
- Draw straight lines (`Shift` snaps 15°), arcs ($R \ge 100$ mm), freehand segments, dashed gaps (`dash_mm` / `gap_mm`), invert zones, Start/Finish markers (`thin_line`, `border_box`, `solid_box`), drag-and-drop `SpeedBumpGroup`s, `Obstacle`s / `penalty_prop`s, lamps, and surface gloss/friction.
- Clicking **Save & Activate** writes `sim/tracks/<name>.json` and updates `sim/tracks/active.json`, triggering an immediate 3D hot-reload in MuJoCo Studio.

---

## 6. Headless Batch Sweeps & SysID CLI

### Batch Parameter Sweep (`>= 10x` realtime)
Sweep firmware parameters (`base_pwm`, `kp`, `kd`, etc.) across one or more tracks and export `RunResult` + 3D physics summaries to CSV:

```bash
sim/.venv/bin/python -m sim.cli batch \
  --tracks sim/tracks/oval_basic.json sim/tracks/hrc_2026_full.json \
  --base-pwm 10 14 18 \
  --kp 6 8 10 \
  --kd 3 4 6 \
  --out sim/build/batch_results.csv
```

### System Identification (SysID) Against Hardware Logs
Fit motor torque/resistance/deadzone and tire friction $\mu$ to `motor_tune_log.csv` and `flight_log_dump.csv` and print steady-state velocity RMSE:

```bash
sim/.venv/bin/python -m sim.cli sysid \
  --motor-log motor_tune_log.csv \
  --flight-log flight_log_dump.csv
```
