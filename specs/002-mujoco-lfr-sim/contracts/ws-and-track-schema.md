# Contract: Track JSON Schema & 2D Web Editor / Studio Hot-Reload API

**Components**: `sim/tracks/*.json`, `sim/editor_web/server.py` (FastAPI on port `8766`), `sim/studio_app/sim_plugin.py`

---

## 1. TrackSpec JSON Schema (`sim/tracks/*.json`)

Serialized directly from `sim.core.models.TrackSpec` (`model_dump_json(indent=2)`).

```json
{
  "name": "hrc_2026_full",
  "width_mm": 3000,
  "height_mm": 2000,
  "line_width_mm": 18.0,
  "strokes": [
    {
      "kind": "line",
      "points_mm": [[400.0, 400.0], [1600.0, 400.0]],
      "width_mm": 18.0,
      "dash_pattern_mm": null
    },
    {
      "kind": "arc",
      "points_mm": [],
      "width_mm": 18.0,
      "dash_pattern_mm": null,
      "center_mm": [1600.0, 500.0],
      "radius_mm": 100.0,
      "start_deg": -90.0,
      "end_deg": 90.0
    },
    {
      "kind": "dashed",
      "points_mm": [[1400.0, 600.0], [1000.0, 600.0]],
      "width_mm": 18.0,
      "dash_pattern_mm": [40.0, 60.0]
    }
  ],
  "invert_zones": [
    {
      "kind": "rect",
      "cx_mm": 900.0,
      "cy_mm": 1000.0,
      "width_mm": 400.0,
      "height_mm": 260.0,
      "angle_deg": 0.0,
      "points_mm": []
    }
  ],
  "start_zone": {
    "kind": "border_box",
    "cx_mm": 400.0,
    "cy_mm": 400.0,
    "heading_deg": 0.0,
    "width_mm": 300.0,
    "height_mm": 300.0,
    "line_width_mm": 18.0,
    "bar_length_mm": 120.0
  },
  "finish_zone": {
    "kind": "border_box",
    "cx_mm": 400.0,
    "cy_mm": 1400.0,
    "heading_deg": 180.0,
    "width_mm": 300.0,
    "height_mm": 300.0,
    "border_width_mm": 18.0,
    "bar_length_mm": 120.0
  },
  "speed_bumps": [
    {
      "cx_mm": 1100.0,
      "cy_mm": 400.0,
      "heading_deg": 0.0,
      "count": 3,
      "spacing_mm": 100.0,
      "length_mm": 100.0,
      "width_mm": 18.0,
      "height_mm": 6.0,
      "color": "white",
      "rgba": null
    }
  ],
  "obstacles": [
    {
      "shape": "cylinder",
      "role": "track_obstacle",
      "cx_mm": 1800.0,
      "cy_mm": 1200.0,
      "diameter_mm": 20.0,
      "width_mm": 20.0,
      "depth_mm": 20.0,
      "height_mm": 50.0,
      "yaw_deg": 0.0,
      "color": "yellow",
      "penalty_s": 5.0,
      "mass_g": 30.0
    },
    {
      "shape": "box",
      "role": "penalty_prop",
      "cx_mm": 1800.0,
      "cy_mm": 1500.0,
      "diameter_mm": 30.0,
      "width_mm": 30.0,
      "depth_mm": 30.0,
      "height_mm": 50.0,
      "yaw_deg": 0.0,
      "color": "red",
      "penalty_s": 5.0,
      "mass_g": 35.0
    }
  ],
  "optics": {
    "white_albedo": 0.90,
    "black_albedo": 0.06,
    "glossiness": 0.15,
    "shininess": 64.0,
    "friction_mu": 0.85
  },
  "lighting": {
    "ambient_ir": 0.05,
    "lamps": [
      {
        "x_mm": 1500.0,
        "y_mm": 1000.0,
        "z_mm": 1200.0,
        "intensity": 1.0,
        "ir_ratio": 0.35,
        "color_rgb": [1.0, 0.97, 0.92]
      }
    ]
  }
}
```

### Rasterization Rules (`track_raster.py`)
1. Resolution is strictly `1 px = 1 mm`, image dimensions `(height_mm, width_mm)` mapped with `y = 0` at bottom (world `+Y`).
2. Base mat initializes to `optics.white_albedo` (`line_mask = False`).
3. `invert_zones` flip background pixels inside the zone to `optics.black_albedo` (`invert_mask = True`).
4. `strokes`, `start_zone` (`thin_line`, `border_box`, or `solid_box`), and `finish_zone` (`thin_line`, `border_box`, or `solid_box`) paint `optics.black_albedo` outside `invert_mask`, or `optics.white_albedo` inside `invert_mask`.
5. Outputs: `albedo` (`np.float32`, shape `(H, W)`), `line_mask` (`np.bool_`, shape `(H, W)`), and `rgba` (`np.uint8`, shape `(H, W, 4)`) uploaded to MuJoCo floor texture asset.

---

## 2. 2D Web Editor HTTP API (`sim/editor_web/server.py`, Port `8766`)

| Method & Path | Request Body / Params | Response (`200 OK`) | Behavior |
|---|---|---|---|
| `GET /` | — | `text/html` | Serves `index.html` 2D Field Editor UI |
| `GET /api/health` | — | `{"ok": true, "tracks_dir": "..."}` | Health check |
| `GET /api/tracks` | — | `{"tracks": ["oval_basic", "hrc_2026_full", ...], "active": "..."}` | Lists all `.json` track presets in `sim/tracks/` |
| `GET /api/tracks/active` | — | `TrackSpec` JSON | Returns current `sim/tracks/active.json` (or `hrc_2026_full` fallback) |
| `GET /api/tracks/{name}` | Path `name` (alphanumeric/`_`/`-`) | `TrackSpec` JSON | Loads `sim/tracks/{name}.json` (`404` if missing) |
| `POST /api/tracks/{name}` | `TrackSpec` JSON + optional `?activate=true` | `{"saved": true, "name": "...", "activated": true}` | Validates via `TrackSpec`, writes `sim/tracks/{name}.json`; if `activate=true` (default), atomically writes `sim/tracks/active.json` |
| `POST /api/tracks/{name}/activate` | — | `{"activated": true, "name": "..."}` | Copies `sim/tracks/{name}.json` atomically to `sim/tracks/active.json` |
| `GET /api/tracks/{name}/preview.png` | — | `image/png` | Rasterizes track at `1 px/mm` (or scaled preview) for thumbnail inspection |

---

## 3. MuJoCo Studio Hot-Reload & Sidecar Messaging Contract

### File Watch Hot-Reload
- `SimPlugin` registers `self.handle.set_model(spec, watch=[str(ACTIVE_TRACK_PATH)])`.
- When `editor_web` atomically updates `sim/tracks/active.json` (write `.active.json.tmp` -> `os.replace`), MuJoCo Studio's watcher emits `HotReloadEvent`.
- `SimPlugin` intercepts `HotReloadEvent`, calls `self.handle.reload()`, re-rasterizes `active.json`, rebuilds `MjSpec`, resets firmware (`fw_init()`), and notifies `ViewerPlugin`.

### Sidecar Messages (`sim/studio_app/messages.py`)
- **`SimSnapshot`** (`SimPlugin` -> `ViewerPlugin`, emitted at `~30–60 Hz`):
  - `telemetry`: `TelemetryFrame` (`state_name`, `ir_analog[5]`, `black_bits`, `norm_bits`, `tof_mm`, `pwm_left_cmd`, `pwm_right_cmd`, `pwm_left_applied`, `pwm_right_applied`, `left_mode`, `right_mode`, `distance_mm`, `position_error`, `finish_armed`, `color_inverted`, `junction_count`)
  - `physics_3d`: `Physics3DMetrics`
  - `score`: `RunResult` (live running status / final verdict)
  - `track_name`: `str`, `realtime_factor`: `float`, `paused`: `bool`
- **`ControlCommand`** (`ViewerPlugin` -> `SimPlugin`):
  - `action`: `"start" | "pause" | "reset" | "set_speed" | "load_track"`
  - `speed_scale`: `float` (`0.25x .. 4.0x`)
  - `track_name`: `str | None`
- **`TuningCommand`** (`ViewerPlugin` -> `SimPlugin`):
  - `optics`: `{glossiness, shininess, ambient_ir, friction_mu, noise_std}`
  - `robot`: `{sensor_height_mm, mass_g, com_x_mm, chassis_clearance_mm}`
  - `firmware`: `FwConfigPatchC` subset (`base_pwm`, `kp`, `ki`, `kd`, `pivot_pwm`, `obs_avoid_enabled`, `obs_avoid_side`, `finish_mode`, `route_plan`)
