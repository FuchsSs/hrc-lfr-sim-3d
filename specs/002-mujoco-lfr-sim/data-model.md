# Data Model: HRC LFR Sim (3D MuJoCo)

**Feature**: `002-mujoco-lfr-sim` | **Module**: `sim/core/models.py` | **Validation**: Pydantic v2 (`>=2.0`)

All spatial coordinates use a **right-handed millimeter (`mm`)** field frame with origin `(0, 0)` at the bottom-left corner of the competition mat (`+X` right/East, `+Y` up/North on 2D canvas, `+Z` up off the floor in 3D MuJoCo; heading `0° = +X`, `+90° = +Y` CCW), converted to meters (`* 1e-3`) inside `mjcf_builder.py` and `physics_metrics.py`.

---

## 1. Track & Environment Models

### `SurfaceOptics`
Controls floor PVC/banner visual, IR optical, and tire friction properties.

| Field | Type | Default | Constraints / Units | Description |
|---|---|---|---|---|
| `white_albedo` | `float` | `0.90` | `[0.0, 1.0]` | Diffuse IR reflectance of white mat |
| `black_albedo` | `float` | `0.06` | `[0.0, 1.0]` | Diffuse IR reflectance of black tape/print |
| `glossiness` | `float` | `0.15` | `[0.0, 1.0]` | Specular multiplier (`0.0` matte PVC, `1.0` high-gloss vinyl) |
| `shininess` | `float` | `64.0` | `[1.0, 512.0]` | Blinn-Phong specular exponent $\alpha$ |
| `friction_mu` | `float` | `0.85` | `(0.0, 3.0]` | Coulomb sliding friction coefficient between tire and mat |

### `LampSpec` & `LightingEnv`
Defines ambient IR leakage and point/directional light sources with IR spectrum content.

**`LampSpec`**:
| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `x_mm` | `float` | required | `mm` | World X position |
| `y_mm` | `float` | required | `mm` | World Y position |
| `z_mm` | `float` | `1200.0` | `> 50.0` mm | Height above floor |
| `intensity` | `float` | `1.0` | `[0.0, 10.0]` | Luminous/radiant intensity scale |
| `ir_ratio` | `float` | `0.35` | `[0.0, 2.0]` | IR fraction (`~0.1` cool LED, `~0.8` halogen/sunlight) |
| `color_rgb` | `tuple[float, float, float]` | `(1.0, 0.97, 0.92)` | `[0..1]` | Visual lamp RGB color |

**`LightingEnv`**:
| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `ambient_ir` | `float` | `0.05` | `[0.0, 1.0]` | Diffuse unshielded ambient IR offset (causes threshold drift) |
| `lamps` | `list[LampSpec]` | `[LampSpec(1500, 1000, 1500, 1.0, 0.35)]` | — | List of 3D lamps casting both MuJoCo scene light and IR glare |

### `Stroke`
A single track line primitive drawn on the mat.

| Field | Type | Default | Constraints / Units | Description |
|---|---|---|---|---|
| `kind` | `Literal["line", "arc", "polyline", "dashed"]` | `"polyline"` | — | Geometry type |
| `points_mm` | `list[tuple[float, float]]` | `[]` | `mm` | `>= 2` vertices for `line`/`polyline`/`dashed`, or sampled arc points |
| `width_mm` | `float` | `18.0` | `> 0.0` mm | Line tape width (HRC standard: `18.0 mm`) |
| `dash_pattern_mm` | `list[float] \| None` | `None` | `[dash_mm, gap_mm]` (`>0`) | Alternating dash/gap lengths (`None` = solid; `kind=="dashed"` defaults to `[40.0, 60.0]`) |
| `center_mm` | `tuple[float, float] \| None` | `None` | `mm` | Optional parametric arc center `(cx, cy)` |
| `radius_mm` | `float \| None` | `None` | `> 0.0` mm | Optional parametric arc radius $R$ (`>= 100 mm` competition rule) |
| `start_deg` | `float \| None` | `None` | `deg` | Arc start angle (`0° = +X`, CCW) |
| `end_deg` | `float \| None` | `None` | `deg` | Arc end angle |

### `InvertZone`
Rectangular or polygon region where the background becomes black and the track line becomes white.

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `kind` | `Literal["rect", "polygon"]` | `"rect"` | — | Region shape |
| `cx_mm` | `float` | `0.0` | `mm` | Center X (when `rect`) |
| `cy_mm` | `float` | `0.0` | `mm` | Center Y (when `rect`) |
| `width_mm` | `float` | `400.0` | `> 0.0` mm | Box length along local X |
| `height_mm` | `float` | `120.0` | `> 0.0` mm | Box width along local Y |
| `angle_deg` | `float` | `0.0` | `deg` | Orientation in degrees |
| `points_mm` | `list[tuple[float, float]]` | `[]` | `mm` | Vertices when `kind == "polygon"` |

### `ZoneMarker` (Start Zone)
Defines initial robot spawn pose and Start marker graphics.

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `kind` | `Literal["thin_line", "border_box", "solid_box"]` | `"thin_line"` | — | Visual Start marker rendered on mat |
| `cx_mm` | `float` | `400.0` | `mm` | Spawn/center X |
| `cy_mm` | `float` | `1000.0` | `mm` | Spawn/center Y |
| `heading_deg` | `float` | `0.0` | `deg` | Initial robot yaw (`0° = +X`, `90° = +Y`) |
| `width_mm` | `float` | `300.0` | `> 0.0` mm | Box length when `border_box`/`solid_box` |
| `height_mm` | `float` | `300.0` | `> 0.0` mm | Box width when `border_box`/`solid_box` |
| `line_width_mm` | `float` | `18.0` | `> 0.0` mm | Border/cross-line stroke width |
| `bar_length_mm` | `float` | `120.0` | `> 0.0` mm | Cross-bar length when `kind == "thin_line"` |

### `FinishZone`
Defines the target finish line or `300 × 300 mm` HRC 2026 finish box used by both the mat rasterizer and `scorer.py`.

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `kind` | `Literal["thin_line", "border_box", "solid_box"]` | `"border_box"` | — | `thin_line`, `border_box` (hollow 300×300×18 mm frame), or `solid_box` (300×300 mm solid black pad) |
| `cx_mm` | `float` | `2400.0` | `mm` | Center X of finish zone |
| `cy_mm` | `float` | `1000.0` | `mm` | Center Y of finish zone |
| `heading_deg` | `float` | `0.0` | `deg` | Approach orientation |
| `width_mm` | `float` | `300.0` | `> 0.0` mm | Box width (`300 mm` HRC rule) |
| `height_mm` | `float` | `300.0` | `> 0.0` mm | Box length (`300 mm` HRC rule) |
| `border_width_mm` | `float` | `18.0` | `> 0.0` mm | Frame stroke width for `border_box` / `thin_line` |
| `bar_length_mm` | `float` | `120.0` | `> 0.0` mm | Cross-bar length when `kind == "thin_line"` |

### `SpeedBumpGroup`
Cluster of 3D rectangular speed bumps placed along the track (`HRC 2026`: 3 × `100×18×6 mm` spaced `100 mm`).

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `cx_mm` | `float` | required | `mm` | Center X of the first/anchor bump |
| `cy_mm` | `float` | required | `mm` | Center Y of the first/anchor bump |
| `heading_deg` | `float` | `0.0` | `deg` | Track travel direction (`width_mm` along `heading_deg`, `length_mm` perpendicular) |
| `count` | `int` | `3` | `[1, 20]` | Number of bumps in the cluster |
| `spacing_mm` | `float` | `100.0` | `> 0.0` mm | Center-to-center spacing along `heading_deg` |
| `length_mm` | `float` | `100.0` | `> 0.0` mm | Lateral span across the line |
| `width_mm` | `float` | `18.0` | `> 0.0` mm | Width along travel direction |
| `height_mm` | `float` | `6.0` | `> 0.0` mm | Vertical bump height off the floor |
| `color` | `Literal["white", "black", "yellow", "custom"]` | `"white"` | — | Surface color (sets 3D MuJoCo RGBA and IR albedo on top of bump) |
| `rgba` | `tuple[float, float, float, float] \| None` | `None` | `[0..1]` | Optional explicit RGBA override when `color == "custom"` |

### `Obstacle`
3D rigid obstacle placed on the line (for VL53L1X detection/bypass) or off-line penalty prop (`300 mm` lateral offset).

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `shape` | `Literal["cylinder", "box"]` | `"cylinder"` | — | 3D collision & visual primitive |
| `role` | `Literal["track_obstacle", "penalty_prop"]` | `"track_obstacle"` | — | `track_obstacle` triggers ToF/avoidance; `penalty_prop` incurs HRC rule collision penalty |
| `cx_mm` | `float` | required | `mm` | World X center |
| `cy_mm` | `float` | required | `mm` | World Y center |
| `diameter_mm` | `float` | `20.0` | `> 0.0` mm | Cylinder diameter |
| `width_mm` | `float` | `20.0` | `> 0.0` mm | Box X width |
| `depth_mm` | `float` | `20.0` | `> 0.0` mm | Box Y depth |
| `height_mm` | `float` | `50.0` | `> 0.0` mm | Vertical height |
| `yaw_deg` | `float` | `0.0` | `deg` | Box yaw |
| `color` | `Literal["yellow", "white", "red", "black"]` | `"yellow"` | — | Visual RGBA color |
| `penalty_s` | `float` | `5.0` | `>= 0.0` s | Penalty seconds added when `role == "penalty_prop"` is contacted |
| `mass_g` | `float` | `30.0` | `> 0.0` g | Prop mass |

### `TrackSpec`
Top-level serialized track file (`sim/tracks/*.json`, `sim/tracks/active.json`).

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `name` | `str` | `"hrc_track"` | — | Human-readable track name |
| `width_mm` | `int` | `3000` | `[300, 12000]` mm | Field X dimension (raster width in px at 1 px/mm) |
| `height_mm` | `int` | `2000` | `[300, 12000]` mm | Field Y dimension (raster height in px at 1 px/mm) |
| `line_width_mm` | `float` | `18.0` | `> 0.0` mm | Default stroke width |
| `strokes` | `list[Stroke]` | `[]` | — | Line segments, arcs, polylines, dashed segments |
| `invert_zones` | `list[InvertZone]` | `[]` | — | Inverted color zones (black mat / white line) |
| `start_zone` | `ZoneMarker` | default | — | Robot spawn pose & Start marker |
| `finish_zone` | `FinishZone` | default | — | Finish line or 300×300 mm finish box |
| `speed_bumps` | `list[SpeedBumpGroup]` | `[]` | — | 3D speed bump clusters |
| `obstacles` | `list[Obstacle]` | `[]` | — | 3D obstacles and penalty props |
| `optics` | `SurfaceOptics` | default | — | Mat glossiness, albedo, friction (alias `"surface"` accepted) |
| `lighting` | `LightingEnv` | default | — | Ambient IR and 3D lamps |

---

## 2. Robot, Optics & Physics Models

### `RobotParams`
Parametric chassis, sensor, and electrical configuration (geometry defaults aligned with `config.h`).

| Field | Type | Default | Units | Description |
|---|---|---|---|---|
| `track_width_mm` | `float` | `135.0` | `mm` | `ROBOT_TRACK_WIDTH_MM` |
| `robot_width_mm` | `float` | `165.0` | `mm` | `ROBOT_WIDTH_MM` |
| `front_from_axle_mm` | `float` | `145.0` | `mm` | `ROBOT_FRONT_FROM_AXLE` |
| `rear_from_axle_mm` | `float` | `60.0` | `mm` | `ROBOT_REAR_FROM_AXLE` |
| `sensor_from_axle_mm` | `float` | `130.0` | `mm` | `SENSOR_FROM_AXLE_MM` |
| `wheel_diam_mm` | `float` | `40.0` | `mm` | `CAL_WHEEL_DIAM_MM` |
| `wheel_width_mm` | `float` | `12.0` | `mm` | Tire contact cylinder width |
| `enc_cpr` | `float` | `808.0` | `ticks/rev` | `CAL_ENC_CPR` |
| `mass_g` | `float` | `550.0` | `g` | Total robot mass |
| `com_x_mm` | `float` | `30.0` | `mm` | CoM forward offset from rear drive axle |
| `com_z_mm` | `float` | `28.0` | `mm` | CoM height above floor |
| `sensor_height_mm` | `float` | `9.0` | `mm` | Nominal height of `s1..s5` IR emitters above floor |
| `sensor_pitch_mm` | `float` | `16.0` | `mm` | Center-to-center spacing between `s1..s5` |
| `chassis_clearance_mm` | `float` | `10.0` | `mm` | Lowest chassis underbelly Z clearance above floor |
| `caster_x_mm` | `float` | `115.0` | `mm` | Front caster X offset forward of rear axle |
| `caster_radius_mm` | `float` | `6.0` | `mm` | Front caster sphere radius |
| `caster_friction` | `float` | `0.02` | `[0.0, 0.5]` | Low-friction caster sliding coefficient |
| `tof_x_mm` | `float` | `140.0` | `mm` | `tof_vl53` X offset forward of rear axle |
| `tof_z_mm` | `float` | `26.0` | `mm` | `tof_vl53` height above floor |
| `tof_roi` | `int` | `8` | `4..16` | `DEFAULT_TOF_ROI` SPAD window (`8` -> ~13.5° FoV) |
| `tof_max_mm` | `float` | `1200.0` | `mm` | VL53L1X Short Mode max range |
| `tof_noise_mm` | `float` | `2.0` | `mm` | VL53L1X measurement noise std-dev |
| `sensor_thresholds` | `list[float]` | `[0.45]*5` | `[0, 1]` | Per-eye BFD-1000 comparator potentiometer thresholds |
| `sensor_hysteresis` | `float` | `0.04` | `[0, 0.25]` | Comparator hysteresis band |
| `sensor_noise_std` | `float` | `0.015` | `[0, 0.2]` | Gaussian IR analog noise std-dev |
| `battery_v_nominal` | `float` | `7.4` | `V` | 2S LiPo nominal voltage |
| `battery_v_full` | `float` | `8.2` | `V` | 2S LiPo full charge voltage |
| `battery_internal_r_ohm` | `float` | `0.12` | `Ω` | Internal pack + trace resistance (voltage sag) |
| `motor_no_load_rpm_6v` | `float` | `500.0` | `RPM` | Unloaded motor speed at 6.0 V |
| `motor_stall_torque_nm_6v` | `float` | `0.22` | `N·m` | Stall torque per wheel at 6.0 V |
| `motor_armature_r_ohm` | `float` | `2.8` | `Ω` | Armature winding resistance |
| `motor_gear_damping` | `float` | `2.0e-4` | `N·m·s/rad` | Viscous gearhead drag |
| `pwm_deadzone_pct` | `float` | `15.0` | `%` | `CAL_PWM_DEADZONE` |
| `custom_stl_path` | `str \| None` | `None` | — | Optional visual chassis STL path |

### `Physics3DMetrics`
Real-time 3D rigid-body diagnostics computed at `1000 Hz` and downsampled to telemetry (`50–200 Hz`).

| Field | Type | Units | Description |
|---|---|---|---|
| `mass_kg` | `float` | `kg` | Total compiled robot mass |
| `com_mm` | `tuple[float, float, float]` | `mm` | Instantaneous world CoM `(x, y, z)` |
| `inertia_diag` | `tuple[float, float, float]` | `kg·m²` | Chassis principal moments `[Ixx, Iyy, Izz]` |
| `normal_force_l_n` | `float` | `N` | Left wheel vertical contact force $F_{z,L}$ |
| `normal_force_r_n` | `float` | `N` | Right wheel vertical contact force $F_{z,R}$ |
| `normal_force_caster_n` | `float` | `N` | Front caster vertical contact force $F_{z,\text{caster}}$ |
| `wheel_slip_l_pct` | `float` | `%` | Left tire longitudinal slip ratio `[0..100+]` |
| `wheel_slip_r_pct` | `float` | `%` | Right tire longitudinal slip ratio `[0..100+]` |
| `lateral_force_n` | `float` | `N` | Total lateral tire friction reaction |
| `centrifugal_force_n` | `float` | `N` | Instantaneous lateral demand $m \cdot v \cdot |\omega_z|$ |
| `max_grip_n` | `float` | `N` | Available drive-axle friction $\mu (F_{z,L} + F_{z,R})$ |
| `grip_utilization_pct` | `float` | `%` | `100 * centrifugal_force_n / max(max_grip_n, 1e-6)` |
| `roll_deg` | `float` | `deg` | Chassis roll angle |
| `pitch_deg` | `float` | `deg` | Chassis pitch angle (spikes over 6 mm bumps) |
| `yaw_deg` | `float` | `deg` | Chassis heading angle |
| `gyro_dps` | `tuple[float, float, float]` | `deg/s` | Body angular velocity `(wx, wy, wz)` |
| `sensor_heights_mm` | `list[float]` | `mm` | Per-eye `s1..s5` `mj_ray` vertical clearance $h_i$ |
| `bump_max_dz_mm` | `float` | `mm` | Peak vertical sensor excursion `max(|h_i - sensor_height_mm|)` |
| `chassis_scrape` | `bool` | — | True if chassis/sensor-bar geoms contact floor or speed bump |
| `scrape_force_n` | `float` | `N` | Contact normal force of chassis/sensor-bar scrape |
| `motor_torque_nm` | `tuple[float, float]` | `N·m` | Electromagnetic + brake torque `(tau_L, tau_R)` |
| `motor_current_a` | `tuple[float, float]` | `A` | Armature current `(I_L, I_R)` |
| `battery_v` | `float` | `V` | Loaded 2S LiPo terminal voltage |
| `kinetic_energy_j` | `float` | `J` | MuJoCo total translational + rotational KE |

---

## 3. Simulation Telemetry & Scoring Models

### `TelemetryFrame`
Per-tick snapshot emitted at firmware rate (`200 Hz` / downsampled for UI & logging).

| Field | Type | Units | Description |
|---|---|---|---|
| `sim_time_s` | `float` | `s` | Simulation clock |
| `x_mm` | `float` | `mm` | Rear-axle center world X |
| `y_mm` | `float` | `mm` | Rear-axle center world Y |
| `z_mm` | `float` | `mm` | Rear-axle center world Z |
| `yaw_deg` | `float` | `deg` | Robot yaw |
| `speed_mm_s` | `float` | `mm/s` | Linear axle velocity |
| `state` | `int` | `enum` | `FwRobotState` (`0..12`) |
| `state_name` | `str` | — | Human-readable state string (e.g., `"FOLLOW"`, `"GAP_HOLD"`, `"STOP_FINISH"`) |
| `raw_bits` | `int` | `5-bit` | Raw GPIO pin mask (`bit0=S1 .. bit4=S5`) |
| `black_bits` | `int` | `5-bit` | Comparator black-surface mask (`bit0=S1 .. bit4=S5`) |
| `norm_bits` | `int` | `5-bit` | Polarity- & invert-normalized line mask |
| `ir_analog` | `list[float]` | `[0..1+]` | Raw optical phototransistor signals for `S1..S5` (includes glare) |
| `tof_mm` | `int` | `mm` | Latest `VL53L1X` reading (`65535` if out of range) |
| `distance_mm` | `float` | `mm` | Firmware encoder distance `distance_mm` |
| `position_error` | `float` | `[-2..+2]` | Firmware weighted error |
| `pwm_left_cmd` | `float` | `%` | Firmware logical PWM command L |
| `pwm_right_cmd` | `float` | `%` | Firmware logical PWM command R |
| `pwm_left_applied` | `float` | `%` | Deadzone-compensated TIM4 duty L |
| `pwm_right_applied` | `float` | `%` | Deadzone-compensated TIM4 duty R |
| `left_mode` | `int` | `0..3` | `0=COAST, 1=FWD, 2=REV, 3=BRAKE` |
| `right_mode` | `int` | `0..3` | `0=COAST, 1=FWD, 2=REV, 3=BRAKE` |
| `color_inverted` | `bool` | — | Firmware inverted-zone state |
| `junction_count` | `int` | — | Full-width junctions counted |
| `finish_armed` | `bool` | — | Firmware finish latch state |
| `physics` | `Physics3DMetrics` | — | Embedded 3D physics snapshot |

### `RunResult`
HRC 2026 competition evaluation summary returned by `scorer.py` and `cli.py batch`.

| Field | Type | Units | Description |
|---|---|---|---|
| `valid` | `bool` | — | `true` iff robot finished inside finish box without disqualification |
| `finish_reason` | `str` | — | `"STOP_FINISH"`, `"OFF_LINE_TIMEOUT"`, `"FLIPPED_OR_OOB"`, `"OBSTACLE_STOP"`, `"TIMEOUT"`, etc. |
| `elapsed_time_s` | `float` | `s` | Raw run time from start to `STOP_FINISH` (or failure) |
| `penalty_time_s` | `float` | `s` | Added penalty seconds (e.g., `+5.0 s` per penalty prop collision) |
| `bonus_time_s` | `float` | `s` | Bonus deductions if applicable |
| `final_time_s` | `float` | `s` | `elapsed_time_s + penalty_time_s - bonus_time_s` |
| `inside_finish_box` | `bool` | — | True iff all 4 chassis corners project inside the `300×300 mm` `FinishZone` |
| `corners_inside_count` | `int` | `0..4` | Count of chassis footprint corners inside the finish box |
| `offline_duration_max_s` | `float` | `s` | Longest continuous duration with `norm_bits == 0` (`>= 3.0 s` -> DQ) |
| `penalty_hits` | `int` | `count` | Distinct penalty prop collisions detected in MuJoCo contacts |
| `obstacle_hits` | `int` | `count` | Collisions with on-track obstacles |
| `scrape_count` | `int` | `count` | Number of discrete chassis scrape events |
| `max_slip_pct` | `float` | `%` | Peak tire slip observed |
| `max_grip_utilization_pct` | `float` | `%` | Peak centrifugal-to-grip ratio |
| `bump_max_dz_mm` | `float` | `mm` | Peak sensor bar vertical bounce over bumps |
| `distance_mm` | `float` | `mm` | Total encoder distance reported by firmware |
| `realtime_factor` | `float` | `x` | `sim_time_s / wall_time_s` achieved during run |
