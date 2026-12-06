"""Simulation-side MuJoCo Studio plugin for HRC 2026 3D Line Follower."""

from __future__ import annotations

import math
from pathlib import Path
import time
import traceback
from typing import Any

import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio import sim as studio_sim
import numpy as np

from sim.core import (
    DrivetrainModel,
    FW_STATE_STOP_FINISH,
    FW_STATE_STOP_LOST,
    FirmwareBridge,
    FinishZone,
    LightingEnv,
    Physics3DMetrics,
    PhysicsMetricsExtractor,
    RobotParams,
    RunScorer,
    SceneHandles,
    SensorOpticsModel,
    Stroke,
    SurfaceOptics,
    TrackRaster,
    TrackSpec,
    ZoneMarker,
    build_mj_spec,
    rasterize_track,
)
from sim.core.sensor_lab import measure_sensor_sweep

SIM_DIR = Path(__file__).resolve().parent.parent
TRACKS_DIR = SIM_DIR / "tracks"
ACTIVE_TRACK_PATH = TRACKS_DIR / "active.json"
ROBOT_CONFIG_PATH = TRACKS_DIR / "robot.json"


def _builtin_default_track() -> TrackSpec:
    """Fallback track used only when sim/tracks/active.json is not present yet."""
    return TrackSpec(
        name="builtin_oval",
        width_mm=2200,
        height_mm=1400,
        line_width_mm=18.0,
        strokes=[
            Stroke(kind="line", points_mm=[(320.0, 350.0), (1400.0, 350.0)], width_mm=18.0),
            Stroke(
                kind="arc",
                center_mm=(1400.0, 675.0),
                radius_mm=325.0,
                start_deg=-90.0,
                end_deg=90.0,
                width_mm=18.0,
            ),
            Stroke(kind="line", points_mm=[(1400.0, 1000.0), (1050.0, 1000.0)], width_mm=18.0),
            Stroke(
                kind="dashed",
                points_mm=[(1050.0, 1000.0), (910.0, 1000.0)],
                width_mm=18.0,
                dash_pattern_mm=[40.0, 60.0],
            ),
            Stroke(kind="line", points_mm=[(910.0, 1000.0), (550.0, 1000.0)], width_mm=18.0),
            Stroke(
                kind="arc",
                center_mm=(550.0, 825.0),
                radius_mm=175.0,
                start_deg=90.0,
                end_deg=270.0,
                width_mm=18.0,
            ),
            Stroke(kind="line", points_mm=[(550.0, 650.0), (1000.0, 650.0)], width_mm=18.0),
        ],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=420.0, cy_mm=350.0, heading_deg=0.0),
        finish_zone=FinishZone(kind="solid_box", cx_mm=1150.0, cy_mm=650.0, heading_deg=0.0),
        optics=SurfaceOptics(glossiness=0.12, friction_mu=0.85),
        lighting=LightingEnv(ambient_ir=0.04),
    )


def _extract_preview_lines(track: TrackSpec | None) -> tuple[tuple[float, float, float, float], ...]:
    if track is None:
        return ()
    segs: list[tuple[float, float, float, float]] = []
    for st in track.strokes:
        pts = st.points_mm
        if st.kind == "arc" and st.center_mm is not None and st.radius_mm is not None:
            cx, cy = st.center_mm
            r = float(st.radius_mm)
            a0 = float(st.start_deg or 0.0)
            a1 = float(st.end_deg or 90.0)
            steps = max(6, min(24, int(abs(a1 - a0) / 8.0) + 1))
            pts = [
                (cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / steps)),
                 cy + r * math.sin(math.radians(a0 + (a1 - a0) * k / steps)))
                for k in range(steps + 1)
            ]
        for i in range(len(pts) - 1):
            segs.append((float(pts[i][0]), float(pts[i][1]), float(pts[i + 1][0]), float(pts[i + 1][1])))
            if len(segs) >= 350:
                return tuple(segs)
    return tuple(segs)


def _list_available_tracks() -> tuple[str, ...]:
    if not TRACKS_DIR.is_dir():
        return ("builtin_oval",)
    files = sorted(p.name for p in TRACKS_DIR.glob("*.json"))
    if "active.json" in files:
        files.remove("active.json")
        files.insert(0, "active.json")
    return tuple(files) if files else ("builtin_oval",)


class SimPlugin(plugin.SimPlugin):
    """Simulation-thread Studio plugin driving 1 kHz MuJoCo + 200 Hz real v5 firmware."""

    # Class-level defaults survive hot reload
    selected_track_file: str = "active.json"
    _track: TrackSpec | None = None
    _robot: RobotParams = RobotParams()
    _cached_raster: TrackRaster | None = None
    _cached_raster_key: tuple[str, float, float] | None = None
    _handles: SceneHandles | None = None

    _drivetrain: DrivetrainModel | None = None
    _optics: SensorOpticsModel | None = None
    _metrics_ext: PhysicsMetricsExtractor | None = None
    _scorer: RunScorer | None = None
    _fw: FirmwareBridge | None = None
    _fw_loaded: bool = False
    _status_note: str = ""

    # Runtime stepping & pacing
    _paused: bool = False
    _speed_mult: float = 1.0
    _single_steps: int = 0
    _sim_time_s: float = 0.0
    _wall_accum_s: float = 0.0
    _last_wall_s: float = 0.0
    _last_emit_wall_s: float = 0.0
    _rt_factor: float = 1.0
    _reset_on_post_model: bool = True
    _last_track_mtime: float = 0.0
    _last_robot_mtime: float = 0.0
    _preview_lines: tuple[tuple[float, float, float, float], ...] = ()

    # Wheel & latest sensor/firmware state
    _last_wl_rad: float = 0.0
    _last_wr_rad: float = 0.0
    _last_ir_analog: tuple[float, ...] = (0.5, 0.5, 0.5, 0.5, 0.5)
    _last_ir_glare: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    _last_heights_mm: tuple[float, ...] = (9.0, 9.0, 9.0, 9.0, 9.0)
    _last_tof_mm: int = 0xFFFF
    _last_metrics: Physics3DMetrics = Physics3DMetrics()
    _last_scrape_pos_m: tuple[float, float, float] | None = None
    _last_collision_pos_m: tuple[float, float, float] | None = None
    _last_fw_state: int = 0
    _last_fw_state_name: str = "IDLE"
    _last_raw_bits: int = 0
    _last_black_bits: int = 0
    _last_norm_bits: int = 0
    _last_dist_mm: float = 0.0
    _last_pos_err: float = 0.0
    _last_pid_out: float = 0.0
    _last_pwm_l_cmd: float = 0.0
    _last_pwm_r_cmd: float = 0.0
    _last_pwm_l_app: float = 0.0
    _last_pwm_r_app: float = 0.0
    _last_l_mode: int = 0
    _last_r_mode: int = 0
    _last_inverted: bool = False
    _last_junc_cnt: int = 0
    _last_finish_armed: bool = False
    _run_done: bool = False
    _finish_reason: str = "RUNNING"

    # Firmware tuning cache (applied on init/reset/hot-tune)
    _fw_base_pwm: float = 10.0
    _fw_kp: float = 8.0
    _fw_kd: float = 4.0
    _fw_pivot_pwm: float = 12.0
    _fw_obs_avoid: bool = False
    _fw_route_plan: str = ""
    _fw_cfg_synced_from_so: bool = False

    # Robot / optics override flags across reloads
    _pending_robot_override: bool = False
    _override_sensor_h_mm: float = 9.0
    _override_mass_g: float = 550.0
    _override_com_x_mm: float = 30.0
    _override_friction_mu: float = 0.85

    def _resolve_track_path(self) -> Path | None:
        if self.selected_track_file and self.selected_track_file != "builtin_oval":
            p = TRACKS_DIR / self.selected_track_file
            if p.is_file():
                return p
        if ACTIVE_TRACK_PATH.is_file():
            return ACTIVE_TRACK_PATH
        return None

    def _load_track_spec(self) -> tuple[TrackSpec, list[str]]:
        path = self._resolve_track_path()
        watch: list[str] = []
        if ACTIVE_TRACK_PATH.is_file():
            watch.append(str(ACTIVE_TRACK_PATH))
        if ROBOT_CONFIG_PATH.is_file():
            watch.append(str(ROBOT_CONFIG_PATH))
            rmtime = ROBOT_CONFIG_PATH.stat().st_mtime
            if rmtime != self._last_robot_mtime and not self._pending_robot_override:
                try:
                    self._robot = RobotParams.model_validate_json(ROBOT_CONFIG_PATH.read_text(encoding="utf-8"))
                    self._last_robot_mtime = rmtime
                    self._reset_on_post_model = True
                except Exception as exc:  # pylint: disable=broad-exception-caught
                    self._status_note = f"robot.json err: {exc}"
        if path is not None and path.is_file():
            if str(path) not in watch:
                watch.append(str(path))
            mtime = path.stat().st_mtime
            file_changed = (mtime != self._last_track_mtime) or (self._track is None)
            if file_changed:
                raw_json = path.read_text(encoding="utf-8")
                self._track = TrackSpec.model_validate_json(raw_json)
                self._last_track_mtime = mtime
                self._preview_lines = _extract_preview_lines(self._track)
                if not self._pending_robot_override:
                    # Fresh track load from editor or selector resets pose & overrides
                    self._override_friction_mu = float(self._track.optics.friction_mu)
                    self._reset_on_post_model = True
            return self._track, watch

        if self._track is None:
            self._track = _builtin_default_track()
            self._preview_lines = _extract_preview_lines(self._track)
        return self._track, watch

    def _ensure_fw(self) -> None:
        if self._fw is None:
            try:
                self._fw = FirmwareBridge()
                self._fw_loaded = True
                self._status_note = ""
            except Exception as exc:  # pylint: disable=broad-exception-caught
                self._fw = None
                self._fw_loaded = False
                self._status_note = f"FW bridge unavailable: {exc}"
                return

        if not self._fw_cfg_synced_from_so:
            self._fw.init()
            cfg = self._fw.get_config()
            self._fw_base_pwm = float(cfg.base_pwm)
            self._fw_kp = float(cfg.kp)
            self._fw_kd = float(cfg.kd)
            self._fw_pivot_pwm = float(cfg.pivot_pwm)
            self._fw_obs_avoid = bool(cfg.obs_avoid_enabled)
            self._fw_route_plan = cfg.route_plan.decode("ascii", errors="ignore")
            self._fw_cfg_synced_from_so = True

    def _apply_fw_patch(self) -> None:
        if self._fw is None:
            return
        patch: dict[str, Any] = {
            "base_pwm": self._fw_base_pwm,
            "kp": self._fw_kp,
            "kd": self._fw_kd,
            "pivot_pwm": self._fw_pivot_pwm,
            "obs_avoid_enabled": self._fw_obs_avoid,
            "route_plan": self._fw_route_plan,
        }
        if self._track is not None and self._track.finish_zone.kind == "border_box":
            # Ensure border_box finish works smoothly even when route_plan is empty
            patch["finish_mode"] = 1
        self._fw.patch_config(**patch)

    def _reset_runtime_state(self, model: mujoco.MjModel, data: mujoco.MjData, reset_pose: bool) -> None:
        if reset_pose:
            mujoco.mj_resetData(model, data)
            mujoco.mj_forward(model, data)
            self._sim_time_s = 0.0
            self._last_scrape_pos_m = None
            self._last_collision_pos_m = None
            self._run_done = False
            self._finish_reason = "RUNNING"

        assert self._handles is not None
        self._drivetrain = DrivetrainModel(self._robot)
        self._optics = SensorOpticsModel(model, self._handles)
        self._metrics_ext = PhysicsMetricsExtractor(model, self._handles)
        self._scorer = RunScorer(model, self._handles)

        self._ensure_fw()
        if self._fw is not None and (reset_pose or self._last_fw_state == 0):
            self._fw.init()
            self._apply_fw_patch()
            self._fw.start(enable_motors=True)
            tel = self._fw.get_telemetry()
            self._sync_fw_fields(tel)

        self._last_wl_rad = float(data.joint("wheel_left_joint").qpos[0])
        self._last_wr_rad = float(data.joint("wheel_right_joint").qpos[0])
        self._last_metrics = self._metrics_ext.extract(data)
        self._wall_accum_s = 0.0
        self._last_wall_s = time.perf_counter()

    def _sync_fw_fields(self, tel: Any) -> None:
        self._last_fw_state = int(tel.state)
        self._last_fw_state_name = tel.state_name.decode("ascii", errors="replace")
        self._last_raw_bits = int(tel.raw_bits)
        self._last_black_bits = int(tel.black_bits)
        self._last_norm_bits = int(tel.norm_bits)
        self._last_dist_mm = float(tel.distance_mm)
        self._last_pos_err = float(tel.position_error)
        self._last_pid_out = float(tel.pid_out)
        self._last_pwm_l_cmd = float(tel.pwm_left_cmd)
        self._last_pwm_r_cmd = float(tel.pwm_right_cmd)
        self._last_pwm_l_app = float(tel.pwm_left_applied)
        self._last_pwm_r_app = float(tel.pwm_right_applied)
        self._last_l_mode = int(tel.left_mode)
        self._last_r_mode = int(tel.right_mode)
        self._last_inverted = bool(tel.color_inverted)
        self._last_junc_cnt = int(tel.junction_count)
        self._last_finish_armed = bool(tel.finish_armed)

    @messages.handler
    def on_load_model(self, event: messages.LoadModelEvent) -> bool:
        if event.path:
            return False
        track, watch = self._load_track_spec()
        if self._pending_robot_override:
            self._robot = self._robot.model_copy(
                update={
                    "sensor_height_mm": self._override_sensor_h_mm,
                    "mass_g": self._override_mass_g,
                    "com_x_mm": self._override_com_x_mm,
                }
            )
            track.optics.friction_mu = self._override_friction_mu
            self._pending_robot_override = False
        else:
            self._override_sensor_h_mm = float(self._robot.sensor_height_mm)
            self._override_mass_g = float(self._robot.mass_g)
            self._override_com_x_mm = float(self._robot.com_x_mm)
            self._override_friction_mu = float(track.optics.friction_mu)

        raster_key = (
            track.model_dump_json(exclude={"optics", "lighting", "speed_bumps", "obstacles"}),
            float(track.optics.white_albedo),
            float(track.optics.black_albedo),
        )
        if self._cached_raster is None or self._cached_raster_key != raster_key:
            self._cached_raster = rasterize_track(track)
            self._cached_raster_key = raster_key

        spec, handles = build_mj_spec(track, self._robot, raster=self._cached_raster)
        self._handles = handles
        self.handle.set_model(spec, watch=watch)
        return True

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        if self._handles is None:
            return
        reset_pose = self._reset_on_post_model
        self._reset_on_post_model = False
        try:
            self._reset_runtime_state(event.model, event.data, reset_pose=reset_pose)
            self._emit_snapshot(event.model, event.data, force=True)
        except Exception as exc:  # pylint: disable=broad-exception-caught
            self._status_note = f"Init error: {exc}\n{traceback.format_exc(limit=3)}"

    @messages.handler
    def on_hot_reload(self, event: messages.HotReloadEvent) -> None:
        if self in event.plugins:
            self._cached_raster = None
            self.handle.reload()

    @messages.handler
    def on_reset(self, event: messages.ResetEvent) -> None:
        del event
        if self.handle.model is not None and self.handle.data is not None and self._handles is not None:
            self._reset_runtime_state(self.handle.model, self.handle.data, reset_pose=True)
            self._emit_snapshot(self.handle.model, self.handle.data, force=True)

    @messages.handler
    def on_request_pause(self, event: messages.RequestPauseEvent) -> None:
        self._paused = event.pause_state != studio_sim.PauseState.UNPAUSED

    @messages.handler
    def on_step_control_snapshot(self, snapshot: messages.StepControlSnapshot) -> None:
        self._paused = snapshot.pause_state != studio_sim.PauseState.UNPAUSED
        if snapshot.speed > 0.0:
            self._speed_mult = float(snapshot.speed) / 100.0

    @messages.handler
    def on_single_step(self, event: messages.SingleStepEvent) -> None:
        del event
        self._single_steps += 1

    @messages.handler
    def on_sim_command(self, event: user_messages.SimCommandEvent) -> None:
        act = event.action
        if act == "start":
            if self._run_done and self.handle.model is not None and self.handle.data is not None:
                self._reset_runtime_state(self.handle.model, self.handle.data, reset_pose=True)
            self._paused = False
            self._last_wall_s = time.perf_counter()
            self.handle.dispatch(
                messages.RequestPauseEvent(pause_state=studio_sim.PauseState.UNPAUSED)
            )
        elif act == "pause":
            self._paused = True
            self.handle.dispatch(
                messages.RequestPauseEvent(pause_state=studio_sim.PauseState.NORMAL_PAUSED)
            )
        elif act == "reset":
            self.handle.dispatch(messages.ResetEvent())
        elif act == "reload_track":
            self._cached_raster = None
            self._last_track_mtime = 0.0
            self._reset_on_post_model = True
            self.handle.reload()
        if self.handle.model is not None and self.handle.data is not None:
            self._emit_snapshot(self.handle.model, self.handle.data, force=True)

    @messages.handler
    def on_track_select(self, event: user_messages.TrackSelectEvent) -> None:
        self.selected_track_file = event.track_name
        self._cached_raster = None
        self._last_track_mtime = 0.0
        self._pending_robot_override = False
        self._reset_on_post_model = True
        self.handle.reload()

    @messages.handler
    def on_playback_speed(self, event: user_messages.PlaybackSpeedEvent) -> None:
        self._speed_mult = max(0.05, min(10.0, float(event.speed_mult)))
        pause_enum = (
            studio_sim.PauseState.NORMAL_PAUSED
            if self._paused
            else studio_sim.PauseState.UNPAUSED
        )
        self.handle.send_to_viewer(
            messages.StepControlSnapshot(pause_state=pause_enum, speed=self._speed_mult * 100.0)
        )

    @messages.handler
    def on_set_robot_pose(self, event: user_messages.SetRobotPoseEvent) -> None:
        model = self.handle.model
        data = self.handle.data
        if model is None or data is None or self._handles is None:
            return
        qpos_addr = int(model.joint("chassis_freejoint").qposadr[0])
        wheel_r = self._robot.wheel_diam_mm / 2000.0
        yaw_rad = math.radians(float(event.heading_deg))
        data.qpos[qpos_addr : qpos_addr + 3] = [float(event.x_mm) * 0.001, float(event.y_mm) * 0.001, wheel_r]
        data.qpos[qpos_addr + 3 : qpos_addr + 7] = [math.cos(yaw_rad * 0.5), 0.0, 0.0, math.sin(yaw_rad * 0.5)]
        data.qvel[:] = 0.0
        data.ctrl[:] = 0.0
        mujoco.mj_forward(model, data)
        if event.reset_firmware:
            self._reset_runtime_state(model, data, reset_pose=False)
        self._status_note = f"Placed robot at ({event.x_mm:.0f}, {event.y_mm:.0f}) mm, {event.heading_deg:.0f} deg"
        self._emit_snapshot(model, data, force=True)

    @messages.handler
    def on_run_sensor_sweep(self, event: user_messages.RunSensorSweepEvent) -> None:
        if self._track is None:
            return
        try:
            res = measure_sensor_sweep(
                robot=self._robot,
                optics=self._track.optics,
                lighting=self._track.lighting,
                line_width_mm=float(event.line_width_mm),
            )
            rows = tuple(
                (
                    r.name,
                    r.height_mm,
                    r.min_ir,
                    r.min_1023,
                    r.max_1023,
                    r.contrast,
                    r.snr_db,
                    r.edge_sensitivity_per_mm,
                    r.recommended_threshold,
                    r.status,
                )
                for r in res.eyes
            )
            self.handle.send_to_viewer(
                user_messages.SensorSweepSnapshot(line_width_mm=res.line_width_mm, rows=rows)
            )
        except Exception as exc:  # pylint: disable=broad-exception-caught
            self._status_note = f"Sensor sweep err: {exc}"

    @messages.handler
    def on_apply_recommended_thresholds(self, event: user_messages.ApplyRecommendedThresholdsEvent) -> None:
        if event.thresholds:
            self._robot = self._robot.model_copy(update={"sensor_thresholds": list(event.thresholds)})
            if self.handle.model is not None and self.handle.data is not None:
                self._emit_snapshot(self.handle.model, self.handle.data, force=True)

    @messages.handler
    def on_optics_config(self, snapshot: user_messages.OpticsConfig) -> None:
        if self._track is not None:
            self._track.optics.glossiness = float(np.clip(snapshot.glossiness, 0.0, 1.0))
            self._track.lighting.ambient_ir = float(np.clip(snapshot.ambient_ir, 0.0, 1.0))
        self._robot = self._robot.model_copy(
            update={"sensor_noise_std": float(np.clip(snapshot.noise_std, 0.0, 0.2))}
        )

    @messages.handler
    def on_robot_config(self, snapshot: user_messages.RobotConfig) -> None:
        self._override_sensor_h_mm = float(np.clip(snapshot.sensor_height_mm, 1.5, 40.0))
        self._override_mass_g = float(np.clip(snapshot.mass_g, 100.0, 3000.0))
        self._override_com_x_mm = float(np.clip(snapshot.com_x_mm, -50.0, 120.0))
        self._override_friction_mu = float(np.clip(snapshot.friction_mu, 0.1, 3.0))
        self._pending_robot_override = True
        self._reset_on_post_model = False
        self.handle.reload()

    @messages.handler
    def on_firmware_config(self, snapshot: user_messages.FirmwareConfig) -> None:
        self._fw_base_pwm = float(snapshot.base_pwm)
        self._fw_kp = float(snapshot.kp)
        self._fw_kd = float(snapshot.kd)
        self._fw_pivot_pwm = float(snapshot.pivot_pwm)
        self._fw_obs_avoid = bool(snapshot.obs_avoid_enabled)
        self._fw_route_plan = str(snapshot.route_plan)[:24]
        self._apply_fw_patch()

    def _compute_eye_glare(self, data: mujoco.MjData) -> tuple[float, ...]:
        if self._track is None:
            return (0.0,) * 5
        surface = self._track.optics
        lighting = self._track.lighting
        gloss = float(surface.glossiness)
        if gloss <= 1e-4 or not lighting.lamps:
            return (0.0,) * 5
        shininess = float(surface.shininess)
        g_vals: list[float] = []
        for idx in range(1, 6):
            p = data.site(f"s{idx}").xpos
            hx, hy = float(p[0]), float(p[1])
            spec = 0.0
            for lamp in lighting.lamps:
                lx = lamp.x_mm * 0.001 - hx
                ly = lamp.y_mm * 0.001 - hy
                lz = lamp.z_mm * 0.001
                dist2 = lx * lx + ly * ly + lz * lz
                if dist2 < 1e-6 or lz <= 0.0:
                    continue
                inv_d = 1.0 / math.sqrt(dist2)
                l_hat_x, l_hat_y, l_hat_z = lx * inv_d, ly * inv_d, lz * inv_d
                hvz = l_hat_z + 1.0
                h_norm2 = l_hat_x * l_hat_x + l_hat_y * l_hat_y + hvz * hvz
                if h_norm2 < 1e-12:
                    continue
                n_dot_h = hvz / math.sqrt(h_norm2)
                if n_dot_h > 0.0:
                    irrad = lamp.intensity * lamp.ir_ratio * l_hat_z / (0.25 if dist2 < 0.25 else dist2)
                    spec += gloss * (n_dot_h ** shininess) * irrad * 2.2
            g_vals.append(spec)
        return tuple(g_vals)

    def _step_one_control_cycle(self, model: mujoco.MjModel, data: mujoco.MjData) -> str | None:
        assert self._optics is not None
        assert self._drivetrain is not None
        assert self._metrics_ext is not None
        assert self._scorer is not None
        assert self._track is not None

        reading = self._optics.sample_all(
            data,
            self._sim_time_s,
            surface=self._track.optics,
            lighting=self._track.lighting,
            robot=self._robot,
        )
        self._last_ir_analog = tuple(float(v) for v in reading.ir_analog)
        self._last_ir_glare = self._compute_eye_glare(data)
        self._last_heights_mm = tuple(float(v) for v in reading.sensor_heights_mm)
        self._last_tof_mm = int(reading.tof_mm)

        cur_wl = float(data.joint("wheel_left_joint").qpos[0])
        cur_wr = float(data.joint("wheel_right_joint").qpos[0])
        wheel_r_mm = self._robot.wheel_diam_mm * 0.5
        dl_mm = (cur_wl - self._last_wl_rad) * wheel_r_mm
        dr_mm = (cur_wr - self._last_wr_rad) * wheel_r_mm
        self._last_wl_rad = cur_wl
        self._last_wr_rad = cur_wr

        if self._fw is not None:
            slp_hit = len(self._metrics_ext.active_obstacle_gids) > 0
            tel = self._fw.step(
                s_mask_lr=reading.s_mask_lr,
                slp=slp_hit,
                near_obs=False,
                tof_mm=reading.tof_mm,
                delta_l_mm=dl_mm,
                delta_r_mm=dr_mm,
                dt_ms=5,
            )
            self._sync_fw_fields(tel)

        last_motor = None
        for _ in range(5):
            omega_l = float(data.joint("wheel_left_joint").qvel[0])
            omega_r = float(data.joint("wheel_right_joint").qvel[0])
            last_motor = self._drivetrain.step(
                left_mode=self._last_l_mode,
                right_mode=self._last_r_mode,
                left_pwm_pct=self._last_pwm_l_app,
                right_pwm_pct=self._last_pwm_r_app,
                omega_l_rad_s=omega_l,
                omega_r_rad_s=omega_r,
            )
            data.actuator("motor_left").ctrl[0] = last_motor.torque_l_nm
            data.actuator("motor_right").ctrl[0] = last_motor.torque_r_nm
            mujoco.mj_step(model, data)
            self._sim_time_s += float(model.opt.timestep)

        metrics = self._metrics_ext.extract(
            data,
            motor_out=last_motor,
            sensor_heights_mm=list(self._last_heights_mm),
        )
        self._last_metrics = metrics

        pos = data.body("robot_chassis").xpos
        x_mm = float(pos[0] * 1000.0)
        y_mm = float(pos[1] * 1000.0)
        z_mm = float(pos[2] * 1000.0)

        if metrics.chassis_scrape:
            self._last_scrape_pos_m = (float(pos[0]), float(pos[1]), float(pos[2]))
        if self._metrics_ext.active_penalty_gids or self._metrics_ext.active_obstacle_gids:
            self._last_collision_pos_m = (float(pos[0]), float(pos[1]), float(pos[2]))

        term_reason = self._scorer.update(
            sim_time_s=self._sim_time_s,
            dt_s=0.005,
            x_mm=x_mm,
            y_mm=y_mm,
            z_mm=z_mm,
            metrics=metrics,
            extractor=self._metrics_ext,
            fw_state=self._last_fw_state,
            norm_bits=self._last_norm_bits,
        )

        if term_reason == "STOP_FINISH":
            for _ in range(150):
                omega_l = float(data.joint("wheel_left_joint").qvel[0])
                omega_r = float(data.joint("wheel_right_joint").qvel[0])
                last_motor = self._drivetrain.step(
                    left_mode=self._last_l_mode,
                    right_mode=self._last_r_mode,
                    left_pwm_pct=0.0,
                    right_pwm_pct=0.0,
                    omega_l_rad_s=omega_l,
                    omega_r_rad_s=omega_r,
                )
                data.actuator("motor_left").ctrl[0] = last_motor.torque_l_nm
                data.actuator("motor_right").ctrl[0] = last_motor.torque_r_nm
                mujoco.mj_step(model, data)
                self._sim_time_s += float(model.opt.timestep)
            self._last_metrics = self._metrics_ext.extract(
                data,
                motor_out=last_motor,
                sensor_heights_mm=list(self._last_heights_mm),
            )

        return term_reason

    @messages.handler(priority=messages.Priority.USER)
    def on_step(self, event: messages.StepEvent) -> bool:
        model = event.model
        data = event.data
        if self._handles is None or self._optics is None:
            time.sleep(0.005)
            return True

        now = time.perf_counter()
        if self._last_wall_s <= 0.0:
            self._last_wall_s = now
        wall_dt = min(0.05, max(0.0, now - self._last_wall_s))
        self._last_wall_s = now

        if self._paused and self._single_steps <= 0:
            time.sleep(0.005)
            self._emit_snapshot(model, data, force=False)
            return True

        cycles_to_run = 0
        if self._single_steps > 0:
            cycles_to_run = 1
            self._single_steps -= 1
        else:
            self._wall_accum_s += wall_dt * self._speed_mult
            cycles_to_run = min(4, int(self._wall_accum_s / 0.005))
            self._wall_accum_s -= cycles_to_run * 0.005

        sim_advanced = 0.0
        step_t0 = time.perf_counter()
        for _ in range(cycles_to_run):
            term_reason = self._step_one_control_cycle(model, data)
            sim_advanced += 0.005
            if term_reason is not None:
                self._run_done = True
                self._finish_reason = term_reason
                self._paused = True
                self.handle.dispatch(
                    messages.RequestPauseEvent(pause_state=studio_sim.PauseState.NORMAL_PAUSED)
                )
                self._emit_snapshot(model, data, force=True)
                break

        if sim_advanced > 0.0 and wall_dt > 1e-5:
            inst_rt = sim_advanced / max(wall_dt, time.perf_counter() - step_t0)
            self._rt_factor = 0.85 * self._rt_factor + 0.15 * inst_rt

        self._emit_snapshot(model, data, force=False)
        time.sleep(0.001)
        return True

    def _emit_snapshot(self, model: mujoco.MjModel, data: mujoco.MjData, force: bool = False) -> None:
        now = time.perf_counter()
        if not force and (now - self._last_emit_wall_s) < 0.032:
            return
        self._last_emit_wall_s = now

        pos = data.body("robot_chassis").xpos
        quat = data.body("robot_chassis").xquat
        cvel = data.cvel[model.body("robot_chassis").id]
        speed_mm_s = float(math.hypot(float(cvel[3]), float(cvel[4])) * 1000.0)

        tof_site = data.site("tof_vl53")
        tof_orig = (float(tof_site.xpos[0]), float(tof_site.xpos[1]), float(tof_site.xpos[2]))
        tof_mat = tof_site.xmat.reshape(3, 3)
        tof_dir = (float(tof_mat[0, 0]), float(tof_mat[1, 0]), float(tof_mat[2, 0]))
        tof_hit = None
        if 0 < self._last_tof_mm < 1190:
            d_m = self._last_tof_mm / 1000.0
            tof_hit = (
                tof_orig[0] + tof_dir[0] * d_m,
                tof_orig[1] + tof_dir[1] * d_m,
                tof_orig[2] + tof_dir[2] * d_m,
            )

        m = self._last_metrics
        x_mm = float(pos[0] * 1000.0)
        y_mm = float(pos[1] * 1000.0)

        score_valid = True
        inside_box = False
        corners_in = 0
        pen_time = 0.0
        pen_hits = 0
        obs_hits = 0
        scrape_cnt = 0
        offline_max = 0.0
        if self._scorer is not None:
            res = self._scorer.finalize(
                elapsed_time_s=self._sim_time_s,
                x_mm=x_mm,
                y_mm=y_mm,
                yaw_deg=m.yaw_deg,
                fw_state=self._last_fw_state,
                distance_mm=self._last_dist_mm,
                realtime_factor=self._rt_factor,
                fallback_reason=self._finish_reason if self._run_done else "RUNNING",
            )
            score_valid = res.valid if self._run_done else (self._scorer.offline_max_s < 3.0)
            inside_box = res.inside_finish_box
            corners_in = res.corners_inside_count
            pen_time = res.penalty_time_s
            pen_hits = res.penalty_hits
            obs_hits = res.obstacle_hits
            scrape_cnt = res.scrape_count
            offline_max = res.offline_duration_max_s

        track = self._track
        snap = user_messages.SimSnapshot(
            sim_time_s=self._sim_time_s,
            running=not self._paused,
            track_name=self.selected_track_file,
            available_tracks=_list_available_tracks(),
            realtime_factor=self._rt_factor,
            track_width_mm=int(track.width_mm) if track else 3000,
            track_height_mm=int(track.height_mm) if track else 2000,
            track_preview_lines=self._preview_lines,
            sensor_count=len(self._robot.get_sensor_positions_mm()),
            robot_pos_m=(float(pos[0]), float(pos[1]), float(pos[2])),
            robot_quat=(float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])),
            speed_mm_s=speed_mm_s,
            distance_mm=self._last_dist_mm,
            ir_analog=self._last_ir_analog,
            ir_glare=self._last_ir_glare,
            sensor_thresholds=tuple(float(x) for x in self._robot.get_sensor_thresholds()),
            raw_bits=self._last_raw_bits,
            black_bits=self._last_black_bits,
            norm_bits=self._last_norm_bits,
            tof_mm=self._last_tof_mm,
            tof_origin_m=tof_orig,
            tof_dir_world=tof_dir,
            tof_hit_pos_m=tof_hit,
            fw_state=self._last_fw_state,
            fw_state_name=self._last_fw_state_name,
            position_error=self._last_pos_err,
            pid_out=self._last_pid_out,
            pwm_left_cmd=self._last_pwm_l_cmd,
            pwm_right_cmd=self._last_pwm_r_cmd,
            pwm_left_applied=self._last_pwm_l_app,
            pwm_right_applied=self._last_pwm_r_app,
            left_mode=self._last_l_mode,
            right_mode=self._last_r_mode,
            color_inverted=self._last_inverted,
            junction_count=self._last_junc_cnt,
            finish_armed=self._last_finish_armed,
            mass_kg=m.mass_kg,
            com_mm=m.com_mm,
            inertia_diag=m.inertia_diag,
            normal_force_l_n=m.normal_force_l_n,
            normal_force_r_n=m.normal_force_r_n,
            normal_force_caster_n=m.normal_force_caster_n,
            wheel_slip_l_pct=m.wheel_slip_l_pct,
            wheel_slip_r_pct=m.wheel_slip_r_pct,
            lateral_force_n=m.lateral_force_n,
            centrifugal_force_n=m.centrifugal_force_n,
            max_grip_n=m.max_grip_n,
            grip_utilization_pct=m.grip_utilization_pct,
            roll_deg=m.roll_deg,
            pitch_deg=m.pitch_deg,
            yaw_deg=m.yaw_deg,
            gyro_dps=m.gyro_dps,
            sensor_heights_mm=self._last_heights_mm,
            bump_max_dz_mm=m.bump_max_dz_mm,
            chassis_scrape=m.chassis_scrape,
            scrape_force_n=m.scrape_force_n,
            motor_torque_nm=m.motor_torque_nm,
            motor_current_a=m.motor_current_a,
            battery_v=m.battery_v,
            kinetic_energy_j=m.kinetic_energy_j,
            score_valid=score_valid,
            score_reason=self._finish_reason if self._run_done else ("RUNNING" if not self._paused else "PAUSED"),
            elapsed_time_s=self._sim_time_s,
            penalty_time_s=pen_time,
            final_time_s=self._sim_time_s + pen_time,
            inside_finish_box=inside_box,
            corners_inside_count=corners_in,
            offline_duration_max_s=offline_max,
            penalty_hits=pen_hits,
            obstacle_hits=obs_hits,
            scrape_count=scrape_cnt,
            scrape_pos_m=self._last_scrape_pos_m,
            collision_pos_m=self._last_collision_pos_m,
            glossiness=float(track.optics.glossiness) if track else 0.15,
            ambient_ir=float(track.lighting.ambient_ir) if track else 0.05,
            noise_std=float(self._robot.sensor_noise_std),
            sensor_height_mm=float(self._robot.sensor_height_mm),
            mass_g=float(self._robot.mass_g),
            com_x_mm=float(self._robot.com_x_mm),
            friction_mu=float(track.optics.friction_mu) if track else 0.85,
            base_pwm=self._fw_base_pwm,
            kp=self._fw_kp,
            kd=self._fw_kd,
            pivot_pwm=self._fw_pivot_pwm,
            obs_avoid_enabled=self._fw_obs_avoid,
            route_plan=self._fw_route_plan,
            fw_loaded=self._fw_loaded,
            status_note=self._status_note,
        )
        self.handle.send_to_viewer(snap)
