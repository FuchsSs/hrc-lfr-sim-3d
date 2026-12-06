"""Viewer-side Dear ImGui + ImPlot + extra_geoms Studio plugin for HRC LFR 3D."""

from __future__ import annotations

import math
from typing import Any

import messages as user_messages
import mujoco
from mujoco.studio import messages
from mujoco.studio import plugin
from mujoco.studio.app import plugins as app_plugins
from mujoco.studio.implot import implot
import numpy as np

imgui = app_plugins.imgui

_MOTOR_MODE_NAMES = ("COAST", "FWD", "REV", "BRAKE")
_SPEED_OPTIONS = ("0.25x", "0.5x", "1.0x", "2.0x", "4.0x")
_SPEED_VALUES = (0.25, 0.5, 1.0, 2.0, 4.0)
_MAX_HISTORY = 400
_MAX_TRAJ_POINTS = 260
_TOF_HALF_FOV_RAD = math.radians(6.75)


def _speed_to_rgba(speed_mm_s: float) -> np.ndarray:
    """Maps robot linear speed (0..750 mm/s) to a vivid blue->green->yellow->red RGBA."""
    u = float(np.clip(speed_mm_s / 750.0, 0.0, 1.0))
    if u < 0.33:
        k = u / 0.33
        return np.array([0.15, 0.45 + 0.5 * k, 1.0 - 0.3 * k, 0.92], dtype=np.float32)
    if u < 0.66:
        k = (u - 0.33) / 0.33
        return np.array([0.15 + 0.85 * k, 0.95, 0.7 - 0.65 * k, 0.92], dtype=np.float32)
    k = (u - 0.66) / 0.34
    return np.array([1.0, 0.95 - 0.75 * k, 0.05, 0.95], dtype=np.float32)


def _make_connector_geom(
    geom_type: int,
    radius: float,
    p0: np.ndarray,
    p1: np.ndarray,
    rgba: np.ndarray,
) -> mujoco.MjvGeom:
    geom = mujoco.MjvGeom()
    mujoco.mjv_initGeom(
        geom,
        int(geom_type),
        np.zeros(3),
        np.zeros(3),
        np.eye(3).flatten(),
        rgba,
    )
    mujoco.mjv_connector(geom, int(geom_type), float(radius), p0, p1)
    return geom


def _make_sphere_geom(pos: np.ndarray, radius: float, rgba: np.ndarray) -> mujoco.MjvGeom:
    geom = mujoco.MjvGeom()
    mujoco.mjv_initGeom(
        geom,
        int(mujoco.mjtGeom.mjGEOM_SPHERE),
        np.array([radius, 0.0, 0.0], dtype=np.float64),
        np.asarray(pos, dtype=np.float64),
        np.eye(3).flatten(),
        rgba,
    )
    return geom


class ViewerPlugin(plugin.ViewerPlugin):
    """Interactive HRC 2026 LFR telemetry, live tuning, ImPlot charts & 3D overlays."""

    telemetry: user_messages.SimSnapshot = user_messages.SimSnapshot()
    sweep_snapshot: user_messages.SensorSweepSnapshot | None = None
    telemetry_window_open: bool = True
    tuning_window_open: bool = True
    radar_window_open: bool = True

    # Camera & Move Robot UI state
    camera_mode: str = "chase"
    move_robot_mode: bool = False
    place_x_mm: float = 500.0
    place_y_mm: float = 350.0
    place_heading_deg: float = 0.0
    _radar_dragging: bool = False
    _radar_drag_start_mm: tuple[float, float] = (0.0, 0.0)
    _radar_drag_curr_mm: tuple[float, float] = (0.0, 0.0)
    sweep_line_width_mm: float = 18.0

    # Editable UI state (class-level defaults survive hot reload)
    speed_idx: int = 2  # 1.0x
    track_idx: int = 0
    _synced_track_name: str = ""
    _synced_once: bool = False

    glossiness: float = 0.15
    ambient_ir: float = 0.05
    noise_std: float = 0.015

    sensor_height_mm: float = 9.0
    mass_g: float = 550.0
    com_x_mm: float = 30.0
    friction_mu: float = 0.85

    base_pwm: float = 10.0
    kp: float = 8.0
    kd: float = 4.0
    pivot_pwm: float = 12.0
    obs_avoid_enabled: bool = False
    route_plan: str = ""

    # 3D overlay toggles
    show_tof_cone: bool = True
    show_trajectory: bool = True
    show_markers: bool = True

    # Rolling ring buffers prepared in on_update
    _last_hist_t: float = -1.0
    _hist_t: list[float] = []
    _hist_centrifugal: list[float] = []
    _hist_max_grip: list[float] = []
    _hist_slip_l: list[float] = []
    _hist_slip_r: list[float] = []
    _hist_z1: list[float] = []
    _hist_z3: list[float] = []
    _hist_z5: list[float] = []
    _hist_torque_l: list[float] = []
    _hist_torque_r: list[float] = []
    _hist_pwm_l: list[float] = []
    _hist_pwm_r: list[float] = []
    _hist_err: list[float] = []
    _traj_pts: list[tuple[np.ndarray, float]] = []

    def _clear_history(self) -> None:
        self._last_hist_t = -1.0
        self._hist_t = []
        self._hist_centrifugal = []
        self._hist_max_grip = []
        self._hist_slip_l = []
        self._hist_slip_r = []
        self._hist_z1 = []
        self._hist_z3 = []
        self._hist_z5 = []
        self._hist_torque_l = []
        self._hist_torque_r = []
        self._hist_pwm_l = []
        self._hist_pwm_r = []
        self._hist_err = []
        self._traj_pts = []

    @messages.handler
    def on_post_model(self, event: messages.PostModelEvent) -> None:
        del event
        self._clear_history()
        self._apply_camera_preset(self.camera_mode)

    @messages.handler
    def on_sensor_sweep(self, snapshot: user_messages.SensorSweepSnapshot) -> None:
        self.sweep_snapshot = snapshot

    def _apply_camera_preset(self, mode: str) -> None:
        self.camera_mode = mode
        if self.viewer.model is None:
            return
        try:
            if mode == "chase":
                cam_id = int(self.viewer.model.cam("chase_cam").id)
                self.viewer.camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
                self.viewer.camera.fixedcamid = cam_id
            elif mode == "overhead":
                cam_id = int(self.viewer.model.cam("overview_cam").id)
                self.viewer.camera.type = mujoco.mjtCamera.mjCAMERA_FIXED
                self.viewer.camera.fixedcamid = cam_id
            else:
                self.viewer.camera.type = mujoco.mjtCamera.mjCAMERA_FREE
                self.viewer.camera.fixedcamid = -1
        except Exception:
            pass

    @messages.handler
    def on_sim_snapshot(self, snapshot: user_messages.SimSnapshot) -> None:
        self.telemetry = snapshot
        if not self._synced_once or snapshot.track_name != self._synced_track_name:
            self._synced_once = True
            self._synced_track_name = snapshot.track_name
            self.glossiness = snapshot.glossiness
            self.ambient_ir = snapshot.ambient_ir
            self.noise_std = snapshot.noise_std
            self.sensor_height_mm = snapshot.sensor_height_mm
            self.mass_g = snapshot.mass_g
            self.com_x_mm = snapshot.com_x_mm
            self.friction_mu = snapshot.friction_mu
            self.base_pwm = snapshot.base_pwm
            self.kp = snapshot.kp
            self.kd = snapshot.kd
            self.pivot_pwm = snapshot.pivot_pwm
            self.obs_avoid_enabled = snapshot.obs_avoid_enabled
            self.route_plan = snapshot.route_plan
            if snapshot.track_name in snapshot.available_tracks:
                self.track_idx = snapshot.available_tracks.index(snapshot.track_name)

    @messages.handler
    def on_update(self, event: messages.UpdateEvent) -> None:
        del event
        t = self.telemetry
        if t.sim_time_s < self._last_hist_t - 0.05:
            self._clear_history()

        if t.sim_time_s > self._last_hist_t + 0.015:
            self._last_hist_t = t.sim_time_s
            self._hist_t.append(t.sim_time_s)
            self._hist_centrifugal.append(t.centrifugal_force_n)
            self._hist_max_grip.append(t.max_grip_n)
            self._hist_slip_l.append(t.wheel_slip_l_pct)
            self._hist_slip_r.append(t.wheel_slip_r_pct)
            h = t.sensor_heights_mm if len(t.sensor_heights_mm) >= 5 else (9.0,) * 5
            self._hist_z1.append(h[0])
            self._hist_z3.append(h[2])
            self._hist_z5.append(h[4])
            self._hist_torque_l.append(t.motor_torque_nm[0])
            self._hist_torque_r.append(t.motor_torque_nm[1])
            self._hist_pwm_l.append(t.pwm_left_applied)
            self._hist_pwm_r.append(t.pwm_right_applied)
            self._hist_err.append(t.position_error)
            if len(self._hist_t) > _MAX_HISTORY:
                del self._hist_t[0]
                del self._hist_centrifugal[0]
                del self._hist_max_grip[0]
                del self._hist_slip_l[0]
                del self._hist_slip_r[0]
                del self._hist_z1[0]
                del self._hist_z3[0]
                del self._hist_z5[0]
                del self._hist_torque_l[0]
                del self._hist_torque_r[0]
                del self._hist_pwm_l[0]
                del self._hist_pwm_r[0]
                del self._hist_err[0]

            pos = np.array(t.robot_pos_m, dtype=np.float64)
            if np.isfinite(pos).all() and (
                not self._traj_pts or np.linalg.norm(pos - self._traj_pts[-1][0]) >= 0.015
            ):
                self._traj_pts.append((pos, float(t.speed_mm_s)))
                if len(self._traj_pts) > _MAX_TRAJ_POINTS:
                    del self._traj_pts[0]

        self._update_extra_geoms()

    def _update_extra_geoms(self) -> None:
        self.viewer.extra_geoms.clear()
        if self.viewer.data is None:
            return
        t = self.telemetry

        # 1. 3D ToF VL53L1X laser cone
        if self.show_tof_cone:
            origin = np.array(t.tof_origin_m, dtype=np.float64)
            fwd = np.array(t.tof_dir_world, dtype=np.float64)
            fnorm = float(np.linalg.norm(fwd))
            if fnorm > 1e-6:
                fwd = fwd / fnorm
                up_ref = np.array([0.0, 0.0, 1.0]) if abs(fwd[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
                right = np.cross(fwd, up_ref)
                right /= max(float(np.linalg.norm(right)), 1e-6)
                up = np.cross(right, fwd)
                dist_m = min(max(float(t.tof_mm) / 1000.0, 0.03), 1.0)
                if t.tof_mm >= 60000:
                    dist_m = 0.60
                is_near = t.tof_mm < 200
                cone_rgba = np.array(
                    [1.0, 0.22, 0.12, 0.85] if is_near else [0.1, 0.88, 1.0, 0.60],
                    dtype=np.float32,
                )
                end_center = origin + fwd * dist_m
                self.viewer.extra_geoms.append(
                    _make_connector_geom(
                        mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0018, origin, end_center, cone_rgba
                    )
                )
                spread = math.tan(_TOF_HALF_FOV_RAD) * dist_m
                for sx, sy in ((1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)):
                    ray_end = end_center + (sx * right + sy * up) * spread
                    self.viewer.extra_geoms.append(
                        _make_connector_geom(
                            mujoco.mjtGeom.mjGEOM_CAPSULE, 0.0010, origin, ray_end, cone_rgba
                        )
                    )
                if t.tof_hit_pos_m is not None and t.tof_mm < 1150:
                    self.viewer.extra_geoms.append(
                        _make_sphere_geom(
                            np.array(t.tof_hit_pos_m, dtype=np.float64),
                            0.007,
                            np.array([1.0, 0.35, 0.1, 0.95], dtype=np.float32),
                        )
                    )

        # 2. 3D speed-colored trajectory ribbon
        if self.show_trajectory and len(self._traj_pts) >= 2:
            z_off = np.array([0.0, 0.0, 0.008], dtype=np.float64)
            for i in range(1, len(self._traj_pts)):
                p_a, _ = self._traj_pts[i - 1]
                p_b, spd_b = self._traj_pts[i]
                if float(np.linalg.norm(p_b - p_a)) < 1e-4:
                    continue
                self.viewer.extra_geoms.append(
                    _make_connector_geom(
                        mujoco.mjtGeom.mjGEOM_CAPSULE,
                        0.0035,
                        p_a + z_off,
                        p_b + z_off,
                        _speed_to_rgba(spd_b),
                    )
                )

        # 3. Scrape / collision highlight markers
        if self.show_markers:
            if t.scrape_pos_m is not None:
                p_s = np.array(t.scrape_pos_m, dtype=np.float64)
                red = np.array(
                    [1.0, 0.12, 0.12, 0.95] if t.chassis_scrape else [1.0, 0.3, 0.2, 0.55],
                    dtype=np.float32,
                )
                self.viewer.extra_geoms.append(_make_sphere_geom(p_s + np.array([0, 0, 0.025]), 0.014, red))
                if t.chassis_scrape:
                    self.viewer.extra_geoms.append(
                        _make_connector_geom(
                            mujoco.mjtGeom.mjGEOM_ARROW,
                            0.005,
                            p_s + np.array([0, 0, 0.09]),
                            p_s + np.array([0, 0, 0.01]),
                            red,
                        )
                    )
            if t.collision_pos_m is not None:
                p_c = np.array(t.collision_pos_m, dtype=np.float64)
                amber = np.array([1.0, 0.65, 0.05, 0.92], dtype=np.float32)
                self.viewer.extra_geoms.append(_make_sphere_geom(p_c + np.array([0, 0, 0.04]), 0.013, amber))

    @messages.handler
    def on_build_gui(self, event: messages.BuildGuiEvent) -> None:
        del event
        self.build_control_and_telemetry_gui()
        self.build_radar_and_move_gui()
        self.build_tuning_and_physics_gui()

    def _send_optics(self) -> None:
        self.viewer.send_to_sim(
            user_messages.OpticsConfig(
                glossiness=float(self.glossiness),
                ambient_ir=float(self.ambient_ir),
                noise_std=float(self.noise_std),
            )
        )

    def _send_robot(self) -> None:
        self.viewer.send_to_sim(
            user_messages.RobotConfig(
                sensor_height_mm=float(self.sensor_height_mm),
                mass_g=float(self.mass_g),
                com_x_mm=float(self.com_x_mm),
                friction_mu=float(self.friction_mu),
            )
        )

    def _send_firmware(self) -> None:
        clean_route = "".join(c for c in self.route_plan.upper() if c in ("S", "L", "R"))[:24]
        self.route_plan = clean_route
        self.viewer.send_to_sim(
            user_messages.FirmwareConfig(
                base_pwm=float(self.base_pwm),
                kp=float(self.kp),
                kd=float(self.kd),
                pivot_pwm=float(self.pivot_pwm),
                obs_avoid_enabled=bool(self.obs_avoid_enabled),
                route_plan=clean_route,
            )
        )

    def build_control_and_telemetry_gui(self) -> None:
        if not self.telemetry_window_open:
            return
        expanded, self.telemetry_window_open = imgui.Begin(
            "HRC LFR Control & Telemetry###HrcTelemetryWin", self.telemetry_window_open
        )
        try:
            if not expanded:
                return
            t = self.telemetry

            # Simulation controls
            if imgui.Button("Start###StartBtn"):
                self.viewer.send_to_sim(user_messages.SimCommandEvent(action="start"))
            imgui.SameLine()
            if imgui.Button("Pause###PauseBtn"):
                self.viewer.send_to_sim(user_messages.SimCommandEvent(action="pause"))
            imgui.SameLine()
            if imgui.Button("Reset###ResetBtn"):
                self._clear_history()
                self.viewer.send_to_sim(user_messages.SimCommandEvent(action="reset"))
            imgui.SameLine()
            if imgui.Button("Reload Track###ReloadTrackBtn"):
                self._clear_history()
                self.viewer.send_to_sim(user_messages.SimCommandEvent(action="reload_track"))

            if imgui.Button("Chase 3D###CamChaseBtn"):
                self._apply_camera_preset("chase")
            imgui.SameLine()
            if imgui.Button("Top Overhead###CamTopBtn"):
                self._apply_camera_preset("overhead")
            imgui.SameLine()
            if imgui.Button("Free Cam###CamFreeBtn"):
                self._apply_camera_preset("free")
            imgui.SameLine()
            _, self.radar_window_open = imgui.Checkbox("Radar###RadarToggle", self.radar_window_open)

            table_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
            if imgui.BeginTable("##sim_ctrl_tbl", 2, table_flags):
                try:
                    imgui.TableSetupColumn("Lbl", int(imgui.TableColumnFlags.WidthFixed))
                    imgui.TableSetupColumn("Val", int(imgui.TableColumnFlags.WidthStretch))

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Speed:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    spd_changed, self.speed_idx = imgui.Combo(
                        "##speed_combo", self.speed_idx, _SPEED_OPTIONS
                    )
                    if spd_changed:
                        self.viewer.send_to_sim(
                            user_messages.PlaybackSpeedEvent(speed_mult=_SPEED_VALUES[self.speed_idx])
                        )

                    tracks = list(t.available_tracks) if t.available_tracks else [t.track_name]
                    if self.track_idx >= len(tracks):
                        self.track_idx = 0
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Track:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    trk_changed, self.track_idx = imgui.Combo("##track_combo", self.track_idx, tracks)
                    if trk_changed and tracks:
                        self._clear_history()
                        self.viewer.send_to_sim(
                            user_messages.TrackSelectEvent(track_name=tracks[self.track_idx])
                        )
                finally:
                    imgui.EndTable()

            status_lbl = "RUNNING" if t.running else "PAUSED"
            fw_tag = "FW:OK" if t.fw_loaded else "FW:FALLBACK"
            imgui.TextUnformatted(
                f"t={t.sim_time_s:.2f}s | {status_lbl} | x{t.realtime_factor:.2f} | {fw_tag}"
            )
            if t.status_note:
                imgui.TextUnformatted(t.status_note)

            _, self.show_tof_cone = imgui.Checkbox("ToF Cone##ov_tof", self.show_tof_cone)
            imgui.SameLine()
            _, self.show_trajectory = imgui.Checkbox("Trajectory##ov_traj", self.show_trajectory)
            imgui.SameLine()
            _, self.show_markers = imgui.Checkbox("Markers##ov_mark", self.show_markers)

            imgui.Separator()
            self.build_sensor_bars_gui()
            imgui.Separator()
            self.build_firmware_state_gui()
            imgui.Separator()
            self.build_scorer_gui()
        finally:
            imgui.End()

    def build_sensor_bars_gui(self) -> None:
        t = self.telemetry
        n_eyes = max(1, int(t.sensor_count) if t.sensor_count else len(t.ir_analog) or 5)
        imgui.TextUnformatted(f"IR Sensor Array ({n_eyes} Eyes: 0.00..1.00 / 0..1023)")
        draw_list = imgui.GetWindowDrawList()
        analog = t.ir_analog if len(t.ir_analog) >= n_eyes else (tuple(t.ir_analog) + (0.0,) * n_eyes)[:n_eyes]
        glare = t.ir_glare if len(t.ir_glare) >= n_eyes else (tuple(t.ir_glare) + (0.0,) * n_eyes)[:n_eyes]
        thresh = t.sensor_thresholds if len(t.sensor_thresholds) >= n_eyes else (tuple(t.sensor_thresholds) + (0.45,) * n_eyes)[:n_eyes]
        heights = t.sensor_heights_mm if len(t.sensor_heights_mm) >= n_eyes else (tuple(t.sensor_heights_mm) + (9.0,) * n_eyes)[:n_eyes]

        tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)
        if imgui.BeginTable("##bfd_tbl", 4, tbl_flags):
            try:
                imgui.TableSetupColumn("Eye", int(imgui.TableColumnFlags.WidthFixed))
                imgui.TableSetupColumn("Bar", int(imgui.TableColumnFlags.WidthStretch))
                imgui.TableSetupColumn("Bit", int(imgui.TableColumnFlags.WidthFixed))
                imgui.TableSetupColumn("Meta", int(imgui.TableColumnFlags.WidthFixed))
                for i in range(n_eyes):
                    val = float(np.clip(analog[i], 0.0, 1.0))
                    val_1023 = int(round(val * 1023.0))
                    th = float(np.clip(thresh[i], 0.0, 1.0))
                    gl = float(glare[i])
                    is_black = bool((t.black_bits >> i) & 1) if i < 5 else (val >= th)
                    is_norm = bool((t.norm_bits >> i) & 1) if i < 5 else False

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted(f"S{i + 1}")

                    imgui.TableNextColumn()
                    imgui.ProgressBar(val, imgui.Vec2(-1.0, 16.0), f"{val:.2f} ({val_1023})")
                    # Draw comparator threshold tick & glare marker over the progress bar
                    p_min = imgui.GetItemRectMin()
                    p_max = imgui.GetItemRectMax()
                    tx = p_min.x + (p_max.x - p_min.x) * th
                    th_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(1.0, 0.85, 0.1, 0.95))
                    draw_list.AddLine(imgui.Vec2(tx, p_min.y), imgui.Vec2(tx, p_max.y), th_col, 2.0)
                    if gl > 0.06:
                        gl_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(1.0, 0.35, 0.15, 0.85))
                        draw_list.AddRect(p_min, p_max, gl_col, 0.0, 2.0)

                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    bit_txt = "BLK" if is_black else "WHT"
                    if is_norm:
                        bit_txt += "*"
                    imgui.TextUnformatted(bit_txt)

                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    gl_tag = " GLARE!" if gl > 0.06 else ""
                    imgui.TextUnformatted(f"z={heights[i]:.1f}mm{gl_tag}")
            finally:
                imgui.EndTable()

        # VL53L1X ToF indicator
        tof_frac = float(np.clip(1.0 - min(t.tof_mm, 1200) / 1200.0, 0.0, 1.0))
        tof_str = f"{t.tof_mm} mm" if t.tof_mm < 60000 else ">1200 mm (clear)"
        if t.tof_mm < 180:
            tof_str += " [OBS!]"
        imgui.TextUnformatted(f"VL53L1X ToF: {tof_str}")
        imgui.ProgressBar(tof_frac, imgui.Vec2(-1.0, 14.0), tof_str)

    def build_firmware_state_gui(self) -> None:
        t = self.telemetry
        l_mode = _MOTOR_MODE_NAMES[t.left_mode] if 0 <= t.left_mode < 4 else "?"
        r_mode = _MOTOR_MODE_NAMES[t.right_mode] if 0 <= t.right_mode < 4 else "?"
        imgui.TextUnformatted(
            f"State: {t.fw_state_name} (#{t.fw_state}) | Inv: {'YES' if t.color_inverted else 'NO'}"
            f" | Armed: {'YES' if t.finish_armed else 'NO'} | Junc: {t.junction_count}"
        )
        imgui.TextUnformatted(
            f"err={t.position_error:+.2f} | pid={t.pid_out:+.1f} | dist={t.distance_mm:.0f} mm"
            f" | v={t.speed_mm_s:.0f} mm/s"
        )
        imgui.TextUnformatted(
            f"PWM L: {t.pwm_left_cmd:+.1f}% -> {t.pwm_left_applied:+.1f}% ({l_mode})"
            f" | R: {t.pwm_right_cmd:+.1f}% -> {t.pwm_right_applied:+.1f}% ({r_mode})"
        )

    def build_scorer_gui(self) -> None:
        t = self.telemetry
        valid_txt = "VALID" if t.score_valid else "INVALID"
        imgui.TextUnformatted(f"HRC 2026 Score: {valid_txt} ({t.score_reason})")
        imgui.TextUnformatted(
            f"Time: {t.elapsed_time_s:.2f}s + Pen {t.penalty_time_s:.1f}s = {t.final_time_s:.2f}s"
        )
        imgui.TextUnformatted(
            f"Finish Box: {'IN' if t.inside_finish_box else 'OUT'} ({t.corners_inside_count}/4 corners)"
            f" | Max Off-line: {t.offline_duration_max_s:.2f}s"
        )
        imgui.TextUnformatted(
            f"Penalty Hits: {t.penalty_hits} | Obs Hits: {t.obstacle_hits} | Scrapes: {t.scrape_count}"
        )

    def build_radar_and_move_gui(self) -> None:
        if not self.radar_window_open:
            return
        expanded, self.radar_window_open = imgui.Begin(
            "HRC Radar & Move Robot###HrcRadarWin", self.radar_window_open
        )
        try:
            if not expanded:
                return
            t = self.telemetry

            _, self.move_robot_mode = imgui.Checkbox(
                "Move Robot Mode (Click & Drag on Radar)##move_robot_chk",
                self.move_robot_mode,
            )

            # Manual X, Y, Heading controls
            imgui.SetNextItemWidth(78.0)
            _, self.place_x_mm = imgui.InputFloat("X##place_x", self.place_x_mm, 0.0, 0.0, "%.0f")
            imgui.SameLine()
            imgui.SetNextItemWidth(78.0)
            _, self.place_y_mm = imgui.InputFloat("Y##place_y", self.place_y_mm, 0.0, 0.0, "%.0f")
            imgui.SameLine()
            imgui.SetNextItemWidth(78.0)
            _, self.place_heading_deg = imgui.InputFloat("Deg##place_deg", self.place_heading_deg, 0.0, 0.0, "%.0f")
            imgui.SameLine()
            if imgui.Button("Place Robot###PlaceRobotBtn"):
                self._clear_history()
                self.viewer.send_to_sim(
                    user_messages.SetRobotPoseEvent(
                        x_mm=float(self.place_x_mm),
                        y_mm=float(self.place_y_mm),
                        heading_deg=float(self.place_heading_deg),
                        reset_firmware=True,
                    )
                )

            w_mm = max(500.0, float(t.track_width_mm or 3000))
            h_mm = max(500.0, float(t.track_height_mm or 2000))
            avail_w = max(240.0, float(imgui.GetContentRegionAvail().x))
            canvas_h = max(180.0, min(320.0, avail_w * (h_mm / w_mm)))
            canvas_w = min(avail_w, canvas_h * (w_mm / h_mm))

            imgui.InvisibleButton("##radar_canvas", imgui.Vec2(canvas_w, canvas_h))
            p0 = imgui.GetItemRectMin()
            p1 = imgui.GetItemRectMax()
            dl = imgui.GetWindowDrawList()

            def world_to_px(x_mm: float, y_mm: float) -> imgui.Vec2:
                nx = float(np.clip(x_mm / w_mm, 0.0, 1.0))
                ny = float(np.clip(y_mm / h_mm, 0.0, 1.0))
                return imgui.Vec2(p0.x + nx * canvas_w, p1.y - ny * canvas_h)

            def px_to_world(px: float, py: float) -> tuple[float, float]:
                nx = float(np.clip((px - p0.x) / max(canvas_w, 1.0), 0.0, 1.0))
                ny = float(np.clip((p1.y - py) / max(canvas_h, 1.0), 0.0, 1.0))
                return (nx * w_mm, ny * h_mm)

            # Background & grid
            bg_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(0.06, 0.08, 0.12, 1.0))
            border_col = imgui.ColorConvertFloat4ToU32(
                imgui.Vec4(0.2, 0.8, 1.0, 0.9) if self.move_robot_mode else imgui.Vec4(0.28, 0.34, 0.44, 1.0)
            )
            grid_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(0.16, 0.20, 0.28, 0.7))
            dl.AddRectFilled(p0, p1, bg_col, 4.0)
            dl.AddRect(p0, p1, border_col, 4.0, 2.0 if self.move_robot_mode else 1.0)

            for gx in range(500, int(w_mm), 500):
                a = world_to_px(float(gx), 0.0)
                b = world_to_px(float(gx), h_mm)
                dl.AddLine(a, b, grid_col, 1.0)
            for gy in range(500, int(h_mm), 500):
                a = world_to_px(0.0, float(gy))
                b = world_to_px(w_mm, float(gy))
                dl.AddLine(a, b, grid_col, 1.0)

            # Track preview centerline
            line_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(0.82, 0.86, 0.92, 0.85))
            for seg in t.track_preview_lines:
                if len(seg) == 4:
                    dl.AddLine(world_to_px(seg[0], seg[1]), world_to_px(seg[2], seg[3]), line_col, 2.0)

            # Speed-colored trajectory
            if len(self._traj_pts) >= 2:
                for i in range(1, len(self._traj_pts)):
                    pa, _ = self._traj_pts[i - 1]
                    pb, spd = self._traj_pts[i]
                    rgba = _speed_to_rgba(spd)
                    col = imgui.ColorConvertFloat4ToU32(
                        imgui.Vec4(float(rgba[0]), float(rgba[1]), float(rgba[2]), 0.95)
                    )
                    dl.AddLine(
                        world_to_px(float(pa[0]) * 1000.0, float(pa[1]) * 1000.0),
                        world_to_px(float(pb[0]) * 1000.0, float(pb[1]) * 1000.0),
                        col,
                        2.5,
                    )

            # Current robot marker + heading arrow
            rx_mm = float(t.robot_pos_m[0]) * 1000.0
            ry_mm = float(t.robot_pos_m[1]) * 1000.0
            r_px = world_to_px(rx_mm, ry_mm)
            yaw_rad = math.radians(float(t.yaw_deg))
            tip_px = world_to_px(rx_mm + 95.0 * math.cos(yaw_rad), ry_mm + 95.0 * math.sin(yaw_rad))
            rob_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(0.15, 0.85, 1.0, 1.0))
            dl.AddCircleFilled(r_px, 6.0, rob_col)
            dl.AddLine(r_px, tip_px, rob_col, 2.5)

            # Interactive Move Robot click & drag
            hovered = imgui.IsItemHovered()
            lmb = imgui.MouseButton.Left
            if self.move_robot_mode and hovered and imgui.IsMouseClicked(lmb):
                mp = imgui.GetMousePos()
                self._radar_dragging = True
                self._radar_drag_start_mm = px_to_world(mp.x, mp.y)
                self._radar_drag_curr_mm = self._radar_drag_start_mm
            if self._radar_dragging:
                mp = imgui.GetMousePos()
                self._radar_drag_curr_mm = px_to_world(mp.x, mp.y)
                sx, sy = self._radar_drag_start_mm
                cx, cy = self._radar_drag_curr_mm
                sp = world_to_px(sx, sy)
                cp = world_to_px(cx, cy)
                drag_col = imgui.ColorConvertFloat4ToU32(imgui.Vec4(1.0, 0.85, 0.1, 0.95))
                dl.AddCircle(sp, 8.0, drag_col, 16, 2.0)
                dl.AddLine(sp, cp, drag_col, 2.5)
                if imgui.IsMouseReleased(lmb):
                    self._radar_dragging = False
                    dx = cx - sx
                    dy = cy - sy
                    if math.hypot(dx, dy) >= 25.0:
                        self.place_heading_deg = math.degrees(math.atan2(dy, dx))
                    self.place_x_mm = sx
                    self.place_y_mm = sy
                    self._clear_history()
                    self.viewer.send_to_sim(
                        user_messages.SetRobotPoseEvent(
                            x_mm=float(self.place_x_mm),
                            y_mm=float(self.place_y_mm),
                            heading_deg=float(self.place_heading_deg),
                            reset_firmware=True,
                        )
                    )

            imgui.TextUnformatted(
                f"Pos: ({rx_mm:.0f}, {ry_mm:.0f}) mm | Heading: {t.yaw_deg:+.1f} deg | v={t.speed_mm_s:.0f} mm/s"
            )
        finally:
            imgui.End()

    def build_tuning_and_physics_gui(self) -> None:
        if not self.tuning_window_open:
            return
        expanded, self.tuning_window_open = imgui.Begin(
            "HRC Tuning & 3D Physics###HrcTuningPhysicsWin", self.tuning_window_open
        )
        try:
            if not expanded:
                return
            if imgui.BeginTabBar("##tuning_physics_tabs"):
                try:
                    if imgui.BeginTabItem("Live Tuning##tab_tune"):
                        try:
                            self.build_live_tuning_gui()
                        finally:
                            imgui.EndTabItem()
                    if imgui.BeginTabItem("3D Physics##tab_phys"):
                        try:
                            self.build_physics_table_gui()
                        finally:
                            imgui.EndTabItem()
                    if imgui.BeginTabItem("Plots##tab_plots"):
                        try:
                            self.build_plots_gui()
                        finally:
                            imgui.EndTabItem()
                    if imgui.BeginTabItem("Sensor Lab##tab_sensor_lab"):
                        try:
                            self.build_sensor_lab_gui()
                        finally:
                            imgui.EndTabItem()
                finally:
                    imgui.EndTabBar()
        finally:
            imgui.End()

    def build_live_tuning_gui(self) -> None:
        tbl_flags = int(imgui.TableFlags.SizingStretchProp) | int(imgui.TableFlags.NoPadOuterX)

        if imgui.CollapsingHeader("Optics & Lighting##hdr_optics", int(imgui.TreeNodeFlags.DefaultOpen)):
            if imgui.BeginTable("##optics_tbl", 2, tbl_flags):
                try:
                    imgui.TableSetupColumn("Lbl", int(imgui.TableColumnFlags.WidthFixed))
                    imgui.TableSetupColumn("Ctrl", int(imgui.TableColumnFlags.WidthStretch))
                    ch = False
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Glossiness:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c1, self.glossiness = imgui.SliderFloat("##gloss", self.glossiness, 0.0, 1.0, "%.2f")
                    ch |= c1

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Ambient IR:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c2, self.ambient_ir = imgui.SliderFloat("##amb_ir", self.ambient_ir, 0.0, 0.6, "%.3f")
                    ch |= c2

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Sensor Noise:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c3, self.noise_std = imgui.SliderFloat("##noise", self.noise_std, 0.0, 0.12, "%.3f")
                    ch |= c3
                    if ch:
                        self._send_optics()
                finally:
                    imgui.EndTable()

        if imgui.CollapsingHeader("Robot 3D Mechanics##hdr_robot", int(imgui.TreeNodeFlags.DefaultOpen)):
            if imgui.BeginTable("##robot_tbl", 2, tbl_flags):
                try:
                    imgui.TableSetupColumn("Lbl", int(imgui.TableColumnFlags.WidthFixed))
                    imgui.TableSetupColumn("Ctrl", int(imgui.TableColumnFlags.WidthStretch))
                    ch = False
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Sensor Height (mm):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c1, self.sensor_height_mm = imgui.SliderFloat("##sh_mm", self.sensor_height_mm, 2.0, 25.0, "%.1f")
                    ch |= c1

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Mass (g):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c2, self.mass_g = imgui.SliderFloat("##mass_g", self.mass_g, 200.0, 1500.0, "%.0f")
                    ch |= c2

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("CoM X Offset (mm):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c3, self.com_x_mm = imgui.SliderFloat("##com_x", self.com_x_mm, -20.0, 100.0, "%.1f")
                    ch |= c3

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Friction mu:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c4, self.friction_mu = imgui.SliderFloat("##fric_mu", self.friction_mu, 0.2, 2.0, "%.2f")
                    ch |= c4
                    if ch:
                        self._send_robot()
                finally:
                    imgui.EndTable()

        if imgui.CollapsingHeader("Firmware g_cfg##hdr_fw", int(imgui.TreeNodeFlags.DefaultOpen)):
            if imgui.BeginTable("##fw_tbl", 2, tbl_flags):
                try:
                    imgui.TableSetupColumn("Lbl", int(imgui.TableColumnFlags.WidthFixed))
                    imgui.TableSetupColumn("Ctrl", int(imgui.TableColumnFlags.WidthStretch))
                    ch = False
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Base PWM (%):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c1, self.base_pwm = imgui.SliderFloat("##base_pwm", self.base_pwm, 0.0, 60.0, "%.1f")
                    ch |= c1

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Kp:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c2, self.kp = imgui.SliderFloat("##kp", self.kp, 0.0, 30.0, "%.2f")
                    ch |= c2

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Kd:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c3, self.kd = imgui.SliderFloat("##kd", self.kd, 0.0, 30.0, "%.2f")
                    ch |= c3

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Pivot PWM (%):")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c4, self.pivot_pwm = imgui.SliderFloat("##pivot_pwm", self.pivot_pwm, 0.0, 45.0, "%.1f")
                    ch |= c4

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Obs Avoid:")
                    imgui.TableNextColumn()
                    c5, self.obs_avoid_enabled = imgui.Checkbox("##obs_avoid", self.obs_avoid_enabled)
                    ch |= c5

                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.AlignTextToFramePadding()
                    imgui.TextUnformatted("Route Plan:")
                    imgui.TableNextColumn()
                    imgui.SetNextItemWidth(-1)
                    c6, self.route_plan = imgui.InputText("##route_plan", self.route_plan)
                    ch |= c6
                    if ch:
                        self._send_firmware()
                finally:
                    imgui.EndTable()

    def build_physics_table_gui(self) -> None:
        t = self.telemetry
        flags = (
            int(imgui.TableFlags.Borders)
            | int(imgui.TableFlags.RowBg)
            | int(imgui.TableFlags.SizingStretchProp)
        )
        if not imgui.BeginTable("##phys_metrics_tbl", 2, flags):
            return
        try:
            imgui.TableSetupColumn("Metric", int(imgui.TableColumnFlags.WidthFixed))
            imgui.TableSetupColumn("Value", int(imgui.TableColumnFlags.WidthStretch))
            rows = (
                ("Mass / CoM (mm)", f"{t.mass_kg:.3f} kg | ({t.com_mm[0]:.1f}, {t.com_mm[1]:.1f}, {t.com_mm[2]:.1f})"),
                ("Inertia Diag", f"({t.inertia_diag[0]:.2e}, {t.inertia_diag[1]:.2e}, {t.inertia_diag[2]:.2e})"),
                ("Centrifugal / Grip", f"{t.centrifugal_force_n:.3f} N / {t.max_grip_n:.3f} N ({t.grip_utilization_pct:.1f}%)"),
                ("Lateral Force", f"{t.lateral_force_n:.3f} N"),
                ("Wheel Slip L / R", f"{t.wheel_slip_l_pct:.1f}% / {t.wheel_slip_r_pct:.1f}%"),
                ("Normal Fz (L/R/C)", f"{t.normal_force_l_n:.2f} / {t.normal_force_r_n:.2f} / {t.normal_force_caster_n:.2f} N"),
                ("R / P / Y (deg)", f"{t.roll_deg:+.2f} / {t.pitch_deg:+.2f} / {t.yaw_deg:+.1f}"),
                ("Gyro (deg/s)", f"({t.gyro_dps[0]:+.1f}, {t.gyro_dps[1]:+.1f}, {t.gyro_dps[2]:+.1f})"),
                ("Sensor h_i (mm)", ", ".join(f"{h:.1f}" for h in t.sensor_heights_mm)),
                ("Bump Max dz", f"{t.bump_max_dz_mm:.2f} mm"),
                ("Chassis Scrape", f"{'SCRAPE!' if t.chassis_scrape else 'Clear'} ({t.scrape_force_n:.2f} N)"),
                ("Motor Torque (Nm)", f"L={t.motor_torque_nm[0]:+.4f}  R={t.motor_torque_nm[1]:+.4f}"),
                ("Motor Current (A)", f"L={t.motor_current_a[0]:.2f}  R={t.motor_current_a[1]:.2f}"),
                ("Battery / KE", f"{t.battery_v:.2f} V | {t.kinetic_energy_j:.3f} J"),
            )
            for k, v in rows:
                imgui.TableNextRow()
                imgui.TableNextColumn()
                imgui.TextUnformatted(k)
                imgui.TableNextColumn()
                imgui.TextUnformatted(v)
        finally:
            imgui.EndTable()

    def build_plots_gui(self) -> None:
        xs = self._hist_t
        auto = int(implot.AxisFlags.AutoFit)
        plot_sz = imgui.Vec2(-1.0, 125.0)

        if implot.BeginPlot("Centrifugal vs Max Grip (N)###PlotGrip", plot_sz):
            try:
                implot.SetupAxes("t (s)", "N", auto, auto)
                if len(xs) >= 2:
                    implot.PlotLine("Centrifugal", xs, self._hist_centrifugal)
                    implot.PlotLine("Max Grip", xs, self._hist_max_grip)
            finally:
                implot.EndPlot()

        if implot.BeginPlot("Wheel Slip L/R (%)###PlotSlip", plot_sz):
            try:
                implot.SetupAxes("t (s)", "%", auto, auto)
                if len(xs) >= 2:
                    implot.PlotLine("Slip L", xs, self._hist_slip_l)
                    implot.PlotLine("Slip R", xs, self._hist_slip_r)
            finally:
                implot.EndPlot()

        if implot.BeginPlot("Sensor Height z_i (mm)###PlotHeight", plot_sz):
            try:
                implot.SetupAxes("t (s)", "mm", auto, auto)
                if len(xs) >= 2:
                    implot.PlotLine("S1", xs, self._hist_z1)
                    implot.PlotLine("S3", xs, self._hist_z3)
                    implot.PlotLine("S5", xs, self._hist_z5)
            finally:
                implot.EndPlot()

        if implot.BeginPlot("Motor Torque (Nm)###PlotTorque", plot_sz):
            try:
                implot.SetupAxes("t (s)", "Nm", auto, auto)
                if len(xs) >= 2:
                    implot.PlotLine("Torque L", xs, self._hist_torque_l)
                    implot.PlotLine("Torque R", xs, self._hist_torque_r)
            finally:
                implot.EndPlot()

        if implot.BeginPlot("Motor PWM (%) & Tracking Err###PlotPwmErr", plot_sz):
            try:
                implot.SetupAxes("t (s)", "% / err", auto, auto)
                if len(xs) >= 2:
                    implot.PlotLine("PWM L %", xs, self._hist_pwm_l)
                    implot.PlotLine("PWM R %", xs, self._hist_pwm_r)
                    implot.PlotLine("Err*10", xs, [e * 10.0 for e in self._hist_err])
            finally:
                implot.EndPlot()

    def build_sensor_lab_gui(self) -> None:
        imgui.TextUnformatted("3D MuJoCo Sensor Sensitivity & Calibration Lab")
        imgui.SetNextItemWidth(160.0)
        _, self.sweep_line_width_mm = imgui.SliderFloat(
            "Line Width (mm)##sweep_lw", self.sweep_line_width_mm, 10.0, 35.0, "%.1f"
        )
        if imgui.Button("Run Sensor Sweep (3D MuJoCo)###RunSweepBtn"):
            self.viewer.send_to_sim(
                user_messages.RunSensorSweepEvent(line_width_mm=float(self.sweep_line_width_mm))
            )

        snap = self.sweep_snapshot
        if snap is None or not snap.rows:
            imgui.TextUnformatted("Click 'Run Sensor Sweep' to measure Min/Max (0..1023), Contrast, SNR & Edge/mm.")
            return

        imgui.SameLine()
        if imgui.Button("Apply Recommended Thresholds###ApplyThreshBtn"):
            thresholds = tuple(float(row[8]) for row in snap.rows)
            self.viewer.send_to_sim(user_messages.ApplyRecommendedThresholdsEvent(thresholds=thresholds))

        flags = (
            int(imgui.TableFlags.Borders)
            | int(imgui.TableFlags.RowBg)
            | int(imgui.TableFlags.SizingStretchProp)
        )
        if imgui.BeginTable("##sensor_lab_tbl", 8, flags):
            try:
                for col in ("Eye", "Min", "Max", "Contrast", "SNR dB", "Edge/mm", "Rec Th", "Status"):
                    imgui.TableSetupColumn(col)
                imgui.TableHeadersRow()
                for row in snap.rows:
                    name, _mn_ir, _mx_ir, mn_1023, mx_1023, contrast, snr_db, sens, rec_th, status = row
                    imgui.TableNextRow()
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(str(name))
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(str(mn_1023))
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(str(mx_1023))
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(f"{contrast:.2f}")
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(f"{snr_db:.1f}")
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(f"{sens:.3f}")
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(f"{rec_th:.2f}")
                    imgui.TableNextColumn()
                    imgui.TextUnformatted(str(status))
            finally:
                imgui.EndTable()
