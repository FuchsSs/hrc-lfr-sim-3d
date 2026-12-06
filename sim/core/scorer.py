"""HRC 2026 competition run scorer (off-line >=3s, penalty props, 4-corner finish box)."""

from __future__ import annotations

import math

import mujoco

from sim.core.fw_ctypes import FW_STATE_STOP_FINISH, FW_STATE_STOP_LOST
from sim.core.mjcf_builder import SceneHandles
from sim.core.models import Physics3DMetrics, RunResult
from sim.core.physics_metrics import PhysicsMetricsExtractor


def check_chassis_in_finish_box(
    x_mm: float,
    y_mm: float,
    yaw_deg: float,
    handles: SceneHandles,
) -> tuple[bool, int]:
    """Check if all 4 corners of the robot chassis projection fall inside the 300x300 finish box."""
    robot = handles.robot
    fz = handles.track.finish_zone

    yaw_rad = math.radians(yaw_deg)
    cy_r, sy_r = math.cos(yaw_rad), math.sin(yaw_rad)

    hw = robot.robot_width_mm * 0.5
    local_corners = [
        (robot.front_from_axle_mm, hw),
        (robot.front_from_axle_mm, -hw),
        (-robot.rear_from_axle_mm, hw),
        (-robot.rear_from_axle_mm, -hw),
    ]

    fz_rad = math.radians(fz.heading_deg)
    cf, sf = math.cos(fz_rad), math.sin(fz_rad)
    half_w = fz.width_mm * 0.5
    half_h = fz.height_mm * 0.5

    inside = 0
    for lx, ly in local_corners:
        wx = x_mm + lx * cy_r - ly * sy_r
        wy = y_mm + lx * sy_r + ly * cy_r
        dx = wx - fz.cx_mm
        dy = wy - fz.cy_mm
        # Rotate into finish box frame
        u = dx * cf + dy * sf
        v = -dx * sf + dy * cf
        if abs(u) <= half_w and abs(v) <= half_h:
            inside += 1

    return inside == 4, inside


class RunScorer:
    """Tracks HRC 2026 compliance, penalties, and 3D physics peaks throughout a run."""

    def __init__(self, model: mujoco.MjModel, handles: SceneHandles) -> None:
        self.model = model
        self.handles = handles
        self.raster = handles.raster

        self._penalty_by_gid: dict[int, float] = {}
        for idx, obs in enumerate(handles.track.obstacles):
            if obs.role == "penalty_prop":
                gname = f"penalty_{idx}_col"
                gid = model.geom(gname).id
                self._penalty_by_gid[gid] = float(obs.penalty_s)

        self._last_penalty_hit_s: dict[int, float] = {}
        self._last_obs_hit_s: float = -10.0

        self.offline_cur_s: float = 0.0
        self.offline_max_s: float = 0.0
        self.penalty_hits: int = 0
        self.penalty_time_s: float = 0.0
        self.obstacle_hits: int = 0
        self.scrape_count: int = 0
        self._was_scraping: bool = False
        self.max_slip_pct: float = 0.0
        self.max_grip_util_pct: float = 0.0
        self.bump_max_dz_mm: float = 0.0
        self.terminated_reason: str | None = None

    def _is_robot_on_line(self, x_mm: float, y_mm: float, yaw_deg: float, norm_bits: int) -> bool:
        """HRC 2026 rule: space between left/right wheels contains the line, or sensor bar sees it."""
        if norm_bits != 0:
            return True
        rad = math.radians(yaw_deg)
        left_x = -math.sin(rad)
        left_y = math.cos(rad)
        half_tw = self.handles.robot.track_width_mm * 0.5
        # Sample along axle & sensor bar lateral span
        for x_off in (0.0, self.handles.robot.sensor_from_axle_mm * 0.5):
            cx = x_mm + x_off * math.cos(rad)
            cy = y_mm + x_off * math.sin(rad)
            for s in range(-int(half_tw), int(half_tw) + 1, 8):
                px = int(round(cx + s * left_x))
                py = int(round(cy + s * left_y))
                if 0 <= px < self.raster.width_mm and 0 <= py < self.raster.height_mm:
                    if self.raster.line_mask[py, px]:
                        return True
        return False

    def update(
        self,
        sim_time_s: float,
        dt_s: float,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        metrics: Physics3DMetrics,
        extractor: PhysicsMetricsExtractor,
        fw_state: int,
        norm_bits: int,
    ) -> str | None:
        """Update run scoring state; returns terminal reason string if run should abort."""
        self.max_slip_pct = max(self.max_slip_pct, metrics.wheel_slip_l_pct, metrics.wheel_slip_r_pct)
        self.max_grip_util_pct = max(self.max_grip_util_pct, metrics.grip_utilization_pct)
        self.bump_max_dz_mm = max(self.bump_max_dz_mm, metrics.bump_max_dz_mm)

        if metrics.chassis_scrape and not self._was_scraping:
            self.scrape_count += 1
        self._was_scraping = metrics.chassis_scrape

        # Edge-triggered penalty prop collision counting (0.5 s debounce per prop)
        for gid in extractor.active_penalty_gids:
            last_t = self._last_penalty_hit_s.get(gid, -10.0)
            if sim_time_s - last_t >= 0.5:
                self._last_penalty_hit_s[gid] = sim_time_s
                self.penalty_hits += 1
                self.penalty_time_s += self._penalty_by_gid.get(gid, 5.0)

        if extractor.active_obstacle_gids and (sim_time_s - self._last_obs_hit_s >= 0.5):
            self._last_obs_hit_s = sim_time_s
            self.obstacle_hits += 1

        # Safety / boundary checks
        if abs(metrics.roll_deg) > 65.0 or abs(metrics.pitch_deg) > 65.0:
            self.terminated_reason = "FLIPPED"
            return self.terminated_reason

        w = self.handles.track.width_mm
        h = self.handles.track.height_mm
        if z_mm < -50.0 or x_mm < -200.0 or x_mm > w + 200.0 or y_mm < -200.0 or y_mm > h + 200.0:
            self.terminated_reason = "OUT_OF_BOUNDS"
            return self.terminated_reason

        # Off-line tracking (>= 3.0 s continuous violates HRC 2026 rule)
        wheels_touching = (metrics.normal_force_l_n > 0.02) and (metrics.normal_force_r_n > 0.02)
        on_line = wheels_touching and self._is_robot_on_line(x_mm, y_mm, metrics.yaw_deg, norm_bits)
        if on_line or fw_state == FW_STATE_STOP_FINISH:
            self.offline_cur_s = 0.0
        else:
            self.offline_cur_s += dt_s
            self.offline_max_s = max(self.offline_max_s, self.offline_cur_s)
            if self.offline_cur_s >= 3.0:
                self.terminated_reason = "OFFLINE_TIMEOUT"
                return self.terminated_reason

        if fw_state == FW_STATE_STOP_FINISH:
            self.terminated_reason = "STOP_FINISH"
            return self.terminated_reason
        if fw_state == FW_STATE_STOP_LOST:
            self.terminated_reason = "STOP_LOST"
            return self.terminated_reason

        return None

    def update_fast(
        self,
        sim_time_s: float,
        dt_s: float,
        x_mm: float,
        y_mm: float,
        z_mm: float,
        extractor: PhysicsMetricsExtractor,
        fw_state: int,
        norm_bits: int,
    ) -> str | None:
        """Fast allocation-free scoring update using extractor.fast_* scalar fields."""
        self.max_slip_pct = max(self.max_slip_pct, extractor.fast_slip_pct)
        self.max_grip_util_pct = max(self.max_grip_util_pct, extractor.fast_grip_util_pct)
        self.bump_max_dz_mm = max(self.bump_max_dz_mm, extractor.fast_bump_dz_mm)

        scraping = extractor.fast_scrape_force > 0.05
        if scraping and not self._was_scraping:
            self.scrape_count += 1
        self._was_scraping = scraping

        for gid in extractor.active_penalty_gids:
            last_t = self._last_penalty_hit_s.get(gid, -10.0)
            if sim_time_s - last_t >= 0.5:
                self._last_penalty_hit_s[gid] = sim_time_s
                self.penalty_hits += 1
                self.penalty_time_s += self._penalty_by_gid.get(gid, 5.0)

        if extractor.active_obstacle_gids and (sim_time_s - self._last_obs_hit_s >= 0.5):
            self._last_obs_hit_s = sim_time_s
            self.obstacle_hits += 1

        if abs(extractor.fast_roll_deg) > 65.0 or abs(extractor.fast_pitch_deg) > 65.0:
            self.terminated_reason = "FLIPPED"
            return self.terminated_reason

        w = self.handles.track.width_mm
        h = self.handles.track.height_mm
        if z_mm < -50.0 or x_mm < -200.0 or x_mm > w + 200.0 or y_mm < -200.0 or y_mm > h + 200.0:
            self.terminated_reason = "OUT_OF_BOUNDS"
            return self.terminated_reason

        wheels_touching = (extractor.fast_fn_l > 0.02) and (extractor.fast_fn_r > 0.02)
        on_line = wheels_touching and self._is_robot_on_line(x_mm, y_mm, extractor.fast_yaw_deg, norm_bits)
        if on_line or fw_state == FW_STATE_STOP_FINISH:
            self.offline_cur_s = 0.0
        else:
            self.offline_cur_s += dt_s
            self.offline_max_s = max(self.offline_max_s, self.offline_cur_s)
            if self.offline_cur_s >= 3.0:
                self.terminated_reason = "OFFLINE_TIMEOUT"
                return self.terminated_reason

        if fw_state == FW_STATE_STOP_FINISH:
            self.terminated_reason = "STOP_FINISH"
            return self.terminated_reason
        if fw_state == FW_STATE_STOP_LOST:
            self.terminated_reason = "STOP_LOST"
            return self.terminated_reason

        return None

    def finalize(
        self,
        elapsed_time_s: float,
        x_mm: float,
        y_mm: float,
        yaw_deg: float,
        fw_state: int,
        distance_mm: float,
        realtime_factor: float = 0.0,
        fallback_reason: str = "TIME_LIMIT",
    ) -> RunResult:
        """Produce final RunResult per HRC 2026 competition rules."""
        inside_box, corners_in = check_chassis_in_finish_box(x_mm, y_mm, yaw_deg, self.handles)
        reason = self.terminated_reason or fallback_reason
        valid = (
            reason == "STOP_FINISH"
            and fw_state == FW_STATE_STOP_FINISH
            and inside_box
            and self.offline_max_s < 3.0
        )
        return RunResult(
            valid=valid,
            finish_reason=reason,
            elapsed_time_s=elapsed_time_s,
            penalty_time_s=self.penalty_time_s,
            bonus_time_s=0.0,
            final_time_s=elapsed_time_s + self.penalty_time_s,
            inside_finish_box=inside_box,
            corners_inside_count=corners_in,
            offline_duration_max_s=self.offline_max_s,
            penalty_hits=self.penalty_hits,
            obstacle_hits=self.obstacle_hits,
            scrape_count=self.scrape_count,
            max_slip_pct=self.max_slip_pct,
            max_grip_utilization_pct=self.max_grip_util_pct,
            bump_max_dz_mm=self.bump_max_dz_mm,
            distance_mm=distance_mm,
            realtime_factor=realtime_factor,
        )
