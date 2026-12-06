"""Shared Snapshot and Event messages between SimPlugin and ViewerPlugin."""

from __future__ import annotations

import dataclasses
from mujoco.studio import messages


@dataclasses.dataclass(frozen=True)
class SimCommandEvent(messages.Event):
    """UI -> sim: discrete simulation & firmware commands."""

    action: str  # "start" | "pause" | "reset" | "reload_track"
    track_name: str | None = None


@dataclasses.dataclass(frozen=True)
class TrackSelectEvent(messages.Event):
    """UI -> sim: load a specific track file from sim/tracks/ into active simulation."""

    track_name: str


@dataclasses.dataclass(frozen=True)
class PlaybackSpeedEvent(messages.Event):
    """UI -> sim: set simulation playback speed multiplier (e.g. 0.5, 1.0, 2.0)."""

    speed_mult: float = 1.0


@dataclasses.dataclass(frozen=True)
class SetRobotPoseEvent(messages.Event):
    """UI -> sim: pick and place the 3D robot at any (x_mm, y_mm, heading_deg) on the field."""

    x_mm: float
    y_mm: float
    heading_deg: float = 0.0
    reset_firmware: bool = True


@dataclasses.dataclass(frozen=True)
class RunSensorSweepEvent(messages.Event):
    """UI -> sim: run 3D MuJoCo lateral sweep to measure sensor sensitivity & contrast."""

    line_width_mm: float = 18.0


@dataclasses.dataclass(frozen=True)
class ApplyRecommendedThresholdsEvent(messages.Event):
    """UI -> sim: apply recommended thresholds from latest sensor sweep."""

    thresholds: tuple[float, ...] = ()


@dataclasses.dataclass(frozen=True)
class SensorSweepSnapshot(messages.Snapshot):
    """sim -> UI: latest sensor sensitivity sweep table."""

    line_width_mm: float = 18.0
    rows: tuple[tuple[str, float, float, int, int, float, float, float, float, str], ...] = ()


@dataclasses.dataclass(frozen=True)
class OpticsConfig(messages.Snapshot):
    """UI -> sim: optical surface and ambient IR parameters."""

    glossiness: float = 0.15
    ambient_ir: float = 0.05
    noise_std: float = 0.015


@dataclasses.dataclass(frozen=True)
class RobotConfig(messages.Snapshot):
    """UI -> sim: 3D robot physical & sensor geometry parameters (rebuilds MjSpec)."""

    sensor_height_mm: float = 9.0
    mass_g: float = 550.0
    com_x_mm: float = 30.0
    friction_mu: float = 0.85


@dataclasses.dataclass(frozen=True)
class FirmwareConfig(messages.Snapshot):
    """UI -> sim: live-tunable HRC v5 firmware g_cfg parameters."""

    base_pwm: float = 10.0
    kp: float = 8.0
    kd: float = 4.0
    pivot_pwm: float = 12.0
    obs_avoid_enabled: bool = False
    route_plan: str = ""


@dataclasses.dataclass(frozen=True)
class SimSnapshot(messages.Snapshot):
    """sim -> UI: latest-wins 3D physics, BFD-1000, ToF, firmware, and HRC 2026 score."""

    sim_time_s: float = 0.0
    running: bool = False
    track_name: str = "default_oval"
    available_tracks: tuple[str, ...] = ()
    realtime_factor: float = 1.0
    track_width_mm: int = 3000
    track_height_mm: int = 2000
    track_preview_lines: tuple[tuple[float, float, float, float], ...] = ()
    sensor_count: int = 5

    # Pose & kinematics
    robot_pos_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    robot_quat: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    speed_mm_s: float = 0.0
    distance_mm: float = 0.0

    # BFD-1000 5-eye IR & ToF VL53L1X
    ir_analog: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    ir_glare: tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)
    sensor_thresholds: tuple[float, ...] = (0.45, 0.45, 0.45, 0.45, 0.45)
    raw_bits: int = 0
    black_bits: int = 0
    norm_bits: int = 0
    tof_mm: int = 1200
    tof_origin_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    tof_dir_world: tuple[float, float, float] = (1.0, 0.0, 0.0)
    tof_hit_pos_m: tuple[float, float, float] | None = None

    # Firmware state & PID
    fw_state: int = 0
    fw_state_name: str = "IDLE"
    position_error: float = 0.0
    pid_out: float = 0.0
    pwm_left_cmd: float = 0.0
    pwm_right_cmd: float = 0.0
    pwm_left_applied: float = 0.0
    pwm_right_applied: float = 0.0
    left_mode: int = 0
    right_mode: int = 0
    color_inverted: bool = False
    junction_count: int = 0
    finish_armed: bool = False

    # 3D Physics metrics
    mass_kg: float = 0.55
    com_mm: tuple[float, float, float] = (0.0, 0.0, 28.0)
    inertia_diag: tuple[float, float, float] = (0.0, 0.0, 0.0)
    normal_force_l_n: float = 0.0
    normal_force_r_n: float = 0.0
    normal_force_caster_n: float = 0.0
    wheel_slip_l_pct: float = 0.0
    wheel_slip_r_pct: float = 0.0
    lateral_force_n: float = 0.0
    centrifugal_force_n: float = 0.0
    max_grip_n: float = 0.0
    grip_utilization_pct: float = 0.0
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    yaw_deg: float = 0.0
    gyro_dps: tuple[float, float, float] = (0.0, 0.0, 0.0)
    sensor_heights_mm: tuple[float, ...] = (9.0, 9.0, 9.0, 9.0, 9.0)
    bump_max_dz_mm: float = 0.0
    chassis_scrape: bool = False
    scrape_force_n: float = 0.0
    motor_torque_nm: tuple[float, float] = (0.0, 0.0)
    motor_current_a: tuple[float, float] = (0.0, 0.0)
    battery_v: float = 7.8
    kinetic_energy_j: float = 0.0

    # HRC 2026 Scorer
    score_valid: bool = True
    score_reason: str = "READY"
    elapsed_time_s: float = 0.0
    penalty_time_s: float = 0.0
    final_time_s: float = 0.0
    inside_finish_box: bool = False
    corners_inside_count: int = 0
    offline_duration_max_s: float = 0.0
    penalty_hits: int = 0
    obstacle_hits: int = 0
    scrape_count: int = 0
    scrape_pos_m: tuple[float, float, float] | None = None
    collision_pos_m: tuple[float, float, float] | None = None

    # Active config echo (to keep UI synchronized on reload/track change)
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
    fw_loaded: bool = False
    status_note: str = ""
