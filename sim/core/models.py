"""Pydantic v2 data models for HRC 2026 MuJoCo 3D line-follower simulator."""

from __future__ import annotations

import math
from typing import Literal
from pydantic import AliasChoices, BaseModel, Field, model_validator


class Stroke(BaseModel):
    """A single track stroke (straight line, polyline, circular arc, or dashed segment)."""

    kind: Literal["line", "arc", "polyline", "dashed"] = "polyline"
    points_mm: list[tuple[float, float]] = Field(default_factory=list)
    width_mm: float = Field(default=18.0, gt=0.0)
    dash_pattern_mm: list[float] | None = Field(
        default=None,
        description="Alternating [dash_mm, gap_mm] lengths; None means solid stroke.",
    )
    # Optional parametric circular arc specification (alternative to polyline points)
    center_mm: tuple[float, float] | None = None
    radius_mm: float | None = Field(default=None, gt=0.0)
    start_deg: float | None = None
    end_deg: float | None = None

    @model_validator(mode="after")
    def _validate_geometry(self) -> "Stroke":
        if self.kind == "arc":
            has_param = (
                self.center_mm is not None
                and self.radius_mm is not None
                and self.start_deg is not None
                and self.end_deg is not None
            )
            if not has_param and len(self.points_mm) < 2:
                raise ValueError(
                    "Arc stroke requires either (center_mm, radius_mm, start_deg, end_deg) or >=2 points_mm."
                )
        else:
            if len(self.points_mm) < 2:
                raise ValueError(f"Stroke of kind={self.kind!r} requires at least 2 points_mm.")
        if self.kind == "dashed" and self.dash_pattern_mm is None:
            self.dash_pattern_mm = [40.0, 60.0]
        if self.dash_pattern_mm is not None:
            if len(self.dash_pattern_mm) < 2 or any(v <= 0.0 for v in self.dash_pattern_mm):
                raise ValueError("dash_pattern_mm must have >=2 positive numbers [dash_mm, gap_mm].")
        return self


class InvertZone(BaseModel):
    """Region where track polarity inverts (black mat, white line)."""

    kind: Literal["rect", "polygon"] = "rect"
    cx_mm: float = 0.0
    cy_mm: float = 0.0
    width_mm: float = Field(default=400.0, gt=0.0)
    height_mm: float = Field(default=120.0, gt=0.0)
    angle_deg: float = 0.0
    points_mm: list[tuple[float, float]] = Field(default_factory=list)


class ZoneMarker(BaseModel):
    """Start zone marker and initial robot spawn pose."""

    kind: Literal["thin_line", "border_box", "solid_box"] = "thin_line"
    cx_mm: float = 400.0
    cy_mm: float = 1000.0
    heading_deg: float = 0.0
    width_mm: float = Field(default=300.0, gt=0.0)
    height_mm: float = Field(default=300.0, gt=0.0)
    line_width_mm: float = Field(default=18.0, gt=0.0)
    bar_length_mm: float = Field(default=120.0, gt=0.0)


class FinishZone(BaseModel):
    """Finish zone marker and 300x300 mm HRC 2026 stopping box."""

    kind: Literal["thin_line", "border_box", "solid_box"] = "border_box"
    cx_mm: float = 2400.0
    cy_mm: float = 1000.0
    heading_deg: float = 0.0
    width_mm: float = Field(default=300.0, gt=0.0)
    height_mm: float = Field(default=300.0, gt=0.0)
    border_width_mm: float = Field(default=18.0, gt=0.0)
    bar_length_mm: float = Field(default=120.0, gt=0.0)


class SpeedBumpGroup(BaseModel):
    """Group of consecutive 3D speed bumps (default HRC 2026: 3x 100x18x6mm @ 100mm)."""

    cx_mm: float
    cy_mm: float
    heading_deg: float = 0.0
    count: int = Field(default=3, ge=1, le=20)
    spacing_mm: float = Field(default=100.0, gt=0.0)
    length_mm: float = Field(default=100.0, gt=0.0, description="Span across the line (mm).")
    width_mm: float = Field(default=18.0, gt=0.0, description="Width along travel direction (mm).")
    height_mm: float = Field(default=6.0, gt=0.0, description="Physical height above floor (mm).")
    color: Literal["white", "black", "yellow", "custom"] = "white"
    rgba: tuple[float, float, float, float] | None = None


class Obstacle(BaseModel):
    """3D track obstacle (cylinder/box) or outer penalty prop."""

    shape: Literal["cylinder", "box"] = "cylinder"
    role: Literal["track_obstacle", "penalty_prop"] = "track_obstacle"
    cx_mm: float
    cy_mm: float
    diameter_mm: float = Field(default=20.0, gt=0.0)
    width_mm: float = Field(default=20.0, gt=0.0)
    depth_mm: float = Field(default=20.0, gt=0.0)
    height_mm: float = Field(default=50.0, gt=0.0)
    yaw_deg: float = 0.0
    color: Literal["yellow", "white", "red", "black"] = "yellow"
    penalty_s: float = Field(default=5.0, ge=0.0)
    mass_g: float = Field(default=30.0, gt=0.0)


class SurfaceOptics(BaseModel):
    """Mat optical & tire contact properties."""

    white_albedo: float = Field(default=0.90, ge=0.0, le=1.0)
    black_albedo: float = Field(default=0.06, ge=0.0, le=1.0)
    glossiness: float = Field(default=0.15, ge=0.0, le=1.0)
    shininess: float = Field(default=64.0, ge=1.0, le=512.0)
    friction_mu: float = Field(default=0.85, gt=0.0, le=3.0)


class LampSpec(BaseModel):
    """3D overhead or angled light source with IR spectrum ratio."""

    x_mm: float
    y_mm: float
    z_mm: float = Field(default=1200.0, gt=50.0)
    intensity: float = Field(default=1.0, ge=0.0, le=10.0)
    ir_ratio: float = Field(default=0.35, ge=0.0, le=2.0)
    color_rgb: tuple[float, float, float] = (1.0, 0.97, 0.92)


class LightingEnv(BaseModel):
    """Ambient IR leakage + lamp array."""

    ambient_ir: float = Field(default=0.05, ge=0.0, le=1.0)
    lamps: list[LampSpec] = Field(
        default_factory=lambda: [LampSpec(x_mm=1500.0, y_mm=1000.0, z_mm=1500.0, intensity=1.0, ir_ratio=0.35)]
    )


class TrackSpec(BaseModel):
    """Complete 2D/3D HRC 2026 competition field specification.

    Coordinate convention:
    - Units: millimeters (mm).
    - Origin (0, 0) is bottom-left corner of the field mat.
    - +X points right (East), +Y points up (North), +Z points out of the floor.
    - Heading 0 deg points along +X; +90 deg points along +Y (CCW).
    """

    name: str = "hrc_track"
    width_mm: int = Field(default=3000, ge=300, le=12000)
    height_mm: int = Field(default=2000, ge=300, le=12000)
    line_width_mm: float = Field(default=18.0, gt=0.0)
    strokes: list[Stroke] = Field(default_factory=list)
    invert_zones: list[InvertZone] = Field(default_factory=list)
    start_zone: ZoneMarker = Field(default_factory=ZoneMarker)
    finish_zone: FinishZone = Field(default_factory=FinishZone)
    speed_bumps: list[SpeedBumpGroup] = Field(default_factory=list)
    obstacles: list[Obstacle] = Field(default_factory=list)
    optics: SurfaceOptics = Field(
        default_factory=SurfaceOptics,
        validation_alias=AliasChoices("optics", "surface"),
    )
    lighting: LightingEnv = Field(default_factory=LightingEnv)
    spawn_override: dict[str, float] | None = Field(
        default=None,
        description="Optional user-dragged robot pose {'x_mm': ..., 'y_mm': ..., 'heading_deg': ...}.",
    )


class RobotParams(BaseModel):
    """Parametric 3D robot geometry, inertia, sensors, and drivetrain.

    Geometry defaults match HRC_2026_Official_Working_v5_4EyeLog/include/config.h.
    """

    track_width_mm: float = Field(default=135.0, gt=20.0)
    robot_width_mm: float = Field(default=165.0, gt=20.0)
    front_from_axle_mm: float = Field(default=145.0, gt=10.0)
    rear_from_axle_mm: float = Field(default=60.0, gt=5.0)
    sensor_from_axle_mm: float = Field(default=130.0, gt=10.0)
    wheel_diam_mm: float = Field(default=40.0, gt=10.0)
    wheel_width_mm: float = Field(default=12.0, gt=2.0)
    enc_cpr: float = Field(default=808.0, gt=1.0)

    mass_g: float = Field(default=550.0, gt=50.0)
    com_x_mm: float = Field(default=30.0, description="CoM X offset forward of rear drive axle (mm).")
    com_z_mm: float = Field(default=28.0, gt=5.0, description="CoM height above floor (mm).")
    sensor_height_mm: float = Field(default=9.0, gt=1.0, le=40.0)
    sensor_pitch_mm: float = Field(default=16.0, gt=4.0, le=40.0)
    chassis_clearance_mm: float = Field(default=10.0, gt=1.0, le=40.0)

    caster_x_mm: float = Field(default=115.0, gt=20.0)
    caster_radius_mm: float = Field(default=9.0, gt=2.0)
    caster_friction: float = Field(default=0.02, ge=0.0, le=0.5)

    tof_x_mm: float = Field(default=140.0, gt=20.0)
    tof_z_mm: float = Field(default=38.0, gt=5.0)
    tof_pitch_deg: float = Field(default=2.0, ge=-15.0, le=30.0)
    tof_roi: int = Field(default=8, ge=4, le=16)
    tof_max_mm: float = Field(default=1200.0, gt=100.0)
    tof_noise_mm: float = Field(default=2.0, ge=0.0)

    sensor_thresholds: list[float] = Field(default_factory=lambda: [0.45, 0.45, 0.45, 0.45, 0.45])
    sensor_hysteresis: float = Field(default=0.04, ge=0.0, le=0.25)
    sensor_noise_std: float = Field(default=0.015, ge=0.0, le=0.2)

    battery_v_nominal: float = Field(default=7.4, gt=4.0, le=12.0)
    battery_v_full: float = Field(default=8.2, gt=4.0, le=12.0)
    battery_internal_r_ohm: float = Field(default=0.12, ge=0.0, le=2.0)
    motor_no_load_rpm_6v: float = Field(default=500.0, gt=50.0)
    motor_stall_torque_nm_6v: float = Field(default=0.22, gt=0.01)
    motor_armature_r_ohm: float = Field(default=2.8, gt=0.1)
    motor_gear_damping: float = Field(default=2.0e-4, ge=0.0)
    pwm_deadzone_pct: float = Field(default=15.0, ge=0.0, le=50.0)

    custom_stl_path: str | None = None
    body_shape: Literal["box", "rounded", "delta", "circle", "cad_mesh"] = "box"
    mesh_offset_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mesh_rot_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)
    mesh_scale: float = Field(default=1.0, gt=0.01, le=100.0)

    sensor_count: int = Field(default=5, ge=3, le=16)
    sensor_layout: Literal["line", "arc", "v", "custom"] = "line"
    sensor_arc_radius_mm: float = Field(default=120.0, ge=20.0, le=500.0)
    sensor_v_angle_deg: float = Field(default=25.0, ge=0.0, le=75.0)
    custom_sensors_mm: list[tuple[float, float]] | None = None

    def get_sensor_positions_mm(self) -> list[tuple[float, float]]:
        """Return [(x_forward_mm, y_left_mm), ...] for S1 (far-left) .. Sn (far-right)."""
        n = int(self.sensor_count)
        if self.sensor_layout == "custom" and self.custom_sensors_mm and len(self.custom_sensors_mm) >= 3:
            return [(float(x), float(y)) for x, y in self.custom_sensors_mm[:16]]

        mid = 0.5 * (n - 1)
        out: list[tuple[float, float]] = []
        for i in range(n):
            k = mid - i  # +left for S1 (i=0), -right for Sn (i=n-1)
            if self.sensor_layout == "arc":
                r = max(20.0, float(self.sensor_arc_radius_mm))
                th = k * float(self.sensor_pitch_mm) / r
                xf = float(self.sensor_from_axle_mm) - r * (1.0 - math.cos(th))
                yl = r * math.sin(th)
                out.append((round(xf, 2), round(yl, 2)))
            elif self.sensor_layout == "v":
                ang = math.radians(float(self.sensor_v_angle_deg))
                xf = float(self.sensor_from_axle_mm) - abs(k) * float(self.sensor_pitch_mm) * math.sin(ang)
                yl = k * float(self.sensor_pitch_mm) * math.cos(ang)
                out.append((round(xf, 2), round(yl, 2)))
            else:
                out.append((round(float(self.sensor_from_axle_mm), 2), round(k * float(self.sensor_pitch_mm), 2)))
        return out

    def get_sensor_thresholds(self) -> list[float]:
        """Return threshold list padded/truncated to match sensor_count."""
        n = len(self.get_sensor_positions_mm())
        base = list(self.sensor_thresholds) if self.sensor_thresholds else [0.45]
        if len(base) >= n:
            return [float(x) for x in base[:n]]
        return [float(x) for x in base] + [float(base[-1])] * (n - len(base))


class Physics3DMetrics(BaseModel):
    """Real-time 3D rigid-body & contact telemetry extracted from MuJoCo."""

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
    sensor_heights_mm: list[float] = Field(default_factory=lambda: [9.0, 9.0, 9.0, 9.0, 9.0])
    bump_max_dz_mm: float = 0.0
    chassis_scrape: bool = False
    scrape_force_n: float = 0.0
    motor_torque_nm: tuple[float, float] = (0.0, 0.0)
    motor_current_a: tuple[float, float] = (0.0, 0.0)
    battery_v: float = 7.8
    kinetic_energy_j: float = 0.0


class TelemetryFrame(BaseModel):
    """Single 200 Hz (or downsampled) telemetry snapshot combining firmware & 3D physics."""

    sim_time_s: float
    x_mm: float
    y_mm: float
    z_mm: float
    yaw_deg: float
    speed_mm_s: float
    state: int
    state_name: str
    raw_bits: int
    black_bits: int
    norm_bits: int
    ir_analog: list[float]
    tof_mm: int
    distance_mm: float
    position_error: float
    pwm_left_cmd: float
    pwm_right_cmd: float
    pwm_left_applied: float
    pwm_right_applied: float
    left_mode: int
    right_mode: int
    color_inverted: bool
    junction_count: int
    finish_armed: bool
    physics: Physics3DMetrics


class RunResult(BaseModel):
    """Final HRC 2026 run scoring & physics summary."""

    valid: bool
    finish_reason: str
    elapsed_time_s: float
    penalty_time_s: float = 0.0
    bonus_time_s: float = 0.0
    final_time_s: float
    inside_finish_box: bool = False
    corners_inside_count: int = 0
    offline_duration_max_s: float = 0.0
    penalty_hits: int = 0
    obstacle_hits: int = 0
    scrape_count: int = 0
    max_slip_pct: float = 0.0
    max_grip_utilization_pct: float = 0.0
    bump_max_dz_mm: float = 0.0
    distance_mm: float = 0.0
    realtime_factor: float = 0.0
