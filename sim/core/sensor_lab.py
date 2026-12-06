"""Sensor Calibration & Sensitivity Lab (sweeps line across BFD-1000/IR array in MuJoCo 3D)."""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from sim.core.mjcf_builder import build_mj_spec
from sim.core.models import (
    FinishZone,
    LightingEnv,
    RobotParams,
    Stroke,
    SurfaceOptics,
    TrackSpec,
    ZoneMarker,
)
from sim.core.optics import SensorOpticsModel


@dataclass
class EyeSensitivityReport:
    """Measured optical & comparator metrics for one IR eye."""

    eye_index: int
    name: str
    pos_x_mm: float
    pos_y_mm: float
    height_mm: float
    min_ir: float
    max_ir: float
    min_1023: int
    max_1023: int
    contrast: float
    noise_std_ir: float
    snr_db: float
    edge_sensitivity_per_mm: float
    current_threshold: float
    recommended_threshold: float
    glare_margin: float
    status: str  # "OK" | "LOW_CONTRAST" | "GLARE_RISK"


@dataclass
class SensorSweepResult:
    """Full lateral sweep & noise benchmark across all eyes."""

    line_width_mm: float
    offsets_mm: list[float]
    curves_ir: list[list[float]]   # [eye_idx][sample_idx]
    curves_1023: list[list[int]]   # [eye_idx][sample_idx] (Arduino/rNest 0..1023 scale)
    eyes: list[EyeSensitivityReport]


def _ir_to_1023(ir_val: float, white_ref: float = 0.95) -> int:
    # rNest convention: white mat ~ 40, black tape ~ 970 (0..1023)
    norm = max(0.0, min(1.0, 1.0 - ir_val / max(0.2, white_ref)))
    return int(round(40.0 + norm * 930.0))


def measure_sensor_sweep(
    robot: RobotParams,
    optics: SurfaceOptics | None = None,
    lighting: LightingEnv | None = None,
    line_width_mm: float = 18.0,
    span_mm: float = 70.0,
    step_mm: float = 2.5,
    noise_samples: int = 12,
) -> SensorSweepResult:
    """Sweep a straight black line laterally beneath the 3D robot in MuJoCo and measure sensitivity."""
    optics = optics or SurfaceOptics()
    lighting = lighting or LightingEnv()

    # Calibration bench track with a single vertical black line along X = 600 mm
    cal_track = TrackSpec(
        name="sensor_cal_bench",
        width_mm=1200,
        height_mm=1000,
        line_width_mm=line_width_mm,
        strokes=[
            Stroke(kind="line", points_mm=[(600.0, 150.0), (600.0, 850.0)], width_mm=line_width_mm),
        ],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=470.0, cy_mm=500.0, heading_deg=0.0, line_width_mm=4.0),
        finish_zone=FinishZone(kind="thin_line", cx_mm=800.0, cy_mm=500.0, heading_deg=0.0),
        optics=optics,
        lighting=lighting,
    )

    spec, handles = build_mj_spec(cal_track, robot, include_floor_texture=False)
    model = spec.compile()
    data = mujoco.MjData(model)
    optics_model = SensorOpticsModel(model, handles, seed=123)

    qpos_addr = model.joint("chassis_freejoint").qposadr[0]
    wheel_r = robot.wheel_diam_mm / 2000.0

    # Align sensor bar center X at X=600mm, facing +Y (heading=90 deg) so Y-axis of sensor bar crosses the line
    # Actually facing +Y (90 deg) puts robot +X_body along +Y_world, and +Y_body (sensor left) along -X_world!
    yaw_rad = math.radians(90.0)
    quat = [math.cos(yaw_rad * 0.5), 0.0, 0.0, math.sin(yaw_rad * 0.5)]

    n_eyes = len(robot.get_sensor_positions_mm())
    sensor_pts = robot.get_sensor_positions_mm()
    thresholds = robot.get_sensor_thresholds()
    avg_x_mm = sum(p[0] for p in sensor_pts) / max(1, n_eyes)

    offsets = np.arange(-span_mm, span_mm + 0.5 * step_mm, step_mm).tolist()
    curves_ir: list[list[float]] = [[] for _ in range(n_eyes)]
    curves_1023: list[list[int]] = [[] for _ in range(n_eyes)]
    eye_heights: list[float] = [robot.sensor_height_mm] * n_eyes

    for off_mm in offsets:
        # Place robot so sensor_pts[center] is at X = 600 + off_mm
        rx_m = (600.0 + off_mm) * 0.001
        ry_m = (500.0 - avg_x_mm) * 0.001
        data.qpos[qpos_addr : qpos_addr + 3] = [rx_m, ry_m, wheel_r]
        data.qpos[qpos_addr + 3 : qpos_addr + 7] = quat
        mujoco.mj_kinematics(model, data)

        ir_vals, _, _, h_vals = optics_model.read_ir_eyes(
            data, surface=optics, lighting=lighting, robot=robot, add_noise=False
        )
        for i in range(n_eyes):
            curves_ir[i].append(round(float(ir_vals[i]), 4))
            curves_1023[i].append(_ir_to_1023(float(ir_vals[i]), white_ref=optics.white_albedo))
            eye_heights[i] = float(h_vals[i])

    # Measure noise std on white mat (far from line)
    rx_m = 200.0 * 0.001
    ry_m = 500.0 * 0.001
    data.qpos[qpos_addr : qpos_addr + 3] = [rx_m, ry_m, wheel_r]
    data.qpos[qpos_addr + 3 : qpos_addr + 7] = quat
    mujoco.mj_kinematics(model, data)
    noise_buf = [[] for _ in range(n_eyes)]
    for _ in range(max(4, noise_samples)):
        ir_noisy, _, _, _ = optics_model.read_ir_eyes(
            data, surface=optics, lighting=lighting, robot=robot, add_noise=True
        )
        for i in range(n_eyes):
            noise_buf[i].append(float(ir_noisy[i]))

    reports: list[EyeSensitivityReport] = []
    for i in range(n_eyes):
        arr = np.asarray(curves_ir[i], dtype=np.float64)
        min_ir = float(np.min(arr))
        max_ir = float(np.max(arr))
        contrast = max(0.0, max_ir - min_ir)
        noise_std = float(np.std(noise_buf[i])) if len(noise_buf[i]) > 1 else 0.01
        snr_db = 20.0 * math.log10(max(1e-6, contrast) / max(1e-5, noise_std))

        # Max absolute derivative d(IR)/d(offset_mm) -> edge sharpness
        grads = np.abs(np.gradient(arr, step_mm))
        edge_slope = float(np.max(grads)) if len(grads) > 0 else 0.0

        rec_thresh = 0.5 * (min_ir + max_ir)
        cur_thresh = float(thresholds[i])
        glare_margin = cur_thresh - min_ir

        if contrast < 0.25:
            status = "LOW_CONTRAST"
        elif glare_margin < 0.08:
            status = "GLARE_RISK"
        else:
            status = "OK"

        reports.append(
            EyeSensitivityReport(
                eye_index=i,
                name=f"S{i + 1}",
                pos_x_mm=sensor_pts[i][0],
                pos_y_mm=sensor_pts[i][1],
                height_mm=round(eye_heights[i], 2),
                min_ir=round(min_ir, 4),
                max_ir=round(max_ir, 4),
                min_1023=_ir_to_1023(max_ir, white_ref=optics.white_albedo),
                max_1023=_ir_to_1023(min_ir, white_ref=optics.white_albedo),
                contrast=round(contrast, 4),
                noise_std_ir=round(noise_std, 4),
                snr_db=round(snr_db, 1),
                edge_sensitivity_per_mm=round(edge_slope, 4),
                current_threshold=round(cur_thresh, 3),
                recommended_threshold=round(rec_thresh, 3),
                glare_margin=round(glare_margin, 3),
                status=status,
            )
        )

    return SensorSweepResult(
        line_width_mm=line_width_mm,
        offsets_mm=[round(o, 2) for o in offsets],
        curves_ir=curves_ir,
        curves_1023=curves_1023,
        eyes=reports,
    )
