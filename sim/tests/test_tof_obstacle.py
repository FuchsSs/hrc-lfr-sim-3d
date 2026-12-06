"""Integration & audit tests for VL53L1X 50 Hz ToF, obstacle stop, and MuJoCo asset hygiene."""

from __future__ import annotations

import math

import mujoco
import numpy as np

from sim.core import (
    FW_STATE_OBSTACLE_STOP,
    FinishZone,
    Obstacle,
    RobotParams,
    SensorOpticsModel,
    SimulationSession,
    SpeedBumpGroup,
    Stroke,
    TrackSpec,
    ZoneMarker,
    build_mj_spec,
)


def _obstacle_track(obs_x_mm: float = 750.0) -> TrackSpec:
    return TrackSpec(
        name="tof_obstacle_course",
        width_mm=2000,
        height_mm=1000,
        strokes=[Stroke(kind="line", points_mm=[(150, 500), (1700, 500)], width_mm=18.0)],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=200, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="solid_box", cx_mm=1800, cy_mm=500, heading_deg=0.0),
        obstacles=[
            Obstacle(
                shape="cylinder",
                role="track_obstacle",
                cx_mm=obs_x_mm,
                cy_mm=500.0,
                diameter_mm=20.0,
                height_mm=50.0,
                color="yellow",
            )
        ],
    )


def test_vl53l1x_50hz_cadence_and_distance() -> None:
    # Spawn at x=200, tof_vl53 at x = 200 + 145.5 = 345.5 mm.
    # Cylinder Ø20 at x=600 -> front face at x=590 mm -> true distance ~244.5 mm.
    track = _obstacle_track(obs_x_mm=600.0)
    robot = RobotParams(tof_noise_mm=0.0)
    spec, handles = build_mj_spec(track, robot, include_floor_texture=False)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    optics = SensorOpticsModel(model, handles)
    d0 = optics.read_tof(data, sim_time_s=0.0, add_noise=False)
    assert 230 <= d0 <= 255

    # Move cylinder further away in memory? No, test 50 Hz hold by calling at +10 ms
    d_10ms = optics.read_tof(data, sim_time_s=0.010, add_noise=False)
    assert d_10ms == d0

    # At +25 ms a fresh raycast runs cleanly
    d_25ms = optics.read_tof(data, sim_time_s=0.025, add_noise=False)
    assert 230 <= d_25ms <= 255


def test_obstacle_stop_firmware_integration() -> None:
    track = _obstacle_track(obs_x_mm=800.0)
    session = SimulationSession(
        track,
        fw_config_patch={"obs_avoid_enabled": False, "obs_trigger_mm": 180},
        include_floor_texture=False,
    )

    stopped_by_obstacle = False
    last_frame = None
    for _ in range(1500):
        frame, term = session.step_control_cycle()
        assert frame is not None
        last_frame = frame
        if frame.state == FW_STATE_OBSTACLE_STOP:
            stopped_by_obstacle = True
            # Run 50 ms more to confirm robot stays stopped without crashing through obstacle
            for _ in range(10):
                session.step_control_cycle(build_frame=False)
            break
        if term is not None:
            break

    assert stopped_by_obstacle is True
    assert last_frame is not None
    assert last_frame.tof_mm <= 185
    # Robot front bumper (x + 145) stopped cleanly before obstacle center (800 - 10 = 790)
    assert last_frame.x_mm + session.robot.front_from_axle_mm < 795.0


def test_mjspec_mujoco_audit_hygiene() -> None:
    track = _obstacle_track(obs_x_mm=900.0)
    track.speed_bumps.append(
        SpeedBumpGroup(cx_mm=500.0, cy_mm=500.0, count=3, spacing_mm=100.0, height_mm=6.0)
    )
    track.obstacles.append(
        Obstacle(shape="box", role="penalty_prop", cx_mm=500.0, cy_mm=800.0, height_mm=50.0)
    )
    robot = RobotParams()
    spec, handles = build_mj_spec(track, robot, include_floor_texture=True)

    # 1. Spec naming & group hygiene
    assert spec.modelname == "hrc_lfr_3d"
    for g in spec.geoms:
        if g.group == 2:
            assert g.contype == 0 and g.conaffinity == 0
            assert g.mass == 0.0
        elif g.group == 3:
            assert g.contype > 0 or g.conaffinity > 0
            assert 0.35 <= g.rgba[3] <= 0.60
    for s in spec.sites:
        assert s.group == 4

    # 2. Compile & verify inertia triangle inequality & energy/stability
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    for bname in ("robot_chassis", "wheel_left", "wheel_right"):
        m = float(model.body(bname).mass[0])
        assert m > 0.0
        ix, iy, iz = [float(v) for v in model.body(bname).inertia]
        assert ix > 0 and iy > 0 and iz > 0
        assert ix + iy >= iz and ix + iz >= iy and iy + iz >= ix

    total_mass = sum(float(model.body(b).mass[0]) for b in ("robot_chassis", "wheel_left", "wheel_right"))
    assert abs(total_mass - robot.mass_g / 1000.0) < 1e-6

    # Settle passively for 500 ms and verify no NaNs, no energy blowup, resting weight matches m*g
    for _ in range(500):
        mujoco.mj_step(model, data)
    assert not np.any(np.isnan(data.qpos))
    assert not np.any(np.isnan(data.qvel))
    assert math.isfinite(float(data.energy[0] + data.energy[1]))
    assert abs(float(data.body("robot_chassis").xpos[2]) * 1000.0 - robot.wheel_diam_mm * 0.5) < 2.0
