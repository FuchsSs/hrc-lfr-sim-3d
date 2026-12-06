"""Integration & unit tests for 3D speed bumps, chassis scrape, motor brake/coast, and HRC scorer."""

from __future__ import annotations

from sim.core import (
    DrivetrainModel,
    FinishZone,
    Obstacle,
    RobotParams,
    RunScorer,
    SimulationSession,
    SpeedBumpGroup,
    Stroke,
    TrackSpec,
    ZoneMarker,
    check_chassis_in_finish_box,
    run_headless,
)
from sim.core.motor_model import MODE_BRAKE, MODE_COAST, MODE_FWD


def _bump_track() -> TrackSpec:
    return TrackSpec(
        name="bump_course",
        width_mm=2200,
        height_mm=1000,
        strokes=[Stroke(kind="line", points_mm=[(150, 500), (1850, 500)], width_mm=18.0)],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=200, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="solid_box", cx_mm=1900, cy_mm=500, heading_deg=0.0),
        speed_bumps=[
            SpeedBumpGroup(
                cx_mm=800.0,
                cy_mm=500.0,
                heading_deg=0.0,
                count=3,
                spacing_mm=100.0,
                length_mm=100.0,
                width_mm=18.0,
                height_mm=6.0,
                color="white",
            )
        ],
    )


def test_3d_speed_bump_oscillation_and_no_scrape_with_10mm_clearance() -> None:
    track = _bump_track()
    robot = RobotParams(chassis_clearance_mm=10.0, sensor_height_mm=9.0)
    res, frames = run_headless(track, robot=robot, max_time_s=25.0, record_telemetry=True)

    assert res.valid, f"Expected valid STOP_FINISH over 3x 6mm bumps, got {res}"
    assert res.scrape_count == 0
    assert res.bump_max_dz_mm >= 2.5

    # Verify weight balance across wheels + caster ~ 0.55 kg * 9.81 m/s^2 = 5.3955 N
    avg_fz = sum(
        f.physics.normal_force_l_n + f.physics.normal_force_r_n + f.physics.normal_force_caster_n
        for f in frames[:100]
    ) / 100.0
    assert 4.5 <= avg_fz <= 6.2


def test_low_clearance_chassis_scrape_detected() -> None:
    track = _bump_track()
    robot = RobotParams(chassis_clearance_mm=4.0, sensor_height_mm=4.0)
    session = SimulationSession(track, robot=robot, include_floor_texture=False)

    max_scrape_f = 0.0
    any_scrape = False
    for _ in range(1400):
        frame, term = session.step_control_cycle()
        assert frame is not None
        if frame.physics.chassis_scrape:
            any_scrape = True
            max_scrape_f = max(max_scrape_f, frame.physics.scrape_force_n)
        if term is not None:
            break

    assert any_scrape is True
    assert max_scrape_f > 0.2
    assert session.scorer.scrape_count >= 1


def test_motor_short_brake_vs_coast_and_battery_sag() -> None:
    robot = RobotParams()
    dt_model = DrivetrainModel(robot, battery_soc=0.8)
    v_oc = dt_model.v_oc

    out_fwd = dt_model.step(MODE_FWD, MODE_FWD, 78.0, 78.0, 5.0, 5.0)
    assert out_fwd.torque_l_nm > 0.05
    assert out_fwd.current_l_a > 0.2
    assert out_fwd.battery_v < v_oc

    out_brake = dt_model.step(MODE_BRAKE, MODE_BRAKE, 0.0, 0.0, 25.0, 25.0)
    out_coast = dt_model.step(MODE_COAST, MODE_COAST, 0.0, 0.0, 25.0, 25.0)

    # Short-Brake develops much stronger opposing torque than open-circuit Coast
    assert out_brake.torque_l_nm < 0.0
    assert abs(out_brake.torque_l_nm) > 5.0 * abs(out_coast.torque_l_nm)
    assert out_brake.current_l_a == 0.0
    assert out_coast.current_l_a == 0.0


def test_scorer_finish_box_corners_and_penalty_and_offline() -> None:
    track = TrackSpec(
        name="scorer_unit",
        width_mm=2000,
        height_mm=1000,
        strokes=[Stroke(kind="line", points_mm=[(150, 500), (1500, 500)], width_mm=18.0)],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=200, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="border_box", cx_mm=1700, cy_mm=500, heading_deg=0.0),
        obstacles=[
            Obstacle(
                shape="cylinder",
                role="penalty_prop",
                cx_mm=300.0,
                cy_mm=500.0,  # Directly on path to trigger deterministic contact
                diameter_mm=30.0,
                height_mm=50.0,
                penalty_s=5.0,
            )
        ],
    )
    session = SimulationSession(track, include_floor_texture=False)
    # Centered inside 300x300 box (rear -60, front +145 -> axle at 1700 - 42.5 = 1657.5)
    ok, count = check_chassis_in_finish_box(1657.5, 500.0, 0.0, session.handles)
    assert ok is True
    assert count == 4

    # Protruding past front border (1700 + 150 = 1850; axle at 1720 -> front at 1865)
    ok_out, count_out = check_chassis_in_finish_box(1720.0, 500.0, 0.0, session.handles)
    assert ok_out is False
    assert count_out < 4

    # Drive straight into penalty prop and verify penalty hit counted
    for _ in range(300):
        _, term = session.step_control_cycle(build_frame=False)
        if term is not None:
            break
    assert session.scorer.penalty_hits >= 1
    assert session.scorer.penalty_time_s >= 5.0
