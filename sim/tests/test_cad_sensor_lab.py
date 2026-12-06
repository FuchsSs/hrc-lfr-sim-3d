"""Unit tests for CAD mesh import, dynamic robot/sensor designer, spawn_override, and Sensor Lab."""

from __future__ import annotations

from pathlib import Path

import trimesh

from sim.core.cad_loader import import_cad_file
from sim.core.mjcf_builder import build_mj_spec, compute_spawn_pose_mm
from sim.core.models import RobotParams, TrackSpec
from sim.core.sensor_lab import measure_sensor_sweep


def test_cad_loader_stl_mm_to_meters(tmp_path: Path) -> None:
    box = trimesh.creation.box(extents=[160.0, 120.0, 30.0])
    src = tmp_path / "sample_chassis.stl"
    box.export(src)

    info = import_cad_file(src, unit="mm", output_name="test_sample_chassis")
    assert Path(info.stl_path).is_file()
    assert abs(info.size_mm[0] - 160.0) < 1e-3
    assert abs(info.size_mm[1] - 120.0) < 1e-3
    assert abs(info.size_mm[2] - 30.0) < 1e-3
    assert info.faces > 0


def test_dynamic_robot_layouts_and_spawn_override() -> None:
    for layout in ("line", "arc", "v"):
        rob = RobotParams(body_shape="delta", sensor_count=8, sensor_layout=layout)
        pts = rob.get_sensor_positions_mm()
        assert len(pts) == 8

    rob8 = RobotParams(body_shape="delta", sensor_count=8, sensor_layout="arc")
    track = TrackSpec(spawn_override={"x_mm": 1234.0, "y_mm": 567.0, "heading_deg": 45.0})
    sx, sy, sh = compute_spawn_pose_mm(track, rob8)
    assert sx == 1234.0
    assert sy == 567.0
    assert sh == 45.0

    spec, _handles = build_mj_spec(track, rob8)
    model = spec.compile()
    assert model is not None
    for i in range(1, 9):
        site_id = model.site(f"s{i}").id
        assert site_id >= 0


def test_sensor_lab_sweep() -> None:
    rob = RobotParams(sensor_count=5, sensor_layout="line")
    res = measure_sensor_sweep(rob, line_width_mm=18.0)
    assert len(res.eyes) == 5
    assert len(res.offsets_mm) > 10
    for rep in res.eyes:
        assert 0 <= rep.min_1023 < rep.max_1023 <= 1023
        assert rep.contrast > 0.3
        assert rep.snr_db > 10.0
        assert rep.edge_sensitivity_per_mm > 0.0
        assert 0.1 <= rep.recommended_threshold <= 0.9
