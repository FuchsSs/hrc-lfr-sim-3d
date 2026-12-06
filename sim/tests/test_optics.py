"""Unit & integration tests for 1px/mm track rasterization and BFD-1000 IR optics."""

from __future__ import annotations

import mujoco
import numpy as np

from sim.core import (
    FinishZone,
    InvertZone,
    LampSpec,
    LightingEnv,
    RobotParams,
    SensorOpticsModel,
    Stroke,
    SurfaceOptics,
    TrackSpec,
    ZoneMarker,
    build_mj_spec,
    rasterize_track,
)


def test_raster_dashed_arc_invert_and_boxes() -> None:
    track = TrackSpec(
        name="optics_raster_test",
        width_mm=2000,
        height_mm=1000,
        strokes=[
            Stroke(kind="line", points_mm=[(100, 500), (500, 500)], width_mm=18.0),
            Stroke(
                kind="dashed",
                points_mm=[(500, 500), (800, 500)],
                width_mm=18.0,
                dash_pattern_mm=[40.0, 60.0],
            ),
            Stroke(
                kind="arc",
                center_mm=(800, 700),
                radius_mm=200.0,
                start_deg=-90.0,
                end_deg=0.0,
                width_mm=18.0,
            ),
            Stroke(kind="line", points_mm=[(1000, 700), (1400, 700)], width_mm=18.0),
        ],
        invert_zones=[
            InvertZone(kind="rect", cx_mm=1200, cy_mm=700, width_mm=200, height_mm=100, angle_deg=0.0)
        ],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=120, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="border_box", cx_mm=1600, cy_mm=700, heading_deg=0.0),
    )

    raster = rasterize_track(track)
    assert raster.albedo.shape == (1000, 2000)
    assert raster.albedo.dtype == np.float32
    assert raster.line_mask.dtype == bool

    # Solid black line pixel
    assert raster.line_mask[500, 300]
    assert raster.albedo[500, 300] < 0.15

    # Inside first 60mm gap: 500..540 is dash, 540..600 is gap
    assert raster.line_mask[500, 520]
    assert not raster.line_mask[500, 570]
    assert raster.albedo[500, 570] > 0.80

    # Arc midpoint at -45 deg: (800 + 200*cos(-45), 700 + 200*sin(-45)) = (941, 559)
    assert raster.line_mask[559, 941]

    # Inverted zone: line at (1200, 700) becomes white; background at (1200, 730) becomes black
    assert raster.invert_mask[700, 1200]
    assert raster.line_mask[700, 1200]
    assert raster.albedo[700, 1200] > 0.80
    assert raster.albedo[730, 1200] < 0.15

    # Finish border_box interior is hollow white, outer border at x=1600-145=1455 is black
    assert raster.albedo[700, 1600] > 0.80
    assert raster.line_mask[700, 1455]

    # MuJoCo flipped RGBA places y=0 at bottom row of flipped image
    flipped = raster.to_mujoco_rgba_flipped()
    assert flipped.shape == (1000, 2000, 4)
    assert np.array_equal(flipped[-1], raster.rgba_image[0])


def test_bfd1000_glare_false_white_on_black_tape() -> None:
    # Wide black line at y=500 so S3 is squarely over black tape
    track = TrackSpec(
        name="glare_test",
        width_mm=1000,
        height_mm=1000,
        strokes=[Stroke(kind="line", points_mm=[(100, 500), (800, 500)], width_mm=24.0)],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=200, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="solid_box", cx_mm=850, cy_mm=500),
        optics=SurfaceOptics(glossiness=0.05, shininess=32.0),
        lighting=LightingEnv(
            ambient_ir=0.03,
            # Place halogen lamp directly above sensor bar (x = 200 + 130 = 330 mm, y = 500 mm)
            lamps=[LampSpec(x_mm=330.0, y_mm=500.0, z_mm=600.0, intensity=3.0, ir_ratio=1.0)],
        ),
    )
    robot = RobotParams(sensor_noise_std=0.0)
    spec, handles = build_mj_spec(track, robot, include_floor_texture=False)
    model = spec.compile()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    optics_model = SensorOpticsModel(model, handles)

    # Matte PVC: S3 on black tape reads black (< 0.35)
    ir_matte, black_matte, _, _ = optics_model.read_ir_eyes(data, add_noise=False)
    assert black_matte[2] is True
    assert ir_matte[2] < 0.35

    # High glossiness at reflection angle: specular glare causes false-white reading on black tape
    glossy_surface = SurfaceOptics(glossiness=0.95, shininess=32.0)
    ir_glossy, black_glossy, _, _ = optics_model.read_ir_eyes(
        data, surface=glossy_surface, add_noise=False
    )
    assert ir_glossy[2] > 0.50
    assert black_glossy[2] is False


def test_ambient_ir_leakage_height_dependent() -> None:
    track = TrackSpec(
        name="ambient_test",
        width_mm=1000,
        height_mm=1000,
        strokes=[Stroke(kind="line", points_mm=[(100, 500), (800, 500)], width_mm=20.0)],
        start_zone=ZoneMarker(kind="thin_line", cx_mm=200, cy_mm=500, heading_deg=0.0),
        finish_zone=FinishZone(kind="solid_box", cx_mm=850, cy_mm=500),
        optics=SurfaceOptics(glossiness=0.0),
        lighting=LightingEnv(ambient_ir=0.02, lamps=[]),
    )

    def _measure_s3(ambient_ir: float, sensor_height_mm: float) -> float:
        r = RobotParams(sensor_height_mm=sensor_height_mm, sensor_noise_std=0.0)
        spec, handles = build_mj_spec(track, r, include_floor_texture=False)
        model = spec.compile()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        om = SensorOpticsModel(model, handles)
        ir_vals, _, _, _ = om.read_ir_eyes(
            data, lighting=LightingEnv(ambient_ir=ambient_ir, lamps=[]), add_noise=False
        )
        return ir_vals[2]

    low_amb_low_h = _measure_s3(0.02, 9.0)
    high_amb_low_h = _measure_s3(0.60, 9.0)
    high_amb_high_h = _measure_s3(0.60, 18.0)

    assert high_amb_low_h > low_amb_low_h + 0.35
    # Higher sensor bar admits strictly more ambient IR leakage
    assert high_amb_high_h > high_amb_low_h
