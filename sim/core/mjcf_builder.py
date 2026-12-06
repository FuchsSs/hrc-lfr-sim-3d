"""Parametric 3D MuJoCo scene & robot builder using mujoco.MjSpec."""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import numpy as np

from sim.core.models import RobotParams, TrackSpec
from sim.core.track_raster import TrackRaster, rasterize_track

_BUMP_RGBA = {
    "white": (0.93, 0.93, 0.93, 1.0),
    "black": (0.08, 0.08, 0.08, 1.0),
    "yellow": (0.95, 0.80, 0.10, 1.0),
}

_BUMP_ALBEDO = {
    "white": 0.90,
    "black": 0.06,
    "yellow": 0.72,
}

_OBS_RGBA = {
    "yellow": (0.95, 0.82, 0.12, 1.0),
    "white": (0.94, 0.94, 0.94, 1.0),
    "red": (0.90, 0.22, 0.20, 1.0),
    "black": (0.12, 0.12, 0.12, 1.0),
}


@dataclass
class SceneHandles:
    """Named handles & metadata linking a compiled MjModel back to TrackSpec / RobotParams."""

    track: TrackSpec
    robot: RobotParams
    raster: TrackRaster
    spawn_pos_m: tuple[float, float, float]
    spawn_yaw_deg: float
    bump_geom_albedo: dict[str, float] = field(default_factory=dict)
    obstacle_geom_names: list[str] = field(default_factory=list)
    penalty_geom_names: list[str] = field(default_factory=list)
    chassis_scrape_geom_names: list[str] = field(default_factory=list)


def compute_spawn_pose_mm(track: TrackSpec, robot: RobotParams) -> tuple[float, float, float]:
    """Compute rear-axle (x_mm, y_mm, heading_deg) from spawn_override or TrackSpec.start_zone."""
    if track.spawn_override is not None:
        ox = float(track.spawn_override.get("x_mm", track.start_zone.cx_mm))
        oy = float(track.spawn_override.get("y_mm", track.start_zone.cy_mm))
        oh = float(track.spawn_override.get("heading_deg", track.start_zone.heading_deg))
        return ox, oy, oh
    sz = track.start_zone
    rad = math.radians(sz.heading_deg)
    if sz.kind in ("border_box", "solid_box"):
        # Center the robot footprint ([-rear, +front]) inside the 300x300 start box
        axle_offset = 0.5 * (robot.front_from_axle_mm - robot.rear_from_axle_mm)
        ax = sz.cx_mm - axle_offset * math.cos(rad)
        ay = sz.cy_mm - axle_offset * math.sin(rad)
        return ax, ay, sz.heading_deg
    # thin_line: spawn rear axle at start marker so sensor bar sits on the track ahead
    return sz.cx_mm, sz.cy_mm, sz.heading_deg


def build_mj_spec(
    track: TrackSpec,
    robot: RobotParams,
    raster: TrackRaster | None = None,
    include_floor_texture: bool = True,
) -> tuple[mujoco.MjSpec, SceneHandles]:
    """Build a complete 3D MuJoCo MjSpec for the HRC 2026 track, obstacles, bumps, and robot."""
    if raster is None:
        raster = rasterize_track(track)

    spec = mujoco.MjSpec()
    spec.modelname = "hrc_lfr_3d"
    spec.compiler.degree = True
    spec.compiler.eulerseq = "xyz"

    # Baseline robotics physics options (1 kHz implicitfast + elliptic cones)
    spec.option.timestep = 0.001
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.solmix = mujoco.mjtSolMix.mjSOLMIX_SERIES
    spec.option.impratio = 10.0
    spec.option.fricmix = mujoco.mjtFricMix.mjFRICMIX_GEOMETRIC
    spec.option.enableflags |= mujoco.mjtEnableBit.mjENBL_ENERGY

    spec.default.geom.solref = [0.004, 1.0]

    w_m = track.width_mm / 1000.0
    h_m = track.height_mm / 1000.0
    mu = float(track.optics.friction_mu)

    # Track floor texture & material (skipped in fast headless mode)
    mat_name = None
    if include_floor_texture:
        flipped_rgba = raster.to_mujoco_rgba_flipped()
        tex = spec.add_texture(
            name="track_tex",
            type=mujoco.mjtTexture.mjTEXTURE_2D,
            width=raster.width_mm,
            height=raster.height_mm,
            nchannel=4,
            data=flipped_rgba.ravel(),
            colorspace=mujoco.mjtColorSpace.mjCOLORSPACE_SRGB,
        )
        mat = spec.add_material(
            name="track_mat",
            texuniform=False,
            texrepeat=[1.0, 1.0],
            specular=float(track.optics.glossiness),
            shininess=float(min(1.0, track.optics.shininess / 128.0)),
        )
        mat.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = tex.name
        mat_name = mat.name

    # Infinite dark studio sub-floor (visual only)
    spec.worldbody.add_geom(
        name="studio_subfloor",
        type=mujoco.mjtGeom.mjGEOM_PLANE,
        pos=[w_m * 0.5, h_m * 0.5, -0.010],
        size=[max(w_m, h_m), max(w_m, h_m), 0.1],
        rgba=[0.08, 0.09, 0.11, 1.0],
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
    )

    # Competition PVC mat (top surface at z = 0.0)
    vis_kwargs: dict[str, object] = {"material": mat_name} if mat_name else {"rgba": [0.90, 0.90, 0.90, 1.0]}
    spec.worldbody.add_geom(
        name="track_mat_vis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[w_m * 0.5, h_m * 0.5, -0.005],
        size=[w_m * 0.5, h_m * 0.5, 0.005],
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
        **vis_kwargs,
    )
    spec.worldbody.add_geom(
        name="track_mat_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[w_m * 0.5, h_m * 0.5, -0.005],
        size=[w_m * 0.5, h_m * 0.5, 0.005],
        rgba=[0.80, 0.82, 0.85, 0.45],
        group=3,
        contype=1,
        conaffinity=1,
        condim=6,
        friction=[mu, 0.005, 0.0001],
        mass=0.0,
    )

    # Lamps
    if track.lighting.lamps:
        for idx, lamp in enumerate(track.lighting.lamps):
            c = lamp.color_rgb
            intensity = min(1.0, 0.35 + 0.5 * lamp.intensity)
            spec.worldbody.add_light(
                name=f"arena_lamp_{idx}",
                pos=[lamp.x_mm / 1000.0, lamp.y_mm / 1000.0, lamp.z_mm / 1000.0],
                dir=[0.0, 0.0, -1.0],
                type=mujoco.mjtLightType.mjLIGHT_SPOT,
                cutoff=80.0,
                diffuse=[c[0] * intensity, c[1] * intensity, c[2] * intensity],
                specular=[0.35 * intensity, 0.35 * intensity, 0.35 * intensity],
                ambient=[0.20, 0.20, 0.22],
            )
    else:
        spec.worldbody.add_light(
            name="arena_fill_light",
            pos=[w_m * 0.5, h_m * 0.5, 2.0],
            dir=[0.0, 0.0, -1.0],
            diffuse=[0.8, 0.8, 0.8],
            ambient=[0.25, 0.25, 0.25],
        )

    # Overview camera
    spec.worldbody.add_camera(
        name="overview_cam",
        pos=[w_m * 0.5, h_m * 0.5 - max(w_m, h_m) * 0.45, max(w_m, h_m) * 0.95],
        xyaxes=[1.0, 0.0, 0.0, 0.0, 0.85, 0.52],
        fovy=48.0,
    )

    bump_geom_albedo: dict[str, float] = {}
    obstacle_geom_names: list[str] = []
    penalty_geom_names: list[str] = []

    # 3D Speed Bump Groups
    for g_idx, grp in enumerate(track.speed_bumps):
        rad = math.radians(grp.heading_deg)
        ca, sa = math.cos(rad), math.sin(rad)
        hx = grp.width_mm / 2000.0
        hy = grp.length_mm / 2000.0
        hz = grp.height_mm / 2000.0
        rgba = list(grp.rgba) if (grp.color == "custom" and grp.rgba is not None) else list(_BUMP_RGBA.get(grp.color, _BUMP_RGBA["white"]))
        albedo_val = (
            float(0.299 * rgba[0] + 0.587 * rgba[1] + 0.114 * rgba[2])
            if grp.color == "custom"
            else _BUMP_ALBEDO.get(grp.color, 0.90)
        )
        for k in range(grp.count):
            offset_mm = (k - (grp.count - 1) * 0.5) * grp.spacing_mm
            bx = (grp.cx_mm + offset_mm * ca) / 1000.0
            by = (grp.cy_mm + offset_mm * sa) / 1000.0
            vis_name = f"bump_{g_idx}_{k}_vis"
            col_name = f"bump_{g_idx}_{k}_col"
            spec.worldbody.add_geom(
                name=vis_name,
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[bx, by, hz],
                size=[hx, hy, hz],
                euler=[0.0, 0.0, grp.heading_deg],
                rgba=rgba,
                group=2,
                contype=0,
                conaffinity=0,
                mass=0.0,
            )
            spec.worldbody.add_geom(
                name=col_name,
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[bx, by, hz],
                size=[hx, hy, hz],
                euler=[0.0, 0.0, grp.heading_deg],
                rgba=[rgba[0], rgba[1], rgba[2], 0.45],
                group=3,
                contype=1,
                conaffinity=1,
                condim=6,
                friction=[mu, 0.005, 0.0001],
                mass=0.0,
            )
            bump_geom_albedo[col_name] = albedo_val

    # 3D Obstacles & Penalty Props
    for o_idx, obs in enumerate(track.obstacles):
        ox = obs.cx_mm / 1000.0
        oy = obs.cy_mm / 1000.0
        hz = obs.height_mm / 2000.0
        rgba = list(_OBS_RGBA.get(obs.color, _OBS_RGBA["yellow"]))
        prefix = "penalty" if obs.role == "penalty_prop" else "obs"
        vis_name = f"{prefix}_{o_idx}_vis"
        col_name = f"{prefix}_{o_idx}_col"

        if obs.shape == "cylinder":
            gtype = mujoco.mjtGeom.mjGEOM_CYLINDER
            gsize = [obs.diameter_mm / 2000.0, hz]
            geuler = [0.0, 0.0, 0.0]
        else:
            gtype = mujoco.mjtGeom.mjGEOM_BOX
            gsize = [obs.width_mm / 2000.0, obs.depth_mm / 2000.0, hz]
            geuler = [0.0, 0.0, obs.yaw_deg]

        spec.worldbody.add_geom(
            name=vis_name,
            type=gtype,
            pos=[ox, oy, hz],
            size=gsize,
            euler=geuler,
            rgba=rgba,
            group=2,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )
        spec.worldbody.add_geom(
            name=col_name,
            type=gtype,
            pos=[ox, oy, hz],
            size=gsize,
            euler=geuler,
            rgba=[rgba[0], rgba[1], rgba[2], 0.45],
            group=3,
            contype=1,
            conaffinity=1,
            condim=3,
            friction=[0.5, 0.005, 0.0001],
            mass=0.0,
        )
        if obs.role == "penalty_prop":
            penalty_geom_names.append(col_name)
        else:
            obstacle_geom_names.append(col_name)

    # Robot Parameters (meters)
    track_w = robot.track_width_mm / 1000.0
    robot_w = robot.robot_width_mm / 1000.0
    front_m = robot.front_from_axle_mm / 1000.0
    rear_m = robot.rear_from_axle_mm / 1000.0
    sensor_x_m = robot.sensor_from_axle_mm / 1000.0
    wheel_r = robot.wheel_diam_mm / 2000.0
    wheel_w = robot.wheel_width_mm / 1000.0
    clearance_m = robot.chassis_clearance_mm / 1000.0
    sensor_h_m = robot.sensor_height_mm / 1000.0
    pitch_m = robot.sensor_pitch_mm / 1000.0
    caster_r = robot.caster_radius_mm / 1000.0
    caster_x_m = robot.caster_x_mm / 1000.0
    tof_x_m = max(robot.tof_x_mm / 1000.0, front_m + 0.0005)
    tof_z_m = robot.tof_z_mm / 1000.0

    # Mass & Inertia split: total_mass = m_chassis + 2 * m_wheel
    total_mass_kg = robot.mass_g / 1000.0
    wheel_mass_kg = min(0.035, total_mass_kg * 0.10)
    chassis_mass_kg = max(0.05, total_mass_kg - 2.0 * wheel_mass_kg)

    com_x_m = robot.com_x_mm / 1000.0
    com_z_m = robot.com_z_mm / 1000.0
    # Composite CoM matches (com_x_m, 0, com_z_m) in world when wheels are at (0, +-track_w/2, wheel_r)
    chassis_ipos_x = com_x_m * (total_mass_kg / chassis_mass_kg)
    chassis_ipos_z = (com_z_m - wheel_r) * (total_mass_kg / chassis_mass_kg)

    len_m = front_m + rear_m
    h_box_m = 0.040
    ixx_c = chassis_mass_kg * (robot_w**2 + h_box_m**2) / 12.0
    iyy_c = chassis_mass_kg * (len_m**2 + h_box_m**2) / 12.0
    izz_c = chassis_mass_kg * (len_m**2 + robot_w**2) / 12.0

    spawn_ax_mm, spawn_ay_mm, spawn_yaw_deg = compute_spawn_pose_mm(track, robot)
    spawn_pos = (spawn_ax_mm / 1000.0, spawn_ay_mm / 1000.0, wheel_r)
    half_yaw_rad = math.radians(spawn_yaw_deg) * 0.5
    spawn_quat = [math.cos(half_yaw_rad), 0.0, 0.0, math.sin(half_yaw_rad)]

    chassis = spec.worldbody.add_body(
        name="robot_chassis",
        pos=list(spawn_pos),
        quat=spawn_quat,
    )
    chassis.mass = chassis_mass_kg
    chassis.ipos = [chassis_ipos_x, 0.0, chassis_ipos_z]
    chassis.inertia = [ixx_c, iyy_c, izz_c]
    chassis.add_freejoint(name="chassis_freejoint")

    # Chase camera attached to chassis
    chassis.add_camera(
        name="chase_cam",
        pos=[-0.38, 0.0, 0.30],
        xyaxes=[0.0, -1.0, 0.0, 0.55, 0.0, 0.835],
        fovy=48.0,
    )

    # Chassis collision & visual plates (placed cleanly above chassis_clearance_mm)
    deck_hz = 0.009
    deck_z_local = clearance_m + deck_hz - wheel_r
    rear_deck_hx = (front_m + rear_m) * 0.5
    rear_deck_cx = (front_m - rear_m) * 0.5
    narrow_hy = max(0.020, (track_w - wheel_w - 0.006) * 0.5)

    # Visual deck (optionally supplemented by custom STL/STEP-converted mesh)
    using_stl = False
    if robot.custom_stl_path:
        stl_path = Path(robot.custom_stl_path)
        if stl_path.exists():
            sc = float(robot.mesh_scale)
            mesh = spec.add_mesh(name="custom_robot_mesh", file=str(stl_path), scale=[sc, sc, sc])
            off_m = [v * 0.001 for v in robot.mesh_offset_mm]
            rot_d = [float(v) for v in robot.mesh_rot_deg]
            chassis.add_geom(
                name="chassis_stl_vis",
                type=mujoco.mjtGeom.mjGEOM_MESH,
                meshname=mesh.name,
                pos=off_m,
                euler=rot_d,
                rgba=[0.18, 0.45, 0.78, 1.0],
                group=2,
                contype=0,
                conaffinity=0,
                mass=0.0,
            )
            using_stl = True

    if not using_stl:
        if robot.body_shape == "circle":
            rad_m = max(rear_deck_hx, robot_w * 0.5)
            chassis.add_geom(
                name="chassis_deck_vis",
                type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                pos=[rear_deck_cx, 0.0, deck_z_local],
                size=[rad_m, deck_hz],
                rgba=[0.14, 0.40, 0.72, 1.0],
                group=2,
                contype=0,
                conaffinity=0,
                mass=0.0,
            )
        else:
            # Blue Pill / PCB main body visual
            chassis.add_geom(
                name="chassis_deck_vis",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[rear_deck_cx, 0.0, deck_z_local],
                size=[rear_deck_hx, narrow_hy, deck_hz],
                rgba=[0.12, 0.36, 0.68, 1.0],
                group=2,
                contype=0,
                conaffinity=0,
                mass=0.0,
            )
            # Front wide bumper/wing visual (defines full ROBOT_WIDTH_MM = 165 mm)
            front_wing_hx = max(0.015, (front_m - 0.030) * 0.5)
            front_wing_cx = 0.030 + front_wing_hx
            wing_hy = robot_w * (0.35 if robot.body_shape == "delta" else 0.5)
            chassis.add_geom(
                name="chassis_front_wing_vis",
                type=mujoco.mjtGeom.mjGEOM_BOX,
                pos=[front_wing_cx, 0.0, deck_z_local],
                size=[front_wing_hx, wing_hy, deck_hz],
                rgba=[0.15, 0.42, 0.76, 1.0],
                group=2,
                contype=0,
                conaffinity=0,
                mass=0.0,
            )
        # Battery pack visual on top
        chassis.add_geom(
            name="lipo_pack_vis",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[0.010, 0.0, deck_z_local + deck_hz + 0.008],
            size=[0.036, 0.020, 0.008],
            rgba=[0.15, 0.15, 0.18, 1.0],
            group=2,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )
        # Blue Pill MCU visual
        chassis.add_geom(
            name="bluepill_vis",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            pos=[0.065, 0.0, deck_z_local + deck_hz + 0.004],
            size=[0.026, 0.011, 0.004],
            rgba=[0.05, 0.25, 0.65, 1.0],
            group=2,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )

    # Chassis collision geoms (group=3)
    chassis.add_geom(
        name="chassis_deck_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[rear_deck_cx, 0.0, deck_z_local],
        size=[rear_deck_hx, narrow_hy, deck_hz],
        rgba=[0.20, 0.75, 0.35, 0.45],
        group=3,
        contype=1,
        conaffinity=1,
        condim=3,
        friction=[0.35, 0.005, 0.0001],
        mass=0.0,
    )
    front_wing_hx = max(0.015, (front_m - 0.030) * 0.5)
    front_wing_cx = 0.030 + front_wing_hx
    chassis.add_geom(
        name="chassis_front_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[front_wing_cx, 0.0, deck_z_local],
        size=[front_wing_hx, robot_w * 0.5, deck_hz],
        rgba=[0.20, 0.75, 0.35, 0.45],
        group=3,
        contype=1,
        conaffinity=1,
        condim=3,
        friction=[0.35, 0.005, 0.0001],
        mass=0.0,
    )

    # Low-friction front caster sphere
    caster_z_local = caster_r - wheel_r
    chassis.add_geom(
        name="caster_vis",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[caster_x_m, 0.0, caster_z_local],
        size=[caster_r],
        rgba=[0.85, 0.85, 0.88, 1.0],
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
    )
    chassis.add_geom(
        name="caster_col",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[caster_x_m, 0.0, caster_z_local],
        size=[caster_r],
        rgba=[0.90, 0.60, 0.20, 0.50],
        group=3,
        contype=1,
        conaffinity=1,
        condim=3,
        friction=[float(robot.caster_friction), 0.001, 0.0001],
        mass=0.0,
    )

    # Parametric IR sensor bar (5..16 eyes, bottom surface at sensor_height_mm)
    sensor_pts_mm = robot.get_sensor_positions_mm()
    xs_m = [p[0] * 0.001 for p in sensor_pts_mm]
    ys_m = [p[1] * 0.001 for p in sensor_pts_mm]
    sbar_hz = 0.003
    sbar_hx = max(0.008, 0.5 * (max(xs_m) - min(xs_m)) + 0.008)
    sbar_hy = max(0.018, 0.5 * (max(ys_m) - min(ys_m)) + 0.008)
    sbar_cx = 0.5 * (max(xs_m) + min(xs_m))
    sbar_z_local = sensor_h_m + sbar_hz - wheel_r
    chassis.add_geom(
        name="sensor_bar_vis",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[sbar_cx, 0.0, sbar_z_local],
        size=[sbar_hx, sbar_hy, sbar_hz],
        rgba=[0.08, 0.55, 0.25, 1.0],
        group=2,
        contype=0,
        conaffinity=0,
        mass=0.0,
    )
    chassis.add_geom(
        name="sensor_bar_col",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[sbar_cx, 0.0, sbar_z_local],
        size=[sbar_hx, sbar_hy, sbar_hz],
        rgba=[0.10, 0.85, 0.45, 0.45],
        group=3,
        contype=1,
        conaffinity=1,
        condim=3,
        friction=[0.4, 0.005, 0.0001],
        mass=0.0,
    )

    # N IR sites: s1 (far-left) .. sN (far-right)
    eye_z_local = sensor_h_m - wheel_r
    for idx, (sx_mm, sy_mm) in enumerate(sensor_pts_mm):
        chassis.add_site(
            name=f"s{idx + 1}",
            type=mujoco.mjtGeom.mjGEOM_SPHERE,
            pos=[sx_mm * 0.001, sy_mm * 0.001, eye_z_local],
            size=[0.0025],
            rgba=[1.0, 0.2, 0.2, 0.45],
            group=4,
        )

    # VL53L1X ToF site
    tof_z_local = tof_z_m - wheel_r
    chassis.add_site(
        name="tof_vl53",
        type=mujoco.mjtGeom.mjGEOM_BOX,
        pos=[tof_x_m, 0.0, tof_z_local],
        size=[0.003, 0.005, 0.003],
        rgba=[0.1, 0.8, 1.0, 0.45],
        group=4,
    )

    # IMU site at CoM
    chassis.add_site(
        name="imu_site",
        type=mujoco.mjtGeom.mjGEOM_SPHERE,
        pos=[chassis_ipos_x, 0.0, chassis_ipos_z],
        size=[0.004],
        rgba=[1.0, 0.9, 0.1, 0.40],
        group=4,
    )
    spec.add_sensor(
        name="chassis_gyro",
        type=mujoco.mjtSensor.mjSENS_GYRO,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )
    spec.add_sensor(
        name="chassis_accel",
        type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
        objtype=mujoco.mjtObj.mjOBJ_SITE,
        objname="imu_site",
    )

    # Drive wheels (left = +Y, right = -Y)
    w_iaxis = 0.5 * wheel_mass_kg * (wheel_r**2)
    w_iperp = wheel_mass_kg * (3.0 * wheel_r**2 + wheel_w**2) / 12.0
    wheel_quat = [math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0]

    for side, y_sign in (("left", 1.0), ("right", -1.0)):
        wb = chassis.add_body(
            name=f"wheel_{side}",
            pos=[0.0, y_sign * track_w * 0.5, 0.0],
        )
        wb.mass = wheel_mass_kg
        wb.ipos = [0.0, 0.0, 0.0]
        wb.inertia = [w_iperp, w_iaxis, w_iperp]
        wb.add_joint(
            name=f"wheel_{side}_joint",
            type=mujoco.mjtJoint.mjJNT_HINGE,
            axis=[0.0, 1.0, 0.0],
            armature=1.0e-4,
            damping=[1.0e-5, 0.0, 0.0],
        )
        wb.add_geom(
            name=f"wheel_{side}_vis",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[wheel_r, wheel_w * 0.5],
            quat=wheel_quat,
            rgba=[0.12, 0.12, 0.14, 1.0],
            group=2,
            contype=0,
            conaffinity=0,
            mass=0.0,
        )
        wb.add_geom(
            name=f"wheel_{side}_col",
            type=mujoco.mjtGeom.mjGEOM_CYLINDER,
            size=[wheel_r, wheel_w * 0.5],
            quat=wheel_quat,
            rgba=[0.95, 0.35, 0.25, 0.45],
            group=3,
            contype=1,
            conaffinity=1,
            condim=6,
            friction=[mu, 0.005, 0.0001],
            mass=0.0,
        )
        act = spec.add_actuator(
            name=f"motor_{side}",
            target=f"wheel_{side}_joint",
            trntype=mujoco.mjtTrn.mjTRN_JOINT,
        )
        act.set_to_motor()
        act.forcelimited = True
        act.forcerange = [-0.6, 0.6]

    handles = SceneHandles(
        track=track,
        robot=robot,
        raster=raster,
        spawn_pos_m=spawn_pos,
        spawn_yaw_deg=spawn_yaw_deg,
        bump_geom_albedo=bump_geom_albedo,
        obstacle_geom_names=obstacle_geom_names,
        penalty_geom_names=penalty_geom_names,
        chassis_scrape_geom_names=["chassis_deck_col", "chassis_front_col", "sensor_bar_col"],
    )
    return spec, handles
