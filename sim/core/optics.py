"""Physics-based BFD-1000 5-eye IR optics & VL53L1X ToF cone raycaster."""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

from sim.core.mjcf_builder import SceneHandles
from sim.core.models import LightingEnv, RobotParams, SurfaceOptics


@dataclass
class OpticsReading:
    """Simulated BFD-1000 + VL53L1X sensor readings for one step."""

    ir_analog: list[float]          # 5 eyes S1..S5 reflectance + glare + ambient
    black_bits: list[bool]          # True = black surface detected (after hysteresis)
    s_mask_lr: int                  # 5-bit mask: bit 4=S1 .. bit 0=S5 (1=black)
    sensor_heights_mm: list[float]  # Per-eye raycast height h_i in mm
    tof_mm: int                     # Latest VL53L1X reading in mm (0xFFFF if out-of-range)


class SensorOpticsModel:
    """MuJoCo raycast optical model for BFD-1000 (5x TCRT5000 + LM393) and VL53L1X ToF."""

    def __init__(
        self,
        model: mujoco.MjModel,
        handles: SceneHandles,
        seed: int = 42,
    ) -> None:
        self.model = model
        self.handles = handles
        self.rng = np.random.default_rng(seed)

        # Cache named IDs once via MuJoCo named access (never mj_name2id)
        self._chassis_body_id = model.body("robot_chassis").id
        self._bump_albedo_by_id: dict[int, float] = {
            model.geom(name).id: alb for name, alb in handles.bump_geom_albedo.items()
        }
        n_eyes = len(handles.robot.get_sensor_positions_mm())
        self._eye_site_names = [f"s{i}" for i in range(1, n_eyes + 1)]
        # Raycast hits collision group 3 (floor, bumps, obstacles) & group 0/1, skips visual group 2 & sites group 4
        self._geomgroup = np.array([1, 1, 0, 1, 0, 0], dtype=np.uint8)
        self._geomid_buf = np.zeros(1, dtype=np.int32)
        self._ray_dir_buf = np.zeros(3, dtype=np.float64)
        self._site_views: list[tuple[np.ndarray, np.ndarray]] | None = None
        self._tof_site_view: tuple[np.ndarray, np.ndarray] | None = None

        # Comparator state with hysteresis (True = black)
        self._eye_black: list[bool] = [False] * n_eyes

        # VL53L1X 50 Hz (20 ms) update cadence state
        self._last_tof_update_s: float = -1.0
        self._cached_tof_mm: int = 0xFFFF

    def _sample_footprint_albedo(self, x_mm: float, y_mm: float, radius_mm: float) -> float:
        """Sample circular IR footprint on the 1 px = 1 mm albedo raster."""
        raster = self.handles.raster
        albedo = raster.albedo
        w = raster.width_mm
        h = raster.height_mm
        default_alb = float(self.handles.track.optics.white_albedo)
        r = 1.0 if radius_mm < 1.0 else radius_mm * 0.6
        total = 0.0
        for dx, dy in ((0.0, 0.0), (r, 0.0), (-r, 0.0), (0.0, r), (0.0, -r)):
            xi = int(x_mm + dx + 0.5)
            yi = int(y_mm + dy + 0.5)
            if 0 <= xi < w and 0 <= yi < h:
                total += float(albedo[yi, xi])
            else:
                total += default_alb
        return total * 0.2

    def _lamp_specular_ir(
        self,
        hx: float,
        hy: float,
        hz: float,
        vx: float,
        vy: float,
        vz: float,
        surface: SurfaceOptics,
        lighting: LightingEnv,
    ) -> float:
        """Compute Blinn-Phong IR specular glare from overhead/angled lamps (normal = +Z)."""
        gloss = float(surface.glossiness)
        if gloss <= 1e-4 or not lighting.lamps:
            return 0.0

        total_spec = 0.0
        shininess = float(surface.shininess)
        for lamp in lighting.lamps:
            lx = lamp.x_mm * 0.001 - hx
            ly = lamp.y_mm * 0.001 - hy
            lz = lamp.z_mm * 0.001 - hz
            dist2 = lx * lx + ly * ly + lz * lz
            if dist2 < 1e-6 or lz <= 0.0:
                continue
            inv_d = 1.0 / math.sqrt(dist2)
            l_hat_x = lx * inv_d
            l_hat_y = ly * inv_d
            l_hat_z = lz * inv_d
            n_dot_l = l_hat_z  # normal = (0, 0, 1)

            hvx = l_hat_x + vx
            hvy = l_hat_y + vy
            hvz = l_hat_z + vz
            h_norm2 = hvx * hvx + hvy * hvy + hvz * hvz
            if h_norm2 < 1e-12:
                continue
            n_dot_h = hvz / math.sqrt(h_norm2)
            if n_dot_h <= 0.0:
                continue

            irrad = lamp.intensity * lamp.ir_ratio * n_dot_l / (0.25 if dist2 < 0.25 else dist2)
            total_spec += (gloss ** 1.8) * (n_dot_h ** shininess) * irrad * 0.85
        return total_spec

    def read_ir_eyes(
        self,
        data: mujoco.MjData,
        surface: SurfaceOptics | None = None,
        lighting: LightingEnv | None = None,
        robot: RobotParams | None = None,
        add_noise: bool = True,
    ) -> tuple[list[float], list[bool], int, list[float]]:
        """Evaluate BFD-1000 5-eye IR sensors using MuJoCo mj_ray."""
        surface = surface or self.handles.track.optics
        lighting = lighting or self.handles.track.lighting
        robot = robot or self.handles.robot

        ir_vals: list[float] = []
        heights_mm: list[float] = []
        hyst_half = float(robot.sensor_hysteresis) * 0.5
        thresholds = robot.get_sensor_thresholds()

        if self._site_views is None:
            self._site_views = [
                (data.site(sname).xpos, data.site(sname).xmat) for sname in self._eye_site_names
            ]

        for idx, (pos, mat) in enumerate(self._site_views):
            # Downward sensor ray in world frame (local -Z = -mat[:, 2] = -[mat[2], mat[5], mat[8]])
            rx, ry, rz = -float(mat[2]), -float(mat[5]), -float(mat[8])
            rnorm = math.sqrt(rx * rx + ry * ry + rz * rz)
            if rnorm > 1e-9:
                inv_rn = 1.0 / rnorm
                rx, ry, rz = rx * inv_rn, ry * inv_rn, rz * inv_rn
            ray_dir = self._ray_dir_buf
            ray_dir[0] = rx
            ray_dir[1] = ry
            ray_dir[2] = rz

            dist = mujoco.mj_ray(
                self.model,
                data,
                pos,
                ray_dir,
                self._geomgroup,
                1,
                self._chassis_body_id,
                self._geomid_buf,
            )

            if dist < 0.0:
                h_mm = 100.0
                albedo = 0.0
                emitter_gain = 0.05
                spec_glare = 0.0
            else:
                h_mm = float(dist * 1000.0)
                hx = float(pos[0]) + dist * rx
                hy = float(pos[1]) + dist * ry
                hz = float(pos[2]) + dist * rz
                hit_gid = int(self._geomid_buf[0])

                if hit_gid in self._bump_albedo_by_id:
                    albedo = self._bump_albedo_by_id[hit_gid]
                else:
                    fp_r_mm = 1.5 if h_mm * 0.32 < 1.5 else h_mm * 0.32
                    albedo = self._sample_footprint_albedo(hx * 1000.0, hy * 1000.0, fp_r_mm)

                h_eff = 3.0 if h_mm < 3.0 else h_mm
                emitter_gain = min(1.35, (9.0 / h_eff) ** 1.45)
                spec_glare = self._lamp_specular_ir(hx, hy, hz, -rx, -ry, -rz, surface, lighting)

            ambient_leak = float(lighting.ambient_ir) * (0.30 + 0.70 * min(3.0, h_mm / 9.0)) * 0.85
            noise = float(self.rng.normal(0.0, robot.sensor_noise_std)) if (add_noise and robot.sensor_noise_std > 0.0) else 0.0
            ir_val = albedo * emitter_gain + spec_glare + ambient_leak + noise
            if ir_val < 0.0:
                ir_val = 0.0
            elif ir_val > 1.5:
                ir_val = 1.5

            thresh = float(thresholds[idx] if idx < len(thresholds) else 0.45)
            if ir_val <= (thresh - hyst_half):
                self._eye_black[idx] = True
            elif ir_val >= (thresh + hyst_half):
                self._eye_black[idx] = False

            ir_vals.append(ir_val)
            heights_mm.append(h_mm)

        s_mask_lr = 0
        n = len(self._eye_black)
        if n == 5:
            for idx, is_black in enumerate(self._eye_black):
                if is_black:
                    s_mask_lr |= 1 << (4 - idx)
        else:
            # Map N sensors (3..16) down to 5 firmware zones S1..S5
            for b in range(5):
                lo = int(math.floor(b * n / 5.0))
                hi = max(lo + 1, int(math.ceil((b + 1) * n / 5.0)))
                if any(self._eye_black[lo:hi]):
                    s_mask_lr |= 1 << (4 - b)

        return ir_vals, list(self._eye_black), s_mask_lr, heights_mm

    def read_tof(
        self,
        data: mujoco.MjData,
        sim_time_s: float,
        robot: RobotParams | None = None,
        add_noise: bool = True,
        force_update: bool = False,
    ) -> int:
        """Evaluate VL53L1X cone raycast at 50 Hz (20 ms inter-measurement period)."""
        robot = robot or self.handles.robot
        if (
            not force_update
            and self._last_tof_update_s >= 0.0
            and (sim_time_s - self._last_tof_update_s) < 0.020 - 1e-6
        ):
            return self._cached_tof_mm

        self._last_tof_update_s = sim_time_s
        site = data.site("tof_vl53")
        pos = site.xpos.copy()
        mat = site.xmat.reshape(3, 3)
        fwd_raw = mat[:, 0]
        left = mat[:, 1]
        up_raw = mat[:, 2]

        tilt_rad = math.radians(float(robot.tof_pitch_deg))
        ct, st = math.cos(tilt_rad), math.sin(tilt_rad)
        fwd = fwd_raw * ct + up_raw * st
        up = -fwd_raw * st + up_raw * ct

        # ROI 16 -> 27 deg full FoV (13.5 deg half-angle); ROI 8 -> 13.5 deg full FoV (6.75 deg half)
        roi_frac = max(4, min(16, int(robot.tof_roi))) / 16.0
        half_cone_rad = math.radians(13.5 * roi_frac)
        tan_cone = math.tan(half_cone_rad)

        ray_dirs = [fwd]
        for k in range(8):
            ang = 2.0 * math.pi * k / 8.0
            d = fwd + tan_cone * (math.cos(ang) * left + math.sin(ang) * up)
            d /= max(1e-9, float(np.linalg.norm(d)))
            ray_dirs.append(d)

        max_m = robot.tof_max_mm / 1000.0
        min_dist_m = None
        for rdir in ray_dirs:
            dist = mujoco.mj_ray(
                self.model,
                data,
                pos,
                rdir,
                self._geomgroup,
                1,
                self._chassis_body_id,
                self._geomid_buf,
            )
            if 0.005 <= dist <= max_m:
                if min_dist_m is None or dist < min_dist_m:
                    min_dist_m = float(dist)

        if min_dist_m is None:
            self._cached_tof_mm = 0xFFFF
        else:
            dist_mm = min_dist_m * 1000.0
            if add_noise and robot.tof_noise_mm > 0.0:
                dist_mm += float(self.rng.normal(0.0, robot.tof_noise_mm))
            self._cached_tof_mm = int(max(20, min(int(robot.tof_max_mm), round(dist_mm))))
        return self._cached_tof_mm

    def sample_all(
        self,
        data: mujoco.MjData,
        sim_time_s: float,
        surface: SurfaceOptics | None = None,
        lighting: LightingEnv | None = None,
        robot: RobotParams | None = None,
        add_noise: bool = True,
    ) -> OpticsReading:
        """Read both BFD-1000 5-eye IR and VL53L1X ToF sensors."""
        ir_vals, black_bits, s_mask_lr, heights_mm = self.read_ir_eyes(
            data, surface=surface, lighting=lighting, robot=robot, add_noise=add_noise
        )
        tof_mm = self.read_tof(data, sim_time_s, robot=robot, add_noise=add_noise)
        return OpticsReading(
            ir_analog=ir_vals,
            black_bits=black_bits,
            s_mask_lr=s_mask_lr,
            sensor_heights_mm=heights_mm,
            tof_mm=tof_mm,
        )
