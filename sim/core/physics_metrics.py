"""3D rigid-body, contact, slip, grip, and energy metrics from MuJoCo MjModel/MjData."""

from __future__ import annotations

import math

import mujoco
import numpy as np

from sim.core.mjcf_builder import SceneHandles
from sim.core.models import Physics3DMetrics
from sim.core.motor_model import MotorOutput


class PhysicsMetricsExtractor:
    """Extracts Physics3DMetrics from MuJoCo using named access and mj_contactForce."""

    def __init__(self, model: mujoco.MjModel, handles: SceneHandles) -> None:
        self.model = model
        self.handles = handles

        self._chassis_bid = model.body("robot_chassis").id
        self._wheel_l_bid = model.body("wheel_left").id
        self._wheel_r_bid = model.body("wheel_right").id

        self._wheel_l_gid = model.geom("wheel_left_col").id
        self._wheel_r_gid = model.geom("wheel_right_col").id
        self._caster_gid = model.geom("caster_col").id
        self._scrape_gids = {model.geom(n).id for n in handles.chassis_scrape_geom_names}
        self._obstacle_gids = {model.geom(n).id for n in handles.obstacle_geom_names}
        self._penalty_gids = {model.geom(n).id for n in handles.penalty_geom_names}
        self._robot_gids = {
            self._wheel_l_gid,
            self._wheel_r_gid,
            self._caster_gid,
            *self._scrape_gids,
        }

        self._m_chassis = float(model.body("robot_chassis").mass[0])
        self._m_wl = float(model.body("wheel_left").mass[0])
        self._m_wr = float(model.body("wheel_right").mass[0])
        self._total_mass = self._m_chassis + self._m_wl + self._m_wr
        self._inertia_diag = tuple(float(v) for v in model.body("robot_chassis").inertia)

        self._cforce_buf = np.zeros(6, dtype=np.float64)
        self._vel6_l = np.zeros(6, dtype=np.float64)
        self._vel6_r = np.zeros(6, dtype=np.float64)
        self._views_bound = False

        self.active_obstacle_gids: set[int] = set()
        self.active_penalty_gids: set[int] = set()

        # Lightweight scalar cache for fast headless stepping (avoids allocating Physics3DMetrics every 5 ms)
        self.fast_fn_l: float = 0.0
        self.fast_fn_r: float = 0.0
        self.fast_scrape_force: float = 0.0
        self.fast_roll_deg: float = 0.0
        self.fast_pitch_deg: float = 0.0
        self.fast_yaw_deg: float = 0.0
        self.fast_bump_dz_mm: float = 0.0
        self.fast_slip_pct: float = 0.0
        self.fast_grip_util_pct: float = 0.0

    def extract_fast(
        self,
        data: mujoco.MjData,
        sensor_heights_mm: list[float] | None = None,
    ) -> None:
        """Update lightweight scalar physics/contact fields without allocating Pydantic models."""
        if not self._views_bound:
            self._bind_views(data)

        rm = self._chassis_xmat
        r20, r21, r22 = float(rm[6]), float(rm[7]), float(rm[8])
        self.fast_yaw_deg = math.degrees(math.atan2(float(rm[3]), float(rm[0])))
        self.fast_pitch_deg = math.degrees(math.atan2(r20, math.hypot(r21, r22)))
        self.fast_roll_deg = math.degrees(math.atan2(r21, r22))

        fn_l = 0.0
        fn_r = 0.0
        scrape_force = 0.0
        self.active_obstacle_gids.clear()
        self.active_penalty_gids.clear()

        for i in range(int(data.ncon)):
            con = data.contact[i]
            g1 = int(con.geom1)
            g2 = int(con.geom2)
            if g1 not in self._robot_gids and g2 not in self._robot_gids:
                continue

            mujoco.mj_contactForce(self.model, data, i, self._cforce_buf)
            c0 = float(self._cforce_buf[0])
            fn = c0 if c0 > 0.0 else 0.0

            robot_is_g2 = g2 in self._robot_gids
            robot_gid = g2 if robot_is_g2 else g1
            other_gid = g1 if robot_is_g2 else g2

            if other_gid in self._obstacle_gids:
                self.active_obstacle_gids.add(other_gid)
            elif other_gid in self._penalty_gids:
                self.active_penalty_gids.add(other_gid)

            if robot_gid == self._wheel_l_gid:
                fn_l += fn
            elif robot_gid == self._wheel_r_gid:
                fn_r += fn
            elif robot_gid in self._scrape_gids and other_gid not in self._obstacle_gids:
                c1 = float(self._cforce_buf[1])
                c2 = float(self._cforce_buf[2])
                scrape_force += math.sqrt(c0 * c0 + c1 * c1 + c2 * c2)

        self.fast_fn_l = fn_l
        self.fast_fn_r = fn_r
        self.fast_scrape_force = scrape_force

        # Approximate chassis speed & yaw rate from cvel + wheel angular velocity for fast slip/grip
        cvel = data.cvel[self._chassis_bid]
        v_fwd = math.hypot(float(cvel[3]), float(cvel[4]))
        gz = float(self._gyro_data[2])
        centrifugal_n = self._total_mass * abs(v_fwd * gz)
        max_grip_n = float(self.handles.track.optics.friction_mu) * (fn_l + fn_r)
        self.fast_grip_util_pct = 100.0 * centrifugal_n / (0.05 if max_grip_n < 0.05 else max_grip_n)

        wheel_r = self.handles.robot.wheel_diam_mm / 2000.0
        v_roll_avg = 0.5 * abs(float(self._wl_qvel[0]) + float(self._wr_qvel[0])) * wheel_r
        denom = max(v_roll_avg, v_fwd)
        self.fast_slip_pct = (
            0.0 if denom < 0.015 else min(100.0, abs(v_roll_avg - v_fwd) / max(0.05, denom) * 100.0)
        )

        if sensor_heights_mm is not None:
            nom_h = float(self.handles.robot.sensor_height_mm)
            self.fast_bump_dz_mm = max(abs(h - nom_h) for h in sensor_heights_mm)
        else:
            self.fast_bump_dz_mm = 0.0

    def _bind_views(self, data: mujoco.MjData) -> None:
        self._chassis_xipos = data.body("robot_chassis").xipos
        self._wl_xipos = data.body("wheel_left").xipos
        self._wr_xipos = data.body("wheel_right").xipos
        self._chassis_xmat = data.body("robot_chassis").xmat
        self._gyro_data = data.sensor("chassis_gyro").data
        self._wl_qvel = data.joint("wheel_left_joint").qvel
        self._wr_qvel = data.joint("wheel_right_joint").qvel
        self._views_bound = True

    def extract(
        self,
        data: mujoco.MjData,
        motor_out: MotorOutput | None = None,
        sensor_heights_mm: list[float] | None = None,
    ) -> Physics3DMetrics:
        """Compute all 3D physics metrics for the current simulation state."""
        if not self._views_bound:
            self._bind_views(data)

        # Composite robot CoM in world mm
        inv_m = 1.0 / self._total_mass
        mc, mwl, mwr = self._m_chassis, self._m_wl, self._m_wr
        cx_p, wl_p, wr_p = self._chassis_xipos, self._wl_xipos, self._wr_xipos
        com_mm = (
            float((mc * cx_p[0] + mwl * wl_p[0] + mwr * wr_p[0]) * inv_m * 1000.0),
            float((mc * cx_p[1] + mwl * wl_p[1] + mwr * wr_p[1]) * inv_m * 1000.0),
            float((mc * cx_p[2] + mwl * wl_p[2] + mwr * wr_p[2]) * inv_m * 1000.0),
        )

        # Orientation (R_chassis columns: +X fwd, +Y left, +Z up)
        rm = self._chassis_xmat
        fwd_x, fwd_y, fwd_z = float(rm[0]), float(rm[3]), float(rm[6])
        left_x, left_y, left_z = float(rm[1]), float(rm[4]), float(rm[7])
        r20, r21, r22 = float(rm[6]), float(rm[7]), float(rm[8])
        yaw_deg = math.degrees(math.atan2(float(rm[3]), float(rm[0])))
        pitch_deg = math.degrees(math.atan2(r20, math.hypot(r21, r22)))
        roll_deg = math.degrees(math.atan2(r21, r22))

        # Gyro in deg/s (from IMU site sensor)
        gyro_rad = self._gyro_data
        gx, gy, gz = float(gyro_rad[0]), float(gyro_rad[1]), float(gyro_rad[2])
        gyro_dps = (math.degrees(gx), math.degrees(gy), math.degrees(gz))

        # Contact force decomposition
        fn_l = 0.0
        fn_r = 0.0
        fn_caster = 0.0
        scrape_force = 0.0
        lat_force = 0.0
        self.active_obstacle_gids.clear()
        self.active_penalty_gids.clear()

        for i in range(int(data.ncon)):
            con = data.contact[i]
            g1 = int(con.geom1)
            g2 = int(con.geom2)
            if g1 not in self._robot_gids and g2 not in self._robot_gids:
                continue

            mujoco.mj_contactForce(self.model, data, i, self._cforce_buf)
            c0 = float(self._cforce_buf[0])
            c1 = float(self._cforce_buf[1])
            c2 = float(self._cforce_buf[2])
            fn = c0 if c0 > 0.0 else 0.0
            cf = con.frame
            fwx = c0 * float(cf[0]) + c1 * float(cf[3]) + c2 * float(cf[6])
            fwy = c0 * float(cf[1]) + c1 * float(cf[4]) + c2 * float(cf[7])
            fwz = c0 * float(cf[2]) + c1 * float(cf[5]) + c2 * float(cf[8])
            f_mag = math.sqrt(fwx * fwx + fwy * fwy + fwz * fwz)

            robot_is_g2 = g2 in self._robot_gids
            robot_gid = g2 if robot_is_g2 else g1
            other_gid = g1 if robot_is_g2 else g2
            sgn = 1.0 if robot_is_g2 else -1.0

            if other_gid in self._obstacle_gids:
                self.active_obstacle_gids.add(other_gid)
            elif other_gid in self._penalty_gids:
                self.active_penalty_gids.add(other_gid)

            if robot_gid == self._wheel_l_gid:
                fn_l += fn
                lat_force += sgn * (fwx * left_x + fwy * left_y + fwz * left_z)
            elif robot_gid == self._wheel_r_gid:
                fn_r += fn
                lat_force += sgn * (fwx * left_x + fwy * left_y + fwz * left_z)
            elif robot_gid == self._caster_gid:
                fn_caster += fn
                lat_force += sgn * (fwx * left_x + fwy * left_y + fwz * left_z)
            elif robot_gid in self._scrape_gids and other_gid not in self._obstacle_gids:
                scrape_force += f_mag

        # Wheel hub velocities & longitudinal slip %
        mujoco.mj_objectVelocity(
            self.model, data, mujoco.mjtObj.mjOBJ_BODY, self._wheel_l_bid, self._vel6_l, 0
        )
        mujoco.mj_objectVelocity(
            self.model, data, mujoco.mjtObj.mjOBJ_BODY, self._wheel_r_bid, self._vel6_r, 0
        )
        v_hub_l = float(self._vel6_l[3]) * fwd_x + float(self._vel6_l[4]) * fwd_y + float(self._vel6_l[5]) * fwd_z
        v_hub_r = float(self._vel6_r[3]) * fwd_x + float(self._vel6_r[4]) * fwd_y + float(self._vel6_r[5]) * fwd_z

        wheel_r = self.handles.robot.wheel_diam_mm / 2000.0
        v_roll_l = float(self._wl_qvel[0]) * wheel_r
        v_roll_r = float(self._wr_qvel[0]) * wheel_r

        def _slip_pct(v_roll: float, v_hub: float) -> float:
            denom = max(abs(v_roll), abs(v_hub))
            if denom < 0.015:
                return 0.0
            return min(100.0, abs(v_roll - v_hub) / (0.05 if denom < 0.05 else denom) * 100.0)

        slip_l = _slip_pct(v_roll_l, v_hub_l)
        slip_r = _slip_pct(v_roll_r, v_hub_r)

        # Centrifugal force vs available lateral tire grip
        v_fwd = 0.5 * (v_hub_l + v_hub_r)
        centrifugal_n = self._total_mass * abs(v_fwd * gz)
        mu = float(self.handles.track.optics.friction_mu)
        max_grip_n = mu * (fn_l + fn_r)
        grip_util = 100.0 * centrifugal_n / (0.05 if max_grip_n < 0.05 else max_grip_n)

        s_heights = (
            list(sensor_heights_mm)
            if sensor_heights_mm is not None
            else [float(self.handles.robot.sensor_height_mm)] * 5
        )
        nom_h = float(self.handles.robot.sensor_height_mm)
        bump_dz = max(abs(h - nom_h) for h in s_heights)

        torques = (
            (motor_out.torque_l_nm, motor_out.torque_r_nm)
            if motor_out is not None
            else (0.0, 0.0)
        )
        currents = (
            (motor_out.current_l_a, motor_out.current_r_a)
            if motor_out is not None
            else (0.0, 0.0)
        )
        batt_v = motor_out.battery_v if motor_out is not None else float(self.handles.robot.battery_v_nominal)

        return Physics3DMetrics.model_construct(
            mass_kg=self._total_mass,
            com_mm=com_mm,
            inertia_diag=self._inertia_diag,
            normal_force_l_n=fn_l,
            normal_force_r_n=fn_r,
            normal_force_caster_n=fn_caster,
            wheel_slip_l_pct=slip_l,
            wheel_slip_r_pct=slip_r,
            lateral_force_n=lat_force,
            centrifugal_force_n=centrifugal_n,
            max_grip_n=max_grip_n,
            grip_utilization_pct=grip_util,
            roll_deg=roll_deg,
            pitch_deg=pitch_deg,
            yaw_deg=yaw_deg,
            gyro_dps=gyro_dps,
            sensor_heights_mm=s_heights,
            bump_max_dz_mm=bump_dz,
            chassis_scrape=scrape_force > 0.05,
            scrape_force_n=scrape_force,
            motor_torque_nm=torques,
            motor_current_a=currents,
            battery_v=batt_v,
            kinetic_energy_j=float(data.energy[1]),
        )
