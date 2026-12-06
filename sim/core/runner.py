"""End-to-end simulation runner combining MuJoCo 1 kHz physics + 200 Hz v5 firmware."""

from __future__ import annotations

import math
import time
from typing import Any

import mujoco

from sim.core.fw_ctypes import FW_STATE_STOP_FINISH, FirmwareBridge
from sim.core.mjcf_builder import SceneHandles, build_mj_spec
from sim.core.models import Physics3DMetrics, RobotParams, RunResult, TelemetryFrame, TrackSpec
from sim.core.motor_model import DrivetrainModel
from sim.core.optics import SensorOpticsModel
from sim.core.physics_metrics import PhysicsMetricsExtractor
from sim.core.scorer import RunScorer


class SimulationSession:
    """Stateful 1000 Hz MuJoCo / 200 Hz Firmware simulation session (usable by Studio & CLI)."""

    def __init__(
        self,
        track: TrackSpec,
        robot: RobotParams | None = None,
        fw_config_patch: dict[str, Any] | None = None,
        seed: int = 42,
        so_path: str | None = None,
        include_floor_texture: bool = True,
    ) -> None:
        self.track = track
        self.robot = robot or RobotParams()
        self.spec, self.handles = build_mj_spec(
            self.track, self.robot, include_floor_texture=include_floor_texture
        )
        self.model = self.spec.compile()
        self.data = mujoco.MjData(self.model)
        mujoco.mj_forward(self.model, self.data)

        self.drivetrain = DrivetrainModel(self.robot)
        self.optics = SensorOpticsModel(self.model, self.handles, seed=seed)
        self.metrics_extractor = PhysicsMetricsExtractor(self.model, self.handles)
        self.scorer = RunScorer(self.model, self.handles)

        self.fw = FirmwareBridge(so_path=so_path)
        self.fw.init()
        if fw_config_patch:
            self.fw.patch_config(**fw_config_patch)
        self.fw.start(enable_motors=True)

        self.sim_time_s: float = 0.0
        self._wl_qpos = self.data.joint("wheel_left_joint").qpos
        self._wr_qpos = self.data.joint("wheel_right_joint").qpos
        self._wl_qvel = self.data.joint("wheel_left_joint").qvel
        self._wr_qvel = self.data.joint("wheel_right_joint").qvel
        self._ml_ctrl = self.data.actuator("motor_left").ctrl
        self._mr_ctrl = self.data.actuator("motor_right").ctrl
        self._chassis_xpos = self.data.body("robot_chassis").xpos
        self._chassis_bid = self.model.body("robot_chassis").id
        self._last_wheel_l_rad = float(self._wl_qpos[0])
        self._last_wheel_r_rad = float(self._wr_qpos[0])
        self._wheel_r_mm = self.robot.wheel_diam_mm * 0.5
        self._last_fw_tel = self.fw.get_telemetry()
        self._last_metrics: Physics3DMetrics = self.metrics_extractor.extract(self.data)
        self._last_ir_analog: list[float] = [0.5] * 5
        self._last_tof_mm: int = 0xFFFF

    def reset(self, fw_config_patch: dict[str, Any] | None = None) -> None:
        """Reset MuJoCo state, optics, scorer, and firmware back to spawn pose."""
        mujoco.mj_resetData(self.model, self.data)
        mujoco.mj_forward(self.model, self.data)
        self.drivetrain = DrivetrainModel(self.robot)
        self.optics = SensorOpticsModel(self.model, self.handles)
        self.scorer = RunScorer(self.model, self.handles)

        self.fw.init()
        if fw_config_patch:
            self.fw.patch_config(**fw_config_patch)
        self.fw.start(enable_motors=True)

        self.sim_time_s = 0.0
        self._last_wheel_l_rad = float(self._wl_qpos[0])
        self._last_wheel_r_rad = float(self._wr_qpos[0])
        self._last_fw_tel = self.fw.get_telemetry()
        self._last_metrics = self.metrics_extractor.extract(self.data)

    def step_control_cycle(self, build_frame: bool = True) -> tuple[TelemetryFrame | None, str | None]:
        """Advance 5 ms (5 x 1 ms MuJoCo steps + 1 x 200 Hz firmware update)."""
        # 1. Sample optics at start of 5 ms cycle
        reading = self.optics.sample_all(
            self.data,
            self.sim_time_s,
            surface=self.track.optics,
            lighting=self.track.lighting,
            robot=self.robot,
        )
        self._last_ir_analog = reading.ir_analog
        self._last_tof_mm = reading.tof_mm

        # 2. Compute wheel displacements since last control cycle (mm)
        cur_wl = float(self._wl_qpos[0])
        cur_wr = float(self._wr_qpos[0])
        dl_mm = (cur_wl - self._last_wheel_l_rad) * self._wheel_r_mm
        dr_mm = (cur_wr - self._last_wheel_r_rad) * self._wheel_r_mm
        self._last_wheel_l_rad = cur_wl
        self._last_wheel_r_rad = cur_wr

        # 3. Step real v5 firmware
        slp_hit = len(self.metrics_extractor.active_obstacle_gids) > 0
        tel = self.fw.step(
            s_mask_lr=reading.s_mask_lr,
            slp=slp_hit,
            near_obs=False,
            tof_mm=reading.tof_mm,
            delta_l_mm=dl_mm,
            delta_r_mm=dr_mm,
            dt_ms=5,
        )
        self._last_fw_tel = tel

        # 4. Step MuJoCo 5 x 1 ms with electrical motor model
        last_motor_out = None
        l_mode = int(tel.left_mode)
        r_mode = int(tel.right_mode)
        l_pwm = float(tel.pwm_left_applied)
        r_pwm = float(tel.pwm_right_applied)
        if not build_frame:
            last_motor_out = self.drivetrain.step(
                left_mode=l_mode,
                right_mode=r_mode,
                left_pwm_pct=l_pwm,
                right_pwm_pct=r_pwm,
                omega_l_rad_s=float(self._wl_qvel[0]),
                omega_r_rad_s=float(self._wr_qvel[0]),
            )
            self._ml_ctrl[0] = last_motor_out.torque_l_nm
            self._mr_ctrl[0] = last_motor_out.torque_r_nm
            mujoco.mj_step(self.model, self.data, nstep=5)
            self.sim_time_s += 5.0 * float(self.model.opt.timestep)
        else:
            for _ in range(5):
                last_motor_out = self.drivetrain.step(
                    left_mode=l_mode,
                    right_mode=r_mode,
                    left_pwm_pct=l_pwm,
                    right_pwm_pct=r_pwm,
                    omega_l_rad_s=float(self._wl_qvel[0]),
                    omega_r_rad_s=float(self._wr_qvel[0]),
                )
                self._ml_ctrl[0] = last_motor_out.torque_l_nm
                self._mr_ctrl[0] = last_motor_out.torque_r_nm
                mujoco.mj_step(self.model, self.data)
                self.sim_time_s += float(self.model.opt.timestep)

        # 5. Extract 3D physics metrics & update scorer
        pos = self._chassis_xpos
        x_mm = float(pos[0] * 1000.0)
        y_mm = float(pos[1] * 1000.0)
        z_mm = float(pos[2] * 1000.0)

        if not build_frame:
            self.metrics_extractor.extract_fast(
                self.data, sensor_heights_mm=reading.sensor_heights_mm
            )
            term_reason = self.scorer.update_fast(
                sim_time_s=self.sim_time_s,
                dt_s=0.005,
                x_mm=x_mm,
                y_mm=y_mm,
                z_mm=z_mm,
                extractor=self.metrics_extractor,
                fw_state=int(tel.state),
                norm_bits=int(tel.norm_bits),
            )
            if term_reason == "STOP_FINISH":
                for _ in range(30):
                    last_motor_out = self.drivetrain.step(
                        left_mode=l_mode,
                        right_mode=r_mode,
                        left_pwm_pct=0.0,
                        right_pwm_pct=0.0,
                        omega_l_rad_s=float(self._wl_qvel[0]),
                        omega_r_rad_s=float(self._wr_qvel[0]),
                    )
                    self._ml_ctrl[0] = last_motor_out.torque_l_nm
                    self._mr_ctrl[0] = last_motor_out.torque_r_nm
                    mujoco.mj_step(self.model, self.data, nstep=5)
                    self.sim_time_s += 5.0 * float(self.model.opt.timestep)
                self._last_metrics = self.metrics_extractor.extract(
                    self.data,
                    motor_out=last_motor_out,
                    sensor_heights_mm=reading.sensor_heights_mm,
                )
            elif term_reason is not None:
                self._last_metrics = self.metrics_extractor.extract(
                    self.data,
                    motor_out=last_motor_out,
                    sensor_heights_mm=reading.sensor_heights_mm,
                )
            return None, term_reason

        metrics = self.metrics_extractor.extract(
            self.data,
            motor_out=last_motor_out,
            sensor_heights_mm=reading.sensor_heights_mm,
        )
        self._last_metrics = metrics

        cvel = self.data.cvel[self._chassis_bid]
        speed_mm_s = float(math.hypot(cvel[3], cvel[4]) * 1000.0)

        term_reason = self.scorer.update(
            sim_time_s=self.sim_time_s,
            dt_s=0.005,
            x_mm=x_mm,
            y_mm=y_mm,
            z_mm=z_mm,
            metrics=metrics,
            extractor=self.metrics_extractor,
            fw_state=int(tel.state),
            norm_bits=int(tel.norm_bits),
        )

        # If robot reached STOP_FINISH, let it settle under Short-Brake for 150 ms so brake slide finishes
        if term_reason == "STOP_FINISH":
            for _ in range(150):
                last_motor_out = self.drivetrain.step(
                    left_mode=l_mode,
                    right_mode=r_mode,
                    left_pwm_pct=0.0,
                    right_pwm_pct=0.0,
                    omega_l_rad_s=float(self._wl_qvel[0]),
                    omega_r_rad_s=float(self._wr_qvel[0]),
                )
                self._ml_ctrl[0] = last_motor_out.torque_l_nm
                self._mr_ctrl[0] = last_motor_out.torque_r_nm
                mujoco.mj_step(self.model, self.data)
                self.sim_time_s += float(self.model.opt.timestep)
            metrics = self.metrics_extractor.extract(
                self.data,
                motor_out=last_motor_out,
                sensor_heights_mm=reading.sensor_heights_mm,
            )
            self._last_metrics = metrics
            pos = self._chassis_xpos
            x_mm = float(pos[0] * 1000.0)
            y_mm = float(pos[1] * 1000.0)
            z_mm = float(pos[2] * 1000.0)

        frame = TelemetryFrame.model_construct(
            sim_time_s=self.sim_time_s,
            x_mm=x_mm,
            y_mm=y_mm,
            z_mm=z_mm,
            yaw_deg=metrics.yaw_deg,
            speed_mm_s=speed_mm_s,
            state=int(tel.state),
            state_name=tel.state_name.decode("ascii", errors="replace"),
            raw_bits=int(tel.raw_bits),
            black_bits=int(tel.black_bits),
            norm_bits=int(tel.norm_bits),
            ir_analog=reading.ir_analog,
            tof_mm=reading.tof_mm,
            distance_mm=float(tel.distance_mm),
            position_error=float(tel.position_error),
            pwm_left_cmd=float(tel.pwm_left_cmd),
            pwm_right_cmd=float(tel.pwm_right_cmd),
            pwm_left_applied=float(tel.pwm_left_applied),
            pwm_right_applied=float(tel.pwm_right_applied),
            left_mode=int(tel.left_mode),
            right_mode=int(tel.right_mode),
            color_inverted=bool(tel.color_inverted),
            junction_count=int(tel.junction_count),
            finish_armed=bool(tel.finish_armed),
            physics=metrics,
        )
        return frame, term_reason


def run_headless(
    track: TrackSpec,
    robot: RobotParams | None = None,
    fw_config_patch: dict[str, Any] | None = None,
    max_time_s: float = 60.0,
    record_telemetry: bool = False,
    seed: int = 42,
) -> tuple[RunResult, list[TelemetryFrame]]:
    """Run a full headless MuJoCo + v5 firmware episode and return (RunResult, frames)."""
    t0 = time.perf_counter()
    session = SimulationSession(
        track=track,
        robot=robot,
        fw_config_patch=fw_config_patch,
        seed=seed,
        include_floor_texture=False,
    )
    frames: list[TelemetryFrame] = []
    n_cycles = int(max_time_s / 0.005)
    term_reason: str | None = None

    for _ in range(n_cycles):
        frame, term_reason = session.step_control_cycle(build_frame=record_telemetry)
        if record_telemetry and frame is not None:
            frames.append(frame)
        if term_reason is not None:
            break

    wall_s = max(1e-6, time.perf_counter() - t0)
    rt_factor = session.sim_time_s / wall_s

    pos = session._chassis_xpos
    x_mm, y_mm = float(pos[0] * 1000.0), float(pos[1] * 1000.0)
    yaw_deg = (
        session._last_metrics.yaw_deg
        if record_telemetry or term_reason is not None
        else session.metrics_extractor.fast_yaw_deg
    )
    fw_state = int(session._last_fw_tel.state)
    dist_mm = float(session._last_fw_tel.distance_mm)

    result = session.scorer.finalize(
        elapsed_time_s=session.sim_time_s,
        x_mm=x_mm,
        y_mm=y_mm,
        yaw_deg=yaw_deg,
        fw_state=fw_state,
        distance_mm=dist_mm,
        realtime_factor=rt_factor,
        fallback_reason=term_reason or "TIME_LIMIT",
    )
    return result, frames
