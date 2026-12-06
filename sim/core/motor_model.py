"""6V 500 RPM DC gearmotor + TB6612FNG H-bridge + 2S LiPo battery model."""

from __future__ import annotations

import math
from dataclasses import dataclass

from sim.core.models import RobotParams

# TB6612 motor modes matching fw_bridge.h (0=COAST, 1=FWD, 2=REV, 3=BRAKE)
MODE_COAST = 0
MODE_FWD = 1
MODE_REV = 2
MODE_BRAKE = 3


@dataclass
class MotorOutput:
    """Torque, current, and battery voltage for a single physics step."""

    torque_l_nm: float
    torque_r_nm: float
    current_l_a: float
    current_r_a: float
    battery_v: float


class DrivetrainModel:
    """Physics-based DC motor + TB6612FNG + 2S LiPo electrical-mechanical model.

    Models:
    - 2S LiPo open-circuit voltage + internal resistance sag under load current
    - Motor back-EMF constant k_e derived from 6V 500 RPM no-load rating
    - Torque constant k_t and armature resistance R_a from stall torque at 6V
    - Static/gearbox deadzone friction (matches ~15% PWM threshold)
    - TB6612 Short-Brake (armature shorted -> strong electromagnetic damping torque = -k_t*k_e*omega/R_a)
      vs Coast (open-circuit H-bridge -> only mechanical gearbox viscous damping)
    """

    def __init__(self, robot: RobotParams, battery_soc: float = 0.85) -> None:
        self.robot = robot
        # Interpolate open-circuit voltage between nominal (7.4V) and full (8.2V)
        soc = max(0.0, min(1.0, battery_soc))
        self.v_oc = robot.battery_v_nominal + soc * (robot.battery_v_full - robot.battery_v_nominal)
        self.battery_v = self.v_oc

        # Derive motor constants from 6V datasheet specs
        v_ref = 6.0
        omega_nl_6v = robot.motor_no_load_rpm_6v * (2.0 * math.pi / 60.0)
        self.r_arm = max(0.2, float(robot.motor_armature_r_ohm))
        i_stall_6v = v_ref / self.r_arm
        self.k_t = robot.motor_stall_torque_nm_6v / max(0.1, i_stall_6v)
        # At no-load under 6V, small no-load current drops ~0.15V; back-EMF takes the rest
        self.k_e = max(0.01, (v_ref - 0.15) / max(1.0, omega_nl_6v))
        self.b_gear = float(robot.motor_gear_damping)
        # Gearbox Coulomb friction torque calibrated so pwm_deadzone_pct matches real motor breakaway
        self.t_coulomb = (
            (robot.pwm_deadzone_pct / 100.0)
            * 0.90
            * (robot.battery_v_nominal / 6.0)
            * robot.motor_stall_torque_nm_6v
        )
        self.r_int = float(robot.battery_internal_r_ohm)

    def _single_wheel(
        self,
        mode: int,
        duty_pct: float,
        omega_rad_s: float,
        v_bus: float,
    ) -> tuple[float, float]:
        """Compute (wheel_torque_nm, bus_current_a) for one channel."""
        duty = max(0.0, min(1.0, abs(duty_pct) / 100.0))
        back_emf = self.k_e * omega_rad_s

        if mode == MODE_COAST:
            # Open-circuit H-bridge: zero electrical current, only small gearbox viscous drag
            torque = -self.b_gear * omega_rad_s
            return torque, 0.0

        if mode == MODE_BRAKE:
            # TB6612 Short-Brake: motor terminals shorted through low-side FETs (R_arm + R_fet)
            r_brake = self.r_arm + 0.35
            i_brake = -back_emf / r_brake
            torque = self.k_t * i_brake - self.b_gear * omega_rad_s
            # Braking regenerates/circulates internally, negligible battery draw
            return torque, 0.0

        # FWD or REV active PWM drive
        sign = 1.0 if mode == MODE_FWD else -1.0
        v_applied = sign * duty * v_bus
        i_arm = (v_applied - back_emf) / self.r_arm
        em_torque = self.k_t * i_arm

        # Gearbox static/Coulomb friction opposing motion or applied torque
        if abs(omega_rad_s) > 0.2:
            coulomb = self.t_coulomb * math.copysign(1.0, omega_rad_s)
        else:
            if abs(em_torque) <= self.t_coulomb:
                coulomb = em_torque
            else:
                coulomb = math.copysign(self.t_coulomb, em_torque)

        net_torque = em_torque - coulomb - self.b_gear * omega_rad_s
        i_bus = duty * abs(i_arm)
        return net_torque, i_bus

    def step(
        self,
        left_mode: int,
        right_mode: int,
        left_pwm_pct: float,
        right_pwm_pct: float,
        omega_l_rad_s: float,
        omega_r_rad_s: float,
    ) -> MotorOutput:
        """Evaluate motor torques, currents, and sagged 2S LiPo bus voltage."""
        v_bus = self.battery_v
        tau_l, i_l = self._single_wheel(left_mode, left_pwm_pct, omega_l_rad_s, v_bus)
        tau_r, i_r = self._single_wheel(right_mode, right_pwm_pct, omega_r_rad_s, v_bus)
        v_next = self.v_oc - (i_l + i_r) * self.r_int
        self.battery_v = 5.5 if v_next < 5.5 else v_next
        return MotorOutput(
            torque_l_nm=tau_l,
            torque_r_nm=tau_r,
            current_l_a=i_l,
            current_r_a=i_r,
            battery_v=self.battery_v,
        )
