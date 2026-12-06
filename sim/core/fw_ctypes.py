"""ctypes wrapper around sim/build/libhrc_v5_fw.so matching sim/fw_bridge/fw_bridge.h."""

from __future__ import annotations

import ctypes
from pathlib import Path

FW_MOTOR_COAST = 0
FW_MOTOR_FWD = 1
FW_MOTOR_REV = 2
FW_MOTOR_BRAKE = 3

FW_STATE_IDLE = 0
FW_STATE_FOLLOW = 1
FW_STATE_GAP_HOLD = 2
FW_STATE_SEARCH_LEFT = 3
FW_STATE_SEARCH_RIGHT = 4
FW_STATE_INVERTED_FOLLOW = 5
FW_STATE_CROSS_OR_FINISH = 6
FW_STATE_FINISH_APPROACH = 7
FW_STATE_JUNCTION_TURN = 8
FW_STATE_OBSTACLE_AVOID = 9
FW_STATE_OBSTACLE_STOP = 10
FW_STATE_STOP_LOST = 11
FW_STATE_STOP_FINISH = 12


class FwTelemetryC(ctypes.Structure):
    """Exact mirror of FwTelemetryC in sim/fw_bridge/fw_bridge.h."""

    _fields_ = [
        ("state", ctypes.c_int32),
        ("raw_bits", ctypes.c_uint8),
        ("black_bits", ctypes.c_uint8),
        ("norm_bits", ctypes.c_uint8),
        ("left_mode", ctypes.c_uint8),
        ("right_mode", ctypes.c_uint8),
        ("stby", ctypes.c_uint8),
        ("color_inverted", ctypes.c_uint8),
        ("junction_count", ctypes.c_uint8),
        ("finish_armed", ctypes.c_uint8),
        ("avoid_phase", ctypes.c_uint8),
        ("avoid_side", ctypes.c_int8),
        ("corner_hint_dir", ctypes.c_int8),
        ("tof_mm", ctypes.c_uint16),
        ("distance_mm", ctypes.c_float),
        ("position_error", ctypes.c_float),
        ("p_term", ctypes.c_float),
        ("i_term", ctypes.c_float),
        ("d_term", ctypes.c_float),
        ("pid_out", ctypes.c_float),
        ("pwm_left_cmd", ctypes.c_float),
        ("pwm_right_cmd", ctypes.c_float),
        ("pwm_left_applied", ctypes.c_float),
        ("pwm_right_applied", ctypes.c_float),
        ("state_elapsed_ms", ctypes.c_uint32),
        ("state_name", ctypes.c_char * 24),
    ]


class FwConfigPatchC(ctypes.Structure):
    """Exact mirror of FwConfigPatchC in sim/fw_bridge/fw_bridge.h."""

    _fields_ = [
        ("base_pwm", ctypes.c_float),
        ("kp", ctypes.c_float),
        ("ki", ctypes.c_float),
        ("kd", ctypes.c_float),
        ("pivot_pwm", ctypes.c_float),
        ("pwm_max_percent", ctypes.c_float),
        ("pwm_deadzone", ctypes.c_float),
        ("wheel_pid_enabled", ctypes.c_uint8),
        ("wheel_max_rpm", ctypes.c_float),
        ("wheel_kp", ctypes.c_float),
        ("wheel_ki", ctypes.c_float),
        ("gap_hold_dist_mm", ctypes.c_float),
        ("gap_timeout_ms", ctypes.c_uint32),
        ("search_timeout_ms", ctypes.c_uint32),
        ("finish_arm_mm", ctypes.c_float),
        ("finish_solid_mm", ctypes.c_float),
        ("finish_enter_mm", ctypes.c_float),
        ("finish_mode", ctypes.c_uint8),
        ("finish_stop_enabled", ctypes.c_uint8),
        ("ignore_s5", ctypes.c_uint8),
        ("tof_enabled", ctypes.c_uint8),
        ("ignore_obs_sensors", ctypes.c_uint8),
        ("obs_avoid_enabled", ctypes.c_uint8),
        ("obs_avoid_side", ctypes.c_int8),
        ("obs_trigger_mm", ctypes.c_uint16),
        ("obs_pwm", ctypes.c_float),
        ("obs_timeout_ms", ctypes.c_uint32),
        ("route_plan", ctypes.c_char * 25),
    ]


def default_fw_so_path() -> Path:
    """Resolve sim/build/libhrc_v5_fw.so relative to repository layout."""
    return Path(__file__).resolve().parents[1] / "build" / "libhrc_v5_fw.so"


class FirmwareBridge:
    """Python ctypes wrapper around compiled HRC v5 firmware shared library."""

    def __init__(self, so_path: str | Path | None = None) -> None:
        path = Path(so_path) if so_path is not None else default_fw_so_path()
        if not path.exists():
            raise FileNotFoundError(
                f"Firmware shared library not found at {path}. Run: bash sim/scripts/build_fw_bridge.sh"
            )
        self._lib = ctypes.CDLL(str(path))

        self._lib.fw_init.argtypes = []
        self._lib.fw_init.restype = None

        self._lib.fw_start.argtypes = [ctypes.c_uint8]
        self._lib.fw_start.restype = None

        self._lib.fw_stop.argtypes = []
        self._lib.fw_stop.restype = None

        self._lib.fw_get_config.argtypes = [ctypes.POINTER(FwConfigPatchC)]
        self._lib.fw_get_config.restype = None

        self._lib.fw_apply_config.argtypes = [ctypes.POINTER(FwConfigPatchC)]
        self._lib.fw_apply_config.restype = None

        self._lib.fw_get_telemetry.argtypes = [ctypes.POINTER(FwTelemetryC)]
        self._lib.fw_get_telemetry.restype = None

        self._lib.fw_step.argtypes = [
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint8,
            ctypes.c_uint16,
            ctypes.c_float,
            ctypes.c_float,
            ctypes.c_uint32,
            ctypes.POINTER(FwTelemetryC),
        ]
        self._lib.fw_step.restype = None

    def init(self) -> None:
        self._lib.fw_init()

    def start(self, enable_motors: bool = True) -> None:
        self._lib.fw_start(1 if enable_motors else 0)

    def stop(self) -> None:
        self._lib.fw_stop()

    def get_config(self) -> FwConfigPatchC:
        cfg = FwConfigPatchC()
        self._lib.fw_get_config(ctypes.byref(cfg))
        return cfg

    def apply_config(self, cfg: FwConfigPatchC) -> None:
        self._lib.fw_apply_config(ctypes.byref(cfg))

    def patch_config(self, **kwargs: object) -> FwConfigPatchC:
        """Read current config, apply keyword overrides, push back to firmware, and return it."""
        cfg = self.get_config()
        for key, val in kwargs.items():
            if not hasattr(cfg, key):
                raise KeyError(f"Unknown FwConfigPatchC field: {key}")
            if key == "route_plan":
                b = str(val).encode("ascii", errors="ignore")[:24]
                cfg.route_plan = b
            elif isinstance(getattr(cfg, key), bool) or key in (
                "wheel_pid_enabled",
                "finish_stop_enabled",
                "ignore_s5",
                "tof_enabled",
                "ignore_obs_sensors",
                "obs_avoid_enabled",
            ):
                setattr(cfg, key, 1 if bool(val) else 0)
            else:
                setattr(cfg, key, val)
        self.apply_config(cfg)
        return cfg

    def get_telemetry(self) -> FwTelemetryC:
        tel = FwTelemetryC()
        self._lib.fw_get_telemetry(ctypes.byref(tel))
        return tel

    def step(
        self,
        s_mask_lr: int,
        slp: bool,
        near_obs: bool,
        tof_mm: int,
        delta_l_mm: float,
        delta_r_mm: float,
        dt_ms: int = 5,
    ) -> FwTelemetryC:
        tel = FwTelemetryC()
        self._lib.fw_step(
            int(s_mask_lr) & 0x1F,
            1 if slp else 0,
            1 if near_obs else 0,
            int(tof_mm) & 0xFFFF,
            float(delta_l_mm),
            float(delta_r_mm),
            int(dt_ms),
            ctypes.byref(tel),
        )
        return tel
