import ctypes
from pathlib import Path
import unittest


REPO_ROOT = Path(__file__).resolve().parents[2]
LIB_PATH = REPO_ROOT / "sim" / "build" / "libhrc_v5_fw.so"

# Motor modes
FW_MOTOR_COAST = 0
FW_MOTOR_FWD = 1
FW_MOTOR_REV = 2
FW_MOTOR_BRAKE = 3

# Robot states
FW_STATE_IDLE = 0
FW_STATE_FOLLOW = 1
FW_STATE_GAP_HOLD = 2
FW_STATE_STOP_FINISH = 12


class FwTelemetryC(ctypes.Structure):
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


def load_fw_lib():
    lib = ctypes.CDLL(str(LIB_PATH))
    lib.fw_init.argtypes = []
    lib.fw_init.restype = None

    lib.fw_start.argtypes = [ctypes.c_uint8]
    lib.fw_start.restype = None

    lib.fw_stop.argtypes = []
    lib.fw_stop.restype = None

    lib.fw_get_config.argtypes = [ctypes.POINTER(FwConfigPatchC)]
    lib.fw_get_config.restype = None

    lib.fw_apply_config.argtypes = [ctypes.POINTER(FwConfigPatchC)]
    lib.fw_apply_config.restype = None

    lib.fw_get_telemetry.argtypes = [ctypes.POINTER(FwTelemetryC)]
    lib.fw_get_telemetry.restype = None

    lib.fw_step.argtypes = [
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint8,
        ctypes.c_uint16,
        ctypes.c_float,
        ctypes.c_float,
        ctypes.c_uint32,
        ctypes.POINTER(FwTelemetryC),
    ]
    lib.fw_step.restype = None
    return lib


class TestFwBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        assert LIB_PATH.exists(), f"Missing compiled library at {LIB_PATH}"
        cls.lib = load_fw_lib()

    def setUp(self):
        self.lib.fw_init()

    def test_load_and_initial_idle_coast(self):
        tel = FwTelemetryC()
        self.lib.fw_get_telemetry(ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_IDLE)
        self.assertEqual(tel.state_name, b"IDLE")
        self.assertEqual(tel.stby, 0)
        self.assertEqual(tel.left_mode, FW_MOTOR_COAST)
        self.assertEqual(tel.right_mode, FW_MOTOR_COAST)

    def test_state_transitions_idle_follow_gap_hold_stop_finish(self):
        tel = FwTelemetryC()
        self.lib.fw_start(1)
        self.lib.fw_get_telemetry(ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_FOLLOW)
        self.assertEqual(tel.stby, 1)

        # Follow centered line (S3 = 0b00100) for 20 ms -> 20 mm
        for _ in range(4):
            self.lib.fw_step(0b00100, 0, 0, 0xFFFF, 5.0, 5.0, 5, ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_FOLLOW)
        self.assertEqual(tel.state_name, b"FOLLOW")
        self.assertEqual(tel.left_mode, FW_MOTOR_FWD)
        self.assertEqual(tel.right_mode, FW_MOTOR_FWD)
        self.assertGreater(tel.pwm_left_applied, 0.0)
        self.assertGreater(tel.pwm_right_applied, 0.0)

        # Enter dashed gap (0b00000) -> transitions to GAP_HOLD
        self.lib.fw_step(0b00000, 0, 0, 0xFFFF, 5.0, 5.0, 5, ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_GAP_HOLD)
        self.assertEqual(tel.state_name, b"GAP_HOLD")

        # Cross gap (40 mm more < 85 mm threshold) and reacquire line
        for _ in range(8):
            self.lib.fw_step(0b00000, 0, 0, 0xFFFF, 5.0, 5.0, 5, ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_GAP_HOLD)

        self.lib.fw_step(0b00100, 0, 0, 0xFFFF, 5.0, 5.0, 5, ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_FOLLOW)

        # Enter solid finish pad (0b11111) and advance until STOP_FINISH
        for _ in range(60):
            self.lib.fw_step(0b11111, 0, 0, 0xFFFF, 4.0, 4.0, 5, ctypes.byref(tel))
            if tel.state == FW_STATE_STOP_FINISH:
                break

        self.assertEqual(tel.state, FW_STATE_STOP_FINISH)
        self.assertEqual(tel.state_name, b"STOP_FIN")
        self.assertEqual(tel.left_mode, FW_MOTOR_BRAKE)
        self.assertEqual(tel.right_mode, FW_MOTOR_BRAKE)
        self.assertEqual(tel.pwm_left_applied, 0.0)
        self.assertEqual(tel.pwm_right_applied, 0.0)

    def test_brake_vs_coast_mode_detection(self):
        tel = FwTelemetryC()
        # After fw_init(), motors are coasting
        self.lib.fw_get_telemetry(ctypes.byref(tel))
        self.assertEqual(tel.left_mode, FW_MOTOR_COAST)
        self.assertEqual(tel.right_mode, FW_MOTOR_COAST)

        # Start and drive forward
        self.lib.fw_start(1)
        self.lib.fw_step(0b00100, 0, 0, 0xFFFF, 2.0, 2.0, 5, ctypes.byref(tel))
        self.assertEqual(tel.left_mode, FW_MOTOR_FWD)
        self.assertEqual(tel.right_mode, FW_MOTOR_FWD)

        # fw_stop() triggers active Short-Brake (AIN1=AIN2=HIGH, BIN1=BIN2=HIGH)
        self.lib.fw_stop()
        self.lib.fw_get_telemetry(ctypes.byref(tel))
        self.assertEqual(tel.state, FW_STATE_IDLE)
        self.assertEqual(tel.left_mode, FW_MOTOR_BRAKE)
        self.assertEqual(tel.right_mode, FW_MOTOR_BRAKE)
        self.assertEqual(tel.stby, 0)

    def test_apply_config_hot_patching(self):
        cfg = FwConfigPatchC()
        self.lib.fw_get_config(ctypes.byref(cfg))
        cfg.base_pwm = 22.0
        cfg.kp = 14.5
        cfg.ki = 0.25
        cfg.kd = 7.0
        cfg.wheel_pid_enabled = 0
        cfg.route_plan = b"slr"
        self.lib.fw_apply_config(ctypes.byref(cfg))

        cfg2 = FwConfigPatchC()
        self.lib.fw_get_config(ctypes.byref(cfg2))
        self.assertAlmostEqual(cfg2.base_pwm, 22.0, places=5)
        self.assertAlmostEqual(cfg2.kp, 14.5, places=5)
        self.assertAlmostEqual(cfg2.ki, 0.25, places=5)
        self.assertAlmostEqual(cfg2.kd, 7.0, places=5)
        self.assertEqual(cfg2.wheel_pid_enabled, 0)
        self.assertEqual(cfg2.route_plan, b"SLR")

        # Verify hot-patched kp/base_pwm immediately affects controller output
        tel = FwTelemetryC()
        self.lib.fw_start(1)
        # First cycle on centered line (S3) exits Start-box exit phase immediately
        self.lib.fw_step(0b00100, 0, 0, 0xFFFF, 2.0, 2.0, 5, ctypes.byref(tel))
        # S2 active (0b01000 -> weight -1.0 -> p_term = -14.5)
        self.lib.fw_step(0b01000, 0, 0, 0xFFFF, 2.0, 2.0, 5, ctypes.byref(tel))
        self.assertAlmostEqual(tel.position_error, -1.0, places=5)
        self.assertAlmostEqual(tel.p_term, -14.5, places=4)


if __name__ == "__main__":
    unittest.main()
