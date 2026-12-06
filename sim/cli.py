"""Headless batch sweep and MuJoCo SysID CLI for HRC 2026 LFR Simulator."""

from __future__ import annotations

import argparse
import csv
import itertools
import json
import math
import statistics
import sys
import time
from pathlib import Path
from typing import Any

import mujoco
import mujoco.minimize as mj_minimize
import numpy as np
from scipy import optimize as scipy_opt

from sim.core import (
    DrivetrainModel,
    RobotParams,
    RunResult,
    TrackSpec,
    build_mj_spec,
    run_headless,
)

ROOT_DIR = Path(__file__).resolve().parent.parent
SIM_DIR = Path(__file__).resolve().parent
DEFAULT_TRACKS = [
    SIM_DIR / "tracks" / "oval_basic.json",
    SIM_DIR / "tracks" / "hrc_2026_full.json",
]


def _load_track(path: Path) -> TrackSpec:
    return TrackSpec.model_validate_json(path.read_text(encoding="utf-8"))


def run_batch(
    track_paths: list[Path],
    base_pwms: list[float],
    kps: list[float],
    kds: list[float],
    glossiness_vals: list[float | None],
    finish_mode: int | None = None,
    finish_arm_mm: float | None = None,
    route_plan: str | None = None,
    obs_avoid_enabled: bool | None = None,
    max_time_s: float = 60.0,
    output_csv: Path = SIM_DIR / "build" / "batch_results.csv",
) -> list[dict[str, Any]]:
    """Run headless N tracks x M firmware/surface sweeps and export CSV summary."""
    rows: list[dict[str, Any]] = []
    combos = list(itertools.product(track_paths, base_pwms, kps, kds, glossiness_vals))

    for track_path, base_pwm, kp, kd, gloss in combos:
        track = _load_track(track_path)
        if gloss is not None:
            track = track.model_copy(
                update={"optics": track.optics.model_copy(update={"glossiness": float(gloss)})}
            )

        patch: dict[str, Any] = {
            "base_pwm": float(base_pwm),
            "kp": float(kp),
            "kd": float(kd),
        }
        if finish_mode is not None:
            patch["finish_mode"] = int(finish_mode)
        if finish_arm_mm is not None:
            patch["finish_arm_mm"] = float(finish_arm_mm)
        if route_plan is not None:
            patch["route_plan"] = route_plan
        if obs_avoid_enabled is not None:
            patch["obs_avoid_enabled"] = bool(obs_avoid_enabled)

        res, _ = run_headless(track, fw_config_patch=patch, max_time_s=max_time_s)
        rows.append(
            {
                "track": track.name,
                "base_pwm": base_pwm,
                "kp": kp,
                "kd": kd,
                "glossiness": track.optics.glossiness,
                "valid": res.valid,
                "finish_reason": res.finish_reason,
                "elapsed_time_s": round(res.elapsed_time_s, 4),
                "penalty_time_s": round(res.penalty_time_s, 3),
                "final_time_s": round(res.final_time_s, 4),
                "inside_finish_box": res.inside_finish_box,
                "corners_inside_count": res.corners_inside_count,
                "offline_duration_max_s": round(res.offline_duration_max_s, 4),
                "penalty_hits": res.penalty_hits,
                "obstacle_hits": res.obstacle_hits,
                "scrape_count": res.scrape_count,
                "max_slip_pct": round(res.max_slip_pct, 3),
                "max_grip_utilization_pct": round(res.max_grip_utilization_pct, 3),
                "bump_max_dz_mm": round(res.bump_max_dz_mm, 3),
                "distance_mm": round(res.distance_mm, 2),
                "realtime_factor": round(res.realtime_factor, 2),
            }
        )

    output_csv.parent.mkdir(parents=True, exist_ok=True)
    if rows:
        with output_csv.open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)

    return rows


def _compensate_deadzone(u: float, dz: float, max_lim: float = 78.0) -> float:
    mag = abs(u)
    if mag < 0.5:
        return 0.0
    dz_c = max(0.0, min(dz, max_lim * 0.5))
    if dz_c <= 0.0 or max_lim <= 0.0:
        return u
    out = dz_c + mag * (max_lim - dz_c) / max_lim
    return out if u > 0.0 else -out


def _extract_log_benchmarks(motor_log: Path, flight_log: Path) -> list[dict[str, float]]:
    """Aggregate straight/differential velocity samples grouped by commanded PWM from real CSVs."""
    raw_samples: list[tuple[float, float, float, str]] = []

    def _parse_file(
        path: Path, time_col: str, dist_col: str, l_col: str, r_col: str, source: str
    ) -> None:
        if not path.is_file():
            return
        with path.open("r", encoding="utf-8") as f:
            rows = list(csv.DictReader(f))
        for i in range(1, len(rows)):
            a, b = rows[i - 1], rows[i]
            try:
                dt = float(b[time_col]) - float(a[time_col])
                dd = float(b[dist_col]) - float(a[dist_col])
                pl = float(b[l_col])
                pr = float(b[r_col])
                pl_prev = float(a[l_col])
                pr_prev = float(a[r_col])
            except (KeyError, ValueError):
                continue
            state = b.get("state", "")
            if (
                0.04 <= dt <= 1.2
                and dd >= 0.0
                and abs(pl - pl_prev) <= 1.0
                and abs(pr - pr_prev) <= 1.0
                and abs(pl - pr) <= 2.0
                and pl > 1.0
                and state in ("FOLLOW", "GAP_HOLD")
            ):
                raw_samples.append((pl, pr, dd / dt, source))

    _parse_file(motor_log, "time_s", "dist_mm", "pwm_L_pct", "pwm_R_pct", "motor_tune_log")
    _parse_file(flight_log, "time_s", "dist_mm", "pwm_L", "pwm_R", "flight_log_dump")

    if not raw_samples:
        raise RuntimeError("No valid active forward segments found in real log CSVs.")

    grouped: dict[tuple[float, float, str], list[float]] = {}
    for pl, pr, v_mm_s, src in raw_samples:
        key = (round(pl, 1), round(pr, 1), src)
        grouped.setdefault(key, []).append(v_mm_s)

    benchmarks: list[dict[str, float]] = []
    for (pl, pr, src), vels in sorted(grouped.items()):
        if len(vels) < 2 and len(grouped) > 3:
            continue
        benchmarks.append(
            {
                "pwm_l_cmd": pl,
                "pwm_r_cmd": pr,
                "v_meas_mm_s": float(statistics.median(vels)),
                "count": float(len(vels)),
                "source": src,  # type: ignore[dict-item]
            }
        )
    return benchmarks


def _simulate_steady_velocity_mm_s(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    robot: RobotParams,
    pwm_l_cmd: float,
    pwm_r_cmd: float,
    duration_s: float = 0.65,
) -> float:
    """Roll out MuJoCo 3D robot on flat mat for duration_s and measure steady-state speed (mm/s)."""
    mujoco.mj_resetData(model, data)
    mujoco.mj_forward(model, data)

    drivetrain = DrivetrainModel(robot)
    # Firmware uses fixed CAL_PWM_DEADZONE = 15.0% when generating applied PWM;
    # sysid fits the physical motor/gearbox deadzone & damping in DrivetrainModel.
    app_l = _compensate_deadzone(pwm_l_cmd, 15.0, 78.0)
    app_r = _compensate_deadzone(pwm_r_cmd, 15.0, 78.0)
    mode_l = 1 if app_l > 0 else (2 if app_l < 0 else 0)
    mode_r = 1 if app_r > 0 else (2 if app_r < 0 else 0)

    n_steps = max(50, int(round(duration_s / float(model.opt.timestep))))
    speeds: list[float] = []
    chassis_id = model.body("robot_chassis").id
    sample_start = int(n_steps * 0.70)

    for step_idx in range(n_steps):
        omega_l = float(data.joint("wheel_left_joint").qvel[0])
        omega_r = float(data.joint("wheel_right_joint").qvel[0])
        mout = drivetrain.step(
            left_mode=mode_l,
            right_mode=mode_r,
            left_pwm_pct=abs(app_l),
            right_pwm_pct=abs(app_r),
            omega_l_rad_s=omega_l,
            omega_r_rad_s=omega_r,
        )
        data.actuator("motor_left").ctrl[0] = mout.torque_l_nm
        data.actuator("motor_right").ctrl[0] = mout.torque_r_nm
        mujoco.mj_step(model, data)
        if step_idx >= sample_start:
            cvel = data.cvel[chassis_id]
            speeds.append(math.hypot(float(cvel[3]), float(cvel[4])) * 1000.0)

    return float(sum(speeds) / max(1, len(speeds)))


def run_sysid(
    motor_log: Path = ROOT_DIR / "motor_tune_log.csv",
    flight_log: Path = ROOT_DIR / "flight_log_dump.csv",
    max_iter: int = 30,
    output_json: Path | None = SIM_DIR / "build" / "sysid_params.json",
) -> dict[str, Any]:
    """Fit motor & friction parameters against real logs via MuJoCo least-squares optimization."""
    benchmarks = _extract_log_benchmarks(motor_log, flight_log)

    flat_track = TrackSpec(
        name="sysid_flat",
        width_mm=2000,
        height_mm=1000,
        strokes=[{"kind": "line", "points_mm": [[200.0, 500.0], [1800.0, 500.0]], "width_mm": 18.0}],  # type: ignore[list-item]
        start_zone={"kind": "thin_line", "cx_mm": 300.0, "cy_mm": 500.0, "heading_deg": 0.0},  # type: ignore[arg-type]
        finish_zone={"kind": "border_box", "cx_mm": 1700.0, "cy_mm": 500.0, "heading_deg": 0.0},  # type: ignore[arg-type]
    )
    base_robot = RobotParams()
    spec, _ = build_mj_spec(flat_track, base_robot)
    model = spec.compile()
    data = mujoco.MjData(model)

    # Parameter vector: [motor_no_load_rpm_6v, motor_stall_torque_nm_6v, pwm_deadzone_pct, motor_gear_damping, friction_mu]
    x0 = np.array(
        [
            base_robot.motor_no_load_rpm_6v,
            base_robot.motor_stall_torque_nm_6v,
            base_robot.pwm_deadzone_pct,
            base_robot.motor_gear_damping,
            flat_track.optics.friction_mu,
        ],
        dtype=np.float64,
    )
    lb = np.array([150.0, 0.05, 5.0, 1.0e-5, 0.30], dtype=np.float64)
    ub = np.array([1500.0, 0.80, 45.0, 2.0e-2, 1.50], dtype=np.float64)

    wheel_pair_ids = [
        i
        for i in range(model.ngeom)
        if model.geom(i).name in ("wheel_left_geom", "wheel_right_geom")
    ]
    orig_frictions = [model.geom_friction[gid].copy() for gid in wheel_pair_ids]

    def _eval_vec(x: np.ndarray) -> tuple[np.ndarray, list[float]]:
        x_flat = np.asarray(x, dtype=np.float64).ravel()
        rpm_nl, stall_nm, dz_pct, b_gear, mu = [float(v) for v in x_flat]
        robot_cand = base_robot.model_copy(
            update={
                "motor_no_load_rpm_6v": rpm_nl,
                "motor_stall_torque_nm_6v": stall_nm,
                "pwm_deadzone_pct": dz_pct,
                "motor_gear_damping": b_gear,
            }
        )
        for gid, orig_f in zip(wheel_pair_ids, orig_frictions):
            model.geom_friction[gid][0] = mu
            model.geom_friction[gid][1] = orig_f[1]
            model.geom_friction[gid][2] = orig_f[2]

        preds: list[float] = []
        res_list: list[float] = []
        for b in benchmarks:
            v_sim = _simulate_steady_velocity_mm_s(
                model, data, robot_cand, b["pwm_l_cmd"], b["pwm_r_cmd"]
            )
            preds.append(v_sim)
            weight = math.sqrt(max(1.0, b["count"]))
            res_list.append(weight * (v_sim - b["v_meas_mm_s"]))
        return np.array(res_list, dtype=np.float64), preds

    def _residual_scipy(x: np.ndarray) -> np.ndarray:
        r, _ = _eval_vec(x)
        return r

    def _residual_mj(x: np.ndarray) -> np.ndarray:
        arr = np.asarray(x, dtype=np.float64)
        if arr.ndim == 1:
            return _eval_vec(arr)[0].reshape(-1, 1)
        return np.column_stack([_eval_vec(arr[:, j])[0] for j in range(arr.shape[1])])

    _, preds_before = _eval_vec(x0)
    meas_arr = np.array([b["v_meas_mm_s"] for b in benchmarks], dtype=np.float64)
    rmse_before = float(np.sqrt(np.mean((np.array(preds_before) - meas_arr) ** 2)))

    # Use MuJoCo's native Levenberg-Marquardt optimizer (mujoco.minimize.least_squares),
    # then polish with scipy.optimize.least_squares (trf) for tight convergence.
    x_mj, _ = mj_minimize.least_squares(
        x0=x0,
        residual=_residual_mj,
        bounds=[lb, ub],
        max_iter=max_iter,
        verbose=mj_minimize.Verbosity.SILENT,
    )
    opt_res = scipy_opt.least_squares(
        _residual_scipy,
        np.clip(x_mj.ravel(), lb, ub),
        bounds=(lb, ub),
        max_nfev=max_iter * 4,
        x_scale="jac",
    )
    x_best = opt_res.x

    _, preds_after = _eval_vec(x_best)
    rmse_after = float(np.sqrt(np.mean((np.array(preds_after) - meas_arr) ** 2)))
    rel_err_pct = [
        abs(p - m) / max(1.0, m) * 100.0 for p, m in zip(preds_after, meas_arr)
    ]

    summary = {
        "benchmarks": [
            {
                **b,
                "v_sim_before_mm_s": round(pb, 2),
                "v_sim_after_mm_s": round(pa, 2),
            }
            for b, pb, pa in zip(benchmarks, preds_before, preds_after)
        ],
        "rmse_before_mm_s": round(rmse_before, 3),
        "rmse_after_mm_s": round(rmse_after, 3),
        "max_rel_err_pct": round(max(rel_err_pct), 2),
        "fitted_params": {
            "motor_no_load_rpm_6v": round(float(x_best[0]), 3),
            "motor_stall_torque_nm_6v": round(float(x_best[1]), 4),
            "pwm_deadzone_pct": round(float(x_best[2]), 3),
            "motor_gear_damping": float(f"{x_best[3]:.6e}"),
            "friction_mu": round(float(x_best[4]), 4),
        },
    }

    if output_json is not None:
        output_json.parent.mkdir(parents=True, exist_ok=True)
        output_json.write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")

    return summary


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="sim.cli",
        description="HRC 2026 MuJoCo 3D LFR Simulator CLI (batch & sysid)",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_batch = sub.add_parser("batch", help="Run headless track x firmware param sweeps")
    p_batch.add_argument(
        "--tracks",
        nargs="+",
        type=Path,
        default=DEFAULT_TRACKS,
        help="Track JSON paths to evaluate",
    )
    p_batch.add_argument("--base-pwm", nargs="+", type=float, default=[10.0, 12.0])
    p_batch.add_argument("--kp", nargs="+", type=float, default=[8.0])
    p_batch.add_argument("--kd", nargs="+", type=float, default=[4.0])
    p_batch.add_argument("--glossiness", nargs="+", type=float, default=None)
    p_batch.add_argument("--finish-mode", type=int, default=None, choices=[0, 1, 2])
    p_batch.add_argument("--finish-arm-mm", type=float, default=None)
    p_batch.add_argument("--route-plan", type=str, default=None)
    p_batch.add_argument("--max-time", type=float, default=60.0)
    p_batch.add_argument(
        "-o", "--output", type=Path, default=SIM_DIR / "build" / "batch_results.csv"
    )

    p_sysid = sub.add_parser("sysid", help="Fit motor & friction params from real CSV logs")
    p_sysid.add_argument("--motor-log", type=Path, default=ROOT_DIR / "motor_tune_log.csv")
    p_sysid.add_argument("--flight-log", type=Path, default=ROOT_DIR / "flight_log_dump.csv")
    p_sysid.add_argument("--max-iter", type=int, default=25)
    p_sysid.add_argument(
        "-o", "--output", type=Path, default=SIM_DIR / "build" / "sysid_params.json"
    )

    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)

    if args.command == "batch":
        gloss_vals: list[float | None] = args.glossiness if args.glossiness else [None]
        t0 = time.perf_counter()
        rows = run_batch(
            track_paths=args.tracks,
            base_pwms=args.base_pwm,
            kps=args.kp,
            kds=args.kd,
            glossiness_vals=gloss_vals,
            finish_mode=args.finish_mode,
            finish_arm_mm=args.finish_arm_mm,
            route_plan=args.route_plan,
            max_time_s=args.max_time,
            output_csv=args.output,
        )
        wall = time.perf_counter() - t0
        print(f"Batch completed {len(rows)} runs in {wall:.2f}s -> {args.output}")
        for r in rows:
            print(
                f"  {r['track']:16s} pwm={r['base_pwm']:4.1f} kp={r['kp']:4.1f} kd={r['kd']:4.1f} "
                f"valid={str(r['valid']):5s} reason={r['finish_reason']:12s} "
                f"t={r['elapsed_time_s']:5.2f}s slip={r['max_slip_pct']:5.1f}% "
                f"grip={r['max_grip_utilization_pct']:5.1f}% scrapes={r['scrape_count']} "
                f"RT={r['realtime_factor']:5.1f}x"
            )
        return 0

    if args.command == "sysid":
        summary = run_sysid(
            motor_log=args.motor_log,
            flight_log=args.flight_log,
            max_iter=args.max_iter,
            output_json=args.output,
        )
        print("MuJoCo SysID completed:")
        print(f"  RMSE before: {summary['rmse_before_mm_s']} mm/s")
        print(f"  RMSE after : {summary['rmse_after_mm_s']} mm/s (max rel err: {summary['max_rel_err_pct']}%)")
        print(f"  Fitted params: {json.dumps(summary['fitted_params'])}")
        for b in summary["benchmarks"]:
            print(
                f"    [{b['source']}] PWM=({b['pwm_l_cmd']},{b['pwm_r_cmd']}) "
                f"meas={b['v_meas_mm_s']:.1f} mm/s | sim_before={b['v_sim_before_mm_s']:.1f} -> "
                f"sim_after={b['v_sim_after_mm_s']:.1f} mm/s"
            )
        return 0

    return 1


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
