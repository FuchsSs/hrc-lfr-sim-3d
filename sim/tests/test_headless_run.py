"""Headless simulation, batch sweep, SysID, and preset track verification tests."""

from __future__ import annotations

import csv
import sys
from pathlib import Path

SIM_DIR = Path(__file__).resolve().parent.parent
ROOT_DIR = SIM_DIR.parent
if str(ROOT_DIR) not in sys.path:
    sys.path.insert(0, str(ROOT_DIR))

from sim.cli import run_batch, run_sysid
from sim.core import TrackSpec, rasterize_track, run_headless
from sim.editor_web.server import (
    api_get_active_track,
    api_get_track,
    api_health,
    api_list_tracks,
    api_preview_track,
)

TRACKS_DIR = SIM_DIR / "tracks"


def test_preset_tracks_valid_and_rasterize() -> None:
    """Both preset tracks and active.json validate cleanly and rasterize at 1 px = 1 mm."""
    for name in ("oval_basic.json", "hrc_2026_full.json", "active.json"):
        path = TRACKS_DIR / name
        assert path.is_file(), f"Missing track file: {path}"
        spec = TrackSpec.model_validate_json(path.read_text(encoding="utf-8"))
        raster = rasterize_track(spec)
        assert raster.width_mm == spec.width_mm
        assert raster.height_mm == spec.height_mm
        assert int(raster.line_mask.sum()) > 10_000

    full = TrackSpec.model_validate_json((TRACKS_DIR / "hrc_2026_full.json").read_text(encoding="utf-8"))
    assert len(full.invert_zones) >= 1
    assert len(full.speed_bumps) >= 1 and full.speed_bumps[0].count == 3
    assert any(o.role == "track_obstacle" for o in full.obstacles)
    assert any(o.role == "penalty_prop" for o in full.obstacles)


def test_editor_web_api_endpoints() -> None:
    """2D field editor FastAPI handlers return valid health, track list, active track, and PNG preview."""
    assert api_health()["ok"] is True
    listing = api_list_tracks()
    assert "oval_basic" in listing["tracks"]
    assert "hrc_2026_full" in listing["tracks"]
    assert api_get_active_track().status_code == 200
    assert api_get_track("oval_basic").status_code == 200
    png = api_preview_track("oval_basic")
    assert png.status_code == 200
    assert png.media_type == "image/png"
    assert len(png.body) > 1000


def test_headless_oval_basic_stop_finish_and_speed() -> None:
    """Headless oval_basic.json reaches >=10x realtime and valid STOP_FINISH inside 300x300 box."""
    track = TrackSpec.model_validate_json((TRACKS_DIR / "oval_basic.json").read_text(encoding="utf-8"))
    result, frames = run_headless(
        track,
        max_time_s=60.0,
        record_telemetry=False,
    )
    assert result.valid is True, f"Run invalid: {result}"
    assert result.finish_reason == "STOP_FINISH", f"Unexpected finish_reason: {result.finish_reason}"
    assert result.inside_finish_box is True
    assert result.corners_inside_count == 4
    assert result.realtime_factor >= 10.0, f"Too slow: {result.realtime_factor:.2f}x"
    assert frames == []


def test_cli_batch_smoke(tmp_path: Path) -> None:
    """Batch sweep runs headless and outputs CSV with RunResult + 3D physics summary."""
    out_csv = tmp_path / "batch.csv"
    rows = run_batch(
        track_paths=[TRACKS_DIR / "oval_basic.json"],
        base_pwms=[10.0],
        kps=[8.0],
        kds=[4.0],
        glossiness_vals=[None],
        max_time_s=60.0,
        output_csv=out_csv,
    )
    assert len(rows) == 1
    assert out_csv.is_file()
    assert rows[0]["valid"] is True
    assert rows[0]["finish_reason"] == "STOP_FINISH"
    with out_csv.open("r", encoding="utf-8") as f:
        parsed = list(csv.DictReader(f))
    assert len(parsed) == 1
    for col in (
        "track",
        "valid",
        "finish_reason",
        "max_slip_pct",
        "max_grip_utilization_pct",
        "scrape_count",
        "realtime_factor",
    ):
        assert col in parsed[0]


def test_cli_sysid_smoke(tmp_path: Path) -> None:
    """SysID fits motor & friction parameters against real CSV logs and reduces RMSE."""
    out_json = tmp_path / "sysid.json"
    summary = run_sysid(
        motor_log=ROOT_DIR / "motor_tune_log.csv",
        flight_log=ROOT_DIR / "flight_log_dump.csv",
        max_iter=5,
        output_json=out_json,
    )
    assert out_json.is_file()
    assert summary["rmse_after_mm_s"] <= summary["rmse_before_mm_s"]
    assert summary["rmse_after_mm_s"] < 15.0
    fitted = summary["fitted_params"]
    assert 150.0 <= fitted["motor_no_load_rpm_6v"] <= 1500.0
    assert 0.3 <= fitted["friction_mu"] <= 1.5
