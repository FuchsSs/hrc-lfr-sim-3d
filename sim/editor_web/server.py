"""FastAPI server for the HRC 2026 2D Field Editor (port 8766)."""

from __future__ import annotations

import dataclasses
import io
import os
import re
import shutil
from pathlib import Path
from typing import Annotated

import uvicorn
from fastapi import FastAPI, HTTPException, Query, Request
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles
from PIL import Image
from pydantic import BaseModel

from sim.core.cad_loader import SUPPORTED_CAD_EXTENSIONS, import_cad_file
from sim.core.models import RobotParams, TrackSpec
from sim.core.sensor_lab import measure_sensor_sweep
from sim.core.track_raster import rasterize_track

SIM_DIR = Path(__file__).resolve().parent.parent
TRACKS_DIR = SIM_DIR / "tracks"
ACTIVE_TRACK_PATH = TRACKS_DIR / "active.json"
ROBOT_CONFIG_PATH = TRACKS_DIR / "robot.json"
CAD_UPLOAD_DIR = SIM_DIR / "assets" / "cad" / "_uploads"
STATIC_DIR = Path(__file__).resolve().parent

_VALID_NAME_RE = re.compile(r"^[A-Za-z0-9_-]{1,64}$")

app = FastAPI(title="HRC 2026 2D Field Editor", version="1.0.0")


def _validate_track_name(name: str) -> str:
    if not _VALID_NAME_RE.match(name) or name == "active":
        raise HTTPException(
            status_code=400,
            detail="Track name must be 1-64 chars of [A-Za-z0-9_-] and cannot be 'active'.",
        )
    return name


def _atomic_write_text(target: Path, text: str) -> None:
    target.parent.mkdir(parents=True, exist_ok=True)
    tmp = target.parent / f".{target.name}.tmp.{os.getpid()}"
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, target)


def _load_track_file(path: Path) -> TrackSpec:
    if not path.is_file():
        raise HTTPException(status_code=404, detail=f"Track file not found: {path.name}")
    try:
        return TrackSpec.model_validate_json(path.read_text(encoding="utf-8"))
    except Exception as exc:  # pragma: no cover - defensive
        raise HTTPException(status_code=422, detail=f"Invalid TrackSpec JSON: {exc}") from exc


@app.get("/")
def serve_index() -> FileResponse:
    return FileResponse(STATIC_DIR / "index.html")


@app.get("/style.css")
def serve_css() -> FileResponse:
    return FileResponse(STATIC_DIR / "style.css", media_type="text/css")


@app.get("/app.js")
def serve_js() -> FileResponse:
    return FileResponse(STATIC_DIR / "app.js", media_type="application/javascript")


@app.get("/api/health")
def api_health() -> dict[str, object]:
    return {"ok": True, "tracks_dir": str(TRACKS_DIR)}


@app.get("/api/tracks")
def api_list_tracks() -> dict[str, object]:
    TRACKS_DIR.mkdir(parents=True, exist_ok=True)
    names = sorted(
        p.stem for p in TRACKS_DIR.glob("*.json") if p.is_file() and p.stem != "active"
    )
    active_name: str | None = None
    if ACTIVE_TRACK_PATH.is_file():
        try:
            active_spec = TrackSpec.model_validate_json(
                ACTIVE_TRACK_PATH.read_text(encoding="utf-8")
            )
            active_name = active_spec.name
        except Exception:
            active_name = None
    return {"tracks": names, "active": active_name}


@app.get("/api/tracks/active")
def api_get_active_track() -> JSONResponse:
    if ACTIVE_TRACK_PATH.is_file():
        spec = _load_track_file(ACTIVE_TRACK_PATH)
        return JSONResponse(content=spec.model_dump(mode="json"))
    fallback = TRACKS_DIR / "hrc_2026_full.json"
    if fallback.is_file():
        spec = _load_track_file(fallback)
        return JSONResponse(content=spec.model_dump(mode="json"))
    default_spec = TrackSpec(name="default_empty")
    return JSONResponse(content=default_spec.model_dump(mode="json"))


@app.get("/api/tracks/{name}")
def api_get_track(name: str) -> JSONResponse:
    safe_name = _validate_track_name(name)
    spec = _load_track_file(TRACKS_DIR / f"{safe_name}.json")
    return JSONResponse(content=spec.model_dump(mode="json"))


@app.post("/api/tracks/{name}")
def api_save_track(
    name: str,
    spec: TrackSpec,
    activate: Annotated[bool, Query()] = True,
) -> dict[str, object]:
    safe_name = _validate_track_name(name)
    spec_to_save = spec.model_copy(update={"name": safe_name})
    payload = spec_to_save.model_dump_json(indent=2) + "\n"
    target = TRACKS_DIR / f"{safe_name}.json"
    _atomic_write_text(target, payload)
    if activate:
        _atomic_write_text(ACTIVE_TRACK_PATH, payload)
    return {"saved": True, "name": safe_name, "activated": activate}


@app.post("/api/tracks/{name}/activate")
def api_activate_track(name: str) -> dict[str, object]:
    safe_name = _validate_track_name(name)
    src = TRACKS_DIR / f"{safe_name}.json"
    spec = _load_track_file(src)
    payload = spec.model_dump_json(indent=2) + "\n"
    _atomic_write_text(ACTIVE_TRACK_PATH, payload)
    return {"activated": True, "name": safe_name}


@app.get("/api/tracks/{name}/preview.png")
def api_preview_track(
    name: str,
    max_width: Annotated[int, Query(ge=100, le=4000)] = 1200,
) -> Response:
    if name == "active":
        path = ACTIVE_TRACK_PATH if ACTIVE_TRACK_PATH.is_file() else (TRACKS_DIR / "hrc_2026_full.json")
    else:
        safe_name = _validate_track_name(name)
        path = TRACKS_DIR / f"{safe_name}.json"
    spec = _load_track_file(path)
    raster = rasterize_track(spec)
    img = Image.fromarray(raster.to_mujoco_rgba_flipped(), mode="RGBA")
    if img.width > max_width:
        scale = max_width / img.width
        img = img.resize((max_width, max(1, int(round(img.height * scale)))), Image.Resampling.BILINEAR)
    buf = io.BytesIO()
    img.save(buf, format="PNG")
    return Response(content=buf.getvalue(), media_type="image/png")


def _load_robot_config() -> RobotParams:
    if ROBOT_CONFIG_PATH.is_file():
        try:
            return RobotParams.model_validate_json(ROBOT_CONFIG_PATH.read_text(encoding="utf-8"))
        except Exception:
            pass
    return RobotParams()


class SpawnPosePayload(BaseModel):
    x_mm: float
    y_mm: float
    heading_deg: float = 0.0


class SensorSweepPayload(BaseModel):
    line_width_mm: float = 18.0


@app.get("/api/robot")
def api_get_robot() -> JSONResponse:
    return JSONResponse(content=_load_robot_config().model_dump(mode="json"))


@app.post("/api/robot")
def api_save_robot(robot: RobotParams) -> dict[str, object]:
    payload = robot.model_dump_json(indent=2) + "\n"
    _atomic_write_text(ROBOT_CONFIG_PATH, payload)
    return {"saved": True, "path": str(ROBOT_CONFIG_PATH), "sensor_count": robot.sensor_count}


@app.post("/api/cad/upload")
async def api_upload_cad(
    request: Request,
    filename: Annotated[str, Query(min_length=1, max_length=128)],
    unit: Annotated[str, Query()] = "mm",
) -> dict[str, object]:
    raw_name = Path(filename).name
    ext = Path(raw_name).suffix.lower()
    if ext not in SUPPORTED_CAD_EXTENSIONS:
        raise HTTPException(
            status_code=400,
            detail=f"Unsupported CAD extension '{ext}'. Supported: {sorted(SUPPORTED_CAD_EXTENSIONS)}",
        )
    data = await request.body()
    if not data:
        raise HTTPException(status_code=400, detail="Empty CAD upload body.")
    CAD_UPLOAD_DIR.mkdir(parents=True, exist_ok=True)
    safe_stem = re.sub(r"[^A-Za-z0-9_-]", "_", Path(raw_name).stem) or "chassis"
    tmp_src = CAD_UPLOAD_DIR / f"{safe_stem}{ext}"
    tmp_src.write_bytes(data)
    try:
        info = import_cad_file(tmp_src, unit=unit)
    except Exception as exc:
        raise HTTPException(status_code=422, detail=f"CAD import failed: {exc}") from exc
    return {
        "ok": True,
        "stl_path": str(info.stl_path),
        "source_name": info.name,
        "size_mm": list(info.size_mm),
        "center_mm": list(info.centroid_mm),
        "vertex_count": info.vertices,
        "face_count": info.faces,
    }


@app.post("/api/tracks/active/spawn")
def api_set_active_spawn(pose: SpawnPosePayload) -> dict[str, object]:
    path = ACTIVE_TRACK_PATH if ACTIVE_TRACK_PATH.is_file() else (TRACKS_DIR / "hrc_2026_full.json")
    spec = _load_track_file(path)
    updated = spec.model_copy(
        update={
            "spawn_override": {
                "x_mm": float(pose.x_mm),
                "y_mm": float(pose.y_mm),
                "heading_deg": float(pose.heading_deg),
            }
        }
    )
    _atomic_write_text(ACTIVE_TRACK_PATH, updated.model_dump_json(indent=2) + "\n")
    return {"ok": True, "spawn_override": updated.spawn_override}


@app.post("/api/sensor-lab/sweep")
def api_sensor_lab_sweep(body: SensorSweepPayload | None = None) -> dict[str, object]:
    robot = _load_robot_config()
    path = ACTIVE_TRACK_PATH if ACTIVE_TRACK_PATH.is_file() else (TRACKS_DIR / "hrc_2026_full.json")
    track = _load_track_file(path) if path.is_file() else TrackSpec()
    lw = float(body.line_width_mm) if body is not None else float(track.line_width_mm)
    result = measure_sensor_sweep(
        robot=robot,
        optics=track.optics,
        lighting=track.lighting,
        line_width_mm=lw,
    )
    return {
        "line_width_mm": result.line_width_mm,
        "offsets_mm": result.offsets_mm,
        "ir_analog_by_eye": result.curves_ir,
        "ir_1023_by_eye": result.curves_1023,
        "reports": [dataclasses.asdict(r) for r in result.eyes],
    }


if STATIC_DIR.is_dir():
    app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")


def main() -> None:
    uvicorn.run(
        "sim.editor_web.server:app",
        host="0.0.0.0",
        port=8766,
        reload=False,
    )


if __name__ == "__main__":
    main()
