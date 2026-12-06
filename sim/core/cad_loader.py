"""CAD (.step / .stp / .stl / .obj) importer and MuJoCo STL normalizer."""

from __future__ import annotations

import re
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh

CAD_ASSETS_DIR = Path(__file__).resolve().parents[1] / "assets" / "cad"
SUPPORTED_CAD_EXTENSIONS = {".step", ".stp", ".stl", ".obj", ".ply", ".glb"}


@dataclass
class CadMeshInfo:
    """Metadata for an imported CAD mesh normalized to meters in MuJoCo frame."""

    stl_path: str
    name: str
    size_mm: tuple[float, float, float]
    bounds_min_mm: tuple[float, float, float]
    bounds_max_mm: tuple[float, float, float]
    centroid_mm: tuple[float, float, float]
    vertices: int
    faces: int


def _safe_stem(name: str) -> str:
    cleaned = re.sub(r"[^a-zA-Z0-9_-]+", "_", name).strip("_")
    return cleaned or "custom_robot"


def import_cad_file(
    src_path: str | Path,
    unit: str = "mm",
    output_name: str | None = None,
    center_xy: bool = False,
    place_on_z0: bool = False,
) -> CadMeshInfo:
    """Load a .step/.stp/.stl/.obj/.glb CAD file, convert to binary .stl in meters.

    MuJoCo expects mesh coordinates in meters (1 unit = 1 m), whereas SolidWorks/Fusion 360
    STEP/STL exports are almost always in millimeters. Passing ``unit="mm"`` scales by 0.001.
    """
    src = Path(src_path).expanduser().resolve()
    if not src.exists():
        raise FileNotFoundError(f"CAD file not found: {src}")

    ext = src.suffix.lower()
    if ext not in {".step", ".stp", ".stl", ".obj", ".ply", ".glb", ".gltf"}:
        raise ValueError(f"Unsupported CAD format '{ext}'. Supported: .step, .stp, .stl, .obj, .ply, .glb")

    loaded = trimesh.load(str(src), force="mesh")
    if isinstance(loaded, trimesh.Scene):
        meshes = [g for g in loaded.geometry.values() if isinstance(g, trimesh.Trimesh)]
        if not meshes:
            raise ValueError(f"No triangle geometry found in '{src.name}'")
        mesh = trimesh.util.concatenate(meshes)
    elif isinstance(loaded, trimesh.Trimesh):
        mesh = loaded.copy()
    else:
        raise ValueError(f"Unexpected mesh type from '{src.name}': {type(loaded)}")

    if len(mesh.vertices) == 0 or len(mesh.faces) == 0:
        raise ValueError(f"Empty mesh in '{src.name}'")

    scale = 0.001 if unit.lower() == "mm" else 1.0
    if scale != 1.0:
        mesh.apply_scale(scale)

    if center_xy:
        bounds = mesh.bounds
        cx = 0.5 * (bounds[0][0] + bounds[1][0])
        cy = 0.5 * (bounds[0][1] + bounds[1][1])
        mesh.apply_translation([-cx, -cy, 0.0])

    if place_on_z0:
        min_z = float(mesh.bounds[0][2])
        mesh.apply_translation([0.0, 0.0, -min_z])

    CAD_ASSETS_DIR.mkdir(parents=True, exist_ok=True)
    stem = _safe_stem(output_name or src.stem)
    out_stl = CAD_ASSETS_DIR / f"{stem}.stl"
    mesh.export(str(out_stl), file_type="stl")

    bmin = mesh.bounds[0] * 1000.0
    bmax = mesh.bounds[1] * 1000.0
    size = (mesh.bounds[1] - mesh.bounds[0]) * 1000.0
    centroid = np.asarray(mesh.centroid, dtype=float) * 1000.0

    return CadMeshInfo(
        stl_path=str(out_stl),
        name=stem,
        size_mm=(round(float(size[0]), 2), round(float(size[1]), 2), round(float(size[2]), 2)),
        bounds_min_mm=(round(float(bmin[0]), 2), round(float(bmin[1]), 2), round(float(bmin[2]), 2)),
        bounds_max_mm=(round(float(bmax[0]), 2), round(float(bmax[1]), 2), round(float(bmax[2]), 2)),
        centroid_mm=(round(float(centroid[0]), 2), round(float(centroid[1]), 2), round(float(centroid[2]), 2)),
        vertices=int(len(mesh.vertices)),
        faces=int(len(mesh.faces)),
    )
