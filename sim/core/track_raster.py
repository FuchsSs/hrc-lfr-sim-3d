"""Rasterize a TrackSpec at 1 px = 1 mm into albedo, line_mask, and RGBA floor textures."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np
from PIL import Image, ImageDraw

from sim.core.models import FinishZone, InvertZone, Stroke, TrackSpec, ZoneMarker


@dataclass
class TrackRaster:
    """1 px = 1 mm rasterization of a TrackSpec.

    Indexing convention: array[y_px, x_px] corresponds to world (x_mm=x_px, y_mm=y_px),
    where (0, 0) is bottom-left (+X right, +Y up).
    """

    width_mm: int
    height_mm: int
    albedo: np.ndarray        # (H, W) float32 in [0, 1]
    line_mask: np.ndarray     # (H, W) bool, True where logical track line is present
    invert_mask: np.ndarray   # (H, W) bool, True inside inverted-polarity zones
    rgba_image: np.ndarray    # (H, W, 4) uint8 RGBA image (row 0 = y=0)

    def sample_albedo(self, x_mm: float, y_mm: float, default: float = 0.90) -> float:
        """Nearest-mm albedo lookup with bounds guard."""
        xi = int(round(x_mm))
        yi = int(round(y_mm))
        if xi < 0 or xi >= self.width_mm or yi < 0 or yi >= self.height_mm:
            return default
        return float(self.albedo[yi, xi])

    def to_mujoco_rgba_flipped(self) -> np.ndarray:
        """Return vertically flipped RGBA (top-row-first) for OpenGL/MuJoCo 2D textures."""
        return np.ascontiguousarray(self.rgba_image[::-1, :, :])


def _stroke_to_points(stroke: Stroke) -> list[tuple[float, float]]:
    if stroke.kind == "arc" and stroke.center_mm is not None and stroke.radius_mm is not None:
        cx, cy = stroke.center_mm
        r = stroke.radius_mm
        a0 = float(stroke.start_deg or 0.0)
        a1 = float(stroke.end_deg or 0.0)
        arc_len = abs(math.radians(a1 - a0)) * r
        n_steps = max(16, int(math.ceil(arc_len / 2.0)))
        pts: list[tuple[float, float]] = []
        for i in range(n_steps + 1):
            t = i / n_steps
            ang = math.radians(a0 + (a1 - a0) * t)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
        return pts
    return [(float(p[0]), float(p[1])) for p in stroke.points_mm]


def _split_dashed_polyline(
    pts: list[tuple[float, float]], pattern: list[float]
) -> list[list[tuple[float, float]]]:
    """Split a polyline into sub-polylines according to [dash_mm, gap_mm, ...] pattern."""
    if len(pts) < 2:
        return []
    dash_len = float(pattern[0])
    gap_len = float(pattern[1])
    cycle = dash_len + gap_len
    if cycle <= 0.0:
        return [pts]

    segments: list[list[tuple[float, float]]] = []
    cur_seg: list[tuple[float, float]] = []
    s_accum = 0.0

    for idx in range(len(pts) - 1):
        x0, y0 = pts[idx]
        x1, y1 = pts[idx + 1]
        dx = x1 - x0
        dy = y1 - y0
        seg_len = math.hypot(dx, dy)
        if seg_len < 1e-6:
            continue

        pos = 0.0
        while pos < seg_len - 1e-6:
            phase = s_accum % cycle
            in_dash = phase < dash_len
            rem_phase = (dash_len - phase) if in_dash else (cycle - phase)
            step = min(rem_phase, seg_len - pos)
            t0 = pos / seg_len
            t1 = (pos + step) / seg_len
            p0 = (x0 + dx * t0, y0 + dy * t0)
            p1 = (x0 + dx * t1, y0 + dy * t1)

            if in_dash:
                if not cur_seg:
                    cur_seg.append(p0)
                cur_seg.append(p1)
            else:
                if len(cur_seg) >= 2:
                    segments.append(cur_seg)
                cur_seg = []

            pos += step
            s_accum += step

    if len(cur_seg) >= 2:
        segments.append(cur_seg)
    return segments


def _draw_thick_polyline(
    draw: ImageDraw.ImageDraw, pts: list[tuple[float, float]], width_mm: float, fill: int = 255
) -> None:
    if len(pts) < 2:
        return
    w = max(1, int(round(width_mm)))
    r = width_mm * 0.5
    draw.line(pts, fill=fill, width=w, joint="curve")
    # Round caps at all vertices so sharp corners & endpoints are clean
    for x, y in pts:
        draw.ellipse([x - r, y - r, x + r, y + r], fill=fill)


def _oriented_rect_poly(
    cx: float, cy: float, w: float, h: float, angle_deg: float
) -> list[tuple[float, float]]:
    rad = math.radians(angle_deg)
    ca = math.cos(rad)
    sa = math.sin(rad)
    hw, hh = w * 0.5, h * 0.5
    corners = [(-hw, -hh), (hw, -hh), (hw, hh), (-hw, hh)]
    return [(cx + dx * ca - dy * sa, cy + dx * sa + dy * ca) for dx, dy in corners]


def _draw_zone_box(
    draw: ImageDraw.ImageDraw,
    kind: str,
    cx: float,
    cy: float,
    heading_deg: float,
    width_mm: float,
    height_mm: float,
    line_width_mm: float,
    bar_length_mm: float,
) -> None:
    if kind == "thin_line":
        rad = math.radians(heading_deg + 90.0)
        hl = bar_length_mm * 0.5
        p0 = (cx - hl * math.cos(rad), cy - hl * math.sin(rad))
        p1 = (cx + hl * math.cos(rad), cy + hl * math.sin(rad))
        _draw_thick_polyline(draw, [p0, p1], line_width_mm, fill=255)
    elif kind == "solid_box":
        poly = _oriented_rect_poly(cx, cy, width_mm, height_mm, heading_deg)
        draw.polygon(poly, fill=255)
    elif kind == "border_box":
        outer = _oriented_rect_poly(cx, cy, width_mm, height_mm, heading_deg)
        draw.polygon(outer, fill=255)
        inner_w = max(1.0, width_mm - 2.0 * line_width_mm)
        inner_h = max(1.0, height_mm - 2.0 * line_width_mm)
        inner = _oriented_rect_poly(cx, cy, inner_w, inner_h, heading_deg)
        draw.polygon(inner, fill=0)


def _draw_invert_zone(draw: ImageDraw.ImageDraw, iz: InvertZone) -> None:
    if iz.kind == "polygon" and len(iz.points_mm) >= 3:
        draw.polygon([(float(p[0]), float(p[1])) for p in iz.points_mm], fill=255)
    else:
        poly = _oriented_rect_poly(iz.cx_mm, iz.cy_mm, iz.width_mm, iz.height_mm, iz.angle_deg)
        draw.polygon(poly, fill=255)


def rasterize_track(spec: TrackSpec) -> TrackRaster:
    """Rasterize a TrackSpec into 1 px = 1 mm albedo, line_mask, invert_mask, and RGBA texture."""
    w = int(spec.width_mm)
    h = int(spec.height_mm)

    line_img = Image.new("L", (w, h), 0)
    line_draw = ImageDraw.Draw(line_img)

    for stroke in spec.strokes:
        pts = _stroke_to_points(stroke)
        if not pts:
            continue
        if stroke.dash_pattern_mm is not None:
            sub_polylines = _split_dashed_polyline(pts, stroke.dash_pattern_mm)
            for sub in sub_polylines:
                _draw_thick_polyline(line_draw, sub, stroke.width_mm, fill=255)
        else:
            _draw_thick_polyline(line_draw, pts, stroke.width_mm, fill=255)

    # Start & Finish markers
    sz: ZoneMarker = spec.start_zone
    _draw_zone_box(
        line_draw,
        sz.kind,
        sz.cx_mm,
        sz.cy_mm,
        sz.heading_deg,
        sz.width_mm,
        sz.height_mm,
        sz.line_width_mm,
        sz.bar_length_mm,
    )

    fz: FinishZone = spec.finish_zone
    _draw_zone_box(
        line_draw,
        fz.kind,
        fz.cx_mm,
        fz.cy_mm,
        fz.heading_deg,
        fz.width_mm,
        fz.height_mm,
        fz.border_width_mm,
        fz.bar_length_mm,
    )

    inv_img = Image.new("L", (w, h), 0)
    inv_draw = ImageDraw.Draw(inv_img)
    for iz in spec.invert_zones:
        _draw_invert_zone(inv_draw, iz)

    line_mask = np.asarray(line_img, dtype=np.uint8) >= 128
    invert_mask = np.asarray(inv_img, dtype=np.uint8) >= 128

    # Physical albedo: normal zones = white mat + black line; inverted zones = black mat + white line
    white_a = float(spec.optics.white_albedo)
    black_a = float(spec.optics.black_albedo)

    albedo = np.full((h, w), white_a, dtype=np.float32)
    albedo[line_mask] = black_a
    # Inside invert zones: background is black, logical line is white
    inv_bg = invert_mask & (~line_mask)
    inv_line = invert_mask & line_mask
    albedo[inv_bg] = black_a
    albedo[inv_line] = white_a

    # Build crisp visual RGBA texture (sRGB) from albedo
    gray = np.clip(np.round(albedo * 255.0), 0, 255).astype(np.uint8)
    rgba = np.empty((h, w, 4), dtype=np.uint8)
    rgba[:, :, 0] = gray
    rgba[:, :, 1] = gray
    rgba[:, :, 2] = gray
    rgba[:, :, 3] = 255

    # Subtle green tint on start_zone & subtle cyan/blue outline hint? Keep mat visually clean!
    # We keep the mat pure grayscale albedo so visual appearance matches optical sensor physics.

    return TrackRaster(
        width_mm=w,
        height_mm=h,
        albedo=albedo,
        line_mask=line_mask,
        invert_mask=invert_mask,
        rgba_image=rgba,
    )
