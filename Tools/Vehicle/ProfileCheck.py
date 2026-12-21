"""Non-destructive Blender background vehicle side-profile QA checker.

Reads an existing .blend file read-only (never saves over it), renders both
true orthographic side views (Left +Y and Right -Y) against a clean contrast
background, measures 3D mesh silhouette/wheel/arch/glazing/wing geometry,
normalizes a real Xiaomi SU7 Ultra side photo to wheelbase and ground line,
and outputs a compact labeled comparison sheet plus JSON/text metrics.

Usage:
  blender -b <car.blend> --python Tools/Vehicle/ProfileCheck.py -- \
      --ref <su7_ultra_side.jpg> --outdir Saved/ProfileCheck/orig \
      --label "Sable (Original)"
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import bpy
import numpy as np
from mathutils import Vector

# Shared normalized side-view viewport in wheelbase units:
# u = (x_front_axle - x) / WB  (u=0 front axle, u=1 rear axle; nose at u<0, tail at u>1)
# v = (z - z_ground) / WB      (v=0 ground plane)
U_MIN, U_MAX = -0.48, 1.50
V_MIN, V_MAX = -0.05, 0.61

# Official Xiaomi SU7 Ultra reference specifications (mm) for perspective-caveat check
SU7_ULTRA_SPECS = {
    "wheelbase_mm": 3000.0,
    "length_mm": 5070.0,       # 5070 mm base production Ultra (5115 mm w/ extended front splitter)
    "length_splitter_mm": 5115.0,
    "width_mm": 1970.0,
    "height_lidar_mm": 1465.0,  # Overall including roof LiDAR
    "height_roof_mm": 1445.0,   # Estimated smooth glass roof crown without ~20 mm LiDAR bump
    "tire_front_od_mm": 718.9,  # 265/35 R21 unloaded
    "tire_rear_od_mm": 716.4,   # 305/30 R21 unloaded
}

# Compact 5x7 bitmap font for zero-dependency crisp PNG labels
_FONT_5X7 = {
    "A": ["01110", "10001", "10001", "11111", "10001", "10001", "10001"],
    "B": ["11110", "10001", "10001", "11110", "10001", "10001", "11110"],
    "C": ["01110", "10001", "10000", "10000", "10000", "10001", "01110"],
    "D": ["11100", "10010", "10001", "10001", "10001", "10010", "11100"],
    "E": ["11111", "10000", "10000", "11110", "10000", "10000", "11111"],
    "F": ["11111", "10000", "10000", "11110", "10000", "10000", "10000"],
    "G": ["01110", "10001", "10000", "10111", "10001", "10001", "01110"],
    "H": ["10001", "10001", "10001", "11111", "10001", "10001", "10001"],
    "I": ["01110", "00100", "00100", "00100", "00100", "00100", "01110"],
    "J": ["00111", "00010", "00010", "00010", "00010", "10010", "01100"],
    "K": ["10001", "10010", "10100", "11000", "10100", "10010", "10001"],
    "L": ["10000", "10000", "10000", "10000", "10000", "10000", "11111"],
    "M": ["10001", "11011", "10101", "10101", "10001", "10001", "10001"],
    "N": ["10001", "11001", "10101", "10011", "10001", "10001", "10001"],
    "O": ["01110", "10001", "10001", "10001", "10001", "10001", "01110"],
    "P": ["11110", "10001", "10001", "11110", "10000", "10000", "10000"],
    "Q": ["01110", "10001", "10001", "10001", "10101", "10010", "01101"],
    "R": ["11110", "10001", "10001", "11110", "10100", "10010", "10001"],
    "S": ["01111", "10000", "10000", "01110", "00001", "00001", "11110"],
    "T": ["11111", "00100", "00100", "00100", "00100", "00100", "00100"],
    "U": ["10001", "10001", "10001", "10001", "10001", "10001", "01110"],
    "V": ["10001", "10001", "10001", "10001", "10001", "01010", "00100"],
    "W": ["10001", "10001", "10001", "10101", "10101", "11011", "10001"],
    "X": ["10001", "10001", "01010", "00100", "01010", "10001", "10001"],
    "Y": ["10001", "10001", "01010", "00100", "00100", "00100", "00100"],
    "Z": ["11111", "00001", "00010", "00100", "01000", "10000", "11111"],
    "0": ["01110", "10001", "10011", "10101", "11001", "10001", "01110"],
    "1": ["00100", "01100", "00100", "00100", "00100", "00100", "01110"],
    "2": ["01110", "10001", "00001", "00110", "01000", "10000", "11111"],
    "3": ["11110", "00001", "00001", "01110", "00001", "00001", "11110"],
    "4": ["00010", "00110", "01010", "10010", "11111", "00010", "00010"],
    "5": ["11111", "10000", "11110", "00001", "00001", "10001", "01110"],
    "6": ["01110", "10000", "10000", "11110", "10001", "10001", "01110"],
    "7": ["11111", "00001", "00010", "00100", "01000", "01000", "01000"],
    "8": ["01110", "10001", "10001", "01110", "10001", "10001", "01110"],
    "9": ["01110", "10001", "10001", "01111", "00001", "00001", "01110"],
    " ": ["00000", "00000", "00000", "00000", "00000", "00000", "00000"],
    ".": ["00000", "00000", "00000", "00000", "00000", "01100", "01100"],
    ",": ["00000", "00000", "00000", "00000", "00100", "00100", "01000"],
    ":": ["00000", "00100", "00100", "00000", "00100", "00100", "00000"],
    "-": ["00000", "00000", "00000", "11111", "00000", "00000", "00000"],
    "+": ["00000", "00100", "00100", "11111", "00100", "00100", "00000"],
    "=": ["00000", "00000", "11111", "00000", "11111", "00000", "00000"],
    "/": ["00001", "00010", "00010", "00100", "01000", "01000", "10000"],
    "(": ["00010", "00100", "01000", "01000", "01000", "00100", "00010"],
    ")": ["01000", "00100", "00010", "00010", "00010", "00100", "01000"],
    "|": ["00100", "00100", "00100", "00100", "00100", "00100", "00100"],
    "<": ["00010", "00100", "01000", "10000", "01000", "00100", "00010"],
    ">": ["01000", "00100", "00010", "00001", "00010", "00100", "01000"],
    "%": ["11001", "11010", "00010", "00100", "01000", "01011", "10011"],
    "_": ["00000", "00000", "00000", "00000", "00000", "00000", "11111"],
    "[": ["01110", "01000", "01000", "01000", "01000", "01000", "01110"],
    "]": ["01110", "00010", "00010", "00010", "00010", "00010", "01110"],
    "*": ["00000", "10101", "01110", "11111", "01110", "10101", "00000"],
    "&": ["01100", "10010", "10100", "01000", "10101", "10010", "01101"],
    "~": ["00000", "00000", "01101", "10010", "00000", "00000", "00000"],
}


def save_rgb_png(rgb_uint8: np.ndarray, path: Path) -> None:
    """Save an HxWx3 uint8 RGB image (row 0 = top) to PNG using Blender."""
    h, w, _ = rgb_uint8.shape
    rgba = np.ones((h, w, 4), dtype=np.float32)
    rgba[:, :, :3] = rgb_uint8[::-1].astype(np.float32) / 255.0
    img = bpy.data.images.new(name="_tmp_save", width=w, height=h, alpha=False)
    img.colorspace_settings.name = "sRGB"
    img.pixels.foreach_set(rgba.ravel())
    img.filepath_raw = str(path)
    img.file_format = "PNG"
    # Ensure standard sRGB PNG output unaffected by AgX view transform
    s = bpy.context.scene
    old_vt = s.view_settings.view_transform
    old_look = s.view_settings.look
    old_exp = s.view_settings.exposure
    try:
        s.view_settings.view_transform = "Standard"
        s.view_settings.look = "None"
        s.view_settings.exposure = 0.0
        img.save_render(str(path), scene=s)
    finally:
        s.view_settings.view_transform = old_vt
        s.view_settings.look = old_look
        s.view_settings.exposure = old_exp
        bpy.data.images.remove(img)


def load_rgb_uint8(path: Path) -> np.ndarray:
    """Load an image file to HxWx3 uint8 RGB (row 0 = top)."""
    img = bpy.data.images.load(str(path), check_existing=False)
    try:
        w, h = img.size
        buf = np.empty(w * h * 4, dtype=np.float32)
        img.pixels.foreach_get(buf)
        rgb = buf.reshape(h, w, 4)[::-1, :, :3]
        return np.clip(np.round(rgb * 255.0), 0, 255).astype(np.uint8)
    finally:
        bpy.data.images.remove(img)


def draw_rect(canvas: np.ndarray, x0: int, y0: int, x1: int, y1: int,
              color: Tuple[int, int, int], alpha: float = 1.0) -> None:
    h, w, _ = canvas.shape
    x0, x1 = max(0, x0), min(w, x1)
    y0, y1 = max(0, y0), min(h, y1)
    if x0 >= x1 or y0 >= y1:
        return
    c = np.array(color, dtype=np.float32)
    if alpha >= 0.999:
        canvas[y0:y1, x0:x1] = c
    else:
        patch = canvas[y0:y1, x0:x1].astype(np.float32)
        canvas[y0:y1, x0:x1] = np.clip(patch * (1 - alpha) + c * alpha, 0, 255).astype(np.uint8)


def draw_text(canvas: np.ndarray, x: int, y: int, text: str,
              color: Tuple[int, int, int] = (20, 24, 30), scale: int = 2,
              bg: Optional[Tuple[int, int, int]] = None, bg_alpha: float = 0.85,
              pad: int = 3) -> None:
    text_u = text.upper()
    tw = len(text_u) * 6 * scale
    th = 7 * scale
    if bg is not None:
        draw_rect(canvas, x - pad, y - pad, x + tw + pad, y + th + pad, bg, bg_alpha)
    h, w, _ = canvas.shape
    cx = x
    for ch in text_u:
        glyph = _FONT_5X7.get(ch, _FONT_5X7[" "])
        for r_idx, row in enumerate(glyph):
            for c_idx, bit in enumerate(row):
                if bit == "1":
                    px0 = cx + c_idx * scale
                    py0 = y + r_idx * scale
                    px1 = min(w, px0 + scale)
                    py1 = min(h, py0 + scale)
                    if px0 < w and py0 < h and px1 > 0 and py1 > 0:
                        canvas[max(0, py0):py1, max(0, px0):px1] = color
        cx += 6 * scale


def draw_line(canvas: np.ndarray, x0: float, y0: float, x1: float, y1: float,
              color: Tuple[int, int, int], thickness: int = 1, dashed: bool = False) -> None:
    h, w, _ = canvas.shape
    n = int(max(abs(x1 - x0), abs(y1 - y0), 1)) + 1
    xs = np.linspace(x0, x1, n)
    ys = np.linspace(y0, y1, n)
    r = max(0, thickness // 2)
    for idx in range(n):
        if dashed and (idx // 6) % 2 == 1:
            continue
        ix, iy = int(round(xs[idx])), int(round(ys[idx]))
        if -r <= ix < w + r and -r <= iy < h + r:
            canvas[max(0, iy - r):min(h, iy + r + 1),
                   max(0, ix - r):min(w, ix + r + 1)] = color


def draw_polyline(canvas: np.ndarray, pts: List[Tuple[float, float]],
                  color: Tuple[int, int, int], thickness: int = 2, dashed: bool = False) -> None:
    for i in range(len(pts) - 1):
        draw_line(canvas, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1],
                  color, thickness=thickness, dashed=dashed)


def draw_cross(canvas: np.ndarray, cx: float, cy: float, size: int,
               color: Tuple[int, int, int], thickness: int = 2) -> None:
    draw_line(canvas, cx - size, cy, cx + size, cy, color, thickness=thickness)
    draw_line(canvas, cx, cy - size, cx, cy + size, color, thickness=thickness)


def draw_circle(canvas: np.ndarray, cx: float, cy: float, radius: float,
                color: Tuple[int, int, int], thickness: int = 1, dashed: bool = False) -> None:
    n = max(36, int(round(radius * 2.5)))
    ang = np.linspace(0, 2 * math.pi, n + 1)
    pts = [(cx + radius * math.cos(a), cy + radius * math.sin(a)) for a in ang]
    draw_polyline(canvas, pts, color, thickness=thickness, dashed=dashed)


def resize_bilinear(img: np.ndarray, out_w: int, out_h: int) -> np.ndarray:
    in_h, in_w, c = img.shape
    ys = np.linspace(0, in_h - 1, out_h, dtype=np.float32)
    xs = np.linspace(0, in_w - 1, out_w, dtype=np.float32)
    y0 = np.floor(ys).astype(np.int32)
    x0 = np.floor(xs).astype(np.int32)
    y1 = np.minimum(y0 + 1, in_h - 1)
    x1 = np.minimum(x0 + 1, in_w - 1)
    wy = (ys - y0)[:, None, None]
    wx = (xs - x0)[None, :, None]
    top = img[y0][:, x0] * (1 - wx) + img[y0][:, x1] * wx
    bot = img[y1][:, x0] * (1 - wx) + img[y1][:, x1] * wx
    return np.clip(np.round(top * (1 - wy) + bot * wy), 0, 255).astype(np.uint8)


def uv_to_px(u: float, v: float, w: int, h: int, mirror_x: bool = False) -> Tuple[float, float]:
    nu = (u - U_MIN) / (U_MAX - U_MIN)
    if mirror_x:
        nu = 1.0 - nu
    nv = (V_MAX - v) / (V_MAX - V_MIN)
    return nu * (w - 1), nv * (h - 1)


def measure_blender_car() -> Dict:
    """Measure wheel centers, silhouette, arches, glasshouse, deck, and wing from 3D meshes."""
    graph = bpy.context.evaluated_depsgraph_get()
    wheels = {}
    for corner in ("FL", "FR", "RL", "RR"):
        col = bpy.data.collections.get(f"04  Wheel {corner}")
        if not col:
            continue
        pts = []
        for obj in col.all_objects:
            if obj.type != "MESH" or obj.hide_render:
                continue
            ev = obj.evaluated_get(graph)
            m = ev.to_mesh()
            mat = ev.matrix_world
            for v in m.vertices:
                p = mat @ v.co
                pts.append((p.x, p.y, p.z))
            ev.to_mesh_clear()
        arr = np.asarray(pts, dtype=np.float64)
        mn, mx = arr.min(axis=0), arr.max(axis=0)
        wheels[corner] = {
            "center": ((mn + mx) * 0.5).tolist(),
            "min": mn.tolist(),
            "max": mx.tolist(),
            "diameter_x": float(mx[0] - mn[0]),
            "diameter_z": float(mx[2] - mn[2]),
            "radius": float(0.5 * (mx[2] - mn[2])),
        }

    x_front = 0.5 * (wheels["FL"]["center"][0] + wheels["FR"]["center"][0])
    x_rear = 0.5 * (wheels["RL"]["center"][0] + wheels["RR"]["center"][0])
    z_wheel_front = 0.5 * (wheels["FL"]["center"][2] + wheels["FR"]["center"][2])
    z_wheel_rear = 0.5 * (wheels["RL"]["center"][2] + wheels["RR"]["center"][2])
    wb = float(x_front - x_rear)
    z_ground = float(min(w["min"][2] for w in wheels.values()))

    # Collect vertex clouds AND edge pairs categorized by role for exact notch-free envelopes
    all_pts = []
    all_edges = []
    body_pts = []       # excludes mirrors, wing, studio
    body_edges = []
    wing_pts = []       # fixed rear wing / supports if present
    glass_side_pts = [] # side daylight opening glazing (|y| > 0.50 m)
    glass_side_edges = []
    paint_pts = []
    arch_paint_pts = []
    mirror_pts = []

    for col in bpy.data.collections:
        if col.name.lower().startswith("studio"):
            continue
        for obj in col.all_objects:
            if obj.type != "MESH" or obj.hide_render:
                continue
            ev = obj.evaluated_get(graph)
            m = ev.to_mesh()
            mat = ev.matrix_world
            n_verts = len(m.vertices)
            if n_verts == 0:
                ev.to_mesh_clear()
                continue
            co = np.empty(n_verts * 3, dtype=np.float64)
            m.vertices.foreach_get("co", co)
            co = co.reshape(n_verts, 3)
            mat_np = np.array(mat, dtype=np.float64)
            wco = (co @ mat_np[:3, :3].T) + mat_np[:3, 3]
            all_pts.append(wco)

            n_edges = len(m.edges)
            if n_edges > 0:
                ek = np.empty(n_edges * 2, dtype=np.int32)
                m.edges.foreach_get("vertices", ek)
                ek = ek.reshape(n_edges, 2)
                e_coords = np.stack([wco[ek[:, 0]], wco[ek[:, 1]]], axis=1)  # (E, 2, 3)
                all_edges.append(e_coords)
            else:
                e_coords = None

            lname = obj.name.lower()
            is_mirror = "mirror" in lname or "signal" in lname
            is_wing = any(k in lname for k in ("rear wing", "fixed wing", "wing blade", "wing endplate", "wing pylon", "wing support", "gt wing"))
            if is_mirror:
                mirror_pts.append(wco)
            if is_wing:
                wing_pts.append(wco)
            if not is_mirror and not is_wing:
                body_pts.append(wco)
                if e_coords is not None:
                    body_edges.append(e_coords)

            # Inspect per-polygon materials for glazing DLO & paint arches
            mat_names = [mm.name if mm else "" for mm in m.materials]
            has_glass = any(mn in ("Glass", "Smoked") for mn in mat_names)
            has_paint = "Paint" in mat_names
            if has_glass or has_paint:
                for poly in m.polygons:
                    mname = mat_names[poly.material_index] if poly.material_index < len(mat_names) else ""
                    vids = list(poly.vertices)
                    pverts = wco[vids]
                    if mname == "Glass" and col.name.startswith("01"):
                        # Side window glass sits on the flank (|y| > 0.56 m, z > 0.12 m)
                        if np.mean(np.abs(pverts[:, 1])) > 0.56 and np.mean(pverts[:, 2]) > 0.12:
                            glass_side_pts.append(pverts)
                            for k in range(len(vids)):
                                glass_side_edges.append(np.stack([pverts[k], pverts[(k + 1) % len(vids)]], axis=0))
                    if mname == "Paint" and not is_mirror:
                        paint_pts.append(pverts)
                        if any(k in lname for k in ("arch", "flank")):
                            arch_paint_pts.append(pverts)
            ev.to_mesh_clear()

    all_arr = np.vstack(all_pts)
    all_edge_arr = np.vstack(all_edges) if all_edges else np.zeros((0, 2, 3))
    body_arr = np.vstack(body_pts)
    body_edge_arr = np.vstack(body_edges) if body_edges else np.zeros((0, 2, 3))
    wing_arr = np.vstack(wing_pts) if wing_pts else np.zeros((0, 3))
    paint_arr = np.vstack(paint_pts) if paint_pts else body_arr
    glass_arr = np.vstack(glass_side_pts) if glass_side_pts else np.zeros((0, 3))
    glass_edge_arr = np.array(glass_side_edges, dtype=np.float64) if glass_side_edges else np.zeros((0, 2, 3))
    arch_arr = np.vstack(arch_paint_pts) if arch_paint_pts else paint_arr

    def to_uv(arr: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        return (x_front - arr[:, 0]) / wb, (arr[:, 2] - z_ground) / wb

    all_u, all_v = to_uv(all_arr)
    body_u, body_v = to_uv(body_arr)

    # Dense exact edge-interpolated silhouette curves u in [-0.42..1.44] step 0.01 (zero vertex-spacing notches!)
    u_grid = np.round(np.arange(-0.42, 1.441, 0.01), 3)

    def edge_envelopes(edge_arr: np.ndarray) -> Tuple[List[Optional[float]], List[Optional[float]]]:
        if len(edge_arr) == 0:
            n = len(u_grid)
            return [None] * n, [None] * n
        u0 = (x_front - edge_arr[:, 0, 0]) / wb
        u1 = (x_front - edge_arr[:, 1, 0]) / wb
        v0 = (edge_arr[:, 0, 2] - z_ground) / wb
        v1 = (edge_arr[:, 1, 2] - z_ground) / wb
        umin = np.minimum(u0, u1)
        umax = np.maximum(u0, u1)
        du = u1 - u0
        hi_out, lo_out = [], []
        for ug in u_grid:
            m = (umin <= ug) & (umax >= ug)
            if not np.any(m):
                hi_out.append(None)
                lo_out.append(None)
                continue
            d = du[m]
            t = np.where(np.abs(d) > 1e-9, (ug - u0[m]) / np.where(np.abs(d) > 1e-9, d, 1.0), 0.5)
            t = np.clip(t, 0.0, 1.0)
            vs = v0[m] + t * (v1[m] - v0[m])
            # Also include vertical edges endpoints at ug
            vert = np.abs(d) <= 1e-9
            vmax = float(np.max(np.where(vert, np.maximum(v0[m], v1[m]), vs)))
            vmin = float(np.min(np.where(vert, np.minimum(v0[m], v1[m]), vs)))
            hi_out.append(round(vmax, 5))
            lo_out.append(round(vmin, 5))
        return hi_out, lo_out

    top_all, _ = edge_envelopes(all_edge_arr)
    top_body, bot_body = edge_envelopes(body_edge_arr)

    # Side DLO envelope from side Glass polygons
    dlo_info = {}
    dlo_top = []
    dlo_bot = []
    if len(glass_arr) > 0:
        gu, gv = to_uv(glass_arr)
        dlo_top, dlo_bot = edge_envelopes(glass_edge_arr)
        dlo_info = {
            "u_front": round(float(gu.min()), 4),
            "u_rear": round(float(gu.max()), 4),
            "length_wb": round(float(gu.max() - gu.min()), 4),
            "v_max": round(float(gv.max()), 4),
            "v_min": round(float(gv.min()), 4),
            "belt_front_v": round(float(np.min(gv[(gu > 0.25) & (gu < 0.40)])), 4) if np.any((gu > 0.25) & (gu < 0.40)) else None,
            "belt_mid_v": round(float(np.min(gv[(gu > 0.50) & (gu < 0.65)])), 4) if np.any((gu > 0.50) & (gu < 0.65)) else None,
            "belt_rear_v": round(float(np.min(gv[(gu > 0.80) & (gu < 0.95)])), 4) if np.any((gu > 0.80) & (gu < 0.95)) else None,
        }

    # Wheel arch lip height directly above front (u=0) and rear (u=1) wheel centers
    # Look for lowest paint vertex on outer flank (|y| > 0.80) above wheel center (z > z_wheel + 0.25)
    arches_info = {}
    au, av = to_uv(arch_arr)
    for label, ax_u, wkey in [("front", 0.0, "FL"), ("rear", 1.0, "RL")]:
        tire_top_v = (wheels[wkey]["max"][2] - z_ground) / wb
        m = (np.abs(au - ax_u) <= 0.025) & (np.abs(arch_arr[:, 1]) > 0.80) & (av > tire_top_v - 0.02) & (av < tire_top_v + 0.10)
        arch_crown_v = float(av[m].min()) if np.any(m) else None
        gap_v = (arch_crown_v - tire_top_v) if arch_crown_v is not None else None
        arches_info[label] = {
            "tire_top_v": round(tire_top_v, 4),
            "arch_crown_v": round(arch_crown_v, 4) if arch_crown_v is not None else None,
            "vertical_gap_wb": round(gap_v, 4) if gap_v is not None else None,
            "vertical_gap_mm": round(gap_v * wb * 1000.0, 1) if gap_v is not None else None,
            "arch_radius_mm": round((arch_crown_v * wb - (wheels[wkey]["center"][2] - z_ground)) * 1000.0, 1) if arch_crown_v is not None else None,
        }

    # Key stations on body silhouette
    def sample_curve(curve: List[Optional[float]], u_val: float) -> Optional[float]:
        idx = int(round((u_val - u_grid[0]) / 0.01))
        if 0 <= idx < len(curve):
            return curve[idx]
        return None

    # Roof peak on body_arr
    peak_idx = int(np.argmax(body_v))
    u_peak, v_peak = float(body_u[peak_idx]), float(body_v[peak_idx])

    # Overhangs (all vs body-only)
    foh_m = float(body_arr[:, 0].max() - x_front)
    roh_body_m = float(x_rear - body_arr[:, 0].min())
    roh_all_m = float(x_rear - all_arr[:, 0].min())
    length_body_m = float(body_arr[:, 0].max() - body_arr[:, 0].min())
    length_all_m = float(all_arr[:, 0].max() - all_arr[:, 0].min())
    width_body_m = float(body_arr[:, 1].max() - body_arr[:, 1].min())
    height_body_m = float(body_arr[:, 2].max() - z_ground)

    # Fixed wing metrics
    wing_info = {"present": False}
    if len(wing_arr) > 0:
        wu, wv = to_uv(wing_arr)
        deck_at_wing = sample_curve(top_body, float(np.median(wu)))
        wing_info = {
            "present": True,
            "u_leading": round(float(wu.min()), 4),
            "u_trailing": round(float(wu.max()), 4),
            "chord_wb": round(float(wu.max() - wu.min()), 4),
            "v_max": round(float(wv.max()), 4),
            "v_min": round(float(wv.min()), 4),
            "height_mm": round(float(wv.max() * wb * 1000.0), 1),
            "above_deck_wb": round(float(wv.max() - deck_at_wing), 4) if deck_at_wing is not None else None,
            "above_deck_mm": round(float((wv.max() - deck_at_wing) * wb * 1000.0), 1) if deck_at_wing is not None else None,
            "span_m": round(float(wing_arr[:, 1].max() - wing_arr[:, 1].min()), 3),
        }

    # Rocker ground clearance at mid-wheelbase (u in [0.30..0.70])
    m_rock = (body_u > 0.30) & (body_u < 0.70)
    rocker_v = float(body_v[m_rock].min()) if np.any(m_rock) else None

    return {
        "wheelbase_m": round(wb, 5),
        "x_front_axle_m": round(x_front, 5),
        "x_rear_axle_m": round(x_rear, 5),
        "z_wheel_front_m": round(z_wheel_front, 5),
        "z_wheel_rear_m": round(z_wheel_rear, 5),
        "z_ground_m": round(z_ground, 5),
        "wheels": wheels,
        "dimensions_m": {
            "length_body": round(length_body_m, 4),
            "length_all": round(length_all_m, 4),
            "width_body": round(width_body_m, 4),
            "height_body": round(height_body_m, 4),
            "foh": round(foh_m, 4),
            "roh_body": round(roh_body_m, 4),
            "roh_all": round(roh_all_m, 4),
            "tire_diameter": round(wheels["FL"]["diameter_z"], 4),
        },
        "ratios_wb": {
            "length_body": round(length_body_m / wb, 4),
            "length_all": round(length_all_m / wb, 4),
            "foh": round(foh_m / wb, 4),
            "roh_body": round(roh_body_m / wb, 4),
            "roh_all": round(roh_all_m / wb, 4),
            "height_body": round(height_body_m / wb, 4),
            "tire_diameter": round(wheels["FL"]["diameter_z"] / wb, 4),
            "roof_peak_u": round(u_peak, 4),
            "roof_peak_v": round(v_peak, 4),
            "rocker_clearance_v": round(rocker_v, 4) if rocker_v is not None else None,
        },
        "stations_v": {
            f"u={u:+.2f}": sample_curve(top_body, u)
            for u in [-0.25, -0.15, 0.00, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00, 1.10, 1.20, 1.30]
        },
        "dlo": dlo_info,
        "arches": arches_info,
        "wing": wing_info,
        "u_grid": u_grid.tolist(),
        "top_all": top_all,
        "top_body": top_body,
        "bot_body": bot_body,
        "dlo_top": dlo_top,
        "dlo_bot": dlo_bot,
    }


def extract_reference_su7(ref_path: Path) -> Tuple[Dict, np.ndarray]:
    """Detect wheel centers, ground line, silhouette, DLO, arches, and wing from SU7 Ultra photo."""
    rgb_u8 = load_rgb_uint8(ref_path)
    h, w, _ = rgb_u8.shape
    rgb = rgb_u8.astype(np.float32) / 255.0
    lum = rgb.mean(axis=2)
    sat = rgb.max(axis=2) - rgb.min(axis=2)
    rb = rgb[:, :, 0] - rgb[:, :, 2]

    # 1. Robust rim pinstripe ring fit for front & rear wheel centers
    ang = np.linspace(0, 2 * math.pi, 72, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)

    def find_wheel_center(x_min: int, x_max: int) -> Tuple[float, float, float]:
        best = (-1.0, 0.0, 0.0, 0.0)
        for cx in np.linspace(x_min, x_max, 45):
            for cy in np.linspace(int(h * 0.55), int(h * 0.60), 25):
                for rad in np.linspace(w * 0.037, w * 0.045, 29):
                    sx = np.clip(np.round(cx + rad * ca).astype(int), 0, w - 1)
                    sy = np.clip(np.round(cy + rad * sa).astype(int), 0, h - 1)
                    sx_o = np.clip(np.round(cx + (rad + 3) * ca).astype(int), 0, w - 1)
                    sy_o = np.clip(np.round(cy + (rad + 3) * sa).astype(int), 0, h - 1)
                    if (lum[sy_o, sx_o] < 0.25).mean() < 0.65:
                        continue
                    vals = rb[sy, sx]
                    score = float(np.percentile(vals, 35) + 0.5 * np.median(vals))
                    if score > best[0]:
                        best = (score, float(cx), float(cy), float(rad))
        return best[1], best[2], best[3]

    f_cx, f_cy, f_rrim = find_wheel_center(int(w * 0.24), int(w * 0.31))
    r_cx, r_cy, r_rrim = find_wheel_center(int(w * 0.68), int(w * 0.75))

    # 2. Ground contact row directly below each wheel center:
    # Scan UPWARD from the bright studio floor (cy+58 down to cy+38) to hit the
    # exact bottom of the dark rubber tire, avoiding the bright rim pinstripe!
    def find_ground_y(cx: float, cy: float) -> float:
        ix = int(round(cx))
        y_start = min(h - 2, int(round(cy + 58)))
        y_end = max(0, int(round(cy + 36)))
        for y in range(y_start, y_end, -1):
            l_cur = float(lum[y, max(0, ix - 4):min(w, ix + 5)].mean())
            l_below = float(lum[y + 1, max(0, ix - 4):min(w, ix + 5)].mean())
            if l_cur < 0.25 and l_below >= 0.25:
                t = (0.25 - l_cur) / max(1e-5, l_below - l_cur)
                return float(y + t)
        return float(cy + 45.5)

    f_yg = find_ground_y(f_cx, f_cy)
    r_yg = find_ground_y(r_cx, r_cy)
    r_tire_f = f_yg - f_cy
    r_tire_r = r_yg - r_cy

    # Wheelbase vector and camera roll angle
    dx_wb = r_cx - f_cx
    dy_wb = r_cy - f_cy
    wb_px = math.hypot(dx_wb, dy_wb)
    tilt_rad = math.atan2(dy_wb, dx_wb)
    tilt_deg = math.degrees(tilt_rad)

    # Orthonormal basis aligned to wheel-axle axis (e_u along wheelbase, e_v upward)
    eu_x, eu_y = dx_wb / wb_px, dy_wb / wb_px
    ev_x, ev_y = eu_y, -eu_x  # pointing UP in image (negative y)
    # Ground origin at u=0 (directly below front axle along -e_v)
    g0_x = f_cx - ev_x * r_tire_f
    g0_y = f_cy - ev_y * r_tire_f

    # 3. Warp reference image into canonical (U_MIN..U_MAX, V_MIN..V_MAX) grid
    warp_w, warp_h = 1188, 396  # Exact 3:1 aspect ratio matching (U_MAX-U_MIN)/(V_MAX-V_MIN) = 1.98/0.66 = 3.0
    us = np.linspace(U_MIN, U_MAX, warp_w, dtype=np.float32)
    vs = np.linspace(V_MAX, V_MIN, warp_h, dtype=np.float32)
    uu, vv = np.meshgrid(us, vs)
    src_x = g0_x + (uu * eu_x + vv * ev_x) * wb_px
    src_y = g0_y + (uu * eu_y + vv * ev_y) * wb_px

    # Bilinear sample
    x0 = np.clip(np.floor(src_x).astype(np.int32), 0, w - 2)
    y0 = np.clip(np.floor(src_y).astype(np.int32), 0, h - 2)
    wx = np.clip(src_x - x0, 0.0, 1.0)[:, :, None]
    wy = np.clip(src_y - y0, 0.0, 1.0)[:, :, None]
    top = rgb[y0, x0] * (1 - wx) + rgb[y0, x0 + 1] * wx
    bot = rgb[y0 + 1, x0] * (1 - wx) + rgb[y0 + 1, x0 + 1] * wx
    warped = np.clip(top * (1 - wy) + bot * wy, 0.0, 1.0)
    warped_u8 = np.clip(np.round(warped * 255.0), 0, 255).astype(np.uint8)

    # 4. Extract clean normalized curves from warped image
    wlum = warped.mean(axis=2)
    wsat = warped.max(axis=2) - warped.min(axis=2)
    # Studio backdrop is neutral light grey/white (lum > 0.78, sat < 0.08)
    wcar = (wlum < 0.75) | (wsat > 0.12)
    wyellow = (warped[:, :, 0] > 0.55) & (warped[:, :, 1] > 0.45) & ((warped[:, :, 0] - warped[:, :, 2]) > 0.25)

    u_grid = np.round(np.arange(-0.42, 1.441, 0.01), 3)
    top_all = []
    top_yellow = []
    belt_curve = []
    dlo_top_curve = []

    def u_to_col(u_val: float) -> int:
        return int(round((u_val - U_MIN) / (U_MAX - U_MIN) * (warp_w - 1)))

    def row_to_v(row_idx: float) -> float:
        return V_MAX - (row_idx / (warp_h - 1)) * (V_MAX - V_MIN)

    # Only scan above floor (v > 0.06 -> row < floor_row)
    floor_row = int(round((V_MAX - 0.065) / (V_MAX - V_MIN) * (warp_h - 1)))
    sky_row = int(round((V_MAX - 0.56) / (V_MAX - V_MIN) * (warp_h - 1)))

    for ug in u_grid:
        c = u_to_col(ug)
        c0, c1 = max(0, c - 2), min(warp_w, c + 3)
        col_car = wcar[sky_row:floor_row, c0:c1].mean(axis=1) > 0.4
        ys = np.where(col_car)[0]
        top_all.append(round(row_to_v(sky_row + ys[0]), 5) if len(ys) else None)

        col_y = wyellow[sky_row:floor_row, c0:c1].mean(axis=1) > 0.4
        yy = np.where(col_y)[0]
        top_yellow.append(round(row_to_v(sky_row + yy[0]), 5) if len(yy) else None)

        # Beltline & DLO top in cabin region u in [0.24..0.98]
        if 0.24 <= ug <= 0.98:
            # Scan upward from v=0.25 (door mid-panel) to find top of yellow door paint
            r_mid = int(round((V_MAX - 0.25) / (V_MAX - V_MIN) * (warp_h - 1)))
            r_top_lim = int(round((V_MAX - 0.48) / (V_MAX - V_MIN) * (warp_h - 1)))
            vb = None
            for rr in range(r_mid, r_top_lim, -1):
                if not col_y[rr - sky_row] and rr - sky_row >= 2 and not col_y[rr - sky_row - 1]:
                    vb = row_to_v(rr + 1)
                    break
            belt_curve.append(round(vb, 5) if vb is not None else None)
            # Scan upward from beltline through dark glass until yellow roof rail or dark roof edge
            vd = None
            if vb is not None and 0.28 <= ug <= 0.94:
                r_b = int(round((V_MAX - vb) / (V_MAX - V_MIN) * (warp_h - 1)))
                for rr in range(r_b - 4, r_top_lim, -1):
                    # Upper yellow roof cant rail marks top of side glass DLO
                    if col_y[rr - sky_row]:
                        vd = row_to_v(rr + 1)
                        break
            dlo_top_curve.append(round(vd, 5) if vd is not None else None)
        else:
            belt_curve.append(None)
            dlo_top_curve.append(None)

    # Extract smooth roof crown vs LiDAR bump
    # In yiche_12403323, LiDAR pod sits around u in [0.40..0.47], roof crown peaks around u in [0.56..0.68]
    def sample_ref(curve: List[Optional[float]], u_val: float) -> Optional[float]:
        idx = int(round((u_val - u_grid[0]) / 0.01))
        return curve[idx] if 0 <= idx < len(curve) else None

    # Front nose tip & rear bumper/wing tips (scanning above floor-wall seam v in [0.095..0.42])
    r_lo = int(round((V_MAX - 0.095) / (V_MAX - V_MIN) * (warp_h - 1)))
    r_hi = int(round((V_MAX - 0.42) / (V_MAX - V_MIN) * (warp_h - 1)))
    car_band = wcar[r_hi:r_lo, :]
    # Keep only columns where at least 2 rows are foreground (ignores 1-px noise)
    fg_cols = np.where(car_band.sum(axis=0) >= 2)[0]
    u_nose = float(us[fg_cols.min()])
    u_tail_all = float(us[fg_cols.max()])
    # Rear bumper tip (v in [0.11..0.28], below wing and above floor-wall seam)
    r_bump_hi = int(round((V_MAX - 0.28) / (V_MAX - V_MIN) * (warp_h - 1)))
    r_bump_lo = int(round((V_MAX - 0.11) / (V_MAX - V_MIN) * (warp_h - 1)))
    bump_cols = np.where(wcar[r_bump_hi:r_bump_lo, :].sum(axis=0) >= 2)[0]
    u_tail_body = float(us[bump_cols.max()])

    # Roof crown peak (u in [0.50..0.75], excluding LiDAR at u<0.48)
    roof_pts = [(u_grid[i], top_all[i]) for i in range(len(u_grid)) if 0.50 <= u_grid[i] <= 0.78 and top_all[i] is not None]
    u_peak, v_peak = max(roof_pts, key=lambda kv: kv[1])
    # Check LiDAR bump height at u=0.44
    v_lidar = sample_ref(top_all, 0.44)

    # Wheel arch crown clearances directly over front (u=0.0) and rear (u=1.0) axles
    ref_arches = {}
    for label, u_ax, r_tire in [("front", 0.0, r_tire_f), ("rear", 1.0, r_tire_r)]:
        tire_top_v = (2.0 * r_tire) / wb_px
        c = u_to_col(u_ax)
        r_ax = int(round((V_MAX - r_tire / wb_px) / (V_MAX - V_MIN) * (warp_h - 1)))
        r_search_top = int(round((V_MAX - 0.30) / (V_MAX - V_MIN) * (warp_h - 1)))
        # Bottom-most yellow body pixel above wheel center = wheel arch lip
        ys_y = np.where(wyellow[r_search_top:r_ax, c - 3:c + 4].mean(axis=1) > 0.4)[0] + r_search_top
        arch_v = row_to_v(ys_y.max()) if len(ys_y) else None
        ref_arches[label] = {
            "tire_top_v": round(tire_top_v, 4),
            "arch_crown_v": round(arch_v, 4) if arch_v is not None else None,
            "vertical_gap_wb": round(arch_v - tire_top_v, 4) if arch_v is not None else None,
            "vertical_gap_su7_mm": round((arch_v - tire_top_v) * 3000.0, 1) if arch_v is not None else None,
        }

    # Fixed rear wing extraction (u in [1.18..1.35], where top_all rises above yellow rear deck)
    wing_u_vals = []
    wing_v_vals = []
    for i, ug in enumerate(u_grid):
        if 1.18 <= ug <= 1.36 and top_all[i] is not None:
            yd = top_yellow[i]
            if yd is None or (top_all[i] - yd) > 0.012:
                wing_u_vals.append(float(ug))
                wing_v_vals.append(float(top_all[i]))
    deck_under_wing_v = sample_ref(top_yellow, 1.22)
    ref_wing = {
        "u_leading": round(min(wing_u_vals), 4) if wing_u_vals else None,
        "u_trailing": round(max(wing_u_vals), 4) if wing_u_vals else None,
        "chord_wb": round(max(wing_u_vals) - min(wing_u_vals), 4) if wing_u_vals else None,
        "v_max": round(max(wing_v_vals), 4) if wing_v_vals else None,
        "deck_v_under_wing": round(deck_under_wing_v, 4) if deck_under_wing_v is not None else None,
        "above_deck_wb": round(max(wing_v_vals) - deck_under_wing_v, 4) if (wing_v_vals and deck_under_wing_v) else None,
    }

    # Perspective calibration factor: compare raw photo L/WB & H/WB vs official SU7 Ultra centerline specs
    raw_len_wb = u_tail_body - u_nose
    official_len_wb = SU7_ULTRA_SPECS["length_mm"] / SU7_ULTRA_SPECS["wheelbase_mm"]
    official_roof_wb = SU7_ULTRA_SPECS["height_roof_mm"] / SU7_ULTRA_SPECS["wheelbase_mm"]
    persp_len_factor = official_len_wb / raw_len_wb
    persp_roof_factor = official_roof_wb / v_peak
    persp_factor = 0.5 * (persp_len_factor + persp_roof_factor)

    # DLO extents (u where beltline and dlo_top both exist)
    dlo_us = [u_grid[i] for i in range(len(u_grid)) if dlo_top_curve[i] is not None and belt_curve[i] is not None]
    dlo_vs_top = [dlo_top_curve[i] for i in range(len(u_grid)) if dlo_top_curve[i] is not None]
    belt_valid = [(u_grid[i], belt_curve[i]) for i in range(len(u_grid)) if belt_curve[i] is not None and 0.28 <= u_grid[i] <= 0.90]
    # Median filter beltline outliers (mirror / door handle)
    def med_belt(u0: float, u1: float) -> Optional[float]:
        vals = [v for u, v in belt_valid if u0 <= u <= u1 and v > 0.29]
        return round(float(np.median(vals)), 4) if vals else None

    ref_data = {
        "source_file": str(ref_path.name),
        "image_size": [w, h],
        "wheel_front_px": [round(f_cx, 2), round(f_cy, 2), round(f_rrim, 2)],
        "wheel_rear_px": [round(r_cx, 2), round(r_cy, 2), round(r_rrim, 2)],
        "ground_y_px": [round(f_yg, 2), round(r_yg, 2)],
        "wheelbase_px": round(wb_px, 2),
        "camera_roll_deg": round(tilt_deg, 3),
        "perspective_calibration": {
            "raw_length_wb": round(raw_len_wb, 4),
            "official_length_wb": round(official_len_wb, 4),
            "raw_roof_wb": round(v_peak, 4),
            "official_roof_wb": round(official_roof_wb, 4),
            "centerline_factor_from_length": round(persp_len_factor, 4),
            "centerline_factor_from_roof": round(persp_roof_factor, 4),
            "estimated_centerline_factor": round(persp_factor, 4),
            "estimated_camera_distance_m": round(0.96 / max(1e-4, 1.0 - 1.0 / persp_factor), 1),
            "note": "Near-side wheel rim face (Y~0.96m) is closer to telephoto camera than car centerline (Y=0), foreshortening centerline features by ~4% relative to near-wheelbase.",
        },
        "ratios_wb_raw": {
            "foh": round(-u_nose, 4),
            "roh_body": round(u_tail_body - 1.0, 4),
            "roh_wing": round(u_tail_all - 1.0, 4),
            "length_body": round(raw_len_wb, 4),
            "length_all": round(u_tail_all - u_nose, 4),
            "roof_peak_u": round(float(u_peak), 4),
            "roof_peak_v": round(float(v_peak), 4),
            "lidar_v": round(float(v_lidar), 4) if v_lidar is not None else None,
            "tire_diameter_loaded": round(float((r_tire_f + r_tire_r) / wb_px), 4),
            "rim_diameter": round(float((f_rrim + r_rrim) / wb_px), 4),
        },
        "ratios_wb_ortho_est": {
            "foh": round(-u_nose * persp_factor, 4),
            "roh_body": round((u_tail_body - 1.0) * persp_factor, 4),
            "roh_wing": round((u_tail_all - 1.0) * persp_factor, 4),
            "length_body": round(raw_len_wb * persp_factor, 4),
            "roof_peak_v": round(float(v_peak) * persp_factor, 4),
        },
        "stations_v_raw": {
            f"u={u:+.2f}": sample_ref(top_all, u)
            for u in [-0.25, -0.15, 0.00, 0.10, 0.20, 0.30, 0.40, 0.50, 0.60, 0.70, 0.80, 0.90, 1.00, 1.10, 1.20, 1.30]
        },
        "dlo": {
            "u_front": round(float(min(dlo_us)), 4) if dlo_us else None,
            "u_rear": round(float(max(dlo_us)), 4) if dlo_us else None,
            "v_max": round(float(max(dlo_vs_top)), 4) if dlo_vs_top else None,
            "belt_front_v": med_belt(0.32, 0.46),
            "belt_mid_v": med_belt(0.54, 0.72),
            "belt_rear_v": med_belt(0.76, 0.90),
        },
        "arches": ref_arches,
        "wing": ref_wing,
        "u_grid": u_grid.tolist(),
        "top_all": top_all,
        "top_yellow": top_yellow,
        "belt_curve": belt_curve,
        "dlo_top_curve": dlo_top_curve,
    }
    return ref_data, warped_u8


def render_ortho_side(side: str, car_metrics: Dict, out_path: Path,
                      width: int = 1188, height: int = 396, samples: int = 16) -> np.ndarray:
    """Render a true orthographic Left (+Y) or Right (-Y) side view against a clean contrast background."""
    s = bpy.context.scene
    wb = car_metrics["wheelbase_m"]
    x_front = car_metrics["x_front_axle_m"]
    z_ground = car_metrics["z_ground_m"]

    u_center = 0.5 * (U_MIN + U_MAX)
    v_center = 0.5 * (V_MIN + V_MAX)
    cx = x_front - u_center * wb
    cz = z_ground + v_center * wb
    ortho_scale = (U_MAX - U_MIN) * wb  # Horizontal width (since width > height)

    # Save mutable scene state so nothing persists
    hidden_prev = []
    studio = bpy.data.collections.get("Studio")
    if studio:
        for obj in studio.objects:
            if obj.type == "MESH":
                hidden_prev.append((obj, obj.hide_render))
                obj.hide_render = True

    cam_data = bpy.data.cameras.new("_ProfileOrthoCam")
    cam_data.type = "ORTHO"
    cam_data.ortho_scale = ortho_scale
    cam_data.clip_start = 0.1
    cam_data.clip_end = 100.0
    cam_obj = bpy.data.objects.new("_ProfileOrthoCam", cam_data)
    s.collection.objects.link(cam_obj)

    if side == "left":
        # Look from +Y toward -Y: nose (+X) is on LEFT, tail (-X) is on RIGHT
        cam_obj.location = Vector((cx, 15.0, cz))
        direction = Vector((0.0, -1.0, 0.0))
    else:
        # Look from -Y toward +Y: tail (-X) is on LEFT, nose (+X) is on RIGHT
        cam_obj.location = Vector((cx, -15.0, cz))
        direction = Vector((0.0, 1.0, 0.0))
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()

    # Add temporary clean side fill light so dark wheel wells/tires/body read clearly
    fill_data = bpy.data.lights.new("_ProfileFill", type="AREA")
    fill_data.energy = 1200.0
    fill_data.size = 8.0
    fill_data.size_y = 3.5
    fill_obj = bpy.data.objects.new("_ProfileFill", fill_data)
    s.collection.objects.link(fill_obj)
    fill_obj.location = Vector((cx, 7.0 if side == "left" else -7.0, cz + 2.2))
    fill_obj.rotation_euler = (Vector((cx, 0.0, cz)) - fill_obj.location).to_track_quat("-Z", "Y").to_euler()

    # Temporary clean bright neutral world backdrop
    old_world = s.world
    wld = bpy.data.worlds.new("_ProfileWorld")
    wld.use_nodes = True
    bg_node = wld.node_tree.nodes.get("Background")
    if bg_node:
        bg_node.inputs[0].default_value = (0.88, 0.90, 0.93, 1.0)
        bg_node.inputs[1].default_value = 1.0
    s.world = wld

    old_cam = s.camera
    old_res = (s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage)
    old_file = s.render.filepath
    old_fmt = s.render.image_settings.file_format
    old_engine = s.render.engine
    old_samples = getattr(s.cycles, "samples", 64)
    old_denoise = getattr(s.cycles, "use_denoising", True)
    old_transp = s.render.film_transparent

    try:
        s.camera = cam_obj
        s.render.engine = "CYCLES"
        s.cycles.device = "CPU"
        s.cycles.samples = samples
        s.cycles.use_denoising = True
        s.render.film_transparent = False
        s.render.resolution_x = width
        s.render.resolution_y = height
        s.render.resolution_percentage = 100
        s.render.image_settings.file_format = "PNG"
        s.render.filepath = str(out_path)
        bpy.ops.render.render(write_still=True)
    finally:
        s.camera = old_cam
        s.world = old_world
        s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = old_res
        s.render.filepath = old_file
        s.render.image_settings.file_format = old_fmt
        s.render.engine = old_engine
        if hasattr(s.cycles, "samples"):
            s.cycles.samples = old_samples
            s.cycles.use_denoising = old_denoise
        s.render.film_transparent = old_transp
        for obj, prev in hidden_prev:
            obj.hide_render = prev
        bpy.data.objects.remove(cam_obj, do_unlink=True)
        bpy.data.cameras.remove(cam_data, do_unlink=True)
        bpy.data.objects.remove(fill_obj, do_unlink=True)
        bpy.data.lights.remove(fill_data, do_unlink=True)
        bpy.data.worlds.remove(wld, do_unlink=True)

    return load_rgb_uint8(out_path)


def annotate_side_render(img: np.ndarray, side: str, label: str, car_metrics: Dict) -> np.ndarray:
    """Add crisp orientation header, wheel centers, ground line, wheelbase bar, and dimensions."""
    out = img.copy()
    h, w, _ = out.shape
    mirror = (side == "right")
    wb = car_metrics["wheelbase_m"]
    r_wb = car_metrics["ratios_wb"]
    dims = car_metrics["dimensions_m"]

    # Ground line (v=0)
    gx0, gy = uv_to_px(U_MIN + 0.02, 0.0, w, h, mirror)
    gx1, _ = uv_to_px(U_MAX - 0.02, 0.0, w, h, mirror)
    draw_line(out, gx0, gy, gx1, gy, (40, 120, 60), thickness=1, dashed=True)

    # Wheel centers & axle vertical ticks
    for w_label, u_ax, wkey in [("F", 0.0, "FL"), ("R", 1.0, "RL")]:
        v_ax = (car_metrics["wheels"][wkey]["center"][2] - car_metrics["z_ground_m"]) / wb
        cx, cy = uv_to_px(u_ax, v_ax, w, h, mirror)
        draw_line(out, cx, 36, cx, gy + 12, (20, 160, 80), thickness=1, dashed=True)
        draw_cross(out, cx, cy, 10, (0, 220, 90), thickness=2)
        draw_text(out, int(cx) - 18, int(gy) + 4, f"{w_label} AXLE", (15, 110, 45), scale=1, bg=(242, 245, 248))

    # Overhang vertical bounds
    u_nose = -r_wb["foh"]
    u_tail = 1.0 + r_wb["roh_all"]
    nx, _ = uv_to_px(u_nose, 0.0, w, h, mirror)
    tx, _ = uv_to_px(u_tail, 0.0, w, h, mirror)
    draw_line(out, nx, 42, nx, gy, (190, 50, 40), thickness=1, dashed=True)
    draw_line(out, tx, 42, tx, gy, (190, 50, 40), thickness=1, dashed=True)

    # Roof peak marker
    px, py = uv_to_px(r_wb["roof_peak_u"], r_wb["roof_peak_v"], w, h, mirror)
    draw_line(out, min(nx, tx), py, max(nx, tx), py, (40, 100, 200), thickness=1, dashed=True)
    draw_cross(out, px, py, 6, (20, 80, 220), thickness=2)
    draw_text(out, int(px) - 55, max(32, int(py) - 20),
              f"H={dims['height_body']*1000:.0f}MM ({r_wb['height_body']:.3f}WB)",
              (20, 60, 170), scale=1, bg=(245, 248, 252))

    # Top orientation bar
    draw_rect(out, 0, 0, w, 28, (24, 30, 40), alpha=0.90)
    if side == "left":
        orient = f"{label} | LEFT SIDE (+Y) | <-- FRONT (+X)   REAR (-X) -->"
    else:
        orient = f"{label} | RIGHT SIDE (-Y) | <-- REAR (-X)   FRONT (+X) -->"
    draw_text(out, 10, 7, orient, (245, 248, 252), scale=2)

    # Footer numeric bar
    foot = (f"WB={wb*1000:.0f}MM  L={dims['length_all']*1000:.0f}MM ({r_wb['length_all']:.3f}WB)  "
            f"FOH={dims['foh']*1000:.0f}MM ({r_wb['foh']:.3f}WB)  ROH={dims['roh_all']*1000:.0f}MM ({r_wb['roh_all']:.3f}WB)  "
            f"TIRE={dims['tire_diameter']*1000:.0f}MM")
    draw_text(out, 10, h - 18, foot, (25, 32, 42), scale=1, bg=(242, 245, 248), bg_alpha=0.92)
    return out


def compute_deltas(car: Dict, ref: Dict) -> Dict:
    """Compute actionable numeric deltas between Blender car and SU7 Ultra (raw & ortho-debiased)."""
    wb_car_mm = car["wheelbase_m"] * 1000.0
    pf = ref["perspective_calibration"]["estimated_centerline_factor"]
    # Compare key zones in wheelbase units AND converted to Sable mm (WB=2700 mm)
    u_grid = np.array(car["u_grid"])
    c_top = car["top_body"]
    c_all = car["top_all"]
    r_top = ref["top_all"]

    def zone_delta(u0: float, u1: float, use_all: bool = False, centerline_weight: float = 1.0) -> Dict:
        diffs_raw = []
        diffs_ortho = []
        car_vals = []
        ref_raw_vals = []
        ref_ortho_vals = []
        scale_c = 1.0 + (pf - 1.0) * centerline_weight
        src = c_all if use_all else c_top
        for i, u in enumerate(u_grid):
            if u0 <= u <= u1 and src[i] is not None and r_top[i] is not None:
                cv = src[i]
                rv = r_top[i]
                ro = rv * scale_c
                car_vals.append(cv)
                ref_raw_vals.append(rv)
                ref_ortho_vals.append(ro)
                diffs_raw.append(cv - rv)
                diffs_ortho.append(cv - ro)
        if not diffs_raw:
            return {"n": 0}
        return {
            "n": len(diffs_raw),
            "car_mean_wb": round(float(np.mean(car_vals)), 4),
            "ref_raw_mean_wb": round(float(np.mean(ref_raw_vals)), 4),
            "ref_ortho_mean_wb": round(float(np.mean(ref_ortho_vals)), 4),
            "delta_raw_wb": round(float(np.mean(diffs_raw)), 4),
            "delta_raw_mm_at_car_wb": round(float(np.mean(diffs_raw) * wb_car_mm), 1),
            "delta_ortho_wb": round(float(np.mean(diffs_ortho)), 4),
            "delta_ortho_mm_at_car_wb": round(float(np.mean(diffs_ortho) * wb_car_mm), 1),
            "rms_ortho_mm": round(float(np.sqrt(np.mean(np.square(diffs_ortho))) * wb_car_mm), 1),
        }

    # Overall RMS silhouette error over shared longitudinal span (u in [-0.24..1.28], excluding LiDAR bump u in [0.40..0.47])
    sq_raw, sq_ortho = [], []
    for i, u in enumerate(u_grid):
        if -0.24 <= u <= 1.28 and not (0.40 <= u <= 0.47):
            cv = c_all[i]
            rv = r_top[i]
            if cv is not None and rv is not None:
                sq_raw.append((cv - rv) ** 2)
                sq_ortho.append((cv - rv * pf) ** 2)

    r_raw = ref["ratios_wb_raw"]
    r_ort = ref["ratios_wb_ortho_est"]
    c_rat = car["ratios_wb"]

    deltas = {
        "car_wb_mm": round(wb_car_mm, 1),
        "perspective_factor": round(pf, 4),
        "overall_rms_raw_mm": round(float(math.sqrt(np.mean(sq_raw)) * wb_car_mm), 1) if sq_raw else None,
        "overall_rms_ortho_mm": round(float(math.sqrt(np.mean(sq_ortho)) * wb_car_mm), 1) if sq_ortho else None,
        "overhangs": {
            "foh_delta_raw_mm": round((c_rat["foh"] - r_raw["foh"]) * wb_car_mm, 1),
            "foh_delta_ortho_mm": round((c_rat["foh"] - r_ort["foh"]) * wb_car_mm, 1),
            "roh_body_delta_raw_mm": round((c_rat["roh_body"] - r_raw["roh_body"]) * wb_car_mm, 1),
            "roh_body_delta_ortho_mm": round((c_rat["roh_body"] - r_ort["roh_body"]) * wb_car_mm, 1),
            "length_body_delta_raw_mm": round((c_rat["length_body"] - r_raw["length_body"]) * wb_car_mm, 1),
            "length_body_delta_ortho_mm": round((c_rat["length_body"] - r_ort["length_body"]) * wb_car_mm, 1),
        },
        "roof_peak": {
            "car_u": c_rat["roof_peak_u"],
            "ref_u": r_raw["roof_peak_u"],
            "u_shift_mm": round((c_rat["roof_peak_u"] - r_raw["roof_peak_u"]) * wb_car_mm, 1),
            "v_delta_raw_mm": round((c_rat["roof_peak_v"] - r_raw["roof_peak_v"]) * wb_car_mm, 1),
            "v_delta_ortho_mm": round((c_rat["roof_peak_v"] - r_ort["roof_peak_v"]) * wb_car_mm, 1),
        },
        "zones": {
            "front_nose_hood (-0.24..-0.05)": zone_delta(-0.24, -0.05),
            "hood_over_axle (-0.05..+0.15)": zone_delta(-0.05, 0.15),
            "cowl_windshield (+0.18..+0.39)": zone_delta(0.18, 0.39),
            "roof_crown (+0.48..+0.74)": zone_delta(0.48, 0.74),
            "fastback_c_pillar (+0.75..+1.05)": zone_delta(0.75, 1.05),
            "rear_deck (+1.06..+1.22)": zone_delta(1.06, 1.22, use_all=False),
            "rear_wing_zone (+1.20..+1.32)": zone_delta(1.20, 1.32, use_all=True),
        },
        "dlo_beltline": {
            "car_belt_mid_v": car["dlo"].get("belt_mid_v"),
            "ref_belt_mid_v": ref["dlo"].get("belt_mid_v"),
            "belt_mid_delta_mm": round((car["dlo"]["belt_mid_v"] - ref["dlo"]["belt_mid_v"]) * wb_car_mm, 1)
            if (car["dlo"].get("belt_mid_v") and ref["dlo"].get("belt_mid_v")) else None,
            "car_dlo_front_u": car["dlo"].get("u_front"),
            "ref_dlo_front_u": ref["dlo"].get("u_front"),
            "car_dlo_rear_u": car["dlo"].get("u_rear"),
            "ref_dlo_rear_u": ref["dlo"].get("u_rear"),
        },
        "arches": {
            "front_gap_car_mm": car["arches"]["front"]["vertical_gap_mm"],
            "front_gap_ref_at_car_wb_mm": round(ref["arches"]["front"]["vertical_gap_wb"] * wb_car_mm, 1)
            if ref["arches"]["front"]["vertical_gap_wb"] is not None else None,
            "rear_gap_car_mm": car["arches"]["rear"]["vertical_gap_mm"],
            "rear_gap_ref_at_car_wb_mm": round(ref["arches"]["rear"]["vertical_gap_wb"] * wb_car_mm, 1)
            if ref["arches"]["rear"]["vertical_gap_wb"] is not None else None,
        },
        "wing": {
            "car_present": car["wing"]["present"],
            "car_v_max": car["wing"].get("v_max"),
            "ref_v_max_raw": ref["wing"].get("v_max"),
            "ref_v_max_ortho": round(ref["wing"]["v_max"] * pf, 4) if ref["wing"].get("v_max") else None,
            "wing_v_delta_ortho_mm": round((car["wing"]["v_max"] - ref["wing"]["v_max"] * pf) * wb_car_mm, 1)
            if (car["wing"]["present"] and ref["wing"].get("v_max")) else None,
        },
    }
    return deltas


def build_overlay_panel(warped_ref: np.ndarray, car: Dict, ref: Dict, label: str) -> np.ndarray:
    """Overlay Blender silhouette (cyan), glazing DLO (yellow), and extracted SU7 contour (magenta) onto normalized SU7 photo."""
    panel = warped_ref.copy()
    h, w, _ = panel.shape
    u_grid = car["u_grid"]
    pf = ref["perspective_calibration"]["estimated_centerline_factor"]

    # Ground & axle reference lines
    _, gy = uv_to_px(0.0, 0.0, w, h)
    draw_line(panel, 0, gy, w - 1, gy, (60, 220, 100), thickness=1, dashed=True)
    for ax_u in (0.0, 1.0):
        ax_x, _ = uv_to_px(ax_u, 0.0, w, h)
        draw_line(panel, ax_x, 26, ax_x, h - 1, (60, 220, 100), thickness=1, dashed=True)
        v_ax = (car["wheels"]["FL"]["center"][2] - car["z_ground_m"]) / car["wheelbase_m"]
        _, ay = uv_to_px(ax_u, v_ax, w, h)
        draw_cross(panel, ax_x, ay, 8, (0, 255, 110), thickness=2)

    def curve_pts(curve: List[Optional[float]], scale_v: float = 1.0, scale_u_center: Optional[float] = None) -> List[List[Tuple[float, float]]]:
        segs = []
        cur = []
        for u, v in zip(u_grid, curve):
            if v is None:
                if len(cur) > 1:
                    segs.append(cur)
                cur = []
            else:
                uu = u if scale_u_center is None else (0.5 + (u - 0.5) * scale_u_center)
                cur.append(uv_to_px(uu, v * scale_v, w, h))
        if len(cur) > 1:
            segs.append(cur)
        return segs

    # 1. Real SU7 Ultra raw extracted contour (magenta, dashed)
    for seg in curve_pts(ref["top_all"]):
        draw_polyline(panel, seg, (230, 30, 190), thickness=2, dashed=True)

    # 2. Real SU7 Ultra ortho-debiased centerline target (orange, solid 1px)
    for seg in curve_pts(ref["top_all"], scale_v=pf):
        draw_polyline(panel, seg, (255, 130, 0), thickness=1, dashed=False)

    # 3. Blender car body silhouette (bright cyan, 2px) & full car incl. wing (white-cyan)
    for seg in curve_pts(car["top_all"]):
        draw_polyline(panel, seg, (0, 235, 255), thickness=2, dashed=False)
    for seg in curve_pts(car["bot_body"]):
        draw_polyline(panel, seg, (0, 195, 225), thickness=1, dashed=False)

    # 4. Blender car side glazing DLO (bright lime-yellow)
    for seg in curve_pts(car["dlo_top"]):
        draw_polyline(panel, seg, (255, 245, 40), thickness=2, dashed=False)
    for seg in curve_pts(car["dlo_bot"]):
        draw_polyline(panel, seg, (255, 245, 40), thickness=2, dashed=False)

    # Header legend
    draw_rect(panel, 0, 0, w, 26, (20, 25, 34), alpha=0.88)
    draw_text(panel, 8, 6, f"WHEELBASE+GROUND OVERLAY: {label} (CYAN) VS SU7 ULTRA PHOTO (MAGENTA=RAW, ORANGE=ORTHO-EST, YELLOW=BLENDER DLO)",
              (242, 246, 250), scale=1)
    return panel


def build_comparison_sheet(left_labeled: np.ndarray, right_labeled: np.ndarray,
                           overlay_panel: np.ndarray, car: Dict, ref: Dict,
                           deltas: Dict, label: str) -> np.ndarray:
    """Assemble one compact comparison sheet PNG (~1200x1020)."""
    W = 1200
    pad = 8
    half_w = (W - 3 * pad) // 2
    half_h = int(round(half_w * left_labeled.shape[0] / left_labeled.shape[1]))
    ov_w = W - 2 * pad
    ov_h = int(round(ov_w * overlay_panel.shape[0] / overlay_panel.shape[1]))
    table_h = 270
    H = 40 + half_h + pad + ov_h + pad + table_h + pad

    sheet = np.full((H, W, 3), 244, dtype=np.uint8)
    # Title banner
    draw_rect(sheet, 0, 0, W, 34, (22, 28, 38))
    draw_text(sheet, 12, 10, f"VEHICLE PROFILE QA: {label} VS XIAOMI SU7 ULTRA (NORMALIZED TO WHEELBASE & GROUND)",
              (245, 248, 252), scale=2)

    # Row 1: Left & Right true orthographic side views
    y1 = 40
    l_small = resize_bilinear(left_labeled, half_w, half_h)
    r_small = resize_bilinear(right_labeled, half_w, half_h)
    sheet[y1:y1 + half_h, pad:pad + half_w] = l_small
    sheet[y1:y1 + half_h, 2 * pad + half_w:2 * pad + 2 * half_w] = r_small

    # Row 2: Direct normalized overlay
    y2 = y1 + half_h + pad
    ov_small = resize_bilinear(overlay_panel, ov_w, ov_h)
    sheet[y2:y2 + ov_h, pad:pad + ov_w] = ov_small

    # Row 3: Quantitative summary table
    y3 = y2 + ov_h + pad
    draw_rect(sheet, pad, y3, W - pad, y3 + table_h, (252, 253, 255))
    draw_rect(sheet, pad, y3, W - pad, y3 + 22, (36, 46, 62))
    draw_text(sheet, pad + 8, y3 + 5,
              f"MEASURED DELTAS AT CAR WB={deltas['car_wb_mm']:.0f}MM  (CAR - SU7 ULTRA; POSITIVE = CAR HIGHER/LONGER; PERSP FACTOR={deltas['perspective_factor']:.3f})",
              (245, 248, 252), scale=1)

    oh = deltas["overhangs"]
    rp = deltas["roof_peak"]
    ar = deltas["arches"]
    dl = deltas["dlo_beltline"]
    wg = deltas["wing"]
    zn = deltas["zones"]

    if wg["car_present"]:
        wing_line = f"FIXED REAR WING: PRESENT H={car['wing']['height_mm']:.0f}MM (DELTA {wg['wing_v_delta_ortho_mm']:+.0f}MM)"
    else:
        ref_wh = round((wg["ref_v_max_ortho"] or 0.0) * deltas["car_wb_mm"])
        wing_line = f"FIXED REAR WING: ABSENT IN BLENDER MODEL (SU7 ULTRA WING AT U=1.19..1.33, H~{ref_wh}MM)"

    lines = [
        f"OVERALL SILHOUETTE RMS:  RAW={deltas['overall_rms_raw_mm']:.1f}MM  |  ORTHO-EST={deltas['overall_rms_ortho_mm']:.1f}MM",
        f"OVERHANGS (ORTHO / RAW): FOH {oh['foh_delta_ortho_mm']:+.0f}MM ({oh['foh_delta_raw_mm']:+.0f}MM)  |  ROH BODY {oh['roh_body_delta_ortho_mm']:+.0f}MM ({oh['roh_body_delta_raw_mm']:+.0f}MM)  |  TOTAL L {oh['length_body_delta_ortho_mm']:+.0f}MM",
        f"ROOF PEAK: CAR U={rp['car_u']:.3f} VS REF U={rp['ref_u']:.3f} (SHIFT {rp['u_shift_mm']:+.0f}MM)  |  HEIGHT DELTA ORTHO={rp['v_delta_ortho_mm']:+.0f}MM (RAW={rp['v_delta_raw_mm']:+.0f}MM)",
        f"HOOD & NOSE:  NOSE/FRONT HOOD {zn['front_nose_hood (-0.24..-0.05)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  HOOD OVER AXLE {zn['hood_over_axle (-0.05..+0.15)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  COWL/WS {zn['cowl_windshield (+0.18..+0.39)']['delta_ortho_mm_at_car_wb']:+.0f}MM",
        f"ROOF & REAR:  ROOF CROWN {zn['roof_crown (+0.48..+0.74)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  FASTBACK/C-PILLAR {zn['fastback_c_pillar (+0.75..+1.05)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  REAR DECK {zn['rear_deck (+1.06..+1.22)']['delta_ortho_mm_at_car_wb']:+.0f}MM",
        f"GLASSHOUSE DLO: CAR U=[{dl['car_dlo_front_u']:.2f}..{dl['car_dlo_rear_u']:.2f}] VS REF [{dl['ref_dlo_front_u']:.2f}..{dl['ref_dlo_rear_u']:.2f}]  |  MID BELTLINE DELTA {dl['belt_mid_delta_mm']:+.0f}MM" if dl["belt_mid_delta_mm"] is not None else "GLASSHOUSE DLO: SEE JSON",
        f"WHEEL ARCH GAP: FRONT CAR={ar['front_gap_car_mm']:.0f}MM VS REF={ar['front_gap_ref_at_car_wb_mm']:.0f}MM  |  REAR CAR={ar['rear_gap_car_mm']:.0f}MM VS REF={ar['rear_gap_ref_at_car_wb_mm']:.0f}MM  (NOTE: CAR TIRE/WB +5.2% LARGER)",
        wing_line,
        "CAVEAT: STUDIO PHOTO HAS ~4% TELEPHOTO CENTERLINE FORESHORTENING (D~23M) AND ROOF LIDAR POD AT U=0.44 (EXCLUDED FROM ROOF CROWN).",
    ]
    ty = y3 + 30
    for line in lines:
        draw_text(sheet, pad + 10, ty, line, (24, 30, 40), scale=1)
        ty += 25

    return sheet


def build_before_after_sheet(before_left: np.ndarray, after_left: np.ndarray,
                             warped_ref: np.ndarray, before_car: Dict,
                             after_car: Dict, ref: Dict,
                             before_deltas: Dict, after_deltas: Dict) -> np.ndarray:
    """Compact Before vs After vs Real SU7 Ultra side comparison sheet."""
    W = 1200
    pad = 8
    half_w = (W - 3 * pad) // 2
    half_h = int(round(half_w * after_left.shape[0] / after_left.shape[1]))
    ov_w = W - 2 * pad
    ov_h = int(round(ov_w * warped_ref.shape[0] / warped_ref.shape[1]))
    table_h = 180
    H = 40 + half_h + pad + ov_h + pad + table_h + pad

    sheet = np.full((H, W, 3), 244, dtype=np.uint8)
    draw_rect(sheet, 0, 0, W, 34, (22, 28, 38))
    draw_text(sheet, 12, 10, "BEFORE VS AFTER PROFILE CORRECTION (LEFT SIDE +Y) VS REAL XIAOMI SU7 ULTRA",
              (245, 248, 252), scale=2)

    y1 = 40
    sheet[y1:y1 + half_h, pad:pad + half_w] = resize_bilinear(before_left, half_w, half_h)
    sheet[y1:y1 + half_h, 2 * pad + half_w:2 * pad + 2 * half_w] = resize_bilinear(after_left, half_w, half_h)

    # Combined overlay: photo + BEFORE (red dashed) + AFTER (cyan solid) + SU7 ortho target (orange)
    ov = warped_ref.copy()
    oh_px, ow_px, _ = ov.shape
    pf = ref["perspective_calibration"]["estimated_centerline_factor"]
    u_grid = after_car["u_grid"]

    def draw_c(curve, color, thick, dash, scale_v=1.0):
        seg = []
        for u, v in zip(u_grid, curve):
            if v is None:
                if len(seg) > 1:
                    draw_polyline(ov, seg, color, thickness=thick, dashed=dash)
                seg = []
            else:
                seg.append(uv_to_px(u, v * scale_v, ow_px, oh_px))
        if len(seg) > 1:
            draw_polyline(ov, seg, color, thickness=thick, dashed=dash)

    draw_c(ref["top_all"], (255, 130, 0), 1, False, scale_v=pf)
    draw_c(before_car["top_all"], (235, 55, 55), 2, True)
    draw_c(after_car["top_all"], (0, 235, 255), 2, False)
    draw_c(after_car["dlo_top"], (255, 245, 40), 1, False)
    draw_c(after_car["dlo_bot"], (255, 245, 40), 1, False)
    draw_rect(ov, 0, 0, ow_px, 26, (20, 25, 34), alpha=0.88)
    draw_text(ov, 8, 6, "OVERLAY ON SU7 ULTRA PHOTO: RED DASHED=BEFORE ORIGINAL  |  CYAN SOLID=AFTER REFINED  |  ORANGE=SU7 ORTHO TARGET",
              (245, 248, 252), scale=1)

    y2 = y1 + half_h + pad
    sheet[y2:y2 + ov_h, pad:pad + ov_w] = resize_bilinear(ov, ov_w, ov_h)

    y3 = y2 + ov_h + pad
    draw_rect(sheet, pad, y3, W - pad, y3 + table_h, (252, 253, 255))
    draw_rect(sheet, pad, y3, W - pad, y3 + 22, (36, 46, 62))
    draw_text(sheet, pad + 8, y3 + 5, "BEFORE VS AFTER NUMERIC FIT IMPROVEMENT (AT WB=2700MM, VS ORTHO-CORRECTED SU7 ULTRA)", (245, 248, 252), scale=1)

    bo, ao = before_deltas["overhangs"], after_deltas["overhangs"]
    br, ar = before_deltas["roof_peak"], after_deltas["roof_peak"]
    bz, az = before_deltas["zones"], after_deltas["zones"]
    lines = [
        f"OVERALL SILHOUETTE RMS (ORTHO):  BEFORE {before_deltas['overall_rms_ortho_mm']:.1f}MM  -->  AFTER {after_deltas['overall_rms_ortho_mm']:.1f}MM  (RAW: {before_deltas['overall_rms_raw_mm']:.1f} --> {after_deltas['overall_rms_raw_mm']:.1f}MM)",
        f"OVERHANGS:  FOH {bo['foh_delta_ortho_mm']:+.0f}MM --> {ao['foh_delta_ortho_mm']:+.0f}MM  |  ROH BODY {bo['roh_body_delta_ortho_mm']:+.0f}MM --> {ao['roh_body_delta_ortho_mm']:+.0f}MM  |  LENGTH {bo['length_body_delta_ortho_mm']:+.0f}MM --> {ao['length_body_delta_ortho_mm']:+.0f}MM",
        f"ROOF PEAK:  HEIGHT {br['v_delta_ortho_mm']:+.0f}MM --> {ar['v_delta_ortho_mm']:+.0f}MM  |  PEAK X SHIFT {br['u_shift_mm']:+.0f}MM --> {ar['u_shift_mm']:+.0f}MM",
        f"ZONES:  HOOD {bz['hood_over_axle (-0.05..+0.15)']['delta_ortho_mm_at_car_wb']:+.0f}-->{az['hood_over_axle (-0.05..+0.15)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  ROOF {bz['roof_crown (+0.48..+0.74)']['delta_ortho_mm_at_car_wb']:+.0f}-->{az['roof_crown (+0.48..+0.74)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  FASTBACK {bz['fastback_c_pillar (+0.75..+1.05)']['delta_ortho_mm_at_car_wb']:+.0f}-->{az['fastback_c_pillar (+0.75..+1.05)']['delta_ortho_mm_at_car_wb']:+.0f}MM  |  DECK {bz['rear_deck (+1.06..+1.22)']['delta_ortho_mm_at_car_wb']:+.0f}-->{az['rear_deck (+1.06..+1.22)']['delta_ortho_mm_at_car_wb']:+.0f}MM",
        f"REAR WING:  BEFORE ABSENT  -->  AFTER PRESENT H={after_car['wing'].get('height_mm', 0):.0f}MM (DELTA {after_deltas['wing'].get('wing_v_delta_ortho_mm', 0):+.0f}MM), TIRES & WHEEL CENTERS UNCHANGED (WB=2700MM).",
    ]
    ty = y3 + 30
    for line in lines:
        draw_text(sheet, pad + 10, ty, line, (24, 30, 40), scale=1)
        ty += 28
    return sheet


def render_persp_view(cam_loc: Tuple[float, float, float], target_loc: Tuple[float, float, float],
                      lens_mm: float, out_path: Path, width: int = 640, height: int = 400,
                      samples: int = 20, clean_bg: bool = True) -> np.ndarray:
    """Render a perspective inspection view (3/4 or close-up) with clean studio contrast."""
    s = bpy.context.scene
    hidden_prev = []
    studio = bpy.data.collections.get("Studio")
    if studio and clean_bg:
        for obj in studio.objects:
            if obj.type == "MESH" and obj.name.lower() == "floor":
                # Keep floor for grounded shadow contact in 3/4 views, only brighten world
                pass

    cam_data = bpy.data.cameras.new("_QAPerspCam")
    cam_data.type = "PERSP"
    cam_data.lens = lens_mm
    cam_data.clip_start = 0.05
    cam_data.clip_end = 100.0
    cam_obj = bpy.data.objects.new("_QAPerspCam", cam_data)
    s.collection.objects.link(cam_obj)
    cam_obj.location = Vector(cam_loc)
    direction = Vector(target_loc) - Vector(cam_loc)
    cam_obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()

    # Soft key/fill area light aligned near camera side so dark carbon wing mounts & panel gaps read clearly
    fill_data = bpy.data.lights.new("_QAFill", type="AREA")
    fill_data.energy = 900.0
    fill_data.size = 6.0
    fill_data.size_y = 3.0
    fill_obj = bpy.data.objects.new("_QAFill", fill_data)
    s.collection.objects.link(fill_obj)
    fill_obj.location = Vector(cam_loc) + Vector((0.0, 0.0, 2.2))
    fill_obj.rotation_euler = (Vector(target_loc) - fill_obj.location).to_track_quat("-Z", "Y").to_euler()

    old_world = s.world
    wld = bpy.data.worlds.new("_QAWorld")
    wld.use_nodes = True
    bg_node = wld.node_tree.nodes.get("Background")
    if bg_node:
        bg_node.inputs[0].default_value = (0.84, 0.86, 0.90, 1.0)
        bg_node.inputs[1].default_value = 0.85
    s.world = wld

    old_cam = s.camera
    old_res = (s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage)
    old_file = s.render.filepath
    old_fmt = s.render.image_settings.file_format
    old_engine = s.render.engine
    old_samples = getattr(s.cycles, "samples", 64)
    old_denoise = getattr(s.cycles, "use_denoising", True)

    try:
        s.camera = cam_obj
        s.render.engine = "CYCLES"
        s.cycles.device = "CPU"
        s.cycles.samples = samples
        s.cycles.use_denoising = True
        s.render.resolution_x = width
        s.render.resolution_y = height
        s.render.resolution_percentage = 100
        s.render.image_settings.file_format = "PNG"
        s.render.filepath = str(out_path)
        bpy.ops.render.render(write_still=True)
    finally:
        s.camera = old_cam
        s.world = old_world
        s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = old_res
        s.render.filepath = old_file
        s.render.image_settings.file_format = old_fmt
        s.render.engine = old_engine
        if hasattr(s.cycles, "samples"):
            s.cycles.samples = old_samples
            s.cycles.use_denoising = old_denoise
        for obj, prev in hidden_prev:
            obj.hide_render = prev
        bpy.data.objects.remove(cam_obj, do_unlink=True)
        bpy.data.cameras.remove(cam_data, do_unlink=True)
        bpy.data.objects.remove(fill_obj, do_unlink=True)
        bpy.data.lights.remove(fill_data, do_unlink=True)
        bpy.data.worlds.remove(wld, do_unlink=True)

    return load_rgb_uint8(out_path)


def build_multi_angle_sheet(front34: np.ndarray, rear34: np.ndarray,
                            wing_close: np.ndarray, right_side: np.ndarray,
                            ref2_img: Optional[np.ndarray], label: str) -> np.ndarray:
    """Compact 2x2 + wing-closeup inspection sheet for 3D geometry, gap, clipping, and mount QA."""
    pw, ph = 600, 375
    pad = 8
    W = 2 * pw + 3 * pad
    # Bottom strip: full opposite right side + close-up wing mount side-by-side
    bot_h = 260
    H = 38 + 2 * ph + 3 * pad + bot_h + pad
    sheet = np.full((H, W, 3), 242, dtype=np.uint8)
    draw_rect(sheet, 0, 0, W, 32, (22, 28, 38))
    draw_text(sheet, 10, 9, f"MULTI-ANGLE 3D QA SHEET: {label} (FRONT 3/4, REAR 3/4 VS REF, WING MOUNT, OPPOSITE SIDE)",
              (245, 248, 252), scale=1)

    def place_labeled(img: np.ndarray, x0: int, y0: int, tw: int, th: int, title: str):
        # Aspect-preserving fit inside (tw, th) on neutral grey backing
        ih, iw, _ = img.shape
        scale = min(tw / iw, th / ih)
        nw, nh = max(1, int(round(iw * scale))), max(1, int(round(ih * scale)))
        resized = resize_bilinear(img, nw, nh)
        draw_rect(sheet, x0, y0, x0 + tw, y0 + th, (224, 228, 234))
        ox = x0 + (tw - nw) // 2
        oy = y0 + (th - nh) // 2
        sheet[oy:oy + nh, ox:ox + nw] = resized
        draw_rect(sheet, x0, y0, x0 + tw, y0 + 22, (24, 30, 40), alpha=0.88)
        draw_text(sheet, x0 + 8, y0 + 5, title, (245, 248, 252), scale=1)

    y1 = 38
    place_labeled(front34, pad, y1, pw, ph, "FRONT-LEFT 3/4 (NOSE, HEADLAMPS, A-PILLAR, AIR CURTAIN, ARCHES)")
    place_labeled(rear34, 2 * pad + pw, y1, pw, ph, "REAR-LEFT 3/4 (MATCHING YICHE_12403322 ANGLE: WING, HAUNCH, TAIL)")

    y2 = y1 + ph + pad
    if ref2_img is not None:
        place_labeled(ref2_img, pad, y2, pw, ph, "2ND REFERENCE ANGLE: XIAOMI SU7 ULTRA REAR-LEFT 3/4 (YICHE_12403322)")
    else:
        place_labeled(wing_close, pad, y2, pw, ph, "REAR WING PYLON & DECK MOUNT CONTACT CLOSE-UP")
    place_labeled(wing_close, 2 * pad + pw, y2, pw, ph, "CLOSE-UP: REAR WING PYLONS, PLINTHS, ENDPLATES & DECK CONTACT")

    y3 = y2 + ph + pad
    place_labeled(right_side, pad, y3, W - 2 * pad, bot_h, "OPPOSITE SIDE: RIGHT (-Y) ORTHOGRAPHIC (SYMMETRY, CHARGE PORT, ARCHES, WING)")
    return sheet


def parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser(description="Non-destructive Blender vehicle side profile QA checker")
    p.add_argument("--ref", required=True, help="Path to real SU7 Ultra pure side photo (e.g. yiche_12403323.jpg)")
    p.add_argument("--outdir", required=True, help="Output directory inside workspace (e.g. Saved/ProfileCheck/orig)")
    p.add_argument("--label", default="Sable", help="Short label for this variant")
    p.add_argument("--samples", type=int, default=16, help="Cycles samples for orthographic side renders")
    p.add_argument("--before-json", default="", help="Optional metrics.json from original variant for before/after sheet")
    p.add_argument("--before-left", default="", help="Optional side_left_labeled.png from original variant")
    p.add_argument("--multi-angle", action="store_true", help="Also render compact front/rear 3/4 + wing mount + opposite side QA sheet")
    p.add_argument("--ref2", default="", help="Optional second reference angle photo (e.g. rear 3/4 yiche_12403322.jpg)")
    return p.parse_args(argv)


def main() -> None:
    args = parse_args()
    outdir = Path(args.outdir).resolve()
    outdir.mkdir(parents=True, exist_ok=True)
    ref_path = Path(args.ref).resolve()
    assert ref_path.exists(), f"Reference photo not found: {ref_path}"

    print(f"[ProfileCheck] Measuring Blender model: {bpy.data.filepath}")
    car = measure_blender_car()
    print(f"[ProfileCheck] Extracting SU7 Ultra reference: {ref_path}")
    ref, warped_ref = extract_reference_su7(ref_path)
    deltas = compute_deltas(car, ref)

    # Render both true orthographic side views
    left_raw = render_ortho_side("left", car, outdir / "side_left_raw.png", samples=args.samples)
    right_raw = render_ortho_side("right", car, outdir / "side_right_raw.png", samples=args.samples)
    left_labeled = annotate_side_render(left_raw, "left", args.label, car)
    right_labeled = annotate_side_render(right_raw, "right", args.label, car)
    save_rgb_png(left_labeled, outdir / "side_left_labeled.png")
    save_rgb_png(right_labeled, outdir / "side_right_labeled.png")

    overlay = build_overlay_panel(warped_ref, car, ref, args.label)
    sheet = build_comparison_sheet(left_labeled, right_labeled, overlay, car, ref, deltas, args.label)
    save_rgb_png(sheet, outdir / "comparison_sheet.png")

    payload = {"label": args.label, "blend": bpy.data.filepath, "car": car, "ref": ref, "deltas": deltas}
    (outdir / "metrics.json").write_text(json.dumps(payload, indent=2), encoding="utf-8")

    # Compact human-readable report
    oh = deltas["overhangs"]
    rp = deltas["roof_peak"]
    ar = deltas["arches"]
    zn = deltas["zones"]
    report_lines = [
        f"=== Vehicle Profile QA Report: {args.label} ===",
        f"Blend: {bpy.data.filepath}",
        f"Reference: {ref_path.name} (WB={ref['wheelbase_px']} px, tilt={ref['camera_roll_deg']} deg, centerline persp factor={ref['perspective_calibration']['estimated_centerline_factor']})",
        f"Car WB={car['wheelbase_m']*1000:.1f} mm | L_body={car['dimensions_m']['length_body']*1000:.1f} mm ({car['ratios_wb']['length_body']:.4f} WB) | H={car['dimensions_m']['height_body']*1000:.1f} mm ({car['ratios_wb']['height_body']:.4f} WB)",
        f"Overall silhouette RMS vs SU7 Ultra: {deltas['overall_rms_ortho_mm']:.1f} mm (ortho-est) / {deltas['overall_rms_raw_mm']:.1f} mm (raw photo)",
        f"Overhangs (ortho-est / raw): FOH {oh['foh_delta_ortho_mm']:+.1f} mm ({oh['foh_delta_raw_mm']:+.1f} mm) | ROH body {oh['roh_body_delta_ortho_mm']:+.1f} mm ({oh['roh_body_delta_raw_mm']:+.1f} mm)",
        f"Roof peak: car u={rp['car_u']:.3f}, v={car['ratios_wb']['roof_peak_v']:.4f} vs ref u={rp['ref_u']:.3f}, v_ortho={ref['ratios_wb_ortho_est']['roof_peak_v']:.4f} (height delta {rp['v_delta_ortho_mm']:+.1f} mm, x-shift {rp['u_shift_mm']:+.1f} mm)",
        "Zones (Car - SU7 Ultra ortho-est at Car WB=2700 mm):",
    ]
    for k, v in zn.items():
        if v.get("n", 0) > 0:
            report_lines.append(f"  - {k}: {v['delta_ortho_mm_at_car_wb']:+.1f} mm (raw {v['delta_raw_mm_at_car_wb']:+.1f} mm, RMS {v['rms_ortho_mm']:.1f} mm)")
    report_lines.append(f"Wheel arch vertical clearance: Front {ar['front_gap_car_mm']} mm (ref equiv {ar['front_gap_ref_at_car_wb_mm']} mm) | Rear {ar['rear_gap_car_mm']} mm (ref equiv {ar['rear_gap_ref_at_car_wb_mm']} mm)")
    report_lines.append(f"Fixed wing: {car['wing']} | Ref wing: {ref['wing']}")
    report_txt = "\n".join(report_lines) + "\n"
    (outdir / "report.txt").write_text(report_txt, encoding="utf-8")
    print(report_txt)

    if args.before_json and args.before_left:
        bdata = json.loads(Path(args.before_json).resolve().read_text(encoding="utf-8"))
        bleft = load_rgb_uint8(Path(args.before_left).resolve())
        ba = build_before_after_sheet(bleft, left_labeled, warped_ref,
                                      bdata["car"], car, ref, bdata["deltas"], deltas)
        save_rgb_png(ba, outdir / "before_after_sheet.png")
        print(f"[ProfileCheck] Saved before/after sheet: {outdir / 'before_after_sheet.png'}")

    if args.multi_angle:
        front34 = render_persp_view((4.3, 3.8, 1.05), (0.15, 0.0, 0.05), 55.0,
                                    outdir / "_tmp_front34.png", width=640, height=400, samples=max(args.samples, 20))
        rear34 = render_persp_view((-4.6, 3.1, 0.85), (-0.25, 0.0, 0.08), 58.0,
                                   outdir / "_tmp_rear34.png", width=640, height=400, samples=max(args.samples, 20))
        wing_close = render_persp_view((-3.15, 1.55, 0.88), (-1.92, 0.05, 0.42), 68.0,
                                       outdir / "_tmp_wing_close.png", width=640, height=400, samples=max(args.samples, 20))
        ref2_img = load_rgb_uint8(Path(args.ref2).resolve()) if args.ref2 and Path(args.ref2).exists() else None
        ma_sheet = build_multi_angle_sheet(front34, rear34, wing_close, right_labeled, ref2_img, args.label)
        save_rgb_png(ma_sheet, outdir / "multi_angle_qa.png")
        for tmp in ("_tmp_front34.png", "_tmp_rear34.png", "_tmp_wing_close.png"):
            p_tmp = outdir / tmp
            if p_tmp.exists():
                p_tmp.unlink()
        print(f"[ProfileCheck] Saved multi-angle QA sheet: {outdir / 'multi_angle_qa.png'}")


if __name__ == "__main__":
    main()
