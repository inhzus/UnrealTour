"""Repeatable non-destructive script to apply measured SU7 Ultra silhouette
corrections to an isolated copy of Sable.blend in this workspace.

Keeps 04 Wheel *, 05 Brake *, Studio, and all materials untouched (tires and
wheel centers remain bit-for-bit fixed), rebuilds 01 Body and glazing,
02 Optics and valances, 03 Cabin, and 06 Detail with C2-smooth spline stations
fitted to the measured Xiaomi SU7 Ultra side profile, preserves flush panel
alignment and custom-normal seam blending between body and glass, and adds a
sculpted twin-pylon raised carbon fixed rear wing.

Usage:
  blender -b Saved/ProfileCheck/Sable_orig_snapshot.blend \
      --python Tools/Vehicle/RefineSableProfile.py -- \
      --out Saved/ProfileCheck/Sable_refined.blend \
      [--export-glb Saved/ProfileCheck/Sable_refined.glb] \
      [--export-fbx Saved/ProfileCheck/Sable_refined.fbx] \
      [--render-hero Saved/ProfileCheck/Sable_refined_hero.png]
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from functools import lru_cache
from math import cos, exp, pi, sin, sqrt, tau
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Vector


def parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser(description="Apply measured SU7 Ultra silhouette corrections to isolated Sable copy")
    p.add_argument("--out", required=True, help="Output .blend path inside workspace")
    p.add_argument("--export-glb", default="", help="Optional .glb preview export path")
    p.add_argument("--export-fbx", default="", help="Optional .fbx preview export path")
    p.add_argument("--render-hero", default="", help="Optional Hero camera render preview path")
    p.add_argument("--hero-samples", type=int, default=24, help="Cycles samples for optional hero preview")
    return p.parse_args(argv)


def rebuild_sable_refined() -> None:
    scene = bpy.context.scene
    # Verify wheel & brake collections exist so we preserve them verbatim
    for corner in ("FL", "FR", "RL", "RR"):
        assert f"04  Wheel {corner}" in bpy.data.collections, f"Missing 04  Wheel {corner}"
        assert f"05  Brake {corner}" in bpy.data.collections, f"Missing 05  Brake {corner}"

    # Remove ONLY body/optics/cabin/detail collections; NEVER touch 04 Wheel *, 05 Brake *, Studio, or materials
    for c in list(bpy.data.collections):
        if c.name.startswith(("01", "02", "03", "06")):
            for o in list(c.objects):
                bpy.data.objects.remove(o, do_unlink=True)
            bpy.data.collections.remove(c)
    bpy.context.preferences.filepaths.save_version = 0

    def collection(name: str):
        c = bpy.data.collections.new(name)
        scene.collection.children.link(c)
        return c

    skin = collection("01  Body and glazing")
    lights = collection("02  Optics and valances")
    cabin = collection("03  Cabin")
    trim = collection("06  Detail")
    group = skin

    def mesh(name, mat, points, faces, smooth=True, bevel=0):
        m = bpy.data.meshes.new(name)
        m.from_pydata(np.asarray(points) * 0.01, [], faces, shade_flat=not smooth)
        if isinstance(mat, str):
            m.materials.append(bpy.data.materials[mat])
        else:
            slots = list(dict.fromkeys(mat))
            for slot in slots:
                m.materials.append(bpy.data.materials[slot])
            m.polygons.foreach_set("material_index", np.array([slots.index(i) for i in mat], "i"))
        m.update()
        o = bpy.data.objects.new(name, m)
        group.objects.link(o)
        if bevel:
            mod = o.modifiers.new("Radius", "BEVEL")
            mod.width = bevel * 0.01
            mod.segments = 3
            mod.harden_normals = True
        return o

    def grid(name, mat, us, vs, fn, outside, smooth=True, closed=False):
        pts = [Vector(fn(u, v)) for u in us for v in vs]
        n = len(vs)
        faces, slots = [], []
        for i in range(len(us) - 1):
            for j in range(n if closed else n - 1):
                a = i * n + j
                b = i * n + (j + 1) % n
                faces.append((a, a + n, b + n, b))
                if callable(mat):
                    slots.append(mat((us[i] + us[i + 1]) / 2, (vs[j] + vs[j + 1]) / 2))
        a, b, c, d = faces[len(faces) // 2]
        if (pts[b] - pts[a]).cross(pts[d] - pts[a]).dot(Vector(outside)) < 0:
            faces = [f[::-1] for f in faces]
        return mesh(name, slots or mat, pts, faces, smooth)

    def seq(a, b, n):
        return np.linspace(a, b, n + 1).tolist()

    def oval(name, mat, center, radii, n=20):
        x, y, z = center
        a, b, c = radii
        return grid(
            name, mat, seq(-1.557, 1.557, n // 2), seq(-pi, pi, n)[:-1],
            lambda t, u: (x + a * cos(t) * cos(u), y + b * cos(t) * sin(u), z + c * sin(t)),
            (1, 0, 0), closed=True,
        )

    def box(name, mat, center, dims, r):
        p = [
            Vector(center) + Vector((a * dims[0], b * dims[1], d * dims[2]))
            for d in (-1, 1)
            for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        ]
        mesh(
            name, mat, p,
            [(3, 2, 1, 0), (4, 5, 6, 7)] + [(j, (j + 1) % 4, (j + 1) % 4 + 4, j + 4) for j in range(4)],
            False, r,
        )

    def line(name, mat, pts, r, n=6):
        pts = list(map(Vector, pts))
        verts, faces = [], []
        for i, p in enumerate(pts):
            axis = (pts[min(i + 1, len(pts) - 1)] - pts[max(0, i - 1)]).normalized()
            if not i:
                a = axis.orthogonal().normalized()
            b = axis.cross(a).normalized()
            a = b.cross(axis)
            for j in range(n):
                verts.append(p + r * (a * cos(tau * j / n) + b * sin(tau * j / n)))
                if i:
                    k, l = i * n + j, i * n + (j + 1) % n
                    faces.append((k - n, l - n, l, k))
        mesh(name, mat, verts, faces)

    # C2 natural cubic spline through longitudinal styling stations
    def spline(rows):
        x, y = np.array(rows, float)[:, 0], np.array(rows, float)[:, 1:]
        h = np.diff(x)
        slopes = np.diff(y, axis=0) / h[:, None]
        a = np.diag(2 * (h[1:] + h[:-1]))
        a += np.diag(h[1:-1], 1) + np.diag(h[1:-1], -1)
        m = np.pad(np.linalg.solve(a, 6 * np.diff(slopes, axis=0)), ((1, 1), (0, 0)))

        def sample(v):
            v = max(float(x[0]), min(float(x[-1]), float(v)))
            i = max(0, min(len(h) - 1, int(np.searchsorted(x, v)) - 1))
            t = (v - x[i]) / h[i]
            s = 1.0 - t
            return y[i] * s + y[i + 1] * t + h[i] ** 2 / 6 * ((s ** 3 - s) * m[i] + (t ** 3 - t) * m[i + 1])

        return sample

    # =========================================================================
    # Measured Xiaomi SU7 Ultra stations (chassis cm, WB=270 cm, axles=-130/+140,
    # ground=-50 cm). Derived directly from ortho-debiased yiche_12403323.jpg.
    # Columns: x, crown, belt, shoulder, width, upper_rail_y, lower_rail_y
    # =========================================================================
    X_REAR = -218.0   # Rear overhang ~90.5 cm (0.335 WB) with bumper roll
    X_FRONT = 222.5   # Front overhang ~85.0 cm (0.315 WB) with bumper roll
    Z_ROCKER = -35.8  # Rocker line (lower return drops to -38.8 cm -> 112 mm clearance)
    ARCH_R = 37.6     # Concentric arch radius over fixed 34.0 cm tires (~32 mm gap)

    station = spline([
        (-218.0, 31.5, 31.2, 30.2, 93.5, 52.0, 74.0),
        (-213.0, 39.2, 38.0, 37.2, 95.0, 52.5, 74.5),
        (-202.0, 42.2, 40.0, 40.2, 96.5, 53.0, 75.5),
        (-184.0, 45.8, 41.0, 42.8, 98.5, 54.0, 76.5),
        (-160.0, 54.8, 41.6, 44.2, 100.0, 55.0, 78.0),
        (-135.0, 66.6, 42.0, 44.5, 100.5, 56.0, 79.5),
        (-108.0, 75.8, 41.4, 42.5, 99.0, 57.5, 81.0),
        (-80.0,  81.5, 40.0, 40.6, 97.2, 58.8, 82.0),
        (-52.0,  84.9, 38.5, 38.8, 96.0, 59.5, 82.5),
        (-24.0,  85.8, 37.5, 37.8, 95.5, 59.8, 82.5),
        (4.0,    84.4, 36.8, 37.0, 95.5, 59.5, 82.5),
        (28.0,   75.2, 36.0, 36.4, 96.0, 59.0, 81.5),
        (52.0,   60.4, 35.2, 35.8, 97.0, 58.5, 79.5),
        (76.0,   45.8, 34.4, 35.4, 98.2, 57.5, 77.5),
        (98.0,   38.2, 32.8, 35.2, 99.2, 56.5, 75.5),
        (120.0,  35.6, 31.2, 35.2, 100.0, 55.5, 74.0),
        (144.0,  34.0, 29.2, 34.6, 100.0, 54.8, 73.0),
        (168.0,  27.4, 24.5, 29.8, 98.8, 54.0, 72.0),
        (190.0,  18.0, 17.8, 21.8, 97.2, 53.2, 71.2),
        (206.0,   9.8, 11.2, 13.8, 95.6, 52.6, 70.6),
        (217.5,   2.0,  4.4,  6.2, 94.4, 52.2, 70.2),
        (222.5,  -5.5, -3.2, -2.0, 93.4, 52.0, 70.0),
    ])

    def ease(v):
        t = max(0.0, min(1.0, v))
        return t * t * (3.0 - 2.0 * t)

    @lru_cache(None)
    def rails(x):
        h, b, f, w, u, l = station(x)
        h -= 4.4 * ease((h - 44.0) / 35.0)
        u += 3.6 * ease((h - 43.0) / 28.0)
        d = h - b
        return [
            (0.0, h),
            (u * 0.34, h - 0.38),
            (u * 0.68, h - 1.65),
            (u * 0.91, h - 2.85),
            (u, h - 2.85 - 0.045 * d),
            (u + 4.0, b + 0.80 * d - 1.6),
            (l - 6.0, b + 0.38 * d),
            (l, b + 0.012 * d),
            (l + 1.0, b - 0.65),
            (w - 10.0, f + 1.2),
            (w - 4.0, f),
            (w - 0.4, f - 3.2),
            (w, f - 7.8),
            (w, f - 15.5),
        ]

    @lru_cache(None)
    def center(x):
        return station(x)[0]

    @lru_cache(None)
    def station_width(x):
        return station(x)[3]

    def hull_height(x, r):
        return center(x) + (4.2 * r * r if x > 0 else -1.6 * r * r) - 4.8 * (r ** 19)

    def top(x, t):
        j = int(abs(t))
        a = abs(t) - j
        q = 1.0 - a
        coeff = (q ** 3, 4 - 6 * a * a + 3 * a ** 3, 4 - 6 * q * q + 3 * q ** 3, a ** 3)
        y = z = 0.0
        rl = rails(x)
        for k, wt in enumerate(coeff):
            i = j + k - 1
            v, h = rl[abs(i)]
            y += wt * (v if i >= 0 else -v) / 6.0
            z += wt * h / 6.0
        r = y / station_width(x)
        # Smooth plan-view taper toward nose (+222.5) and tail (-218)
        if x > 0:
            end_f = ease((x - 166.0) / (X_FRONT - 166.0))
            hull_f = ease((x - 174.0) / (X_FRONT - 174.0))
            dx = -end_f * (8.5 * r * r + 15.0 * (r ** 9))
        else:
            end_f = ease((-x - 162.0) / (-X_REAR - 162.0))
            hull_f = ease((-x - 170.0) / (-X_REAR - 170.0))
            dx = end_f * (8.0 * r * r + 14.5 * (r ** 9))
        z += hull_f * (hull_height(x, r) - z)
        return Vector((x + dx, y if t >= 0 else -y, z))

    axles = [-130.0, 140.0]
    arches = [a - ARCH_R * cos(t) for a in axles for t in seq(0, pi, 38)]
    base_xs = [
        -218, -217, -215.5, -213.5, -211, -208, -204, -200, -195, -190, -184, -178, -172,
        -166, -162, -158, -154, -150, -146, -142, -138, -134, -130, -126, -122, -118, -116,
        -114, -112, -110, -108, -106, -104, -102, -100, -98, -96, -94, -92, -90, -88, -86,
        -84, -82, -80, -78, -75, -72, -67, -62, -57, -52, -47,
        -42, -37, -32, -27, -22, -18, -14, -10, -5, 0, 5, 10, 15, 20, 25, 30, 35, 40, 45,
        50, 55, 60, 64, 68, 72, 76, 80, 84, 88, 92, 96, 100, 104, 108, 112, 116, 120, 125,
        130, 136, 142, 148, 155, 162, 169, 176, 182, 188, 194, 199, 204, 209, 213, 216.5,
        219.5, 221.2, 222.5,
    ]
    xs = sorted(set([round(x, 4) for x in arches] + [float(x) for x in base_xs]))
    ts = (
        seq(0, 3, 6)
        + [3.36, 3.6, 3.78, 3.96, 4.15, 4.36, 4.56, 4.76, 4.91, 5.1, 5.45, 5.8, 6.15,
           6.5, 6.8, 6.96, 7.12, 7.32, 7.52, 7.8, 8.1, 8.45, 8.8, 9.15, 9.5, 9.8, 10.1, 10.4, 10.7, 11.0]
    )

    # Glazing & blackout mask aligned to SU7 Ultra DLO (side window u=0.267..0.948 -> x=-116..+68)
    def finish(x, t):
        t = abs(t)
        # Canopy: windshield (+84..+14), panoramic glass roof (+14..-92), rear fastback glass (-92..-158)
        if -158.0 < x < 84.0 and t < 3.96:
            if t > 3.78 or x < -150.0 or x > 76.0 or (12.0 < x < 17.0) or (-94.0 < x < -89.0):
                return "Smoked"
            return "Smoked" if -89.0 < x < 12.0 else "Glass"
        # Side daylight opening (DLO): clean coupe teardrop tapering cleanly at C-pillar (-116)
        if -116.0 < x < 68.0 and 4.76 < t < 7.12:
            # Taper the rear quarter window tip smoothly toward beltline (Hofmeister/SU7 teardrop)
            rear_taper = ease((-x - 78.0) / 38.0)
            t_min_eff = 4.76 + 1.45 * (rear_taper ** 1.6)
            t_max_eff = 7.12 - 0.35 * (rear_taper ** 1.6)
            if t < t_min_eff or t > t_max_eff:
                return "Paint"
            if (
                t < t_min_eff + 0.16
                or t > t_max_eff - 0.16
                or x < -112.0
                or x > 64.0
                or (-18.0 < x < -10.0)   # B-pillar blackout
                or (-90.0 < x < -86.0)   # Rear quarter divider
            ):
                return "Smoked"
            return "Glass"
        return "Paint"

    grid("Fastback | canopy and shoulders", finish, xs, [-t for t in ts[:0:-1]] + ts, top, (0, 0, 1))

    # Flanks & rolled wheel arches around fixed wheel centers
    def flank(x, z, s):
        p = top(x, 11.0)
        d = p.z - z
        flare = max(exp(-((x - a) / 46.0) ** 2) for a in axles)
        scallop = (1.0 - flare) * (3.6 * exp(-((d - 30.0) / 15.0) ** 2) + 1.05 * exp(-((d - 10.5) / 3.2) ** 2))
        tuck = 5.4 * ease((-z - 16.0) / 20.0)
        return Vector((p.x, s * (p.y + 0.62 * (1.0 - exp(-max(d, 0.0) / 6.0)) - scallop - tuck), z))

    def lip(x):
        delta = min(abs(x - a) for a in axles)
        return -16.0 + sqrt(max(0.0, ARCH_R ** 2 - delta ** 2)) if delta <= ARCH_R else Z_ROCKER

    def band(x, v, s):
        h = top(x, 11.0).z
        return flank(x, h + (lip(x) - h) * v, s)

    a_r0, a_r1 = round(-130.0 - ARCH_R, 4), round(-130.0 + ARCH_R, 4)
    a_f0, a_f1 = round(140.0 - ARCH_R, 4), round(140.0 + ARCH_R, 4)

    for s in (-1, 1):
        out = (0, s, 0)
        sectors = [(X_REAR, a_r0), (a_r0, a_r1), (a_r1, a_f0), (a_f0, a_f1), (a_f1, X_FRONT)]
        for a, b in sectors:
            sector = [x for x in xs if a - 1e-3 <= x <= b + 1e-3]
            is_arch = abs((b - a) - 2.0 * ARCH_R) < 0.05

            def patch(x, v, _is_arch=is_arch):
                if not _is_arch:
                    h = top(x, 11.0).z
                    return flank(x, h + (Z_ROCKER - h) * v, s)
                return band(x, v, s)

            grid("Pressed flank", "Paint", sector, seq(0, 1, 20 if not is_arch else 8), patch, out)
            if not is_arch:
                # SU7 Ultra black carbon side sill skirt
                grid(
                    "Rocker", "Carbon", sector, [0, 1, 2, 3],
                    lambda x, j: flank(x, Z_ROCKER, s) + Vector((0, s * [0.0, 1.4, 0.9, -6.0][j], [0.0, -0.8, -2.6, -3.2][j])),
                    out,
                )

        for a in axles:
            def archpoint(u, v, _a=a):
                d, y = [(1.65, 0.0), (0.85, 0.72), (0.0, 0.75), (-0.35, -0.15), (-0.35, -3.0), (-0.35, -32.0)][v]
                theta = min(pi, max(0.0, u))
                x = _a - (ARCH_R + d) * cos(theta)
                z = -16.0 + (ARCH_R + d) * sin(theta) - abs(u - theta) * (abs(Z_ROCKER) - 16.0)
                return flank(x, z, s) + Vector((0, y * s, 0))

            grid(
                "Rolled arch", lambda u, v: "Paint" if v < 3 else "Inlet",
                [-1.0, -0.75, -0.5, -0.25] + seq(0, pi, 38) + [pi + 0.25, pi + 0.5, pi + 0.75, pi + 1.0],
                list(range(6)), archpoint, out,
            )
            grid(
                "Wheel house", "Inlet", seq(0, pi, 30), [0, 1],
                lambda t, v, _a=a: (_a - (ARCH_R + 0.5) * cos(t), s * 62.0, Z_ROCKER + v * ((abs(Z_ROCKER) - 16.0) + (ARCH_R + 0.5) * sin(t))),
                out,
            )

    box("Flat floor", "Inlet", (2.0, 0.0, Z_ROCKER + 1.0), (192.0, 61.0, 1.8), 1.0)

    # =========================================================================
    # 02 Optics, bumpers, valances, aero splitter, diffuser
    # =========================================================================
    group = lights

    def end(t, z, side, d=0.0):
        x = X_FRONT if side > 0 else X_REAR
        p = top(x, t)
        r = abs(p.y) / station_width(x)
        y = p.y
        v = ease((r - 0.86) / 0.137)
        drop = max(0.0, p.z - z)
        roll = 2.4 * (1.0 - exp(-drop / 4.0)) - 3.4 * ease((-z - 12.0) / 24.0)
        roll += 1.6 * exp(-((z + 18.0) / 6.0) ** 2) if side == 1 else 1.0 * exp(-((z + 18.0) / 6.0) ** 2)
        return Vector((
            p.x + side * ((1.0 - v) * roll + d),
            y + (1.0 if y > 0 else -1.0) * v * (abs(flank(x, z, 1).y) - top(x, 11.0).y),
            z,
        ))

    for side in (-1, 1):
        x = X_FRONT if side > 0 else X_REAR
        face_ts = [-t for t in ts[:0:-1]] + ts
        grid(
            "Bumper", "Paint", face_ts, seq(0, 1, 19),
            lambda t, v, _x=x, _side=side: end(t, top(_x, t).z * (1.0 - v) + Z_ROCKER * v, _side),
            (side, 0, 0),
        )
        # Front carbon splitter extends slightly forward (+3.0 cm) for SU7 Ultra chin aero
        chin_ext = 3.2 if side > 0 else 1.8
        grid(
            "Lower return", "Carbon", face_ts, [0, 1, 2, 3],
            lambda t, j, _side=side, _ext=chin_ext: end(t, Z_ROCKER, _side) + Vector((
                _side * [0.0, _ext, _ext * 0.5, -5.5][j],
                [0.0, 1.4, 0.9, -5.5][j] * (abs(t / 11.0) ** 8) * (1.0 if t > 0 else -1.0),
                [0.0, -0.8, -2.6, -3.2][j],
            )),
            (side, 0, 0),
        )

    def strip(name, mat, side, start, stop, bottom, height, depth, n=48):
        grid(
            name, mat, seq(start, stop, n), [0.0, 0.25, 0.75, 1.0],
            lambda t, v: end(t, bottom(t) + height(t) * v, side, depth + 0.18 * sin(pi * v)),
            (side, 0, 0),
        )

    def arc(t):
        return 13.0 + 2.6 * (t / 8.0) ** 2 + 2.1 * (t / 8.0) ** 6

    def span(t):
        return sqrt(max(0.001, 1.0 - (t / 8.65) ** 10))

    strip("Black crystal surround", "Smoked", -1, -8.65, 8.65, lambda t: arc(t) - 4.4 * span(t), lambda t: 10.2 * span(t), 0.56, 100)
    strip("Garnet lens", "TailLens", -1, -8.44, 8.44, lambda t: arc(t) - 3.2 * span(t), lambda t: 8.1 * span(t), 0.97, 100)
    strip("Horizon | running light", "Red", -1, -8.25, 8.25, lambda t: arc(t) + 3.25 * span(t), lambda t: 1.08 + abs(t / 8.0) ** 4 * 0.48, 1.42, 116)
    strip("Lower ribbon", "Red", -1, -8.25, 8.25, lambda t: arc(t) - (1.65 + 1.05 * (t / 8.0) ** 2) * span(t), lambda t: 0.52 + 0.36 * (t / 8.0) ** 2, 1.42, 116)
    for s in (-1, 1):
        for i in range(29):
            t_i = 2.7 + i * 0.181
            grid(
                "Prismatic stop element", "Red" if i % 3 == 0 else "TailLens", seq(0, 1, 3), [0, 1],
                lambda u, v, _s=s, _t=t_i: end(_s * (_t + 0.072 * v + 0.12 * u), arc(_t) - 1.0 + u * 3.7, -1, 1.5 + 0.25 * v),
                (-1, 0, 0),
            )
        line("Lamp return", "Red", [end(s * (8.19 + 0.2 * sin(pi * v)), arc(8.2) + 2.55 - 4.1 * v, -1, 1.69) for v in seq(0, 1, 9)], 0.50)
        strip("Rear air curtain", "Smoked", -1, s * 5.7, s * 9.65, lambda t: -31.0 + 6.0 * abs(t / 10.0), lambda t: 1.5 + 17.5 * ease((abs(t) - 6.0) / 4.0), 0.86, 24)
        strip("Rear reflector", "TailLens", -1, s * 6.7, s * 9.33, lambda t: -23.0 + 6.0 * abs(t / 10.0), lambda t: 1.24, 1.43, 16)
    strip("Rear diffuser", "Carbon", -1, -8.65, 8.65, lambda t: Z_ROCKER, lambda t: 14.0 + 4.0 * (1.0 - (t / 9.0) ** 4), 0.80, 90)
    for y in (-44, -33, -22, 22, 33, 44):
        box("Diffuser fin", "Gunmetal", (X_REAR + 11.0, y, Z_ROCKER + 1.0), (10.0, 0.53, 4.6), 0.45)

    p_plate = end(0.0, -8.0, -1, 0.6)
    box("Plate surround", "Smoked", (p_plate.x - 0.5, 0.0, -8.0), (1.0, 24.5, 6.8), 0.9)
    box("Registration", "Carbon", (p_plate.x - 1.5, 0.0, -8.0), (0.3, 23.75, 5.96), 0.26)

    def label(text, at, size, mat):
        font = bpy.data.curves.new(text, "FONT")
        font.body = text
        font.align_x = "CENTER"
        font.align_y = "CENTER"
        font.size = size * 0.01
        font.space_character = 1.38
        font.extrude = 0.00085
        font.bevel_depth = 0.0002
        o = bpy.data.objects.new(text, font)
        group.objects.link(o)
        o.location = Vector(at) * 0.01
        o.rotation_euler = (pi / 2, 0, -pi / 2)
        o.data.materials.append(bpy.data.materials[mat])
        bpy.context.view_layer.objects.active = o
        o.select_set(True)
        bpy.ops.object.convert(target="MESH")
        o.select_set(False)

    label("SABLE", (p_plate.x - 1.9, 0.0, -8.0), 8.6, "Ivory")
    p_badge = end(0.0, 2.5, -1, 0.7)
    label("K E S T R E L", (p_badge.x - 0.2, 0.0, 2.5), 4.8, "Alloy")

    # Front intakes & low sleek SU7 Ultra headlamps
    strip("Central intake", "Inlet", 1, -4.5, 4.5, lambda t: Z_ROCKER + 1.5 + 0.9 * (t / 4.0) ** 4, lambda t: 17.5 - 14.5 * (t / 4.52) ** 6, 0.80, 80)
    for j in range(5):
        strip(
            "Intake vane", "Carbon", 1, -4.25 + j * 0.19, 4.25 - j * 0.19,
            lambda t, _j=j: Z_ROCKER + 3.2 + 2.8 * _j + 1.1 * (t / 4.0) ** 2, lambda t: 0.72, 1.12, 46,
        )
    for s in (-1, 1):
        strip("Air curtain", "Inlet", 1, s * 4.7, s * 9.52, lambda t: Z_ROCKER + 2.5 + 4.5 * (t / 9.5) ** 2, lambda t: 1.0 + 23.0 * ease((abs(t) - 4.7) / 4.8), 1.20, 48)
        for j in range(3):
            strip(
                "Airfoil", "Carbon", 1, s * (5.55 + j * 0.76), s * 9.44,
                lambda t, _j=j: Z_ROCKER + 5.2 + 3.6 * _j + 5.5 * (t / 9.5) ** 3, lambda t: 0.95, 1.50, 28,
            )
        strip("Marker", "WhiteLED", 1, s * 7.45, s * 9.35, lambda t: -12.0 + 7.0 * ease((abs(t) - 7.45) / 2.0), lambda t: 0.68, 1.58, 16)

        # Low swept teardrop SU7 headlamps flush on the lowered front fender/nose
        def lamp(u, v, d, _s=s):
            t_l = 3.25 + 5.7 * u
            x_l = 212.5 - 16.5 * u + (v - 0.5) * 28.0 * sqrt(max(0.0001, 1.0 - (2 * u - 1) ** 4))
            return top(x_l, t_l * _s) + Vector((0.38 * d, 0.22 * _s * d, d))

        for name, mat, a, b, d in [("Gasket", "Inlet", 0, 1, 0.48), ("Brightwork", "Gunmetal", 0.017, 0.983, 0.73), ("Headlamp", "Smoked", 0.034, 0.966, 0.97)]:
            grid(name, mat, seq(a, b, 38), seq(a, b, 8), lambda u, v, _d=d: lamp(u, v, _d), (0, 0, 1))
        for j in range(4):
            tj = 0.212 + j * 0.179
            for fin, r_p, d in [("Alloy", 1.0, 1.19), ("Decal", 0.85, 1.43), ("WhiteLED", 0.59, 1.79)]:
                grid(
                    "Projector", fin, seq(-1, 1, 10), [0, 0.5, 1],
                    lambda u, v, _tj=tj, _r=r_p, _d=d: lamp(_tj + 0.073 * u * _r, 0.51 + 0.127 * _r * (2 * v - 1) * sqrt(max(0.001, 1.0 - u ** 4)), _d + 0.16 * sin(pi * v)),
                    (0, 0, 1),
                )
        for v_g in (0.17, 0.844):
            line("Light guide", "WhiteLED", [lamp(u, v_g, 1.57) for u in seq(0.08, 0.89, 32)], 0.65, 8)
        line("Light guide tip", "WhiteLED", [lamp(0.89 + 0.04 * sin(pi * v), 0.17 + 0.674 * v, 1.57) for v in seq(0, 1, 8)], 0.65, 8)

        # Hood & rear deck shutlines aligned to new cowl (+84) and tail (-214)
        line("Bonnet", "Inlet", [top(x, s * (3.36 - 0.9 * ease((x - 120.0) / 96.0))) + Vector((0, 0, 0.055)) for x in seq(84.0, 215.5, 36)], 0.22)
        line("Hood edge", "Inlet", [top(215.5, s * t) + Vector((0, 0, 0.07)) for t in seq(0, 2.46, 20)], 0.22)
        line("Deck lid", "Inlet", [top(x, s * (3.96 + 0.5 * ease((-x - 158.0) / 56.0))) + Vector((0, 0, 0.065)) for x in seq(-158.0, -214.0, 28)], 0.21)

    # =========================================================================
    # 06 Detail: Trim, DLO surround, doors, handles, mirrors, AND RAISED WING!
    # =========================================================================
    group = trim
    for s in (-1, 1):
        # Tapered upper & lower DLO surround matching SU7 Ultra coupe window shape
        dlo_xs = seq(-115.0, 67.0, 64)
        top_trim = []
        bot_trim = []
        for x in dlo_xs:
            rt = ease((-x - 78.0) / 38.0)
            t_hi = 4.76 + 1.45 * (rt ** 1.6)
            t_lo = 7.12 - 0.35 * (rt ** 1.6)
            top_trim.append(top(x, s * t_hi))
            bot_trim.append(top(x, s * t_lo))
        line("Window surround top", "Smoked", top_trim, 1.05)
        line("Window surround bot", "Smoked", bot_trim, 0.92)
        # Close rear C-pillar teardrop tip cleanly between upper and lower window trim
        tip_join = [top(-115.0, s * t) for t in seq(6.21, 6.77, 6)]
        line("Window surround tip", "Smoked", tip_join, 0.98)
        line("Satin belt", "Gunmetal", [top(x, s * (7.23 - 0.28 * (ease((-x - 78.0) / 38.0) ** 1.6))) for x in dlo_xs], 0.40)

        # Door shutlines cleanly positioned for 4-door SU7 proportions (front +68, mid -14, rear -90)
        for x_d, base_d in [(-90.0, -68.0), (-14.0, -10.0), (68.0, 66.0)]:
            path = [top(x_d, s * t) for t in seq(7.12, 11.0, 24)]
            for v in seq(0.05, 1.0, 32):
                z = top(x_d, 11.0).z * (1.0 - v) + (Z_ROCKER + 4.5) * v
                u_s = ease((v - 0.055) / 0.78) if x_d < -80.0 else ease(v)
                path.append(flank(x_d + (base_d - x_d) * u_s, z, s))
            line("Door reveal", "Inlet", path, 0.24)
        line("Sill gap", "Inlet", [flank(x, Z_ROCKER + 4.5, s) for x in seq(-68.0, 66.0, 48)], 0.23)

        # Flush semi-hidden SU7 door handles
        for x_h in (-68.0, 4.0):
            p = flank(x_h, 21.5, s)
            oval("Handle pocket", "Smoked", p, (8.8, 0.74, 1.70))
            oval("Flush pull", "Paint", p + Vector((0, s * 0.66, 0.08)), (8.2, 0.70, 1.25))

        # Side mirror positioned cleanly at front corner of A-pillar window (x=+58 -> u=0.304)
        p_m = top(58.0, 7.62 * s)
        line("Mirror arm", "Smoked", [p_m, (57.0, s * 96.0, p_m.z + 2.0), (55.5, s * 101.5, p_m.z + 4.5)], 1.75, 10)
        mz = p_m.z + 5.5
        oval("Mirror skirt", "Smoked", (54.5, 103.5 * s, mz), (6.4, 11.6, 4.3), 24)
        oval("Mirror cap", "Paint", (54.8, 103.5 * s, mz + 1.75), (6.5, 11.5, 3.35), 24)
        oval("Mirror", "Alloy", (51.2, 103.5 * s, mz + 0.55), (3.3, 10.3, 3.5), 24)
        line("Signal", "WhiteLED", [(59.3 + cos(t) * 1.9, s * (103.5 + 9.6 * sin(t)), mz + 0.4) for t in seq(0, 1.5, 15)], 0.30)

        # Nose crest, side markers, front fender aero garnish, and left-rear charge port
        for j in range(2):
            line("Crest", "Alloy", [top(209.0 - j * 2.2 - 3.8 * u, s * 0.37 * u) + Vector((0.2, 0, 0.50)) for u in seq(0, 1, 8)], 0.48)
        line("Side marker", "TailLens", [flank(x, 14.0, s) for x in seq(-208.0, -195.0, 13)], 0.65)
        line("Side marker", "Flame", [flank(x, 8.0, s) for x in seq(178.0, 189.0, 11)], 0.50)
        # Signature SU7 Ultra dark carbon fender vent garnish behind front wheel
        p_vent = [flank(x, 22.0 - 0.08 * (x - 86.0), s) + Vector((0, s * 0.35, 0)) for x in seq(78.0, 101.0, 14)]
        line("Fender vent trim", "Carbon", p_vent, 1.35, 8)
        if s < 0:
            def signed(v):
                return (1.0 if v > 0 else -1.0) * sqrt(abs(v))
            line("Charge port", "Inlet", [flank(-176.0 + 8.5 * signed(cos(t)), 14.0 + 6.5 * signed(sin(t)), s) for t in seq(0, tau, 48)], 0.20)

    # =========================================================================
    # Sculpted Raised Fixed Carbon Rear Wing & Twin Swan-Neck Pylons (SU7 Ultra)
    # Measured target: u_leading=1.19..1.20 (x=-182), u_trailing=1.325 (x=-218),
    # top height v=0.380 (z=+52.6 cm -> H=1026 mm, ~110 mm above rear deck).
    # =========================================================================
    WING_HALF_SPAN = 72.0  # 144 cm span (fits cleanly inside 197 cm body width)

    def wing_blade_pt(u_span: float, th: float) -> Vector:
        """Closed airfoil cross-section swept across span u_span in [-1, 1], th in [0, 2pi)."""
        y = u_span * WING_HALF_SPAN
        r2 = u_span * u_span
        # Slight rear sweep & gentle 3D dip at center, rising smoothly toward wingtips
        x_le = -184.5 - 3.0 * r2
        chord = 28.5 - 2.5 * r2
        z_le = 47.6 + 1.2 * r2
        aoa_rise = 4.2 + 0.6 * r2  # Trailing edge rises cleanly (matches SU7 Ultra rake)

        # Smooth cambered automotive GT airfoil (th=0 trailing edge, pi leading edge)
        s_c = 0.5 * (1.0 + cos(th))  # 1 at TE, 0 at LE
        # Thickness profile (rounded LE, crisp TE)
        thick = 2.6 * (0.2969 * sqrt(max(1e-5, s_c)) - 0.126 * s_c - 0.3516 * s_c ** 2 + 0.2843 * s_c ** 3 - 0.1015 * s_c ** 4)
        camber = 1.15 * sin(pi * s_c)
        sign_side = 1.0 if sin(th) >= 0 else -1.0
        x = x_le - s_c * chord
        z = z_le + s_c * aoa_rise - camber + sign_side * thick
        return Vector((x, y, z))

    grid(
        "Rear wing | blade", "Carbon",
        seq(-1.0, 1.0, 44), seq(0.0, tau, 36)[:-1],
        wing_blade_pt, (0, 0, 1), smooth=True, closed=True,
    )

    # Twin sculpted aerodynamic pylons + flush deck mounting plinths at y = +-33 cm
    for s in (-1, 1):
        py_y = s * 33.0
        # Approximate t parameter on rear deck corresponding to y = +-33 cm
        t_deck = 2.15 * s
        p_deck_f = top(-186.0, t_deck)
        p_deck_r = top(-201.0, t_deck)

        def pylon_pt(u_h: float, th: float, _s=s, _pf=p_deck_f, _pr=p_deck_r) -> Vector:
            # u_h=0 embedded slightly into rear deck, u_h=1 meets wing blade underside cleanly without poking through top
            z_base = 0.5 * (_pf.z + _pr.z) - 0.6
            z_top = 47.65
            z = z_base + u_h * (z_top - z_base)
            # Swept forward-to-rear pylon meeting the thickest central belly of the airfoil
            x_center = -194.5 - 4.0 * (u_h ** 1.3)
            half_len = 6.8 - 2.0 * u_h
            half_thk = 1.55 - 0.35 * u_h
            y_center = _s * (31.5 + 2.0 * u_h)
            return Vector((x_center + half_len * cos(th), y_center + half_thk * sin(th), z))

        grid(
            f"Rear wing | pylon {'L' if s > 0 else 'R'}", "Carbon",
            seq(0.0, 1.0, 14), seq(0.0, tau, 24)[:-1],
            pylon_pt, (0, s, 0), smooth=True, closed=True,
        )

        # Flush deck mounting plinth around pylon foot
        plinth_c = Vector((-194.5, s * 31.5, 0.5 * (p_deck_f.z + p_deck_r.z) + 0.1))
        oval(f"Rear wing | plinth {'L' if s > 0 else 'R'}", "Smoked", plinth_c, (8.8, 2.8, 1.0), 18)

        # Sculpted watertight swept carbon wing endplate at y = +-WING_HALF_SPAN
        # Smoothly closed at u_c=0 and u_c=1 (no open hollow tube ends)
        def endplate_shell(u_c: float, v_c: float, _s=s):
            x_front_ep = -182.0
            x_rear_ep = -218.0
            x = x_front_ep + u_c * (x_rear_ep - x_front_ep)
            z_bot = 45.2 + 3.2 * (u_c ** 1.2)
            z_top = 48.2 + 5.1 * (u_c ** 0.9)
            z_mid = 0.5 * (z_bot + z_top)
            cap = (sin(pi * u_c)) ** 0.24 if 0.0 < u_c < 1.0 else 0.0
            z_half = 0.5 * (z_top - z_bot) * cap
            y_base = _s * (WING_HALF_SPAN + 0.8)
            thk = 0.95 * (0.55 + 0.45 * sin(pi * u_c)) * cap
            return Vector((x, y_base + _s * thk * cos(v_c), z_mid + z_half * sin(v_c)))

        ep_us = [0.0, 0.008, 0.025, 0.06] + seq(0.10, 0.90, 16) + [0.94, 0.975, 0.992, 1.0]
        grid(
            f"Rear wing | endplate {'L' if s > 0 else 'R'}", "Carbon",
            ep_us, seq(0.0, tau, 20)[:-1],
            endplate_shell, (0, s, 0), smooth=True, closed=True,
        )

    # =========================================================================
    # 03 Cabin (repositioned cleanly inside lowered sleeker SU7 Ultra greenhouse)
    # =========================================================================
    group = cabin
    box("Dashboard", "Carbon", (68.0, 0.0, 19.0), (16.0, 65.0, 6.5), 4.5)
    box("Dash screen", "Smoked", (51.0, 0.0, 28.0), (1.4, 18.0, 8.5), 1.1)
    box("Centre console", "Smoked", (10.0, 0.0, 2.0), (48.0, 12.0, 12.0), 4.5)
    box("Parcel shelf", "Carbon", (-122.0, 0.0, 29.0), (24.0, 60.0, 4.5), 3.8)
    box("Carpet", "Inlet", (0.0, 0.0, -26.0), (98.0, 78.0, 4.5), 3.5)
    for s in (-1, 1):
        box("Door card", "Carbon", (-4.0, 83.0 * s, 0.0), (90.0, 4.0, 27.0), 3.0)
        for row in (-6.0, -76.0):
            y = 38.0 * s
            box("Seat", "Rubber", (row + 16.0, y, -12.0), (22.0, 22.0, 6.0), 5.5)
            box("Bolster", "Carbon", (row, y, 15.0), (7.5, 23.0, 26.0), 6.5)
            box("Head restraint", "Rubber", (row - 4.0, y, 47.0 if row > -30 else 43.0), (6.5, 13.0, 8.5), 4.5)
            for dy in (-1, 1):
                oval("Seat wing", "Rubber", (row + 4.0, y + dy * 17.0, 17.0), (7.5, 4.8, 21.0))
        line("Pillar", "Carbon", [(-14.0, s * 79.0, 32.0), (-14.0, s * 61.0, 72.0)], 2.6, 10)
    line("Steering wheel", "Smoked", [(40.0 - 4.5 * sin(t), 38.0 + 16.0 * cos(t), 24.0 + 15.0 * sin(t)) for t in seq(0, tau, 40)], 1.75, 10)
    line("Column", "Carbon", [(68.0, 38.0, 12.0), (41.0, 38.0, 24.0)], 3.8)
    box("Steering boss", "Rubber", (40.0, 38.0, 24.0), (3.8, 13.0, 3.8), 2.8)

    # =========================================================================
    # Blend split panel edges across body, flanks, and bumpers (smooth shading
    # across paint and glass with separate editable quad patches!)
    # =========================================================================
    seams = defaultdict(list)
    for o in [*skin.objects, *lights.objects]:
        if not o.name.startswith(("Fastback", "Pressed flank", "Bumper")):
            continue
        for p in o.data.vertices:
            seams[tuple(round(v, 5) for v in p.co)].append((o, p.index))
    normals = {}
    for entries in seams.values():
        if len(entries) < 2:
            continue
        avg = sum((o.data.vertices[i].normal for o, i in entries), Vector()).normalized()
        for o, i in entries:
            if o not in normals:
                normals[o] = [v.normal.copy() for v in o.data.vertices]
            normals[o][i] = avg
    for o, values in normals.items():
        o.data.normals_split_custom_set_from_vertices(values)

    if "Hero" in bpy.data.objects:
        scene.camera = bpy.data.objects["Hero"]
    scene.render.filepath = "//../../Saved/SableRefinedHero.png"


def export_preview_assets(args: argparse.Namespace) -> None:
    """Export optional GLB/FBX preview and Hero render without altering Studio/car files."""
    if args.export_glb or args.export_fbx:
        # Select only car collections (exclude Studio floor, lights, cameras)
        bpy.ops.object.select_all(action="DESELECT")
        for col in bpy.data.collections:
            if col.name.lower().startswith("studio"):
                continue
            for obj in col.all_objects:
                if obj.type in ("MESH", "EMPTY") and not obj.hide_render:
                    obj.select_set(True)

        if args.export_glb:
            glb_path = Path(args.export_glb).resolve()
            glb_path.parent.mkdir(parents=True, exist_ok=True)
            bpy.ops.export_scene.gltf(
                filepath=str(glb_path),
                export_format="GLB",
                use_selection=True,
                export_apply=True,
            )
            print(f"[RefineSable] Exported GLB preview: {glb_path}")

        if args.export_fbx:
            fbx_path = Path(args.export_fbx).resolve()
            fbx_path.parent.mkdir(parents=True, exist_ok=True)
            bpy.ops.export_scene.fbx(
                filepath=str(fbx_path),
                use_selection=True,
                use_mesh_modifiers=True,
                global_scale=1.0,
                axis_forward="X",
                axis_up="Z",
            )
            print(f"[RefineSable] Exported FBX preview: {fbx_path}")

    if args.render_hero and "Hero" in bpy.data.objects:
        s = bpy.context.scene
        hero_path = Path(args.render_hero).resolve()
        hero_path.parent.mkdir(parents=True, exist_ok=True)
        old_cam = s.camera
        old_res = (s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage)
        old_samples = getattr(s.cycles, "samples", 64)
        try:
            s.camera = bpy.data.objects["Hero"]
            s.render.engine = "CYCLES"
            s.cycles.device = "CPU"
            s.cycles.samples = args.hero_samples
            s.cycles.use_denoising = True
            s.render.resolution_x = 1280
            s.render.resolution_y = 720
            s.render.resolution_percentage = 100
            s.render.filepath = str(hero_path)
            bpy.ops.render.render(write_still=True)
            print(f"[RefineSable] Rendered Hero preview: {hero_path}")
        finally:
            s.camera = old_cam
            s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage = old_res
            if hasattr(s.cycles, "samples"):
                s.cycles.samples = old_samples


def main() -> None:
    args = parse_args()
    out_path = Path(args.out).resolve()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    rebuild_sable_refined()
    bpy.ops.wm.save_as_mainfile(filepath=str(out_path), compress=True)
    print(f"[RefineSable] Saved editable refined .blend: {out_path}")
    export_preview_assets(args)


if __name__ == "__main__":
    main()
