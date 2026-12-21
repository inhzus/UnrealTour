"""Repeatable non-destructive script to build the GT7-craft refined Sable
super-sedan from SableOrigSnapshot.blend.

Preserves exact fixed wheel & brake pivot empties (04 Wheel *, 05 Brake *) and
Studio setup, removes all legacy KESTREL branding, and builds:
- Razor-sharp recessed dark panel shutlines (hood, 4 doors, rocker sill,
  fender-to-bumper, rear quarter-to-bumper, trunk lid, fuel/charge door) and
  crisp black window weatherstripping / A-B-C pillar trim.
- True 3D recessed multi-element taillights & headlights with dark internal
  reflector buckets, sculpted LED light blades, dedicated vivid brake-light
  chambers (TailBrake) + high-mount 3rd brake light, and clear outer Glass
  optical covers.
- Motorsport aero hardware: extended front carbon splitter with end-winglets
  and tie-rods, wider side rocker aero blades with rear bargeboard winglets,
  deep 6-fin rear diffuser with vertical extractors and central FIA rain
  light, sculpted aerodynamic mirror stalks/housings, and twin-pylon carbon
  rear wing with Gurney flap, metallic brackets, and beveled endplates.
- Refined wheels, tires & brakes on the exact fixed pivots: realistic rounded
  tire shoulders with circumferential tread grooves & sidewall relief (exact
  34.0 cm radius), concave forged 5x2 split Y-spoke wheels with 5 hex lug nuts
  and center cap, cross-drilled metallic rotors, and sculpted 6-piston calipers.
- Balanced tessellation targeting ~75k-90k crisp tris with clean section counts.

Usage:
  blender -b Tools/Vehicle/SableOrigSnapshot.blend \
      --python Tools/Vehicle/RefineSableProfile.py -- \
      --out Tools/Vehicle/SableRefined.blend
"""
from __future__ import annotations

import argparse
from collections import defaultdict
from functools import lru_cache
from math import atan2, cos, exp, pi, sin, sqrt, tau
from pathlib import Path
import sys

import bpy
import numpy as np
from mathutils import Vector


def parse_args() -> argparse.Namespace:
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    p = argparse.ArgumentParser(description="Build GT7-craft refined Sable from SableOrigSnapshot.blend")
    p.add_argument("--out", required=True, help="Output .blend path inside workspace")
    p.add_argument("--export-glb", default="", help="Optional .glb preview export path")
    p.add_argument("--export-fbx", default="", help="Optional .fbx preview export path")
    p.add_argument("--render-hero", default="", help="Optional Hero camera render preview path")
    p.add_argument("--hero-samples", type=int, default=24, help="Cycles samples for optional hero preview")
    return p.parse_args(argv)


def ensure_tailbrake_material() -> None:
    if "TailBrake" in bpy.data.materials:
        return
    base = bpy.data.materials.get("Red")
    if base is not None:
        mat = base.copy()
        mat.name = "TailBrake"
    else:
        mat = bpy.data.materials.new("TailBrake")
        mat.use_nodes = True
        bsdf = mat.node_tree.nodes.get("Principled BSDF")
        if bsdf:
            bsdf.inputs["Base Color"].default_value = (1.0, 0.02, 0.005, 1.0)
            if "Emission Color" in bsdf.inputs:
                bsdf.inputs["Emission Color"].default_value = (1.0, 0.02, 0.005, 1.0)
                bsdf.inputs["Emission Strength"].default_value = 8.0


def rebuild_sable_refined() -> None:
    scene = bpy.context.scene
    ensure_tailbrake_material()

    # Record & verify exact fixed wheel and brake pivot empties before rebuilding meshes.
    wheel_pivots: dict[str, Vector] = {}
    brake_pivots: dict[str, Vector] = {}
    expected_pivots = {
        "FL": Vector((1.4, 0.82, -0.16)),
        "FR": Vector((1.4, -0.82, -0.16)),
        "RL": Vector((-1.3, 0.82, -0.16)),
        "RR": Vector((-1.3, -0.82, -0.16)),
    }
    for corner, exp_pos in expected_pivots.items():
        assert f"04  Wheel {corner}" in bpy.data.collections, f"Missing 04  Wheel {corner}"
        assert f"05  Brake {corner}" in bpy.data.collections, f"Missing 05  Brake {corner}"
        wp = bpy.data.objects.get(f"Wheel {corner} | Pivot")
        bp = bpy.data.objects.get(f"Brake {corner} | Pivot")
        assert wp is not None and bp is not None, f"Missing pivots for {corner}"
        assert (wp.matrix_world.translation - exp_pos).length < 1e-3, f"Wheel pivot {corner} drifted"
        assert (bp.matrix_world.translation - exp_pos).length < 1e-3, f"Brake pivot {corner} drifted"
        wheel_pivots[corner] = wp.matrix_world.translation.copy()
        brake_pivots[corner] = bp.matrix_world.translation.copy()

    # Remove old body/optics/cabin/detail collections; remove non-pivot meshes inside wheel/brake collections
    # while keeping the 8 exact Pivot empties untouched in place.
    for c in list(bpy.data.collections):
        if c.name.startswith(("01", "02", "03", "06")):
            for o in list(c.objects):
                bpy.data.objects.remove(o, do_unlink=True)
            bpy.data.collections.remove(c)
        elif c.name.startswith(("04  Wheel", "05  Brake")):
            for o in list(c.objects):
                if o.type != "EMPTY":
                    bpy.data.objects.remove(o, do_unlink=True)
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

    def mesh(name, mat, points, faces, smooth=True, bevel=0, target_col=None, parent=None):
        m = bpy.data.meshes.new(name)
        m.from_pydata(np.asarray(points, dtype=float) * 0.01, [], faces, shade_flat=not smooth)
        if isinstance(mat, str):
            m.materials.append(bpy.data.materials[mat])
        else:
            slots = list(dict.fromkeys(mat))
            for slot in slots:
                m.materials.append(bpy.data.materials[slot])
            m.polygons.foreach_set("material_index", np.array([slots.index(i) for i in mat], "i"))
        m.update()
        o = bpy.data.objects.new(name, m)
        (target_col if target_col is not None else group).objects.link(o)
        if parent is not None:
            o.parent = parent
        if bevel:
            mod = o.modifiers.new("Radius", "BEVEL")
            mod.width = bevel * 0.01
            mod.segments = 2
            mod.harden_normals = True
        return o

    def grid(name, mat, us, vs, fn, outside, smooth=True, closed=False, target_col=None, parent=None):
        pts = [Vector(fn(u, v)) for u in us for v in vs]
        n = len(vs)
        faces, slots = [], []
        for i in range(len(us) - 1):
            for j in range(n if closed else n - 1):
                a = i * n + j
                b = i * n + (j + 1) % n
                faces.append((a, a + n, b + n, b))
                if callable(mat):
                    slots.append(mat((us[i] + us[i + 1]) / 2, (vs[j] + vs[(j + 1) % n]) / 2))
        a, b, c, d = faces[len(faces) // 2]
        if (pts[b] - pts[a]).cross(pts[d] - pts[a]).dot(Vector(outside)) < 0:
            faces = [f[::-1] for f in faces]
        return mesh(name, slots or mat, pts, faces, smooth, 0, target_col, parent)

    def seq(a, b, n):
        return np.linspace(a, b, n + 1).tolist()

    def oval(name, mat, center, radii, n=14, target_col=None, parent=None):
        x, y, z = center
        a, b, c = radii
        return grid(
            name, mat, seq(-1.557, 1.557, max(4, n // 2)), seq(-pi, pi, n)[:-1],
            lambda t, u: (x + a * cos(t) * cos(u), y + b * cos(t) * sin(u), z + c * sin(t)),
            (1, 0, 0), closed=True, target_col=target_col, parent=parent,
        )

    def box(name, mat, center, dims, r=0.0, target_col=None, parent=None):
        p = [
            Vector(center) + Vector((a * dims[0], b * dims[1], d * dims[2]))
            for d in (-1, 1)
            for a, b in [(-1, -1), (1, -1), (1, 1), (-1, 1)]
        ]
        return mesh(
            name, mat, p,
            [(3, 2, 1, 0), (4, 5, 6, 7)] + [(j, (j + 1) % 4, (j + 1) % 4 + 4, j + 4) for j in range(4)],
            False, r, target_col, parent,
        )

    def line(name, mat, pts, r, n=6, target_col=None, parent=None):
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
        return mesh(name, mat, verts, faces, True, 0, target_col, parent)

    def shutline_ribbon(name, pts, normals, half_w=0.36, lift=0.14, mat="Inlet"):
        """Lay a crisp, flat-recessed dark U-channel seam ribbon flush along body panels.
        Much cleaner and sharper than round tubes, with 1/3 the triangles and zero z-fighting.
        """
        pts = [Vector(p) for p in pts]
        norms = [Vector(n).normalized() for n in normals]
        verts, faces = [], []
        offsets = [(-1.0, 0.04), (-0.55, 0.14), (0.55, 0.14), (1.0, 0.04)]
        m = len(offsets)
        for i, (p, nrm) in enumerate(zip(pts, norms)):
            t_vec = (pts[min(i + 1, len(pts) - 1)] - pts[max(0, i - 1)]).normalized()
            side = nrm.cross(t_vec)
            if side.length_squared < 1e-10:
                side = t_vec.orthogonal()
            side.normalize()
            for w_frac, h_frac in offsets:
                verts.append(p + side * (half_w * w_frac) + nrm * (lift * h_frac / 0.14))
            if i > 0:
                base0 = (i - 1) * m
                base1 = i * m
                for j in range(m - 1):
                    faces.append((base0 + j, base1 + j, base1 + j + 1, base0 + j + 1))
        # Flip if facing inward relative to average normal
        a, b, c, d = faces[len(faces) // 2]
        avg_n = norms[len(norms) // 2]
        if (verts[b] - verts[a]).cross(verts[d] - verts[a]).dot(avg_n) < 0:
            faces = [f[::-1] for f in faces]
        return mesh(name, mat, verts, faces, smooth=False)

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
    # ground=-50 cm).
    # Columns: x, crown, belt, shoulder, width, upper_rail_y, lower_rail_y
    # =========================================================================
    X_REAR = -218.0
    X_FRONT = 222.5
    Z_ROCKER = -35.8
    ARCH_R = 37.6

    # Fit the roof and sill to the wheelbase-normalised side views. The peak
    # sits just behind the B pillar. The glass falls right to the wing mounts.
    station = spline([
        (-218.0, 30.0, 29.2, 28.2, 84.0, 51.0, 71.0),
        (-213.0, 36.0, 36.0, 35.0, 87.5, 51.5, 72.0),
        (-202.0, 39.4, 37.0, 38.2, 91.2, 53.0, 74.5),
        (-184.0, 44.0, 38.4, 41.0, 95.5, 54.0, 76.5),
        (-160.0, 52.5, 39.0, 42.6, 99.6, 55.0, 78.0),
        (-135.0, 61.7, 38.4, 43.2, 101.4, 56.0, 79.5),
        (-108.0, 69.2, 36.8, 39.3, 99.0, 57.5, 81.0),
        (-80.0,  74.5, 35.2, 36.0, 95.7, 58.8, 81.5),
        (-52.0,  77.6, 33.6, 33.1, 93.6, 59.5, 81.5),
        (-24.0,  78.1, 32.9, 31.7, 93.0, 59.8, 81.5),
        (4.0,    74.1, 32.4, 31.2, 93.3, 59.5, 81.5),
        (28.0,   65.2, 32.0, 31.1, 93.9, 59.0, 81.0),
        (52.0,   53.2, 31.4, 31.3, 94.8, 58.5, 80.0),
        (76.0,   40.8, 30.4, 31.5, 96.0, 57.5, 79.5),
        (98.0,   34.2, 29.2, 31.6, 97.8, 56.5, 76.5),
        (120.0,  32.0, 28.6, 31.6, 99.2, 55.5, 74.0),
        (144.0,  29.5, 26.2, 31.0, 99.5, 54.8, 73.0),
        (168.0,  24.1, 22.5, 27.2, 98.0, 54.0, 72.0),
        (190.0,  16.8, 16.5, 20.2, 95.6, 53.2, 71.2),
        (206.0,   9.8, 10.2, 13.8, 93.1, 52.6, 70.6),
        (217.5,   2.0,  4.4,  6.2, 91.4, 52.2, 70.2),
        (222.5,  -5.5, -3.2, -2.0, 90.4, 52.0, 70.0),
    ])

    def ease(v):
        t = max(0.0, min(1.0, v))
        return t * t * (3.0 - 2.0 * t)

    @lru_cache(None)
    def rails(x):
        h, b, f, w, u, l = station(x)
        # Pull in the cant rails and roll the shoulder over the back wheel.
        u += 1.45 * ease((h - 43.0) / 28.0)
        l -= 1.1 * ease((h - 43.0) / 28.0)
        hip = exp(-((x + 138.0) / 49.0) ** 2)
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
            (w - 8.5 - 2.4 * hip, f + 1.2 - 1.0*hip),
            (w - 3.0 - 1.3 * hip, f - 0.9 * hip),
            (w - 0.7 - 0.50 * hip, f - 3.4 - hip),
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
        if x > 0:
            end_f = ease((x - 166.0) / (X_FRONT - 166.0))
            hull_f = ease((x - 174.0) / (X_FRONT - 174.0))
            dx = -end_f * (8.5 * r * r + 15.0 * (r ** 9))
        else:
            end_f = ease((-x - 162.0) / (-X_REAR - 162.0))
            hull_f = ease((-x - 170.0) / (-X_REAR - 170.0))
            dx = end_f * (11.0 * r * r + 13.0 * (r ** 7))
        z += hull_f * (hull_height(x, r) - z)
        return Vector((x + dx, y if t >= 0 else -y, z))

    def top_normal(x, t):
        dx = 0.35
        dt = 0.06
        px = top(min(X_FRONT, x + dx), t) - top(max(X_REAR, x - dx), t)
        pt = top(x, t + dt) - top(x, t - dt)
        n = px.cross(pt)
        if n.z < 0:
            n = -n
        return n.normalized()

    axles = [-130.0, 140.0]
    # Optimized arch & body longitudinal stations: crisp curves, ~45% fewer redundant flat tris
    arches = [a - ARCH_R * cos(t) for a in axles for t in seq(0, pi, 22)]
    base_xs = [
        -218, -216.5, -214, -210, -204, -197, -190, -182, -174, -166, -158, -152, -145, -138, -136, -133,
        -130, -122, -119, -116, -112, -106, -98, -94, -90, -88, -86, -80, -72, -62, -52, -40, -28,
        -18, -16, -14, -11, -10, 0, 12, 17, 26, 36, 46, 56, 64, 68, 71, 73, 76, 79, 81, 83, 84, 88, 92, 96, 99, 102, 114, 126, 140,
        154, 166, 176, 185, 193, 200, 206, 211, 215.5, 219, 221.2, 222.5,
    ]
    xs = sorted(set([round(x, 4) for x in arches] + [float(x) for x in base_xs]))
    ts = (
        [0.0, 0.75, 1.5, 2.25, 3.0, 3.45, 3.78, 3.96, 4.28, 4.41, 4.58, 4.76, 4.96,
         5.35, 5.80, 6.25, 6.72, 6.96, 7.12, 7.23, 7.45, 7.90, 8.40, 8.95, 9.50, 10.05, 10.55, 11.0]
    )

    # Move the actual grid lines around the rear quarter glass. A material
    # mask on a rectangular grid leaves a staircase along the C pillar.
    def canopy(x,t):
        r = ease((-x-98)/38)**2 * (1.-ease((-x-136)/16))
        v = abs(t)
        if 3.96 < v < 7.45:
            if v <= 4.28:
                v += r*1.54*(v-3.96)/.32
            elif v <= 7.23:
                v += r*(1.54-2.02*(v-4.28)/2.95)
            else:
                v -= r*.48*(7.45-v)/.22
        return top(x, v if t>=0 else -v)

    def finish(x, t):
        t = abs(t)
        if -158.0 < x < 84.0 and t < 3.96:
            if t > 3.78 or x < -150.0 or x > 76.0 or (12.0 < x < 17.0) or (-94.0 < x < -89.0):
                return "Smoked"
            return "Smoked" if -89.0 < x < 12.0 else "Glass"
        if -136.0 < x < 83.0 and 4.28 < t < 7.23:
            if (
                t < 4.41
                or t > 7.12
                or x < -133.0
                or x > 81.0
                or (-16.0 < x < -11.0)
                or (-90.0 < x < -88.0)
            ):
                return "Smoked"
            return "Glass"
        return "Paint"

    grid("Fastback | canopy and shoulders", finish, xs, [-t for t in ts[:0:-1]] + ts, canopy, (0, 0, 1))

    # The single-sided exterior pane reflects the sky. The inner face on
    # the opposite side attenuates transmitted light through the cabin
    # without dimming the clear lamp covers that share the glass finish.
    for side in (-1, 1):
        grid("Inner door glass", "Glass", [x for x in xs if -136 <= x <= 83],
             [t for t in ts if 4.28 <= t <= 7.23],
             lambda x,t: canopy(x,t*side) - Vector((0,.55*side,0)), (0,-side,0))

    # Flanks & rolled wheel arches around fixed wheel centers
    def flank(x, z, s):
        p = top(x, 11.0)
        d = p.z - z
        flare = max(exp(-((x - a) / 46.0) ** 2) for a in axles)
        # A rolled shoulder folds into an undercut that sweeps up into
        # the rear arch. Keep the lip full width through suspension travel.
        door = (1.0-flare) * ease(d/10.0)
        crease = 11.5 + 10.5*ease((x+106)/95)
        scallop = door * (5.7*exp(-((z+7.5-.044*x)/16.5)**2)
                          + 1.9*exp(-((z-crease)/4.6)**2))
        tuck = (5.7+1.8*door) * ease((-z-14.0)/23.0)
        # Concave die-pressed vents behind each front arch, flowing into a sill channel.
        vent = ease((x - 68) / 9) * ease((105 - x) / 10)
        scallop += 2.2 * vent * exp(-((z - 19.8) / 5.3) ** 2)
        scallop += 2.4 * ease((x+90)/35) * ease((85-x)/38) * exp(-((z+23+.034*x)/6)**2)
        return Vector((p.x, s * (p.y + (1.0+1.7*door) * (1.0 - exp(-max(d, 0.0) / 5.0)) - scallop - tuck), z))

    def flank_normal(x, z, s):
        dx = 0.4
        dz = 0.4
        px = flank(min(X_FRONT, x + dx), z, s) - flank(max(X_REAR, x - dx), z, s)
        pz = flank(x, z + dz, s) - flank(x, z - dz, s)
        n = px.cross(pz)
        if n.y * s < 0:
            n = -n
        return n.normalized()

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

            grid("Pressed flank", "Paint", sector, seq(0, 1, 24 if not is_arch else 6), patch, out)
            if not is_arch:
                # Wider sculpted GT carbon side rocker aero blade (+4.2 cm outboard)
                is_mid_rocker = (a > -100.0 and b < 110.0)
                ext_y = 4.2 if is_mid_rocker else 2.0
                grid(
                    "Rocker", "Carbon", sector, [0, 1, 2, 3, 4],
                    lambda x, j, _ey=ext_y: flank(x, Z_ROCKER, s) + Vector((
                        0.0,
                        s * [0.0, _ey * 0.72, _ey, _ey * 0.85, -5.5][j],
                        [0.0, -0.45, -1.35, -2.85, -3.3][j],
                    )),
                    out,
                )

        # Sculpted vertical carbon aero bargeboard / end-winglet ahead of rear wheel arch
        def barge_pt(u, v, _s=s):
            # u in [0,1] along x from -104 to -86, v in [0,1] thickness wrap
            x_b = -84.0 - 15.0 * u
            base_p = flank(x_b, Z_ROCKER, _s)
            h_wing = 10.5 * ease(u / 0.72) * (1.0 - 0.15 * ease((u - 0.8) / 0.2))
            z_b = Z_ROCKER - 2.6 + (2.6 + h_wing) * sin(pi * 0.5 * v)
            y_b = base_p.y + _s * (4.15 - 0.75 * v)
            return Vector((x_b, y_b, z_b))

        for face_s in (-1, 1):
            grid(
                f"Side aero winglet {'L' if s > 0 else 'R'}", "Carbon",
                seq(0.0, 1.0, 10), seq(0.0, 1.0, 5),
                lambda u, v, _fs=face_s: barge_pt(u, v) + Vector((0.0, s * _fs * 0.45, 0.0)),
                (0, s * face_s, 0), smooth=True,
            )
        # Close top/front edge of bargeboard winglet
        grid(
            f"Side aero winglet cap {'L' if s > 0 else 'R'}", "Carbon",
            seq(0.0, 1.0, 10), [0, 1],
            lambda u, v: barge_pt(u, 1.0) + Vector((0.0, s * (-0.45 + 0.90 * v), 0.0)),
            (0, 0, 1), smooth=False,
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
                [-1.0, -0.5] + seq(0, pi, 22) + [pi + 0.5, pi + 1.0],
                list(range(6)), archpoint, out,
            )
            grid(
                "Wheel house", "Inlet", seq(0, pi, 18), [0, 1],
                lambda t, v, _a=a: (_a - (ARCH_R + 0.5) * cos(t), s * 62.0, Z_ROCKER + v * ((abs(Z_ROCKER) - 16.0) + (ARCH_R + 0.5) * sin(t))),
                out,
            )

    box("Flat floor", "Inlet", (2.0, 0.0, Z_ROCKER + 1.0), (192.0, 61.0, 1.8), 0.0)

    # =========================================================================
    # 02 Optics, bumpers, valances, front carbon splitter, 3D taillights, diffuser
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

    def arc(t):
        return 13.5 + 2.6 * (t / 8.0) ** 2 + 2.0 * (t / 8.0) ** 6

    def span(t):
        return sqrt(max(0.001, 1.0 - (t / 8.75) ** 10))

    face_ts = [-t for t in ts[:0:-1]] + ts

    # Front bumper (solid painted surface + extended carbon splitter with winglets)
    grid(
        "Bumper Front", "Paint", face_ts, seq(0, 1, 14),
        lambda t, v: end(t, top(X_FRONT, t).z * (1.0 - v) + Z_ROCKER * v, 1),
        (1, 0, 0),
    )

    # Extended GT front carbon splitter (+6.0 cm chin projection with crisp leading lip)
    grid(
        "Front splitter", "Carbon", face_ts, [0, 1, 2, 3, 4],
        lambda t, j: end(t, Z_ROCKER, 1) + Vector((
            [0.0, 4.2, 6.2, 5.4, -7.5][j],
            [0.0, 2.2, 2.8, 2.2, -5.0][j] * (abs(t / 11.0) ** 4) * (1.0 if t > 0 else -1.0),
            [0.0, -0.5, -1.35, -3.0, -3.4][j],
        )),
        (1, 0, 0),
    )
    # Front splitter vertical carbon end-winglets (left/right dive-plane endplates)
    for s in (-1, 1):
        def front_winglet(u, v, _s=s):
            # u from rear (0) to splitter tip (1), v from bottom (0) to top (1)
            base_p = end(_s * 10.6, Z_ROCKER, 1)
            x_w = base_p.x - 10.0 + 16.5 * u
            h_w = 12.5 * (0.25 + 0.75 * ease(u / 0.85))
            z_w = Z_ROCKER - 2.8 + h_w * v
            y_w = base_p.y + _s * (2.9 + 0.8 * v)
            return Vector((x_w, y_w, z_w))

        for face_s in (-1, 1):
            grid(
                f"Splitter winglet {'L' if s > 0 else 'R'}", "Carbon",
                seq(0.0, 1.0, 8), seq(0.0, 1.0, 5),
                lambda u, v, _fs=face_s: front_winglet(u, v) + Vector((0.0, s * _fs * 0.42, 0.0)),
                (0, s * face_s, 0), smooth=True,
            )
        grid(
            f"Splitter winglet cap {'L' if s > 0 else 'R'}", "Carbon",
            seq(0.0, 1.0, 8), [0, 1],
            lambda u, v: front_winglet(u, 1.0) + Vector((0.0, s * (-0.42 + 0.84 * v), 0.0)),
            (0, 0, 1), smooth=False,
        )
        # Twin metallic front splitter support tie-rods inside central intake
        p_rod_bot = end(s * 2.55, Z_ROCKER - 0.8, 1, 4.4)
        p_rod_top = end(s * 2.35, Z_ROCKER + 14.5, 1, 0.5)
        line(f"Splitter strut {'L' if s > 0 else 'R'}", "Alloy", [p_rod_bot, p_rod_top], 0.42, 6)

    # Rear bumper with TRUE RECESSED 3D TAILLIGHT CAVITY (-3.0 cm physical depth!)
    def rear_bump_depth(t, z):
        if abs(t) >= 8.75:
            return 0.0
        sp = span(t)
        z_lo = arc(t) - 4.7 * sp
        z_hi = arc(t) + 6.2 * sp
        if z_lo < z < z_hi:
            # Smooth crisp wall bevel into deep -2.9 cm recessed optical cavity
            d_edge = min(z - z_lo, z_hi - z, (8.75 - abs(t)) * 3.0)
            return -2.9 * ease(d_edge / 1.15)
        return 0.0

    def rear_bump_mat(t, z):
        if abs(t) < 8.70:
            sp = span(t)
            z_lo = arc(t) - 4.55 * sp
            z_hi = arc(t) + 6.05 * sp
            if z_lo < z < z_hi:
                d_edge = min(z - z_lo, z_hi - z, (8.70 - abs(t)) * 3.0)
                return "Inlet" if d_edge > 0.75 else "Smoked"
        return "Paint"

    # Use dense vertical samples around the taillight zone so the recessed cavity walls are razor-sharp
    rear_vs = (
        seq(0.0, 0.24, 5)
        + seq(0.24, 0.56, 14)[1:]
        + seq(0.56, 1.0, 7)[1:]
    )
    rear_ts = sorted(set(face_ts + [-8.75, -8.55, -8.35, 8.35, 8.55, 8.75]))

    def rear_bumper_pt(t, v):
        z = top(X_REAR, t).z * (1.0 - v) + Z_ROCKER * v
        return end(t, z, -1, rear_bump_depth(t, z))

    grid(
        "Bumper Rear",
        lambda t, v: rear_bump_mat(t, top(X_REAR, t).z * (1.0 - v) + Z_ROCKER * v),
        rear_ts, rear_vs, rear_bumper_pt, (-1, 0, 0),
    )

    # Rear lower return / diffuser under-lip
    grid(
        "Lower return rear", "Carbon", face_ts, [0, 1, 2, 3],
        lambda t, j: end(t, Z_ROCKER, -1) + Vector((
            -1.0 * [0.0, 2.2, 1.4, -6.5][j],
            [0.0, 1.4, 0.9, -5.5][j] * (abs(t / 11.0) ** 8) * (1.0 if t > 0 else -1.0),
            [0.0, -0.9, -2.9, -3.5][j],
        )),
        (-1, 0, 0),
    )

    def strip(name, mat, side, start, stop, bottom, height, depth, n=36):
        grid(
            name, mat, seq(start, stop, n), [0.0, 0.25, 0.75, 1.0],
            lambda t, v: end(t, bottom(t) + height(t) * v, side, depth + 0.18 * sin(pi * v)),
            (side, 0, 0),
        )

    # =========================================================================
    # 3D Multi-Element Recessed Taillights (GT7 CLK-LM inspired optical depth!)
    # Cavity floor is at depth = -2.9 cm; internal optics sit at -2.2..-0.5 cm;
    # Clear glossy Glass outer optical lens sits flush at depth = +0.28 cm!
    # =========================================================================
    # Crisp smoked perimeter bezel frame hugging the recessed opening lip
    strip("Tail bezel top", "Smoked", -1, -8.75, 8.75, lambda t: arc(t) + 5.75 * span(t), lambda t: 0.75 * span(t), 0.35, 52)
    strip("Tail bezel bot", "Smoked", -1, -8.75, 8.75, lambda t: arc(t) - 4.85 * span(t), lambda t: 0.75 * span(t), 0.35, 52)

    # Dark garnet-tinted internal reflector backing step inside the recessed cavity
    strip("Garnet inner reflector", "TailLens", -1, -8.40, 8.40, lambda t: arc(t) - 3.4 * span(t), lambda t: 7.9 * span(t), -2.05, 48)

    # Upper & lower 3D sculptural LED running light blades (standing forward inside cavity)
    strip("Horizon | running light", "Red", -1, -8.25, 8.25, lambda t: arc(t) + 3.45 * span(t), lambda t: 1.15 + abs(t / 8.0) ** 4 * 0.50, -0.75, 64)
    strip("Lower ribbon", "Red", -1, -8.20, 8.20, lambda t: arc(t) - (2.35 + 0.85 * (t / 8.0) ** 2) * span(t), lambda t: 0.78 + 0.35 * (t / 8.0) ** 2, -0.75, 64)

    # Sculpted 3D internal metallic reflector dividers + 3-chamber vivid BRAKE LIGHT blocks (TailBrake)
    for s in (-1, 1):
        # 3 sculpted multi-element 3D brake-light chambers per side (vivid crimson brake flare!)
        chamber_centers = [3.65, 5.45, 7.15]
        for idx_c, tc in enumerate(chamber_centers):
            hw = 0.72 if idx_c < 2 else 0.65
            # Deep chrome/gunmetal angled reflector bowl behind each brake chamber
            grid(
                f"Tail reflector bowl {'L' if s > 0 else 'R'} {idx_c}", "Gunmetal",
                seq(-1.0, 1.0, 6), seq(0.0, 1.0, 4),
                lambda u, v, _s=s, _tc=tc, _hw=hw: end(
                    _s * (_tc + _hw * 1.12 * u),
                    arc(_tc) - 1.55 + 4.35 * v,
                    -1,
                    -1.95 + 0.65 * (u * u) + 0.35 * ((2.0 * v - 1.0) ** 2),
                ),
                (-1, 0, 0),
            )
            # Vivid 3D faceted internal LED brake-light block (TailBrake) standing forward in bowl
            grid(
                f"Tail brake element {'L' if s > 0 else 'R'} {idx_c}", "TailBrake",
                seq(-1.0, 1.0, 6), seq(0.0, 1.0, 4),
                lambda u, v, _s=s, _tc=tc, _hw=hw: end(
                    _s * (_tc + _hw * 0.84 * u),
                    arc(_tc) - 0.95 + 3.15 * v,
                    -1,
                    -1.15 + 0.42 * cos(0.5 * pi * u) * sin(pi * v),
                ),
                (-1, 0, 0),
            )
            # Crisp metallic divider fin between brake chambers
            if idx_c < 2:
                t_div = tc + 0.90
                grid(
                    f"Tail divider fin {'L' if s > 0 else 'R'} {idx_c}", "Alloy",
                    [0.0, 1.0], [0.0, 1.0],
                    lambda u, v, _s=s, _td=t_div: end(
                        _s * (_td + 0.14 * (u - 0.5)),
                        arc(_td) - 2.1 + 5.2 * v,
                        -1,
                        -1.65 + 1.15 * u,
                    ),
                    (-1, 0, 0), smooth=False,
                )

        # Sculpted wrap-around outer corner LED return blade
        line(
            f"Lamp return {'L' if s > 0 else 'R'}", "Red",
            [end(s * (8.18 + 0.18 * sin(pi * v)), arc(8.2) + 3.2 - 5.1 * v, -1, -0.65) for v in seq(0, 1, 7)],
            0.48, 6,
        )

        # Central inner fine technical LED ribs (between center and outer brake chambers)
        for k in range(5):
            tk = 0.65 + k * 0.42
            grid(
                f"Inner tail blade {'L' if s > 0 else 'R'}", "Red",
                [0.0, 1.0], [0.0, 1.0],
                lambda u, v, _s=s, _tk=tk: end(
                    _s * (_tk + 0.12 * u),
                    arc(_tk) - 0.8 + 2.4 * v,
                    -1,
                    -1.25 + 0.40 * u,
                ),
                (-1, 0, 0), smooth=False,
            )

        # Rear bumper corner air curtains & low red reflectors
        strip("Rear air curtain", "Inlet", -1, s * 6.0, s * 9.55, lambda t: -31.0 + 5.8 * abs(t / 10.0), lambda t: 1.5 + 17.0 * ease((abs(t) - 6.0) / 3.8), 0.55, 16)
        strip("Rear air curtain surround", "Carbon", -1, s * 5.85, s * 9.65, lambda t: -31.5 + 5.8 * abs(t / 10.0), lambda t: 1.4, 0.85, 14)
        strip("Rear reflector", "TailLens", -1, s * 6.7, s * 9.33, lambda t: -22.5 + 5.8 * abs(t / 10.0), lambda t: 1.30, 1.10, 12)

    # Clear aerodynamic outer optical Glass cover flush across the entire recessed taillight cavity!
    grid(
        "Tail outer glass lens", "Glass",
        seq(-8.62, 8.62, 48), [0.0, 0.25, 0.5, 0.75, 1.0],
        lambda t, v: end(t, arc(t) - 4.35 * span(t) + 10.15 * span(t) * v, -1, 0.22 + 0.16 * sin(pi * v)),
        (-1, 0, 0),
    )

    # High-mount 3rd brake light strip (TailBrake) cleanly integrated at rear glass trailing edge
    grid(
        "CHMSL third brake light", "TailBrake",
        seq(-1.45, 1.45, 12), [0.0, 1.0],
        lambda t, v: top(-153.5 + 2.2 * v, t) + Vector((-0.2, 0.0, 0.28)),
        (0, 0, 1),
    )

    # =========================================================================
    # Deep Multi-Fin Carbon Rear Diffuser + Side Extractors + FIA Rain Light
    # =========================================================================
    # Deep dark diffuser backing pocket & carbon outer arch surround
    strip("Rear diffuser recess", "Inlet", -1, -8.55, 8.55, lambda t: Z_ROCKER - 0.5, lambda t: 15.5 + 3.5 * (1.0 - (t / 8.8) ** 4), 0.45, 44)
    strip("Rear diffuser frame", "Carbon", -1, -8.75, 8.75, lambda t: Z_ROCKER + 14.2 + 3.5 * (1.0 - (t / 8.8) ** 4), lambda t: 2.2, 1.15, 44)

    # 6 tall sculpted vertical carbon diffuser strake fins with Gunmetal trailing edge bevels
    for y_fin in (-54.0, -34.0, -14.5, 14.5, 34.0, 54.0):
        fin_h = 8.2 if abs(y_fin) < 40.0 else 6.6
        fin_x = X_REAR - 0.8 + 0.0012 * y_fin * y_fin
        box(f"Diffuser strake {y_fin:+.0f}", "Carbon", (fin_x + 12.0, y_fin, Z_ROCKER + fin_h * 0.45 - 2.6), (13.0, 0.72, fin_h * 0.55), 0.35)
        box(f"Diffuser strake tip {y_fin:+.0f}", "Gunmetal", (fin_x - 1.05, y_fin, Z_ROCKER + fin_h * 0.45 - 2.6), (0.35, 0.58, fin_h * 0.50), 0.15)

    # Vertical rear corner extractors flank the electric car's open diffuser.
    for s in (-1,1):
        def extractor(u,v):
            t = s*(8.5 + 1.02*u + .38*v)
            z = 2.5 - 4.0*u - (24.0 - 6*u)*v
            return end(t,z,-1,.84 + .35*sin(pi*u))
        grid("Rear | outlet", "Inlet", seq(0,1,10),seq(0,1,12),extractor,(-1,s,0))
        line("Rear | outlet lip", "Carbon", [extractor(1,v) for v in seq(0,1,12)],.72,6)
        line("Rear | running reflector", "TailLens", [extractor(.24,v) for v in seq(.12,.68,8)],.54,6)

    # Central FIA-style vertical rain light nested in diffuser center spine
    p_fia = end(0.0, Z_ROCKER + 7.2, -1, 1.0)
    box("FIA rain light bezel", "Carbon", (p_fia.x - 0.4, 0.0, p_fia.z), (1.3, 3.8, 4.6), 0.35)
    box("FIA rain light core", "TailBrake", (p_fia.x - 1.65, 0.0, p_fia.z), (0.28, 2.5, 3.3), 0.15)

    # =========================================================================
    # Clean Sculpted Rear Plate Recess & Motorsport Emblem (ZERO KESTREL!)
    # =========================================================================
    p_plate = end(0.0, -7.8, -1, 0.45)
    box("Plate recess frame", "Smoked", (p_plate.x - 0.35, 0.0, -7.8), (1.05, 25.4, 7.2), 0.7)
    box("Plate backing", "Carbon", (p_plate.x - 1.35, 0.0, -7.8), (0.30, 24.1, 6.0), 0.25)
    # Subtle metallic plate bolts
    for s_b in (-1, 1):
        oval("Plate bolt", "Alloy", (p_plate.x - 1.72, s_b * 18.8, -7.8), (0.25, 0.42, 0.42), 8)

    def label(text, at, size, mat):
        font = bpy.data.curves.new(text, "FONT")
        font.body = text
        font.align_x = "CENTER"
        font.align_y = "CENTER"
        font.size = size * 0.01
        font.space_character = 1.42
        font.resolution_u = 3
        font.extrude = 0.0008
        font.bevel_depth = 0.00018
        font.bevel_resolution = 1
        o = bpy.data.objects.new(text, font)
        group.objects.link(o)
        o.location = Vector(at) * 0.01
        o.rotation_euler = (pi / 2, 0, -pi / 2)
        o.data.materials.append(bpy.data.materials[mat])
        bpy.context.view_layer.objects.active = o
        o.select_set(True)
        bpy.ops.object.convert(target="MESH")
        o.select_set(False)

    # Crisp clean SABLE registration text (low-poly ~900 tris instead of 6,160!)
    label("SABLE", (p_plate.x - 1.78, 0.0, -7.8), 8.2, "Ivory")

    # Clean sculpted geometric motorsport wing-emblem crest above the plate recess (NO KESTREL!)
    p_crest = end(0.0, 2.8, -1, 0.55)
    box("Rear emblem plinth", "Smoked", (p_crest.x - 0.25, 0.0, 2.8), (0.45, 7.8, 1.55), 0.25)
    for s_e in (-1, 1):
        line(
            f"Rear emblem wing {'L' if s_e > 0 else 'R'}", "Alloy",
            [
                (p_crest.x - 0.72, s_e * 0.35, 2.15),
                (p_crest.x - 0.78, s_e * 2.55, 3.10),
                (p_crest.x - 0.68, s_e * 6.40, 3.45),
            ],
            0.34, 6,
        )
        line(
            f"Rear emblem blade {'L' if s_e > 0 else 'R'}", "Alloy",
            [
                (p_crest.x - 0.72, s_e * 1.15, 2.05),
                (p_crest.x - 0.70, s_e * 4.80, 2.45),
            ],
            0.24, 6,
        )

    # =========================================================================
    # Front Intakes & Recessed 3D Multi-Element Projectors + DRL Headlamps
    # =========================================================================
    strip("Central intake", "Inlet", 1, -4.6, 4.6, lambda t: Z_ROCKER + 1.2 + 0.9 * (t / 4.2) ** 4, lambda t: 18.0 - 14.2 * (t / 4.62) ** 6, 0.65, 36)
    strip("Central intake surround", "Carbon", 1, -4.75, 4.75, lambda t: Z_ROCKER + 18.2 - 14.2 * (t / 4.78) ** 6, lambda t: 1.35, 1.05, 32)
    for j in range(4):
        strip(
            "Intake vane", "Carbon", 1, -4.25 + j * 0.22, 4.25 - j * 0.22,
            lambda t, _j=j: Z_ROCKER + 3.2 + 3.4 * _j + 1.1 * (t / 4.0) ** 2, lambda t: 0.78, 1.20, 24,
        )

    for s in (-1, 1):
        strip("Air curtain", "Inlet", 1, s * 4.8, s * 9.55, lambda t: Z_ROCKER + 2.2 + 4.5 * (t / 9.5) ** 2, lambda t: 1.2 + 23.0 * ease((abs(t) - 4.8) / 4.75), 1.05, 24)
        for j in range(3):
            strip(
                "Airfoil", "Carbon", 1, s * (5.55 + j * 0.75), s * 9.45,
                lambda t, _j=j: Z_ROCKER + 5.2 + 3.8 * _j + 5.5 * (t / 9.5) ** 3, lambda t: 0.95, 1.48, 16,
            )
        strip("Marker", "WhiteLED", 1, s * 7.45, s * 9.35, lambda t: -12.0 + 7.0 * ease((abs(t) - 7.45) / 2.0), lambda t: 0.68, 1.52, 10)

        # Recessed 3D Multi-Element Headlamps with Clear Glass Cover
        def lamp(u, v, d, _s=s):
            t_l = 3.25 + 7.45 * u
            x_l = 211.5 - 17.5 * u + (v - 0.5) * 28.5 * sqrt(max(0.0001, 1.0 - (2 * u - 1) ** 4))
            return top(x_l, t_l * _s) + top_normal(x_l, t_l * _s)*d*(1.-.54*ease((u-.62)/.34))

        # Outer black gasket + sculpted dark optical bucket floor + inner gunmetal shroud
        grid("Headlamp gasket", "Inlet", seq(0.0, 1.0, 22), seq(0.0, 1.0, 6), lambda u, v: lamp(u, v, 0.35), (0, 0, 1))
        grid("Headlamp inner bucket", "Smoked", seq(0.025, 0.975, 20), seq(0.04, 0.96, 6), lambda u, v: lamp(u, v, 0.58), (0, 0, 1))
        grid("Headlamp reflector shroud", "Gunmetal", seq(0.07, 0.93, 18), seq(0.10, 0.90, 5), lambda u, v: lamp(u, v, 0.78), (0, 0, 1))

        # 3 deep sculpted 3D circular/rectangular projector modules per headlamp
        for j in range(3):
            tj = 0.24 + j * 0.24
            # Metallic outer projector ring
            grid(
                "Projector ring", "Alloy", seq(-1, 1, 8), [0, 0.5, 1],
                lambda u, v, _tj=tj: lamp(_tj + 0.085 * u, 0.50 + 0.145 * (2 * v - 1) * sqrt(max(0.001, 1.0 - u ** 4)), 0.95 + 0.25 * sin(pi * v)),
                (0, 0, 1),
            )
            # Dark optical projector lens dome
            grid(
                "Projector dome", "Smoked", seq(-1, 1, 8), [0, 0.5, 1],
                lambda u, v, _tj=tj: lamp(_tj + 0.068 * u, 0.50 + 0.115 * (2 * v - 1) * sqrt(max(0.001, 1.0 - u ** 4)), 1.15 + 0.32 * sin(pi * v)),
                (0, 0, 1),
            )
            # Bright WhiteLED projector core
            grid(
                "Projector core", "WhiteLED", seq(-1, 1, 6), [0, 0.5, 1],
                lambda u, v, _tj=tj: lamp(_tj + 0.042 * u, 0.50 + 0.075 * (2 * v - 1) * sqrt(max(0.001, 1.0 - u ** 4)), 1.42 + 0.18 * sin(pi * v)),
                (0, 0, 1),
            )

        # Crisp double-blade LED DRL guides
        for v_g in (0.16, 0.85):
            line("Light guide", "WhiteLED", [lamp(u, v_g, 1.48) for u in seq(0.07, 0.90, 20)], 0.58, 6)
        line("Light guide tip", "WhiteLED", [lamp(0.90 + 0.04 * sin(pi * v), 0.16 + 0.69 * v, 1.48) for v in seq(0, 1, 6)], 0.58, 6)
        # Clear glossy outer headlamp Glass cover arching cleanly over the recessed optics!
        grid(
            "Headlamp outer glass", "Glass",
            seq(0.02, 0.98, 22), seq(0.02, 0.98, 7),
            lambda u, v: lamp(u, v, 1.88 + 0.32 * sin(pi * u) * sin(pi * v)),
            (0, 0, 1),
        )

    # =========================================================================
    # 06 Detail: Razor-Sharp Panel Shutlines, Weatherstripping, Mirrors, Wing
    # =========================================================================
    group = trim

    # Front hood-to-bumper transverse shutline across the nose
    hood_front_ts = seq(-2.46, 2.46, 20)
    shutline_ribbon(
        "Shutline | hood front",
        [top(214.0, t) for t in hood_front_ts],
        [top_normal(214.0, t) for t in hood_front_ts],
        half_w=0.38, lift=0.16,
    )

    # Rear deck-lid trailing shutline above taillight across center
    trunk_rear_ts = seq(-4.25, 4.25, 22)
    shutline_ribbon(
        "Shutline | trunk rear",
        [top(-214.5, t) for t in trunk_rear_ts],
        [top_normal(-214.5, t) for t in trunk_rear_ts],
        half_w=0.38, lift=0.16,
    )

    for s in (-1, 1):
        # 1. Hood side shutlines (cowl +84 to front nose +214)
        hood_xs = seq(84.0, 214.0, 26)
        hood_pts = [top(x, s * (3.36 - 0.90 * ease((x - 120.0) / 94.0))) for x in hood_xs]
        hood_nrms = [top_normal(x, s * (3.36 - 0.90 * ease((x - 120.0) / 94.0))) for x in hood_xs]
        shutline_ribbon(f"Shutline | bonnet {'L' if s > 0 else 'R'}", hood_pts, hood_nrms, half_w=0.38, lift=0.16)

        # 2. Front bumper-to-fender shutline (headlamp outer corner -> front wheel arch leading edge)
        fb_pts, fb_nrms = [], []
        p_hl_corner = top(197.0, s * 8.95)
        for u in seq(0.0, 1.0, 14):
            x_fb = 197.0 + (175.8 - 197.0) * u
            if u < 0.28:
                t_fb = 8.95 + (11.0 - 8.95) * (u / 0.28)
                fb_pts.append(top(x_fb, s * t_fb))
                fb_nrms.append(top_normal(x_fb, s * t_fb))
            else:
                v_f = (u - 0.28) / 0.72
                z_top_fb = top(x_fb, 11.0).z
                z_arch_fb = -16.0 + sqrt(max(1.0, ARCH_R ** 2 - (175.8 - 140.0) ** 2))
                z_fb = z_top_fb * (1.0 - v_f) + z_arch_fb * v_f
                fb_pts.append(flank(x_fb, z_fb, s))
                fb_nrms.append(flank_normal(x_fb, z_fb, s))
        shutline_ribbon(f"Shutline | front bumper {'L' if s > 0 else 'R'}", fb_pts, fb_nrms, half_w=0.38, lift=0.16)

        # 3. Rear deck / trunk lid side shutlines (rear glass corner -158 -> rear fascia -214.5)
        deck_xs = seq(-158.0, -214.5, 20)
        deck_pts = [top(x, s * (3.96 + 0.29 * ease((-x - 158.0) / 56.5))) for x in deck_xs]
        deck_nrms = [top_normal(x, s * (3.96 + 0.29 * ease((-x - 158.0) / 56.5))) for x in deck_xs]
        shutline_ribbon(f"Shutline | deck lid {'L' if s > 0 else 'R'}", deck_pts, deck_nrms, half_w=0.38, lift=0.16)

        # 4. Rear bumper-to-quarter-panel shutline (taillight outer corner -> rear wheel arch trailing edge)
        rb_pts, rb_nrms = [], []
        for u in seq(0.0, 1.0, 14):
            x_rb = -215.0 + (-166.2 - (-215.0)) * u
            z_rb = 16.5 * (1.0 - u) + (-5.5) * u + 1.8 * sin(pi * u)
            rb_pts.append(flank(x_rb, z_rb, s))
            rb_nrms.append(flank_normal(x_rb, z_rb, s))
        shutline_ribbon(f"Shutline | rear bumper {'L' if s > 0 else 'R'}", rb_pts, rb_nrms, half_w=0.38, lift=0.16)

        # 5. Four-door shutlines (Front A-pillar +68, Center B-pillar -14, Rear C-pillar -90)
        for label_d, x_d, base_d in [("front", 68.0, 66.0), ("mid", -14.0, -10.0), ("rear", -90.0, -76.0)]:
            d_pts, d_nrms = [], []
            for t in seq(7.12, 11.0, 10):
                d_pts.append(top(x_d, s * t))
                d_nrms.append(top_normal(x_d, s * t))
            for v in seq(0.06, 1.0, 18):
                z = top(x_d, 11.0).z * (1.0 - v) + (Z_ROCKER + 4.5) * v
                u_s = ease((v - 0.06) / 0.78) if x_d < -80.0 else ease(v)
                x_cur = x_d + (base_d - x_d) * u_s
                d_pts.append(flank(x_cur, z, s))
                d_nrms.append(flank_normal(x_cur, z, s))
            shutline_ribbon(f"Shutline | door {label_d} {'L' if s > 0 else 'R'}", d_pts, d_nrms, half_w=0.38, lift=0.16)

        # 6. Lower door-to-rocker sill shutline tying all 4 doors together
        sill_xs = seq(-76.0, 66.0, 28)
        shutline_ribbon(
            f"Shutline | sill {'L' if s > 0 else 'R'}",
            [flank(x, Z_ROCKER + 4.5, s) for x in sill_xs],
            [flank_normal(x, Z_ROCKER + 4.5, s) for x in sill_xs],
            half_w=0.38, lift=0.16,
        )

        # 7. Crisp roof rail ditch channels along panoramic glass roof edges
        roof_xs = seq(-156.0, 82.0, 32)
        shutline_ribbon(
            f"Roof ditch {'L' if s > 0 else 'R'}",
            [top(x, s * 3.96) for x in roof_xs],
            [top_normal(x, s * 3.96) for x in roof_xs],
            half_w=0.48, lift=0.14, mat="Smoked",
        )

        # 8. Crisp black DLO window weatherstripping & A/B/C pillar trim
        dlo_xs = seq(-135.5, 82.5, 54)
        top_trim, bot_trim = [], []
        for x in dlo_xs:
            rt = ease((-x - 98.0) / 38.0)
            t_hi = 4.28 + 1.54 * (rt ** 2)
            t_lo = 7.23 - 0.48 * (rt ** 2)
            top_trim.append(top(x, s * t_hi))
            bot_trim.append(top(x, s * t_lo))
        line("Window surround top", "Smoked", top_trim, 0.68, 6)
        line("Window surround bot", "Smoked", bot_trim, 0.62, 6)
        tip_join = [top(-135.5, s * t) for t in seq(5.82, 6.75, 5)]
        line("Window surround tip", "Smoked", tip_join, 0.65, 6)
        # Subtle dark satin beltline scraper accent beneath window trim
        line("Satin belt", "Gunmetal", [top(x, s * (7.34 - 0.48 * (ease((-x - 98.0) / 38.0) ** 2))) for x in dlo_xs], 0.42, 6)

        # Flush semi-hidden SU7 door handles with crisp dark surround pocket
        for x_h in (-68.0, 4.0):
            p = flank(x_h, 19.3 - .043*x_h, s)
            oval("Handle pocket", "Inlet", p + Vector((0, s * 0.08, 0)), (9.0, 0.65, 1.75), 14)
            oval("Flush pull", "Paint", p + Vector((0, s * 0.62, 0.08)), (8.2, 0.62, 1.22), 14)

        # Sculpted aerodynamic motorsport side mirror (carbon base plinth + dual-contour stalk + tapered housing)
        p_m = top(57.5, 7.75 * s)
        oval(f"Mirror plinth {'L' if s > 0 else 'R'}", "Carbon", p_m + Vector((0.0, s * 0.4, 0.1)), (6.5, 1.6, 1.3), 12)
        # Swept aero carbon mirror stalk
        line(
            f"Mirror stalk {'L' if s > 0 else 'R'}", "Carbon",
            [p_m + Vector((1.2, s * 0.5, 0.3)), (56.5, s * 96.5, p_m.z + 2.2), (55.0, s * 102.5, p_m.z + 4.8)],
            1.45, 8,
        )
        # Secondary lower aero stabilizer strut
        line(
            f"Mirror strut {'L' if s > 0 else 'R'}", "Carbon",
            [p_m + Vector((-2.5, s * 0.5, -0.3)), (54.5, s * 99.5, p_m.z + 3.0)],
            0.82, 6,
        )
        mz = p_m.z + 5.6
        # Sculpted carbon lower casing + painted upper aerodynamic cap + recessed glass + LED signal
        oval(f"Mirror lower {'L' if s > 0 else 'R'}", "Carbon", (54.2, 104.2 * s, mz - 0.2), (6.8, 11.8, 3.9), 18)
        oval(f"Mirror cap {'L' if s > 0 else 'R'}", "Paint", (54.8, 104.2 * s, mz + 1.55), (6.6, 11.6, 3.1), 18)
        oval(f"Mirror glass {'L' if s > 0 else 'R'}", "Alloy", (50.6, 104.2 * s, mz + 0.45), (2.8, 10.1, 3.2), 16)
        line(f"Mirror signal {'L' if s > 0 else 'R'}", "WhiteLED", [(59.7 + cos(t) * 1.8, s * (104.2 + 9.6 * sin(t)), mz + 0.3) for t in seq(0, 1.45, 10)], 0.28, 6)

        # Nose emblem crest, side markers, front fender carbon aero vent garnish
        for j in range(2):
            line("Crest", "Alloy", [top(209.0 - j * 2.2 - 3.8 * u, s * 0.37 * u) + Vector((0.2, 0, 0.48)) for u in seq(0, 1, 6)], 0.46, 6)
        # Continue the pointed rear lens onto the swept flank.
        def tail_tip(u, v):
            z = 17.4 + .8*u + v*4.05*(1.-u**2.5)
            if u < .5:
                t = 8.25 + 5.5*u
                return end(s*t,z,-1,.51) + Vector((0,.57*s*ease(u*2),0))
            return flank(X_REAR+37*(u-.5),z,s) + Vector((0,.57*s,0))
        grid("Rear lamp | wrap", "Smoked", seq(0,1,24), seq(-1,1,5), tail_tip, (-1,s,0))
        line("Side marker rear", "TailLens", [tail_tip(u,-.15)+Vector((-.22,.41*s,0))
             for u in seq(.01,.91,25)], .64, 6)
        line("Side marker front", "Flame", [flank(x, 8.0, s) for x in seq(178.0, 189.0, 8)], 0.48, 6)
        # A tapered carbon air extractor follows the pressed recess, with a
        # raised surround, recessed throat and a floating satin separator.
        def vent_point(u, v, lift):
            x = 71.8 + 28.6*u - 4.5*v*u
            z = 24.2 - 1.0*u - (9.5 - 6.6*u)*v
            return flank(x,z,s) + Vector((0, s*lift, 0))
        grid("Fender | throat", "Inlet", seq(0,1,15), seq(0,1,7),
             lambda u,v: vent_point(u,v,.54), (0,s,0))
        for edge in (0.,1.):
            grid("Fender | return", "Carbon", seq(0,1,15), [0.,.45,1.],
                 lambda u,v: vent_point(u,edge+(2*edge-1)*.12*v, .55+1.1*sin(pi*v)-.74*v), (0,s,0))
            line("Fender | end lip", "Carbon", [vent_point(edge,v,.64) for v in seq(0,1,10)], .54, 6)
        line("Fender | air blade", "Gunmetal", [vent_point(u,.38,1.05) for u in seq(.03,.91,16)], .47, 6)
        # Lower side intake tapers to a bright edge below the rear door.
        def intake(u, v):
            x = 66.0 - u*134.0 - 3.0*v
            z = -21.5 - .034*x - v*(6.2-4.8*u)
            return flank(x,z,s) + Vector((0,s*(.72 + 1.15*v*v),0))
        grid("Sill | air channel", "Carbon", seq(0,1,32), [0,.35,.8,1], intake, (0,s,0))
        line("Sill | lower blade", "Gunmetal", [intake(u,1) for u in seq(0,1,32)], .42, 6)

        # 9. Crisp fuel / charge port door on LEFT rear quarter (s > 0 -> visible in side & rear 3/4 shots!)
        if s > 0:
            def signed(v):
                return (1.0 if v > 0 else -1.0) * sqrt(abs(v))
            cp_ts = seq(0.0, tau, 28)
            cp_pts = [flank(-173.0 + 8.5 * signed(cos(t)), 16.5 + 6.2 * signed(sin(t)), s) for t in cp_ts]
            cp_nrms = [flank_normal(-173.0 + 8.5 * signed(cos(t)), 16.5 + 6.2 * signed(sin(t)), s) for t in cp_ts]
            shutline_ribbon("Shutline | charge port", cp_pts, cp_nrms, half_w=0.35, lift=0.16)

    # =========================================================================
    # Crisp Twin-Pylon Carbon Rear Wing with Gurney Flap, Brackets & Beveled Endplates
    # Preserves all 7 REQUIRED_WING_OBJECTS names verified by ExportSable.py!
    # =========================================================================
    WING_HALF_SPAN = 75.5  # 151 cm span (assertive GT motorsport presence inside 197 cm body width)

    def wing_blade_pt(u_span: float, th: float) -> Vector:
        y = u_span * WING_HALF_SPAN
        r2 = u_span * u_span
        x_le = -184.0 - 3.2 * r2
        chord = 29.5 - 2.6 * r2
        z_le = 48.2 + 1.3 * r2
        aoa_rise = 4.6 + 0.7 * r2
        s_c = 0.5 * (1.0 + cos(th))
        thick = 2.75 * (0.2969 * sqrt(max(1e-5, s_c)) - 0.126 * s_c - 0.3516 * s_c ** 2 + 0.2843 * s_c ** 3 - 0.1015 * s_c ** 4)
        camber = 1.25 * sin(pi * s_c)
        sign_side = 1.0 if sin(th) >= 0 else -1.0
        # Add crisp raised Gurney flap right at upper trailing edge (s_c > 0.94, upper surface)
        gurney = 1.35 * ease((s_c - 0.92) / 0.08) if sign_side > 0 else 0.0
        x = x_le - s_c * chord
        z = z_le + s_c * aoa_rise - camber + sign_side * thick + gurney
        return Vector((x, y, z))

    grid(
        "Rear wing | blade", "Carbon",
        seq(-1.0, 1.0, 32), seq(0.0, tau, 28)[:-1],
        wing_blade_pt, (0, 0, 1), smooth=True, closed=True,
    )

    for s in (-1, 1):
        t_deck = 2.15 * s
        p_deck_f = top(-186.0, t_deck)
        p_deck_r = top(-201.0, t_deck)
        z_deck = 0.5 * (p_deck_f.z + p_deck_r.z)

        # Sculpted aerodynamic twin carbon pylons
        def pylon_pt(u_h: float, th: float, _s=s, _zd=z_deck) -> Vector:
            z_base = _zd - 0.5
            z_top = 48.35
            z = z_base + u_h * (z_top - z_base)
            # Swept motorsport pylon profile
            x_center = -194.0 - 4.5 * (u_h ** 1.35)
            half_len = 7.4 - 2.2 * u_h
            half_thk = 1.45 - 0.32 * u_h
            y_center = _s * (32.0 + 2.0 * u_h)
            return Vector((x_center + half_len * cos(th), y_center + half_thk * sin(th), z))

        grid(
            f"Rear wing | pylon {'L' if s > 0 else 'R'}", "Carbon",
            seq(0.0, 1.0, 10), seq(0.0, tau, 18)[:-1],
            pylon_pt, (0, s, 0), smooth=True, closed=True,
        )

        # Flush deck mounting plinth + machined Alloy mounting brackets & bolts
        plinth_c = Vector((-194.0, s * 32.0, z_deck + 0.15))
        oval(f"Rear wing | plinth {'L' if s > 0 else 'R'}", "Smoked", plinth_c, (9.4, 3.0, 1.05), 14)
        # Upper machined Alloy clevis bracket where pylon joins wing blade underside
        box(f"Rear wing | bracket {'L' if s > 0 else 'R'}", "Alloy", (-198.2, s * 34.0, 47.9), (5.8, 1.85, 1.15), 0.25)
        for bx in (-200.5, -195.8):
            oval(f"Rear wing | bolt {'L' if s > 0 else 'R'}", "Alloy", (bx, s * 32.0, z_deck + 1.05), (0.62, 0.62, 0.35), 8)

        # Sharper beveled motorsport carbon wing endplate (watertight, crisp GT race silhouette)
        def endplate_shell(u_c: float, v_c: float, _s=s):
            x_front_ep = -180.5
            x_rear_ep = -219.5
            x = x_front_ep + u_c * (x_rear_ep - x_front_ep)
            # Crisp raked race endplate extending cleanly below & above airfoil
            z_bot = 44.5 + 3.4 * (u_c ** 1.15)
            z_top = 49.4 + 6.4 * (u_c ** 0.85)
            z_mid = 0.5 * (z_bot + z_top)
            cap = (sin(pi * u_c)) ** 0.18 if 0.0 < u_c < 1.0 else 0.0
            z_half = 0.41 * (z_top - z_bot) * cap
            y_base = _s * (WING_HALF_SPAN + 0.75)
            # Beveled edge profile (flatter main plate with sharp chamfered perimeter)
            cs = cos(v_c)
            sn = sin(v_c)
            bevel_y = (1.0 if cs >= 0 else -1.0) * (abs(cs) ** 0.55)
            bevel_z = (1.0 if sn >= 0 else -1.0) * (abs(sn) ** 0.75)
            thk = 0.92 * cap
            return Vector((x, y_base + _s * thk * bevel_y, z_mid + z_half * bevel_z))

        ep_us = [0.0, 0.015, 0.05] + seq(0.12, 0.88, 12) + [0.95, 0.985, 1.0]
        grid(
            f"Rear wing | endplate {'L' if s > 0 else 'R'}", "Carbon",
            ep_us, seq(0.0, tau, 16)[:-1],
            endplate_shell, (0, s, 0), smooth=True, closed=True,
        )

    # =========================================================================
    # 03 Cabin (lean, clean silhouette inside tinted glazing)
    # =========================================================================
    group = cabin
    box("Dashboard", "Carbon", (68.0, 0.0, 19.0), (16.0, 65.0, 6.5), 3.0)
    box("Dash screen", "Smoked", (51.0, 0.0, 28.0), (1.4, 18.0, 8.5), 0.8)
    box("Centre console", "Smoked", (10.0, 0.0, 2.0), (48.0, 12.0, 12.0), 3.0)
    box("Parcel shelf", "Carbon", (-122.0, 0.0, 29.0), (24.0, 60.0, 4.5), 2.5)
    box("Carpet", "Inlet", (0.0, 0.0, -26.0), (98.0, 78.0, 4.5), 0.0)
    for s in (-1, 1):
        box("Door card", "Carbon", (-4.0, 83.0 * s, 0.0), (90.0, 4.0, 27.0), 0.0)
        for row in (-6.0, -76.0):
            y = 38.0 * s
            box("Seat", "Rubber", (row + 16.0, y, -12.0), (22.0, 22.0, 6.0), 3.5)
            box("Bolster", "Carbon", (row, y, 15.0), (7.5, 23.0, 26.0), 4.0)
            box("Head restraint", "Rubber", (row - 4.0, y, 47.0 if row > -30 else 43.0), (6.5, 13.0, 8.5), 3.0)
            for dy in (-1, 1):
                oval("Seat wing", "Rubber", (row + 4.0, y + dy * 17.0, 17.0), (7.5, 4.8, 21.0), 12)
        line("Pillar", "Carbon", [(-14.0, s * 79.0, 32.0), (-14.0, s * 61.0, 72.0)], 1.8, 8)
    line("Steering wheel", "Smoked", [(40.0 - 4.5 * sin(t), 38.0 + 16.0 * cos(t), 24.0 + 15.0 * sin(t)) for t in seq(0, tau, 28)], 1.75, 8)
    line("Column", "Carbon", [(68.0, 38.0, 12.0), (41.0, 38.0, 24.0)], 3.8, 6)
    box("Steering boss", "Rubber", (40.0, 38.0, 24.0), (3.8, 13.0, 3.8), 1.8)

    # =========================================================================
    # 04 Wheels & 05 Brakes (Refined GT7 Craft on EXACT Fixed Pivots!)
    # =========================================================================
    # Each wheel uses 5 clean materials: Rubber, Gunmetal, Alloy, Carbon, Inlet
    # Each brake uses 2 clean materials: Caliper, Gunmetal
    # Exact tire radius = 34.00 cm -> ground contact at -16 - 34 = -50.00 cm!
    for corner in ("FL", "FR", "RL", "RR"):
        s = 1.0 if corner.endswith("L") else -1.0  # +1 = +Y outboard (Left), -1 = -Y outboard (Right)
        wcol = bpy.data.collections[f"04  Wheel {corner}"]
        bcol = bpy.data.collections[f"05  Brake {corner}"]
        wpiv = bpy.data.objects[f"Wheel {corner} | Pivot"]
        bpiv = bpy.data.objects[f"Brake {corner} | Pivot"]

        # Helper to build revolved rings around local Y axis (outboard = +s*Y)
        def revolve(name, mat, prof_yr, n_seg=48, col=wcol, piv=wpiv, smooth=True):
            # prof_yr: list of (y_outboard_cm, radius_cm)
            pts = []
            for y_o, r_c in prof_yr:
                for k in range(n_seg):
                    th = tau * k / n_seg
                    pts.append(Vector((r_c * cos(th), s * y_o, r_c * sin(th))))
            faces = []
            for i in range(len(prof_yr) - 1):
                for k in range(n_seg):
                    kn = (k + 1) % n_seg
                    a = i * n_seg + k
                    b = i * n_seg + kn
                    c = (i + 1) * n_seg + kn
                    d = (i + 1) * n_seg + k
                    faces.append((a, d, c, b) if s > 0 else (a, b, c, d))
            return mesh(name, mat, pts, faces, smooth=smooth, target_col=col, parent=piv)

        # 1. Tire: realistic rounded shoulder, 4 circumferential tread grooves, sidewall rubber band relief
        # Exact outer radius = 34.00 cm at tread crown, width y_out = -15.5..+15.6 cm
        tire_prof = [
            # Inner bead & inner sidewall
            (-14.8, 24.0),
            (-15.35, 26.2),
            (-15.55, 29.0),
            (-15.10, 31.6),
            (-13.80, 33.25),
            (-11.80, 33.92),
            # Tread with 4 subtle circumferential rain grooves (exact 34.00 cm crown!)
            (-9.20, 34.00), (-8.50, 33.62), (-7.80, 34.00),
            (-3.60, 34.00), (-2.90, 33.62), (-2.20, 34.00),
            ( 2.20, 34.00), ( 2.90, 33.62), ( 3.60, 34.00),
            ( 7.80, 34.00), ( 8.50, 33.62), ( 9.20, 34.00),
            # Outboard rounded shoulder & sculpted sidewall with subtle rim-protector rib
            (11.80, 33.92),
            (13.80, 33.25),
            (15.10, 31.65),
            (15.62, 29.20),   # Full natural sidewall bulge
            (15.48, 27.60),   # Subtle sidewall design band recess
            (15.68, 26.75),   # Sidewall shoulder accent ridge
            (15.40, 25.35),   # Rim protector flange lip
            (14.95, 24.30),   # Bead seat
        ]
        revolve(f"Tire {corner}", "Rubber", tire_prof, n_seg=48)

        # Subtle dark circumferential groove accents on outboard sidewall band
        revolve(f"Sidewall band {corner}", "Carbon", [(15.56, 28.05), (15.58, 27.35)], n_seg=44)

        # 2. Wheel Rim Barrel, Diamond-Cut Outer Lip & Deep Concave Center Hub Bowl
        # Diamond-cut Alloy outer lip
        revolve(f"Rim lip {corner}", "Alloy", [
            (14.95, 24.35), (15.42, 24.15), (15.50, 23.55), (15.05, 23.10),
        ], n_seg=48)
        # Gunmetal outer barrel step & inner flange
        revolve(f"Rim barrel outer {corner}", "Gunmetal", [
            (15.05, 23.10), (13.40, 22.45), (11.20, 22.25),
        ], n_seg=40)
        # Dark Carbon deep inner barrel & back close
        revolve(f"Rim barrel inner {corner}", "Carbon", [
            (11.20, 22.25), (-14.80, 22.40), (-14.80, 24.00),
        ], n_seg=36)
        # Deep concave forged center hub bowl (sweeping inward from y=13.5 down to y=9.8)
        revolve(f"Hub bowl {corner}", "Gunmetal", [
            (11.8, 9.6), (11.2, 8.6), (9.8, 7.6), (9.8, 4.1), (12.2, 3.8), (12.6, 3.4),
        ], n_seg=32)
        # Center cap (Carbon face + machined Alloy trim ring)
        revolve(f"Center cap ring {corner}", "Alloy", [
            (12.6, 3.45), (13.05, 3.35), (13.10, 2.75), (12.85, 2.65),
        ], n_seg=24)
        revolve(f"Center cap {corner}", "Carbon", [
            (12.85, 2.65), (12.95, 1.40), (12.98, 0.05),
        ], n_seg=20)

        # 5 Sculpted 3D Hex Lug Nuts (Alloy) seated in recessed dark lug pockets (Inlet)
        for k_lug in range(5):
            ang = tau * k_lug / 5.0 + tau / 10.0
            r_lug = 5.85
            lx, lz = r_lug * cos(ang), r_lug * sin(ang)
            # Dark recessed lug pocket
            pocket_pts = []
            for y_p, r_p in [(9.82, 1.25), (10.55, 1.15)]:
                for j in range(10):
                    th = tau * j / 10.0
                    pocket_pts.append(Vector((lx + r_p * cos(th), s * y_p, lz + r_p * sin(th))))
            p_faces = []
            for j in range(10):
                jn = (j + 1) % 10
                p_faces.append((j, 10 + j, 10 + jn, jn) if s > 0 else (j, jn, 10 + jn, 10 + j))
            mesh(f"Lug pocket {corner} {k_lug}", "Inlet", pocket_pts, p_faces, smooth=False, target_col=wcol, parent=wpiv)

            # 6-sided hex Alloy lug bolt
            hex_pts = []
            for y_h, r_h in [(9.90, 0.96), (11.55, 0.92), (11.75, 0.65), (11.75, 0.02)]:
                for j in range(6):
                    th = tau * j / 6.0
                    hex_pts.append(Vector((lx + r_h * cos(th), s * y_h, lz + r_h * sin(th))))
            h_faces = []
            for ring_i in range(3):
                for j in range(6):
                    jn = (j + 1) % 6
                    a = ring_i * 6 + j
                    b = ring_i * 6 + jn
                    c = (ring_i + 1) * 6 + jn
                    d = (ring_i + 1) * 6 + j
                    h_faces.append((a, d, c, b) if s > 0 else (a, b, c, d))
            mesh(f"Lug nut {corner} {k_lug}", "Alloy", hex_pts, h_faces, smooth=False, target_col=wcol, parent=wpiv)

        # 3. Concave Forged 5x2 Split Y-Spokes (Gunmetal sculpted body + Alloy diamond-cut face)
        for k_pair in range(5):
            base_ang = tau * k_pair / 5.0
            for arm in (-1.0, 1.0):
                def spoke_pt(u, w, depth_off, _ba=base_ang, _arm=arm):
                    # u in [0,1] from hub r=8.0 to outer rim barrel r=22.9
                    r = 7.8 + 15.1 * u
                    # Y-split widens smoothly from narrow hub root to distinct split rim prongs
                    ang = _ba + _arm * (0.095 + 0.175 * (u ** 1.15))
                    # Concave sweep from deep hub (y=11.0) out to crisp rim lip (y=14.95)
                    y_face = 10.9 + 4.05 * (u ** 0.82) - 0.55 * sin(pi * u) + depth_off
                    half_w = 1.28 - 0.36 * u + 0.38 * (u ** 4)
                    # Cross vector perpendicular to radial direction in XZ plane
                    rad = Vector((cos(ang), 0.0, sin(ang)))
                    tan = Vector((-sin(ang), 0.0, cos(ang)))
                    return rad * r + tan * ((2.0 * w - 1.0) * half_w) + Vector((0.0, s * y_face, 0.0))

                # Diamond-cut machined Alloy front face of each spoke
                grid(
                    f"Spoke face {corner}", "Alloy",
                    seq(0.0, 1.0, 7), [0.15, 0.5, 0.85],
                    lambda u, w: spoke_pt(u, w, 0.14 + 0.16 * sin(pi * w)),
                    (0, s, 0), smooth=True, target_col=wcol, parent=wpiv,
                )
                # Gunmetal sculpted spoke bevels & deep side flanks (clearing caliper at y=9.5!)
                for side_w in (0.0, 1.0):
                    sw_dir = 1.0 if side_w > 0.5 else -1.0
                    grid(
                        f"Spoke flank {corner}", "Gunmetal",
                        seq(0.0, 1.0, 7), [0.0, 0.4, 1.0],
                        lambda u, v, _sw=side_w, _sd=sw_dir: spoke_pt(
                            u, _sw + _sd * (0.08 * v), 0.14 - 1.65 * v
                        ),
                        (0, -s, 0), smooth=False, target_col=wcol, parent=wpiv,
                    )

        # 4. Cross-Drilled & Vented Metallic Brake Rotor (rotates with wheel at y=3.6..5.7 cm)
        revolve(f"Rotor face {corner}", "Alloy", [
            (5.65, 19.6), (5.65, 10.8),
        ], n_seg=36, smooth=False)
        revolve(f"Rotor back {corner}", "Gunmetal", [
            (3.60, 10.8), (3.60, 19.6),
        ], n_seg=32, smooth=False)
        revolve(f"Rotor rim {corner}", "Inlet", [
            (5.65, 19.6), (5.05, 19.6), (5.05, 18.8), (4.20, 18.8), (4.20, 19.6), (3.60, 19.6),
        ], n_seg=32, smooth=False)
        # Rotor central hat bell (Gunmetal)
        revolve(f"Rotor hat {corner}", "Gunmetal", [
            (5.65, 10.8), (8.20, 10.2), (9.60, 9.2), (9.60, 5.0),
        ], n_seg=24, smooth=True)

        # Clean radial cross-drilled dimple rows on outboard rotor face (12 rows x 3 holes = 36 crisp dimples)
        dimple_verts, dimple_faces = [], []
        for k_row in range(12):
            base_a = tau * k_row / 12.0
            for j_d in range(3):
                r_d = 12.6 + j_d * 2.55
                a_d = base_a + j_d * 0.055
                cx, cz = r_d * cos(a_d), r_d * sin(a_d)
                v0 = len(dimple_verts)
                dimple_verts.append(Vector((cx, s * 5.71, cz)))
                for m_d in range(6):
                    th = tau * m_d / 6.0
                    dimple_verts.append(Vector((cx + 0.44 * cos(th), s * 5.71, cz + 0.44 * sin(th))))
                for m_d in range(6):
                    mn = (m_d + 1) % 6
                    dimple_faces.append((v0, v0 + 1 + mn, v0 + 1 + m_d) if s > 0 else (v0, v0 + 1 + m_d, v0 + 1 + mn))
        mesh(f"Rotor cross-drills {corner}", "Inlet", dimple_verts, dimple_faces, smooth=False, target_col=wcol, parent=wpiv)

        # 5. Sculpted 6-Piston Monoblock Performance Caliper (05 Brake *, stationary with upright!)
        # Positioned neatly at x_local = [-20.5, -11.8], y_local = [5.85, 9.40] clearing rotor (5.65) and spokes (10.3+)
        def caliper_pt(u, w, d_in):
            t_c = 2.0 * u - 1.0  # angular arc [-1, +1]
            e_c = 2.0 * w - 1.0  # radial [-1, +1]
            ang = t_c * (0.48 - 0.06 * (e_c ** 4))
            rad = 16.5 + e_c * (3.65 + 0.30 * cos(2.0 * pi * t_c))
            crown = 0.55 * (t_c ** 6) + 0.45 * (e_c ** 4)
            y_c = 9.28 - crown - d_in
            return Vector((-cos(ang) * rad, s * y_c, sin(ang) * rad))

        # Outboard face
        grid(
            f"Caliper body {corner}", "Caliper",
            seq(0.0, 1.0, 14), seq(0.0, 1.0, 7),
            lambda u, w: caliper_pt(u, w, 0.0),
            (0, s, 0), smooth=True, target_col=bcol, parent=bpiv,
        )
        # Side & top/bottom returns straddling rotor cleanly
        for edge in (0.0, 1.0):
            grid(
                f"Caliper rim {corner}", "Caliper",
                seq(0.0, 1.0, 14), [0.0, 1.0],
                lambda u, v, _e=edge: caliper_pt(u, _e, 3.4 * v),
                (-1 if edge > 0.5 else 1, 0, 0), smooth=False, target_col=bcol, parent=bpiv,
            )
            grid(
                f"Caliper cap {corner}", "Caliper",
                seq(0.0, 1.0, 7), [0.0, 1.0],
                lambda u, v, _e=edge: caliper_pt(_e, u, 3.4 * v),
                (0, 0, 1 if edge > 0.5 else -1), smooth=False, target_col=bcol, parent=bpiv,
            )
        # 2 machined Gunmetal caliper bridge bolts + recessed hardware accents (ZERO KESTREL!)
        for u_b in (0.20, 0.80):
            pb = caliper_pt(u_b, 0.52, -0.05)
            oval(f"Caliper bolt {corner}", "Gunmetal", pb, (0.85, 0.35, 0.85), 10, target_col=bcol, parent=bpiv)
        # Central dark machined bridge accent slot
        grid(
            f"Caliper bridge {corner}", "Gunmetal",
            seq(0.35, 0.65, 5), seq(0.32, 0.68, 3),
            lambda u, w: caliper_pt(u, w, -0.08),
            (0, s, 0), smooth=False, target_col=bcol, parent=bpiv,
        )

    # =========================================================================
    # Blend split panel edges across body, flanks, and bumpers for glass-smooth
    # automotive reflections across patch boundaries!
    # =========================================================================
    # Roll the lower tail forward as one assembly so the fascia, fins,
    # shutlines and optical pieces stay registered through the curvature.
    for obj in [*skin.objects, *lights.objects, *trim.objects]:
        if obj.type != "MESH" or obj.name.startswith("Rear wing"):
            continue
        for vertex in obj.data.vertices:
            x, y, z = vertex.co * 100
            # Carry the entire lamp and bumper assembly forward with the
            # nose, leaving the axle and the arch cut-out invariant.
            vertex.co.x += .068 * ease((x-179)/45)
            aft = ease((-x - 171) / 45)
            if aft:
                roll = ease((10-z)/45)
                vertex.co.x += .01 * aft * (8.2*roll + 2.6*ease((z-21)/12))
                vertex.co.y *= 1 - aft*.052*roll
        obj.data.update()
    seams = defaultdict(list)
    for o in [*skin.objects, *lights.objects]:
        if not o.name.startswith(("Fastback", "Pressed flank", "Bumper Front", "Bumper Rear")):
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
    if args.export_glb or args.export_fbx:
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
