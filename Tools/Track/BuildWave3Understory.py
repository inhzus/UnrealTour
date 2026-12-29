"""Blender 5.3 headless script: build 3 opaque 3D Nanite forest understory & ground-cover meshes
for Track 1.0 Wave 3 (zero alpha-masking overdraw, zero WPO, bCastShadow=false):

  1. SM_ArchKit_Understory_FernClump     (~1.65 m dia, 26 arched pinnate bracken fern fronds, 35-72 cm tall)
  2. SM_ArchKit_Understory_LowShrub      (~2.15 m dia, multi-stem woody undergrowth bush with 136 broad leaves, 55-112 cm tall)
  3. SM_ArchKit_Understory_LeafLitterPad (~2.70 m dia, undulating woodland duff + fallen leaves + dead twigs, 4-16 cm tall)

Every vertex carries:
  - Radial-blended upward-biased normal (prevents harsh faceted shading & TSR sparkle)
  - Vertex color: R = root-to-tip contact AO (0.34..1.00), G = color variation seed, B = material kind tag
      * B = 0.00 : woodland fern frond
      * B = 0.45 : low undergrowth shrub foliage
      * B = 0.85 : woody stem / dead fallen twig
      * B = 1.00 : forest floor fallen leaf / pine-needle duff litter
  - UV0 = (height/radial t in [0..1], variation seed in [0..1])

Run via:
    & 'C:\\Program Files\\Blender Foundation\\Blender 5.3\\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildWave3Understory.py
"""

from math import cos, pi, sin, sqrt
from pathlib import Path
from random import Random

import bpy
from mathutils import Vector


OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Wave3Understory"
OUT_DIR.mkdir(parents=True, exist_ok=True)
UP = Vector((0.0, 0.0, 1.0))


class UnderstoryMesh:
    def __init__(self, seed: int):
        self.rng = Random(seed)
        self.verts: list[Vector] = []
        self.faces: list[tuple[int, ...]] = []
        self.uvs: list[tuple[float, float]] = []
        self.normals: list[Vector] = []
        self.vcols: list[tuple[float, float, float, float]] = []

    def _blended_normal(self, pos_xy: tuple[float, float], fwd: Vector, t: float, up_bias: float = 0.68) -> Vector:
        rx, ry = pos_xy
        rlen = sqrt(rx * rx + ry * ry)
        rad = Vector((rx / rlen, ry / rlen, 0.0)) if rlen > 1e-4 else fwd
        outward = (rad * 0.55 + fwd * 0.45).normalized()
        w_out = (1.0 - up_bias) * (0.70 + 0.30 * t)
        return (UP * (1.0 - w_out) + outward * w_out).normalized()

    @staticmethod
    def _ao(t: float, lo: float = 0.34) -> float:
        return max(0.0, min(1.0, lo + (1.0 - lo) * (max(0.0, min(1.0, t)) ** 0.58)))

    def _push(self, p: Vector, uv: tuple[float, float], n: Vector, vc: tuple[float, float, float, float]) -> int:
        idx = len(self.verts)
        self.verts.append(p)
        self.uvs.append(uv)
        self.normals.append(n)
        self.vcols.append(vc)
        return idx

    # ------------------------------------------------------------------ 1. Pinnate Woodland Fern Frond
    def add_fern_frond(
        self,
        root_xy: tuple[float, float],
        yaw: float,
        length: float,
        arch_h: float,
        width: float,
        palette: float,
    ) -> None:
        """Arched pinnate bracken/woodland fern frond with central rachis + 7 paired angled leaflets."""
        dx, dy = cos(yaw), sin(yaw)
        fwd = Vector((dx, dy, 0.0))
        side = Vector((-dy, dx, 0.0))
        root = Vector((root_xy[0], root_xy[1], -0.02))

        def spine_pt(t: float) -> Vector:
            # Smooth outward arch rising rapidly then gracefully curving over toward tip
            dist = length * (t ** 0.92)
            z = arch_h * (1.35 * t - 0.85 * t * t)
            return root + fwd * dist + UP * max(-0.01, z)

        # Central rachis ribbon (4 segments)
        prev_l = prev_r = -1
        for si in range(5):
            t = si / 4.0
            c = spine_pt(t)
            hw = 0.008 * (1.0 - 0.72 * t)
            n = self._blended_normal((c.x, c.y), fwd, t, up_bias=0.72)
            vc = (self._ao(t), palette, 0.0, 1.0)
            il = self._push(c - side * hw, (t, palette), n, vc)
            ir = self._push(c + side * hw, (t, palette), n, vc)
            if prev_l >= 0:
                self.faces.append((prev_l, prev_r, ir, il))
            prev_l, prev_r = il, ir

        # 7 pairs of angled tapered pinnae leaflets along the frond spine
        n_pairs = 7
        for pi_idx in range(n_pairs):
            t = 0.16 + 0.76 * (pi_idx / float(n_pairs - 1))
            base = spine_pt(t)
            # Envelope widest near t=0.35, tapering smoothly to tip
            env = sin(pi * ((t - 0.06) / 0.96)) ** 0.72
            pin_len = width * 0.50 * max(0.22, env)
            pin_w = 0.038 * max(0.35, env)
            for sgn in (-1.0, 1.0):
                pdir = (side * (sgn * 0.86) + fwd * 0.50).normalized()
                pperp = (fwd * 0.86 - side * (sgn * 0.50)).normalized()
                p0 = base
                p1 = base + pdir * (pin_len * 0.52) + UP * (0.022 * env)
                p2 = base + pdir * pin_len - UP * (0.014 * env)
                n0 = self._blended_normal((p0.x, p0.y), pdir, t, up_bias=0.72)
                n1 = self._blended_normal((p1.x, p1.y), pdir, min(1.0, t + 0.12), up_bias=0.72)
                n2 = self._blended_normal((p2.x, p2.y), pdir, min(1.0, t + 0.22), up_bias=0.72)
                vc0 = (self._ao(t), palette, 0.0, 1.0)
                vc1 = (self._ao(min(1.0, t + 0.12)), palette, 0.0, 1.0)
                vc2 = (self._ao(min(1.0, t + 0.24)), palette, 0.0, 1.0)
                a0 = self._push(p0 - pperp * (pin_w * 0.38), (t, palette), n0, vc0)
                a1 = self._push(p0 + pperp * (pin_w * 0.38), (t, palette), n0, vc0)
                b0 = self._push(p1 - pperp * (pin_w * 0.52), (min(1.0, t + 0.12), palette), n1, vc1)
                b1 = self._push(p1 + pperp * (pin_w * 0.52), (min(1.0, t + 0.12), palette), n1, vc1)
                tip = self._push(p2, (min(1.0, t + 0.22), palette), n2, vc2)
                self.faces.append((a0, a1, b1, b0))
                self.faces.append((b0, b1, tip))

    def build_fern_clump(self) -> None:
        """~1.65 m diameter woodland fern clump with 26 layered arching fronds."""
        sub_centers = [(0.0, 0.0), (0.24, 0.16), (-0.22, 0.19), (0.12, -0.25), (-0.20, -0.18)]
        for i in range(26):
            cx, cy = sub_centers[i % len(sub_centers)]
            ang = i * 2.3999632 + self.rng.uniform(-0.32, 0.32)
            rad = self.rng.uniform(0.03, 0.16)
            rx = cx + cos(ang) * rad
            ry = cy + sin(ang) * rad
            yaw = ang + self.rng.uniform(-0.45, 0.45)
            # Outer fronds longer & lower; inner fronds slightly shorter & more upright
            outer = (i >= 10)
            length = self.rng.uniform(0.48, 0.78) if outer else self.rng.uniform(0.36, 0.58)
            arch_h = self.rng.uniform(0.34, 0.56) if outer else self.rng.uniform(0.44, 0.72)
            width = length * self.rng.uniform(0.36, 0.48)
            pal = self.rng.uniform(0.06, 0.92)
            self.add_fern_frond((rx, ry), yaw, length, arch_h, width, pal)

    # ------------------------------------------------------------------ 2. Low Woodland Shrub
    def add_twig(self, p0: Vector, p1: Vector, r0: float, r1: float, palette: float, kind_tag: float = 0.85) -> None:
        """Low-poly 4-sided tapered woody branch or fallen twig."""
        d = p1 - p0
        if d.length < 1e-4:
            return
        axis = d.normalized()
        ref = Vector((1.0, 0.0, 0.0)) if abs(axis.z) > 0.9 else UP
        u = axis.cross(ref).normalized()
        v = axis.cross(u).normalized()
        ring0, ring1 = [], []
        for k in range(4):
            a = k * (0.5 * pi)
            off = u * cos(a) + v * sin(a)
            n = (off * 0.6 + UP * 0.4).normalized()
            ring0.append(self._push(p0 + off * r0, (0.15, palette), n, (self._ao(0.18), palette, kind_tag, 1.0)))
            ring1.append(self._push(p1 + off * r1, (0.72, palette), n, (self._ao(0.68), palette, kind_tag, 1.0)))
        for k in range(4):
            kn = (k + 1) % 4
            self.faces.append((ring0[k], ring0[kn], ring1[kn], ring1[k]))

    def add_shrub_leaf(self, center: Vector, yaw: float, pitch: float, length: float, width: float, h_norm: float, palette: float, kind_tag: float = 0.45) -> None:
        """Diamond-ovate opaque 3D leaf blade (2 tris -> crisp silhouette, zero alpha overdraw)."""
        cp, sp = cos(pitch), sin(pitch)
        cy, sy = cos(yaw), sin(yaw)
        fwd = Vector((cy * cp, sy * cp, sp)).normalized()
        side = Vector((-sy, cy, 0.0)).normalized()
        n = self._blended_normal((center.x, center.y), fwd, h_norm, up_bias=0.62)
        p0 = center
        p_l = center + fwd * (length * 0.48) - side * (width * 0.50) + UP * (length * 0.08)
        p_r = center + fwd * (length * 0.48) + side * (width * 0.50) + UP * (length * 0.08)
        p_t = center + fwd * length - UP * (length * 0.06)
        ao0 = self._ao(max(0.05, h_norm - 0.12))
        ao1 = self._ao(h_norm)
        ao2 = self._ao(min(1.0, h_norm + 0.12))
        i0 = self._push(p0, (h_norm, palette), n, (ao0, palette, kind_tag, 1.0))
        il = self._push(p_l, (h_norm, palette), n, (ao1, palette, kind_tag, 1.0))
        ir = self._push(p_r, (h_norm, palette), n, (ao1, palette, kind_tag, 1.0))
        it = self._push(p_t, (min(1.0, h_norm + 0.10), palette), n, (ao2, palette, kind_tag, 1.0))
        self.faces.append((i0, il, it, ir))

    def build_low_shrub(self) -> None:
        """~2.15 m diameter multi-stem woodland undergrowth shrub (woody branches + 144 opaque leaves)."""
        n_stems = 12
        for si in range(n_stems):
            ang = si * 2.3999632 + self.rng.uniform(-0.28, 0.28)
            r_base = self.rng.uniform(0.04, 0.24)
            p0 = Vector((cos(ang) * r_base, sin(ang) * r_base, -0.03))
            reach = self.rng.uniform(0.55, 0.98)
            h_mid = self.rng.uniform(0.32, 0.58)
            h_top = self.rng.uniform(0.55, 1.06)
            p1 = Vector((cos(ang) * (r_base + reach * 0.52), sin(ang) * (r_base + reach * 0.52), h_mid))
            p2 = Vector((cos(ang + self.rng.uniform(-0.22, 0.22)) * (r_base + reach),
                         sin(ang + self.rng.uniform(-0.22, 0.22)) * (r_base + reach), h_top))
            pal_stem = self.rng.uniform(0.10, 0.85)
            self.add_twig(p0, p1, 0.016, 0.011, pal_stem, kind_tag=0.85)
            self.add_twig(p1, p2, 0.011, 0.006, pal_stem, kind_tag=0.85)

            # 12 clustered broadleaf shoots radiating along mid-to-upper branch
            for li in range(12):
                tf = 0.25 + 0.75 * (li / 11.0)
                pt = p0.lerp(p1, tf * 2.0) if tf < 0.5 else p1.lerp(p2, (tf - 0.5) * 2.0)
                jitter = Vector((self.rng.uniform(-0.14, 0.14), self.rng.uniform(-0.14, 0.14), self.rng.uniform(-0.06, 0.08)))
                l_pos = pt + jitter
                l_yaw = ang + self.rng.uniform(-1.6, 1.6)
                l_pitch = self.rng.uniform(-0.35, 0.52)
                l_len = self.rng.uniform(0.14, 0.25)
                l_wid = l_len * self.rng.uniform(0.52, 0.76)
                h_norm = max(0.12, min(1.0, l_pos.z / 1.08))
                self.add_shrub_leaf(l_pos, l_yaw, l_pitch, l_len, l_wid, h_norm, self.rng.uniform(0.05, 0.95), kind_tag=0.45)

    # ------------------------------------------------------------------ 3. Forest Floor Leaf Litter & Root Duff Pad
    def build_leaf_litter_pad(self) -> None:
        """~2.70 m diameter undulating fallen leaf / pine-needle duff & dead-twig woodland floor pad."""
        # Low organic mounded duff disc (3 concentric rings x 14 sectors, tapering cleanly into ground Z = -0.02)
        n_sec = 14
        radii = [0.0, 0.42, 0.92, 1.35]
        ring_v: list[list[int]] = []
        c_idx = self._push(Vector((0.0, 0.0, 0.095)), (0.90, 0.50), UP, (0.72, 0.50, 1.0, 1.0))
        for ri in range(1, len(radii)):
            rv = []
            for si in range(n_sec):
                a = 2.0 * pi * si / n_sec + (0.12 * ri)
                rr = radii[ri] * self.rng.uniform(0.88, 1.12)
                if ri == 1:
                    z = self.rng.uniform(0.055, 0.095)
                    ao = 0.66
                elif ri == 2:
                    z = self.rng.uniform(0.015, 0.048)
                    ao = 0.52
                else:
                    z = -0.025  # Seamlessly buried perimeter into terrain
                    ao = 0.36
                pal = self.rng.uniform(0.08, 0.92)
                n = self._blended_normal((cos(a) * rr, sin(a) * rr), Vector((cos(a), sin(a), 0.0)), 1.0 - ri / 3.0, up_bias=0.84)
                rv.append(self._push(Vector((cos(a) * rr, sin(a) * rr, z)), (1.0 - ri / 3.0, pal), n, (ao, pal, 1.0, 1.0)))
            ring_v.append(rv)
        for si in range(n_sec):
            sn = (si + 1) % n_sec
            self.faces.append((c_idx, ring_v[0][si], ring_v[0][sn]))
            self.faces.append((ring_v[0][si], ring_v[1][si], ring_v[1][sn], ring_v[0][sn]))
            self.faces.append((ring_v[1][si], ring_v[2][si], ring_v[2][sn], ring_v[1][sn]))

        # 68 scattered crisp curled fallen leaves & needle clusters resting atop the duff mound
        for i in range(68):
            ang = i * 2.3999632 + self.rng.uniform(-0.3, 0.3)
            rad = 1.18 * (self.rng.random() ** 0.58)
            z_base = max(0.01, 0.09 * (1.0 - (rad / 1.35) ** 1.4))
            pos = Vector((cos(ang) * rad, sin(ang) * rad, z_base + self.rng.uniform(0.0, 0.025)))
            self.add_shrub_leaf(
                pos,
                yaw=self.rng.uniform(0.0, 2.0 * pi),
                pitch=self.rng.uniform(-0.12, 0.28),
                length=self.rng.uniform(0.08, 0.16),
                width=self.rng.uniform(0.045, 0.095),
                h_norm=self.rng.uniform(0.28, 0.72),
                palette=self.rng.uniform(0.05, 0.95),
                kind_tag=1.0,
            )

        # 14 fallen dead forest twigs breaking up the silhouette
        for i in range(14):
            a = self.rng.uniform(0.0, 2.0 * pi)
            r = self.rng.uniform(0.15, 0.98)
            p0 = Vector((cos(a) * r, sin(a) * r, 0.03 + 0.05 * (1.0 - r / 1.3)))
            ta = self.rng.uniform(0.0, 2.0 * pi)
            tl = self.rng.uniform(0.24, 0.58)
            p1 = p0 + Vector((cos(ta) * tl, sin(ta) * tl, self.rng.uniform(-0.02, 0.05)))
            self.add_twig(p0, p1, 0.012, 0.006, self.rng.uniform(0.1, 0.9), kind_tag=0.85)

    # ------------------------------------------------------------------ Track 1.1 Wave 1:
    # Offline-Merged 4-5 m Wide Composite Woodland-Edge Understory Clusters
    # (Replaces 3-4 separate ferns + shrubs + litter pads -> cuts NaniteVisBuffer instances by 55-65%!)
    def _add_offset_fern_clump(self, ox: float, oy: float, scale: float, n_fronds: int = 16) -> None:
        sub_centers = [(ox, oy), (ox + 0.22 * scale, oy + 0.14 * scale), (ox - 0.20 * scale, oy - 0.16 * scale)]
        for i in range(n_fronds):
            cx, cy = sub_centers[i % len(sub_centers)]
            ang = i * 2.3999632 + self.rng.uniform(-0.35, 0.35)
            rad = self.rng.uniform(0.03, 0.18) * scale
            rx = cx + cos(ang) * rad
            ry = cy + sin(ang) * rad
            yaw = ang + self.rng.uniform(-0.45, 0.45)
            outer = (i >= n_fronds // 2)
            length = (self.rng.uniform(0.50, 0.80) if outer else self.rng.uniform(0.36, 0.58)) * scale
            arch_h = (self.rng.uniform(0.32, 0.54) if outer else self.rng.uniform(0.42, 0.68)) * scale
            width = length * self.rng.uniform(0.38, 0.48)
            pal = self.rng.uniform(0.06, 0.92)
            self.add_fern_frond((rx, ry), yaw, length, arch_h, width, pal)

    def _add_offset_shrub(self, ox: float, oy: float, scale: float, n_stems: int = 8) -> None:
        for si in range(n_stems):
            ang = si * 2.3999632 + self.rng.uniform(-0.30, 0.30)
            r_base = self.rng.uniform(0.04, 0.22) * scale
            p0 = Vector((ox + cos(ang) * r_base, oy + sin(ang) * r_base, -0.03))
            reach = self.rng.uniform(0.52, 0.94) * scale
            h_mid = self.rng.uniform(0.28, 0.52) * scale
            h_top = self.rng.uniform(0.48, 0.96) * scale
            p1 = Vector((ox + cos(ang) * (r_base + reach * 0.52), oy + sin(ang) * (r_base + reach * 0.52), h_mid))
            p2 = Vector((ox + cos(ang + self.rng.uniform(-0.22, 0.22)) * (r_base + reach),
                         oy + sin(ang + self.rng.uniform(-0.22, 0.22)) * (r_base + reach), h_top))
            pal_stem = self.rng.uniform(0.10, 0.85)
            self.add_twig(p0, p1, 0.015 * scale, 0.010 * scale, pal_stem, kind_tag=0.85)
            self.add_twig(p1, p2, 0.010 * scale, 0.005 * scale, pal_stem, kind_tag=0.85)
            for li in range(9):
                tf = 0.26 + 0.74 * (li / 8.0)
                pt = p0.lerp(p1, tf * 2.0) if tf < 0.5 else p1.lerp(p2, (tf - 0.5) * 2.0)
                jitter = Vector((self.rng.uniform(-0.14, 0.14), self.rng.uniform(-0.14, 0.14), self.rng.uniform(-0.05, 0.07))) * scale
                l_pos = pt + jitter
                l_yaw = ang + self.rng.uniform(-1.6, 1.6)
                l_pitch = self.rng.uniform(-0.32, 0.50)
                l_len = self.rng.uniform(0.15, 0.26) * scale
                l_wid = l_len * self.rng.uniform(0.54, 0.76)
                h_norm = max(0.12, min(1.0, l_pos.z / max(0.4, 1.05 * scale)))
                self.add_shrub_leaf(l_pos, l_yaw, l_pitch, l_len, l_wid, h_norm, self.rng.uniform(0.05, 0.95), kind_tag=0.45)

    def _add_broad_duff_mat(self, rx: float, ry: float, n_leaves: int = 72, n_twigs: int = 16) -> None:
        """Broad undulating leaf-litter & pine-needle duff carpet (~4.4-5.0 m wide)."""
        n_sec = 16
        fracs = [0.0, 0.34, 0.72, 1.0]
        ring_v: list[list[int]] = []
        c_idx = self._push(Vector((0.0, 0.0, 0.10)), (0.90, 0.50), UP, (0.72, 0.50, 1.0, 1.0))
        for ri in range(1, len(fracs)):
            rv = []
            for si in range(n_sec):
                a = 2.0 * pi * si / n_sec + 0.11 * ri
                r_jit = self.rng.uniform(0.86, 1.14)
                px = cos(a) * rx * fracs[ri] * r_jit
                py = sin(a) * ry * fracs[ri] * r_jit
                if ri == 1:
                    z, ao = self.rng.uniform(0.055, 0.095), 0.66
                elif ri == 2:
                    z, ao = self.rng.uniform(0.015, 0.048), 0.52
                else:
                    z, ao = -0.045, 0.36  # Embedded cleanly into sloped terrain
                pal = self.rng.uniform(0.08, 0.92)
                n = self._blended_normal((px, py), Vector((cos(a), sin(a), 0.0)), 1.0 - ri / 3.0, up_bias=0.86)
                rv.append(self._push(Vector((px, py, z)), (1.0 - ri / 3.0, pal), n, (ao, pal, 1.0, 1.0)))
            ring_v.append(rv)
        for si in range(n_sec):
            sn = (si + 1) % n_sec
            self.faces.append((c_idx, ring_v[0][si], ring_v[0][sn]))
            self.faces.append((ring_v[0][si], ring_v[1][si], ring_v[1][sn], ring_v[0][sn]))
            self.faces.append((ring_v[1][si], ring_v[2][si], ring_v[2][sn], ring_v[1][sn]))

        for i in range(n_leaves):
            ang = i * 2.3999632 + self.rng.uniform(-0.35, 0.35)
            rf = self.rng.random() ** 0.56
            px = cos(ang) * rx * 0.88 * rf
            py = sin(ang) * ry * 0.88 * rf
            z_base = max(0.01, 0.095 * (1.0 - rf ** 1.4))
            pos = Vector((px, py, z_base + self.rng.uniform(0.0, 0.025)))
            self.add_shrub_leaf(
                pos,
                yaw=self.rng.uniform(0.0, 2.0 * pi),
                pitch=self.rng.uniform(-0.10, 0.28),
                length=self.rng.uniform(0.09, 0.18),
                width=self.rng.uniform(0.055, 0.11),
                h_norm=self.rng.uniform(0.28, 0.72),
                palette=self.rng.uniform(0.05, 0.95),
                kind_tag=1.0,
            )
        for _ in range(n_twigs):
            a = self.rng.uniform(0.0, 2.0 * pi)
            rf = self.rng.uniform(0.15, 0.78)
            p0 = Vector((cos(a) * rx * rf, sin(a) * ry * rf, 0.03 + 0.05 * (1.0 - rf)))
            ta = self.rng.uniform(0.0, 2.0 * pi)
            tl = self.rng.uniform(0.28, 0.65)
            p1 = p0 + Vector((cos(ta) * tl, sin(ta) * tl, self.rng.uniform(-0.02, 0.05)))
            self.add_twig(p0, p1, 0.013, 0.006, self.rng.uniform(0.1, 0.9), kind_tag=0.85)

    def build_composite_cluster_a(self) -> None:
        """~4.6 m wide composite forest-edge fern & duff cluster (4 merged fern clumps + broad leaf-litter mat)."""
        self._add_broad_duff_mat(2.35, 1.95, n_leaves=36, n_twigs=8)
        for ox, oy, sc in ((-1.35, 0.45, 1.05), (-0.15, -0.65, 1.12), (1.10, 0.35, 0.98), (0.35, 0.85, 0.92)):
            self._add_offset_fern_clump(ox, oy, sc, n_fronds=8)

    def build_composite_cluster_b(self) -> None:
        """~4.8 m wide mixed woodland-edge brush cluster (3 ferns + 2 low shrubs + broad duff mat)."""
        self._add_broad_duff_mat(2.45, 2.05, n_leaves=32, n_twigs=8)
        for ox, oy, sc in ((-1.25, -0.35, 1.02), (0.95, -0.55, 0.95), (0.10, 0.95, 1.00)):
            self._add_offset_fern_clump(ox, oy, sc, n_fronds=7)
        for ox, oy, sc in ((-0.45, 0.30, 0.95), (1.15, 0.55, 0.85)):
            self._add_offset_shrub(ox, oy, sc, n_stems=5)

    def build_composite_cluster_c(self) -> None:
        """~4.4 m wide exposed tree-root collar cluster (2 dense ferns + 1 spreading shrub + root duff collar)."""
        self._add_broad_duff_mat(2.20, 2.10, n_leaves=34, n_twigs=9)
        self._add_offset_fern_clump(-1.05, 0.55, 1.08, n_fronds=8)
        self._add_offset_fern_clump(0.95, -0.60, 1.02, n_fronds=8)
        self._add_offset_shrub(0.30, 0.65, 1.00, n_stems=5)

    def build_slope_skirt(self) -> None:
        """~5.6 m wide x 2.8 m deep dense hillside heather/scrub/bracken seam-sealing skirt
        for Spa Eau Rouge shale cliff crest & left-side retaining wall / grass slope transitions."""
        self._add_broad_duff_mat(2.85, 1.45, n_leaves=30, n_twigs=8)
        for ox, oy, sc in ((-1.95, 0.15, 1.10), (-0.65, -0.25, 1.18), (0.70, 0.20, 1.15), (1.95, -0.15, 1.05)):
            self._add_offset_shrub(ox, oy, sc * 0.92, n_stems=4)
        for ox, oy, sc in ((-1.30, -0.55, 0.95), (0.05, -0.60, 1.05), (1.40, -0.50, 0.95)):
            self._add_offset_fern_clump(ox, oy, sc, n_fronds=7)


def export_mesh(name: str, builder: UnderstoryMesh) -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)
    mesh = bpy.data.meshes.new(name)
    # Blender works in meters; FBX import to UE scales m -> cm (100x)
    mesh.from_pydata([(v.x, v.y, v.z) for v in builder.verts], [], builder.faces)

    # UV0
    uv_layer = mesh.uv_layers.new(name="UVMap")
    for poly in mesh.polygons:
        for li in poly.loop_indices:
            vi = mesh.loops[li].vertex_index
            uv_layer.data[li].uv = builder.uvs[vi]

    # Vertex color attribute
    col_attr = mesh.color_attributes.new(name="Col", type="BYTE_COLOR", domain="CORNER")
    for poly in mesh.polygons:
        for li in poly.loop_indices:
            vi = mesh.loops[li].vertex_index
            col_attr.data[li].color = builder.vcols[vi]

    # Custom smooth radial-blended normals
    mesh.polygons.foreach_set("use_smooth", [True] * len(mesh.polygons))
    loop_normals = [builder.normals[loop.vertex_index] for loop in mesh.loops]
    mesh.normals_split_custom_set(loop_normals)

    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    bpy.context.view_layer.objects.active = obj
    obj.select_set(True)

    # Single clean material slot
    mat = bpy.data.materials.new(name="M_TrackUnderstory")
    mesh.materials.append(mat)

    out_fbx = OUT_DIR / f"{name}.fbx"
    bpy.ops.export_scene.fbx(
        filepath=str(out_fbx),
        use_selection=True,
        global_scale=1.0,
        apply_unit_scale=True,
        apply_scale_options="FBX_SCALE_ALL",
        axis_forward="X",
        axis_up="Z",
        mesh_smooth_type="FACE",
        use_mesh_modifiers=False,
        add_leaf_bones=False,
        bake_anim=False,
        colors_type="SRGB",
    )
    print(f"Exported {out_fbx.name}: {len(builder.verts)} verts, {len(builder.faces)} faces")


def main() -> None:
    fern = UnderstoryMesh(seed=301)
    fern.build_fern_clump()
    export_mesh("SM_ArchKit_Understory_FernClump", fern)

    shrub = UnderstoryMesh(seed=302)
    shrub.build_low_shrub()
    export_mesh("SM_ArchKit_Understory_LowShrub", shrub)

    litter = UnderstoryMesh(seed=303)
    litter.build_leaf_litter_pad()
    export_mesh("SM_ArchKit_Understory_LeafLitterPad", litter)

    # Track 1.1 Wave 1 offline-merged 4-5 m composite clusters + hillside seam-sealing skirt
    ca = UnderstoryMesh(seed=411)
    ca.build_composite_cluster_a()
    export_mesh("SM_ArchKit_Understory_ClusterA", ca)

    cb = UnderstoryMesh(seed=412)
    cb.build_composite_cluster_b()
    export_mesh("SM_ArchKit_Understory_ClusterB", cb)

    cc = UnderstoryMesh(seed=413)
    cc.build_composite_cluster_c()
    export_mesh("SM_ArchKit_Understory_ClusterC", cc)

    skirt = UnderstoryMesh(seed=414)
    skirt.build_slope_skirt()
    export_mesh("SM_ArchKit_Understory_SlopeSkirt", skirt)


if __name__ == "__main__":
    main()
