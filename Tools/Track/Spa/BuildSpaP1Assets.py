"""Generate Spa-Francorchamps Stage 4 (P1) textures & 3D meshes:
  - P1.2 Authentic FIA Spa micro-furniture (knockable 150/100/50m brake boards,
    black rubber tyre conveyor belts, glowing green LED marshal panels, pit wall
    timing stands, 80 km/h pit speed signs, 5-red-light start pod, Armco H-posts,
    flush drainage grates, and Spa race-day 2K BigScreen jumbotron)
  - P1.2 Iconic Spa Architectural Landmarks (Eau Rouge / Raidillon steep hillside
    Grandstand, Main Straight & La Source covered Grandstands, F1 Pit Complex,
    Race Control Tower, classic red-roofed Belgian Endurance Pits, Start Gantry)
  - P1.3 Solid opaque Nanite Ardennes 3D conifer trees (Norway Spruce, Scots Pine,
    and forest-edge undergrowth shrub — zero masked alpha-test cards!)

Run via:
    mise exec -- python Tools/Track/Spa/BuildSpaP1Assets.py

Outputs cm-scale Z-up OBJ meshes and PNG textures into Saved/SpaP1Assets/
for Tools/Track/Spa/ImportSpaP1Assets.py.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
_KIT_DIR = ROOT / "Tools" / "Track" / "Kit"
if str(_KIT_DIR) not in sys.path:
    sys.path.insert(0, str(_KIT_DIR))
from ArchMeshBuilder import TRIM_BANDS

OUT = ROOT / "Saved" / "SpaP1Assets"
OUT.mkdir(parents=True, exist_ok=True)


def get_font(size: int):
    for fp in (
        "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/arialbd.ttf",
        "C:/Windows/Fonts/bahnschrift.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
    ):
        if Path(fp).exists():
            return ImageFont.truetype(fp, size)
    return ImageFont.load_default()


class ObjBuilder:
    """Fast multi-material OBJ builder (cm units, Z-up).
    Note: UE OBJ import maps (x, y, z) -> UE (x, -y, z).
    Keep front-facing furniture facing -X, and front-facing grandstands/pits
    facing -Y in OBJ (= +Y in UE) so local yaw alignment is clean and predictable.
    """

    def __init__(self):
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.norms: list[tuple[float, float, float]] = []
        self.groups: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int], tuple[int, int, int]]]] = {}

    def _add_tri(self, mat, p0, p1, p2, uv0, uv1, uv2, n0=None, n1=None, n2=None):
        e1 = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        e2 = (p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2])
        fx = e1[1] * e2[2] - e1[2] * e2[1]
        fy = e1[2] * e2[0] - e1[0] * e2[2]
        fz = e1[0] * e2[1] - e1[1] * e2[0]
        ln = math.sqrt(fx * fx + fy * fy + fz * fz)
        if ln < 1e-8:
            return
        fn = (fx / ln, fy / ln, fz / ln)
        if n0 is None:
            n0 = n1 = n2 = fn
        v0 = len(self.verts) + 1
        self.verts.extend((p0, p1, p2))
        t0 = len(self.uvs) + 1
        self.uvs.extend((uv0, uv1, uv2))
        no = len(self.norms) + 1
        self.norms.extend((n0, n1, n2))
        self.groups.setdefault(mat, []).append(
            ((v0, t0, no), (v0 + 1, t0 + 1, no + 1), (v0 + 2, t0 + 2, no + 2))
        )

    def add_quad(self, mat, p0, p1, p2, p3, uv0=(0, 0), uv1=(1, 0), uv2=(1, 1), uv3=(0, 1)):
        self._add_tri(mat, p0, p1, p2, uv0, uv1, uv2)
        self._add_tri(mat, p0, p2, p3, uv0, uv2, uv3)

    def add_trim_quad(self, mat, p0, p1, p2, p3, band: str, u_repeat: float = 1.0):
        """Map quad cleanly onto a Track 3.1 2K TrimSheet v2 band (zero bleeding)."""
        v0, v1 = TRIM_BANDS[band]
        self.add_quad(mat, p0, p1, p2, p3, (0.0, v0), (u_repeat, v0), (u_repeat, v1), (0.0, v1))

    def add_beveled_board(self, edge_mat, face_mat, cx, cy, cz, sx, sy, sz, bevel=0.8):
        """Beveled knockable FIA brake-distance board strictly preserving outer bounds (sx, sy, sz)."""
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        bv = min(bevel, hx * 0.4, hy * 0.2, hz * 0.2)
        # Front (-X) & Back (+X) faces inset by bv along Y/Z for beveled perimeter frame
        self.add_quad(face_mat, (cx - hx, cy + hy - bv, cz - hz + bv), (cx - hx, cy - hy + bv, cz - hz + bv),
                      (cx - hx, cy - hy + bv, cz + hz - bv), (cx - hx, cy + hy - bv, cz + hz - bv),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        self.add_quad(face_mat, (cx + hx, cy - hy + bv, cz - hz + bv), (cx + hx, cy + hy - bv, cz - hz + bv),
                      (cx + hx, cy + hy - bv, cz + hz - bv), (cx + hx, cy - hy + bv, cz + hz - bv),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        # Outer rim core & 45-degree chamfer strips connecting face inset to outer edge
        self.add_box(edge_mat, cx, cy, cz, sx - 2.0 * bv, sy, sz - 2.0 * bv)
        self.add_box(edge_mat, cx, cy, cz, sx - 2.0 * bv, sy - 2.0 * bv, sz)
        for sign_x in (-1.0, +1.0):
            xf = cx + sign_x * hx
            xm = cx + sign_x * (hx - bv)
            # Top & bottom chamfers
            for sign_z in (-1.0, +1.0):
                zf = cz + sign_z * (hz - bv)
                zm = cz + sign_z * hz
                p = [(xf, cy - hy + bv, zf), (xf, cy + hy - bv, zf), (xm, cy + hy - bv, zm), (xm, cy - hy + bv, zm)]
                if sign_x * sign_z < 0:
                    p.reverse()
                self.add_quad(edge_mat, *p)
            # Left & right chamfers
            for sign_y in (-1.0, +1.0):
                yf = cy + sign_y * (hy - bv)
                ym = cy + sign_y * hy
                p = [(xf, yf, cz - hz + bv), (xf, yf, cz + hz - bv), (xm, ym, cz + hz - bv), (xm, ym, cz - hz + bv)]
                if sign_x * sign_y > 0:
                    p.reverse()
                self.add_quad(edge_mat, *p)

    def add_box(
        self,
        mat,
        cx,
        cy,
        cz,
        sx,
        sy,
        sz,
        front_x_mat=None,
        back_x_mat=None,
        front_y_mat=None,
        back_y_mat=None,
        top_mat=None,
        world_uv: bool = False,
    ):
        """Axis-aligned box centered at (cx, cy, cz) with extents (sx, sy, sz).
        front_x_mat = -X face; front_y_mat = -Y face in OBJ (= +Y in UE)."""
        x0, x1 = cx - sx * 0.5, cx + sx * 0.5
        y0, y1 = cy - sy * 0.5, cy + sy * 0.5
        z0, z1 = cz - sz * 0.5, cz + sz * 0.5
        fxm = front_x_mat or mat
        bxm = back_x_mat or mat
        fym = front_y_mat or mat
        bym = back_y_mat or mat
        tm = top_mat or mat

        def q_uv(u_span, v_span):
            if not world_uv:
                return (0, 0), (1, 0), (1, 1), (0, 1)
            us, vs = u_span / 200.0, v_span / 200.0
            return (0, 0), (us, 0), (us, vs), (0, vs)

        # -X face (front for track-aligned signs)
        self.add_quad(fxm, (x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1), *q_uv(sy, sz))
        # +X face
        self.add_quad(bxm, (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1), *q_uv(sy, sz))
        # -Y face (= +Y in UE, track-facing front for buildings/grandstands)
        self.add_quad(fym, (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1), *q_uv(sx, sz))
        # +Y face (= -Y in UE, rear)
        self.add_quad(bym, (x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1), *q_uv(sx, sz))
        # +Z top face
        self.add_quad(tm, (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1), *q_uv(sx, sy))
        # -Z bottom face
        self.add_quad(mat, (x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0), *q_uv(sx, sy))

    def add_pitched_slab(self, mat, cx, cy, cz, sx, sy, sz, pitch_x_deg=0.0):
        """Box tilted around local X axis by pitch_x_deg (for cantilevered/gabled roofs)."""
        rad = math.radians(pitch_x_deg)
        c, s = math.cos(rad), math.sin(rad)

        def xf(lx, ly, lz):
            ry = ly * c - lz * s
            rz = ly * s + lz * c
            return (cx + lx, cy + ry, cz + rz)

        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        p = {
            "000": xf(-hx, -hy, -hz), "100": xf(+hx, -hy, -hz),
            "110": xf(+hx, +hy, -hz), "010": xf(-hx, +hy, -hz),
            "001": xf(-hx, -hy, +hz), "101": xf(+hx, -hy, +hz),
            "111": xf(+hx, +hy, +hz), "011": xf(-hx, +hy, +hz),
        }
        self.add_quad(mat, p["001"], p["101"], p["111"], p["011"])  # top
        self.add_quad(mat, p["010"], p["110"], p["100"], p["000"])  # bottom
        self.add_quad(mat, p["000"], p["100"], p["101"], p["001"])  # -Y
        self.add_quad(mat, p["110"], p["010"], p["011"], p["111"])  # +Y
        self.add_quad(mat, p["010"], p["000"], p["001"], p["011"])  # -X
        self.add_quad(mat, p["100"], p["110"], p["111"], p["101"])  # +X

    def add_cylinder_z(self, mat, cx, cy, z0, z1, r0, r1=None, segs=10):
        if r1 is None:
            r1 = r0
        for i in range(segs):
            a0 = 2.0 * math.pi * i / segs
            a1 = 2.0 * math.pi * (i + 1) / segs
            p0 = (cx + r0 * math.cos(a0), cy + r0 * math.sin(a0), z0)
            p1 = (cx + r0 * math.cos(a1), cy + r0 * math.sin(a1), z0)
            p2 = (cx + r1 * math.cos(a1), cy + r1 * math.sin(a1), z1)
            p3 = (cx + r1 * math.cos(a0), cy + r1 * math.sin(a0), z1)
            self.add_quad(mat, p0, p1, p2, p3, (i / segs, 0), ((i + 1) / segs, 0), ((i + 1) / segs, 1), (i / segs, 1))

    def add_disc_x(self, mat, x, cy, cz, radius, segs=20, facing_neg_x=True):
        c = (x, cy, cz)
        for i in range(segs):
            a0 = 2.0 * math.pi * i / segs
            a1 = 2.0 * math.pi * (i + 1) / segs
            y0, z0 = cy + radius * math.cos(a0), cz + radius * math.sin(a0)
            y1, z1 = cy + radius * math.cos(a1), cz + radius * math.sin(a1)
            if facing_neg_x:
                p0, p1, p2 = c, (x, y1, z1), (x, y0, z0)
                uv0 = (0.5, 0.5)
                uv1 = (0.5 - 0.5 * math.cos(a1), 0.5 + 0.5 * math.sin(a1))
                uv2 = (0.5 - 0.5 * math.cos(a0), 0.5 + 0.5 * math.sin(a0))
            else:
                p0, p1, p2 = c, (x, y0, z0), (x, y1, z1)
                uv0 = (0.5, 0.5)
                uv1 = (0.5 + 0.5 * math.cos(a0), 0.5 + 0.5 * math.sin(a0))
                uv2 = (0.5 + 0.5 * math.cos(a1), 0.5 + 0.5 * math.sin(a1))
            self._add_tri(mat, p0, p1, p2, uv0, uv1, uv2)

    def add_beam(self, mat, a, b, radius, segs=6):
        ax, ay, az = a
        bx, by, bz = b
        dx, dy, dz = bx - ax, by - ay, bz - az
        ln = math.sqrt(dx * dx + dy * dy + dz * dz)
        if ln < 1e-4:
            return
        ux, uy, uz = dx / ln, dy / ln, dz / ln
        if abs(uz) < 0.92:
            tx, ty, tz = -uy, ux, 0.0
            tl = math.sqrt(tx * tx + ty * ty)
            tx, ty = tx / tl, ty / tl
        else:
            tx, ty, tz = 1.0, 0.0, 0.0
        bx_ = uy * tz - uz * ty
        by_ = uz * tx - ux * tz
        bz_ = ux * ty - uy * tx
        r0_pts, r1_pts = [], []
        for i in range(segs):
            th = 2.0 * math.pi * i / segs
            c, s = math.cos(th) * radius, math.sin(th) * radius
            ox = tx * c + bx_ * s
            oy = ty * c + by_ * s
            oz = tz * c + bz_ * s
            r0_pts.append((ax + ox, ay + oy, az + oz))
            r1_pts.append((bx + ox, by + oy, bz + oz))
        for i in range(segs):
            inext = (i + 1) % segs
            self.add_quad(mat, r0_pts[i], r0_pts[inext], r1_pts[inext], r1_pts[i])

    def add_beveled_pillar(self, mat, cx, cy, z0, z1, rx, ry=None, segs=8):
        if ry is None:
            ry = rx
        r = max(rx, ry) * 0.56
        self.add_cylinder_z(mat, cx, cy, z0, z1, r, r, segs=segs)
        self.add_box(mat, cx, cy, z0 + 18.0, rx * 1.28, ry * 1.28, 36.0)
        self.add_box(mat, cx, cy, z1 - 16.0, rx * 1.22, ry * 1.22, 32.0)

    def add_handrail(self, mat, a, b, height=105.0, post_step=240.0):
        ax, ay, az = a
        bx, by, bz = b
        ln = math.sqrt((bx - ax) ** 2 + (by - ay) ** 2 + (bz - az) ** 2)
        if ln < 20.0:
            return
        self.add_beam(mat, (ax, ay, az + height), (bx, by, bz + height), 3.6, segs=6)
        self.add_beam(mat, (ax, ay, az + height * 0.52), (bx, by, bz + height * 0.52), 2.4, segs=5)
        steps = max(1, int(round(ln / post_step)))
        for i in range(steps + 1):
            t = i / float(steps)
            px = ax + (bx - ax) * t
            py = ay + (by - ay) * t
            pz = az + (bz - az) * t
            self.add_beam(mat, (px, py, pz), (px, py, pz + height), 2.8, segs=5)

    def add_aisle_staircase(self, conc_mat, rail_mat, cx, y0, z0, y1, z1, width=180.0, steps=26):
        dy = (y1 - y0) / float(steps)
        dz = (z1 - z0) / float(steps)
        for s in range(steps):
            sy = y0 + (s + 0.5) * dy
            sz = z0 + (s + 0.5) * dz
            self.add_box(conc_mat, cx, sy, sz - 12.0, width, abs(dy) + 6.0, abs(dz) + 28.0, world_uv=True)
            self.add_box("HazardYellow", cx, sy - abs(dy) * 0.44, sz + abs(dz) * 0.5 + 3.0, width - 10.0, 6.0, 2.4)
        self.add_handrail(rail_mat, (cx, y0, z0 + 12.0), (cx, y1, z1 + 12.0), height=98.0, post_step=210.0)

    def add_individual_seats_row(self, seat_mat, x0, x1, ty, tz, pitch=56.0):
        """Wave 2 TrackArchKit: Individual molded folding stadium seats replacing legacy solid bar strips."""
        span = x1 - x0
        n_seats = max(1, int(span // pitch))
        step = span / float(n_seats)
        for si in range(n_seats):
            sx = x0 + (si + 0.5) * step
            # Folded seat pan + tilted molded backrest + dark-steel mounting bracket
            self.add_box(seat_mat, sx, ty - 14.0, tz + 14.0, 42.0, 34.0, 7.0)
            self.add_box(seat_mat, sx, ty + 8.0, tz + 36.0, 43.0, 7.0, 40.0)
            self.add_box("DarkSteel", sx, ty - 2.0, tz + 6.0, 9.0, 12.0, 24.0)

    def add_open_garage_interior(self, gx, front_y, depth_y, width_x, clear_h, accent_mat):
        """Wave 2 TrackArchKit: True 6.0 m deep open pit garage interior with half-open shutter,
        illuminated ceiling LED troughs, rear tool cabinets/workbench, tyre rack & overhead wheel-gun boom!
        """
        # Half-open ribbed roller shutter at top of clear opening + galvanized side guide rails
        shutter_h = 74.0
        self.add_box("DarkSteel", gx, front_y + 18.0, clear_h - shutter_h * 0.5, width_x - 16.0, 12.0, shutter_h)
        for rs in range(3):
            self.add_box("GalvSteel", gx, front_y + 11.0, clear_h - 14.0 - rs * 22.0, width_x - 22.0, 4.0, 6.0)
        self.add_box("GalvSteel", gx - width_x * 0.5 + 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
        self.add_box("GalvSteel", gx + width_x * 0.5 - 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
        # Side interior partition walls + ceiling LED light troughs illuminating the open bay!
        self.add_box("Cladding", gx - width_x * 0.5 - 6.0, front_y + depth_y * 0.5, clear_h * 0.55, 14.0, depth_y, clear_h * 1.1, world_uv=True)
        for ly in (front_y + depth_y * 0.28, front_y + depth_y * 0.58, front_y + depth_y * 0.84):
            self.add_box("CeilingLight", gx, ly, clear_h + 10.0, width_x * 0.72, 26.0, 7.0)
        # Rear tool cabinets, steel workbench & stacked tyre rack inside open bay
        self.add_box(accent_mat, gx - width_x * 0.22, front_y + depth_y - 54.0, 56.0, width_x * 0.36, 68.0, 104.0)
        self.add_box("DarkSteel", gx + width_x * 0.20, front_y + depth_y - 52.0, 50.0, width_x * 0.38, 64.0, 94.0)
        self.add_box("DarkSteel", gx - width_x * 0.42, front_y + depth_y * 0.52, 86.0, 46.0, 185.0, 164.0)
        # Overhead cantilever wheel-gun pit gantry boom extending toward pit box (-Y)
        self.add_beam("DarkSteel", (gx, front_y, clear_h + 20.0), (gx, front_y - 310.0, clear_h + 16.0), 7.5, segs=6)
        self.add_beam(accent_mat, (gx, front_y - 255.0, clear_h + 16.0), (gx, front_y - 255.0, clear_h - 58.0), 2.5, segs=5)

    def add_roof_truss_web(self, chord_mat, web_mat, x, y_front, y_back, z_mid, pitch_deg, depth_front, depth_back, bays=7):
        rad = math.radians(pitch_deg)
        y_center = 0.5 * (y_front + y_back)
        tan_p = math.tan(rad)
        for j in range(bays):
            t0 = j / float(bays)
            t1 = (j + 1) / float(bays)
            y0 = y_front + (y_back - y_front) * t0
            y1 = y_front + (y_back - y_front) * t1
            zt0 = z_mid + (y0 - y_center) * tan_p
            zt1 = z_mid + (y1 - y_center) * tan_p
            d0 = depth_front + (depth_back - depth_front) * t0
            d1 = depth_front + (depth_back - depth_front) * t1
            zb0, zb1 = zt0 - d0, zt1 - d1
            self.add_beam(chord_mat, (x, y0, zt0), (x, y1, zt1), 16.0, segs=6)
            self.add_beam(chord_mat, (x, y0, zb0), (x, y1, zb1), 14.0, segs=6)
            self.add_beam(web_mat, (x, y0, zb0), (x, y0, zt0), 8.5, segs=5)
            if j % 2 == 0:
                self.add_beam(web_mat, (x, y0, zb0), (x, y1, zt1), 8.5, segs=5)
            else:
                self.add_beam(web_mat, (x, y0, zt0), (x, y1, zb1), 8.5, segs=5)
        zt_end = z_mid + (y_back - y_center) * tan_p
        self.add_beam(web_mat, (x, y_back, zt_end - depth_back), (x, y_back, zt_end), 10.0, segs=5)

    def add_hvac_unit(self, body_mat, trim_mat, cx, cy, z_base, sx, sy, sz):
        self.add_box(body_mat, cx, cy, z_base + sz * 0.5, sx, sy, sz, world_uv=True)
        self.add_box(trim_mat, cx, cy, z_base + sz + 6.0, sx + 14.0, sy + 14.0, 12.0)
        for fx in (-sx * 0.24, +sx * 0.24):
            self.add_cylinder_z(trim_mat, cx + fx, cy, z_base + sz + 8.0, z_base + sz + 34.0, min(sx, sy) * 0.21, min(sx, sy) * 0.19, segs=10)
        for frac in (0.28, 0.54, 0.78):
            lz = z_base + sz * frac
            self.add_box(trim_mat, cx, cy - sy * 0.51, lz, sx * 0.80, 6.0, 8.0)
            self.add_box(trim_mat, cx, cy + sy * 0.51, lz, sx * 0.80, 6.0, 8.0)

    def add_comms_mast(self, mast_mat, dish_mat, cx, cy, z_base, height=460.0):
        """Realistic open galvanized-steel FIA broadcast telemetry mast:
        tapered 3-leg lattice base + slender pole + compact dark-charcoal concave
        parabolic dish (R=24 cm with feed horn) + slim Yagi/whip antennae.
        (Replaces cartoonish 1.16 m flat white paper-plate lollipop discs.)
        """
        dark_mat = "DarkSteel"
        # Base mounting flange plate
        self.add_box(dark_mat, cx, cy, z_base + 4.0, 46.0, 46.0, 8.0)

        # Tapered 3-leg open triangular lattice mast up to 54% height
        lat_h = height * 0.54
        r_bot, r_top = 18.0, 7.0
        bays = 4
        legs = []
        for k in range(3):
            a = 2.0 * math.pi * k / 3.0 + math.pi / 6.0
            p_bot = (cx + r_bot * math.cos(a), cy + r_bot * math.sin(a), z_base + 8.0)
            p_top = (cx + r_top * math.cos(a), cy + r_top * math.sin(a), z_base + lat_h)
            self.add_beam(mast_mat, p_bot, p_top, 2.4, segs=5)
            legs.append((p_bot, p_top))
        for b in range(bays):
            t0 = b / float(bays)
            t1 = (b + 1) / float(bays)
            for k in range(3):
                kn = (k + 1) % 3
                a0 = tuple(legs[k][0][i] * (1.0 - t0) + legs[k][1][i] * t0 for i in range(3))
                b0 = tuple(legs[kn][0][i] * (1.0 - t0) + legs[kn][1][i] * t0 for i in range(3))
                a1 = tuple(legs[k][0][i] * (1.0 - t1) + legs[k][1][i] * t1 for i in range(3))
                b1 = tuple(legs[kn][0][i] * (1.0 - t1) + legs[kn][1][i] * t1 for i in range(3))
                self.add_beam(mast_mat, a0, b0, 1.5, segs=4)
                self.add_beam(mast_mat, a0, b1, 1.3, segs=4)

        # Upper slender tapered galvanized mast shaft + slim top VHF whip antenna
        self.add_cylinder_z(mast_mat, cx, cy, z_base + lat_h - 10.0, z_base + height, 6.2, 2.6, segs=8)
        self.add_cylinder_z(dark_mat, cx, cy, z_base + height, z_base + height + 82.0, 1.4, 0.7, segs=6)

        # Compact dark-charcoal 3D concave parabolic telemetry dish (R=24 cm) + feed horn tripod
        dz = z_base + height * 0.58
        dx_arm = cx - 22.0
        self.add_beam(dark_mat, (cx, cy, dz), (dx_arm + 6.0, cy, dz), 2.8, segs=6)
        self.add_box(dark_mat, dx_arm + 6.0, cy, dz, 10.0, 14.0, 14.0)
        dish_r = 24.0
        dish_depth = 8.5
        segs = 14
        rings = [(0.0, 0.0), (0.35, 0.14), (0.72, 0.52), (1.0, 1.0)]
        ring_pts = []
        for rf, df in rings:
            rr = dish_r * rf
            xx = dx_arm - dish_depth * df
            pts = [(xx, cy + rr * math.cos(2.0 * math.pi * i / segs), dz + rr * math.sin(2.0 * math.pi * i / segs)) for i in range(segs)]
            ring_pts.append(pts)
        for ri in range(len(rings) - 1):
            for i in range(segs):
                inext = (i + 1) % segs
                p00, p01 = ring_pts[ri][i], ring_pts[ri][inext]
                p11, p10 = ring_pts[ri + 1][inext], ring_pts[ri + 1][i]
                # Concave front face (-X) & outer shell back face (+X offset 2.5 cm)
                self.add_quad(dark_mat, p00, p01, p11, p10)
                q00 = (p00[0] + 2.5, p00[1], p00[2])
                q01 = (p01[0] + 2.5, p01[1], p01[2])
                q11 = (p11[0] + 2.5, p11[1], p11[2])
                q10 = (p10[0] + 2.5, p10[1], p10[2])
                self.add_quad(dark_mat, q01, q00, q10, q11)
        # Central feed horn & 3 slim tripod support struts
        feed_pt = (dx_arm - dish_depth - 12.0, cy, dz)
        self.add_beam(dark_mat, (dx_arm, cy, dz), feed_pt, 2.2, segs=6)
        self.add_box(dark_mat, feed_pt[0] - 2.0, cy, dz, 7.0, 6.0, 6.0)
        for k in range(3):
            a = 2.0 * math.pi * k / 3.0
            rim_pt = (dx_arm - dish_depth * 0.92, cy + dish_r * 0.90 * math.cos(a), dz + dish_r * 0.90 * math.sin(a))
            self.add_beam(mast_mat, rim_pt, feed_pt, 0.9, segs=4)

        # Compact Yagi directional telemetry boom at 78% height (slim elements, zero cartoon cross)
        yz = z_base + height * 0.78
        self.add_beam(mast_mat, (cx + 18.0, cy, yz), (cx - 64.0, cy, yz), 1.8, segs=5)
        for ex, elen in ((cx + 12.0, 34.0), (cx - 10.0, 30.0), (cx - 32.0, 26.0), (cx - 56.0, 22.0)):
            self.add_beam(mast_mat, (ex, cy - elen, yz), (ex, cy + elen, yz), 1.0, segs=4)
        # Side-arm slim vertical telemetry whip at 88% height
        wz = z_base + height * 0.88
        self.add_beam(mast_mat, (cx, cy, wz), (cx, cy + 36.0, wz), 1.5, segs=4)
        self.add_cylinder_z(dark_mat, cx, cy + 36.0, wz - 12.0, wz + 68.0, 1.1, 0.6, segs=5)

    def add_exterior_stair_tower(self, steel_mat, rail_mat, cx, cy, z0, z1, width=260.0, depth=360.0):
        for dx in (-width * 0.5, +width * 0.5):
            for dy in (-depth * 0.5, +depth * 0.5):
                self.add_beam(steel_mat, (cx + dx, cy + dy, z0), (cx + dx, cy + dy, z1 + 110.0), 9.0, segs=6)
        flights = max(2, int(round((z1 - z0) / 360.0)))
        for f in range(flights):
            zf0 = z0 + (z1 - z0) * (f / float(flights))
            zf1 = z0 + (z1 - z0) * ((f + 1) / float(flights))
            zmid = 0.5 * (zf0 + zf1)
            self.add_box(steel_mat, cx, cy - depth * 0.36, zf0 + 8.0, width + 16.0, depth * 0.30, 16.0)
            self.add_box(steel_mat, cx, cy + depth * 0.36, zmid + 8.0, width + 16.0, depth * 0.30, 16.0)
            for s in range(7):
                t = (s + 0.5) / 7.0
                self.add_box(steel_mat, cx - width * 0.24, cy - depth * 0.22 + depth * 0.44 * t, zf0 + (zmid - zf0) * t, width * 0.46, 32.0, 10.0)
                self.add_box(steel_mat, cx + width * 0.24, cy + depth * 0.22 - depth * 0.44 * t, zmid + (zf1 - zmid) * t, width * 0.46, 32.0, 10.0)
            self.add_handrail(rail_mat, (cx - width * 0.48, cy - depth * 0.22, zf0 + 12.0), (cx - width * 0.48, cy + depth * 0.22, zmid + 12.0), 95.0, 160.0)
            self.add_handrail(rail_mat, (cx + width * 0.48, cy + depth * 0.22, zmid + 12.0), (cx + width * 0.48, cy - depth * 0.22, zf1 + 12.0), 95.0, 160.0)

    def add_lattice_tower(self, chord_mat, web_mat, cx, cy, z0, z1, hx, hy, bays=6, chord_r=15.0, web_r=7.5):
        corners = [
            (cx - hx, cy - hy), (cx + hx, cy - hy),
            (cx + hx, cy + hy), (cx - hx, cy + hy),
        ]
        for (px, py) in corners:
            self.add_beam(chord_mat, (px, py, z0), (px, py, z1), chord_r, segs=6)
        dz = (z1 - z0) / float(bays)
        for b in range(bays):
            zb0 = z0 + b * dz
            zb1 = zb0 + dz
            for k in range(4):
                kn = (k + 1) % 4
                p0x, p0y = corners[k]
                p1x, p1y = corners[kn]
                self.add_beam(web_mat, (p0x, p0y, zb0), (p1x, p1y, zb0), web_r, segs=5)
                if (b + k) % 2 == 0:
                    self.add_beam(web_mat, (p0x, p0y, zb0), (p1x, p1y, zb1), web_r, segs=5)
                else:
                    self.add_beam(web_mat, (p1x, p1y, zb0), (p0x, p0y, zb1), web_r, segs=5)
        for k in range(4):
            kn = (k + 1) % 4
            self.add_beam(web_mat, (corners[k][0], corners[k][1], z1), (corners[kn][0], corners[kn][1], z1), web_r * 1.15, segs=5)

    def add_camera_pod(self, body_mat, lens_mat, cx, cy, cz):
        self.add_beam(body_mat, (cx, cy, cz + 44.0), (cx, cy, cz + 12.0), 5.5, segs=6)
        self.add_box(body_mat, cx, cy, cz, 48.0, 28.0, 24.0)
        self.add_box(lens_mat, cx - 26.0, cy, cz, 12.0, 18.0, 16.0)
        self.add_box(body_mat, cx - 32.0, cy, cz + 10.0, 16.0, 24.0, 4.0)

    def add_spotlight_housing(self, body_mat, glass_mat, cx, cy, cz, aim_neg_x=True):
        sx = -1.0 if aim_neg_x else +1.0
        self.add_beam(body_mat, (cx, cy, cz - 26.0), (cx + sx * 36.0, cy, cz), 4.5, segs=5)
        self.add_box(body_mat, cx + sx * 42.0, cy, cz + 6.0, 28.0, 56.0, 26.0)
        self.add_box(glass_mat, cx + sx * 28.0, cy, cz + 6.0, 6.0, 48.0, 20.0)

    def add_foliage_limb(self, mat, a, b, width, depth, tone, zone_v, rng, sides=8, is_needle=True, crown_center=(0.0, 0.0, 620.0)):
        """Wave 2A: Smooth organic spherical bent-normal foliage volume for distant (>100 m) Nanite canopy!
        Computes smooth outward+upward spherical vertex normals (ZERO flat prism facets!).
        UV.x = baked light/AO [0.18..0.99]; UV.y = zone_v (0.08=bark, 0.35=spruce, 0.62=pine, 0.85=shrub)."""
        ax, ay, az = a
        bx, by, bz = b
        sx, sy, sz = bx - ax, by - ay, bz - az
        slen = math.sqrt(sx * sx + sy * sy + sz * sz)
        if slen < 1e-4:
            return
        dx, dy, dz = sx / slen, sy / slen, sz / slen
        if abs(dz) < 0.92:
            xx, xy, xz = -dy, dx, 0.0
            xl = math.sqrt(xx * xx + xy * xy)
            xx, xy = xx / xl, xy / xl
        else:
            xx, xy, xz = 1.0, 0.0, 0.0
        yx = dy * xz - dz * xy
        yy = dz * xx - dx * xz
        yz = dx * xy - dy * xx

        rings = [(0.0, 0.20), (0.28, 0.96), (0.64, 1.0), (0.88, 0.62), (1.0, 0.14)] if is_needle else [(0.0, 1.0), (1.0, 0.34)]
        ring_pts, ring_uvs, ring_norms = [], [], []
        ccx, ccy, ccz = crown_center
        for j, (t, r) in enumerate(rings):
            pts_j, uvs_j, norms_j = [], [], []
            for k in range(sides):
                th = 2.0 * math.pi * k / sides + 0.24 * j
                rough = rng.uniform(0.76, 1.22) if is_needle else 1.0
                cx_ = math.cos(th) * width * r * rough
                cy_ = math.sin(th) * depth * r * rough
                px = ax + sx * t + xx * cx_ + yx * cy_
                py = ay + sy * t + xy * cx_ + yy * cy_
                pz = az + sz * t + xz * cx_ + yz * cy_
                pts_j.append((px, py, pz))
                if is_needle:
                    nx = (px - ccx) * 0.78
                    ny = (py - ccy) * 0.78
                    nz = (pz - ccz) * 0.65 + 240.0
                else:
                    nx = xx * math.cos(th) + yx * math.sin(th)
                    ny = xy * math.cos(th) + yy * math.sin(th)
                    nz = xz * math.cos(th) + yz * math.sin(th)
                nl = math.sqrt(nx * nx + ny * ny + nz * nz)
                norms_j.append((nx / nl, ny / nl, nz / nl) if nl > 1e-6 else (0.0, 0.0, 1.0))
                light = min(0.99, max(0.20, tone * rng.uniform(0.84, 1.14) * (0.62 + 0.34 * t + 0.12 * math.sin(th))))
                uvs_j.append((light, 1.0 - zone_v))
            ring_pts.append(pts_j)
            ring_uvs.append(uvs_j)
            ring_norms.append(norms_j)

        for j in range(len(rings) - 1):
            for k in range(sides):
                kn = (k + 1) % sides
                self._add_tri(
                    mat,
                    ring_pts[j][k], ring_pts[j][kn], ring_pts[j + 1][kn],
                    ring_uvs[j][k], ring_uvs[j][kn], ring_uvs[j + 1][kn],
                    ring_norms[j][k], ring_norms[j][kn], ring_norms[j + 1][kn],
                )
                self._add_tri(
                    mat,
                    ring_pts[j][k], ring_pts[j + 1][kn], ring_pts[j + 1][k],
                    ring_uvs[j][k], ring_uvs[j + 1][kn], ring_uvs[j + 1][k],
                    ring_norms[j][k], ring_norms[j + 1][kn], ring_norms[j + 1][k],
                )

    def write(self, path: Path) -> int:
        lines = [f"# Generated by BuildSpaP1Assets.py -> {path.name}\n"]
        for v in self.verts:
            lines.append(f"v {v[0]:.2f} {v[1]:.2f} {v[2]:.2f}\n")
        for t in self.uvs:
            lines.append(f"vt {t[0]:.5f} {t[1]:.5f}\n")
        for n in self.norms:
            lines.append(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n")
        tri_count = 0
        for mat, tris in self.groups.items():
            lines.append(f"usemtl {mat}\n")
            tri_count += len(tris)
            for a, b, c in tris:
                lines.append(f"f {a[0]}/{a[1]}/{a[2]} {b[0]}/{b[1]}/{b[2]} {c[0]}/{c[1]}/{c[2]}\n")
        path.write_text("".join(lines), encoding="utf-8")
        return tri_count


# ==============================================================================
# 1. Textures (Brake Boards, Pit Speed 80, Marshal LED, Pit Monitors, Spa BigScreen, Banners)
# ==============================================================================
def build_brake_board_textures():
    for dist, bars in [(150, 3), (100, 2), (50, 1)]:
        w, h = 1024, 512
        img = Image.new("RGB", (w, h), (234, 236, 232))
        d = ImageDraw.Draw(img)
        d.rectangle([10, 10, w - 10, h - 10], outline=(22, 24, 28), width=14)
        # Signature Spa Belgian red + yellow FIA top header bands
        d.rectangle([24, 24, w - 24, 60], fill=(190, 26, 20))
        d.rectangle([24, 60, w - 24, 82], fill=(230, 174, 18))
        for b in range(bars):
            bx = 56 + b * 66
            d.polygon([(bx, 458), (bx + 42, 458), (bx + 92, 118), (bx + 50, 118)], fill=(18, 20, 24))
        font = get_font(310)
        txt = str(dist)
        bbox = d.textbbox((0, 0), txt, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        tx = int(w * 0.62 - tw * 0.5) - bbox[0]
        ty = int(h * 0.58 - th * 0.5) - bbox[1]
        d.text((tx, ty), txt, fill=(14, 16, 20), font=font)
        arr = np.asarray(img, dtype=np.float32)
        rng = np.random.default_rng(dist + 7004)
        noise = rng.normal(0.0, 4.2, arr.shape)
        y_grad = np.linspace(0.0, 1.0, h)[:, None, None]
        dirt = np.clip((y_grad - 0.80) / 0.20, 0.0, 1.0) * 32.0
        arr = np.clip(arr + noise - dirt, 0, 255).astype(np.uint8)
        Image.fromarray(arr).save(OUT / f"T_Spa_BrakeBoard_{dist}.png")


def build_pit_speed_texture():
    s = 512
    img = Image.new("RGB", (s, s), (236, 237, 233))
    d = ImageDraw.Draw(img)
    d.ellipse([18, 18, s - 18, s - 18], fill=(196, 24, 20))
    d.ellipse([78, 78, s - 78, s - 78], fill=(238, 239, 235))
    f_big = get_font(220)
    f_sub = get_font(44)
    tb = d.textbbox((0, 0), "80", font=f_big)
    d.text(((s - (tb[2] - tb[0])) // 2, 108), "80", fill=(18, 20, 24), font=f_big)
    sb = d.textbbox((0, 0), "KM/H", font=f_sub)
    d.text(((s - (sb[2] - sb[0])) // 2, 336), "KM/H", fill=(36, 38, 42), font=f_sub)
    img.save(OUT / "T_Spa_PitSpeed_80.png")


def build_marshal_led_texture():
    s = 512
    img = Image.new("RGB", (s, s), (8, 14, 10))
    d = ImageDraw.Draw(img)
    cols, rows = 22, 18
    for r in range(rows):
        for c in range(cols):
            cx = int(28 + (c + 0.5) * (s - 56) / cols)
            cy = int(34 + (r + 0.5) * (s - 68) / rows)
            is_border = r in (0, rows - 1) or c in (0, cols - 1)
            col = (24, 232, 90) if not is_border else (14, 170, 64)
            d.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=col)
    img.save(OUT / "T_Spa_MarshalLED_Green.png")


def build_pit_monitors_texture():
    w, h = 1024, 512
    img = Image.new("RGB", (w, h), (10, 14, 22))
    d = ImageDraw.Draw(img)
    f_hdr = get_font(26)
    f_row = get_font(21)
    for px in (0, 512):
        d.rectangle([px + 12, 12, px + 500, h - 12], fill=(15, 20, 30), outline=(44, 62, 86), width=3)
        d.rectangle([px + 12, 12, px + 500, 54], fill=(176, 24, 20))
        d.rectangle([px + 12, 54, px + 500, 62], fill=(230, 174, 18))
        title = "SPA-FRANCORCHAMPS LIVE" if px == 0 else "EAU ROUGE / KEMMEL TRACE"
        d.text((px + 24, 18), title, fill=(242, 244, 248), font=f_hdr)
    drivers = [
        ("01", "GT3", "2:15.412", (184, 60, 224)),
        ("02", "SU7", "2:15.890", (42, 206, 98)),
        ("03", "VER", "2:16.104", (42, 206, 98)),
        ("04", "LEC", "2:16.318", (228, 184, 38)),
        ("05", "HAM", "2:16.495", (42, 206, 98)),
        ("06", "PIA", "2:16.640", (228, 184, 38)),
        ("07", "NOR", "2:16.788", (42, 206, 98)),
        ("08", "RUS", "2:16.920", (228, 184, 38)),
    ]
    for i, (pos, code, lap, scol) in enumerate(drivers):
        y = 76 + i * 50
        d.rectangle([24, y, 488, y + 40], fill=(22, 30, 42))
        d.text((34, y + 7), f"{pos}  {code}", fill=(235, 240, 246), font=f_row)
        d.text((220, y + 7), lap, fill=(210, 225, 240), font=f_row)
        d.rectangle([385, y + 10, 472, y + 30], fill=scol)
    for ch, col, ybase, amp, freq in [
        ("SPEED 312 KM/H", (65, 195, 255), 148, 56, 0.024),
        ("THROTTLE", (52, 215, 105), 296, 44, 0.030),
        ("BRAKE", (235, 68, 56), 420, 36, 0.040),
    ]:
        d.text((536, ybase - 60), ch, fill=col, font=f_row)
        pts = [(536 + x, int(ybase + amp * math.sin(x * freq + ybase * 0.01) * math.cos(x * 0.012))) for x in range(0, 444, 6)]
        d.line(pts, fill=col, width=4)
    img.save(OUT / "T_Spa_PitWallMonitors.png")


def build_spa_bigscreen_texture():
    w, h = 2048, 1024
    img = Image.new("RGB", (w, h), (10, 14, 22))
    d = ImageDraw.Draw(img)
    f_title = get_font(60)
    f_sub = get_font(34)
    f_row = get_font(32)
    f_sm = get_font(26)

    # Top Belgian Spa header banner
    d.rectangle([0, 0, w, 132], fill=(16, 22, 34))
    d.rectangle([0, 118, w, 126], fill=(204, 28, 22))
    d.rectangle([0, 126, w, 134], fill=(236, 178, 20))
    # Belgian tri-stripe emblem
    d.polygon([(30, 102), (72, 102), (104, 22), (62, 22)], fill=(24, 26, 30))
    d.polygon([(80, 102), (122, 102), (154, 22), (112, 22)], fill=(238, 180, 22))
    d.polygon([(130, 102), (172, 102), (204, 22), (162, 22)], fill=(206, 30, 24))
    d.text((228, 28), "SPA-FRANCORCHAMPS", fill=(246, 248, 252), font=f_title)
    d.text((955, 42), "BELGIAN GRAND PRIX  |  7.004 KM  |  102.2 M RELIEF", fill=(186, 204, 226), font=f_sub)

    # Left panel: Live GT3 / Spa Leaderboard
    d.rectangle([42, 168, 960, 978], fill=(14, 20, 32), outline=(44, 60, 84), width=4)
    d.rectangle([42, 168, 960, 226], fill=(24, 34, 52))
    d.text((68, 180), "POS   DRIVER       BEST LAP        S1     S2     S3", fill=(192, 208, 230), font=f_sm)
    board = [
        (" 1", "HURACAN GT3", "2:15.412", (184, 58, 226), (44, 204, 96), (184, 58, 226)),
        (" 2", "SU7 ULTRA", "2:15.890", (44, 204, 96), (184, 58, 226), (44, 204, 96)),
        (" 3", "VERSTAPPEN", "2:16.104", (44, 204, 96), (44, 204, 96), (228, 184, 38)),
        (" 4", "LECLERC", "2:16.318", (228, 184, 38), (44, 204, 96), (44, 204, 96)),
        (" 5", "HAMILTON", "2:16.495", (44, 204, 96), (228, 184, 38), (44, 204, 96)),
        (" 6", "PIASTRI", "2:16.640", (228, 184, 38), (44, 204, 96), (228, 184, 38)),
        (" 7", "NORRIS", "2:16.788", (44, 204, 96), (228, 184, 38), (44, 204, 96)),
        (" 8", "RUSSELL", "2:16.920", (228, 184, 38), (228, 184, 38), (44, 204, 96)),
        (" 9", "VANTHOOR", "2:17.105", (44, 204, 96), (228, 184, 38), (228, 184, 38)),
        ("10", "BORTOLOTTI", "2:17.290", (228, 184, 38), (228, 184, 38), (44, 204, 96)),
    ]
    for i, (p, drv, lap, s1, s2, s3) in enumerate(board):
        y = 240 + i * 72
        bg = (20, 29, 44) if i % 2 == 0 else (16, 24, 37)
        d.rectangle([58, y, 944, y + 60], fill=bg)
        d.rectangle([58, y, 120, y + 60], fill=(202, 28, 22) if i == 0 else (34, 48, 72))
        d.text((70, y + 10), p, fill=(246, 248, 252), font=f_row)
        d.text((142, y + 10), drv, fill=(238, 242, 248), font=f_row)
        d.text((442, y + 10), lap, fill=(195, 228, 255), font=f_row)
        for k, sc in enumerate((s1, s2, s3)):
            bx = 684 + k * 82
            d.rectangle([bx, y + 16, bx + 64, y + 44], fill=sc)

    # Right panel: Authentic 7.004 km Spa-Francorchamps Circuit Map parsed from SpaSurvey.inl!
    d.rectangle([1004, 168, 2006, 978], fill=(14, 20, 32), outline=(44, 60, 84), width=4)
    d.text((1040, 192), "CIRCUIT TRACK MAP — 19 FIA CORNERS", fill=(192, 208, 230), font=f_sub)
    pts = []
    survey_path = ROOT / "Source" / "UnrealTour" / "Track" / "SpaSurvey.inl"
    with open(survey_path, encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("//"):
                continue
            vals = [float(x) for x in s.strip("{},").split(",") if x.strip()]
            if len(vals) >= 2:
                pts.append((vals[0], vals[1]))
    arr = np.array(pts[::8])
    mn, mx = arr.min(0), arr.max(0)
    span = max(mx[0] - mn[0], mx[1] - mn[1])
    scale = 720.0 / span
    cx0, cy0 = 1505.0, 585.0
    mid = (mn + mx) * 0.5
    mpts = [(cx0 + (x - mid[0]) * scale, cy0 + (y - mid[1]) * scale) for x, y in arr]
    mpts.append(mpts[0])
    d.line(mpts, fill=(40, 56, 78), width=24)
    n = len(mpts)
    d.line(mpts[: n // 3 + 1], fill=(235, 52, 44), width=12)
    d.line(mpts[n // 3 : 2 * n // 3 + 1], fill=(242, 194, 34), width=12)
    d.line(mpts[2 * n // 3 :], fill=(56, 184, 246), width=12)
    sf = mpts[0]
    d.ellipse([sf[0] - 14, sf[1] - 14, sf[0] + 14, sf[1] + 14], fill=(255, 255, 255), outline=(220, 30, 30), width=4)
    d.text((1040, 916), "S1 EAU ROUGE-KEMMEL   S2 POUHON-STAVELOT   S3 BLANCHIMONT", fill=(168, 188, 212), font=f_sm)

    px_arr = np.asarray(img, dtype=np.float32)
    px_arr[::4, :, :] *= 0.86
    px_arr[:, ::4, :] *= 0.90
    Image.fromarray(np.clip(px_arr, 0, 255).astype(np.uint8)).save(OUT / "T_Spa_BigScreen.png")


def build_banner_textures():
    # Start/Finish Gantry Banner
    w, h = 2048, 384
    img = Image.new("RGB", (w, h), (168, 22, 18))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w, 34], fill=(18, 20, 24))
    d.rectangle([0, h - 42, w, h], fill=(234, 174, 18))
    d.rectangle([0, h - 54, w, h - 42], fill=(22, 24, 28))
    # Belgian chevron accents on left & right ends
    for sx in (52, w - 240):
        d.polygon([(sx, 304), (sx + 48, 304), (sx + 92, 64), (sx + 44, 64)], fill=(20, 22, 26))
        d.polygon([(sx + 60, 304), (sx + 108, 304), (sx + 152, 64), (sx + 104, 64)], fill=(238, 180, 22))
        d.polygon([(sx + 120, 304), (sx + 168, 304), (sx + 212, 64), (sx + 164, 64)], fill=(242, 244, 246))
    font = get_font(124)
    txt = "SPA-FRANCORCHAMPS"
    bb = d.textbbox((0, 0), txt, font=font)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    d.text(((w - tw) // 2 - bb[0], (h - th) // 2 - bb[1] - 8), txt, fill=(246, 248, 250), font=font)
    img.save(OUT / "T_Spa_GantryBanner.png")

    # Eau Rouge / Raidillon Grandstand Roof Fascia Banner
    w2, h2 = 2048, 256
    img2 = Image.new("RGB", (w2, h2), (24, 27, 32))
    d2 = ImageDraw.Draw(img2)
    d2.rectangle([0, 0, w2, 34], fill=(192, 26, 20))
    d2.rectangle([0, h2 - 34, w2, h2], fill=(234, 176, 18))
    f2 = get_font(96)
    txt2 = "EAU ROUGE   •   RAIDILLON   •   SPA"
    bb2 = d2.textbbox((0, 0), txt2, font=f2)
    tw2, th2 = bb2[2] - bb2[0], bb2[3] - bb2[1]
    d2.text(((w2 - tw2) // 2 - bb2[0], (h2 - th2) // 2 - bb2[1] - 2), txt2, fill=(244, 246, 248), font=f2)
    img2.save(OUT / "T_Spa_EauRougeBanner.png")


# ==============================================================================
# 2. P1.2 FIA Spa Trackside Micro-Furniture OBJs (cm, Z-up)
# ==============================================================================
def build_furniture():
    counts = {}
    for dist in (150, 100, 50):
        b = ObjBuilder()
        b.add_box("GalvSteel", 0.0, -44.0, 42.5, 4.5, 4.5, 85.0)
        b.add_box("GalvSteel", 0.0, +44.0, 42.5, 4.5, 4.5, 85.0)
        b.add_box("GalvSteel", 0.0, -44.0, 1.5, 24.0, 10.0, 3.0)
        b.add_box("GalvSteel", 0.0, +44.0, 1.5, 24.0, 10.0, 3.0)
        b.add_beveled_board("BoardEdge", f"BoardFace_{dist}", 0.0, 0.0, 118.0, 6.0, 124.0, 72.0, bevel=0.9)
        counts[f"SM_SpaBrakeBoard_{dist}"] = b.write(OUT / f"SM_SpaBrakeBoard_{dist}.obj")

    # Wave 2A: FIA Tyre-Wall Conveyor Belt with Visible 3D Nested Tyre Stacks & Scuffed Rubber Belt!
    b = ObjBuilder()
    b.add_box("RubberBelt", 0.0, 0.0, 52.0, 200.0, 8.0, 104.0)
    b.add_box("RubberBelt", 0.0, 0.0, 96.0, 200.0, 10.5, 11.0)
    b.add_box("RubberBelt", 0.0, 0.0, 52.0, 200.0, 9.6, 8.0)
    b.add_box("RubberBelt", 0.0, 0.0, 8.0, 200.0, 10.5, 11.0)
    b.add_box("SpaRed", -50.0, 0.0, 98.0, 96.0, 11.2, 7.0)
    b.add_box("SpaYellow", +50.0, 0.0, 98.0, 96.0, 11.2, 7.0)
    for sx in (-74.0, 0.0, 74.0):
        b.add_box("GalvSteel", sx, 0.0, 52.0, 5.5, 11.8, 98.0)
    # Visible 3D nested cylindrical rubber tyre stacks behind & crowning slightly above conveyor belt
    for tx in (-66.0, 0.0, +66.0):
        for tz0, tz1 in ((0.0, 34.0), (35.0, 69.0), (70.0, 107.0)):
            b.add_cylinder_z("RubberBelt", tx, +35.0, tz0, tz1, 31.5, 31.5, segs=12)
        b.add_cylinder_z("DrainSump", tx, +35.0, 105.5, 107.6, 17.5, 17.5, segs=10)
    for tx in (-33.0, +33.0):
        for tz0, tz1 in ((0.0, 34.0), (35.0, 69.0), (70.0, 105.0)):
            b.add_cylinder_z("RubberBelt", tx, +84.0, tz0, tz1, 31.0, 31.0, segs=10)
    counts["SM_SpaTyreConveyorBelt"] = b.write(OUT / "SM_SpaTyreConveyorBelt.obj")

    # FIA Glowing LED Marshal Flag Panel
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 34.0, 34.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 215.0, 5.2, segs=10)
    b.add_box("DarkSteel", 0.0, 0.0, 242.0, 18.0, 98.0, 76.0, front_x_mat="MarshalLED")
    b.add_box("DarkSteel", -14.0, 0.0, 279.0, 16.0, 100.0, 3.5)
    b.add_box("DarkSteel", -14.0, -49.0, 242.0, 16.0, 3.5, 76.0)
    b.add_box("DarkSteel", -14.0, +49.0, 242.0, 16.0, 3.5, 76.0)
    counts["SM_SpaMarshalLEDPanel"] = b.write(OUT / "SM_SpaMarshalLEDPanel.obj")

    # Multi-team Spa Pit Wall Timing Stand
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 10.0, 520.0, 165.0, 20.0)
    for sx in (-248.0, -82.0, +82.0, +248.0):
        b.add_box("DarkSteel", sx, -72.0, 128.0, 10.0, 10.0, 236.0)
        b.add_box("DarkSteel", sx, +70.0, 62.0, 9.0, 9.0, 104.0)
    # Track-facing side (+Y in OBJ -> -Y in UE -> faces left toward track when on right pit wall!)
    b.add_box("DarkSteel", 0.0, +76.0, 62.0, 512.0, 6.0, 96.0)
    b.add_box("SpaRed", 0.0, +79.5, 96.0, 506.0, 2.5, 16.0)
    b.add_box("SpaYellow", 0.0, +79.5, 76.0, 506.0, 2.5, 10.0)
    b.add_box("DarkSteel", 0.0, +42.0, 106.0, 504.0, 58.0, 6.0)
    for mx in (-185.0, -62.0, +62.0, +185.0):
        b.add_box("DarkSteel", mx, +58.0, 134.0, 96.0, 8.0, 44.0)
        b.add_quad("PitMonitor",
                   (mx + 45.0, +53.5, 114.0), (mx - 45.0, +53.5, 114.0),
                   (mx - 45.0, +53.5, 154.0), (mx + 45.0, +53.5, 154.0),
                   (0, 0), (1, 0), (1, 1), (0, 1))
        b.add_box("RubberBelt", mx, -24.0, 66.0, 46.0, 46.0, 10.0)
        b.add_box("RubberBelt", mx, -46.0, 104.0, 44.0, 10.0, 74.0)
        b.add_cylinder_z("GalvSteel", mx, -24.0, 20.0, 62.0, 4.5, segs=8)
    b.add_box("DarkSteel", 0.0, +4.0, 246.0, 536.0, 188.0, 12.0)
    b.add_box("SpaRed", 0.0, +98.5, 246.0, 532.0, 3.0, 9.0)
    counts["SM_SpaPitWallStand"] = b.write(OUT / "SM_SpaPitWallStand.obj")

    # FIA Pit-Lane 80 km/h Speed Limit Sign
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 28.0, 28.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 242.0, 4.5, segs=10)
    b.add_box("GalvSteel", 2.0, 0.0, 250.0, 3.5, 56.0, 56.0)
    b.add_disc_x("PitSpeed80", -2.5, 0.0, 250.0, 42.0, segs=24, facing_neg_x=True)
    b.add_disc_x("GalvSteel", 3.8, 0.0, 250.0, 42.0, segs=24, facing_neg_x=False)
    counts["SM_SpaPitSpeedSign_80"] = b.write(OUT / "SM_SpaPitSpeedSign_80.obj")

    # FIA 5-Pod Red Start Light Housing
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 24.0, 28.0, 440.0, 16.0)
    for i in range(5):
        py = (i - 2) * 86.0
        b.add_box("DarkSteel", -4.0, py, -18.0, 26.0, 46.0, 74.0)
        for lz in (-36.0, +2.0):
            b.add_disc_x("StartLightRed", -18.0, py, lz, 14.5, segs=18, facing_neg_x=True)
            b.add_box("DarkSteel", -26.0, py, lz + 15.5, 18.0, 32.0, 3.0)
    counts["SM_SpaStartLightPod"] = b.write(OUT / "SM_SpaStartLightPod.obj")

    # Armco Guardrail I-beam H-Post + FIA Red/White Reflector
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 62.0, 3.4, 11.5, 124.0)
    b.add_box("GalvSteel", -5.4, 0.0, 62.0, 2.2, 12.0, 124.0)
    b.add_box("GalvSteel", +5.4, 0.0, 62.0, 2.2, 12.0, 124.0)
    b.add_box("DarkSteel", 0.0, 0.0, 130.0, 6.2, 12.5, 15.0)
    b.add_box("RedReflector", -3.9, 0.0, 131.0, 1.8, 9.8, 11.0)
    b.add_box("WhiteReflector", +3.9, 0.0, 131.0, 1.8, 9.8, 11.0)
    counts["SM_SpaArmcoPostReflector"] = b.write(OUT / "SM_SpaArmcoPostReflector.obj")

    # Flush Slotted Cast-Iron Drainage Grate
    b = ObjBuilder()
    b.add_box("DrainSump", 0.0, 0.0, 0.25, 92.0, 15.0, 0.5)
    b.add_box("DarkSteel", 0.0, -8.2, 0.50, 96.0, 1.6, 1.0)
    b.add_box("DarkSteel", 0.0, +8.2, 0.50, 96.0, 1.6, 1.0)
    b.add_box("DarkSteel", -47.0, 0.0, 0.50, 2.0, 18.0, 1.0)
    b.add_box("DarkSteel", +47.0, 0.0, 0.50, 2.0, 18.0, 1.0)
    for i in range(11):
        sx = -40.0 + i * 8.0
        b.add_box("DarkSteel", sx, 0.0, 0.60, 3.2, 15.2, 0.9)
    counts["SM_SpaDrainageGrate"] = b.write(OUT / "SM_SpaDrainageGrate.obj")

    # Giant Spa Race-Day Broadcast LED BigScreen (14 m wide x 7 m screen elevated on twin steel truss towers)
    b = ObjBuilder()
    # Concrete base plinth extending deeply into hillside slopes (Z=-260..+30 cm)
    b.add_box("Concrete", 0.0, 0.0, -115.0, 240.0, 1150.0, 290.0)
    # Twin structural steel truss towers (Y = -420, +420; Z = -180..640 cm)
    for ty in (-420.0, +420.0):
        b.add_box("DarkSteel", 0.0, ty, 240.0, 62.0, 62.0, 840.0)
        b.add_box("GalvSteel", 0.0, ty, 190.0, 74.0, 74.0, 14.0)
        b.add_box("GalvSteel", 0.0, ty, 410.0, 74.0, 74.0, 14.0)
    # Cross truss beam
    b.add_box("DarkSteel", 0.0, 0.0, 560.0, 48.0, 920.0, 54.0)
    # Outer bezel cabinet (1440 cm wide along Y, 740 cm tall Z=580..1320 cm, screen facing -X)
    b.add_box("DarkSteel", 0.0, 0.0, 950.0, 88.0, 1460.0, 760.0)
    # Belgian red-yellow top & bottom trim bars
    b.add_box("SpaRed", -46.0, 0.0, 1344.0, 16.0, 1464.0, 32.0)
    b.add_box("SpaYellow", -46.0, 0.0, 558.0, 16.0, 1464.0, 24.0)
    # Glowing 2K LED display face (facing -X)
    b.add_quad(
        "SpaBigScreen",
        (-45.5, +695.0, 598.0), (-45.5, -695.0, 598.0),
        (-45.5, -695.0, 1302.0), (-45.5, +695.0, 1302.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    counts["SM_SpaBigScreen"] = b.write(OUT / "SM_SpaBigScreen.obj")
    return counts


# ==============================================================================
# 3. P1.2 Iconic Spa-Francorchamps Architectural Landmarks (cm, Z-up)
#    Convention: FRONT faces -Y in OBJ (= +Y in UE, i.e. toward track when on Left side)
# ==============================================================================
def build_landmarks():
    counts = {}

    # (A) Iconic Eau Rouge / Raidillon Steep Hillside Grandstand (96 m x 22 m x 19.5 m) — Track 1.1 Wave 1 Podium Detail!
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +220.0, -475.0, 9800.0, 2100.0, 1550.0, world_uv=True)
    b.add_box("Concrete", 0.0, -800.0, -340.0, 9800.0, 120.0, 1400.0, world_uv=True)
    # Track 1.1 Wave 1: Break up the 98 m bare concrete retaining podium with structural vertical pilasters,
    # mid-wall inspection gallery ledge + galvanized guardrail, expansion joint reveals, service doors & stairs!
    for px in range(-4550, 4600, 650):
        # Tapered concrete buttress pilaster rib projecting proud of the front base wall (-Y in OBJ = +Y in UE)
        b.add_box("Concrete", float(px), -882.0, -360.0, 68.0, 56.0, 1360.0, world_uv=True)
        b.add_box("DarkSteel", float(px) + 325.0, -862.0, -340.0, 12.0, 12.0, 1340.0)
    # Mid-height horizontal service walkway ledge (Z = -140 cm) + safety guardrail along full 98 m face
    b.add_box("Concrete", 0.0, -905.0, -140.0, 9820.0, 130.0, 38.0, world_uv=True)
    b.add_box("DarkSteel", 0.0, -972.0, -140.0, 9824.0, 10.0, 42.0)
    b.add_handrail("GalvSteel", (-4840.0, -955.0, -120.0), (+4840.0, -955.0, -120.0), height=96.0, post_step=320.0)
    # Lower concrete plinth shadow band & maintenance service doors along podium face
    b.add_box("Concrete", 0.0, -885.0, -840.0, 9840.0, 90.0, 420.0, world_uv=True)
    for dx in (-2600.0, 0.0, +2600.0):
        b.add_box("DarkSteel", dx, -870.0, -25.0, 150.0, 26.0, 215.0)
        b.add_box("GalvSteel", dx, -884.0, +86.0, 168.0, 18.0, 14.0)
    # Twin exterior galvanized maintenance access staircases climbing from lower walkway up to front concourse!
    for sx_base, sdir in ((-3900.0, +1.0), (+3900.0, -1.0)):
        n_st = 18
        for si in range(n_st):
            t = si / float(n_st - 1)
            st_x = sx_base + sdir * (t * 620.0)
            st_z = -120.0 + t * 440.0
            b.add_box("DarkSteel", st_x, -990.0, st_z, 44.0, 96.0, 18.0)
        b.add_beam("GalvSteel", (sx_base, -1036.0, -20.0), (sx_base + sdir * 620.0, -1036.0, 420.0), 3.6, segs=6)
        b.add_beam("GalvSteel", (sx_base, -1036.0, -70.0), (sx_base + sdir * 620.0, -1036.0, 370.0), 2.4, segs=6)
        for pi in range(5):
            pt = pi / 4.0
            b.add_beam("GalvSteel", (sx_base + sdir * pt * 620.0, -1036.0, -120.0 + pt * 440.0),
                       (sx_base + sdir * pt * 620.0, -1036.0, -20.0 + pt * 440.0), 2.8, segs=6)
    for rx in (-4880.0, +4880.0):
        for ry in (-600.0, -100.0, +400.0, +900.0):
            b.add_beveled_pillar("DarkSteel", rx, ry, -840.0, 360.0, 46.0, 72.0, segs=8)
    b.add_box("SpaRed", 0.0, -864.0, 340.0, 9760.0, 16.0, 36.0)
    b.add_box("SpaYellow", 0.0, -864.0, 304.0, 9760.0, 16.0, 22.0)
    b.add_handrail("GalvSteel", (-4860.0, -800.0, 360.0), (+4860.0, -800.0, 360.0), height=98.0, post_step=280.0)

    # 14 steep raked Belgian spectator tiers segmented into 6 spectator bays with backrest ledges!
    er_aisles = (-3800.0, -1900.0, 0.0, +1900.0, +3800.0)
    er_bays = [(-4740.0, -3910.0), (-3690.0, -2010.0), (-1790.0, -110.0), (+110.0, +1790.0), (+2010.0, +3690.0), (+3910.0, +4740.0)]
    tiers = 14
    for t in range(tiers):
        ty = -680.0 + t * 112.0
        tz = 330.0 + t * 62.0
        b.add_box("Concrete", 0.0, ty, tz - 18.0, 9560.0, 114.0, 42.0, world_uv=True)
        seat_mat = "SpaRed" if (t % 5 in (0, 1)) else ("SpaYellow" if (t % 5 == 4) else "SeatDark")
        for x0, x1 in er_bays:
            b.add_individual_seats_row(seat_mat, x0, x1, ty, tz, pitch=56.0)
    # Vomitory spectator entrance portals along mid-tier aisles
    for ax in (-1900.0, 0.0, +1900.0):
        b.add_box("Concrete", ax, -340.0, 560.0, 215.0, 150.0, 220.0, world_uv=True)
        b.add_box("DarkSteel", ax, -412.0, 540.0, 148.0, 22.0, 185.0)

    # 5 Actual Stepped Concrete Aisle Staircases + Center Tubular Safety Handrails!
    for ax in er_aisles:
        b.add_aisle_staircase("Concrete", "GalvSteel", ax, -720.0, 315.0, +820.0, 1145.0, width=185.0, steps=28)

    # Rear hospitality VIP glass concourse pavilion at top of tiers (front & rear glazing + mullions)
    b.add_box("Cladding", 0.0, +1040.0, 1360.0, 9600.0, 380.0, 420.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +844.0, 1380.0, 9320.0, 24.0, 300.0)
    b.add_box("ArchGlass", 0.0, +1236.0, 1380.0, 9120.0, 22.0, 260.0)
    for mx in range(-4400, 4600, 440):
        b.add_box("DarkSteel", float(mx), +828.0, 1380.0, 16.0, 26.0, 340.0)
        b.add_box("DarkSteel", float(mx), +1250.0, 1380.0, 16.0, 24.0, 280.0)

    # Beveled structural steel towers & OPEN DIAGONAL STEEL ROOF TRUSS WEBBING (9 structural bents)!
    for bx in range(-4600, 4800, 1150):
        b.add_beveled_pillar("DarkSteel", float(bx), +1180.0, 60.0, 1780.0, 74.0, 74.0, segs=8)
        b.add_roof_truss_web("DarkSteel", "GalvSteel", float(bx), -1100.0, +1300.0, 1785.0, -9.5, 78.0, 176.0, bays=7)
        b.add_beam("DarkSteel", (float(bx), +1180.0, 1340.0), (float(bx), +640.0, 1590.0), 14.0, segs=6)
        b.add_spotlight_housing("DarkSteel", "ArchGlass", float(bx), -960.0, 1850.0, aim_neg_x=True)
    for py in (-780.0, -120.0, +520.0, +1080.0):
        pz = 1775.0 + (py - 100.0) * math.tan(math.radians(-9.5))
        b.add_beam("DarkSteel", (-4880.0, py, pz), (+4880.0, py, pz), 11.0, segs=6)

    # Dramatic cantilevered Belgian red roof canopy sweeping forward + rooftop HVAC & comms mast!
    b.add_pitched_slab("SpaRoofRed", 0.0, +100.0, 1830.0, 9960.0, 2500.0, 60.0, pitch_x_deg=-9.5)
    for hx in (-3000.0, 0.0, +3000.0):
        b.add_hvac_unit("Cladding", "DarkSteel", hx, +1060.0, 1695.0, 380.0, 240.0, 115.0)
    b.add_comms_mast("GalvSteel", "Cladding", 0.0, +1160.0, 1695.0, height=460.0)
    # Track 3.1 Wave 3: 2K TrimSheet v2 architectural relief (acoustic soffit, folded aluminum fascia, deep louvers & weathered brick podium)
    b.add_trim_quad("TrimWeathered", (-4920.0, -1100.0, 1796.0), (+4920.0, -1100.0, 1796.0), (+4920.0, +1150.0, 1592.0), (-4920.0, +1150.0, 1592.0), "acoustic_soffit", 22.0)
    b.add_trim_quad("TrimWeathered", (-4950.0, -1142.0, 1875.0), (+4950.0, -1142.0, 1875.0), (+4950.0, -1142.0, 1938.0), (-4950.0, -1142.0, 1938.0), "folded_aluminum", 24.0)
    b.add_trim_quad("TrimWeathered", (-4760.0, +842.0, 1152.0), (+4760.0, +842.0, 1152.0), (+4760.0, +842.0, 1230.0), (-4760.0, +842.0, 1230.0), "deep_louver", 20.0)
    b.add_trim_quad("TrimWarm", (-4860.0, -866.0, -120.0), (+4860.0, -866.0, -120.0), (+4860.0, -866.0, 290.0), (-4860.0, -866.0, 290.0), "weathered_brick", 20.0)
    # Front roof fascia banner ("EAU ROUGE • RAIDILLON • SPA") facing -Y in OBJ (= +Y in UE!)
    b.add_quad(
        "EauRougeBanner",
        (-4920.0, -1140.0, 1938.0), (+4920.0, -1140.0, 1938.0),
        (+4920.0, -1140.0, 2103.0), (-4920.0, -1140.0, 2103.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_box("DarkSteel", 0.0, -1124.0, 2020.0, 9960.0, 28.0, 176.0)
    counts["SM_SpaEauRougeStand"] = b.write(OUT / "SM_SpaEauRougeStand.obj")

    # (B) Main Straight & La Source Covered Grandstand (74 m x 17 m x 15 m) — WAVE 2B OVERHAUL!
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +120.0, -120.0, 7560.0, 1740.0, 540.0, world_uv=True)
    b.add_box("Concrete", 0.0, -720.0, 130.0, 7560.0, 96.0, 260.0, world_uv=True)
    b.add_box("SpaRed", 0.0, -772.0, 242.0, 7520.0, 14.0, 32.0)
    b.add_box("SpaYellow", 0.0, -772.0, 212.0, 7520.0, 14.0, 18.0)
    b.add_handrail("GalvSteel", (-3740.0, -720.0, 260.0), (+3740.0, -720.0, 260.0), height=94.0, post_step=270.0)

    ms_aisles = (-2400.0, -800.0, +800.0, +2400.0)
    ms_bays = [(-3640.0, -2500.0), (-2300.0, -900.0), (-700.0, +700.0), (+900.0, +2300.0), (+2500.0, +3640.0)]
    for t in range(11):
        ty = -610.0 + t * 108.0
        tz = 240.0 + t * 52.0
        b.add_box("Concrete", 0.0, ty, tz - 16.0, 7400.0, 110.0, 38.0, world_uv=True)
        seat_mat = "SpaRed" if (t % 4 in (0, 1)) else "SeatDark"
        for x0, x1 in ms_bays:
            b.add_individual_seats_row(seat_mat, x0, x1, ty, tz, pitch=56.0)
    for ax in ms_aisles:
        b.add_aisle_staircase("Concrete", "GalvSteel", ax, -650.0, 225.0, +520.0, 770.0, width=165.0, steps=22)

    # Rear concourse cladding & VIP windows with mullions
    b.add_box("Cladding", 0.0, +820.0, 740.0, 7440.0, 340.0, 740.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +644.0, 960.0, 7180.0, 22.0, 240.0)
    b.add_box("ArchGlass", 0.0, +994.0, 940.0, 6920.0, 20.0, 220.0)
    for mx in range(-3400, 3500, 425):
        b.add_box("DarkSteel", float(mx), +630.0, 960.0, 14.0, 22.0, 260.0)
    # Beveled rear columns + OPEN DIAGONAL STEEL ROOF TRUSS WEBBING (8 structural bents)!
    for bx in range(-3500, 3700, 1000):
        b.add_beveled_pillar("DarkSteel", float(bx), +940.0, 60.0, 1380.0, 64.0, 64.0, segs=8)
        b.add_roof_truss_web("DarkSteel", "GalvSteel", float(bx), -900.0, +1040.0, 1405.0, -7.5, 64.0, 138.0, bays=6)
        b.add_spotlight_housing("DarkSteel", "ArchGlass", float(bx), -780.0, 1455.0, aim_neg_x=True)
    b.add_pitched_slab("SpaRoofRed", 0.0, +80.0, 1435.0, 7680.0, 2060.0, 50.0, pitch_x_deg=-7.5)
    b.add_trim_quad("TrimWeathered", (-3820.0, -900.0, 1408.0), (+3820.0, -900.0, 1408.0), (+3820.0, +940.0, 1265.0), (-3820.0, +940.0, 1265.0), "acoustic_soffit", 18.0)
    b.add_trim_quad("TrimWeathered", (-3840.0, -946.0, 1518.0), (+3840.0, -946.0, 1518.0), (+3840.0, -946.0, 1612.0), (-3840.0, -946.0, 1612.0), "folded_aluminum", 18.0)
    b.add_trim_quad("TrimWeathered", (-3680.0, +642.0, 780.0), (+3680.0, +642.0, 780.0), (+3680.0, +642.0, 848.0), (-3680.0, +642.0, 848.0), "deep_louver", 16.0)
    b.add_box("DarkSteel", 0.0, -930.0, 1565.0, 7680.0, 24.0, 92.0)
    b.add_box("SpaYellow", 0.0, -944.0, 1550.0, 7640.0, 12.0, 26.0)
    b.add_hvac_unit("Cladding", "DarkSteel", -1800.0, +820.0, 1370.0, 340.0, 220.0, 105.0)
    b.add_hvac_unit("Cladding", "DarkSteel", +1800.0, +820.0, 1370.0, 340.0, 220.0, 105.0)
    counts["SM_SpaMainGrandstand"] = b.write(OUT / "SM_SpaMainGrandstand.obj")

    # (C) Modern Spa F1 Pit Complex & Paddock Building (88 m x 18 m x 12.8 m) — WAVE 2B OVERHAUL!
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -140.0, 9000.0, 2040.0, 340.0, world_uv=True)
    # Recessed core shifted back (+Y) to carve true 6.0 m deep OPEN pit garage bays on pit-lane front (-Y)!
    b.add_box("Cladding", 0.0, +100.0, 820.0, 8800.0, 1380.0, 680.0, world_uv=True)
    b.add_box("Concrete", 0.0, +340.0, 230.0, 8760.0, 740.0, 460.0, world_uv=True)
    # 12 true open-depth F1 garage bays (front -Y = -660..-40 cm) + 12 paddock service bays (rear +Y)
    for i in range(12):
        gx = -3960.0 + i * 720.0
        b.add_open_garage_interior(gx, -680.0, 610.0, 580.0, 395.0, "SpaRed")
        b.add_beveled_pillar("Concrete", gx - 360.0, -714.0, 20.0, 510.0, 112.0, 84.0, segs=8)
        # Rear paddock loading shutter
        b.add_box("DarkSteel", gx, +780.0, 230.0, 560.0, 145.0, 395.0)
        b.add_box("RubberBelt", gx, +736.0, 220.0, 510.0, 16.0, 370.0)
        b.add_beveled_pillar("Concrete", gx - 360.0, +896.0, 20.0, 510.0, 108.0, 82.0, segs=8)
    b.add_beveled_pillar("Concrete", +4320.0, -714.0, 20.0, 510.0, 112.0, 84.0, segs=8)
    b.add_beveled_pillar("Concrete", +4320.0, +896.0, 20.0, 510.0, 108.0, 82.0, segs=8)
    # Mid-level cantilevered Paddock Club balcony deck + glass balustrade + tubular handrail (front & rear!)
    b.add_box("DarkSteel", 0.0, -820.0, 520.0, 8920.0, 280.0, 42.0)
    b.add_box("ArchGlass", 0.0, -948.0, 600.0, 8840.0, 12.0, 120.0)
    b.add_handrail("GalvSteel", (-4440.0, -948.0, 548.0), (+4440.0, -948.0, 548.0), height=114.0, post_step=290.0)
    # Rear paddock canopy awning & walkway
    b.add_pitched_slab("DarkSteel", 0.0, +1060.0, 495.0, 8860.0, 340.0, 26.0, pitch_x_deg=-5.0)
    b.add_exterior_stair_tower("DarkSteel", "GalvSteel", -2860.0, +1140.0, 30.0, 1120.0, width=260.0, depth=350.0)
    b.add_exterior_stair_tower("DarkSteel", "GalvSteel", +2860.0, +1140.0, 30.0, 1120.0, width=260.0, depth=350.0)
    # Upper floor full-height reflective Paddock Club VIP curtain glazing with mullions (front & rear!)
    b.add_box("ArchGlass", 0.0, -600.0, 830.0, 8560.0, 26.0, 460.0)
    b.add_box("ArchGlass", 0.0, +800.0, 830.0, 8560.0, 26.0, 440.0)
    for mx in range(-4200, 4400, 350):
        b.add_box("DarkSteel", float(mx), -618.0, 830.0, 18.0, 36.0, 480.0)
        b.add_box("DarkSteel", float(mx), +818.0, 830.0, 18.0, 36.0, 460.0)
    # Roof parapet + dramatic overhanging Spa red & yellow motorsport fascia + TrimSheet v2 soffit/fascia/louvers!
    b.add_box("DarkSteel", 0.0, -60.0, 1170.0, 9040.0, 2120.0, 92.0)
    b.add_trim_quad("TrimWeathered", (-4500.0, -1122.0, 1122.0), (+4500.0, -1122.0, 1122.0), (+4500.0, -1122.0, 1218.0), (-4500.0, -1122.0, 1218.0), "folded_aluminum", 22.0)
    b.add_trim_quad("TrimWeathered", (-4480.0, -1110.0, 1121.0), (+4480.0, -1110.0, 1121.0), (+4480.0, -600.0, 1121.0), (-4480.0, -600.0, 1121.0), "acoustic_soffit", 22.0)
    b.add_trim_quad("TrimWeathered", (-4380.0, -606.0, 1055.0), (+4380.0, -606.0, 1055.0), (+4380.0, -606.0, 1120.0), (-4380.0, -606.0, 1120.0), "deep_louver", 20.0)
    b.add_box("SpaRed", 0.0, -1124.0, 1185.0, 9020.0, 18.0, 54.0)
    b.add_box("SpaYellow", 0.0, -1124.0, 1142.0, 9020.0, 18.0, 24.0)
    for hx in (-3200.0, -1600.0, 0.0, +1600.0, +3200.0):
        b.add_hvac_unit("Cladding", "DarkSteel", hx, +200.0, 1216.0, 440.0, 270.0, 130.0)
    b.add_handrail("GalvSteel", (-4460.0, +960.0, 1216.0), (+4460.0, +960.0, 1216.0), height=106.0, post_step=320.0)
    b.add_comms_mast("GalvSteel", "Cladding", -1200.0, +420.0, 1216.0, height=480.0)
    b.add_comms_mast("GalvSteel", "Cladding", +1200.0, +420.0, 1216.0, height=460.0)
    counts["SM_SpaF1PitBuilding"] = b.write(OUT / "SM_SpaF1PitBuilding.obj")

    # (D) Spa Race Control & Timing Tower (18 m x 14 m x 25 m) — Wave 2B detailed
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -120.0, 1960.0, 1560.0, 320.0, world_uv=True)
    b.add_box("Concrete", 0.0, 0.0, 420.0, 1720.0, 1340.0, 840.0, world_uv=True)
    for cx in (-850.0, +850.0):
        for cy in (-660.0, +660.0):
            b.add_beveled_pillar("Concrete", cx, cy, 40.0, 1780.0, 92.0, 92.0, segs=8)
    b.add_box("ArchGlass", 0.0, -676.0, 520.0, 1460.0, 22.0, 320.0)
    b.add_box("ArchGlass", 0.0, +676.0, 520.0, 1460.0, 22.0, 320.0)
    b.add_box("Cladding", 0.0, 0.0, 1300.0, 1560.0, 1220.0, 920.0, world_uv=True)
    for fz in (1080.0, 1480.0):
        b.add_box("ArchGlass", 0.0, -618.0, fz, 1440.0, 24.0, 260.0)
        b.add_box("ArchGlass", 0.0, +618.0, fz, 1440.0, 24.0, 260.0)
        b.add_box("ArchGlass", -788.0, 0.0, fz, 24.0, 1080.0, 260.0)
        b.add_box("ArchGlass", +788.0, 0.0, fz, 24.0, 1080.0, 260.0)
        b.add_box("DarkSteel", 0.0, 0.0, fz - 150.0, 1620.0, 1280.0, 32.0)
        for mx in (-520.0, -260.0, 0.0, +260.0, +520.0):
            b.add_box("DarkSteel", mx, -634.0, fz, 14.0, 22.0, 275.0)
            b.add_box("DarkSteel", mx, +634.0, fz, 14.0, 22.0, 275.0)
    b.add_box("DarkSteel", 0.0, -80.0, 1800.0, 1780.0, 1460.0, 64.0)
    b.add_box("ArchGlass", 0.0, -80.0, 2000.0, 1680.0, 1360.0, 340.0)
    for mx in (-840.0, -420.0, 0.0, +420.0, +840.0):
        b.add_box("DarkSteel", mx, -764.0, 2000.0, 22.0, 26.0, 360.0)
    b.add_box("DarkSteel", 0.0, -80.0, 2210.0, 1860.0, 1540.0, 88.0)
    b.add_trim_quad("TrimWeathered", (-932.0, -854.0, 2166.0), (+932.0, -854.0, 2166.0), (+932.0, -854.0, 2254.0), (-932.0, -854.0, 2254.0), "folded_aluminum", 5.0)
    b.add_trim_quad("TrimWeathered", (-880.0, -808.0, 1766.0), (+880.0, -808.0, 1766.0), (+880.0, -610.0, 1766.0), (-880.0, -610.0, 1766.0), "acoustic_soffit", 5.0)
    b.add_trim_quad("TrimWeathered", (-782.0, -622.0, 852.0), (+782.0, -622.0, 852.0), (+782.0, -622.0, 926.0), (-782.0, -622.0, 926.0), "deep_louver", 4.0)
    b.add_box("SpaRed", 0.0, -856.0, 2224.0, 1840.0, 18.0, 48.0)
    b.add_box("SpaYellow", 0.0, -856.0, 2184.0, 1840.0, 18.0, 24.0)
    b.add_hvac_unit("Cladding", "DarkSteel", -400.0, +180.0, 2254.0, 340.0, 240.0, 110.0)
    b.add_hvac_unit("Cladding", "DarkSteel", +400.0, +180.0, 2254.0, 340.0, 240.0, 110.0)
    b.add_handrail("GalvSteel", (-880.0, -800.0, 2254.0), (+880.0, -800.0, 2254.0), 104.0, 230.0)
    b.add_handrail("GalvSteel", (-880.0, +640.0, 2254.0), (+880.0, +640.0, 2254.0), 104.0, 230.0)
    b.add_comms_mast("GalvSteel", "Cladding", 0.0, +180.0, 2254.0, height=560.0)
    counts["SM_SpaRaceControlTower"] = b.write(OUT / "SM_SpaRaceControlTower.obj")

    # (E) Classic Red-Roofed Historic Belgian Spa Endurance Pit Complex (76 m x 16 m x 12.5 m) — Wave 2 Open Garages!
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -280.0, 7760.0, 1720.0, 640.0, world_uv=True)
    # Upper floor spans full depth; ground floor shifted back (+Y) to carve true open Endurance garage depth!
    b.add_box("HeritageWall", 0.0, 0.0, 650.0, 7600.0, 1420.0, 420.0, world_uv=True)
    b.add_box("HeritageWall", 0.0, +270.0, 225.0, 7600.0, 880.0, 430.0, world_uv=True)
    for i in range(10):
        gx = -3240.0 + i * 720.0
        # Open heritage Endurance garage bay (5.2 m deep) with half-open shutter, LED light troughs & pit boom!
        b.add_open_garage_interior(gx, -710.0, 520.0, 560.0, 365.0, "SpaRed")
        b.add_beveled_pillar("Concrete", gx - 360.0, -760.0, 20.0, 435.0, 86.0, 72.0, segs=8)
        b.add_box("ArchGlass", gx, -722.0, 610.0, 440.0, 22.0, 185.0)
        b.add_box("DarkSteel", gx, -736.0, 610.0, 16.0, 20.0, 195.0)
        # Rear paddock bay doors & upper windows
        b.add_box("DarkSteel", gx, +716.0, 205.0, 480.0, 24.0, 355.0)
        b.add_box("ArchGlass", gx, +718.0, 610.0, 420.0, 22.0, 180.0)
    b.add_beveled_pillar("Concrete", +3600.0, -760.0, 20.0, 435.0, 86.0, 72.0, segs=8)
    b.add_box("Concrete", 0.0, -810.0, 445.0, 7680.0, 140.0, 34.0, world_uv=True)
    b.add_box("SpaRed", 0.0, -884.0, 452.0, 7660.0, 14.0, 26.0)
    b.add_handrail("GalvSteel", (-3800.0, -860.0, 462.0), (+3800.0, -860.0, 462.0), height=96.0, post_step=280.0)
    b.add_pitched_slab("SpaRoofRed", 0.0, -455.0, 1020.0, 7920.0, 1020.0, 46.0, pitch_x_deg=24.0)
    b.add_pitched_slab("SpaRoofRed", 0.0, +455.0, 1020.0, 7920.0, 1020.0, 46.0, pitch_x_deg=-24.0)
    b.add_box("DarkSteel", 0.0, 0.0, 1235.0, 7940.0, 52.0, 42.0)
    b.add_box("HeritageWall", -3760.0, 0.0, 980.0, 44.0, 1180.0, 280.0, world_uv=True)
    b.add_box("HeritageWall", +3760.0, 0.0, 980.0, 44.0, 1180.0, 280.0, world_uv=True)
    # Track 3.1 Wave 3: Historic Belgian weathered brick TrimSheet frieze & balcony acoustic soffit
    b.add_trim_quad("TrimWarm", (-3780.0, -714.0, 735.0), (+3780.0, -714.0, 735.0), (+3780.0, -714.0, 855.0), (-3780.0, -714.0, 855.0), "weathered_brick", 18.0)
    b.add_trim_quad("TrimWeathered", (-3820.0, -880.0, 426.0), (+3820.0, -880.0, 426.0), (+3820.0, -720.0, 426.0), (-3820.0, -720.0, 426.0), "acoustic_soffit", 18.0)
    counts["SM_SpaEndurancePits"] = b.write(OUT / "SM_SpaEndurancePits.obj")

    # (F) Spa Start/Finish Overhead Open Steel Lattice Gantry Truss (26 m span, clear height 7.8 m)
    #     PRESERVES 100% OF DYNAMIC 3D FIA StartGantryLights AT Z = 755..783 cm!
    b = ObjBuilder()
    for py in (-1340.0, +1340.0):
        b.add_box("Concrete", 0.0, py, -100.0, 210.0, 210.0, 240.0, world_uv=True)
        b.add_box("Concrete", 0.0, py, +32.0, 184.0, 184.0, 32.0, world_uv=True)
        # Open 3D Diagonal Steel Lattice Portal Tower (Z = 45..1000 cm)
        b.add_lattice_tower("DarkSteel", "GalvSteel", 0.0, py, 45.0, 1000.0, 60.0, 50.0, bays=6, chord_r=15.0, web_r=7.5)
    # Open Diagonal Steel Lattice Overhead Bridge Truss spanning Y = -1380..+1380 cm (Z = 782..1000 cm)
    truss_bays = 16
    y_min, y_max = -1380.0, +1380.0
    dy = (y_max - y_min) / float(truss_bays)
    for lx in (-64.0, +64.0):
        b.add_beam("DarkSteel", (lx, y_min, 788.0), (lx, y_max, 788.0), 13.0, segs=6)
        b.add_beam("GalvSteel", (lx, y_min, 994.0), (lx, y_max, 994.0), 13.0, segs=6)
    for j in range(truss_bays):
        y0 = y_min + j * dy
        y1 = y0 + dy
        for lx in (-64.0, +64.0):
            b.add_beam("DarkSteel", (lx, y0, 788.0), (lx, y0, 994.0), 7.5, segs=5)
            if j % 2 == 0:
                b.add_beam("GalvSteel", (lx, y0, 788.0), (lx, y1, 994.0), 7.0, segs=5)
            else:
                b.add_beam("GalvSteel", (lx, y0, 994.0), (lx, y1, 788.0), 7.0, segs=5)
        b.add_beam("DarkSteel", (-64.0, y0, 788.0), (+64.0, y0, 788.0), 7.5, segs=5)
        b.add_beam("DarkSteel", (-64.0, y0, 994.0), (+64.0, y0, 994.0), 7.5, segs=5)
        b.add_beam("GalvSteel", (-64.0, y0, 994.0), (+64.0, y1, 994.0), 5.5, segs=4)
    # Recessed sponsor backing frame + proud unobstructed "SPA-FRANCORCHAMPS" banners + TrimSheet v2 casing
    b.add_box("DarkSteel", 0.0, 0.0, 886.0, 154.0, 2240.0, 184.0)
    b.add_trim_quad("TrimWeathered", (-77.0, -1120.0, 792.0), (-77.0, +1120.0, 792.0), (+77.0, +1120.0, 792.0), (+77.0, -1120.0, 792.0), "acoustic_soffit", 8.0)
    b.add_trim_quad("TrimWeathered", (-77.0, -1122.0, 792.0), (+77.0, -1122.0, 792.0), (+77.0, -1122.0, 978.0), (-77.0, -1122.0, 978.0), "folded_aluminum", 1.5)
    b.add_trim_quad("TrimWeathered", (+77.0, +1122.0, 792.0), (-77.0, +1122.0, 792.0), (-77.0, +1122.0, 978.0), (+77.0, +1122.0, 978.0), "folded_aluminum", 1.5)
    b.add_quad(
        "GantryBanner",
        (-79.0, +1105.0, 796.0), (-79.0, -1105.0, 796.0),
        (-79.0, -1105.0, 972.0), (-79.0, +1105.0, 972.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_quad(
        "GantryBanner",
        (+79.0, -1105.0, 796.0), (+79.0, +1105.0, 796.0),
        (+79.0, +1105.0, 972.0), (+79.0, -1105.0, 972.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    # Rear Grated Steel Maintenance Catwalk (+X side, Z = 796 cm) + Tubular Safety Handrail!
    b.add_box("GalvSteel", +128.0, 0.0, 796.0, 94.0, 2660.0, 10.0)
    for cy in range(-1260, 1300, 315):
        b.add_beam("DarkSteel", (+74.0, float(cy), 792.0), (+172.0, float(cy), 792.0), 6.0, segs=5)
    b.add_handrail("GalvSteel", (+170.0, -1310.0, 801.0), (+170.0, +1310.0, 801.0), height=106.0, post_step=240.0)
    # 4 Overhead FIA Broadcast Camera Pods + 6 Angled Spotlight Housings + Telemetry Dishes!
    for cy in (-900.0, -300.0, +300.0, +900.0):
        b.add_camera_pod("DarkSteel", "ArchGlass", -88.0, cy, 744.0)
    for sy in (-1040.0, -620.0, -210.0, +210.0, +620.0, +1040.0):
        b.add_spotlight_housing("DarkSteel", "ArchGlass", -84.0, sy, 1014.0, aim_neg_x=True)
    b.add_comms_mast("GalvSteel", "Cladding", +105.0, -1240.0, 1000.0, height=280.0)
    b.add_comms_mast("GalvSteel", "Cladding", +105.0, +1240.0, 1000.0, height=280.0)
    counts["SM_SpaStartGantry"] = b.write(OUT / "SM_SpaStartGantry.obj")

    # (G) Wave 2A FIA Grade 1 Wire Catch-Fence Module for Spa Main Straight, La Source, Eau Rouge & Bus Stop
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 4.0, 424.0, 12.0, 8.0)
    for px in (-200.0, 0.0, +200.0):
        b.add_box("GalvSteel", px, 0.0, 132.0, 8.5, 10.5, 264.0)
        b.add_beam("GalvSteel", (px, 0.0, 260.0), (px, -50.0, 308.0), 4.5, segs=6)
    for hz in (38.0, 74.0, 110.0, 146.0, 182.0, 218.0, 254.0):
        b.add_box("GalvSteel", 0.0, 0.0, hz, 424.0, 2.6, 2.6)
    b.add_box("GalvSteel", 0.0, -25.0, 284.0, 424.0, 2.6, 2.6)
    b.add_box("GalvSteel", 0.0, -50.0, 308.0, 424.0, 3.0, 3.0)
    b.add_quad("WireMesh", (-212.0, 0.0, 8.0), (+212.0, 0.0, 8.0), (+212.0, 0.0, 260.0), (-212.0, 0.0, 260.0),
               (0.0, 0.0), (4.24, 0.0), (4.24, 2.52), (0.0, 2.52))
    b.add_quad("WireMesh", (-212.0, 0.0, 260.0), (+212.0, 0.0, 260.0), (+212.0, -50.0, 308.0), (-212.0, -50.0, 308.0),
               (0.0, 0.0), (4.24, 0.0), (4.24, 0.68), (0.0, 0.68))
    counts["SM_SpaCatchFence"] = b.write(OUT / "SM_SpaCatchFence.obj")
    return counts


# ==============================================================================
# 4. P1.3 Solid Opaque Nanite Ardennes Conifer Forest Trees (cm, Z-up, 12 m nominal)
#    ZERO alpha-masked cards -> maximum 4K Epic Nanite + VSM performance!
# ==============================================================================
def build_ardennes_foliage():
    counts = {}

    # (A) SM_SpaArdennesSpruce — Tall conical Belgian Ardennes Norway Spruce (1200 cm tall)
    b = ObjBuilder()
    rng = np.random.default_rng(70041)
    # Straight dark spruce trunk embedded 120 cm below origin so steep Ardennes slopes never expose roots
    b.add_foliage_limb("ArdennesFoliage", (0, 0, -120.0), (0, 0, 1140.0), 22.0, 22.0, 0.72, 0.08, rng, sides=7, is_needle=False)
    # 58 tiered whorls of drooping conical bough sprays (dense lower skirt -> crisp pointed alpine spire)
    num_boughs = 58
    for j in range(num_boughs):
        h = j / float(num_boughs)
        ang = j * 2.39996 + rng.uniform(-0.28, 0.28)
        ca, sa = math.cos(ang), math.sin(ang)
        length = (35.0 + 275.0 * ((1.0 - h) ** 0.86)) * rng.uniform(0.76, 1.16)
        z_root = 165.0 + h * 985.0
        # Classic Norway spruce gentle downward droop then upturned needle tips
        z_tip = z_root + (34.0 - 0.28 * length)
        root = (0.0, 0.0, z_root)
        tip = (ca * length, sa * length, z_tip)
        tone = (0.48 + 0.44 * h) * rng.uniform(0.84, 1.14)
        # Main sweeping conifer bough spray
        b.add_foliage_limb(
            "ArdennesFoliage",
            (ca * 10.0, sa * 10.0, z_root - 18.0),
            (tip[0], tip[1], z_tip + 22.0),
            0.26 * length + 22.0, 36.0, tone, 0.35, rng, sides=8, is_needle=True,
        )
        # Two lateral sub-fronds per major lower/mid bough for lush feathered silhouette
        if h < 0.82:
            for side in (-1.0, 1.0):
                px = ca * length * 0.56
                py = sa * length * 0.56
                pz = z_root + (z_tip - z_root) * 0.56
                lx = ca * 0.60 - sa * side * 0.80
                ly = sa * 0.60 + ca * side * 0.80
                sub_len = length * 0.44
                b.add_foliage_limb(
                    "ArdennesFoliage",
                    (px, py, pz),
                    (px + lx * sub_len, py + ly * sub_len, pz + rng.uniform(8.0, 32.0)),
                    0.15 * length + 14.0, 26.0, tone * 1.12, 0.35, rng, sides=7, is_needle=True,
                )
    # Pointed spruce crown spire
    b.add_foliage_limb("ArdennesFoliage", (0, 0, 1050.0), (0, 0, 1230.0), 46.0, 46.0, 0.96, 0.35, rng, sides=8, is_needle=True)
    counts["SM_SpaArdennesSpruce"] = b.write(OUT / "SM_SpaArdennesSpruce.obj")

    # (B) SM_SpaArdennesPine — Tall Ardennes Scots Pine with feathered multi-bough conifer crown (1200 cm)
    b = ObjBuilder()
    rng = np.random.default_rng(70042)
    lean_x, lean_y = 22.0, -16.0
    b.add_foliage_limb("ArdennesFoliage", (0, 0, -120.0), (lean_x * 0.5, lean_y * 0.5, 640.0), 23.0, 23.0, 0.84, 0.08, rng, sides=7, is_needle=False)
    b.add_foliage_limb("ArdennesFoliage", (lean_x * 0.5, lean_y * 0.5, 620.0), (lean_x, lean_y, 1140.0), 15.0, 15.0, 0.80, 0.08, rng, sides=6, is_needle=False)
    # 44 finely feathered horizontal/sweeping Scots pine boughs (Z = 420..1195 cm, bare red-barked lower stem)
    num_pine = 44
    for j in range(num_pine):
        h = j / float(num_pine)
        ang = j * 2.39996 + rng.uniform(-0.34, 0.34)
        ca, sa = math.cos(ang), math.sin(ang)
        # Broader irregular pine silhouette peaking in mid-upper crown
        profile = math.sin(h * math.pi * 0.86 + 0.16) * (0.45 + 0.55 * (1.0 - 0.55 * h))
        length = (65.0 + 255.0 * profile) * rng.uniform(0.76, 1.18)
        z0 = 420.0 + h * 755.0
        z1 = z0 + rng.uniform(18.0, 68.0) - 0.12 * length
        bx0 = lean_x * (0.35 + 0.65 * h)
        by0 = lean_y * (0.35 + 0.65 * h)
        tx, ty = bx0 + ca * length, by0 + sa * length
        tone = (0.52 + 0.42 * h) * rng.uniform(0.84, 1.14)
        # Main feathered needle bough
        b.add_foliage_limb(
            "ArdennesFoliage",
            (bx0 + ca * 14.0, by0 + sa * 14.0, z0 - 10.0),
            (tx, ty, z1 + 16.0),
            0.24 * length + 20.0, 30.0, tone, 0.62, rng, sides=8, is_needle=True,
        )
        # Two fine lateral needle fronds per bough
        if h < 0.88:
            for side in (-1.0, 1.0):
                px = bx0 + ca * length * 0.58
                py = by0 + sa * length * 0.58
                pz = z0 + (z1 - z0) * 0.58
                lx = ca * 0.55 - sa * side * 0.83
                ly = sa * 0.55 + ca * side * 0.83
                sub_len = length * 0.44
                b.add_foliage_limb(
                    "ArdennesFoliage",
                    (px, py, pz),
                    (px + lx * sub_len, py + ly * sub_len, pz + rng.uniform(10.0, 34.0)),
                    0.15 * length + 14.0, 24.0, tone * 1.10, 0.62, rng, sides=7, is_needle=True,
                )
    b.add_foliage_limb("ArdennesFoliage", (lean_x, lean_y, 1080.0), (lean_x, lean_y, 1235.0), 62.0, 56.0, 0.96, 0.62, rng, sides=8, is_needle=True)
    counts["SM_SpaArdennesPine"] = b.write(OUT / "SM_SpaArdennesPine.obj")

    # (C) SM_SpaArdennesShrub — Forest-edge fern / young spruce undergrowth clump (240 cm tall)
    b = ObjBuilder()
    rng = np.random.default_rng(70043)
    for j in range(18):
        ang = j * 2.39996 + rng.uniform(-0.3, 0.3)
        ca, sa = math.cos(ang), math.sin(ang)
        r = rng.uniform(95.0, 210.0)
        h = rng.uniform(110.0, 235.0)
        tone = rng.uniform(0.56, 1.02)
        b.add_foliage_limb(
            "ArdennesFoliage",
            (ca * 18.0, sa * 18.0, -30.0),
            (ca * r, sa * r, h),
            68.0, 56.0, tone, 0.85, rng, sides=5, is_needle=True,
        )
    counts["SM_SpaArdennesShrub"] = b.write(OUT / "SM_SpaArdennesShrub.obj")
    return counts


def main():
    build_brake_board_textures()
    build_pit_speed_texture()
    build_marshal_led_texture()
    build_pit_monitors_texture()
    build_spa_bigscreen_texture()
    build_banner_textures()

    c_furn = build_furniture()
    c_land = build_landmarks()
    c_fol = build_ardennes_foliage()

    print(f"Generated Spa P1 assets in {OUT}:")
    for group_name, d in (("Furniture", c_furn), ("Landmarks", c_land), ("Foliage", c_fol)):
        total = sum(d.values())
        print(f"  [{group_name}] {len(d)} meshes, {total:,} total tris:")
        for k, v in d.items():
            print(f"    {k:28s} {v:6,} tris")


if __name__ == "__main__":
    main()
