"""Generate Suzuka Circuit Wave 2 textures & 3D landmark/furniture/foliage meshes:
  - Hero Static Nanite Suzuka Ferris Wheel (50 m diameter wheel on 60 m white steel A-frame
    tower with 28 pastel motorsport gondolas & central Suzuka hub ring)
  - Iconic Suzuka Architectural Landmarks:
      * FIA Pit Building & Multi-Tier VIP Hospitality Complex (SM_SuzukaPitBuilding)
      * Suzuka Race Control & Timing Tower with LED Pylon (SM_SuzukaRaceControlTower)
      * Main Straight Covered Wave-Canopy Grandstand (SM_SuzukaMainGrandstand)
      * Casio Triangle / Hairpin / Spoon / T1 Bank Grandstand (SM_SuzukaBankGrandstand)
      * Overhead FIA Start/Finish Gantry Bridge (SM_SuzukaStartGantry)
      * Iconic Crossover Bridge Overhead Sponsor Arch (SM_SuzukaBridgeSponsorArch)
      * Crossover Bridge Wire Safety Catch-Fence Module (SM_SuzukaCatchFence)
  - Trackside Motorsport Props & Knockable FIA Brake Boards:
      * Knockable 150 / 100 / 50 m FIA Brake Distance Boards
      * FIA Tyre-Wall Conveyor Belts with Red/White Stripe Markings
      * Glowing Green LED Marshal Panels & Trackside Marshal Huts
      * Multi-Team Pit Wall Timing Stands, 80 km/h Pit Speed Signs
      * Armco H-Posts with Reflectors, Flush Drainage Grates, 2K Figure-8 BigScreen
  - Solid Opaque Nanite Japanese Autumn Afternoon Foliage (ZERO alpha-masked cards):
      * Japanese Cedar / Cypress (Sugi / Hinoki: SM_SuzukaJapaneseCedar)
      * Japanese Red/Black Pine (Akamatsu: SM_SuzukaJapanesePine)
      * Japanese Autumn Maple / Ginkgo Accent Tree (Momiji / Icho: SM_SuzukaAutumnMaple)
      * Trackside Hillside Undergrowth Shrub (SM_SuzukaShrub)

Run via:
    mise exec -- python Tools/Track/Suzuka/BuildSuzukaAssets.py

Outputs cm-scale Z-up OBJ meshes and PNG textures into Saved/SuzukaAssets/
for Tools/Track/Suzuka/ImportSuzukaAssets.py.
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

OUT = ROOT / "Saved" / "SuzukaAssets"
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
    UE OBJ import maps (x, y, z) -> UE (x, -y, z).
    - Front-facing roadside signs face -X.
    - Front-facing buildings/grandstands face -Y in OBJ (= +Y in UE).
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
        v0, v1 = TRIM_BANDS[band]
        self.add_quad(mat, p0, p1, p2, p3, (0.0, v0), (u_repeat, v0), (u_repeat, v1), (0.0, v1))

    def add_beveled_board(self, edge_mat, face_mat, cx, cy, cz, sx, sy, sz, bevel=0.9):
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        bv = min(bevel, hx * 0.4, hy * 0.2, hz * 0.2)
        self.add_quad(face_mat, (cx - hx, cy + hy - bv, cz - hz + bv), (cx - hx, cy - hy + bv, cz - hz + bv),
                      (cx - hx, cy - hy + bv, cz + hz - bv), (cx - hx, cy + hy - bv, cz + hz - bv),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        self.add_quad(face_mat, (cx + hx, cy - hy + bv, cz - hz + bv), (cx + hx, cy + hy - bv, cz - hz + bv),
                      (cx + hx, cy + hy - bv, cz + hz - bv), (cx + hx, cy - hy + bv, cz + hz - bv),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        self.add_box(edge_mat, cx, cy, cz, sx - 2.0 * bv, sy, sz - 2.0 * bv)
        self.add_box(edge_mat, cx, cy, cz, sx - 2.0 * bv, sy - 2.0 * bv, sz)
        for sign_x in (-1.0, +1.0):
            xf = cx + sign_x * hx
            xm = cx + sign_x * (hx - bv)
            for sign_z in (-1.0, +1.0):
                zf = cz + sign_z * (hz - bv)
                zm = cz + sign_z * hz
                p = [(xf, cy - hy + bv, zf), (xf, cy + hy - bv, zf), (xm, cy + hy - bv, zm), (xm, cy - hy + bv, zm)]
                if sign_x * sign_z < 0:
                    p.reverse()
                self.add_quad(edge_mat, *p)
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

        self.add_quad(fxm, (x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1), *q_uv(sy, sz))
        self.add_quad(bxm, (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1), *q_uv(sy, sz))
        self.add_quad(fym, (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1), *q_uv(sx, sz))
        self.add_quad(bym, (x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1), *q_uv(sx, sz))
        self.add_quad(tm, (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1), *q_uv(sx, sy))
        self.add_quad(mat, (x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0), *q_uv(sx, sy))

    def add_pitched_slab(self, mat, cx, cy, cz, sx, sy, sz, pitch_x_deg=0.0):
        rad = math.radians(pitch_x_deg)
        c, s = math.cos(rad), math.sin(rad)

        def xf(lx, ly, lz):
            return (cx + lx, cy + ly * c - lz * s, cz + ly * s + lz * c)

        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        p = {
            "000": xf(-hx, -hy, -hz), "100": xf(+hx, -hy, -hz),
            "110": xf(+hx, +hy, -hz), "010": xf(-hx, +hy, -hz),
            "001": xf(-hx, -hy, +hz), "101": xf(+hx, -hy, +hz),
            "111": xf(+hx, +hy, +hz), "011": xf(-hx, +hy, +hz),
        }
        self.add_quad(mat, p["001"], p["101"], p["111"], p["011"])
        self.add_quad(mat, p["010"], p["110"], p["100"], p["000"])
        self.add_quad(mat, p["000"], p["100"], p["101"], p["001"])
        self.add_quad(mat, p["110"], p["010"], p["011"], p["111"])
        self.add_quad(mat, p["010"], p["000"], p["001"], p["011"])
        self.add_quad(mat, p["100"], p["110"], p["111"], p["101"])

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

    def add_beam(self, mat, a, b, radius, segs=6):
        """3D cylindrical/polygonal steel tube or strut from point a to point b."""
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

        r0_pts = []
        r1_pts = []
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

    def add_beveled_pillar(self, mat, cx, cy, z0, z1, rx, ry=None, segs=8):
        """Chamfered 8-sided architectural pillar with concrete/steel base & capital collar."""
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

    def add_aisle_staircase(self, conc_mat, rail_mat, cx, y0, z0, y1, z1, width=175.0, steps=26):
        """Actual stepped concrete grandstand aisle staircase + hazard nosings + center tubular safety handrail."""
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
            self.add_box(seat_mat, sx, ty - 14.0, tz + 14.0, 42.0, 34.0, 7.0)
            self.add_box(seat_mat, sx, ty + 8.0, tz + 36.0, 43.0, 7.0, 40.0)
            self.add_box("DarkSteel", sx, ty - 2.0, tz + 6.0, 9.0, 12.0, 24.0)

    def add_open_garage_interior(self, gx, front_y, depth_y, width_x, clear_h, accent_mat):
        """Wave 2 TrackArchKit: True 6.0 m deep open pit garage interior with half-open shutter,
        illuminated ceiling LED troughs, rear tool cabinets/workbench, tyre rack & overhead wheel-gun boom!
        """
        shutter_h = 74.0
        self.add_box("DarkSteel", gx, front_y + 18.0, clear_h - shutter_h * 0.5, width_x - 16.0, 12.0, shutter_h)
        for rs in range(3):
            self.add_box("GalvSteel", gx, front_y + 11.0, clear_h - 14.0 - rs * 22.0, width_x - 22.0, 4.0, 6.0)
        self.add_box("GalvSteel", gx - width_x * 0.5 + 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
        self.add_box("GalvSteel", gx + width_x * 0.5 - 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
        self.add_box("Cladding", gx - width_x * 0.5 - 6.0, front_y + depth_y * 0.5, clear_h * 0.55, 14.0, depth_y, clear_h * 1.1, world_uv=True)
        for ly in (front_y + depth_y * 0.28, front_y + depth_y * 0.58, front_y + depth_y * 0.84):
            self.add_box("CeilingLight", gx, ly, clear_h + 10.0, width_x * 0.72, 26.0, 7.0)
        self.add_box(accent_mat, gx - width_x * 0.22, front_y + depth_y - 54.0, 56.0, width_x * 0.36, 68.0, 104.0)
        self.add_box("DarkSteel", gx + width_x * 0.20, front_y + depth_y - 52.0, 50.0, width_x * 0.38, 64.0, 94.0)
        self.add_box("DarkSteel", gx - width_x * 0.42, front_y + depth_y * 0.52, 86.0, 46.0, 185.0, 164.0)
        self.add_beam("DarkSteel", (gx, front_y, clear_h + 20.0), (gx, front_y - 310.0, clear_h + 16.0), 7.5, segs=6)
        self.add_beam(accent_mat, (gx, front_y - 255.0, clear_h + 16.0), (gx, front_y - 255.0, clear_h - 58.0), 2.5, segs=5)

    def add_roof_truss_web(self, chord_mat, web_mat, x, y_front, y_back, z_mid, pitch_deg, depth_front, depth_back, bays=7):
        """True 3D open diagonal steel Warren roof truss under cantilevered grandstand canopies."""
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
        self.add_box(dark_mat, cx, cy, z_base + 4.0, 46.0, 46.0, 8.0)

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

        self.add_cylinder_z(mast_mat, cx, cy, z_base + lat_h - 10.0, z_base + height, 6.2, 2.6, segs=8)
        self.add_cylinder_z(dark_mat, cx, cy, z_base + height, z_base + height + 82.0, 1.4, 0.7, segs=6)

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
                self.add_quad(dark_mat, p00, p01, p11, p10)
                q00 = (p00[0] + 2.5, p00[1], p00[2])
                q01 = (p01[0] + 2.5, p01[1], p01[2])
                q11 = (p11[0] + 2.5, p11[1], p11[2])
                q10 = (p10[0] + 2.5, p10[1], p10[2])
                self.add_quad(dark_mat, q01, q00, q10, q11)
        feed_pt = (dx_arm - dish_depth - 12.0, cy, dz)
        self.add_beam(dark_mat, (dx_arm, cy, dz), feed_pt, 2.2, segs=6)
        self.add_box(dark_mat, feed_pt[0] - 2.0, cy, dz, 7.0, 6.0, 6.0)
        for k in range(3):
            a = 2.0 * math.pi * k / 3.0
            rim_pt = (dx_arm - dish_depth * 0.92, cy + dish_r * 0.90 * math.cos(a), dz + dish_r * 0.90 * math.sin(a))
            self.add_beam(mast_mat, rim_pt, feed_pt, 0.9, segs=4)

        yz = z_base + height * 0.78
        self.add_beam(mast_mat, (cx + 18.0, cy, yz), (cx - 64.0, cy, yz), 1.8, segs=5)
        for ex, elen in ((cx + 12.0, 34.0), (cx - 10.0, 30.0), (cx - 32.0, 26.0), (cx - 56.0, 22.0)):
            self.add_beam(mast_mat, (ex, cy - elen, yz), (ex, cy + elen, yz), 1.0, segs=4)
        wz = z_base + height * 0.88
        self.add_beam(mast_mat, (cx, cy, wz), (cx, cy + 36.0, wz), 1.5, segs=4)
        self.add_cylinder_z(dark_mat, cx, cy + 36.0, wz - 12.0, wz + 68.0, 1.1, 0.6, segs=5)

    def add_exterior_stair_tower(self, steel_mat, rail_mat, cx, cy, z0, z1, width=260.0, depth=380.0):
        """Multi-flight exterior steel paddock/fire-escape staircase with landings & handrails."""
        for dx in (-width * 0.5, +width * 0.5):
            for dy in (-depth * 0.5, +depth * 0.5):
                self.add_beam(steel_mat, (cx + dx, cy + dy, z0), (cx + dx, cy + dy, z1 + 115.0), 9.0, segs=6)
        flights = max(2, int(round((z1 - z0) / 360.0)))
        for f in range(flights):
            zf0 = z0 + (z1 - z0) * (f / float(flights))
            zf1 = z0 + (z1 - z0) * ((f + 1) / float(flights))
            zmid = 0.5 * (zf0 + zf1)
            # Floor landing & mid-turn landing
            self.add_box(steel_mat, cx, cy - depth * 0.36, zf0 + 8.0, width + 16.0, depth * 0.30, 16.0)
            self.add_box(steel_mat, cx, cy + depth * 0.36, zmid + 8.0, width + 16.0, depth * 0.30, 16.0)
            # Lower half-flight (-X side going toward +Y) & upper half-flight (+X side returning to -Y)
            for s in range(7):
                t = (s + 0.5) / 7.0
                self.add_box(steel_mat, cx - width * 0.24, cy - depth * 0.22 + depth * 0.44 * t, zf0 + (zmid - zf0) * t, width * 0.46, 32.0, 10.0)
                self.add_box(steel_mat, cx + width * 0.24, cy + depth * 0.22 - depth * 0.44 * t, zmid + (zf1 - zmid) * t, width * 0.46, 32.0, 10.0)
            self.add_handrail(rail_mat, (cx - width * 0.48, cy - depth * 0.22, zf0 + 12.0), (cx - width * 0.48, cy + depth * 0.22, zmid + 12.0), 95.0, 160.0)
            self.add_handrail(rail_mat, (cx + width * 0.48, cy + depth * 0.22, zmid + 12.0), (cx + width * 0.48, cy - depth * 0.22, zf1 + 12.0), 95.0, 160.0)
            self.add_handrail(rail_mat, (cx - width * 0.48, cy + depth * 0.48, zmid + 12.0), (cx + width * 0.48, cy + depth * 0.48, zmid + 12.0), 95.0, 140.0)

    def add_lattice_tower(self, chord_mat, web_mat, cx, cy, z0, z1, hx, hy, bays=6, chord_r=15.0, web_r=7.5):
        """True 3D open diagonal steel lattice gantry tower (4 chords + zig-zag diagonals on all 4 faces)."""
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
        """Wave 2A: Smooth organic bent-normal foliage volume for distant (>100 m) Nanite canopy!
        Computes smooth spherical outward+upward vertex normals (ZERO hard flat prism facets!)
        UV.x = baked light/AO [0.18..0.99]; UV.y = zone_v.
        """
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
        ring_pts = []
        ring_uvs = []
        ring_norms = []
        ccx, ccy, ccz = crown_center
        for j, (t, r) in enumerate(rings):
            pts_j = []
            uvs_j = []
            norms_j = []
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
                    # Smooth spherical upward-biased canopy bent normal (eliminates flat polygon shading!)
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
        lines = [f"# Generated by BuildSuzukaAssets.py -> {path.name}\n"]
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
# 1. Textures (Brake Boards, Pit Speed 80, Marshal LED, Monitors, Suzuka BigScreen, Banners)
# ==============================================================================
def build_brake_board_textures():
    for dist, bars in [(150, 3), (100, 2), (50, 1)]:
        w, h = 1024, 512
        img = Image.new("RGB", (w, h), (240, 240, 236))
        d = ImageDraw.Draw(img)
        d.rectangle([10, 10, w - 10, h - 10], outline=(22, 24, 28), width=14)
        # Signature Japanese FIA crimson-red + crisp white header stripe
        d.rectangle([24, 24, w - 24, 74], fill=(182, 20, 18))
        d.rectangle([24, 74, w - 24, 86], fill=(24, 26, 30))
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
        rng = np.random.default_rng(dist + 5807)
        noise = rng.normal(0.0, 3.8, arr.shape)
        y_grad = np.linspace(0.0, 1.0, h)[:, None, None]
        dirt = np.clip((y_grad - 0.80) / 0.20, 0.0, 1.0) * 28.0
        arr = np.clip(arr + noise - dirt, 0, 255).astype(np.uint8)
        Image.fromarray(arr).save(OUT / f"T_Suzuka_BrakeBoard_{dist}.png")


def build_pit_speed_texture():
    s = 512
    img = Image.new("RGB", (s, s), (238, 239, 236))
    d = ImageDraw.Draw(img)
    d.ellipse([18, 18, s - 18, s - 18], fill=(192, 22, 18))
    d.ellipse([78, 78, s - 78, s - 78], fill=(242, 242, 238))
    f_big = get_font(220)
    f_sub = get_font(44)
    tb = d.textbbox((0, 0), "80", font=f_big)
    d.text(((s - (tb[2] - tb[0])) // 2, 108), "80", fill=(18, 20, 24), font=f_big)
    sb = d.textbbox((0, 0), "KM/H", font=f_sub)
    d.text(((s - (sb[2] - sb[0])) // 2, 336), "KM/H", fill=(36, 38, 42), font=f_sub)
    img.save(OUT / "T_Suzuka_PitSpeed_80.png")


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
            col = (24, 232, 92) if not is_border else (14, 172, 66)
            d.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=col)
    img.save(OUT / "T_Suzuka_MarshalLED_Green.png")


def build_pit_monitors_texture():
    w, h = 1024, 512
    img = Image.new("RGB", (w, h), (10, 14, 22))
    d = ImageDraw.Draw(img)
    f_hdr = get_font(26)
    f_row = get_font(21)
    for px in (0, 512):
        d.rectangle([px + 12, 12, px + 500, h - 12], fill=(15, 20, 30), outline=(44, 62, 86), width=3)
        d.rectangle([px + 12, 12, px + 500, 54], fill=(178, 22, 20))
        d.rectangle([px + 12, 54, px + 500, 62], fill=(238, 238, 236))
        title = "SUZUKA CIRCUIT LIVE" if px == 0 else "ESSES / 130R TELEMETRY"
        d.text((px + 24, 18), title, fill=(244, 246, 250), font=f_hdr)
    drivers = [
        ("01", "GT3", "1:58.240", (184, 60, 224)),
        ("02", "SU7", "1:58.612", (42, 206, 98)),
        ("03", "TSU", "1:58.915", (42, 206, 98)),
        ("04", "VER", "1:59.088", (228, 184, 38)),
        ("05", "LEC", "1:59.240", (42, 206, 98)),
        ("06", "PIA", "1:59.410", (228, 184, 38)),
        ("07", "NOR", "1:59.585", (42, 206, 98)),
        ("08", "HAM", "1:59.720", (228, 184, 38)),
    ]
    for i, (pos, code, lap, scol) in enumerate(drivers):
        y = 76 + i * 50
        d.rectangle([24, y, 488, y + 40], fill=(22, 30, 42))
        d.text((34, y + 7), f"{pos}  {code}", fill=(235, 240, 246), font=f_row)
        d.text((220, y + 7), lap, fill=(210, 225, 240), font=f_row)
        d.rectangle([385, y + 10, 472, y + 30], fill=scol)
    for ch, col, ybase, amp, freq in [
        ("SPEED 298 KM/H", (65, 195, 255), 148, 56, 0.024),
        ("THROTTLE", (52, 215, 105), 296, 44, 0.030),
        ("BRAKE", (235, 68, 56), 420, 36, 0.040),
    ]:
        d.text((536, ybase - 60), ch, fill=col, font=f_row)
        pts = [(536 + x, int(ybase + amp * math.sin(x * freq + ybase * 0.01) * math.cos(x * 0.012))) for x in range(0, 444, 6)]
        d.line(pts, fill=col, width=4)
    img.save(OUT / "T_Suzuka_PitWallMonitors.png")


def build_suzuka_bigscreen_texture():
    w, h = 2048, 1024
    img = Image.new("RGB", (w, h), (10, 14, 22))
    d = ImageDraw.Draw(img)
    f_title = get_font(60)
    f_sub = get_font(32)
    f_row = get_font(32)
    f_sm = get_font(25)

    # Top Japanese GP header banner
    d.rectangle([0, 0, w, 132], fill=(16, 22, 34))
    d.rectangle([0, 118, w, 128], fill=(192, 22, 20))
    d.rectangle([0, 128, w, 134], fill=(242, 242, 240))
    # Japanese rising crimson emblem stripe
    d.rectangle([38, 28, 178, 100], fill=(242, 244, 246))
    d.ellipse([84, 40, 132, 88], fill=(196, 24, 22))
    d.text((208, 28), "SUZUKA CIRCUIT", fill=(246, 248, 252), font=f_title)
    d.text((820, 42), "JAPANESE GRAND PRIX  |  5.807 KM  |  FIGURE-8  |  40.4 M RELIEF", fill=(186, 204, 226), font=f_sub)

    # Left panel: Live GT3 Leaderboard
    d.rectangle([42, 168, 960, 978], fill=(14, 20, 32), outline=(44, 60, 84), width=4)
    d.rectangle([42, 168, 960, 226], fill=(24, 34, 52))
    d.text((68, 180), "POS   DRIVER       BEST LAP        S1     S2     S3", fill=(192, 208, 230), font=f_sm)
    board = [
        (" 1", "992 GT3 R",   "1:58.240", (184, 58, 226), (44, 204, 96), (184, 58, 226)),
        (" 2", "HURACAN GT3", "1:58.512", (44, 204, 96), (184, 58, 226), (44, 204, 96)),
        (" 3", "SU7 ULTRA",   "1:58.785", (44, 204, 96), (44, 204, 96), (228, 184, 38)),
        (" 4", "TSUNODA",     "1:59.018", (228, 184, 38), (44, 204, 96), (44, 204, 96)),
        (" 5", "VERSTAPPEN",  "1:59.195", (44, 204, 96), (228, 184, 38), (44, 204, 96)),
        (" 6", "LECLERC",     "1:59.340", (228, 184, 38), (44, 204, 96), (228, 184, 38)),
        (" 7", "PIASTRI",     "1:59.510", (44, 204, 96), (228, 184, 38), (44, 204, 96)),
        (" 8", "NORRIS",      "1:59.680", (228, 184, 38), (228, 184, 38), (44, 204, 96)),
        (" 9", "KOBAYASHI",   "1:59.845", (44, 204, 96), (228, 184, 38), (228, 184, 38)),
        ("10", "HIRAKAWA",    "2:00.020", (228, 184, 38), (228, 184, 38), (44, 204, 96)),
    ]
    for i, (p, drv, lap, s1, s2, s3) in enumerate(board):
        y = 240 + i * 72
        bg = (20, 29, 44) if i % 2 == 0 else (16, 24, 37)
        d.rectangle([58, y, 944, y + 60], fill=bg)
        d.rectangle([58, y, 120, y + 60], fill=(192, 24, 20) if i == 0 else (34, 48, 72))
        d.text((70, y + 10), p, fill=(246, 248, 252), font=f_row)
        d.text((142, y + 10), drv, fill=(238, 242, 248), font=f_row)
        d.text((442, y + 10), lap, fill=(195, 228, 255), font=f_row)
        for k, sc in enumerate((s1, s2, s3)):
            bx = 684 + k * 82
            d.rectangle([bx, y + 16, bx + 64, y + 44], fill=sc)

    # Right panel: Authentic 5.807 km Suzuka Figure-8 Map parsed from SuzukaSurvey.inl!
    d.rectangle([1004, 168, 2006, 978], fill=(14, 20, 32), outline=(44, 60, 84), width=4)
    d.text((1040, 192), "FIGURE-8 CIRCUIT MAP — 18 FIA CORNERS", fill=(192, 208, 230), font=f_sub)
    pts = []
    survey_path = ROOT / "Source" / "UnrealTour" / "Track" / "SuzukaSurvey.inl"
    with open(survey_path, encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("//"):
                continue
            vals = [float(x) for x in s.strip("{},").split(",") if x.strip()]
            if len(vals) >= 2:
                pts.append((vals[0], vals[1]))
    arr = np.array(pts[::6])
    mn, mx = arr.min(0), arr.max(0)
    span_x = max(mx[0] - mn[0], 1.0)
    span_y = max(mx[1] - mn[1], 1.0)
    scale = min(840.0 / span_x, 560.0 / span_y)
    cx0, cy0 = 1505.0, 565.0
    mid = (mn + mx) * 0.5
    mpts = [(cx0 + (x - mid[0]) * scale, cy0 + (y - mid[1]) * scale) for x, y in arr]
    mpts.append(mpts[0])
    d.line(mpts, fill=(40, 56, 78), width=22)
    n = len(mpts)
    s1_i = int(n * 0.3306)
    s2_i = int(n * 0.7129)
    d.line(mpts[: s1_i + 1], fill=(235, 52, 44), width=11)
    d.line(mpts[s1_i : s2_i + 1], fill=(242, 194, 34), width=11)
    d.line(mpts[s2_i:], fill=(56, 184, 246), width=11)
    # Bridge break highlight at overpass (~80.8% of loop)
    b0 = int(n * 0.790)
    b1 = int(n * 0.828)
    d.line(mpts[b0 : b1 + 1], fill=(14, 20, 32), width=28)
    d.line(mpts[b0 : b1 + 1], fill=(56, 184, 246), width=11)
    sf = mpts[0]
    d.ellipse([sf[0] - 14, sf[1] - 14, sf[0] + 14, sf[1] + 14], fill=(255, 255, 255), outline=(220, 30, 30), width=4)
    d.text((1040, 916), "S1 ESSES-DUNLOP    S2 DEGNER-HAIRPIN-SPOON    S3 BRIDGE-130R-CASIO", fill=(168, 188, 212), font=f_sm)

    px_arr = np.asarray(img, dtype=np.float32)
    px_arr[::4, :, :] *= 0.86
    px_arr[:, ::4, :] *= 0.90
    Image.fromarray(np.clip(px_arr, 0, 255).astype(np.uint8)).save(OUT / "T_Suzuka_BigScreen.png")


def build_banner_textures():
    # 1. Start/Finish Gantry Banner
    w, h = 2048, 384
    img = Image.new("RGB", (w, h), (176, 20, 18))
    d = ImageDraw.Draw(img)
    d.rectangle([0, 0, w, 36], fill=(242, 244, 246))
    d.rectangle([0, h - 40, w, h], fill=(242, 244, 246))
    d.rectangle([0, h - 52, w, h - 40], fill=(20, 22, 26))
    # Crisp motorsport chevron accents on left & right ends
    for sx in (36, w - 210):
        d.polygon([(sx, 300), (sx + 40, 300), (sx + 78, 68), (sx + 38, 68)], fill=(244, 246, 248))
        d.polygon([(sx + 54, 300), (sx + 94, 300), (sx + 132, 68), (sx + 92, 68)], fill=(22, 24, 28))
        d.polygon([(sx + 108, 300), (sx + 148, 300), (sx + 186, 68), (sx + 146, 68)], fill=(244, 246, 248))
    font = get_font(100)
    txt = "SUZUKA CIRCUIT  •  FIA GRADE 1"
    bb = d.textbbox((0, 0), txt, font=font)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    d.text(((w - tw) // 2 - bb[0], (h - th) // 2 - bb[1] - 6), txt, fill=(248, 249, 250), font=font)
    img.save(OUT / "T_Suzuka_GantryBanner.png")

    # 2. Crossover Bridge Sponsor Arch Banner (Clean non-trademarked motorsport branding!)
    w2, h2 = 2048, 384
    img2 = Image.new("RGB", (w2, h2), (242, 244, 246))
    d2 = ImageDraw.Draw(img2)
    d2.rectangle([0, 0, w2, 48], fill=(184, 22, 20))
    d2.rectangle([0, h2 - 48, w2, h2], fill=(22, 26, 34))
    # Crisp crimson & slate diagonal motorsport end-stripes
    for sx in (42, w2 - 220):
        d2.polygon([(sx, 316), (sx + 54, 316), (sx + 102, 68), (sx + 48, 68)], fill=(184, 22, 20))
        d2.polygon([(sx + 68, 316), (sx + 122, 316), (sx + 170, 68), (sx + 116, 68)], fill=(22, 26, 34))
    f2 = get_font(112)
    txt2 = "SUZUKA GP   •   UNREALTOUR"
    bb2 = d2.textbbox((0, 0), txt2, font=f2)
    tw2, th2 = bb2[2] - bb2[0], bb2[3] - bb2[1]
    d2.text(((w2 - tw2) // 2 - bb2[0], (h2 - th2) // 2 - bb2[1] - 6), txt2, fill=(20, 24, 32), font=f2)
    img2.save(OUT / "T_Suzuka_BridgeBanner.png")

    # 3. Pit Complex Fascia Banner
    w3, h3 = 2048, 256
    img3 = Image.new("RGB", (w3, h3), (24, 28, 36))
    d3 = ImageDraw.Draw(img3)
    d3.rectangle([0, 0, w3, 30], fill=(186, 22, 20))
    d3.rectangle([0, h3 - 26, w3, h3], fill=(240, 242, 244))
    f3 = get_font(92)
    txt3 = "SUZUKA INTERNATIONAL RACING COURSE"
    bb3 = d3.textbbox((0, 0), txt3, font=f3)
    tw3, th3 = bb3[2] - bb3[0], bb3[3] - bb3[1]
    d3.text(((w3 - tw3) // 2 - bb3[0], (h3 - th3) // 2 - bb3[1] - 2), txt3, fill=(246, 248, 250), font=f3)
    img3.save(OUT / "T_Suzuka_PitBanner.png")

    # 4. Vertical Timing Pylon LED Display (Positions 1..12)
    wt, ht = 256, 1024
    imgt = Image.new("RGB", (wt, ht), (10, 14, 20))
    dt = ImageDraw.Draw(imgt)
    dt.rectangle([8, 8, wt - 8, 92], fill=(184, 22, 20))
    ft_h = get_font(44)
    ft_r = get_font(50)
    dt.text((34, 22), "SUZUKA", fill=(246, 248, 250), font=ft_h)
    codes = ["1 GT3", "2 SU7", "3 TSU", "4 VER", "5 LEC", "6 PIA", "7 NOR", "8 HAM", "9 KOB", "10 HIR", "11 ALO", "12 RUS"]
    for idx, label in enumerate(codes):
        y = 104 + idx * 75
        dt.rectangle([14, y, wt - 14, y + 64], fill=(18, 24, 36))
        col = (255, 210, 48) if idx == 0 else (238, 244, 250)
        dt.text((28, y + 6), label, fill=col, font=ft_r)
    imgt.save(OUT / "T_Suzuka_TimingTower.png")


# ==============================================================================
# 2. Hero Landmark — Suzuka Iconic Ferris Wheel (50 m Wheel on 60 m A-Frame)
#    Local convention: wheel rotates in the X-Z plane (broad circular face looks
#    along +/-Y so rotating Yaw puts its iconic wheel silhouette toward Main Straight & Casio!)
# ==============================================================================
def _add_ferris_capsule_gondola(b: ObjBuilder, px: float, py: float, pz: float, accent_mat: str):
    """Photorealistic chamfered/rounded 12-sided Suzuka Ferris Wheel capsule gondola
    hanging vertically beneath axle pin (px, py, pz):
      - Articulated steel hanger yoke (twin curved suspension forks + pivot collar)
      - Chamfered domed capsule roof + upper ventilation shroud
      - Wrap-around recessed dark-tinted glazing (ArchGlass -> M_TrackGlassParallax)
        with slim vertical window mullions & visible dark interior bench silhouette
      - Rounded chamfered lower capsule hull with subtle desaturated Suzuka accent band
    """
    # Articulated steel hanger yoke + central damper collar
    b.add_beam("DarkSteel", (px, py - 95.0, pz), (px, py + 95.0, pz), 11.0, segs=8)
    b.add_beam("DarkSteel", (px, py - 68.0, pz), (px, py - 42.0, pz - 102.0), 8.5, segs=8)
    b.add_beam("DarkSteel", (px, py + 68.0, pz), (px, py + 42.0, pz - 102.0), 8.5, segs=8)
    b.add_beam("GalvSteel", (px - 22.0, py - 50.0, pz - 56.0), (px + 22.0, py - 50.0, pz - 56.0), 5.0, segs=6)
    b.add_beam("GalvSteel", (px - 22.0, py + 50.0, pz - 56.0), (px + 22.0, py + 50.0, pz - 56.0), 5.0, segs=6)
    b.add_cylinder_z("DarkSteel", px, py, pz - 114.0, pz - 94.0, 48.0, 34.0, segs=12)

    # Rounded capsule profile (12-sided super-elliptical horizontal cross-section)
    segs = 12

    def capsule_ring(z_val: float, rx: float, ry: float):
        pts = []
        for i in range(segs):
            a = 2.0 * math.pi * i / segs
            ca, sa = math.cos(a), math.sin(a)
            # Gentle rounded-square superellipse (exp=0.78) reads like real Swiss/Japanese Ferris pods
            sx = math.copysign(abs(ca) ** 0.78, ca) * rx
            sy = math.copysign(abs(sa) ** 0.78, sa) * ry
            pts.append((px + sx, py + sy, z_val))
        return pts

    def loft(mat_name: str, rings_data):
        rings = [capsule_ring(z, rx, ry) for z, rx, ry in rings_data]
        for r in range(len(rings) - 1):
            for i in range(segs):
                inext = (i + 1) % segs
                p00, p01 = rings[r][i], rings[r][inext]
                p11, p10 = rings[r + 1][inext], rings[r + 1][i]
                b.add_quad(mat_name, p00, p01, p11, p10, (i / segs, 0.0), ((i + 1) / segs, 0.0), ((i + 1) / segs, 1.0), (i / segs, 1.0))

    # 1. Domed capsule roof (weathered white painted steel)
    loft("GondolaWhite", [
        (pz - 108.0,  34.0,  32.0),
        (pz - 116.0,  92.0,  86.0),
        (pz - 134.0, 114.0, 106.0),
        (pz - 146.0, 116.0, 108.0),
    ])
    # 2. Recessed panoramic dark-tinted glazing band (ArchGlass)
    loft("ArchGlass", [
        (pz - 144.0, 107.0, 100.0),
        (pz - 188.0, 110.0, 103.0),
        (pz - 252.0, 108.0, 101.0),
    ])
    # 4 slim dark-steel vertical window mullions + sill/header trim frames
    for m_idx in (1, 4, 7, 10):
        a = 2.0 * math.pi * m_idx / segs
        ca, sa = math.cos(a), math.sin(a)
        mx = px + math.copysign(abs(ca) ** 0.78, ca) * 111.0
        my = py + math.copysign(abs(sa) ** 0.78, sa) * 104.0
        b.add_beam("DarkSteel", (mx, my, pz - 142.0), (mx, my, pz - 256.0), 4.2, segs=6)
    # Visible dark interior bench silhouette & floor recessed behind glazing
    b.add_box("DarkSteel", px, py, pz - 248.0, 148.0, 136.0, 12.0)
    b.add_box("DarkSteel", px - 48.0, py, pz - 222.0, 32.0, 116.0, 44.0)
    b.add_box("DarkSteel", px + 48.0, py, pz - 222.0, 32.0, 116.0, 44.0)

    # 3. Subtle desaturated Suzuka livery accent band around mid-belly waist
    loft(accent_mat, [
        (pz - 250.0, 115.0, 108.0),
        (pz - 284.0, 118.0, 110.0),
    ])
    # 4. Rounded chamfered lower capsule hull + dark under-bumper skirt
    loft("GondolaWhite", [
        (pz - 284.0, 118.0, 110.0),
        (pz - 332.0, 110.0, 102.0),
        (pz - 362.0,  82.0,  76.0),
    ])
    loft("DarkSteel", [
        (pz - 362.0,  82.0,  76.0),
        (pz - 374.0,  42.0,  38.0),
        (pz - 376.0,   4.0,   4.0),
    ])


def _append_ferris_base(b: ObjBuilder, hub_z: float):
    """Static base of Suzuka Hero Ferris Wheel: concrete plaza, boarding pavilion,
    chamfered concrete anchor piers, smooth 16-segment tubular steel A-frame towers
    with diagonal cross-bracing gussets, and central stationary axle bearing saddles.
    """
    # Deep stepped concrete hillside foundation plaza (Z = -450..+120 cm) -> ZERO floating!
    b.add_box("Concrete", 0.0, 0.0, -165.0, 4400.0, 2600.0, 570.0, world_uv=True)
    b.add_box("Concrete", 0.0, 0.0, 155.0, 3900.0, 2100.0, 70.0, world_uv=True)
    # Boarding station pavilion at base of Ferris wheel (Z = 190..660 cm)
    b.add_box("WhiteSteel", 0.0, 0.0, 420.0, 1800.0, 960.0, 460.0)
    b.add_box("ArchGlass", 0.0, -486.0, 430.0, 1500.0, 18.0, 280.0)
    b.add_box("ArchGlass", 0.0, +486.0, 430.0, 1500.0, 18.0, 280.0)
    for mx in range(-660, 700, 220):
        b.add_box("DarkSteel", float(mx), -496.0, 430.0, 14.0, 18.0, 290.0)
        b.add_box("DarkSteel", float(mx), +496.0, 430.0, 14.0, 18.0, 290.0)
    b.add_box("SuzukaRed", 0.0, 0.0, 665.0, 1920.0, 1080.0, 42.0)
    b.add_handrail("GalvSteel", (-1880.0, -980.0, 190.0), (+1880.0, -980.0, 190.0), height=104.0, post_step=240.0)
    b.add_handrail("GalvSteel", (-1880.0, +980.0, 190.0), (+1880.0, +980.0, 190.0), height=104.0, post_step=240.0)

    # Twin smooth 16-segment White Steel A-Frame Support Towers + concrete anchor piers + cross-bracing gussets
    for sy in (-1.0, +1.0):
        hub_pt = (0.0, sy * 435.0, hub_z)
        foot_f = (-1780.0, sy * 940.0, 120.0)
        foot_b = (+1780.0, sy * 940.0, 120.0)
        for fx in (-1780.0, +1780.0):
            # Stepped chamfered concrete anchor pier + dark-steel anchor shoe collar
            b.add_box("Concrete", fx, sy * 940.0, -55.0, 440.0, 380.0, 360.0, world_uv=True)
            b.add_box("Concrete", fx, sy * 940.0, 145.0, 310.0, 270.0, 65.0, world_uv=True)
            b.add_box("DarkSteel", fx, sy * 940.0, 186.0, 230.0, 200.0, 24.0)
        # Main heavy 16-segment smooth tubular A-frame legs
        b.add_beam("WhiteSteel", foot_f, hub_pt, 76.0, segs=16)
        b.add_beam("WhiteSteel", foot_b, hub_pt, 76.0, segs=16)
        # Inner secondary tubular reinforcement struts (12-segment)
        b.add_beam("WhiteSteel", (-1340.0, sy * 790.0, 120.0), (0.0, sy * 435.0, hub_z - 380.0), 42.0, segs=12)
        b.add_beam("WhiteSteel", (+1340.0, sy * 790.0, 120.0), (0.0, sy * 435.0, hub_z - 380.0), 42.0, segs=12)

        # Horizontal crossbars & diagonal X-bracing gussets across A-frame tiers
        tier_fracs = (0.24, 0.48, 0.70, 0.86)
        tier_pts = []
        for frac in tier_fracs:
            lx = -1780.0 * (1.0 - frac)
            rx = +1780.0 * (1.0 - frac)
            ly = sy * (940.0 * (1.0 - frac) + 435.0 * frac)
            lz = 120.0 * (1.0 - frac) + hub_z * frac
            b.add_beam("WhiteSteel", (lx, ly, lz), (rx, ly, lz), 32.0, segs=12)
            tier_pts.append(((lx, ly, lz), (rx, ly, lz)))
        for ti in range(len(tier_pts) - 1):
            l0, r0 = tier_pts[ti]
            l1, r1 = tier_pts[ti + 1]
            # Diagonal steel gusset X-bracing between A-frame bays
            b.add_beam("WhiteSteel", l0, r1, 20.0, segs=8)
            b.add_beam("WhiteSteel", r0, l1, 20.0, segs=8)

        # Stationary steel axle bearing pillow block & saddle at top of A-frame
        b.add_box("DarkSteel", 0.0, sy * 435.0, hub_z - 40.0, 260.0, 145.0, 240.0)
        b.add_beam("GalvSteel", (-160.0, sy * 435.0, hub_z - 140.0), (+160.0, sy * 435.0, hub_z - 140.0), 22.0, segs=10)

    # Stationary central steel axle shaft spanning twin bearings
    b.add_beam("DarkSteel", (0.0, -525.0, hub_z), (0.0, +525.0, hub_z), 118.0, segs=16)


def _append_ferris_rotor(b: ObjBuilder, hub_z: float):
    """Rotating steel wheel structure (hub medallion + 16-seg outer/inner/mid rims
    + 28 radial tubular spokes + diagonal truss webbing + bracing ties + hanger pins).
    When hub_z == 0.0, rotor is centered at local origin (0,0,0) for clean rotation around local Y!
    Track 2.0-C Wave 1: Gently thickened sub-pixel spokes/truss struts & unified matte painted
    WhiteSteel finish eliminate 1-px bright-sky TSR temporal aliasing from the Starting Grid.
    """
    r_outer = 2500.0
    r_inner = 2230.0
    r_mid = 1420.0
    r_hub = 320.0
    half_w = 215.0

    # Central crimson-white hub medallion rotating with spokes
    b.add_beam("SuzukaRed", (0.0, -455.0, hub_z), (0.0, +455.0, hub_z), r_hub * 0.70, segs=24)
    b.add_beam("WhiteSteel", (0.0, -330.0, hub_z), (0.0, +330.0, hub_z), r_hub, segs=24)

    num_spokes = 28
    for i in range(num_spokes):
        a0 = 2.0 * math.pi * i / num_spokes
        a1 = 2.0 * math.pi * (i + 1) / num_spokes
        c0, s0 = math.cos(a0), math.sin(a0)
        c1, s1 = math.cos(a1), math.sin(a1)

        for sy in (-half_w, +half_w):
            # Smooth 16-segment outer & 12-segment inner tubular rim rings
            b.add_beam("WhiteSteel", (c0 * r_outer, sy, hub_z + s0 * r_outer),
                       (c1 * r_outer, sy, hub_z + s1 * r_outer), 36.0, segs=16)
            b.add_beam("WhiteSteel", (c0 * r_inner, sy * 0.86, hub_z + s0 * r_inner),
                       (c1 * r_inner, sy * 0.86, hub_z + s1 * r_inner), 26.0, segs=12)
            # Mid stiffening tension ring
            b.add_beam("WhiteSteel", (c0 * r_mid, sy * 0.66, hub_z + s0 * r_mid),
                       (c1 * r_mid, sy * 0.66, hub_z + s1 * r_mid), 22.0, segs=10)
            # Primary radial tubular spoke (22 cm radius avoids sub-pixel aliasing at 400 m)
            b.add_beam("WhiteSteel", (c0 * r_hub, sy * 0.56, hub_z + s0 * r_hub),
                       (c0 * r_outer, sy, hub_z + s0 * r_outer), 22.0, segs=10)
            # Track 3.1 Wave 3: Dusk-reactive radial LED light strip & outer rim accent node (0 dynamic UE lights!)
            led_y = sy + (26.0 if sy > 0 else -26.0)
            b.add_beam("FerrisLED", (c0 * (r_hub + 180.0), sy * 0.62 + (22.0 if sy > 0 else -22.0), hub_z + s0 * (r_hub + 180.0)),
                       (c0 * (r_outer - 80.0), led_y, hub_z + s0 * (r_outer - 80.0)), 6.5, segs=6)
            b.add_beam("FerrisLED", (c0 * r_outer, led_y, hub_z + s0 * r_outer),
                       (c1 * r_outer, led_y, hub_z + s1 * r_outer), 7.5, segs=6)
            # Rim truss radial & diagonal cross-bracing struts
            b.add_beam("WhiteSteel", (c0 * r_inner, sy * 0.86, hub_z + s0 * r_inner),
                       (c1 * r_outer, sy, hub_z + s1 * r_outer), 17.5, segs=8)
            b.add_beam("WhiteSteel", (c0 * r_outer, sy, hub_z + s0 * r_outer),
                       (c1 * r_inner, sy * 0.86, hub_z + s1 * r_inner), 15.0, segs=8)
            # Structural radial steel bracing rod spanning hub -> mid ring (every alternate bay)
            if i % 2 == 0:
                b.add_beam("WhiteSteel", (c0 * r_hub, sy * 0.56, hub_z + s0 * r_hub),
                           (c1 * r_mid, sy * 0.66, hub_z + s1 * r_mid), 12.0, segs=6)

        # Axial cross-bars connecting front & back rim rings (gondola hanger axle + inner truss tie)
        px = c0 * r_outer
        pz = hub_z + s0 * r_outer
        b.add_beam("WhiteSteel", (px, -half_w, pz), (px, +half_w, pz), 20.0, segs=10)
        b.add_beam("WhiteSteel", (c0 * r_inner, -half_w * 0.86, hub_z + s0 * r_inner),
                   (c0 * r_inner, +half_w * 0.86, hub_z + s0 * r_inner), 16.0, segs=8)
        b.add_beam("WhiteSteel", (c0 * r_inner, -half_w * 0.86, hub_z + s0 * r_inner),
                   (c1 * r_inner, +half_w * 0.86, hub_z + s1 * r_inner), 13.5, segs=6)


def build_ferris_wheel():
    """Wave 2C Photorealistic Suzuka Hero Ferris Wheel:
      - SM_SuzukaFerrisWheel_Base: Static Nanite concrete plaza, boarding pavilion, 16-seg tubular A-frame + cross-bracing
      - SM_SuzukaFerrisWheel_Rotor: Pivot-centered (0,0,0) Nanite wheel rims, spokes & tension cables for smooth slow rotation
      - SM_SuzukaFerrisWheel_Gondola_{White,Silver,Crimson,Slate}: 4 authentic desaturated rounded capsule gondola variants
        (predominantly weathered white/silver with subtle muted crimson/slate/champagne accent bands — ZERO pastel LEGO!)
      - SM_SuzukaFerrisWheel: Combined static fallback mesh (preserves registry prewarm & legacy references)
    """
    hub_z = 4100.0
    r_outer = 2500.0
    counts = {}

    # 1. Static Base
    b_base = ObjBuilder()
    _append_ferris_base(b_base, hub_z)
    counts["SM_SuzukaFerrisWheel_Base"] = b_base.write(OUT / "SM_SuzukaFerrisWheel_Base.obj")

    # 2. Rotating Wheel Rotor (centered at axle origin 0,0,0!)
    b_rotor = ObjBuilder()
    _append_ferris_rotor(b_rotor, 0.0)
    counts["SM_SuzukaFerrisWheel_Rotor"] = b_rotor.write(OUT / "SM_SuzukaFerrisWheel_Rotor.obj")

    # 3. Four authentic desaturated Suzuka gondola capsule variants (pivoted at hanger axle 0,0,0!)
    for suffix, mat_name in (
        ("White", "GondolaWhite"),
        ("Silver", "GondolaSilver"),
        ("Crimson", "GondolaRed"),
        ("Slate", "GondolaSlate"),
        ("Champagne", "GondolaChampagne"),
    ):
        b_g = ObjBuilder()
        _add_ferris_capsule_gondola(b_g, 0.0, 0.0, 0.0, mat_name)
        counts[f"SM_SuzukaFerrisWheel_Gondola_{suffix}"] = b_g.write(
            OUT / f"SM_SuzukaFerrisWheel_Gondola_{suffix}.obj"
        )

    # 4. Combined static SM_SuzukaFerrisWheel (for registry prewarm & static inspection)
    b_full = ObjBuilder()
    _append_ferris_base(b_full, hub_z)
    _append_ferris_rotor(b_full, hub_z)
    # Predominantly weathered white/silver cabins with subtle muted crimson/slate/champagne accents
    accent_pattern = [
        "GondolaWhite", "GondolaSilver", "GondolaWhite", "GondolaRed",
        "GondolaWhite", "GondolaSilver", "GondolaSlate", "GondolaWhite",
        "GondolaChampagne", "GondolaSilver",
    ]
    for i in range(28):
        a0 = 2.0 * math.pi * i / 28
        px = math.cos(a0) * r_outer
        pz = hub_z + math.sin(a0) * r_outer
        _add_ferris_capsule_gondola(b_full, px, 0.0, pz, accent_pattern[i % len(accent_pattern)])
    counts["SM_SuzukaFerrisWheel"] = b_full.write(OUT / "SM_SuzukaFerrisWheel.obj")
    return counts


# ==============================================================================
# 3. Iconic Suzuka Architectural Landmarks & Crossover Bridge Finish (cm, Z-up)
# ==============================================================================
def build_landmarks():
    counts = {}
    counts.update(build_ferris_wheel())

    # (A) Authentic Suzuka Multi-Tier FIA Pit Building & Garages (96 m x 19 m x 15.6 m) — WAVE 2B OVERHAUL!
    #     FRONT faces -Y in OBJ (= +Y in UE -> faces toward Main Straight when placed on Right/SW side!)
    #     REAR faces +Y in OBJ (= -Y in UE -> FULL MULTI-STORY PADDOCK FACADE, killing blank white shoebox!)
    b = ObjBuilder()
    # Deep stepped concrete foundation slab (-380..+40 cm) so zero floating on -2.4% downhill Main Straight!
    b.add_box("Concrete", 0.0, +40.0, -170.0, 9800.0, 2240.0, 420.0, world_uv=True)
    # Recessed core shifted back (+Y) to carve true 6.0 m deep OPEN pit garage bays on pit-lane front (-Y)!
    b.add_box("Cladding", 0.0, +160.0, 860.0, 9600.0, 1420.0, 940.0, world_uv=True)
    b.add_box("Concrete", 0.0, +380.0, 230.0, 9560.0, 840.0, 460.0, world_uv=True)

    # FRONT (Pit-Lane -Y) & REAR (Paddock +Y): 12 true 6.0 m deep OPEN FIA garages + paddock service bays!
    for i in range(12):
        gx = -4290.0 + i * 780.0
        b.add_open_garage_interior(gx, -650.0, 610.0, 630.0, 405.0, "SuzukaRed")
        b.add_box("SuzukaRed", gx, -688.0, 446.0, 636.0, 18.0, 28.0)
        # Beveled concrete structural bay piers (front)
        b.add_beveled_pillar("Concrete", gx - 390.0, -686.0, 30.0, 510.0, 118.0, 92.0, segs=8)

        # REAR PADDOCK SERVICE BAY (+Y = +800..+1000 cm) — recessed team loading shutter + header + awning!
        b.add_box("DarkSteel", gx, +880.0, 235.0, 620.0, 150.0, 410.0)
        b.add_box("RubberBelt", gx, +836.0, 225.0, 560.0, 18.0, 380.0)
        for rs in range(5):
            b.add_box("GalvSteel", gx, +848.0, 72.0 + rs * 68.0, 552.0, 6.0, 8.0)
        b.add_beveled_pillar("Concrete", gx - 390.0, +992.0, 30.0, 510.0, 112.0, 88.0, segs=8)
    b.add_beveled_pillar("Concrete", +4680.0, -686.0, 30.0, 510.0, 118.0, 92.0, segs=8)
    b.add_beveled_pillar("Concrete", +4680.0, +992.0, 30.0, 510.0, 112.0, 88.0, segs=8)

    # Signature cantilevered Suzuka pit-lane shelter canopy (-Y) with open diagonal steel truss struts!
    b.add_pitched_slab("WhiteSteel", 0.0, -960.0, 540.0, 9760.0, 580.0, 46.0, pitch_x_deg=4.0)
    b.add_box("SuzukaRed", 0.0, -1248.0, 558.0, 9760.0, 18.0, 38.0)
    for bx in range(-4500, 4600, 900):
        b.add_beam("DarkSteel", (float(bx), -680.0, 510.0), (float(bx), -1220.0, 536.0), 16.0, segs=6)
        b.add_beam("DarkSteel", (float(bx), -680.0, 410.0), (float(bx), -1060.0, 520.0), 11.0, segs=5)
        b.add_spotlight_housing("DarkSteel", "ArchGlass", float(bx), -1140.0, 512.0, aim_neg_x=True)

    # REAR PADDOCK CANTILEVERED SERVICE AWNING (+Y = +980..+1360 cm) with diagonal steel tie-rods!
    b.add_pitched_slab("DarkSteel", 0.0, +1160.0, 490.0, 9680.0, 380.0, 28.0, pitch_x_deg=-5.0)
    b.add_box("SuzukaRed", 0.0, +1352.0, 474.0, 9680.0, 14.0, 26.0)
    for bx in range(-4500, 4600, 900):
        b.add_beam("GalvSteel", (float(bx), +980.0, 620.0), (float(bx), +1320.0, 488.0), 7.5, segs=5)

    # Level 2 panoramic Paddock Club glass VIP suites — BOTH FRONT (-Y) AND REAR (+Y)!
    b.add_box("ArchGlass", 0.0, -565.0, 845.0, 9320.0, 28.0, 420.0)
    b.add_box("ArchGlass", 0.0, +885.0, 845.0, 9320.0, 28.0, 410.0)
    # Concrete/cladding floor spandrel ledges wrapping all 4 sides cleanly
    b.add_box("Concrete", 0.0, +160.0, 560.0, 9720.0, 1740.0, 48.0, world_uv=True)
    b.add_box("WhiteSteel", 0.0, +160.0, 1082.0, 9760.0, 1780.0, 54.0)
    for mx in range(-4600, 4700, 320):
        b.add_box("DarkSteel", float(mx), -584.0, 845.0, 18.0, 38.0, 450.0)
        b.add_box("DarkSteel", float(mx), +904.0, 845.0, 18.0, 38.0, 440.0)
    # Front VIP balcony glass balustrade + tubular handrail
    b.add_box("ArchGlass", 0.0, -1220.0, 625.0, 9680.0, 12.0, 115.0)
    b.add_handrail("GalvSteel", (-4840.0, -1220.0, 582.0), (+4840.0, -1220.0, 582.0), height=106.0, post_step=300.0)
    # Rear paddock Level 2 cantilevered walkway balcony + glass balustrade + tubular handrail!
    b.add_box("Concrete", 0.0, +1040.0, 575.0, 9600.0, 320.0, 34.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +1192.0, 640.0, 9540.0, 12.0, 105.0)
    b.add_handrail("GalvSteel", (-4760.0, +1192.0, 592.0), (+4760.0, +1192.0, 592.0), height=105.0, post_step=300.0)

    # Twin Full-Height Exterior Steel Fire-Escape & Paddock Access Staircases on Rear Facade!
    b.add_exterior_stair_tower("DarkSteel", "GalvSteel", -3120.0, +1240.0, 40.0, 1120.0, width=280.0, depth=380.0)
    b.add_exterior_stair_tower("DarkSteel", "GalvSteel", +3120.0, +1240.0, 40.0, 1120.0, width=280.0, depth=380.0)

    # Level 3 Media Center & VIP Rooftop Pavilion — FRONT & REAR panoramic glazing + mullions!
    b.add_box("Cladding", 0.0, +240.0, 1270.0, 8600.0, 1120.0, 360.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, -326.0, 1265.0, 8240.0, 24.0, 270.0)
    b.add_box("ArchGlass", 0.0, +808.0, 1265.0, 8240.0, 24.0, 270.0)
    for mx in range(-4000, 4100, 400):
        b.add_box("DarkSteel", float(mx), -342.0, 1265.0, 16.0, 26.0, 290.0)
        b.add_box("DarkSteel", float(mx), +824.0, 1265.0, 16.0, 26.0, 290.0)
    # Side-end windows on both +/-X gables so all 4 elevations read as true architecture
    for sx in (-4808.0, +4808.0):
        b.add_box("ArchGlass", sx, +160.0, 845.0, 24.0, 1120.0, 380.0)
        b.add_box("SuzukaRed", sx, +160.0, 1082.0, 28.0, 1780.0, 42.0)

    # Overhanging White/Crimson Motorsport Roof Canopy + Rooftop Mechanicals (HVAC, Rails, Comms!)
    b.add_box("WhiteSteel", 0.0, -100.0, 1510.0, 9920.0, 2340.0, 92.0)
    b.add_box("SuzukaRed", 0.0, -1274.0, 1522.0, 9900.0, 20.0, 52.0)
    b.add_box("SuzukaRed", 0.0, +1074.0, 1522.0, 9900.0, 20.0, 42.0)
    # 6 Detailed Rooftop HVAC Chillers + Perimeter Roof Safety Handrails + Twin Broadcast Comms Masts
    for hx in (-3600.0, -2100.0, -600.0, +900.0, +2400.0, +3800.0):
        b.add_hvac_unit("Cladding", "DarkSteel", hx, +260.0, 1556.0, 460.0, 280.0, 135.0)
    b.add_handrail("GalvSteel", (-4880.0, +1020.0, 1556.0), (+4880.0, +1020.0, 1556.0), height=108.0, post_step=340.0)
    b.add_comms_mast("GalvSteel", "WhiteSteel", -1650.0, +480.0, 1556.0, height=520.0)
    b.add_comms_mast("GalvSteel", "WhiteSteel", +1850.0, +480.0, 1556.0, height=480.0)

    # Pit building fascia banner facing Main Straight (-Y in OBJ -> +Y in UE) + TrimSheet v2 soffit/fascia/louvers
    b.add_trim_quad("TrimWeathered", (-4860.0, -1240.0, 514.0), (+4860.0, -1240.0, 514.0), (+4860.0, -680.0, 514.0), (-4860.0, -680.0, 514.0), "acoustic_soffit", 22.0)
    b.add_trim_quad("TrimWeathered", (-4940.0, -1276.0, 1462.0), (+4940.0, -1276.0, 1462.0), (+4940.0, -1276.0, 1556.0), (-4940.0, -1276.0, 1556.0), "folded_aluminum", 22.0)
    b.add_trim_quad("TrimWeathered", (-4280.0, -328.0, 1404.0), (+4280.0, -328.0, 1404.0), (+4280.0, -328.0, 1462.0), (-4280.0, -328.0, 1462.0), "deep_louver", 18.0)
    b.add_quad(
        "PitBanner",
        (-4400.0, -1286.0, 1468.0), (+4400.0, -1286.0, 1468.0),
        (+4400.0, -1286.0, 1574.0), (-4400.0, -1286.0, 1574.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    counts["SM_SuzukaPitBuilding"] = b.write(OUT / "SM_SuzukaPitBuilding.obj")

    # (B) Suzuka Race Control & Iconic Vertical LED Timing Tower (20 m x 15 m x 27 m) — Wave 2B detailed
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -170.0, 2100.0, 1680.0, 420.0, world_uv=True)
    b.add_box("Concrete", 0.0, 0.0, 440.0, 1840.0, 1420.0, 880.0, world_uv=True)
    # Beveled architectural corner structural piers
    for cx in (-910.0, +910.0):
        for cy in (-700.0, +700.0):
            b.add_beveled_pillar("Concrete", cx, cy, 40.0, 1880.0, 96.0, 96.0, segs=8)
    b.add_box("ArchGlass", 0.0, -718.0, 540.0, 1540.0, 24.0, 340.0)
    b.add_box("ArchGlass", 0.0, +718.0, 540.0, 1540.0, 24.0, 340.0)
    # Mid architectural core (Z = 880..1860 cm) with all-4-elevation glazing & mullions
    b.add_box("Cladding", 0.0, 0.0, 1370.0, 1640.0, 1280.0, 980.0, world_uv=True)
    for fz in (1120.0, 1540.0):
        b.add_box("ArchGlass", 0.0, -648.0, fz, 1520.0, 26.0, 270.0)
        b.add_box("ArchGlass", 0.0, +648.0, fz, 1520.0, 26.0, 270.0)
        b.add_box("ArchGlass", -828.0, 0.0, fz, 26.0, 1140.0, 270.0)
        b.add_box("ArchGlass", +828.0, 0.0, fz, 26.0, 1140.0, 270.0)
        b.add_box("WhiteSteel", 0.0, 0.0, fz - 155.0, 1740.0, 1360.0, 38.0)
        for mx in (-600.0, -300.0, 0.0, +300.0, +600.0):
            b.add_box("DarkSteel", mx, -664.0, fz, 14.0, 24.0, 285.0)
            b.add_box("DarkSteel", mx, +664.0, fz, 14.0, 24.0, 285.0)
    # Panoramic cantilevered Race Director Bridge overlooking S/F — Track 3.1 Wave 3 curved observation deck + TrimSheet v2!
    b.add_box("DarkSteel", 0.0, -120.0, 1900.0, 1880.0, 1560.0, 68.0)
    b.add_box("ArchGlass", 0.0, -120.0, 2110.0, 1780.0, 1460.0, 360.0)
    # 10-segment sweeping curved front panoramic glass deck nose & overhanging folded aluminum cornice
    arc_segs = 10
    rx_deck, ry_deck = 940.0, 260.0
    for si in range(arc_segs):
        t0 = si / float(arc_segs)
        t1 = (si + 1) / float(arc_segs)
        a0 = math.pi * (1.0 - t0)
        a1 = math.pi * (1.0 - t1)
        x0, y0 = rx_deck * math.cos(a0), -850.0 - ry_deck * math.sin(a0)
        x1, y1 = rx_deck * math.cos(a1), -850.0 - ry_deck * math.sin(a1)
        # Curved deck floor apron + curved glass wall + curved roof overhang fascia
        b.add_quad("DarkSteel", (x0, y0, 1866.0), (x1, y1, 1866.0), (x1, y1, 1934.0), (x0, y0, 1934.0))
        b.add_quad("ArchGlass", (x0 * 0.96, y0 + 24.0, 1934.0), (x1 * 0.96, y1 + 24.0, 1934.0),
                   (x1 * 0.96, y1 + 24.0, 2290.0), (x0 * 0.96, y0 + 24.0, 2290.0))
        b.add_trim_quad("TrimWeathered", (x0 * 1.04, y0 - 24.0, 2288.0), (x1 * 1.04, y1 - 24.0, 2288.0),
                        (x1 * 1.04, y1 - 24.0, 2382.0), (x0 * 1.04, y0 - 24.0, 2382.0), "folded_aluminum", 1.0)
        b.add_quad("SuzukaRed", (x0 * 1.05, y0 - 28.0, 2314.0), (x1 * 1.05, y1 - 28.0, 2314.0),
                   (x1 * 1.05, y1 - 28.0, 2368.0), (x0 * 1.05, y0 - 28.0, 2368.0))
        # Curved soffit underside & deck cap closing the curved nose watertight
        b.add_trim_quad("TrimWeathered", (x0 * 0.96, -850.0, 1866.0), (x1 * 0.96, -850.0, 1866.0),
                        (x1, y1, 1866.0), (x0, y0, 1866.0), "acoustic_soffit", 0.8)
        b.add_quad("WhiteSteel", (x0 * 0.98, -850.0, 2382.0), (x1 * 0.98, -850.0, 2382.0),
                   (x1 * 1.04, y1 - 24.0, 2382.0), (x0 * 1.04, y0 - 24.0, 2382.0))
        if si % 2 == 0:
            b.add_beam("WhiteSteel", (x0 * 0.97, y0 + 20.0, 1930.0), (x0 * 0.97, y0 + 20.0, 2292.0), 11.0, segs=6)
    b.add_trim_quad("TrimWeathered", (-810.0, -650.0, 882.0), (+810.0, -650.0, 882.0), (+810.0, -650.0, 966.0), (-810.0, -650.0, 966.0), "deep_louver", 5.0)
    for mx in (-880.0, -440.0, 0.0, +440.0, +880.0):
        b.add_box("WhiteSteel", mx, -854.0, 2110.0, 24.0, 28.0, 380.0)
    # Crisp white sculptural roof crown + Suzuka crimson fascia + HVAC + perimeter safety rail + broadcast mast
    b.add_box("WhiteSteel", 0.0, -120.0, 2335.0, 1980.0, 1660.0, 94.0)
    b.add_box("SuzukaRed", 0.0, -956.0, 2340.0, 1960.0, 20.0, 56.0)
    b.add_hvac_unit("Cladding", "DarkSteel", -440.0, +200.0, 2382.0, 380.0, 260.0, 120.0)
    b.add_hvac_unit("Cladding", "DarkSteel", +440.0, +200.0, 2382.0, 340.0, 240.0, 115.0)
    b.add_handrail("GalvSteel", (-940.0, -900.0, 2382.0), (+940.0, -900.0, 2382.0), 105.0, 240.0)
    b.add_handrail("GalvSteel", (-940.0, +680.0, 2382.0), (+940.0, +680.0, 2382.0), 105.0, 240.0)
    b.add_comms_mast("GalvSteel", "WhiteSteel", 0.0, +200.0, 2382.0, height=580.0)
    # Iconic Vertical Suzuka LED Race-Position Timing Pylon beside the tower (-X side)
    b.add_box("DarkSteel", -1140.0, -520.0, 1280.0, 260.0, 320.0, 2560.0)
    b.add_box("SuzukaRed", -1140.0, -520.0, 2575.0, 276.0, 336.0, 42.0)
    b.add_quad(
        "TimingTower",
        (-1272.0, -650.0, 340.0), (-1272.0, -390.0, 340.0),
        (-1272.0, -390.0, 2480.0), (-1272.0, -650.0, 2480.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_quad(
        "TimingTower",
        (-1250.0, -682.0, 340.0), (-1030.0, -682.0, 340.0),
        (-1030.0, -682.0, 2480.0), (-1250.0, -682.0, 2480.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    counts["SM_SuzukaRaceControlTower"] = b.write(OUT / "SM_SuzukaRaceControlTower.obj")

    # (C) Main Straight Covered Grandstand — Grandstand V1/V2 (86 m x 20 m x 18.2 m) — WAVE 2B OVERHAUL!
    #     Beveled steel columns, open diagonal steel roof truss webbing, stepped concrete aisle
    #     staircases, tubular safety handrails, under-canopy spotlights & rooftop mechanicals!
    b = ObjBuilder()
    # Deep foundation (-420..+240 cm) so zero edge floats on the -2.4% Main Straight slope
    b.add_box("Concrete", 0.0, +180.0, -90.0, 8760.0, 2060.0, 660.0, world_uv=True)
    b.add_box("Concrete", 0.0, -820.0, 160.0, 8760.0, 110.0, 320.0, world_uv=True)
    b.add_box("SuzukaRed", 0.0, -878.0, 295.0, 8720.0, 16.0, 38.0)
    b.add_box("WhiteSteel", 0.0, -878.0, 258.0, 8720.0, 16.0, 24.0)
    # Front parapet tubular safety handrail
    b.add_handrail("GalvSteel", (-4340.0, -820.0, 320.0), (+4340.0, -820.0, 320.0), height=96.0, post_step=280.0)

    # 13 steep tiered seating rows segmented into 6 spectator bays with backrest ridges
    aisle_xs = (-3200.0, -1600.0, 0.0, +1600.0, +3200.0)
    bay_spans = [(-4240.0, -3310.0), (-3090.0, -1710.0), (-1490.0, -110.0), (+110.0, +1490.0), (+1710.0, +3090.0), (+3310.0, +4240.0)]
    for t in range(13):
        ty = -680.0 + t * 116.0
        tz = 290.0 + t * 56.0
        b.add_box("Concrete", 0.0, ty, tz - 18.0, 8580.0, 118.0, 42.0, world_uv=True)
        seat_mat = "SuzukaRed" if (t % 5 in (0, 1)) else ("WhiteSteel" if (t % 5 == 4) else "SeatDark")
        for x0, x1 in bay_spans:
            b.add_individual_seats_row(seat_mat, x0, x1, ty, tz, pitch=56.0)
    # Vomitory spectator entrance portals along mid-tier aisles
    for ax in (-1600.0, 0.0, +1600.0):
        b.add_box("Concrete", ax, -320.0, 515.0, 210.0, 150.0, 220.0, world_uv=True)
        b.add_box("DarkSteel", ax, -392.0, 495.0, 145.0, 22.0, 185.0)
    # 5 Actual Stepped Concrete Aisle Staircases + Center Tubular Safety Handrails!
    for ax in aisle_xs:
        b.add_aisle_staircase("Concrete", "GalvSteel", ax, -720.0, 275.0, +760.0, 995.0, width=185.0, steps=26)

    # Rear hospitality glass concourse with mullions + rear paddock windows
    b.add_box("Cladding", 0.0, +1040.0, 920.0, 8640.0, 380.0, 860.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +844.0, 1160.0, 8320.0, 24.0, 280.0)
    b.add_box("ArchGlass", 0.0, +1236.0, 1140.0, 8120.0, 22.0, 250.0)
    for mx in range(-4000, 4100, 400):
        b.add_box("DarkSteel", float(mx), +828.0, 1160.0, 16.0, 24.0, 300.0)
        b.add_box("DarkSteel", float(mx), +1250.0, 1140.0, 16.0, 24.0, 270.0)

    # Beveled White Steel Portal Columns + OPEN DIAGONAL STEEL ROOF TRUSS WEBBING (9 structural bents)!
    for bx in range(-4000, 4200, 1000):
        b.add_beveled_pillar("WhiteSteel", float(bx), +1180.0, 60.0, 1740.0, 74.0, 74.0, segs=8)
        b.add_roof_truss_web("WhiteSteel", "DarkSteel", float(bx), -1120.0, +1260.0, 1720.0, -8.5, 76.0, 168.0, bays=7)
        # Diagonal rear knee strut & under-canopy stadium spotlight housing
        b.add_beam("DarkSteel", (float(bx), +1180.0, 1280.0), (float(bx), +640.0, 1525.0), 14.0, segs=6)
        b.add_spotlight_housing("DarkSteel", "ArchGlass", float(bx), -960.0, 1785.0, aim_neg_x=True)
    # Longitudinal roof steel purlins visible under canopy
    for py in (-800.0, -160.0, +480.0, +1040.0):
        pz = 1712.0 + (py - 80.0) * math.tan(math.radians(-8.5))
        b.add_beam("DarkSteel", (-4420.0, py, pz), (+4420.0, py, pz), 11.0, segs=6)
    # Iconic clean white Suzuka Main Grandstand canopy with TrimSheet v2 soffit/fascia/louvers + rooftop HVAC & comms!
    b.add_pitched_slab("WhiteSteel", 0.0, +80.0, 1765.0, 8920.0, 2500.0, 56.0, pitch_x_deg=-8.5)
    b.add_trim_quad("TrimWeathered", (-4440.0, -1100.0, 1732.0), (+4440.0, -1100.0, 1732.0), (+4440.0, +1140.0, 1546.0), (-4440.0, +1140.0, 1546.0), "acoustic_soffit", 20.0)
    b.add_trim_quad("TrimWeathered", (-4460.0, -1180.0, 1894.0), (+4460.0, -1180.0, 1894.0), (+4460.0, -1180.0, 1974.0), (-4460.0, -1180.0, 1974.0), "folded_aluminum", 22.0)
    b.add_trim_quad("TrimWeathered", (-4280.0, +842.0, 946.0), (+4280.0, +842.0, 946.0), (+4280.0, +842.0, 1020.0), (-4280.0, +842.0, 1020.0), "deep_louver", 18.0)
    b.add_box("SuzukaRed", 0.0, -1165.0, 1932.0, 8920.0, 24.0, 76.0)
    for hx in (-2800.0, 0.0, +2800.0):
        b.add_hvac_unit("Cladding", "DarkSteel", hx, +1040.0, 1640.0, 380.0, 240.0, 115.0)
    b.add_comms_mast("GalvSteel", "WhiteSteel", 0.0, +1160.0, 1640.0, height=440.0)
    counts["SM_SuzukaMainGrandstand"] = b.write(OUT / "SM_SuzukaMainGrandstand.obj")

    # (D) Casio Triangle / Hairpin / Spoon / T1 Bank Viewing Grandstand (64 m x 16 m x 14 m) — Wave 2B detailed!
    b = ObjBuilder()
    # Deep hillside retaining foundation (-600..+200 cm) -> ZERO floating corners on Suzuka banks!
    b.add_box("Concrete", 0.0, +100.0, -200.0, 6560.0, 1680.0, 800.0, world_uv=True)
    b.add_box("Concrete", 0.0, -720.0, 130.0, 6560.0, 96.0, 260.0, world_uv=True)
    b.add_box("SuzukaRed", 0.0, -772.0, 242.0, 6520.0, 14.0, 32.0)
    b.add_handrail("GalvSteel", (-3240.0, -720.0, 260.0), (+3240.0, -720.0, 260.0), height=94.0, post_step=270.0)

    bank_aisles = (-1600.0, 0.0, +1600.0)
    bank_bays = [(-3140.0, -1700.0), (-1500.0, -100.0), (+100.0, +1500.0), (+1700.0, +3140.0)]
    for t in range(10):
        ty = -590.0 + t * 110.0
        tz = 235.0 + t * 54.0
        b.add_box("Concrete", 0.0, ty, tz - 16.0, 6400.0, 112.0, 38.0, world_uv=True)
        seat_mat = "SuzukaRed" if (t % 4 == 0) else ("WhiteSteel" if (t % 4 == 3) else "SeatDark")
        for x0, x1 in bank_bays:
            b.add_individual_seats_row(seat_mat, x0, x1, ty, tz, pitch=56.0)
    for ax in bank_aisles:
        b.add_aisle_staircase("Concrete", "GalvSteel", ax, -630.0, 220.0, +460.0, 760.0, width=165.0, steps=20)

    # Beveled columns + Open Diagonal Steel Roof Truss Webbing over upper 6 rows!
    for bx in range(-2800, 3000, 933):
        b.add_beveled_pillar("WhiteSteel", float(bx), +780.0, 220.0, 1275.0, 58.0, 58.0, segs=8)
        b.add_roof_truss_web("WhiteSteel", "DarkSteel", float(bx), -460.0, +880.0, 1280.0, -7.0, 58.0, 122.0, bays=5)
    b.add_pitched_slab("WhiteSteel", 0.0, +240.0, 1320.0, 6680.0, 1440.0, 42.0, pitch_x_deg=-7.0)
    b.add_trim_quad("TrimWeathered", (-3320.0, -450.0, 1292.0), (+3320.0, -450.0, 1292.0), (+3320.0, +840.0, 1192.0), (-3320.0, +840.0, 1192.0), "acoustic_soffit", 16.0)
    b.add_trim_quad("TrimWeathered", (-3340.0, -490.0, 1372.0), (+3340.0, -490.0, 1372.0), (+3340.0, -490.0, 1430.0), (-3340.0, -490.0, 1430.0), "folded_aluminum", 16.0)
    b.add_box("SuzukaRed", 0.0, -478.0, 1400.0, 6680.0, 18.0, 48.0)
    counts["SM_SuzukaBankGrandstand"] = b.write(OUT / "SM_SuzukaBankGrandstand.obj")

    # (E) Suzuka Start/Finish Overhead Open Steel Lattice Gantry Truss (29 m nominal span, clear soffit 7.8 m)
    #     PRESERVES 100% OF DYNAMIC 3D FIA StartGantryLights AT Z = 755..783 cm!
    b = ObjBuilder()
    for py in (-1450.0, +1450.0):
        # Beveled concrete foundation pedestal
        b.add_box("Concrete", 0.0, py, -160.0, 230.0, 230.0, 360.0, world_uv=True)
        b.add_box("Concrete", 0.0, py, +32.0, 198.0, 198.0, 34.0, world_uv=True)
        # Open 3D Diagonal Steel Lattice Portal Tower (Z = 45..1005 cm)
        b.add_lattice_tower("WhiteSteel", "DarkSteel", 0.0, py, 45.0, 1005.0, 62.0, 54.0, bays=6, chord_r=15.0, web_r=7.5)
    # Open Diagonal Steel Lattice Overhead Bridge Truss spanning Y = -1480..+1480 cm (Z = 782..1005 cm)
    truss_bays = 16
    y_min, y_max = -1480.0, +1480.0
    dy = (y_max - y_min) / float(truss_bays)
    for lx in (-66.0, +66.0):
        b.add_beam("DarkSteel", (lx, y_min, 788.0), (lx, y_max, 788.0), 13.0, segs=6)
        b.add_beam("WhiteSteel", (lx, y_min, 998.0), (lx, y_max, 998.0), 13.0, segs=6)
    for j in range(truss_bays):
        y0 = y_min + j * dy
        y1 = y0 + dy
        for lx in (-66.0, +66.0):
            b.add_beam("DarkSteel", (lx, y0, 788.0), (lx, y0, 998.0), 7.5, segs=5)
            if j % 2 == 0:
                b.add_beam("GalvSteel", (lx, y0, 788.0), (lx, y1, 998.0), 7.0, segs=5)
            else:
                b.add_beam("GalvSteel", (lx, y0, 998.0), (lx, y1, 788.0), 7.0, segs=5)
        # Top & bottom horizontal cross-bracing between front (-X) & rear (+X) truss planes
        b.add_beam("DarkSteel", (-66.0, y0, 788.0), (+66.0, y0, 788.0), 7.5, segs=5)
        b.add_beam("DarkSteel", (-66.0, y0, 998.0), (+66.0, y0, 998.0), 7.5, segs=5)
        b.add_beam("GalvSteel", (-66.0, y0, 998.0), (+66.0, y1, 998.0), 5.5, segs=4)
    # Recessed dark backing frame + proud unobstructed Suzuka Start/Finish banners + TrimSheet v2 casing
    b.add_box("DarkSteel", 0.0, 0.0, 886.0, 158.0, 2480.0, 184.0)
    b.add_trim_quad("TrimWeathered", (-79.0, -1240.0, 792.0), (-79.0, +1240.0, 792.0), (+79.0, +1240.0, 792.0), (+79.0, -1240.0, 792.0), "acoustic_soffit", 8.0)
    b.add_trim_quad("TrimWeathered", (-79.0, -1242.0, 792.0), (+79.0, -1242.0, 792.0), (+79.0, -1242.0, 978.0), (-79.0, -1242.0, 978.0), "folded_aluminum", 1.5)
    b.add_trim_quad("TrimWeathered", (+79.0, +1242.0, 792.0), (-79.0, +1242.0, 792.0), (-79.0, +1242.0, 978.0), (+79.0, +1242.0, 978.0), "folded_aluminum", 1.5)
    b.add_quad(
        "GantryBanner",
        (-81.0, +1225.0, 798.0), (-81.0, -1225.0, 798.0),
        (-81.0, -1225.0, 974.0), (-81.0, +1225.0, 974.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_quad(
        "GantryBanner",
        (+81.0, -1225.0, 798.0), (+81.0, +1225.0, 798.0),
        (+81.0, +1225.0, 974.0), (+81.0, -1225.0, 974.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    # Rear Grated Steel Maintenance Catwalk (+X side, Z = 796 cm) + Tubular Safety Handrail!
    b.add_box("GalvSteel", +132.0, 0.0, 796.0, 96.0, 2860.0, 10.0)
    for cy in range(-1360, 1400, 340):
        b.add_beam("DarkSteel", (+76.0, float(cy), 792.0), (+178.0, float(cy), 792.0), 6.0, segs=5)
    b.add_handrail("GalvSteel", (+176.0, -1410.0, 801.0), (+176.0, +1410.0, 801.0), height=106.0, post_step=240.0)
    # 4 Overhead FIA Broadcast Camera Pods + 6 Angled Banner Spotlight Housings + Telemetry Dishes!
    for cy in (-960.0, -320.0, +320.0, +960.0):
        b.add_camera_pod("DarkSteel", "ArchGlass", -92.0, cy, 744.0)
    for sy in (-1120.0, -680.0, -240.0, +240.0, +680.0, +1120.0):
        b.add_spotlight_housing("DarkSteel", "ArchGlass", -88.0, sy, 1018.0, aim_neg_x=True)
    b.add_comms_mast("GalvSteel", "WhiteSteel", +110.0, -1340.0, 1005.0, height=280.0)
    b.add_comms_mast("GalvSteel", "WhiteSteel", +110.0, +1340.0, 1005.0, height=280.0)
    counts["SM_SuzukaStartGantry"] = b.write(OUT / "SM_SuzukaStartGantry.obj")

    # (F) Iconic Suzuka Crossover Bridge Overhead Open Steel Lattice Sponsor Arch (16.4 m Overpass Deck!)
    #     Seated cleanly on the 1.35 m concrete parapets (Y = +/-830 cm), clear soffit = 6.60 m!
    b = ObjBuilder()
    for py in (-830.0, +830.0):
        b.add_box("Concrete", 0.0, py, 165.0, 178.0, 74.0, 74.0, world_uv=True)
        # Open diagonal steel lattice portal pylon (Z = 200..872 cm)
        b.add_lattice_tower("WhiteSteel", "SuzukaRed", 0.0, py, 200.0, 872.0, 56.0, 34.0, bays=5, chord_r=13.5, web_r=6.5)
    # Open diagonal steel lattice span (Z = 660..872 cm, Y = -850..+850 cm)
    arch_bays = 10
    ay_min, ay_max = -850.0, +850.0
    ady = (ay_max - ay_min) / float(arch_bays)
    for lx in (-60.0, +60.0):
        b.add_beam("DarkSteel", (lx, ay_min, 666.0), (lx, ay_max, 666.0), 12.0, segs=6)
        b.add_beam("SuzukaRed", (lx, ay_min, 868.0), (lx, ay_max, 868.0), 13.0, segs=6)
    for j in range(arch_bays):
        y0 = ay_min + j * ady
        y1 = y0 + ady
        for lx in (-60.0, +60.0):
            b.add_beam("WhiteSteel", (lx, y0, 666.0), (lx, y0, 868.0), 7.0, segs=5)
            if j % 2 == 0:
                b.add_beam("GalvSteel", (lx, y0, 666.0), (lx, y1, 868.0), 6.5, segs=5)
            else:
                b.add_beam("GalvSteel", (lx, y0, 868.0), (lx, y1, 666.0), 6.5, segs=5)
        b.add_beam("DarkSteel", (-60.0, y0, 666.0), (+60.0, y0, 666.0), 6.5, segs=5)
        b.add_beam("DarkSteel", (-60.0, y0, 868.0), (+60.0, y0, 868.0), 6.5, segs=5)
    # Sponsor backing box + proud unobstructed Front & Rear "SUZUKA GP • UNREALTOUR" banners + TrimSheet v2 casing
    b.add_box("WhiteSteel", 0.0, 0.0, 764.0, 146.0, 1410.0, 178.0)
    b.add_trim_quad("TrimWeathered", (-73.0, -705.0, 673.0), (-73.0, +705.0, 673.0), (+73.0, +705.0, 673.0), (+73.0, -705.0, 673.0), "acoustic_soffit", 6.0)
    b.add_trim_quad("TrimWeathered", (-73.0, -707.0, 673.0), (+73.0, -707.0, 673.0), (+73.0, -707.0, 854.0), (-73.0, -707.0, 854.0), "folded_aluminum", 1.2)
    b.add_trim_quad("TrimWeathered", (+73.0, +707.0, 673.0), (-73.0, +707.0, 673.0), (-73.0, +707.0, 854.0), (+73.0, +707.0, 854.0), "folded_aluminum", 1.2)
    b.add_quad(
        "BridgeBanner",
        (-75.0, +695.0, 678.0), (-75.0, -695.0, 678.0),
        (-75.0, -695.0, 850.0), (-75.0, +695.0, 850.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_quad(
        "BridgeBanner",
        (+75.0, -695.0, 678.0), (+75.0, +695.0, 678.0),
        (+75.0, +695.0, 850.0), (+75.0, -695.0, 850.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    # Rear steel maintenance catwalk + safety railings + 3 broadcast camera pods + 6 banner spotlights!
    b.add_box("GalvSteel", +118.0, 0.0, 674.0, 82.0, 1620.0, 10.0)
    b.add_handrail("GalvSteel", (+156.0, -800.0, 679.0), (+156.0, +800.0, 679.0), height=104.0, post_step=230.0)
    for cy in (-480.0, 0.0, +480.0):
        b.add_camera_pod("DarkSteel", "ArchGlass", -82.0, cy, 622.0)
    for sy in (-660.0, -400.0, -140.0, +140.0, +400.0, +660.0):
        b.add_spotlight_housing("DarkSteel", "ArchGlass", -80.0, sy, 886.0, aim_neg_x=True)
    counts["SM_SuzukaBridgeSponsorArch"] = b.write(OUT / "SM_SuzukaBridgeSponsorArch.obj")

    # (G) Wave 2A FIA Safety Catch-Fence Stanchion + Wire Mesh Module (4.0 m nominal;
    #     continuous gap-free curved wire mesh + tension cables are ALSO spline-extruded in C++!)
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 4.0, 424.0, 12.0, 8.0)
    for px in (-200.0, 0.0, +200.0):
        b.add_box("GalvSteel", px, 0.0, 122.0, 8.5, 10.5, 244.0)
        b.add_beam("GalvSteel", (px, 0.0, 240.0), (px, -46.0, 286.0), 4.5, segs=6)
    for hz in (36.0, 68.0, 100.0, 132.0, 164.0, 196.0, 228.0):
        b.add_box("GalvSteel", 0.0, 0.0, hz, 424.0, 2.6, 2.6)
    b.add_box("GalvSteel", 0.0, -23.0, 263.0, 424.0, 2.6, 2.6)
    b.add_box("GalvSteel", 0.0, -46.0, 286.0, 424.0, 3.0, 3.0)
    # Crisp M_Wire debris catch-fence mesh panel spanning vertical + inward-cantilevered overhang
    b.add_quad("WireMesh", (-212.0, 0.0, 8.0), (+212.0, 0.0, 8.0), (+212.0, 0.0, 240.0), (-212.0, 0.0, 240.0),
               (0.0, 0.0), (4.24, 0.0), (4.24, 2.32), (0.0, 2.32))
    b.add_quad("WireMesh", (-212.0, 0.0, 240.0), (+212.0, 0.0, 240.0), (+212.0, -46.0, 286.0), (-212.0, -46.0, 286.0),
               (0.0, 0.0), (4.24, 0.0), (4.24, 0.65), (0.0, 0.65))
    counts["SM_SuzukaCatchFence"] = b.write(OUT / "SM_SuzukaCatchFence.obj")

    return counts


# ==============================================================================
# 4. Trackside FIA Furniture & Knockable Braking Boards (cm, Z-up)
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
        counts[f"SM_SuzukaBrakeBoard_{dist}"] = b.write(OUT / f"SM_SuzukaBrakeBoard_{dist}.obj")

    # Wave 2A: FIA Tyre-Wall Conveyor Belt with Visible 3D Nested Tyre Stacks & Scuffed Rubber Belt!
    b = ObjBuilder()
    b.add_box("RubberBelt", 0.0, 0.0, 52.0, 200.0, 8.0, 104.0)
    b.add_box("RubberBelt", 0.0, 0.0, 96.0, 200.0, 10.5, 11.0)
    b.add_box("RubberBelt", 0.0, 0.0, 52.0, 200.0, 9.6, 8.0)
    b.add_box("RubberBelt", 0.0, 0.0, 8.0, 200.0, 10.5, 11.0)
    b.add_box("SuzukaRed", -50.0, 0.0, 98.0, 96.0, 11.2, 8.0)
    b.add_box("WhiteSteel", +50.0, 0.0, 98.0, 96.0, 11.2, 8.0)
    for sx in (-74.0, 0.0, 74.0):
        b.add_box("GalvSteel", sx, 0.0, 52.0, 5.5, 11.8, 98.0)
    # Nested 3D cylindrical rubber tyres visibly stacked behind & slightly crowning above the conveyor belt
    for tx in (-66.0, 0.0, +66.0):
        for tz0, tz1 in ((0.0, 34.0), (35.0, 69.0), (70.0, 107.0)):
            b.add_cylinder_z("RubberBelt", tx, +35.0, tz0, tz1, 31.5, 31.5, segs=12)
        b.add_cylinder_z("DrainSump", tx, +35.0, 105.5, 107.6, 17.5, 17.5, segs=10)
    for tx in (-33.0, +33.0):
        for tz0, tz1 in ((0.0, 34.0), (35.0, 69.0), (70.0, 105.0)):
            b.add_cylinder_z("RubberBelt", tx, +84.0, tz0, tz1, 31.0, 31.0, segs=10)
    counts["SM_SuzukaTyreConveyorBelt"] = b.write(OUT / "SM_SuzukaTyreConveyorBelt.obj")

    # FIA Glowing Green LED Marshal Flag Panel
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 34.0, 34.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 215.0, 5.2, segs=10)
    b.add_box("DarkSteel", 0.0, 0.0, 242.0, 18.0, 98.0, 76.0, front_x_mat="MarshalLED")
    b.add_box("DarkSteel", -14.0, 0.0, 279.0, 16.0, 100.0, 3.5)
    b.add_box("DarkSteel", -14.0, -49.0, 242.0, 16.0, 3.5, 76.0)
    b.add_box("DarkSteel", -14.0, +49.0, 242.0, 16.0, 3.5, 76.0)
    counts["SM_SuzukaMarshalLEDPanel"] = b.write(OUT / "SM_SuzukaMarshalLEDPanel.obj")

    # Trackside FIA Marshal Post Shelter Hut (3.6 m x 2.2 m x 2.8 m, embedded -120 cm)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -50.0, 380.0, 240.0, 140.0, world_uv=True)
    b.add_box("WhiteSteel", 0.0, +90.0, 145.0, 360.0, 24.0, 250.0)
    b.add_box("WhiteSteel", -172.0, 0.0, 145.0, 24.0, 200.0, 250.0)
    b.add_box("WhiteSteel", +172.0, 0.0, 145.0, 24.0, 200.0, 250.0)
    b.add_box("WhiteSteel", 0.0, -90.0, 58.0, 360.0, 20.0, 92.0)
    b.add_box("SuzukaRed", 0.0, -102.0, 88.0, 360.0, 6.0, 22.0)
    b.add_pitched_slab("WhiteSteel", 0.0, -10.0, 278.0, 410.0, 260.0, 18.0, pitch_x_deg=-6.0)
    b.add_box("SuzukaRed", 0.0, -138.0, 286.0, 410.0, 8.0, 24.0)
    counts["SM_SuzukaMarshalHut"] = b.write(OUT / "SM_SuzukaMarshalHut.obj")

    # Multi-team Suzuka Pit Wall Timing Stand
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 10.0, 520.0, 165.0, 20.0)
    for sx in (-248.0, -82.0, +82.0, +248.0):
        b.add_box("DarkSteel", sx, -72.0, 128.0, 10.0, 10.0, 236.0)
        b.add_box("DarkSteel", sx, +70.0, 62.0, 9.0, 9.0, 104.0)
    b.add_box("DarkSteel", 0.0, +76.0, 62.0, 512.0, 6.0, 96.0)
    b.add_box("SuzukaRed", 0.0, +79.5, 96.0, 506.0, 2.5, 16.0)
    b.add_box("WhiteSteel", 0.0, +79.5, 76.0, 506.0, 2.5, 10.0)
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
    b.add_box("SuzukaRed", 0.0, +98.5, 246.0, 532.0, 3.0, 9.0)
    counts["SM_SuzukaPitWallStand"] = b.write(OUT / "SM_SuzukaPitWallStand.obj")

    # FIA Pit-Lane 80 km/h Speed Limit Sign
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 28.0, 28.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 242.0, 4.5, segs=10)
    b.add_box("GalvSteel", 2.0, 0.0, 250.0, 3.5, 56.0, 56.0)
    b.add_disc_x("PitSpeed80", -2.5, 0.0, 250.0, 42.0, segs=24, facing_neg_x=True)
    b.add_disc_x("GalvSteel", 3.8, 0.0, 250.0, 42.0, segs=24, facing_neg_x=False)
    counts["SM_SuzukaPitSpeedSign_80"] = b.write(OUT / "SM_SuzukaPitSpeedSign_80.obj")

    # Armco Guardrail I-beam H-Post + FIA Red/White Reflector
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 62.0, 3.4, 11.5, 124.0)
    b.add_box("GalvSteel", -5.4, 0.0, 62.0, 2.2, 12.0, 124.0)
    b.add_box("GalvSteel", +5.4, 0.0, 62.0, 2.2, 12.0, 124.0)
    b.add_box("DarkSteel", 0.0, 0.0, 130.0, 6.2, 12.5, 15.0)
    b.add_box("RedReflector", -3.9, 0.0, 131.0, 1.8, 9.8, 11.0)
    b.add_box("WhiteReflector", +3.9, 0.0, 131.0, 1.8, 9.8, 11.0)
    counts["SM_SuzukaArmcoPostReflector"] = b.write(OUT / "SM_SuzukaArmcoPostReflector.obj")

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
    counts["SM_SuzukaDrainageGrate"] = b.write(OUT / "SM_SuzukaDrainageGrate.obj")

    # Giant Suzuka Race-Day Broadcast LED BigScreen (14 m x 7 m)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -135.0, 240.0, 1150.0, 330.0)
    for ty in (-420.0, +420.0):
        b.add_box("WhiteSteel", 0.0, ty, 240.0, 62.0, 62.0, 840.0)
        b.add_box("GalvSteel", 0.0, ty, 190.0, 74.0, 74.0, 14.0)
        b.add_box("GalvSteel", 0.0, ty, 410.0, 74.0, 74.0, 14.0)
    b.add_box("DarkSteel", 0.0, 0.0, 560.0, 48.0, 920.0, 54.0)
    b.add_box("DarkSteel", 0.0, 0.0, 950.0, 88.0, 1460.0, 760.0)
    b.add_box("SuzukaRed", -46.0, 0.0, 1344.0, 16.0, 1464.0, 32.0)
    b.add_box("WhiteSteel", -46.0, 0.0, 558.0, 16.0, 1464.0, 24.0)
    b.add_quad(
        "SuzukaBigScreen",
        (-45.5, +695.0, 598.0), (-45.5, -695.0, 598.0),
        (-45.5, -695.0, 1302.0), (-45.5, +695.0, 1302.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    counts["SM_SuzukaBigScreen"] = b.write(OUT / "SM_SuzukaBigScreen.obj")
    return counts


# ==============================================================================
# 5. Solid Opaque Nanite Japanese Autumn Afternoon Foliage (cm, Z-up, 12 m nominal)
#    ZERO alpha-masked cards -> peak 4K Epic Nanite + VSM FPS & zero shimmer!
# ==============================================================================
def build_japanese_foliage():
    counts = {}

    # (A) SM_SuzukaJapaneseCedar — Tall stately Japanese Sugi/Hinoki Cedar (1250 cm)
    b = ObjBuilder()
    rng = np.random.default_rng(58071)
    # Straight reddish-brown cedar trunk embedded -130 cm so steep Mie hillsides never expose roots
    b.add_foliage_limb("SuzukaFoliage", (0, 0, -130.0), (0, 0, 1180.0), 21.0, 21.0, 0.72, 0.08, rng, sides=7, is_needle=False)
    num_boughs = 56
    for j in range(num_boughs):
        h = j / float(num_boughs)
        ang = j * 2.39996 + rng.uniform(-0.26, 0.26)
        ca, sa = math.cos(ang), math.sin(ang)
        # Sleek upright Japanese Sugi silhouette (narrower and taller than European spruce)
        length = (32.0 + 235.0 * ((1.0 - h) ** 0.80)) * rng.uniform(0.78, 1.15)
        z_root = 210.0 + h * 970.0
        z_tip = z_root + (44.0 - 0.14 * length)
        tone = (0.48 + 0.44 * h) * rng.uniform(0.84, 1.14)
        b.add_foliage_limb(
            "SuzukaFoliage",
            (ca * 10.0, sa * 10.0, z_root - 14.0),
            (ca * length, sa * length, z_tip + 20.0),
            0.25 * length + 20.0, 34.0, tone, 0.30, rng, sides=8, is_needle=True,
        )
        if h < 0.80:
            for side in (-1.0, 1.0):
                px, py = ca * length * 0.56, sa * length * 0.56
                pz = z_root + (z_tip - z_root) * 0.56
                lx = ca * 0.62 - sa * side * 0.78
                ly = sa * 0.62 + ca * side * 0.78
                sub_len = length * 0.42
                b.add_foliage_limb(
                    "SuzukaFoliage",
                    (px, py, pz),
                    (px + lx * sub_len, py + ly * sub_len, pz + rng.uniform(10.0, 34.0)),
                    0.15 * length + 14.0, 24.0, tone * 1.12, 0.30, rng, sides=7, is_needle=True,
                )
    b.add_foliage_limb("SuzukaFoliage", (0, 0, 1080.0), (0, 0, 1275.0), 42.0, 42.0, 0.96, 0.30, rng, sides=8, is_needle=True)
    counts["SM_SuzukaJapaneseCedar"] = b.write(OUT / "SM_SuzukaJapaneseCedar.obj")

    # (B) SM_SuzukaJapanesePine — Sculpted Japanese Akamatsu / Kuromatsu Pine (1180 cm)
    b = ObjBuilder()
    rng = np.random.default_rng(58072)
    lean_x, lean_y = 26.0, -18.0
    b.add_foliage_limb("SuzukaFoliage", (0, 0, -130.0), (lean_x * 0.5, lean_y * 0.5, 600.0), 22.0, 22.0, 0.84, 0.08, rng, sides=7, is_needle=False)
    b.add_foliage_limb("SuzukaFoliage", (lean_x * 0.5, lean_y * 0.5, 580.0), (lean_x, lean_y, 1110.0), 14.0, 14.0, 0.80, 0.08, rng, sides=6, is_needle=False)
    num_pine = 42
    for j in range(num_pine):
        h = j / float(num_pine)
        ang = j * 2.39996 + rng.uniform(-0.32, 0.32)
        ca, sa = math.cos(ang), math.sin(ang)
        profile = math.sin(h * math.pi * 0.85 + 0.18) * (0.48 + 0.52 * (1.0 - 0.52 * h))
        length = (65.0 + 265.0 * profile) * rng.uniform(0.78, 1.16)
        z0 = 400.0 + h * 725.0
        z1 = z0 + rng.uniform(16.0, 62.0) - 0.10 * length
        bx0 = lean_x * (0.35 + 0.65 * h)
        by0 = lean_y * (0.35 + 0.65 * h)
        tone = (0.52 + 0.42 * h) * rng.uniform(0.84, 1.14)
        b.add_foliage_limb(
            "SuzukaFoliage",
            (bx0 + ca * 14.0, by0 + sa * 14.0, z0 - 8.0),
            (bx0 + ca * length, by0 + sa * length, z1 + 14.0),
            0.25 * length + 20.0, 30.0, tone, 0.52, rng, sides=8, is_needle=True,
        )
        if h < 0.86:
            for side in (-1.0, 1.0):
                px = bx0 + ca * length * 0.56
                py = by0 + sa * length * 0.56
                pz = z0 + (z1 - z0) * 0.56
                lx = ca * 0.55 - sa * side * 0.83
                ly = sa * 0.55 + ca * side * 0.83
                sub_len = length * 0.44
                b.add_foliage_limb(
                    "SuzukaFoliage",
                    (px, py, pz),
                    (px + lx * sub_len, py + ly * sub_len, pz + rng.uniform(8.0, 30.0)),
                    0.15 * length + 14.0, 24.0, tone * 1.10, 0.52, rng, sides=7, is_needle=True,
                )
    b.add_foliage_limb("SuzukaFoliage", (lean_x, lean_y, 1040.0), (lean_x, lean_y, 1210.0), 64.0, 58.0, 0.96, 0.52, rng, sides=8, is_needle=True)
    counts["SM_SuzukaJapanesePine"] = b.write(OUT / "SM_SuzukaJapanesePine.obj")

    # (C) SM_SuzukaAutumnMaple — Japanese Autumn Momiji Maple / Ginkgo Broadleaf Crown (980 cm)
    b = ObjBuilder()
    rng = np.random.default_rng(58073)
    b.add_foliage_limb("SuzukaFoliage", (0, 0, -130.0), (0, 0, 420.0), 20.0, 20.0, 0.76, 0.08, rng, sides=7, is_needle=False)
    # 5 forked graceful broadleaf limbs supporting a rounded Japanese autumn maple/ginkgo crown
    for k in range(5):
        ang = 2.0 * math.pi * k / 5.0 + rng.uniform(-0.22, 0.22)
        ca, sa = math.cos(ang), math.sin(ang)
        mid = (ca * 140.0, sa * 140.0, 620.0 + rng.uniform(-35.0, 45.0))
        b.add_foliage_limb("SuzukaFoliage", (0, 0, 360.0), mid, 12.0, 12.0, 0.74, 0.08, rng, sides=5, is_needle=False)
    # 38 rounded layered autumn leaf clusters (zone_v = 0.72 -> crimson maple / burnt orange / golden ginkgo!)
    for j in range(38):
        h = j / 38.0
        ang = j * 2.39996 + rng.uniform(-0.35, 0.35)
        ca, sa = math.cos(ang), math.sin(ang)
        shell = math.sin(h * math.pi * 0.86 + 0.14)
        rad = (95.0 + 255.0 * shell) * rng.uniform(0.76, 1.18)
        z0 = 360.0 + h * 540.0
        z1 = z0 + rng.uniform(45.0, 125.0)
        tone = (0.58 + 0.38 * h) * rng.uniform(0.86, 1.14)
        b.add_foliage_limb(
            "SuzukaFoliage",
            (ca * rad * 0.32, sa * rad * 0.32, z0),
            (ca * rad, sa * rad, z1),
            92.0 + 46.0 * shell, 58.0, tone, 0.72, rng, sides=8, is_needle=True, crown_center=(0.0, 0.0, 580.0),
        )
    b.add_foliage_limb("SuzukaFoliage", (0, 0, 790.0), (0, 0, 1020.0), 140.0, 130.0, 0.96, 0.72, rng, sides=8, is_needle=True, crown_center=(0.0, 0.0, 580.0))
    counts["SM_SuzukaAutumnMaple"] = b.write(OUT / "SM_SuzukaAutumnMaple.obj")

    # (D) SM_SuzukaShrub — Hillside undergrowth clump (230 cm)
    b = ObjBuilder()
    rng = np.random.default_rng(58074)
    for j in range(16):
        ang = j * 2.39996 + rng.uniform(-0.3, 0.3)
        ca, sa = math.cos(ang), math.sin(ang)
        r = rng.uniform(90.0, 200.0)
        h = rng.uniform(105.0, 225.0)
        tone = rng.uniform(0.56, 1.02)
        b.add_foliage_limb(
            "SuzukaFoliage",
            (ca * 18.0, sa * 18.0, -35.0),
            (ca * r, sa * r, h),
            70.0, 58.0, tone, 0.90, rng, sides=8, is_needle=True, crown_center=(0.0, 0.0, 90.0),
        )
    counts["SM_SuzukaShrub"] = b.write(OUT / "SM_SuzukaShrub.obj")
    return counts


def main():
    build_brake_board_textures()
    build_pit_speed_texture()
    build_marshal_led_texture()
    build_pit_monitors_texture()
    build_suzuka_bigscreen_texture()
    build_banner_textures()

    c_furn = build_furniture()
    c_land = build_landmarks()
    c_fol = build_japanese_foliage()

    print(f"Generated Suzuka Wave 2 assets in {OUT}:")
    for group_name, d in (("Furniture", c_furn), ("Landmarks", c_land), ("Foliage", c_fol)):
        total = sum(d.values())
        print(f"  [{group_name}] {len(d)} meshes, {total:,} total tris:")
        for k, v in d.items():
            print(f"    {k:30s} {v:6,} tris")


if __name__ == "__main__":
    main()
