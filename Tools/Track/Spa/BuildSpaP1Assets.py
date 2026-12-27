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
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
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
        b.add_box("BoardEdge", 0.0, 0.0, 118.0, 6.0, 124.0, 72.0,
                  front_x_mat=f"BoardFace_{dist}", back_x_mat=f"BoardFace_{dist}")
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

    # (A) Iconic Eau Rouge / Raidillon Steep Hillside Grandstand (96 m x 22 m x 19.5 m)
    b = ObjBuilder()
    # Deep terraced hillside concrete retaining foundation (Z=-1250..300 cm) so ZERO corners
    # ever float on Raidillon's steep 16.8% Ardennes hillside!
    b.add_box("Concrete", 0.0, +220.0, -475.0, 9800.0, 2100.0, 1550.0, world_uv=True)
    # Front retaining concourse wall & safety parapet extending down into hillside
    b.add_box("Concrete", 0.0, -800.0, -340.0, 9800.0, 120.0, 1400.0, world_uv=True)
    # Architectural concrete side buttress ribs framing the steep retaining wall
    for rx in (-4880.0, +4880.0):
        for ry in (-600.0, -100.0, +400.0, +900.0):
            b.add_box("DarkSteel", rx, ry, -240.0, 32.0, 64.0, 1200.0)
    b.add_box("SpaRed", 0.0, -864.0, 340.0, 9760.0, 16.0, 36.0)
    b.add_box("SpaYellow", 0.0, -864.0, 304.0, 9760.0, 16.0, 22.0)

    # 14 steep raked Belgian spectator tiers stepping up the Ardennes hillside!
    tiers = 14
    for t in range(tiers):
        ty = -680.0 + t * 112.0
        tz = 330.0 + t * 62.0
        # Concrete step riser + tread
        b.add_box("Concrete", 0.0, ty, tz - 18.0, 9560.0, 114.0, 42.0, world_uv=True)
        # Belgian grandstands alternating crimson red, charcoal & Belgian gold seat bands!
        seat_mat = "SpaRed" if (t % 5 in (0, 1)) else ("SpaYellow" if (t % 5 == 4) else "SeatDark")
        b.add_box(seat_mat, 0.0, ty - 14.0, tz + 16.0, 9440.0, 64.0, 38.0)

    # Concrete stairwell aisles dividing the 96 m grandstand into 6 crisp bays
    for ax in (-3800.0, -1900.0, 0.0, +1900.0, +3800.0):
        b.add_box("Concrete", ax, +80.0, 740.0, 180.0, 1640.0, 46.0, world_uv=True)

    # Rear hospitality VIP glass concourse pavilion at top of tiers (Y=+880..+1220, Z=1180..1580)
    b.add_box("Cladding", 0.0, +1040.0, 1360.0, 9600.0, 380.0, 420.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +844.0, 1380.0, 9320.0, 24.0, 300.0)
    for mx in range(-4400, 4600, 440):
        b.add_box("DarkSteel", float(mx), +828.0, 1380.0, 16.0, 26.0, 340.0)

    # Rear structural steel support towers & angled roof trusses (9 structural bents across 96 m)
    for bx in range(-4600, 4800, 1150):
        b.add_box("DarkSteel", float(bx), +1180.0, 960.0, 64.0, 64.0, 1820.0)
        # Angled cantilevered steel roof girder sweeping forward over all 14 seating tiers
        b.add_pitched_slab("DarkSteel", float(bx), +120.0, 1740.0, 44.0, 2420.0, 72.0, pitch_x_deg=-9.5)
        # Diagonal brace strut
        b.add_pitched_slab("DarkSteel", float(bx), +820.0, 1520.0, 32.0, 760.0, 36.0, pitch_x_deg=34.0)

    # Dramatic cantilevered Belgian red roof canopy sweeping forward over the hillside!
    b.add_pitched_slab("SpaRoofRed", 0.0, +100.0, 1820.0, 9960.0, 2500.0, 64.0, pitch_x_deg=-9.5)
    b.add_pitched_slab("DarkSteel", 0.0, +100.0, 1775.0, 9920.0, 2460.0, 28.0, pitch_x_deg=-9.5)
    # Front roof fascia banner ("EAU ROUGE • RAIDILLON • SPA") facing -Y in OBJ (= +Y in UE!)
    b.add_quad(
        "EauRougeBanner",
        (-4920.0, -1140.0, 1930.0), (+4920.0, -1140.0, 1930.0),
        (+4920.0, -1140.0, 2095.0), (-4920.0, -1140.0, 2095.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_box("DarkSteel", 0.0, -1124.0, 2012.0, 9960.0, 28.0, 176.0)
    counts["SM_SpaEauRougeStand"] = b.write(OUT / "SM_SpaEauRougeStand.obj")

    # (B) Main Straight & La Source Covered Grandstand (74 m x 17 m x 15 m)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +120.0, -120.0, 7560.0, 1740.0, 540.0, world_uv=True)
    b.add_box("Concrete", 0.0, -720.0, 130.0, 7560.0, 96.0, 260.0, world_uv=True)
    b.add_box("SpaRed", 0.0, -772.0, 242.0, 7520.0, 14.0, 32.0)
    b.add_box("SpaYellow", 0.0, -772.0, 212.0, 7520.0, 14.0, 18.0)

    for t in range(11):
        ty = -610.0 + t * 108.0
        tz = 240.0 + t * 52.0
        b.add_box("Concrete", 0.0, ty, tz - 16.0, 7400.0, 110.0, 38.0, world_uv=True)
        seat_mat = "SpaRed" if (t % 4 in (0, 1)) else "SeatDark"
        b.add_box(seat_mat, 0.0, ty - 12.0, tz + 14.0, 7300.0, 60.0, 34.0)

    # Rear concourse cladding & VIP windows
    b.add_box("Cladding", 0.0, +820.0, 740.0, 7440.0, 340.0, 740.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, +644.0, 960.0, 7180.0, 22.0, 240.0)
    for bx in range(-3500, 3700, 1000):
        b.add_box("DarkSteel", float(bx), +940.0, 760.0, 56.0, 56.0, 1420.0)
        b.add_pitched_slab("DarkSteel", float(bx), +80.0, 1360.0, 38.0, 1960.0, 56.0, pitch_x_deg=-7.5)
    b.add_pitched_slab("SpaRoofRed", 0.0, +80.0, 1425.0, 7680.0, 2060.0, 52.0, pitch_x_deg=-7.5)
    b.add_box("DarkSteel", 0.0, -930.0, 1555.0, 7680.0, 24.0, 92.0)
    b.add_box("SpaYellow", 0.0, -944.0, 1540.0, 7640.0, 12.0, 26.0)
    counts["SM_SpaMainGrandstand"] = b.write(OUT / "SM_SpaMainGrandstand.obj")

    # (C) Modern Spa F1 Pit Complex & Paddock Building (88 m x 18 m x 12.8 m)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -140.0, 9000.0, 1920.0, 340.0, world_uv=True)
    # Main 2-story pit building shell
    b.add_box("Cladding", 0.0, +100.0, 580.0, 8800.0, 1620.0, 1100.0, world_uv=True)
    # Ground floor: 12 recessed F1 garage bays along track-facing front (-Y in OBJ -> +Y in UE)
    for i in range(12):
        gx = -3960.0 + i * 720.0
        b.add_box("DarkSteel", gx, -714.0, 230.0, 580.0, 24.0, 410.0)
        b.add_box("RubberBelt", gx, -700.0, 225.0, 530.0, 12.0, 380.0)
        # Garage divider pillar
        b.add_box("Concrete", gx - 360.0, -724.0, 260.0, 110.0, 64.0, 480.0, world_uv=True)
    b.add_box("Concrete", +4320.0, -724.0, 260.0, 110.0, 64.0, 480.0, world_uv=True)
    # Mid-level cantilevered Paddock Club balcony deck + glass balustrade
    b.add_box("DarkSteel", 0.0, -820.0, 520.0, 8920.0, 280.0, 42.0)
    b.add_box("ArchGlass", 0.0, -948.0, 600.0, 8840.0, 12.0, 120.0)
    b.add_box("GalvSteel", 0.0, -948.0, 664.0, 8880.0, 16.0, 10.0)
    # Upper floor full-height reflective Paddock Club VIP curtain glazing with mullions
    b.add_box("ArchGlass", 0.0, -716.0, 830.0, 8560.0, 26.0, 460.0)
    for mx in range(-4200, 4400, 350):
        b.add_box("DarkSteel", float(mx), -732.0, 830.0, 16.0, 28.0, 480.0)
    # Roof parapet + dramatic overhanging Spa red & yellow motorsport fascia
    b.add_box("DarkSteel", 0.0, -60.0, 1170.0, 9040.0, 2060.0, 92.0)
    b.add_box("SpaRed", 0.0, -1094.0, 1185.0, 9020.0, 18.0, 54.0)
    b.add_box("SpaYellow", 0.0, -1094.0, 1142.0, 9020.0, 18.0, 24.0)
    # Rooftop hospitality terrace canopies & broadcast pods
    for rx in (-2800.0, 0.0, +2800.0):
        b.add_box("DarkSteel", rx, +180.0, 1290.0, 920.0, 480.0, 150.0)
    counts["SM_SpaF1PitBuilding"] = b.write(OUT / "SM_SpaF1PitBuilding.obj")

    # (D) Spa Race Control & Timing Tower (18 m x 14 m x 25 m)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, -120.0, 1960.0, 1560.0, 320.0, world_uv=True)
    # Lower podium core
    b.add_box("Concrete", 0.0, 0.0, 420.0, 1720.0, 1340.0, 840.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, -676.0, 520.0, 1460.0, 22.0, 320.0)
    # Mid control floors (Z=840..1760 cm)
    b.add_box("Cladding", 0.0, 0.0, 1300.0, 1560.0, 1220.0, 920.0, world_uv=True)
    for fz in (1080.0, 1480.0):
        b.add_box("ArchGlass", 0.0, -618.0, fz, 1440.0, 24.0, 260.0)
        b.add_box("ArchGlass", -788.0, 0.0, fz, 24.0, 1080.0, 260.0)
        b.add_box("ArchGlass", +788.0, 0.0, fz, 24.0, 1080.0, 260.0)
        b.add_box("DarkSteel", 0.0, 0.0, fz - 150.0, 1620.0, 1280.0, 32.0)
    # Top panoramic Race Director glass bridge projecting toward track
    b.add_box("DarkSteel", 0.0, -80.0, 1800.0, 1780.0, 1460.0, 64.0)
    b.add_box("ArchGlass", 0.0, -80.0, 2000.0, 1680.0, 1360.0, 340.0)
    for mx in (-840.0, -420.0, 0.0, +420.0, +840.0):
        b.add_box("DarkSteel", mx, -764.0, 2000.0, 22.0, 26.0, 360.0)
    # Signature Belgian red-yellow roof crown + broadcast antenna mast
    b.add_box("DarkSteel", 0.0, -80.0, 2210.0, 1860.0, 1540.0, 88.0)
    b.add_box("SpaRed", 0.0, -856.0, 2224.0, 1840.0, 18.0, 48.0)
    b.add_box("SpaYellow", 0.0, -856.0, 2184.0, 1840.0, 18.0, 24.0)
    b.add_cylinder_z("GalvSteel", 0.0, +180.0, 2250.0, 2760.0, 14.0, 5.0, segs=10)
    b.add_box("GalvSteel", 0.0, +180.0, 2560.0, 340.0, 12.0, 12.0)
    counts["SM_SpaRaceControlTower"] = b.write(OUT / "SM_SpaRaceControlTower.obj")

    # (E) Classic Red-Roofed Historic Belgian Spa Endurance Pit Complex (76 m x 16 m x 12.5 m)
    b = ObjBuilder()
    # Deep stepped concrete retaining foundation for the La Source -> Eau Rouge descent!
    b.add_box("Concrete", 0.0, 0.0, -280.0, 7760.0, 1720.0, 640.0, world_uv=True)
    # Heritage whitewashed/cream Belgian masonry body
    b.add_box("HeritageWall", 0.0, 0.0, 440.0, 7600.0, 1520.0, 840.0, world_uv=True)
    # 10 recessed historic Endurance pit garage bays facing -Y in OBJ (= +Y in UE)
    for i in range(10):
        gx = -3240.0 + i * 720.0
        b.add_box("DarkSteel", gx, -766.0, 210.0, 560.0, 22.0, 370.0)
        b.add_box("RubberBelt", gx, -752.0, 205.0, 510.0, 12.0, 340.0)
        # Upper heritage pit-lane windows
        b.add_box("ArchGlass", gx, -766.0, 610.0, 440.0, 20.0, 185.0)
        b.add_box("DarkSteel", gx, -778.0, 610.0, 14.0, 18.0, 195.0)
    # Balcony ledge & classic Belgian red-yellow trim along facade
    b.add_box("Concrete", 0.0, -810.0, 445.0, 7680.0, 140.0, 34.0, world_uv=True)
    b.add_box("SpaRed", 0.0, -884.0, 452.0, 7660.0, 14.0, 26.0)
    # Iconic steep-pitched Belgian terracotta/crimson gabled roof!
    b.add_pitched_slab("SpaRoofRed", 0.0, -455.0, 1020.0, 7920.0, 1020.0, 46.0, pitch_x_deg=24.0)
    b.add_pitched_slab("SpaRoofRed", 0.0, +455.0, 1020.0, 7920.0, 1020.0, 46.0, pitch_x_deg=-24.0)
    # Ridge cap & dark gable end fills
    b.add_box("DarkSteel", 0.0, 0.0, 1235.0, 7940.0, 52.0, 42.0)
    b.add_box("HeritageWall", -3760.0, 0.0, 980.0, 44.0, 1180.0, 280.0, world_uv=True)
    b.add_box("HeritageWall", +3760.0, 0.0, 980.0, 44.0, 1180.0, 280.0, world_uv=True)
    counts["SM_SpaEndurancePits"] = b.write(OUT / "SM_SpaEndurancePits.obj")

    # (F) Spa Start/Finish Overhead Gantry Truss (26 m span along Y, clear height 7.8 m)
    b = ObjBuilder()
    # Twin structural steel tower legs outside left & right Armco barriers (Y = +/-1340 cm)
    for py in (-1340.0, +1340.0):
        b.add_box("Concrete", 0.0, py, -100.0, 190.0, 190.0, 240.0, world_uv=True)
        for dx in (-52.0, +52.0):
            for dy in (-44.0, +44.0):
                b.add_box("DarkSteel", dx, py + dy, 480.0, 22.0, 22.0, 980.0)
        for hz in (220.0, 440.0, 660.0, 880.0):
            b.add_box("GalvSteel", 0.0, py, hz, 122.0, 104.0, 16.0)
    # Main overhead steel box bridge (Z = 780..980 cm)
    b.add_box("DarkSteel", 0.0, 0.0, 880.0, 164.0, 2820.0, 200.0)
    b.add_box("GalvSteel", 0.0, 0.0, 986.0, 174.0, 2840.0, 18.0)
    # Front (-X, facing grid cars) and Rear (+X) "SPA-FRANCORCHAMPS" Belgian red-yellow banners
    b.add_quad(
        "GantryBanner",
        (-84.0, +1240.0, 792.0), (-84.0, -1240.0, 792.0),
        (-84.0, -1240.0, 968.0), (-84.0, +1240.0, 968.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
    b.add_quad(
        "GantryBanner",
        (+84.0, -1240.0, 792.0), (+84.0, +1240.0, 792.0),
        (+84.0, +1240.0, 968.0), (+84.0, -1240.0, 968.0),
        (0, 0), (1, 0), (1, 1), (0, 1),
    )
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
