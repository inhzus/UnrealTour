"""Generate P1.2 FIA Silverstone trackside micro-furniture & P1.3 3D hedgerow meshes + textures.

Run via:
    mise exec -- python Tools/Track/BuildSilverstoneFurniture.py

Outputs crisp OBJ meshes (cm units, UE Z-up compatible) and 512/1024/2048 PNG textures
into Saved/SilverstoneFurniture/ for ImportSilverstoneFurniture.py.
"""

from pathlib import Path
import math
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "Saved" / "SilverstoneFurniture"
OUT.mkdir(parents=True, exist_ok=True)


def get_font(size: int):
    for fp in [
        "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/arialbd.ttf",
        "C:/Windows/Fonts/bahnschrift.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
    ]:
        if Path(fp).exists():
            return ImageFont.truetype(fp, size)
    return ImageFont.load_default()


class ObjBuilder:
    """Minimal multi-material OBJ mesh builder (cm, right-handed Z-up; UE imports cleanly)."""

    def __init__(self):
        self.verts = []
        self.uvs = []
        self.norms = []
        self.groups = {}  # mat_name -> list of ((v,t,n), (v,t,n), (v,t,n))

    def _add_tri(self, mat, p0, p1, p2, uv0, uv1, uv2, n0=None, n1=None, n2=None):
        e1 = np.subtract(p1, p0)
        e2 = np.subtract(p2, p0)
        fn = np.cross(e1, e2)
        ln = float(np.linalg.norm(fn))
        if ln < 1e-8:
            return
        fn = fn / ln
        if n0 is None:
            n0 = n1 = n2 = fn
        v0 = len(self.verts) + 1
        self.verts.extend([p0, p1, p2])
        t0 = len(self.uvs) + 1
        self.uvs.extend([uv0, uv1, uv2])
        no = len(self.norms) + 1
        self.norms.extend([n0, n1, n2])
        self.groups.setdefault(mat, []).append(
            ((v0, t0, no), (v0 + 1, t0 + 1, no + 1), (v0 + 2, t0 + 2, no + 2))
        )

    def add_quad(self, mat, p0, p1, p2, p3, uv0=(0, 0), uv1=(1, 0), uv2=(1, 1), uv3=(0, 1)):
        self._add_tri(mat, p0, p1, p2, uv0, uv1, uv2)
        self._add_tri(mat, p0, p2, p3, uv0, uv2, uv3)

    def add_beveled_board(self, edge_mat, face_mat, cx, cy, cz, sx, sy, sz, bevel=0.9):
        """Track 3.1 Wave 3: Beveled knockable FIA brake-distance board strictly preserving outer bounds (sx, sy, sz)."""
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

    def add_box(self, mat, cx, cy, cz, sx, sy, sz, front_mat=None, back_mat=None, top_mat=None):
        """Axis-aligned box centered at (cx, cy, cz) with full extents (sx, sy, sz).
        -X is front face (facing oncoming traffic when yaw aligned with +X)."""
        x0, x1 = cx - sx * 0.5, cx + sx * 0.5
        y0, y1 = cy - sy * 0.5, cy + sy * 0.5
        z0, z1 = cz - sz * 0.5, cz + sz * 0.5
        fm = front_mat or mat
        bm = back_mat or mat
        tm = top_mat or mat
        # -X front face (normal -X)
        self.add_quad(fm, (x0, y1, z0), (x0, y0, z0), (x0, y0, z1), (x0, y1, z1),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        # +X back face (normal +X)
        self.add_quad(bm, (x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1),
                      (0, 0), (1, 0), (1, 1), (0, 1))
        # -Y left face
        self.add_quad(mat, (x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1))
        # +Y right face
        self.add_quad(mat, (x1, y1, z0), (x0, y1, z0), (x0, y1, z1), (x1, y1, z1))
        # +Z top face
        self.add_quad(tm, (x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1))
        # -Z bottom face
        self.add_quad(mat, (x0, y1, z0), (x1, y1, z0), (x1, y0, z0), (x0, y0, z0))

    def add_cylinder_z(self, mat, cx, cy, z0, z1, radius, segs=12):
        for i in range(segs):
            a0 = 2.0 * math.pi * i / segs
            a1 = 2.0 * math.pi * (i + 1) / segs
            p0 = (cx + radius * math.cos(a0), cy + radius * math.sin(a0), z0)
            p1 = (cx + radius * math.cos(a1), cy + radius * math.sin(a1), z0)
            p2 = (cx + radius * math.cos(a1), cy + radius * math.sin(a1), z1)
            p3 = (cx + radius * math.cos(a0), cy + radius * math.sin(a0), z1)
            u0, u1 = i / segs, (i + 1) / segs
            self.add_quad(mat, p0, p1, p2, p3, (u0, 0), (u1, 0), (u1, 1), (u0, 1))

    def add_disc_x(self, mat, x, cy, cz, radius, segs=20, facing_neg_x=True):
        """Circular disc in YZ plane at x with full [0..1] planar UVs."""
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

    def add_ellipsoid_cluster(self, mat, cx, cy, cz, rx, ry, rz, rings=5, segs=9, rng=None):
        """Organic displaced foliage mound with upward-biased normals for lush 3D hedgerows."""
        pts = []
        for r in range(rings + 1):
            phi = -math.pi * 0.42 + (math.pi * 0.92) * (r / rings)
            row = []
            for s in range(segs):
                th = 2.0 * math.pi * s / segs
                jitter = 1.0 + (rng.uniform(-0.18, 0.22) if rng is not None else 0.0)
                x = cx + rx * math.cos(phi) * math.cos(th) * jitter
                y = cy + ry * math.cos(phi) * math.sin(th) * jitter
                z = max(0.0, cz + rz * math.sin(phi) * jitter)
                # Upward-biased smooth canopy normal
                nx = math.cos(phi) * math.cos(th) * 0.62
                ny = math.cos(phi) * math.sin(th) * 0.62
                nz = max(0.35, math.sin(phi) + 0.55)
                ln = math.sqrt(nx * nx + ny * ny + nz * nz)
                n = (nx / ln, ny / ln, nz / ln)
                u = (s / segs) * 2.0
                v = r / rings
                row.append(((x, y, z), (u, v), n))
            pts.append(row)
        for r in range(rings):
            for s in range(segs):
                sn = (s + 1) % segs
                p00, uv00, n00 = pts[r][s]
                p01, uv01, n01 = pts[r][sn]
                p11, uv11, n11 = pts[r + 1][sn]
                p10, uv10, n10 = pts[r + 1][s]
                self._add_tri(mat, p00, p01, p11, uv00, uv01, uv11, n00, n01, n11)
                self._add_tri(mat, p00, p11, p10, uv00, uv11, uv10, n00, n11, n10)

    def write(self, path: Path):
        lines = [f"# Generated by BuildSilverstoneFurniture.py -> {path.name}\n"]
        for v in self.verts:
            lines.append(f"v {v[0]:.3f} {v[1]:.3f} {v[2]:.3f}\n")
        for t in self.uvs:
            lines.append(f"vt {t[0]:.5f} {t[1]:.5f}\n")
        for n in self.norms:
            lines.append(f"vn {n[0]:.5f} {n[1]:.5f} {n[2]:.5f}\n")
        for mat, tris in self.groups.items():
            lines.append(f"usemtl {mat}\n")
            for a, b, c in tris:
                lines.append(f"f {a[0]}/{a[1]}/{a[2]} {b[0]}/{b[1]}/{b[2]} {c[0]}/{c[1]}/{c[2]}\n")
        path.write_text("".join(lines), encoding="utf-8")


# ==============================================================================
# 1. Textures (Brake Boards, Pit Speed 80, Marshal LED, Pit Monitors, BigScreen)
# ==============================================================================
def build_brake_board_textures():
    for dist, bars in [(150, 3), (100, 2), (50, 1)]:
        w, h = 1024, 512
        img = Image.new("RGB", (w, h), (232, 234, 230))
        d = ImageDraw.Draw(img)
        # Outer thin dark border
        d.rectangle([10, 10, w - 10, h - 10], outline=(24, 26, 28), width=14)
        # FIA red top strip
        d.rectangle([24, 24, w - 24, 72], fill=(182, 26, 22))
        # Subtle diagonal countdown bars on left side
        for b in range(bars):
            bx = 58 + b * 66
            d.polygon([(bx, 456), (bx + 42, 456), (bx + 92, 110), (bx + 50, 110)], fill=(20, 22, 26))
        # Large bold distance number (account for Pillow textbbox ascent offset bbox[1])
        font = get_font(315)
        txt = str(dist)
        bbox = d.textbbox((0, 0), txt, font=font)
        tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
        tx = int(w * 0.62 - tw * 0.5) - bbox[0]
        ty = int(h * 0.57 - th * 0.5) - bbox[1]
        d.text((tx, ty), txt, fill=(16, 18, 22), font=font)
        # Subtle weathering speckles
        arr = np.asarray(img, dtype=np.float32)
        rng = np.random.default_rng(dist)
        noise = rng.normal(0.0, 4.5, arr.shape)
        # Slight dirt along bottom rim
        y_grad = np.linspace(0.0, 1.0, h)[:, None, None]
        dirt = np.clip((y_grad - 0.80) / 0.20, 0.0, 1.0) * 34.0
        arr = np.clip(arr + noise - dirt, 0, 255).astype(np.uint8)
        Image.fromarray(arr).save(OUT / f"T_BrakeBoard_{dist}.png")


def build_pit_speed_texture():
    s = 512
    img = Image.new("RGB", (s, s), (235, 236, 232))
    d = ImageDraw.Draw(img)
    d.ellipse([18, 18, s - 18, s - 18], fill=(192, 24, 22))
    d.ellipse([78, 78, s - 78, s - 78], fill=(236, 238, 234))
    f_big = get_font(220)
    f_sub = get_font(44)
    tb = d.textbbox((0, 0), "80", font=f_big)
    d.text(((s - (tb[2] - tb[0])) // 2, 108), "80", fill=(18, 20, 24), font=f_big)
    sb = d.textbbox((0, 0), "KM/H", font=f_sub)
    d.text(((s - (sb[2] - sb[0])) // 2, 336), "KM/H", fill=(36, 38, 42), font=f_sub)
    img.save(OUT / "T_PitSpeed_80.png")


def build_marshal_led_texture():
    s = 512
    img = Image.new("RGB", (s, s), (10, 14, 12))
    d = ImageDraw.Draw(img)
    # Discrete FIA EM Motorsport LED dot-matrix (24x18 green diodes for TRACK CLEAR)
    cols, rows = 22, 18
    for r in range(rows):
        for c in range(cols):
            cx = int(28 + (c + 0.5) * (s - 56) / cols)
            cy = int(34 + (r + 0.5) * (s - 68) / rows)
            # Subtle chevron arrow in brighter emerald inside green field
            is_border = r in (0, rows - 1) or c in (0, cols - 1)
            col = (24, 225, 88) if not is_border else (14, 165, 62)
            d.ellipse([cx - 6, cy - 6, cx + 6, cy + 6], fill=col)
    img.save(OUT / "T_MarshalLED_Green.png")


def build_pit_monitors_texture():
    w, h = 1024, 512
    img = Image.new("RGB", (w, h), (12, 16, 24))
    d = ImageDraw.Draw(img)
    f_hdr = get_font(28)
    f_row = get_font(22)
    # Two telemetry panes side-by-side
    for px in (0, 512):
        d.rectangle([px + 12, 12, px + 500, h - 12], fill=(16, 22, 32), outline=(44, 62, 86), width=3)
        d.rectangle([px + 12, 12, px + 500, 58], fill=(158, 22, 24))
        d.text((px + 26, 20), "SILVERSTONE LIVE TIMING" if px == 0 else "TELEMETRY / SECTOR TRACE", fill=(240, 244, 248), font=f_hdr)
    # Left pane: timing rows
    drivers = [
        ("01", "SU7", "1:27.412", (180, 62, 220)),
        ("02", "GT3", "1:27.688", (42, 204, 96)),
        ("03", "VER", "1:27.904", (42, 204, 96)),
        ("04", "NOR", "1:28.115", (220, 185, 42)),
        ("05", "HAM", "1:28.290", (42, 204, 96)),
        ("06", "LEC", "1:28.412", (220, 185, 42)),
        ("07", "PIA", "1:28.550", (42, 204, 96)),
        ("08", "RUS", "1:28.690", (220, 185, 42)),
    ]
    for i, (pos, code, lap, scol) in enumerate(drivers):
        y = 76 + i * 50
        d.rectangle([24, y, 488, y + 40], fill=(22, 30, 42))
        d.text((34, y + 7), f"{pos}  {code}", fill=(235, 240, 246), font=f_row)
        d.text((220, y + 7), lap, fill=(210, 225, 240), font=f_row)
        d.rectangle([385, y + 10, 472, y + 30], fill=scol)
    # Right pane: speed/throttle/brake traces
    for ch, col, ybase, amp, freq in [
        ("SPEED", (65, 195, 255), 145, 58, 0.025),
        ("THROTTLE", (52, 215, 105), 295, 46, 0.032),
        ("BRAKE", (235, 68, 56), 420, 38, 0.041),
    ]:
        d.text((536, ybase - 62), ch, fill=col, font=f_row)
        pts = [(536 + x, int(ybase + amp * math.sin(x * freq + ybase * 0.01) * math.cos(x * 0.011))) for x in range(0, 444, 6)]
        d.line(pts, fill=col, width=4)
    img.save(OUT / "T_PitWallMonitors.png")


def build_bigscreen_texture():
    w, h = 2048, 1024
    img = Image.new("RGB", (w, h), (10, 15, 24))
    d = ImageDraw.Draw(img)
    f_title = get_font(64)
    f_sub = get_font(36)
    f_row = get_font(34)
    f_sm = get_font(28)

    # Top broadcast header banner
    d.rectangle([0, 0, w, 128], fill=(16, 24, 38))
    d.rectangle([0, 120, w, 134], fill=(198, 28, 28))
    # Silverstone red dynamic bars
    d.polygon([(36, 104), (96, 104), (132, 24), (72, 24)], fill=(208, 32, 28))
    d.polygon([(114, 104), (154, 104), (190, 24), (150, 24)], fill=(230, 234, 240))
    d.text((220, 28), "SILVERSTONE GP", fill=(244, 246, 250), font=f_title)
    d.text((920, 44), "BRITISH GRAND PRIX  |  5.891 KM  |  LIVE TIMING", fill=(180, 198, 222), font=f_sub)

    # Left panel: Live Race Leaderboard
    d.rectangle([42, 168, 960, 978], fill=(14, 21, 33), outline=(42, 58, 82), width=4)
    d.rectangle([42, 168, 960, 226], fill=(24, 35, 54))
    d.text((68, 180), "POS   DRIVER       BEST LAP        S1     S2     S3", fill=(190, 206, 228), font=f_sm)
    board = [
        (" 1", "SU7 ULTRA", "1:27.412", (184, 58, 226), (44, 204, 96), (184, 58, 226)),
        (" 2", "HURACAN GT3", "1:27.688", (44, 204, 96), (184, 58, 226), (44, 204, 96)),
        (" 3", "NORRIS", "1:27.940", (44, 204, 96), (44, 204, 96), (222, 186, 44)),
        (" 4", "HAMILTON", "1:28.105", (222, 186, 44), (44, 204, 96), (44, 204, 96)),
        (" 5", "VERSTAPPEN", "1:28.224", (44, 204, 96), (222, 186, 44), (44, 204, 96)),
        (" 6", "LECLERC", "1:28.390", (222, 186, 44), (44, 204, 96), (222, 186, 44)),
        (" 7", "PIASTRI", "1:28.512", (44, 204, 96), (222, 186, 44), (44, 204, 96)),
        (" 8", "RUSSELL", "1:28.645", (222, 186, 44), (222, 186, 44), (44, 204, 96)),
        (" 9", "SAINZ", "1:28.780", (44, 204, 96), (222, 186, 44), (222, 186, 44)),
        ("10", "ALONSO", "1:28.910", (222, 186, 44), (222, 186, 44), (44, 204, 96)),
    ]
    for i, (p, drv, lap, s1, s2, s3) in enumerate(board):
        y = 240 + i * 72
        bg = (20, 29, 44) if i % 2 == 0 else (16, 24, 37)
        d.rectangle([58, y, 944, y + 60], fill=bg)
        d.rectangle([58, y, 120, y + 60], fill=(194, 30, 28) if i == 0 else (34, 48, 72))
        d.text((70, y + 10), p, fill=(246, 248, 252), font=f_row)
        d.text((142, y + 10), drv, fill=(238, 242, 248), font=f_row)
        d.text((442, y + 10), lap, fill=(195, 228, 255), font=f_row)
        for k, sc in enumerate((s1, s2, s3)):
            bx = 684 + k * 82
            d.rectangle([bx, y + 16, bx + 64, y + 44], fill=sc)

    # Right panel: Actual Silverstone GP Circuit Map from Silverstone.inl!
    d.rectangle([1004, 168, 2006, 978], fill=(14, 21, 33), outline=(42, 58, 82), width=4)
    d.text((1040, 192), "CIRCUIT TRACK MAP — 18 CORNERS", fill=(190, 206, 228), font=f_sub)
    pts = []
    with open(ROOT / "Source" / "UnrealTour" / "Track" / "Silverstone.inl") as f:
        for line in f:
            s = line.strip()
            if not s or s.startswith("//"):
                continue
            vals = [float(x) for x in s.strip("{},").split(",") if x.strip()]
            if len(vals) >= 2:
                pts.append((vals[0], vals[1]))
    arr = np.array(pts[::6])
    mn, mx = arr.min(0), arr.max(0)
    span = max(mx[0] - mn[0], mx[1] - mn[1])
    scale = 760.0 / span
    cx0, cy0 = 1505.0, 595.0
    mid = (mn + mx) * 0.5
    mpts = [(cx0 + (x - mid[0]) * scale, cy0 + (y - mid[1]) * scale) for x, y in arr]
    mpts.append(mpts[0])
    # Draw outer dark border then 3 coloured FIA sectors
    d.line(mpts, fill=(40, 56, 78), width=24)
    n = len(mpts)
    d.line(mpts[: n // 3 + 1], fill=(235, 58, 52), width=12)
    d.line(mpts[n // 3 : 2 * n // 3 + 1], fill=(60, 178, 245), width=12)
    d.line(mpts[2 * n // 3 :], fill=(242, 202, 52), width=12)
    # Start/finish tick & sector badges
    sf = mpts[0]
    d.ellipse([sf[0] - 14, sf[1] - 14, sf[0] + 14, sf[1] + 14], fill=(255, 255, 255), outline=(220, 30, 30), width=4)
    d.text((1040, 916), "S1 ABBEY-LOOP     S2 COPSE-BECKETTS     S3 STOWE-CLUB", fill=(168, 188, 212), font=f_sm)

    # Subtle LED scanline grid so the display looks like a real giant outdoor LED wall
    px_arr = np.asarray(img, dtype=np.float32)
    px_arr[::4, :, :] *= 0.86
    px_arr[:, ::4, :] *= 0.90
    Image.fromarray(np.clip(px_arr, 0, 255).astype(np.uint8)).save(OUT / "T_Silverstone_BigScreen.png")


# ==============================================================================
# 2. 3D Furniture & Hedgerow OBJ Meshes (cm, pivot at ground Z=0)
# ==============================================================================
def build_brake_boards():
    for dist in (150, 100, 50):
        b = ObjBuilder()
        # Dual slim breakaway steel legs (Z=0..85 cm)
        b.add_box("GalvSteel", 0.0, -44.0, 42.5, 4.5, 4.5, 85.0)
        b.add_box("GalvSteel", 0.0, +44.0, 42.5, 4.5, 4.5, 85.0)
        # Foot plates
        b.add_box("GalvSteel", 0.0, -44.0, 1.5, 24.0, 10.0, 3.0)
        b.add_box("GalvSteel", 0.0, +44.0, 1.5, 24.0, 10.0, 3.0)
        # Main FIA foam/correx board (124 cm wide x 72 cm tall x 6 cm thick, centered at Z=118 cm — exact outer bounds!)
        b.add_beveled_board("BoardEdge", f"BoardFace_{dist}", 0.0, 0.0, 118.0, 6.0, 124.0, 72.0, bevel=0.9)
        b.write(OUT / f"SM_BrakeBoard_{dist}.obj")


def build_tyre_conveyor_belt():
    b = ObjBuilder()
    # Wave 2A: Thick ribbed scuffed rubber conveyor belt facing + visible 3D nested rubber tyre stacks!
    # Front conveyor belt (200 cm along X, 94 cm tall, 8 cm thick in Y, sitting at Y = 0)
    b.add_box("RubberBelt", 0.0, 0.0, 47.0, 200.0, 8.0, 94.0)
    # Top, mid & bottom thickened horizontal conveyor belt ribs
    b.add_box("RubberBelt", 0.0, 0.0, 88.0, 200.0, 10.5, 10.0)
    b.add_box("RubberBelt", 0.0, 0.0, 47.0, 200.0, 9.6, 8.0)
    b.add_box("RubberBelt", 0.0, 0.0, 6.0, 200.0, 10.5, 10.0)
    # Desaturated FIA red/white corner visibility tape strip along upper lip
    b.add_box("RedAccent", -50.0, 0.0, 90.0, 96.0, 11.2, 6.5)
    b.add_box("WhiteAccent", +50.0, 0.0, 90.0, 96.0, 11.2, 6.5)
    # 3 vertical galvanized steel clamp straps & bolt plates
    for sx in (-72.0, 0.0, 72.0):
        b.add_box("GalvSteel", sx, 0.0, 47.0, 5.5, 11.8, 88.0)
    # 3D nested cylindrical rubber tyre stacks visible behind & slightly crowning above the conveyor belt
    # (3 stacks across 200 cm, 3 tyres tall each, plus rear staggered row for unmistakable 3D depth!)
    for tx in (-66.0, 0.0, +66.0):
        for tz0, tz1 in ((0.0, 31.0), (32.0, 63.0), (64.0, 97.0)):
            b.add_cylinder_z("RubberBelt", tx, +34.0, tz0, tz1, 31.5, segs=12)
        # Recessed dark inner rim hub visible on top tyre
        b.add_cylinder_z("DrainSump", tx, +34.0, 95.5, 97.6, 17.5, segs=10)
    for tx in (-33.0, +33.0):
        for tz0, tz1 in ((0.0, 31.0), (32.0, 63.0), (64.0, 95.0)):
            b.add_cylinder_z("RubberBelt", tx, +82.0, tz0, tz1, 31.0, segs=10)
    b.write(OUT / "SM_TyreConveyorBelt.obj")


def build_marshal_led_panel():
    b = ObjBuilder()
    # Base plate & vertical galvanized pole (230 cm tall)
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 32.0, 32.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 205.0, 5.0, segs=10)
    # Matte black hooded weatherproof LED cabinet (Z=195..268 cm, facing -X)
    b.add_box("DarkSteel", 0.0, 0.0, 232.0, 18.0, 96.0, 74.0, front_mat="MarshalLED")
    # Sun hood extending -14 cm forward
    b.add_box("DarkSteel", -14.0, 0.0, 268.0, 16.0, 98.0, 3.5)
    b.add_box("DarkSteel", -14.0, -48.0, 232.0, 16.0, 3.5, 74.0)
    b.add_box("DarkSteel", -14.0, +48.0, 232.0, 16.0, 3.5, 74.0)
    b.write(OUT / "SM_MarshalLEDPanel.obj")


def build_pit_wall_stand():
    b = ObjBuilder()
    # Multi-team Silverstone F1/GT Pit Wall telemetry stand (520 cm X along pit wall, 165 cm Y deep, 248 cm tall)
    # Base plinth & raised floor deck
    b.add_box("DarkSteel", 0.0, 0.0, 10.0, 520.0, 165.0, 20.0)
    # Rear upright pillars (Y = +74 cm, pit-lane side) & front knee wall (Y = -74 cm, track side)
    for sx in (-248.0, -82.0, +82.0, +248.0):
        b.add_box("DarkSteel", sx, +72.0, 128.0, 10.0, 10.0, 236.0)
        b.add_box("DarkSteel", sx, -70.0, 62.0, 9.0, 9.0, 104.0)
    # Front team livery fascia panel (track-facing side Y = -76 cm)
    b.add_box("DarkSteel", 0.0, -76.0, 62.0, 512.0, 6.0, 96.0)
    b.add_box("RedAccent", 0.0, -79.5, 96.0, 506.0, 2.5, 16.0)
    b.add_box("WhiteAccent", 0.0, -79.5, 74.0, 506.0, 2.5, 10.0)
    # Telemetry desk console & 4 dual-monitor glowing displays
    b.add_box("DarkSteel", 0.0, -42.0, 106.0, 504.0, 58.0, 6.0)
    for mx in (-185.0, -62.0, +62.0, +185.0):
        # Monitor frame facing +Y (engineers) + subtle telemetry display face
        b.add_box("DarkSteel", mx, -58.0, 134.0, 96.0, 8.0, 44.0)
        b.add_quad("PitMonitor",
                   (mx - 45.0, -53.5, 114.0), (mx + 45.0, -53.5, 114.0),
                   (mx + 45.0, -53.5, 154.0), (mx - 45.0, -53.5, 154.0),
                   (0, 0), (1, 0), (1, 1), (0, 1))
        # Engineer bucket seat
        b.add_box("RubberBelt", mx, +24.0, 66.0, 46.0, 46.0, 10.0)
        b.add_box("RubberBelt", mx, +46.0, 104.0, 44.0, 10.0, 74.0)
        b.add_cylinder_z("GalvSteel", mx, +24.0, 20.0, 62.0, 4.5, segs=8)
    # Aerodynamic carbon canopy roof (Z=242..254 cm) with red trim strip
    b.add_box("DarkSteel", 0.0, -4.0, 246.0, 536.0, 188.0, 12.0)
    b.add_box("RedAccent", 0.0, -98.5, 246.0, 532.0, 3.0, 8.0)
    b.write(OUT / "SM_PitWallStand.obj")


def build_pit_speed_sign():
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 2.0, 28.0, 28.0, 4.0)
    b.add_cylinder_z("GalvSteel", 0.0, 0.0, 4.0, 238.0, 4.5, segs=10)
    # Backplate + circular sign disc (diameter 82 cm, centered at Z=248 cm, facing -X)
    b.add_box("GalvSteel", 2.0, 0.0, 248.0, 3.5, 56.0, 56.0)
    b.add_disc_x("PitSpeed80", -2.5, 0.0, 248.0, 41.0, segs=24, facing_neg_x=True)
    b.add_disc_x("GalvSteel", 3.8, 0.0, 248.0, 41.0, segs=24, facing_neg_x=False)
    b.write(OUT / "SM_PitSpeedSign_80.obj")


def build_start_light_pod():
    b = ObjBuilder()
    # FIA 5-pod start light horizontal bar (440 cm wide along Y, mounted at Z=0 local -> hangs downward)
    b.add_box("DarkSteel", 0.0, 0.0, 24.0, 28.0, 440.0, 16.0)
    # 5 dual-lens hooded start light pods (facing -X toward grid cars)
    for i in range(5):
        py = (i - 2) * 86.0
        b.add_box("DarkSteel", -4.0, py, -18.0, 26.0, 46.0, 74.0)
        # Two circular red start lenses + hoods per pod
        for lz in (-36.0, +2.0):
            b.add_disc_x("StartLightRed", -18.0, py, lz, 14.5, segs=18, facing_neg_x=True)
            # Top sun hood
            b.add_box("DarkSteel", -26.0, py, lz + 15.5, 18.0, 32.0, 3.0)
    b.write(OUT / "SM_StartLightPod.obj")


def build_armco_post_reflector():
    b = ObjBuilder()
    # Galvanized steel Armco I-beam H-post (110 cm tall)
    b.add_box("GalvSteel", 0.0, 0.0, 55.0, 3.2, 11.0, 110.0)
    b.add_box("GalvSteel", -5.2, 0.0, 55.0, 2.2, 11.5, 110.0)
    b.add_box("GalvSteel", +5.2, 0.0, 55.0, 2.2, 11.5, 110.0)
    # Top FIA reflector bracket with red (-X) and white (+X) retro-reflector tabs
    b.add_box("DarkSteel", 0.0, 0.0, 114.0, 6.0, 12.0, 14.0)
    b.add_box("RedReflector", -3.8, 0.0, 115.0, 1.8, 9.5, 10.5)
    b.add_box("WhiteReflector", +3.8, 0.0, 115.0, 1.8, 9.5, 10.5)
    b.write(OUT / "SM_ArmcoPostReflector.obj")


def build_drainage_grate():
    b = ObjBuilder()
    # Flush cast-iron slotted FIA kerb-reveal drainage grate (96 cm X along track, 18 cm Y across, 1.0 cm tall)
    # Fits dead-flush inside the black 18 cm kerb reveal channel without overhanging the red/white kerb lip.
    b.add_box("DrainSump", 0.0, 0.0, 0.25, 92.0, 15.0, 0.5)
    b.add_box("DarkSteel", 0.0, -8.2, 0.50, 96.0, 1.6, 1.0)
    b.add_box("DarkSteel", 0.0, +8.2, 0.50, 96.0, 1.6, 1.0)
    b.add_box("DarkSteel", -47.0, 0.0, 0.50, 2.0, 18.0, 1.0)
    b.add_box("DarkSteel", +47.0, 0.0, 0.50, 2.0, 18.0, 1.0)
    for i in range(11):
        sx = -40.0 + i * 8.0
        b.add_box("DarkSteel", sx, 0.0, 0.60, 3.2, 15.2, 0.9)
    b.write(OUT / "SM_DrainageGrate.obj")


def build_hedgerow_strip():
    b = ObjBuilder()
    rng = np.random.default_rng(2026)
    # Sculpted 3D British hawthorn/blackthorn countryside hedgerow strip (~820 cm long x 240 cm wide x 195 cm tall)
    # Overlapping organic dome clusters so it reads dense and natural from aerial & elevated angles.
    clusters = [
        (-310, -25, 65, 135, 115, 95),
        (-195, +30, 82, 150, 125, 115),
        ( -70, -18, 92, 165, 130, 128),
        ( +65, +22, 86, 155, 125, 118),
        (+195, -24, 78, 145, 120, 108),
        (+315, +18, 62, 130, 110, 90),
    ]
    for cx, cy, cz, rx, ry, rz in clusters:
        b.add_ellipsoid_cluster("HedgerowLeaf", cx, cy, cz, rx, ry, rz, rings=4, segs=8, rng=rng)
    b.write(OUT / "SM_HedgerowStrip.obj")


def build_sponsor_boards():
    """Wave 2A: 6 FIA-style non-trademarked trackside Armco sponsor boards (600 cm x 102 cm).
    Each board maps cleanly to 1 of 6 horizontal strips in T_PBR_SponsorBoardAtlas (UV.y).
    Double-sided board face with perimeter galvanized steel frame & mounting posts so boards
    work seamlessly on BOTH left & right Armco barriers across Silverstone, Spa & Suzuka!
    """
    strips = [
        ("SM_SponsorBoard_UnrealTour", 0),
        ("SM_SponsorBoard_GPSeries", 1),
        ("SM_SponsorBoard_Chrono", 2),
        ("SM_SponsorBoard_Silverstone", 3),
        ("SM_SponsorBoard_Spa", 4),
        ("SM_SponsorBoard_Suzuka", 5),
    ]
    n_strips = 6.0
    for mesh_name, idx in strips:
        b = ObjBuilder()
        # Note: PIL image top (row 0) corresponds to OBJ V=1.0 (UE flips V on import!)
        v_top = 1.0 - (idx + 0.012) / n_strips
        v_bot = 1.0 - (idx + 0.988) / n_strips
        # Perimeter galvanized steel trim frame (Z = 6..108 cm above base, X = -300..+300 cm)
        b.add_box("GalvSteel", 0.0, 0.0, 107.0, 600.0, 8.0, 4.0)
        b.add_box("GalvSteel", 0.0, 0.0, 7.0, 600.0, 8.0, 4.0)
        b.add_box("GalvSteel", -298.0, 0.0, 57.0, 4.0, 8.0, 102.0)
        b.add_box("GalvSteel", +298.0, 0.0, 57.0, 4.0, 8.0, 102.0)
        # Galvanized steel mounting posts anchoring board cleanly to barrier/ground
        for px in (-240.0, 0.0, +240.0):
            b.add_box("GalvSteel", px, 0.0, 46.0, 5.0, 6.0, 112.0)
        # Solid core backing
        b.add_box("DarkSteel", 0.0, 0.0, 57.0, 594.0, 4.5, 96.0)
        # Front (-Y in OBJ -> +Y in UE) & Rear (+Y in OBJ -> -Y in UE) sponsor faces
        b.add_quad(
            "SponsorFace",
            (-296.0, -3.2, 9.0), (+296.0, -3.2, 9.0),
            (+296.0, -3.2, 105.0), (-296.0, -3.2, 105.0),
            (0.0, v_bot), (1.0, v_bot), (1.0, v_top), (0.0, v_top),
        )
        b.add_quad(
            "SponsorFace",
            (+296.0, +3.2, 9.0), (-296.0, +3.2, 9.0),
            (-296.0, +3.2, 105.0), (+296.0, +3.2, 105.0),
            (0.0, v_bot), (1.0, v_bot), (1.0, v_top), (0.0, v_top),
        )
        b.write(OUT / f"{mesh_name}.obj")

    # Track 3.1 Wave 1: Dedicated Monza GP sponsor board (SM_SponsorBoard_Monza + T_SponsorBoard_Monza.png)
    # without disturbing the 6-strip UV layout of T_PBR_SponsorBoardAtlas!
    img = Image.new("RGB", (1024, 192), (24, 28, 36))
    dr = ImageDraw.Draw(img)
    dr.rectangle([0, 0, 341, 20], fill=(22, 134, 50))
    dr.rectangle([341, 0, 682, 20], fill=(235, 235, 230))
    dr.rectangle([682, 0, 1024, 20], fill=(196, 26, 24))
    dr.rectangle([0, 174, 1024, 192], fill=(196, 26, 24))
    font = get_font(62)
    txt = "MONZA GP   \u00B7   TEMPLE OF SPEED"
    bb = dr.textbbox((0, 0), txt, font=font)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    dr.text(((1024 - tw) * 0.5 - bb[0], 24 + (146 - th) * 0.5 - bb[1]), txt, fill=(242, 242, 238), font=font)
    img.save(OUT / "T_SponsorBoard_Monza.png")

    bm = ObjBuilder()
    bm.add_box("GalvSteel", 0.0, 0.0, 107.0, 600.0, 8.0, 4.0)
    bm.add_box("GalvSteel", 0.0, 0.0, 7.0, 600.0, 8.0, 4.0)
    bm.add_box("GalvSteel", -298.0, 0.0, 57.0, 4.0, 8.0, 102.0)
    bm.add_box("GalvSteel", +298.0, 0.0, 57.0, 4.0, 8.0, 102.0)
    for px in (-240.0, 0.0, +240.0):
        bm.add_box("GalvSteel", px, 0.0, 46.0, 5.0, 6.0, 112.0)
    bm.add_box("DarkSteel", 0.0, 0.0, 57.0, 594.0, 4.5, 96.0)
    bm.add_quad(
        "SponsorMonzaFace",
        (-296.0, -3.2, 9.0), (+296.0, -3.2, 9.0),
        (+296.0, -3.2, 105.0), (-296.0, -3.2, 105.0),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    )
    bm.add_quad(
        "SponsorMonzaFace",
        (+296.0, +3.2, 9.0), (-296.0, +3.2, 9.0),
        (-296.0, +3.2, 105.0), (+296.0, +3.2, 105.0),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    )
    bm.write(OUT / "SM_SponsorBoard_Monza.obj")


def main():
    build_brake_board_textures()
    build_pit_speed_texture()
    build_marshal_led_texture()
    build_pit_monitors_texture()
    build_bigscreen_texture()

    build_brake_boards()
    build_tyre_conveyor_belt()
    build_marshal_led_panel()
    build_pit_wall_stand()
    build_pit_speed_sign()
    build_start_light_pod()
    build_armco_post_reflector()
    build_drainage_grate()
    build_hedgerow_strip()
    build_sponsor_boards()
    print(f"Generated all P1.2/Wave2A furniture, sponsor boards & hedgerow meshes & textures in {OUT}")


if __name__ == "__main__":
    main()
