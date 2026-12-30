"""Generate Autodromo Nazionale Monza textures & 3D landmark/furniture/bridge/proxy OBJ meshes:
  - Knockable FIA Brake Distance Marker Boards: 200 / 150 / 100 / 50 m + T1 Escape Chicane Bollard
  - Closed Solid Nanite Historic Sopraelevata Banked Oval Bridge (SM_MonzaOvalBridge:
      >= 90 cm deck/parapet thickness, 680 cm soffit clearance, concrete piers clear of walls)
  - Historic Parallel Oval Banking Remnant (SM_MonzaOvalBanking)
  - Iconic Monza Architectural Landmarks:
      * FIA Pit Building & Paddock Complex (SM_MonzaPitBuilding)
      * Monza Race Control & Timing Tower (SM_MonzaRaceControlTower)
      * Tribuna Centrale Main Grandstand (SM_MonzaMainGrandstand)
      * Ascari / Parabolica / Rettifilo Grandstand (SM_MonzaBankGrandstand)
      * Overhead FIA Start/Finish Gantry Bridge (SM_MonzaStartGantry)
  - Trackside Motorsport Furniture (BigScreen, MarshalHut, MarshalLEDPanel, PitWallStand,
      PitSpeedSign_80, ArmcoPostReflector, DrainageGrate, TyreConveyorBelt)
  - Low-Poly Opaque Canopy Reflection Proxy (SM_MonzaCanopyReflProxy, ~180 tris)

Run via:
    mise exec -- python Tools/Track/Monza/BuildMonzaAssets.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
if str(ROOT / "Tools" / "Track") not in sys.path:
    sys.path.insert(0, str(ROOT / "Tools" / "Track"))
from Kit.ArchMeshBuilder import (
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    HANDRAIL_HEIGHT_CM,
    HANDRAIL_RADIUS_CM,
    SEAT_PITCH_CM,
    ArchMeshBuilder,
)

OUT = ROOT / "Saved" / "MonzaAssets"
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
    """Multi-material OBJ builder (cm units, Z-up)."""

    def __init__(self):
        self.verts: list[tuple[float, float, float]] = []
        self.uvs: list[tuple[float, float]] = []
        self.norms: list[tuple[float, float, float]] = []
        self.groups: dict[str, list[tuple[tuple[int, int, int], tuple[int, int, int], tuple[int, int, int]]]] = {}

    def _add_tri(self, mat, p0, p1, p2, uv0, uv1, uv2):
        e1 = (p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2])
        e2 = (p2[0] - p0[0], p2[1] - p0[1], p2[2] - p0[2])
        fx = e1[1] * e2[2] - e1[2] * e2[1]
        fy = e1[2] * e2[0] - e1[0] * e2[2]
        fz = e1[0] * e2[1] - e1[1] * e2[0]
        ln = math.sqrt(fx * fx + fy * fy + fz * fz)
        if ln < 1e-8:
            return
        fn = (fx / ln, fy / ln, fz / ln)
        v0 = len(self.verts) + 1
        self.verts.extend((p0, p1, p2))
        t0 = len(self.uvs) + 1
        self.uvs.extend((uv0, uv1, uv2))
        no = len(self.norms) + 1
        self.norms.extend((fn, fn, fn))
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

    def save(self, filename: str) -> int:
        path = OUT / filename
        tri_count = sum(len(f) for f in self.groups.values())
        with path.open("w", encoding="utf-8", newline="\n") as f:
            f.write(f"# {filename} ({tri_count} tris)\n")
            for x, y, z in self.verts:
                f.write(f"v {x:.3f} {y:.3f} {z:.3f}\n")
            for u, v in self.uvs:
                f.write(f"vt {u:.5f} {v:.5f}\n")
            for nx, ny, nz in self.norms:
                f.write(f"vn {nx:.5f} {ny:.5f} {nz:.5f}\n")
            for mat, faces in self.groups.items():
                f.write(f"usemtl {mat}\n")
                for a, b, c in faces:
                    f.write(f"f {a[0]}/{a[1]}/{a[2]} {b[0]}/{b[1]}/{b[2]} {c[0]}/{c[1]}/{c[2]}\n")
        return tri_count


# ---------------------------------------------------------------------------
# 1. Signage & Graphic Textures (compact 512x256..1024x512, NOT counted in 2K PBR)
# ---------------------------------------------------------------------------
def build_textures() -> None:
    # FIA Monza 200 / 150 / 100 / 50 m Brake Boards (crisp high-contrast with Italian Tricolore bar)
    for dist in (200, 150, 100, 50):
        img = Image.new("RGB", (512, 384), (222, 220, 214))
        dr = ImageDraw.Draw(img)
        dr.rectangle([10, 10, 502, 374], outline=(24, 26, 30), width=10)
        # Subtle Italian Tricolore top accent strip
        dr.rectangle([20, 20, 180, 48], fill=(22, 128, 48))
        dr.rectangle([180, 20, 332, 48], fill=(235, 234, 228))
        dr.rectangle([332, 20, 492, 48], fill=(195, 24, 24))
        font = get_font(200)
        txt = str(dist)
        bb = dr.textbbox((0, 0), txt, font=font)
        tw, th = bb[2] - bb[0], bb[3] - bb[1]
        dr.text(((512 - tw) * 0.5 - bb[0], 68 + (286 - th) * 0.5 - bb[1]), txt, fill=(16, 18, 22), font=font)
        img.save(OUT / f"T_Monza_BrakeBoard_{dist}.png")

    # T1/T2 Escape-Road Polystyrene Bollard Graphic
    img = Image.new("RGB", (256, 256), (226, 174, 24))
    dr = ImageDraw.Draw(img)
    dr.rectangle([8, 8, 248, 248], outline=(20, 22, 26), width=8)
    dr.polygon([(52, 128), (132, 56), (132, 98), (204, 98), (204, 158), (132, 158), (132, 200)], fill=(236, 236, 232))
    img.save(OUT / "T_Monza_ChicaneBollard.png")

    # Pit Speed 80 sign
    img = Image.new("RGB", (256, 256), (228, 228, 224))
    dr = ImageDraw.Draw(img)
    dr.ellipse([12, 12, 244, 244], fill=(228, 228, 224), outline=(196, 22, 22), width=26)
    f80 = get_font(118)
    bb = dr.textbbox((0, 0), "80", font=f80)
    dr.text(((256 - (bb[2] - bb[0])) * 0.5 - bb[0], (256 - (bb[3] - bb[1])) * 0.5 - bb[1]), "80", fill=(18, 20, 24), font=f80)
    img.save(OUT / "T_Monza_PitSpeed_80.png")

    # Marshal LED Panel (Green)
    img = Image.new("RGB", (256, 256), (10, 14, 12))
    dr = ImageDraw.Draw(img)
    for y in range(28, 228, 22):
        for x in range(28, 228, 22):
            dr.ellipse([x, y, x + 12, y + 12], fill=(28, 230, 88))
    img.save(OUT / "T_Monza_MarshalLED_Green.png")

    # Pit Wall Monitors
    img = Image.new("RGB", (512, 256), (16, 20, 28))
    dr = ImageDraw.Draw(img)
    for i in range(4):
        x0 = 16 + i * 124
        dr.rectangle([x0, 24, x0 + 112, 232], fill=(22, 32, 46), outline=(88, 96, 110), width=4)
        dr.rectangle([x0 + 10, 38, x0 + 102, 62], fill=(195, 28, 28))
        for r in range(6):
            dr.rectangle([x0 + 12, 74 + r * 24, x0 + 98, 88 + r * 24], fill=(48, 175, 110) if r % 2 == 0 else (180, 185, 195))
    img.save(OUT / "T_Monza_PitWallMonitors.png")

    # Start Gantry Banner ("AUTODROMO NAZIONALE MONZA")
    # Track 1.1 Wave 1 FIX: SM_MonzaStartGantry beam face is 2600 cm x 200 cm (exact 13:1 aspect!).
    # Compose at exact 13:1 aspect (2048 x 158) then resample smoothly to power-of-two 2048 x 256 so UE
    # generates crisp full mipmaps while screen display restores 1:1 unstretched proportions (was 3.25x stretched!).
    cw, ch = 2048, 158
    canvas = Image.new("RGB", (cw, ch), (18, 24, 34))
    dr = ImageDraw.Draw(canvas)
    # Italian Tricolore top accent ribbon (Verde · Bianco · Rosso) + crisp bottom gold/white trim
    dr.rectangle([0, 0, cw, 16], fill=(22, 134, 50))
    dr.rectangle([0, 16, cw, 31], fill=(235, 235, 230))
    dr.rectangle([0, 31, cw, 47], fill=(196, 26, 24))
    dr.rectangle([0, ch - 8, cw, ch], fill=(210, 214, 220))
    # Subtle motorsport diagonal end-chevrons matching FIA Grade 1 gantry framing
    for sx in (36, cw - 156):
        dr.polygon([(sx, ch - 18), (sx + 24, ch - 18), (sx + 48, 56), (sx + 24, 56)], fill=(22, 134, 50))
        dr.polygon([(sx + 34, ch - 18), (sx + 58, ch - 18), (sx + 82, 56), (sx + 58, 56)], fill=(235, 235, 230))
        dr.polygon([(sx + 68, ch - 18), (sx + 92, ch - 18), (sx + 116, 56), (sx + 92, 56)], fill=(196, 26, 24))
    f_g = get_font(68)
    txt = "AUTODROMO NAZIONALE MONZA   \u00B7   FIA GRADE 1"
    bb = dr.textbbox((0, 0), txt, font=f_g)
    tw, th = bb[2] - bb[0], bb[3] - bb[1]
    dr.text(((cw - tw) * 0.5 - bb[0], 48 + (ch - 56 - th) * 0.5 - bb[1]), txt, fill=(242, 244, 246), font=f_g)
    img = canvas.resize((2048, 256), Image.Resampling.LANCZOS)
    img.save(OUT / "T_Monza_GantryBanner.png")

    # Pit Building Fascia Banner ("TEMPLE OF SPEED · MONZA GP")
    img = Image.new("RGB", (1024, 192), (24, 28, 36))
    dr = ImageDraw.Draw(img)
    dr.rectangle([0, 0, 341, 22], fill=(22, 134, 50))
    dr.rectangle([341, 0, 682, 22], fill=(235, 235, 230))
    dr.rectangle([682, 0, 1024, 22], fill=(196, 26, 24))
    f_p = get_font(58)
    txt = "MONZA GP  \u00B7  TEMPLE OF SPEED"
    bb = dr.textbbox((0, 0), txt, font=f_p)
    dr.text(((1024 - (bb[2] - bb[0])) * 0.5 - bb[0], 68), txt, fill=(235, 235, 232), font=f_p)
    img.save(OUT / "T_Monza_PitBanner.png")

    # BigScreen & Timing Tower
    img = Image.new("RGB", (1024, 512), (14, 18, 26))
    dr = ImageDraw.Draw(img)
    dr.rectangle([0, 0, 1024, 18], fill=(22, 134, 50))
    dr.rectangle([0, 18, 1024, 34], fill=(235, 235, 230))
    dr.rectangle([0, 34, 1024, 52], fill=(196, 26, 24))
    f_b = get_font(76)
    dr.text((70, 90), "MONZA GRAND PRIX", fill=(242, 244, 248), font=f_b)
    f_s = get_font(44)
    dr.text((70, 195), "5.793 KM   \u00B7   11 TURNS   \u00B7   LOMBARDY", fill=(195, 210, 225), font=f_s)
    dr.text((70, 275), "LIVE TELEMETRY  \u00B7  UNREALTOUR GP", fill=(235, 72, 62), font=f_s)
    img.save(OUT / "T_Monza_BigScreen.png")

    img = Image.new("RGB", (256, 1024), (16, 18, 22))
    dr = ImageDraw.Draw(img)
    dr.rectangle([0, 0, 256, 36], fill=(22, 134, 50))
    dr.rectangle([0, 36, 256, 70], fill=(235, 235, 230))
    dr.rectangle([0, 70, 256, 106], fill=(196, 26, 24))
    f_t = get_font(42)
    for idx in range(1, 13):
        yy = 126 + (idx - 1) * 72
        dr.rectangle([16, yy, 240, yy + 56], fill=(26, 30, 38))
        dr.text((28, yy + 6), f"{idx:02d}  GT3", fill=(235, 235, 230) if idx > 1 else (245, 200, 48), font=f_t)
    img.save(OUT / "T_Monza_TimingTower.png")


# ---------------------------------------------------------------------------
# 2. Knockable Brake Boards (200/150/100/50 m) & T1 Escape Chicane Bollard
# ---------------------------------------------------------------------------
def build_brake_boards() -> None:
    for dist in (200, 150, 100, 50):
        b = ArchMeshBuilder(f"SM_MonzaBrakeBoard_{dist}")
        # Track 3.1 Wave 3: Beveled knockable FIA distance board (exact outer bounds 12 x 150 x 108 cm, 3.8 kg preserved!)
        b.add_beveled_box("BoardEdge", 0.0, 0.0, 62.0, 11.4, 150.0, 108.0, 1.4)
        b.add_quad(
            f"BoardFace_{dist}",
            (-6.0, +73.5, 9.5), (-6.0, -73.5, 9.5), (-6.0, -73.5, 114.5), (-6.0, +73.5, 114.5),
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            (-1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (-1.0, 0.0, 0.0),
        )
        b.add_quad(
            f"BoardFace_{dist}",
            (+6.0, -73.5, 9.5), (+6.0, +73.5, 9.5), (+6.0, +73.5, 114.5), (+6.0, -73.5, 114.5),
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
            (+1.0, 0.0, 0.0), (+1.0, 0.0, 0.0), (+1.0, 0.0, 0.0), (+1.0, 0.0, 0.0),
        )
        b.add_beveled_box("DarkSteel", 0.0, -56.0, 6.0, 22.0, 14.0, 12.0, 0.8)
        b.add_beveled_box("DarkSteel", 0.0, +56.0, 6.0, 22.0, 14.0, 12.0, 0.8)
        b.save_obj(OUT / f"SM_MonzaBrakeBoard_{dist}.obj")

    # T1 escape-road polystyrene chicane bollard (110 cm tall x 42 cm wide, lightweight 3.8 kg knockable)
    b = ObjBuilder()
    b.add_box("BoardEdge", 0.0, 0.0, 56.0, 22.0, 42.0, 104.0, front_x_mat="BollardFace", back_x_mat="BollardFace")
    b.add_box("RubberBelt", 0.0, 0.0, 4.0, 34.0, 50.0, 8.0)
    b.save("SM_MonzaChicaneBollard.obj")


# ---------------------------------------------------------------------------
# 3. Track 1.0 Wave 2 — 1955 Sopraelevata Historic Banked Overpass Overhaul
#    (SM_MonzaOvalBridge & SM_MonzaOvalBanking via TrackArchKit ArchMeshBuilder)
#    - Closed solid deck >= 95 cm thick (spec >= 60 cm), soffit Z = 680 cm (>= 650 cm)
#    - Solid beveled parapets >= 76 cm thick (zero Lumen light leak!)
#    - Large-bank-angle sculpted concrete parabolic arch ribs & tapered haunch corbels
#    - Banked longitudinal concrete deck stringers under 11-deg / 24-deg pitched deck
#    - Twin 1955 reinforced-concrete pier bents (X=+/-1680, +/-3250 -> clear of walls!)
#      with laminated elastomeric bearings & rainwater downspouts
#    - Double-tier galvanized steel safety railings along both viaduct parapets!
# ---------------------------------------------------------------------------
def build_sopraelevata_bridge() -> None:
    b = ArchMeshBuilder("SM_MonzaOvalBridge")
    span_x = 7600.0        # 76 m viaduct length crossing obliquely over Serraglio
    width_y = 2200.0       # 22 m historic banked oval concrete deck width
    soffit_z = 680.0       # 6.80 m clear soffit height above Serraglio tarmac
    deck_thick = 95.0      # 0.95 m closed solid reinforced concrete box girder (>= 0.60 m!)
    deck_top = soffit_z + deck_thick

    # 1. Closed solid beveled reinforced concrete box-girder core (76 m x 22 m x 0.95 m)
    b.add_beveled_box("HistoricConcrete", 0.0, 0.0, soffit_z + deck_thick * 0.5, span_x, width_y, deck_thick, BEVEL_CONCRETE_CM)

    # 2. Authentic 11-deg banked historic Sopraelevata concrete oval deck slab + longitudinal banked stringers
    b.add_beveled_box("OvalDeck", 0.0, 0.0, deck_top + 72.0, span_x - 24.0, width_y - 130.0, 74.0, BEVEL_CONCRETE_CM, pitch_x_deg=11.0)
    for sy_beam in (-860.0, -430.0, 0.0, +430.0, +860.0):
        dz_bank = sy_beam * math.tan(math.radians(11.0))
        b.add_beveled_box("HistoricConcrete", 0.0, sy_beam, deck_top + 18.0 + max(0.0, dz_bank * 0.45), span_x - 40.0, 54.0, 68.0 + max(0.0, dz_bank * 0.42), BEVEL_CONCRETE_CM)

    # 3. Sculpted 1955 tapered cantilever haunch corbels (变截面牛腿) & parabolic concrete arch ribs every 4.0 m!
    for rx in range(-3400, 3401, 400):
        # Tapered underside corbel ribs projecting cleanly on the high (+Y) and low (-Y) overhang sides
        b.add_beveled_box("HistoricConcrete", float(rx), 0.0, soffit_z + 10.0, 52.0, width_y + 38.0, 42.0, BEVEL_CONCRETE_CM)
        # Outer tapered haunch brackets flanking both viaduct faces (high-bank side taller!)
        b.add_beveled_box("HistoricConcrete", float(rx), +width_y * 0.5 - 24.0, deck_top + 145.0, 48.0, 92.0, 290.0, BEVEL_CONCRETE_CM, pitch_x_deg=-10.0)
        b.add_beveled_box("HistoricConcrete", float(rx), -width_y * 0.5 + 24.0, deck_top + 52.0, 48.0, 82.0, 145.0, BEVEL_CONCRETE_CM, pitch_x_deg=+8.0)

    # 4. Solid closed beveled concrete viaduct parapets (>= 76 cm thick -> zero light leak!)
    #    + Double-tier galvanized tubular steel safety railings (双层镀锌栏杆)!
    for sy in (-1.0, +1.0):
        py = sy * (width_y * 0.5 - 38.0)
        extra_z = 210.0 if sy > 0 else 0.0
        parapet_h = 185.0 + extra_z * 0.55
        parapet_top = deck_top + parapet_h
        b.add_beveled_box("HistoricConcrete", 0.0, py, deck_top + parapet_h * 0.5, span_x, 76.0, parapet_h, BEVEL_CONCRETE_CM)
        # Chamfered precast coping cap along parapet crest
        b.add_beveled_box("Concrete", 0.0, py, parapet_top + 10.0, span_x + 12.0, 88.0, 22.0, BEVEL_CONCRETE_CM)
        # Double-tier galvanized steel tubular safety rails + stanchion posts every 2.4 m!
        r_low = parapet_top + 54.0
        r_high = parapet_top + 106.0
        b.add_tube("GalvSteel", (-span_x * 0.495, py, r_low), (+span_x * 0.495, py, r_low), 4.2, segs=8)
        b.add_tube("GalvSteel", (-span_x * 0.495, py, r_high), (+span_x * 0.495, py, r_high), 5.0, segs=8)
        n_posts = int(span_x // 240.0) + 1
        for pi in range(n_posts):
            px = -span_x * 0.49 + (span_x * 0.98) * pi / float(max(1, n_posts - 1))
            b.add_tube("GalvSteel", (px, py, parapet_top + 14.0), (px, py, r_high + 4.0), 3.6, segs=6)
        # Chamfered fascia cornice & shadow drip groove along bridge underside edges
        b.add_beveled_box("Concrete", 0.0, sy * (width_y * 0.5 - 8.0), soffit_z + 18.0, span_x, 38.0, 48.0, BEVEL_CONCRETE_CM)

    # 5. Authentic 1955 Monza twin reinforced-concrete pier bents (X = +/-1680, +/-3250 cm -> strictly clear of +/-1020 cm Serraglio walls!)
    #    Includes elastomeric neoprene bearing pads, parabolic concrete arch haunches & vertical rainwater downspouts!
    for px in (-3250.0, -1680.0, +1680.0, +3250.0):
        # Pier cap beam directly under deck soffit (strictly at pier stations, clear of roadway!)
        b.add_beveled_box("HistoricConcrete", px, 0.0, soffit_z - 52.0, 178.0, width_y - 70.0, 84.0, BEVEL_CONCRETE_CM)
        # 4 heavy chamfered columns embedded -180 cm into parkland ground + elastomeric bearings
        for py in (-820.0, -280.0, +280.0, +820.0):
            # Laminated neoprene elastomeric bearing pad between pier cap and girder soffit
            b.add_beveled_box("RubberBelt", px, py, soffit_z - 6.0, 118.0, 108.0, 16.0, 1.2)
            # Tapered upper haunch capital
            b.add_beveled_box("HistoricConcrete", px, py, soffit_z - 122.0, 164.0, 164.0, 62.0, BEVEL_CONCRETE_CM)
            # Chamfered concrete column shaft
            b.add_beveled_box("HistoricConcrete", px, py, (soffit_z - 150.0 - 180.0) * 0.5, 132.0, 132.0, soffit_z + 30.0, BEVEL_CONCRETE_CM * 1.4)
            # Beveled footing plinth collar
            b.add_beveled_box("Concrete", px, py, -36.0, 198.0, 198.0, 120.0, BEVEL_CONCRETE_CM)
        # Curved arch-spandrel concrete cross-brace tie beams between columns (signature 1955 Monza profile!)
        b.add_beveled_box("Concrete", px, 0.0, 275.0, 96.0, width_y - 250.0, 82.0, BEVEL_CONCRETE_CM)
        for ay in (-550.0, 0.0, +550.0):
            b.add_beveled_box("HistoricConcrete", px, ay - 145.0, soffit_z - 135.0, 108.0, 145.0, 92.0, BEVEL_CONCRETE_CM, pitch_x_deg=+32.0)
            b.add_beveled_box("HistoricConcrete", px, ay + 145.0, soffit_z - 135.0, 108.0, 145.0, 92.0, BEVEL_CONCRETE_CM, pitch_x_deg=-32.0)
        # Vertical galvanized rainwater downspout running down outer pier column
        b.add_tube("GalvSteel", (px + 74.0, +820.0, -40.0), (px + 74.0, +820.0, soffit_z + 10.0), 8.0, segs=8)

    # 6. Concrete end abutment embankments seamlessly anchoring viaduct into forest terrain
    for sx in (-1.0, +1.0):
        b.add_beveled_box("HistoricConcrete", sx * (span_x * 0.5 + 140.0), 0.0, (deck_top - 180.0) * 0.5, 320.0, width_y + 120.0, deck_top + 180.0, BEVEL_CONCRETE_CM)

    rep = b.save_obj(OUT / "SM_MonzaOvalBridge.obj")
    print(f"  SM_MonzaOvalBridge.obj ({rep.triangle_count} tris, TrackArchKit 1955 Sopraelevata, soffit=680 cm, deck=95 cm)")

    # Track 3.1 Wave 3: Historic Parallel Banking Remnant east of Main Straight
    # Upgraded to a smoothly curved longitudinal parabolic sweep (R = 280 m sweeping along X,
    # 11 deg lower apron curving smoothly to 33 deg upper crest, pure visual NoCollision!).
    r = ArchMeshBuilder("SM_MonzaOvalBanking")
    segs_b = 10
    segs_x = 18
    r_arc = 28000.0  # 280 m longitudinal curve radius (historic Sopraelevata Curva Sud / Nord curvature)
    half_theta = 4500.0 / r_arc

    def bank_cross_section():
        pts = []
        for i in range(segs_b + 1):
            t = i / float(segs_b)
            by = -920.0 + t * 1840.0
            bz = 140.0 + 790.0 * (t ** 1.48)
            pts.append((by, bz))
        for i in range(segs_b, -1, -1):
            by, bz = pts[i]
            pts.append((by, bz - 78.0))
        return pts

    prof = bank_cross_section()
    n_prof = len(prof)
    rings = []
    for ix in range(segs_x + 1):
        u = ix / float(segs_x)
        th = -half_theta + 2.0 * half_theta * u
        cx = r_arc * math.sin(th)
        cy = r_arc * (1.0 - math.cos(th))  # Gentle +Y outward curve at ends (+362 cm at x=+/-45 m)
        nx, ny = -math.sin(th), math.cos(th)  # Local cross-section +Y radial direction
        ring = []
        for (by, bz) in prof:
            ring.append((cx + nx * by, cy + ny * by, bz))
        rings.append(ring)

    for ix in range(segs_x):
        u0 = ix * (9000.0 / segs_x) / 300.0
        u1 = (ix + 1) * (9000.0 / segs_x) / 300.0
        for ip in range(n_prof):
            ipn = (ip + 1) % n_prof
            v0 = ip / float(n_prof) * 6.0
            v1 = (ip + 1) / float(n_prof) * 6.0
            r.add_quad(
                "OvalDeck",
                rings[ix][ip], rings[ix + 1][ip], rings[ix + 1][ipn], rings[ix][ipn],
                (u0, v0), (u1, v0), (u1, v1), (u0, v1),
            )
    # Close longitudinal start/end caps
    for end_ring, flip in ((rings[0], True), (rings[-1], False)):
        for i in range(segs_b):
            p0, p1 = end_ring[i], end_ring[i + 1]
            p2, p3 = end_ring[2 * segs_b + 1 - (i + 1)], end_ring[2 * segs_b + 1 - i]
            if flip:
                r.add_quad("HistoricConcrete", p0, p3, p2, p1, (0, 0), (1, 0), (1, 1), (0, 1))
            else:
                r.add_quad("HistoricConcrete", p0, p1, p2, p3, (0, 0), (1, 0), (1, 1), (0, 1))

    # Curved upper historic concrete parapet wall + double-tier galvanized safety railing + pier bents!
    for ix in range(segs_x):
        th0 = -half_theta + 2.0 * half_theta * (ix / float(segs_x))
        th1 = -half_theta + 2.0 * half_theta * ((ix + 1) / float(segs_x))
        th_m = 0.5 * (th0 + th1)
        p0x = r_arc * math.sin(th0) - math.sin(th0) * 900.0
        p0y = r_arc * (1.0 - math.cos(th0)) + math.cos(th0) * 900.0
        p1x = r_arc * math.sin(th1) - math.sin(th1) * 900.0
        p1y = r_arc * (1.0 - math.cos(th1)) + math.cos(th1) * 900.0
        seg_len = math.hypot(p1x - p0x, p1y - p0y) + 18.0
        r.add_beveled_box("HistoricConcrete", 0.5 * (p0x + p1x), 0.5 * (p0y + p1y), 995.0,
                          seg_len, 78.0, 185.0, BEVEL_CONCRETE_CM, yaw_z_deg=math.degrees(th_m))
        r.add_tube("GalvSteel", (p0x, p0y, 1138.0), (p1x, p1y, 1138.0), 4.2, segs=8)
        r.add_tube("GalvSteel", (p0x, p0y, 1190.0), (p1x, p1y, 1190.0), 5.0, segs=8)
        if ix % 2 == 0:
            r.add_tube("GalvSteel", (p0x, p0y, 1088.0), (p0x, p0y, 1194.0), 3.6, segs=6)
            cx0 = r_arc * math.sin(th0)
            cy0 = r_arc * (1.0 - math.cos(th0))
            nx0, ny0 = -math.sin(th0), math.cos(th0)
            r.add_beveled_box("HistoricConcrete", cx0 + nx0 * 640.0, cy0 + ny0 * 640.0, 320.0,
                              118.0, 118.0, 1020.0, BEVEL_CONCRETE_CM, yaw_z_deg=math.degrees(th0))
            r.add_beveled_box("HistoricConcrete", cx0 + nx0 * 40.0, cy0 + ny0 * 40.0, 150.0,
                              118.0, 118.0, 620.0, BEVEL_CONCRETE_CM, yaw_z_deg=math.degrees(th0))
            r.add_beveled_box("Concrete", cx0 + nx0 * 340.0, cy0 + ny0 * 340.0, 210.0,
                              76.0, 720.0, 68.0, BEVEL_CONCRETE_CM, yaw_z_deg=math.degrees(th0))
    r.save_obj(OUT / "SM_MonzaOvalBanking.obj")


# ---------------------------------------------------------------------------
# 4. Track 1.0 Wave 2 — Monza Landmarks (Open Pit Garages, Parallax Glass,
#    Individual-Seat Grandstands with Space-Frame Roof Trusses & Hazard Stairs!)
# ---------------------------------------------------------------------------
def build_landmarks() -> None:
    # A. Monza FIA Pit Building & Paddock Complex (145 m module, x2 along Main Straight -> 290 m!)
    #    True 6.0 m deep OPEN pit garage bays (front faces -Y in OBJ = +Y in UE!)
    b = ArchMeshBuilder("SM_MonzaPitBuilding")
    # Foundation plinth & recessed rear structural core (leaves 600 cm open garage depth from Y=-1100 to Y=-500!)
    b.add_beveled_box("Concrete", 0.0, +40.0, -40.0, 14560.0, 2360.0, 100.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("Concrete", 0.0, +380.0, 230.0, 14500.0, 1660.0, 460.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("Cladding", 0.0, +80.0, 660.0, 14500.0, 2180.0, 400.0, BEVEL_STEEL_CM)

    # 21 True 6.0 m Deep Open FIA Pit Garage Bays along the 145 m pit-lane facade!
    for idx in range(21):
        gx = -6600.0 + idx * 660.0
        # Beveled structural concrete garage pier on left edge + side partition walls
        b.add_beveled_box("Concrete", gx - 330.0, -1080.0, 230.0, 74.0, 110.0, 460.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("Cladding", gx - 330.0, -780.0, 230.0, 24.0, 620.0, 450.0, BEVEL_STEEL_CM)
        # Half-open ribbed dark-steel roller shutter at top of 3.9 m opening + guide rails
        b.add_beveled_box("GalvSteel", gx - 290.0, -1055.0, 195.0, 10.0, 14.0, 390.0, 1.0)
        b.add_beveled_box("GalvSteel", gx + 290.0, -1055.0, 195.0, 10.0, 14.0, 390.0, 1.0)
        b.add_beveled_box("DarkSteel", gx, -1048.0, 355.0, 572.0, 14.0, 82.0, BEVEL_TRIM_CM)
        # Illuminated cool-white LED ceiling troughs inside the open garage bay!
        for ly in (-920.0, -720.0, -560.0):
            b.add_beveled_box("CeilingLight", gx, ly, 434.0, 440.0, 28.0, 8.0, 0.6)
        # Rear tool cabinets, steel workbench & left-wall tyre rack inside open bay!
        b.add_beveled_box("MonzaRed", gx - 135.0, -510.0, 54.0, 200.0, 70.0, 102.0, BEVEL_TRIM_CM)
        b.add_beveled_box("DarkSteel", gx + 120.0, -514.0, 50.0, 210.0, 66.0, 94.0, BEVEL_TRIM_CM)
        b.add_beveled_box("DarkSteel", gx - 275.0, -760.0, 88.0, 48.0, 195.0, 168.0, BEVEL_TRIM_CM)
        # Overhead cantilever wheel-gun pit gantry boom extending toward pit box (-Y)
        if idx % 2 == 0:
            b.add_tube("DarkSteel", (gx, -1100.0, 412.0), (gx, -1410.0, 408.0), 7.5, segs=6)
            b.add_tube("MonzaRed", (gx, -1340.0, 408.0), (gx, -1340.0, 342.0), 2.4, segs=6)
    b.add_beveled_box("Concrete", +6930.0, -1080.0, 230.0, 74.0, 110.0, 460.0, BEVEL_CONCRETE_CM)

    # Mid-floor cantilevered VIP Paddock Club balcony + stainless handrail + Interior Parallax glass!
    b.add_beveled_box("Concrete", 0.0, -1180.0, 468.0, 14600.0, 340.0, 38.0, BEVEL_CONCRETE_CM)
    b.add_tube("GalvSteel", (-7260.0, -1330.0, 588.0), (+7260.0, -1330.0, 588.0), HANDRAIL_RADIUS_CM, segs=6)
    b.add_beveled_box("ArchGlass", 0.0, -1025.0, 665.0, 14200.0, 28.0, 340.0, BEVEL_TRIM_CM)
    for mx in range(-6900, 7000, 380):
        b.add_beveled_box("DarkSteel", float(mx), -1044.0, 665.0, 16.0, 32.0, 360.0, 1.0)
    # Cantilevered Italian roof canopy + TrimSheet v2 soffit/fascia/louvers + Pit Banner + Tricolore fascia
    b.add_beveled_box("WhiteSteel", 0.0, -280.0, 882.0, 14840.0, 3160.0, 64.0, BEVEL_STEEL_CM)
    b.add_trim_quad("TrimWeathered", (-7400.0, -1810.0, 846.0), (+7400.0, -1810.0, 846.0), (+7400.0, -1040.0, 846.0), (-7400.0, -1040.0, 846.0), "acoustic_soffit", 28.0)
    b.add_trim_quad("TrimWeathered", (-7410.0, -1856.0, 852.0), (+7410.0, -1856.0, 852.0), (+7410.0, -1856.0, 922.0), (-7410.0, -1856.0, 922.0), "folded_aluminum", 28.0)
    b.add_trim_quad("TrimWeathered", (-7180.0, -1036.0, 785.0), (+7180.0, -1036.0, 785.0), (+7180.0, -1036.0, 846.0), (-7180.0, -1036.0, 846.0), "deep_louver", 24.0)
    b.add_beveled_box("DarkSteel", 0.0, -1820.0, 862.0, 14640.0, 42.0, 146.0, BEVEL_TRIM_CM, face_mats={"-y": "PitBanner"})
    b.add_beveled_box("MonzaGreen", -4820.0, -1848.0, 948.0, 4820.0, 26.0, 34.0, BEVEL_TRIM_CM)
    b.add_beveled_box("WhiteSteel", 0.0, -1848.0, 948.0, 4820.0, 26.0, 34.0, BEVEL_TRIM_CM)
    b.add_beveled_box("MonzaRed", +4820.0, -1848.0, 948.0, 4820.0, 26.0, 34.0, BEVEL_TRIM_CM)
    for hx in (-5200.0, -2600.0, 0.0, +2600.0, +5200.0):
        b.add_beveled_box("Cladding", hx, +260.0, 965.0, 420.0, 260.0, 118.0, BEVEL_STEEL_CM)
    b.save_obj(OUT / "SM_MonzaPitBuilding.obj")

    # B. Monza Race Control & Iconic Timing Tower (beveled mullions + Interior Parallax glass!)
    b = ArchMeshBuilder("SM_MonzaRaceControlTower")
    b.add_beveled_box("Concrete", 0.0, +40.0, 680.0, 2220.0, 1440.0, 1360.0, BEVEL_CONCRETE_CM)
    for cx in (-1080.0, +1080.0):
        for cy in (-690.0, +690.0):
            b.add_beveled_box("Concrete", cx, cy, 700.0, 112.0, 112.0, 1400.0, BEVEL_CONCRETE_CM)
    for fz in (480.0, 880.0, 1210.0):
        b.add_beveled_box("ArchGlass", 0.0, -692.0, fz, 1980.0, 36.0, 260.0, BEVEL_TRIM_CM)
        b.add_beveled_box("Concrete", 0.0, -720.0, fz - 146.0, 2180.0, 120.0, 36.0, BEVEL_CONCRETE_CM)
    for mx in (-780.0, -390.0, 0.0, +390.0, +780.0):
        b.add_beveled_box("DarkSteel", mx, -714.0, 860.0, 18.0, 28.0, 980.0, 1.0)
    b.add_beveled_box("MonzaRed", 0.0, 0.0, 1418.0, 2380.0, 1700.0, 112.0, BEVEL_STEEL_CM)
    b.add_tube("GalvSteel", (-1140.0, -810.0, 1580.0), (+1140.0, -810.0, 1580.0), HANDRAIL_RADIUS_CM, segs=6)
    b.add_beveled_box("Cladding", 0.0, +240.0, 1532.0, 520.0, 320.0, 120.0, BEVEL_STEEL_CM)
    # Adjacent 26 m LED Timing Pylon
    b.add_beveled_box("DarkSteel", 1650.0, -200.0, 1300.0, 360.0, 360.0, 2600.0, BEVEL_STEEL_CM, face_mats={"-y": "TimingTower", "+y": "TimingTower"})
    b.save_obj(OUT / "SM_MonzaRaceControlTower.obj")

    # Helper: TrackArchKit Grandstand with Beveled Risers, Individual Molded Folding Seats,
    #         Hazard-Nosing Stair Aisles, Vomitories & Tubular Space-Frame Roof Trusses!
    def build_monza_stand(filename: str, width_cm: float, num_rows: int, bay_xs: list[tuple[float, float]],
                          aisle_xs: tuple[float, ...], roof_mat: str, fascia_mat: str, with_truss: bool) -> None:
        s = ArchMeshBuilder(filename.replace(".obj", ""))
        row_d = 122.0
        row_h = 66.0
        y_front = -420.0
        z_front = 175.0
        y_back = y_front + num_rows * row_d
        z_back = z_front + num_rows * row_h

        # Front retaining podium & rear concourse wall + side end-cheeks
        s.add_beveled_box("Concrete", 0.0, (y_front + y_back) * 0.5, 65.0, width_cm, (y_back - y_front) + 260.0, 150.0, BEVEL_CONCRETE_CM)
        s.add_beveled_box("Concrete", 0.0, y_front - 38.0, z_front * 0.5, width_cm, 84.0, z_front, BEVEL_CONCRETE_CM)
        s.add_beveled_box(fascia_mat, 0.0, y_front - 84.0, z_front - 14.0, width_cm + 10.0, 14.0, 30.0, BEVEL_TRIM_CM)
        s.add_beveled_box("Cladding", 0.0, y_back + 110.0, (z_back + 280.0) * 0.5, width_cm, 180.0, z_back + 280.0, BEVEL_STEEL_CM)
        for sx in (-width_cm * 0.5 + 46.0, +width_cm * 0.5 - 46.0):
            s.add_beveled_box("Concrete", sx, (y_front + y_back) * 0.5, z_back * 0.42, 92.0, (y_back - y_front), z_back * 0.84, BEVEL_CONCRETE_CM)

        # Front stainless safety handrail
        s.add_tube("GalvSteel", (-width_cm * 0.49, y_front - 42.0, z_front + HANDRAIL_HEIGHT_CM),
                   (+width_cm * 0.49, y_front - 42.0, z_front + HANDRAIL_HEIGHT_CM), HANDRAIL_RADIUS_CM, segs=6)

        # Tiered beveled risers + INDIVIDUAL MOLDED FOLDING SEATS + yellow-black hazard stair nosings!
        for r in range(num_rows):
            ry = y_front + r * row_d
            rz = z_front + r * row_h
            s.add_beveled_box("Concrete", 0.0, ry + row_d * 0.5, rz - 18.0, width_cm - 20.0, row_d + 4.0, 38.0, BEVEL_CONCRETE_CM * 0.7)
            seat_mat = "SeatRed" if (r % 3 != 0) else "SeatDark"
            for x0, x1 in bay_xs:
                n_seats = max(1, int((x1 - x0) // SEAT_PITCH_CM))
                for si in range(n_seats):
                    sx = x0 + (si + 0.5) * SEAT_PITCH_CM
                    # Molded backrest + folded seat pan + steel pedestal leg
                    s.add_beveled_box(seat_mat, sx, ry + row_d * 0.74, rz + 56.0, 41.0, 6.5, 40.0, BEVEL_TRIM_CM, pitch_x_deg=+9.0)
                    s.add_beveled_box(seat_mat, sx, ry + row_d * 0.52, rz + 36.0, 40.0, 34.0, 6.0, BEVEL_TRIM_CM)
                    s.add_beveled_box("DarkSteel", sx, ry + row_d * 0.62, rz + 18.0, 8.0, 12.0, 34.0, 0.8)
            for ax in aisle_xs:
                s.add_beveled_box("HazardYellow", ax, ry + 4.0, rz + 1.2, 146.0, 6.0, 2.4, 0.5)
                s.add_beveled_box("Concrete", ax, ry + row_d * 0.35, rz - row_h * 0.5 - 6.0, 152.0, 34.0, 22.0, BEVEL_TRIM_CM)

        # Vomitory entry tunnels + central stair aisle stainless handrails
        for idx_a, ax in enumerate(aisle_xs):
            s.add_tube("GalvSteel", (ax, y_front + 20.0, z_front + 96.0), (ax, y_back - 30.0, z_back + 56.0), HANDRAIL_RADIUS_CM, segs=6)
            if idx_a % 2 == 1 or len(aisle_xs) <= 3:
                vy = y_front + 2.5 * row_d
                vz = z_front + 2.0 * row_h
                s.add_beveled_box("Concrete", ax, vy + 75.0, vz + 115.0, 210.0, 150.0, 230.0, BEVEL_CONCRETE_CM)
                s.add_beveled_box("DarkSteel", ax, vy + 8.0, vz + 96.0, 142.0, 24.0, 190.0, BEVEL_TRIM_CM)

        # Sweeping cantilevered roof canopy with true 3D tubular SPACE-FRAME STEEL ROOF TRUSSES!
        roof_back_z = z_back + 440.0
        roof_front_y = y_front - 640.0
        roof_back_y = y_back + 220.0
        pitch_deg = -8.5
        roof_front_z = roof_back_z + (roof_front_y - roof_back_y) * math.tan(math.radians(pitch_deg))
        truss_step = 1100.0
        n_trusses = max(4, int(round(width_cm / truss_step)) + 1)
        for ti in range(n_trusses):
            tx = -width_cm * 0.47 + (width_cm * 0.94) * ti / float(n_trusses - 1)
            s.add_h_beam("DarkSteel", tx, y_back + 140.0, roof_back_z * 0.5, roof_back_z + 20.0, 56.0, 44.0, 2.8, 2.2, axis="z")
            if with_truss:
                s.add_space_truss(
                    "WhiteSteel",
                    (tx, roof_back_y, roof_back_z),
                    (tx, roof_front_y, roof_front_z),
                    depth_cm=128.0, bays=7, chord_r_cm=10.5, web_r_cm=5.8,
                )
        # Longitudinal steel roof purlins
        for frac in (0.16, 0.50, 0.86):
            py = roof_back_y + (roof_front_y - roof_back_y) * frac
            pz = roof_back_z + (roof_front_z - roof_back_z) * frac - 26.0
            s.add_h_beam("DarkSteel", 0.0, py, pz, width_cm, 26.0, 18.0, axis="x")
        s.add_beveled_box(
            roof_mat,
            0.0, 0.5 * (roof_front_y + roof_back_y), 0.5 * (roof_front_z + roof_back_z) + 28.0,
            width_cm + 160.0, (roof_back_y - roof_front_y) + 80.0, 52.0,
            BEVEL_STEEL_CM, pitch_x_deg=pitch_deg,
        )
        s.add_trim_quad(
            "TrimWeathered",
            (-width_cm * 0.5 - 60.0, roof_front_y, roof_front_z - 2.0),
            (+width_cm * 0.5 + 60.0, roof_front_y, roof_front_z - 2.0),
            (+width_cm * 0.5 + 60.0, roof_back_y, roof_back_z - 2.0),
            (-width_cm * 0.5 - 60.0, roof_back_y, roof_back_z - 2.0),
            "acoustic_soffit", max(8.0, width_cm / 400.0),
        )
        s.add_trim_quad(
            "TrimWeathered",
            (-width_cm * 0.5 - 70.0, roof_front_y - 42.0, roof_front_z - 36.0),
            (+width_cm * 0.5 + 70.0, roof_front_y - 42.0, roof_front_z - 36.0),
            (+width_cm * 0.5 + 70.0, roof_front_y - 42.0, roof_front_z + 72.0),
            (-width_cm * 0.5 - 70.0, roof_front_y - 42.0, roof_front_z + 72.0),
            "folded_aluminum", max(8.0, width_cm / 400.0),
        )
        s.add_beveled_box(fascia_mat, 0.0, roof_front_y - 18.0, roof_front_z + 18.0, width_cm + 160.0, 44.0, 108.0, BEVEL_TRIM_CM)
        s.save_obj(OUT / filename)

    # C. Tribuna Centrale (78 m Main Straight Covered Grandstand — individual folding seats + space-frame trusses!)
    build_monza_stand(
        "SM_MonzaMainGrandstand.obj",
        width_cm=7800.0,
        num_rows=12,
        bay_xs=[(-3760.0, -2500.0), (-2300.0, -900.0), (-700.0, +700.0), (+900.0, +2300.0), (+2500.0, +3760.0)],
        aisle_xs=(-2400.0, -800.0, +800.0, +2400.0),
        roof_mat="WhiteSteel",
        fascia_mat="MonzaRed",
        with_truss=True,
    )

    # D. Corner / Bank Grandstand (Ascari, Parabolica, Rettifilo; 52 m module — individual folding seats + space trusses!)
    build_monza_stand(
        "SM_MonzaBankGrandstand.obj",
        width_cm=5200.0,
        num_rows=9,
        bay_xs=[(-2480.0, -1300.0), (-1100.0, -100.0), (+100.0, +1100.0), (+1300.0, +2480.0)],
        aisle_xs=(-1200.0, 0.0, +1200.0),
        roof_mat="Cladding",
        fascia_mat="MonzaGreen",
        with_truss=True,
    )

    # E. Overhead FIA Start/Finish Gantry Bridge (soffit at Z=780 cm -> clear for TourStartGantryLights @ 755 cm!)
    # Track 3.0 Wave 2: Upgraded to true open-lattice tubular steel truss portal + service catwalk!
    b = ArchMeshBuilder("SM_MonzaStartGantry")
    span_y = 2600.0
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 880.0, 145.0, span_y, 192.0, BEVEL_STEEL_CM)
    # Exact [0..1] un-tiled banner quads on -X and +X faces (13:1 aspect matching T_Monza_GantryBanner)
    b.add_quad("GantryBanner", (-73.5, +span_y * 0.49, 786.0), (-73.5, -span_y * 0.49, 786.0),
               (-73.5, -span_y * 0.49, 974.0), (-73.5, +span_y * 0.49, 974.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0))
    b.add_quad("GantryBanner", (+73.5, -span_y * 0.49, 786.0), (+73.5, +span_y * 0.49, 786.0),
               (+73.5, +span_y * 0.49, 974.0), (+73.5, -span_y * 0.49, 974.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (1, 0, 0), (1, 0, 0), (1, 0, 0), (1, 0, 0))
    b.add_beveled_box("MonzaRed", 0.0, 0.0, 988.0, 162.0, span_y + 24.0, 28.0, BEVEL_TRIM_CM)
    # Upper tubular truss chords & rear service catwalk handrail
    for sx in (-74.0, +74.0):
        b.add_tube("WhiteSteel", (sx, -span_y * 0.5, 782.0), (sx, +span_y * 0.5, 782.0), 7.5, segs=8)
        b.add_tube("WhiteSteel", (sx, -span_y * 0.5, 1038.0), (sx, +span_y * 0.5, 1038.0), 6.5, segs=8)
    for by in range(-1100, 1101, 220):
        b.add_tube("GalvSteel", (+86.0, float(by), 988.0), (+86.0, float(by), 1088.0), 2.8, segs=6)
    b.add_tube("GalvSteel", (+86.0, -span_y * 0.46, 1088.0), (+86.0, +span_y * 0.46, 1088.0), 3.0, segs=6)
    # Twin open-lattice steel portal legs (4 corner tubes + X-bracing per leg)
    for sy in (-1.0, +1.0):
        ly = sy * (span_y * 0.5)
        for lx in (-62.0, +62.0):
            for ldy in (-58.0, +58.0):
                b.add_tube("WhiteSteel", (lx, ly + ldy, 10.0), (lx, ly + ldy, 1015.0), 10.5, segs=8)
        for bz in (140.0, 340.0, 540.0, 740.0):
            b.add_tube("WhiteSteel", (-62.0, ly - 58.0, bz), (+62.0, ly - 58.0, bz + 190.0), 5.0, segs=6)
            b.add_tube("WhiteSteel", (+62.0, ly + 58.0, bz), (-62.0, ly + 58.0, bz + 190.0), 5.0, segs=6)
            b.add_tube("WhiteSteel", (-62.0, ly - 58.0, bz), (-62.0, ly + 58.0, bz + 190.0), 5.0, segs=6)
            b.add_tube("WhiteSteel", (+62.0, ly - 58.0, bz), (+62.0, ly + 58.0, bz + 190.0), 5.0, segs=6)
        b.add_beveled_box("Concrete", 0.0, ly, -10.0, 220.0, 220.0, 140.0, BEVEL_CONCRETE_CM)
    b.save_obj(OUT / "SM_MonzaStartGantry.obj")


# ---------------------------------------------------------------------------
# 5. Trackside FIA Furniture & Low-Poly Opaque Canopy Reflection Proxy (~180 tris)
# ---------------------------------------------------------------------------
def build_furniture_and_proxy() -> None:
    # Track 3.0 Wave 2: Beveled ArchMeshBuilder BigScreen with twin truss pylons & exact [0..1] screen face!
    b = ArchMeshBuilder("SM_MonzaBigScreen")
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 660.0, 76.0, 1130.0, 590.0, BEVEL_STEEL_CM)
    b.add_quad("MonzaBigScreen", (-39.0, +548.0, 380.0), (-39.0, -548.0, 380.0),
               (-39.0, -548.0, 940.0), (-39.0, +548.0, 940.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0))
    b.add_beveled_box("MonzaRed", 0.0, 0.0, 965.0, 84.0, 1142.0, 26.0, BEVEL_TRIM_CM)
    for py in (-360.0, +360.0):
        b.add_h_beam("GalvSteel", 0.0, py, 195.0, 540.0, 56.0, 48.0, axis="z")
        b.add_beveled_box("Concrete", 0.0, py, -15.0, 130.0, 130.0, 110.0, BEVEL_CONCRETE_CM)
    b.add_tube("GalvSteel", (0.0, -340.0, 120.0), (0.0, +340.0, 360.0), 9.0, segs=6)
    b.add_tube("GalvSteel", (0.0, +340.0, 120.0), (0.0, -340.0, 360.0), 9.0, segs=6)
    b.save_obj(OUT / "SM_MonzaBigScreen.obj")

    # Marshal LED Panel (beveled aluminum bezel + sun hood + exact [0..1] LED matrix quad!)
    b = ArchMeshBuilder("SM_MonzaMarshalLEDPanel")
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 255.0, 22.0, 112.0, 112.0, 1.5)
    b.add_quad("MarshalLED", (-12.0, +52.0, 203.0), (-12.0, -52.0, 203.0),
               (-12.0, -52.0, 307.0), (-12.0, +52.0, 307.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0))
    b.add_beveled_box("DarkSteel", -14.0, 0.0, 312.0, 24.0, 116.0, 6.0, 0.8)
    b.add_tube("GalvSteel", (0.0, 0.0, -10.0), (0.0, 0.0, 205.0), 6.5, segs=8)
    b.save_obj(OUT / "SM_MonzaMarshalLEDPanel.obj")

    # Marshal Hut (beveled concrete base + open window canopy + corrugated fascia)
    b = ArchMeshBuilder("SM_MonzaMarshalHut")
    b.add_beveled_box("Concrete", 0.0, 0.0, 130.0, 260.0, 280.0, 260.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("DarkSteel", -132.0, 0.0, 168.0, 12.0, 185.0, 96.0, 1.2)
    b.add_beveled_box("MonzaRed", 0.0, 0.0, 272.0, 312.0, 330.0, 34.0, BEVEL_STEEL_CM)
    b.save_obj(OUT / "SM_MonzaMarshalHut.obj")

    # Pit Wall Timing Stand (beveled open-sided carbon FIA pit-wall command shelter + exact [0..1] monitors!)
    b = ArchMeshBuilder("SM_MonzaPitWallStand")
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 16.0, 162.0, 460.0, 32.0, BEVEL_STEEL_CM)
    b.add_beveled_box("DarkSteel", -68.0, 0.0, 68.0, 18.0, 452.0, 94.0, BEVEL_STEEL_CM)
    b.add_beveled_box("DarkSteel", -34.0, 0.0, 114.0, 64.0, 430.0, 10.0, 1.0)
    b.add_beveled_box("DarkSteel", -52.0, 0.0, 142.0, 14.0, 390.0, 48.0, 1.0)
    b.add_quad("PitMonitor", (-60.0, +190.0, 120.0), (-60.0, -190.0, 120.0),
               (-60.0, -190.0, 164.0), (-60.0, +190.0, 164.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0))
    b.add_quad("PitMonitor", (-44.0, -190.0, 120.0), (-44.0, +190.0, 120.0),
               (-44.0, +190.0, 164.0), (-44.0, -190.0, 164.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (1, 0, 0), (1, 0, 0), (1, 0, 0), (1, 0, 0))
    for sy in (-214.0, -72.0, +72.0, +214.0):
        b.add_tube("DarkSteel", (+64.0, sy, 28.0), (+64.0, sy, 264.0), 4.8, segs=8)
        b.add_tube("DarkSteel", (-66.0, sy, 114.0), (-66.0, sy, 258.0), 3.6, segs=6)
    b.add_beveled_box("DarkSteel", -4.0, 0.0, 268.0, 198.0, 486.0, 18.0, BEVEL_STEEL_CM)
    b.add_beveled_box("MonzaRed", -104.0, 0.0, 268.0, 12.0, 490.0, 26.0, BEVEL_TRIM_CM)
    b.save_obj(OUT / "SM_MonzaPitWallStand.obj")

    # Pit Speed Sign 80 (exact [0..1] sign face quads on both sides!)
    b = ArchMeshBuilder("SM_MonzaPitSpeedSign_80")
    b.add_beveled_box("WhiteSteel", 0.0, 0.0, 220.0, 10.0, 96.0, 96.0, 1.2)
    b.add_quad("PitSpeed80", (-6.0, +46.0, 174.0), (-6.0, -46.0, 174.0),
               (-6.0, -46.0, 266.0), (-6.0, +46.0, 266.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0), (-1, 0, 0))
    b.add_quad("PitSpeed80", (+6.0, -46.0, 174.0), (+6.0, +46.0, 174.0),
               (+6.0, +46.0, 266.0), (+6.0, -46.0, 266.0),
               (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (1, 0, 0), (1, 0, 0), (1, 0, 0), (1, 0, 0))
    b.add_tube("GalvSteel", (0.0, 0.0, -10.0), (0.0, 0.0, 178.0), 5.5, segs=8)
    b.save_obj(OUT / "SM_MonzaPitSpeedSign_80.obj")

    # Armco Post Reflector
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 52.0, 12.0, 14.0, 112.0)
    b.add_box("RedReflector", -7.0, 0.0, 88.0, 4.0, 12.0, 20.0)
    b.save("SM_MonzaArmcoPostReflector.obj")

    # Drainage Grate
    b = ObjBuilder()
    b.add_box("DrainSump", 0.0, 0.0, -2.0, 120.0, 40.0, 6.0)
    b.save("SM_MonzaDrainageGrate.obj")

    # Tyre Conveyor Belt (Track 3.1 Wave 3: beveled ribbed FIA rubber belt + steel straps + nested 3D tyre stacks!)
    b = ArchMeshBuilder("SM_MonzaTyreConveyorBelt")
    b.add_beveled_box("RubberBelt", 0.0, 0.0, 58.0, 18.0, 420.0, 112.0, 2.2)
    b.add_beveled_box("MonzaRed", -10.2, -105.0, 104.0, 2.8, 204.0, 10.0, 0.6)
    b.add_beveled_box("WhiteSteel", -10.2, +105.0, 104.0, 2.8, 204.0, 10.0, 0.6)
    for ry in (-160.0, -54.0, +54.0, +160.0):
        b.add_beveled_box("GalvSteel", -10.0, ry, 58.0, 4.0, 10.0, 106.0, 0.5)
    # 3D nested cylindrical rubber tyre stacks visibly crowning behind the 420 cm belt (+X side behind belt)
    for ty in (-165.0, -99.0, -33.0, +33.0, +99.0, +165.0):
        for tz0, tz1 in ((0.0, 35.0), (36.0, 71.0), (72.0, 114.0)):
            b.add_tube("RubberBelt", (+38.0, ty, tz0), (+38.0, ty, tz1), 31.0, segs=12)
        b.add_tube("DrainSump", (+38.0, ty, 113.0), (+38.0, ty, 115.0), 17.5, segs=10)
    b.save_obj(OUT / "SM_MonzaTyreConveyorBelt.obj")

    # Low-Poly Opaque Canopy Reflection Proxy (~192 tris, 28 m x 10 m x 13 m faceted broadleaf canopy mound)
    # Placed <= 60 times inside forest corridor canopy with bVisibleInRayTracing = true to eliminate clearcoat sky-flash popping!
    p = ObjBuilder()
    segs_x = 6
    segs_a = 8
    rx = 1400.0   # 28 m length along corridor
    ry = 520.0    # 10.4 m width
    rz = 620.0    # 12.4 m height (seated above Z = 250 cm trunk zone)
    ring_pts = []
    for ix in range(segs_x + 1):
        u = ix / float(segs_x)
        x = (u - 0.5) * 2.0 * rx
        profile = math.sin(u * math.pi) ** 0.55
        if ix == 0 or ix == segs_x:
            profile = 0.12
        ring = []
        for ia in range(segs_a):
            ang = 2.0 * math.pi * ia / float(segs_a)
            y = math.cos(ang) * ry * profile
            z = 880.0 + math.sin(ang) * rz * profile
            ring.append((x, y, z))
        ring_pts.append(ring)
    for ix in range(segs_x):
        for ia in range(segs_a):
            ia2 = (ia + 1) % segs_a
            p.add_quad("CanopyProxy", ring_pts[ix][ia], ring_pts[ix + 1][ia], ring_pts[ix + 1][ia2], ring_pts[ix][ia2])
    # Close ends
    for end_i, flip in ((0, True), (segs_x, False)):
        cx = sum(v[0] for v in ring_pts[end_i]) / segs_a
        cy = sum(v[1] for v in ring_pts[end_i]) / segs_a
        cz = sum(v[2] for v in ring_pts[end_i]) / segs_a
        for ia in range(segs_a):
            ia2 = (ia + 1) % segs_a
            if flip:
                p._add_tri("CanopyProxy", (cx, cy, cz), ring_pts[end_i][ia2], ring_pts[end_i][ia], (0, 0), (1, 0), (0, 1))
            else:
                p._add_tri("CanopyProxy", (cx, cy, cz), ring_pts[end_i][ia], ring_pts[end_i][ia2], (0, 0), (1, 0), (0, 1))
    proxy_tris = p.save("SM_MonzaCanopyReflProxy.obj")
    print(f"  SM_MonzaCanopyReflProxy.obj ({proxy_tris} tris, low-poly opaque ray-traced canopy reflection proxy)")


def main() -> None:
    print("Building Monza Wave 1 assets & signage ->", OUT, flush=True)
    build_textures()
    build_brake_boards()
    build_sopraelevata_bridge()
    build_landmarks()
    build_furniture_and_proxy()
    print("Done building all Monza assets!", flush=True)


if __name__ == "__main__":
    main()
