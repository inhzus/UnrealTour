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
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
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
    img = Image.new("RGB", (1024, 256), (18, 24, 34))
    dr = ImageDraw.Draw(img)
    dr.rectangle([0, 0, 1024, 24], fill=(22, 134, 50))
    dr.rectangle([0, 24, 1024, 46], fill=(235, 235, 230))
    dr.rectangle([0, 46, 1024, 70], fill=(196, 26, 24))
    f_g = get_font(62)
    txt = "AUTODROMO NAZIONALE MONZA"
    bb = dr.textbbox((0, 0), txt, font=f_g)
    dr.text(((1024 - (bb[2] - bb[0])) * 0.5 - bb[0], 110), txt, fill=(238, 238, 234), font=f_g)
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
        b = ObjBuilder()
        # Foam/composite FIA distance board (150 cm wide x 108 cm tall x 12 cm thick)
        b.add_box("BoardEdge", 0.0, 0.0, 62.0, 12.0, 150.0, 108.0, front_x_mat=f"BoardFace_{dist}", back_x_mat=f"BoardFace_{dist}")
        b.add_box("DarkSteel", 0.0, -56.0, 6.0, 22.0, 14.0, 12.0)
        b.add_box("DarkSteel", 0.0, +56.0, 6.0, 22.0, 14.0, 12.0)
        b.save(f"SM_MonzaBrakeBoard_{dist}.obj")

    # T1 escape-road polystyrene chicane bollard (110 cm tall x 42 cm wide, lightweight 3.8 kg knockable)
    b = ObjBuilder()
    b.add_box("BoardEdge", 0.0, 0.0, 56.0, 22.0, 42.0, 104.0, front_x_mat="BollardFace", back_x_mat="BollardFace")
    b.add_box("RubberBelt", 0.0, 0.0, 4.0, 34.0, 50.0, 8.0)
    b.save("SM_MonzaChicaneBollard.obj")


# ---------------------------------------------------------------------------
# 3. Closed Solid Nanite Historic Sopraelevata Banked Oval Bridge (SM_MonzaOvalBridge)
#    - Deck thickness >= 90 cm (spec >= 60 cm)
#    - Parapet wall thickness >= 65 cm (closed solid -> zero Lumen light leak!)
#    - Soffit at local Z = 680 cm (spec >= 650 cm)
#    - Twin massive reinforced-concrete 1955 pier bents at X = +/-1650 cm & +/-3150 cm
#      (strictly clear of +/-1020 cm Serraglio barriers + >= 380 cm pier clearance!)
# ---------------------------------------------------------------------------
def build_sopraelevata_bridge() -> None:
    b = ObjBuilder()
    span_x = 7600.0        # 76 m total viaduct length crossing obliquely over Serraglio
    width_y = 2200.0       # 22 m historic banked oval concrete deck width
    soffit_z = 680.0       # 6.80 m clear soffit height above Serraglio tarmac
    deck_thick = 95.0      # 0.95 m solid closed concrete box girder (>= 0.60 m!)
    deck_top = soffit_z + deck_thick

    # 1. Closed solid reinforced concrete box-girder deck (76 m x 22 m x 0.95 m)
    b.add_box("HistoricConcrete", 0.0, 0.0, soffit_z + deck_thick * 0.5, span_x, width_y, deck_thick, world_uv=True)

    # 2. Subtly banked historic oval concrete slab overlay on top (authentic Sopraelevata profile!)
    b.add_pitched_slab("OvalDeck", 0.0, 0.0, deck_top + 65.0, span_x - 20.0, width_y - 120.0, 72.0, pitch_x_deg=11.0)

    # 3. Solid closed concrete viaduct parapets & guard walls on both sides (65 cm thick -> zero light leak!)
    for sy in (-1.0, +1.0):
        py = sy * (width_y * 0.5 - 38.0)
        extra_z = 180.0 if sy > 0 else 0.0
        b.add_box("HistoricConcrete", 0.0, py, deck_top + 90.0 + extra_z * 0.45, span_x, 76.0, 185.0 + extra_z * 0.5, world_uv=True)
        # Top historic galvanized double-beam guardrail above parapet
        b.add_box("GalvSteel", 0.0, py, deck_top + 215.0 + extra_z * 0.65, span_x, 22.0, 26.0, world_uv=True)
        # Architectural chamfered concrete fascia ribs along bridge underside edges
        b.add_box("Concrete", 0.0, sy * (width_y * 0.5 - 12.0), soffit_z + 18.0, span_x, 32.0, 48.0, world_uv=True)

    # 4. Authentic 1955 Monza twin reinforced-concrete pier bents (strictly outside +/-1020 cm walls -> at +/-1680 cm & +/-3250 cm!)
    for px in (-3250.0, -1680.0, +1680.0, +3250.0):
        # Transverse pier cap beam directly under deck soffit (at pier stations only, NOT over roadway!)
        b.add_box("HistoricConcrete", px, 0.0, soffit_z - 42.0, 170.0, width_y - 80.0, 88.0, world_uv=True)
        # 4 heavy rectangular concrete columns embedded -180 cm into parkland ground
        for py in (-820.0, -280.0, +280.0, +820.0):
            b.add_box("HistoricConcrete", px, py, (soffit_z - 84.0 - 180.0) * 0.5, 130.0, 130.0, soffit_z + 96.0, world_uv=True)
            # Concrete footing collar
            b.add_box("Concrete", px, py, -40.0, 190.0, 190.0, 120.0, world_uv=True)
        # Classic 1955 Monza concrete cross-brace tie beam between outer & inner columns
        b.add_box("Concrete", px, 0.0, 260.0, 96.0, width_y - 260.0, 82.0, world_uv=True)

    # 5. Concrete end abutment embankments seamlessly anchoring viaduct into forest terrain
    for sx in (-1.0, +1.0):
        b.add_box("HistoricConcrete", sx * (span_x * 0.5 + 140.0), 0.0, (deck_top - 180.0) * 0.5, 320.0, width_y + 120.0, deck_top + 180.0, world_uv=True)

    tris = b.save("SM_MonzaOvalBridge.obj")
    print(f"  SM_MonzaOvalBridge.obj ({tris} tris, closed solid Nanite viaduct, soffit=680 cm, deck=95 cm)")

    # Historic Parallel Banking Remnant running east of Main Straight (pure visual heritage structure!)
    r = ObjBuilder()
    r.add_pitched_slab("OvalDeck", 0.0, 0.0, 420.0, 9000.0, 1800.0, 85.0, pitch_x_deg=24.0)
    r.add_box("HistoricConcrete", 0.0, +860.0, 820.0, 9000.0, 75.0, 175.0, world_uv=True)
    for px in range(-4000, 4001, 1000):
        r.add_box("HistoricConcrete", float(px), +520.0, 260.0, 115.0, 115.0, 860.0, world_uv=True)
        r.add_box("HistoricConcrete", float(px), -180.0, 100.0, 115.0, 115.0, 520.0, world_uv=True)
    r.save("SM_MonzaOvalBanking.obj")


# ---------------------------------------------------------------------------
# 4. Iconic Monza Landmarks (Pit Building, Race Control, Grandstands, Gantry)
# ---------------------------------------------------------------------------
def build_landmarks() -> None:
    # A. Monza FIA Pit Building & Paddock Complex (145 m module, placed x2 along pit straight -> 290 m!)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +60.0, 420.0, 14500.0, 2280.0, 840.0, world_uv=True)
    # Recessed dark garage bays & concrete pilasters standing proud on track-facing front (-Y in OBJ = +Y in UE)
    for gx in range(-6600, 6601, 660):
        b.add_box("DarkSteel", float(gx), -1100.0, 190.0, 520.0, 110.0, 360.0)
        b.add_box("Concrete", float(gx + 330), -1120.0, 420.0, 120.0, 160.0, 840.0, world_uv=True)
    # Second-floor panoramic VIP Paddock Club glazing proud of facade
    b.add_box("ArchGlass", 0.0, -1125.0, 610.0, 14100.0, 75.0, 250.0)
    # Cantilevered Italian roof canopy + Pit Banner fascia
    b.add_box("WhiteSteel", 0.0, -260.0, 880.0, 14800.0, 3100.0, 65.0, world_uv=True)
    b.add_box("DarkSteel", 0.0, -1790.0, 860.0, 14600.0, 42.0, 145.0, front_y_mat="PitBanner")
    # Italian Tricolore roof trim band
    b.add_box("MonzaGreen", -4800.0, -1815.0, 945.0, 4800.0, 28.0, 34.0)
    b.add_box("WhiteSteel", 0.0, -1815.0, 945.0, 4800.0, 28.0, 34.0)
    b.add_box("MonzaRed", +4800.0, -1815.0, 945.0, 4800.0, 28.0, 34.0)
    b.save("SM_MonzaPitBuilding.obj")

    # B. Monza Race Control & Iconic Timing Tower
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +40.0, 680.0, 2200.0, 1420.0, 1360.0, world_uv=True)
    b.add_box("ArchGlass", 0.0, -700.0, 880.0, 1980.0, 75.0, 540.0)
    b.add_box("MonzaRed", 0.0, 0.0, 1410.0, 2360.0, 1680.0, 110.0, world_uv=True)
    # Adjacent 26 m LED Timing Pylon
    b.add_box("DarkSteel", 1650.0, -200.0, 1300.0, 360.0, 360.0, 2600.0, front_y_mat="TimingTower", back_y_mat="TimingTower")
    b.save("SM_MonzaRaceControlTower.obj")

    # C. Tribuna Centrale (Main Straight Covered Grandstand, 78 m module; open stepped seating facing -Y!)
    b = ObjBuilder()
    # Low front concrete base podium + rear concourse wall behind the top tier (never swallows seats!)
    b.add_box("Concrete", 0.0, +380.0, 75.0, 7800.0, 1820.0, 150.0, world_uv=True)
    b.add_box("Concrete", 0.0, +1260.0, 560.0, 7800.0, 280.0, 1120.0, world_uv=True)
    # Side concrete end-cheeks tapering under the seating bowl
    for sx in (-3860.0, +3860.0):
        b.add_box("Concrete", sx, +520.0, 420.0, 95.0, 1500.0, 840.0, world_uv=True)
    # Open stepped concrete risers & Italian crimson/dark spectator tiers facing track (-Y)
    for step in range(12):
        sy = -420.0 + step * 135.0
        sz = 165.0 + step * 72.0
        b.add_box("Concrete", 0.0, sy, sz * 0.5, 7680.0, 134.0, sz, world_uv=True)
        b.add_box("SeatRed" if step % 3 != 0 else "SeatDark", 0.0, sy - 8.0, sz + 26.0, 7640.0, 115.0, 52.0)
    # Iconic sweeping white steel grandstand canopy + Italian crimson fascia
    b.add_pitched_slab("WhiteSteel", 0.0, +160.0, 1680.0, 8000.0, 2650.0, 62.0, pitch_x_deg=-9.0)
    b.add_box("MonzaRed", 0.0, -1120.0, 1460.0, 7960.0, 48.0, 110.0)
    for px in range(-3600, 3601, 1200):
        b.add_box("WhiteSteel", float(px), +1260.0, 960.0, 75.0, 75.0, 1680.0)
    b.save("SM_MonzaMainGrandstand.obj")

    # D. Bank / Corner Grandstand (Ascari, Parabolica, Rettifilo; 52 m module; open stepped seating facing -Y!)
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, +280.0, 65.0, 5200.0, 1450.0, 130.0, world_uv=True)
    b.add_box("Concrete", 0.0, +940.0, 380.0, 5200.0, 240.0, 760.0, world_uv=True)
    for step in range(9):
        sy = -360.0 + step * 125.0
        sz = 135.0 + step * 68.0
        b.add_box("Concrete", 0.0, sy, sz * 0.5, 5120.0, 124.0, sz, world_uv=True)
        b.add_box("SeatDark" if step % 2 == 0 else "SeatRed", 0.0, sy - 6.0, sz + 24.0, 5060.0, 108.0, 48.0)
    b.add_pitched_slab("Cladding", 0.0, +160.0, 1180.0, 5350.0, 1950.0, 54.0, pitch_x_deg=-8.0)
    b.add_box("MonzaGreen", 0.0, -780.0, 1025.0, 5320.0, 42.0, 88.0)
    for px in range(-2400, 2401, 1200):
        b.add_box("GalvSteel", float(px), +960.0, 680.0, 62.0, 62.0, 1180.0)
    b.save("SM_MonzaBankGrandstand.obj")

    # E. Overhead FIA Start/Finish Gantry Bridge (soffit at Z=780 cm -> clear for TourStartGantryLights @ 755 cm!)
    b = ObjBuilder()
    span_y = 2600.0
    b.add_box("DarkSteel", 0.0, 0.0, 880.0, 155.0, span_y, 200.0, front_x_mat="GantryBanner", back_x_mat="GantryBanner")
    b.add_box("MonzaRed", 0.0, 0.0, 992.0, 168.0, span_y + 20.0, 28.0)
    for sy in (-1.0, +1.0):
        b.add_box("WhiteSteel", 0.0, sy * (span_y * 0.5), 480.0, 150.0, 140.0, 1120.0, world_uv=True)
        b.add_box("Concrete", 0.0, sy * (span_y * 0.5), -10.0, 220.0, 220.0, 140.0, world_uv=True)
    b.save("SM_MonzaStartGantry.obj")


# ---------------------------------------------------------------------------
# 5. Trackside FIA Furniture & Low-Poly Opaque Canopy Reflection Proxy (~180 tris)
# ---------------------------------------------------------------------------
def build_furniture_and_proxy() -> None:
    # BigScreen
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 660.0, 75.0, 1120.0, 580.0, front_x_mat="MonzaBigScreen", back_x_mat="DarkSteel")
    b.add_box("GalvSteel", 0.0, -340.0, 200.0, 65.0, 65.0, 520.0)
    b.add_box("GalvSteel", 0.0, +340.0, 200.0, 65.0, 65.0, 520.0)
    b.save("SM_MonzaBigScreen.obj")

    # Marshal LED Panel
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 255.0, 18.0, 110.0, 110.0, front_x_mat="MarshalLED")
    b.add_box("GalvSteel", 0.0, 0.0, 115.0, 14.0, 14.0, 240.0)
    b.save("SM_MonzaMarshalLEDPanel.obj")

    # Marshal Hut
    b = ObjBuilder()
    b.add_box("Concrete", 0.0, 0.0, 130.0, 260.0, 280.0, 260.0, world_uv=True)
    b.add_box("MonzaRed", 0.0, 0.0, 272.0, 300.0, 320.0, 32.0)
    b.save("SM_MonzaMarshalHut.obj")

    # Pit Wall Timing Stand
    b = ObjBuilder()
    b.add_box("DarkSteel", 0.0, 0.0, 135.0, 140.0, 420.0, 260.0, front_x_mat="PitMonitor")
    b.add_box("MonzaRed", 0.0, 0.0, 278.0, 180.0, 450.0, 28.0)
    b.save("SM_MonzaPitWallStand.obj")

    # Pit Speed Sign 80
    b = ObjBuilder()
    b.add_box("WhiteSteel", 0.0, 0.0, 220.0, 10.0, 96.0, 96.0, front_x_mat="PitSpeed80", back_x_mat="PitSpeed80")
    b.add_box("GalvSteel", 0.0, 0.0, 100.0, 12.0, 12.0, 220.0)
    b.save("SM_MonzaPitSpeedSign_80.obj")

    # Armco Post Reflector
    b = ObjBuilder()
    b.add_box("GalvSteel", 0.0, 0.0, 52.0, 12.0, 14.0, 112.0)
    b.add_box("RedReflector", -7.0, 0.0, 88.0, 4.0, 12.0, 20.0)
    b.save("SM_MonzaArmcoPostReflector.obj")

    # Drainage Grate
    b = ObjBuilder()
    b.add_box("DrainSump", 0.0, 0.0, -2.0, 120.0, 40.0, 6.0)
    b.save("SM_MonzaDrainageGrate.obj")

    # Tyre Conveyor Belt
    b = ObjBuilder()
    b.add_box("RubberBelt", 0.0, 0.0, 58.0, 18.0, 420.0, 112.0)
    b.save("SM_MonzaTyreConveyorBelt.obj")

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
