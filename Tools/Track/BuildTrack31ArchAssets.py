"""Build Track 3.1 Wave 2 & 3 Architectural Kit Modules using ArchMeshBuilder + 2K TrimSheet v2.

Outputs under Saved/Track31Assets/:
  1. SM_ArchKit_FIA_PitWallShelter.obj             (beveled cantilevered pit-wall command shelter)
  2. SM_ArchKit_FIA_PitNumberBoard.obj             (overhead illuminated pit-box number board 01-20)
  3. T_PitBoxNumbers_01_20.png                     (1024x1024 4x5 grid atlas for PerInstanceCustomData[0])
  4. SM_ArchKit_FIA_CatchBasin.obj                 (recessed precast concrete stormwater gully & slotted grate)
  5. SM_ArchKit_Monza_EstateArch.obj               (historic Parco di Monza Lombardy brick estate archway)
  6. SM_ArchKit_Silverstone_WingOverlay.obj        (non-colliding TrimSheet v2 architectural fascia/soffit overlay)
  7. SM_ArchKit_Silverstone_HamiltonGantryOverlay.obj (non-colliding open-lattice gantry truss & fascia overlay)

Run via:
    python Tools/Track/BuildTrack31ArchAssets.py
"""

from __future__ import annotations

import math
from pathlib import Path
import sys
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
KIT_DIR = ROOT / "Tools" / "Track" / "Kit"
if str(KIT_DIR) not in sys.path:
    sys.path.insert(0, str(KIT_DIR))

from ArchMeshBuilder import (
    ArchMeshBuilder,
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    TRIM_BANDS,
)

OUT = ROOT / "Saved" / "Track31Assets"
OUT.mkdir(parents=True, exist_ok=True)


def _load_font(size: int):
    for name in ("arialbd.ttf", "segoeuib.ttf", "DejaVuSans-Bold.ttf"):
        for base in (Path("C:/Windows/Fonts"), Path("/usr/share/fonts/truetype/dejavu")):
            p = base / name
            if p.is_file():
                try:
                    return ImageFont.truetype(str(p), size)
                except OSError:
                    pass
    return ImageFont.load_default()


def _trim_wall(b: ArchMeshBuilder, mat: str, x0: float, x1: float, y: float, z0: float, z1: float, band: str, front_neg_y: bool = True, u_repeat: float = 2.0):
    if front_neg_y:
        b.add_trim_quad(mat, (x0, y, z0), (x1, y, z0), (x1, y, z1), (x0, y, z1), band, u_repeat)
    else:
        b.add_trim_quad(mat, (x1, y, z0), (x0, y, z0), (x0, y, z1), (x1, y, z1), band, u_repeat)


def build_pit_box_numbers_texture() -> Path:
    """Build 1024x1024 4x5 grid texture atlas for FIA pit-box numbers 01..20."""
    size = 1024
    cols, rows = 4, 5
    cw, ch = size // cols, size // rows
    img = Image.new("RGB", (size, size), (16, 20, 28))
    dr = ImageDraw.Draw(img)
    font = _load_font(112)
    f_sub = _load_font(26)

    for idx in range(20):
        c = idx % cols
        r = idx // cols
        x0, y0 = c * cw, r * ch
        dr.rectangle([x0 + 6, y0 + 6, x0 + cw - 6, y0 + ch - 6], fill=(18, 22, 32), outline=(185, 32, 26), width=5)
        dr.rectangle([x0 + 12, y0 + 12, x0 + cw - 12, y0 + 44], fill=(185, 32, 26))
        dr.text((x0 + 24, y0 + 14), "FIA PIT BOX", fill=(242, 244, 248), font=f_sub)
        txt = f"{idx + 1:02d}"
        bb = dr.textbbox((0, 0), txt, font=font)
        tw, th = bb[2] - bb[0], bb[3] - bb[1]
        dr.text((x0 + (cw - tw) * 0.5 - bb[0], y0 + 48 + (ch - 56 - th) * 0.5 - bb[1]), txt, fill=(245, 246, 248), font=font)

    out_path = OUT / "T_PitBoxNumbers_01_20.png"
    img.save(out_path)
    return out_path


def build_pit_wall_shelter() -> ArchMeshBuilder:
    """Beveled 5.2 m FIA Pit Wall Command Shelter replacing legacy SM_*PitWallStand on Spa/Suzuka/Monza.
    Track-facing windscreen faces -Y in OBJ (= +Y in UE).
    """
    b = ArchMeshBuilder("SM_ArchKit_FIA_PitWallShelter")
    # Raised perforated aluminum base platform (520 x 230 x 16 cm)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 8.0, 520.0, 230.0, 16.0, BEVEL_STEEL_CM)
    # Front track-facing low protective composite wall + carbon-steel console desk
    b.add_beveled_box("Cladding", 0.0, -98.0, 62.0, 512.0, 24.0, 96.0, BEVEL_STEEL_CM)
    _trim_wall(b, "TrimWeathered", -252.0, +252.0, -110.5, 18.0, 106.0, "folded_aluminum", front_neg_y=True, u_repeat=3.0)
    b.add_beveled_box("DarkSteel", 0.0, -68.0, 98.0, 496.0, 64.0, 10.0, BEVEL_TRIM_CM)
    # Front red FIA accent fascia strip
    b.add_beveled_box("RedAccent", 0.0, -111.0, 108.0, 516.0, 8.0, 14.0, BEVEL_TRIM_CM)

    # 4 tapered steel rear/corner pillars + cantilevered curved canopy roof with acoustic soffit
    for px in (-244.0, -82.0, +82.0, +244.0):
        b.add_beveled_box("DarkSteel", px, +96.0, 140.0, 16.0, 18.0, 250.0, BEVEL_TRIM_CM)
        b.add_tube("GalvSteel", (px, +96.0, 258.0), (px, -118.0, 268.0), 4.8, segs=8)
    for px in (-244.0, +244.0):
        b.add_beveled_box("DarkSteel", px, -98.0, 184.0, 14.0, 16.0, 160.0, BEVEL_TRIM_CM)

    # Cantilevered sloped roof deck + folded aluminum fascia + underside acoustic soffit + LED trough
    b.add_beveled_box("RoofMetal", 0.0, -6.0, 264.0, 548.0, 262.0, 16.0, BEVEL_STEEL_CM, pitch_x_deg=-3.5)
    _trim_wall(b, "TrimWeathered", -272.0, +272.0, -138.0, 256.0, 276.0, "folded_aluminum", front_neg_y=True, u_repeat=3.5)
    b.add_trim_quad(
        "TrimWeathered",
        (-266.0, -124.0, 254.0), (+266.0, -124.0, 254.0), (+266.0, +110.0, 244.0), (-266.0, +110.0, 244.0),
        "acoustic_soffit", u_repeat=3.0,
    )
    b.add_beveled_box("CeilingLight", 0.0, -45.0, 251.0, 440.0, 22.0, 6.0, 0.8)

    # Track-facing angled polycarbonate windscreen
    b.add_beveled_box("ArchGlass", 0.0, -104.0, 178.0, 476.0, 6.0, 134.0, 0.6, pitch_x_deg=6.0)

    # 3 recessed backlit pit-wall telemetry monitor banks mounted above console desk
    for mx in (-150.0, 0.0, +150.0):
        b.add_beveled_box("DarkSteel", mx, -72.0, 146.0, 118.0, 14.0, 68.0, BEVEL_TRIM_CM)
        b.add_quad(
            "PitMonitor",
            (mx - 54.0, -64.0, 116.0), (mx + 54.0, -64.0, 116.0),
            (mx + 54.0, -64.0, 176.0), (mx - 54.0, -64.0, 176.0),
            (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
        )
        # Dual swivel race-engineer seat pedestals behind console
        b.add_tube("DarkSteel", (mx, +28.0, 16.0), (mx, +28.0, 64.0), 4.5, segs=8)
        b.add_beveled_box("RubberPad", mx, +28.0, 68.0, 48.0, 46.0, 10.0, 1.2)
        b.add_beveled_box("RubberPad", mx, +52.0, 106.0, 46.0, 10.0, 72.0, 1.2)

    # Roof-mounted FIA telemetry & team radio whip antennas
    for ax in (-210.0, -165.0, +165.0, +210.0):
        b.add_tube("GalvSteel", (ax, +64.0, 270.0), (ax, +64.0, 395.0), 1.8, segs=6)
    b.add_beveled_box("Cladding", 0.0, +58.0, 286.0, 128.0, 72.0, 28.0, BEVEL_TRIM_CM)
    return b


def build_pit_number_board() -> ArchMeshBuilder:
    """Overhead cantilevered illuminated FIA pit-box number board (01-20 via PerInstanceCustomData[0]).
    Front illuminated face points -Y in OBJ (= +Y in UE), anchored to garage fascia at +Y.
    """
    b = ArchMeshBuilder("SM_ArchKit_FIA_PitNumberBoard")
    # Mounting bracket arm extending from garage wall (+Y = +85 cm) out over pit box (Y = 0)
    b.add_beveled_box("DarkSteel", 0.0, +42.0, +42.0, 16.0, 92.0, 12.0, BEVEL_TRIM_CM)
    b.add_beveled_box("DarkSteel", 0.0, +86.0, +18.0, 32.0, 10.0, 62.0, BEVEL_TRIM_CM)
    b.add_tube("GalvSteel", (0.0, +84.0, -4.0), (0.0, +6.0, +38.0), 3.0, segs=6)
    # Beveled anodized lightbox housing (138 x 16 x 76 cm)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 0.0, 138.0, 16.0, 76.0, BEVEL_TRIM_CM)
    # Front (-Y) and rear (+Y) illuminated pit-number panels (UV 0..1 mapped to 4x5 cell in shader!)
    b.add_quad(
        "PitNumberFace",
        (-64.0, -8.6, -33.0), (+64.0, -8.6, -33.0), (+64.0, -8.6, +33.0), (-64.0, -8.6, +33.0),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    )
    b.add_quad(
        "PitNumberFace",
        (+64.0, +8.6, -33.0), (-64.0, +8.6, -33.0), (-64.0, +8.6, +33.0), (+64.0, +8.6, +33.0),
        (0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0),
    )
    return b


def build_catch_basin() -> ArchMeshBuilder:
    """Straight-line kerb-side precast concrete stormwater catch basin + recessed slotted cast-iron bars."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_CatchBasin")
    # Precast concrete surround collar flush with gutter surface (160 x 58 x 10 cm, top at Z=+0.3 cm)
    b.add_beveled_box("Concrete", 0.0, -24.0, -4.5, 160.0, 10.0, 9.6, 1.0)
    b.add_beveled_box("Concrete", 0.0, +24.0, -4.5, 160.0, 10.0, 9.6, 1.0)
    b.add_beveled_box("Concrete", -74.0, 0.0, -4.5, 12.0, 42.0, 9.6, 1.0)
    b.add_beveled_box("Concrete", +74.0, 0.0, -4.5, 12.0, 42.0, 9.6, 1.0)
    # Recessed dark silt catch sump
    b.add_beveled_box("DrainSump", 0.0, 0.0, -6.5, 138.0, 38.0, 4.0, 0.5)
    # Heavy cast-iron perimeter frame + 15 transverse slotted bars
    b.add_beveled_box("DarkSteel", 0.0, -17.5, -1.2, 136.0, 3.6, 3.2, 0.4)
    b.add_beveled_box("DarkSteel", 0.0, +17.5, -1.2, 136.0, 3.6, 3.2, 0.4)
    for k in range(15):
        bx = -62.0 + k * (124.0 / 14.0)
        b.add_beveled_box("DarkSteel", bx, 0.0, -1.0, 3.6, 33.0, 2.8, 0.3)
    return b


def build_monza_estate_arch() -> ArchMeshBuilder:
    """Historic Parco di Monza Lombardy weathered brick estate archway (Ascari / Paddock heritage)."""
    b = ArchMeshBuilder("SM_ArchKit_Monza_EstateArch")
    # Twin masonry brick piers (each 220 x 160 x 560 cm) flanking a 620 cm roadway/walkway arch opening
    for sx in (-1.0, +1.0):
        px = sx * 420.0
        # Limestone plinth footing
        b.add_beveled_box("Concrete", px, 0.0, 42.0, 244.0, 184.0, 84.0, BEVEL_CONCRETE_CM)
        # Main brick pier shaft
        b.add_beveled_box("MonzaBrick", px, 0.0, 315.0, 220.0, 160.0, 470.0, BEVEL_CONCRETE_CM)
        # TrimSheet v2 weathered brick face overlays on both front & rear faces
        _trim_wall(b, "TrimWarm", px - 106.0, px + 106.0, -81.0, 86.0, 545.0, "weathered_brick", front_neg_y=True, u_repeat=1.5)
        _trim_wall(b, "TrimWarm", px - 106.0, px + 106.0, +81.0, 86.0, 545.0, "weathered_brick", front_neg_y=False, u_repeat=1.5)
        # Classical stone impost capital + finial cap
        b.add_beveled_box("Concrete", px, 0.0, 565.0, 252.0, 192.0, 34.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("Concrete", px, 0.0, 742.0, 130.0, 130.0, 48.0, BEVEL_CONCRETE_CM)

    # Segmented brick arch voussoirs spanning X = -310..+310 cm (crown Z = 655 cm)
    segs = 9
    for i in range(segs):
        a0 = math.pi * (i / float(segs))
        a1 = math.pi * ((i + 1) / float(segs))
        am = 0.5 * (a0 + a1)
        ax = -math.cos(am) * 320.0
        az = 480.0 + math.sin(am) * 180.0
        mat = "Concrete" if i == segs // 2 else "MonzaBrick"  # Central limestone keystone!
        b.add_beveled_box(mat, ax, 0.0, az, 128.0, 166.0, 86.0, BEVEL_CONCRETE_CM)

    # Upper brick entablature + cornice coping + wrought-iron estate crest
    b.add_beveled_box("MonzaBrick", 0.0, 0.0, 668.0, 1080.0, 152.0, 92.0, BEVEL_CONCRETE_CM)
    _trim_wall(b, "TrimWarm", -530.0, +530.0, -77.0, 624.0, 712.0, "weathered_brick", front_neg_y=True, u_repeat=4.5)
    _trim_wall(b, "TrimWarm", -530.0, +530.0, +77.0, 624.0, 712.0, "weathered_brick", front_neg_y=False, u_repeat=4.5)
    b.add_beveled_box("Concrete", 0.0, 0.0, 724.0, 1136.0, 188.0, 32.0, BEVEL_CONCRETE_CM)
    # Wrought-iron heritage railing crest atop cornice
    for kx in range(-320, 321, 40):
        b.add_tube("DarkSteel", (float(kx), 0.0, 740.0), (float(kx), 0.0, 808.0), 1.8, segs=6)
    b.add_tube("DarkSteel", (-330.0, 0.0, 804.0), (+330.0, 0.0, 804.0), 2.4, segs=6)
    return b


def build_silverstone_wing_overlay() -> ArchMeshBuilder:
    """Pure-visual NoCollision architectural TrimSheet v2 overlay for Silverstone's The Wing
    (folded aluminum roof fascia, deep sunshade louver fins & perforated acoustic soffit ribs;
    Venue.bin collision remains 100% untouched!).
    """
    b = ArchMeshBuilder("SM_ArchKit_Silverstone_WingOverlay")
    span = 7000.0
    # Upper folded aluminum standing-seam cantilevered fascia ribbon along The Wing pit roofline (Z = 1040 cm)
    b.add_beveled_box("Cladding", 0.0, -90.0, 1055.0, span, 68.0, 128.0, BEVEL_STEEL_CM)
    _trim_wall(b, "TrimWeathered", -span * 0.495, +span * 0.495, -125.0, 994.0, 1116.0, "folded_aluminum", front_neg_y=True, u_repeat=18.0)
    # Silverstone crimson signature bevel accent under Wing overhang
    b.add_beveled_box("SilverstoneRed", 0.0, -128.0, 988.0, span, 14.0, 26.0, BEVEL_TRIM_CM)
    # Acoustic soffit ceiling panel band along upper overhang
    b.add_trim_quad(
        "TrimWeathered",
        (-span * 0.49, -120.0, 985.0), (+span * 0.49, -120.0, 985.0),
        (+span * 0.49, +220.0, 995.0), (-span * 0.49, +220.0, 995.0),
        "acoustic_soffit", u_repeat=16.0,
    )
    # Vertical architectural steel sunshade louver fins every 6.0 m across second-story VIP level
    for fx in range(-3300, 3301, 600):
        b.add_beveled_box("DarkSteel", float(fx), -55.0, 725.0, 18.0, 92.0, 480.0, BEVEL_TRIM_CM)
        b.add_trim_quad(
            "TrimWeathered",
            (float(fx) - 270.0, -12.0, 475.0), (float(fx) + 270.0, -12.0, 475.0),
            (float(fx) + 270.0, -12.0, 560.0), (float(fx) - 270.0, -12.0, 560.0),
            "deep_louver", u_repeat=2.0,
        )
    # Recessed ceiling LED strip lighting along garage overhang (0 dynamic lights, Dusk-reactive!)
    for lx in range(-3000, 3001, 600):
        b.add_beveled_box("CeilingLight", float(lx), -55.0, 468.0, 380.0, 18.0, 5.0, 0.6)
    return b


def build_silverstone_hamilton_gantry_overlay() -> ArchMeshBuilder:
    """Pure-visual NoCollision open-lattice tubular steel truss & folded aluminum fascia overlay
    framing Silverstone's Hamilton Straight start gantry (Venue.bin collision untouched!).
    """
    b = ArchMeshBuilder("SM_ArchKit_Silverstone_HamiltonGantryOverlay")
    half_y = 1480.0  # Clear outside Hamilton Straight barriers
    z_bot = 760.0
    z_top = 955.0
    # Twin open-lattice steel support legs outside barriers
    for sy in (-1.0, +1.0):
        py = sy * half_y
        for dx in (-75.0, +75.0):
            b.add_tube("DarkSteel", (dx, py, -10.0), (dx, py, z_top + 20.0), 14.0, segs=8)
        for zb in (140.0, 340.0, 540.0, 740.0):
            b.add_tube("GalvSteel", (-75.0, py, zb), (+75.0, py, zb + 180.0), 7.0, segs=6)
            b.add_tube("GalvSteel", (+75.0, py, zb), (-75.0, py, zb + 180.0), 7.0, segs=6)
    # Overhead 3D Warren steel space-frame truss bridge (X = -85..+85 cm, Z = 760..955 cm)
    for dx in (-85.0, +85.0):
        b.add_tube("DarkSteel", (dx, -half_y, z_bot), (dx, +half_y, z_bot), 12.0, segs=8)
        b.add_tube("DarkSteel", (dx, -half_y, z_top), (dx, +half_y, z_top), 12.0, segs=8)
        bays = 16
        for i in range(bays):
            y0 = -half_y + (2.0 * half_y) * (i / float(bays))
            y1 = -half_y + (2.0 * half_y) * ((i + 1) / float(bays))
            b.add_tube("GalvSteel", (dx, y0, z_bot), (dx, y0, z_top), 6.0, segs=6)
            if i % 2 == 0:
                b.add_tube("GalvSteel", (dx, y0, z_bot), (dx, y1, z_top), 6.5, segs=6)
            else:
                b.add_tube("GalvSteel", (dx, y0, z_top), (dx, y1, z_bot), 6.5, segs=6)
    # Slim upper/lower folded aluminum & crimson trim borders framing Silverstone's blue L41 banner cleanly
    # (center open so the existing blue Hamilton Straight graphic stays 100% unobstructed!)
    b.add_beveled_box("SilverstoneRed", -96.0, 0.0, z_bot + 8.0, 12.0, half_y * 1.92, 16.0, BEVEL_TRIM_CM)
    b.add_beveled_box("SilverstoneRed", +96.0, 0.0, z_bot + 8.0, 12.0, half_y * 1.92, 16.0, BEVEL_TRIM_CM)
    b.add_beveled_box("DarkSteel", -94.0, 0.0, z_top + 10.0, 14.0, half_y * 1.92, 22.0, BEVEL_TRIM_CM)
    b.add_beveled_box("DarkSteel", +94.0, 0.0, z_top + 10.0, 14.0, half_y * 1.92, 22.0, BEVEL_TRIM_CM)
    b.add_trim_quad(
        "TrimWeathered",
        (-102.0, -half_y * 0.94, z_top - 4.0), (-102.0, +half_y * 0.94, z_top - 4.0),
        (-102.0, +half_y * 0.94, z_top + 24.0), (-102.0, -half_y * 0.94, z_top + 24.0),
        "folded_aluminum", u_repeat=12.0,
    )
    b.add_trim_quad(
        "TrimWeathered",
        (+102.0, +half_y * 0.94, z_top - 4.0), (+102.0, -half_y * 0.94, z_top - 4.0),
        (+102.0, -half_y * 0.94, z_top + 24.0), (+102.0, +half_y * 0.94, z_top + 24.0),
        "folded_aluminum", u_repeat=12.0,
    )
    return b


def main() -> None:
    tex = build_pit_box_numbers_texture()
    print(f"Generated {tex.name}")
    builders = [
        build_pit_wall_shelter(),
        build_pit_number_board(),
        build_catch_basin(),
        build_monza_estate_arch(),
        build_silverstone_wing_overlay(),
        build_silverstone_hamilton_gantry_overlay(),
    ]
    for b in builders:
        rep = b.save_obj(OUT / f"{b.name}.obj")
        assert rep.is_valid, f"Invalid mesh {b.name}: {rep}"
        print(f"  {b.name}.obj: {rep.triangle_count} tris, slots={rep.material_slots}")


if __name__ == "__main__":
    main()
