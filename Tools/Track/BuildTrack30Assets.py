"""Build Track 3.0 Waves 2 & 3 Architectural Landmarks, TrimSheet Kit Modules,
Dusk Floodlight Masts, FIA Pedestrian Footbridges, and 4-Circuit Horizon/Biome Meshes.

Uses Tools/Track/Kit/ArchMeshBuilder.py (true beveled solids, H-beams, tubular space-frame
trusses, extrusions) + standardized 2K TrimSheet UV bands (TrimWeathered / TrimWarm).

Coordinate Convention (UE OBJ import maps OBJ (x, y, z) -> UE (x, -y, z)):
  - Front / Track-facing side of EVERY trackside module faces -Y in OBJ (= +Y in UE!).
    * Left side of track (Side = -1): Yaw = TrackYaw       -> +Y faces toward track
    * Right side of track (Side = +1): Yaw = TrackYaw + 180 -> +Y faces toward track
  - Bridges spanning ACROSS the track run along Y (left-right) with traffic passing along X!
  - All overhead structures strictly clear >= 640 cm above Z=0 (well above 550 cm FIA gate!).

Outputs to Saved/Track30Assets/*.obj for Tools/Track/ImportTrack30Assets.py.

Run via:
    python Tools/Track/BuildTrack30Assets.py
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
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

OUT = ROOT / "Saved" / "Track30Assets"
OUT.mkdir(parents=True, exist_ok=True)


def _add_trim_panel(
    b: ArchMeshBuilder,
    mat: str,
    band: str,
    cx: float,
    cy: float,
    cz: float,
    width_x: float,
    height_z: float,
    u_repeat: float = 2.0,
    face_neg_y: bool = True,
) -> None:
    """Emit a crisp TrimSheet quad facing -Y (front in OBJ = +Y in UE) or +Y."""
    x0, x1 = cx - width_x * 0.5, cx + width_x * 0.5
    z0, z1 = cz - height_z * 0.5, cz + height_z * 0.5
    if face_neg_y:
        # Normal (0, -1, 0) in OBJ -> +Y in UE
        b.add_trim_quad(mat, (x0, cy, z0), (x0, cy, z1), (x1, cy, z1), (x1, cy, z0), band, u_repeat)
    else:
        # Normal (0, +1, 0) in OBJ -> -Y in UE
        b.add_trim_quad(mat, (x1, cy, z0), (x1, cy, z1), (x0, cy, z1), (x0, cy, z0), band, u_repeat)


# ==============================================================================
# WAVE 2 — SHARED FIA ARCHITECTURE (Dusk Floodlight Mast & Pedestrian Footbridge)
# ==============================================================================
def build_floodlight_mast() -> ArchMeshBuilder:
    """24 m FIA Stadium LED Floodlight Mast (front beam aims -Y in OBJ = +Y in UE).
    Uses MI_Arch_FloodlightEmis driven by MPC_TrackVenueLighting::DuskEmissiveWeight (0 dynamic lights!)."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_FloodlightMast")
    # Heavy chamfered concrete foundation plinth (embeds -120 cm for slope seating)
    b.add_beveled_box("Concrete", 0.0, 0.0, -20.0, 210.0, 210.0, 200.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 92.0, 120.0, 120.0, 24.0, BEVEL_STEEL_CM)

    # Tapered octagonal/tubular galvanized mast shaft rising 96 -> 2260 cm
    b.add_tube("GalvSteel", (0.0, 0.0, 96.0), (0.0, 0.0, 820.0), 34.0, segs=10)
    b.add_tube("GalvSteel", (0.0, 0.0, 810.0), (0.0, 0.0, 1580.0), 25.0, segs=10)
    b.add_tube("GalvSteel", (0.0, 0.0, 1570.0), (0.0, 0.0, 2240.0), 18.0, segs=10)

    # Rear maintenance ladder & safety cage hoops (+Y side)
    for lx in (-18.0, +18.0):
        b.add_tube("DarkSteel", (lx, +42.0, 110.0), (lx, +28.0, 2160.0), 2.2, segs=6)
    for rz in range(200, 2150, 90):
        t = (rz - 110.0) / 2050.0
        ry = 42.0 - 14.0 * t
        b.add_tube("DarkSteel", (-18.0, ry, float(rz)), (+18.0, ry, float(rz)), 1.6, segs=5)

    # Upper maintenance catwalk & galvanized truss headframe (angled -18 deg toward track -Y!)
    b.add_beveled_box("DarkSteel", 0.0, +48.0, 2180.0, 520.0, 105.0, 16.0, BEVEL_STEEL_CM)
    b.add_tube("GalvSteel", (-255.0, +96.0, 2282.0), (+255.0, +96.0, 2282.0), 2.8, segs=6)
    for px in (-255.0, -85.0, +85.0, +255.0):
        b.add_tube("GalvSteel", (px, +96.0, 2185.0), (px, +96.0, 2282.0), 2.4, segs=6)
    # Main cantilevered steel crossarms & diagonal struts
    for hz in (2250.0, 2365.0, 2480.0):
        b.add_h_beam("GalvSteel", 0.0, -18.0, hz, 540.0, 18.0, 14.0, axis="x")
    for vx in (-230.0, -115.0, 0.0, +115.0, +230.0):
        b.add_tube("GalvSteel", (vx, -10.0, 2220.0), (vx, -28.0, 2510.0), 4.2, segs=6)
    b.add_tube("GalvSteel", (0.0, 0.0, 2060.0), (-210.0, -12.0, 2250.0), 5.5, segs=6)
    b.add_tube("GalvSteel", (0.0, 0.0, 2060.0), (+210.0, -12.0, 2250.0), 5.5, segs=6)

    # 12 Stadium LED Floodlight Luminaires (3 rows x 4 columns) angled downward toward track (-Y)
    for row_i, hz in enumerate((2250.0, 2365.0, 2480.0)):
        for lx in (-205.0, -70.0, +70.0, +205.0):
            # Aluminum finned housing + glare hood
            b.add_beveled_box("DarkSteel", lx, -28.0 - row_i * 6.0, hz, 82.0, 32.0, 56.0, 1.5, pitch_x_deg=-22.0)
            # Emissive LED lens face pointing -Y / downward
            b.add_beveled_box("FloodlightEmis", lx, -44.0 - row_i * 6.0, hz - 6.0, 72.0, 5.0, 44.0, 0.4, pitch_x_deg=-22.0)
    return b


def build_pedestrian_bridge() -> ArchMeshBuilder:
    """32 m Clear-Span FIA Truss Pedestrian & Sponsor Footbridge spanning Y = -1600..+1600 cm.
    Traffic passes underneath along X; clear soffit Z = 665 cm (strictly >= 620 cm FIA gate!).
    Stair towers anchored at Y = +/-1720 cm (well outside track barriers!)."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_PedestrianBridge")
    span_y = 3360.0
    soffit_z = 665.0
    deck_z = soffit_z + 36.0
    roof_z = soffit_z + 335.0
    bridge_w = 380.0  # Along-track width (X)

    # 1. Closed structural steel box deck + chamfered soffit fascia
    b.add_beveled_box("DarkSteel", 0.0, 0.0, soffit_z + 18.0, bridge_w, span_y, 36.0, BEVEL_STEEL_CM)
    b.add_beveled_box("Concrete", 0.0, 0.0, deck_z + 8.0, bridge_w - 30.0, span_y - 20.0, 16.0, 1.2)

    # 2. Twin tubular Pratt/Warren steel side trusses + Parallax glass pedestrian gallery + TrimSheet sponsor fascia!
    for sx in (-1.0, +1.0):
        px = sx * (bridge_w * 0.5 - 14.0)
        # Bottom & top longitudinal steel chords
        b.add_tube("GalvSteel", (px, -span_y * 0.5, deck_z + 10.0), (px, +span_y * 0.5, deck_z + 10.0), 8.5, segs=8)
        b.add_tube("GalvSteel", (px, -span_y * 0.5, roof_z), (px, +span_y * 0.5, roof_z), 8.5, segs=8)
        # Vertical & diagonal truss web members (12 bays across 33.6 m span)
        n_bays = 12
        for bi in range(n_bays + 1):
            y0 = -span_y * 0.5 + span_y * bi / n_bays
            b.add_tube("GalvSteel", (px, y0, deck_z + 10.0), (px, y0, roof_z), 5.5, segs=6)
            if bi < n_bays:
                y1 = -span_y * 0.5 + span_y * (bi + 1) / n_bays
                if bi % 2 == 0:
                    b.add_tube("GalvSteel", (px, y0, deck_z + 10.0), (px, y1, roof_z), 4.2, segs=6)
                else:
                    b.add_tube("GalvSteel", (px, y0, roof_z), (px, y1, deck_z + 10.0), 4.2, segs=6)
        # Lower corrugated TrimSheet advertisement fascia band (1.15 m tall) + upper Parallax glazing gallery!
        b.add_beveled_box("Cladding", sx * (bridge_w * 0.5 + 4.0), 0.0, deck_z + 64.0, 12.0, span_y - 80.0, 118.0, 1.2)
        b.add_beveled_box("ArchGlass", sx * (bridge_w * 0.5 - 4.0), 0.0, deck_z + 195.0, 10.0, span_y - 140.0, 136.0, 0.8)
        # Crisp crimson FIA accent header stripe along top fascia
        b.add_beveled_box("AccentRed", sx * (bridge_w * 0.5 + 8.0), 0.0, roof_z + 14.0, 14.0, span_y + 20.0, 28.0, 1.0)
        # TrimSheet brushed fascia strip along side exterior
        x_trim = sx * (bridge_w * 0.5 + 11.0)
        if sx < 0:
            b.add_trim_quad(
                "TrimWeathered",
                (x_trim, +span_y * 0.48, deck_z + 10.0),
                (x_trim, +span_y * 0.48, deck_z + 118.0),
                (x_trim, -span_y * 0.48, deck_z + 118.0),
                (x_trim, -span_y * 0.48, deck_z + 10.0),
                "corrugated_cladding", 10.0,
            )
        else:
            b.add_trim_quad(
                "TrimWeathered",
                (x_trim, -span_y * 0.48, deck_z + 10.0),
                (x_trim, -span_y * 0.48, deck_z + 118.0),
                (x_trim, +span_y * 0.48, deck_z + 118.0),
                (x_trim, +span_y * 0.48, deck_z + 10.0),
                "corrugated_cladding", 10.0,
            )

    # 3. Gently arched weather roof over walkway
    b.add_beveled_box("RoofMetal", 0.0, 0.0, roof_z + 24.0, bridge_w + 68.0, span_y + 40.0, 28.0, BEVEL_STEEL_CM)

    # 4. Twin Concrete & Steel Staircase Support Towers strictly outside barriers (Y = +/-1720 cm, embeds -160 cm!)
    for sy in (-1.0, +1.0):
        ty = sy * (span_y * 0.5 + 95.0)
        # Foundation plinth + 4 structural steel corner columns
        b.add_beveled_box("Concrete", 0.0, ty, -30.0, bridge_w + 110.0, 320.0, 260.0, BEVEL_CONCRETE_CM)
        for cx in (-bridge_w * 0.48, +bridge_w * 0.48):
            for cy in (ty - 120.0, ty + 120.0):
                b.add_h_beam("DarkSteel", cx, cy, (roof_z + 40.0) * 0.5, roof_z + 120.0, 26.0, 22.0, axis="z")
        # Enclosed glazed/louvered stairwell core + intermediate landing slab
        b.add_beveled_box("Concrete", 0.0, ty, deck_z * 0.5, bridge_w - 20.0, 230.0, 26.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("Cladding", 0.0, ty + sy * 118.0, roof_z * 0.52, bridge_w + 20.0, 24.0, roof_z + 20.0, BEVEL_STEEL_CM)
        b.add_beveled_box("RoofMetal", 0.0, ty, roof_z + 32.0, bridge_w + 80.0, 320.0, 32.0, BEVEL_STEEL_CM)
        # TrimSheet ventilation louver panel on stairwell side
        _add_trim_panel(b, "TrimWeathered", "ventilation_louvre", 0.0, ty - sy * 124.0, roof_z * 0.48, bridge_w - 60.0, roof_z * 0.72, u_repeat=2.0, face_neg_y=(sy > 0))
    return b


# ==============================================================================
# WAVE 2 — SILVERSTONE GP HERO LANDMARKS (BRDC Clubhouse & Maggotts Curved Stand)
# ==============================================================================
def build_silverstone_brdc_clubhouse() -> ArchMeshBuilder:
    """Iconic Silverstone BRDC Clubhouse overlooking Brooklands / Luffield / Woodcote.
    34 m x 16 m x 11.2 m modern British timber/glass/dark-steel curved-roof clubhouse
    with 2 cantilevered spectator veranda decks (front faces -Y in OBJ = +Y in UE!)."""
    b = ArchMeshBuilder("SM_ArchKit_Silverstone_BRDCClubhouse")
    w, d = 3400.0, 1600.0
    # Ground podium plinth (embeds -120 cm)
    b.add_beveled_box("Concrete", 0.0, 0.0, -20.0, w + 120.0, d + 180.0, 160.0, BEVEL_CONCRETE_CM)
    # Recessed stone/concrete ground floor core + panoramic parallax glazing
    b.add_beveled_box("Concrete", 0.0, +180.0, 220.0, w - 60.0, d - 360.0, 360.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("SilverstoneGlass", 0.0, -d * 0.5 + 165.0, 220.0, w - 260.0, 24.0, 310.0, 1.2)
    # 1st floor cantilevered viewing terrace + glass balustrade + warm timber soffit fascia
    b.add_beveled_box("Concrete", 0.0, -80.0, 418.0, w + 80.0, d + 220.0, 44.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("ArdennesTimber", 0.0, -d * 0.5 - 185.0, 418.0, w + 92.0, 18.0, 48.0, BEVEL_TRIM_CM)
    b.add_beveled_box("SilverstoneGlass", 0.0, -d * 0.5 - 172.0, 488.0, w + 40.0, 10.0, 102.0, 0.8)
    b.add_tube("GalvSteel", (-w * 0.5 - 15.0, -d * 0.5 - 172.0, 540.0), (+w * 0.5 + 15.0, -d * 0.5 - 172.0, 540.0), 2.8, segs=6)
    # Upper members' lounge core + full-width curtain glazing + dark steel mullions
    b.add_beveled_box("Cladding", 0.0, +140.0, 625.0, w - 40.0, d - 280.0, 370.0, BEVEL_STEEL_CM)
    b.add_beveled_box("SilverstoneGlass", 0.0, -d * 0.5 + 120.0, 625.0, w - 180.0, 24.0, 330.0, 1.2)
    for mx in range(-1500, 1501, 300):
        b.add_beveled_box("DarkSteel", float(mx), -d * 0.5 + 106.0, 430.0, 20.0, 34.0, 740.0, 1.0)
    # TrimSheet corrugated cladding end-wings & rear facade
    _add_trim_panel(b, "TrimWeathered", "corrugated_cladding", 0.0, +d * 0.5 + 4.0, 520.0, w - 80.0, 620.0, u_repeat=8.0, face_neg_y=False)
    # Signature sweeping curved/winged aerodynamic British roof canopy!
    arch_pts = []
    segs = 12
    for i in range(segs + 1):
        t = i / float(segs)  # 0=front(-Y) .. 1=back(+Y)
        ay = -d * 0.68 + t * (d * 1.36)
        az = 845.0 + 215.0 * math.sin(t * math.pi) - 65.0 * t
        arch_pts.append((ay, az))
    for i in range(segs, -1, -1):
        ay, az = arch_pts[i]
        arch_pts.append((ay, az - 44.0))
    b.add_extruded_profile("RoofMetal", arch_pts, -w * 0.55, +w * 0.55, closed=True, cap_ends=True, smooth_profile=True)
    # Front crimson BRDC signature trim + angled roof support struts
    b.add_beveled_box("SilverstoneRed", 0.0, -d * 0.68 - 10.0, 825.0, w * 1.10 + 16.0, 22.0, 42.0, BEVEL_TRIM_CM)
    for sx in (-1350.0, -675.0, 0.0, +675.0, +1350.0):
        b.add_tube("DarkSteel", (sx, -d * 0.5 - 150.0, 438.0), (sx, -d * 0.64, 815.0), 11.0, segs=8)
    return b


def build_silverstone_maggotts_stand() -> ArchMeshBuilder:
    """Modern Curved-Canopy British Grandstand (36 m wide, 10 rows) for Maggotts/Becketts/Copse."""
    b = ArchMeshBuilder("SM_ArchKit_Silverstone_MaggottsStand")
    w = 3600.0
    num_rows = 10
    row_d, row_h = 108.0, 56.0
    y0, z0 = -360.0, 185.0
    y_back = y0 + num_rows * row_d
    z_back = z0 + num_rows * row_h

    # Concrete podium & front retaining fascia with TrimSheet formwork
    b.add_beveled_box("Concrete", 0.0, 0.5 * (y0 + y_back), 30.0, w, (y_back - y0) + 220.0, 220.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("Concrete", 0.0, y0 - 36.0, z0 * 0.5, w, 78.0, z0, BEVEL_CONCRETE_CM)
    _add_trim_panel(b, "TrimWeathered", "concrete_formwork", 0.0, y0 - 76.0, z0 * 0.5, w - 40.0, z0 - 24.0, u_repeat=9.0, face_neg_y=True)
    b.add_beveled_box("SilverstoneRed", 0.0, y0 - 80.0, z0 - 12.0, w + 12.0, 14.0, 32.0, BEVEL_TRIM_CM)
    b.add_tube("GalvSteel", (-w * 0.49, y0 - 40.0, z0 + HANDRAIL_HEIGHT_CM), (+w * 0.49, y0 - 40.0, z0 + HANDRAIL_HEIGHT_CM), HANDRAIL_RADIUS_CM, segs=6)

    # Tiered risers + individual seats + rear clad wind-wall
    b.add_beveled_box("Cladding", 0.0, y_back + 90.0, (z_back + 240.0) * 0.5, w, 140.0, z_back + 240.0, BEVEL_STEEL_CM)
    for r in range(num_rows):
        ry = y0 + r * row_d
        rz = z0 + r * row_h
        b.add_beveled_box("Concrete", 0.0, ry + row_d * 0.5, rz - 14.0, w - 16.0, row_d + 4.0, 32.0, 2.2)
        smat = "SilverstoneRed" if (r % 3 != 1) else "DarkSteel"
        for bay_x0, bay_x1 in ((-1680.0, -680.0), (-500.0, +500.0), (+680.0, +1680.0)):
            n_s = int((bay_x1 - bay_x0) // (SEAT_PITCH_CM * 1.15))
            for si in range(n_s):
                sx = bay_x0 + (si + 0.5) * ((bay_x1 - bay_x0) / n_s)
                b.add_beveled_box(smat, sx, ry + row_d * 0.70, rz + 44.0, 42.0, 8.0, 40.0, 1.0, pitch_x_deg=+8.0)
                b.add_beveled_box(smat, sx, ry + row_d * 0.48, rz + 26.0, 40.0, 32.0, 7.0, 1.0)

    # Sweeping curved cantilevered steel roof canopy (distinct silhouette from boxy Venue.bin stands!)
    r_front_y, r_back_y = y0 - 520.0, y_back + 160.0
    roof_pts = []
    segs = 10
    for i in range(segs + 1):
        t = i / float(segs)
        ay = r_front_y + t * (r_back_y - r_front_y)
        az = z_back + 280.0 + 185.0 * math.sin(t * math.pi * 0.85)
        roof_pts.append((ay, az))
    for i in range(segs, -1, -1):
        ay, az = roof_pts[i]
        roof_pts.append((ay, az - 38.0))
    b.add_extruded_profile("RoofMetal", roof_pts, -w * 0.52, +w * 0.52, closed=True, cap_ends=True, smooth_profile=True)
    for tx in (-1650.0, -825.0, 0.0, +825.0, +1650.0):
        b.add_h_beam("DarkSteel", tx, y_back + 120.0, (z_back + 340.0) * 0.5, z_back + 380.0, 44.0, 38.0, axis="z")
        b.add_space_truss("GalvSteel", (tx, r_back_y - 40.0, z_back + 350.0), (tx, r_front_y + 40.0, z_back + 250.0), depth_cm=96.0, bays=6, chord_r_cm=8.5, web_r_cm=4.8)
    return b


# ==============================================================================
# WAVE 2 — SPA-FRANCORCHAMPS HERO LANDMARKS (Ardennes Chalet & Paddock Tower)
# ==============================================================================
def build_spa_eau_rouge_chalet() -> ArchMeshBuilder:
    """Iconic Spa-Francorchamps Ardennes Valley Chalet (Eau Rouge / Raidillon crest).
    18 m x 12 m x 11.5 m Belgian stone-plinth, timber-framed steep-gabled slate-roof chalet
    with warm Dusk interior glazing & viewing terrace (embeds -180 cm for steep Ardennes slopes!)."""
    b = ArchMeshBuilder("SM_ArchKit_Spa_EauRougeChalet")
    w, d = 1800.0, 1200.0
    # Heavy Ardennes rubble-stone basement plinth extending -180 cm down steep hillside
    b.add_beveled_box("SpaGabionStone", 0.0, 0.0, 60.0, w + 80.0, d + 120.0, 480.0, BEVEL_CONCRETE_CM)
    # Cantilevered timber viewing veranda on track-facing side (-Y in OBJ = +Y in UE)
    b.add_beveled_box("ArdennesTimber", 0.0, -d * 0.5 - 125.0, 305.0, w + 100.0, 260.0, 28.0, BEVEL_TRIM_CM)
    b.add_tube("ArdennesTimber", (-w * 0.5 - 40.0, -d * 0.5 - 240.0, 405.0), (+w * 0.5 + 40.0, -d * 0.5 - 240.0, 405.0), 5.0, segs=6)
    for px in (-860.0, -430.0, 0.0, +430.0, +860.0):
        b.add_beveled_box("ArdennesTimber", px, -d * 0.5 - 240.0, 355.0, 14.0, 14.0, 110.0, 1.0)
        b.add_tube("ArdennesTimber", (px, -d * 0.5 - 240.0, 60.0), (px, -d * 0.5 - 240.0, 295.0), 12.0, segs=6)

    # Main chalet timber-and-warm-stucco upper story (Z = 300..665 cm)
    b.add_beveled_box("TrimWarm", 0.0, 0.0, 485.0, w, d, 370.0, BEVEL_CONCRETE_CM)
    # Half-timber framing beams & mullions
    for tx in (-880.0, -440.0, 0.0, +440.0, +880.0):
        b.add_beveled_box("ArdennesTimber", tx, -d * 0.5 - 6.0, 485.0, 26.0, 22.0, 370.0, 1.2)
        b.add_beveled_box("ArdennesTimber", tx, +d * 0.5 + 6.0, 485.0, 26.0, 22.0, 370.0, 1.2)
    b.add_beveled_box("ArdennesTimber", 0.0, -d * 0.5 - 6.0, 665.0, w + 30.0, 24.0, 26.0, 1.2)
    # Warm Dusk parallax glazing bays along front veranda
    for wx in (-660.0, -220.0, +220.0, +660.0):
        b.add_beveled_box("SpaGlass", wx, -d * 0.5 - 2.0, 480.0, 340.0, 18.0, 245.0, 1.0)

    # Steep Ardennes dark-slate pitched gable roof extruded along X (ridge along X, eaves overhang -Y/+Y!)
    eave_y = d * 0.5 + 210.0
    eave_z = 655.0
    ridge_z = 1145.0
    roof_prof = [
        (-eave_y, eave_z),
        (0.0, ridge_z),
        (+eave_y, eave_z),
        (+eave_y, eave_z - 36.0),
        (0.0, ridge_z - 42.0),
        (-eave_y, eave_z - 36.0),
    ]
    b.add_extruded_profile("ArdennesSlate", roof_prof, -w * 0.56, +w * 0.56, closed=True, cap_ends=True)
    # Gable infill triangles at X = +/- w/2
    gable_prof = [(-d * 0.5, eave_z - 10.0), (0.0, ridge_z - 28.0), (+d * 0.5, eave_z - 10.0)]
    b.add_extruded_profile("ArdennesTimber", gable_prof, -w * 0.5, -w * 0.48, closed=True, cap_ends=True)
    b.add_extruded_profile("ArdennesTimber", gable_prof, +w * 0.48, +w * 0.5, closed=True, cap_ends=True)
    # Stone chimney rising cleanly through slate roof
    b.add_beveled_box("SpaGabionStone", +520.0, +180.0, 1080.0, 145.0, 145.0, 420.0, BEVEL_CONCRETE_CM)
    return b


def build_spa_paddock_tower() -> ArchMeshBuilder:
    """Iconic 22 m Spa-Francorchamps Paddock / Uniroyal Observation Tower with cantilevered
    octagonal glass VIP crown & TrimSheet vertical louver shaft (zero flat boxes!)."""
    b = ArchMeshBuilder("SM_ArchKit_Spa_PaddockTower")
    # Heavy beveled concrete pedestal (embeds -120 cm)
    b.add_beveled_box("Concrete", 0.0, 0.0, 100.0, 760.0, 760.0, 440.0, BEVEL_CONCRETE_CM)
    # Central structural concrete & glass vertical elevator/stair shaft (Z = 320..1680 cm)
    b.add_beveled_box("Concrete", 0.0, 0.0, 1000.0, 520.0, 520.0, 1360.0, BEVEL_CONCRETE_CM)
    # TrimSheet architectural ventilation louver & corrugated fascia strips on all 4 faces
    _add_trim_panel(b, "TrimWeathered", "ventilation_louvre", 0.0, -264.0, 980.0, 380.0, 1220.0, u_repeat=2.0, face_neg_y=True)
    _add_trim_panel(b, "TrimWeathered", "concrete_formwork", 0.0, +264.0, 980.0, 380.0, 1220.0, u_repeat=2.0, face_neg_y=False)
    for cx in (-255.0, +255.0):
        for cy in (-255.0, +255.0):
            b.add_beveled_box("DarkSteel", cx, cy, 1000.0, 38.0, 38.0, 1380.0, 1.4)
    # Iconic cantilevered 2-tier glazed VIP hospitality & race-director observation crown (Z = 1660..2180 cm)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 1680.0, 1120.0, 1120.0, 68.0, BEVEL_STEEL_CM)
    b.add_beveled_box("SpaGlass", 0.0, 0.0, 1890.0, 1040.0, 1040.0, 360.0, BEVEL_TRIM_CM)
    # Vertical steel curtain-wall mullions around cantilevered crown
    for mx in (-480.0, -240.0, 0.0, +240.0, +480.0):
        b.add_beveled_box("DarkSteel", mx, -526.0, 1890.0, 18.0, 22.0, 370.0, 0.8)
        b.add_beveled_box("DarkSteel", mx, +526.0, 1890.0, 18.0, 22.0, 370.0, 0.8)
    # Roof disc, Spa red fascia ring & twin broadcast radar/telemetry spires
    b.add_beveled_box("RoofMetal", 0.0, 0.0, 2110.0, 1220.0, 1220.0, 74.0, BEVEL_STEEL_CM)
    b.add_beveled_box("SpaRed", 0.0, 0.0, 2110.0, 1234.0, 1234.0, 36.0, BEVEL_TRIM_CM)
    b.add_tube("GalvSteel", (0.0, 0.0, 2145.0), (0.0, 0.0, 2560.0), 10.0, segs=8)
    b.add_tube("GalvSteel", (-260.0, 0.0, 2145.0), (-260.0, 0.0, 2380.0), 5.5, segs=6)
    return b


# ==============================================================================
# WAVE 2 — SUZUKA GP HERO LANDMARKS (Dunlop Tyre Bridge Arch & Motopia Coaster)
# ==============================================================================
def build_suzuka_dunlop_arch() -> ArchMeshBuilder:
    """Iconic Suzuka Dunlop Tyre-Arch Footbridge spanning over Dunlop crest (Y = -1480..+1480 cm).
    Traffic passes along X underneath! Clear soffit Z = 670 cm (strictly >= 620 cm!).
    Features semi-circular chamfered racing-tyre arch profile, crimson/yellow fascia & stair towers."""
    b = ArchMeshBuilder("SM_ArchKit_Suzuka_DunlopArch")
    span_y = 2960.0
    soffit_z = 670.0
    arch_w = 420.0  # Along-track width (X)

    # 1. Closed structural steel box walkway deck across Y
    b.add_beveled_box("DarkSteel", 0.0, 0.0, soffit_z + 24.0, arch_w, span_y, 48.0, BEVEL_STEEL_CM)

    # 2. Iconic Semi-Circular Giant Tyre Arch curving across Y from -1380..+1380 cm above deck!
    #    Built as segmented chamfered rubber-tread arch segments + bright yellow sidewall rim accents!
    n_segs = 18
    r_inner_y = 1280.0
    r_inner_z = 420.0
    arch_thick = 185.0
    for i in range(n_segs):
        a0 = math.pi * (i / float(n_segs))
        a1 = math.pi * ((i + 1) / float(n_segs))
        am = 0.5 * (a0 + a1)
        y_m = math.cos(am) * (r_inner_y + arch_thick * 0.5)
        z_m = soffit_z + 28.0 + math.sin(am) * (r_inner_z + arch_thick * 0.5)
        seg_len = math.hypot(
            (math.cos(a1) - math.cos(a0)) * (r_inner_y + arch_thick * 0.5),
            (math.sin(a1) - math.sin(a0)) * (r_inner_z + arch_thick * 0.5),
        ) + 18.0
        pitch_deg = math.degrees(math.atan2(
            (math.sin(a1) - math.sin(a0)) * (r_inner_z + arch_thick * 0.5),
            (math.cos(a1) - math.cos(a0)) * (r_inner_y + arch_thick * 0.5),
        ))
        # Dark racing-tyre tread arch shell
        b.add_beveled_box("RubberPad", 0.0, y_m, z_m, arch_w + 26.0, seg_len, arch_thick, 4.0, pitch_x_deg=pitch_deg)
        # Signature yellow & red motorsport stripe along both X faces of the tyre arch
        for sx in (-1.0, +1.0):
            b.add_beveled_box(
                "HazardYellow" if i % 2 == 0 else "SuzukaRed",
                sx * (arch_w * 0.5 + 16.0), y_m, z_m, 10.0, seg_len * 0.86, 46.0, 1.0, pitch_x_deg=pitch_deg,
            )

    # 3. Glazed pedestrian tunnel tucked under the tyre arch + twin support stair towers at Y = +/-1580 cm
    b.add_beveled_box("ArchGlass", -arch_w * 0.44, 0.0, soffit_z + 165.0, 12.0, span_y - 360.0, 175.0, 0.8)
    b.add_beveled_box("ArchGlass", +arch_w * 0.44, 0.0, soffit_z + 165.0, 12.0, span_y - 360.0, 175.0, 0.8)
    for sy in (-1.0, +1.0):
        ty = sy * (span_y * 0.5 + 110.0)
        b.add_beveled_box("Concrete", 0.0, ty, -30.0, arch_w + 90.0, 320.0, 260.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("SuzukaBridgeConcrete", 0.0, ty, (soffit_z + 240.0) * 0.5, arch_w + 30.0, 260.0, soffit_z + 280.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("SuzukaRed", 0.0, ty, soffit_z + 265.0, arch_w + 54.0, 286.0, 48.0, BEVEL_TRIM_CM)
    return b


def build_suzuka_motopia_coaster() -> ArchMeshBuilder:
    """Suzuka Motopia Amusement Park Steel Roller Coaster & Resort Hotel Silhouette
    framing the iconic Ferris Wheel behind Main Straight / Casio Triangle (zero shadow/RT/DF)."""
    b = ArchMeshBuilder("SM_ArchKit_Suzuka_MotopiaCoaster")
    # 72 m wide undulating double-hill steel coaster track + A-frame tubular supports
    n_pts = 28
    span_x = 7200.0
    rail_pts: list[tuple[float, float, float]] = []
    for i in range(n_pts):
        u = i / float(n_pts - 1)
        x = (u - 0.5) * span_x
        y = 320.0 * math.sin(u * math.pi * 2.0)
        # Classic twin-crest coaster silhouette peaking at 29 m & 21 m
        z = 520.0 + 2350.0 * (math.sin(u * math.pi) ** 1.3) * (0.72 + 0.36 * math.cos(u * math.pi * 3.0))
        rail_pts.append((x, y, z))

    for i in range(n_pts - 1):
        p0, p1 = rail_pts[i], rail_pts[i + 1]
        # Twin tubular coaster rails + spine truss
        b.add_tube("SuzukaRed", (p0[0], p0[1] - 48.0, p0[2]), (p1[0], p1[1] - 48.0, p1[2]), 11.0, segs=6)
        b.add_tube("SuzukaRed", (p0[0], p0[1] + 48.0, p0[2]), (p1[0], p1[1] + 48.0, p1[2]), 11.0, segs=6)
        b.add_tube("GalvSteel", (p0[0], p0[1], p0[2] - 58.0), (p1[0], p1[1], p1[2] - 58.0), 14.0, segs=6)
        if i % 3 == 1:
            # Grounded white/galvanized A-frame coaster support pylon (embeds -250 cm!)
            b.add_tube("Cladding", (p0[0], p0[1] - 260.0, -250.0), (p0[0], p0[1] - 24.0, p0[2] - 52.0), 22.0, segs=6)
            b.add_tube("Cladding", (p0[0], p0[1] + 260.0, -250.0), (p0[0], p0[1] + 24.0, p0[2] - 52.0), 22.0, segs=6)

    # Adjacent Suzuka Circuit Hotel mid-rise block (+Y behind coaster)
    b.add_beveled_box("Cladding", -1400.0, +1650.0, 920.0, 3200.0, 1100.0, 2100.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("ArchGlass", -1400.0, +1092.0, 1020.0, 2860.0, 18.0, 1450.0, 1.2)
    b.add_beveled_box("RoofMetal", -1400.0, +1650.0, 1995.0, 3300.0, 1180.0, 68.0, BEVEL_STEEL_CM)
    b.add_beveled_box("SuzukaRed", -1400.0, +1055.0, 1995.0, 3310.0, 18.0, 44.0, 1.0)
    return b


# ==============================================================================
# WAVE 2 — MONZA GP HERO LANDMARKS (Iconic Cantilevered Podium & Park Perimeter Wall)
# ==============================================================================
def build_monza_podium() -> ArchMeshBuilder:
    """Iconic Autodromo Nazionale Monza Cantilevered Main Straight F1 Podium!
    Support tower sits strictly behind pit wall (Y >= +180 cm in OBJ -> -Y behind wall in UE).
    Dramatic circular/aerodynamic cantilevered terrace projects trackward (-Y in OBJ = +Y in UE)
    at Z = 655 cm (strictly >= 620 cm clearance above pit lane / track edge!)."""
    b = ArchMeshBuilder("SM_ArchKit_Monza_Podium")
    # 1. Rear concrete/steel structural anchor core behind pit wall (Y = +220..+920 cm, embeds -120 cm)
    b.add_beveled_box("Concrete", 0.0, +560.0, 380.0, 1180.0, 680.0, 1020.0, BEVEL_CONCRETE_CM)
    _add_trim_panel(b, "TrimWeathered", "concrete_formwork", 0.0, +216.0, 380.0, 1080.0, 860.0, u_repeat=3.0, face_neg_y=True)
    # 2. Heavy twin cantilevered tapered steel box girders extending forward to Y = -920 cm at Z = 655 cm!
    for gx in (-280.0, +280.0):
        b.add_beveled_box("DarkSteel", gx, -180.0, 685.0, 64.0, 1480.0, 72.0, BEVEL_STEEL_CM)
        # Diagonal tension brace struts back to rear core
        b.add_tube("DarkSteel", (gx, +220.0, 410.0), (gx, -560.0, 660.0), 16.0, segs=8)

    # 3. Signature Monza Curved Semi-Circular Podium Viewing Deck (Z = 720 cm, projecting over straight edge!)
    deck_r = 660.0
    deck_cy = -360.0
    segs = 14
    for i in range(segs):
        a0 = math.pi + math.pi * (i / float(segs))  # pi .. 2*pi -> negative Y semicircle!
        a1 = math.pi + math.pi * ((i + 1) / float(segs))
        p0 = (math.cos(a0) * deck_r, deck_cy + math.sin(a0) * deck_r)
        p1 = (math.cos(a1) * deck_r, deck_cy + math.sin(a1) * deck_r)
        # Wedge floor & soffit ceiling
        b.add_tri("Concrete", (0.0, deck_cy, 742.0), (p1[0], p1[1], 742.0), (p0[0], p0[1], 742.0))
        b.add_tri("DarkSteel", (0.0, deck_cy, 688.0), (p0[0], p0[1], 688.0), (p1[0], p1[1], 688.0))
        # Outer rim Tricolore fascia & tempered glass balustrade + top stainless handrail!
        b.add_quad("DarkSteel", (p0[0], p0[1], 688.0), (p1[0], p1[1], 688.0), (p1[0], p1[1], 748.0), (p0[0], p0[1], 748.0))
        band_mat = "MonzaGreen" if i < 5 else ("Cladding" if i < 9 else "MonzaRosso")
        b.add_quad(band_mat, (p0[0] * 1.01, deck_cy + math.sin(a0) * deck_r * 1.01, 712.0),
                   (p1[0] * 1.01, deck_cy + math.sin(a1) * deck_r * 1.01, 712.0),
                   (p1[0] * 1.01, deck_cy + math.sin(a1) * deck_r * 1.01, 748.0),
                   (p0[0] * 1.01, deck_cy + math.sin(a0) * deck_r * 1.01, 748.0))
        b.add_quad("ArchGlass", (p0[0] * 0.96, deck_cy + math.sin(a0) * deck_r * 0.96, 748.0),
                   (p1[0] * 0.96, deck_cy + math.sin(a1) * deck_r * 0.96, 748.0),
                   (p1[0] * 0.96, deck_cy + math.sin(a1) * deck_r * 0.96, 862.0),
                   (p0[0] * 0.96, deck_cy + math.sin(a0) * deck_r * 0.96, 862.0))
        b.add_tube("GalvSteel", (p0[0] * 0.96, deck_cy + math.sin(a0) * deck_r * 0.96, 864.0),
                   (p1[0] * 0.96, deck_cy + math.sin(a1) * deck_r * 0.96, 864.0), 3.2, segs=6)

    # 4. Podium 1st/2nd/3rd winner blocks + cantilevered canopy wing roof + illuminated underside soffit bar!
    b.add_beveled_box("Cladding", 0.0, deck_cy - 180.0, 795.0, 125.0, 105.0, 105.0, 1.8)
    b.add_beveled_box("Cladding", -145.0, deck_cy - 180.0, 778.0, 120.0, 100.0, 72.0, 1.8)
    b.add_beveled_box("Cladding", +145.0, deck_cy - 180.0, 768.0, 120.0, 100.0, 52.0, 1.8)
    b.add_beveled_box("CeilingLightEmis", 0.0, deck_cy - 120.0, 684.0, 540.0, 180.0, 6.0, 0.5)
    # Swept aerodynamic Monza podium roof canopy
    b.add_beveled_box("RoofMetal", 0.0, -210.0, 1135.0, 1420.0, 1340.0, 44.0, BEVEL_STEEL_CM, pitch_x_deg=-5.5)
    b.add_beveled_box("MonzaRosso", 0.0, -880.0, 1072.0, 1430.0, 22.0, 48.0, BEVEL_TRIM_CM)
    for rx in (-540.0, +540.0):
        b.add_tube("DarkSteel", (rx, +220.0, 745.0), (rx, -640.0, 1090.0), 12.0, segs=8)
    return b


def build_monza_park_wall() -> ArchMeshBuilder:
    """Historic Parco di Monza Weathered Lombardy Brick/Stone Estate Wall (16 m modular bay).
    Classic royal-park perimeter wall with stone piers, coping caps & recessed arched ironwork."""
    b = ArchMeshBuilder("SM_ArchKit_Monza_ParkWall")
    span_x = 1600.0
    # Continuous buried stone foundation footing (-90..+45 cm)
    b.add_beveled_box("Concrete", 0.0, 0.0, -22.0, span_x, 62.0, 135.0, BEVEL_CONCRETE_CM)
    # Weathered Lombardy brick main estate wall (Z = 40..275 cm)
    b.add_beveled_box("MonzaBrick", 0.0, 0.0, 158.0, span_x - 10.0, 42.0, 236.0, BEVEL_CONCRETE_CM)
    # Precast weathered limestone coping cap along wall crest
    b.add_beveled_box("Concrete", 0.0, 0.0, 286.0, span_x + 8.0, 56.0, 22.0, 2.2)
    # 5 Classical stone pilasters with pyramidal stone finials every 4.0 m
    for px in (-780.0, -390.0, 0.0, +390.0, +780.0):
        b.add_beveled_box("Concrete", px, 0.0, 148.0, 76.0, 74.0, 325.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box("Concrete", px, 0.0, 322.0, 92.0, 90.0, 26.0, 2.5)
        b.add_beveled_box("Concrete", px, 0.0, 344.0, 56.0, 56.0, 22.0, 4.0)
    return b


# ==============================================================================
# WAVE 3 — HORIZON ENCLOSURE & BIOME-CORRECT SKYLINE ASSETS
# (Strictly NoCollision, bCastShadow=false, bVisibleInRayTracing=false, bAffectDF=false!)
# ==============================================================================
def build_skyline_broadleaf_tree_wall() -> ArchMeshBuilder:
    """56 m wide x 20 m tall 100% BROADLEAF woodland skyline wall (ZERO conifers!).
    Fixes Monza Lombardy parkland conifer contamination & gives Silverstone authentic English oak/beech horizons."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_BroadleafTreeWall")
    rng = random.Random(91088)
    for i in range(16):
        u = -1.0 + 2.0 * (i / 15.0)
        cx = u * 2680.0 + rng.uniform(-110.0, 110.0)
        cy = rng.uniform(-340.0, 340.0)
        h_total = rng.uniform(1220.0, 2020.0)
        r_base = rng.uniform(310.0, 510.0)
        b.add_tube("SkylineBark", (cx, cy, -240.0), (cx, cy, h_total * 0.44), r_base * 0.14, segs=5)
        # Multi-lobed organic faceted oak/beech broadleaf crown (2 stacked offset ruffled polygons)
        z_lo = h_total * 0.30
        z_mid = h_total * 0.68
        z_hi = h_total * (0.94 + rng.uniform(-0.06, 0.08))
        segs = 7
        ph = rng.uniform(0.0, 6.283)
        ring_lo, ring_mid = [], []
        for si in range(segs):
            a = 2.0 * math.pi * si / segs + ph
            rl = r_base * rng.uniform(0.76, 1.24)
            rm = r_base * rng.uniform(0.70, 1.16)
            ring_lo.append((cx + math.cos(a) * rl, cy + math.sin(a) * rl, z_lo + rng.uniform(-65.0, 65.0)))
            ring_mid.append((cx + math.cos(a + 0.28) * rm, cy + math.sin(a + 0.28) * rm, z_mid + rng.uniform(-70.0, 85.0)))
        crown_top = (cx + rng.uniform(-90.0, 90.0), cy + rng.uniform(-90.0, 90.0), z_hi)
        for si in range(segs):
            sn = (si + 1) % segs
            b.add_quad("SkylineBroadleaf", ring_lo[si], ring_lo[sn], ring_mid[sn], ring_mid[si])
            b.add_tri("SkylineBroadleaf", ring_mid[si], ring_mid[sn], crown_top)
    return b


def _ridge_hash2(ix: int, iy: int, seed: int) -> float:
    h = (ix * 374761393 + iy * 668265263 + seed * 1442695041) & 0xFFFFFFFF
    h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
    h = (h ^ (h >> 16)) & 0xFFFFFFFF
    return (h & 0x00FFFFFF) / float(0x01000000)


def _ridge_vnoise(x: float, y: float, seed: int) -> float:
    ix = math.floor(x)
    iy = math.floor(y)
    fx = x - ix
    fy = y - iy
    fx = fx * fx * (3.0 - 2.0 * fx)
    fy = fy * fy * (3.0 - 2.0 * fy)
    n00 = _ridge_hash2(ix, iy, seed)
    n10 = _ridge_hash2(ix + 1, iy, seed)
    n01 = _ridge_hash2(ix, iy + 1, seed)
    n11 = _ridge_hash2(ix + 1, iy + 1, seed)
    a = n00 + (n10 - n00) * fx
    b = n01 + (n11 - n01) * fx
    return a + (b - a) * fy


def _ridged_multifractal(x: float, y: float, seed: int, octaves: int = 5, gain: float = 1.95) -> float:
    """Deterministic Musgrave ridged multifractal terrain relief in [0..1]."""
    val = 0.0
    amp = 0.55
    freq = 1.0
    weight = 1.0
    norm = 0.0
    for oi in range(octaves):
        # Rotate each octave to eliminate axis-aligned grid artifacts
        rx = x * freq * 0.80 - y * freq * 0.60
        ry = x * freq * 0.60 + y * freq * 0.80
        n = _ridge_vnoise(rx + oi * 17.3, ry + oi * 31.7, seed + oi * 193)
        sig = 1.0 - abs(n * 2.0 - 1.0)
        sig = sig * sig * weight
        weight = max(0.20, min(1.0, sig * gain))
        val += sig * amp
        norm += amp
        freq *= 2.07
        amp *= 0.48
    return val / max(norm, 1e-6)


def _fbm_terrain(x: float, y: float, seed: int, octaves: int = 4) -> float:
    val = 0.0
    amp = 0.5
    freq = 1.0
    norm = 0.0
    for oi in range(octaves):
        rx = x * freq * 0.866 - y * freq * 0.50
        ry = x * freq * 0.50 + y * freq * 0.866
        val += _ridge_vnoise(rx + oi * 11.1, ry - oi * 23.4, seed + oi * 97) * amp
        norm += amp
        freq *= 2.03
        amp *= 0.50
    return val / max(norm, 1e-6)


def _build_mountain_ridge(
    name: str,
    mat: str,
    width_cm: float,
    depth_cm: float,
    height_cm: float,
    skirt_z_cm: float,
    seed: int,
    sharpness: float = 1.0,
    crag_strength: float = 0.55,
    gully_strength: float = 0.30,
) -> ArchMeshBuilder:
    """P0-2A: Nanite-enabled eroded multi-octave ridged-multifractal alpine/foothill massif
    (~9,000 tris, asymmetric multi-peak skyline, branching geological spurs, eroded runoff gullies,
    and deep sunk valley skirt eliminating flat horizon seams)."""
    b = ArchMeshBuilder(name)
    rng = random.Random(seed)
    nx, ny = 96, 48
    p1 = rng.uniform(0.0, 6.28)
    p2 = rng.uniform(0.0, 6.28)
    # 4 asymmetric natural peaks/saddles along the massif spine (zero symmetric cones)
    peaks = [
        (-0.62 + rng.uniform(-0.08, 0.08), rng.uniform(0.58, 0.82), rng.uniform(0.24, 0.34)),
        (-0.18 + rng.uniform(-0.10, 0.10), rng.uniform(0.84, 1.04), rng.uniform(0.26, 0.38)),
        (+0.28 + rng.uniform(-0.10, 0.10), rng.uniform(0.74, 0.96), rng.uniform(0.25, 0.36)),
        (+0.66 + rng.uniform(-0.08, 0.08), rng.uniform(0.52, 0.76), rng.uniform(0.22, 0.32)),
    ]
    grid: list[list[tuple[float, float, float]]] = []
    for iy in range(ny):
        vy = (iy / float(ny - 1)) * 2.0 - 1.0
        row = []
        for ix in range(nx):
            ux = (ix / float(nx - 1)) * 2.0 - 1.0
            px = ux * (width_cm * 0.5)
            py = vy * (depth_cm * 0.5)

            # Winding geological crestline spine in Y
            spine_y = 0.18 * math.sin(ux * 2.9 + p1) + 0.09 * math.cos(ux * 5.7 + p2)
            # Smooth overlapping X envelope so neighboring massifs interlock seamlessly
            env_x = max(0.0, 1.0 - (ux * ux) ** 1.35) ** 0.72
            dy_spine = (vy - spine_y) / max(0.45, 1.0 - abs(spine_y) * 0.45)
            env_y = max(0.0, 1.0 - min(1.0, dy_spine * dy_spine)) ** (0.95 * sharpness)

            # Multi-peak ridge skyline profile (natural saddles/cols between asymmetric summits)
            skyline = 0.24
            for pcx, ph, pw in peaks:
                d = (ux - pcx) / pw
                skyline = max(skyline, ph * math.exp(-d * d * 1.15))

            # Domain-warped world-scale coordinates for geological strata & branching spurs
            wx = ux * 3.2 + 0.35 * (_fbm_terrain(ux * 2.4, vy * 2.4, seed + 19, 3) - 0.5)
            wy = vy * 2.6 + 0.35 * (_fbm_terrain(ux * 2.4 + 5.1, vy * 2.4 - 3.7, seed + 41, 3) - 0.5)

            ridge_hi = _ridged_multifractal(wx, wy, seed + 101, octaves=5, gain=2.0)
            broad_fbm = _fbm_terrain(wx * 0.75, wy * 0.75, seed + 211, octaves=4)

            # Transverse descending spurs & eroded dendritic drainage gullies along flanks
            flank_dist = abs(vy - spine_y)
            spur_coord_x = ux * 7.8 + 0.55 * (broad_fbm - 0.5)
            spur_coord_y = flank_dist * 2.2
            gully_noise = _ridged_multifractal(spur_coord_x, spur_coord_y, seed + 307, octaves=4, gain=1.85)
            # Carve gullies deepest along mid-flanks, tapering near summits and outer skirts
            flank_mask = max(0.0, min(1.0, flank_dist * 2.4)) * env_x * env_y
            gully_carve = (1.0 - gully_noise) * gully_strength * flank_mask

            # Combine base multi-peak silhouette + ridged alpine crags + eroded flanks
            relief = (
                skyline * (0.64 + 0.36 * broad_fbm)
                + (ridge_hi - 0.38) * crag_strength * (0.35 + 0.65 * skyline)
                - gully_carve
            )
            relief = max(0.0, relief)
            pz = skirt_z_cm + (height_cm - skirt_z_cm) * (env_x * env_y) * relief
            # Push outermost boundary ring cleanly below outer terrain skirt (zero floating seam)
            if ix == 0 or ix == nx - 1 or iy == 0 or iy == ny - 1:
                pz = skirt_z_cm
            row.append((px, py, pz))
        grid.append(row)

    acc = [[[0.0, 0.0, 0.0] for _ in range(nx)] for _ in range(ny)]
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            p00, p10, p11, p01 = grid[iy][ix], grid[iy][ix + 1], grid[iy + 1][ix + 1], grid[iy + 1][ix]
            e1 = (p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2])
            e2 = (p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2])
            fnx = e1[1] * e2[2] - e1[2] * e2[1]
            fny = e1[2] * e2[0] - e1[0] * e2[2]
            fnz = e1[0] * e2[1] - e1[1] * e2[0]
            if fnz < 0:
                fnx, fny, fnz = -fnx, -fny, -fnz
            for jy, jx in ((iy, ix), (iy, ix + 1), (iy + 1, ix + 1), (iy + 1, ix)):
                acc[jy][jx][0] += fnx
                acc[jy][jx][1] += fny
                acc[jy][jx][2] += fnz
    nrm = []
    for iy in range(ny):
        nr = []
        for ix in range(nx):
            nxv, nyv, nzv = acc[iy][ix]
            ln = math.sqrt(nxv * nxv + nyv * nyv + nzv * nzv) + 1e-8
            nr.append((nxv / ln, nyv / ln, nzv / ln))
        nrm.append(nr)
    for iy in range(ny - 1):
        for ix in range(nx - 1):
            b.add_quad(
                mat, grid[iy][ix], grid[iy][ix + 1], grid[iy + 1][ix + 1], grid[iy + 1][ix],
                n0=nrm[iy][ix], n1=nrm[iy][ix + 1], n2=nrm[iy + 1][ix + 1], n3=nrm[iy + 1][ix],
            )
    return b


def build_skyline_belgian_chalet_cluster() -> ArchMeshBuilder:
    """Low-poly Francorchamps village silhouette (3 grouped slate-roof Ardennes houses)."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_BelgianChalet")
    houses = [
        (-1350.0, -180.0, 1150.0, 820.0, 620.0, 960.0),
        (  120.0, +240.0, 1380.0, 900.0, 680.0, 1080.0),
        (+1560.0, -120.0, 1040.0, 780.0, 560.0, 890.0),
    ]
    for cx, cy, w, d, wall_h, ridge_h in houses:
        b.add_beveled_box("TrimWarm", cx, cy, wall_h * 0.5 - 120.0, w, d, wall_h + 240.0, 2.0)
        roof_prof = [(-d * 0.54, wall_h), (0.0, ridge_h), (+d * 0.54, wall_h), (+d * 0.54, wall_h - 24.0), (-d * 0.54, wall_h - 24.0)]
        b.add_extruded_profile("ArdennesSlate", [(cy + py, pz) for py, pz in roof_prof], cx - w * 0.54, cx + w * 0.54, closed=True, cap_ends=True)
    return b


def build_skyline_ise_bay_water() -> ArchMeshBuilder:
    """Broad coastal Ise Bay horizon plane east of Suzuka (2.6 km x 1.2 km gentle flat sheet)."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_IseBayWater")
    w, d = 260000.0, 120000.0
    nx, ny = 8, 4
    for iy in range(ny):
        y0 = -d * 0.5 + d * iy / ny
        y1 = -d * 0.5 + d * (iy + 1) / ny
        for ix in range(nx):
            x0 = -w * 0.5 + w * ix / nx
            x1 = -w * 0.5 + w * (ix + 1) / nx
            b.add_quad(
                "SkylineIseBay",
                (x0, y0, 0.0), (x1, y0, 0.0), (x1, y1, 0.0), (x0, y1, 0.0),
                n0=(0.0, 0.0, 1.0), n1=(0.0, 0.0, 1.0), n2=(0.0, 0.0, 1.0), n3=(0.0, 0.0, 1.0),
            )
    return b


def build_skyline_suzuka_city() -> ArchMeshBuilder:
    """Low-poly east Suzuka urban/industrial skyline cluster."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_SuzukaCity")
    rng = random.Random(5809)
    for i in range(11):
        cx = -5200.0 + i * 1040.0 + rng.uniform(-180.0, 180.0)
        cy = rng.uniform(-900.0, 900.0)
        bw = rng.uniform(720.0, 1380.0)
        bd = rng.uniform(620.0, 1100.0)
        bh = rng.uniform(900.0, 2650.0)
        mat = "Cladding" if i % 3 != 0 else "Concrete"
        b.add_beveled_box(mat, cx, cy, bh * 0.5 - 240.0, bw, bd, bh + 480.0, 2.0)
        b.add_beveled_box("RoofMetal", cx, cy, bh + 20.0, bw + 30.0, bd + 30.0, 38.0, 1.5)
    return b


def build_skyline_tech_park() -> ArchMeshBuilder:
    """Low-poly Silverstone Park modern motorsport technology campus cluster."""
    b = ArchMeshBuilder("SM_ArchKit_Skyline_TechPark")
    units = [
        (-2800.0, -320.0, 2600.0, 1450.0, 760.0),
        (  250.0, +420.0, 3100.0, 1600.0, 880.0),
        (+3300.0, -180.0, 2400.0, 1350.0, 720.0),
    ]
    for cx, cy, w, d, h in units:
        b.add_beveled_box("Cladding", cx, cy, h * 0.5 - 120.0, w, d, h + 240.0, 2.5)
        b.add_beveled_box("SilverstoneGlass", cx, cy - d * 0.5 - 6.0, h * 0.52, w - 340.0, 14.0, h * 0.44, 1.0)
        b.add_beveled_box("RoofMetal", cx, cy, h + 18.0, w + 80.0, d + 80.0, 42.0, 2.0)
        b.add_beveled_box("SilverstoneRed", cx, cy - d * 0.5 - 42.0, h + 16.0, w + 86.0, 14.0, 28.0, 1.0)
    return b


def main() -> None:
    print(f"Building Track 3.0 Waves 2 & 3 assets -> {OUT}", flush=True)
    builders: list[tuple[str, ArchMeshBuilder]] = [
        # Wave 2 Shared & Circuit Hero Landmarks
        ("SM_ArchKit_FIA_FloodlightMast", build_floodlight_mast()),
        ("SM_ArchKit_FIA_PedestrianBridge", build_pedestrian_bridge()),
        ("SM_ArchKit_Silverstone_BRDCClubhouse", build_silverstone_brdc_clubhouse()),
        ("SM_ArchKit_Silverstone_MaggottsStand", build_silverstone_maggotts_stand()),
        ("SM_ArchKit_Spa_EauRougeChalet", build_spa_eau_rouge_chalet()),
        ("SM_ArchKit_Spa_PaddockTower", build_spa_paddock_tower()),
        ("SM_ArchKit_Suzuka_DunlopArch", build_suzuka_dunlop_arch()),
        ("SM_ArchKit_Suzuka_MotopiaCoaster", build_suzuka_motopia_coaster()),
        ("SM_ArchKit_Monza_Podium", build_monza_podium()),
        ("SM_ArchKit_Monza_ParkWall", build_monza_park_wall()),
        # Wave 3 Horizon Enclosure & Biome-Correct Skylines
        ("SM_ArchKit_Skyline_BroadleafTreeWall", build_skyline_broadleaf_tree_wall()),
        (
            "SM_ArchKit_Skyline_ArdennesRidge",
            _build_mountain_ridge("SM_ArchKit_Skyline_ArdennesRidge", "SkylineArdennes", 76000.0, 34000.0, 14800.0, -5600.0, 70091, sharpness=0.82, crag_strength=0.42, gully_strength=0.34),
        ),
        ("SM_ArchKit_Skyline_BelgianChalet", build_skyline_belgian_chalet_cluster()),
        (
            "SM_ArchKit_Skyline_SuzukaMountain",
            _build_mountain_ridge("SM_ArchKit_Skyline_SuzukaMountain", "SkylineSuzukaMtn", 88000.0, 38000.0, 19500.0, -5800.0, 58092, sharpness=0.92, crag_strength=0.68, gully_strength=0.38),
        ),
        ("SM_ArchKit_Skyline_IseBayWater", build_skyline_ise_bay_water()),
        ("SM_ArchKit_Skyline_SuzukaCity", build_skyline_suzuka_city()),
        ("SM_ArchKit_Skyline_TechPark", build_skyline_tech_park()),
        (
            "SM_ArchKit_Skyline_BrianzaRidge",
            _build_mountain_ridge("SM_ArchKit_Skyline_BrianzaRidge", "SkylineBrianza", 84000.0, 34000.0, 14200.0, -5200.0, 57931, sharpness=0.96, crag_strength=0.72, gully_strength=0.36),
        ),
    ]
    total_tris = 0
    for name, builder in builders:
        rep = builder.save_obj(OUT / f"{name}.obj")
        total_tris += rep.triangle_count
        print(f"  {name:42s} tris={rep.triangle_count:6d} slots={rep.material_slots}")
    print(f"Done! Built {len(builders)} Track 3.0 meshes ({total_tris:,} total tris).")


if __name__ == "__main__":
    main()
