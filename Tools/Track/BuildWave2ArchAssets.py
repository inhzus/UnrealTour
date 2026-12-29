"""Build Track 1.0 Wave 2 TrackArchKit Beveled Landmarks, 3D Cliffs, Bridges,
Open Pit Garages, Individual-Seat Grandstands, Seated Spectator Clusters & 3D Barriers.

Uses Tools/Track/Kit/ArchMeshBuilder.py (true 26-face beveled solids, structural H-beams,
space-frame tubular trusses, arbitrary 2D cross-section extrusions).

Coordinate Convention (UE OBJ import maps OBJ (x, y, z) -> UE (x, -y, z)):
  - Front / Track-facing side of EVERY module faces -Y in OBJ (= +Y in UE!).
    * Left side of track (Side = -1): Yaw = TrackYaw       -> +Y faces toward track
    * Right side of track (Side = +1): Yaw = TrackYaw + 180 -> +Y faces toward track
  - Along-track length runs along X; height is Z-up (cm).

Outputs to Saved/Wave2ArchAssets/*.obj for Tools/Track/ImportWave2ArchAssets.py.

Run via:
    python Tools/Track/BuildWave2ArchAssets.py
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
    ARMCO_POST_PITCH_CM,
    ARMCO_WBEAM_HEIGHT_CM,
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    GARAGE_BAY_WIDTH_CM,
    GARAGE_CLEAR_HEIGHT_CM,
    GARAGE_DEPTH_CM,
    HANDRAIL_HEIGHT_CM,
    HANDRAIL_RADIUS_CM,
    SEAT_PITCH_CM,
    SEAT_ROW_DEPTH_CM,
    SEAT_ROW_RISE_CM,
    ArchMeshBuilder,
)

OUT = ROOT / "Saved" / "Wave2ArchAssets"
OUT.mkdir(parents=True, exist_ok=True)


# ==============================================================================
# Shared Wave 2 Helper Builders (front faces -Y in OBJ = +Y in UE!)
# ==============================================================================
def build_seated_spectator_cluster(
    name: str,
    crowd_mat: str,
    cap_mat: str,
    *,
    seat_count: int = 10,
    occupancy: float = 0.78,
    seed: int = 470,
    pitch_cm: float = SEAT_PITCH_CM,
) -> ArchMeshBuilder:
    """Low-overhead seated spectator row cluster facing -Y in OBJ (= +Y in UE).
    Designed for Nanite ISM instancing with bCastShadow=false and zero WPO!
    """
    b = ArchMeshBuilder(name)
    for i in range(seat_count):
        h1 = ((i * 2654435761 + seed * 374761393) & 0xFFFF) / 65535.0
        if h1 > occupancy:
            continue
        h2 = (((i + 13) * 2246822519 + seed * 668265263) & 0xFFFF) / 65535.0
        sx = (i - (seat_count - 1) * 0.5) * pitch_cm + (h2 - 0.5) * 4.5
        lean_deg = (h1 - 0.5) * 14.0
        yaw_deg = (h2 - 0.5) * 22.0
        sc = 0.90 + 0.18 * h2

        # Seated legs/jeans projecting toward -Y (track side)
        b.add_beveled_box("CrowdPants", sx, -12.0, 26.0, 30.0, 36.0, 16.0, 2.2, yaw_z_deg=yaw_deg)
        # Lower shins
        b.add_beveled_box("CrowdPants", sx, -26.0, 12.0, 26.0, 12.0, 24.0, 1.8, yaw_z_deg=yaw_deg)
        # Torso / team jacket (uses circuit Crowd material with PerInstanceRandom + Pos hash!)
        b.add_beveled_box(crowd_mat, sx, +4.0, 30.0 + 28.0 * sc, 36.0 * sc, 21.0, 48.0 * sc, 3.8, pitch_x_deg=lean_deg, yaw_z_deg=yaw_deg)
        # Arms
        b.add_beveled_box(crowd_mat, sx - 20.0 * sc, -2.0, 30.0 + 20.0 * sc, 10.0, 24.0, 24.0, 2.0, yaw_z_deg=yaw_deg)
        b.add_beveled_box(crowd_mat, sx + 20.0 * sc, -2.0, 30.0 + 20.0 * sc, 10.0, 24.0, 24.0, 2.0, yaw_z_deg=yaw_deg)
        # Head + motorsport cap on ~58% of spectators
        head_z = 30.0 + 62.0 * sc
        b.add_beveled_box("CrowdSkin", sx, +2.0, head_z, 16.5, 18.0, 20.0, 4.2, yaw_z_deg=yaw_deg)
        if h2 > 0.42:
            b.add_beveled_box(cap_mat, sx, -2.0, head_z + 10.0, 17.5, 22.0, 7.0, 1.8, yaw_z_deg=yaw_deg)
    return b


def build_open_pit_garage_bay(
    name: str,
    accent_mat: str,
    glass_mat: str,
    *,
    with_upper_vip: bool = False,
    with_overhead_boom: bool = True,
    shutter_open_frac: float = 0.84,
) -> ArchMeshBuilder:
    """True 6.0 m x 6.0 m open-depth FIA pit garage bay (front faces -Y in OBJ = +Y in UE!)."""
    b = ArchMeshBuilder(name)
    w = GARAGE_BAY_WIDTH_CM
    d = GARAGE_DEPTH_CM
    h = GARAGE_CLEAR_HEIGHT_CM + 68.0  # 458 cm ground floor

    # 1. Epoxy concrete garage floor + rear wall (extends +Y into building interior)
    b.add_beveled_box("Concrete", 0.0, +d * 0.5, 6.0, w, d + 20.0, 12.0, BEVEL_CONCRETE_CM * 0.5)
    b.add_beveled_box("Concrete", 0.0, +d, h * 0.5, w, 28.0, h, BEVEL_CONCRETE_CM)

    # 2. Beveled front structural concrete piers & side partition walls + roller-shutter guide rails
    for sgn in (-1.0, 1.0):
        px = sgn * (w * 0.5 - 24.0)
        b.add_beveled_box("Concrete", px, +20.0, h * 0.5, 48.0, 56.0, h, BEVEL_CONCRETE_CM)
        b.add_beveled_box("Cladding", sgn * (w * 0.5 - 10.0), +d * 0.5, h * 0.5, 20.0, d, h, BEVEL_STEEL_CM)
        b.add_beveled_box("GalvSteel", sgn * (w * 0.5 - 52.0), +8.0, GARAGE_CLEAR_HEIGHT_CM * 0.5, 10.0, 14.0, GARAGE_CLEAR_HEIGHT_CM, 1.0)

    # 3. Structural lintel header + half-open ribbed roller shutter + circuit accent trim
    b.add_beveled_box("Concrete", 0.0, +24.0, GARAGE_CLEAR_HEIGHT_CM + 34.0, w, 64.0, 68.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box(accent_mat, 0.0, -10.0, GARAGE_CLEAR_HEIGHT_CM + 46.0, w - 16.0, 14.0, 24.0, BEVEL_TRIM_CM)
    shutter_drop = max(32.0, GARAGE_CLEAR_HEIGHT_CM * (1.0 - shutter_open_frac))
    b.add_beveled_box("DarkSteel", 0.0, +14.0, GARAGE_CLEAR_HEIGHT_CM - shutter_drop * 0.5, w - 104.0, 12.0, shutter_drop, BEVEL_TRIM_CM)
    # Horizontal shutter slats
    for slat_i in range(max(2, int(shutter_drop // 22.0))):
        sz = GARAGE_CLEAR_HEIGHT_CM - 12.0 - slat_i * 22.0
        b.add_beveled_box("GalvSteel", 0.0, +7.0, sz, w - 108.0, 4.0, 6.0, 0.6)

    # 4. Ceiling slab + 3 illuminated cool-white LED ceiling troughs inside the open garage!
    b.add_beveled_box("Concrete", 0.0, +d * 0.5, h - 8.0, w, d, 16.0, BEVEL_CONCRETE_CM * 0.5)
    for ly in (+150.0, +330.0, +500.0):
        b.add_beveled_box("DarkSteel", 0.0, ly, h - 22.0, w - 150.0, 38.0, 12.0, 1.0)
        b.add_beveled_box("CeilingLightEmis", 0.0, ly, h - 29.0, w - 170.0, 26.0, 4.0, 0.5)

    # 5. Realistic interior furnishing: rear tool cabinets, workbench, telemetry cart & stacked tyre rack
    b.add_beveled_box(accent_mat, -135.0, +d - 58.0, 56.0, 210.0, 72.0, 104.0, BEVEL_TRIM_CM)
    b.add_beveled_box("DarkSteel", +125.0, +d - 54.0, 52.0, 220.0, 68.0, 96.0, BEVEL_TRIM_CM)
    b.add_beveled_box("GalvSteel", +125.0, +d - 54.0, 102.0, 224.0, 72.0, 6.0, 0.8)
    # Tyre warmer rack + tyres along left interior wall
    b.add_beveled_box("DarkSteel", -w * 0.5 + 48.0, +300.0, 92.0, 56.0, 210.0, 176.0, BEVEL_TRIM_CM)
    for ty in (+225.0, +275.0, +325.0, +375.0):
        b.add_tube("RubberPad", (-w * 0.5 + 48.0, ty, 38.0), (-w * 0.5 + 48.0, ty, 98.0), 21.0, segs=10)
        b.add_tube("RubberPad", (-w * 0.5 + 48.0, ty, 112.0), (-w * 0.5 + 48.0, ty, 168.0), 21.0, segs=10)

    # 6. Overhead cantilever wheel-gun pit gantry boom extending toward pit box (-Y in OBJ = +Y in UE!)
    if with_overhead_boom:
        b.add_tube("DarkSteel", (0.0, -6.0, GARAGE_CLEAR_HEIGHT_CM + 18.0), (0.0, -340.0, GARAGE_CLEAR_HEIGHT_CM + 14.0), 8.0, segs=8)
        b.add_tube("GalvSteel", (0.0, -6.0, GARAGE_CLEAR_HEIGHT_CM + 54.0), (0.0, -295.0, GARAGE_CLEAR_HEIGHT_CM + 16.0), 4.2, segs=6)
        for hy in (-175.0, -315.0):
            b.add_tube(accent_mat, (0.0, hy, GARAGE_CLEAR_HEIGHT_CM + 14.0), (0.0, hy, GARAGE_CLEAR_HEIGHT_CM - 68.0), 2.5, segs=6)

    # 7. Optional upper VIP curtain-wall glass bay
    if with_upper_vip:
        vip_h = 370.0
        vip_z0 = h
        b.add_beveled_box("Concrete", 0.0, -35.0, vip_z0 + 18.0, w, d + 140.0, 36.0, BEVEL_CONCRETE_CM)
        b.add_tube("GalvSteel", (-w * 0.49, -98.0, vip_z0 + HANDRAIL_HEIGHT_CM), (w * 0.49, -98.0, vip_z0 + HANDRAIL_HEIGHT_CM), HANDRAIL_RADIUS_CM)
        b.add_beveled_box(glass_mat, 0.0, +20.0, vip_z0 + 36.0 + vip_h * 0.5, w - 18.0, 16.0, vip_h - 12.0, BEVEL_TRIM_CM)
        roof_z = vip_z0 + 36.0 + vip_h
        b.add_beveled_box("RoofMetal", 0.0, -18.0, roof_z + 24.0, w + 8.0, d + 150.0, 48.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box(accent_mat, 0.0, -98.0, roof_z + 30.0, w + 12.0, 16.0, 58.0, BEVEL_TRIM_CM)
    return b


# ==============================================================================
# 1. SILVERSTONE GP WAVE 2 ASSETS (Hilton Balconies + Wing Garages + Pit Wall + Stands)
# ==============================================================================
def build_silverstone_assets() -> list[tuple[str, ArchMeshBuilder]]:
    out: list[tuple[str, ArchMeshBuilder]] = []

    # 1A. Hilton Garden Inn 5-Story Beveled Balcony, Sunshade Louvre & Glass Balustrade Facade Bay (24 m wide)
    #     Mounts cleanly onto L23's Hamilton Straight track-facing facade (front faces -Y in OBJ = +Y in UE!)
    hilton = ArchMeshBuilder("SM_ArchKit_Silverstone_HiltonBalcony")
    bay_w = 2400.0
    # Vertical precast architectural fin pilasters framing 6 hotel room bays (4.0 m pitch)
    for i in range(7):
        px = -bay_w * 0.5 + i * 400.0
        hilton.add_beveled_box("HiltonFacade", px, -18.0, 1340.0, 38.0, 56.0, 1820.0, BEVEL_CONCRETE_CM)
    # 5 upper hotel floors (Z = 560, 910, 1260, 1610, 1960 cm): cantilevered balcony slabs + glass railings + brushed fascia!
    for f_idx in range(5):
        fz = 560.0 + f_idx * 350.0
        # Cantilevered beveled concrete balcony slab projecting 145 cm toward Hamilton Straight
        hilton.add_beveled_box("Concrete", 0.0, -68.0, fz, bay_w + 18.0, 152.0, 26.0, BEVEL_CONCRETE_CM)
        # Warm anodized champagne/dark-steel slab nose trim
        hilton.add_beveled_box("DarkSteel", 0.0, -144.0, fz, bay_w + 22.0, 10.0, 30.0, BEVEL_TRIM_CM)
        # Tempered glass balcony balustrade (mapped to Silverstone Parallax Glass) + stainless top rail
        hilton.add_beveled_box("SilverstoneGlass", 0.0, -138.0, fz + 64.0, bay_w - 16.0, 8.0, 102.0, 0.8)
        hilton.add_tube("GalvSteel", (-bay_w * 0.495, -138.0, fz + 116.0), (bay_w * 0.495, -138.0, fz + 116.0), 2.6, segs=6)
        # Room divider privacy fins & horizontal sunshade louvre hood over each floor's glazing
        for i in range(1, 6):
            dx = -bay_w * 0.5 + i * 400.0
            hilton.add_beveled_box("DarkSteel", dx, -76.0, fz + 120.0, 12.0, 128.0, 210.0, BEVEL_TRIM_CM)
        hilton.add_beveled_box("DarkSteel", 0.0, -64.0, fz + 312.0, bay_w - 12.0, 82.0, 10.0, BEVEL_TRIM_CM)
        # Back-set interior parallax curtain-wall glazing cleanly framing each hotel suite!
        hilton.add_beveled_box("SilverstoneGlass", 0.0, +12.0, fz + 165.0, bay_w - 36.0, 14.0, 305.0, BEVEL_TRIM_CM)
    # Rooftop parapet cornice & Hilton signature crimson accent trim band
    hilton.add_beveled_box("DarkSteel", 0.0, -52.0, 2290.0, bay_w + 28.0, 140.0, 56.0, BEVEL_STEEL_CM)
    hilton.add_beveled_box("SilverstoneRed", 0.0, -124.0, 2290.0, bay_w + 30.0, 12.0, 26.0, BEVEL_TRIM_CM)
    out.append(("SM_ArchKit_Silverstone_HiltonBalcony", hilton))

    # 1B. The Wing Open-Depth FIA Pit Garage Bay (6.0 m wide x 6.0 m deep)
    wing_bay = build_open_pit_garage_bay(
        "SM_ArchKit_Silverstone_WingGarageBay",
        "SilverstoneRed",
        "SilverstoneGlass",
        with_upper_vip=False,
        with_overhead_boom=True,
        shutter_open_frac=0.84,
    )
    out.append(("SM_ArchKit_Silverstone_WingGarageBay", wing_bay))

    # 1C. Silverstone L50 Pit Wall FIA Command Shelter (beveled carbon roof, glass windscreen, telemetry wall)
    pw = ArchMeshBuilder("SM_ArchKit_Silverstone_PitWallShelter")
    # Raised platform deck seated cleanly behind L50 pit wall
    pw.add_beveled_box("DarkSteel", 0.0, 0.0, 14.0, 540.0, 178.0, 28.0, BEVEL_STEEL_CM)
    # Track-facing (-Y in OBJ = +Y in UE) low armored pit-wall fascia with Silverstone crimson band
    pw.add_beveled_box("DarkSteel", 0.0, -82.0, 68.0, 532.0, 14.0, 96.0, BEVEL_STEEL_CM)
    pw.add_beveled_box("SilverstoneRed", 0.0, -90.0, 96.0, 526.0, 6.0, 20.0, BEVEL_TRIM_CM)
    # Sloped tempered glass wind-deflector screen across front of engineers' console
    pw.add_beveled_box("SilverstoneGlass", 0.0, -76.0, 156.0, 512.0, 8.0, 84.0, 0.8, pitch_x_deg=-12.0)
    # 4 corner structural tubular roof stanchions + rear rain-shield frame
    for sx in (-254.0, -84.0, +84.0, +254.0):
        pw.add_tube("DarkSteel", (sx, +74.0, 24.0), (sx, +74.0, 252.0), 4.6, segs=8)
        pw.add_tube("DarkSteel", (sx, -76.0, 114.0), (sx, -76.0, 246.0), 3.6, segs=6)
    # Telemetry desk + 5 angled engineer race-control monitors + 4 bucket seats
    pw.add_beveled_box("DarkSteel", 0.0, -44.0, 112.0, 508.0, 58.0, 8.0, BEVEL_TRIM_CM)
    for mx in (-192.0, -96.0, 0.0, +96.0, +192.0):
        pw.add_beveled_box("DarkSteel", mx, -60.0, 140.0, 74.0, 10.0, 42.0, 1.0)
        pw.add_beveled_box("CeilingLightEmis", mx, -54.0, 140.0, 66.0, 3.0, 34.0, 0.4)
    for cx in (-180.0, -60.0, +60.0, +180.0):
        pw.add_beveled_box("SilverstoneSeatCharcoal", cx, +22.0, 66.0, 46.0, 46.0, 10.0, 1.5)
        pw.add_beveled_box("SilverstoneSeatCharcoal", cx, +44.0, 106.0, 44.0, 10.0, 72.0, 1.5, pitch_x_deg=-8.0)
        pw.add_tube("GalvSteel", (cx, +22.0, 24.0), (cx, +22.0, 62.0), 4.2, segs=6)
    # Aerodynamic swept carbon cantilever roof wing + rain gutter fascia
    pw.add_beveled_box("DarkSteel", 0.0, -6.0, 256.0, 566.0, 212.0, 16.0, BEVEL_STEEL_CM, pitch_x_deg=-3.5)
    pw.add_beveled_box("SilverstoneRed", 0.0, -112.0, 250.0, 562.0, 8.0, 14.0, BEVEL_TRIM_CM)
    out.append(("SM_ArchKit_Silverstone_PitWallShelter", pw))

    # 1D. Silverstone Beveled Individual-Seat Grandstand Seating & Fascia Tier Bay (16 m wide, 8 rows)
    #     Overlays cleanly onto Silverstone L16/L46 & infield grandstands with individual molded folding seats!
    gs = ArchMeshBuilder("SM_ArchKit_Silverstone_GrandstandBay")
    bay_w = 1600.0
    num_rows = 8
    aisle_w = 140.0
    # Front concrete retaining fascia wall + Silverstone red trim + stainless safety rail
    gs.add_beveled_box("Concrete", 0.0, -45.0, 105.0, bay_w, 90.0, 210.0, BEVEL_CONCRETE_CM)
    gs.add_beveled_box("SilverstoneRed", 0.0, -92.0, 198.0, bay_w + 8.0, 14.0, 28.0, BEVEL_TRIM_CM)
    gs.add_tube("GalvSteel", (-bay_w * 0.49, -68.0, 312.0), (bay_w * 0.49, -68.0, 312.0), HANDRAIL_RADIUS_CM)
    for pi in range(8):
        px = -bay_w * 0.48 + (bay_w * 0.96) * pi / 7.0
        gs.add_tube("GalvSteel", (px, -68.0, 210.0), (px, -68.0, 312.0), HANDRAIL_RADIUS_CM * 0.8, segs=6)
    # 8 beveled risers + individual molded folding seats + stepped hazard-nosing central stair aisle
    for r in range(num_rows):
        ry = +r * SEAT_ROW_DEPTH_CM
        rz = 210.0 + r * SEAT_ROW_RISE_CM
        gs.add_beveled_box("Concrete", 0.0, ry + SEAT_ROW_DEPTH_CM * 0.5, rz - 16.0, bay_w, SEAT_ROW_DEPTH_CM + 4.0, 32.0, BEVEL_CONCRETE_CM * 0.7)
        gs.add_beveled_box("HazardYellow", 0.0, ry + 3.0, rz + 1.2, aisle_w - 8.0, 6.0, 2.4, 0.5)
        gs.add_beveled_box("Concrete", 0.0, ry + SEAT_ROW_DEPTH_CM * 0.25, rz - SEAT_ROW_RISE_CM * 0.5 - 8.0, aisle_w, 28.0, 17.5, BEVEL_TRIM_CM)
        seat_mat = "SilverstoneRed" if (r % 3 != 1) else "SilverstoneSeatCharcoal"
        for side in (-1.0, 1.0):
            x_in = aisle_w * 0.5 + 32.0
            x_out = bay_w * 0.5 - 32.0
            n_seats = int((x_out - x_in) // SEAT_PITCH_CM)
            for s in range(n_seats):
                sx = side * (x_in + (s + 0.5) * SEAT_PITCH_CM)
                sy = ry + SEAT_ROW_DEPTH_CM * 0.70
                sz = rz + 42.0
                gs.add_beveled_box(seat_mat, sx, sy + 10.0, sz + 16.0, 41.0, 6.5, 40.0, BEVEL_TRIM_CM, pitch_x_deg=+9.0)
                gs.add_beveled_box(seat_mat, sx, sy - 10.0, sz - 4.0, 40.0, 34.0, 6.0, BEVEL_TRIM_CM)
                gs.add_beveled_box("DarkSteel", sx, sy + 2.0, rz + 19.0, 8.0, 12.0, 36.0, 0.8)
    # Central aisle stainless handrail
    gs.add_tube("GalvSteel", (0.0, +24.0, 306.0), (0.0, +(num_rows - 1) * SEAT_ROW_DEPTH_CM + 36.0, 210.0 + num_rows * SEAT_ROW_RISE_CM + 54.0), HANDRAIL_RADIUS_CM, segs=6)
    out.append(("SM_ArchKit_Silverstone_GrandstandBay", gs))

    # 1E. Silverstone Seated Spectator Cluster (bCastShadow=false)
    out.append((
        "SM_ArchKit_Silverstone_SpectatorCluster",
        build_seated_spectator_cluster(
            "SM_ArchKit_Silverstone_SpectatorCluster",
            "SilverstoneCrowd", "SilverstoneRed",
            seat_count=10, occupancy=0.76, seed=101,
        ),
    ))
    return out


# ==============================================================================
# 2. SPA-FRANCORCHAMPS WAVE 2 ASSETS (3D Stratified Shale Cliffs + Gabion + Drain Stairs + Crowd)
# ==============================================================================
def _add_jagged_rock_chunk(
    b: ArchMeshBuilder, mat: str, rng: random.Random,
    cx: float, cy: float, cz: float,
    rx: float, ry: float, rz: float,
    dip_slope: float = 0.20,
) -> None:
    """Emit a smooth-normal organic Devonian shale rock outcrop/boulder (zero harsh flat facets)."""
    rings = 7
    segs = 12
    v_rings: list[list[tuple[float, float, float]]] = []
    n_rings: list[list[tuple[float, float, float]]] = []
    top_p = (cx + rng.uniform(-0.14, 0.14) * rx, cy + rng.uniform(-0.08, 0.16) * ry, cz + rz * rng.uniform(0.92, 1.06))
    bot_p = (cx + rng.uniform(-0.12, 0.12) * rx, cy + rng.uniform(-0.08, 0.14) * ry, cz - rz * rng.uniform(0.88, 1.04))
    ph_a = rng.uniform(0.0, 6.283)
    ph_b = rng.uniform(0.0, 6.283)
    for ri in range(rings):
        t = (ri + 1) / float(rings + 1)  # 0..1 top to bottom
        phi = t * math.pi
        sp = math.sin(phi)
        cp = math.cos(phi)
        strata_wave = 1.0 + 0.06 * math.sin(t * math.pi * 2.5 + ph_a)
        ring_pts: list[tuple[float, float, float]] = []
        ring_nrm: list[tuple[float, float, float]] = []
        for si in range(segs):
            ang = 2.0 * math.pi * si / float(segs)
            ca, sa = math.cos(ang), math.sin(ang)
            rad_mod = (
                0.96
                + 0.11 * math.sin(ang * 2.0 + ph_a)
                + 0.06 * math.cos(ang * 3.0 - t * 3.0 + ph_b)
            ) * strata_wave
            lx = ca * sp * rx * rad_mod
            ly = sa * sp * ry * (rad_mod * (1.06 if sa < 0.0 else 0.94))
            lz = cp * rz + lx * dip_slope * 0.25
            ring_pts.append((cx + lx, cy + ly, cz + lz))
            # Smooth outward ellipsoidal normal blended with gentle rock cleavage bias
            nx = lx / max(1.0, rx * rx)
            ny = ly / max(1.0, ry * ry)
            nz = (lz - lx * dip_slope * 0.25) / max(1.0, rz * rz)
            nl = math.sqrt(nx * nx + ny * ny + nz * nz) + 1e-8
            ring_nrm.append((nx / nl, ny / nl, nz / nl))
        v_rings.append(ring_pts)
        n_rings.append(ring_nrm)

    top_n = (0.0, 0.0, 1.0)
    bot_n = (0.0, 0.0, -1.0)
    for si in range(segs):
        sn = (si + 1) % segs
        b.add_tri(mat, top_p, v_rings[0][si], v_rings[0][sn], n0=top_n, n1=n_rings[0][si], n2=n_rings[0][sn])
    for ri in range(rings - 1):
        r0, r1 = v_rings[ri], v_rings[ri + 1]
        nr0, nr1 = n_rings[ri], n_rings[ri + 1]
        for si in range(segs):
            sn = (si + 1) % segs
            b.add_quad(mat, r0[si], r1[si], r1[sn], r0[sn],
                       n0=nr0[si], n1=nr1[si], n2=nr1[sn], n3=nr0[sn])
    last = v_rings[-1]
    nlast = n_rings[-1]
    for si in range(segs):
        sn = (si + 1) % segs
        b.add_tri(mat, bot_p, last[sn], last[si], n0=bot_n, n1=nlast[sn], n2=nlast[si])


def _build_shale_cliff_cluster(name: str, seed: int, width_cm: float, height_cm: float, depth_cm: float, num_strata: int) -> ArchMeshBuilder:
    """Build a crisp, natural, multi-scale fractured 3D Devonian Ardennes shale cliff
    (front cliff face faces -Y in OBJ = +Y in UE!).

    Track 1.1 Wave 1 overhaul:
      - Uses 52x32 continuous relief grid with area-averaged smooth normals + natural dipping slate ledges
      - Replaces both the old 36x24 sawtooth steps AND bulbous protruding boulder blobs with
        organic vertical rock buttresses, recessed fracture gullies, and subtle 11-deg bedding seams
      - Gently tapers crest & flanks backward into the hillside so top-rim scrub skirts seal the seam.
    """
    b = ArchMeshBuilder(name)
    rng = random.Random(seed)
    dip_slope = 0.19  # Authentic ~11 deg Ardennes dipping Devonian shale bedding

    nx = 52
    nz = 32
    ph1 = rng.uniform(0.0, 6.283)
    ph2 = rng.uniform(0.0, 6.283)
    ph3 = rng.uniform(0.0, 6.283)
    ph4 = rng.uniform(0.0, 6.283)
    grid: list[list[tuple[float, float, float]]] = []
    local_heights: list[float] = []
    for ix in range(nx):
        ux = (ix / float(nx - 1)) * 2.0 - 1.0
        crest_var = (
            0.90
            + 0.09 * math.sin(ux * 2.3 + ph1)
            + 0.045 * math.cos(ux * 4.9 + ph2)
            + 0.025 * math.sin(ux * 8.8 + ph3)
        )
        local_heights.append(height_cm * crest_var)

    for iz in range(nz):
        vz = iz / float(nz - 1)  # 0=base (-180 cm), 1=crest (+local_h)
        row: list[tuple[float, float, float]] = []
        for ix in range(nx):
            ux = (ix / float(nx - 1)) * 2.0 - 1.0  # -1..+1
            px = ux * (width_cm * 0.5)
            local_h = local_heights[ix]
            pz = -180.0 + vz * (local_h + 180.0)

            # Smooth tuck at extreme flanks & upper crest so cliff merges naturally into hillside
            end_tuck = max(0.0, (abs(ux) - 0.72) / 0.28)
            end_tuck = end_tuck * end_tuck * (3.0 - 2.0 * end_tuck)  # C1 smoothstep
            top_tuck = (vz ** 2.15) * 420.0
            base_y = -235.0 + vz * (depth_cm * 0.45) + top_tuck + end_tuck * 175.0

            # Subtle natural geological bedding undulation (zero sawtooth steps!)
            dip_coord = (pz + px * dip_slope) / 210.0
            warp = 0.55 * math.sin(ux * 2.8 + vz * 2.0 + ph4) + 0.30 * math.cos(ux * 6.2 - vz * 3.1 + ph2)
            strata_undul = (
                15.0 * math.sin(dip_coord * 6.283 + warp + ph1)
                + 7.5 * math.sin(dip_coord * 12.566 + warp * 1.5 + ph3)
            )

            # Natural vertical fractured slate ribs & irregular rock buttresses (broad, non-bulbous!)
            buttress = (
                -74.0 * math.sin(ux * 3.4 + ph1) * (0.45 + 0.55 * math.sin(vz * 2.1 + ph2))
                - 38.0 * math.cos(ux * 7.6 - vz * 2.4 + ph3)
                - 20.0 * math.sin(ux * 14.2 + vz * 5.8 + ph4)
                - 11.0 * math.cos(ux * 22.0 - vz * 9.5 + ph1)
            )
            crest_fade = 1.0 - (vz ** 1.85) * 0.84
            flank_fade = 1.0 - 0.65 * end_tuck
            py = base_y + (strata_undul + buttress) * flank_fade * crest_fade
            row.append((px, py, pz))
        grid.append(row)

    # Compute smooth area-weighted continuous vertex normals across the entire cliff mesh!
    acc_n: list[list[list[float]]] = [[[0.0, 0.0, 0.0] for _ in range(nx)] for _ in range(nz)]
    for iz in range(nz - 1):
        for ix in range(nx - 1):
            p00 = grid[iz][ix]
            p10 = grid[iz][ix + 1]
            p11 = grid[iz + 1][ix + 1]
            p01 = grid[iz + 1][ix]
            e1 = (p10[0] - p00[0], p10[1] - p00[1], p10[2] - p00[2])
            e2 = (p01[0] - p00[0], p01[1] - p00[1], p01[2] - p00[2])
            fnx = e1[1] * e2[2] - e1[2] * e2[1]
            fny = e1[2] * e2[0] - e1[0] * e2[2]
            fnz = e1[0] * e2[1] - e1[1] * e2[0]
            for jz, jx in ((iz, ix), (iz, ix + 1), (iz + 1, ix + 1), (iz + 1, ix)):
                acc_n[jz][jx][0] += fnx
                acc_n[jz][jx][1] += fny
                acc_n[jz][jx][2] += fnz

    vnorm: list[list[tuple[float, float, float]]] = []
    for iz in range(nz):
        nrow: list[tuple[float, float, float]] = []
        for ix in range(nx):
            nxv, nyv, nzv = acc_n[iz][ix]
            ln = math.sqrt(nxv * nxv + nyv * nyv + nzv * nzv) + 1e-8
            nrow.append((nxv / ln, nyv / ln, nzv / ln))
        vnorm.append(nrow)

    # Emit continuous smooth-normal front cliff relief surface (zero bulbous protruding boulder balls!)
    for iz in range(nz - 1):
        for ix in range(nx - 1):
            p00 = grid[iz][ix]
            p10 = grid[iz][ix + 1]
            p11 = grid[iz + 1][ix + 1]
            p01 = grid[iz + 1][ix]
            u0, u1 = ix / float(nx - 1), (ix + 1) / float(nx - 1)
            v0, v1 = iz / float(nz - 1), (iz + 1) / float(nz - 1)
            b.add_quad(
                "SpaShaleCliff", p00, p10, p11, p01,
                (u0, v0), (u1, v0), (u1, v1), (u0, v1),
                vnorm[iz][ix], vnorm[iz][ix + 1], vnorm[iz + 1][ix + 1], vnorm[iz + 1][ix],
            )
    return b


def build_spa_assets() -> list[tuple[str, ArchMeshBuilder]]:
    out: list[tuple[str, ArchMeshBuilder]] = []

    # 2A. 3D Ardennes Stratified Devonian Shale Cliff Clusters (Eau Rouge / Raidillon!)
    out.append(("SM_ArchKit_Spa_ShaleCliffA", _build_shale_cliff_cluster("SM_ArchKit_Spa_ShaleCliffA", 70041, 2200.0, 1380.0, 1150.0, 11)))
    out.append(("SM_ArchKit_Spa_ShaleCliffB", _build_shale_cliff_cluster("SM_ArchKit_Spa_ShaleCliffB", 70042, 1950.0, 1180.0, 1020.0, 9)))
    out.append(("SM_ArchKit_Spa_ShaleOutcrop", _build_shale_cliff_cluster("SM_ArchKit_Spa_ShaleOutcrop", 70043, 1300.0, 740.0, 760.0, 7)))

    # 2A-bis. Track 1.1 Wave 1: Low Stepped Architectural Concrete Retaining Wall for Eau Rouge Left Slope Foot
    #         (Front faces -Y in OBJ = +Y in UE toward track! 8.0 m modular stepped terrace wall with ribs & coping)
    lwall = ArchMeshBuilder("SM_ArchKit_Spa_LeftSlopeWall")
    for tier in range(2):
        tz0 = -60.0 + tier * 120.0
        ty = tier * 85.0
        lwall.add_beveled_box("Concrete", 0.0, ty + 48.0, tz0 + 70.0, 800.0, 96.0, 140.0, BEVEL_CONCRETE_CM)
        lwall.add_beveled_box("Concrete", 0.0, ty + 44.0, tz0 + 144.0, 808.0, 108.0, 16.0, 2.0)
        for rx in (-320.0, -105.0, +105.0, +320.0):
            lwall.add_beveled_box("Concrete", rx, ty - 4.0, tz0 + 70.0, 28.0, 22.0, 136.0, 2.2)
            if tier == 0:
                lwall.add_tube("DarkSteel", (rx + 55.0, ty + 40.0, tz0 + 55.0), (rx + 55.0, ty - 8.0, tz0 + 52.0), 4.8, segs=8)
    # Top safety guardrail along upper terrace edge
    lwall.add_tube("GalvSteel", (-392.0, 86.0, 294.0), (+392.0, 86.0, 294.0), 2.8, segs=6)
    lwall.add_tube("GalvSteel", (-392.0, 86.0, 250.0), (+392.0, 86.0, 250.0), 2.0, segs=6)
    for px in (-380.0, -190.0, 0.0, +190.0, +380.0):
        lwall.add_tube("GalvSteel", (px, 86.0, 212.0), (px, 86.0, 294.0), 2.4, segs=6)
    out.append(("SM_ArchKit_Spa_LeftSlopeWall", lwall))

    # 2B. Slope-Foot Gabion Wire-Basket Stone Retaining Wall (6.0 m wide x 2.1 m tall x 1.2 m deep)
    gab = ArchMeshBuilder("SM_ArchKit_Spa_GabionWall")
    rng = random.Random(70044)
    # 2 stacked tiers of 3 x 2.0 m galvanized steel gabion baskets filled with angular slate blocks!
    for tier in range(2):
        z0 = -35.0 + tier * 105.0
        y_off = tier * 24.0  # Slight stepped batter into hillside (+Y)
        for bi in range(3):
            cx = -200.0 + bi * 200.0
            # Inner packed stone core block + protruding irregular slate rocks on front face (-Y)
            gab.add_beveled_box("SpaGabionStone", cx, y_off + 58.0, z0 + 52.0, 194.0, 112.0, 100.0, 4.0)
            for ri in range(12):
                rx = cx + rng.uniform(-82.0, 82.0)
                rz = z0 + rng.uniform(16.0, 88.0)
                gab.add_beveled_box(
                    "SpaGabionStone", rx, y_off + 4.0, rz,
                    rng.uniform(26.0, 48.0), rng.uniform(16.0, 26.0), rng.uniform(20.0, 36.0),
                    bevel_cm=4.0, pitch_y_deg=rng.uniform(-18.0, 18.0), yaw_z_deg=rng.uniform(-15.0, 15.0),
                )
            # Galvanized steel wire-mesh cage frame & vertical tie ribs
            for fx in (cx - 98.0, cx, cx + 98.0):
                gab.add_tube("GalvSteel", (fx, y_off - 4.0, z0), (fx, y_off - 4.0, z0 + 104.0), 2.4, segs=6)
            for fz in (z0 + 2.0, z0 + 52.0, z0 + 102.0):
                gab.add_tube("GalvSteel", (cx - 98.0, y_off - 4.0, fz), (cx + 98.0, y_off - 4.0, fz), 2.4, segs=6)
            # Horizontal PVC hillside weep-hole drainage pipe projecting through bottom tier!
            if tier == 0:
                gab.add_tube("DarkSteel", (cx, y_off + 45.0, z0 + 26.0), (cx, y_off - 14.0, z0 + 24.0), 5.5, segs=8)
    # Concrete toe drainage trough along the base of the gabion wall
    gab.add_beveled_box("Concrete", 0.0, -34.0, -10.0, 610.0, 62.0, 22.0, 2.5)
    gab.add_beveled_box("DarkSteel", 0.0, -34.0, +2.0, 604.0, 32.0, 4.0, 0.6)
    out.append(("SM_ArchKit_Spa_GabionWall", gab))

    # 2C. Eau Rouge / Raidillon Hillside Drainage Gutter & Maintenance Inspection Stairs
    #     Climbs steep ~36-deg hillside (+Y back, +Z up) with concrete U-drain channel + tubular handrail!
    stairs = ArchMeshBuilder("SM_ArchKit_Spa_SlopeDrainStairs")
    n_steps = 28
    step_dy = 34.0
    step_dz = 25.0
    for s in range(n_steps):
        sy = s * step_dy
        sz = -40.0 + s * step_dz
        # Stepped precast concrete maintenance stair tread + yellow safety nosing
        stairs.add_beveled_box("Concrete", -58.0, sy, sz, 112.0, 42.0, 32.0, 2.0)
        stairs.add_beveled_box("HazardYellow", -58.0, sy - 18.0, sz + 16.5, 102.0, 5.0, 2.2, 0.5)
        # Parallel concrete stormwater cascade drainage flume (U-channel with energy baffles!)
        stairs.add_beveled_box("Concrete", +48.0, sy, sz - 6.0, 82.0, 44.0, 18.0, 2.0)
        stairs.add_beveled_box("Concrete", +10.0, sy, sz + 12.0, 14.0, 44.0, 38.0, 1.5)
        stairs.add_beveled_box("Concrete", +86.0, sy, sz + 12.0, 14.0, 44.0, 38.0, 1.5)
        if s % 3 == 0:
            stairs.add_beveled_box("Concrete", +48.0, sy, sz + 8.0, 62.0, 10.0, 14.0, 1.2)
    # Galvanized steel safety handrail along outer edge of inspection stairs
    p_bot = (-110.0, 0.0, -24.0 + 102.0)
    p_top = (-110.0, (n_steps - 1) * step_dy, -24.0 + (n_steps - 1) * step_dz + 102.0)
    stairs.add_tube("GalvSteel", p_bot, p_top, 3.0, segs=6)
    stairs.add_tube("GalvSteel", (p_bot[0], p_bot[1], p_bot[2] - 46.0), (p_top[0], p_top[1], p_top[2] - 46.0), 2.2, segs=6)
    for pi in range(0, n_steps, 4):
        py = pi * step_dy
        pz = -24.0 + pi * step_dz
        stairs.add_tube("GalvSteel", (-110.0, py, pz), (-110.0, py, pz + 102.0), 2.6, segs=6)
    out.append(("SM_ArchKit_Spa_SlopeDrainStairs", stairs))

    # 2D. Spa Seated Spectator Cluster (bCastShadow=false)
    out.append((
        "SM_ArchKit_Spa_SpectatorCluster",
        build_seated_spectator_cluster(
            "SM_ArchKit_Spa_SpectatorCluster",
            "SpaCrowd", "SpaRed",
            seat_count=10, occupancy=0.76, seed=202,
        ),
    ))
    return out


# ==============================================================================
# 3. SUZUKA GP WAVE 2 ASSETS (Crossover Bridge Architectural Overhaul + Crowd)
# ==============================================================================
def build_suzuka_assets() -> list[tuple[str, ArchMeshBuilder]]:
    out: list[tuple[str, ArchMeshBuilder]] = []

    # 3A. Crossover Bridge Precast Box-Girder Architectural Fascia Trim, Bolted Splice Plates,
    #     Expansion-Joint Finger Comb & Rainwater Scupper Downspouts (12.0 m modular span along X!)
    #     Track-facing outer bridge side faces -Y in OBJ (= +Y in UE); Z=0 is bridge deck surface!
    trim = ArchMeshBuilder("SM_ArchKit_Suzuka_BridgeGirderTrim")
    span_x = 1200.0
    # Cantilevered chamfered box-girder fascia cornice beam + soffit drip groove
    trim.add_beveled_box("SuzukaBridgeConcrete", 0.0, -20.0, -24.0, span_x, 54.0, 44.0, BEVEL_CONCRETE_CM)
    trim.add_beveled_box("SuzukaBridgeConcrete", 0.0, -10.0, -82.0, span_x, 38.0, 74.0, BEVEL_CONCRETE_CM)
    trim.add_beveled_box("SuzukaRed", 0.0, -48.0, -16.0, span_x, 8.0, 26.0, BEVEL_TRIM_CM)
    # Recessed dark shadow drip-groove beneath cornice (creates crisp sunlit architectural relief!)
    trim.add_beveled_box("DarkSteel", 0.0, -34.0, -48.0, span_x, 12.0, 8.0, 0.8)
    # Bolted galvanized steel girder splice plates with 3D bolt heads every 4.0 m!
    for sx in (-400.0, 0.0, +400.0):
        trim.add_beveled_box("GalvSteel", sx, -34.0, -82.0, 76.0, 10.0, 62.0, 1.0)
        for bx in (-26.0, -8.0, +8.0, +26.0):
            for bz in (-104.0, -82.0, -60.0):
                trim.add_beveled_box("DarkSteel", sx + bx, -41.0, bz, 5.5, 4.5, 5.5, 0.8)
        # Deck rainwater scupper pipe & horizontal drip spout discharging water stains down web!
        trim.add_tube("GalvSteel", (sx + 180.0, +10.0, -30.0), (sx + 180.0, -56.0, -38.0), 5.5, segs=8)
        trim.add_tube("DarkSteel", (sx + 180.0, -54.0, -38.0), (sx + 180.0, -54.0, -118.0), 4.8, segs=8)
    # Modular steel bridge expansion-joint comb strip at span end (+X = +594 cm)
    trim.add_beveled_box("DarkSteel", +594.0, +12.0, +1.5, 16.0, 68.0, 5.0, 0.8)
    out.append(("SM_ArchKit_Suzuka_BridgeGirderTrim", trim))

    # 3B. Crossover Bridge Chamfered Concrete Pier + Laminated Neoprene Elastomeric Bearings + Downspout
    #     Seated strictly outside the underpass retaining walls (Z=0 at underpass ground, top at Z=648 cm!)
    pier = ArchMeshBuilder("SM_ArchKit_Suzuka_BridgeBearingPier")
    top_z = 648.0
    # Heavy chamfered concrete pier cap beam + twin octagonal-beveled concrete shafts
    pier.add_beveled_box("SuzukaBridgeConcrete", 0.0, 0.0, top_z - 62.0, 220.0, 320.0, 76.0, BEVEL_CONCRETE_CM)
    for py in (-92.0, +92.0):
        # Laminated black neoprene/steel elastomeric bridge bearing pad + steel masonry plate + anchor bolts
        pier.add_beveled_box("GalvSteel", 0.0, py, top_z - 22.0, 128.0, 108.0, 8.0, 1.0)
        pier.add_beveled_box("RubberPad", 0.0, py, top_z - 11.0, 112.0, 92.0, 16.0, 1.2)
        pier.add_beveled_box("GalvSteel", 0.0, py, top_z - 1.5, 124.0, 104.0, 6.0, 0.8)
        for ax in (-54.0, +54.0):
            for ay in (-44.0, +44.0):
                pier.add_tube("DarkSteel", (ax, py + ay, top_z - 26.0), (ax, py + ay, top_z + 2.0), 2.8, segs=6)
        # Tapered chamfered reinforced-concrete pier column embedded -150 cm into terrain
        pier.add_beveled_box("SuzukaBridgeConcrete", 0.0, py, (top_z - 100.0 - 150.0) * 0.5, 148.0, 124.0, top_z + 50.0, BEVEL_CONCRETE_CM * 1.4)
        # Concrete footing collar
        pier.add_beveled_box("SuzukaBridgeConcrete", 0.0, py, -15.0, 196.0, 172.0, 85.0, BEVEL_CONCRETE_CM)
    # Full-height galvanized rainwater drainage downspout + wall brackets down pier face
    pier.add_tube("GalvSteel", (0.0, -162.0, -40.0), (0.0, -162.0, top_z - 18.0), 8.5, segs=10)
    for bz in (80.0, 240.0, 400.0, 560.0):
        pier.add_beveled_box("DarkSteel", 0.0, -154.0, bz, 28.0, 22.0, 10.0, 1.0)
    out.append(("SM_ArchKit_Suzuka_BridgeBearingPier", pier))

    # 3C. Crossover Bridge Underpass Impact Crash Cushion Pad (4.0 m high-vis yellow/black beveled pad)
    pad = ArchMeshBuilder("SM_ArchKit_Suzuka_UnderpassCrashPad")
    for idx in range(4):
        px = -150.0 + idx * 100.0
        pmat = "SuzukaCrashPad" if (idx % 2 == 0) else "RubberPad"
        pad.add_beveled_box(pmat, px, 0.0, 54.0, 96.0, 32.0, 104.0, 4.5)
        for rz in (28.0, 54.0, 80.0):
            pad.add_beveled_box("DarkSteel", px, -17.0, rz, 86.0, 4.0, 7.0, 0.8)
    pad.add_beveled_box("GalvSteel", 0.0, 0.0, 109.0, 396.0, 36.0, 6.0, 0.8)
    out.append(("SM_ArchKit_Suzuka_UnderpassCrashPad", pad))

    # 3D. Recessed Under-Bridge Linear LED Tunnel Light Trough (4.0 m, mounted flush at soffit)
    led = ArchMeshBuilder("SM_ArchKit_Suzuka_UnderpassLightStrip")
    led.add_beveled_box("DarkSteel", 0.0, 0.0, -6.0, 400.0, 38.0, 12.0, 1.2)
    led.add_beveled_box("SuzukaUnderpassLight", 0.0, 0.0, -13.0, 382.0, 24.0, 4.0, 0.5)
    for sx in (-170.0, 0.0, +170.0):
        led.add_beveled_box("GalvSteel", sx, 0.0, -12.0, 8.0, 42.0, 10.0, 0.8)
    out.append(("SM_ArchKit_Suzuka_UnderpassLightStrip", led))

    # 3E. Stepped Concrete Wing-Wall Embankment Buttress (smooth retaining-wall to hillside transition!)
    wing = ArchMeshBuilder("SM_ArchKit_Suzuka_SlopeRetainingWing")
    for step in range(5):
        sx = -320.0 + step * 160.0
        sh = 540.0 - step * 82.0
        wing.add_beveled_box("SuzukaBridgeConcrete", sx, +step * 18.0, (sh - 160.0) * 0.5, 166.0, 140.0, sh + 160.0, BEVEL_CONCRETE_CM)
        # Sloped bevel coping cap + drainage weep hole
        wing.add_beveled_box("Concrete", sx, +step * 18.0, sh + 8.0, 174.0, 152.0, 18.0, 2.0)
        wing.add_tube("DarkSteel", (sx, +step * 18.0 + 40.0, 45.0), (sx, +step * 18.0 - 76.0, 42.0), 5.0, segs=8)
    out.append(("SM_ArchKit_Suzuka_SlopeRetainingWing", wing))

    # 3F. Suzuka Seated Spectator Cluster (bCastShadow=false)
    out.append((
        "SM_ArchKit_Suzuka_SpectatorCluster",
        build_seated_spectator_cluster(
            "SM_ArchKit_Suzuka_SpectatorCluster",
            "SuzukaCrowd", "SuzukaRed",
            seat_count=10, occupancy=0.78, seed=303,
        ),
    ))
    return out


# ==============================================================================
# 4. MONZA GP WAVE 2 ASSETS (Full-Circuit 3D W-Beam Armco + Beveled Jersey Wall + Tifosi Crowd)
# ==============================================================================
def build_monza_assets() -> list[tuple[str, ArchMeshBuilder]]:
    out: list[tuple[str, ArchMeshBuilder]] = []

    # 4A. True 3D Double-Wave Galvanized W-Beam Armco Guardrail (4.0 m span, 2 H-posts, reflectors!)
    #     Front corrugated face faces -Y in OBJ (= +Y in UE, track-facing!).
    #     Pure visual Nanite ISM hugging existing Chaos collision wall (zero collision change!).
    armco = ArchMeshBuilder("SM_ArchKit_Monza_ArmcoWBeam")
    wbeam_profile = [
        (0.0, 0.0), (-2.2, 2.0), (-8.5, 7.0), (-8.5, 11.0), (-2.6, 15.5),
        (-8.5, 20.0), (-8.5, 24.0), (-2.2, 29.0), (0.0, ARMCO_WBEAM_HEIGHT_CM),
        (+1.5, ARMCO_WBEAM_HEIGHT_CM), (-0.8, 28.0), (-6.6, 23.5), (-6.6, 20.5),
        (-0.8, 15.5), (-6.6, 10.5), (-6.6, 7.5), (-0.8, 3.0), (+1.5, 0.0),
    ]
    # Triple-tier FIA Grade 1 W-Beam corrugated rails (0.20..1.16 m height)
    for rail_z0 in (22.0, 56.0, 88.0):
        shifted = [(y, z + rail_z0) for y, z in wbeam_profile]
        armco.add_extruded_profile("MonzaWBeamArmco", shifted, -201.0, +201.0, closed=True, cap_ends=True, smooth_profile=True)
    # 2 galvanized structural H-beam posts + energy-absorption spacer blocks + FIA red/white reflectors
    for px in (-ARMCO_POST_PITCH_CM * 0.5, +ARMCO_POST_PITCH_CM * 0.5):
        armco.add_h_beam("GalvSteel", px, +12.0, 56.0, 140.0, 12.0, 10.0, 1.4, 1.0, axis="z")
        armco.add_beveled_box("GalvSteel", px, +4.0, 68.0, 12.0, 10.0, 86.0, 0.8)
        armco.add_beveled_box("MonzaRosso", px, -3.0, 122.0, 9.0, 4.0, 14.0, 0.6)
    # Bolted splice joint plate at center
    armco.add_beveled_box("DarkSteel", 0.0, -7.5, 72.0, 18.0, 3.5, 88.0, 0.6)
    out.append(("SM_ArchKit_Monza_ArmcoWBeam", armco))

    # 4B. Beveled 3D FIA New Jersey Sloped Precast Concrete Barrier (4.0 m modular block!)
    jersey = ArchMeshBuilder("SM_ArchKit_Monza_JerseyWall")
    jersey_profile = [
        (-28.0, -25.0), (+28.0, -25.0), (+28.0, 12.0), (+16.0, 36.0), (+11.0, 118.0),
        (+8.0, 124.0), (-8.0, 124.0), (-11.0, 118.0), (-16.0, 36.0), (-28.0, 12.0),
    ]
    jersey.add_extruded_profile("MonzaJerseyWall", jersey_profile, -200.5, +200.5, closed=True, cap_ends=True)
    # Chamfered precast panel joint groove & recessed drainage scupper notch
    jersey.add_beveled_box("DarkSteel", -198.0, 0.0, 62.0, 3.0, 30.0, 120.0, 0.4)
    jersey.add_beveled_box("DarkSteel", 0.0, -22.0, 8.0, 44.0, 14.0, 14.0, 0.6)
    out.append(("SM_ArchKit_Monza_JerseyWall", jersey))

    # 4C. Monza Tifosi Seated Spectator Cluster (high 84% Tifosi occupancy, bCastShadow=false!)
    out.append((
        "SM_ArchKit_Monza_SpectatorCluster",
        build_seated_spectator_cluster(
            "SM_ArchKit_Monza_SpectatorCluster",
            "MonzaCrowd", "MonzaRosso",
            seat_count=10, occupancy=0.84, seed=404,
        ),
    ))
    return out


def main() -> None:
    print(f"Building Track 1.0 Wave 2 TrackArchKit assets -> {OUT}", flush=True)
    all_assets: list[tuple[str, ArchMeshBuilder]] = []
    all_assets.extend(build_silverstone_assets())
    all_assets.extend(build_spa_assets())
    all_assets.extend(build_suzuka_assets())
    all_assets.extend(build_monza_assets())

    total_tris = 0
    for name, builder in all_assets:
        rep = builder.save_obj(OUT / f"{name}.obj")
        total_tris += rep.triangle_count
        print(
            f"  {name:42s} tris={rep.triangle_count:6d} slots={rep.material_slots} "
            f"bounds=[({rep.bounds_min[0]:.0f},{rep.bounds_min[1]:.0f},{rep.bounds_min[2]:.0f}).."
            f"({rep.bounds_max[0]:.0f},{rep.bounds_max[1]:.0f},{rep.bounds_max[2]:.0f})]",
            flush=True,
        )
    print(f"Done! Built {len(all_assets)} validated TrackArchKit Wave 2 meshes ({total_tris:,} total tris).", flush=True)


if __name__ == "__main__":
    main()
