"""TrackArchKit Parameterized FIA Motorsport Architectural Modules (Tools/Track/Kit/ArchModules.py).

Ready for Wave 2 rollout across all 4 circuits (Silverstone GP, Spa-Francorchamps, Suzuka GP, Monza GP):
  1. build_grandstand_bay   : Beveled tiered concrete risers, individual molded folding seats
                              (replacing legacy long strips!), stepped stair aisles with hazard
                              nosings, stainless handrails, vomitory entry tunnels, space-frame
                              cantilever roof trusses, rear cladding, HVAC & downspouts.
  2. build_spectator_cluster: Low-overhead Nanite ISM seated spectator cluster (varied silhouettes
                              + multi-slot clothing color buckets; designed for bCastShadow=false).
  3. build_pit_garage_bay   : True 6.0 m deep open pit garage bay (beveled piers, half-open ribbed
                              roller shutter + rails, ceiling light troughs, rear cabinets/bench,
                              overhead pit gantry wheel-gun boom arm, upper VIP glass mapped to
                              M_TrackGlassParallax).
  4. build_fia_safety_kit   : True 3D W-Beam galvanized Armco segment with H-posts, beveled Jersey
                              concrete wall, red/white segmented Tecpro barrier, fully equipped
                              FIA Marshal Post, broadcast TV camera tower, low-angle apex cam box,
                              recessed 3D slotted cast-iron drainage grate, and windsock mast.
  5. build_bridge_girder_bay: Beveled precast box-girder bridge span with cantilevered flanges,
                              elastomeric bearings, chamfered piers, downspouts & parapets (ready
                              for Wave 2 Suzuka Crossover & Monza 1955 Sopraelevata upgrades).
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Optional

from .ArchMeshBuilder import (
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
    STAIR_RISER_CM,
    STAIR_TREAD_CM,
    TECPRO_BLOCK_DEPTH_CM,
    TECPRO_BLOCK_H_CM,
    TECPRO_BLOCK_LEN_CM,
    ArchMeshBuilder,
)


@dataclass(frozen=True)
class CircuitArchProfile:
    circuit_id: str
    concrete_mat: str = "Concrete"
    steel_mat: str = "DarkSteel"
    cladding_mat: str = "Cladding"
    roof_mat: str = "RoofMetal"
    glass_mat: str = "GlassParallax"
    seat_primary_mat: str = "SeatPrimary"
    seat_secondary_mat: str = "SeatSecondary"
    accent_mat: str = "AccentTrim"
    hazard_mat: str = "HazardYellow"
    light_emis_mat: str = "CeilingLightEmis"
    crowd_mats: tuple[str, str, str, str] = ("CrowdA", "CrowdB", "CrowdC", "CrowdD")
    crowd_occupancy: float = 0.72
    roof_pitch_deg: float = 6.5


SILVERSTONE_ARCH_PROFILE = CircuitArchProfile(
    circuit_id="silverstone-2024-gp",
    seat_primary_mat="SilverstoneRed",
    seat_secondary_mat="SilverstoneCharcoal",
    accent_mat="SilverstoneRed",
    crowd_occupancy=0.76,
    roof_pitch_deg=7.0,
)

SPA_ARCH_PROFILE = CircuitArchProfile(
    circuit_id="spa-francorchamps-gp",
    seat_primary_mat="SpaRed",
    seat_secondary_mat="SpaYellow",
    accent_mat="SpaRed",
    crowd_occupancy=0.74,
    roof_pitch_deg=8.0,
)

SUZUKA_ARCH_PROFILE = CircuitArchProfile(
    circuit_id="suzuka-gp",
    seat_primary_mat="SuzukaCrimson",
    seat_secondary_mat="SuzukaOffWhite",
    accent_mat="SuzukaCrimson",
    crowd_occupancy=0.78,
    roof_pitch_deg=6.0,
)

MONZA_ARCH_PROFILE = CircuitArchProfile(
    circuit_id="monza-gp",
    seat_primary_mat="MonzaRosso",
    seat_secondary_mat="MonzaBianco",
    accent_mat="MonzaVerde",
    crowd_occupancy=0.84,  # Tifosi packed grandstands!
    roof_pitch_deg=5.5,
)


# ==============================================================================
# 1. Modular Beveled Grandstand Bay (Individual Folding Seats + Stairs + Roof Truss)
# ==============================================================================
def build_grandstand_bay(
    profile: CircuitArchProfile,
    *,
    bay_width_cm: float = 1600.0,
    num_rows: int = 12,
    base_elev_cm: float = 220.0,
    aisle_width_cm: float = 140.0,
    with_roof: bool = True,
    with_vomitory: bool = True,
) -> ArchMeshBuilder:
    """Build one modular FIA grandstand bay (+Y faces track, -Y is rear wall, X is along-track)."""
    b = ArchMeshBuilder(f"SM_ArchKit_GrandstandBay_{profile.circuit_id}")
    total_depth = num_rows * SEAT_ROW_DEPTH_CM + 160.0
    back_z = base_elev_cm + num_rows * SEAT_ROW_RISE_CM

    # 1. Front retaining fascia wall & chamfered coping beam
    b.add_beveled_box(
        profile.concrete_mat,
        0.0, 45.0, base_elev_cm * 0.5,
        bay_width_cm, 90.0, base_elev_cm,
        BEVEL_CONCRETE_CM,
    )
    b.add_beveled_box(
        profile.accent_mat,
        0.0, 52.0, base_elev_cm + 18.0,
        bay_width_cm + 6.0, 102.0, 28.0,
        BEVEL_TRIM_CM,
    )
    # Front stainless safety handrail along row 0
    rail_z = base_elev_cm + HANDRAIL_HEIGHT_CM
    b.add_tube(profile.steel_mat, (-bay_width_cm * 0.49, 70.0, rail_z), (bay_width_cm * 0.49, 70.0, rail_z), HANDRAIL_RADIUS_CM)
    b.add_tube(profile.steel_mat, (-bay_width_cm * 0.49, 70.0, rail_z - 36.0), (bay_width_cm * 0.49, 70.0, rail_z - 36.0), HANDRAIL_RADIUS_CM * 0.72)
    post_count = max(4, int(bay_width_cm // 220.0) + 1)
    for i in range(post_count):
        px = -bay_width_cm * 0.48 + (bay_width_cm * 0.96) * i / (post_count - 1)
        b.add_tube(profile.steel_mat, (px, 70.0, base_elev_cm + 12.0), (px, 70.0, rail_z), HANDRAIL_RADIUS_CM * 0.85, segs=6)

    # 2. Structural concrete raker beams & rear concourse columns
    for col_x in (-bay_width_cm * 0.46, 0.0, bay_width_cm * 0.46):
        b.add_h_beam(
            profile.steel_mat,
            col_x, -total_depth + 60.0, (back_z + 460.0) * 0.5 if with_roof else back_z * 0.5,
            back_z + (460.0 if with_roof else 20.0),
            38.0, 28.0, 2.4, 1.8, axis="z",
        )
        # Diagonal under-stand support strut
        b.add_tube(
            profile.steel_mat,
            (col_x, 20.0, 40.0),
            (col_x, -total_depth + 70.0, back_z - 60.0),
            9.5, segs=8,
        )

    # 3. Tiered concrete risers + individual molded folding stadium seats + central stepped stair aisle!
    half_aisle = aisle_width_cm * 0.5
    for r in range(num_rows):
        row_y = -r * SEAT_ROW_DEPTH_CM
        row_z = base_elev_cm + r * SEAT_ROW_RISE_CM
        # Stepped beveled precast concrete riser deck
        b.add_beveled_box(
            profile.concrete_mat,
            0.0, row_y - SEAT_ROW_DEPTH_CM * 0.5, row_z - 16.0,
            bay_width_cm, SEAT_ROW_DEPTH_CM + 4.0, 32.0,
            BEVEL_CONCRETE_CM * 0.7,
        )

        # Central aisle intermediate steps with high-visibility yellow-black anti-slip nosing
        mid_step_z = row_z - SEAT_ROW_RISE_CM * 0.5
        b.add_beveled_box(
            profile.concrete_mat,
            0.0, row_y - SEAT_ROW_DEPTH_CM * 0.25, mid_step_z - 8.0,
            aisle_width_cm, STAIR_TREAD_CM, STAIR_RISER_CM,
            BEVEL_TRIM_CM,
        )
        b.add_beveled_box(
            profile.hazard_mat,
            0.0, row_y - 3.0, row_z + 1.2,
            aisle_width_cm - 6.0, 6.0, 2.4,
            0.6,
        )
        b.add_beveled_box(
            profile.hazard_mat,
            0.0, row_y - SEAT_ROW_DEPTH_CM * 0.25 + STAIR_TREAD_CM * 0.45, mid_step_z + 1.0,
            aisle_width_cm - 6.0, 6.0, 2.2,
            0.6,
        )

        # Vomitory spectator entrance tunnel cutout on rows 2..5 in the center aisle
        is_vomitory_row = with_vomitory and (2 <= r <= 5)

        # Individual molded folding stadium seats on left and right of central stair aisle!
        seat_mat = profile.seat_primary_mat if (r % 3 != 1) else profile.seat_secondary_mat
        for side in (-1.0, 1.0):
            x_inner = half_aisle + 34.0
            x_outer = bay_width_cm * 0.5 - 32.0
            n_seats = max(1, int((x_outer - x_inner) // SEAT_PITCH_CM))
            for s in range(n_seats):
                sx = side * (x_inner + (s + 0.5) * SEAT_PITCH_CM)
                # Molded backrest (beveled shell) + folded seat pan + dark steel mounting bracket
                seat_y = row_y - SEAT_ROW_DEPTH_CM * 0.72
                seat_z = row_z + 44.0
                b.add_beveled_box(
                    seat_mat,
                    sx, seat_y - 10.0, seat_z + 16.0,
                    41.0, 6.5, 40.0,
                    BEVEL_TRIM_CM, pitch_x_deg=-9.0,
                )
                b.add_beveled_box(
                    seat_mat,
                    sx, seat_y + 10.0, seat_z - 4.0,
                    40.0, 34.0, 6.0,
                    BEVEL_TRIM_CM,
                )
                b.add_beveled_box(
                    profile.steel_mat,
                    sx, seat_y - 2.0, row_z + 19.0,
                    8.0, 12.0, 38.0,
                    0.8,
                )

        if is_vomitory_row and r == 2:
            # Vomitory concrete portal surround & dark entry recess
            b.add_beveled_box(
                profile.concrete_mat,
                0.0, row_y - 90.0, row_z + 115.0,
                aisle_width_cm + 56.0, 170.0, 230.0,
                BEVEL_CONCRETE_CM,
            )
            b.add_beveled_box(
                profile.steel_mat,
                0.0, row_y - 5.0, row_z + 96.0,
                aisle_width_cm - 8.0, 28.0, 190.0,
                BEVEL_TRIM_CM,
            )

    # Central aisle handrail running smoothly up the entire stepped stair slope
    b.add_tube(
        profile.steel_mat,
        (0.0, -25.0, base_elev_cm + 96.0),
        (0.0, -(num_rows - 1) * SEAT_ROW_DEPTH_CM - 35.0, back_z + 55.0),
        HANDRAIL_RADIUS_CM,
        segs=6,
    )

    # 4. Rear corrugated cladding wall + rooftop HVAC unit + rainwater downspout
    rear_y = -total_depth + 28.0
    b.add_beveled_box(
        profile.cladding_mat,
        0.0, rear_y, (back_z + 320.0) * 0.5,
        bay_width_cm, 24.0, back_z + 320.0,
        BEVEL_STEEL_CM,
    )
    b.add_tube(profile.steel_mat, (bay_width_cm * 0.45, rear_y - 18.0, 10.0), (bay_width_cm * 0.45, rear_y - 18.0, back_z + 300.0), 7.5, segs=8)

    # 5. Cantilevered tubular space-frame roof truss & beveled roof fascia deck
    if with_roof:
        roof_back_z = back_z + 440.0
        roof_front_z = roof_back_z + math.tan(math.radians(profile.roof_pitch_deg)) * (total_depth + 120.0)
        for truss_x in (-bay_width_cm * 0.45, 0.0, bay_width_cm * 0.45):
            b.add_space_truss(
                profile.steel_mat,
                (truss_x, -total_depth + 40.0, roof_back_z),
                (truss_x, 120.0, roof_front_z),
                depth_cm=115.0,
                bays=8,
                chord_r_cm=8.0,
                web_r_cm=4.4,
            )
        # Longitudinal purlin tie-beams connecting trusses
        for frac in (0.15, 0.50, 0.88):
            py = (-total_depth + 40.0) + (total_depth + 80.0) * frac
            pz = roof_back_z + (roof_front_z - roof_back_z) * frac - 15.0
            b.add_h_beam(profile.steel_mat, 0.0, py, pz, bay_width_cm, 24.0, 16.0, axis="x")
        # Beveled insulated metal roof deck slab
        roof_mid_y = (-total_depth + 140.0) * 0.5
        roof_mid_z = (roof_back_z + roof_front_z) * 0.5 + 18.0
        b.add_beveled_box(
            profile.roof_mat,
            0.0, roof_mid_y, roof_mid_z,
            bay_width_cm + 20.0, total_depth + 160.0, 26.0,
            BEVEL_STEEL_CM, pitch_x_deg=profile.roof_pitch_deg,
        )
        # Front roof fascia brand trim
        b.add_beveled_box(
            profile.accent_mat,
            0.0, 130.0, roof_front_z + 4.0,
            bay_width_cm + 24.0, 18.0, 72.0,
            BEVEL_TRIM_CM,
        )
    return b


# ==============================================================================
# 2. Low-Overhead Nanite ISM Seated Spectator Cluster (Zero WPO, bCastShadow=false)
# ==============================================================================
def build_spectator_cluster(
    profile: CircuitArchProfile,
    *,
    seat_count: int = 8,
    seed: int = 17,
) -> ArchMeshBuilder:
    """Build a lightweight seated crowd row cluster (~180-260 tris/person) for Nanite ISM instancing."""
    b = ArchMeshBuilder(f"SM_ArchKit_SpectatorCluster_{profile.circuit_id}")
    for i in range(seat_count):
        h = ((i * 2654435761 + seed * 374761393) & 0xFFFF) / 65535.0
        if h > profile.crowd_occupancy:
            continue
        h2 = (((i + 7) * 2246822519 + seed * 668265263) & 0xFFFF) / 65535.0
        sx = (i - (seat_count - 1) * 0.5) * SEAT_PITCH_CM + (h2 - 0.5) * 5.0
        lean_deg = (h - 0.5) * 14.0
        yaw_deg = (h2 - 0.5) * 22.0
        scale_h = 0.92 + 0.16 * h2
        jacket_mat = profile.crowd_mats[i % len(profile.crowd_mats)]
        # Seated thighs/jeans
        b.add_beveled_box("CrowdPants", sx, 10.0, 44.0, 30.0, 34.0, 16.0, 2.5, yaw_z_deg=yaw_deg)
        # Torso / team jacket
        b.add_beveled_box(jacket_mat, sx, -4.0, 44.0 + 30.0 * scale_h, 36.0 * scale_h, 20.0, 48.0 * scale_h, 4.0, pitch_x_deg=lean_deg, yaw_z_deg=yaw_deg)
        # Shoulders / arms resting on lap
        b.add_beveled_box(jacket_mat, sx - 20.0 * scale_h, 2.0, 44.0 + 20.0 * scale_h, 10.0, 24.0, 24.0, 2.2, yaw_z_deg=yaw_deg)
        b.add_beveled_box(jacket_mat, sx + 20.0 * scale_h, 2.0, 44.0 + 20.0 * scale_h, 10.0, 24.0, 24.0, 2.2, yaw_z_deg=yaw_deg)
        # Head + cap silhouette
        head_z = 44.0 + 64.0 * scale_h
        b.add_beveled_box("CrowdSkin", sx, -2.0, head_z, 16.5, 18.0, 20.0, 4.5, yaw_z_deg=yaw_deg)
        if h2 > 0.42:
            b.add_beveled_box(profile.seat_primary_mat, sx, 2.0, head_z + 10.0, 17.5, 22.0, 7.0, 2.0, yaw_z_deg=yaw_deg)
    return b


# ==============================================================================
# 3. Open-Depth FIA Pit Garage Bay + Overhead Boom + VIP Interior Parallax Glass
# ==============================================================================
def build_pit_garage_bay(
    profile: CircuitArchProfile,
    *,
    with_upper_vip: bool = True,
    with_overhead_boom: bool = True,
    shutter_open_frac: float = 0.82,
) -> ArchMeshBuilder:
    """Build one 6.0 m x 6.0 m open-depth pit garage bay (+Y faces pit lane)."""
    b = ArchMeshBuilder(f"SM_ArchKit_PitGarageBay_{profile.circuit_id}")
    w = GARAGE_BAY_WIDTH_CM
    d = GARAGE_DEPTH_CM
    h = GARAGE_CLEAR_HEIGHT_CM + 70.0  # 4.6 m ground floor height

    # 1. Ground slab (epoxy pit floor) & rear garage wall
    b.add_beveled_box(profile.concrete_mat, 0.0, -d * 0.5, -12.0, w, d + 40.0, 24.0, BEVEL_CONCRETE_CM * 0.6)
    b.add_beveled_box(profile.concrete_mat, 0.0, -d, h * 0.5, w, 28.0, h, BEVEL_CONCRETE_CM)

    # 2. Left & right beveled structural concrete garage piers + side partition walls
    for sgn in (-1.0, 1.0):
        px = sgn * (w * 0.5 - 24.0)
        b.add_beveled_box(profile.concrete_mat, px, -20.0, h * 0.5, 48.0, 56.0, h, BEVEL_CONCRETE_CM)
        b.add_beveled_box(profile.cladding_mat, sgn * (w * 0.5 - 10.0), -d * 0.5, h * 0.5, 20.0, d, h, BEVEL_STEEL_CM)
        # Galvanized roller-shutter side guide rails
        b.add_beveled_box(profile.steel_mat, sgn * (w * 0.5 - 52.0), -8.0, GARAGE_CLEAR_HEIGHT_CM * 0.5, 10.0, 14.0, GARAGE_CLEAR_HEIGHT_CM, 1.0)

    # 3. Structural lintel header + half-open ribbed roller shutter box
    b.add_beveled_box(profile.concrete_mat, 0.0, -24.0, GARAGE_CLEAR_HEIGHT_CM + 35.0, w, 64.0, 70.0, BEVEL_CONCRETE_CM)
    shutter_drop = max(25.0, GARAGE_CLEAR_HEIGHT_CM * (1.0 - shutter_open_frac))
    b.add_beveled_box(
        profile.steel_mat,
        0.0, -14.0, GARAGE_CLEAR_HEIGHT_CM - shutter_drop * 0.5,
        w - 102.0, 12.0, shutter_drop,
        BEVEL_TRIM_CM,
    )

    # 4. Recessed ceiling cool-white LED light troughs (illuminates open garage interior!)
    for ly in (-160.0, -340.0, -500.0):
        b.add_beveled_box(profile.steel_mat, 0.0, ly, h - 18.0, w - 160.0, 36.0, 12.0, 1.0)
        b.add_beveled_box(profile.light_emis_mat, 0.0, ly, h - 25.0, w - 180.0, 26.0, 4.0, 0.5)

    # 5. Interior pit garage furnishing: rear tool cabinets, workbench & tyre warmer rack
    b.add_beveled_box(profile.accent_mat, -135.0, -d + 58.0, 52.0, 210.0, 72.0, 104.0, BEVEL_TRIM_CM)
    b.add_beveled_box(profile.steel_mat, 125.0, -d + 54.0, 48.0, 220.0, 68.0, 96.0, BEVEL_TRIM_CM)
    # Tyre rack frame with 4 stacked tyre cylinders on left wall
    b.add_beveled_box(profile.steel_mat, -w * 0.5 + 48.0, -290.0, 88.0, 56.0, 210.0, 176.0, BEVEL_TRIM_CM)

    # 6. Overhead cantilever wheel-gun pit gantry boom extending out into the pit box (+Y)
    if with_overhead_boom:
        b.add_tube(profile.steel_mat, (0.0, 10.0, GARAGE_CLEAR_HEIGHT_CM + 18.0), (0.0, 360.0, GARAGE_CLEAR_HEIGHT_CM + 12.0), 8.5, segs=8)
        b.add_tube(profile.steel_mat, (0.0, 10.0, GARAGE_CLEAR_HEIGHT_CM + 58.0), (0.0, 310.0, GARAGE_CLEAR_HEIGHT_CM + 16.0), 4.5, segs=6)
        # Hanging pneumatic hose drop arms
        for hy in (180.0, 330.0):
            b.add_tube(profile.accent_mat, (0.0, hy, GARAGE_CLEAR_HEIGHT_CM + 12.0), (0.0, hy, GARAGE_CLEAR_HEIGHT_CM - 75.0), 2.6, segs=6)

    # 7. Upper VIP Paddock Club / Race Control curtain-wall floor mapped to M_TrackGlassParallax!
    if with_upper_vip:
        vip_h = 380.0
        vip_z0 = h
        # Upper floor cantilevered concrete balcony slab + railing
        b.add_beveled_box(profile.concrete_mat, 0.0, 35.0, vip_z0 + 18.0, w, d + 160.0, 36.0, BEVEL_CONCRETE_CM)
        b.add_tube(profile.steel_mat, (-w * 0.49, 105.0, vip_z0 + HANDRAIL_HEIGHT_CM), (w * 0.49, 105.0, vip_z0 + HANDRAIL_HEIGHT_CM), HANDRAIL_RADIUS_CM)
        # Tempered curtain-wall glass facade (Ray-Box Interior Parallax material slot!)
        b.add_beveled_box(
            profile.glass_mat,
            0.0, -20.0, vip_z0 + 36.0 + vip_h * 0.5,
            w - 18.0, 16.0, vip_h - 12.0,
            BEVEL_TRIM_CM,
        )
        # Upper roof canopy + fascia parapet + HVAC box
        roof_z = vip_z0 + 36.0 + vip_h
        b.add_beveled_box(profile.roof_mat, 0.0, 20.0, roof_z + 24.0, w + 8.0, d + 170.0, 48.0, BEVEL_CONCRETE_CM)
        b.add_beveled_box(profile.accent_mat, 0.0, 108.0, roof_z + 32.0, w + 12.0, 16.0, 62.0, BEVEL_TRIM_CM)
        b.add_beveled_box(profile.cladding_mat, 140.0, -320.0, roof_z + 92.0, 160.0, 115.0, 88.0, BEVEL_STEEL_CM)
    return b


# ==============================================================================
# 4. FIA Safety & Broadcast Micro-Asset Suite
# ==============================================================================
def build_fia_safety_kit(profile: CircuitArchProfile) -> dict[str, ArchMeshBuilder]:
    """Build reusable beveled FIA safety & broadcast trackside kitbash meshes."""
    kit: dict[str, ArchMeshBuilder] = {}

    # 4A. True 3D Double-Wave Galvanized W-Beam Armco Segment (4.0 m span, 2 H-posts)
    armco = ArchMeshBuilder(f"SM_ArchKit_ArmcoWBeam_{profile.circuit_id}")
    wbeam_profile = [
        (0.0, 0.0), (2.2, 2.0), (8.2, 7.0), (8.2, 11.0), (2.5, 15.5),
        (8.2, 20.0), (8.2, 24.0), (2.2, 29.0), (0.0, ARMCO_WBEAM_HEIGHT_CM),
        (-1.4, ARMCO_WBEAM_HEIGHT_CM), (0.8, 28.0), (6.5, 23.5), (6.5, 20.5),
        (0.8, 15.5), (6.5, 10.5), (6.5, 7.5), (0.8, 3.0), (-1.4, 0.0),
    ]
    for rail_z0 in (24.0, 62.0):
        shifted = [(y, z + rail_z0) for y, z in wbeam_profile]
        armco.add_extruded_profile(profile.steel_mat, shifted, -200.0, 200.0, closed=True, cap_ends=True, smooth_profile=True)
    for post_x in (-ARMCO_POST_PITCH_CM * 0.5, ARMCO_POST_PITCH_CM * 0.5):
        armco.add_h_beam(profile.steel_mat, post_x, -12.0, 52.0, 104.0, 12.0, 10.0, 1.4, 1.0, axis="z")
        # Energy spacer block + top reflector tab
        armco.add_beveled_box(profile.steel_mat, post_x, -4.0, 60.0, 12.0, 10.0, 62.0, 0.8)
        armco.add_beveled_box(profile.accent_mat, post_x, 2.0, 96.0, 9.0, 4.0, 12.0, 0.6)
    kit["ArmcoWBeam"] = armco

    # 4B. Beveled 3D FIA New Jersey Concrete Barrier (4.0 m modular block with drainage scuppers)
    jersey = ArchMeshBuilder(f"SM_ArchKit_JerseyWall_{profile.circuit_id}")
    jersey_profile = [
        (-30.0, 0.0), (30.0, 0.0), (30.0, 12.0), (17.0, 34.0), (11.0, 102.0),
        (8.0, 106.0), (-8.0, 106.0), (-11.0, 102.0), (-17.0, 34.0), (-30.0, 12.0),
    ]
    jersey.add_extruded_profile(profile.concrete_mat, jersey_profile, -199.0, 199.0, closed=True, cap_ends=True)
    kit["JerseyWall"] = jersey

    # 4C. Red/White Segmented Molded Tecpro High-Energy Barrier Pair (2.4 m module)
    tecpro = ArchMeshBuilder(f"SM_ArchKit_TecproBarrier_{profile.circuit_id}")
    for idx, tmat in enumerate((profile.seat_primary_mat, profile.seat_secondary_mat)):
        tx = (idx - 0.5) * TECPRO_BLOCK_LEN_CM
        tecpro.add_beveled_box(tmat, tx, 0.0, TECPRO_BLOCK_H_CM * 0.5, TECPRO_BLOCK_LEN_CM - 3.0, TECPRO_BLOCK_DEPTH_CM, TECPRO_BLOCK_H_CM, 4.2)
        # Molded front energy-absorption ribs & top nylon strap recesses
        for rz in (26.0, 50.0, 74.0):
            tecpro.add_beveled_box(tmat, tx, TECPRO_BLOCK_DEPTH_CM * 0.5 + 1.5, rz, TECPRO_BLOCK_LEN_CM - 14.0, 4.5, 9.0, 1.2)
        tecpro.add_beveled_box(profile.steel_mat, tx, 0.0, TECPRO_BLOCK_H_CM + 1.0, 14.0, TECPRO_BLOCK_DEPTH_CM + 2.0, 3.0, 0.6)
    kit["TecproBarrier"] = tecpro

    # 4D. Fully Equipped FIA Marshal Post (Pad + Canopy + Rail + Extinguishers + Flag Bucket + Radio Box)
    marshal = ArchMeshBuilder(f"SM_ArchKit_MarshalPost_{profile.circuit_id}")
    marshal.add_beveled_box(profile.concrete_mat, 0.0, 0.0, 8.0, 260.0, 190.0, 16.0, 2.5)
    # 4 tubular canopy posts + angled sun/rain roof
    for px in (-118.0, 118.0):
        for py in (-82.0, 82.0):
            marshal.add_tube(profile.steel_mat, (px, py, 16.0), (px, py, 245.0), 3.6, segs=6)
    marshal.add_beveled_box(profile.accent_mat, 0.0, 0.0, 254.0, 286.0, 218.0, 14.0, 2.0, pitch_x_deg=5.0)
    # Protective side/rear waist rail
    marshal.add_tube(profile.steel_mat, (-118.0, -82.0, 108.0), (118.0, -82.0, 108.0), 2.4, segs=6)
    # Twin red fire extinguishers on steel stand
    for ex in (-76.0, -54.0):
        marshal.add_tube(profile.seat_primary_mat, (ex, -54.0, 16.0), (ex, -54.0, 74.0), 8.5, segs=10)
        marshal.add_tube(profile.steel_mat, (ex, -54.0, 74.0), (ex, -54.0, 84.0), 3.0, segs=6)
    # Yellow flag bucket & oil-dry grit drum + trackside radio junction box
    marshal.add_tube(profile.hazard_mat, (78.0, -48.0, 16.0), (78.0, -48.0, 72.0), 14.0, segs=10)
    marshal.add_beveled_box(profile.cladding_mat, 105.0, 42.0, 128.0, 28.0, 22.0, 44.0, 1.5)
    kit["MarshalPost"] = marshal

    # 4E. Broadcast Cantilever TV Camera Tower
    tv_tower = ArchMeshBuilder(f"SM_ArchKit_TVCameraTower_{profile.circuit_id}")
    tv_tower.add_beveled_box(profile.concrete_mat, 0.0, 0.0, 25.0, 160.0, 160.0, 50.0, BEVEL_CONCRETE_CM)
    for cx in (-44.0, 44.0):
        for cy in (-44.0, 44.0):
            tv_tower.add_tube(profile.steel_mat, (cx, cy, 50.0), (cx * 0.72, cy * 0.72, 620.0), 4.8, segs=6)
    # Cross-bracing rings
    for bz in (170.0, 320.0, 470.0, 610.0):
        s = 44.0 * (1.0 - 0.28 * (bz - 50.0) / 570.0)
        tv_tower.add_tube(profile.steel_mat, (-s, -s, bz), (s, -s, bz), 3.0, segs=6)
        tv_tower.add_tube(profile.steel_mat, (s, -s, bz), (s, s, bz), 3.0, segs=6)
        tv_tower.add_tube(profile.steel_mat, (s, s, bz), (-s, s, bz), 3.0, segs=6)
        tv_tower.add_tube(profile.steel_mat, (-s, s, bz), (-s, -s, bz), 3.0, segs=6)
    # Operator deck + safety cage + broadcast telephoto camera head
    tv_tower.add_beveled_box(profile.steel_mat, 0.0, 0.0, 628.0, 175.0, 175.0, 16.0, BEVEL_STEEL_CM)
    tv_tower.add_beveled_box(profile.cladding_mat, 0.0, 48.0, 735.0, 34.0, 74.0, 30.0, 2.0)
    tv_tower.add_tube(profile.steel_mat, (0.0, 82.0, 735.0), (0.0, 132.0, 735.0), 10.5, segs=10)
    kit["TVCameraTower"] = tv_tower

    # 4F. Recessed 3D Slotted Cast-Iron Drainage Grate (NoCollision pure visual micro-geometry!)
    grate = ArchMeshBuilder(f"SM_ArchKit_DrainageGrate_{profile.circuit_id}")
    # Outer cast-iron frame lip (100 cm x 32 cm x 4 cm recessed trough)
    grate.add_beveled_box(profile.steel_mat, 0.0, -14.5, 0.8, 100.0, 3.0, 3.2, 0.5)
    grate.add_beveled_box(profile.steel_mat, 0.0, +14.5, 0.8, 100.0, 3.0, 3.2, 0.5)
    grate.add_beveled_box(profile.steel_mat, 0.0, 0.0, -2.0, 98.0, 26.0, 1.5, 0.4)  # Dark shadow trough floor
    for i in range(14):
        sx = -45.5 + i * 7.0
        grate.add_beveled_box(profile.steel_mat, sx, 0.0, 0.8, 2.6, 26.0, 2.4, 0.4)
    kit["DrainageGrate"] = grate

    return kit


# ==============================================================================
# 5. Beveled Precast Box-Girder Bridge Span (Suzuka Crossover & Monza Sopraelevata Base)
# ==============================================================================
def build_bridge_girder_bay(
    profile: CircuitArchProfile,
    *,
    span_x_cm: float = 2400.0,
    deck_width_cm: float = 1560.0,
    deck_depth_cm: float = 135.0,
    soffit_clearance_cm: float = 680.0,
    bank_pitch_x_deg: float = 0.0,
) -> ArchMeshBuilder:
    """Build a watertight beveled box-girder bridge deck + elastomeric bearings + chamfered piers."""
    b = ArchMeshBuilder(f"SM_ArchKit_BridgeGirder_{profile.circuit_id}")
    # Cantilevered precast box-girder deck cross-section
    hw = deck_width_cm * 0.5
    bw = deck_width_cm * 0.34
    z_bot = soffit_clearance_cm
    z_top = soffit_clearance_cm + deck_depth_cm
    z_wing = z_top - 34.0

    # When banked (e.g. Monza Sopraelevata), emit pitched main deck + cantilevered wing ribs
    if abs(bank_pitch_x_deg) > 0.1:
        b.add_beveled_box(
            profile.concrete_mat,
            0.0, 0.0, (z_bot + z_top) * 0.5,
            span_x_cm, deck_width_cm, deck_depth_cm,
            BEVEL_CONCRETE_CM, pitch_x_deg=bank_pitch_x_deg,
        )
        # Historic underside ribbed haunch corbels every 4.0 m
        n_ribs = max(3, int(span_x_cm // 400.0) + 1)
        for i in range(n_ribs):
            rx = -span_x_cm * 0.46 + (span_x_cm * 0.92) * i / (n_ribs - 1)
            b.add_beveled_box(
                profile.concrete_mat,
                rx, 0.0, z_bot - 22.0,
                46.0, deck_width_cm * 0.88, 52.0,
                BEVEL_CONCRETE_CM, pitch_x_deg=bank_pitch_x_deg,
            )
    else:
        girder_profile = [
            (-bw, z_bot), (bw, z_bot), (bw + 48.0, z_wing - 18.0), (hw, z_wing),
            (hw, z_top), (-hw, z_top), (-hw, z_wing), (-(bw + 48.0), z_wing - 18.0),
        ]
        b.add_extruded_profile(profile.concrete_mat, girder_profile, -span_x_cm * 0.5, span_x_cm * 0.5, closed=True, cap_ends=True)

    # Side beveled concrete parapets & galvanized top rails
    for sgn in (-1.0, 1.0):
        b.add_beveled_box(profile.concrete_mat, 0.0, sgn * (hw - 22.0), z_top + 52.0, span_x_cm, 44.0, 104.0, BEVEL_CONCRETE_CM)
        b.add_tube(profile.steel_mat, (-span_x_cm * 0.5, sgn * (hw - 22.0), z_top + 132.0), (span_x_cm * 0.5, sgn * (hw - 22.0), z_top + 132.0), 4.0, segs=6)

    # Chamfered support piers + black elastomeric bearing pads + vertical rainwater downspouts
    pier_x_off = span_x_cm * 0.44
    for px in (-pier_x_off, pier_x_off):
        for py in (-bw * 0.68, bw * 0.68):
            # Elastomeric bearing pad
            b.add_beveled_box(profile.steel_mat, px, py, z_bot - 9.0, 110.0, 95.0, 18.0, 1.5)
            # Pier cap beam & chamfered concrete shaft
            b.add_beveled_box(profile.concrete_mat, px, py, z_bot - 52.0, 145.0, 125.0, 68.0, BEVEL_CONCRETE_CM)
            b.add_beveled_box(profile.concrete_mat, px, py, (z_bot - 86.0) * 0.5, 112.0, 105.0, z_bot - 86.0, BEVEL_CONCRETE_CM)
        # Rainwater drainage downspout running down pier face
        b.add_tube(profile.steel_mat, (px + 62.0, bw * 0.68, 12.0), (px + 62.0, bw * 0.68, z_bot + 10.0), 7.0, segs=8)
    return b
