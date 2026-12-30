"""Build Track 2.0-C Wave 2 Live Venue Assets (FIA Pit-Exit Light & 1 Hz FIA Timing Tower).

Generates watertight beveled OBJ meshes using Tools/Track/Kit/ArchMeshBuilder.py:
  1. SM_ArchKit_FIA_PitExitLight.obj
     - Reinforced concrete footing, dark-steel stanchion, FIA hazard bezel, twin hooded LED
       signal housing facing oncoming pit-exit traffic (-X in OBJ and UE when Yaw = Along2D.Yaw).
     - Dedicated UV0 [0..1]x[0..1] signal face on material slot "PitExitLightFace" driven by
       M_PitExitLight_Dynamic (PerInstanceCustomData[0]=StateCode, [1]=BlinkPhase).
  2. SM_ArchKit_FIA_TimingTower.obj
     - 12.2 m monolithic FIA circuit ranking/timing pylon on concrete plinth with brushed dark-steel
       cabinet, galvanized side ribs, and crimson FIA crown fascia.
     - Dual-sided UV0 [0..1]x[0..1] LED display screens (-X front and +X rear, both readable
       left-to-right in UE) on material slot "TimingTowerLED" driven by M_TimingTowerLED_Dynamic
       (PerInstanceCustomData[0..4] = P1Num, P2Num, P3Num, LapNum, FlagCode).

Coordinate & UV convention (UE OBJ import maps OBJ (x, y, z) -> UE (x, -y, z) and V_ue = 1 - V_obj):
  - Front -X face: v_bl = (-fx, +hw, z0) UV(0,0), v_br = (-fx, -hw, z0) UV(1,0),
                   v_tr = (-fx, -hw, z1) UV(1,1), v_tl = (-fx, +hw, z1) UV(0,1).
  - Rear  +X face: v_bl = (+fx, -hw, z0) UV(0,0), v_br = (+fx, +hw, z0) UV(1,0),
                   v_tr = (+fx, +hw, z1) UV(1,1), v_tl = (+fx, -hw, z1) UV(0,1).

Outputs to Saved/Wave2LiveVenues/*.obj for Tools/Track/ImportWave2LiveVenues.py.

Run via:
    python Tools/Track/BuildWave2LiveVenues.py
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
if str(ROOT / "Tools" / "Track") not in sys.path:
    sys.path.insert(0, str(ROOT / "Tools" / "Track"))

from Kit.ArchMeshBuilder import (
    BEVEL_CONCRETE_CM,
    BEVEL_STEEL_CM,
    BEVEL_TRIM_CM,
    ArchMeshBuilder,
)

OUT = ROOT / "Saved" / "Wave2LiveVenues"
OUT.mkdir(parents=True, exist_ok=True)


def add_front_nx_uv_quad(
    b: ArchMeshBuilder,
    mat: str,
    x_cm: float,
    half_w_cm: float,
    z0_cm: float,
    z1_cm: float,
) -> None:
    """Emit a -X facing quad whose UE UV0 runs U:0->1 left-to-right and V:0->1 top-to-bottom."""
    v_bl = (x_cm, +half_w_cm, z0_cm)
    v_br = (x_cm, -half_w_cm, z0_cm)
    v_tr = (x_cm, -half_w_cm, z1_cm)
    v_tl = (x_cm, +half_w_cm, z1_cm)
    n_nx = (-1.0, 0.0, 0.0)
    b.add_quad(
        mat,
        v_bl,
        v_br,
        v_tr,
        v_tl,
        uv0=(0.0, 0.0),
        uv1=(1.0, 0.0),
        uv2=(1.0, 1.0),
        uv3=(0.0, 1.0),
        n0=n_nx,
        n1=n_nx,
        n2=n_nx,
        n3=n_nx,
    )


def add_rear_px_uv_quad(
    b: ArchMeshBuilder,
    mat: str,
    x_cm: float,
    half_w_cm: float,
    z0_cm: float,
    z1_cm: float,
) -> None:
    """Emit a +X facing quad whose UE UV0 runs U:0->1 left-to-right and V:0->1 top-to-bottom."""
    v_bl = (x_cm, -half_w_cm, z0_cm)
    v_br = (x_cm, +half_w_cm, z0_cm)
    v_tr = (x_cm, +half_w_cm, z1_cm)
    v_tl = (x_cm, -half_w_cm, z1_cm)
    n_px = (+1.0, 0.0, 0.0)
    b.add_quad(
        mat,
        v_bl,
        v_br,
        v_tr,
        v_tl,
        uv0=(0.0, 0.0),
        uv1=(1.0, 0.0),
        uv2=(1.0, 1.0),
        uv3=(0.0, 1.0),
        n0=n_px,
        n1=n_px,
        n2=n_px,
        n3=n_px,
    )


def build_fia_pit_exit_light() -> ArchMeshBuilder:
    """Build FIA Pit-Exit Red/Green LED Signal Assembly (3.85 m tall, -X facing pit-exit traffic)."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_PitExitLight")

    # Reinforced concrete ballast footing & galvanized baseplate
    b.add_beveled_box("Concrete", 0.0, 0.0, 13.0, 78.0, 78.0, 26.0, BEVEL_CONCRETE_CM)
    b.add_beveled_box("GalvSteel", 0.0, 0.0, 28.0, 44.0, 44.0, 4.0, 0.8)

    # Primary structural steel stanchion post (Z = 30..368 cm)
    b.add_beveled_box("DarkSteel", +4.0, 0.0, 198.0, 18.0, 18.0, 338.0, BEVEL_STEEL_CM)
    # High-visibility FIA hazard yellow warning collar at eye height
    b.add_beveled_box("HazardYellow", +4.0, 0.0, 148.0, 21.0, 21.0, 34.0, 1.0)
    # Rear trackside timing/power junction cabinet on mast
    b.add_beveled_box("Cladding", +22.0, 0.0, 118.0, 24.0, 34.0, 56.0, 1.6)
    b.add_beveled_box("DarkSteel", +34.5, 0.0, 118.0, 2.5, 26.0, 44.0, 0.5)

    # Twin horizontal mounting brackets holding the LED signal head forward (-X)
    for bz in (256.0, 328.0):
        b.add_beveled_box("GalvSteel", -6.0, 0.0, bz, 26.0, 30.0, 8.0, 1.0)

    # Main matte dark-steel LED signal cabinet (X in [-30, +4], Y in [-27, +27], Z in [234, 350])
    b.add_beveled_box("DarkSteel", -13.0, 0.0, 292.0, 34.0, 54.0, 116.0, BEVEL_STEEL_CM)
    # Recessed black inner backing frame + FIA yellow outer perimeter bezel framing the signal face
    b.add_beveled_box("HazardYellow", -29.8, 0.0, 347.5, 3.6, 56.0, 5.5, 0.8)
    b.add_beveled_box("HazardYellow", -29.8, 0.0, 236.5, 3.6, 56.0, 5.5, 0.8)
    b.add_beveled_box("HazardYellow", -29.8, -25.8, 292.0, 3.6, 4.8, 112.0, 0.8)
    b.add_beveled_box("HazardYellow", -29.8, +25.8, 292.0, 3.6, 4.8, 112.0, 0.8)

    # Sun-glare visors/hoods projecting forward (-X) above upper Red lens and lower Green lens
    # Upper hood sits just above upper lens (Z = 338 cm); mid hood separates upper & lower lenses (Z = 292 cm)
    for hz in (341.0, 292.0):
        b.add_beveled_box("DarkSteel", -40.5, 0.0, hz, 22.0, 48.0, 3.4, 0.7, pitch_y_deg=6.0)
        for sy in (-23.2, +23.2):
            b.add_beveled_box("DarkSteel", -37.5, sy, hz - 12.0, 15.0, 2.8, 22.0, 0.5)

    # Top galvanized mast cap & telemetry stub antenna
    b.add_beveled_box("GalvSteel", -13.0, 0.0, 353.0, 38.0, 58.0, 6.0, 1.0)
    b.add_tube("DarkSteel", (+4.0, 0.0, 366.0), (+4.0, 0.0, 386.0), 3.6, segs=8)
    b.add_tube("GalvSteel", (+4.0, 0.0, 386.0), (+4.0, 0.0, 424.0), 1.0, segs=6)

    # Dedicated -X facing UV0 [0..1]x[0..1] LED lens face (44 cm wide x 100 cm tall)
    add_front_nx_uv_quad(
        b,
        "PitExitLightFace",
        x_cm=-30.8,
        half_w_cm=22.0,
        z0_cm=242.0,
        z1_cm=342.0,
    )
    return b


def build_fia_timing_tower() -> ArchMeshBuilder:
    """Build 12.2 m Monolithic FIA Ranking / Timing Tower with Dual-Sided PerInstanceCustomData LED Screens."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_TimingTower")

    # Reinforced concrete foundation plinth (2.60 m x 2.60 m x 0.70 m)
    b.add_beveled_box("Concrete", 0.0, 0.0, 35.0, 260.0, 260.0, 70.0, BEVEL_CONCRETE_CM)
    # Perimeter steel curb trim on plinth top
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 73.0, 226.0, 226.0, 6.0, BEVEL_STEEL_CM)

    # Lower structural service pedestal (Z = 76..278 cm) with FIA crimson accent band
    b.add_beveled_box("Cladding", 0.0, 0.0, 177.0, 118.0, 198.0, 202.0, BEVEL_STEEL_CM)
    b.add_beveled_box("TecproRed", 0.0, 0.0, 266.0, 124.0, 214.0, 24.0, 1.6)
    # Recessed lower maintenance door frames on +/-Y sides
    for sy in (-100.0, +100.0):
        b.add_beveled_box("DarkSteel", 0.0, sy, 162.0, 72.0, 4.0, 148.0, 0.8)

    # Main monolithic LED pylon chassis (X in [-54, +54], Y in [-106, +106], Z in [278, 1168])
    b.add_beveled_box("DarkSteel", 0.0, 0.0, 723.0, 108.0, 212.0, 890.0, BEVEL_STEEL_CM)

    # Architectural brushed-silver vertical corner fins & horizontal structural louver ribs on +/-Y sides
    for sx in (-48.0, +48.0):
        for sy in (-108.0, +108.0):
            b.add_beveled_box("GalvSteel", sx, sy, 723.0, 12.0, 8.0, 892.0, 1.2)
    for rz in range(340, 1140, 110):
        for sy in (-108.0, +108.0):
            b.add_beveled_box("Cladding", 0.0, sy, float(rz), 92.0, 7.0, 12.0, 1.0)

    # Side perimeter sun-baffle frames surrounding the front (-X) and rear (+X) LED screens
    # Track 3.0 Wave 0: keep baffle projection shallow (2.0 cm proud of screen at +/-55.2 cm)
    # so oblique TV broadcast cameras (e.g. Spa La Source) never clip the left position column!
    for sx_sign in (-1.0, +1.0):
        bx = sx_sign * 56.0
        b.add_beveled_box("DarkSteel", bx, -101.0, 725.0, 2.4, 10.0, 860.0, 0.8)
        b.add_beveled_box("DarkSteel", bx, +101.0, 725.0, 2.4, 10.0, 860.0, 0.8)
        b.add_beveled_box("DarkSteel", bx, 0.0, 1152.0, 4.0, 212.0, 16.0, 1.0)
        b.add_beveled_box("DarkSteel", bx, 0.0, 298.0, 4.0, 212.0, 16.0, 1.0)

    # Iconic FIA crimson top crown cap & galvanized roof parapet (Z = 1168..1225 cm)
    b.add_beveled_box("TecproRed", 0.0, 0.0, 1196.0, 122.0, 224.0, 56.0, BEVEL_STEEL_CM)
    b.add_beveled_box("GalvSteel", 0.0, 0.0, 1227.0, 128.0, 230.0, 8.0, 1.2)

    # Rooftop timing telemetry mast & twin static RF dishes/antennas
    b.add_tube("GalvSteel", (0.0, -45.0, 1231.0), (0.0, -45.0, 1340.0), 3.0, segs=8)
    b.add_tube("GalvSteel", (0.0, +45.0, 1231.0), (0.0, +45.0, 1315.0), 2.4, segs=8)
    b.add_beveled_box("SafetyOrange", 0.0, -45.0, 1344.0, 12.0, 12.0, 10.0, 1.6)

    # Dual-sided LED ranking display screens (1.84 m wide x 8.30 m tall, UV0 [0..1]x[0..1])
    add_front_nx_uv_quad(
        b,
        "TimingTowerLED",
        x_cm=-55.2,
        half_w_cm=92.0,
        z0_cm=310.0,
        z1_cm=1140.0,
    )
    add_rear_px_uv_quad(
        b,
        "TimingTowerLED",
        x_cm=+55.2,
        half_w_cm=92.0,
        z0_cm=310.0,
        z1_cm=1140.0,
    )
    return b


def main() -> None:
    builders = [
        build_fia_pit_exit_light(),
        build_fia_timing_tower(),
    ]
    for b in builders:
        out_path = OUT / f"{b.name}.obj"
        report = b.save_obj(out_path)
        assert report.is_valid, f"Invalid mesh {b.name}: {report}"
        print(
            f"Built {out_path.name}: tris={report.triangle_count} verts={report.vertex_count} "
            f"slots={report.material_slots} "
            f"boundsX=[{report.bounds_min[0]:.0f}..{report.bounds_max[0]:.0f}] "
            f"Y=[{report.bounds_min[1]:.0f}..{report.bounds_max[1]:.0f}] "
            f"Z=[{report.bounds_min[2]:.0f}..{report.bounds_max[2]:.0f}]"
        )


if __name__ == "__main__":
    main()
