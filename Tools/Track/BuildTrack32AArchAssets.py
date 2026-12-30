"""Build Track 3.2A reusable beveled FIA Overhead Pit Gantry Boom (OBJ) for Spa/Suzuka/Monza pit boxes.

Matches Silverstone's Wing garage twin-hose braced cantilever wheel-gun gantry boom:
  - Origin at ground level (Z = 0) at garage lintel facade plane (Y = 0)
  - Cantilever boom extends forward toward pit box along -Y in OBJ (= +Y in UE)
  - Clear overhead clearance Z = 408 cm (well above GT3 car roofs & pit crew!)
  - Twin coiled pneumatic drop hoses + wheelgun manifold housing + diagonal tie-rod brace
  - Strictly static, zero dynamic lights, NoCollision Nanite ISM

Output: Saved/Track32AAssets/SM_ArchKit_FIA_PitGantryBoom.obj
"""

from __future__ import annotations

from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
KIT_DIR = ROOT / "Tools" / "Track" / "Kit"
if str(KIT_DIR) not in sys.path:
    sys.path.insert(0, str(KIT_DIR))

from ArchMeshBuilder import ArchMeshBuilder, BEVEL_STEEL_CM, BEVEL_TRIM_CM  # noqa: E402

OUT_DIR = ROOT / "Saved" / "Track32AAssets"
OUT_DIR.mkdir(parents=True, exist_ok=True)

# Named structural dimensions (cm)
BOOM_PIVOT_Z_CM = 412.0
BOOM_TIP_Z_CM = 408.0
BOOM_REACH_CM = 380.0
BOOM_TIE_ANCHOR_Z_CM = 472.0
BOOM_TIE_MID_Y_CM = -315.0
HOSE_DROP_LEN_CM = 92.0


def build_pit_gantry_boom() -> ArchMeshBuilder:
    """Beveled twin-arm cantilever FIA wheel-gun pit gantry boom with pneumatic manifold & drop hoses."""
    b = ArchMeshBuilder("SM_ArchKit_FIA_PitGantryBoom")

    # 1. Wall-mount heavy steel pivot bracket plate + gusset collar at garage facade (Y = 0)
    b.add_beveled_box("DarkSteel", 0.0, 0.0, BOOM_PIVOT_Z_CM + 22.0, 42.0, 18.0, 88.0, BEVEL_STEEL_CM)
    b.add_beveled_box("GalvSteel", 0.0, -10.0, BOOM_PIVOT_Z_CM + 4.0, 26.0, 20.0, 32.0, BEVEL_TRIM_CM)

    # 2. Primary box-section cantilever boom extending -Y (toward pit box in UE +Y)
    b.add_tube(
        "DarkSteel",
        (0.0, -8.0, BOOM_PIVOT_Z_CM),
        (0.0, -BOOM_REACH_CM, BOOM_TIP_Z_CM),
        8.5,
        segs=8,
    )
    # Secondary parallel pressurized nitrogen/air feed pipe slung beneath boom
    b.add_tube(
        "GalvSteel",
        (0.0, -10.0, BOOM_PIVOT_Z_CM - 14.0),
        (0.0, -BOOM_REACH_CM + 18.0, BOOM_TIP_Z_CM - 14.0),
        3.4,
        segs=6,
    )
    # Diagonal tension tie-rod & vertical compression strut
    b.add_tube(
        "GalvSteel",
        (0.0, -6.0, BOOM_TIE_ANCHOR_Z_CM),
        (0.0, BOOM_TIE_MID_Y_CM, BOOM_TIP_Z_CM + 4.0),
        4.0,
        segs=6,
    )
    b.add_tube(
        "DarkSteel",
        (0.0, -180.0, BOOM_PIVOT_Z_CM - 2.0),
        (0.0, -180.0, BOOM_PIVOT_Z_CM + 26.0),
        3.2,
        segs=6,
    )

    # 3. Tip spreader T-bar + overhead pneumatic manifold housing + safety yellow end bumper
    b.add_beveled_box("DarkSteel", 0.0, -BOOM_REACH_CM + 6.0, BOOM_TIP_Z_CM - 4.0, 74.0, 24.0, 22.0, BEVEL_TRIM_CM)
    b.add_beveled_box("HazardYellow", 0.0, -BOOM_REACH_CM - 8.0, BOOM_TIP_Z_CM - 4.0, 68.0, 8.0, 14.0, BEVEL_TRIM_CM * 0.5)

    # 4. Twin drop-down coiled pneumatic wheel-gun air hoses (front & mid pit-box stations)
    for hx, hy in ((-24.0, -BOOM_REACH_CM + 12.0), (+24.0, -BOOM_REACH_CM + 12.0), (0.0, -210.0)):
        b.add_tube(
            "RedAccent",
            (hx, hy, BOOM_TIP_Z_CM - 10.0),
            (hx, hy, BOOM_TIP_Z_CM - 10.0 - HOSE_DROP_LEN_CM),
            2.6,
            segs=6,
        )
        # Quick-disconnect brass/steel coupler collar at hose tip
        b.add_beveled_box(
            "GalvSteel",
            hx,
            hy,
            BOOM_TIP_Z_CM - 14.0 - HOSE_DROP_LEN_CM,
            7.0,
            7.0,
            12.0,
            0.8,
        )

    return b


def main() -> None:
    boom = build_pit_gantry_boom()
    out_path = OUT_DIR / "SM_ArchKit_FIA_PitGantryBoom.obj"
    tris = boom.save_obj(out_path)
    print(f"Saved {out_path.name}: {tris} tris")


if __name__ == "__main__":
    main()
