"""Shared open-depth FIA pit garage interior builder helper.

Deduplicates identical garage interior geometry logic previously copied across
Tools/Track/Spa/BuildSpaP1Assets.py and Tools/Track/Suzuka/BuildSuzukaAssets.py.
"""

from __future__ import annotations

# Named structural dimensions (cm) for standard FIA Grade 1 open pit garage bays.
GARAGE_SHUTTER_DROP_CM = 74.0
GARAGE_SHUTTER_SLAT_COUNT = 3
GARAGE_SHUTTER_SLAT_STEP_CM = 22.0
GARAGE_CEILING_LIGHT_FRACS = (0.28, 0.58, 0.84)
GARAGE_BOOM_REACH_CM = 310.0
GARAGE_BOOM_HOSE_DROP_CM = 58.0
GARAGE_BOOM_HOSE_OFFSET_CM = 255.0


def append_open_garage_interior(
    builder,
    gx: float,
    front_y: float,
    depth_y: float,
    width_x: float,
    clear_h: float,
    accent_mat: str,
) -> None:
    """Append a 6.0 m deep open pit garage interior onto any ObjBuilder supporting
    add_box() and add_beam() (half-open roller shutter, ceiling LED troughs, rear
    tool cabinets/workbench, tyre rack, and overhead wheel-gun cantilever boom).
    """
    shutter_h = GARAGE_SHUTTER_DROP_CM
    builder.add_box(
        "DarkSteel", gx, front_y + 18.0, clear_h - shutter_h * 0.5, width_x - 16.0, 12.0, shutter_h
    )
    for rs in range(GARAGE_SHUTTER_SLAT_COUNT):
        builder.add_box(
            "GalvSteel",
            gx,
            front_y + 11.0,
            clear_h - 14.0 - rs * GARAGE_SHUTTER_SLAT_STEP_CM,
            width_x - 22.0,
            4.0,
            6.0,
        )
    builder.add_box("GalvSteel", gx - width_x * 0.5 + 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
    builder.add_box("GalvSteel", gx + width_x * 0.5 - 8.0, front_y + 12.0, clear_h * 0.5, 10.0, 14.0, clear_h)
    builder.add_box(
        "Cladding",
        gx - width_x * 0.5 - 6.0,
        front_y + depth_y * 0.5,
        clear_h * 0.55,
        14.0,
        depth_y,
        clear_h * 1.1,
        world_uv=True,
    )
    for frac in GARAGE_CEILING_LIGHT_FRACS:
        builder.add_box("CeilingLight", gx, front_y + depth_y * frac, clear_h + 10.0, width_x * 0.72, 26.0, 7.0)
    builder.add_box(accent_mat, gx - width_x * 0.22, front_y + depth_y - 54.0, 56.0, width_x * 0.36, 68.0, 104.0)
    builder.add_box("DarkSteel", gx + width_x * 0.20, front_y + depth_y - 52.0, 50.0, width_x * 0.38, 64.0, 94.0)
    builder.add_box("DarkSteel", gx - width_x * 0.42, front_y + depth_y * 0.52, 86.0, 46.0, 185.0, 164.0)
    builder.add_beam(
        "DarkSteel",
        (gx, front_y, clear_h + 20.0),
        (gx, front_y - GARAGE_BOOM_REACH_CM, clear_h + 16.0),
        7.5,
        segs=6,
    )
    builder.add_beam(
        accent_mat,
        (gx, front_y - GARAGE_BOOM_HOSE_OFFSET_CM, clear_h + 16.0),
        (gx, front_y - GARAGE_BOOM_HOSE_OFFSET_CM, clear_h - GARAGE_BOOM_HOSE_DROP_CM),
        2.5,
        segs=5,
    )
