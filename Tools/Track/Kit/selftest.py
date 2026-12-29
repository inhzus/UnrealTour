"""Self-test for TrackArchKit procedural beveled architecture & FIA safety kit modules.

Builds sample modules across all 5 families (GrandstandBay, SpectatorCluster, PitGarageBay,
FIA Safety Kit x6, BridgeGirderBay) and asserts watertightness, finite bounds, unit normals,
zero degenerate triangles, and OBJ export validity.
"""

from __future__ import annotations

import sys
import tempfile
from pathlib import Path

_KIT_PARENT = str(Path(__file__).resolve().parents[1])
if _KIT_PARENT not in sys.path:
    sys.path.insert(0, _KIT_PARENT)

from Kit import (
    MONZA_ARCH_PROFILE,
    SILVERSTONE_ARCH_PROFILE,
    SPA_ARCH_PROFILE,
    SUZUKA_ARCH_PROFILE,
    build_bridge_girder_bay,
    build_fia_safety_kit,
    build_grandstand_bay,
    build_pit_garage_bay,
    build_spectator_cluster,
)


def main() -> None:
    modules = {
        "GrandstandBay_Monza": build_grandstand_bay(MONZA_ARCH_PROFILE, bay_width_cm=1600.0, num_rows=10),
        "SpectatorCluster_Monza": build_spectator_cluster(MONZA_ARCH_PROFILE, seat_count=8),
        "PitGarageBay_Silverstone": build_pit_garage_bay(SILVERSTONE_ARCH_PROFILE),
        "BridgeGirder_Suzuka": build_bridge_girder_bay(SUZUKA_ARCH_PROFILE, bank_pitch_x_deg=0.0),
        "BridgeGirder_MonzaBanked": build_bridge_girder_bay(MONZA_ARCH_PROFILE, bank_pitch_x_deg=11.0),
    }
    for k, mesh in build_fia_safety_kit(SPA_ARCH_PROFILE).items():
        modules[f"FIASafety_{k}"] = mesh

    with tempfile.TemporaryDirectory() as tmp:
        tmp_dir = Path(tmp)
        for name, mesh in modules.items():
            rep = mesh.save_obj(tmp_dir / f"{name}.obj")
            assert rep.is_valid, f"{name} failed validation: {rep}"
            print(
                f"[PASS] {name:28s} tris={rep.triangle_count:6d} "
                f"slots={len(rep.material_slots):2d} "
                f"Z=[{rep.bounds_min[2]:.1f}..{rep.bounds_max[2]:.1f}] cm"
            )
    print("TrackArchKit selftest: ALL 11 MODULES PASSED!")


if __name__ == "__main__":
    main()
