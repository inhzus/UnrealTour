"""Reproducible offline cooker for Silverstone Nanite StaticMesh venue & guardrail assets.

Usage:
    mise exec -- python Tools/Track/CookSilverstoneNanite.py [--skip-build]

Runs Build.cmd (unless --skip-build), invokes UnrealEditor-Cmd.exe with
-run=CookSilverstoneNanite to convert Content/Silverstone/Venue.bin into
spatially partitioned Nanite UStaticMesh assets under:

    Content/Track/Silverstone/Nanite/SM_VenueStruct_*.uasset  (400 m tiles, opaque + Lumen cards)
    Content/Track/Silverstone/Nanite/SM_VenueWire_*.uasset    (600 m tiles, masked, PreserveArea)
    Content/Track/Silverstone/Nanite/SM_Guardrail_*.uasset    (600 m tiles, opaque + Lumen cards)
    Content/Track/Silverstone/Nanite/SM_TyreWall_*.uasset     (600 m tiles, opaque + Lumen cards)
    Content/Track/Silverstone/Nanite/SM_VenueGlass.uasset     (dedicated Glass slot for GlassMullions)

and writes Content/Silverstone/VenueNanite.manifest.
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def run(cmd: list[str]) -> None:
    print("+", " ".join(cmd), flush=True)
    res = subprocess.run(cmd, cwd=ROOT)
    if res.returncode != 0:
        sys.exit(res.returncode)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-build", action="store_true", help="Skip Build.cmd before running commandlet")
    args = parser.parse_args()

    ue_root = Path(os.environ.get("UE_ROOT", r"C:\Program Files\Epic Games\UE_5.9"))
    ue_cmd = ue_root / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"
    if not ue_cmd.is_file():
        raise SystemExit(f"UnrealEditor-Cmd.exe not found at {ue_cmd}")

    if not args.skip_build:
        run(["cmd.exe", "/c", str(ROOT / "Build.cmd")])

    log_path = ROOT / "Saved" / "Logs" / "CookSilverstoneNanite.log"
    run([
        str(ue_cmd),
        str(ROOT / "UnrealTour.uproject"),
        "-nullrhi",
        "-nosound",
        "-unattended",
        "-nosplash",
        "-nop4",
        "-stdout",
        "-run=CookSilverstoneNanite",
        f"-abslog={log_path}",
    ])

    manifest = ROOT / "Content" / "Silverstone" / "VenueNanite.manifest"
    nanite_dir = ROOT / "Content" / "Track" / "Silverstone" / "Nanite"
    if not manifest.is_file():
        raise SystemExit(f"Missing manifest after cook: {manifest}")

    entries = [
        line.strip().split()
        for line in manifest.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.startswith("#") and not line.startswith("VERSION")
    ]
    uassets = sorted(nanite_dir.glob("*.uasset"))
    total_tris = sum(int(e[5]) for e in entries)
    total_mb = sum(p.stat().st_size for p in uassets) / (1024 * 1024)
    print(f"Verified {len(entries)} manifest entries, {len(uassets)} .uasset files, "
          f"{total_tris:,} cooked Nanite triangles ({total_mb:.1f} MiB total).")
    if len(entries) != len(uassets) or len(entries) == 0:
        raise SystemExit("Asset count mismatch between manifest and Nanite directory")


if __name__ == "__main__":
    main()
