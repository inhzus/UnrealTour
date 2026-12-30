#!/usr/bin/env python3
"""Reproducible offline cooker for Spa-Francorchamps Stage 1 Nanite assets.

Usage:
    mise exec -- python Tools/Track/Spa/CookSpaNanite.py [--skip-build]

Runs BuildSpaSurvey.py (unless --skip-survey), Build.cmd (unless --skip-build),
and invokes UnrealEditor-Cmd.exe with -run=CookSpaNanite to cook spatially
partitioned Nanite UStaticMesh assets under:

    Content/Track/Spa/Nanite/SM_SpaGuardrail_*.uasset
    Content/Track/Spa/Nanite/SM_SpaTyreWall_*.uasset
    Content/Track/Spa/Nanite/SM_SpaVenue_*.uasset
    Content/Track/Spa/Nanite/SM_SpaTerrain_*.uasset
    Content/Track/Spa/Materials/M_SpaCore.uasset
    Content/Track/Spa/Materials/M_SpaTerrain.uasset

and writes Content/Spa/VenueNanite.manifest.
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def run(cmd: list[str], extra_env: dict[str, str] | None = None) -> None:
    print("+", " ".join(cmd), flush=True)
    env = os.environ.copy()
    if extra_env:
        env.update(extra_env)
    res = subprocess.run(cmd, cwd=ROOT, env=env)
    if res.returncode != 0:
        sys.exit(res.returncode)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-survey", action="store_true", help="Skip BuildSpaSurvey.py")
    parser.add_argument("--skip-build", action="store_true", help="Skip Build.cmd before commandlet")
    args = parser.parse_args()

    ue_root = Path(os.environ.get("UE_ROOT", r"C:\Program Files\Epic Games\UE_5.9"))
    ue_cmd = ue_root / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"
    if not ue_cmd.is_file():
        raise SystemExit(f"UnrealEditor-Cmd.exe not found at {ue_cmd}")

    if not args.skip_survey:
        run([sys.executable, str(ROOT / "Tools" / "Track" / "Spa" / "BuildSpaSurvey.py")])

    if not args.skip_build:
        run(["cmd.exe", "/c", str(ROOT / "Build.cmd"), "-NoDLSS", "-DisableAdaptiveUnity"], extra_env={"TOUR_NO_DLSS": "1"})

    log_path = ROOT / "Saved" / "Logs" / "CookSpaNanite.log"
    run([
        str(ue_cmd),
        str(ROOT / "UnrealTour.uproject"),
        "-RenderOffScreen",
        "-nullrhi",
        "-nosound",
        "-unattended",
        "-nosplash",
        "-nop4",
        "-stdout",
        "-run=CookSpaNanite",
        f"-abslog={log_path}",
    ], extra_env={"TOUR_NO_DLSS": "1"})

    manifest = ROOT / "Content" / "Spa" / "VenueNanite.manifest"
    nanite_dir = ROOT / "Content" / "Track" / "Spa" / "Nanite"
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
    print(f"Verified {len(entries)} Spa manifest entries, {len(uassets)} .uasset files, "
          f"{total_tris:,} cooked Nanite triangles ({total_mb:.1f} MiB total).")
    if len(entries) != len(uassets) or len(entries) == 0:
        raise SystemExit("Asset count mismatch between Spa manifest and Nanite directory")


if __name__ == "__main__":
    main()
