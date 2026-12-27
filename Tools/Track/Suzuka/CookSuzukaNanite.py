#!/usr/bin/env python3
"""Reproducible offline asset import & Nanite cooker for Suzuka Circuit Wave 2.

Usage:
    mise exec -- python Tools/Track/Suzuka/CookSuzukaNanite.py [--skip-build] [--skip-assets]

Pipeline (100% strictly headless -nullrhi -nosound -unattended -nosplash -nop4):
  1. Tools/Track/Suzuka/BuildSuzukaAssets.py   (generate OBJ meshes & PNG textures)
  2. Build.cmd -NoDLSS                         (unless --skip-build)
  3. CreateSuzukaMaterials.py                  (author /Game/Track/Suzuka/Materials/M_Suzuka*)
  4. ImportSuzukaAssets.py                     (import Ferris Wheel, landmarks, furniture, autumn foliage)
  5. -run=CookSuzukaNanite                     (cook Guardrail, TyreWall, Structure, FarTerrain & 2.67 m NearTerrain
                                                into /Game/Track/Suzuka/Nanite/ + Content/Suzuka/VenueNanite.manifest)
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def run(cmd: list[str]) -> None:
    print("+", " ".join(cmd), flush=True)
    res = subprocess.run(cmd, cwd=ROOT)
    if res.returncode != 0:
        sys.exit(res.returncode)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-assets", action="store_true", help="Skip BuildSuzukaAssets / CreateSuzukaMaterials / ImportSuzukaAssets")
    parser.add_argument("--skip-build", action="store_true", help="Skip Build.cmd before commandlet")
    args = parser.parse_args()

    ue_root = Path(os.environ.get("UE_ROOT", r"C:\Program Files\Epic Games\UE_5.9"))
    ue_cmd = ue_root / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"
    if not ue_cmd.is_file():
        raise SystemExit(f"UnrealEditor-Cmd.exe not found at {ue_cmd}")

    if not args.skip_build:
        env_cmd = ["cmd.exe", "/c", str(ROOT / "Build.cmd"), "-NoDLSS"]
        run(env_cmd)

    if not args.skip_assets:
        run([sys.executable, str(ROOT / "Tools" / "Track" / "Suzuka" / "BuildSuzukaAssets.py")])

        mat_script = (ROOT / "Tools" / "Track" / "Suzuka" / "CreateSuzukaMaterials.py").resolve()
        run([
            str(ue_cmd),
            str(ROOT / "UnrealTour.uproject"),
            "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
            "-run=pythonscript", f"-script={mat_script}",
            f"-abslog={ROOT / 'Saved' / 'Logs' / 'CreateSuzukaMaterials.log'}",
        ])

        imp_script = (ROOT / "Tools" / "Track" / "Suzuka" / "ImportSuzukaAssets.py").resolve()
        run([
            str(ue_cmd),
            str(ROOT / "UnrealTour.uproject"),
            "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
            "-run=pythonscript", f"-script={imp_script}",
            f"-abslog={ROOT / 'Saved' / 'Logs' / 'ImportSuzukaAssets.log'}",
        ])

    log_path = ROOT / "Saved" / "Logs" / "CookSuzukaNanite.log"
    run([
        str(ue_cmd),
        str(ROOT / "UnrealTour.uproject"),
        "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
        "-run=CookSuzukaNanite",
        f"-abslog={log_path}",
    ])

    manifest = ROOT / "Content" / "Suzuka" / "VenueNanite.manifest"
    nanite_dir = ROOT / "Content" / "Track" / "Suzuka" / "Nanite"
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
    print(f"Verified {len(entries)} Suzuka manifest entries, {len(uassets)} .uasset files, "
          f"{total_tris:,} cooked Nanite triangles ({total_mb:.1f} MiB total).")
    if len(entries) != len(uassets) or len(entries) == 0:
        raise SystemExit("Asset count mismatch between Suzuka manifest and Nanite directory")


if __name__ == "__main__":
    main()
