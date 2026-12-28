#!/usr/bin/env python3
"""Reproducible offline asset import & Nanite cooker for Autodromo Nazionale Monza Wave 1.

Usage:
    mise exec -- python Tools/Track/Monza/CookMonzaNanite.py [--skip-build] [--skip-assets]

Pipeline (100% strictly headless -RenderOffScreen -nullrhi -nosound -unattended -nosplash -nop4):
  1. Tools/Track/Monza/BuildMonzaPBRTextures.py (6 Lombardy 2K PBR PNGs)
  2. Tools/Track/Monza/BuildMonzaAssets.py      (OBJ meshes & signage PNGs)
  3. Build.cmd -NoDLSS -DisableAdaptiveUnity    (unless --skip-build)
  4. CreateMonzaMaterials.py                    (/Game/Track/Monza/Materials/M_Monza*)
  5. ImportMonzaAssets.py                       (Sopraelevata bridge, landmarks, 200/150/100/50m boards, proxy)
  6. -run=CookMonzaNanite                       (Guardrail, TyreWall, Structure, 6.8+ km FarTerrain & 2.67 m NearTerrain
                                                 into /Game/Track/Monza/Nanite/ + Content/Monza/VenueNanite.manifest)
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
    env = os.environ.copy()
    env["TOUR_NO_DLSS"] = "1"
    res = subprocess.run(cmd, cwd=ROOT, env=env)
    if res.returncode != 0:
        sys.exit(res.returncode)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-assets", action="store_true", help="Skip PBR/Asset/Material/Import stages")
    parser.add_argument("--skip-build", action="store_true", help="Skip Build.cmd before commandlet")
    args = parser.parse_args()

    ue_root = Path(os.environ.get("UE_ROOT", r"C:\Program Files\Epic Games\UE_5.9"))
    ue_cmd = ue_root / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"
    if not ue_cmd.is_file():
        raise SystemExit(f"UnrealEditor-Cmd.exe not found at {ue_cmd}")

    if not args.skip_build:
        run(["cmd.exe", "/c", str(ROOT / "Build.cmd"), "-NoDLSS", "-DisableAdaptiveUnity"])

    if not args.skip_assets:
        run([sys.executable, str(ROOT / "Tools" / "Track" / "Monza" / "BuildMonzaPBRTextures.py")])
        run([sys.executable, str(ROOT / "Tools" / "Track" / "Monza" / "BuildMonzaAssets.py")])

        mat_script = (ROOT / "Tools" / "Track" / "Monza" / "CreateMonzaMaterials.py").resolve()
        run([
            str(ue_cmd),
            str(ROOT / "UnrealTour.uproject"),
            "-RenderOffScreen", "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
            "-run=pythonscript", f"-script={mat_script}",
            f"-abslog={ROOT / 'Saved' / 'Logs' / 'CreateMonzaMaterials.log'}",
        ])

        imp_script = (ROOT / "Tools" / "Track" / "Monza" / "ImportMonzaAssets.py").resolve()
        run([
            str(ue_cmd),
            str(ROOT / "UnrealTour.uproject"),
            "-RenderOffScreen", "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
            "-run=pythonscript", f"-script={imp_script}",
            f"-abslog={ROOT / 'Saved' / 'Logs' / 'ImportMonzaAssets.log'}",
        ])

    log_path = ROOT / "Saved" / "Logs" / "CookMonzaNanite.log"
    run([
        str(ue_cmd),
        str(ROOT / "UnrealTour.uproject"),
        "-RenderOffScreen", "-nullrhi", "-nosound", "-unattended", "-nosplash", "-nop4", "-stdout",
        "-run=CookMonzaNanite",
        f"-abslog={log_path}",
    ])

    manifest = ROOT / "Content" / "Monza" / "VenueNanite.manifest"
    nanite_dir = ROOT / "Content" / "Track" / "Monza" / "Nanite"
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
    print(f"Verified {len(entries)} Monza manifest entries, {len(uassets)} .uasset files, "
          f"{total_tris:,} cooked Nanite triangles ({total_mb:.1f} MiB total).")
    if len(entries) != len(uassets) or len(entries) == 0:
        raise SystemExit("Asset count mismatch between Monza manifest and Nanite directory")


if __name__ == "__main__":
    main()
