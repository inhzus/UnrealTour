"""One-command headless material bake for all 4 UnrealTour circuits via TrackMaterialCore.

Runs inside a single UnrealEditor-Cmd.exe -nullrhi boot:
  1. Tools/Track/CreateTrackMaterials.py      (Silverstone GP + shared Track 1.0 masters)
  2. Tools/Track/ImportSilverstone.py         (VENUE_MATERIALS_ONLY=1 -> M_SilverstoneGravel)
  3. Tools/Track/Spa/CreateSpaMaterials.py    (Spa-Francorchamps)
  4. Tools/Track/Suzuka/CreateSuzukaMaterials.py (Suzuka GP)
  5. Tools/Track/Monza/CreateMonzaMaterials.py   (Monza GP)

Usage:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
        -run=pythonscript -script=<abs>/Tools/Track/Materials/BakeAllTrackMaterials.py
"""

from __future__ import annotations

import os
import runpy
from pathlib import Path
import unreal as u

TRACK_DIR = Path(__file__).resolve().parents[1]

SCRIPTS = [
    ("Silverstone & Shared Masters", TRACK_DIR / "CreateTrackMaterials.py", {}),
    ("Silverstone Venue/Runoff/Gravel", TRACK_DIR / "ImportSilverstone.py", {"VENUE_MATERIALS_ONLY": "1"}),
    ("Spa-Francorchamps", TRACK_DIR / "Spa" / "CreateSpaMaterials.py", {}),
    ("Suzuka GP", TRACK_DIR / "Suzuka" / "CreateSuzukaMaterials.py", {}),
    ("Monza GP", TRACK_DIR / "Monza" / "CreateMonzaMaterials.py", {}),
]


def main() -> None:
    for label, script_path, env_overrides in SCRIPTS:
        assert script_path.is_file(), f"Missing material script: {script_path}"
        u.log(f"=== [Track 1.0 Material Bake] {label}: {script_path.name} ===")
        prev_env = {k: os.environ.get(k) for k in env_overrides}
        try:
            for k, v in env_overrides.items():
                os.environ[k] = v
            runpy.run_path(str(script_path), run_name="__main__")
        finally:
            for k, old_v in prev_env.items():
                if old_v is None:
                    os.environ.pop(k, None)
                else:
                    os.environ[k] = old_v
    u.log("=== [Track 1.0 Material Bake] ALL 4 CIRCUITS COMPLETE ===")


if __name__ == "__main__":
    main()
