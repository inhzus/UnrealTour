"""Import staged 2K/1K seamless PBR track textures into /Game/Track/PBR/.

Run as an Unreal Python commandlet after BuildTrackPBRTextures.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=Tools/Track/ImportTrackPBRTextures.py
"""

import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "TrackPBR"
DEST = "/Game/Track/PBR"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()

only_raw = os.getenv("PBR_ONLY", "").strip()
only_prefixes = [s.strip() for s in only_raw.split(",") if s.strip()] if only_raw else []
pngs = sorted(SRC.glob("T_PBR_*.png"))
if only_prefixes:
    pngs = [p for p in pngs if any(p.stem.startswith(pref) for pref in only_prefixes)]
assert pngs, f"No staged T_PBR_*.png found in {SRC} (filter={only_prefixes}); run CalibrateCC0Textures.py first"

tasks = []
for png in pngs:
    task = u.AssetImportTask()
    task.filename = str(png.resolve())
    task.destination_path = DEST
    task.destination_name = png.stem
    task.replace_existing = True
    task.automated = True
    task.save = True
    tasks.append(task)

tools.import_asset_tasks(tasks)

for png in pngs:
    tex = assets.load_asset(f"{DEST}/{png.stem}")
    assert tex, f"Failed importing {png.stem}"
    if png.stem.endswith("_Normal"):
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
    elif png.stem.endswith("_ORM") or png.stem in ("T_PBR_GrimeRainStreaks", "T_PBR_TyreScuffDecal"):
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
        if png.stem == "T_PBR_GrassParkland_ORM":
            tex.set_editor_property("compression_no_alpha", False)
    else:
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
        tex.set_editor_property("srgb", True)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    assert assets.save_loaded_asset(tex, False)
    u.log(f"Imported {DEST}/{png.stem} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")

u.log(f"Imported {len(pngs)} track PBR textures into {DEST}")
