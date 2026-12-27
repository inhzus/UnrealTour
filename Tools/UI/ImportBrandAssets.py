"""Import UnrealTour Brand Identity v6 Option A PNG masters into /Game/UI/Brand/.

Configures every UI texture strictly per brand spec:
    - Compression: TC_EditorIcon (UserInterface2D RGBA)
    - sRGB: True
    - LOD Group: TEXTUREGROUP_UI
    - MipGenSettings: TMGS_NoMipmaps
    - NeverStream: True
    - AddressX / AddressY: TA_Clamp

Run after Tools/UI/BuildBrandAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=Tools/UI/ImportBrandAssets.py
"""

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Tools" / "UI" / "BrandAssets"
DEST = "/Game/UI/Brand"

EXPECTED_SPECS = {
    "T_UT_Lockup_Dark": (2000, 400),
    "T_UT_Lockup_Light": (2000, 400),
    "T_UT_Emblem": (512, 512),
    "T_UT_LoadBadge": (512, 512),
}

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()

tasks = []
for stem in EXPECTED_SPECS:
    png = SRC / f"{stem}.png"
    assert png.is_file(), f"Missing {png}; run Tools/UI/BuildBrandAssets.py first"
    task = u.AssetImportTask()
    task.filename = str(png.resolve())
    task.destination_path = DEST
    task.destination_name = stem
    task.replace_existing = True
    task.automated = True
    task.save = True
    tasks.append(task)

tools.import_asset_tasks(tasks)

for stem, (exp_w, exp_h) in EXPECTED_SPECS.items():
    asset_path = f"{DEST}/{stem}"
    tex = assets.load_asset(asset_path)
    assert tex is not None, f"Failed to import {asset_path}"

    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_EDITOR_ICON)
    tex.set_editor_property("srgb", True)
    tex.set_editor_property("lod_group", u.TextureGroup.TEXTUREGROUP_UI)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("never_stream", True)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("defer_compression", False)

    # Save cleanly (set_editor_property already triggers PostEditChangeProperty)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {asset_path}"

    w = tex.blueprint_get_size_x()
    h = tex.blueprint_get_size_y()
    assert (w, h) == (exp_w, exp_h), f"{asset_path}: expected {exp_w}x{exp_h}, got {w}x{h}"
    u.log(
        f"Imported {asset_path} ({w}x{h}, "
        f"compression={tex.get_editor_property('compression_settings')}, "
        f"srgb={tex.get_editor_property('srgb')}, "
        f"lod_group={tex.get_editor_property('lod_group')}, "
        f"mip_gen={tex.get_editor_property('mip_gen_settings')})"
    )

u.log(f"Imported {len(EXPECTED_SPECS)} UnrealTour v6-A brand textures into {DEST}")
