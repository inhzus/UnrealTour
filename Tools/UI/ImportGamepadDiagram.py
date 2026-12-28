"""Import UnrealTour High-DPI Textless Gamepad Schematic PNG into /Game/UI/Settings/.

Configures T_UT_GamepadDiagram strictly per UI asset spec:
    - Compression: TC_EditorIcon (UserInterface2D RGBA)
    - sRGB: True
    - LOD Group: TEXTUREGROUP_UI
    - MipGenSettings: TMGS_NoMipmaps
    - NeverStream: True
    - AddressX / AddressY: TA_Clamp
    - Filter: TF_Bilinear

Run after Tools/UI/BuildGamepadDiagram.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=Tools/UI/ImportGamepadDiagram.py
"""

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Tools" / "UI" / "BindingsAssets" / "T_UT_GamepadDiagram.png"
DEST = "/Game/UI/Settings"
ASSET_NAME = "T_UT_GamepadDiagram"
EXPECTED_SIZE = (1024, 640)

assert SRC.is_file(), f"Missing {SRC}; run Tools/UI/BuildGamepadDiagram.py first"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()

task = u.AssetImportTask()
task.filename = str(SRC.resolve())
task.destination_path = DEST
task.destination_name = ASSET_NAME
task.replace_existing = True
task.automated = True
task.save = True

tools.import_asset_tasks([task])

asset_path = f"{DEST}/{ASSET_NAME}"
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

assert assets.save_loaded_asset(tex, False), f"Failed saving {asset_path}"

w = tex.blueprint_get_size_x()
h = tex.blueprint_get_size_y()
assert (w, h) == EXPECTED_SIZE, f"{asset_path}: expected {EXPECTED_SIZE}, got ({w}, {h})"
u.log(
    f"Imported {asset_path} ({w}x{h}, "
    f"compression={tex.get_editor_property('compression_settings')}, "
    f"srgb={tex.get_editor_property('srgb')}, "
    f"lod_group={tex.get_editor_property('lod_group')}, "
    f"mip_gen={tex.get_editor_property('mip_gen_settings')}, "
    f"never_stream={tex.get_editor_property('never_stream')})"
)
