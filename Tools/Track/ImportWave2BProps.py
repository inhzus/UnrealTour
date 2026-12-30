"""Import Wave 2B curated Sketchfab CC-BY 4.0 trackside operational & paddock hero props
into Unreal as Nanite static meshes with unified Wave 2A weathered PBR & glass shaders.

Run after BuildWave2BProps.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
        -run=pythonscript -script=Tools/Track/ImportWave2BProps.py

Publishes into /Game/Track/Props/:
  SM_RecoveryTelehandler, SM_RecoveryFlatbed, SM_MedicalVan,
  SM_MarshalHut, SM_HospitalityTent, SM_RaceTransporter,
  SM_TyreRack, SM_PitWallTelemetryStand

Also upgrades legacy blocky primitive meshes in-place so all 3 circuits benefit seamlessly:
  - /Game/Track/Infield/SM_MarshalPost             <- SM_MarshalHut.fbx
  - /Game/Track/Infield/SM_HospitalityTent         <- SM_HospitalityTent.fbx
  - /Game/Track/Infield/SM_RaceTransporter         <- SM_RaceTransporter.fbx
  - /Game/Track/Suzuka/Furniture/SM_SuzukaMarshalHut <- SM_MarshalHut.fbx
  - /Game/Track/Furniture/SM_PitWallStand          <- SM_PitWallTelemetryStand.fbx (Silverstone monitors)
  - /Game/Track/Spa/Furniture/SM_SpaPitWallStand   <- SM_PitWallTelemetryStand.fbx (Spa monitors)
  - /Game/Track/Suzuka/Furniture/SM_SuzukaPitWallStand <- SM_PitWallTelemetryStand.fbx (Suzuka monitors)
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Wave2BProps"
DEST = "/Game/Track/Props"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def import_textures() -> dict:
    pngs = sorted(SRC.glob("T_*.png"))
    if not pngs:
        return {}
    tasks = []
    for png in pngs:
        task = u.AssetImportTask()
        task.set_editor_property("automated", True)
        task.set_editor_property("replace_existing", True)
        task.set_editor_property("save", False)
        task.set_editor_property("filename", str(png.resolve()))
        task.set_editor_property("destination_path", DEST)
        task.set_editor_property("destination_name", png.stem)
        tasks.append(task)
    tools.import_asset_tasks(tasks)
    out = {}
    for png in pngs:
        tex = assets.load_asset(f"{DEST}/{png.stem}")
        assert tex, f"Failed importing {DEST}/{png.stem}"
        if png.stem.endswith("_Normal"):
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
            tex.set_editor_property("srgb", False)
        else:
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
            tex.set_editor_property("srgb", True)
        tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
        assert assets.save_loaded_asset(tex, False)
        out[png.stem] = tex
    u.log(f"Wave 2B textures imported: {len(out)}")
    return out


def make_weathered_mi(
    name: str,
    rgb,
    rough: float,
    metal: float,
    spec: float = 0.44,
    emis=(0.0, 0.0, 0.0),
    detail_kind: str = "steel",
    tile_m: float = 1.6,
    norm_str: float = 0.72,
    rain: float = 0.24,
    splash: float = 0.30,
    scuff: float = 0.0,
    cap: float = 0.60,
    override_normal=None,
    dusk_boost: float = 0.0,
):
    parent = assets.load_asset("/Game/Track/M_TrackArchWeathered")
    assert parent, "Missing /Game/Track/M_TrackArchWeathered"
    path = f"{DEST}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*rgb, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
    edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
    edit.set_material_instance_vector_parameter_value(mi, "Emissive", u.LinearColor(*emis, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "DuskEmissiveBoost", dusk_boost)
    edit.set_material_instance_scalar_parameter_value(mi, "DetailTileM", tile_m)
    edit.set_material_instance_scalar_parameter_value(mi, "NormalStrength", norm_str)
    edit.set_material_instance_scalar_parameter_value(mi, "RainGrimeStrength", rain)
    edit.set_material_instance_scalar_parameter_value(mi, "BaseSplashStrength", splash)
    edit.set_material_instance_scalar_parameter_value(mi, "TyreScuffStrength", scuff)
    edit.set_material_instance_scalar_parameter_value(mi, "AlbedoCap", cap)
    p = "/Game/Track/PBR"
    if detail_kind == "rubber":
        dn, do, rb = f"{p}/T_PBR_RubberTread_Normal", f"{p}/T_PBR_RubberTread_ORM", 0.90
    elif detail_kind == "corrug":
        dn, do, rb = f"{p}/T_PBR_CorrugatedMetal_Normal", f"{p}/T_PBR_CorrugatedMetal_ORM", 0.50
    elif detail_kind == "concrete":
        dn, do, rb = f"{p}/T_PBR_ConcreteFormwork_Normal", f"{p}/T_PBR_ConcreteFormwork_ORM", 0.84
    else:
        dn, do, rb = f"{p}/T_PBR_GalvanizedSteel_Normal", f"{p}/T_PBR_GalvanizedSteel_ORM", 0.42
    det_n = override_normal or assets.load_asset(dn)
    det_orm = assets.load_asset(do)
    edit.set_material_instance_scalar_parameter_value(mi, "DetailRoughBase", rb)
    if det_n:
        edit.set_material_instance_texture_parameter_value(mi, "DetailNormal", det_n)
        edit.set_material_instance_texture_parameter_value(mi, "DetailNormalMid", det_n)
    if det_orm:
        edit.set_material_instance_texture_parameter_value(mi, "DetailORM", det_orm)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    return mi


def make_glass_mi(name: str, tint=(0.016, 0.030, 0.044), rough=0.06, lit=0.14):
    parent = assets.load_asset("/Game/Track/M_TrackGlassParallax")
    assert parent, "Missing /Game/Track/M_TrackGlassParallax"
    path = f"{DEST}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_vector_parameter_value(mi, "GlassTint", u.LinearColor(*tint, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "InteriorLightScale", lit)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    return mi


def make_textured_prop_mi(name: str, base_tex, normal_tex, rough: float, spec: float, metal: float, tint=(0.82, 0.82, 0.82)):
    parent = assets.load_asset("/Game/Track/M_PropSurface")
    assert parent, "Missing /Game/Track/M_PropSurface"
    # Ensure M_PropSurface has Nanite usage enabled for Nanite ISM props
    edit.set_base_material_usage(parent, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(parent, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assets.save_loaded_asset(parent, False)

    path = f"{DEST}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_texture_parameter_value(mi, "BaseColor", base_tex)
    if normal_tex:
        edit.set_material_instance_texture_parameter_value(mi, "Normal", normal_tex)
    edit.set_material_instance_vector_parameter_value(mi, "Tint", u.LinearColor(*tint, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
    edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    return mi


def import_fbx_nanite(fbx_name: str, dest_folder: str, dest_name: str, mat_map: dict, fallback_err: float = 1.0, yaw_deg: float = 0.0):
    fbx_path = SRC / f"{fbx_name}.fbx"
    assert fbx_path.is_file(), f"Missing {fbx_path}"
    opts = u.FbxImportUI()
    opts.import_materials = False
    opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = False
    data.generate_lightmap_u_vs = False
    data.build_nanite = True
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    data.import_rotation = u.Rotator(0.0, yaw_deg, 0.0)

    task = u.AssetImportTask()
    task.filename = str(fbx_path.resolve())
    task.destination_path = dest_folder
    task.destination_name = dest_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{dest_folder}/{dest_name}")
    assert mesh, f"Failed importing {dest_folder}/{dest_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"No material match for {dest_name} slot '{sname}'"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = fallback_err
    mesh.set_editor_property("nanite_settings", ns)
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported Wave 2B Nanite {dest_folder}/{dest_name} "
        f"size=({box.max.x - box.min.x:.0f}, {box.max.y - box.min.y:.0f}, {box.max.z - box.min.z:.0f})cm "
        f"z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def main():
    if os.getenv("WAVE2B_MATERIALS_ONLY") == "1":
        make_weathered_mi("MI_Prop_RedAccent",  (0.44, 0.032, 0.026), 0.40, 0.08, 0.48, emis=(0.18, 0.012, 0.010), detail_kind="steel", tile_m=1.6, norm_str=0.45, rain=0.20, splash=0.24, dusk_boost=1.6)
        make_weathered_mi("MI_Prop_AmberLight", (0.68, 0.34, 0.020),  0.16, 0.05, 0.72, emis=(1.45, 0.68, 0.04),   detail_kind="steel", tile_m=1.0, norm_str=0.10, rain=0.0,  splash=0.0,  dusk_boost=2.6)
        u.log("WAVE2B_MATERIALS_ONLY=1: Updated MI_Prop_RedAccent & MI_Prop_AmberLight DuskEmissiveBoost cleanly.")
        return

    manifest_path = SRC / "manifest.json"
    assert manifest_path.is_file(), f"Missing {manifest_path}; run BuildWave2BProps.py first"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    textures = import_textures()

    # Build calibrated FIA daylight weathered PBR Material Instances
    panel_n = textures.get("T_RaceTransporter_Panel_Normal")
    mats = {
        "BodyYellow":   make_weathered_mi("MI_Prop_BodyYellow",   (0.56, 0.36, 0.025), 0.38, 0.14, 0.52, detail_kind="steel",    tile_m=1.4, norm_str=0.45, rain=0.22, splash=0.34),
        "MedicalWhite": make_weathered_mi("MI_Prop_MedicalWhite", (0.55, 0.56, 0.55),  0.34, 0.10, 0.54, detail_kind="steel",    tile_m=1.6, norm_str=0.35, rain=0.20, splash=0.28),
        "MedicalRed":   make_weathered_mi("MI_Prop_MedicalRed",   (0.46, 0.030, 0.024),0.32, 0.12, 0.54, detail_kind="steel",    tile_m=1.4, norm_str=0.30, rain=0.16, splash=0.22),
        "TrailerWhite": make_weathered_mi("MI_Prop_TrailerWhite", (0.54, 0.55, 0.56),  0.42, 0.14, 0.50, detail_kind="corrug",   tile_m=2.0, norm_str=0.58, rain=0.28, splash=0.32, override_normal=panel_n),
        "CabNavy":      make_weathered_mi("MI_Prop_CabNavy",      (0.036, 0.088, 0.21),0.30, 0.28, 0.58, detail_kind="steel",    tile_m=1.4, norm_str=0.32, rain=0.18, splash=0.26),
        "DarkSteel":    make_weathered_mi("MI_Prop_DarkSteel",    (0.055, 0.060, 0.068),0.46, 0.62, 0.50, detail_kind="steel",   tile_m=1.4, norm_str=0.68, rain=0.22, splash=0.32),
        "GalvSteel":    make_weathered_mi("MI_Prop_GalvSteel",    (0.44, 0.46, 0.48),  0.40, 0.78, 0.56, detail_kind="steel",    tile_m=1.2, norm_str=0.72, rain=0.24, splash=0.28),
        "Rubber":       make_weathered_mi("MI_Prop_Rubber",       (0.025, 0.027, 0.030),0.88, 0.00, 0.22, detail_kind="rubber",  tile_m=0.75,norm_str=0.95, rain=0.12, splash=0.36, scuff=0.35),
        "Concrete":     make_weathered_mi("MI_Prop_Concrete",     (0.30, 0.29, 0.27),  0.86, 0.00, 0.28, detail_kind="concrete", tile_m=2.4, norm_str=1.00, rain=0.40, splash=0.42),
        "RedAccent":    make_weathered_mi("MI_Prop_RedAccent",    (0.44, 0.032, 0.026),0.40, 0.08, 0.48, emis=(0.18, 0.012, 0.010), detail_kind="steel",    tile_m=1.6, norm_str=0.45, rain=0.20, splash=0.24, dusk_boost=1.6),
        "AmberLight":   make_weathered_mi("MI_Prop_AmberLight",   (0.68, 0.34, 0.020), 0.16, 0.05, 0.72, emis=(1.45, 0.68, 0.04), detail_kind="steel", tile_m=1.0, norm_str=0.10, rain=0.0, splash=0.0, dusk_boost=2.6),
        "CanopyFabric": make_weathered_mi("MI_Prop_CanopyFabric", (0.54, 0.54, 0.51),  0.84, 0.00, 0.22, detail_kind="corrug",   tile_m=1.8, norm_str=0.32, rain=0.28, splash=0.22),
        "Glass":        make_glass_mi("MI_Prop_Glass", tint=(0.015, 0.028, 0.042), rough=0.06, lit=0.16),
        "HutMetal":     make_textured_prop_mi("MI_MarshalHut_Metal",  textures["T_MarshalHut_Metal_Base"],  textures["T_MarshalHut_Metal_Normal"],  0.56, 0.46, 0.35, tint=(0.74, 0.75, 0.74)),
        "HutFrames":    make_textured_prop_mi("MI_MarshalHut_Frames", textures["T_MarshalHut_Frames_Base"], textures["T_MarshalHut_Frames_Normal"], 0.48, 0.50, 0.58, tint=(0.76, 0.77, 0.78)),
        "HutRusty":     make_textured_prop_mi("MI_MarshalHut_Rusty",  textures["T_MarshalHut_Rusty_Base"],  textures["T_MarshalHut_Rusty_Normal"],  0.74, 0.34, 0.25, tint=(0.76, 0.74, 0.72)),
        "RackRubber":   make_textured_prop_mi("MI_TyreRack_Rubber",   textures["T_TyreRack_Rubber_Base"],   textures["T_TyreRack_Rubber_Normal"],   0.88, 0.24, 0.00, tint=(0.72, 0.72, 0.72)),
        "RackSteel":    make_textured_prop_mi("MI_TyreRack_Steel",    textures["T_TyreRack_Steel_Base"],    textures["T_TyreRack_Steel_Normal"],    0.42, 0.56, 0.78, tint=(0.78, 0.80, 0.82)),
    }

    mon_ss = assets.load_asset("/Game/Track/Furniture/M_PitWallMonitors")
    mon_spa = assets.load_asset("/Game/Track/Spa/Furniture/M_SpaPitWallMonitors")
    mon_suz = assets.load_asset("/Game/Track/Suzuka/Furniture/M_SuzukaPitWallMonitors")
    assert mon_ss and mon_spa and mon_suz, "Missing circuit pit-wall monitor materials"

    mats_default = dict(mats)
    mats_default["PitMonitor"] = mon_ss

    # 1. Import all 8 primary Wave 2B Sketchfab Nanite hero props into /Game/Track/Props/
    for key in (
        "SM_RecoveryTelehandler",
        "SM_RecoveryFlatbed",
        "SM_MedicalVan",
        "SM_MarshalHut",
        "SM_HospitalityTent",
        "SM_RaceTransporter",
        "SM_TyreRack",
        "SM_PitWallTelemetryStand",
    ):
        assert key in manifest, f"Missing {key} in manifest"
        import_fbx_nanite(key, DEST, key, mats_default)

    # 2. Upgrade legacy blocky primitive meshes in-place across all 3 circuits!
    import_fbx_nanite("SM_MarshalHut",      "/Game/Track/Infield",          "SM_MarshalPost",      mats_default)
    import_fbx_nanite("SM_HospitalityTent", "/Game/Track/Infield",          "SM_HospitalityTent",  mats_default)
    import_fbx_nanite("SM_RaceTransporter", "/Game/Track/Infield",          "SM_RaceTransporter",  mats_default)
    import_fbx_nanite("SM_MarshalHut",      "/Game/Track/Suzuka/Furniture", "SM_SuzukaMarshalHut", mats_default)

    mats_ss = dict(mats, PitMonitor=mon_ss)
    mats_spa = dict(mats, PitMonitor=mon_spa)
    mats_suz = dict(mats, PitMonitor=mon_suz)
    import_fbx_nanite("SM_PitWallTelemetryStand", "/Game/Track/Furniture",        "SM_PitWallStand",       mats_ss,  yaw_deg=0.0)
    import_fbx_nanite("SM_PitWallTelemetryStand", "/Game/Track/Spa/Furniture",    "SM_SpaPitWallStand",    mats_spa, yaw_deg=180.0)
    import_fbx_nanite("SM_PitWallTelemetryStand", "/Game/Track/Suzuka/Furniture", "SM_SuzukaPitWallStand", mats_suz, yaw_deg=180.0)

    u.log("All Wave 2B Sketchfab CC-BY hero props & legacy replacements imported cleanly!")


if __name__ == "__main__":
    main()
