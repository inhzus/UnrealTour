"""Import Autodromo Nazionale Monza textures, materials & static meshes into /Game/Track/Monza/:
  - /Game/Track/Monza/Furniture/* (knockable 200/150/100/50m brake boards + T1 chicane bollard + FIA micro-furniture)
  - /Game/Track/Monza/Landmarks/* (Closed solid Nanite SM_MonzaOvalBridge, SM_MonzaOvalBanking,
      SM_MonzaPitBuilding, SM_MonzaRaceControlTower, SM_MonzaMainGrandstand, SM_MonzaBankGrandstand,
      SM_MonzaStartGantry, SM_MonzaCanopyReflProxy)

Run after BuildMonzaAssets.py & CreateMonzaMaterials.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/Monza/ImportMonzaAssets.py
"""

from __future__ import annotations

import sys
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[3]
_TRACK_TOOLS_DIR = str((ROOT / "Tools" / "Track").resolve())
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
SRC = ROOT / "Saved" / "MonzaAssets"

FURN_DEST = "/Game/Track/Monza/Furniture"
LAND_DEST = "/Game/Track/Monza/Landmarks"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def import_texture(png_name: str, dest_folder: str, srgb: bool = True, never_stream: bool = False):
    src_path = SRC / f"{png_name}.png"
    assert src_path.is_file(), f"Missing {src_path}"
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(src_path.resolve()))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", png_name)
    tools.import_asset_tasks([task])
    tex = assets.load_asset(f"{dest_folder}/{png_name}")
    assert tex, f"Failed importing texture {dest_folder}/{png_name}"
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    if never_stream:
        tex.set_editor_property("never_stream", True)
        tex.set_editor_property("lod_bias", 0)
    assert assets.save_loaded_asset(tex, False)
    return tex


def new_material(folder: str, name: str):
    path = f"{folder}/{name}"
    m = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(m)
    return m


def node(mat, kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, pin, out=""):
    assert edit.connect_material_expressions(a, out, b, pin)


def out(expr, prop, ch=""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def make_weathered_mi(
    folder,
    name,
    rgb,
    rough,
    metal,
    spec=0.42,
    emis=(0.0, 0.0, 0.0),
    detail_kind="concrete",
    tile_m=2.4,
    norm_str=0.88,
    rain=0.38,
    splash=0.38,
    scuff=0.0,
    cap=0.60,
):
    parent = assets.load_asset("/Game/Track/M_TrackArchWeathered")
    assert parent, "Missing /Game/Track/M_TrackArchWeathered"
    path = f"{folder}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*rgb, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
    edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
    edit.set_material_instance_vector_parameter_value(mi, "Emissive", u.LinearColor(*emis, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "DetailTileM", tile_m)
    edit.set_material_instance_scalar_parameter_value(mi, "NormalStrength", norm_str)
    edit.set_material_instance_scalar_parameter_value(mi, "RainGrimeStrength", rain)
    edit.set_material_instance_scalar_parameter_value(mi, "BaseSplashStrength", splash)
    edit.set_material_instance_scalar_parameter_value(mi, "TyreScuffStrength", scuff)
    edit.set_material_instance_scalar_parameter_value(mi, "AlbedoCap", cap)
    p = "/Game/Track/PBR"
    if detail_kind == "steel":
        dn, do, rb = f"{p}/T_PBR_GalvanizedSteel_Normal", f"{p}/T_PBR_GalvanizedSteel_ORM", 0.42
    elif detail_kind == "rubber":
        dn, do, rb = f"{p}/T_PBR_RubberTread_Normal", f"{p}/T_PBR_RubberTread_ORM", 0.90
    elif detail_kind == "corrug":
        dn, do, rb = f"{p}/T_PBR_CorrugatedMetal_Normal", f"{p}/T_PBR_CorrugatedMetal_ORM", 0.48
    else:
        dn, do, rb = f"{p}/T_PBR_ConcreteFormwork_Normal", f"{p}/T_PBR_ConcreteFormwork_ORM", 0.84
    det_n = assets.load_asset(dn)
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


def make_glass_mi(folder, name, tint=(0.018, 0.036, 0.056), rough=0.07, lit=0.24):
    parent = assets.load_asset("/Game/Track/M_TrackGlassParallax")
    assert parent, "Missing /Game/Track/M_TrackGlassParallax"
    path = f"{folder}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, folder, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_vector_parameter_value(mi, "GlassTint", u.LinearColor(*tint, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "InteriorLightScale", lit)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    return mi


def make_textured_mat(folder, name, tex, rough=0.48, metal=0.0, spec=0.48, emissive_scale=0.0, dusk_emissive_boost=0.0):
    from TrackWetnessHelper import apply_trackside_wetness

    mat = new_material(folder, name)
    mat.set_editor_property("two_sided", False)
    ts = node(
        mat,
        "TextureSample",
        -560,
        -180,
        texture=tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        sampler_source=WRAP,
    )
    dry_r = node(mat, "Constant", -420, 40, r=rough)
    dry_m = node(mat, "Constant", -420, 160, r=metal)
    dry_s = node(mat, "Constant", -420, 280, r=spec)
    out(dry_m, "METALLIC")

    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    if weather_mpc is not None:
        apply_trackside_wetness(
            mat, weather_mpc, (ts, "RGB"), dry_r, dry_s, None,
            albedo_dark=0.72, sat_boost=1.06, wet_min_rough=0.22, wet_rough_scale=0.42,
            wet_spec=0.56, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26,
            far_min_rough=0.38, connect_outputs=True,
        )
    else:
        out(ts, "BASE_COLOR", "RGB")
        out(dry_r, "ROUGHNESS")
        out(dry_s, "SPECULAR")

    venue_mpc_path = "/Game/Track/ArchKit/Materials/MPC_TrackVenueLighting"
    venue_mpc = assets.load_asset(venue_mpc_path) if assets.does_asset_exist(venue_mpc_path) else None
    if (emissive_scale > 0.0 or dusk_emissive_boost > 0.0) and venue_mpc is not None:
        dusk_w = node(mat, "CollectionParameter", -560, 460, collection=venue_mpc, parameter_name="DuskEmissiveWeight")
        p_col = u.CustomInput(); p_col.set_editor_property("input_name", "Col")
        p_dw = u.CustomInput(); p_dw.set_editor_property("input_name", "DuskW")
        emis_expr = node(
            mat, "Custom", -220, 420,
            description="Track 3.1 Dusk/Weather-scaled Monza signage emissive",
            inputs=[p_col, p_dw],
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code=f"return Col * ({emissive_scale:.4f} + {dusk_emissive_boost:.4f} * saturate(DuskW));",
        )
        wire(ts, emis_expr, "Col", "RGB")
        wire(dusk_w, emis_expr, "DuskW")
        out(emis_expr, "EMISSIVE_COLOR")
    elif emissive_scale > 0.0:
        mul = node(mat, "Multiply", -240, 400)
        wire(ts, mul, "A", "RGB")
        wire(node(mat, "Constant", -440, 460, r=emissive_scale), mul, "B")
        out(mul, "EMISSIVE_COLOR")
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    return mat


def import_obj(mesh_name: str, dest_folder: str, mat_map: dict, enable_nanite: bool = True,
               fallback_err: float = 1.0, ray_tracing: bool = False, gen_df: bool = False):
    obj_path = SRC / f"{mesh_name}.obj"
    assert obj_path.is_file(), f"Missing {obj_path}"
    opts = u.FbxImportUI()
    opts.import_materials = False
    opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = False
    data.generate_lightmap_u_vs = False
    data.build_nanite = enable_nanite
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
    task.destination_path = dest_folder
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{dest_folder}/{mesh_name}")
    assert mesh, f"Failed importing {dest_folder}/{mesh_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"No material match for {mesh_name} slot {sname}"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = enable_nanite
    ns.fallback_relative_error = fallback_err
    mesh.set_editor_property("nanite_settings", ns)
    if ray_tracing:
        try:
            mesh.set_editor_property("support_ray_tracing", True)
        except Exception:
            pass
    if gen_df:
        try:
            mesh.set_editor_property("generate_mesh_distance_field", True)
        except Exception:
            pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {dest_folder}/{mesh_name} (Nanite={enable_nanite}) "
        f"bounds X=[{box.min.x:.1f}..{box.max.x:.1f}] Y=[{box.min.y:.1f}..{box.max.y:.1f}] Z=[{box.min.z:.1f}..{box.max.z:.1f}]"
    )
    return mesh


def main():
    t_b200 = import_texture("T_Monza_BrakeBoard_200", FURN_DEST, srgb=True)
    t_b150 = import_texture("T_Monza_BrakeBoard_150", FURN_DEST, srgb=True)
    t_b100 = import_texture("T_Monza_BrakeBoard_100", FURN_DEST, srgb=True)
    t_b50 = import_texture("T_Monza_BrakeBoard_50", FURN_DEST, srgb=True)
    t_bollard = import_texture("T_Monza_ChicaneBollard", FURN_DEST, srgb=True)
    t_speed80 = import_texture("T_Monza_PitSpeed_80", FURN_DEST, srgb=True)
    t_led = import_texture("T_Monza_MarshalLED_Green", FURN_DEST, srgb=True)
    t_pitmon = import_texture("T_Monza_PitWallMonitors", FURN_DEST, srgb=True)
    t_bigscreen = import_texture("T_Monza_BigScreen", FURN_DEST, srgb=True, never_stream=True)
    t_gantry = import_texture("T_Monza_GantryBanner", LAND_DEST, srgb=True, never_stream=True)
    t_pitbanner = import_texture("T_Monza_PitBanner", LAND_DEST, srgb=True)
    t_timing = import_texture("T_Monza_TimingTower", LAND_DEST, srgb=True)

    canopy_proxy_mat = assets.load_asset("/Game/Track/Monza/Materials/M_MonzaCanopyReflProxy")
    assert canopy_proxy_mat, "Missing M_MonzaCanopyReflProxy; run CreateMonzaMaterials.py first"

    furn_mats = {
        "GalvSteel": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_GalvSteel", (0.42, 0.44, 0.46), 0.44, 0.72, 0.54, detail_kind="steel", tile_m=1.2, norm_str=0.88, rain=0.28, splash=0.34),
        "DarkSteel": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_DarkSteel", (0.048, 0.052, 0.062), 0.48, 0.54, 0.48, detail_kind="steel", tile_m=1.4, norm_str=0.78, rain=0.24, splash=0.32),
        "WhiteSteel": make_weathered_mi(LAND_DEST, "MI_MonzaLand_WhiteSteel", (0.46, 0.47, 0.46), 0.46, 0.18, 0.48, detail_kind="steel", tile_m=1.8, norm_str=0.46, rain=0.34, splash=0.32),
        "RubberBelt": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_RubberBelt", (0.028, 0.030, 0.033), 0.88, 0.0, 0.24, detail_kind="rubber", tile_m=0.85, norm_str=1.18, rain=0.18, splash=0.36, scuff=0.78),
        "BoardEdge": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_BoardEdge", (0.14, 0.15, 0.16), 0.74, 0.0, 0.30, detail_kind="concrete", tile_m=1.6, norm_str=0.45, rain=0.22, splash=0.26),
        "MonzaRed": make_weathered_mi(LAND_DEST, "MI_MonzaLand_Red", (0.44, 0.024, 0.020), 0.48, 0.05, 0.44, detail_kind="corrug", tile_m=1.8, norm_str=0.65, rain=0.28, splash=0.32, scuff=0.25),
        "MonzaGreen": make_weathered_mi(LAND_DEST, "MI_MonzaLand_Green", (0.020, 0.220, 0.058), 0.50, 0.04, 0.42, detail_kind="corrug", tile_m=1.8, norm_str=0.62, rain=0.28, splash=0.32),
        "RedReflector": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_RedRefl", (0.56, 0.04, 0.03), 0.24, 0.10, 0.68, emis=(0.24, 0.015, 0.01), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "DrainSump": make_weathered_mi(FURN_DEST, "MI_MonzaFurn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10, detail_kind="concrete", tile_m=1.0, norm_str=0.25, rain=0.0, splash=0.0),
        "Concrete": make_weathered_mi(LAND_DEST, "MI_MonzaLand_Concrete", (0.33, 0.32, 0.29), 0.86, 0.0, 0.28, detail_kind="concrete", tile_m=2.8, norm_str=1.08, rain=0.46, splash=0.44, scuff=0.28),
        "HistoricConcrete": make_weathered_mi(LAND_DEST, "MI_MonzaLand_HistoricConcrete", (0.26, 0.25, 0.22), 0.90, 0.0, 0.24, detail_kind="concrete", tile_m=2.6, norm_str=1.18, rain=0.58, splash=0.52, scuff=0.32),
        "OvalDeck": make_weathered_mi(LAND_DEST, "MI_MonzaLand_OvalDeck", (0.22, 0.21, 0.19), 0.92, 0.0, 0.22, detail_kind="concrete", tile_m=3.0, norm_str=1.10, rain=0.52, splash=0.42),
        "BoardFace_200": make_textured_mat(FURN_DEST, "M_MonzaBrakeBoard_200", t_b200, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_150": make_textured_mat(FURN_DEST, "M_MonzaBrakeBoard_150", t_b150, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_100": make_textured_mat(FURN_DEST, "M_MonzaBrakeBoard_100", t_b100, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_50": make_textured_mat(FURN_DEST, "M_MonzaBrakeBoard_50", t_b50, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BollardFace": make_textured_mat(FURN_DEST, "M_MonzaChicaneBollard", t_bollard, rough=0.58, spec=0.38, dusk_emissive_boost=0.20),
        "PitSpeed80": make_textured_mat(FURN_DEST, "M_MonzaPitSpeed_80", t_speed80, rough=0.46, spec=0.48, dusk_emissive_boost=0.28),
        "MarshalLED": make_textured_mat(FURN_DEST, "M_MonzaMarshalLED_Green", t_led, rough=0.22, spec=0.55, emissive_scale=1.18, dusk_emissive_boost=1.20),
        "PitMonitor": make_textured_mat(FURN_DEST, "M_MonzaPitWallMonitors", t_pitmon, rough=0.18, spec=0.60, emissive_scale=0.85, dusk_emissive_boost=1.35),
        "MonzaBigScreen": make_textured_mat(FURN_DEST, "M_MonzaBigScreen", t_bigscreen, rough=0.22, metal=0.06, spec=0.58, emissive_scale=0.72, dusk_emissive_boost=1.45),
    }

    sopra_mat = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Monza_SopraelevataConcrete")
    glass_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Monza_GlassParallax")
    hazard_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_HazardYellow")
    ceil_emis_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_CeilingLightEmis")
    trim_weathered = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWeathered")
    trim_warm = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWarm")

    land_mats = dict(furn_mats)
    land_mats.update({
        "HistoricConcrete": sopra_mat or furn_mats["HistoricConcrete"],
        "OvalDeck": sopra_mat or furn_mats["OvalDeck"],
        "Cladding": make_weathered_mi(LAND_DEST, "MI_MonzaLand_Cladding", (0.48, 0.49, 0.50), 0.54, 0.16, 0.44, detail_kind="corrug", tile_m=2.2, norm_str=0.94, rain=0.44, splash=0.40),
        "SeatDark": make_weathered_mi(LAND_DEST, "MI_MonzaLand_SeatDark", (0.042, 0.056, 0.088), 0.72, 0.02, 0.32, detail_kind="concrete", tile_m=2.2, norm_str=0.45, rain=0.22, splash=0.22),
        "SeatRed": make_weathered_mi(LAND_DEST, "MI_MonzaLand_SeatRed", (0.36, 0.032, 0.028), 0.68, 0.02, 0.34, detail_kind="concrete", tile_m=2.2, norm_str=0.45, rain=0.22, splash=0.22),
        "ArchGlass": glass_w2 or make_glass_mi(LAND_DEST, "MI_MonzaLand_ArchGlass", tint=(0.018, 0.036, 0.056), rough=0.07, lit=0.24),
        "HazardYellow": hazard_w2 or furn_mats["BoardEdge"],
        "CeilingLight": ceil_emis_w2 or furn_mats["WhiteSteel"],
        "TrimWeathered": trim_weathered or furn_mats["DarkSteel"],
        "TrimWarm": trim_warm or furn_mats["Concrete"],
        "GantryBanner": make_textured_mat(LAND_DEST, "M_MonzaGantryBanner", t_gantry, rough=0.48, spec=0.44, dusk_emissive_boost=0.38),
        "PitBanner": make_textured_mat(LAND_DEST, "M_MonzaPitBanner", t_pitbanner, rough=0.46, spec=0.46, dusk_emissive_boost=0.34),
        "TimingTower": make_textured_mat(LAND_DEST, "M_MonzaTimingTower", t_timing, rough=0.20, spec=0.58, emissive_scale=0.78, dusk_emissive_boost=1.40),
        "CanopyProxy": canopy_proxy_mat,
    })

    # 1. Knockable FIA brake boards (200/150/100/50 m) & T1 escape bollard (non-Nanite Chaos dynamic rigid bodies)
    for bname in (
        "SM_MonzaBrakeBoard_200",
        "SM_MonzaBrakeBoard_150",
        "SM_MonzaBrakeBoard_100",
        "SM_MonzaBrakeBoard_50",
        "SM_MonzaChicaneBollard",
    ):
        import_obj(bname, FURN_DEST, furn_mats, enable_nanite=False)

    # 2. Trackside Nanite micro-furniture
    for fname in (
        "SM_MonzaTyreConveyorBelt",
        "SM_MonzaMarshalLEDPanel",
        "SM_MonzaMarshalHut",
        "SM_MonzaPitWallStand",
        "SM_MonzaPitSpeedSign_80",
        "SM_MonzaArmcoPostReflector",
        "SM_MonzaDrainageGrate",
        "SM_MonzaBigScreen",
    ):
        import_obj(fname, FURN_DEST, furn_mats, enable_nanite=True)

    # 3. Closed solid Nanite Sopraelevata bridge (ray-tracing + distance-field enabled!) & Monza landmarks
    import_obj("SM_MonzaOvalBridge", LAND_DEST, land_mats, enable_nanite=True, ray_tracing=True, gen_df=True)
    for lname in (
        "SM_MonzaOvalBanking",
        "SM_MonzaPitBuilding",
        "SM_MonzaRaceControlTower",
        "SM_MonzaMainGrandstand",
        "SM_MonzaBankGrandstand",
        "SM_MonzaStartGantry",
    ):
        import_obj(lname, LAND_DEST, land_mats, enable_nanite=True, gen_df=True)

    # 4. Low-poly opaque canopy reflection proxy (ray-tracing enabled!)
    import_obj("SM_MonzaCanopyReflProxy", LAND_DEST, land_mats, enable_nanite=False, ray_tracing=True, gen_df=False)

    u.log("All Monza Wave 1 furniture, Sopraelevata bridge, landmarks & reflection proxy imported cleanly!")


if __name__ == "__main__":
    main()
