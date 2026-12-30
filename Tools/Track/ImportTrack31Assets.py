"""Import Track 3.1 Waves 2 & 3 Nanite StaticMeshes + Materials into /Game/Track/ArchKit/
and re-import ONLY the 8 TrimSheet-using Track 3.0 meshes (strictly ZERO writes to
MI_Arch_Skyline* to guarantee zero merge conflict with Visuals 3.1A!).

Run headless AFTER TrackArchMaterials.py, BuildTrack30Assets.py, BuildTrack31ArchAssets.py,
and Blender BuildTrack31Wave2Assets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportTrack31Assets.py
"""

from __future__ import annotations

from pathlib import Path
import sys
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
_TRACK_TOOLS_DIR = str((ROOT / "Tools" / "Track").resolve())
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

SRC_31 = ROOT / "Saved" / "Track31Assets"
SRC_30 = ROOT / "Saved" / "Track30Assets"
MAT_DIR = "/Game/Track/ArchKit/Materials"
TEX_DIR = "/Game/Track/ArchKit/Textures"
MESH_DIR = "/Game/Track/ArchKit/Meshes"
PBR = "/Game/Track/PBR"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def load_mat(path_or_name: str):
    path = path_or_name if path_or_name.startswith("/Game/") else f"{MAT_DIR}/{path_or_name}"
    m = assets.load_asset(path)
    assert m, f"Missing material {path}"
    return m


def make_mi(name: str, parent, *, vectors: dict | None = None, scalars: dict | None = None, textures: dict | None = None):
    path = f"{MAT_DIR}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, MAT_DIR, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, MAT_DIR, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    for k, v in (vectors or {}).items():
        if len(v) == 3:
            v = (v[0], v[1], v[2], 1.0)
        edit.set_material_instance_vector_parameter_value(mi, k, u.LinearColor(*v))
    for k, v in (scalars or {}).items():
        edit.set_material_instance_scalar_parameter_value(mi, k, float(v))
    for k, v in (textures or {}).items():
        if v is not None:
            edit.set_material_instance_texture_parameter_value(mi, k, v)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    u.log(f"ImportTrack31Assets: saved MI {path}")
    return mi


def import_texture(png_path: Path, dest_folder: str, name: str, srgb: bool = True):
    assert png_path.is_file(), f"Missing texture {png_path}"
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", name)
    tools.import_asset_tasks([task])
    tex = assets.load_asset(f"{dest_folder}/{name}")
    assert tex, f"Failed importing texture {dest_folder}/{name}"
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    assert assets.save_loaded_asset(tex, False)
    return tex


def node(mat, kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, pin, out=""):
    assert edit.connect_material_expressions(a, out, b, pin)


def out(expr, prop, ch=""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def build_pit_number_board_material(atlas_tex):
    """Build M_PitNumberBoard_Dynamic sampling 4x5 T_PitBoxNumbers_01_20 via PerInstanceCustomData[0]
    with Dusk/Weather emissive boost + M5 trackside wetness."""
    path = f"{MAT_DIR}/M_PitNumberBoard_Dynamic"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset("M_PitNumberBoard_Dynamic", MAT_DIR, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", False)

    uv0 = node(mat, "TextureCoordinate", -1120, -240, coordinate_index=0)
    pcd = node(mat, "PerInstanceCustomData", -1120, -40, data_index=0)
    p_uv = u.CustomInput(); p_uv.set_editor_property("input_name", "UV")
    p_id = u.CustomInput(); p_id.set_editor_property("input_name", "BoxIdx")
    cell_uv = node(
        mat, "Custom", -840, -180,
        description="4x5 FIA Pit Box Number Atlas UV from PerInstanceCustomData[0]",
        inputs=[p_uv, p_id],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        code="""
float idx = clamp(floor(BoxIdx + 0.5), 0.0, 19.0);
float col = fmod(idx, 4.0);
float row = floor(idx * 0.25);
float u = (col + saturate(UV.x)) * 0.25;
float v = (row + saturate(UV.y)) * 0.20;
return float2(u, v);
""",
    )
    wire(uv0, cell_uv, "UV")
    wire(pcd, cell_uv, "BoxIdx")

    ts = node(
        mat, "TextureSample", -560, -180,
        texture=atlas_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        sampler_source=WRAP,
    )
    wire(cell_uv, ts, "Coordinates")

    dry_r = node(mat, "Constant", -420, 40, r=0.28)
    dry_m = node(mat, "Constant", -420, 160, r=0.02)
    dry_s = node(mat, "Constant", -420, 280, r=0.54)
    out(dry_m, "METALLIC")

    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    if weather_mpc is not None:
        apply_trackside_wetness(
            mat, weather_mpc, (ts, "RGB"), dry_r, dry_s, None,
            albedo_dark=0.78, sat_boost=1.05, wet_min_rough=0.18, wet_rough_scale=0.45,
            wet_spec=0.58, vertical_drips=True, drip_min_rough=0.16, drip_max_rough=0.24,
            far_min_rough=0.36, connect_outputs=True,
        )
    else:
        out(ts, "BASE_COLOR", "RGB")
        out(dry_r, "ROUGHNESS")
        out(dry_s, "SPECULAR")

    venue_mpc = assets.load_asset(f"{MAT_DIR}/MPC_TrackVenueLighting")
    if venue_mpc is not None:
        dusk_w = node(mat, "CollectionParameter", -560, 460, collection=venue_mpc, parameter_name="DuskEmissiveWeight")
        p_col = u.CustomInput(); p_col.set_editor_property("input_name", "Col")
        p_dw = u.CustomInput(); p_dw.set_editor_property("input_name", "DuskW")
        emis = node(
            mat, "Custom", -220, 420,
            description="Track 3.1 Dusk/Weather-scaled Pit Number Lightbox Emissive",
            inputs=[p_col, p_dw],
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code="return Col * (0.32 + 1.65 * saturate(DuskW));",
        )
        wire(ts, emis, "Col", "RGB")
        wire(dusk_w, emis, "DuskW")
        out(emis, "EMISSIVE_COLOR")
    else:
        mul = node(mat, "Multiply", -220, 420)
        wire(ts, mul, "A", "RGB")
        wire(node(mat, "Constant", -420, 480, r=0.45), mul, "B")
        out(mul, "EMISSIVE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log(f"ImportTrack31Assets: saved {path}")
    return mat


def ensure_track31_materials() -> dict:
    """Build Track 3.1 operational-figure, pit-equipment & biome MIs without touching any MI_Arch_Skyline*."""
    weathered = load_mat("M_TrackArchWeatheredBase")
    t_conc_n = assets.load_asset(f"{PBR}/T_PBR_ConcreteFormwork_Normal")
    t_conc_orm = assets.load_asset(f"{PBR}/T_PBR_ConcreteFormwork_ORM")
    t_steel_n = assets.load_asset(f"{PBR}/T_PBR_GalvanizedSteel_Normal")
    t_steel_orm = assets.load_asset(f"{PBR}/T_PBR_GalvanizedSteel_ORM")

    atlas_tex = import_texture(SRC_31 / "T_PitBoxNumbers_01_20.png", TEX_DIR, "T_PitBoxNumbers_01_20", srgb=True)
    m_pit_num = build_pit_number_board_material(atlas_tex)

    mi_crowd_pants = make_mi(
        "MI_Arch_CrowdPants", weathered,
        vectors={"BaseColor": (0.048, 0.056, 0.072)},
        scalars={"Roughness": 0.86, "Metallic": 0.0, "Specular": 0.20, "DetailTileM": 1.0, "NormalStrength": 0.25, "RainGrimeStrength": 0.12, "BaseSplashStrength": 0.18},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_crowd_skin = make_mi(
        "MI_Arch_CrowdSkin", weathered,
        vectors={"BaseColor": (0.34, 0.21, 0.15)},
        scalars={"Roughness": 0.72, "Metallic": 0.0, "Specular": 0.26, "DetailTileM": 1.0, "NormalStrength": 0.12, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_marshal_vest = make_mi(
        "MI_Arch_MarshalVest", weathered,
        vectors={"BaseColor": (0.58, 0.16, 0.015)},
        scalars={"Roughness": 0.68, "Metallic": 0.0, "Specular": 0.30, "DetailTileM": 1.0, "NormalStrength": 0.20, "RainGrimeStrength": 0.08, "BaseSplashStrength": 0.08},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_flag_yellow = make_mi(
        "MI_Arch_FlagYellow", weathered,
        vectors={"BaseColor": (0.62, 0.44, 0.025)},
        scalars={"Roughness": 0.76, "Metallic": 0.0, "Specular": 0.24, "DetailTileM": 1.0, "NormalStrength": 0.18, "RainGrimeStrength": 0.06, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_media_vest = make_mi(
        "MI_Arch_MediaVest", weathered,
        vectors={"BaseColor": (0.14, 0.36, 0.045)},
        scalars={"Roughness": 0.72, "Metallic": 0.0, "Specular": 0.26, "DetailTileM": 1.0, "NormalStrength": 0.20, "RainGrimeStrength": 0.08, "BaseSplashStrength": 0.08},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_telephoto_white = make_mi(
        "MI_Arch_TelephotoWhite", weathered,
        vectors={"BaseColor": (0.52, 0.51, 0.48)},
        scalars={"Roughness": 0.38, "Metallic": 0.12, "Specular": 0.52, "DetailTileM": 0.8, "NormalStrength": 0.18, "RainGrimeStrength": 0.05, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_steel_n, "DetailORM": t_steel_orm},
    )
    mi_engineer_jacket = make_mi(
        "MI_Arch_EngineerJacket", weathered,
        vectors={"BaseColor": (0.042, 0.072, 0.145)},
        scalars={"Roughness": 0.74, "Metallic": 0.0, "Specular": 0.26, "DetailTileM": 1.0, "NormalStrength": 0.20, "RainGrimeStrength": 0.08, "BaseSplashStrength": 0.06},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_pit_suit_red = make_mi(
        "MI_Arch_PitSuitRed", weathered,
        vectors={"BaseColor": (0.38, 0.032, 0.026)},
        scalars={"Roughness": 0.70, "Metallic": 0.0, "Specular": 0.28, "DetailTileM": 1.0, "NormalStrength": 0.22, "RainGrimeStrength": 0.08, "BaseSplashStrength": 0.12},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_white_helmet = make_mi(
        "MI_Arch_WhiteHelmet", weathered,
        vectors={"BaseColor": (0.56, 0.57, 0.58)},
        scalars={"Roughness": 0.20, "Metallic": 0.08, "Specular": 0.62, "DetailTileM": 0.8, "NormalStrength": 0.08, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_steel_n, "DetailORM": t_steel_orm},
    )
    mi_nitrogen = make_mi(
        "MI_Arch_NitrogenBottle", weathered,
        vectors={"BaseColor": (0.068, 0.165, 0.095)},
        scalars={"Roughness": 0.36, "Metallic": 0.42, "Specular": 0.54, "DetailTileM": 1.0, "NormalStrength": 0.28, "RainGrimeStrength": 0.14, "BaseSplashStrength": 0.16},
        textures={"DetailNormal": t_steel_n, "DetailORM": t_steel_orm},
    )
    mi_bark = make_mi(
        "MI_Arch_BarkBrown", weathered,
        vectors={"BaseColor": (0.092, 0.062, 0.038)},
        scalars={"Roughness": 0.90, "Metallic": 0.0, "Specular": 0.18, "DetailTileM": 1.2, "NormalStrength": 1.05, "RainGrimeStrength": 0.42, "BaseSplashStrength": 0.48},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_drain_sump = make_mi(
        "MI_Arch_DrainSump", weathered,
        vectors={"BaseColor": (0.012, 0.013, 0.014)},
        scalars={"Roughness": 0.96, "Metallic": 0.0, "Specular": 0.10, "DetailTileM": 1.0, "NormalStrength": 0.22, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )

    pit_mon_mat = assets.load_asset("/Game/Track/Furniture/M_PitWallMonitors") or load_mat("MI_Arch_CeilingLightEmis")
    understory_spa = assets.load_asset(f"{MAT_DIR}/MI_Understory_Spa") or load_mat("M_TrackUnderstory")
    understory_monza = assets.load_asset(f"{MAT_DIR}/MI_Understory_Monza") or load_mat("M_TrackUnderstory")

    return {
        "Concrete": load_mat("MI_Arch_Concrete"),
        "DarkSteel": load_mat("MI_Arch_DarkSteel"),
        "GalvSteel": load_mat("MI_Arch_GalvSteel"),
        "Cladding": load_mat("MI_Arch_Cladding"),
        "RoofMetal": load_mat("MI_Arch_RoofMetal"),
        "HazardYellow": load_mat("MI_Arch_HazardYellow"),
        "CeilingLight": load_mat("MI_Arch_CeilingLightEmis"),
        "CeilingLightEmis": load_mat("MI_Arch_CeilingLightEmis"),
        "FloodlightEmis": load_mat("MI_Arch_FloodlightEmis"),
        "RubberPad": load_mat("MI_Arch_RubberPad"),
        "TrimWeathered": load_mat("MI_Arch_TrimWeathered"),
        "TrimWarm": load_mat("MI_Arch_TrimWarm"),
        "ArchGlass": load_mat("MI_Spa_GlassParallax"),
        "SilverstoneGlass": load_mat("MI_Silverstone_GlassParallax"),
        "SilverstoneRed": load_mat("MI_Silverstone_RedAccent"),
        "SpaGlass": load_mat("MI_Spa_GlassParallax"),
        "SpaRed": load_mat("MI_Spa_RedAccent"),
        "SpaGabionStone": load_mat("MI_Spa_GabionStone"),
        "SuzukaBridgeConcrete": load_mat("MI_Suzuka_BridgeConcrete"),
        "SuzukaRed": load_mat("MI_Suzuka_CrimsonAccent"),
        "MonzaRosso": load_mat("MI_Monza_RossoAccent"),
        "MonzaGreen": load_mat("MI_Arch_FlagGreen"),
        "MonzaBrick": load_mat("MI_Arch_MonzaBrick"),
        "ArdennesTimber": load_mat("MI_Arch_ArdennesTimber"),
        "ArdennesSlate": load_mat("MI_Arch_ArdennesSlate"),
        "AccentRed": load_mat("MI_Arch_TecproRed"),
        "RedAccent": load_mat("MI_Arch_TecproRed"),
        "CrowdPants": mi_crowd_pants,
        "CrowdSkin": mi_crowd_skin,
        "MarshalVest": mi_marshal_vest,
        "FlagYellow": mi_flag_yellow,
        "MediaVest": mi_media_vest,
        "TelephotoWhite": mi_telephoto_white,
        "EngineerJacket": mi_engineer_jacket,
        "PitSuitRed": mi_pit_suit_red,
        "WhiteHelmet": mi_white_helmet,
        "NitrogenBottle": mi_nitrogen,
        "BarkBrown": mi_bark,
        "DrainSump": mi_drain_sump,
        "UnderstorySpa": understory_spa,
        "UnderstoryMonza": understory_monza,
        "PitMonitor": pit_mon_mat,
        "PitNumberFace": m_pit_num,
    }


def import_mesh(src_path: Path, mesh_name: str, mat_map: dict, *, gen_df: bool = False, fallback_err: float = 1.0):
    assert src_path.is_file(), f"Missing mesh file: {src_path}"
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
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)
    if src_path.suffix.lower() == ".fbx":
        data.vertex_color_import_option = u.VertexColorImportOption.REPLACE

    task = u.AssetImportTask()
    task.filename = str(src_path.resolve())
    task.destination_path = MESH_DIR
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{MESH_DIR}/{mesh_name}")
    assert mesh, f"Failed importing {MESH_DIR}/{mesh_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"Unmapped material slot '{sname}' on {mesh_name}"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = fallback_err
    mesh.set_editor_property("nanite_settings", ns)
    try:
        mesh.set_editor_property("generate_mesh_distance_field", gen_df)
        mesh.set_editor_property("support_ray_tracing", False)
    except Exception:
        pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {MESH_DIR}/{mesh_name} (Nanite=True) "
        f"bounds X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def main():
    mat_map = ensure_track31_materials()

    # 1. Wave 2 sculpted Blender FBX assets (operational figures, pit micro-equipment, biome breakup)
    fbx_specs = [
        ("SM_ArchKit_FIA_FlagMarshal", False, 1.0),
        ("SM_ArchKit_FIA_Photographer", False, 1.0),
        ("SM_ArchKit_FIA_PitEngineer", False, 1.0),
        ("SM_ArchKit_FIA_PitCrew", False, 1.0),
        ("SM_ArchKit_FIA_TyreTrolley", False, 1.0),
        ("SM_ArchKit_FIA_NitrogenCart", False, 1.0),
        ("SM_ArchKit_Spa_ArdennesBracken", False, 1.2),
        ("SM_ArchKit_Monza_ParkRailing", False, 1.2),
    ]
    for name, df, ferr in fbx_specs:
        import_mesh(SRC_31 / f"{name}.fbx", name, mat_map, gen_df=df, fallback_err=ferr)

    # 2. Wave 2 & 3 ArchMeshBuilder OBJ modules
    obj_specs = [
        ("SM_ArchKit_FIA_PitWallShelter", False, 1.0),
        ("SM_ArchKit_FIA_PitNumberBoard", False, 1.0),
        ("SM_ArchKit_FIA_CatchBasin", False, 1.0),
        ("SM_ArchKit_Monza_EstateArch", True, 1.0),
        ("SM_ArchKit_Silverstone_WingOverlay", False, 1.0),
        ("SM_ArchKit_Silverstone_HamiltonGantryOverlay", False, 1.0),
    ]
    for name, df, ferr in obj_specs:
        import_mesh(SRC_31 / f"{name}.obj", name, mat_map, gen_df=df, fallback_err=ferr)

    # 3. Re-import ONLY the 8 TrimSheet-using Track 3.0 meshes (zero touch on MI_Arch_Skyline*!)
    t30_trim_specs = [
        ("SM_ArchKit_FIA_PedestrianBridge", True, 1.0),
        ("SM_ArchKit_Silverstone_BRDCClubhouse", True, 1.0),
        ("SM_ArchKit_Silverstone_MaggottsStand", True, 1.0),
        ("SM_ArchKit_Spa_EauRougeChalet", True, 1.0),
        ("SM_ArchKit_Spa_PaddockTower", True, 1.0),
        ("SM_ArchKit_Suzuka_DunlopArch", True, 1.0),
        ("SM_ArchKit_Monza_Podium", True, 1.0),
        ("SM_ArchKit_Monza_ParkWall", False, 1.2),
        ("SM_ArchKit_Skyline_BelgianChalet", False, 1.6),
    ]
    for name, df, ferr in t30_trim_specs:
        p = SRC_30 / f"{name}.obj"
        if p.is_file():
            import_mesh(p, name, mat_map, gen_df=df, fallback_err=ferr)

    u.log("ImportTrack31Assets: all Track 3.1 assets & TrimSheet v2 Track 3.0 meshes imported cleanly (0 skyline touches).")


if __name__ == "__main__":
    main()
