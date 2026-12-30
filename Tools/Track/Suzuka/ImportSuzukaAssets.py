"""Import Suzuka Circuit Wave 2 textures, materials & static meshes into /Game/Track/Suzuka/:
  - /Game/Track/Suzuka/Furniture/* (knockable 150/100/50m brake boards + Nanite ISM micro-furniture + BigScreen)
  - /Game/Track/Suzuka/Landmarks/* (Hero Static Nanite Ferris Wheel, FIA Pit Building, Race Control Tower,
    Main Grandstand, Bank Grandstand, Start Gantry, Crossover Bridge Sponsor Arch & Catch Fence)
  - /Game/Track/Suzuka/Foliage/* (Solid Opaque Nanite Japanese Cedar, Japanese Pine, Autumn Maple/Ginkgo & Shrub
    + M_SuzukaAutumnFoliage)

Run after BuildSuzukaAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/Suzuka/ImportSuzukaAssets.py
"""

from __future__ import annotations

import os
import sys
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[3]
_TRACK_TOOLS_DIR = str((ROOT / "Tools" / "Track").resolve())
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
SRC = ROOT / "Saved" / "SuzukaAssets"

FURN_DEST = "/Game/Track/Suzuka/Furniture"
LAND_DEST = "/Game/Track/Suzuka/Landmarks"
FOL_DEST = "/Game/Track/Suzuka/Foliage"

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
    """Wave 2A: Replace flat make_solid_mat with MaterialInstanceConstant parented to
    /Game/Track/M_TrackArchWeathered!"""
    parent = assets.load_asset("/Game/Track/M_TrackArchWeathered")
    assert parent, "Missing /Game/Track/M_TrackArchWeathered; run CreateTrackMaterials.py first"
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
    """Wave 2A: Architectural faux-interior parallax glazing parented to /Game/Track/M_TrackGlassParallax."""
    parent = assets.load_asset("/Game/Track/M_TrackGlassParallax")
    assert parent, "Missing /Game/Track/M_TrackGlassParallax; run CreateTrackMaterials.py first"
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
            description="Track 3.1 Dusk/Weather-scaled Suzuka signage emissive",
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


def build_japanese_autumn_foliage_material():
    """Solid opaque Nanite ISM Japanese Autumn Afternoon foliage shader:
      - Bark (<0.18): warm Japanese cedar/pine bark
      - Japanese Cedar (0.18..0.42): deep crisp Sugi/Hinoki evergreen emerald
      - Japanese Pine (0.42..0.62): sculpted Akamatsu/Kuromatsu olive-emerald
      - Autumn Maple & Ginkgo (0.62..0.82): tasteful warm crimson momiji, burnt orange & golden ginkgo!
      - Shrub (>0.82): warm hillside green undergrowth
    Zero alpha-masked cards; anti-aliased world micro-speckle keeps 4K RenderStability <= 1.40!
    """
    mat = new_material(FOL_DEST, "M_SuzukaAutumnFoliage")
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)

    uv = node(mat, "TextureCoordinate", -920, -140)
    wpos = node(mat, "WorldPosition", -920, 80)
    irand = node(mat, "PerInstanceRandom", -920, 260)

    pins = []
    for pname in ("Data", "Pos", "Rand"):
        p = u.CustomInput()
        p.set_editor_property("input_name", pname)
        pins.append(p)

    col = node(
        mat,
        "Custom",
        -460,
        -120,
        description="Japanese Autumn Afternoon Cedar, Pine & Maple/Ginkgo color",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float ao = Data.x;
float zone = Data.y;

// Bark (<0.18): warm cedar-reddish Japanese timber bark
float3 barkCol = lerp(float3(0.078, 0.044, 0.026), float3(0.118, 0.064, 0.036), smoothstep(0.25, 0.90, Rand));

// Sugi / Hinoki Japanese Cedar (0.18..0.42): deep crisp forest cedar emerald
float3 cedarA = float3(0.018, 0.058, 0.026);
float3 cedarB = float3(0.028, 0.080, 0.030);
float3 cedarC = float3(0.022, 0.068, 0.036);
float3 cedarCol = lerp(lerp(cedarA, cedarB, smoothstep(0.15, 0.72, Rand)), cedarC, smoothstep(0.68, 0.98, Rand));

// Akamatsu / Kuromatsu Japanese Pine (0.42..0.62): slightly warmer sunlit pine needles
float3 pineA = float3(0.032, 0.076, 0.024);
float3 pineB = float3(0.054, 0.098, 0.028);
float3 pineCol = lerp(pineA, pineB, Rand);

// Wave 2A Desaturated Realistic Japanese Autumn Palette (burnt rust, muted ochre & olive — ZERO neon orange!)
float3 momijiRust   = float3(0.185, 0.056, 0.026);
float3 momijiOchre  = float3(0.215, 0.118, 0.036);
float3 oliveAutumn  = float3(0.112, 0.102, 0.038);
float3 autumnCol = (Rand < 0.44)
    ? lerp(momijiRust, momijiOchre, Rand / 0.44)
    : lerp(momijiOchre, oliveAutumn, (Rand - 0.44) / 0.56);

// Hillside shrub undergrowth (>0.82)
float3 shrubCol = lerp(float3(0.038, 0.088, 0.026), float3(0.072, 0.106, 0.032), Rand);

float3 base = (zone < 0.18) ? barkCol
            : ((zone < 0.42) ? cedarCol
            : ((zone < 0.62) ? pineCol
            : ((zone < 0.82) ? autumnCol : shrubCol)));

// Anti-aliased world-space leaf/needle micro-speckle (strictly zero 4K temporal shimmer!)
float3 p = Pos * 0.088;
float2 q = float2(p.x + 0.68 * p.z, p.y - 0.54 * p.z);
float fine = frac(52.982 * frac(dot(floor(q * 2.6), float2(0.06711, 0.00584))));
float coarse = frac(52.982 * frac(dot(floor(q), float2(0.06711, 0.00584))));
float sz = length(fwidth(q));
float speck = 1.0 + (coarse - 0.5) * 0.58 * (1.0 - smoothstep(0.45, 1.35, sz))
                  + (fine - 0.5) * 0.42 * (1.0 - smoothstep(0.14, 0.65, sz));
return max(base * ao * speck, 0.0);
""",
    )
    wire(uv, col, "Data")
    wire(wpos, col, "Pos")
    wire(irand, col, "Rand")
    fol_rough = node(mat, "Constant", -460, 120, r=0.86)
    fol_spec = node(mat, "Constant", -460, 240, r=0.18)

    import sys as _sys
    _track_tools_dir = str(Path(__file__).resolve().parents[1])
    if _track_tools_dir not in _sys.path:
        _sys.path.insert(0, _track_tools_dir)
    from TrackWetnessHelper import apply_trackside_wetness
    _weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    assert _weather_mpc, "Missing /Game/Rendering/MPC_TourWeather"
    apply_trackside_wetness(
        mat, _weather_mpc, col, fol_rough, dry_spec=fol_spec,
        albedo_dark=0.72, sat_boost=1.15, wet_min_rough=0.48, wet_rough_scale=0.62,
        wet_spec=0.22, grazing_sheen=0.032, vertical_drips=False,
        far_min_rough=0.74, far_start_cm=3200.0, far_end_cm=7000.0,
    )

    p_c = u.CustomInput()
    p_c.set_editor_property("input_name", "Col")
    p_d = u.CustomInput()
    p_d.set_editor_property("input_name", "Data")
    sss = node(
        mat, "Custom", -180, 340, description="Japanese foliage translucent SSS (zero on bark)",
        inputs=[p_c, p_d], output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="float isLeaf = step(0.18, Data.y); return Col * float3(0.85, 0.96, 0.45) * isLeaf;",
    )
    wire(col, sss, "Col")
    wire(uv, sss, "Data")
    out(sss, "SUBSURFACE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved /Game/Track/Suzuka/Foliage/M_SuzukaAutumnFoliage")
    return mat


def import_obj(mesh_name: str, dest_folder: str, mat_map: dict, enable_nanite: bool = True, fallback_err: float = 1.0):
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
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {dest_folder}/{mesh_name} (Nanite={enable_nanite}) "
        f"bounds X=[{box.min.x:.1f}..{box.max.x:.1f}] Y=[{box.min.y:.1f}..{box.max.y:.1f}] Z=[{box.min.z:.1f}..{box.max.z:.1f}]"
    )
    return mesh


def main():
    if os.getenv("SUZUKA_FOLIAGE_MATERIAL_ONLY") == "1":
        build_japanese_autumn_foliage_material()
        u.log("SUZUKA_FOLIAGE_MATERIAL_ONLY=1: Updated M_SuzukaAutumnFoliage with M5 trackside wetness.")
        return
    if os.getenv("FERRIS_ONLY") == "1":
        white_steel = make_weathered_mi(
            LAND_DEST, "MI_SuzukaLand_WhiteSteel", (0.35, 0.36, 0.37), 0.62, 0.06, 0.36,
            detail_kind="steel", tile_m=1.8, norm_str=0.38, rain=0.34, splash=0.32,
        )
        ferris_led = make_weathered_mi(
            LAND_DEST, "MI_Suzuka_FerrisLED", (0.48, 0.50, 0.54), 0.22, 0.05, 0.62,
            emis=(0.10, 0.12, 0.16), detail_kind="steel", tile_m=1.2, norm_str=0.10, rain=0.0, splash=0.0,
        )
        edit.set_material_instance_scalar_parameter_value(ferris_led, "DuskEmissiveBoost", 14.0)
        edit.update_material_instance(ferris_led)
        assert assets.save_loaded_asset(ferris_led, False)
        ferris_mats = {
            "GalvSteel": assets.load_asset(f"{FURN_DEST}/MI_SuzukaFurn_GalvSteel"),
            "DarkSteel": assets.load_asset(f"{FURN_DEST}/MI_SuzukaFurn_DarkSteel"),
            "WhiteSteel": white_steel,
            "SuzukaRed": assets.load_asset(f"{FURN_DEST}/MI_SuzukaFurn_Red"),
            "Concrete": assets.load_asset(f"{LAND_DEST}/MI_SuzukaLand_Concrete"),
            "ArchGlass": assets.load_asset("/Game/Track/ArchKit/Materials/MI_Suzuka_GlassParallax")
                or assets.load_asset(f"{LAND_DEST}/MI_SuzukaLand_ArchGlass"),
            "GondolaWhite": assets.load_asset(f"{LAND_DEST}/MI_SuzukaGondola_White"),
            "GondolaSilver": assets.load_asset(f"{LAND_DEST}/MI_SuzukaGondola_Silver"),
            "GondolaRed": assets.load_asset(f"{LAND_DEST}/MI_SuzukaGondola_Red"),
            "GondolaSlate": assets.load_asset(f"{LAND_DEST}/MI_SuzukaGondola_Slate"),
            "GondolaChampagne": assets.load_asset(f"{LAND_DEST}/MI_SuzukaGondola_Champagne"),
            "FerrisLED": ferris_led,
        }
        assert all(ferris_mats.values()), f"Missing Suzuka Ferris material(s): {[k for k, v in ferris_mats.items() if not v]}"
        for lname in (
            "SM_SuzukaFerrisWheel",
            "SM_SuzukaFerrisWheel_Base",
            "SM_SuzukaFerrisWheel_Rotor",
        ):
            import_obj(lname, LAND_DEST, ferris_mats, enable_nanite=True)
        u.log("FERRIS_ONLY=1: Updated MI_SuzukaLand_WhiteSteel and Ferris Wheel meshes cleanly.")
        return
    # 1. Import Suzuka textures
    t_b150 = import_texture("T_Suzuka_BrakeBoard_150", FURN_DEST, srgb=True)
    t_b100 = import_texture("T_Suzuka_BrakeBoard_100", FURN_DEST, srgb=True)
    t_b50 = import_texture("T_Suzuka_BrakeBoard_50", FURN_DEST, srgb=True)
    t_speed80 = import_texture("T_Suzuka_PitSpeed_80", FURN_DEST, srgb=True)
    t_led = import_texture("T_Suzuka_MarshalLED_Green", FURN_DEST, srgb=True)
    t_pitmon = import_texture("T_Suzuka_PitWallMonitors", FURN_DEST, srgb=True)
    t_bigscreen = import_texture("T_Suzuka_BigScreen", FURN_DEST, srgb=True, never_stream=True)
    t_gantry = import_texture("T_Suzuka_GantryBanner", LAND_DEST, srgb=True)
    t_bridge = import_texture("T_Suzuka_BridgeBanner", LAND_DEST, srgb=True)
    t_pitbanner = import_texture("T_Suzuka_PitBanner", LAND_DEST, srgb=True)
    t_timing = import_texture("T_Suzuka_TimingTower", LAND_DEST, srgb=True)

    # 2. Wave 2A Unified Anti-Cartoon Weathering Material Instances (zero flat make_solid_mat!)
    wire_mi = assets.load_asset("/Game/Track/MI_CatchFenceWire")
    assert wire_mi, "Missing /Game/Track/MI_CatchFenceWire; run ImportSilverstoneFurniture.py first"

    furn_mats = {
        "GalvSteel": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_GalvSteel", (0.42, 0.44, 0.46), 0.44, 0.72, 0.54, detail_kind="steel", tile_m=1.2, norm_str=0.88, rain=0.28, splash=0.34),
        "DarkSteel": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_DarkSteel", (0.048, 0.052, 0.062), 0.48, 0.54, 0.48, detail_kind="steel", tile_m=1.4, norm_str=0.78, rain=0.24, splash=0.32),
        "WhiteSteel": make_weathered_mi(LAND_DEST, "MI_SuzukaLand_WhiteSteel", (0.35, 0.36, 0.37), 0.62, 0.06, 0.36, detail_kind="steel", tile_m=1.8, norm_str=0.38, rain=0.34, splash=0.32),
        "RubberBelt": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_RubberBelt", (0.028, 0.030, 0.033), 0.88, 0.0, 0.24, detail_kind="rubber", tile_m=0.85, norm_str=1.18, rain=0.18, splash=0.36, scuff=0.78),
        "BoardEdge": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_BoardEdge", (0.14, 0.15, 0.16), 0.74, 0.0, 0.30, detail_kind="concrete", tile_m=1.6, norm_str=0.45, rain=0.22, splash=0.26),
        "SuzukaRed": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_Red", (0.42, 0.030, 0.024), 0.48, 0.05, 0.44, detail_kind="corrug", tile_m=1.8, norm_str=0.65, rain=0.28, splash=0.32, scuff=0.35),
        "RedReflector": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_RedRefl", (0.56, 0.04, 0.03), 0.24, 0.10, 0.68, emis=(0.24, 0.015, 0.01), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "WhiteReflector": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_WhiteRefl", (0.58, 0.59, 0.58), 0.24, 0.10, 0.68, emis=(0.20, 0.21, 0.20), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "DrainSump": make_weathered_mi(FURN_DEST, "MI_SuzukaFurn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10, detail_kind="concrete", tile_m=1.0, norm_str=0.25, rain=0.0, splash=0.0),
        "Concrete": make_weathered_mi(LAND_DEST, "MI_SuzukaLand_Concrete", (0.32, 0.31, 0.29), 0.86, 0.0, 0.28, detail_kind="concrete", tile_m=2.8, norm_str=1.08, rain=0.46, splash=0.44, scuff=0.28),
        "BoardFace_150": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_150", t_b150, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_100": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_100", t_b100, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_50": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_50", t_b50, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "PitSpeed80": make_textured_mat(FURN_DEST, "M_SuzukaPitSpeed_80", t_speed80, rough=0.46, spec=0.48, dusk_emissive_boost=0.28),
        "MarshalLED": make_textured_mat(FURN_DEST, "M_SuzukaMarshalLED_Green", t_led, rough=0.22, spec=0.55, emissive_scale=1.18, dusk_emissive_boost=1.20),
        "PitMonitor": make_textured_mat(FURN_DEST, "M_SuzukaPitWallMonitors", t_pitmon, rough=0.18, spec=0.60, emissive_scale=0.85, dusk_emissive_boost=1.35),
        "SuzukaBigScreen": make_textured_mat(FURN_DEST, "M_SuzukaBigScreen", t_bigscreen, rough=0.22, metal=0.06, spec=0.58, emissive_scale=0.72, dusk_emissive_boost=1.45),
    }

    glass_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Suzuka_GlassParallax")
    hazard_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_HazardYellow")
    ceil_emis_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_CeilingLightEmis")
    trim_weathered = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWeathered")
    trim_warm = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWarm")
    ferris_led = make_weathered_mi(
        LAND_DEST, "MI_Suzuka_FerrisLED", (0.48, 0.50, 0.54), 0.22, 0.05, 0.62,
        emis=(0.10, 0.12, 0.16), detail_kind="steel", tile_m=1.2, norm_str=0.10, rain=0.0, splash=0.0,
    )
    edit.set_material_instance_scalar_parameter_value(ferris_led, "DuskEmissiveBoost", 14.0)
    edit.update_material_instance(ferris_led)
    assert assets.save_loaded_asset(ferris_led, False)

    land_mats = dict(furn_mats)
    land_mats.update({
        "Cladding": make_weathered_mi(LAND_DEST, "MI_SuzukaLand_Cladding", (0.48, 0.50, 0.51), 0.54, 0.16, 0.44, detail_kind="corrug", tile_m=2.2, norm_str=0.94, rain=0.44, splash=0.40),
        "SeatDark": make_weathered_mi(LAND_DEST, "MI_SuzukaLand_SeatDark", (0.042, 0.058, 0.095), 0.72, 0.02, 0.32, detail_kind="concrete", tile_m=2.2, norm_str=0.45, rain=0.22, splash=0.22),
        "ArchGlass": glass_w2 or make_glass_mi(LAND_DEST, "MI_SuzukaLand_ArchGlass", tint=(0.018, 0.036, 0.056), rough=0.07, lit=0.24),
        "HazardYellow": hazard_w2 or furn_mats["BoardEdge"],
        "CeilingLight": ceil_emis_w2 or furn_mats["WhiteSteel"],
        "TrimWeathered": trim_weathered or furn_mats["DarkSteel"],
        "TrimWarm": trim_warm or furn_mats["Concrete"],
        "FerrisLED": ferris_led,
        "WireMesh": wire_mi,
        "GantryBanner": make_textured_mat(LAND_DEST, "M_SuzukaGantryBanner", t_gantry, rough=0.48, spec=0.44, dusk_emissive_boost=0.38),
        "BridgeBanner": make_textured_mat(LAND_DEST, "M_SuzukaBridgeBanner", t_bridge, rough=0.46, spec=0.46, dusk_emissive_boost=0.36),
        "PitBanner": make_textured_mat(LAND_DEST, "M_SuzukaPitBanner", t_pitbanner, rough=0.46, spec=0.46, dusk_emissive_boost=0.34),
        "TimingTower": make_textured_mat(LAND_DEST, "M_SuzukaTimingTower", t_timing, rough=0.20, spec=0.58, emissive_scale=0.78, dusk_emissive_boost=1.40),
        # Wave 2C Authentic desaturated Suzuka Ferris Wheel cabin finishes (ZERO pastel LEGO rainbow!)
        "GondolaWhite": make_weathered_mi(LAND_DEST, "MI_SuzukaGondola_White", (0.47, 0.48, 0.47), 0.42, 0.10, 0.46, detail_kind="steel", tile_m=1.4, norm_str=0.30, rain=0.18, splash=0.10),
        "GondolaSilver": make_weathered_mi(LAND_DEST, "MI_SuzukaGondola_Silver", (0.34, 0.36, 0.38), 0.38, 0.42, 0.50, detail_kind="steel", tile_m=1.4, norm_str=0.32, rain=0.18, splash=0.10),
        "GondolaRed": make_weathered_mi(LAND_DEST, "MI_SuzukaGondola_Red", (0.34, 0.055, 0.052), 0.42, 0.08, 0.46, detail_kind="steel", tile_m=1.4, norm_str=0.30, rain=0.18, splash=0.10),
        "GondolaSlate": make_weathered_mi(LAND_DEST, "MI_SuzukaGondola_Slate", (0.13, 0.17, 0.22), 0.42, 0.12, 0.46, detail_kind="steel", tile_m=1.4, norm_str=0.30, rain=0.18, splash=0.10),
        "GondolaChampagne": make_weathered_mi(LAND_DEST, "MI_SuzukaGondola_Champagne", (0.40, 0.36, 0.28), 0.42, 0.16, 0.46, detail_kind="steel", tile_m=1.4, norm_str=0.30, rain=0.18, splash=0.10),
    })

    fol_mat = build_japanese_autumn_foliage_material()
    fol_mats = {"SuzukaFoliage": fol_mat}

    landmarks_only = os.getenv("LANDMARKS_ONLY") == "1"
    if not landmarks_only:
        # 3. Import knockable FIA brake boards (non-Nanite Chaos dynamic rigid bodies)
        for bname in ("SM_SuzukaBrakeBoard_150", "SM_SuzukaBrakeBoard_100", "SM_SuzukaBrakeBoard_50"):
            import_obj(bname, FURN_DEST, furn_mats, enable_nanite=False)

        # 4. Import static Nanite FIA micro-furniture & BigScreen
        for fname in (
            "SM_SuzukaTyreConveyorBelt",
            "SM_SuzukaMarshalLEDPanel",
            "SM_SuzukaMarshalHut",
            "SM_SuzukaPitWallStand",
            "SM_SuzukaPitSpeedSign_80",
            "SM_SuzukaArmcoPostReflector",
            "SM_SuzukaDrainageGrate",
            "SM_SuzukaBigScreen",
        ):
            import_obj(fname, FURN_DEST, furn_mats, enable_nanite=True)

    # 5. Import Iconic Suzuka Architectural Landmarks & Wave 2C Split Rotating Hero Ferris Wheel
    for lname in (
        "SM_SuzukaFerrisWheel",
        "SM_SuzukaFerrisWheel_Base",
        "SM_SuzukaFerrisWheel_Rotor",
        "SM_SuzukaFerrisWheel_Gondola_White",
        "SM_SuzukaFerrisWheel_Gondola_Silver",
        "SM_SuzukaFerrisWheel_Gondola_Crimson",
        "SM_SuzukaFerrisWheel_Gondola_Slate",
        "SM_SuzukaFerrisWheel_Gondola_Champagne",
        "SM_SuzukaPitBuilding",
        "SM_SuzukaRaceControlTower",
        "SM_SuzukaMainGrandstand",
        "SM_SuzukaBankGrandstand",
        "SM_SuzukaStartGantry",
        "SM_SuzukaBridgeSponsorArch",
        "SM_SuzukaCatchFence",
    ):
        import_obj(lname, LAND_DEST, land_mats, enable_nanite=True)

    if not landmarks_only:
        # 6. Import Solid Opaque Nanite Japanese Autumn Afternoon Foliage
        for tname in (
            "SM_SuzukaJapaneseCedar",
            "SM_SuzukaJapanesePine",
            "SM_SuzukaAutumnMaple",
        ):
            import_obj(tname, FOL_DEST, fol_mats, enable_nanite=True, fallback_err=1.6)

    u.log("All Suzuka Wave 2 furniture, iconic landmarks, Ferris Wheel & Japanese autumn foliage imported cleanly!")


if __name__ == "__main__":
    main()
