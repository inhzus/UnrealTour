"""Import Spa-Francorchamps Stage 4 (P1) assets into /Game/Track/Spa/:
  - /Game/Track/Spa/Materials/M_SpaWeathering (5-class batched weathering & FIA runoff decals)
  - /Game/Track/Spa/Furniture/* (knockable brake boards + Nanite ISM FIA micro-furniture + SM_SpaBigScreen)
  - /Game/Track/Spa/Landmarks/* (Eau Rouge Stand, Main Stand, F1 Pits, Race Control Tower, Red-Roof Endurance Pits, Start Gantry)
  - /Game/Track/Spa/Foliage/* (Solid opaque Nanite Ardennes Spruce, Scots Pine & Undergrowth Shrub + M_SpaArdennesFoliage)

Run after BuildSpaP1Assets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/Spa/ImportSpaP1Assets.py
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
SRC = ROOT / "Saved" / "SpaP1Assets"

MAT_DEST = "/Game/Track/Spa/Materials"
FURN_DEST = "/Game/Track/Spa/Furniture"
LAND_DEST = "/Game/Track/Spa/Landmarks"
FOL_DEST = "/Game/Track/Spa/Foliage"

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


def make_glass_mi(folder, name, tint=(0.018, 0.036, 0.052), rough=0.07, lit=0.24):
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
            description="Track 3.1 Dusk/Weather-scaled Spa signage emissive",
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


def build_spa_weathering_material():
    """Track 3.0 Wave 0/1: Delegate M_SpaWeathering to unified TrackMaterialCore.build_weathering_material
    (rain-reactive M5 wetness + 2K weathering decal atlas + tangent normal relief + Belgian Red-Yellow chevrons)
    so ImportSpaP1Assets.py never overwrites CreateSpaMaterials.py with a dry legacy shader."""
    import sys
    mat_tools_dir = str((ROOT / "Tools" / "Track" / "Materials").resolve())
    if mat_tools_dir not in sys.path:
        sys.path.insert(0, mat_tools_dir)
    from TrackMaterialCore import WeatheringProfile, build_weathering_material, load_core_assets

    core = load_core_assets("/Game/Track/PBR")
    gravel_orm_path = "/Game/Track/Spa/PBR/T_PBR_SpaGravel_ORM"
    if not assets.does_asset_exist(gravel_orm_path):
        gravel_orm_path = "/Game/Track/PBR/T_PBR_GravelSilverstone_ORM"
    gravel_orm = assets.load_asset(gravel_orm_path)
    mat = build_weathering_material(
        MAT_DEST,
        WeatheringProfile(
            mat_name="M_SpaWeathering",
            gravel_dust_lo=(0.135, 0.130, 0.122),
            gravel_dust_hi=(0.185, 0.178, 0.165),
            chevron_white=(0.66, 0.67, 0.64),
            chevron_v_angle=1.40,
            chevron_u_fade_lo=0.005,
            chevron_u_fade_hi=0.075,
            skid_rough=0.52,
            kerb_scuff_rough=0.60,
            skid_spec=0.44,
            kerb_scuff_spec=0.42,
            spa_red_yellow_alt=True,
        ),
        core.cc0_asphalt_coarse_orm,
        gravel_orm,
        core,
    )
    u.log("Saved rain-aware Track 3.0 /Game/Track/Spa/Materials/M_SpaWeathering via TrackMaterialCore")
    return mat


def _legacy_build_spa_weathering_material_unused():
    """P1.1: M_SpaWeathering — Single batched zero-collision translucent decal material:
      Type 0: Asymmetric heavy-braking lockup skidmarks (La Source, Les Combes, Bruxelles, Bus Stop)
      Type 1: Apex kerb diagonal black rubber tyre-scuff marks across all 19 Spa corners
      Type 2: Gravel-trap exit dust & pebble drag trails onto Belgian tarmac
      Type 3: F1 & Endurance Pit Lane box oil / carbon brake-dust staining
      Type 4: Authentic FIA Spa painted runoff stripes / chevrons (red-yellow & charcoal-white)
    """
    t_asp_orm = assets.load_asset("/Game/Track/PBR/T_PBR_AsphaltRace_ORM")
    t_grv_orm = assets.load_asset("/Game/Track/PBR/T_PBR_GravelSilverstone_ORM")
    assert t_asp_orm and t_grv_orm, "Missing shared /Game/Track/PBR/ ORM textures"

    mat = new_material(MAT_DEST, "M_SpaWeathering")
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", False)

    uv0 = node(mat, "TextureCoordinate", -1680, -320, coordinate_index=0)
    uv1 = node(mat, "TextureCoordinate", -1680, -140, coordinate_index=1)
    vcol = node(mat, "VertexColor", -1680, -520)
    vcol4 = node(mat, "AppendVector", -1380, -520)
    wire(vcol, vcol4, "A", "")
    wire(vcol, vcol4, "B", "A")
    wpos = node(mat, "WorldPosition", -1680, 120)

    p_pos1 = u.CustomInput()
    p_pos1.set_editor_property("input_name", "Pos")
    uv_asp = node(
        mat, "Custom", -1380, 40, description="Spa weathering asphalt ORM UV",
        inputs=[p_pos1], output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        code="return Pos.xy * 0.01 * 0.62;",
    )
    wire(wpos, uv_asp, "Pos")

    p_pos2 = u.CustomInput()
    p_pos2.set_editor_property("input_name", "Pos")
    uv_grv = node(
        mat, "Custom", -1380, 220, description="Spa weathering gravel ORM UV",
        inputs=[p_pos2], output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        code="return Pos.xy * 0.01 * 0.58;",
    )
    wire(wpos, uv_grv, "Pos")

    asp_orm = node(
        mat, "TextureSample", -1060, 40, texture=t_asp_orm,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP,
    )
    grv_orm = node(
        mat, "TextureSample", -1060, 220, texture=t_grv_orm,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP,
    )
    wire(uv_asp, asp_orm, "UVs")
    wire(uv_grv, grv_orm, "UVs")

    pins = []
    for pname in ("UV0", "UV1", "Tint", "AspORM", "GrvORM"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        pins.append(pin)

    weather_rgba = node(
        mat,
        "Custom",
        -520,
        -240,
        description="Spa P1.1 skidmarks, kerb scuffs, gravel trails, pit oil & Belgian FIA runoff stripes",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT4,
        code="""
float u = UV0.x;
float v = UV0.y;
float kind = UV1.x;
float param = UV1.y;
float3 col = Tint.rgb;
float alpha = 0.0;

if (kind < 0.5)
{
    // Type 0: Asymmetric heavy-braking lockup skidmarks (dual front-tyre rubber streaks)
    float edgeFade = smoothstep(0.0, 0.16, u) * smoothstep(1.0, 0.72, u);
    float wobble = (AspORM.b - 0.5) * 0.055;
    float t1 = 1.0 - smoothstep(0.055, 0.138, abs(v - (0.28 + wobble)));
    float t2 = (1.0 - smoothstep(0.050, 0.128, abs(v - (0.72 - wobble * 0.8)))) * (0.56 + 0.44 * smoothstep(0.10, 0.44, u));
    float striation = 0.68 + 0.32 * sin((v * 58.0 + AspORM.r * 3.0) * 3.14159);
    float micro = 0.64 + 0.56 * AspORM.b;
    alpha = saturate(max(t1, t2) * edgeFade * striation * micro) * Tint.a;
    col = float3(0.012, 0.012, 0.014);
}
else if (kind < 1.5)
{
    // Type 1: Apex kerb diagonal black rubber tyre-scuff marks across Spa's 19 corners
    float alongFade = smoothstep(0.0, 0.20, u) * smoothstep(1.0, 0.78, u);
    float acrossFade = smoothstep(0.04, 0.24, v) * smoothstep(0.98, 0.76, v);
    float diag = frac(u * max(param, 5.0) + v * 0.72 + (AspORM.b - 0.5) * 0.22);
    float band = (1.0 - smoothstep(0.08, 0.36, abs(diag - 0.5)));
    float scrub = smoothstep(0.26, 0.78, AspORM.r * 0.65 + AspORM.b * 0.55);
    alpha = saturate(alongFade * acrossFade * (0.36 + 0.64 * band) * scrub) * Tint.a;
    col = float3(0.016, 0.016, 0.018);
}
else if (kind < 2.5)
{
    // Type 2: Ardennes slate-gravel exit dust & pebble drag trails spilling onto tarmac
    float alongFade = smoothstep(0.0, 0.12, u) * smoothstep(1.0, 0.22, u);
    float edgeTaper = 1.0 - smoothstep(0.08, 0.92, v + (GrvORM.b - 0.5) * 0.32);
    float streak = 0.55 + 0.45 * smoothstep(0.25, 0.78, GrvORM.r + 0.35 * (AspORM.b - 0.5));
    float pebbles = smoothstep(0.68, 0.92, GrvORM.b) * (1.0 - smoothstep(0.0, 0.72, v));
    alpha = saturate(alongFade * edgeTaper * streak + pebbles * alongFade * 0.55) * Tint.a;
    col = lerp(float3(0.135, 0.130, 0.122), float3(0.185, 0.178, 0.165), pebbles);
}
else if (kind < 3.5)
{
    // Type 3: F1 & Endurance Pit-Lane box oil & carbon brake-dust staining
    float2 q = (float2(u, v) - 0.5) * 2.0;
    float r2 = dot(q, q);
    float blob = 1.0 - smoothstep(0.18, 0.92, r2 + (AspORM.b - 0.5) * 0.38);
    float oil = 1.0 - smoothstep(0.04, 0.32, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
    alpha = saturate((blob * 0.66 + oil * 0.56) * (0.65 + 0.55 * AspORM.r)) * Tint.a;
    col = lerp(float3(0.022, 0.022, 0.025), float3(0.011, 0.012, 0.014), oil);
}
else
{
    // Type 4: Authentic FIA Spa painted runoff stripes / chevrons
    // Tint.r > 0.35 -> Classic Belgian Spa Red-Yellow stripes; otherwise FIA Slate-White chevrons
    float repeatN = max(param, 6.0);
    float chevronCoord = u * repeatN + abs(v - 0.5) * 1.40;
    float bar = abs(frac(chevronCoord) - 0.5);
    float aa = clamp(fwidth(chevronCoord) * 1.15, 0.008, 0.22);
    float stripe = 1.0 - smoothstep(0.23 - aa, 0.23 + aa, bar);
    float frame = smoothstep(0.005, 0.075, u) * smoothstep(0.995, 0.925, u)
                * smoothstep(0.02, 0.06, v) * smoothstep(0.98, 0.94, v);
    float paintWear = 0.80 + 0.25 * AspORM.b;
    float isRedYellow = step(0.35, Tint.r);
    float3 altCol = lerp(float3(0.66, 0.67, 0.64), float3(0.84, 0.58, 0.018), isRedYellow) * paintWear;
    col = lerp(altCol, Tint.rgb * paintWear, stripe);
    alpha = frame * (0.76 + 0.14 * AspORM.r) * Tint.a;
}
return float4(max(col, 0.0), saturate(alpha));
""",
    )
    wire(uv0, weather_rgba, "UV0")
    wire(uv1, weather_rgba, "UV1")
    wire(vcol4, weather_rgba, "Tint")
    wire(asp_orm, weather_rgba, "AspORM", "RGB")
    wire(grv_orm, weather_rgba, "GrvORM", "RGB")

    p_rgb = u.CustomInput()
    p_rgb.set_editor_property("input_name", "RGBA")
    rgb_n = node(mat, "Custom", -180, -240, description="RGB", inputs=[p_rgb],
                 output_type=u.CustomMaterialOutputType.CMOT_FLOAT3, code="return RGBA.rgb;")
    wire(weather_rgba, rgb_n, "RGBA")
    out(rgb_n, "BASE_COLOR")

    p_op = u.CustomInput()
    p_op.set_editor_property("input_name", "RGBA")
    op_n = node(mat, "Custom", -180, -40, description="Opacity", inputs=[p_op],
                output_type=u.CustomMaterialOutputType.CMOT_FLOAT1, code="return RGBA.a;")
    wire(weather_rgba, op_n, "RGBA")
    out(op_n, "OPACITY")

    p_uv0_r = u.CustomInput()
    p_uv0_r.set_editor_property("input_name", "UV0")
    p_uv1_r = u.CustomInput()
    p_uv1_r.set_editor_property("input_name", "UV1")
    r_n = node(
        mat, "Custom", -180, 140,
        description="Option A Spa per-type weathering roughness (pit oil 0.22, skid 0.52, dust 0.92)",
        inputs=[p_uv0_r, p_uv1_r],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float k = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitR = lerp(0.68, 0.22, oil);
return (k < 0.5) ? 0.52 : ((k < 1.5) ? 0.60 : ((k < 2.5) ? 0.92 : ((k < 3.5) ? pitR : 0.70)));
""",
    )
    wire(uv0, r_n, "UV0")
    wire(uv1, r_n, "UV1")
    out(r_n, "ROUGHNESS")

    p_uv0_s = u.CustomInput()
    p_uv0_s.set_editor_property("input_name", "UV0")
    p_uv1_s = u.CustomInput()
    p_uv1_s.set_editor_property("input_name", "UV1")
    s_n = node(
        mat, "Custom", -180, 300,
        description="Option A Spa per-type weathering specular (pit oil 0.56, skid 0.44, chevron 0.40, dust 0.18)",
        inputs=[p_uv0_s, p_uv1_s],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="""
float k = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitS = lerp(0.32, 0.56, oil);
return (k < 0.5) ? 0.44 : ((k < 1.5) ? 0.42 : ((k < 2.5) ? 0.18 : ((k < 3.5) ? pitS : 0.40)));
""",
    )
    wire(uv0, s_n, "UV0")
    wire(uv1, s_n, "UV1")
    out(s_n, "SPECULAR")

    assert assets.save_loaded_asset(mat, False)
    u.log("Saved /Game/Track/Spa/Materials/M_SpaWeathering")
    return mat


def build_ardennes_foliage_material():
    """Solid opaque Nanite ISM conifer needle & bark material for Spa's Ardennes forest belts.
    Zero masked alpha-test cost; rich per-instance Belgian spruce/pine variation + micro needle speckle!
    """
    mat = new_material(FOL_DEST, "M_SpaArdennesFoliage")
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
        description="Belgian Ardennes Norway Spruce, Scots Pine & undergrowth color",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float ao = Data.x;
float zone = Data.y;
// Bark (<0.20): warm dark Ardennes pine/spruce bark
float3 barkCol = lerp(float3(0.068, 0.044, 0.028), float3(0.105, 0.060, 0.036), smoothstep(0.3, 0.9, Rand));
// Norway Spruce (0.20..0.50): deep cool Belgian blue-emerald conifer needles
float3 spruceA = float3(0.016, 0.056, 0.028);
float3 spruceB = float3(0.026, 0.078, 0.032);
float3 spruceC = float3(0.019, 0.066, 0.042); // cool blue-spruce accent
float3 spruceCol = lerp(lerp(spruceA, spruceB, smoothstep(0.15, 0.72, Rand)), spruceC, smoothstep(0.68, 0.98, Rand));
// Scots Pine (0.50..0.75): slightly warmer olive-emerald Ardennes pine crown
float3 pineA = float3(0.028, 0.072, 0.026);
float3 pineB = float3(0.046, 0.092, 0.030);
float3 pineCol = lerp(pineA, pineB, Rand);
// Forest-edge Undergrowth Shrub (>0.75): lush mossy fern green
float3 shrubCol = lerp(float3(0.032, 0.088, 0.026), float3(0.058, 0.112, 0.034), Rand);

float3 base = (zone < 0.20) ? barkCol : ((zone < 0.50) ? spruceCol : ((zone < 0.75) ? pineCol : shrubCol));

// Anti-aliased world-space pine needle & bark micro-speckle (zero shimmer at 4K)
float3 p = Pos * 0.092;
float2 q = float2(p.x + 0.68 * p.z, p.y - 0.54 * p.z);
float fine = frac(52.982 * frac(dot(floor(q * 2.8), float2(0.06711, 0.00584))));
float coarse = frac(52.982 * frac(dot(floor(q), float2(0.06711, 0.00584))));
float sz = length(fwidth(q));
float speck = 1.0 + (coarse - 0.5) * 0.68 * (1.0 - smoothstep(0.45, 1.35, sz))
                  + (fine - 0.5) * 0.52 * (1.0 - smoothstep(0.12, 0.62, sz));
return max(base * ao * speck, 0.0);
""",
    )
    wire(uv, col, "Data")
    wire(wpos, col, "Pos")
    wire(irand, col, "Rand")
    out(col, "BASE_COLOR")
    out(node(mat, "Constant", -460, 120, r=0.86), "ROUGHNESS")
    out(node(mat, "Constant", -460, 240, r=0.18), "SPECULAR")

    p_c = u.CustomInput()
    p_c.set_editor_property("input_name", "Col")
    p_d = u.CustomInput()
    p_d.set_editor_property("input_name", "Data")
    sss = node(
        mat, "Custom", -180, 340, description="Conifer needle foliage SSS (zero on bark)",
        inputs=[p_c, p_d], output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="float isLeaf = step(0.20, Data.y); return Col * float3(0.65, 1.05, 0.42) * isLeaf;",
    )
    wire(col, sss, "Col")
    wire(uv, sss, "Data")
    out(sss, "SUBSURFACE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved /Game/Track/Spa/Foliage/M_SpaArdennesFoliage")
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
    # 1. P1.1 M_SpaWeathering
    build_spa_weathering_material()
    if os.getenv("WEATHERING_ONLY") == "1":
        u.log("WEATHERING_ONLY=1: regenerated M_SpaWeathering cleanly.")
        return

    # 2. Import Spa P1 textures
    t_b150 = import_texture("T_Spa_BrakeBoard_150", FURN_DEST, srgb=True)
    t_b100 = import_texture("T_Spa_BrakeBoard_100", FURN_DEST, srgb=True)
    t_b50 = import_texture("T_Spa_BrakeBoard_50", FURN_DEST, srgb=True)
    t_speed80 = import_texture("T_Spa_PitSpeed_80", FURN_DEST, srgb=True)
    t_led = import_texture("T_Spa_MarshalLED_Green", FURN_DEST, srgb=True)
    t_pitmon = import_texture("T_Spa_PitWallMonitors", FURN_DEST, srgb=True)
    t_bigscreen = import_texture("T_Spa_BigScreen", FURN_DEST, srgb=True, never_stream=True)
    t_gantry = import_texture("T_Spa_GantryBanner", LAND_DEST, srgb=True)
    t_erbanner = import_texture("T_Spa_EauRougeBanner", LAND_DEST, srgb=True)

    # 3. Wave 2A Unified Anti-Cartoon Weathering Material Instances (zero flat make_solid_mat!)
    wire_mi = assets.load_asset("/Game/Track/MI_CatchFenceWire")
    assert wire_mi, "Missing /Game/Track/MI_CatchFenceWire; run ImportSilverstoneFurniture.py first"

    furn_mats = {
        "GalvSteel": make_weathered_mi(FURN_DEST, "MI_SpaFurn_GalvSteel", (0.40, 0.42, 0.44), 0.44, 0.72, 0.54, detail_kind="steel", tile_m=1.2, norm_str=0.88, rain=0.30, splash=0.34),
        "DarkSteel": make_weathered_mi(FURN_DEST, "MI_SpaFurn_DarkSteel", (0.048, 0.052, 0.060), 0.48, 0.54, 0.48, detail_kind="steel", tile_m=1.4, norm_str=0.78, rain=0.26, splash=0.32),
        "RubberBelt": make_weathered_mi(FURN_DEST, "MI_SpaFurn_RubberBelt", (0.028, 0.030, 0.033), 0.88, 0.0, 0.24, detail_kind="rubber", tile_m=0.85, norm_str=1.18, rain=0.18, splash=0.36, scuff=0.78),
        "BoardEdge": make_weathered_mi(FURN_DEST, "MI_SpaFurn_BoardEdge", (0.14, 0.15, 0.16), 0.74, 0.0, 0.30, detail_kind="concrete", tile_m=1.6, norm_str=0.45, rain=0.22, splash=0.26),
        "SpaRed": make_weathered_mi(FURN_DEST, "MI_SpaFurn_Red", (0.40, 0.032, 0.026), 0.48, 0.05, 0.44, detail_kind="corrug", tile_m=1.8, norm_str=0.65, rain=0.30, splash=0.32, scuff=0.35),
        "SpaYellow": make_weathered_mi(FURN_DEST, "MI_SpaFurn_Yellow", (0.54, 0.36, 0.022), 0.52, 0.03, 0.42, detail_kind="corrug", tile_m=1.8, norm_str=0.60, rain=0.30, splash=0.32, scuff=0.35),
        "RedReflector": make_weathered_mi(FURN_DEST, "MI_SpaFurn_RedRefl", (0.56, 0.04, 0.03), 0.24, 0.10, 0.68, emis=(0.24, 0.015, 0.01), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "WhiteReflector": make_weathered_mi(FURN_DEST, "MI_SpaFurn_WhiteRefl", (0.58, 0.59, 0.58), 0.24, 0.10, 0.68, emis=(0.20, 0.21, 0.20), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "StartLightRed": make_weathered_mi(FURN_DEST, "MI_SpaFurn_StartLightRed", (0.18, 0.015, 0.015), 0.14, 0.05, 0.72, emis=(1.65, 0.08, 0.04), detail_kind="steel", tile_m=1.0, norm_str=0.10, rain=0.0, splash=0.0),
        "DrainSump": make_weathered_mi(FURN_DEST, "MI_SpaFurn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10, detail_kind="concrete", tile_m=1.0, norm_str=0.25, rain=0.0, splash=0.0),
        "Concrete": make_weathered_mi(LAND_DEST, "MI_SpaLand_Concrete", (0.31, 0.30, 0.28), 0.86, 0.0, 0.28, detail_kind="concrete", tile_m=2.8, norm_str=1.08, rain=0.48, splash=0.46, scuff=0.28),
        "BoardFace_150": make_textured_mat(FURN_DEST, "M_SpaBrakeBoard_150", t_b150, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_100": make_textured_mat(FURN_DEST, "M_SpaBrakeBoard_100", t_b100, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_50": make_textured_mat(FURN_DEST, "M_SpaBrakeBoard_50", t_b50, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "PitSpeed80": make_textured_mat(FURN_DEST, "M_SpaPitSpeed_80", t_speed80, rough=0.46, spec=0.48, dusk_emissive_boost=0.28),
        "MarshalLED": make_textured_mat(FURN_DEST, "M_SpaMarshalLED_Green", t_led, rough=0.22, spec=0.55, emissive_scale=1.18, dusk_emissive_boost=1.20),
        "PitMonitor": make_textured_mat(FURN_DEST, "M_SpaPitWallMonitors", t_pitmon, rough=0.18, spec=0.60, emissive_scale=0.85, dusk_emissive_boost=1.35),
        "SpaBigScreen": make_textured_mat(FURN_DEST, "M_SpaBigScreen", t_bigscreen, rough=0.22, metal=0.06, spec=0.58, emissive_scale=0.72, dusk_emissive_boost=1.45),
    }

    glass_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Spa_GlassParallax")
    hazard_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_HazardYellow")
    ceil_emis_w2 = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_CeilingLightEmis")
    trim_weathered = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWeathered")
    trim_warm = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWarm")

    land_mats = dict(furn_mats)
    land_mats.update({
        # Track 3.0 Wave 0: toned down from glaring 0.46-0.48 linear white to weathered European
        # motorsport cladding & Belgian concrete so Bus Stop paddock buildings blend naturally at Dusk!
        "Cladding": make_weathered_mi(LAND_DEST, "MI_SpaLand_Cladding", (0.28, 0.295, 0.31), 0.60, 0.14, 0.42, detail_kind="corrug", tile_m=2.2, norm_str=0.96, rain=0.50, splash=0.44, cap=0.38),
        "HeritageWall": make_weathered_mi(LAND_DEST, "MI_SpaLand_HeritageWall", (0.30, 0.285, 0.26), 0.84, 0.0, 0.26, detail_kind="concrete", tile_m=2.4, norm_str=0.98, rain=0.52, splash=0.48, cap=0.40),
        "SpaRoofRed": make_weathered_mi(LAND_DEST, "MI_SpaLand_RoofRed", (0.34, 0.034, 0.026), 0.58, 0.08, 0.40, detail_kind="corrug", tile_m=2.0, norm_str=0.92, rain=0.44, splash=0.26),
        "SeatDark": make_weathered_mi(LAND_DEST, "MI_SpaLand_SeatDark", (0.042, 0.058, 0.095), 0.72, 0.02, 0.32, detail_kind="concrete", tile_m=2.2, norm_str=0.45, rain=0.22, splash=0.22),
        "ArchGlass": glass_w2 or make_glass_mi(LAND_DEST, "MI_SpaLand_ArchGlass", tint=(0.018, 0.036, 0.052), rough=0.07, lit=0.24),
        "HazardYellow": hazard_w2 or furn_mats["SpaYellow"],
        "CeilingLight": ceil_emis_w2 or furn_mats["WhiteReflector"],
        "TrimWeathered": trim_weathered or furn_mats["DarkSteel"],
        "TrimWarm": trim_warm or furn_mats["Concrete"],
        "WireMesh": wire_mi,
        "GantryBanner": make_textured_mat(LAND_DEST, "M_SpaGantryBanner", t_gantry, rough=0.48, spec=0.44, dusk_emissive_boost=0.38),
        "EauRougeBanner": make_textured_mat(LAND_DEST, "M_SpaEauRougeBanner", t_erbanner, rough=0.48, spec=0.44, dusk_emissive_boost=0.34),
    })

    fol_mat = build_ardennes_foliage_material()
    fol_mats = {"ArdennesFoliage": fol_mat}

    landmarks_only = os.getenv("LANDMARKS_ONLY") == "1"
    if not landmarks_only:
        # 4. Import knockable brake boards (non-Nanite dynamic Chaos rigid bodies)
        for bname in ("SM_SpaBrakeBoard_150", "SM_SpaBrakeBoard_100", "SM_SpaBrakeBoard_50"):
            import_obj(bname, FURN_DEST, furn_mats, enable_nanite=False)

        # 5. Import static Nanite FIA micro-furniture + BigScreen
        for fname in (
            "SM_SpaTyreConveyorBelt",
            "SM_SpaMarshalLEDPanel",
            "SM_SpaPitWallStand",
            "SM_SpaPitSpeedSign_80",
            "SM_SpaStartLightPod",
            "SM_SpaArmcoPostReflector",
            "SM_SpaDrainageGrate",
            "SM_SpaBigScreen",
        ):
            import_obj(fname, FURN_DEST, furn_mats, enable_nanite=True)

    # 6. Import Iconic Spa Architectural Landmarks & FIA Grade 1 Catch Fencing (Nanite)
    for lname in (
        "SM_SpaEauRougeStand",
        "SM_SpaMainGrandstand",
        "SM_SpaF1PitBuilding",
        "SM_SpaRaceControlTower",
        "SM_SpaEndurancePits",
        "SM_SpaStartGantry",
        "SM_SpaCatchFence",
    ):
        import_obj(lname, LAND_DEST, land_mats, enable_nanite=True)

    if not landmarks_only:
        # 7. Import Distant (>100 m) Smooth Bent-Normal Ardennes Canopy Meshes (Solid Opaque Nanite)
        for tname in ("SM_SpaArdennesSpruce", "SM_SpaArdennesPine"):
            import_obj(tname, FOL_DEST, fol_mats, enable_nanite=True, fallback_err=1.6)

    u.log("All Spa Wave 2A weathering, furniture, landmarks, catch fencing & distant canopy assets imported cleanly!")


if __name__ == "__main__":
    main()
