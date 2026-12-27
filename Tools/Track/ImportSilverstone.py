"""Run as an Unreal Python commandlet after BuildSilverstoneVenue.py.

Imports the staged Silverstone 2024 layer textures (unless VENUE_MATERIALS_ONLY=1)
and builds the shared Silverstone venue and ground materials:
  - M_Venue: Nanite + 2ce4a55 weathering/AO/SatScale + P0.4 World-Space Biplanar 2K
    detail overlays (ConcreteFormwork / GalvanizedSteel / RubberTread) for 256+ px/m detail.
  - M_Wire: Nanite masked catch-fencing & foliage/signage (preserved intact).
  - M_SilverstoneRunoff (P0.2): Dual-scale non-harmonic 2K coarse asphalt runoff (512+ px/m)
    + optional Silverstone painted markings + 2K GroundMask Height-Lerp rim transitions.
  - M_SilverstoneGravel (P0.2): Dual-scale non-harmonic 2K Silverstone pea-gravel
    + curve-following FIA raked furrows from 2K GroundMask + Height-Lerp verge borders.
"""

import os
from pathlib import Path
import unreal as u

folder = "/Game/Track/Silverstone"
pbr_folder = "/Game/Track/PBR"
tools = u.AssetToolsHelpers.get_asset_tools()
editor = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary
noise = editor.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")
assert noise

WRAP_SHARED = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP_SHARED = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS

if os.getenv("VENUE_MATERIALS_ONLY") != "1":
    tasks = []
    for path in sorted(
        (Path(u.Paths.project_saved_dir()) / "SilverstoneImport").glob("T_SS_*.png")
    ):
        task = u.AssetImportTask()
        for key, value in dict(
            automated=True,
            replace_existing=True,
            save=True,
            filename=str(path.resolve()),
            destination_path=folder,
        ).items():
            task.set_editor_property(key, value)
        tasks.append(task)
    assert tasks
    tools.import_asset_tasks(tasks)

atlas = editor.load_asset(folder + "/T_SS_16")
assert atlas


def load_pbr(name):
    tex = editor.load_asset(pbr_folder + "/" + name)
    assert tex, f"Missing PBR asset: {pbr_folder}/{name}"
    return tex


t_gm_default = load_pbr("T_GroundMask_Default")
t_runoff_base = load_pbr("T_PBR_AsphaltRunoff_Base")
t_runoff_norm = load_pbr("T_PBR_AsphaltRunoff_Normal")
t_runoff_orm = load_pbr("T_PBR_AsphaltRunoff_ORM")

t_gravel_base = load_pbr("T_PBR_GravelSilverstone_Base")
t_gravel_norm = load_pbr("T_PBR_GravelSilverstone_Normal")
t_gravel_orm = load_pbr("T_PBR_GravelSilverstone_ORM")

t_soil_base = load_pbr("T_PBR_SoilVerge_Base")
t_soil_norm = load_pbr("T_PBR_SoilVerge_Normal")
t_soil_orm = load_pbr("T_PBR_SoilVerge_ORM")

t_grass_base = load_pbr("T_PBR_GrassParkland_Base")
t_grass_orm = load_pbr("T_PBR_GrassParkland_ORM")

t_conc_norm = load_pbr("T_PBR_ConcreteFormwork_Normal")
t_conc_orm = load_pbr("T_PBR_ConcreteFormwork_ORM")
t_steel_norm = load_pbr("T_PBR_GalvanizedSteel_Normal")
t_steel_orm = load_pbr("T_PBR_GalvanizedSteel_ORM")
t_rubber_norm = load_pbr("T_PBR_RubberTread_Normal")
t_rubber_orm = load_pbr("T_PBR_RubberTread_ORM")
t_grime = load_pbr("T_PBR_GrimeRainStreaks")
t_scuff = load_pbr("T_PBR_TyreScuffDecal")


def open_mat(name):
    path = folder + "/" + name
    mat = (
        editor.load_asset(path)
        if editor.does_asset_exist(path)
        else tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    lib.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", True)
    return mat


def make_helpers(mat):
    def node(cls, x, y, **values):
        expr = lib.create_material_expression(mat, cls, x, y)
        for key, val in values.items():
            expr.set_editor_property(key, val)
        return expr

    def custom(x, y, desc, code, size, **sources):
        inputs = []
        for sname in sources:
            pin = u.CustomInput()
            pin.set_editor_property("input_name", sname)
            inputs.append(pin)
        expr = node(
            u.MaterialExpressionCustom, x, y,
            description=desc, code=code, inputs=inputs,
            output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
        )
        for sname, src in sources.items():
            n_expr, ch = src if isinstance(src, tuple) else (src, "")
            assert lib.connect_material_expressions(n_expr, ch, expr, sname)
        return expr

    def tex2d(texture, uv_expr, x, y, stype, shared=WRAP_SHARED):
        expr = node(
            u.MaterialExpressionTextureSample, x, y,
            texture=texture, sampler_type=stype, sampler_source=shared,
        )
        assert lib.connect_material_expressions(uv_expr, "", expr, "UVs")
        return expr

    def sample_gm(wpos, x, y):
        bounds = node(
            u.MaterialExpressionVectorParameter, x - 480, y + 120,
            parameter_name="GroundMaskBounds",
            default_value=u.LinearColor(-70000.0, -90000.0, 1.0 / 230000.0, 1.0 / 180000.0),
        )
        bounds4 = node(u.MaterialExpressionAppendVector, x - 260, y + 120)
        assert lib.connect_material_expressions(bounds, "", bounds4, "A")
        assert lib.connect_material_expressions(bounds, "A", bounds4, "B")
        gm_uv = custom(
            x - 80, y, "GroundMask UV",
            "return saturate((Pos.xy - Bounds.xy) * Bounds.zw);",
            2, Pos=wpos, Bounds=bounds4,
        )
        gm_tex = node(
            u.MaterialExpressionTextureSampleParameter2D, x + 160, y,
            texture=t_gm_default,
            parameter_name="GroundMask",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
            sampler_source=CLAMP_SHARED,
        )
        assert lib.connect_material_expressions(gm_uv, "", gm_tex, "UVs")
        gm4 = node(u.MaterialExpressionAppendVector, x + 400, y)
        assert lib.connect_material_expressions(gm_tex, "", gm4, "A")
        assert lib.connect_material_expressions(gm_tex, "A", gm4, "B")
        return gm4

    return node, custom, tex2d, sample_gm


# ==============================================================================
# 1. M_Venue (Wave 2A Anti-Cartoon Weathering + Fixed Vertex-Height GroundAO +
#    Dual-Scale Normal Persistence past 15 m + Nanite) & M_Wire (Mip-Safe Wire)
# ==============================================================================
for name in ["M_Venue", "M_Wire"]:
    mat = open_mat(name)
    node, custom, tex2d, _ = make_helpers(mat)

    tex = node(
        u.MaterialExpressionTextureSampleParameter2D,
        -980, -220,
        texture=atlas,
        parameter_name="Artwork",
        sampler_source=WRAP_SHARED,
    )
    tint = node(u.MaterialExpressionVertexColor, -980, -420)
    wpos = node(u.MaterialExpressionWorldPosition, -1680, 140)
    # Vertex-baked height above local Silverstone ground (cm) in UV1.x (populated by
    # CookSilverstoneNanite.cpp & CircuitVenue.cpp -> fixes the broken world Pos.z GroundAO bug!).
    uv1_h = node(u.MaterialExpressionTextureCoordinate, -1680, -340, coordinate_index=1)

    uv_coarse = custom(
        -1360, 40, "World macro weathering UV",
        "return float2(Pos.x + Pos.z * 0.45, Pos.y - Pos.z * 0.35) * 0.00055;",
        2, Pos=wpos,
    )
    n_coarse = tex2d(noise, uv_coarse, -1040, 40, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

    ground_ao = node(u.MaterialExpressionScalarParameter, -760, -520, parameter_name="GroundAO", default_value=0.0)
    sat_scale = node(u.MaterialExpressionScalarParameter, -760, -420, parameter_name="SatScale", default_value=1.0)
    norm_str = node(u.MaterialExpressionScalarParameter, -760, 620, parameter_name="NormalStrength", default_value=0.0)
    rough_p = node(u.MaterialExpressionScalarParameter, -760, 120, parameter_name="Roughness", default_value=0.76)

    if name == "M_Venue":
        # Wave 2A: Dominant-axis World-Space Biplanar 2K detail overlay + Rain-Streak Grime
        # + Racing-Height Tyre Scuffs + Fixed UV1.x Height-Above-Ground Contact AO!
        vnorm = node(u.MaterialExpressionVertexNormalWS, -1680, 320)
        tile_m = node(u.MaterialExpressionScalarParameter, -1360, 420, parameter_name="DetailTileM", default_value=2.60)
        r_base = node(u.MaterialExpressionScalarParameter, -760, 520, parameter_name="DetailRoughBase", default_value=0.80)

        uv_detail = custom(
            -1120, 280, "Dominant-axis world-space biplanar UV",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM, 0.25);
""",
            2, Pos=wpos, N=vnorm, TileM=tile_m,
        )
        uv_grime = custom(
            -1120, 520, "Venue rain-streak & splash UV",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 8.0, p.z / 7.0);
""",
            2, Pos=wpos, N=vnorm,
        )
        uv_scuff = custom(
            -1120, 680, "Venue racing-height tyre scuff UV",
            """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 11.5, saturate(H.x / 120.0));
""",
            2, Pos=wpos, N=vnorm, H=uv1_h,
        )

        det_n = node(
            u.MaterialExpressionTextureSampleParameter2D, -840, 220,
            texture=t_conc_norm, parameter_name="DetailNormal",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
            sampler_source=WRAP_SHARED,
        )
        assert lib.connect_material_expressions(uv_detail, "", det_n, "UVs")

        det_orm = node(
            u.MaterialExpressionTextureSampleParameter2D, -840, 400,
            texture=t_conc_orm, parameter_name="DetailORM",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS,
            sampler_source=WRAP_SHARED,
        )
        assert lib.connect_material_expressions(uv_detail, "", det_orm, "UVs")

        grime_s = tex2d(t_grime, uv_grime, -840, 580, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
        scuff_s = tex2d(t_scuff, uv_scuff, -840, 740, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

        detail_pack = custom(
            -560, 400, "Pack biplanar detail normal/AO/roughDelta",
            "return float4(DetN.x, DetN.y, DetORM.r, DetORM.g - RBase);",
            4, DetN=(det_n, "RGB"), DetORM=(det_orm, "RGB"), RBase=r_base,
        )

        color = custom(
            -320, -240, "Wave 2A weathered venue albedo with fixed vertex-height GroundAO, grime & scuffs",
            """
float3 col = Tint * Art;
float luma = dot(col, float3(0.2126, 0.7152, 0.0722));
col = lerp(float3(luma, luma, luma), col, Sat);
// Calibrate FIA daylight white cap <= 0.60 linear (eliminates porcelain clipping on elevated stands)
float maxC = max(col.r, max(col.g, col.b));
if (maxC > 0.60) col *= (0.60 / maxC);

float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.32, 2.20, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
// Fixed elevation-invariant height above Silverstone local ground (cm) from UV1.x!
float hAboveGround = H.x;

float microAO = lerp(1.0, lerp(0.78, 1.09, Detail.z), detailVis * 0.84);
float weather = (0.94 + 0.12 * (Grime.b - 0.5)) * (0.96 + 0.08 * (Coarse - 0.5)) * microAO;

// Ground-contact AO + damp splash darkening 0..90 cm above local base (works on ALL 11.4 m elevated terrain!)
float baseBand = 1.0 - smoothstep(-6.0, 90.0, hAboveGround);
float gAO = 1.0 - GroundAO * baseBand * (0.72 + 0.45 * Grime.g);

// Vertical rain-streak grime under eaves & rooflines (> 120 cm above ground)
float rainGrime = Grime.r * isVert * smoothstep(80.0, 320.0, hAboveGround) * saturate(GroundAO * 1.45);
col *= weather * gAO;
col = lerp(col, col * float3(0.62, 0.62, 0.59), saturate(rainGrime * 0.68));

// Racing-height (30..95 cm) tyre wall-rub scuffs on trackside vertical walls & barriers
float wallHeightMask = smoothstep(22.0, 36.0, hAboveGround) * (1.0 - smoothstep(82.0, 108.0, hAboveGround)) * isVert;
float scuffAmt = saturate(Scuff.r * wallHeightMask * saturate(GroundAO * 1.85) * 0.55);
col = lerp(col, float3(0.022, 0.022, 0.025), scuffAmt);
return max(col, 0.0);
""",
            3, Tint=tint, Art=(tex, "RGB"), Coarse=(n_coarse, "R"),
            Detail=detail_pack, Pos=wpos, N=vnorm, H=uv1_h,
            Grime=(grime_s, "RGB"), Scuff=(scuff_s, "RGB"), GroundAO=ground_ao, Sat=sat_scale,
        )
        assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)

        rough = custom(
            -320, 80, "Weathered venue roughness with 2K micro variation & grime",
            """
float fw = length(fwidth(Pos.xyz) * 0.01);
float distFade = 1.0 - smoothstep(0.20, 1.65, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float r = R + (Coarse - 0.5) * 0.12 + Detail.w * 0.48 * distFade + Grime.r * isVert * 0.09;
return clamp(r, 0.16, 0.98);
""",
            1, R=rough_p, Coarse=(n_coarse, "R"), Detail=detail_pack, Pos=wpos, N=vnorm, Grime=(grime_s, "RGB"),
        )
        assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)

        normal_expr = custom(
            -320, 520, "World-space 2K biplanar detail normal (alive past 15 m!)",
            """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.62, fw);
float midFade  = 1.0 - smoothstep(0.42, 2.30, fw);
float s = max(Str, 0.20) * (1.85 * nearFade + 0.78 * midFade);
return normalize(float3(Detail.xy * s, 1.0));
""",
            3, Pos=wpos, Detail=detail_pack, Str=norm_str,
        )
        assert lib.connect_material_property(normal_expr, "", u.MaterialProperty.MP_NORMAL)
    else:
        # M_Wire stays lean, clean, and TSR-stable for masked catch-fencing & signage across ALL 3 circuits!
        uv_fine = custom(
            -1360, 200, "World fine weathering UV",
            "return float2(Pos.x + Pos.z * 0.71, Pos.y + Pos.z * 0.53) * 0.0042;",
            2, Pos=wpos,
        )
        n_fine = tex2d(noise, uv_fine, -1040, 200, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
        color = custom(
            -360, -240, "Weathered wire/masked albedo with fixed vertex-height GroundAO",
            """
float3 col = Tint * Art;
float luma = dot(col, float3(0.2126, 0.7152, 0.0722));
col = lerp(float3(luma, luma, luma), col, Sat);
float weather = 0.95 + 0.10 * (Coarse - 0.5) + 0.08 * (Fine - 0.5);
float gAO = 1.0 - GroundAO * (1.0 - smoothstep(-5.0, 82.0, H.x));
return max(col * weather * gAO, 0.0);
""",
            3, Tint=tint, Art=(tex, "RGB"), Coarse=(n_coarse, "R"), Fine=(n_fine, "R"),
            H=uv1_h, GroundAO=ground_ao, Sat=sat_scale,
        )
        assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)
        rough = custom(
            -360, 80, "Weathered wire roughness",
            "return clamp(R + (Coarse - 0.5) * 0.14 + (Fine - 0.5) * 0.08, 0.16, 0.98);",
            1, R=rough_p, Coarse=(n_coarse, "R"), Fine=(n_fine, "R"),
        )
        assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)

    metal = node(u.MaterialExpressionScalarParameter, -320, 210, parameter_name="Metallic", default_value=0.0)
    assert lib.connect_material_property(metal, "", u.MaterialProperty.MP_METALLIC)
    spec = node(u.MaterialExpressionScalarParameter, -320, 310, parameter_name="Specular", default_value=0.5)
    assert lib.connect_material_property(spec, "", u.MaterialProperty.MP_SPECULAR)

    glow = node(u.MaterialExpressionScalarParameter, -320, 410, parameter_name="Emissive", default_value=0.0)
    emit = node(u.MaterialExpressionMultiply, -100, 410)
    assert lib.connect_material_expressions(color, "", emit, "A")
    assert lib.connect_material_expressions(glow, "", emit, "B")
    assert lib.connect_material_property(emit, "", u.MaterialProperty.MP_EMISSIVE_COLOR)

    if name == "M_Wire":
        # Mip-aware opacity mask stabilization so fine wire mesh stays crisp without TSR shimmer
        wire_mask = custom(
            -360, 560, "TSR-stable mip-aware wire opacity mask",
            """
float fw = length(fwidth(Pos.xyz) * 0.01);
float distAtten = 1.0 - smoothstep(0.18, 0.72, fw) * 0.22;
return saturate(Alpha * distAtten);
""",
            1, Alpha=(tex, "A"), Pos=wpos,
        )
        assert lib.connect_material_property(wire_mask, "", u.MaterialProperty.MP_OPACITY_MASK)
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
        mat.set_editor_property("opacity_mask_clip_value", 0.36)
    lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert editor.save_loaded_asset(mat, False)
    u.log("Saved " + name)


# ==============================================================================
# 2. M_SilverstoneRunoff (P0.2 — L55 213k m^2 runoff + L52/L44/L56 paved aprons)
#    - World-Aligned dual-scale non-harmonic 2K coarse asphalt (1.5 m micro = 1365 px/m,
#      4.3 m oblique rotated + 14 m macro weathering -> ZERO tiling, 64x sharper!)
#    - Preserves painted markings/pit stripes when UseArtwork=1 (L52/L44/L56)
#    - 2K GroundMask Height-Lerp organic soil/grass rim feathering + gravel dust + barrier dirt
# ==============================================================================
mat = open_mat("M_SilverstoneRunoff")
node, custom, tex2d, sample_gm = make_helpers(mat)

tex = node(
    u.MaterialExpressionTextureSampleParameter2D, -1240, -520,
    texture=atlas, parameter_name="Artwork", sampler_source=WRAP_SHARED,
)
tint = node(u.MaterialExpressionVertexColor, -1240, -700)
wpos = node(u.MaterialExpressionWorldPosition, -2100, 80)
gm4 = sample_gm(wpos, -1620, 620)

use_art = node(u.MaterialExpressionScalarParameter, -760, -640, parameter_name="UseArtwork", default_value=0.0)
sat_scale = node(u.MaterialExpressionScalarParameter, -760, -540, parameter_name="SatScale", default_value=0.96)
rough_p = node(u.MaterialExpressionScalarParameter, -760, 120, parameter_name="Roughness", default_value=0.78)
spec_p = node(u.MaterialExpressionScalarParameter, -760, 220, parameter_name="Specular", default_value=0.36)
metal_p = node(u.MaterialExpressionScalarParameter, -760, 320, parameter_name="Metallic", default_value=0.0)

uv_r1 = custom(-1680, -240, "2K Runoff 1.5m micro UV", "return Pos.xy * 0.01 / 1.50;", 2, Pos=wpos)
uv_r2 = custom(-1680, -80, "2K Runoff 4.3m rotated UV", """
float2 m = Pos.xy * 0.01;
return float2(0.851 * m.x - 0.525 * m.y, 0.525 * m.x + 0.851 * m.y) / 4.30;
""", 2, Pos=wpos)
uv_rmacro = custom(-1680, 80, "Runoff 14m macro UV", "return Pos.xy * 0.01 / 14.0;", 2, Pos=wpos)
uv_rsoil = custom(-1680, 260, "2K Runoff rim soil UV", "return Pos.xy * 0.01 / 2.20;", 2, Pos=wpos)
uv_rgrav = custom(-1680, 420, "2K Runoff gravel spill UV", "return Pos.xy * 0.01 / 1.85;", 2, Pos=wpos)

r_base1 = tex2d(t_runoff_base, uv_r1, -1340, -320, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_norm1 = tex2d(t_runoff_norm, uv_r1, -1340, -160, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_norm2 = tex2d(t_runoff_norm, uv_r2, -1340, -80, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_orm1 = tex2d(t_runoff_orm, uv_r1, -1340, 0, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
r_base2 = tex2d(t_runoff_base, uv_r2, -1340, 160, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_macro = tex2d(noise, uv_rmacro, -1340, 320, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
r_soil_b = tex2d(t_soil_base, uv_rsoil, -1340, 480, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_soil_n = tex2d(t_soil_norm, uv_rsoil, -1340, 640, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_soil_orm = tex2d(t_soil_orm, uv_rsoil, -1340, 800, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
r_grav_b = tex2d(t_gravel_base, uv_rgrav, -1340, 960, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_grav_orm = tex2d(t_gravel_orm, uv_rgrav, -1340, 1120, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

# Shared rim blend factors: float3(soilRim, gravelSpill, barrierDark)
runoff_rim = custom(
    -760, 460, "Runoff GroundMask Height-Lerp rim weights",
    """
float grassDistM   = GM.a * 32.0;
float gravelDistM  = GM.b * 12.0;
float barrierDistM = GM.g * 10.0;
// Soften hard 90-deg slab cutout along grass borders with 2K Height-Lerp soil/dust rim
float rimZone = (1.0 - smoothstep(0.05, 1.05, grassDistM)) * (1.0 - UseArt * 0.65);
float soilRim = saturate((rimZone * 0.96 + (SoilORM.b - AspORM.b) * 0.48 - 0.28) / 0.26) * smoothstep(0.02, 0.22, rimZone);
// 2K pebble Height-Lerp scatter spilling 0..1.75 m across L32<->L55 borders (dissolves straight slab seam!)
float gravZone = 1.0 - smoothstep(0.05, 1.75, gravelDistM);
float gravelSpill = saturate((gravZone * 0.95 + (GravORM.b - AspORM.b) * 0.58 - 0.34) / 0.22) * smoothstep(0.03, 0.22, gravZone);
// Subtle rubber/drainage darkening within 1.8 m of outer barriers
float barrierDark = (1.0 - smoothstep(0.10, 1.85, barrierDistM)) * 0.24;
return float3(soilRim, gravelSpill, barrierDark);
""",
    3, GM=gm4, AspORM=(r_orm1, "RGB"), SoilORM=(r_soil_orm, "RGB"), GravORM=(r_grav_orm, "RGB"), UseArt=use_art,
)

color = custom(
    -320, -260, "2K World-Aligned Silverstone runoff asphalt with markings & rim blend",
    """
// Non-harmonic 1.5m + 4.3m + 14m macro blend completely eliminates tiling & fan stretching
float3 aspMix = lerp(Base1, Base2, 0.36);
// Macro resurfacing variation & weathered tarmac patches (gives realistic Forza-grade runoff depth)
float macroPatch = lerp(0.80, 1.18, Macro);
float3 aspCol = aspMix * macroPatch * lerp(0.82, 1.12, AspORM.r);
// Calibrate raw L55 runoff to authentic dark weathered Silverstone tarmac (~0.064 linear, ~23% lighter than racing track)
float3 rawRunoff = aspCol * 0.72;

// For painted aprons/pit lane/venue kerbs (L52/L44/L56), overlay 2K asphalt grain on artwork
float3 artCol = Tint * Art;
float luma = dot(artCol, float3(0.2126, 0.7152, 0.0722));
artCol = lerp(float3(luma, luma, luma), artCol, Sat);
float3 grainFac = clamp(aspCol / 0.088, 0.68, 1.38);
float isBrightPaint = smoothstep(0.22, 0.55, luma);
float3 paintedRunoff = artCol * lerp(grainFac, lerp(float3(1.,1.,1.), grainFac, 0.45), isBrightPaint);

float3 col = lerp(rawRunoff, paintedRunoff, UseArt);
// Scattered 2K pea-gravel pebbles & dust along gravel trap borders
col = lerp(col, GravBase * 0.84, Rim.y * 0.72 * (1.0 - isBrightPaint * 0.65));
// Height-Lerp damp verge soil/earth rim along grass borders
col = lerp(col, SoilBase * 0.78, Rim.x * 0.76);
// Subtle contact darkening near outer barriers
col *= (1.0 - Rim.z);
return max(col, 0.0);
""",
    3, Tint=tint, Art=(tex, "RGB"), UseArt=use_art, Sat=sat_scale,
    Base1=(r_base1, "RGB"), Base2=(r_base2, "RGB"), AspORM=(r_orm1, "RGB"),
    Macro=(r_macro, "R"), SoilBase=(r_soil_b, "RGB"), GravBase=(r_grav_b, "RGB"), Rim=runoff_rim,
)
assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)

rough = custom(
    -320, 80, "Option A 2K Runoff roughness with mip compensation",
    """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float mipComp = (1.0 - nearFade) * 0.10;
float r = clamp(R + (AspORM.g - 0.76) * 0.44 + (Macro - 0.5) * 0.10 + mipComp, 0.60, 0.96);
r = lerp(r, 0.92, Rim.x * 0.80);
r = lerp(r, 0.91, Rim.y * 0.45);
return r;
""",
    1, Pos=wpos, R=rough_p, AspORM=(r_orm1, "RGB"), Macro=(r_macro, "R"), Rim=runoff_rim,
)
assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)

spec_expr = custom(
    -320, 220, "Option A Silverstone Runoff specular (0.36 tarmac -> 0.15 soil / 0.17 gravel spill rim)",
    """
float tarmacSpec = min(Spec, lerp(0.36, 0.40, UseArt));
float s = lerp(tarmacSpec, 0.17, Rim.y * 0.85);
s = lerp(s, 0.15, Rim.x * 0.90);
return clamp(s, 0.14, 0.42);
""",
    1, Spec=spec_p, UseArt=use_art, Rim=runoff_rim,
)
assert lib.connect_material_property(spec_expr, "", u.MaterialProperty.MP_SPECULAR)
assert lib.connect_material_property(metal_p, "", u.MaterialProperty.MP_METALLIC)

normal_expr = custom(
    -320, 420, "Option A 2K Runoff dual-scale aggregate & rim soil normal",
    """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float midFade  = 1.0 - smoothstep(0.30, 1.75, fw);
float2 n2Rot = float2(0.851 * AspN2.x + 0.525 * AspN2.y, -0.525 * AspN2.x + 0.851 * AspN2.y);
float2 nAsp = AspN.xy * (1.05 * nearFade) + n2Rot * (0.52 * midFade);
float2 nSoil = SoilN.xy * (0.78 * nearFade + 0.28 * midFade);
return normalize(float3(lerp(nAsp, nSoil, Rim.x * 0.80), 1.0));
""",
    3, Pos=wpos, AspN=(r_norm1, "RGB"), AspN2=(r_norm2, "RGB"), SoilN=(r_soil_n, "RGB"), Rim=runoff_rim,
)
assert lib.connect_material_property(normal_expr, "", u.MaterialProperty.MP_NORMAL)
lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
assert editor.save_loaded_asset(mat, False)
u.log("Saved M_SilverstoneRunoff")


# ==============================================================================
# 3. M_SilverstoneGravel (P0.2 — L32/L59 110k m^2 FIA raked gravel traps)
#    - Dual-scale non-harmonic 2K T_PBR_GravelSilverstone (1.85 m micro = 1107 px/m +
#      4.95 m rotated 41.3 deg + 19 m damp/dry macro patches -> ZERO wallpaper repeat!)
#    - Curve-following FIA raked furrows (~0.50 m pitch) derived from smooth 2K GroundMask
#      iso-contours with screen-space derivative normal projection & auto anti-aliasing
#    - 2K GroundMask Height-Lerp organic soil/grass border blend (no hard slab seams!)
# ==============================================================================
mat = open_mat("M_SilverstoneGravel")
node, custom, tex2d, sample_gm = make_helpers(mat)

tint = node(u.MaterialExpressionVertexColor, -1240, -620)
wpos = node(u.MaterialExpressionWorldPosition, -2100, 80)
gm4 = sample_gm(wpos, -1620, 620)

rough_p = node(u.MaterialExpressionScalarParameter, -760, 120, parameter_name="Roughness", default_value=0.93)
spec_p = node(u.MaterialExpressionScalarParameter, -760, 220, parameter_name="Specular", default_value=0.18)

uv_gr1 = custom(-1680, -240, "2K Gravel 1.85m micro UV", "return Pos.xy * 0.01 / 1.85;", 2, Pos=wpos)
uv_gr2 = custom(-1680, -80, "2K Gravel 4.95m rotated UV", """
float2 m = Pos.xy * 0.01;
return float2(0.751 * m.x - 0.660 * m.y, 0.660 * m.x + 0.751 * m.y) / 4.95;
""", 2, Pos=wpos)
uv_grmacro = custom(-1680, 80, "Gravel 19m damp/dry macro UV", "return Pos.xy * 0.01 / 19.0;", 2, Pos=wpos)
uv_grsoil = custom(-1680, 260, "2K Gravel border soil UV", "return Pos.xy * 0.01 / 2.20;", 2, Pos=wpos)

gr_base1 = tex2d(t_gravel_base, uv_gr1, -1340, -320, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_norm1 = tex2d(t_gravel_norm, uv_gr1, -1340, -160, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_orm1 = tex2d(t_gravel_orm, uv_gr1, -1340, 0, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
gr_base2 = tex2d(t_gravel_base, uv_gr2, -1340, 160, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_norm2 = tex2d(t_gravel_norm, uv_gr2, -1340, 320, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_macro = tex2d(noise, uv_grmacro, -1340, 480, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
gr_soil_b = tex2d(t_soil_base, uv_grsoil, -1340, 640, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_soil_n = tex2d(t_soil_norm, uv_grsoil, -1340, 800, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_soil_orm = tex2d(t_soil_orm, uv_grsoil, -1340, 960, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

# Compute curve-following FIA raked furrow wave & border Height-Lerp once
# Returns float4(furrowWave [-1..1], furrowFade [0..1], soilBorder [0..1], isoDistM)
gravel_field = custom(
    -760, 440, "FIA raked furrow wave & Height-Lerp border",
    """
// Full 32 m continuous inward grass distance covers entire Silverstone gravel trap width (zero mid-trap seam!)
float grassDistM   = GM.a * 32.0;
float barrierDistM = GM.g * 10.0;
// Refined parallel ~0.62 m FIA harrow rake furrows following the smooth curve of the trap
float phase = (grassDistM + 0.18 * (Macro - 0.5)) * (6.2831853 / 0.62);
float fw = fwidth(grassDistM);
// Anti-aliased fade at distance AND stop raking cleanly within 0.55 m of trap borders/barriers
float furrowFade = (1.0 - smoothstep(0.05, 0.22, fw)) * smoothstep(0.45, 1.35, grassDistM) * smoothstep(0.35, 1.15, barrierDistM);
// Slight natural harrow-pass modulation so furrows feel hand-raked rather than robotic
float furrowWave = sin(phase) * (0.72 + 0.28 * sin(phase * 0.17 + Macro * 6.283));

// Height-Lerp dark verge soil/thatch along the outer 1.05 m gravel-to-grass border
float rimZone = 1.0 - smoothstep(0.05, 1.05, grassDistM);
float soilBorder = saturate((rimZone * 0.94 + (SoilORM.b - GravORM.b) * 0.55 - 0.30) / 0.24) * smoothstep(0.03, 0.22, rimZone);
return float4(furrowWave, furrowFade, soilBorder, grassDistM);
""",
    4, GM=gm4, GravORM=(gr_orm1, "RGB"), SoilORM=(gr_soil_orm, "RGB"), Macro=(gr_macro, "R"),
)

color = custom(
    -320, -240, "2K Silverstone raked pea-gravel albedo",
    """
// Dual-scale non-harmonic 2K pebble blend (eliminates 2 m wallpaper repeat completely)
float3 gMix = lerp(Base1, Base2, 0.42);
// Normalize LayerTint (L32 ~ 0.44 -> 1.0, L59 ~ 0.33 -> 0.78 warm sand border)
float3 tintNorm = clamp(Tint / 0.44, 0.68, 1.15);
// Organic damp/compacted patches across the 19 m macro scale
float moisture = 0.84 + 0.28 * Macro;
float3 col = gMix * tintNorm * moisture * lerp(0.80, 1.10, ORM.r) * 0.84;
// Refined FIA harrow furrow trough cavity AO & crest sun-catch (pebble-dominant, not sand-dune)
float furrowShade = 1.0 + Field.x * Field.y * 0.062;
col *= furrowShade;
// Organic damp soil/thatch Height-Lerp border along grass rim
col = lerp(col, SoilBase * 0.78, Field.z * 0.78);
return max(col, 0.0);
""",
    3, Tint=tint, Base1=(gr_base1, "RGB"), Base2=(gr_base2, "RGB"), ORM=(gr_orm1, "RGB"),
    Macro=(gr_macro, "R"), SoilBase=(gr_soil_b, "RGB"), Field=gravel_field,
)
assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)

rough = custom(
    -320, 80, "2K Gravel roughness",
    """
float r = clamp(R + (ORM.g - 0.90) * 0.38 - (Macro - 0.5) * 0.08, 0.82, 0.98);
return lerp(r, 0.92, Field.z * 0.75);
""",
    1, R=rough_p, ORM=(gr_orm1, "RGB"), Macro=(gr_macro, "R"), Field=gravel_field,
)
assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)
assert lib.connect_material_property(spec_p, "", u.MaterialProperty.MP_SPECULAR)

normal_expr = custom(
    -320, 420, "2K Gravel pebbles + curve-following FIA raked furrow normal",
    """
float distFade = 1.0 - smoothstep(0.05, 0.44, length(fwidth(Pos.xy) * 0.01));
// Blend dual-scale 2K pebble micro-normals (rotate second normal back by -41.3 deg)
float2 n2Rot = float2(0.751 * N2.x + 0.660 * N2.y, -0.660 * N2.x + 0.751 * N2.y);
float2 pebbleN = (N1.xy * 0.82 + n2Rot * 0.45) * 1.35 * distFade;

// Project refined 1.6 cm FIA harrow rake ridge slope cleanly into tangent space
float relief = Field.x * Field.y * 1.6;
float3 a = ddx(Pos);
float3 b = ddy(Pos);
float3 surfN = normalize(cross(a, b));
float denom = max(0.25, length(cross(a, b)));
float3 slopeWS = (cross(b, surfN) * ddx(relief) + cross(surfN, a) * ddy(relief)) / denom;
float2 furrowN = -clamp(mul(Parameters.TangentToWorld, slopeWS).xy, -0.24, 0.24) * Field.y;

float2 totalN = lerp(pebbleN + furrowN, SoilN.xy * 0.78 * distFade, Field.z * 0.80);
return normalize(float3(totalN, 1.0));
""",
    3, Pos=wpos, N1=(gr_norm1, "RGB"), N2=(gr_norm2, "RGB"), SoilN=(gr_soil_n, "RGB"), Field=gravel_field,
)
assert lib.connect_material_property(normal_expr, "", u.MaterialProperty.MP_NORMAL)
lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
assert editor.save_loaded_asset(mat, False)
u.log("Saved M_SilverstoneGravel")
u.log("All Silverstone P0 venue, runoff and gravel materials saved cleanly.")
