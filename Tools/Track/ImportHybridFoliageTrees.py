"""Import Contender C Wave 1 Dual-Layer Hybrid Nanite Hero Trees, Lombardy Poplar,
Multi-Story Edge Sapling, Jagged Opaque Far Groves, and Dusk-Aligned Volumetric Canopy
Materials into Unreal Engine 5.9 (/Game/Track/HybridFoliage/).

Master Materials (3 total — registered in TourTrackRegistry.cpp PrewarmMaterials):
  - M_HybridFoliageBark : 100% Opaque Fixed-Function Nanite PBR Bark + Root-Collar AO + M5 Wetness
  - M_HybridFoliageCore : 100% Opaque Fixed-Function Nanite (Single-Sided, ZERO WPO) using
                          MSM_TWO_SIDED_FOLIAGE for physically matched backlit solar transmission!
                          Drives BOTH:
                            * Hero Early-Z Interior Cores (MI_*_Core: low SssScale=0.24, recessed cavity)
                            * >135 m Far Groves & Skyline Ribbons (MI_*_FarGrove: full sun-aligned
                              Dusk backlit rim/translucency + lifted shadow cavity matching
                              M_HybridFoliageLeaf across Noon & Dusk with zero dark silhouette step!)
  - M_HybridFoliageLeaf : Tight-Cutout Masked Outer Botanical Sprigs (Two-Sided, MSM_TWO_SIDED_FOLIAGE,
                          Nanite PRESERVE_AREA, ZERO WPO) driving Oaks, Beeches, Lombardy Poplars,
                          and Multi-Story Edge Saplings (all sharing just 2 PBR leaf atlases -> 0 extra!).

Run via:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 `
        -run=pythonscript "-script=Tools/Track/ImportHybridFoliageTrees.py"
"""

from __future__ import annotations

import json
import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "HybridFoliageTrees"
FOLDER = "/Game/Track/HybridFoliage"
TEX_FOLDER = f"{FOLDER}/Textures"
MAT_FOLDER = f"{FOLDER}/Materials"

ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()
EDIT = u.MaterialEditingLibrary
WEATHER_MPC = ASSETS.load_asset("/Game/Rendering/MPC_TourWeather")
assert WEATHER_MPC, "Missing /Game/Rendering/MPC_TourWeather"

manifest = json.loads((SRC / "manifest.json").read_text(encoding="utf-8"))


def node(mat, cls_name: str, x: int, y: int, **props):
    expr = EDIT.create_material_expression(mat, getattr(u, "MaterialExpression" + cls_name), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def custom(mat, x: int, y: int, desc: str, code: str, size: int, **sources):
    pins = []
    for sname in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        pins.append(pin)
    expr = node(
        mat, "Custom", x, y,
        description=desc, code=code, inputs=pins,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for sname, src in sources.items():
        n_expr, ch = src if isinstance(src, tuple) else (src, "")
        assert EDIT.connect_material_expressions(n_expr, ch, expr, sname), f"Failed connect {sname}"
    return expr


def open_mat(name: str):
    path = f"{MAT_FOLDER}/{name}"
    mat = (
        ASSETS.load_asset(path)
        if ASSETS.does_asset_exist(path)
        else TOOLS.create_asset(name, MAT_FOLDER, u.Material, u.MaterialFactoryNew())
    )
    EDIT.delete_all_material_expressions(mat)
    return mat


def open_mi(name: str, parent):
    path = f"{MAT_FOLDER}/{name}"
    mi = (
        ASSETS.load_asset(path)
        if ASSETS.does_asset_exist(path)
        else TOOLS.create_asset(name, MAT_FOLDER, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    EDIT.set_material_instance_parent(mi, parent)
    return mi


# ==============================================================================
# 1. Import Shared PBR Textures (2 species atlases total — 0 extra leaf textures!)
# ==============================================================================
textures: dict[str, u.Texture2D] = {}
import_tasks = []
for png in sorted(SRC.glob("T_*.png")):
    task = u.AssetImportTask()
    task.automated = True
    task.replace_existing = True
    task.save = True
    task.filename = str(png.resolve())
    task.destination_path = TEX_FOLDER
    task.destination_name = png.stem
    import_tasks.append(task)
if import_tasks:
    TOOLS.import_asset_tasks(import_tasks)

for png in sorted(SRC.glob("T_*.png")):
    tex = ASSETS.load_asset(f"{TEX_FOLDER}/{png.stem}")
    assert tex, f"Failed to import {png.stem}"
    if png.stem.endswith("_Normal"):
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
        tex.set_editor_property("srgb", False)
    elif png.stem.endswith("_ORM"):
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_MASKS)
        tex.set_editor_property("srgb", False)
    else:
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
        tex.set_editor_property("srgb", True)
        if "_Leaf_Base" in png.stem:
            try:
                tex.set_editor_property("alpha_coverage_thresholds", u.Vector4(0.0, 0.0, 0.0, 0.48))
            except Exception:
                pass
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    assert ASSETS.save_loaded_asset(tex, False)
    textures[png.stem] = tex

u.log(f"Imported {len(textures)} HybridFoliage PBR textures to {TEX_FOLDER}")

def_bark_b = textures["T_HybridOak_Bark_Base"]
def_bark_n = textures["T_HybridOak_Bark_Normal"]
def_bark_o = textures["T_HybridOak_Bark_ORM"]
def_leaf_b = textures["T_HybridOak_Leaf_Base"]
def_leaf_n = textures["T_HybridOak_Leaf_Normal"]
def_leaf_o = textures["T_HybridOak_Leaf_ORM"]
def_core_b = textures["T_HybridOak_Core_Base"]
def_core_n = textures["T_HybridOak_Core_Normal"]
def_core_o = textures["T_HybridOak_Core_ORM"]


# ==============================================================================
# 2. Master Material A: M_HybridFoliageBark (100% Opaque Fixed-Function Nanite)
# ==============================================================================
def build_bark_master():
    mat = open_mat("M_HybridFoliageBark")
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)

    s_base = node(mat, "TextureSampleParameter2D", -1020, -260, parameter_name="BaseColor", texture=def_bark_b,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_norm = node(mat, "TextureSampleParameter2D", -1020, 40, parameter_name="Normal", texture=def_bark_n,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_orm = node(mat, "TextureSampleParameter2D", -1020, 320, parameter_name="ORM", texture=def_bark_o,
                 sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    p_tint = node(mat, "VectorParameter", -1020, -480, parameter_name="Tint",
                  default_value=u.LinearColor(0.54, 0.50, 0.44, 1.0))
    p_rough = node(mat, "ScalarParameter", -680, 260, parameter_name="RoughnessScale", default_value=1.0)
    p_spec = node(mat, "ScalarParameter", -680, 380, parameter_name="Specular", default_value=0.18)
    vcol = node(mat, "VertexColor", -1020, -680)
    wpos = node(mat, "WorldPosition", -1280, -820)
    lpos = node(mat, "TransformPosition", -1020, -820,
                transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
                transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL)
    assert EDIT.connect_material_expressions(wpos, "", lpos, "")

    bark_col = custom(
        mat, -460, -280, "Grounded PBR Bark + Baked Canopy Shadow + Root Duff Collar",
        """
float3 col = Tex * Tint;
float ao = saturate(VCol.r) * lerp(0.65, 1.0, saturate(Orm.r));
float rootDuff = 1.0 - saturate((LP.z + 25.0) / 145.0);
float3 mossSoil = float3(0.036, 0.038, 0.022);
col = lerp(col, mossSoil, rootDuff * 0.42);
return max(col * lerp(0.42, 1.05, ao), 0.0);
""",
        3, Tex=(s_base, "RGB"), Tint=p_tint, VCol=(vcol, "RGB"), Orm=(s_orm, "RGB"), LP=lpos,
    )
    bark_rough = custom(
        mat, -460, 240, "Bark PBR Roughness",
        "return clamp(Orm.g * RScale, 0.62, 0.96);",
        1, Orm=(s_orm, "RGB"), RScale=p_rough,
    )
    apply_trackside_wetness(
        mat, WEATHER_MPC, bark_col, bark_rough, dry_spec=p_spec, dry_norm=(s_norm, "RGB"),
        albedo_dark=0.56, sat_boost=1.06, wet_min_rough=0.40, wet_rough_scale=0.52,
        wet_spec=0.34, vertical_drips=True, drip_min_rough=0.36, drip_max_rough=0.46, far_min_rough=0.68,
    )
    assert EDIT.connect_material_property(node(mat, "Constant", -460, 460, r=0.0), "", u.MaterialProperty.MP_METALLIC)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log("Saved M_HybridFoliageBark")
    return mat


# ==============================================================================
# 3. Master Material B: M_HybridFoliageCore (100% Opaque Fixed-Function Nanite!)
#    Uses MSM_TWO_SIDED_FOLIAGE (single-sided opaque!) so Far Groves (> 135 m) receive
#    the EXACT same backlit Dusk solar transmission as M_HybridFoliageLeaf, while Hero
#    Interior Cores keep low SssScale (0.24) and stay naturally recessed inside outer sprigs!
# ==============================================================================
def build_core_master():
    mat = open_mat("M_HybridFoliageCore")
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)

    s_base = node(mat, "TextureSampleParameter2D", -1120, -240, parameter_name="BaseColor", texture=def_core_b,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_norm = node(mat, "TextureSampleParameter2D", -1120, 80, parameter_name="Normal", texture=def_core_n,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_orm = node(mat, "TextureSampleParameter2D", -1120, 360, parameter_name="ORM", texture=def_core_o,
                 sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    p_tint = node(mat, "VectorParameter", -1120, -520, parameter_name="Tint",
                  default_value=u.LinearColor(0.56, 0.66, 0.40, 1.0))
    p_cool = node(mat, "VectorParameter", -1120, -700, parameter_name="CoolLeafTint",
                  default_value=u.LinearColor(0.76, 0.88, 0.76, 1.0))
    p_warm = node(mat, "VectorParameter", -1120, -880, parameter_name="WarmLeafTint",
                  default_value=u.LinearColor(1.04, 0.96, 0.72, 1.0))
    p_desat = node(mat, "ScalarParameter", -1120, -1020, parameter_name="DesatAmount", default_value=0.16)
    p_cav_min = node(mat, "ScalarParameter", -1120, 560, parameter_name="CavityMin", default_value=0.38)
    p_sss = node(mat, "ScalarParameter", -1120, 680, parameter_name="SssScale", default_value=0.26)
    p_dusk_boost = node(mat, "ScalarParameter", -1120, 800, parameter_name="DuskBacklitBoost", default_value=0.0)
    p_dusk_lift = node(mat, "ScalarParameter", -1120, 920, parameter_name="DuskAlbedoLift", default_value=0.0)
    p_rough = node(mat, "ScalarParameter", -720, 360, parameter_name="RoughnessBase", default_value=0.78)
    p_spec = node(mat, "ScalarParameter", -720, 480, parameter_name="Specular", default_value=0.16)

    vcol = node(mat, "VertexColor", -1120, 1060)
    rand = node(mat, "PerInstanceRandom", -1120, 1200)
    wpos = node(mat, "WorldPosition", -1120, 1320)
    cpos = node(mat, "CameraPositionWS", -1120, 1440)
    camvec = node(mat, "CameraVectorWS", -1120, 1560)
    sundir = node(mat, "SkyAtmosphereLightDirection", -1120, 1680)

    core_col = custom(
        mat, -480, -280, "Volumetric Opaque Leaf-Bed Core & Dusk-Aligned Far-Grove Albedo",
        """
struct N3 {
    float H(float3 p) {
        p = frac(p * float3(0.1031, 0.1030, 0.0973));
        p += dot(p, p.yxz + 33.33);
        return frac((p.x + p.y) * p.z);
    }
    float V(float3 p) {
        float3 i = floor(p), f = frac(p);
        f = f * f * (3.0 - 2.0 * f);
        return lerp(
            lerp(lerp(H(i), H(i+float3(1,0,0)), f.x), lerp(H(i+float3(0,1,0)), H(i+float3(1,1,0)), f.x), f.y),
            lerp(lerp(H(i+float3(0,0,1)), H(i+float3(1,0,1)), f.x), lerp(H(i+float3(0,1,1)), H(i+float3(1,1,1)), f.x), f.y),
            f.z);
    }
};
N3 n;
float3 col = Tex * Tint;
float luma = dot(col, float3(0.2126, 0.7152, 0.0722));
col = lerp(col, float3(luma, luma, luma), saturate(Desat));

// Tree-level + per-sub-crown lobe natural warm/cool botanical variation
float hueMix = saturate(0.55 * smoothstep(0.12, 0.88, Rand) + 0.35 * saturate(VCol.b) + 0.10 * saturate(VColA));
float3 vary = lerp(Cool, Warm, hueMix);
float lumVar = 0.86 + 0.22 * frac(Rand * 3.71);

// Macro bough-scale dappled shade + baked 3D Cavity AO & Hemispherical Sky Exposure
float3 m = WPos * 0.01;
float dapple = lerp(0.84, 1.16, n.V(m * 0.55 + 11.7));
float cavAO = lerp(CavMin, 1.08, saturate(VCol.r));
float skyAO = lerp(0.66, 1.06, saturate(VCol.g));

// Gentle low-sun Dusk ambient lift strictly on Far Groves (DuskLift > 0) so shadowed >135 m
// groves match foreground M_HybridFoliageLeaf's golden-hour sky bounce (1.0x at Noon!)
float sunElev = saturate(SunDir.z);
float duskFactor = 1.0 - smoothstep(0.16, 0.46, sunElev);
float duskBounce = 1.0 + duskFactor * DuskLift * lerp(0.65, 1.0, saturate(VCol.g));

return max(col * vary * lumVar * cavAO * skyAO * dapple * duskBounce, 0.0);
""",
        3, Tex=(s_base, "RGB"), Tint=p_tint, Cool=p_cool, Warm=p_warm, Desat=p_desat,
        VCol=(vcol, "RGB"), VColA=(vcol, "A"), Rand=rand, WPos=wpos, CavMin=p_cav_min,
        SunDir=sundir, DuskLift=p_dusk_lift,
    )

    core_rough = custom(
        mat, -480, 340, "Opaque Leaf-Bed Roughness + Distance Specular AA",
        """
float camDistM = length(WPos - CamPos) * 0.01;
float farRamp = smoothstep(35.0, 95.0, camDistM);
float r = lerp(clamp(Orm.g * 0.92 + 0.08, 0.56, 0.88), RBase, 0.45);
return clamp(lerp(r, max(r, 0.84), farRamp), 0.56, 0.92);
""",
        1, Orm=(s_orm, "RGB"), RBase=p_rough, WPos=wpos, CamPos=cpos,
    )

    # Wave 2 HeavyRain Frosty Glare Fix:
    # - Zero artificial grey grazing_sheen wash (was tinting dark canopies pale grey!)
    # - Deeper wet porosity darkening (0.56x, sat 1.18) -> genuinely damp dark forest green
    # - Raised wet roughness floor (0.50..0.84) + damped wet specular (<= 0.09) so overcast
    #   rain skies never wash wet foliage into pale silvery patches; bit-identical when dry!
    wet_core = apply_trackside_wetness(
        mat, WEATHER_MPC, core_col, core_rough, dry_spec=None, dry_norm=None,
        albedo_dark=0.56, sat_boost=1.18, wet_min_rough=0.50, wet_rough_scale=0.84,
        wet_spec=0.09, grazing_sheen=0.0, vertical_drips=False,
        far_min_rough=0.84, far_start_cm=3500.0, far_end_cm=7500.0,
        connect_outputs=False,
    )
    assert EDIT.connect_material_property(wet_core["base"], "", u.MaterialProperty.MP_BASE_COLOR)
    assert EDIT.connect_material_property(wet_core["rough"], "", u.MaterialProperty.MP_ROUGHNESS)

    mpc_wet = node(mat, "CollectionParameter", -1120, 1800, collection=WEATHER_MPC, parameter_name="GlobalWetness")
    mpc_show = node(mat, "CollectionParameter", -1120, 1920, collection=WEATHER_MPC, parameter_name="ShowroomMask")

    core_spec = custom(
        mat, -160, 480, "Wet-Damped Foliage Core Specular (Zero Overcast Sky Frost)",
        """
float effWet = saturate(Wet) * saturate(Show);
if (effWet <= 1e-4) return DrySpec;
return lerp(DrySpec, min(DrySpec, 0.09), effWet);
""",
        1, DrySpec=p_spec, Wet=mpc_wet, Show=mpc_show,
    )
    assert EDIT.connect_material_property(core_spec, "", u.MaterialProperty.MP_SPECULAR)

    # Calibrated sun-aligned backlit SSS transmission matching M_HybridFoliageLeaf at Dusk!
    # Wired from wet_core["base"] + rain-damped SSS so wet canopies stay rich damp green under rain!
    core_sss = custom(
        mat, -160, 40, "Sun-Aligned Far-Grove Backlit SSS Matching Foreground Leaves at Dusk",
        """
float effWet = saturate(Wet) * saturate(Show);
float tipW = lerp(0.30, 1.12, saturate(VColA * 0.68 + VCol.r * 0.32));
float sunElev = saturate(SunDir.z);
float duskFactor = 1.0 - smoothstep(0.16, 0.44, sunElev);
float backlit = pow(saturate(dot(-normalize(CamVec), normalize(SunDir))), 2.2);
float rimGain = 1.0 + duskFactor * DuskBoost * lerp(0.45, 1.20, backlit) * lerp(0.55, 1.0, saturate(VColA));
float wetSssDamp = lerp(1.0, 0.48, effWet);
return max((Col * (SssScale * wetSssDamp) * tipW * rimGain + float3(0.008, 0.012, 0.003) * saturate(SssScale) * wetSssDamp) * float3(0.88, 0.96, 0.46), 0.0);
""",
        3, Col=wet_core["base"], SssScale=p_sss, DuskBoost=p_dusk_boost,
        VCol=(vcol, "RGB"), VColA=(vcol, "A"), SunDir=sundir, CamVec=camvec, Wet=mpc_wet, Show=mpc_show,
    )
    assert EDIT.connect_material_property(core_sss, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)
    assert EDIT.connect_material_property(s_norm, "RGB", u.MaterialProperty.MP_NORMAL)
    assert EDIT.connect_material_property(node(mat, "Constant", -480, 560, r=0.0), "", u.MaterialProperty.MP_METALLIC)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log("Saved M_HybridFoliageCore (Opaque Fixed-Function Nanite + Sun-Aligned Backlit SSS)")
    return mat


# ==============================================================================
# 4. Master Material C: M_HybridFoliageLeaf (Volumetric Lightfield Outer Sprigs!)
# ==============================================================================
def build_leaf_master():
    mat = open_mat("M_HybridFoliageLeaf")
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    mat.set_editor_property("opacity_mask_clip_value", 0.30)

    s_base = node(mat, "TextureSampleParameter2D", -1080, -240, parameter_name="BaseColor", texture=def_leaf_b,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR)
    s_norm = node(mat, "TextureSampleParameter2D", -1080, 120, parameter_name="Normal", texture=def_leaf_n,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    s_orm = node(mat, "TextureSampleParameter2D", -1080, 420, parameter_name="ORM", texture=def_leaf_o,
                 sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    p_tint = node(mat, "VectorParameter", -1080, -520, parameter_name="Tint",
                  default_value=u.LinearColor(0.56, 0.66, 0.40, 1.0))
    p_cool = node(mat, "VectorParameter", -1080, -700, parameter_name="CoolLeafTint",
                  default_value=u.LinearColor(0.76, 0.88, 0.76, 1.0))
    p_warm = node(mat, "VectorParameter", -1080, -880, parameter_name="WarmLeafTint",
                  default_value=u.LinearColor(1.04, 0.96, 0.72, 1.0))
    p_desat = node(mat, "ScalarParameter", -1080, -1040, parameter_name="DesatAmount", default_value=0.16)
    p_alpha_boost = node(mat, "ScalarParameter", -1080, 680, parameter_name="AlphaBoost", default_value=0.55)
    p_sss = node(mat, "ScalarParameter", -1080, 800, parameter_name="SssScale", default_value=0.92)
    p_rough_min = node(mat, "ScalarParameter", -700, 420, parameter_name="CuticleRoughMin", default_value=0.46)
    p_spec = node(mat, "ScalarParameter", -700, 540, parameter_name="Specular", default_value=0.28)

    vcol = node(mat, "VertexColor", -1080, 940)
    rand = node(mat, "PerInstanceRandom", -1080, 1080)
    wpos = node(mat, "WorldPosition", -1080, 1200)
    cpos = node(mat, "CameraPositionWS", -1080, 1320)

    leaf_col = custom(
        mat, -460, -300, "Volumetric Canopy Lightfield Leaf Albedo (3D Cavity AO + Sky Exposure + Lobe Hue)",
        """
float3 rawCol = Tex * Tint;
float luma = dot(rawCol, float3(0.2126, 0.7152, 0.0722));
rawCol = lerp(rawCol, float3(luma, luma, luma), saturate(Desat));

float hueMix = saturate(0.50 * smoothstep(0.14, 0.86, Rand) + 0.35 * saturate(VCol.b) + 0.15 * saturate(VColA));
float3 vary = lerp(Cool, Warm, hueMix);
float lumVar = 0.84 + 0.24 * frac(Rand * 3.71);

float cavityAO = lerp(0.26, 1.10, saturate(VCol.r));
float skyExp   = lerp(0.62, 1.06, saturate(VCol.g));

return max(rawCol * vary * lumVar * cavityAO * skyExp, 0.0);
""",
        3, Tex=(s_base, "RGB"), Tint=p_tint, Cool=p_cool, Warm=p_warm, Desat=p_desat,
        Rand=rand, VCol=(vcol, "RGB"), VColA=(vcol, "A"),
    )

    alpha_mask = custom(
        mat, -460, -20, "Zero-Bloat Gentle Distance Mip-Preserving Alpha Mask",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float mipGain = 1.0 + saturate(fw * 2.2) * Boost;
return saturate(Alpha * mipGain);
""",
        1, Alpha=(s_base, "A"), Pos=wpos, Boost=p_alpha_boost,
    )
    assert EDIT.connect_material_property(alpha_mask, "", u.MaterialProperty.MP_OPACITY_MASK)

    leaf_rough = custom(
        mat, -460, 380, "Botanical Leaf Cuticle Roughness + Tokuyoshi-Kaplanyan Specular AA",
        """
float camDistM = length(WPos - CamPos) * 0.01;
float farFade = smoothstep(28.0, 68.0, camDistM);
float baseR = clamp(lerp(0.76, max(RMin, Orm.g * 0.85), saturate(VColA * 0.7 + 0.3)), RMin, 0.86);
float3 dndx = ddx(Nrm);
float3 dndy = ddy(Nrm);
float varN = min(dot(dndx, dndx) + dot(dndy, dndy), 0.25);
float rAA = sqrt(saturate(baseR * baseR + varN * 0.65));
return clamp(lerp(rAA, max(rAA, 0.78), farFade), RMin, 0.90);
""",
        1, Orm=(s_orm, "RGB"), RMin=p_rough_min, VColA=(vcol, "A"), Nrm=(s_norm, "RGB"), WPos=wpos, CamPos=cpos,
    )

    leaf_spec = custom(
        mat, -460, 560, "Distance-Damped Waxy Leaf Cuticle Specular",
        """
float camDistM = length(WPos - CamPos) * 0.01;
float farFade = smoothstep(28.0, 68.0, camDistM);
return lerp(Spec * lerp(0.65, 1.0, saturate(VColA)), 0.14, farFade);
""",
        1, Spec=p_spec, VColA=(vcol, "A"), WPos=wpos, CamPos=cpos,
    )

    # Wave 2 HeavyRain Frosty Glare Fix:
    # - Zero artificial pale-grey grazing_sheen wash (was causing silvery frost at grazing angles)
    # - Rich wet porosity darkening (albedo_dark=0.52, sat_boost=1.22) -> deep damp forest green
    # - Wet roughness floor 0.46 (wet_rough_scale=0.80, far_min_rough=0.82) + wet specular damped
    #   down to 0.10 (instead of max(DryS, 0.22)) so overcast rain skies never glare silvery-white!
    # - SubsurfaceColor driven by wet_leaf["base"] with wet damping -> 100% bit-identical when dry!
    wet_leaf = apply_trackside_wetness(
        mat, WEATHER_MPC, leaf_col, leaf_rough, dry_spec=None, dry_norm=None,
        albedo_dark=0.52, sat_boost=1.22, wet_min_rough=0.46, wet_rough_scale=0.80,
        wet_spec=0.10, grazing_sheen=0.0, vertical_drips=False,
        far_min_rough=0.82, far_start_cm=3000.0, far_end_cm=6500.0,
        connect_outputs=False,
    )
    assert EDIT.connect_material_property(wet_leaf["base"], "", u.MaterialProperty.MP_BASE_COLOR)
    assert EDIT.connect_material_property(wet_leaf["rough"], "", u.MaterialProperty.MP_ROUGHNESS)

    mpc_wet = node(mat, "CollectionParameter", -1080, 1440, collection=WEATHER_MPC, parameter_name="GlobalWetness")
    mpc_show = node(mat, "CollectionParameter", -1080, 1560, collection=WEATHER_MPC, parameter_name="ShowroomMask")

    wet_leaf_spec = custom(
        mat, -140, 560, "Wet-Tempered Foliage Specular (Eliminates Overcast HeavyRain Sky Glare)",
        """
float effWet = saturate(Wet) * saturate(Show);
if (effWet <= 1e-4) return DrySpec;
float camDistM = length(WPos - CamPos) * 0.01;
float farFade = smoothstep(25.0, 65.0, camDistM);
float wetTarget = lerp(0.10, 0.07, farFade);
return lerp(DrySpec, min(DrySpec, wetTarget), effWet);
""",
        1, DrySpec=leaf_spec, Wet=mpc_wet, Show=mpc_show, WPos=wpos, CamPos=cpos,
    )
    assert EDIT.connect_material_property(wet_leaf_spec, "", u.MaterialProperty.MP_SPECULAR)

    sub_col = custom(
        mat, -140, 180, "Tip-Weighted Volumetric Foliage Subsurface Transmission (Wet-Aware)",
        """
float effWet = saturate(Wet) * saturate(Show);
float tipW = lerp(0.32, 1.18, saturate(VColA * 0.65 + VCol.r * 0.35));
float wetSssDamp = lerp(1.0, 0.46, effWet);
return (Col * (SssScale * wetSssDamp) * tipW + float3(0.008, 0.013, 0.003) * wetSssDamp) * float3(0.92, 1.02, 0.38);
""",
        3, Col=wet_leaf["base"], SssScale=p_sss, VCol=(vcol, "RGB"), VColA=(vcol, "A"), Wet=mpc_wet, Show=mpc_show,
    )
    assert EDIT.connect_material_property(sub_col, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)
    assert EDIT.connect_material_property(s_norm, "RGB", u.MaterialProperty.MP_NORMAL)
    assert EDIT.connect_material_property(node(mat, "Constant", -460, 720, r=0.0), "", u.MaterialProperty.MP_METALLIC)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log("Saved M_HybridFoliageLeaf")
    return mat


m_bark = build_bark_master()
m_core = build_core_master()
m_leaf = build_leaf_master()


# ==============================================================================
# 5. Calibrated Lombardy Parkland Material Instances (0 extra leaf textures!)
#    - HybridOak & HybridBeech: Hero Core (recessed) + FarGrove (Dusk backlit SSS!) + Leaf
#    - HybridPoplar: Silvery-olive Italian Lombardy Poplar reusing HybridBeech PBR maps
#    - HybridUnderstory: Grounded European woodland-edge sapling reusing HybridBeech PBR maps
# ==============================================================================
SPECIES_CFG = {
    "HybridOak": dict(
        tex_sp="HybridOak",
        bark_tint=(0.50, 0.46, 0.40, 1.0),
        leaf_tint=(0.58, 0.68, 0.40, 1.0),
        core_tint=(0.58, 0.68, 0.40, 1.0),
        far_tint=(0.58, 0.68, 0.40, 1.0),
        cool=(0.76, 0.90, 0.78, 1.0),
        warm=(1.06, 0.96, 0.70, 1.0),
        desat=0.14,
        alpha_boost=0.58,
        sss=0.90,
        cuticle_r=0.46,
        make_far=True,
    ),
    "HybridBeech": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.58, 0.55, 0.50, 1.0),
        leaf_tint=(0.66, 0.74, 0.46, 1.0),
        core_tint=(0.66, 0.74, 0.46, 1.0),
        far_tint=(0.64, 0.72, 0.44, 1.0),
        cool=(0.78, 0.92, 0.76, 1.0),
        warm=(1.10, 0.98, 0.68, 1.0),
        desat=0.14,
        alpha_boost=0.55,
        sss=0.94,
        cuticle_r=0.44,
        make_far=True,
    ),
    "HybridPoplar": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.60, 0.58, 0.54, 1.0),
        leaf_tint=(0.60, 0.72, 0.46, 1.0),  # Muted silvery-olive Italian Lombardy Poplar
        core_tint=(0.60, 0.72, 0.46, 1.0),
        far_tint=(0.66, 0.76, 0.50, 1.0),
        cool=(0.78, 0.92, 0.84, 1.0),
        warm=(1.02, 0.98, 0.72, 1.0),
        desat=0.18,
        alpha_boost=0.52,
        sss=0.92,
        cuticle_r=0.46,
        make_far=False,
    ),
    "HybridUnderstory": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.48, 0.45, 0.40, 1.0),
        leaf_tint=(0.55, 0.65, 0.39, 1.0),  # Muted woodland-floor olive/sage harmonizing with Oak/Beech
        core_tint=(0.55, 0.65, 0.39, 1.0),
        far_tint=(0.55, 0.65, 0.39, 1.0),
        cool=(0.76, 0.88, 0.76, 1.0),
        warm=(1.00, 0.94, 0.68, 1.0),
        desat=0.18,
        alpha_boost=0.54,
        sss=0.86,
        cuticle_r=0.48,
        make_far=False,
    ),
    # Wave 2 New Species: Silver Birch (Silverstone + Spa), Norway Spruce (Silverstone + Spa),
    # Scots Pine (Spa + Suzuka), Japanese Sugi Cedar (Suzuka)
    "HybridBirch": dict(
        tex_sp="HybridBirch",
        bark_tint=(0.74, 0.72, 0.68, 1.0),  # Crisp silvery-white birch bark with dark base collar
        leaf_tint=(0.46, 0.56, 0.35, 1.0),  # Realistic desaturated European birch (zero pastel mint!)
        core_tint=(0.46, 0.56, 0.35, 1.0),
        far_tint=(0.46, 0.56, 0.35, 1.0),
        cool=(0.74, 0.88, 0.76, 1.0),
        warm=(0.98, 0.92, 0.66, 1.0),
        desat=0.26,
        alpha_boost=0.68,
        sss=0.80,
        cuticle_r=0.48,
        make_far=False,
    ),
    "HybridSpruce": dict(
        tex_sp="HybridSpruce",
        bark_tint=(0.50, 0.44, 0.38, 1.0),
        leaf_tint=(0.34, 0.46, 0.30, 1.0),  # Deep Ardennes / UK Norway Spruce needle green
        core_tint=(0.34, 0.46, 0.30, 1.0),
        far_tint=(0.35, 0.47, 0.31, 1.0),
        cool=(0.68, 0.84, 0.76, 1.0),
        warm=(0.88, 0.90, 0.68, 1.0),
        desat=0.26,
        alpha_boost=0.88,
        sss=0.72,
        far_sss=0.62,
        cuticle_r=0.52,
        make_far=True,
    ),
    "HybridPine": dict(
        tex_sp="HybridPine",
        bark_tint=(0.58, 0.46, 0.36, 1.0),  # Warm reddish-brown Scots Pine upper bark
        leaf_tint=(0.36, 0.47, 0.31, 1.0),  # Rich European Scots Pine needle green
        core_tint=(0.36, 0.47, 0.31, 1.0),
        far_tint=(0.37, 0.48, 0.32, 1.0),
        cool=(0.70, 0.84, 0.76, 1.0),
        warm=(0.90, 0.90, 0.68, 1.0),
        desat=0.26,
        alpha_boost=0.95,
        sss=0.76,
        far_sss=0.64,
        cuticle_r=0.52,
        make_far=True,
    ),
    "HybridSugi": dict(
        tex_sp="HybridSugi",
        bark_tint=(0.48, 0.42, 0.36, 1.0),  # Dark reddish-grey Cryptomeria japonica cedar bark
        leaf_tint=(0.33, 0.44, 0.28, 1.0),  # Deep Mie Prefecture Japanese Sugi Cedar green
        core_tint=(0.33, 0.44, 0.28, 1.0),
        far_tint=(0.34, 0.45, 0.29, 1.0),
        cool=(0.68, 0.82, 0.72, 1.0),
        warm=(0.88, 0.88, 0.66, 1.0),
        desat=0.26,
        alpha_boost=0.90,
        sss=0.74,
        far_sss=0.64,
        cuticle_r=0.52,
        make_far=True,
    ),
    # Circuit-Specific Biome MIC Overrides (ZERO extra textures!)
    # 1. Silverstone GP: Cooler, slightly desaturated Northamptonshire UK parkland broadleafs & understory
    "Silverstone_HybridOak": dict(
        tex_sp="HybridOak",
        bark_tint=(0.48, 0.45, 0.40, 1.0),
        leaf_tint=(0.48, 0.59, 0.36, 1.0),
        core_tint=(0.48, 0.59, 0.36, 1.0),
        far_tint=(0.49, 0.60, 0.37, 1.0),
        cool=(0.74, 0.88, 0.78, 1.0),
        warm=(0.96, 0.92, 0.70, 1.0),
        desat=0.24,
        alpha_boost=0.58,
        sss=0.84,
        far_sss=0.72,
        cuticle_r=0.48,
        make_far=True,
    ),
    "Silverstone_HybridBeech": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.54, 0.52, 0.48, 1.0),
        leaf_tint=(0.54, 0.64, 0.40, 1.0),
        core_tint=(0.54, 0.64, 0.40, 1.0),
        far_tint=(0.54, 0.64, 0.40, 1.0),
        cool=(0.74, 0.88, 0.78, 1.0),
        warm=(0.98, 0.92, 0.68, 1.0),
        desat=0.24,
        alpha_boost=0.55,
        sss=0.86,
        far_sss=0.72,
        cuticle_r=0.46,
        make_far=True,
    ),
    "Silverstone_HybridUnderstory": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.46, 0.44, 0.40, 1.0),
        leaf_tint=(0.46, 0.56, 0.35, 1.0),
        core_tint=(0.46, 0.56, 0.35, 1.0),
        far_tint=(0.46, 0.56, 0.35, 1.0),
        cool=(0.74, 0.86, 0.76, 1.0),
        warm=(0.94, 0.90, 0.68, 1.0),
        desat=0.26,
        alpha_boost=0.54,
        sss=0.82,
        cuticle_r=0.50,
        make_far=False,
    ),
    # 2. Spa-Francorchamps: Cool dark Ardennes woodland understory
    "Spa_HybridUnderstory": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.44, 0.42, 0.38, 1.0),
        leaf_tint=(0.38, 0.48, 0.32, 1.0),
        core_tint=(0.38, 0.48, 0.32, 1.0),
        far_tint=(0.38, 0.48, 0.32, 1.0),
        cool=(0.70, 0.84, 0.76, 1.0),
        warm=(0.90, 0.88, 0.66, 1.0),
        desat=0.28,
        alpha_boost=0.56,
        sss=0.76,
        cuticle_r=0.50,
        make_far=False,
    ),
    # 3. Suzuka Circuit: Warm Mie Autumn Momiji Maples + autumn birch & understory (0 extra broadleaf textures!)
    "Suzuka_Momiji": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.50, 0.46, 0.42, 1.0),
        leaf_tint=(0.86, 0.44, 0.22, 1.0),  # Rich burnt crimson / russet Mie autumn Momiji
        core_tint=(0.84, 0.42, 0.21, 1.0),
        far_tint=(0.82, 0.42, 0.21, 1.0),
        cool=(0.80, 0.62, 0.30, 1.0),       # Golden-ochre autumn variation
        warm=(1.12, 0.38, 0.16, 1.0),       # Deep Japanese Momiji maple crimson
        desat=0.22,
        alpha_boost=0.58,
        sss=0.96,
        far_sss=0.78,
        cuticle_r=0.46,
        make_far=True,
    ),
    "Suzuka_HybridBirch": dict(
        tex_sp="HybridBirch",
        bark_tint=(0.72, 0.70, 0.66, 1.0),
        leaf_tint=(0.62, 0.60, 0.32, 1.0),  # Warm Japanese autumn golden-olive birch
        core_tint=(0.62, 0.60, 0.32, 1.0),
        far_tint=(0.62, 0.60, 0.32, 1.0),
        cool=(0.76, 0.84, 0.62, 1.0),
        warm=(1.06, 0.82, 0.34, 1.0),
        desat=0.24,
        alpha_boost=0.68,
        sss=0.84,
        cuticle_r=0.48,
        make_far=False,
    ),
    "Suzuka_HybridUnderstory": dict(
        tex_sp="HybridBeech",
        bark_tint=(0.48, 0.44, 0.38, 1.0),
        leaf_tint=(0.60, 0.54, 0.34, 1.0),  # Warm Mie autumn woodland edge scrub
        core_tint=(0.60, 0.54, 0.34, 1.0),
        far_tint=(0.60, 0.54, 0.34, 1.0),
        cool=(0.68, 0.78, 0.56, 1.0),
        warm=(1.04, 0.56, 0.28, 1.0),
        desat=0.24,
        alpha_boost=0.56,
        sss=0.84,
        cuticle_r=0.48,
        make_far=False,
    ),
}

species_mats: dict[str, dict[str, u.MaterialInstanceConstant]] = {}
for sp, cfg in SPECIES_CFG.items():
    tsp = cfg["tex_sp"]

    mi_b = open_mi(f"MI_{sp}_Bark", m_bark)
    EDIT.set_material_instance_texture_parameter_value(mi_b, "BaseColor", textures[f"T_{tsp}_Bark_Base"])
    EDIT.set_material_instance_texture_parameter_value(mi_b, "Normal", textures[f"T_{tsp}_Bark_Normal"])
    EDIT.set_material_instance_texture_parameter_value(mi_b, "ORM", textures[f"T_{tsp}_Bark_ORM"])
    EDIT.set_material_instance_vector_parameter_value(mi_b, "Tint", u.LinearColor(*cfg["bark_tint"]))
    EDIT.update_material_instance(mi_b)
    assert ASSETS.save_loaded_asset(mi_b, False)

    mi_c = open_mi(f"MI_{sp}_Core", m_core)
    EDIT.set_material_instance_texture_parameter_value(mi_c, "BaseColor", textures[f"T_{tsp}_Core_Base"])
    EDIT.set_material_instance_texture_parameter_value(mi_c, "Normal", textures[f"T_{tsp}_Core_Normal"])
    EDIT.set_material_instance_texture_parameter_value(mi_c, "ORM", textures[f"T_{tsp}_Core_ORM"])
    EDIT.set_material_instance_vector_parameter_value(mi_c, "Tint", u.LinearColor(*cfg["core_tint"]))
    EDIT.set_material_instance_vector_parameter_value(mi_c, "CoolLeafTint", u.LinearColor(*cfg["cool"]))
    EDIT.set_material_instance_vector_parameter_value(mi_c, "WarmLeafTint", u.LinearColor(*cfg["warm"]))
    EDIT.set_material_instance_scalar_parameter_value(mi_c, "DesatAmount", cfg["desat"])
    EDIT.set_material_instance_scalar_parameter_value(mi_c, "CavityMin", 0.40)
    EDIT.set_material_instance_scalar_parameter_value(mi_c, "SssScale", 0.28)
    EDIT.set_material_instance_scalar_parameter_value(mi_c, "DuskBacklitBoost", 0.0)
    EDIT.set_material_instance_scalar_parameter_value(mi_c, "DuskAlbedoLift", 0.0)
    EDIT.update_material_instance(mi_c)
    assert ASSETS.save_loaded_asset(mi_c, False)

    mi_fg = mi_c
    if cfg["make_far"]:
        mi_fg = open_mi(f"MI_{sp}_FarGrove", m_core)
        EDIT.set_material_instance_texture_parameter_value(mi_fg, "BaseColor", textures[f"T_{tsp}_Core_Base"])
        EDIT.set_material_instance_texture_parameter_value(mi_fg, "Normal", textures[f"T_{tsp}_Core_Normal"])
        EDIT.set_material_instance_texture_parameter_value(mi_fg, "ORM", textures[f"T_{tsp}_Core_ORM"])
        EDIT.set_material_instance_vector_parameter_value(mi_fg, "Tint", u.LinearColor(*cfg["far_tint"]))
        EDIT.set_material_instance_vector_parameter_value(mi_fg, "CoolLeafTint", u.LinearColor(*cfg["cool"]))
        EDIT.set_material_instance_vector_parameter_value(mi_fg, "WarmLeafTint", u.LinearColor(*cfg["warm"]))
        EDIT.set_material_instance_scalar_parameter_value(mi_fg, "DesatAmount", cfg["desat"])
        EDIT.set_material_instance_scalar_parameter_value(mi_fg, "CavityMin", 0.38)
        EDIT.set_material_instance_scalar_parameter_value(mi_fg, "SssScale", cfg.get("far_sss", 0.76))
        EDIT.set_material_instance_scalar_parameter_value(mi_fg, "DuskBacklitBoost", 0.36)
        EDIT.set_material_instance_scalar_parameter_value(mi_fg, "DuskAlbedoLift", 0.10)
        EDIT.update_material_instance(mi_fg)
        assert ASSETS.save_loaded_asset(mi_fg, False)

    mi_l = open_mi(f"MI_{sp}_Leaf", m_leaf)
    EDIT.set_material_instance_texture_parameter_value(mi_l, "BaseColor", textures[f"T_{tsp}_Leaf_Base"])
    EDIT.set_material_instance_texture_parameter_value(mi_l, "Normal", textures[f"T_{tsp}_Leaf_Normal"])
    EDIT.set_material_instance_texture_parameter_value(mi_l, "ORM", textures[f"T_{tsp}_Leaf_ORM"])
    EDIT.set_material_instance_vector_parameter_value(mi_l, "Tint", u.LinearColor(*cfg["leaf_tint"]))
    EDIT.set_material_instance_vector_parameter_value(mi_l, "CoolLeafTint", u.LinearColor(*cfg["cool"]))
    EDIT.set_material_instance_vector_parameter_value(mi_l, "WarmLeafTint", u.LinearColor(*cfg["warm"]))
    EDIT.set_material_instance_scalar_parameter_value(mi_l, "DesatAmount", cfg["desat"])
    EDIT.set_material_instance_scalar_parameter_value(mi_l, "AlphaBoost", cfg["alpha_boost"])
    EDIT.set_material_instance_scalar_parameter_value(mi_l, "SssScale", cfg["sss"])
    EDIT.set_material_instance_scalar_parameter_value(mi_l, "CuticleRoughMin", cfg["cuticle_r"])
    EDIT.update_material_instance(mi_l)
    assert ASSETS.save_loaded_asset(mi_l, False)

    species_mats[sp] = {"Bark": mi_b, "Core": mi_c, "FarGrove": mi_fg, "Leaves": mi_l}
    u.log(f"Created/updated material instances for {sp} (far={cfg['make_far']})")


# ==============================================================================
# 6. Import All Hybrid Hero Trees, Poplar, Edge Sapling, Far Groves & Skyline Ribbon
# ==============================================================================
for entry in manifest["meshes"]:
    name = entry["name"]
    kind = entry["kind"]
    sp = entry["species"]
    fbx = SRC / f"{name}.fbx"
    assert fbx.exists(), f"Missing {fbx}"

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
    data.vertex_color_import_option = u.VertexColorImportOption.REPLACE

    task = u.AssetImportTask()
    task.filename = str(fbx.resolve())
    task.destination_path = FOLDER
    task.destination_name = name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    TOOLS.import_asset_tasks([task])

    mesh = ASSETS.load_asset(f"{FOLDER}/{name}")
    assert mesh, f"Failed to import {name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name")).lower()
        if "bark" in sname:
            mesh.set_material(idx, species_mats[sp]["Bark"])
        elif "core" in sname:
            mat_key = "FarGrove" if kind in ("grove", "skyline") else "Core"
            mesh.set_material(idx, species_mats[sp][mat_key])
        else:
            mesh.set_material(idx, species_mats[sp]["Leaves"])

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = 1.5
    if kind in ("hero", "sapling"):
        try:
            ns.shape_preservation = u.NaniteShapePreservation.PRESERVE_AREA
        except Exception:
            try:
                ns.preserve_area = True
            except Exception:
                pass
    mesh.set_editor_property("nanite_settings", ns)
    assert mesh.get_editor_property("nanite_settings").enabled
    assert ASSETS.save_loaded_asset(mesh, False)
    bb = mesh.get_bounding_box()
    u.log(
        f"Imported {kind} {FOLDER}/{name} (slots={len(slots)}) "
        f"X=[{bb.min.x:.0f}..{bb.max.x:.0f}] Y=[{bb.min.y:.0f}..{bb.max.y:.0f}] Z=[{bb.min.z:.0f}..{bb.max.z:.0f}] cm"
    )

u.log("Contender C Wave 1 Hybrid Nanite Foliage assets imported cleanly.")
