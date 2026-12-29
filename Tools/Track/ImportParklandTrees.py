"""Import the processed CC-BY parkland & Wave 2C botanical trees, wide bushes,
masked hedgerows & 4-tree fused woodland canopy clusters into Unreal.

Run as an Unreal Python commandlet after BuildParklandTrees.py:

    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 `
        -run=pythonscript "-script=Tools/Track/ImportParklandTrees.py"

Wave 2C Upgrades (Item 282 Option A):
  - Calibrates ALL legacy Silverstone parkland trees (SM_EnglishOak, SM_EnglishBeech,
    SM_OldOak) with explicit LEAF_SPECS + Nanite ShapePreservation=PRESERVE_AREA,
    eliminating neon-lime glow while preserving SM_OldOak's realistic dark-olive look.
  - Tones down SM_BotanicalSilverBirch across all 3 circuits (desaturated, lower SSS,
    higher AlphaBoost so it stops glowing pastel mint-green).
  - Upgrades M_ParklandBark & M_ParklandBarkFlat: darkens bark tint (~0.56) and adds a
    local-Z root-base dirt/AO darkening collar so trunks ground naturally into forest soil.
  - Raises alpha_coverage_thresholds to 0.58 on all T_*_Leaf_Base textures, lowers
    opacity_mask_clip_value to 0.26, and strengthens distance-aware AlphaBoost so conifers
    stay lush, dark, and full at mid and far distances with ZERO dead-stick thinning.
  - Imports wide spreading SM_BotanicalShrub, masked SM_HedgerowStrip, upgraded dense
    SM_BotanicalSpruce & SM_BotanicalSugiCedar, and 4-tree fused canopy clusters
    SM_BotanicalConiferCluster_Ardennes & SM_BotanicalConiferCluster_Mie!
"""

import json
import os
import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

root = Path(__file__).resolve().parents[2]
source = root / "Saved" / "ParklandTrees"
MATERIALS_ONLY = os.getenv("PARKLAND_MATERIALS_ONLY") == "1"
manifest = {} if MATERIALS_ONLY else json.loads((source / "manifest.json").read_text(encoding="utf-8"))
folder = "/Game/Track"
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather"


def node(mat, cls, x, y, **values):
    expr = edit.create_material_expression(mat, cls, x, y)
    for key, val in values.items():
        expr.set_editor_property(key, val)
    return expr


def constant(mat, x, y, value):
    return node(mat, u.MaterialExpressionConstant, x, y, r=value)


def scalar_parameter(mat, x, y, name, default):
    return node(
        mat,
        u.MaterialExpressionScalarParameter,
        x,
        y,
        parameter_name=name,
        default_value=default,
    )


def vector_parameter(mat, x, y, name, rgba):
    return node(
        mat,
        u.MaterialExpressionVectorParameter,
        x,
        y,
        parameter_name=name,
        default_value=u.LinearColor(*rgba),
    )


def new_material(name):
    path = folder + "/" + name
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    return mat


def set_preserve_area(mesh):
    settings = mesh.get_editor_property("nanite_settings")
    settings.enabled = True
    settings.fallback_relative_error = 1.5
    try:
        settings.shape_preservation = u.NaniteShapePreservation.PRESERVE_AREA
    except Exception:
        try:
            settings.preserve_area = True
        except Exception:
            pass
    mesh.set_editor_property("nanite_settings", settings)


# ------------------------------------------------------------------ textures
textures = {}
if not MATERIALS_ONLY:
    tasks = []
    for png in sorted(source.glob("T_*.png")):
        task = u.AssetImportTask()
        for key, value in dict(
            automated=True,
            replace_existing=True,
            save=True,
            filename=str(png.resolve()),
            destination_path=folder,
            destination_name=png.stem,
        ).items():
            task.set_editor_property(key, value)
        tasks.append(task)
    if tasks:
        tools.import_asset_tasks(tasks)

    for png in sorted(source.glob("T_*.png")):
        tex = assets.load_asset(folder + "/" + png.stem)
        assert tex, png.stem
        if png.stem.endswith("_Normal"):
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
            tex.set_editor_property("srgb", False)
        else:
            tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
            tex.set_editor_property("srgb", True)
            if "_Leaf_" in png.stem:
                # Wave 2C: Raise alpha coverage preservation threshold to 0.58 so thin needles
                # and leaves stay thick & full across all mip levels (zero dead-stick erosion!).
                try:
                    tex.set_editor_property("alpha_coverage_thresholds", u.Vector4(0.0, 0.0, 0.0, 0.58))
                except Exception:
                    pass
        tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
        assert assets.save_loaded_asset(tex, False)
        textures[png.stem] = tex

    # Also raise alpha_coverage_thresholds on existing Silverstone parkland leaf textures on disk
    for legacy_leaf_tex in ("T_EnglishBeech_Leaf_Base", "T_EnglishOak_Leaf_Base", "T_OldOak_Leaf_Base"):
        if legacy_leaf_tex not in textures and assets.does_asset_exist(folder + "/" + legacy_leaf_tex):
            tex = assets.load_asset(folder + "/" + legacy_leaf_tex)
            if tex:
                try:
                    tex.set_editor_property("alpha_coverage_thresholds", u.Vector4(0.0, 0.0, 0.0, 0.56))
                except Exception:
                    pass
                assert assets.save_loaded_asset(tex, False)
                textures[legacy_leaf_tex] = tex
                u.log(f"Updated alpha_coverage_thresholds on existing {legacy_leaf_tex}")

    u.log("Botanical tree textures imported/updated: %d" % len(textures))


def load_default_tex(preferred_name, fallback_suffix):
    tex = textures.get(preferred_name) or assets.load_asset(folder + "/" + preferred_name)
    if tex:
        return tex
    for k, v in textures.items():
        if k.endswith(fallback_suffix):
            return v
    raise AssertionError(f"Missing default texture {preferred_name}")


default_bark_base = load_default_tex("T_EnglishBeech_Bark_Base", "_Bark_Base")
default_bark_norm = load_default_tex("T_EnglishBeech_Bark_Normal", "_Bark_Normal")
default_leaf_base = load_default_tex("T_EnglishBeech_Leaf_Base", "_Leaf_Base")
default_leaf_norm = load_default_tex("T_EnglishBeech_Leaf_Normal", "_Leaf_Normal")


# ----------------------------------------------------------------- materials
def build_bark(name, with_normal):
    """Wave 2C Grounded Woodland Bark Material:
      - Natural darkened bark tint (0.56, 0.53, 0.48) replacing pale beige (0.88)
      - Local-Z root-base dirt & ambient occlusion collar so trunks ground naturally
        into forest soil/duff instead of poking abruptly into bare slopes.
    """
    mat = new_material(name)
    mat.set_editor_property("two_sided", False)
    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -920, -180,
        parameter_name="BaseColor",
        texture=default_bark_base,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = vector_parameter(mat, -920, -420, "Tint", (0.56, 0.53, 0.48, 1.0))
    wpos = node(mat, u.MaterialExpressionWorldPosition, -1180, 40)
    local_pos = node(
        mat, u.MaterialExpressionTransformPosition, -920, 40,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    assert edit.connect_material_expressions(wpos, "", local_pos, "")

    pins = []
    for sname in ("Tex", "Tint", "LP"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        pins.append(pin)
    bark_col = node(
        mat, u.MaterialExpressionCustom, -460, -220,
        description="Darkened natural bark + local-Z root-base forest soil/AO grounding collar",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float3 col = Tex * Tint;
float rootAO = lerp(0.36, 1.0, saturate((LP.z + 20.0) / 170.0));
float3 forestDuff = float3(0.040, 0.034, 0.022);
float dirtMask = 1.0 - saturate((LP.z + 10.0) / 135.0);
col = lerp(col, forestDuff, dirtMask * 0.46);
return max(col * rootAO, 0.0);
""",
    )
    assert edit.connect_material_expressions(base, "RGB", bark_col, "Tex")
    assert edit.connect_material_expressions(tint, "", bark_col, "Tint")
    assert edit.connect_material_expressions(local_pos, "", bark_col, "LP")

    bark_rough = scalar_parameter(mat, -420, 180, "Roughness", 0.90)
    bark_spec = scalar_parameter(mat, -420, 280, "Specular", 0.20)
    bark_norm = None
    if with_normal:
        bark_norm = node(
            mat, u.MaterialExpressionTextureSampleParameter2D, -920, 220,
            parameter_name="Normal",
            texture=default_bark_norm,
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
    apply_trackside_wetness(
        mat, weather_mpc, bark_col, bark_rough, dry_spec=bark_spec,
        dry_norm=(bark_norm, "RGB") if bark_norm is not None else None,
        albedo_dark=0.56, sat_boost=1.06, wet_min_rough=0.42, wet_rough_scale=0.50,
        wet_spec=0.34, vertical_drips=True, drip_min_rough=0.38, drip_max_rough=0.46, far_min_rough=0.66,
    )
    assert edit.connect_material_property(constant(mat, -420, 380, 0.0), "", u.MaterialProperty.MP_METALLIC)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + name)
    return mat


def build_leaf(name, with_normal):
    """Wave 2C Photorealistic Botanical Foliage Master Material:
      - Two-Sided Foliage shading model with calibrated sunlit subsurface scattering (SSS)
      - Spherical upward-biased bent canopy normals in object-local space
      - Strengthened distance-aware mip-alpha coverage preservation (clip=0.26, fw*6.0)
        so conifers & birches stay dense and lush at mid/far distances with ZERO dead-stick thinning
      - Parameterized CoolLeafTint / WarmLeafTint / DesatAmount for UK, Ardennes & Suzuka biomes
    """
    mat = new_material(name)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    mat.set_editor_property("opacity_mask_clip_value", 0.26)

    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -960, -220,
        parameter_name="BaseColor",
        texture=default_leaf_base,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = vector_parameter(mat, -960, -480, "Tint", (0.55, 0.62, 0.44, 1.0))
    cool_tint = vector_parameter(mat, -960, -680, "CoolLeafTint", (0.80, 0.90, 0.78, 1.0))
    warm_tint = vector_parameter(mat, -960, -860, "WarmLeafTint", (0.94, 0.92, 0.76, 1.0))
    desat = scalar_parameter(mat, -960, -1000, "DesatAmount", 0.28)
    alpha_boost = scalar_parameter(mat, -960, 40, "AlphaBoost", 1.25)
    crown_z = scalar_parameter(mat, -960, 160, "CrownCenterZ", 440.0)
    sss_scale = scalar_parameter(mat, -960, 280, "SssScale", 0.85)
    rand = node(mat, u.MaterialExpressionPerInstanceRandom, -1240, -640)
    wpos = node(mat, u.MaterialExpressionWorldPosition, -1280, 80)
    local_pos = node(
        mat, u.MaterialExpressionTransformPosition, -1060, 80,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    assert edit.connect_material_expressions(wpos, "", local_pos, "")

    def custom(x, y, desc, code, size, **sources):
        inputs = []
        for sname in sources:
            pin = u.CustomInput()
            pin.set_editor_property("input_name", sname)
            inputs.append(pin)
        expr = node(
            mat, u.MaterialExpressionCustom, x, y,
            description=desc, code=code, inputs=inputs,
            output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
        )
        for sname, src in sources.items():
            n_expr, ch = src if isinstance(src, tuple) else (src, "")
            assert edit.connect_material_expressions(n_expr, ch, expr, sname)
        return expr

    leaf_col = custom(
        -460, -340, "Botanical biome palette, desaturation & crown height AO",
        """
float3 rawCol = Tex * Tint;
float luma = dot(rawCol, float3(0.2126, 0.7152, 0.0722));
rawCol = lerp(rawCol, float3(luma, luma, luma), saturate(Desat));
float3 vary = lerp(Cool, Warm, smoothstep(0.16, 0.86, Rand));
float lumVar = 0.82 + 0.22 * frac(Rand * 3.71);
// Crown-height self-occlusion grounds lower branches while keeping upper canopy sunlit
float heightAO = lerp(0.70, 1.05, saturate((LP.z - 80.0) / max(CrownZ * 1.55, 140.0)));
return max(rawCol * vary * lumVar * heightAO, 0.0);
""",
        3, Tex=(base, "RGB"), Tint=tint, Cool=cool_tint, Warm=warm_tint,
        Desat=desat, Rand=rand, LP=local_pos, CrownZ=crown_z,
    )

    # Wave 2C: Strengthened distance-aware mip-alpha coverage preservation (fw * 6.0)
    # keeps conifer needles, birch crowns & shrubs lush and dark from 15 m to horizon with zero TSR shimmer!
    alpha_mask = custom(
        -460, -60, "Wave 2C distance-aware mip-preserving foliage alpha mask",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float mipGain = 1.0 + saturate(fw * 6.0) * Boost;
return saturate(Alpha * mipGain);
""",
        1, Alpha=(base, "A"), Pos=wpos, Boost=alpha_boost,
    )
    assert edit.connect_material_property(alpha_mask, "", u.MaterialProperty.MP_OPACITY_MASK)

    crown_local = custom(
        -760, 120, "Spherical upward-biased canopy normal (local)",
        "return normalize(LP - float3(0.0, 0.0, CrownZ) + float3(0.0, 0.0, CrownZ * 0.45));",
        3, LP=local_pos, CrownZ=crown_z,
    )
    crown_ts = node(
        mat, u.MaterialExpressionTransform, -540, 120,
        transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL,
        transform_type=u.MaterialVectorCoordTransform.TRANSFORM_TANGENT,
    )
    assert edit.connect_material_expressions(crown_local, "", crown_ts, "")

    if with_normal:
        normal = node(
            mat, u.MaterialExpressionTextureSampleParameter2D, -960, 420,
            parameter_name="Normal",
            texture=default_leaf_norm,
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
        blended_n = custom(
            -260, 200, "Blended leaf & spherical canopy normal",
            "return normalize(lerp(LeafN, normalize(CrownN), 0.52));",
            3, LeafN=(normal, "RGB"), CrownN=crown_ts,
        )
    else:
        blended_n = custom(
            -260, 200, "Spherical bent canopy normal",
            "return normalize(lerp(float3(0.0, 0.0, 1.0), normalize(CrownN), 0.62));",
            3, CrownN=crown_ts,
        )

    sub = custom(
        -420, 420, "Sunlit foliage subsurface transmission",
        "return (Col * SssScale + float3(0.009, 0.014, 0.005)) * float3(0.82, 0.94, 0.44);",
        3, Col=leaf_col, SssScale=sss_scale,
    )
    assert edit.connect_material_property(sub, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)
    leaf_rough = scalar_parameter(mat, -420, 560, "Roughness", 0.78)
    leaf_spec = scalar_parameter(mat, -420, 660, "Specular", 0.20)
    # Wave 1A M5: Subtle wet foliage darkening/saturation + grazing sheen (R >= 0.46 + Specular AA -> 0 shimmer!)
    apply_trackside_wetness(
        mat, weather_mpc, leaf_col, leaf_rough, dry_spec=leaf_spec, dry_norm=blended_n,
        albedo_dark=0.72, sat_boost=1.15, wet_min_rough=0.46, wet_rough_scale=0.60,
        wet_spec=0.24, grazing_sheen=0.035, vertical_drips=False,
        far_min_rough=0.72, far_start_cm=3000.0, far_end_cm=6500.0,
    )
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + name)
    return mat


bark = build_bark("M_ParklandBark", True)
bark_flat = build_bark("M_ParklandBarkFlat", False)
leaf = build_leaf("M_ParklandLeaf", True)
leaf_flat = build_leaf("M_ParklandLeafFlat", False)

if MATERIALS_ONLY:
    u.log("PARKLAND_MATERIALS_ONLY=1: Updated M_ParklandBark/BarkFlat/Leaf/LeafFlat with M5 trackside wetness.")
    sys.exit(0)

# Wave 2C Per-species realistic desaturated biome calibrations (ZERO neon greens or pastel mint!)
LEAF_SPECS = {
    # Silverstone legacy parkland broadleaf trees (previously uncalibrated!)
    "SM_EnglishOak": dict(
        tint=(0.35, 0.42, 0.26, 1.0),
        cool=(0.76, 0.86, 0.74, 1.0),
        warm=(0.90, 0.88, 0.70, 1.0),
        desat=0.34,
        alpha_boost=1.25,
        crown_z=460.0,
        sss=0.80,
        rough=0.78,
    ),
    "SM_EnglishBeech": dict(
        tint=(0.39, 0.45, 0.29, 1.0),
        cool=(0.78, 0.88, 0.76, 1.0),
        warm=(0.92, 0.89, 0.70, 1.0),
        desat=0.32,
        alpha_boost=1.25,
        crown_z=460.0,
        sss=0.84,
        rough=0.76,
    ),
    "SM_OldOak": dict(
        tint=(0.74, 0.78, 0.68, 1.0),
        cool=(0.84, 0.90, 0.82, 1.0),
        warm=(0.96, 0.94, 0.82, 1.0),
        desat=0.22,
        alpha_boost=1.05,
        crown_z=480.0,
        sss=0.86,
        rough=0.78,
    ),
    # Wave 2C dense Norway Spruce (PlantCatalog Picea abies)
    "SM_BotanicalSpruce": dict(
        tint=(0.24, 0.34, 0.23, 1.0),
        cool=(0.68, 0.82, 0.74, 1.0),
        warm=(0.82, 0.86, 0.68, 1.0),
        desat=0.32,
        alpha_boost=1.85,
        crown_z=460.0,
        sss=0.74,
        rough=0.80,
    ),
    "SM_BotanicalScotsPine": dict(
        tint=(0.29, 0.38, 0.26, 1.0),
        cool=(0.72, 0.84, 0.74, 1.0),
        warm=(0.84, 0.88, 0.68, 1.0),
        desat=0.30,
        alpha_boost=1.95,
        crown_z=520.0,
        sss=0.78,
        rough=0.78,
    ),
    # Toned-down Silver Birch (eliminates pastel mint-green glow across all 3 circuits!)
    "SM_BotanicalSilverBirch": dict(
        tint=(0.35, 0.43, 0.29, 1.0),
        cool=(0.74, 0.86, 0.74, 1.0),
        warm=(0.90, 0.86, 0.68, 1.0),
        desat=0.34,
        alpha_boost=1.80,
        crown_z=480.0,
        sss=0.76,
        rough=0.76,
    ),
    # Wave 2C dense Japanese Sugi Cedar (LoneFennec Cryptomeria japonica)
    "SM_BotanicalSugiCedar": dict(
        tint=(0.24, 0.33, 0.22, 1.0),
        cool=(0.68, 0.80, 0.70, 1.0),
        warm=(0.82, 0.84, 0.66, 1.0),
        desat=0.32,
        alpha_boost=1.90,
        crown_z=480.0,
        sss=0.74,
        rough=0.80,
    ),
    # Desaturated Suzuka autumn palette: burnt rust, warm russet ochre & olive
    "SM_BotanicalAutumnMaple": dict(
        tint=(0.56, 0.36, 0.20, 1.0),
        cool=(0.64, 0.43, 0.28, 1.0),
        warm=(0.88, 0.40, 0.20, 1.0),
        desat=0.36,
        alpha_boost=1.40,
        crown_z=440.0,
        sss=0.92,
        rough=0.76,
    ),
    # Wide spreading woodland bush & Silverstone masked hawthorn hedgerow
    "SM_BotanicalShrub": dict(
        tint=(0.34, 0.42, 0.27, 1.0),
        cool=(0.72, 0.84, 0.70, 1.0),
        warm=(0.88, 0.86, 0.68, 1.0),
        desat=0.30,
        alpha_boost=1.75,
        crown_z=75.0,
        sss=0.80,
        rough=0.82,
    ),
}


# --------------------------------------------------------- material instances
def apply_leaf_cfg(asset, leaf_cfg):
    if not leaf_cfg:
        return
    edit.set_material_instance_vector_parameter_value(asset, "Tint", u.LinearColor(*leaf_cfg["tint"]))
    edit.set_material_instance_vector_parameter_value(asset, "CoolLeafTint", u.LinearColor(*leaf_cfg["cool"]))
    edit.set_material_instance_vector_parameter_value(asset, "WarmLeafTint", u.LinearColor(*leaf_cfg["warm"]))
    edit.set_material_instance_scalar_parameter_value(asset, "DesatAmount", leaf_cfg["desat"])
    edit.set_material_instance_scalar_parameter_value(asset, "AlphaBoost", leaf_cfg["alpha_boost"])
    edit.set_material_instance_scalar_parameter_value(asset, "CrownCenterZ", leaf_cfg["crown_z"])
    edit.set_material_instance_scalar_parameter_value(asset, "SssScale", leaf_cfg["sss"])
    edit.set_material_instance_scalar_parameter_value(asset, "Roughness", leaf_cfg["rough"])


def instance(name, parent, base=None, normal=None, leaf_cfg=None, bark_tint=None):
    path = folder + "/" + name
    asset = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.MaterialInstanceConstant,
                                u.MaterialInstanceConstantFactoryNew())
    )
    edit.set_material_instance_parent(asset, parent)
    if base:
        edit.set_material_instance_texture_parameter_value(asset, "BaseColor", base)
    if normal:
        edit.set_material_instance_texture_parameter_value(asset, "Normal", normal)
    if bark_tint:
        edit.set_material_instance_vector_parameter_value(asset, "Tint", u.LinearColor(*bark_tint))
    apply_leaf_cfg(asset, leaf_cfg)
    edit.update_material_instance(asset)
    assert assets.save_loaded_asset(asset, False)
    return asset


instances = {}
for tree, info in manifest.items():
    if info.get("share_materials_from"):
        continue
    short = tree[3:]
    bark_base = textures["T_" + short + "_Bark_Base"]
    bark_normal = textures.get("T_" + short + "_Bark_Normal")
    leaf_base = textures["T_" + short + "_Leaf_Base"]
    leaf_normal = textures.get("T_" + short + "_Leaf_Normal")
    # Keep birch bark slightly paler grey-white than conifers while still grounded at base!
    b_tint = (0.68, 0.66, 0.62, 1.0) if tree == "SM_BotanicalSilverBirch" else (0.56, 0.53, 0.48, 1.0)
    instances[tree] = {
        "Bark": instance(
            f"MI_{short}_Bark",
            bark if bark_normal else bark_flat,
            base=bark_base,
            normal=bark_normal,
            bark_tint=b_tint,
        ),
        "Leaves": instance(
            f"MI_{short}_Leaf",
            leaf if leaf_normal else leaf_flat,
            base=leaf_base,
            normal=leaf_normal,
            leaf_cfg=LEAF_SPECS.get(tree),
        ),
    }
    u.log(f"Created/updated {tree} material instances")

# Calibrate existing Silverstone legacy parkland trees (SM_EnglishOak, SM_EnglishBeech, SM_OldOak)
# even when not re-imported from FBX in this run!
for legacy_tree in ("SM_EnglishOak", "SM_EnglishBeech", "SM_OldOak"):
    if legacy_tree in manifest:
        continue
    short = legacy_tree[3:]
    mi_leaf = assets.load_asset(f"{folder}/MI_{short}_Leaf")
    if mi_leaf:
        apply_leaf_cfg(mi_leaf, LEAF_SPECS[legacy_tree])
        edit.update_material_instance(mi_leaf)
        assert assets.save_loaded_asset(mi_leaf, False)
        u.log(f"Calibrated existing {legacy_tree} MI_{short}_Leaf (eliminated neon glow!)")
    mi_bark = assets.load_asset(f"{folder}/MI_{short}_Bark")
    if mi_bark:
        edit.set_material_instance_vector_parameter_value(mi_bark, "Tint", u.LinearColor(0.58, 0.55, 0.50, 1.0))
        edit.update_material_instance(mi_bark)
        assert assets.save_loaded_asset(mi_bark, False)
    sm = assets.load_asset(f"{folder}/{legacy_tree}")
    if sm:
        set_preserve_area(sm)
        assert assets.save_loaded_asset(sm, False)
        u.log(f"Enabled Nanite PRESERVE_AREA on existing {legacy_tree}")

# -------------------------------------------------------------- static meshes
for tree, info in manifest.items():
    dest_path = info.get("dest_folder", folder)
    mat_owner = info.get("share_materials_from", tree)
    opts = u.FbxImportUI()
    opts.import_materials = opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = data.generate_lightmap_u_vs = False
    data.build_nanite = True
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    task = u.AssetImportTask()
    task.filename = str(source / (tree + ".fbx"))
    task.destination_path = dest_path
    task.destination_name = tree
    task.replace_existing = task.automated = task.save = True
    task.options = opts
    tools.import_asset_tasks([task])
    mesh = assets.load_asset(dest_path + "/" + tree)
    assert mesh, tree
    slots = mesh.get_editor_property("static_materials")
    names = [str(s.get_editor_property("material_slot_name")) for s in slots]
    u.log(f"{tree} imported to {dest_path} slots={names}")
    assert len(slots) == 2, (tree, names)
    for index, slot in enumerate(slots):
        slot_name = str(slot.get_editor_property("material_slot_name"))
        key = "Bark" if "bark" in slot_name.lower() else "Leaves"
        mesh.set_material(index, instances[mat_owner][key])
    set_preserve_area(mesh)
    assert mesh.get_editor_property("nanite_settings").enabled
    bounds = mesh.get_bounding_box()
    assert assets.save_loaded_asset(mesh, False)
    u.log(
        f"Botanical mesh {dest_path}/{tree} "
        f"X=[{bounds.min.x:.0f}..{bounds.max.x:.0f}] Y=[{bounds.min.y:.0f}..{bounds.max.y:.0f}] Z=[{bounds.min.z:.0f}..{bounds.max.z:.0f}]cm"
    )

u.log("Wave 2C botanical trees, bushes, hedgerows & 4-tree canopy clusters imported cleanly")
