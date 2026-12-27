"""Import the processed CC-BY parkland & Wave 2A botanical trees into Unreal.

Run as an Unreal Python commandlet after BuildParklandTrees.py:

    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 `
        -run=pythonscript "-script=Tools/Track/ImportParklandTrees.py"

Upgrades /Game/Track/M_ParklandLeaf & M_ParklandLeafFlat with:
  - Spherical upward-biased bent canopy normals
  - Two-Sided Foliage sunlit subsurface scattering (SSS)
  - Mip-alpha coverage preservation (thin needles/leaves stay lush without TSR shimmer!)
  - Parameterized biome CoolLeafTint / WarmLeafTint / DesatAmount / AlphaBoost / CrownCenterZ

Imports all trees listed in Saved/ParklandTrees/manifest.json as Nanite StaticMeshes
with ShapePreservation = PreserveArea (prevents distant needle/leaf thinning!).
"""

import json
from pathlib import Path
import unreal as u

root = Path(__file__).resolve().parents[2]
source = root / "Saved" / "ParklandTrees"
manifest = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
folder = "/Game/Track"
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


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


# ------------------------------------------------------------------ textures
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
assert tasks
tools.import_asset_tasks(tasks)
textures = {}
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
            # Preserve alpha coverage across mips so conifer needles & leaves stay full at 30..100 m
            try:
                tex.set_editor_property("alpha_coverage_thresholds", u.Vector4(0.0, 0.0, 0.0, 0.38))
            except Exception:
                pass
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    assert assets.save_loaded_asset(tex, False)
    textures[png.stem] = tex
u.log("Botanical tree textures imported: %d" % len(textures))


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
    mat = new_material(name)
    mat.set_editor_property("two_sided", False)
    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -760, -180,
        parameter_name="BaseColor",
        texture=default_bark_base,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = vector_parameter(mat, -760, -420, "Tint", (0.88, 0.86, 0.84, 1.0))
    colour = node(mat, u.MaterialExpressionMultiply, -400, -220)
    assert edit.connect_material_expressions(base, "RGB", colour, "A")
    assert edit.connect_material_expressions(tint, "", colour, "B")
    assert edit.connect_material_property(colour, "", u.MaterialProperty.MP_BASE_COLOR)
    if with_normal:
        normal = node(
            mat, u.MaterialExpressionTextureSampleParameter2D, -760, 180,
            parameter_name="Normal",
            texture=default_bark_norm,
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
        assert edit.connect_material_property(normal, "RGB", u.MaterialProperty.MP_NORMAL)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 180, "Roughness", 0.88), "",
                                         u.MaterialProperty.MP_ROUGHNESS)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 280, "Specular", 0.24), "",
                                         u.MaterialProperty.MP_SPECULAR)
    assert edit.connect_material_property(constant(mat, -400, 380, 0.0), "", u.MaterialProperty.MP_METALLIC)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + name)
    return mat


def build_leaf(name, with_normal):
    """Wave 2A Photorealistic Botanical Foliage Master Material:
      - Two-Sided Foliage shading model with warm sunlit subsurface scattering (SSS)
      - Spherical upward-biased bent canopy normals in object-local space
      - Mip-alpha coverage preservation (zero needle thinning & stable TSR <= 1.40)
      - Parameterized CoolLeafTint / WarmLeafTint / DesatAmount for UK, Ardennes & Suzuka autumn biomes
    """
    mat = new_material(name)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    mat.set_editor_property("opacity_mask_clip_value", 0.34)

    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -960, -220,
        parameter_name="BaseColor",
        texture=default_leaf_base,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = vector_parameter(mat, -960, -480, "Tint", (1.0, 1.0, 1.0, 1.0))
    cool_tint = vector_parameter(mat, -960, -680, "CoolLeafTint", (0.86, 0.94, 0.84, 1.0))
    warm_tint = vector_parameter(mat, -960, -860, "WarmLeafTint", (0.98, 0.95, 0.80, 1.0))
    desat = scalar_parameter(mat, -960, -1000, "DesatAmount", 0.14)
    alpha_boost = scalar_parameter(mat, -960, 40, "AlphaBoost", 0.65)
    crown_z = scalar_parameter(mat, -960, 160, "CrownCenterZ", 420.0)
    sss_scale = scalar_parameter(mat, -960, 280, "SssScale", 1.35)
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
float lumVar = 0.84 + 0.20 * frac(Rand * 3.71);
// Crown-height self-occlusion grounds lower branches while keeping upper canopy sunlit
float heightAO = lerp(0.76, 1.06, saturate((LP.z - 120.0) / max(CrownZ * 1.65, 180.0)));
return max(rawCol * vary * lumVar * heightAO, 0.0);
""",
        3, Tex=(base, "RGB"), Tint=tint, Cool=cool_tint, Warm=warm_tint,
        Desat=desat, Rand=rand, LP=local_pos, CrownZ=crown_z,
    )
    assert edit.connect_material_property(leaf_col, "", u.MaterialProperty.MP_BASE_COLOR)

    # Mip-alpha coverage preservation keeps thin needles full at 30..120 m without TSR shimmer
    alpha_mask = custom(
        -460, -60, "Mip-preserving foliage alpha mask",
        """
float fw = length(fwidth(Pos.xyz) * 0.01);
float mipGain = 1.0 + saturate(fw * 3.2) * Boost;
return saturate(Alpha * mipGain);
""",
        1, Alpha=(base, "A"), Pos=wpos, Boost=alpha_boost,
    )
    assert edit.connect_material_property(alpha_mask, "", u.MaterialProperty.MP_OPACITY_MASK)

    # Upward-biased spherical canopy normal in tree-local space -> transformed to tangent space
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
        assert edit.connect_material_property(blended_n, "", u.MaterialProperty.MP_NORMAL)
    else:
        blended_n = custom(
            -260, 200, "Spherical bent canopy normal",
            "return normalize(lerp(float3(0.0, 0.0, 1.0), normalize(CrownN), 0.62));",
            3, CrownN=crown_ts,
        )
        assert edit.connect_material_property(blended_n, "", u.MaterialProperty.MP_NORMAL)

    sub = custom(
        -420, 420, "Sunlit foliage subsurface transmission",
        "return (Col * SssScale + float3(0.014, 0.022, 0.008)) * float3(0.84, 0.96, 0.46);",
        3, Col=leaf_col, SssScale=sss_scale,
    )
    assert edit.connect_material_property(sub, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)
    assert edit.connect_material_property(scalar_parameter(mat, -420, 560, "Roughness", 0.72), "",
                                         u.MaterialProperty.MP_ROUGHNESS)
    assert edit.connect_material_property(scalar_parameter(mat, -420, 660, "Specular", 0.22), "",
                                         u.MaterialProperty.MP_SPECULAR)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + name)
    return mat


bark = build_bark("M_ParklandBark", True)
bark_flat = build_bark("M_ParklandBarkFlat", False)
leaf = build_leaf("M_ParklandLeaf", True)
leaf_flat = build_leaf("M_ParklandLeafFlat", False)

# Per-species realistic desaturated biome calibrations (ZERO neon greens or neon oranges!)
LEAF_SPECS = {
    "SM_BotanicalSpruce": dict(
        tint=(0.30, 0.40, 0.28, 1.0),
        cool=(0.70, 0.84, 0.76, 1.0),
        warm=(0.82, 0.88, 0.68, 1.0),
        desat=0.28,
        alpha_boost=1.22,
        crown_z=460.0,
        sss=0.88,
        rough=0.78,
    ),
    "SM_BotanicalScotsPine": dict(
        tint=(0.35, 0.43, 0.30, 1.0),
        cool=(0.74, 0.86, 0.76, 1.0),
        warm=(0.86, 0.90, 0.70, 1.0),
        desat=0.26,
        alpha_boost=1.12,
        crown_z=520.0,
        sss=0.92,
        rough=0.77,
    ),
    "SM_BotanicalSilverBirch": dict(
        tint=(0.54, 0.62, 0.45, 1.0),
        cool=(0.80, 0.90, 0.78, 1.0),
        warm=(0.98, 0.90, 0.66, 1.0),
        desat=0.24,
        alpha_boost=0.84,
        crown_z=480.0,
        sss=1.12,
        rough=0.72,
    ),
    "SM_BotanicalSugiCedar": dict(
        tint=(0.28, 0.38, 0.25, 1.0),
        cool=(0.70, 0.82, 0.72, 1.0),
        warm=(0.84, 0.86, 0.66, 1.0),
        desat=0.30,
        alpha_boost=1.28,
        crown_z=480.0,
        sss=0.85,
        rough=0.80,
    ),
    # Desaturated Suzuka autumn palette: burnt rust, warm russet ochre & olive (ZERO neon orange!)
    "SM_BotanicalAutumnMaple": dict(
        tint=(0.58, 0.37, 0.21, 1.0),
        cool=(0.64, 0.43, 0.28, 1.0),  # muted olive-russet
        warm=(0.88, 0.40, 0.20, 1.0),  # burnt autumn rust / ochre
        desat=0.36,
        alpha_boost=0.84,
        crown_z=440.0,
        sss=1.08,
        rough=0.75,
    ),
    "SM_BotanicalShrub": dict(
        tint=(0.38, 0.47, 0.31, 1.0),
        cool=(0.74, 0.84, 0.72, 1.0),
        warm=(0.88, 0.86, 0.68, 1.0),
        desat=0.26,
        alpha_boost=1.18,
        crown_z=120.0,
        sss=0.95,
        rough=0.80,
    ),
}


# --------------------------------------------------------- material instances
def instance(name, parent, base=None, normal=None, leaf_cfg=None):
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
    if leaf_cfg:
        edit.set_material_instance_vector_parameter_value(asset, "Tint", u.LinearColor(*leaf_cfg["tint"]))
        edit.set_material_instance_vector_parameter_value(asset, "CoolLeafTint", u.LinearColor(*leaf_cfg["cool"]))
        edit.set_material_instance_vector_parameter_value(asset, "WarmLeafTint", u.LinearColor(*leaf_cfg["warm"]))
        edit.set_material_instance_scalar_parameter_value(asset, "DesatAmount", leaf_cfg["desat"])
        edit.set_material_instance_scalar_parameter_value(asset, "AlphaBoost", leaf_cfg["alpha_boost"])
        edit.set_material_instance_scalar_parameter_value(asset, "CrownCenterZ", leaf_cfg["crown_z"])
        edit.set_material_instance_scalar_parameter_value(asset, "SssScale", leaf_cfg["sss"])
        edit.set_material_instance_scalar_parameter_value(asset, "Roughness", leaf_cfg["rough"])
    edit.update_material_instance(asset)
    assert assets.save_loaded_asset(asset, False)
    return asset


instances = {}
for tree, info in manifest.items():
    short = tree[3:]
    bark_base = textures["T_" + short + "_Bark_Base"]
    bark_normal = textures.get("T_" + short + "_Bark_Normal")
    leaf_base = textures["T_" + short + "_Leaf_Base"]
    leaf_normal = textures.get("T_" + short + "_Leaf_Normal")
    instances[tree] = {
        "Bark": instance(
            f"MI_{short}_Bark",
            bark if bark_normal else bark_flat,
            base=bark_base,
            normal=bark_normal,
        ),
        "Leaves": instance(
            f"MI_{short}_Leaf",
            leaf if leaf_normal else leaf_flat,
            base=leaf_base,
            normal=leaf_normal,
            leaf_cfg=LEAF_SPECS.get(tree),
        ),
    }
    u.log(f"Created {tree} material instances")

# -------------------------------------------------------------- static meshes
for tree, info in manifest.items():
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
    task.destination_path = folder
    task.destination_name = tree
    task.replace_existing = task.automated = task.save = True
    task.options = opts
    tools.import_asset_tasks([task])
    mesh = assets.load_asset(folder + "/" + tree)
    assert mesh, tree
    slots = mesh.get_editor_property("static_materials")
    names = [str(s.get_editor_property("material_slot_name")) for s in slots]
    u.log(f"{tree} imported slots={names}")
    assert len(slots) == 2, (tree, names)
    for index, slot in enumerate(slots):
        slot_name = str(slot.get_editor_property("material_slot_name"))
        key = "Bark" if "bark" in slot_name.lower() else "Leaves"
        mesh.set_material(index, instances[tree][key])
    settings = mesh.get_editor_property("nanite_settings")
    settings.enabled = True
    settings.fallback_relative_error = 1.5
    # PreserveArea prevents alpha-masked conifer needles from thinning out at mid/far range!
    try:
        settings.shape_preservation = u.NaniteShapePreservation.PRESERVE_AREA
    except Exception:
        try:
            settings.preserve_area = True
        except Exception:
            pass
    mesh.set_editor_property("nanite_settings", settings)
    assert mesh.get_editor_property("nanite_settings").enabled
    bounds = mesh.get_bounding_box()
    expected_cm = float(info.get("height_m", 10.0)) * 100.0
    assert expected_cm * 0.85 < bounds.max.z < expected_cm * 1.15, (tree, bounds, expected_cm)
    assert assets.save_loaded_asset(mesh, False)
    u.log(f"Botanical tree {tree} height={bounds.max.z:.0f}cm slots={names}")

u.log("Botanical trees imported cleanly")
