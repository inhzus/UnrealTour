"""Import the processed CC-BY parkland trees into Unreal.

Run as an Unreal Python commandlet after BuildParklandTrees.py:

    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 `
        -run=pythonscript "-script=Tools/Track/ImportParklandTrees.py"

Creates:
  /Game/Track/T_EnglishBeech_*, T_EnglishOak_*, T_OldOak_*  textures
  /Game/Track/M_ParklandBark, M_ParklandLeaf                 shared materials
  /Game/Track/MI_<Tree>_Bark, MI_<Tree>_Leaf                 material instances
  /Game/Track/SM_EnglishBeech, SM_EnglishOak, SM_OldOak     Nanite static meshes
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
    assert assets.save_loaded_asset(tex, False)
    textures[png.stem] = tex
u.log("Parkland tree textures: %d" % len(textures))

# ----------------------------------------------------------------- materials
def build_bark(name, with_normal):
    mat = new_material(name)
    mat.set_editor_property("two_sided", False)
    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -760, -180,
        parameter_name="BaseColor",
        texture=textures["T_EnglishBeech_Bark_Base"],
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = node(mat, u.MaterialExpressionVectorParameter, -760, -420,
                parameter_name="Tint", default_value=u.LinearColor(1, 1, 1, 1))
    colour = node(mat, u.MaterialExpressionMultiply, -400, -220)
    assert edit.connect_material_expressions(base, "RGB", colour, "A")
    assert edit.connect_material_expressions(tint, "", colour, "B")
    assert edit.connect_material_property(colour, "", u.MaterialProperty.MP_BASE_COLOR)
    if with_normal:
        normal = node(
            mat, u.MaterialExpressionTextureSampleParameter2D, -760, 180,
            parameter_name="Normal",
            texture=textures["T_EnglishBeech_Bark_Normal"],
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
        assert edit.connect_material_property(normal, "RGB", u.MaterialProperty.MP_NORMAL)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 180, "Roughness", 0.86), "",
                                         u.MaterialProperty.MP_ROUGHNESS)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 280, "Specular", 0.30), "",
                                         u.MaterialProperty.MP_SPECULAR)
    assert edit.connect_material_property(constant(mat, -400, 380, 0.0), "", u.MaterialProperty.MP_METALLIC)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Created " + name)
    return mat


def build_leaf(name, with_normal):
    mat = new_material(name)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("opacity_mask_clip_value", 0.33)
    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -760, -180,
        parameter_name="BaseColor",
        texture=textures["T_EnglishBeech_Leaf_Base"],
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
    )
    tint = node(mat, u.MaterialExpressionVectorParameter, -760, -440,
                parameter_name="Tint", default_value=u.LinearColor(1, 1, 1, 1))
    colour = node(mat, u.MaterialExpressionMultiply, -400, -220)
    assert edit.connect_material_expressions(base, "RGB", colour, "A")
    assert edit.connect_material_expressions(tint, "", colour, "B")
    assert edit.connect_material_property(colour, "", u.MaterialProperty.MP_BASE_COLOR)
    assert edit.connect_material_property(base, "A", u.MaterialProperty.MP_OPACITY_MASK)
    if with_normal:
        normal = node(
            mat, u.MaterialExpressionTextureSampleParameter2D, -760, 220,
            parameter_name="Normal",
            texture=textures["T_EnglishBeech_Leaf_Normal"],
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
        assert edit.connect_material_property(normal, "RGB", u.MaterialProperty.MP_NORMAL)
    # Soft self-lit lift keeps backlit leaves from crushing to black.
    emit = node(mat, u.MaterialExpressionMultiply, -400, 420)
    assert edit.connect_material_expressions(colour, "", emit, "A")
    assert edit.connect_material_expressions(scalar_parameter(mat, -700, 560, "Emissive", 0.07), "", emit, "B")
    assert edit.connect_material_property(emit, "", u.MaterialProperty.MP_EMISSIVE_COLOR)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 560, "Roughness", 0.74), "",
                                         u.MaterialProperty.MP_ROUGHNESS)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 660, "Specular", 0.28), "",
                                         u.MaterialProperty.MP_SPECULAR)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Created " + name)
    return mat


bark = build_bark("M_ParklandBark", True)
bark_flat = build_bark("M_ParklandBarkFlat", False)
leaf = build_leaf("M_ParklandLeaf", True)
leaf_flat = build_leaf("M_ParklandLeafFlat", False)

# --------------------------------------------------------- material instances
def instance(name, parent, base=None, normal=None):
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
    assert assets.save_loaded_asset(asset, False)
    return asset


instances = {}
for tree, info in manifest.items():
    short = tree[3:]
    t = info["textures"]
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
        ),
    }
    u.log(f"Created {tree} material instances")

# -------------------------------------------------------------- static meshes
for tree in manifest:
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
    saved_slots = mesh.get_editor_property("static_materials")
    assert all(
        s.get_editor_property("material_interface") == instances[tree][
            "Bark" if "bark" in str(s.get_editor_property("material_slot_name")).lower() else "Leaves"
        ]
        for s in saved_slots
    ), tree
    settings = mesh.get_editor_property("nanite_settings")
    settings.enabled = True
    settings.fallback_relative_error = 1.5
    mesh.set_editor_property("nanite_settings", settings)
    assert mesh.get_editor_property("nanite_settings").enabled
    bounds = mesh.get_bounding_box()
    assert 900 < bounds.max.z < 1100, bounds
    assert assets.save_loaded_asset(mesh, False)
    u.log(f"Parkland tree {tree} height={bounds.max.z:.0f}cm slots={names}")

u.log("Parkland trees imported")
