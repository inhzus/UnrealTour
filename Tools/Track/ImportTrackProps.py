"""Import processed CC-BY trackside props into Unreal.

Run as an Unreal Python commandlet after BuildTrackProps.py:

    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 `
        -run=pythonscript "-script=Tools/Track/ImportTrackProps.py"

Creates /Game/Track/T_<Prop>_* textures, M_PropSurface / M_PropSurfaceFlat,
MI_TyreStack / MI_TrafficCone / MI_FireExtinguisher / MI_HayBale and the
static meshes SM_TyreStack, SM_TrafficCone, SM_FireExtinguisher,
SM_HayBaleRound and SM_HayBaleSquare (collision disabled by the game).
"""

import json
from pathlib import Path
import unreal as u

root = Path(__file__).resolve().parents[2]
source = root / "Saved" / "TrackProps"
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
u.log("Track prop textures: %d" % len(textures))


# ----------------------------------------------------------------- materials
def build_surface(name, with_normal):
    mat = new_material(name)
    mat.set_editor_property("two_sided", False)
    base = node(
        mat, u.MaterialExpressionTextureSampleParameter2D, -760, -180,
        parameter_name="BaseColor",
        texture=textures["T_TyreStack_Base"],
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
            texture=textures["T_TyreStack_Normal"],
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
        )
        assert edit.connect_material_property(normal, "RGB", u.MaterialProperty.MP_NORMAL)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 180, "Roughness", 0.78), "",
                                         u.MaterialProperty.MP_ROUGHNESS)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 280, "Specular", 0.34), "",
                                         u.MaterialProperty.MP_SPECULAR)
    assert edit.connect_material_property(scalar_parameter(mat, -400, 380, "Metallic", 0.0), "",
                                         u.MaterialProperty.MP_METALLIC)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    assert assets.save_loaded_asset(mat, False)
    u.log("Created " + name)
    return mat


surface = build_surface("M_PropSurface", True)
surface_flat = build_surface("M_PropSurfaceFlat", False)


def instance(name, parent, base, normal, roughness, specular, metallic=0.0):
    path = folder + "/" + name
    asset = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, folder, u.MaterialInstanceConstant,
                                u.MaterialInstanceConstantFactoryNew())
    )
    edit.set_material_instance_parent(asset, parent)
    edit.set_material_instance_texture_parameter_value(asset, "BaseColor", base)
    if normal:
        edit.set_material_instance_texture_parameter_value(asset, "Normal", normal)
    edit.set_material_instance_scalar_parameter_value(asset, "Roughness", roughness)
    edit.set_material_instance_scalar_parameter_value(asset, "Specular", specular)
    edit.set_material_instance_scalar_parameter_value(asset, "Metallic", metallic)
    assert assets.save_loaded_asset(asset, False)
    return asset


LOOK = {
    "SM_TyreStack": ("MI_TyreStack", 0.93, 0.24, 0.0),
    "SM_TrafficCone": ("MI_TrafficCone", 0.58, 0.42, 0.0),
    "SM_FireExtinguisher": ("MI_FireExtinguisher", 0.46, 0.50, 0.15),
    "SM_HayBaleRound": ("MI_HayBale", 0.94, 0.20, 0.0),
    "SM_HayBaleSquare": ("MI_HayBale", 0.94, 0.20, 0.0),
}
instances = {}
for tree, info in manifest.items():
    mi_name, rough, spec, metal = LOOK[tree]
    if mi_name in instances:
        continue
    t = info["textures"]
    base = textures[t["Base"].replace(".png", "")]
    normal = textures[t["Normal"].replace(".png", "")] if "Normal" in t else None
    instances[mi_name] = instance(
        mi_name,
        surface if normal else surface_flat,
        base,
        normal,
        rough,
        spec,
        metal,
    )
    u.log(f"Created {mi_name}")

# P1.1-C2: Static non-knockable Silverstone visual props routed through Nanite ISM (knockable cones/extinguishers remain non-Nanite).
NANITE_STATIC_PROPS = {"SM_TyreStack", "SM_HayBaleRound", "SM_HayBaleSquare"}

# -------------------------------------------------------------- static meshes
for tree in manifest:
    use_nanite = tree in NANITE_STATIC_PROPS
    opts = u.FbxImportUI()
    opts.import_materials = opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = data.generate_lightmap_u_vs = False
    data.build_nanite = use_nanite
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
    mi = instances[LOOK[tree][0]]
    mesh.set_material(0, mi)
    if use_nanite:
        ns = mesh.get_editor_property("nanite_settings")
        ns.enabled = True
        ns.keep_percent_triangles = 1.0
        ns.fallback_target = u.NaniteFallbackTarget.PERCENT_TRIANGLES
        ns.fallback_percent_triangles = 1.0
        mesh.set_editor_property("nanite_settings", ns)
        assert mesh.get_editor_property("nanite_settings").enabled, tree
    saved = mesh.get_editor_property("static_materials")
    assert saved[0].get_editor_property("material_interface") == mi, tree
    bounds = mesh.get_bounding_box()
    expected = manifest[tree]["bounds_cm"]
    assert abs(bounds.max.z - expected[5]) < 3.0, (tree, bounds, expected)
    assert assets.save_loaded_asset(mesh, False)
    u.log(f"Track prop {tree} height={bounds.max.z:.0f}cm material={mi.get_name()}")

u.log("Track props imported")
