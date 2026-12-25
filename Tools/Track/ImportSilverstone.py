"""Run as an Unreal Python commandlet after BuildSilverstoneVenue.py.

Imports the staged Silverstone 2024 layer textures and builds the two shared
venue materials.  Both materials expose scalar parameters so each layer can
carry its own roughness, metallic, specular and emissive response through a
dynamic material instance without one material asset per layer.
"""

from pathlib import Path
import unreal as u

folder = "/Game/Track/Silverstone"
tools = u.AssetToolsHelpers.get_asset_tools()
editor = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary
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
for name in ["M_Venue", "M_Wire"]:
    path = folder + "/" + name
    mat = (
        editor.load_asset(path)
        if editor.does_asset_exist(path)
        else tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    )
    lib.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", True)

    def node(cls, x, y, **values):
        expr = lib.create_material_expression(mat, cls, x, y)
        for key, val in values.items():
            expr.set_editor_property(key, val)
        return expr

    tex = node(
        u.MaterialExpressionTextureSampleParameter2D,
        -710,
        50,
        texture=atlas,
        parameter_name="Artwork",
    )
    tint = node(u.MaterialExpressionVertexColor, -710, -160)
    color = node(u.MaterialExpressionMultiply, -400, -140)
    assert lib.connect_material_expressions(tint, "", color, "A")
    assert lib.connect_material_expressions(tex, "RGB", color, "B")
    assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)
    # Per-layer surface response, driven by CircuitVenue.cpp.
    rough = node(
        u.MaterialExpressionScalarParameter,
        -400,
        150,
        parameter_name="Roughness",
        default_value=0.76,
    )
    assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)
    metal = node(
        u.MaterialExpressionScalarParameter,
        -400,
        250,
        parameter_name="Metallic",
        default_value=0.0,
    )
    assert lib.connect_material_property(metal, "", u.MaterialProperty.MP_METALLIC)
    spec = node(
        u.MaterialExpressionScalarParameter,
        -400,
        350,
        parameter_name="Specular",
        default_value=0.5,
    )
    assert lib.connect_material_property(spec, "", u.MaterialProperty.MP_SPECULAR)
    # Soft self-lit lift keeps backlit foliage/flags from crushing to black.
    glow = node(
        u.MaterialExpressionScalarParameter,
        -400,
        450,
        parameter_name="Emissive",
        default_value=0.0,
    )
    emit = node(u.MaterialExpressionMultiply, -170, 420)
    assert lib.connect_material_expressions(color, "", emit, "A")
    assert lib.connect_material_expressions(glow, "", emit, "B")
    assert lib.connect_material_property(emit, "", u.MaterialProperty.MP_EMISSIVE_COLOR)
    if name == "M_Wire":
        assert lib.connect_material_property(
            tex, "A", u.MaterialProperty.MP_OPACITY_MASK
        )
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
        mat.set_editor_property("opacity_mask_clip_value", 0.38)
    lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    assert editor.save_loaded_asset(mat, False)
u.log("Silverstone venue materials and textures imported")
