"""Run as an Unreal Python commandlet after BuildSilverstoneVenue.py.

Imports the staged Silverstone 2024 layer textures (unless VENUE_MATERIALS_ONLY=1)
and builds the two shared venue materials with world-space procedural weathering,
micro-normal relief, ground-contact AO, Nanite support, and per-layer PBR response
driven by CircuitVenue.cpp.
"""

import os
from pathlib import Path
import unreal as u

folder = "/Game/Track/Silverstone"
tools = u.AssetToolsHelpers.get_asset_tools()
editor = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary
noise = editor.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")
assert noise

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

    tex = node(
        u.MaterialExpressionTextureSampleParameter2D,
        -980, -120,
        texture=atlas,
        parameter_name="Artwork",
    )
    tint = node(u.MaterialExpressionVertexColor, -980, -340)
    wpos = node(u.MaterialExpressionWorldPosition, -1480, 140)

    # Lightweight world-projected fine & coarse noise for concrete/gravel/barrier weathering
    uv_fine = custom(
        -1220, 80, "World fine weathering UV",
        "return float2(Pos.x + Pos.z * 0.71, Pos.y + Pos.z * 0.53) * 0.0042;",
        2, Pos=wpos,
    )
    uv_fine2 = custom(
        -1220, 240, "World oblique fine UV",
        "return float2(Pos.x * 0.76 - Pos.y * 0.65 + Pos.z * 0.41, Pos.x * 0.65 + Pos.y * 0.76 - Pos.z * 0.59) * 0.0068;",
        2, Pos=wpos,
    )
    uv_coarse = custom(
        -1220, 400, "World macro weathering UV",
        "return float2(Pos.x + Pos.z * 0.45, Pos.y - Pos.z * 0.35) * 0.00055;",
        2, Pos=wpos,
    )
    n_fine = node(
        u.MaterialExpressionTextureSample, -980, 80, texture=noise,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )
    n_fine2 = node(
        u.MaterialExpressionTextureSample, -980, 240, texture=noise,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )
    n_coarse = node(
        u.MaterialExpressionTextureSample, -980, 400, texture=noise,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )
    assert lib.connect_material_expressions(uv_fine, "", n_fine, "UVs")
    assert lib.connect_material_expressions(uv_fine2, "", n_fine2, "UVs")
    assert lib.connect_material_expressions(uv_coarse, "", n_coarse, "UVs")

    ground_ao = node(u.MaterialExpressionScalarParameter, -720, -420, parameter_name="GroundAO", default_value=0.0)
    sat_scale = node(u.MaterialExpressionScalarParameter, -720, -320, parameter_name="SatScale", default_value=1.0)
    norm_str = node(u.MaterialExpressionScalarParameter, -720, 560, parameter_name="NormalStrength", default_value=0.0)

    color = custom(
        -420, -240, "Weathered venue albedo with ground-contact AO",
        """
float3 col = Tint * Art;
float luma = dot(col, float3(0.2126, 0.7152, 0.0722));
col = lerp(float3(luma, luma, luma), col, Sat);
float weather = 0.95 + 0.10 * (Coarse - 0.5) + 0.08 * (Fine - 0.5);
// Ground-contact occlusion along base of walls, barriers, and stands (0..62 cm above track plane)
float gAO = 1.0 - GroundAO * (1.0 - smoothstep(-5.0, 62.0, Pos.z));
return max(col * weather * gAO, 0.0);
""",
        3, Tint=tint, Art=(tex, "RGB"), Coarse=(n_coarse, "R"), Fine=(n_fine, "R"),
        Pos=wpos, GroundAO=ground_ao, Sat=sat_scale,
    )
    assert lib.connect_material_property(color, "", u.MaterialProperty.MP_BASE_COLOR)

    # Per-layer surface response, driven by CircuitVenue.cpp.
    rough_p = node(u.MaterialExpressionScalarParameter, -720, 60, parameter_name="Roughness", default_value=0.76)
    rough = custom(
        -420, 60, "Weathered venue roughness",
        "return clamp(R + (Coarse - 0.5) * 0.14 + (Fine - 0.5) * 0.08, 0.16, 0.98);",
        1, R=rough_p, Coarse=(n_coarse, "R"), Fine=(n_fine, "R"),
    )
    assert lib.connect_material_property(rough, "", u.MaterialProperty.MP_ROUGHNESS)

    metal = node(u.MaterialExpressionScalarParameter, -420, 210, parameter_name="Metallic", default_value=0.0)
    assert lib.connect_material_property(metal, "", u.MaterialProperty.MP_METALLIC)

    spec = node(u.MaterialExpressionScalarParameter, -420, 310, parameter_name="Specular", default_value=0.5)
    assert lib.connect_material_property(spec, "", u.MaterialProperty.MP_SPECULAR)

    if name == "M_Venue":
        normal_expr = custom(
            -420, 520, "World-space procedural venue micro-normal",
            """
float fade = 1.0 - smoothstep(0.10, 0.50, length(fwidth(Pos.xy) * 0.01));
float s = Str * fade;
float nx = ((Fine - 0.5) * 0.72 + (Coarse - 0.5) * 0.28) * s;
float ny = ((Fine2 - 0.5) * 0.72 - (Coarse - 0.5) * 0.28) * s;
return normalize(float3(nx, ny, 1.0));
""",
            3, Pos=wpos, Fine=(n_fine, "R"), Fine2=(n_fine2, "R"), Coarse=(n_coarse, "R"), Str=norm_str,
        )
        assert lib.connect_material_property(normal_expr, "", u.MaterialProperty.MP_NORMAL)

    # Soft self-lit lift keeps backlit foliage/flags from crushing to black.
    glow = node(u.MaterialExpressionScalarParameter, -420, 410, parameter_name="Emissive", default_value=0.0)
    emit = node(u.MaterialExpressionMultiply, -170, 410)
    assert lib.connect_material_expressions(color, "", emit, "A")
    assert lib.connect_material_expressions(glow, "", emit, "B")
    assert lib.connect_material_property(emit, "", u.MaterialProperty.MP_EMISSIVE_COLOR)

    if name == "M_Wire":
        assert lib.connect_material_property(tex, "A", u.MaterialProperty.MP_OPACITY_MASK)
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
        mat.set_editor_property("opacity_mask_clip_value", 0.38)
    lib.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    assert editor.save_loaded_asset(mat, False)
u.log("Silverstone venue materials saved (Nanite + world weathering, micro-normal, ground AO)")
