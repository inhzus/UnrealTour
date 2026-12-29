"""Import Silverstone T2.6 100% Opaque Non-Masked Nanite Far Woodland Crowns & Materials.

Run as an Unreal Python commandlet after BuildSilverstoneFarCrowns.py:

    & 'C:\\Program Files\\Epic Games\\UE_5.9\\Engine\\Binaries\\Win64\\UnrealEditor-Cmd.exe' `
        "$PWD/UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 `
        -run=pythonscript "-script=$PWD/Tools/Track/ImportSilverstoneFarCrowns.py"

Creates:
  - /Game/Track/M_ParklandFarCrown         (100% BLEND_OPAQUE, single-sided, MSM_DEFAULT_LIT, ZERO WPO)
  - /Game/Track/MI_FarCrown_EnglishBeech   (Wave 2C calibrated British olive-beech palette)
  - /Game/Track/MI_FarCrown_OldOak         (Wave 2C calibrated dark ancient-oak olive palette)
  - /Game/Track/MI_FarCrown_Spruce         (Wave 2C calibrated dark evergreen spruce palette)
  - /Game/Track/MI_FarCrown_SilverBirch    (Wave 2C calibrated toned-down birch palette)
  - /Game/Track/SM_FarCrown_EnglishBeech   (Opaque Nanite fixed-function rasterization)
  - /Game/Track/SM_FarCrown_OldOak         (Opaque Nanite fixed-function rasterization)
  - /Game/Track/SM_FarCrown_Spruce         (Opaque Nanite fixed-function rasterization)
  - /Game/Track/SM_FarCrown_SilverBirch    (Opaque Nanite fixed-function rasterization)
"""

import os
import sys
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "SilverstoneFarCrowns"
FOLDER = "/Game/Track"
ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()
EDIT = u.MaterialEditingLibrary
WEATHER_MPC = ASSETS.load_asset("/Game/Rendering/MPC_TourWeather")
assert WEATHER_MPC, "Missing /Game/Rendering/MPC_TourWeather"


def node(mat, cls, x, y, **values):
    expr = EDIT.create_material_expression(mat, cls, x, y)
    for key, val in values.items():
        expr.set_editor_property(key, val)
    return expr


def build_far_crown_material():
    path = f"{FOLDER}/M_ParklandFarCrown"
    mat = (
        ASSETS.load_asset(path)
        if ASSETS.does_asset_exist(path)
        else TOOLS.create_asset("M_ParklandFarCrown", FOLDER, u.Material, u.MaterialFactoryNew())
    )
    EDIT.delete_all_material_expressions(mat)
    # 100% OPAQUE, single-sided, DEFAULT_LIT, ZERO WPO -> 100% Nanite Fixed-Function Rasterization!
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)

    p_base = node(
        mat, u.MaterialExpressionVectorParameter, -1040, -520,
        parameter_name="BaseColor",
        default_value=u.LinearColor(0.052, 0.068, 0.026, 1.0),
    )
    p_cool = node(
        mat, u.MaterialExpressionVectorParameter, -1040, -340,
        parameter_name="CoolLeafTint",
        default_value=u.LinearColor(0.78, 0.88, 0.76, 1.0),
    )
    p_warm = node(
        mat, u.MaterialExpressionVectorParameter, -1040, -160,
        parameter_name="WarmLeafTint",
        default_value=u.LinearColor(0.92, 0.89, 0.70, 1.0),
    )
    p_desat = node(
        mat, u.MaterialExpressionScalarParameter, -1040, 20,
        parameter_name="DesatAmount",
        default_value=0.32,
    )
    p_rough = node(
        mat, u.MaterialExpressionScalarParameter, -600, 220,
        parameter_name="Roughness",
        default_value=0.86,
    )
    p_spec = node(
        mat, u.MaterialExpressionScalarParameter, -600, 320,
        parameter_name="Specular",
        default_value=0.10,
    )
    c_metal = node(mat, u.MaterialExpressionConstant, -600, 420, r=0.0)

    vcol = node(mat, u.MaterialExpressionVertexColor, -1040, 140)
    rand = node(mat, u.MaterialExpressionPerInstanceRandom, -1040, 280)
    wpos = node(mat, u.MaterialExpressionWorldPosition, -1040, 420)

    pins = []
    for sname in ("BaseCol", "Cool", "Warm", "Desat", "VCol", "Rand", "WPos"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", sname)
        pins.append(pin)

    crown_col = node(
        mat,
        u.MaterialExpressionCustom,
        -480,
        -240,
        description="T2.6 Opaque Nanite Far Woodland Crown: Wave 2C olive/dark-oak palette + cavity AO + leafy dapple",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
struct CrownNoise {
    float H31(float3 p) {
        p = frac(p * float3(0.1031, 0.1030, 0.0973));
        p += dot(p, p.yxz + 33.33);
        return frac((p.x + p.y) * p.z);
    }
    float VN3(float3 p) {
        float3 i = floor(p);
        float3 f = frac(p);
        f = f * f * (3.0 - 2.0 * f);
        float n000 = H31(i + float3(0, 0, 0));
        float n100 = H31(i + float3(1, 0, 0));
        float n010 = H31(i + float3(0, 1, 0));
        float n110 = H31(i + float3(1, 1, 0));
        float n001 = H31(i + float3(0, 0, 1));
        float n101 = H31(i + float3(1, 0, 1));
        float n011 = H31(i + float3(0, 1, 1));
        float n111 = H31(i + float3(1, 1, 1));
        float nx00 = lerp(n000, n100, f.x);
        float nx10 = lerp(n010, n110, f.x);
        float nx01 = lerp(n001, n101, f.x);
        float nx11 = lerp(n011, n111, f.x);
        return lerp(lerp(nx00, nx10, f.y), lerp(nx01, nx11, f.y), f.z);
    }
};
CrownNoise n;
float3 m = WPos * 0.01; // metres

// High-frequency leafy foliage grain + bough-scale dappled shade (zero flat plastic blobs!)
float fineLeaf = n.VN3(m * 2.15 + 3.7);
float boughDapple = n.VN3(m * 0.68 + 19.3);
float grain = lerp(0.76, 1.22, 0.62 * fineLeaf + 0.38 * boughDapple);

float cavityAO = lerp(0.36, 1.06, saturate(VCol.r));
float heightAO = lerp(0.68, 1.05, saturate(VCol.g));
float sprayTone = saturate(VCol.b);

float3 col = BaseCol;
float luma = dot(col, float3(0.2126, 0.7152, 0.0722));
col = lerp(col, float3(luma, luma, luma), saturate(Desat));

// Tree-level + cluster-level natural cool/warm British woodland hue variation
float hueMix = saturate(0.70 * smoothstep(0.14, 0.86, Rand) + 0.30 * sprayTone);
float3 vary = lerp(Cool, Warm, hueMix);
float lumVar = 0.84 + 0.22 * frac(Rand * 3.71);

return max(col * vary * lumVar * cavityAO * heightAO * grain, 0.0);
""",
    )
    assert EDIT.connect_material_expressions(p_base, "", crown_col, "BaseCol")
    assert EDIT.connect_material_expressions(p_cool, "", crown_col, "Cool")
    assert EDIT.connect_material_expressions(p_warm, "", crown_col, "Warm")
    assert EDIT.connect_material_expressions(p_desat, "", crown_col, "Desat")
    assert EDIT.connect_material_expressions(vcol, "RGB", crown_col, "VCol")
    assert EDIT.connect_material_expressions(rand, "", crown_col, "Rand")
    assert EDIT.connect_material_expressions(wpos, "", crown_col, "WPos")

    apply_trackside_wetness(
        mat, WEATHER_MPC, crown_col, p_rough, dry_spec=p_spec,
        albedo_dark=0.72, sat_boost=1.14, wet_min_rough=0.52, wet_rough_scale=0.68,
        wet_spec=0.20, grazing_sheen=0.025, vertical_drips=False,
        far_min_rough=0.76, far_start_cm=3500.0, far_end_cm=7500.0,
    )
    assert EDIT.connect_material_property(c_metal, "", u.MaterialProperty.MP_METALLIC)

    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    EDIT.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert ASSETS.save_loaded_asset(mat, False)
    u.log("Saved 100% opaque Nanite master material /Game/Track/M_ParklandFarCrown")
    return mat


SPECS = {
    "SM_FarCrown_EnglishBeech": dict(
        mi_name="MI_FarCrown_EnglishBeech",
        bark_mi="/Game/Track/MI_EnglishBeech_Bark",
        base=(0.056, 0.074, 0.028, 1.0),
        cool=(0.78, 0.88, 0.76, 1.0),
        warm=(0.92, 0.89, 0.70, 1.0),
        desat=0.32,
        rough=0.86,
    ),
    "SM_FarCrown_OldOak": dict(
        mi_name="MI_FarCrown_OldOak",
        bark_mi="/Game/Track/MI_OldOak_Bark",
        base=(0.044, 0.058, 0.024, 1.0),
        cool=(0.82, 0.88, 0.80, 1.0),
        warm=(0.94, 0.92, 0.78, 1.0),
        desat=0.26,
        rough=0.87,
    ),
    "SM_FarCrown_Spruce": dict(
        mi_name="MI_FarCrown_Spruce",
        bark_mi="/Game/Track/MI_BotanicalSpruce_Bark",
        base=(0.028, 0.044, 0.017, 1.0),
        cool=(0.68, 0.82, 0.74, 1.0),
        warm=(0.82, 0.86, 0.68, 1.0),
        desat=0.32,
        rough=0.88,
    ),
    "SM_FarCrown_SilverBirch": dict(
        mi_name="MI_FarCrown_SilverBirch",
        bark_mi="/Game/Track/MI_BotanicalSilverBirch_Bark",
        base=(0.062, 0.082, 0.036, 1.0),
        cool=(0.74, 0.86, 0.74, 1.0),
        warm=(0.90, 0.86, 0.68, 1.0),
        desat=0.34,
        rough=0.85,
    ),
}


def main():
    master = build_far_crown_material()
    if os.getenv("FARCROWN_MATERIALS_ONLY") == "1":
        u.log("FARCROWN_MATERIALS_ONLY=1: Updated M_ParklandFarCrown with M5 trackside wetness.")
        return
    for mesh_name, cfg in SPECS.items():
        fbx = SRC_DIR / f"{mesh_name}.fbx"
        assert fbx.exists(), f"Missing {fbx}"

        mi_path = f"{FOLDER}/{cfg['mi_name']}"
        mi = (
            ASSETS.load_asset(mi_path)
            if ASSETS.does_asset_exist(mi_path)
            else TOOLS.create_asset(
                cfg["mi_name"], FOLDER, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew()
            )
        )
        assert mi is not None, mi_path
        EDIT.set_material_instance_parent(mi, master)
        EDIT.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*cfg["base"]))
        EDIT.set_material_instance_vector_parameter_value(mi, "CoolLeafTint", u.LinearColor(*cfg["cool"]))
        EDIT.set_material_instance_vector_parameter_value(mi, "WarmLeafTint", u.LinearColor(*cfg["warm"]))
        EDIT.set_material_instance_scalar_parameter_value(mi, "DesatAmount", float(cfg["desat"]))
        EDIT.set_material_instance_scalar_parameter_value(mi, "Roughness", float(cfg["rough"]))
        EDIT.update_material_instance(mi)
        assert ASSETS.save_loaded_asset(mi, False)

        bark_mi = ASSETS.load_asset(cfg["bark_mi"])
        assert bark_mi is not None, f"Missing bark material {cfg['bark_mi']}"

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
        task.destination_name = mesh_name
        task.replace_existing = True
        task.automated = True
        task.save = True
        task.options = opts
        TOOLS.import_asset_tasks([task])

        mesh = ASSETS.load_asset(f"{FOLDER}/{mesh_name}")
        assert mesh is not None, f"Failed to load {mesh_name}"
        slots = mesh.get_editor_property("static_materials")
        assert len(slots) == 2, f"Expected 2 slots on {mesh_name}, got {len(slots)}"
        for idx, slot in enumerate(slots):
            slot_name = str(slot.get_editor_property("material_slot_name"))
            mesh.set_material(idx, bark_mi if "bark" in slot_name.lower() else mi)

        settings = mesh.get_editor_property("nanite_settings")
        settings.enabled = True
        settings.fallback_relative_error = 1.5
        mesh.set_editor_property("nanite_settings", settings)
        assert mesh.get_editor_property("nanite_settings").enabled
        assert ASSETS.save_loaded_asset(mesh, False)
        box = mesh.get_bounding_box()
        u.log(
            f"Imported opaque Nanite {mesh_name}: "
            f"X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}] cm"
        )

    u.log("Silverstone T2.6 opaque Nanite far woodland crowns imported cleanly")


if __name__ == "__main__":
    main()
