"""Import the Silverstone infield 3D architectural meshes as UE5 Nanite Static Meshes
and create their shared PBR materials under /Game/Track/Infield.

Also upgrades /Game/Track/M_ParklandLeaf & M_ParklandLeafFlat with realistic
Two-Sided Foliage subsurface scattering and per-instance canopy tint variation
so 100% 3D Nanite trees look lush, natural, and three-dimensional from every angle.

Run after BuildSilverstoneInfield.py:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Track/ImportSilverstoneInfield.py
"""
import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "SilverstoneInfield"
DEST = "/Game/Track/Infield"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
noise = assets.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")

MESHES = [
    "SM_InfieldPavilion",
    "SM_TeamGarage",
    "SM_RaceTransporter",
    "SM_HospitalityTent",
    "SM_TimingTower",
    "SM_BigScreen",
    "SM_SpectatorStand",
    "SM_MarshalPost",
    "SM_LightMast",
]

# Material definitions: (slot_name, base_rgb, roughness, metallic, specular, emissive_rgb, clear_coat)
MAT_SPECS = [
    ("Cladding",  (0.62, 0.64, 0.66), 0.48, 0.18, 0.50, (0.0, 0.0, 0.0),   0.0),
    ("DarkSteel", (0.08, 0.09, 0.11), 0.38, 0.68, 0.56, (0.0, 0.0, 0.0),   0.0),
    ("Glass",     (0.02, 0.04, 0.06), 0.06, 0.15, 0.88, (0.0, 0.0, 0.0),   0.9),
    ("Concrete",  (0.32, 0.31, 0.29), 0.88, 0.00, 0.26, (0.0, 0.0, 0.0),   0.0),
    ("Accent",    (0.64, 0.04, 0.03), 0.34, 0.12, 0.55, (0.0, 0.0, 0.0),   0.4),
    ("Seating",   (0.03, 0.07, 0.18), 0.68, 0.04, 0.36, (0.0, 0.0, 0.0),   0.0),
    ("Canopy",    (0.76, 0.77, 0.75), 0.78, 0.00, 0.28, (0.0, 0.0, 0.0),   0.0),
    ("Rubber",    (0.025, 0.027, 0.030), 0.86, 0.00, 0.22, (0.0, 0.0, 0.0), 0.0),
    ("Screen",    (0.03, 0.04, 0.06), 0.22, 0.10, 0.60, (0.14, 0.20, 0.28), 0.4),
]


def new_material(folder, name):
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


def output(n, prop, out=""):
    assert edit.connect_material_property(n, out, getattr(u.MaterialProperty, "MP_" + prop))


def build_base_infield_material():
    """Shared Nanite/ISM-ready architectural PBR master material with subtle weathering grain."""
    mat = new_material(DEST, "M_InfieldArch")
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)

    uv = node(mat, "TextureCoordinate", -1100, -100)
    grain_uv = node(mat, "Multiply", -860, 120)
    wire(uv, grain_uv, "A")
    wire(node(mat, "Constant", -1080, 180, r=0.42), grain_uv, "B")
    tex = node(mat, "TextureSample", -640, 120, texture=noise,
               sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    wire(grain_uv, tex, "UVs")

    col = node(mat, "VectorParameter", -820, -280, parameter_name="BaseColor",
               default_value=u.LinearColor(0.5, 0.5, 0.5, 1.0))
    rough = node(mat, "ScalarParameter", -820, -60, parameter_name="Roughness", default_value=0.5)
    metal = node(mat, "ScalarParameter", -620, 320, parameter_name="Metallic", default_value=0.0)
    spec = node(mat, "ScalarParameter", -620, 420, parameter_name="Specular", default_value=0.45)
    coat = node(mat, "ScalarParameter", -620, 520, parameter_name="ClearCoat", default_value=0.0)
    emis = node(mat, "VectorParameter", -620, 640, parameter_name="Emissive",
                default_value=u.LinearColor(0.0, 0.0, 0.0, 1.0))
    inst_rand = node(mat, "PerInstanceRandom", -860, -440)

    # Subtle architectural tonal weathering & per-instance variation so rows of structures feel authentic.
    pins = []
    for pname in ("Col", "Grain", "Rand"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        pins.append(pin)
    bc = node(mat, "Custom", -320, -240, description="Architectural grain & subtle instance tint",
              inputs=pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
              code="float v = 0.93 + 0.14 * (Grain - 0.5) + 0.07 * (Rand - 0.5); return max(Col * v, 0.0);")
    wire(col, bc, "Col")
    wire(tex, bc, "Grain", "R")
    wire(inst_rand, bc, "Rand")
    output(bc, "BASE_COLOR")

    r_pins = []
    for pname in ("R", "Grain"):
        pin = u.CustomInput()
        pin.set_editor_property("input_name", pname)
        r_pins.append(pin)
    r_out = node(mat, "Custom", -320, 20, description="Weathered roughness",
                 inputs=r_pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
                 code="return clamp(R + (Grain - 0.5) * 0.10, 0.04, 0.97);")
    wire(rough, r_out, "R")
    wire(tex, r_out, "Grain", "R")
    output(r_out, "ROUGHNESS")
    output(metal, "METALLIC")
    output(spec, "SPECULAR")
    output(coat, "CUSTOM_DATA0")
    output(node(mat, "Constant", -320, 560, r=0.05), "CUSTOM_DATA1")
    output(emis, "EMISSIVE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved /Game/Track/Infield/M_InfieldArch")
    return mat


def build_infield_instances(parent):
    out = {}
    for name, rgb, rough, metal, spec, emis, coat in MAT_SPECS:
        mi_name = f"MI_Infield_{name}"
        path = f"{DEST}/{mi_name}"
        mi = (
            assets.load_asset(path)
            if assets.does_asset_exist(path)
            else tools.create_asset(mi_name, DEST, u.MaterialInstanceConstant,
                                    u.MaterialInstanceConstantFactoryNew())
        )
        edit.set_material_instance_parent(mi, parent)
        edit.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*rgb, 1.0))
        edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
        edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
        edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
        edit.set_material_instance_scalar_parameter_value(mi, "ClearCoat", coat)
        edit.set_material_instance_vector_parameter_value(mi, "Emissive", u.LinearColor(*emis, 1.0))
        edit.update_material_instance(mi)
        assert assets.save_loaded_asset(mi, False)
        out[name] = mi
    return out


def import_infield_meshes(instances):
    for name in MESHES:
        fbx = SRC / f"{name}.fbx"
        assert fbx.is_file(), f"Missing {fbx}; run BuildSilverstoneInfield.py first"
        opts = u.FbxImportUI()
        opts.import_materials = opts.import_textures = False
        opts.automated_import_should_detect_type = False
        opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
        data = opts.static_mesh_import_data
        data.auto_generate_collision = data.generate_lightmap_u_vs = False
        data.build_nanite = True
        data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
        task = u.AssetImportTask()
        task.filename = str(fbx)
        task.destination_path = DEST
        task.destination_name = name
        task.replace_existing = task.automated = task.save = True
        task.options = opts
        tools.import_asset_tasks([task])
        mesh = assets.load_asset(f"{DEST}/{name}")
        assert mesh, f"Failed importing {name}"
        slots = mesh.get_editor_property("static_materials")
        for idx, slot in enumerate(slots):
            slot_name = str(slot.get_editor_property("material_slot_name"))
            matched = None
            for key in instances:
                if key.lower() in slot_name.lower():
                    matched = instances[key]
                    break
            mesh.set_material(idx, matched or instances["Cladding"])
        ns = mesh.get_editor_property("nanite_settings")
        ns.enabled = True
        ns.fallback_relative_error = 1.2
        mesh.set_editor_property("nanite_settings", ns)
        assert assets.save_loaded_asset(mesh, False)
        bounds = mesh.get_bounding_box()
        u.log(f"Imported Nanite {name} size=({bounds.max.x-bounds.min.x:.0f}, {bounds.max.y-bounds.min.y:.0f}, {bounds.max.z-bounds.min.z:.0f})cm")


def upgrade_parkland_leaf_materials():
    """Upgrade M_ParklandLeaf & M_ParklandLeafFlat to Two-Sided Foliage with
    spherical bent canopy normals, cohesive UK woodland hue bounds (zero neon-lime
    outliers), and strong warm-green sun-transmitted subsurface scattering."""
    folder = "/Game/Track"
    for mat_name, with_normal in (("M_ParklandLeaf", True), ("M_ParklandLeafFlat", False)):
        path = f"{folder}/{mat_name}"
        if not assets.does_asset_exist(path):
            continue
        mat = new_material(folder, mat_name)
        mat.set_editor_property("two_sided", True)
        mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
        mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
        mat.set_editor_property("opacity_mask_clip_value", 0.35)

        default_base = assets.load_asset(f"{folder}/T_EnglishBeech_Leaf_Base")
        default_norm = assets.load_asset(f"{folder}/T_EnglishBeech_Leaf_Normal")
        base = node(mat, "TextureSampleParameter2D", -900, -220, parameter_name="BaseColor",
                    texture=default_base, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR)
        tint = node(mat, "VectorParameter", -900, -480, parameter_name="Tint",
                    default_value=u.LinearColor(1.0, 1.0, 1.0, 1.0))
        rand = node(mat, "PerInstanceRandom", -900, -640)
        wpos = node(mat, "WorldPosition", -1240, 80)
        local_pos = node(
            mat, "TransformPosition", -1020, 80,
            transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
            transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
        )
        wire(wpos, local_pos, "")

        # Cohesive natural Northamptonshire woodland palette (clamped to eliminate neon-lime outliers)
        pins = []
        for pname in ("Tex", "Tint", "Rand", "LP"):
            pin = u.CustomInput()
            pin.set_editor_property("input_name", pname)
            pins.append(pin)
        leaf_col = node(
            mat, "Custom", -440, -280, description="Natural UK woodland foliage tint & crown AO",
            inputs=pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code="""
float3 coolLeaf = float3(0.86, 0.94, 0.84);
float3 warmLeaf = float3(0.98, 0.96, 0.80);
float3 vary = lerp(coolLeaf, warmLeaf, smoothstep(0.18, 0.85, Rand));
float lum = 0.84 + 0.18 * frac(Rand * 3.71);
// Subtle crown-height self-occlusion grounds lower branches while keeping upper canopy bright
float heightAO = lerp(0.82, 1.06, saturate((LP.z - 180.0) / 720.0));
return Tex * Tint * vary * lum * heightAO;
""",
        )
        wire(base, leaf_col, "Tex", "RGB")
        wire(tint, leaf_col, "Tint")
        wire(rand, leaf_col, "Rand")
        wire(local_pos, leaf_col, "LP")
        output(leaf_col, "BASE_COLOR")
        output(base, "OPACITY_MASK", "A")

        # Upward-biased spherical canopy normal in tree-local space -> transformed to tangent space
        c_pins = []
        pin_lp = u.CustomInput()
        pin_lp.set_editor_property("input_name", "LP")
        c_pins.append(pin_lp)
        crown_local = node(
            mat, "Custom", -760, 80, description="Spherical upward-biased canopy normal (local)",
            inputs=c_pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code="return normalize(LP - float3(0.0, 0.0, 420.0) + float3(0.0, 0.0, 190.0));",
        )
        wire(local_pos, crown_local, "LP")
        crown_ts = node(
            mat, "Transform", -540, 80,
            transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_LOCAL,
            transform_type=u.MaterialVectorCoordTransform.TRANSFORM_TANGENT,
        )
        wire(crown_local, crown_ts, "")

        if with_normal and default_norm:
            norm = node(mat, "TextureSampleParameter2D", -900, 240, parameter_name="Normal",
                        texture=default_norm, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
            n_pins = []
            for pname in ("LeafN", "CrownN"):
                p = u.CustomInput()
                p.set_editor_property("input_name", pname)
                n_pins.append(p)
            blended_n = node(
                mat, "Custom", -280, 160, description="Blended leaf & spherical canopy normal",
                inputs=n_pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
                code="return normalize(lerp(LeafN, normalize(CrownN), 0.45));",
            )
            wire(norm, blended_n, "LeafN", "RGB")
            wire(crown_ts, blended_n, "CrownN")
            output(blended_n, "NORMAL")
        else:
            n_pins = []
            p = u.CustomInput()
            p.set_editor_property("input_name", "CrownN")
            n_pins.append(p)
            blended_n = node(
                mat, "Custom", -280, 160, description="Spherical canopy normal",
                inputs=n_pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
                code="return normalize(lerp(float3(0.0, 0.0, 1.0), normalize(CrownN), 0.55));",
            )
            wire(crown_ts, blended_n, "CrownN")
            output(blended_n, "NORMAL")

        # Strong warm-green backlit sunlight transmission (MSM_TWO_SIDED_FOLIAGE)
        sub_pins = []
        p_col = u.CustomInput()
        p_col.set_editor_property("input_name", "Col")
        sub_pins.append(p_col)
        sub = node(
            mat, "Custom", -420, 320, description="Sunlit foliage subsurface transmission",
            inputs=sub_pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code="return (Col * 1.65 + float3(0.022, 0.036, 0.010)) * float3(0.82, 1.00, 0.42);",
        )
        wire(leaf_col, sub, "Col")
        output(sub, "SUBSURFACE_COLOR")

        output(node(mat, "ScalarParameter", -420, 440, parameter_name="Roughness", default_value=0.66), "ROUGHNESS")
        output(node(mat, "ScalarParameter", -420, 540, parameter_name="Specular", default_value=0.28), "SPECULAR")

        edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
        edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
        assert assets.save_loaded_asset(mat, False)
        u.log("Upgraded foliage material " + mat_name)


def main():
    if os.getenv("INFIELD_LEAVES_ONLY") == "1":
        upgrade_parkland_leaf_materials()
        u.log("Parkland 3D foliage materials upgraded.")
        return
    parent = build_base_infield_material()
    instances = build_infield_instances(parent)
    import_infield_meshes(instances)
    upgrade_parkland_leaf_materials()
    u.log("Silverstone infield assets and 3D tree materials ready.")


main()
