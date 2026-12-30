"""Import/rebind Silverstone infield 3D architectural meshes onto unified Wave 2A
M_TrackArchWeathered & M_TrackGlassParallax (retiring flat M_InfieldArch!).

Run as an Unreal Python commandlet after CreateTrackMaterials.py:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Track/ImportSilverstoneInfield.py
"""
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "SilverstoneInfield"
DEST = "/Game/Track/Infield"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary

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

# Wave 2A: Calibrated FIA daylight architectural specs (white <= 0.60 linear!)
# (slot_name, base_rgb, roughness, metallic, specular, emissive_rgb, detail_kind, tile_m, norm_str, rain, splash, scuff)
MAT_SPECS = [
    ("Cladding",  (0.50, 0.51, 0.52), 0.56, 0.16, 0.44, (0.0, 0.0, 0.0),   "corrug",   2.2, 0.92, 0.42, 0.38, 0.0),
    ("DarkSteel", (0.065, 0.072, 0.082), 0.44, 0.64, 0.50, (0.0, 0.0, 0.0),"steel",    1.6, 0.84, 0.30, 0.34, 0.0),
    ("Glass",     (0.020, 0.036, 0.050), 0.07, 0.14, 0.86, (0.0, 0.0, 0.0),"glass",    1.8, 0.00, 0.00, 0.00, 0.0),
    ("Concrete",  (0.30, 0.29, 0.27), 0.86, 0.00, 0.28, (0.0, 0.0, 0.0),   "concrete", 2.8, 1.05, 0.46, 0.44, 0.25),
    ("Accent",    (0.42, 0.036, 0.030), 0.46, 0.08, 0.46, (0.0, 0.0, 0.0), "corrug",   2.0, 0.72, 0.32, 0.28, 0.0),
    ("Seating",   (0.036, 0.068, 0.145), 0.72, 0.02, 0.32, (0.0, 0.0, 0.0),"concrete", 2.2, 0.48, 0.22, 0.20, 0.0),
    ("Canopy",    (0.54, 0.55, 0.53), 0.78, 0.00, 0.26, (0.0, 0.0, 0.0),   "corrug",   2.4, 0.62, 0.38, 0.26, 0.0),
    ("Rubber",    (0.024, 0.026, 0.029), 0.88, 0.00, 0.22, (0.0, 0.0, 0.0),"rubber",   1.0, 1.05, 0.18, 0.32, 0.45),
    ("Screen",    (0.03, 0.04, 0.06), 0.24, 0.08, 0.56, (0.12, 0.18, 0.25),"steel",    1.6, 0.25, 0.12, 0.10, 0.0),
]


def load_pbr_detail(kind):
    p = "/Game/Track/PBR"
    if kind == "corrug":
        return assets.load_asset(f"{p}/T_PBR_CorrugatedMetal_Normal"), assets.load_asset(f"{p}/T_PBR_CorrugatedMetal_ORM"), 0.48
    if kind == "steel":
        return assets.load_asset(f"{p}/T_PBR_GalvanizedSteel_Normal"), assets.load_asset(f"{p}/T_PBR_GalvanizedSteel_ORM"), 0.42
    if kind == "rubber":
        return assets.load_asset(f"{p}/T_PBR_RubberTread_Normal"), assets.load_asset(f"{p}/T_PBR_RubberTread_ORM"), 0.90
    return assets.load_asset(f"{p}/T_PBR_ConcreteFormwork_Normal"), assets.load_asset(f"{p}/T_PBR_ConcreteFormwork_ORM"), 0.84


def build_infield_instances():
    arch_parent = assets.load_asset("/Game/Track/M_TrackArchWeathered")
    glass_parent = assets.load_asset("/Game/Track/M_TrackGlassParallax")
    assert arch_parent and glass_parent, "Run CreateTrackMaterials.py first"

    out = {}
    for name, rgb, rough, metal, spec, emis, dkind, tile_m, nstr, rain, splash, scuff in MAT_SPECS:
        mi_name = f"MI_Infield_{name}"
        path = f"{DEST}/{mi_name}"
        mi = (
            assets.load_asset(path)
            if assets.does_asset_exist(path)
            else tools.create_asset(mi_name, DEST, u.MaterialInstanceConstant,
                                    u.MaterialInstanceConstantFactoryNew())
        )
        if dkind == "glass":
            edit.set_material_instance_parent(mi, glass_parent)
            edit.set_material_instance_vector_parameter_value(mi, "GlassTint", u.LinearColor(*rgb, 1.0))
            edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
            edit.set_material_instance_scalar_parameter_value(mi, "InteriorLightScale", 0.24)
        else:
            det_n, det_orm, rbase = load_pbr_detail(dkind)
            edit.set_material_instance_parent(mi, arch_parent)
            edit.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*rgb, 1.0))
            edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
            edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
            edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
            edit.set_material_instance_vector_parameter_value(mi, "Emissive", u.LinearColor(*emis, 1.0))
            if name == "Screen":
                edit.set_material_instance_scalar_parameter_value(mi, "DuskEmissiveBoost", 1.5)
            edit.set_material_instance_scalar_parameter_value(mi, "DetailTileM", tile_m)
            edit.set_material_instance_scalar_parameter_value(mi, "NormalStrength", nstr)
            edit.set_material_instance_scalar_parameter_value(mi, "DetailRoughBase", rbase)
            edit.set_material_instance_scalar_parameter_value(mi, "RainGrimeStrength", rain)
            edit.set_material_instance_scalar_parameter_value(mi, "BaseSplashStrength", splash)
            edit.set_material_instance_scalar_parameter_value(mi, "TyreScuffStrength", scuff)
            if det_n:
                edit.set_material_instance_texture_parameter_value(mi, "DetailNormal", det_n)
                edit.set_material_instance_texture_parameter_value(mi, "DetailNormalMid", det_n)
            if det_orm:
                edit.set_material_instance_texture_parameter_value(mi, "DetailORM", det_orm)
        edit.update_material_instance(mi)
        assert assets.save_loaded_asset(mi, False)
        out[name] = mi
    trim_weathered = assets.load_asset("/Game/Track/ArchKit/Materials/MI_Arch_TrimWeathered")
    if trim_weathered:
        out["TrimWeathered"] = trim_weathered
    u.log("Reparented all Silverstone MI_Infield_* onto M_TrackArchWeathered & M_TrackGlassParallax")
    return out


def rebind_infield_meshes(instances):
    for name in MESHES:
        fbx = SRC / f"{name}.fbx"
        if fbx.is_file():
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
        assert mesh, f"Missing infield mesh {DEST}/{name}"
        slots = mesh.get_editor_property("static_materials")
        for idx, slot in enumerate(slots):
            slot_name = str(slot.get_editor_property("material_slot_name"))
            if name == "SM_BigScreen" and "screen" in slot_name.lower():
                bs_mat = assets.load_asset(f"{DEST}/M_SilverstoneBigScreen")
                if bs_mat:
                    mesh.set_material(idx, bs_mat)
                    continue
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
        u.log(f"Bound weathered {name} size=({bounds.max.x-bounds.min.x:.0f}, {bounds.max.y-bounds.min.y:.0f}, {bounds.max.z-bounds.min.z:.0f})cm")


def main():
    instances = build_infield_instances()
    rebind_infield_meshes(instances)
    u.log("Silverstone infield assets upgraded to M_TrackArchWeathered & M_TrackGlassParallax.")


main()
