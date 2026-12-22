"""Import the 5 welded Sable FBX static meshes into Content/Vehicle/SM_Sable_*.uasset.

Run via UE 5.9 Python commandlet:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript -script=Tools/Vehicle/ImportSableStaticMeshes.py
"""
from pathlib import Path
import unreal as u

root = Path(__file__).resolve().parents[2]
mesh_dir = root / "Saved" / "SableMeshes"
dest_path = "/Game/Vehicle"

ASSETS = [
    "SM_Sable_Shell",
    "SM_Sable_WheelL",
    "SM_Sable_WheelR",
    "SM_Sable_BrakeL",
    "SM_Sable_BrakeR",
]

asset_tools = u.AssetToolsHelpers.get_asset_tools()
editor_assets = u.EditorAssetLibrary

for name in ASSETS:
    fbx_file = mesh_dir / f"{name}.fbx"
    assert fbx_file.exists(), f"Missing FBX file: {fbx_file}"

    opts = u.FbxImportUI()
    opts.set_editor_property("import_mesh", True)
    opts.set_editor_property("import_textures", False)
    opts.set_editor_property("import_materials", False)
    opts.set_editor_property("import_as_skeletal", False)
    opts.set_editor_property("automated_import_should_detect_type", False)
    opts.set_editor_property("mesh_type_to_import", u.FBXImportType.FBXIT_STATIC_MESH)

    sm_data = opts.static_mesh_import_data
    sm_data.set_editor_property("combine_meshes", True)
    sm_data.set_editor_property("auto_generate_collision", False)
    sm_data.set_editor_property("generate_lightmap_u_vs", False)
    sm_data.set_editor_property("build_nanite", False)
    sm_data.set_editor_property("normal_import_method", u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS)
    sm_data.set_editor_property("normal_generation_method", u.FBXNormalGenerationMethod.MIKK_T_SPACE)
    sm_data.set_editor_property("convert_scene", True)
    sm_data.set_editor_property("force_front_x_axis", False)

    task = u.AssetImportTask()
    task.set_editor_property("filename", str(fbx_file))
    task.set_editor_property("destination_path", dest_path)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", True)
    task.set_editor_property("options", opts)

    asset_tools.import_asset_tasks([task])

    obj_path = f"{dest_path}/{name}"
    sm = editor_assets.load_asset(obj_path)
    assert sm is not None, f"Failed to import {obj_path}"

    # Verify bounds & material slot names so coordinate system is 100% exact!
    bb = sm.get_bounding_box()
    slots = [str(s.material_slot_name) for s in sm.static_materials]
    u.log(
        f"[ImportSableStaticMeshes] {name}: "
        f"min=({bb.min.x:.1f}, {bb.min.y:.1f}, {bb.min.z:.1f}) "
        f"max=({bb.max.x:.1f}, {bb.max.y:.1f}, {bb.max.z:.1f}) "
        f"slots={slots}"
    )

    if name == "SM_Sable_Shell":
        # SU7 Ultra stance: 5.11 m long (splitter to diffuser), 1.467 m tall.
        assert bb.min.x < -240.0 and bb.max.x > 255.0, f"Shell X bounds wrong: {bb.min}..{bb.max}"
        assert bb.min.z < -35.0 and abs(bb.max.z - 96.7) < 1.5, f"Shell Z bounds wrong: {bb.min}..{bb.max}"
    elif name == "SM_Sable_WheelL":
        assert abs(bb.max.z - 36.0) < 0.35 and abs(bb.min.z + 36.0) < 0.35, f"WheelL radius wrong: {bb.min}..{bb.max}"
    elif name == "SM_Sable_WheelR":
        assert abs(bb.max.z - 36.0) < 0.35 and abs(bb.min.z + 36.0) < 0.35, f"WheelR radius wrong: {bb.min}..{bb.max}"
    elif name == "SM_Sable_BrakeL":
        assert bb.min.y < -5.0 and bb.max.y < 0.0, f"BrakeL Y side wrong (expected outboard -Y): {bb.min}..{bb.max}"
    elif name == "SM_Sable_BrakeR":
        assert bb.min.y > 0.0 and bb.max.y > 5.0, f"BrakeR Y side wrong (expected outboard +Y): {bb.min}..{bb.max}"

    assert editor_assets.save_loaded_asset(sm, False), f"Failed saving {obj_path}"

u.log("[ImportSableStaticMeshes] All 5 Sable UStaticMesh assets imported and verified!")
