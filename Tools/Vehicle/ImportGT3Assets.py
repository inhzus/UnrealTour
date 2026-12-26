"""Import the 9 normalized GT3 FBX static meshes and assign GT3 materials.

Run with the UE 5.9 Python commandlet after CreateGT3Materials.py:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/ImportGT3Assets.py -nullrhi -nosound -unattended -nosplash -nop4

Imports Saved/GT3Vehicle/GT3Meshes/SM_GT3_*.fbx into /Game/Vehicle/GT3/ with
the same FBX options as ImportSableStaticMeshes.py (static mesh, normals
imported, MikkTSpace tangents, no collision, no textures/materials from FBX),
then assigns the MI_GT3_* material instances to the named slots (BODY,
CHASSIS, GLASS, BRAKELIGHT, INTERIOR, TIRE, WHEEL) and verifies bounds and
wheel pivots. The geometry transforms come from Tools/Vehicle/PrepareGT3.py.
"""
from pathlib import Path
import json
import os
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
MESH_DIR = ROOT / "Saved" / "GT3Vehicle" / "GT3Meshes"
MANIFEST = ROOT / "Saved" / "GT3Vehicle" / "gt3_manifest.json"
DEST = "/Game/Vehicle/GT3"

ASSETS = [
    "SM_GT3_Shell",
    "SM_GT3_WheelFL", "SM_GT3_WheelFR", "SM_GT3_WheelRL", "SM_GT3_WheelRR",
    "SM_GT3_BrakeFL", "SM_GT3_BrakeFR", "SM_GT3_BrakeRL", "SM_GT3_BrakeRR",
]
SLOT_MATERIALS = {
    "BODY": "MI_GT3_Body",
    "CHASSIS": "MI_GT3_Chassis",
    "GLASS": "MI_GT3_Glass",
    "BRAKELIGHT": "MI_GT3_BrakeLight",
    "INTERIOR": "MI_GT3_Interior",
    "TIRE": "MI_GT3_Tire",
    "WHEEL": "MI_GT3_Wheel",
}

asset_tools = u.AssetToolsHelpers.get_asset_tools()
assets = u.EditorAssetLibrary


def import_mesh(name, fbx_file):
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
    task.set_editor_property("destination_path", DEST)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", False)
    task.set_editor_property("options", opts)
    asset_tools.import_asset_tasks([task])
    sm = assets.load_asset(f"{DEST}/{name}")
    assert sm is not None, f"Failed to import {DEST}/{name}"
    return sm


def assign_materials(sm, slot_map):
    slots = list(sm.get_editor_property("static_materials"))
    assigned = []
    for i, slot in enumerate(slots):
        slot_name = str(slot.get_editor_property("material_slot_name"))
        mat = slot_map.get(slot_name)
        if mat is None:
            u.log(f"[ImportGT3Assets] WARNING {sm.get_name()} slot {slot_name!r} has no GT3 material")
            continue
        try:
            sm.set_material(i, mat)
        except Exception:
            slot.set_editor_property("material_interface", mat)
            slots[i] = slot
            sm.set_editor_property("static_materials", slots)
        assigned.append(slot_name)
    return assigned


def main():
    manifest = json.loads(MANIFEST.read_text(encoding="utf-8"))
    layout = manifest["layout"]
    shell_lo = manifest["shell_bounds_m"]["min"]
    shell_hi = manifest["shell_bounds_m"]["max"]
    origin_z = layout["chassis_origin_height_cm"]

    # Validate the complete export before replacing any existing mesh.
    expected = {name + ".fbx" for name in ASSETS}
    assert {asset["fbx"] for asset in manifest["assets"]} == expected
    for asset in manifest["assets"]:
        path = MESH_DIR / asset["fbx"]
        assert path.stat().st_size == asset["fbx_bytes"], f"Stale or incomplete export: {path}"

    slot_map = {}
    for slot, mi_name in SLOT_MATERIALS.items():
        mi = assets.load_asset(f"{DEST}/{mi_name}")
        assert mi is not None, f"Missing material instance {DEST}/{mi_name}; run CreateGT3Materials.py first"
        slot_map[slot] = mi

    wheels_only = os.getenv("GT3_WHEELS_ONLY") == "1"
    target_assets = [n for n in ASSETS if n.startswith("SM_GT3_Wheel")] if wheels_only else ASSETS

    for name in target_assets:
        fbx_file = MESH_DIR / f"{name}.fbx"
        assert fbx_file.is_file(), f"Missing FBX file: {fbx_file}; run PrepareGT3.py first"
        sm = import_mesh(name, fbx_file)
        assigned = assign_materials(sm, slot_map)
        bb = sm.get_bounding_box()
        size = bb.max - bb.min
        slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
        u.log(
            f"[ImportGT3Assets] {name}: min=({bb.min.x:.1f}, {bb.min.y:.1f}, {bb.min.z:.1f}) "
            f"max=({bb.max.x:.1f}, {bb.max.y:.1f}, {bb.max.z:.1f}) "
            f"size=({size.x:.1f}, {size.y:.1f}, {size.z:.1f}) slots={slots} assigned={assigned}"
        )
        assert set(assigned) == set(slots), f"{name}: not all slots received a GT3 material ({assigned} vs {slots})"

        if name == "SM_GT3_Shell":
            # Blender metres (+X forward, +Y left) -> Unreal cm (x, -y, z - 0.50 m chassis origin)
            exp_min_x, exp_max_x = shell_lo[0] * 100.0, shell_hi[0] * 100.0
            exp_max_y = max(abs(shell_lo[1]), abs(shell_hi[1])) * 100.0
            exp_min_z, exp_max_z = (shell_lo[2] - origin_z / 100) * 100.0, (shell_hi[2] - origin_z / 100) * 100.0
            assert abs(bb.min.x - exp_min_x) < 4.0 and abs(bb.max.x - exp_max_x) < 4.0, \
                f"Shell X bounds wrong: {bb.min.x:.1f}..{bb.max.x:.1f} expected {exp_min_x:.1f}..{exp_max_x:.1f}"
            assert abs(bb.max.y - exp_max_y) < 4.0 and abs(bb.min.y + exp_max_y) < 4.0, \
                f"Shell Y bounds wrong: {bb.min.y:.1f}..{bb.max.y:.1f} expected +/-{exp_max_y:.1f}"
            assert abs(bb.min.z - exp_min_z) < 4.0 and abs(bb.max.z - exp_max_z) < 4.0, \
                f"Shell Z bounds wrong: {bb.min.z:.1f}..{bb.max.z:.1f} expected {exp_min_z:.1f}..{exp_max_z:.1f}"
            for required in ("BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR"):
                assert required in slots, f"Shell missing slot {required}"
        elif name.startswith("SM_GT3_Wheel"):
            # Pivot at the hub centre; rolling radius normalized to 34 cm,
            # front slick width 30.5-32.5 cm (~31.8 cm), staggered rear ~35.8 cm.
            assert abs(bb.max.z - 34.0) < 1.2 and abs(bb.min.z + 34.0) < 1.2, f"{name} radius wrong: z {bb.min.z:.1f}..{bb.max.z:.1f}"
            assert abs(bb.max.x - 34.0) < 1.5 and abs(bb.min.x + 34.0) < 1.5, f"{name} X extent wrong: {bb.min.x:.1f}..{bb.max.x:.1f}"
            assert abs(bb.max.y) < 22.0 and abs(bb.min.y) < 22.0, f"{name} Y width too large: {bb.min.y:.1f}..{bb.max.y:.1f}"
            if name in ("SM_GT3_WheelFL", "SM_GT3_WheelFR"):
                assert 30.5 <= size.y <= 32.5, f"{name} front tire width out of FIA GT3 range: {size.y:.2f} cm"
            assert size.x > 60.0 and size.z > 60.0, f"{name} too small"
            assert "TIRE" in slots and "WHEEL" in slots, f"{name} slots {slots}"
        elif name.startswith("SM_GT3_Brake"):
            assert size.x < 45.0 and size.z < 45.0 and abs(bb.max.y) < 22.0 and abs(bb.min.y) < 22.0, \
                f"{name} unexpected bounds: {size}"
            assert "WHEEL" in slots, f"{name} slots {slots}"

        assert assets.save_loaded_asset(sm, False), f"Failed saving {DEST}/{name}"

    u.log(f"[ImportGT3Assets] Imported, materialized and verified {len(target_assets)} GT3 UStaticMesh asset(s).")
    u.log("[ImportGT3Assets] Run Tools/Vehicle/OptimizeGT3LODs.py via -ExecutePythonScript= to rebuild precision multi-LODs.")


main()
