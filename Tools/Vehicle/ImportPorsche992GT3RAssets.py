"""Import the 9 normalized Porsche 911 GT3 R (992) FBX static meshes into UE 5.9
and assign all MI_Porsche992GT3R_* material instances with strict geometric assertions.

Run headless with UE 5.9 Python commandlet:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/ImportPorsche992GT3RAssets.py \
      -NullRHI -nosound -unattended -nosplash -nop4
"""
from pathlib import Path
import json
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
MESH_DIR = ROOT / "Saved" / "Porsche992GT3R" / "Meshes"
MANIFEST = ROOT / "Saved" / "Porsche992GT3R" / "porsche992gt3r_manifest.json"
DEST = "/Game/Vehicle/Porsche992GT3R"

ASSETS = [
    "SM_Porsche992GT3R_Shell",
    "SM_Porsche992GT3R_WheelFL", "SM_Porsche992GT3R_WheelFR",
    "SM_Porsche992GT3R_WheelRL", "SM_Porsche992GT3R_WheelRR",
    "SM_Porsche992GT3R_BrakeFL", "SM_Porsche992GT3R_BrakeFR",
    "SM_Porsche992GT3R_BrakeRL", "SM_Porsche992GT3R_BrakeRR",
]
SLOT_MATERIALS = {
    "BODY": "MI_Porsche992GT3R_Body",
    "CHASSIS": "MI_Porsche992GT3R_Chassis",
    "GLASS": "MI_Porsche992GT3R_Glass",
    "BRAKELIGHT": "MI_Porsche992GT3R_BrakeLight",
    "INTERIOR": "MI_Porsche992GT3R_Interior",
    "TIRE": "MI_Porsche992GT3R_Tire",
    "WHEEL": "MI_Porsche992GT3R_Wheel",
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
            u.log(f"[ImportPorsche992GT3RAssets] WARNING {sm.get_name()} slot {slot_name!r} has no material")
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
    origin_z_cm = layout["chassis_origin_height_cm"]

    expected = {name + ".fbx" for name in ASSETS}
    assert {asset["fbx"] for asset in manifest["assets"]} == expected
    for asset in manifest["assets"]:
        path = MESH_DIR / asset["fbx"]
        assert path.stat().st_size == asset["fbx_bytes"], f"Stale or incomplete export: {path}"

    slot_map = {}
    for slot, mi_name in SLOT_MATERIALS.items():
        mi = assets.load_asset(f"{DEST}/{mi_name}")
        assert mi is not None, f"Missing material instance {DEST}/{mi_name}; run CreatePorsche992GT3RMaterials.py first"
        slot_map[slot] = mi

    ue_bounds = {}
    for name in ASSETS:
        fbx_file = MESH_DIR / f"{name}.fbx"
        assert fbx_file.is_file(), f"Missing FBX file: {fbx_file}"
        sm = import_mesh(name, fbx_file)
        assigned = assign_materials(sm, slot_map)
        bb = sm.get_bounding_box()
        size = bb.max - bb.min
        center = (bb.max + bb.min) * 0.5
        slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
        u.log(
            f"[ImportPorsche992GT3RAssets] {name}: min=({bb.min.x:.2f}, {bb.min.y:.2f}, {bb.min.z:.2f}) "
            f"max=({bb.max.x:.2f}, {bb.max.y:.2f}, {bb.max.z:.2f}) "
            f"size=({size.x:.2f}, {size.y:.2f}, {size.z:.2f}) ctr=({center.x:.2f}, {center.y:.2f}, {center.z:.2f}) "
            f"slots={slots}"
        )
        assert set(assigned) == set(slots), f"{name}: unassigned slots ({assigned} vs {slots})"

        if name == "SM_Porsche992GT3R_Shell":
            exp_min_x, exp_max_x = shell_lo[0] * 100.0, shell_hi[0] * 100.0
            exp_max_y = max(abs(shell_lo[1]), abs(shell_hi[1])) * 100.0
            exp_min_z = shell_lo[2] * 100.0 - origin_z_cm
            exp_max_z = shell_hi[2] * 100.0 - origin_z_cm
            assert abs(bb.min.x - exp_min_x) < 4.0 and abs(bb.max.x - exp_max_x) < 4.0, (
                f"Shell X mismatch: {bb.min.x:.1f}..{bb.max.x:.1f} vs {exp_min_x:.1f}..{exp_max_x:.1f}"
            )
            assert abs(bb.max.y - exp_max_y) < 4.0 and abs(bb.min.y + exp_max_y) < 4.0, (
                f"Shell Y mismatch: {bb.min.y:.1f}..{bb.max.y:.1f} vs +/-{exp_max_y:.1f}"
            )
            assert abs(bb.min.z - exp_min_z) < 4.0 and abs(bb.max.z - exp_max_z) < 4.0, (
                f"Shell Z mismatch: {bb.min.z:.1f}..{bb.max.z:.1f} vs {exp_min_z:.1f}..{exp_max_z:.1f}"
            )
            for required in ("BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR"):
                assert required in slots, f"Shell missing required slot {required}"
        elif name.startswith("SM_Porsche992GT3R_Wheel"):
            assert abs(center.x) < 0.2 and abs(center.y) < 0.2 and abs(center.z) < 0.2, (
                f"{name} pivot off-center: ({center.x:.3f}, {center.y:.3f}, {center.z:.3f})"
            )
            assert abs(bb.max.z - 34.0) < 0.6 and abs(bb.min.z + 34.0) < 0.6, (
                f"{name} rolling radius mismatch: z={bb.min.z:.2f}..{bb.max.z:.2f}"
            )
            assert abs(bb.max.x - 34.0) < 0.6 and abs(bb.min.x + 34.0) < 0.6, (
                f"{name} X extent mismatch: x={bb.min.x:.2f}..{bb.max.x:.2f}"
            )
            if name.endswith(("FL", "FR")):
                assert 31.2 <= size.y <= 32.4, f"{name} front slick width out of FIA range: {size.y:.2f} cm"
            else:
                assert 35.2 <= size.y <= 36.4, f"{name} rear slick width out of FIA range: {size.y:.2f} cm"
            assert "TIRE" in slots and "WHEEL" in slots, f"{name} missing TIRE/WHEEL slots: {slots}"
        elif name.startswith("SM_Porsche992GT3R_Brake"):
            assert size.x < 42.0 and size.z < 42.0 and size.y < 25.0, f"{name} unexpected brake bounds: {size}"
            assert "WHEEL" in slots, f"{name} missing WHEEL slot: {slots}"

        assert assets.save_loaded_asset(sm, False), f"Failed saving {DEST}/{name}"
        ue_bounds[name] = {
            "min_cm": [round(bb.min.x, 2), round(bb.min.y, 2), round(bb.min.z, 2)],
            "max_cm": [round(bb.max.x, 2), round(bb.max.y, 2), round(bb.max.z, 2)],
            "size_cm": [round(size.x, 2), round(size.y, 2), round(size.z, 2)],
            "center_cm": [round(center.x, 2), round(center.y, 2), round(center.z, 2)],
            "slots": slots,
        }

    (ROOT / "Saved" / "Porsche992GT3R" / "ue_import_bounds.json").write_text(
        json.dumps(ue_bounds, indent=2) + "\n", encoding="utf-8"
    )
    u.log(f"[ImportPorsche992GT3RAssets] Imported, materialized, and verified all {len(ASSETS)} static meshes.")


main()
