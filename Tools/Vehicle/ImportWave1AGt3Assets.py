"""Import all 27 normalized Wave 1A GT3 FBX static meshes (3 cars x 9 meshes) into UE 5.9,
assign all MI_<Car>_* material instances, and enforce strict geometric & slot assertions.

Run headless with UE 5.9 Python commandlet:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=Tools/Vehicle/ImportWave1AGt3Assets.py \
      -NullRHI -nosound -unattended -nosplash -nop4
"""
from pathlib import Path
import json
import os
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
asset_tools = u.AssetToolsHelpers.get_asset_tools()
assets = u.EditorAssetLibrary

CARS = [
    {
        "prefix": "MercedesAmgGT3Evo",
        "manifest": "mercedesamggt3evo_manifest.json",
        "front_w_cm": (30.8, 32.2),
        "rear_w_cm": (32.8, 34.2),
        "has_inside": False,
    },
    {
        "prefix": "BmwM4GT3",
        "manifest": "bmwm4gt3_manifest.json",
        "front_w_cm": (30.8, 32.2),
        "rear_w_cm": (32.8, 34.2),
        "has_inside": True,
    },
    {
        "prefix": "McLaren720SGT3",
        "manifest": "mclaren720sgt3_manifest.json",
        "front_w_cm": (29.8, 31.6),
        "rear_w_cm": (32.8, 34.2),
        "has_inside": False,
    },
]


def import_mesh(dest, name, fbx_file):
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
    task.set_editor_property("destination_path", dest)
    task.set_editor_property("destination_name", name)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", False)
    task.set_editor_property("options", opts)
    asset_tools.import_asset_tasks([task])
    sm = assets.load_asset(f"{dest}/{name}")
    assert sm is not None, f"Failed to import {dest}/{name}"
    return sm


def assign_materials(sm, slot_map):
    slots = list(sm.get_editor_property("static_materials"))
    assigned = []
    for i, slot in enumerate(slots):
        slot_name = str(slot.get_editor_property("material_slot_name"))
        mat = slot_map.get(slot_name)
        assert mat is not None, f"{sm.get_name()}: unmapped slot {slot_name!r}"
        try:
            sm.set_material(i, mat)
        except Exception:
            slot.set_editor_property("material_interface", mat)
            slots[i] = slot
            sm.set_editor_property("static_materials", slots)
        assigned.append(slot_name)
    return assigned


def import_car(cfg):
    prefix = cfg["prefix"]
    dest = f"/Game/Vehicle/{prefix}"
    save_dir = ROOT / "Saved" / prefix
    mesh_dir = save_dir / "Meshes"
    manifest = json.loads((save_dir / cfg["manifest"]).read_text(encoding="utf-8"))
    layout = manifest["layout"]
    shell_lo = manifest["shell_bounds_m"]["min"]
    shell_hi = manifest["shell_bounds_m"]["max"]
    origin_z_cm = layout["chassis_origin_height_cm"]

    asset_names = [
        f"SM_{prefix}_Shell",
        f"SM_{prefix}_WheelFL", f"SM_{prefix}_WheelFR",
        f"SM_{prefix}_WheelRL", f"SM_{prefix}_WheelRR",
        f"SM_{prefix}_BrakeFL", f"SM_{prefix}_BrakeFR",
        f"SM_{prefix}_BrakeRL", f"SM_{prefix}_BrakeRR",
    ]
    slot_materials = {
        "BODY": f"MI_{prefix}_Body",
        "CHASSIS": f"MI_{prefix}_Chassis",
        "GLASS": f"MI_{prefix}_Glass",
        "BRAKELIGHT": f"MI_{prefix}_BrakeLight",
        "INTERIOR": f"MI_{prefix}_Interior",
        "TIRE": f"MI_{prefix}_Tire",
        "WHEEL": f"MI_{prefix}_Wheel",
    }
    if cfg["has_inside"]:
        slot_materials["INSIDE"] = f"MI_{prefix}_Inside"

    slot_map = {}
    for slot, mi_name in slot_materials.items():
        mi = assets.load_asset(f"{dest}/{mi_name}")
        assert mi is not None, f"Missing material instance {dest}/{mi_name}"
        slot_map[slot] = mi

    ue_bounds = {}
    for name in asset_names:
        fbx_file = mesh_dir / f"{name}.fbx"
        assert fbx_file.is_file(), f"Missing FBX: {fbx_file}"
        sm = import_mesh(dest, name, fbx_file)
        assigned = assign_materials(sm, slot_map)
        bb = sm.get_bounding_box()
        size = bb.max - bb.min
        center = (bb.max + bb.min) * 0.5
        slots = [str(s.get_editor_property("material_slot_name")) for s in sm.get_editor_property("static_materials")]
        u.log(
            f"[ImportWave1AGt3Assets] {name}: min=({bb.min.x:.2f},{bb.min.y:.2f},{bb.min.z:.2f}) "
            f"max=({bb.max.x:.2f},{bb.max.y:.2f},{bb.max.z:.2f}) size=({size.x:.2f},{size.y:.2f},{size.z:.2f}) "
            f"ctr=({center.x:.2f},{center.y:.2f},{center.z:.2f}) slots={slots}"
        )
        assert set(assigned) == set(slots)

        if name == f"SM_{prefix}_Shell":
            exp_min_x, exp_max_x = shell_lo[0] * 100.0, shell_hi[0] * 100.0
            exp_max_y = max(abs(shell_lo[1]), abs(shell_hi[1])) * 100.0
            exp_min_z = shell_lo[2] * 100.0 - origin_z_cm
            exp_max_z = shell_hi[2] * 100.0 - origin_z_cm
            assert abs(bb.min.x - exp_min_x) < 4.0 and abs(bb.max.x - exp_max_x) < 4.0, f"{name} X mismatch"
            assert abs(bb.max.y - exp_max_y) < 4.0 and abs(bb.min.y + exp_max_y) < 4.0, f"{name} Y mismatch"
            assert abs(bb.min.z - exp_min_z) < 4.0 and abs(bb.max.z - exp_max_z) < 4.0, f"{name} Z mismatch"
            for req in ("BODY", "CHASSIS", "GLASS", "BRAKELIGHT", "INTERIOR"):
                assert req in slots, f"{name} missing slot {req}"
        elif name.startswith(f"SM_{prefix}_Wheel"):
            assert abs(center.x) < 0.25 and abs(center.y) < 0.25 and abs(center.z) < 0.25, f"{name} off-center pivot: {center}"
            assert abs(bb.max.z - 34.0) < 0.6 and abs(bb.min.z + 34.0) < 0.6, f"{name} radius mismatch: {bb.min.z}..{bb.max.z}"
            lo_w, hi_w = cfg["front_w_cm"] if name.endswith(("FL", "FR")) else cfg["rear_w_cm"]
            assert lo_w <= size.y <= hi_w, f"{name} tire width {size.y:.2f} cm out of [{lo_w}, {hi_w}]"
            assert "TIRE" in slots and "WHEEL" in slots
        elif name.startswith(f"SM_{prefix}_Brake"):
            assert size.x < 46.0 and size.z < 46.0 and size.y < 34.0, f"{name} unexpected brake bounds: {size}"
            assert "WHEEL" in slots

        assert assets.save_loaded_asset(sm, False), f"Failed saving {dest}/{name}"
        ue_bounds[name] = {
            "min_cm": [round(bb.min.x, 2), round(bb.min.y, 2), round(bb.min.z, 2)],
            "max_cm": [round(bb.max.x, 2), round(bb.max.y, 2), round(bb.max.z, 2)],
            "size_cm": [round(size.x, 2), round(size.y, 2), round(size.z, 2)],
            "center_cm": [round(center.x, 2), round(center.y, 2), round(center.z, 2)],
            "slots": slots,
        }

    (save_dir / "ue_import_bounds.json").write_text(json.dumps(ue_bounds, indent=2) + "\n", encoding="utf-8")
    u.log(f"[ImportWave1AGt3Assets] Verified & saved all 9 meshes for {prefix}.")


def main():
    only = os.getenv("WAVE1A_CAR", "").strip()
    for cfg in CARS:
        if only and cfg["prefix"].lower() != only.lower():
            continue
        import_car(cfg)
    u.log("[ImportWave1AGt3Assets] All Wave 1A GT3 static meshes imported.")


main()
