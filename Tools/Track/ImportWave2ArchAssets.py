"""Import Track 1.0 Wave 2 TrackArchKit Nanite StaticMeshes into /Game/Track/ArchKit/Meshes/
and bind all material slots to /Game/Track/ArchKit/Materials/MI_* created by TrackArchMaterials.py.

Run headless after TrackArchMaterials.py and BuildWave2ArchAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportWave2ArchAssets.py
"""

from __future__ import annotations

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Wave2ArchAssets"
MAT_DIR = "/Game/Track/ArchKit/Materials"
MESH_DIR = "/Game/Track/ArchKit/Meshes"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()


def load_mat(name: str):
    path = f"{MAT_DIR}/{name}"
    m = assets.load_asset(path)
    assert m, f"Missing Wave 2 material {path}; run TrackArchMaterials.py first!"
    return m


def import_obj(mesh_name: str, mat_map: dict, *, gen_df: bool = True, ray_tracing: bool = False, fallback_err: float = 1.0):
    fbx_path = SRC / f"{mesh_name}.fbx"
    obj_path = SRC / f"{mesh_name}.obj"
    src_path = fbx_path if fbx_path.is_file() else obj_path
    assert src_path.is_file(), f"Missing FBX/OBJ: {src_path}"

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
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)
    if src_path.suffix.lower() == ".fbx":
        data.vertex_color_import_option = u.VertexColorImportOption.REPLACE

    task = u.AssetImportTask()
    task.filename = str(src_path.resolve())
    task.destination_path = MESH_DIR
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{MESH_DIR}/{mesh_name}")
    assert mesh, f"Failed importing {MESH_DIR}/{mesh_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"Unmapped material slot '{sname}' on {mesh_name}"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = fallback_err
    mesh.set_editor_property("nanite_settings", ns)
    try:
        mesh.set_editor_property("generate_mesh_distance_field", gen_df)
        mesh.set_editor_property("support_ray_tracing", ray_tracing)
    except Exception:
        pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {MESH_DIR}/{mesh_name} (Nanite=True) "
        f"bounds X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def main():
    mat_map = {
        "Concrete": load_mat("MI_Arch_Concrete"),
        "DarkSteel": load_mat("MI_Arch_DarkSteel"),
        "GalvSteel": load_mat("MI_Arch_GalvSteel"),
        "Cladding": load_mat("MI_Arch_Cladding"),
        "RoofMetal": load_mat("MI_Arch_RoofMetal"),
        "HazardYellow": load_mat("MI_Arch_HazardYellow"),
        "CeilingLightEmis": load_mat("MI_Arch_CeilingLightEmis"),
        "RubberPad": load_mat("MI_Arch_RubberPad"),
        "CrowdPants": load_mat("MI_Arch_CrowdPants"),
        "CrowdSkin": load_mat("MI_Arch_CrowdSkin"),
        # Silverstone
        "HiltonFacade": load_mat("MI_Silverstone_HiltonFacade"),
        "SilverstoneGlass": load_mat("MI_Silverstone_GlassParallax"),
        "SilverstoneRed": load_mat("MI_Silverstone_RedAccent"),
        "SilverstoneSeatCharcoal": load_mat("MI_Silverstone_SeatCharcoal"),
        "SilverstoneCrowd": load_mat("MI_Silverstone_Crowd"),
        # Spa
        "SpaShaleCliff": load_mat("MI_Spa_ShaleCliff"),
        "SpaGabionStone": load_mat("MI_Spa_GabionStone"),
        "SpaRed": load_mat("MI_Spa_RedAccent"),
        "SpaCrowd": load_mat("MI_Spa_Crowd"),
        # Suzuka
        "SuzukaBridgeConcrete": load_mat("MI_Suzuka_BridgeConcrete"),
        "SuzukaRed": load_mat("MI_Suzuka_CrimsonAccent"),
        "SuzukaCrashPad": load_mat("MI_Suzuka_CrashPad"),
        "SuzukaUnderpassLight": load_mat("MI_Suzuka_UnderpassLight"),
        "SuzukaCrowd": load_mat("MI_Suzuka_Crowd"),
        # Monza
        "MonzaWBeamArmco": load_mat("MI_Monza_WBeamArmco"),
        "MonzaJerseyWall": load_mat("MI_Monza_JerseyWall"),
        "MonzaRosso": load_mat("MI_Monza_RossoAccent"),
        "MonzaCrowd": load_mat("MI_Monza_Crowd"),
    }

    specs = [
        # Silverstone
        ("SM_ArchKit_Silverstone_HiltonBalcony", True, False, 1.0),
        ("SM_ArchKit_Silverstone_WingGarageBay", True, False, 1.0),
        ("SM_ArchKit_Silverstone_PitWallShelter", False, False, 1.0),
        ("SM_ArchKit_Silverstone_GrandstandBay", True, False, 1.0),
        ("SM_ArchKit_Silverstone_SpectatorCluster", False, False, 1.5),
        # Spa
        ("SM_ArchKit_Spa_ShaleCliffA", True, False, 1.0),
        ("SM_ArchKit_Spa_ShaleCliffB", True, False, 1.0),
        ("SM_ArchKit_Spa_ShaleOutcrop", True, False, 1.0),
        ("SM_ArchKit_Spa_LeftSlopeWall", False, False, 1.0),
        ("SM_ArchKit_Spa_GabionWall", True, False, 1.0),
        ("SM_ArchKit_Spa_SlopeDrainStairs", False, False, 1.0),
        ("SM_ArchKit_Spa_SpectatorCluster", False, False, 1.5),
        # Suzuka
        ("SM_ArchKit_Suzuka_BridgeGirderTrim", True, False, 1.0),
        ("SM_ArchKit_Suzuka_BridgeBearingPier", True, False, 1.0),
        ("SM_ArchKit_Suzuka_UnderpassCrashPad", False, False, 1.0),
        ("SM_ArchKit_Suzuka_UnderpassLightStrip", False, False, 1.0),
        ("SM_ArchKit_Suzuka_SlopeRetainingWing", True, False, 1.0),
        ("SM_ArchKit_Suzuka_SpectatorCluster", False, False, 1.5),
        # Monza
        ("SM_ArchKit_Monza_ArmcoWBeam", False, False, 1.2),
        ("SM_ArchKit_Monza_JerseyWall", True, False, 1.2),
        ("SM_ArchKit_Monza_SpectatorCluster", False, False, 1.5),
    ]
    for name, df, rt, ferr in specs:
        import_obj(name, mat_map, gen_df=df, ray_tracing=rt, fallback_err=ferr)

    u.log(f"ImportWave2ArchAssets: Successfully imported {len(specs)} TrackArchKit Wave 2 Nanite meshes!")


if __name__ == "__main__":
    main()
