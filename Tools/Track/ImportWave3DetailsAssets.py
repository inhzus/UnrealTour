"""Import Track 1.0 Wave 3 FIA Safety/Broadcast/Drainage/Timing/Gravel-Lip OBJ meshes
and 3 Blender 3D Opaque Nanite Forest Understory FBX meshes into /Game/Track/ArchKit/Meshes/.

Run headless AFTER TrackWave3Materials.py, BuildWave3DetailsAssets.py & BuildWave3Understory.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportWave3DetailsAssets.py
"""

from __future__ import annotations

import os
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC_FIA = ROOT / "Saved" / "Wave3DetailsAssets"
SRC_UNDER = ROOT / "Saved" / "Wave3Understory"
MAT_DIR = "/Game/Track/ArchKit/Materials"
MESH_DIR = "/Game/Track/ArchKit/Meshes"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()


def load_mat(name: str):
    path = f"{MAT_DIR}/{name}"
    m = assets.load_asset(path)
    assert m, f"Missing Wave 3 material {path}; run TrackWave3Materials.py first!"
    return m


def import_obj(mesh_name: str, mat_map: dict, *, gen_df: bool = False, ray_tracing: bool = False, fallback_err: float = 1.0):
    obj_path = SRC_FIA / f"{mesh_name}.obj"
    assert obj_path.is_file(), f"Missing OBJ: {obj_path}"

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

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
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


def import_understory_fbx(mesh_name: str, default_mat):
    fbx_path = SRC_UNDER / f"{mesh_name}.fbx"
    assert fbx_path.is_file(), f"Missing FBX: {fbx_path}"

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
    task.filename = str(fbx_path.resolve())
    task.destination_path = MESH_DIR
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{MESH_DIR}/{mesh_name}")
    assert mesh, f"Failed importing {MESH_DIR}/{mesh_name}"
    mesh.set_material(0, default_mat)
    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = True
    ns.fallback_relative_error = 1.5
    mesh.set_editor_property("nanite_settings", ns)
    try:
        mesh.set_editor_property("generate_mesh_distance_field", False)
        mesh.set_editor_property("support_ray_tracing", False)
    except Exception:
        pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported Understory {MESH_DIR}/{mesh_name} (Nanite=True, ZeroWPO) "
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
        "RubberPad": load_mat("MI_Arch_RubberPad"),
        "TecproRed": load_mat("MI_Arch_TecproRed"),
        "TecproWhite": load_mat("MI_Arch_TecproWhite"),
        "SafetyOrange": load_mat("MI_Arch_SafetyOrange"),
        "FlagGreen": load_mat("MI_Arch_FlagGreen"),
        "WindsockOrange": load_mat("MI_Arch_WindsockOrange"),
        "WindsockWhite": load_mat("MI_Arch_WindsockWhite"),
        "CastIron": load_mat("MI_Arch_CastIron"),
        "DrainTrough": load_mat("MI_Arch_DrainTrough"),
        "TimingLoopTar": load_mat("MI_Arch_TimingLoopTar"),
        "GlassLens": load_mat("MI_Arch_GlassLens"),
        "CornerSignFace": load_mat("M_TrackCornerSign"),
        "SkylineCanopy": load_mat("MI_Arch_SkylineCanopy"),
        "SkylineBark": load_mat("MI_Arch_SkylineBark"),
        "SkylineMieHill": load_mat("MI_Arch_SkylineMieHill"),
    }

    if os.environ.get("TOUR_ONLY_LIVE_CIRCUIT") == "1":
        for name, df, rt, ferr in (
            ("SM_ArchKit_FIA_WindsockMast", False, False, 1.0),
            ("SM_ArchKit_FIA_WindsockCone", False, False, 1.0),
        ):
            import_obj(name, mat_map, gen_df=df, ray_tracing=rt, fallback_err=ferr)
        u.log("ImportWave3DetailsAssets: imported WindsockMast & WindsockCone only (TOUR_ONLY_LIVE_CIRCUIT=1).")
        return

    fia_specs = [
        ("SM_ArchKit_FIA_TecproBarrier", False, False, 1.0),
        ("SM_ArchKit_FIA_TecproSingleRed", False, False, 1.0),
        ("SM_ArchKit_FIA_TecproSingleWhite", False, False, 1.0),
        ("SM_ArchKit_FIA_MarshalPost", True, False, 1.0),
        ("SM_ArchKit_FIA_TVCameraTower", True, False, 1.0),
        ("SM_ArchKit_FIA_ApexCamBox", False, False, 1.2),
        ("SM_ArchKit_FIA_Windsock", False, False, 1.0),
        ("SM_ArchKit_FIA_WindsockMast", False, False, 1.0),
        ("SM_ArchKit_FIA_WindsockCone", False, False, 1.0),
        ("SM_ArchKit_FIA_CornerSign", False, False, 1.0),
        ("SM_ArchKit_FIA_PitBollard", False, False, 1.2),
        ("SM_ArchKit_FIA_DrainageGrate", False, False, 1.2),
        ("SM_ArchKit_FIA_TimingLoopCut", False, False, 1.2),
        ("SM_ArchKit_FIA_TimingJunctionBox", False, False, 1.2),
        ("SM_ArchKit_FIA_GravelRetainingLip", False, False, 1.2),
        # Track 1.1 Wave 1: Modular 2-story Paddock Hospitality + Zero-Shadow Skyline Silhouettes
        ("SM_ArchKit_Paddock_HospitalityA", True, False, 1.0),
        ("SM_ArchKit_Paddock_HospitalityB", True, False, 1.0),
        ("SM_ArchKit_Skyline_FarTreeWall", False, False, 1.5),
        ("SM_ArchKit_Skyline_MieHill", False, False, 2.0),
        ("SM_ArchKit_Skyline_ParkPavilion", False, False, 1.5),
        ("SM_ArchKit_Skyline_AirfieldHangar", False, False, 1.5),
    ]
    for name, df, rt, ferr in fia_specs:
        import_obj(name, mat_map, gen_df=df, ray_tracing=rt, fallback_err=ferr)

    default_under = load_mat("MI_Understory_Silverstone")
    under_names = [
        "SM_ArchKit_Understory_FernClump",
        "SM_ArchKit_Understory_LowShrub",
        "SM_ArchKit_Understory_LeafLitterPad",
        "SM_ArchKit_Understory_ClusterA",
        "SM_ArchKit_Understory_ClusterB",
        "SM_ArchKit_Understory_ClusterC",
        "SM_ArchKit_Understory_SlopeSkirt",
    ]
    for uname in under_names:
        import_understory_fbx(uname, default_under)

    # Track 1.1 Wave 1: Fix Spa Les Combes BigScreen low-mip blur & unify all 4 circuits' BigScreen streaming!
    # Setting never_stream=True + lod_bias=0 keeps full 2048x1024 Mip 0 resident (~2.7 MB/circuit)
    # while keeping hardware mipmaps intact (zero aliasing/shimmer!).
    bigscreen_tex_paths = [
        "/Game/Track/Spa/Furniture/T_Spa_BigScreen",
        "/Game/Track/Suzuka/Furniture/T_Suzuka_BigScreen",
        "/Game/Track/Monza/Furniture/T_Monza_BigScreen",
        "/Game/Track/Infield/T_Silverstone_BigScreen",
        "/Game/Track/Monza/Landmarks/T_Monza_GantryBanner",
    ]
    for tpath in bigscreen_tex_paths:
        tex = assets.load_asset(tpath)
        if tex:
            tex.set_editor_property("never_stream", True)
            tex.set_editor_property("lod_bias", 0)
            tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
            assert assets.save_loaded_asset(tex, False)
            u.log(f"Track11 BigScreen streaming locked (never_stream=True, lod_bias=0): {tpath}")

    u.log(
        f"ImportWave3DetailsAssets: Successfully imported {len(fia_specs)} FIA/Paddock/Skyline meshes "
        f"+ {len(under_names)} zero-WPO understory meshes!"
    )


if __name__ == "__main__":
    main()
