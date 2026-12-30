"""Import Track 3.0 Waves 2 & 3 Nanite StaticMeshes + Materials into /Game/Track/ArchKit/.

Run headless AFTER TrackArchMaterials.py, TrackWave3Materials.py, BuildTrack30Assets.py & BuildWave3Bamboo.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportTrack30Assets.py
"""

from __future__ import annotations

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "Track30Assets"
SRC_UNDER = ROOT / "Saved" / "Wave3Understory"
MAT_DIR = "/Game/Track/ArchKit/Materials"
MESH_DIR = "/Game/Track/ArchKit/Meshes"
PBR = "/Game/Track/PBR"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def load_mat(name: str):
    path = f"{MAT_DIR}/{name}"
    m = assets.load_asset(path)
    assert m, f"Missing material {path}; run TrackArchMaterials.py and TrackWave3Materials.py first!"
    return m


def make_mi(name: str, parent, *, vectors: dict | None = None, scalars: dict | None = None, textures: dict | None = None):
    path = f"{MAT_DIR}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, MAT_DIR, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, MAT_DIR, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    for k, v in (vectors or {}).items():
        if len(v) == 3:
            v = (v[0], v[1], v[2], 1.0)
        edit.set_material_instance_vector_parameter_value(mi, k, u.LinearColor(*v))
    for k, v in (scalars or {}).items():
        edit.set_material_instance_scalar_parameter_value(mi, k, float(v))
    for k, v in (textures or {}).items():
        if v is not None:
            edit.set_material_instance_texture_parameter_value(mi, k, v)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    u.log(f"ImportTrack30Assets: saved MI {path}")
    return mi


def ensure_track30_materials() -> dict:
    """Create lightweight MaterialInstances inheriting M_TrackArchWeatheredBase & M_TrackUnderstory."""
    weathered = load_mat("M_TrackArchWeatheredBase")
    understory = load_mat("M_TrackUnderstory")
    t_conc_n = assets.load_asset(f"{PBR}/T_PBR_ConcreteFormwork_Normal")
    t_conc_orm = assets.load_asset(f"{PBR}/T_PBR_ConcreteFormwork_ORM")
    t_corr_n = assets.load_asset(f"{PBR}/T_PBR_CorrugatedMetal_Normal")
    t_corr_orm = assets.load_asset(f"{PBR}/T_PBR_CorrugatedMetal_ORM")

    mi_timber = make_mi(
        "MI_Arch_ArdennesTimber", weathered,
        vectors={"BaseColor": (0.115, 0.068, 0.036)},
        scalars={"Roughness": 0.84, "Metallic": 0.0, "Specular": 0.24, "DetailTileM": 1.8, "NormalStrength": 0.92, "RainGrimeStrength": 0.44, "BaseSplashStrength": 0.40},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_slate = make_mi(
        "MI_Arch_ArdennesSlate", weathered,
        vectors={"BaseColor": (0.068, 0.074, 0.084)},
        scalars={"Roughness": 0.72, "Metallic": 0.04, "Specular": 0.34, "DetailTileM": 1.6, "NormalStrength": 0.96, "RainGrimeStrength": 0.48, "BaseSplashStrength": 0.20},
        textures={"DetailNormal": t_corr_n, "DetailORM": t_corr_orm},
    )
    mi_brick = make_mi(
        "MI_Arch_MonzaBrick", weathered,
        vectors={"BaseColor": (0.285, 0.145, 0.095)},
        scalars={"Roughness": 0.88, "Metallic": 0.0, "Specular": 0.22, "DetailTileM": 1.8, "NormalStrength": 1.12, "RainGrimeStrength": 0.52, "BaseSplashStrength": 0.56},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_sky_broadleaf = make_mi(
        "MI_Arch_SkylineBroadleaf", weathered,
        vectors={"BaseColor": (0.042, 0.074, 0.030)},
        scalars={"Roughness": 0.95, "Metallic": 0.0, "Specular": 0.08, "DetailTileM": 4.5, "NormalStrength": 0.55, "RainGrimeStrength": 0.18, "BaseSplashStrength": 0.12},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_sky_ardennes = make_mi(
        "MI_Arch_SkylineArdennes", weathered,
        vectors={"BaseColor": (0.028, 0.056, 0.034)},
        scalars={"Roughness": 0.96, "Metallic": 0.0, "Specular": 0.06, "DetailTileM": 12.0, "NormalStrength": 0.45, "RainGrimeStrength": 0.15, "BaseSplashStrength": 0.05},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_sky_suzuka_mtn = make_mi(
        "MI_Arch_SkylineSuzukaMtn", weathered,
        vectors={"BaseColor": (0.048, 0.074, 0.064)},
        scalars={"Roughness": 0.96, "Metallic": 0.0, "Specular": 0.06, "DetailTileM": 14.0, "NormalStrength": 0.42, "RainGrimeStrength": 0.12, "BaseSplashStrength": 0.05},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_sky_ise_bay = make_mi(
        "MI_Arch_SkylineIseBay", weathered,
        vectors={"BaseColor": (0.052, 0.095, 0.135)},
        scalars={"Roughness": 0.42, "Metallic": 0.0, "Specular": 0.48, "DetailTileM": 18.0, "NormalStrength": 0.16, "RainGrimeStrength": 0.0, "BaseSplashStrength": 0.0},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    mi_sky_brianza = make_mi(
        "MI_Arch_SkylineBrianza", weathered,
        vectors={"BaseColor": (0.058, 0.078, 0.074)},
        scalars={"Roughness": 0.96, "Metallic": 0.0, "Specular": 0.06, "DetailTileM": 14.0, "NormalStrength": 0.40, "RainGrimeStrength": 0.10, "BaseSplashStrength": 0.04},
        textures={"DetailNormal": t_conc_n, "DetailORM": t_conc_orm},
    )
    # Dedicated Japanese Moso Bamboo MI inheriting M_TrackUnderstory (fresh bamboo culm + vibrant green lance leaves!)
    make_mi(
        "MI_Understory_SuzukaBamboo", understory,
        vectors={
            "FernColorA": (0.068, 0.124, 0.032),   # Bamboo culms (B=0.05)
            "FernColorB": (0.112, 0.158, 0.042),
            "ShrubColorA": (0.034, 0.098, 0.024),  # Bamboo leaf fronds (B=0.45)
            "ShrubColorB": (0.068, 0.138, 0.034),
            "TwigBarkColor": (0.078, 0.088, 0.034),
            "LitterColorA": (0.062, 0.052, 0.026),
            "LitterColorB": (0.096, 0.074, 0.036),
            "SSSColor": (0.082, 0.145, 0.032),
        },
    )

    return {
        "Concrete": load_mat("MI_Arch_Concrete"),
        "DarkSteel": load_mat("MI_Arch_DarkSteel"),
        "GalvSteel": load_mat("MI_Arch_GalvSteel"),
        "Cladding": load_mat("MI_Arch_Cladding"),
        "RoofMetal": load_mat("MI_Arch_RoofMetal"),
        "HazardYellow": load_mat("MI_Arch_HazardYellow"),
        "CeilingLightEmis": load_mat("MI_Arch_CeilingLightEmis"),
        "FloodlightEmis": load_mat("MI_Arch_FloodlightEmis"),
        "RubberPad": load_mat("MI_Arch_RubberPad"),
        "TrimWeathered": load_mat("MI_Arch_TrimWeathered"),
        "TrimWarm": load_mat("MI_Arch_TrimWarm"),
        "ArchGlass": load_mat("MI_Spa_GlassParallax"),
        "SilverstoneGlass": load_mat("MI_Silverstone_GlassParallax"),
        "SilverstoneRed": load_mat("MI_Silverstone_RedAccent"),
        "SpaGlass": load_mat("MI_Spa_GlassParallax"),
        "SpaRed": load_mat("MI_Spa_RedAccent"),
        "SpaGabionStone": load_mat("MI_Spa_GabionStone"),
        "SuzukaBridgeConcrete": load_mat("MI_Suzuka_BridgeConcrete"),
        "SuzukaRed": load_mat("MI_Suzuka_CrimsonAccent"),
        "MonzaRosso": load_mat("MI_Monza_RossoAccent"),
        "MonzaGreen": load_mat("MI_Arch_FlagGreen"),
        "AccentRed": load_mat("MI_Arch_TecproRed"),
        "ArdennesTimber": mi_timber,
        "ArdennesSlate": mi_slate,
        "MonzaBrick": mi_brick,
        "SkylineBark": load_mat("MI_Arch_SkylineBark"),
        "SkylineBroadleaf": mi_sky_broadleaf,
        "SkylineArdennes": mi_sky_ardennes,
        "SkylineSuzukaMtn": mi_sky_suzuka_mtn,
        "SkylineIseBay": mi_sky_ise_bay,
        "SkylineBrianza": mi_sky_brianza,
    }


def import_mesh(src_path: Path, mesh_name: str, mat_map: dict, *, gen_df: bool = False, ray_tracing: bool = False, fallback_err: float = 1.0, slot0_override=None):
    assert src_path.is_file(), f"Missing mesh file: {src_path}"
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
    if slot0_override is not None:
        mesh.set_material(0, slot0_override)
    else:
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
    mat_map = ensure_track30_materials()
    specs = [
        # Wave 2 Shared & Circuit Hero Landmarks
        ("SM_ArchKit_FIA_FloodlightMast", False, False, 1.0),
        ("SM_ArchKit_FIA_PedestrianBridge", True, False, 1.0),
        ("SM_ArchKit_Silverstone_BRDCClubhouse", True, False, 1.0),
        ("SM_ArchKit_Silverstone_MaggottsStand", True, False, 1.0),
        ("SM_ArchKit_Spa_EauRougeChalet", True, False, 1.0),
        ("SM_ArchKit_Spa_PaddockTower", True, False, 1.0),
        ("SM_ArchKit_Suzuka_DunlopArch", True, False, 1.0),
        ("SM_ArchKit_Suzuka_MotopiaCoaster", False, False, 1.5),
        ("SM_ArchKit_Monza_Podium", True, False, 1.0),
        ("SM_ArchKit_Monza_ParkWall", False, False, 1.2),
        # Wave 3 Horizon Enclosure & Biome-Correct Skylines (zero DF, zero RT, zero shadow!)
        ("SM_ArchKit_Skyline_BroadleafTreeWall", False, False, 1.5),
        ("SM_ArchKit_Skyline_ArdennesRidge", False, False, 2.0),
        ("SM_ArchKit_Skyline_BelgianChalet", False, False, 1.6),
        ("SM_ArchKit_Skyline_SuzukaMountain", False, False, 2.0),
        ("SM_ArchKit_Skyline_IseBayWater", False, False, 2.5),
        ("SM_ArchKit_Skyline_SuzukaCity", False, False, 1.8),
        ("SM_ArchKit_Skyline_TechPark", False, False, 1.6),
        ("SM_ArchKit_Skyline_BrianzaRidge", False, False, 2.0),
    ]
    for name, df, rt, ferr in specs:
        import_mesh(SRC / f"{name}.obj", name, mat_map, gen_df=df, ray_tracing=rt, fallback_err=ferr)

    # Import Blender 5.3 Japanese Moso Bamboo Grove cluster!
    bamboo_mat = load_mat("MI_Understory_SuzukaBamboo")
    import_mesh(
        SRC_UNDER / "SM_ArchKit_Suzuka_BambooCluster.fbx",
        "SM_ArchKit_Suzuka_BambooCluster",
        mat_map,
        gen_df=False,
        ray_tracing=False,
        fallback_err=1.5,
        slot0_override=bamboo_mat,
    )
    u.log(f"ImportTrack30Assets: Successfully imported {len(specs) + 1} Track 3.0 Nanite meshes!")


if __name__ == "__main__":
    main()
