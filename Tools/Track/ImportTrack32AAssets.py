"""Headless Unreal Python commandlet: Import Track 3.2A assets & materials.

Strictly Option A (Track 3.2A ONLY):
  1. Compact 1024x1024 BC7 FIA Tarmac Markings atlas (T_PBR_FiaTarmacMarkings, ~1.33 MB VRAM)
     + M_TrackFiaMarkings translucent decal material with live TrackWetnessField (UV2) parity
     (strictly respecting Visuals 3.2A WET_PUDDLE_FAR_MIN_ROUGH = 0.40!).
  2. M_TrackTeamLivery PerInstanceCustomData[0] 8-team motorsport livery material (0 WPO,
     0 extra draw calls) assigned to PitCrew / PitCrew_B & PitEngineer / PitEngineer_B.
  3. 4 second-stance static Nanite operational human figures (*_B) + SM_ArchKit_FIA_PitGantryBoom.

Zero touches to TrackMaterialCore.py constants, MI_Arch_Skyline*, or any night luminaire assets!

Run headless AFTER BuildTrack32AMarkingsAtlas.py, BuildTrack32AArchAssets.py, and
BuildTrack32ABlenderAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -RenderOffScreen -nullrhi -nosound -unattended \
        -nop4 -nosplash -stdout -run=pythonscript -script=<abs>/Tools/Track/ImportTrack32AAssets.py
"""

from __future__ import annotations

from pathlib import Path
import sys
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
_TRACK_TOOLS_DIR = str((ROOT / "Tools" / "Track").resolve())
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)

from TrackWetnessHelper import apply_trackside_wetness  # noqa: E402
from Materials.TrackMaterialCore import (  # noqa: E402
    WET_ASPHALT_SPEC,
    WET_PUDDLE_DIST_RAMP_END_CM,
    WET_PUDDLE_DIST_RAMP_START_CM,
    WET_PUDDLE_FAR_MIN_ROUGH,
    WET_PUDDLE_MASK_HI,
    WET_PUDDLE_MASK_LO,
    WET_PUDDLE_SPEC,
)

SRC_32A = ROOT / "Saved" / "Track32AAssets"
PBR_DIR = "/Game/Track/PBR"
TRACK_DIR = "/Game/Track"
MAT_DIR = "/Game/Track/ArchKit/Materials"
MESH_DIR = "/Game/Track/ArchKit/Meshes"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary

WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS
FROM_ASSET = u.SamplerSourceMode.SSM_FROM_TEXTURE_ASSET


def node(mat, kind: str, x: int, y: int, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, pin: str, out: str = ""):
    assert edit.connect_material_expressions(a, out, b, pin)


def out(expr, prop: str, ch: str = ""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def load_mat(path_or_name: str):
    path = path_or_name if path_or_name.startswith("/Game/") else f"{MAT_DIR}/{path_or_name}"
    m = assets.load_asset(path)
    assert m, f"Missing material: {path}"
    return m


def import_fia_markings_atlas():
    """Import 1024x1024 T_PBR_FiaTarmacMarkings as compact BC7 (~1.33 MB VRAM with mips)."""
    png_path = SRC_32A / "T_PBR_FiaTarmacMarkings.png"
    assert png_path.is_file(), f"Missing markings atlas: {png_path}"
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(png_path.resolve()))
    task.set_editor_property("destination_path", PBR_DIR)
    task.set_editor_property("destination_name", "T_PBR_FiaTarmacMarkings")
    tools.import_asset_tasks([task])

    tex = assets.load_asset(f"{PBR_DIR}/T_PBR_FiaTarmacMarkings")
    assert tex, "Failed importing T_PBR_FiaTarmacMarkings"
    tex.set_editor_property("srgb", True)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_BC7)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("max_texture_size", 1024)
    assert assets.save_loaded_asset(tex, False)
    u.log("ImportTrack32AAssets: saved BC7 T_PBR_FiaTarmacMarkings (1024x1024)")
    return tex


def build_fia_markings_material(atlas_tex):
    """Build /Game/Track/M_TrackFiaMarkings translucent decal material with TrackWetnessField UV2 parity."""
    path = f"{TRACK_DIR}/M_TrackFiaMarkings"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset("M_TrackFiaMarkings", TRACK_DIR, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("two_sided", False)
    try:
        mat.set_editor_property("translucency_lighting_mode", u.TranslucencyLightingMode.TLM_SURFACE)
    except Exception:
        pass

    uv0 = node(mat, "TextureCoordinate", -1560, -260, coordinate_index=0)
    uv2 = node(mat, "TextureCoordinate", -1560, 260, coordinate_index=2)
    wpos = node(mat, "WorldPosition", -1560, 60)
    cpos = node(mat, "CameraPositionWS", -1560, 440)
    vcol = node(mat, "VertexColor", -1240, -420)

    s_atl = node(
        mat, "TextureSample", -1240, -220,
        texture=atlas_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        sampler_source=CLAMP,
    )
    wire(uv0, s_atl, "Coordinates")

    # Subtle world-space asphalt aggregate breakup reusing existing 2K asphalt ORM/Normal (0 new VRAM!)
    t_orm = assets.load_asset(f"{PBR_DIR}/T_PBR_AsphaltRunoff_ORM")
    t_nrm = assets.load_asset(f"{PBR_DIR}/T_PBR_AsphaltRunoff_Normal")
    assert t_orm and t_nrm, "Missing shared asphalt ORM/Normal textures"
    p_pos = u.CustomInput(); p_pos.set_editor_property("input_name", "Pos")
    uv_w = node(
        mat, "Custom", -1240, 40,
        description="World-space paint aggregate micro-UV",
        inputs=[p_pos],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        code="return Pos.xy * 0.01 * 0.62;",
    )
    wire(wpos, uv_w, "Pos")
    s_orm = node(mat, "TextureSample", -960, -20, texture=t_orm, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP)
    s_nrm = node(mat, "TextureSample", -960, 140, texture=t_nrm, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP)
    wire(uv_w, s_orm, "Coordinates")
    wire(uv_w, s_nrm, "Coordinates")

    # Live TrackWetnessField (UV2) + GlobalWetness + ShowroomMask
    wet_def = assets.load_asset("/Game/Rendering/T_TrackWetness_Default")
    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    assert wet_def and weather_mpc, "Missing TrackWetness default texture or MPC_TourWeather"
    s_wet = node(
        mat, "TextureSampleParameter2D", -960, 320,
        texture=wet_def,
        parameter_name="TrackWetnessField",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    wire(uv2, s_wet, "UVs")
    mpc_wet = node(mat, "CollectionParameter", -960, 480, collection=weather_mpc, parameter_name="GlobalWetness")
    mpc_show = node(mat, "CollectionParameter", -960, 580, collection=weather_mpc, parameter_name="ShowroomMask")

    def custom(x, y, desc, code, size, **sources):
        inputs = []
        for sname in sources:
            pin = u.CustomInput()
            pin.set_editor_property("input_name", sname)
            inputs.append(pin)
        expr = node(
            mat, "Custom", x, y,
            description=desc, code=code, inputs=inputs,
            output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
        )
        for sname, src in sources.items():
            n_expr, ch = src if isinstance(src, tuple) else (src, "")
            wire(n_expr, expr, sname, ch)
        return expr

    wet_eval = custom(
        -580, 360, "Track 3.2A FIA Markings TrackWetnessField evaluator",
        f"""
float outdoor = saturate(Showroom);
float dryLine = saturate(WetTex.b);
float fieldWet = saturate(WetTex.r) * (1.0 - 0.55 * dryLine) * outdoor;
float effWet = max(saturate(GlobalWet) * outdoor * 0.85, fieldWet);
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, saturate(WetTex.g) * (1.0 - 0.85 * dryLine) * outdoor);
float camDistCm = length(WPos - CamPos);
float farFade = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
return float3(effWet, puddleMask, farFade);
""",
        3, WetTex=(s_wet, "RGB"), GlobalWet=mpc_wet, Showroom=mpc_show, WPos=wpos, CamPos=cpos,
    )

    out_base = custom(
        -220, -240, "FIA Tarmac Markings weathered paint albedo + wetness",
        """
float3 col = AtlRGB * VColRGB * (0.88 + 0.18 * ORM.r);
col *= lerp(1.0, 0.64, WE.x) * lerp(1.0, 0.84, WE.y);
return max(col, 0.0);
""",
        3, AtlRGB=(s_atl, "RGB"), VColRGB=(vcol, "RGB"), ORM=(s_orm, "RGB"), WE=wet_eval,
    )
    out_alpha = custom(
        -220, -80, "FIA Tarmac Markings alpha with aggregate porosity",
        """
float chip = smoothstep(0.72, 0.96, ORM.b) * 0.18;
return saturate(AtlA * VColA * (1.0 - chip));
""",
        1, AtlA=(s_atl, "A"), VColA=(vcol, "A"), ORM=(s_orm, "RGB"),
    )
    out_rough = custom(
        -220, 60, "FIA Tarmac Markings wet roughness + Visuals 3.2A far floor",
        f"""
float dryR = clamp(0.60 + (ORM.g - 0.66) * 0.24, 0.48, 0.84);
float wetFilmR = lerp(0.18, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float puddleR = lerp(0.09, {WET_PUDDLE_FAR_MIN_ROUGH}, WE.z);
float r = lerp(dryR, wetFilmR, WE.x);
return clamp(lerp(r, puddleR, WE.y), 0.08, 0.92);
""",
        1, ORM=(s_orm, "RGB"), WE=wet_eval,
    )
    out_spec = custom(
        -220, 200, "FIA Tarmac Markings wet dielectric Fresnel specular",
        f"float s = lerp(0.42, {WET_ASPHALT_SPEC}, WE.x); return clamp(lerp(s, {WET_PUDDLE_SPEC}, WE.y), 0.14, 0.46);",
        1, WE=wet_eval,
    )
    out_norm = custom(
        -220, 340, "FIA Tarmac Markings aggregate normal (puddle-flattened)",
        """
float vis = (1.0 - smoothstep(0.06, 0.42, length(fwidth(Pos.xy) * 0.01))) * (1.0 - 0.72 * WE.y);
return normalize(float3(Nrm.xy * (0.45 * vis), 1.0));
""",
        3, Pos=wpos, Nrm=(s_nrm, "RGB"), WE=wet_eval,
    )

    out(out_base, "BASE_COLOR")
    out(out_alpha, "OPACITY")
    out(out_rough, "ROUGHNESS")
    out(out_spec, "SPECULAR")
    out(out_norm, "NORMAL")
    assert assets.save_loaded_asset(mat, False)
    u.log(f"ImportTrack32AAssets: saved {path}")
    return mat


def build_team_livery_material():
    """Build /Game/Track/ArchKit/Materials/M_TrackTeamLivery reading PerInstanceCustomData[0]
    for 8 realistic GT3 motorsport team palettes (0 WPO, 0 extra draw calls, M5 wetness!).
    """
    path = f"{MAT_DIR}/M_TrackTeamLivery"
    mat = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset("M_TrackTeamLivery", MAT_DIR, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", False)

    pcd = node(mat, "PerInstanceCustomData", -1180, -320, data_index=0)
    vcol = node(mat, "VertexColor", -1180, -140)
    wpos = node(mat, "WorldPosition", -1180, 100)

    t_orm = assets.load_asset(f"{PBR_DIR}/T_PBR_ConcreteFormwork_ORM")
    t_nrm = assets.load_asset(f"{PBR_DIR}/T_PBR_ConcreteFormwork_Normal")
    assert t_orm and t_nrm, "Missing shared detail ORM/Normal textures"

    p_pos = u.CustomInput(); p_pos.set_editor_property("input_name", "Pos")
    uv_f = node(
        mat, "Custom", -900, 100,
        description="Suit fabric micro-weave UV",
        inputs=[p_pos],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
        code="return (Pos.xy + Pos.z * 0.7) * 0.01 * 1.4;",
    )
    wire(wpos, uv_f, "Pos")
    s_orm = node(mat, "TextureSample", -640, 40, texture=t_orm, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS, sampler_source=WRAP)
    s_nrm = node(mat, "TextureSample", -640, 200, texture=t_nrm, sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP)
    wire(uv_f, s_orm, "Coordinates")
    wire(uv_f, s_nrm, "Coordinates")

    p_idx = u.CustomInput(); p_idx.set_editor_property("input_name", "LiveryIdx")
    p_ao = u.CustomInput(); p_ao.set_editor_property("input_name", "VCol")
    p_orm = u.CustomInput(); p_orm.set_editor_property("input_name", "ORM")
    livery_col = node(
        mat, "Custom", -360, -240,
        description="8-team GT3 motorsport livery palette from PerInstanceCustomData[0]",
        inputs=[p_idx, p_ao, p_orm],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
int idx = int(clamp(floor(LiveryIdx + 0.5), 0.0, 7.0));
float3 pal = float3(0.40, 0.030, 0.024); // 0: Rosso Corsa
if (idx == 1)      pal = float3(0.018, 0.140, 0.064); // 1: British Racing Green
else if (idx == 2) pal = float3(0.520, 0.510, 0.475); // 2: Weissach White
else if (idx == 3) pal = float3(0.580, 0.175, 0.016); // 3: Papaya Orange
else if (idx == 4) pal = float3(0.036, 0.220, 0.210); // 4: Silver Arrows Teal
else if (idx == 5) pal = float3(0.024, 0.064, 0.190); // 5: Bavarian Navy
else if (idx == 6) pal = float3(0.540, 0.380, 0.020); // 6: Belgian Spa Yellow
else if (idx == 7) pal = float3(0.048, 0.052, 0.060); // 7: Carbon Anthracite
float ao = lerp(0.58, 1.0, VCol.r);
return max(pal * ao * (0.90 + 0.18 * ORM.r), 0.0);
""",
    )
    wire(pcd, livery_col, "LiveryIdx")
    wire(vcol, livery_col, "VCol", "RGB")
    wire(s_orm, livery_col, "ORM", "RGB")

    p_r_orm = u.CustomInput(); p_r_orm.set_editor_property("input_name", "ORM")
    dry_r = node(
        mat, "Custom", -360, 0,
        description="Nomex race-suit fabric roughness",
        inputs=[p_r_orm],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT1,
        code="return clamp(0.72 + (ORM.g - 0.72) * 0.22, 0.58, 0.88);",
    )
    wire(s_orm, dry_r, "ORM", "RGB")
    dry_s = node(mat, "Constant", -360, 120, r=0.28)
    dry_m = node(mat, "Constant", -360, 220, r=0.0)
    out(dry_m, "METALLIC")

    p_n = u.CustomInput(); p_n.set_editor_property("input_name", "Nrm")
    dry_n = node(
        mat, "Custom", -360, 320,
        description="Subtle Nomex fabric micro-normal",
        inputs=[p_n],
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="return normalize(float3(Nrm.xy * 0.18, 1.0));",
    )
    wire(s_nrm, dry_n, "Nrm", "RGB")

    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    if weather_mpc is not None:
        apply_trackside_wetness(
            mat, weather_mpc, livery_col, dry_r, dry_s, dry_n,
            albedo_dark=0.62, sat_boost=1.08, wet_min_rough=0.38, wet_rough_scale=0.62,
            wet_spec=0.40, far_min_rough=0.44, connect_outputs=True,
        )
    else:
        out(livery_col, "BASE_COLOR")
        out(dry_r, "ROUGHNESS")
        out(dry_s, "SPECULAR")
        out(dry_n, "NORMAL")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log(f"ImportTrack32AAssets: saved {path}")
    return mat


def import_mesh(src_path: Path, mesh_name: str, mat_map: dict, *, fallback_err: float = 1.0):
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
        mesh.set_editor_property("generate_mesh_distance_field", False)
        mesh.set_editor_property("support_ray_tracing", False)
    except Exception:
        pass
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {MESH_DIR}/{mesh_name} (Nanite=True) "
        f"bounds X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def upgrade_existing_livery_slots(m_livery):
    """Bind M_TrackTeamLivery onto PitSuitRed / EngineerJacket slots of existing Track 3.1 stances A."""
    targets = [
        ("SM_ArchKit_FIA_PitCrew", "PitSuitRed"),
        ("SM_ArchKit_FIA_PitEngineer", "EngineerJacket"),
    ]
    for mesh_name, slot_key in targets:
        mesh = assets.load_asset(f"{MESH_DIR}/{mesh_name}")
        assert mesh, f"Missing existing mesh {MESH_DIR}/{mesh_name}"
        slots = mesh.get_editor_property("static_materials")
        bound = False
        for idx, slot in enumerate(slots):
            sname = str(slot.get_editor_property("material_slot_name"))
            if slot_key.lower() in sname.lower():
                mesh.set_material(idx, m_livery)
                bound = True
        assert bound, f"Slot '{slot_key}' not found on {mesh_name}"
        assert assets.save_loaded_asset(mesh, False)
        u.log(f"Upgraded {mesh_name} slot '{slot_key}' -> M_TrackTeamLivery")


def main():
    atlas_tex = import_fia_markings_atlas()
    build_fia_markings_material(atlas_tex)
    m_livery = build_team_livery_material()

    pit_mon_mat = assets.load_asset("/Game/Track/Furniture/M_PitWallMonitors") or load_mat("MI_Arch_CeilingLightEmis")
    mat_map = {
        "DarkSteel": load_mat("MI_Arch_DarkSteel"),
        "GalvSteel": load_mat("MI_Arch_GalvSteel"),
        "HazardYellow": load_mat("MI_Arch_HazardYellow"),
        "RedAccent": load_mat("MI_Arch_TecproRed"),
        "CrowdPants": load_mat("MI_Arch_CrowdPants"),
        "CrowdSkin": load_mat("MI_Arch_CrowdSkin"),
        "MarshalVest": load_mat("MI_Arch_MarshalVest"),
        "FlagYellow": load_mat("MI_Arch_FlagYellow"),
        "MediaVest": load_mat("MI_Arch_MediaVest"),
        "TelephotoWhite": load_mat("MI_Arch_TelephotoWhite"),
        "WhiteHelmet": load_mat("MI_Arch_WhiteHelmet"),
        "PitMonitor": pit_mon_mat,
        # Multi-livery PerInstanceCustomData[0] slots (8 GT3 team palettes, 0 extra draw calls!)
        "EngineerJacket": m_livery,
        "PitSuitRed": m_livery,
    }

    # Import 4 second-stance static Nanite operational human figures (0 WPO, 0 skeletal animation)
    for name in (
        "SM_ArchKit_FIA_FlagMarshal_B",
        "SM_ArchKit_FIA_Photographer_B",
        "SM_ArchKit_FIA_PitEngineer_B",
        "SM_ArchKit_FIA_PitCrew_B",
    ):
        import_mesh(SRC_32A / f"{name}.fbx", name, mat_map, fallback_err=1.0)

    # Import beveled FIA Pit Gantry Boom for Spa / Suzuka / Monza pit boxes
    import_mesh(SRC_32A / "SM_ArchKit_FIA_PitGantryBoom.obj", "SM_ArchKit_FIA_PitGantryBoom", mat_map, fallback_err=1.0)

    # Bind M_TrackTeamLivery onto existing PitCrew & PitEngineer stance A meshes too
    upgrade_existing_livery_slots(m_livery)

    u.log("ImportTrack32AAssets: all Track 3.2A assets & materials imported cleanly.")


if __name__ == "__main__":
    main()
