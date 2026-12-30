"""Import P1.2 FIA Silverstone furniture + P1.3 3D hedgerow Nanite StaticMeshes & materials,
and upgrade SM_BigScreen with the Silverstone GP race-day live-timing LED display.

Run after BuildSilverstoneFurniture.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/ImportSilverstoneFurniture.py
"""

from pathlib import Path
import sys
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "SilverstoneFurniture"
DEST = "/Game/Track/Furniture"
INFIELD_DEST = "/Game/Track/Infield"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def import_texture(png_name: str, dest_folder: str, srgb: bool = True, never_stream: bool = False):
    src_path = SRC / f"{png_name}.png"
    assert src_path.is_file(), f"Missing {src_path}"
    task = u.AssetImportTask()
    task.set_editor_property("automated", True)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("save", False)
    task.set_editor_property("filename", str(src_path.resolve()))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", png_name)
    tools.import_asset_tasks([task])
    tex = assets.load_asset(f"{dest_folder}/{png_name}")
    assert tex, f"Failed importing texture {dest_folder}/{png_name}"
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    if never_stream:
        tex.set_editor_property("never_stream", True)
        tex.set_editor_property("lod_bias", 0)
    assert assets.save_loaded_asset(tex, False)
    return tex


def new_material(folder: str, name: str):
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


def out(expr, prop, ch=""):
    assert edit.connect_material_property(expr, ch, getattr(u.MaterialProperty, "MP_" + prop))


def make_weathered_mi(
    name,
    rgb,
    rough,
    metal,
    spec=0.42,
    emis=(0.0, 0.0, 0.0),
    detail_kind="concrete",
    tile_m=2.2,
    norm_str=0.85,
    rain=0.32,
    splash=0.34,
    scuff=0.0,
    cap=0.60,
):
    """Wave 2A: Create MaterialInstanceConstant parented to /Game/Track/M_TrackArchWeathered
    (replacing flat make_solid_mat!)."""
    parent = assets.load_asset("/Game/Track/M_TrackArchWeathered")
    assert parent, "Missing /Game/Track/M_TrackArchWeathered; run CreateTrackMaterials.py first"
    path = f"{DEST}/{name}"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    if not isinstance(mi, u.MaterialInstanceConstant):
        assets.delete_asset(path)
        mi = tools.create_asset(name, DEST, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    edit.set_material_instance_parent(mi, parent)
    edit.set_material_instance_vector_parameter_value(mi, "BaseColor", u.LinearColor(*rgb, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", rough)
    edit.set_material_instance_scalar_parameter_value(mi, "Metallic", metal)
    edit.set_material_instance_scalar_parameter_value(mi, "Specular", spec)
    edit.set_material_instance_vector_parameter_value(mi, "Emissive", u.LinearColor(*emis, 1.0))
    edit.set_material_instance_scalar_parameter_value(mi, "DetailTileM", tile_m)
    edit.set_material_instance_scalar_parameter_value(mi, "NormalStrength", norm_str)
    edit.set_material_instance_scalar_parameter_value(mi, "RainGrimeStrength", rain)
    edit.set_material_instance_scalar_parameter_value(mi, "BaseSplashStrength", splash)
    edit.set_material_instance_scalar_parameter_value(mi, "TyreScuffStrength", scuff)
    edit.set_material_instance_scalar_parameter_value(mi, "AlbedoCap", cap)
    p = "/Game/Track/PBR"
    if detail_kind == "steel":
        dn, do, rb = f"{p}/T_PBR_GalvanizedSteel_Normal", f"{p}/T_PBR_GalvanizedSteel_ORM", 0.42
    elif detail_kind == "rubber":
        dn, do, rb = f"{p}/T_PBR_RubberTread_Normal", f"{p}/T_PBR_RubberTread_ORM", 0.90
    elif detail_kind == "corrug":
        dn, do, rb = f"{p}/T_PBR_CorrugatedMetal_Normal", f"{p}/T_PBR_CorrugatedMetal_ORM", 0.48
    else:
        dn, do, rb = f"{p}/T_PBR_ConcreteFormwork_Normal", f"{p}/T_PBR_ConcreteFormwork_ORM", 0.84
    det_n = assets.load_asset(dn)
    det_orm = assets.load_asset(do)
    edit.set_material_instance_scalar_parameter_value(mi, "DetailRoughBase", rb)
    if det_n:
        edit.set_material_instance_texture_parameter_value(mi, "DetailNormal", det_n)
        edit.set_material_instance_texture_parameter_value(mi, "DetailNormalMid", det_n)
    if det_orm:
        edit.set_material_instance_texture_parameter_value(mi, "DetailORM", det_orm)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    return mi


def make_catch_fence_wire_mi():
    """Shared FIA Catch-Fence Wire Mesh MaterialInstance parented directly to Silverstone's proven M_Wire!"""
    wire_parent = assets.load_asset("/Game/Track/Silverstone/M_Wire")
    wire_tex = assets.load_asset("/Game/Track/Silverstone/T_SS_8")
    assert wire_parent and wire_tex, "Missing /Game/Track/Silverstone/M_Wire or T_SS_8"
    path = "/Game/Track/MI_CatchFenceWire"
    mi = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset("MI_CatchFenceWire", "/Game/Track", u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    )
    edit.set_material_instance_parent(mi, wire_parent)
    edit.set_material_instance_texture_parameter_value(mi, "Artwork", wire_tex)
    edit.set_material_instance_scalar_parameter_value(mi, "Roughness", 0.52)
    edit.set_material_instance_scalar_parameter_value(mi, "Metallic", 0.48)
    edit.set_material_instance_scalar_parameter_value(mi, "Specular", 0.50)
    edit.set_material_instance_scalar_parameter_value(mi, "GroundAO", 0.14)
    edit.set_material_instance_scalar_parameter_value(mi, "SatScale", 0.90)
    edit.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False)
    u.log("Saved /Game/Track/MI_CatchFenceWire (parent=M_Wire, tex=T_SS_8)")
    return mi


def make_textured_mat(name, tex, rough=0.48, metal=0.0, spec=0.48, emissive_scale=0.0, dusk_emissive_boost=0.0, folder=DEST):
    mat = new_material(folder, name)
    mat.set_editor_property("two_sided", False)
    ts = node(mat, "TextureSample", -560, -180, texture=tex,
              sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR, sampler_source=WRAP)
    dry_r = node(mat, "Constant", -420, 40, r=rough)
    dry_m = node(mat, "Constant", -420, 160, r=metal)
    dry_s = node(mat, "Constant", -420, 280, r=spec)
    out(dry_m, "METALLIC")

    weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
    if weather_mpc is not None:
        apply_trackside_wetness(
            mat, weather_mpc, (ts, "RGB"), dry_r, dry_s, None,
            albedo_dark=0.72, sat_boost=1.06, wet_min_rough=0.22, wet_rough_scale=0.42,
            wet_spec=0.56, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26,
            far_min_rough=0.38, connect_outputs=True,
        )
    else:
        out(ts, "BASE_COLOR", "RGB")
        out(dry_r, "ROUGHNESS")
        out(dry_s, "SPECULAR")

    venue_mpc_path = "/Game/Track/ArchKit/Materials/MPC_TrackVenueLighting"
    venue_mpc = assets.load_asset(venue_mpc_path) if assets.does_asset_exist(venue_mpc_path) else None
    if (emissive_scale > 0.0 or dusk_emissive_boost > 0.0) and venue_mpc is not None:
        dusk_w = node(mat, "CollectionParameter", -560, 460, collection=venue_mpc, parameter_name="DuskEmissiveWeight")
        p_col = u.CustomInput(); p_col.set_editor_property("input_name", "Col")
        p_dw = u.CustomInput(); p_dw.set_editor_property("input_name", "DuskW")
        emis_expr = node(
            mat, "Custom", -220, 420,
            description="Track 3.1 Dusk/Weather-scaled signage emissive",
            inputs=[p_col, p_dw],
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
            code=f"return Col * ({emissive_scale:.4f} + {dusk_emissive_boost:.4f} * saturate(DuskW));",
        )
        wire(ts, emis_expr, "Col", "RGB")
        wire(dusk_w, emis_expr, "DuskW")
        out(emis_expr, "EMISSIVE_COLOR")
    elif emissive_scale > 0.0:
        mul = node(mat, "Multiply", -240, 400)
        wire(ts, mul, "A", "RGB")
        wire(node(mat, "Constant", -440, 460, r=emissive_scale), mul, "B")
        out(mul, "EMISSIVE_COLOR")
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    return mat


def make_hedgerow_mat():
    """British hawthorn/blackthorn countryside hedgerow Nanite foliage material (matches 2ce4a55 EV)."""
    mat = new_material(DEST, "M_Hedgerow")
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
    t_grass_b = assets.load_asset("/Game/Track/PBR/T_PBR_GrassParkland_Base")
    t_grass_n = assets.load_asset("/Game/Track/PBR/T_PBR_GrassParkland_Normal")
    assert t_grass_b and t_grass_n

    wpos = node(mat, "WorldPosition", -1180, -120)
    rand = node(mat, "PerInstanceRandom", -980, -340)
    pin_p = u.CustomInput()
    pin_p.set_editor_property("input_name", "Pos")
    uv_w = node(mat, "Custom", -920, -120, description="Hedgerow world leaf UV",
                inputs=[pin_p], output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
                code="return float2(Pos.x * 0.72 + Pos.y * 0.69, Pos.z * 1.15 + Pos.x * 0.31) * 0.0045;")
    wire(wpos, uv_w, "Pos")

    tb = node(mat, "TextureSample", -660, -160, texture=t_grass_b,
              sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR, sampler_source=WRAP)
    tn = node(mat, "TextureSample", -660, 120, texture=t_grass_n,
              sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP)
    wire(uv_w, tb, "UVs")
    wire(uv_w, tn, "UVs")

    pins = []
    for pn in ("Tex", "Rand", "Pos"):
        p = u.CustomInput()
        p.set_editor_property("input_name", pn)
        pins.append(p)
    col = node(mat, "Custom", -360, -220, description="Northamptonshire hawthorn hedgerow color",
               inputs=pins, output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
               code="""
float3 deepHedge = float3(0.032, 0.058, 0.020);
float3 midHedge  = float3(0.056, 0.084, 0.028);
float3 warmHedge = float3(0.074, 0.088, 0.034);
float3 base = lerp(deepHedge, midHedge, smoothstep(0.15, 0.75, Rand));
base = lerp(base, warmHedge, smoothstep(0.72, 0.96, Rand));
float texMod = clamp(dot(Tex, float3(0.3, 0.59, 0.11)) / 0.062, 0.65, 1.38);
// Ground-base AO darkens the bottom 45 cm where hedgerow meets pasture soil
float hAO = lerp(0.62, 1.08, saturate((Pos.z + 5.0) / 150.0));
return max(base * texMod * hAO, 0.0);
""")
    wire(tb, col, "Tex", "RGB")
    wire(rand, col, "Rand")
    wire(wpos, col, "Pos")
    out(col, "BASE_COLOR")
    out(node(mat, "Constant", -360, 20, r=0.82), "ROUGHNESS")
    out(node(mat, "Constant", -360, 140, r=0.20), "SPECULAR")
    out(tn, "NORMAL")

    p_c = u.CustomInput()
    p_c.set_editor_property("input_name", "Col")
    sss = node(mat, "Custom", -160, 320, description="Hedgerow foliage SSS",
               inputs=[p_c], output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
               code="return Col * float3(0.95, 1.25, 0.45);")
    wire(col, sss, "Col")
    out(sss, "SUBSURFACE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    return mat


def import_obj(mesh_name: str, mat_map: dict, enable_nanite: bool = True):
    obj_path = SRC / f"{mesh_name}.obj"
    assert obj_path.is_file(), f"Missing {obj_path}"
    opts = u.FbxImportUI()
    opts.import_materials = False
    opts.import_textures = False
    opts.automated_import_should_detect_type = False
    opts.mesh_type_to_import = u.FBXImportType.FBXIT_STATIC_MESH
    data = opts.static_mesh_import_data
    data.auto_generate_collision = False
    data.generate_lightmap_u_vs = False
    data.build_nanite = enable_nanite
    data.normal_import_method = u.FBXNormalImportMethod.FBXNIM_IMPORT_NORMALS
    # OBJ import in UE rotates +90 deg X unless import_rotation is zeroed cleanly;
    # UE OBJ importer assumes Y-up by default -> counter-rotate Pitch=0, Yaw=0, Roll=-90?
    # Wait: test bounds right after import to assert Z-up!
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
    task.destination_path = DEST
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{DEST}/{mesh_name}")
    assert mesh, f"Failed importing {mesh_name}"
    slots = mesh.get_editor_property("static_materials")
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        chosen = mat_map.get(sname)
        if not chosen:
            for k, v in mat_map.items():
                if k.lower() in sname.lower():
                    chosen = v
                    break
        assert chosen, f"No material match for {mesh_name} slot {sname}"
        mesh.set_material(idx, chosen)

    ns = mesh.get_editor_property("nanite_settings")
    ns.enabled = enable_nanite
    ns.fallback_relative_error = 1.0
    mesh.set_editor_property("nanite_settings", ns)
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {mesh_name} (Nanite={enable_nanite}) "
        f"bounds X=[{box.min.x:.1f}..{box.max.x:.1f}] Y=[{box.min.y:.1f}..{box.max.y:.1f}] Z=[{box.min.z:.1f}..{box.max.z:.1f}]"
    )
    return mesh


def upgrade_bigscreen_display(bigscreen_tex):
    """Replace blank solid-grey MI_Infield_Screen on SM_BigScreen with authentic Silverstone GP LED display."""
    screen_mat = make_textured_mat(
        "M_SilverstoneBigScreen", bigscreen_tex,
        rough=0.24, metal=0.06, spec=0.55, emissive_scale=0.68, dusk_emissive_boost=1.45, folder=INFIELD_DEST,
    )
    mesh = assets.load_asset(f"{INFIELD_DEST}/SM_BigScreen")
    assert mesh, "Missing /Game/Track/Infield/SM_BigScreen"
    slots = mesh.get_editor_property("static_materials")
    replaced = 0
    for idx, slot in enumerate(slots):
        sname = str(slot.get_editor_property("material_slot_name"))
        if "screen" in sname.lower():
            mesh.set_material(idx, screen_mat)
            replaced += 1
    assert replaced > 0, "Could not find Screen slot on SM_BigScreen"
    assert assets.save_loaded_asset(mesh, False)
    u.log(f"Upgraded SM_BigScreen ({replaced} Screen slot(s) -> M_SilverstoneBigScreen)")


def main():
    t_b150 = import_texture("T_BrakeBoard_150", DEST, srgb=True)
    t_b100 = import_texture("T_BrakeBoard_100", DEST, srgb=True)
    t_b50 = import_texture("T_BrakeBoard_50", DEST, srgb=True)
    t_speed80 = import_texture("T_PitSpeed_80", DEST, srgb=True)
    t_led_green = import_texture("T_MarshalLED_Green", DEST, srgb=True)
    t_pit_mon = import_texture("T_PitWallMonitors", DEST, srgb=True)
    t_bigscreen = import_texture("T_Silverstone_BigScreen", INFIELD_DEST, srgb=True, never_stream=True)
    t_sponsor_monza = import_texture("T_SponsorBoard_Monza", DEST, srgb=True)

    m_sponsor = assets.load_asset("/Game/Track/M_SponsorBoard")
    assert m_sponsor, "Missing /Game/Track/M_SponsorBoard; run CreateTrackMaterials.py first"
    make_catch_fence_wire_mi()

    mat_map = {
        "GalvSteel": make_weathered_mi("MI_Furn_GalvSteel", (0.40, 0.42, 0.44), 0.44, 0.72, 0.54, detail_kind="steel", tile_m=1.2, norm_str=0.88, rain=0.28, splash=0.34),
        "DarkSteel": make_weathered_mi("MI_Furn_DarkSteel", (0.048, 0.052, 0.060), 0.48, 0.54, 0.48, detail_kind="steel", tile_m=1.4, norm_str=0.78, rain=0.24, splash=0.32),
        "RubberBelt": make_weathered_mi("MI_Furn_RubberBelt", (0.028, 0.030, 0.033), 0.88, 0.0, 0.24, detail_kind="rubber", tile_m=0.85, norm_str=1.18, rain=0.18, splash=0.36, scuff=0.78),
        "BoardEdge": make_weathered_mi("MI_Furn_BoardEdge", (0.14, 0.15, 0.16), 0.74, 0.0, 0.30, detail_kind="concrete", tile_m=1.6, norm_str=0.45, rain=0.22, splash=0.26),
        "RedAccent": make_weathered_mi("MI_Furn_RedAccent", (0.42, 0.038, 0.032), 0.48, 0.04, 0.44, detail_kind="steel", tile_m=1.4, norm_str=0.55, rain=0.22, splash=0.28, scuff=0.45),
        "WhiteAccent": make_weathered_mi("MI_Furn_WhiteAccent", (0.55, 0.56, 0.54), 0.54, 0.0, 0.42, detail_kind="steel", tile_m=1.4, norm_str=0.55, rain=0.26, splash=0.32, scuff=0.45),
        "RedReflector": make_weathered_mi("MI_Furn_RedReflector", (0.56, 0.04, 0.03), 0.24, 0.10, 0.68, emis=(0.24, 0.015, 0.01), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "WhiteReflector": make_weathered_mi("MI_Furn_WhiteReflector", (0.58, 0.59, 0.58), 0.24, 0.10, 0.68, emis=(0.20, 0.21, 0.20), detail_kind="steel", tile_m=1.0, norm_str=0.20, rain=0.10, splash=0.12),
        "StartLightRed": make_weathered_mi("MI_Furn_StartLightRed", (0.18, 0.015, 0.015), 0.14, 0.05, 0.72, emis=(1.65, 0.08, 0.04), detail_kind="steel", tile_m=1.0, norm_str=0.10, rain=0.0, splash=0.0),
        "DrainSump": make_weathered_mi("MI_Furn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10, detail_kind="concrete", tile_m=1.0, norm_str=0.25, rain=0.0, splash=0.0),
        "SponsorFace": m_sponsor,
        "SponsorMonzaFace": make_textured_mat("M_SponsorBoard_Monza", t_sponsor_monza, rough=0.54, spec=0.44, dusk_emissive_boost=0.20),
        "BoardFace_150": make_textured_mat("M_BrakeBoard_150", t_b150, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_100": make_textured_mat("M_BrakeBoard_100", t_b100, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "BoardFace_50": make_textured_mat("M_BrakeBoard_50", t_b50, rough=0.54, spec=0.44, dusk_emissive_boost=0.24),
        "PitSpeed80": make_textured_mat("M_PitSpeed_80", t_speed80, rough=0.46, spec=0.48, dusk_emissive_boost=0.28),
        "MarshalLED": make_textured_mat("M_MarshalLED_Green", t_led_green, rough=0.22, spec=0.55, emissive_scale=1.15, dusk_emissive_boost=1.20),
        "PitMonitor": make_textured_mat("M_PitWallMonitors", t_pit_mon, rough=0.18, spec=0.60, emissive_scale=0.85, dusk_emissive_boost=1.35),
        "HedgerowLeaf": make_hedgerow_mat(),
    }

    # Knockable brake boards stay non-Nanite (tiny ~60-tri boxes spawned with Chaos dynamic rigid bodies);
    # all static instanced trackside furniture, FIA sponsor boards & 3D hedgerows use Nanite ISM!
    import_obj("SM_BrakeBoard_150", mat_map, enable_nanite=False)
    import_obj("SM_BrakeBoard_100", mat_map, enable_nanite=False)
    import_obj("SM_BrakeBoard_50", mat_map, enable_nanite=False)

    for static_name in (
        "SM_TyreConveyorBelt",
        "SM_MarshalLEDPanel",
        "SM_PitWallStand",
        "SM_PitSpeedSign_80",
        "SM_StartLightPod",
        "SM_ArmcoPostReflector",
        "SM_DrainageGrate",
        "SM_HedgerowStrip",
        "SM_SponsorBoard_UnrealTour",
        "SM_SponsorBoard_GPSeries",
        "SM_SponsorBoard_Chrono",
        "SM_SponsorBoard_Silverstone",
        "SM_SponsorBoard_Spa",
        "SM_SponsorBoard_Suzuka",
        "SM_SponsorBoard_Monza",
    ):
        import_obj(static_name, mat_map, enable_nanite=True)

    upgrade_bigscreen_display(t_bigscreen)
    u.log("All Wave 2A FIA furniture, sponsor boards, MI_CatchFenceWire & BigScreen assets imported cleanly.")


if __name__ == "__main__":
    main()
