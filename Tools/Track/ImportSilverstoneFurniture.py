"""Import P1.2 FIA Silverstone furniture + P1.3 3D hedgerow Nanite StaticMeshes & materials,
and upgrade SM_BigScreen with the Silverstone GP race-day live-timing LED display.

Run after BuildSilverstoneFurniture.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/ImportSilverstoneFurniture.py
"""

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "Saved" / "SilverstoneFurniture"
DEST = "/Game/Track/Furniture"
INFIELD_DEST = "/Game/Track/Infield"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary
WRAP = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS


def import_texture(png_name: str, dest_folder: str, srgb: bool = True):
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


def make_solid_mat(name, rgb, rough, metal, spec=0.45, emis=(0.0, 0.0, 0.0), detail_norm=None, tile_m=1.2):
    mat = new_material(DEST, name)
    mat.set_editor_property("two_sided", False)
    c = node(mat, "Constant3Vector", -420, -240, constant=u.LinearColor(*rgb, 1.0))
    out(c, "BASE_COLOR")
    out(node(mat, "Constant", -420, -60, r=rough), "ROUGHNESS")
    out(node(mat, "Constant", -420, 60, r=metal), "METALLIC")
    out(node(mat, "Constant", -420, 180, r=spec), "SPECULAR")
    if max(emis) > 0.0:
        out(node(mat, "Constant3Vector", -420, 320, constant=u.LinearColor(*emis, 1.0)), "EMISSIVE_COLOR")
    if detail_norm:
        wpos = node(mat, "WorldPosition", -980, 460)
        pin = u.CustomInput()
        pin.set_editor_property("input_name", "Pos")
        uv = node(mat, "Custom", -720, 460, description="World detail UV",
                  inputs=[pin], output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
                  code=f"return float2(Pos.x + Pos.y, Pos.z) * (0.01 / {tile_m:.3f});")
        wire(wpos, uv, "Pos")
        ns = node(mat, "TextureSample", -440, 460, texture=detail_norm,
                  sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL, sampler_source=WRAP)
        wire(uv, ns, "UVs")
        out(ns, "NORMAL")
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    return mat


def make_textured_mat(name, tex, rough=0.48, metal=0.0, spec=0.48, emissive_scale=0.0, folder=DEST):
    mat = new_material(folder, name)
    mat.set_editor_property("two_sided", False)
    ts = node(mat, "TextureSample", -560, -180, texture=tex,
              sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR, sampler_source=WRAP)
    out(ts, "BASE_COLOR", "RGB")
    out(node(mat, "Constant", -420, 40, r=rough), "ROUGHNESS")
    out(node(mat, "Constant", -420, 160, r=metal), "METALLIC")
    out(node(mat, "Constant", -420, 280, r=spec), "SPECULAR")
    if emissive_scale > 0.0:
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
        rough=0.24, metal=0.06, spec=0.55, emissive_scale=0.68, folder=INFIELD_DEST,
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
    t_bigscreen = import_texture("T_Silverstone_BigScreen", INFIELD_DEST, srgb=True)

    t_steel_n = assets.load_asset("/Game/Track/PBR/T_PBR_GalvanizedSteel_Normal")
    t_rub_n = assets.load_asset("/Game/Track/PBR/T_PBR_RubberTread_Normal")

    mat_map = {
        "GalvSteel": make_solid_mat("M_Furn_GalvSteel", (0.44, 0.46, 0.48), 0.40, 0.78, 0.60, detail_norm=t_steel_n, tile_m=1.1),
        "DarkSteel": make_solid_mat("M_Furn_DarkSteel", (0.045, 0.050, 0.058), 0.44, 0.58, 0.52, detail_norm=t_steel_n, tile_m=1.2),
        "RubberBelt": make_solid_mat("M_Furn_RubberBelt", (0.032, 0.034, 0.038), 0.88, 0.0, 0.24, detail_norm=t_rub_n, tile_m=0.80),
        "BoardEdge": make_solid_mat("M_Furn_BoardEdge", (0.14, 0.15, 0.16), 0.72, 0.0, 0.32),
        "RedAccent": make_solid_mat("M_Furn_RedAccent", (0.58, 0.04, 0.035), 0.42, 0.05, 0.50),
        "WhiteAccent": make_solid_mat("M_Furn_WhiteAccent", (0.76, 0.77, 0.74), 0.48, 0.0, 0.46),
        "RedReflector": make_solid_mat("M_Furn_RedReflector", (0.74, 0.04, 0.03), 0.20, 0.10, 0.72, emis=(0.24, 0.015, 0.01)),
        "WhiteReflector": make_solid_mat("M_Furn_WhiteReflector", (0.86, 0.88, 0.86), 0.20, 0.10, 0.72, emis=(0.20, 0.21, 0.20)),
        "StartLightRed": make_solid_mat("M_Furn_StartLightRed", (0.18, 0.015, 0.015), 0.12, 0.05, 0.75, emis=(1.65, 0.08, 0.04)),
        "DrainSump": make_solid_mat("M_Furn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10),
        "BoardFace_150": make_textured_mat("M_BrakeBoard_150", t_b150, rough=0.52, spec=0.45),
        "BoardFace_100": make_textured_mat("M_BrakeBoard_100", t_b100, rough=0.52, spec=0.45),
        "BoardFace_50": make_textured_mat("M_BrakeBoard_50", t_b50, rough=0.52, spec=0.45),
        "PitSpeed80": make_textured_mat("M_PitSpeed_80", t_speed80, rough=0.44, spec=0.50),
        "MarshalLED": make_textured_mat("M_MarshalLED_Green", t_led_green, rough=0.22, spec=0.55, emissive_scale=1.15),
        "PitMonitor": make_textured_mat("M_PitWallMonitors", t_pit_mon, rough=0.18, spec=0.60, emissive_scale=0.85),
        "HedgerowLeaf": make_hedgerow_mat(),
    }

    # Knockable brake boards stay non-Nanite (tiny ~60-tri boxes spawned with Chaos dynamic rigid bodies);
    # all static instanced trackside furniture & 3D hedgerows use Nanite ISM!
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
    ):
        import_obj(static_name, mat_map, enable_nanite=True)

    upgrade_bigscreen_display(t_bigscreen)
    u.log("All P1.2 FIA furniture, P1.3 hedgerow & BigScreen assets imported cleanly.")


if __name__ == "__main__":
    main()
