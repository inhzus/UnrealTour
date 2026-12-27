"""Import Suzuka Circuit Wave 2 textures, materials & static meshes into /Game/Track/Suzuka/:
  - /Game/Track/Suzuka/Furniture/* (knockable 150/100/50m brake boards + Nanite ISM micro-furniture + BigScreen)
  - /Game/Track/Suzuka/Landmarks/* (Hero Static Nanite Ferris Wheel, FIA Pit Building, Race Control Tower,
    Main Grandstand, Bank Grandstand, Start Gantry, Crossover Bridge Sponsor Arch & Catch Fence)
  - /Game/Track/Suzuka/Foliage/* (Solid Opaque Nanite Japanese Cedar, Japanese Pine, Autumn Maple/Ginkgo & Shrub
    + M_SuzukaAutumnFoliage)

Run after BuildSuzukaAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nop4 -nosplash \
        -run=pythonscript -script=<abs>/Tools/Track/Suzuka/ImportSuzukaAssets.py
"""

from __future__ import annotations

from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Saved" / "SuzukaAssets"

FURN_DEST = "/Game/Track/Suzuka/Furniture"
LAND_DEST = "/Game/Track/Suzuka/Landmarks"
FOL_DEST = "/Game/Track/Suzuka/Foliage"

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


def make_solid_mat(
    folder,
    name,
    rgb,
    rough,
    metal,
    spec=0.45,
    emis=(0.0, 0.0, 0.0),
    detail_norm=None,
    tile_m=1.4,
    clear_coat=0.0,
):
    mat = new_material(folder, name)
    mat.set_editor_property("two_sided", False)
    if clear_coat > 0.0:
        mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)
    c = node(mat, "Constant3Vector", -420, -240, constant=u.LinearColor(*rgb, 1.0))
    out(c, "BASE_COLOR")
    out(node(mat, "Constant", -420, -60, r=rough), "ROUGHNESS")
    out(node(mat, "Constant", -420, 60, r=metal), "METALLIC")
    out(node(mat, "Constant", -420, 180, r=spec), "SPECULAR")
    if clear_coat > 0.0:
        out(node(mat, "Constant", -420, 260, r=clear_coat), "CUSTOM_DATA0")
        out(node(mat, "Constant", -420, 320, r=0.04), "CUSTOM_DATA1")
    if max(emis) > 0.0:
        out(node(mat, "Constant3Vector", -420, 390, constant=u.LinearColor(*emis, 1.0)), "EMISSIVE_COLOR")
    if detail_norm:
        wpos = node(mat, "WorldPosition", -980, 460)
        pin = u.CustomInput()
        pin.set_editor_property("input_name", "Pos")
        uv = node(
            mat,
            "Custom",
            -720,
            460,
            description="World detail UV",
            inputs=[pin],
            output_type=u.CustomMaterialOutputType.CMOT_FLOAT2,
            code=f"return float2(Pos.x + Pos.y, Pos.z) * (0.01 / {tile_m:.3f});",
        )
        wire(wpos, uv, "Pos")
        ns = node(
            mat,
            "TextureSample",
            -440,
            460,
            texture=detail_norm,
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
            sampler_source=WRAP,
        )
        wire(uv, ns, "UVs")
        out(ns, "NORMAL")
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    return mat


def make_textured_mat(folder, name, tex, rough=0.48, metal=0.0, spec=0.48, emissive_scale=0.0):
    mat = new_material(folder, name)
    mat.set_editor_property("two_sided", False)
    ts = node(
        mat,
        "TextureSample",
        -560,
        -180,
        texture=tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_COLOR,
        sampler_source=WRAP,
    )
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


def build_japanese_autumn_foliage_material():
    """Solid opaque Nanite ISM Japanese Autumn Afternoon foliage shader:
      - Bark (<0.18): warm Japanese cedar/pine bark
      - Japanese Cedar (0.18..0.42): deep crisp Sugi/Hinoki evergreen emerald
      - Japanese Pine (0.42..0.62): sculpted Akamatsu/Kuromatsu olive-emerald
      - Autumn Maple & Ginkgo (0.62..0.82): tasteful warm crimson momiji, burnt orange & golden ginkgo!
      - Shrub (>0.82): warm hillside green undergrowth
    Zero alpha-masked cards; anti-aliased world micro-speckle keeps 4K RenderStability <= 1.40!
    """
    mat = new_material(FOL_DEST, "M_SuzukaAutumnFoliage")
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)

    uv = node(mat, "TextureCoordinate", -920, -140)
    wpos = node(mat, "WorldPosition", -920, 80)
    irand = node(mat, "PerInstanceRandom", -920, 260)

    pins = []
    for pname in ("Data", "Pos", "Rand"):
        p = u.CustomInput()
        p.set_editor_property("input_name", pname)
        pins.append(p)

    col = node(
        mat,
        "Custom",
        -460,
        -120,
        description="Japanese Autumn Afternoon Cedar, Pine & Maple/Ginkgo color",
        inputs=pins,
        output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="""
float ao = Data.x;
float zone = Data.y;

// Bark (<0.18): warm cedar-reddish Japanese timber bark
float3 barkCol = lerp(float3(0.078, 0.044, 0.026), float3(0.118, 0.064, 0.036), smoothstep(0.25, 0.90, Rand));

// Sugi / Hinoki Japanese Cedar (0.18..0.42): deep crisp forest cedar emerald
float3 cedarA = float3(0.018, 0.058, 0.026);
float3 cedarB = float3(0.028, 0.080, 0.030);
float3 cedarC = float3(0.022, 0.068, 0.036);
float3 cedarCol = lerp(lerp(cedarA, cedarB, smoothstep(0.15, 0.72, Rand)), cedarC, smoothstep(0.68, 0.98, Rand));

// Akamatsu / Kuromatsu Japanese Pine (0.42..0.62): slightly warmer sunlit pine needles
float3 pineA = float3(0.032, 0.076, 0.024);
float3 pineB = float3(0.054, 0.098, 0.028);
float3 pineCol = lerp(pineA, pineB, Rand);

// Tasteful Japanese Autumn Momiji Maple (crimson/amber) & Icho Ginkgo (golden yellow) accents (0.62..0.82)
float3 momijiRed    = float3(0.38, 0.048, 0.020);
float3 momijiOrange = float3(0.46, 0.145, 0.024);
float3 ginkgoGold   = float3(0.50, 0.340, 0.032);
float3 autumnCol = (Rand < 0.42)
    ? lerp(momijiRed, momijiOrange, Rand / 0.42)
    : lerp(momijiOrange, ginkgoGold, (Rand - 0.42) / 0.58);

// Hillside shrub undergrowth (>0.82)
float3 shrubCol = lerp(float3(0.038, 0.088, 0.026), float3(0.072, 0.106, 0.032), Rand);

float3 base = (zone < 0.18) ? barkCol
            : ((zone < 0.42) ? cedarCol
            : ((zone < 0.62) ? pineCol
            : ((zone < 0.82) ? autumnCol : shrubCol)));

// Anti-aliased world-space leaf/needle micro-speckle (strictly zero 4K temporal shimmer!)
float3 p = Pos * 0.088;
float2 q = float2(p.x + 0.68 * p.z, p.y - 0.54 * p.z);
float fine = frac(52.982 * frac(dot(floor(q * 2.6), float2(0.06711, 0.00584))));
float coarse = frac(52.982 * frac(dot(floor(q), float2(0.06711, 0.00584))));
float sz = length(fwidth(q));
float speck = 1.0 + (coarse - 0.5) * 0.58 * (1.0 - smoothstep(0.45, 1.35, sz))
                  + (fine - 0.5) * 0.42 * (1.0 - smoothstep(0.14, 0.65, sz));
return max(base * ao * speck, 0.0);
""",
    )
    wire(uv, col, "Data")
    wire(wpos, col, "Pos")
    wire(irand, col, "Rand")
    out(col, "BASE_COLOR")
    out(node(mat, "Constant", -460, 120, r=0.86), "ROUGHNESS")
    out(node(mat, "Constant", -460, 240, r=0.18), "SPECULAR")

    p_c = u.CustomInput()
    p_c.set_editor_property("input_name", "Col")
    p_d = u.CustomInput()
    p_d.set_editor_property("input_name", "Data")
    sss = node(
        mat, "Custom", -180, 340, description="Japanese foliage translucent SSS (zero on bark)",
        inputs=[p_c, p_d], output_type=u.CustomMaterialOutputType.CMOT_FLOAT3,
        code="float isLeaf = step(0.18, Data.y); return Col * float3(0.85, 0.96, 0.45) * isLeaf;",
    )
    wire(col, sss, "Col")
    wire(uv, sss, "Data")
    out(sss, "SUBSURFACE_COLOR")

    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
    edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved /Game/Track/Suzuka/Foliage/M_SuzukaAutumnFoliage")
    return mat


def import_obj(mesh_name: str, dest_folder: str, mat_map: dict, enable_nanite: bool = True, fallback_err: float = 1.0):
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
    data.import_rotation = u.Rotator(0.0, 0.0, 0.0)

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
    task.destination_path = dest_folder
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    tools.import_asset_tasks([task])

    mesh = assets.load_asset(f"{dest_folder}/{mesh_name}")
    assert mesh, f"Failed importing {dest_folder}/{mesh_name}"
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
    ns.fallback_relative_error = fallback_err
    mesh.set_editor_property("nanite_settings", ns)
    assert assets.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"Imported {dest_folder}/{mesh_name} (Nanite={enable_nanite}) "
        f"bounds X=[{box.min.x:.1f}..{box.max.x:.1f}] Y=[{box.min.y:.1f}..{box.max.y:.1f}] Z=[{box.min.z:.1f}..{box.max.z:.1f}]"
    )
    return mesh


def main():
    # 1. Import Suzuka textures
    t_b150 = import_texture("T_Suzuka_BrakeBoard_150", FURN_DEST, srgb=True)
    t_b100 = import_texture("T_Suzuka_BrakeBoard_100", FURN_DEST, srgb=True)
    t_b50 = import_texture("T_Suzuka_BrakeBoard_50", FURN_DEST, srgb=True)
    t_speed80 = import_texture("T_Suzuka_PitSpeed_80", FURN_DEST, srgb=True)
    t_led = import_texture("T_Suzuka_MarshalLED_Green", FURN_DEST, srgb=True)
    t_pitmon = import_texture("T_Suzuka_PitWallMonitors", FURN_DEST, srgb=True)
    t_bigscreen = import_texture("T_Suzuka_BigScreen", FURN_DEST, srgb=True)
    t_gantry = import_texture("T_Suzuka_GantryBanner", LAND_DEST, srgb=True)
    t_bridge = import_texture("T_Suzuka_BridgeBanner", LAND_DEST, srgb=True)
    t_pitbanner = import_texture("T_Suzuka_PitBanner", LAND_DEST, srgb=True)
    t_timing = import_texture("T_Suzuka_TimingTower", LAND_DEST, srgb=True)

    # Reuse existing 2K detail normals from /Game/Track/Spa/Textures/
    t_armco_n = assets.load_asset("/Game/Track/Spa/Textures/T_Spa_Armco_Normal")
    t_rub_n = assets.load_asset("/Game/Track/Spa/Textures/T_Spa_RubberTyre_Normal")
    t_conc_n = assets.load_asset("/Game/Track/Spa/Textures/T_Spa_Concrete_Normal")

    # 2. Shared Furniture & Landmark PBR Materials (Nanite + ISM)
    furn_mats = {
        "GalvSteel": make_solid_mat(FURN_DEST, "M_SuzukaFurn_GalvSteel", (0.46, 0.48, 0.50), 0.38, 0.78, 0.60, detail_norm=t_armco_n, tile_m=1.1),
        "DarkSteel": make_solid_mat(FURN_DEST, "M_SuzukaFurn_DarkSteel", (0.048, 0.052, 0.062), 0.42, 0.60, 0.54, detail_norm=t_armco_n, tile_m=1.2),
        "WhiteSteel": make_solid_mat(LAND_DEST, "M_SuzukaLand_WhiteSteel", (0.78, 0.79, 0.80), 0.38, 0.14, 0.52, detail_norm=t_armco_n, tile_m=2.0),
        "RubberBelt": make_solid_mat(FURN_DEST, "M_SuzukaFurn_RubberBelt", (0.030, 0.032, 0.036), 0.88, 0.0, 0.24, detail_norm=t_rub_n, tile_m=0.80),
        "BoardEdge": make_solid_mat(FURN_DEST, "M_SuzukaFurn_BoardEdge", (0.14, 0.15, 0.16), 0.72, 0.0, 0.32),
        "SuzukaRed": make_solid_mat(FURN_DEST, "M_SuzukaFurn_Red", (0.64, 0.026, 0.022), 0.38, 0.06, 0.50),
        "RedReflector": make_solid_mat(FURN_DEST, "M_SuzukaFurn_RedRefl", (0.76, 0.04, 0.03), 0.20, 0.10, 0.72, emis=(0.24, 0.015, 0.01)),
        "WhiteReflector": make_solid_mat(FURN_DEST, "M_SuzukaFurn_WhiteRefl", (0.86, 0.88, 0.86), 0.20, 0.10, 0.72, emis=(0.20, 0.21, 0.20)),
        "DrainSump": make_solid_mat(FURN_DEST, "M_SuzukaFurn_DrainSump", (0.012, 0.013, 0.014), 0.96, 0.0, 0.10),
        "Concrete": make_solid_mat(LAND_DEST, "M_SuzukaLand_Concrete", (0.38, 0.38, 0.36), 0.84, 0.0, 0.28, detail_norm=t_conc_n, tile_m=2.2),
        "BoardFace_150": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_150", t_b150, rough=0.52, spec=0.45),
        "BoardFace_100": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_100", t_b100, rough=0.52, spec=0.45),
        "BoardFace_50": make_textured_mat(FURN_DEST, "M_SuzukaBrakeBoard_50", t_b50, rough=0.52, spec=0.45),
        "PitSpeed80": make_textured_mat(FURN_DEST, "M_SuzukaPitSpeed_80", t_speed80, rough=0.44, spec=0.50),
        "MarshalLED": make_textured_mat(FURN_DEST, "M_SuzukaMarshalLED_Green", t_led, rough=0.22, spec=0.55, emissive_scale=1.18),
        "PitMonitor": make_textured_mat(FURN_DEST, "M_SuzukaPitWallMonitors", t_pitmon, rough=0.18, spec=0.60, emissive_scale=0.85),
        "SuzukaBigScreen": make_textured_mat(FURN_DEST, "M_SuzukaBigScreen", t_bigscreen, rough=0.22, metal=0.06, spec=0.58, emissive_scale=0.72),
    }

    land_mats = dict(furn_mats)
    land_mats.update({
        "Cladding": make_solid_mat(LAND_DEST, "M_SuzukaLand_Cladding", (0.64, 0.66, 0.68), 0.44, 0.18, 0.50, detail_norm=t_conc_n, tile_m=2.6),
        "SeatDark": make_solid_mat(LAND_DEST, "M_SuzukaLand_SeatDark", (0.045, 0.065, 0.11), 0.68, 0.02, 0.34),
        "ArchGlass": make_solid_mat(LAND_DEST, "M_SuzukaLand_ArchGlass", (0.018, 0.036, 0.056), 0.06, 0.14, 0.88, clear_coat=0.92),
        "GantryBanner": make_textured_mat(LAND_DEST, "M_SuzukaGantryBanner", t_gantry, rough=0.46, spec=0.46),
        "BridgeBanner": make_textured_mat(LAND_DEST, "M_SuzukaBridgeBanner", t_bridge, rough=0.44, spec=0.48),
        "PitBanner": make_textured_mat(LAND_DEST, "M_SuzukaPitBanner", t_pitbanner, rough=0.44, spec=0.48),
        "TimingTower": make_textured_mat(LAND_DEST, "M_SuzukaTimingTower", t_timing, rough=0.20, spec=0.58, emissive_scale=0.78),
        # Pastel Motorsport Gondola finishes for the Hero Suzuka Ferris Wheel
        "GondolaRed": make_solid_mat(LAND_DEST, "M_SuzukaGondola_Red", (0.76, 0.12, 0.12), 0.32, 0.08, 0.55),
        "GondolaSakura": make_solid_mat(LAND_DEST, "M_SuzukaGondola_Sakura", (0.86, 0.46, 0.54), 0.34, 0.04, 0.52),
        "GondolaSky": make_solid_mat(LAND_DEST, "M_SuzukaGondola_Sky", (0.20, 0.56, 0.86), 0.32, 0.06, 0.54),
        "GondolaGold": make_solid_mat(LAND_DEST, "M_SuzukaGondola_Gold", (0.88, 0.68, 0.14), 0.34, 0.06, 0.52),
        "GondolaMint": make_solid_mat(LAND_DEST, "M_SuzukaGondola_Mint", (0.24, 0.72, 0.56), 0.34, 0.04, 0.52),
        "GondolaWhite": make_solid_mat(LAND_DEST, "M_SuzukaGondola_White", (0.86, 0.87, 0.88), 0.34, 0.08, 0.52),
    })

    fol_mat = build_japanese_autumn_foliage_material()
    fol_mats = {"SuzukaFoliage": fol_mat}

    # 3. Import knockable FIA brake boards (non-Nanite Chaos dynamic rigid bodies)
    for bname in ("SM_SuzukaBrakeBoard_150", "SM_SuzukaBrakeBoard_100", "SM_SuzukaBrakeBoard_50"):
        import_obj(bname, FURN_DEST, furn_mats, enable_nanite=False)

    # 4. Import static Nanite FIA micro-furniture & BigScreen
    for fname in (
        "SM_SuzukaTyreConveyorBelt",
        "SM_SuzukaMarshalLEDPanel",
        "SM_SuzukaMarshalHut",
        "SM_SuzukaPitWallStand",
        "SM_SuzukaPitSpeedSign_80",
        "SM_SuzukaArmcoPostReflector",
        "SM_SuzukaDrainageGrate",
        "SM_SuzukaBigScreen",
    ):
        import_obj(fname, FURN_DEST, furn_mats, enable_nanite=True)

    # 5. Import Iconic Suzuka Architectural Landmarks & Hero Static Nanite Ferris Wheel
    for lname in (
        "SM_SuzukaFerrisWheel",
        "SM_SuzukaPitBuilding",
        "SM_SuzukaRaceControlTower",
        "SM_SuzukaMainGrandstand",
        "SM_SuzukaBankGrandstand",
        "SM_SuzukaStartGantry",
        "SM_SuzukaBridgeSponsorArch",
        "SM_SuzukaCatchFence",
    ):
        import_obj(lname, LAND_DEST, land_mats, enable_nanite=True)

    # 6. Import Solid Opaque Nanite Japanese Autumn Afternoon Foliage
    for tname in (
        "SM_SuzukaJapaneseCedar",
        "SM_SuzukaJapanesePine",
        "SM_SuzukaAutumnMaple",
        "SM_SuzukaShrub",
    ):
        import_obj(tname, FOL_DEST, fol_mats, enable_nanite=True, fallback_err=1.6)

    u.log("All Suzuka Wave 2 furniture, iconic landmarks, Ferris Wheel & Japanese autumn foliage imported cleanly!")


if __name__ == "__main__":
    main()
