"""Generate Wave 0 Dynamic Rain & Wet-Track base rendering assets headlessly in UE 5.9.

Creates / updates under /Game/Rendering/:
  1. MPC_TourWeather       (11 frozen scalar & vector parameters)
  2. T_TrackWetness_Default (4x4 all-zero uncompressed linear BGRA8 texture, TA_Wrap / TA_Clamp)
  3. M_TourRainVolume      (1-DC GPU toroidal WPO rain streaks, MSM_UNLIT, velocity disabled)
  4. M_TireWetSpray        (1-DC wet tire spray plume, MSM_UNLIT, velocity disabled, MPC sun/sky tint)
  5. M_PP_RainLens         (lightweight post-process rain lens drops, BlendWeight=0 when dry/Showroom)

Run strictly headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Rendering/CreateWeatherAssets.py
"""

from pathlib import Path
import struct
import zlib
import unreal as u

ASSET_DIR = "/Game/Rendering"
ROOT = Path(__file__).resolve().parents[2]
TEMP_DIR = ROOT / "Saved" / "Temp"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def ensure_dir(content_dir: str) -> None:
    if not assets.does_directory_exist(content_dir):
        assets.make_directory(content_dir)


def write_zero_rgba_png(path: Path, width: int = 4, height: int = 4) -> None:
    """Write an uncompressed-source 4x4 all-zero 8-bit RGBA PNG using Python stdlib only."""
    path.parent.mkdir(parents=True, exist_ok=True)

    def chunk(tag: bytes, data: bytes) -> bytes:
        crc = zlib.crc32(tag + data) & 0xFFFFFFFF
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", crc)

    ihdr = struct.pack(">IIBBBBB", width, height, 8, 6, 0, 0, 0)  # 8-bit RGBA
    raw_rows = b"".join(b"\x00" + (b"\x00" * (width * 4)) for _ in range(height))
    idat = zlib.compress(raw_rows, level=9)
    png = b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr) + chunk(b"IDAT", idat) + chunk(b"IEND", b"")
    path.write_bytes(png)


def create_mpc_tour_weather():
    path = f"{ASSET_DIR}/MPC_TourWeather"
    if assets.does_asset_exist(path):
        mpc = assets.load_asset(path)
    else:
        mpc = tools.create_asset(
            "MPC_TourWeather",
            ASSET_DIR,
            u.MaterialParameterCollection,
            u.MaterialParameterCollectionFactoryNew(),
        )
    assert mpc, f"Failed to create/load {path}"

    scalar_defs = [
        ("RainIntensity", 0.0),
        ("GlobalWetness", 0.0),
        ("GlobalPuddleLevel", 0.0),
        ("WeatherTime", 0.0),
        ("RainLightActive", 0.0),
        ("HeadlightBoost", 1.0),
        ("CameraFovScale", 1.0),
        ("ShowroomMask", 1.0),
    ]
    vector_defs = [
        ("WindAndCamVel", u.LinearColor(0.0, 0.0, 0.0, 0.0)),
        ("CamWorldVel", u.LinearColor(0.0, 0.0, 0.0, 1.0)),
        ("SunAndSkyTint", u.LinearColor(0.42, 0.50, 0.62, 1.0)),
    ]

    scalars = []
    for name, val in scalar_defs:
        p = u.CollectionScalarParameter()
        p.set_editor_property("parameter_name", name)
        p.set_editor_property("default_value", float(val))
        scalars.append(p)

    vectors = []
    for name, col in vector_defs:
        p = u.CollectionVectorParameter()
        p.set_editor_property("parameter_name", name)
        p.set_editor_property("default_value", col)
        vectors.append(p)

    mpc.set_editor_property("scalar_parameters", scalars)
    mpc.set_editor_property("vector_parameters", vectors)
    assert assets.save_loaded_asset(mpc, False), f"Failed saving {path}"
    u.log(f"Weather assets saved {path} ({len(scalars)} scalars, {len(vectors)} vectors)")
    return mpc


def create_default_wetness_texture():
    png_path = TEMP_DIR / "T_TrackWetness_Default.png"
    write_zero_rgba_png(png_path, 4, 4)

    task = u.AssetImportTask()
    task.filename = str(png_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_TrackWetness_Default"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    tex_path = f"{ASSET_DIR}/T_TrackWetness_Default"
    tex = assets.load_asset(tex_path)
    assert tex, f"Failed importing {tex_path}"

    # Uncompressed linear BGRA8, no mips, wrap along track (X), clamp across track (Y).
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("never_stream", True)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {tex_path}"
    u.log(f"Weather assets saved {tex_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")

    try:
        png_path.unlink(missing_ok=True)
    except OSError:
        pass
    return tex


def load_or_create_material(name: str):
    path = f"{ASSET_DIR}/{name}"
    if assets.does_asset_exist(path):
        m = assets.load_asset(path)
    else:
        m = tools.create_asset(name, ASSET_DIR, u.Material, u.MaterialFactoryNew())
    assert m, f"Failed creating material {path}"
    edit.delete_all_material_expressions(m)
    return m


def make_node(mat, kind: str, x: int, y: int, **props):
    n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for k, v in props.items():
        n.set_editor_property(k, v)
    return n


def wire(a, b, key: str, out: str = ""):
    if not edit.connect_material_expressions(a, out, b, key):
        raise ValueError(f"Bad connection: {a} ({out}) -> {b} ({key})")


def out_prop(mat, expr, prop_name: str, out: str = ""):
    if not edit.connect_material_property(expr, out, getattr(u.MaterialProperty, "MP_" + prop_name)):
        raise ValueError(f"Bad material property connection: {expr} -> MP_{prop_name}")


def mpc_param(mat, mpc, param_name: str, x: int, y: int):
    return make_node(mat, "CollectionParameter", x, y, collection=mpc, parameter_name=param_name)


def make_custom(mat, x: int, y: int, label: str, code: str, size: int, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = make_node(
        mat,
        "Custom",
        x,
        y,
        description=label,
        code=code,
        inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, f"CMOT_FLOAT{size}"),
    )
    for name, src in sources.items():
        expr, ch = src if isinstance(src, tuple) else (src, "")
        wire(expr, n, name, ch)
    return n


def create_rain_volume_material(mpc):
    """1-DC GPU toroidal vertex-wrapped rain volume material (zero TV hard-cut gap)."""
    mat = load_or_create_material("M_TourRainVolume")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1100, -400)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1100, -280)
    fov_scale = mpc_param(mat, mpc, "CameraFovScale", -1100, -160)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1100, -40)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1100, 100)
    cam_vel = mpc_param(mat, mpc, "CamWorldVel", -1100, 240)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1100, 380)

    uv0 = make_node(mat, "TextureCoordinate", -1100, 540, coordinate_index=0)
    vc = make_node(mat, "VertexColor", -1100, 680)
    wpos = make_node(mat, "WorldPosition", -1100, 820)
    campos = make_node(mat, "CameraPositionWS", -1100, 960)

    box_size_cm = make_node(mat, "ScalarParameter", -1100, 1100, parameter_name="ToroidalBoxSizeCm", default_value=1400.0)
    fall_speed_cm = make_node(mat, "ScalarParameter", -1100, 1220, parameter_name="FallSpeedCmPerSec", default_value=1100.0)

    # Pure GPU toroidal wrapping in WPO so TV hard cuts have 0-frame rain fill with 0 CPU cost.
    wpo = make_custom(
        mat,
        -460,
        420,
        "GPU toroidal rain streak world-position offset",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return float3(0.0, 0.0, -50000.0);
float box = max(BoxSize, 200.0);
float3 relVel = float3(WindCam.x, WindCam.y, -FallSpeed * 0.01) * 100.0 - CamVel.xyz * 100.0;
float3 shifted = WPos - CamPos + relVel * Time;
float3 wrapped = frac(shifted / box) * box - 0.5 * box;
return (CamPos + wrapped) - WPos;
""",
        3,
        RainInt=rain_int,
        Showroom=showroom,
        BoxSize=box_size_cm,
        FallSpeed=fall_speed_cm,
        WindCam=(wind_cam, ""),
        CamVel=(cam_vel, ""),
        WPos=wpos,
        CamPos=campos,
        Time=wx_time,
    )
    out_prop(mat, wpo, "WORLD_POSITION_OFFSET")

    emissive = make_custom(
        mat,
        -460,
        -180,
        "Unlit sky-tinted rain streak radiance",
        """
float3 baseTint = max(SunSky.rgb, float3(0.18, 0.22, 0.28));
return baseTint * lerp(0.55, 0.92, saturate(RainInt)) * saturate(Showroom);
""",
        3,
        SunSky=(sun_sky, ""),
        RainInt=rain_int,
        Showroom=showroom,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    opacity = make_custom(
        mat,
        -460,
        60,
        "Soft rain streak alpha with FOV telephoto attenuation and showroom suppression",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return 0.0;
float uEdge = 1.0 - smoothstep(0.15, 0.50, abs(UV0.x - 0.5));
float vEdge = smoothstep(0.0, 0.22, UV0.y) * (1.0 - smoothstep(0.78, 1.0, UV0.y));
float fovAtten = clamp(FovScale, 0.25, 1.0);
float perStreak = max(VC.a, 0.35);
return saturate(active * uEdge * vEdge * fovAtten * perStreak * 0.24);
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
        FovScale=fov_scale,
        VC=(vc, ""),
    )
    out_prop(mat, opacity, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainVolume"
    u.log("Weather assets saved /Game/Rendering/M_TourRainVolume")
    return mat


def create_tire_wet_spray_material(mpc):
    """Dedicated 1-DC wet tire spray plume material reading live MPC_TourWeather.SunAndSkyTint."""
    mat = load_or_create_material("M_TireWetSpray")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    vc = make_node(mat, "VertexColor", -1120, -320)
    uv0 = make_node(mat, "TextureCoordinate", -1120, -120, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 60, coordinate_index=1)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, -520)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -680)
    cam_vel = mpc_param(mat, mpc, "CamWorldVel", -1120, -840)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 260, parameter_name="DepthFadeDistance", default_value=42.0)

    emissive = make_custom(
        mat,
        -520,
        -320,
        "Live MPC sky-tinted wet tire spray mist",
        """
float2 p = (UV0 - 0.5) * 2.0;
float wisp = sin(p.x * 4.2 + UV1.x * 8.9) * cos(p.y * 4.0 - UV1.x * 5.7);
float bright = max(CamVel.a, 0.35);
float3 skyIrrad = max(SunSky.rgb, float3(0.16, 0.20, 0.26));
float selfOcc = lerp(0.82, 1.06, saturate(0.5 - p.y * 0.32 + wisp * 0.16));
return Col * skyIrrad * bright * selfOcc * saturate(Showroom);
""",
        3,
        Col=(vc, ""),
        UV0=uv0,
        UV1=uv1,
        SunSky=(sun_sky, ""),
        CamVel=(cam_vel, ""),
        Showroom=showroom,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    shape = make_custom(
        mat,
        -560,
        60,
        "Domain-warped wet tire spray wisp silhouette (PeakAlpha capped <= 0.26)",
        """
float2 p = (UV0 - 0.5) * 2.0;
float age = saturate(UV1.y);
float seed = UV1.x;
float ang = seed * 6.2831853;
float ca = cos(ang);
float sa = sin(ang);
float2 rp = float2(p.x * ca - p.y * sa, p.x * sa + p.y * ca);
float2 warp;
warp.x = sin(rp.y * 3.4 + seed * 12.1 + age * 2.1) * 0.22;
warp.y = cos(rp.x * 3.2 - seed * 9.7 + age * 1.8) * 0.22;
float2 wp = rp + warp * (0.60 + 0.50 * age);
float r = length(wp);
float f1 = sin(wp.x * 3.3 + seed * 15.7) * cos(wp.y * 3.5 - seed * 10.3);
float f2 = sin((wp.x + wp.y) * 6.4 + age * 2.8) * cos((wp.x - wp.y) * 5.9 - seed * 8.1);
float fbm = 0.60 * f1 + 0.40 * f2;
float quadSafe = 1.0 - smoothstep(0.74, 0.98, length(p));
float body = 1.0 - smoothstep(0.08, 0.86, r + fbm * (0.24 + 0.16 * age));
float softMist = pow(saturate(body), 1.40) * saturate(0.62 + 0.38 * fbm) * quadSafe;
return min(0.26, saturate(Alpha * softMist * saturate(Showroom)));
""",
        1,
        Alpha=(vc, "A"),
        UV0=uv0,
        UV1=uv1,
        Showroom=showroom,
    )

    depth_fade = make_node(mat, "DepthFade", -260, 180, fade_distance_default=42.0)
    wire(shape, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TireWetSpray"
    u.log("Weather assets saved /Game/Rendering/M_TireWetSpray")
    return mat


def create_rain_lens_pp_material(mpc):
    """Lightweight post-process rain lens droplet material (0 cost when BlendWeight == 0)."""
    mat = load_or_create_material("M_PP_RainLens")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_POST_PROCESS)
    if hasattr(u, "BlendableLocation"):
        for candidate in ("BL_SCENE_COLOR_AFTER_TONEMAPPING", "BL_AFTER_TONEMAPPING", "BL_REPLACEABLE"):
            if hasattr(u.BlendableLocation, candidate):
                mat.set_editor_property("blendable_location", getattr(u.BlendableLocation, candidate))
                break

    scene_tex = make_node(
        mat,
        "SceneTexture",
        -1120,
        -260,
        scene_texture_id=u.SceneTextureId.PPI_POST_PROCESS_INPUT0,
    )
    uv = make_node(mat, "TextureCoordinate", -1120, -40, coordinate_index=0)
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1120, 120)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1120, 240)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, 360)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1120, 480)
    lens_weight = make_node(mat, "ScalarParameter", -1120, 620, parameter_name="LensWeight", default_value=0.0)
    clear_radius = make_node(mat, "ScalarParameter", -1120, 740, parameter_name="CenterClearRadius", default_value=0.55)
    draft_spray = make_node(mat, "ScalarParameter", -1120, 860, parameter_name="DraftSprayExposure", default_value=0.0)

    pp_emissive = make_custom(
        mat,
        -420,
        -120,
        "Subtle edge-only camera rain lens mist keeping center 55% crystal clear",
        """
float eff = saturate((RainInt + DraftSpray * 0.65) * LensWeight * Showroom);
if (eff <= 1e-4) return SceneCol.rgb;
float2 c = (UV - 0.5) * 2.0;
float r = length(c);
float edgeMask = smoothstep(clamp(ClearRad, 0.35, 0.85), 1.05, r);
float speedNorm = saturate(WindCam.a / 55.0);
float2 cellUv = UV * float2(18.0, 10.0) + float2(0.0, -Time * (0.25 + 0.55 * speedNorm));
float2 gv = frac(cellUv) - 0.5;
float2 id = floor(cellUv);
float h = frac(sin(dot(id, float2(127.1, 311.7))) * 43758.5453);
float drop = (1.0 - smoothstep(0.08, 0.24, length(gv - (h - 0.5) * 0.35))) * step(0.62, h);
float veil = eff * edgeMask * (0.045 + 0.095 * drop);
float3 coolMist = float3(0.58, 0.64, 0.72);
return lerp(SceneCol.rgb, max(SceneCol.rgb, coolMist * 0.42), veil);
""",
        3,
        SceneCol=(scene_tex, "Color"),
        UV=uv,
        RainInt=rain_int,
        Time=wx_time,
        Showroom=showroom,
        WindCam=(wind_cam, ""),
        LensWeight=lens_weight,
        ClearRad=clear_radius,
        DraftSpray=draft_spray,
    )
    out_prop(mat, pp_emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_PP_RainLens"
    u.log("Weather assets saved /Game/Rendering/M_PP_RainLens")
    return mat


def main() -> None:
    ensure_dir(ASSET_DIR)
    mpc = create_mpc_tour_weather()
    create_default_wetness_texture()
    create_rain_volume_material(mpc)
    create_tire_wet_spray_material(mpc)
    create_rain_lens_pp_material(mpc)
    u.log("WAVE0 WEATHER ASSETS COMPLETE")


if __name__ == "__main__":
    main()
