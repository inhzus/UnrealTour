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
import math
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
        assert mpc, f"Failed to load {path}"
        # Preserve existing parameter GUIDs so no track/vehicle material loses its CollectionParameter reference!
        existing_s = {str(p.get_editor_property("parameter_name")) for p in mpc.get_editor_property("scalar_parameters")}
        existing_v = {str(p.get_editor_property("parameter_name")) for p in mpc.get_editor_property("vector_parameters")}
        req_s = {"RainIntensity", "GlobalWetness", "GlobalPuddleLevel", "WeatherTime",
                 "RainLightActive", "HeadlightBoost", "CameraFovScale", "ShowroomMask"}
        req_v = {"WindAndCamVel", "CamWorldVel", "SunAndSkyTint"}
        if req_s.issubset(existing_s) and req_v.issubset(existing_v):
            u.log(f"Weather assets preserved existing {path} GUIDs ({len(existing_s)} scalars, {len(existing_v)} vectors)")
            return mpc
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

    # Pure GPU toroidal wrapping in WPO (Item 446 fix: split VC_RGB/VC_A & wrap by fall+wind only).
    wpo = make_custom(
        mat,
        -460,
        420,
        "GPU toroidal rain streak world-position offset (no CamVel*Time jitter)",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return float3(0.0, 0.0, -50000.0);
float box = max(BoxSize, 200.0);
float3 fallWindVel = float3(WindCam.x * 100.0, WindCam.y * 100.0, -FallSpeed);
float3 shifted = WPos - CamPos + fallWindVel * Time;
float3 wrapped = frac(shifted / box) * box - 0.5 * box;
float3 quadCenter = CamPos + wrapped;
float3 relVel = fallWindVel - CamVel.xyz * 100.0;
float relSpeed = max(length(relVel), 100.0);
float3 streakDir = relVel / relSpeed;
float3 toCam = CamPos - quadCenter;
float dist = max(length(toCam), 1.0);
float3 viewDir = toCam / dist;
float3 sideAxis = cross(streakDir, viewDir);
float sideLen = length(sideAxis);
sideAxis = (sideLen > 1e-4) ? (sideAxis / sideLen) : float3(1.0, 0.0, 0.0);
float halfW = max(0.32, dist * 0.00046);
float halfL = 22.0 * clamp(relSpeed / 1180.0, 0.85, 2.2);
float sx = (UV0.x - 0.5) * 2.0;
float sy = (UV0.y - 0.5) * 2.0;
return (quadCenter + sideAxis * (sx * halfW) + streakDir * (sy * halfL)) - WPos;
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
        UV0=uv0,
    )
    out_prop(mat, wpo, "WORLD_POSITION_OFFSET")

    emissive = make_custom(
        mat,
        -460,
        -180,
        "Unlit sky-tinted rain streak radiance",
        """
float3 baseTint = max(SunSky.rgb, float3(0.32, 0.36, 0.42));
return baseTint * lerp(1.35, 2.20, saturate(RainInt)) * saturate(Showroom);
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
        "Soft rain streak alpha (fixed VC_A pin) with FOV telephoto attenuation and showroom suppression",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 1e-4) return 0.0;
float uEdge = 1.0 - smoothstep(0.08, 0.50, abs(UV0.x - 0.5));
float vEdge = smoothstep(0.0, 0.20, UV0.y) * (1.0 - smoothstep(0.78, 1.0, UV0.y));
float fovAtten = clamp(FovScale, 0.35, 1.0);
float perStreak = max(VC_A, 0.35);
return saturate(active * uEdge * vEdge * fovAtten * perStreak * 0.22);
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
        FovScale=fov_scale,
        VC_A=(vc, "A"),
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
        "Live MPC sky-tinted wet tire spray mist + warm crimson taillight/rain-light backscatter",
        """
float2 p = (UV0 - 0.5) * 2.0;
float wisp = sin(p.x * 4.2 + UV1.x * 8.9) * cos(p.y * 4.0 - UV1.x * 5.7);
float bright = max(CamVel.a, 0.42);
float3 skyIrrad = max(SunSky.rgb, float3(0.22, 0.26, 0.32));
float selfOcc = lerp(0.82, 1.08, saturate(0.5 - p.y * 0.32 + wisp * 0.16));
// Neutral sky-lit water mist component (clamped <= 0.72 so cool sky drives albedo).
float3 baseMist = min(Col, float3(0.72, 0.72, 0.72)) * skyIrrad * bright * selfOcc;
// Self-emissive crimson taillight/FIA rain-light backscatter injected via HDR vertex color R > 0.72.
float redExcess = max(Col.r - 0.72, 0.0);
float ageFade = 1.0 - smoothstep(0.18, 0.82, saturate(UV1.y));
float3 redBackscatter = float3(1.0, 0.025, 0.015) * redExcess * ageFade * (0.95 + 0.20 * wisp) * 1.45;
return (baseMist + redBackscatter) * saturate(Showroom);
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
    """Item 446 Option A refractive edge-droplet post-process material (central ~65% crystal clear, 0 cost when dry)."""
    mat = load_or_create_material("M_PP_RainLens")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_POST_PROCESS)
    if hasattr(u, "BlendableLocation"):
        for candidate in ("BL_SCENE_COLOR_AFTER_TONEMAPPING", "BL_AFTER_TONEMAPPING", "BL_REPLACEABLE"):
            if hasattr(u.BlendableLocation, candidate):
                mat.set_editor_property("blendable_location", getattr(u.BlendableLocation, candidate))
                break

    spos = make_node(mat, "ScreenPosition", -1360, -280)
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1360, 40)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1360, 160)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1360, 280)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1360, 400)
    lens_weight = make_node(mat, "ScalarParameter", -1360, 520, parameter_name="LensWeight", default_value=0.0)
    clear_radius = make_node(mat, "ScalarParameter", -1360, 640, parameter_name="CenterClearRadius", default_value=0.65)
    draft_spray = make_node(mat, "ScalarParameter", -1360, 760, parameter_name="DraftSprayExposure", default_value=0.0)

    # Compute 2-layer procedural refractive droplet normals, edge highlights, and speed-driven streaks.
    # Returns float4(refractOffsetU, refractOffsetV, dropMask, specAndRim) so SceneTexture samples refracted pixels!
    drop_field = make_custom(
        mat,
        -900,
        80,
        "2-layer procedural refractive camera-lens droplets & speed-driven streaks (edge-only)",
        """
float eff = saturate((RainInt + DraftSpray * 0.75) * LensWeight * Showroom);
if (eff <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

float2 c = (UV - 0.5) * 2.0;
// Slightly wider horizontal aspect for 16:9 widescreen so corner & side beads frame the driving view cleanly.
float r = length(c * float2(0.95, 1.05));
float edgeMask = smoothstep(clamp(ClearRad, 0.42, 0.85), 1.06, r);
if (edgeMask <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

float speedNorm = saturate(WindCam.a / 55.0);
float2 outOff = float2(0.0, 0.0);
float dropMask = 0.0;
float highlight = 0.0;
float rimDark = 0.0;

// Layer 1: Fine realistic beaded droplets on outer camera lens edge with subtle gravity/airflow trails.
{
    float2 grid = float2(18.0, 10.5);
    float2 uv1 = UV * grid;
    float colId = floor(uv1.x);
    float colHash = frac(sin(colId * 127.1 + 31.7) * 43758.5453);
    float slideRate = (0.14 + 0.32 * speedNorm) * (0.75 + 0.5 * colHash);
    uv1.y -= Time * slideRate + colHash * 9.0;
    float2 id = floor(uv1);
    float2 gv = frac(uv1) - 0.5;
    float h1 = frac(sin(dot(id, float2(127.1, 311.7))) * 43758.5453);
    float h2 = frac(sin(dot(id, float2(269.5, 183.3))) * 43758.5453);
    float activeCell = step(0.56, h1);
    float wobbleX = sin(uv1.y * 2.4 + h2 * 6.283) * 0.12;
    float2 dropPos = float2((h1 - 0.5) * 0.48 + wobbleX, (h2 - 0.5) * 0.34);
    float2 d = gv - dropPos;
    d.y *= lerp(0.86, 0.58, speedNorm);
    float rad = lerp(0.10, 0.17, h2);
    float dist = length(d);
    float m = (1.0 - smoothstep(rad * 0.60, rad, dist)) * activeCell;
    float trail = (1.0 - smoothstep(0.0, rad * 0.38, abs(d.x)))
                * smoothstep(0.0, -0.42, d.y) * (1.0 - smoothstep(-0.42, -0.02, d.y)) * activeCell * 0.28;
    float2 normal2 = (dist > 1e-4) ? (d / rad) : float2(0.0, 0.0);
    outOff += normal2 * (m * 0.012 + trail * 0.003);
    dropMask = max(dropMask, saturate(m + trail));
    float topSpec = exp(-dot(normal2 - float2(-0.18, -0.42), normal2 - float2(-0.18, -0.42)) * 12.0) * m;
    float botCaustic = exp(-dot(normal2 - float2(0.10, 0.52), normal2 - float2(0.10, 0.52)) * 14.0) * m * 0.55;
    highlight += (topSpec + botCaustic) * 0.72;
    rimDark += smoothstep(rad * 0.68, rad * 0.95, dist) * (1.0 - smoothstep(rad * 0.95, rad * 1.10, dist)) * activeCell * 0.22;
}

// Layer 2: Micro spray droplets pushed radially outward by high-speed airflow.
{
    float2 grid2 = float2(34.0, 19.0);
    float2 radialDir = normalize(c + float2(1e-4, 1e-4));
    float2 uv2 = UV * grid2 - radialDir * (Time * (0.45 + 1.45 * speedNorm));
    float2 id2 = floor(uv2);
    float2 gv2 = frac(uv2) - 0.5;
    float h3 = frac(sin(dot(id2, float2(41.3, 289.1))) * 43758.5453);
    float h4 = frac(sin(dot(id2, float2(193.7, 97.5))) * 43758.5453);
    float active2 = step(0.62, h3);
    float2 d2 = gv2 - (float2(h3, h4) - 0.5) * 0.46;
    float rad2 = lerp(0.08, 0.14, h4);
    float dist2 = length(d2);
    float m2 = (1.0 - smoothstep(rad2 * 0.55, rad2, dist2)) * active2;
    float2 n2 = (dist2 > 1e-4) ? (d2 / rad2) : float2(0.0, 0.0);
    outOff += n2 * (m2 * 0.008);
    dropMask = max(dropMask, m2 * 0.75);
    highlight += exp(-dot(n2 - float2(-0.15, -0.40), n2 - float2(-0.15, -0.40)) * 12.0) * m2 * 0.50;
    rimDark += smoothstep(rad2 * 0.68, rad2 * 0.95, dist2) * (1.0 - smoothstep(rad2 * 0.95, rad2 * 1.10, dist2)) * active2 * 0.16;
}

float scale = eff * edgeMask;
return float4(outOff.x * scale, outOff.y * scale, saturate(dropMask * scale), clamp((highlight - rimDark * 0.35) * scale, -0.18, 0.72));
""",
        4,
        UV=(spos, ""),
        RainInt=rain_int,
        Time=wx_time,
        Showroom=showroom,
        WindCam=(wind_cam, ""),
        LensWeight=lens_weight,
        ClearRad=clear_radius,
        DraftSpray=draft_spray,
    )

    refract_uv = make_custom(
        mat,
        -620,
        -180,
        "Refracted ViewportUV clamped safely within [0.001, 0.999]",
        "return clamp(UV - DropData.xy, float2(0.001, 0.001), float2(0.999, 0.999));",
        2,
        UV=(spos, ""),
        DropData=drop_field,
    )

    scene_tex = make_node(
        mat,
        "SceneTexture",
        -420,
        -260,
        scene_texture_id=u.SceneTextureId.PPI_POST_PROCESS_INPUT0,
    )
    wire(refract_uv, scene_tex, "UVs")

    pp_emissive = make_custom(
        mat,
        -140,
        -120,
        "Composite refracted droplets with crisp specular glint and subtle wet rim",
        """
float3 col = SceneCol.rgb;
float m = saturate(DropData.z);
float specRim = DropData.w;
// Subtle optical brightening on droplet top highlight & slight dark rim refraction contrast (NO grey veil!).
float3 skyGlint = float3(0.76, 0.83, 0.92);
col *= (1.0 + clamp(specRim, -0.22, 0.0) * 0.65);
col += skyGlint * max(specRim, 0.0) * 0.42;
// Very gentle coolness inside droplet body from sky Fresnel reflection
col = lerp(col, col * float3(0.96, 0.99, 1.03) + skyGlint * 0.035, m * 0.45);
return max(col, 0.0);
""",
        3,
        SceneCol=(scene_tex, "Color"),
        DropData=drop_field,
    )
    out_prop(mat, pp_emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_PP_RainLens"
    u.log("Weather assets saved /Game/Rendering/M_PP_RainLens")
    return mat


def write_gt3_endurance_ies(path: Path) -> None:
    """Write a physically accurate IESNA LM-63-2002 asymmetric FIA GT3 endurance LED headlight profile.

    Coordinate convention verified directly against UE 5.9 SpotLightSceneProxy.cpp & IESLightProfilesCommon.ush:
      - theta = 0 deg points straight ahead along SpotLight local +X; theta = 90 deg is perpendicular to +X.
      - phi = 0..360 deg wraps around +X where alpha = (phi/360 - 0.5) * 2*pi = atan2(rz, ry):
          phi = 90 deg  -> -Z (down onto asphalt road)
          phi = 180 deg -> +Y (right side / apex)
          phi = 270 deg -> +Z (up above horizon -> sharp ECE R112 horizontal cutoff!)
          phi = 0/360   -> -Y (left side)
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    # Vertical angles theta (0..90 deg, high density inside 0..48 deg SpotLight cone)
    thetas = [0, 1, 2, 3, 4, 5, 6, 8, 10, 12, 15, 18, 22, 26, 30, 35, 40, 46, 54, 65, 78, 90]
    # Horizontal angles phi (0..360 deg every 10 deg -> smooth crisp horizontal cutoff)
    phis = list(range(0, 361, 10))

    def smoothstep(edge0: float, edge1: float, x: float) -> float:
        t = max(0.0, min(1.0, (x - edge0) / max(edge1 - edge0, 1e-6)))
        return t * t * (3.0 - 2.0 * t)

    def candela(theta_deg: float, phi_deg: float) -> float:
        if theta_deg >= 52.0:
            return 0.0
        th = math.radians(theta_deg)
        alpha = (phi_deg / 360.0 - 0.5) * (2.0 * math.pi)
        rx = math.cos(th)
        ry = math.sin(th) * math.cos(alpha)  # +right, -left
        rz = math.sin(th) * math.sin(alpha)  # +up, -down
        elev = math.degrees(math.atan2(rz, max(rx, 1e-5)))
        azim = math.degrees(math.atan2(ry, max(rx, 1e-5)))

        # Asymmetric ECE R112 / FIA GT3 endurance cutoff:
        #   Left/center stays cleanly below -1.0 deg to prevent blinding/blowing out leading cars;
        #   Right shoulder rises gently by up to +1.8 deg to illuminate apex kerbs and marshals.
        cutoff_elev = -1.0 + max(0.0, min(1.8, azim * 0.12))
        above_cutoff = smoothstep(cutoff_elev - 0.8, cutoff_elev + 1.4, elev)
        cutoff_atten = 1.0 - 0.93 * above_cutoff  # sharp 93% cutoff above horizon

        # Long-throw central beam hotspot (-5.5..-0.5 deg elev, -16..+20 deg azim)
        hot_az = math.exp(-((azim - 1.5) / 16.0) ** 2)
        hot_el = math.exp(-((elev + 2.6) / 4.2) ** 2)
        hotspot = 1.00 * hot_az * hot_el

        # Wide lateral cornering spread (+/-38 deg azim, -14..0 deg elev)
        wide_az = math.exp(-(azim / 34.0) ** 2)
        wide_el = math.exp(-((elev + 6.5) / 8.5) ** 2)
        wide_beam = 0.52 * wide_az * wide_el

        # Controlled foreground road fill (-24..-6 deg elev, soft 0.24x so near asphalt never burns white!)
        near_az = math.exp(-(azim / 38.0) ** 2)
        near_el = math.exp(-((elev + 15.0) / 10.0) ** 2)
        foreground = 0.24 * near_az * near_el

        # Outer radial cone taper matching SpotLight OuterConeAngle=48 deg
        outer_fade = 1.0 - smoothstep(38.0, 50.0, theta_deg)
        val = (hotspot + wide_beam + foreground) * cutoff_atten * outer_fade
        return max(0.0, val * 1000.0)

    lines = [
        "IESNA:LM-63-2002",
        "[TEST] UNREALTOUR_GT3_ENDURANCE_LED",
        "[MANUFAC] UnrealTour Optical Lab",
        "[LUMCAT] FIA-GT3-R112-ASYM",
        "TILT=NONE",
        f"1 1000.0 1.0 {len(thetas)} {len(phis)} 1 2 0.14 0.08 0.08",
        "1.0 1.0 45.0",
        " ".join(f"{t:.1f}" for t in thetas),
        " ".join(f"{p:.1f}" for p in phis),
    ]
    for p in phis:
        vals = [f"{candela(t, p):.1f}" for t in thetas]
        lines.append(" ".join(vals))

    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def create_gt3_headlight_ies_profile():
    """Import procedural asymmetric FIA GT3 endurance LED IES profile as UTextureLightProfile."""
    ies_path = TEMP_DIR / "T_IES_GT3_Endurance.ies"
    write_gt3_endurance_ies(ies_path)

    task = u.AssetImportTask()
    task.filename = str(ies_path.resolve())
    task.destination_path = ASSET_DIR
    task.destination_name = "T_IES_GT3_Endurance"
    task.replace_existing = True
    task.automated = True
    task.save = True
    tools.import_asset_tasks([task])

    asset_path = f"{ASSET_DIR}/T_IES_GT3_Endurance"
    ies_tex = assets.load_asset(asset_path)
    assert ies_tex, f"Failed importing IES light profile {asset_path}"
    assert assets.save_loaded_asset(ies_tex, False), f"Failed saving {asset_path}"
    u.log(f"Weather assets saved {asset_path} (TextureLightProfile)")

    try:
        ies_path.unlink(missing_ok=True)
    except OSError:
        pass
    return ies_tex


def main() -> None:
    ensure_dir(ASSET_DIR)
    mpc = create_mpc_tour_weather()
    create_default_wetness_texture()
    create_gt3_headlight_ies_profile()
    create_rain_volume_material(mpc)
    create_tire_wet_spray_material(mpc)
    create_rain_lens_pp_material(mpc)
    u.log("WAVE0 WEATHER ASSETS COMPLETE")


if __name__ == "__main__":
    main()
