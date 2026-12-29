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
    """M3 ACC-Intense 3-layer wet tire & diffuser twin-vortex spray material.

    UV1.x encodes layer + seed: floor(UV1.x) = 0 (ContactSplash), 1 (RoosterTail), 2 (DiffuserVortex);
    frac(UV1.x) = per-particle seed. UV1.y = normalized age [0..1].
    HDR vertex color R > 0.72 injects real-time internal crimson taillight/brake/4Hz-FIA-rain-light
    volumetric backscatter so following-car wake walls glow vividly crimson in HeavyRain!
    """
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
    depth_dist = make_node(mat, "ScalarParameter", -1120, 260, parameter_name="DepthFadeDistance", default_value=52.0)

    emissive = make_custom(
        mat,
        -520,
        -320,
        "M3 3-layer Mie sky-lit wet spray + volumetric internal crimson taillight/4Hz FIA rain-light backscatter",
        """
float2 p = (UV0 - 0.5) * 2.0;
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float wisp1 = sin(p.x * 4.4 + seed * 11.3 + age * 2.4) * cos(p.y * 4.1 - seed * 7.9);
float wisp2 = sin((p.x - p.y) * 8.2 + seed * 19.1) * cos((p.x + p.y) * 7.6 - age * 3.1);
float wisp = 0.65 * wisp1 + 0.35 * wisp2;
float bright = max(CamVel.a, 0.45);
float3 skyIrrad = max(SunSky.rgb, float3(0.24, 0.28, 0.34));
// Directional top-lit cloud volume shading (lighter sky-lit crest, denser cool storm underside)
float selfOcc = lerp(0.76, 1.18, saturate(0.52 - p.y * 0.38 + wisp * 0.18));
// Contact splash (layer 0) sparkles brighter like fine liquid water jets; vortex wake (layer 2) is misty storm-grey
float layerLuma = (layerIdx < 0.5) ? 1.32 : ((layerIdx < 1.5) ? 1.06 : 0.96);
float3 baseMist = min(Col, float3(0.72, 0.72, 0.72)) * skyIrrad * bright * selfOcc * layerLuma;

// Real-time internal crimson taillight / brake-light / 4 Hz FIA rain-light volumetric backscatter:
// Vivid crimson core immediately behind tail lamps & diffuser, decaying organically into stormy
// silver-grey water mist across the towering upper & trailing ACC vortex wake (never pink cotton-candy).
float redExcess = max(Col.r - 0.72, 0.0);
float radialCore = exp(-dot(p, p) * lerp(2.6, 1.45, age));
float ageFade = exp(-age * 3.4) * (1.0 - smoothstep(0.32, 0.72, age));
float layerRedScale = (layerIdx > 1.5) ? 0.62 : 1.0;
float redTurbulence = 0.80 + 0.36 * saturate(wisp * 0.5 + 0.5);
float3 crimsonCol = float3(1.0, 0.012, 0.018); // ACES-safe deep crimson (never orange or salmon-pink!)
float3 redBackscatter = crimsonCol * redExcess * ageFade * layerRedScale * (0.38 + 0.78 * radialCore) * redTurbulence * 1.25;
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
        "M3 3-layer spray morphology: ContactSplash droplets, RoosterTail plumes, DiffuserVortex wake clouds",
        """
float2 p = (UV0 - 0.5) * 2.0;
float layerIdx = floor(max(UV1.x, 0.0) + 1e-4);
float seed = frac(UV1.x);
float age = saturate(UV1.y);
float ang = seed * 6.2831853 + age * lerp(0.8, 1.9, saturate(layerIdx * 0.5));
float ca = cos(ang);
float sa = sin(ang);
float2 rp = float2(p.x * ca - p.y * sa, p.x * sa + p.y * ca);
float quadSafe = 1.0 - smoothstep(0.74, 0.98, length(p));

if (layerIdx < 0.5)
{
    // Layer 0: Contact Splash Jet — organic high-frequency turbulent liquid spray & micro-droplet burst
    // (domain-warped multi-octave spray wisps + non-periodic radial liquid streaks; ZERO regular dot grid!)
    float2 sw;
    sw.x = sin(rp.y * 4.8 + seed * 17.3 + age * 3.1) * 0.28 + cos((rp.x + rp.y) * 8.6 - seed * 11.1) * 0.12;
    sw.y = cos(rp.x * 4.5 - seed * 13.7 + age * 2.8) * 0.28 + sin((rp.x - rp.y) * 9.2 + seed * 7.4) * 0.12;
    float2 sp = rp + sw * (0.45 + 0.55 * age);
    float sr = length(sp);
    float s1 = sin(sp.x * 5.3 + seed * 19.1) * cos(sp.y * 5.7 - seed * 14.3);
    float s2 = sin((sp.x * 11.7 - sp.y * 10.3) + seed * 29.7) * cos((sp.x * 9.9 + sp.y * 12.1) - age * 4.2);
    float s3 = sin(sp.x * 21.3 + sp.y * 17.9 + seed * 41.3) * cos(sp.y * 19.7 - sp.x * 15.1);
    float sprayFbm = 0.50 * s1 + 0.32 * s2 + 0.18 * s3;
    float fineMist = (1.0 - smoothstep(0.08, 0.86, sr + sprayFbm * 0.28)) * saturate(0.62 + 0.48 * sprayFbm);
    float fineFlecks = pow(saturate(0.5 + 0.5 * s3), 3.2) * (1.0 - smoothstep(0.18, 0.82, sr)) * 0.55;
    float splash = saturate(fineMist * 0.78 + fineFlecks) * quadSafe;
    return min(0.38, saturate(Alpha * splash * saturate(Showroom)));
}

// Layer 1 (RoosterTail) & Layer 2 (DiffuserVortex): multi-octave swirling curl-turbulence cloud volume
float warpAmp = (layerIdx > 1.5) ? 0.30 : 0.24;
float2 warp;
warp.x = sin(rp.y * 3.2 + seed * 13.7 + age * 2.4) * warpAmp
       + cos((rp.x - rp.y) * 5.8 - seed * 8.3) * (warpAmp * 0.45);
warp.y = cos(rp.x * 3.0 - seed * 10.9 + age * 2.1) * warpAmp
       + sin((rp.x + rp.y) * 5.4 + seed * 6.1) * (warpAmp * 0.45);
float2 wp = rp + warp * (0.55 + 0.60 * age);
float r = length(wp);
float f1 = sin(wp.x * 3.1 + seed * 15.7) * cos(wp.y * 3.3 - seed * 10.3);
float f2 = sin((wp.x + wp.y) * 6.2 + age * 2.8) * cos((wp.x - wp.y) * 5.7 - seed * 8.1);
float f3 = sin(wp.x * 11.4 - wp.y * 9.8 + seed * 21.3) * cos(wp.y * 10.6 + seed * 14.9);
float fbm = 0.52 * f1 + 0.32 * f2 + 0.16 * f3;

// Layer 2 (DiffuserVortex) has fuller volumetric fill for ACC-Intense visibility occlusion
float edgeLo = (layerIdx > 1.5) ? 0.14 : 0.08;
float edgeHi = (layerIdx > 1.5) ? 0.92 : 0.86;
float body = 1.0 - smoothstep(edgeLo, edgeHi, r + fbm * (0.24 + 0.16 * age));
float softPow = (layerIdx > 1.5) ? 1.18 : 1.35;
float softMist = pow(saturate(body), softPow) * saturate(0.66 + 0.34 * fbm) * quadSafe;
return min(0.42, saturate(Alpha * softMist * saturate(Showroom)));
""",
        1,
        Alpha=(vc, "A"),
        UV0=uv0,
        UV1=uv1,
        Showroom=showroom,
    )

    depth_fade = make_node(mat, "DepthFade", -260, 180, fade_distance_default=52.0)
    wire(shape, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TireWetSpray"
    u.log("Weather assets saved /Game/Rendering/M_TireWetSpray (M3 3-layer ACC-Intense)")
    return mat


def create_rain_squall_sheets_material(mpc):
    """M6 1-DC wind-driven distant storm squall sheets (25-110 m translucent rain curtains).

    Uses MSM_UNLIT + BLEND_TRANSLUCENT + output_translucent_velocity=False for zero ghosting
    and zero HWRT BLAS overhead (rendered on UTourVfxQuadMeshComponent).
    """
    mat = load_or_create_material("M_TourRainSquallSheets")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1120, -440)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1120, -320)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -200)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1120, -80)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, 40)
    uv0 = make_node(mat, "TextureCoordinate", -1120, 180, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 300, coordinate_index=1)
    vc = make_node(mat, "VertexColor", -1120, 420)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 560, parameter_name="DepthFadeDistance", default_value=240.0)

    emissive = make_custom(
        mat,
        -520,
        -220,
        "M6 Storm sky-lit distant squall sheet radiance",
        """
float3 sky = max(SunSky.rgb, float3(0.26, 0.30, 0.36));
float heightGrad = lerp(0.84, 1.18, saturate(UV0.y));
return sky * lerp(0.95, 1.32, saturate(RainInt)) * heightGrad * saturate(Showroom);
""",
        3,
        SunSky=(sun_sky, ""),
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    squall_alpha = make_custom(
        mat,
        -520,
        140,
        "M6 Wind-driven diagonal storm squall curtain waves (25-110 m atmospheric depth)",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 0.04) return 0.0;
float seed = UV1.x;
float windSpeed = length(WindCam.xy);
float slant = clamp(windSpeed * 0.032, 0.06, 0.36);

// Diagonal sheared rain-sheet coordinates moving rapidly with wind gusts + gravity fall
float u = UV0.x * lerp(4.0, 9.0, UV1.y) + UV0.y * slant * 6.5 - Time * (0.28 + windSpeed * 0.045) + seed * 13.7;
float v = UV0.y * 2.4 + Time * 1.45 + seed * 7.3;

// Multi-scale streaking storm curtain bands (sweeping patches of heavy & light squall density)
float sheet1 = 0.5 + 0.5 * sin(u * 2.6 + sin(v * 1.4 + seed * 5.0) * 0.65);
float sheet2 = 0.5 + 0.5 * sin(u * 6.1 - v * 0.8 + seed * 11.3);
float streak = 0.5 + 0.5 * sin(u * 19.0 + sin(v * 2.5) * 0.4);
float curtain = pow(saturate(sheet1 * 0.55 + sheet2 * 0.30 + streak * 0.15), 1.65);

// Smooth fade at top sky edge, bottom ground edge, and panel ends (zero hard edges!)
float horizFade = smoothstep(0.0, 0.18, UV0.x) * (1.0 - smoothstep(0.82, 1.0, UV0.x));
float vertFade = smoothstep(0.0, 0.18, UV0.y) * (1.0 - smoothstep(0.68, 1.0, UV0.y));
float alpha = active * curtain * horizFade * vertFade * max(VC_A, 0.0) * lerp(0.06, 0.15, active);
return saturate(alpha);
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        Time=wx_time,
        WindCam=(wind_cam, ""),
        UV0=uv0,
        UV1=uv1,
        VC_A=(vc, "A"),
    )

    depth_fade = make_node(mat, "DepthFade", -240, 220, fade_distance_default=240.0)
    wire(squall_alpha, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainSquallSheets"
    u.log("Weather assets saved /Game/Rendering/M_TourRainSquallSheets (M6 1-DC squall sheets)")
    return mat


def create_rain_splash_mist_material(mpc):
    """M6 Near-field ground & car-roof raindrop splash crown + rebound mist material.

    Stitches falling sky rain into wet asphalt & car body roofs/wings with zero RT overhead.
    """
    mat = load_or_create_material("M_TourRainSplashMist")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_SURFACE)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_TRANSLUCENT)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_UNLIT)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("allow_front_layer_translucency", False)
    mat.set_editor_property("screen_space_reflections", False)
    mat.set_editor_property("output_translucent_velocity", False)

    rain_int = mpc_param(mat, mpc, "RainIntensity", -1120, -380)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1120, -260)
    sun_sky = mpc_param(mat, mpc, "SunAndSkyTint", -1120, -140)
    uv0 = make_node(mat, "TextureCoordinate", -1120, 20, coordinate_index=0)
    uv1 = make_node(mat, "TextureCoordinate", -1120, 140, coordinate_index=1)
    vc = make_node(mat, "VertexColor", -1120, 260)
    depth_dist = make_node(mat, "ScalarParameter", -1120, 400, parameter_name="DepthFadeDistance", default_value=14.0)

    emissive = make_custom(
        mat,
        -520,
        -180,
        "M6 Crisp storm-lit splash crown & rebound mist radiance",
        """
float3 sky = max(SunSky.rgb, float3(0.32, 0.36, 0.42));
float sparkle = lerp(1.25, 1.65, saturate(UV1.y));
return Col * sky * sparkle * saturate(Showroom);
""",
        3,
        Col=(vc, ""),
        SunSky=(sun_sky, ""),
        UV1=uv1,
        Showroom=showroom,
    )
    out_prop(mat, emissive, "EMISSIVE_COLOR")

    splash_alpha = make_custom(
        mat,
        -520,
        120,
        "M6 Animated upward splash crown + fine rebound mist puff",
        """
float active = saturate(RainInt) * saturate(Showroom);
if (active <= 0.02) return 0.0;
float phase = saturate(UV1.y);
float seed = frac(UV1.x);
float2 p = float2((UV0.x - 0.5) * 2.0, UV0.y); // p.x in [-1,1], p.y = 0 at base, 1 at top

// Rising fan-shaped splash crown droplets + soft mist dome at ground/roof impact point
float fanW = lerp(0.28, 0.88, saturate(p.y * 0.85 + phase * 0.55));
float xNorm = abs(p.x) / max(fanW, 0.15);
float yRise = saturate(1.0 - abs(p.y - lerp(0.18, 0.62, phase)) * 2.3);
float mistDome = (1.0 - smoothstep(0.15, 0.98, xNorm)) * yRise * smoothstep(0.0, 0.14, p.y) * (1.0 - smoothstep(0.72, 1.0, p.y));

// Fine spiky crown jets early in splash life
float jetFreq = sin(p.x * 16.0 + seed * 19.7) * 0.5 + 0.5;
float crownJets = pow(jetFreq, 2.4) * (1.0 - smoothstep(0.0, 0.65, phase)) * smoothstep(0.04, 0.25, p.y) * (1.0 - smoothstep(0.50, 0.92, p.y)) * (1.0 - smoothstep(0.35, 0.95, xNorm));

float lifeEnv = smoothstep(0.0, 0.12, phase) * pow(1.0 - phase, 1.35);
float shape = saturate(mistDome * 0.65 + crownJets * 0.85) * lifeEnv;
return min(0.34, saturate(active * VC_A * shape));
""",
        1,
        RainInt=rain_int,
        Showroom=showroom,
        UV0=uv0,
        UV1=uv1,
        VC_A=(vc, "A"),
    )

    depth_fade = make_node(mat, "DepthFade", -240, 180, fade_distance_default=14.0)
    wire(splash_alpha, depth_fade, "Opacity")
    wire(depth_dist, depth_fade, "FadeDistance")
    out_prop(mat, depth_fade, "OPACITY")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_TourRainSplashMist"
    u.log("Weather assets saved /Game/Rendering/M_TourRainSplashMist (M6 ground & roof splash mist)")
    return mat


def create_rain_lens_pp_material(mpc):
    """Item 457 M7-Lite: Multi-scale jittered Voronoi/Poisson droplet clustering (3 sizes) + 5-tap foreground bokeh.

    Eliminates regular gridded soap-bubbles:
      - Scale 1 (1.0x): Large organic teardrop foreground drops with stick-slip gravity drip & fine clear trail
      - Scale 2 (0.55x): Rotated 3x3 Voronoi medium clustered droplets with gravity + radial airflow fling
      - Scale 3 (0.25x): Counter-rotated fine micro-spray beads flung radially at speed
      - Soft 5-tap disk foreground bokeh defocus inside droplets & extreme outer lens bezel
      - Central ~66% driving view remains 100% crystal clear; 0 cost & exact pass-through when dry/Showroom.
    """
    mat = load_or_create_material("M_PP_RainLens")
    mat.set_editor_property("material_domain", u.MaterialDomain.MD_POST_PROCESS)
    if hasattr(u, "BlendableLocation"):
        for candidate in ("BL_SCENE_COLOR_AFTER_TONEMAPPING", "BL_AFTER_TONEMAPPING", "BL_REPLACEABLE"):
            if hasattr(u.BlendableLocation, candidate):
                mat.set_editor_property("blendable_location", getattr(u.BlendableLocation, candidate))
                break

    spos = make_node(mat, "ScreenPosition", -1560, -280)
    rain_int = mpc_param(mat, mpc, "RainIntensity", -1560, 40)
    wx_time = mpc_param(mat, mpc, "WeatherTime", -1560, 160)
    showroom = mpc_param(mat, mpc, "ShowroomMask", -1560, 280)
    wind_cam = mpc_param(mat, mpc, "WindAndCamVel", -1560, 400)
    lens_weight = make_node(mat, "ScalarParameter", -1560, 520, parameter_name="LensWeight", default_value=0.0)
    clear_radius = make_node(mat, "ScalarParameter", -1560, 640, parameter_name="CenterClearRadius", default_value=0.66)
    draft_spray = make_node(mat, "ScalarParameter", -1560, 760, parameter_name="DraftSprayExposure", default_value=0.0)

    # Returns float4(refractOffU, refractOffV, dropMask, bokehScale) using 3-scale 3x3 jittered Voronoi clustering.
    drop_field = make_custom(
        mat,
        -1100,
        80,
        "M7-Lite 3-scale jittered Voronoi/Poisson lens droplets (gravity stick-slip + speed radial fling + bokeh)",
        """
float eff = saturate((RainInt + DraftSpray * 0.75) * LensWeight * Showroom);
if (eff <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

float2 c = (UV - 0.5) * 2.0;
// Aspect-aware elliptical clear zone keeps central ~66% driving vision 100% crystal clear.
float r = length(c * float2(0.94, 1.06));
float edgeMask = smoothstep(clamp(ClearRad, 0.45, 0.85), 1.05, r);
if (edgeMask <= 1e-4) return float4(0.0, 0.0, 0.0, 0.0);

struct LensDropGen {
    float2 H22(float2 p) {
        float3 a = frac(p.xyx * float3(127.1, 311.7, 74.7));
        a += dot(a, a.yzx + 19.19);
        return frac(float2((a.x + a.y) * a.z, (a.x + a.z) * a.y));
    }
    float H21(float2 p) {
        p = frac(p * float2(234.34, 435.345));
        p += dot(p, p + 34.23);
        return frac(p.x * p.y);
    }
    float2 Rot2(float2 v, float ca, float sa) {
        return float2(v.x * ca - v.y * sa, v.x * sa + v.y * ca);
    }
    // 3x3 neighbor jittered Voronoi/Poisson droplet field: zero grid alignment & zero clipped edges!
    float4 VoronoiDrops(float2 p, float densityCut, float minRad, float maxRad, float wobbleAmp, float stretchY, float ca, float sa) {
        float2 id = floor(p);
        float2 fp = frac(p);
        float2 bestOff = float2(0.0, 0.0);
        float bestMask = 0.0;
        float bestSize = 0.0;
        float bestEdge = 0.0;
        [unroll]
        for (int oy = -1; oy <= 1; ++oy) {
            [unroll]
            for (int ox = -1; ox <= 1; ++ox) {
                float2 cell = id + float2(ox, oy);
                float2 h = H22(cell);
                float h3 = H21(cell + 17.3);
                // Organic Poisson-like cluster modulation so droplets group naturally with clear gaps
                float cluster = 0.5 + 0.5 * sin(cell.x * 0.73 + sin(cell.y * 0.61) * 1.8);
                float active = step(densityCut, h.x * 0.74 + cluster * 0.26);
                if (active < 0.5) continue;
                float2 center = float2(ox, oy) + lerp(0.14, 0.86, h);
                float2 d = fp - center;
                // Natural gravity-sagged teardrop deformation: slightly fuller at bottom, gently tapered at top
                float2 ds = float2(d.x * (1.0 + saturate(-d.y * 1.8) * 0.14), d.y * stretchY);
                float ang = atan2(ds.y, ds.x);
                float orgRad = lerp(minRad, maxRad, h3 * h3) * (1.0 + sin(ang * 3.0 + h.y * 6.283) * wobbleAmp);
                float dist = length(ds);
                float m = 1.0 - smoothstep(orgRad * 0.52, orgRad, dist);
                if (m > bestMask) {
                    bestMask = m;
                    float2 nLocal = (dist > 1e-4) ? (ds / max(orgRad, 1e-3)) : float2(0.0, 0.0);
                    // Un-rotate local gradient back to screen UV space
                    bestOff = Rot2(nLocal, ca, -sa);
                    bestSize = orgRad / max(maxRad, 1e-3);
                    bestEdge = smoothstep(orgRad * 0.62, orgRad * 0.94, dist) * (1.0 - smoothstep(orgRad * 0.94, orgRad * 1.12, dist));
                }
            }
        }
        return float4(bestOff.x, bestOff.y, bestMask, bestSize * (0.65 + 0.35 * bestEdge));
    }
};

LensDropGen dg;
float speedNorm = saturate(WindCam.a / 55.0);
float2 radialDir = normalize(c + float2(1e-4, 1e-4));
// Subtle non-linear UV warp breaks any remaining global alignment
float2 uvWarp = UV + float2(sin(UV.y * 7.3) * 0.008, cos(UV.x * 6.1) * 0.006);

float2 totalOff = float2(0.0, 0.0);
float totalMask = 0.0;
float totalBokeh = 0.0;

// Scale 1 (1.0x): Large foreground lens droplets with slow stick-slip gravity drip + gentle speed radial drift
{
    float ca = 0.9877, sa = 0.1564; // ~9 deg organic rotation
    float2 p1 = dg.Rot2(uvWarp * float2(6.8, 3.85), ca, sa);
    float colSeed = dg.H21(float2(floor(p1.x), 3.7));
    float slipPhase = Time * (0.08 + 0.12 * colSeed) * (1.0 - 0.55 * speedNorm) + colSeed * 9.0;
    float stickSlip = floor(slipPhase) + smoothstep(0.65, 1.0, frac(slipPhase));
    p1.y -= stickSlip * 0.42;
    p1 -= dg.Rot2(radialDir, ca, sa) * (Time * 0.22 * speedNorm);
    float4 v1 = dg.VoronoiDrops(p1, 0.50, 0.15, 0.30, 0.085, lerp(0.84, 0.68, speedNorm), ca, sa);
    totalOff += v1.xy * (v1.z * 0.024);
    totalMask = max(totalMask, v1.z);
    totalBokeh = max(totalBokeh, v1.z * lerp(0.70, 1.00, v1.w));
}

// Scale 2 (0.55x): Medium clustered droplets rotated +24 deg (gravity at low speed -> radial fling at high speed)
{
    float ca = 0.9135, sa = 0.4067; // +24 deg
    float2 flow2 = lerp(float2(0.0, 0.18), radialDir * 0.95, speedNorm);
    float2 p2 = dg.Rot2((uvWarp - flow2 * (Time * 0.09)) * float2(13.5, 7.6), ca, sa);
    float4 v2 = dg.VoronoiDrops(p2, 0.52, 0.12, 0.25, 0.070, lerp(0.90, 0.72, speedNorm), ca, sa);
    totalOff += v2.xy * (v2.z * 0.016);
    totalMask = max(totalMask, v2.z * 0.90);
    totalBokeh = max(totalBokeh, v2.z * 0.78 * lerp(0.58, 0.95, v2.w));
}

// Scale 3 (0.25x): Fine micro-spray beads rotated -33 deg, concentrated on outer bezel & flung radially
{
    float ca = 0.8387, sa = -0.5446; // -33 deg
    float2 p3 = dg.Rot2((uvWarp - radialDir * (Time * (0.025 + 0.11 * speedNorm))) * float2(27.0, 15.2), ca, sa);
    float4 v3 = dg.VoronoiDrops(p3, 0.56, 0.10, 0.20, 0.050, 0.94, ca, sa);
    float outerRing = smoothstep(0.16, 0.80, edgeMask);
    totalOff += v3.xy * (v3.z * outerRing * 0.010);
    totalMask = max(totalMask, v3.z * outerRing * 0.76);
    totalBokeh = max(totalBokeh, v3.z * outerRing * 0.52);
}

// Very gentle foreground lens-rim bokeh condensation on extreme corners so drops sit naturally in optical depth
float rimBokeh = smoothstep(0.58, 1.00, edgeMask) * 0.28;
// Use gentle sqrt visibility lift so low Chase LensWeight (~0.26) still shows crisp optical bokeh droplets on outer bezel
float visGain = saturate(pow(eff, 0.55) * edgeMask);
return float4(totalOff.x * visGain, totalOff.y * visGain, saturate(totalMask * visGain), saturate(max(totalBokeh, rimBokeh) * visGain));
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

    # 5-tap disk foreground bokeh UVs (when DropData.w == 0 -> all 5 hit exact UV -> 0 blurring, 100% L1 cache hit!)
    refract_uv0 = make_custom(
        mat, -780, -340, "Bokeh center refracted UV",
        "return clamp(UV - DropData.xy, float2(0.001, 0.001), float2(0.999, 0.999));",
        2, UV=(spos, ""), DropData=drop_field,
    )
    refract_uv1 = make_custom(
        mat, -780, -200, "Bokeh tap 1 (+NE)",
        "return clamp(UV - DropData.xy + float2(0.0072, 0.0080) * DropData.w, float2(0.001, 0.001), float2(0.999, 0.999));",
        2, UV=(spos, ""), DropData=drop_field,
    )
    refract_uv2 = make_custom(
        mat, -780, -60, "Bokeh tap 2 (-NW)",
        "return clamp(UV - DropData.xy + float2(-0.0072, 0.0080) * DropData.w, float2(0.001, 0.001), float2(0.999, 0.999));",
        2, UV=(spos, ""), DropData=drop_field,
    )
    refract_uv3 = make_custom(
        mat, -780, 80, "Bokeh tap 3 (+SE)",
        "return clamp(UV - DropData.xy + float2(0.0048, -0.0112) * DropData.w, float2(0.001, 0.001), float2(0.999, 0.999));",
        2, UV=(spos, ""), DropData=drop_field,
    )
    refract_uv4 = make_custom(
        mat, -780, 220, "Bokeh tap 4 (-SW)",
        "return clamp(UV - DropData.xy + float2(-0.0048, -0.0112) * DropData.w, float2(0.001, 0.001), float2(0.999, 0.999));",
        2, UV=(spos, ""), DropData=drop_field,
    )

    scene_taps = []
    for idx, (uv_node, y_pos) in enumerate((
        (refract_uv0, -340),
        (refract_uv1, -200),
        (refract_uv2, -60),
        (refract_uv3, 80),
        (refract_uv4, 220),
    )):
        st = make_node(
            mat,
            "SceneTexture",
            -480,
            y_pos,
            scene_texture_id=u.SceneTextureId.PPI_POST_PROCESS_INPUT0,
        )
        wire(uv_node, st, "UVs")
        scene_taps.append(st)

    pp_emissive = make_custom(
        mat,
        -120,
        -80,
        "M7-Lite Composite soft foreground bokeh droplets with crisp optical caustic & clean center",
        """
float m = saturate(DropData.z);
float b = saturate(DropData.w);
if (m <= 1e-4 && b <= 1e-4) return max(C0.rgb, 0.0);

// Soft 5-tap disk foreground bokeh average (authentic out-of-focus camera lens optics)
float3 bokehCol = C0.rgb * 0.28 + (C1.rgb + C2.rgb + C3.rgb + C4.rgb) * 0.18;
float3 col = lerp(C0.rgb, bokehCol, saturate(b * 1.15));

// Derive optical Fresnel catchlight & subtle bottom internal caustic directly from refraction vector (NO grey veil!)
float offLen = length(DropData.xy);
float2 nDir = (offLen > 1e-5) ? (DropData.xy / offLen) : float2(0.0, 0.0);
float rim = smoothstep(0.0012, 0.0075, offLen) * m;
float topSpec = pow(saturate(dot(nDir, normalize(float2(-0.32, -0.94)))), 3.2) * rim;
float botCaustic = pow(saturate(dot(nDir, normalize(float2(0.24, 0.97)))), 4.0) * rim;

float3 skyGlint = float3(0.88, 0.93, 0.99);
// Subtle dark optical edge refraction contrast + crisp bright top-left glint & bottom caustic
col *= (1.0 - rim * 0.18);
col += skyGlint * (topSpec * 0.42 + botCaustic * 0.28);
// Tiny cool Fresnel tint inside droplet body (pure transparent water lens, zero cloudy grey disc)
col = lerp(col, col * float3(0.97, 0.995, 1.03) + skyGlint * 0.022, m * 0.32);
return max(col, 0.0);
""",
        3,
        C0=(scene_taps[0], "Color"),
        C1=(scene_taps[1], "Color"),
        C2=(scene_taps[2], "Color"),
        C3=(scene_taps[3], "Color"),
        C4=(scene_taps[4], "Color"),
        DropData=drop_field,
    )
    out_prop(mat, pp_emissive, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), "Failed saving M_PP_RainLens"
    u.log("Weather assets saved /Game/Rendering/M_PP_RainLens (M7-Lite Voronoi bokeh)")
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
    create_rain_squall_sheets_material(mpc)
    create_rain_splash_mist_material(mpc)
    create_rain_lens_pp_material(mpc)
    u.log("WAVE0+WAVE2 WEATHER ASSETS COMPLETE")


if __name__ == "__main__":
    main()
