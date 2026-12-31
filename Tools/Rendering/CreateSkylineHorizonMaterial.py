"""Visuals 3.1A: Author standalone M_TrackSkylineHorizon master material, reparent
the 4 Track 3.0 MI_Arch_Skyline* instances cleanly, and calibrate MI_Suzuka_GlassParallax
Dusk interior luminance cap.

- Zero concrete formwork normals on mountain ridges or Ise Bay water.
- Lightweight Nanite + ISM opaque master, zero WPO, zero extra textures (+0 MB VRAM).
- Rayleigh/Mie horizon aerial distance fade modulated live by MPC_TourWeather.SunAndSkyTint
  so ridges & ocean water blend naturally across Morning/Noon/Dusk and Clear..HeavyRain.

Run headlessly:
    UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
        -run=pythonscript -script=<abs>/Tools/Rendering/CreateSkylineHorizonMaterial.py
"""

from __future__ import annotations

import unreal as u

EDIT = u.MaterialEditingLibrary
ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()

MAT_FOLDER = "/Game/Track/ArchKit/Materials"
WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"


def open_or_create_material(folder: str, name: str) -> u.Material:
    full = f"{folder}/{name}"
    if ASSETS.does_asset_exist(full):
        mat = ASSETS.load_asset(full)
        EDIT.delete_all_material_expressions(mat)
    else:
        ASSETS.make_directory(folder)
        mat = TOOLS.create_asset(name, folder, u.Material, u.MaterialFactoryNew())
    assert mat, f"Failed to open/create material {full}"
    return mat


def make_node(mat: u.Material, cls_name: str, x: int, y: int, **props):
    cls = getattr(u, f"MaterialExpression{cls_name}")
    expr = EDIT.create_material_expression(mat, cls, x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def make_custom(mat: u.Material, x: int, y: int, desc: str, code: str, out_type: int, **inputs):
    out_map = {
        1: u.CustomMaterialOutputType.CMOT_FLOAT1,
        2: u.CustomMaterialOutputType.CMOT_FLOAT2,
        3: u.CustomMaterialOutputType.CMOT_FLOAT3,
        4: u.CustomMaterialOutputType.CMOT_FLOAT4,
    }
    expr = EDIT.create_material_expression(mat, u.MaterialExpressionCustom, x, y)
    expr.set_editor_property("description", desc)
    expr.set_editor_property("output_type", out_map[out_type])
    expr.set_editor_property("code", code)
    cin_list = []
    for in_name in inputs.keys():
        ci = u.CustomInput()
        ci.set_editor_property("input_name", in_name)
        cin_list.append(ci)
    expr.set_editor_property("inputs", cin_list)
    for in_name, src in inputs.items():
        if isinstance(src, tuple):
            src_node, src_pin = src
        else:
            src_node, src_pin = src, ""
        assert EDIT.connect_material_expressions(src_node, src_pin, expr, in_name), (
            f"Failed connecting {in_name} into Custom '{desc}'"
        )
    return expr


def build_skyline_horizon_master() -> u.Material:
    weather_mpc = ASSETS.load_asset(WEATHER_MPC_PATH)
    assert weather_mpc, f"Missing weather MPC: {WEATHER_MPC_PATH}"

    mat = open_or_create_material(MAT_FOLDER, "M_TrackSkylineHorizon")
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("used_with_nanite", True)

    p_base = make_node(mat, "VectorParameter", -1040, -480, parameter_name="BaseColor", default_value=u.LinearColor(0.036, 0.062, 0.044, 1.0))
    p_peak = make_node(mat, "VectorParameter", -1040, -340, parameter_name="RidgePeakTint", default_value=u.LinearColor(0.056, 0.080, 0.058, 1.0))
    p_haze = make_node(mat, "VectorParameter", -1040, -200, parameter_name="AerialTint", default_value=u.LinearColor(0.28, 0.35, 0.44, 1.0))
    p_fstart = make_node(mat, "ScalarParameter", -1040, -60, parameter_name="AerialFadeStartKm", default_value=0.35)
    p_ffull = make_node(mat, "ScalarParameter", -1040, 20, parameter_name="AerialFadeFullKm", default_value=2.10)
    p_fmax = make_node(mat, "ScalarParameter", -1040, 100, parameter_name="AerialFadeMax", default_value=0.62)
    p_rough = make_node(mat, "ScalarParameter", -1040, 180, parameter_name="Roughness", default_value=0.96)
    p_spec = make_node(mat, "ScalarParameter", -1040, 260, parameter_name="Specular", default_value=0.05)
    p_water = make_node(mat, "ScalarParameter", -1040, 340, parameter_name="IsWater", default_value=0.0)

    wpos = make_node(mat, "WorldPosition", -1040, 460)
    cpos = make_node(mat, "CameraPositionWS", -1040, 560)
    wnorm = make_node(mat, "VertexNormalWS", -1040, 660)

    mpc_sky = make_node(mat, "CollectionParameter", -1040, 780, collection=weather_mpc, parameter_name="SunAndSkyTint")
    mpc_wet = make_node(mat, "CollectionParameter", -1040, 880, collection=weather_mpc, parameter_name="GlobalWetness")
    mpc_time = make_node(mat, "CollectionParameter", -1040, 980, collection=weather_mpc, parameter_name="WeatherTime")

    # Unified analytical skyline horizon evaluator:
    #  - Organic band-limited 2-octave slope/canopy macro modulation (zero concrete formwork!)
    #  - Rayleigh/Mie distance aerial perspective fade coupled to live MPC SunAndSkyTint
    #  - Clean ocean swell Fresnel & roughness path when IsWater > 0.5 (Ise Bay)
    # Returns float4(BaseColor.rgb, Roughness)
    sky_eval = make_custom(
        mat, -420, -120, "P0-2A Skyline Horizon Biome Strata & Aerial Perspective Evaluator",
        """
float3 pM = Pos * 0.01;
float distKm = length(Pos - CamPos) * 1.0e-5;
float3 nW = normalize(N);
float slopeUp = saturate(nW.z);

// Non-periodic 3-octave value + ridged noise (34 m / 92 m / 240 m geological & canopy strata)
float2 uvA = pM.xy / 34.0 + float2(7.3, 19.1);
float2 iA = floor(uvA); float2 fA = frac(uvA); fA = fA * fA * (3.0 - 2.0 * fA);
float a00 = frac(sin(dot(iA + float2(0.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float a10 = frac(sin(dot(iA + float2(1.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float a01 = frac(sin(dot(iA + float2(0.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float a11 = frac(sin(dot(iA + float2(1.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float nFine = lerp(lerp(a00, a10, fA.x), lerp(a01, a11, fA.x), fA.y);

float2 uvB = pM.xy / 92.0 + float2(31.4, 11.9);
float2 iB = floor(uvB); float2 fB = frac(uvB); fB = fB * fB * (3.0 - 2.0 * fB);
float b00 = frac(sin(dot(iB + float2(0.0, 0.0), float2(269.5, 183.3))) * 43758.5453);
float b10 = frac(sin(dot(iB + float2(1.0, 0.0), float2(269.5, 183.3))) * 43758.5453);
float b01 = frac(sin(dot(iB + float2(0.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float b11 = frac(sin(dot(iB + float2(1.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float nMid = lerp(lerp(b00, b10, fB.x), lerp(b01, b11, fB.x), fB.y);

float2 uvC = pM.xy / 240.0 + float2(13.7, 29.3);
float2 iC = floor(uvC); float2 fC = frac(uvC); fC = fC * fC * (3.0 - 2.0 * fC);
float c00 = frac(sin(dot(iC + float2(0.0, 0.0), float2(419.2, 371.9))) * 43758.5453);
float c10 = frac(sin(dot(iC + float2(1.0, 0.0), float2(419.2, 371.9))) * 43758.5453);
float c01 = frac(sin(dot(iC + float2(0.0, 1.0), float2(419.2, 371.9))) * 43758.5453);
float c11 = frac(sin(dot(iC + float2(1.0, 1.0), float2(419.2, 371.9))) * 43758.5453);
float nMacro = lerp(lerp(c00, c10, fC.x), lerp(c01, c11, fC.x), fC.y);

// Band-limit fine geological/canopy octave with distance for 4K TSR stability
float fineKeep = 1.0 - smoothstep(0.75, 2.20, distKm);
float macroMix = saturate(lerp(0.58 * nMacro + 0.42 * nMid, 0.42 * nMacro + 0.36 * nMid + 0.22 * nFine, fineKeep));
float ridgeFolds = 1.0 - abs(nMid * 2.0 - 1.0);

float wet = saturate(Wet);
float isW = step(0.5, WaterFlag);

// Multi-biome geological stratification:
//  1) Valley/mid-slope deep woodland canopy (BaseCol)
//  2) Steep rock cliffs & eroded gullies (slopeUp < 0.78 -> weathered limestone/granite rock)
//  3) Sunlit alpine upper ridges / scree (elevMask > 0.58 -> PeakCol)
float elevMask = saturate((pM.z + 18.0) / 145.0);
float strataBand = sin(pM.z * 0.14 + nMid * 3.2) * 0.5 + 0.5;
float3 forestCol = lerp(BaseCol * 0.76, BaseCol * 1.18, saturate(macroMix * 0.75 + 0.15));
// Derive desaturated weathered stone/limestone color from PeakCol + BaseCol
float rockLuma = dot(PeakCol, float3(0.299, 0.587, 0.114));
float3 rockCol = lerp(float3(rockLuma, rockLuma * 0.98, rockLuma * 0.95) * 1.38, PeakCol * 1.25, 0.38);
rockCol *= lerp(0.78, 1.16, strataBand * 0.65 + ridgeFolds * 0.35);

float rockSlopeMask = smoothstep(0.84, 0.56, slopeUp + (macroMix - 0.5) * 0.16);
float rockElevMask = smoothstep(0.42, 0.82, elevMask + (ridgeFolds - 0.5) * 0.22);
float rockMask = saturate(max(rockSlopeMask * 0.92, rockElevMask * 0.78));

float3 ridgeCol = lerp(forestCol, rockCol, rockMask);
// Crevice/gully ambient darkening vs sunlit ridge crests
float ridgeShade = lerp(0.68, 1.16, saturate(slopeUp * 0.65 + elevMask * 0.35));
ridgeCol *= ridgeShade;
ridgeCol *= lerp(1.0, 0.80, wet * 0.65);

// Open water color (Ise Bay): calm deep-to-horizon coastal gradient
float3 waterCol = lerp(BaseCol, PeakCol, saturate(nMacro * 0.55 + 0.25));
waterCol *= lerp(1.0, 0.78, wet * 0.50);

float3 surfCol = lerp(ridgeCol, waterCol, isW);

// Physical Beer-Lambert exponential aerial perspective distance fade coupled to live sky tint
float safeSpan = max(FadeFull - FadeStart, 0.25);
float dNorm = saturate((distKm - FadeStart) / safeSpan);
float effMaxFade = clamp(FadeMax + wet * 0.14, 0.0, 0.76);
float aerialAlpha = (1.0 - exp(-2.1 * dNorm)) / (1.0 - exp(-2.1)) * effMaxFade;
// Keep lower valleys hazier than upper alpine silhouettes (natural atmospheric depth layering)
float heightHaze = lerp(1.16, 0.74, saturate(elevMask));
aerialAlpha = saturate(aerialAlpha * heightHaze);

float3 liveSkyRef = max(SkyTint.rgb, float3(0.08, 0.10, 0.13));
float skyLuma = dot(liveSkyRef, float3(0.2126, 0.7152, 0.0722));
float3 skyChroma = liveSkyRef / max(skyLuma, 0.08);
float3 dynamicHaze = HazeCol * lerp(float3(1.0, 1.0, 1.0), skyChroma, 0.68) * clamp(skyLuma * 1.45, 0.28, 1.05);

float3 finalCol = lerp(surfCol, dynamicHaze, aerialAlpha);
float finalRough = lerp(
    clamp(BaseRough - rockMask * 0.06 - wet * 0.04, 0.82, 0.99),
    clamp(BaseRough + wet * 0.08 + aerialAlpha * 0.14, 0.16, 0.58),
    isW);
return float4(max(finalCol, 0.0), finalRough);
""",
        4,
        Pos=wpos, CamPos=cpos, N=wnorm,
        BaseCol=(p_base, "RGB"), PeakCol=(p_peak, "RGB"), HazeCol=(p_haze, "RGB"),
        FadeStart=p_fstart, FadeFull=p_ffull, FadeMax=p_fmax,
        BaseRough=p_rough, WaterFlag=p_water,
        SkyTint=mpc_sky, Wet=mpc_wet,
    )

    # Analytical band-limited rock/crag/canopy tangent-space normal for mountain massifs + ocean swell for IsWater=1
    water_norm = make_custom(
        mat, -420, 260, "P0-2A Analytical Mountain Crag/Strata Normal & Ocean Swell Normal",
        """
float3 pM = Pos * 0.01;
float distKm = length(Pos - CamPos) * 1.0e-5;
if (WaterFlag >= 0.5)
{
    float t = clamp(WxTime, 0.0, 100000.0);
    float fade = (1.0 - smoothstep(0.6, 2.2, distKm)) * 0.065;
    float w1 = cos(pM.x * 0.34 + pM.y * 0.16 + t * 0.45);
    float w2 = cos(pM.x * 0.14 - pM.y * 0.28 + t * 0.32);
    return normalize(float3((w1 * 0.6 + w2 * 0.4) * fade, (w1 * 0.3 - w2 * 0.7) * fade, 1.0));
}
// Band-limited 2-octave analytical terrain crag/ridge derivative normal (zero 4K TSR shimmer!)
float nFade = (1.0 - smoothstep(0.95, 2.85, distKm)) * 0.42;
float fineFade = (1.0 - smoothstep(0.55, 1.65, distKm)) * 0.22;
// Broad rock ribs & forest ridge undulations (~64 m + 28 m wavelengths)
float kx1 = 0.098; float ky1 = 0.074;
float ph1 = pM.x * kx1 + pM.y * ky1 + sin(pM.z * 0.11) * 1.4;
float ph2 = pM.x * (-0.062) + pM.y * 0.118 + cos(pM.z * 0.17) * 1.1;
float gx = cos(ph1) * kx1 * 6.5 - cos(ph2) * 0.062 * 5.2;
float gy = cos(ph1) * ky1 * 6.5 + cos(ph2) * 0.118 * 5.2;
// Finer crag & canopy crown relief (~22 m wavelength)
float ph3 = pM.x * 0.27 - pM.y * 0.19 + pM.z * 0.31;
float ph4 = pM.x * 0.16 + pM.y * 0.29 - pM.z * 0.24;
float fx = cos(ph3) * 0.65 + cos(ph4) * 0.45;
float fy = -cos(ph3) * 0.45 + cos(ph4) * 0.65;
float nx = clamp(gx * nFade + fx * fineFade, -0.58, 0.58);
float ny = clamp(gy * nFade + fy * fineFade, -0.58, 0.58);
return normalize(float3(nx, ny, 1.0));
""",
        3, Pos=wpos, CamPos=cpos, WaterFlag=p_water, WxTime=mpc_time,
    )

    base_out = make_custom(mat, -40, -140, "Unpack BaseColor", "return E.rgb;", 3, E=sky_eval)
    rough_out = make_custom(mat, -40, 20, "Unpack Roughness", "return E.a;", 1, E=sky_eval)

    EDIT.connect_material_property(base_out, "", u.MaterialProperty.MP_BASE_COLOR)
    EDIT.connect_material_property(rough_out, "", u.MaterialProperty.MP_ROUGHNESS)
    EDIT.connect_material_property(make_node(mat, "Constant", -40, -60, r=0.0), "", u.MaterialProperty.MP_METALLIC)
    EDIT.connect_material_property(p_spec, "", u.MaterialProperty.MP_SPECULAR)
    EDIT.connect_material_property(water_norm, "", u.MaterialProperty.MP_NORMAL)

    try:
        EDIT.recompile_material(mat)
    except RuntimeError:
        pass
    assert ASSETS.save_loaded_asset(mat, False), "Failed saving M_TrackSkylineHorizon"
    u.log(f"[Visuals31A] Built & saved {MAT_FOLDER}/M_TrackSkylineHorizon")
    return mat


def reparent_skyline_instances(master: u.Material) -> None:
    specs = {
        "MI_Arch_SkylineArdennes": {
            "vectors": {
                "BaseColor": (0.032, 0.062, 0.038, 1.0),
                "RidgePeakTint": (0.056, 0.084, 0.052, 1.0),
                "AerialTint": (0.26, 0.33, 0.44, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.34,
                "AerialFadeFullKm": 2.10,
                "AerialFadeMax": 0.56,
                "Roughness": 0.96,
                "Specular": 0.05,
                "IsWater": 0.0,
            },
        },
        "MI_Arch_SkylineSuzukaMtn": {
            "vectors": {
                "BaseColor": (0.036, 0.064, 0.048, 1.0),
                "RidgePeakTint": (0.086, 0.102, 0.086, 1.0),
                "AerialTint": (0.30, 0.38, 0.48, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.35,
                "AerialFadeFullKm": 2.15,
                "AerialFadeMax": 0.60,
                "Roughness": 0.96,
                "Specular": 0.05,
                "IsWater": 0.0,
            },
        },
        "MI_Arch_SkylineIseBay": {
            "vectors": {
                "BaseColor": (0.028, 0.068, 0.105, 1.0),
                "RidgePeakTint": (0.048, 0.095, 0.138, 1.0),
                "AerialTint": (0.30, 0.38, 0.48, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.45,
                "AerialFadeFullKm": 2.40,
                "AerialFadeMax": 0.58,
                "Roughness": 0.26,
                "Specular": 0.46,
                "IsWater": 1.0,
            },
        },
        "MI_Arch_SkylineBrianza": {
            "vectors": {
                "BaseColor": (0.040, 0.064, 0.048, 1.0),
                "RidgePeakTint": (0.098, 0.106, 0.098, 1.0),
                "AerialTint": (0.34, 0.38, 0.46, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.38,
                "AerialFadeFullKm": 2.25,
                "AerialFadeMax": 0.54,
                "Roughness": 0.96,
                "Specular": 0.05,
                "IsWater": 0.0,
            },
        },
        "MI_Arch_SkylineMieHill": {
            "vectors": {
                "BaseColor": (0.032, 0.060, 0.036, 1.0),
                "RidgePeakTint": (0.060, 0.086, 0.056, 1.0),
                "AerialTint": (0.28, 0.36, 0.46, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.32,
                "AerialFadeFullKm": 1.85,
                "AerialFadeMax": 0.52,
                "Roughness": 0.96,
                "Specular": 0.05,
                "IsWater": 0.0,
            },
        },
    }

    for mi_name, cfg in specs.items():
        path = f"{MAT_FOLDER}/{mi_name}"
        if ASSETS.does_asset_exist(path):
            mi = ASSETS.load_asset(path)
        else:
            mi = TOOLS.create_asset(mi_name, MAT_FOLDER, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
        assert mi, f"Failed to load/create {path}"
        EDIT.clear_all_material_instance_parameters(mi)
        EDIT.set_material_instance_parent(mi, master)
        for k, v in cfg["vectors"].items():
            EDIT.set_material_instance_vector_parameter_value(mi, k, u.LinearColor(*v))
        for k, v in cfg["scalars"].items():
            EDIT.set_material_instance_scalar_parameter_value(mi, k, float(v))
        EDIT.update_material_instance(mi)
        ASSETS.save_loaded_asset(mi, False)
        u.log(f"[Visuals31A] Reparented & saved {path} -> M_TrackSkylineHorizon")


def calibrate_suzuka_dusk_glass() -> None:
    path = f"{MAT_FOLDER}/MI_Suzuka_GlassParallax"
    assert ASSETS.does_asset_exist(path), f"Missing {path}"
    mi = ASSETS.load_asset(path)
    assert mi, f"Failed to load {path}"
    # Visuals 3.1A: Cap Race Control Dusk interior luminance (0.36 -> 0.16) so Sunset/Dusk
    # glazing stays naturally glowing without blowing out near-white against the twilight sky.
    EDIT.set_material_instance_scalar_parameter_value(mi, "InteriorLightScale", 0.16)
    EDIT.set_material_instance_vector_parameter_value(mi, "GlassTint", u.LinearColor(0.014, 0.030, 0.046, 1.0))
    EDIT.update_material_instance(mi)
    ASSETS.save_loaded_asset(mi, False)
    u.log(f"[Visuals31A] Calibrated {path} InteriorLightScale=0.16")


def main() -> None:
    master = build_skyline_horizon_master()
    reparent_skyline_instances(master)
    calibrate_suzuka_dusk_glass()
    u.log("[Visuals31A] CreateSkylineHorizonMaterial.py COMPLETE")


if __name__ == "__main__":
    main()
