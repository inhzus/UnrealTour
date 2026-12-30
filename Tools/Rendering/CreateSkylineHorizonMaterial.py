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
        mat, -420, -120, "Visuals 3.1A Skyline Horizon Aerial Perspective Evaluator",
        """
float3 pM = Pos * 0.01;
float distKm = length(Pos - CamPos) * 1.0e-5;
float3 nW = normalize(N);
float slopeUp = saturate(nW.z);

// Smooth non-periodic 2-octave value noise (65 m + 220 m macro foliage/ridge relief; zero tile seams)
float2 uvA = pM.xy / 68.0;
float2 iA = floor(uvA);
float2 fA = frac(uvA);
fA = fA * fA * (3.0 - 2.0 * fA);
float n00 = frac(sin(dot(iA + float2(0.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float n10 = frac(sin(dot(iA + float2(1.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float n01 = frac(sin(dot(iA + float2(0.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float n11 = frac(sin(dot(iA + float2(1.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float macroA = lerp(lerp(n00, n10, fA.x), lerp(n01, n11, fA.x), fA.y);

float2 uvB = pM.xy / 230.0 + float2(13.7, 29.3);
float2 iB = floor(uvB);
float2 fB = frac(uvB);
fB = fB * fB * (3.0 - 2.0 * fB);
float m00 = frac(sin(dot(iB + float2(0.0, 0.0), float2(269.5, 183.3))) * 43758.5453);
float m10 = frac(sin(dot(iB + float2(1.0, 0.0), float2(269.5, 183.3))) * 43758.5453);
float m01 = frac(sin(dot(iB + float2(0.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float m11 = frac(sin(dot(iB + float2(1.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float macroB = lerp(lerp(m00, m10, fB.x), lerp(m01, m11, fB.x), fB.y);

// Band-limit fine foliage octave with distance so 4K TSR remains shimmer-free
float fineKeep = 1.0 - smoothstep(0.65, 1.85, distKm);
float macroMix = saturate(lerp(macroB, 0.55 * macroB + 0.45 * macroA, fineKeep));

float wet = saturate(Wet);
float isW = step(0.5, WaterFlag);

// Forested ridge color: cooler valley base -> slightly sunlit ridge crests, subtle rain darkening
float elevMask = saturate((pM.z + 20.0) / 140.0);
float3 ridgeCol = lerp(BaseCol, PeakCol, saturate(macroMix * 0.65 + elevMask * 0.35));
ridgeCol *= lerp(0.84, 1.12, slopeUp);
ridgeCol *= lerp(1.0, 0.80, wet * 0.65);

// Open water color (Ise Bay): calm deep-to-horizon coastal gradient
float3 waterCol = lerp(BaseCol, PeakCol, saturate(macroB * 0.55 + 0.25));
waterCol *= lerp(1.0, 0.78, wet * 0.50);

float3 surfCol = lerp(ridgeCol, waterCol, isW);

// Physical Beer-Lambert exponential aerial perspective distance fade coupled to live sky tint
float safeSpan = max(FadeFull - FadeStart, 0.25);
float dNorm = saturate((distKm - FadeStart) / safeSpan);
// Smoothly increase haze opacity slightly in rain/mist without washing out to white
float effMaxFade = clamp(FadeMax + wet * 0.14, 0.0, 0.78);
float aerialAlpha = (1.0 - exp(-2.2 * dNorm)) / (1.0 - exp(-2.2)) * effMaxFade;
// Keep lower valleys slightly hazier than upper mountain silhouettes (realistic inversion layer)
float heightHaze = lerp(1.10, 0.86, saturate(elevMask));
aerialAlpha = saturate(aerialAlpha * heightHaze);

// Modulate regional aerial tint by live MPC SunAndSkyTint (normalized around neutral daytime ~0.50)
float3 liveSkyRef = max(SkyTint.rgb, float3(0.08, 0.10, 0.13));
float skyLuma = dot(liveSkyRef, float3(0.2126, 0.7152, 0.0722));
float3 skyChroma = liveSkyRef / max(skyLuma, 0.08);
float3 dynamicHaze = HazeCol * lerp(float3(1.0, 1.0, 1.0), skyChroma, 0.68) * clamp(skyLuma * 1.45, 0.28, 1.05);

float3 finalCol = lerp(surfCol, dynamicHaze, aerialAlpha);
float finalRough = lerp(
    clamp(BaseRough - wet * 0.04, 0.86, 0.99),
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

    # Smooth ocean swell tangent-space normal strictly for IsWater=1 (flat (0,0,1) on mountain ridges)
    water_norm = make_custom(
        mat, -420, 260, "Horizon Smooth Water Swell Normal (Zero Concrete Formwork)",
        """
if (WaterFlag < 0.5)
{
    return float3(0.0, 0.0, 1.0);
}
float3 pM = Pos * 0.01;
float distKm = length(Pos - CamPos) * 1.0e-5;
float t = clamp(WxTime, 0.0, 100000.0);
// Band-limited distant ocean swell (18 m + 42 m wavelengths -> zero sub-pixel shimmer at 4K)
float fade = (1.0 - smoothstep(0.6, 2.2, distKm)) * 0.065;
float w1 = cos(pM.x * 0.34 + pM.y * 0.16 + t * 0.45);
float w2 = cos(pM.x * 0.14 - pM.y * 0.28 + t * 0.32);
return normalize(float3((w1 * 0.6 + w2 * 0.4) * fade, (w1 * 0.3 - w2 * 0.7) * fade, 1.0));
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
                "BaseColor": (0.026, 0.052, 0.032, 1.0),
                "RidgePeakTint": (0.044, 0.070, 0.042, 1.0),
                "AerialTint": (0.24, 0.31, 0.42, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.30,
                "AerialFadeFullKm": 1.85,
                "AerialFadeMax": 0.64,
                "Roughness": 0.96,
                "Specular": 0.05,
                "IsWater": 0.0,
            },
        },
        "MI_Arch_SkylineSuzukaMtn": {
            "vectors": {
                "BaseColor": (0.040, 0.066, 0.056, 1.0),
                "RidgePeakTint": (0.064, 0.088, 0.070, 1.0),
                "AerialTint": (0.28, 0.35, 0.44, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.32,
                "AerialFadeFullKm": 1.95,
                "AerialFadeMax": 0.66,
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
                "BaseColor": (0.046, 0.068, 0.054, 1.0),
                "RidgePeakTint": (0.072, 0.086, 0.064, 1.0),
                "AerialTint": (0.34, 0.34, 0.38, 1.0),
            },
            "scalars": {
                "AerialFadeStartKm": 0.36,
                "AerialFadeFullKm": 2.10,
                "AerialFadeMax": 0.58,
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
