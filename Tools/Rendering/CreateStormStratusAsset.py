"""Generate Contender A Dedicated Overcast / Rain Nimbostratus Volumetric Cloud Material.

Creates & saves under /Game/Rendering/Clouds/:
  - M_TourStormStratus — Purpose-built MD_Volume VolumetricCloud material swapped onto
    UVolumetricCloudComponent ONLY for Overcast, LightRain, and HeavyRain states.
    Leaves M_TourVolumetricClouds (Clear/Cloudy P0-2B cumulus) and M_TourSkyCirrus
    100% untouched (zero Clear-weather regression, zero extra texture VRAM, +0 MB RT Pool).

Reuses already-cooked 3D VolumeTextures:
  - /Game/Rendering/Clouds/T_CloudWeatherMap_512
  - /Game/Rendering/Clouds/T_CloudVolume_128
  - /Game/Rendering/Clouds/T_CloudErosion_64
  - /Game/Rendering/MPC_TourWeather

Run headless:
  UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
      -run=pythonscript -script=Tools/Rendering/CreateStormStratusAsset.py
"""

from __future__ import annotations

import unreal as u

CLOUD_DIR = "/Game/Rendering/Clouds"
WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"

assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
edit = u.MaterialEditingLibrary


def make_node(mat, kind: str, x: int, y: int, **props):
    expr = edit.create_material_expression(mat, getattr(u, f"MaterialExpression{kind}"), x, y)
    for k, v in props.items():
        expr.set_editor_property(k, v)
    return expr


def make_custom(mat, x: int, y: int, desc: str, code: str, out_type: int, **inputs):
    out_enum = [
        u.CustomMaterialOutputType.CMOT_FLOAT1,
        u.CustomMaterialOutputType.CMOT_FLOAT2,
        u.CustomMaterialOutputType.CMOT_FLOAT3,
        u.CustomMaterialOutputType.CMOT_FLOAT4,
    ][out_type - 1]
    expr = make_node(mat, "Custom", x, y, description=desc, output_type=out_enum)
    expr.set_editor_property("code", code.strip())
    cin_list = []
    for name in inputs:
        ci = u.CustomInput()
        ci.set_editor_property("input_name", name)
        cin_list.append(ci)
    expr.set_editor_property("inputs", cin_list)
    for name, src in inputs.items():
        src_expr, src_pin = src if isinstance(src, tuple) else (src, "")
        assert edit.connect_material_expressions(src_expr, src_pin, expr, name), f"wire {name} on {desc}"
    return expr


def build_storm_stratus_material():
    weather_mpc = assets.load_asset(WEATHER_MPC_PATH)
    weather_tex = assets.load_asset(f"{CLOUD_DIR}/T_CloudWeatherMap_512")
    volume_tex = assets.load_asset(f"{CLOUD_DIR}/T_CloudVolume_128")
    erosion_tex = assets.load_asset(f"{CLOUD_DIR}/T_CloudErosion_64")
    assert weather_mpc and weather_tex and volume_tex and erosion_tex, (
        "Missing base cloud textures or MPC_TourWeather under /Game/Rendering/Clouds/"
    )

    mat_name = "M_TourStormStratus"
    mat_path = f"{CLOUD_DIR}/{mat_name}"
    if assets.does_asset_exist(mat_path):
        assets.delete_asset(mat_path)
    mat = tools.create_asset(mat_name, CLOUD_DIR, u.Material, u.MaterialFactoryNew())

    mat.set_editor_property("material_domain", u.MaterialDomain.MD_VOLUME)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_ADDITIVE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("used_with_volumetric_cloud", True)

    # Identical parameter interface to FTourLookDev::ApplyCloudRecipe + ApplyStormLightningFlash
    p_cov = make_node(mat, "ScalarParameter", -1200, -480, parameter_name="Cloud_GlobalCoverage", default_value=0.84)
    p_dens = make_node(mat, "ScalarParameter", -1200, -380, parameter_name="Cloud_GlobalDensity", default_value=0.044)
    p_scale = make_node(mat, "ScalarParameter", -1200, -280, parameter_name="Layout_CloudGlobalScale", default_value=148.0)
    p_albedo = make_node(
        mat, "VectorParameter", -1200, -160,
        parameter_name="Cloud_AlbedoColor", default_value=u.LinearColor(0.78, 0.81, 0.85, 0.99),
    )
    p_cirrus = make_node(mat, "ScalarParameter", -1200, -20, parameter_name="CirrusCoverage", default_value=0.08)
    p_wind_scale = make_node(mat, "ScalarParameter", -1200, 80, parameter_name="WindAdvectScale", default_value=1.0)

    mpc_time = make_node(mat, "CollectionParameter", -1200, 200, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_wind = make_node(mat, "CollectionParameter", -1200, 300, collection=weather_mpc, parameter_name="WindAndCamVel")

    tex_weather = make_node(
        mat, "TextureObjectParameter", -1200, 440,
        parameter_name="CloudWeatherMap", texture=weather_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
    )
    tex_volume = make_node(
        mat, "TextureObjectParameter", -1200, 580,
        parameter_name="CloudVolume3D", texture=volume_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )
    tex_erosion = make_node(
        mat, "TextureObjectParameter", -1200, 720,
        parameter_name="CloudErosion3D", texture=erosion_tex,
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
    )

    wpos = make_node(mat, "WorldPosition", -1200, 860)
    cpos = make_node(mat, "CameraPositionWS", -1200, 960)
    cloud_sample = make_node(mat, "CloudSampleAttribute", -1200, 1060)

    # Continuous multi-stratus nimbostratus evaluator:
    # - Zero empty navy sky cutouts; brooding dark storm-belly troughs vs luminous silver breaks
    # - Horizontally sheared 3D Perlin-Worley relief band-limited past 16 km (eliminates white barcode slicing)
    # - Horizon optical-depth saturation keeps continuous overcast deck out to 62 km
    # Returns float4(finalExtinction, bellyShadowMask, normalizedHeight, horizonStratusFrac)
    stratus_eval = make_custom(
        mat, -540, 0, "Contender A Dedicated Nimbostratus / Overcast Canopy Evaluator",
        """
float2 pKm = isfinite(WPos.x) && isfinite(WPos.y) ? (WPos.xy * 1e-5) : float2(0.0, 0.0);
float2 camKm = isfinite(CamPos.x) && isfinite(CamPos.y) ? (CamPos.xy * 1e-5) : float2(0.0, 0.0);
float distKm = length(pKm - camKm);
float h = saturate(isfinite(NormAlt) ? NormAlt : 0.0);

float domainKm = max(isfinite(GlobalScale) ? GlobalScale * 0.165 : 24.5, 14.0);
float safeTime = isfinite(WxTime) ? clamp(WxTime, 0.0, 100000.0) : 0.0;
float2 windXY = (isfinite(WindCam.x) && isfinite(WindCam.y)) ? WindCam.xy : float2(5.0, -2.5);
float windSpd = length(windXY);
float2 windDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.89, -0.45);
float driftKm = safeTime * (0.010 + min(windSpd, 25.0) * 0.0014) * saturate(WindScale);
float2 drift = windDir * driftKm;

// 1. Dual-octave macro weather map for organic broad storm-belly undulations (zero tiling)
float2 uvA = (pKm - drift) / domainKm;
float2 uvB = (pKm - drift * 0.65) / (domainKm * 1.93) + float2(0.37, 0.61);
float4 wxA = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, uvA, 0.0);
float4 wxB = Texture2DSampleLevel(WeatherTex, WeatherTexSampler, uvB, 0.0);

float covBias = clamp(isfinite(GlobalCov) ? GlobalCov : 0.80, 0.25, 1.0);
float stormFrac = smoothstep(0.45, 0.85, covBias);
float macroField = wxA.r * 0.58 + wxB.a * 0.42;
float macroThick = wxA.a * 0.55 + wxB.b * 0.45;

// Soft continuous stratus vertical envelope (no harsh flat-slab bottom edge -> kills horizontal barcode lines)
float vertEnv = smoothstep(0.0, 0.24, h) * (1.0 - smoothstep(0.62, 1.0, h));

// Continuous canopy floor: Overcast keeps 0.62..0.95 textured deck; HeavyRain closes 0.78..1.00 brooding deck
float baseFloor = lerp(0.54, 0.82, stormFrac);
float canopyCov = saturate(baseFloor + (macroField - 0.42) * lerp(0.85, 0.48, stormFrac));

// Distance band-limiting: overhead (0..18 km) shows sculpted undulating storm bellies;
// mid/far (18..58 km) transitions smoothly to homogeneous horizon-closing stratus (zero barcode striping!)
float detailFade = 1.0 - smoothstep(10.0, 26.0, distKm);
float horizonSat = smoothstep(16.0, 38.0, distKm);

float volCoarse = 0.62;
float volFine = 0.58;
if (detailFade > 0.01)
{
    // Horizontally sheared 3D Perlin-Worley relief (anisotropic stratus undulations)
    float3 vUV1 = float3((pKm - drift * 1.05) * 0.095, h * 0.58);
    float s1 = Texture3DSampleLevel(VolumeTex, VolumeTexSampler, vUV1, 0.0).r;
    volCoarse = isfinite(s1) ? lerp(0.62, saturate(s1), detailFade) : 0.62;

    float3 vUV2 = float3((pKm - drift * 0.84) * 0.22 + float2(0.29, 0.63), h * 1.05 + 0.17);
    float s2 = Texture3DSampleLevel(ErosionTex, ErosionTexSampler, vUV2, 0.0).r;
    volFine = isfinite(s2) ? lerp(0.58, saturate(s2), detailFade * 0.75) : 0.58;
}

float relief = volCoarse * 0.68 + volFine * 0.32;
float nearDens = saturate(canopyCov * lerp(0.58, 1.32, relief)) * vertEnv;

// Horizon optical-depth saturation: solid continuous overcast horizon deck out to 58..64 km
float horizonDeck = lerp(0.55, 0.88, stormFrac) * smoothstep(0.0, 0.18, h) * (1.0 - smoothstep(0.72, 1.0, h));
float blendedDens = lerp(nearDens, max(nearDens, horizonDeck), horizonSat * 0.88);
blendedDens *= lerp(0.84, 1.28, macroThick);

float baseExt = clamp(isfinite(GlobalDens) ? GlobalDens : 0.040, 0.004, 0.16) * 1.45;
float farFeather = smoothstep(64.0, 56.0, distKm);
float finalExt = isfinite(blendedDens * baseExt * farFeather)
    ? clamp(blendedDens * baseExt * farFeather, 0.0, 0.18)
    : 0.0;

// Belly shadow mask [0..1]: thicker rain-heavy pockets read as darker cool-slate troughs overhead
float bellyDark = saturate((macroThick * 0.6 + relief * 0.4) * (1.0 - h * 0.75) * (1.0 - horizonSat * 0.65));
return float4(finalExt, bellyDark, h, horizonSat);
""",
        4,
        WPos=wpos,
        CamPos=cpos,
        NormAlt=(cloud_sample, "NormAltitudeInLayer"),
        GlobalCov=p_cov,
        GlobalDens=p_dens,
        GlobalScale=p_scale,
        WindScale=p_wind_scale,
        WxTime=mpc_time,
        WindCam=(mpc_wind, ""),
        WeatherTex=tex_weather,
        VolumeTex=tex_volume,
        ErosionTex=tex_erosion,
    )

    # Cool neutral overcast slate scattering albedo (subtle storm-belly trough contrast, bright mist horizon)
    albedo_out = make_custom(
        mat, -120, -240, "Nimbostratus Overcast Albedo (Storm Belly Contrast + Neutral Mist Horizon)",
        """
float belly = saturate(CloudEval.y);
float h = saturate(CloudEval.z);
float horiz = saturate(CloudEval.w);
float3 baseCol = clamp(Albedo.rgb, float3(0.28, 0.31, 0.36), float3(1.02, 1.02, 1.04));
float3 stormBelly = baseCol * float3(0.76, 0.79, 0.84);
float3 silverBreak = baseCol * float3(1.04, 1.04, 1.05);
float3 overheadCol = lerp(silverBreak, stormBelly, belly * (1.0 - smoothstep(0.25, 0.75, h)));
float3 horizCol = baseCol * float3(0.95, 0.96, 0.98);
float3 res = lerp(overheadCol, horizCol, horiz * 0.65);
return all(isfinite(res)) ? clamp(res, 0.0, 1.08) : float3(0.78, 0.81, 0.85);
""",
        3, CloudEval=stratus_eval, Albedo=(p_albedo, ""),
    )
    assert edit.connect_material_property(albedo_out, "", u.MaterialProperty.MP_BASE_COLOR)

    # Explicit zero emissive so real directional sun + multi-scattering + lightning flash drive exact luminance
    emissive_zero = make_node(mat, "Constant3Vector", -120, -120, constant=u.LinearColor(0.0, 0.0, 0.0, 1.0))
    assert edit.connect_material_property(emissive_zero, "", u.MaterialProperty.MP_EMISSIVE_COLOR)

    ao_one = make_node(mat, "Constant", -120, 60, r=1.0)
    assert edit.connect_material_property(ao_one, "", u.MaterialProperty.MP_AMBIENT_OCCLUSION)

    ext_vec = make_custom(
        mat, -120, -20, "Storm Stratus Extinction Vec3",
        "float e = isfinite(CloudEval.x) ? clamp(CloudEval.x, 0.0, 0.18) : 0.0; return float3(e, e, e);",
        3, CloudEval=stratus_eval,
    )
    assert edit.connect_material_property(ext_vec, "", u.MaterialProperty.MP_SUBSURFACE_COLOR)

    # High physical multi-scattering for luminous diffuse overcast canopies (never dark navy!)
    # ConservativeDensity kept unconnected (UE 5.9 SkyLight NaN guard).
    vol_adv = make_node(mat, "VolumetricAdvancedMaterialOutput", -120, 220)
    vol_adv.set_editor_property("const_phase_g", 0.44)
    vol_adv.set_editor_property("const_phase_g2", -0.22)
    vol_adv.set_editor_property("const_phase_blend", 0.30)
    vol_adv.set_editor_property("per_sample_phase_evaluation", False)
    vol_adv.set_editor_property("multi_scattering_approximation_octave_count", 3)
    vol_adv.set_editor_property("const_multi_scattering_contribution", 0.78)
    vol_adv.set_editor_property("const_multi_scattering_occlusion", 0.26)
    vol_adv.set_editor_property("const_multi_scattering_eccentricity", 0.42)
    vol_adv.set_editor_property("ground_contribution", True)
    vol_adv.set_editor_property("clamp_multi_scattering_contribution", True)

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[StormStratus] Saved dedicated Overcast/Rain VolumetricCloud material: {mat_path}")
    return mat


def main() -> None:
    build_storm_stratus_material()


if __name__ == "__main__":
    main()
