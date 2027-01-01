"""Contender A (visuals-mtn-a): Author M_TrackVistaPanorama master material, import
the 3 circuit-specific 2048x512 DEM atlases + welded 360-deg Nanite VistaRing meshes
(Suzuka, Spa, Monza), create MI_Vista_{Suzuka,Spa,Monza}, and re-import the upgraded
low-rise coastal SM_ArchKit_Skyline_SuzukaCity.

Preserves M_TrackSkylineHorizon and all 4 legacy MI_Arch_Skyline* contracts intact.

Run headlessly AFTER Tools/Track/BuildVistaAmphitheaterAssets.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -NullRHI -nosound -unattended -nosplash -nop4 \
        -run=pythonscript -script=<abs>/Tools/Rendering/CreateVistaPanoramaAssets.py
"""

from __future__ import annotations

import json
from pathlib import Path
import unreal as u

ROOT = Path(__file__).resolve().parents[2]
VISTA_SRC = ROOT / "Saved" / "VistaAmphitheater"
TRACK30_SRC = ROOT / "Saved" / "Track30Assets"

MAT_DIR = "/Game/Track/ArchKit/Materials"
TEX_DIR = "/Game/Track/ArchKit/Textures"
MESH_DIR = "/Game/Track/ArchKit/Meshes"
WEATHER_MPC_PATH = "/Game/Rendering/MPC_TourWeather"
ROCK_DETAIL_NORM_PATH = "/Game/Track/PBR/T_PBR_ArdennesShaleRock_Normal"
CANOPY_DETAIL_NORM_PATH = "/Game/Track/HybridFoliage/Textures/T_HybridSpruce_Core_Normal"
CANOPY_DETAIL_BASE_PATH = "/Game/Track/HybridFoliage/Textures/T_HybridSpruce_Core_Base"

EDIT = u.MaterialEditingLibrary
ASSETS = u.EditorAssetLibrary
TOOLS = u.AssetToolsHelpers.get_asset_tools()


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
            f"Failed connecting '{in_name}' into Custom '{desc}'"
        )
    return expr


def import_vista_texture(png_path: Path, asset_name: str, *, srgb: bool) -> u.Texture2D:
    assert png_path.is_file(), f"Missing vista PNG: {png_path}"
    ASSETS.make_directory(TEX_DIR)

    task = u.AssetImportTask()
    task.filename = str(png_path.resolve())
    task.destination_path = TEX_DIR
    task.destination_name = asset_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    TOOLS.import_asset_tasks([task])

    tex = ASSETS.load_asset(f"{TEX_DIR}/{asset_name}")
    assert tex, f"Failed importing texture {TEX_DIR}/{asset_name}"
    tex.set_editor_property("srgb", srgb)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
    tex.set_editor_property("address_x", u.TextureAddress.TA_WRAP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_FROM_TEXTURE_GROUP)
    tex.set_editor_property("never_stream", False)
    assert ASSETS.save_loaded_asset(tex, False)
    u.log(f"[VistaAssets] Imported texture {TEX_DIR}/{asset_name} (sRGB={srgb}, WrapX/ClampY)")
    return tex


def build_vista_panorama_master(default_hn: u.Texture2D, default_bs: u.Texture2D) -> u.Material:
    """Author M_TrackVistaPanorama:
      - Opaque DefaultLit, Zero-WPO, Nanite + ISM compatible, World-Space Normal output.
      - Live 8-step exponentially-spaced pixel-shader heightfield shadow raymarch along
        UE 5.9 AtmosphericLightVector directly against the 2048x512 HeightNormal atlas.
      - Distance-band-limited resident rock micro-normal + canopy clump normal breakup.
      - Dual-lobe SkyAtmosphere + Henyey-Greenstein Mie forward-scatter valley mist.
    """
    weather_mpc = ASSETS.load_asset(WEATHER_MPC_PATH)
    assert weather_mpc, f"Missing weather MPC: {WEATHER_MPC_PATH}"
    rock_norm_tex = ASSETS.load_asset(ROCK_DETAIL_NORM_PATH)
    assert rock_norm_tex, f"Missing resident rock normal texture: {ROCK_DETAIL_NORM_PATH}"
    canopy_norm_tex = ASSETS.load_asset(CANOPY_DETAIL_NORM_PATH)
    assert canopy_norm_tex, f"Missing resident canopy normal texture: {CANOPY_DETAIL_NORM_PATH}"
    canopy_base_tex = ASSETS.load_asset(CANOPY_DETAIL_BASE_PATH)
    assert canopy_base_tex, f"Missing resident canopy base texture: {CANOPY_DETAIL_BASE_PATH}"

    mat = open_or_create_material(MAT_DIR, "M_TrackVistaPanorama")
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("tangent_space_normal", False)  # Direct world-space normals (zero polar seam!)
    mat.set_editor_property("used_with_instanced_static_meshes", True)
    mat.set_editor_property("used_with_nanite", True)

    # Texture object parameters for custom HLSL raymarch & biome sampling
    p_hn_tex = make_node(mat, "TextureObjectParameter", -1220, -480, parameter_name="HeightNormalTex", texture=default_hn)
    p_bs_tex = make_node(mat, "TextureObjectParameter", -1220, -340, parameter_name="BiomeSplatTex", texture=default_bs)
    p_rk_tex = make_node(mat, "TextureObjectParameter", -1220, -200, parameter_name="RockDetailNormalTex", texture=rock_norm_tex)
    p_cn_tex = make_node(mat, "TextureObjectParameter", -1220, -60, parameter_name="CanopyDetailNormalTex", texture=canopy_norm_tex)
    p_cb_tex = make_node(mat, "TextureObjectParameter", -1480, -200, parameter_name="CanopyDetailBaseTex", texture=canopy_base_tex)

    # Polar projection & height decoding constants (from VistaManifest.json)
    p_rmin = make_node(mat, "ScalarParameter", -1220, -40, parameter_name="RMinM", default_value=600.0)
    p_rmax = make_node(mat, "ScalarParameter", -1220, 40, parameter_name="RMaxM", default_value=4350.0)
    p_invg = make_node(mat, "ScalarParameter", -1220, 120, parameter_name="InvGamma", default_value=1.0 / 1.35)
    p_hmin = make_node(mat, "ScalarParameter", -1220, 200, parameter_name="HMinM", default_value=-70.0)
    p_hmax = make_node(mat, "ScalarParameter", -1220, 280, parameter_name="HMaxM", default_value=470.0)
    p_datum = make_node(mat, "ScalarParameter", -1220, 360, parameter_name="BaseDatumM", default_value=18.0)

    # Shading, live self-shadowing & valley-mist parameters
    p_sh_soft = make_node(mat, "ScalarParameter", -1220, 460, parameter_name="ShadowSoftness", default_value=2.8)
    p_sh_fill = make_node(mat, "ScalarParameter", -1220, 540, parameter_name="ShadowMinFill", default_value=0.38)
    p_mist_den = make_node(mat, "ScalarParameter", -1220, 620, parameter_name="ValleyMistDensity", default_value=0.34)
    p_mist_h = make_node(mat, "ScalarParameter", -1220, 700, parameter_name="ValleyMistHeightM", default_value=140.0)
    p_af_start = make_node(mat, "ScalarParameter", -1220, 780, parameter_name="AerialStartKm", default_value=0.65)
    p_af_full = make_node(mat, "ScalarParameter", -1220, 860, parameter_name="AerialFullKm", default_value=3.85)
    p_af_max = make_node(mat, "ScalarParameter", -1220, 940, parameter_name="AerialMaxFade", default_value=0.56)
    p_rough_f = make_node(mat, "ScalarParameter", -1220, 1020, parameter_name="CanopyRoughness", default_value=0.96)
    p_rough_r = make_node(mat, "ScalarParameter", -1220, 1100, parameter_name="RockRoughness", default_value=0.87)
    p_spec = make_node(mat, "ScalarParameter", -1220, 1180, parameter_name="Specular", default_value=0.06)

    p_aerial = make_node(mat, "VectorParameter", -960, -480, parameter_name="AerialTint", default_value=u.LinearColor(0.28, 0.36, 0.48, 1.0))
    p_sh_tint = make_node(mat, "VectorParameter", -960, -340, parameter_name="ShadowSkyFillTint", default_value=u.LinearColor(0.58, 0.68, 0.86, 1.0))

    # Engine world / camera / UV / live sun direction & weather MPC
    wpos = make_node(mat, "WorldPosition", -960, -160)
    cpos = make_node(mat, "CameraPositionWS", -960, -60)
    uv0 = make_node(mat, "TextureCoordinate", -960, 40)
    sun_vec = make_node(mat, "AtmosphericLightVector", -960, 140)
    mpc_sky = make_node(mat, "CollectionParameter", -960, 260, collection=weather_mpc, parameter_name="SunAndSkyTint")
    mpc_wet = make_node(mat, "CollectionParameter", -960, 360, collection=weather_mpc, parameter_name="GlobalWetness")

    # Pack scalar parameters into float4 vectors so Custom node has clean compact inputs
    pack_polar = make_custom(
        mat, -700, 80, "Pack Polar Projection",
        "return float4(RMinM, RMaxM, InvGamma, BaseDatumM);",
        4, RMinM=p_rmin, RMaxM=p_rmax, InvGamma=p_invg, BaseDatumM=p_datum,
    )
    pack_height = make_custom(
        mat, -700, 220, "Pack Height and Shadow",
        "return float4(HMinM, HMaxM, ShadowSoftness, ShadowMinFill);",
        4, HMinM=p_hmin, HMaxM=p_hmax, ShadowSoftness=p_sh_soft, ShadowMinFill=p_sh_fill,
    )
    pack_atmo = make_custom(
        mat, -700, 360, "Pack Atmo and Mist",
        "return float4(AerialStartKm, AerialFullKm, AerialMaxFade, ValleyMistDensity);",
        4, AerialStartKm=p_af_start, AerialFullKm=p_af_full, AerialMaxFade=p_af_max, ValleyMistDensity=p_mist_den,
    )
    pack_surf = make_custom(
        mat, -700, 500, "Pack Surface Params",
        "return float4(ValleyMistHeightM, CanopyRoughness, RockRoughness, Wet);",
        4, ValleyMistHeightM=p_mist_h, CanopyRoughness=p_rough_f, RockRoughness=p_rough_r, Wet=mpc_wet,
    )

    # 1. Core Vista Panorama Evaluator:
    #    - 2048x512 BiomeSplat albedo & surface class + HeightNormal AO
    #    - Live 8-step exponentially-spaced Heightfield Shadow Raymarch along AtmosphericLightVector
    #    - Dual-lobe Rayleigh + Henyey-Greenstein Mie forward-scatter valley mist
    #    Returns float4(FinalBaseColor.rgb, Roughness)
    vista_color = make_custom(
        mat, -360, -140, "Contender A Vista Panorama Raymarched Self-Shadow and Aerial Evaluator",
        """
float3 pM = Pos * 0.01;
float3 viewVecCm = Pos - CamPos;
float distCm = max(length(viewVecCm), 1.0);
float distKm = distCm * 1.0e-5;
float3 V = viewVecCm / distCm;

float RMinM      = PolarP.x;
float RMaxM      = PolarP.y;
float InvGamma   = PolarP.z;
float BaseDatumM = PolarP.w;

float HMinM      = HeightP.x;
float HMaxM      = HeightP.y;
float ShSoft     = HeightP.z;
float ShMinFill  = HeightP.w;

float AfStartKm  = AtmoP.x;
float AfFullKm   = AtmoP.y;
float AfMaxFade  = AtmoP.z;
float MistDens   = AtmoP.w;

float MistH      = max(SurfP.x, 20.0);
float RoughF     = SurfP.y;
float RoughR     = SurfP.z;
float wet        = saturate(SurfP.w);

// Sample circuit-unique 2048x512 panoramic DEM atlases (zero 360-deg repetition!)
float4 hn0 = HeightNormalTex.Sample(HeightNormalTexSampler, UV0);
float4 bs0 = BiomeSplatTex.Sample(BiomeSplatTexSampler, UV0);

float hSpan = max(HMaxM - HMinM, 1.0);
float curH  = HMinM + hn0.b * hSpan;
float cavAO = saturate(hn0.a);
float surfClass = bs0.a;

// Sample organic dual-scale rotated resident canopy texture for tree-crown dapple (zero sine stripes!)
float microKeep = 1.0 - smoothstep(1.20, 3.30, distKm);
float2 cUV1 = pM.xy / 42.0;
float2 cUV2 = float2(pM.x * 0.7986 - pM.y * 0.6018, pM.x * 0.6018 + pM.y * 0.7986) / 118.0 + float2(0.41, 0.27);
float cL1 = dot(CanopyBaseTex.Sample(CanopyBaseTexSampler, cUV1).rgb, float3(0.299, 0.587, 0.114));
float cL2 = dot(CanopyBaseTex.Sample(CanopyBaseTexSampler, cUV2).rgb, float3(0.299, 0.587, 0.114));
// Normalize around neutral 1.0 so genuine dark/lit tree-crown clumps break up smooth slopes organically
float crownMod = clamp(lerp(1.0, 0.76 + (cL1 * 0.55 + cL2 * 0.45) * 4.2, (1.0 - surfClass) * microKeep * 0.78), 0.70, 1.24);
float3 baseAlb = bs0.rgb * crownMod;

// Live 8-step exponentially-spaced Heightfield Shadow Raymarching along UE AtmosphericLightVector!
// Casts true arbitrary-sun-azimuth soft penumbra & inter-ridge shadows across valleys at 0 VSM cost.
float3 L = normalize(float3(SunDir.xy, max(SunDir.z, 0.065)));
float shadowVis = 1.0;
if (curH > BaseDatumM - 20.0)
{
    const float stepDist[8] = { 32.0, 74.0, 145.0, 255.0, 420.0, 660.0, 990.0, 1480.0 };
    const float stepMip[8]  = {  0.5,  0.8,   1.2,   1.6,   2.0,   2.4,   2.8,    3.2 };
    float maxOcc = 0.0;
    float rSpan = max(RMaxM - RMinM, 1.0);
    [unroll]
    for (int i = 0; i < 8; ++i)
    {
        float dM = stepDist[i];
        float3 qM = pM + L * dM;
        float rM = length(qM.xy);
        if (rM > RMinM && rM < RMaxM)
        {
            float su = frac(atan2(qM.y, qM.x) * 0.15915494309);
            float sv = pow(saturate((rM - RMinM) / rSpan), InvGamma);
            float sHNorm = HeightNormalTex.SampleLevel(HeightNormalTexSampler, float2(su, sv), stepMip[i]).b;
            float sH = HMinM + sHNorm * hSpan;
            float pen = saturate(((sH - qM.z) / max(dM * 0.18, 14.0)) * ShSoft);
            maxOcc = max(maxOcc, pen);
        }
    }
    shadowVis = 1.0 - maxOcc;
}

// Physically shaded self-shadow modulation: shadowed valleys retain cool Rayleigh sky fill
float3 shFactor = lerp(ShMinFill * ShSkyTint.rgb, float3(1.0, 1.0, 1.0), shadowVis);
float aoAlbedo = lerp(0.42, 1.08, cavAO);
float3 litAlb = baseAlb * shFactor * aoAlbedo * lerp(1.0, 0.80, wet * 0.65);

// Photometrically bounded valley-mist & aerial contrast shift (complements native UE SkyAtmosphere +
// ExponentialHeightFog without double-brightening distant albedo into snow white!)
float safeSpan = max(AfFullKm - AfStartKm, 0.50);
float dNorm = saturate((distKm - AfStartKm) / safeSpan);
float effMaxFade = clamp(AfMaxFade + wet * 0.10, 0.0, 0.42);
float distHaze = (1.0 - exp(-1.9 * dNorm)) / (1.0 - exp(-1.9)) * effMaxFade;

float elevAboveDatum = max(0.0, curH - BaseDatumM);
float valleyFactor = exp(-elevAboveDatum / MistH);
float valleyMist = valleyFactor * MistDens * saturate((distKm - 0.70) / 2.20) * (1.0 + wet * 0.40);
float totalHaze = saturate(distHaze * lerp(1.12, 0.72, saturate(elevAboveDatum / 360.0)) + valleyMist * (1.0 - distHaze));

// Live sky chroma adaptation + subtle Mie forward-scattering golden glow toward the sun
float3 liveSkyRef = max(SkyTint.rgb, float3(0.08, 0.10, 0.13));
float skyLuma = dot(liveSkyRef, float3(0.2126, 0.7152, 0.0722));
float3 skyChroma = liveSkyRef / max(skyLuma, 0.08);
float cosTheta = dot(V, L);
float g = 0.52;
float hg = (1.0 - g * g) / max(0.15, pow(1.0 + g * g - 2.0 * g * cosTheta, 1.5));
float mieGlow = saturate((hg - 0.35) * 0.16) * (1.0 - wet * 0.65);
float3 sunWarm = float3(1.16, 1.04, 0.88);
float3 hazeCol = AerialTint.rgb * lerp(float3(1.0, 1.0, 1.0), skyChroma, 0.68) * clamp(skyLuma * 1.25, 0.35, 1.05);
hazeCol = lerp(hazeCol, hazeCol * sunWarm * 1.18, mieGlow);

float3 finalCol = lerp(litAlb, hazeCol, totalHaze);
float finalRough = clamp(lerp(RoughF, RoughR, surfClass) - wet * 0.06, 0.78, 0.99);
return float4(max(finalCol, 0.0), finalRough);
""",
        4,
        Pos=wpos, CamPos=cpos, UV0=uv0, SunDir=sun_vec,
        HeightNormalTex=p_hn_tex, BiomeSplatTex=p_bs_tex, CanopyBaseTex=p_cb_tex,
        PolarP=pack_polar, HeightP=pack_height, AtmoP=pack_atmo, SurfP=pack_surf,
        AerialTint=(p_aerial, "RGB"), ShSkyTint=(p_sh_tint, "RGB"), SkyTint=mpc_sky,
    )

    # 2. World-Space High-Res DEM Normal + Band-Limited Resident Rock & Rotated Canopy Micro-Normal
    vista_normal = make_custom(
        mat, -360, 260, "Contender A Vista World Normal and Band-Limited Micro Relief",
        """
float3 pM = Pos * 0.01;
float distKm = length(Pos - CamPos) * 1.0e-5;

float4 hn0 = HeightNormalTex.Sample(HeightNormalTexSampler, UV0);
float surfClass = BiomeSplatTex.Sample(BiomeSplatTexSampler, UV0).a;

// Reconstruct exact world-space eroded DEM normal from 2048x512 atlas
float2 nXY = hn0.rg * 2.0 - 1.0;
float3 nW = normalize(float3(nXY, sqrt(max(0.04, 1.0 - dot(nXY, nXY)))));

// Rotated dual-scale world-space resident rock micro-normal (zero grid/stripe repetition!)
float rockFade = (1.0 - smoothstep(1.30, 3.80, distKm)) * lerp(0.10, 0.52, surfClass);
float2 rockUV1 = pM.xy / 38.0;
float2 rockUV2 = float2(pM.x * 0.7986 - pM.y * 0.6018, pM.x * 0.6018 + pM.y * 0.7986) / 115.0 + float2(0.37, 0.61);
float3 rn1 = RockDetailTex.Sample(RockDetailTexSampler, rockUV1).xyz * 2.0 - 1.0;
float3 rn2 = RockDetailTex.Sample(RockDetailTexSampler, rockUV2).xyz * 2.0 - 1.0;
float2 rockPerturb = (rn1.xy * 0.58 + rn2.xy * 0.42) * rockFade;

// Rotated dual-scale resident conifer canopy micro-normal (genuine leafy tree-crown volume, zero sine stripes!)
float canopyFade = (1.0 - smoothstep(1.10, 3.20, distKm)) * (1.0 - surfClass) * 0.42;
float2 cUV1 = pM.xy / 42.0;
float2 cUV2 = float2(pM.x * 0.7986 - pM.y * 0.6018, pM.x * 0.6018 + pM.y * 0.7986) / 118.0 + float2(0.41, 0.27);
float3 cn1 = CanopyNormTex.Sample(CanopyNormTexSampler, cUV1).xyz * 2.0 - 1.0;
float3 cn2 = CanopyNormTex.Sample(CanopyNormTexSampler, cUV2).xyz * 2.0 - 1.0;
float2 canopyPerturb = (cn1.xy * 0.55 + cn2.xy * 0.45) * canopyFade;

float3 perturbed = normalize(float3(nW.x + rockPerturb.x + canopyPerturb.x,
                                    nW.y + rockPerturb.y + canopyPerturb.y,
                                    max(nW.z, 0.14)));
return perturbed;
""",
        3,
        Pos=wpos, CamPos=cpos, UV0=uv0,
        HeightNormalTex=p_hn_tex, BiomeSplatTex=p_bs_tex, RockDetailTex=p_rk_tex, CanopyNormTex=p_cn_tex,
    )

    # 3. Sky-Hemisphere Cavity AO direct to MP_AMBIENT_OCCLUSION
    vista_ao = make_custom(
        mat, -360, 480, "Vista Cavity AO",
        "return saturate(HeightNormalTex.Sample(HeightNormalTexSampler, UV0).a);",
        1, UV0=uv0, HeightNormalTex=p_hn_tex,
    )

    base_out = make_custom(mat, -20, -160, "Unpack BaseColor", "return E.rgb;", 3, E=vista_color)
    rough_out = make_custom(mat, -20, 0, "Unpack Roughness", "return E.a;", 1, E=vista_color)

    EDIT.connect_material_property(base_out, "", u.MaterialProperty.MP_BASE_COLOR)
    EDIT.connect_material_property(rough_out, "", u.MaterialProperty.MP_ROUGHNESS)
    EDIT.connect_material_property(make_node(mat, "Constant", -20, -80, r=0.0), "", u.MaterialProperty.MP_METALLIC)
    EDIT.connect_material_property(p_spec, "", u.MaterialProperty.MP_SPECULAR)
    EDIT.connect_material_property(vista_normal, "", u.MaterialProperty.MP_NORMAL)
    EDIT.connect_material_property(vista_ao, "", u.MaterialProperty.MP_AMBIENT_OCCLUSION)

    try:
        EDIT.recompile_material(mat)
    except RuntimeError:
        pass
    assert ASSETS.save_loaded_asset(mat, False), "Failed saving M_TrackVistaPanorama"
    u.log(f"[VistaAssets] Built & saved {MAT_DIR}/M_TrackVistaPanorama (WorldNormal, ZeroWPO, 8-step Raymarch)")
    return mat


def create_vista_mi(
    mi_name: str,
    master: u.Material,
    hn_tex: u.Texture2D,
    bs_tex: u.Texture2D,
    *,
    scalars: dict[str, float],
    vectors: dict[str, tuple[float, float, float, float]],
) -> u.MaterialInstanceConstant:
    path = f"{MAT_DIR}/{mi_name}"
    if ASSETS.does_asset_exist(path):
        mi = ASSETS.load_asset(path)
    else:
        mi = TOOLS.create_asset(mi_name, MAT_DIR, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
    assert mi, f"Failed loading/creating {path}"
    EDIT.clear_all_material_instance_parameters(mi)
    EDIT.set_material_instance_parent(mi, master)
    EDIT.set_material_instance_texture_parameter_value(mi, "HeightNormalTex", hn_tex)
    EDIT.set_material_instance_texture_parameter_value(mi, "BiomeSplatTex", bs_tex)
    for k, v in scalars.items():
        EDIT.set_material_instance_scalar_parameter_value(mi, k, float(v))
    for k, v in vectors.items():
        EDIT.set_material_instance_vector_parameter_value(mi, k, u.LinearColor(*v))
    EDIT.update_material_instance(mi)
    assert ASSETS.save_loaded_asset(mi, False)
    u.log(f"[VistaAssets] Saved {path} -> M_TrackVistaPanorama")
    return mi


def import_nanite_mesh(obj_path: Path, mesh_name: str, slot0_mat=None, mat_map: dict | None = None, fallback_err: float = 1.0) -> u.StaticMesh:
    assert obj_path.is_file(), f"Missing OBJ: {obj_path}"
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

    task = u.AssetImportTask()
    task.filename = str(obj_path.resolve())
    task.destination_path = MESH_DIR
    task.destination_name = mesh_name
    task.replace_existing = True
    task.automated = True
    task.save = True
    task.options = opts
    TOOLS.import_asset_tasks([task])

    mesh = ASSETS.load_asset(f"{MESH_DIR}/{mesh_name}")
    assert mesh, f"Failed importing {MESH_DIR}/{mesh_name}"
    if slot0_mat is not None:
        mesh.set_material(0, slot0_mat)
    elif mat_map is not None:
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
    assert ASSETS.save_loaded_asset(mesh, False)
    box = mesh.get_bounding_box()
    u.log(
        f"[VistaAssets] Imported {MESH_DIR}/{mesh_name} (Nanite=True, ZeroDF/ZeroRT) "
        f"X=[{box.min.x:.0f}..{box.max.x:.0f}] Y=[{box.min.y:.0f}..{box.max.y:.0f}] Z=[{box.min.z:.0f}..{box.max.z:.0f}]"
    )
    return mesh


def main() -> None:
    manifest_path = VISTA_SRC / "VistaManifest.json"
    assert manifest_path.is_file(), f"Missing {manifest_path}; run BuildVistaAmphitheaterAssets.py first!"
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    polar = manifest["polar_contract"]
    r_min = float(polar["r_min_m"])
    r_max = float(polar["r_max_m"])
    inv_gamma = 1.0 / float(polar["r_gamma"])

    textures: dict[str, tuple[u.Texture2D, u.Texture2D]] = {}
    for cname in ("Suzuka", "Spa", "Monza"):
        hn = import_vista_texture(VISTA_SRC / f"T_Vista_{cname}_HeightNormal.png", f"T_Vista_{cname}_HeightNormal", srgb=False)
        bs = import_vista_texture(VISTA_SRC / f"T_Vista_{cname}_BiomeSplat.png", f"T_Vista_{cname}_BiomeSplat", srgb=True)
        textures[cname] = (hn, bs)

    master = build_vista_panorama_master(textures["Suzuka"][0], textures["Suzuka"][1])

    circuit_look = {
        "Suzuka": {
            "AerialTint": (0.026, 0.048, 0.080, 1.0),
            "ShadowSkyFillTint": (0.40, 0.56, 0.86, 1.0),
            "ValleyMistDensity": 0.14,
            "ValleyMistHeightM": 135.0,
            "AerialStartKm": 0.95,
            "AerialFullKm": 4.30,
            "AerialMaxFade": 0.20,
            "ShadowSoftness": 3.4,
            "ShadowMinFill": 0.22,
        },
        "Spa": {
            "AerialTint": (0.020, 0.042, 0.072, 1.0),
            "ShadowSkyFillTint": (0.38, 0.54, 0.84, 1.0),
            "ValleyMistDensity": 0.16,
            "ValleyMistHeightM": 155.0,
            "AerialStartKm": 0.90,
            "AerialFullKm": 4.10,
            "AerialMaxFade": 0.20,
            "ShadowSoftness": 3.1,
            "ShadowMinFill": 0.24,
        },
        "Monza": {
            "AerialTint": (0.032, 0.054, 0.088, 1.0),
            "ShadowSkyFillTint": (0.44, 0.58, 0.86, 1.0),
            "ValleyMistDensity": 0.15,
            "ValleyMistHeightM": 150.0,
            "AerialStartKm": 1.15,
            "AerialFullKm": 4.40,
            "AerialMaxFade": 0.24,
            "ShadowSoftness": 3.4,
            "ShadowMinFill": 0.24,
        },
    }

    for cname in ("Suzuka", "Spa", "Monza"):
        cmeta = manifest["circuits"][cname]
        clook = circuit_look[cname]
        hn, bs = textures[cname]
        mi = create_vista_mi(
            f"MI_Vista_{cname}",
            master,
            hn,
            bs,
            scalars={
                "RMinM": r_min,
                "RMaxM": r_max,
                "InvGamma": inv_gamma,
                "HMinM": float(cmeta["h_min_m"]),
                "HMaxM": float(cmeta["h_max_m"]),
                "BaseDatumM": float(cmeta["base_datum_m"]),
                "ValleyMistDensity": clook["ValleyMistDensity"],
                "ValleyMistHeightM": clook["ValleyMistHeightM"],
                "AerialStartKm": clook["AerialStartKm"],
                "AerialFullKm": clook["AerialFullKm"],
                "AerialMaxFade": clook["AerialMaxFade"],
                "ShadowSoftness": clook["ShadowSoftness"],
                "ShadowMinFill": clook["ShadowMinFill"],
                "CanopyRoughness": 0.96,
                "RockRoughness": 0.87,
                "Specular": 0.06,
            },
            vectors={
                "AerialTint": clook["AerialTint"],
                "ShadowSkyFillTint": clook["ShadowSkyFillTint"],
            },
        )
        import_nanite_mesh(
            VISTA_SRC / f"SM_ArchKit_Skyline_VistaRing_{cname}.obj",
            f"SM_ArchKit_Skyline_VistaRing_{cname}",
            slot0_mat=mi,
            fallback_err=1.0,
        )

    # Re-import upgraded low-rise coastal SuzukaCity (retiring 33 m blank grey boxes!)
    city_mat_map = {
        "Concrete": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_Concrete"),
        "Cladding": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_Cladding"),
        "TrimWarm": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_TrimWarm"),
        "RoofMetal": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_RoofMetal"),
        "DarkSteel": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_DarkSteel"),
        "ArdennesSlate": ASSETS.load_asset(f"{MAT_DIR}/MI_Arch_ArdennesSlate"),
    }
    import_nanite_mesh(
        TRACK30_SRC / "SM_ArchKit_Skyline_SuzukaCity.obj",
        "SM_ArchKit_Skyline_SuzukaCity",
        mat_map=city_mat_map,
        fallback_err=1.5,
    )
    u.log("[VistaAssets] CreateVistaPanoramaAssets.py COMPLETE")


if __name__ == "__main__":
    main()
