"""Import Wave B 4-channel UV0 PaintMasks, de-decaled CleanBase maps, and clean OEM McLaren
glass sunstrip into UE 5.9, and upgrade all 5 FIA GT3 body materials (M_<Car>_Body) to the
Wave B Dual-Path GT7-craft automotive shader (retiring all 5 fragile RGB chroma-key formulas!).

Run headless with UE 5.9 Python commandlet:
  UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript \
      -script=<abs_path>/Tools/Vehicle/BuildWaveBCleanPaintMaterials.py \
      -NullRHI -nosound -unattended -nosplash -nop4

Imports under /Game/Vehicle/<Car>/:
  * T_<Car>_BODY_PaintMask  (2048x2048 RGBA, TC_BC7, sRGB=False)
      R = BodyPaintMask, G = CarbonTrimMask, B = AccentZoneMask, A = EmblemMask
  * T_<Car>_BODY_CleanBase  (1024x1024 RGBA, TC_DEFAULT, sRGB=True)
  * T_McLaren720SGT3_GLASS_CleanBaseColor (2048x2048 RGBA, TC_DEFAULT, sRGB=True)

Upgrades all 5 GT3 Body materials (M_GT3Body, M_Porsche992GT3R_Body, M_MercedesAmgGT3Evo_Body,
M_BmwM4GT3_Body, M_McLaren720SGT3_Body) with:
  * ZERO runtime RGB chroma-keying!
  * Dual-path Repaint switch:
      Repaint == 0 -> Authentic RaceLivery (BaseColorTex + MRTex + authored ClearCoat/CoatRoughness)
      Repaint == 1 -> Clean UV0 4-Channel PaintMask FactoryPaint / MinimalistStripe:
        - Fresnel metallic flop + object-space metallic flake sparkle (ported from M_Coachwork)
        - True satin/matte & glossy ClearCoat control (PaintCoat / PaintCoatRoughness)
        - 3D-projected geometric AccentZone (B channel * AccentStrength -> AccentColor)
        - Authentic triplanar 2x2 twill satin-clearcoated carbon fiber on CarbonTrimMask (G channel)
        - Crisp OEM manufacturer crests/badges from CleanBaseTex on EmblemMask (A channel)
"""
from pathlib import Path
import sys
import unreal as u

sys.path.insert(0, str(Path(__file__).resolve().parent))
import VehicleMicroFlakeHelper as vflake
import VehiclePbrConstants as vpbr
import VehicleWetnessHelper as vwet

ROOT = Path(__file__).resolve().parents[2]
OUT_ROOT = ROOT / "Saved" / "WaveB_Outputs"

asset_tools = u.AssetToolsHelpers.get_asset_tools()
assets = u.EditorAssetLibrary
lib = u.MaterialEditingLibrary

CAR_SPECS = [
    {
        "folder": "GT3",
        "dest": "/Game/Vehicle/GT3",
        "prefix": "GT3",
        "body_mat": "M_GT3Body",
        "body_mi": "MI_GT3_Body",
        "multi_uv": True,  # Huracan GT3: Base=UV0, MR=UV1, Normal=UV2, AO=UV3
        "hero_clearcoat": vpbr.RACE_VINYL_COAT_WEIGHT,
        "hero_coat_roughness": vpbr.RACE_VINYL_COAT_ROUGHNESS,
    },
    {
        "folder": "Porsche992GT3R",
        "dest": "/Game/Vehicle/Porsche992GT3R",
        "prefix": "Porsche992GT3R",
        "body_mat": "M_Porsche992GT3R_Body",
        "body_mi": "MI_Porsche992GT3R_Body",
        "multi_uv": False,
        "hero_clearcoat": vpbr.RACE_VINYL_COAT_WEIGHT,
        "hero_coat_roughness": vpbr.RACE_VINYL_COAT_ROUGHNESS,
    },
    {
        "folder": "MercedesAmgGT3Evo",
        "dest": "/Game/Vehicle/MercedesAmgGT3Evo",
        "prefix": "MercedesAmgGT3Evo",
        "body_mat": "M_MercedesAmgGT3Evo_Body",
        "body_mi": "MI_MercedesAmgGT3Evo_Body",
        "multi_uv": False,
        "hero_clearcoat": vpbr.SATIN_MAGNO_COAT_WEIGHT,
        "hero_coat_roughness": vpbr.SATIN_MAGNO_COAT_ROUGHNESS,
    },
    {
        "folder": "BmwM4GT3",
        "dest": "/Game/Vehicle/BmwM4GT3",
        "prefix": "BmwM4GT3",
        "body_mat": "M_BmwM4GT3_Body",
        "body_mi": "MI_BmwM4GT3_Body",
        "multi_uv": False,
        "hero_clearcoat": vpbr.SATIN_MAGNO_COAT_WEIGHT,
        "hero_coat_roughness": vpbr.SATIN_MAGNO_COAT_ROUGHNESS,
    },
    {
        "folder": "McLaren720SGT3",
        "dest": "/Game/Vehicle/McLaren720SGT3",
        "prefix": "McLaren720SGT3",
        "body_mat": "M_McLaren720SGT3_Body",
        "body_mi": "MI_McLaren720SGT3_Body",
        "multi_uv": False,
        "hero_clearcoat": vpbr.RACE_VINYL_COAT_WEIGHT,
        "hero_coat_roughness": vpbr.RACE_VINYL_COAT_ROUGHNESS,
        "clean_glass": True,
    },
]


def import_tex(src_path: Path, dest_folder: str, dest_name: str, kind: str):
    assert src_path.is_file(), f"Missing baked texture: {src_path}"
    task = u.AssetImportTask()
    task.set_editor_property("filename", str(src_path))
    task.set_editor_property("destination_path", dest_folder)
    task.set_editor_property("destination_name", dest_name)
    task.set_editor_property("replace_existing", True)
    task.set_editor_property("automated", True)
    task.set_editor_property("save", False)
    asset_tools.import_asset_tasks([task])
    asset_path = f"{dest_folder}/{dest_name}"
    tex = assets.load_asset(asset_path)
    assert tex is not None, f"Failed to import {asset_path}"
    if kind == "paintmask_bc7":
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_BC7)
        tex.set_editor_property("srgb", False)
        tex.set_editor_property("flip_green_channel", False)
    else:
        tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
        tex.set_editor_property("srgb", True)
        tex.set_editor_property("flip_green_channel", False)
    assert assets.save_loaded_asset(tex, False), f"Failed saving {asset_path}"
    u.log(
        f"[WaveBMat] Imported {asset_path} {tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()} "
        f"comp={tex.get_editor_property('compression_settings')} srgb={tex.get_editor_property('srgb')}"
    )
    return tex


def expression(mat, kind, x, y, **kwargs):
    node = lib.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
    for name, value in kwargs.items():
        node.set_editor_property(name, value)
    return node


def wire(a, b, pin, out=""):
    assert lib.connect_material_expressions(a, out, b, pin), f"wire {a.get_name()}->{b.get_name()}:{pin}"
    return b


def output(node, slot, pin=""):
    assert lib.connect_material_property(node, pin, getattr(u.MaterialProperty, "MP_" + slot)), slot


def scalar(mat, name, default, x, y):
    return expression(mat, "ScalarParameter", x, y, parameter_name=name, default_value=default)


def tex_param(mat, name, texture, uv_index, sampler, x, y):
    uv = expression(mat, "TextureCoordinate", x - 300, y, coordinate_index=uv_index)
    node = expression(
        mat, "TextureSampleParameter2D", x, y,
        parameter_name=name, sampler_type=sampler, texture=texture,
    )
    wire(uv, node, "UVs")
    return node


def custom(mat, x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property("input_name", name)
        inputs.append(pin)
    n = expression(
        mat, "Custom", x, y, description=label, code=code, inputs=inputs,
        output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
    )
    for name, source in sources.items():
        expr, ch = source if isinstance(source, tuple) else (source, "")
        wire(expr, n, name, ch)
    return n


def build_wave_b_body_material(spec, paint_mask_tex, clean_base_tex):
    dest = spec["dest"]
    prefix = spec["prefix"]
    mat_name = spec["body_mat"]
    mat_path = f"{dest}/{mat_name}"

    base_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_BaseColor")
    mr_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_MetallicRoughness")
    nrm_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_Normal")
    assert base_tex and mr_tex and nrm_tex, f"Missing existing BODY textures for {prefix}"

    mat = assets.load_asset(mat_path) if assets.does_asset_exist(mat_path) else asset_tools.create_asset(
        mat_name, dest, u.Material, u.MaterialFactoryNew()
    )
    lib.delete_all_material_expressions(mat)
    # Visuals 3.0 Wave 2: Primary painted GT3 shell runs BLEND_OPAQUE + two_sided=False for Early-Z
    # and fast HWRT reflections (alpha-cutout grille meshes route into sibling M_*_GrilleMasked).
    mat.set_editor_property("two_sided", False)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_CLEAR_COAT)

    multi_uv = spec["multi_uv"]
    base = tex_param(mat, "BaseColorTex", base_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_COLOR, -1200, -700)
    mr = tex_param(mat, "MRTex", mr_tex, 1 if multi_uv else 0, u.MaterialSamplerType.SAMPLERTYPE_MASKS, -1200, -400)
    nrm = tex_param(mat, "NormalTex", nrm_tex, 2 if multi_uv else 0, u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -1200, -100)
    ao_node = tex_param(mat, "AOTex", mr_tex, 3, u.MaterialSamplerType.SAMPLERTYPE_MASKS, -1200, 200) if multi_uv else mr
    pmask = tex_param(mat, "PaintMaskTex", paint_mask_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR, -1200, 500)
    cbase = tex_param(mat, "CleanBaseTex", clean_base_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_COLOR, -1200, 800)

    # Runtime paint parameters
    repaint = scalar(mat, "Repaint", 0.0, -1200, -1100)
    color = expression(mat, "VectorParameter", -1200, -1000, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
    accent_color = expression(mat, "VectorParameter", -1200, -860, parameter_name="AccentColor", default_value=u.LinearColor(0.02, 0.02, 0.02, 1))
    accent_strength = scalar(mat, "AccentStrength", 0.0, -960, -1100)
    metallic = scalar(mat, "Metallic", 0.35, -960, -1000)
    roughness = scalar(mat, "Roughness", 0.22, -960, -900)
    hero_coat = scalar(mat, "ClearCoat", spec["hero_clearcoat"], -960, -800)
    hero_coat_rough = scalar(mat, "CoatRoughness", spec["hero_coat_roughness"], -960, -700)
    paint_coat = scalar(mat, "PaintCoat", vpbr.GLOSS_COAT_WEIGHT, -960, -600)
    paint_coat_rough = scalar(mat, "PaintCoatRoughness", vpbr.GLOSS_COAT_ROUGHNESS, -960, -500)
    flake_strength = scalar(mat, "FlakeStrength", 0.35, -960, -400)
    opacity_scale = scalar(mat, "OpacityScale", 1.0, -960, -300)
    stint_grime = scalar(mat, "StintGrime01", 0.0, -960, -200)

    # Object-space coordinates & view vectors (identical to M_Coachwork)
    cam_vec = expression(mat, "CameraVectorWS", -1200, 1100)
    normal_ws = expression(mat, "VertexNormalWS", -1200, 1200)
    world_pos = expression(mat, "WorldPosition", -1200, 1300)

    local_pos = expression(
        mat, "TransformPosition", -940, 1300,
        transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
        transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
    )
    wire(world_pos, local_pos, "")

    local_normal = expression(
        mat, "Transform", -940, 1200,
        transform_source_type=u.MaterialVectorCoordTransformSource.TRANSFORMSOURCE_WORLD,
        transform_type=u.MaterialVectorCoordTransform.TRANSFORM_LOCAL,
    )
    wire(normal_ws, local_normal, "")

    flake_tex = vflake.create_flake_tex_object(mat, -940, 1020)

    # Visuals 3.0 Wave 2: Mip-filtered stochastic metallic micro-flake + 2x2 twill carbon weave
    # Returns float4(flakeMul, flakeRoughDelta, carbonColorMul, carbonRoughDelta)
    micro_detail = custom(
        mat, -640, 1000, "Visuals 3.0 Mip-filtered flake sparkle & 2x2 carbon twill weave", """
float ndv = saturate(dot(normalize(N), normalize(V)));
float3 an = abs(normalize(LN));
float2 uv = (an.z > an.x && an.z > an.y) ? LP.xy : ((an.y > an.x) ? LP.xz : LP.yz);

float flakeMul = 1.0;
float flakeRough = 0.0;
if (Flake > 0.01)
{
    float3 fN = Texture2DSample(FlakeTex, FlakeTexSampler, uv * (1.0 / 4.8)).xyz * 2.0 - 1.0;
    float sp = saturate(length(fN.xy) * 2.4) * (0.45 + 0.55 * ndv);
    flakeMul += Flake * sp * 0.09;
    flakeRough -= Flake * sp * 0.014;
}

float2 ruv = float2(uv.x * 0.866 - uv.y * 0.5, uv.x * 0.5 + uv.y * 0.866) * 1.90;
// Distance anti-aliasing fade: preserves crisp 2x2 weave in Showroom & close-ups while
// eliminating high-frequency moire shimmer on thin carbon endplates/mirrors at Far Chase.
float weaveFade = 1.0 - smoothstep(0.18, 0.55, max(fwidth(ruv.x), fwidth(ruv.y)));
float2 f = frac(ruv);
float2 id = floor(ruv);
float diag = frac((id.x + id.y) * 0.25);
float isWarp = step(0.5, diag);
float uAlong = isWarp > 0.5 ? f.x : f.y;
float uAcross = isWarp > 0.5 ? f.y : f.x;
float towCrown = sin(uAcross * 3.14159265);
float towArch = sin(uAlong * 3.14159265);
float weaveVal = (0.30 + 0.70 * towCrown) * (0.75 + 0.25 * towArch);
float glint = lerp(0.65, 1.42, isWarp) * (0.75 + 0.40 * ndv);
float carbonMulRaw = lerp(0.35, 1.48, weaveVal) * lerp(0.86, 1.12, saturate(glint * 0.65));
float carbonMulAvg = 1.11 * lerp(0.86, 1.12, saturate(0.65 * (0.75 + 0.40 * ndv)));
float carbonMul = lerp(carbonMulAvg, carbonMulRaw, weaveFade);
float carbonRough = lerp(0.08, -0.05, towCrown) * weaveFade;
return float4(flakeMul, flakeRough, carbonMul, carbonRough);
""",
        4, LP=local_pos, LN=local_normal, N=normal_ws, V=cam_vec, Flake=flake_strength, FlakeTex=flake_tex,
    )

    # Bottom-layer tangent-space micro-normal (mip-filtered metallic flake on paint + 2x2 twill carbon weave on carbon)
    bottom_nrm = custom(
        mat, -280, 560, "Visuals 3.0 ClearCoatBottomNormal (BaseNormal + carbon weave + micro-flake)", """
float3 an = abs(normalize(LN));
float2 uv = (an.z > an.x && an.z > an.y) ? LP.xy : ((an.y > an.x) ? LP.xz : LP.yz);
float2 addXY = float2(0.0, 0.0);

float gCarbon = saturate(PMask.g);
float rPaint = lerp(1.0 - gCarbon, saturate(PMask.r), saturate(Repaint));
if (Flake > 0.01 && rPaint > 0.01)
{
    float3 fN = Texture2DSample(FlakeTex, FlakeTexSampler, uv * (1.0 / 4.8)).xyz * 2.0 - 1.0;
    addXY += fN.xy * (Flake * rPaint * 0.20);
}
if (gCarbon > 0.01)
{
    float2 ruv = float2(uv.x * 0.866 - uv.y * 0.5, uv.x * 0.5 + uv.y * 0.866) * 1.90;
    float weaveFade = 1.0 - smoothstep(0.18, 0.55, max(fwidth(ruv.x), fwidth(ruv.y)));
    float2 f = frac(ruv);
    float2 id = floor(ruv);
    float isWarp = step(0.5, frac((id.x + id.y) * 0.25));
    float uAcross = isWarp > 0.5 ? f.y : f.x;
    float slope = (uAcross - 0.5) * 0.28 * weaveFade * gCarbon;
    addXY += (isWarp > 0.5) ? float2(slope, -slope * 0.35) : float2(-slope * 0.35, slope);
}
return normalize(float3(BaseN.x + addXY.x, BaseN.y + addXY.y, max(BaseN.z, 0.25)));
""",
        3, BaseN=(nrm, "RGB"), LP=local_pos, LN=local_normal, PMask=(pmask, "RGB"), Repaint=repaint, Flake=flake_strength, FlakeTex=flake_tex,
    )

    # M2 Dynamic Vehicle Wetness: top micro-droplets + side speed-driven diagonal rivulets (0 cost/change when dry/Showroom)
    veh_wet = vwet.build_vehicle_wetness_node(mat, local_pos, local_normal, normal_ws, is_glass=False, x=-640, y=1320)

    # Dual-Path BaseColor evaluation (ZERO chroma-keying!)
    # Repaint == 0: authentic RaceLivery BaseColorTex (with subtle optional flake)
    # Repaint == 1: PaintMask 4-channel blend:
    #   CleanBase -> Painted Body (Fresnel flop + flake + AccentZone B) -> Carbon Aero (G) -> OEM Emblem (A)
    base_color = custom(
        mat, -280, -520, "Wave B Dual-Path GT7 BaseColor + M2 Wetness", """
float rp = saturate(Repaint);
float ndv = saturate(dot(normalize(N), normalize(V)));
float grazing = pow(1.0 - ndv, 2.1);

// Path B: Hero RaceLivery (unmodified sponsor livery texture + subtle metallic sheen)
float3 heroRgb = HeroBase * lerp(1.0, Micro.x, 0.35);

// Path A: Clean UV0 4-Channel PaintMask FactoryPaint / MinimalistStripe
float rPaint = saturate(PMask.r);
float gCarbon = saturate(PMask.g);
float bAccent = saturate(PMask.b * saturate(AccentStr));
float aEmblem = saturate(PMaskA);

float3 pigment = lerp(PaintCol, AccentCol, bAccent);
float coatW = smoothstep(0.05, 0.56, PCoat);
// Reduce metallic flop on flat/matte finishes (high PaintCoatRough) so satin looks velvety, not plastic
float glossFactor = saturate(1.0 - max(0.0, PCoatRough - 0.08) * 3.0);
float flop = coatW * saturate(Metal * 1.65) * 0.44 * (0.35 + 0.65 * glossFactor);
float3 deepTone = pigment * pigment * 0.35 + pigment * 0.65;
float3 flopped = lerp(pigment * (1.0 + 0.08 * coatW * ndv), deepTone * (1.0 - flop * 0.52), grazing * coatW);
// Preserve clean panel-gap/cavity AO depth without crushing bright paints
float aoMod = lerp(0.68, 1.0, saturate(AO));
float3 paintedRgb = saturate(flopped * Micro.x * aoMod);

// Exposed motorsport satin-clearcoated 2x2 twill carbon fiber
float3 carbonRgb = saturate(float3(0.017, 0.019, 0.023) * Micro.z * lerp(0.55, 1.0, saturate(AO)));

// Composite: CleanBase hardware -> Painted coachwork -> Exposed carbon aero -> OEM manufacturer crests
float3 cleanRgb = CleanBase;
cleanRgb = lerp(cleanRgb, paintedRgb, rPaint);
cleanRgb = lerp(cleanRgb, carbonRgb, gCarbon);
cleanRgb = lerp(cleanRgb, CleanBase, aEmblem);

float3 finalRgb = lerp(heroRgb, cleanRgb, rp);
// Route B: Deep drenched automotive wet-lacquer chroma richness & grazing depth (0 dry/Showroom change!)
if (Wet.w > 1e-4)
{
    float wetLuma = dot(finalRgb, float3(0.2126, 0.7152, 0.0722));
    // Deepen wet pigment saturation & grazing contrast so overcast metallic gold/paint reads as rich wet lacquer
    float3 richWet = max(lerp(float3(wetLuma, wetLuma, wetLuma), finalRgb, 1.18), 0.0);
    float wetFilmDark = lerp(0.86, 0.76, saturate(gCarbon * 0.85 + (1.0 - glossFactor) * 0.35 + grazing * 0.22));
    // Subtle dark refractive meniscus rim on water-bead slopes gives crisp 3D glossy droplet depth
    float beadRim = saturate(length(Wet.xy) * 2.4) * saturate(Wet.z);
    finalRgb = lerp(finalRgb, richWet * wetFilmDark * (1.0 - beadRim * 0.16), Wet.w);
}
// Visuals 3.0 Wave 4: Subtle progressive lower-sill / rear-wake race-stint grime & rubber patina (0 in Showroom)
if (Grime > 1e-4)
{
    float lowZone = 1.0 - smoothstep(14.0, 52.0, LP.z);
    float rearWake = smoothstep(-85.0, -185.0, LP.x) * (1.0 - smoothstep(42.0, 74.0, LP.z));
    float organicBreakup = 0.72 + 0.28 * sin(LP.x * 0.14 + cos(LP.y * 0.19) * 2.1) * cos(LP.z * 0.22);
    float grimeMask = saturate(max(lowZone, rearWake * 0.80) * organicBreakup * saturate(Grime));
    finalRgb = lerp(finalRgb, finalRgb * 0.62 + float3(0.036, 0.034, 0.031), grimeMask * 0.58);
}
return finalRgb;
""",
        3,
        Repaint=repaint,
        HeroBase=(base, "RGB"),
        CleanBase=(cbase, "RGB"),
        PMask=(pmask, "RGB"),
        PMaskA=(pmask, "A"),
        PaintCol=(color, ""),
        AccentCol=(accent_color, ""),
        AccentStr=accent_strength,
        Metal=metallic,
        PCoat=paint_coat,
        PCoatRough=paint_coat_rough,
        AO=(ao_node, "R"),
        N=normal_ws,
        V=cam_vec,
        Micro=micro_detail,
        Wet=veh_wet,
        LP=local_pos,
        Grime=stint_grime,
    )
    output(base_color, "BASE_COLOR")

    # Dual-Path PBR scalars packed in one clean custom node:
    # float4(Metallic, Roughness, ClearCoat, ClearCoatRoughness)
    # Item 630 Unified Physical PBR Contract (VehiclePbrConstants.py):
    # - Shared Tokuyoshi-Kaplanyan geometric Specular AA (kappa=0.50, tau_max=0.18) on both base & coat
    # - AutoclaveSatinCarbon (Metallic=0.0, Roughness>=0.38, ClearCoat=0.0) on PaintMask.g for Repaint 0 & 1
    # - Physical dielectric water-film wetness blend (targetWaterR=0.04, carbon floor>=0.20)
    pbr_pack = custom(
        mat, -280, -120, "Wave B Dual-Path GT7 PBR Pack + Specular AA + M2 Wetness", f"""
float rp = saturate(Repaint);
float rPaint = saturate(PMask.r);
float gCarbon = saturate(PMask.g);
float bAccent = saturate(PMask.b * saturate(AccentStr));
float aEmblem = saturate(PMaskA);

// Shared Tokuyoshi-Kaplanyan (2019) screen-space geometric Specular AA (kappa=0.50, tau_max=0.18)
{vpbr.GEOMETRIC_SPECULAR_AA_HLSL}

// AutoclaveSatinCarbon physical target (dielectric resin, single-lobe satin strictly > Epic 0.36 clamp)
float carbonRough = clamp({vpbr.AUTOCLAVE_CARBON_ROUGHNESS:.2f} + Micro.w, {vpbr.AUTOCLAVE_CARBON_MIN_ROUGHNESS:.2f}, {vpbr.AUTOCLAVE_CARBON_MAX_ROUGHNESS:.2f});

// Hero RaceLivery PBR (Repaint == 0):
// 1) Exposed carbon aero (PaintMask.g) uses AutoclaveSatinCarbon (Metallic=0, Roughness>=0.38, Coat=0).
// 2) Mirror chrome pixels (e.g. legacy BODY-slot mirror glass) drop ClearCoat & clamp Roughness >= 0.11.
float isMirrorChrome = step(0.85, HeroMR.b) * step(HeroMR.g, 0.06);
float hMetal = lerp(HeroMR.b, {vpbr.AUTOCLAVE_CARBON_METALLIC:.2f}, gCarbon);
float hRough = lerp(max(HeroMR.g, lerp(0.06, 0.11, isMirrorChrome)), carbonRough, gCarbon);
float hCoat = lerp(HCoat, {vpbr.AUTOCLAVE_CARBON_CLEAR_COAT:.2f}, gCarbon) * (1.0 - isMirrorChrome);
float hCoatR = lerp(max(HCoatRough, {vpbr.GLOSS_COAT_ROUGHNESS:.3f}), {vpbr.AUTOCLAVE_CARBON_ROUGHNESS:.2f}, gCarbon);

// Clean FactoryPaint / MinimalistStripe PBR (Repaint == 1)
float coatW = smoothstep(0.05, 0.56, PCoat);
float pMetal = clamp(Metal + saturate(Flake * 1.6) * coatW * 0.16, 0.0, 0.94);
float pRough = clamp(Rough + Micro.y, 0.04, 0.94);
float pCoat = PCoat;
float pCoatR = PCoatRough;

// Dark accent stripes/roofs get a sleek subtle satin-gloss contrast
float accLuma = dot(AccentCol, float3(0.299, 0.587, 0.114));
if (bAccent > 0.01 && accLuma < 0.08)
{{
    pMetal = lerp(pMetal, 0.18, bAccent);
    pRough = lerp(pRough, 0.24, bAccent);
    pCoat = lerp(pCoat, {vpbr.RACE_VINYL_COAT_WEIGHT:.2f}, bAccent);
    pCoatR = lerp(pCoatR, {vpbr.RACE_VINYL_COAT_ROUGHNESS:.3f}, bAccent);
}}

// Neutral hardware default -> Paint -> AutoclaveSatinCarbon -> OEM Emblem
float cMetal = lerp(0.55, pMetal, rPaint);
float cRough = lerp(0.32, pRough, rPaint);
float cCoat = lerp(0.25, pCoat, rPaint);
float cCoatR = lerp(0.16, pCoatR, rPaint);

// AutoclaveSatinCarbon aero (dielectric epoxy resin, single-lobe satin >= 0.38, ClearCoat=0.0)
cMetal = lerp(cMetal, {vpbr.AUTOCLAVE_CARBON_METALLIC:.2f}, gCarbon);
cRough = lerp(cRough, carbonRough, gCarbon);
cCoat = lerp(cCoat, {vpbr.AUTOCLAVE_CARBON_CLEAR_COAT:.2f}, gCarbon);
cCoatR = lerp(cCoatR, {vpbr.AUTOCLAVE_CARBON_ROUGHNESS:.2f}, gCarbon);

// OEM manufacturer emblem crest
cMetal = lerp(cMetal, 0.38, aEmblem);
cRough = lerp(cRough, 0.18, aEmblem);
cCoat = lerp(cCoat, {vpbr.GLOSS_COAT_WEIGHT:.2f}, aEmblem);
cCoatR = lerp(cCoatR, {vpbr.GLOSS_COAT_ROUGHNESS:.3f}, aEmblem);

float outMetal = lerp(hMetal, cMetal, rp);
float outRough = lerp(hRough, cRough, rp);
float outCoat = lerp(hCoat, cCoat, rp);
float outCoatR = lerp(hCoatR, cCoatR, rp);

// Route B: Drenched liquid ClearCoat sheen + crisp glossy 3D bead domes over satin wet film (0 dry/Showroom change!)
if (Wet.w > 1e-4 && isMirrorChrome < 0.5)
{{
    float wetCoverage = saturate(Wet.w * (1.0 - gCarbon * 0.42));
    float targetWaterR = 0.010;
    float substrateFloor = lerp(targetWaterR, {vpbr.AUTOCLAVE_CARBON_WET_MIN_ROUGHNESS:.2f}, gCarbon);
    // Sharp specular separation (0.006 crystal water-bead domes over 0.062 wet-sheet film!)
    float beadCoatR = lerp(0.062, 0.006, saturate(Wet.z * 1.55));
    outCoat = lerp(outCoat, max(outCoat, 1.0 - gCarbon * 0.82), wetCoverage);
    outCoatR = lerp(outCoatR, max(substrateFloor, beadCoatR), wetCoverage);
    outRough = lerp(outRough, max(substrateFloor, min(outRough, 0.10)), wetCoverage * 0.78);
}}

// Visuals 3.0 Wave 4: Progressive lower-sill stint grime subtly raises base & clearcoat roughness (0 in Showroom)
if (Grime > 1e-4 && isMirrorChrome < 0.5)
{{
    float lowZone = 1.0 - smoothstep(14.0, 52.0, LP.z);
    float rearWake = smoothstep(-85.0, -185.0, LP.x) * (1.0 - smoothstep(42.0, 74.0, LP.z));
    float grimeMask = saturate(max(lowZone, rearWake * 0.80) * saturate(Grime));
    outRough = clamp(outRough + grimeMask * 0.18, 0.04, 0.94);
    outCoatR = clamp(outCoatR + grimeMask * 0.10, {vpbr.WATER_FILM_TARGET_ROUGHNESS:.2f}, {vpbr.AUTOCLAVE_CARBON_MAX_ROUGHNESS:.2f});
}}

// Hybrid P0-3 (Contender B): Decoupled Tokuyoshi-Kaplanyan Specular AA — full aaVar on metallic
// basecoat & satin finishes (>= 0.25), tightly capped aaVarCoat (min(nVar * 0.12, 0.0080)) on
// smooth gloss clearcoat (< 0.25) so curved GT3 bodywork stays <= ~0.096 (< Epic RadianceCache 0.18).
outRough = sqrt(saturate(outRough * outRough + aaVar));
float coatAA = (outCoatR < 0.25) ? aaVarCoat : aaVar;
outCoatR = sqrt(saturate(outCoatR * outCoatR + coatAA));

return float4(outMetal, outRough, outCoat, outCoatR);
""",
        4,
        Repaint=repaint,
        HeroMR=(mr, "RGB"),
        PMask=(pmask, "RGB"),
        PMaskA=(pmask, "A"),
        AccentStr=accent_strength,
        AccentCol=(accent_color, ""),
        Metal=metallic,
        Rough=roughness,
        Flake=flake_strength,
        HCoat=hero_coat,
        HCoatRough=hero_coat_rough,
        PCoat=paint_coat,
        PCoatRough=paint_coat_rough,
        Micro=micro_detail,
        N=normal_ws,
        Wet=veh_wet,
        LP=local_pos,
        Grime=stint_grime,
    )

    def mask_ch(src, r=False, g=False, b=False, a=False, x=-80, y=0):
        m = expression(mat, "ComponentMask", x, y, r=r, g=g, b=b, a=a)
        wire(src, m, "")
        return m

    pbr_metal = mask_ch(pbr_pack, r=True, x=-80, y=-180)
    pbr_rough = mask_ch(pbr_pack, g=True, x=-80, y=-100)
    pbr_coat = mask_ch(pbr_pack, b=True, x=-80, y=-20)
    pbr_coatr = mask_ch(pbr_pack, a=True, x=-80, y=60)

    output(pbr_metal, "METALLIC")
    output(pbr_rough, "ROUGHNESS")
    output(pbr_coat, "CUSTOM_DATA0")
    output(pbr_coatr, "CUSTOM_DATA1")

    # Standard dielectric Fresnel law (IOR 1.50 -> F0 = 0.04 -> UE default Specular = 0.50; zero unphysical 0.62 boost).
    output(ao_node, "AMBIENT_OCCLUSION", "R")
    wet_nrm = vwet.apply_wetness_to_normal(mat, (nrm, "RGB"), veh_wet, x=140, y=220)
    output(wet_nrm, "NORMAL")
    vflake.wire_clearcoat_bottom_normal(mat, bottom_nrm, 140, 440)

    # Route B-v3: Dual-Crescent Convex Water-Dome Micro-Lens Optics (strictly 0 when dry/Showroom!)
    # Upper sky-facing Fresnel meniscus glint + lower internal-reflection paint-hue caustic!
    sky_dist_paint = expression(mat, "SkyAtmosphereDistantLightScatteredLuminance", -220, 740)
    bead_optics = custom(
        mat, 140, 660, "Route B-v3 Dual-Crescent Convex Paint Water-Dome Micro-Lens Optics (0 dry/Showroom)", """
if (Wet.w <= 1e-4 || Wet.z <= 1e-4) return float3(0.0, 0.0, 0.0);
float slopeLen = length(Wet.xy);
float rim = smoothstep(0.04, 0.28, slopeLen) * saturate(Wet.z) * saturate(Wet.w);
if (rim <= 1e-4) return float3(0.0, 0.0, 0.0);

// Upper meniscus catches crisp sky Fresnel reflection; lower meniscus focuses internal caustic in paint's own hue!
float2 sDir = Wet.xy / max(slopeLen, 1e-4);
float upperCrescent = pow(saturate(sDir.y * 0.65 - sDir.x * 0.35 + 0.35), 2.8) * rim;
float lowerCaustic = pow(saturate(-sDir.y * 0.65 + sDir.x * 0.35 + 0.30), 2.6) * rim;
float ndv = saturate(dot(normalize(N), normalize(V)));
float fresnel = 0.14 + 0.86 * pow(1.0 - ndv, 3.2);
float3 physSky = clamp(SkyDist, float3(0.02, 0.025, 0.035), float3(1.15, 1.22, 1.32));
float3 skyGlint = physSky * (upperCrescent * (0.42 + 0.72 * fresnel));
float3 paintCaustic = BaseCol * (lowerCaustic * (0.35 + 0.35 * dot(physSky, float3(0.2126, 0.7152, 0.0722))));
return clamp(skyGlint + paintCaustic, 0.0, 2.2);
""",
        3,
        Wet=veh_wet,
        N=normal_ws,
        V=cam_vec,
        SkyDist=(sky_dist_paint, ""),
        BaseCol=base_color,
    )
    output(bead_optics, "EMISSIVE_COLOR")

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[WaveBMat] Saved upgraded Visuals 3.0 OPAQUE dual-normal material {mat_path}")
    return mat


def build_grille_masked_material(spec):
    """Visuals 3.0 Wave 2 + Hybrid P0-3 (Contender B): Dedicated lean BLEND_MASKED + two_sided=True
    material for split GT3 grille cutouts WITH PaintMask/CleanBase Repaint support (eliminates
    Porsche 992 GT3 R Rexy emerald-green paint bleed on both rear deck vent and front bumper grille
    when repainted to FactoryPaint / MinimalistStripe!) while preserving matte roughness >= 0.42."""
    dest = spec["dest"]
    prefix = spec["prefix"]
    mat_name = f"M_{prefix}_GrilleMasked"
    mat_path = f"{dest}/{mat_name}"

    base_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_BaseColor")
    mr_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_MetallicRoughness")
    nrm_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_Normal")
    pmask_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_PaintMask")
    cbase_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_CleanBase")
    assert base_tex and mr_tex and nrm_tex, f"Missing existing BODY textures for {prefix}"

    mat = assets.load_asset(mat_path) if assets.does_asset_exist(mat_path) else asset_tools.create_asset(
        mat_name, dest, u.Material, u.MaterialFactoryNew()
    )
    lib.delete_all_material_expressions(mat)
    mat.set_editor_property("two_sided", True)
    mat.set_editor_property("blend_mode", u.BlendMode.BLEND_MASKED)
    mat.set_editor_property("opacity_mask_clip_value", 0.333)
    mat.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)

    multi_uv = spec["multi_uv"]
    base = tex_param(mat, "BaseColorTex", base_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_COLOR, -900, -400)
    mr = tex_param(mat, "MRTex", mr_tex, 1 if multi_uv else 0, u.MaterialSamplerType.SAMPLERTYPE_MASKS, -900, -100)
    nrm = tex_param(mat, "NormalTex", nrm_tex, 2 if multi_uv else 0, u.MaterialSamplerType.SAMPLERTYPE_NORMAL, -900, 200)
    ao_node = tex_param(mat, "AOTex", mr_tex, 3, u.MaterialSamplerType.SAMPLERTYPE_MASKS, -900, 460) if multi_uv else mr

    if pmask_tex and cbase_tex:
        pmask = tex_param(mat, "PaintMaskTex", pmask_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR, -900, 740)
        cbase = tex_param(mat, "CleanBaseTex", cbase_tex, 0, u.MaterialSamplerType.SAMPLERTYPE_COLOR, -900, 1020)
        repaint = scalar(mat, "Repaint", 0.0, -900, -760)
        color = expression(mat, "VectorParameter", -900, -680, parameter_name="Color", default_value=u.LinearColor(1, 1, 1, 1))
        accent_color = expression(mat, "VectorParameter", -900, -560, parameter_name="AccentColor", default_value=u.LinearColor(0.02, 0.02, 0.02, 1))
        accent_strength = scalar(mat, "AccentStrength", 0.0, -640, -760)
        grille_col = custom(
            mat, -320, -420, "Hybrid P0-3 Repaint-Aware GrilleMasked BaseColor (Zero Livery Bleed)",
            """
float rp = saturate(Repaint);
if (rp < 0.01) return HeroBase;
float rPaint = saturate(PMask.r);
float gCarbon = saturate(PMask.g);
float bAccent = saturate(PMask.b * saturate(AccentStr));
// Dark neutral charcoal/anodized mesh for grille openings; painted surround matches active FactoryPaint cleanly!
float3 pigment = lerp(PaintCol, AccentCol, bAccent) * lerp(0.68, 1.0, saturate(AO));
float3 meshCol = float3(0.022, 0.024, 0.028) * lerp(0.55, 1.0, saturate(AO));
float3 cleanCol = lerp(meshCol, pigment, rPaint * (1.0 - gCarbon));
return lerp(HeroBase, cleanCol, rp);
""",
            3,
            HeroBase=(base, "RGB"),
            PMask=(pmask, "RGB"),
            Repaint=repaint,
            PaintCol=(color, ""),
            AccentCol=(accent_color, ""),
            AccentStr=accent_strength,
            AO=(ao_node, "R"),
        )
        output(grille_col, "BASE_COLOR")
    else:
        output(base, "BASE_COLOR", "RGB")

    grille_rough = expression(mat, "Max", -240, 120)
    wire(mr, grille_rough, "A", "G")
    wire(expression(mat, "Constant", -420, 210, r=0.42), grille_rough, "B")

    output(mr, "METALLIC", "B")
    output(grille_rough, "ROUGHNESS")
    output(ao_node, "AMBIENT_OCCLUSION", "R")
    output(nrm, "NORMAL", "RGB")
    output(base, "OPACITY_MASK", "A")

    assert assets.save_loaded_asset(mat, False), f"Failed saving {mat_path}"
    u.log(f"[WaveBMat] Saved repaint-aware split masked grille material {mat_path}")

    # Create sibling UMaterialInstanceConstant (MI_*_GrilleMasked) so every GT3 shell slot binds an MI
    mi_name = f"MI_{prefix}_GrilleMasked"
    mi_path = f"{dest}/{mi_name}"
    mi = assets.load_asset(mi_path) if assets.does_asset_exist(mi_path) else asset_tools.create_asset(
        mi_name, dest, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew()
    )
    lib.set_material_instance_parent(mi, mat)
    if pmask_tex and cbase_tex:
        lib.set_material_instance_texture_parameter_value(mi, "PaintMaskTex", pmask_tex)
        lib.set_material_instance_texture_parameter_value(mi, "CleanBaseTex", cbase_tex)
    lib.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False), f"Failed saving {mi_path}"
    u.log(f"[WaveBMat] Saved split masked grille MI {mi_path}")
    return mat


def update_body_instance(spec, body_mat, paint_mask_tex, clean_base_tex):
    dest = spec["dest"]
    prefix = spec["prefix"]
    mi_path = f"{dest}/{spec['body_mi']}"
    mi = assets.load_asset(mi_path)
    assert mi is not None, f"Missing {mi_path}"
    lib.set_material_instance_parent(mi, body_mat)

    base_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_BaseColor")
    mr_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_MetallicRoughness")
    nrm_tex = assets.load_asset(f"{dest}/T_{prefix}_BODY_Normal")

    lib.set_material_instance_texture_parameter_value(mi, "BaseColorTex", base_tex)
    lib.set_material_instance_texture_parameter_value(mi, "MRTex", mr_tex)
    lib.set_material_instance_texture_parameter_value(mi, "NormalTex", nrm_tex)
    if spec["multi_uv"]:
        lib.set_material_instance_texture_parameter_value(mi, "AOTex", mr_tex)
    lib.set_material_instance_texture_parameter_value(mi, "PaintMaskTex", paint_mask_tex)
    lib.set_material_instance_texture_parameter_value(mi, "CleanBaseTex", clean_base_tex)

    lib.set_material_instance_scalar_parameter_value(mi, "OpacityScale", 1.0)
    lib.set_material_instance_scalar_parameter_value(mi, "Repaint", 0.0)
    lib.set_material_instance_scalar_parameter_value(mi, "AccentStrength", 0.0)
    lib.set_material_instance_scalar_parameter_value(mi, "ClearCoat", spec["hero_clearcoat"])
    lib.set_material_instance_scalar_parameter_value(mi, "CoatRoughness", spec["hero_coat_roughness"])
    lib.set_material_instance_scalar_parameter_value(mi, "FlakeStrength", 0.35)
    lib.update_material_instance(mi)
    assert assets.save_loaded_asset(mi, False), f"Failed saving {mi_path}"
    u.log(f"[WaveBMat] Updated material instance {mi_path}")


def load_or_import_tex(src_path: Path, dest_folder: str, dest_name: str, kind: str, materials_only: bool):
    asset_path = f"{dest_folder}/{dest_name}"
    if materials_only or not src_path.is_file():
        tex = assets.load_asset(asset_path)
        assert tex is not None, f"Missing existing texture {asset_path} (and source PNG {src_path} absent)"
        u.log(f"[WaveBMat] Reusing existing texture {asset_path}")
        return tex
    return import_tex(src_path, dest_folder, dest_name, kind)


def main():
    import os
    materials_only = os.getenv("WAVEB_MATERIALS_ONLY") == "1"
    for spec in CAR_SPECS:
        folder = spec["folder"]
        dest = spec["dest"]
        prefix = spec["prefix"]
        src_dir = OUT_ROOT / folder

        pm_tex = load_or_import_tex(
            src_dir / f"T_{prefix}_BODY_PaintMask.png",
            dest, f"T_{prefix}_BODY_PaintMask", "paintmask_bc7", materials_only,
        )
        cb_tex = load_or_import_tex(
            src_dir / f"T_{prefix}_BODY_CleanBase.png",
            dest, f"T_{prefix}_BODY_CleanBase", "color", materials_only,
        )
        if spec.get("clean_glass"):
            load_or_import_tex(
                src_dir / f"T_{prefix}_GLASS_CleanBaseColor.png",
                dest, f"T_{prefix}_GLASS_CleanBaseColor", "color", materials_only,
            )

        body_mat = build_wave_b_body_material(spec, pm_tex, cb_tex)
        build_grille_masked_material(spec)
        update_body_instance(spec, body_mat, pm_tex, cb_tex)

    u.log("[WaveBMat] All 5 FIA GT3 Wave B textures & dual-path shaders built successfully!")


main()
