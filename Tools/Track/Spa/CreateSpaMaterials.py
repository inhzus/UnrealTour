"""Import Spa-Francorchamps P0 2K/1K PBR textures into /Game/Track/Spa/Textures/
and author all Spa P0 materials under /Game/Track/Spa/Materials/:
  - M_SpaAsphalt   : 2K anti-smear Belgian SMA asphalt + rubber racing line + woven emerald astroturf
  - M_SpaKerb      : Classic Spa bright FIA Red-Yellow painted concrete kerbs with bevel wear & scuffing
  - M_SpaRunoff    : 2K world-aligned runoff tarmac + Spa green/red-yellow edge markings + GroundMask Height-Lerp
  - M_SpaGravel    : 2K Ardennes pebbles + curve-following FIA raked furrows + GroundMask Height-Lerp
  - M_SpaTerrain   : Nanite 2K lush dark-green Ardennes forest turf + 2048x2048 Height-Lerp verge/mud + slate slopes
  - M_SpaArmco     : Nanite biplanar galvanized corrugated Armco guardrail
  - M_SpaTyreWall  : Nanite biplanar stacked FIA rubber tyre barrier
  - M_SpaStructure : Nanite biplanar cast formwork concrete for Spa pits/stands/gantry
  - M_SpaCore      : Nanite general biplanar fallback material

Run as an Unreal Python commandlet after BuildSpaPBRTextures.py:
    UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended \
        -nosplash -nop4 -run=pythonscript -script=Tools/Track/Spa/CreateSpaMaterials.py
"""

from __future__ import annotations

import struct
import sys
import zlib
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parents[1])
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

ROOT = Path(__file__).resolve().parents[3]
SRC = ROOT / "Saved" / "SpaPBR"
TEX_FOLDER = "/Game/Track/Spa/Textures"
MAT_FOLDER = "/Game/Track/Spa/Materials"

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
noise = assets.load_asset("/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq")
assert noise, "Missing engine tiling noise"

WRAP_SHARED = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP_SHARED = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS
FROM_ASSET = u.SamplerSourceMode.SSM_FROM_TEXTURE_ASSET

weather_mpc = assets.load_asset("/Game/Rendering/MPC_TourWeather")
assert weather_mpc, "Missing /Game/Rendering/MPC_TourWeather"
t_wetness_default = assets.load_asset("/Game/Rendering/T_TrackWetness_Default")
assert t_wetness_default, "Missing /Game/Rendering/T_TrackWetness_Default"


def import_spa_textures() -> dict[str, u.Texture2D]:
    expected = [
        "T_Spa_Asphalt_Base", "T_Spa_Asphalt_Normal", "T_Spa_Asphalt_ORM",
        "T_Spa_AsphaltRunoff_Base", "T_Spa_AsphaltRunoff_Normal", "T_Spa_AsphaltRunoff_ORM",
        "T_Spa_KerbConcrete_Normal", "T_Spa_KerbConcrete_ORM",
        "T_Spa_Astroturf_Base", "T_Spa_Astroturf_Normal", "T_Spa_Astroturf_ORM",
        "T_Spa_GravelArdennes_Base", "T_Spa_GravelArdennes_Normal", "T_Spa_GravelArdennes_ORM",
        "T_Spa_GrassArdennes_Base", "T_Spa_GrassArdennes_Normal", "T_Spa_GrassArdennes_ORM",
        "T_Spa_SoilArdennes_Base", "T_Spa_SoilArdennes_Normal", "T_Spa_SoilArdennes_ORM",
        "T_Spa_SlateRock_Base", "T_Spa_SlateRock_Normal", "T_Spa_SlateRock_ORM",
        "T_Spa_Armco_Normal", "T_Spa_Armco_ORM",
        "T_Spa_RubberTyre_Normal", "T_Spa_RubberTyre_ORM",
        "T_Spa_Concrete_Normal", "T_Spa_Concrete_ORM",
    ]
    pngs = [p for p in sorted(SRC.glob("T_Spa_*.png")) if p.stem != "T_Spa_GroundMask_Default"] if SRC.exists() else []
    tasks = []
    for png in pngs:
        task = u.AssetImportTask()
        task.filename = str(png.resolve())
        task.destination_path = TEX_FOLDER
        task.destination_name = png.stem
        task.replace_existing = True
        task.automated = True
        task.save = False
        tasks.append(task)
    if tasks:
        tools.import_asset_tasks(tasks)

    imported_stems = {p.stem for p in pngs}
    loaded: dict[str, u.Texture2D] = {}
    for stem in sorted(set(expected) | imported_stems):
        asset_path = f"{TEX_FOLDER}/{stem}"
        tex = assets.load_asset(asset_path)
        assert tex, f"Missing Spa texture {asset_path}; run BuildSpaPBRTextures.py first"
        if stem in imported_stems:
            if stem.endswith("_Normal"):
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_NORMALMAP)
                tex.set_editor_property("srgb", False)
            elif stem.endswith("_ORM"):
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_MASKS)
                tex.set_editor_property("srgb", False)
            else:
                tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_DEFAULT)
                tex.set_editor_property("srgb", True)
            tex.set_editor_property("filter", u.TextureFilter.TF_TRILINEAR)
            assert assets.save_loaded_asset(tex, False)
            u.log(f"Imported {asset_path} ({tex.blueprint_get_size_x()}x{tex.blueprint_get_size_y()})")
        loaded[stem] = tex
    return loaded


def ensure_spa_ground_mask_default() -> u.Texture2D:
    asset_path = f"{TEX_FOLDER}/T_Spa_GroundMask_Default"
    tex = assets.load_asset(asset_path) if assets.does_asset_exist(asset_path) else None
    if not tex:
        SRC.mkdir(parents=True, exist_ok=True)
        png_path = SRC / "T_Spa_GroundMask_Default.png"

        def chunk(tag: bytes, data: bytes) -> bytes:
            return (
                struct.pack(">I", len(data))
                + tag
                + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)
            )

        w, h = 4, 4
        raw = b"".join(b"\x00" + b"\xff\xff\xff\xff" * w for _ in range(h))
        png = (
            b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 6, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(raw, 6))
            + chunk(b"IEND", b"")
        )
        png_path.write_bytes(png)

        task = u.AssetImportTask()
        task.filename = str(png_path.resolve())
        task.destination_path = TEX_FOLDER
        task.destination_name = "T_Spa_GroundMask_Default"
        task.replace_existing = True
        task.automated = True
        task.save = False
        tools.import_asset_tasks([task])

        tex = assets.load_asset(asset_path)
    assert tex, "Failed creating T_Spa_GroundMask_Default"
    tex.set_editor_property("srgb", False)
    tex.set_editor_property("compression_settings", u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property("filter", u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property("address_x", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("address_y", u.TextureAddress.TA_CLAMP)
    tex.set_editor_property("mip_gen_settings", u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    assert assets.save_loaded_asset(tex, False)
    return tex


tex = import_spa_textures()
gm_default = ensure_spa_ground_mask_default()


def open_mat(name: str, nanite: bool = False, two_sided: bool = False) -> u.Material:
    path = f"{MAT_FOLDER}/{name}"
    m = (
        assets.load_asset(path)
        if assets.does_asset_exist(path)
        else tools.create_asset(name, MAT_FOLDER, u.Material, u.MaterialFactoryNew())
    )
    edit.delete_all_material_expressions(m)
    m.set_editor_property("two_sided", two_sided)
    m.set_editor_property("blend_mode", u.BlendMode.BLEND_OPAQUE)
    m.set_editor_property("shading_model", u.MaterialShadingModel.MSM_DEFAULT_LIT)
    if nanite:
        edit.set_base_material_usage(m, u.MaterialUsage.MATUSAGE_NANITE)
    return m


def make_builder(mat: u.Material):
    def node(kind: str, x: int, y: int, **props):
        n = edit.create_material_expression(mat, getattr(u, "MaterialExpression" + kind), x, y)
        for key, value in props.items():
            n.set_editor_property(key, value)
        return n

    def output(expr, key: str):
        assert edit.connect_material_property(expr, "", getattr(u.MaterialProperty, "MP_" + key))

    def shader(x: int, y: int, label: str, code: str, size: int, **sources):
        inputs = []
        for sname in sources:
            pin = u.CustomInput()
            pin.set_editor_property("input_name", sname)
            inputs.append(pin)
        n = node(
            "Custom",
            x,
            y,
            description=label,
            code=code,
            inputs=inputs,
            output_type=getattr(u.CustomMaterialOutputType, "CMOT_FLOAT" + str(size)),
        )
        for sname, source in sources.items():
            expression, channel = source if isinstance(source, tuple) else (source, "")
            assert edit.connect_material_expressions(expression, channel, n, sname)
        return n

    def tex_sample(texture, uv_expr, x: int, y: int, stype, shared=WRAP_SHARED):
        n = node("TextureSample", x, y, texture=texture, sampler_type=stype, sampler_source=shared)
        assert edit.connect_material_expressions(uv_expr, "", n, "UVs")
        return n

    def sample_ground_mask(wpos, x: int, y: int):
        bounds = node(
            "VectorParameter",
            x - 480,
            y + 120,
            parameter_name="GroundMaskBounds",
            default_value=u.LinearColor(-150000.0, -150000.0, 1.0 / 300000.0, 1.0 / 300000.0),
        )
        bounds4 = node("AppendVector", x - 260, y + 120)
        assert edit.connect_material_expressions(bounds, "", bounds4, "A")
        assert edit.connect_material_expressions(bounds, "A", bounds4, "B")
        gm_uv = shader(
            x - 80,
            y,
            "Spa GroundMask world UV",
            "return saturate((Pos.xy - Bounds.xy) * Bounds.zw);",
            2,
            Pos=wpos,
            Bounds=bounds4,
        )
        gm_tex = node(
            "TextureSampleParameter2D",
            x + 160,
            y,
            texture=gm_default,
            parameter_name="GroundMask",
            sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
            sampler_source=CLAMP_SHARED,
        )
        assert edit.connect_material_expressions(gm_uv, "", gm_tex, "UVs")
        gm4 = node("AppendVector", x + 400, y)
        assert edit.connect_material_expressions(gm_tex, "", gm4, "A")
        assert edit.connect_material_expressions(gm_tex, "A", gm4, "B")
        return gm4

    return node, output, shader, tex_sample, sample_ground_mask


def save_mat(mat: u.Material):
    assert assets.save_loaded_asset(mat, False)
    u.log("Saved " + mat.get_path_name())


# P1.0-C3: Named wet-road PBR CSE constants (zero magic numbers; 100% visual parity with Wave 2A).
WET_DRY_EPSILON = 1e-4                   # Minimum Wet.r*Showroom before wet shading activates
WET_WHITE_LINE_INNER_LO_M = 7.28         # m, FIA white edge-line inner blend start
WET_WHITE_LINE_INNER_HI_M = 7.36         # m, FIA white edge-line inner blend end
WET_WHITE_LINE_OUTER_LO_M = 7.48         # m, FIA white edge-line outer blend start
WET_WHITE_LINE_OUTER_HI_M = 7.54         # m, FIA white edge-line outer blend end
WET_ASTRO_INNER_LO_M = 8.64              # m, astroturf strip inner blend start
WET_ASTRO_INNER_HI_M = 8.70              # m, astroturf strip inner blend end
WET_ASTRO_OUTER_LO_M = 9.46              # m, Spa astroturf outer blend start
WET_ASTRO_OUTER_HI_M = 9.52              # m, Spa astroturf outer blend end
WET_ASTRO_TINT_MIN_G = 0.08              # Vertex green threshold identifying astroturf
WET_ASTRO_TINT_MAX_R = 0.08              # Vertex red ceiling identifying astroturf
WET_DRY_LINE_WET_REDUCTION = 0.72        # Dry-line groove wetness reduction factor
WET_DRY_LINE_PUDDLE_REDUCTION = 0.92     # Dry-line groove puddle suppression factor
WET_ASPHALT_DARK_TARGET = 0.40           # Item 457 M1: deep porous soaked wet tarmac albedo darkening
WET_PAINT_DARK_TARGET = 0.70             # Wet white-line/kerb albedo darkening multiplier
WET_ASTRO_DARK_TARGET = 0.68             # Wet astroturf albedo darkening multiplier
WET_PUDDLE_ALBEDO_LO = 0.168             # Puddle albedo darkening ramp start (~2.02 mm)
WET_PUDDLE_ALBEDO_HI = 0.275             # Puddle albedo darkening ramp end (~3.30 mm)
WET_PUDDLE_ALBEDO_TINT = 0.84            # Deep standing puddle cool-slate albedo multiplier
WET_ASPHALT_SPEC = 0.62                  # Wet asphalt dielectric specular
WET_ASTRO_SPEC = 0.24                    # Wet astroturf dielectric specular
WET_SPEC_MIN = 0.14                      # Lower clamp for dielectric specular
WET_SPEC_MAX = 0.68                      # Upper clamp for dielectric specular
WET_FILM_MIN_ROUGH = 0.155               # Item 457 M1: aggregate-valley glossy wet film floor
WET_FILM_VALLEY_ROUGH = 0.165            # Wet film micro-valley glossy target roughness
WET_FILM_PEAK_ROUGH = 0.320              # Exposed aggregate stone crown roughness (kills ice-rink!)
WET_FILM_DRY_LINE_ROUGH = 0.58           # Driven dry-line / transient tire water-wake matte roughness
WET_PUDDLE_FREQ_X = 0.0014               # rad/cm, organic puddle basin X frequency
WET_PUDDLE_FREQ_Y1 = 0.0021              # rad/cm, organic puddle domain-warp Y frequency
WET_PUDDLE_WARP_AMP = 1.7                # rad, organic puddle domain-warp amplitude
WET_PUDDLE_FREQ_Y2 = 0.0019              # rad/cm, organic puddle cosine Y frequency
WET_PUDDLE_FREQ_X2 = 0.0008              # rad/cm, organic puddle cosine X frequency
WET_PUDDLE_VAR_AMP = 0.115               # Multi-octave organic puddle & basin edge perturbation amplitude
WET_PUDDLE_VAR_GATE_LO = 0.015           # Minimum puddleBase before organic trig activates
WET_PUDDLE_VAR_GATE_HI = 0.09            # Full organic puddle perturbation threshold
WET_PUDDLE_MASK_LO = 0.168               # Item 457 M1: organic basin puddle ramp start (~2.02 mm, ~60% textured / ~40% puddles)
WET_PUDDLE_MASK_HI = 0.255               # Standing puddle mask ramp end (~3.06 mm)
WET_PUDDLE_AGG_INTERLOCK = 0.052         # 2K aggregate height-lerp puddle border interlock
WET_PUDDLE_CLAMP_EPS = 0.04              # Below this puddleMask, enforce wetFilm >= WET_FILM_MIN_ROUGH
WET_PUDDLE_NEAR_ROUGH_LO = 0.058         # Shallow standing puddle roughness
WET_PUDDLE_NEAR_ROUGH_HI = 0.030         # Deep standing puddle mirror roughness
WET_PUDDLE_DEPTH_LO = 0.168              # Puddle roughness depth ramp start
WET_PUDDLE_DEPTH_HI = 0.42               # Puddle roughness depth ramp end
WET_PUDDLE_DIST_RAMP_START_CM = 8000.0   # 80 m -> start ramping wet/puddle roughness toward 0.28
WET_PUDDLE_DIST_RAMP_END_CM = 16000.0    # 160 m -> distant specular AA ramp complete
WET_PUDDLE_FAR_MIN_ROUGH = 0.28          # Far roughness floor (locks RenderStability <= 1.40)
WET_SPEC_AA_VAR_SCALE = 0.55             # Tokuyoshi-Kaplanyan normal variance weight
WET_SPEC_AA_MAX_R2 = 0.16                # Tokuyoshi-Kaplanyan roughness^2 clamp
WET_ASTRO_MIN_ROUGH = 0.50               # Matte astroturf wet roughness floor
WET_ASTRO_TARGET_ROUGH = 0.56            # Matte astroturf wet target roughness
WET_ROUGH_MIN = 0.030                    # Global wet-road minimum roughness
WET_ROUGH_MAX = 0.96                     # Global wet-road maximum roughness
WET_PUDDLE_NORM_EPS = 1e-3               # Early-out threshold for wet ripple/puddle normal update
WET_RIPPLE_FADE_START_CM = 1400.0        # 14 m -> begin high-freq micro raindrop ripple distance fade
WET_RIPPLE_FADE_END_CM = 2800.0          # 28 m -> zero micro ripples beyond 28 m (zero shimmer!)
WET_RIPPLE_AMT_EPS = 0.008               # Skip Voronoi ripple loop when contribution negligible
WET_RIPPLE_SCALE_1 = 5.20                # 1/m, ~16 cm physical macro raindrop impact cells
WET_RIPPLE_SPEED_1 = 1.65                # Hz, macro micro-ripple expansion rate
WET_RIPPLE_WEIGHT_1 = 0.48               # Macro micro-ripple layer weight
WET_RIPPLE_SCALE_2 = 8.80                # 1/m, ~10 cm mid raindrop impact cells
WET_RIPPLE_SPEED_2 = 2.15                # Hz, mid micro-ripple expansion rate
WET_RIPPLE_WEIGHT_2 = 0.34               # Mid micro-ripple layer weight
WET_RIPPLE_SCALE_3 = 13.50               # 1/m, ~6.5 cm fine raindrop splash cells
WET_RIPPLE_SPEED_3 = 2.65                # Hz, fine micro-ripple expansion rate
WET_RIPPLE_WEIGHT_3 = 0.18               # Fine micro-ripple layer weight
WET_RIPPLE_STRENGTH = 0.140              # Crisp micro-ripple normal perturbation amplitude
WET_RIPPLE_CLAMP = 0.155                 # Max ripple + capillary normal XY magnitude
WET_CAPILLARY_FADE_START_CM = 1400.0     # 14 m -> begin subtle wind capillary micro-chop fade
WET_CAPILLARY_FADE_END_CM = 2800.0       # 28 m -> zero wind capillary beyond 28 m
WET_CAPILLARY_STRENGTH = 0.0085          # Subtle non-periodic wind capillary shimmer (ZERO washboard stripes!)


def output_wet_road_pbr(node, output, shader, dry_base, dry_spec, dry_rough, dry_norm, road_uv, tint_vc, is_kerb_only=False, agg_height=None):
    uv2 = node("TextureCoordinate", -20, -680, coordinate_index=2)
    wet_tex = node(
        "TextureSampleParameter2D",
        200,
        -680,
        texture=t_wetness_default,
        parameter_name="TrackWetnessField",
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    assert edit.connect_material_expressions(uv2, "", wet_tex, "UVs")
    wet4 = node("AppendVector", 440, -680)
    assert edit.connect_material_expressions(wet_tex, "", wet4, "A")
    assert edit.connect_material_expressions(wet_tex, "A", wet4, "B")

    mpc_rain = node("CollectionParameter", 200, -520, collection=weather_mpc, parameter_name="RainIntensity")
    mpc_time = node("CollectionParameter", 200, -400, collection=weather_mpc, parameter_name="WeatherTime")
    mpc_show = node("CollectionParameter", 200, -280, collection=weather_mpc, parameter_name="ShowroomMask")
    mpc_wind = node("CollectionParameter", 200, -160, collection=weather_mpc, parameter_name="WindAndCamVel")
    wpos = node("WorldPosition", 200, -40)
    cpos = node("CameraPositionWS", 200, 80)
    vnorm = node("VertexNormalWS", 200, 200)
    if agg_height is None:
        agg_height = node("Constant", 200, 320, r=0.5)
    kerb_flag = "1.0" if is_kerb_only else "0.0"

    wet_eval = shader(
        560, -260, "P1.0-C3 Shared WetEval CSE Prefix (Item 457 M1: effWet, isAstro, puddleRaw, camDistCm)",
        f"""
float outdoor = saturate(Showroom);
float wetR = saturate(Wet.r) * outdoor;
if (wetR <= {WET_DRY_EPSILON}) return float4(0.0, 0.0, -1.0, 0.0);

float edge = abs(Road.y);
float isAstro = (1.0 - {kerb_flag})
    * smoothstep({WET_ASTRO_INNER_LO_M}, {WET_ASTRO_INNER_HI_M}, edge)
    * (1.0 - smoothstep({WET_ASTRO_OUTER_LO_M}, {WET_ASTRO_OUTER_HI_M}, edge))
    * step({WET_ASTRO_TINT_MIN_G}, Tint.g) * step(Tint.r, {WET_ASTRO_TINT_MAX_R});

float2 wp = WPos.xy;
float nMacro = sin(WPos.x * {WET_PUDDLE_FREQ_X} + sin(wp.y * {WET_PUDDLE_FREQ_Y1}) * {WET_PUDDLE_WARP_AMP})
             * cos(wp.y * {WET_PUDDLE_FREQ_Y2} - wp.x * {WET_PUDDLE_FREQ_X2});
float nMid   = sin(wp.x * 0.0085 + cos(wp.y * 0.0115) * 1.4) * cos(wp.y * 0.0095 + wp.x * 0.0052);
float nFine  = sin(wp.x * 0.068 + wp.y * 0.043) * cos(wp.y * 0.074 - wp.x * 0.051);
float orgNoise = 0.50 * nMacro + 0.32 * nMid + 0.18 * nFine;

float dryRaw = saturate(Wet.b);
float dryLine = saturate(dryRaw + (0.62 * nMid + 0.38 * nFine) * 0.24 * dryRaw * (1.0 - dryRaw));
float effWet = saturate(wetR * (1.0 - {WET_DRY_LINE_WET_REDUCTION} * dryLine));

float puddleBase = saturate(Wet.g * (1.0 - dryLine * {WET_DRY_LINE_PUDDLE_REDUCTION})) * outdoor;
float puddleRaw = puddleBase;
if (puddleBase > {WET_PUDDLE_VAR_GATE_LO})
{{
    float heightInterlock = (0.50 - saturate(AggH)) * {WET_PUDDLE_AGG_INTERLOCK};
    puddleRaw = saturate(puddleBase + (orgNoise * {WET_PUDDLE_VAR_AMP} + heightInterlock) * smoothstep({WET_PUDDLE_VAR_GATE_LO}, {WET_PUDDLE_VAR_GATE_HI}, puddleBase));
}}
float camDistCm = length(WPos - CamPos);
return float4(effWet, isAstro, puddleRaw, camDistCm);
""", 4, Wet=wet4, Showroom=mpc_show, Road=road_uv, Tint=tint_vc, WPos=wpos, CamPos=cpos, AggH=agg_height)

    wet_base = shader(
        860, -420, "Item 457 M1 Three-Zone Wet Albedo, Organic Basin Puddles & Transient Tire Wake",
        f"""
if (WetEval.z < 0.0) return DryBase;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float edge = abs(Road.y);
float isWhiteLine = smoothstep({WET_WHITE_LINE_INNER_LO_M}, {WET_WHITE_LINE_INNER_HI_M}, edge)
                  * (1.0 - smoothstep({WET_WHITE_LINE_OUTER_LO_M}, {WET_WHITE_LINE_OUTER_HI_M}, edge));
float isKerb = {kerb_flag};
float darkTarget = lerp({WET_ASPHALT_DARK_TARGET}, {WET_PAINT_DARK_TARGET}, max(isWhiteLine, isKerb));
darkTarget = lerp(darkTarget, {WET_ASTRO_DARK_TARGET}, isAstro);
float3 wetCol = DryBase * lerp(1.0, darkTarget, effWet);
float puddleMask = smoothstep({WET_PUDDLE_ALBEDO_LO}, {WET_PUDDLE_ALBEDO_HI}, WetEval.z) * (1.0 - isAstro);
wetCol *= lerp(1.0, {WET_PUDDLE_ALBEDO_TINT}, puddleMask);
return max(wetCol, 0.0);
""", 3, DryBase=dry_base, WetEval=wet_eval, Road=road_uv)

    wet_spec = shader(
        860, -140, "Item 457 M1 Wet Dielectric Specular",
        f"""
if (WetEval.z < 0.0) return DrySpec;
return clamp(lerp(DrySpec, lerp({WET_ASPHALT_SPEC}, {WET_ASTRO_SPEC}, WetEval.y), WetEval.x), {WET_SPEC_MIN}, {WET_SPEC_MAX});
""", 1, DrySpec=dry_spec, WetEval=wet_eval)

    wet_rough = shader(
        860, 120, "Item 457 M1 Aggregate-Through Wet Film Roughness, Organic Basin Puddles & Horizon Specular AA",
        f"""
if (WetEval.z < 0.0) return DryR;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleRaw = WetEval.z;
float camDistCm = WetEval.w;
float wetR = max(saturate(Wet.r), 1e-4);
float dryLine = saturate((1.0 - effWet / wetR) / {WET_DRY_LINE_WET_REDUCTION});
float wakeBoost = smoothstep(0.05, 0.45, dryLine);
float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
float filmBaseR = lerp({WET_FILM_VALLEY_ROUGH}, {WET_FILM_PEAK_ROUGH}, aggPeak);
float wetTargetR = lerp(filmBaseR, {WET_FILM_DRY_LINE_ROUGH}, max(dryLine, wakeBoost * 0.65));
float wetFilmNearR = max({WET_FILM_MIN_ROUGH}, lerp(DryR, wetTargetR, effWet));
float distRamp = smoothstep({WET_PUDDLE_DIST_RAMP_START_CM}, {WET_PUDDLE_DIST_RAMP_END_CM}, camDistCm);
float wetFilmR = lerp(wetFilmNearR, max({WET_PUDDLE_FAR_MIN_ROUGH}, wetFilmNearR), distRamp);

float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, puddleRaw) * (1.0 - isAstro);
float outR = wetFilmR;
if (puddleMask > 0.0)
{{
    float puddleNearR = lerp({WET_PUDDLE_NEAR_ROUGH_LO}, {WET_PUDDLE_NEAR_ROUGH_HI}, smoothstep({WET_PUDDLE_DEPTH_LO}, {WET_PUDDLE_DEPTH_HI}, puddleRaw));
    float puddleR = lerp(puddleNearR, max({WET_PUDDLE_FAR_MIN_ROUGH}, wetFilmR), distRamp);
    outR = lerp(wetFilmR, puddleR, puddleMask);
}}

float3 nNorm = normalize(VNorm);
float3 dndu = ddx(nNorm);
float3 dndv = ddy(nNorm);
float nVar = clamp(dot(dndu, dndu) + dot(dndv, dndv), 0.0, 1.0);
outR = sqrt(saturate(outR * outR + min(nVar * {WET_SPEC_AA_VAR_SCALE}, {WET_SPEC_AA_MAX_R2})));
if (puddleMask < {WET_PUDDLE_CLAMP_EPS}) outR = max({WET_FILM_MIN_ROUGH}, outR);
outR = lerp(outR, max({WET_ASTRO_MIN_ROUGH}, lerp(DryR, {WET_ASTRO_TARGET_ROUGH}, effWet)), isAstro);
return clamp(outR, {WET_ROUGH_MIN}, {WET_ROUGH_MAX});
""", 1, DryR=dry_rough, WetEval=wet_eval, Wet=wet4, VNorm=vnorm, AggH=agg_height)

    wet_norm = shader(
        860, 420, "Item 457 M1 Aggregate-Through Wet Normal + 3-Scale Micro Raindrop Ripples + Wind Capillary Waves",
        f"""
if (WetEval.z < 0.0) return DryNorm;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z) * (1.0 - isAstro);
float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
float flattenBlend = saturate(puddleMask * 0.94 + effWet * (1.0 - aggPeak) * 0.08) * (1.0 - isAstro);
float rippleSurface = max(puddleMask, smoothstep(0.60, 0.95, effWet) * 0.22 * (1.0 - aggPeak)) * (1.0 - isAstro);
if (max(flattenBlend, rippleSurface) <= {WET_PUDDLE_NORM_EPS}) return DryNorm;

float2 rippleXY = float2(0.0, 0.0);
float camDistCm = WetEval.w;
float elevCos = saturate(abs(CamPos.z - WPos.z) / max(camDistCm, 1.0));
float rippleFade = (1.0 - smoothstep({WET_RIPPLE_FADE_START_CM}, {WET_RIPPLE_FADE_END_CM}, camDistCm))
                 * smoothstep(0.020, 0.085, elevCos);
float rippleAmt = rippleSurface * saturate(RainInt) * rippleFade;
float2 wpM = WPos.xy * 0.01;
if (rippleAmt > {WET_RIPPLE_AMT_EPS})
{{
    struct RippleGen {{
        float2 H22(float2 p) {{
            float3 a = frac(p.xyx * float3(123.34, 234.34, 345.65));
            a += dot(a, a + 34.45);
            return frac(float2(a.x * a.y, a.y * a.z));
        }}
        float2 Layer(float2 uv, float t) {{
            float2 id = floor(uv);
            float2 gv = frac(uv) - 0.5;
            float2 h = H22(id);
            float phase = frac(t + h.x);
            float2 dVec = gv - (h - 0.5) * 0.48;
            float dist = length(dVec) + 1e-4;
            float radius = phase * 0.45;
            float ring = sin((dist - radius) * 26.0) * exp(-abs(dist - radius) * 12.0) * (1.0 - phase) * smoothstep(0.0, 0.08, phase);
            return (dVec / dist) * ring;
        }}
    }};
    RippleGen rg;
    float2 r1 = rg.Layer(wpM * {WET_RIPPLE_SCALE_1}, Time * {WET_RIPPLE_SPEED_1});
    float2 r2 = rg.Layer(wpM * {WET_RIPPLE_SCALE_2} + float2(17.3, 9.1), Time * {WET_RIPPLE_SPEED_2} + 0.37);
    float2 r3 = rg.Layer(wpM * {WET_RIPPLE_SCALE_3} + float2(-11.7, 23.4), Time * {WET_RIPPLE_SPEED_3} + 0.71);
    rippleXY = (r1 * {WET_RIPPLE_WEIGHT_1} + r2 * {WET_RIPPLE_WEIGHT_2} + r3 * {WET_RIPPLE_WEIGHT_3}) * ({WET_RIPPLE_STRENGTH} * rippleAmt);
}}

float capFade = (1.0 - smoothstep({WET_CAPILLARY_FADE_START_CM}, {WET_CAPILLARY_FADE_END_CM}, camDistCm))
              * smoothstep(0.020, 0.085, elevCos) * puddleMask;
if (capFade > 0.05)
{{
    float2 windXY = WindCam.xy;
    float windSpd = length(windXY);
    float2 wDir = (windSpd > 0.1) ? (windXY / windSpd) : float2(0.85, -0.52);
    float2 wPerp = float2(-wDir.y, wDir.x);
    float windGain = saturate(0.35 + windSpd * 0.14);
    float2 adv = wpM - wDir * (Time * (0.28 + windSpd * 0.06));
    float gustPatch = smoothstep(0.18, 0.85, 0.5 + 0.5 * sin(adv.x * 0.42 + cos(adv.y * 0.37) * 1.9) * cos(adv.y * 0.48 - adv.x * 0.31));
    float warp1 = sin(adv.y * 4.7 + cos(adv.x * 3.9) * 1.6) * 1.8;
    float warp2 = cos(adv.x * 5.3 - sin(adv.y * 4.1) * 1.5) * 1.6;
    float2 d1 = normalize(wDir * 0.92 + wPerp * 0.39);
    float2 d2 = normalize(wDir * 0.74 - wPerp * 0.67);
    float2 d3 = normalize(wDir * 0.45 + wPerp * 0.89);
    float c1 = sin(dot(adv, d1) * 34.0 + warp1 - Time * 3.8);
    float c2 = sin(dot(adv, d2) * 47.0 + warp2 - Time * 4.6);
    float c3 = sin(dot(adv, d3) * 61.0 - warp1 * 0.7 - Time * 5.4);
    float2 capSlope = d1 * (c1 * 0.45) + d2 * (c2 * 0.35) + d3 * (c3 * 0.20);
    rippleXY += capSlope * ({WET_CAPILLARY_STRENGTH} * capFade * windGain * gustPatch);
}}

rippleXY = clamp(rippleXY, -{WET_RIPPLE_CLAMP}, {WET_RIPPLE_CLAMP});
float3 baseWetN = normalize(lerp(DryNorm, float3(0.0, 0.0, 1.0), flattenBlend));
return normalize(float3(baseWetN.xy + rippleXY, baseWetN.z));
""", 3, DryNorm=dry_norm, WetEval=wet_eval, WPos=wpos, CamPos=cpos, RainInt=mpc_rain, Time=mpc_time, WindCam=(mpc_wind, ""), AggH=agg_height)

    output(wet_base, "BASE_COLOR")
    output(wet_spec, "SPECULAR")
    output(wet_rough, "ROUGHNESS")
    output(wet_norm, "NORMAL")


def output_wet_global_pbr(mat_obj, dry_base, dry_spec, dry_rough, dry_norm, min_rough=0.27, albedo_dark=0.52, wet_spec=0.50,
                          sat_boost=1.08, grazing_sheen=0.0, far_min_rough=0.40, far_start_cm=4800.0, far_end_cm=9500.0):
    apply_trackside_wetness(
        mat_obj,
        weather_mpc,
        dry_base,
        dry_rough,
        dry_spec=dry_spec,
        dry_norm=dry_norm,
        albedo_dark=albedo_dark,
        sat_boost=sat_boost,
        wet_min_rough=min_rough,
        wet_rough_scale=0.52 if min_rough >= 0.38 else 0.32,
        wet_spec=wet_spec,
        grazing_sheen=grazing_sheen,
        vertical_drips=False,
        far_min_rough=far_min_rough,
        far_start_cm=far_start_cm,
        far_end_cm=far_end_cm,
    )


# ==============================================================================
# 1. M_SpaAsphalt — 2K Anti-Smear Belgian SMA Asphalt + Racing Rubber + Woven Astroturf
#    Multi-scale non-harmonic detail (1.72 m micro + 5.65 m oblique rotated macro)
#    eliminates smearing and 280+ km/h tiling along Kemmel Straight & Blanchimont.
# ==============================================================================
mat = open_mat("M_SpaAsphalt", nanite=False, two_sided=False)
node, output, shader, tex_sample, _ = make_builder(mat)

uv = node("TextureCoordinate", -2280, -280)
line = node("TextureCoordinate", -1040, -340, coordinate_index=1)
paint = node("VertexColor", -1040, -580)

# Seamless 3500 m periodic macro resurfacing patch noise (matches Spa's 2 x 3.5 km period)
patch = shader(
    -1960,
    380,
    "Spa 3.5km periodic resurfacing and moisture",
    """
float2 p = UV * float2(0.14, 0.32);
p.y += 0.42 * sin(0.05385587 * UV.x);
float2 f = smoothstep(0., 1., frac(p));
float2 base = floor(p);
float2 x = frac((base.x + float2(0., 1.)) / 490.) * 490.;
float4 h = frac(x.xyxy * 0.1031 + (base.y + float4(0., 0., 1., 1.)) * 0.3179);
h *= h + 31.7;
h = frac(h * (h + 9.1));
float2 row = lerp(h.xz, h.yw, f.x);
float coarse = lerp(row.x, row.y, f.y);

float2 p2 = UV * float2(0.42, 0.74);
p2.y += 0.27 * cos(0.10771175 * UV.x);
float2 f2 = smoothstep(0., 1., frac(p2));
float2 b2 = floor(p2);
float2 x2 = frac((b2.x + float2(0., 1.)) / 1470.) * 1470.;
float4 h2 = frac(x2.xyxy * 0.1373 + (b2.y + float4(0., 0., 1., 1.)) * 0.2931);
h2 *= h2 + 27.3;
h2 = frac(h2 * (h2 + 11.7));
float2 r2 = lerp(h2.xz, h2.yw, f2.x);
return 0.62 * coarse + 0.38 * lerp(r2.x, r2.y, f2.y);
""",
    1,
    UV=uv,
)

displaced = shader(
    -1720,
    -180,
    "Anti-tiling displaced road UV",
    "return Road + float2(0.48, -0.36) * (Patch - 0.5);",
    2,
    Road=uv,
    Patch=patch,
)

# Dual non-harmonic 2K asphalt UVs (1.72 m micro + 5.65 m oblique rotated 37 deg -> ZERO 280 km/h tiling!)
uv_asp1 = shader(-1480, -520, "2K Spa Asphalt 1.72m micro UV", "return UV * 0.58;", 2, UV=displaced)
uv_asp2 = shader(
    -1480,
    -340,
    "2K Spa Asphalt 5.65m oblique macro UV",
    "return float2(0.798 * UV.x - 0.602 * UV.y, 0.602 * UV.x + 0.798 * UV.y) * 0.177;",
    2,
    UV=displaced,
)
uv_astro = shader(-1480, 120, "2K Spa Astroturf UV", "return UV * 0.66;", 2, UV=uv)
uv_streak = shader(-1480, 620, "Longitudinal rubber streak UV", "return UV * float2(0.024, 0.78);", 2, UV=uv)
uv_macro = shader(
    -1480,
    800,
    "Oblique macro tarmac wear UV",
    "return float2(0.13 * UV.x + 0.10 * UV.y, -0.09 * UV.x + 0.16 * UV.y);",
    2,
    UV=displaced,
)

asp_base1 = tex_sample(tex["T_Spa_Asphalt_Base"], uv_asp1, -1140, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
asp_norm1 = tex_sample(tex["T_Spa_Asphalt_Normal"], uv_asp1, -1140, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
asp_norm2 = tex_sample(tex["T_Spa_Asphalt_Normal"], uv_asp2, -1140, -360, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
asp_orm1 = tex_sample(tex["T_Spa_Asphalt_ORM"], uv_asp1, -1140, -200, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
asp_base2 = tex_sample(tex["T_Spa_Asphalt_Base"], uv_asp2, -1140, -40, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
astro_base = tex_sample(tex["T_Spa_Astroturf_Base"], uv_astro, -1140, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
astro_norm = tex_sample(tex["T_Spa_Astroturf_Normal"], uv_astro, -1140, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
astro_orm = tex_sample(tex["T_Spa_Astroturf_ORM"], uv_astro, -1140, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
streak = tex_sample(noise, uv_streak, -1140, 620, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
macro = tex_sample(noise, uv_macro, -1140, 800, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

# Pack float4(totalWear, grooveFilm, marblesMask, 0) for dry SMA vs rubbered groove vs dusty marbles
rubber = shader(
    -560,
    40,
    "Spa racing line rubber groove, braking zones & off-line marbles",
    """
float s = Road.x;
float edge = abs(Road.y);
float wobble = 0.24 * (Patch - 0.5) + 0.06 * sin(s * 0.10771175);
float d = Lane.x + wobble;
float wheels = abs(abs(d) - 0.84);
float path = 1.0 - smoothstep(0.75, 2.75, abs(d) + 0.35 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.06, 0.60, wheels);
float braking = saturate(Lane.y - 1.0);
float polish = (0.22 * path + 0.18 * tracks) * (0.76 + 0.92 * saturate(Lane.y)) * (0.64 + 0.72 * Streak);
float brakeOff = 0.22 * (Macro - 0.5) + 0.14 * sin(s * 0.0837758);
float w1 = abs(abs(d + brakeOff) - 0.84);
float w2 = abs(abs(d - brakeOff * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.24, 0.78, Lane.y) * smoothstep(0.32, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.46;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.24 * smoothstep(0.35, 0.80, Macro);
float drift = 0.11 * sin(s * 0.104719755) + 0.13 * (Patch - 0.5);
float locks = 1.0 - smoothstep(0.085, 0.146, abs(abs(Lane.x + drift - 0.18) - 0.815));
locks += 0.62 * (1.0 - smoothstep(0.074, 0.16, abs(abs(Lane.x - drift + 0.29) - 0.86)));
skid += braking * (0.50 * locks + 0.16 * tracks) * smoothstep(0.19, 0.62, Streak + 0.24 * Patch);
float offLine = smoothstep(4.85, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.20 + 0.36 * Lane.y) * (0.35 * Streak + 0.45 * smoothstep(0.55, 0.88, AspH));
float flecks = smoothstep(0.74, 0.92, AspH + 0.24 * (Patch - 0.5) + 0.14 * (Macro - 0.5));
float marbles = saturate(flecks * offLine * (0.35 + 0.65 * saturate(Lane.y)) + debris * 0.65);
float groove = saturate(polish * 1.05 + skid * 0.75);
float totalWear = saturate(polish + skid + 0.38 * debris);
return float4(totalWear, groove, marbles, 0.0);
""",
    4,
    Road=uv,
    Lane=line,
    Patch=patch,
    Streak=(streak, "R"),
    AspH=(asp_orm1, "B"),
    Macro=(macro, "R"),
)

spa_asp_dry_base = shader(
        -220,
        -420,
        "2K Belgian SMA asphalt albedo, white lines, drainage & woven astroturf",
        """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));

// Dual-scale non-harmonic Belgian basalt/porphyry SMA normalized around ~0.044 linear
float3 aspMix = lerp(AspBase1, AspBase2, 0.36);
float3 aspFactor = clamp(aspMix / 0.042, 0.60, 1.52);
float tarmacMod = (0.98 + 0.14 * (Macro - 0.5) + 0.14 * (Patch - 0.5) + 0.06 * (Streak - 0.5)) * lerp(0.82, 1.08, AspORM.r);
float3 grainCol = aspFactor * tarmacMod;

float crown = 1.03 - 0.075 * smoothstep(2.2, 7.3, edge);
float chipNoise = AspORM.b + 0.32 * (Macro - 0.5) + 0.26 * (Patch - 0.5) + 0.34 * Wear.x;
float whiteLineChip = smoothstep(0.56, 0.86, chipNoise) * isWhiteLine;
float3 coat = Tint * lerp(1.0, 0.86, isWhiteLine);
coat = lerp(coat, float3(0.042, 0.043, 0.046), saturate(whiteLineChip * 0.52));

// High-res 2K woven emerald FIA astroturf anti-cut strip with outer verge dust
float3 astroCol = AstroBase * (0.94 + 0.16 * (Macro - 0.5));
float outerDust = smoothstep(9.26, 9.54, edge) * (0.36 + 0.46 * Macro);
astroCol = lerp(astroCol, float3(0.064, 0.058, 0.048), outerDust * 0.44);

// Slotted drainage grates along kerb reveal & concrete apron
float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));
float slot = abs(frac(10.0 * Road.x) - 0.5);
float slat = lerp(1.0 - smoothstep(0.15, 0.23, slot), 0.38, saturate(fwidth(Road.x) * 12.0));
coat = lerp(coat, lerp(float3(0.13, 0.14, 0.142), float3(0.008, 0.009, 0.010), slat),
            drain * (1.0 - smoothstep(0.05, 0.21, fwidth(edge))));

// Longitudinal paver joints, transverse thermal cracks, rubber marbles & tar repairs
float jointL = abs(edge - 2.55 + 0.042 * (Patch - 0.5) + 0.018 * (AspORM.b - 0.5));
float jointR = abs(edge - 5.15 - 0.036 * (Macro - 0.5));
float seamL = 1.0 - smoothstep(0.006, 0.044 + fwidth(edge), jointL);
float seamR = 1.0 - smoothstep(0.006, 0.048 + fwidth(edge), jointR);
float seam = saturate(seamL + 0.72 * seamR) * (1.0 - smoothstep(0.02, 0.16, fwidth(edge))) * onRoad;
float tCrack = abs(frac(Road.x / 41.0 + 0.03 * (Macro - 0.5)) - 0.5);
float transverse = (1.0 - smoothstep(0.0, 0.0034 + fwidth(Road.x / 41.0), tCrack)) * (1.0 - smoothstep(0.02, 0.12, fwidth(Road.x))) * onRoad * 0.42;
float flecks = smoothstep(0.76, 0.93, AspORM.b + 0.24 * (Patch - 0.5) + 0.14 * (Macro - 0.5));
float marbles = flecks * smoothstep(4.6, 7.35, edge) * (0.35 + 0.65 * Lane.y) * onRoad;
float fracture = abs(Patch + 0.090 * (Macro - 0.5) + 0.035 * (AspORM.b - 0.5) - 0.412);
float tar = (1.0 - smoothstep(0.002, 0.013, fracture)) * smoothstep(0.42, 0.72, Macro) * onRoad;
float repair = smoothstep(0.46, 0.58, Patch + 0.05 * (Macro - 0.5)) * onRoad;

coat *= (1.0 - 0.34 * tar) * lerp(float3(1.0, 0.996, 0.992), float3(0.84, 0.86, 0.89), repair);
float3 roadOut = coat * grainCol * crown * (1.01 - 0.52 * onRoad * Wear.x) * (1.0 - 0.26 * seam - 0.30 * transverse) * (1.0 - 0.65 * marbles);
return lerp(roadOut, astroCol, isAstro * (1.0 - drain));
""",
        3,
        Tint=paint,
        Road=uv,
        AspBase1=(asp_base1, "RGB"),
        AspBase2=(asp_base2, "RGB"),
        AspORM=(asp_orm1, "RGB"),
        AstroBase=(astro_base, "RGB"),
        Patch=patch,
        Streak=(streak, "R"),
        Wear=rubber,
        Lane=line,
        Macro=(macro, "R"),
    )

spa_asp_dry_spec = shader(
        -220,
        225,
        "Option A Spa dielectric specular: humid porphyry SMA, rich rubber groove, marbles & matte astroturf",
        """
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

// Darker tighter Ardennes porphyry SMA (S ~0.38), richer rubbered groove (S ~0.45), dusty marbles (S ~0.22)
float s = 0.38 + (Patch - 0.5) * 0.025 + (AspORM.r - 0.5) * 0.02;
s = lerp(s, 0.45, smoothstep(0.08, 0.90, Wear.y));
s = lerp(s, 0.22, smoothstep(0.10, 0.78, Wear.z));
s = lerp(s, 0.42, isWhiteLine * 0.80);
// Matte woven astroturf (0.50 -> 0.16)
s = lerp(s, 0.16, isAstro * (1.0 - drain));
s = lerp(s, 0.42, drain * 0.75);
return clamp(s, 0.14, 0.52);
""",
        1,
        Tint=paint,
        Road=uv,
        AspORM=(asp_orm1, "RGB"),
        Patch=patch,
        Wear=rubber,
    )

spa_asp_dry_rough = shader(
        -220,
        65,
        "Option A Spa roughness: humid Ardennes SMA, rich groove polish, distance mip compensation & astroturf",
        """
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isWhiteLine = smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float drain = max(
    1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
    (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float mipComp = (1.0 - nearFade) * 0.14;

// Tighter humid Ardennes porphyry SMA (off-line R ~0.74-0.82)
float dryAspR = clamp(lerp(0.75, 0.82, smoothstep(2.4, 7.1, edge)) + (AspORM.g - 0.66) * 0.28 + (Patch - 0.5) * 0.08 + (Macro - 0.5) * 0.04, 0.72, 0.85);
// Richer rubbered racing groove polish (near R ~0.58-0.64, full mip compensation into grazing sun -> dark satin, zero white glare!)
float grooveAmt = smoothstep(0.08, 0.90, Wear.y);
float grooveR = clamp(0.60 + (AspORM.g - 0.66) * 0.22 + (Macro - 0.5) * 0.04, 0.55, 0.66);
float roadR = lerp(dryAspR, grooveR, grooveAmt);
// Off-line rubber marbles: dusty matte clumps (R ~0.88-0.92)
roadR = lerp(roadR, clamp(0.90 + (Macro - 0.5) * 0.04, 0.88, 0.92), smoothstep(0.10, 0.78, Wear.z));
// Distance/mip variance roughness compensation prevents grazing Pouhon satin-plastic ribbon
roadR = clamp(roadR + mipComp, 0.55, 0.96);
roadR = lerp(roadR, clamp(0.62 + (Macro - 0.5) * 0.05 + mipComp * 0.50, 0.56, 0.76), isWhiteLine * 0.80);

// Woven astroturf roughness driven by T_Spa_Astroturf_ORM.g (0.84-0.94)
float astroR = clamp(0.89 + (AstroORM.g - 0.79) * 0.55 + (Macro - 0.5) * 0.04 + (1.0 - nearFade) * 0.04, 0.84, 0.94);
float outR = lerp(roadR, astroR, isAstro * (1.0 - drain));
return lerp(outR, 0.58, drain * 0.75);
""",
        1,
        Tint=paint,
        Road=uv,
        AspORM=(asp_orm1, "RGB"),
        AstroORM=(astro_orm, "RGB"),
        Patch=patch,
        Wear=rubber,
        Macro=(macro, "R"),
    )

spa_asp_dry_norm = shader(
        -220,
        410,
        "Option A Spa dual-scale near+mid asphalt normal (alive to ~90 m) & astroturf",
        """
float edge = abs(Road.y);
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.46, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float midFade  = 1.0 - smoothstep(0.28, 1.55, fw);
// Un-rotate 5.65 m oblique macro aggregate normal (-37 deg) so mid/far Pouhon/Kemmel asphalt keeps granular texture
float2 nMid = float2(0.798 * AspNorm2.x + 0.602 * AspNorm2.y, -0.602 * AspNorm2.x + 0.798 * AspNorm2.y);
float3 nAsp = float3(AspNorm.xy * (0.90 * nearFade) + nMid * (0.68 * midFade), 1.0);
float3 nAstro = float3(AstroNorm.xy * (0.96 * nearFade + 0.25 * midFade), 1.0);
return normalize(lerp(nAsp, nAstro, isAstro));
""",
        3,
        Tint=paint,
        Road=uv,
        AspNorm=(asp_norm1, "RGB"),
        AspNorm2=(asp_norm2, "RGB"),
        AstroNorm=(astro_norm, "RGB"),
    )
output_wet_road_pbr(node, output, shader, spa_asp_dry_base, spa_asp_dry_spec, spa_asp_dry_rough, spa_asp_dry_norm, uv, paint, is_kerb_only=False, agg_height=(asp_orm1, "B"))
save_mat(mat)


# ==============================================================================
# 2. M_SpaKerb — Iconic Classic Spa Bright Red & Yellow Painted Concrete FIA Kerbs
#    - High-contrast FIA red & Belgian yellow paint over 2K poured concrete grain
#    - Realistic concrete bevel wear & chipped edge paint exposing raw concrete
#    - 2 m block expansion seam grooves, 3-ribs-per-2m sawtooth trough AO & crest sheen
#    - Apex diagonal black rubber tyre scuffing
# ==============================================================================
mat = open_mat("M_SpaKerb", nanite=False, two_sided=False)
node, output, shader, tex_sample, _ = make_builder(mat)

uv = node("TextureCoordinate", -1920, -240)
line = node("TextureCoordinate", -1920, -60, coordinate_index=1)
paint = node("VertexColor", -1920, -440)

uv_conc = shader(-1560, -240, "2K Kerb concrete micro UV", "return UV * 0.88;", 2, UV=uv)
uv_macro = shader(-1560, 20, "Kerb wear macro UV", "return float2(UV.x * 0.16, UV.y * 0.45);", 2, UV=uv)
uv_scuff = shader(-1560, 200, "Kerb diagonal scuff UV", "return float2(UV.x * 0.42 + UV.y * 0.25, UV.y * 1.15);", 2, UV=uv)

k_norm = tex_sample(tex["T_Spa_KerbConcrete_Normal"], uv_conc, -1220, -320, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
k_orm = tex_sample(tex["T_Spa_KerbConcrete_ORM"], uv_conc, -1220, -140, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
k_macro = tex_sample(noise, uv_macro, -1220, 40, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
k_scuff = tex_sample(noise, uv_scuff, -1220, 220, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

# Shared kerb surface wear/scuff/seam pack: float4(concreteChip, rubberScuff, seamGroove, ribCrest)
kerb_fx = shader(
    -760,
    80,
    "Spa red-yellow kerb concrete bevel wear, block joints & apex rubber scuff",
    """
float edge = abs(Road.y);
// Local lateral coordinate across the 1.03 m kerb [0 = inner road lip, 1 = outer drop]
float kFrac = saturate((edge - 7.50) / 1.03);
float innerBevel = 1.0 - smoothstep(0.02, 0.22, kFrac);
float outerBevel = smoothstep(0.76, 0.98, kFrac);
float bevelZone = max(innerBevel * 0.95, outerBevel * 0.80);

// Chipped paint along concrete bevel lips & sawtooth rib crests driven by 2K concrete ORM
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.22, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.50, ribPhase));
float chipField = KORM.b * 0.62 + Macro * 0.38;
float chip = smoothstep(0.56, 0.84, chipField + bevelZone * 0.34 + ribCrest * 0.10) * (0.28 + 0.72 * bevelZone);

// 2.0 m precast concrete block expansion seam grooves
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float distFade = 1.0 - smoothstep(0.015, 0.14, fwidth(Road.x));
float groove = (1.0 - smoothstep(0.0, 0.024, key)) * distFade;

// Diagonal black rubber tyre-scuffing at apexes (strongest where racing line hugs kerb)
float nearLine = 1.0 - smoothstep(1.8, 5.2, abs(Lane.x));
float loadMask = smoothstep(0.12, 0.85, saturate(Lane.y));
float crownBand = smoothstep(0.08, 0.26, kFrac) * (1.0 - smoothstep(0.72, 0.94, kFrac));
float scuffBand = smoothstep(0.34, 0.82, Scuff * 0.65 + Macro * 0.35) * (0.45 + 0.55 * KORM.b);
float rubberScuff = saturate(nearLine * (0.25 + 0.75 * loadMask) * crownBand * scuffBand * 0.72);
return float4(chip, rubberScuff, groove, ribCrest);
""",
    4,
    Road=uv,
    Lane=line,
    KORM=(k_orm, "RGB"),
    Macro=(k_macro, "R"),
    Scuff=(k_scuff, "R"),
)

spa_kerb_dry_base = shader(
        -320,
        -260,
        "Classic Spa FIA Red-Yellow kerb painted concrete albedo",
        """
float edge = abs(Road.y);
float ribPhase = frac(Road.x * 1.5);
float ribFade = 1.0 - smoothstep(0.06, 0.40, fwidth(Road.x));
float ribTrough = ((1.0 - smoothstep(0.0, 0.10, ribPhase)) + smoothstep(0.90, 1.0, ribPhase)) * ribFade;
float lipCrease = (1.0 - smoothstep(0.0, 0.042, abs(edge - 7.505))) + (1.0 - smoothstep(0.0, 0.050, abs(edge - 8.525)));

// Vibrant classic Spa red & yellow paint with realistic poured-concrete micro-cavity AO
float concreteAO = lerp(0.84, 1.06, KORM.r);
float paintVar = 0.94 + 0.12 * (Macro - 0.5);
float3 col = Tint * concreteAO * paintVar;

// Raw weathered Belgian precast concrete showing through chipped bevel edges
float3 rawConcrete = float3(0.245, 0.238, 0.222) * lerp(0.82, 1.12, KORM.r);
col = lerp(col, rawConcrete, FX.x * 0.68);

// Deepened mortar contact seams, 2 m block expansion grooves & sawtooth trough AO
col *= 1.0 - saturate(0.46 * FX.z + 0.085 * ribTrough + 0.26 * lipCrease);
col *= 1.0 + 0.055 * FX.w * ribFade;

// Subtle dark rubber tyre scrub across apex kerb crowns
col = lerp(col, float3(0.024, 0.024, 0.026), FX.y * 0.68);
return max(col, 0.0);
""",
        3,
        Tint=paint,
        Road=uv,
        KORM=(k_orm, "RGB"),
        Macro=(k_macro, "R"),
        FX=kerb_fx,
    )

spa_kerb_dry_spec = shader(
        -320,
        220,
        "Option A Spa kerb specular (painted 0.46 vs chipped raw concrete 0.28)",
        """
float s = 0.46 + 0.02 * FX.w;
s = lerp(s, 0.28, FX.x * 0.85);
s = lerp(s, 0.40, FX.y * 0.60);
s = lerp(s, 0.24, FX.z * 0.80);
return clamp(s, 0.22, 0.50);
""",
        1,
        FX=kerb_fx,
    )

spa_kerb_dry_rough = shader(
        -320,
        40,
        "Option A Spa kerb painted concrete, chipped concrete & rubber scuff roughness",
        """
float distFade = 1.0 - smoothstep(0.05, 0.38, fwidth(Road.x));
float paintR = 0.54 - 0.08 * FX.w + (KORM.g - 0.62) * 0.38 + (Macro - 0.5) * 0.07 + (1.0 - distFade) * 0.06;
float r = lerp(paintR, 0.88, FX.x * 0.82);
r = lerp(r, 0.66, FX.y * 0.60);
r = lerp(r, 0.92, FX.z * 0.80);
return clamp(r, 0.44, 0.95);
""",
        1,
        Road=uv,
        KORM=(k_orm, "RGB"),
        Macro=(k_macro, "R"),
        FX=kerb_fx,
    )

spa_kerb_dry_norm = shader(
        -320,
        380,
        "Spa kerb 2K molded concrete + block joint & rib bevel normal",
        """
float edge = abs(Road.y);
float distFade = 1.0 - smoothstep(0.05, 0.38, fwidth(Road.x));
float joint = frac(0.5 * Road.x + 0.5) - 0.5;
float relief = sign(joint) * (1.0 - smoothstep(0.003, 0.024, abs(joint)));
float ribPhase = frac(Road.x * 1.5);
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.10 - smoothstep(0.33, 0.95, ribPhase) * 0.042;
float lipEdge = (1.0 - smoothstep(0.0, 0.055, abs(edge - 7.54))) * 0.22 - (1.0 - smoothstep(0.0, 0.065, abs(edge - 8.48))) * 0.22;
float3 n = float3(
    KNorm.x * 0.62 * distFade + (0.48 * relief + ribRamp) * distFade,
    KNorm.y * 0.62 * distFade + lipEdge * sign(Road.y) * distFade,
    1.0);
return normalize(n);
""",
        3,
        Road=uv,
        KNorm=(k_norm, "RGB"),
    )
output_wet_road_pbr(node, output, shader, spa_kerb_dry_base, spa_kerb_dry_spec, spa_kerb_dry_rough, spa_kerb_dry_norm, uv, paint, is_kerb_only=True, agg_height=(k_orm, "B"))
save_mat(mat)


# ==============================================================================
# 3. M_SpaRunoff — 2K World-Aligned Belgian Runoff Asphalt + Classic Spa Painted
#    Green & Red-Yellow Edge Markings + 2048x2048 GroundMask Height-Lerp
#    UV1.x = distance from road apron edge (metres)
#    UV1.y = painted Spa runoff zone weight [0 = raw tarmac/pit, 1 = FIA green + red/yellow stripes]
# ==============================================================================
mat = open_mat("M_SpaRunoff", nanite=False, two_sided=False)
node, output, shader, tex_sample, sample_gm = make_builder(mat)

wpos = node("WorldPosition", -2160, 40)
uv0 = node("TextureCoordinate", -2160, -340, coordinate_index=0)
uv1 = node("TextureCoordinate", -2160, -180, coordinate_index=1)
tint = node("VertexColor", -2160, -480)
gm4 = sample_gm(wpos, -1660, 660)

uv_r1 = shader(-1700, -280, "2K Spa Runoff 1.55m micro UV", "return Pos.xy * 0.01 / 1.55;", 2, Pos=wpos)
uv_r2 = shader(
    -1700,
    -120,
    "2K Spa Runoff 4.5m rotated UV",
    """
float2 m = Pos.xy * 0.01;
return float2(0.851 * m.x - 0.525 * m.y, 0.525 * m.x + 0.851 * m.y) / 4.50;
""",
    2,
    Pos=wpos,
)
uv_rmacro = shader(-1700, 40, "Spa Runoff 15m macro UV", "return Pos.xy * 0.01 / 15.0;", 2, Pos=wpos)
uv_rsoil = shader(-1700, 220, "2K Spa Runoff rim soil UV", "return Pos.xy * 0.01 / 2.15;", 2, Pos=wpos)
uv_rgrav = shader(-1700, 380, "2K Spa Runoff gravel spill UV", "return Pos.xy * 0.01 / 1.85;", 2, Pos=wpos)

r_base1 = tex_sample(tex["T_Spa_AsphaltRunoff_Base"], uv_r1, -1340, -340, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_norm1 = tex_sample(tex["T_Spa_AsphaltRunoff_Normal"], uv_r1, -1340, -180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_norm2 = tex_sample(tex["T_Spa_AsphaltRunoff_Normal"], uv_r2, -1340, -100, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_orm1 = tex_sample(tex["T_Spa_AsphaltRunoff_ORM"], uv_r1, -1340, -20, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
r_base2 = tex_sample(tex["T_Spa_AsphaltRunoff_Base"], uv_r2, -1340, 140, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_macro = tex_sample(noise, uv_rmacro, -1340, 300, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
r_soil_b = tex_sample(tex["T_Spa_SoilArdennes_Base"], uv_rsoil, -1340, 460, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_soil_n = tex_sample(tex["T_Spa_SoilArdennes_Normal"], uv_rsoil, -1340, 620, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
r_soil_orm = tex_sample(tex["T_Spa_SoilArdennes_ORM"], uv_rsoil, -1340, 780, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
r_grav_b = tex_sample(tex["T_Spa_GravelArdennes_Base"], uv_rgrav, -1340, 940, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
r_grav_orm = tex_sample(tex["T_Spa_GravelArdennes_ORM"], uv_rgrav, -1340, 1100, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

# Compute Height-Lerp rim weights once: float3(soilRim, gravelSpill, barrierDark)
runoff_rim = shader(
    -760,
    460,
    "Spa Runoff GroundMask Height-Lerp rim weights",
    """
float grassDistM   = GM.a * 32.0;
float gravelDistM  = GM.b * 12.0;
float barrierDistM = GM.g * 10.0;
float rimZone = 1.0 - smoothstep(0.05, 1.35, grassDistM);
float soilRim = saturate((rimZone * 0.96 + (SoilORM.b - AspORM.b) * 0.50 - 0.28) / 0.26) * smoothstep(0.02, 0.22, rimZone);
float gravZone = 1.0 - smoothstep(0.05, 1.85, gravelDistM);
float gravelSpill = saturate((gravZone * 0.96 + (GravORM.b - AspORM.b) * 0.58 - 0.34) / 0.22) * smoothstep(0.03, 0.22, gravZone);
float barrierDark = (1.0 - smoothstep(0.10, 1.95, barrierDistM)) * 0.24;
return float3(soilRim, gravelSpill, barrierDark);
""",
    3,
    GM=gm4,
    AspORM=(r_orm1, "RGB"),
    SoilORM=(r_soil_orm, "RGB"),
    GravORM=(r_grav_orm, "RGB"),
)

spa_runoff_dry_base = shader(
        -320,
        -260,
        "2K Spa runoff tarmac + classic green & red-yellow painted edge markings + Height-Lerp rims",
        """
float3 aspMix = lerp(Base1, Base2, 0.36);
float macroPatch = lerp(0.80, 1.18, Macro);
float3 aspCol = aspMix * macroPatch * lerp(0.82, 1.12, AspORM.r);
// Calibrate dark weathered Belgian runoff tarmac (~0.056 linear)
float3 col = aspCol * 0.80 * clamp(Tint / 0.070, 0.78, 1.18);

// Classic Spa-Francorchamps painted asphalt runoff aprons & red-yellow edge markings!
// UV1.x = metres from road apron edge, UV1.y = painted corner zone flag [0..1]
float edgeM = UV1.x;
float paintZone = smoothstep(0.15, 0.85, UV1.y);
if (paintZone > 0.005)
{
    // Exact along-track StationM (UV0.x) ensures uniform crisp 45-deg Spa diagonal stripes
    // around all 360 deg of circuit orientation (zero stretching at Pouhon or Stavelot!)
    float diagCoord = (UV0.x + edgeM * 0.92) / 3.4;
    float bar = abs(frac(diagCoord) - 0.5);
    float aa = clamp(fwidth(diagCoord) * 1.15, 0.006, 0.22);
    float isRedBar = 1.0 - smoothstep(0.24 - aa, 0.24 + aa, bar);

    // Asphalt grain wear-through so paint looks like real high-friction runway tarmac paint
    float paintGrain = (0.78 + 0.30 * AspORM.b) * lerp(0.86, 1.08, AspORM.r) * (0.92 + 0.16 * Macro);

    // Inner 0.12..1.55 m: Belgian FIA dark-emerald painted asphalt border strip
    float greenBand = smoothstep(0.04, 0.16, edgeM) * (1.0 - smoothstep(1.42, 1.56, edgeM));
    float3 spaGreen = float3(0.022, 0.125, 0.058) * paintGrain;

    // Outer 1.65..5.65 m: Iconic Spa red-yellow painted diagonal high-friction runoff zone
    float stripeBand = smoothstep(1.58, 1.72, edgeM) * (1.0 - smoothstep(5.35, 5.75, edgeM));
    float3 spaRed    = float3(0.46, 0.032, 0.024) * paintGrain;
    float3 spaYellow = float3(0.68, 0.45, 0.026) * paintGrain;
    float3 redYellow = lerp(spaYellow, spaRed, isRedBar);

    // Crisp weathered white separator keylines at 1.56 m and 5.72 m
    float keyLine1 = (1.0 - smoothstep(0.04, 0.11 + fwidth(edgeM), abs(edgeM - 1.56)));
    float keyLine2 = (1.0 - smoothstep(0.04, 0.11 + fwidth(edgeM), abs(edgeM - 5.72)));
    float keyLine = saturate(keyLine1 + keyLine2) * 0.82;

    float3 painted = col;
    painted = lerp(painted, spaGreen, greenBand * 0.88);
    painted = lerp(painted, redYellow, stripeBand * 0.84);
    painted = lerp(painted, float3(0.58, 0.59, 0.56) * paintGrain, keyLine);
    col = lerp(col, painted, paintZone);
}

// 2K Height-Lerp Ardennes gravel spill along gravel trap borders & damp mud along grass edges
col = lerp(col, GravBase * 0.86, Rim.y * 0.76);
col = lerp(col, SoilBase * 0.78, Rim.x * 0.78);
col *= (1.0 - Rim.z);
return max(col, 0.0);
""",
        3,
        Pos=wpos,
        UV0=uv0,
        UV1=uv1,
        Tint=tint,
        Base1=(r_base1, "RGB"),
        Base2=(r_base2, "RGB"),
        AspORM=(r_orm1, "RGB"),
        Macro=(r_macro, "R"),
        SoilBase=(r_soil_b, "RGB"),
        GravBase=(r_grav_b, "RGB"),
        Rim=runoff_rim,
    )

spa_runoff_dry_rough = shader(
        -320,
        80,
        "Option A Spa Runoff roughness with mip compensation",
        """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float mipComp = (1.0 - nearFade) * 0.10;
float paintZone = smoothstep(0.15, 0.85, UV1.y) * (1.0 - smoothstep(5.4, 5.9, UV1.x));
float r = clamp(0.80 + (AspORM.g - 0.76) * 0.42 + (Macro - 0.5) * 0.10 - paintZone * 0.05 + mipComp, 0.62, 0.96);
r = lerp(r, 0.90, Rim.x * 0.80);
r = lerp(r, 0.91, Rim.y * 0.45);
return r;
""",
        1,
        Pos=wpos,
        UV1=uv1,
        AspORM=(r_orm1, "RGB"),
        Macro=(r_macro, "R"),
        Rim=runoff_rim,
    )
spa_runoff_dry_spec = shader(
        -320,
        220,
        "Option A Spa Runoff specular (0.36 tarmac -> 0.16 soil / 0.18 gravel spill rim)",
        """
float s = 0.36;
s = lerp(s, 0.18, Rim.y * 0.85);
s = lerp(s, 0.16, Rim.x * 0.90);
return clamp(s, 0.14, 0.40);
""",
        1,
        Rim=runoff_rim,
    )

spa_runoff_dry_norm = shader(
        -320,
        380,
        "Option A Spa Runoff dual-scale aggregate & verge soil normal",
        """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.05, 0.42, fw);
float midFade  = 1.0 - smoothstep(0.30, 1.75, fw);
float2 n2Rot = float2(0.851 * AspN2.x + 0.525 * AspN2.y, -0.525 * AspN2.x + 0.851 * AspN2.y);
float2 nAsp = AspN.xy * (1.06 * nearFade) + n2Rot * (0.52 * midFade);
float2 nSoil = SoilN.xy * (0.78 * nearFade + 0.28 * midFade);
return normalize(float3(lerp(nAsp, nSoil, Rim.x * 0.80), 1.0));
""",
        3,
        Pos=wpos,
        AspN=(r_norm1, "RGB"),
        AspN2=(r_norm2, "RGB"),
        SoilN=(r_soil_n, "RGB"),
        Rim=runoff_rim,
    )
output_wet_global_pbr(mat, spa_runoff_dry_base, spa_runoff_dry_spec, spa_runoff_dry_rough, spa_runoff_dry_norm, min_rough=0.22, albedo_dark=0.48, wet_spec=0.56, sat_boost=1.06, far_min_rough=0.34, far_start_cm=5500.0, far_end_cm=11000.0)
save_mat(mat)


# ==============================================================================
# 4. M_SpaGravel — 2K Raked Ardennes Gravel Traps + GroundMask Height-Lerp Borders
#    UV1.x = smooth lateral distance from inner gravel trap edge (metres)
#    UV1.y = normalized distance [0..1] across trap width (0 = tarmac lip, 1 = outer wall)
# ==============================================================================
mat = open_mat("M_SpaGravel", nanite=False, two_sided=False)
node, output, shader, tex_sample, sample_gm = make_builder(mat)

wpos = node("WorldPosition", -2160, 40)
uv1 = node("TextureCoordinate", -2160, -240, coordinate_index=1)
gm4 = sample_gm(wpos, -1660, 660)

uv_gr1 = shader(-1700, -280, "2K Ardennes Gravel 1.80m micro UV", "return Pos.xy * 0.01 / 1.80;", 2, Pos=wpos)
uv_gr2 = shader(
    -1700,
    -120,
    "2K Ardennes Gravel 4.85m rotated UV",
    """
float2 m = Pos.xy * 0.01;
return float2(0.751 * m.x - 0.660 * m.y, 0.660 * m.x + 0.751 * m.y) / 4.85;
""",
    2,
    Pos=wpos,
)
uv_grmacro = shader(-1700, 40, "Gravel 18m damp/dry macro UV", "return Pos.xy * 0.01 / 18.0;", 2, Pos=wpos)
uv_grsoil = shader(-1700, 220, "2K Gravel border soil UV", "return Pos.xy * 0.01 / 2.15;", 2, Pos=wpos)

gr_base1 = tex_sample(tex["T_Spa_GravelArdennes_Base"], uv_gr1, -1340, -340, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_norm1 = tex_sample(tex["T_Spa_GravelArdennes_Normal"], uv_gr1, -1340, -180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_orm1 = tex_sample(tex["T_Spa_GravelArdennes_ORM"], uv_gr1, -1340, -20, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
gr_base2 = tex_sample(tex["T_Spa_GravelArdennes_Base"], uv_gr2, -1340, 140, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_norm2 = tex_sample(tex["T_Spa_GravelArdennes_Normal"], uv_gr2, -1340, 300, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_macro = tex_sample(noise, uv_grmacro, -1340, 460, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
gr_soil_b = tex_sample(tex["T_Spa_SoilArdennes_Base"], uv_grsoil, -1340, 620, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
gr_soil_n = tex_sample(tex["T_Spa_SoilArdennes_Normal"], uv_grsoil, -1340, 780, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
gr_soil_orm = tex_sample(tex["T_Spa_SoilArdennes_ORM"], uv_grsoil, -1340, 940, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

gravel_field = shader(
    -760,
    440,
    "Curve-following FIA raked harrow furrows & Height-Lerp border",
    """
float trapM        = UV1.x;
float trapFrac     = UV1.y;
float grassDistM   = GM.a * 32.0;
float barrierDistM = GM.g * 10.0;

// Parallel 0.58 m FIA raked harrow furrows curving cleanly with every Spa corner!
float phase = (trapM + 0.22 * (Macro - 0.5)) * (6.2831853 / 0.58);
float fw = fwidth(trapM);
float edgeMargin = smoothstep(0.45, 1.35, trapM) * (1.0 - smoothstep(0.86, 0.98, trapFrac)) * smoothstep(0.35, 1.15, barrierDistM);
float furrowFade = (1.0 - smoothstep(0.05, 0.24, fw)) * edgeMargin;
float furrowWave = sin(phase) * (0.74 + 0.26 * sin(phase * 0.19 + Macro * 6.283));

// Height-Lerp dark damp Ardennes verge soil along outer grass/barrier rim
float rimZone = max(1.0 - smoothstep(0.05, 1.25, grassDistM), smoothstep(0.91, 0.995, trapFrac) * 0.72);
float soilBorder = saturate((rimZone * 0.94 + (SoilORM.b - GravORM.b) * 0.55 - 0.30) / 0.24) * smoothstep(0.03, 0.22, rimZone);
return float4(furrowWave, furrowFade, soilBorder, trapM);
""",
    4,
    UV1=uv1,
    GM=gm4,
    GravORM=(gr_orm1, "RGB"),
    SoilORM=(gr_soil_orm, "RGB"),
    Macro=(gr_macro, "R"),
)

spa_grav_dry_base = shader(
        -320,
        -240,
        "2K Ardennes raked gravel trap albedo",
        """
float3 gMix = lerp(Base1, Base2, 0.40);
float moisture = 0.84 + 0.28 * Macro;
float3 col = gMix * moisture * lerp(0.76, 1.15, ORM.r) * 1.16;
// Crisp FIA harrow furrow trough cavity AO & crest sunlit catch
col *= 1.0 + Field.x * Field.y * 0.140;
// Height-Lerp damp Ardennes humus/mud border along outer rim
col = lerp(col, SoilBase * 0.80, Field.z * 0.78);
return max(col, 0.0);
""",
        3,
        Base1=(gr_base1, "RGB"),
        Base2=(gr_base2, "RGB"),
        ORM=(gr_orm1, "RGB"),
        Macro=(gr_macro, "R"),
        SoilBase=(gr_soil_b, "RGB"),
        Field=gravel_field,
    )

spa_grav_dry_rough = shader(
        -320,
        80,
        "2K Ardennes gravel roughness",
        """
float r = clamp(0.92 + (ORM.g - 0.88) * 0.40 - (Macro - 0.5) * 0.08, 0.78, 0.98);
return lerp(r, 0.90, Field.z * 0.75);
""",
        1,
        ORM=(gr_orm1, "RGB"),
        Macro=(gr_macro, "R"),
        Field=gravel_field,
    )
spa_grav_dry_spec = node("Constant", -320, 220, r=0.20)

spa_grav_dry_norm = shader(
        -320,
        380,
        "2K Ardennes pebbles + curve-following FIA raked furrow normal",
        """
float distFade = 1.0 - smoothstep(0.05, 0.44, length(fwidth(Pos.xy) * 0.01));
float2 n2Rot = float2(0.751 * N2.x + 0.660 * N2.y, -0.660 * N2.x + 0.751 * N2.y);
float2 pebbleN = (N1.xy * 0.84 + n2Rot * 0.46) * 1.38 * distFade;

float relief = Field.x * Field.y * 2.65;
float3 a = ddx(Pos);
float3 b = ddy(Pos);
float3 surfN = normalize(cross(a, b));
float denom = max(0.25, length(cross(a, b)));
float3 slopeWS = (cross(b, surfN) * ddx(relief) + cross(surfN, a) * ddy(relief)) / denom;
float2 furrowN = -clamp(mul(Parameters.TangentToWorld, slopeWS).xy, -0.36, 0.36) * Field.y;

float2 totalN = lerp(pebbleN + furrowN, SoilN.xy * 0.78 * distFade, Field.z * 0.80);
return normalize(float3(totalN, 1.0));
""",
        3,
        Pos=wpos,
        N1=(gr_norm1, "RGB"),
        N2=(gr_norm2, "RGB"),
        SoilN=(gr_soil_n, "RGB"),
        Field=gravel_field,
    )
output_wet_global_pbr(mat, spa_grav_dry_base, spa_grav_dry_spec, spa_grav_dry_rough, spa_grav_dry_norm, min_rough=0.42, albedo_dark=0.58, wet_spec=0.32, sat_boost=1.12, grazing_sheen=0.025, far_min_rough=0.56)
save_mat(mat)


# ==============================================================================
# 5. M_SpaTerrain — Nanite 2K Lush Dark-Green Belgian Ardennes Forest Turf,
#    2048x2048 GroundMask Height-Lerp Grass/Verge/Mud Transitions & Slate Slopes
# ==============================================================================
mat = open_mat("M_SpaTerrain", nanite=True, two_sided=False)
node, output, shader, tex_sample, sample_gm = make_builder(mat)

wpos = node("WorldPosition", -2320, 40)
vnorm = node("VertexNormalWS", -2320, 260)
camvec = node("CameraVectorWS", -2320, 440)
gm4 = sample_gm(wpos, -1800, 860)

uv_g1 = shader(-1840, -520, "2K Ardennes Grass 3.1m micro UV", "return Pos.xy * 0.01 / 3.10;", 2, Pos=wpos)
uv_g2 = shader(
    -1840,
    -360,
    "2K Ardennes Grass 10.2m oblique mid/macro UV (35 deg)",
    """
float2 m = Pos.xy * 0.01;
return float2(0.819 * m.x - 0.574 * m.y, 0.574 * m.x + 0.819 * m.y) / 10.20;
""",
    2,
    Pos=wpos,
)
uv_soil = shader(-1840, -160, "2K Ardennes Soil/Mud 2.1m UV", "return Pos.xy * 0.01 / 2.10;", 2, Pos=wpos)
uv_rock = shader(
    -1840,
    20,
    "2K Ardennes Slate Rock 4.2m biplanar UV",
    """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / 4.20;
""",
    2,
    Pos=wpos,
    N=vnorm,
)
uv_org = shader(-1840, 180, "Organic verge noise UV", "return Pos.xy * 0.01 / 7.5;", 2, Pos=wpos)

g1_base = tex_sample(tex["T_Spa_GrassArdennes_Base"], uv_g1, -1480, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g1_norm = tex_sample(tex["T_Spa_GrassArdennes_Normal"], uv_g1, -1480, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
g1_orm = tex_sample(tex["T_Spa_GrassArdennes_ORM"], uv_g1, -1480, -360, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
g2_base = tex_sample(tex["T_Spa_GrassArdennes_Base"], uv_g2, -1480, -200, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g2_norm = tex_sample(tex["T_Spa_GrassArdennes_Normal"], uv_g2, -1480, -40, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

soil_base = tex_sample(tex["T_Spa_SoilArdennes_Base"], uv_soil, -1480, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
soil_norm = tex_sample(tex["T_Spa_SoilArdennes_Normal"], uv_soil, -1480, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
soil_orm = tex_sample(tex["T_Spa_SoilArdennes_ORM"], uv_soil, -1480, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

rock_base = tex_sample(tex["T_Spa_SlateRock_Base"], uv_rock, -1480, 600, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
rock_norm = tex_sample(tex["T_Spa_SlateRock_Normal"], uv_rock, -1480, 760, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
rock_orm = tex_sample(tex["T_Spa_SlateRock_ORM"], uv_rock, -1480, 920, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
org_noise = tex_sample(noise, uv_org, -1480, 1080, u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)

# Compute pixel-accurate GroundMask Height-Lerp weights once (Wave 1 barrierWear/soilBlend fix):
# Returns float4(soilBlend, gravelBlend, rockSlopeBlend, nearVergeMask)
terrain_weights = shader(
    -920,
    240,
    "Spa Wave 1 GroundMask Height-Lerp barrier/verge soil & slate slope weights",
    """
float borderM  = GM.r * 16.0;
float barrierM = GM.g * 10.0;
float gravelM  = GM.b * 12.0;

// Wave 1 fix: terrain clears wall at ~1.15 m, so widen barrierWear (0.65..3.10 m) & borderWear (0.25..2.40 m)
// and lower Height-Lerp floor to -0.18 with organic modulation so damp soil anchors EVERY wall, kerb & gravel edge!
float organic = (OrgNoise - 0.5) * 0.22;
float borderWear  = 1.0 - smoothstep(0.25, 2.40, borderM);
float barrierWear = 1.0 - smoothstep(0.65, 3.10, barrierM);
float rawWear = max(borderWear * 0.92, barrierWear * 0.88);

// Natural Ardennes pebble spill 0.15..2.30 m outside raked gravel traps
float gravelProx = 1.0 - smoothstep(0.15, 2.30, gravelM);

float hGrass = GrassORM.b;
float hSoil  = SoilORM.b;
float hRock  = RockORM.b;

float soilBlend   = saturate((rawWear * 1.15 + (hSoil - hGrass) * 0.46 + organic - 0.18) / 0.24) * smoothstep(0.03, 0.20, rawWear);
float gravelBlend = saturate((gravelProx * 1.02 + (hSoil - hGrass) * 0.52 + organic - 0.22) / 0.22) * smoothstep(0.04, 0.22, gravelProx);

// Steep Ardennes valley cuts (>28 deg slope) reveal stratified Belgian shale/slate rock via Height-Lerp
float steep = smoothstep(0.14, 0.38, 1.0 - saturate(N.z));
float rockBlend = saturate((steep * 1.08 + (hRock - hGrass) * 0.48 - 0.30) / 0.26) * smoothstep(0.04, 0.22, steep);

// Near trackside meadow zone (0..18 m) vs outer deep Ardennes forest valley hills
float nearMask = 1.0 - smoothstep(10.0, 16.0, borderM);
return float4(soilBlend, gravelBlend, rockBlend, nearMask);
""",
    4,
    N=vnorm,
    GM=gm4,
    GrassORM=(g1_orm, "RGB"),
    SoilORM=(soil_orm, "RGB"),
    RockORM=(rock_orm, "RGB"),
    OrgNoise=(org_noise, "R"),
)

spa_terr_dry_base = shader(
        -420,
        -280,
        "Wave 1 Damp Ardennes Turf + Fixed Barrier Soil + Grazing Fuzz + Forest Hillside Macro",
        """
struct ArdennesNoise {
    float H21(float2 p) {
        p = frac(p * float2(127.1, 311.7));
        p += dot(p, p + 34.7);
        return frac(p.x * p.y);
    }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p);
        f = f * f * (3.0 - 2.0 * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) {
        return 0.54 * VN(p) + 0.29 * VN(p * 2.07 + 13.7) + 0.17 * VN(p * 4.11 + 5.9);
    }
};
ArdennesNoise n;
float2 m = Pos.xy * 0.01;
float soilBlend   = W.x;
float gravelBlend = W.y;
float rockBlend   = W.z;
float nearMask    = W.w;

// Wave 1: Calibrated damp Belgian Ardennes olive/moss/humus/pine-needle turf (removed billiard-felt emerald tint!)
float3 gMix = lerp(Grass1, Grass2, 0.38);
float macroPatch = n.FBM(m * 0.022 + 3.4);
float medClump   = n.VN(m * 0.14 + 17.2);
float forestCanopy = n.FBM(m * 0.0062 + 29.1);
float gladeNoise   = n.VN(m * 0.0034 + 9.3);

gMix *= lerp(0.72, 1.26, macroPatch) * lerp(0.86, 1.14, medClump) * lerp(0.76, 1.10, GrassORM.r);

// Natural FIA trackside mown stripes within 15 m (+/-6.5% albedo, fading into wild Ardennes turf)
float stripeWave = sin(dot(m, float2(0.84, 0.54)) * 0.56);
float stripe = smoothstep(-0.62, 0.62, stripeWave);
gMix *= 1.0 + (stripe - 0.5) * 0.130 * nearMask * (1.0 - soilBlend * 0.85);

// Warm-olive grazing chlorophyll fuzz (kills flat plastic look at grazing driving angles)
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
float fuzz = pow(1.0 - ndotv, 3.8);
gMix += fuzz * 0.032 * float3(0.105, 0.122, 0.040) * (1.0 - soilBlend * 0.85);

// Outer Ardennes conifer-forest & mossy hillside variation + shaded woodland duff floor darkening
// (eliminates bright bare olive clay shining between conifer trunks on Kemmel/Stavelot/Blanchimont hills!)
float elevFrac = saturate(Pos.z / 10220.0);
float spruceBand = smoothstep(0.22, 0.70, forestCanopy + (1.0 - nearMask) * 0.24);
float3 spruceDeep = gMix * float3(0.46, 0.56, 0.44);
float3 pineHumus  = float3(0.044, 0.036, 0.020) * lerp(0.76, 1.14, macroPatch);
float3 mossShade  = float3(0.032, 0.046, 0.022) * lerp(0.80, 1.14, medClump);
float3 fernMoss   = gMix * float3(0.84, 0.90, 0.68);
float3 forestFloor = lerp(lerp(spruceDeep, pineHumus, 0.44), mossShade, 0.26);
float3 hillside = lerp(fernMoss, forestFloor, spruceBand);
float bracken = smoothstep(0.58, 0.86, gladeNoise) * (0.32 + 0.68 * elevFrac) * (1.0 - nearMask);
hillside = lerp(hillside, hillside * float3(1.18, 1.00, 0.68), bracken * 0.36);
float valleyDamp = (1.0 - smoothstep(0.0, 0.32, elevFrac));
hillside *= lerp(float3(1.0, 1.0, 1.0), float3(0.80, 0.88, 0.82), valleyDamp * 0.34);

float3 turfCol = lerp(hillside, gMix, nearMask * 0.78);

// Damp Ardennes humus/mud & Ardennes slate-gravel edge Height-Lerp transitions
float3 soilCol = SoilBase * lerp(0.76, 1.08, SoilORM.r) * 0.88;
float3 gravCol = SoilBase * float3(1.42, 1.48, 1.56) * lerp(0.82, 1.12, SoilORM.b);
float3 col = lerp(turfCol, soilCol, soilBlend);
col = lerp(col, gravCol, gravelBlend * 0.82);

// Steep Ardennes valley embankments blend into stratified Belgian shale/slate rock
float3 rockCol = RockBase * lerp(0.78, 1.12, RockORM.r) * lerp(0.84, 1.14, macroPatch);
col = lerp(col, rockCol, rockBlend * 0.82);
return max(col, 0.0);
""",
        3,
        Pos=wpos,
        W=terrain_weights,
        VNorm=vnorm,
        CamVec=camvec,
        Grass1=(g1_base, "RGB"),
        Grass2=(g2_base, "RGB"),
        GrassORM=(g1_orm, "RGB"),
        SoilBase=(soil_base, "RGB"),
        SoilORM=(soil_orm, "RGB"),
        RockBase=(rock_base, "RGB"),
        RockORM=(rock_orm, "RGB"),
    )

spa_terr_dry_norm = shader(
        -420,
        120,
        "Wave 1 dual-scale near+mid Ardennes turf, mud & slate normal (survives 15-120 m)",
        """
float fw = length(fwidth(Pos.xy) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.55, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.20, fw);
// Un-rotate GrassN2 from uv_g2's 35 deg rotation (cos=0.819, sin=0.574)
float2 nMid = float2(0.819 * GrassN2.x + 0.574 * GrassN2.y, -0.574 * GrassN2.x + 0.819 * GrassN2.y);
float2 nGrass = GrassN1.xy * (0.85 * nearFade) + nMid * (0.72 * midFade);
float2 nSoil  = SoilN.xy * (0.86 * nearFade + 0.34 * midFade);
float2 nRock  = RockN.xy * (1.10 * nearFade + 0.58 * midFade);
float2 n = lerp(nGrass, nSoil, max(W.x, W.y * 0.78));
n = lerp(n, nRock, W.z * 0.85);
return normalize(float3(n, 1.0));
""",
        3,
        Pos=wpos,
        W=terrain_weights,
        GrassN1=(g1_norm, "RGB"),
        GrassN2=(g2_norm, "RGB"),
        SoilN=(soil_norm, "RGB"),
        RockN=(rock_norm, "RGB"),
    )

spa_terr_dry_rough = shader(
        -420,
        340,
        "Option A Ardennes terrain roughness (damp hollow/verge mud 0.74-0.84 + matte turf)",
        """
float2 m = Pos.xy * 0.01;
float stripeWave = sin(dot(m, float2(0.84, 0.54)) * 0.56);
float stripe = smoothstep(-0.62, 0.62, stripeWave);
float stripeRough = (stripe - 0.5) * -0.120 * W.w * (1.0 - W.x * 0.85);
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + stripeRough, 0.84, 0.96);
// Slightly damper Ardennes hollow/verge mud contrast (R ~0.74-0.84)
float soilR  = clamp(0.79 + (SoilORM.g - 0.86) * 0.45, 0.74, 0.84);
float gravelR = 0.91;
float rockR  = clamp(0.84 + (RockORM.g - 0.82) * 0.45, 0.70, 0.96);
float r = lerp(grassR, soilR, W.x);
r = lerp(r, gravelR, W.y * 0.75);
r = lerp(r, rockR, W.z * 0.82);
return r;
""",
        1,
        Pos=wpos,
        W=terrain_weights,
        GrassORM=(g1_orm, "RGB"),
        SoilORM=(soil_orm, "RGB"),
        RockORM=(rock_orm, "RGB"),
    )

spa_terr_dry_spec = shader(
        -420,
        520,
        "Option A Ardennes terrain specular (matte grass 0.115, damp verge mud 0.18, slate 0.20)",
        """
float s = lerp(0.115, 0.18, W.x);
s = lerp(s, 0.14, W.y * 0.75);
return lerp(s, 0.20, W.z);
""",
        1,
        W=terrain_weights,
    )
output_wet_global_pbr(mat, spa_terr_dry_base, spa_terr_dry_spec, spa_terr_dry_rough, spa_terr_dry_norm, min_rough=0.42, albedo_dark=0.68, wet_spec=0.26, sat_boost=1.16, grazing_sheen=0.045, far_min_rough=0.58)
save_mat(mat)


# ==============================================================================
# 6. Wave 2A Anti-Cartoon Biplanar Detail Materials for Spa Guardrails, Tyre Walls & Structures
#    (M_SpaArmco, M_SpaTyreWall, M_SpaStructure, M_SpaCore)
#    - Calibrated FIA daylight albedos (white <= 0.60 linear -> zero porcelain clipping!)
#    - Mid-scale concrete/formwork/steel normals kept ALIVE past 15 m (out to ~130 m!)
#    - Formwork expansion joints (4 m pitch), damp splash (0..90 cm), rain-streak grime,
#      and racing-height (30..95 cm) tyre wall-rub scuffs!
# ==============================================================================
t_grime_shared = assets.load_asset("/Game/Track/PBR/T_PBR_GrimeRainStreaks")
t_scuff_shared = assets.load_asset("/Game/Track/PBR/T_PBR_TyreScuffDecal")
t_conc_shared_n = assets.load_asset("/Game/Track/PBR/T_PBR_ConcreteFormwork_Normal")
t_conc_shared_orm = assets.load_asset("/Game/Track/PBR/T_PBR_ConcreteFormwork_ORM")
assert t_grime_shared and t_scuff_shared and t_conc_shared_n and t_conc_shared_orm, "Import /Game/Track/PBR Wave 2A maps first"


def build_biplanar_nanite_mat(
    mat_name: str,
    det_norm_tex: u.Texture2D,
    det_orm_tex: u.Texture2D,
    tile_m: float,
    base_rough: float,
    metallic: float,
    specular: float,
    norm_strength: float,
    scuff_strength: float = 0.0,
    joint_strength: float = 0.0,
    rain_strength: float = 0.36,
    splash_strength: float = 0.38,
    use_uv0_height: bool = False,
    wet_profile: str = "concrete",
):
    m = open_mat(mat_name, nanite=True, two_sided=False)
    n_fn, out_fn, sh_fn, t_fn, _ = make_builder(m)

    tint = n_fn("VertexColor", -1240, -520)
    uv0 = n_fn("TextureCoordinate", -1800, -240)
    wpos = n_fn("WorldPosition", -1800, 80)
    vnorm = n_fn("VertexNormalWS", -1800, 280)

    uv_bi = sh_fn(
        -1360,
        140,
        f"{mat_name} biplanar near UV",
        f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / {tile_m:.3f};
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_bi_mid = sh_fn(
        -1360,
        300,
        f"{mat_name} biplanar mid-scale UV (alive past 15 m)",
        f"""
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / {tile_m * 2.55:.3f};
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_grime = sh_fn(
        -1360,
        -60,
        f"{mat_name} rain-streak & splash UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 7.5, p.z / 6.5);
""",
        2,
        Pos=wpos,
        N=vnorm,
    )
    uv_scuff = sh_fn(
        -1360,
        -240,
        f"{mat_name} wall tyre-scuff & joint UV",
        """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(UV0.x * 0.25 + horiz * 0.015, saturate(UV0.y));
""" if use_uv0_height else """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 11.0, frac(p.z / 1.35));
""",
        2,
        UV0=uv0,
        Pos=wpos,
        N=vnorm,
    )

    det_n = t_fn(det_norm_tex, uv_bi, -980, 120, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    det_n_mid = t_fn(det_norm_tex, uv_bi_mid, -980, 300, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
    det_orm = t_fn(det_orm_tex, uv_bi, -980, 480, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    grime = t_fn(t_grime_shared, uv_grime, -980, -60, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
    scuff = t_fn(t_scuff_shared, uv_scuff, -980, -240, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

    h_expr = "saturate(UV0.y)" if use_uv0_height else "saturate(frac(Pos.z * 0.0025 + 0.15))"
    dry_base_expr = sh_fn(
            -420,
            -220,
            f"{mat_name} weathered anti-cartoon albedo",
            f"""
// Calibrated FIA daylight albedo cap (white <= 0.60 linear -> zero porcelain clipping!)
float3 baseCol = Tint;
float maxC = max(baseCol.r, max(baseCol.g, baseCol.b));
if (maxC > 0.60) baseCol *= (0.60 / maxC);

float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.35, 2.25, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = {h_expr};

float microAO = lerp(1.0, lerp(0.76, 1.10, ORM.r), detailVis * 0.86);
float weather = (0.93 + 0.14 * (Grime.b - 0.5)) * microAO;
float3 col = baseCol * weather;

// Concrete / parapet 4 m vertical expansion joints
float jointMask = Scuff.g * isVert * {joint_strength:.3f} * detailVis;
col *= (1.0 - 0.44 * jointMask);

// Damp splash darkening along lower 0..85 cm band
float splash = (1.0 - smoothstep(0.06, 0.48, hNorm)) * isVert * (0.48 + 0.52 * Grime.g) * {splash_strength:.3f};
col = lerp(col, col * float3(0.56, 0.54, 0.50), saturate(splash));

// Vertical rain-streak grime under top edges & rooflines
float rain = Grime.r * isVert * (0.45 + 0.55 * smoothstep(0.35, 0.95, hNorm)) * {rain_strength:.3f};
col = lerp(col, col * float3(0.60, 0.60, 0.57), saturate(rain));

// Racing-height (30..95 cm) dark rubber tyre wall-rub scuffs
float scuffBand = smoothstep(0.18, 0.30, hNorm) * (1.0 - smoothstep(0.74, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * {scuff_strength:.3f});
col = lerp(col, float3(0.020, 0.020, 0.023), scuffAmt * 0.82);
return max(col, 0.0);
""",
            3,
            Tint=tint,
            UV0=uv0,
            Pos=wpos,
            N=vnorm,
            ORM=(det_orm, "RGB"),
            Grime=(grime, "RGB"),
            Scuff=(scuff, "RGB"),
        )
    dry_rough_expr = sh_fn(
            -420,
            40,
            f"{mat_name} weathered roughness",
            f"""
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.25, 1.85, fw);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = {h_expr};
float scuffBand = smoothstep(0.18, 0.30, hNorm) * (1.0 - smoothstep(0.74, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * {scuff_strength:.3f});
float r = {base_rough:.3f} + (Grime.b - 0.5) * 0.14 + (ORM.g - {base_rough:.3f}) * 0.52 * detailVis + Grime.r * isVert * 0.10;
r = lerp(r, 0.86, scuffAmt * 0.72);
return clamp(r, 0.18, 0.98);
""",
            1,
            UV0=uv0,
            Pos=wpos,
            N=vnorm,
            ORM=(det_orm, "RGB"),
            Grime=(grime, "RGB"),
            Scuff=(scuff, "RGB"),
        )
    out_fn(
        sh_fn(
            -420,
            200,
            f"{mat_name} metallic",
            f"""
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float scuffAmt = saturate(Scuff.r * isVert * {scuff_strength:.3f});
return {metallic:.3f} * (1.0 - scuffAmt * 0.85) * (1.0 - Grime.r * isVert * 0.30);
""",
            1,
            N=vnorm,
            Grime=(grime, "RGB"),
            Scuff=(scuff, "RGB"),
        ),
        "METALLIC",
    )
    dry_spec_expr = n_fn("Constant", -420, 320, r=specular)
    dry_norm_expr = sh_fn(
            -420,
            460,
            f"{mat_name} dual-scale biplanar normal (alive past 15 m!)",
            f"""
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.65, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.40, fw);
float2 n = DetN.xy * ({norm_strength:.3f} * nearFade) + DetNMid.xy * ({norm_strength * 0.58:.3f} * midFade);
return normalize(float3(n, 1.0));
""",
            3,
            Pos=wpos,
            DetN=(det_n, "RGB"),
            DetNMid=(det_n_mid, "RGB"),
        )
    if wet_profile == "armco":
        apply_trackside_wetness(m, weather_mpc, dry_base_expr, dry_rough_expr, dry_spec=dry_spec_expr, dry_norm=dry_norm_expr,
                                albedo_dark=0.76, sat_boost=1.05, wet_min_rough=0.18, wet_rough_scale=0.48,
                                wet_spec=0.62, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.34)
    elif wet_profile == "tyre":
        apply_trackside_wetness(m, weather_mpc, dry_base_expr, dry_rough_expr, dry_spec=dry_spec_expr, dry_norm=dry_norm_expr,
                                albedo_dark=0.65, sat_boost=1.04, wet_min_rough=0.22, wet_rough_scale=0.26,
                                wet_spec=0.58, vertical_drips=True, drip_min_rough=0.20, drip_max_rough=0.26, far_min_rough=0.38)
    else:
        apply_trackside_wetness(m, weather_mpc, dry_base_expr, dry_rough_expr, dry_spec=dry_spec_expr, dry_norm=dry_norm_expr,
                                albedo_dark=0.52, sat_boost=1.06, wet_min_rough=0.34, wet_rough_scale=0.48,
                                wet_spec=0.56, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28, far_min_rough=0.40)
    save_mat(m)


build_biplanar_nanite_mat(
    "M_SpaArmco",
    tex["T_Spa_Armco_Normal"],
    tex["T_Spa_Armco_ORM"],
    tile_m=1.45,
    base_rough=0.42,
    metallic=0.64,
    specular=0.52,
    norm_strength=0.95,
    scuff_strength=0.82,
    joint_strength=0.35,
    rain_strength=0.32,
    splash_strength=0.40,
    use_uv0_height=True,
    wet_profile="armco",
)
build_biplanar_nanite_mat(
    "M_SpaTyreWall",
    tex["T_Spa_RubberTyre_Normal"],
    tex["T_Spa_RubberTyre_ORM"],
    tile_m=1.10,
    base_rough=0.88,
    metallic=0.0,
    specular=0.26,
    norm_strength=1.22,
    scuff_strength=0.65,
    joint_strength=0.0,
    rain_strength=0.20,
    splash_strength=0.36,
    use_uv0_height=True,
    wet_profile="tyre",
)
build_biplanar_nanite_mat(
    "M_SpaStructure",
    t_conc_shared_n,
    t_conc_shared_orm,
    tile_m=2.85,
    base_rough=0.84,
    metallic=0.0,
    specular=0.34,
    norm_strength=1.08,
    scuff_strength=0.72,
    joint_strength=0.78,
    rain_strength=0.44,
    splash_strength=0.44,
    use_uv0_height=False,
    wet_profile="concrete",
)
build_biplanar_nanite_mat(
    "M_SpaCore",
    t_conc_shared_n,
    t_conc_shared_orm,
    tile_m=2.60,
    base_rough=0.78,
    metallic=0.04,
    specular=0.38,
    norm_strength=0.96,
    scuff_strength=0.35,
    joint_strength=0.65,
    rain_strength=0.42,
    splash_strength=0.40,
    use_uv0_height=False,
    wet_profile="concrete",
)

u.log("All Spa-Francorchamps P0/Wave2A textures and materials created cleanly.")
