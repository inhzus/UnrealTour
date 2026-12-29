"""Run with UnrealEditor-Cmd -run=pythonscript -script=<path to this file>."""
import struct
import sys
import zlib
from pathlib import Path
import unreal as u

_TRACK_TOOLS_DIR = str(Path(__file__).resolve().parent)
if _TRACK_TOOLS_DIR not in sys.path:
    sys.path.insert(0, _TRACK_TOOLS_DIR)
from TrackWetnessHelper import apply_trackside_wetness

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
folder = '/Game/Track'
pbr_folder = '/Game/Track/PBR'
noise = assets.load_asset('/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq')
assert noise

WRAP_SHARED = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP_SHARED = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS
FROM_ASSET = u.SamplerSourceMode.SSM_FROM_TEXTURE_ASSET

weather_mpc = assets.load_asset('/Game/Rendering/MPC_TourWeather')
assert weather_mpc, 'Missing /Game/Rendering/MPC_TourWeather (run CreateWeatherAssets.py first)'
t_wetness_default = assets.load_asset('/Game/Rendering/T_TrackWetness_Default')
assert t_wetness_default, 'Missing /Game/Rendering/T_TrackWetness_Default (run CreateWeatherAssets.py first)'


def ensure_ground_mask_default():
    asset_path = pbr_folder + '/T_GroundMask_Default'
    if assets.does_asset_exist(asset_path):
        tex = assets.load_asset(asset_path)
        if tex:
            return tex
    # Write a tiny 4x4 RGBA(255,255,255,255) PNG so GroundMask TextureSampleParameter2D
    # compiles cleanly with SAMPLERTYPE_LINEAR_COLOR and previews as far-from-borders.
    out_dir = Path(u.Paths.project_saved_dir()) / 'TrackPBR'
    out_dir.mkdir(parents=True, exist_ok=True)
    png_path = out_dir / 'T_GroundMask_Default.png'

    def chunk(tag, data):
        return (
            struct.pack('>I', len(data))
            + tag
            + data
            + struct.pack('>I', zlib.crc32(tag + data) & 0xFFFFFFFF)
        )

    w, h = 4, 4
    raw = b''.join(b'\x00' + b'\xff\xff\xff\xff' * w for _ in range(h))
    png = (
        b'\x89PNG\r\n\x1a\n'
        + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 6, 0, 0, 0))
        + chunk(b'IDAT', zlib.compress(raw, 6))
        + chunk(b'IEND', b'')
    )
    png_path.write_bytes(png)

    task = u.AssetImportTask()
    task.set_editor_property('automated', True)
    task.set_editor_property('replace_existing', True)
    task.set_editor_property('save', False)
    task.set_editor_property('filename', str(png_path.resolve()))
    task.set_editor_property('destination_path', pbr_folder)
    task.set_editor_property('destination_name', 'T_GroundMask_Default')
    tools.import_asset_tasks([task])

    tex = assets.load_asset(asset_path)
    assert tex, 'Failed to create T_GroundMask_Default'
    tex.set_editor_property('srgb', False)
    tex.set_editor_property('compression_settings', u.TextureCompressionSettings.TC_VECTOR_DISPLACEMENTMAP)
    tex.set_editor_property('filter', u.TextureFilter.TF_BILINEAR)
    tex.set_editor_property('address_x', u.TextureAddress.TA_CLAMP)
    tex.set_editor_property('address_y', u.TextureAddress.TA_CLAMP)
    tex.set_editor_property('mip_gen_settings', u.TextureMipGenSettings.TMGS_NO_MIPMAPS)
    assert assets.save_loaded_asset(tex, False)
    return tex


def load_pbr(name):
    tex = assets.load_asset(pbr_folder + '/' + name)
    assert tex, f'Missing PBR texture: {pbr_folder}/{name}'
    return tex


gm_default = ensure_ground_mask_default()

t_asphalt_base = load_pbr('T_PBR_AsphaltRace_Base')
t_asphalt_norm = load_pbr('T_PBR_AsphaltRace_Normal')
t_asphalt_orm = load_pbr('T_PBR_AsphaltRace_ORM')

t_runoff_base = load_pbr('T_PBR_AsphaltRunoff_Base')
t_runoff_norm = load_pbr('T_PBR_AsphaltRunoff_Normal')
t_runoff_orm = load_pbr('T_PBR_AsphaltRunoff_ORM')

t_astro_base = load_pbr('T_PBR_Astroturf_Base')
t_astro_norm = load_pbr('T_PBR_Astroturf_Normal')
t_astro_orm = load_pbr('T_PBR_Astroturf_ORM')

t_conc_norm = load_pbr('T_PBR_ConcreteFormwork_Normal')
t_conc_orm = load_pbr('T_PBR_ConcreteFormwork_ORM')
t_corrug_norm = load_pbr('T_PBR_CorrugatedMetal_Normal')
t_corrug_orm = load_pbr('T_PBR_CorrugatedMetal_ORM')
t_steel_norm = load_pbr('T_PBR_GalvanizedSteel_Normal')
t_steel_orm = load_pbr('T_PBR_GalvanizedSteel_ORM')
t_rubber_norm = load_pbr('T_PBR_RubberTread_Normal')
t_rubber_orm = load_pbr('T_PBR_RubberTread_ORM')
t_grime = load_pbr('T_PBR_GrimeRainStreaks')
t_scuff = load_pbr('T_PBR_TyreScuffDecal')
t_sponsor = load_pbr('T_PBR_SponsorBoardAtlas')

t_grass_base = load_pbr('T_PBR_GrassParkland_Base')
t_grass_norm = load_pbr('T_PBR_GrassParkland_Normal')
t_grass_orm = load_pbr('T_PBR_GrassParkland_ORM')

t_soil_base = load_pbr('T_PBR_SoilVerge_Base')
t_soil_norm = load_pbr('T_PBR_SoilVerge_Normal')
t_soil_orm = load_pbr('T_PBR_SoilVerge_ORM')

t_gravel_base = load_pbr('T_PBR_GravelSilverstone_Base')
t_gravel_norm = load_pbr('T_PBR_GravelSilverstone_Normal')
t_gravel_orm = load_pbr('T_PBR_GravelSilverstone_ORM')


def material(name):
    path = folder + '/' + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else (
        tools.create_asset(name, folder, u.Material, u.MaterialFactoryNew()))
    edit.delete_all_material_expressions(m)
    return m


def node(kind, x, y, **props):
    n = edit.create_material_expression(mat, getattr(u, 'MaterialExpression' + kind), x, y)
    for key, value in props.items():
        n.set_editor_property(key, value)
    return n


def output(expr, key):
    assert edit.connect_material_property(expr, '', getattr(u.MaterialProperty, 'MP_' + key))


def shader(x, y, label, code, size, **sources):
    inputs = []
    for name in sources:
        pin = u.CustomInput()
        pin.set_editor_property('input_name', name)
        inputs.append(pin)
    n = node('Custom', x, y, description=label, code=code, inputs=inputs,
             output_type=getattr(u.CustomMaterialOutputType, 'CMOT_FLOAT' + str(size)))
    for name, source in sources.items():
        expression, channel = source if isinstance(source, tuple) else (source, '')
        assert edit.connect_material_expressions(expression, channel, n, name)
    return n


def tex_sample(texture, uv_expr, x, y, stype, shared=WRAP_SHARED):
    n = node('TextureSample', x, y, texture=texture, sampler_type=stype, sampler_source=shared)
    assert edit.connect_material_expressions(uv_expr, '', n, 'UVs')
    return n


def sample_ground_mask(wpos, x, y):
    bounds = node(
        'VectorParameter', x - 480, y + 120,
        parameter_name='GroundMaskBounds',
        default_value=u.LinearColor(-70000.0, -90000.0, 1.0 / 230000.0, 1.0 / 180000.0),
    )
    bounds4 = node('AppendVector', x - 260, y + 120)
    assert edit.connect_material_expressions(bounds, '', bounds4, 'A')
    assert edit.connect_material_expressions(bounds, 'A', bounds4, 'B')
    gm_uv = shader(
        x - 80, y, 'GroundMask world UV',
        'return saturate((Pos.xy - Bounds.xy) * Bounds.zw);',
        2, Pos=wpos, Bounds=bounds4,
    )
    gm_tex = node(
        'TextureSampleParameter2D', x + 160, y,
        texture=gm_default,
        parameter_name='GroundMask',
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=CLAMP_SHARED,
    )
    assert edit.connect_material_expressions(gm_uv, '', gm_tex, 'UVs')
    gm4 = node('AppendVector', x + 400, y)
    assert edit.connect_material_expressions(gm_tex, '', gm4, 'A')
    assert edit.connect_material_expressions(gm_tex, 'A', gm4, 'B')
    return gm4


def grain(uv, y, along, across):
    coord = node('Multiply', -1160, y)
    scale = node('Constant2Vector', -1440, y + 65, r=along, g=across)
    assert edit.connect_material_expressions(uv, '', coord, 'A')
    assert edit.connect_material_expressions(scale, '', coord, 'B')
    tex = node('TextureSample', -910, y, texture=noise,
               sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE,
               sampler_source=WRAP_SHARED)
    assert edit.connect_material_expressions(coord, '', tex, 'UVs')
    return tex, 'R'


def variation(uv):
    # Smooth a lattice of hashed values with a full 3000 m lap period.
    return shader(-1940, 400, 'Irregular resurfacing and moisture', """
float2 p = UV * float2(0.16, 0.34);
p.y += 0.42 * sin(0.06283185 * UV.x);
float2 f = smoothstep(0., 1., frac(p));
float2 base = floor(p);
float2 x = frac((base.x + float2(0., 1.)) / 480.) * 480.;
float4 h = frac(x.xyxy * 0.1031 + (base.y + float4(0., 0., 1., 1.)) * 0.3179);
h *= h + 31.7;
h = frac(h * (h + 9.1));
float2 row = lerp(h.xz, h.yw, f.x);
float coarse = lerp(row.x, row.y, f.y);

float2 p2 = UV * float2(0.45, 0.78);
p2.y += 0.27 * cos(0.12566371 * UV.x);
float2 f2 = smoothstep(0., 1., frac(p2));
float2 b2 = floor(p2);
float2 x2 = frac((b2.x + float2(0., 1.)) / 1350.) * 1350.;
float4 h2 = frac(x2.xyxy * 0.1373 + (b2.y + float4(0., 0., 1., 1.)) * 0.2931);
h2 *= h2 + 27.3;
h2 = frac(h2 * (h2 + 11.7));
float2 r2 = lerp(h2.xz, h2.yw, f2.x);
return 0.62 * coarse + 0.38 * lerp(r2.x, r2.y, f2.y);
""", 1, UV=uv)


def save(masked=False):
    if masked:
        mat.set_editor_property('two_sided', True)
        mat.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
        mat.set_editor_property('opacity_mask_clip_value', .42)
    assert assets.save_loaded_asset(mat, False)
    u.log('Created ' + mat.get_name())


# P1.0-C3: Named wet-road PBR CSE constants (zero magic numbers; 100% visual parity with Wave 2A).
WET_DRY_EPSILON = 1e-4                   # Minimum Wet.r*Showroom before wet shading activates
WET_WHITE_LINE_INNER_LO_M = 7.28         # m, FIA white edge-line inner blend start
WET_WHITE_LINE_INNER_HI_M = 7.36         # m, FIA white edge-line inner blend end
WET_WHITE_LINE_OUTER_LO_M = 7.48         # m, FIA white edge-line outer blend start
WET_WHITE_LINE_OUTER_HI_M = 7.54         # m, FIA white edge-line outer blend end
WET_KERB_INNER_LO_M = 7.48               # m, Silverstone kerb inner blend start
WET_KERB_INNER_HI_M = 7.56               # m, Silverstone kerb inner blend end
WET_KERB_OUTER_LO_M = 8.50               # m, Silverstone kerb outer blend start
WET_KERB_OUTER_HI_M = 8.56               # m, Silverstone kerb outer blend end
WET_ASTRO_INNER_LO_M = 8.64              # m, astroturf strip inner blend start
WET_ASTRO_INNER_HI_M = 8.70              # m, astroturf strip inner blend end
WET_ASTRO_OUTER_LO_M = 9.44              # m, Silverstone astroturf outer blend start
WET_ASTRO_OUTER_HI_M = 9.50              # m, Silverstone astroturf outer blend end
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


def output_wet_road_pbr(dry_base, dry_spec, dry_rough, dry_norm, road_uv, tint_vc, is_kerb_only=False, agg_height=None):
    """Item 457 M1 Three-Zone Wet PBR: Aggregate-Through Wet Film + Organic Basin Puddles + 3-Scale Micro Ripples + Wind Capillary Waves."""
    uv2 = node('TextureCoordinate', -20, -680, coordinate_index=2)
    wet_tex = node(
        'TextureSampleParameter2D', 200, -680,
        texture=t_wetness_default,
        parameter_name='TrackWetnessField',
        sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_COLOR,
        sampler_source=FROM_ASSET,
    )
    assert edit.connect_material_expressions(uv2, '', wet_tex, 'UVs')
    wet4 = node('AppendVector', 440, -680)
    assert edit.connect_material_expressions(wet_tex, '', wet4, 'A')
    assert edit.connect_material_expressions(wet_tex, 'A', wet4, 'B')

    mpc_rain = node('CollectionParameter', 200, -520, collection=weather_mpc, parameter_name='RainIntensity')
    mpc_time = node('CollectionParameter', 200, -400, collection=weather_mpc, parameter_name='WeatherTime')
    mpc_show = node('CollectionParameter', 200, -280, collection=weather_mpc, parameter_name='ShowroomMask')
    mpc_wind = node('CollectionParameter', 200, -160, collection=weather_mpc, parameter_name='WindAndCamVel')
    wpos = node('WorldPosition', 200, -40)
    cpos = node('CameraPositionWS', 200, 80)
    vnorm = node('VertexNormalWS', 200, 200)
    if agg_height is None:
        agg_height = node('Constant', 200, 320, r=0.5)

    kerb_flag = '1.0' if is_kerb_only else '0.0'

    wet_eval = shader(560, -260, 'P1.0-C3 Shared WetEval CSE Prefix (Item 457 M1: effWet, isAstro, puddleRaw, camDistCm)', f"""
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

    wet_base = shader(860, -420, 'Item 457 M1 Wet Albedo, Organic Basin Puddles & Transient Tire Wake', f"""
if (WetEval.z < 0.0) return DryBase;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float edge = abs(Road.y);
float isWhiteLine = smoothstep({WET_WHITE_LINE_INNER_LO_M}, {WET_WHITE_LINE_INNER_HI_M}, edge)
                  * (1.0 - smoothstep({WET_WHITE_LINE_OUTER_LO_M}, {WET_WHITE_LINE_OUTER_HI_M}, edge));
float isKerb = max({kerb_flag},
    smoothstep({WET_KERB_INNER_LO_M}, {WET_KERB_INNER_HI_M}, edge)
    * (1.0 - smoothstep({WET_KERB_OUTER_LO_M}, {WET_KERB_OUTER_HI_M}, edge)));
float darkTarget = lerp({WET_ASPHALT_DARK_TARGET}, {WET_PAINT_DARK_TARGET}, max(isWhiteLine, isKerb));
darkTarget = lerp(darkTarget, {WET_ASTRO_DARK_TARGET}, isAstro);
float3 wetCol = DryBase * lerp(1.0, darkTarget, effWet);
float puddleMask = smoothstep({WET_PUDDLE_ALBEDO_LO}, {WET_PUDDLE_ALBEDO_HI}, WetEval.z) * (1.0 - isAstro);
wetCol *= lerp(1.0, {WET_PUDDLE_ALBEDO_TINT}, puddleMask);
return max(wetCol, 0.0);
""", 3, DryBase=dry_base, WetEval=wet_eval, Road=road_uv)

    wet_spec = shader(860, -140, 'Item 457 M1 Wet Film & Puddle Dielectric Specular', f"""
if (WetEval.z < 0.0) return DrySpec;
float targetSpec = lerp({WET_ASPHALT_SPEC}, {WET_ASTRO_SPEC}, WetEval.y);
return clamp(lerp(DrySpec, targetSpec, WetEval.x), {WET_SPEC_MIN}, {WET_SPEC_MAX});
""", 1, DrySpec=dry_spec, WetEval=wet_eval)

    wet_rough = shader(860, 120, 'Item 457 M1 Aggregate-Through Wet Film Roughness, Organic Basin Puddles & Horizon Specular AA', f"""
if (WetEval.z < 0.0) return DryR;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleRaw = WetEval.z;
float camDistCm = WetEval.w;
float wetR = max(saturate(Wet.r), 1e-4);
float dryLine = saturate((1.0 - effWet / wetR) / {WET_DRY_LINE_WET_REDUCTION});
float wakeBoost = smoothstep(0.05, 0.45, dryLine);

// Aggregate-through wet film: exposed stone peaks poke slightly through thin film (R ~0.24)
// while micro-valleys hold glossy water (R ~0.135) -> real broken tarmac sheen, NEVER an ice-rink!
float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
float filmBaseR = lerp({WET_FILM_VALLEY_ROUGH}, {WET_FILM_PEAK_ROUGH}, aggPeak);
float wetFilmTarget = lerp(filmBaseR, {WET_FILM_DRY_LINE_ROUGH}, max(dryLine, wakeBoost * 0.65));
float wetFilmNearR = max({WET_FILM_MIN_ROUGH}, lerp(DryR, wetFilmTarget, effWet));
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
float aaR2 = min(nVar * {WET_SPEC_AA_VAR_SCALE}, {WET_SPEC_AA_MAX_R2});
outR = sqrt(saturate(outR * outR + aaR2));

if (puddleMask < {WET_PUDDLE_CLAMP_EPS}) outR = max({WET_FILM_MIN_ROUGH}, outR);
outR = lerp(outR, max({WET_ASTRO_MIN_ROUGH}, lerp(DryR, {WET_ASTRO_TARGET_ROUGH}, effWet)), isAstro);
return clamp(outR, {WET_ROUGH_MIN}, {WET_ROUGH_MAX});
""", 1, DryR=dry_rough, WetEval=wet_eval, Wet=wet4, VNorm=vnorm, AggH=agg_height)

    wet_norm = shader(860, 420, 'Item 457 M1 Aggregate-Through Wet Normal + 3-Scale Micro Raindrop Ripples + Wind Capillary Waves', f"""
if (WetEval.z < 0.0) return DryNorm;
float effWet = WetEval.x;
float isAstro = WetEval.y;
float puddleMask = smoothstep({WET_PUDDLE_MASK_LO}, {WET_PUDDLE_MASK_HI}, WetEval.z) * (1.0 - isAstro);
float aggPeak = smoothstep(0.28, 0.84, saturate(AggH));
// Preserve 80-95% of 2K aggregate normal through thin wet film; flatten only inside true standing basin puddles!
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
            float2 c = (h - 0.5) * 0.48;
            float2 dVec = gv - c;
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

// Subtle organic wind-gust capillary micro-chop inside standing puddles (domain-warped, zero parallel washboard!)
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
""", 3, DryNorm=dry_norm, WetEval=wet_eval, WPos=wpos, CamPos=cpos, RainInt=mpc_rain, Time=mpc_time, WindCam=(mpc_wind, ''), AggH=agg_height)

    output(wet_base, 'BASE_COLOR')
    output(wet_spec, 'SPECULAR')
    output(wet_rough, 'ROUGHNESS')
    output(wet_norm, 'NORMAL')


def output_wet_global_pbr(dry_base, dry_spec, dry_rough, dry_norm, min_rough=0.27, albedo_dark=0.52, wet_spec=0.50,
                          sat_boost=1.08, grazing_sheen=0.0, far_min_rough=0.40, far_start_cm=4800.0, far_end_cm=9500.0):
    """Wave 1A (M5) delegate to unified apply_trackside_wetness with Specular AA & distance floor."""
    apply_trackside_wetness(
        mat,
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
# M_Circuit — Option A PBR Reflectance & Specular Contrast Calibration:
#   - 2K T_PBR_AsphaltRace (1.82 m micro + oblique 5.88 m macro normal persistence
#     out to ~90 m + distance/mip variance roughness compensation -> ZERO 20 m plastic ribbon!)
#   - Silverstone GP dry British airfield granite tarmac (off-line R ~0.80-0.88, S ~0.32),
#     stronger resurfacing-patch roughness contrast (+/-0.08), rubbered racing groove
#     (R ~0.52-0.62, S ~0.45), dusty off-line marbles (R ~0.88-0.92, S ~0.22)
#   - Silverstone FIA kerbs with chipped exposed concrete roughness (~0.88, S ~0.28)
#     + crisp white-line roughness/specular separation
#   - Woven Astroturf Specular dropped 0.50 -> 0.16 with Astroturf_ORM.g roughness (0.84-0.94)
# ==============================================================================
mat = material('M_Circuit')
uv = node('TextureCoordinate', -2250, -250)
line = node('TextureCoordinate', -930, -330, coordinate_index=1)
paint = node('VertexColor', -910, -600)
patch = variation(uv)
aggregate = shader(-1710, -140, 'Displaced grain', """
return Road + float2(0.46, -0.34) * (Patch - 0.5);
""", 2, Road=uv, Patch=patch)

# 2K racing asphalt UV (1.82 m micro + 5.88 m oblique 37-deg macro aggregate for ~90 m persistence)
uv_asp_micro = shader(-1460, -520, '2K Asphalt micro UV', 'return UV * 0.55;', 2, UV=aggregate)
uv_asp_mid = shader(-1460, -360, '2K Asphalt 5.88m oblique macro UV (37 deg)', """
return float2(0.798 * UV.x - 0.602 * UV.y, 0.602 * UV.x + 0.798 * UV.y) * 0.170;
""", 2, UV=aggregate)
uv_astro = shader(-1460, 120, '2K Astroturf UV', 'return UV * 0.62;', 2, UV=uv)
uv_kerb = shader(-1460, 560, '2K Kerb concrete UV', 'return UV * 0.85;', 2, UV=uv)

asp_base1 = tex_sample(t_asphalt_base, uv_asp_micro, -1140, -640, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
asp_norm1 = tex_sample(t_asphalt_norm, uv_asp_micro, -1140, -480, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
asp_norm2 = tex_sample(t_asphalt_norm, uv_asp_mid, -1140, -320, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
asp_orm1 = tex_sample(t_asphalt_orm, uv_asp_micro, -1140, -160, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

astro_base = tex_sample(t_astro_base, uv_astro, -1140, 80, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
astro_norm = tex_sample(t_astro_norm, uv_astro, -1140, 240, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
astro_orm = tex_sample(t_astro_orm, uv_astro, -1140, 400, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

kerb_norm = tex_sample(t_conc_norm, uv_kerb, -1140, 580, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

# Keep cheap 64x64 noise strictly for smooth low-frequency macro streaks & rubber breakup
streak = grain(uv, 940, .026, .76)
macro_coord = shader(-1440, 1180, 'Macro tarmac wear', """
return float2(0.14 * UV.x + 0.11 * UV.y, -0.09 * UV.x + 0.17 * UV.y);
""", 2, UV=aggregate)
macro = grain(macro_coord, 1180, 1.0, 1.0)

# Pack float4(totalWear, grooveFilm, marblesMask, kerbScrub) so dry tarmac,
# rubbered racing groove, and off-line dusty marbles separate cleanly across Roughness & Specular.
rubber = shader(-550, 60, 'Driven line groove, braking rubber, marbles and kerb scrub', """
float s = Road.x;
float edge = abs(Road.y);
float wobble = 0.24 * (Patch - 0.5) + 0.06 * sin(s * 0.12566371);
float d = Lane.x + wobble;
float wheels = abs(abs(d) - 0.84);
float path = 1.0 - smoothstep(0.75, 2.65, abs(d) + 0.35 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.06, 0.62, wheels);
float braking = saturate(Lane.y - 1.);
float polish = (0.21 * path + 0.16 * tracks) * (0.74 + 0.90 * saturate(Lane.y)) * (0.65 + 0.7 * Streak);
float brakeOffset = 0.22 * (Macro - 0.5) + 0.14 * sin(s * 0.0837758);
float w1 = abs(abs(d + brakeOffset) - 0.84);
float w2 = abs(abs(d - brakeOffset * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.24, 0.78, Lane.y) * smoothstep(0.32, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.48;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.26 * smoothstep(0.35, 0.8, Macro);
float drift = 0.11 * sin(s * 0.104719755) + 0.13 * (Patch - .5);
float locks = 1. - smoothstep(.085,.146, abs(abs(Lane.x + drift - .18) - .815));
locks += .64 * (1. - smoothstep(.074,.16, abs(abs(Lane.x - drift + .29) - .86)));
skid += braking * (.52 * locks + .17 * tracks) * smoothstep(.19,.62,Streak + .24 * Patch);
float apexKerb = smoothstep(7.25, 7.62, edge) * (1.0 - smoothstep(8.18, 8.68, edge));
float kerbScrub = apexKerb * saturate(Lane.y) * (0.51 * Streak + 0.47 * smoothstep(0.35, 0.86, Macro)) * (1. - smoothstep(2.4,5.,abs(Lane.x)));
float offLine = smoothstep(4.85, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.20 + 0.38 * Lane.y) * (0.35 * Streak + 0.45 * smoothstep(0.55, 0.88, AspH));
float flecks = smoothstep(0.74, 0.92, AspH + 0.24 * (Patch - 0.5) + 0.14 * (Macro - 0.5));
float marbles = saturate(flecks * offLine * (0.35 + 0.65 * saturate(Lane.y)) + debris * 0.65);
float groove = saturate(polish * 1.05 + skid * 0.75);
float totalWear = saturate(polish + skid + kerbScrub + .38 * debris);
return float4(totalWear, groove, marbles, saturate(kerbScrub));
""", 4, Road=uv, Lane=line, Patch=patch, Streak=streak, AspH=(asp_orm1, 'B'), Macro=macro)

circuit_dry_base = shader(-220, -420, '2K PBR aggregate, kerbs and woven astroturf', """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float isKerb = smoothstep(7.48, 7.54, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
// 2K granite asphalt aggregate normalized to mean ~1.0 (preserves 2ce4a55 charcoal EV)
float3 aspFactor = clamp(AspBase1 / 0.052, 0.62, 1.48);
float tarmacMod = (0.98 + 0.14 * (Macro - 0.5) + 0.14 * (Patch - 0.5) + 0.06 * (Streak - 0.5)) * lerp(0.84, 1.06, AspORM.r);
float kerbMod = (0.96 + 0.12 * (AspORM.r - 0.5) + 0.10 * (Macro - 0.5));
float3 grainCol = lerp(aspFactor * tarmacMod, float3(kerbMod, kerbMod, kerbMod), isKerb);

float crown = 1.03 - 0.075 * smoothstep(2.2, 7.3, edge);
float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteLineChip = smoothstep(0.54, 0.84, chipNoise) * smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * smoothstep(7.52, 7.66, edge) * (1.0 - smoothstep(8.46, 8.56, edge));
float3 binder = lerp(float3(.052,.052,.053), float3(.225,.214,.198), step(7.50, edge));

float apron = edge - 9.57;
float bars = abs(frac((Road.x + apron * 0.82) / 6.0) - 0.5);
float aa = clamp(fwidth(bars), 0.002, 0.2);
float hatch = (1.0 - smoothstep(0.135 - aa, 0.135 + aa, bars)) * smoothstep(0.85, 1.05, apron);
float3 escapeStripe = lerp(Tint, float3(0.42, 0.44, 0.41), hatch * (0.76 + 0.18 * (AspORM.b - 0.5)));
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
escapeStripe *= lerp(1.0, 0.82, isWhiteLine);
float3 coat = lerp(escapeStripe, binder, saturate(whiteLineChip * 0.58 + kerbChip * 0.48));

// Real 2K matted woven nylon astroturf PBR (eliminates sin*sin synthetic grid)
float3 astroCol = AstroBase * (0.94 + 0.14 * (Macro - 0.5));
// Keep subtle dirt/soil dusting along the outer astroturf verge lip
float outerDust = smoothstep(9.26, 9.54, edge) * (0.38 + 0.48 * Macro);
astroCol = lerp(astroCol, float3(0.088, 0.074, 0.052), outerDust * 0.48);

// Synchronized 3-ribs-per-2m sawtooth kerb trough AO, mortar contact seams & 2 m block joints
float ribPhase = frac(Road.x * 1.5);
float ribTrough = (1.0 - smoothstep(0.0, 0.10, ribPhase)) + smoothstep(0.90, 1.0, ribPhase);
float ribCrest = smoothstep(0.24, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.48, ribPhase));
float ribFade = 1.0 - smoothstep(0.06, 0.40, fwidth(Road.x));
float lipCrease = (1.0 - smoothstep(0.0, 0.040, abs(edge - 7.505))) + 1.00 * (1.0 - smoothstep(0.0, 0.048, abs(edge - 8.525)));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float groove = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fwidth(Road.x)));
coat *= 1.0 - saturate(0.38 * groove + 0.055 * ribTrough * ribFade + 0.24 * lipCrease) * isKerb;
coat *= 1.0 + 0.045 * ribCrest * ribFade * isKerb;

// Slotted drainage channels in the black curb reveal and concrete apron
float drain = max(1.-smoothstep(.043,.067,abs(edge-8.60)),(1.-smoothstep(.042,.065,abs(edge-9.49))) * step(Tint.g,.3));
float slot = abs(frac(10.*Road.x)-.5);
float slat = lerp(1.-smoothstep(.15,.23,slot),.38,saturate(fwidth(Road.x)*12.));
coat = lerp(coat, lerp(float3(.14,.15,.148),float3(.009,.009,.009),slat), drain * (1.-smoothstep(.05,.21,fwidth(edge))));

// Longitudinal paving machine joints and subtle tar-banded transverse seams
float jointL = abs(edge - 2.55 + 0.042 * (Patch - 0.5) + 0.018 * (AspORM.b - 0.5));
float jointR = abs(edge - 5.15 - 0.036 * (Macro - 0.5));
float seamL = 1.0 - smoothstep(0.006, 0.044 + fwidth(edge), jointL);
float seamR = 1.0 - smoothstep(0.006, 0.048 + fwidth(edge), jointR);
float seam = saturate(seamL + 0.75 * seamR) * (1.0 - smoothstep(0.02, 0.16, fwidth(edge))) * onRoad;
float tCrack = abs(frac(Road.x / 37.5 + 0.03 * (Macro - 0.5)) - 0.5);
float transverse = (1.0 - smoothstep(0.0, 0.0035 + fwidth(Road.x / 37.5), tCrack)) * (1.0 - smoothstep(0.02, 0.12, fwidth(Road.x))) * onRoad * 0.45;
// Scattered rubber marbles off the racing line
float flecks = smoothstep(0.76, 0.93, AspORM.b + 0.24 * (Patch - 0.5) + 0.14 * (Macro - 0.5));
float marbles = flecks * smoothstep(4.6, 7.35, edge) * (0.35 + 0.65 * Lane.y) * onRoad;
// Irregular tar repairs following fatigue cracks and old milling patches
float fracture = abs(Patch + .090 * (Macro-.5) + .035 * (AspORM.b-.5) - .412);
float tar = (1.-smoothstep(.002,.013,fracture)) * smoothstep(.42,.72,Macro) * onRoad;
float repair = smoothstep(.45,.56,Patch+.05*(Macro-.5)) * onRoad;
coat *= (1.-.36*tar) * lerp(float3(1.,.994,.986),float3(.86,.875,.895),repair);
float rubberDark = lerp(.40,.54,onRoad);
float3 roadOut = coat * grainCol * crown * (1.01 - rubberDark * Wear.x) * (1.0 - 0.28 * seam - 0.32 * transverse) * (1.0 - 0.68 * marbles);
// Replace coat cleanly on astroturf band while keeping outer dust & drainage channels intact
return lerp(roadOut, astroCol, isAstro * (1.0 - drain));
""", 3, Tint=paint, Road=uv, AspBase1=(asp_base1, 'RGB'),
              AspORM=(asp_orm1, 'RGB'), AstroBase=(astro_base, 'RGB'),
              Patch=patch, Streak=streak, Wear=rubber, Lane=line, Macro=macro)

circuit_dry_spec = shader(-220, 225, 'Option A Silverstone dielectric specular: dry granite, groove, marbles, kerb & matte astroturf', """
float edge = abs(Road.y);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.44, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float drain = max(1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
                  (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteChip = smoothstep(0.54, 0.84, chipNoise) * isWhiteLine;
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float joint = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fwidth(Road.x)));

// Off-line dry British airfield granite tarmac (S ~0.32) vs rubbered groove (S ~0.41) vs dusty marbles (S ~0.22)
float aspSpec = 0.32 + (Patch - 0.5) * 0.03 + (AspORM.r - 0.5) * 0.02;
aspSpec = lerp(aspSpec, 0.41, smoothstep(0.08, 0.90, Wear.y));
aspSpec = lerp(aspSpec, 0.22, smoothstep(0.10, 0.78, Wear.z));
// Crisp white-line separation (chipped areas drop back to matte granite asphalt)
aspSpec = lerp(aspSpec, 0.42, isWhiteLine * (1.0 - whiteChip * 0.65));

// Painted Silverstone kerb (S ~0.46) vs chipped raw exposed concrete (S ~0.28) vs rubber scrub & joints
float kerbSpec = 0.45 + 0.03 * ribCrest;
kerbSpec = lerp(kerbSpec, 0.28, kerbChip * 0.82);
kerbSpec = lerp(kerbSpec, 0.40, Wear.w * 0.55);
kerbSpec = lerp(kerbSpec, 0.24, joint * 0.80);

float s = lerp(aspSpec, kerbSpec, isKerb);
// Woven astroturf: kill waxy plastic sky glare (0.50 -> 0.16) to match matte parkland turf
s = lerp(s, 0.16, isAstro * (1.0 - drain));
s = lerp(s, 0.42, drain * 0.75);
return clamp(s, 0.14, 0.52);
""", 1, Tint=paint, Road=uv, AspORM=(asp_orm1, 'RGB'), Patch=patch, Wear=rubber, Macro=macro)

circuit_dry_rough = shader(-220, 65, 'Option A Silverstone roughness: dry granite, resurfacing patches, groove, chipped kerb & astroturf', """
float edge = abs(Road.y);
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.44, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float drain = max(1.0 - smoothstep(0.043, 0.067, abs(edge - 8.60)),
                  (1.0 - smoothstep(0.042, 0.065, abs(edge - 9.49))) * step(Tint.g, 0.30));

float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
// Distance/mip variance roughness compensation (+0.13 as micro-stone normal filters out -> kills 20 m plastic ribbon!)
float mipComp = (1.0 - nearFade) * 0.13;

float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear.x;
float whiteChip = smoothstep(0.54, 0.84, chipNoise) * isWhiteLine;
float kerbChip = smoothstep(0.68, 0.90, chipNoise) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float joint = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fw));

// Dry coarse British airfield granite tarmac (off-line R ~0.80-0.88) + stronger +/-0.08 resurfacing-patch contrast
float repair = smoothstep(0.45, 0.56, Patch + 0.05 * (Macro - 0.5));
float patchContrast = (Patch - 0.5) * 0.08 + (repair - 0.5) * 0.08;
float dryAspR = clamp(lerp(0.82, 0.88, smoothstep(2.4, 7.1, edge)) + (AspORM.g - 0.66) * 0.30 + patchContrast + (Macro - 0.5) * 0.04, 0.78, 0.93);
// Rubbered racing groove film (near R ~0.61-0.68, full mip compensation at grazing distance -> zero white-silver glare!)
float grooveAmt = smoothstep(0.08, 0.90, Wear.y);
float grooveR = clamp(0.63 + (AspORM.g - 0.66) * 0.22 + (Macro - 0.5) * 0.04, 0.58, 0.70);
float aspR = lerp(dryAspR, grooveR, grooveAmt);
// Off-line rubber marbles: dusty matte clumps (R ~0.88-0.92)
aspR = lerp(aspR, clamp(0.90 + (Macro - 0.5) * 0.04, 0.88, 0.92), smoothstep(0.10, 0.78, Wear.z));
// Fold lost micro-normal slope variance back into roughness across BOTH off-line tarmac and racing groove
aspR = clamp(aspR + mipComp, 0.58, 0.96);
// Crisp white-line road paint roughness separation (0.62-0.68; chipped areas revert to rough tarmac)
aspR = lerp(aspR, clamp(0.64 + (Macro - 0.5) * 0.06 + mipComp * 0.55, 0.58, 0.78), isWhiteLine * (1.0 - whiteChip * 0.65));

// Silverstone FIA kerbs: semi-matte paint + exposed chipped concrete roughness (~0.88)
float kerbR = 0.54 - 0.08 * ribCrest + (Macro - 0.5) * 0.06 + mipComp * 0.45;
kerbR = lerp(kerbR, 0.88, kerbChip * 0.85);
kerbR = lerp(kerbR, 0.66, Wear.w * 0.55);
kerbR = lerp(kerbR, 0.92, joint * 0.82);

float roadRough = clamp(lerp(aspR, kerbR, isKerb), 0.46, 0.95);
// Woven astroturf roughness driven directly by 2K Astroturf_ORM.g (0.84-0.94 matte fibrous range)
float astroRough = clamp(0.89 + (AstroORM.g - 0.79) * 0.55 + (Macro - 0.5) * 0.04 + (1.0 - nearFade) * 0.04, 0.84, 0.94);
float outR = lerp(roadRough, astroRough, isAstro * (1.0 - drain));
return lerp(outR, 0.58, drain * 0.75);
""", 1, Tint=paint, Road=uv, AspORM=(asp_orm1, 'RGB'), AstroORM=(astro_orm, 'RGB'),
              Patch=patch, Wear=rubber, Macro=macro)

circuit_dry_norm = shader(-220, 410, 'Option A dual-scale near+mid asphalt normal (alive to ~90 m), kerb concrete & astroturf', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.48, 7.56, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float fw = fwidth(Road.x);
float nearFade = 1.0 - smoothstep(0.05, 0.36, fw);
float midFade  = 1.0 - smoothstep(0.28, 1.55, fw);

// Un-rotate 5.88 m oblique macro aggregate normal (-37 deg) so mid/far grazing tarmac keeps granular breakup out to ~90 m
float2 nMid = float2(0.798 * AspNorm2.x + 0.602 * AspNorm2.y, -0.602 * AspNorm2.x + 0.798 * AspNorm2.y);
float3 nAsp = float3(AspNorm.xy * (0.88 * nearFade) + nMid * (0.68 * midFade), 1.0);

// Crisp molded-concrete fine normal on painted FIA kerbs + subtle block joints & rib micro-bevel
float joint = frac(.5 * Road.x + .5) - .5;
float relief = sign(joint) * (1. - smoothstep(.003, .023, abs(joint))) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.08 - smoothstep(0.33, 0.95, ribPhase) * 0.035;
float lipEdge = (1.0 - smoothstep(0.0, 0.05, abs(edge - 7.54))) * 0.18 - (1.0 - smoothstep(0.0, 0.06, abs(edge - 8.48))) * 0.18;
float kerbPersist = nearFade + 0.28 * midFade;
float3 nKerb = float3(
    KerbNorm.x * 0.54 * kerbPersist + (0.44 * relief + ribRamp) * nearFade,
    KerbNorm.y * 0.54 * kerbPersist + lipEdge * sign(Road.y) * nearFade,
    1.0);
float3 nAstro = float3(AstroNorm.xy * (0.95 * nearFade + 0.25 * midFade), 1.0);

float3 nOut = lerp(nAsp, nKerb, isKerb);
nOut = lerp(nOut, nAstro, isAstro);
return normalize(nOut);
""", 3, Tint=paint, Road=uv, AspNorm=(asp_norm1, 'RGB'), AspNorm2=(asp_norm2, 'RGB'),
              KerbNorm=(kerb_norm, 'RGB'), AstroNorm=(astro_norm, 'RGB'))
output_wet_road_pbr(circuit_dry_base, circuit_dry_spec, circuit_dry_rough, circuit_dry_norm, uv, paint, is_kerb_only=False, agg_height=(asp_orm1, 'B'))
save()


# ==============================================================================
# M_DebrisFence (unchanged)
# ==============================================================================
mat = material('M_DebrisFence')
uv = node('TextureCoordinate', -740, 160)
output(shader(-300, -240, 'Galvanized steel wire tint', """
return Tint * 1.45 + float3(0.055, 0.062, 0.068);
""", 3, Tint=node('VertexColor', -620, -240)), 'BASE_COLOR')
output(node('Constant', -260, -80, r=.48), 'ROUGHNESS')
output(node('Constant', -260, 40, r=.52), 'METALLIC')
output(shader(-320, 220, 'Anti-aliased woven diamond mesh', """
float2 netUV = float2(Net.x, min(Net.y, 2.38) + max(Net.y - 2.38, 0.) * 0.66);
float2 q = float2(netUV.x + netUV.y, netUV.x - netUV.y) / 0.145;
float2 wire = abs(frac(q + 0.5) - 0.5);
float2 span = fwidth(q);
float2 halfW = clamp(0.044 + span * 0.22, 0.044, 0.14);
float2 fade = 1.0 - smoothstep(0.32, 0.88, span);
float2 m = (1.0 - smoothstep(halfW - 0.015, halfW + 0.015, wire)) * fade;
return max(m.x, m.y);
""", 1, Net=uv), 'OPACITY_MASK')
save(True)


# ==============================================================================
# M_Verge — P0.1 + P0.3 Overhaul:
#   - 2K T_PBR_GrassParkland (dual non-harmonic 3.57 m + 11.8 m = 573 px/m)
#   - 2K T_PBR_SoilVerge (2.22 m = 922 px/m) + 2K T_PBR_GravelSilverstone (1.92 m)
#   - Pixel-level 2K GroundMask distance field + Height-Lerp organic edge transitions
#     (completely eliminates smeared 19.6 m vertex EdgeDirtFactor & 11.5 px/m Tuft normal!)
#   - Early-gated Voronoi outfield saves 14+ HLSL FBM/VN calls per pixel on near grass!
#   - Calibrated to muted Northamptonshire green matching M_GrassTuft & 2ce4a55 EV.
# ==============================================================================
mat = material('M_Verge')
uv = node('TextureCoordinate', -2350, -320)
uv1 = node('TextureCoordinate', -2350, -120, coordinate_index=1)
tint = node('VertexColor', -2350, -520)
wpos = node('WorldPosition', -2350, 120)
vnorm = node('VertexNormalWS', -2350, 280)
camvec = node('CameraVectorWS', -2350, 440)

gm4 = sample_ground_mask(wpos, -1820, 620)

uv_g1 = shader(-1860, -520, '2K Grass micro UV', 'return UV * 0.28;', 2, UV=uv)
uv_g2 = shader(-1860, -360, '2K Grass oblique mid/macro UV (37 deg)', """
return float2(0.076 * UV.x - 0.057 * UV.y, 0.057 * UV.x + 0.076 * UV.y);
""", 2, UV=uv)
uv_soil = shader(-1860, -140, '2K Soil UV', 'return UV * 0.45;', 2, UV=uv)

g1_base = tex_sample(t_grass_base, uv_g1, -1520, -680, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g1_norm = tex_sample(t_grass_norm, uv_g1, -1520, -520, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
g1_orm = tex_sample(t_grass_orm, uv_g1, -1520, -360, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
g1_orm4 = node('AppendVector', -1260, -360)
assert edit.connect_material_expressions(g1_orm, '', g1_orm4, 'A')
assert edit.connect_material_expressions(g1_orm, 'A', g1_orm4, 'B')
g2_base = tex_sample(t_grass_base, uv_g2, -1520, -200, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
g2_norm = tex_sample(t_grass_norm, uv_g2, -1520, -40, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

soil_base = tex_sample(t_soil_base, uv_soil, -1520, 120, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
soil_norm = tex_sample(t_soil_norm, uv_soil, -1520, 280, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
soil_orm = tex_sample(t_soil_orm, uv_soil, -1520, 440, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

# Compute pixel-accurate Height-Lerp weights once and share across Albedo / Normal / Roughness / Specular
# Returns float4(soilBlend, gravelBlend, stripeMask, turfMask)
verge_weights = shader(-940, 260, 'Pixel-level GroundMask Height-Lerp weights', """
float turfMask = smoothstep(0.18, 0.82, saturate(Mask.x));
float borderM  = GM.r * 16.0;
float barrierM = GM.g * 10.0;
float gravelM  = GM.b * 12.0;

// Combine pixel-level 2K distance field with VergeApronSkirt vertex seam (Mask.y > 0)
float skirtDirt = saturate(Mask.y);
// Organic worn soil & thatch margin along track/runoff/barrier bases
float borderWear  = max(1.0 - smoothstep(0.12, 1.45, borderM), skirtDirt * 0.92);
float barrierWear = 1.0 - smoothstep(0.15, 1.85, barrierM);
float rawWear = max(borderWear * 0.90, barrierWear * 0.82);

// Crisp natural pebble & gravel-dust bleed spilling 0.08..1.75 m from gravel traps onto adjacent grass verge
float gravelProximity = 1.0 - smoothstep(0.08, 1.75, gravelM);

// Height-Lerp using 2K ORM.b height maps + ORM.a gravel-bleed mask so grass blades interlock with soil & grit
float hGrass = GrassORM.b;
float bleedMask = GrassORM.a;
float hSoil  = SoilORM.b;

float soilBlend = saturate((rawWear * 1.12 + (hSoil - hGrass) * 0.50 - 0.24) / 0.24) * smoothstep(0.04, 0.22, rawWear);
float gravelBlend = saturate((gravelProximity * 0.98 + (bleedMask - 0.45) * 0.55 + (hSoil - hGrass) * 0.35 - 0.26) / 0.22) * smoothstep(0.05, 0.24, gravelProximity);
// Keep skirtDirt cleanly visible on the narrow 85 cm beveled curb drop skirt
soilBlend = max(soilBlend, smoothstep(0.22, 0.82, skirtDirt * (0.78 + 0.45 * hSoil)));

float stripeWave = sin(dot(UV, float2(0.89, 0.456)) * 0.5712); // ~5.5 m parallel mower stripes
float stripe = smoothstep(-0.62, 0.62, stripeWave);
return float4(soilBlend, gravelBlend, stripe, turfMask);
""", 4, UV=uv, Mask=uv1, GM=gm4, GrassORM=g1_orm4, SoilORM=(soil_orm, 'RGB'))

verge_dry_base = shader(-420, -280, 'Wave 1 3-octave parkland grass, Height-Lerp soil/gravel, grazing fuzz & Voronoi outfield', """
struct LandNoise {
    float H21(float2 p) {
        p = frac(p * float2(127.1, 311.7)); p += dot(p, p + 34.7); return frac(p.x * p.y);
    }
    float2 H22(float2 p) {
        float3 a = frac(p.xyx * float3(123.34, 234.34, 345.65));
        a += dot(a, a + 34.45);
        return frac(float2(a.x * a.y, a.y * a.z));
    }
    float VN(float2 p) {
        float2 i = floor(p), f = frac(p); f = f * f * (3. - 2. * f);
        float a = H21(i), b = H21(i + float2(1., 0.)), c = H21(i + float2(0., 1.)), d = H21(i + float2(1., 1.));
        return lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
    }
    float FBM(float2 p) {
        return 0.55 * VN(p) + 0.28 * VN(p * 2.03 + 13.1) + 0.17 * VN(p * 4.07 + 5.3);
    }
};
LandNoise n;
float soilBlend   = W.x;
float gravelBlend = W.y;
float stripe      = W.z;
float turfMask    = W.w;
float hillFactor  = saturate(-Mask.y);

// Wave 1: Desaturated living Northamptonshire ryegrass (zero neon astro-turf, natural green luma)
float3 gMix = lerp(Grass1, Grass2, 0.38) * float3(1.06, 1.24, 1.00);
float macroPatch = n.FBM(UV * 0.022 + 4.1);
float medClump = n.VN(UV * 0.14 + 13.7);
float dryPatch = smoothstep(0.48, 0.84, n.VN(UV * 0.012 + 21.3));
gMix *= lerp(0.80, 1.22, macroPatch) * lerp(0.90, 1.12, medClump) * lerp(0.82, 1.12, GrassORM.r);
gMix = lerp(gMix, gMix * float3(1.22, 1.06, 0.80), dryPatch * 0.32);

// Natural FIA broadcast 5.5 m parallel mower stripes (+/-8.5% albedo, attenuated near soil borders)
float stripeFactor = 1.0 + (stripe - 0.5) * 0.170 * (1.0 - soilBlend * 0.85);
gMix *= stripeFactor;
gMix *= lerp(float3(1.0, 1.0, 1.0), Tint / max(float3(0.112, 0.183, 0.055), 0.001), 0.14);

// Subtle warm-olive grazing chlorophyll fuzz (replaces plastic specular sheen!)
float ndotv = saturate(dot(normalize(VNorm), normalize(CamVec)));
float fuzz = pow(1.0 - ndotv, 3.8);
gMix += fuzz * 0.036 * float3(0.125, 0.138, 0.044) * (1.0 - soilBlend * 0.85) * (0.78 + 0.44 * stripe);

// Rich damp British loam soil & pea-gravel dust Height-Lerp border transitions
float3 soilCol = SoilBase * lerp(0.76, 1.08, SoilORM.r) * 0.80;
float3 gravCol = SoilBase * float3(1.50, 1.54, 1.60) * lerp(0.82, 1.12, SoilORM.b);
float3 nearCol = lerp(gMix, soilCol, soilBlend);
nearCol = lerp(nearCol, gravCol, gravelBlend * 0.86);

// Distant Northamptonshire Voronoi pastures & wooded hills (skipped completely on near trackside!)
float3 outCol = nearCol;
if (turfMask < 0.995)
{
    float2 warp = (float2(n.FBM(UV * 0.0028 + 4.7), n.FBM(UV * 0.0028 + 29.3)) - 0.5) * 165.0;
    float2 q = (UV + warp) / 235.0;
    float2 ip = floor(q);
    float2 fp = frac(q);
    float d1 = 8.0, d2 = 8.0;
    float2 bestCell = ip;
    for (int oy = -1; oy <= 1; ++oy) {
        for (int ox = -1; ox <= 1; ++ox) {
            float2 g = float2(ox, oy);
            float2 o = 0.14 + 0.72 * n.H22(ip + g);
            float2 diff = g + o - fp;
            float d = dot(diff, diff);
            if (d < d1) { d2 = d1; d1 = d; bestCell = ip + g; }
            else if (d < d2) { d2 = d; }
        }
    }
    float borderDist = (sqrt(d2) - sqrt(d1)) * 235.0;
    float r1 = n.H21(bestCell + 3.7);
    float r2 = n.H21(bestCell * 1.7 + 9.2);
    float r3 = n.H21(bestCell + 21.3);

    float3 field;
    if (r1 < 0.34)      field = float3(0.072, 0.098, 0.038);
    else if (r1 < 0.62) field = float3(0.058, 0.084, 0.033);
    else if (r1 < 0.78) field = float3(0.098, 0.114, 0.048);
    else if (r1 < 0.90) field = float3(0.138, 0.128, 0.068);
    else                field = float3(0.108, 0.096, 0.056);
    field *= (0.88 + 0.24 * r3);

    float rowAngle = r2 * 6.2831853;
    float rows = sin(dot(UV, float2(cos(rowAngle), sin(rowAngle))) * 0.42);
    field *= 1.0 + 0.032 * rows * lerp(0.20, 1.0, smoothstep(0.68, 0.88, r1));
    float texLum = dot(Grass2, float3(0.3, 0.59, 0.11)) / 0.068;
    field *= clamp(lerp(1.0, texLum, 0.44), 0.74, 1.26);
    field *= 0.86 + 0.28 * n.VN(UV * 0.011 + r3 * 19.0);

    float hn = n.VN(UV * 0.11 + 17.0);
    float hedge = 1.0 - smoothstep(1.5, 11.0, borderDist + (hn - 0.5) * 6.0);
    field = lerp(field, lerp(float3(0.034, 0.054, 0.022), float3(0.060, 0.080, 0.034), hn), hedge * 0.46);

    float hillWood = smoothstep(0.30, 0.78, n.VN(UV * 0.0065 + 7.1));
    float3 hillCol = lerp(float3(0.060, 0.086, 0.038), float3(0.036, 0.058, 0.028), hillWood);
    field = lerp(field, hillCol, hillFactor * 0.62);

    outCol = lerp(field, nearCol, turfMask);
}
return max(outCol, 0.0);
""", 3, UV=uv, Tint=tint, Mask=uv1, W=verge_weights, VNorm=vnorm, CamVec=camvec,
              Grass1=(g1_base, 'RGB'), Grass2=(g2_base, 'RGB'), GrassORM=g1_orm4,
              SoilBase=(soil_base, 'RGB'), SoilORM=(soil_orm, 'RGB'))

verge_dry_norm = shader(-420, 120, 'Wave 1 dual-scale near+mid turf & soil normal (survives 15-120 m)', """
float fw = length(fwidth(UV));
float nearFade = 1.0 - smoothstep(0.08, 0.55, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.20, fw);
// Un-rotate GrassN2 from uv_g2's 37 deg rotation (cos=0.80, sin=0.60)
float2 nMid = float2(0.80 * GrassN2.x + 0.60 * GrassN2.y, -0.60 * GrassN2.x + 0.80 * GrassN2.y);
float2 nGrass = GrassN1.xy * (0.85 * nearFade) + nMid * (0.72 * midFade);
float2 nSoil  = SoilN.xy * (0.85 * nearFade + 0.34 * midFade);
float2 nMix = lerp(nGrass, nSoil, max(W.x, W.y * 0.85));
float strength = lerp(0.55, 1.00, W.w);
return normalize(float3(nMix * strength, 1.0));
""", 3, UV=uv, W=verge_weights, GrassN1=(g1_norm, 'RGB'), GrassN2=(g2_norm, 'RGB'), SoilN=(soil_norm, 'RGB'))

verge_dry_rough = shader(-420, 340, 'Wave 1 matte fibrous verge roughness with mower-stripe shift', """
float stripeRough = (W.z - 0.5) * -0.130 * (1.0 - W.x * 0.85);
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + stripeRough, 0.84, 0.96);
float soilR  = clamp(0.89 + (SoilORM.g - 0.88) * 0.45, 0.82, 0.96);
float r = lerp(grassR, soilR, max(W.x, W.y));
return lerp(0.94, r, W.w);
""", 1, W=verge_weights, GrassORM=g1_orm4, SoilORM=(soil_orm, 'RGB'))

verge_dry_spec = shader(-420, 520, 'Wave 1 matte dielectric verge specular (kills plastic sheen)', """
float baseSpec = lerp(0.115, 0.128, max(W.x, W.y));
return lerp(0.11, baseSpec, W.w);
""", 1, W=verge_weights)
output_wet_global_pbr(verge_dry_base, verge_dry_spec, verge_dry_rough, verge_dry_norm, min_rough=0.42, albedo_dark=0.68, wet_spec=0.26, sat_boost=1.16, grazing_sheen=0.045, far_min_rough=0.58)
save()


# ==============================================================================
# M_VergeSkirt — Wave 1 Feathered 40-55 cm Transition Skirt for Silverstone L32 Gravel
#   & L55 Runoff Outer Edges (eliminates razor-sharp 3.5 cm floating polygon knife-edges!)
#   VertexColor.a = geometric feather [1.0 inner lip -> 0.0 outer grass]
#   UV1.x = 0.0 (L55 runoff edge) | 1.0 (L32 gravel trap edge)
# ==============================================================================
mat = material('M_VergeSkirt')
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('two_sided', False)
wpos_sk = node('WorldPosition', -2100, 40)
vcol_sk = node('VertexColor', -2100, -320)
vcol_sk4 = node('AppendVector', -1840, -320)
assert edit.connect_material_expressions(vcol_sk, '', vcol_sk4, 'A')
assert edit.connect_material_expressions(vcol_sk, 'A', vcol_sk4, 'B')
uv1_sk = node('TextureCoordinate', -2100, -140, coordinate_index=1)

uv_sk_soil = shader(-1740, -120, 'Skirt Soil UV', 'return Pos.xy * 0.01 * 0.48;', 2, Pos=wpos_sk)
uv_sk_grav = shader(-1740, 40, 'Skirt Gravel UV', 'return Pos.xy * 0.01 * 0.52;', 2, Pos=wpos_sk)
uv_sk_grass = shader(-1740, 200, 'Skirt Grass Bleed UV', 'return Pos.xy * 0.01 * 0.30;', 2, Pos=wpos_sk)

sk_soil_b = tex_sample(t_soil_base, uv_sk_soil, -1400, -240, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
sk_soil_n = tex_sample(t_soil_norm, uv_sk_soil, -1400, -80, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
sk_soil_orm = tex_sample(t_soil_orm, uv_sk_soil, -1400, 80, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grav_b = tex_sample(t_gravel_base, uv_sk_grav, -1400, 240, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
sk_grav_n = tex_sample(t_gravel_norm, uv_sk_grav, -1400, 400, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
sk_grav_orm = tex_sample(t_gravel_orm, uv_sk_grav, -1400, 560, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grass_orm = tex_sample(t_grass_orm, uv_sk_grass, -1400, 720, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
sk_grass_orm4 = node('AppendVector', -1140, 720)
assert edit.connect_material_expressions(sk_grass_orm, '', sk_grass_orm4, 'A')
assert edit.connect_material_expressions(sk_grass_orm, 'A', sk_grass_orm4, 'B')

skirt_rgba = shader(-560, -120, 'Feathered gravel-dust & soil transition skirt RGBA', """
float feather = saturate(VCol.a);
float isGravel = saturate(UV1.x);
float bleed = GrassORM.a;
float hDetail = lerp(SoilORM.b, GravORM.b, isGravel);

// Break up straight polygon border with organic soil/pebble height-lerp + gravel-bleed mask
float organic = (hDetail - 0.5) * 0.42 + (bleed - 0.5) * 0.36;
float alpha = smoothstep(0.06, 0.88, feather * 1.12 + organic * (1.0 - abs(feather * 2.0 - 1.0)));
alpha *= smoothstep(0.0, 0.08, feather);

float3 soilCol = SoilBase * lerp(0.76, 1.06, SoilORM.r) * 0.82;
float3 gravCol = GravBase * lerp(0.78, 1.12, GravORM.r) * 0.94;
// Mix damp loam & scattered pebbles on gravel edges; damp soil & asphalt dust on L55 runoff edges
float3 runCol = lerp(soilCol, float3(0.062, 0.060, 0.056), smoothstep(0.55, 0.98, feather) * 0.65);
float3 grvMix = lerp(soilCol * 1.08, gravCol, smoothstep(0.22, 0.82, feather + (GravORM.b - 0.5) * 0.35));
float3 col = lerp(runCol, grvMix, isGravel);
return float4(max(col, 0.0), saturate(alpha * 0.94));
""", 4, VCol=vcol_sk4, UV1=uv1_sk, SoilBase=(sk_soil_b, 'RGB'), SoilORM=(sk_soil_orm, 'RGB'),
                    GravBase=(sk_grav_b, 'RGB'), GravORM=(sk_grav_orm, 'RGB'), GrassORM=sk_grass_orm4)

output(shader(-200, -180, 'VergeSkirt RGB', 'return RGBA.rgb;', 3, RGBA=skirt_rgba), 'BASE_COLOR')
output(shader(-200, -20, 'VergeSkirt Opacity', 'return RGBA.a;', 1, RGBA=skirt_rgba), 'OPACITY')
output(shader(-200, 140, 'VergeSkirt Roughness', """
return clamp(lerp(0.90, 0.93, saturate(UV1.x)) + (SoilORM.g - 0.90) * 0.35, 0.84, 0.96);
""", 1, UV1=uv1_sk, SoilORM=(sk_soil_orm, 'RGB')), 'ROUGHNESS')
output(node('Constant', -200, 280, r=0.12), 'SPECULAR')
output(shader(-200, 420, 'VergeSkirt Normal', """
float fw = length(fwidth(Pos.xy) * 0.01);
float fade = 1.0 - smoothstep(0.08, 0.65, fw);
float2 n = lerp(SoilN.xy * 0.72, GravN.xy * 0.85, saturate(UV1.x));
return normalize(float3(n * fade, 1.0));
""", 3, Pos=wpos_sk, UV1=uv1_sk, SoilN=(sk_soil_n, 'RGB'), GravN=(sk_grav_n, 'RGB')), 'NORMAL')
save()


# ==============================================================================
# M_Highlands, M_Schist, M_Formwork, M_Armco, M_Bark, M_Grove (preserved intact)
# ==============================================================================
mat = material('M_Highlands')
uv = node('TextureCoordinate', -1580, -250)
tint = node('VertexColor', -920, -400)
field = grain(uv, 0, .0045, .0075)
meadow = grain(uv, 400, .12, .19)
oblique_h = shader(-1360, 760, 'Oblique pasture', """
return float2(0.062 * UV.x - 0.041 * UV.y, 0.041 * UV.x + 0.062 * UV.y);
""", 2, UV=uv)
crop = grain(oblique_h, 760, 1.0, 1.0)
output(shader(-440, -290, 'Lichen, scree and mountain forest', """
return Tint * (.83 + .62 * (Field - .5) + .45 * (Meadow - .5) + .39 * (Crop - .5));
""", 3, Tint=tint, UV=uv, Field=field, Meadow=meadow, Crop=crop), 'BASE_COLOR')
output(node('Constant', -300, 200, r=.96), 'ROUGHNESS')
output(node('Constant', -300, 380, r=.1), 'SPECULAR')
save()

mat = material('M_Schist')
position = node('WorldPosition', -2070, -380)
layers = shader(-1610, -315, 'Folded strata, joints, fines and lichen', """
struct SchistNoise {
    float value(float2 p) {
        float2 i = floor(p);
        float2 a = smoothstep(0.,1.,frac(p));
        float4 h = frac((i.x + float4(0.,1.,0.,1.))*.1031 +
                        (i.y + float4(0.,0.,1.,1.))*.3179);
        h *= h+31.7;
        h = frac(h*(h+9.1));
        float2 row = lerp(h.xz,h.yw,a.x);
        return lerp(row.x,row.y,a.y);
    }
};
SchistNoise n;
float3 p = Position*.01;
float x = dot(p.xy,float2(.78,.63));
float y = dot(p.xy,float2(-.63,.78));
float2 a = float2(x+.36*p.z,y-.6*p.z);
float fold = n.value(a*.16);
float2 q = float2(x-.67*y, p.z+.19*x-.1*y+1.86*fold);
float chips = n.value(a*3.7+q*1.9);
float fine = n.value(float2(y,x)+q*float2(14.,29.));
q.y += (chips-.5)*.14 + n.value(a*.83)*.54;
float detail = n.value(q*float2(1.55,9.3));
float band = n.value(q*float2(.19,1.65));
float bed = abs(frac(q.y*.77+band*.24)-.5);
float joint = abs(frac(.18*y+.25*x-.24*p.z+.46*fold+.12*chips)-.5);
float seam = 1.-smoothstep(.004,.067,min(bed,joint*1.6));
float grain = .31*chips+.24*fine+.45*detail;
float stain = smoothstep(.35,.77,n.value(a*.35+q*.05)+.42*(grain-.5));
float moss = (1.-smoothstep(1.6,8.8,p.z))*smoothstep(.14,.64,stain+.65*(grain-.5));
float cavity = saturate(.11+.60*seam+.42*(.60-band)+.29*(.58-grain));
return float4(band*.61+grain*.39,stain,moss,cavity);
""", 4, Position=position)
schist_base = shader(-690,-380,'Graphite, iron oxide and moss', """
float3 mineral = lerp(float3(.079,.087,.096),float3(.244,.196,.143),Layer.y);
mineral = lerp(mineral, float3(.074,.089,.031), Layer.z);
return mineral * (.31+1.36*Layer.x) * (1.-.78*Layer.w);
""", 3, Layer=layers)
output(shader(-710,-45,'Cavity occlusion', 'return 1.-.93*Layer.w;',1,Layer=layers), 'AMBIENT_OCCLUSION')
schist_rough = shader(-710,190,'Dry stone and damp seams', 'return .75+.16*Layer.x-.13*Layer.z;',1,Layer=layers)
schist_spec = node('Constant',-710,370,r=.23)
schist_norm = shader(-680,560,'Chipped laminae', """
float relief = 7.8*Layer.x-11.*Layer.w;
float3 a = ddx(Position);
float3 b = ddy(Position);
float3 n = normalize(cross(a,b));
float3 slope = (cross(b,n)*ddx(relief)+cross(n,a)*ddy(relief))/max(.05,length(cross(a,b)));
return normalize(float3(-clamp(mul(Parameters.TangentToWorld,slope).xy,-1.2,1.2),1.));
""", 3, Layer=layers, Position=position)
apply_trackside_wetness(mat, weather_mpc, schist_base, schist_rough, dry_spec=schist_spec, dry_norm=schist_norm,
                        albedo_dark=0.50, sat_boost=1.08, wet_min_rough=0.34, wet_rough_scale=0.48,
                        wet_spec=0.52, vertical_drips=True, drip_min_rough=0.20, drip_max_rough=0.30, far_min_rough=0.44)
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()

for name, scale_u, scale_v, roughness, metallic, code in [
    ('M_Formwork', .21, .019, .78, 0., """
float2 seam = abs(frac(UV/float2(3.,1.2)+.5)-.5);
float joint = 1.-smoothstep(.001,.009,min(seam.x,seam.y));
float2 tie = frac(UV/float2(1.5,.6)+.25)-.5;
float hole = 1.-smoothstep(.013,.023,length(tie*float2(1.5,.6)));
float stain = smoothstep(.54,.89,Vein+.11*(Grain-.5));
float3 c = Tint * (1.+.26*(Grain-.5)+.18*(Pits-.5)-.19*stain-.27*joint-.48*hole);
return min(c, float3(0.58, 0.58, 0.58));
"""),
    ('M_Bark', 1.6, .09, .93, 0., """
return Tint * (.65+.75*Vein+.52*(Grain-.5)+.31*(Pits-.5));
""")
]:
    mat = material(name)
    uv = node('TextureCoordinate', -1830, -400)
    vein = grain(uv, 0, scale_u, scale_v)
    grit = grain(uv, 370, .84, 1.14)
    pits = grain(uv, 765, 2.45, 2.45)
    dry_b = shader(-410, -340, name[2:], code, 3, UV=uv, Tint=node('VertexColor', -820, -360),
                   Vein=vein, Grain=grit, Pits=pits)
    dry_r = shader(-410, 0, 'Surface finish', """
return clamp(Base + (Grain-.5)*.19 + (Vein-.5)*.13, .16, .98);
""", 1, Base=node('Constant', -820, -530, r=roughness), Grain=grit, Vein=vein)
    dry_s = node('Constant', -410, 140, r=0.50)
    output(node('Constant', -340, 270, r=metallic), 'METALLIC')
    dry_n = shader(-410, 450, 'Surface relief', """
return normalize(float3((float2(Grain, Pits) - .5 + float2(.17,.76)*(Vein-.5)) * Strength, 1.));
""", 3, Grain=grit, Pits=pits, Vein=vein,
                   Strength=node('Constant', -780, 1030, r={'M_Bark': .91, 'M_Formwork': .35}[name]))
    if name == 'M_Formwork':
        apply_trackside_wetness(mat, weather_mpc, dry_b, dry_r, dry_spec=dry_s, dry_norm=dry_n,
                                albedo_dark=0.52, sat_boost=1.06, wet_min_rough=0.34, wet_rough_scale=0.48,
                                wet_spec=0.56, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28, far_min_rough=0.40)
    else:
        apply_trackside_wetness(mat, weather_mpc, dry_b, dry_r, dry_spec=dry_s, dry_norm=dry_n,
                                albedo_dark=0.56, sat_boost=1.06, wet_min_rough=0.42, wet_rough_scale=0.50,
                                wet_spec=0.34, vertical_drips=True, drip_min_rough=0.38, drip_max_rough=0.46, far_min_rough=0.64)
    save()

# ==============================================================================
# M_Armco — Wave 2A Anti-Cartoon Galvanized Steel Guardrail with Racing-Height
#   Tyre Wall-Rub Scuffs, Damp Base Splash & Mid-Distance Normal Persistence
# ==============================================================================
mat = material('M_Armco')
uv_a = node('TextureCoordinate', -1900, -420)
wpos_a = node('WorldPosition', -1900, -180)
vnorm_a = node('VertexNormalWS', -1900, 40)
tint_a = node('VertexColor', -1200, -520)

uv_a_bi = shader(-1520, -160, 'Armco biplanar UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / 1.45;
""", 2, Pos=wpos_a, N=vnorm_a)
uv_a_scuff = shader(-1520, 40, 'Armco scuff UV', """
return float2(UV.x * 0.045 + (Pos.x + Pos.y) * 0.00018, saturate(UV.y));
""", 2, UV=uv_a, Pos=wpos_a)
uv_a_grime = shader(-1520, 220, 'Armco grime UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z);
return uv / 6.5;
""", 2, Pos=wpos_a, N=vnorm_a)

a_steel_n = tex_sample(t_steel_norm, uv_a_bi, -1160, -220, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
a_steel_orm = tex_sample(t_steel_orm, uv_a_bi, -1160, -40, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
a_scuff = tex_sample(t_scuff, uv_a_scuff, -1160, 140, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
a_grime = tex_sample(t_grime, uv_a_grime, -1160, 320, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

armco_dry_b = shader(-420, -280, 'Weathered galvanized Armco with tyre rubs & base splash', """
float3 col = min(Tint, float3(0.58, 0.58, 0.58));
float zinc = lerp(0.84, 1.12, ORM.r) * lerp(0.88, 1.10, Grime.b);
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hNorm = saturate(UV.y);
// Damp splash darkening at base (0..38% height)
float splash = (1.0 - smoothstep(0.05, 0.44, hNorm)) * isVert * (0.45 + 0.55 * Grime.g);
// Racing-height tyre wall-rub scuffs (24..82% height -> ~30..95 cm)
float scuffBand = smoothstep(0.16, 0.30, hNorm) * (1.0 - smoothstep(0.72, 0.90, hNorm)) * isVert;
float scuffAmt = saturate(Scuff.r * scuffBand * 0.82);
col *= zinc;
col *= (1.0 - 0.30 * splash - 0.16 * Grime.r * isVert);
col = lerp(col, float3(0.022, 0.022, 0.025), scuffAmt * 0.78);
return max(col, 0.0);
""", 3, Tint=tint_a, UV=uv_a, N=vnorm_a, ORM=(a_steel_orm, 'RGB'), Scuff=(a_scuff, 'RGB'), Grime=(a_grime, 'RGB'))

armco_dry_r = shader(-420, -20, 'Weathered Armco roughness', """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float scuffAmt = saturate(Scuff.r * isVert * 0.82);
float r = clamp(0.42 + (ORM.g - 0.42) * 0.65 + (Grime.b - 0.5) * 0.16 + Grime.r * 0.14, 0.24, 0.88);
return lerp(r, 0.84, scuffAmt * 0.70);
""", 1, N=vnorm_a, ORM=(a_steel_orm, 'RGB'), Scuff=(a_scuff, 'RGB'), Grime=(a_grime, 'RGB'))

output(shader(-420, 160, 'Weathered Armco metallic (rubber scuffs suppress metal)', """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float scuffAmt = saturate(Scuff.r * isVert * 0.82);
return lerp(0.70, 0.06, scuffAmt);
""", 1, N=vnorm_a, Scuff=(a_scuff, 'RGB')), 'METALLIC')

armco_dry_s = node('Constant', -420, 260, r=0.50)
armco_dry_n = shader(-420, 340, 'Weathered Armco normal (alive past 15 m)', """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.60, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.35, fw);
float s = 0.72 * nearFade + 0.36 * midFade;
return normalize(float3(DetN.xy * s, 1.0));
""", 3, Pos=wpos_a, DetN=(a_steel_n, 'RGB'))
apply_trackside_wetness(mat, weather_mpc, armco_dry_b, armco_dry_r, dry_spec=armco_dry_s, dry_norm=armco_dry_n,
                        albedo_dark=0.76, sat_boost=1.05, wet_min_rough=0.18, wet_rough_scale=0.48,
                        wet_spec=0.62, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.34)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()


# ==============================================================================
# M_TrackArchWeathered — Wave 2A Unified Anti-Cartoon Architectural & Barrier
#   Weathering PBR Master Material (replaces ALL make_solid_mat & M_InfieldArch
#   bindings across Silverstone Infield/Furniture, Spa & Suzuka!)
#   Features:
#     - Calibrated FIA daylight albedo cap (white <= 0.60 linear -> zero porcelain clipping!)
#     - World-space dominant-axis biplanar 2K DetailNormal + DetailORM (Concrete / Corrugated /
#       GalvanizedSteel / RubberTread bound per MaterialInstanceConstant)
#     - Dual-scale normal fade (mid-scale seams & formwork survive past 15 m out to ~130 m!)
#     - Vertical rain-streak grime under rooflines (T_PBR_GrimeRainStreaks.R)
#     - Elevation-invariant object-local base splash & contact AO (0..90 cm above BaseHeightZCm)
#     - Optional racing-height (30..95 cm) tyre wall-rub scuffs (TyreScuffStrength)
#     - Subtle PerInstanceRandom tonal weathering breakup
# ==============================================================================
mat = material('M_TrackArchWeathered')
mat.set_editor_property('two_sided', False)
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_OPAQUE)

wpos_w = node('WorldPosition', -2160, 80)
vnorm_w = node('VertexNormalWS', -2160, 280)
lpos_w = node(
    'TransformPosition', -1900, 480,
    transform_source_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_WORLD,
    transform_type=u.MaterialPositionTransformSource.TRANSFORMPOSSOURCE_LOCAL,
)
assert edit.connect_material_expressions(wpos_w, '', lpos_w, '')
irand_w = node('PerInstanceRandom', -1900, -480)

p_col = node('VectorParameter', -1320, -640, parameter_name='BaseColor',
             default_value=u.LinearColor(0.48, 0.49, 0.48, 1.0))
p_emis = node('VectorParameter', -720, 740, parameter_name='Emissive',
              default_value=u.LinearColor(0.0, 0.0, 0.0, 1.0))
p_rough = node('ScalarParameter', -1320, -420, parameter_name='Roughness', default_value=0.74)
p_metal = node('ScalarParameter', -720, 440, parameter_name='Metallic', default_value=0.0)
p_spec = node('ScalarParameter', -720, 560, parameter_name='Specular', default_value=0.40)
p_tile = node('ScalarParameter', -1900, 660, parameter_name='DetailTileM', default_value=2.80)
p_nstr = node('ScalarParameter', -720, 280, parameter_name='NormalStrength', default_value=0.88)
p_rbase = node('ScalarParameter', -1320, -300, parameter_name='DetailRoughBase', default_value=0.80)
p_rain = node('ScalarParameter', -1320, -180, parameter_name='RainGrimeStrength', default_value=0.38)
p_splash = node('ScalarParameter', -1320, -60, parameter_name='BaseSplashStrength', default_value=0.36)
p_scuff_s = node('ScalarParameter', -1320, 60, parameter_name='TyreScuffStrength', default_value=0.0)
p_basez = node('ScalarParameter', -1320, 180, parameter_name='BaseHeightZCm', default_value=0.0)
p_cap = node('ScalarParameter', -1320, -520, parameter_name='AlbedoCap', default_value=0.60)

uv_w_bi = shader(-1620, 120, 'Arch biplanar 2K detail UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM, 0.25);
""", 2, Pos=wpos_w, N=vnorm_w, TileM=p_tile)

uv_w_mid = shader(-1620, 280, 'Arch mid-scale rotated detail UV (alive past 15m)', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float2 uv = (an.z >= an.x && an.z >= an.y) ? p.xy : ((an.y >= an.x) ? float2(p.x, p.z) : float2(p.y, p.z));
return uv / max(TileM * 2.65, 0.80);
""", 2, Pos=wpos_w, N=vnorm_w, TileM=p_tile)

uv_w_grime = shader(-1620, 440, 'Arch rain-streak & splash UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
return float2(horiz / 8.5, p.z / 7.5);
""", 2, Pos=wpos_w, N=vnorm_w)

uv_w_scuff = shader(-1620, 600, 'Arch racing-height tyre scuff UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float hNorm = saturate((LP.z - BaseZ) / 120.0);
return float2(horiz / 11.0, hNorm);
""", 2, Pos=wpos_w, N=vnorm_w, LP=lpos_w, BaseZ=p_basez)

w_det_n = node('TextureSampleParameter2D', -1120, 240, texture=t_conc_norm,
               parameter_name='DetailNormal', sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
               sampler_source=WRAP_SHARED)
assert edit.connect_material_expressions(uv_w_bi, '', w_det_n, 'UVs')

w_det_n_mid = node('TextureSampleParameter2D', -1120, 420, texture=t_conc_norm,
                   parameter_name='DetailNormalMid', sampler_type=u.MaterialSamplerType.SAMPLERTYPE_NORMAL,
                   sampler_source=WRAP_SHARED)
assert edit.connect_material_expressions(uv_w_mid, '', w_det_n_mid, 'UVs')

w_det_orm = node('TextureSampleParameter2D', -1120, 600, texture=t_conc_orm,
                 parameter_name='DetailORM', sampler_type=u.MaterialSamplerType.SAMPLERTYPE_MASKS,
                 sampler_source=WRAP_SHARED)
assert edit.connect_material_expressions(uv_w_bi, '', w_det_orm, 'UVs')

w_grime = tex_sample(t_grime, uv_w_grime, -1120, 780, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
w_scuff = tex_sample(t_scuff, uv_w_scuff, -1120, 960, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

w_masks = shader(-720, -180, 'Compute weathering masks (splash, rain streaks, tyre scuffs)', """
float isVert = 1.0 - smoothstep(0.55, 0.85, abs(N.z));
float hAboveBaseCm = LP.z - BaseZ;
// Damp splash & ground-contact AO in 0..105 cm band above object base (elevation-invariant!)
float splashBand = (1.0 - smoothstep(-8.0, 105.0, hAboveBaseCm)) * smoothstep(-320.0, -25.0, hAboveBaseCm);
float splash = saturate(splashBand * (0.62 + 0.55 * Grime.g) * max(SplashStr, 0.34));
// Vertical rain-streak grime stronger on vertical faces & upper ledges
float rain = saturate(Grime.r * isVert * (0.52 + 0.55 * smoothstep(65.0, 340.0, hAboveBaseCm)) * max(RainStr, 0.28));
// Racing-height (30..95 cm) tyre wall-rub scuffs when TyreScuffStrength > 0
float scuffBand = smoothstep(18.0, 34.0, hAboveBaseCm) * (1.0 - smoothstep(85.0, 108.0, hAboveBaseCm)) * isVert;
float scuff = saturate(Scuff.r * scuffBand * ScuffStr);
// Roof / top-surface subtle dust & weather mottling
float topDust = smoothstep(0.65, 0.92, N.z) * (0.12 + 0.16 * Grime.b) * RainStr;
return float4(splash, rain, scuff, topDust);
""", 4, N=vnorm_w, LP=lpos_w, BaseZ=p_basez, Grime=(w_grime, 'RGB'), Scuff=(w_scuff, 'RGB'),
                 SplashStr=p_splash, RainStr=p_rain, ScuffStr=p_scuff_s)

arch_dry_b = shader(-340, -340, 'Weathered architectural albedo (calibrated <= 0.60 linear)', """
// Soft-knee FIA daylight albedo calibration prevents porcelain-white clipping on white/cream walls
float cap = max(Cap, 0.15);
float3 col = Col;
float maxC = max(col.r, max(col.g, col.b));
if (maxC > cap)
{
    col *= (cap / maxC);
}
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.35, 2.20, fw);
// Micro-cavity AO + subtle concrete/cladding lift variation + PerInstanceRandom breakup
float microAO = lerp(1.0, lerp(0.68, 1.12, ORM.r), detailVis * 0.92);
float macroTone = (0.90 + 0.20 * (Grime.b - 0.5)) * (0.94 + 0.12 * (Rand - 0.5));
col *= microAO * macroTone;
// Damp splash & ground-contact darkening (0..105 cm)
float3 splashCol = col * float3(0.48, 0.46, 0.43);
col = lerp(col, splashCol, Masks.x);
// Vertical rain-streak grime darkening
float3 grimeCol = col * float3(0.50, 0.50, 0.47);
col = lerp(col, grimeCol, Masks.y * 0.78);
// Subtle roof weathering
col = lerp(col, col * 0.78 + float3(0.035, 0.033, 0.029), Masks.w * 0.55);
// Racing-height dark rubber tyre wall-rub scuffs
col = lerp(col, float3(0.020, 0.020, 0.023), Masks.z * 0.82);
return max(col, 0.0);
""", 3, Col=p_col, Cap=p_cap, Pos=wpos_w, ORM=(w_det_orm, 'RGB'), Grime=(w_grime, 'RGB'),
                    Rand=irand_w, Masks=w_masks)

arch_dry_r = shader(-340, -40, 'Weathered architectural roughness', """
float fw = length(fwidth(Pos.xyz) * 0.01);
float detailVis = 1.0 - smoothstep(0.25, 1.80, fw);
float r = BaseR + (ORM.g - RBase) * 0.55 * detailVis + (Grime.b - 0.5) * 0.16;
// Damp splash slightly lowers roughness; rain-grime & tyre scuffs raise matte drag
r = lerp(r, max(0.48, r - 0.10), Masks.x * 0.45);
r += Masks.y * 0.12 + Masks.w * 0.10;
r = lerp(r, 0.86, Masks.z * 0.75);
return clamp(r, 0.14, 0.98);
""", 1, Pos=wpos_w, BaseR=p_rough, RBase=p_rbase, ORM=(w_det_orm, 'RGB'), Grime=(w_grime, 'RGB'),
                    Masks=w_masks)

arch_dry_m = shader(-340, 140, 'Weathered architectural metallic', """
float dampReduce = 1.0 - saturate(Masks.x * 0.55 + Masks.y * 0.45 + Masks.z * 0.85);
return saturate(M * dampReduce);
""", 1, M=p_metal, Masks=w_masks)
output(arch_dry_m, 'METALLIC')
output(p_emis, 'EMISSIVE_COLOR')

arch_dry_n = shader(-340, 320, 'Dual-scale architectural normal (alive past 15 m!)', """
float fw = length(fwidth(Pos.xyz) * 0.01);
float nearFade = 1.0 - smoothstep(0.08, 0.65, fw);
float midFade  = 1.0 - smoothstep(0.45, 2.45, fw);
float2 n = DetN.xy * (Str * 0.92 * nearFade) + DetNMid.xy * (Str * 0.56 * midFade);
return normalize(float3(n, 1.0));
""", 3, Pos=wpos_w, DetN=(w_det_n, 'RGB'), DetNMid=(w_det_n_mid, 'RGB'), Str=p_nstr)
apply_trackside_wetness(mat, weather_mpc, arch_dry_b, arch_dry_r, dry_spec=p_spec, dry_norm=arch_dry_n,
                        albedo_dark=0.52, sat_boost=1.06, wet_min_rough=0.34, wet_rough_scale=0.48,
                        wet_spec=0.58, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.28,
                        far_min_rough=0.40, dynamic_arch_classify=True, dry_metallic=arch_dry_m)

edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()


# ==============================================================================
# M_TrackGlassParallax — Wave 2A Realistic Architectural Motorsport Glazing
#   - World-space tempered glass mullion & pane grid (1.8 m x 2.8 m)
#   - Per-pane slight normal warp + roughness jitter (breaks flat CG mirror!)
#   - Analytical faux-interior room parallax (ceiling light bands, floor slabs, warm blinds)
#   - ClearCoat crisp sky reflection + subtle upper grime rain-streaks
# ==============================================================================
mat = material('M_TrackGlassParallax')
mat.set_editor_property('two_sided', False)
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_OPAQUE)
mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_CLEAR_COAT)

wpos_g = node('WorldPosition', -1960, 0)
vnorm_g = node('VertexNormalWS', -1960, 200)
cam_g = node('CameraVectorWS', -1960, 400)
g_tint = node('VectorParameter', -1420, -340, parameter_name='GlassTint',
              default_value=u.LinearColor(0.022, 0.038, 0.052, 1.0))
g_int_col = node('VectorParameter', -1420, -140, parameter_name='InteriorColor',
                 default_value=u.LinearColor(0.11, 0.10, 0.085, 1.0))
g_lit = node('ScalarParameter', -1420, 60, parameter_name='InteriorLightScale', default_value=0.22)
g_rough = node('ScalarParameter', -1420, 180, parameter_name='Roughness', default_value=0.07)

uv_g_grime = shader(-1520, 320, 'Glass rain grime UV', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float h = (an.y >= an.x) ? p.x : p.y;
return float2(h / 7.5, p.z / 6.5);
""", 2, Pos=wpos_g, N=vnorm_g)
g_grime = tex_sample(t_grime, uv_g_grime, -1160, 320, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

glass_eval = shader(-660, -180, 'Tempered glass panes + faux-interior parallax depth', """
float3 p = Pos * 0.01;
float3 an = abs(N);
// Horizontal & vertical facade coords in metres
float horiz = (an.y >= an.x) ? p.x : p.y;
float vert = p.z;
float2 paneCoord = float2(horiz / 1.85, vert / 2.85);
float2 paneId = floor(paneCoord);
float2 paneUV = frac(paneCoord);
float paneHash = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
float paneHash2 = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453);

// Subtle dark recessed aluminum mullion frame around each pane
float2 edgeD = min(paneUV, 1.0 - paneUV);
float fw = length(fwidth(paneCoord));
float frameVis = 1.0 - smoothstep(0.18, 0.72, fw);
float mullion = (1.0 - smoothstep(0.018, 0.036, min(edgeD.x, edgeD.y))) * frameVis;

// Analytical faux-interior parallax projection (virtual 3.0 m deep VIP suite / control room)
float3 viewDir = normalize(CamVec);
float NdotV = saturate(dot(normalize(N), viewDir));
float invNdotV = 1.0 / max(NdotV, 0.25);
float2 parallaxShift = float2((an.y >= an.x) ? -viewDir.x : -viewDir.y, -viewDir.z) * invNdotV * 0.35;
float2 roomUV = frac(paneCoord + parallaxShift);

// Interior structural ceiling/floor slabs + subtle venetian blinds + backlit ceiling strip
float floorSlab = smoothstep(0.06, 0.14, roomUV.y) * (1.0 - smoothstep(0.86, 0.94, roomUV.y));
float blindDrop = step(0.58 + 0.28 * paneHash, roomUV.y);
float ceilingLight = smoothstep(0.76, 0.84, roomUV.y) * smoothstep(0.18, 0.32, roomUV.x)
                   * (1.0 - smoothstep(0.68, 0.82, roomUV.x)) * step(0.32, paneHash2);

// Fresnel keeps grazing angles dark/reflective while straight-on views reveal subtle interior depth
float fresnel = pow(1.0 - NdotV, 3.2);
float3 intShade = IntCol * (0.45 + 0.55 * floorSlab) * (1.0 - 0.45 * blindDrop) * (0.65 + 0.70 * paneHash);
float3 glassBase = lerp(Tint + intShade * (1.0 - fresnel) * 0.48, Tint * 0.75, fresnel);
glassBase = lerp(glassBase, float3(0.025, 0.027, 0.032), mullion);
// Subtle rain-grime dust on upper panes
glassBase = lerp(glassBase, glassBase + float3(0.022, 0.021, 0.019), Grime.r * 0.28 * (1.0 - mullion));
float emissiveLit = ceilingLight * (1.0 - fresnel) * (1.0 - mullion) * LitScale;
return float4(max(glassBase, 0.0), emissiveLit);
""", 4, Pos=wpos_g, N=vnorm_g, CamVec=cam_g, Tint=g_tint, IntCol=g_int_col, LitScale=g_lit, Grime=(g_grime, 'RGB'))

output(shader(-260, -240, 'Glass BaseColor', 'return G.rgb;', 3, G=glass_eval), 'BASE_COLOR')
output(shader(-260, -80, 'Glass Interior Emissive', 'return float3(1.0, 0.92, 0.78) * G.a;', 3, G=glass_eval), 'EMISSIVE_COLOR')
output(shader(-260, 80, 'Per-pane tempered glass roughness', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / 1.85, p.z / 2.85));
float h = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453);
return clamp(BaseR + (h - 0.5) * 0.045 + Grime.r * 0.14, 0.04, 0.36);
""", 1, Pos=wpos_g, N=vnorm_g, BaseR=g_rough, Grime=(g_grime, 'RGB')), 'ROUGHNESS')
output(node('Constant', -260, 220, r=0.14), 'METALLIC')
output(node('Constant', -260, 320, r=0.86), 'SPECULAR')
output(node('Constant', -260, 420, r=0.92), 'CUSTOM_DATA0')
output(node('Constant', -260, 520, r=0.04), 'CUSTOM_DATA1')
output(shader(-260, 620, 'Subtle per-pane tempered glass normal warp', """
float3 p = Pos * 0.01;
float3 an = abs(N);
float horiz = (an.y >= an.x) ? p.x : p.y;
float2 paneId = floor(float2(horiz / 1.85, p.z / 2.85));
float hx = frac(sin(dot(paneId, float2(127.1, 311.7))) * 43758.5453) - 0.5;
float hy = frac(sin(dot(paneId, float2(269.5, 183.3))) * 43758.5453) - 0.5;
return normalize(float3(hx * 0.028, hy * 0.028, 1.0));
""", 3, Pos=wpos_g, N=vnorm_g), 'NORMAL')
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()


# ==============================================================================
# M_SponsorBoard — Wave 2A FIA Trackside Armco Sponsor Board Material
#   Samples T_PBR_SponsorBoardAtlas (6 strips) with weathered vinyl roughness
#   (0.50..0.66), subtle galvanized backing, and road-dust base splash!
# ==============================================================================
mat = material('M_SponsorBoard')
mat.set_editor_property('two_sided', False)
uv_sb = node('TextureCoordinate', -1320, -180)
wpos_sb = node('WorldPosition', -1320, 80)
irand_sb = node('PerInstanceRandom', -1320, 260)

sb_atlas = tex_sample(t_sponsor, uv_sb, -880, -220, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
uv_sb_grime = shader(-980, 120, 'Sponsor grime UV', 'return float2(Pos.x + Pos.y, Pos.z) * 0.0014;', 2, Pos=wpos_sb)
sb_grime = tex_sample(t_grime, uv_sb_grime, -680, 120, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

sb_dry_b = shader(-300, -220, 'Weathered FIA vinyl sponsor board albedo', """
float3 col = min(Tex, float3(0.58, 0.58, 0.58));
float weather = (0.94 + 0.12 * (Grime.b - 0.5)) * (0.96 + 0.08 * (Rand - 0.5));
col *= weather * (1.0 - 0.14 * Grime.r);
return max(col, 0.0);
""", 3, Tex=(sb_atlas, 'RGB'), Grime=(sb_grime, 'RGB'), Rand=irand_sb)
sb_dry_r = shader(-300, 40, 'Weathered vinyl roughness', """
return clamp(0.56 + (Grime.b - 0.5) * 0.14 + Grime.r * 0.12, 0.44, 0.78);
""", 1, Grime=(sb_grime, 'RGB'))
output(node('Constant', -300, 180, r=0.04), 'METALLIC')
sb_dry_s = node('Constant', -300, 280, r=0.42)
apply_trackside_wetness(mat, weather_mpc, sb_dry_b, sb_dry_r, dry_spec=sb_dry_s,
                        albedo_dark=0.74, sat_boost=1.10, wet_min_rough=0.20, wet_rough_scale=0.38,
                        wet_spec=0.60, vertical_drips=True, drip_min_rough=0.18, drip_max_rough=0.26, far_min_rough=0.36)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat, u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()

mat = material('M_Grove')
mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
atlas = node('TextureSample', -1080, -200, texture=assets.load_asset('/Game/Track/T_Grove'))
tint = node('VertexColor', -1020, -480)
grove_dry_b = shader(-490, -350, 'Needles, leaves and shaded inner branches', """
float3 leaf = Tex * Tint * float3(.88, .98, .86);
float heightShade = dot(Tint, float3(.45, .35, .05));
return leaf * lerp(.84, 1.08, saturate(heightShade * 1.15));
""", 3, Tex=(atlas, 'RGB'), Tint=tint)
assert edit.connect_material_property(atlas, 'A', u.MaterialProperty.MP_OPACITY_MASK)
grove_dry_r = shader(-370, 140, 'Waxy leaf roughness', """
float lum = dot(Tex, float3(.3, .59, .11));
return clamp(.78 - .16 * lum, .58, .9);
""", 1, Tex=(atlas, 'RGB'))
grove_dry_s = node('Constant', -370, 270, r=.30)
apply_trackside_wetness(mat, weather_mpc, grove_dry_b, grove_dry_r, dry_spec=grove_dry_s,
                        albedo_dark=0.72, sat_boost=1.15, wet_min_rough=0.46, wet_rough_scale=0.60,
                        wet_spec=0.24, grazing_sheen=0.035, vertical_drips=False,
                        far_min_rough=0.70, far_start_cm=3000.0, far_end_cm=6500.0)
output(shader(-490, 440, 'Backlit canopy transmission', """
return (Tex * .72 + float3(.006, .010, .004)) * Tint * float3(.52, .78, .30);
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'SUBSURFACE_COLOR')
output(shader(-490, 620, 'Trace canopy bounce fill', """
return (Tex * .035 + float3(.001, .0015, .0008)) * Tint;
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'EMISSIVE_COLOR')
save(True)


# ==============================================================================
# M_InfieldPaving — P0.1 + P0.3 Upgrade:
#   - 2K T_PBR_AsphaltRunoff dual-scale aggregate + T_PBR_SoilVerge + GroundMask
#     inward grass-edge Height-Lerp so infield paddock slabs blend naturally into grass.
# ==============================================================================
mat = material('M_InfieldPaving')
wpos = node('WorldPosition', -2100, -160)
tint = node('VertexColor', -900, -420)
gm4 = sample_ground_mask(wpos, -1660, 420)

uv_p1 = shader(-1680, -280, '2K Paving micro UV', 'return Pos.xy * 0.01 / 1.85;', 2, Pos=wpos)
uv_p2 = shader(-1680, -120, '2K Paving oblique macro UV', """
float2 m = Pos.xy * 0.01;
return float2(0.85 * m.x - 0.52 * m.y, 0.52 * m.x + 0.85 * m.y) / 6.2;
""", 2, Pos=wpos)
uv_psoil = shader(-1680, 60, '2K Paving edge soil UV', 'return Pos.xy * 0.01 / 2.2;', 2, Pos=wpos)

p_base1 = tex_sample(t_runoff_base, uv_p1, -1340, -340, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_norm1 = tex_sample(t_runoff_norm, uv_p1, -1340, -180, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
p_orm1 = tex_sample(t_runoff_orm, uv_p1, -1340, -20, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
p_base2 = tex_sample(t_runoff_base, uv_p2, -1340, 140, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_soil = tex_sample(t_soil_base, uv_psoil, -1340, 300, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
p_soil_orm = tex_sample(t_soil_orm, uv_psoil, -1340, 460, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

paving_dry_base = shader(-420, -280, '2K PBR weathered paddock tarmac, concrete expansion joints & edge blend', """
float3 mixBase = lerp(Base1, Base2, 0.35);
float3 grainFac = clamp(mixBase / 0.088, 0.65, 1.42) * lerp(0.86, 1.08, ORM.r);
float luma = dot(Tint, float3(0.3, 0.59, 0.11));
float isPaint = smoothstep(0.45, 0.72, luma);
float isConcrete = smoothstep(0.115, 0.165, luma) * (1.0 - isPaint);

// Crisp 4.5 m x 4.5 m heritage concrete expansion joints + micro-spalling on concrete aprons/runways
float2 m = Pos.xy * 0.01;
float2 jGrid = abs(frac(m / 4.5) - 0.5) * 4.5;
float jDist = min(jGrid.x, jGrid.y);
float jAA = max(0.012, length(fwidth(m)) * 1.4);
float expJoint = (1.0 - smoothstep(0.012, 0.032 + jAA, jDist)) * (1.0 - smoothstep(0.08, 0.45, length(fwidth(m)))) * isConcrete;

// Subtle dark asphalt repair patches on paddock tarmac (world-aligned non-repeating hash cells)
float2 pCell = floor(m / 11.0);
float ph = frac(sin(dot(pCell, float2(127.1, 311.7))) * 43758.5453);
float2 pFrac = frac(m / 11.0);
float patchBox = step(0.76, ph) * smoothstep(0.10, 0.16, pFrac.x) * (1.0 - smoothstep(0.78, 0.86, pFrac.x))
                                * smoothstep(0.14, 0.22, pFrac.y) * (1.0 - smoothstep(0.72, 0.80, pFrac.y));
float tarmacPatch = patchBox * (1.0 - isConcrete) * (1.0 - isPaint);

float3 col = Tint * lerp(grainFac, lerp(float3(1.,1.,1.), grainFac, 0.35), isPaint);
col *= (1.0 - 0.36 * expJoint);
col *= lerp(1.0, 0.78, tarmacPatch);

// Organic soil/verge feathering along outer paddock edges (gm.a = inward distance from grass, 32 m range)
float grassDistM = GM.a * 32.0;
float rim = (1.0 - smoothstep(0.05, 1.15, grassDistM)) * (1.0 - isPaint);
float soilMask = saturate((rim * 0.92 + (SoilORM.b - ORM.b) * 0.45 - 0.25) / 0.30) * smoothstep(0.02, 0.20, rim);
return lerp(col, SoilBase * 0.80, soilMask * 0.78);
""", 3, Pos=wpos, Tint=tint, Base1=(p_base1, 'RGB'), Base2=(p_base2, 'RGB'), ORM=(p_orm1, 'RGB'),
              SoilBase=(p_soil, 'RGB'), SoilORM=(p_soil_orm, 'RGB'), GM=gm4)

paving_dry_rough = shader(-420, 40, '2K PBR paddock asphalt roughness', """
return clamp(0.82 + (ORM.g - 0.76) * 0.48, 0.62, 0.96);
""", 1, ORM=(p_orm1, 'RGB'))

paving_dry_spec = node('Constant', -420, 220, r=0.34)

paving_dry_norm = shader(-420, 380, '2K PBR paddock surface normal', """
float distFade = 1.0 - smoothstep(0.06, 0.42, length(fwidth(Pos.xy) * 0.01));
return normalize(float3(Norm.xy * 0.72 * distFade, 1.0));
""", 3, Pos=wpos, Norm=(p_norm1, 'RGB'))
output_wet_global_pbr(paving_dry_base, paving_dry_spec, paving_dry_rough, paving_dry_norm, min_rough=0.22, albedo_dark=0.48, wet_spec=0.56, sat_boost=1.06, far_min_rough=0.34, far_start_cm=5500.0, far_end_cm=11000.0)
save()


# ==============================================================================
# M_TrackWeathering — P1.1 Batched Zero-Collision Surface Weathering & FIA Runoff Decals
#   Single translucent draw call driven by VertexColor(tint, alpha), UV0(local patch u,v),
#   and UV1.x = Type:
#     0 = Asymmetric heavy-braking lockup skidmarks (6 primary braking zones)
#     1 = Apex kerb diagonal black rubber tyre-scuff marks (18 corners)
#     2 = Gravel-trap exit dust & pebble drag trails onto tarmac edge
#     3 = Pit-lane box oil & carbon brake-dust staining
#     4 = Authentic FIA Silverstone anti-slip painted runoff chevrons (red-white / grey-white)
# ==============================================================================
mat = material('M_TrackWeathering')
mat.set_editor_property('blend_mode', u.BlendMode.BLEND_TRANSLUCENT)
mat.set_editor_property('two_sided', False)
uv0 = node('TextureCoordinate', -1680, -320, coordinate_index=0)
uv1 = node('TextureCoordinate', -1680, -140, coordinate_index=1)
vcol = node('VertexColor', -1680, -520)
vcol4 = node('AppendVector', -1380, -520)
assert edit.connect_material_expressions(vcol, '', vcol4, 'A')
assert edit.connect_material_expressions(vcol, 'A', vcol4, 'B')
wpos = node('WorldPosition', -1680, 120)

uv_w_asp = shader(-1380, 40, 'Weathering 2K asphalt ORM UV', 'return Pos.xy * 0.01 * 0.62;', 2, Pos=wpos)
uv_w_grv = shader(-1380, 220, 'Weathering 2K gravel ORM UV', 'return Pos.xy * 0.01 * 0.58;', 2, Pos=wpos)
w_asp_orm = tex_sample(t_asphalt_orm, uv_w_asp, -1060, 40, u.MaterialSamplerType.SAMPLERTYPE_MASKS)
w_grv_orm = tex_sample(t_gravel_orm, uv_w_grv, -1060, 220, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

# Compute float4(R, G, B, Opacity) once for all 5 weathering decal classes
weather_rgba = shader(-520, -240, 'P1.1 Skidmarks, kerb scuffs, gravel trails, pit oil & FIA chevrons', """
float u = UV0.x;
float v = UV0.y;
float kind = UV1.x;
float param = UV1.y; // extra per-patch variation / chevron count
float3 col = Tint.rgb;
float alpha = 0.0;

if (kind < 0.5)
{
    // Type 0: Asymmetric heavy-braking lockup skidmarks (dual front-wheel rubber streaks)
    float edgeFade = smoothstep(0.0, 0.18, u) * smoothstep(1.0, 0.72, u);
    float wobble = (AspORM.b - 0.5) * 0.055;
    // Left & right tyres slightly staggered in start/intensity (asymmetric inside-wheel lock)
    float t1 = 1.0 - smoothstep(0.055, 0.135, abs(v - (0.28 + wobble)));
    float t2 = (1.0 - smoothstep(0.050, 0.125, abs(v - (0.72 - wobble * 0.8)))) * (0.55 + 0.45 * smoothstep(0.12, 0.45, u));
    float striation = 0.68 + 0.32 * sin((v * 58.0 + AspORM.r * 3.0) * 3.14159);
    float micro = 0.62 + 0.58 * AspORM.b;
    alpha = saturate(max(t1, t2) * edgeFade * striation * micro) * Tint.a;
    col = float3(0.014, 0.014, 0.016);
}
else if (kind < 1.5)
{
    // Type 1: Apex kerb diagonal black rubber tyre-scuff marks
    float alongFade = smoothstep(0.0, 0.22, u) * smoothstep(1.0, 0.78, u);
    float acrossFade = smoothstep(0.04, 0.24, v) * smoothstep(0.98, 0.76, v);
    // Diagonal scrub bands sweeping across the kerb crown
    float diag = frac(u * max(param, 5.0) + v * 0.72 + (AspORM.b - 0.5) * 0.22);
    float band = (1.0 - smoothstep(0.08, 0.36, abs(diag - 0.5)));
    float scrub = smoothstep(0.28, 0.78, AspORM.r * 0.65 + AspORM.b * 0.55);
    alpha = saturate(alongFade * acrossFade * (0.35 + 0.65 * band) * scrub) * Tint.a;
    col = float3(0.018, 0.018, 0.020);
}
else if (kind < 2.5)
{
    // Type 2: Gravel-trap exit dust & pebble drag trails spilling onto tarmac edge
    float alongFade = smoothstep(0.0, 0.12, u) * smoothstep(1.0, 0.22, u);
    // Dense near track edge (v=0), tapering inward toward racing line (v=1)
    float edgeTaper = 1.0 - smoothstep(0.08, 0.92, v + (GrvORM.b - 0.5) * 0.32);
    float streak = 0.55 + 0.45 * smoothstep(0.25, 0.78, GrvORM.r + 0.35 * (AspORM.b - 0.5));
    float pebbles = smoothstep(0.68, 0.92, GrvORM.b) * (1.0 - smoothstep(0.0, 0.72, v));
    alpha = saturate(alongFade * edgeTaper * streak + pebbles * alongFade * 0.55) * Tint.a;
    col = lerp(float3(0.145, 0.132, 0.106), float3(0.185, 0.168, 0.138), pebbles);
}
else if (kind < 3.5)
{
    // Type 3: Pit-lane box oil & carbon brake-dust staining
    float2 q = (float2(u, v) - 0.5) * float2(2.0, 2.0);
    float r2 = dot(q, q);
    float blob = (1.0 - smoothstep(0.18, 0.92, r2 + (AspORM.b - 0.5) * 0.38));
    // Two tyre-stop carbon dust ovals + central engine oil drip
    float oil = 1.0 - smoothstep(0.04, 0.32, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
    alpha = saturate((blob * 0.65 + oil * 0.55) * (0.65 + 0.55 * AspORM.r)) * Tint.a;
    col = lerp(float3(0.024, 0.024, 0.026), float3(0.012, 0.013, 0.015), oil);
}
else
{
    // Type 4: Authentic FIA Silverstone anti-slip painted runoff chevrons (red-white / grey-white)
    float repeatN = max(param, 6.0);
    float chevronCoord = u * repeatN + abs(v - 0.5) * 1.45;
    float bar = abs(frac(chevronCoord) - 0.5);
    float aa = clamp(fwidth(chevronCoord) * 1.15, 0.008, 0.22);
    float stripe = 1.0 - smoothstep(0.23 - aa, 0.23 + aa, bar);
    // Clean anti-aliased border inset inside runoff chevron panel
    float frame = smoothstep(0.01, 0.04, u) * smoothstep(0.99, 0.96, u)
                * smoothstep(0.02, 0.06, v) * smoothstep(0.98, 0.94, v);
    // Realistic anti-slip paint aggregate wear-through from 2K asphalt ORM
    float paintWear = 0.80 + 0.26 * AspORM.b;
    // Alternate between Tint.rgb (FIA red or charcoal-grey) and crisp weathered FIA white
    float3 whiteCol = float3(0.66, 0.67, 0.64) * paintWear;
    col = lerp(whiteCol, Tint.rgb * paintWear, stripe);
    // Slight dark perimeter keyline
    alpha = frame * (0.76 + 0.14 * AspORM.r) * Tint.a;
}
return float4(max(col, 0.0), saturate(alpha));
""", 4, UV0=uv0, UV1=uv1, Tint=vcol4, AspORM=(w_asp_orm, 'RGB'), GrvORM=(w_grv_orm, 'RGB'))

wx_mpc_wet = node('CollectionParameter', -520, 260, collection=weather_mpc, parameter_name='GlobalWetness')
wx_mpc_show = node('CollectionParameter', -520, 380, collection=weather_mpc, parameter_name='ShowroomMask')
output(shader(-180, -240, 'Weathering RGB with wet darkening', """
float w = saturate(GlobalWet) * saturate(Showroom);
return RGBA.rgb * lerp(1.0, 0.62, w);
""", 3, RGBA=weather_rgba, GlobalWet=wx_mpc_wet, Showroom=wx_mpc_show), 'BASE_COLOR')
output(shader(-180, -40, 'Weathering Opacity with wet skidmark damping', """
float w = saturate(GlobalWet) * saturate(Showroom);
return RGBA.a * lerp(1.0, 0.58, w);
""", 1, RGBA=weather_rgba, GlobalWet=wx_mpc_wet, Showroom=wx_mpc_show), 'OPACITY')
output(shader(-180, 140, 'Option A per-type weathering roughness (glossy pit oil, skid, matte gravel dust)', """
float kind = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitR = lerp(0.68, 0.22, oil);
float r = (kind < 0.5) ? 0.52 : ((kind < 1.5) ? 0.60 : ((kind < 2.5) ? 0.92 : ((kind < 3.5) ? pitR : 0.70)));
return r;
""", 1, UV0=uv0, UV1=uv1), 'ROUGHNESS')
output(shader(-180, 300, 'Option A per-type weathering specular (pit oil 0.56, skid 0.44, chevron 0.40, dust 0.18)', """
float kind = UV1.x;
float2 q = (UV0 - 0.5) * 2.0;
float oil = 1.0 - smoothstep(0.04, 0.38, length(q * float2(1.4, 1.8) + float2(0.05, 0.0)));
float pitS = lerp(0.32, 0.56, oil);
float s = (kind < 0.5) ? 0.44 : ((kind < 1.5) ? 0.42 : ((kind < 2.5) ? 0.18 : ((kind < 3.5) ? pitS : 0.40)));
return s;
""", 1, UV0=uv0, UV1=uv1), 'SPECULAR')
save()
