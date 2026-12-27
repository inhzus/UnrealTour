"""Run with UnrealEditor-Cmd -run=pythonscript -script=<path to this file>."""
import struct
import zlib
from pathlib import Path
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
tools = u.AssetToolsHelpers.get_asset_tools()
folder = '/Game/Track'
pbr_folder = '/Game/Track/PBR'
noise = assets.load_asset('/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq')
assert noise

WRAP_SHARED = u.SamplerSourceMode.SSM_WRAP_WORLD_GROUP_SETTINGS
CLAMP_SHARED = u.SamplerSourceMode.SSM_CLAMP_WORLD_GROUP_SETTINGS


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


# ==============================================================================
# M_Circuit — P0.1 + P0.3 Upgrade:
#   - 2K T_PBR_AsphaltRace (1.82 m micro + oblique 5.88 m anti-tiling = 1125 px/m)
#   - 2K T_PBR_Astroturf (replaces sin(x*26)*sin(y*34) plastic grid = 1270 px/m)
#   - 2K T_PBR_ConcreteFormwork micro-normal & grain on painted 3D FIA kerbs
#   - Preserves 2ce4a55 charcoal EV calibration, Specular=0.50, 0.48-0.76 roughness,
#     rubber racing line, braking skids, marbles, drainage slots & sawtooth AO.
# ==============================================================================
mat = material('M_Circuit')
uv = node('TextureCoordinate', -2250, -250)
line = node('TextureCoordinate', -930, -330, coordinate_index=1)
paint = node('VertexColor', -910, -600)
patch = variation(uv)
aggregate = shader(-1710, -140, 'Displaced grain', """
return Road + float2(0.46, -0.34) * (Patch - 0.5);
""", 2, Road=uv, Patch=patch)

# 2K racing asphalt UV (1.82 m = 1125 px/m; oblique macro breakup via Patch + Macro)
uv_asp_micro = shader(-1460, -520, '2K Asphalt micro UV', 'return UV * 0.55;', 2, UV=aggregate)
uv_astro = shader(-1460, 120, '2K Astroturf UV', 'return UV * 0.62;', 2, UV=uv)
uv_kerb = shader(-1460, 560, '2K Kerb concrete UV', 'return UV * 0.85;', 2, UV=uv)

asp_base1 = tex_sample(t_asphalt_base, uv_asp_micro, -1140, -640, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
asp_norm1 = tex_sample(t_asphalt_norm, uv_asp_micro, -1140, -480, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)
asp_orm1 = tex_sample(t_asphalt_orm, uv_asp_micro, -1140, -320, u.MaterialSamplerType.SAMPLERTYPE_MASKS)

astro_base = tex_sample(t_astro_base, uv_astro, -1140, 80, u.MaterialSamplerType.SAMPLERTYPE_COLOR)
astro_norm = tex_sample(t_astro_norm, uv_astro, -1140, 240, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

kerb_norm = tex_sample(t_conc_norm, uv_kerb, -1140, 580, u.MaterialSamplerType.SAMPLERTYPE_NORMAL)

# Keep cheap 64x64 noise strictly for smooth low-frequency macro streaks & rubber breakup
streak = grain(uv, 940, .026, .76)
macro_coord = shader(-1440, 1180, 'Macro tarmac wear', """
return float2(0.14 * UV.x + 0.11 * UV.y, -0.09 * UV.x + 0.17 * UV.y);
""", 2, UV=aggregate)
macro = grain(macro_coord, 1180, 1.0, 1.0)

rubber = shader(-550, 60, 'Driven line, braking rubber and marbles', """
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
return saturate(polish + skid + kerbScrub + .38 * debris);
""", 1, Road=uv, Lane=line, Patch=patch, Streak=streak, AspH=(asp_orm1, 'B'), Macro=macro)

output(shader(-220, -420, '2K PBR aggregate, kerbs and woven astroturf', """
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
float chipNoise = AspORM.b + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear;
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
float3 roadOut = coat * grainCol * crown * (1.01 - rubberDark * Wear) * (1.0 - 0.28 * seam - 0.32 * transverse) * (1.0 - 0.68 * marbles);
// Replace coat cleanly on astroturf band while keeping outer dust & drainage channels intact
return lerp(roadOut, astroCol, isAstro * (1.0 - drain));
""", 3, Tint=paint, Road=uv, AspBase1=(asp_base1, 'RGB'),
              AspORM=(asp_orm1, 'RGB'), AstroBase=(astro_base, 'RGB'),
              Patch=patch, Streak=streak, Wear=rubber, Lane=line, Macro=macro), 'BASE_COLOR')

output(node('Constant', -260, 215, r=.50), 'SPECULAR')

output(shader(-220, 80, '2K PBR roughness: dry tyre polish, painted kerbs and astroturf', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.64, 8.72, edge) * (1.0 - smoothstep(9.44, 9.52, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float isPaint = smoothstep(7.28, 7.42, edge) * (1.0 - smoothstep(9.55, 9.70, edge));
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float aspR = lerp(0.64, 0.76, smoothstep(3.5, 7.2, edge)) + (AspORM.g - 0.66) * 0.48;
float kerbR = 0.58 - 0.09 * ribCrest + (Macro - 0.5) * 0.08;
float baseRough = lerp(aspR, kerbR, isKerb * 0.88 + isPaint * 0.12);
float polish = smoothstep(.05, .92, Wear) * lerp(.13, .06, isKerb);
float roadRough = clamp(baseRough - polish + (Macro - .5) * .06, .46, .92);
float astroRough = clamp(0.86 + (Macro - 0.5) * 0.08, 0.78, 0.96);
return lerp(roadRough, astroRough, isAstro);
""", 1, Tint=paint, Road=uv, AspORM=(asp_orm1, 'RGB'), Wear=rubber, Macro=macro), 'ROUGHNESS')

output(shader(-220, 410, '2K PBR asphalt, kerb concrete and astroturf normal', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.48, 7.56, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float distFade = 1.0 - smoothstep(0.05, 0.36, fwidth(Road.x));

float3 nAsp = float3(AspNorm.xy * 0.82 * distFade, 1.0);
// Crisp molded-concrete fine normal on painted FIA kerbs + subtle block joints & rib micro-bevel
float joint = frac(.5 * Road.x + .5) - .5;
float relief = sign(joint) * (1. - smoothstep(.003, .023, abs(joint))) * isKerb;
float ribPhase = frac(Road.x * 1.5);
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.08 - smoothstep(0.33, 0.95, ribPhase) * 0.035;
float lipEdge = (1.0 - smoothstep(0.0, 0.05, abs(edge - 7.54))) * 0.18 - (1.0 - smoothstep(0.0, 0.06, abs(edge - 8.48))) * 0.18;
float3 nKerb = float3(
    KerbNorm.x * 0.52 * distFade + (0.44 * relief + ribRamp) * distFade,
    KerbNorm.y * 0.52 * distFade + lipEdge * sign(Road.y) * distFade,
    1.0);
float3 nAstro = float3(AstroNorm.xy * 0.95 * distFade, 1.0);

float3 nOut = lerp(nAsp, nKerb, isKerb);
nOut = lerp(nOut, nAstro, isAstro);
return normalize(nOut);
""", 3, Tint=paint, Road=uv, AspNorm=(asp_norm1, 'RGB'), KerbNorm=(kerb_norm, 'RGB'),
              AstroNorm=(astro_norm, 'RGB')), 'NORMAL')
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

output(shader(-420, -280, 'Wave 1 3-octave parkland grass, Height-Lerp soil/gravel, grazing fuzz & Voronoi outfield', """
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
              SoilBase=(soil_base, 'RGB'), SoilORM=(soil_orm, 'RGB')), 'BASE_COLOR')

output(shader(-420, 120, 'Wave 1 dual-scale near+mid turf & soil normal (survives 15-120 m)', """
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
""", 3, UV=uv, W=verge_weights, GrassN1=(g1_norm, 'RGB'), GrassN2=(g2_norm, 'RGB'), SoilN=(soil_norm, 'RGB')), 'NORMAL')

output(shader(-420, 340, 'Wave 1 matte fibrous verge roughness with mower-stripe shift', """
float stripeRough = (W.z - 0.5) * -0.130 * (1.0 - W.x * 0.85);
float grassR = clamp(0.90 + (GrassORM.g - 0.90) * 0.65 + stripeRough, 0.84, 0.96);
float soilR  = clamp(0.89 + (SoilORM.g - 0.88) * 0.45, 0.82, 0.96);
float r = lerp(grassR, soilR, max(W.x, W.y));
return lerp(0.94, r, W.w);
""", 1, W=verge_weights, GrassORM=g1_orm4, SoilORM=(soil_orm, 'RGB')), 'ROUGHNESS')

output(shader(-420, 520, 'Wave 1 matte dielectric verge specular (kills plastic sheen)', """
float baseSpec = lerp(0.115, 0.128, max(W.x, W.y));
return lerp(0.11, baseSpec, W.w);
""", 1, W=verge_weights), 'SPECULAR')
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
output(shader(-690,-380,'Graphite, iron oxide and moss', """
float3 mineral = lerp(float3(.079,.087,.096),float3(.244,.196,.143),Layer.y);
mineral = lerp(mineral, float3(.074,.089,.031), Layer.z);
return mineral * (.31+1.36*Layer.x) * (1.-.78*Layer.w);
""", 3, Layer=layers), 'BASE_COLOR')
output(shader(-710,-45,'Cavity occlusion', 'return 1.-.93*Layer.w;',1,Layer=layers), 'AMBIENT_OCCLUSION')
output(shader(-710,190,'Dry stone and damp seams', 'return .75+.16*Layer.x-.13*Layer.z;',1,Layer=layers), 'ROUGHNESS')
output(node('Constant',-710,370,r=.23),'SPECULAR')
output(shader(-680,560,'Chipped laminae', """
float relief = 7.8*Layer.x-11.*Layer.w;
float3 a = ddx(Position);
float3 b = ddy(Position);
float3 n = normalize(cross(a,b));
float3 slope = (cross(b,n)*ddx(relief)+cross(n,a)*ddy(relief))/max(.05,length(cross(a,b)));
return normalize(float3(-clamp(mul(Parameters.TangentToWorld,slope).xy,-1.2,1.2),1.));
""", 3, Layer=layers, Position=position), 'NORMAL')
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()

for name, scale_u, scale_v, roughness, metallic, code in [
    ('M_Formwork', .21, .019, .76, 0., """
float2 seam = abs(frac(UV/float2(3.,1.2)+.5)-.5);
float joint = 1.-smoothstep(.001,.009,min(seam.x,seam.y));
float2 tie = frac(UV/float2(1.5,.6)+.25)-.5;
float hole = 1.-smoothstep(.013,.023,length(tie*float2(1.5,.6)));
float stain = smoothstep(.54,.89,Vein+.11*(Grain-.5));
return Tint * (1.+.26*(Grain-.5)+.18*(Pits-.5)-.19*stain-.27*joint-.48*hole);
"""),
    ('M_Armco', .016, 1.7, .37, .74, """
float zinc = .85 + .30*Grain + .17*(Pits-.5);
return Tint * zinc * (.83+.34*Vein);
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
    output(shader(-410, -340, name[2:], code, 3, UV=uv, Tint=node('VertexColor', -820, -360),
                  Vein=vein, Grain=grit, Pits=pits), 'BASE_COLOR')
    output(shader(-410, 0, 'Surface finish', """
return clamp(Base + (Grain-.5)*.19 + (Vein-.5)*.13, .16, .98);
""", 1, Base=node('Constant', -820, -530, r=roughness), Grain=grit, Vein=vein), 'ROUGHNESS')
    output(node('Constant', -340, 270, r=metallic), 'METALLIC')
    output(shader(-410, 450, 'Surface relief', """
return normalize(float3((float2(Grain, Pits) - .5 + float2(.17,.76)*(Vein-.5)) * Strength, 1.));
""", 3, Grain=grit, Pits=pits, Vein=vein,
                  Strength=node('Constant', -780, 1030, r={'M_Bark': .91,
                                                           'M_Armco': .15, 'M_Formwork': .35}[name])), 'NORMAL')
    save()

mat = material('M_Grove')
mat.set_editor_property('shading_model', u.MaterialShadingModel.MSM_TWO_SIDED_FOLIAGE)
atlas = node('TextureSample', -1080, -200, texture=assets.load_asset('/Game/Track/T_Grove'))
tint = node('VertexColor', -1020, -480)
output(shader(-490, -350, 'Needles, leaves and shaded inner branches', """
float3 leaf = Tex * Tint * float3(.88, .98, .86);
float heightShade = dot(Tint, float3(.45, .35, .05));
return leaf * lerp(.84, 1.08, saturate(heightShade * 1.15));
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'BASE_COLOR')
assert edit.connect_material_property(atlas, 'A', u.MaterialProperty.MP_OPACITY_MASK)
output(shader(-370, 140, 'Waxy leaf roughness', """
float lum = dot(Tex, float3(.3, .59, .11));
return clamp(.78 - .16 * lum, .58, .9);
""", 1, Tex=(atlas, 'RGB')), 'ROUGHNESS')
output(node('Constant', -370, 270, r=.30), 'SPECULAR')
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

output(shader(-420, -280, '2K PBR weathered paddock tarmac, concrete expansion joints & edge blend', """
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
              SoilBase=(p_soil, 'RGB'), SoilORM=(p_soil_orm, 'RGB'), GM=gm4), 'BASE_COLOR')

output(shader(-420, 40, '2K PBR paddock asphalt roughness', """
return clamp(0.82 + (ORM.g - 0.76) * 0.48, 0.62, 0.96);
""", 1, ORM=(p_orm1, 'RGB')), 'ROUGHNESS')

output(node('Constant', -420, 220, r=0.34), 'SPECULAR')

output(shader(-420, 380, '2K PBR paddock surface normal', """
float distFade = 1.0 - smoothstep(0.06, 0.42, length(fwidth(Pos.xy) * 0.01));
return normalize(float3(Norm.xy * 0.72 * distFade, 1.0));
""", 3, Pos=wpos, Norm=(p_norm1, 'RGB')), 'NORMAL')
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

output(shader(-180, -240, 'Weathering RGB', 'return RGBA.rgb;', 3, RGBA=weather_rgba), 'BASE_COLOR')
output(shader(-180, -40, 'Weathering Opacity', 'return RGBA.a;', 1, RGBA=weather_rgba), 'OPACITY')
output(shader(-180, 140, 'Weathering Roughness', """
float kind = UV1.x;
float r = (kind < 0.5) ? 0.56 : ((kind < 1.5) ? 0.62 : ((kind < 2.5) ? 0.92 : ((kind < 3.5) ? 0.44 : 0.72)));
return r;
""", 1, UV1=uv1), 'ROUGHNESS')
output(node('Constant', -180, 300, r=0.38), 'SPECULAR')
save()
