"""Run with UnrealEditor-Cmd -run=pythonscript -script=<path to this file>."""
import unreal as u

edit = u.MaterialEditingLibrary
assets = u.EditorAssetLibrary
folder = '/Game/Track'
noise = assets.load_asset('/Engine/EngineMaterials/Good64x64TilingNoiseHighFreq')


def material(name):
    path = folder + '/' + name
    m = assets.load_asset(path) if assets.does_asset_exist(path) else (
        u.AssetToolsHelpers.get_asset_tools().create_asset(name, folder, u.Material, u.MaterialFactoryNew()))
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


def grain(uv, y, along, across):
    coord = node('Multiply', -1160, y)
    scale = node('Constant2Vector', -1440, y + 65, r=along, g=across)
    assert edit.connect_material_expressions(uv, '', coord, 'A')
    assert edit.connect_material_expressions(scale, '', coord, 'B')
    tex = node('TextureSample', -910, y, texture=noise,
               sampler_type=u.MaterialSamplerType.SAMPLERTYPE_LINEAR_GRAYSCALE)
    assert edit.connect_material_expressions(coord, '', tex, 'UVs')
    return tex, 'R'


def variation(uv):
    # Smooth a lattice of hashed values with a full 3000 m lap period. Use this
    # for macro resurfacing tonal shifts and to keep fine grain out of phase.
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


mat = material('M_Circuit')
# UV0 is in metres (along, across with zero at centre), UV1 is signed
# distance to the racing line and a pressure envelope through each corner.
uv = node('TextureCoordinate', -2250, -250)
line = node('TextureCoordinate', -930, -330, coordinate_index=1)
paint = node('VertexColor', -910, -600)
patch = variation(uv)
aggregate = shader(-1710, -140, 'Displaced grain', """
return Road + float2(0.46, -0.34) * (Patch - 0.5);
""", 2, Road=uv, Patch=patch)
fine = grain(aggregate, 0, 1.85, 1.85)
# Two non-aligned aggregate scales keep both near and mid-distance tarmac crisp
# and free of visible tiling. All X multipliers complete whole periods over 3000 m.
rotated = shader(-1440, 1180, 'Oblique aggregate', """
return float2(1.16 * UV.x - 0.73 * UV.y, 0.73 * UV.x + 1.16 * UV.y);
""", 2, UV=aggregate)
stone = grain(rotated, 1180, 1.0, 1.0)
macro_coord = shader(-1440, 1540, 'Macro tarmac wear', """
return float2(0.14 * UV.x + 0.11 * UV.y, -0.09 * UV.x + 0.17 * UV.y);
""", 2, UV=aggregate)
macro = grain(macro_coord, 1540, 1.0, 1.0)
streak = grain(uv, 800, .026, .76)
# Keep all frequencies periodic over the 3000 m lap so the grid seam is invisible.
rubber = shader(-550, 60, 'Driven line, braking rubber and marbles', """
float s = Road.x;
float edge = abs(Road.y);
float wobble = 0.24 * (Patch - 0.5) + 0.06 * sin(s * 0.12566371);
float d = Lane.x + wobble;
float wheels = abs(abs(d) - 0.84);
float path = 1.0 - smoothstep(0.75, 2.65, abs(d) + 0.35 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.06, 0.62, wheels);
float polish = (0.18 * path + 0.22 * tracks) * (0.58 + 1.15 * Lane.y) * (0.62 + 0.76 * Streak);
// Braking-zone lock-ups and apex rubber scrub rather than synthetic wavy bands.
float brakeOffset = 0.22 * (Macro - 0.5) + 0.14 * sin(s * 0.0837758);
float w1 = abs(abs(d + brakeOffset) - 0.84);
float w2 = abs(abs(d - brakeOffset * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.24, 0.78, Lane.y) * smoothstep(0.32, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.48;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.26 * smoothstep(0.35, 0.8, Macro);
// Rubber buildup onto corner apexes and kerb crests.
float apexKerb = smoothstep(7.25, 7.62, edge) * (1.0 - smoothstep(8.18, 8.68, edge));
float kerbScrub = apexKerb * Lane.y * (0.34 * Streak + 0.36 * smoothstep(0.45, 0.86, Macro));
// Dusty off-line marbles build up toward track edges outside the driven groove.
float offLine = smoothstep(4.85, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.20 + 0.38 * Lane.y) * (0.35 * Streak + 0.45 * smoothstep(0.58, 0.90, Fine));
return saturate(polish + skid + kerbScrub + debris);
""", 1, Road=uv, Lane=line, Patch=patch, Streak=streak, Fine=fine, Macro=macro)
output(shader(-250, -420, 'Aggregate, resurfacing and abraded paint', """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float grain = 0.96 + 0.34 * (Fine - 0.5) + 0.34 * (Stone - 0.5) + 0.26 * (Macro - 0.5) + 0.16 * (Patch - 0.5) + 0.08 * (Streak - 0.5);
// Subtle road crown brightness and weathered outer gutter dusting.
float crown = 1.04 - 0.085 * smoothstep(2.2, 7.3, edge);
// Tyre-scuffed white track edge lines and chipped paint on kerb shoulders.
float chipNoise = Stone + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear;
float whiteLineChip = smoothstep(0.60, 0.86, chipNoise) * smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float kerbChip = smoothstep(0.66, 0.90, chipNoise) * smoothstep(7.48, 7.62, edge) * (1.0 - smoothstep(8.55, 8.70, edge));
float3 binder = float3(0.062, 0.067, 0.074);
// Weathered runway-style escape chevrons with tarmac aggregate visible through paint.
float apron = edge - 9.57;
float bars = abs(frac((Road.x + apron * 0.82) / 6.0) - 0.5);
float aa = clamp(fwidth(bars), 0.002, 0.2);
float hatch = (1.0 - smoothstep(0.135 - aa, 0.135 + aa, bars)) * smoothstep(0.85, 1.05, apron);
float3 escapeStripe = lerp(Tint, float3(0.48, 0.50, 0.46), hatch * (0.76 + 0.20 * (Fine - 0.5)));
float3 coat = lerp(escapeStripe, binder, saturate(whiteLineChip * 0.55 + kerbChip * 0.72));
// Concrete kerb block joints every 2 m and drainage slots along the kerb face.
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float groove = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fwidth(Road.x)));
coat *= 1.0 - 0.44 * groove * step(7.50, edge) * step(edge, 8.55);
// Longitudinal paving machine joints and subtle tar-banded transverse seams.
float jointL = abs(edge - 2.55 + 0.042 * (Patch - 0.5) + 0.018 * (Fine - 0.5));
float jointR = abs(edge - 5.15 - 0.036 * (Macro - 0.5));
float seamL = 1.0 - smoothstep(0.006, 0.044 + fwidth(edge), jointL);
float seamR = 1.0 - smoothstep(0.006, 0.048 + fwidth(edge), jointR);
float seam = saturate(seamL + 0.75 * seamR) * (1.0 - smoothstep(0.02, 0.16, fwidth(edge))) * onRoad;
float tCrack = abs(frac(Road.x / 37.5 + 0.03 * (Macro - 0.5)) - 0.5);
float transverse = (1.0 - smoothstep(0.0, 0.0035 + fwidth(Road.x / 37.5), tCrack)) * (1.0 - smoothstep(0.02, 0.12, fwidth(Road.x))) * onRoad * 0.45;
// Scattered rubber marbles off the racing line.
float flecks = smoothstep(0.83, 0.96, Fine + 0.34 * (Stone - 0.5) + 0.16 * (Patch - 0.5));
float marbles = flecks * smoothstep(4.6, 7.35, edge) * (0.35 + 0.65 * Lane.y) * onRoad;
float repair = smoothstep(0.24, 0.82, Patch) * (0.35 + 0.65 * Macro);
float rubberDark = onRoad ? 0.68 : 0.48;
return coat * grain * crown * (0.94 + 0.14 * repair - rubberDark * Wear) * (1.0 - 0.22 * seam - 0.28 * transverse) * (1.0 - 0.78 * marbles);
""", 3, Tint=paint, Road=uv, Fine=fine, Stone=stone, Patch=patch, Streak=streak, Wear=rubber, Lane=line, Macro=macro), 'BASE_COLOR')
output(shader(-240, 80, 'Polished racing line and painted kerbs', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.45, 7.58, edge) * (1.0 - smoothstep(8.50, 8.64, edge));
float isPaint = smoothstep(7.28, 7.42, edge) * (1.0 - smoothstep(9.55, 9.70, edge));
float baseRough = lerp(0.84, 0.56, isKerb * 0.75 + isPaint * 0.25);
float polish = Wear * lerp(0.36, -0.14, isKerb);
return clamp(baseRough - polish + (Fine - 0.5) * 0.20 + (Macro - 0.5) * 0.12, 0.28, 0.96);
""", 1, Road=uv, Fine=fine, Wear=rubber, Macro=macro), 'ROUGHNESS')
output(shader(-250, 410, 'Stone and kerb relief', """
float edge = abs(Road.y);
float scale = lerp(0.56, 0.30, smoothstep(7.45, 7.60, edge) * (1.0 - smoothstep(8.55, 8.70, edge)));
float nx = (Fine - 0.5) * scale + (Macro - 0.5) * 0.18;
float ny = (GrainY - 0.5) * scale + (Patch - 0.5) * 0.14;
return normalize(float3(nx, ny, 1.0));
""", 3, Road=uv, Fine=fine, GrainY=stone, Macro=macro, Patch=patch), 'NORMAL')
save()

mat = material('M_DebrisFence')
uv = node('TextureCoordinate', -740, 160)
output(shader(-300, -240, 'Galvanized steel wire tint', """
return Tint * 1.45 + float3(0.055, 0.062, 0.068);
""", 3, Tint=node('VertexColor', -620, -240)), 'BASE_COLOR')
output(node('Constant', -260, -80, r=.48), 'ROUGHNESS')
output(node('Constant', -260, 40, r=.52), 'METALLIC')
output(shader(-320, 220, 'Anti-aliased woven diamond mesh', """
// Larger apertures in the inclined return above the top tension wire.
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

mat = material('M_Verge')
uv = node('TextureCoordinate', -2250, -250)
tint = node('VertexColor', -900, -380)
patch = variation(uv)
soil = shader(-1680, -140, 'Uneven ground', """
return Ground + float2(-0.48, 0.52) * (Patch - 0.5);
""", 2, Ground=uv, Patch=patch)
blade = grain(soil, 0, 1.35, 2.15)
oblique = shader(-1440, 820, 'Oblique turf and pebble grain', """
return float2(0.89 * UV.x - 0.53 * UV.y, 0.53 * UV.x + 0.89 * UV.y);
""", 2, UV=soil)
pebble = grain(oblique, 820, 1.9, 1.9)
tuft = grain(soil, 400, .18, .21)
output(shader(-430, -310, 'British lowland turf, soil verge and raked gravel', """
float turf = step(Tint.r, Tint.g);
float soilEdge = smoothstep(0.65, 1.05, Tint.r / max(Tint.g, 0.01)) * turf;
// Organic clover, damp moss and dry thatch variation across turf.
float3 turfVar = lerp(float3(0.86, 0.94, 0.84), float3(1.18, 1.02, 0.78), smoothstep(0.36, 0.84, Patch));
turfVar = lerp(turfVar, float3(1.12, 0.96, 0.74), soilEdge * 0.65);
float grassTex = 0.62 * (Blade - 0.5) + 0.42 * (Pebble - 0.5) + 0.46 * (Tuft - 0.5) + 0.24 * (Patch - 0.5);
// Crushed flint/limestone gravel traps with deep raked furrows and stone contrast.
float groove = sin((Ground.x * 0.82 + Ground.y * 0.57) * 19.0 + Patch * 1.15);
float rakeFade = 1.0 - smoothstep(0.05, 0.34, fwidth(Ground.x) + fwidth(Ground.y));
float rake = groove * rakeFade;
float stoneSpeck = 0.82 * (Pebble - 0.5) + 0.48 * (Blade - 0.5) + 0.26 * (Tuft - 0.5);
float3 gravelTone = Tint * lerp(float3(0.88, 0.84, 0.78), float3(1.14, 1.10, 1.02), smoothstep(0.28, 0.78, Pebble)) * (0.94 + stoneSpeck * 0.75 + rake * 0.13);
float3 grassTone = Tint * turfVar * (0.90 + grassTex);
return lerp(gravelTone, grassTone, turf);
""", 3, Tint=tint, Ground=uv, Blade=blade, Pebble=pebble, Tuft=tuft, Patch=patch), 'BASE_COLOR')
output(shader(-410, 120, 'Raked gravel and turf relief', """
float turf = step(Tint.r, Tint.g);
float groove = cos((Ground.x * 0.82 + Ground.y * 0.57) * 19.0 + Patch * 1.15);
float rakeFade = 1.0 - smoothstep(0.05, 0.34, fwidth(Ground.x) + fwidth(Ground.y));
float nx = lerp((Pebble - 0.5) * 1.15 + groove * rakeFade * 0.42, (Blade - 0.5) * 0.75 + (Pebble - 0.5) * 0.35, turf);
float ny = lerp((Blade - 0.5) * 1.15 + groove * rakeFade * 0.29, (Tuft - 0.5) * 0.85, turf);
return normalize(float3(nx, ny, 1.35));
""", 3, Tint=tint, Ground=uv, Blade=blade, Pebble=pebble, Tuft=tuft, Patch=patch), 'NORMAL')
output(shader(-280, 440, 'Verge roughness', """
float turf = step(Tint.r, Tint.g);
return clamp(lerp(0.92, 0.96, turf) + (Pebble - 0.5) * 0.08, 0.82, 0.99);
""", 1, Tint=tint, Pebble=pebble), 'ROUGHNESS')
output(node('Constant', -280, 620, r=.12), 'SPECULAR')
save()

mat = material('M_Highlands')
uv = node('TextureCoordinate', -1580, -250)
tint = node('VertexColor', -920, -400)
field = grain(uv, 0, .0045, .0075)
meadow = grain(uv, 400, .12, .19)
oblique_h = shader(-1360, 760, 'Oblique pasture', """
return float2(0.062 * UV.x - 0.041 * UV.y, 0.041 * UV.x + 0.062 * UV.y);
""", 2, UV=uv)
crop = grain(oblique_h, 760, 1.0, 1.0)
output(shader(-440, -290, 'Northamptonshire fields and mowing bands', """
float2 cell = floor((UV + float2(340., -210.)) / float2(210., 165.));
float h = frac(sin(dot(cell, float2(12.9898, 78.233))) * 43758.5453);
float3 fieldTint = lerp(float3(0.88, 0.96, 0.86), float3(1.12, 1.04, 0.82), h);
float cut = abs(frac((UV.x + UV.y * 0.23) / 14.) - 0.5);
float stripe = smoothstep(0.23, 0.27, cut) - 0.5;
return Tint * fieldTint * (0.86 + 0.34 * (Field - 0.5) + 0.34 * (Meadow - 0.5) + 0.22 * (Crop - 0.5) + 0.062 * stripe);
""", 3, Tint=tint, UV=uv, Field=field, Meadow=meadow, Crop=crop), 'BASE_COLOR')
output(node('Constant', -300, 200, r=.96), 'ROUGHNESS')
output(node('Constant', -300, 380, r=.1), 'SPECULAR')
save()
