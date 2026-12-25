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
# High-frequency cm-scale tarmac stone aggregate layers break up grazing glare
# and deliver crisp close-range motorsport asphalt texture without tiling.
micro = grain(aggregate, -400, 14.5, 14.5)
# Two non-aligned aggregate scales keep both near and mid-distance tarmac crisp
# and free of visible tiling. All X multipliers complete whole periods over 3000 m.
rotated = shader(-1440, 1180, 'Oblique aggregate', """
return float2(1.16 * UV.x - 0.73 * UV.y, 0.73 * UV.x + 1.16 * UV.y);
""", 2, UV=aggregate)
stone = grain(rotated, 1180, 1.0, 1.0)
micro2 = grain(rotated, -760, 19.0, 19.0)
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
float braking = saturate(Lane.y - 1.);
float polish = (0.21 * path + 0.16 * tracks) * (0.74 + 0.90 * saturate(Lane.y)) * (0.65 + 0.7 * Streak);
// Braking-zone lock-ups and apex rubber scrub rather than synthetic wavy bands.
float brakeOffset = 0.22 * (Macro - 0.5) + 0.14 * sin(s * 0.0837758);
float w1 = abs(abs(d + brakeOffset) - 0.84);
float w2 = abs(abs(d - brakeOffset * 0.7 + 0.42) - 0.82);
float skidGate = smoothstep(0.24, 0.78, Lane.y) * smoothstep(0.32, 0.78, Streak + 0.35 * (Patch - 0.5));
float skid = (1.0 - smoothstep(0.055, 0.15, w1)) * skidGate * 0.48;
skid += (1.0 - smoothstep(0.06, 0.17, w2)) * skidGate * 0.26 * smoothstep(0.35, 0.8, Macro);
// Longer, broken lockups near the tightest turns. Keep the two tyre
// widths distinct at each offset, and fade down with the braking envelope.
float drift = 0.11 * sin(s * 0.104719755) + 0.13 * (Patch - .5);
float locks = 1. - smoothstep(.085,.146, abs(abs(Lane.x + drift - .18) - .815));
locks += .64 * (1. - smoothstep(.074,.16, abs(abs(Lane.x - drift + .29) - .86)));
skid += braking * (.52 * locks + .17 * tracks) * smoothstep(.19,.62,Streak + .24 * Patch);
// Rubber buildup onto corner apexes and kerb crests.
float apexKerb = smoothstep(7.25, 7.62, edge) * (1.0 - smoothstep(8.18, 8.68, edge));
float kerbScrub = apexKerb * saturate(Lane.y) * (0.51 * Streak + 0.47 * smoothstep(0.35, 0.86, Macro)) * (1. - smoothstep(2.4,5.,abs(Lane.x)));
// Dusty off-line marbles build up toward track edges outside the driven groove.
float offLine = smoothstep(4.85, 7.35, edge) * (1.0 - smoothstep(7.45, 8.20, edge));
float debris = offLine * (0.20 + 0.38 * Lane.y) * (0.35 * Streak + 0.45 * smoothstep(0.58, 0.90, Fine));
return saturate(polish + skid + kerbScrub + .38 * debris);
""", 1, Road=uv, Lane=line, Patch=patch, Streak=streak, Fine=fine, Macro=macro)
output(shader(-250, -420, 'Aggregate, resurfacing and abraded paint', """
float edge = abs(Road.y);
float onRoad = 1.0 - smoothstep(7.30, 7.52, edge);
float isKerb = smoothstep(7.48, 7.54, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float isAstro = smoothstep(8.64, 8.70, edge) * (1.0 - smoothstep(9.44, 9.50, edge)) * step(0.08, Tint.g) * step(Tint.r, 0.08);
float microFade = 1.0 - smoothstep(0.06, 0.35, fwidth(Road.x));
float chip = ((Micro - 0.5) * 0.24 + (Micro2 - 0.5) * 0.18) * microFade;
float tarmacGrain = 0.97 + 0.18 * (Fine - 0.5) + 0.16 * (Stone - 0.5) + 0.20 * (Macro - 0.5) + 0.16 * (Patch - 0.5) + 0.06 * (Streak - 0.5) + chip;
// Tighter molded-concrete micro-grain on painted FIA kerbs (avoids coarse blotchy speckles).
float kerbGrain = 0.97 + 0.14 * (Fine - 0.5) + 0.12 * (Stone - 0.5) + 0.10 * (Macro - 0.5);
float grain = lerp(tarmacGrain, kerbGrain, isKerb);
// Subtle road crown brightness and weathered outer gutter dusting.
float crown = 1.03 - 0.075 * smoothstep(2.2, 7.3, edge);
// Tyre-scuffed white track edge lines and chipped concrete on kerb shoulders/crests.
float chipNoise = Stone + 0.34 * (Macro - 0.5) + 0.28 * (Patch - 0.5) + 0.36 * Wear;
float whiteLineChip = smoothstep(0.54, 0.84, chipNoise) * smoothstep(7.28, 7.38, edge) * (1.0 - smoothstep(7.48, 7.56, edge));
float kerbChip = smoothstep(0.70, 0.92, chipNoise) * smoothstep(7.52, 7.66, edge) * (1.0 - smoothstep(8.46, 8.56, edge));
float3 binder = lerp(float3(.052,.052,.053), float3(.225,.214,.198), step(7.50, edge));
// Weathered runway-style escape chevrons with tarmac aggregate visible through paint.
float apron = edge - 9.57;
float bars = abs(frac((Road.x + apron * 0.82) / 6.0) - 0.5);
float aa = clamp(fwidth(bars), 0.002, 0.2);
float hatch = (1.0 - smoothstep(0.135 - aa, 0.135 + aa, bars)) * smoothstep(0.85, 1.05, apron);
float3 escapeStripe = lerp(Tint, float3(0.42, 0.44, 0.41), hatch * (0.72 + 0.20 * (Fine - 0.5)));
// Slightly weather pure white track boundary lines so they sit naturally into charcoal asphalt.
float isWhiteLine = smoothstep(7.28, 7.36, edge) * (1.0 - smoothstep(7.48, 7.54, edge));
escapeStripe *= lerp(1.0, 0.82, isWhiteLine);
float3 coat = lerp(escapeStripe, binder, saturate(whiteLineChip * 0.58 + kerbChip * 0.48));
// Green Silverstone anti-cut astroturf mat weave & subtle dirt dusting near verge edge.
float astroWeave = 0.90 + 0.18 * sin(Road.x * 26.0) * sin(edge * 34.0) + 0.16 * (Fine - 0.5);
coat = lerp(coat, coat * lerp(astroWeave, 1.0, saturate(fwidth(Road.x) * 6.0)), isAstro);
float outerDust = smoothstep(9.38, 9.57, edge) * (0.35 + 0.45 * Macro);
coat = lerp(coat, float3(0.17, 0.145, 0.105), outerDust * 0.38);
// Synchronized 3-ribs-per-2m sawtooth kerb trough AO, mortar contact seams & 2 m block joints.
float ribPhase = frac(Road.x * 1.5);
float ribTrough = (1.0 - smoothstep(0.0, 0.10, ribPhase)) + smoothstep(0.90, 1.0, ribPhase);
float ribCrest = smoothstep(0.24, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.48, ribPhase));
float ribFade = 1.0 - smoothstep(0.06, 0.40, fwidth(Road.x));
float lipCrease = (1.0 - smoothstep(0.0, 0.040, abs(edge - 7.505))) + 1.00 * (1.0 - smoothstep(0.0, 0.048, abs(edge - 8.525)));
float key = abs(frac(Road.x * 0.5 + 0.5) - 0.5);
float groove = (1.0 - smoothstep(0.0, 0.022, key)) * (1.0 - smoothstep(0.01, 0.12, fwidth(Road.x)));
coat *= 1.0 - saturate(0.38 * groove + 0.055 * ribTrough * ribFade + 0.24 * lipCrease) * isKerb;
coat *= 1.0 + 0.045 * ribCrest * ribFade * isKerb;
// Slotted drainage channels in the black curb reveal and concrete apron.
float drain = max(1.-smoothstep(.043,.067,abs(edge-8.60)),(1.-smoothstep(.042,.065,abs(edge-9.49))) * step(Tint.g,.3));
float slot = abs(frac(10.*Road.x)-.5);
float slat = lerp(1.-smoothstep(.15,.23,slot),.38,saturate(fwidth(Road.x)*12.));
coat = lerp(coat, lerp(float3(.14,.15,.148),float3(.009,.009,.009),slat), drain * (1.-smoothstep(.05,.21,fwidth(edge))));
// Longitudinal paving machine joints and subtle tar-banded transverse seams.
float jointL = abs(edge - 2.55 + 0.042 * (Patch - 0.5) + 0.018 * (Fine - 0.5));
float jointR = abs(edge - 5.15 - 0.036 * (Macro - 0.5));
float seamL = 1.0 - smoothstep(0.006, 0.044 + fwidth(edge), jointL);
float seamR = 1.0 - smoothstep(0.006, 0.048 + fwidth(edge), jointR);
float seam = saturate(seamL + 0.75 * seamR) * (1.0 - smoothstep(0.02, 0.16, fwidth(edge))) * onRoad;
float tCrack = abs(frac(Road.x / 37.5 + 0.03 * (Macro - 0.5)) - 0.5);
float transverse = (1.0 - smoothstep(0.0, 0.0035 + fwidth(Road.x / 37.5), tCrack)) * (1.0 - smoothstep(0.02, 0.12, fwidth(Road.x))) * onRoad * 0.45;
// Scattered rubber marbles off the racing line.
float flecks = smoothstep(0.83, 0.96, Micro + 0.34 * (Stone - 0.5) + 0.16 * (Patch - 0.5));
float marbles = flecks * smoothstep(4.6, 7.35, edge) * (0.35 + 0.65 * Lane.y) * onRoad;
// Irregular tar repairs following fatigue cracks and old milling patches.
float fracture = abs(Patch + .090 * (Macro-.5) + .035 * (Stone-.5) - .412);
float tar = (1.-smoothstep(.002,.013,fracture)) * smoothstep(.42,.72,Macro) * onRoad;
float repair = smoothstep(.45,.56,Patch+.05*(Macro-.5)) * onRoad;
coat *= (1.-.36*tar) * lerp(float3(1.,.994,.986),float3(.86,.875,.895),repair);
float rubberDark = lerp(.40,.54,onRoad);
return coat * grain * crown * (1.01 - rubberDark * Wear) * (1.0 - 0.28 * seam - 0.32 * transverse) * (1.0 - 0.68 * marbles);
""", 3, Tint=paint, Road=uv, Fine=fine, Stone=stone, Patch=patch, Streak=streak, Wear=rubber, Lane=line, Macro=macro, Micro=micro, Micro2=micro2), 'BASE_COLOR')
# Physical dielectric asphalt specular (0.50) paired with balanced off-line (0.64-0.76)
# vs dry-rubbered racing-line (0.48-0.58) roughness and cm-scale aggregate micro-normals
# gives rich grazing sky sheen without wet bowling-lane glare into the sun.
output(node('Constant', -260, 215, r=.50), 'SPECULAR')
output(shader(-240, 80, 'Dry tyre polish and painted kerbs', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.46, 7.56, edge) * (1.0 - smoothstep(8.50, 8.60, edge));
float isAstro = smoothstep(8.66, 8.74, edge) * (1.0 - smoothstep(9.44, 9.52, edge));
float isPaint = smoothstep(7.28, 7.42, edge) * (1.0 - smoothstep(9.55, 9.70, edge));
float microFade = 1.0 - smoothstep(0.08, 0.45, fwidth(Road.x));
float ribPhase = frac(Road.x * 1.5);
float ribCrest = smoothstep(0.18, 0.33, ribPhase) * (1.0 - smoothstep(0.33, 0.52, ribPhase));
float baseRough = lerp(.69 + .07 * smoothstep(3.5,7.2,edge), .58 - .10 * ribCrest, isKerb*.85 + isPaint*.15);
baseRough = lerp(baseRough, .86, isAstro * .80);
float polish = smoothstep(.05,.92,Wear) * lerp(.11,.06,isKerb);
return clamp(baseRough - polish + (Micro-.5)*.14*microFade + (Fine-.5)*.08 + (Macro-.5)*.06, .46, .94);
""", 1, Road=uv, Fine=fine, Wear=rubber, Macro=macro, Micro=micro), 'ROUGHNESS')
output(shader(-250, 410, 'Stone and kerb relief', """
float edge = abs(Road.y);
float isKerb = smoothstep(7.48, 7.56, edge) * (1.0 - smoothstep(8.50, 8.56, edge));
float microFade = 1.0 - smoothstep(0.06, 0.38, fwidth(Road.x));
float coarseScale = lerp(0.24, 0.16, isKerb);
float microScale = lerp(0.54, 0.18, isKerb) * microFade;
float joint = frac(.5 * Road.x + .5) - .5;
float relief = sign(joint) * (1. - smoothstep(.003,.023,abs(joint))) * isKerb;
// Subtle synchronized 3-ribs-per-2m concrete micro-bevel normal (lets real 3D geometry carry sun shading cleanly).
float ribPhase = frac(Road.x * 1.5);
float ribRamp = (1.0 - smoothstep(0.0, 0.33, ribPhase)) * 0.09 - smoothstep(0.33, 0.95, ribPhase) * 0.04;
float ribFade = 1.0 - smoothstep(0.06, 0.42, fwidth(Road.x));
float lipEdge = (1.0 - smoothstep(0.0, 0.05, abs(edge - 7.54))) * 0.20 - (1.0 - smoothstep(0.0, 0.06, abs(edge - 8.48))) * 0.20;
float nx = (Micro - .5)*microScale + (Fine - .5)*coarseScale + (Macro-.5)*.10 + (.46*relief + ribRamp * isKerb) * ribFade;
float ny = (Micro2 - .5)*microScale + (GrainY - 0.5)*coarseScale + (Patch - 0.5)*0.08 + lipEdge * sign(Road.y) * ribFade;
return normalize(float3(nx, ny, 1.0));
""", 3, Road=uv, Fine=fine, GrainY=stone, Macro=macro, Patch=patch, Micro=micro, Micro2=micro2), 'NORMAL')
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
uv1 = node('TextureCoordinate', -2250, 160, coordinate_index=1)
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
land = shader(-900, -300, 'Natural Northamptonshire parkland, organic Voronoi fields and wooded hills', """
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
        return 0.52 * VN(p) + 0.27 * VN(p * 2.03 + 13.1) + 0.14 * VN(p * 4.07 + 5.3) + 0.07 * VN(p * 8.11 + 2.7);
    }
};
LandNoise n;
float2 uv = UV;
float turfMask = saturate(Mask.x);
// Unified collision-free UV1.y: +EdgeDirtFactor near trackside borders, -hillFactor on distant hills.
float edgeDirt = saturate(Mask.y);
float hillFactor = saturate(-Mask.y);

// Organic irregular Voronoi countryside pastures with multi-scale organic boundary feathering
float2 warp = (float2(n.FBM(uv * 0.0028 + 4.7), n.FBM(uv * 0.0028 + 29.3)) - 0.5) * 165.
            + (float2(n.FBM(uv * 0.011 + 11.2), n.FBM(uv * 0.011 + 43.1)) - 0.5) * 38.;
float2 q = (uv + warp) / 235.0;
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

// Cohesive, realistic muted Northamptonshire late-summer palette (natural organic continuity)
float3 field;
if (r1 < 0.34)      field = float3(0.076, 0.108, 0.039); // lush lowland pasture
else if (r1 < 0.62) field = float3(0.062, 0.094, 0.034); // deeper meadow olive
else if (r1 < 0.78) field = float3(0.104, 0.124, 0.050); // sunlit sage meadow
else if (r1 < 0.90) field = float3(0.148, 0.138, 0.074); // warm golden harvest grass
else                field = float3(0.114, 0.104, 0.062); // mellow stubble / loam
field *= 0.88 + 0.24 * r3;

// Subtle directional plough/mow texture inside larger pastures
float rowAngle = r2 * 6.2831853;
float rows = sin(dot(uv, float2(cos(rowAngle), sin(rowAngle))) * 0.42);
float arable = smoothstep(0.68, 0.88, r1);
field *= 1.0 + 0.032 * rows * lerp(0.20, 1.0, arable);
field *= 0.84 + 0.32 * n.FBM(uv * 0.011 + r3 * 19.0);
field *= 0.90 + 0.20 * n.FBM(uv * 0.085);

// Soft natural feathered tree-line / hedgerow earth margin (no harsh dark polygon lines)
float hn = n.FBM(uv * 0.11 + 17.0);
float hedge = 1.0 - smoothstep(1.5, 11.0, borderDist + (hn - 0.5) * 6.0);
float3 hedgeCol = lerp(float3(0.034, 0.056, 0.022), float3(0.060, 0.084, 0.034), hn);
field = lerp(field, hedgeCol, hedge * 0.46);

// Distant rolling hills pick up deeper wooded-ridge olive/heather tones
float hillWood = smoothstep(0.30, 0.78, n.FBM(uv * 0.0065 + 7.1));
float3 hillCol = lerp(float3(0.060, 0.092, 0.038), float3(0.036, 0.062, 0.028), hillWood);
field = lerp(field, hillCol, hillFactor * 0.62);

// Manicured Silverstone parkland infield & verge turf calibrated to match
// the muted Northamptonshire Voronoi outfield pastures (zero bright seam),
// with synchronized near-field micro-blades, mower stripes & worn-earth seams.
float macro = n.FBM(uv * 0.014 + 4.1);
float dry = smoothstep(0.48, 0.80, n.FBM(uv * 0.0095 + 21.3));
float medClump = n.FBM(uv * 0.11 + 7.7);
float fineTurf = n.FBM(uv * 0.85 + 19.4);
float detailFade = 1.0 - smoothstep(0.04, 0.28, length(fwidth(uv)));
float microBlade = n.VN(uv * 6.5 + float2(n.VN(uv * 2.2) * 0.6, 3.1));
float microSpeck = n.VN(uv * 16.0 + 7.3);
float thatch = smoothstep(0.54, 0.84, n.FBM(uv * 0.38 + 3.2));
float stripeWave = sin(dot(uv, float2(0.89, 0.456)) * 0.5712); // ~5.5 m parallel mower stripes
float stripe = 1.0 + 0.095 * smoothstep(-0.62, 0.62, stripeWave) - 0.0475;

// Darkened ~30% vs initial 40ea766 palette so post-grain parkland luminance
// matches Voronoi lowland pasture & M_GrassTuft seamlessly (no 1.7x step).
float3 deepTurf = float3(0.046, 0.076, 0.023);
float3 midTurf  = float3(0.070, 0.102, 0.031);
float3 dryOlive = float3(0.114, 0.116, 0.045);
float3 dryStraw = float3(0.148, 0.126, 0.066);
float3 wornSoil = float3(0.102, 0.084, 0.058);
float3 dampSoil = float3(0.060, 0.052, 0.035);

float3 grass = lerp(deepTurf, midTurf, saturate(macro * 0.72 + medClump * 0.42));
grass = lerp(grass, dryOlive, dry * 0.52);
grass = lerp(grass, dryStraw, thatch * (0.22 + 0.28 * dry));
float bladeMod = lerp(1.0, 0.80 + 0.28 * microBlade + 0.16 * microSpeck, detailFade);
grass *= (0.86 + 0.28 * fineTurf) * bladeMod * stripe;
grass *= lerp(float3(1.0, 1.0, 1.0), Tint / max(float3(0.112, 0.183, 0.055), 0.001), 0.28);

// Crisp organic dry-earth & pebble transition only along immediate kerb/apron/gravel seams.
float edgeNoise = n.FBM(uv * 1.15 + 11.7);
float edgeWear = saturate(edgeDirt * (0.78 + 0.55 * edgeNoise) - 0.18 * (1.0 - edgeDirt));
float grit = lerp(1.0, 0.76 + 0.48 * microSpeck, detailFade);
float3 soilCol = lerp(dampSoil, wornSoil, saturate(0.40 + 0.55 * fineTurf + 0.30 * (edgeNoise - 0.5))) * grit;
grass = lerp(grass, soilCol, smoothstep(0.28, 0.85, edgeWear));

float blend = smoothstep(0.18, 0.82, turfMask);
return lerp(field, grass, blend);
""", 3, UV=uv, Tint=tint, Mask=uv1)
output(shader(-430, -310, 'Turf, hedgerow and crop grain', """
float turfMask = smoothstep(0.18, 0.82, saturate(Mask.x));
float farmGrain = 0.68 + 0.44 * (Blade - 0.5) + 0.36 * (Pebble - 0.5) + 0.34 * (Tuft - 0.5) + 0.18 * (Patch - 0.5);
// Subtle grain so high-frequency HLSL grass fibers carry crisp near detail without blurry sponge tiling.
float turfGrain = 0.92 + 0.16 * (Blade - 0.5) + 0.18 * (Pebble - 0.5) + 0.12 * (Tuft - 0.5);
return max(Land * lerp(farmGrain, turfGrain, turfMask), 0.);
""", 3, Land=land, Blade=blade, Pebble=pebble, Tuft=tuft, Patch=patch, Mask=uv1), 'BASE_COLOR')
output(shader(-410, 120, 'Turf and crop relief', """
float nx = (Blade - 0.5) * 0.60 + (Pebble - 0.5) * 0.28 + (Patch - 0.5) * 0.10;
float ny = (Tuft - 0.5) * 0.60 + (Blade - 0.5) * 0.22 + (Pebble - 0.5) * 0.16;
return normalize(float3(nx, ny, 1.25));
""", 3, Blade=blade, Pebble=pebble, Tuft=tuft, Patch=patch), 'NORMAL')
output(shader(-280, 440, 'Verge roughness', """
float turfMask = smoothstep(0.18, 0.82, saturate(Mask.x));
float edgeDirt = saturate(Mask.y);
float stripeWave = sin(dot(UV, float2(0.89, 0.456)) * 0.5712);
float stripeRough = -0.045 * smoothstep(-0.65, 0.65, stripeWave);
float baseRough = lerp(0.93, 0.87 + stripeRough, turfMask);
return clamp(baseRough + edgeDirt * 0.07 + (Patch - 0.5) * 0.10 + (Pebble - 0.5) * 0.08, 0.74, 0.98);
""", 1, UV=uv, Pebble=pebble, Patch=patch, Mask=uv1), 'ROUGHNESS')
output(shader(-280, 620, 'Verge specular', """
float turfMask = smoothstep(0.18, 0.82, saturate(Mask.x));
float edgeDirt = saturate(Mask.y);
return lerp(0.12, lerp(0.18, 0.12, edgeDirt), turfMask);
""", 1, Mask=uv1), 'SPECULAR')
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
output(shader(-440, -290, 'Lichen, scree and mountain forest', """
return Tint * (.83 + .62 * (Field - .5) + .45 * (Meadow - .5) + .39 * (Crop - .5));
""", 3, Tint=tint, UV=uv, Field=field, Meadow=meadow, Crop=crop), 'BASE_COLOR')
output(node('Constant', -300, 200, r=.96), 'ROUGHNESS')
output(node('Constant', -300, 380, r=.1), 'SPECULAR')
save()

# World-projected bedding continues across the cut surface and the Nanite
# slabs. Low frequency folds, diagonal joints and platy mineral streaks
# share the same relief field for colour, cavities and tangent-space normals.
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
// Fit the height gradient to the screen derivatives and project it into
// the tangent plane. Distances and relief are both in centimetres.
float3 a = ddx(Position);
float3 b = ddy(Position);
float3 n = normalize(cross(a,b));
float3 slope = (cross(b,n)*ddx(relief)+cross(n,a)*ddy(relief))/max(.05,length(cross(a,b)));
return normalize(float3(-clamp(mul(Parameters.TangentToWorld,slope).xy,-1.2,1.2),1.));
""", 3, Layer=layers, Position=position), 'NORMAL')
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_NANITE)
edit.set_base_material_usage(mat,u.MaterialUsage.MATUSAGE_INSTANCED_STATIC_MESHES)
save()

# Stations along walls, height in metres. Steel uses a separate channel for
# specular variation. The concrete is cast in regular formwork lifts.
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
// Keep sunlit upper sprays vivid while deepening the shaded lower canopy.
float heightShade = dot(Tint, float3(.45, .35, .05));
return leaf * lerp(.84, 1.08, saturate(heightShade * 1.15));
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'BASE_COLOR')
assert edit.connect_material_property(atlas, 'A', u.MaterialProperty.MP_OPACITY_MASK)
output(shader(-370, 140, 'Waxy leaf roughness', """
float lum = dot(Tex, float3(.3, .59, .11));
return clamp(.78 - .16 * lum, .58, .9);
""", 1, Tex=(atlas, 'RGB')), 'ROUGHNESS')
output(node('Constant', -370, 270, r=.30), 'SPECULAR')
# Physically transmitted leaf/sunset glow through two-sided foliage shading.
output(shader(-490, 440, 'Backlit canopy transmission', """
return (Tex * .72 + float3(.006, .010, .004)) * Tint * float3(.52, .78, .30);
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'SUBSURFACE_COLOR')
# Only a trace of ambient fill so shaded sprays do not read as flat glowing cards.
output(shader(-490, 620, 'Trace canopy bounce fill', """
return (Tex * .035 + float3(.001, .0015, .0008)) * Tint;
""", 3, Tex=(atlas, 'RGB'), Tint=tint), 'EMISSIVE_COLOR')
save(True)

# Weathered paddock asphalt, heritage airfield concrete, and painted infield markings.
mat = material('M_InfieldPaving')
uv = node('TextureCoordinate', -1600, -200)
tint = node('VertexColor', -900, -400)
fine_p = grain(uv, -60, 0.85, 0.85)
coarse_p = grain(uv, 260, 0.08, 0.08)
output(shader(-420, -280, 'Weathered paddock tarmac and concrete', """
float g = 0.86 + 0.24 * (Fine - 0.5) + 0.28 * (Coarse - 0.5);
// Preserve crisp bright paint lines (high luminance vertex colors) with mild tyre scuffing.
float isPaint = smoothstep(0.45, 0.72, dot(Tint, float3(0.3, 0.59, 0.11)));
return Tint * lerp(g, 0.92 + 0.14 * (Fine - 0.5), isPaint);
""", 3, Tint=tint, Fine=fine_p, Coarse=coarse_p), 'BASE_COLOR')
output(shader(-420, 40, 'Paddock asphalt roughness', """
return clamp(0.84 + (Coarse - 0.5) * 0.14 + (Fine - 0.5) * 0.08, 0.62, 0.96);
""", 1, Fine=fine_p, Coarse=coarse_p), 'ROUGHNESS')
output(node('Constant', -420, 220, r=0.28), 'SPECULAR')
output(shader(-420, 380, 'Paddock surface grain normal', """
return normalize(float3((Fine - 0.5) * 0.36, (Coarse - 0.5) * 0.24, 1.0));
""", 3, Fine=fine_p, Coarse=coarse_p), 'NORMAL')
save()
