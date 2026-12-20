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
    # Smooth a lattice of hashed values with a full lap period. Use this as
    # the broad colour variation and to keep fine texture repeats out of phase.
    return shader(-1940, 400, 'Irregular resurfacing and moisture', """
float2 p = UV * float2(0.4,0.7);
p.y += 0.33*sin(0.15707963*UV.x);
float2 f = smoothstep(0.,1.,frac(p));
float2 base = floor(p);
float2 x = frac((base.x + float2(0.,1.))/1200.)*1200.;
float4 h = frac(x.xyxy*0.1031 + (base.y + float4(0.,0.,1.,1.))*0.3179);
h *= h+31.7;
h = frac(h*(h+9.1));
float2 row = lerp(h.xz,h.yw,f.x);
return lerp(row.x,row.y,f.y);
""", 1, UV=uv)


def save(masked=False):
    if masked:
        mat.set_editor_property('two_sided', True)
        mat.set_editor_property('blend_mode', u.BlendMode.BLEND_MASKED)
        mat.set_editor_property('opacity_mask_clip_value', .45)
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
return Road + float2(.31,-.23)*(Patch-0.5);
""", 2, Road=uv, Patch=patch)
fine = grain(aggregate, 0, 1.5, 1.5)
# The rotated second layer breaks up repetition. Its X coefficients both
# complete whole tiles over 3000 metres, keeping the grid seam continuous.
rotated = shader(-1440, 1200, 'Oblique aggregate', """
return float2(1.16*UV.x - 0.73*UV.y, 0.73*UV.x + 1.16*UV.y);
""", 2, UV=aggregate)
stone = grain(rotated, 1200, 1, 1)
streak = grain(uv, 800, .028, .83)
# Keep frequencies periodic over the 3000 m lap, including the grid seam.
rubber = shader(-550, 60, 'Driven line, lock-ups and discarded rubber', """
float s = Road.x;
float edge = abs(Road.y);
float d = Lane.x + 0.085 * sin(s * 0.18849556);
float wheels = abs(abs(d) - 0.82);
float path = 1.0 - smoothstep(0.9, 2.55, abs(d) + 0.25 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.05, 0.69, wheels);
float polish = (0.16 * path + 0.15 * tracks) * (0.62 + Lane.y) * (0.64 + 0.72 * Streak);
float drift = 0.53 * sin(s * 0.0816814) + 0.29 * sin(s * 0.1382301);
float w = abs(abs(d + drift) - 0.82);
float skid = (1.0 - smoothstep(0.079, 0.133, w)) * smoothstep(0.22, 0.73, Lane.y);
skid *= smoothstep(-0.15, 0.66, sin(s * 0.2115339) + Patch - 0.46) * (0.22 + 0.29 * Streak);
float trail = abs(abs(d - drift*0.6 + 0.64) - 0.80);
skid += (1.0 - smoothstep(0.06, 0.155, trail)) * Lane.y * 0.28 * Streak * saturate(cos(s*0.137));
float shoulder = smoothstep(5.55, 7.50, edge) * (1.0 - smoothstep(8.13, 9.45, edge));
float debris = shoulder * (0.33 * Streak + 0.48 * smoothstep(0.66, 0.90, Fine));
float scrub = 1.0 - smoothstep(0.025, 0.18, abs(edge - 7.49 - drift * 0.7));
return saturate(polish + skid + Lane.y * (debris + 0.39 * scrub * Streak));
""", 1, Road=uv, Lane=line, Patch=patch, Streak=streak, Fine=fine)
output(shader(-250, -420, 'Aggregate and abraded paint', """
float grain = 0.96 + 0.38*(Fine-0.5) + 0.38*(Stone-0.5) + 0.14*(Patch-0.5) + 0.09*(Streak-0.5);
float edge = abs(Road.y);
float chip = smoothstep(0.65, 0.87, Stone + 0.28*(Patch-0.5) + 0.24*Wear) * smoothstep(7.30, 7.49, edge);
float3 binder = float3(0.068,0.075,0.086);
float3 coat = lerp(Tint, binder, chip * 0.87);
// Longitudinal paving joints and a scatter of rubber marbles off line.
float joint = abs(edge - 2.47 + 0.047*(Patch-0.5) + 0.019*(Fine-0.5));
float seam = 1.0 - smoothstep(0.006,0.045 + fwidth(edge),joint);
seam *= 1.0 - smoothstep(0.02,0.15,fwidth(edge));
float flecks = smoothstep(0.86,0.97, Fine + 0.32*(Stone-0.5) + 0.15*(Patch-0.5));
float marbles = flecks * smoothstep(4.9,7.4,edge) * Lane.y;
return coat * grain * (1.0-0.80*Wear) * (1.0-0.14*seam) * (1.0-0.83*marbles);
""", 3, Tint=paint, Road=uv, Fine=fine, Stone=stone, Patch=patch, Streak=streak, Wear=rubber, Lane=line), 'BASE_COLOR')
output(shader(-240, 80, 'Polished binder', 'return 0.82 - Wear * 0.36 + (Fine - 0.5) * 0.17;',
              1, Fine=fine, Wear=rubber), 'ROUGHNESS')
output(shader(-250, 410, 'Stone relief', """
return normalize(float3((Fine-0.5)*0.32, (GrainY-0.5)*0.32, 1));
""", 3, Fine=fine, GrainY=stone), 'NORMAL')
save()

mat = material('M_DebrisFence')
uv = node('TextureCoordinate', -740, 160)
output(node('VertexColor', -300, -240), 'BASE_COLOR')
output(node('Constant', -260, -40, r=.62), 'ROUGHNESS')
output(shader(-320, 180, 'Woven diamond mesh', """
float2 q = float2(Net.x + Net.y, Net.x - Net.y) / 0.145;
float2 wire = abs(frac(q + 0.5) - 0.5);
float2 span = fwidth(q);
return max(step(wire.x, 0.038) * (1.0 - smoothstep(0.45, 0.95, span.x)),
           step(wire.y, 0.038) * (1.0 - smoothstep(0.45, 0.95, span.y)));
""", 1, Net=uv), 'OPACITY_MASK')
save(True)

mat = material('M_Verge')
uv = node('TextureCoordinate', -2250, -250)
tint = node('VertexColor', -900, -380)
patch = variation(uv)
soil = shader(-1680, -140, 'Uneven ground', """
return Ground + float2(-.44,.47)*(Patch-0.5);
""", 2, Ground=uv, Patch=patch)
blade = grain(soil, 0, 1.25, 2.5)
tuft = grain(soil, 400, .22, .22)
output(shader(-430, -310, 'Cut grass and gravel beds', """
float turf = step(Tint.r, Tint.g);
float3 dry = lerp(float3(1,1,1),float3(1.18,0.98,0.78),turf * smoothstep(0.44,0.89,Patch));
float mixTone = 0.81*(Blade-0.5) + 0.44*(Tuft-0.5) + 0.19*(Patch-0.5);
return Tint * dry * (0.88 + mixTone);
""", 3, Tint=tint, Blade=blade, Tuft=tuft, Patch=patch), 'BASE_COLOR')
output(shader(-410, 120, 'Raked surface', """
return normalize(float3(Blade-0.5, Tuft-0.5, 1.6));
""", 3, Blade=blade, Tuft=tuft), 'NORMAL')
output(node('Constant', -280, 440, r=.94), 'ROUGHNESS')
output(node('Constant', -280, 620, r=.13), 'SPECULAR')
save()

mat = material('M_Highlands')
uv = node('TextureCoordinate', -1580, -250)
relief = node('TextureCoordinate', -920, -220, coordinate_index=1)
tint = node('VertexColor', -920, -400)
strata = grain(uv, 0, .004, .004)
scree = grain(uv, 400, .029, .029)
lichen = grain(uv, 800, .21, .21)
output(shader(-440, -290, 'Exposed rock, scree and patchy snow', """
float h = Terrain.x;
float slope = 1.0 - Terrain.y;
float field = 0.54*(Strata-0.5) + 0.30*(Scree-0.5) + 0.16*(Lichen-0.5);
float rock = smoothstep(0.12,0.40,slope + field*0.55 + smoothstep(70.,180.,h)*0.23);
float snow = smoothstep(231.,260.,h + field*135. - slope*94.);
float3 granite = lerp(float3(.069,.072,.086),float3(.29,.27,.25),saturate(0.48+field*2.6));
float3 ground = lerp(Tint,granite,rock*smoothstep(2.,36.,h));
return lerp(ground*(0.89+field),float3(.78,.82,.87),snow);
""", 3, Tint=tint, Terrain=relief, Strata=strata, Scree=scree, Lichen=lichen), 'BASE_COLOR')
output(node('Constant', -300, 200, r=.96), 'ROUGHNESS')
output(node('Constant', -300, 380, r=.1), 'SPECULAR')
save()
