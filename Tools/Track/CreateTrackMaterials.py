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
uv = node('TextureCoordinate', -1580, -250)
line = node('TextureCoordinate', -930, -330, coordinate_index=1)
paint = node('VertexColor', -910, -600)
fine = grain(uv, 0, 1.5, 1.5)
patch = grain(uv, 400, .047, .047)
streak = grain(uv, 800, .028, .83)
# Keep frequencies periodic over the 3000 m lap, including the grid seam.
rubber = shader(-550, 60, 'Driven line, lock-ups and discarded rubber', """
float s = Road.x;
float edge = abs(Road.y);
float d = Lane.x + 0.085 * sin(s * 0.18849556);
float wheels = abs(abs(d) - 0.82);
float path = 1.0 - smoothstep(0.9, 2.55, abs(d) + 0.25 * (Streak - 0.5));
float tracks = 1.0 - smoothstep(0.05, 0.69, wheels);
float polish = (0.13 * path + 0.15 * tracks) * (0.54 + Lane.y) * (0.64 + 0.72 * Streak);
float drift = 0.53 * sin(s * 0.0816814) + 0.29 * sin(s * 0.1382301);
float w = abs(abs(d + drift) - 0.82);
float skid = (1.0 - smoothstep(0.079, 0.133, w)) * smoothstep(0.22, 0.73, Lane.y);
skid *= smoothstep(-0.15, 0.66, sin(s * 0.2115339) + Patch - 0.46) * (0.22 + 0.29 * Streak);
float trail = abs(abs(d - drift*0.6 + 0.64) - 0.80);
skid += (1.0 - smoothstep(0.06, 0.155, trail)) * Lane.y * 0.28 * Streak * saturate(cos(s*0.137));
float shoulder = smoothstep(5.55, 7.50, edge) * (1.0 - smoothstep(8.13, 9.45, edge));
float debris = shoulder * (0.23 * Streak + 0.48 * smoothstep(0.66, 0.90, Fine));
float scrub = 1.0 - smoothstep(0.025, 0.18, abs(edge - 7.49 - drift * 0.7));
return saturate(polish + skid + Lane.y * (debris + 0.39 * scrub * Streak));
""", 1, Road=uv, Lane=line, Patch=patch, Streak=streak, Fine=fine)
output(shader(-250, -420, 'Aggregate and abraded paint', """
float grain = 1.0 + 0.58*(Fine-0.5) + 0.21*(Patch-0.5) + 0.08*(Streak-0.5);
float chip = smoothstep(0.64, 0.83, Fine + 0.18*(Patch-0.5)) * smoothstep(7.3, 7.6, abs(Road.y));
return lerp(Tint, float3(0.081,0.083,0.086), chip * 0.66) * grain * (1.0-0.78*Wear);
""", 3, Tint=paint, Road=uv, Fine=fine, Patch=patch, Streak=streak, Wear=rubber), 'BASE_COLOR')
output(shader(-240, 80, 'Polished binder', 'return 0.82 - Wear * 0.36 + (Fine - 0.5) * 0.17;',
              1, Fine=fine, Wear=rubber), 'ROUGHNESS')
output(shader(-250, 410, 'Stone relief', """
return normalize(float3((Fine-0.5)*0.32, (GrainY-0.5)*0.32, 1));
""", 3, Fine=fine, GrainY=grain(uv, 1200, 1.67, 1.67)), 'NORMAL')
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
uv = node('TextureCoordinate', -1580, -250)
tint = node('VertexColor', -900, -380)
blade = grain(uv, 0, 1.25, 2.5)
tuft = grain(uv, 400, .22, .22)
patch = grain(uv, 800, .037, .037)
output(shader(-430, -310, 'Cut grass and gravel beds', """
float turf = step(Tint.r, Tint.g);
float3 dry = lerp(float3(1,1,1),float3(1.26,0.95,0.62),turf * smoothstep(0.39,0.79,Patch));
float mixTone = 0.81*(Blade-0.5) + 0.49*(Tuft-0.5) + 0.22*(Patch-0.5);
return Tint * dry * (0.88 + mixTone);
""", 3, Tint=tint, Blade=blade, Tuft=tuft, Patch=patch), 'BASE_COLOR')
output(shader(-410, 120, 'Raked surface', """
return normalize(float3(Blade-0.5, Tuft-0.5, 1.6));
""", 3, Blade=blade, Tuft=tuft), 'NORMAL')
output(node('Constant', -280, 440, r=.94), 'ROUGHNESS')
output(node('Constant', -280, 620, r=.13), 'SPECULAR')
save()
