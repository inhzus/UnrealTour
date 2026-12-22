"""Offline Blender studio renderer for the Xiaomi SU7 Ultra vehicle model.

Renders matched-angle views directly from a .blend produced by PrepareSU7.py
(or RefineSU7Ultra.py) with Cycles on CPU or GPU. It only adds temporary studio
objects and preview shaders in memory; the source .blend is never saved.

Usage:
  blender -b Saved/SU7.blend --python-exit-code 1 -P Tools/Vehicle/RenderSU7.py -- \
      --outdir Saved/SU7Ultra/after --prefix su7 --views all --resx 1600 --resy 900 --samples 96
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index('--') + 1:] if '--' in sys.argv else []
ap = argparse.ArgumentParser()
ap.add_argument('--outdir', required=True)
ap.add_argument('--prefix', default='su7')
ap.add_argument('--views', default='all')
ap.add_argument('--resx', type=int, default=1600)
ap.add_argument('--resy', type=int, default=900)
ap.add_argument('--samples', type=int, default=96)
ap.add_argument('--device', default='AUTO', choices=['AUTO', 'CPU', 'CUDA', 'OPTIX'])
ap.add_argument('--paint', default='#FFB400')
args = ap.parse_args(argv)


def srgb_to_linear(hex_color):
    h = hex_color.lstrip('#')
    out = []
    for i in (0, 2, 4):
        c = int(h[i:i + 2], 16) / 255.0
        out.append(c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4)
    return (*out, 1.0)


PAINT = srgb_to_linear(args.paint)


def clear_studio():
    for o in list(bpy.data.objects):
        if o.name.startswith('Studio_'):
            bpy.data.objects.remove(o, do_unlink=True)


def principled(name, base=(0.8, 0.8, 0.8, 1), metallic=0.0, roughness=0.4, coat=0.0,
               coat_rough=0.03, emission=None, emission_strength=0.0, alpha=1.0,
               ior=1.5, specular=0.5, transmission=0.0):
    mat = bpy.data.materials.get(name) or bpy.data.materials.new(name)
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    out = nt.nodes.new('ShaderNodeOutputMaterial')
    out.location = (320, 0)
    bsdf = nt.nodes.new('ShaderNodeBsdfPrincipled')
    bsdf.location = (0, 0)
    nt.links.new(bsdf.outputs['BSDF'], out.inputs['Surface'])
    def setv(key, val):
        if key in bsdf.inputs:
            bsdf.inputs[key].default_value = val
    setv('Base Color', base)
    setv('Metallic', metallic)
    setv('Roughness', roughness)
    setv('IOR', ior)
    setv('Alpha', alpha)
    setv('Coat Weight', coat)
    setv('Coat Roughness', coat_rough)
    setv('Specular IOR Level', specular)
    setv('Transmission Weight', transmission)
    if emission is not None:
        setv('Emission Color', emission)
        setv('Emission Strength', emission_strength)
    if alpha < 0.999:
        try:
            mat.surface_render_method = 'BLENDED'
        except Exception:
            pass
    return mat, nt, bsdf


def carbon_material(name):
    mat, nt, bsdf = principled(name, base=(0.010, 0.011, 0.014, 1), metallic=0.16, roughness=0.31,
                               coat=0.55, coat_rough=0.055)
    tc = nt.nodes.new('ShaderNodeTexCoord'); tc.location = (-1100, 0)
    mapping = nt.nodes.new('ShaderNodeMapping'); mapping.location = (-900, 0)
    # 2x2 twill tow size ~2 cm (scale 48 on metre object coordinates) so the
    # weave reads as fine carbon fibre on renders instead of blocky checks.
    mapping.inputs['Scale'].default_value = (48.0, 48.0, 48.0)
    mapping.inputs['Rotation'].default_value = (0.28, 0.18, 0.62)
    nt.links.new(tc.outputs['Object'], mapping.inputs['Vector'])
    # Two crossing tow bands give a readable 2x2 twill impression.
    wave_a = nt.nodes.new('ShaderNodeTexWave'); wave_a.location = (-650, 160)
    wave_a.wave_type = 'BANDS'; wave_a.bands_direction = 'X'
    wave_a.inputs['Scale'].default_value = 1.0
    wave_a.inputs['Distortion'].default_value = 0.0
    wave_b = nt.nodes.new('ShaderNodeTexWave'); wave_b.location = (-650, -160)
    wave_b.wave_type = 'BANDS'; wave_b.bands_direction = 'Y'
    wave_b.inputs['Scale'].default_value = 1.0
    wave_b.inputs['Distortion'].default_value = 0.0
    nt.links.new(mapping.outputs['Vector'], wave_a.inputs['Vector'])
    nt.links.new(mapping.outputs['Vector'], wave_b.inputs['Vector'])
    checker = nt.nodes.new('ShaderNodeTexChecker'); checker.location = (-650, 0)
    checker.inputs['Scale'].default_value = 1.0
    checker.inputs['Color1'].default_value = (1, 1, 1, 1)
    checker.inputs['Color2'].default_value = (0, 0, 0, 1)
    nt.links.new(mapping.outputs['Vector'], checker.inputs['Vector'])
    mix = nt.nodes.new('ShaderNodeMix'); mix.location = (-380, 0)
    mix.data_type = 'FLOAT'
    nt.links.new(checker.outputs['Fac'], mix.inputs['Factor'])
    nt.links.new(wave_a.outputs['Fac'], mix.inputs['A'])
    nt.links.new(wave_b.outputs['Fac'], mix.inputs['B'])
    ramp = nt.nodes.new('ShaderNodeValToRGB'); ramp.location = (-180, -240)
    ramp.color_ramp.elements[0].color = (0.004, 0.005, 0.008, 1)
    ramp.color_ramp.elements[1].color = (0.026, 0.030, 0.038, 1)
    nt.links.new(mix.outputs['Result'], ramp.inputs['Fac'])
    nt.links.new(ramp.outputs['Color'], bsdf.inputs['Base Color'])
    bump = nt.nodes.new('ShaderNodeBump'); bump.location = (-180, 240)
    bump.inputs['Strength'].default_value = 0.10
    bump.inputs['Distance'].default_value = 0.0025
    nt.links.new(mix.outputs['Result'], bump.inputs['Height'])
    nt.links.new(bump.outputs['Normal'], bsdf.inputs['Normal'])
    return mat


def paint_material(name):
    mat, nt, bsdf = principled(name, base=PAINT, metallic=0.34, roughness=0.185, coat=1.0,
                               coat_rough=0.022)
    # Subtle metallic flake sparkle in the base coat.
    tc = nt.nodes.new('ShaderNodeTexCoord'); tc.location = (-900, 0)
    noise = nt.nodes.new('ShaderNodeTexNoise'); noise.location = (-680, 0)
    noise.inputs['Scale'].default_value = 420.0
    noise.inputs['Detail'].default_value = 2.0
    nt.links.new(tc.outputs['Object'], noise.inputs['Vector'])
    ramp = nt.nodes.new('ShaderNodeValToRGB'); ramp.location = (-460, 0)
    ramp.color_ramp.elements[0].position = 0.62
    ramp.color_ramp.elements[1].position = 0.72
    ramp.color_ramp.elements[0].color = (0, 0, 0, 1)
    ramp.color_ramp.elements[1].color = (1, 1, 1, 1)
    nt.links.new(noise.outputs['Fac'], ramp.inputs['Fac'])
    mix = nt.nodes.new('ShaderNodeMix'); mix.location = (-230, 0); mix.label = 'Flake overlay'
    mix.data_type = 'RGBA'
    mix.blend_type = 'ADD'
    mix.inputs['Factor'].default_value = 0.065
    mix.inputs['A'].default_value = PAINT
    mix.inputs['B'].default_value = (1.0, 0.78, 0.30, 1)
    nt.links.new(ramp.outputs['Color'], mix.inputs['Factor'])
    nt.links.new(mix.outputs['Result'], bsdf.inputs['Base Color'])
    return mat


def setup_materials():
    paint_material('Paint')
    carbon_material('Carbon')
    principled('Inlet', (0.003, 0.003, 0.004, 1), roughness=0.86, specular=0.25)
    principled('Glass', (0.012, 0.028, 0.046, 1), roughness=0.02, alpha=0.55, coat=1.0,
               coat_rough=0.01, ior=1.52, specular=0.95)
    principled('Ivory', (0.90, 0.88, 0.83, 1), roughness=0.28, coat=0.3)
    principled('Alloy', (0.60, 0.63, 0.67, 1), metallic=1.0, roughness=0.30)
    principled('Rubber', (0.016, 0.017, 0.019, 1), roughness=0.78, specular=0.32)
    principled('Red', (0.85, 0.015, 0.006, 1), roughness=0.15, emission=(1.0, 0.03, 0.008, 1),
               emission_strength=0.55, coat=0.5)
    principled('WhiteLED', (0.82, 0.93, 1.0, 1), roughness=0.12,
               emission=(0.82, 0.93, 1.0, 1), emission_strength=6.0, coat=0.4)
    principled('Bronze', (0.55, 0.36, 0.16, 1), metallic=1.0, roughness=0.26)
    principled('Decal', (0.008, 0.023, 0.041, 1), metallic=0.5, roughness=0.24, coat=0.7)
    principled('Smoked', (0.006, 0.007, 0.010, 1), roughness=0.17, coat=0.85, coat_rough=0.035)
    principled('TailLens', (0.24, 0.004, 0.006, 1), metallic=0.25, roughness=0.13, coat=0.9,
               emission=(0.6, 0.01, 0.01, 1), emission_strength=0.09)
    principled('Gunmetal', (0.045, 0.050, 0.060, 1), metallic=1.0, roughness=0.28)
    principled('Ceramic', (0.036, 0.039, 0.045, 1), metallic=0.58, roughness=0.40, coat=0.10,
               coat_rough=0.12)
    principled('Stripe', (0.095, 0.100, 0.110, 1), metallic=0.30, roughness=0.36, coat=0.45,
               coat_rough=0.09)
    principled('Flame', (1.0, 0.30, 0.01, 1), roughness=0.22, emission=(1.0, 0.3, 0.01, 1),
               emission_strength=0.5)
    principled('Mesh', (0.02, 0.024, 0.028, 1), metallic=0.8, roughness=0.42)
    principled('Caliper', (1.0, 0.47, 0.018, 1), metallic=0.30, roughness=0.24, coat=0.6,
               coat_rough=0.05)
    principled('TailBrake', (0.9, 0.02, 0.005, 1), roughness=0.15,
               emission=(1.0, 0.02, 0.005, 1), emission_strength=0.45, coat=0.5)


def setup_studio():
    scene = bpy.context.scene
    world = bpy.data.worlds.get('StudioWorld') or bpy.data.worlds.new('StudioWorld')
    scene.world = world
    world.use_nodes = True
    nt = world.node_tree
    nt.nodes.clear()
    out = nt.nodes.new('ShaderNodeOutputWorld'); out.location = (300, 0)
    bg = nt.nodes.new('ShaderNodeBackground'); bg.location = (80, 0)
    grad = nt.nodes.new('ShaderNodeTexGradient'); grad.location = (-520, 0)
    grad.gradient_type = 'EASING'
    tc = nt.nodes.new('ShaderNodeTexCoord'); tc.location = (-760, 0)
    mapping = nt.nodes.new('ShaderNodeMapping'); mapping.location = (-660, -180)
    mapping.inputs['Rotation'].default_value = (math.radians(-90), 0, 0)
    nt.links.new(tc.outputs['Generated'], mapping.inputs['Vector'])
    nt.links.new(mapping.outputs['Vector'], grad.inputs['Vector'])
    ramp = nt.nodes.new('ShaderNodeValToRGB'); ramp.location = (-300, 0)
    ramp.color_ramp.elements[0].color = (0.030, 0.040, 0.055, 1)
    ramp.color_ramp.elements[1].color = (0.50, 0.62, 0.80, 1)
    e = ramp.color_ramp.elements.new(0.52)
    e.color = (0.20, 0.24, 0.30, 1)
    nt.links.new(grad.outputs['Fac'], ramp.inputs['Fac'])
    nt.links.new(ramp.outputs['Color'], bg.inputs['Color'])
    bg.inputs['Strength'].default_value = 0.55
    nt.links.new(bg.outputs['Background'], out.inputs['Surface'])

    # Ground plane.
    bpy.ops.mesh.primitive_plane_add(size=80, location=(0, 0, -0.5))
    floor = bpy.context.active_object
    floor.name = 'Studio_Floor'
    fm = bpy.data.materials.get('Studio_FloorMat') or bpy.data.materials.new('Studio_FloorMat')
    fm.use_nodes = True
    fnt = fm.node_tree; fnt.nodes.clear()
    fo = fnt.nodes.new('ShaderNodeOutputMaterial')
    fb = fnt.nodes.new('ShaderNodeBsdfPrincipled')
    fb.inputs['Base Color'].default_value = (0.035, 0.038, 0.043, 1)
    fb.inputs['Roughness'].default_value = 0.34
    fb.inputs['Specular IOR Level'].default_value = 0.45
    fnt.links.new(fb.outputs['BSDF'], fo.inputs['Surface'])
    floor.data.materials.append(fm)

    def area(name, loc, energy, size, color=(1, 1, 1), size_y=None):
        data = bpy.data.lights.new(name, 'AREA')
        data.energy = energy
        data.color = color
        data.shape = 'RECTANGLE' if size_y else 'SQUARE'
        data.size = size
        if size_y:
            data.size_y = size_y
        ob = bpy.data.objects.new(name, data)
        bpy.context.scene.collection.objects.link(ob)
        ob['studio_loc'] = list(loc)
        ob.location = loc
        direction = Vector((0.0, 0.0, 0.25)) - Vector(loc)
        ob.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
        return ob

    # Big overhead softbox for the long studio reflection on paint.
    area('Studio_Key', (1.2, 1.5, 4.6), 1000, 5.0, (1.0, 0.97, 0.93), 2.6)
    area('Studio_Fill', (0.5, 5.0, 2.0), 380, 4.5, (0.86, 0.92, 1.0), 2.2)
    area('Studio_Rim', (-4.0, -3.0, 2.6), 700, 3.5, (1.0, 0.98, 0.95), 2.0)
    area('Studio_Front', (5.5, 0.0, 1.6), 340, 2.4, (1.0, 1.0, 1.0), 1.6)


VIEWS = {
    # name: (location, target, ortho_scale or None, lens, up_hint)
    'left':  ((0.05, 9.0, 0.21), (0.05, 0.0, 0.21), 5.55, None, 'Z'),
    'right': ((0.05, -9.0, 0.21), (0.05, 0.0, 0.21), 5.55, None, 'Z'),
    'front': ((9.0, 0.0, 0.21), (0.0, 0.0, 0.21), 3.35, None, 'Z'),
    'rear':  ((-9.0, 0.0, 0.21), (0.0, 0.0, 0.21), 3.35, None, 'Z'),
    'top':   ((0.05, 0.0, 9.0), (0.05, 0.0, 0.0), 5.55, None, 'TOP'),
    'front34': ((5.3, 4.0, 1.65), (0.25, 0.0, 0.12), None, 58, 'Z'),
    'rear34': ((-5.4, 3.9, 1.65), (-0.25, 0.0, 0.16), None, 58, 'Z'),
    'rear34_right': ((-5.4, -3.9, 1.65), (-0.25, 0.0, 0.16), None, 58, 'Z'),
    'wheel': ((2.85, 2.25, 0.15), (1.55, 0.88, -0.15), None, 78, 'Z'),
    'wheel_rear': ((-1.25, 1.75, 0.10), (-1.45, 0.88, -0.15), None, 78, 'Z'),
    'wing': ((-3.9, 1.8, 0.95), (-2.25, 0.0, 0.60), None, 70, 'Z'),
    'low_front': ((3.6, 2.4, 0.17), (2.1, 0.0, 0.05), None, 46, 'Z'),
    'low_rear': ((-3.8, 2.2, 0.22), (-2.15, 0.0, 0.10), None, 48, 'Z'),
    'front_detail': ((4.3, 1.5, 0.45), (2.35, 0.0, -0.10), None, 62, 'Z'),
    'rear_detail': ((-4.3, 1.2, 0.55), (-2.30, 0.0, 0.02), None, 58, 'Z'),
    'caliper': ((2.35, 2.05, -0.10), (1.42, 0.91, -0.14), None, 92, 'Z'),
}


def setup_camera(name):
    loc, target, ortho_scale, lens, up = VIEWS[name]
    cam_data = bpy.data.cameras.new('Studio_Cam_' + name)
    cam = bpy.data.objects.new('Studio_Cam_' + name, cam_data)
    bpy.context.scene.collection.objects.link(cam)
    cam.location = loc
    if ortho_scale is not None:
        cam_data.type = 'ORTHO'
        cam_data.ortho_scale = ortho_scale
    else:
        cam_data.type = 'PERSP'
        cam_data.lens = lens
    cam_data.clip_start = 0.05
    cam_data.clip_end = 200.0
    direction = Vector(target) - Vector(loc)
    if up == 'TOP':
        cam.rotation_euler = (0.0, 0.0, math.radians(90))
    else:
        cam.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
    bpy.context.scene.camera = cam
    return cam


def render_views():
    scene = bpy.context.scene
    scene.render.engine = 'CYCLES'
    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 8
    scene.cycles.glossy_bounces = 4
    scene.cycles.transmission_bounces = 8
    scene.cycles.transparent_max_bounces = 8
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = 'PNG'
    scene.render.image_settings.color_mode = 'RGB'
    scene.render.image_settings.compression = 60
    scene.render.resolution_x = args.resx
    scene.render.resolution_y = args.resy
    scene.render.resolution_percentage = 100
    try:
        scene.view_settings.view_transform = 'Khronos PBR Neutral'
        scene.view_settings.look = 'None'
    except Exception:
        try:
            scene.view_settings.view_transform = 'AgX'
            scene.view_settings.look = 'AgX - Punchy'
        except Exception:
            pass
    scene.view_settings.exposure = -0.12

    prefs = bpy.context.preferences.addons['cycles'].preferences
    device_use = args.device
    if device_use == 'AUTO':
        device_use = 'OPTIX'
    try:
        prefs.get_devices()
        available = {d.type for d in prefs.devices}
        if device_use not in available:
            device_use = 'CUDA' if 'CUDA' in available else 'CPU'
        if device_use != 'CPU':
            prefs.compute_device_type = device_use
            prefs.get_devices()
            for d in prefs.devices:
                d.use = (d.type == device_use)
            scene.cycles.device = 'GPU'
        else:
            scene.cycles.device = 'CPU'
    except Exception as exc:
        print('GPU setup fallback to CPU:', exc)
        scene.cycles.device = 'CPU'

    outdir = Path(args.outdir)
    if not outdir.is_absolute():
        outdir = Path(__file__).resolve().parents[2] / outdir
    outdir.mkdir(parents=True, exist_ok=True)
    names = list(VIEWS) if args.views == 'all' else [v.strip() for v in args.views.split(',') if v.strip()]
    for name in names:
        if name not in VIEWS:
            raise ValueError('Unknown view: ' + name)
        for o in list(bpy.data.objects):
            if o.name.startswith('Studio_Cam_'):
                bpy.data.objects.remove(o, do_unlink=True)
        # Mirror the studio lighting across the car's centre plane for
        # right-hand views so both profiles are lit identically.
        mirror = name in ('right', 'rear34_right')
        for o in bpy.data.objects:
            if o.type == 'LIGHT' and o.name.startswith('Studio_') and 'studio_loc' in o:
                loc = Vector(o['studio_loc'])
                if mirror:
                    loc.y = -loc.y
                o.location = loc
                direction = Vector((0.0, 0.0, 0.25)) - loc
                o.rotation_euler = direction.to_track_quat('-Z', 'Y').to_euler()
        setup_camera(name)
        scene.render.filepath = str(outdir / f'{args.prefix}_{name}.png')
        bpy.ops.render.render(write_still=True)
        print('RENDERED', scene.render.filepath)


clear_studio()
setup_materials()
setup_studio()
render_views()
