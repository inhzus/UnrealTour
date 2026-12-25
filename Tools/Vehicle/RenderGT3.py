"""Studio renders of the processed Lamborghini Huracan GT3 (GT3.blend).

Run headless with Blender 5.3:
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/RenderGT3.py -- [--blend Saved/GT3Vehicle/GT3.blend] \
      [--out Saved/GT3Vehicle/renders] [--views all] [--samples 64] [--resx 1600] [--resy 900]

Uses the processed source PBR materials (BODY/CHASSIS/GLASS/INTERIOR/TIRE/WHEEL)
saved in Saved/GT3Vehicle/GT3.blend. Outputs JPEGs named <view>.jpg.
"""
import argparse
import math
import os
import sys
from pathlib import Path

import bpy
from mathutils import Vector

ROOT = Path(__file__).resolve().parents[2]

# Camera views: name -> (location, look-at target, focal length mm)
VIEWS = {
    "front34": ((6.0, 5.2, 2.1), (0.35, 0.0, 0.55), 49),
    "rear34": ((-5.6, 5.0, 2.0), (0.10, 0.0, 0.55), 49),
    "left_profile": ((0.35, 10.2, 1.0), (0.35, 0.0, 0.62), 65),
    "right_profile": ((0.35, -10.2, 1.0), (0.35, 0.0, 0.62), 65),
    "front": ((9.4, 0.0, 0.85), (0.35, 0.0, 0.58), 88),
    "rear": ((-9.3, 0.0, 0.85), (-0.10, 0.0, 0.58), 88),
    "top": ((0.35, 0.02, 12.0), (0.35, 0.0, 0.50), 60),
    "low_front": ((6.8, 1.8, 0.55), (1.0, 0.0, 0.55), 49),
    "low_rear": ((-6.0, -2.1, 0.60), (-1.0, 0.0, 0.55), 49),
    "wheel_front": ((2.35, 2.45, 0.55), (1.537, 0.80, 0.34), 40),
    "wheel_rear": ((-0.35, 2.35, 0.60), (-1.113, 0.80, 0.34), 40),
    "caliper": ((2.15, 2.25, 0.50), (1.50, 0.80, 0.31), 77),
    "wing": ((-3.6, 1.8, 1.9), (-1.6, 0.0, 1.02), 38),
    "rear_detail": ((-4.3, 0.0, 0.75), (-1.85, 0.0, 0.54), 41),
    "front_detail": ((4.4, 1.0, 0.80), (1.9, 0.0, 0.50), 45),
    "roof_side": ((0.3, 4.4, 2.3), (0.1, 0.0, 0.72), 61),
}
VIEW_SETS = {
    "all": list(VIEWS.keys()),
    "core": ["front34", "rear34", "left_profile", "right_profile", "front", "rear", "top"],
    "details": ["low_front", "low_rear", "wheel_front", "wheel_rear", "caliper", "wing", "rear_detail", "front_detail", "roof_side"],
}


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", default=str(ROOT / "Saved" / "GT3Vehicle" / "GT3.blend"))
    ap.add_argument("--out", default=str(ROOT / "Saved" / "GT3Vehicle" / "renders"))
    ap.add_argument("--views", default="all")
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--resx", type=int, default=1600)
    ap.add_argument("--resy", type=int, default=900)
    return ap.parse_args(argv)


def look_at(cam, loc, target, lens):
    cam.location = Vector(loc)
    direction = Vector(target) - Vector(loc)
    cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    cam.data.lens = lens


def main():
    args = parse_args()
    out_dir = os.path.abspath(args.out)
    os.makedirs(out_dir, exist_ok=True)
    bpy.ops.wm.open_mainfile(filepath=os.path.abspath(args.blend))
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    prefs = bpy.context.preferences.addons["cycles"].preferences
    scene.cycles.device = "CPU"
    try:
        prefs.compute_device_type = "OPTIX"
        prefs.refresh_devices()
        for device in prefs.devices:
            device.use = device.type == "OPTIX"
            if device.use:
                scene.cycles.device = "GPU"
    except TypeError:
        pass  # CPU fallback on non-NVIDIA hosts
    scene.render.use_persistent_data = True
    scene.cycles.samples = args.samples
    scene.cycles.use_denoising = True
    scene.cycles.max_bounces = 6
    scene.cycles.transmission_bounces = 6
    scene.cycles.transparent_max_bounces = 8
    scene.render.resolution_x = args.resx
    scene.render.resolution_y = args.resy
    scene.render.resolution_percentage = 100
    scene.render.film_transparent = False
    scene.render.image_settings.file_format = "JPEG"
    scene.render.image_settings.quality = 97
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = -1.45

    # World: soft dark grey studio gradient
    world = bpy.data.worlds.new("GT3Studio")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (0.045, 0.05, 0.06, 1.0)
    bg.inputs["Strength"].default_value = 2.5

    # Seamless circular cove for every azimuth. Inward normals on the sweep.
    rings = [(8 + 3 * math.sin(i * math.pi / 48), 3 - 3 * math.cos(i * math.pi / 48))
             for i in range(25)] + [(11, 20)]
    count = 128
    verts = [(r * math.cos(math.tau * i / count), r * math.sin(math.tau * i / count), z - .001)
             for r, z in rings for i in range(count)]
    faces = [tuple(range(count))]
    for row in range(len(rings) - 1):
        for i in range(count):
            a, b = row * count + i, row * count + (i + 1) % count
            faces.append((b, a, a + count, b + count))
    mesh = bpy.data.meshes.new("Cove")
    mesh.from_pydata(verts, [], faces)
    for poly in mesh.polygons:
        poly.use_smooth = True
    ground = bpy.data.objects.new("Cove", mesh)
    scene.collection.objects.link(ground)
    gm = bpy.data.materials.new("Graphite")
    gm.use_nodes = True
    gb = gm.node_tree.nodes["Principled BSDF"]
    gb.inputs["Base Color"].default_value = (.043, .051, .064, 1)
    gb.inputs["Roughness"].default_value = .37
    mesh.materials.append(gm)

    for mat in bpy.data.materials:
        if not mat.node_tree or not mat.name.upper().startswith("BODY"):
            continue
        for node in mat.node_tree.nodes:
            if node.type == "BSDF_PRINCIPLED":
                node.inputs["Coat Weight"].default_value = .38
                node.inputs["Coat Roughness"].default_value = .19

    def panel(name, loc, energy, width, height, color=(1, 1, 1), aim=(0, 0, .5)):
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.color = energy, color
        data.shape, data.size, data.size_y = "RECTANGLE", width, height
        data.specular_factor = .55
        obj = bpy.data.objects.new(name, data)
        scene.collection.objects.link(obj)
        obj.location = loc
        obj.rotation_euler = (Vector(aim) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()

    cool = (.78, .87, 1)
    panel("Roof ribbon", (.4, -1, 5), 650, 6, 1.3)
    panel("Key", (5, 3, 4), 760, 4, 2, (1, .95, .88))
    panel("Wing", (-5, 2, 3), 850, 3, 1)
    panel("Shoulder", (0, -4, 2.8), 900, 7, .6, cool)
    panel("Sill", (0, 4, 1), 270, 5, 1.4, cool)
    panel("Diffuser", (-5, -1, .8), 370, 3, 1.3)
    panel("Splitter", (5, -2, 1), 290, 3, .8)
    panel("Sweep", (0, 0, 5), 380, 5, 3, cool, (-6, -6, 2))

    cam_data = bpy.data.cameras.new("GT3Cam")
    cam = bpy.data.objects.new("GT3Cam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.data.sensor_width = 36.0

    names = VIEW_SETS.get(args.views)
    if names is None:
        names = [v.strip() for v in args.views.split(",")]
        if not set(names) <= VIEWS.keys():
            raise ValueError(f"Unknown views: {set(names) - VIEWS.keys()}")
    for name in names:
        loc, target, lens = VIEWS[name]
        look_at(cam, loc, target, lens)
        scene.render.filepath = os.path.join(out_dir, name + ".jpg")
        bpy.ops.render.render(write_still=True)
        print(f"GT3_RENDER {name} -> {scene.render.filepath}")


if __name__ == "__main__":
    main()
