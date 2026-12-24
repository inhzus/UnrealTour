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
    "front34": ((6.0, 5.2, 2.1), (0.35, 0.0, 0.55), 58),
    "rear34": ((-5.6, 5.0, 2.0), (0.10, 0.0, 0.55), 58),
    "left_profile": ((0.35, 10.2, 1.0), (0.35, 0.0, 0.62), 65),
    "right_profile": ((0.35, -10.2, 1.0), (0.35, 0.0, 0.62), 65),
    "front": ((9.4, 0.0, 0.85), (0.35, 0.0, 0.58), 75),
    "rear": ((-9.3, 0.0, 0.85), (-0.10, 0.0, 0.58), 75),
    "top": ((0.35, 0.02, 12.0), (0.35, 0.0, 0.50), 60),
    "low_front": ((6.8, 1.8, 0.55), (1.0, 0.0, 0.45), 62),
    "low_rear": ((-6.0, -2.1, 0.60), (-1.0, 0.0, 0.45), 62),
    "wheel_front": ((2.35, 2.45, 0.55), (1.537, 0.80, 0.34), 85),
    "wheel_rear": ((-0.35, 2.35, 0.60), (-1.113, 0.80, 0.34), 85),
    "caliper": ((2.15, 2.25, 0.50), (1.50, 0.80, 0.31), 120),
    "wing": ((-3.6, 1.8, 1.9), (-1.6, 0.0, 1.02), 75),
    "rear_detail": ((-4.3, 0.0, 0.75), (-1.85, 0.0, 0.45), 70),
    "front_detail": ((4.4, 1.0, 0.80), (1.9, 0.0, 0.50), 70),
    "roof_side": ((0.3, 4.4, 2.3), (0.1, 0.0, 0.72), 80),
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
    scene.cycles.device = "CPU"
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
    scene.render.image_settings.quality = 92
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = 0.65

    # World: soft dark grey studio gradient
    world = bpy.data.worlds.new("GT3Studio")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (0.045, 0.05, 0.06, 1.0)
    bg.inputs["Strength"].default_value = 0.75

    # Studio floor
    bpy.ops.mesh.primitive_plane_add(size=60.0, location=(0.0, 0.0, -0.004))
    ground = bpy.context.object
    ground.name = "StudioFloor"
    gm = bpy.data.materials.new("StudioFloorMat")
    gm.use_nodes = True
    gb = gm.node_tree.nodes["Principled BSDF"]
    gb.inputs["Base Color"].default_value = (0.035, 0.037, 0.041, 1.0)
    gb.inputs["Roughness"].default_value = 0.32
    ground.data.materials.append(gm)

    def add_area(name, loc, rot_deg, energy, size, color=(1.0, 1.0, 1.0)):
        data = bpy.data.lights.new(name, "AREA")
        data.energy = energy
        data.size = size
        data.color = color
        obj = bpy.data.objects.new(name, data)
        scene.collection.objects.link(obj)
        obj.location = loc
        obj.rotation_euler = [math.radians(a) for a in rot_deg]
        return obj

    # Large soft boxes: key front-left, fill right, rim behind, overhead, low bounce
    add_area("KeyLight", (4.8, 5.6, 6.8), (-48, 0, 140), 2600, 6.0, (1.0, 0.98, 0.95))
    add_area("FillLight", (1.5, -6.2, 4.2), (-55, 0, -15), 1300, 6.0, (0.86, 0.91, 1.0))
    add_area("RimLight", (-6.5, 2.8, 5.0), (-55, 0, 250), 2200, 5.0, (1.0, 0.97, 0.94))
    add_area("TopLight", (0.3, 0.0, 8.2), (0, 0, 0), 1500, 7.0)
    add_area("RearLight", (-5.5, -3.5, 3.2), (-65, 0, -140), 900, 4.0, (0.9, 0.94, 1.0))
    add_area("FrontBounce", (6.5, 0.0, 1.2), (-80, 0, 90), 450, 3.0)

    cam_data = bpy.data.cameras.new("GT3Cam")
    cam = bpy.data.objects.new("GT3Cam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.data.sensor_width = 36.0

    names = view_sets = VIEW_SETS.get(args.views, None)
    if view_sets is None:
        names = [v.strip() for v in args.views.split(",") if v.strip() in VIEWS]
    for name in names:
        loc, target, lens = VIEWS[name]
        look_at(cam, loc, target, lens)
        scene.render.filepath = os.path.join(out_dir, name + ".jpg")
        bpy.ops.render.render(write_still=True)
        print(f"GT3_RENDER {name} -> {scene.render.filepath}")


if __name__ == "__main__":
    main()
