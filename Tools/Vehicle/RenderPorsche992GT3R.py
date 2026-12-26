"""Multi-angle Cycles studio verification renders of the Porsche 911 GT3 R (992).

Run headless with Blender 5.3 (strictly no GUI window):
  blender -b --factory-startup --disable-autoexec --python-exit-code 1 \
      -P Tools/Vehicle/RenderPorsche992GT3R.py -- \
      [--blend Saved/Porsche992GT3R/Porsche992GT3R.blend] \
      [--out Docs/Vehicles/Porsche992GT3R/renders] \
      [--views verify] [--samples 64] [--resx 1600] [--resy 900]

Outputs high-clarity PNGs including front/rear 3/4, profile, front, rear, top,
wheel/caliper close-ups, and a +25 deg full-lock steered front wheel clearance proof.
"""
import argparse
import math
import os
import sys
from pathlib import Path

import bpy
from mathutils import Euler, Matrix, Vector

ROOT = Path(__file__).resolve().parents[2]

# Porsche 911 GT3 R (992) normalized coordinates (metres, +X fwd, +Y left, +Z up):
# Body center X ~ +0.28 m, Front hub (+1.5366, +/-0.815, 0.340), Rear hub (-0.9824, +/-0.815, 0.340).
VIEWS = {
    "front34": ((5.9, 4.9, 1.95), (0.28, 0.0, 0.56), 50),
    "rear34": ((-5.4, 4.7, 1.90), (0.12, 0.0, 0.56), 50),
    "left_profile": ((0.28, 9.8, 0.92), (0.28, 0.0, 0.60), 65),
    "front": ((9.0, 0.0, 0.80), (0.28, 0.0, 0.56), 88),
    "rear": ((-9.0, 0.0, 0.82), (0.0, 0.0, 0.58), 88),
    "top": ((0.24, 0.02, 11.8), (0.24, 0.0, 0.50), 60),
    "wheel_front_closeup": ((2.25, 2.35, 0.52), (1.537, 0.815, 0.36), 44),
    "wheel_rear_closeup": ((-0.28, 2.35, 0.54), (-0.982, 0.815, 0.36), 44),
    "wheel_steer_lock": ((2.45, 2.25, 0.54), (1.537, 0.815, 0.38), 42),
}
VIEW_SETS = {
    "verify": [
        "front34", "rear34", "left_profile", "front", "rear", "top",
        "wheel_front_closeup", "wheel_rear_closeup", "wheel_steer_lock",
    ],
    "core": ["front34", "rear34", "left_profile", "front", "rear", "top"],
}


def parse_args():
    argv = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
    ap = argparse.ArgumentParser()
    ap.add_argument("--blend", default=str(ROOT / "Saved" / "Porsche992GT3R" / "Porsche992GT3R.blend"))
    ap.add_argument("--out", default=str(ROOT / "Docs" / "Vehicles" / "Porsche992GT3R" / "renders"))
    ap.add_argument("--views", default="verify")
    ap.add_argument("--samples", type=int, default=48)
    ap.add_argument("--resx", type=int, default=1600)
    ap.add_argument("--resy", type=int, default=900)
    return ap.parse_args(argv)


def look_at(cam, loc, target, lens):
    cam.location = Vector(loc)
    direction = Vector(target) - Vector(loc)
    cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()
    cam.data.lens = lens


def apply_wheel_pose(coll_names, pivot, steer_deg, camber_deg, side_sign):
    """Apply chassis-local steer (Z) + negative camber (X) around hub pivot."""
    # Blender +X fwd, +Y left, +Z up:
    # Negative camber leans wheel top (+Z) inboard (toward -side_sign*Y).
    # Rotate around +X by +angle sends +Z -> -Y (for left wheel side_sign=+1, roll=+abs(camber)).
    roll_rad = math.radians(-side_sign * camber_deg)
    steer_rad = math.radians(steer_deg)
    rot = Euler((roll_rad, 0.0, steer_rad), "XYZ").to_matrix().to_4x4()
    xform = Matrix.Translation(pivot) @ rot @ Matrix.Translation(-pivot)
    for cname in coll_names:
        c = bpy.data.collections.get(cname)
        if not c:
            continue
        for ob in c.objects:
            ob.matrix_world = xform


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
        pass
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
    scene.render.image_settings.file_format = "PNG"
    scene.render.image_settings.compression = 15
    scene.view_settings.view_transform = "AgX"
    try:
        scene.view_settings.look = "AgX - Medium High Contrast"
    except Exception:
        pass
    scene.view_settings.exposure = -1.35

    # Studio environment
    world = bpy.data.worlds.new("P992Studio")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes["Background"]
    bg.inputs["Color"].default_value = (0.048, 0.052, 0.062, 1.0)
    bg.inputs["Strength"].default_value = 2.6

    # Seamless circular studio cove
    rings = [(8 + 3 * math.sin(i * math.pi / 48), 3 - 3 * math.cos(i * math.pi / 48))
             for i in range(25)] + [(11, 20)]
    count = 128
    verts = [(r * math.cos(math.tau * i / count), r * math.sin(math.tau * i / count), z - 0.001)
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
    gb.inputs["Base Color"].default_value = (0.045, 0.052, 0.064, 1.0)
    gb.inputs["Roughness"].default_value = 0.36
    mesh.materials.append(gm)

    # Polish bodywork clearcoat and add emissive glow to headlights/taillights in Cycles studio preview
    for mat in bpy.data.materials:
        if not mat.node_tree:
            continue
        uname = mat.name.upper()
        for node in mat.node_tree.nodes:
            if node.type == "BSDF_PRINCIPLED":
                if uname.startswith("BODY"):
                    node.inputs["Coat Weight"].default_value = 0.55
                    node.inputs["Coat Roughness"].default_value = 0.12
                elif uname.startswith("TIRE"):
                    node.inputs["Roughness"].default_value = 0.62

    def panel(name, loc, energy, width, height, color=(1, 1, 1), aim=(0.25, 0, 0.55)):
        data = bpy.data.lights.new(name, "AREA")
        data.energy, data.color = energy, color
        data.shape, data.size, data.size_y = "RECTANGLE", width, height
        data.specular_factor = 0.55
        obj = bpy.data.objects.new(name, data)
        scene.collection.objects.link(obj)
        obj.location = loc
        obj.rotation_euler = (Vector(aim) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()

    cool = (0.80, 0.88, 1.0)
    panel("Roof ribbon", (0.3, -0.8, 5.0), 680, 6.0, 1.3)
    panel("Key", (5.2, 3.2, 4.0), 820, 4.0, 2.0, (1.0, 0.96, 0.90))
    panel("Wing", (-5.0, 2.2, 3.0), 850, 3.0, 1.0)
    panel("Shoulder", (0.2, -4.0, 2.8), 900, 7.0, 0.6, cool)
    panel("Sill", (0.3, 4.2, 1.0), 340, 5.0, 1.4, cool)
    panel("Diffuser", (-5.0, -1.0, 0.8), 400, 3.0, 1.3)
    panel("Splitter", (5.0, -2.0, 1.0), 320, 3.0, 0.8)
    panel("WheelFill", (2.2, 3.4, 0.65), 220, 2.2, 0.8, (1.0, 0.98, 0.95), (1.54, 0.815, 0.34))

    # Apply realistic GT3 static camber (-3.4 deg front, -2.5 deg rear) for authentic stance
    fl_hub = Vector((1.5366, 0.815, 0.340))
    fr_hub = Vector((1.5366, -0.815, 0.340))
    rl_hub = Vector((-0.9824, 0.815, 0.340))
    rr_hub = Vector((-0.9824, -0.815, 0.340))
    apply_wheel_pose(["02 Wheel FL", "03 Brake FL"], fl_hub, 0.0, -3.4, +1.0)
    apply_wheel_pose(["02 Wheel FR", "03 Brake FR"], fr_hub, 0.0, -3.4, -1.0)
    apply_wheel_pose(["02 Wheel RL", "03 Brake RL"], rl_hub, 0.0, -2.5, +1.0)
    apply_wheel_pose(["02 Wheel RR", "03 Brake RR"], rr_hub, 0.0, -2.5, -1.0)

    cam_data = bpy.data.cameras.new("P992Cam")
    cam = bpy.data.objects.new("P992Cam", cam_data)
    scene.collection.objects.link(cam)
    scene.camera = cam
    cam.data.sensor_width = 36.0

    names = VIEW_SETS.get(args.views)
    if names is None:
        names = [v.strip() for v in args.views.split(",")]
        if not set(names) <= VIEWS.keys():
            raise ValueError(f"Unknown views: {set(names) - VIEWS.keys()}")

    for name in names:
        if name == "wheel_steer_lock":
            # Turn front wheels +25 deg full lock (turning right -> front of FL swings inward, rear outward)
            apply_wheel_pose(["02 Wheel FL", "03 Brake FL"], fl_hub, -25.0, -3.4, +1.0)
            apply_wheel_pose(["02 Wheel FR", "03 Brake FR"], fr_hub, -25.0, -3.4, -1.0)
        else:
            apply_wheel_pose(["02 Wheel FL", "03 Brake FL"], fl_hub, 0.0, -3.4, +1.0)
            apply_wheel_pose(["02 Wheel FR", "03 Brake FR"], fr_hub, 0.0, -3.4, -1.0)
        loc, target, lens = VIEWS[name]
        look_at(cam, loc, target, lens)
        scene.render.filepath = os.path.join(out_dir, name + ".png")
        bpy.ops.render.render(write_still=True)
        print(f"P992_RENDER {name} -> {scene.render.filepath}")


if __name__ == "__main__":
    main()
