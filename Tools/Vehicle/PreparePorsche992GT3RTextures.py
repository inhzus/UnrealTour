"""Prepare UE-ready PBR textures + synthesized headlight/taillight emissive maps
for the Porsche 911 GT3 R (992).

Source: Saved/Porsche992GT3R/source/textures + Saved/Porsche992GT3R/Porsche992GT3R.blend
Output: Saved/Porsche992GT3R/textures_ue/T_Porsche992GT3R_<Material>_<Map>.png

Run headless with Blender 5.3:
  blender -b --factory-startup --python-exit-code 1 \
      -P Tools/Vehicle/PreparePorsche992GT3RTextures.py
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "Porsche992GT3R" / "source" / "textures"
BLEND_PATH = ROOT / "Saved" / "Porsche992GT3R" / "Porsche992GT3R.blend"
OUT_DIR = ROOT / "Saved" / "Porsche992GT3R" / "textures_ue"

# (material, map, source file, max edge px)
TEX_PLAN = [
    ("BODY", "BaseColor", "Body_baseColor.png", 2048),
    ("BODY", "MetallicRoughness", "Body_metallicRoughness.png", 2048),
    ("BODY", "Normal", "Body_normal.png", 2048),
    ("CHASSIS", "BaseColor", "Chassis_baseColor.png", 1024),
    ("CHASSIS", "MetallicRoughness", "Chassis_metallicRoughness.png", 1024),
    ("CHASSIS", "Normal", "Chassis_normal.png", 1024),
    ("GLASS", "BaseColor", "Glass_baseColor.png", 2048),
    ("GLASS", "MetallicRoughness", "Glass_metallicRoughness.png", 1024),
    ("GLASS", "Normal", "Glass_normal.png", 1024),
    ("INTERIOR", "BaseColor", "Interior_baseColor.png", 1024),
    ("INTERIOR", "MetallicRoughness", "Interior_metallicRoughness.png", 1024),
    ("INTERIOR", "Normal", "Interior_normal.png", 1024),
    ("TIRE", "BaseColor", "Tire_baseColor.png", 1024),
    ("TIRE", "MetallicRoughness", "Tire_metallicRoughness.png", 1024),
    ("TIRE", "Normal", "Tire_normal.png", 1024),
    ("WHEEL", "BaseColor", "Wheel_baseColor.png", 1024),
    ("WHEEL", "MetallicRoughness", "Wheel_metallicRoughness.png", 1024),
    ("WHEEL", "Normal", "Wheel_normal.png", 1024),
]
NON_COLOR_MAPS = {"MetallicRoughness", "Normal"}


def rasterize_uv_mask(objs, size):
    """Rasterize UV0 triangles of given Blender mesh objects into a (size, size) bool mask."""
    mask = np.zeros((size, size), dtype=np.bool_)
    for obj in objs:
        me = obj.data
        me.calc_loop_triangles()
        if not me.uv_layers:
            continue
        uv_data = me.uv_layers[0].data
        for tri in me.loop_triangles:
            pts = [uv_data[li].uv for li in tri.loops]
            x0, y0 = pts[0].x * (size - 1), pts[0].y * (size - 1)
            x1, y1 = pts[1].x * (size - 1), pts[1].y * (size - 1)
            x2, y2 = pts[2].x * (size - 1), pts[2].y * (size - 1)
            min_x = max(0, int(math.floor(min(x0, x1, x2))) - 1)
            max_x = min(size - 1, int(math.ceil(max(x0, x1, x2))) + 1)
            min_y = max(0, int(math.floor(min(y0, y1, y2))) - 1)
            max_y = min(size - 1, int(math.ceil(max(y0, y1, y2))) + 1)
            if min_x > max_x or min_y > max_y:
                continue
            denom = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(denom) < 1e-8:
                mask[min_y:max_y + 1, min_x:max_x + 1] = True
                continue
            xs = np.arange(min_x, max_x + 1, dtype=np.float32)[None, :]
            ys = np.arange(min_y, max_y + 1, dtype=np.float32)[:, None]
            w0 = ((y1 - y2) * (xs - x2) + (x2 - x1) * (ys - y2)) / denom
            w1 = ((y2 - y0) * (xs - x2) + (x0 - x2) * (ys - y2)) / denom
            w2 = 1.0 - w0 - w1
            inside = (w0 >= -0.05) & (w1 >= -0.05) & (w2 >= -0.05)
            mask[min_y:max_y + 1, min_x:max_x + 1] |= inside
    return mask


def build_emissive_maps(blend_path, glass_base_path, out_dir, size=1024):
    """Build dedicated front DRL/headlight and rear brake/lightbar 1K emissive PNGs."""
    bpy.ops.wm.open_mainfile(filepath=str(blend_path))

    # Load Glass_baseColor resized to (size, size) as float32 RGBA (bottom-up Blender order).
    gimg = bpy.data.images.load(str(glass_base_path), check_existing=False)
    gimg.scale(size, size)
    base_rgba = np.empty(size * size * 4, dtype=np.float32)
    gimg.pixels.foreach_get(base_rgba)
    base_rgba = base_rgba.reshape(size, size, 4)
    bpy.data.images.remove(gimg)

    shell_coll = bpy.data.collections.get("01 Shell")
    shell_objs = list(shell_coll.objects) if shell_coll else list(bpy.context.scene.objects)

    # Identify front LED DRLs / headlights vs rear lightbar / taillights / rainlight
    front_led_objs = [o for o in shell_objs if o.name == "Glass_LED_Front"]
    rear_bar_objs = [o for o in shell_objs if o.name == "Glass_LED_Rear"]
    # Also find RedLightBar, TailLights, RainLight by X/Z position (shell objects retain original names or Object_*)
    for o in shell_objs:
        if o.type != "MESH":
            continue
        mats = [s.material.name.upper() for s in o.material_slots if s.material]
        if "GLASS" not in mats:
            continue
        xs = [v.co.x for v in o.data.vertices]
        zs = [v.co.z for v in o.data.vertices]
        if not xs:
            continue
        min_x, max_x = min(xs), max(xs)
        min_z, max_z = min(zs), max(zs)
        # Rear lightbar / taillights / rainlight sit strictly behind X < -1.25 and Z < 0.76
        if max_x < -1.25 and max_z < 0.76 and len(o.data.polygons) in (730, 2306, 52):
            rear_bar_objs.append(o)

    front_mask = rasterize_uv_mask(front_led_objs, size)
    rear_mask = rasterize_uv_mask(rear_bar_objs, size)

    # Front emissive: crisp Porsche 4-point cool-white LED DRL glow
    front_emi = np.zeros((size, size, 4), dtype=np.float32)
    front_emi[:, :, 3] = 1.0
    front_luma = np.clip(0.35 + 0.65 * base_rgba[:, :, :3].mean(axis=2), 0.35, 1.0)
    front_emi[front_mask, 0] = 0.94 * front_luma[front_mask]
    front_emi[front_mask, 1] = 0.97 * front_luma[front_mask]
    front_emi[front_mask, 2] = 1.00 * front_luma[front_mask]

    # Rear brake/taillight emissive: vivid Porsche 992 crimson LED bar + brake clusters + rain light.
    # Weight by redness or brightness in baseColor so dark inner bezels stay unlit.
    rear_emi = np.zeros((size, size, 4), dtype=np.float32)
    rear_emi[:, :, 3] = 1.0
    r_ch = base_rgba[:, :, 0]
    g_ch = base_rgba[:, :, 1]
    b_ch = base_rgba[:, :, 2]
    red_weight = np.clip((r_ch - 0.5 * (g_ch + b_ch)) * 3.0 + r_ch * 0.6, 0.0, 1.0)
    # Rainlight / rear LEDs may appear white/bright in baseColor, so allow bright pixels on LED_Rear too
    bright_weight = np.clip(base_rgba[:, :, :3].mean(axis=2) * 1.4, 0.0, 1.0)
    intensity = np.maximum(red_weight, 0.55 * bright_weight)
    intensity = np.where(intensity > 0.12, np.clip(intensity * 1.25, 0.35, 1.0), 0.0)
    rear_emi[rear_mask, 0] = 1.00 * intensity[rear_mask]
    rear_emi[rear_mask, 1] = 0.035 * intensity[rear_mask]
    rear_emi[rear_mask, 2] = 0.015 * intensity[rear_mask]

    def save_rgba(arr, dst):
        img = bpy.data.images.new(dst.stem, width=size, height=size, alpha=False)
        img.colorspace_settings.name = "sRGB"
        img.pixels.foreach_set(arr.ravel())
        img.filepath_raw = str(dst)
        img.file_format = "PNG"
        img.save()
        bpy.data.images.remove(img)
        lit_pct = float((arr[:, :, :3].max(axis=2) > 0.05).mean() * 100.0)
        print(f"EMI {dst.name}: {size}x{size}, lit={lit_pct:.2f}% ({dst.stat().st_size} bytes)")

    save_rgba(front_emi, out_dir / "T_Porsche992GT3R_GLASS_Emissive.png")
    save_rgba(rear_emi, out_dir / "T_Porsche992GT3R_BRAKELIGHT_Emissive.png")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SRC_DIR)
    parser.add_argument("--blend", type=Path, default=BLEND_PATH)
    parser.add_argument("--out", type=Path, default=OUT_DIR)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    args.source = args.source.resolve()
    args.blend = args.blend.resolve()
    args.out = args.out.resolve()

    missing = [name for _, _, name, _ in TEX_PLAN if not (args.source / name).is_file()]
    if missing:
        raise FileNotFoundError(f"Missing textures in {args.source}: {missing}")
    args.out.mkdir(parents=True, exist_ok=True)

    for material, map_name, src_name, size in TEX_PLAN:
        src = args.source / src_name
        dst = args.out / f"T_Porsche992GT3R_{material}_{map_name}.png"
        img = bpy.data.images.load(str(src), check_existing=False)
        try:
            img.colorspace_settings.name = "Non-Color" if map_name in NON_COLOR_MAPS else "sRGB"
            w, h = int(img.size[0]), int(img.size[1])
            if max(w, h) > size:
                scale = size / max(w, h)
                img.scale(round(w * scale), round(h * scale))
            img.filepath_raw = str(dst)
            img.file_format = "PNG"
            img.save()
            print(f"TEX {dst.name}: {w}x{h} -> {int(img.size[0])}x{int(img.size[1])} ({dst.stat().st_size} bytes)")
        finally:
            bpy.data.images.remove(img)

    build_emissive_maps(args.blend, args.source / "Glass_baseColor.png", args.out, size=1024)
    print(f"Prepared {len(TEX_PLAN) + 2} textures in {args.out}")


if __name__ == "__main__":
    main()
