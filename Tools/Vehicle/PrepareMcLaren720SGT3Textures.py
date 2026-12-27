"""Prepare UE-ready PBR textures + synthesized front DRL & 3-channel rear brake/rainlight maps
for the McLaren 720S GT3 (#70 Inception Racing).

Run headless with Blender 5.3:
  blender -b --factory-startup --python-exit-code 1 \
      -P Tools/Vehicle/PrepareMcLaren720SGT3Textures.py
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "McLaren720SGT3" / "source" / "textures"
BLEND_PATH = ROOT / "Saved" / "McLaren720SGT3" / "McLaren720SGT3.blend"
OUT_DIR = ROOT / "Saved" / "McLaren720SGT3" / "textures_ue"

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
    ("TIRE", "BaseColor", "Tyre_baseColor.png", 1024),
    ("TIRE", "MetallicRoughness", "Tyre_metallicRoughness.png", 1024),
    ("TIRE", "Normal", "Tyre_normal.png", 1024),
    ("WHEEL", "BaseColor", "Wheel_baseColor.png", 1024),
    ("WHEEL", "MetallicRoughness", "Wheel_metallicRoughness.png", 1024),
    ("WHEEL", "Normal", "Wheel_normal.png", 1024),
]
NON_COLOR_MAPS = {"MetallicRoughness", "Normal"}


def rasterize_uv_mask(objs, size):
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


def dilate_mask(mask, radius=3):
    out = mask.copy()
    for _ in range(radius):
        padded = np.pad(out, 1, mode="edge")
        out = (
            padded[1:-1, 1:-1] | padded[:-2, 1:-1] | padded[2:, 1:-1]
            | padded[1:-1, :-2] | padded[1:-1, 2:]
            | padded[:-2, :-2] | padded[:-2, 2:]
            | padded[2:, :-2] | padded[2:, 2:]
        )
    return out


def build_emissive_maps(blend_path, glass_base_path, out_dir, size=1024):
    """Build front McLaren LED blade emissive PNG and 3-channel rear DRL/Brake/RainLight mask PNG.

    T_McLaren720SGT3_BRAKELIGHT_Emissive (disjoint 3-channel mask, 3 px mip dilation):
      R = Iconic McLaren 720S curved red LED tail blade (Glass-PlasticRed_36)
      G = Outer brake cluster lamp faces (Glass-TailLight-Outer, disjoint from DRL & clear glass)
      B = Built-in center FIA vertical rain light (Glass-RainLight_38)
    """
    bpy.ops.wm.open_mainfile(filepath=str(blend_path))
    gimg = bpy.data.images.load(str(glass_base_path), check_existing=False)
    gimg.scale(size, size)
    base_rgba = np.empty(size * size * 4, dtype=np.float32)
    gimg.pixels.foreach_get(base_rgba)
    base_rgba = base_rgba.reshape(size, size, 4)
    bpy.data.images.remove(gimg)

    shell_coll = bpy.data.collections.get("01 Shell")
    shell_objs = [o for o in (shell_coll.objects if shell_coll else bpy.context.scene.objects) if o.type == "MESH"]

    front_led_objs = []
    drl_objs = []
    brake_objs = []
    rain_objs = []
    cover_objs = []

    for o in shell_objs:
        part = str(o.get("tour_part", ""))
        if part.startswith("Glass-PlasticWhite_"):
            front_led_objs.append(o)
        elif part.startswith("Glass-PlasticRed_") or part == "Glass-TailLight-OuterDRL":
            drl_objs.append(o)
        elif part in ("Glass-TailLight-Outer", "Glass-TailLight-OuterBrake"):
            brake_objs.append(o)
        elif part.startswith("Glass-RainLight_"):
            rain_objs.append(o)
        elif part in ("Glass-TailLight-Center", "Glass-PlasticBlack-Rear"):
            cover_objs.append(o)

    assert drl_objs, "Missing McLaren DRL blade meshes"
    assert brake_objs, "Missing McLaren OuterBrake mesh"
    assert rain_objs, "Missing McLaren Glass-RainLight FIA center light"

    front_mask = rasterize_uv_mask(front_led_objs, size)
    drl_uv = rasterize_uv_mask(drl_objs, size)
    brake_uv = rasterize_uv_mask(brake_objs, size)
    rain_uv = rasterize_uv_mask(rain_objs, size)
    cover_uv = rasterize_uv_mask(cover_objs, size)

    # Front emissive: crisp McLaren 720S white eye-socket LED blades
    front_emi = np.zeros((size, size, 4), dtype=np.float32)
    front_emi[:, :, 3] = 1.0
    front_emi[front_mask, 0] = 0.96
    front_emi[front_mask, 1] = 0.98
    front_emi[front_mask, 2] = 1.00

    # Rear 3-channel disjoint mask:
    # R = Iconic upper McLaren 720S curved LED eyebrow blade (visible at Brake=0 & flares on Brake=1)
    # G = Main lower brake lamp clusters (0 at Brake=0 -> blazing crimson at Brake=1)
    # B = Built-in center FIA Lifeline vertical LED rain light (cleanly proud of cover glass)
    drl_lit = dilate_mask(drl_uv & ~cover_uv, radius=3)
    brake_lit = dilate_mask(brake_uv & ~cover_uv, radius=3)
    rain_lit = dilate_mask(rain_uv, radius=6)

    # Strictly disjoint priority: rain > drl > brake
    drl_lit = drl_lit & ~rain_lit
    brake_lit = brake_lit & ~drl_lit & ~rain_lit

    rear_emi = np.zeros((size, size, 4), dtype=np.float32)
    rear_emi[:, :, 3] = 1.0
    rear_emi[drl_lit, 0] = 1.0
    rear_emi[brake_lit, 1] = 1.0
    rear_emi[rain_lit, 2] = 1.0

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

    save_rgba(front_emi, out_dir / "T_McLaren720SGT3_GLASS_Emissive.png")
    save_rgba(rear_emi, out_dir / "T_McLaren720SGT3_BRAKELIGHT_Emissive.png")
    print(f"MCLAREN REAR CHANNELS: DRL(R)={int(drl_lit.sum())}px, Brake(G)={int(brake_lit.sum())}px, Rain(B)={int(rain_lit.sum())}px")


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
        dst = args.out / f"T_McLaren720SGT3_{material}_{map_name}.png"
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
            print(f"TEX {dst.name}: {w}x{h} -> {int(img.size[0])}x{int(img.size[1])}")
        finally:
            bpy.data.images.remove(img)

    build_emissive_maps(args.blend, args.out / "T_McLaren720SGT3_GLASS_BaseColor.png", args.out, size=1024)
    print(f"Prepared {len(TEX_PLAN) + 2} textures in {args.out}")


if __name__ == "__main__":
    main()
