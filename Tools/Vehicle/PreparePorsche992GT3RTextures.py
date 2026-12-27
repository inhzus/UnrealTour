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


def dilate_mask(mask, radius=3):
    """Expand a 2D boolean mask by `radius` pixels so mipmaps never bleed black at UV seams."""
    out = mask.copy()
    for _ in range(radius):
        padded = np.pad(out, 1, mode="edge")
        out = (
            padded[1:-1, 1:-1]
            | padded[:-2, 1:-1]
            | padded[2:, 1:-1]
            | padded[1:-1, :-2]
            | padded[1:-1, 2:]
            | padded[:-2, :-2]
            | padded[:-2, 2:]
            | padded[2:, :-2]
            | padded[2:, 2:]
        )
    return out


def build_emissive_maps(blend_path, glass_base_path, out_dir, size=1024):
    """Build front 4-point DRL emissive PNG and 3-channel rear DRL/Brake/RainLight mask PNG.

    T_Porsche992GT3R_BRAKELIGHT_Emissive channel layout (disjoint UV islands, 0 px overlap):
      R = Horizontal 992 RedLightBar (DRL running bar at Brake=0, intensifies at Brake=1)
      G = Outer/upper TailLights brake clusters (dark unlit at Brake=0, vivid pop at Brake=1)
      B = Center FIA RainLight housing + Glass_LED_Rear LEDs (always-visible crimson, LOD-safe)
    Glass-TailLightCover_10 stays (0, 0, 0) so the outer lens cover never self-illuminates.
    """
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

    front_led_objs = []
    drl_bar_objs = []
    brake_cluster_objs = []
    rain_light_objs = []

    for o in shell_objs:
        if o.type != "MESH":
            continue
        part = str(o.get("tour_part", ""))
        if o.name == "Glass_LED_Front" or part == "Glass-LED-Front":
            front_led_objs.append(o)
            continue
        if o.name == "Glass_LED_Rear" or part == "Glass-LED-Rear":
            rain_light_objs.append(o)
            continue
        if part.startswith("Glass-RedLightBar_"):
            drl_bar_objs.append(o)
            continue
        if part.startswith("Glass-TailLights_"):
            brake_cluster_objs.append(o)
            continue
        if part.startswith("Glass-RainLight_"):
            rain_light_objs.append(o)
            continue
        # Fallback by geometry/tri count for older blends without tour_part custom prop
        mats = [s.material.name.upper() for s in o.material_slots if s.material]
        if "GLASS" not in mats:
            continue
        xs = [v.co.x for v in o.data.vertices]
        zs = [v.co.z for v in o.data.vertices]
        if not xs:
            continue
        if max(xs) < -1.25 and max(zs) < 0.76:
            ntris = len(o.data.polygons)
            if ntris == 730:
                drl_bar_objs.append(o)
            elif ntris == 2306:
                brake_cluster_objs.append(o)
            elif ntris == 52:
                rain_light_objs.append(o)

    assert drl_bar_objs, "Missing Glass-RedLightBar mesh in Porsche992GT3R.blend"
    assert brake_cluster_objs, "Missing Glass-TailLights mesh in Porsche992GT3R.blend"
    assert len(rain_light_objs) >= 2, f"Expected Glass-RainLight + Glass_LED_Rear, found {len(rain_light_objs)}"

    front_mask = rasterize_uv_mask(front_led_objs, size)
    # Also include the 8 front 4-point LED light-guide modules (418 tris each, X>1.85, |Y| in [0.63..0.83])
    # front-facing polygons (nx > 0.25), strictly masked against all other GLASS polygons.
    led_guide_mask = np.zeros((size, size), dtype=np.bool_)
    other_glass_mask = np.zeros((size, size), dtype=np.bool_)
    for o in shell_objs:
        if o.type != "MESH":
            continue
        mats = [s.material.name.upper() for s in o.material_slots if s.material]
        if "GLASS" not in mats or o in front_led_objs:
            continue
        me = o.data
        me.calc_loop_triangles()
        if not me.uv_layers:
            continue
        uv_data = me.uv_layers[0].data
        is_4pt = (len(me.polygons) == 418 and max(v.co.x for v in me.vertices) > 1.85)
        for tri in me.loop_triangles:
            target = led_guide_mask if (is_4pt and tri.normal.x > 0.25) else other_glass_mask
            pts = [uv_data[li].uv for li in tri.loops]
            x0, y0 = pts[0].x * (size - 1), pts[0].y * (size - 1)
            x1, y1 = pts[1].x * (size - 1), pts[1].y * (size - 1)
            x2, y2 = pts[2].x * (size - 1), pts[2].y * (size - 1)
            min_x = max(0, int(math.floor(min(x0, x1, x2))) - 1)
            max_x = min(size - 1, int(math.ceil(max(x0, x1, x2))) + 1)
            min_y = max(0, int(math.floor(min(y0, y1, y2))) - 1)
            max_y = min(size - 1, int(math.ceil(max(y0, y1, y2))) + 1)
            if min_x <= max_x and min_y <= max_y:
                target[min_y:max_y + 1, min_x:max_x + 1] = True
    drl_uv = rasterize_uv_mask(drl_bar_objs, size)
    brake_uv = rasterize_uv_mask(brake_cluster_objs, size)
    rain_uv = rasterize_uv_mask(rain_light_objs, size)

    # Front emissive: crisp Porsche 4-point cool-white LED DRL glow (3 px mip dilation so
    # thin LED UV islands never crush under mipmapping/bilinear filtering!)
    front_lit = dilate_mask(front_mask, radius=3) | (dilate_mask(led_guide_mask & ~other_glass_mask, radius=2) & ~other_glass_mask)
    front_emi = np.zeros((size, size, 4), dtype=np.float32)
    front_emi[:, :, 3] = 1.0
    front_emi[front_lit, 0] = 0.96
    front_emi[front_lit, 1] = 0.98
    front_emi[front_lit, 2] = 1.00

    # Rear 3-channel mask (R=DRL lightbar, G=Brake clusters, B=Center FIA rain light).
    # Gate RedLightBar & TailLights by red lens pixels so dark inner bezels remain unlit,
    # then dilate 3 px so mipmaps at LOD1/2/3 never bleed black.
    # For RainLight + LED_Rear, paint the full UV aperture without dark-baseColor gating
    # so the center FIA rain light never turns flat dead grey or collapses at MinLOD=1.
    r_ch = base_rgba[:, :, 0]
    g_ch = base_rgba[:, :, 1]
    b_ch = base_rgba[:, :, 2]
    is_red_lens = (r_ch > 0.30) & ((r_ch - 0.5 * (g_ch + b_ch)) > 0.18)

    drl_lit = dilate_mask(drl_uv & is_red_lens, radius=3)
    brake_lit = dilate_mask(brake_uv & is_red_lens, radius=3)
    rain_lit = dilate_mask(rain_uv, radius=3)

    # Keep the 3 channels strictly disjoint after dilation (priority: rain > drl > brake)
    brake_lit = brake_lit & ~drl_lit & ~rain_lit
    drl_lit = drl_lit & ~rain_lit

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

    save_rgba(front_emi, out_dir / "T_Porsche992GT3R_GLASS_Emissive.png")
    save_rgba(rear_emi, out_dir / "T_Porsche992GT3R_BRAKELIGHT_Emissive.png")
    print(f"P992 REAR CHANNELS: DRL(R)={int(drl_lit.sum())}px, Brake(G)={int(brake_lit.sum())}px, Rain(B)={int(rain_lit.sum())}px")


def clean_headlamp_glass(glass_base_dst, glass_mr_dst):
    """Clarify outer round Porsche headlamp glass covers (alpha -> 0.14, Metallic -> 0.0 dielectric
    so covers never reflect Rexy's green body like chrome mirrors!) and neutralize interior tint."""
    img = bpy.data.images.load(str(glass_base_dst), check_existing=False)
    w, h = int(img.size[0]), int(img.size[1])
    arr = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(arr)
    arr = arr.reshape(h, w, 4)
    cover_boxes = ((0.625, 0.710, 0.875, 0.985), (0.860, 0.960, 0.285, 0.500))
    for u0, u1, v0, v1 in cover_boxes:
        sub = arr[int(v0 * h):int(v1 * h), int(u0 * w):int(u1 * w), :]
        lens = (sub[:, :, 3] >= 0.10) & (sub[:, :, 3] <= 0.45)
        sub[lens, 0] = 0.26
        sub[lens, 1] = 0.26
        sub[lens, 2] = 0.28
        sub[lens, 3] = np.minimum(sub[lens, 3], 0.14)
    r, g, b = arr[:, :, 0], arr[:, :, 1], arr[:, :, 2]
    greenish = (g > r + 0.015) & (g > b + 0.015) & (r < 0.35)
    arr[greenish, 1] = 0.5 * (r[greenish] + b[greenish])
    img.pixels.foreach_set(arr.ravel())
    img.save()
    bpy.data.images.remove(img)

    mr_img = bpy.data.images.load(str(glass_mr_dst), check_existing=False)
    mw, mh = int(mr_img.size[0]), int(mr_img.size[1])
    marr = np.empty(mw * mh * 4, dtype=np.float32)
    mr_img.pixels.foreach_get(marr)
    marr = marr.reshape(mh, mw, 4)
    for u0, u1, v0, v1 in cover_boxes:
        sub = marr[int(v0 * mh):int(v1 * mh), int(u0 * mw):int(u1 * mw), :]
        sub[:, :, 1] = 0.04  # crisp optical glass roughness (G)
        sub[:, :, 2] = 0.00  # non-metallic dielectric clear glass (B)
    mr_img.pixels.foreach_set(marr.ravel())
    mr_img.save()
    bpy.data.images.remove(mr_img)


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

    clean_headlamp_glass(
        args.out / "T_Porsche992GT3R_GLASS_BaseColor.png",
        args.out / "T_Porsche992GT3R_GLASS_MetallicRoughness.png",
    )
    build_emissive_maps(args.blend, args.out / "T_Porsche992GT3R_GLASS_BaseColor.png", args.out, size=1024)
    print(f"Prepared {len(TEX_PLAN) + 2} textures in {args.out}")


if __name__ == "__main__":
    main()
