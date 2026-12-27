"""Prepare UE-ready PBR textures + synthesized front DRL & 3-channel rear brake/rainlight maps
for the Mercedes-AMG GT3 Evo (#3 Red Bull).

Run headless with Blender 5.3:
  blender -b --factory-startup --python-exit-code 1 \
      -P Tools/Vehicle/PrepareMercedesAmgGT3EvoTextures.py
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "MercedesAmgGT3Evo" / "source" / "textures"
BLEND_PATH = ROOT / "Saved" / "MercedesAmgGT3Evo" / "MercedesAmgGT3Evo.blend"
OUT_DIR = ROOT / "Saved" / "MercedesAmgGT3Evo" / "textures_ue"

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


def replace_gt_sunstrip(glass_base_dst):
    """Remove competing-game 'GRAN TURISMO THE REAL DRIVING SIMULATOR' windshield sunstrip
    and replace cleanly with crisp white motorsport '///// MERCEDES-AMG' banner."""
    try:
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        pil_fallback = Path(r"C:\Users\suun\orca\workspaces\UnrealTour\_su7-src-dungeness\libs")
        if pil_fallback.is_dir() and str(pil_fallback) not in sys.path:
            sys.path.insert(0, str(pil_fallback))
        from PIL import Image, ImageDraw, ImageFont

    im = Image.open(glass_base_dst).convert("RGBA")
    w, h = im.size
    arr = np.array(im, dtype=np.uint8)
    sx, sy = w / 2048.0, h / 2048.0
    x0, x1 = int(334 * sx), int(448 * sx)
    y0, y1 = int(165 * sy), int(880 * sy)

    strip_sample = arr[int(200 * sy):int(840 * sy), int(325 * sx):int(340 * sx), :]
    dark_px = strip_sample[(strip_sample[:, :, 0] < 130) & (strip_sample[:, :, 3] > 200)]
    bg = [int(np.median(dark_px[:, c])) for c in range(4)]

    orig_alpha = arr[:, :, 3].copy()
    for y in range(y0, y1):
        in_strip = orig_alpha[y, x0:x1] > 190
        for c in range(4):
            arr[y, x0:x1, c] = np.where(in_strip, bg[c], arr[y, x0:x1, c])

    banner_w, banner_h = int(640 * sy), int(104 * sx)
    banner = Image.new("RGBA", (banner_w, banner_h), (0, 0, 0, 0))
    draw = ImageDraw.Draw(banner)
    font_path = next(
        (p for p in (r"C:\Windows\Fonts\arialbd.ttf", r"C:\Windows\Fonts\segoeuib.ttf", r"C:\Windows\Fonts\bahnschrift.ttf")
         if Path(p).is_file()),
        None,
    )
    font = ImageFont.truetype(font_path, max(16, int(62 * sy))) if font_path else ImageFont.load_default()
    text = "MERCEDES-AMG"
    bbox = draw.textbbox((0, 0), text, font=font)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    slash_w, gap = int(64 * sy), int(18 * sy)
    tx0 = (banner_w - (slash_w + gap + tw)) // 2
    ty0 = (banner_h - th) // 2 - bbox[1]
    by_top = (banner_h - int(46 * sx)) // 2
    by_bot = by_top + int(46 * sx)
    for i in range(5):
        bx = tx0 + int(i * 11 * sy)
        slant = int(14 * sy)
        wb = int((5 + (1 if i >= 3 else 0)) * sy)
        draw.polygon([(bx + slant, by_top), (bx + slant + wb, by_top), (bx + wb, by_bot), (bx, by_bot)],
                     fill=(242, 244, 248, 255))
    draw.text((tx0 + slash_w + gap, ty0), text, font=font, fill=(242, 244, 248, 255))

    rot = banner.rotate(-90, expand=True)
    out_im = Image.fromarray(arr, mode="RGBA")
    out_im.alpha_composite(rot, dest=(int(390 * sx) - rot.width // 2, int(520 * sy) - rot.height // 2))
    out_im.save(glass_base_dst)


def paint_rain_pod_corner(glass_base_dst):
    """Paint unused [0.90, 0.995] corner of GLASS_BaseColor with dark ruby lens & bezel for FIA pod."""
    img = bpy.data.images.load(str(glass_base_dst), check_existing=False)
    w, h = int(img.size[0]), int(img.size[1])
    arr = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(arr)
    arr = arr.reshape(h, w, 4)
    # Dark bezel [0.895, 0.93]
    y0, y1 = int(0.895 * h), int(0.93 * h)
    x0, x1 = int(0.895 * w), int(0.93 * w)
    arr[y0:y1, x0:x1, :3] = (0.04, 0.04, 0.045)
    arr[y0:y1, x0:x1, 3] = 1.0
    # Dark ruby lens [0.93, 0.995]
    y0, y1 = int(0.93 * h), int(0.995 * h)
    x0, x1 = int(0.93 * w), int(0.995 * w)
    arr[y0:y1, x0:x1, :3] = (0.35, 0.01, 0.012)
    arr[y0:y1, x0:x1, 3] = 1.0
    img.pixels.foreach_set(arr.ravel())
    img.save()
    bpy.data.images.remove(img)


def build_emissive_maps(blend_path, glass_base_path, out_dir, size=1024):
    """Build front AMG LED DRL emissive PNG and 3-channel rear DRL/Brake/RainLight mask PNG.

    T_MercedesAmgGT3Evo_BRAKELIGHT_Emissive (disjoint 3-channel mask, 3 px mip dilation):
      R = Outer AMG horizontal red light blades (Glass-ReflectorRed_26) — DRL running bar
      G = Outer brake lamp clusters (Glass-PlasticRed-Outer) — off at Brake=0, flares at Brake=1
      B = Center high-mount LED bar (Glass-PlasticRed-Center) + Center FIA vertical rain pod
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
        if part.startswith(("Glass-DrivingLight_", "Glass-ReflelctorWhite_", "Glass-HeadLightGlass_")):
            front_led_objs.append(o)
        elif part.startswith("Glass-ReflectorRed_"):
            drl_objs.append(o)
        elif part == "Glass-PlasticRed-Outer":
            brake_objs.append(o)
        elif part in ("Glass-PlasticRed-Center", "Glass-FIA-RainLight"):
            rain_objs.append(o)
        elif part.startswith(("Glass-TailLightCover_", "Glass-PlasticWhite_", "Glass-AluminumAMG_")):
            cover_objs.append(o)

    assert drl_objs, "Missing AMG Glass-ReflectorRed DRL mesh"
    assert brake_objs, "Missing AMG Glass-PlasticRed-Outer brake mesh"
    assert rain_objs, "Missing AMG FIA rain light mesh"

    front_mask = rasterize_uv_mask(front_led_objs, size)
    drl_uv = rasterize_uv_mask(drl_objs, size)
    brake_uv = rasterize_uv_mask(brake_objs, size)
    rain_uv = rasterize_uv_mask(rain_objs, size)
    cover_uv = rasterize_uv_mask(cover_objs, size)

    # Front emissive: crisp cool-white AMG endurance LEDs
    front_emi = np.zeros((size, size, 4), dtype=np.float32)
    front_emi[:, :, 3] = 1.0
    front_luma = np.clip(0.45 + 0.55 * base_rgba[:, :, :3].mean(axis=2), 0.45, 1.0)
    front_emi[front_mask, 0] = 0.94 * front_luma[front_mask]
    front_emi[front_mask, 1] = 0.97 * front_luma[front_mask]
    front_emi[front_mask, 2] = 1.00 * front_luma[front_mask]

    # Rear 3-channel disjoint mask (exclude cover_uv so outer clear lens never self-illuminates)
    drl_lit = dilate_mask(drl_uv & ~cover_uv, radius=3)
    brake_lit = dilate_mask(brake_uv & ~cover_uv, radius=3)
    rain_lit = dilate_mask(rain_uv & ~cover_uv, radius=3)
    # Keep FIA rain pod lens strictly inside [0.935, 0.99] so its bezel [0.90, 0.925] stays dark
    bezel_y0, bezel_y1 = int(0.89 * size), int(0.932 * size)
    bezel_x0, bezel_x1 = int(0.89 * size), int(0.932 * size)
    rain_lit[bezel_y0:bezel_y1, bezel_x0:bezel_x1] = False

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

    save_rgba(front_emi, out_dir / "T_MercedesAmgGT3Evo_GLASS_Emissive.png")
    save_rgba(rear_emi, out_dir / "T_MercedesAmgGT3Evo_BRAKELIGHT_Emissive.png")
    print(f"AMG REAR CHANNELS: DRL(R)={int(drl_lit.sum())}px, Brake(G)={int(brake_lit.sum())}px, Rain(B)={int(rain_lit.sum())}px")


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
        dst = args.out / f"T_MercedesAmgGT3Evo_{material}_{map_name}.png"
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

    replace_gt_sunstrip(args.out / "T_MercedesAmgGT3Evo_GLASS_BaseColor.png")
    paint_rain_pod_corner(args.out / "T_MercedesAmgGT3Evo_GLASS_BaseColor.png")
    build_emissive_maps(args.blend, args.out / "T_MercedesAmgGT3Evo_GLASS_BaseColor.png", args.out, size=1024)
    print(f"Prepared {len(TEX_PLAN) + 2} textures in {args.out}")


if __name__ == "__main__":
    main()
