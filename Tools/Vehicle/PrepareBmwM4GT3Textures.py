"""Prepare UE-ready PBR textures + synthesized motorsport-yellow front DRL & 3-channel rear
brake/rainlight maps for the BMW M4 GT3 (#46 Team WRT Rossi).

Run headless with Blender 5.3:
  blender -b --factory-startup --python-exit-code 1 \
      -P Tools/Vehicle/PrepareBmwM4GT3Textures.py
"""
import argparse
import math
import sys
from pathlib import Path

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "BmwM4GT3" / "source" / "textures"
BLEND_PATH = ROOT / "Saved" / "BmwM4GT3" / "BmwM4GT3.blend"
OUT_DIR = ROOT / "Saved" / "BmwM4GT3" / "textures_ue"

TEX_PLAN = [
    ("BODY", "BaseColor", "BODY_baseColor.png", 2048),
    ("BODY", "MetallicRoughness", "BODY_metallicRoughness.png", 2048),
    ("BODY", "Normal", "BODY_normal.png", 2048),
    ("CHASSIS", "BaseColor", "FLOOR_baseColor.jpeg", 1024),
    ("CHASSIS", "MetallicRoughness", "FLOOR_metallicRoughness.png", 1024),
    ("CHASSIS", "Normal", "FLOOR_normal.png", 1024),
    ("GLASS", "BaseColor", "GLASS_baseColor.png", 2048),
    ("GLASS", "MetallicRoughness", "GLASS_metallicRoughness.png", 1024),
    ("GLASS", "Normal", "GLASS_normal.png", 1024),
    ("INTERIOR", "BaseColor", "INTERIOR_baseColor.jpeg", 1024),
    ("INTERIOR", "MetallicRoughness", "INTERIOR_metallicRoughness.png", 1024),
    ("INTERIOR", "Normal", "INTERIOR_normal.png", 1024),
    ("INSIDE", "BaseColor", "INSIDE_baseColor.jpeg", 1024),
    ("INSIDE", "MetallicRoughness", "INSIDE_metallicRoughness.png", 1024),
    ("INSIDE", "Normal", "INSIDE_normal.png", 1024),
    ("TIRE", "BaseColor", "TIRE_baseColor.jpeg", 1024),
    ("TIRE", "MetallicRoughness", "TIRE_metallicRoughness.png", 1024),
    ("TIRE", "Normal", "TIRE_normal.png", 1024),
    ("WHEEL", "BaseColor", "WHEEL_baseColor.jpeg", 1024),
    ("WHEEL", "MetallicRoughness", "WHEEL_metallicRoughness.png", 1024),
    ("WHEEL", "Normal", "WHEEL_normal.png", 1024),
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


def paint_rain_pod_corner(glass_base_dst):
    img = bpy.data.images.load(str(glass_base_dst), check_existing=False)
    w, h = int(img.size[0]), int(img.size[1])
    arr = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(arr)
    arr = arr.reshape(h, w, 4)
    y0, y1 = int(0.895 * h), int(0.93 * h)
    x0, x1 = int(0.895 * w), int(0.93 * w)
    arr[y0:y1, x0:x1, :3] = (0.04, 0.04, 0.045)
    arr[y0:y1, x0:x1, 3] = 1.0
    y0, y1 = int(0.93 * h), int(0.995 * h)
    x0, x1 = int(0.93 * w), int(0.995 * w)
    arr[y0:y1, x0:x1, :3] = (0.35, 0.01, 0.012)
    arr[y0:y1, x0:x1, 3] = 1.0
    img.pixels.foreach_set(arr.ravel())
    img.save()
    bpy.data.images.remove(img)


def build_emissive_maps(blend_path, glass_base_path, src_emissive_path, out_dir, size=1024):
    """Build motorsport-yellow BMW front DRL emissive PNG and 3-channel rear DRL/Brake/RainLight mask.

    T_BmwM4GT3_BRAKELIGHT_Emissive (disjoint 3-channel mask, 3 px mip dilation):
      R = Outer BMW G82 L-shaped OLED tail light blades (Glass-TailLight_n3d_42)
      G = Inner trunk-lid brake clusters (Glass-TailLightCenter_n3d_38)
      B = Center FIA vertical rain light pod above diffuser (Glass-FIA-RainLight)
    """
    bpy.ops.wm.open_mainfile(filepath=str(blend_path))
    gimg = bpy.data.images.load(str(glass_base_path), check_existing=False)
    gimg.scale(size, size)
    base_rgba = np.empty(size * size * 4, dtype=np.float32)
    gimg.pixels.foreach_get(base_rgba)
    base_rgba = base_rgba.reshape(size, size, 4)
    bpy.data.images.remove(gimg)

    eimg = bpy.data.images.load(str(src_emissive_path), check_existing=False)
    eimg.scale(size, size)
    src_emis = np.empty(size * size * 4, dtype=np.float32)
    eimg.pixels.foreach_get(src_emis)
    src_emis = src_emis.reshape(size, size, 4)
    bpy.data.images.remove(eimg)

    shell_coll = bpy.data.collections.get("01 Shell")
    shell_objs = [o for o in (shell_coll.objects if shell_coll else bpy.context.scene.objects) if o.type == "MESH"]

    front_yellow_objs = []
    front_white_objs = []
    drl_objs = []
    brake_objs = []
    rain_objs = []
    reverse_objs = []

    for o in shell_objs:
        part = str(o.get("tour_part", ""))
        if part.startswith("Glass-HeadLightGlass_"):
            front_yellow_objs.append(o)
        elif part.startswith("Glass-FogLight_"):
            front_white_objs.append(o)
        elif part.startswith("Glass-TailLight_"):
            drl_objs.append(o)
        elif part.startswith(("Glass-TailLightCenter_", "Glass-TailLightCenterCover_")):
            brake_objs.append(o)
        elif part == "Glass-FIA-RainLight":
            rain_objs.append(o)
        elif part.startswith("Glass-ReverseLight_"):
            reverse_objs.append(o)

    assert drl_objs, "Missing BMW Glass-TailLight DRL mesh"
    assert brake_objs, "Missing BMW Glass-TailLightCenter brake mesh"
    assert rain_objs, "Missing BMW FIA rain light pod"

    r_ch, g_ch, b_ch = base_rgba[:, :, 0], base_rgba[:, :, 1], base_rgba[:, :, 2]

    # Gate front headlight emissive strictly to the motorsport-yellow angel-eye DRL rings
    # (high R & G, low B in GLASS_BaseColor), keeping the 4 optical projector orbs unlit dark glass.
    is_yellow_drl = (r_ch > 0.75) & (g_ch > 0.65) & (b_ch < 0.25)
    yellow_mask = dilate_mask(rasterize_uv_mask(front_yellow_objs, size) & is_yellow_drl, radius=1)

    # Gate lower fog-light emissive strictly to the tiny bright inner LED projector diodes
    # (light-grey glass lens pixels), keeping the pitch-black outer fog-light shroud strictly dark!
    is_bright_diode = (r_ch > 0.40) & (g_ch > 0.40) & (b_ch > 0.40) & (base_rgba[:, :, 3] < 0.85)
    white_mask = dilate_mask(rasterize_uv_mask(front_white_objs, size) & is_bright_diode, radius=2) & ~yellow_mask
    drl_uv = rasterize_uv_mask(drl_objs, size)
    brake_uv = rasterize_uv_mask(brake_objs, size)
    rain_uv = rasterize_uv_mask(rain_objs, size)
    reverse_uv = rasterize_uv_mask(reverse_objs, size)

    # Crisp motorsport-yellow BMW angel-eye DRL rings + tiny cool-white inner fog-light LED diodes
    front_emi = np.zeros((size, size, 4), dtype=np.float32)
    front_emi[:, :, 3] = 1.0
    front_emi[yellow_mask, 0] = 1.00
    front_emi[yellow_mask, 1] = 0.74
    front_emi[yellow_mask, 2] = 0.02
    front_emi[white_mask, 0] = 0.88
    front_emi[white_mask, 1] = 0.93
    front_emi[white_mask, 2] = 1.00

    is_red_or_emis = ((r_ch > 0.22) & ((r_ch - 0.5 * (g_ch + b_ch)) > 0.10)) | (src_emis[:, :, 0] > 0.15)

    # Do NOT subtract outer lens cover UVs (covers share red UV islands with the inner LED blades);
    # exclude ONLY the white reverse light strip so brake flare illuminates the entire inner trunk cluster!
    drl_lit = dilate_mask(drl_uv & is_red_or_emis & ~reverse_uv, radius=3)
    brake_lit = dilate_mask(brake_uv & is_red_or_emis & ~reverse_uv, radius=3)
    rain_lit = dilate_mask(rain_uv & ~reverse_uv, radius=3)
    bezel_y0, bezel_y1 = int(0.89 * size), int(0.932 * size)
    bezel_x0, bezel_x1 = int(0.89 * size), int(0.932 * size)
    rain_lit[bezel_y0:bezel_y1, bezel_x0:bezel_x1] = False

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

    save_rgba(front_emi, out_dir / "T_BmwM4GT3_GLASS_Emissive.png")
    save_rgba(rear_emi, out_dir / "T_BmwM4GT3_BRAKELIGHT_Emissive.png")
    print(f"BMW REAR CHANNELS: DRL(R)={int(drl_lit.sum())}px, Brake(G)={int(brake_lit.sum())}px, Rain(B)={int(rain_lit.sum())}px")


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
        dst = args.out / f"T_BmwM4GT3_{material}_{map_name}.png"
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

    paint_rain_pod_corner(args.out / "T_BmwM4GT3_GLASS_BaseColor.png")
    build_emissive_maps(
        args.blend,
        args.out / "T_BmwM4GT3_GLASS_BaseColor.png",
        args.source / "GLASS_emissive.jpeg",
        args.out,
        size=1024,
    )
    print(f"Prepared {len(TEX_PLAN) + 2} textures in {args.out}")


if __name__ == "__main__":
    main()
