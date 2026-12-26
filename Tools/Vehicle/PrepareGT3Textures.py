"""Prepare UE-ready PBR textures for the Lamborghini Huracan GT3.

Source: Saved/GT3Vehicle/source/textures (from the Sketchfab glTF package).
Output: Saved/GT3Vehicle/textures_ue/T_GT3_<Material>_<Map>.png

Keeps the livery/base-color maps at 2K (glTF source <= 2K) and reduces the
secondary chassis/interior/tire/wheel maps and glass emissive to 1K so the
car stays within a reasonable runtime texture budget. Runs headless with
Blender's bundled Python:
  blender -b --factory-startup --python-exit-code 1 \
      -P Tools/Vehicle/PrepareGT3Textures.py
"""
from pathlib import Path
import argparse
import sys

import bpy
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "GT3Vehicle" / "source" / "textures"
OUT_DIR = ROOT / "Saved" / "GT3Vehicle" / "textures_ue"

# (material, map, source file, target edge px)
TEX_PLAN = [
    ("BODY", "BaseColor", "BODY_baseColor.png", 2048),
    ("BODY", "MetallicRoughness", "BODY_metallicRoughness.png", 2048),
    ("BODY", "Normal", "BODY_normal.png", 2048),
    ("CHASSIS", "BaseColor", "CHASSIS_baseColor.jpeg", 1024),
    ("CHASSIS", "MetallicRoughness", "CHASSIS_metallicRoughness.png", 1024),
    ("CHASSIS", "Normal", "CHASSIS_normal.png", 1024),
    ("GLASS", "BaseColor", "GLASS_baseColor.png", 2048),
    ("GLASS", "Emissive", "GLASS_emissive.jpeg", 1024),
    ("GLASS", "MetallicRoughness", "GLASS_metallicRoughness.png", 1024),
    ("GLASS", "Normal", "GLASS_normal.png", 1024),
    ("INTERIOR", "BaseColor", "INTERIOR_baseColor.jpeg", 1024),
    ("INTERIOR", "MetallicRoughness", "INTERIOR_metallicRoughness.png", 1024),
    ("INTERIOR", "Normal", "INTERIOR_normal.png", 1024),
    ("TIRE", "BaseColor", "TIRE_baseColor.jpeg", 1024),
    ("TIRE", "MetallicRoughness", "TIRE_metallicRoughness.png", 1024),
    ("TIRE", "Normal", "TIRE_normal.png", 1024),
    ("WHEEL", "BaseColor", "WHEEL_baseColor.jpeg", 1024),
    ("WHEEL", "MetallicRoughness", "WHEEL_metallicRoughness.png", 1024),
    ("WHEEL", "Normal", "WHEEL_normal.png", 1024),
]
NON_COLOR_MAPS = {"MetallicRoughness", "Normal"}

# ACES-safe deep crimson sRGB triplet -> linear ~(1.000, 0.002, 0.015).
# Subtle blue counter-tint neutralizes UE5 ACES Filmic AP1 red-to-orange skew
# at Brake=1 without introducing pink/magenta tint, while staying pure deep ruby at Brake=0.
BRAKELIGHT_CRIMSON_SRGB = (1.000, 0.025, 0.125)


def dilate_mask(mask, radius=4):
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


def build_brakelight_emissive(glass_base_path, out_dir, size=1024):
    """Synthesize dedicated ACES-safe crimson T_GT3_BRAKELIGHT_Emissive.png from GLASS_baseColor.

    The raw Sketchfab GLASS_emissive.jpeg is pure black (0,0,0) on all 24,115 red taillight
    texels (it only carries greyscale front DRLs). Extracting the red taillight UV islands
    into a dedicated BRAKELIGHT emissive map fixes the 0*9.0=0 dead-black brake-light bug
    while keeping front DRLs isolated on T_GT3_GLASS_Emissive.
    """
    img = bpy.data.images.load(str(glass_base_path), check_existing=False)
    try:
        img.colorspace_settings.name = "sRGB"
        img.scale(size, size)
        rgba = np.empty(size * size * 4, dtype=np.float32)
        img.pixels.foreach_get(rgba)
        rgba = rgba.reshape(size, size, 4)
    finally:
        bpy.data.images.remove(img)

    r_ch = rgba[:, :, 0]
    g_ch = rgba[:, :, 1]
    b_ch = rgba[:, :, 2]
    red_mask = (r_ch > 0.35) & ((r_ch - np.maximum(g_ch, b_ch)) > 0.25)
    assert int(red_mask.sum()) > 1000, f"Expected red taillight pixels in {glass_base_path}, got {int(red_mask.sum())}"
    dilated = dilate_mask(red_mask, radius=4)

    emi = np.zeros((size, size, 4), dtype=np.float32)
    emi[:, :, 3] = 1.0
    emi[dilated, 0] = BRAKELIGHT_CRIMSON_SRGB[0]
    emi[dilated, 1] = BRAKELIGHT_CRIMSON_SRGB[1]
    emi[dilated, 2] = BRAKELIGHT_CRIMSON_SRGB[2]

    dst = out_dir / "T_GT3_BRAKELIGHT_Emissive.png"
    out_img = bpy.data.images.new(dst.stem, width=size, height=size, alpha=False)
    try:
        out_img.colorspace_settings.name = "sRGB"
        out_img.pixels.foreach_set(emi.ravel())
        out_img.filepath_raw = str(dst)
        out_img.file_format = "PNG"
        out_img.save()
    finally:
        bpy.data.images.remove(out_img)
    lit_px = int(dilated.sum())
    print(f"EMI {dst.name}: {size}x{size}, raw_red={int(red_mask.sum())}px, dilated={lit_px}px ({dst.stat().st_size} bytes)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=SRC_DIR)
    parser.add_argument("--out", type=Path, default=OUT_DIR)
    args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else [])
    args.source = args.source.resolve()
    args.out = args.out.resolve()
    missing = [name for _, _, name, _ in TEX_PLAN if not (args.source / name).is_file()]
    if missing:
        raise FileNotFoundError(f"Missing textures in {args.source}: {missing}")
    args.out.mkdir(parents=True, exist_ok=True)
    for material, map_name, src_name, size in TEX_PLAN:
        src = args.source / src_name
        dst = args.out / f"T_GT3_{material}_{map_name}.png"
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
    build_brakelight_emissive(args.source / "GLASS_baseColor.png", args.out, size=1024)
    print(f"Prepared {len(TEX_PLAN) + 1} textures in {args.out}")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"PrepareGT3Textures failed: {exc}", file=sys.stderr)
        raise
