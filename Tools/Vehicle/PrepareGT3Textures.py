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
    print(f"Prepared {len(TEX_PLAN)} textures in {args.out}")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"PrepareGT3Textures failed: {exc}", file=sys.stderr)
        raise
