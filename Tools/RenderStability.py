"""Measure the real -TourSequence -TourStability chase-view bursts (see Docs/Rendering)."""
import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image


def measure(folder, first, regions, heatmap=None):
    changes = {key: [] for key in regions}
    total = np.zeros((900, 1600), dtype=np.float32)
    previous = None
    for index in range(first, first + 16):
        with Image.open(folder / f"frame-{index:03}.png") as image:
            if image.size != (1600, 900):
                raise ValueError("Use a 1600x900 viewport for the calibrated regions")
            current = np.asarray(image.convert("L"), dtype=np.int16)
        if previous is not None:
            delta = np.abs(current - previous)
            total += delta
            for name, (left, top, right, bottom) in regions.items():
                crop = delta[top:bottom, left:right]
                changes[name].append((crop.mean(), 100 * (crop > 10).mean()))
        previous = current
    if heatmap:
        amplified = np.clip(total / 15 * 14, 0, 255).astype(np.uint8)
        Image.fromarray(amplified).resize((800, 450)).save(heatmap)
    return {name: dict(zip(("mean_delta", "percent_over_10"),
                           np.mean(values, axis=0).round(5).tolist()))
            for name, values in changes.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--heatmap", type=Path, help="Write the stationary change map as a PNG")
    parser.add_argument("--max-stand-delta", type=float, help="Optional stationary grandstand limit")
    args = parser.parse_args()
    stationary = measure(args.folder, 128, {
        "frame": (0, 0, 1600, 900), "stand": (360, 200, 650, 300),
        "pit": (1050, 240, 1600, 350), "line": (0, 640, 590, 671),
        "rear": (630, 580, 970, 625), "road": (0, 705, 410, 810),
    }, args.heatmap)
    # Moving scenery has legitimate optical flow. Report it separately, never gate it.
    moving = measure(args.folder, 360, {
        "car": (685, 490, 915, 685), "stand": (100, 170, 550, 310),
    })
    print(json.dumps({"stationary": stationary, "moving": moving}, indent=2))
    if moving["stand"]["mean_delta"] < 1:
        raise SystemExit("Missing motion in acceleration burst")
    if stationary["stand"]["mean_delta"] == 0:
        raise SystemExit("Identical stationary frames, check capture")
    if args.max_stand_delta is not None and stationary["stand"]["mean_delta"] > args.max_stand_delta:
        raise SystemExit("Stationary grandstand exceeds temporal budget")


if __name__ == "__main__":
    main()
