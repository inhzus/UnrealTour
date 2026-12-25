"""Compose the 8-panel BEFORE (3db0682 Stage 1) vs AFTER (Stage 3 P0) comparison board
at Docs/TrackUpgrade/spa-p0-visuals-before-after.jpg.

Usage:
    mise exec -- python Tools/Track/Spa/ComposeSpaP0Board.py
"""

from __future__ import annotations

from pathlib import Path
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[3]
BEFORE_DIR = ROOT / "Saved" / "SpaP0Before"
AFTER_DIR = ROOT / "Saved" / "SpaP0After"
OUT_PATH = ROOT / "Docs" / "TrackUpgrade" / "spa-p0-visuals-before-after.jpg"

PANELS = [
    ("01-lasource.png", "1. T1 La Source — 2K Belgian Asphalt, Classic Red-Yellow FIA Kerbs & Painted Runoff"),
    ("02-eaurouge.png", "2. T2-T3 Eau Rouge / Raidillon — Red-Yellow Concrete Kerbs, Painted Runoff & Ardennes Turf"),
    ("03-kemmel.png", "3. Kemmel Straight — 280+ km/h Anti-Smear Asphalt (Zero Tiling) & Biplanar Armco"),
    ("04-pouhon.png", "4. T10-T11 Pouhon — Spa Green/Red-Yellow Runoff + Raked Ardennes Gravel + Height-Lerp Verge"),
    ("05-stavelot.png", "5. T14-T15 Campus / Stavelot — Woven Emerald Astroturf, Raked Furrows & Ardennes Forest Turf"),
    ("06-blanchimont.png", "6. T16-T17 Blanchimont — Multi-Scale Asphalt Grain, Rubber Tyre Walls & 2K Height-Lerp Mud"),
    ("07-busstop.png", "7. T18-T19 Bus Stop Chicane — Concrete-Bevel Red-Yellow Kerbs & FIA Runoff Markings"),
    ("08-overview.png", "8. Aerial Overview (7.004 km / 102.2 m Relief) — Lush Dark-Green Ardennes Valley Palette"),
]


def load_font(size: int, bold: bool = False):
    candidates = (
        [
            r"C:\Windows\Fonts\segoeuib.ttf",
            r"C:\Windows\Fonts\arialbd.ttf",
            r"C:\Windows\Fonts\calibrib.ttf",
        ]
        if bold
        else [
            r"C:\Windows\Fonts\segoeui.ttf",
            r"C:\Windows\Fonts\arial.ttf",
            r"C:\Windows\Fonts\calibri.ttf",
        ]
    )
    for path in candidates:
        if Path(path).is_file():
            return ImageFont.truetype(path, size)
    return ImageFont.load_default()


def draw_badge(draw: ImageDraw.ImageDraw, x: int, y: int, text: str, bg: tuple[int, int, int], font) -> None:
    bbox = draw.textbbox((0, 0), text, font=font)
    tw, th = bbox[2] - bbox[0], bbox[3] - bbox[1]
    pad_x, pad_y = 10, 5
    draw.rounded_rectangle(
        [x, y, x + tw + 2 * pad_x, y + th + 2 * pad_y],
        radius=5,
        fill=bg,
        outline=(240, 240, 240),
        width=1,
    )
    draw.text((x + pad_x, y + pad_y - 1), text, fill=(255, 255, 255), font=font)


def main() -> None:
    # 4 rows x 2 columns of (BEFORE | AFTER) pairs; each half-panel is 720x405 (16:9)
    half_w, half_h = 720, 405
    pair_gap = 6
    pair_w = half_w * 2 + pair_gap
    col_gap = 26
    row_gap = 24
    title_bar_h = 34
    margin_x = 24
    header_h = 84
    footer_h = 20

    total_w = margin_x * 2 + pair_w * 2 + col_gap
    total_h = header_h + 4 * (title_bar_h + half_h) + 3 * row_gap + footer_h

    canvas = Image.new("RGB", (total_w, total_h), (16, 18, 22))
    draw = ImageDraw.Draw(canvas)

    f_title = load_font(30, bold=True)
    f_sub = load_font(17, bold=False)
    f_panel = load_font(18, bold=True)
    f_badge = load_font(14, bold=True)

    # Header bar
    draw.rectangle([0, 0, total_w, header_h - 6], fill=(24, 27, 34))
    draw.rectangle([0, header_h - 6, total_w, header_h - 3], fill=(210, 32, 24))
    draw.rectangle([0, header_h - 3, total_w, header_h], fill=(238, 178, 18))
    draw.text(
        (margin_x, 12),
        "CIRCUIT DE SPA-FRANCORCHAMPS — STAGE 3 VISUALS P0: BEFORE (3db0682) vs AFTER (P0 2K PBR)",
        fill=(245, 247, 250),
        font=f_title,
    )
    draw.text(
        (margin_x, 50),
        "2K Anti-Smear M_SpaAsphalt | Classic Red-Yellow M_SpaKerb | Green/Red-Yellow FIA Runoff & Raked Ardennes Gravel | 2048x2048 GroundMask Height-Lerp Ardennes Turf",
        fill=(182, 192, 206),
        font=f_sub,
    )

    for idx, (fname, label) in enumerate(PANELS):
        b_path = BEFORE_DIR / fname
        a_path = AFTER_DIR / fname
        if not b_path.is_file():
            raise SystemExit(f"Missing BEFORE image: {b_path}")
        if not a_path.is_file():
            raise SystemExit(f"Missing AFTER image: {a_path}")

        row = idx // 2
        col = idx % 2
        x0 = margin_x + col * (pair_w + col_gap)
        y0 = header_h + 10 + row * (title_bar_h + half_h + row_gap)

        # Panel frame & title bar
        draw.rectangle(
            [x0 - 2, y0 - 2, x0 + pair_w + 2, y0 + title_bar_h + half_h + 2],
            fill=(30, 34, 42),
            outline=(56, 62, 74),
            width=1,
        )
        draw.text((x0 + 10, y0 + 6), label, fill=(235, 239, 245), font=f_panel)

        img_b = Image.open(b_path).convert("RGB").resize((half_w, half_h), Image.Resampling.LANCZOS)
        img_a = Image.open(a_path).convert("RGB").resize((half_w, half_h), Image.Resampling.LANCZOS)

        iy = y0 + title_bar_h
        canvas.paste(img_b, (x0, iy))
        canvas.paste(img_a, (x0 + half_w + pair_gap, iy))

        draw_badge(draw, x0 + 12, iy + 10, "BEFORE (3db0682 Stage 1)", (168, 36, 30), f_badge)
        draw_badge(draw, x0 + half_w + pair_gap + 12, iy + 10, "AFTER (Stage 3 P0 2K PBR)", (26, 134, 62), f_badge)

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    canvas.save(OUT_PATH, format="JPEG", quality=92, optimize=True)
    print(f"Wrote 8-panel Spa P0 comparison board -> {OUT_PATH} ({canvas.width}x{canvas.height}, "
          f"{OUT_PATH.stat().st_size / 1024:.1f} KiB)", flush=True)


if __name__ == "__main__":
    main()
