"""Generate Track 3.2A compact 1024x1024 BC7 FIA Painted Tarmac Markings Atlas.

Produces a single 1024x1024 RGBA PNG (imported as BC7 -> ~1.33 MB VRAM with mips,
strictly <= 1024 px and < 3 MB VRAM budget) arranged as a 2-column x 4-row atlas
(8 tiles, each 512x256 px, 2:1 aspect):

  Tile 0 (col 0, row 0): FIA DRS Detection / Activation Line + bold "DRS" stencil
  Tile 1 (col 1, row 0): FIA Safety Car Line ("SC" stencil + transverse double bar)
  Tile 2 (col 0, row 1): Pit Entry / Exit Blend Line (continuous + dashed release edge)
  Tile 3 (col 1, row 1): Monza T1 Escape-Road Slalom Chevron & Guide Lane Arrows
  Tile 4 (col 0, row 2): FIA Painted Track-Limit Outer Band (crisp stripe + wear)
  Tile 5 (col 1, row 2): Pit Fast-Lane / Working-Lane Boundary Stripe (solid + dashed)
  Tile 6 (col 0, row 3): Pit-Box Stop Marker ("T" front bar + tyre alignment guides)
  Tile 7 (col 1, row 3): Pit-Lane Speed-Limit "80" Stencil Ring

Output: Saved/Track32AAssets/T_PBR_FiaTarmacMarkings.png
"""

from __future__ import annotations

import math
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ATLAS_SIZE = 1024
TILE_COLS = 2
TILE_ROWS = 4
TILE_W = ATLAS_SIZE // TILE_COLS  # 512
TILE_H = ATLAS_SIZE // TILE_ROWS  # 256

# Calibrated weathered FIA road-paint sRGB tones (never blown-out pure 255 white)
PAINT_WHITE = (218, 216, 208)
PAINT_YELLOW = (224, 178, 32)
PAINT_RED = (186, 36, 32)
PAINT_BLUE = (44, 118, 184)

OUT_DIR = Path(__file__).resolve().parents[2] / "Saved" / "Track32AAssets"
OUT_DIR.mkdir(parents=True, exist_ok=True)


def _load_bold_font(size_px: int) -> ImageFont.FreeTypeFont | ImageFont.ImageFont:
    candidates = [
        "C:/Windows/Fonts/arialbd.ttf",
        "C:/Windows/Fonts/bahnschrift.ttf",
        "C:/Windows/Fonts/segoeuib.ttf",
        "C:/Windows/Fonts/calibrib.ttf",
    ]
    for path in candidates:
        if Path(path).is_file():
            try:
                return ImageFont.truetype(path, size_px)
            except OSError:
                pass
    return ImageFont.load_default()


def _make_tile() -> tuple[Image.Image, ImageDraw.ImageDraw]:
    img = Image.new("RGBA", (TILE_W, TILE_H), (0, 0, 0, 0))
    return img, ImageDraw.Draw(img)


def _draw_centered_text(draw: ImageDraw.ImageDraw, cx: float, cy: float, text: str, font, fill) -> None:
    bbox = draw.textbbox((0, 0), text, font=font)
    tw = bbox[2] - bbox[0]
    th = bbox[3] - bbox[1]
    draw.text((cx - tw * 0.5 - bbox[0], cy - th * 0.5 - bbox[1]), text, font=font, fill=fill)


def _apply_asphalt_wear(img: Image.Image, seed: int, strength: float = 0.22) -> Image.Image:
    """Apply subtle deterministic aggregate micro-wear & edge scuffing to alpha + luminance."""
    arr = np.asarray(img, dtype=np.float32)
    alpha = arr[:, :, 3]
    if float(alpha.max()) <= 0.0:
        return img

    rng = np.random.default_rng(seed)
    # Multi-frequency tileable micro-grain (coarse tyre scuffs + fine asphalt pores)
    coarse = rng.uniform(0.0, 1.0, (TILE_H // 8, TILE_W // 8)).astype(np.float32)
    coarse_img = Image.fromarray((coarse * 255.0).astype(np.uint8), mode="L").resize((TILE_W, TILE_H), Image.BILINEAR)
    coarse_f = np.asarray(coarse_img, dtype=np.float32) / 255.0

    fine = rng.uniform(0.0, 1.0, (TILE_H // 2, TILE_W // 2)).astype(np.float32)
    fine_img = Image.fromarray((fine * 255.0).astype(np.uint8), mode="L").resize((TILE_W, TILE_H), Image.BILINEAR)
    fine_f = np.asarray(fine_img, dtype=np.float32) / 255.0

    # Longitudinal tyre-track streaks along U (X axis in tile space)
    streak = rng.uniform(0.0, 1.0, (TILE_H // 4, 8)).astype(np.float32)
    streak_img = Image.fromarray((streak * 255.0).astype(np.uint8), mode="L").resize((TILE_W, TILE_H), Image.BILINEAR)
    streak_f = np.asarray(streak_img, dtype=np.float32) / 255.0

    wear = 1.0 - strength * (0.45 * coarse_f + 0.35 * fine_f + 0.20 * streak_f)
    wear = np.clip(wear, 0.58, 1.0)

    arr[:, :, 0] = np.clip(arr[:, :, 0] * (0.88 + 0.12 * wear), 0.0, 255.0)
    arr[:, :, 1] = np.clip(arr[:, :, 1] * (0.88 + 0.12 * wear), 0.0, 255.0)
    arr[:, :, 2] = np.clip(arr[:, :, 2] * (0.88 + 0.12 * wear), 0.0, 255.0)
    arr[:, :, 3] = np.clip(alpha * wear, 0.0, 255.0)
    return Image.fromarray(arr.astype(np.uint8), mode="RGBA")


def build_tile_drs() -> Image.Image:
    """Tile 0: FIA DRS Detection/Activation line (transverse bar along V, driving direction along U)."""
    img, d = _make_tile()
    # Solid transverse white activation bar (left third) + subtle green/white tick bars + "DRS" stencil
    d.rectangle([58, 8, 98, TILE_H - 8], fill=(*PAINT_WHITE, 238))
    # Twin parallel thin framing bars
    d.rectangle([114, 14, 130, TILE_H - 14], fill=(*PAINT_WHITE, 210))
    # Bold FIA "DRS" tarmac stencil oriented readable along driving direction
    font = _load_bold_font(126)
    _draw_centered_text(d, 318.0, TILE_H * 0.5, "DRS", font, (*PAINT_WHITE, 232))
    return _apply_asphalt_wear(img, seed=3201, strength=0.20)


def build_tile_safety_car() -> Image.Image:
    """Tile 1: FIA Safety Car Line 1 / 2 (transverse white double stripe + 'SC' stencil)."""
    img, d = _make_tile()
    d.rectangle([52, 8, 86, TILE_H - 8], fill=(*PAINT_WHITE, 240))
    d.rectangle([104, 8, 132, TILE_H - 8], fill=(*PAINT_YELLOW, 232))
    font = _load_bold_font(132)
    _draw_centered_text(d, 316.0, TILE_H * 0.5, "SC", font, (*PAINT_WHITE, 234))
    return _apply_asphalt_wear(img, seed=3202, strength=0.20)


def build_tile_pit_blend() -> Image.Image:
    """Tile 2: Pit Entry / Exit FIA Blend Line (tileable along U, solid white + painted shoulder hatch)."""
    img, d = _make_tile()
    # Main continuous solid white blend line
    d.rectangle([0, 96, TILE_W, 138], fill=(*PAINT_WHITE, 242))
    # Secondary inner FIA pit-exit dashed release line
    for x0 in (24, 196, 368):
        d.rectangle([x0, 156, x0 + 112, 180], fill=(*PAINT_WHITE, 215))
    # Subtle outer blue/white warning ticks on the track side
    for x0 in (16, 144, 272, 400):
        d.polygon([(x0, 74), (x0 + 48, 74), (x0 + 28, 92), (x0 - 20, 92)], fill=(*PAINT_BLUE, 188))
    return _apply_asphalt_wear(img, seed=3203, strength=0.22)


def build_tile_monza_slalom() -> Image.Image:
    """Tile 3: Monza T1 Rettifilo Escape-Road Slalom Directional Chevrons & Lane Guide Bars."""
    img, d = _make_tile()
    # Outer white escape-lane boundary bars (top & bottom of strip)
    d.rectangle([0, 16, TILE_W, 38], fill=(*PAINT_WHITE, 230))
    d.rectangle([0, TILE_H - 38, TILE_W, TILE_H - 16], fill=(*PAINT_WHITE, 230))
    # High-contrast alternating FIA white & red forward directional slalom chevrons
    for idx, x0 in enumerate((34, 194, 354)):
        col = PAINT_WHITE if (idx % 2 == 0) else PAINT_RED
        pts = [
            (x0, 62),
            (x0 + 54, 62),
            (x0 + 118, TILE_H // 2),
            (x0 + 54, TILE_H - 62),
            (x0, TILE_H - 62),
            (x0 + 64, TILE_H // 2),
        ]
        d.polygon(pts, fill=(*col, 234))
    return _apply_asphalt_wear(img, seed=3204, strength=0.18)


def build_tile_track_limit_band() -> Image.Image:
    """Tile 4: FIA Painted Track-Limit Outer Band (crisp white line + diagonal red/white runoff warning)."""
    img, d = _make_tile()
    # Solid FIA track-limit white reference stripe
    d.rectangle([0, 26, TILE_W, 74], fill=(*PAINT_WHITE, 242))
    # High-visibility red/white FIA track-limit anti-cut painted chevrons outside kerb
    stripe_w = 64
    for i in range(-1, TILE_W // stripe_w + 3):
        x0 = i * stripe_w
        col = PAINT_RED if (i % 2 == 0) else PAINT_WHITE
        poly = [
            (x0, 92),
            (x0 + stripe_w, 92),
            (x0 + stripe_w - 36, TILE_H - 24),
            (x0 - 36, TILE_H - 24),
        ]
        d.polygon(poly, fill=(*col, 212))
    return _apply_asphalt_wear(img, seed=3205, strength=0.22)


def build_tile_pit_working_lane() -> Image.Image:
    """Tile 5: Pit Fast-Lane / Working-Lane Boundary Stripe (continuous white + yellow safety line + dashes)."""
    img, d = _make_tile()
    # Continuous FIA fast-lane outer white separator
    d.rectangle([0, 56, TILE_W, 96], fill=(*PAINT_WHITE, 240))
    # Parallel yellow FIA pit-crew safety working-lane line
    d.rectangle([0, 120, TILE_W, 148], fill=(*PAINT_YELLOW, 230))
    # Dashed inner box boundary reference ticks
    for x0 in (18, 146, 274, 402):
        d.rectangle([x0, 174, x0 + 84, 198], fill=(*PAINT_WHITE, 212))
    return _apply_asphalt_wear(img, seed=3206, strength=0.22)


def build_tile_pit_box_stop() -> Image.Image:
    """Tile 6: Pit-Box Stop Marker ('T' front stop bracket, wheel marks & box perimeter)."""
    img, d = _make_tile()
    # Outer pit-box perimeter lines (left/right & front bar)
    d.rectangle([28, 22, 484, 40], fill=(*PAINT_WHITE, 228))
    d.rectangle([28, TILE_H - 40, 484, TILE_H - 22], fill=(*PAINT_WHITE, 228))
    # Bold front "T" stop-line bracket on right side (leading edge along +U)
    d.rectangle([388, 22, 418, TILE_H - 22], fill=(*PAINT_YELLOW, 242))
    d.rectangle([310, TILE_H // 2 - 14, 418, TILE_H // 2 + 14], fill=(*PAINT_YELLOW, 240))
    # Front & rear wheel-stop alignment ticks (4-wheel pit-stop target brackets)
    for wx in (132, 344):
        for wy in (54, TILE_H - 86):
            d.rectangle([wx - 24, wy, wx + 24, wy + 32], fill=(*PAINT_WHITE, 222))
            d.rectangle([wx - 6, wy + 6, wx + 6, wy + 26], fill=(*PAINT_RED, 228))
    return _apply_asphalt_wear(img, seed=3207, strength=0.20)


def build_tile_pit_speed_80() -> Image.Image:
    """Tile 7: Pit-Lane 80 km/h Speed-Limit Painted Tarmac Stencil Ring."""
    img, d = _make_tile()
    cx, cy = TILE_W * 0.5, TILE_H * 0.5
    rx, ry = 186.0, 108.0
    # Outer red FIA speed-limit border ellipse + crisp white inner ring
    d.ellipse([cx - rx, cy - ry, cx + rx, cy + ry], outline=(*PAINT_RED, 236), width=22)
    d.ellipse([cx - rx + 24, cy - ry + 20, cx + rx - 24, cy + ry - 20], outline=(*PAINT_WHITE, 220), width=10)
    font = _load_bold_font(122)
    _draw_centered_text(d, cx, cy - 2.0, "80", font, (*PAINT_WHITE, 240))
    return _apply_asphalt_wear(img, seed=3208, strength=0.20)


def main() -> None:
    tiles = [
        build_tile_drs(),
        build_tile_safety_car(),
        build_tile_pit_blend(),
        build_tile_monza_slalom(),
        build_tile_track_limit_band(),
        build_tile_pit_working_lane(),
        build_tile_pit_box_stop(),
        build_tile_pit_speed_80(),
    ]
    atlas = Image.new("RGBA", (ATLAS_SIZE, ATLAS_SIZE), (0, 0, 0, 0))
    for idx, tile in enumerate(tiles):
        col = idx % TILE_COLS
        row = idx // TILE_COLS
        atlas.paste(tile, (col * TILE_W, row * TILE_H))

    out_path = OUT_DIR / "T_PBR_FiaTarmacMarkings.png"
    atlas.save(out_path)
    print(f"Saved {out_path} ({ATLAS_SIZE}x{ATLAS_SIZE} RGBA, {len(tiles)} tiles, BC7 VRAM ~1.33 MB with mips)")


if __name__ == "__main__":
    main()
