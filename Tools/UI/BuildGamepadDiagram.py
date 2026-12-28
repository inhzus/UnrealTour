"""Generate UnrealTour High-DPI Textless Monochrome Technical Gamepad Diagram.

Produces:
    Tools/UI/BindingsAssets/T_UT_GamepadDiagram.png  (1024x640 RGBA, 4x supersampled)

Design contract (Owner-Approved Item 357 / Item 364, Scheme A2 Anti-Cartoon):
    - Strictly TEXTLESS (zero baked letters/strings anywhere in the PNG so Slate
      renders crisp dynamic 1080p/4K button glyphs, leader lines & EN/zh-CN callouts).
    - Strictly MONOCHROME matte-obsidian & machined steel line-art with subtle
      champagne-brass (#C9A96E) trigger edge accents (ZERO rainbow Xbox face buttons).
    - Exact normalized [0..1] anchor coordinate map synchronized 1:1 with
      Source/UnrealTour/Menu/TourInputBindingsData.h.

Usage:
    python Tools/UI/BuildGamepadDiagram.py
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import List, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Tools" / "UI" / "BindingsAssets"
OUT_PNG = OUT_DIR / "T_UT_GamepadDiagram.png"

WIDTH = 1024
HEIGHT = 640
SS = 4  # 4x supersampling -> 4096x2560 master downsampled with Lanczos

# Exact SVG -> 1024x640 linear transform (centered at 512, 320; scale = 1.92)
SVG_CX = 560.0
SVG_CY = 264.0
SCALE = 1.92


def pt(svg_x: float, svg_y: float) -> Tuple[float, float]:
    """Map authoritative preview SVG coordinates to supersampled pixel space."""
    x = (WIDTH * 0.5 + (svg_x - SVG_CX) * SCALE) * SS
    y = (HEIGHT * 0.5 + (svg_y - SVG_CY) * SCALE) * SS
    return (x, y)


def r_px(svg_r: float) -> float:
    return svg_r * SCALE * SS


def quad_bezier(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    steps: int = 48,
) -> List[Tuple[float, float]]:
    out: List[Tuple[float, float]] = []
    for i in range(1, steps + 1):
        t = i / steps
        u = 1.0 - t
        x = u * u * p0[0] + 2.0 * u * t * p1[0] + t * t * p2[0]
        y = u * u * p0[1] + 2.0 * u * t * p1[1] + t * t * p2[1]
        out.append((x, y))
    return out


def cubic_bezier(
    p0: Tuple[float, float],
    p1: Tuple[float, float],
    p2: Tuple[float, float],
    p3: Tuple[float, float],
    steps: int = 64,
) -> List[Tuple[float, float]]:
    out: List[Tuple[float, float]] = []
    for i in range(1, steps + 1):
        t = i / steps
        u = 1.0 - t
        x = (
            u * u * u * p0[0]
            + 3.0 * u * u * t * p1[0]
            + 3.0 * u * t * t * p2[0]
            + t * t * t * p3[0]
        )
        y = (
            u * u * u * p0[1]
            + 3.0 * u * u * t * p1[1]
            + 3.0 * u * t * t * p2[1]
            + t * t * t * p3[1]
        )
        out.append((x, y))
    return out


def sample_svg_shape(segments: Sequence[Tuple], closed: bool = True) -> List[Tuple[float, float]]:
    """Evaluate a list of ('M', x, y), ('L', x, y), ('Q', cx, cy, x, y), ('C', c1x, c1y, c2x, c2y, x, y)."""
    pts: List[Tuple[float, float]] = []
    cur = (0.0, 0.0)
    for seg in segments:
        op = seg[0]
        if op == "M":
            cur = pt(seg[1], seg[2])
            pts.append(cur)
        elif op == "L":
            nxt = pt(seg[1], seg[2])
            pts.append(nxt)
            cur = nxt
        elif op == "Q":
            c = pt(seg[1], seg[2])
            nxt = pt(seg[3], seg[4])
            pts.extend(quad_bezier(cur, c, nxt, steps=48))
            cur = nxt
        elif op == "C":
            c1 = pt(seg[1], seg[2])
            c2 = pt(seg[3], seg[4])
            nxt = pt(seg[5], seg[6])
            pts.extend(cubic_bezier(cur, c1, c2, nxt, steps=64))
            cur = nxt
        else:
            raise ValueError(f"Unknown segment op: {op}")
    if closed and pts and pts[0] != pts[-1]:
        pts.append(pts[0])
    return pts


def draw_polyline(
    draw: ImageDraw.ImageDraw,
    pts: Sequence[Tuple[float, float]],
    color: Tuple[int, int, int, int],
    width_svg: float,
) -> None:
    w = max(1, int(round(width_svg * SCALE * SS)))
    draw.line(list(pts), fill=color, width=w, joint="curve")


def draw_translucent_polyline(
    canvas: Image.Image,
    pts: Sequence[Tuple[float, float]],
    rgb: Tuple[int, int, int],
    alpha: int,
    width_svg: float,
) -> None:
    """Draw a semi-transparent polyline with 100% uniform opacity (zero segment-overlap stacking)."""
    layer = Image.new("RGBA", canvas.size, (0, 0, 0, 0))
    ldraw = ImageDraw.Draw(layer)
    w = max(1, int(round(width_svg * SCALE * SS)))
    ldraw.line(list(pts), fill=(rgb[0], rgb[1], rgb[2], 255), width=w, joint="curve")
    arr = np.asarray(layer, dtype=np.uint8).copy()
    arr[..., 3] = ((arr[..., 3].astype(np.uint16) * alpha) // 255).astype(np.uint8)
    canvas.alpha_composite(Image.fromarray(arr, mode="RGBA"))


def draw_circle(
    draw: ImageDraw.ImageDraw,
    svg_cx: float,
    svg_cy: float,
    svg_r: float,
    fill: Tuple[int, int, int, int] | None = None,
    outline: Tuple[int, int, int, int] | None = None,
    width_svg: float = 1.2,
) -> None:
    cx, cy = pt(svg_cx, svg_cy)
    r = r_px(svg_r)
    bbox = [cx - r, cy - r, cx + r, cy + r]
    w = max(1, int(round(width_svg * SCALE * SS))) if outline else 0
    draw.ellipse(bbox, fill=fill, outline=outline, width=w)


def draw_chassis_gradient_fill(
    canvas: Image.Image,
    poly: Sequence[Tuple[float, float]],
    top_rgb: Tuple[int, int, int],
    bot_rgb: Tuple[int, int, int],
) -> None:
    """Fill a polygon with a subtle vertical machined-metal gradient inside alpha mask."""
    w, h = canvas.size
    mask = Image.new("L", (w, h), 0)
    ImageDraw.Draw(mask).polygon(list(poly), fill=255)
    mask_arr = np.asarray(mask, dtype=np.uint8)
    ys = np.nonzero(mask_arr)[0]
    y_min, y_max = int(ys.min()), int(ys.max())
    grad = np.zeros((h, 1, 3), dtype=np.float32)
    t = np.clip((np.arange(h, dtype=np.float32) - y_min) / max(1.0, float(y_max - y_min)), 0.0, 1.0)
    for c in range(3):
        grad[:, 0, c] = top_rgb[c] * (1.0 - t) + bot_rgb[c] * t
    rgba = np.zeros((h, w, 4), dtype=np.uint8)
    rgba[..., :3] = np.clip(np.rint(grad), 0, 255).astype(np.uint8)
    rgba[..., 3] = mask_arr
    layer = Image.fromarray(rgba, mode="RGBA")
    canvas.alpha_composite(layer)


def build_diagram() -> Image.Image:
    W, H = WIDTH * SS, HEIGHT * SS
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    draw = ImageDraw.Draw(img, "RGBA")

    # -----------------------------------------------------------------------
    # 1. Triggers (LT / RT) behind shoulder line — textless with brass lip
    # -----------------------------------------------------------------------
    lt_poly = sample_svg_shape([
        ("M", 406, 156),
        ("L", 418, 124),
        ("Q", 422, 116, 432, 116),
        ("L", 464, 116),
        ("Q", 472, 116, 474, 124),
        ("L", 478, 154),
    ], closed=True)
    rt_poly = sample_svg_shape([
        ("M", 714, 156),
        ("L", 702, 124),
        ("Q", 698, 116, 688, 116),
        ("L", 656, 116),
        ("Q", 648, 116, 646, 124),
        ("L", 642, 154),
    ], closed=True)

    for trig in (lt_poly, rt_poly):
        draw_chassis_gradient_fill(img, trig, (0x18, 0x20, 0x2D), (0x0E, 0x13, 0x1C))
        draw_polyline(draw, trig, (0x5A, 0x6A, 0x84, 245), 1.45)

    # Champagne-brass subtle top mechanical lip bars on triggers
    draw_polyline(draw, [pt(426, 122), pt(462, 122)], (0xC9, 0xA9, 0x6E, 235), 2.1)
    draw_polyline(draw, [pt(658, 122), pt(694, 122)], (0xC9, 0xA9, 0x6E, 235), 2.1)

    # -----------------------------------------------------------------------
    # 2. Shoulder Bumpers (LB / RB)
    # -----------------------------------------------------------------------
    lb_poly = sample_svg_shape([
        ("M", 398, 184),
        ("Q", 408, 156, 446, 154),
        ("L", 490, 154),
        ("Q", 496, 154, 496, 160),
        ("L", 494, 178),
        ("L", 398, 186),
    ], closed=True)
    rb_poly = sample_svg_shape([
        ("M", 722, 184),
        ("Q", 712, 156, 674, 154),
        ("L", 630, 154),
        ("Q", 624, 154, 624, 160),
        ("L", 626, 178),
        ("L", 722, 186),
    ], closed=True)

    for bump in (lb_poly, rb_poly):
        draw_chassis_gradient_fill(img, bump, (0x22, 0x2B, 0x3B), (0x15, 0x1C, 0x27))
        draw_polyline(draw, bump, (0x74, 0x86, 0xA2, 245), 1.45)

    # Subtle specular bevel line along top of LB / RB (uniform single-pass opacity)
    draw_translucent_polyline(img, sample_svg_shape([("M", 408, 168), ("Q", 422, 159, 446, 158), ("L", 488, 158)], closed=False), (0xFF, 0xFF, 0xFF), 42, 0.9)
    draw_translucent_polyline(img, sample_svg_shape([("M", 712, 168), ("Q", 698, 159, 674, 158), ("L", 632, 158)], closed=False), (0xFF, 0xFF, 0xFF), 42, 0.9)

    # -----------------------------------------------------------------------
    # 3. Outer Controller Chassis Shell (matte obsidian machined silhouette)
    # -----------------------------------------------------------------------
    outer_shell = sample_svg_shape([
        ("M", 400, 186),
        ("C", 424, 176, 476, 176, 514, 182),
        ("L", 606, 182),
        ("C", 644, 176, 696, 176, 720, 186),
        ("C", 742, 196, 754, 226, 760, 278),
        ("C", 766, 330, 766, 376, 742, 396),
        ("C", 722, 412, 698, 400, 680, 374),
        ("C", 664, 352, 648, 338, 622, 338),
        ("L", 498, 338),
        ("C", 472, 338, 456, 352, 440, 374),
        ("C", 422, 400, 398, 412, 378, 396),
        ("C", 354, 376, 354, 330, 360, 278),
        ("C", 366, 226, 378, 196, 400, 186),
    ], closed=True)

    draw_chassis_gradient_fill(img, outer_shell, (0x16, 0x1D, 0x29), (0x0D, 0x11, 0x19))

    # Inner architectural contour line
    inner_shell = sample_svg_shape([
        ("M", 408, 196),
        ("C", 430, 188, 476, 188, 514, 193),
        ("L", 606, 193),
        ("C", 644, 188, 690, 188, 712, 196),
        ("C", 730, 205, 741, 232, 746, 278),
        ("C", 751, 322, 750, 364, 732, 381),
        ("C", 719, 392, 702, 382, 687, 360),
        ("C", 669, 334, 650, 326, 622, 326),
        ("L", 498, 326),
        ("C", 470, 326, 451, 334, 433, 360),
        ("C", 418, 382, 401, 392, 388, 381),
        ("C", 370, 364, 369, 322, 374, 278),
        ("C", 379, 232, 390, 205, 408, 196),
    ], closed=True)
    draw_translucent_polyline(img, inner_shell, (0xFF, 0xFF, 0xFF), 28, 0.95)

    # Ergonomic handle grip panel seams
    left_seam = sample_svg_shape([("M", 412, 292), ("Q", 402, 332, 414, 374)], closed=False)
    right_seam = sample_svg_shape([("M", 708, 292), ("Q", 718, 332, 706, 374)], closed=False)
    draw_translucent_polyline(img, left_seam, (0xFF, 0xFF, 0xFF), 36, 0.95)
    draw_translucent_polyline(img, right_seam, (0xFF, 0xFF, 0xFF), 36, 0.95)

    # Subtle center technical division line (between top guide & lower bridge)
    draw_translucent_polyline(img, [pt(528, 193), pt(592, 193)], (0xC9, 0xA9, 0x6E), 110, 1.1)
    draw_translucent_polyline(img, [pt(514, 326), pt(606, 326)], (0xFF, 0xFF, 0xFF), 40, 0.95)

    # Crisp outer shell engineering stroke
    draw_polyline(draw, outer_shell, (0x62, 0x74, 0x92, 250), 1.85)

    # -----------------------------------------------------------------------
    # 4. Center Guide Emblem (decorative monochrome X mark)
    # -----------------------------------------------------------------------
    draw_circle(draw, 560, 212, 13.5, fill=(0x0C, 0x10, 0x17, 255), outline=(0x55, 0x65, 0x7E, 180), width_svg=1.2)
    draw_circle(draw, 560, 212, 9.5, fill=None, outline=(0xFF, 0xFF, 0xFF, 24), width_svg=0.8)
    draw_polyline(draw, [pt(554.5, 206.5), pt(565.5, 217.5)], (0x84, 0x93, 0xAB, 150), 1.3)
    draw_polyline(draw, [pt(565.5, 206.5), pt(554.5, 217.5)], (0x84, 0x93, 0xAB, 150), 1.3)

    # -----------------------------------------------------------------------
    # 5. Center Functional Buttons: VIEW (left, double squares) & MENU (right, 3 bars)
    # -----------------------------------------------------------------------
    # VIEW button
    draw_circle(draw, 518, 238, 11.5, fill=(0x19, 0x21, 0x2F, 255), outline=(0x8A, 0x9B, 0xB5, 220), width_svg=1.25)
    # Pure iconographic double-window glyph (textless)
    def rect_pts(x: float, y: float, w: float, h: float) -> List[Tuple[float, float]]:
        return [pt(x, y), pt(x + w, y), pt(x + w, y + h), pt(x, y + h), pt(x, y)]

    draw_polyline(draw, rect_pts(513.0, 233.0, 6.2, 6.2), (0xF4, 0xF3, 0xEF, 235), 1.1)
    front_sq = rect_pts(516.8, 236.8, 6.2, 6.2)
    draw.polygon(front_sq[:-1], fill=(0x19, 0x21, 0x2F, 255))
    draw_polyline(draw, front_sq, (0xF4, 0xF3, 0xEF, 245), 1.1)

    # MENU button
    draw_circle(draw, 602, 238, 11.5, fill=(0x19, 0x21, 0x2F, 255), outline=(0x8A, 0x9B, 0xB5, 220), width_svg=1.25)
    for dy in (-3.6, 0.0, 3.6):
        draw_polyline(draw, [pt(596.0, 238.0 + dy), pt(608.0, 238.0 + dy)], (0xF4, 0xF3, 0xEF, 245), 1.35)

    # -----------------------------------------------------------------------
    # 6. Thumbsticks: Left (448, 242) & Right (614, 306) — textless machined rings
    # -----------------------------------------------------------------------
    for sx, sy in ((448.0, 242.0), (614.0, 306.0)):
        # Recessed socket well
        draw_circle(draw, sx, sy, 27.5, fill=(0x0B, 0x0F, 0x16, 255), outline=(0x4C, 0x5A, 0x72, 180), width_svg=1.25)
        # Subtle cardinal tick notches on socket well
        for ang_deg in (0, 90, 180, 270):
            rad = math.radians(ang_deg)
            p_a = pt(sx + 22.5 * math.cos(rad), sy + 22.5 * math.sin(rad))
            p_b = pt(sx + 26.0 * math.cos(rad), sy + 26.0 * math.sin(rad))
            draw_polyline(draw, [p_a, p_b], (0xFF, 0xFF, 0xFF, 45), 0.9)
        # Machined stick cap outer ring
        draw_circle(draw, sx, sy, 19.5, fill=(0x1B, 0x24, 0x33, 255), outline=(0x8D, 0x9F, 0xBA, 235), width_svg=1.45)
        # Inner concave dome
        draw_circle(draw, sx, sy, 13.5, fill=(0x10, 0x16, 0x20, 255), outline=(0x56, 0x67, 0x80, 150), width_svg=1.0)

    # -----------------------------------------------------------------------
    # 7. D-Pad (498, 306): recessed dish + machined monochrome cross
    # -----------------------------------------------------------------------
    draw_circle(draw, 498, 306, 24.5, fill=(0x0B, 0x0F, 0x16, 255), outline=(0x48, 0x56, 0x6D, 175), width_svg=1.2)
    dpad_poly = sample_svg_shape([
        ("M", 492, 288),
        ("L", 504, 288),
        ("L", 504, 300),
        ("L", 516, 300),
        ("L", 516, 312),
        ("L", 504, 312),
        ("L", 504, 324),
        ("L", 492, 324),
        ("L", 492, 312),
        ("L", 480, 312),
        ("L", 480, 300),
        ("L", 492, 300),
    ], closed=True)
    draw_chassis_gradient_fill(img, dpad_poly, (0x20, 0x29, 0x39), (0x15, 0x1C, 0x27))
    draw_polyline(draw, dpad_poly, (0x7D, 0x90, 0xAC, 235), 1.25)
    # Center concave pivot dimple
    draw_circle(draw, 498, 306, 3.4, fill=(0x0B, 0x0F, 0x16, 255), outline=(0x4E, 0x5C, 0x73, 140), width_svg=0.8)

    # -----------------------------------------------------------------------
    # 8. Monochrome Etched Face Button Housings (Y, B, A active; X subdued)
    #    ZERO cartoon colors, ZERO baked letters!
    # -----------------------------------------------------------------------
    face_buttons = [
        (668.0, 212.0, True),   # Y (Top)
        (696.0, 240.0, True),   # B (Right)
        (668.0, 268.0, True),   # A (Bottom)
        (640.0, 240.0, False),  # X (Left — menu-only / unbound on track)
    ]
    for fx, fy, b_active in face_buttons:
        # Subtle recessed bezel shadow
        draw_circle(draw, fx, fy + 0.8, 14.0, fill=(0x07, 0x0A, 0x0F, 185), outline=None)
        if b_active:
            draw_circle(draw, fx, fy, 13.2, fill=(0x1A, 0x22, 0x31, 255), outline=(0x8A, 0x9C, 0xB8, 240), width_svg=1.45)
            draw_circle(draw, fx, fy, 10.2, fill=None, outline=(0xFF, 0xFF, 0xFF, 28), width_svg=0.8)
        else:
            draw_circle(draw, fx, fy, 13.2, fill=(0x13, 0x19, 0x24, 255), outline=(0x55, 0x63, 0x7A, 175), width_svg=1.2)

    # Downsample 4x -> crisp 1024x640 RGBA
    final = img.resize((WIDTH, HEIGHT), Image.Resampling.LANCZOS)
    return final


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    diagram = build_diagram()
    diagram.save(OUT_PNG, format="PNG", optimize=True)

    # Self-verify dimensions, mode, and alpha bounds
    with Image.open(OUT_PNG) as im:
        assert im.format == "PNG" and im.mode == "RGBA" and im.size == (WIDTH, HEIGHT), (
            f"Unexpected output: {im.format} {im.mode} {im.size}"
        )
        arr = np.asarray(im)
        assert arr[..., 3].max() >= 245 and arr[..., 3].min() == 0, "Expected crisp alpha silhouette"
        # Verify transparent border margins (zero clipping at canvas edges)
        assert arr[0, :, 3].max() == 0 and arr[-1, :, 3].max() == 0
        assert arr[:, 0, 3].max() == 0 and arr[:, -1, 3].max() == 0
    print(f"[BuildGamepadDiagram] Wrote {OUT_PNG.relative_to(ROOT)} ({WIDTH}x{HEIGHT} RGBA, {OUT_PNG.stat().st_size:,} bytes)")


if __name__ == "__main__":
    main()
