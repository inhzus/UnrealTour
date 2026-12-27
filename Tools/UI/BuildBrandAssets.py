"""Generate UnrealTour Brand Identity v6 Option A ("横画斜切 UT") master assets.

Authoritative vector source:
    unrealtour_brand_icon_draft_v6.html — Card "A · 横画断开" (owner-approved v6-A)
    item293_brand_icon_spec.md — UE target specs & dark/light color tokens

Outputs (all reproducible from exact embedded SVG path geometry, 4x–16x supersampled):
    1. Build/Windows/Application.ico
         32-bit RGBA multi-layer Windows icon: 16, 20, 24, 32, 40, 48, 64, 128, 256 px
    2. Content/Splash/Splash.bmp
         1920x1080 24-bit RGB dark #10161E splash with centered 800x160 v6-A lockup
    3. Content/Splash/EdSplash.bmp
         720x370 24-bit RGB dark #10161E Unreal Editor splash with centered 480x96 lockup
    4. Tools/UI/BrandAssets/ (high-res PNG sources for UE /Game/UI/Brand/ import):
         - T_UT_Lockup_Dark.png   (2000x400 RGBA, #C2FA39 emblem + #F5F7FB wordmark)
         - T_UT_Lockup_Light.png  (2000x400 RGBA, #487200 emblem + #10161E wordmark)
         - T_UT_Emblem.png        (512x512  RGBA, #FFFFFF white-on-transparent mask)
         - T_UT_LoadBadge.png     (512x512  RGBA, #C2FA39 emblem with bottom bar reserve)
    5. Docs/UI/brand-v6a/ (visual QA contact sheets & previews):
         - ico-contact-sheet.png
         - brand-assets-preview.png
         - splash-preview.png

Usage:
    mise exec -- python Tools/UI/BuildBrandAssets.py
"""

from __future__ import annotations

import io
import math
import re
import struct
from pathlib import Path
from typing import Iterable, List, Sequence, Tuple

import numpy as np
from PIL import Image, ImageDraw, ImageFont

# ---------------------------------------------------------------------------
# Paths
# ---------------------------------------------------------------------------
ROOT = Path(__file__).resolve().parents[2]
ICO_OUT = ROOT / "Build" / "Windows" / "Application.ico"
SPLASH_OUT = ROOT / "Content" / "Splash" / "Splash.bmp"
EDSPLASH_OUT = ROOT / "Content" / "Splash" / "EdSplash.bmp"
MASTERS_DIR = ROOT / "Tools" / "UI" / "BrandAssets"
DOCS_DIR = ROOT / "Docs" / "UI" / "brand-v6a"

# ---------------------------------------------------------------------------
# Exact Owner-Approved v6 Option A ("横画斜切 UT") Palette & SVG Geometry
# ---------------------------------------------------------------------------
COLOR_LIME_DARK_BG = (0xC2, 0xFA, 0x39)   # #C2FA39 — icon background & dark-bg emblem
COLOR_LIME_LIGHT_BG = (0x48, 0x72, 0x00)  # #487200 — light-bg emblem (item293 spec)
COLOR_DARK_INK = (0x10, 0x16, 0x1E)       # #10161E — icon foreground, light-bg wordmark, splash bg
COLOR_LIGHT_PAPER = (0xF5, 0xF7, 0xFB)    # #F5F7FB — dark-bg wordmark
COLOR_LIGHT_BG = (0xED, 0xF0, 0xF3)       # #EDF0F3 — light preview surface
COLOR_PURE_WHITE = (0xFF, 0xFF, 0xFF)     # #FFFFFF — T_UT_Emblem tintable mask

# Exact v6.html Option A ("A · 横画断开") UT monogram path:
UT_EMBLEM_PATH = (
    "M0 0H19V49Q19 58 28 58H31Q40 58 40 49V25H59V50Q59 76 31 76H27Q0 76 0 50Z"
    "M25 0H59L48 18H25Z"
    "M66 0H101L96 18H84V76H65V18H55Z"
)

# Exact v6.html custom geometric wordmark paths (UNREALTOUR, fill-rule="evenodd"):
WORDMARK_GLYPHS: Tuple[Tuple[float, str], ...] = (
    (0.0,   "M0 0H8V22Q8 25 11 25H17Q20 25 20 22V0H28V22Q28 32 18 32H10Q0 32 0 22Z"),
    (31.0,  "M0 32V0H8L21 19V0H28V32H20L7 13V32Z"),
    (62.0,  "M0 32V0H19Q28 0 28 9V12Q28 19 21 20L29 32H20L13 21H8V32ZM8 7V14H17Q20 14 20 11V10Q20 7 17 7Z"),
    (93.0,  "M0 0H26V7H8V12.5H23V19H8V25H26V32H0Z"),
    (122.0, "M0 32L11 0H22L33 32H24L22 26H10L8 32ZM12 19H20L16 7Z"),
    (158.0, "M0 0H8V25H24V32H0Z"),
    (185.0, "M0 0H28V7H18V32H10V7H0Z"),
    (216.0, "M10 0H19Q29 0 29 10V22Q29 32 19 32H10Q0 32 0 22V10Q0 0 10 0ZM11 7Q8 7 8 10V22Q8 25 11 25H18Q21 25 21 22V10Q21 7 18 7Z"),
    (248.0, "M0 0H8V22Q8 25 11 25H17Q20 25 20 22V0H28V22Q28 32 18 32H10Q0 32 0 22Z"),
    (279.0, "M0 32V0H19Q28 0 28 9V12Q28 19 21 20L29 32H20L13 21H8V32ZM8 7V14H17Q20 14 20 11V10Q20 7 17 7Z"),
)

ICO_SIZES: Tuple[int, ...] = (16, 20, 24, 32, 40, 48, 64, 128, 256)

# ---------------------------------------------------------------------------
# 2D Affine Transform Helpers (exact SVG matrix composition)
# ---------------------------------------------------------------------------
Mat2D = Tuple[float, float, float, float, float, float]  # (a, b, c, d, e, f)


def mat_identity() -> Mat2D:
    return (1.0, 0.0, 0.0, 1.0, 0.0, 0.0)


def mat_mul(m1: Mat2D, m2: Mat2D) -> Mat2D:
    a1, b1, c1, d1, e1, f1 = m1
    a2, b2, c2, d2, e2, f2 = m2
    return (
        a1 * a2 + c1 * b2,
        b1 * a2 + d1 * b2,
        a1 * c2 + c1 * d2,
        b1 * c2 + d1 * d2,
        a1 * e2 + c1 * f2 + e1,
        b1 * e2 + d1 * f2 + f1,
    )


def mat_translate(tx: float, ty: float = 0.0) -> Mat2D:
    return (1.0, 0.0, 0.0, 1.0, tx, ty)


def mat_scale(sx: float, sy: float | None = None) -> Mat2D:
    if sy is None:
        sy = sx
    return (sx, 0.0, 0.0, sy, 0.0, 0.0)


def mat_skew_x(deg: float) -> Mat2D:
    return (1.0, 0.0, math.tan(math.radians(deg)), 1.0, 0.0, 0.0)


def apply_mat(m: Mat2D, pts: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    a, b, c, d, e, f = m
    return [(a * x + c * y + e, b * x + d * y + f) for x, y in pts]


# ---------------------------------------------------------------------------
# Exact SVG Path Parser (M, L, H, V, Q, Z) -> Subpath Polygons
# ---------------------------------------------------------------------------
_TOKEN_RE = re.compile(r"[MLHVQZmlhvqz]|[-+]?(?:\d*\.\d+|\d+)(?:[eE][-+]?\d+)?")


def parse_svg_path(d: str, curve_steps: int = 64) -> List[List[Tuple[float, float]]]:
    """Parse an SVG path string into closed subpath polygons with finely subdivided Q curves."""
    tokens = _TOKEN_RE.findall(d)
    idx = 0
    cmd = ""
    cx = cy = 0.0
    sx = sy = 0.0
    subpaths: List[List[Tuple[float, float]]] = []
    current: List[Tuple[float, float]] = []

    def next_float() -> float:
        nonlocal idx
        val = float(tokens[idx])
        idx += 1
        return val

    while idx < len(tokens):
        tok = tokens[idx]
        if tok.isalpha():
            cmd = tok
            idx += 1
            if cmd in ("Z", "z"):
                if current:
                    subpaths.append(current)
                    current = []
                cx, cy = sx, sy
                continue

        if cmd == "M":
            x, y = next_float(), next_float()
            if current:
                subpaths.append(current)
            current = [(x, y)]
            cx = sx = x
            cy = sy = y
            cmd = "L"
        elif cmd == "L":
            x, y = next_float(), next_float()
            current.append((x, y))
            cx, cy = x, y
        elif cmd == "H":
            x = next_float()
            current.append((x, cy))
            cx = x
        elif cmd == "V":
            y = next_float()
            current.append((cx, y))
            cy = y
        elif cmd == "Q":
            qx, qy = next_float(), next_float()
            x, y = next_float(), next_float()
            x0, y0 = cx, cy
            for step in range(1, curve_steps + 1):
                t = step / curve_steps
                u = 1.0 - t
                px = u * u * x0 + 2.0 * u * t * qx + t * t * x
                py = u * u * y0 + 2.0 * u * t * qy + t * t * y
                current.append((px, py))
            cx, cy = x, y
        else:
            raise ValueError(f"Unsupported SVG path command: {cmd!r}")

    if current:
        subpaths.append(current)
    return subpaths


def make_rounded_rect_polygon(
    width: float, height: float, rx: float, arc_steps: int = 64
) -> List[Tuple[float, float]]:
    """Build exact rounded rectangle polygon in [0, width] x [0, height]."""
    r = min(rx, width * 0.5, height * 0.5)
    corners = [
        (width - r, r, -math.pi * 0.5, 0.0),               # Top-right
        (width - r, height - r, 0.0, math.pi * 0.5),       # Bottom-right
        (r, height - r, math.pi * 0.5, math.pi),           # Bottom-left
        (r, r, math.pi, math.pi * 1.5),                    # Top-left
    ]
    pts: List[Tuple[float, float]] = []
    for cx, cy, a0, a1 in corners:
        for step in range(arc_steps + 1):
            ang = a0 + (a1 - a0) * (step / arc_steps)
            pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


# ---------------------------------------------------------------------------
# Exact Supersampled Coverage Rasterizer (supports nonzero & evenodd)
# ---------------------------------------------------------------------------
def rasterize_subpaths_coverage(
    width: int,
    height: int,
    subpaths: Sequence[Sequence[Tuple[float, float]]],
    ss: int = 8,
    fill_rule: str = "evenodd",
) -> np.ndarray:
    """Rasterize transformed subpaths in target pixel space to float32 [0..1] coverage mask.

    Uses exact `ss x ss` supersampling with subpixel center alignment (`coord * ss - 0.5`)
    and exact `ss x ss` box-area averaging. For `evenodd`, each subpath is rasterized
    independently and XOR-combined so letter counters (R, A, O) punch out cleanly.
    """
    sw = width * ss
    sh = height * ss
    acc = np.zeros((sh, sw), dtype=np.uint8)

    for poly in subpaths:
        if len(poly) < 3:
            continue
        # Shift by -0.5 in supersampled pixel coordinates so SVG [0, W] maps
        # symmetrically to subpixel centers 0.5 .. (W*ss - 0.5).
        scaled = [(x * ss - 0.5, y * ss - 0.5) for x, y in poly]
        tmp = Image.new("L", (sw, sh), 0)
        ImageDraw.Draw(tmp).polygon(scaled, fill=1)
        arr = np.asarray(tmp, dtype=np.uint8)
        if fill_rule == "evenodd":
            acc ^= arr
        else:
            acc |= arr

    # Exact area average over each ss x ss pixel cell
    cov = acc.reshape(height, ss, width, ss).mean(axis=(1, 3), dtype=np.float32)
    return cov


def srgb_to_linear(c: np.ndarray) -> np.ndarray:
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def linear_to_srgb(c: np.ndarray) -> np.ndarray:
    c = np.clip(c, 0.0, 1.0)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * (c ** (1.0 / 2.4)) - 0.055)


def to_u8(x: np.ndarray) -> np.ndarray:
    return np.clip(np.rint(x * 255.0), 0.0, 255.0).astype(np.uint8)


# ---------------------------------------------------------------------------
# Brand Asset Builders
# ---------------------------------------------------------------------------
def rasterize_rounded_rect_coverage(
    width: int, height: int, rx: float, ss: int = 8
) -> np.ndarray:
    """Compute mathematically exact, perfectly symmetric rounded-rect coverage on ss x ss grid."""
    sw = width * ss
    sh = height * ss
    # Exact subpixel center coordinates in [0, width] x [0, height]
    xs = (np.arange(sw, dtype=np.float32) + 0.5) / float(ss)
    ys = (np.arange(sh, dtype=np.float32) + 0.5) / float(ss)
    hx = width * 0.5
    hy = height * 0.5
    r = min(float(rx), hx, hy)
    dx = np.maximum(np.abs(xs - hx) - (hx - r), 0.0)[None, :]
    dy = np.maximum(np.abs(ys - hy) - (hy - r), 0.0)[:, None]
    inside = (dx * dx + dy * dy <= r * r).astype(np.float32)
    return inside.reshape(height, ss, width, ss).mean(axis=(1, 3), dtype=np.float32)


def render_app_icon(size: int) -> Image.Image:
    """Render exact v6-A 256x256 squircle app icon at `size x size` RGBA."""
    # Higher supersampling for small icon sizes preserves optical crispness and the diagonal bar cut
    if size <= 24:
        ss = 16
    elif size <= 64:
        ss = 12
    elif size <= 128:
        ss = 8
    else:
        ss = 6

    scale = size / 256.0
    m_canvas = mat_scale(scale)

    # 1. Exact symmetric outer rounded rectangle: rect(0, 0, 256, 256, rx=52)
    bg_cov = rasterize_rounded_rect_coverage(size, size, 52.0 * scale, ss=ss)

    # 2. Emblem: translate(32 32) scale(1.5) -> translate(25 26) skewX(-15)
    m_emblem = mat_mul(
        m_canvas,
        mat_mul(
            mat_mul(mat_translate(32.0, 32.0), mat_scale(1.5)),
            mat_mul(mat_translate(25.0, 26.0), mat_skew_x(-15.0)),
        ),
    )
    emblem_polys = [apply_mat(m_emblem, sp) for sp in parse_svg_path(UT_EMBLEM_PATH, curve_steps=64)]
    fg_cov = rasterize_subpaths_coverage(size, size, emblem_polys, ss=ss, fill_rule="nonzero")

    # Standard sRGB coverage compositing (matches browser SVG rendering of v6.html 1:1
    # and keeps 16/20/24 px dark strokes crisp and legible).
    bg_srgb = np.array(COLOR_LIME_DARK_BG, dtype=np.float32) / 255.0
    fg_srgb = np.array(COLOR_DARK_INK, dtype=np.float32) / 255.0
    t = fg_cov[..., None]
    out_srgb = bg_srgb * (1.0 - t) + fg_srgb * t

    rgba = np.empty((size, size, 4), dtype=np.uint8)
    rgba[..., :3] = to_u8(out_srgb)
    # Keep lime RGB on outer transparent corners (alpha=0) so bilinear filtering never dark-fringes
    rgba[..., 3] = to_u8(bg_cov)
    return Image.fromarray(rgba, mode="RGBA")


def render_lockup(
    width: int,
    height: int,
    emblem_rgb: Tuple[int, int, int],
    wordmark_rgb: Tuple[int, int, int],
    ss: int = 4,
) -> Image.Image:
    """Render exact v6-A horizontal lockup (viewBox 0 0 400 80) to transparent RGBA."""
    assert width * 80 == height * 400, f"Lockup must preserve exact 5:1 aspect ratio, got {width}x{height}"
    scale = width / 400.0
    m_canvas = mat_scale(scale)

    # 1. Emblem: translate(2 4) scale(.5625) -> translate(25 26) skewX(-15)
    m_emblem = mat_mul(
        m_canvas,
        mat_mul(
            mat_mul(mat_translate(2.0, 4.0), mat_scale(0.5625)),
            mat_mul(mat_translate(25.0, 26.0), mat_skew_x(-15.0)),
        ),
    )
    emblem_polys = [apply_mat(m_emblem, sp) for sp in parse_svg_path(UT_EMBLEM_PATH, curve_steps=64)]
    emblem_cov = rasterize_subpaths_coverage(width, height, emblem_polys, ss=ss, fill_rule="nonzero")

    # 2. Wordmark: translate(87 24) skewX(-15) -> per-glyph translate(dx 0), fill-rule="evenodd"
    m_word_group = mat_mul(m_canvas, mat_mul(mat_translate(87.0, 24.0), mat_skew_x(-15.0)))
    word_cov = np.zeros((height, width), dtype=np.float32)
    for dx, d in WORDMARK_GLYPHS:
        m_glyph = mat_mul(m_word_group, mat_translate(dx, 0.0))
        glyph_polys = [apply_mat(m_glyph, sp) for sp in parse_svg_path(d, curve_steps=48)]
        g_cov = rasterize_subpaths_coverage(width, height, glyph_polys, ss=ss, fill_rule="evenodd")
        word_cov = np.maximum(word_cov, g_cov)

    # Emblem (x < ~74 in 400-space) and wordmark (x > ~78 in 400-space) are strictly disjoint.
    # Fill transparent RGB with each half's own color so GPU bilinear sampling produces ZERO dark halos.
    split_x = int(round(76.0 * scale))
    rgba = np.empty((height, width, 4), dtype=np.uint8)
    rgba[:, :split_x, 0] = emblem_rgb[0]
    rgba[:, :split_x, 1] = emblem_rgb[1]
    rgba[:, :split_x, 2] = emblem_rgb[2]
    rgba[:, split_x:, 0] = wordmark_rgb[0]
    rgba[:, split_x:, 1] = wordmark_rgb[1]
    rgba[:, split_x:, 2] = wordmark_rgb[2]

    # Exact blend on any theoretical overlap pixel (safety guard)
    both = (emblem_cov > 0.0) & (word_cov > 0.0)
    if np.any(both):
        tot = np.maximum(emblem_cov + word_cov, 1e-6)
        w_e = emblem_cov[both] / tot[both]
        w_w = word_cov[both] / tot[both]
        for ch in range(3):
            rgba[..., ch][both] = np.clip(
                np.rint(emblem_rgb[ch] * w_e + wordmark_rgb[ch] * w_w), 0, 255
            ).astype(np.uint8)

    alpha = np.clip(emblem_cov + word_cov, 0.0, 1.0)
    rgba[..., 3] = to_u8(alpha)
    return Image.fromarray(rgba, mode="RGBA")


def render_emblem_square(
    size: int,
    rgb: Tuple[int, int, int],
    outer_transform: Mat2D,
    ss: int = 4,
) -> Image.Image:
    """Render v6-A emblem inside 128x128 viewBox scaled to `size x size` RGBA with pure RGB bleed."""
    m_canvas = mat_scale(size / 128.0)
    m_inner = mat_mul(mat_translate(25.0, 26.0), mat_skew_x(-15.0))
    m_total = mat_mul(m_canvas, mat_mul(outer_transform, m_inner))
    polys = [apply_mat(m_total, sp) for sp in parse_svg_path(UT_EMBLEM_PATH, curve_steps=64)]
    cov = rasterize_subpaths_coverage(size, size, polys, ss=ss, fill_rule="nonzero")

    rgba = np.empty((size, size, 4), dtype=np.uint8)
    rgba[..., 0] = rgb[0]
    rgba[..., 1] = rgb[1]
    rgba[..., 2] = rgb[2]
    rgba[..., 3] = to_u8(cov)
    return Image.fromarray(rgba, mode="RGBA")


def render_splash_bmp(
    width: int,
    height: int,
    lockup_w: int,
    lockup_h: int,
    y_offset: int = 0,
) -> Image.Image:
    """Render 24-bit RGB dark #10161E splash screen with centered v6-A dark lockup."""
    lockup = render_lockup(lockup_w, lockup_h, COLOR_LIME_DARK_BG, COLOR_LIGHT_PAPER, ss=6)
    lock_arr = np.asarray(lockup, dtype=np.float32) / 255.0

    canvas = np.empty((height, width, 3), dtype=np.uint8)
    canvas[..., 0] = COLOR_DARK_INK[0]
    canvas[..., 1] = COLOR_DARK_INK[1]
    canvas[..., 2] = COLOR_DARK_INK[2]

    x0 = (width - lockup_w) // 2
    y0 = (height - lockup_h) // 2 + y_offset

    bg_lin = srgb_to_linear(np.array(COLOR_DARK_INK, dtype=np.float32) / 255.0)
    fg_lin = srgb_to_linear(lock_arr[..., :3])
    alpha = lock_arr[..., 3:4]
    comp_lin = bg_lin * (1.0 - alpha) + fg_lin * alpha
    canvas[y0 : y0 + lockup_h, x0 : x0 + lockup_w, :] = to_u8(linear_to_srgb(comp_lin))
    return Image.fromarray(canvas, mode="RGB")


# ---------------------------------------------------------------------------
# Exact Multi-Layer Windows .ICO Writer (32-bit BGRA DIB + 256px PNG)
# ---------------------------------------------------------------------------
def encode_ico_dib_32(img: Image.Image) -> bytes:
    """Encode an RGBA image as a standard 32-bit BGRA DIB + 1-bit AND mask for Windows .ico."""
    rgba = np.asarray(img.convert("RGBA"), dtype=np.uint8)
    h, w, _ = rgba.shape

    # Bottom-up BGRA pixel array
    flipped = rgba[::-1, :, :]
    bgra = np.empty((h, w, 4), dtype=np.uint8)
    bgra[..., 0] = flipped[..., 2]
    bgra[..., 1] = flipped[..., 1]
    bgra[..., 2] = flipped[..., 0]
    bgra[..., 3] = flipped[..., 3]
    pixel_bytes = bgra.tobytes()

    # 1-bit AND mask (bottom-up, rows padded to 4-byte boundary; bit=1 where alpha==0)
    mask_stride = ((w + 31) // 32) * 4
    mask_rows = bytearray(mask_stride * h)
    alpha_flipped = flipped[..., 3]
    for y in range(h):
        row_off = y * mask_stride
        for x in range(w):
            if alpha_flipped[y, x] == 0:
                mask_rows[row_off + (x >> 3)] |= 0x80 >> (x & 7)

    image_size = len(pixel_bytes) + len(mask_rows)
    header = struct.pack(
        "<IIIHHIIIIII",
        40,          # biSize
        w,           # biWidth
        h * 2,       # biHeight (XOR + AND masks)
        1,           # biPlanes
        32,          # biBitCount
        0,           # biCompression = BI_RGB
        image_size,  # biSizeImage
        0,           # biXPelsPerMeter
        0,           # biYPelsPerMeter
        0,           # biClrUsed
        0,           # biClrImportant
    )
    return header + pixel_bytes + bytes(mask_rows)


def encode_ico_png(img: Image.Image) -> bytes:
    buf = io.BytesIO()
    img.convert("RGBA").save(buf, format="PNG", optimize=True)
    return buf.getvalue()


def write_windows_ico(path: Path, layers: Sequence[Image.Image]) -> None:
    """Write a compliant multi-resolution Windows .ico file with exact per-size renders."""
    payloads: List[Tuple[int, int, bytes]] = []
    for img in layers:
        w, h = img.size
        assert w == h and 1 <= w <= 256, f"Invalid icon layer size {w}x{h}"
        data = encode_ico_png(img) if w == 256 else encode_ico_dib_32(img)
        payloads.append((w, h, data))

    count = len(payloads)
    header = struct.pack("<HHH", 0, 1, count)
    offset = 6 + 16 * count
    entries = bytearray()
    for w, h, data in payloads:
        entries += struct.pack(
            "<BBBBHHII",
            0 if w == 256 else w,
            0 if h == 256 else h,
            0,      # bColorCount
            0,      # bReserved
            1,      # wPlanes
            32,     # wBitCount
            len(data),
            offset,
        )
        offset += len(data)

    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as f:
        f.write(header)
        f.write(entries)
        for _, _, data in payloads:
            f.write(data)


# ---------------------------------------------------------------------------
# Visual QA Contact Sheets & Previews
# ---------------------------------------------------------------------------
def _load_font(size: int) -> ImageFont.ImageFont:
    for candidate in (
        r"C:\Windows\Fonts\consolab.ttf",
        r"C:\Windows\Fonts\segoeui.ttf",
        r"C:\Windows\Fonts\arial.ttf",
    ):
        if Path(candidate).is_file():
            return ImageFont.truetype(candidate, size)
    return ImageFont.load_default()


def build_ico_contact_sheet(ico_layers: dict[int, Image.Image], out_path: Path) -> None:
    """Build a crisp visual QA contact sheet showing 1:1 and magnified views of all 9 .ico layers."""
    W, H = 1440, 990
    sheet = Image.new("RGB", (W, H), (0x0E, 0x13, 0x1A))
    draw = ImageDraw.Draw(sheet)
    f_title = _load_font(22)
    f_sub = _load_font(14)
    f_lbl = _load_font(13)

    draw.text((32, 22), "UnrealTour Brand Identity v6 Option A  |  Application.ico (9 RGBA Layers)", fill=COLOR_LIGHT_PAPER, font=f_title)
    draw.text((32, 52), "Exact v6-A slanted-bar UT path  |  #C2FA39 on #10161E  |  16, 20, 24, 32, 40, 48, 64, 128, 256 px", fill=(0x9A, 0xA6, 0xB8), font=f_sub)

    # Row 1 & 2: Dark & Light 1:1 native strips across all 9 sizes (generous clearance above 256px)
    strips = [
        ("NATIVE 1:1 ON DARK TASKBAR (#10161E)", 92, (0x10, 0x16, 0x1E), COLOR_LIGHT_PAPER),
        ("NATIVE 1:1 ON LIGHT EXPLORER (#EDF0F3)", 452, COLOR_LIGHT_BG, COLOR_DARK_INK),
    ]
    for title, y_top, bg, fg in strips:
        strip_h = 342
        draw.rounded_rectangle([32, y_top, W - 32, y_top + strip_h], radius=12, fill=bg, outline=(0x2C, 0x35, 0x45))
        draw.text((52, y_top + 14), title, fill=fg, font=f_lbl)
        x = 58
        baseline_y = y_top + 306
        for sz in reversed(ICO_SIZES):
            layer = ico_layers[sz]
            sheet.paste(layer, (x, baseline_y - sz), layer)
            lbl = f"{sz}"
            draw.text((x + max(0, (sz - len(lbl) * 7) // 2), baseline_y + 10), lbl, fill=fg, font=f_lbl)
            x += max(sz, 44) + 34

    # Row 3: Nearest-neighbor pixel-exact magnified optical inspection for 256, 64, 32, 24, 20, 16 px
    y_mag = 814
    draw.rounded_rectangle([32, y_mag, W - 32, H - 22], radius=12, fill=(0x14, 0x1B, 0x25), outline=(0x2C, 0x35, 0x45))
    draw.text((52, y_mag + 12), "OPTICAL PIXEL-GRID ZOOM (NEAREST-NEIGHBOR: 256 / 64 / 32 / 24 / 20 / 16 px)", fill=(0xC2, 0xFA, 0x39), font=f_lbl)
    zoom_specs = [
        (256, 96, "256 -> 96"),
        (64, 96, "64 (1.5x)"),
        (32, 96, "32 (3x)"),
        (24, 96, "24 (4x)"),
        (20, 80, "20 (4x)"),
        (16, 80, "16 (5x)"),
    ]
    x = 64
    for sz, disp, caption in zoom_specs:
        src = ico_layers[sz]
        resample = Image.Resampling.LANCZOS if disp < sz else Image.Resampling.NEAREST
        tile = src.resize((disp, disp), resample)
        ty = y_mag + 40 + (96 - disp) // 2
        sheet.paste(tile, (x, ty), tile)
        draw.text((x + disp + 12, y_mag + 78), caption, fill=COLOR_LIGHT_PAPER, font=f_lbl)
        x += disp + 114

    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path, format="PNG")


def build_brand_assets_preview(
    lock_dark: Image.Image,
    lock_light: Image.Image,
    emblem: Image.Image,
    load_badge: Image.Image,
    out_path: Path,
) -> None:
    """Build a visual QA preview sheet of all 4 /Game/UI/Brand/T_UT_* textures."""
    W, H = 1440, 860
    sheet = Image.new("RGB", (W, H), (0x0B, 0x10, 0x17))
    draw = ImageDraw.Draw(sheet)
    f_title = _load_font(22)
    f_lbl = _load_font(14)

    draw.text((32, 22), "UnrealTour /Game/UI/Brand/T_UT_* Master Textures (v6 Option A)", fill=COLOR_LIGHT_PAPER, font=f_title)

    # Panel 1: T_UT_Lockup_Dark on dark surface
    draw.rounded_rectangle([32, 70, 708, 360], radius=12, fill=COLOR_DARK_INK, outline=(0x2C, 0x35, 0x45))
    draw.text((52, 86), "T_UT_Lockup_Dark  (2000x400 RGBA)  on #10161E", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)
    ld_small = lock_dark.resize((600, 120), Image.Resampling.LANCZOS)
    sheet.paste(ld_small, (70, 165), ld_small)

    # Panel 2: T_UT_Lockup_Light on light surface
    draw.rounded_rectangle([732, 70, 1408, 360], radius=12, fill=COLOR_LIGHT_BG, outline=(0xC4, 0xCC, 0xD6))
    draw.text((752, 86), "T_UT_Lockup_Light  (2000x400 RGBA)  on #EDF0F3", fill=(0x3C, 0x46, 0x54), font=f_lbl)
    ll_small = lock_light.resize((600, 120), Image.Resampling.LANCZOS)
    sheet.paste(ll_small, (770, 165), ll_small)

    # Panel 3: T_UT_Emblem (white mask + tinted preview)
    draw.rounded_rectangle([32, 386, 708, 826], radius=12, fill=COLOR_DARK_INK, outline=(0x2C, 0x35, 0x45))
    draw.text((52, 404), "T_UT_Emblem  (512x512 white mask + Slate tint demo)", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)
    em_disp = emblem.resize((256, 256), Image.Resampling.LANCZOS)
    sheet.paste(em_disp, (72, 480), em_disp)
    # Tinted lime copy to verify pure mask behavior
    em_arr = np.asarray(em_disp, dtype=np.uint8).copy()
    em_arr[..., 0] = COLOR_LIME_DARK_BG[0]
    em_arr[..., 1] = COLOR_LIME_DARK_BG[1]
    em_arr[..., 2] = COLOR_LIME_DARK_BG[2]
    em_tinted = Image.fromarray(em_arr, mode="RGBA")
    sheet.paste(em_tinted, (380, 480), em_tinted)
    draw.text((146, 756), "Raw White Mask", fill=COLOR_LIGHT_PAPER, font=f_lbl)
    draw.text((444, 756), "Tinted #C2FA39", fill=COLOR_LIME_DARK_BG, font=f_lbl)

    # Panel 4: T_UT_LoadBadge (with dashed reserve indicator — NOT baked into texture!)
    draw.rounded_rectangle([732, 386, 1408, 826], radius=12, fill=COLOR_DARK_INK, outline=(0x2C, 0x35, 0x45))
    draw.text((752, 404), "T_UT_LoadBadge  (512x512 RGBA, clean emblem; bar drawn by Slate)", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)
    lb_disp = load_badge.resize((288, 288), Image.Resampling.LANCZOS)
    bx, by = 926, 468
    draw.rectangle([bx, by, bx + 288, by + 288], outline=(0x2B, 0x35, 0x44))
    sheet.paste(lb_disp, (bx, by), lb_disp)
    draw.text((878, 774), "Bottom zone reserved for runtime Slate bar", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path, format="PNG")


def build_splash_preview(splash_game: Image.Image, splash_ed: Image.Image, out_path: Path) -> None:
    """Build visual QA preview PNG of Content/Splash/Splash.bmp and EdSplash.bmp."""
    W, H = 1440, 860
    sheet = Image.new("RGB", (W, H), (0x08, 0x0C, 0x11))
    draw = ImageDraw.Draw(sheet)
    f_title = _load_font(20)
    f_lbl = _load_font(13)

    draw.text((32, 20), "UnrealTour Splash Screens (v6 Option A, 24-bit RGB BMP, zero fake progress bar)", fill=COLOR_LIGHT_PAPER, font=f_title)

    # Game Splash (1920x1080 -> 960x540 preview)
    g_prev = splash_game.resize((960, 540), Image.Resampling.LANCZOS)
    draw.rectangle([30, 66, 30 + 964, 66 + 544], outline=(0x38, 0x44, 0x57), width=2)
    sheet.paste(g_prev, (32, 68))
    draw.text((32, 620), "Content/Splash/Splash.bmp  —  1920x1080 24-bit RGB  (#10161E bg, centered 800x160 lockup)", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)

    # Editor Splash (720x370 -> 396x204 preview)
    e_prev = splash_ed.resize((396, 204), Image.Resampling.LANCZOS)
    draw.rectangle([1018, 66, 1018 + 400, 66 + 208], outline=(0x38, 0x44, 0x57), width=2)
    sheet.paste(e_prev, (1020, 68))
    draw.text((1020, 286), "Content/Splash/EdSplash.bmp", fill=COLOR_LIGHT_PAPER, font=f_lbl)
    draw.text((1020, 306), "720x370 24-bit RGB (Editor)", fill=(0x9A, 0xA6, 0xB8), font=f_lbl)

    # 1:1 center crop of Splash.bmp lockup (860x200) to inspect edge crispness at native 1080p pixels
    crop = splash_game.crop((530, 440, 1390, 640))
    draw.rectangle([30, 650, 30 + 864, 650 + 204], outline=(0x38, 0x44, 0x57), width=1)
    sheet.paste(crop, (32, 652))
    draw.text((912, 740), "1:1 native pixel crop of Splash.bmp\ncentered 800x160 lockup", fill=(0xC2, 0xFA, 0x39), font=f_lbl)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path, format="PNG")


# ---------------------------------------------------------------------------
# Self-Verification
# ---------------------------------------------------------------------------
def verify_outputs() -> None:
    # 1. Verify Application.ico header + Pillow readability across all 9 layers
    raw = ICO_OUT.read_bytes()
    reserved, img_type, count = struct.unpack_from("<HHH", raw, 0)
    assert reserved == 0 and img_type == 1 and count == len(ICO_SIZES), (
        f"Unexpected ICO header: reserved={reserved}, type={img_type}, count={count}"
    )
    found_sizes = []
    for i in range(count):
        w, h, _, _, planes, bpp, size_bytes, off = struct.unpack_from("<BBBBHHII", raw, 6 + i * 16)
        w = 256 if w == 0 else w
        h = 256 if h == 0 else h
        assert w == h and bpp == 32 and planes == 1 and size_bytes > 0 and off + size_bytes <= len(raw)
        found_sizes.append(w)
    assert tuple(found_sizes) == ICO_SIZES, f"ICO sizes mismatch: {found_sizes}"

    with Image.open(ICO_OUT) as im:
        pil_sizes = sorted(im.info.get("sizes", set()))
        expected_pil = [(s, s) for s in ICO_SIZES]
        assert pil_sizes == expected_pil, f"Pillow ICO sizes mismatch: {pil_sizes}"

    # Verify outer squircle symmetry on 256x256 icon
    icon_256 = render_app_icon(256)
    alpha_256 = np.asarray(icon_256)[..., 3]
    assert int(alpha_256[0, 0]) == 0 and int(alpha_256[0, 255]) == 0 and int(alpha_256[255, 0]) == 0 and int(alpha_256[255, 255]) == 0
    assert np.max(np.abs(alpha_256.astype(int) - alpha_256[:, ::-1].astype(int))) <= 1
    assert np.max(np.abs(alpha_256.astype(int) - alpha_256[::-1, :].astype(int))) <= 1

    # 2. Verify Splash.bmp & EdSplash.bmp
    with Image.open(SPLASH_OUT) as s_im:
        assert s_im.format == "BMP" and s_im.mode == "RGB" and s_im.size == (1920, 1080)
    with Image.open(EDSPLASH_OUT) as e_im:
        assert e_im.format == "BMP" and e_im.mode == "RGB" and e_im.size == (720, 370)

    # 3. Verify PNG masters
    expected_pngs = {
        "T_UT_Lockup_Dark.png": (2000, 400),
        "T_UT_Lockup_Light.png": (2000, 400),
        "T_UT_Emblem.png": (512, 512),
        "T_UT_LoadBadge.png": (512, 512),
    }
    for name, dims in expected_pngs.items():
        p = MASTERS_DIR / name
        with Image.open(p) as im:
            assert im.format == "PNG" and im.mode == "RGBA" and im.size == dims, (
                f"{name}: got {im.format} {im.mode} {im.size}"
            )
            arr = np.asarray(im)
            assert arr[..., 3].max() == 255 and arr[..., 3].min() == 0


def main() -> None:
    print("[BuildBrandAssets] Generating UnrealTour v6 Option A ('横画斜切 UT') assets...")

    # 1. Windows Multi-Layer Application.ico
    ico_layers = {sz: render_app_icon(sz) for sz in ICO_SIZES}
    write_windows_ico(ICO_OUT, [ico_layers[sz] for sz in ICO_SIZES])
    print(f"  [OK] {ICO_OUT.relative_to(ROOT)} ({ICO_OUT.stat().st_size:,} bytes, {len(ICO_SIZES)} layers: {ICO_SIZES})")

    # 2. Splash Screens (Game 1920x1080 + Editor 720x370)
    SPLASH_OUT.parent.mkdir(parents=True, exist_ok=True)
    splash_game = render_splash_bmp(1920, 1080, 800, 160, y_offset=0)
    splash_game.save(SPLASH_OUT, format="BMP")
    print(f"  [OK] {SPLASH_OUT.relative_to(ROOT)} (1920x1080 24-bit RGB, {SPLASH_OUT.stat().st_size:,} bytes)")

    splash_ed = render_splash_bmp(720, 370, 480, 96, y_offset=-20)
    splash_ed.save(EDSPLASH_OUT, format="BMP")
    print(f"  [OK] {EDSPLASH_OUT.relative_to(ROOT)} (720x370 24-bit RGB, {EDSPLASH_OUT.stat().st_size:,} bytes)")

    # 3. High-Res PNG Masters for /Game/UI/Brand/
    MASTERS_DIR.mkdir(parents=True, exist_ok=True)
    lock_dark = render_lockup(2000, 400, COLOR_LIME_DARK_BG, COLOR_LIGHT_PAPER, ss=4)
    lock_light = render_lockup(2000, 400, COLOR_LIME_LIGHT_BG, COLOR_DARK_INK, ss=4)
    emblem = render_emblem_square(512, COLOR_PURE_WHITE, mat_identity(), ss=4)
    load_badge = render_emblem_square(
        512,
        COLOR_LIME_DARK_BG,
        mat_mul(mat_translate(16.0, 0.0), mat_scale(0.75)),
        ss=4,
    )

    masters = [
        ("T_UT_Lockup_Dark.png", lock_dark),
        ("T_UT_Lockup_Light.png", lock_light),
        ("T_UT_Emblem.png", emblem),
        ("T_UT_LoadBadge.png", load_badge),
    ]
    for fname, img in masters:
        out_p = MASTERS_DIR / fname
        img.save(out_p, format="PNG", optimize=True)
        print(f"  [OK] {out_p.relative_to(ROOT)} ({img.size[0]}x{img.size[1]} RGBA, {out_p.stat().st_size:,} bytes)")

    # 4. Visual QA Contact Sheets & Previews
    build_ico_contact_sheet(ico_layers, DOCS_DIR / "ico-contact-sheet.png")
    build_brand_assets_preview(lock_dark, lock_light, emblem, load_badge, DOCS_DIR / "brand-assets-preview.png")
    build_splash_preview(splash_game, splash_ed, DOCS_DIR / "splash-preview.png")
    print(f"  [OK] Preview sheets written to {DOCS_DIR.relative_to(ROOT)}/")

    verify_outputs()
    print("[BuildBrandAssets] All self-checks PASSED.")


if __name__ == "__main__":
    main()
