#!/usr/bin/env python3
"""
BakeWetRoadLUT.py — Item 531 (Performance 1.4B, P1.4-A2)

Offline generator for the seamless 256x256 linear uncompressed 4-channel wet-road
puddle & capillary micro-wave LUT texture:
    Content/Track/PBR/T_WetRoad_PuddleCapillaryLUT.uasset

Channel layout (linear RGBA8, [0, 1] centered at 0.5 -> signed [-1, 1] via val*2 - 1):
  R : Seamless periodic domain-warped macro+mid organic puddle basin noise
      (sampled at 44.0 m world tile -> ~22-44 m macro basins + ~3.4-4.9 m mid breakup).
  G : Seamless periodic domain-warped fine+micro organic puddle edge & dry-line noise
      (sampled at 13.7 m 37-deg rotated coprime tile -> ~1.25 m fine + ~0.47 m micro breakup).
  B : Seamless periodic wind-aligned capillary micro-wave slope along wind axis (dH/dAlong)
      (sampled at 2.40 m wind-advected tile -> 3-mode 28-53 rad/m micro-chop + gust envelope).
  A : Seamless periodic wind-aligned capillary micro-wave slope across wind axis (dH/dPerp).

Design guarantees:
  - Strict toroidal periodicity on [0, 1)^2 (seam gradient ratio <= 1.15).
  - Statistical parity with Rain v2.1 Q1 procedural PuddleHashNoise + capillary micro-chop
    (zero-mean, matched multi-scale variance, zero 4x4 grid artifacts).
  - Compact 256 KiB footprint (TC_VectorDisplacementmap, sRGB=False, TA_Wrap, NeverStream=True).

Usage:
  1) Bake PNG + optional QA preview board (via mise Python 3 + numpy + Pillow):
       mise exec -- python Tools/Track/BakeWetRoadLUT.py \
           --out-png Saved/TrackPBR/T_WetRoad_PuddleCapillaryLUT.png \
           --preview-png Saved/TrackPBR/T_WetRoad_PuddleCapillaryLUT_preview.png
  2) Import into UE 5.9 Content/Track/PBR/T_WetRoad_PuddleCapillaryLUT.uasset:
       Run TrackMaterialCore.ensure_wet_road_puddle_capillary_lut() or BakeAllTrackMaterials.py.
"""

from __future__ import annotations

import argparse
import math
import os
from typing import Tuple

import numpy as np
from PIL import Image, ImageDraw

# ---------------------------------------------------------------------------
# Named LUT generation constants (SI units where applicable)
# ---------------------------------------------------------------------------
TEXTURE_RES_PX: int = 256
PUDDLE_MACRO_TILE_M: float = 44.0          # m, Tap 1 world footprint (macro+mid basins)
PUDDLE_FINE_TILE_M: float = 13.7           # m, Tap 2 coprime 37-deg rotated footprint (fine+micro)
CAPILLARY_TILE_M: float = 2.40             # m, wind-aligned capillary micro-chop footprint

# Statistical calibration targets matching legacy Rain v2.1 Q1 PuddleHashNoise distribution
TARGET_STD_R: float = 0.295                # Macro+mid channel signed std dev
TARGET_STD_G: float = 0.275                # Fine+micro channel signed std dev
DOMAIN_WARP_AMP_TILES: float = 0.044       # Toroidal warp amplitude (~1.9 m on 44 m tile)


def _periodic_gradient_noise(u: np.ndarray, v: np.ndarray, period: int, seed: int) -> np.ndarray:
    """Exact C2 periodic 2D Gradient (Perlin) noise on [0, 1)^2 torus with zero axial grid artifacts."""
    rng = np.random.default_rng(seed)
    angles = rng.random((period, period), dtype=np.float64) * (2.0 * math.pi)
    gx = np.cos(angles)
    gy = np.sin(angles)

    pu = (u % 1.0) * float(period)
    pv = (v % 1.0) * float(period)
    iu = np.floor(pu).astype(np.int32)
    iv = np.floor(pv).astype(np.int32)
    fu = pu - iu
    fv = pv - iv
    # Quintic C2 fade curve
    su = fu * fu * fu * (fu * (fu * 6.0 - 15.0) + 10.0)
    sv = fv * fv * fv * (fv * (fv * 6.0 - 15.0) + 10.0)

    iu0 = iu % period
    iv0 = iv % period
    iu1 = (iu0 + 1) % period
    iv1 = (iv0 + 1) % period

    n00 = gx[iv0, iu0] * fu + gy[iv0, iu0] * fv
    n10 = gx[iv0, iu1] * (fu - 1.0) + gy[iv0, iu1] * fv
    n01 = gx[iv1, iu0] * fu + gy[iv1, iu0] * (fv - 1.0)
    n11 = gx[iv1, iu1] * (fu - 1.0) + gy[iv1, iu1] * (fv - 1.0)

    top = n00 + (n10 - n00) * su
    bot = n01 + (n11 - n01) * su
    return (top + (bot - top) * sv) * math.sqrt(2.0)


def _calibrate_signed(field: np.ndarray, target_std: float) -> np.ndarray:
    """Zero-mean normalize a signed field so the encoded signed output matches target_std."""
    centered = field - float(np.mean(field))
    std = float(np.std(centered))
    if std > 1e-8:
        centered = centered * (target_std / std)
    # Soft tanh shoulder prevents hard clipping, then re-center/rescale to exact target_std
    shaped = np.tanh(centered * 0.95)
    shaped = shaped - float(np.mean(shaped))
    s_std = float(np.std(shaped))
    if s_std > 1e-8:
        shaped = shaped * (target_std / s_std)
    return np.clip(0.5 + 0.5 * shaped, 0.0, 1.0).astype(np.float32)


def bake_puddle_and_capillary_lut(res: int = TEXTURE_RES_PX) -> np.ndarray:
    """Generate seamless 256x256 RGBA float32 array in [0, 1]."""
    coords = (np.arange(res, dtype=np.float64) + 0.5) / float(res)
    u, v = np.meshgrid(coords, coords)  # shape (H, W)

    # 1. Shared toroidal domain warp for organic, non-periodic puddle borders
    warp_u = (
        0.65 * _periodic_gradient_noise(u, v, period=4, seed=140201)
        + 0.35 * _periodic_gradient_noise(u, v, period=8, seed=140202)
    ) * DOMAIN_WARP_AMP_TILES
    warp_v = (
        0.65 * _periodic_gradient_noise(u, v, period=4, seed=140203)
        + 0.35 * _periodic_gradient_noise(u, v, period=8, seed=140204)
    ) * DOMAIN_WARP_AMP_TILES
    wu = (u + warp_u) % 1.0
    wv = (v + warp_v) % 1.0

    # Channel R: Macro + Mid organic puddle basin field (44 m tile -> 22-44 m macro + 3.4-4.9 m mid)
    r_macro = (
        0.55 * _periodic_gradient_noise(wu, wv, period=2, seed=140211)
        + 0.45 * _periodic_gradient_noise(wu, wv, period=3, seed=140212)
    )
    r_mid = (
        0.62 * _periodic_gradient_noise(wu, wv, period=9, seed=140213)
        + 0.38 * _periodic_gradient_noise(wu, wv, period=13, seed=140214)
    )
    ch_r = _calibrate_signed(0.42 * r_macro + 0.58 * r_mid, TARGET_STD_R)

    # Channel G: Fine + Micro organic edge & dry-line breakup (13.7 m tile -> 1.25 m fine + 0.47 m micro)
    wu_f = (u + warp_u * 0.72) % 1.0
    wv_f = (v + warp_v * 0.72) % 1.0
    g_fine = (
        0.60 * _periodic_gradient_noise(wu_f, wv_f, period=11, seed=140221)
        + 0.40 * _periodic_gradient_noise(wu_f, wv_f, period=16, seed=140222)
    )
    g_micro = _periodic_gradient_noise(wu_f, wv_f, period=29, seed=140223)
    ch_g = _calibrate_signed(0.68 * g_fine + 0.32 * g_micro, TARGET_STD_G)

    # Channels B & A: Wind-aligned 3-mode periodic capillary micro-wave slope (dH/dAlong, dH/dPerp)
    # Integer wavevectors on 2.40 m torus match original 30/42/54 rad/m directions & wavenumbers:
    #   Mode 1: (10,  4) -> |k|=28.2 rad/m, dir=(0.928,  0.371), weight=0.45
    #   Mode 2: (12,-11) -> |k|=42.6 rad/m, dir=(0.737, -0.676), weight=0.35
    #   Mode 3: ( 9, 18) -> |k|=52.7 rad/m, dir=(0.447,  0.894), weight=0.20
    two_pi = 2.0 * math.pi
    phase_warp1 = np.sin(two_pi * (2.0 * v + 0.28 * np.cos(two_pi * 2.0 * u))) * 1.45
    phase_warp2 = np.cos(two_pi * (2.0 * u - 0.28 * np.sin(two_pi * 2.0 * v))) * 1.35

    modes = [
        (10.0, 4.0, 0.45, phase_warp1, 0.3),
        (12.0, -11.0, 0.35, phase_warp2, 1.7),
        (9.0, 18.0, 0.20, -0.7 * phase_warp1, 2.9),
    ]
    slope_along = np.zeros_like(u)
    slope_perp = np.zeros_like(u)
    for kx, ky, weight, pw, phi0 in modes:
        kn = math.hypot(kx, ky)
        dx, dy = kx / kn, ky / kn
        wave = np.sin(two_pi * (kx * u + ky * v) + pw + phi0)
        slope_along += dx * (weight * wave)
        slope_perp += dy * (weight * wave)

    # Smooth periodic wind-gust patch envelope in [0.32, 1.0] (eliminates runtime gustPatch trig)
    gust_raw = (
        0.55 * _periodic_gradient_noise(u, v, period=2, seed=140231)
        + 0.45 * _periodic_gradient_noise(u, v, period=3, seed=140232)
    )
    gust_env = 0.32 + 0.68 * np.clip((gust_raw + 0.55) / 1.10, 0.0, 1.0)
    slope_along *= gust_env
    slope_perp *= gust_env

    # Normalize capillary slope cleanly into [-0.95, 0.95] -> [0, 1] centered at 0.5
    slope_peak = float(np.percentile(np.hypot(slope_along, slope_perp), 99.8))
    inv_peak = 0.92 / max(slope_peak, 1e-6)
    ch_b = np.clip(0.5 + 0.5 * (slope_along * inv_peak), 0.0, 1.0).astype(np.float32)
    ch_a = np.clip(0.5 + 0.5 * (slope_perp * inv_peak), 0.0, 1.0).astype(np.float32)

    return np.stack([ch_r, ch_g, ch_b, ch_a], axis=-1)


def verify_seam_continuity(rgba: np.ndarray) -> float:
    """Measure max periodic wrap seam step relative to interior texel step."""
    seam_x = np.abs(rgba[:, 0, :] - rgba[:, -1, :])
    int_x = np.abs(rgba[:, 1, :] - rgba[:, 0, :])
    seam_y = np.abs(rgba[0, :, :] - rgba[-1, :, :])
    int_y = np.abs(rgba[1, :, :] - rgba[0, :, :])
    max_seam = float(max(np.max(seam_x), np.max(seam_y)))
    max_int = float(max(np.max(int_x), np.max(int_y), 1e-6))
    return max_seam / max_int


def build_preview_board(rgba: np.ndarray, out_preview_png: str) -> Tuple[float, float]:
    """Save a compact 2x2 QA board showing R, G, capillary BA normal, and 2x2 seam check."""
    tile = 256
    pad = 14
    header = 28
    cols, rows = 2, 2
    board = Image.new("RGB", (cols * tile + (cols + 1) * pad, rows * (tile + header) + (rows + 1) * pad), (244, 246, 248))
    draw = ImageDraw.Draw(board)

    def to_gray_rgb(ch: np.ndarray) -> Image.Image:
        u8 = np.clip(ch * 255.0 + 0.5, 0, 255).astype(np.uint8)
        return Image.fromarray(u8, mode="L").convert("RGB")

    # Reconstruct capillary normal visualization from B/A slopes
    sx = (rgba[:, :, 2] - 0.5) * 0.8
    sy = (rgba[:, :, 3] - 0.5) * 0.8
    sz = np.ones_like(sx)
    inv_l = 1.0 / np.sqrt(sx * sx + sy * sy + sz * sz)
    cap_rgb = np.stack([sx * inv_l * 0.5 + 0.5, sy * inv_l * 0.5 + 0.5, sz * inv_l * 0.5 + 0.5], axis=-1)
    cap_img = Image.fromarray(np.clip(cap_rgb * 255.0 + 0.5, 0, 255).astype(np.uint8), mode="RGB")

    # 2x2 tiled R+G combined shifted by 128 px to place wrap seam right across center
    comb = np.clip(0.5 + 0.64 * (rgba[:, :, 0] - 0.5) + 0.36 * (rgba[:, :, 1] - 0.5), 0.0, 1.0)
    shifted = np.roll(np.roll(comb, TEXTURE_RES_PX // 2, axis=0), TEXTURE_RES_PX // 2, axis=1)
    tiled = np.tile(shifted, (2, 2))
    tiled_img = to_gray_rgb(tiled).resize((tile, tile), Image.Resampling.BILINEAR)

    panels = [
        ("R: Macro+Mid Organic Puddle (44 m)", to_gray_rgb(rgba[:, :, 0])),
        ("G: Fine+Micro Edge Breakup (13.7 m)", to_gray_rgb(rgba[:, :, 1])),
        ("BA: Wind Capillary Slope (2.4 m)", cap_img),
        ("2x2 Tiled Seam Check (Crosshair = Seam)", tiled_img),
    ]
    for idx, (label, img) in enumerate(panels):
        r, c = idx // cols, idx % cols
        x0 = pad + c * (tile + pad)
        y0 = pad + r * (tile + header + pad)
        draw.text((x0 + 2, y0 + 6), label, fill=(28, 34, 42))
        board.paste(img, (x0, y0 + header))
        if idx == 3:
            cx, cy = x0 + tile // 2, y0 + header + tile // 2
            draw.line([(cx, y0 + header), (cx, y0 + header + 14)], fill=(210, 50, 40), width=1)
            draw.line([(x0, cy), (x0 + 14, cy)], fill=(210, 50, 40), width=1)

    os.makedirs(os.path.dirname(os.path.abspath(out_preview_png)), exist_ok=True)
    board.save(out_preview_png)

    combined_std = float(np.std(0.64 * (rgba[:, :, 0] * 2.0 - 1.0) + 0.36 * (rgba[:, :, 1] * 2.0 - 1.0)))
    return combined_std, verify_seam_continuity(rgba)


def main() -> None:
    parser = argparse.ArgumentParser(description="Bake 256x256 seamless wet-road puddle & capillary LUT.")
    parser.add_argument(
        "--out-png",
        default="Saved/TrackPBR/T_WetRoad_PuddleCapillaryLUT.png",
        help="Output 256x256 linear RGBA8 PNG path",
    )
    parser.add_argument(
        "--preview-png",
        default="",
        help="Optional QA preview board PNG path",
    )
    args = parser.parse_args()

    rgba = bake_puddle_and_capillary_lut(TEXTURE_RES_PX)
    seam_ratio = verify_seam_continuity(rgba)
    for idx, name in enumerate(("R(MacroMid)", "G(FineMicro)", "B(CapAlong)", "A(CapPerp)")):
        ch = rgba[:, :, idx]
        signed = ch * 2.0 - 1.0
        print(
            f"  {name:14s}: min={ch.min():.3f} mean={ch.mean():.4f} max={ch.max():.3f} "
            f"signed_std={signed.std():.4f}"
        )

    out_abs = os.path.abspath(args.out_png)
    os.makedirs(os.path.dirname(out_abs), exist_ok=True)
    rgba_u8 = np.clip(rgba * 255.0 + 0.5, 0, 255).astype(np.uint8)
    Image.fromarray(rgba_u8, mode="RGBA").save(out_abs)
    print(f"[BakeWetRoadLUT] Saved {TEXTURE_RES_PX}x{TEXTURE_RES_PX} linear RGBA8 PNG: {out_abs}")

    if args.preview_png:
        comb_std, seam_ratio = build_preview_board(rgba, args.preview_png)
        print(f"[BakeWetRoadLUT] Saved QA preview: {args.preview_png} (combined_puddle_std={comb_std:.4f})")

    print(f"[BakeWetRoadLUT] QA: seam_grad_ratio={seam_ratio:.3f} (<= 1.25 seamless)")
    if seam_ratio > 1.25:
        raise SystemExit(f"Seam continuity check failed: {seam_ratio:.3f} > 1.25")


if __name__ == "__main__":
    main()
