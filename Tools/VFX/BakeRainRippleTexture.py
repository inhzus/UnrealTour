#!/usr/bin/env python3
"""
BakeRainRippleTexture.py — Item 484 (Rain Visuals v2.1 Option C Ultra Wave 1)

Offline 2D damped capillary-gravity wave equation solver that generates a seamless
3x3-tileable 512x512 linear uncompressed 4-channel concentric rain ripple texture:
    Content/UnrealTour/VFX/T_RainRipple_4Ch.uasset

Design (Sebastien Lagarde 4-channel concentric ripple architecture):
- Physical tile footprint: 1.00 m x 1.00 m (512 px -> 1.953 mm/px).
- 4 temporally and spatially staggered channels (R, G, B, A), each solved on a
  periodic torus [0, 1)^2 via the 2D damped wave PDE:
      d2h/dt2 = c^2 * Laplacian(h) - damping * dh/dt
  guaranteeing 0.000 seam error across all 3x3 tiled borders.
- Each channel contains Poisson-spaced raindrop impacts whose expanding wave packets
  span 12..22 cm physical diameter with 2..3 distinct concentric rings plus a subtle
  central splash-crown highlight for freshly impacted droplets.
- Encoded linearly in [0, 1] centered at 0.5 (flat water = 0.5, crest > 0.5, trough < 0.5),
  imported into UE 5.9 as TC_VectorDisplacementmap (linear uncompressed RGBA8, sRGB=False,
  Wrap UV, bilinear filtering) so Wave 2 TrackMaterialCore can reconstruct 19..24 deg
  peak normal slopes directly via finite-difference gradients without BC7 block banding.

Reproducible CLI usage:
  1) Bake PNG + verification preview board (standalone Python 3 + numpy + Pillow):
       python Tools/VFX/BakeRainRippleTexture.py --out-png Saved/VFX/T_RainRipple_4Ch.png --preview-png "<scratch>/item484_T_RainRipple_4Ch_preview.png"
  2) Import into UE 5.9 Content/UnrealTour/VFX/T_RainRipple_4Ch.uasset:
       UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -nosound -unattended -nosplash -nop4 -ExecutePythonScript="Tools/VFX/ImportRainRippleTexture.py"
"""

from __future__ import annotations

import argparse
import math
import os
from dataclasses import dataclass
from typing import List, Tuple

import numpy as np
from PIL import Image, ImageDraw

# ---------------------------------------------------------------------------
# Named physical & simulation constants (SI units where applicable)
# ---------------------------------------------------------------------------
TEXTURE_RES_PX: int = 512                  # px, 512x512 linear uncompressed texture
TILE_PHYSICAL_SIZE_M: float = 1.00         # m, physical world size of 1.0 UV tile
DX_M: float = TILE_PHYSICAL_SIZE_M / float(TEXTURE_RES_PX)  # m/px (~1.953 mm)

# 2D damped capillary-gravity wave equation parameters (Visuals 2.2B Wave 1):
# Authentic small raindrop wave packets (6..11 cm diameter) with natural non-grid Poisson
# clustering and restrained height amplitude so puddles show delicate ripples (not 4x4 bullseyes).
WAVE_SPEED_MPS: float = 0.26               # m/s, shallow capillary-gravity wave speed
WAVE_DAMPING_PER_S: float = 5.20           # 1/s, viscous damping on thin asphalt film (1.5-2 subtle rings)
CFL_SAFETY: float = 0.38                   # dimensionless (< 1/sqrt(2) = 0.707 for 2D stability)
DT_S: float = CFL_SAFETY * DX_M / WAVE_SPEED_MPS  # s, stable explicit leapfrog step (~2.85 ms)

NUM_CHANNELS: int = 4                      # R, G, B, A staggered ripple channels
DROPS_PER_CHANNEL: int = 18                # sparse organic impacts per 1 m^2 tile per channel
MIN_DROP_SPACING_M: float = 0.115          # m, periodic Poisson-disk clearance (non-grid)
DROP_DIAMETER_MIN_CM: float = 6.0          # cm, authentic small raindrop packet min diameter
DROP_DIAMETER_MAX_CM: float = 11.0         # cm, authentic small raindrop packet max diameter

# Multi-ring excitation packet parameters (compact natural rings, zero giant wallpaper targets)
IMPACT_CORE_RADIUS_M: float = 0.0046       # m (~2.35 px), fine initial raindrop crater radius
RING_CARRIER_WAVELENGTH_M: float = 0.0145  # m (~1.45 cm crest-to-crest -> ~7.4 px per ring, Nyquist-safe)
SIM_DURATION_MIN_S: float = 0.115          # s, youngest droplet expansion time (~6.0 cm diameter)
SIM_DURATION_MAX_S: float = 0.210          # s, mature droplet expansion time (~10.9 cm diameter)
CENTER_CROWN_GAIN: float = 0.32            # dimensionless, restrained central splash micro-highlight
NORMAL_TARGET_SCALE: float = 0.18          # tan(10.2 deg), restrained physical puddle ripple slope
HEIGHT_BIAS: float = 0.50                  # linear midpoint representing flat water
HEIGHT_AMPLITUDE_SPAN: float = 0.16        # restrained [0.34, 0.66] span curbing 1.65 shader grad gain without Wave 1 track mat edits


@dataclass(frozen=True)
class DropSeed:
    u: float          # [0, 1) periodic U center
    v: float          # [0, 1) periodic V center
    age_s: float      # s, physical elapsed expansion time since impact
    strength: float   # [0.78, 1.08], relative droplet energy
    is_young: bool    # true -> retains subtle central impact crown highlight


def _periodic_dist_m(u0: float, v0: float, u1: float, v1: float) -> float:
    du = abs(u0 - u1)
    dv = abs(v0 - v1)
    du = min(du, 1.0 - du)
    dv = min(dv, 1.0 - dv)
    return math.hypot(du, dv) * TILE_PHYSICAL_SIZE_M


def generate_poisson_drops(channel_idx: int) -> List[DropSeed]:
    """Deterministic non-grid periodic Poisson-disk drop layout staggered across 4 channels.

    Visuals 2.2B Wave 1: Replaces the legacy 4x4 stratified checkerboard with pure periodic
    dart-throwing Poisson sampling + organic density modulation so puddles exhibit natural
    clustered 6-11 cm raindrop impacts with calm water gaps and zero regular grid tiling.
    """
    rng = np.random.default_rng(seed=220100 + channel_idx * 3571)
    drops: List[DropSeed] = []

    # Channel-staggered smooth periodic density bias so clusters drift naturally over time.
    phase_u = 0.25 * channel_idx * 2.0 * math.pi
    phase_v = 0.37 * channel_idx * 2.0 * math.pi

    attempts = 0
    max_attempts = DROPS_PER_CHANNEL * 180
    while len(drops) < DROPS_PER_CHANNEL and attempts < max_attempts:
        attempts += 1
        u = float(rng.random())
        v = float(rng.random())
        # Mild periodic organic clustering acceptance (leaves natural open water voids)
        cluster_p = 0.58 + 0.32 * math.sin(2.0 * math.pi * u + phase_u) * math.cos(2.0 * math.pi * v + phase_v)
        if float(rng.random()) > cluster_p:
            continue
        # Vary per-drop clearance slightly around MIN_DROP_SPACING_M for irregular spacing
        min_r = MIN_DROP_SPACING_M * (0.88 + 0.28 * float(rng.random()))
        if any(_periodic_dist_m(u, v, d.u, d.v) < min_r for d in drops):
            continue
        age_frac = (len(drops) + 0.25 * channel_idx + 0.60 * float(rng.random())) / float(DROPS_PER_CHANNEL)
        age_frac = age_frac % 1.0
        age_s = SIM_DURATION_MIN_S + age_frac * (SIM_DURATION_MAX_S - SIM_DURATION_MIN_S)
        # Wide energy distribution (mix of tiny subtle drops and occasional crisp impacts)
        strength = 0.52 + 0.56 * (float(rng.random()) ** 1.15)
        drops.append(DropSeed(u=u, v=v, age_s=age_s, strength=strength, is_young=(age_frac < 0.30)))
    return drops


def _periodic_laplacian_9pt(h: np.ndarray) -> np.ndarray:
    """Isotropic 9-point periodic finite-difference Laplacian (eliminates cardinal grid anisotropy)."""
    # Standard 9-point Patra-Karttunen stencil: 4/6 axial + 1/6 diagonal -> near-perfect circular wavefronts
    axial = (
        np.roll(h, 1, axis=0) + np.roll(h, -1, axis=0) +
        np.roll(h, 1, axis=1) + np.roll(h, -1, axis=1)
    )
    diag = (
        np.roll(np.roll(h, 1, axis=0), 1, axis=1) +
        np.roll(np.roll(h, 1, axis=0), -1, axis=1) +
        np.roll(np.roll(h, -1, axis=0), 1, axis=1) +
        np.roll(np.roll(h, -1, axis=0), -1, axis=1)
    )
    return ((4.0 * axial + diag - 20.0 * h) / (6.0 * DX_M * DX_M))


def solve_channel_wave_pde(channel_idx: int) -> np.ndarray:
    """Solve 2D damped wave equation on a 512x512 periodic torus for one ripple channel."""
    drops = generate_poisson_drops(channel_idx)
    max_age_s = max(d.age_s for d in drops)
    total_steps = int(math.ceil(max_age_s / DT_S)) + 4

    # Precompute periodic coordinate grid in [0, 1)
    coords = (np.arange(TEXTURE_RES_PX, dtype=np.float32) + 0.5) / float(TEXTURE_RES_PX)
    grid_u, grid_v = np.meshgrid(coords, coords)  # shape (H, W)

    # Precompute per-drop radial distance fields (m) and launch step indices
    drop_kernels: List[Tuple[int, int, np.ndarray, DropSeed]] = []
    pulse_duration_s = 2.15 * (RING_CARRIER_WAVELENGTH_M / WAVE_SPEED_MPS)  # ~2.15 oscillations -> 1.5-2 delicate rings
    pulse_steps = max(4, int(round(pulse_duration_s / DT_S)))

    for d in drops:
        du = np.abs(grid_u - d.u)
        dv = np.abs(grid_v - d.v)
        du = np.minimum(du, 1.0 - du)
        dv = np.minimum(dv, 1.0 - dv)
        r_m = np.hypot(du, dv) * TILE_PHYSICAL_SIZE_M
        # Compact Gaussian forcing spot at the droplet impact point
        spot = np.exp(-0.5 * (r_m / IMPACT_CORE_RADIUS_M) ** 2).astype(np.float32)
        start_step = max(0, total_steps - int(round(d.age_s / DT_S)))
        drop_kernels.append((start_step, start_step + pulse_steps, spot, d))

    # Explicit damped wave equation leapfrog:
    # (h_next - 2*h + h_prev)/dt^2 + damping*(h_next - h_prev)/(2*dt) = c^2 * Lap(h) + F(x, t)
    h_prev = np.zeros((TEXTURE_RES_PX, TEXTURE_RES_PX), dtype=np.float32)
    h_curr = np.zeros((TEXTURE_RES_PX, TEXTURE_RES_PX), dtype=np.float32)
    c2_dt2 = np.float32((WAVE_SPEED_MPS ** 2) * (DT_S ** 2))
    damp_half = np.float32(0.5 * WAVE_DAMPING_PER_S * DT_S)
    inv_denom = np.float32(1.0 / (1.0 + damp_half))
    prev_coeff = np.float32(1.0 - damp_half)

    # Radial carrier frequency driving 2-3 crisp concentric rings per impact
    omega = 2.0 * math.pi * (WAVE_SPEED_MPS / RING_CARRIER_WAVELENGTH_M)

    for step in range(total_steps):
        lap = _periodic_laplacian_9pt(h_curr)
        forcing = np.zeros_like(h_curr)
        for s0, s1, spot, d in drop_kernels:
            if s0 <= step < s1:
                tau = (step - s0) * DT_S
                env = math.sin(math.pi * float(step - s0) / float(max(1, s1 - s0))) ** 1.5
                drive = math.sin(omega * tau) * env * d.strength * 0.85
                forcing += np.float32(drive) * spot

        h_next = (2.0 * h_curr - prev_coeff * h_prev + c2_dt2 * lap + forcing) * inv_denom
        h_prev, h_curr = h_curr, h_next

    # Add subtle central impact crown micro-highlight on freshly fallen droplets
    for _s0, _s1, spot, d in drop_kernels:
        if d.is_young:
            crown = np.power(spot, 2.0) * np.float32(CENTER_CROWN_GAIN * d.strength * 0.28)
            h_curr = h_curr + crown

    # Normalize robustly by 99.7th percentile so rings utilize full linear dynamic range without clipping
    peak = float(np.percentile(np.abs(h_curr), 99.8))
    if peak < 1e-6:
        peak = 1.0
    h_norm = np.clip(h_curr / peak, -1.0, 1.0)
    # Soft tanh shoulder prevents harsh clipping while preserving crisp crest gradients
    h_norm = np.tanh(h_norm * 1.15) / math.tanh(1.15)
    return np.clip(HEIGHT_BIAS + HEIGHT_AMPLITUDE_SPAN * h_norm, 0.0, 1.0).astype(np.float32)


def compute_normal_rgb(height_01: np.ndarray, slope_scale: float = NORMAL_TARGET_SCALE) -> np.ndarray:
    """Reconstruct tangent-space normal map from periodic height field for verification."""
    # Central difference across periodic boundaries
    dh_dx = 0.5 * (np.roll(height_01, -1, axis=1) - np.roll(height_01, 1, axis=1))
    dh_dy = 0.5 * (np.roll(height_01, -1, axis=0) - np.roll(height_01, 1, axis=0))
    # Scale gradient to match physical target slope (19-24 deg peak tilt)
    grad_peak = float(np.percentile(np.hypot(dh_dx, dh_dy), 99.9))
    gain = slope_scale / max(grad_peak, 1e-6)
    nx = -dh_dx * gain
    ny = -dh_dy * gain
    nz = np.ones_like(nx)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    nx *= inv_len
    ny *= inv_len
    nz *= inv_len
    max_tilt_deg = float(np.degrees(np.arccos(np.clip(np.min(nz), -1.0, 1.0))))
    rgb = np.stack([nx * 0.5 + 0.5, ny * 0.5 + 0.5, nz * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0 + 0.5, 0, 255).astype(np.uint8), max_tilt_deg


def verify_seam_continuity(rgba: np.ndarray) -> float:
    """Check max edge-vs-interior gradient ratio across periodic wrap seam."""
    seam_x = np.abs(rgba[:, 0, :] - rgba[:, -1, :])
    interior_x = np.abs(rgba[:, 1, :] - rgba[:, 0, :])
    seam_y = np.abs(rgba[0, :, :] - rgba[-1, :, :])
    interior_y = np.abs(rgba[1, :, :] - rgba[0, :, :])
    max_seam_diff = float(max(np.max(seam_x), np.max(seam_y)))
    max_int_diff = float(max(np.max(interior_x), np.max(interior_y), 1e-6))
    return max_seam_diff / max_int_diff


def build_preview_board(channels: np.ndarray, out_preview_png: str) -> Tuple[float, float]:
    """Render a 2x3 verification board: 4 individual channels + reconstructed normal + 2x2 tiled seamless check."""
    tile = 320
    pad = 16
    header = 34
    cols, rows = 3, 2
    w = cols * tile + (cols + 1) * pad
    h = rows * (tile + header) + (rows + 1) * pad
    board = Image.new("RGB", (w, h), (18, 22, 28))
    draw = ImageDraw.Draw(board)

    labels = [
        "Ch0 (R) · t=0.00 Wave Height",
        "Ch1 (G) · t=0.25 Wave Height",
        "Ch2 (B) · t=0.50 Wave Height",
        "Ch3 (A) · t=0.75 Wave Height",
        "Reconstructed Normal (4-Ch Blended)",
        "2x2 Seamless Tile Check (Zero Seam)",
    ]

    # Blend 4 channels with equal Lagarde cross-fade weights at t=0.125
    w_blend = np.array([0.45, 0.35, 0.15, 0.05], dtype=np.float32)
    blended_h = (
        channels[:, :, 0] * w_blend[0] +
        channels[:, :, 1] * w_blend[1] +
        channels[:, :, 2] * w_blend[2] +
        channels[:, :, 3] * w_blend[3]
    )
    normal_rgb, max_tilt_deg = compute_normal_rgb(blended_h, slope_scale=NORMAL_TARGET_SCALE)
    seam_ratio = verify_seam_continuity(channels)

    # 2x2 tiled normal preview centered directly on the wrap seam (shift by 256 px!)
    shifted_h = np.roll(np.roll(blended_h, TEXTURE_RES_PX // 2, axis=0), TEXTURE_RES_PX // 2, axis=1)
    tiled_h = np.tile(shifted_h, (2, 2))
    tiled_normal_rgb, _ = compute_normal_rgb(tiled_h, slope_scale=NORMAL_TARGET_SCALE)

    panels: List[Image.Image] = []
    for c in range(4):
        gray = np.clip(channels[:, :, c] * 255.0 + 0.5, 0, 255).astype(np.uint8)
        panels.append(Image.fromarray(gray, mode="L").convert("RGB").resize((tile, tile), Image.Resampling.BILINEAR))
    panels.append(Image.fromarray(normal_rgb, mode="RGB").resize((tile, tile), Image.Resampling.BILINEAR))
    panels.append(Image.fromarray(tiled_normal_rgb, mode="RGB").resize((tile, tile), Image.Resampling.BILINEAR))

    for idx, (img, label) in enumerate(zip(panels, labels)):
        r = idx // cols
        c = idx % cols
        x0 = pad + c * (tile + pad)
        y0 = pad + r * (tile + header + pad)
        draw.text((x0 + 4, y0 + 8), label, fill=(225, 232, 240))
        board.paste(img, (x0, y0 + header))
        # Draw faint dashed seam crosshair on panel 5 (2x2 seamless tile check)
        if idx == 5:
            cx = x0 + tile // 2
            cy = y0 + header + tile // 2
            draw.line([(cx, y0 + header), (cx, y0 + header + 16)], fill=(255, 220, 60), width=1)
            draw.line([(x0, cy), (x0 + 16, cy)], fill=(255, 220, 60), width=1)

    os.makedirs(os.path.dirname(os.path.abspath(out_preview_png)), exist_ok=True)
    board.save(out_preview_png)
    return max_tilt_deg, seam_ratio


def main() -> None:
    parser = argparse.ArgumentParser(description="Bake Lagarde 4-channel 2D wave-equation concentric rain ripple texture.")
    parser.add_argument("--out-png", default="Saved/VFX/T_RainRipple_4Ch.png", help="Output 512x512 linear RGBA PNG path")
    parser.add_argument("--preview-png", default="", help="Optional verification preview board PNG path")
    args = parser.parse_args()

    print(f"[BakeRainRipple] Solving 2D damped wave PDE ({TEXTURE_RES_PX}x{TEXTURE_RES_PX} x {NUM_CHANNELS}ch, "
          f"tile={TILE_PHYSICAL_SIZE_M:.2f}m, c={WAVE_SPEED_MPS:.2f}m/s, dt={DT_S*1000:.2f}ms)...")
    channels = np.zeros((TEXTURE_RES_PX, TEXTURE_RES_PX, NUM_CHANNELS), dtype=np.float32)
    for ch in range(NUM_CHANNELS):
        channels[:, :, ch] = solve_channel_wave_pde(ch)
        print(f"  Channel {ch}: min={channels[:,:,ch].min():.3f}, mean={channels[:,:,ch].mean():.3f}, max={channels[:,:,ch].max():.3f}")

    rgba_u8 = np.clip(channels * 255.0 + 0.5, 0, 255).astype(np.uint8)
    os.makedirs(os.path.dirname(os.path.abspath(args.out_png)), exist_ok=True)
    Image.fromarray(rgba_u8, mode="RGBA").save(args.out_png)
    print(f"[BakeRainRipple] Saved linear RGBA PNG: {args.out_png}")

    seam_ratio = verify_seam_continuity(channels)
    _, max_tilt_deg = compute_normal_rgb(channels[:, :, 0], slope_scale=NORMAL_TARGET_SCALE)
    if args.preview_png:
        max_tilt_deg, seam_ratio = build_preview_board(channels, args.preview_png)
        print(f"[BakeRainRipple] Saved verification preview board: {args.preview_png}")

    print(f"[BakeRainRipple] QA: max_normal_tilt={max_tilt_deg:.2f} deg (target 19..24 deg), seam_grad_ratio={seam_ratio:.3f} (<= 1.25 seamless)")


if __name__ == "__main__":
    main()
