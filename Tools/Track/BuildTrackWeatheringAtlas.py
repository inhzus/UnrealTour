"""Generate the Track 3.0 Wave 1 authored 2K Track Weathering Decal Atlas
(T_PBR_TrackWeatheringAtlas_{Base,Normal,ORM}.png) under Saved/TrackPBR/.

4-quadrant 2048x2048 (4 x 1024x1024) authored motorsport surface decal atlas:
  - Q0 (u:[0.0..0.5], v:[0.0..0.5]): Type 0 — Heavy-braking asymmetric dual-tyre lockup skidmarks
    with circumferential tread ribs, rubber grain, and feathered lockup onset/release.
  - Q1 (u:[0.5..1.0], v:[0.0..0.5]): Type 1 — Diagonal apex kerb rubber scrub & sheared paint wear.
  - Q2 (u:[0.0..0.5], v:[0.5..1.0]): Type 2 — Gravel-trap exit pebble scatter & radial dust streaks.
  - Q3 (u:[0.5..1.0], v:[0.5..1.0]): Type 3 — Pit-box rubber launch patches, sump oil sheen & carbon dust.

Channel packing:
  - Base   (sRGB):   calibrated linear albedo encoded sRGB
  - Normal (Linear): tangent-space surface normal relief (rubber striations, pebble bumps, oil meniscus)
  - ORM    (Linear): R = decal density / alpha mask, G = authored roughness, B = micro-height / wear

Run via:
    python Tools/Track/BuildTrackWeatheringAtlas.py
"""

from __future__ import annotations

from pathlib import Path
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Saved" / "TrackPBR"
QUAD = 1024
RES = QUAD * 2


def _fbm(rng: np.random.Generator, size: int, freqs: tuple[int, ...]) -> np.ndarray:
    acc = np.zeros((size, size), dtype=np.float32)
    w_sum = 0.0
    for idx, f in enumerate(freqs):
        grid = rng.uniform(0.0, 1.0, size=(f, f)).astype(np.float32)
        img = Image.fromarray((grid * 255.0).astype(np.uint8), "L").resize((size, size), Image.Resampling.BICUBIC)
        w = 0.5 ** idx
        acc += (np.asarray(img, dtype=np.float32) / 255.0) * w
        w_sum += w
    return acc / max(w_sum, 1e-6)


def _height_to_normal(height: np.ndarray, strength: float = 2.6) -> np.ndarray:
    gx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    gy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    nx = -gx
    ny = -gy
    nz = np.ones_like(height)
    inv = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz)
    rgb = np.stack(((nx * inv) * 0.5 + 0.5, (ny * inv) * 0.5 + 0.5, (nz * inv) * 0.5 + 0.5), axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def _smoothstep(a: float, b: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - a) / max(b - a, 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def build_weathering_atlas(out_dir: Path = OUT_DIR) -> dict[str, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(58001)

    base = np.full((RES, RES, 3), 0.02, dtype=np.float32)
    alpha = np.zeros((RES, RES), dtype=np.float32)
    rough = np.full((RES, RES), 0.65, dtype=np.float32)
    height = np.full((RES, RES), 0.50, dtype=np.float32)

    u = np.linspace(0.0, 1.0, QUAD, dtype=np.float32)[None, :]  # along (X)
    v = np.linspace(0.0, 1.0, QUAD, dtype=np.float32)[:, None]  # across (Y)

    # ------------------------------------------------------------------
    # Q0 (Top-Left): Type 0 — Heavy-Braking Asymmetric Dual-Tyre Skidmarks
    # ------------------------------------------------------------------
    n0_coarse = _fbm(rng, QUAD, (8, 16, 32))
    n0_fine = _fbm(rng, QUAD, (32, 96, 192))
    along_env = _smoothstep(0.02, 0.18, u) * _smoothstep(0.98, 0.70, u)
    wobble = (n0_coarse - 0.5) * 0.042 + 0.012 * np.sin(u * 2.0 * np.pi * 2.2)

    # Left & right GT3 305 mm slick/wet tyres with staggered lockup onset and tread-rib micro-striation
    d1 = np.abs(v - (0.28 + wobble))
    d2 = np.abs(v - (0.72 - wobble * 0.85))
    t1 = 1.0 - _smoothstep(0.068, 0.135, d1)
    t2 = (1.0 - _smoothstep(0.062, 0.128, d2)) * (0.60 + 0.40 * _smoothstep(0.08, 0.42, u))
    # Subtle inner rain-groove/shoulder striations + rubber clumping
    rib1 = 0.74 + 0.26 * np.sin((v - 0.28) * 180.0 + n0_fine * 2.4)
    rib2 = 0.74 + 0.26 * np.sin((v - 0.72) * 180.0 - n0_fine * 2.4)
    chatter = 0.78 + 0.22 * np.sin(u * 2.0 * np.pi * 26.0 + n0_coarse * 4.5)
    skid_a = np.clip(np.maximum(t1 * rib1, t2 * rib2) * along_env * chatter * (0.62 + 0.58 * n0_fine), 0.0, 1.0)
    skid_col = np.array([0.012, 0.012, 0.014], dtype=np.float32) * (0.80 + 0.45 * n0_fine[:, :, None])
    skid_r = np.clip(0.56 - 0.12 * skid_a + (n0_fine - 0.5) * 0.10, 0.38, 0.74)
    skid_h = 0.50 + 0.14 * skid_a * (0.6 + 0.4 * n0_fine)

    base[:QUAD, :QUAD] = skid_col
    alpha[:QUAD, :QUAD] = skid_a
    rough[:QUAD, :QUAD] = skid_r
    height[:QUAD, :QUAD] = skid_h

    # ------------------------------------------------------------------
    # Q1 (Top-Right): Type 1 — Diagonal Apex Kerb Rubber Scrub & Wear
    # ------------------------------------------------------------------
    n1_coarse = _fbm(rng, QUAD, (10, 24, 48))
    n1_fine = _fbm(rng, QUAD, (48, 128, 256))
    k_along = _smoothstep(0.02, 0.18, u) * _smoothstep(0.98, 0.78, u)
    k_across = _smoothstep(0.05, 0.22, v) * _smoothstep(0.97, 0.76, v)
    diag = (u * 7.0 + v * 1.15 + (n1_coarse - 0.5) * 0.28) % 1.0
    smear = 1.0 - _smoothstep(0.10, 0.38, np.abs(diag - 0.5))
    micro_rib = 0.72 + 0.28 * np.sin((u * 56.0 + v * 12.0) * np.pi + n1_fine * 3.0)
    kerb_a = np.clip(k_along * k_across * (0.34 + 0.66 * smear) * micro_rib * (0.55 + 0.65 * n1_fine), 0.0, 1.0)
    kerb_col = np.array([0.015, 0.015, 0.017], dtype=np.float32) * (0.85 + 0.35 * n1_fine[:, :, None])
    kerb_r = np.clip(0.62 - 0.08 * kerb_a + (n1_fine - 0.5) * 0.12, 0.48, 0.80)
    kerb_h = 0.50 + 0.12 * kerb_a * micro_rib

    base[:QUAD, QUAD:] = kerb_col
    alpha[:QUAD, QUAD:] = kerb_a
    rough[:QUAD, QUAD:] = kerb_r
    height[:QUAD, QUAD:] = kerb_h

    # ------------------------------------------------------------------
    # Q2 (Bottom-Left): Type 2 — Gravel-Trap Exit Pebble Scatter & Dust Fan
    # ------------------------------------------------------------------
    n2_dust = _fbm(rng, QUAD, (6, 18, 48))
    n2_grain = _fbm(rng, QUAD, (64, 160, 256))
    g_along = _smoothstep(0.02, 0.14, u) * _smoothstep(0.98, 0.24, u)
    # Denser near v=0 (gravel trap border), feathering organically across tarmac toward v=1
    g_taper = 1.0 - _smoothstep(0.06, 0.90, v + (n2_dust - 0.5) * 0.30)
    dust_streak = 0.52 + 0.48 * _smoothstep(0.28, 0.76, n2_dust + 0.22 * np.sin(u * 2.0 * np.pi * 5.0 + v * 9.0))
    # Discrete scattered rounded pebbles embedded in the dust trail
    peb_field = np.zeros((QUAD, QUAD), dtype=np.float32)
    peb_n = 1100
    px = rng.uniform(0.04, 0.92, size=peb_n)
    py = (rng.uniform(0.0, 1.0, size=peb_n) ** 1.65) * 0.82
    pr = rng.uniform(1.8, 5.2, size=peb_n)
    for x0, y0, rad in zip(px, py, pr):
        cx = int(x0 * QUAD)
        cy = int(y0 * QUAD)
        ir = int(np.ceil(rad)) + 1
        x_lo, x_hi = max(0, cx - ir), min(QUAD, cx + ir + 1)
        y_lo, y_hi = max(0, cy - ir), min(QUAD, cy + ir + 1)
        yy, xx = np.ogrid[y_lo:y_hi, x_lo:x_hi]
        d = np.sqrt((xx - cx) ** 2 + (yy - cy) ** 2) / max(rad, 1.0)
        dome = np.clip(1.0 - d * d, 0.0, 1.0)
        peb_field[y_lo:y_hi, x_lo:x_hi] = np.maximum(peb_field[y_lo:y_hi, x_lo:x_hi], dome)

    peb_mask = _smoothstep(0.18, 0.55, peb_field) * g_along
    grav_a = np.clip(g_along * g_taper * dust_streak * 0.78 + peb_mask * 0.85, 0.0, 1.0)
    # Neutral gray-beige albedo (tinted per circuit in M_*Weathering shader!)
    dust_rgb = np.array([0.24, 0.23, 0.21], dtype=np.float32) * (0.82 + 0.36 * n2_grain[:, :, None])
    peb_rgb = np.array([0.34, 0.33, 0.31], dtype=np.float32) * (0.78 + 0.44 * n2_grain[:, :, None])
    grav_col = dust_rgb * (1.0 - peb_mask[:, :, None]) + peb_rgb * peb_mask[:, :, None]
    grav_r = np.clip(0.92 - 0.08 * peb_mask + (n2_grain - 0.5) * 0.06, 0.82, 0.97)
    grav_h = 0.46 + 0.42 * peb_field * g_along + 0.06 * n2_grain

    base[QUAD:, :QUAD] = grav_col
    alpha[QUAD:, :QUAD] = grav_a
    rough[QUAD:, :QUAD] = grav_r
    height[QUAD:, :QUAD] = grav_h

    # ------------------------------------------------------------------
    # Q3 (Bottom-Right): Type 3 — Pit-Box Rubber Launch, Oil Sheen & Carbon Dust
    # ------------------------------------------------------------------
    n3_macro = _fbm(rng, QUAD, (8, 20, 48))
    n3_fine = _fbm(rng, QUAD, (48, 128, 256))
    qx = (u - 0.5) * 2.0
    qy = (v - 0.5) * 2.0
    r2 = qx * qx + qy * qy
    carbon_blob = 1.0 - _smoothstep(0.18, 0.92, r2 + (n3_macro - 0.5) * 0.36)
    # Dual pit-stop tyre-burnout wheel-spin patches inside pit box
    box_t1 = (1.0 - _smoothstep(0.14, 0.26, np.abs(qy + 0.42))) * (1.0 - _smoothstep(0.30, 0.72, np.abs(qx)))
    box_t2 = (1.0 - _smoothstep(0.14, 0.26, np.abs(qy - 0.42))) * (1.0 - _smoothstep(0.30, 0.72, np.abs(qx)))
    box_rubber = np.maximum(box_t1, box_t2) * (0.65 + 0.35 * n3_fine)
    # Central engine sump oil puddle / drip blotch (glossy low roughness!)
    oil_dist = np.hypot((qx - 0.06) * 1.45, (qy + 0.04) * 1.75) + (n3_macro - 0.5) * 0.14
    oil_spot = 1.0 - _smoothstep(0.08, 0.34, oil_dist)
    pit_a = np.clip((carbon_blob * 0.58 + box_rubber * 0.62 + oil_spot * 0.72) * (0.68 + 0.48 * n3_fine), 0.0, 1.0)
    pit_col = np.array([0.020, 0.020, 0.023], dtype=np.float32) * (1.0 - 0.45 * oil_spot[:, :, None]) * (0.85 + 0.30 * n3_fine[:, :, None])
    pit_r = np.clip(0.70 - 0.14 * box_rubber - 0.46 * oil_spot + (n3_fine - 0.5) * 0.08, 0.20, 0.86)
    pit_h = 0.50 + 0.08 * box_rubber - 0.05 * oil_spot + 0.04 * n3_fine

    base[QUAD:, QUAD:] = pit_col
    alpha[QUAD:, QUAD:] = pit_a
    rough[QUAD:, QUAD:] = pit_r
    height[QUAD:, QUAD:] = pit_h

    base_srgb = np.clip(np.power(np.clip(base, 0.0, 1.0), 1.0 / 2.2) * 255.0, 0, 255).astype(np.uint8)
    norm_rgb = _height_to_normal(height, strength=3.0)
    orm_rgb = np.clip(np.stack((alpha, rough, height), axis=-1) * 255.0, 0, 255).astype(np.uint8)

    paths = {
        "Base": out_dir / "T_PBR_TrackWeatheringAtlas_Base.png",
        "Normal": out_dir / "T_PBR_TrackWeatheringAtlas_Normal.png",
        "ORM": out_dir / "T_PBR_TrackWeatheringAtlas_ORM.png",
    }
    Image.fromarray(base_srgb, "RGB").save(paths["Base"])
    Image.fromarray(norm_rgb, "RGB").save(paths["Normal"])
    Image.fromarray(orm_rgb, "RGB").save(paths["ORM"])
    return paths


if __name__ == "__main__":
    out = build_weathering_atlas()
    for k, p in out.items():
        print(f"Generated {k}: {p} ({p.stat().st_size // 1024} KB)")
