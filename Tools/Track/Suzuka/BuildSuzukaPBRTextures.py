"""Generate dedicated, reproducible seamless 2K PBR turf & clay-loam verge textures
exclusively for Suzuka International Racing Course (Wave 1 — Photorealistic Turf Upgrade).

Decouples Suzuka completely from Spa-Francorchamps' Belgian Ardennes grass texture!

Usage:
    mise exec -- python Tools/Track/Suzuka/BuildSuzukaPBRTextures.py

Outputs staged PNGs into Saved/SuzukaPBR/:
  - T_Suzuka_GrassMie_{Base,Normal,ORM}.png   (2048x2048, Mie Prefecture autumn olive + golden-ochre dry zoysia/susuki)
  - T_Suzuka_SoilMie_{Base,Normal,ORM}.png    (2048x2048, warm Japanese Mie clay-loam & fine river grit verge)

ORM channel packing:
  R = Ambient Occlusion [0..1]
  G = Roughness         [0..1]
  B = Height            [0..1]
"""

from __future__ import annotations

from pathlib import Path
import time
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[3]
OUT_DIR = ROOT / "Saved" / "SuzukaPBR"


def periodic_fbm(size: int, base_freqs: list[tuple[int, float]], seed: int) -> np.ndarray:
    """Exact seamless periodic multi-octave value noise via FFT zero-padding."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    w_sum = 0.0
    for freq, amp in base_freqs:
        grid = rng.random((freq, freq), dtype=np.float32)
        fft_small = np.fft.rfft2(grid)
        fft_big = np.zeros((size, size // 2 + 1), dtype=np.complex64)
        half = freq // 2
        fft_big[:half, : half + 1] = fft_small[:half, : half + 1]
        if freq > 1:
            fft_big[-half:, : half + 1] = fft_small[-half:, : half + 1]
        up = np.fft.irfft2(fft_big, s=(size, size)).astype(np.float32)
        up *= (size / freq) ** 2
        mn, mx = float(up.min()), float(up.max())
        if mx > mn + 1e-6:
            up = (up - mn) / (mx - mn)
        acc += up * amp
        w_sum += amp
    return np.clip(acc / max(w_sum, 1e-6), 0.0, 1.0)


def periodic_blur(arr: np.ndarray, sigma_px: float) -> np.ndarray:
    """Exact periodic Gaussian blur in frequency domain."""
    h, w = arr.shape
    fy = np.fft.fftfreq(h).astype(np.float32)[:, None]
    fx = np.fft.rfftfreq(w).astype(np.float32)[None, :]
    kernel = np.exp(-2.0 * (np.pi ** 2) * (sigma_px ** 2) * (fx * fx + fy * fy)).astype(np.float32)
    return np.fft.irfft2(np.fft.rfft2(arr) * kernel, s=(h, w)).astype(np.float32)


def height_to_normal(height: np.ndarray, strength: float) -> np.ndarray:
    """Seamless DirectX-convention tangent-space normal map (uint8 RGB) via Scharr 3x3."""
    xm = np.roll(height, 1, axis=1)
    xp = np.roll(height, -1, axis=1)
    ym = np.roll(height, 1, axis=0)
    yp = np.roll(height, -1, axis=0)

    dx = (
        3.0 * (np.roll(xp, 1, axis=0) - np.roll(xm, 1, axis=0))
        + 10.0 * (xp - xm)
        + 3.0 * (np.roll(xp, -1, axis=0) - np.roll(xm, -1, axis=0))
    ) / 32.0
    dy = (
        3.0 * (np.roll(yp, 1, axis=1) - np.roll(ym, 1, axis=1))
        + 10.0 * (yp - ym)
        + 3.0 * (np.roll(yp, -1, axis=1) - np.roll(ym, -1, axis=1))
    ) / 32.0

    nx = -dx * strength
    ny = -dy * strength
    nz = np.ones_like(height, dtype=np.float32)
    inv_len = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    nx *= inv_len
    ny *= inv_len
    nz *= inv_len

    rgb = np.stack([nx * 0.5 + 0.5, ny * 0.5 + 0.5, nz * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0 + 0.5, 0, 255).astype(np.uint8)


def height_to_ao(height: np.ndarray, radius_px: float, strength: float) -> np.ndarray:
    """Fast cavity ambient occlusion comparing height against local neighborhood."""
    local_mean = periodic_blur(height, radius_px)
    cavity = np.clip((local_mean - height) * strength, 0.0, 1.0)
    return np.clip(1.0 - cavity, 0.14, 1.0)


def linear_to_srgb_u8(lin: np.ndarray) -> np.ndarray:
    lin = np.clip(lin, 0.0, 1.0)
    srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * np.power(lin, 1.0 / 2.4) - 0.055)
    return np.clip(srgb * 255.0 + 0.5, 0, 255).astype(np.uint8)


def save_set(
    name: str,
    base_lin: np.ndarray,
    normal_u8: np.ndarray,
    ao: np.ndarray,
    rough: np.ndarray,
    height: np.ndarray,
) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    Image.fromarray(linear_to_srgb_u8(base_lin), mode="RGB").save(
        OUT_DIR / f"{name}_Base.png", compress_level=4
    )
    Image.fromarray(normal_u8, mode="RGB").save(
        OUT_DIR / f"{name}_Normal.png", compress_level=4
    )
    orm = np.stack(
        [
            np.clip(ao * 255.0 + 0.5, 0, 255).astype(np.uint8),
            np.clip(rough * 255.0 + 0.5, 0, 255).astype(np.uint8),
            np.clip(height * 255.0 + 0.5, 0, 255).astype(np.uint8),
        ],
        axis=-1,
    )
    Image.fromarray(orm, mode="RGB").save(
        OUT_DIR / f"{name}_ORM.png", compress_level=4
    )
    print(f"  saved {name} ({normal_u8.shape[1]}x{normal_u8.shape[0]})", flush=True)


def periodic_voronoi_stones(size: int, cells: int, seed: int, jitter: float = 0.85):
    """Exact seamless periodic cellular Voronoi returning (d1, d2_minus_d1, hash1, hash2)."""
    rng = np.random.default_rng(seed)
    px = rng.random((cells, cells), dtype=np.float32) * jitter + (1.0 - jitter) * 0.5
    py = rng.random((cells, cells), dtype=np.float32) * jitter + (1.0 - jitter) * 0.5
    h1 = rng.random((cells, cells), dtype=np.float32)
    h2 = rng.random((cells, cells), dtype=np.float32)

    coords = (np.arange(size, dtype=np.float32) + 0.5) * (cells / float(size))
    gx = np.floor(coords).astype(np.int32)
    fx = coords - gx

    d1 = np.full((size, size), 1e9, dtype=np.float32)
    d2 = np.full((size, size), 1e9, dtype=np.float32)
    best_h1 = np.zeros((size, size), dtype=np.float32)
    best_h2 = np.zeros((size, size), dtype=np.float32)

    for oy in (-1, 0, 1):
        iy = (gx + oy) % cells
        for ox in (-1, 0, 1):
            ix = (gx + ox) % cells
            cx = px[iy[:, None], ix[None, :]] + ox - fx[None, :]
            cy = py[iy[:, None], ix[None, :]] + oy - fx[:, None]
            dist2 = cx * cx + cy * cy

            closer1 = dist2 < d1
            closer2 = (~closer1) & (dist2 < d2)
            d2 = np.where(closer1, d1, np.where(closer2, dist2, d2))
            d1 = np.where(closer1, dist2, d1)
            if np.any(closer1):
                best_h1 = np.where(closer1, h1[iy[:, None], ix[None, :]], best_h1)
                best_h2 = np.where(closer1, h2[iy[:, None], ix[None, :]], best_h2)

    sd1 = np.sqrt(d1)
    sd2 = np.sqrt(d2)
    return sd1, sd2 - sd1, best_h1, best_h2


# ------------------------------------------------------------------ 1. Mie Prefecture Autumn Zoysia/Susuki Turf
def build_suzuka_grass_mie(size: int = 2048):
    # Wave 1 3-octave Japanese Mie Prefecture autumn turf:
    #   - Warm olive-green Japanese zoysia sward mixed with 24-32% golden-ochre dry autumn zoysia/susuki patches
    #   - Warm Mie clay-loam & golden thatch root cavities surviving Mip 0..4
    rng = np.random.default_rng(2601)
    macro_fbm = periodic_fbm(size, [(3, 0.42), (7, 0.34), (16, 0.24)], seed=2602)
    autumn_zone = periodic_fbm(size, [(2, 0.45), (5, 0.35), (12, 0.20)], seed=2609)
    clump = periodic_fbm(size, [(14, 0.40), (42, 0.35), (112, 0.25)], seed=2603)
    soil_h = periodic_fbm(size, [(32, 0.40), (128, 0.35), (384, 0.25)], seed=2604)

    # Octave 1: Macro zoysia/susuki tussocks (cells=9 & 17 -> survives Mip 2..4)
    d1_t1, _, h1_t1, _ = periodic_voronoi_stones(size, 9, seed=2605, jitter=0.88)
    d1_t2, _, h1_t2, _ = periodic_voronoi_stones(size, 17, seed=2606, jitter=0.88)
    tussock_a = np.clip(1.0 - d1_t1 * 1.15, 0.0, 1.0) ** 1.25 * (0.58 + 0.42 * h1_t1)
    tussock_b = np.clip(1.0 - d1_t2 * 1.10, 0.0, 1.0) ** 1.20 * (0.55 + 0.45 * h1_t2)
    macro_h = periodic_blur(0.56 * (0.58 * tussock_a + 0.42 * tussock_b) + 0.44 * macro_fbm, sigma_px=12.5)
    mn, mx = float(macro_h.min()), float(macro_h.max())
    macro_h = (macro_h - mn) / max(mx - mn, 1e-5)

    # Warm Mie clay-loam & autumn thatch root bed
    height = np.clip(0.30 * macro_h + 0.14 * soil_h, 0.0, 0.55)
    albedo = np.empty((size, size, 3), dtype=np.float32)
    albedo[..., 0] = 0.056 + 0.026 * soil_h
    albedo[..., 1] = 0.048 + 0.020 * soil_h
    albedo[..., 2] = 0.022 + 0.010 * soil_h

    # Octave 2: 38,000 wider (3-4 px) autumn zoysia & golden susuki fanned sprays
    n_mid = 38000
    mx0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    my0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    m_ang = clump[my0, mx0] * (2.0 * np.pi) + rng.normal(0.0, 0.68, size=n_mid).astype(np.float32)
    mdx = np.cos(m_ang)
    mdy = np.sin(m_ang)
    mcx = -mdy * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mcy = mdx * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mlen = rng.uniform(14.0, 32.0, size=n_mid).astype(np.float32)
    m_tuss = macro_h[my0, mx0]
    m_aut = autumn_zone[my0, mx0]

    m_roll = rng.random(n_mid, dtype=np.float32)
    # 24-35% golden-ochre dry zoysia/susuki blades concentrated in autumn macro patches
    m_ochre = m_roll > (0.82 - 0.30 * m_aut)
    m_olive = (m_roll > 0.38) & (~m_ochre)
    mr = np.where(m_ochre, 0.156, np.where(m_olive, 0.088, 0.064)).astype(np.float32)
    mg = np.where(m_ochre, 0.122, np.where(m_olive, 0.098, 0.082)).astype(np.float32)
    mb = np.where(m_ochre, 0.044, np.where(m_olive, 0.036, 0.029)).astype(np.float32)
    m_jit = rng.uniform(0.78, 1.24, size=n_mid).astype(np.float32) * (0.75 + 0.48 * m_tuss)
    mr *= m_jit
    mg *= m_jit
    mb *= m_jit
    mh_peak = (0.38 + 0.44 * m_tuss) * rng.uniform(0.82, 1.14, size=n_mid).astype(np.float32)

    m_px_perp_x = np.round(-mdy).astype(np.int32)
    m_px_perp_y = np.round(mdx).astype(np.int32)
    for s in range(13):
        t = s / 12.0
        px = np.round(mx0 + (mdx * t + mcx * t * t) * mlen).astype(np.int32) % size
        py = np.round(my0 + (mdy * t + mcy * t * t) * mlen).astype(np.int32) % size
        h_val = (0.20 + 0.80 * (t ** 0.62)) * mh_peak
        shade = 0.46 + 0.66 * (t ** 0.72)
        offsets = (0, -1, 1) if t < 0.68 else (0, 1)
        for off in offsets:
            ox = (px + m_px_perp_x * off) % size
            oy = (py + m_px_perp_y * off) % size
            hv = h_val * (1.0 if off == 0 else 0.93)
            sh = shade * (1.0 if off == 0 else 0.92)
            mask = hv > height[oy, ox]
            if np.any(mask):
                yy, xx = oy[mask], ox[mask]
                height[yy, xx] = hv[mask]
                albedo[yy, xx, 0] = mr[mask] * sh
                albedo[yy, xx, 1] = mg[mask] * sh
                albedo[yy, xx, 2] = mb[mask] * sh

    # Octave 3: 135,000 crisp curved zoysia & dry autumn grass blades
    n_blades = 135000
    bx = rng.integers(0, size, size=n_blades, dtype=np.int32)
    by = rng.integers(0, size, size=n_blades, dtype=np.int32)
    base_ang = clump[by, bx] * (2.0 * np.pi) + rng.normal(0.0, 0.90, size=n_blades).astype(np.float32)
    dx = np.cos(base_ang)
    dy = np.sin(base_ang)
    cx = -dy * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    cy = dx * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    length = rng.uniform(7.0, 18.5, size=n_blades).astype(np.float32)
    b_tuss = macro_h[by, bx]
    b_aut = autumn_zone[by, bx]

    roll = rng.random(n_blades, dtype=np.float32)
    is_ochre = roll > (0.82 - 0.28 * b_aut)
    is_olive = (roll > 0.40) & (~is_ochre)
    br = np.where(is_ochre, 0.164, np.where(is_olive, 0.092, 0.066)).astype(np.float32)
    bg = np.where(is_ochre, 0.128, np.where(is_olive, 0.102, 0.086)).astype(np.float32)
    bb = np.where(is_ochre, 0.046, np.where(is_olive, 0.038, 0.031)).astype(np.float32)
    jitter_l = rng.uniform(0.80, 1.24, size=n_blades).astype(np.float32) * (0.78 + 0.44 * b_tuss)
    br *= jitter_l
    bg *= jitter_l
    bb *= jitter_l
    bh_peak = np.clip((0.46 + 0.52 * b_tuss) * rng.uniform(0.82, 1.12, size=n_blades).astype(np.float32), 0.25, 1.0)

    steps = 11
    for s in range(steps):
        t = s / float(steps - 1)
        px = np.round(bx + (dx * t + cx * t * t) * length).astype(np.int32) % size
        py = np.round(by + (dy * t + cy * t * t) * length).astype(np.int32) % size
        h_val = (0.18 + 0.82 * (t ** 0.65)) * bh_peak
        shade = 0.44 + 0.70 * (t ** 0.68)
        mask = h_val > height[py, px]
        if np.any(mask):
            my, mx = py[mask], px[mask]
            height[my, mx] = h_val[mask]
            albedo[my, mx, 0] = br[mask] * shade
            albedo[my, mx, 1] = bg[mask] * shade
            albedo[my, mx, 2] = bb[mask] * shade
        if t < 0.55:
            px2 = (px + (1 if (s & 1) == 0 else -1)) % size
            h_val2 = h_val * 0.92
            mask2 = h_val2 > height[py, px2]
            if np.any(mask2):
                my2, mx2 = py[mask2], px2[mask2]
                height[my2, mx2] = h_val2[mask2]
                sh2 = shade * 0.90
                albedo[my2, mx2, 0] = br[mask2] * sh2
                albedo[my2, mx2, 1] = bg[mask2] * sh2
                albedo[my2, mx2, 2] = bb[mask2] * sh2

    # Mip-surviving macro tussock & golden autumn patch modulation (+/-24%)
    albedo *= (0.76 + 0.48 * macro_h)[..., None]
    autumn_warm = np.array([1.26, 1.06, 0.72], dtype=np.float32)
    aut_mix = np.clip((autumn_zone - 0.50) * 1.75, 0.0, 0.45)[..., None]
    albedo = albedo * (1.0 - aut_mix) + (albedo * autumn_warm) * aut_mix

    ao_micro = height_to_ao(height, radius_px=4.0, strength=2.5)
    ao_macro = height_to_ao(macro_h, radius_px=26.0, strength=2.3)
    ao = np.clip(ao_micro * (0.64 + 0.36 * ao_macro) * (0.72 + 0.28 * macro_h), 0.38, 1.0)
    albedo *= (0.76 + 0.24 * ao_macro)[..., None]

    # Matte fibrous autumn turf roughness (0.84..0.96)
    rough = np.clip(0.95 - 0.09 * height + 0.04 * (1.0 - macro_h) + 0.03 * (autumn_zone - 0.5), 0.84, 0.96)

    # Multi-scale composite height & normal surviving Mip 2..5
    height_out = np.clip(0.42 * macro_h + 0.58 * height, 0.0, 1.0)
    n_micro = (height_to_normal(height, strength=4.8).astype(np.float32) / 255.0) * 2.0 - 1.0
    n_macro = (height_to_normal(macro_h, strength=18.5).astype(np.float32) / 255.0) * 2.0 - 1.0
    nx = n_micro[..., 0] * 0.72 + n_macro[..., 0] * 0.68
    ny = n_micro[..., 1] * 0.72 + n_macro[..., 1] * 0.68
    nz = np.ones_like(nx, dtype=np.float32)
    inv_l = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    normal = np.clip((np.stack([nx * inv_l, ny * inv_l, nz * inv_l], axis=-1) * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)

    save_set("T_Suzuka_GrassMie", albedo, normal, ao, rough, height_out)


# ------------------------------------------------------------------ 2. Warm Japanese Mie Clay-Loam Verge Soil
def build_suzuka_soil_mie(size: int = 2048):
    # Warm red-brown Japanese Mie clay-loam verge soil + fine pale river gravel grit
    _, ed_grit, h1_g, h2_g = periodic_voronoi_stones(size, 236, seed=2701, jitter=0.90)
    clod = periodic_fbm(size, [(12, 0.34), (40, 0.34), (128, 0.32)], seed=2702)
    fine = periodic_fbm(size, [(192, 0.45), (512, 0.55)], seed=2703)
    macro = periodic_fbm(size, [(3, 0.50), (10, 0.50)], seed=2704)

    grit_present = (h1_g > 0.80).astype(np.float32)
    grit_h = np.clip(ed_grit * 3.8, 0.0, 1.0) ** 0.55 * grit_present
    height = np.clip(0.16 + 0.46 * clod + 0.22 * fine + 0.24 * grit_h, 0.0, 1.0)

    # Distinct warm Kanto/Mie clay-loam palette (warmer ochre/red-brown than dark Spa mud)
    damp_clay = np.array([0.068, 0.048, 0.029], dtype=np.float32)
    dry_loam = np.array([0.132, 0.098, 0.062], dtype=np.float32)
    river_grit = np.array([0.168, 0.156, 0.134], dtype=np.float32)

    mix_s = np.clip(0.26 + 0.54 * clod + 0.28 * (macro - 0.5), 0.0, 1.0)[..., None]
    base = damp_clay * (1.0 - mix_s) + dry_loam * mix_s
    g_mask = np.clip(grit_h * 1.9, 0.0, 1.0)[..., None]
    base = base * (1.0 - g_mask) + river_grit * (0.78 + 0.34 * h2_g[..., None]) * g_mask
    base *= (0.82 + 0.36 * fine)[..., None]

    ao = height_to_ao(height, radius_px=5.0, strength=2.7)
    base *= (0.72 + 0.28 * ao)[..., None]
    rough = np.clip(0.93 - 0.08 * grit_h + 0.06 * (fine - 0.5), 0.80, 0.98)
    normal = height_to_normal(height, strength=6.6)
    save_set("T_Suzuka_SoilMie", base, normal, ao, rough, height)


def main() -> None:
    t0 = time.perf_counter()
    print("Generating Suzuka Mie Prefecture 2K PBR turf & verge soil textures ->", OUT_DIR, flush=True)
    build_suzuka_grass_mie(2048)
    build_suzuka_soil_mie(2048)
    print(f"Done in {time.perf_counter() - t0:.1f}s.", flush=True)


if __name__ == "__main__":
    main()
