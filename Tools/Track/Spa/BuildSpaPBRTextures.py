"""Generate reproducible, seamless 2K/1K PBR texture sets exclusively for
Circuit de Spa-Francorchamps (Stage 3 / Item 131 — Visuals P0).

Usage:
    mise exec -- python Tools/Track/Spa/BuildSpaPBRTextures.py

Outputs staged PNGs into Saved/SpaPBR/:
  - T_Spa_Asphalt_{Base,Normal,ORM}.png         (2048x2048, dark Belgian porphyry/basalt SMA)
  - T_Spa_AsphaltRunoff_{Base,Normal,ORM}.png   (2048x2048, weathered open-graded runoff tarmac)
  - T_Spa_KerbConcrete_{Normal,ORM}.png         (2048x2048, cast FIA concrete kerb aggregate/pits)
  - T_Spa_Astroturf_{Base,Normal,ORM}.png       (2048x2048, high-res woven emerald FIA astroturf)
  - T_Spa_GravelArdennes_{Base,Normal,ORM}.png  (2048x2048, Ardennes schist/river-stone pebbles)
  - T_Spa_GrassArdennes_{Base,Normal,ORM}.png   (2048x2048, lush dark-green Ardennes forest turf)
  - T_Spa_SoilArdennes_{Base,Normal,ORM}.png    (2048x2048, damp Ardennes humus/mud + slate grit)
  - T_Spa_SlateRock_{Base,Normal,ORM}.png       (2048x2048, stratified Ardennes shale/slate rock)
  - T_Spa_Armco_{Normal,ORM}.png                (1024x1024, galvanized corrugated Armco W-beam)
  - T_Spa_RubberTyre_{Normal,ORM}.png           (1024x1024, stacked FIA rubber tyre wall ribs)
  - T_Spa_Concrete_{Normal,ORM}.png             (1024x1024, cast formwork concrete for stands/pits)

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
OUT_DIR = ROOT / "Saved" / "SpaPBR"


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
    base_lin: np.ndarray | None,
    normal_u8: np.ndarray,
    ao: np.ndarray,
    rough: np.ndarray,
    height: np.ndarray,
) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if base_lin is not None:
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


# ------------------------------------------------------------------ 1. Belgian SMA Racing Asphalt
def build_spa_asphalt(size: int = 2048):
    # Dark Belgian Ardennes porphyry/basalt Stone Mastic Asphalt (1.5 m tile -> 1365 px/m)
    _, ed_coarse, h1_c, h2_c = periodic_voronoi_stones(size, 204, seed=1101)
    _, ed_med, h1_m, h2_m = periodic_voronoi_stones(size, 336, seed=1102)
    fine_grit = periodic_fbm(size, [(96, 0.35), (256, 0.40), (512, 0.25)], seed=1103)
    macro = periodic_fbm(size, [(4, 0.45), (12, 0.35), (32, 0.20)], seed=1104)

    stone_c = np.clip(ed_coarse * 4.3, 0.0, 1.0) ** 0.52 * (0.68 + 0.32 * h1_c)
    stone_m = np.clip(ed_med * 4.6, 0.0, 1.0) ** 0.54 * (0.62 + 0.38 * h1_m)
    stone_h = np.maximum(stone_c, stone_m * 0.90)
    height = np.clip(0.16 + 0.68 * stone_h + 0.16 * fine_grit, 0.0, 1.0)

    # Rich dark Belgian basalt/porphyry mineral flecks (slightly cooler/deeper charcoal than Silverstone)
    mineral = np.where(stone_c >= stone_m * 0.90, h2_c, h2_m)
    stone_lum = 0.030 + 0.028 * mineral + 0.016 * (mineral > 0.89).astype(np.float32)
    binder_lum = 0.017 + 0.011 * fine_grit
    stone_mask = np.clip((stone_h - 0.20) * 3.3, 0.0, 1.0)

    base_l = (binder_lum * (1.0 - stone_mask) + stone_lum * stone_mask) * (0.90 + 0.20 * macro)
    # Subtle cool porphyry blue-grey vs warm quartzite mineral flecks
    cool = (mineral - 0.45) * 0.09
    base = np.stack(
        [
            base_l * (0.98 + cool * 0.6),
            base_l * (0.99 + cool * 0.2),
            base_l * (1.04 - cool * 0.5),
        ],
        axis=-1,
    )

    ao = height_to_ao(height, radius_px=3.5, strength=2.4)
    rough = np.clip(
        0.82 - 0.22 * stone_mask + 0.10 * (fine_grit - 0.5) + 0.08 * (macro - 0.5),
        0.48,
        0.93,
    )
    normal = height_to_normal(height, strength=4.6)
    save_set("T_Spa_Asphalt", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 2. Spa Runoff Coarse Asphalt
def build_spa_asphalt_runoff(size: int = 2048):
    # Weathered open-graded Belgian runoff asphalt (2.0 m tile -> 1024 px/m)
    _, ed_c, h1_c, h2_c = periodic_voronoi_stones(size, 152, seed=1201)
    _, ed_m, h1_m, h2_m = periodic_voronoi_stones(size, 268, seed=1202)
    _, crack_edge, _, _ = periodic_voronoi_stones(size, 7, seed=1203, jitter=0.92)
    fine_grit = periodic_fbm(size, [(64, 0.35), (192, 0.40), (512, 0.25)], seed=1204)
    macro = periodic_fbm(size, [(3, 0.40), (8, 0.35), (24, 0.25)], seed=1205)

    crack_warp = (macro - 0.5) * 0.042
    crack_mask = np.clip(1.0 - np.abs(crack_edge + crack_warp) / 0.011, 0.0, 1.0)
    crack = crack_mask * np.clip((macro - 0.58) * 4.5, 0.0, 1.0)

    stone_c = np.clip(ed_c * 3.9, 0.0, 1.0) ** 0.54 * (0.65 + 0.35 * h1_c)
    stone_m = np.clip(ed_m * 4.3, 0.0, 1.0) ** 0.54 * (0.60 + 0.40 * h1_m)
    stone_h = np.maximum(stone_c, stone_m * 0.88)
    height = np.clip(0.20 + 0.64 * stone_h + 0.16 * fine_grit - 0.32 * crack, 0.0, 1.0)

    mineral = np.where(stone_c >= stone_m * 0.88, h2_c, h2_m)
    stone_mask = np.clip((stone_h - 0.20) * 3.0, 0.0, 1.0)
    stone_lum = 0.056 + 0.040 * mineral + 0.020 * (mineral > 0.86).astype(np.float32)
    binder_lum = 0.036 + 0.016 * fine_grit
    base_l = (binder_lum * (1.0 - stone_mask) + stone_lum * stone_mask) * (0.86 + 0.28 * macro)
    base_l *= 1.0 - 0.55 * crack
    cool = (mineral - 0.46) * 0.09
    base = np.stack(
        [
            base_l * (0.98 + cool * 0.6),
            base_l * (0.99 + cool * 0.2),
            base_l * (1.04 - cool * 0.4),
        ],
        axis=-1,
    )

    ao = height_to_ao(height, radius_px=4.5, strength=2.6) * (1.0 - 0.45 * crack)
    rough = np.clip(0.87 - 0.14 * stone_mask + 0.08 * (macro - 0.5) + 0.10 * crack, 0.64, 0.97)
    normal = height_to_normal(height, strength=5.2)
    save_set("T_Spa_AsphaltRunoff", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 3. Molded FIA Concrete Kerb Surface
def build_spa_kerb_concrete(size: int = 2048):
    # Fine poured concrete aggregate, air-bubble pits, subtle longitudinal trowel striations
    _, sand_ed, sand_h, _ = periodic_voronoi_stones(size, 320, seed=1301)
    fine_pit = periodic_fbm(size, [(96, 0.30), (256, 0.35), (512, 0.35)], seed=1302)
    med = periodic_fbm(size, [(12, 0.35), (36, 0.40), (96, 0.25)], seed=1303)
    trowel_raw = periodic_fbm(size, [(16, 0.50), (64, 0.50)], seed=1304)
    # Anisotropic brush along kerb length (X)
    trowel = 0.50 * trowel_raw + 0.25 * np.roll(trowel_raw, 10, axis=1) + 0.25 * np.roll(trowel_raw, -10, axis=1)

    sand_grain = np.clip(sand_ed * 4.2, 0.0, 1.0) * (0.50 + 0.50 * sand_h)
    pits = np.clip((0.18 - fine_pit) * 7.2, 0.0, 1.0)
    height = np.clip(
        0.54
        + 0.18 * (sand_grain - 0.5)
        + 0.16 * (med - 0.5)
        + 0.12 * (trowel - 0.5)
        - 0.36 * pits,
        0.0,
        1.0,
    )
    ao = np.clip(height_to_ao(height, radius_px=3.5, strength=2.6) * (1.0 - 0.26 * pits), 0.16, 1.0)
    rough = np.clip(0.62 + 0.14 * (med - 0.5) + 0.12 * pits + 0.08 * (sand_grain - 0.5), 0.44, 0.92)
    normal = height_to_normal(height, strength=6.6)
    save_set("T_Spa_KerbConcrete", None, normal, ao, rough, height)


# ------------------------------------------------------------------ 4. High-Res Woven Emerald FIA Astroturf
def build_spa_astroturf(size: int = 2048):
    # High-density matted dark-emerald Belgian FIA astroturf (1.0 m tile -> 2048 px/m)
    rng = np.random.default_rng(1401)
    fiber_fine = periodic_fbm(size, [(160, 0.45), (448, 0.55)], seed=1402)
    macro_wear = periodic_fbm(size, [(4, 0.50), (14, 0.50)], seed=1403)

    height = 0.10 + 0.14 * fiber_fine
    albedo = np.empty((size, size, 3), dtype=np.float32)
    albedo[..., 0] = 0.011 + 0.007 * fiber_fine
    albedo[..., 1] = 0.020 + 0.012 * fiber_fine
    albedo[..., 2] = 0.015 + 0.008 * fiber_fine

    n_fibers = 185000
    fx = rng.integers(0, size, size=n_fibers, dtype=np.int32)
    fy = rng.integers(0, size, size=n_fibers, dtype=np.int32)
    ang = rng.uniform(0.0, 2.0 * np.pi, size=n_fibers).astype(np.float32)
    dx = np.cos(ang)
    dy = np.sin(ang)
    flen = rng.uniform(4.5, 11.5, size=n_fibers).astype(np.float32)
    fh_peak = rng.uniform(0.55, 0.98, size=n_fibers).astype(np.float32)

    # Rich Belgian FIA dark-emerald synthetic turf palette (zero neon plastic)
    tone = rng.uniform(0.78, 1.22, size=n_fibers).astype(np.float32)
    fr = (0.016 * tone).astype(np.float32)
    fg = (0.118 * tone).astype(np.float32)
    fb = (0.056 * tone).astype(np.float32)

    steps = 7
    for s in range(steps):
        t = s / float(steps - 1)
        px = np.round(fx + dx * (t * flen)).astype(np.int32) % size
        py = np.round(fy + dy * (t * flen)).astype(np.int32) % size
        h_val = (0.28 + 0.72 * (t ** 0.6)) * fh_peak
        shade = 0.72 + 0.40 * t
        mask = h_val > height[py, px]
        if np.any(mask):
            my, mx = py[mask], px[mask]
            height[my, mx] = h_val[mask]
            albedo[my, mx, 0] = fr[mask] * shade
            albedo[my, mx, 1] = fg[mask] * shade
            albedo[my, mx, 2] = fb[mask] * shade
        if t < 0.6:
            px2 = (px + 1) % size
            h_val2 = h_val * 0.90
            mask2 = h_val2 > height[py, px2]
            if np.any(mask2):
                my2, mx2 = py[mask2], px2[mask2]
                height[my2, mx2] = h_val2[mask2]
                albedo[my2, mx2, 0] = fr[mask2] * shade * 0.90
                albedo[my2, mx2, 1] = fg[mask2] * shade * 0.90
                albedo[my2, mx2, 2] = fb[mask2] * shade * 0.90

    dust_col = np.array([0.072, 0.070, 0.064], dtype=np.float32)
    albedo = albedo * (1.0 - 0.13 * macro_wear[..., None]) + dust_col * (0.13 * macro_wear[..., None])
    ao = height_to_ao(height, radius_px=3.0, strength=2.4)
    rough = np.clip(0.84 - 0.10 * height + 0.06 * (macro_wear - 0.5), 0.70, 0.94)
    normal = height_to_normal(height, strength=5.5)
    save_set("T_Spa_Astroturf", albedo, normal, ao, rough, height)


# ------------------------------------------------------------------ 5. Ardennes Raked Gravel Pebbles
def build_spa_gravel_ardennes(size: int = 2048):
    # Belgian Ardennes river-stone & crushed schist/quartzite pebbles (2.0 m tile -> 1024 px/m)
    d1_a, ed_a, h1_a, h2_a = periodic_voronoi_stones(size, 80, seed=1501, jitter=0.88)
    d1_b, ed_b, h1_b, h2_b = periodic_voronoi_stones(size, 126, seed=1502, jitter=0.88)
    d1_c, ed_c, h1_c, h2_c = periodic_voronoi_stones(size, 208, seed=1503, jitter=0.86)
    sand_grit = periodic_fbm(size, [(48, 0.35), (160, 0.40), (440, 0.25)], seed=1504)
    macro = periodic_fbm(size, [(3, 0.45), (9, 0.35), (24, 0.20)], seed=1505)

    peb_a = np.clip(ed_a * 3.1, 0.0, 1.0) ** 0.46 * (0.55 + 0.45 * h1_a) * np.clip(1.0 - d1_a * 0.54, 0.0, 1.0)
    peb_b = np.clip(ed_b * 3.2, 0.0, 1.0) ** 0.48 * (0.52 + 0.48 * h1_b) * np.clip(1.0 - d1_b * 0.50, 0.0, 1.0)
    peb_c = np.clip(ed_c * 3.4, 0.0, 1.0) ** 0.50 * (0.48 + 0.52 * h1_c)

    h_ab = np.maximum(peb_a, peb_b * 0.94)
    col_ab = np.where(peb_a >= peb_b * 0.94, h2_a, h2_b)
    h_abc = np.maximum(h_ab, peb_c * 0.80)
    col_pick = np.where(h_ab >= peb_c * 0.80, col_ab, h2_c)

    height = np.clip(0.10 + 0.80 * h_abc + 0.10 * sand_grit, 0.0, 1.0)

    # Distinct Belgian Ardennes mineral gravel palette: blue-grey schist, slate pebble,
    # cool river stone, muted brown quartzite & pale quartz chips (NOT Silverstone pale buff!)
    palette = np.array(
        [
            [0.132, 0.134, 0.136],  # cool Ardennes slate grey
            [0.158, 0.152, 0.140],  # river quartzite grey-buff
            [0.104, 0.108, 0.114],  # dark blue-grey schist
            [0.174, 0.155, 0.128],  # warm Ardennes brown stone
            [0.088, 0.088, 0.090],  # dark wet river basalt
            [0.212, 0.205, 0.192],  # pale quartz fleck
        ],
        dtype=np.float32,
    )
    idx_f = col_pick * (len(palette) - 1)
    idx0 = np.clip(np.floor(idx_f).astype(np.int32), 0, len(palette) - 2)
    frac = (idx_f - idx0)[..., None]
    stone_col = palette[idx0] * (1.0 - frac) + palette[idx0 + 1] * frac

    sand_col = np.array([0.090, 0.088, 0.082], dtype=np.float32)
    peb_mask = np.clip((h_abc - 0.12) * 3.8, 0.0, 1.0)[..., None]
    base = sand_col * (1.0 - peb_mask) + stone_col * peb_mask
    base *= (0.88 + 0.24 * macro)[..., None]
    base *= (0.90 + 0.20 * sand_grit)[..., None]

    ao = height_to_ao(height, radius_px=6.0, strength=3.6)
    base *= (0.56 + 0.44 * ao)[..., None]
    quartz = (col_pick > 0.86).astype(np.float32)
    rough = np.clip(0.91 - 0.18 * quartz + 0.08 * (sand_grit - 0.5) - 0.06 * peb_mask[..., 0], 0.66, 0.98)
    normal = height_to_normal(height, strength=7.8)
    save_set("T_Spa_GravelArdennes", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 6. Damp Ardennes Forest Turf (Wave 1 Multi-Scale)
def build_spa_grass_ardennes(size: int = 2048):
    # Wave 1 3-octave damp Belgian Ardennes moss-olive grass + humus + pine-needle litter
    # surviving Mip 0..4 (eliminates billiard-felt emerald washout).
    rng = np.random.default_rng(1601)
    macro_fbm = periodic_fbm(size, [(3, 0.42), (7, 0.34), (16, 0.24)], seed=1602)
    moss_zone = periodic_fbm(size, [(2, 0.45), (6, 0.35), (14, 0.20)], seed=1609)
    clump = periodic_fbm(size, [(14, 0.40), (42, 0.35), (112, 0.25)], seed=1603)
    soil_h = periodic_fbm(size, [(32, 0.40), (128, 0.35), (384, 0.25)], seed=1604)

    # Octave 1: Macro Ardennes tussocks & damp humus hollows (survives Mip 2..4)
    d1_t1, _, h1_t1, _ = periodic_voronoi_stones(size, 8, seed=1605, jitter=0.88)
    d1_t2, _, h1_t2, _ = periodic_voronoi_stones(size, 15, seed=1606, jitter=0.88)
    tussock_a = np.clip(1.0 - d1_t1 * 1.15, 0.0, 1.0) ** 1.25 * (0.58 + 0.42 * h1_t1)
    tussock_b = np.clip(1.0 - d1_t2 * 1.10, 0.0, 1.0) ** 1.20 * (0.55 + 0.45 * h1_t2)
    macro_h = periodic_blur(0.56 * (0.58 * tussock_a + 0.42 * tussock_b) + 0.44 * macro_fbm, sigma_px=13.0)
    mn, mx = float(macro_h.min()), float(macro_h.max())
    macro_h = (macro_h - mn) / max(mx - mn, 1e-5)

    # Damp dark Ardennes humus & moss root bed
    height = np.clip(0.30 * macro_h + 0.14 * soil_h, 0.0, 0.55)
    albedo = np.empty((size, size, 3), dtype=np.float32)
    albedo[..., 0] = 0.028 + 0.018 * soil_h
    albedo[..., 1] = 0.036 + 0.018 * soil_h
    albedo[..., 2] = 0.015 + 0.008 * soil_h

    # Octave 2: 38,000 wider (3-4 px) damp Ardennes moss-olive tufts + fallen pine-needle clusters
    n_mid = 38000
    mx0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    my0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    m_ang = clump[my0, mx0] * (2.0 * np.pi) + rng.normal(0.0, 0.70, size=n_mid).astype(np.float32)
    mdx = np.cos(m_ang)
    mdy = np.sin(m_ang)
    mcx = -mdy * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mcy = mdx * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mlen = rng.uniform(14.0, 32.0, size=n_mid).astype(np.float32)
    m_tuss = macro_h[my0, mx0]
    m_moss = moss_zone[my0, mx0]

    m_roll = rng.random(n_mid, dtype=np.float32)
    m_needle = m_roll > 0.85
    m_olive = (m_roll > 0.42) & (~m_needle)
    # Damp Ardennes olive/moss/humus/pine-needle linear palette (natural, non-neon)
    mr = np.where(m_needle, 0.088, np.where(m_olive, 0.056, 0.036)).astype(np.float32)
    mg = np.where(m_needle, 0.064, np.where(m_olive, 0.082, 0.062)).astype(np.float32)
    mb = np.where(m_needle, 0.030, np.where(m_olive, 0.028, 0.022)).astype(np.float32)
    m_jit = rng.uniform(0.76, 1.26, size=n_mid).astype(np.float32) * (0.74 + 0.50 * m_tuss)
    # Subtle warm moss shift in damp pockets
    mr *= m_jit * (0.94 + 0.14 * m_moss)
    mg *= m_jit * (0.95 + 0.12 * m_moss)
    mb *= m_jit
    mh_peak = (0.38 + 0.44 * m_tuss) * rng.uniform(0.82, 1.14, size=n_mid).astype(np.float32)

    m_px_perp_x = np.round(-mdy).astype(np.int32)
    m_px_perp_y = np.round(mdx).astype(np.int32)
    for s in range(13):
        t = s / 12.0
        px = np.round(mx0 + (mdx * t + mcx * t * t) * mlen).astype(np.int32) % size
        py = np.round(my0 + (mdy * t + mcy * t * t) * mlen).astype(np.int32) % size
        h_val = (0.20 + 0.80 * (t ** 0.62)) * mh_peak
        shade = 0.44 + 0.68 * (t ** 0.72)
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

    # Octave 3: 140,000 crisp fine Ardennes blades + fallen conifer needles
    n_blades = 140000
    bx = rng.integers(0, size, size=n_blades, dtype=np.int32)
    by = rng.integers(0, size, size=n_blades, dtype=np.int32)
    base_ang = clump[by, bx] * (2.0 * np.pi) + rng.normal(0.0, 0.92, size=n_blades).astype(np.float32)
    dx = np.cos(base_ang)
    dy = np.sin(base_ang)
    cx = -dy * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    cy = dx * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    length = rng.uniform(7.5, 19.5, size=n_blades).astype(np.float32)
    b_tuss = macro_h[by, bx]

    roll = rng.random(n_blades, dtype=np.float32)
    is_needle = roll > 0.86
    is_moss = (roll > 0.44) & (~is_needle)
    br = np.where(is_needle, 0.094, np.where(is_moss, 0.060, 0.038)).astype(np.float32)
    bg = np.where(is_needle, 0.068, np.where(is_moss, 0.088, 0.066)).astype(np.float32)
    bb = np.where(is_needle, 0.032, np.where(is_moss, 0.030, 0.024)).astype(np.float32)
    jitter_l = rng.uniform(0.78, 1.26, size=n_blades).astype(np.float32) * (0.76 + 0.46 * b_tuss)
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
        shade = 0.42 + 0.72 * (t ** 0.70)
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

    # Mip-surviving macro tussock/humus contrast (+/-25%)
    albedo *= (0.75 + 0.50 * macro_h)[..., None]
    ao_micro = height_to_ao(height, radius_px=4.0, strength=2.6)
    ao_macro = height_to_ao(macro_h, radius_px=26.0, strength=2.4)
    ao = np.clip(ao_micro * (0.62 + 0.38 * ao_macro) * (0.70 + 0.30 * macro_h), 0.36, 1.0)
    albedo *= (0.74 + 0.26 * ao_macro)[..., None]

    # Matte damp Ardennes fibrous roughness (0.84..0.96, zero plastic sheen)
    rough = np.clip(0.95 - 0.09 * height + 0.04 * (1.0 - macro_h) - 0.02 * moss_zone, 0.84, 0.96)

    # Multi-scale composite height & normal surviving Mip 2..5
    height_out = np.clip(0.42 * macro_h + 0.58 * height, 0.0, 1.0)
    n_micro = (height_to_normal(height, strength=5.0).astype(np.float32) / 255.0) * 2.0 - 1.0
    n_macro = (height_to_normal(macro_h, strength=19.0).astype(np.float32) / 255.0) * 2.0 - 1.0
    nx = n_micro[..., 0] * 0.72 + n_macro[..., 0] * 0.70
    ny = n_micro[..., 1] * 0.72 + n_macro[..., 1] * 0.70
    nz = np.ones_like(nx, dtype=np.float32)
    inv_l = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    normal = np.clip((np.stack([nx * inv_l, ny * inv_l, nz * inv_l], axis=-1) * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)

    save_set("T_Spa_GrassArdennes", albedo, normal, ao, rough, height_out)


# ------------------------------------------------------------------ 7. Damp Ardennes Forest Verge Soil / Mud
def build_spa_soil_ardennes(size: int = 2048):
    # Rich dark damp Belgian Ardennes woodland mud/loam + fine grey slate grit (2.0 m tile)
    _, ed_grit, h1_g, h2_g = periodic_voronoi_stones(size, 248, seed=1701, jitter=0.90)
    clod = periodic_fbm(size, [(12, 0.32), (40, 0.35), (128, 0.33)], seed=1702)
    fine = periodic_fbm(size, [(192, 0.45), (512, 0.55)], seed=1703)
    macro = periodic_fbm(size, [(3, 0.50), (10, 0.50)], seed=1704)

    grit_present = (h1_g > 0.82).astype(np.float32)
    grit_h = np.clip(ed_grit * 3.8, 0.0, 1.0) ** 0.55 * grit_present
    height = np.clip(0.16 + 0.46 * clod + 0.22 * fine + 0.24 * grit_h, 0.0, 1.0)

    damp_mud = np.array([0.032, 0.027, 0.020], dtype=np.float32)
    forest_loam = np.array([0.068, 0.056, 0.040], dtype=np.float32)
    slate_grit = np.array([0.108, 0.106, 0.102], dtype=np.float32)

    mix_s = np.clip(0.24 + 0.56 * clod + 0.28 * (macro - 0.5), 0.0, 1.0)[..., None]
    base = damp_mud * (1.0 - mix_s) + forest_loam * mix_s
    g_mask = np.clip(grit_h * 1.9, 0.0, 1.0)[..., None]
    base = base * (1.0 - g_mask) + slate_grit * (0.76 + 0.38 * h2_g[..., None]) * g_mask
    base *= (0.82 + 0.36 * fine)[..., None]

    ao = height_to_ao(height, radius_px=5.0, strength=2.8)
    base *= (0.70 + 0.30 * ao)[..., None]
    # Slightly damper dark mud sheen in hollows
    damp_factor = np.clip((0.42 - clod) * 2.0, 0.0, 1.0)
    rough = np.clip(0.92 - 0.16 * damp_factor - 0.06 * grit_h + 0.06 * (fine - 0.5), 0.68, 0.98)
    normal = height_to_normal(height, strength=6.6)
    save_set("T_Spa_SoilArdennes", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 8. Ardennes Stratified Slate / Shale Embankment Rock
def build_spa_slate_rock(size: int = 2048):
    # Stratified dark Belgian Ardennes schist/slate for steep Eau Rouge & hillside cuts
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size
    warp = periodic_fbm(size, [(4, 0.50), (12, 0.35), (32, 0.15)], seed=1801)
    _, fracture, h1, h2 = periodic_voronoi_stones(size, 42, seed=1802, jitter=0.90)
    fine = periodic_fbm(size, [(64, 0.35), (192, 0.35), (512, 0.30)], seed=1803)

    strata = 0.5 + 0.5 * np.sin(2.0 * np.pi * (y_u * 14.0 + x_u * 2.0 + warp * 1.6))
    ledge = np.clip(fracture * 3.4, 0.0, 1.0) ** 0.55 * (0.60 + 0.40 * h1)
    height = np.clip(0.18 + 0.42 * ledge + 0.24 * strata + 0.16 * fine, 0.0, 1.0)

    slate_dark = np.array([0.056, 0.060, 0.064], dtype=np.float32)
    slate_iron = np.array([0.118, 0.102, 0.084], dtype=np.float32)
    moss_col = np.array([0.032, 0.062, 0.022], dtype=np.float32)

    iron_mix = np.clip(0.20 + 0.65 * h2 + 0.25 * (warp - 0.5), 0.0, 1.0)[..., None]
    base = slate_dark * (1.0 - iron_mix) + slate_iron * iron_mix
    moss_mask = np.clip((warp - 0.56) * 3.2 * (1.0 - ledge * 0.5), 0.0, 0.72)[..., None]
    base = base * (1.0 - moss_mask) + moss_col * moss_mask
    base *= (0.76 + 0.44 * fine)[..., None]

    ao = height_to_ao(height, radius_px=6.0, strength=3.4)
    base *= (0.62 + 0.38 * ao)[..., None]
    rough = np.clip(0.86 - 0.12 * strata + 0.08 * (fine - 0.5), 0.66, 0.96)
    normal = height_to_normal(height, strength=7.4)
    save_set("T_Spa_SlateRock", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 9-11. Spa Biplanar Nanite Detail Maps (1K)
def build_spa_armco(size: int = 1024):
    # Galvanized W-beam corrugated Armco barrier steel
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    _, _, h1, _ = periodic_voronoi_stones(size, 64, seed=1901, jitter=0.90)
    streak = periodic_fbm(size, [(8, 0.40), (32, 0.35), (128, 0.25)], seed=1902)
    fine = periodic_fbm(size, [(128, 0.50), (320, 0.50)], seed=1903)
    brush = 0.5 * streak + 0.25 * np.roll(streak, 12, axis=1) + 0.25 * np.roll(streak, -12, axis=1)
    # Corrugated triple-wave W-beam rails vertically
    corrugation = 0.5 + 0.5 * np.sin(2.0 * np.pi * y_u * 4.0)
    height = np.clip(0.36 + 0.34 * corrugation + 0.12 * (h1 - 0.5) + 0.12 * (brush - 0.5) + 0.08 * (fine - 0.5), 0.0, 1.0)
    ao = height_to_ao(height, radius_px=8.0, strength=1.8)
    rough = np.clip(0.40 + 0.18 * (h1 - 0.5) + 0.12 * (brush - 0.5), 0.24, 0.66)
    normal = height_to_normal(height, strength=4.2)
    save_set("T_Spa_Armco", None, normal, ao, rough, height)


def build_spa_rubber_tyre(size: int = 1024):
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size
    grain = periodic_fbm(size, [(64, 0.45), (192, 0.55)], seed=1951)
    stack_gap = np.clip(1.0 - np.abs(((y_u * 6.0 + 0.5) % 1.0) - 0.5) / 0.085, 0.0, 1.0)
    tread = 0.5 + 0.5 * np.sin(2.0 * np.pi * (x_u * 18.0 + y_u * 6.0))
    height = np.clip(0.55 + 0.16 * tread * (1.0 - stack_gap) - 0.42 * stack_gap + 0.12 * (grain - 0.5), 0.0, 1.0)
    ao = height_to_ao(height, radius_px=5.0, strength=2.8)
    rough = np.clip(0.90 + 0.06 * (grain - 0.5) + 0.05 * stack_gap, 0.78, 0.98)
    normal = height_to_normal(height, strength=6.2)
    save_set("T_Spa_RubberTyre", None, normal, ao, rough, height)


def build_spa_concrete(size: int = 1024):
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size
    _, sand_ed, sand_h, _ = periodic_voronoi_stones(size, 180, seed=1981)
    fine_pit = periodic_fbm(size, [(64, 0.35), (192, 0.35), (384, 0.30)], seed=1982)
    med = periodic_fbm(size, [(8, 0.40), (24, 0.35), (64, 0.25)], seed=1983)
    sx = np.abs(((x_u * 2.0 + 0.5) % 1.0) - 0.5)
    sy = np.abs(((y_u * 2.0 + 0.5) % 1.0) - 0.5)
    seam = np.maximum(np.clip(1.0 - sx / 0.006, 0.0, 1.0), np.clip(1.0 - sy / 0.006, 0.0, 1.0))
    tx = ((x_u * 4.0 + 0.5) % 1.0) - 0.5
    ty = ((y_u * 4.0 + 0.5) % 1.0) - 0.5
    tie = np.clip(1.0 - np.sqrt(tx * tx + ty * ty) / 0.032, 0.0, 1.0)
    sand_grain = np.clip(sand_ed * 4.0, 0.0, 1.0) * (0.5 + 0.5 * sand_h)
    pits = np.clip((0.20 - fine_pit) * 6.5, 0.0, 1.0)
    height = np.clip(
        0.54 + 0.16 * (med - 0.5) + 0.20 * (sand_grain - 0.5) + 0.16 * (fine_pit - 0.5)
        - 0.34 * seam - 0.40 * tie - 0.26 * pits,
        0.0,
        1.0,
    )
    ao = np.clip(height_to_ao(height, radius_px=4.0, strength=2.6) * (1.0 - 0.38 * seam - 0.46 * tie), 0.16, 1.0)
    rough = np.clip(0.84 + 0.10 * (med - 0.5) + 0.10 * seam, 0.68, 0.97)
    normal = height_to_normal(height, strength=6.8)
    save_set("T_Spa_Concrete", None, normal, ao, rough, height)


def main() -> None:
    t0 = time.perf_counter()
    print("Generating Spa-Francorchamps P0 seamless 2K/1K PBR texture sets ->", OUT_DIR, flush=True)
    build_spa_asphalt(2048)
    build_spa_asphalt_runoff(2048)
    build_spa_kerb_concrete(2048)
    build_spa_astroturf(2048)
    build_spa_gravel_ardennes(2048)
    build_spa_grass_ardennes(2048)
    build_spa_soil_ardennes(2048)
    build_spa_slate_rock(2048)
    build_spa_armco(1024)
    build_spa_rubber_tyre(1024)
    build_spa_concrete(1024)
    print(f"Done in {time.perf_counter() - t0:.1f}s.", flush=True)


if __name__ == "__main__":
    main()
