"""Generate reproducible, seamless 2K (2048x2048) PBR ground & surface texture sets
for UnrealTour Silverstone (Milestone P0.1: replacing the shared 64x64 engine noise).

Usage:
    mise exec -- python Tools/Track/BuildTrackPBRTextures.py

Outputs staged PNGs into Saved/TrackPBR/:
  - T_PBR_AsphaltRace_{Base,Normal,ORM}.png        (2048x2048, 1.5 m tile -> 1365 px/m)
  - T_PBR_AsphaltRunoff_{Base,Normal,ORM}.png      (2048x2048, 2.0 m tile -> 1024 px/m)
  - T_PBR_GravelSilverstone_{Base,Normal,ORM}.png  (2048x2048, 2.0 m tile -> 1024 px/m)
  - T_PBR_GrassParkland_{Base,Normal,ORM}.png      (2048x2048, 2.5 m tile ->  819 px/m)
  - T_PBR_SoilVerge_{Base,Normal,ORM}.png          (2048x2048, 2.0 m tile -> 1024 px/m)
  - T_PBR_Astroturf_{Base,Normal,ORM}.png          (2048x2048, 1.0 m tile -> 2048 px/m)
  - T_PBR_ConcreteFormwork_{Base,Normal,ORM}.png   (2048x2048, 3.0 m tile ->  683 px/m)
  - T_PBR_RubberTread_{Normal,ORM}.png             (1024x1024, M_Venue Style 2 detail)
  - T_PBR_GalvanizedSteel_{Normal,ORM}.png         (1024x1024, M_Venue Style 1 detail)

ORM channel packing:
  R = Ambient Occlusion [0..1]
  G = Roughness         [0..1]
  B = Height            [0..1]
"""

from pathlib import Path
import time
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Saved" / "TrackPBR"


# ------------------------------------------------------------------ utilities
def periodic_fbm(size: int, base_freqs: list[tuple[int, float]], seed: int) -> np.ndarray:
    """Exact seamless periodic multi-octave value noise via FFT-filtered grids."""
    rng = np.random.default_rng(seed)
    acc = np.zeros((size, size), dtype=np.float32)
    w_sum = 0.0
    for freq, amp in base_freqs:
        grid = rng.random((freq, freq), dtype=np.float32)
        # Bicubic-smooth periodic upsample via FFT zero-padding (100% seamless, ultra-fast)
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
    """Compute seamless DirectX-convention tangent-space normal map (uint8 RGB).
    UE5 expects +X right, -Y up (green channel inverted relative to OpenGL).
    """
    # Periodic Scharr 3x3 derivative for crisp, isotropic gradients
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
    return np.clip(1.0 - cavity, 0.15, 1.0)


def linear_to_srgb_u8(lin: np.ndarray) -> np.ndarray:
    lin = np.clip(lin, 0.0, 1.0)
    srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * np.power(lin, 1.0 / 2.4) - 0.055)
    return np.clip(srgb * 255.0 + 0.5, 0, 255).astype(np.uint8)


def save_set(name: str, base_lin: np.ndarray | None, normal_u8: np.ndarray,
             ao: np.ndarray, rough: np.ndarray, height: np.ndarray,
             orm_alpha: np.ndarray | None = None) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if base_lin is not None:
        Image.fromarray(linear_to_srgb_u8(base_lin), mode="RGB").save(
            OUT_DIR / f"{name}_Base.png", compress_level=4
        )
    Image.fromarray(normal_u8, mode="RGB").save(
        OUT_DIR / f"{name}_Normal.png", compress_level=4
    )
    channels = [
        np.clip(ao * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(rough * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(height * 255.0 + 0.5, 0, 255).astype(np.uint8),
    ]
    if orm_alpha is not None:
        channels.append(np.clip(orm_alpha * 255.0 + 0.5, 0, 255).astype(np.uint8))
        orm = np.stack(channels, axis=-1)
        Image.fromarray(orm, mode="RGBA").save(
            OUT_DIR / f"{name}_ORM.png", compress_level=4
        )
    else:
        orm = np.stack(channels, axis=-1)
        Image.fromarray(orm, mode="RGB").save(
            OUT_DIR / f"{name}_ORM.png", compress_level=4
        )
    print(f"  saved {name} ({normal_u8.shape[1]}x{normal_u8.shape[0]})", flush=True)


def periodic_voronoi_stones(size: int, cells: int, seed: int, jitter: float = 0.84):
    """Exact seamless periodic cellular Voronoi returning (d1, d2_minus_d1, cell_hash1, cell_hash2).
    Vectorized across the full 2K image in ~1.2 seconds.
    """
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
            # Gather 2D cell offsets via outer indexing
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


# ------------------------------------------------------------------ 1. Racing Asphalt
def build_asphalt_race(size: int = 2048):
    # Multi-scale crushed granite/basalt aggregate packed in bitumen binder (1.5 m tile -> 1365 px/m)
    _, edge_coarse, h1_c, h2_c = periodic_voronoi_stones(size, 192, seed=101)
    _, edge_med, h1_m, h2_m = periodic_voronoi_stones(size, 320, seed=102)
    fine_grit = periodic_fbm(size, [(96, 0.35), (256, 0.40), (512, 0.25)], seed=103)
    macro = periodic_fbm(size, [(4, 0.45), (12, 0.35), (32, 0.20)], seed=104)

    # Individual faceted stone crowns separated by recessed bitumen binder
    stone_c = np.clip(edge_coarse * 4.2, 0.0, 1.0) ** 0.55 * (0.68 + 0.32 * h1_c)
    stone_m = np.clip(edge_med * 4.5, 0.0, 1.0) ** 0.55 * (0.62 + 0.38 * h1_m)
    stone_h = np.maximum(stone_c, stone_m * 0.90)
    height = np.clip(0.18 + 0.66 * stone_h + 0.16 * fine_grit, 0.0, 1.0)

    # Neutral dark charcoal-basalt mineral palette (scaled near 1.0 neutral so M_Circuit tints cleanly,
    # or self-calibrated linear around ~0.048..0.068 when used directly)
    # Here we author true physical linear albedo (~0.044..0.065) with real mineral flecks!
    mineral_pick = np.where(stone_c >= stone_m * 0.90, h2_c, h2_m)
    stone_lum = 0.036 + 0.030 * mineral_pick + 0.018 * (mineral_pick > 0.88).astype(np.float32)
    binder_lum = 0.022 + 0.012 * fine_grit
    stone_mask = np.clip((stone_h - 0.22) * 3.2, 0.0, 1.0)

    base_l = binder_lum * (1.0 - stone_mask) + stone_lum * stone_mask
    base_l *= 0.90 + 0.20 * macro
    # Subtle warm quartz vs cool basalt mineral hue variation
    warm = (mineral_pick - 0.5) * 0.08
    base = np.stack([
        base_l * (1.0 + warm * 0.9),
        base_l * (1.0 + warm * 0.2),
        base_l * (1.0 - warm * 0.7),
    ], axis=-1)

    ao = height_to_ao(height, radius_px=3.5, strength=2.2)
    rough = np.clip(0.84 - 0.20 * stone_mask + 0.10 * (fine_grit - 0.5) + 0.08 * (macro - 0.5), 0.52, 0.94)
    normal = height_to_normal(height, strength=4.2)
    save_set("T_PBR_AsphaltRace", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 2. Runoff Coarse Asphalt
def build_asphalt_runoff(size: int = 2048):
    # Weathered coarser open-graded runoff tarmac (2.0 m tile -> 1024 px/m) with hairline cracks
    _, edge_c, h1_c, h2_c = periodic_voronoi_stones(size, 144, seed=201)
    _, edge_m, h1_m, h2_m = periodic_voronoi_stones(size, 256, seed=202)
    _, crack_edge, _, _ = periodic_voronoi_stones(size, 7, seed=203, jitter=0.92)
    fine_grit = periodic_fbm(size, [(64, 0.35), (192, 0.40), (512, 0.25)], seed=204)
    macro = periodic_fbm(size, [(3, 0.40), (8, 0.35), (24, 0.25)], seed=205)

    # Organic weathered hairline cracks along distorted Voronoi cell boundaries
    crack_warp = (macro - 0.5) * 0.045
    crack_mask = np.clip(1.0 - np.abs(crack_edge + crack_warp) / 0.012, 0.0, 1.0)
    crack_gate = np.clip((macro - 0.56) * 4.5, 0.0, 1.0)
    crack = crack_mask * crack_gate

    stone_c = np.clip(edge_c * 3.8, 0.0, 1.0) ** 0.55 * (0.65 + 0.35 * h1_c)
    stone_m = np.clip(edge_m * 4.2, 0.0, 1.0) ** 0.55 * (0.60 + 0.40 * h1_m)
    stone_h = np.maximum(stone_c, stone_m * 0.88)
    height = np.clip(0.22 + 0.62 * stone_h + 0.16 * fine_grit - 0.32 * crack, 0.0, 1.0)

    # Slightly lighter oxidized runoff asphalt (realistic Silverstone runoff ~0.068..0.105 linear)
    mineral_pick = np.where(stone_c >= stone_m * 0.88, h2_c, h2_m)
    stone_mask = np.clip((stone_h - 0.20) * 3.0, 0.0, 1.0)
    stone_lum = 0.064 + 0.044 * mineral_pick + 0.022 * (mineral_pick > 0.86).astype(np.float32)
    binder_lum = 0.044 + 0.018 * fine_grit
    base_l = (binder_lum * (1.0 - stone_mask) + stone_lum * stone_mask) * (0.86 + 0.28 * macro)
    base_l *= (1.0 - 0.55 * crack)
    warm = (mineral_pick - 0.48) * 0.10
    base = np.stack([
        base_l * (1.0 + warm * 0.9),
        base_l * (1.0 + warm * 0.2),
        base_l * (1.0 - warm * 0.6),
    ], axis=-1)

    ao = height_to_ao(height, radius_px=4.5, strength=2.6) * (1.0 - 0.45 * crack)
    rough = np.clip(0.88 - 0.14 * stone_mask + 0.08 * (macro - 0.5) + 0.10 * crack, 0.66, 0.97)
    normal = height_to_normal(height, strength=5.0)
    save_set("T_PBR_AsphaltRunoff", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 3. Silverstone Raked Pea-Gravel
def build_gravel_silverstone(size: int = 2048):
    # Authentic Silverstone pea-gravel (2.0 m tile -> 1024 px/m):
    # Three overlapping layers of rounded angular pebbles (10..36 mm) with deep cavities.
    d1_a, ed_a, h1_a, h2_a = periodic_voronoi_stones(size, 76, seed=301, jitter=0.88)
    d1_b, ed_b, h1_b, h2_b = periodic_voronoi_stones(size, 118, seed=302, jitter=0.88)
    d1_c, ed_c, h1_c, h2_c = periodic_voronoi_stones(size, 196, seed=303, jitter=0.86)
    sand_grit = periodic_fbm(size, [(48, 0.35), (160, 0.40), (440, 0.25)], seed=304)
    macro = periodic_fbm(size, [(3, 0.45), (9, 0.35), (24, 0.20)], seed=305)

    # Rounded dome pebble profiles (0 at edges, domed crown in center)
    peb_a = np.clip(ed_a * 3.1, 0.0, 1.0) ** 0.48 * (0.55 + 0.45 * h1_a) * np.clip(1.0 - d1_a * 0.55, 0.0, 1.0)
    peb_b = np.clip(ed_b * 3.2, 0.0, 1.0) ** 0.48 * (0.52 + 0.48 * h1_b) * np.clip(1.0 - d1_b * 0.50, 0.0, 1.0)
    peb_c = np.clip(ed_c * 3.4, 0.0, 1.0) ** 0.50 * (0.48 + 0.52 * h1_c)

    # Composite layers by z-max so upper pebbles genuinely occlude lower pebbles
    h_ab = np.maximum(peb_a, peb_b * 0.94)
    win_a = peb_a >= peb_b * 0.94
    col_ab = np.where(win_a, h2_a, h2_b)

    h_abc = np.maximum(h_ab, peb_c * 0.80)
    win_ab = h_ab >= peb_c * 0.80
    col_pick = np.where(win_ab, col_ab, h2_c)

    # Subtle micro pebble surface grain
    height = np.clip(0.10 + 0.80 * h_abc + 0.10 * sand_grit, 0.0, 1.0)

    # Northamptonshire pea-gravel mineral palette (calibrated to 2ce4a55 neutral daylight:
    # buff limestone, warm grey flint, muted ochre, dark river stone; avoids glowing beige!)
    palette = np.array([
        [0.185, 0.165, 0.135],  # warm limestone buff
        [0.145, 0.138, 0.128],  # cool flint grey
        [0.215, 0.185, 0.142],  # pale sunlit pebble
        [0.165, 0.138, 0.106],  # warm ochre stone
        [0.112, 0.105, 0.095],  # dark river gravel
        [0.235, 0.212, 0.175],  # quartz-flecked buff
    ], dtype=np.float32)
    idx_f = col_pick * (len(palette) - 1)
    idx0 = np.clip(np.floor(idx_f).astype(np.int32), 0, len(palette) - 2)
    frac = (idx_f - idx0)[..., None]
    stone_col = palette[idx0] * (1.0 - frac) + palette[idx0 + 1] * frac

    sand_col = np.array([0.115, 0.104, 0.086], dtype=np.float32)
    peb_mask = np.clip((h_abc - 0.12) * 3.8, 0.0, 1.0)[..., None]
    base = sand_col * (1.0 - peb_mask) + stone_col * peb_mask
    base *= (0.88 + 0.24 * macro)[..., None]
    base *= (0.90 + 0.20 * sand_grit)[..., None]

    ao = height_to_ao(height, radius_px=6.0, strength=3.4)
    # Deep cavity darkening into albedo too so pebbles pop sharply at oblique driving angles
    base *= (0.58 + 0.42 * ao)[..., None]
    # Matte mineral pebbles with occasional flinty quartz sheen
    flint = (col_pick > 0.85).astype(np.float32)
    rough = np.clip(0.92 - 0.18 * flint + 0.08 * (sand_grit - 0.5) - 0.06 * peb_mask[..., 0], 0.68, 0.98)
    normal = height_to_normal(height, strength=7.5)
    save_set("T_PBR_GravelSilverstone", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 4a. British Short Parkland Grass (Wave 1 Multi-Scale)
def build_grass_parkland(size: int = 2048):
    # Wave 1 3-octave Northamptonshire ryegrass/fescue turf surviving Mip 0..4:
    #   Octave 1 (Macro 25-70 cm): cellular tussock mounds + recessed thatch/root cavities (+/-24% luma contrast)
    #   Octave 2 (Mid 4-15 cm): wide directional multi-blade fanned sprays + clover/dry-straw flecks
    #   Octave 3 (Micro 1-2 px): crisp individual curved blade tips for <12 m close-ups
    #   ORM.A: organic gravel-bleed & thatch-pocket mask channel for L32/L55 verge transitions.
    rng = np.random.default_rng(401)
    macro_fbm = periodic_fbm(size, [(3, 0.42), (7, 0.34), (16, 0.24)], seed=402)
    dry_zone = periodic_fbm(size, [(2, 0.45), (5, 0.35), (12, 0.20)], seed=409)
    clump = periodic_fbm(size, [(14, 0.40), (42, 0.35), (112, 0.25)], seed=403)
    soil_h = periodic_fbm(size, [(32, 0.40), (128, 0.35), (384, 0.25)], seed=404)

    # Octave 1: Macro tussock domes (cells=9 & 16 -> ~22-40 cm clumps on 3.5 m tile) that survive Mip 2..4
    d1_t1, ed_t1, h1_t1, _ = periodic_voronoi_stones(size, 9, seed=405, jitter=0.88)
    d1_t2, ed_t2, h1_t2, _ = periodic_voronoi_stones(size, 17, seed=406, jitter=0.88)
    tussock_a = np.clip(1.0 - d1_t1 * 1.15, 0.0, 1.0) ** 1.25 * (0.60 + 0.40 * h1_t1)
    tussock_b = np.clip(1.0 - d1_t2 * 1.10, 0.0, 1.0) ** 1.20 * (0.55 + 0.45 * h1_t2)
    tussock_raw = 0.58 * tussock_a + 0.42 * tussock_b
    macro_h = periodic_blur(0.55 * tussock_raw + 0.45 * macro_fbm, sigma_px=12.0)
    mn, mx = float(macro_h.min()), float(macro_h.max())
    macro_h = (macro_h - mn) / max(mx - mn, 1e-5)

    # Dark earthy thatch & root cavity bed (exposed between macro tussocks)
    thatch_bed = np.clip(0.32 * macro_h + 0.14 * soil_h, 0.0, 0.55)
    height = thatch_bed.copy()
    albedo = np.empty((size, size, 3), dtype=np.float32)
    bed_warm = np.clip((dry_zone - 0.35) * 1.4, 0.0, 1.0)
    albedo[..., 0] = (0.036 + 0.026 * soil_h) * (1.0 + 0.38 * bed_warm)
    albedo[..., 1] = (0.040 + 0.022 * soil_h) * (1.0 + 0.20 * bed_warm)
    albedo[..., 2] = (0.018 + 0.010 * soil_h) * (1.0 + 0.12 * bed_warm)

    # Octave 2: 36,000 wider (3-4 px) multi-blade fanned sprays + dry-thatch/clover tufts (survives Mip 1..3)
    n_mid = 36000
    mx0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    my0 = rng.integers(0, size, size=n_mid, dtype=np.int32)
    m_ang = clump[my0, mx0] * (2.0 * np.pi) + rng.normal(0.0, 0.65, size=n_mid).astype(np.float32)
    mdx = np.cos(m_ang)
    mdy = np.sin(m_ang)
    mcx = -mdy * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mcy = mdx * rng.uniform(-0.28, 0.28, size=n_mid).astype(np.float32)
    mlen = rng.uniform(14.0, 32.0, size=n_mid).astype(np.float32)
    m_tuss = macro_h[my0, mx0]
    m_dry = dry_zone[my0, mx0]

    m_roll = rng.random(n_mid, dtype=np.float32)
    m_straw = m_roll > (0.84 - 0.18 * m_dry)
    m_olive = (m_roll > 0.42) & (~m_straw)
    # Natural desaturated Northamptonshire ryegrass linear palette (zero neon/astro-turf)
    mr = np.where(m_straw, 0.132, np.where(m_olive, 0.072, 0.048)).astype(np.float32)
    mg = np.where(m_straw, 0.114, np.where(m_olive, 0.096, 0.074)).astype(np.float32)
    mb = np.where(m_straw, 0.052, np.where(m_olive, 0.034, 0.026)).astype(np.float32)
    m_jit = rng.uniform(0.78, 1.24, size=n_mid).astype(np.float32) * (0.76 + 0.48 * m_tuss)
    mr *= m_jit; mg *= m_jit; mb *= m_jit
    mh_peak = (0.38 + 0.44 * m_tuss) * rng.uniform(0.82, 1.14, size=n_mid).astype(np.float32)

    m_px_perp_x = np.round(-mdy).astype(np.int32)
    m_px_perp_y = np.round(mdx).astype(np.int32)
    for s in range(13):
        t = s / 12.0
        px = np.round(mx0 + (mdx * t + mcx * t * t) * mlen).astype(np.int32) % size
        py = np.round(my0 + (mdy * t + mcy * t * t) * mlen).astype(np.int32) % size
        h_val = (0.20 + 0.80 * (t ** 0.62)) * mh_peak
        shade = 0.48 + 0.64 * (t ** 0.72)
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

    # Octave 3: 135,000 crisp curved fine blades for <12 m cockpit/close-up readability
    n_blades = 135000
    bx = rng.integers(0, size, size=n_blades, dtype=np.int32)
    by = rng.integers(0, size, size=n_blades, dtype=np.int32)
    base_ang = clump[by, bx] * (2.0 * np.pi) + rng.normal(0.0, 0.90, size=n_blades).astype(np.float32)
    dx = np.cos(base_ang)
    dy = np.sin(base_ang)
    cx = -dy * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    cy = dx * rng.uniform(-0.24, 0.24, size=n_blades).astype(np.float32)
    length = rng.uniform(7.0, 18.0, size=n_blades).astype(np.float32)
    b_tuss = macro_h[by, bx]
    b_dry = dry_zone[by, bx]

    roll = rng.random(n_blades, dtype=np.float32)
    is_straw = roll > (0.85 - 0.16 * b_dry)
    is_olive = (roll > 0.45) & (~is_straw)
    br = np.where(is_straw, 0.142, np.where(is_olive, 0.078, 0.050)).astype(np.float32)
    bg = np.where(is_straw, 0.122, np.where(is_olive, 0.104, 0.078)).astype(np.float32)
    bb = np.where(is_straw, 0.056, np.where(is_olive, 0.036, 0.027)).astype(np.float32)
    jitter_l = rng.uniform(0.80, 1.24, size=n_blades).astype(np.float32) * (0.78 + 0.44 * b_tuss)
    br *= jitter_l; bg *= jitter_l; bb *= jitter_l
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

    # Strong Mip-surviving macro tussock/thatch contrast (+/-24%) + dark root cavities
    macro_contrast = 0.76 + 0.48 * macro_h
    albedo *= macro_contrast[..., None]
    dry_tint = np.array([1.22, 1.06, 0.78], dtype=np.float32)
    dry_blend = np.clip((dry_zone - 0.52) * 1.8, 0.0, 0.42)[..., None]
    albedo = albedo * (1.0 - dry_blend) + (albedo * dry_tint) * dry_blend

    # Multi-scale AO (micro blade cavities + macro tussock troughs, 0.38..1.00)
    ao_micro = height_to_ao(height, radius_px=4.0, strength=2.4)
    ao_macro = height_to_ao(macro_h, radius_px=26.0, strength=2.2)
    ao = np.clip(ao_micro * (0.64 + 0.36 * ao_macro) * (0.72 + 0.28 * macro_h), 0.38, 1.0)
    albedo *= (0.76 + 0.24 * ao_macro)[..., None]

    # Matte fibrous dielectric roughness (0.84..0.96, zero plastic sheen)
    rough = np.clip(0.95 - 0.09 * height + 0.04 * (1.0 - macro_h) + 0.03 * (dry_zone - 0.5), 0.84, 0.96)

    # Multi-scale composite height & normal: macro tussock relief survives Mip 2..5!
    height_out = np.clip(0.42 * macro_h + 0.58 * height, 0.0, 1.0)
    n_micro = (height_to_normal(height, strength=4.8).astype(np.float32) / 255.0) * 2.0 - 1.0
    n_macro = (height_to_normal(macro_h, strength=18.0).astype(np.float32) / 255.0) * 2.0 - 1.0
    nx = n_micro[..., 0] * 0.72 + n_macro[..., 0] * 0.68
    ny = n_micro[..., 1] * 0.72 + n_macro[..., 1] * 0.68
    nz = np.ones_like(nx, dtype=np.float32)
    inv_l = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    normal = np.clip((np.stack([nx * inv_l, ny * inv_l, nz * inv_l], axis=-1) * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)

    # Gravel-bleed mask channel packed into ORM.A: higher in recessed thatch pockets & pebble scatter cells
    _, ed_grv, h1_grv, _ = periodic_voronoi_stones(size, 110, seed=408, jitter=0.90)
    peb_speck = np.clip(ed_grv * 3.5, 0.0, 1.0) * (h1_grv > 0.62).astype(np.float32)
    gravel_bleed_mask = np.clip(0.55 * (1.0 - macro_h) + 0.30 * (1.0 - height) + 0.38 * peb_speck, 0.0, 1.0)

    save_set("T_PBR_GrassParkland", albedo, normal, ao, rough, height_out, orm_alpha=gravel_bleed_mask)


# ------------------------------------------------------------------ 4b. Organic Verge Soil & Grit
def build_soil_verge(size: int = 2048):
    # Compacted trackside loam earth + fine embedded grit pebbles + organic clods (2.0 m tile -> 1024 px/m)
    _, ed_grit, h1_g, h2_g = periodic_voronoi_stones(size, 240, seed=451, jitter=0.90)
    clod = periodic_fbm(size, [(12, 0.32), (40, 0.35), (128, 0.33)], seed=452)
    fine = periodic_fbm(size, [(192, 0.45), (512, 0.55)], seed=453)
    macro = periodic_fbm(size, [(3, 0.50), (10, 0.50)], seed=454)

    # Fine organic grit pebbles embedded in ~16% of soil cells (natural earthy tones, not bright confetti)
    grit_present = (h1_g > 0.84).astype(np.float32)
    grit_h = np.clip(ed_grit * 3.8, 0.0, 1.0) ** 0.55 * grit_present
    height = np.clip(0.16 + 0.46 * clod + 0.22 * fine + 0.24 * grit_h, 0.0, 1.0)

    damp_soil = np.array([0.044, 0.036, 0.024], dtype=np.float32)
    dry_soil = np.array([0.092, 0.076, 0.052], dtype=np.float32)
    grit_col = np.array([0.125, 0.112, 0.090], dtype=np.float32)

    mix_s = np.clip(0.25 + 0.55 * clod + 0.28 * (macro - 0.5), 0.0, 1.0)[..., None]
    base = damp_soil * (1.0 - mix_s) + dry_soil * mix_s
    g_mask = np.clip(grit_h * 1.9, 0.0, 1.0)[..., None]
    base = base * (1.0 - g_mask) + grit_col * (0.78 + 0.34 * h2_g[..., None]) * g_mask
    base *= (0.82 + 0.36 * fine)[..., None]

    ao = height_to_ao(height, radius_px=5.0, strength=2.6)
    base *= (0.72 + 0.28 * ao)[..., None]
    rough = np.clip(0.94 - 0.06 * grit_h + 0.06 * (fine - 0.5), 0.80, 0.98)
    normal = height_to_normal(height, strength=6.2)
    save_set("T_PBR_SoilVerge", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 5. Woven Nylon FIA Astroturf
def build_astroturf(size: int = 2048):
    # Authentic Silverstone anti-cut synthetic turf mat (1.0 m tile -> 2048 px/m):
    # Dense matted nylon fiber tufts + dark rubber infill crumb + subtle scuff wear (ZERO grid!).
    rng = np.random.default_rng(501)
    fiber_fine = periodic_fbm(size, [(160, 0.45), (448, 0.55)], seed=503)
    macro_wear = periodic_fbm(size, [(4, 0.50), (14, 0.50)], seed=504)

    # Dark porous rubber-infill backing bed
    height = 0.10 + 0.14 * fiber_fine
    albedo = np.empty((size, size, 3), dtype=np.float32)
    albedo[..., 0] = 0.014 + 0.008 * fiber_fine
    albedo[..., 1] = 0.022 + 0.012 * fiber_fine
    albedo[..., 2] = 0.016 + 0.008 * fiber_fine

    # Splat 180,000 crisp short matted nylon turf fibers (5..11 px long, dense woven pile)
    n_fibers = 180000
    fx = rng.integers(0, size, size=n_fibers, dtype=np.int32)
    fy = rng.integers(0, size, size=n_fibers, dtype=np.int32)
    ang = rng.uniform(0.0, 2.0 * np.pi, size=n_fibers).astype(np.float32)
    dx = np.cos(ang); dy = np.sin(ang)
    flen = rng.uniform(4.5, 11.5, size=n_fibers).astype(np.float32)
    fh_peak = rng.uniform(0.55, 0.98, size=n_fibers).astype(np.float32)

    # Authentic muted FIA Silverstone astroturf nylon palette (zero neon plastic)
    tone = rng.uniform(0.80, 1.20, size=n_fibers).astype(np.float32)
    fr = (0.020 * tone).astype(np.float32)
    fg = (0.112 * tone).astype(np.float32)
    fb = (0.062 * tone).astype(np.float32)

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

    dust_col = np.array([0.095, 0.088, 0.072], dtype=np.float32)
    albedo = albedo * (1.0 - 0.14 * macro_wear[..., None]) + dust_col * (0.14 * macro_wear[..., None])
    ao = height_to_ao(height, radius_px=3.0, strength=2.4)
    rough = np.clip(0.84 - 0.10 * height + 0.06 * (macro_wear - 0.5), 0.70, 0.94)
    normal = height_to_normal(height, strength=5.4)
    save_set("T_PBR_Astroturf", albedo, normal, ao, rough, height)


# ------------------------------------------------------------------ 6. Weathered Formwork Concrete
def build_concrete_formwork(size: int = 2048):
    # Cast concrete panels with formwork lift seams, tie-rod dimples, crisp sand aggregate & pitting
    # (3.0 m tile -> 683 px/m), authored with strong mid-scale panel/seam contrast surviving past 15 m!
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size

    _, sand_ed, sand_h, _ = periodic_voronoi_stones(size, 280, seed=600)
    fine_pit = periodic_fbm(size, [(96, 0.30), (256, 0.35), (512, 0.35)], seed=601)
    med_tex = periodic_fbm(size, [(10, 0.38), (28, 0.38), (84, 0.24)], seed=602)
    macro = periodic_fbm(size, [(2, 0.42), (5, 0.36), (14, 0.22)], seed=603)
    streak_x = periodic_fbm(size, [(18, 0.5), (56, 0.5)], seed=604)
    streak = 0.55 * periodic_blur(streak_x, sigma_px=1.5) + 0.45 * np.roll(streak_x, 32, axis=0)

    # Formwork joints: 2x2 panels per 3 m tile (1.5 m x 1.5 m panels) with wider beveled groove for mid-distance legibility
    sx = np.abs(((x_u * 2.0 + 0.5) % 1.0) - 0.5)
    sy = np.abs(((y_u * 2.0 + 0.5) % 1.0) - 0.5)
    seam = np.maximum(np.clip(1.0 - sx / 0.0085, 0.0, 1.0), np.clip(1.0 - sy / 0.0085, 0.0, 1.0))

    # Subtle per-panel batch tone shift (realistic poured concrete lift variance)
    panel_id = (np.floor(x_u * 2.0).astype(np.int32) * 3 + np.floor(y_u * 2.0).astype(np.int32) * 5) % 4
    panel_shift = np.array([-0.032, 0.024, 0.014, -0.018], dtype=np.float32)[panel_id]

    # Recessed form tie holes (4x4 per tile)
    tx = ((x_u * 4.0 + 0.5) % 1.0) - 0.5
    ty = ((y_u * 4.0 + 0.5) % 1.0) - 0.5
    tie_hole = np.clip(1.0 - np.sqrt(tx * tx + ty * ty) / 0.034, 0.0, 1.0)

    # Concrete micro-sand grain + air-bubble pits
    sand_grain = np.clip(sand_ed * 4.0, 0.0, 1.0) * (0.5 + 0.5 * sand_h)
    pits = np.clip((0.22 - fine_pit) * 6.5, 0.0, 1.0)

    height = np.clip(
        0.54 + 0.22 * (med_tex - 0.5) + 0.20 * (sand_grain - 0.5) + 0.14 * (fine_pit - 0.5)
        - 0.42 * seam - 0.44 * tie_hole - 0.28 * pits,
        0.0, 1.0,
    )

    lum = 0.275 + panel_shift + 0.085 * (macro - 0.5) + 0.055 * (med_tex - 0.5) + 0.042 * (sand_grain - 0.5)
    lum *= (1.0 - 0.18 * np.clip(streak - 0.42, 0.0, 1.0))
    lum *= (1.0 - 0.42 * seam - 0.50 * tie_hole - 0.24 * pits)
    base = np.stack([lum * 1.01, lum * 1.00, lum * 0.96], axis=-1)

    ao = np.clip(height_to_ao(height, radius_px=5.0, strength=2.9) * (1.0 - 0.44 * seam - 0.52 * tie_hole), 0.14, 1.0)
    rough = np.clip(0.84 + 0.12 * (med_tex - 0.5) + 0.10 * (macro - 0.5) + 0.10 * seam, 0.66, 0.97)
    normal = height_to_normal(height, strength=8.4)
    save_set("T_PBR_ConcreteFormwork", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 6B. Architectural Corrugated Metal (2K)
def build_corrugated_metal(size: int = 2048):
    """2K tileable architectural corrugated/ribbed steel cladding & roof decking (2.0 m tile)."""
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size

    # 12 crisp trapezoidal architectural ribs horizontally across 2.0 m tile (~16.6 cm rib pitch)
    phase = (x_u * 12.0) % 1.0
    rib = np.clip(1.0 - np.abs(phase - 0.5) / 0.28, 0.0, 1.0)
    rib = np.clip(rib * 2.2 - 0.55, 0.0, 1.0)  # flat-crested trapezoidal rib profile

    # Horizontal overlapping cladding sheet seam (2 sheets per 2.0 m height)
    h_seam_d = np.abs(((y_u * 2.0 + 0.5) % 1.0) - 0.5)
    h_seam = np.clip(1.0 - h_seam_d / 0.0075, 0.0, 1.0)

    # Rivet / fastener row just above horizontal seam in each trough
    rx = ((x_u * 12.0) % 1.0) - 0.5
    ry = ((y_u * 2.0 + 0.46) % 1.0) - 0.5
    rivet = np.clip(1.0 - np.sqrt((rx * 1.4) ** 2 + (ry * 6.0) ** 2) / 0.11, 0.0, 1.0)

    brush = periodic_fbm(size, [(16, 0.35), (64, 0.40), (224, 0.25)], seed=651)
    macro = periodic_fbm(size, [(3, 0.45), (10, 0.35), (28, 0.20)], seed=652)
    # Vertical brushed roll streaks
    v_brush = 0.50 * brush + 0.25 * np.roll(brush, 10, axis=0) + 0.25 * np.roll(brush, -10, axis=0)

    height = np.clip(
        0.22 + 0.62 * rib + 0.08 * (v_brush - 0.5) - 0.30 * h_seam + 0.14 * rivet,
        0.0, 1.0,
    )
    lum = 0.36 + 0.055 * (rib - 0.5) + 0.045 * (macro - 0.5) + 0.030 * (v_brush - 0.5)
    lum *= (1.0 - 0.38 * h_seam)
    base = np.stack([lum * 0.99, lum * 1.00, lum * 1.02], axis=-1)

    # Strong rib-valley AO so corrugated cladding reads crisply even at 50-100 m!
    ao = np.clip((0.72 + 0.28 * rib) * height_to_ao(height, radius_px=6.0, strength=1.8) * (1.0 - 0.35 * h_seam), 0.18, 1.0)
    rough = np.clip(0.46 + 0.16 * (macro - 0.5) + 0.10 * (1.0 - rib) + 0.08 * (v_brush - 0.5), 0.26, 0.78)
    normal = height_to_normal(height, strength=7.5)
    save_set("T_PBR_CorrugatedMetal", base, normal, ao, rough, height)


# ------------------------------------------------------------------ 6C. Grime & Rain-Streak Mask (2K Linear)
def build_grime_rain_streaks(size: int = 2048):
    """2K seamless architectural weathering mask (Linear RGB):
      R = Vertical rain-streak / roof-runoff grime streaks
      G = Damp splash & silt/moss base-contact grime noise
      B = Broad paint-fade & dirt-cloud macro variation
    """
    # Anisotropic vertical rain streaks: high X frequency, low Y frequency
    rng = np.random.default_rng(681)
    col_a = periodic_fbm(size, [(16, 0.35), (48, 0.40), (128, 0.25)], seed=682)
    # Stretch vertically by multi-offset vertical averaging (creates authentic gravity drip trails)
    streaks = np.zeros_like(col_a)
    for dy in (-96, -64, -40, -20, 0, 20, 40, 64, 96):
        streaks += np.roll(col_a, dy, axis=0)
    streaks /= 9.0
    fine_drip = periodic_fbm(size, [(48, 0.45), (160, 0.55)], seed=683)
    fine_v = (fine_drip + np.roll(fine_drip, 14, axis=0) + np.roll(fine_drip, -14, axis=0)
              + np.roll(fine_drip, 28, axis=0) + np.roll(fine_drip, -28, axis=0)) / 5.0
    rain_r = np.clip((streaks * 0.68 + fine_v * 0.32 - 0.28) * 2.15, 0.0, 1.0)

    # G: Damp base splash & organic capillary wicking blotches
    splash_low = periodic_fbm(size, [(6, 0.42), (18, 0.36), (52, 0.22)], seed=684)
    splash_hi = periodic_fbm(size, [(36, 0.50), (112, 0.50)], seed=685)
    splash_g = np.clip(splash_low * 0.68 + splash_hi * 0.32, 0.0, 1.0)

    # B: Macro architectural weathering & chalking cloudiness
    macro_b = periodic_fbm(size, [(3, 0.48), (9, 0.32), (24, 0.20)], seed=686)

    rgb = np.stack([
        np.clip(rain_r * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(splash_g * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(macro_b * 255.0 + 0.5, 0, 255).astype(np.uint8),
    ], axis=-1)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgb, mode="RGB").save(OUT_DIR / "T_PBR_GrimeRainStreaks.png", compress_level=4)
    print(f"  saved T_PBR_GrimeRainStreaks ({size}x{size})", flush=True)


# ------------------------------------------------------------------ 6D. Tyre Wall-Rub Scuff & Barrier Joint Mask (2K Linear)
def build_tyre_scuff_decal(size_x: int = 2048, size_y: int = 1024):
    """2K seamless barrier weathering mask (Linear RGB):
      R = Racing-height horizontal tyre wall-rub smears & abrasion streaks
      G = Barrier vertical expansion-joint & impact chip mask
      B = Lower curb/road-dust spray mist
    """
    rng = np.random.default_rng(691)
    y_u = np.arange(size_y, dtype=np.float32)[:, None] / float(size_y)
    x_u = np.arange(size_x, dtype=np.float32)[None, :] / float(size_x)

    # Synthesize intermittent horizontal tyre wall-rub scrapes (120 organic stretched arcs)
    scuff = np.zeros((size_y, size_x), dtype=np.float32)
    for _ in range(130):
        cx = rng.uniform(0.0, 1.0)
        # Concentrated in vertical middle band (0.22..0.78 -> ~30..95 cm racing height!)
        cy = rng.uniform(0.24, 0.74)
        rx = rng.uniform(0.025, 0.13)
        ry = rng.uniform(0.012, 0.048)
        strength = rng.uniform(0.32, 0.92)
        dx = np.abs(((x_u - cx + 0.5) % 1.0) - 0.5) / rx
        # Slight downward/upward glance angle
        slope = rng.uniform(-0.08, 0.08)
        dy = np.abs(y_u - (cy + slope * (((x_u - cx + 0.5) % 1.0) - 0.5))) / ry
        d2 = dx * dx + dy * dy
        mask = np.clip(1.0 - d2, 0.0, 1.0) ** 1.6
        # Fine rubber horizontal striations inside each rub mark
        stri = 0.62 + 0.38 * np.sin((y_u * rng.uniform(110.0, 220.0) + rng.uniform(0.0, 6.28)))
        scuff = np.maximum(scuff, mask * stri * strength)

    # Modulate scuff with fine noise so edges look abraded, never airbrushed
    # Build 1024x2048 tileable grit by cropping/tiling 1024 periodic fbm horizontally
    grit_sq = periodic_fbm(1024, [(24, 0.45), (72, 0.35), (192, 0.20)], seed=692)
    grit = np.concatenate([grit_sq, np.roll(grit_sq, 311, axis=0)], axis=1)
    scuff = np.clip(scuff * (0.55 + 0.85 * grit), 0.0, 1.0)

    # G: Expansion joints (4 joints per tile) + subtle concrete edge spall chips
    jx = np.abs(((x_u * 4.0 + 0.5) % 1.0) - 0.5)
    spall = (grit - 0.5) * 0.008
    joint_g = np.clip(1.0 - np.abs(jx + spall) / 0.007, 0.0, 1.0)

    # B: Road dust spray gradient along lower 40%
    dust_b = np.clip(1.0 - (y_u / 0.42), 0.0, 1.0) ** 1.4 * (0.58 + 0.62 * grit)
    dust_b = np.clip(dust_b, 0.0, 1.0)

    rgb = np.stack([
        np.clip(scuff * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(joint_g * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(dust_b * 255.0 + 0.5, 0, 255).astype(np.uint8),
    ], axis=-1)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgb, mode="RGB").save(OUT_DIR / "T_PBR_TyreScuffDecal.png", compress_level=4)
    print(f"  saved T_PBR_TyreScuffDecal ({size_x}x{size_y})", flush=True)


# ------------------------------------------------------------------ 6E. FIA Trackside Sponsor Board Atlas (2K sRGB)
def build_sponsor_board_atlas(size: int = 2048):
    """2048x2048 FIA-style non-trademarked trackside Armco sponsor board atlas (6 horizontal strips):
      Strip 0: UNREALTOUR         (deep motorsport navy + crisp off-white + crimson slash)
      Strip 1: GP SERIES          (dark FIA racing green + muted gold accent + off-white)
      Strip 2: CHRONO             (desaturated crimson + precision timing ticks + off-white)
      Strip 3: SILVERSTONE        (charcoal slate + British racing accent + silver-white)
      Strip 4: SPA-FRANCORCHAMPS  (matte charcoal + Belgian crimson & ochre bars + off-white)
      Strip 5: SUZUKA             (matte light grey <=0.55 lin + Japanese crimson band + dark slate)
    All colors calibrated strictly for FIA overcast/afternoon daylight (zero porcelain clipping!).
    """
    from PIL import ImageDraw, ImageFont

    def get_font(px: int):
        for fp in (
            "C:/Windows/Fonts/segoeuib.ttf",
            "C:/Windows/Fonts/arialbd.ttf",
            "C:/Windows/Fonts/bahnschrift.ttf",
            "C:/Windows/Fonts/segoeui.ttf",
        ):
            if Path(fp).exists():
                return ImageFont.truetype(fp, px)
        return ImageFont.load_default()

    n_strips = 6
    sh = size // n_strips  # 341 px per strip (extra 2 px at bottom padded cleanly)
    img = Image.new("RGB", (size, size), (28, 30, 34))
    draw = ImageDraw.Draw(img)

    # Calibrated desaturated FIA sRGB colors (max white ~198/255 = ~0.56 linear!)
    OFF_WHITE = (196, 198, 194)
    DARK_TEXT = (24, 27, 32)
    CRIMSON = (158, 34, 30)
    GOLD = (182, 146, 44)
    SILVER = (162, 168, 174)

    strips = [
        # (bg, accent1, accent2, text_col, main_txt, sub_txt, style)
        ((24, 32, 46),   CRIMSON,   OFF_WHITE, OFF_WHITE, "UNREALTOUR",        "FIA GRADE 1",       "slash"),
        ((22, 46, 36),   GOLD,      OFF_WHITE, OFF_WHITE, "GP SERIES",         "GT3 CHAMPIONSHIP",  "stripe"),
        ((134, 30, 28),  OFF_WHITE, DARK_TEXT, OFF_WHITE, "CHRONO",            "OFFICIAL TIMING",   "ticks"),
        ((34, 38, 44),   CRIMSON,   SILVER,    OFF_WHITE, "SILVERSTONE",       "GRAND PRIX CIRCUIT","slash"),
        ((28, 30, 34),   CRIMSON,   GOLD,      OFF_WHITE, "SPA-FRANCORCHAMPS", "ARDENNES 7.004 KM", "belgian"),
        ((186, 188, 183),CRIMSON,   DARK_TEXT, DARK_TEXT, "SUZUKA",            "INTERNATIONAL CIRCUIT", "jp"),
    ]

    f_main = get_font(126)
    f_main_long = get_font(96)
    f_sub = get_font(40)

    for idx, (bg, acc1, acc2, tcol, main_txt, sub_txt, style) in enumerate(strips):
        y0 = idx * sh
        y1 = size if idx == n_strips - 1 else (idx + 1) * sh
        h = y1 - y0
        draw.rectangle([0, y0, size, y1], fill=bg)
        # Subtle metallic framing border at top & bottom of each board
        draw.rectangle([0, y0, size, y0 + 12], fill=(42, 45, 50))
        draw.rectangle([0, y1 - 14, size, y1], fill=(32, 34, 38))

        if style == "slash":
            for bx in (70, size - 250):
                draw.polygon([(bx, y1 - 36), (bx + 68, y1 - 36), (bx + 126, y0 + 36), (bx + 58, y0 + 36)], fill=acc1)
                draw.polygon([(bx + 88, y1 - 36), (bx + 122, y1 - 36), (bx + 180, y0 + 36), (bx + 146, y0 + 36)], fill=acc2)
        elif style == "stripe":
            draw.rectangle([0, y0 + 18, size, y0 + 34], fill=acc1)
            draw.rectangle([0, y1 - 36, size, y1 - 20], fill=acc1)
            for bx in (96, size - 196):
                draw.rectangle([bx, y0 + 70, bx + 100, y1 - 70], outline=acc1, width=10)
        elif style == "ticks":
            for tx in range(72, size - 72, 48):
                th = 24 if (tx // 48) % 5 == 0 else 12
                draw.rectangle([tx, y0 + 20, tx + 6, y0 + 20 + th], fill=acc1)
                draw.rectangle([tx, y1 - 22 - th, tx + 6, y1 - 22], fill=acc1)
        elif style == "belgian":
            draw.rectangle([0, y0 + 16, size, y0 + 34], fill=acc1)
            draw.rectangle([0, y0 + 34, size, y0 + 48], fill=acc2)
            draw.rectangle([0, y1 - 34, size, y1 - 18], fill=acc1)
        elif style == "jp":
            draw.rectangle([0, y0 + 16, size, y0 + 38], fill=acc1)
            draw.rectangle([0, y1 - 38, size, y1 - 16], fill=acc1)
            for cx in (156, size - 156):
                draw.ellipse([cx - 62, y0 + h // 2 - 62, cx + 62, y0 + h // 2 + 62], fill=acc1)

        # Center primary title & subtitle cleanly
        font = f_main_long if len(main_txt) > 12 else f_main
        tb = draw.textbbox((0, 0), main_txt, font=font)
        tw, th_px = tb[2] - tb[0], tb[3] - tb[1]
        tx = (size - tw) // 2 - tb[0]
        ty = y0 + int(h * 0.40 - th_px * 0.5) - tb[1]
        draw.text((tx, ty), main_txt, fill=tcol, font=font)

        sb = draw.textbbox((0, 0), sub_txt, font=f_sub)
        sw, sh_px = sb[2] - sb[0], sb[3] - sb[1]
        sx = (size - sw) // 2 - sb[0]
        sy = y0 + int(h * 0.78 - sh_px * 0.5) - sb[1]
        sub_col = acc2 if style in ("slash", "stripe", "belgian") else tcol
        draw.text((sx, sy), sub_txt, fill=sub_col, font=f_sub)

        # Panel board vertical seam lines (3 sub-boards per 6 m strip -> subtle physical break!)
        for seam_x in (size // 3, (2 * size) // 3):
            draw.rectangle([seam_x - 3, y0, seam_x + 3, y1], fill=(22, 24, 26))

    # Realistic weathered vinyl micro-grain + lower-edge road dust grime per strip
    arr = np.asarray(img, dtype=np.float32) / 255.0
    rng = np.random.default_rng(699)
    vinyl_noise = rng.normal(0.0, 0.016, arr.shape).astype(np.float32)
    macro = periodic_fbm(size, [(6, 0.5), (18, 0.5)], seed=700)
    arr = arr * (0.92 + 0.14 * macro[..., None]) + vinyl_noise
    for idx in range(n_strips):
        y0 = idx * sh
        y1 = size if idx == n_strips - 1 else (idx + 1) * sh
        local_y = np.linspace(0.0, 1.0, y1 - y0, dtype=np.float32)[:, None, None]
        # Bottom-edge track-dust splash darkening (bottom 22% of each board)
        splash = np.clip((local_y - 0.76) / 0.24, 0.0, 1.0) ** 1.4
        dust_tint = np.array([0.18, 0.17, 0.15], dtype=np.float32)[None, None, :]
        arr[y0:y1] = arr[y0:y1] * (1.0 - 0.34 * splash) + dust_tint * (0.34 * splash)

    arr_u8 = np.clip(arr * 255.0 + 0.5, 0, 255).astype(np.uint8)
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    Image.fromarray(arr_u8, mode="RGB").save(OUT_DIR / "T_PBR_SponsorBoardAtlas.png", compress_level=4)
    print(f"  saved T_PBR_SponsorBoardAtlas ({size}x{size})", flush=True)


# ------------------------------------------------------------------ 7. M_Venue P0.4 Detail Maps (1K)
def build_rubber_tread(size: int = 1024):
    # Stacked rubber tyre wall horizontal ribs + diagonal tread blocks + micro rubber pores
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size
    grain = periodic_fbm(size, [(64, 0.45), (192, 0.55)], seed=701)
    # 6 stacked tyre bands per meter vertically + diagonal tread lugs
    stack_gap = np.clip(1.0 - np.abs(((y_u * 6.0 + 0.5) % 1.0) - 0.5) / 0.08, 0.0, 1.0)
    tread = 0.5 + 0.5 * np.sin(2.0 * np.pi * (x_u * 18.0 + y_u * 6.0))
    height = np.clip(0.55 + 0.16 * tread * (1.0 - stack_gap) - 0.42 * stack_gap + 0.12 * (grain - 0.5), 0.0, 1.0)
    ao = height_to_ao(height, radius_px=5.0, strength=2.6)
    rough = np.clip(0.91 + 0.06 * (grain - 0.5) + 0.05 * stack_gap, 0.80, 0.98)
    normal = height_to_normal(height, strength=6.0)
    save_set("T_PBR_RubberTread", None, normal, ao, rough, height)


def build_galvanized_steel(size: int = 1024):
    # Galvanized Armco / structural steel: fine zinc crystal spangle + horizontal roll streaks
    _, _, h1, _ = periodic_voronoi_stones(size, 64, seed=751, jitter=0.90)
    streak = periodic_fbm(size, [(8, 0.40), (32, 0.35), (128, 0.25)], seed=752)
    fine = periodic_fbm(size, [(128, 0.50), (320, 0.50)], seed=753)
    # Horizontal brushed roll anisotropy
    brush = 0.5 * streak + 0.25 * np.roll(streak, 12, axis=1) + 0.25 * np.roll(streak, -12, axis=1)
    height = np.clip(0.50 + 0.12 * (h1 - 0.5) + 0.16 * (brush - 0.5) + 0.12 * (fine - 0.5), 0.0, 1.0)
    ao = np.clip(0.92 + 0.08 * h1, 0.80, 1.0)
    rough = np.clip(0.42 + 0.18 * (h1 - 0.5) + 0.12 * (brush - 0.5), 0.24, 0.68)
    normal = height_to_normal(height, strength=2.6)
    save_set("T_PBR_GalvanizedSteel", None, normal, ao, rough, height)


def main():
    import os
    t0 = time.perf_counter()
    only_arch = os.getenv("ARCH_ONLY") == "1"
    print("Generating seamless 2K/1K PBR track texture sets ->", OUT_DIR, flush=True)
    if not only_arch:
        build_asphalt_race(2048)
        build_asphalt_runoff(2048)
        build_gravel_silverstone(2048)
        build_grass_parkland(2048)
        build_soil_verge(2048)
        build_astroturf(2048)
        build_rubber_tread(1024)
        build_galvanized_steel(1024)
    build_concrete_formwork(2048)
    build_corrugated_metal(2048)
    build_grime_rain_streaks(2048)
    build_tyre_scuff_decal(2048, 1024)
    build_sponsor_board_atlas(2048)
    print(f"Done in {time.perf_counter() - t0:.1f}s.", flush=True)


if __name__ == "__main__":
    main()
