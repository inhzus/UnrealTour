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
             ao: np.ndarray, rough: np.ndarray, height: np.ndarray) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if base_lin is not None:
        Image.fromarray(linear_to_srgb_u8(base_lin), mode="RGB").save(
            OUT_DIR / f"{name}_Base.png", compress_level=4
        )
    Image.fromarray(normal_u8, mode="RGB").save(
        OUT_DIR / f"{name}_Normal.png", compress_level=4
    )
    orm = np.stack([
        np.clip(ao * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(rough * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(height * 255.0 + 0.5, 0, 255).astype(np.uint8),
    ], axis=-1)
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


# ------------------------------------------------------------------ 4a. British Short Parkland Grass
def build_grass_parkland(size: int = 2048):
    # High-density individual short mown ryegrass/fescue blades + dry thatch + dark soil roots
    # (2.5 m tile -> 819 px/m). Calibrated to 2ce4a55 & M_GrassTuft muted Northamptonshire green.
    rng = np.random.default_rng(401)
    macro = periodic_fbm(size, [(3, 0.45), (8, 0.35), (20, 0.20)], seed=402)
    clump = periodic_fbm(size, [(16, 0.40), (48, 0.35), (128, 0.25)], seed=403)
    soil_h = periodic_fbm(size, [(32, 0.40), (128, 0.35), (384, 0.25)], seed=404)

    # Start with dark earthy thatch bed
    height = 0.08 + 0.16 * soil_h
    albedo = np.empty((size, size, 3), dtype=np.float32)
    albedo[..., 0] = 0.044 + 0.024 * soil_h
    albedo[..., 1] = 0.052 + 0.022 * soil_h
    albedo[..., 2] = 0.022 + 0.010 * soil_h

    # Vectorized multi-pass directional blade splatting (160,000 crisp curved blades wrapped mod 2048)
    # Using vectorized stamp offsets along each blade's length (6..16 px long, 1..2 px wide)
    n_blades = 165000
    bx = rng.integers(0, size, size=n_blades, dtype=np.int32)
    by = rng.integers(0, size, size=n_blades, dtype=np.int32)
    # Organic swirled tuft orientation from clump noise + random scatter
    base_ang = clump[by, bx] * (2.0 * np.pi) + rng.normal(0.0, 0.95, size=n_blades).astype(np.float32)
    dx = np.cos(base_ang)
    dy = np.sin(base_ang)
    # Slight curve perpendicular to blade
    cx = -dy * rng.uniform(-0.22, 0.22, size=n_blades).astype(np.float32)
    cy = dx * rng.uniform(-0.22, 0.22, size=n_blades).astype(np.float32)
    length = rng.uniform(7.0, 18.0, size=n_blades).astype(np.float32)

    # Blade palette: deep ryegrass, mid English meadow, warm olive tip, occasional dry straw
    roll = rng.random(n_blades, dtype=np.float32)
    is_straw = roll > 0.87
    is_olive = (roll > 0.52) & (~is_straw)
    br = np.where(is_straw, 0.135, np.where(is_olive, 0.068, 0.042)).astype(np.float32)
    bg = np.where(is_straw, 0.118, np.where(is_olive, 0.098, 0.076)).astype(np.float32)
    bb = np.where(is_straw, 0.054, np.where(is_olive, 0.030, 0.021)).astype(np.float32)
    jitter_l = rng.uniform(0.80, 1.22, size=n_blades).astype(np.float32)
    br *= jitter_l; bg *= jitter_l; bb *= jitter_l
    bh_peak = rng.uniform(0.45, 0.98, size=n_blades).astype(np.float32)

    steps = 11
    for s in range(steps):
        t = s / float(steps - 1)
        # Quadratic curved blade path
        px = np.round(bx + (dx * t + cx * t * t) * length).astype(np.int32) % size
        py = np.round(by + (dy * t + cy * t * t) * length).astype(np.int32) % size
        # Root darker & lower -> sunlit tip brighter & higher
        h_val = (0.18 + 0.82 * (t ** 0.65)) * bh_peak
        shade = 0.62 + 0.50 * (t ** 0.7)
        # Update where this blade sits above current height
        mask = h_val > height[py, px]
        if np.any(mask):
            my, mx = py[mask], px[mask]
            height[my, mx] = h_val[mask]
            albedo[my, mx, 0] = br[mask] * shade
            albedo[my, mx, 1] = bg[mask] * shade
            albedo[my, mx, 2] = bb[mask] * shade
        # 2nd pixel thickness near blade base (t < 0.55) for fuller turf coverage
        if t < 0.55:
            px2 = (px + (1 if (s & 1) == 0 else -1)) % size
            h_val2 = h_val * 0.92
            mask2 = h_val2 > height[py, px2]
            if np.any(mask2):
                my2, mx2 = py[mask2], px2[mask2]
                height[my2, mx2] = h_val2[mask2]
                sh2 = shade * 0.92
                albedo[my2, mx2, 0] = br[mask2] * sh2
                albedo[my2, mx2, 1] = bg[mask2] * sh2
                albedo[my2, mx2, 2] = bb[mask2] * sh2

    # Gentle macro meadow modulation (preserves rich crisp blades without blurring)
    albedo *= (0.88 + 0.24 * macro)[..., None]
    ao = height_to_ao(height, radius_px=4.0, strength=2.4)
    rough = np.clip(0.90 - 0.18 * height + 0.06 * (macro - 0.5), 0.68, 0.96)
    normal = height_to_normal(height, strength=5.2)
    save_set("T_PBR_GrassParkland", albedo, normal, ao, rough, height)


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
    # (3.0 m tile -> 683 px/m)
    y_u = np.arange(size, dtype=np.float32)[:, None] / size
    x_u = np.arange(size, dtype=np.float32)[None, :] / size

    _, sand_ed, sand_h, _ = periodic_voronoi_stones(size, 280, seed=600)
    fine_pit = periodic_fbm(size, [(96, 0.30), (256, 0.35), (512, 0.35)], seed=601)
    med_tex = periodic_fbm(size, [(12, 0.35), (36, 0.40), (96, 0.25)], seed=602)
    macro = periodic_fbm(size, [(2, 0.40), (6, 0.35), (16, 0.25)], seed=603)
    streak_x = periodic_fbm(size, [(24, 0.5), (72, 0.5)], seed=604)
    streak = 0.55 * periodic_blur(streak_x, sigma_px=1.5) + 0.45 * np.roll(streak_x, 32, axis=0)

    # Formwork joints: 2x2 panels per 3 m tile (1.5 m x 1.5 m panels)
    sx = np.abs(((x_u * 2.0 + 0.5) % 1.0) - 0.5)
    sy = np.abs(((y_u * 2.0 + 0.5) % 1.0) - 0.5)
    seam = np.maximum(np.clip(1.0 - sx / 0.0055, 0.0, 1.0), np.clip(1.0 - sy / 0.0055, 0.0, 1.0))

    # Recessed form tie holes (4x4 per tile)
    tx = ((x_u * 4.0 + 0.5) % 1.0) - 0.5
    ty = ((y_u * 4.0 + 0.5) % 1.0) - 0.5
    tie_hole = np.clip(1.0 - np.sqrt(tx * tx + ty * ty) / 0.030, 0.0, 1.0)

    # Concrete micro-sand grain + air-bubble pits
    sand_grain = np.clip(sand_ed * 4.0, 0.0, 1.0) * (0.5 + 0.5 * sand_h)
    pits = np.clip((0.20 - fine_pit) * 6.5, 0.0, 1.0)

    height = np.clip(
        0.54 + 0.16 * (med_tex - 0.5) + 0.22 * (sand_grain - 0.5) + 0.16 * (fine_pit - 0.5)
        - 0.34 * seam - 0.40 * tie_hole - 0.28 * pits,
        0.0, 1.0,
    )

    lum = 0.285 + 0.070 * (macro - 0.5) + 0.050 * (med_tex - 0.5) + 0.045 * (sand_grain - 0.5)
    lum *= (1.0 - 0.14 * np.clip(streak - 0.45, 0.0, 1.0))
    lum *= (1.0 - 0.36 * seam - 0.46 * tie_hole - 0.22 * pits)
    base = np.stack([lum * 1.01, lum * 1.00, lum * 0.96], axis=-1)

    ao = np.clip(height_to_ao(height, radius_px=4.0, strength=2.6) * (1.0 - 0.38 * seam - 0.48 * tie_hole), 0.15, 1.0)
    rough = np.clip(0.84 + 0.10 * (med_tex - 0.5) + 0.08 * (macro - 0.5) + 0.10 * seam, 0.68, 0.97)
    normal = height_to_normal(height, strength=7.2)
    save_set("T_PBR_ConcreteFormwork", base, normal, ao, rough, height)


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
    t0 = time.perf_counter()
    print("Generating seamless 2K/1K PBR track texture sets ->", OUT_DIR, flush=True)
    build_asphalt_race(2048)
    build_asphalt_runoff(2048)
    build_gravel_silverstone(2048)
    build_grass_parkland(2048)
    build_soil_verge(2048)
    build_astroturf(2048)
    build_concrete_formwork(2048)
    build_rubber_tread(1024)
    build_galvanized_steel(1024)
    print(f"Done in {time.perf_counter() - t0:.1f}s.", flush=True)


if __name__ == "__main__":
    main()
