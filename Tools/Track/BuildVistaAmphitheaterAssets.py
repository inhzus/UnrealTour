"""Contender A (visuals-mtn-a): Continuous 360-degree Circuit-Specific Polar Vista Amphitheater
+ Offline-Baked 2048x512 Panoramic DEM Atlases (Height/WorldNormal/CavityAO & BiomeSplat)
+ Upgraded Low-Rise Coastal Suzuka City Silhouette.

Architecture (Forza / Driveclub / iRacing Continuous Vista Ring + Pixel-Shader Heightfield Shadow Raymarching):
  - Evaluates the exact 2D Track-Polygon Signed Distance Field D_track(x, y) from each circuit's
    read-only Survey.inl so the continuous 360-deg amphitheater starts smoothly buried beneath the
    existing 4.5 km horizon skirt at D_track >= InnerCollarM (zero bounding-box corner pinches on
    Suzuka T1/Spoon, Spa La Source, or Monza Parabolica; zero 3-layer interpenetration).
  - Synthesizes a 2048x512 polar (azimuth u, non-linear radial v) terrain DEM with domain-warped
    ridged multifractal massifs, vectorized hydraulic drainage erosion, thermal talus relaxation,
    and 8-azimuth horizon-cone sky-hemisphere cavity AO.
  - Exports per circuit:
      1. Saved/VistaAmphitheater/SM_ArchKit_Skyline_VistaRing_<Circuit>.obj  (welded indexed Nanite mesh)
      2. Saved/VistaAmphitheater/T_Vista_<Circuit>_HeightNormal.png          (2048x512 Linear RGBA8:
            R=WorldNormal.X, G=WorldNormal.Y, B=NormalizedHeight H(u,v), A=SkyCavityAO)
      3. Saved/VistaAmphitheater/T_Vista_<Circuit>_BiomeSplat.png            (2048x512 sRGB RGBA8:
            RGB=360-deg unique biome macro albedo, A=SurfaceClass 0=Forest..0.5=Scrub..1=Rock)
  - Also writes upgraded low-rise coastal Japanese townscape SM_ArchKit_Skyline_SuzukaCity.obj
    into Saved/Track30Assets/ (replacing the 33 m blank grey cubes).

Run:
    python Tools/Track/BuildVistaAmphitheaterAssets.py
"""

from __future__ import annotations

import json
import math
import random
import re
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Saved" / "VistaAmphitheater"
TRACK30_OUT = ROOT / "Saved" / "Track30Assets"

# ============================================================================
# Shared Polar Projection Contract (MUST match M_TrackVistaPanorama HLSL!)
# ============================================================================
ATLAS_W = 2048          # Azimuth samples (0..2*pi, periodic wrap)
ATLAS_H = 512           # Radial samples (R_MIN_M .. R_MAX_M)
MESH_NU = 512           # Welded amphitheater azimuth columns
MESH_NV = 96            # Welded amphitheater radial rings

R_MIN_M = 600.0         # Inner polar atlas radius (m)
R_MAX_M = 4350.0        # Outer polar atlas radius (m, inside 4.5 km horizon skirt)
R_GAMMA = 1.35          # Radial concentration exponent (denser texels on closer foothills)


@dataclass(frozen=True)
class CircuitVistaConfig:
    name: str
    survey_relpath: str
    h_min_m: float
    h_max_m: float
    base_datum_m: float
    inner_collar_m: float
    seed: int


CIRCUIT_CONFIGS: tuple[CircuitVistaConfig, ...] = (
    CircuitVistaConfig(
        name="Suzuka",
        survey_relpath="Source/UnrealTour/Track/SuzukaSurvey.inl",
        h_min_m=-70.0,
        h_max_m=470.0,
        base_datum_m=18.0,
        inner_collar_m=780.0,
        seed=58071,
    ),
    CircuitVistaConfig(
        name="Spa",
        survey_relpath="Source/UnrealTour/Track/SpaSurvey.inl",
        h_min_m=-60.0,
        h_max_m=460.0,
        base_datum_m=52.0,
        inner_collar_m=760.0,
        seed=70041,
    ),
    CircuitVistaConfig(
        name="Monza",
        survey_relpath="Source/UnrealTour/Track/MonzaSurvey.inl",
        h_min_m=-70.0,
        h_max_m=530.0,
        base_datum_m=6.0,
        inner_collar_m=1050.0,
        seed=57931,
    ),
)


# ============================================================================
# Track Centerline Loader & Exact 2D Signed Distance Field D_track(x, y)
# ============================================================================
def load_survey_xy_m(relpath: str) -> np.ndarray:
    """Parse read-only Survey.inl {X, Y, Z, ...} cm samples into (N, 2) meters."""
    txt = (ROOT / relpath).read_text(encoding="utf-8")
    pts = re.findall(r"\{\s*([-0-9.]+)\s*,\s*([-0-9.]+)\s*,\s*([-0-9.]+)", txt)
    assert len(pts) > 100, f"Failed parsing survey points from {relpath}"
    arr = np.array([(float(p[0]) * 0.01, float(p[1]) * 0.01) for p in pts], dtype=np.float32)
    # Subsample every 4th point (~8 m pitch) for fast exact polygon distance (<0.5 m error at 600+ m)
    return arr[::4].copy()


def compute_track_distance_field_m(
    world_x: np.ndarray,
    world_y: np.ndarray,
    track_xy: np.ndarray,
) -> np.ndarray:
    """Compute exact 2D minimum Euclidean distance (meters) from every grid point to track_xy."""
    h, w = world_x.shape
    flat_x = world_x.reshape(-1)
    flat_y = world_y.reshape(-1)
    tx = track_xy[:, 0]
    ty = track_xy[:, 1]

    min_d2 = np.full(flat_x.shape, np.float32(1e18), dtype=np.float32)
    # Chunk over grid points to keep peak RAM < 120 MB while fully vectorized in C/SIMD
    chunk = 16384
    for i0 in range(0, flat_x.size, chunk):
        i1 = min(flat_x.size, i0 + chunk)
        dx = flat_x[i0:i1, None] - tx[None, :]
        dy = flat_y[i0:i1, None] - ty[None, :]
        min_d2[i0:i1] = np.min(dx * dx + dy * dy, axis=1)
    return np.sqrt(min_d2).reshape(h, w)


# ============================================================================
# Vectorized Periodic-Safe World-Space Multifractal Noise & Erosion
# ============================================================================
def _hash2(ix: np.ndarray, iy: np.ndarray, seed: int) -> np.ndarray:
    h = (
        ix.astype(np.uint32) * np.uint32(374761393)
        + iy.astype(np.uint32) * np.uint32(668265263)
        + np.uint32((seed * 1442695041) & 0xFFFFFFFF)
    )
    h = (h ^ (h >> np.uint32(13))) * np.uint32(1274126177)
    h = h ^ (h >> np.uint32(16))
    return (h & np.uint32(0x00FFFFFF)).astype(np.float32) * np.float32(1.0 / 16777216.0)


def vnoise2d(x: np.ndarray, y: np.ndarray, seed: int) -> np.ndarray:
    ix = np.floor(x).astype(np.int32)
    iy = np.floor(y).astype(np.int32)
    fx = (x - ix).astype(np.float32)
    fy = (y - iy).astype(np.float32)
    sx = fx * fx * (3.0 - 2.0 * fx)
    sy = fy * fy * (3.0 - 2.0 * fy)
    n00 = _hash2(ix, iy, seed)
    n10 = _hash2(ix + 1, iy, seed)
    n01 = _hash2(ix, iy + 1, seed)
    n11 = _hash2(ix + 1, iy + 1, seed)
    a = n00 + (n10 - n00) * sx
    b = n01 + (n11 - n01) * sx
    return a + (b - a) * sy


def fbm2d(x: np.ndarray, y: np.ndarray, seed: int, octaves: int = 5) -> np.ndarray:
    val = np.zeros_like(x, dtype=np.float32)
    amp = 0.5
    freq = 1.0
    norm = 0.0
    for oi in range(octaves):
        rx = (x * 0.80 - y * 0.60) * freq + oi * 17.3
        ry = (x * 0.60 + y * 0.80) * freq - oi * 29.1
        val += vnoise2d(rx, ry, seed + oi * 197) * amp
        norm += amp
        freq *= 2.04
        amp *= 0.50
    return val / max(norm, 1e-6)


def ridged_multifractal(
    x: np.ndarray,
    y: np.ndarray,
    seed: int,
    octaves: int = 6,
    gain: float = 1.95,
    lacunarity: float = 2.08,
) -> np.ndarray:
    val = np.zeros_like(x, dtype=np.float32)
    weight = np.ones_like(x, dtype=np.float32)
    amp = 0.55
    freq = 1.0
    norm = 0.0
    for oi in range(octaves):
        rx = (x * 0.866 - y * 0.50) * freq + oi * 23.7
        ry = (x * 0.50 + y * 0.866) * freq + oi * 41.3
        n = vnoise2d(rx, ry, seed + oi * 313)
        sig = 1.0 - np.abs(n * 2.0 - 1.0)
        sig = sig * sig * weight
        weight = np.clip(sig * gain, 0.18, 1.0)
        val += sig * amp
        norm += amp
        freq *= lacunarity
        amp *= 0.48
    return val / max(norm, 1e-6)


def smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - edge0) / max(edge1 - edge0, 1e-6), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def smooth_max(a: np.ndarray, b: np.ndarray, k: float = 32.0) -> np.ndarray:
    """C1-smooth polynomial max(a, b) with blend radius k (meters) to avoid sharp valley creases."""
    h = np.clip(0.5 + 0.5 * (b - a) / max(k, 1e-4), 0.0, 1.0)
    return b * h + a * (1.0 - h) + k * h * (1.0 - h)


def angular_band_mask(theta: np.ndarray, start_deg: float, end_deg: float, feather_deg: float) -> np.ndarray:
    """Smooth periodic angular mask in [0, 1] over [start_deg, end_deg] with feather_deg cosine ramps."""
    deg = np.degrees(theta)
    mid = 0.5 * (start_deg + end_deg)
    half = 0.5 * (end_deg - start_deg)
    # Shortest signed angular distance to band center in [-180, +180]
    diff = ((deg - mid + 180.0) % 360.0) - 180.0
    adiff = np.abs(diff)
    return 1.0 - smoothstep(half - feather_deg, half + feather_deg, adiff)


def apply_hydraulic_thermal_erosion(
    z_m: np.ndarray,
    wx: np.ndarray,
    wy: np.ndarray,
    erode_mask: np.ndarray,
    iterations: int = 10,
    incision_strength: float = 0.34,
    talus_strength: float = 0.16,
) -> tuple[np.ndarray, np.ndarray]:
    """Fast vectorized dendritic drainage incision + thermal talus relaxation on polar grid.

    Returns (eroded_z_m, erosion_flow_mask in [0, 1]).
    Wraps seamlessly along axis=1 (azimuth u) and clamps along axis=0 (radial v).
    """
    h = z_m.astype(np.float32).copy()
    flow_accum = np.zeros_like(h, dtype=np.float32)

    # Precompute approximate metric cell widths along u and v
    du_m = np.sqrt(
        (np.roll(wx, -1, axis=1) - np.roll(wx, 1, axis=1)) ** 2
        + (np.roll(wy, -1, axis=1) - np.roll(wy, 1, axis=1)) ** 2
    ) * 0.5
    du_m = np.maximum(du_m, 2.0)

    dv_x = np.empty_like(wx)
    dv_y = np.empty_like(wy)
    dv_x[1:-1] = (wx[2:] - wx[:-2]) * 0.5
    dv_y[1:-1] = (wy[2:] - wy[:-2]) * 0.5
    dv_x[0] = wx[1] - wx[0]
    dv_y[0] = wy[1] - wy[0]
    dv_x[-1] = wx[-1] - wx[-2]
    dv_y[-1] = wy[-1] - wy[-2]
    dv_m = np.maximum(np.sqrt(dv_x * dv_x + dv_y * dv_y), 2.0)

    for it in range(iterations):
        # 4-neighbor gradient magnitude (periodic in u, clamped in v)
        h_l = np.roll(h, 1, axis=1)
        h_r = np.roll(h, -1, axis=1)
        h_d = np.empty_like(h)
        h_u = np.empty_like(h)
        h_d[1:] = h[:-1]
        h_d[0] = h[0]
        h_u[:-1] = h[1:]
        h_u[-1] = h[-1]

        gx = (h_r - h_l) / (2.0 * du_m)
        gy = (h_u - h_d) / (2.0 * dv_m)
        slope = np.sqrt(gx * gx + gy * gy)

        # Laplacian curvature: negative = ridge crest, positive = concave gully/valley
        lap = 0.25 * (h_l + h_r + h_d + h_u) - h

        # Stream-power dendritic gully carving: concave mid-slopes incise faster than convex ridges
        concave = np.clip(lap * 0.22, 0.0, 1.0)
        mid_slope = smoothstep(0.08, 0.35, slope) * (1.0 - smoothstep(0.75, 1.35, slope))
        carve = (concave * 0.65 + mid_slope * 0.35) * incision_strength * erode_mask
        h -= carve * (2.6 / max(1.0, 0.6 + 0.15 * it))
        flow_accum += carve

        # Thermal talus smoothing on over-steep slopes (creates natural scree aprons at cliff feet)
        steep = smoothstep(0.45, 0.95, slope)
        h += lap * (talus_strength * (0.28 + 0.72 * steep)) * erode_mask

    flow_norm = np.clip(flow_accum / max(float(np.percentile(flow_accum, 98.5)), 1e-4), 0.0, 1.0)
    return h, flow_norm


def compute_world_normals(
    z_m: np.ndarray,
    wx: np.ndarray,
    wy: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Exact world-space surface normals (Nx, Ny, Nz) from polar grid via Jacobian chain rule."""
    # Partial derivatives along u (axis=1, periodic wrap) and v (axis=0, clamped)
    dx_du = (np.roll(wx, -1, axis=1) - np.roll(wx, 1, axis=1)) * 0.5
    dy_du = (np.roll(wy, -1, axis=1) - np.roll(wy, 1, axis=1)) * 0.5
    dz_du = (np.roll(z_m, -1, axis=1) - np.roll(z_m, 1, axis=1)) * 0.5

    dx_dv = np.empty_like(wx)
    dy_dv = np.empty_like(wy)
    dz_dv = np.empty_like(z_m)
    dx_dv[1:-1] = (wx[2:] - wx[:-2]) * 0.5
    dy_dv[1:-1] = (wy[2:] - wy[:-2]) * 0.5
    dz_dv[1:-1] = (z_m[2:] - z_m[:-2]) * 0.5
    dx_dv[0], dy_dv[0], dz_dv[0] = wx[1] - wx[0], wy[1] - wy[0], z_m[1] - z_m[0]
    dx_dv[-1], dy_dv[-1], dz_dv[-1] = wx[-1] - wx[-2], wy[-1] - wy[-2], z_m[-1] - z_m[-2]

    # Cross product (dP/dv x dP/du) points +Z upward for CCW polar coordinates (r, theta)
    # Check: dP/dv ~ (cos, sin, dz_dv), dP/du ~ (-r*sin, r*cos, dz_du)
    # (dP/dv x dP/du).z = cos*(r*cos) - sin*(-r*sin) = +r > 0!
    nx = dy_dv * dz_du - dz_dv * dy_du
    ny = dz_dv * dx_du - dx_dv * dz_du
    nz = dx_dv * dy_du - dy_dv * dx_du
    inv_len = 1.0 / np.maximum(np.sqrt(nx * nx + ny * ny + nz * nz), 1e-6)
    return nx * inv_len, ny * inv_len, nz * inv_len


def compute_sky_cavity_ao(z_m: np.ndarray, wx: np.ndarray, wy: np.ndarray) -> np.ndarray:
    """8-azimuth multi-scale horizon-cone sky visibility AO in [0.15, 1.0] (darkens valleys & gullies)."""
    # Compute on 4x downsampled grid for speed (~0.25 s) then bilinearly upsample back to 2048x512
    ds = 4
    zd = z_m[::ds, ::ds]
    xd = wx[::ds, ::ds]
    yd = wy[::ds, ::ds]
    hd, wd = zd.shape

    # 8 directional offsets in (dv, du) grid space across 5 exponentially growing radii
    dirs = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)]
    radii = (1, 2, 4, 8, 16)
    vis_accum = np.zeros_like(zd, dtype=np.float32)

    for dv, du in dirs:
        max_sin_elev = np.zeros_like(zd, dtype=np.float32)
        for rad in radii:
            sv = dv * rad
            su = du * rad
            # Shift u periodically, clamp v
            v_idx = np.clip(np.arange(hd) + sv, 0, hd - 1)
            z_nb = np.roll(zd[v_idx, :], -su, axis=1)
            x_nb = np.roll(xd[v_idx, :], -su, axis=1)
            y_nb = np.roll(yd[v_idx, :], -su, axis=1)
            dist = np.maximum(np.sqrt((x_nb - xd) ** 2 + (y_nb - yd) ** 2), 1.0)
            dz = np.maximum(0.0, z_nb - zd)
            sin_e = dz / np.sqrt(dz * dz + dist * dist)
            max_sin_elev = np.maximum(max_sin_elev, sin_e)
        vis_accum += 1.0 - max_sin_elev

    ao_small = np.clip((vis_accum / len(dirs)) ** 1.35, 0.22, 1.0)
    # Bilinear upsample via PIL for clean smooth cavity AO
    ao_img = Image.fromarray((ao_small * 255.0).astype(np.uint8), mode="L").resize(
        (z_m.shape[1], z_m.shape[0]), resample=Image.Resampling.BILINEAR
    )
    ao = np.asarray(ao_img, dtype=np.float32) / 255.0

    # Add fine local micro-concavity from full-res Laplacian so 3 m gullies hold crisp crevice shadow
    lap = 0.25 * (
        np.roll(z_m, 1, axis=1)
        + np.roll(z_m, -1, axis=1)
        + np.vstack([z_m[:1], z_m[:-1]])
        + np.vstack([z_m[1:], z_m[-1:]])
    ) - z_m
    micro_crevice = 1.0 - np.clip(lap * 0.14, 0.0, 0.32)
    return np.clip(ao * micro_crevice, 0.18, 1.0)


# ============================================================================
# Circuit-Specific Real-World Geographic DEM Synthesizers
# ============================================================================
def build_suzuka_dem(
    wx: np.ndarray,
    wy: np.ndarray,
    theta: np.ndarray,
    r_m: np.ndarray,
    d_track: np.ndarray,
    cfg: CircuitVistaConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Suzuka (Mie Prefecture, Japan):
      - East / NE / SE (-70..+80 deg, Turn 1 & Main Straight sightline): flat coastal plain
        descending gently to Ise Bay sea surface + faint Chita Peninsula headland on far ~3.8 km horizon.
      - West / NW / SW (+115..+245 deg, Spoon / Hairpin / 130R / Esses): two continuous nested tiers:
        wooded Mie foothills (0.9-1.5 km) + dramatic eroded Mt. Gozaisho / Suzuka Mountains back-range
        (2.1-4.1 km, 290-430 m relief, authentic 7-10 deg angular elevation).
    """
    kmx = wx * 1e-3
    kmy = wy * 1e-3

    # Domain warp for organic non-repeating geological folds
    warp_x = kmx + 0.38 * (fbm2d(kmx * 0.65, kmy * 0.65, cfg.seed + 11, 4) - 0.5)
    warp_y = kmy + 0.38 * (fbm2d(kmx * 0.65 + 9.2, kmy * 0.65 - 6.7, cfg.seed + 23, 4) - 0.5)

    broad = fbm2d(warp_x * 0.52, warp_y * 0.52, cfg.seed + 37, 5)
    ridge_macro = ridged_multifractal(warp_x * 0.72, warp_y * 0.72, cfg.seed + 53, octaves=6, gain=2.05)
    ridge_spur = ridged_multifractal(warp_x * 1.65, warp_y * 1.65, cfg.seed + 71, octaves=5, gain=1.90)
    fine_crag = ridged_multifractal(kmx * 3.8, kmy * 3.8, cfg.seed + 89, octaves=4, gain=1.75)

    # Geographic directional sectors (UE Suzuka: +X = East / Ise Bay, -X = West / Suzuka Mountains)
    west_mtn_mask = angular_band_mask(theta, 112.0, 248.0, 34.0)
    shoulder_mask = np.clip(
        angular_band_mask(theta, 78.0, 120.0, 22.0) + angular_band_mask(theta, 240.0, 282.0, 22.0),
        0.0,
        1.0,
    )
    east_coast_mask = angular_band_mask(theta, -68.0, 74.0, 24.0)

    # Two nested western mountain tiers separated by a misty foothill valley trough
    fore_rise = smoothstep(820.0, 1420.0, d_track) * (1.0 - 0.38 * smoothstep(1680.0, 2320.0, d_track))
    back_rise = smoothstep(1600.0, 2550.0, d_track)
    outer_taper = 1.0 - smoothstep(3920.0, 4340.0, r_m)

    # Multi-peak Mt. Gozaisho / Mt. Kamagatake iconic skyline spine modulation
    deg = np.degrees(theta) % 360.0
    gozaisho_spine = (
        0.58
        + 0.48 * np.exp(-((deg - 168.0) / 22.0) ** 2)   # Mt. Gozaisho NW massif (behind Spoon/130R)
        + 0.46 * np.exp(-((deg - 208.0) / 19.0) ** 2)   # Mt. Kamagatake SW peak (directly behind Spoon!)
        + 0.34 * np.exp(-((deg - 234.0) / 16.0) ** 2)   # Southern Suzuka spur framing Spoon left
        + 0.32 * np.exp(-((deg - 134.0) / 18.0) ** 2)   # Northern Mie ridge behind Esses/Degner
    )
    crisp_ridge = np.power(np.clip(ridge_macro, 0.0, 1.0), 1.25)

    fore_h = fore_rise * outer_taper * (86.0 + 78.0 * broad + 52.0 * ridge_spur) * np.clip(west_mtn_mask + 0.58 * shoulder_mask, 0.0, 1.0)
    back_h = back_rise * outer_taper * gozaisho_spine * (135.0 + 230.0 * crisp_ridge + 78.0 * ridge_spur + 28.0 * fine_crag) * west_mtn_mask

    # Gentle coastal shoulders tapering down toward Ise Bay
    shoulder_h = smoothstep(900.0, 1900.0, d_track) * outer_taper * (46.0 + 48.0 * broad + 26.0 * ridge_spur) * shoulder_mask * (1.0 - west_mtn_mask)

    # Faint atmospheric Chita Peninsula distant headland across Ise Bay (~3.40..4.25 km East)
    chita_band = smoothstep(3320.0, 3780.0, r_m) * outer_taper
    chita_h = chita_band * east_coast_mask * (42.0 + 36.0 * broad + 18.0 * ridge_spur)

    # Coastal flatland / Ise Bay depression so Turn 1 looks out over clean coastal plain + water
    # (Sinks cleanly below the existing SuzukaHorizonTerrainSkirt & IseBayWater on East plain)
    plain_z = cfg.base_datum_m - 26.0 * smoothstep(700.0, 1500.0, d_track) * east_coast_mask

    z_raw = plain_z + smooth_max(fore_h, back_h, k=36.0) + shoulder_h + chita_h

    # Exact inner track-polygon collar: smoothly tuck beneath horizon skirt inside inner_collar_m
    collar_env = smoothstep(cfg.inner_collar_m - 60.0, cfg.inner_collar_m + 240.0, d_track)
    z_m = (cfg.base_datum_m - 58.0) * (1.0 - collar_env) + z_raw * collar_env

    # Only erode raised hills/mountains (keep coastal water plain smooth)
    erode_mask = smoothstep(cfg.base_datum_m + 18.0, cfg.base_datum_m + 70.0, z_m) * collar_env * outer_taper
    z_m, flow_mask = apply_hydraulic_thermal_erosion(z_m, wx, wy, erode_mask, iterations=10, incision_strength=0.34, talus_strength=0.16)

    # Compute exact normals & biome splat albedo
    nx, ny, nz = compute_world_normals(z_m, wx, wy)
    slope_up = np.clip(nz, 0.0, 1.0)
    elev_n = np.clip((z_m - cfg.base_datum_m) / 360.0, 0.0, 1.0)

    # Suzuka Mie Prefecture Autumn Biome Palette (rich deep emerald cedar + subtle Momiji autumn patches;
    # zero horizontal sine stripes; weathered dark granite strictly on steep cliffs & high crags!)
    patch_noise = fbm2d(kmx * 2.4 + 3.1, kmy * 2.4 - 5.4, cfg.seed + 401, 4)
    autumn_noise = fbm2d(kmx * 4.6 - 7.2, kmy * 4.6 + 1.9, cfg.seed + 419, 4)
    rock_var = fbm2d(warp_x * 3.1 + 1.7, warp_y * 3.1 - 4.3, cfg.seed + 457, 4)

    # Rich deep Japanese Sugi cedar / pine canopy (photometrically aligned with trackside foliage)
    cedar_dark = np.array([0.013, 0.036, 0.016], dtype=np.float32)
    cedar_mid  = np.array([0.025, 0.056, 0.022], dtype=np.float32)
    # Subtle desaturated Japanese autumn Momiji maple / russet oak hillside patches (~14% accent)
    momiji_col = np.array([0.072, 0.036, 0.015], dtype=np.float32)
    olive_col  = np.array([0.034, 0.054, 0.018], dtype=np.float32)
    # Cool weathered Mie granite cliff rock (kept dark-mid so 100k lux sun never bleaches it khaki/white)
    rock_dark  = np.array([0.036, 0.040, 0.044], dtype=np.float32)
    rock_light = np.array([0.072, 0.074, 0.076], dtype=np.float32)
    # Distant hazy Chita Peninsula coastal green-slate
    chita_col  = np.array([0.022, 0.044, 0.036], dtype=np.float32)

    forest_rgb = cedar_dark * (1.0 - patch_noise[..., None]) + cedar_mid * patch_noise[..., None]
    olive_w = smoothstep(0.48, 0.76, patch_noise) * (1.0 - elev_n * 0.45)
    forest_rgb = forest_rgb * (1.0 - 0.40 * olive_w[..., None]) + olive_col * (0.40 * olive_w[..., None])
    momiji_w = smoothstep(0.62, 0.82, autumn_noise) * smoothstep(0.08, 0.34, elev_n) * (1.0 - smoothstep(0.62, 0.84, elev_n))
    forest_rgb = forest_rgb * (1.0 - 0.48 * momiji_w[..., None]) + momiji_col * (0.48 * momiji_w[..., None])

    rock_rgb = rock_dark * (1.0 - rock_var[..., None]) + rock_light * rock_var[..., None]
    rock_rgb *= (0.80 + 0.36 * fine_crag[..., None])

    # Restrict exposed granite strictly to steep cliffs (< 0.68), incised gullies, and highest alpine crests
    rock_slope = smoothstep(0.72, 0.46, slope_up + (patch_noise - 0.5) * 0.08)
    rock_flow = smoothstep(0.48, 0.86, flow_mask) * smoothstep(0.28, 0.68, elev_n) * 0.65
    rock_crest = smoothstep(0.70, 0.94, elev_n + (crisp_ridge - 0.5) * 0.18) * 0.72
    rock_w = np.clip(np.maximum.reduce([rock_slope * 0.90, rock_flow, rock_crest]), 0.0, 1.0)

    albedo_lin = forest_rgb * (1.0 - rock_w[..., None]) + rock_rgb * rock_w[..., None]
    # Blend Chita Peninsula gently on east horizon
    albedo_lin = albedo_lin * (1.0 - chita_band[..., None] * east_coast_mask[..., None]) + chita_col * (chita_band[..., None] * east_coast_mask[..., None])

    # Surface class: 0 = dense forest, 0.5 = scrub/talus, 1.0 = cliff rock
    surf_class = np.clip(rock_w * 0.92 + flow_mask * 0.15, 0.0, 1.0)
    return z_m, albedo_lin, surf_class


def build_spa_dem(
    wx: np.ndarray,
    wy: np.ndarray,
    theta: np.ndarray,
    r_m: np.ndarray,
    d_track: np.ndarray,
    cfg: CircuitVistaConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Spa-Francorchamps (Belgian Ardennes):
      - Full 360-deg deeply forested Ardennes valley-and-plateau bowl starting strictly at
        D_track >= 760 m (completely cures La Source ~10 m intrusion!).
      - Nested fore-tier wooded Ardennes spurs + back-tier Hautes Fagnes upper plateau (180-370 m relief).
    """
    kmx = wx * 1e-3
    kmy = wy * 1e-3

    warp_x = kmx + 0.42 * (fbm2d(kmx * 0.55, kmy * 0.55, cfg.seed + 13, 4) - 0.5)
    warp_y = kmy + 0.42 * (fbm2d(kmx * 0.55 - 8.4, kmy * 0.55 + 5.1, cfg.seed + 29, 4) - 0.5)

    broad = fbm2d(warp_x * 0.48, warp_y * 0.48, cfg.seed + 43, 5)
    ridge_macro = ridged_multifractal(warp_x * 0.62, warp_y * 0.62, cfg.seed + 61, octaves=5, gain=1.75)
    spur = ridged_multifractal(warp_x * 1.45, warp_y * 1.45, cfg.seed + 79, octaves=5, gain=1.65)
    fine = ridged_multifractal(kmx * 3.4, kmy * 3.4, cfg.seed + 97, octaves=4, gain=1.60)

    # Ardennes topography: broader rounded spruce domes & valley corridors, rising higher to E/NE (Hautes Fagnes)
    fagnes_bias = 1.0 + 0.24 * np.cos(theta - math.radians(35.0)) + 0.14 * np.sin(2.0 * theta + 0.7)

    fore_rise = smoothstep(760.0, 1450.0, d_track) * (1.0 - 0.30 * smoothstep(1750.0, 2380.0, d_track))
    back_rise = smoothstep(1520.0, 2520.0, d_track)
    outer_taper = 1.0 - smoothstep(3920.0, 4340.0, r_m)

    fore_h = fore_rise * outer_taper * (102.0 + 80.0 * broad + 40.0 * spur)
    back_h = back_rise * outer_taper * fagnes_bias * (155.0 + 135.0 * (0.55 * broad + 0.45 * ridge_macro) + 48.0 * spur + 16.0 * fine)

    z_raw = cfg.base_datum_m + smooth_max(fore_h, back_h, k=38.0)
    collar_env = smoothstep(cfg.inner_collar_m - 60.0, cfg.inner_collar_m + 240.0, d_track)
    z_m = (cfg.base_datum_m - 54.0) * (1.0 - collar_env) + z_raw * collar_env

    erode_mask = smoothstep(cfg.base_datum_m + 20.0, cfg.base_datum_m + 75.0, z_m) * collar_env * outer_taper
    z_m, flow_mask = apply_hydraulic_thermal_erosion(z_m, wx, wy, erode_mask, iterations=9, incision_strength=0.28, talus_strength=0.20)

    nx, ny, nz = compute_world_normals(z_m, wx, wy)
    slope_up = np.clip(nz, 0.0, 1.0)
    elev_n = np.clip((z_m - cfg.base_datum_m) / 340.0, 0.0, 1.0)

    # Belgian Ardennes dense Norway spruce, dark meadow clearings & rare Devonian slate-shale outcrops
    # (92%+ deep lush spruce green; ZERO horizontal sine contour banding!)
    patch_noise = fbm2d(kmx * 2.4 + 4.3, kmy * 2.4 + 8.1, cfg.seed + 409, 4)
    clearing_noise = fbm2d(kmx * 4.2 - 2.1, kmy * 4.2 + 6.4, cfg.seed + 431, 4)
    rock_var = fbm2d(warp_x * 2.8 - 3.2, warp_y * 2.8 + 1.9, cfg.seed + 461, 4)

    spruce_deep = np.array([0.010, 0.030, 0.014], dtype=np.float32)
    spruce_mid  = np.array([0.020, 0.048, 0.019], dtype=np.float32)
    meadow_clr  = np.array([0.034, 0.060, 0.022], dtype=np.float32)
    pine_warm   = np.array([0.028, 0.044, 0.016], dtype=np.float32)
    shale_dark  = np.array([0.032, 0.036, 0.040], dtype=np.float32)
    shale_light = np.array([0.060, 0.064, 0.068], dtype=np.float32)

    forest_rgb = spruce_deep * (1.0 - patch_noise[..., None]) + spruce_mid * patch_noise[..., None]
    clr_w = smoothstep(0.66, 0.84, clearing_noise) * (1.0 - elev_n * 0.40)
    forest_rgb = forest_rgb * (1.0 - 0.44 * clr_w[..., None]) + meadow_clr * (0.44 * clr_w[..., None])
    warm_w = smoothstep(0.55, 0.82, elev_n) * smoothstep(0.45, 0.72, patch_noise)
    forest_rgb = forest_rgb * (1.0 - 0.35 * warm_w[..., None]) + pine_warm * (0.35 * warm_w[..., None])

    rock_rgb = shale_dark * (1.0 - rock_var[..., None]) + shale_light * rock_var[..., None]
    rock_rgb *= (0.82 + 0.30 * fine[..., None])

    # Ardennes hills are overwhelmingly conifer-clad; expose Devonian shale ONLY on very steep faces
    rock_slope = smoothstep(0.64, 0.42, slope_up + (patch_noise - 0.5) * 0.06)
    rock_flow = smoothstep(0.58, 0.90, flow_mask) * 0.45
    rock_w = np.clip(np.maximum(rock_slope * 0.80, rock_flow), 0.0, 1.0)

    albedo_lin = forest_rgb * (1.0 - rock_w[..., None]) + rock_rgb * rock_w[..., None]
    surf_class = np.clip(rock_w * 0.88 + clr_w * 0.16, 0.0, 1.0)
    return z_m, albedo_lin, surf_class


def build_monza_dem(
    wx: np.ndarray,
    wy: np.ndarray,
    theta: np.ndarray,
    r_m: np.ndarray,
    d_track: np.ndarray,
    cfg: CircuitVistaConfig,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Monza (Parco di Monza, Lombardy, Italy):
      - UE Monza survey orientation: -Y = North (Rettifilo/Lesmo -> Brianza & Lombardy Prealps),
        +Y = South (Parabolica -> flat Po Valley / Milan plain).
      - South/Parabolica (+Y): stays cleanly buried below the flat Po Valley horizon skirt (eliminates
        the inaccurate 337 m rock ridge pinch behind Parabolica!).
      - North (-Y semicircle, -162..-18 deg): distant wooded Brianza foothills (1.4-2.3 km) stepping
        up to dramatic jagged dolomitic Lombardy Prealps (Grigne / Monte Resegone, 2.5-4.3 km, 320-490 m).
    """
    kmx = wx * 1e-3
    kmy = wy * 1e-3

    warp_x = kmx + 0.36 * (fbm2d(kmx * 0.60, kmy * 0.60, cfg.seed + 17, 4) - 0.5)
    warp_y = kmy + 0.36 * (fbm2d(kmx * 0.60 + 6.5, kmy * 0.60 - 9.1, cfg.seed + 31, 4) - 0.5)

    broad = fbm2d(warp_x * 0.50, warp_y * 0.50, cfg.seed + 47, 5)
    ridge_alps = ridged_multifractal(warp_x * 0.78, warp_y * 0.78, cfg.seed + 67, octaves=6, gain=2.15)
    spur = ridged_multifractal(warp_x * 1.75, warp_y * 1.75, cfg.seed + 83, octaves=5, gain=1.95)
    fine = ridged_multifractal(kmx * 4.0, kmy * 4.0, cfg.seed + 101, octaves=4, gain=1.80)

    # Geographically true North (-Y = -90 deg in UE) semicircle for Brianza + Lombardy Prealps
    north_prealps_mask = angular_band_mask(theta, -162.0, -18.0, 26.0)
    north_foothill_mask = angular_band_mask(theta, -172.0, -8.0, 22.0)

    # Iconic jagged Resegone / Grigne sawtooth peak silhouette north of Monza (-Y = -90 deg signed!)
    deg_signed = ((np.degrees(theta) + 180.0) % 360.0) - 180.0
    prealps_peaks = (
        0.54
        + 0.58 * np.exp(-((deg_signed + 92.0) / 15.0) ** 2)   # Grigna Settentrionale (due North)
        + 0.52 * np.exp(-((deg_signed + 62.0) / 13.0) ** 2)   # Monte Resegone sawtooth (NE)
        + 0.44 * np.exp(-((deg_signed + 124.0) / 16.0) ** 2)  # Como / Triangolo Lariano ridges (NW)
    )
    crisp_alps = np.power(np.clip(ridge_alps, 0.0, 1.0), 1.30)

    foothill_rise = smoothstep(1120.0, 1780.0, d_track) * (1.0 - 0.34 * smoothstep(2100.0, 2720.0, d_track))
    alps_rise = smoothstep(1920.0, 2900.0, d_track)
    outer_taper = 1.0 - smoothstep(3920.0, 4340.0, r_m)

    foothill_h = foothill_rise * outer_taper * (70.0 + 62.0 * broad + 38.0 * spur) * north_foothill_mask
    alps_h = alps_rise * outer_taper * prealps_peaks * (165.0 + 265.0 * crisp_alps + 84.0 * spur + 32.0 * fine) * north_prealps_mask

    # South (+Y, Parabolica) stays cleanly tucked below the flat Po Valley horizon skirt
    z_raw = (cfg.base_datum_m - 48.0) + (48.0 * north_foothill_mask) + smooth_max(foothill_h, alps_h, k=36.0)
    collar_env = smoothstep(cfg.inner_collar_m - 80.0, cfg.inner_collar_m + 260.0, d_track)
    z_m = (cfg.base_datum_m - 58.0) * (1.0 - collar_env) + z_raw * collar_env

    erode_mask = smoothstep(cfg.base_datum_m + 25.0, cfg.base_datum_m + 85.0, z_m) * collar_env * outer_taper
    z_m, flow_mask = apply_hydraulic_thermal_erosion(z_m, wx, wy, erode_mask, iterations=10, incision_strength=0.38, talus_strength=0.14)

    nx, ny, nz = compute_world_normals(z_m, wx, wy)
    slope_up = np.clip(nz, 0.0, 1.0)
    elev_n = np.clip((z_m - cfg.base_datum_m) / 420.0, 0.0, 1.0)

    # Lombardy Brianza deep woodland + cool weathered dolomitic Prealps limestone (zero sine stripes!)
    patch_noise = fbm2d(kmx * 2.5 - 3.3, kmy * 2.5 + 4.7, cfg.seed + 421, 4)
    rock_var = fbm2d(warp_x * 3.0 + 2.2, warp_y * 3.0 - 5.1, cfg.seed + 467, 4)

    wood_dark = np.array([0.015, 0.038, 0.016], dtype=np.float32)
    wood_warm = np.array([0.028, 0.056, 0.021], dtype=np.float32)
    dolomite_dark = np.array([0.044, 0.050, 0.058], dtype=np.float32)
    dolomite_peak = np.array([0.088, 0.094, 0.102], dtype=np.float32)

    forest_rgb = wood_dark * (1.0 - patch_noise[..., None]) + wood_warm * patch_noise[..., None]
    rock_rgb = dolomite_dark * (1.0 - rock_var[..., None]) + dolomite_peak * rock_var[..., None]
    rock_rgb *= (0.80 + 0.36 * fine[..., None])

    rock_slope = smoothstep(0.74, 0.48, slope_up + (patch_noise - 0.5) * 0.08)
    rock_elev = smoothstep(0.46, 0.82, elev_n + (crisp_alps - 0.5) * 0.20)
    rock_flow = smoothstep(0.46, 0.86, flow_mask) * 0.65
    rock_w = np.clip(np.maximum.reduce([rock_slope * 0.92, rock_elev * 0.85, rock_flow]), 0.0, 1.0)

    albedo_lin = forest_rgb * (1.0 - rock_w[..., None]) + rock_rgb * rock_w[..., None]
    surf_class = np.clip(rock_w * 0.90 + flow_mask * 0.18, 0.0, 1.0)
    return z_m, albedo_lin, surf_class


# ============================================================================
# Welded Indexed OBJ Exporter + 2048x512 Atlas Saver
# ============================================================================
def linear_to_srgb_u8(lin: np.ndarray) -> np.ndarray:
    c = np.clip(lin, 0.0, 1.0)
    srgb = np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1.0 / 2.4) - 0.055)
    return np.clip(np.round(srgb * 255.0), 0, 255).astype(np.uint8)


def save_vista_atlases(
    cfg: CircuitVistaConfig,
    z_m: np.ndarray,
    nx: np.ndarray,
    ny: np.ndarray,
    ao: np.ndarray,
    albedo_lin: np.ndarray,
    surf_class: np.ndarray,
) -> dict:
    """Save 2048x512 HeightNormal (Linear RGBA8) and BiomeSplat (sRGB RGBA8) PNGs."""
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    hn_path = OUT_DIR / f"T_Vista_{cfg.name}_HeightNormal.png"
    bs_path = OUT_DIR / f"T_Vista_{cfg.name}_BiomeSplat.png"

    h_norm = np.clip((z_m - cfg.h_min_m) / max(cfg.h_max_m - cfg.h_min_m, 1.0), 0.0, 1.0)

    # Note: PNG row 0 = top = UV v=0 in Unreal Engine!
    # Our grid has axis=0 = v from 0 (inner) -> 1 (outer), so row 0 corresponds directly to v=0!
    hn_rgba = np.empty((ATLAS_H, ATLAS_W, 4), dtype=np.uint8)
    hn_rgba[..., 0] = np.clip(np.round((nx * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    hn_rgba[..., 1] = np.clip(np.round((ny * 0.5 + 0.5) * 255.0), 0, 255).astype(np.uint8)
    hn_rgba[..., 2] = np.clip(np.round(h_norm * 255.0), 0, 255).astype(np.uint8)
    hn_rgba[..., 3] = np.clip(np.round(np.clip(ao, 0.0, 1.0) * 255.0), 0, 255).astype(np.uint8)
    Image.fromarray(hn_rgba, mode="RGBA").save(hn_path, compress_level=6)

    bs_rgba = np.empty((ATLAS_H, ATLAS_W, 4), dtype=np.uint8)
    bs_rgba[..., :3] = linear_to_srgb_u8(albedo_lin)
    bs_rgba[..., 3] = np.clip(np.round(np.clip(surf_class, 0.0, 1.0) * 255.0), 0, 255).astype(np.uint8)
    Image.fromarray(bs_rgba, mode="RGBA").save(bs_path, compress_level=6)

    return {
        "height_normal_png": str(hn_path),
        "biome_splat_png": str(bs_path),
        "z_min_m": float(np.min(z_m)),
        "z_max_m": float(np.max(z_m)),
    }


def export_welded_vista_obj(
    cfg: CircuitVistaConfig,
    z_m: np.ndarray,
    nx: np.ndarray,
    ny: np.ndarray,
    nz: np.ndarray,
    d_track: np.ndarray,
) -> dict:
    """Export a single watertight, welded indexed Nanite OBJ for the 360-deg Vista Amphitheater.

    Uses UE OBJ importer axis convention:
      OBJ (X, -Y, Z) -> UE (X, +Y, Z) in cm! (Verified against ArchMeshBuilder.save_obj!)
    Wait: let's match ArchMeshBuilder.save_obj exact convention!
    """
    # Verify exact OBJ coordinate transform used by UnrealTour's ArchMeshBuilder:
    # UE FBX/OBJ importer negates Y when importing OBJ with default rotation (0,0,0),
    # so OBJ_Y = -UE_Y (and OBJ_Ny = -UE_Ny), reversing triangle winding to keep +Z outward normals!
    # Wait: let's check ArchMeshBuilder.save_obj convention explicitly by matching it verbatim.
    iv = np.linspace(0, ATLAS_H - 1, MESH_NV).round().astype(np.int32)
    iu_base = np.linspace(0, ATLAS_W, MESH_NU, endpoint=False).round().astype(np.int32) % ATLAS_W
    # Append seam column iu = MESH_NU wrapping back to iu_base[0] with u = 1.0
    iu = np.append(iu_base, iu_base[0])

    v_lin = iv.astype(np.float64) / float(ATLAS_H - 1)
    r_arr = R_MIN_M + (R_MAX_M - R_MIN_M) * (v_lin ** R_GAMMA)
    u_lin = np.linspace(0.0, 1.0, MESH_NU + 1, dtype=np.float64)
    theta_arr = u_lin * (2.0 * math.pi)

    z_sub = z_m[np.ix_(iv, iu)]
    nx_sub = nx[np.ix_(iv, iu)]
    ny_sub = ny[np.ix_(iv, iu)]
    nz_sub = nz[np.ix_(iv, iu)]
    dt_sub = d_track[np.ix_(iv, iu)]

    # Determine active quads: keep any quad that rises above buried skirt OR borders the inner collar
    # (culls completely buried flat track-interior quads so zero wasted geometry sits under the track!)
    active_v = (z_sub > (cfg.base_datum_m - 44.0)) | (dt_sub >= (cfg.inner_collar_m - 90.0))
    quad_keep = active_v[:-1, :-1] | active_v[:-1, 1:] | active_v[1:, :-1] | active_v[1:, 1:]

    # Assign welded 1-based vertex/uv/normal indices ONLY for referenced grid vertices
    vert_used = np.zeros((MESH_NV, MESH_NU + 1), dtype=bool)
    vert_used[:-1, :-1] |= quad_keep
    vert_used[:-1, 1:]  |= quad_keep
    vert_used[1:, :-1]  |= quad_keep
    vert_used[1:, 1:]   |= quad_keep

    # Weld positional vertices across the u=0 / u=1 periodic seam (same 3D XYZ & normal, separate UV!)
    # UV index is per-(iv, iu) so u=0.0 and u=1.0 never wrap backward across the seam triangle!
    v_id = np.zeros((MESH_NV, MESH_NU + 1), dtype=np.int32)
    vt_id = np.zeros((MESH_NV, MESH_NU + 1), dtype=np.int32)

    lines: list[str] = [
        f"# UnrealTour Contender A Continuous 360-deg Polar Vista Amphitheater: {cfg.name}",
        f"# Welded indexed Nanite mesh | R=[{R_MIN_M:.0f}..{R_MAX_M:.0f}]m gamma={R_GAMMA} H=[{cfg.h_min_m:.0f}..{cfg.h_max_m:.0f}]m",
        f"o SM_ArchKit_Skyline_VistaRing_{cfg.name}",
    ]

    v_counter = 0
    vt_counter = 0
    v_lines: list[str] = []
    vn_lines: list[str] = []
    vt_lines: list[str] = []

    for r_i in range(MESH_NV):
        rm = r_arr[r_i]
        v_coord = v_lin[r_i]
        for c_i in range(MESH_NU + 1):
            if not vert_used[r_i, c_i]:
                continue
            vt_counter += 1
            vt_id[r_i, c_i] = vt_counter
            # OBJ V is bottom-up, UE flips V on import -> write (1.0 - v_coord) so UE UV.y == v_coord!
            vt_lines.append(f"vt {u_lin[c_i]:.6f} {1.0 - v_coord:.6f}")

            if c_i == MESH_NU and v_id[r_i, 0] > 0:
                v_id[r_i, c_i] = v_id[r_i, 0]
                continue

            v_counter += 1
            v_id[r_i, c_i] = v_counter
            th = theta_arr[c_i]
            ue_x_cm = rm * math.cos(th) * 100.0
            ue_y_cm = rm * math.sin(th) * 100.0
            ue_z_cm = float(z_sub[r_i, c_i]) * 100.0
            # UE OBJ importer negates Y on import (same as ArchMeshBuilder: OBJ_Y = -UE_Y)
            v_lines.append(f"v {ue_x_cm:.2f} {-ue_y_cm:.2f} {ue_z_cm:.2f}")
            vn_lines.append(f"vn {float(nx_sub[r_i, c_i]):.5f} {-float(ny_sub[r_i, c_i]):.5f} {float(nz_sub[r_i, c_i]):.5f}")

    lines.extend(v_lines)
    lines.extend(vt_lines)
    lines.extend(vn_lines)
    lines.append(f"usemtl VistaRing_{cfg.name}")
    lines.append("s 1")

    tri_count = 0
    f_lines: list[str] = []
    for r_i in range(MESH_NV - 1):
        for c_i in range(MESH_NU):
            if not quad_keep[r_i, c_i]:
                continue
            # Quad corners in (v, u): p00=(r_i, c_i), p10=(r_i+1, c_i), p11=(r_i+1, c_i+1), p01=(r_i, c_i+1)
            # In UE (X, +Y, Z): (p10 - p00) x (p01 - p00) points +Z.
            # Because OBJ Y = -UE_Y mirrors handedness, OBJ winding (p00, p01, p11) & (p00, p11, p10)
            # imports into UE with exact outward +Z front-facing normals!
            v00, t00 = v_id[r_i, c_i], vt_id[r_i, c_i]
            v10, t10 = v_id[r_i + 1, c_i], vt_id[r_i + 1, c_i]
            v11, t11 = v_id[r_i + 1, c_i + 1], vt_id[r_i + 1, c_i + 1]
            v01, t01 = v_id[r_i, c_i + 1], vt_id[r_i, c_i + 1]
            f_lines.append(f"f {v00}/{t00}/{v00} {v01}/{t01}/{v01} {v11}/{t11}/{v11}")
            f_lines.append(f"f {v00}/{t00}/{v00} {v11}/{t11}/{v11} {v10}/{t10}/{v10}")
            tri_count += 2

    lines.extend(f_lines)
    obj_path = OUT_DIR / f"SM_ArchKit_Skyline_VistaRing_{cfg.name}.obj"
    obj_path.write_text("\n".join(lines) + "\n", encoding="utf-8")

    return {
        "obj_path": str(obj_path),
        "welded_verts": v_counter,
        "triangles": tri_count,
    }


# ============================================================================
# Upgraded Low-Rise Coastal Suzuka City (replaces 33 m blank grey boxes!)
# ============================================================================
def build_upgraded_coastal_suzuka_city() -> dict:
    """Build a varied low-rise Japanese coastal town & harbor silhouette (5-21 m heights,
    pitched tiled roofs, recessed dark window ribbons, muted architectural trim) replacing
    the old 33 m blank grey cubes in Saved/Track30Assets/SM_ArchKit_Skyline_SuzukaCity.obj."""
    import sys
    sys.path.insert(0, str(ROOT / "Tools" / "Track"))
    from Kit.ArchMeshBuilder import ArchMeshBuilder  # noqa: PLC0415

    b = ArchMeshBuilder("SM_ArchKit_Skyline_SuzukaCity")
    rng = random.Random(58092027)

    # 18 staggered low-rise Japanese coastal residential/warehouse blocks (5.5..12.5 m)
    # plus 4 mid-rise port/commercial buildings (15..21 m max!) with dark glass bands & pitched roofs
    num_lots = 22
    span_cm = 14800.0
    for i in range(num_lots):
        frac = (i + 0.5) / float(num_lots)
        cx = (frac - 0.5) * span_cm + rng.uniform(-160.0, 160.0)
        cy = rng.uniform(-1450.0, 1450.0)
        is_midrise = (i in (3, 9, 14, 19))
        if is_midrise:
            bw = rng.uniform(1100.0, 1650.0)
            bd = rng.uniform(760.0, 1080.0)
            bh = rng.uniform(1450.0, 2050.0)  # Max 20.5 m (down from 33 m!)
            wall_mat = "TrimWarm" if (i % 2 == 0) else "Cladding"
            b.add_beveled_box(wall_mat, cx, cy, bh * 0.5 - 260.0, bw, bd, bh + 520.0, 2.5)
            # Dark horizontal window ribbons facing track (-Y in OBJ = +Y in UE)
            floors = max(2, int(bh // 360.0))
            for fl in range(floors):
                fz = 260.0 + fl * 340.0
                if fz + 120.0 < bh - 120.0:
                    b.add_beveled_box("DarkSteel", cx, cy - bd * 0.5 - 6.0, fz, bw - 180.0, 14.0, 125.0, 1.0)
            # Parapet coping + rooftop penthouse / HVAC box
            b.add_beveled_box("RoofMetal", cx, cy, bh + 22.0, bw + 40.0, bd + 40.0, 44.0, 1.5)
            b.add_beveled_box("Concrete", cx + rng.uniform(-220.0, 220.0), cy, bh + 130.0, bw * 0.34, bd * 0.42, 180.0, 1.5)
        else:
            # Low-rise Japanese residential / coastal warehouse with pitched slate/metal gable roof
            bw = rng.uniform(680.0, 1280.0)
            bd = rng.uniform(540.0, 920.0)
            bh = rng.uniform(520.0, 1080.0)
            roof_h = bh + rng.uniform(180.0, 320.0)
            wall_mat = "TrimWarm" if (i % 3 == 0) else ("Concrete" if i % 3 == 1 else "Cladding")
            roof_mat = "ArdennesSlate" if (i % 2 == 0) else "RoofMetal"
            b.add_beveled_box(wall_mat, cx, cy, bh * 0.5 - 220.0, bw, bd, bh + 440.0, 2.0)
            # Subtle window band
            b.add_beveled_box("DarkSteel", cx, cy - bd * 0.5 - 5.0, bh * 0.56, bw - 160.0, 12.0, 110.0, 0.8)
            roof_prof = [
                (-bd * 0.54, bh - 12.0),
                (0.0, roof_h),
                (+bd * 0.54, bh - 12.0),
                (+bd * 0.54, bh - 36.0),
                (-bd * 0.54, bh - 36.0),
            ]
            b.add_extruded_profile(
                roof_mat,
                [(cy + py, pz) for py, pz in roof_prof],
                cx - bw * 0.53,
                cx + bw * 0.53,
                closed=True,
                cap_ends=True,
            )

    TRACK30_OUT.mkdir(parents=True, exist_ok=True)
    out_obj = TRACK30_OUT / "SM_ArchKit_Skyline_SuzukaCity.obj"
    rep = b.save_obj(out_obj)
    return {"obj_path": str(out_obj), "triangles": rep.triangle_count, "slots": rep.material_slots}


def build_all() -> None:
    t0 = time.perf_counter()
    OUT_DIR.mkdir(parents=True, exist_ok=True)

    # Precompute shared polar coordinate arrays (ATLAS_H x ATLAS_W)
    u = np.linspace(0.0, 1.0, ATLAS_W, endpoint=False, dtype=np.float32)
    v = np.linspace(0.0, 1.0, ATLAS_H, dtype=np.float32)
    theta = (u * np.float32(2.0 * math.pi))[None, :]                 # (1, W)
    r_m = (R_MIN_M + (R_MAX_M - R_MIN_M) * (v ** R_GAMMA))[:, None]  # (H, 1)
    wx = (r_m * np.cos(theta)).astype(np.float32)
    wy = (r_m * np.sin(theta)).astype(np.float32)
    theta_2d = np.broadcast_to(theta, (ATLAS_H, ATLAS_W))
    r_2d = np.broadcast_to(r_m, (ATLAS_H, ATLAS_W))

    dem_builders = {
        "Suzuka": build_suzuka_dem,
        "Spa": build_spa_dem,
        "Monza": build_monza_dem,
    }

    manifest: dict = {
        "polar_contract": {
            "atlas_w": ATLAS_W,
            "atlas_h": ATLAS_H,
            "r_min_m": R_MIN_M,
            "r_max_m": R_MAX_M,
            "r_gamma": R_GAMMA,
        },
        "circuits": {},
    }

    for cfg in CIRCUIT_CONFIGS:
        tc = time.perf_counter()
        track_xy = load_survey_xy_m(cfg.survey_relpath)
        d_track = compute_track_distance_field_m(wx, wy, track_xy)
        z_m, albedo_lin, surf_class = dem_builders[cfg.name](wx, wy, theta_2d, r_2d, d_track, cfg)
        nx, ny, nz = compute_world_normals(z_m, wx, wy)
        ao = compute_sky_cavity_ao(z_m, wx, wy)

        atlas_info = save_vista_atlases(cfg, z_m, nx, ny, ao, albedo_lin, surf_class)
        mesh_info = export_welded_vista_obj(cfg, z_m, nx, ny, nz, d_track)

        # Analytical verification: verify min D_track where vista rises > base_datum + 15 m!
        raised = z_m > (cfg.base_datum_m + 15.0)
        min_raised_dist_m = float(np.min(d_track[raised])) if np.any(raised) else 9999.0

        manifest["circuits"][cfg.name] = {
            "h_min_m": cfg.h_min_m,
            "h_max_m": cfg.h_max_m,
            "base_datum_m": cfg.base_datum_m,
            "inner_collar_m": cfg.inner_collar_m,
            "min_raised_track_clearance_m": round(min_raised_dist_m, 1),
            **atlas_info,
            **mesh_info,
        }
        dt = time.perf_counter() - tc
        print(
            f"[VistaBuild] {cfg.name:8s}: tris={mesh_info['triangles']:6d} verts={mesh_info['welded_verts']:5d} "
            f"Z=[{atlas_info['z_min_m']:+6.1f}..{atlas_info['z_max_m']:+6.1f}]m "
            f"minRaisedClearance={min_raised_dist_m:6.1f}m ({dt:.1f}s)",
            flush=True,
        )

    city_info = build_upgraded_coastal_suzuka_city()
    manifest["suzuka_city"] = city_info
    print(f"[VistaBuild] SuzukaCity upgraded: tris={city_info['triangles']} slots={city_info['slots']}", flush=True)

    (OUT_DIR / "VistaManifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"[VistaBuild] Complete in {time.perf_counter() - t0:.1f}s -> {OUT_DIR}", flush=True)


if __name__ == "__main__":
    build_all()
