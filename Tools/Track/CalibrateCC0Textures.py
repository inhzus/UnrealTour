"""Offline CC0 2K Photogrammetry Texture Downloader & FIA Physical Calibrator.

Downloads 7 verified CC0 1.0 photogrammetry texture sets (2048x2048) from Poly Haven
and AmbientCG, calibrates them offline to match UnrealTour's FIA daylight linear albedo
envelope and ORM quantile distributions, and stages calibrated 2K PNGs into
`Saved/TrackPBR/` for headless UE import into `/Game/Track/PBR/`.

Key guarantees:
  1. Linear Albedo Mean & Std Locking: prevents over-bright or crushed-black surfaces
     and removes low-frequency illumination bias that would cause visible tiling bands.
  2. ORM Quantile Remapping (R=AO, G=Roughness, B=Height, plus A=GravelBleed for Grass):
     preserves Rain v2.1 WET_PUDDLE_AGG_INTERLOCK (0.048) and 25-38% corner puddle
     coverage as well as Performance 1.2 Wave 2 55-105 m distant roughness ramp.
  3. DirectX Tangent-Space Normal Normalization + Mip-Coupled Specular AA Roughness
     Variance (Tokuyoshi-Kaplanyan normal-variance folding into ORM.g) to prevent TSR
     grazing-angle shimmer (keeping Silverstone RenderStability <= 1.40).

Usage:
    python Tools/Track/CalibrateCC0Textures.py
    python Tools/Track/CalibrateCC0Textures.py --skip-download
"""

from __future__ import annotations

import argparse
import io
import json
import time
import urllib.request
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[2]
CACHE_DIR = ROOT / "Saved" / "TrackPBR" / "CC0_Sources"
OUT_DIR = ROOT / "Saved" / "TrackPBR"
REPORT_PATH = OUT_DIR / "cc0_calibration_report.json"

USER_AGENT = "UnrealTour-CC0-Calibrator/1.0"
TARGET_SIZE = 2048


@dataclass(frozen=True)
class CC0TextureSpec:
    output_name: str           # e.g., T_PBR_AsphaltRace
    source: str                # "polyhaven" | "ambientcg"
    asset_id: str              # e.g., "asphalt_track" | "Grass004"
    display_name: str
    source_url: str
    license_id: str
    physical_tile_m: float
    target_lin_rgb: tuple[float, float, float]
    target_lum_std: float
    ao_quantiles: tuple[float, float, float, float, float]      # q05, q25, q50, q75, q95
    rough_quantiles: tuple[float, float, float, float, float]   # q05, q25, q50, q75, q95
    height_quantiles: tuple[float, float, float, float, float]  # q05, q25, q50, q75, q95
    target_normal_rms: float
    spec_aa_strength: float    # Tokuyoshi-Kaplanyan mip normal-variance weight folded into ORM.g
    rough_bounds: tuple[float, float]
    flatten_sigma_px: float    # Periodic high-pass illumination leveling sigma (0 = disabled)
    flatten_blend: float       # Fraction of low-frequency illumination bias removed [0..1]
    normal_flatten_sigma_px: float = 0.0  # Remove macro capture-plane normal/height wave (prevents wet-road tiling)
    pack_grass_bleed_alpha: bool = False


CC0_SPECS: tuple[CC0TextureSpec, ...] = (
    CC0TextureSpec(
        output_name="T_PBR_AsphaltRace",
        source="polyhaven",
        asset_id="asphalt_track",
        display_name="Asphalt Track",
        source_url="https://polyhaven.com/a/asphalt_track",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Exact FIA silverstone/4-circuit divisor parity (lum mean = 0.0520)
        target_lin_rgb=(0.0522, 0.0520, 0.0517),
        target_lum_std=0.0115,
        # Locked to baseline T_PBR_AsphaltRace ORM quantiles -> exact Rain v2.1 parity
        ao_quantiles=(0.62, 0.89, 0.98, 1.00, 1.00),
        rough_quantiles=(0.610, 0.625, 0.638, 0.650, 0.672),
        height_quantiles=(0.590, 0.720, 0.782, 0.837, 0.900),
        target_normal_rms=0.245,
        spec_aa_strength=0.45,
        rough_bounds=(0.54, 0.92),
        flatten_sigma_px=192.0,
        flatten_blend=0.72,
        normal_flatten_sigma_px=128.0,
    ),
    CC0TextureSpec(
        output_name="T_PBR_GravelSilverstone",
        source="polyhaven",
        asset_id="clean_pebbles",
        display_name="Clean Pebbles",
        source_url="https://polyhaven.com/a/clean_pebbles",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Calibrated neutral-warm FIA gravel with stronger cavity contrast to stay legible at 20-50 m
        target_lin_rgb=(0.1460, 0.1330, 0.1140),
        target_lum_std=0.0365,
        ao_quantiles=(0.34, 0.72, 0.94, 1.00, 1.00),
        rough_quantiles=(0.72, 0.84, 0.87, 0.90, 0.94),
        height_quantiles=(0.45, 0.57, 0.66, 0.74, 0.84),
        target_normal_rms=0.485,
        spec_aa_strength=0.55,
        rough_bounds=(0.68, 0.98),
        flatten_sigma_px=220.0,
        flatten_blend=0.65,
    ),
    CC0TextureSpec(
        output_name="T_PBR_ConcreteFormwork",
        source="polyhaven",
        asset_id="concrete_layers_02",
        display_name="Concrete Layers 02",
        source_url="https://polyhaven.com/a/concrete_layers_02",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Grounded weathered formwork concrete for bridge wing walls, Sopraelevata & Jersey barriers
        target_lin_rgb=(0.2420, 0.2390, 0.2300),
        target_lum_std=0.0380,
        ao_quantiles=(0.64, 0.85, 0.96, 1.00, 1.00),
        rough_quantiles=(0.79, 0.83, 0.85, 0.87, 0.91),
        height_quantiles=(0.42, 0.50, 0.55, 0.60, 0.66),
        target_normal_rms=0.330,
        spec_aa_strength=0.42,
        rough_bounds=(0.64, 0.97),
        flatten_sigma_px=256.0,
        flatten_blend=0.50,
    ),
    CC0TextureSpec(
        output_name="T_PBR_GrassParkland",
        source="ambientcg",
        asset_id="Grass004",
        display_name="Grass 004",
        source_url="https://ambientcg.com/view?id=Grass004",
        license_id="CC0 1.0",
        physical_tile_m=2.5,
        # Natural desaturated FIA parkland ryegrass/fescue (zero neon saturation)
        target_lin_rgb=(0.0885, 0.1060, 0.0405),
        target_lum_std=0.0315,
        ao_quantiles=(0.52, 0.70, 0.81, 0.88, 0.94),
        rough_quantiles=(0.875, 0.895, 0.908, 0.922, 0.942),
        height_quantiles=(0.42, 0.54, 0.62, 0.70, 0.81),
        target_normal_rms=0.220,
        spec_aa_strength=0.38,
        rough_bounds=(0.84, 0.97),
        flatten_sigma_px=220.0,
        flatten_blend=0.65,
        pack_grass_bleed_alpha=True,
    ),
    CC0TextureSpec(
        output_name="T_PBR_ArdennesShaleRock",
        source="polyhaven",
        asset_id="dark_rock_02",
        display_name="Dark Rock 02",
        source_url="https://polyhaven.com/a/dark_rock_02",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Stratified dark Belgian Devonian shale/slate for Spa Eau Rouge & steep rock cuts
        target_lin_rgb=(0.0785, 0.0755, 0.0685),
        target_lum_std=0.0210,
        ao_quantiles=(0.34, 0.74, 0.95, 1.00, 1.00),
        rough_quantiles=(0.73, 0.77, 0.81, 0.85, 0.90),
        height_quantiles=(0.39, 0.54, 0.64, 0.74, 0.86),
        target_normal_rms=0.410,
        spec_aa_strength=0.48,
        rough_bounds=(0.64, 0.96),
        flatten_sigma_px=256.0,
        flatten_blend=0.45,
    ),
    CC0TextureSpec(
        output_name="T_PBR_AsphaltCoarse",
        source="polyhaven",
        asset_id="asphalt_pit_lane",
        display_name="Asphalt Pit Lane",
        source_url="https://polyhaven.com/a/asphalt_pit_lane",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Exact FIA 0.0520 luminance parity with visibly coarser multi-mineral open-graded aggregate
        # for Spa & Silverstone vs fine dense T_PBR_AsphaltRace on Monza & Suzuka.
        target_lin_rgb=(0.0522, 0.0520, 0.0517),
        target_lum_std=0.0148,
        # Locked to T_PBR_AsphaltRace ORM quantiles -> exact Rain v2.1 WET_PUDDLE_AGG_INTERLOCK parity
        ao_quantiles=(0.62, 0.89, 0.98, 1.00, 1.00),
        rough_quantiles=(0.610, 0.625, 0.638, 0.650, 0.672),
        height_quantiles=(0.590, 0.720, 0.782, 0.837, 0.900),
        target_normal_rms=0.258,
        spec_aa_strength=0.48,
        rough_bounds=(0.54, 0.92),
        flatten_sigma_px=192.0,
        flatten_blend=0.72,
        normal_flatten_sigma_px=128.0,
    ),
    CC0TextureSpec(
        output_name="T_PBR_GravelAngular",
        source="polyhaven",
        asset_id="gravel_stones",
        display_name="Gravel Stones",
        source_url="https://polyhaven.com/a/gravel_stones",
        license_id="CC0 1.0",
        physical_tile_m=2.0,
        # Crisp angular crushed-rock / fractured shale gravel for Spa & Monza vs rounded clean_pebbles
        # on Silverstone & Suzuka; locked to identical FIA linear albedo & ORM quantiles.
        target_lin_rgb=(0.1460, 0.1330, 0.1140),
        target_lum_std=0.0410,
        ao_quantiles=(0.34, 0.72, 0.94, 1.00, 1.00),
        rough_quantiles=(0.72, 0.84, 0.87, 0.90, 0.94),
        height_quantiles=(0.45, 0.57, 0.66, 0.74, 0.84),
        target_normal_rms=0.505,
        spec_aa_strength=0.58,
        rough_bounds=(0.68, 0.98),
        flatten_sigma_px=220.0,
        flatten_blend=0.65,
        normal_flatten_sigma_px=128.0,
    ),
)


# ------------------------------------------------------------------ color & signal helpers
def srgb_u8_to_linear(arr: np.ndarray) -> np.ndarray:
    x = arr.astype(np.float32) / 255.0
    return np.where(x <= 0.04045, x / 12.92, np.power((x + 0.055) / 1.055, 2.4)).astype(np.float32)


def linear_to_srgb_u8(lin: np.ndarray) -> np.ndarray:
    lin = np.clip(lin, 0.0, 1.0)
    srgb = np.where(lin <= 0.0031308, lin * 12.92, 1.055 * np.power(lin, 1.0 / 2.4) - 0.055)
    return np.clip(srgb * 255.0 + 0.5, 0, 255).astype(np.uint8)


def luminance(rgb: np.ndarray) -> np.ndarray:
    return 0.2126 * rgb[..., 0] + 0.7152 * rgb[..., 1] + 0.0722 * rgb[..., 2]


def periodic_blur_2d(arr: np.ndarray, sigma_px: float) -> np.ndarray:
    """Exact seamless periodic Gaussian blur via FFT (zero border artifacts)."""
    h, w = arr.shape
    fy = np.fft.fftfreq(h).astype(np.float32)[:, None]
    fx = np.fft.rfftfreq(w).astype(np.float32)[None, :]
    kernel = np.exp(-2.0 * (np.pi ** 2) * (sigma_px ** 2) * (fx * fx + fy * fy)).astype(np.float32)
    return np.fft.irfft2(np.fft.rfft2(arr) * kernel, s=(h, w)).astype(np.float32)


def quantile_remap(arr: np.ndarray, dst_q: tuple[float, float, float, float, float],
                   lo: float = 0.0, hi: float = 1.0) -> np.ndarray:
    """Monotonic piecewise-linear quantile remap preserving rank-order micro-structure."""
    src_probs = (0.05, 0.25, 0.50, 0.75, 0.95)
    src_vals = np.quantile(arr, src_probs).astype(np.float32)
    # Guard against flat or degenerate segments
    for i in range(1, len(src_vals)):
        if src_vals[i] <= src_vals[i - 1] + 1e-5:
            src_vals[i] = src_vals[i - 1] + 1e-5
    x_min = min(float(arr.min()), float(src_vals[0]) - 1e-4)
    x_max = max(float(arr.max()), float(src_vals[-1]) + 1e-4)
    xp = np.concatenate([[x_min], src_vals, [x_max]]).astype(np.float32)
    fp = np.concatenate([[max(lo, dst_q[0] - 0.12 * (dst_q[1] - dst_q[0]))],
                         np.array(dst_q, dtype=np.float32),
                         [min(hi, dst_q[-1] + 0.12 * (dst_q[-1] - dst_q[-2]))]]).astype(np.float32)
    out = np.interp(arr.ravel(), xp, fp).reshape(arr.shape).astype(np.float32)
    return np.clip(out, lo, hi)


def compute_mip_normal_variance(nx: np.ndarray, ny: np.ndarray) -> np.ndarray:
    """Compute local sub-pixel normal variance over 2x2 and 4x4 mip footprints (Tokuyoshi-Kaplanyan).

    Returns per-pixel variance field [0..1] suitable for folding into roughness^2 to suppress
    TSR grazing-angle specular shimmer on high-frequency photogrammetry normals.
    """
    var_acc = np.zeros_like(nx, dtype=np.float32)
    for sigma, weight in ((1.0, 0.55), (2.2, 0.45)):
        mx = periodic_blur_2d(nx, sigma)
        my = periodic_blur_2d(ny, sigma)
        mx2 = periodic_blur_2d(nx * nx, sigma)
        my2 = periodic_blur_2d(ny * ny, sigma)
        v = np.maximum(0.0, (mx2 - mx * mx) + (my2 - my * my))
        var_acc += weight * v
    return var_acc


def border_seam_rms(arr: np.ndarray) -> float:
    """Measure opposite-edge continuity RMS across top/bottom and left/right borders."""
    tb = float(np.sqrt(np.mean((arr[0] - arr[-1]) ** 2)))
    lr = float(np.sqrt(np.mean((arr[:, 0] - arr[:, -1]) ** 2)))
    return 0.5 * (tb + lr)


# ------------------------------------------------------------------ downloaders
def http_get_bytes(url: str, timeout: int = 60) -> bytes:
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return resp.read()


def ensure_polyhaven_sources(spec: CC0TextureSpec, skip_download: bool) -> dict[str, Path]:
    dest = CACHE_DIR / spec.asset_id
    dest.mkdir(parents=True, exist_ok=True)
    expected = {
        "diffuse": dest / "diffuse.png",
        "nor_dx": dest / "nor_dx.png",
        "rough": dest / "rough.png",
        "ao": dest / "ao.png",
        "disp": dest / "disp.png",
    }
    if all(p.is_file() for p in expected.values()):
        return expected
    if skip_download:
        raise FileNotFoundError(f"Missing cached Poly Haven files for {spec.asset_id} in {dest}")

    print(f"  [Poly Haven] Fetching manifest for {spec.asset_id} ({spec.license_id})...", flush=True)
    manifest = json.loads(http_get_bytes(f"https://api.polyhaven.com/files/{spec.asset_id}", timeout=30))

    map_keys = {
        "diffuse": "Diffuse",
        "nor_dx": "nor_dx",
        "rough": "Rough",
        "ao": "AO",
        "disp": "Displacement",
    }
    for local_key, api_key in map_keys.items():
        target = expected[local_key]
        if target.is_file():
            continue
        entry_2k = manifest[api_key]["2k"]
        # Prefer lossless PNG when available, fall back to JPG
        fmt = "png" if "png" in entry_2k else ("jpg" if "jpg" in entry_2k else next(iter(entry_2k)))
        url = entry_2k[fmt]["url"]
        print(f"    downloading {api_key} (2k {fmt})...", flush=True)
        raw = http_get_bytes(url, timeout=120)
        if fmt == "png":
            target.write_bytes(raw)
        else:
            Image.open(io.BytesIO(raw)).save(target, compress_level=4)
    return expected


def ensure_ambientcg_sources(spec: CC0TextureSpec, skip_download: bool) -> dict[str, Path]:
    dest = CACHE_DIR / spec.asset_id
    dest.mkdir(parents=True, exist_ok=True)
    expected = {
        "diffuse": dest / "diffuse.png",
        "nor_dx": dest / "nor_dx.png",
        "rough": dest / "rough.png",
        "ao": dest / "ao.png",
        "disp": dest / "disp.png",
    }
    if all(p.is_file() for p in expected.values()):
        return expected
    if skip_download:
        raise FileNotFoundError(f"Missing cached AmbientCG files for {spec.asset_id} in {dest}")

    print(f"  [AmbientCG] Downloading {spec.asset_id} 2K-PNG archive ({spec.license_id})...", flush=True)
    zip_url = f"https://ambientcg.com/get?file={spec.asset_id}_2K-PNG.zip"
    zbytes = http_get_bytes(zip_url, timeout=180)
    with zipfile.ZipFile(io.BytesIO(zbytes)) as zf:
        names = zf.namelist()
        patterns = {
            "diffuse": "_Color.png",
            "nor_dx": "_NormalDX.png",
            "rough": "_Roughness.png",
            "ao": "_AmbientOcclusion.png",
            "disp": "_Displacement.png",
        }
        for local_key, suffix in patterns.items():
            matches = [n for n in names if n.endswith(suffix)]
            if not matches:
                raise KeyError(f"AmbientCG archive {spec.asset_id} missing *{suffix}; got {names}")
            expected[local_key].write_bytes(zf.read(matches[0]))
    return expected


def load_resized_rgb(path: Path, size: int = TARGET_SIZE) -> np.ndarray:
    im = Image.open(path).convert("RGB")
    if im.size != (size, size):
        im = im.resize((size, size), Image.Resampling.LANCZOS)
    return np.asarray(im, dtype=np.uint8)


def load_resized_gray(path: Path, size: int = TARGET_SIZE) -> np.ndarray:
    """Load 8-bit or 16-bit grayscale/RGB image into normalized float32 [0..1] without 16-bit clamping."""
    im = Image.open(path)
    arr = np.asarray(im)
    if arr.ndim == 3:
        arr = arr[..., 0]
    if arr.dtype == np.uint16:
        f = arr.astype(np.float32) / 65535.0
    elif arr.dtype == np.int32:
        f = arr.astype(np.float32) / (65535.0 if arr.max() > 255 else 255.0)
    elif arr.dtype == np.float32 or arr.dtype == np.float64:
        f = arr.astype(np.float32)
    else:
        f = arr.astype(np.float32) / 255.0
    if f.shape != (size, size):
        resized = Image.fromarray(f, mode="F").resize((size, size), Image.Resampling.LANCZOS)
        f = np.asarray(resized, dtype=np.float32)
    return np.clip(f, 0.0, 1.0)


# ------------------------------------------------------------------ calibration core
def calibrate_texture_set(spec: CC0TextureSpec, skip_download: bool) -> dict:
    t0 = time.perf_counter()
    print(f"\n=== Calibrating {spec.output_name} <- {spec.source}:{spec.asset_id} ({spec.license_id}) ===", flush=True)

    if spec.source == "polyhaven":
        files = ensure_polyhaven_sources(spec, skip_download)
    elif spec.source == "ambientcg":
        files = ensure_ambientcg_sources(spec, skip_download)
    else:
        raise ValueError(f"Unsupported CC0 source: {spec.source}")

    # Load 2K source maps
    raw_base_u8 = load_resized_rgb(files["diffuse"])
    raw_norm_u8 = load_resized_rgb(files["nor_dx"])
    raw_ao = load_resized_gray(files["ao"])
    raw_rough = load_resized_gray(files["rough"])
    raw_disp = load_resized_gray(files["disp"])

    # --- 1. Linear Albedo Calibration (Illumination Leveling + FIA Mean/Std Lock) ---
    raw_lin = srgb_u8_to_linear(raw_base_u8)
    raw_lum = luminance(raw_lin)
    raw_lin_mean = [float(raw_lin[..., c].mean()) for c in range(3)]
    raw_lum_mean = float(raw_lum.mean())
    raw_lum_std = float(raw_lum.std())

    cal_lin = raw_lin.copy()
    if spec.flatten_sigma_px > 0.0 and spec.flatten_blend > 0.0:
        # Multiplicative periodic high-pass leveling removes broad shadow gradients without losing micro-contrast
        low_lum = periodic_blur_2d(raw_lum, spec.flatten_sigma_px)
        gain = np.clip(raw_lum_mean / np.maximum(low_lum, 1e-4), 0.72, 1.38)
        gain = 1.0 + (gain - 1.0) * spec.flatten_blend
        cal_lin *= gain[..., None]

    # Lock luminance std around mean while preserving chromaticity ratios (R/L, G/L, B/L)
    cur_lum = np.maximum(luminance(cal_lin), 1e-5)
    cur_mean = float(cur_lum.mean())
    cur_std = float(cur_lum.std())
    tgt_rgb = np.array(spec.target_lin_rgb, dtype=np.float32)
    tgt_lum_mean = float(0.2126 * tgt_rgb[0] + 0.7152 * tgt_rgb[1] + 0.0722 * tgt_rgb[2])

    # Scale per-channel mean first to align overall hue/white-balance to FIA palette
    cur_rgb_mean = np.maximum(cal_lin.mean(axis=(0, 1)), 1e-5)
    cal_lin = cal_lin * (tgt_rgb / cur_rgb_mean)[None, None, :]

    # Adjust luminance contrast (std) gently to match FIA target std without clipping
    lum_after_wb = luminance(cal_lin)
    wb_mean = float(lum_after_wb.mean())
    wb_std = float(lum_after_wb.std())
    if wb_std > 1e-5:
        std_ratio = float(np.clip(spec.target_lum_std / wb_std, 0.45, 1.65))
        new_lum = np.clip(wb_mean + (lum_after_wb - wb_mean) * std_ratio, 0.002, 0.85)
        scale = new_lum / np.maximum(lum_after_wb, 1e-5)
        cal_lin = np.clip(cal_lin * scale[..., None], 0.0, 0.85)

    # Final exact mean lock (after clipping)
    final_rgb_mean = np.maximum(cal_lin.mean(axis=(0, 1)), 1e-5)
    cal_lin = np.clip(cal_lin * (tgt_rgb / final_rgb_mean)[None, None, :], 0.0, 0.90)

    # --- 2. DirectX Tangent-Space Normal Calibration ---
    n_vec = (raw_norm_u8.astype(np.float32) / 255.0) * 2.0 - 1.0
    # Verify normal Z is positive (+Z outward)
    assert float(n_vec[..., 2].mean()) > 0.5, f"Invalid tangent-space normal map in {spec.asset_id}"
    n_xy = n_vec[..., :2]
    # Remove any slight DC tilt bias (and optional macro capture-plane wave for wet-road anti-tiling)
    n_xy = n_xy - n_xy.mean(axis=(0, 1), keepdims=True)
    if spec.normal_flatten_sigma_px > 0.0:
        n_xy = np.stack([
            n_xy[..., 0] - periodic_blur_2d(n_xy[..., 0], spec.normal_flatten_sigma_px),
            n_xy[..., 1] - periodic_blur_2d(n_xy[..., 1], spec.normal_flatten_sigma_px),
        ], axis=-1)
    raw_n_rms = float(np.sqrt(np.mean(n_xy[..., 0] ** 2 + n_xy[..., 1] ** 2)))
    gain_n = spec.target_normal_rms / max(raw_n_rms, 1e-4)
    # Cap extreme scale amplification so noisy scans never blow up
    gain_n = float(np.clip(gain_n, 0.35, 2.50))
    nx = np.clip(n_xy[..., 0] * gain_n, -0.92, 0.92)
    ny = np.clip(n_xy[..., 1] * gain_n, -0.92, 0.92)
    nz = np.sqrt(np.clip(1.0 - nx * nx - ny * ny, 0.04, 1.0))
    inv_l = 1.0 / np.sqrt(nx * nx + ny * ny + nz * nz + 1e-8)
    nx *= inv_l
    ny *= inv_l
    nz *= inv_l
    cal_n_rms = float(np.sqrt(np.mean(nx * nx + ny * ny)))
    cal_norm_u8 = np.clip((np.stack([nx, ny, nz], axis=-1) * 0.5 + 0.5) * 255.0 + 0.5, 0, 255).astype(np.uint8)

    # --- 3. ORM Quantile Remapping + Mip-Coupled Specular AA Roughness Variance ---
    assert float(raw_ao.std()) > 0.005, f"Degenerate source AO in {spec.asset_id}"
    assert float(raw_rough.std()) > 0.002, f"Degenerate source Roughness in {spec.asset_id}"
    assert float(raw_disp.std()) > 0.005, f"Degenerate source Displacement in {spec.asset_id}"
    disp_for_remap = raw_disp
    if spec.normal_flatten_sigma_px > 0.0:
        # Remove >1 m macro capture-plane undulation from heightmap so wet grazing angles show zero tile bands
        disp_for_remap = raw_disp - periodic_blur_2d(raw_disp, spec.normal_flatten_sigma_px) + float(raw_disp.mean())
    cal_ao = quantile_remap(raw_ao, spec.ao_quantiles, lo=0.14, hi=1.0)
    cal_height = quantile_remap(disp_for_remap, spec.height_quantiles, lo=0.04, hi=0.98)
    cal_rough_base = quantile_remap(raw_rough, spec.rough_quantiles, lo=spec.rough_bounds[0], hi=spec.rough_bounds[1])
    assert float(cal_height.std()) > 0.03, f"Degenerate calibrated Height in {spec.output_name}"

    # Fold Tokuyoshi-Kaplanyan normal variance over 2x2/4x4 mip footprints into roughness
    norm_var = compute_mip_normal_variance(nx, ny)
    aa_r2 = np.minimum(cal_rough_base * cal_rough_base + spec.spec_aa_strength * norm_var,
                       spec.rough_bounds[1] ** 2)
    cal_rough = np.clip(np.sqrt(aa_r2), spec.rough_bounds[0], spec.rough_bounds[1])
    mean_aa_delta = float((cal_rough - cal_rough_base).mean())

    # Optional RGBA ORM.A gravel-bleed mask for GrassParkland (matches M_Verge / M_VergeSkirt contract)
    orm_alpha: Optional[np.ndarray] = None
    if spec.pack_grass_bleed_alpha:
        macro_h = periodic_blur_2d(cal_height, sigma_px=14.0)
        mh_min, mh_max = float(macro_h.min()), float(macro_h.max())
        macro_norm = (macro_h - mh_min) / max(mh_max - mh_min, 1e-5)
        orm_alpha = np.clip(0.56 * (1.0 - macro_norm) + 0.32 * (1.0 - cal_height) + 0.12 * (1.0 - cal_ao), 0.0, 1.0)

    # --- 4. Save Calibrated 2K PNGs into Saved/TrackPBR/ ---
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    base_path = OUT_DIR / f"{spec.output_name}_Base.png"
    norm_path = OUT_DIR / f"{spec.output_name}_Normal.png"
    orm_path = OUT_DIR / f"{spec.output_name}_ORM.png"

    Image.fromarray(linear_to_srgb_u8(cal_lin), mode="RGB").save(base_path, compress_level=4)
    Image.fromarray(cal_norm_u8, mode="RGB").save(norm_path, compress_level=4)

    orm_channels = [
        np.clip(cal_ao * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(cal_rough * 255.0 + 0.5, 0, 255).astype(np.uint8),
        np.clip(cal_height * 255.0 + 0.5, 0, 255).astype(np.uint8),
    ]
    if orm_alpha is not None:
        orm_channels.append(np.clip(orm_alpha * 255.0 + 0.5, 0, 255).astype(np.uint8))
        Image.fromarray(np.stack(orm_channels, axis=-1), mode="RGBA").save(orm_path, compress_level=4)
    else:
        Image.fromarray(np.stack(orm_channels, axis=-1), mode="RGB").save(orm_path, compress_level=4)

    # Collect stats for auditability
    cal_lum = luminance(cal_lin)
    stats = {
        "output_name": spec.output_name,
        "source": spec.source,
        "asset_id": spec.asset_id,
        "display_name": spec.display_name,
        "source_url": spec.source_url,
        "license": spec.license_id,
        "resolution": [TARGET_SIZE, TARGET_SIZE],
        "physical_tile_m": spec.physical_tile_m,
        "raw_lin_rgb_mean": [round(v, 5) for v in raw_lin_mean],
        "raw_lum_mean": round(raw_lum_mean, 5),
        "raw_lum_std": round(raw_lum_std, 5),
        "cal_lin_rgb_mean": [round(float(cal_lin[..., c].mean()), 5) for c in range(3)],
        "cal_lum_mean": round(float(cal_lum.mean()), 5),
        "cal_lum_std": round(float(cal_lum.std()), 5),
        "ao_quantiles": [round(float(v), 4) for v in np.quantile(cal_ao, [0.05, 0.25, 0.50, 0.75, 0.95])],
        "rough_quantiles": [round(float(v), 4) for v in np.quantile(cal_rough, [0.05, 0.25, 0.50, 0.75, 0.95])],
        "height_quantiles": [round(float(v), 4) for v in np.quantile(cal_height, [0.05, 0.25, 0.50, 0.75, 0.95])],
        "height_mean": round(float(cal_height.mean()), 4),
        "height_std": round(float(cal_height.std()), 4),
        "raw_normal_xy_rms": round(raw_n_rms, 4),
        "cal_normal_xy_rms": round(cal_n_rms, 4),
        "spec_aa_mean_rough_boost": round(mean_aa_delta, 5),
        "seam_rms_albedo_lin": round(border_seam_rms(cal_lin), 5),
        "orm_has_alpha": orm_alpha is not None,
        "elapsed_s": round(time.perf_counter() - t0, 2),
    }
    print(
        f"  linRGB={stats['cal_lin_rgb_mean']} (lum={stats['cal_lum_mean']:.4f}, std={stats['cal_lum_std']:.4f}) | "
        f"H_mean={stats['height_mean']:.4f} H_q={stats['height_quantiles']} | "
        f"R_q={stats['rough_quantiles']} (+AA={mean_aa_delta:.4f}) | "
        f"N_rms={raw_n_rms:.3f}->{cal_n_rms:.3f} | seam={stats['seam_rms_albedo_lin']:.4f} ({stats['elapsed_s']}s)",
        flush=True,
    )
    return stats


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--skip-download", action="store_true", help="Use only cached raw CC0 sources in Saved/TrackPBR/CC0_Sources")
    parser.add_argument("--only", nargs="*", help="Optional subset of output_name(s) to calibrate")
    args = parser.parse_args()

    t_all = time.perf_counter()
    results = []
    for spec in CC0_SPECS:
        if args.only and spec.output_name not in args.only:
            continue
        results.append(calibrate_texture_set(spec, skip_download=args.skip_download))

    REPORT_PATH.parent.mkdir(parents=True, exist_ok=True)
    REPORT_PATH.write_text(json.dumps({"textures": results, "total_elapsed_s": round(time.perf_counter() - t_all, 2)}, indent=2), encoding="utf-8")
    print(f"\nCalibration complete ({len(results)} sets in {time.perf_counter() - t_all:.1f}s). Report: {REPORT_PATH}")


if __name__ == "__main__":
    main()
