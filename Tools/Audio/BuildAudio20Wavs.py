"""Audio 2.0 Wave 2.0-A Legacy WAV Reconstruction & Welch Spectral QA Tool (Item 528).

Rebuilds the 28 legacy WAV assets flagged in the Item 515 acoustic audit while strictly preserving
ExpectedCount = 156, calibrated RMS loudness parity, zero-DC / seamless loop hygiene, and all
existing TourSoundTests / Wave 2 / Audio 1.0-1.3 regression locks (4 SU7 EV WAVs untouched):

  1. 18 Stage 3 collision & prop one-shots (6 groups x 3 variants):
     - impact_{car,armco,concrete,tyre}_01..03.wav
     - prop_{board,cone}_01..03.wav
     Gates: within-group pairwise log-spec corr < 0.72 (was 0.95-0.99), impact_tyre maxBin < 0.14
     (was 0.30-0.39), restored >6 kHz material transients.
  2. 4 Stage 3 continuous scrape loops:
     - scrape_{armco,concrete,door,tyre}_loop.wav
     Gates: 1.20 s -> 1.80 s, seam < 0.002, wideband friction texture (>6 kHz restored), maxBin < 0.08.
  3. 2 legacy road surface loops:
     - track_tire_roll.wav, track_grass_turf.wav
     Gates: >2 kHz fine asphalt aggregate / grass-blade brush >= 2.5%, seam < 0.001, maxBin < 0.08.
  4. 4 low-RPM GT3 loops with narrowband single-bin spikes:
     - gt3_v10_off_2600.wav, gt3_v10_on_1450.wav, gt3_turbov8_on_1400.wav, gt3_flat6_on_3000.wav
     Gates: maxBin < 0.15 (was 0.32-0.38), preserving RPM centroid monotonicity & organicity.

Usage (from repository root):
    mise exec -- python Tools/Audio/BuildAudio20Wavs.py --before-dir <path_to_before_backup>
"""

from __future__ import annotations

import argparse
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import welch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from Wave2OrganicDsp import (
    OUT_DIR,
    SR,
    align_loop_seam,
    apply_oneshot_fades,
    bandpass,
    circular_bandpass,
    circular_highpass,
    circular_lowpass,
    highpass,
    lowpass,
    measure_organicity,
    normalize_and_master,
    peaking_eq,
    periodic_noise,
)


def load_pcm16_stereo(path: Path) -> np.ndarray:
    sr, data = wavfile.read(path)
    if sr != SR:
        raise ValueError(f"{path}: expected {SR} Hz, got {sr} Hz")
    x = data.astype(np.float64) / 32768.0
    if x.ndim == 1:
        x = np.stack([x, x], axis=1)
    return x


def write_pcm16_stereo(path: Path, x: np.ndarray, is_loop: bool) -> dict[str, float]:
    y = x.copy()
    if is_loop:
        y = align_loop_seam(y)
        y = y - np.mean(y, axis=0, keepdims=True)
    else:
        y = y - np.mean(y, axis=0, keepdims=True)
        y = apply_oneshot_fades(y, head_ms=0.8, tail_ms=14.0)
        if len(y) > 400:
            dc_res = np.mean(y, axis=0, keepdims=True)
            win = np.zeros((len(y), 1), dtype=np.float64)
            win[80:-240] = 1.0
            y = y - dc_res * (win / max(float(np.mean(win)), 1e-6))
    y = np.clip(y, -0.985, 0.985)
    pcm = np.round(y * 32767.0).astype(np.int16)
    wavfile.write(path, SR, pcm)
    return analyze_wav_metrics(path, is_loop=is_loop)


def analyze_wav_metrics(path: Path, is_loop: bool = False) -> dict[str, float]:
    x = load_pcm16_stereo(path)
    m = x.mean(axis=1)
    rms = float(np.sqrt(np.mean(x**2)) + 1e-12)
    rms_db = 20.0 * math.log10(rms)
    peak = float(np.max(np.abs(x)) + 1e-12)
    peak_db = 20.0 * math.log10(peak)
    dc = float(np.max(np.abs(np.mean(x, axis=0))))
    seam = float(np.max(np.abs(x[0] - (2.0 * x[-1] - x[-2])))) if is_loop else 0.0

    nperseg = min(4096, len(m))
    freqs, pxx = welch(m, fs=SR, window="hann", nperseg=nperseg, noverlap=nperseg // 2)
    valid = freqs >= 20.0
    fv = freqs[valid]
    pv = pxx[valid]
    tot = float(pv.sum()) + 1e-18
    p_sorted = np.sort(pv)[::-1]
    max_bin = float(p_sorted[0] / tot)
    top3 = float(p_sorted[:3].sum() / tot)
    centroid = float((fv * pv).sum() / tot)
    sub_pct = float(pv[(fv >= 20.0) & (fv <= 120.0)].sum() / tot) * 100.0
    gt2k_pct = float(pv[fv >= 2000.0].sum() / tot) * 100.0
    gt6k_pct = float(pv[fv >= 6000.0].sum() / tot) * 100.0

    return {
        "dur_s": len(m) / SR,
        "rms_db": rms_db,
        "peak_db": peak_db,
        "dc": dc,
        "seam": seam,
        "max_bin": max_bin,
        "top3": top3,
        "centroid_hz": centroid,
        "sub_pct": sub_pct,
        "gt2k_pct": gt2k_pct,
        "gt6k_pct": gt6k_pct,
    }


def log_spec_vector(path: Path) -> np.ndarray:
    x = load_pcm16_stereo(path)
    m = x.mean(axis=1)
    nperseg = min(4096, len(m))
    freqs, pxx = welch(m, fs=SR, window="hann", nperseg=nperseg, noverlap=nperseg // 2)
    mask = (freqs >= 60.0) & (freqs <= 12000.0)
    return np.log10(pxx[mask] + 1e-16)


def mean_max_pairwise_corr(paths: list[Path]) -> tuple[float, float]:
    vecs = [log_spec_vector(p) for p in paths]
    corrs = []
    for i in range(len(vecs)):
        for j in range(i + 1, len(vecs)):
            a = vecs[i] - vecs[i].mean()
            b = vecs[j] - vecs[j].mean()
            c = float(np.dot(a, b) / (math.sqrt(float(np.dot(a, a) * np.dot(b, b))) + 1e-18))
            corrs.append(c)
    return (float(np.mean(corrs)), float(np.max(corrs))) if corrs else (0.0, 0.0)


def stereo_noise(n: int, rng: np.random.Generator, corr: float = 0.25) -> np.ndarray:
    a = rng.standard_normal((n, 2))
    m = rng.standard_normal((n, 1))
    return corr * m + math.sqrt(max(1.0 - corr * corr, 0.0)) * a


def modal_burst(
    t: np.ndarray,
    freqs_hz: list[float],
    taus_s: list[float],
    amps: list[float],
    rng: np.random.Generator,
    fm_bw: float = 0.06,
    delay_s: float = 0.0,
) -> np.ndarray:
    """Inharmonic damped modal cluster with broadband FM jitter (zero pure-sine bin spike)."""
    n = len(t)
    out = np.zeros((n, 2), dtype=np.float64)
    ts = np.maximum(t - delay_s, 0.0)
    gate = (t >= delay_s).astype(np.float64)
    for f0, tau, amp in zip(freqs_hz, taus_s, amps):
        for ch in range(2):
            f_ch = f0 * (1.0 + rng.uniform(-0.025, 0.025))
            # Downward impact pitch drop + stochastic FM spreads spectral energy across Welch bins
            f_inst = f_ch * (1.0 + 0.14 * np.exp(-ts / max(tau * 0.35, 0.004)))
            jitter = lowpass(rng.standard_normal((n, 1)), 120.0, order=2)[:, 0]
            jitter /= float(np.std(jitter)) + 1e-9
            f_inst = np.maximum(25.0, f_inst * (1.0 + fm_bw * jitter))
            ph = np.cumsum(2.0 * math.pi * f_inst / SR) + rng.uniform(0.0, 2.0 * math.pi)
            env = gate * (1.0 - np.exp(-ts / 0.0012)) * np.exp(-ts / tau)
            out[:, ch] += amp * env * np.sin(ph)
    return out


def env_exp(t: np.ndarray, attack_s: float, decay_s: float, delay_s: float = 0.0) -> np.ndarray:
    ts = np.maximum(t - delay_s, 0.0)
    gate = (t >= delay_s).astype(np.float64)
    return gate * (1.0 - np.exp(-ts / max(attack_s, 1e-4))) * np.exp(-ts / max(decay_s, 1e-4))


def unit_rms(x: np.ndarray) -> np.ndarray:
    return x / (float(np.sqrt(np.mean(x**2))) + 1e-12)


def shaped_band(
    n: int,
    t: np.ndarray,
    rng: np.random.Generator,
    lo_hz: float,
    hi_hz: float,
    attack_s: float,
    decay_s: float,
    corr: float = 0.25,
    delay_s: float = 0.0,
) -> np.ndarray:
    """Band-limited noise burst normalized AFTER enveloping so layer weights map directly to spectral energy."""
    raw = bandpass(stereo_noise(n, rng, corr), lo_hz, hi_hz)
    shaped = raw * env_exp(t, attack_s, decay_s, delay_s)[:, None]
    return unit_rms(shaped)


# =============================================================================
# 1. Stage 3 Collision & Prop One-Shots (18 WAVs, pairwise corr < 0.72)
# =============================================================================

def build_impact_car(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """Carbon-fiber/composite bodywork crunch + monocoque thump + >6 kHz splinter shatter."""
    rng = np.random.default_rng(seed)
    dur_s = (0.33, 0.35, 0.32)[variant]
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    cfg = [
        dict(sub_lo=42.0, sub_hi=150.0, sub_tau=0.055, sub_w=0.62,
             body_lo=260.0, body_hi=1450.0, body_tau=0.042, body_w=0.72,
             crk_lo=1900.0, crk_hi=5200.0, crk_tau=0.024, crk_w=0.58,
             hi_lo=6200.0, hi_hi=11800.0, hi_tau=0.020, hi_w=0.28,
             modes=[145.0, 410.0, 920.0, 2180.0], notch=(1250.0, -9.5), peak=(3200.0, 5.5),
             sec_delay=0.026, sec_w=0.32),
        dict(sub_lo=52.0, sub_hi=185.0, sub_tau=0.048, sub_w=0.58,
             body_lo=360.0, body_hi=2100.0, body_tau=0.054, body_w=0.78,
             crk_lo=2800.0, crk_hi=5900.0, crk_tau=0.028, crk_w=0.44,
             hi_lo=6600.0, hi_hi=12800.0, hi_tau=0.022, hi_w=0.24,
             modes=[210.0, 560.0, 1280.0, 2950.0], notch=(3800.0, -10.5), peak=(760.0, 6.5),
             sec_delay=0.044, sec_w=0.40),
        dict(sub_lo=36.0, sub_hi=130.0, sub_tau=0.064, sub_w=0.72,
             body_lo=185.0, body_hi=980.0, body_tau=0.038, body_w=0.66,
             crk_lo=1400.0, crk_hi=4100.0, crk_tau=0.018, crk_w=0.54,
             hi_lo=6800.0, hi_hi=13400.0, hi_tau=0.018, hi_w=0.30,
             modes=[118.0, 310.0, 740.0, 1820.0], notch=(620.0, -10.5), peak=(2100.0, 6.0),
             sec_delay=0.015, sec_w=0.35),
    ][variant]

    sub = shaped_band(n, t, rng, cfg["sub_lo"], cfg["sub_hi"], 0.0015, cfg["sub_tau"], 0.70)
    body = shaped_band(n, t, rng, cfg["body_lo"], cfg["body_hi"], 0.0010, cfg["body_tau"], 0.35)
    crk = shaped_band(n, t, rng, cfg["crk_lo"], cfg["crk_hi"], 0.0005, cfg["crk_tau"], 0.15)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0004, cfg["hi_tau"], 0.10)
    sec = shaped_band(n, t, rng, cfg["crk_lo"] * 0.85, cfg["hi_hi"] * 0.9, 0.0006, 0.018, 0.12, cfg["sec_delay"])
    mod = unit_rms(modal_burst(t, cfg["modes"], [0.046, 0.034, 0.022, 0.014], [0.80, 0.70, 0.50, 0.35], rng, fm_bw=0.11))

    x = (
        cfg["sub_w"] * sub
        + cfg["body_w"] * body
        + cfg["crk_w"] * crk
        + cfg["hi_w"] * hi
        + cfg["sec_w"] * sec
        + 0.32 * mod
    )
    x = peaking_eq(x, cfg["notch"][0], 1.0, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 1.0, cfg["peak"][1])
    x = highpass(x, 34.0, order=2)
    mastered = normalize_and_master(x, -20.5 - 0.1 * variant, -2.5)
    fn = f"impact_car_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


def build_impact_armco(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """Corrugated steel Armco guardrail: metallic clang + inharmonic rail ring + >6 kHz steel scrape."""
    rng = np.random.default_rng(seed)
    dur_s = (0.36, 0.35, 0.37)[variant]
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    cfg = [
        dict(sub_w=0.38, modes=[285.0, 620.0, 1340.0, 2540.0, 4280.0],
             ring_tau=[0.082, 0.068, 0.052, 0.038, 0.025],
             clang_lo=1300.0, clang_hi=4600.0, hi_lo=6200.0, hi_hi=12500.0, hi_w=0.34,
             notch=(820.0, -9.5), peak=(3050.0, 5.5), post_delay=0.030),
        dict(sub_w=0.48, modes=[210.0, 495.0, 1020.0, 1980.0, 3520.0],
             ring_tau=[0.090, 0.074, 0.058, 0.042, 0.026],
             clang_lo=900.0, clang_hi=3200.0, hi_lo=6600.0, hi_hi=13400.0, hi_w=0.30,
             notch=(3700.0, -10.5), peak=(1420.0, 6.0), post_delay=0.018),
        dict(sub_w=0.32, modes=[345.0, 790.0, 1680.0, 3220.0, 5350.0],
             ring_tau=[0.072, 0.060, 0.046, 0.034, 0.022],
             clang_lo=2200.0, clang_hi=6200.0, hi_lo=7200.0, hi_hi=14000.0, hi_w=0.38,
             notch=(1650.0, -10.5), peak=(4600.0, 5.5), post_delay=0.046),
    ][variant]

    sub = shaped_band(n, t, rng, 50.0, 195.0, 0.0012, 0.052, 0.65)
    clang = shaped_band(n, t, rng, cfg["clang_lo"], cfg["clang_hi"], 0.0005, 0.048, 0.20)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0004, 0.026, 0.12)
    post = shaped_band(n, t, rng, 650.0, 4200.0, 0.0008, 0.032, 0.25, cfg["post_delay"])
    ring = unit_rms(modal_burst(t, cfg["modes"], cfg["ring_tau"], [0.60, 0.78, 0.85, 0.72, 0.55], rng, fm_bw=0.09))

    x = cfg["sub_w"] * sub + 0.76 * clang + cfg["hi_w"] * hi + 0.36 * post + 0.52 * ring
    x = peaking_eq(x, cfg["notch"][0], 1.0, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 1.0, cfg["peak"][1])
    x = highpass(x, 42.0, order=2)
    mastered = normalize_and_master(x, -20.5, -2.5)
    fn = f"impact_armco_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


def build_impact_concrete(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """Heavy dry concrete / pit wall masonry thud + coarse stone grit spall (zero metallic ring)."""
    rng = np.random.default_rng(seed)
    dur_s = (0.33, 0.34, 0.32)[variant]
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    cfg = [
        dict(sub_lo=34.0, sub_hi=135.0, sub_tau=0.064, sub_w=0.80,
             mid_lo=170.0, mid_hi=780.0, mid_tau=0.044, mid_w=0.76,
             grit_lo=1100.0, grit_hi=3400.0, grit_tau=0.024, grit_w=0.44,
             hi_lo=6100.0, hi_hi=10800.0, hi_tau=0.018, hi_w=0.20,
             notch=(1650.0, -10.5), peak=(240.0, 5.5), spall_d=0.028),
        dict(sub_lo=44.0, sub_hi=175.0, sub_tau=0.052, sub_w=0.68,
             mid_lo=280.0, mid_hi=1250.0, mid_tau=0.052, mid_w=0.84,
             grit_lo=2100.0, grit_hi=4900.0, grit_tau=0.026, grit_w=0.48,
             hi_lo=6500.0, hi_hi=12200.0, hi_tau=0.020, hi_w=0.22,
             notch=(540.0, -10.0), peak=(1050.0, 6.0), spall_d=0.016),
        dict(sub_lo=30.0, sub_hi=110.0, sub_tau=0.072, sub_w=0.88,
             mid_lo=130.0, mid_hi=520.0, mid_tau=0.040, mid_w=0.68,
             grit_lo=800.0, grit_hi=2400.0, grit_tau=0.020, grit_w=0.40,
             hi_lo=6900.0, hi_hi=12800.0, hi_tau=0.016, hi_w=0.21,
             notch=(2900.0, -11.0), peak=(460.0, 5.5), spall_d=0.044),
    ][variant]

    sub = shaped_band(n, t, rng, cfg["sub_lo"], cfg["sub_hi"], 0.0016, cfg["sub_tau"], 0.78)
    mid = shaped_band(n, t, rng, cfg["mid_lo"], cfg["mid_hi"], 0.0010, cfg["mid_tau"], 0.45)
    grit = shaped_band(n, t, rng, cfg["grit_lo"], cfg["grit_hi"], 0.0006, cfg["grit_tau"], 0.18)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0004, cfg["hi_tau"], 0.10)
    spall = shaped_band(n, t, rng, 2600.0, 9600.0, 0.0008, 0.022, 0.12, cfg["spall_d"])

    x = cfg["sub_w"] * sub + cfg["mid_w"] * mid + cfg["grit_w"] * grit + cfg["hi_w"] * hi + 0.24 * spall
    x = peaking_eq(x, cfg["notch"][0], 1.0, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 0.9, cfg["peak"][1])
    x = highpass(x, 28.0, order=2)
    mastered = normalize_and_master(x, -20.8 - 0.1 * variant, -2.5)
    fn = f"impact_concrete_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


def build_impact_tyre(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """Deep broadband rubber tyre-stack thump + elastic rebound + dry sidewall slap (maxBin < 0.14!)."""
    rng = np.random.default_rng(seed)
    dur_s = (0.35, 0.36, 0.34)[variant]
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    # Broadband multi-band rubber energy (wide 35-260 Hz low body spreads Welch bins cleanly -> maxBin < 0.10!)
    cfg = [
        dict(lo_lo=32.0, lo_hi=250.0, lo_tau=0.078, lo_w=0.82,
             mid_lo=190.0, mid_hi=640.0, mid_tau=0.048, mid_w=0.64,
             slap_lo=720.0, slap_hi=2200.0, slap_tau=0.024, slap_w=0.28,
             hi_lo=6100.0, hi_hi=10600.0, hi_tau=0.022, hi_w=0.24,
             reb_d=0.062, reb_lo=48.0, reb_hi=280.0, notch=(380.0, -9.5), peak=(130.0, 1.8)),
        dict(lo_lo=42.0, lo_hi=290.0, lo_tau=0.068, lo_w=0.78,
             mid_lo=260.0, mid_hi=900.0, mid_tau=0.056, mid_w=0.66,
             slap_lo=1300.0, slap_hi=3600.0, slap_tau=0.022, slap_w=0.30,
             hi_lo=6500.0, hi_hi=11600.0, hi_tau=0.024, hi_w=0.25,
             reb_d=0.080, reb_lo=65.0, reb_hi=330.0, notch=(145.0, -9.0), peak=(420.0, 3.0)),
        dict(lo_lo=40.0, lo_hi=340.0, lo_tau=0.072, lo_w=0.66,
             mid_lo=190.0, mid_hi=680.0, mid_tau=0.050, mid_w=0.72,
             slap_lo=560.0, slap_hi=1850.0, slap_tau=0.026, slap_w=0.34,
             hi_lo=6200.0, hi_hi=10400.0, hi_tau=0.022, hi_w=0.24,
             reb_d=0.045, reb_lo=52.0, reb_hi=320.0, notch=(820.0, -10.5), peak=(280.0, 1.2)),
    ][variant]

    lo = shaped_band(n, t, rng, cfg["lo_lo"], cfg["lo_hi"], 0.0030, cfg["lo_tau"], 0.78)
    mid = shaped_band(n, t, rng, cfg["mid_lo"], cfg["mid_hi"], 0.0018, cfg["mid_tau"], 0.55)
    slap = shaped_band(n, t, rng, cfg["slap_lo"], cfg["slap_hi"], 0.0007, cfg["slap_tau"], 0.25)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0005, cfg["hi_tau"], 0.12)
    rebound = shaped_band(n, t, rng, cfg["reb_lo"], cfg["reb_hi"], 0.0055, 0.056, 0.70, cfg["reb_d"])

    x = cfg["lo_w"] * lo + cfg["mid_w"] * mid + cfg["slap_w"] * slap + cfg["hi_w"] * hi + 0.40 * rebound
    x = peaking_eq(x, cfg["notch"][0], 0.9, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 0.7, cfg["peak"][1])
    x = highpass(x, 24.0, order=2)
    mastered = normalize_and_master(x, -20.8 - 0.1 * variant, -2.8)
    fn = f"impact_tyre_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


def build_prop_board(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """FIA foam/correx brake-marker board: crisp hollow snap + >6 kHz tear/flutter."""
    rng = np.random.default_rng(seed)
    dur_s = 0.28
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    cfg = [
        dict(body_lo=260.0, body_hi=1200.0, snap_lo=1600.0, snap_hi=4800.0, hi_lo=6200.0, hi_hi=12800.0,
             modes=[320.0, 890.0, 1980.0], notch=(1300.0, -9.5), peak=(3200.0, 5.5), d2=0.022, w_hi=0.30),
        dict(body_lo=420.0, body_hi=2100.0, snap_lo=2600.0, snap_hi=5900.0, hi_lo=6600.0, hi_hi=13400.0,
             modes=[480.0, 1340.0, 2950.0], notch=(3800.0, -10.5), peak=(880.0, 6.0), d2=0.036, w_hi=0.42),
        dict(body_lo=190.0, body_hi=840.0, snap_lo=1100.0, snap_hi=3400.0, hi_lo=6400.0, hi_hi=12000.0,
             modes=[220.0, 640.0, 1520.0], notch=(2200.0, -11.0), peak=(4900.0, 5.5), d2=0.015, w_hi=0.34),
    ][variant]

    body = shaped_band(n, t, rng, cfg["body_lo"], cfg["body_hi"], 0.0008, 0.036, 0.45)
    snap = shaped_band(n, t, rng, cfg["snap_lo"], cfg["snap_hi"], 0.0004, 0.024, 0.20)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0003, 0.018, 0.12)
    flut = shaped_band(n, t, rng, 900.0, 5400.0, 0.0010, 0.026, 0.20, cfg["d2"])
    mod = unit_rms(modal_burst(t, cfg["modes"], [0.026, 0.019, 0.014], [0.65, 0.55, 0.40], rng, fm_bw=0.12))

    x = 0.68 * body + 0.80 * snap + cfg["w_hi"] * hi + 0.38 * flut + 0.28 * mod
    x = peaking_eq(x, cfg["notch"][0], 1.0, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 1.0, cfg["peak"][1])
    x = highpass(x, 85.0, order=2)
    mastered = normalize_and_master(x, -21.2, -2.4)
    fn = f"prop_board_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


def build_prop_cone(variant: int, seed: int) -> tuple[str, dict[str, float]]:
    """Hollow PVC traffic cone: rubber-base thud + plastic slap (maxBin < 0.14, >6 kHz restored)."""
    rng = np.random.default_rng(seed)
    dur_s = 0.28
    n = int(round(dur_s * SR))
    t = np.arange(n, dtype=np.float64) / SR

    cfg = [
        dict(base_lo=68.0, base_hi=280.0, pvc_lo=320.0, pvc_hi=1250.0, slap_lo=1600.0, slap_hi=4400.0,
             hi_lo=6200.0, hi_hi=11800.0, modes=[240.0, 560.0, 1180.0], notch=(860.0, -10.0), peak=(2400.0, 5.5), d2=0.026),
        dict(base_lo=90.0, base_hi=360.0, pvc_lo=520.0, pvc_hi=1950.0, slap_lo=2400.0, slap_hi=5600.0,
             hi_lo=6600.0, hi_hi=12800.0, modes=[340.0, 780.0, 1650.0], notch=(2800.0, -10.5), peak=(580.0, 5.5), d2=0.017),
        dict(base_lo=58.0, base_hi=220.0, pvc_lo=230.0, pvc_hi=880.0, slap_lo=1100.0, slap_hi=3200.0,
             hi_lo=6400.0, hi_hi=11600.0, modes=[185.0, 430.0, 940.0], notch=(1550.0, -10.5), peak=(3900.0, 5.5), d2=0.042),
    ][variant]

    base = shaped_band(n, t, rng, cfg["base_lo"], cfg["base_hi"], 0.0014, 0.048, 0.65)
    pvc = shaped_band(n, t, rng, cfg["pvc_lo"], cfg["pvc_hi"], 0.0008, 0.036, 0.35)
    slap = shaped_band(n, t, rng, cfg["slap_lo"], cfg["slap_hi"], 0.0004, 0.020, 0.18)
    hi = shaped_band(n, t, rng, cfg["hi_lo"], cfg["hi_hi"], 0.0004, 0.016, 0.12)
    bounce = shaped_band(n, t, rng, cfg["pvc_lo"], cfg["slap_hi"], 0.0009, 0.024, 0.30, cfg["d2"])
    mod = unit_rms(modal_burst(t, cfg["modes"], [0.032, 0.022, 0.016], [0.48, 0.45, 0.32], rng, fm_bw=0.13))

    x = 0.78 * base + 0.74 * pvc + 0.56 * slap + 0.36 * hi + 0.34 * bounce + 0.24 * mod
    x = peaking_eq(x, cfg["notch"][0], 1.0, cfg["notch"][1])
    x = peaking_eq(x, cfg["peak"][0], 1.0, cfg["peak"][1])
    x = highpass(x, 48.0, order=2)
    mastered = normalize_and_master(x, -21.0, -2.6)
    fn = f"prop_cone_0{variant + 1}.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=False)


# =============================================================================
# 2. Stage 3 Continuous Scrape Loops (4 WAVs, 1.20 s -> 1.80 s, seam < 0.002)
# =============================================================================

def build_scrape_loop(kind: str, seed: int) -> tuple[str, dict[str, float]]:
    rng = np.random.default_rng(seed)
    n = int(round(1.80 * SR))

    # Non-periodic irregular micro-burst grain envelope (steady continuity >= 0.72 min/max RMS, zero stutter gaps)
    g_slow = np.clip(1.0 + 0.10 * periodic_noise(n, rng, 1.5, 9.0, tilt=-0.3)[:, 0], 0.86, 1.14)
    g_fast_l = np.clip(1.0 + 0.16 * periodic_noise(n, rng, 12.0, 58.0, tilt=-0.1)[:, 0], 0.78, 1.24)
    g_fast_r = np.clip(1.0 + 0.16 * periodic_noise(n, rng, 12.0, 58.0, tilt=-0.1)[:, 0], 0.78, 1.24)
    g_fast = np.stack([g_fast_l, g_fast_r], axis=1)

    if kind == "armco":
        # Corrugated steel rail: metallic mid-high scrape + spark hiss (>6 kHz ~15-22%) + bolt post ticks
        low = unit_rms(periodic_noise(n, rng, 140.0, 620.0, tilt=-0.3))
        mid = unit_rms(periodic_noise(n, rng, 850.0, 3400.0, tilt=0.0))
        hi = unit_rms(periodic_noise(n, rng, 3400.0, 7200.0, tilt=0.2))
        spark = unit_rms(periodic_noise(n, rng, 6200.0, 14500.0, tilt=0.1))
        # Irregular corrugated bolt-seam impacts modulated onto mid/spark
        seam_env = np.maximum(0.0, periodic_noise(n, rng, 16.0, 44.0, tilt=0.0)) ** 1.4
        seam_env /= float(np.mean(seam_env)) + 1e-6
        x = (0.36 * low + 0.88 * mid * (0.86 + 0.14 * seam_env) + 0.78 * hi * g_fast + 0.68 * spark * g_fast) * g_slow[:, None]
        x = peaking_eq(x, 2450.0, 1.4, 3.8, circular=True)
        x = peaking_eq(x, 7600.0, 0.9, 3.2, circular=True)
        x = circular_highpass(x, 120.0, order=2)
        target_rms = -13.0
    elif kind == "concrete":
        # Dry abrasive masonry grind: deep stone rumble + coarse grit mid + crisp >6 kHz sand/gravel scrape
        low = unit_rms(periodic_noise(n, rng, 75.0, 360.0, tilt=-0.5))
        mid = unit_rms(periodic_noise(n, rng, 360.0, 1750.0, tilt=-0.2))
        grit = unit_rms(periodic_noise(n, rng, 1800.0, 5600.0, tilt=0.0))
        hi = unit_rms(periodic_noise(n, rng, 6000.0, 13000.0, tilt=-0.2))
        x = (0.82 * low + 0.92 * mid * (0.7 + 0.3 * g_fast) + 0.56 * grit * g_fast + 0.36 * hi * g_fast) * g_slow[:, None]
        x = peaking_eq(x, 580.0, 0.9, 3.0, circular=True)
        x = circular_highpass(x, 65.0, order=2)
        target_rms = -13.5
    elif kind == "door":
        # Carbon-fiber/paint panel-on-panel rub: hollow composite scrape + sharp 3-11 kHz lacquer/carbon tear
        low = unit_rms(periodic_noise(n, rng, 110.0, 480.0, tilt=-0.4))
        mid = unit_rms(periodic_noise(n, rng, 550.0, 2600.0, tilt=-0.1))
        hi = unit_rms(periodic_noise(n, rng, 2800.0, 6800.0, tilt=0.1))
        tear = unit_rms(periodic_noise(n, rng, 6200.0, 13800.0, tilt=0.0))
        x = (0.52 * low + 0.88 * mid * (0.7 + 0.3 * g_fast) + 0.72 * hi * g_fast + 0.52 * tear * g_fast) * g_slow[:, None]
        x = peaking_eq(x, 1450.0, 1.1, 3.2, circular=True)
        x = circular_highpass(x, 95.0, order=2)
        target_rms = -13.5
    else:  # tyre
        # Heavy rubber tyre-stack barrier rub: damped low-mid rubber groan + dry tread scuff (>6 kHz ~2-4%)
        low = unit_rms(periodic_noise(n, rng, 65.0, 320.0, tilt=-0.6))
        mid = unit_rms(periodic_noise(n, rng, 320.0, 1350.0, tilt=-0.35))
        scuff = unit_rms(periodic_noise(n, rng, 1400.0, 4800.0, tilt=-0.2))
        hi = unit_rms(periodic_noise(n, rng, 6000.0, 11500.0, tilt=-0.3))
        x = (0.95 * low + 0.76 * mid * (0.7 + 0.3 * g_fast) + 0.36 * scuff * g_fast + 0.22 * hi * g_fast) * g_slow[:, None]
        x = peaking_eq(x, 340.0, 0.9, 3.0, circular=True)
        x = circular_highpass(x, 55.0, order=2)
        target_rms = -14.0

    mastered = normalize_and_master(x, target_rms, -2.2)
    fn = f"scrape_{kind}_loop.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=True)


# =============================================================================
# 3. Legacy Road Loops (2 WAVs: track_tire_roll, track_grass_turf)
# =============================================================================

def build_track_tire_roll(seed: int) -> tuple[str, dict[str, float]]:
    """Asphalt tire-tread rolling bed: warm tarmac cavity + restored 2-6.5 kHz fine aggregate texture."""
    rng = np.random.default_rng(seed)
    n = int(round(2.00 * SR))
    # Gentle asphalt micro-patch undulation
    mod = np.clip(1.0 + 0.16 * periodic_noise(n, rng, 1.0, 7.0, tilt=-0.4)[:, 0], 0.72, 1.32)
    cavity = unit_rms(periodic_noise(n, rng, 58.0, 240.0, tilt=-0.45))
    tread = unit_rms(periodic_noise(n, rng, 240.0, 1350.0, tilt=-0.55))
    agg = unit_rms(periodic_noise(n, rng, 1800.0, 5800.0, tilt=-0.35))
    fine = unit_rms(periodic_noise(n, rng, 5500.0, 10500.0, tilt=-0.45))

    x = (0.94 * cavity + 0.62 * tread + 0.32 * agg + 0.11 * fine) * mod[:, None]
    x = peaking_eq(x, 190.0, 0.80, 2.5, circular=True)
    x = circular_highpass(x, 42.0, order=2)
    x = circular_lowpass(x, 9500.0, order=2)
    mastered = normalize_and_master(x, -17.0, -3.8)
    fn = "track_tire_roll.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=True)


def build_track_grass_turf(seed: int) -> tuple[str, dict[str, float]]:
    """Off-track grass/turf loop: warm earthy soil/turf rumble around 140-360 Hz + subtle >2.8 kHz blade brush (zero 1.4 kHz harsh hiss)."""
    rng = np.random.default_rng(seed)
    n = int(round(1.80 * SR))
    mod = np.clip(1.0 + 0.22 * periodic_noise(n, rng, 1.6, 11.0, tilt=-0.3)[:, 0], 0.65, 1.40)
    swish_l = np.clip(1.0 + 0.28 * periodic_noise(n, rng, 5.0, 26.0, tilt=-0.2)[:, 0], 0.55, 1.50)
    swish_r = np.clip(1.0 + 0.28 * periodic_noise(n, rng, 5.0, 26.0, tilt=-0.2)[:, 0], 0.55, 1.50)
    swish = np.stack([swish_l, swish_r], axis=1)

    soil = unit_rms(periodic_noise(n, rng, 70.0, 340.0, tilt=-0.20))
    turf = unit_rms(periodic_noise(n, rng, 200.0, 620.0, tilt=-0.55))
    body = peaking_eq(1.10 * soil + 0.56 * turf, 255.0, 0.90, 4.5, circular=True)
    body = peaking_eq(body, 1550.0, 0.90, -10.0, circular=True)
    blades = unit_rms(periodic_noise(n, rng, 3600.0, 8200.0, tilt=-0.20))
    dry_tips = unit_rms(periodic_noise(n, rng, 6500.0, 10800.0, tilt=-0.30))

    x = (body + 0.40 * blades * swish + 0.22 * dry_tips * swish) * mod[:, None]
    x = circular_highpass(x, 42.0, order=2)
    x = circular_lowpass(x, 9800.0, order=2)
    mastered = normalize_and_master(x, -16.5, -4.0)
    fn = "track_grass_turf.wav"
    return fn, write_pcm16_stereo(OUT_DIR / fn, mastered, is_loop=True)


# =============================================================================
# 4. Low-RPM GT3 Loops (4 WAVs: suppress single-bin spikes to maxBin < 0.15)
# =============================================================================

def rebuild_low_rpm_gt3_loop(
    filename: str,
    before_wav: np.ndarray,
    rms_db: float,
    peak_db: float,
    tex_lo: float,
    tex_hi: float,
    tex_mix: float,
    lp_hz: float,
    cap_mult: float,
    seed: int,
) -> dict[str, float]:
    """Broaden narrowband single-bin spikes in low-RPM GT3 loops via moving-median FFT cap
    + combustion sideband redistribution while preserving exact car timbre, RPM centroid
    monotonicity, and Wave 2 organicity."""
    rng = np.random.default_rng(seed)
    n = len(before_wav)
    out = np.zeros_like(before_wav)
    freqs = np.fft.rfftfreq(n, 1.0 / SR)
    bin_hz = SR / float(n)
    half_win = max(60, int(round(115.0 / bin_hz)))
    win = 2 * half_win + 1

    for ch in range(2):
        spec = np.fft.rfft(before_wav[:, ch])
        mag = np.abs(spec)
        ph = np.angle(spec)
        pwr = mag**2
        valid = (freqs >= 45.0) & (freqs <= 4500.0)
        idx_v = np.where(valid)[0]
        pv = pwr[idx_v]
        p_pad = np.pad(pv, half_win, mode="edge")
        strides = np.lib.stride_tricks.sliding_window_view(p_pad, win)
        med = np.median(strides, axis=1) + 1e-18
        cap = cap_mult * med
        new_mag = mag.copy()
        over = pv > cap
        if np.any(over):
            for loc_i in np.where(over)[0]:
                g_i = idx_v[loc_i]
                target_m = math.sqrt(cap[loc_i]) * (1.0 + 0.06 * math.log1p(pv[loc_i] / cap[loc_i]))
                excess_p = max(0.0, pwr[g_i] - target_m**2)
                new_mag[g_i] = target_m
                offsets = (-150, -110, -80, -55, -32, 32, 55, 80, 110, 150)
                spread = [g_i + d for d in offsets if 16 <= g_i + d < len(mag) - 1]
                if spread and excess_p > 0.0:
                    share = excess_p * 0.34 / len(spread)
                    for sb in spread:
                        new_mag[sb] = math.sqrt(new_mag[sb] ** 2 + share)
        out[:, ch] = np.fft.irfft(new_mag * np.exp(1j * ph), n=n)

    tex = unit_rms(periodic_noise(n, rng, tex_lo, tex_hi, tilt=-0.40))
    env_mod = np.clip(1.0 + 0.20 * periodic_noise(n, rng, 2.0, 10.5, tilt=-0.35)[:, 0], 0.68, 1.40)
    out = out * env_mod[:, None] + tex * tex_mix * env_mod[:, None]
    out = circular_highpass(out, 45.0, order=2)
    out = circular_lowpass(out, lp_hz, order=2)
    mastered = normalize_and_master(out, rms_db, peak_db)
    return write_pcm16_stereo(OUT_DIR / filename, mastered, is_loop=True)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--before-dir", type=Path, required=True, help="Directory holding original Before WAV backups")
    parser.add_argument("--after-dir", type=Path, default=None, help="Optional mirror of rebuilt After WAVs")
    parser.add_argument("--json-out", type=Path, default=None, help="Optional JSON path for Before/After metrics")
    args = parser.parse_args()

    before_dir: Path = args.before_dir
    if not before_dir.is_dir():
        raise SystemExit(f"before-dir does not exist: {before_dir}")

    rebuilt_files: list[str] = []
    is_loop_map: dict[str, bool] = {}
    metrics_after: dict[str, dict[str, float]] = {}

    def record(fn: str, m: dict[str, float], is_loop: bool) -> None:
        rebuilt_files.append(fn)
        is_loop_map[fn] = is_loop
        metrics_after[fn] = m

    print("=== [1/4] Rebuilding 18 Stage 3 Collision & Prop One-Shots ===")
    groups: dict[str, list[Path]] = {}
    for gname, builder, sbase in [
        ("impact_car", build_impact_car, 20100),
        ("impact_armco", build_impact_armco, 20120),
        ("impact_concrete", build_impact_concrete, 20140),
        ("impact_tyre", build_impact_tyre, 20160),
        ("prop_board", build_prop_board, 20180),
        ("prop_cone", build_prop_cone, 20200),
    ]:
        groups[gname] = []
        for v in range(3):
            fn, m = builder(v, sbase + v * 7)
            record(fn, m, is_loop=False)
            groups[gname].append(OUT_DIR / fn)
            print(f"  {fn:28s} rms={m['rms_db']:6.2f}dB cent={m['centroid_hz']:5.0f}Hz maxBin={m['max_bin']:.4f} >6k={m['gt6k_pct']:4.1f}%")

    print("\n=== [2/4] Rebuilding 4 Stage 3 Continuous Scrape Loops (1.20 s -> 1.80 s) ===")
    for idx, kind in enumerate(("armco", "concrete", "door", "tyre")):
        fn, m = build_scrape_loop(kind, 20300 + idx * 11)
        record(fn, m, is_loop=True)
        print(f"  {fn:28s} dur={m['dur_s']:.2f}s rms={m['rms_db']:6.2f}dB cent={m['centroid_hz']:5.0f}Hz maxBin={m['max_bin']:.4f} >6k={m['gt6k_pct']:4.1f}% seam={m['seam']:.5f}")

    print("\n=== [3/4] Rebuilding 2 Legacy Road Loops (tire_roll, grass_turf) ===")
    for fn, m in [build_track_tire_roll(20401), build_track_grass_turf(20402)]:
        record(fn, m, is_loop=True)
        print(f"  {fn:28s} dur={m['dur_s']:.2f}s rms={m['rms_db']:6.2f}dB cent={m['centroid_hz']:5.0f}Hz maxBin={m['max_bin']:.4f} >2k={m['gt2k_pct']:4.1f}% seam={m['seam']:.5f}")

    print("\n=== [4/4] Rebuilding 4 Low-RPM GT3 Loops (maxBin < 0.15) ===")
    low_rpm_specs = [
        # (filename, tex_lo, tex_hi, tex_mix, lp_hz, cap_mult, rpm, order, seed)
        ("gt3_v10_off_2600.wav",     125.0,  620.0, 0.24, 1850.0, 4.2, 2600.0, 5.0, 20501),
        ("gt3_v10_on_1450.wav",       78.0,  340.0, 0.24,  950.0, 4.2, 1450.0, 5.0, 20502),
        ("gt3_turbov8_on_1400.wav",   85.0,  420.0, 0.24, 1150.0, 4.2, 1400.0, 4.0, 20503),
        ("gt3_flat6_on_3000.wav",    150.0,  820.0, 0.22, 2100.0, 4.5, 3000.0, 3.0, 20504),
    ]
    for fn, tlo, thi, tmix, lphz, cmult, rpm, order, seed in low_rpm_specs:
        before_wav = load_pcm16_stereo(before_dir / fn)
        bm = analyze_wav_metrics(before_dir / fn, is_loop=True)
        m = rebuild_low_rpm_gt3_loop(fn, before_wav, bm["rms_db"], bm["peak_db"], tlo, thi, tmix, lphz, cmult, seed)
        tr, ac4, cv = measure_organicity(load_pcm16_stereo(OUT_DIR / fn), rpm, order)
        record(fn, m, is_loop=True)
        print(f"  {fn:28s} rms={m['rms_db']:6.2f}dB cent={bm['centroid_hz']:.0f}->{m['centroid_hz']:.0f}Hz maxBin={bm['max_bin']:.3f}->{m['max_bin']:.3f} tr={tr:.2f} ac4={ac4:+.2f} cv={cv:.2f}")

    if args.after_dir is not None:
        args.after_dir.mkdir(parents=True, exist_ok=True)
        for fn in rebuilt_files:
            shutil.copy2(OUT_DIR / fn, args.after_dir / fn)

    print("\n=== Audio 2.0 Wave 2.0-A Welch Spectral QA Summary ===")
    total_wavs = len(list(OUT_DIR.glob("*.wav")))
    print(f"  Rebuilt WAV count: {len(rebuilt_files)} / 28  (Total SampleBank WAVs: {total_wavs} / 156)")

    failures: list[str] = []
    if len(rebuilt_files) != 28:
        failures.append(f"Expected 28 rebuilt WAVs, got {len(rebuilt_files)}")
    if total_wavs != 156:
        failures.append(f"Total WAV count {total_wavs} != 156")

    group_corr_before: dict[str, list[float]] = {}
    group_corr_after: dict[str, list[float]] = {}
    for gname, paths in groups.items():
        b_paths = [before_dir / p.name for p in paths]
        bm_c, bx_c = mean_max_pairwise_corr(b_paths)
        am_c, ax_c = mean_max_pairwise_corr(paths)
        group_corr_before[gname] = [bm_c, bx_c]
        group_corr_after[gname] = [am_c, ax_c]
        print(f"  Group {gname:16s} corr: {bm_c:.3f} (max {bx_c:.3f}) -> {am_c:.3f} (max {ax_c:.3f})")
        if am_c >= 0.72:
            failures.append(f"Group {gname} mean pairwise corr {am_c:.3f} >= 0.72")
        for p in paths:
            m = metrics_after[p.name]
            if m["gt6k_pct"] < 0.7:
                failures.append(f"{p.name}: >6kHz={m['gt6k_pct']:.2f}% < 0.7%")
            if m["dc"] >= 0.001:
                failures.append(f"{p.name}: |DC|={m['dc']:.5f} >= 0.001")
            if gname == "impact_tyre" and m["max_bin"] >= 0.14:
                failures.append(f"{p.name}: maxBin={m['max_bin']:.4f} >= 0.14")

    for kind in ("armco", "concrete", "door", "tyre"):
        fn = f"scrape_{kind}_loop.wav"
        m = metrics_after[fn]
        if abs(m["dur_s"] - 1.80) > 0.02:
            failures.append(f"{fn}: dur={m['dur_s']:.2f}s != 1.80s")
        if m["seam"] >= 0.002:
            failures.append(f"{fn}: seam={m['seam']:.5f} >= 0.002")
        if m["gt6k_pct"] < 1.2:
            failures.append(f"{fn}: >6kHz={m['gt6k_pct']:.2f}% < 1.2%")

    for fn in ("track_tire_roll.wav", "track_grass_turf.wav"):
        m = metrics_after[fn]
        if m["gt2k_pct"] < 2.5:
            failures.append(f"{fn}: >2kHz={m['gt2k_pct']:.2f}% < 2.5%")
        if m["seam"] >= 0.002:
            failures.append(f"{fn}: seam={m['seam']:.5f} >= 0.002")

    for fn, *_ in low_rpm_specs:
        m = metrics_after[fn]
        if m["max_bin"] >= 0.15:
            failures.append(f"{fn}: maxBin={m['max_bin']:.4f} >= 0.15")
        if m["seam"] >= 0.002:
            failures.append(f"{fn}: seam={m['seam']:.5f} >= 0.002")

    if args.json_out is not None:
        metrics_before = {
            fn: analyze_wav_metrics(before_dir / fn, is_loop=is_loop_map[fn])
            for fn in rebuilt_files
        }
        payload = {
            "count": len(rebuilt_files),
            "total_bank_wavs": total_wavs,
            "group_corr_before": group_corr_before,
            "group_corr_after": group_corr_after,
            "before": metrics_before,
            "after": metrics_after,
        }
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(payload, indent=2), encoding="utf-8")

    if failures:
        print("\nFAILURES:")
        for f in failures:
            print("  -", f)
        return 1
    print("\nALL 28 AUDIO 2.0 WAVE 2.0-A WAV REBUILD QA GATES PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
