"""Build and validate Audio 4.0 Wave 4.0C compact 4-circuit venue ambience WAV stems.

Deterministically synthesizes 4 license-clean, seamless-looped 48 kHz 16-bit stereo PCM
circuit ambience stems (4.80 s each, 921,644 bytes/file, 3.69 MB / 3.52 MiB combined <= 4 MB):
  1. Content/Audio/Samples/amb_silverstone_airfield.wav — Silverstone open airfield wind + grandstand wash
  2. Content/Audio/Samples/amb_spa_ardennes.wav         — Spa Ardennes woodland foliage + valley air
  3. Content/Audio/Samples/amb_suzuka_coastal.wav       — Suzuka coastal air + paddock murmur
  4. Content/Audio/Samples/amb_monza_parkland.wav       — Monza Royal Park canopy + grandstand ambience

All layers are constructed with exact-periodic circular frequency-domain synthesis and
integer-cycle circular amplitude/panning envelopes so sample[-1] flows into sample[0]
with sub-millivolts wrap curvature (< 0.002) and zero audible loop seam.

Usage (from repository root):
    mise exec -- python Tools/Audio/BuildCircuitAmbienceWavs.py
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import welch

SR = 48000
DUR_SEC = 4.80
NUM_FRAMES = int(round(DUR_SEC * SR))  # 230,400 frames -> 921,644 bytes/file -> 3.687 MB total (<= 4 MB)
ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Content" / "Audio" / "Samples"


def periodic_band_noise(
    n: int,
    rng: np.random.Generator,
    lo_hz: float,
    hi_hz: float,
    tilt: float = 0.0,
    stereo_corr: float = 0.25,
) -> np.ndarray:
    """Exact-periodic stereo band-limited noise synthesized in frequency domain (zero loop seam)."""
    freqs = np.fft.rfftfreq(n, 1.0 / SR)
    env = np.zeros_like(freqs)

    in_band = (freqs >= lo_hz) & (freqs <= hi_hz)
    env[in_band] = 1.0
    if tilt != 0.0:
        env[in_band] *= (freqs[in_band] / max(lo_hz, 1.0)) ** tilt

    lo_taper_start = max(18.0, lo_hz * 0.65)
    lo_edge = (freqs >= lo_taper_start) & (freqs < lo_hz)
    if np.any(lo_edge):
        u = (freqs[lo_edge] - lo_taper_start) / max(lo_hz - lo_taper_start, 1e-6)
        env[lo_edge] = 0.5 * (1.0 - np.cos(math.pi * u))

    hi_taper_end = min(hi_hz * 1.38, 10200.0)
    hi_edge = (freqs > hi_hz) & (freqs <= hi_taper_end)
    if np.any(hi_edge):
        u = (freqs[hi_edge] - hi_hz) / max(hi_taper_end - hi_hz, 1e-6)
        env[hi_edge] = 0.5 * (1.0 + np.cos(math.pi * u))
        if tilt != 0.0:
            env[hi_edge] *= (hi_hz / max(lo_hz, 1.0)) ** tilt

    # Hard ultrasonic guard above 10.5 kHz so >14 kHz floor stays < -75 dB
    env[freqs > 10500.0] = 0.0
    env[0] = 0.0

    def synth_mono() -> np.ndarray:
        ph = rng.uniform(0.0, 2.0 * math.pi, size=len(freqs))
        spec = env * np.exp(1j * ph)
        spec[0] = 0.0
        return np.fft.irfft(spec, n=n)

    m = synth_mono()
    l_ind = synth_mono()
    r_ind = synth_mono()
    c = float(np.clip(stereo_corr, 0.0, 0.99))
    s = math.sqrt(max(1.0 - c * c, 0.0))
    out = np.stack([c * m + s * l_ind, c * m + s * r_ind], axis=1)
    rms = float(np.sqrt(np.mean(out**2))) + 1e-12
    return out / rms


def periodic_formant_noise(
    n: int,
    rng: np.random.Generator,
    center_hz: float,
    q: float,
    stereo_corr: float = 0.20,
) -> np.ndarray:
    """Exact-periodic resonant formant-shaped stereo noise (crowd murmur / foliage whisper / cavity)."""
    freqs = np.fft.rfftfreq(n, 1.0 / SR)
    bw = max(center_hz / max(q, 0.35), 25.0)
    # Second-order resonant bell shape in frequency domain
    denom = np.sqrt((freqs**2 - center_hz**2) ** 2 + (freqs * bw) ** 2) + 1e-12
    env = (freqs * bw) / denom
    # Smoothly taper below 25 Hz and above 9.8 kHz
    env[freqs < 25.0] *= (freqs[freqs < 25.0] / 25.0) ** 2
    hi_mask = (freqs > 8200.0) & (freqs <= 10200.0)
    if np.any(hi_mask):
        env[hi_mask] *= 0.5 * (1.0 + np.cos(math.pi * (freqs[hi_mask] - 8200.0) / 2000.0))
    env[freqs > 10200.0] = 0.0
    env[0] = 0.0

    def synth_mono() -> np.ndarray:
        ph = rng.uniform(0.0, 2.0 * math.pi, size=len(freqs))
        spec = env * np.exp(1j * ph)
        spec[0] = 0.0
        return np.fft.irfft(spec, n=n)

    m = synth_mono()
    l_ind = synth_mono()
    r_ind = synth_mono()
    c = float(np.clip(stereo_corr, 0.0, 0.99))
    s = math.sqrt(max(1.0 - c * c, 0.0))
    out = np.stack([c * m + s * l_ind, c * m + s * r_ind], axis=1)
    rms = float(np.sqrt(np.mean(out**2))) + 1e-12
    return out / rms


def circular_lfo(
    n: int,
    rng: np.random.Generator,
    cycles_list: list[int],
    weights: list[float],
    depth: float,
    stereo_phase_lag: float = 0.35,
) -> np.ndarray:
    """Smooth integer-cycle periodic stereo modulation envelope (strictly seamless at wrap)."""
    theta = 2.0 * math.pi * np.arange(n, dtype=np.float64) / float(n)
    mod_l = np.zeros(n, dtype=np.float64)
    mod_r = np.zeros(n, dtype=np.float64)
    w_sum = sum(abs(w) for w in weights) + 1e-12
    for cyc, w in zip(cycles_list, weights):
        ph0 = rng.uniform(0.0, 2.0 * math.pi)
        lag = stereo_phase_lag * rng.uniform(0.7, 1.3) * (1.0 if rng.random() > 0.5 else -1.0)
        mod_l += (w / w_sum) * np.sin(cyc * theta + ph0)
        mod_r += (w / w_sum) * np.sin(cyc * theta + ph0 + lag)
    env_l = np.clip(1.0 + depth * mod_l, 0.25, 1.85)
    env_r = np.clip(1.0 + depth * mod_r, 0.25, 1.85)
    return np.stack([env_l, env_r], axis=1)


def circular_event_texture(
    n: int,
    rng: np.random.Generator,
    num_events: int,
    lo_hz: float,
    hi_hz: float,
    dur_min_s: float,
    dur_max_s: float,
    pan_spread: float = 0.75,
) -> np.ndarray:
    """Add circularly wrapped organic micro-events (distant terrace swells, foliage gusts, paddock murmur)."""
    out = np.zeros((n, 2), dtype=np.float64)
    base_noise = periodic_band_noise(n, rng, lo_hz, hi_hz, tilt=-0.25, stereo_corr=0.15)
    for _ in range(num_events):
        center = int(rng.integers(0, n))
        half_len = int(round(0.5 * rng.uniform(dur_min_s, dur_max_s) * SR))
        half_len = max(128, min(half_len, n // 4))
        length = 2 * half_len
        idx = (center - half_len + np.arange(length)) % n
        win = np.hanning(length) ** 1.35
        pan = rng.uniform(-pan_spread, pan_spread)
        theta = (pan + 1.0) * 0.25 * math.pi
        amp = rng.uniform(0.45, 1.0)
        out[idx, 0] += base_noise[idx, 0] * win * (amp * math.cos(theta))
        out[idx, 1] += base_noise[idx, 1] * win * (amp * math.sin(theta))
    rms = float(np.sqrt(np.mean(out**2))) + 1e-12
    return out / rms


def align_loop_seam(x: np.ndarray) -> np.ndarray:
    xm1 = np.roll(x, 1, axis=0)
    xm2 = np.roll(x, 2, axis=0)
    d2 = np.max(np.abs(x - (2.0 * xm1 - xm2)), axis=1)
    best = int(np.argmin(d2))
    return np.roll(x, -best, axis=0)


def master_loop(x: np.ndarray, target_rms_db: float = -18.0, max_peak_db: float = -3.5) -> np.ndarray:
    x = x - np.mean(x, axis=0, keepdims=True)
    # Apply strict circular spectral ceiling at 9.8 kHz after nonlinear modulation
    freqs = np.fft.rfftfreq(len(x), 1.0 / SR)
    lp = np.ones_like(freqs)
    roll = (freqs > 8200.0) & (freqs <= 10000.0)
    lp[roll] = 0.5 * (1.0 + np.cos(math.pi * (freqs[roll] - 8200.0) / 1800.0))
    lp[freqs > 10000.0] = 0.0
    lp[0] = 0.0
    y = np.zeros_like(x)
    for ch in range(2):
        y[:, ch] = np.fft.irfft(np.fft.rfft(x[:, ch]) * lp, n=len(x))

    y = y - np.mean(y, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(y**2))) + 1e-12
    y *= (10.0 ** (target_rms_db / 20.0)) / rms

    ceil = 10.0 ** (max_peak_db / 20.0)
    knee = ceil * 0.78
    a = np.abs(y)
    over = a > knee
    if np.any(over):
        head = ceil - knee
        y = y.copy()
        y[over] = np.sign(y[over]) * (knee + head * np.tanh((a[over] - knee) / max(head, 1e-6)))
    peak = float(np.max(np.abs(y)))
    if peak > ceil:
        y *= ceil / peak
    y = y - np.mean(y, axis=0, keepdims=True)
    return align_loop_seam(y)


def build_silverstone_airfield(seed: int = 4011) -> np.ndarray:
    """Silverstone: open flat WWII airfield crosswind + brisk fence shear + distant grandstand wash."""
    rng = np.random.default_rng(seed)
    # Open lowland pressure gusts (85-540 Hz) sweeping across stereo width
    low_wind = periodic_band_noise(NUM_FRAMES, rng, 85.0, 540.0, tilt=-0.22, stereo_corr=0.30)
    low_wind *= circular_lfo(NUM_FRAMES, rng, [1, 2, 3, 5], [0.45, 0.30, 0.15, 0.10], depth=0.40, stereo_phase_lag=0.65)

    # Open airfield horizontal breeze shear across catch-fencing & pit gantries (480-2200 Hz)
    mid_breeze = periodic_band_noise(NUM_FRAMES, rng, 480.0, 2200.0, tilt=-0.35, stereo_corr=0.18)
    mid_breeze *= circular_lfo(NUM_FRAMES, rng, [1, 2, 4, 6], [0.35, 0.35, 0.20, 0.10], depth=0.34, stereo_phase_lag=0.55)

    # Subtle distant covered-grandstand terrace wash (380-1150 Hz)
    grandstand = (
        0.62 * periodic_formant_noise(NUM_FRAMES, rng, 460.0, q=1.40, stereo_corr=0.15)
        + 0.38 * periodic_formant_noise(NUM_FRAMES, rng, 1080.0, q=1.55, stereo_corr=0.12)
    )
    grandstand *= circular_lfo(NUM_FRAMES, rng, [1, 3], [0.6, 0.4], depth=0.22, stereo_phase_lag=0.40)

    # Crisp open-sky gust ripples (1.5-3.8 kHz, modest level so Silverstone stays wind-anchored rather than piney)
    gust_ripples = circular_event_texture(NUM_FRAMES, rng, 10, 1400.0, 3800.0, 0.45, 1.35, pan_spread=0.80)

    mix = 0.50 * low_wind + 0.42 * mid_breeze + 0.28 * grandstand + 0.16 * gust_ripples
    return master_loop(mix, target_rms_db=-18.0, max_peak_db=-3.5)


def build_spa_ardennes(seed: int = 4022) -> np.ndarray:
    """Spa-Francorchamps: Ardennes pine/woodland foliage rustle + deep hillside valley air."""
    rng = np.random.default_rng(seed)
    # Deep Ardennes valley thermal floor (60-210 Hz, calm & broad)
    valley_air = periodic_band_noise(NUM_FRAMES, rng, 60.0, 210.0, tilt=-0.45, stereo_corr=0.38)
    valley_air *= circular_lfo(NUM_FRAMES, rng, [1, 2], [0.65, 0.35], depth=0.22, stereo_phase_lag=0.50)

    # Pine & spruce canopy whisper (1.4-5.4 kHz — signature woodland foliage identity!)
    pine_canopy = periodic_band_noise(NUM_FRAMES, rng, 1350.0, 5400.0, tilt=-0.30, stereo_corr=0.10)
    pine_canopy *= circular_lfo(NUM_FRAMES, rng, [1, 2, 3, 5, 7], [0.30, 0.28, 0.20, 0.12, 0.10], depth=0.38, stereo_phase_lag=0.85)

    # Mid-woodland branch & leaf sway (620-1650 Hz)
    leaf_sway = periodic_formant_noise(NUM_FRAMES, rng, 1180.0, q=1.25, stereo_corr=0.14)
    leaf_sway *= circular_lfo(NUM_FRAMES, rng, [1, 3, 5], [0.45, 0.35, 0.20], depth=0.34, stereo_phase_lag=0.70)

    # Layered localized woodland rustle swells sweeping through left/right pine banks
    tree_swells = circular_event_texture(NUM_FRAMES, rng, 14, 1600.0, 6200.0, 0.35, 1.15, pan_spread=0.88)

    mix = 0.34 * valley_air + 0.56 * pine_canopy + 0.32 * leaf_sway + 0.34 * tree_swells
    return master_loop(mix, target_rms_db=-18.0, max_peak_db=-3.5)


def build_suzuka_coastal(seed: int = 4033) -> np.ndarray:
    """Suzuka: humid Ise Bay coastal air + warm paddock/pit-complex & amphitheater murmur."""
    rng = np.random.default_rng(seed)
    # Steady humid coastal breeze (190-620 Hz)
    coastal_air = periodic_band_noise(NUM_FRAMES, rng, 190.0, 620.0, tilt=-0.20, stereo_corr=0.25)
    coastal_air *= circular_lfo(NUM_FRAMES, rng, [1, 2, 4], [0.50, 0.30, 0.20], depth=0.28, stereo_phase_lag=0.55)

    # Paddock & spectator amphitheater murmur (650-1900 Hz dual-formant)
    paddock_lo = periodic_formant_noise(NUM_FRAMES, rng, 720.0, q=1.55, stereo_corr=0.20)
    paddock_hi = periodic_formant_noise(NUM_FRAMES, rng, 1680.0, q=1.70, stereo_corr=0.14)
    paddock = (0.55 * paddock_lo + 0.55 * paddock_hi) * circular_lfo(
        NUM_FRAMES, rng, [1, 2, 3], [0.45, 0.35, 0.20], depth=0.24, stereo_phase_lag=0.45
    )

    # Airy Ise Bay coastal mist & grandstand roof sheen (1.7-4.8 kHz)
    coastal_mist = periodic_band_noise(NUM_FRAMES, rng, 1700.0, 4800.0, tilt=-0.35, stereo_corr=0.12)
    coastal_mist *= circular_lfo(NUM_FRAMES, rng, [2, 3, 6], [0.45, 0.35, 0.20], depth=0.28, stereo_phase_lag=0.75)

    # Subtle distant paddock activity / coastal swells
    paddock_swells = circular_event_texture(NUM_FRAMES, rng, 10, 850.0, 3200.0, 0.40, 1.10, pan_spread=0.70)

    mix = 0.34 * coastal_air + 0.50 * paddock + 0.42 * coastal_mist + 0.28 * paddock_swells
    return master_loop(mix, target_rms_db=-18.0, max_peak_db=-3.5)


def build_monza_parkland(seed: int = 4044) -> np.ndarray:
    """Monza: Royal Park broad-leaf canopy breeze + warm Italian covered-grandstand terrace wash."""
    rng = np.random.default_rng(seed)
    # Rich covered-grandstand masonry & terrace crowd resonance (320-950 Hz + 1.1-1.7 kHz vocal warmth)
    terrace_body = periodic_formant_noise(NUM_FRAMES, rng, 420.0, q=1.35, stereo_corr=0.22)
    terrace_vox = periodic_formant_noise(NUM_FRAMES, rng, 880.0, q=1.50, stereo_corr=0.16)
    terrace_air = periodic_formant_noise(NUM_FRAMES, rng, 1520.0, q=1.85, stereo_corr=0.14)
    grandstand = (0.64 * terrace_body + 0.52 * terrace_vox + 0.20 * terrace_air) * circular_lfo(
        NUM_FRAMES, rng, [1, 2, 3, 4], [0.40, 0.28, 0.20, 0.12], depth=0.26, stereo_phase_lag=0.45
    )

    # Royal Park broad-leaf deciduous canopy rustle (650-2400 Hz, warmer/softer than Spa pine)
    park_canopy = periodic_band_noise(NUM_FRAMES, rng, 650.0, 2400.0, tilt=-0.65, stereo_corr=0.14)
    park_canopy *= circular_lfo(NUM_FRAMES, rng, [1, 3, 5], [0.45, 0.35, 0.20], depth=0.28, stereo_phase_lag=0.65)

    # Warm masonry pit-straight low air bed (100-280 Hz)
    park_air = periodic_band_noise(NUM_FRAMES, rng, 100.0, 280.0, tilt=-0.30, stereo_corr=0.34)

    # Organic tifosi grandstand terrace cheer swells
    terrace_swells = circular_event_texture(NUM_FRAMES, rng, 11, 380.0, 1350.0, 0.45, 1.30, pan_spread=0.72)

    mix = 0.68 * grandstand + 0.24 * park_canopy + 0.22 * park_air + 0.32 * terrace_swells
    return master_loop(mix, target_rms_db=-18.0, max_peak_db=-3.5)


def analyze_stem(path: Path) -> dict[str, float]:
    sr, data = wavfile.read(path)
    assert sr == SR, f"Expected {SR} Hz, got {sr}"
    assert data.ndim == 2 and data.shape[1] == 2, f"Expected stereo PCM, got {data.shape}"
    x = data.astype(np.float64) / 32768.0
    m = x.mean(axis=1)
    rms = float(np.sqrt(np.mean(x**2)) + 1e-12)
    peak = float(np.max(np.abs(x)))
    dc = float(np.max(np.abs(np.mean(x, axis=0))))
    seam = float(np.max(np.abs(x[0] - (2.0 * x[-1] - x[-2]))))
    corr_lr = float(np.dot(x[:, 0], x[:, 1]) / (math.sqrt(float(np.dot(x[:, 0], x[:, 0]) * np.dot(x[:, 1], x[:, 1]))) + 1e-18))

    freqs, pxx = welch(m, fs=SR, window="hann", nperseg=4096, noverlap=2048)
    valid = freqs >= 20.0
    fv, pv = freqs[valid], pxx[valid]
    tot = float(pv.sum()) + 1e-18
    max_bin = float(np.max(pv) / tot)
    centroid = float((fv * pv).sum() / tot)
    lo_pct = float(pv[(fv >= 40.0) & (fv < 400.0)].sum() / tot) * 100.0
    mid_pct = float(pv[(fv >= 400.0) & (fv < 1500.0)].sum() / tot) * 100.0
    hi_pct = float(pv[(fv >= 1500.0) & (fv <= 9500.0)].sum() / tot) * 100.0
    gt14k_db = 10.0 * math.log10(max(float(pv[fv >= 14000.0].sum()) / tot, 1e-12))

    return {
        "bytes": float(path.stat().st_size),
        "dur_s": len(m) / SR,
        "rms_db": 20.0 * math.log10(rms),
        "peak": peak,
        "dc": dc,
        "seam": seam,
        "corr_lr": corr_lr,
        "max_bin": max_bin,
        "centroid_hz": centroid,
        "lo_pct": lo_pct,
        "mid_pct": mid_pct,
        "hi_pct": hi_pct,
        "gt14k_db": gt14k_db,
    }


def main() -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    specs = [
        ("amb_silverstone_airfield.wav", build_silverstone_airfield),
        ("amb_spa_ardennes.wav", build_spa_ardennes),
        ("amb_suzuka_coastal.wav", build_suzuka_coastal),
        ("amb_monza_parkland.wav", build_monza_parkland),
    ]

    total_bytes = 0
    for filename, builder in specs:
        y = builder()
        y = np.clip(y, -0.92, 0.92)
        pcm = np.round(y * 32767.0).astype(np.int16)
        out_path = OUT_DIR / filename
        wavfile.write(out_path, SR, pcm)
        m = analyze_stem(out_path)
        total_bytes += int(m["bytes"])
        print(
            f"[OK] {filename:30s} | {m['bytes']/1024.0:6.1f} KiB | dur={m['dur_s']:.2f}s | "
            f"rms={m['rms_db']:5.1f} dBFS | pk={m['peak']:.3f} | dc={m['dc']:.5f} | seam={m['seam']:.5f} | "
            f"corrLR={m['corr_lr']:+.3f} | maxBin={m['max_bin']:.4f} | cent={m['centroid_hz']:6.0f} Hz | "
            f"L/M/H={m['lo_pct']:4.1f}%/{m['mid_pct']:4.1f}%/{m['hi_pct']:4.1f}% | >14k={m['gt14k_db']:5.1f} dB"
        )
        assert 0.15 < m["peak"] < 0.85, f"Peak out of range: {m['peak']}"
        assert m["dc"] < 0.0005, f"DC too high: {m['dc']}"
        assert m["seam"] < 0.01, f"Seam too high: {m['seam']}"
        assert m["max_bin"] < 0.03, f"Max bin too tonal: {m['max_bin']}"
        assert m["gt14k_db"] < -55.0, f"Ultrasonic floor too high: {m['gt14k_db']}"

    total_mb = total_bytes / (1024.0 * 1024.0)
    total_mb_dec = total_bytes / 1_000_000.0
    print(f"Total 4-circuit ambience stems: {total_bytes:,} bytes ({total_mb:.3f} MiB / {total_mb_dec:.3f} MB, budget <= 4.0 MB)")
    assert total_bytes <= 4_000_000, f"Disk budget exceeded: {total_bytes} > 4,000,000"


if __name__ == "__main__":
    main()
