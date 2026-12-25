"""Build and validate UnrealTour's 48 kHz stereo PCM audio sample bank.

Run via mise-managed Python:
    mise exec -- python Tools/Audio/BuildAudioBank.py

Sources:
  - Lamborghini Huracan 5.2L NA V10 recordings (CC BY 3.0, Wikimedia Commons):
      * Auto-chippen.nl (chiptuning) — Saved/AudioSources/huracan_auto.wav
      * FiExhaust (YouTube) — Saved/AudioSources/huracan_fi_1.wav
    Extracted, pitch-stabilized, phase-aligned into seamless multi-RPM loops
    and crisp shift/overrun transients.
  - Straight-cut sequential gearbox whine, Xiaomi SU7 Ultra tri-motor EV
    powertrain layers, and track/tire/kerb/gravel/wind/brake textures:
    high-fidelity procedural/hybrid DSP rendered to seamless 48 kHz loops
    with exact periodic boundaries, balanced EQ, and verified headroom.

Outputs:
  - Content/Audio/Samples/*.wav (21 files, 48 kHz, 16-bit stereo PCM)
  - Saved/AudioSources/bank_report.txt (loop-seam, peak, RMS, DC metrics)
"""

from __future__ import annotations

import math
import os
import sys
import urllib.request
import subprocess
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, filtfilt, sosfiltfilt, resample_poly

SR = 48000
ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "AudioSources"
OUT_DIR = ROOT / "Content" / "Audio" / "Samples"

COMMONS_SOURCES = [
    (
        "huracan_auto.opus",
        "https://upload.wikimedia.org/wikipedia/commons/2/21/"
        "Lamborghini_Huracan_Performante_with_modified_exhaust_-_engine_and_exhaust_sound_%28YouTube_2kZ3XTsrgbA%29.opus",
    ),
    (
        "huracan_fi_1.opus",
        "https://upload.wikimedia.org/wikipedia/commons/4/45/"
        "Lamborghini_Huracan_Performante_-_engine_and_exhaust_sound_%28YouTube_mgrAYKhz5gM%29.opus",
    ),
]


def ensure_sources() -> None:
    SRC_DIR.mkdir(parents=True, exist_ok=True)
    headers = {"User-Agent": "UnrealTourAudioPipeline/1.0 (https://github.com/UnrealTour)"}
    for opus_name, url in COMMONS_SOURCES:
        opus_path = SRC_DIR / opus_name
        wav_path = SRC_DIR / opus_name.replace(".opus", ".wav")
        if not opus_path.exists():
            print(f"[download] {opus_name}")
            req = urllib.request.Request(url, headers=headers)
            with urllib.request.urlopen(req, timeout=60) as r, open(opus_path, "wb") as f:
                f.write(r.read())
        if not wav_path.exists():
            print(f"[decode]   {opus_name} -> {wav_path.name}")
            subprocess.run(
                [
                    "ffmpeg", "-y", "-loglevel", "error",
                    "-i", str(opus_path),
                    "-ar", str(SR), "-ac", "2", "-c:a", "pcm_s16le",
                    str(wav_path),
                ],
                check=True,
            )


def load_wav(path: Path) -> np.ndarray:
    sr, data = wavfile.read(path)
    if sr != SR:
        raise ValueError(f"Expected {SR} Hz, got {sr} Hz in {path}")
    x = data.astype(np.float64) / 32768.0
    if x.ndim == 1:
        x = np.stack([x, x], axis=1)
    return x


def highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, hz / (SR * 0.5), btype="highpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, min(hz / (SR * 0.5), 0.95), btype="lowpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def bandpass(x: np.ndarray, lo: float, hi: float, order: int = 2) -> np.ndarray:
    sos = butter(order, [lo / (SR * 0.5), min(hi / (SR * 0.5), 0.95)], btype="bandpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def peaking_eq(x: np.ndarray, hz: float, q: float, gain_db: float, circular: bool = False) -> np.ndarray:
    if abs(gain_db) < 0.05:
        return x
    a = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * math.pi * hz / SR
    alpha = math.sin(w0) / (2.0 * q)
    b0 = 1.0 + alpha * a
    b1 = -2.0 * math.cos(w0)
    b2 = 1.0 - alpha * a
    a0 = 1.0 + alpha / a
    a1 = -2.0 * math.cos(w0)
    a2 = 1.0 - alpha / a
    b = np.array([b0 / a0, b1 / a0, b2 / a0])
    a_coef = np.array([1.0, a1 / a0, a2 / a0])
    if circular and len(x) >= 256:
        pad = min(len(x), 4096)
        ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
        y = filtfilt(b, a_coef, ext, axis=0)
        return y[pad : pad + len(x)]
    return filtfilt(b, a_coef, x, axis=0)


def resample_pitch(x: np.ndarray, ratio: float) -> np.ndarray:
    """Resample so pitch changes by `ratio` (>1 = higher pitch, shorter)."""
    if abs(ratio - 1.0) < 1e-4:
        return x.copy()
    n_in = len(x)
    n_out = max(16, int(round(n_in / ratio)))
    pos = np.linspace(0.0, n_in - 1.0, n_out)
    idx = np.floor(pos).astype(np.int64)
    frac = pos - idx
    idx1 = np.minimum(idx + 1, n_in - 1)
    out = x[idx] * (1.0 - frac[:, None]) + x[idx1] * frac[:, None]
    return out


def make_seamless_loop(
    src: np.ndarray,
    target_sec: float,
    period_hz: float | None = None,
    xfade_sec: float = 0.12,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Build a click-free, phase-aligned seamless loop from `src`.

    If `src` is shorter than `target_sec`, tiles overlapping Hann-windowed
    grains locked to integer multiples of `period_hz` so pitch stays steady
    without metallic comb artifacts. Finally applies a phase-aligned circular
    crossfade so sample[-1] flows seamlessly into sample[0].
    """
    if rng is None:
        rng = np.random.default_rng(42)

    n_target = int(round(target_sec * SR))
    if period_hz is not None and period_hz > 10.0:
        period_samples = SR / period_hz
        cycles = max(4, int(round(n_target / period_samples)))
        n_target = int(round(cycles * period_samples))

    xfade = min(int(round(xfade_sec * SR)), n_target // 4, len(src) // 3)
    if len(src) >= n_target + xfade:
        # Direct overlap-add circular crossfade from a long steady segment.
        best_shift = 0
        if period_hz is None:
            # Fine-align the crossfade seam using correlation on mono
            a = src[:xfade].mean(axis=1)
            search = min(int(0.025 * SR), len(src) - (n_target + xfade))
            if search > 8:
                best_corr = -1e18
                for s in range(0, search, 2):
                    b = src[n_target + s : n_target + s + xfade].mean(axis=1)
                    c = float(np.dot(a, b))
                    if c > best_corr:
                        best_corr = c
                        best_shift = s
        n_loop = n_target + best_shift
        if period_hz is not None and period_hz > 10.0:
            n_loop = n_target
        body = src[:n_loop].copy()
        tail = src[n_loop : n_loop + xfade]
        w = np.linspace(0.0, 1.0, xfade)[:, None]
        # Equal-power cosine crossfade
        w_in = np.sin(0.5 * math.pi * w)
        w_out = np.cos(0.5 * math.pi * w)
        body[:xfade] = body[:xfade] * w_in + tail * w_out
        return body

    # Short source segment: overlap-add period-locked grains into circular buffer.
    out = np.zeros((n_target, 2), dtype=np.float64)
    wsum = np.zeros((n_target, 1), dtype=np.float64)
    grain_len = min(len(src), int(round(0.32 * SR)))
    if grain_len < 512:
        grain_len = len(src)
    hop = max(256, grain_len // 3)
    if period_hz is not None and period_hz > 10.0:
        period_s = SR / period_hz
        hop = max(int(round(period_s)), int(round(round(hop / period_s) * period_s)))
    win = np.hanning(grain_len)[:, None]

    # Pick slight randomized offsets inside src (quantized to period) to avoid robotic repetition
    max_off = max(0, len(src) - grain_len)
    pos = 0
    while pos < n_target:
        if max_off > 0:
            off = int(rng.integers(0, max_off + 1))
            if period_hz is not None and period_hz > 10.0:
                period_s = SR / period_hz
                off = int(round(round(off / period_s) * period_s))
                off = min(off, max_off)
        else:
            off = 0
        grain = src[off : off + grain_len] * win
        idx = (pos + np.arange(grain_len)) % n_target
        out[idx] += grain
        wsum[idx] += win
        pos += hop
    out /= np.maximum(wsum, 1e-6)
    return out


def periodic_noise(n: int, rng: np.random.Generator, lo_hz: float, hi_hz: float, tilt: float = 0.0) -> np.ndarray:
    """Generate exact-periodic bandlimited stereo noise in frequency domain (ZERO loop seam!)."""
    freqs = np.fft.rfftfreq(n, 1.0 / SR)
    out = np.zeros((n, 2), dtype=np.float64)
    mask = (freqs >= lo_hz) & (freqs <= hi_hz)
    # Smooth band edges
    env = np.zeros_like(freqs)
    env[mask] = 1.0
    if tilt != 0.0:
        env[mask] *= (freqs[mask] / max(lo_hz, 1.0)) ** tilt
    # Roll-off edges smoothly
    lo_edge = (freqs >= lo_hz * 0.7) & (freqs < lo_hz)
    if np.any(lo_edge):
        env[lo_edge] = 0.5 * (1.0 - np.cos(math.pi * (freqs[lo_edge] - lo_hz * 0.7) / (lo_hz * 0.3)))
    hi_edge = (freqs > hi_hz) & (freqs <= min(hi_hz * 1.35, SR * 0.48))
    if np.any(hi_edge):
        env[hi_edge] = 0.5 * (1.0 + np.cos(math.pi * (freqs[hi_edge] - hi_hz) / (hi_hz * 0.35)))
    for ch in range(2):
        phases = rng.uniform(0.0, 2.0 * math.pi, size=len(freqs))
        spec = env * np.exp(1j * phases)
        spec[0] = 0.0
        out[:, ch] = np.fft.irfft(spec, n=n)
    rms = np.sqrt(np.mean(out**2)) + 1e-12
    return out / rms


def normalize_and_master(x: np.ndarray, target_rms_db: float = -16.0, max_peak_db: float = -2.0) -> np.ndarray:
    """Remove DC, normalize RMS, soft-limit peaks cleanly."""
    x = x - np.mean(x, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(x**2)))
    if rms > 1e-9:
        target_rms = 10.0 ** (target_rms_db / 20.0)
        x = x * (target_rms / rms)
    # Gentle soft-clip only above max_peak_db
    ceil = 10.0 ** (max_peak_db / 20.0)
    peak = float(np.max(np.abs(x)))
    if peak > ceil:
        x = x * (ceil / peak)
    # Final DC clean
    x = x - np.mean(x, axis=0, keepdims=True)
    return x


def write_sample(name: str, x: np.ndarray, is_loop: bool, report: list[str]) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    pcm = np.clip(np.round(x * 32767.0), -32767, 32767).astype(np.int16)
    path = OUT_DIR / name
    wavfile.write(path, SR, pcm)

    xf = pcm.astype(np.float64) / 32768.0
    peak = float(np.max(np.abs(xf)))
    rms = float(np.sqrt(np.mean(xf**2)))
    dc = float(np.max(np.abs(np.mean(xf, axis=0))))
    # True click metric across loop wrap: compare wrap step against local slope
    if is_loop and len(xf) > 4:
        pred0 = 2.0 * xf[-1] - xf[-2]
        seam = float(np.max(np.abs(xf[0] - pred0)))
        interior_d2 = float(np.percentile(np.abs(xf[2:] - 2.0 * xf[1:-1] + xf[:-2]), 99.5))
        seam_ratio = seam / max(interior_d2, 1e-6)
    else:
        seam = 0.0
        seam_ratio = 0.0
    peak_db = 20.0 * math.log10(max(peak, 1e-9))
    rms_db = 20.0 * math.log10(max(rms, 1e-9))
    dur = len(xf) / SR
    line = (
        f"{name:28s}  {dur:4.2f}s  rms={rms_db:6.2f}dBFS  peak={peak_db:6.2f}dBFS  "
        f"dc={dc:.6f}  seam={seam:.5f} ({seam_ratio:4.2f}x)  {'LOOP' if is_loop else 'SHOT'}"
    )
    print("  " + line)
    report.append(line)


def build_gt3_v10_bank(auto_wav: np.ndarray, fi_wav: np.ndarray, report: list[str]) -> None:
    print("\n[1/3] Building Huracan GT3 EVO2 (5.2L NA V10) sample bank...")
    rng = np.random.default_rng(1010)

    def sl(wav: np.ndarray, t0: float, t1: float) -> np.ndarray:
        return wav[int(t0 * SR) : int(t1 * SR)].copy()

    # --- ON-THROTTLE 5-BAND V10 LOOPS (from real Huracan 5.2L V10 dyno/exhaust) ---
    # Band 1: 1450 RPM race idle (huracan_auto 0.50..2.45s, bank ~65Hz -> 1560 RPM)
    seg_idle = sl(auto_wav, 0.50, 2.45)
    seg_idle = resample_pitch(seg_idle, 1450.0 / 1560.0)
    seg_idle = highpass(seg_idle, 32.0)
    seg_idle = peaking_eq(seg_idle, 120.0, 1.2, 2.5)
    seg_idle = peaking_eq(seg_idle, 360.0, 1.0, 2.0)
    seg_idle = peaking_eq(seg_idle, 3600.0, 1.4, -3.0)
    loop_idle = make_seamless_loop(seg_idle, 1.50, period_hz=1450.0 / 24.0, rng=rng)
    write_sample("gt3_v10_on_1450.wav", normalize_and_master(loop_idle, -16.5, -2.5), True, report)

    # Band 2: 2800 RPM low-mid bark (huracan_auto 19.35..20.55s, ~2400 RPM -> pitch to 2800)
    seg_2800 = sl(auto_wav, 19.35, 20.55)
    seg_2800 = resample_pitch(seg_2800, 2800.0 / 2400.0)
    seg_2800 = highpass(seg_2800, 42.0)
    seg_2800 = peaking_eq(seg_2800, 233.0, 1.4, 2.5)
    seg_2800 = peaking_eq(seg_2800, 700.0, 1.2, 3.0)
    seg_2800 = peaking_eq(seg_2800, 3800.0, 1.5, -2.5)
    loop_2800 = make_seamless_loop(seg_2800, 1.35, period_hz=2800.0 / 24.0, rng=rng)
    write_sample("gt3_v10_on_2800.wav", normalize_and_master(loop_2800, -15.5, -2.0), True, report)

    # Band 3: 4400 RPM muscular mid-range V10 roar (huracan_auto 9.65..10.85s, ~4600 RPM -> 4400)
    seg_4400 = sl(auto_wav, 9.65, 10.85)
    seg_4400 = resample_pitch(seg_4400, 4400.0 / 4600.0)
    seg_4400 = highpass(seg_4400, 55.0)
    seg_4400 = peaking_eq(seg_4400, 367.0, 1.3, 2.5)
    seg_4400 = peaking_eq(seg_4400, 1100.0, 1.1, 3.5)
    seg_4400 = peaking_eq(seg_4400, 4200.0, 1.5, -2.5)
    loop_4400 = make_seamless_loop(seg_4400, 1.30, period_hz=4400.0 / 24.0, rng=rng)
    write_sample("gt3_v10_on_4400.wav", normalize_and_master(loop_4400, -15.0, -2.0), True, report)

    # Band 4: 6200 RPM piercing upper-mid V10 wail (huracan_auto 5.65..6.35s, ~6350 RPM -> 6200)
    seg_6200 = sl(auto_wav, 5.65, 6.35)
    seg_6200 = resample_pitch(seg_6200, 6200.0 / 6350.0)
    seg_6200 = highpass(seg_6200, 70.0)
    seg_6200 = peaking_eq(seg_6200, 517.0, 1.4, 2.0)
    seg_6200 = peaking_eq(seg_6200, 1550.0, 1.2, 3.0)
    seg_6200 = peaking_eq(seg_6200, 4500.0, 1.4, -3.0)
    loop_6200 = make_seamless_loop(seg_6200, 1.25, period_hz=6200.0 / 24.0, rng=rng)
    write_sample("gt3_v10_on_6200.wav", normalize_and_master(loop_6200, -14.5, -2.0), True, report)

    # Band 5: 7800 RPM screaming GT3 V10 redline howl (huracan_auto 7.50..8.12s, ~7150 RPM -> 7800)
    seg_7800 = sl(auto_wav, 7.50, 8.12)
    seg_7800 = resample_pitch(seg_7800, 7800.0 / 7150.0)
    seg_7800 = highpass(seg_7800, 85.0)
    seg_7800 = peaking_eq(seg_7800, 650.0, 1.3, 2.0)
    seg_7800 = peaking_eq(seg_7800, 1950.0, 1.1, 3.5)
    seg_7800 = peaking_eq(seg_7800, 4800.0, 1.4, -3.5)
    loop_7800 = make_seamless_loop(seg_7800, 1.25, period_hz=7800.0 / 24.0, rng=rng)
    write_sample("gt3_v10_on_7800.wav", normalize_and_master(loop_7800, -14.0, -2.0), True, report)

    # --- OFF-THROTTLE OVERRUN / DECELERATION 3-BAND LOOPS ---
    # Derived from real Huracan off-load/coast segments + hollow exhaust EQ shaping
    # so lifting off throttle drops upper-mid combustion pressure and reveals metallic bank overrun.
    seg_off_lo = sl(fi_wav, 398.6, 400.2)
    seg_off_lo = resample_pitch(seg_off_lo, 2600.0 / 1800.0)
    seg_off_lo = highpass(seg_off_lo, 45.0)
    seg_off_lo = lowpass(seg_off_lo, 2800.0)
    seg_off_lo = peaking_eq(seg_off_lo, 190.0, 1.3, 3.0)
    seg_off_lo = peaking_eq(seg_off_lo, 950.0, 1.1, -4.5)
    loop_off_2600 = make_seamless_loop(seg_off_lo, 1.35, period_hz=2600.0 / 24.0, rng=rng)
    write_sample("gt3_v10_off_2600.wav", normalize_and_master(loop_off_2600, -17.5, -3.0), True, report)

    seg_off_mid = sl(auto_wav, 11.95, 12.65)
    seg_off_mid = resample_pitch(seg_off_mid, 4800.0 / 5400.0)
    seg_off_mid = highpass(seg_off_mid, 65.0)
    seg_off_mid = lowpass(seg_off_mid, 3400.0)
    seg_off_mid = peaking_eq(seg_off_mid, 380.0, 1.4, 2.5)
    seg_off_mid = peaking_eq(seg_off_mid, 1400.0, 1.0, -4.0)
    loop_off_4800 = make_seamless_loop(seg_off_mid, 1.25, period_hz=4800.0 / 24.0, rng=rng)
    write_sample("gt3_v10_off_4800.wav", normalize_and_master(loop_off_4800, -17.0, -3.0), True, report)

    seg_off_hi = sl(auto_wav, 8.15, 8.65)
    seg_off_hi = resample_pitch(seg_off_hi, 7200.0 / 6100.0)
    seg_off_hi = highpass(seg_off_hi, 85.0)
    seg_off_hi = lowpass(seg_off_hi, 4200.0)
    seg_off_hi = peaking_eq(seg_off_hi, 600.0, 1.5, 2.0)
    seg_off_hi = peaking_eq(seg_off_hi, 2100.0, 1.1, -4.0)
    loop_off_7200 = make_seamless_loop(seg_off_hi, 1.20, period_hz=7200.0 / 24.0, rng=rng)
    write_sample("gt3_v10_off_7200.wav", normalize_and_master(loop_off_7200, -16.5, -3.0), True, report)

    # --- STRAIGHT-CUT SEQUENTIAL GEARBOX WHINE (GT3 Xtrac transmission) ---
    # Exact periodic 1.2s stereo loop with nominal 1000 Hz primary spur-gear mesh,
    # 2nd/3rd harmonics, shaft-rate sidebands (exact integer cycles), and aluminium casing air.
    n_gb = int(1.20 * SR)
    t = np.arange(n_gb) / SR
    f_mesh = 1000.0  # exact integer cycles in 1.2s (1200 cycles)
    f_shaft = 50.0   # exact integer cycles (60 cycles) -> sidebands at 950/1050 Hz
    gb = np.zeros((n_gb, 2), dtype=np.float64)
    for ch, ph_off in enumerate((0.0, 0.37)):
        # Slight FM modulation from tooth-spacing eccentricity
        fm = 0.045 * np.sin(2.0 * math.pi * f_shaft * t + ph_off)
        s1 = 1.00 * np.sin(2.0 * math.pi * f_mesh * t + fm + ph_off)
        s1_sb = 0.22 * np.sin(2.0 * math.pi * (f_mesh - f_shaft) * t + ph_off * 1.3) + \
                0.22 * np.sin(2.0 * math.pi * (f_mesh + f_shaft) * t + ph_off * 0.7)
        s2 = 0.36 * np.sin(2.0 * math.pi * 2.0 * f_mesh * t + 1.8 * fm + 0.5 + ph_off)
        s3 = 0.11 * np.sin(2.0 * math.pi * 3.0 * f_mesh * t + 2.4 * fm + 1.1 + ph_off)
        # Secondary pinion whine at 0.65x
        s_pin = 0.28 * np.sin(2.0 * math.pi * 650.0 * t + ph_off * 1.7)
        gb[:, ch] = s1 + s1_sb + s2 + s3 + s_pin
    # Add subtle metallic gear-casing friction noise around mesh band
    gb_noise = periodic_noise(n_gb, rng, 650.0, 3200.0, tilt=-0.3) * 0.16
    gb = gb + gb_noise
    gb = peaking_eq(gb, 1000.0, 2.2, 2.5, circular=True)
    gb = peaking_eq(gb, 3400.0, 1.5, -4.0, circular=True)
    write_sample("gt3_gearbox_whine.wav", normalize_and_master(gb, -16.0, -2.5), True, report)

    # --- CRISP ONE-SHOTS: UPSHIFT BARK, DOWNSHIFT BLIP, EXHAUST POP ---
    # 1) Upshift ignition-cut bark + pneumatic dog-ring clunk (0.28s)
    n_up = int(0.28 * SR)
    tu = np.arange(n_up) / SR
    # Real Huracan upshift transient blended with crisp mechanical clunk + exhaust crack
    real_shift = sl(auto_wav, 5.06, 5.34)[:n_up]
    env_up = np.exp(-tu / 0.065) * (1.0 - np.exp(-tu / 0.0025))
    clunk_f = 165.0 * (1.0 + 0.45 * np.exp(-tu / 0.015))
    clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.022)[:, None]
    crack_n = rng.standard_normal((n_up, 2))
    crack = (
        bandpass(crack_n, 140.0, 650.0) * 1.1
        + bandpass(crack_n, 900.0, 3200.0) * 0.75
    ) * (np.exp(-tu / 0.018)[:, None] * (1.0 - np.exp(-tu / 0.0012))[:, None])
    up = real_shift * env_up[:, None] * 0.65 + clunk * 0.55 + crack * 0.95
    # Clean zero fade-out at tail
    fade = np.linspace(1.0, 0.0, int(0.03 * SR))[:, None]
    up[-len(fade):] *= fade
    write_sample("gt3_upshift_bark.wav", normalize_and_master(up, -14.0, -1.5), False, report)

    # 2) Downshift auto-blip throttle bark (0.32s)
    n_dn = int(0.32 * SR)
    td = np.arange(n_dn) / SR
    real_blip = sl(auto_wav, 6.18, 6.50)[:n_dn]
    env_dn = np.sin(math.pi * np.minimum(td / 0.24, 1.0)) ** 1.3 * np.exp(-td / 0.14)
    mech_dn = np.sin(2.0 * math.pi * 128.0 * td)[:, None] * np.exp(-td / 0.024)[:, None]
    dn = real_blip * env_dn[:, None] * 1.15 + mech_dn * 0.45
    dn = highpass(dn, 45.0)
    dn[-len(fade):] *= fade
    write_sample("gt3_downshift_blip.wav", normalize_and_master(dn, -14.5, -1.5), False, report)

    # 3) Overrun exhaust pop / crackle (0.24s)
    n_pop = int(0.24 * SR)
    tp = np.arange(n_pop) / SR
    pn = rng.standard_normal((n_pop, 2))
    pop_body = bandpass(pn, 90.0, 420.0) * np.exp(-tp / 0.028)[:, None] * 1.4
    pop_snap = bandpass(pn, 700.0, 3400.0) * np.exp(-tp / 0.009)[:, None] * 1.1
    pop_tail = bandpass(pn, 180.0, 1200.0) * np.exp(-tp / 0.060)[:, None] * 0.35
    pop = (pop_body + pop_snap + pop_tail) * (1.0 - np.exp(-tp / 0.0010))[:, None]
    pop[-len(fade):] *= fade
    write_sample("gt3_exhaust_pop.wav", normalize_and_master(pop, -15.0, -1.5), False, report)


def build_su7_ultra_ev_bank(report: list[str]) -> None:
    print("\n[2/3] Building Xiaomi SU7 Ultra (Tri-Motor Track EV) sample bank...")
    rng = np.random.default_rng(2026)

    # 1) Low/mid-speed 800V SiC inverter & stator hum (nominal 400 Hz, 1.50s exact periodic)
    n_lo = int(1.50 * SR)
    t = np.arange(n_lo) / SR
    ev_lo = np.zeros((n_lo, 2), dtype=np.float64)
    # Tri-motor harmonic stack: base 400 Hz + sub-stator 200 Hz + 5th/7th/12th orders
    # with subtle L/R dual-rear-motor chorus detuning (exact integer cycles over 1.50s -> 0.667 Hz step!)
    for ch, detune in enumerate((0.0, 4.0 / 3.0)):
        f0 = 400.0 + detune
        s = (
            0.42 * np.sin(2.0 * math.pi * (200.0 + detune * 0.5) * t)
            + 1.00 * np.sin(2.0 * math.pi * f0 * t)
            + 0.48 * np.sin(2.0 * math.pi * (f0 * 1.5) * t + 0.4)
            + 0.32 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 0.9)
            + 0.16 * np.sin(2.0 * math.pi * (f0 * 3.0) * t + 1.5)
            + 0.08 * np.sin(2.0 * math.pi * (f0 * 4.5) * t + 2.1)
        )
        # Subtle 800V inverter PWM sideband shimmer
        pwm = 0.07 * np.sin(2.0 * math.pi * (2400.0 + detune * 3.0) * t) * (0.7 + 0.3 * np.sin(2.0 * math.pi * 4.0 * t))
        ev_lo[:, ch] = s + pwm
    ev_lo += periodic_noise(n_lo, rng, 180.0, 1800.0, tilt=-0.4) * 0.14
    ev_lo = peaking_eq(ev_lo, 400.0, 1.4, 2.0, circular=True)
    ev_lo = peaking_eq(ev_lo, 3200.0, 1.5, -4.5, circular=True)
    write_sample("ev_su7_inverter_low.wav", normalize_and_master(ev_lo, -16.5, -2.5), True, report)

    # 2) High-speed tri-motor rotor whine (nominal 1100 Hz, 1.50s exact periodic)
    # Distinct futuristic hyper-EV track shriek (rear dual V8s + front V6s slight ratio spread!)
    n_hi = int(1.50 * SR)
    t = np.arange(n_hi) / SR
    ev_hi = np.zeros((n_hi, 2), dtype=np.float64)
    for ch, detune in enumerate((0.0, 4.0 / 3.0)):
        f_rear = 1100.0 + detune
        f_front = 960.0 - detune * 0.5  # front motor different gear ratio -> iconic tri-motor chord!
        s = (
            0.95 * np.sin(2.0 * math.pi * f_rear * t)
            + 0.55 * np.sin(2.0 * math.pi * f_front * t + 0.7)
            + 0.38 * np.sin(2.0 * math.pi * (f_rear * 2.0) * t + 0.3)
            + 0.22 * np.sin(2.0 * math.pi * (f_front * 2.0) * t + 1.1)
            + 0.14 * np.sin(2.0 * math.pi * (f_rear * 0.5) * t + 0.2)
            + 0.10 * np.sin(2.0 * math.pi * (f_rear * 3.0) * t + 1.9)
        )
        ev_hi[:, ch] = s
    ev_hi += periodic_noise(n_hi, rng, 500.0, 3800.0, tilt=-0.5) * 0.12
    ev_hi = peaking_eq(ev_hi, 1100.0, 1.8, 2.0, circular=True)
    ev_hi = peaking_eq(ev_hi, 3800.0, 1.4, -4.0, circular=True)
    write_sample("ev_su7_motor_high.wav", normalize_and_master(ev_hi, -16.0, -2.5), True, report)

    # 3) Regenerative braking pitch/timbre whine (nominal 850 Hz, 1.50s exact periodic)
    # Slightly hollow, phase-inverted upper-harmonic character unmistakable under braking/lift.
    n_rg = int(1.50 * SR)
    t = np.arange(n_rg) / SR
    ev_rg = np.zeros((n_rg, 2), dtype=np.float64)
    for ch, detune in enumerate((0.0, -8.0 / 3.0)):
        f0 = 848.0 + detune  # every harmonic (0.5x, 1x, 1.25x, 2x, 3x) has exact integer cycles in 1.50s!
        s = (
            0.85 * np.sin(2.0 * math.pi * f0 * t)
            + 0.52 * np.sin(2.0 * math.pi * (f0 * 1.25) * t + 0.5)  # minor-third/fourth regen interval
            + 0.30 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 1.2)
            + 0.18 * np.sin(2.0 * math.pi * (f0 * 0.5) * t + 0.8)
            + 0.10 * np.sin(2.0 * math.pi * (f0 * 3.0) * t + 2.0)
        )
        ev_rg[:, ch] = s
    ev_rg += periodic_noise(n_rg, rng, 400.0, 2800.0, tilt=-0.3) * 0.15
    ev_rg = peaking_eq(ev_rg, 3500.0, 1.5, -4.5, circular=True)
    write_sample("ev_su7_regen_whine.wav", normalize_and_master(ev_rg, -16.5, -2.5), True, report)

    # 4) High-torque electric power surge resonance (nominal 520 Hz, 1.50s exact periodic)
    # Visceral electromagnetic load growl/harmonic enrichment when flooring 1,330 kW!
    n_tq = int(1.50 * SR)
    t = np.arange(n_tq) / SR
    ev_tq = np.zeros((n_tq, 2), dtype=np.float64)
    for ch, detune in enumerate((0.0, 4.0 / 3.0)):
        f0 = 520.0 + detune
        raw = (
            0.85 * np.sin(2.0 * math.pi * (f0 * 0.5) * t)
            + 1.00 * np.sin(2.0 * math.pi * f0 * t)
            + 0.55 * np.sin(2.0 * math.pi * (f0 * 1.5) * t + 0.3)
            + 0.30 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 0.8)
        )
        # Gentle magnetic-saturation odd harmonics (clean, warm, zero buzz)
        ev_tq[:, ch] = np.tanh(raw * 1.25)
    ev_tq += periodic_noise(n_tq, rng, 120.0, 1400.0, tilt=-0.5) * 0.22
    ev_tq = peaking_eq(ev_tq, 260.0, 1.2, 3.0, circular=True)
    ev_tq = peaking_eq(ev_tq, 3000.0, 1.4, -5.0, circular=True)
    write_sample("ev_su7_torque_surge.wav", normalize_and_master(ev_tq, -16.0, -2.5), True, report)


def build_track_and_chassis_bank(report: list[str]) -> None:
    print("\n[3/3] Building shared race-car chassis & track audio bank...")
    rng = np.random.default_rng(3030)

    # 1) Asphalt tire rolling bed (2.0s exact periodic stereo)
    n_roll = int(2.00 * SR)
    roll = (
        periodic_noise(n_roll, rng, 45.0, 180.0, tilt=-0.3) * 1.10
        + periodic_noise(n_roll, rng, 180.0, 750.0, tilt=-0.4) * 0.75
        + periodic_noise(n_roll, rng, 750.0, 2400.0, tilt=-0.7) * 0.30
    )
    roll = peaking_eq(roll, 110.0, 1.1, 2.5, circular=True)
    roll = peaking_eq(roll, 2800.0, 1.2, -4.0, circular=True)
    write_sample("track_tire_roll.wav", normalize_and_master(roll, -17.0, -3.0), True, report)

    # 2) Progressive tire scrub near grip limit (1.5s exact periodic stereo)
    # Gritty rubber shear texture (broadband mid-band friction, NOT a pure sine whistle!)
    n_sc = int(1.50 * SR)
    t = np.arange(n_sc) / SR
    mod = 0.82 + 0.18 * np.sin(2.0 * math.pi * 6.0 * t)[:, None]
    scrub = (
        periodic_noise(n_sc, rng, 320.0, 1150.0, tilt=-0.1) * 0.95
        + periodic_noise(n_sc, rng, 1150.0, 2600.0, tilt=-0.3) * 0.65
        + periodic_noise(n_sc, rng, 70.0, 240.0, tilt=-0.2) * 0.45
    ) * mod
    scrub = peaking_eq(scrub, 880.0, 1.6, 3.0, circular=True)
    scrub = peaking_eq(scrub, 3800.0, 1.4, -5.0, circular=True)
    write_sample("track_tire_scrub.wav", normalize_and_master(scrub, -16.0, -2.5), True, report)

    # 3) High-slip tire squeal / howl on slide or lockup (1.5s exact periodic stereo)
    # Realistic racing-slick stick-slip resonance: multi-mode filtered friction + slight organic FM wander
    n_sq = int(1.50 * SR)
    t = np.arange(n_sq) / SR
    # Narrowband resonant friction bands + organic pitch wander
    base_fr = periodic_noise(n_sq, rng, 550.0, 2600.0, tilt=-0.2) * 0.75
    squeal = base_fr.copy()
    for ch, off in enumerate((0.0, 0.41)):
        wob = 12.0 * np.sin(2.0 * math.pi * 4.0 * t + off) + 7.0 * np.sin(2.0 * math.pi * 10.0 * t + 1.3 * off)
        ph1 = 2.0 * math.pi * np.cumsum(940.0 + wob) / SR
        ph2 = 2.0 * math.pi * np.cumsum(1360.0 - 0.8 * wob) / SR
        # Wrap gently via periodic carrier + resonant noise
        tone = (
            0.35 * np.sin(2.0 * math.pi * 940.0 * t + 0.35 * np.sin(2.0 * math.pi * 4.0 * t + off))
            + 0.24 * np.sin(2.0 * math.pi * 1360.0 * t + 0.25 * np.sin(2.0 * math.pi * 6.0 * t + 1.1 * off))
        )
        # Amplitude-modulate tone with broadband rubber grain so it never sounds like a synthetic beep
        grain = 0.65 + 0.35 * np.tanh(base_fr[:, ch] * 1.4)
        squeal[:, ch] = base_fr[:, ch] * 0.85 + tone * grain
    squeal = peaking_eq(squeal, 1050.0, 1.8, 3.0, circular=True)
    squeal = peaking_eq(squeal, 3600.0, 1.5, -5.0, circular=True)
    write_sample("track_tire_squeal.wav", normalize_and_master(squeal, -15.5, -2.5), True, report)

    # 4) Serrated kerb rumble / thump (1.20s exact periodic, nominal 30 impacts/sec -> 36 impacts in 1.2s)
    # Playback pitch scales cleanly with SpeedKph so rib spacing locks to real track kerbs!
    n_kb = int(1.20 * SR)
    t = np.arange(n_kb) / SR
    f_rib = 30.0  # 30 ribs/sec at reference speed (~54 km/h for 0.5m ribs)
    phase = (t * f_rib) % 1.0
    pulse = np.exp(-phase / 0.18) * (1.0 - np.exp(-phase / 0.02))
    # Low suspension thump + mid rubber knock + slight surface grit
    thump = np.sin(2.0 * math.pi * 75.0 * t)[:, None] * (0.45 + 0.55 * pulse[:, None])
    knock_n = periodic_noise(n_kb, rng, 110.0, 620.0, tilt=-0.2) * (0.35 + 0.95 * pulse[:, None])
    grit_n = periodic_noise(n_kb, rng, 620.0, 2200.0, tilt=-0.5) * (0.20 + 0.55 * pulse[:, None])
    kerb = thump * 0.90 + knock_n * 0.85 + grit_n * 0.35
    kerb = peaking_eq(kerb, 95.0, 1.2, 3.5, circular=True)
    kerb = peaking_eq(kerb, 2800.0, 1.4, -4.5, circular=True)
    write_sample("track_kerb_rumble.wav", normalize_and_master(kerb, -14.5, -2.0), True, report)

    # 5) Off-track grass/turf rolling rumble (1.80s exact periodic stereo)
    # Warm, muted low-mid soil/turf thrum + soft organic low-passed brush texture.
    # Steeply low-passed below 680 Hz so there is ZERO harsh "shashasha" high-frequency hiss!
    n_gr = int(1.80 * SR)
    t_gr = np.arange(n_gr) / SR
    undul = 0.86 + 0.14 * np.sin(2.0 * math.pi * (5.0 / 1.8) * t_gr)[:, None]
    turf = (
        periodic_noise(n_gr, rng, 42.0, 185.0, tilt=-0.2) * 1.15
        + periodic_noise(n_gr, rng, 185.0, 480.0, tilt=-0.7) * 0.42
    ) * undul
    # Circular 4th-order low-pass at 680 Hz to guarantee zero bright static/hiss
    pad = 4096
    sos_lp = butter(4, 680.0 / (SR * 0.5), btype="lowpass", output="sos")
    turf_ext = np.concatenate([turf[-pad:], turf, turf[:pad]], axis=0)
    turf = sosfiltfilt(sos_lp, turf_ext, axis=0)[pad : pad + n_gr]
    turf = peaking_eq(turf, 105.0, 1.1, 3.0, circular=True)
    write_sample("track_grass_turf.wav", normalize_and_master(turf, -16.5, -3.0), True, report)

    # 6) Off-track gravel trap texture (1.80s exact periodic stereo)
    # Distinct from grass: muted loose-stone bed + crisp discrete pebble/underfloor pings.
    n_lv = int(1.80 * SR)
    bed = periodic_noise(n_lv, rng, 65.0, 380.0, tilt=-0.3) * 0.85
    stones = np.zeros((n_lv, 2), dtype=np.float64)
    ping_len = int(0.016 * SR)
    pt = np.arange(ping_len) / SR
    for _ in range(110):
        pos = int(rng.integers(0, n_lv))
        ch = int(rng.integers(0, 2))
        f_st = float(rng.uniform(1350.0, 3600.0))
        amp = float(rng.uniform(0.35, 1.0))
        ping = amp * np.sin(2.0 * math.pi * f_st * pt) * np.exp(-pt / 0.0038)
        idx = (pos + np.arange(ping_len)) % n_lv
        stones[idx, ch] += ping
        stones[idx, 1 - ch] += ping * 0.25
    gravel = bed + stones * 0.65
    gravel = peaking_eq(gravel, 4200.0, 1.4, -3.5, circular=True)
    write_sample("track_gravel_loose.wav", normalize_and_master(gravel, -16.0, -2.5), True, report)

    # 6) High-speed aerodynamic wind rush (2.00s exact periodic stereo, smooth organic turbulence)
    n_wd = int(2.00 * SR)
    t = np.arange(n_wd) / SR
    gust_l = 0.84 + 0.16 * np.sin(2.0 * math.pi * 1.5 * t)
    gust_r = 0.84 + 0.16 * np.sin(2.0 * math.pi * 1.5 * t + 1.1)
    wind = (
        periodic_noise(n_wd, rng, 80.0, 380.0, tilt=-0.3) * 1.05
        + periodic_noise(n_wd, rng, 380.0, 1500.0, tilt=-0.5) * 0.72
        + periodic_noise(n_wd, rng, 1500.0, 4800.0, tilt=-0.8) * 0.28
    )
    wind[:, 0] *= gust_l
    wind[:, 1] *= gust_r
    wind = peaking_eq(wind, 240.0, 1.0, 2.0, circular=True)
    wind = peaking_eq(wind, 4200.0, 1.2, -3.5, circular=True)
    write_sample("track_aero_wind.wav", normalize_and_master(wind, -17.0, -3.0), True, report)

    # 7) Race brake disc bite & subtle pad friction (1.20s exact periodic stereo)
    n_bk = int(1.20 * SR)
    t = np.arange(n_bk) / SR
    disc_grit = (
        periodic_noise(n_bk, rng, 280.0, 1200.0, tilt=-0.2) * 0.80
        + periodic_noise(n_bk, rng, 1400.0, 3800.0, tilt=-0.4) * 0.60
    )
    # Subtle race carbon/cast-iron pad harmonic whisper (kept soft, never piercing)
    pad_ring = np.zeros((n_bk, 2), dtype=np.float64)
    for ch, off in enumerate((0.0, 0.55)):
        pad_ring[:, ch] = (
            0.14 * np.sin(2.0 * math.pi * 1850.0 * t + off)
            + 0.08 * np.sin(2.0 * math.pi * 2780.0 * t + 1.3 * off)
        ) * (0.75 + 0.25 * np.sin(2.0 * math.pi * 5.0 * t + off))
    brake = disc_grit + pad_ring
    brake = peaking_eq(brake, 3500.0, 1.4, -4.0, circular=True)
    write_sample("track_brake_bite.wav", normalize_and_master(brake, -16.5, -2.5), True, report)


def main() -> int:
    ensure_sources()
    auto_wav = load_wav(SRC_DIR / "huracan_auto.wav")
    fi_wav = load_wav(SRC_DIR / "huracan_fi_1.wav")
    report: list[str] = []

    build_gt3_v10_bank(auto_wav, fi_wav, report)
    build_su7_ultra_ev_bank(report)
    build_track_and_chassis_bank(report)

    report_path = SRC_DIR / "bank_report.txt"
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    total_bytes = sum(p.stat().st_size for p in OUT_DIR.glob("*.wav"))
    print(f"\nBuilt {len(report)} samples in {OUT_DIR} ({total_bytes / (1024*1024):.2f} MB total).")
    print(f"Metrics saved to {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
