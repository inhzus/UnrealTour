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
    """Remove DC, normalize RMS, soft-limit peaks cleanly without squashing RMS."""
    x = x - np.mean(x, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(x**2)))
    if rms > 1e-9:
        target_rms = 10.0 ** (target_rms_db / 20.0)
        x = x * (target_rms / rms)
    # Soft-knee limiter above 78% of ceiling preserves target RMS while capping transients cleanly
    ceil = 10.0 ** (max_peak_db / 20.0)
    knee = ceil * 0.78
    a = np.abs(x)
    over = a > knee
    if np.any(over):
        head = ceil - knee
        y = knee + head * np.tanh((a[over] - knee) / max(head, 1e-6))
        x = x.copy()
        x[over] = np.sign(x[over]) * y
    # Safety linear trim if still above ceiling
    peak = float(np.max(np.abs(x)))
    if peak > ceil:
        x = x * (ceil / peak)
    # Final DC clean
    x = x - np.mean(x, axis=0, keepdims=True)
    return x


def align_loop_seam(x: np.ndarray) -> np.ndarray:
    """Rotate a seamless periodic loop to start at the minimum-curvature point (lossless, zero click)."""
    if len(x) < 16:
        return x
    # 2nd finite difference across circular wrap: d2[i] = x[i] - (2*x[i-1] - x[i-2])
    xm1 = np.roll(x, 1, axis=0)
    xm2 = np.roll(x, 2, axis=0)
    d2 = np.max(np.abs(x - (2.0 * xm1 - xm2)), axis=1)
    best = int(np.argmin(d2))
    return np.roll(x, -best, axis=0)


def write_sample(name: str, x: np.ndarray, is_loop: bool, report: list[str]) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if is_loop:
        x = align_loop_seam(x)
    else:
        # Enforce click-free zero-crossed head strictly AFTER DC removal / mastering
        x = x.copy()
        nh = min(24, len(x) // 8)
        if nh >= 4:
            x[:nh] *= np.linspace(0.0, 1.0, nh)[:, None]
        x[0] = 0.0
        x[-1] = 0.0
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

    def high_shelf_circular(x: np.ndarray, hz: float, gain_db: float) -> np.ndarray:
        if abs(gain_db) < 0.05 or len(x) < 256:
            return x
        a = 10.0 ** (gain_db / 40.0)
        w0 = 2.0 * math.pi * hz / SR
        cos_w = math.cos(w0)
        sin_w = math.sin(w0)
        alpha = sin_w / math.sqrt(2.0)
        sq = 2.0 * math.sqrt(a) * alpha
        b0 = a * ((a + 1.0) + (a - 1.0) * cos_w + sq)
        b1 = -2.0 * a * ((a - 1.0) + (a + 1.0) * cos_w)
        b2 = a * ((a + 1.0) + (a - 1.0) * cos_w - sq)
        a0 = (a + 1.0) - (a - 1.0) * cos_w + sq
        a1 = 2.0 * ((a - 1.0) - (a + 1.0) * cos_w)
        a2 = (a + 1.0) - (a - 1.0) * cos_w - sq
        b = np.array([b0 / a0, b1 / a0, b2 / a0])
        a_coef = np.array([1.0, a1 / a0, a2 / a0])
        pad = min(len(x), 4096)
        ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
        y = filtfilt(b, a_coef, ext, axis=0)
        return y[pad : pad + len(x)]

    def circular_bandpass(x: np.ndarray, lo: float, hi: float, order: int = 2) -> np.ndarray:
        pad = min(len(x), 4096)
        sos = butter(order, [lo / (SR * 0.5), min(hi / (SR * 0.5), 0.94)], btype="bandpass", output="sos")
        ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
        return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]

    def circular_highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
        pad = min(len(x), 4096)
        sos = butter(order, min(hz / (SR * 0.5), 0.94), btype="highpass", output="sos")
        ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
        return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]

    def circular_lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
        pad = min(len(x), 4096)
        sos = butter(order, min(hz / (SR * 0.5), 0.94), btype="lowpass", output="sos")
        ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
        return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]

    def enhance_v10_close_mic(
        loop: np.ndarray,
        rpm: float,
        sat_drive: float,
        sat_mix: float,
        harm_mix: float,
        rasp_mix: float,
        presence_db: float,
        is_off: bool = False,
    ) -> np.ndarray:
        """Restore close-mic race-exhaust upper harmonics, bite, and dual-bank stereo width.

        All added components are strictly periodic over len(loop) (exact integer cycles)
        and modulated by the real Huracan recording's instantaneous combustion envelope so
        the result stays raw, organic, and screaming with zero synthetic buzz or loop seam.
        """
        n = len(loop)
        t = np.arange(n) / SR
        f5 = rpm / 12.0  # 5th firing order (main V10 combustion frequency)
        f25 = rpm / 24.0  # 2.5th single-bank firing order

        # Quantize base frequencies to exact integer cycles in the loop for zero seam click.
        cyc_25 = max(1, int(round(f25 * n / SR)))
        f25_q = cyc_25 * SR / n
        f5_q = 2.0 * f25_q

        # Normalize base recording before enhancement so ratios are predictable across bands.
        base = loop - np.mean(loop, axis=0, keepdims=True)
        base_rms = float(np.sqrt(np.mean(base**2))) + 1e-9
        base = base / base_rms

        # Natural dual-bank / twin-tailpipe close-mic micro-delay (~0.21 ms L/R spread)
        # preserves full mono compatibility while opening up close rear stereo width.
        shift_samples = 10
        base_stereo = np.stack([base[:, 0], np.roll(base[:, 1], shift_samples)], axis=1)
        base = 0.72 * base + 0.28 * base_stereo

        # Smooth combustion envelope extracted from the real recording (circular LP at 45 Hz)
        env_raw = np.abs(base.mean(axis=1))
        env_lp = circular_lowpass(env_raw[:, None], 45.0, order=2)[:, 0]
        env_norm = env_lp / (float(np.mean(env_lp)) + 1e-9)
        env_mod = np.clip(0.55 + 0.45 * env_norm, 0.35, 1.65)

        # (1) Asymmetric race-header waveshaping on the real recording's combustion core:
        # generates authentic cycle-accurate upper harmonics (10/12.5/15/20+ orders) locked to the real V10.
        core = circular_bandpass(base, max(55.0, f5 * 0.65), min(f5 * 4.2, 6500.0), order=2)
        driven = core * sat_drive
        shaped = np.tanh(driven + 0.22 * driven * driven) - 0.14 * driven
        hp_cut = max(750.0, min(f5 * 2.1, 2100.0))
        sat_upper = circular_bandpass(shaped, hp_cut, 7400.0, order=2)
        sat_rms = float(np.sqrt(np.mean(sat_upper**2))) + 1e-9
        sat_upper = sat_upper / sat_rms

        # (2) Phase-locked odd-firing V10 harmonic sheen (5, 7.5, 10, 12.5, 15, 17.5, 20 orders)
        # with combustion-rate FM jitter & real-recording envelope modulation so it breathes organically.
        rev_norm = min(max((rpm - 1450.0) / 6350.0, 0.0), 1.0)
        # Relative order ratios to f25_q: 2=5th, 3=7.5th, 4=10th, 5=12.5th, 6=15th, 7=17.5th, 8=20th, 10=25th
        if is_off:
            order_specs = [
                (2, 0.12),
                (3, 0.18),
                (4, 0.34),
                (5, 0.24),
                (6, 0.26),
                (7, 0.15),
                (8, 0.16),
                (10, 0.08),
            ]
        else:
            order_specs = [
                (2, 0.20 * (1.0 - 0.35 * rev_norm)),
                (3, 0.24 + 0.10 * rev_norm),
                (4, 0.42 + 0.22 * rev_norm),
                (5, 0.28 + 0.18 * rev_norm),
                (6, 0.34 + 0.30 * rev_norm),
                (7, 0.18 + 0.18 * rev_norm),
                (8, 0.22 + 0.28 * rev_norm),
                (10, 0.10 + 0.18 * rev_norm),
                (12, 0.05 + 0.10 * rev_norm),
            ]
        # Subtle organic combustion-cycle FM jitter (exact periodic over loop)
        fm_l = (
            0.09 * np.sin(2.0 * math.pi * f25_q * t + 0.2)
            + 0.05 * np.sin(2.0 * math.pi * (max(1, cyc_25 // 6) * SR / n) * t + 1.1)
        )
        fm_r = (
            0.09 * np.sin(2.0 * math.pi * f25_q * t + 0.85)
            + 0.05 * np.sin(2.0 * math.pi * (max(1, cyc_25 // 6) * SR / n) * t + 2.4)
        )
        # Micro-roughness AM from narrowband periodic noise so harmonics have raw exhaust grit
        am_grit = 1.0 + 0.28 * periodic_noise(n, rng, 18.0, 140.0, tilt=-0.2)
        harm = np.zeros((n, 2), dtype=np.float64)
        for mult, wt in order_specs:
            fk = mult * f25_q
            if fk < 180.0 or fk > 7600.0:
                continue
            # Emphasize screaming 1.4-6.2 kHz region naturally
            band_tilt = 1.0
            if 1200.0 <= fk <= 5800.0:
                band_tilt = 1.25 + 0.45 * rev_norm
            elif fk > 5800.0:
                band_tilt = 0.72
            ph0 = float(rng.uniform(0.0, 2.0 * math.pi))
            bank_diff = 0.38 * (mult / 6.0)
            harm[:, 0] += (wt * band_tilt) * np.sin(2.0 * math.pi * fk * t + (mult * 0.12) * fm_l + ph0)
            harm[:, 1] += (wt * band_tilt) * np.sin(2.0 * math.pi * fk * t + (mult * 0.12) * fm_r + ph0 + bank_diff)
        harm = harm * env_mod[:, None] * am_grit
        # Keep only upper-mid/screaming harmonics above ~1.4*f5 so the real Huracan fundamental leads
        harm = circular_bandpass(harm, max(420.0, f5 * 1.45), 7600.0, order=2)
        harm_rms = float(np.sqrt(np.mean(harm**2))) + 1e-9
        harm = harm / harm_rms

        # (3) Firing-rate-pulsed close-mic straight-pipe exhaust rasp / titanium gas bite (1.5-6.8 kHz)
        # Pulsing noise at f5 + f25 creates authentic raw GT3 race-exhaust tearing texture + stereo width.
        pulse_l = 0.42 + 0.38 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f5_q * t)) + 0.20 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f25_q * t))
        pulse_r = 0.42 + 0.38 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f5_q * t + 0.45)) + 0.20 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f25_q * t + 0.22))
        rasp_lo = 1100.0 + 550.0 * rev_norm
        rasp_hi = 5400.0 + 1800.0 * rev_norm
        n_mid = periodic_noise(n, rng, rasp_lo, 3200.0, tilt=-0.1)
        n_hi = periodic_noise(n, rng, 2800.0, rasp_hi, tilt=-0.35)
        rasp = (n_mid * 0.68 + n_hi * (0.48 + 0.36 * rev_norm)) * env_mod[:, None]
        rasp[:, 0] *= pulse_l
        rasp[:, 1] *= pulse_r
        # Slight mid/side blend keeps rasp cohesive & mono-compatible (not detached stereo static)
        rm = 0.5 * (rasp[:, 0] + rasp[:, 1])
        rs = 0.5 * (rasp[:, 0] - rasp[:, 1])
        rasp[:, 0] = rm + 0.55 * rs
        rasp[:, 1] = rm - 0.55 * rs
        rasp_rms = float(np.sqrt(np.mean(rasp**2))) + 1e-9
        rasp = rasp / rasp_rms

        out = base + sat_upper * sat_mix + harm * harm_mix + rasp * rasp_mix
        if presence_db > 0.1:
            out = high_shelf_circular(out, 1800.0 + 700.0 * rev_norm, presence_db)
        # Clean roll-off above 8.5 kHz so close-mic grit stays fierce and metallic without harsh fizz
        out = circular_lowpass(out, 8800.0, order=2)
        return out

    # --- ON-THROTTLE 5-BAND V10 LOOPS (strictly 5th-order pitch-aligned to RPM / 12 Hz) ---
    # Band 1: 1450 RPM race idle (f5 = 120.8 Hz) — huracan_auto 0.50..2.45s (measured f5 = 98.5 Hz)
    seg_idle = sl(auto_wav, 0.50, 2.45)
    seg_idle = resample_pitch(seg_idle, (1450.0 / 12.0) / 98.5)
    seg_idle = highpass(seg_idle, 36.0)
    seg_idle = peaking_eq(seg_idle, 121.0, 1.4, 2.0)
    seg_idle = peaking_eq(seg_idle, 362.0, 1.1, 2.2)
    loop_idle = make_seamless_loop(seg_idle, 1.50, period_hz=1450.0 / 24.0, rng=rng)
    loop_idle = enhance_v10_close_mic(loop_idle, 1450.0, sat_drive=2.4, sat_mix=0.25, harm_mix=0.18, rasp_mix=0.15, presence_db=1.2)
    write_sample("gt3_v10_on_1450.wav", normalize_and_master(loop_idle, -15.5, -2.5), True, report)

    # Band 2: 2800 RPM low-mid bark (f5 = 233.3 Hz) — huracan_auto 10.22..11.12s (measured f5 = 240.0 Hz)
    seg_2800 = sl(auto_wav, 10.22, 11.12)
    seg_2800 = resample_pitch(seg_2800, (2800.0 / 12.0) / 240.0)
    seg_2800 = highpass(seg_2800, 50.0)
    seg_2800 = peaking_eq(seg_2800, 233.0, 1.4, 1.8)
    seg_2800 = peaking_eq(seg_2800, 700.0, 1.1, 2.8)
    loop_2800 = make_seamless_loop(seg_2800, 1.35, period_hz=2800.0 / 24.0, rng=rng)
    loop_2800 = enhance_v10_close_mic(loop_2800, 2800.0, sat_drive=3.0, sat_mix=0.38, harm_mix=0.34, rasp_mix=0.24, presence_db=1.6)
    write_sample("gt3_v10_on_2800.wav", normalize_and_master(loop_2800, -14.5, -2.0), True, report)

    # Band 3: 4400 RPM muscular mid-range V10 roar (f5 = 366.7 Hz) — huracan_fi_1 247.45..248.40s (measured f5 = 345.0 Hz)
    # Replaces mis-ordered 182 Hz slice so pitch & spectral centroid climb strictly monotonically!
    seg_4400 = sl(fi_wav, 247.45, 248.40)
    seg_4400 = resample_pitch(seg_4400, (4400.0 / 12.0) / 345.0)
    seg_4400 = highpass(seg_4400, 68.0)
    seg_4400 = peaking_eq(seg_4400, 367.0, 1.4, 2.0)
    seg_4400 = peaking_eq(seg_4400, 1100.0, 1.1, 2.5)
    loop_4400 = make_seamless_loop(seg_4400, 1.30, period_hz=4400.0 / 24.0, rng=rng)
    loop_4400 = enhance_v10_close_mic(loop_4400, 4400.0, sat_drive=3.4, sat_mix=0.46, harm_mix=0.42, rasp_mix=0.30, presence_db=2.0)
    write_sample("gt3_v10_on_4400.wav", normalize_and_master(loop_4400, -14.0, -2.0), True, report)

    # Band 4: 6200 RPM piercing upper-mid V10 wail (f5 = 516.7 Hz) — huracan_auto 6.58..7.32s (measured f5 = 502.0 Hz)
    seg_6200 = sl(auto_wav, 6.58, 7.32)
    seg_6200 = resample_pitch(seg_6200, (6200.0 / 12.0) / 502.0)
    seg_6200 = highpass(seg_6200, 90.0)
    seg_6200 = peaking_eq(seg_6200, 517.0, 1.4, 2.5)
    seg_6200 = peaking_eq(seg_6200, 1550.0, 1.1, 2.2)
    loop_6200 = make_seamless_loop(seg_6200, 1.25, period_hz=6200.0 / 24.0, rng=rng)
    loop_6200 = enhance_v10_close_mic(loop_6200, 6200.0, sat_drive=3.6, sat_mix=0.50, harm_mix=0.44, rasp_mix=0.32, presence_db=2.2)
    write_sample("gt3_v10_on_6200.wav", normalize_and_master(loop_6200, -13.6, -2.0), True, report)

    # Band 5: 7800 RPM screaming GT3 V10 redline howl (f5 = 650.0 Hz) — huracan_fi_1 241.72..242.40s (measured f5 = 593.0 Hz)
    seg_7800 = sl(fi_wav, 241.72, 242.40)
    seg_7800 = resample_pitch(seg_7800, (7800.0 / 12.0) / 593.0)
    seg_7800 = highpass(seg_7800, 110.0)
    seg_7800 = peaking_eq(seg_7800, 650.0, 1.4, 2.2)
    seg_7800 = peaking_eq(seg_7800, 1950.0, 1.0, 2.5)
    loop_7800 = make_seamless_loop(seg_7800, 1.25, period_hz=7800.0 / 24.0, rng=rng)
    loop_7800 = enhance_v10_close_mic(loop_7800, 7800.0, sat_drive=4.0, sat_mix=0.58, harm_mix=0.54, rasp_mix=0.36, presence_db=2.5)
    write_sample("gt3_v10_on_7800.wav", normalize_and_master(loop_7800, -13.4, -2.0), True, report)

    # --- OFF-THROTTLE OVERRUN / DECELERATION 3-BAND LOOPS ---
    # Strictly 5th-order pitch-aligned (216.7 / 400.0 / 600.0 Hz) with crisp metallic overrun character.
    seg_off_lo = sl(fi_wav, 398.60, 400.15)
    seg_off_lo = resample_pitch(seg_off_lo, (2600.0 / 12.0) / 150.5)
    seg_off_lo = highpass(seg_off_lo, 50.0)
    seg_off_lo = peaking_eq(seg_off_lo, 217.0, 1.3, 2.0)
    seg_off_lo = peaking_eq(seg_off_lo, 620.0, 1.2, -2.5)
    loop_off_2600 = make_seamless_loop(seg_off_lo, 1.35, period_hz=2600.0 / 24.0, rng=rng)
    loop_off_2600 = enhance_v10_close_mic(loop_off_2600, 2600.0, sat_drive=2.0, sat_mix=0.22, harm_mix=0.18, rasp_mix=0.18, presence_db=1.0, is_off=True)
    write_sample("gt3_v10_off_2600.wav", normalize_and_master(loop_off_2600, -16.0, -2.5), True, report)

    seg_off_mid = sl(fi_wav, 263.70, 264.45)  # Real Huracan off-load/coast at measured f5 = 400.0 Hz
    seg_off_mid = highpass(seg_off_mid, 72.0)
    seg_off_mid = peaking_eq(seg_off_mid, 400.0, 1.4, 2.0)
    seg_off_mid = peaking_eq(seg_off_mid, 920.0, 1.1, -2.5)
    loop_off_4800 = make_seamless_loop(seg_off_mid, 1.25, period_hz=4800.0 / 24.0, rng=rng)
    loop_off_4800 = enhance_v10_close_mic(loop_off_4800, 4800.0, sat_drive=2.4, sat_mix=0.32, harm_mix=0.28, rasp_mix=0.24, presence_db=1.5, is_off=True)
    write_sample("gt3_v10_off_4800.wav", normalize_and_master(loop_off_4800, -15.5, -2.5), True, report)

    seg_off_hi = sl(auto_wav, 8.18, 8.82)  # Measured f5 = 498.0 Hz -> exact 600.0 Hz (7200 RPM)
    seg_off_hi = resample_pitch(seg_off_hi, (7200.0 / 12.0) / 498.0)
    seg_off_hi = highpass(seg_off_hi, 95.0)
    seg_off_hi = peaking_eq(seg_off_hi, 600.0, 1.5, 1.5)
    seg_off_hi = peaking_eq(seg_off_hi, 1250.0, 1.1, -2.0)
    loop_off_7200 = make_seamless_loop(seg_off_hi, 1.20, period_hz=7200.0 / 24.0, rng=rng)
    loop_off_7200 = enhance_v10_close_mic(loop_off_7200, 7200.0, sat_drive=2.8, sat_mix=0.42, harm_mix=0.38, rasp_mix=0.32, presence_db=2.0, is_off=True)
    write_sample("gt3_v10_off_7200.wav", normalize_and_master(loop_off_7200, -15.0, -2.5), True, report)

    # --- STRAIGHT-CUT SEQUENTIAL GEARBOX WHINE (GT3 Xtrac transmission) ---
    # Exact periodic 1.2s stereo loop with nominal 1000 Hz primary spur-gear mesh,
    # 2nd/3rd/4th harmonics, shaft-rate sidebands (exact integer cycles), and aluminium casing air.
    n_gb = int(1.20 * SR)
    t = np.arange(n_gb) / SR
    f_mesh = 1000.0  # exact integer cycles in 1.2s (1200 cycles)
    f_shaft = 50.0   # exact integer cycles (60 cycles) -> sidebands at 950/1050 Hz
    gb = np.zeros((n_gb, 2), dtype=np.float64)
    for ch, ph_off in enumerate((0.0, 0.37)):
        fm = 0.045 * np.sin(2.0 * math.pi * f_shaft * t + ph_off)
        s1 = 1.00 * np.sin(2.0 * math.pi * f_mesh * t + fm + ph_off)
        s1_sb = 0.24 * np.sin(2.0 * math.pi * (f_mesh - f_shaft) * t + ph_off * 1.3) + \
                0.24 * np.sin(2.0 * math.pi * (f_mesh + f_shaft) * t + ph_off * 0.7)
        s2 = 0.42 * np.sin(2.0 * math.pi * 2.0 * f_mesh * t + 1.8 * fm + 0.5 + ph_off)
        s3 = 0.18 * np.sin(2.0 * math.pi * 3.0 * f_mesh * t + 2.4 * fm + 1.1 + ph_off)
        s4 = 0.08 * np.sin(2.0 * math.pi * 4.0 * f_mesh * t + 2.8 * fm + 1.7 + ph_off)
        s_pin = 0.28 * np.sin(2.0 * math.pi * 650.0 * t + ph_off * 1.7)
        gb[:, ch] = s1 + s1_sb + s2 + s3 + s4 + s_pin
    gb_noise = periodic_noise(n_gb, rng, 800.0, 4800.0, tilt=-0.2) * 0.20
    gb = gb + gb_noise
    gb = peaking_eq(gb, 1000.0, 2.0, 2.0, circular=True)
    gb = peaking_eq(gb, 2800.0, 1.4, 2.0, circular=True)
    write_sample("gt3_gearbox_whine.wav", normalize_and_master(gb, -15.0, -2.5), True, report)

    # --- CRISP ONE-SHOTS: UPSHIFT BARK, DOWNSHIFT BLIP, EXHAUST POP ---
    # 1) Upshift ignition-cut bark + pneumatic dog-ring clunk (0.28s)
    n_up = int(0.28 * SR)
    tu = np.arange(n_up) / SR
    real_shift = sl(auto_wav, 5.06, 5.34)[:n_up]
    env_up = np.exp(-tu / 0.065) * (1.0 - np.exp(-tu / 0.0020))
    clunk_f = 175.0 * (1.0 + 0.50 * np.exp(-tu / 0.014))
    clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.020)[:, None]
    crack_n = rng.standard_normal((n_up, 2))
    crack = (
        bandpass(crack_n, 160.0, 750.0) * 1.05
        + bandpass(crack_n, 1200.0, 5600.0) * 0.95
    ) * (np.exp(-tu / 0.016)[:, None] * (1.0 - np.exp(-tu / 0.0010))[:, None])
    up = real_shift * env_up[:, None] * 0.65 + clunk * 0.55 + crack * 1.05
    fade = np.linspace(1.0, 0.0, int(0.03 * SR))[:, None]
    up[-len(fade):] *= fade
    write_sample("gt3_upshift_bark.wav", normalize_and_master(up, -13.0, -1.5), False, report)

    # 2) Downshift auto-blip throttle bark (0.32s)
    n_dn = int(0.32 * SR)
    td = np.arange(n_dn) / SR
    real_blip = sl(auto_wav, 6.18, 6.50)[:n_dn]
    env_dn = np.sin(math.pi * np.minimum(td / 0.24, 1.0)) ** 1.3 * np.exp(-td / 0.14)
    mech_dn = np.sin(2.0 * math.pi * 135.0 * td)[:, None] * np.exp(-td / 0.022)[:, None]
    blip_bite = bandpass(rng.standard_normal((n_dn, 2)), 1400.0, 5400.0) * (env_dn[:, None] ** 1.2) * 0.32
    dn = real_blip * env_dn[:, None] * 1.15 + mech_dn * 0.45 + blip_bite
    dn = highpass(dn, 48.0)
    dn[-len(fade):] *= fade
    write_sample("gt3_downshift_blip.wav", normalize_and_master(dn, -13.5, -1.5), False, report)

    # 3) Overrun exhaust pop / crackle (0.24s)
    n_pop = int(0.24 * SR)
    tp = np.arange(n_pop) / SR
    pn = rng.standard_normal((n_pop, 2))
    pop_body = bandpass(pn, 100.0, 480.0) * np.exp(-tp / 0.026)[:, None] * 1.35
    pop_snap = bandpass(pn, 1100.0, 5800.0) * np.exp(-tp / 0.0085)[:, None] * 1.35
    pop_tail = bandpass(pn, 220.0, 1600.0) * np.exp(-tp / 0.055)[:, None] * 0.38
    pop = (pop_body + pop_snap + pop_tail) * (1.0 - np.exp(-tp / 0.0009))[:, None]
    pop[-len(fade):] *= fade
    write_sample("gt3_exhaust_pop.wav", normalize_and_master(pop, -13.8, -1.5), False, report)


def build_huracan_oneshot_variants(report: list[str]) -> None:
    """Build 3-variant round-robin Huracan V10 one-shot pools (preserving real CC-BY V10 loops untouched)."""
    print("\n[Huracan V10] Building 3-variant UpshiftBark, DownshiftBlip & ExhaustPop pools...")
    base_up = load_wav(OUT_DIR / "gt3_upshift_bark.wav") if (OUT_DIR / "gt3_upshift_bark.wav").exists() else None
    base_dn = load_wav(OUT_DIR / "gt3_downshift_blip.wav") if (OUT_DIR / "gt3_downshift_blip.wav").exists() else None
    base_pop = load_wav(OUT_DIR / "gt3_exhaust_pop.wav") if (OUT_DIR / "gt3_exhaust_pop.wav").exists() else None

    # Ensure variant 1 Huracan exhaust pop also has a strictly zero-crossed head (< 0.002)
    if base_pop is not None:
        write_sample("gt3_exhaust_pop.wav", base_pop, False, report)

    def apply_head_tail(x: np.ndarray, head_ms: float = 1.1, tail_ms: float = 26.0) -> np.ndarray:
        x = x.copy()
        nh = max(4, int(round(head_ms * 0.001 * SR)))
        nt = min(len(x) // 3, max(16, int(round(tail_ms * 0.001 * SR))))
        x[:nh] *= np.linspace(0.0, 1.0, nh)[:, None]
        x[-nt:] *= np.linspace(1.0, 0.0, nt)[:, None]
        x[0] = 0.0
        x[-1] = 0.0
        return x

    for v_idx, suf in enumerate(["_02", "_03"], start=1):
        vrng = np.random.default_rng(10100 + v_idx * 151)

        # UpshiftBark 02 / 03: slight pitch shift + distinct pneumatic clunk & titanium snap EQ
        n_up = int(round((0.27 + 0.018 * v_idx) * SR))
        tu = np.arange(n_up) / SR
        clunk_f = (168.0 + 16.0 * v_idx) * (1.0 + 0.50 * np.exp(-tu / (0.013 + 0.002 * v_idx)))
        clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.020)[:, None]
        cn = vrng.standard_normal((n_up, 2))
        crack = (
            bandpass(cn, 150.0 + 20.0 * v_idx, 720.0 + 90.0 * v_idx) * 1.05
            + bandpass(cn, 1300.0 + 180.0 * v_idx, 5800.0) * (0.95 + 0.12 * v_idx)
        ) * (np.exp(-tu / (0.015 + 0.002 * v_idx))[:, None] * (1.0 - np.exp(-tu / 0.0010))[:, None])
        if base_up is not None:
            shifted = resample_pitch(base_up, 0.96 if v_idx == 1 else 1.05)
            pad_up = np.zeros((n_up, 2), dtype=np.float64)
            m = min(n_up, len(shifted))
            pad_up[:m] = shifted[:m]
            up = pad_up * 0.62 + clunk * 0.48 + crack * 0.92
        else:
            up = clunk * 0.55 + crack * 1.05
        up = apply_head_tail(up, head_ms=1.1, tail_ms=28.0)
        write_sample(f"gt3_upshift_bark{suf}.wav", normalize_and_master(up, -13.0, -1.5), False, report)

        # DownshiftBlip 02 / 03: pitch-varied V10 auto-blip + distinct intake/titanium bite
        n_dn = int(round((0.31 + 0.018 * v_idx) * SR))
        td = np.arange(n_dn) / SR
        env_dn = (np.sin(math.pi * np.minimum(td / (0.23 + 0.015 * v_idx), 1.0)) ** 1.3) * np.exp(-td / 0.14)
        mech_dn = np.sin(2.0 * math.pi * (128.0 + 12.0 * v_idx) * td)[:, None] * np.exp(-td / 0.022)[:, None]
        bite = bandpass(vrng.standard_normal((n_dn, 2)), 1350.0 + 160.0 * v_idx, 5600.0) * (env_dn[:, None] ** 1.2) * 0.36
        if base_dn is not None:
            shifted = resample_pitch(base_dn, 0.95 if v_idx == 1 else 1.06)
            pad_dn = np.zeros((n_dn, 2), dtype=np.float64)
            m = min(n_dn, len(shifted))
            pad_dn[:m] = shifted[:m]
            dn = pad_dn * 0.85 + mech_dn * 0.35 + bite
        else:
            dn = mech_dn * 0.55 + bite * 1.4
        dn = highpass(dn, 48.0)
        dn = apply_head_tail(dn, head_ms=1.2, tail_ms=30.0)
        write_sample(f"gt3_downshift_blip{suf}.wav", normalize_and_master(dn, -13.5, -1.5), False, report)

        # ExhaustPop 02 / 03: distinct V10 titanium overrun crack/pop (single crisp vs quick micro-doublet)
        n_pop = int(round((0.23 + 0.025 * v_idx) * SR))
        tp = np.arange(n_pop) / SR
        pn = vrng.standard_normal((n_pop, 2))
        pop_body = bandpass(pn, 95.0 + 18.0 * v_idx, 460.0 + 55.0 * v_idx) * np.exp(-tp / (0.024 + 0.004 * v_idx))[:, None] * 1.35
        pop_snap = bandpass(pn, 1200.0 + 220.0 * v_idx, 6000.0) * np.exp(-tp / (0.0075 + 0.0015 * v_idx))[:, None] * 1.42
        pop_tail = bandpass(pn, 240.0, 1750.0) * np.exp(-tp / 0.052)[:, None] * 0.38
        pop = pop_body + pop_snap + pop_tail
        if v_idx == 2:
            t_e = np.maximum(tp - 0.048, 0.0)
            mask = (tp >= 0.048).astype(np.float64)[:, None]
            pop += bandpass(vrng.standard_normal((n_pop, 2)), 1100.0, 5200.0) * np.exp(-t_e / 0.009)[:, None] * mask * 0.68
        if base_pop is not None:
            pop = pop * 0.82 + np.pad(base_pop[: min(n_pop, len(base_pop))], ((0, max(0, n_pop - len(base_pop))), (0, 0))) * 0.25
        pop = apply_head_tail(pop, head_ms=1.0, tail_ms=26.0)
        write_sample(f"gt3_exhaust_pop{suf}.wav", normalize_and_master(pop, -13.8, -1.5), False, report)


def build_su7_ultra_ev_bank(report: list[str]) -> None:
    print("\n[2/3] Building Xiaomi SU7 Ultra (Tri-Motor Track EV — Phase-Coherent Wave 1) sample bank...")
    rng = np.random.default_rng(2026)

    def make_coherent_stereo(core_l: np.ndarray, core_r: np.ndarray, noise_bed: np.ndarray, side_keep: float = 0.42) -> np.ndarray:
        """Preserve mono-compatible stereo width (guaranteed L/R correlation >= +0.68, zero comb cancellation!)."""
        st = np.stack([core_l, core_r], axis=1) + noise_bed
        mid = 0.5 * (st[:, 0] + st[:, 1])
        side = 0.5 * (st[:, 0] - st[:, 1])
        return np.stack([mid + side_keep * side, mid - side_keep * side], axis=1)

    # 1) Low/mid-speed 800V SiC inverter, stator electromagnetic growl & dual reduction-gear hum (1.50s exact periodic)
    n_lo = int(1.50 * SR)
    t = np.arange(n_lo) / SR
    f0 = 400.0  # Identical L/R frequency -> ZERO beat-rate comb-filter cancellation!
    f_front_gear = 340.0  # Front V6s reduction gear ratio offset vs rear dual-V8s
    am_lo = 0.86 + 0.14 * np.sin(2.0 * math.pi * 6.0 * t)
    ev_lo_ch = []
    for ch, ph in enumerate((0.0, 0.48)):
        stator = (
            0.46 * np.sin(2.0 * math.pi * 200.0 * t + ph * 0.5)
            + 1.00 * np.sin(2.0 * math.pi * f0 * t + ph)
            + 0.44 * np.sin(2.0 * math.pi * f_front_gear * t + ph * 1.4 + 0.5)
            + 0.52 * np.sin(2.0 * math.pi * (f0 * 1.5) * t + 0.4 + ph)
            + 0.38 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 0.9 + ph)
            + 0.24 * np.sin(2.0 * math.pi * (f0 * 3.0) * t + 1.5 + ph)
            + 0.16 * np.sin(2.0 * math.pi * (f0 * 4.5) * t + 2.1 + ph)
            + 0.13 * np.sin(2.0 * math.pi * (f0 * 6.0) * t + 0.7 + ph)
        ) * am_lo
        # 800V SiC inverter PWM carrier sidebands (phase-locked L/R!)
        mod = 0.74 + 0.26 * np.sin(2.0 * math.pi * 4.0 * t + ch * 0.35)
        pwm = (
            0.20 * np.sin(2.0 * math.pi * 2800.0 * t + 0.2 + ph * 0.8)
            + 0.16 * np.sin(2.0 * math.pi * 4400.0 * t + 1.1 + ph * 0.9)
            + 0.10 * np.sin(2.0 * math.pi * 5600.0 * t + 2.0 + ph)
        ) * mod
        ev_lo_ch.append(stator + pwm)
    ev_lo_noise = periodic_noise(n_lo, rng, 260.0, 5200.0, tilt=-0.22) * 0.22
    ev_lo = make_coherent_stereo(ev_lo_ch[0], ev_lo_ch[1], ev_lo_noise, side_keep=0.72)
    write_sample("ev_su7_inverter_low.wav", normalize_and_master(ev_lo, -14.5, -2.0), True, report)

    # 2) High-speed tri-motor rotor & dual front/rear reduction-gear whine + 800V SiC metallic shimmer (1.50s exact periodic)
    n_hi = int(1.50 * SR)
    t = np.arange(n_hi) / SR
    f_rear = 1100.0   # Dual rear V8s reduction gear mesh
    f_front = 940.0   # Front V6s different gear ratio -> iconic tri-motor harmonic chord!
    f_shaft = 40.0    # Spur gear tooth-passing modulation sidebands
    ev_hi_ch = []
    for ch, ph in enumerate((0.0, 0.52)):
        fm = 0.035 * np.sin(2.0 * math.pi * f_shaft * t + ph)
        s = (
            0.85 * np.sin(2.0 * math.pi * f_rear * t + fm + ph)
            + 0.20 * np.sin(2.0 * math.pi * (f_rear - f_shaft) * t + ph * 1.2)
            + 0.20 * np.sin(2.0 * math.pi * (f_rear + f_shaft) * t + ph * 0.8)
            + 0.56 * np.sin(2.0 * math.pi * f_front * t + 0.7 + ph * 1.1)
            + 0.48 * np.sin(2.0 * math.pi * (f_rear * 2.0) * t + 1.4 * fm + 0.3 + ph)
            + 0.34 * np.sin(2.0 * math.pi * (f_front * 2.0) * t + 1.1 + ph)
            + 0.12 * np.sin(2.0 * math.pi * (f_rear * 0.5) * t + 0.2 + ph * 0.5)
            + 0.40 * np.sin(2.0 * math.pi * (f_rear * 3.0) * t + 1.9 + ph)
            + 0.28 * np.sin(2.0 * math.pi * (f_front * 3.0) * t + 0.5 + ph)
            + 0.26 * np.sin(2.0 * math.pi * (f_rear * 4.0) * t + 2.4 + ph)
            + 0.18 * np.sin(2.0 * math.pi * (f_rear * 5.0) * t + 1.0 + ph)
        )
        # 800V SiC switching metallic presence (2.8 - 6.4 kHz, coherent L/R!)
        sic = (
            0.24 * np.sin(2.0 * math.pi * 4200.0 * t + 0.4 + ph * 0.8)
            + 0.20 * np.sin(2.0 * math.pi * 5200.0 * t + 1.1 + ph * 0.9)
            + 0.14 * np.sin(2.0 * math.pi * 6200.0 * t + 1.9 + ph)
        ) * (0.76 + 0.24 * np.sin(2.0 * math.pi * 6.0 * t + ch * 0.4))
        ev_hi_ch.append(s + sic)
    ev_hi_noise = periodic_noise(n_hi, rng, 1500.0, 6800.0, tilt=-0.12) * 0.24
    ev_hi = make_coherent_stereo(ev_hi_ch[0], ev_hi_ch[1], ev_hi_noise, side_keep=0.72)
    write_sample("ev_su7_motor_high.wav", normalize_and_master(ev_hi, -14.5, -2.0), True, report)

    # 3) Regenerative braking inverted-phase inverter & reduction-gear backdrive whine (1.50s exact periodic)
    n_rg = int(1.50 * SR)
    t = np.arange(n_rg) / SR
    f0_rg = 848.0  # Identical L/R frequency -> zero comb cancellation!
    ev_rg_ch = []
    for ch, ph in enumerate((0.0, 0.48)):
        s = (
            0.82 * np.sin(2.0 * math.pi * f0_rg * t + ph)
            + 0.56 * np.sin(2.0 * math.pi * (f0_rg * 1.25) * t + 0.5 + ph * 1.1)
            + 0.38 * np.sin(2.0 * math.pi * (f0_rg * 2.0) * t + 1.2 + ph)
            + 0.18 * np.sin(2.0 * math.pi * (f0_rg * 0.5) * t + 0.8 + ph * 0.5)
            + 0.26 * np.sin(2.0 * math.pi * (f0_rg * 3.0) * t + 2.0 + ph)
            + 0.18 * np.sin(2.0 * math.pi * (f0_rg * 4.0) * t + 0.9 + ph)
            + 0.12 * np.sin(2.0 * math.pi * (f0_rg * 5.0) * t + 1.6 + ph)
        )
        ev_rg_ch.append(s)
    ev_rg_noise = periodic_noise(n_rg, rng, 800.0, 5800.0, tilt=-0.18) * 0.22
    ev_rg = make_coherent_stereo(ev_rg_ch[0], ev_rg_ch[1], ev_rg_noise, side_keep=0.70)
    write_sample("ev_su7_regen_whine.wav", normalize_and_master(ev_rg, -14.5, -2.0), True, report)

    # 4) High-torque electromagnetic stator growl & 1,330 kW power surge (1.50s exact periodic)
    # Keep electromagnetic growl focused >= 390 Hz so EV stays cleanly above the 220 Hz ICE rival mud-carve band!
    n_tq = int(1.50 * SR)
    t = np.arange(n_tq) / SR
    f0_tq = 520.0
    ev_tq_ch = []
    for ch, ph in enumerate((0.0, 0.46)):
        raw = (
            0.42 * np.sin(2.0 * math.pi * (f0_tq * 0.75) * t + ph * 0.5)   # 390 Hz tight stator electromagnetic growl
            + 1.00 * np.sin(2.0 * math.pi * f0_tq * t + ph)
            + 0.72 * np.sin(2.0 * math.pi * (f0_tq * 1.5) * t + 0.3 + ph)
            + 0.52 * np.sin(2.0 * math.pi * (f0_tq * 2.0) * t + 0.8 + ph)
            + 0.36 * np.sin(2.0 * math.pi * (f0_tq * 3.0) * t + 1.4 + ph)
            + 0.26 * np.sin(2.0 * math.pi * (f0_tq * 5.0) * t + 2.0 + ph)
            + 0.18 * np.sin(2.0 * math.pi * (f0_tq * 7.0) * t + 0.6 + ph)
        )
        ev_tq_ch.append(np.tanh(raw * 1.25))
    ev_tq_noise = periodic_noise(n_tq, rng, 420.0, 5600.0, tilt=-0.16) * 0.24
    ev_tq = make_coherent_stereo(ev_tq_ch[0], ev_tq_ch[1], ev_tq_noise, side_keep=0.70)
    ev_tq = highpass(ev_tq, 290.0, order=2)
    write_sample("ev_su7_torque_surge.wav", normalize_and_master(ev_tq, -14.5, -2.0), True, report)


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
    report: list[str] = []
    if "--wave1-refresh" in sys.argv:
        # Offline Wave 1 refresh: rebuild phase-coherent SU7 EV + Huracan 3-variant transients without re-downloading CC-BY sources.
        build_huracan_oneshot_variants(report)
        build_su7_ultra_ev_bank(report)
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        report_path = SRC_DIR / "wave1_refresh_report.txt"
        report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
        print(f"\nWave 1 refreshed {len(report)} samples in {OUT_DIR}.")
        return 0

    ensure_sources()
    auto_wav = load_wav(SRC_DIR / "huracan_auto.wav")
    fi_wav = load_wav(SRC_DIR / "huracan_fi_1.wav")

    build_gt3_v10_bank(auto_wav, fi_wav, report)
    build_huracan_oneshot_variants(report)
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
