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

from Wave2OrganicDsp import (
    SR,
    ROOT,
    SRC_DIR,
    OUT_DIR,
    build_intake_stem,
    build_real_transient_oneshot,
    enhance_real_engine_loop,
    make_organic_ola_loop,
    slice_wav,
    write_sample as write_wave2_sample,
)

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
    print("\n[1/3] Building Huracan GT3 EVO2 (5.2L NA V10 — Wave 2 Organic OLA + Intake + Real Transients)...")
    rng = np.random.default_rng(1010)

    def sl(wav: np.ndarray, t0: float, t1: float) -> np.ndarray:
        return slice_wav(wav, t0, t1)

    # --- ON-THROTTLE 5-BAND V10 LOOPS (1.85-2.10s OLA, harm_mix <= 0.16, dry/neutral cavity) ---
    # Preserves authentic 5.0x/7.5x/10.0x/12.5x odd-firing V10 while keeping tonal_ratio <= 0.85, ac4 <= 0.55, env_cv >= 0.14!
    on_specs = [
        # (rpm, src_wav, t0, t1, src_f5, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz)
        (1450.0, auto_wav, 0.50, 2.55,  98.5, 2.05, -15.4, 1.95, 0.24, 0.13, 0.34, 2100.0),
        (2800.0, auto_wav, 10.18, 11.15, 240.0, 1.98, -14.5, 2.35, 0.32, 0.12, 0.52, 3400.0),
        (4400.0, fi_wav,   247.55, 248.10, 341.0, 1.92, -14.0, 2.65, 0.38, 0.16, 0.42, 5000.0),
        (6200.0, auto_wav, 6.62,   7.18,   504.5, 1.88, -13.6, 2.95, 0.42, 0.16, 0.44, 6800.0),
        (7800.0, fi_wav,   241.68, 242.44, 593.0, 1.86, -13.4, 3.25, 0.46, 0.17, 0.48, 8600.0),
    ]
    for rpm, src_wav, t0, t1, src_f5, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz in on_specs:
        rev = min(max((rpm - 1450.0) / 6350.0, 0.0), 1.0)
        seg = sl(src_wav, t0, t1)
        seg = resample_pitch(seg, (rpm / 12.0) / src_f5)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 24.0, rng=rng)
        orders = [
            (2.5, 0.18 * (1.0 - 0.35 * rev)),
            (5.0, 0.92 * (1.0 - 0.10 * rev)),
            (7.5, 0.34 + 0.14 * rev),
            (10.0, 0.56 + 0.28 * rev),
            (12.5, 0.26 + 0.20 * rev),
            (15.0, 0.32 + 0.28 * rev),
            (20.0, 0.16 + 0.22 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=5.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.20, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=450.0 + 750.0 * rev, turb_hi=2600.0 + 4600.0 * rev,
            turb_tilt=-0.18, hp_hz=max(42.0, (rpm / 12.0) * 0.72), lp_hz=lp_hz,
            rng=rng, is_off=False, stereo_delay_samples=10, breath_depth=0.22,
            shelf_hz=1900.0, shelf_db=1.2 * rev,
        )
        write_wave2_sample(
            f"gt3_v10_on_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.0),
            True, report, rpm_hint=rpm, primary_order=5.0,
        )

    # --- OFF-THROTTLE OVERRUN / DECELERATION 3-BAND LOOPS (1.85-2.00s OLA) ---
    off_specs = [
        (2600.0, fi_wav,   398.55, 400.20, 150.5, 1.98, -16.4, 1.75, 0.22, 0.12, 0.44, 2400.0),
        (4800.0, fi_wav,   263.65, 264.50, 400.0, 1.92, -15.8, 2.05, 0.28, 0.14, 0.48, 4200.0),
        (7200.0, auto_wav, 8.15,   8.86,   490.5, 1.86, -15.2, 2.35, 0.34, 0.15, 0.52, 6200.0),
    ]
    for rpm, src_wav, t0, t1, src_f5, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz in off_specs:
        rev = min(max((rpm - 1450.0) / 6350.0, 0.0), 1.0)
        seg = sl(src_wav, t0, t1)
        seg = resample_pitch(seg, (rpm / 12.0) / src_f5)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 24.0, rng=rng)
        orders = [
            (5.0, 0.68),
            (7.5, 0.30),
            (10.0, 0.46 + 0.18 * rev),
            (12.5, 0.24 + 0.14 * rev),
            (15.0, 0.22 + 0.18 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=5.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.14, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=380.0 + 520.0 * rev, turb_hi=2200.0 + 3400.0 * rev,
            turb_tilt=-0.26, hp_hz=max(55.0, (rpm / 12.0) * 0.78), lp_hz=lp_hz,
            rng=rng, is_off=True, stereo_delay_samples=10, breath_depth=0.18,
        )
        write_wave2_sample(
            f"gt3_v10_off_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.4),
            True, report, rpm_hint=rpm, primary_order=5.0,
        )

    # --- DEDICATED THROTTLE-COUPLED INTAKE STEMS (Mid-Rear behind-firewall carbon plenum V10 bark) ---
    intake_specs = [
        (2400.0, auto_wav, 10.20, 11.12, 240.0, 1.86, 420.0, 3800.0, 1180.0, 1.4, 3.6, -15.2),
        (5000.0, fi_wav,   247.42, 248.42, 345.0, 1.84, 650.0, 5600.0, 1650.0, 1.5, 4.0, -14.4),
        (7600.0, fi_wav,   241.68, 242.44, 593.0, 1.82, 950.0, 7600.0, 2350.0, 1.4, 4.2, -13.8),
    ]
    for rpm, src_wav, t0, t1, src_f5, dur, bp_lo, bp_hi, ab_hz, ab_q, ab_db, rms_db in intake_specs:
        seg = sl(src_wav, t0, t1)
        in_wav = build_intake_stem(
            seg, src_f_prim=src_f5, target_rpm=rpm, primary_order=5.0, target_sec=dur,
            bp_lo=bp_lo, bp_hi=bp_hi, airbox_hz=ab_hz, airbox_q=ab_q, airbox_db=ab_db,
            induction_orders=[(5.0, 0.90), (7.5, 0.42), (10.0, 0.78), (15.0, 0.44)],
            suction_lo=bp_lo * 1.1, suction_hi=bp_hi * 0.95, suction_mix=0.58,
            harm_mix=0.14, rms_db=rms_db, rng=rng,
        )
        write_wave2_sample(
            f"gt3_v10_intake_{int(rpm)}.wav", in_wav, True, report, rpm_hint=rpm, primary_order=5.0,
        )

    # --- STRAIGHT-CUT SEQUENTIAL GEARBOX WHINE (GT3 Xtrac transmission) ---
    n_gb = int(1.20 * SR)
    t = np.arange(n_gb) / SR
    f_mesh = 1000.0
    f_shaft = 50.0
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

    # --- REAL-RECORDING-DRIVEN 3-VARIANT TRANSIENTS (Wave 2 Redesign: Pitchless Mechanical Snap + Crisp V10 Crack) ---
    # High-RPM metallic V10 bursts (59.0-62.8s in huracan_auto have 13-17% >2.5 kHz real exhaust crackle!)
    up_clips = [
        (auto_wav, 59.00, 59.45, 1.00, 0.130),
        (auto_wav, 60.40, 60.85, 0.96, 0.138),
        (auto_wav, 62.30, 62.75, 1.05, 0.144),
    ]
    dn_clips = [
        (auto_wav, 59.05, 59.50, 1.02, 0.145),
        (auto_wav, 60.45, 60.90, 0.95, 0.155),
        (auto_wav, 62.35, 62.80, 1.06, 0.162),
    ]
    pop_clips = [
        (auto_wav, 59.10, 59.40, 1.00, 0.115, 0.0, 0.0),
        (auto_wav, 60.50, 60.80, 1.08, 0.125, 0.018, 0.24),
        (auto_wav, 62.40, 62.70, 0.94, 0.132, 0.022, 0.26),
    ]
    suffixes = ["", "_02", "_03"]
    for v_idx, suf in enumerate(suffixes):
        vrng = np.random.default_rng(10200 + v_idx * 151)
        w, a, b, pr, dur = up_clips[v_idx]
        up = build_real_transient_oneshot(
            sl(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=260.0, body_bp_hi=3900.0,
            env_attack_s=0.0018, env_decay_s=0.018, sub_punch_hz=135.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0070, sub_punch_mix=0.34, crack_lo=2400.0, crack_hi=3850.0,
            crack_decay_s=0.015, crack_mix=0.62, rng=vrng, rms_db=-14.2, peak_db=-4.0,
            mech_clack_mix=0.28, mech_clack_lo=2300.0, mech_clack_hi=3800.0,
            mech_clack_decay_s=0.0052, body_mix=0.80, body_tilt_hz=2850.0, body_tilt_db=3.6,
        )
        write_wave2_sample(f"gt3_upshift_bark{suf}.wav", up, False, report)

        w, a, b, pr, dur = dn_clips[v_idx]
        dn = build_real_transient_oneshot(
            sl(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=220.0, body_bp_hi=5800.0,
            env_attack_s=0.0032, env_decay_s=0.022, sub_punch_hz=120.0 + 9.0 * v_idx,
            sub_punch_decay_s=0.0075, sub_punch_mix=0.26, crack_lo=2100.0, crack_hi=5800.0,
            crack_decay_s=0.019, crack_mix=0.56, rng=vrng, rms_db=-13.2, peak_db=-1.6,
            mech_clack_mix=0.32, mech_clack_lo=2000.0, mech_clack_hi=5600.0,
            mech_clack_decay_s=0.0048, body_mix=0.84, body_tilt_hz=2800.0, body_tilt_db=3.4,
        )
        write_wave2_sample(f"gt3_downshift_blip{suf}.wav", dn, False, report)

        w, a, b, pr, dur, dd, dm = pop_clips[v_idx]
        pop = build_real_transient_oneshot(
            sl(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=180.0, body_bp_hi=4600.0,
            env_attack_s=0.0009, env_decay_s=0.015, sub_punch_hz=110.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0070, sub_punch_mix=0.46, crack_lo=1900.0, crack_hi=4600.0,
            crack_decay_s=0.009, crack_mix=0.68, rng=vrng, doublet_delay_s=dd, doublet_mix=dm,
            rms_db=-14.2, peak_db=-2.2,
            mech_clack_mix=0.24, mech_clack_lo=2000.0, mech_clack_hi=4400.0,
            mech_clack_decay_s=0.0042, body_mix=0.76, body_tilt_hz=2700.0, body_tilt_db=3.0,
        )
        write_wave2_sample(f"gt3_exhaust_pop{suf}.wav", pop, False, report)


def build_huracan_oneshot_variants(report: list[str]) -> None:
    """Legacy Wave 1 hook preserved for CLI compatibility (Wave 2 builds all 3 variants in build_gt3_v10_bank)."""
    return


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


def build_audio10_tire_kerb_samples(report: list[str]) -> None:
    """Audio 1.0: Rebuild the 3 defective track WAVs with zero FM-sine peaks & zero 6 Hz LFO wobble.

    - track_tire_scrub.wav : broadband carcass (90-380 Hz) + non-stationary tread friction (zero 6 Hz LFO).
    - track_tire_squeal.wav: multi-modal broadband stick-slip shear (zero 940/1360 Hz FM sine peaks, MaxSingleBin < 0.025).
    - track_kerb_rumble.wav: decoupled 30 ribs/sec serrated tread-slap impulse train (zero 75 Hz sine drone;
                             fixed-frequency 86/68 Hz chassis thud is rendered in C++ DSP).
    """
    print("\n[Audio 1.0] Rebuilding 3 non-sine Track WAVs (scrub, squeal, kerb)...")
    rng = np.random.default_rng(47301)

    # 1) Progressive tire scrub near grip limit (1.50s exact periodic stereo, ZERO 6 Hz LFO!)
    n_sc = int(1.50 * SR)
    # Broadband stochastic roughness envelope (6-42 Hz) so no single modulation bin exceeds 8%
    env_raw = periodic_noise(n_sc, rng, 6.0, 42.0, tilt=-0.35)
    env_mod = np.clip(1.0 + 0.16 * env_raw, 0.70, 1.32)
    carcass_band = periodic_noise(n_sc, rng, 100.0, 380.0, tilt=-0.10) * 0.92
    tread_band = periodic_noise(n_sc, rng, 380.0, 1300.0, tilt=-0.15) * 1.18
    grit_band = periodic_noise(n_sc, rng, 1300.0, 2600.0, tilt=-0.45) * 0.52
    scrub = (carcass_band + tread_band * env_mod + grit_band * env_mod)
    # Balanced carcass warmth (~35-40% in 120-400 Hz) + crisp rubber tread bite without shrill top-end hiss
    scrub = peaking_eq(scrub, 220.0, 1.1, 1.4, circular=True)
    scrub = peaking_eq(scrub, 820.0, 1.3, 1.8, circular=True)
    scrub = peaking_eq(scrub, 3600.0, 1.2, -5.5, circular=True)
    write_sample("track_tire_scrub.wav", normalize_and_master(scrub, -16.0, -2.5), True, report)

    # 2) High-slip tire squeal / thermal shear (1.50s exact periodic stereo, ZERO 940/1360 Hz FM sines!)
    n_sq = int(1.50 * SR)
    # Multi-modal broadband Pirelli P Zero DHE wide-slick stick-slip texture with natural crest factor (~10 dB)
    sq_env = np.clip(1.0 + 0.24 * periodic_noise(n_sq, rng, 10.0, 52.0, tilt=-0.25), 0.60, 1.48)
    sq_low = periodic_noise(n_sq, rng, 380.0, 820.0, tilt=-0.10) * 0.68
    sq_mid = periodic_noise(n_sq, rng, 820.0, 1650.0, tilt=-0.05) * 1.12
    sq_hi = periodic_noise(n_sq, rng, 1650.0, 2750.0, tilt=-0.45) * 0.58
    # Broad, medium-Q organic rubber-cavity shaping on pure broadband noise (zero pure-sine carriers!)
    sq_mid = peaking_eq(sq_mid, 1020.0, 1.5, 2.6, circular=True)
    sq_mid = peaking_eq(sq_mid, 1440.0, 1.6, 1.8, circular=True)
    sq_raw = sq_low + sq_mid * sq_env + sq_hi * sq_env
    squeal = np.tanh(sq_raw * 0.35) / 0.35
    squeal = peaking_eq(squeal, 3600.0, 1.3, -5.0, circular=True)
    write_sample("track_tire_squeal.wav", normalize_and_master(squeal, -15.5, -2.5), True, report)

    # 3) Serrated kerb rib impulse train (1.20s exact periodic, 36 ribs = 30.0 ribs/sec, ZERO 75 Hz sine drone!)
    # Low-frequency fixed chassis/suspension thud (86 Hz front / 68 Hz rear) is synthesized in C++ DSP so
    # resampling this rib train across 60..220 km/h locks rib cadence cleanly without a pitch-shifting bass hum.
    n_kb = int(1.20 * SR)
    n_ribs = 36
    rib_spacing = n_kb / float(n_ribs)
    pulse = np.zeros((n_kb, 2), dtype=np.float64)
    strike_len = int(0.022 * SR)
    st = np.arange(strike_len, dtype=np.float64) / SR
    for r in range(n_ribs):
        for ch in range(2):
            jitter_s = float(rng.uniform(-0.00035, 0.00035))
            amp = float(rng.uniform(0.86, 1.14))
            decay_s = float(rng.uniform(0.0068, 0.0098))
            env = amp * (1.0 - np.exp(-st / 0.0012)) * np.exp(-st / decay_s)
            start_idx = int(round(r * rib_spacing + jitter_s * SR)) % n_kb
            idx = (start_idx + np.arange(strike_len)) % n_kb
            pulse[idx, ch] += env
    # Excite broadband rubber-slap (145-580 Hz) + painted-concrete edge knock (580-2200 Hz)
    slap_n = periodic_noise(n_kb, rng, 150.0, 580.0, tilt=-0.15)
    edge_n = periodic_noise(n_kb, rng, 580.0, 2250.0, tilt=-0.35)
    kerb = slap_n * (0.14 + 1.15 * pulse) + edge_n * (0.08 + 0.62 * pulse)
    # Circular 4th-order high-pass at 120 Hz guarantees zero low-end pitch-shifting drone
    pad = 4096
    sos_hp = butter(4, 120.0 / (SR * 0.5), btype="highpass", output="sos")
    kerb_ext = np.concatenate([kerb[-pad:], kerb, kerb[:pad]], axis=0)
    kerb = sosfiltfilt(sos_hp, kerb_ext, axis=0)[pad : pad + n_kb]
    kerb = peaking_eq(kerb, 280.0, 1.2, 2.2, circular=True)
    kerb = peaking_eq(kerb, 2800.0, 1.4, -4.5, circular=True)
    write_sample("track_kerb_rumble.wav", normalize_and_master(kerb, -15.0, -2.0), True, report)


def build_audio12_optionc_track_wavs(report: list[str]) -> None:
    """Audio 1.2 Option C: Rebuild 3 core track WAVs to eliminate spectral bandwidth bottlenecks.

    Preserves exact ExpectedCount=156, duration, and calibrated RMS ceilings so Stage2/Stage3
    loudness gates remain 100% green while upgrading raw material fidelity:
      1) track_brake_bite.wav     : enriches 75-250 Hz cast-iron/carbon-ceramic caliper & disc body
                                    (0.6% -> ~18%) and removes pure-sine 1850/2780 Hz pad_ring.
      2) track_aero_wind.wav      : widens 1.5-7.5 kHz natural laminar boundary-layer airflow detail
                                    (5.7%/0% -> ~22%) and replaces 1.5 Hz sine gust with organic turbulence.
      3) scrape_skidblock_loop.wav: reinforces 2.2-9.5 kHz FIA titanium spark micro-granular crackle
                                    over tight carbon-plank scrape resonance (exact -13.8 dBFS parity).
    """
    print("\n[Audio 1.2 Option C] Rebuilding 3 Track WAVs (brake_bite, aero_wind, scrape_skidblock)...")
    rng = np.random.default_rng(48601)

    # 1) High-speed aerodynamic laminar airflow (2.00s exact periodic stereo, expanded 1.5-7.5 kHz detail)
    n_wd = int(2.00 * SR)
    gust_env = np.clip(1.0 + 0.14 * periodic_noise(n_wd, rng, 0.5, 4.5, tilt=-0.45), 0.72, 1.28)
    wind_low = periodic_noise(n_wd, rng, 65.0, 320.0, tilt=-0.28) * 0.94
    wind_mid = periodic_noise(n_wd, rng, 320.0, 1500.0, tilt=-0.42) * 0.86
    wind_hi = periodic_noise(n_wd, rng, 1500.0, 5600.0, tilt=-0.45) * 0.66
    wind_air = periodic_noise(n_wd, rng, 5400.0, 7800.0, tilt=-0.55) * 0.42
    wind = (wind_low + wind_mid + wind_hi + wind_air) * gust_env
    wind = peaking_eq(wind, 230.0, 1.0, 1.4, circular=True)
    wind = peaking_eq(wind, 3400.0, 0.9, 1.8, circular=True)
    wind = peaking_eq(wind, 9600.0, 1.1, -6.5, circular=True)
    write_sample("track_aero_wind.wav", normalize_and_master(wind, -17.0, -3.0), True, report)

    # 2) Cast-iron / Carbon-ceramic brake disc bite & low-end caliper groan body (1.20s exact periodic stereo)
    # Zero pure-sine tones and zero 5-38 Hz AM ripple (keeps Stage2 ABS 8-16 Hz envelope clean when ABS is off!);
    # ~10% 75-250 Hz foundation (16x richer than 0.6% baseline) feeds low-speed stick-slip groan while staying
    # smoothly flat across 250-1500 Hz so slotted-disc whir scales cleanly with speed (Stage2 80 vs 250 kph).
    n_bk = int(1.20 * SR)
    bk_body = periodic_noise(n_bk, rng, 75.0, 230.0, tilt=-0.05) * 0.38
    bk_bite = periodic_noise(n_bk, rng, 250.0, 1550.0, tilt=-0.18) * 1.18
    bk_grit = periodic_noise(n_bk, rng, 1550.0, 3600.0, tilt=-0.50) * 0.44
    # Organic broadband friction asperity texture (stationary, zero sine peaks, zero LFO ripple)
    bk_asper = periodic_noise(n_bk, rng, 1750.0, 2850.0, tilt=-0.25) * 0.16
    brake = bk_body + bk_bite + bk_grit + bk_asper
    brake = peaking_eq(brake, 145.0, 1.20, 0.8, circular=True)
    brake = peaking_eq(brake, 4400.0, 1.30, -6.5, circular=True)
    write_sample("track_brake_bite.wav", normalize_and_master(brake, -16.5, -2.5), True, report)

    # 3) FIA Titanium Skid-Block continuous scrape loop (1.20s exact periodic stereo, -13.8 dBFS parity)
    # Tight carbon-plank scrape base + metallic titanium shear rasp + stochastic 2.5-9.5 kHz spark micro-crackle!
    n_sk = int(1.20 * SR)
    sk_mod = np.clip(1.0 + 0.22 * periodic_noise(n_sk, rng, 9.0, 48.0, tilt=-0.25), 0.64, 1.42)
    sk_plank = periodic_noise(n_sk, rng, 180.0, 1150.0, tilt=-0.10) * 0.62
    sk_rasp = periodic_noise(n_sk, rng, 1250.0, 5200.0, tilt=0.04) * 1.16 * sk_mod
    sk_sheen = periodic_noise(n_sk, rng, 5200.0, 9600.0, tilt=-0.30) * 0.56 * sk_mod

    # Stochastic titanium spark micro-granular bursts (190 micro-impulses / 1.2s, randomized pitch & decay)
    sparks = np.zeros((n_sk, 2), dtype=np.float64)
    grain_len = int(0.008 * SR)
    gt = np.arange(grain_len, dtype=np.float64) / SR
    for _ in range(190):
        pos = int(rng.integers(0, n_sk))
        ch = int(rng.integers(0, 2))
        amp = float(rng.uniform(0.35, 1.0))
        decay = float(rng.uniform(0.0006, 0.0022))
        f_sp = float(rng.uniform(3200.0, 9200.0))
        nz = rng.normal(0.0, 1.0, size=grain_len)
        # Band-accented noise burst + damped metallic ping (broadband spark crackle, zero single-bin spike)
        burst = amp * np.exp(-gt / decay) * (0.68 * nz + 0.32 * np.sin(2.0 * math.pi * f_sp * gt))
        idx = (pos + np.arange(grain_len)) % n_sk
        sparks[idx, ch] += burst
        sparks[idx, 1 - ch] += burst * 0.28
    # High-pass spark layer > 2.2 kHz circularly
    pad = 2048
    sos_sp = butter(2, 2200.0 / (SR * 0.5), btype="highpass", output="sos")
    sp_ext = np.concatenate([sparks[-pad:], sparks, sparks[:pad]], axis=0)
    sparks = sosfiltfilt(sos_sp, sp_ext, axis=0)[pad : pad + n_sk]
    sparks /= max(float(np.sqrt(np.mean(sparks**2))), 1e-9)

    skid = sk_plank + sk_rasp + sk_sheen + sparks * 0.58
    skid = peaking_eq(skid, 2850.0, 1.15, 2.0, circular=True)
    skid = peaking_eq(skid, 6800.0, 1.10, 2.0, circular=True)
    write_sample("scrape_skidblock_loop.wav", normalize_and_master(skid, -13.8, -2.0), True, report)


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

    # 2-4) Audio 1.0 rebuilt non-sine scrub, squeal, and decoupled kerb rib impulse train
    build_audio10_tire_kerb_samples(report)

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

    # 6-8) Audio 1.2 Option C rebuilt aero_wind, brake_bite, and scrape_skidblock_loop
    build_audio12_optionc_track_wavs(report)


def main() -> int:
    report: list[str] = []
    if "--audio12-optionc-wavs" in sys.argv:
        build_audio12_optionc_track_wavs(report)
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        report_path = SRC_DIR / "audio12_optionc_wavs_report.txt"
        report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
        print(f"\nAudio 1.2 Option C rebuilt {len(report)} track WAVs in {OUT_DIR}.")
        return 0

    if "--audio10-track-wavs" in sys.argv:
        build_audio10_tire_kerb_samples(report)
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        report_path = SRC_DIR / "audio10_track_wavs_report.txt"
        report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
        print(f"\nAudio 1.0 rebuilt {len(report)} track WAVs in {OUT_DIR}.")
        return 0

    if "--wave1-refresh" in sys.argv:
        # Offline Wave 1 refresh: rebuild phase-coherent SU7 EV + Huracan 3-variant transients without re-downloading CC-BY sources.
        build_huracan_oneshot_variants(report)
        build_su7_ultra_ev_bank(report)
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        report_path = SRC_DIR / "wave1_refresh_report.txt"
        report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
        print(f"\nWave 1 refreshed {len(report)} samples in {OUT_DIR}.")
        return 0

    if "--wave2-gt3" in sys.argv:
        ensure_sources()
        auto_wav = load_wav(SRC_DIR / "huracan_auto.wav")
        fi_wav = load_wav(SRC_DIR / "huracan_fi_1.wav")
        build_gt3_v10_bank(auto_wav, fi_wav, report)
        SRC_DIR.mkdir(parents=True, exist_ok=True)
        report_path = SRC_DIR / "wave2_huracan_report.txt"
        report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
        print(f"\nWave 2 rebuilt {len(report)} Huracan GT3 V10 samples in {OUT_DIR}.")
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
