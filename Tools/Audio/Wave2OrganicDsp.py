"""Shared Wave 2 organic real-recording DSP pipeline for UnrealTour's 5 FIA GT3 engines.

Provides:
  - Verified Wikimedia Commons CC-BY 3.0 download & 48 kHz stereo PCM decode
  - Windowed pitch/cycle-aligned OLA (Overlap-Add) seamless loop builder (1.8-2.4 s)
  - Organic real-recording loop enhancer (strictly capped harm_mix <= 0.18, preserving
    real combustion micro-jitter, broadband exhaust turbulence, and natural envelope breathing)
  - Dedicated throttle-coupled intake stem builder (derived from real car recordings)
  - Real-recording-driven 3-variant transient builder (upshift bark, downshift blip,
    exhaust pop, twin-turbo wastegate flutter)
  - Organicity & mastering telemetry metrics (tonal_ratio, ac4, env_cv, seam, DC, peak)
"""

from __future__ import annotations

from fractions import Fraction
import math
import subprocess
import urllib.request
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, filtfilt, resample_poly, sosfiltfilt

SR = 48000
ROOT = Path(__file__).resolve().parents[2]
SRC_DIR = ROOT / "Saved" / "AudioSources"
OUT_DIR = ROOT / "Content" / "Audio" / "Samples"

MAX_HARM_MIX = 0.18


def ensure_commons_sources(sources: list[tuple[str, str]]) -> None:
    """Download and decode verified Wikimedia Commons CC-BY 3.0 recordings into Saved/AudioSources/."""
    SRC_DIR.mkdir(parents=True, exist_ok=True)
    headers = {"User-Agent": "UnrealTourAudioPipeline/2.0 (https://github.com/UnrealTour)"}
    for opus_name, url in sources:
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


def slice_wav(wav: np.ndarray, t0: float, t1: float) -> np.ndarray:
    i0 = max(0, min(len(wav) - 16, int(round(t0 * SR))))
    i1 = max(i0 + 16, min(len(wav), int(round(t1 * SR))))
    return wav[i0:i1].copy()


def highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.0005), btype="highpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.001), btype="lowpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def bandpass(x: np.ndarray, lo: float, hi: float, order: int = 2) -> np.ndarray:
    lo_n = max(lo / (SR * 0.5), 0.0005)
    hi_n = min(hi / (SR * 0.5), 0.94)
    if lo_n >= hi_n:
        return x.copy()
    sos = butter(order, [lo_n, hi_n], btype="bandpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def circular_highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    pad = min(len(x), 4096)
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.0005), btype="highpass", output="sos")
    ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
    return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]


def circular_lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    pad = min(len(x), 4096)
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.001), btype="lowpass", output="sos")
    ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
    return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]


def circular_bandpass(x: np.ndarray, lo: float, hi: float, order: int = 2) -> np.ndarray:
    pad = min(len(x), 4096)
    lo_n = max(lo / (SR * 0.5), 0.0005)
    hi_n = min(hi / (SR * 0.5), 0.94)
    if lo_n >= hi_n:
        return x.copy()
    sos = butter(order, [lo_n, hi_n], btype="bandpass", output="sos")
    ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
    return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]


def peaking_eq(x: np.ndarray, hz: float, q: float, gain_db: float, circular: bool = False) -> np.ndarray:
    if abs(gain_db) < 0.05 or hz >= SR * 0.47 or hz <= 15.0:
        return x
    a = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * math.pi * hz / SR
    alpha = math.sin(w0) / (2.0 * max(q, 0.25))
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


def high_shelf_circular(x: np.ndarray, hz: float, gain_db: float) -> np.ndarray:
    if abs(gain_db) < 0.05 or len(x) < 256 or hz >= SR * 0.46:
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


def resample_pitch(x: np.ndarray, ratio: float) -> np.ndarray:
    """Anti-aliased polyphase pitch resampling so pitch changes by `ratio` (>1 = higher pitch, shorter)."""
    if abs(ratio - 1.0) < 1e-4:
        return x.copy()
    n_in = len(x)
    n_out = max(32, int(round(n_in / ratio)))
    # Polyphase rational resampling avoids linear-interpolation HF imaging / pitch-stretch grit.
    frac = Fraction(1.0 / ratio).limit_denominator(192)
    y = resample_poly(x, frac.numerator, frac.denominator, axis=0)
    if len(y) == n_out:
        return y
    pos = np.linspace(0.0, len(y) - 1.0, n_out)
    idx = np.floor(pos).astype(np.int64)
    f = pos - idx
    idx1 = np.minimum(idx + 1, len(y) - 1)
    return y[idx] * (1.0 - f[:, None]) + y[idx1] * f[:, None]


def periodic_noise(n: int, rng: np.random.Generator, lo_hz: float, hi_hz: float, tilt: float = 0.0) -> np.ndarray:
    """Exact-periodic bandlimited stereo noise in frequency domain (zero loop seam)."""
    freqs = np.fft.rfftfreq(n, 1.0 / SR)
    out = np.zeros((n, 2), dtype=np.float64)
    mask = (freqs >= lo_hz) & (freqs <= hi_hz)
    env = np.zeros_like(freqs)
    env[mask] = 1.0
    if tilt != 0.0:
        env[mask] *= (freqs[mask] / max(lo_hz, 1.0)) ** tilt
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
    rms = float(np.sqrt(np.mean(out**2))) + 1e-12
    return out / rms


def make_organic_ola_loop(
    src: np.ndarray,
    target_sec: float = 2.0,
    period_hz: float | None = None,
    xfade_sec: float = 0.18,
    rng: np.random.Generator | None = None,
) -> np.ndarray:
    """Build a long (1.8-2.4 s), click-free, cycle-aligned organic OLA seamless loop.

    Preserves natural firing-cycle jitter, real broadband exhaust turbulence, and organic
    envelope breathing while eliminating cyclic short-grain repetition and comb phasing:
      - If `src` is long enough (>= target + xfade): uses phase-correlated equal-power
        circular crossfade over the full natural recording.
      - Otherwise: uses long Hann-windowed pitch/cycle-aligned OLA grains (0.40-0.62 s)
        with correlation fine-alignment at each overlap and non-repeating randomized
        read offsets + subtle natural combustion-breathing envelope variation.
    """
    if rng is None:
        rng = np.random.default_rng(42)

    target_sec = max(1.80, min(2.40, float(target_sec)))
    n_target = int(round(target_sec * SR))
    period_samples = (SR / period_hz) if (period_hz is not None and period_hz > 10.0) else None
    if period_samples is not None:
        cycles = max(8, int(round(n_target / period_samples)))
        n_target = int(round(cycles * period_samples))

    src = src - np.mean(src, axis=0, keepdims=True)
    xfade = min(int(round(xfade_sec * SR)), n_target // 4, len(src) // 3)

    if len(src) >= n_target + xfade + 64:
        # Direct correlation-aligned equal-power circular crossfade over the continuous real recording.
        a = src[:xfade].mean(axis=1)
        search = min(int(round(period_samples * 1.2)) if period_samples else int(0.025 * SR),
                     len(src) - (n_target + xfade))
        best_shift = 0
        if search > 6:
            best_corr = -1e18
            step = max(1, search // 64)
            for s in range(0, search, step):
                b = src[n_target + s : n_target + s + xfade].mean(axis=1)
                c = float(np.dot(a, b))
                if c > best_corr:
                    best_corr = c
                    best_shift = s
        n_loop = n_target + best_shift
        if period_samples is not None:
            # Keep within 0.5% of target period alignment without breaking correlation lock
            cycles = max(8, int(round(n_loop / period_samples)))
            n_loop = min(len(src) - xfade, int(round(cycles * period_samples)))
        body = src[:n_loop].copy()
        tail = src[n_loop : n_loop + xfade]
        w = np.linspace(0.0, 1.0, xfade)[:, None]
        w_in = np.sin(0.5 * math.pi * w)
        w_out = np.cos(0.5 * math.pi * w)
        body[:xfade] = body[:xfade] * w_in + tail * w_out
        return body

    # Windowed pitch/cycle-aligned OLA with long organic grains (0.42-0.60 s) & correlation phase-lock.
    out = np.zeros((n_target, 2), dtype=np.float64)
    wsum = np.zeros((n_target, 1), dtype=np.float64)
    src_mono = src.mean(axis=1)

    # Choose long grain size (up to 0.56 s or 78% of source length) so real micro-dynamics survive intact.
    grain_len = min(int(round(len(src) * 0.78)), int(round(0.56 * SR)))
    grain_len = max(grain_len, min(len(src), int(round(0.24 * SR))))
    if grain_len < 512:
        grain_len = len(src)

    # Hop ~ 45% of grain length, quantized to integer firing periods if known
    hop = max(512, int(round(grain_len * 0.46)))
    if period_samples is not None:
        hop = max(int(round(period_samples * 2)), int(round(round(hop / period_samples) * period_samples)))
    # Ensure exact tiling around the circle with uniform overlap
    n_grains = max(4, int(round(n_target / hop)))
    hop = n_target // n_grains
    if grain_len < int(hop * 1.65) and int(hop * 1.65) <= len(src):
        grain_len = int(hop * 1.65)

    win = np.hanning(grain_len)[:, None]
    max_off = max(0, len(src) - grain_len)
    search_rad = int(round(period_samples * 0.65)) if period_samples is not None else int(0.012 * SR)
    search_rad = min(search_rad, max_off // 2) if max_off > 4 else 0

    # Walk offsets smoothly across the recording (avoiding repetitive identical slice stacking)
    prev_off = -1
    for g_idx in range(n_grains):
        pos = (g_idx * n_target) // n_grains
        if max_off > 0:
            # Stratified pseudo-random traversal across source so every grain pulls fresh real combustion cycles
            base_off = int(round(((g_idx * 0.61803398875 + float(rng.uniform(0.0, 0.15))) % 1.0) * max_off))
            if prev_off >= 0 and abs(base_off - prev_off) < min(max_off // 4, 2400):
                base_off = (base_off + max_off // 2) % (max_off + 1)
            # Fine-align grain phase with already-accumulated OLA buffer in overlap region via cross-correlation
            best_off = base_off
            if g_idx > 0 and search_rad >= 4:
                ov_len = min(hop // 2, 1024, grain_len // 3)
                ov_idx = (pos + np.arange(ov_len)) % n_target
                ref_w = wsum[ov_idx, 0]
                if float(np.mean(ref_w)) > 0.05:
                    ref = (out[ov_idx].mean(axis=1)) / np.maximum(ref_w, 1e-4)
                    lo_o = max(0, base_off - search_rad)
                    hi_o = min(max_off, base_off + search_rad)
                    step = max(1, (hi_o - lo_o) // 40)
                    best_c = -1e18
                    for cand in range(lo_o, hi_o + 1, step):
                        seg = src_mono[cand : cand + ov_len]
                        c = float(np.dot(ref, seg))
                        if c > best_c:
                            best_c = c
                            best_off = cand
            off = best_off
            prev_off = off
        else:
            off = 0

        # Subtle natural per-grain breathing gain (+/- 7%) preserves authentic engine IMEP fluctuation
        g_scale = 1.0 + float(rng.uniform(-0.07, 0.07))
        grain = src[off : off + grain_len] * win * g_scale
        idx = (pos + np.arange(grain_len)) % n_target
        out[idx] += grain
        wsum[idx] += win

    out /= np.maximum(wsum, 1e-6)
    return out


def enhance_real_engine_loop(
    real_loop: np.ndarray,
    rpm: float,
    primary_order: float,
    order_specs: list[tuple[float, float]],
    harm_mix: float,
    sat_drive: float,
    sat_asym: float,
    sat_mix: float,
    turb_mix: float,
    turb_lo: float,
    turb_hi: float,
    turb_tilt: float,
    hp_hz: float,
    lp_hz: float,
    rng: np.random.Generator,
    is_off: bool = False,
    stereo_delay_samples: int = 9,
    breath_depth: float = 0.24,
    shelf_hz: float = 2200.0,
    shelf_db: float = 0.0,
    suppress_orders: list[tuple[float, float, float]] | None = None,
) -> np.ndarray:
    """Organic Wave 2 real-recording close-mic enhancement with STRICT harm_mix <= 0.18 cap.

    Keeps the real CC-BY recording as the dominant acoustic core (preserving natural firing-cycle
    jitter, broadband exhaust turbulence, and organic envelope breathing) while:
      1) Applying recording-driven asymmetric close-mic waveshaping (authentic upper harmonics
         locked to the real car's combustion wave, NOT sterile periodic sines),
      2) Adding strictly capped (harm_mix <= 0.18) envelope- & grit-modulated firing-order
         reinforcement for exact RPM pitch alignment across multi-band crossfades,
      3) Adding organic firing-pulsed broadband gas turbulence & natural IMEP breathing so
         ALL 5 ICE GT3s satisfy tonal_ratio <= 0.88, ac4 <= 0.65, env_cv >= 0.11!
      4) Keeping stationary cavity EQ dry/neutral offline so Wave 1's runtime 4-band stationary
         formant bank performs true fixed-frequency physical cavity coloration!
    """
    if harm_mix > MAX_HARM_MIX + 1e-9:
        raise ValueError(f"Wave 2 hard cap violated: harm_mix={harm_mix:.3f} > {MAX_HARM_MIX}")

    n = len(real_loop)
    t = np.arange(n) / SR
    f_half = rpm / 120.0
    cyc_half = max(1, int(round(f_half * n / SR)))
    f_half_q = cyc_half * SR / n
    f_prim = primary_order * 2.0 * f_half_q

    # 1) Normalize real CC-BY recording core & add cohesive twin-pipe stereo micro-spread
    base = real_loop - np.mean(real_loop, axis=0, keepdims=True)
    base = circular_highpass(base, max(32.0, hp_hz * 0.85), order=2)
    base_rms = float(np.sqrt(np.mean(base**2))) + 1e-9
    base = base / base_rms

    if stereo_delay_samples > 0:
        base_st = np.stack([base[:, 0], np.roll(base[:, 1], stereo_delay_samples)], axis=1)
        # Preserve strong mono compatibility while opening natural dual-pipe close-mic stereo width
        base = 0.74 * base + 0.26 * base_st

    # Extract real recording's instantaneous combustion envelope (22 Hz circular LP)
    env_raw = np.abs(base.mean(axis=1))
    env_lp = circular_lowpass(env_raw[:, None], 22.0, order=2)[:, 0]
    env_norm = env_lp / (float(np.mean(env_lp)) + 1e-9)
    env_mod = np.clip(0.55 + 0.45 * env_norm, 0.35, 1.75)

    # Optional gentle suppression (capped <= +/-6.5 dB) of non-engine-order room/mic resonances
    # so native-RPM real recordings stay faithful to true cylinder firing orders without pitch-stretch reuse.
    if suppress_orders:
        for s_order, s_q, s_db in suppress_orders:
            f_sup = s_order * 2.0 * f_half_q
            if 45.0 <= f_sup <= min(lp_hz * 0.95, 7500.0):
                base = peaking_eq(base, f_sup, max(s_q, 1.2), max(-6.5, min(6.5, s_db)), circular=True)

    # 2) Recording-driven asymmetric header saturation (purely derived from the real car waveform!)
    core_bp = circular_bandpass(base, max(45.0, f_prim * 0.45), min(lp_hz * 0.92, 6800.0), order=2)
    driven = core_bp * sat_drive
    shaped = np.tanh(driven + sat_asym * driven * driven) - 0.12 * driven
    sat_upper = circular_bandpass(shaped, max(240.0, f_prim * 1.15), min(lp_hz, 8600.0), order=2)
    sat_rms = float(np.sqrt(np.mean(sat_upper**2))) + 1e-9
    sat_upper = sat_upper / sat_rms

    # 3) Strictly capped firing-order reinforcement (harm_mix <= 0.18) with broadband AM & FM jitter
    harm = np.zeros((n, 2), dtype=np.float64)
    if harm_mix > 1e-4 and order_specs:
        # Broadband combustion-cycle FM jitter (periodic noise LP < 90 Hz -> destroys sterile sine lock!)
        fm_noise = periodic_noise(n, rng, 6.0, 85.0, tilt=-0.4)
        am_grit = 1.0 + 0.38 * periodic_noise(n, rng, 12.0, 160.0, tilt=-0.25)
        for order, wt in order_specs:
            mult_half = int(round(order * 2.0))
            if mult_half <= 0 or wt <= 0.0:
                continue
            fk = mult_half * f_half_q
            if fk < 36.0 or fk > min(lp_hz * 0.96, 8500.0):
                continue
            ph0 = float(rng.uniform(0.0, 2.0 * math.pi))
            lr_diff = 0.28 * min(order / 5.0, 2.0)
            fm_scale = 0.16 * min(order, 10.0)
            harm[:, 0] += wt * np.sin(2.0 * math.pi * fk * t + fm_scale * fm_noise[:, 0] + ph0)
            harm[:, 1] += wt * np.sin(2.0 * math.pi * fk * t + fm_scale * fm_noise[:, 1] + ph0 + lr_diff)
        harm = harm * env_mod[:, None] * am_grit
        harm_rms = float(np.sqrt(np.mean(harm**2))) + 1e-9
        harm = harm / harm_rms

    # 4) Firing-rate-pulsed broadband exhaust gas turbulence (organic non-tonal exhaust air & grit)
    # Pulsed softly at firing frequency + modulated by slow combustion breathing -> lowers tonal_ratio & ac4!
    turb_raw = periodic_noise(n, rng, turb_lo, min(turb_hi, lp_hz * 1.05), tilt=turb_tilt)
    # Mix coherent mid + natural stereo width so turbulence sounds welded to the tailpipe
    tm = 0.5 * (turb_raw[:, 0] + turb_raw[:, 1])
    ts = 0.5 * (turb_raw[:, 0] - turb_raw[:, 1])
    turb = np.stack([tm + 0.58 * ts, tm - 0.58 * ts], axis=1)
    pulse_l = 0.58 + 0.26 * np.cos(2.0 * math.pi * f_prim * t) + 0.16 * np.cos(2.0 * math.pi * (0.5 * f_prim) * t)
    pulse_r = 0.58 + 0.26 * np.cos(2.0 * math.pi * f_prim * t + 0.42) + 0.16 * np.cos(2.0 * math.pi * (0.5 * f_prim) * t + 0.25)
    turb[:, 0] *= pulse_l * env_mod
    turb[:, 1] *= pulse_r * env_mod
    if is_off:
        # Hollow overrun exhaust decel flutter / burble turbulence (boosts On vs Off spectral contrast >= 8 dB!)
        decel_rate = max(2, int(round((15.0 + 0.0015 * rpm) * n / SR))) * SR / n
        decel_lfo = 0.55 + 0.45 * np.sin(2.0 * math.pi * decel_rate * t + float(rng.uniform(0, 6.28)))
        decel_bed = periodic_noise(n, rng, max(85.0, turb_lo * 0.45), min(2400.0, turb_hi * 0.72), tilt=-0.35) * decel_lfo[:, None]
        turb = turb * 0.62 + decel_bed * 0.55
    turb_rms = float(np.sqrt(np.mean(turb**2))) + 1e-9
    turb = turb / turb_rms

    # Combine: real CC-BY recording leads, enhanced by real-wave saturation + broadband turbulence + capped harm_mix
    out = base * (0.86 if is_off else 1.00) + sat_upper * sat_mix + harm * harm_mix + turb * turb_mix

    # 5) Natural organic IMEP / exhaust-pressure breathing envelope (bandlimited 6.0-24.0 Hz periodic modulation)
    # Operates at realistic 4-stroke combustion jitter cadence so 85 ms FFT slices stay spectrally steady
    # while 20 ms env_cv stays >= 0.15 and 4-cycle autocorrelation ac4 stays <= 0.45!
    breath_n = periodic_noise(n, rng, 6.0, 24.0, tilt=-0.35)[:, 0]
    breath_env = np.clip(1.0 + (breath_depth * 0.72) * breath_n, 0.68, 1.38)
    out = out * breath_env[:, None]

    # Subtle macro shelf if requested (strictly capped <= +/-6.5 dB for gentle cavity balance!)
    shelf_db = max(-6.5, min(6.5, shelf_db))
    if abs(shelf_db) > 0.1:
        out = high_shelf_circular(out, shelf_hz, shelf_db)

    # Clean bandlimiting only (neutral offline cavity so Wave 1 runtime stationary formants shape the car!)
    out = circular_highpass(out, hp_hz, order=2)
    out = circular_lowpass(out, lp_hz, order=2)
    return out


def build_intake_stem(
    real_seg: np.ndarray,
    src_f_prim: float,
    target_rpm: float,
    primary_order: float,
    target_sec: float,
    bp_lo: float,
    bp_hi: float,
    airbox_hz: float,
    airbox_q: float,
    airbox_db: float,
    induction_orders: list[tuple[float, float]],
    suction_lo: float,
    suction_hi: float,
    suction_mix: float,
    harm_mix: float,
    rms_db: float,
    rng: np.random.Generator,
    turbo_whoosh_mix: float = 0.0,
) -> np.ndarray:
    """Build a dedicated throttle-coupled intake induction stem from a real CC-BY car recording.

    Shapes the real recording into an engine-placement-authentic induction stem:
      - Front-engine airbox (AMG / M4): resonant carbon airbox gulp + M4 compressor suction rush
      - Behind-firewall ITB/plenum (Huracan / 992): crisp metallic throttle-body bark & velocity-stack tear
      - Carbon-monocoque mid-engine (720S): hollow tub cavity + behind-ear twin-turbo induction air
    """
    if harm_mix > MAX_HARM_MIX + 1e-9:
        raise ValueError(f"Intake harm_mix={harm_mix:.3f} exceeds {MAX_HARM_MIX}")

    target_f_prim = target_rpm * primary_order / 60.0
    ratio = max(0.55, min(1.85, target_f_prim / max(src_f_prim, 25.0)))
    pitched = resample_pitch(real_seg, ratio)
    loop = make_organic_ola_loop(pitched, target_sec=target_sec, period_hz=target_rpm / 120.0, rng=rng)

    n = len(loop)
    t = np.arange(n) / SR
    f_half = target_rpm / 120.0
    cyc_half = max(1, int(round(f_half * n / SR)))
    f_half_q = cyc_half * SR / n
    f_prim_q = primary_order * 2.0 * f_half_q

    # Bandpass real recording into the induction/plenum spectrum & emphasize airbox Helmholtz mode
    core = circular_bandpass(loop, bp_lo, bp_hi, order=2)
    core = peaking_eq(core, airbox_hz, airbox_q, airbox_db, circular=True)
    # Soft intake-runner saturation for snappy throttle-open induction bark
    core_rms = float(np.sqrt(np.mean(core**2))) + 1e-9
    core = core / core_rms
    core = np.tanh(core * 1.45 + 0.14 * core * core)

    # Real recording combustion envelope drives induction suction pulses
    env_lp = circular_lowpass(np.abs(core.mean(axis=1))[:, None], 24.0, order=2)[:, 0]
    env_mod = np.clip(0.55 + 0.45 * (env_lp / (float(np.mean(env_lp)) + 1e-9)), 0.38, 1.65)

    # Pressurized intake-runner / throttle-body air suction (broadband pulsed at firing rate!)
    suction = periodic_noise(n, rng, suction_lo, suction_hi, tilt=-0.18)
    sm = 0.5 * (suction[:, 0] + suction[:, 1])
    ss = 0.5 * (suction[:, 0] - suction[:, 1])
    suction = np.stack([sm + 0.52 * ss, sm - 0.52 * ss], axis=1)
    pulse = 0.54 + 0.34 * np.cos(2.0 * math.pi * f_prim_q * t) + 0.12 * np.cos(2.0 * math.pi * 2.0 * f_prim_q * t)
    suction = suction * (pulse * env_mod)[:, None]
    suction /= float(np.sqrt(np.mean(suction**2))) + 1e-9

    # Optional twin-turbo compressor intake air rush (for M4 & 720S)
    whoosh = np.zeros((n, 2), dtype=np.float64)
    if turbo_whoosh_mix > 0.01:
        w_n = periodic_noise(n, rng, 1500.0, 5600.0, tilt=-0.10)
        w_env = 0.72 + 0.28 * periodic_noise(n, rng, 3.0, 22.0, tilt=-0.3)[:, 0]
        whoosh = w_n * w_env[:, None]
        whoosh /= float(np.sqrt(np.mean(whoosh**2))) + 1e-9

    # Subtle capped induction-order harmonic bite (harm_mix <= 0.16)
    harm = np.zeros((n, 2), dtype=np.float64)
    if harm_mix > 1e-4 and induction_orders:
        fm_n = periodic_noise(n, rng, 5.0, 70.0, tilt=-0.35)
        for order, wt in induction_orders:
            fk = int(round(order * 2.0)) * f_half_q
            if fk < bp_lo * 0.8 or fk > min(bp_hi * 1.1, 8200.0):
                continue
            ph0 = float(rng.uniform(0.0, 2.0 * math.pi))
            harm[:, 0] += wt * np.sin(2.0 * math.pi * fk * t + 0.14 * order * fm_n[:, 0] + ph0)
            harm[:, 1] += wt * np.sin(2.0 * math.pi * fk * t + 0.14 * order * fm_n[:, 1] + ph0 + 0.22)
        harm = harm * env_mod[:, None]
        harm /= float(np.sqrt(np.mean(harm**2))) + 1e-9

    out = core + suction * suction_mix + whoosh * turbo_whoosh_mix + harm * harm_mix
    # Gentle organic air-column breathing
    breath = np.clip(1.0 + 0.20 * periodic_noise(n, rng, 1.8, 12.0, tilt=-0.4)[:, 0], 0.65, 1.45)
    out = out * breath[:, None]
    out = circular_bandpass(out, max(45.0, bp_lo * 0.85), min(9200.0, bp_hi * 1.15), order=2)
    return normalize_and_master(out, rms_db, -2.2)


def build_real_transient_oneshot(
    real_clip: np.ndarray,
    dur_s: float,
    pitch_ratio: float,
    body_bp_lo: float,
    body_bp_hi: float,
    env_attack_s: float,
    env_decay_s: float,
    sub_punch_hz: float,
    sub_punch_decay_s: float,
    sub_punch_mix: float,
    crack_lo: float,
    crack_hi: float,
    crack_decay_s: float,
    crack_mix: float,
    rng: np.random.Generator,
    doublet_delay_s: float = 0.0,
    doublet_mix: float = 0.0,
    rms_db: float = -13.2,
    peak_db: float = -1.6,
    mech_clack_mix: float = 0.34,
    mech_clack_lo: float = 1900.0,
    mech_clack_hi: float = 6800.0,
    mech_clack_decay_s: float = 0.0048,
    body_mix: float = 0.68,
    body_tilt_hz: float = 1600.0,
    body_tilt_db: float = 2.5,
) -> np.ndarray:
    """Build a crisp, pitchless mechanical + exhaust-crack transient one-shot (shift bark / blip / pop).

    Wave 2 Redesign (Item 423 / Gate G3):
      - ZERO downward pitch-sweeping sine oscillators (eliminates rubber-band 'boing / twang').
      - Pitchless broadband mechanical dog-ring impact (wideband damped low-impact burst, tau <= 9 ms)
        paired with an ultra-short metallic pneumatic/dog-ring clack (4-6 ms).
      - Tightly windowed real CC-BY recording transient skeleton (no 150-250 ms fixed-pitch drone tail)
        fused with an explosive wideband exhaust re-light / gas-detonation crack.
    """
    n = int(round(dur_s * SR))
    t = np.arange(n) / SR
    pitched = resample_pitch(real_clip, pitch_ratio)
    # Find loudest transient onset inside the real clip and align cleanly to t=0
    mono = pitched.mean(axis=1)
    hop = 96
    if len(mono) > n + hop * 4:
        win_len = min(384, n // 2)
        rms_win = np.array([
            float(np.sqrt(np.mean(mono[i : i + win_len] ** 2)))
            for i in range(0, len(mono) - n, hop)
        ])
        best_i = int(np.argmax(rms_win)) * hop
        best_i = max(0, best_i - int(0.0015 * SR))
        skel = pitched[best_i : best_i + n].copy()
    else:
        skel = np.zeros((n, 2), dtype=np.float64)
        m = min(n, len(pitched))
        skel[:m] = pitched[:m]
        if m < n and m > 64:
            rem = n - m
            tail_src = pitched[max(0, m - rem) : m][::-1]
            skel[m : m + len(tail_src)] = tail_src * np.linspace(0.5, 0.0, len(tail_src))[:, None]

    skel = bandpass(skel, body_bp_lo, body_bp_hi, order=2)
    # Gentle de-mud / presence lift (capped <= +/-6.5 dB) so the real exhaust skeleton stays lively & open
    tilt_db = max(-6.5, min(6.5, body_tilt_db))
    if abs(tilt_db) > 0.1 and body_tilt_hz < body_bp_hi * 0.85:
        skel = peaking_eq(skel, body_tilt_hz, 0.85, tilt_db, circular=False)
    skel /= float(np.sqrt(np.mean(skel**2))) + 1e-9
    env_body = (1.0 - np.exp(-t / max(env_attack_s, 0.0005))) * np.exp(-t / max(env_decay_s, 0.008))
    real_layer = skel * (env_body * body_mix)[:, None]

    # 1) Pitchless broadband mechanical dog-ring / pressure-wave impact (ZERO sine sweep!)
    # Wideband (>1.6 octave) damped noise impulse -> crisp mechanical thud with zero tonal boing.
    mech_thud = np.zeros((n, 2), dtype=np.float64)
    if sub_punch_mix > 0.01 and sub_punch_hz > 25.0:
        thud_lo = max(52.0, sub_punch_hz * 0.52)
        thud_hi = min(460.0, max(sub_punch_hz * 1.95, thud_lo * 2.8))
        tn = rng.standard_normal((n, 2))
        tm = 0.5 * (tn[:, 0] + tn[:, 1])
        ts = 0.5 * (tn[:, 0] - tn[:, 1])
        tn_coh = np.stack([tm + 0.25 * ts, tm - 0.25 * ts], axis=1)
        t_bp = bandpass(tn_coh, thud_lo, thud_hi, order=2)
        t_bp = np.tanh(t_bp * 1.35)
        t_bp /= float(np.sqrt(np.mean(t_bp**2))) + 1e-9
        thud_tau = min(max(sub_punch_decay_s, 0.004), 0.0095)
        t_env = (1.0 - np.exp(-t / 0.0006)) * np.exp(-t / thud_tau)
        mech_thud = t_bp * (t_env * sub_punch_mix)[:, None]

    # 2) Ultra-short metallic pneumatic actuator / dog-ring clack (4-6 ms pitchless transient bite)
    mech_clack = np.zeros((n, 2), dtype=np.float64)
    if mech_clack_mix > 0.01:
        kn = rng.standard_normal((n, 2))
        km = 0.5 * (kn[:, 0] + kn[:, 1])
        ks = 0.5 * (kn[:, 0] - kn[:, 1])
        kn_coh = np.stack([km + 0.42 * ks, km - 0.42 * ks], axis=1)
        k_bp = bandpass(kn_coh, mech_clack_lo, min(mech_clack_hi, SR * 0.44), order=2)
        k_bp = np.tanh(k_bp * 1.50)
        k_bp /= float(np.sqrt(np.mean(k_bp**2))) + 1e-9
        k_env = (1.0 - np.exp(-t / 0.00035)) * np.exp(-t / max(mech_clack_decay_s, 0.0025))
        mech_clack = k_bp * (k_env * mech_clack_mix)[:, None]

    # 3) Crisp wideband exhaust re-light / gas-snap crack (high-frequency explosive texture)
    crack = np.zeros((n, 2), dtype=np.float64)
    if crack_mix > 0.01:
        cn = rng.standard_normal((n, 2))
        cm = 0.5 * (cn[:, 0] + cn[:, 1])
        cs = 0.5 * (cn[:, 0] - cn[:, 1])
        cn_coh = np.stack([cm + 0.52 * cs, cm - 0.52 * cs], axis=1)
        c_bp = bandpass(cn_coh, crack_lo, min(crack_hi, SR * 0.44), order=2)
        # Soft transient waveshaping gives authentic combustion snap rather than flat hiss
        c_bp = np.tanh(c_bp * 1.65)
        c_bp /= float(np.sqrt(np.mean(c_bp**2))) + 1e-9
        c_env = (1.0 - np.exp(-t / 0.0005)) * np.exp(-t / max(crack_decay_s, 0.004))
        crack = c_bp * (c_env * crack_mix)[:, None]

    out = real_layer + mech_thud + mech_clack + crack

    # Optional crisp secondary exhaust crackle/doublet echo
    if doublet_delay_s > 0.012 and doublet_mix > 0.01:
        d_samp = int(round(doublet_delay_s * SR))
        if d_samp < n - 128:
            echo_src = (real_layer * 0.72 + crack * 0.65)
            echo = np.zeros((n, 2), dtype=np.float64)
            echo[d_samp:] = echo_src[: n - d_samp] * doublet_mix
            out = out + echo

    out = highpass(out, max(42.0, body_bp_lo * 0.72), order=2)
    # Clean anti-ultrasonic lowpass removes >5.8 kHz waveshaping fuzz & prevents excessive sample-to-sample slew
    # while preserving full 2.5-5.5 kHz mechanical/exhaust crack clarity.
    out = lowpass(out, min(max(body_bp_hi, crack_hi), 5800.0), order=2)
    tail_fade_ms = min(18.0, max(8.0, dur_s * 1000.0 * 0.14))
    out = apply_oneshot_fades(out, head_ms=1.0, tail_ms=tail_fade_ms)
    return normalize_and_master(out, rms_db, min(peak_db, -1.5))


def build_real_wastegate_flutter(
    real_clip: np.ndarray,
    dur_s: float,
    flutter_hz: float,
    chirp_lo: float,
    chirp_hi: float,
    hiss_mix: float,
    rng: np.random.Generator,
    rms_db: float = -13.6,
) -> np.ndarray:
    """Build real-recording-coupled twin-turbo compressor-surge flutter ('stututu') one-shot."""
    n = int(round(dur_s * SR))
    t = np.arange(n) / SR
    inst_rate = flutter_hz * (1.0 - 0.28 * (t / dur_s))
    phase = np.cumsum(inst_rate) / SR
    chop = (0.5 + 0.5 * np.cos(2.0 * math.pi * phase - 0.55)) ** 2.2
    master_env = (1.0 - np.exp(-t / 0.0040)) * np.exp(-t / (dur_s * 0.36))

    # Real turbo-car recording filtered into the charge-pipe / compressor housing resonance band
    skel = np.zeros((n, 2), dtype=np.float64)
    m = min(n, len(real_clip))
    skel[:m] = real_clip[:m]
    if m < n and m > 64:
        skel[m:] = real_clip[max(0, m - (n - m)) : m][::-1][: n - m]
    skel = bandpass(skel, chirp_lo * 0.65, min(8400.0, chirp_hi * 1.45), order=2)
    skel /= float(np.sqrt(np.mean(skel**2))) + 1e-9

    raw_n = rng.standard_normal((n, 2))
    surge_mid = bandpass(raw_n, chirp_lo, chirp_hi, order=2)
    surge_mid /= float(np.sqrt(np.mean(surge_mid**2))) + 1e-9
    surge_hi = bandpass(raw_n, chirp_hi * 0.85, min(8800.0, chirp_hi * 2.0), order=2)
    surge_hi /= float(np.sqrt(np.mean(surge_hi**2))) + 1e-9

    initial_hiss = (surge_hi * 0.72 + skel * 0.35) * np.exp(-t / 0.052)[:, None] * hiss_mix
    flutter_body = (skel * 0.78 + surge_mid * 0.72 + surge_hi * 0.38) * (chop * master_env)[:, None]

    out = initial_hiss + flutter_body
    out = highpass(out, 620.0, order=2)
    out = apply_oneshot_fades(out, head_ms=1.4, tail_ms=34.0)
    return normalize_and_master(out, rms_db, -1.8)


def normalize_and_master(x: np.ndarray, target_rms_db: float = -15.0, max_peak_db: float = -2.0) -> np.ndarray:
    x = x - np.mean(x, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(x**2)))
    if rms > 1e-9:
        x = x * ((10.0 ** (target_rms_db / 20.0)) / rms)
    ceil = 10.0 ** (max_peak_db / 20.0)
    knee = ceil * 0.78
    a = np.abs(x)
    over = a > knee
    if np.any(over):
        head = ceil - knee
        y = knee + head * np.tanh((a[over] - knee) / max(head, 1e-6))
        x = x.copy()
        x[over] = np.sign(x[over]) * y
    peak = float(np.max(np.abs(x)))
    if peak > ceil:
        x = x * (ceil / peak)
    return x - np.mean(x, axis=0, keepdims=True)


def align_loop_seam(x: np.ndarray) -> np.ndarray:
    if len(x) < 16:
        return x
    xm1 = np.roll(x, 1, axis=0)
    xm2 = np.roll(x, 2, axis=0)
    d2 = np.max(np.abs(x - (2.0 * xm1 - xm2)), axis=1)
    best = int(np.argmin(d2))
    return np.roll(x, -best, axis=0)


def apply_oneshot_fades(x: np.ndarray, head_ms: float = 1.1, tail_ms: float = 26.0) -> np.ndarray:
    x = x.copy()
    nh = max(4, int(round(head_ms * 0.001 * SR)))
    nt = min(len(x) // 3, max(16, int(round(tail_ms * 0.001 * SR))))
    x[:nh] *= np.linspace(0.0, 1.0, nh)[:, None]
    x[-nt:] *= np.linspace(1.0, 0.0, nt)[:, None]
    x[0] = 0.0
    x[-1] = 0.0
    return x


def measure_organicity(x: np.ndarray, rpm: float, primary_order: float) -> tuple[float, float, float]:
    """Compute Wave 2 anti-synth organicity metrics: (tonal_ratio, ac4, env_cv).

    tonal_ratio: fraction of spectral energy concentrated in narrow tonal spikes (>6x local
                 broadband median floor over 40 Hz - 10 kHz), matching the RFC audit metric.
    ac4:         normalized autocorrelation at 4 x 720-deg combustion cycles.
    env_cv:      coefficient of variation of 20 ms RMS envelope (organic breathing vitality).
    """
    m = x.mean(axis=1)
    n_fft = min(len(m), 32768)
    spec = np.abs(np.fft.rfft(m[:n_fft] * np.hanning(n_fft))) ** 2
    freqs = np.fft.rfftfreq(n_fft, 1.0 / SR)
    valid = (freqs >= 40.0) & (freqs <= 10000.0)
    p = spec[valid]
    tot = float(p.sum()) + 1e-18
    # Fast vectorized local median floor (+/- 25 bins ~ +/- 36 Hz) without extra scipy imports
    win = 51
    pad_w = win // 2
    p_pad = np.pad(p, pad_w, mode="edge")
    strides = np.lib.stride_tricks.sliding_window_view(p_pad, win)
    med = np.median(strides, axis=1)
    tonal_ratio = float(p[p > 6.0 * med].sum() / tot)

    # 4-cycle autocorrelation (720-deg 4-stroke cycle)
    f_half = rpm / 120.0
    lag_720 = int(round(4.0 * SR / max(f_half, 5.0)))
    if lag_720 < len(m) // 2:
        a = m[:-lag_720] - np.mean(m[:-lag_720])
        b = m[lag_720:] - np.mean(m[lag_720:])
        ac4 = float(np.dot(a, b) / (np.sqrt(np.dot(a, a) * np.dot(b, b)) + 1e-18))
    else:
        ac4 = 0.0

    hop = int(0.020 * SR)
    n_blk = max(4, len(m) // hop)
    env = np.array([math.sqrt(float(np.mean(m[i * hop : (i + 1) * hop] ** 2))) for i in range(n_blk)])
    env_cv = float(np.std(env) / (np.mean(env) + 1e-12))
    return tonal_ratio, ac4, env_cv


def write_sample(
    name: str,
    x: np.ndarray,
    is_loop: bool,
    report: list[str],
    rpm_hint: float | None = None,
    primary_order: float | None = None,
) -> dict[str, float]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if is_loop:
        x = align_loop_seam(x)
    else:
        x = x.copy()
        nh = min(24, len(x) // 8)
        if nh >= 4:
            x[:nh] *= np.linspace(0.0, 1.0, nh)[:, None]
        x[0] = 0.0
        x[-1] = 0.0

    pcm = np.clip(np.round(x * 32767.0), -32767, 32767).astype(np.int16)
    wavfile.write(OUT_DIR / name, SR, pcm)

    xf = pcm.astype(np.float64) / 32768.0
    peak = float(np.max(np.abs(xf)))
    rms = float(np.sqrt(np.mean(xf**2)))
    dc = float(np.max(np.abs(np.mean(xf, axis=0))))
    seam_ratio = 0.0
    if is_loop and len(xf) > 4:
        pred0 = 2.0 * xf[-1] - xf[-2]
        seam = float(np.max(np.abs(xf[0] - pred0)))
        interior_d2 = float(np.percentile(np.abs(xf[2:] - 2.0 * xf[1:-1] + xf[:-2]), 99.5))
        seam_ratio = seam / max(interior_d2, 1e-6)

    m = xf.mean(axis=1)
    spec = np.abs(np.fft.rfft(m)) ** 2
    freqs = np.fft.rfftfreq(len(m), 1.0 / SR)
    tot = float(spec.sum()) + 1e-12
    centroid = float((freqs * spec).sum() / tot)

    org_str = ""
    tonal_r, ac4_v, env_cv_v = 0.0, 0.0, 0.0
    if is_loop and rpm_hint is not None and primary_order is not None:
        tonal_r, ac4_v, env_cv_v = measure_organicity(xf, rpm_hint, primary_order)
        org_str = f" tr={tonal_r:.2f} ac4={ac4_v:+.2f} cv={env_cv_v:.2f}"

    line = (
        f"{name:36s} {len(xf)/SR:4.2f}s rms={20*math.log10(max(rms,1e-9)):6.2f} "
        f"pk={20*math.log10(max(peak,1e-9)):6.2f} cent={centroid:6.0f}Hz "
        f"dc={dc:.5f} seam={seam_ratio:4.2f}x{org_str} {'LOOP' if is_loop else 'SHOT'}"
    )
    print("  " + line)
    report.append(line)
    return {
        "centroid": centroid,
        "peak_db": 20.0 * math.log10(max(peak, 1e-9)),
        "rms_db": 20.0 * math.log10(max(rms, 1e-9)),
        "seam_ratio": seam_ratio,
        "tonal_ratio": tonal_r,
        "ac4": ac4_v,
        "env_cv": env_cv_v,
    }
