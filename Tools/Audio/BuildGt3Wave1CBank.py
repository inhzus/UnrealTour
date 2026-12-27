"""Build and validate Wave 1C 48 kHz stereo PCM audio sample banks for all 3 new FIA GT3 cars.

Generates ONLY the 46 new Wave 1C WAV samples in Content/Audio/Samples/ without
modifying any existing Huracan V10, Porsche 992 Flat-6, SU7 Ultra EV, track,
impact, or scrape samples (100% bit-identical zero-regression guarantee).

Engine Architectures Synthesized via Physics-Accurate 720-deg 4-Stroke Combustion Modeling:
  1. Mercedes-AMG GT3 Evo (Gt3V8Amg):
       6.2L NA Cross-Plane 90-deg V8 (M159, firing order 1-5-4-2-6-3-7-8, ~7,500 RPM).
       Authentic uneven per-bank 90/180/270-deg intervals produce iconic 0.5x/1.5x/2.0x/2.5x/3.5x
       cross-plane sub-harmonic baritone growl + chesty 140-320 Hz exhaust thunder + deep overrun burble.
  2. BMW M4 GT3 (Gt3TurboI6BmwM4):
       3.0L Twin-Turbo Inline-6 (P58, firing order 1-5-3-6-2-4, ~7,200 RPM).
       Even 120-deg firing with twin-scroll 3-cyl manifold pairing -> crisp 3.0x/6.0x/9.0x metallic
       straight-six rasp + turbo-muffled exhaust bark + dedicated twin-turbo spool & BOV/wastegate flutter.
  3. McLaren 720S GT3 (Gt3TurboV8McLaren720S):
       4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, alternating 90-deg banks, ~8,200 RPM).
       Pure even-firing 4.0x/8.0x/12.0x high-revving flat-plane exotic shriek (zero cross-plane lope)
       + high-pressure twin-turbo spool & rapid wastegate flutter/overrun pops.

Run from repository root:
    python Tools/Audio/BuildGt3Wave1CBank.py
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, filtfilt, sosfiltfilt

SR = 48000
ROOT = Path(__file__).resolve().parents[2]
OUT_DIR = ROOT / "Content" / "Audio" / "Samples"
REPORT_DIR = ROOT / "Saved" / "AudioSources"


def circular_lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    pad = min(len(x), 4096)
    sos = butter(order, min(hz / (SR * 0.5), 0.94), btype="lowpass", output="sos")
    ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
    return sosfiltfilt(sos, ext, axis=0)[pad : pad + len(x)]


def circular_highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    pad = min(len(x), 4096)
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.0005), btype="highpass", output="sos")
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


def bandpass(x: np.ndarray, lo: float, hi: float, order: int = 2) -> np.ndarray:
    lo_n = max(lo / (SR * 0.5), 0.0005)
    hi_n = min(hi / (SR * 0.5), 0.94)
    sos = butter(order, [lo_n, hi_n], btype="bandpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def highpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, max(min(hz / (SR * 0.5), 0.94), 0.0005), btype="highpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def lowpass(x: np.ndarray, hz: float, order: int = 2) -> np.ndarray:
    sos = butter(order, min(hz / (SR * 0.5), 0.94), btype="lowpass", output="sos")
    return sosfiltfilt(sos, x, axis=0)


def peaking_eq(x: np.ndarray, hz: float, q: float, gain_db: float, circular: bool = False) -> np.ndarray:
    if abs(gain_db) < 0.05 or hz >= SR * 0.47:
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


def normalize_and_master(x: np.ndarray, target_rms_db: float = -15.0, max_peak_db: float = -2.2) -> np.ndarray:
    x = x - np.mean(x, axis=0, keepdims=True)
    rms = float(np.sqrt(np.mean(x**2)))
    if rms > 1e-9:
        target_rms = 10.0 ** (target_rms_db / 20.0)
        x = x * (target_rms / rms)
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
    x = x - np.mean(x, axis=0, keepdims=True)
    return x


def align_loop_seam(x: np.ndarray) -> np.ndarray:
    """Rotate a seamless periodic loop to start at minimum 2nd-derivative wrap curvature."""
    if len(x) < 16:
        return x
    xm1 = np.roll(x, 1, axis=0)
    xm2 = np.roll(x, 2, axis=0)
    d2 = np.max(np.abs(x - (2.0 * xm1 - xm2)), axis=1)
    best = int(np.argmin(d2))
    return np.roll(x, -best, axis=0)


def apply_oneshot_fades(x: np.ndarray, head_ms: float = 1.2, tail_ms: float = 28.0) -> np.ndarray:
    x = x.copy()
    n_head = max(4, int(round(head_ms * 0.001 * SR)))
    n_tail = min(len(x) // 3, max(16, int(round(tail_ms * 0.001 * SR))))
    # Start strictly at 0.0 so trigger produces zero click
    ramp_in = np.linspace(0.0, 1.0, n_head)[:, None]
    ramp_out = np.linspace(1.0, 0.0, n_tail)[:, None]
    x[:n_head] *= ramp_in
    x[-n_tail:] *= ramp_out
    x[0] = 0.0
    x[-1] = 0.0
    return x


def write_sample(name: str, x: np.ndarray, is_loop: bool, report: list[str]) -> dict[str, float]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if is_loop:
        x = align_loop_seam(x)
    else:
        x = x.copy()
        x[0] = 0.0
    pcm = np.clip(np.round(x * 32767.0), -32767, 32767).astype(np.int16)
    path = OUT_DIR / name
    wavfile.write(path, SR, pcm)

    xf = pcm.astype(np.float64) / 32768.0
    peak = float(np.max(np.abs(xf)))
    rms = float(np.sqrt(np.mean(xf**2)))
    dc = float(np.max(np.abs(np.mean(xf, axis=0))))
    if is_loop and len(xf) > 4:
        pred0 = 2.0 * xf[-1] - xf[-2]
        seam = float(np.max(np.abs(xf[0] - pred0)))
        interior_d2 = float(np.percentile(np.abs(xf[2:] - 2.0 * xf[1:-1] + xf[:-2]), 99.5))
        seam_ratio = seam / max(interior_d2, 1e-6)
    else:
        seam = 0.0
        seam_ratio = 0.0

    m = xf.mean(axis=1)
    spec = np.abs(np.fft.rfft(m)) ** 2
    freqs = np.fft.rfftfreq(len(m), 1.0 / SR)
    tot = float(spec.sum()) + 1e-12
    centroid = float((freqs * spec).sum() / tot)
    f_lo = float(spec[(freqs >= 60.0) & (freqs < 350.0)].sum() / tot)
    f_mid = float(spec[(freqs >= 350.0) & (freqs < 1500.0)].sum() / tot)
    f_hi = float(spec[(freqs >= 1500.0) & (freqs < 6000.0)].sum() / tot)

    peak_db = 20.0 * math.log10(max(peak, 1e-9))
    rms_db = 20.0 * math.log10(max(rms, 1e-9))
    dur = len(xf) / SR
    line = (
        f"{name:34s} {dur:4.2f}s rms={rms_db:6.2f} pk={peak_db:6.2f} "
        f"cent={centroid:6.1f}Hz lo={f_lo:.2f} mid={f_mid:.2f} hi={f_hi:.2f} "
        f"dc={dc:.5f} seam={seam_ratio:4.2f}x {'LOOP' if is_loop else 'SHOT'}"
    )
    print("  " + line)
    report.append(line)
    return {
        "centroid": centroid,
        "f_lo": f_lo,
        "f_mid": f_mid,
        "f_hi": f_hi,
        "peak_db": peak_db,
        "rms_db": rms_db,
        "seam_ratio": seam_ratio,
    }


def make_loop_length(rpm: float, target_sec: float) -> tuple[int, int, float]:
    """Compute exact integer-cycle loop length locked to the 720-deg 4-stroke cycle (f_0.5x = RPM/120)."""
    f_half = rpm / 120.0  # 0.5x crank order (one complete 4-stroke cycle of all cylinders)
    cycles = max(8, int(round(target_sec * f_half)))
    n = int(round(cycles * SR / f_half))
    f_half_q = cycles * SR / n
    return n, cycles, f_half_q


def synth_bank_pulse_train(
    n: int,
    t: np.ndarray,
    f_half_q: float,
    firing_angles_deg: list[float],
    cyl_gains: list[float],
    sharpness: float,
    decay_angle_deg: float,
    rng: np.random.Generator,
    cycle_jitter: float = 0.08,
) -> np.ndarray:
    """Synthesize a physically periodic 4-stroke exhaust pressure pulse train for one cylinder bank.

    Each cylinder fires at its exact 720-degree crank angle with an asymmetric combustion blowdown
    pressure wave (fast flame-front rise + exponential gas-expansion decay) and subtle periodic
    cycle-to-cycle IMEP variation. Strictly periodic over n samples (zero seam discontinuity!).
    """
    out = np.zeros(n, dtype=np.float64)
    # Periodic cycle-to-cycle combustion energy breathing (exact integer cycles over loop)
    im_mod = (
        1.0
        + cycle_jitter * 0.55 * np.sin(2.0 * math.pi * (max(1, int(round(f_half_q * n / SR / 4))) * SR / n) * t + rng.uniform(0, 6.28))
        + cycle_jitter * 0.45 * np.sin(2.0 * math.pi * (max(1, int(round(f_half_q * n / SR / 7))) * SR / n) * t + rng.uniform(0, 6.28))
    )
    decay_frac = max(decay_angle_deg / 720.0, 0.015)
    rise_frac = decay_frac / max(sharpness, 2.0)

    for deg, gain in zip(firing_angles_deg, cyl_gains):
        phase = (f_half_q * t - (deg / 720.0)) % 1.0
        # Asymmetric combustion pressure blowdown pulse with slight negative scavenging trough
        pulse = (1.0 - np.exp(-phase / rise_frac)) * np.exp(-phase / decay_frac)
        scavenge = -0.22 * np.exp(-((phase - decay_frac * 2.1) ** 2) / (2.0 * (decay_frac * 0.85) ** 2))
        out += gain * (pulse + scavenge)

    # Remove DC and modulate by periodic IMEP breathing
    out = (out - np.mean(out)) * im_mod
    return out


def synth_harmonic_orders(
    n: int,
    t: np.ndarray,
    f_half_q: float,
    order_weights: list[tuple[float, float]],
    bank_phase_spread: float,
    fm_depth: float,
    rng: np.random.Generator,
    max_hz: float = 7800.0,
) -> np.ndarray:
    """Synthesize phase-locked engine-order harmonic series relative to 1.0x crank (2 * f_half_q).

    Every order `k` (e.g., 0.5, 1.5, 2.0, 3.0, 4.0, 6.0, 8.0) is an exact integer multiple of
    `f_half_q`, guaranteeing 100% phase-locked periodic wrap with zero seam click!
    """
    cycles = max(1, int(round(f_half_q * n / SR)))
    f_mod1 = max(1, cycles // 5) * SR / n
    f_mod2 = max(1, cycles // 9) * SR / n
    fm_l = fm_depth * (0.65 * np.sin(2.0 * math.pi * f_half_q * t + 0.3) + 0.35 * np.sin(2.0 * math.pi * f_mod1 * t + 1.2))
    fm_r = fm_depth * (0.65 * np.sin(2.0 * math.pi * f_half_q * t + 0.9) + 0.35 * np.sin(2.0 * math.pi * f_mod2 * t + 2.5))
    am_grit = 1.0 + 0.20 * periodic_noise(n, rng, 16.0, 120.0, tilt=-0.2)

    out = np.zeros((n, 2), dtype=np.float64)
    for order, wt in order_weights:
        mult_half = int(round(order * 2.0))
        if mult_half <= 0 or wt <= 0.0:
            continue
        fk = mult_half * f_half_q
        if fk < 28.0 or fk > max_hz:
            continue
        ph0 = float(rng.uniform(0.0, 2.0 * math.pi))
        lr_diff = bank_phase_spread * min(order / 4.0, 2.2)
        out[:, 0] += wt * np.sin(2.0 * math.pi * fk * t + (order * 0.08) * fm_l + ph0)
        out[:, 1] += wt * np.sin(2.0 * math.pi * fk * t + (order * 0.08) * fm_r + ph0 + lr_diff)

    return out * am_grit


def build_gearbox_sample(
    name: str,
    f_mesh: float,
    f_shaft: float,
    f_pinion: float,
    hi_eq_hz: float,
    hi_eq_db: float,
    rng: np.random.Generator,
    report: list[str],
) -> None:
    """Build exact-periodic 1.20s straight-cut sequential gearbox whine."""
    n = int(1.20 * SR)
    t = np.arange(n) / SR
    # Quantize to exact integer cycles in 1.20s
    f_mesh_q = round(f_mesh * 1.20) / 1.20
    f_shaft_q = round(f_shaft * 1.20) / 1.20
    f_pin_q = round(f_pinion * 1.20) / 1.20

    gb = np.zeros((n, 2), dtype=np.float64)
    for ch, ph in enumerate((0.0, 0.41)):
        fm = 0.042 * np.sin(2.0 * math.pi * f_shaft_q * t + ph)
        s1 = 1.00 * np.sin(2.0 * math.pi * f_mesh_q * t + fm + ph)
        s1_sb = (
            0.22 * np.sin(2.0 * math.pi * (f_mesh_q - f_shaft_q) * t + ph * 1.3)
            + 0.22 * np.sin(2.0 * math.pi * (f_mesh_q + f_shaft_q) * t + ph * 0.7)
        )
        s2 = 0.40 * np.sin(2.0 * math.pi * 2.0 * f_mesh_q * t + 1.7 * fm + 0.5 + ph)
        s3 = 0.16 * np.sin(2.0 * math.pi * 3.0 * f_mesh_q * t + 2.3 * fm + 1.1 + ph)
        s4 = 0.07 * np.sin(2.0 * math.pi * 4.0 * f_mesh_q * t + 2.7 * fm + 1.8 + ph)
        s_pin = 0.26 * np.sin(2.0 * math.pi * f_pin_q * t + ph * 1.5)
        gb[:, ch] = s1 + s1_sb + s2 + s3 + s4 + s_pin
    gb += periodic_noise(n, rng, f_mesh_q * 0.75, min(f_mesh_q * 4.5, 5600.0), tilt=-0.22) * 0.19
    gb = peaking_eq(gb, f_mesh_q, 2.0, 2.0, circular=True)
    gb = peaking_eq(gb, hi_eq_hz, 1.4, hi_eq_db, circular=True)
    write_sample(name, normalize_and_master(gb, -15.0, -2.5), True, report)


def build_turbo_spool_sample(
    name: str,
    f_impeller: float,
    twin_detune_hz: float,
    air_lo: float,
    air_hi: float,
    rng: np.random.Generator,
    report: list[str],
) -> None:
    """Build exact-periodic 1.20s twin-turbo compressor spool whistle + pressurized intake air rush."""
    n = int(1.20 * SR)
    t = np.arange(n) / SR
    f1_l = round(f_impeller * 1.20) / 1.20
    f1_r = round((f_impeller + twin_detune_hz) * 1.20) / 1.20
    f_mod = 5.0  # 6 exact cycles in 1.20s

    out = np.zeros((n, 2), dtype=np.float64)
    for ch, (f0, ph) in enumerate(((f1_l, 0.0), (f1_r, 0.52))):
        # Subtle aerodynamic FM flutter on spinning compressor impeller blades
        fm = 0.10 * np.sin(2.0 * math.pi * f_mod * t + ph) + 0.05 * np.sin(2.0 * math.pi * 12.5 * t + ph * 1.7)
        # Main blade-pass whistle + sub-shaft + 1.5x/2x harmonic sheen (not a pure sterile sine!)
        whistle = (
            1.00 * np.sin(2.0 * math.pi * f0 * t + fm + ph)
            + 0.34 * np.sin(2.0 * math.pi * (f0 * 1.5) * t + 1.4 * fm + ph + 0.4)
            + 0.28 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 1.8 * fm + ph + 1.1)
            + 0.18 * np.sin(2.0 * math.pi * (f0 * 0.5) * t + 0.6 * fm + ph + 0.8)
        )
        # Modulate slightly with turbulent intake air grain so it breathes like pressurized air
        grain = 0.72 + 0.28 * periodic_noise(n, rng, 25.0, 260.0, tilt=-0.3)[:, ch]
        out[:, ch] = whistle * grain

    # Pressurized compressor-housing aerodynamic air rush
    air = periodic_noise(n, rng, air_lo, air_hi, tilt=-0.18)
    # Cross-bleed L/R twin turbos for cohesive center-wide stereo image
    mid = 0.5 * (out[:, 0] + out[:, 1])
    side = 0.5 * (out[:, 0] - out[:, 1])
    out[:, 0] = mid + 0.62 * side
    out[:, 1] = mid - 0.62 * side

    spool = out * 0.76 + air * 0.52
    spool = circular_bandpass(spool, max(1200.0, f_impeller * 0.42), min(9200.0, f_impeller * 2.65), order=2)
    spool = peaking_eq(spool, f_impeller, 2.2, 3.0, circular=True)
    write_sample(name, normalize_and_master(spool, -14.8, -2.5), True, report)


def build_wastegate_flutter_sample(
    name: str,
    dur_s: float,
    flutter_hz: float,
    chirp_lo: float,
    chirp_hi: float,
    hiss_mix: float,
    rng: np.random.Generator,
    report: list[str],
) -> None:
    """Build authentic off-throttle BOV / wastegate compressor-surge flutter ('stututu') one-shot."""
    n = int(round(dur_s * SR))
    t = np.arange(n) / SR

    # Decaying train of compressor-surge stall pulses (pressure waves slapping impeller blades)
    # Flutter rate slows slightly as boost pressure bleeds off
    inst_rate = flutter_hz * (1.0 - 0.28 * (t / dur_s))
    phase = np.cumsum(inst_rate) / SR
    # Sharp aerodynamic chop envelope (4-5 distinct pulses)
    chop = (0.5 + 0.5 * np.cos(2.0 * math.pi * phase - 0.6)) ** 2.4
    master_env = (1.0 - np.exp(-t / 0.0045)) * np.exp(-t / (dur_s * 0.34))

    # Bandlimited turbulent surge air + subtle resonant blade-stall chirp dropping in pitch
    raw_n = rng.standard_normal((n, 2))
    surge_mid = bandpass(raw_n, chirp_lo, chirp_hi, order=2)
    surge_hi = bandpass(raw_n, chirp_hi * 0.85, min(8800.0, chirp_hi * 2.1), order=2)

    # Pitch-dropping aerodynamic stall tone modulated by the turbulent air
    f_chirp = (chirp_lo * 0.72 + chirp_hi * 0.45) * (1.0 - 0.34 * (t / dur_s))
    ph_c = 2.0 * math.pi * np.cumsum(f_chirp) / SR
    chirp_tone = np.stack(
        [
            np.sin(ph_c) + 0.35 * np.sin(1.48 * ph_c + 0.4),
            np.sin(ph_c * 1.015 + 0.5) + 0.35 * np.sin(1.50 * ph_c + 0.9),
        ],
        axis=1,
    )

    # Initial crisp dump-valve release hiss followed by rhythmic compressor flutter
    initial_hiss = surge_hi * np.exp(-t / 0.055)[:, None] * hiss_mix
    flutter_body = (surge_mid * 0.85 + surge_hi * 0.45 + chirp_tone * 0.42) * (chop * master_env)[:, None]

    out = initial_hiss + flutter_body
    out = highpass(out, 650.0, order=2)
    out = apply_oneshot_fades(out, head_ms=1.5, tail_ms=35.0)
    write_sample(name, normalize_and_master(out, -13.8, -1.8), False, report)


# =============================================================================
# 1. MERCEDES-AMG GT3 EVO — 6.2L NA Cross-Plane 90-deg V8 (M159, ~7,500 RPM)
# =============================================================================
def build_amg_v8_bank(report: list[str]) -> None:
    print("\n[1/3] Building Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane 90-deg V8) bank...")
    rng = np.random.default_rng(6208)

    # Real M159 cross-plane 90-deg V8 firing order 1-5-4-2-6-3-7-8 over 720 deg:
    # Left bank (1-3-5-7):  0, 180, 270, 450 deg  (uneven 180-90-180-270 -> iconic cross-plane burble!)
    # Right bank (2-4-6-8): 90, 360, 540, 630 deg (uneven 270-180-90-180!)
    left_angles = [0.0, 180.0, 270.0, 450.0]
    right_angles = [90.0, 360.0, 540.0, 630.0]
    left_gains = [1.05, 0.94, 1.02, 0.97]
    right_gains = [0.98, 1.04, 0.93, 1.01]

    def render_amg_band(rpm: float, target_sec: float, rms_db: float, is_off: bool) -> np.ndarray:
        n, _, f_half_q = make_loop_length(rpm, target_sec)
        t = np.arange(n) / SR
        rev = min(max((rpm - 1250.0) / 6050.0, 0.0), 1.0)
        f4 = 8.0 * f_half_q  # 4.0x primary V8 firing frequency

        # 1) Dual-bank cross-plane combustion pressure trains
        sharp = (3.4 + 2.8 * rev) * (0.78 if is_off else 1.0)
        decay_deg = 62.0 - 18.0 * rev + (12.0 if is_off else 0.0)
        bl = synth_bank_pulse_train(n, t, f_half_q, left_angles, left_gains, sharp, decay_deg, rng, cycle_jitter=0.11 if not is_off else 0.16)
        br = synth_bank_pulse_train(n, t, f_half_q, right_angles, right_gains, sharp, decay_deg, rng, cycle_jitter=0.11 if not is_off else 0.16)

        # Dual side-exit AMG exhaust stereo image (strong bank separation + X-pipe cross-bleed)
        # Small L/R acoustic path delay (0.25 ms) for natural close-mic width
        br_del = np.roll(br, 12)
        bl_del = np.roll(bl, 12)
        pulse_st = np.stack([0.76 * bl + 0.24 * br_del, 0.76 * br + 0.24 * bl_del], axis=1)
        pulse_st /= float(np.sqrt(np.mean(pulse_st**2))) + 1e-9

        # 2) Explicit cross-plane harmonic stack emphasizing 0.5x/1.5x/2.0x/2.5x/3.5x baritone growl + 4.0x/6.0x/8.0x
        if is_off:
            orders = [
                (0.5, 0.28 * (1.0 - 0.55 * rev)),
                (1.0, 0.34 * (1.0 - 0.35 * rev)),
                (1.5, 0.42 * (1.0 - 0.25 * rev)),
                (2.0, 0.78 * (1.0 - 0.20 * rev)),
                (2.5, 0.44),
                (3.0, 0.28),
                (3.5, 0.36),
                (4.0, 0.72 + 0.20 * rev),
                (4.5, 0.22),
                (5.5, 0.18 + 0.14 * rev),
                (6.0, 0.28 + 0.20 * rev),
                (8.0, 0.18 + 0.22 * rev),
                (10.0, 0.08 + 0.14 * rev),
            ]
        else:
            orders = [
                (0.5, 0.36 * (1.0 - 0.65 * rev)),   # lumpy 6.2L race cam at low RPM
                (1.0, 0.42 * (1.0 - 0.40 * rev)),
                (1.5, 0.54 * (1.0 - 0.25 * rev)),   # signature cross-plane sub-harmonic
                (2.0, 0.92 * (1.0 - 0.18 * rev)),   # thunderous 2.0x half-firing baritone!
                (2.5, 0.56 * (1.0 - 0.10 * rev)),   # uneven bank interference growl
                (3.0, 0.34),
                (3.5, 0.48 + 0.08 * rev),           # classic cross-plane sideband around 4.0x
                (4.0, 0.95 + 0.25 * rev),           # 4.0x V8 fundamental
                (4.5, 0.30 + 0.10 * rev),
                (5.5, 0.20 + 0.16 * rev),
                (6.0, 0.36 + 0.26 * rev),           # upper-mid V8 roar
                (8.0, 0.22 + 0.34 * rev),           # high-RPM bark (kept darker than flat-plane!)
                (10.0, 0.10 + 0.20 * rev),
                (12.0, 0.05 + 0.12 * rev),
            ]
        harm = synth_harmonic_orders(n, t, f_half_q, orders, bank_phase_spread=0.52, fm_depth=0.14, rng=rng, max_hz=5600.0)
        harm /= float(np.sqrt(np.mean(harm**2))) + 1e-9

        # 3) Asymmetric race-header waveshaping on low-mid combustion core + crisp upper header bark
        core = pulse_st * 0.56 + harm * 0.68
        drive = (1.85 + 1.85 * rev) * (0.80 if is_off else 1.0)
        shaped = np.tanh(core * drive + 0.28 * (core * drive) ** 2) - 0.10 * core
        # Extract upper-mid open-header harmonic grit from the asymmetric waveshaper
        header_bite = circular_bandpass(shaped, max(450.0, f4 * 1.4), 5200.0, order=2)
        header_bite /= float(np.sqrt(np.mean(header_bite**2))) + 1e-9
        body = core * 0.54 + shaped * 0.52 + header_bite * (0.10 + 0.34 * (rev ** 1.25))

        # 4) Firing-rate-pulsed deep race-exhaust gas roar (chesty mid-bark + raw NA straight-pipe grit)
        env_raw = np.abs(pulse_st.mean(axis=1))
        env_lp = circular_lowpass(env_raw[:, None], 42.0, order=2)[:, 0]
        env_mod = np.clip(0.55 + 0.45 * (env_lp / (float(np.mean(env_lp)) + 1e-9)), 0.35, 1.60)
        p_l = 0.45 + 0.35 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f4 * t)) + 0.20 * (0.5 + 0.5 * np.cos(2.0 * math.pi * (4.0 * f_half_q) * t))
        p_r = 0.45 + 0.35 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f4 * t + 0.7)) + 0.20 * (0.5 + 0.5 * np.cos(2.0 * math.pi * (4.0 * f_half_q) * t + 1.1))
        rasp_lo = 340.0 + 520.0 * rev
        rasp_hi = 1950.0 + 2800.0 * rev
        rasp = periodic_noise(n, rng, rasp_lo, rasp_hi, tilt=-0.42) * env_mod[:, None]
        rasp[:, 0] *= p_l
        rasp[:, 1] *= p_r
        # Strong deep burble flutter + hollow decel air on off-throttle overrun (enhances On-vs-Off contrast >= 7.5 dB!)
        if is_off:
            burble = periodic_noise(n, rng, 95.0, 480.0, tilt=-0.40) * (0.5 + 0.5 * np.sin(2.0 * math.pi * (max(2, int(round(14.0 * n / SR))) * SR / n) * t)[:, None])
            rasp = rasp * 0.65 + burble * 0.65
            body = body * 0.72
        rasp /= float(np.sqrt(np.mean(rasp**2))) + 1e-9

        out = body + rasp * (0.18 + 0.28 * rev + (0.12 if is_off else 0.0))

        # 5) Wave 1: Keep stationary cavity EQ neutral offline (NO sliding peaking_eq!) so runtime 95/230/780 Hz
        #    stationary physical formant bank shapes the real exhaust cavity cleanly across all RPMs!
        hp_hz = 34.0 + 40.0 * rev
        lp_hz = 1050.0 + 4200.0 * (rev ** 1.20) if not is_off else (650.0 + 3200.0 * (rev ** 1.35))
        out = circular_highpass(out, hp_hz, order=2)
        out = circular_lowpass(out, lp_hz, order=2)
        return normalize_and_master(out, rms_db, -2.1)

    on_specs = [
        (1250.0, 1.50, -15.4),
        (2400.0, 1.38, -14.6),
        (3600.0, 1.32, -14.1),
        (4900.0, 1.26, -13.7),
        (6100.0, 1.24, -13.5),
        (7300.0, 1.20, -13.3),
    ]
    for rpm, dur, rms_db in on_specs:
        write_sample(f"gt3_v8amg_on_{int(rpm)}.wav", render_amg_band(rpm, dur, rms_db, False), True, report)

    off_specs = [
        (2100.0, 1.36, -16.8),
        (3800.0, 1.28, -16.3),
        (5400.0, 1.24, -15.8),
        (7000.0, 1.20, -15.5),
    ]
    for rpm, dur, rms_db in off_specs:
        write_sample(f"gt3_v8amg_off_{int(rpm)}.wav", render_amg_band(rpm, dur, rms_db, True), True, report)

    # Deepest front-mid rear-transaxle straight-cut sequential whine (780 Hz nominal)
    build_gearbox_sample("gt3_v8amg_gearbox_whine.wav", 780.0, 42.0, 510.0, 1950.0, 1.2, rng, report)

    # 3-variant round-robin AMG UpshiftBark, DownshiftBlip & ExhaustPop (zero machine-gunning!)
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(62080 + v_idx * 173)
        # AMG throaty upshift cut bark + heavy transaxle dog-ring thud
        n_up = int(round((0.29 + 0.022 * v_idx) * SR))
        tu = np.arange(n_up) / SR
        thud_f = (126.0 + 12.0 * v_idx) * (1.0 + 0.55 * np.exp(-tu / (0.017 + 0.003 * v_idx)))
        thud = np.sin(2.0 * math.pi * np.cumsum(thud_f) / SR)[:, None] * np.exp(-tu / (0.026 + 0.004 * v_idx))[:, None]
        v8_cut_f = (210.0 + 18.0 * v_idx) * (1.0 + 0.25 * np.exp(-tu / 0.04))
        v8_cut = (
            np.sin(2.0 * math.pi * np.cumsum(v8_cut_f) / SR)[:, None]
            + 0.65 * np.sin(2.0 * math.pi * np.cumsum(v8_cut_f * 0.5) / SR)[:, None]
        ) * np.exp(-tu / 0.055)[:, None]
        un = vrng.standard_normal((n_up, 2))
        boom = (
            bandpass(un, 70.0 + 10.0 * v_idx, 340.0 + 40.0 * v_idx) * 1.48 * np.exp(-tu / 0.032)[:, None]
            + bandpass(un, 460.0 + 60.0 * v_idx, 2400.0 + 250.0 * v_idx) * 0.85 * np.exp(-tu / 0.018)[:, None]
        )
        up = thud * 0.72 + v8_cut * 0.45 + boom * 1.05
        up = apply_oneshot_fades(up, head_ms=1.2, tail_ms=32.0)
        write_sample(f"gt3_v8amg_upshift_bark{suf}.wav", normalize_and_master(up, -13.0, -1.5), False, report)

        # AMG baritone downshift throttle blip
        n_dn = int(round((0.33 + 0.022 * v_idx) * SR))
        td = np.arange(n_dn) / SR
        env_dn = (np.sin(math.pi * np.minimum(td / (0.25 + 0.018 * v_idx), 1.0)) ** 1.25) * np.exp(-td / 0.16)
        f_blip = (250.0 + 18.0 * v_idx) + (165.0 + 14.0 * v_idx) * np.sin(math.pi * np.minimum(td / 0.14, 1.0))
        ph_b = 2.0 * math.pi * np.cumsum(f_blip) / SR
        blip_body = np.stack(
            [
                0.75 * np.sin(0.5 * ph_b) + 1.0 * np.sin(ph_b) + 0.55 * np.sin(1.5 * ph_b + 0.3) + 0.45 * np.sin(2.0 * ph_b + 0.7),
                0.75 * np.sin(0.5 * ph_b + 0.4) + 1.0 * np.sin(ph_b + 0.2) + 0.55 * np.sin(1.5 * ph_b + 0.8) + 0.45 * np.sin(2.0 * ph_b + 1.0),
            ],
            axis=1,
        )
        blip_body = np.tanh(blip_body * (1.60 + 0.10 * v_idx))
        dn_grit = bandpass(vrng.standard_normal((n_dn, 2)), 170.0 + 25.0 * v_idx, 2100.0 + 200.0 * v_idx) * 0.42
        mech_dn = np.sin(2.0 * math.pi * (108.0 + 8.0 * v_idx) * td)[:, None] * np.exp(-td / 0.025)[:, None] * 0.48
        dn = (blip_body + dn_grit) * env_dn[:, None] + mech_dn
        dn = highpass(dn, 42.0)
        dn = apply_oneshot_fades(dn, head_ms=1.5, tail_ms=35.0)
        write_sample(f"gt3_v8amg_downshift_blip{suf}.wav", normalize_and_master(dn, -13.4, -1.5), False, report)

        # AMG deep deceleration burble & big-displacement cannon overrun pop
        n_pop = int(round((0.27 + 0.028 * v_idx) * SR))
        tp = np.arange(n_pop) / SR
        pn = vrng.standard_normal((n_pop, 2))
        pop_sub = bandpass(pn, 60.0 + 8.0 * v_idx, 260.0 + 30.0 * v_idx) * np.exp(-tp / (0.040 + 0.005 * v_idx))[:, None] * 1.72
        pop_mid = bandpass(pn, 260.0 + 35.0 * v_idx, 1180.0 + 120.0 * v_idx) * np.exp(-tp / 0.022)[:, None] * 1.10
        pop_snap = bandpass(pn, 1150.0 + 140.0 * v_idx, 3600.0) * np.exp(-tp / 0.009)[:, None] * 0.72
        delay = 0.068 + 0.018 * v_idx
        t_echo = np.maximum(tp - delay, 0.0)
        echo_mask = (tp >= delay).astype(np.float64)[:, None]
        pop_echo = bandpass(vrng.standard_normal((n_pop, 2)), 80.0, 580.0) * np.exp(-t_echo / 0.028)[:, None] * echo_mask * (0.62 if v_idx != 2 else 0.78)
        pop = pop_sub + pop_mid + pop_snap + pop_echo
        pop = apply_oneshot_fades(pop, head_ms=1.2, tail_ms=32.0)
        write_sample(f"gt3_v8amg_exhaust_pop{suf}.wav", normalize_and_master(pop, -13.6, -1.5), False, report)


# =============================================================================
# 2. BMW M4 GT3 — 3.0L Twin-Turbo Inline-6 (P58, ~7,200 RPM)
# =============================================================================
def build_bmw_turbo_i6_bank(report: list[str]) -> None:
    print("\n[2/3] Building BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58) bank...")
    rng = np.random.default_rng(3006)

    # Real BMW P58 inline-6 firing order 1-5-3-6-2-4 (even 120-deg spacing):
    # Twin-scroll manifold split into Front 3 cyls (1-2-3: 0, 240, 480 deg) & Rear 3 cyls (4-5-6: 120, 360, 600 deg)
    # merging through twin turbo turbines into a single side-exit race exhaust!
    scroll_a = [0.0, 240.0, 480.0]
    scroll_b = [120.0, 360.0, 600.0]
    gains_a = [1.005, 0.995, 1.000]
    gains_b = [0.998, 1.004, 0.998]

    def render_i6_band(rpm: float, target_sec: float, rms_db: float, is_off: bool) -> np.ndarray:
        n, _, f_half_q = make_loop_length(rpm, target_sec)
        t = np.arange(n) / SR
        rev = min(max((rpm - 1300.0) / 5800.0, 0.0), 1.0)
        f3 = 6.0 * f_half_q  # 3.0x primary inline-6 firing frequency

        # 1) Twin-scroll inline-6 combustion pressure trains (clean even 120-deg inline-6 balance)
        sharp = (3.8 + 2.8 * rev) * (0.82 if is_off else 1.0)
        decay_deg = 52.0 - 15.0 * rev + (8.0 if is_off else 0.0)
        pa = synth_bank_pulse_train(n, t, f_half_q, scroll_a, gains_a, sharp, decay_deg, rng, cycle_jitter=0.04)
        pb = synth_bank_pulse_train(n, t, f_half_q, scroll_b, gains_b, sharp, decay_deg, rng, cycle_jitter=0.04)
        # Side-exit single-manifold exhaust -> tighter center-cohesive stereo image than dual-bank V8
        comb = pa + pb
        comb_r = np.roll(comb, 6)
        pulse_st = np.stack([0.86 * comb + 0.14 * comb_r, 0.86 * comb_r + 0.14 * comb], axis=1)
        # High-pass pulse train below 0.72 * f3 so sub-order rumble never muddies high-RPM straight-6 climb!
        pulse_st = circular_highpass(pulse_st, max(45.0, f3 * 0.72), order=2)
        pulse_st /= float(np.sqrt(np.mean(pulse_st**2))) + 1e-9

        # 2) Signature straight-6 3.0x / 6.0x / 9.0x harmonic stack + subtle 1.5x/4.5x twin-scroll pairing
        # Crucially differentiated from Porsche 992 NA Flat-6:
        #   - Stronger resonant metallic midrange core (6.0x & 9.0x metallic rasp around 750-2400 Hz)
        #   - Turbo-muffled top-end above 5.8 kHz (leaves clean spectral room for live 2.2-6 kHz turbo spool DSP!)
        if is_off:
            orders = [
                (1.5, 0.10 * (1.0 - 0.65 * rev)),
                (3.0, 0.84 * (1.0 - 0.20 * rev)),
                (4.5, 0.18),
                (6.0, 0.74 + 0.28 * rev),
                (9.0, 0.36 + 0.36 * rev),
                (12.0, 0.16 + 0.26 * rev),
                (15.0, 0.06 + 0.16 * rev),
            ]
        else:
            orders = [
                (1.5, 0.14 * (1.0 - 0.75 * rev)),   # subtle low-RPM twin-scroll scroll resonance
                (3.0, 1.18 * (1.0 - 0.08 * rev)),   # rock-solid 3.0x straight-six fundamental
                (4.5, 0.18 + 0.04 * rev),           # metallic side-exit pairing grit
                (6.0, 0.86 + 0.34 * rev),           # iconic BMW M straight-six 6th-order howl!
                (9.0, 0.42 + 0.44 * rev),           # crisp metallic 9th-order rasp
                (12.0, 0.20 + 0.32 * rev),
                (15.0, 0.08 + 0.20 * rev),
            ]
        harm = synth_harmonic_orders(n, t, f_half_q, orders, bank_phase_spread=0.24, fm_depth=0.08, rng=rng, max_hz=6400.0)
        harm /= float(np.sqrt(np.mean(harm**2))) + 1e-9

        # 3) Metallic straight-six tube saturation (odd+even metallic rasp)
        core = pulse_st * 0.38 + harm * 0.82
        drive = (1.65 + 1.85 * (rev ** 1.25)) * (0.78 if is_off else 1.0)
        shaped = np.tanh(core * drive + 0.19 * (core * drive) ** 2) - 0.08 * core
        rasp_harm = circular_bandpass(shaped, max(550.0, f3 * 1.8), 5800.0, order=2)
        rasp_harm /= float(np.sqrt(np.mean(rasp_harm**2))) + 1e-9
        body = core * 0.54 + shaped * 0.50 + rasp_harm * (0.06 + 0.34 * (rev ** 1.45))

        # 4) Pressurized twin-turbo exhaust gas rush + metallic rasp pulsed at 3.0x firing rate
        env_raw = np.abs(pulse_st.mean(axis=1))
        env_lp = circular_lowpass(env_raw[:, None], 48.0, order=2)[:, 0]
        env_mod = np.clip(0.58 + 0.42 * (env_lp / (float(np.mean(env_lp)) + 1e-9)), 0.40, 1.55)
        p3 = 0.48 + 0.52 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f3 * t))
        rasp = periodic_noise(n, rng, 560.0 + 580.0 * rev, 2400.0 + 2400.0 * (rev ** 1.35), tilt=-0.34) * env_mod[:, None] * p3[:, None]
        if is_off:
            # Wet turbo decel overrun hollowing for strong On-vs-Off dynamic contrast (>= 7.5 dB!)
            body = body * 0.68
            decel_air = periodic_noise(n, rng, 180.0, 950.0, tilt=-0.32) * (0.5 + 0.5 * np.sin(2.0 * math.pi * (max(2, int(round(15.0 * n / SR))) * SR / n) * t)[:, None])
            rasp = rasp * 0.65 + decel_air * 0.60
        rasp /= float(np.sqrt(np.mean(rasp**2))) + 1e-9

        out = body + rasp * (0.14 + 0.28 * (rev ** 1.30) + (0.08 if is_off else 0.0))

        # 5) Wave 1: Keep stationary cavity EQ neutral offline (NO sliding peaking_eq!) + authentic twin-turbo
        #    turbine HF damping so runtime 155/640 Hz formants + >4.2 kHz boost LP shape the real P58 exhaust!
        hp_hz = max(46.0, f3 * 0.68)
        lp_hz = 960.0 + 4200.0 * (rev ** 1.42) if not is_off else (760.0 + 2600.0 * (rev ** 1.25))
        out = circular_highpass(out, hp_hz, order=2)
        out = circular_lowpass(out, lp_hz, order=2)
        return normalize_and_master(out, rms_db, -2.1)

    on_specs = [
        (1300.0, 1.48, -15.4),
        (2400.0, 1.38, -14.6),
        (3600.0, 1.30, -14.1),
        (4800.0, 1.26, -13.7),
        (6000.0, 1.24, -13.5),
        (7100.0, 1.20, -13.3),
    ]
    for rpm, dur, rms_db in on_specs:
        write_sample(f"gt3_turboi6_on_{int(rpm)}.wav", render_i6_band(rpm, dur, rms_db, False), True, report)

    off_specs = [
        (2200.0, 1.35, -16.8),
        (3700.0, 1.28, -16.3),
        (5300.0, 1.24, -15.8),
        (6900.0, 1.20, -15.5),
    ]
    for rpm, dur, rms_db in off_specs:
        write_sample(f"gt3_turboi6_off_{int(rpm)}.wav", render_i6_band(rpm, dur, rms_db, True), True, report)

    # Industrial Xtrac carbon-driveline sequential whine (920 Hz nominal)
    build_gearbox_sample("gt3_turboi6_gearbox_whine.wav", 920.0, 48.0, 600.0, 2450.0, 1.7, rng, report)

    # P58 Twin-Turbo Spool (3050 Hz impeller whistle + broad 1.7-5.6 kHz pressurized intake air rush)
    build_turbo_spool_sample("gt3_turboi6_turbo_spool.wav", 3050.0, 48.0, 1700.0, 5600.0, rng, report)

    # 3-variant round-robin M4 WastegateFlutter (heavy ~15 Hz 'stututu'), UpshiftBark, DownshiftBlip, ExhaustPop
    m4_flutter_rates = [14.6, 15.3, 16.0]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(30060 + v_idx * 191)
        build_wastegate_flutter_sample(
            f"gt3_turboi6_wastegate_flutter{suf}.wav",
            0.44 + 0.03 * v_idx,
            m4_flutter_rates[v_idx],
            1250.0 + 90.0 * v_idx,
            3750.0 + 180.0 * v_idx,
            0.52 + 0.06 * v_idx,
            vrng,
            report,
        )

        # BMW M4 punchy turbo-muffled upshift bark + boost-dump chirp
        n_up = int(round((0.27 + 0.020 * v_idx) * SR))
        tu = np.arange(n_up) / SR
        clunk_f = (156.0 + 12.0 * v_idx) * (1.0 + 0.48 * np.exp(-tu / 0.014))
        clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.020)[:, None]
        un = vrng.standard_normal((n_up, 2))
        bark = (
            bandpass(un, 125.0 + 15.0 * v_idx, 660.0 + 60.0 * v_idx) * 1.28 * np.exp(-tu / 0.022)[:, None]
            + bandpass(un, 1150.0 + 130.0 * v_idx, 4200.0 + 250.0 * v_idx) * 0.88 * np.exp(-tu / 0.016)[:, None]
            + bandpass(un, 2300.0 + 180.0 * v_idx, 6000.0) * 0.56 * np.exp(-tu / (0.044 + 0.006 * v_idx))[:, None]
        )
        up = clunk * 0.62 + bark * 1.05
        up = apply_oneshot_fades(up, head_ms=1.0, tail_ms=28.0)
        write_sample(f"gt3_turboi6_upshift_bark{suf}.wav", normalize_and_master(up, -13.0, -1.5), False, report)

        # BMW M4 straight-6 metallic downshift blip
        n_dn = int(round((0.30 + 0.020 * v_idx) * SR))
        td = np.arange(n_dn) / SR
        env_dn = (np.sin(math.pi * np.minimum(td / (0.22 + 0.015 * v_idx), 1.0)) ** 1.3) * np.exp(-td / 0.13)
        f_blip = (300.0 + 20.0 * v_idx) + (205.0 + 18.0 * v_idx) * np.sin(math.pi * np.minimum(td / 0.12, 1.0))
        ph_b = 2.0 * math.pi * np.cumsum(f_blip) / SR
        blip_body = np.stack(
            [
                1.0 * np.sin(ph_b) + 0.78 * np.sin(2.0 * ph_b + 0.2) + 0.42 * np.sin(3.0 * ph_b + 0.6),
                1.0 * np.sin(ph_b + 0.25) + 0.78 * np.sin(2.0 * ph_b + 0.5) + 0.42 * np.sin(3.0 * ph_b + 0.9),
            ],
            axis=1,
        )
        blip_body = np.tanh(blip_body * (1.72 + 0.10 * v_idx))
        dn_rasp = bandpass(vrng.standard_normal((n_dn, 2)), 720.0 + 90.0 * v_idx, 3900.0 + 250.0 * v_idx) * 0.46
        mech_dn = np.sin(2.0 * math.pi * (136.0 + 10.0 * v_idx) * td)[:, None] * np.exp(-td / 0.020)[:, None] * 0.44
        dn = (blip_body + dn_rasp) * env_dn[:, None] + mech_dn
        dn = highpass(dn, 55.0)
        dn = apply_oneshot_fades(dn, head_ms=1.2, tail_ms=30.0)
        write_sample(f"gt3_turboi6_downshift_blip{suf}.wav", normalize_and_master(dn, -13.4, -1.5), False, report)

        # BMW M4 side-exit wet anti-lag / overrun pop
        n_pop = int(round((0.23 + 0.024 * v_idx) * SR))
        tp = np.arange(n_pop) / SR
        pn = vrng.standard_normal((n_pop, 2))
        pop_body = bandpass(pn, 115.0 + 15.0 * v_idx, 540.0 + 50.0 * v_idx) * np.exp(-tp / (0.022 + 0.004 * v_idx))[:, None] * 1.32
        pop_snap = bandpass(pn, 1200.0 + 150.0 * v_idx, 4800.0 + 300.0 * v_idx) * np.exp(-tp / 0.008)[:, None] * 1.28
        pop_tail = bandpass(pn, 380.0, 2100.0) * np.exp(-tp / 0.048)[:, None] * 0.38
        pop = pop_body + pop_snap + pop_tail
        pop = apply_oneshot_fades(pop, head_ms=1.0, tail_ms=26.0)
        write_sample(f"gt3_turboi6_exhaust_pop{suf}.wav", normalize_and_master(pop, -13.6, -1.5), False, report)


# =============================================================================
# 3. McLAREN 720S GT3 — 4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, ~8,200 RPM)
# =============================================================================
def build_mclaren_flatplane_v8_bank(report: list[str]) -> None:
    print("\n[3/3] Building McLaren 720S GT3 (4.0L Twin-Turbo Flat-Plane 180-deg V8 M840T) bank...")
    rng = np.random.default_rng(7208)

    # Real M840T flat-plane 180-deg V8: strictly alternating even 90-deg intervals!
    # Left bank:  0, 180, 360, 540 deg (pure even 180-deg per bank -> ZERO cross-plane uneven lope!)
    # Right bank: 90, 270, 450, 630 deg (exact 90-deg interleave -> razor-clean 4.0x/8.0x/12.0x!)
    left_angles = [0.0, 180.0, 360.0, 540.0]
    right_angles = [90.0, 270.0, 450.0, 630.0]
    left_gains = [1.01, 0.99, 1.00, 1.00]
    right_gains = [1.00, 1.01, 0.99, 1.00]

    def render_fpv8_band(rpm: float, target_sec: float, rms_db: float, is_off: bool) -> np.ndarray:
        n, _, f_half_q = make_loop_length(rpm, target_sec)
        t = np.arange(n) / SR
        rev = min(max((rpm - 1400.0) / 6700.0, 0.0), 1.0)
        f4 = 8.0 * f_half_q  # 4.0x primary even-firing V8 frequency

        # 1) Razor-sharp flat-plane alternating-bank combustion trains
        sharp = (4.6 + 3.8 * rev) * (0.82 if is_off else 1.0)
        decay_deg = 46.0 - 14.0 * rev + (9.0 if is_off else 0.0)
        bl = synth_bank_pulse_train(n, t, f_half_q, left_angles, left_gains, sharp, decay_deg, rng, cycle_jitter=0.05)
        br = synth_bank_pulse_train(n, t, f_half_q, right_angles, right_gains, sharp, decay_deg, rng, cycle_jitter=0.05)

        # Mid-rear dual top/center-exit exhausts with crisp stereo micro-delay
        br_del = np.roll(br, 8)
        bl_del = np.roll(bl, 8)
        pulse_st = np.stack([0.68 * bl + 0.32 * br_del, 0.68 * br + 0.32 * bl_del], axis=1)
        # Keep flat-plane pulse train clean above 0.72 * f4 so zero cross-plane mud leaks in
        pulse_st = circular_highpass(pulse_st, max(58.0, f4 * 0.72), order=2)
        pulse_st /= float(np.sqrt(np.mean(pulse_st**2))) + 1e-9

        # 2) Pure even-firing flat-plane harmonic stack: massive 4.0x, 8.0x, 12.0x, 16.0x shriek!
        # Cross-plane sub-harmonics (0.5x, 1.5x, 2.5x, 3.5x) are ZERO/negligible — unmistakable vs AMG!
        if is_off:
            orders = [
                (2.0, 0.14 * (1.0 - 0.50 * rev)),
                (4.0, 0.86),
                (6.0, 0.18),
                (8.0, 0.72 + 0.24 * rev),
                (12.0, 0.38 + 0.30 * rev),
                (16.0, 0.18 + 0.24 * rev),
                (20.0, 0.08 + 0.14 * rev),
            ]
        else:
            orders = [
                (2.0, 0.16 * (1.0 - 0.60 * rev)),   # minimal single-bank 2.0x (15+ dB below AMG!)
                (4.0, 0.96 * (1.0 - 0.16 * rev)),   # clean 4.0x flat-plane fundamental
                (6.0, 0.16 + 0.06 * rev),
                (8.0, 0.88 + 0.40 * rev),           # searing 8.0x flat-plane exotic shriek!
                (12.0, 0.44 + 0.46 * rev),          # high-RPM supercar upper shimmer
                (16.0, 0.22 + 0.34 * rev),
                (20.0, 0.10 + 0.20 * rev),
            ]
        harm = synth_harmonic_orders(n, t, f_half_q, orders, bank_phase_spread=0.34, fm_depth=0.07, rng=rng, max_hz=7600.0)
        harm /= float(np.sqrt(np.mean(harm**2))) + 1e-9

        # 3) Clean high-revving flat-plane harmonic bite
        core = pulse_st * 0.38 + harm * 0.82
        drive = (1.85 + 1.85 * rev) * (0.78 if is_off else 1.0)
        shaped = np.tanh(core * drive + 0.16 * (core * drive) ** 2) - 0.08 * core
        body = core * 0.50 + shaped * 0.60

        # 4) High-pressure twin-turbo flat-plane exhaust tear pulsed at 4.0x + 8.0x
        env_raw = np.abs(pulse_st.mean(axis=1))
        env_lp = circular_lowpass(env_raw[:, None], 52.0, order=2)[:, 0]
        env_mod = np.clip(0.58 + 0.42 * (env_lp / (float(np.mean(env_lp)) + 1e-9)), 0.40, 1.55)
        p4 = 0.45 + 0.38 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f4 * t)) + 0.17 * (0.5 + 0.5 * np.cos(2.0 * math.pi * (2.0 * f4) * t))
        rasp = periodic_noise(n, rng, 880.0 + 620.0 * rev, 3400.0 + 1800.0 * rev, tilt=-0.35) * env_mod[:, None] * p4[:, None]
        if is_off:
            body = body * 0.66
            decel = periodic_noise(n, rng, 260.0, 1400.0, tilt=-0.30) * (0.5 + 0.5 * np.sin(2.0 * math.pi * (max(2, int(round(20.0 * n / SR))) * SR / n) * t)[:, None])
            rasp = rasp * 0.62 + decel * 0.62
        rasp /= float(np.sqrt(np.mean(rasp**2))) + 1e-9

        out = body + rasp * (0.18 + 0.22 * rev + (0.08 if is_off else 0.0))

        # 5) Wave 1: Neutral stationary EQ offline (NO sliding peaking_eq!) + twin-turbo turbine HF damping
        #    so runtime 290/1150/2800 Hz carbon-tub formants + boost LP keep pure exhaust darker than NA screamers!
        hp_hz = max(68.0, f4 * 0.78)
        lp_hz = 1350.0 + 3800.0 * (rev ** 1.15) if not is_off else (920.0 + 2500.0 * (rev ** 1.15))
        out = circular_highpass(out, hp_hz, order=2)
        out = circular_lowpass(out, lp_hz, order=2)
        return normalize_and_master(out, rms_db, -2.0)

    on_specs = [
        (1400.0, 1.48, -15.4),
        (2700.0, 1.36, -14.5),
        (4100.0, 1.30, -14.0),
        (5500.0, 1.26, -13.6),
        (6900.0, 1.24, -13.4),
        (8100.0, 1.20, -13.2),
    ]
    for rpm, dur, rms_db in on_specs:
        write_sample(f"gt3_turbov8_on_{int(rpm)}.wav", render_fpv8_band(rpm, dur, rms_db, False), True, report)

    off_specs = [
        (2400.0, 1.35, -16.8),
        (4300.0, 1.26, -16.2),
        (6200.0, 1.22, -15.8),
        (7900.0, 1.20, -15.4),
    ]
    for rpm, dur, rms_db in off_specs:
        write_sample(f"gt3_turbov8_off_{int(rpm)}.wav", render_fpv8_band(rpm, dur, rms_db, True), True, report)

    # Close-coupled mid-rear carbon-tub sequential gearbox whine (1120 Hz nominal)
    build_gearbox_sample("gt3_turbov8_gearbox_whine.wav", 1120.0, 54.0, 730.0, 3250.0, 2.3, rng, report)

    # M840T High-Pressure Twin-Turbo Spool (3850 Hz impeller shriek + 2.3-6.8 kHz jet air rush)
    build_turbo_spool_sample("gt3_turbov8_turbo_spool.wav", 3850.0, 64.0, 2300.0, 6800.0, rng, report)

    # 3-variant round-robin 720S WastegateFlutter (sharp ~22 Hz hiss-flutter!), UpshiftBark, DownshiftBlip, ExhaustPop
    mac_flutter_rates = [21.2, 22.4, 23.6]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(72080 + v_idx * 197)
        build_wastegate_flutter_sample(
            f"gt3_turbov8_wastegate_flutter{suf}.wav",
            0.36 + 0.025 * v_idx,
            mac_flutter_rates[v_idx],
            1850.0 + 140.0 * v_idx,
            5100.0 + 220.0 * v_idx,
            0.78 + 0.06 * v_idx,
            vrng,
            report,
        )

        # McLaren 720S razor-sharp flat-plane ignition-cut crack + pressurized turbo sneeze
        n_up = int(round((0.25 + 0.018 * v_idx) * SR))
        tu = np.arange(n_up) / SR
        clunk_f = (190.0 + 15.0 * v_idx) * (1.0 + 0.45 * np.exp(-tu / 0.011))
        clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.016)[:, None]
        un = vrng.standard_normal((n_up, 2))
        crack = (
            bandpass(un, 190.0 + 25.0 * v_idx, 920.0 + 90.0 * v_idx) * 1.05 * np.exp(-tu / 0.015)[:, None]
            + bandpass(un, 1550.0 + 180.0 * v_idx, 6200.0 + 300.0 * v_idx) * 1.15 * np.exp(-tu / 0.012)[:, None]
            + bandpass(un, 2750.0 + 200.0 * v_idx, 7200.0) * 0.66 * np.exp(-tu / (0.038 + 0.005 * v_idx))[:, None]
        )
        up = clunk * 0.56 + crack * 1.05
        up = apply_oneshot_fades(up, head_ms=0.9, tail_ms=25.0)
        write_sample(f"gt3_turbov8_upshift_bark{suf}.wav", normalize_and_master(up, -13.0, -1.5), False, report)

        # McLaren 720S high-revving flat-plane downshift bark
        n_dn = int(round((0.29 + 0.018 * v_idx) * SR))
        td = np.arange(n_dn) / SR
        env_dn = (np.sin(math.pi * np.minimum(td / (0.21 + 0.015 * v_idx), 1.0)) ** 1.35) * np.exp(-td / 0.12)
        f_blip = (410.0 + 24.0 * v_idx) + (255.0 + 20.0 * v_idx) * np.sin(math.pi * np.minimum(td / 0.11, 1.0))
        ph_b = 2.0 * math.pi * np.cumsum(f_blip) / SR
        blip_body = np.stack(
            [
                1.0 * np.sin(ph_b) + 0.82 * np.sin(2.0 * ph_b + 0.3) + 0.48 * np.sin(3.0 * ph_b + 0.8),
                1.0 * np.sin(ph_b + 0.3) + 0.82 * np.sin(2.0 * ph_b + 0.6) + 0.48 * np.sin(3.0 * ph_b + 1.1),
            ],
            axis=1,
        )
        blip_body = np.tanh(blip_body * (1.82 + 0.10 * v_idx))
        dn_rasp = bandpass(vrng.standard_normal((n_dn, 2)), 1250.0 + 150.0 * v_idx, 6000.0) * 0.48
        mech_dn = np.sin(2.0 * math.pi * (160.0 + 12.0 * v_idx) * td)[:, None] * np.exp(-td / 0.018)[:, None] * 0.40
        dn = (blip_body + dn_rasp) * env_dn[:, None] + mech_dn
        dn = highpass(dn, 70.0)
        dn = apply_oneshot_fades(dn, head_ms=1.0, tail_ms=28.0)
        write_sample(f"gt3_turbov8_downshift_blip{suf}.wav", normalize_and_master(dn, -13.3, -1.5), False, report)

        # McLaren 720S snappy high-pressure overrun exhaust crackle/pop
        n_pop = int(round((0.21 + 0.022 * v_idx) * SR))
        tp = np.arange(n_pop) / SR
        pn = vrng.standard_normal((n_pop, 2))
        pop_body = bandpass(pn, 145.0 + 20.0 * v_idx, 640.0 + 60.0 * v_idx) * np.exp(-tp / 0.018)[:, None] * 1.10
        pop_snap = bandpass(pn, 1550.0 + 180.0 * v_idx, 6600.0) * np.exp(-tp / (0.007 + 0.0012 * v_idx))[:, None] * 1.55
        pop_tail = bandpass(pn, 520.0, 2700.0) * np.exp(-tp / 0.036)[:, None] * 0.34
        pop = pop_body + pop_snap + pop_tail
        pop = apply_oneshot_fades(pop, head_ms=0.9, tail_ms=24.0)
        write_sample(f"gt3_turbov8_exhaust_pop{suf}.wav", normalize_and_master(pop, -13.5, -1.5), False, report)


def main() -> int:
    report: list[str] = []
    build_amg_v8_bank(report)
    build_bmw_turbo_i6_bank(report)
    build_mclaren_flatplane_v8_bank(report)

    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    report_path = REPORT_DIR / "wave1c_gt3_bank_report.txt"
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    new_bytes = sum((OUT_DIR / line.split()[0]).stat().st_size for line in report)
    print(f"\nBuilt {len(report)} Wave 1C GT3 samples in {OUT_DIR} ({new_bytes / (1024 * 1024):.2f} MB total).")
    print(f"Report written to {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
