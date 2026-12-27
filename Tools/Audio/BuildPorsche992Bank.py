"""Build and validate Wave 1 reproducible 48 kHz stereo PCM audio bank for Porsche 911 GT3 R (992).

Synthesizes the complete 4.2L Naturally Aspirated 180-deg Flat-6 (9,250 RPM redline)
and rear-mounted 6-speed straight-cut sequential gearbox bank:
  - 6 on-throttle loops  (1500, 3000, 4600, 6300, 7800, 9000 RPM)
  - 4 off-throttle loops (2400, 4500, 6800, 8600 RPM)
  - 1 piercing rear-firewall straight-cut sequential gearbox whine (1450 Hz nominal)
  - 3-variant round-robin UpshiftBark, DownshiftBlip & ExhaustPop transient pools (9 WAVs)

Offline loops intentionally keep stationary physical cavity EQ neutral so Wave 1's
runtime 4-band stationary formant bank (240 Hz lean cut / 1750 Hz / 3900 Hz short-pipe
metallic shriek) performs the physical exhaust coloration without sliding with RPM.

Run from repository root:
    python Tools/Audio/BuildPorsche992Bank.py
"""

from __future__ import annotations

import math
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


def normalize_and_master(x: np.ndarray, target_rms_db: float = -14.8, max_peak_db: float = -2.2) -> np.ndarray:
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


def apply_oneshot_fades(x: np.ndarray, head_ms: float = 1.2, tail_ms: float = 28.0) -> np.ndarray:
    x = x.copy()
    n_head = max(4, int(round(head_ms * 0.001 * SR)))
    n_tail = min(len(x) // 3, max(16, int(round(tail_ms * 0.001 * SR))))
    x[:n_head] *= np.linspace(0.0, 1.0, n_head)[:, None]
    x[-n_tail:] *= np.linspace(1.0, 0.0, n_tail)[:, None]
    x[0] = 0.0
    x[-1] = 0.0
    return x


def write_sample(name: str, x: np.ndarray, is_loop: bool, report: list[str]) -> None:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    if is_loop:
        x = align_loop_seam(x)
    else:
        x = x.copy()
        x[0] = 0.0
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
    f_15_6 = float(spec[(freqs >= 1500.0) & (freqs < 6000.0)].sum() / tot)
    f_3_8 = float(spec[(freqs >= 3000.0) & (freqs < 8000.0)].sum() / tot)
    line = (
        f"{name:34s} {len(xf)/SR:4.2f}s rms={20*math.log10(max(rms,1e-9)):6.2f} "
        f"pk={20*math.log10(max(peak,1e-9)):6.2f} cent={centroid:6.1f}Hz "
        f"1.5-6k={f_15_6:.2f} 3-8k={f_3_8:.2f} dc={dc:.5f} seam={seam_ratio:4.2f}x "
        f"{'LOOP' if is_loop else 'SHOT'}"
    )
    print("  " + line)
    report.append(line)


def make_loop_length(rpm: float, target_sec: float) -> tuple[int, float]:
    f_half = rpm / 120.0
    cycles = max(8, int(round(target_sec * f_half)))
    n = int(round(cycles * SR / f_half))
    return n, cycles * SR / n


def build_porsche_992_bank(report: list[str]) -> None:
    print("\n[Porsche 992] Building 4.2L NA Flat-6 (9,250 RPM) + Rear Sequential bank...")
    rng = np.random.default_rng(9926)

    # Real Porsche 180-deg Flat-6 firing order 1-6-2-4-3-5 (alternating left/right banks every 120 deg):
    # Left bank (1-2-3):  0, 240, 480 deg
    # Right bank (4-5-6): 120, 360, 600 deg
    left_angles = [0.0, 240.0, 480.0]
    right_angles = [120.0, 360.0, 600.0]
    left_gains = [1.02, 0.99, 1.00]
    right_gains = [0.99, 1.02, 0.98]

    def render_flat6_band(rpm: float, target_sec: float, rms_db: float, is_off: bool) -> np.ndarray:
        n, f_half_q = make_loop_length(rpm, target_sec)
        t = np.arange(n) / SR
        rev = min(max((rpm - 1500.0) / 7500.0, 0.0), 1.0)
        f3 = 6.0 * f_half_q  # 3.0x primary boxer firing frequency

        # 1) Alternating opposed-bank short-header combustion pulses
        decay_frac = max((44.0 - 15.0 * rev + (8.0 if is_off else 0.0)) / 720.0, 0.014)
        rise_frac = decay_frac / (5.2 + 4.0 * rev)
        im_mod = 1.0 + (0.14 if is_off else 0.09) * periodic_noise(n, rng, 10.0, 46.0, tilt=-0.3)[:, 0]

        def bank_pulses(angles: list[float], gains: list[float]) -> np.ndarray:
            acc = np.zeros(n, dtype=np.float64)
            for deg, g in zip(angles, gains):
                ph = (f_half_q * t - deg / 720.0) % 1.0
                p = (1.0 - np.exp(-ph / rise_frac)) * np.exp(-ph / decay_frac)
                scav = -0.24 * np.exp(-((ph - decay_frac * 1.9) ** 2) / (2.0 * (decay_frac * 0.78) ** 2))
                acc += g * (p + scav)
            return (acc - np.mean(acc)) * im_mod

        bl = bank_pulses(left_angles, left_gains)
        br = bank_pulses(right_angles, right_gains)
        # Close-coupled dual center-exit GT3 R titanium pipes
        pulse_st = np.stack([0.74 * bl + 0.26 * np.roll(br, 7), 0.74 * br + 0.26 * np.roll(bl, 7)], axis=1)
        pulse_st = circular_highpass(pulse_st, max(58.0, f3 * 0.76), order=2)
        pulse_st /= float(np.sqrt(np.mean(pulse_st**2))) + 1e-9

        # 2) Iconic Porsche 992 Flat-6 3x / 6x / 9x / 12x / 15x / 18x screaming boxer series (ZERO 5x!)
        # Distinct from BMW M4 TT-I6: razor-sharp open NA upper harmonics (9x, 12x, 15x, 18x) extending past 8 kHz!
        if is_off:
            # Leaner fundamental + crisp metallic deceleration chatter for strong On-vs-Off dynamic contrast
            orders = [
                (1.5, 0.06 * (1.0 - 0.6 * rev)),
                (3.0, 0.56 * (1.0 - 0.15 * rev)),
                (6.0, 0.52 + 0.18 * rev),
                (9.0, 0.44 + 0.30 * rev),
                (12.0, 0.22 + 0.24 * rev),
                (15.0, 0.12 + 0.16 * rev),
                (18.0, 0.06 + 0.12 * rev),
            ]
        else:
            orders = [
                (1.5, 0.10 * (1.0 - 0.70 * rev)),
                (3.0, 0.88 * (1.0 - 0.18 * rev)),
                (4.5, 0.10 * (1.0 - 0.40 * rev)),
                (6.0, 0.96 + 0.24 * rev),
                (9.0, 0.74 + 0.62 * rev),      # Iconic 992 GT3 R 9th-order metallic chainsaw shriek!
                (12.0, 0.38 + 0.56 * rev),
                (15.0, 0.22 + 0.44 * rev),
                (18.0, 0.14 + 0.32 * rev),
                (21.0, 0.08 + 0.24 * rev),
                (24.0, 0.04 + 0.16 * rev),
            ]

        am_grit = 1.0 + 0.26 * periodic_noise(n, rng, 18.0, 150.0, tilt=-0.2)
        cycles = max(1, int(round(f_half_q * n / SR)))
        f_m1 = max(1, cycles // 5) * SR / n
        f_m2 = max(1, cycles // 8) * SR / n
        fm_l = 0.09 * (0.65 * np.sin(2.0 * math.pi * f_half_q * t + 0.2) + 0.35 * np.sin(2.0 * math.pi * f_m1 * t + 1.4))
        fm_r = 0.09 * (0.65 * np.sin(2.0 * math.pi * f_half_q * t + 0.9) + 0.35 * np.sin(2.0 * math.pi * f_m2 * t + 2.3))
        harm = np.zeros((n, 2), dtype=np.float64)
        for order, wt in orders:
            fk = int(round(order * 2.0)) * f_half_q
            if fk < 40.0 or fk > 11500.0:
                continue
            ph0 = float(rng.uniform(0.0, 2.0 * math.pi))
            lr = 0.30 * min(order / 6.0, 2.0)
            harm[:, 0] += wt * np.sin(2.0 * math.pi * fk * t + (order * 0.07) * fm_l + ph0)
            harm[:, 1] += wt * np.sin(2.0 * math.pi * fk * t + (order * 0.07) * fm_r + ph0 + lr)
        harm = harm * am_grit
        harm /= float(np.sqrt(np.mean(harm**2))) + 1e-9

        # 3) Sharp NA titanium header harmonic saturation (neutral stationary EQ — runtime formants shape cavity!)
        core = pulse_st * 0.36 + harm * 0.84
        drive = (1.95 + 2.35 * (rev ** 1.45)) * (0.68 if is_off else 1.0)
        shaped = np.tanh(core * drive + 0.24 * (core * drive) ** 2) - 0.10 * core
        upper_bite = circular_bandpass(shaped, max(850.0, f3 * 3.2), 10800.0, order=2)
        upper_bite /= float(np.sqrt(np.mean(upper_bite**2))) + 1e-9
        body = core * 0.50 + shaped * 0.44 + upper_bite * ((0.06 + 0.82 * (rev ** 2.6)) if not is_off else (0.06 + 0.22 * (rev ** 1.3)))

        # 4) Open-pipe NA airflow & metallic boxer rasp pulsed at 3.0x + 6.0x (richer broadband organic texture)
        p3 = 0.42 + 0.38 * (0.5 + 0.5 * np.cos(2.0 * math.pi * f3 * t)) + 0.20 * (0.5 + 0.5 * np.cos(2.0 * math.pi * 2.0 * f3 * t))
        rasp = periodic_noise(n, rng, 1000.0 + 1800.0 * (rev ** 1.8), 4200.0 + 6200.0 * (rev ** 1.8), tilt=-0.05) * p3[:, None]
        if is_off:
            # Metallic deceleration flutter/crackle bed on overrun
            chatter = periodic_noise(n, rng, 500.0, 2600.0, tilt=-0.20) * (
                0.5 + 0.5 * np.sin(2.0 * math.pi * (max(2, int(round(24.0 * n / SR))) * SR / n) * t)[:, None]
            )
            rasp = rasp * 0.55 + chatter * 0.55
        rasp /= float(np.sqrt(np.mean(rasp**2))) + 1e-9

        out = body + rasp * (0.14 + 0.48 * (rev ** 2.4))

        # 5) Clean bandlimiting ONLY (NO sliding cavity peaking_eq — runtime stationary formants do physical coloration!)
        hp_hz = max(62.0, f3 * 0.74)
        lp_hz = (1050.0 + 10200.0 * (rev ** 2.1)) if not is_off else (980.0 + 5400.0 * (rev ** 1.25))
        out = circular_highpass(out, hp_hz, order=2)
        out = circular_lowpass(out, lp_hz, order=2)
        return normalize_and_master(out, rms_db, -2.0)

    for rpm, dur, rms_db in [
        (1500.0, 1.50, -15.4),
        (3000.0, 1.38, -14.6),
        (4600.0, 1.30, -14.1),
        (6300.0, 1.24, -13.7),
        (7800.0, 1.22, -13.4),
        (9000.0, 1.20, -13.2),
    ]:
        write_sample(f"gt3_flat6_on_{int(rpm)}.wav", render_flat6_band(rpm, dur, rms_db, False), True, report)

    for rpm, dur, rms_db in [
        (2400.0, 1.36, -16.4),
        (4500.0, 1.28, -15.9),
        (6800.0, 1.24, -15.4),
        (8600.0, 1.20, -15.0),
    ]:
        write_sample(f"gt3_flat6_off_{int(rpm)}.wav", render_flat6_band(rpm, dur, rms_db, True), True, report)

    # Piercing rear-firewall Porsche Motorsport 6-speed straight-cut sequential whine (1450 Hz nominal!)
    n_gb = int(1.20 * SR)
    t = np.arange(n_gb) / SR
    f_mesh = round(1450.0 * 1.20) / 1.20
    f_shaft = round(60.0 * 1.20) / 1.20
    f_pin = round(920.0 * 1.20) / 1.20
    gb = np.zeros((n_gb, 2), dtype=np.float64)
    for ch, ph in enumerate((0.0, 0.34)):
        fm = 0.048 * np.sin(2.0 * math.pi * f_shaft * t + ph)
        gb[:, ch] = (
            1.00 * np.sin(2.0 * math.pi * f_mesh * t + fm + ph)
            + 0.26 * np.sin(2.0 * math.pi * (f_mesh - f_shaft) * t + ph * 1.2)
            + 0.26 * np.sin(2.0 * math.pi * (f_mesh + f_shaft) * t + ph * 0.8)
            + 0.44 * np.sin(2.0 * math.pi * 2.0 * f_mesh * t + 1.8 * fm + 0.5 + ph)
            + 0.20 * np.sin(2.0 * math.pi * 3.0 * f_mesh * t + 2.4 * fm + 1.1 + ph)
            + 0.09 * np.sin(2.0 * math.pi * 4.0 * f_mesh * t + 2.8 * fm + 1.7 + ph)
            + 0.30 * np.sin(2.0 * math.pi * f_pin * t + ph * 1.4)
        )
    gb += periodic_noise(n_gb, rng, 1100.0, 6200.0, tilt=-0.15) * 0.22
    gb = peaking_eq(gb, f_mesh, 2.0, 2.2, circular=True)
    gb = peaking_eq(gb, 3600.0, 1.4, 2.4, circular=True)
    write_sample("gt3_flat6_gearbox_whine.wav", normalize_and_master(gb, -14.8, -2.5), True, report)

    # 3-variant round-robin Porsche 992 UpshiftBark, DownshiftBlip, ExhaustPop
    suffixes = ["", "_02", "_03"]
    for v_idx, suf in enumerate(suffixes):
        vrng = np.random.default_rng(99210 + v_idx * 137)
        # UpshiftBark: razor-fast pneumatic ignition-cut metallic whip + short-pipe pop
        dur_up = 0.24 + 0.018 * v_idx
        n_up = int(round(dur_up * SR))
        tu = np.arange(n_up) / SR
        clunk_f = (205.0 + 18.0 * v_idx) * (1.0 + 0.46 * np.exp(-tu / (0.010 + 0.002 * v_idx)))
        clunk = np.sin(2.0 * math.pi * np.cumsum(clunk_f) / SR)[:, None] * np.exp(-tu / 0.016)[:, None]
        un = vrng.standard_normal((n_up, 2))
        crack = (
            bandpass(un, 240.0 + 30.0 * v_idx, 1100.0 + 120.0 * v_idx) * 0.95 * np.exp(-tu / 0.014)[:, None]
            + bandpass(un, 1700.0 + 180.0 * v_idx, 6800.0) * (1.28 + 0.10 * v_idx) * np.exp(-tu / (0.011 + 0.002 * v_idx))[:, None]
        )
        up = clunk * 0.54 + crack * 1.10
        up = apply_oneshot_fades(up, head_ms=0.9, tail_ms=24.0)
        write_sample(f"gt3_flat6_upshift_bark{suf}.wav", normalize_and_master(up, -13.0, -1.5), False, report)

        # DownshiftBlip: piercing 9,250 RPM flat-6 ITB rev-match snap
        dur_dn = 0.28 + 0.020 * v_idx
        n_dn = int(round(dur_dn * SR))
        td = np.arange(n_dn) / SR
        env_dn = (np.sin(math.pi * np.minimum(td / (0.20 + 0.015 * v_idx), 1.0)) ** 1.35) * np.exp(-td / 0.115)
        f_blip = (375.0 + 26.0 * v_idx) + (245.0 + 20.0 * v_idx) * np.sin(math.pi * np.minimum(td / 0.105, 1.0))
        ph_b = 2.0 * math.pi * np.cumsum(f_blip) / SR
        blip_body = np.stack(
            [
                0.85 * np.sin(ph_b) + 0.95 * np.sin(2.0 * ph_b + 0.2) + 0.72 * np.sin(3.0 * ph_b + 0.6) + 0.38 * np.sin(4.0 * ph_b + 1.1),
                0.85 * np.sin(ph_b + 0.25) + 0.95 * np.sin(2.0 * ph_b + 0.5) + 0.72 * np.sin(3.0 * ph_b + 0.9) + 0.38 * np.sin(4.0 * ph_b + 1.4),
            ],
            axis=1,
        )
        blip_body = np.tanh(blip_body * (1.85 + 0.12 * v_idx))
        dn_rasp = bandpass(vrng.standard_normal((n_dn, 2)), 1450.0 + 150.0 * v_idx, 6800.0) * 0.54
        mech_dn = np.sin(2.0 * math.pi * (175.0 + 14.0 * v_idx) * td)[:, None] * np.exp(-td / 0.016)[:, None] * 0.42
        dn = (blip_body + dn_rasp) * env_dn[:, None] + mech_dn
        dn = highpass(dn, 75.0)
        dn = apply_oneshot_fades(dn, head_ms=1.0, tail_ms=26.0)
        write_sample(f"gt3_flat6_downshift_blip{suf}.wav", normalize_and_master(dn, -13.2, -1.5), False, report)

        # ExhaustPop: fast dry metallic Porsche short-pipe crackle (with distinct micro-doublets on var 2/3)
        dur_pop = 0.20 + 0.022 * v_idx
        n_pop = int(round(dur_pop * SR))
        tp = np.arange(n_pop) / SR
        pn = vrng.standard_normal((n_pop, 2))
        pop_body = bandpass(pn, 180.0 + 25.0 * v_idx, 780.0 + 80.0 * v_idx) * np.exp(-tp / 0.016)[:, None] * 0.92
        pop_snap = bandpass(pn, 1750.0 + 200.0 * v_idx, 7200.0) * np.exp(-tp / (0.0065 + 0.0012 * v_idx))[:, None] * 1.65
        pop = pop_body + pop_snap
        if v_idx >= 1:
            delay = 0.042 if v_idx == 1 else 0.056
            t_e = np.maximum(tp - delay, 0.0)
            mask = (tp >= delay).astype(np.float64)[:, None]
            pop += bandpass(vrng.standard_normal((n_pop, 2)), 1500.0, 6200.0) * np.exp(-t_e / 0.008)[:, None] * mask * (0.72 if v_idx == 1 else 0.55)
        pop = apply_oneshot_fades(pop, head_ms=0.9, tail_ms=22.0)
        write_sample(f"gt3_flat6_exhaust_pop{suf}.wav", normalize_and_master(pop, -13.5, -1.5), False, report)


def main() -> int:
    report: list[str] = []
    build_porsche_992_bank(report)
    REPORT_DIR.mkdir(parents=True, exist_ok=True)
    report_path = REPORT_DIR / "wave1_porsche992_bank_report.txt"
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    total_bytes = sum((OUT_DIR / line.split()[0]).stat().st_size for line in report)
    print(f"\nBuilt {len(report)} Porsche 992 GT3 R samples in {OUT_DIR} ({total_bytes / (1024 * 1024):.2f} MB total).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
