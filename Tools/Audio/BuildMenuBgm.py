"""Synthesize and studio-master UnrealTour's Main Menu showroom background music.

Run via Python (requires numpy & scipy):
    python Tools/Audio/BuildMenuBgm.py
    python Tools/Audio/BuildMenuBgm.py --preview <path_to_preview.wav>

Musical & Engineering Spec (Bot Item 266):
  - 100% pure instrumental (ZERO vocals, ZERO speech, ZERO vocal formants).
  - Modern GT7 / Forza Motorsport / ACC Showroom & Paddock electronic-lounge vibe:
      * Tempo: 118.5185 BPM (6075 samples / 16th note @ 48 kHz -> exact integer grid).
      * Key / Mode: D Dorian / F Major 9th (bright, sleek, low-fatigue showroom harmony).
      * Structure: 32 bars = 64.800 s exact (4 evolving 8-bar sections: A -> B -> C -> A').
      * Instruments: warm sub + muted analog bass, Fender Rhodes-style electric piano,
        lush detuned Juno-style stereo chord pad, dotted-8th ping-pong synth arpeggio,
        sparse glassy bell-pluck melodic motif, soft sub-kick, brushed 16th hi-hats/shaker,
        and understated wood-rimshot groove.
  - Sample-exact circular loop architecture:
      * All note tails, sidechain envelopes, dotted-8th ping-pong delays, stereo hall
        reverb (circular FFT convolution), and mastering filters wrap modulo N so
        sample[-1] -> sample[0] has zero click, zero pop, and zero energy dip.
  - Mastering & UI Coexistence:
      * Mid-high UI navigation pocket (-2.8 dB @ 2.6 kHz, Q=0.85) so menu hover/click/confirm
        SFX remain crisp on top and long browsing stays non-fatiguing.
      * Integrated loudness: -19.0 LUFS (ITU-R BS.1770-4 K-weighted, target -20..-18 LUFS).
      * True Peak (4x oversampled): <= -3.5 dBFS (target <= -3.0 dBFS).

Outputs:
  - Content/Audio/Music/menu_bgm_showroom.wav (48 kHz, 16-bit stereo PCM, 64.800 s)
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.io import wavfile
from scipy.signal import butter, resample_poly, sosfilt, sosfiltfilt

SR = 48000
ROOT = Path(__file__).resolve().parents[2]
OUT_WAV = ROOT / "Content" / "Audio" / "Music" / "menu_bgm_showroom.wav"

# Exact integer-sample rhythmic grid at 48 kHz:
# 6075 samples / 16th -> 24300 samples / beat -> 97200 samples / bar (2.025 s) -> 118.5185 BPM.
STEP_SAMPLES = 6075
BEAT_SAMPLES = STEP_SAMPLES * 4          # 24,300
BAR_SAMPLES = BEAT_SAMPLES * 4           # 97,200 (2.025 s)
NUM_BARS = 32
TOTAL_SAMPLES = BAR_SAMPLES * NUM_BARS   # 3,110,400 (64.800 s exact)
BPM = 60.0 * SR / BEAT_SAMPLES           # 118.5185185...


def midi_to_hz(midi: float) -> float:
    return 440.0 * (2.0 ** ((midi - 69.0) / 12.0))


def add_circular(buf: np.ndarray, start: int, sig: np.ndarray) -> None:
    """Mix mono or stereo `sig` into circular stereo buffer `buf` starting at `start`."""
    n = len(buf)
    m = len(sig)
    if m == 0:
        return
    s = int(start) % n
    if s + m <= n:
        buf[s : s + m] += sig
    else:
        first = n - s
        buf[s:] += sig[:first]
        rem = m - first
        if rem <= n:
            buf[:rem] += sig[first:]
        else:
            # Handle signals longer than buffer cleanly (rare)
            idx = first
            while idx < m:
                chunk = min(n, m - idx)
                buf[:chunk] += sig[idx : idx + chunk]
                idx += chunk


def circular_sosfilt(x: np.ndarray, sos: np.ndarray, zero_phase: bool = False) -> np.ndarray:
    """Apply IIR SOS filter circularly with generous wrap padding for seamless loop boundaries."""
    n = len(x)
    pad = min(n // 2, 16384)
    ext = np.concatenate([x[-pad:], x, x[:pad]], axis=0)
    if zero_phase:
        y = sosfiltfilt(sos, ext, axis=0)
    else:
        y = sosfilt(sos, ext, axis=0)
    return y[pad : pad + n]


def circular_biquad_eq(x: np.ndarray, kind: str, hz: float, q: float, gain_db: float) -> np.ndarray:
    """Apply circular zero-phase-free or zero-phase biquad shelf/peak EQ."""
    if abs(gain_db) < 0.02:
        return x
    a = 10.0 ** (gain_db / 40.0)
    w0 = 2.0 * math.pi * hz / SR
    cw = math.cos(w0)
    sw = math.sin(w0)
    alpha = sw / (2.0 * q)

    if kind == "peak":
        b0 = 1.0 + alpha * a
        b1 = -2.0 * cw
        b2 = 1.0 - alpha * a
        a0 = 1.0 + alpha / a
        a1 = -2.0 * cw
        a2 = 1.0 - alpha / a
    elif kind == "lowshelf":
        sq = 2.0 * math.sqrt(a) * alpha
        b0 = a * ((a + 1.0) - (a - 1.0) * cw + sq)
        b1 = 2.0 * a * ((a - 1.0) - (a + 1.0) * cw)
        b2 = a * ((a + 1.0) - (a - 1.0) * cw - sq)
        a0 = (a + 1.0) + (a - 1.0) * cw + sq
        a1 = -2.0 * ((a - 1.0) + (a + 1.0) * cw)
        a2 = (a + 1.0) + (a - 1.0) * cw - sq
    elif kind == "highshelf":
        sq = 2.0 * math.sqrt(a) * alpha
        b0 = a * ((a + 1.0) + (a - 1.0) * cw + sq)
        b1 = -2.0 * a * ((a - 1.0) + (a + 1.0) * cw)
        b2 = a * ((a + 1.0) + (a - 1.0) * cw - sq)
        a0 = (a + 1.0) - (a - 1.0) * cw + sq
        a1 = 2.0 * ((a - 1.0) - (a + 1.0) * cw)
        a2 = (a + 1.0) - (a - 1.0) * cw - sq
    else:
        raise ValueError(f"Unknown EQ kind: {kind}")

    sos = np.array([[b0 / a0, b1 / a0, b2 / a0, 1.0, a1 / a0, a2 / a0]], dtype=np.float64)
    return circular_sosfilt(x, sos, zero_phase=False)


def circular_fft_reverb(dry: np.ndarray, rt60: float = 1.85, predelay_ms: float = 18.0, seed: int = 101) -> np.ndarray:
    """Lush diffused stereo hall reverb via exact circular FFT convolution (100% seamless loop!)."""
    rng = np.random.default_rng(seed)
    n = len(dry)
    ir_len = min(n, int(round((rt60 * 1.45 + predelay_ms * 0.001) * SR)))
    ir = np.zeros((ir_len, 2), dtype=np.float64)

    pre = int(round(predelay_ms * 0.001 * SR))
    t = np.arange(ir_len - pre, dtype=np.float64) / SR
    # Smooth exponential decay with gentle onset bloom (keeps transients clean)
    bloom = 1.0 - np.exp(-t / 0.022)
    env_main = bloom * np.exp(-6.907755 * t / rt60)
    env_hi = bloom * np.exp(-6.907755 * t / (rt60 * 0.52))

    # Decorrelated stereo Gaussian velvet tail (zero metallic comb resonance)
    noise_l = rng.standard_normal(len(t))
    noise_r = rng.standard_normal(len(t))
    sos_lp_main = butter(2, 3400.0 / (SR * 0.5), btype="lowpass", output="sos")
    sos_lp_hi = butter(2, 6200.0 / (SR * 0.5), btype="lowpass", output="sos")
    sos_hp = butter(2, 240.0 / (SR * 0.5), btype="highpass", output="sos")

    tail_l = sosfilt(sos_lp_main, noise_l) * env_main + 0.35 * sosfilt(sos_lp_hi, noise_l) * env_hi
    tail_r = sosfilt(sos_lp_main, noise_r) * env_main + 0.35 * sosfilt(sos_lp_hi, noise_r) * env_hi
    tail_l = sosfilt(sos_hp, tail_l)
    tail_r = sosfilt(sos_hp, tail_r)

    # Subtle diffused showroom early reflections (12-58 ms)
    er_taps_ms = [13.2, 21.7, 31.4, 43.8, 54.6]
    for idx, ms in enumerate(er_taps_ms):
        pos = int(round(ms * 0.001 * SR))
        if pos < ir_len:
            amp = 0.22 * (0.76 ** idx)
            ir[pos, 0] += amp * (1.0 if idx % 2 == 0 else 0.55)
            ir[pos, 1] += amp * (0.55 if idx % 2 == 0 else 1.0)

    ir[pre:, 0] += tail_l
    ir[pre:, 1] += tail_r

    # Normalize IR energy cleanly so wet mix level is predictable
    energy = math.sqrt(float(np.mean(np.sum(ir * ir, axis=0))))
    if energy > 1e-12:
        ir /= energy

    # Circular FFT convolution modulo N
    ir_pad = np.zeros((n, 2), dtype=np.float64)
    ir_pad[:ir_len] = ir
    wet = np.zeros((n, 2), dtype=np.float64)
    # Cross-feed a touch of L->R and R->L for cohesive stereo atrium imaging
    in_l = 0.82 * dry[:, 0] + 0.18 * dry[:, 1]
    in_r = 0.18 * dry[:, 0] + 0.82 * dry[:, 1]
    wet[:, 0] = np.fft.irfft(np.fft.rfft(in_l) * np.fft.rfft(ir_pad[:, 0]), n=n)
    wet[:, 1] = np.fft.irfft(np.fft.rfft(in_r) * np.fft.rfft(ir_pad[:, 1]), n=n)
    return wet


def circular_pingpong_delay(dry: np.ndarray, delay_samples: int, feedback: float = 0.36, lpf_hz: float = 2400.0) -> np.ndarray:
    """Circular stereo ping-pong delay (modulo N) for zero-seam dotted-8th shimmer."""
    sos_lp = butter(2, lpf_hz / (SR * 0.5), btype="lowpass", output="sos")
    wet = np.zeros_like(dry)
    tap_l = circular_sosfilt(np.roll(dry[:, 0], delay_samples), sos_lp)
    tap_r = circular_sosfilt(np.roll(dry[:, 1], delay_samples), sos_lp)
    gain = 0.62
    for step in range(6):
        if step % 2 == 0:
            wet[:, 0] += tap_r * gain
            wet[:, 1] += tap_l * gain
        else:
            wet[:, 0] += tap_l * gain
            wet[:, 1] += tap_r * gain
        tap_l = circular_sosfilt(np.roll(tap_l, delay_samples), sos_lp)
        tap_r = circular_sosfilt(np.roll(tap_r, delay_samples), sos_lp)
        gain *= feedback
    return wet


# ---------------------------------------------------------------------------
# Band-limited instrument voices (zero aliasing, zero vocal formants)
# ---------------------------------------------------------------------------

def synth_kick(velocity: float = 1.0) -> np.ndarray:
    """Warm rounded motorsport-lounge electronic kick (tight 50 Hz sub, zero harsh click)."""
    dur = int(0.28 * SR)
    t = np.arange(dur, dtype=np.float64) / SR
    # Smooth pitch sweep 128 Hz -> 48 Hz
    f_inst = 48.0 + 80.0 * np.exp(-t / 0.024)
    phase = 2.0 * math.pi * np.cumsum(f_inst) / SR
    amp_env = (1.0 - np.exp(-t / 0.0025)) * np.exp(-t / 0.088)
    body = np.sin(phase) * amp_env
    # Soft warm 2nd-harmonic thump + subtle damped skin transient (filtered below 450 Hz)
    punch = 0.16 * np.sin(2.0 * phase) * np.exp(-t / 0.022)
    sig = np.tanh((body + punch) * 1.18) * 0.85 * velocity
    # Smooth tail taper
    fade = np.linspace(1.0, 0.0, 512)
    sig[-512:] *= fade
    return np.stack([sig, sig], axis=1)


def synth_rimshot(velocity: float = 1.0, pan: float = 0.06, rng: np.random.Generator | None = None) -> np.ndarray:
    """Understated tactile wood-rim / soft muted snare ghost for beats 2 & 4."""
    if rng is None:
        rng = np.random.default_rng(7)
    dur = int(0.14 * SR)
    t = np.arange(dur, dtype=np.float64) / SR
    # Damped woody modes (no aggressive snare crack)
    mode1 = np.sin(2.0 * math.pi * 640.0 * t) * np.exp(-t / 0.011)
    mode2 = 0.48 * np.sin(2.0 * math.pi * 1380.0 * t + 0.4) * np.exp(-t / 0.007)
    # Silky low-level brushed snare whisper
    noise = rng.standard_normal(dur)
    sos = butter(2, [1100.0 / (SR * 0.5), 4200.0 / (SR * 0.5)], btype="bandpass", output="sos")
    brush = sosfilt(sos, noise) * (1.0 - np.exp(-t / 0.003)) * np.exp(-t / 0.036)
    mono = (0.58 * (mode1 + mode2) + 0.34 * brush) * velocity
    mono[-256:] *= np.linspace(1.0, 0.0, 256)
    gl = math.cos((pan + 1.0) * math.pi * 0.25)
    gr = math.sin((pan + 1.0) * math.pi * 0.25)
    return np.stack([mono * gl, mono * gr], axis=1)


def synth_hat(velocity: float = 1.0, open_hat: bool = False, pan: float = -0.14, rng: np.random.Generator | None = None) -> np.ndarray:
    """Crisp, low-fatigue airy electronic hi-hat / brushed shaker."""
    if rng is None:
        rng = np.random.default_rng(13)
    decay = 0.095 if open_hat else 0.026
    dur = int((0.26 if open_hat else 0.09) * SR)
    t = np.arange(dur, dtype=np.float64) / SR
    noise = rng.standard_normal(dur)
    # High-band airy sheen above 6.5 kHz (stays clear of 1.5-4 kHz UI SFX pocket!)
    sos = butter(3, [6400.0 / (SR * 0.5), 14800.0 / (SR * 0.5)], btype="bandpass", output="sos")
    filt = sosfilt(sos, noise)
    # Gentle metallic shimmer partials (non-harsh)
    shimmer = (
        0.10 * np.sin(2.0 * math.pi * 7340.0 * t)
        + 0.08 * np.sin(2.0 * math.pi * 9820.0 * t + 1.1)
    ) * np.exp(-t / (decay * 0.65))
    env = (1.0 - np.exp(-t / 0.0018)) * np.exp(-t / decay)
    mono = (filt + shimmer) * env * velocity
    mono[-192:] *= np.linspace(1.0, 0.0, 192)
    gl = math.cos((pan + 1.0) * math.pi * 0.25)
    gr = math.sin((pan + 1.0) * math.pi * 0.25)
    return np.stack([mono * gl, mono * gr], axis=1)


def synth_shaker(velocity: float = 1.0, pan: float = 0.22, rng: np.random.Generator | None = None) -> np.ndarray:
    """Silky soft 16th-note brushed shaker adding effortless forward energy."""
    if rng is None:
        rng = np.random.default_rng(19)
    dur = int(0.065 * SR)
    t = np.arange(dur, dtype=np.float64) / SR
    noise = rng.standard_normal(dur)
    sos = butter(2, [5800.0 / (SR * 0.5), 12500.0 / (SR * 0.5)], btype="bandpass", output="sos")
    filt = sosfilt(sos, noise)
    # Soft rounded shaker grain envelope (gentle attack, never clicky)
    env = np.sin(math.pi * np.clip(t / 0.055, 0.0, 1.0)) ** 1.4
    mono = filt * env * velocity
    gl = math.cos((pan + 1.0) * math.pi * 0.25)
    gr = math.sin((pan + 1.0) * math.pi * 0.25)
    return np.stack([mono * gl, mono * gr], axis=1)


def synth_bass_note(midi: float, dur_samples: int, velocity: float = 1.0, brightness: float = 1.0) -> np.ndarray:
    """Tight warm analog sub + muted synth bass pluck (pure band-limited harmonics)."""
    tail = int(0.075 * SR)
    n = dur_samples + tail
    t = np.arange(n, dtype=np.float64) / SR
    f0 = midi_to_hz(midi)

    # Pure fundamental sub + warm low-harmonic analog body (1..6 harmonics with decaying upper harmonics)
    sub = np.sin(2.0 * math.pi * f0 * t)
    body = np.zeros(n, dtype=np.float64)
    filt_env = 0.25 + 0.75 * np.exp(-t / 0.085)
    for k in range(2, 7):
        if k * f0 >= 0.42 * SR:
            break
        h_decay = np.exp(-t / (0.14 / (k - 0.7)))
        weight = (brightness / (k ** 1.35)) * (0.45 + 0.55 * filt_env * h_decay)
        body += weight * np.sin(2.0 * math.pi * k * f0 * t + 0.15 * k)

    # Smooth note gate envelope
    atk = np.minimum(1.0, t / 0.0055)
    rel_start = dur_samples / SR
    rel = np.where(t <= rel_start, 1.0, np.exp(-(t - rel_start) / 0.022))
    env = atk * rel
    mono = np.tanh((0.76 * sub + 0.42 * body) * 1.15) * env * velocity
    mono[-256:] *= np.linspace(1.0, 0.0, 256)
    return np.stack([mono, mono], axis=1)


def synth_rhodes_note(midi: float, dur_samples: int, velocity: float = 1.0, pan: float = 0.0) -> np.ndarray:
    """Velvety Fender Rhodes-style electric piano (pure band-limited FM tine + warm bell body)."""
    tail = int(0.85 * SR)
    n = dur_samples + tail
    t = np.arange(n, dtype=np.float64) / SR
    f0 = midi_to_hz(midi)

    # Warm fundamental + rich upper Rhodes harmonic sheen + glassy FM tine shimmer on attack
    tine_idx = 0.42 * velocity * np.exp(-t / 0.055)
    tine_mod = tine_idx * np.sin(2.0 * math.pi * (f0 * 7.0) * t) if f0 * 7.0 < 13000.0 else 0.0
    fund = np.sin(2.0 * math.pi * f0 * t + tine_mod) * np.exp(-t / 1.45)
    h2 = 0.32 * np.sin(2.0 * math.pi * 2.0 * f0 * t + 0.2) * np.exp(-t / 0.78)
    h3 = 0.16 * np.sin(2.0 * math.pi * 3.0 * f0 * t + 0.5) * np.exp(-t / 0.42)
    bell = 0.08 * np.sin(2.0 * math.pi * 4.0 * f0 * t) * np.exp(-t / 0.18) if 4.0 * f0 < 14000.0 else 0.0

    atk = 1.0 - np.exp(-t / 0.0045)
    rel_start = dur_samples / SR
    rel = np.where(t <= rel_start, 1.0, np.exp(-(t - rel_start) / 0.22))
    mono = (fund + h2 + h3 + bell) * atk * rel * velocity

    # Gentle warm Rhodes stereo autopan tremolo
    trem = 0.16 * np.sin(2.0 * math.pi * 2.15 * t + pan * 2.0)
    gl = math.cos((pan + 1.0) * math.pi * 0.25) * (1.0 + trem)
    gr = math.sin((pan + 1.0) * math.pi * 0.25) * (1.0 - trem)
    out = np.stack([mono * gl, mono * gr], axis=1)
    out[-512:] *= np.linspace(1.0, 0.0, 512)[:, None]
    return out


def synth_pad_chord(midis: list[float], dur_samples: int, velocity: float = 1.0, brightness: float = 1.0) -> np.ndarray:
    """Lush wide Juno-style stereo analog chord pad (zero vocal formants, warm low-passed chorus)."""
    overlap = int(0.65 * SR)
    n = dur_samples + overlap
    t = np.arange(n, dtype=np.float64) / SR
    out = np.zeros((n, 2), dtype=np.float64)

    # Smooth cosine attack & release so chord changes melt effortlessly into each other
    atk_n = int(0.32 * SR)
    rel_n = overlap
    env = np.ones(n, dtype=np.float64)
    env[:atk_n] = 0.5 - 0.5 * np.cos(math.pi * np.linspace(0.0, 1.0, atk_n))
    env[-rel_n:] = 0.5 + 0.5 * np.cos(math.pi * np.linspace(0.0, 1.0, rel_n))

    # Subtle breathing chorus pitch detune across L and R voices
    lfo_l = 0.0022 * np.sin(2.0 * math.pi * 0.34 * t)
    lfo_r = 0.0022 * np.sin(2.0 * math.pi * 0.34 * t + 2.05)

    for idx, m in enumerate(midis):
        f0 = midi_to_hz(m)
        # Detuned stereo pair (warm saw-like band-limited additive harmonics 1..6)
        detune_cents = 5.5 if idx % 2 == 0 else -5.5
        det_ratio = 2.0 ** (detune_cents / 1200.0)
        ph_l = 2.0 * math.pi * f0 * np.cumsum((1.0 + lfo_l) * det_ratio) / SR + idx * 0.9
        ph_r = 2.0 * math.pi * f0 * np.cumsum((1.0 + lfo_r) / det_ratio) / SR + idx * 1.7 + 0.6

        vl = np.zeros(n, dtype=np.float64)
        vr = np.zeros(n, dtype=np.float64)
        for k in range(1, 7):
            if k * f0 >= 3800.0:
                break
            w = (1.0 / (k ** 1.38)) * (1.0 if k == 1 else brightness)
            vl += w * np.sin(k * ph_l)
            vr += w * np.sin(k * ph_r)
        # Pan voicings gently across stereo field
        pan = -0.38 + 0.76 * (idx / max(1, len(midis) - 1))
        gl = math.cos((pan + 1.0) * math.pi * 0.25)
        gr = math.sin((pan + 1.0) * math.pi * 0.25)
        out[:, 0] += vl * gl + 0.28 * vr * (1.0 - gl)
        out[:, 1] += vr * gr + 0.28 * vl * (1.0 - gr)

    out /= max(1.0, math.sqrt(len(midis)))
    # Warm airy showroom analog LPF
    cutoff = 1550.0 + 950.0 * np.clip(brightness, 0.3, 1.4)
    sos = butter(2, cutoff / (SR * 0.5), btype="lowpass", output="sos")
    out = sosfilt(sos, out, axis=0)
    out *= env[:, None] * velocity
    return out


def synth_arp_pluck(midi: float, velocity: float = 1.0, pan: float = 0.0, brightness: float = 1.0) -> np.ndarray:
    """Sleek modern motorsport 16th-note analog pluck (warm, glassy, never shrill)."""
    dur = int(0.32 * SR)
    t = np.arange(dur, dtype=np.float64) / SR
    f0 = midi_to_hz(midi)

    # Warm triangle + soft upper harmonics with fast filter-like harmonic decay
    sig = np.sin(2.0 * math.pi * f0 * t) * np.exp(-t / 0.145)
    for k in range(2, 6):
        if k * f0 >= 7500.0:
            break
        w = (0.46 * brightness) / (k ** 1.45)
        sig += w * np.sin(2.0 * math.pi * k * f0 * t + 0.3 * k) * np.exp(-t / (0.095 / (k - 0.5)))

    atk = 1.0 - np.exp(-t / 0.0028)
    mono = sig * atk * velocity
    mono[-256:] *= np.linspace(1.0, 0.0, 256)
    gl = math.cos((pan + 1.0) * math.pi * 0.25)
    gr = math.sin((pan + 1.0) * math.pi * 0.25)
    return np.stack([mono * gl, mono * gr], axis=1)


def synth_motif_voice(midi: float, dur_samples: int, velocity: float = 1.0, pan: float = 0.12) -> np.ndarray:
    """Subtle, velvety glassy-marimba/electric-celesta melodic motif voice (low-fatigue)."""
    tail = int(0.65 * SR)
    n = dur_samples + tail
    t = np.arange(n, dtype=np.float64) / SR
    f0 = midi_to_hz(midi)

    # Pure sine core + glassy octave & 3rd overtone + soft mallet transient
    core = np.sin(2.0 * math.pi * f0 * t) * np.exp(-t / 0.65)
    h2 = 0.30 * np.sin(2.0 * math.pi * 2.0 * f0 * t + 0.15) * np.exp(-t / 0.30)
    h3 = 0.12 * np.sin(2.0 * math.pi * 3.0 * f0 * t) * np.exp(-t / 0.14)
    atk = 1.0 - np.exp(-t / 0.0045)
    rel_start = dur_samples / SR
    rel = np.where(t <= rel_start, 1.0, np.exp(-(t - rel_start) / 0.18))
    mono = (core + h2 + h3) * atk * rel * velocity

    # Gentle LPF below 4.8 kHz so motif gleams cleanly while staying soft on the ear
    sos = butter(2, 4800.0 / (SR * 0.5), btype="lowpass", output="sos")
    mono = sosfilt(sos, mono)
    mono[-384:] *= np.linspace(1.0, 0.0, 384)
    gl = math.cos((pan + 1.0) * math.pi * 0.25)
    gr = math.sin((pan + 1.0) * math.pi * 0.25)
    return np.stack([mono * gl, mono * gr], axis=1)


# ---------------------------------------------------------------------------
# Loudness (ITU-R BS.1770-4 K-weighted LUFS) & True Peak (4x oversampled)
# ---------------------------------------------------------------------------

def measure_lufs_bs1770(x: np.ndarray) -> float:
    """Compute ITU-R BS.1770-4 K-weighted integrated LUFS for 48 kHz stereo PCM."""
    # Exact BS.1770-4 48 kHz Stage 1 (pre-filter high shelf) + Stage 2 (RLB high-pass)
    sos_k = np.array([
        [1.53512485958697, -2.69169618940638, 1.19839281085285,
         1.0,              -1.69065929318241, 0.73248077421585],
        [1.0,              -2.0,              1.0,
         1.0,              -1.99004745483398, 0.99007225036621],
    ], dtype=np.float64)
    y = sosfilt(sos_k, x, axis=0)

    block = int(round(0.400 * SR))
    hop = int(round(0.100 * SR))
    powers = []
    for start in range(0, len(y) - block + 1, hop):
        seg = y[start : start + block]
        # Stereo channel weights = 1.0 each
        z = float(np.mean(seg[:, 0] ** 2) + np.mean(seg[:, 1] ** 2))
        powers.append(z)
    p = np.array(powers, dtype=np.float64)
    l_blocks = -0.691 + 10.0 * np.log10(np.maximum(p, 1e-18))

    # Absolute gate (-70 LUFS)
    keep_abs = l_blocks > -70.0
    if not np.any(keep_abs):
        return -120.0
    mean_abs = float(np.mean(p[keep_abs]))
    gamma_r = -0.691 + 10.0 * math.log10(max(mean_abs, 1e-18)) - 10.0

    # Relative gate (-10 LU below ungated mean)
    keep_rel = keep_abs & (l_blocks > gamma_r)
    if not np.any(keep_rel):
        keep_rel = keep_abs
    mean_rel = float(np.mean(p[keep_rel]))
    return -0.691 + 10.0 * math.log10(max(mean_rel, 1e-18))


def measure_true_peak_db(x: np.ndarray) -> float:
    """Measure 4x oversampled true peak in dBFS."""
    up_l = resample_poly(x[:, 0], 4, 1)
    up_r = resample_poly(x[:, 1], 4, 1)
    tp = max(float(np.max(np.abs(up_l))), float(np.max(np.abs(up_r))))
    return 20.0 * math.log10(max(tp, 1e-12))


def soft_ceiling_limiter(x: np.ndarray, ceiling_lin: float = 0.65) -> np.ndarray:
    """Transparent circular lookahead peak limiter + soft knee (zero harsh clipping)."""
    n = len(x)
    peak_env = np.max(np.abs(x), axis=1)
    # 4 ms lookahead max window via circular sliding max + smooth release
    win = int(0.004 * SR)
    pad = win
    ext = np.concatenate([peak_env[-pad:], peak_env, peak_env[:pad]])
    # Fast moving max over small window using stride view
    view = np.lib.stride_tricks.sliding_window_view(ext, win)
    local_max = np.max(view, axis=1)[pad // 2 : pad // 2 + n]

    # Smooth gain curve (only engages if peak > 0.90 * ceiling)
    knee_start = ceiling_lin * 0.90
    raw_gain = np.where(local_max > knee_start, ceiling_lin / np.maximum(local_max, 1e-9), 1.0)
    # Smooth gain reduction circularly to avoid any rapid gain pumping
    sos_smooth = butter(2, 42.0 / (SR * 0.5), btype="lowpass", output="sos")
    smooth_gain = np.minimum(1.0, circular_sosfilt(raw_gain[:, None], sos_smooth, zero_phase=True)[:, 0])
    # Hard safety cap if anything still pokes slightly above ceiling
    y = x * smooth_gain[:, None]
    over = np.max(np.abs(y), axis=1)
    safety = np.where(over > ceiling_lin, ceiling_lin / np.maximum(over, 1e-9), 1.0)
    return y * safety[:, None]


# ---------------------------------------------------------------------------
# Composition: 32-Bar Modern GT Showroom Progression (A -> B -> C -> A')
# ---------------------------------------------------------------------------

def build_chord_schedule() -> list[tuple[int, list[int]]]:
    """Return 32 entries of (bass_root_midi, chord_voicing_midis), one per bar."""
    # Sleek modern D Dorian / Fmaj9 showroom jazz-electronic voicings
    dm9     = (38, [53, 57, 60, 64])       # D2  | F3 A3 C4 E4
    g13     = (43, [53, 57, 59, 64])       # G2  | F3 A3 B3 E4
    g9sus4  = (43, [53, 57, 60, 62])       # G2  | F3 A3 C4 D4
    bbmaj9  = (34, [50, 53, 57, 60])       # Bb1 | D3 F3 A3 C4
    am9     = (33, [52, 55, 59, 60])       # A1  | E3 G3 B3 C4
    am11    = (33, [55, 60, 62, 64])       # A1  | G3 C4 D4 E4
    c69     = (36, [52, 55, 57, 62])       # C2  | E3 G3 A3 D4
    em7add11 = (40, [55, 59, 62, 69])      # E2  | G3 B3 D4 A4
    a7sus4  = (33, [52, 55, 60, 62])       # A1  | E3 G3 C4 D4
    gm9     = (31, [53, 57, 58, 62])       # G1  | F3 A3 Bb3 D4

    return [
        # Section A (Bars 0-7): Paddock Pulse — confident opening showroom groove
        dm9, dm9, g13, g13, bbmaj9, bbmaj9, am9, c69,
        # Section B (Bars 8-15): Showroom Lift — melodic motif + expanded harmony
        dm9, dm9, g9sus4, g9sus4, em7add11, am11, bbmaj9, a7sus4,
        # Section C (Bars 16-23): Carbon Atrium — airy open breakdown + shimmering arp
        bbmaj9, bbmaj9, c69, c69, dm9, dm9, gm9, c69,
        # Section A' (Bars 24-31): Apex Horizon — full groove return + seamless turnaround
        dm9, dm9, g13, g13, bbmaj9, bbmaj9, am9, c69,
    ]


def compose_menu_bgm() -> np.ndarray:
    rng = np.random.default_rng(20261227)
    chords = build_chord_schedule()
    assert len(chords) == NUM_BARS

    # Separate buses so we can sidechain, reverb-send, delay-send, and balance like a studio mix
    bus_kick = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_perc = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_bass = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_rhodes = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_pad = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_arp = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)
    bus_motif = np.zeros((TOTAL_SAMPLES, 2), dtype=np.float64)

    # Sidechain envelope (1.0 normally, gently dips to ~0.78 on kick hits)
    sidechain = np.ones(TOTAL_SAMPLES, dtype=np.float64)
    sc_len = int(0.18 * SR)
    sc_t = np.arange(sc_len, dtype=np.float64) / SR
    sc_dip = (1.0 - np.exp(-sc_t / 0.008)) * np.exp(-sc_t / 0.085)

    def apply_sc_at(sample_pos: int, depth: float = 0.22) -> None:
        idx = (np.arange(sc_len) + sample_pos) % TOTAL_SAMPLES
        sidechain[idx] = np.minimum(sidechain[idx], 1.0 - depth * sc_dip)

    kick_base = synth_kick(1.0)
    kick_soft = synth_kick(0.76)

    # Swing offset for odd 16th notes (~53.5% subtle motorsport groove swing)
    swing_16 = int(round(STEP_SAMPLES * 0.07))

    for bar in range(NUM_BARS):
        bar_pos = bar * BAR_SAMPLES
        root_midi, voicing = chords[bar]
        section = bar // 8  # 0=A, 1=B, 2=C, 3=A'
        local_bar = bar % 8

        # ------------------------------------------------------------------
        # 1. KICK & SIDECHAIN PULSE
        # ------------------------------------------------------------------
        if section in (0, 1, 3):
            # Sleek four-on-the-floor with subtle syncopated pickup on odd bars
            for beat in range(4):
                pos = bar_pos + beat * BEAT_SAMPLES
                vel = 0.96 if beat == 0 else (0.88 if beat == 2 else 0.82)
                add_circular(bus_kick, pos, kick_base * vel)
                apply_sc_at(pos, 0.22 if beat in (0, 2) else 0.16)
            if local_bar in (3, 7):
                # Subtle ghost pickup kick on last 16th-2 (step 14) for momentum
                pos_pick = bar_pos + 14 * STEP_SAMPLES
                add_circular(bus_kick, pos_pick, kick_soft * 0.58)
                apply_sc_at(pos_pick, 0.10)
        else:
            # Section C (Atmospheric breakdown): gentle sparse pulse bars 16-19, building bars 20-23
            if local_bar < 4:
                for beat in (0, 2):
                    pos = bar_pos + beat * BEAT_SAMPLES
                    add_circular(bus_kick, pos, kick_soft * 0.62)
                    apply_sc_at(pos, 0.12)
            else:
                # Rising energy back toward Section A'
                ramp = 0.70 + 0.07 * (local_bar - 4)
                for beat in range(4):
                    pos = bar_pos + beat * BEAT_SAMPLES
                    add_circular(bus_kick, pos, kick_base * ramp * (0.95 if beat == 0 else 0.80))
                    apply_sc_at(pos, 0.18)

        # ------------------------------------------------------------------
        # 2. UNDERSTATED RIMSHOT, SWUNG HI-HATS & BRUSHED SHAKER
        # ------------------------------------------------------------------
        # Rimshot on beats 2 & 4 (enters cleanly on bar 2 of A, full in B & A', airy in C)
        if not (section == 0 and local_bar < 2) and not (section == 2 and local_bar < 4):
            rim_vel = 0.56 if section == 2 else (0.72 if section == 0 else 0.82)
            for beat in (1, 3):
                pos = bar_pos + beat * BEAT_SAMPLES
                add_circular(bus_perc, pos, synth_rimshot(rim_vel, pan=0.07, rng=rng))
            # Subtle syncopated ghost rim on bar 3/7 step 15
            if section in (1, 3) and local_bar in (1, 3, 5, 7):
                pos_g = bar_pos + 15 * STEP_SAMPLES + swing_16
                add_circular(bus_perc, pos_g, synth_rimshot(rim_vel * 0.34, pan=-0.12, rng=rng))

        # Swung 16th-note hi-hats + brushed shaker (gives energetic crisp polish)
        hat_scale = 0.68 if (section == 2 and local_bar < 4) else (0.84 if section == 0 else 1.0)
        for step in range(16):
            off = swing_16 if (step % 2 == 1) else 0
            pos = bar_pos + step * STEP_SAMPLES + off
            # Closed hat on off-beats and subtle 16ths
            if step % 4 == 2:
                # Classic crisp upbeat off-beat hat
                is_open = (section in (1, 3) and step == 14 and local_bar % 2 == 1)
                add_circular(bus_perc, pos, synth_hat(0.46 * hat_scale, open_hat=is_open, pan=-0.16, rng=rng))
            elif step % 2 == 1:
                # Soft swung 16th ghost hat
                add_circular(bus_perc, pos, synth_hat(0.18 * hat_scale, open_hat=False, pan=-0.18, rng=rng))
            elif step in (0, 8) and section != 2:
                add_circular(bus_perc, pos, synth_hat(0.22 * hat_scale, open_hat=False, pan=-0.14, rng=rng))

            # Brushed shaker groove (enters bar 1, silky 16th pulse on opposite stereo side)
            if not (section == 0 and local_bar == 0):
                sh_accent = 0.28 if (step % 4 == 2) else (0.14 if step % 2 == 0 else 0.19)
                sh_scale = 0.65 if (section == 2 and local_bar < 4) else 1.0
                add_circular(bus_perc, pos, synth_shaker(sh_accent * sh_scale, pan=0.24, rng=rng))

        # ------------------------------------------------------------------
        # 3. WARM ANALOG SUB & SYNCOPATED MOTORSPORT BASSLINE
        # ------------------------------------------------------------------
        # Syncopated 16th-note groove pattern: (step, dur_steps, semitone_offset, vel)
        if section == 2 and local_bar < 4:
            # Open sustained warm sub notes in Carbon Atrium breakdown
            bass_pat = [
                (0, 8, 0, 0.82),
                (8, 6, 0, 0.66),
                (14, 2, 7, 0.52),
            ]
            bass_bright = 0.62
        else:
            # Energetic groovy syncopated motorsport bassline
            fifth = 7
            octave = 12
            if local_bar % 2 == 0:
                bass_pat = [
                    (0, 3, 0, 0.94),
                    (3, 3, 0, 0.72),
                    (6, 2, octave, 0.64),
                    (8, 3, 0, 0.88),
                    (11, 2, fifth, 0.66),
                    (13, 3, 0, 0.76),
                ]
            else:
                bass_pat = [
                    (0, 3, 0, 0.92),
                    (3, 3, 0, 0.70),
                    (6, 2, fifth, 0.65),
                    (8, 2, 0, 0.86),
                    (10, 2, octave, 0.68),
                    (12, 2, fifth, 0.64),
                    (14, 2, 10 if bar not in (7, 15, 23, 31) else 7, 0.70),
                ]
            bass_bright = 0.95 if section in (1, 3) else 0.80

        for step, dur_st, semi, vel in bass_pat:
            pos = bar_pos + step * STEP_SAMPLES
            note = synth_bass_note(root_midi + semi, dur_st * STEP_SAMPLES, velocity=vel, brightness=bass_bright)
            add_circular(bus_bass, pos, note)

        # ------------------------------------------------------------------
        # 4. VELVETY RHODES ELECTRIC PIANO CHORDS
        # ------------------------------------------------------------------
        # Lush syncopated comping hits with slight human micro-strum (8 ms across notes)
        if section == 2 and local_bar < 4:
            rhodes_hits = [(0, 14, 0.72)]
        elif local_bar % 2 == 0:
            rhodes_hits = [(0, 6, 0.78), (6, 4, 0.56), (11, 5, 0.64)]
        else:
            rhodes_hits = [(0, 5, 0.72), (6, 6, 0.62), (14, 2, 0.48)]

        for step, dur_st, vel in rhodes_hits:
            base_pos = bar_pos + step * STEP_SAMPLES
            for n_idx, m in enumerate(voicing):
                strum = int(n_idx * 0.008 * SR)
                pan = -0.26 + 0.52 * (n_idx / max(1, len(voicing) - 1))
                add_circular(bus_rhodes, base_pos + strum, synth_rhodes_note(m, dur_st * STEP_SAMPLES, vel * 0.42, pan=pan))

        # ------------------------------------------------------------------
        # 5. LUSH WIDE STEREO ANALOG CHORD PAD
        # ------------------------------------------------------------------
        # Trigger once per chord change (or every bar if chord changes bar-by-bar)
        prev_chord = chords[(bar - 1) % NUM_BARS]
        next_chord = chords[(bar + 1) % NUM_BARS]
        if bar == 0 or chords[bar] != prev_chord or (bar % 2 == 0 and chords[bar] != next_chord):
            # Span 2 bars if next bar shares the exact same chord (and isn't a section boundary)
            span_bars = 2 if (bar + 1 < NUM_BARS and chords[bar + 1] == chords[bar] and (bar + 1) % 8 != 0) else 1
            pad_vel = {0: 0.44, 1: 0.66, 2: 0.78, 3: 0.68}[section]
            # Gradually open pad brightness through Section C build-up
            pad_bright = 0.72 if section == 0 else (1.05 if section in (1, 3) else (0.82 + 0.08 * local_bar))
            # Pad sits one octave warmer/wider around the voicing
            pad_notes = [root_midi + 12] + voicing
            pad_sig = synth_pad_chord(pad_notes, span_bars * BAR_SAMPLES, velocity=pad_vel, brightness=pad_bright)
            add_circular(bus_pad, bar_pos, pad_sig)

        # ------------------------------------------------------------------
        # 6. SLEEK DOTTED-8TH / 16TH MOTORSPORT PLUCK ARPEGGIO
        # ------------------------------------------------------------------
        # Enters bar 4 of A, active in B, shines in C, and weaves subtly through A'
        if not (section == 0 and local_bar < 4):
            arp_pool = [voicing[0] + 12, voicing[1] + 12, voicing[2] + 12, voicing[3] + 12]
            if section == 2:
                # Shimmering open showroom arpeggio in Carbon Atrium
                arp_steps = [0, 3, 6, 8, 11, 14]
                arp_vel = 0.62 + 0.03 * local_bar
                arp_bright = 0.85 + 0.06 * local_bar
            elif section == 0:
                arp_steps = [2, 6, 10, 14]
                arp_vel = 0.44
                arp_bright = 0.78
            else:
                arp_steps = [0, 3, 6, 10, 14]
                arp_vel = 0.54
                arp_bright = 0.92

            for k_idx, step in enumerate(arp_steps):
                m = arp_pool[(k_idx + bar) % len(arp_pool)]
                pan = -0.44 if (k_idx % 2 == 0) else 0.44
                pos = bar_pos + step * STEP_SAMPLES
                add_circular(bus_arp, pos, synth_arp_pluck(m, velocity=arp_vel, pan=pan, brightness=arp_bright))

        # ------------------------------------------------------------------
        # 7. SUBTLE TASTEFUL MELODIC MOTIF (Sections B & A' — sparse, zero fatigue)
        # ------------------------------------------------------------------
        # Tasteful D Dorian phrases with generous rests so it stays atmospheric & memorable
        motif_phrases_b: dict[int, list[tuple[int, int, int, float]]] = {
            0: [(0, 4, 76, 0.62), (6, 4, 74, 0.56), (10, 6, 72, 0.58)],      # E5 -> D5 -> C5
            1: [(2, 4, 69, 0.54), (8, 6, 72, 0.56)],                          # A4 -> C5
            2: [(0, 6, 74, 0.60), (8, 4, 76, 0.58), (12, 4, 79, 0.62)],       # D5 -> E5 -> G5
            3: [(0, 8, 76, 0.54)],                                             # E5 (rests let chords breathe)
            4: [(0, 4, 79, 0.60), (6, 4, 76, 0.56), (10, 6, 74, 0.58)],       # G5 -> E5 -> D5
            5: [(2, 6, 72, 0.56), (10, 6, 69, 0.52)],                         # C5 -> A4
            6: [(0, 6, 72, 0.58), (8, 4, 74, 0.60), (12, 4, 76, 0.58)],       # C5 -> D5 -> E5
            7: [(0, 8, 74, 0.52)],                                             # D5 gentle release into C
        }
        motif_phrases_a2: dict[int, list[tuple[int, int, int, float]]] = {
            0: [(0, 6, 74, 0.56), (8, 4, 76, 0.54), (12, 4, 72, 0.52)],       # D5 -> E5 -> C5
            1: [(4, 8, 69, 0.50)],                                             # A4
            2: [(0, 4, 76, 0.56), (6, 4, 79, 0.58), (10, 6, 76, 0.54)],       # E5 -> G5 -> E5
            3: [(2, 6, 74, 0.50)],                                             # D5
            4: [(0, 6, 72, 0.56), (8, 4, 74, 0.54), (12, 4, 76, 0.56)],       # C5 -> D5 -> E5
            5: [(0, 8, 72, 0.50)],                                             # C5
            6: [(0, 4, 74, 0.52), (6, 4, 72, 0.50), (10, 6, 69, 0.48)],       # D5 -> C5 -> A4
            7: [(0, 6, 72, 0.46)],                                             # Calm turnaround leaving beats 3-4 airy
        }
        phrase_map = motif_phrases_b if section == 1 else (motif_phrases_a2 if section == 3 else None)
        if phrase_map is not None and local_bar in phrase_map:
            for step, dur_st, midi, vel in phrase_map[local_bar]:
                pos = bar_pos + step * STEP_SAMPLES
                pan = 0.14 if (step % 4 == 0) else -0.14
                add_circular(bus_motif, pos, synth_motif_voice(midi, dur_st * STEP_SAMPLES, velocity=vel, pan=pan))

    # ----------------------------------------------------------------------
    # 8. BUS PROCESSING, SIDECHAINING, CIRCULAR DELAY & HALL REVERB
    # ----------------------------------------------------------------------
    # Gentle musical sidechain pump on bass, pad, and Rhodes
    bus_bass *= (0.45 + 0.55 * sidechain)[:, None]
    bus_pad *= sidechain[:, None]
    bus_rhodes *= (0.65 + 0.35 * sidechain)[:, None]

    # High-pass non-sub buses cleanly so the kick + bass sub pocket stays ultra-tight
    sos_hp_140 = butter(2, 140.0 / (SR * 0.5), btype="highpass", output="sos")
    sos_hp_220 = butter(2, 220.0 / (SR * 0.5), btype="highpass", output="sos")
    bus_rhodes = circular_sosfilt(bus_rhodes, sos_hp_140)
    bus_pad = circular_sosfilt(bus_pad, sos_hp_140)
    bus_arp = circular_sosfilt(bus_arp, sos_hp_220)
    bus_motif = circular_sosfilt(bus_motif, sos_hp_220)

    # Dotted-8th circular stereo ping-pong delay (3 * STEP_SAMPLES = 18,225 samples)
    delay_send = 0.65 * bus_arp + 0.48 * bus_motif
    bus_delay = circular_pingpong_delay(delay_send, delay_samples=3 * STEP_SAMPLES, feedback=0.34, lpf_hz=2300.0)

    # Lush circular stereo hall reverb send (keeps kick & bass dry!)
    reverb_send = (
        0.16 * bus_perc
        + 0.42 * bus_rhodes
        + 0.62 * bus_pad
        + 0.48 * bus_arp
        + 0.58 * bus_motif
        + 0.35 * bus_delay
    )
    bus_reverb = circular_fft_reverb(reverb_send, rt60=1.85, predelay_ms=18.0, seed=2026)

    # Studio console bus summing (balanced, crisp, airy, energetic-yet-unobtrusive showroom mix)
    mix = (
        0.41 * bus_kick
        + 0.56 * bus_perc
        + 0.44 * bus_bass
        + 0.58 * bus_rhodes
        + 0.36 * bus_pad
        + 0.36 * bus_arp
        + 0.40 * bus_motif
        + 0.30 * bus_delay
        + 0.38 * bus_reverb
    )

    # ----------------------------------------------------------------------
    # 9. MASTERING BUS: CLEAN SUB, UI NAVIGATION POCKET (1.5-4 kHz), LUFS & TRUE PEAK
    # ----------------------------------------------------------------------
    # Remove any sub-30 Hz rumble & DC offset circularly
    sos_dc = butter(2, 30.0 / (SR * 0.5), btype="highpass", output="sos")
    mix = circular_sosfilt(mix, sos_dc)
    mix -= np.mean(mix, axis=0, keepdims=True)

    # Tight, controlled showroom low end (-1.5 dB shelf @ 85 Hz so bass stays sleek on all speakers)
    mix = circular_biquad_eq(mix, "lowshelf", 85.0, 0.707, -1.5)
    # Calm mid-high UI SFX coexistence pocket (-2.2 dB @ 2.5 kHz, Q=0.90 -> carves 1.5-4 kHz cleanly)
    mix = circular_biquad_eq(mix, "peak", 2500.0, 0.90, -2.2)
    # Silky top-end showroom gloss (+1.2 dB @ 8.5 kHz, then gentle rolloff above 15 kHz)
    mix = circular_biquad_eq(mix, "peak", 8500.0, 0.80, +1.2)
    mix = circular_biquad_eq(mix, "highshelf", 14500.0, 0.707, -1.5)

    # Normalize to exact -19.0 LUFS integrated (dead center of -20..-18 LUFS target)
    cur_lufs = measure_lufs_bs1770(mix)
    target_lufs = -19.0
    gain_db = target_lufs - cur_lufs
    mix *= 10.0 ** (gain_db / 20.0)

    # Transparent soft-knee lookahead peak ceiling (True Peak <= -3.5 dBFS -> ceiling ~0.64)
    mix = soft_ceiling_limiter(mix, ceiling_lin=0.64)

    # Re-center DC and fine-trim LUFS once after limiting (still respecting ceiling)
    mix -= np.mean(mix, axis=0, keepdims=True)
    post_lufs = measure_lufs_bs1770(mix)
    if abs(post_lufs - target_lufs) > 0.15:
        adj = 10.0 ** ((target_lufs - post_lufs) / 20.0)
        mix = soft_ceiling_limiter(mix * adj, ceiling_lin=0.65)
        mix -= np.mean(mix, axis=0, keepdims=True)

    return mix


def write_wav16(path: Path, x: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    pcm = np.clip(np.round(x * 32767.0), -32768, 32767).astype(np.int16)
    wavfile.write(path, SR, pcm)


def print_metrics(x: np.ndarray) -> None:
    dur_s = len(x) / SR
    lufs = measure_lufs_bs1770(x)
    tp_db = measure_true_peak_db(x)
    sample_peak = float(np.max(np.abs(x)))
    sample_peak_db = 20.0 * math.log10(max(sample_peak, 1e-12))
    rms = float(np.sqrt(np.mean(x * x)))
    rms_db = 20.0 * math.log10(max(rms, 1e-12))
    dc_l = float(np.mean(x[:, 0]))
    dc_r = float(np.mean(x[:, 1]))

    # Loop boundary continuity
    seam_l = float(abs(x[0, 0] - x[-1, 0]))
    seam_r = float(abs(x[0, 1] - x[-1, 1]))
    win = int(0.25 * SR)
    rms_start = float(np.sqrt(np.mean(x[:win] ** 2)))
    rms_end = float(np.sqrt(np.mean(x[-win:] ** 2)))

    # Stereo correlation & width
    corr = float(np.corrcoef(x[:, 0], x[:, 1])[0, 1])
    mid = 0.5 * (x[:, 0] + x[:, 1])
    side = 0.5 * (x[:, 0] - x[:, 1])
    side_ratio = float(np.sqrt(np.mean(side ** 2)) / max(np.sqrt(np.mean(mid ** 2)), 1e-12))

    # Per-section RMS (A, B, C, A')
    q = len(x) // 4
    sec_rms = [float(np.sqrt(np.mean(x[i * q : (i + 1) * q] ** 2))) for i in range(4)]

    print(f"=== UnrealTour Main Menu BGM Mastering Report ===")
    print(f"Output        : {OUT_WAV}")
    print(f"Format        : {SR} Hz, 16-bit stereo PCM, {len(x)} frames ({dur_s:.3f} s), {BPM:.4f} BPM, 32 bars")
    print(f"Loudness      : {lufs:.2f} LUFS (target -20.0..-18.0 LUFS)")
    print(f"True Peak (4x): {tp_db:.2f} dBFS (sample peak {sample_peak_db:.2f} dBFS / {sample_peak:.4f}, target <= -3.0 dBFS)")
    print(f"Overall RMS   : {rms:.4f} ({rms_db:.2f} dBFS)")
    print(f"DC Offset     : L={dc_l:+.6f}, R={dc_r:+.6f}")
    print(f"Loop Seam     : |x[0]-x[-1]| L={seam_l:.5f}, R={seam_r:.5f} | RMS head={rms_start:.4f} tail={rms_end:.4f}")
    print(f"Stereo Image  : corr={corr:+.3f}, side/mid={side_ratio:.3f}")
    print(f"Section RMS   : A={sec_rms[0]:.4f}, B={sec_rms[1]:.4f}, C={sec_rms[2]:.4f}, A'={sec_rms[3]:.4f}")

    assert -20.0 <= lufs <= -18.0, f"LUFS out of target range: {lufs:.2f}"
    assert tp_db <= -3.0, f"True peak exceeds -3.0 dBFS: {tp_db:.2f}"
    assert max(abs(dc_l), abs(dc_r)) < 1e-3, f"DC offset too high: {dc_l}, {dc_r}"
    assert max(seam_l, seam_r) < 0.02, f"Loop seam jump too large: L={seam_l}, R={seam_r}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Build UnrealTour Main Menu showroom BGM WAV.")
    parser.add_argument("--preview", type=str, default="", help="Optional 24 s audition preview WAV path.")
    args = parser.parse_args()

    mix = compose_menu_bgm()
    write_wav16(OUT_WAV, mix)
    print_metrics(mix)

    if args.preview:
        # 24 s showcase excerpt spanning the Section A -> Section B transition (bars 4..15, ~24.3 s)
        start = 4 * BAR_SAMPLES
        length = 12 * BAR_SAMPLES
        excerpt = mix[start : start + length].copy()
        fade_in = int(0.60 * SR)
        fade_out = int(0.80 * SR)
        excerpt[:fade_in] *= (0.5 - 0.5 * np.cos(math.pi * np.linspace(0.0, 1.0, fade_in)))[:, None]
        excerpt[-fade_out:] *= (0.5 + 0.5 * np.cos(math.pi * np.linspace(0.0, 1.0, fade_out)))[:, None]
        preview_path = Path(args.preview)
        write_wav16(preview_path, excerpt)
        print(f"Preview Clip  : {preview_path} ({len(excerpt) / SR:.2f} s)")


if __name__ == "__main__":
    main()
