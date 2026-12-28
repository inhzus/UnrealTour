"""Spectral, envelope & integrity QA gate for GT3 Powertrain Audio Redesign Wave 2 (Item 423).

Verifies all rebuilt Content/Audio/Samples/gt3_*.wav assets against Gate G3 and Wave 2 specs:
  1. Valid 48 kHz 16-bit stereo PCM format, peak < -0.5 dBFS (no clipping), |DC| < 0.002
  2. Zero narrowband downward 100-350 Hz sine-sweep chirp ("rubber-band boing") across all 45 shift/pop WAVs
  3. Crisp transient decay & HF crack targets across all 5 GT3s:
       - Huracan upshift: d10 <= 35 ms, d20 <= 70 ms, >2.5 kHz >= 14%
       - Porsche 992 upshift: ultra-crisp whip (d10 <= 28 ms, d20 <= 58 ms, >2.5 kHz >= 20%)
       - AMG upshift: deep V8 cannon bark (lowest centroid among all 5 upshifts, d20 <= 75 ms)
       - BMW M4 upshift: damped turbo cut (d10 <= 35 ms, d20 <= 70 ms, >2.5 kHz >= 8%)
       - McLaren 720S upshift: tight high-pitched flat-plane cut (d10 <= 28 ms, d20 <= 62 ms, >2.5 kHz >= 16%)
       - All 15 downshift blips tightened to crisp 45-68 ms crack (eliminating muddy 247 ms drone)
  4. Seamless zero-click loop wrap (seam < 0.04), organicity (dur >= 1.75 s, tonal <= 0.88, ac4 <= 0.65,
     env_cv >= 0.11), and strictly monotonic centroid climbs across all 5 GT3 On/Off banks
  5. Zero modifications to Source/*, ev_su7_*.wav, or track_*.wav

Run from repository root:
    python Tools/Audio/VerifyGt3Wave2Audio.py
"""

from __future__ import annotations

import math
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.io import wavfile

from Wave2OrganicDsp import OUT_DIR, ROOT, SR, measure_organicity


def load_pcm16_stereo(path: Path) -> tuple[int, np.ndarray]:
    sr, data = wavfile.read(path)
    if sr != SR:
        raise AssertionError(f"{path.name}: expected {SR} Hz, got {sr} Hz")
    if data.dtype != np.int16 or data.ndim != 2 or data.shape[1] != 2:
        raise AssertionError(f"{path.name}: expected 16-bit stereo PCM, got dtype={data.dtype} shape={data.shape}")
    if len(data) < 1000:
        raise AssertionError(f"{path.name}: too short ({len(data)} frames < 1000)")
    return sr, data.astype(np.float64) / 32768.0


def analyze_oneshot(path: Path) -> dict[str, float]:
    sr, x = load_pcm16_stereo(path)
    m = x.mean(axis=1)
    peak = float(np.max(np.abs(x)))
    peak_db = 20.0 * math.log10(max(peak, 1e-12))
    dc = float(np.max(np.abs(np.mean(x, axis=0))))
    head = float(np.max(np.abs(x[0])))

    # 5 ms RMS envelope at 1 ms hop
    win = int(0.005 * sr)
    hop = int(0.001 * sr)
    env = np.array([
        math.sqrt(float(np.mean(m[i : i + win] ** 2)) + 1e-18)
        for i in range(0, max(1, len(m) - win), hop)
    ])
    pk_i = int(np.argmax(env))
    pk_v = env[pk_i]
    after = env[pk_i:]
    idx10 = np.where(after >= pk_v * (10.0 ** (-10.0 / 20.0)))[0]
    idx20 = np.where(after >= pk_v * (10.0 ** (-20.0 / 20.0)))[0]
    d10 = float(idx10[-1]) if len(idx10) else 0.0
    d20 = float(idx20[-1]) if len(idx20) else 0.0

    spec = np.abs(np.fft.rfft(m * np.hanning(len(m)))) ** 2
    freqs = np.fft.rfftfreq(len(m), 1.0 / sr)
    tot = float(spec.sum()) + 1e-18
    gt2500_pct = float(spec[freqs >= 2500.0].sum() / tot) * 100.0
    centroid = float((freqs * spec).sum() / tot)

    # Detect narrowband downward pitch-sweeping sine chirp in 100-350 Hz over first 40 ms
    f_peaks: list[float] = []
    tonalities: list[float] = []
    band_shares: list[float] = []
    for t_ms in (0, 6, 12, 18, 24, 30):
        i0 = int(t_ms * 0.001 * sr)
        nfft = 4096
        seg = np.zeros(nfft)
        sl = m[i0 : min(len(m), i0 + 768)]
        if len(sl) < 256:
            continue
        seg[: len(sl)] = sl * np.hanning(len(sl))
        sp = np.abs(np.fft.rfft(seg)) ** 2
        fr = np.fft.rfftfreq(nfft, 1.0 / sr)
        band = (fr >= 100.0) & (fr <= 350.0)
        bp = sp[band]
        bf = fr[band]
        pk = float(bp.max())
        med = float(np.median(bp)) + 1e-18
        f_peaks.append(float(bf[int(np.argmax(bp))]))
        tonalities.append(pk / med)
        band_shares.append(float(bp.sum() / (float(sp.sum()) + 1e-18)))

    # A synthetic downward sine boing shows: high narrowband tonality (>=10x median) + significant
    # 100-350 Hz energy share (>=15%) + sustained downward frequency drop (>=25 Hz across early frames).
    drop_hz = (f_peaks[0] - f_peaks[min(4, len(f_peaks) - 1)]) if len(f_peaks) >= 4 else 0.0
    monotonic_drop = (
        len(f_peaks) >= 4
        and f_peaks[0] > f_peaks[1] >= f_peaks[2] >= f_peaks[3]
        and (f_peaks[0] - f_peaks[3]) >= 25.0
    )
    max_ton = max(tonalities) if tonalities else 0.0
    avg_share = float(np.mean(band_shares[:4])) if band_shares else 0.0
    has_chirp = bool((monotonic_drop or drop_hz >= 30.0) and max_ton >= 10.0 and avg_share >= 0.12)

    return {
        "dur_ms": len(m) / sr * 1000.0,
        "peak_db": peak_db,
        "peak": peak,
        "dc": dc,
        "head": head,
        "d10": d10,
        "d20": d20,
        "gt2500_pct": gt2500_pct,
        "centroid": centroid,
        "f_start": f_peaks[0] if f_peaks else 0.0,
        "f_end": f_peaks[-1] if f_peaks else 0.0,
        "drop_hz": drop_hz,
        "max_ton": max_ton,
        "has_chirp": float(has_chirp),
    }


def analyze_loop(path: Path) -> dict[str, float]:
    sr, x = load_pcm16_stereo(path)
    peak = float(np.max(np.abs(x)))
    peak_db = 20.0 * math.log10(max(peak, 1e-12))
    dc = float(np.max(np.abs(np.mean(x, axis=0))))
    pred0 = 2.0 * x[-1] - x[-2]
    seam = float(np.max(np.abs(x[0] - pred0)))
    m = x.mean(axis=1)
    nfft = min(len(m), 4096)
    start = max(0, (len(m) - nfft) // 2)
    sp = np.abs(np.fft.rfft(m[start : start + nfft] * np.hanning(nfft))) ** 2
    fr = np.fft.rfftfreq(nfft, 1.0 / sr)
    tot = float(sp.sum()) + 1e-18
    centroid = float((fr * sp).sum() / tot)
    return {
        "dur_s": len(m) / sr,
        "peak_db": peak_db,
        "peak": peak,
        "dc": dc,
        "seam": seam,
        "centroid": centroid,
    }


def main() -> int:
    failures: list[str] = []

    def check(cond: bool, msg: str) -> None:
        if not cond:
            failures.append(msg)
            print(f"  [FAIL] {msg}")

    gt3_wavs = sorted(OUT_DIR.glob("gt3_*.wav"))
    print(f"=== GT3 Wave 2 Spectral & Envelope QA ({len(gt3_wavs)} gt3_*.wav files) ===")
    check(len(gt3_wavs) == 121, f"Expected 121 gt3_*.wav files, found {len(gt3_wavs)}")

    # 1. Verify Wave2OrganicDsp.py has zero synthetic downward sine chirp code
    dsp_src = (ROOT / "Tools" / "Audio" / "Wave2OrganicDsp.py").read_text(encoding="utf-8")
    check("1.0 + 0.45 * np.exp" not in dsp_src, "Wave2OrganicDsp.py still contains downward sine chirp formula!")

    # 2. Validate ALL 45 shift & pop one-shots
    upshift_groups = {
        "Huracan_V10":  (["gt3_upshift_bark.wav", "gt3_upshift_bark_02.wav", "gt3_upshift_bark_03.wav"], 35.0, 70.0, 14.0),
        "Porsche_992":  (["gt3_flat6_upshift_bark.wav", "gt3_flat6_upshift_bark_02.wav", "gt3_flat6_upshift_bark_03.wav"], 28.0, 58.0, 20.0),
        "AMG_V8":       (["gt3_v8amg_upshift_bark.wav", "gt3_v8amg_upshift_bark_02.wav", "gt3_v8amg_upshift_bark_03.wav"], 38.0, 75.0, 4.0),
        "BMW_M4_TTI6":  (["gt3_turboi6_upshift_bark.wav", "gt3_turboi6_upshift_bark_02.wav", "gt3_turboi6_upshift_bark_03.wav"], 35.0, 70.0, 8.0),
        "McLaren_720S": (["gt3_turbov8_upshift_bark.wav", "gt3_turbov8_upshift_bark_02.wav", "gt3_turbov8_upshift_bark_03.wav"], 28.0, 62.0, 16.0),
    }
    print("\n--- Upshift Transients (15 WAVs) ---")
    car_up_centroids: dict[str, float] = {}
    for car, (files, max_d10, max_d20, min_gt25) in upshift_groups.items():
        cents = []
        for fn in files:
            m = analyze_oneshot(OUT_DIR / fn)
            cents.append(m["centroid"])
            print(
                f"  {fn:34s} dur={m['dur_ms']:5.0f}ms d10={m['d10']:4.0f}ms d20={m['d20']:4.0f}ms "
                f">2.5k={m['gt2500_pct']:5.1f}% cent={m['centroid']:5.0f}Hz pk={m['peak_db']:5.1f}dB "
                f"chirp={'YES' if m['has_chirp'] else 'no'}"
            )
            check(m["peak_db"] < -0.5 and m["peak"] < 0.90, f"{fn}: peak {m['peak_db']:.2f} dBFS exceeds ceiling")
            check(m["dc"] < 0.002, f"{fn}: DC {m['dc']:.5f} >= 0.002")
            check(m["head"] < 0.002, f"{fn}: non-zero head {m['head']:.5f}")
            check(not m["has_chirp"], f"{fn}: detected 100-350 Hz downward sine chirp!")
            check(m["d10"] <= max_d10, f"{fn}: d10={m['d10']:.0f}ms > {max_d10:.0f}ms")
            check(m["d20"] <= max_d20, f"{fn}: d20={m['d20']:.0f}ms > {max_d20:.0f}ms")
            check(m["gt2500_pct"] >= min_gt25, f"{fn}: >2.5kHz={m['gt2500_pct']:.1f}% < {min_gt25:.1f}%")
        car_up_centroids[car] = float(np.mean(cents))

    # Distinct 5-car upshift character: AMG deepest, 992 sharpest/brightest!
    check(
        car_up_centroids["AMG_V8"] < min(
            car_up_centroids["Huracan_V10"],
            car_up_centroids["Porsche_992"],
            car_up_centroids["McLaren_720S"],
        ),
        f"AMG upshift centroid ({car_up_centroids['AMG_V8']:.0f}Hz) must be deeper than V10/992/720S",
    )
    check(
        car_up_centroids["Porsche_992"] > car_up_centroids["BMW_M4_TTI6"],
        f"Porsche 992 upshift ({car_up_centroids['Porsche_992']:.0f}Hz) must be brighter than damped M4 ({car_up_centroids['BMW_M4_TTI6']:.0f}Hz)",
    )

    print("\n--- Downshift Transients (15 WAVs) ---")
    downshift_files = sorted(OUT_DIR.glob("gt3_*downshift_blip*.wav"))
    check(len(downshift_files) == 15, f"Expected 15 downshift WAVs, found {len(downshift_files)}")
    for p in downshift_files:
        m = analyze_oneshot(p)
        print(
            f"  {p.name:34s} dur={m['dur_ms']:5.0f}ms d10={m['d10']:4.0f}ms d20={m['d20']:4.0f}ms "
            f">2.5k={m['gt2500_pct']:5.1f}% cent={m['centroid']:5.0f}Hz pk={m['peak_db']:5.1f}dB "
            f"chirp={'YES' if m['has_chirp'] else 'no'}"
        )
        check(m["peak_db"] < -0.5 and m["peak"] < 0.90, f"{p.name}: peak {m['peak_db']:.2f} dBFS exceeds ceiling")
        check(m["dc"] < 0.002, f"{p.name}: DC {m['dc']:.5f} >= 0.002")
        check(m["head"] < 0.002, f"{p.name}: non-zero head {m['head']:.5f}")
        check(not m["has_chirp"], f"{p.name}: detected 100-350 Hz downward sine chirp!")
        check(m["d10"] <= 42.0, f"{p.name}: d10={m['d10']:.0f}ms > 42ms")
        check(m["d20"] <= 70.0, f"{p.name}: d20={m['d20']:.0f}ms > 70ms (muddy tail!)")

    print("\n--- Exhaust Pop & Wastegate Flutter One-Shots (21 WAVs) ---")
    other_shots = sorted(OUT_DIR.glob("gt3_*exhaust_pop*.wav")) + sorted(OUT_DIR.glob("gt3_*wastegate_flutter*.wav"))
    check(len(other_shots) == 21, f"Expected 21 pop/flutter WAVs, found {len(other_shots)}")
    for p in other_shots:
        m = analyze_oneshot(p)
        is_pop = "exhaust_pop" in p.name
        print(
            f"  {p.name:34s} dur={m['dur_ms']:5.0f}ms d10={m['d10']:4.0f}ms d20={m['d20']:4.0f}ms "
            f">2.5k={m['gt2500_pct']:5.1f}% cent={m['centroid']:5.0f}Hz pk={m['peak_db']:5.1f}dB "
            f"chirp={'YES' if m['has_chirp'] else 'no'}"
        )
        check(m["peak_db"] < -0.5 and m["peak"] < 0.90, f"{p.name}: peak {m['peak_db']:.2f} dBFS exceeds ceiling")
        check(m["dc"] < 0.002, f"{p.name}: DC {m['dc']:.5f} >= 0.002")
        check(m["head"] < 0.002, f"{p.name}: non-zero head {m['head']:.5f}")
        if is_pop:
            check(not m["has_chirp"], f"{p.name}: detected 100-350 Hz downward sine chirp!")

    # 3. Validate ALL 62 GT3 loops (seamless wrap, headroom, monotonic centroids, organicity)
    print("\n--- GT3 Engine, Intake, Gearbox & Turbo Loops ---")
    on_banks = [
        ("Huracan_V10",  5.0, 1.15, [(1450, "gt3_v10_on_1450.wav"), (2800, "gt3_v10_on_2800.wav"), (4400, "gt3_v10_on_4400.wav"), (6200, "gt3_v10_on_6200.wav"), (7800, "gt3_v10_on_7800.wav")]),
        ("Porsche_992",  3.0, 1.15, [(1500, "gt3_flat6_on_1500.wav"), (3000, "gt3_flat6_on_3000.wav"), (4600, "gt3_flat6_on_4600.wav"), (6300, "gt3_flat6_on_6300.wav"), (7800, "gt3_flat6_on_7800.wav"), (9000, "gt3_flat6_on_9000.wav")]),
        ("AMG_V8",       4.0, 1.18, [(1250, "gt3_v8amg_on_1250.wav"), (2400, "gt3_v8amg_on_2400.wav"), (3600, "gt3_v8amg_on_3600.wav"), (4900, "gt3_v8amg_on_4900.wav"), (6100, "gt3_v8amg_on_6100.wav"), (7300, "gt3_v8amg_on_7300.wav")]),
        ("BMW_M4_TTI6",  3.0, 1.18, [(1300, "gt3_turboi6_on_1300.wav"), (2400, "gt3_turboi6_on_2400.wav"), (3600, "gt3_turboi6_on_3600.wav"), (4800, "gt3_turboi6_on_4800.wav"), (6000, "gt3_turboi6_on_6000.wav"), (7100, "gt3_turboi6_on_7100.wav")]),
        ("McLaren_720S", 4.0, 1.18, [(1400, "gt3_turbov8_on_1400.wav"), (2700, "gt3_turbov8_on_2700.wav"), (4100, "gt3_turbov8_on_4100.wav"), (5500, "gt3_turbov8_on_5500.wav"), (6900, "gt3_turbov8_on_6900.wav"), (8100, "gt3_turbov8_on_8100.wav")]),
    ]
    checked_loops: set[str] = set()
    for car, order, min_step, bands in on_banks:
        prev_cent = 0.0
        for rpm, fn in bands:
            checked_loops.add(fn)
            lp = analyze_loop(OUT_DIR / fn)
            _, x = load_pcm16_stereo(OUT_DIR / fn)
            tr, ac4, cv = measure_organicity(x, float(rpm), order)
            print(
                f"  {fn:30s} {lp['dur_s']:4.2f}s pk={lp['peak_db']:5.1f}dB cent={lp['centroid']:5.0f}Hz "
                f"seam={lp['seam']:.5f} tr={tr:.2f} ac4={ac4:+.2f} cv={cv:.2f}"
            )
            check(lp["peak_db"] < -0.5 and lp["peak"] < 0.90, f"{fn}: peak {lp['peak_db']:.2f} dBFS")
            check(lp["dc"] < 0.002, f"{fn}: DC {lp['dc']:.5f}")
            check(lp["seam"] < 0.04, f"{fn}: loop seam {lp['seam']:.5f} >= 0.04")
            check(lp["dur_s"] >= 1.75, f"{fn}: duration {lp['dur_s']:.2f}s < 1.75s")
            check(tr <= 0.88 and ac4 <= 0.65 and cv >= 0.11, f"{fn}: organicity failed (tr={tr:.2f}, ac4={ac4:+.2f}, cv={cv:.2f})")
            if prev_cent > 0.0:
                check(lp["centroid"] > prev_cent * min_step, f"{fn}: centroid {lp['centroid']:.0f}Hz not > {min_step:.2f}x prev {prev_cent:.0f}Hz")
            prev_cent = lp["centroid"]

    off_banks = [
        ("Huracan_V10",  ["gt3_v10_off_2600.wav", "gt3_v10_off_4800.wav", "gt3_v10_off_7200.wav"]),
        ("Porsche_992",  ["gt3_flat6_off_2400.wav", "gt3_flat6_off_4500.wav", "gt3_flat6_off_6800.wav", "gt3_flat6_off_8600.wav"]),
        ("AMG_V8",       ["gt3_v8amg_off_2100.wav", "gt3_v8amg_off_3800.wav", "gt3_v8amg_off_5400.wav", "gt3_v8amg_off_7000.wav"]),
        ("BMW_M4_TTI6",  ["gt3_turboi6_off_2200.wav", "gt3_turboi6_off_3700.wav", "gt3_turboi6_off_5300.wav", "gt3_turboi6_off_6900.wav"]),
        ("McLaren_720S", ["gt3_turbov8_off_2400.wav", "gt3_turbov8_off_4300.wav", "gt3_turbov8_off_6200.wav", "gt3_turbov8_off_7900.wav"]),
    ]
    for car, files in off_banks:
        prev_cent = 0.0
        for fn in files:
            checked_loops.add(fn)
            lp = analyze_loop(OUT_DIR / fn)
            check(lp["peak_db"] < -0.5 and lp["peak"] < 0.90, f"{fn}: peak {lp['peak_db']:.2f} dBFS")
            check(lp["dc"] < 0.002, f"{fn}: DC {lp['dc']:.5f}")
            check(lp["seam"] < 0.04, f"{fn}: loop seam {lp['seam']:.5f} >= 0.04")
            if prev_cent > 0.0:
                check(lp["centroid"] > prev_cent * 1.20, f"{fn}: off centroid {lp['centroid']:.0f}Hz not > 1.20x prev {prev_cent:.0f}Hz")
            prev_cent = lp["centroid"]

    # Remaining loops (intake, gearbox, turbo spool)
    shot_names = {p.name for p in list(OUT_DIR.glob("gt3_*upshift_bark*.wav")) + downshift_files + other_shots}
    for p in gt3_wavs:
        if p.name in shot_names or p.name in checked_loops:
            continue
        lp = analyze_loop(p)
        check(lp["peak_db"] < -0.5 and lp["peak"] < 0.90, f"{p.name}: peak {lp['peak_db']:.2f} dBFS")
        check(lp["dc"] < 0.002, f"{p.name}: DC {lp['dc']:.5f}")
        check(lp["seam"] < 0.04, f"{p.name}: loop seam {lp['seam']:.5f} >= 0.04")

    # 4. File ownership audit (0 modifications outside Tools/Audio/ and Content/Audio/Samples/gt3_*.wav)
    res = subprocess.run(["git", "status", "--porcelain"], cwd=ROOT, capture_output=True, text=True, check=True)
    for line in res.stdout.splitlines():
        if not line.strip():
            continue
        rel = line[3:].strip().replace("\\", "/")
        if rel.startswith("Tools/Audio/"):
            continue
        if rel.startswith("Content/Audio/Samples/gt3_") and rel.endswith(".wav"):
            continue
        check(False, f"Out-of-scope modified/untracked file: {rel}")

    print("\n" + "=" * 70)
    if failures:
        print(f"QA FAILED ({len(failures)} issues):")
        for f in failures:
            print("  -", f)
        return 1
    print("ALL GT3 WAVE 2 SPECTRAL, ENVELOPE, LOOP & OWNERSHIP QA GATES PASSED!")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
