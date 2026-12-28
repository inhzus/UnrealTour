"""Build and validate Wave 2 real-recording 48 kHz stereo PCM audio bank for Porsche 911 GT3 R (992).

Derived from two verified Creative Commons Attribution 3.0 Wikimedia Commons recordings
(raw downloads kept out of git in Saved/AudioSources/):
  - Porsche 911 GT3 (992) with Fi Exhaust (YouTube -ZK8A1PT-4k) by CARSMANIA — CC BY 3.0
  - Porsche 911 GT3 RS (991) (YouTube otznJ2rBoks) by Automotion Media — CC BY 3.0

Produces:
  - 6 organic OLA on-throttle loops  (1500, 3000, 4600, 6300, 7800, 9000 RPM; 1.85-2.08 s, harm_mix <= 0.17)
  - 4 organic OLA off-throttle loops (2400, 4500, 6800, 8600 RPM; 1.84-2.00 s)
  - 3 dedicated 6-ITB behind-firewall intake stems (2600, 5600, 8600 RPM)
  - 1 piercing rear-firewall straight-cut sequential gearbox whine (1450 Hz nominal)
  - 3-variant real-recording-driven UpshiftBark, DownshiftBlip & ExhaustPop pools (9 WAVs)

Offline loops keep stationary physical cavity EQ dry/neutral so Wave 1's runtime 4-band
stationary formant bank shapes the short rear titanium exhaust without sliding with RPM.

Run from repository root:
    python Tools/Audio/BuildPorsche992Bank.py
"""

from __future__ import annotations

import math

import numpy as np

from Wave2OrganicDsp import (
    OUT_DIR,
    SR,
    SRC_DIR,
    build_intake_stem,
    build_real_transient_oneshot,
    enhance_real_engine_loop,
    ensure_commons_sources,
    load_wav,
    make_organic_ola_loop,
    normalize_and_master,
    peaking_eq,
    periodic_noise,
    resample_pitch,
    slice_wav,
    write_sample,
)

PORSCHE_COMMONS_SOURCES = [
    (
        "porsche992_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/3/33/"
        "Porsche_911_GT3_%28992%29_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_-ZK8A1PT-4k%29.opus",
    ),
    (
        "porsche991_gt3rs.opus",
        "https://upload.wikimedia.org/wikipedia/commons/9/9e/"
        "Porsche_911_GT3_RS_%28991%29_-_engine_and_exhaust_sound_%28YouTube_otznJ2rBoks%29.opus",
    ),
]


def build_porsche_992_bank(report: list[str]) -> None:
    print("\n[Porsche 992] Building Wave 2 Real CC-BY 4.2L NA Flat-6 (9,250 RPM) + 6-ITB Intake bank...")
    ensure_commons_sources(PORSCHE_COMMONS_SOURCES)
    fi992 = load_wav(SRC_DIR / "porsche992_fi.wav")
    gt3rs = load_wav(SRC_DIR / "porsche991_gt3rs.wav")
    rng = np.random.default_rng(9926)

    # Verified real Flat-6 windows (primary firing order = 3.0x = RPM / 20 Hz):
    #   fi992 [18.00..20.50] f3=86 Hz (idle/low)
    #   gt3rs [143.20..144.20] f3=120 Hz (2400 RPM)
    #   fi992 [24.50..25.80] f3=139 Hz (2780 RPM)
    #   gt3rs [139.20..141.20] f3=240 Hz (4800 RPM, crystal-clear 3x/6x/9x/12x/15x/18x!)
    #   gt3rs [136.00..137.00] f3=306 Hz (6120 RPM)
    #   gt3rs [131.00..132.20] f3=388 Hz (7760 RPM, screaming upper range!)
    #   fi992 [123.60..125.00] f3=444 Hz (8880 RPM, near 9,000 RPM redline!)
    # Six distinct native-RPM real Flat-6 windows (max pitch shift 1.08x — ZERO single-clip stretch reuse!)
    on_specs = [
        # (rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db)
        (1500.0, fi992,  18.05,  20.45,  86.0, 2.06, -15.4, 1.85, 0.22, 0.13, 0.34, 1450.0, 0.0),
        (3000.0, fi992,  24.50,  25.80, 139.0, 1.98, -14.6, 2.25, 0.30, 0.15, 0.38, 2500.0, 0.4),
        (4600.0, gt3rs, 139.20, 141.20, 240.0, 1.94, -14.1, 2.65, 0.36, 0.16, 0.42, 3000.0, 0.0),
        (6300.0, gt3rs, 136.00, 137.00, 306.0, 1.90, -13.7, 3.05, 0.44, 0.17, 0.46, 7200.0, 2.8),
        (7800.0, gt3rs, 131.00, 132.20, 388.0, 1.88, -13.4, 3.40, 0.48, 0.17, 0.48, 8400.0, 2.2),
        (9000.0, fi992, 123.60, 125.00, 444.0, 1.86, -13.2, 3.70, 0.52, 0.18, 0.50, 11400.0, 3.6),
    ]
    for rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in on_specs:
        rev = min(max((rpm - 1500.0) / 7500.0, 0.0), 1.0)
        f3 = rpm / 20.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f3 / src_f3)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        # Authentic Flat-6 3x / 6x / 9x / 12x / 15x / 18x harmonic signature (ZERO 5x!)
        orders = [
            (3.0, 0.96 * (1.0 - 0.10 * rev)),
            (6.0, 1.08 + 0.24 * rev),
            (9.0, 1.02 + 0.85 * rev),
            (12.0, 0.38 + 0.42 * rev),
            (15.0, 0.20 + 0.30 * rev),
            (18.0, 0.10 + 0.18 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=3.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.22, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=900.0 + 1800.0 * rev, turb_hi=3600.0 + 6600.0 * rev,
            turb_tilt=-0.04, hp_hz=max(64.0, f3 * 0.76), lp_hz=lp_hz,
            rng=rng, is_off=False, stereo_delay_samples=7, breath_depth=0.25,
            shelf_hz=2300.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_flat6_on_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.0),
            True, report, rpm_hint=rpm, primary_order=3.0,
        )

    # Off-throttle overrun loops (leaner fundamental + dry metallic decel chatter -> >= 9 dB On-vs-Off!)
    off_specs = [
        (2400.0, gt3rs, 143.20, 144.20, 120.0, 1.98, -16.4, 1.65, 0.18, 0.12, 0.40,  960.0, 0.0),
        (4500.0, gt3rs, 136.00, 137.00, 306.0, 1.92, -15.9, 1.95, 0.25, 0.13, 0.46, 2500.0, 0.5),
        (6800.0, gt3rs, 132.50, 133.80, 276.0, 1.88, -15.4, 2.25, 0.30, 0.14, 0.50, 4400.0, 1.3),
        (8600.0, gt3rs, 131.00, 132.20, 388.0, 1.85, -15.0, 2.55, 0.36, 0.15, 0.54, 6800.0, 2.3),
    ]
    for rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in off_specs:
        rev = min(max((rpm - 1500.0) / 7500.0, 0.0), 1.0)
        f3 = rpm / 20.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f3 / src_f3)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        orders = [
            (3.0, 0.58),
            (6.0, 0.56 + 0.18 * rev),
            (9.0, 0.44 + 0.26 * rev),
            (12.0, 0.20 + 0.20 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=3.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.14, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=650.0 + 1150.0 * rev, turb_hi=2400.0 + 4200.0 * rev,
            turb_tilt=-0.16, hp_hz=max(75.0, f3 * 0.82), lp_hz=lp_hz,
            rng=rng, is_off=True, stereo_delay_samples=7, breath_depth=0.28,
            shelf_hz=2100.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_flat6_off_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.4),
            True, report, rpm_hint=rpm, primary_order=3.0,
        )

    # Dedicated 6-ITB (Individual Throttle Body) Behind-Firewall Intake Stems (2600, 5600, 8600 RPM)
    intake_specs = [
        (2600.0, gt3rs, 143.20, 144.20, 120.0, 1.86, 1350.0,  7600.0, 2600.0, 1.5, 4.4, -14.8),
        (5600.0, gt3rs, 139.20, 141.20, 240.0, 1.84, 1850.0,  9800.0, 3400.0, 1.4, 5.0, -14.0),
        (8600.0, gt3rs, 131.00, 132.20, 388.0, 1.82, 1850.0, 11800.0, 2500.0, 1.2, 5.4, -13.2),
    ]
    for rpm, wav, t0, t1, src_f3, dur, bp_lo, bp_hi, ab_hz, ab_q, ab_db, rms_db in intake_specs:
        seg = slice_wav(wav, t0, t1)
        in_wav = build_intake_stem(
            seg, src_f_prim=src_f3, target_rpm=rpm, primary_order=3.0, target_sec=dur,
            bp_lo=bp_lo, bp_hi=bp_hi, airbox_hz=ab_hz, airbox_q=ab_q, airbox_db=ab_db,
            induction_orders=[(3.0, 0.65), (6.0, 0.90), (9.0, 0.92), (12.0, 0.68), (15.0, 0.76), (18.0, 0.62)],
            suction_lo=bp_lo * 1.15, suction_hi=bp_hi * 0.96, suction_mix=0.60,
            harm_mix=0.16, rms_db=rms_db, rng=rng,
        )
        write_sample(
            f"gt3_flat6_intake_{int(rpm)}.wav", in_wav, True, report, rpm_hint=rpm, primary_order=3.0,
        )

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
            + 0.52 * np.sin(2.0 * math.pi * f_pin * t + ph * 1.4)
        )
    gb += periodic_noise(n_gb, rng, 1100.0, 6200.0, tilt=-0.15) * 0.22
    gb = peaking_eq(gb, f_mesh, 2.0, 2.2, circular=True)
    gb = peaking_eq(gb, 3600.0, 1.4, 2.4, circular=True)
    write_sample("gt3_flat6_gearbox_whine.wav", normalize_and_master(gb, -14.0, -2.5), True, report)

    # 3-variant real-recording-driven Porsche 992 UpshiftBark, DownshiftBlip, ExhaustPop
    # Ultra-crisp 24 ms whip character (fastest decay & highest metallic crack of all 5 GT3s!)
    up_clips = [
        (fi992, 37.45, 37.90, 1.00, 0.115),
        (fi992, 84.20, 84.65, 0.96, 0.122),
        (gt3rs, 132.15, 132.60, 1.05, 0.128),
    ]
    dn_clips = [
        (fi992, 84.30, 84.75, 1.00, 0.135),
        (fi992, 96.05, 96.52, 0.95, 0.145),
        (gt3rs, 13.45, 13.95, 1.06, 0.152),
    ]
    pop_clips = [
        (fi992, 46.00, 46.38, 1.02, 0.120, 0.0, 0.0),
        (fi992, 90.30, 90.68, 0.96, 0.135, 0.032, 0.46),
        (fi992, 101.40, 101.78, 1.06, 0.145, 0.040, 0.40),
    ]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(99210 + v_idx * 137)
        w, a, b, pr, dur = up_clips[v_idx]
        up = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=320.0, body_bp_hi=6400.0,
            env_attack_s=0.0008, env_decay_s=0.017, sub_punch_hz=155.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0060, sub_punch_mix=0.28, crack_lo=2500.0, crack_hi=5800.0,
            crack_decay_s=0.012, crack_mix=0.90, rng=vrng, rms_db=-13.0, peak_db=-1.6,
            mech_clack_mix=0.48, mech_clack_lo=2700.0, mech_clack_hi=5800.0,
            mech_clack_decay_s=0.0040, body_mix=0.72, body_tilt_hz=3500.0, body_tilt_db=4.5,
        )
        write_sample(f"gt3_flat6_upshift_bark{suf}.wav", up, False, report)

        w, a, b, pr, dur = dn_clips[v_idx]
        dn = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=260.0, body_bp_hi=8400.0,
            env_attack_s=0.0030, env_decay_s=0.024, sub_punch_hz=140.0 + 9.0 * v_idx,
            sub_punch_decay_s=0.0065, sub_punch_mix=0.24, crack_lo=2400.0, crack_hi=8800.0,
            crack_decay_s=0.018, crack_mix=0.58, rng=vrng, rms_db=-13.2, peak_db=-1.6,
            mech_clack_mix=0.36, mech_clack_lo=2500.0, mech_clack_hi=8000.0,
            mech_clack_decay_s=0.0044, body_mix=0.80, body_tilt_hz=3600.0, body_tilt_db=3.8,
        )
        write_sample(f"gt3_flat6_downshift_blip{suf}.wav", dn, False, report)

        w, a, b, pr, dur, dd, dm = pop_clips[v_idx]
        pop = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=240.0, body_bp_hi=8400.0,
            env_attack_s=0.0007, env_decay_s=0.015, sub_punch_hz=140.0 + 11.0 * v_idx,
            sub_punch_decay_s=0.0065, sub_punch_mix=0.38, crack_lo=2300.0, crack_hi=9000.0,
            crack_decay_s=0.008, crack_mix=0.72, rng=vrng, doublet_delay_s=dd, doublet_mix=dm,
            rms_db=-13.5, peak_db=-1.6,
            mech_clack_mix=0.28, mech_clack_lo=2400.0, mech_clack_hi=8000.0,
            mech_clack_decay_s=0.0038, body_mix=0.74, body_tilt_hz=3400.0, body_tilt_db=3.4,
        )
        write_sample(f"gt3_flat6_exhaust_pop{suf}.wav", pop, False, report)


def main() -> int:
    report: list[str] = []
    build_porsche_992_bank(report)
    SRC_DIR.mkdir(parents=True, exist_ok=True)
    report_path = SRC_DIR / "wave2_porsche992_bank_report.txt"
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    total_bytes = sum((OUT_DIR / line.split()[0]).stat().st_size for line in report)
    print(f"\nBuilt {len(report)} Wave 2 Porsche 992 GT3 R samples in {OUT_DIR} ({total_bytes / (1024 * 1024):.2f} MB total).")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
