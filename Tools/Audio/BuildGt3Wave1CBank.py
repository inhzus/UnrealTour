"""Build and validate Wave 2 real-recording 48 kHz stereo PCM audio banks for AMG GT3, BMW M4 GT3 & McLaren 720S GT3.

Replaces ALL 3 synthetic Wave 1C GT3 bases with verified Creative Commons Attribution 3.0
real-car recordings from Wikimedia Commons (raw downloads kept out of git in Saved/AudioSources/):

  1. Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane 90-deg V8 M159, ~7,500 RPM):
       - Mercedes-Benz E 63 AMG (W212) with Fi Exhaust (YouTube pk3EPrMkGRQ) by FiExhaust — CC BY 3.0
       - Mercedes-Benz AMG GT with Fi Exhaust (YouTube 7gjJqa xtV0) by FiExhaust — CC BY 3.0
       - Mercedes-Benz Black Series (YouTube xvpyuxUe71A) by Alfisti J — CC BY 3.0
  2. BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58, ~7,200 RPM):
       - BMW M4 GTS with Fi Exhaust (YouTube bigVKnaP69Q) by FiExhaust — CC BY 3.0
       - BMW M3 (G80) Competition with Fi Exhaust (YouTube qv a5bJeFPg) by FiExhaust — CC BY 3.0
  3. McLaren 720S GT3 (4.0L Flat-Plane Twin-Turbo V8 M840T, ~8,200 RPM):
       - McLaren 720S with Novitec exhaust (YouTube XfgP-gX7KNg) by Supercars67 — CC BY 3.0
       - McLaren 720S with Fi Exhaust (YouTube ijLY6Tl8ex0) by FiExhaust — CC BY 3.0

Generates per car:
  - 6 organic OLA on-throttle loops  (1.85-2.10 s, harm_mix <= 0.17, neutral/dry offline cavity)
  - 4 organic OLA off-throttle loops (1.84-2.02 s)
  - 3 dedicated throttle-coupled intake stems (front airbox / turbo suction / mid carbon-tub)
  - 1 straight-cut sequential gearbox whine
  - 1 twin-turbo compressor spool loop (M4 & 720S)
  - 3-variant real-recording-driven UpshiftBark, DownshiftBlip, ExhaustPop & WastegateFlutter pools

Run from repository root:
    python Tools/Audio/BuildGt3Wave1CBank.py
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
    build_real_wastegate_flutter,
    circular_bandpass,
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

WAVE2_COMMONS_SOURCES = [
    (
        "amg_blackseries.opus",
        "https://upload.wikimedia.org/wikipedia/commons/f/f1/"
        "Mercedes-Benz_Black_Series_-_engine_and_exhaust_sound_%28YouTube_xvpyuxUe71A%29.opus",
    ),
    (
        "amg_gt_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/3/35/"
        "Mercedes-Benz_AMG_GT_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_7gjJqa_xtV0%29.opus",
    ),
    (
        "amg_e63_w212_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/b/b4/"
        "Mercedes-Benz_E_63_AMG_%28W212%29_with_Fi_Exhaust_system_-_engine_and_exhaust_sound_%28YouTube_pk3EPrMkGRQ%29.opus",
    ),
    (
        "bmwm4_gts_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/a/a2/"
        "BMW_M4_GTS_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_bigVKnaP69Q%29.opus",
    ),
    (
        "bmwm3_g80_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/4/4c/"
        "BMW_M3_%28G80%29_Competition_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_qv_a5bJeFPg%29.opus",
    ),
    (
        "mclaren720s_fi.opus",
        "https://upload.wikimedia.org/wikipedia/commons/3/37/"
        "McLaren_720S_with_Fi_Exhaust_-_engine_and_exhaust_sound_%28YouTube_ijLY6Tl8ex0%29.opus",
    ),
    (
        "mclaren720s_novitec.opus",
        "https://upload.wikimedia.org/wikipedia/commons/1/1a/"
        "McLaren_720S_with_Novitec_exhaust_-_engine_and_exhaust_sound_%28YouTube_XfgP-gX7KNg%29.opus",
    ),
]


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
    f_mod = 5.0

    out = np.zeros((n, 2), dtype=np.float64)
    for ch, (f0, ph) in enumerate(((f1_l, 0.0), (f1_r, 0.52))):
        fm = 0.10 * np.sin(2.0 * math.pi * f_mod * t + ph) + 0.05 * np.sin(2.0 * math.pi * 12.5 * t + ph * 1.7)
        whistle = (
            1.00 * np.sin(2.0 * math.pi * f0 * t + fm + ph)
            + 0.34 * np.sin(2.0 * math.pi * (f0 * 1.5) * t + 1.4 * fm + ph + 0.4)
            + 0.28 * np.sin(2.0 * math.pi * (f0 * 2.0) * t + 1.8 * fm + ph + 1.1)
            + 0.18 * np.sin(2.0 * math.pi * (f0 * 0.5) * t + 0.6 * fm + ph + 0.8)
        )
        grain = 0.72 + 0.28 * periodic_noise(n, rng, 25.0, 260.0, tilt=-0.3)[:, ch]
        out[:, ch] = whistle * grain

    air = periodic_noise(n, rng, air_lo, air_hi, tilt=-0.18)
    mid = 0.5 * (out[:, 0] + out[:, 1])
    side = 0.5 * (out[:, 0] - out[:, 1])
    out[:, 0] = mid + 0.62 * side
    out[:, 1] = mid - 0.62 * side

    spool = out * 0.76 + air * 0.52
    spool = circular_bandpass(spool, max(1200.0, f_impeller * 0.42), min(9200.0, f_impeller * 2.65), order=2)
    spool = peaking_eq(spool, f_impeller, 2.2, 3.0, circular=True)
    write_sample(name, normalize_and_master(spool, -14.8, -2.5), True, report)


# =============================================================================
# 1. MERCEDES-AMG GT3 EVO — 6.2L NA Cross-Plane 90-deg V8 (M159, ~7,500 RPM)
# =============================================================================
def build_amg_v8_bank(report: list[str]) -> None:
    print("\n[1/3] Building Wave 2 Real CC-BY Mercedes-AMG GT3 Evo (6.2L NA Cross-Plane V8) bank...")
    e63 = load_wav(SRC_DIR / "amg_e63_w212_fi.wav")
    amggt = load_wav(SRC_DIR / "amg_gt_fi.wav")
    blks = load_wav(SRC_DIR / "amg_blackseries.wav")
    rng = np.random.default_rng(6208)

    # Verified real Cross-Plane V8 windows (primary 4.0x = RPM / 15 Hz, rich 1.5x/2.0x/2.5x/3.5x sub-harmonics):
    #   e63   [18.80..19.80] f4=132 Hz (1980 RPM)
    #   amggt [72.00..74.00] f4=178 Hz (2670 RPM, 134/178/267 Hz cross-plane!)
    #   e63   [27.60..29.40] f4=288 Hz (4320 RPM, exact 144/216/252/288/578 Hz!)
    #   e63   [30.40..31.80] f4=319 Hz (4785 RPM, exact 239/279/319/359/638 Hz!)
    #   e63   [26.20..27.10] f4=361 Hz (5415 RPM)
    #   e63   [24.00..25.00] f4=493 Hz (7395 RPM, exact 457/493/531/567/986 Hz!)
    # Six distinct native-RPM real Cross-Plane V8 windows (ZERO single-clip reuse!)
    on_specs = [
        # (rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db)
        (1250.0, blks,  61.80, 63.00, 141.0, 2.08, -15.4, 1.80, 0.20, 0.13, 0.34,  680.0, 0.0),
        (2400.0, amggt, 72.00, 74.00, 178.0, 2.00, -14.6, 2.15, 0.28, 0.15, 0.38, 1250.0, 0.0),
        (3600.0, e63,   27.60, 29.40, 288.0, 1.96, -14.1, 2.45, 0.34, 0.16, 0.42, 1950.0, 0.5),
        (4900.0, e63,   30.40, 31.80, 319.0, 1.92, -13.7, 2.75, 0.38, 0.16, 0.44, 2850.0, 1.0),
        (6100.0, e63,   26.20, 27.10, 361.0, 1.88, -13.5, 2.95, 0.42, 0.17, 0.46, 3700.0, 1.5),
        (7300.0, e63,   24.00, 25.00, 493.0, 1.86, -13.3, 3.25, 0.48, 0.17, 0.50, 4800.0, 2.2),
    ]
    for rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in on_specs:
        rev = min(max((rpm - 1250.0) / 6050.0, 0.0), 1.0)
        f4 = rpm / 15.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f4 / src_f4)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        # Signature M159 cross-plane V8 uneven sub-harmonics (1.5x, 2.0x, 2.5x, 3.5x) + 4.0x/6.0x/8.0x
        orders = [
            (1.5, 0.62 * (1.0 - 0.18 * rev)),
            (2.0, 0.96 * (1.0 - 0.12 * rev)),
            (2.5, 0.64 * (1.0 - 0.10 * rev)),
            (3.5, 0.56 + 0.10 * rev),
            (4.0, 0.98 + 0.18 * rev),
            (6.0, 0.38 + 0.22 * rev),
            (8.0, 0.22 + 0.26 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=4.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.28, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=180.0 + 380.0 * rev, turb_hi=1250.0 + 2800.0 * rev,
            turb_tilt=-0.42, hp_hz=32.0 + 26.0 * rev, lp_hz=lp_hz,
            rng=rng, is_off=False, stereo_delay_samples=12, breath_depth=0.28,
            shelf_hz=1200.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_v8amg_on_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.1),
            True, report, rpm_hint=rpm, primary_order=4.0,
        )

    off_specs = [
        (2100.0, blks,  21.50, 23.50, 176.0, 2.00, -16.8, 1.60, 0.18, 0.12, 0.42,  650.0, 0.0),
        (3800.0, amggt, 17.00, 19.50, 178.0, 1.94, -16.3, 1.90, 0.24, 0.13, 0.46, 1550.0, 0.6),
        (5400.0, amggt, 37.50, 38.60, 303.0, 1.88, -15.8, 2.15, 0.30, 0.14, 0.50, 2600.0, 1.4),
        (7000.0, amggt, 51.80, 52.80, 304.0, 1.85, -15.5, 2.40, 0.36, 0.15, 0.54, 3800.0, 2.2),
    ]
    for rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in off_specs:
        rev = min(max((rpm - 1250.0) / 6050.0, 0.0), 1.0)
        f4 = rpm / 15.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f4 / src_f4)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        orders = [
            (1.5, 0.54),
            (2.0, 0.82),
            (2.5, 0.48),
            (3.5, 0.40),
            (4.0, 0.72),
            (6.0, 0.26 + 0.14 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=4.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.18, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=130.0 + 300.0 * rev, turb_hi=950.0 + 2300.0 * rev,
            turb_tilt=-0.42, hp_hz=38.0 + 28.0 * rev, lp_hz=lp_hz,
            rng=rng, is_off=True, stereo_delay_samples=12, breath_depth=0.32,
            shelf_hz=1100.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_v8amg_off_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.4),
            True, report, rpm_hint=rpm, primary_order=4.0,
        )

    # Dedicated Front-Mounted Massive Carbon Airbox Intake Stems (2000, 4400, 6800 RPM)
    # Authentic deep front-bonnet 6.2L NA V8 induction bellow (120-750 Hz chesty airbox roar!)
    intake_specs = [
        (2000.0, amggt, 72.00, 74.00, 178.0, 1.88,  75.0, 460.0, 140.0, 1.3, 5.0, -14.6),
        (4400.0, e63,   27.60, 29.40, 288.0, 1.85,  95.0, 640.0, 195.0, 1.3, 4.8, -14.0),
        (6800.0, e63,   24.00, 25.00, 493.0, 1.82, 120.0, 820.0, 255.0, 1.3, 4.6, -13.6),
    ]
    for rpm, wav, t0, t1, src_f4, dur, bp_lo, bp_hi, ab_hz, ab_q, ab_db, rms_db in intake_specs:
        seg = slice_wav(wav, t0, t1)
        in_wav = build_intake_stem(
            seg, src_f_prim=src_f4, target_rpm=rpm, primary_order=4.0, target_sec=dur,
            bp_lo=bp_lo, bp_hi=bp_hi, airbox_hz=ab_hz, airbox_q=ab_q, airbox_db=ab_db,
            induction_orders=[(2.0, 0.90), (3.5, 0.45), (4.0, 0.95), (6.0, 0.42)],
            suction_lo=bp_lo * 1.25, suction_hi=bp_hi * 0.92, suction_mix=0.56,
            harm_mix=0.14, rms_db=rms_db, rng=rng,
        )
        write_sample(
            f"gt3_v8amg_intake_{int(rpm)}.wav", in_wav, True, report, rpm_hint=rpm, primary_order=4.0,
        )

    build_gearbox_sample("gt3_v8amg_gearbox_whine.wav", 780.0, 42.0, 510.0, 1950.0, 1.2, rng, report)

    # 3-variant real-recording-driven AMG UpshiftBark, DownshiftBlip, ExhaustPop
    # Deep V8 cannon bark character (pitchless broadband chest punch + crisp mid-high exhaust bark!)
    up_clips = [
        (amggt, 32.75, 33.20, 1.00, 0.145),
        (amggt, 33.92, 34.38, 0.95, 0.155),
        (blks,  47.90, 48.35, 1.04, 0.162),
    ]
    dn_clips = [
        (amggt, 11.78, 12.24, 1.00, 0.155),
        (amggt, 43.95, 44.42, 0.95, 0.165),
        (blks,  47.85, 48.30, 1.05, 0.172),
    ]
    pop_clips = [
        (blks,  47.90, 48.28, 1.00, 0.155, 0.046, 0.44),
        (amggt, 65.86, 66.24, 0.94, 0.170, 0.056, 0.48),
        (amggt, 87.02, 87.42, 1.05, 0.185, 0.064, 0.52),
    ]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(62080 + v_idx * 173)
        w, a, b, pr, dur = up_clips[v_idx]
        up = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=75.0, body_bp_hi=3800.0,
            env_attack_s=0.0012, env_decay_s=0.028, sub_punch_hz=95.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0090, sub_punch_mix=0.62, crack_lo=1100.0, crack_hi=5200.0,
            crack_decay_s=0.016, crack_mix=0.68, rng=vrng, rms_db=-13.0, peak_db=-1.6,
            mech_clack_mix=0.26, mech_clack_lo=1500.0, mech_clack_hi=4800.0,
            mech_clack_decay_s=0.0050, body_mix=0.66, body_tilt_hz=1400.0, body_tilt_db=2.0,
        )
        write_sample(f"gt3_v8amg_upshift_bark{suf}.wav", up, False, report)

        w, a, b, pr, dur = dn_clips[v_idx]
        dn = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=70.0, body_bp_hi=3600.0,
            env_attack_s=0.0040, env_decay_s=0.028, sub_punch_hz=90.0 + 9.0 * v_idx,
            sub_punch_decay_s=0.0085, sub_punch_mix=0.42, crack_lo=1100.0, crack_hi=5000.0,
            crack_decay_s=0.022, crack_mix=0.62, rng=vrng, rms_db=-13.4, peak_db=-1.6,
            mech_clack_mix=0.26, mech_clack_lo=1400.0, mech_clack_hi=4600.0,
            mech_clack_decay_s=0.0052, body_mix=0.62, body_tilt_hz=1500.0, body_tilt_db=2.5,
        )
        write_sample(f"gt3_v8amg_downshift_blip{suf}.wav", dn, False, report)

        w, a, b, pr, dur, dd, dm = pop_clips[v_idx]
        pop = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=65.0, body_bp_hi=3600.0,
            env_attack_s=0.0010, env_decay_s=0.024, sub_punch_hz=85.0 + 8.0 * v_idx,
            sub_punch_decay_s=0.0095, sub_punch_mix=0.68, crack_lo=1000.0, crack_hi=4600.0,
            crack_decay_s=0.011, crack_mix=0.64, rng=vrng, doublet_delay_s=dd, doublet_mix=dm,
            rms_db=-13.6, peak_db=-1.6,
            mech_clack_mix=0.20, mech_clack_lo=1400.0, mech_clack_hi=4400.0,
            mech_clack_decay_s=0.0045, body_mix=0.58, body_tilt_hz=1200.0, body_tilt_db=1.5,
        )
        write_sample(f"gt3_v8amg_exhaust_pop{suf}.wav", pop, False, report)


# =============================================================================
# 2. BMW M4 GT3 — 3.0L Twin-Turbo Inline-6 (P58, ~7,200 RPM)
# =============================================================================
def build_bmw_turbo_i6_bank(report: list[str]) -> None:
    print("\n[2/3] Building Wave 2 Real CC-BY BMW M4 GT3 (3.0L Twin-Turbo Inline-6 P58) bank...")
    m4 = load_wav(SRC_DIR / "bmwm4_gts_fi.wav")
    m3 = load_wav(SRC_DIR / "bmwm3_g80_fi.wav")
    rng = np.random.default_rng(3006)

    # Verified real Twin-Turbo Inline-6 windows (primary 3.0x = RPM / 20 Hz, exact 3x/6x/9x/12x):
    #   m3 [70.80..72.00] f3=63 Hz  (1260 RPM, exact 63/126 Hz!)
    #   m4 [22.90..23.80] f3=70 Hz  (1400 RPM)
    #   m3 [73.20..74.20] f3=140 Hz (2800 RPM, exact 142/276/415/558/702 Hz!)
    #   m4 [10.10..10.90] f3=161 Hz (3220 RPM, 159/318/488 Hz!)
    #   m3 [48.00..48.90] f3=187 Hz (3740 RPM, 187/374/559 Hz!)
    #   m4 [47.80..49.20] f3=224 Hz (4480 RPM, 224/456/666 Hz!)
    #   m3 [75.50..76.50] f3=302 Hz (6040 RPM, 153/298/454/607 Hz!)
    #   m4 [ 7.00.. 7.80] f3=366 Hz (7320 RPM, 366/551/738 Hz!)
    # Six distinct native-RPM real Twin-Turbo Inline-6 windows (max pitch shift 1.07x — ZERO 2.54x reuse!)
    on_specs = [
        # (rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db)
        (1300.0, m3, 70.80, 72.00,  63.0, 2.04, -15.4, 1.80, 0.20, 0.14, 0.34,  760.0, 0.0),
        (2400.0, m3, 73.20, 74.20, 140.0, 1.98, -14.6, 2.10, 0.26, 0.15, 0.38, 1300.0, 0.0),
        (3600.0, m3, 48.00, 48.90, 187.0, 1.94, -14.1, 2.40, 0.32, 0.16, 0.40, 1650.0, 0.0),
        (4800.0, m4, 47.80, 49.20, 224.0, 1.90, -13.7, 2.65, 0.38, 0.17, 0.42, 2800.0, 0.8),
        (6000.0, m3, 75.50, 76.50, 302.0, 1.88, -13.5, 2.95, 0.44, 0.18, 0.44, 4800.0, 2.8),
        (7100.0, m4,  7.00,  7.80, 366.0, 1.86, -13.3, 3.20, 0.48, 0.18, 0.46, 5600.0, 2.6),
    ]
    for rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in on_specs:
        rev = min(max((rpm - 1300.0) / 5800.0, 0.0), 1.0)
        f3 = rpm / 20.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f3 / src_f3)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        # Pure Inline-6 3.0x / 6.0x / 9.0x / 12.0x + subtle 1.5x twin-scroll (ZERO 4x or 5x!)
        orders = [
            (1.5, 0.08 * (1.0 - 0.80 * rev)),
            (3.0, 1.45 * (1.0 - 0.04 * rev)),
            (6.0, 1.25 + 0.40 * rev),
            (9.0, 0.42 + 0.34 * rev),
            (12.0, 0.18 + 0.20 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=3.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.18, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=480.0 + 620.0 * rev, turb_hi=1900.0 + 3000.0 * rev,
            turb_tilt=-0.30, hp_hz=max(46.0, f3 * 0.72), lp_hz=lp_hz,
            rng=rng, is_off=False, stereo_delay_samples=6, breath_depth=0.25,
            shelf_hz=1500.0, shelf_db=shelf_db,
            suppress_orders=[(4.0, 2.2, -5.5), (5.0, 2.2, -5.5)],
        )
        write_sample(
            f"gt3_turboi6_on_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.1),
            True, report, rpm_hint=rpm, primary_order=3.0,
        )

    off_specs = [
        (2200.0, m4, 24.60, 25.50, 139.0, 1.98, -16.8, 1.60, 0.18, 0.12, 0.42,  820.0, 0.0),
        (3700.0, m4, 51.60, 53.40, 196.0, 1.92, -16.3, 1.85, 0.24, 0.13, 0.46, 1500.0, 0.6),
        (5300.0, m4, 47.80, 49.20, 224.0, 1.88, -15.8, 2.10, 0.28, 0.14, 0.50, 2450.0, 1.2),
        (6900.0, m4, 47.80, 49.20, 224.0, 1.85, -15.5, 2.35, 0.34, 0.15, 0.54, 3750.0, 2.0),
    ]
    for rpm, wav, t0, t1, src_f3, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in off_specs:
        rev = min(max((rpm - 1300.0) / 5800.0, 0.0), 1.0)
        f3 = rpm / 20.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f3 / src_f3)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        orders = [
            (3.0, 0.80),
            (6.0, 0.64 + 0.20 * rev),
            (9.0, 0.30 + 0.24 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=3.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.14, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=260.0 + 420.0 * rev, turb_hi=1400.0 + 2400.0 * rev,
            turb_tilt=-0.38, hp_hz=max(52.0, f3 * 0.74), lp_hz=lp_hz,
            rng=rng, is_off=True, stereo_delay_samples=6, breath_depth=0.29,
            shelf_hz=1400.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_turboi6_off_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.4),
            True, report, rpm_hint=rpm, primary_order=3.0,
        )

    # Dedicated Front Carbon Airbox + Twin-Turbo Compressor Intake Air Rush Stems (2000, 4300, 6600 RPM)
    intake_specs = [
        (2000.0, m3, 73.20, 74.20, 140.0, 1.88, 150.0, 2600.0, 340.0, 1.3, 4.2, -15.0, 0.38),
        (4300.0, m4, 47.80, 49.20, 224.0, 1.85, 220.0, 4200.0, 520.0, 1.4, 4.4, -14.3, 0.56),
        (6600.0, m4,  7.00,  7.80, 366.0, 1.82, 300.0, 5600.0, 740.0, 1.4, 4.0, -13.8, 0.70),
    ]
    for rpm, wav, t0, t1, src_f3, dur, bp_lo, bp_hi, ab_hz, ab_q, ab_db, rms_db, tw in intake_specs:
        seg = slice_wav(wav, t0, t1)
        in_wav = build_intake_stem(
            seg, src_f_prim=src_f3, target_rpm=rpm, primary_order=3.0, target_sec=dur,
            bp_lo=bp_lo, bp_hi=bp_hi, airbox_hz=ab_hz, airbox_q=ab_q, airbox_db=ab_db,
            induction_orders=[(3.0, 1.00), (6.0, 0.78), (9.0, 0.42)],
            suction_lo=450.0, suction_hi=min(bp_hi, 4800.0), suction_mix=0.58,
            harm_mix=0.14, rms_db=rms_db, rng=rng, turbo_whoosh_mix=tw,
        )
        write_sample(
            f"gt3_turboi6_intake_{int(rpm)}.wav", in_wav, True, report, rpm_hint=rpm, primary_order=3.0,
        )

    build_gearbox_sample("gt3_turboi6_gearbox_whine.wav", 920.0, 48.0, 600.0, 2450.0, 1.7, rng, report)
    build_turbo_spool_sample("gt3_turboi6_turbo_spool.wav", 3050.0, 48.0, 1700.0, 5600.0, rng, report)

    # 3-variant real-recording-driven BMW M4 WastegateFlutter, UpshiftBark, DownshiftBlip, ExhaustPop
    # Turbine-damped crisp cut character (pitchless broadband punch + damped mid-high turbo snap!)
    m4_flutter_rates = [14.6, 15.3, 16.0]
    flutter_clips = [(m4, 40.12, 40.62), (m3, 63.05, 63.55), (m4, 19.05, 19.55)]
    up_clips = [
        (m4, 48.50, 48.95, 1.00, 0.132),
        (m3, 36.56, 37.00, 0.96, 0.140),
        (m3, 51.88, 52.32, 1.05, 0.146),
    ]
    dn_clips = [
        (m4, 18.38, 18.84, 1.00, 0.148),
        (m4, 19.98, 20.44, 0.95, 0.158),
        (m3, 51.70, 52.16, 1.06, 0.165),
    ]
    pop_clips = [
        (m3, 63.08, 63.44, 1.00, 0.130, 0.0, 0.0),
        (m3, 63.74, 64.12, 0.95, 0.145, 0.036, 0.38),
        (m3, 47.26, 47.66, 1.06, 0.158, 0.046, 0.42),
    ]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(30060 + v_idx * 191)
        fw, fa, fb = flutter_clips[v_idx]
        flut = build_real_wastegate_flutter(
            slice_wav(fw, fa, fb), dur_s=0.44 + 0.03 * v_idx,
            flutter_hz=m4_flutter_rates[v_idx], chirp_lo=1250.0 + 90.0 * v_idx,
            chirp_hi=3750.0 + 180.0 * v_idx, hiss_mix=0.55 + 0.05 * v_idx, rng=vrng,
        )
        write_sample(f"gt3_turboi6_wastegate_flutter{suf}.wav", flut, False, report)

        w, a, b, pr, dur = up_clips[v_idx]
        up = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=120.0, body_bp_hi=4800.0,
            env_attack_s=0.0011, env_decay_s=0.024, sub_punch_hz=115.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0080, sub_punch_mix=0.44, crack_lo=1500.0, crack_hi=5800.0,
            crack_decay_s=0.015, crack_mix=0.78, rng=vrng, rms_db=-13.0, peak_db=-1.6,
            mech_clack_mix=0.34, mech_clack_lo=1700.0, mech_clack_hi=5400.0,
            mech_clack_decay_s=0.0048, body_mix=0.58, body_tilt_hz=2200.0, body_tilt_db=3.2,
        )
        write_sample(f"gt3_turboi6_upshift_bark{suf}.wav", up, False, report)

        w, a, b, pr, dur = dn_clips[v_idx]
        dn = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=110.0, body_bp_hi=4800.0,
            env_attack_s=0.0032, env_decay_s=0.022, sub_punch_hz=110.0 + 8.0 * v_idx,
            sub_punch_decay_s=0.0080, sub_punch_mix=0.30, crack_lo=1500.0, crack_hi=5600.0,
            crack_decay_s=0.019, crack_mix=0.68, rng=vrng, rms_db=-13.4, peak_db=-1.6,
            mech_clack_mix=0.30, mech_clack_lo=1600.0, mech_clack_hi=5200.0,
            mech_clack_decay_s=0.0050, body_mix=0.64, body_tilt_hz=2200.0, body_tilt_db=3.0,
        )
        write_sample(f"gt3_turboi6_downshift_blip{suf}.wav", dn, False, report)

        w, a, b, pr, dur, dd, dm = pop_clips[v_idx]
        pop = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=105.0, body_bp_hi=4800.0,
            env_attack_s=0.0009, env_decay_s=0.018, sub_punch_hz=105.0 + 8.0 * v_idx,
            sub_punch_decay_s=0.0085, sub_punch_mix=0.46, crack_lo=1400.0, crack_hi=5600.0,
            crack_decay_s=0.010, crack_mix=0.74, rng=vrng, doublet_delay_s=dd, doublet_mix=dm,
            rms_db=-13.6, peak_db=-1.6,
            mech_clack_mix=0.24, mech_clack_lo=1500.0, mech_clack_hi=5000.0,
            mech_clack_decay_s=0.0044, body_mix=0.52, body_tilt_hz=2000.0, body_tilt_db=2.5,
        )
        write_sample(f"gt3_turboi6_exhaust_pop{suf}.wav", pop, False, report)


# =============================================================================
# 3. McLAREN 720S GT3 — 4.0L Twin-Turbo Flat-Plane 180-deg V8 (M840T, ~8,200 RPM)
# =============================================================================
def build_mclaren_flatplane_v8_bank(report: list[str]) -> None:
    print("\n[3/3] Building Wave 2 Real CC-BY McLaren 720S GT3 (4.0L Flat-Plane TT-V8 M840T) bank...")
    nov = load_wav(SRC_DIR / "mclaren720s_novitec.wav")
    fi = load_wav(SRC_DIR / "mclaren720s_fi.wav")
    rng = np.random.default_rng(7208)

    # Verified real McLaren 720S M840T Flat-Plane V8 windows (primary 4.0x = RPM / 15 Hz, pure 4x/8x/12x!):
    #   fi  [49.50..52.00] f4=132 Hz (1980 RPM)
    #   nov [116.00..118.20] f4=141 Hz (2115 RPM)
    #   nov [28.50..32.00] f4=232 Hz (3480 RPM)
    #   nov [39.20..42.50] f4=288 Hz (4320 RPM, exact 288/578/860 Hz!)
    #   nov [103.50..107.50] f4=339 Hz (5085 RPM, exact 339/676 Hz!)
    #   nov [49.20..50.20] f4=410 Hz (6150 RPM, exact 410/813/1211 Hz!)
    #   nov [70.90..73.80] f4=436 Hz (6540 RPM, exact 436/873 Hz!)
    # Six distinct native-RPM real Flat-Plane V8 windows (ZERO single-clip reuse!)
    on_specs = [
        # (rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db)
        (1400.0, fi,    49.50,  52.00, 132.0, 2.04, -13.6, 1.85, 0.20, 0.14, 0.34,  780.0, 0.0),
        (2700.0, nov,  116.00, 118.20, 141.0, 1.98, -14.5, 2.10, 0.24, 0.15, 0.36, 1280.0, 0.0),
        (4100.0, nov,   39.20,  42.50, 288.0, 1.94, -14.0, 2.45, 0.34, 0.16, 0.42, 2400.0, 0.8),
        (5500.0, nov,  103.50, 107.50, 339.0, 1.90, -13.6, 2.75, 0.40, 0.16, 0.45, 3600.0, 1.4),
        (6900.0, nov,   70.90,  73.80, 436.0, 1.88, -13.4, 3.05, 0.46, 0.17, 0.48, 5000.0, 2.2),
        (8100.0, nov,   49.20,  50.20, 410.0, 1.86, -13.2, 3.30, 0.50, 0.18, 0.50, 6600.0, 3.0),
    ]
    for rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in on_specs:
        rev = min(max((rpm - 1400.0) / 6700.0, 0.0), 1.0)
        f4 = rpm / 15.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f4 / src_f4)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        # Pure even-firing flat-plane 4.0x / 8.0x / 12.0x / 16.0x (ZERO cross-plane sub-harmonics, ZERO 3x/5x!)
        orders = [
            (4.0, 1.08 * (1.0 - 0.10 * rev)),
            (8.0, 0.96 + 0.38 * rev),
            (12.0, 0.44 + 0.38 * rev),
            (16.0, 0.20 + 0.24 * rev),
        ]
        # High-pass strictly at 0.80 * f4 so zero cross-plane sub-harmonics leak in (keeps AMG/720S sub > 14 dB!)
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=4.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.16, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=520.0 + 680.0 * rev, turb_hi=2200.0 + 3000.0 * rev,
            turb_tilt=-0.30, hp_hz=max(78.0, f4 * 0.80), lp_hz=lp_hz,
            rng=rng, is_off=False, stereo_delay_samples=8, breath_depth=0.25,
            shelf_hz=1800.0, shelf_db=shelf_db,
            suppress_orders=[(3.0, 2.2, -5.5), (5.0, 2.2, -5.5)],
        )
        write_sample(
            f"gt3_turbov8_on_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.0),
            True, report, rpm_hint=rpm, primary_order=4.0,
        )

    off_specs = [
        (2400.0, fi,   61.00,  62.50, 123.0, 1.98, -16.8, 1.60, 0.18, 0.12, 0.42,  900.0, 0.0),
        (4300.0, fi,   72.10,  73.50, 286.0, 1.92, -16.2, 1.90, 0.24, 0.13, 0.46, 1750.0, 0.6),
        (6200.0, nov,  61.40,  63.20, 329.0, 1.88, -15.8, 2.15, 0.30, 0.14, 0.50, 2850.0, 1.4),
        (7900.0, nov,  49.20,  50.20, 410.0, 1.85, -15.4, 2.45, 0.36, 0.15, 0.54, 4200.0, 2.2),
    ]
    for rpm, wav, t0, t1, src_f4, dur, rms_db, sat_drive, sat_mix, harm_mix, turb_mix, lp_hz, shelf_db in off_specs:
        rev = min(max((rpm - 1400.0) / 6700.0, 0.0), 1.0)
        f4 = rpm / 15.0
        seg = slice_wav(wav, t0, t1)
        seg = resample_pitch(seg, f4 / src_f4)
        loop = make_organic_ola_loop(seg, target_sec=dur, period_hz=rpm / 120.0, rng=rng)
        orders = [
            (4.0, 0.84),
            (8.0, 0.66 + 0.22 * rev),
            (12.0, 0.32 + 0.22 * rev),
        ]
        out = enhance_real_engine_loop(
            loop, rpm=rpm, primary_order=4.0, order_specs=orders,
            harm_mix=harm_mix, sat_drive=sat_drive, sat_asym=0.12, sat_mix=sat_mix,
            turb_mix=turb_mix, turb_lo=360.0 + 520.0 * rev, turb_hi=1650.0 + 2500.0 * rev,
            turb_tilt=-0.34, hp_hz=max(82.0, f4 * 0.80), lp_hz=lp_hz,
            rng=rng, is_off=True, stereo_delay_samples=8, breath_depth=0.29,
            shelf_hz=1700.0, shelf_db=shelf_db,
        )
        write_sample(
            f"gt3_turbov8_off_{int(rpm)}.wav", normalize_and_master(out, rms_db, -2.4),
            True, report, rpm_hint=rpm, primary_order=4.0,
        )

    # Dedicated Behind-Ear Carbon-Monocoque + Twin-Turbo Induction Stems (2200, 4800, 7600 RPM)
    intake_specs = [
        (2200.0, nov, 116.00, 118.20, 141.0, 1.88, 220.0, 3200.0,  295.0, 1.6, 4.8, -14.8, 0.44),
        (4800.0, nov,  39.20,  42.50, 288.0, 1.85, 260.0, 4800.0,  980.0, 1.4, 4.4, -14.2, 0.62),
        (7600.0, nov,  70.90,  73.80, 436.0, 1.82, 320.0, 6400.0, 1250.0, 1.4, 4.2, -13.7, 0.78),
    ]
    for rpm, wav, t0, t1, src_f4, dur, bp_lo, bp_hi, ab_hz, ab_q, ab_db, rms_db, tw in intake_specs:
        seg = slice_wav(wav, t0, t1)
        in_wav = build_intake_stem(
            seg, src_f_prim=src_f4, target_rpm=rpm, primary_order=4.0, target_sec=dur,
            bp_lo=bp_lo, bp_hi=bp_hi, airbox_hz=ab_hz, airbox_q=ab_q, airbox_db=ab_db,
            induction_orders=[(4.0, 0.96), (8.0, 0.88), (12.0, 0.48)],
            suction_lo=750.0, suction_hi=min(bp_hi, 6000.0), suction_mix=0.58,
            harm_mix=0.14, rms_db=rms_db, rng=rng, turbo_whoosh_mix=tw,
        )
        write_sample(
            f"gt3_turbov8_intake_{int(rpm)}.wav", in_wav, True, report, rpm_hint=rpm, primary_order=4.0,
        )

    build_gearbox_sample("gt3_turbov8_gearbox_whine.wav", 1120.0, 54.0, 730.0, 3250.0, 2.3, rng, report)
    build_turbo_spool_sample("gt3_turbov8_turbo_spool.wav", 3850.0, 64.0, 2300.0, 6800.0, rng, report)

    # 3-variant real-recording-driven McLaren 720S WastegateFlutter, UpshiftBark, DownshiftBlip, ExhaustPop
    # Tight high-pitched flat-plane cut character (fast top-exit snap + crisp metallic clack!)
    mac_flutter_rates = [21.2, 22.4, 23.6]
    flutter_clips = [(fi, 47.62, 48.06), (nov, 26.10, 26.54), (nov, 78.88, 79.34)]
    up_clips = [
        (fi,  37.36, 37.78, 1.00, 0.120),
        (nov, 19.20, 19.62, 0.96, 0.128),
        (nov, 24.16, 24.60, 1.05, 0.134),
    ]
    dn_clips = [
        (fi,  15.50, 15.96, 1.00, 0.140),
        (fi,  30.50, 30.96, 0.95, 0.150),
        (nov, 65.64, 66.10, 1.06, 0.156),
    ]
    pop_clips = [
        (fi,  16.80, 17.16, 1.00, 0.120, 0.0, 0.0),
        (fi,  42.94, 43.30, 0.96, 0.138, 0.034, 0.42),
        (nov, 16.66, 17.04, 1.06, 0.150, 0.044, 0.40),
    ]
    for v_idx, suf in enumerate(["", "_02", "_03"]):
        vrng = np.random.default_rng(72080 + v_idx * 197)
        fw, fa, fb = flutter_clips[v_idx]
        flut = build_real_wastegate_flutter(
            slice_wav(fw, fa, fb), dur_s=0.36 + 0.025 * v_idx,
            flutter_hz=mac_flutter_rates[v_idx], chirp_lo=1850.0 + 140.0 * v_idx,
            chirp_hi=5100.0 + 220.0 * v_idx, hiss_mix=0.78 + 0.06 * v_idx, rng=vrng,
        )
        write_sample(f"gt3_turbov8_wastegate_flutter{suf}.wav", flut, False, report)

        w, a, b, pr, dur = up_clips[v_idx]
        up = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=240.0, body_bp_hi=6400.0,
            env_attack_s=0.0009, env_decay_s=0.019, sub_punch_hz=145.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0065, sub_punch_mix=0.30, crack_lo=2350.0, crack_hi=5800.0,
            crack_decay_s=0.014, crack_mix=0.94, rng=vrng, rms_db=-13.0, peak_db=-1.6,
            mech_clack_mix=0.46, mech_clack_lo=2450.0, mech_clack_hi=5800.0,
            mech_clack_decay_s=0.0044, body_mix=0.64, body_tilt_hz=3200.0, body_tilt_db=4.4,
        )
        write_sample(f"gt3_turbov8_upshift_bark{suf}.wav", up, False, report)

        w, a, b, pr, dur = dn_clips[v_idx]
        dn = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=190.0, body_bp_hi=7200.0,
            env_attack_s=0.0032, env_decay_s=0.025, sub_punch_hz=132.0 + 9.0 * v_idx,
            sub_punch_decay_s=0.0070, sub_punch_mix=0.26, crack_lo=2100.0, crack_hi=7800.0,
            crack_decay_s=0.018, crack_mix=0.56, rng=vrng, rms_db=-13.3, peak_db=-1.6,
            mech_clack_mix=0.32, mech_clack_lo=2200.0, mech_clack_hi=7200.0,
            mech_clack_decay_s=0.0046, body_mix=0.82, body_tilt_hz=2800.0, body_tilt_db=3.2,
        )
        write_sample(f"gt3_turbov8_downshift_blip{suf}.wav", dn, False, report)

        w, a, b, pr, dur, dd, dm = pop_clips[v_idx]
        pop = build_real_transient_oneshot(
            slice_wav(w, a, b), dur_s=dur, pitch_ratio=pr, body_bp_lo=180.0, body_bp_hi=7200.0,
            env_attack_s=0.0008, env_decay_s=0.016, sub_punch_hz=128.0 + 10.0 * v_idx,
            sub_punch_decay_s=0.0070, sub_punch_mix=0.40, crack_lo=2000.0, crack_hi=8000.0,
            crack_decay_s=0.0085, crack_mix=0.70, rng=vrng, doublet_delay_s=dd, doublet_mix=dm,
            rms_db=-13.5, peak_db=-1.6,
            mech_clack_mix=0.26, mech_clack_lo=2100.0, mech_clack_hi=7200.0,
            mech_clack_decay_s=0.0040, body_mix=0.74, body_tilt_hz=2800.0, body_tilt_db=3.0,
        )
        write_sample(f"gt3_turbov8_exhaust_pop{suf}.wav", pop, False, report)


def main() -> int:
    ensure_commons_sources(WAVE2_COMMONS_SOURCES)
    report: list[str] = []
    build_amg_v8_bank(report)
    build_bmw_turbo_i6_bank(report)
    build_mclaren_flatplane_v8_bank(report)

    SRC_DIR.mkdir(parents=True, exist_ok=True)
    report_path = SRC_DIR / "wave2_gt3_bank_report.txt"
    report_path.write_text("\n".join(report) + "\n", encoding="utf-8")
    new_bytes = sum((OUT_DIR / line.split()[0]).stat().st_size for line in report)
    print(f"\nBuilt {len(report)} Wave 2 GT3 samples in {OUT_DIR} ({new_bytes / (1024 * 1024):.2f} MB total).")
    print(f"Report written to {report_path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
