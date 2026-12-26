#!/usr/bin/env python3
"""AI 2.0 Root-Cause Diagnostic & Telemetry Analysis Tool (Read-Only).

Analyzes 60 Hz Silverstone or Spa-Francorchamps captures in Saved/AI2Diag/
(or Saved/AI2Diag_Spa/ with --track Spa) for:
  Issue 1A: Corner-entry / mid-corner downshift jerk (physics drivetrain/clutch/
            brake-priority vs AI throttle/brake chatter).
  Issue 1B: Corner-by-corner apex speed & lateral-G utilization vs GT3
            physical envelope and real FIA GT3 benchmarks.
  Issue 2 : Multi-car lap gap decomposition, slipstream overtakes & 0-contact
            racecraft across 2-car, 4-car, and 8-car Spectate runs.

Python 3 standard library only. Run with:
  mise exec -- python Tools/AI2Diag.py
  mise exec -- python Tools/AI2Diag.py --track Spa
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
DIAG_ROOT = REPO_ROOT / "Saved" / "AI2Diag"
sys.path.insert(0, str(REPO_ROOT / "Tools"))

import SilverstoneCornerBench as bench  # noqa: E402

GRAVITY = 9.81
GT3_MASS_KG = 1300.0


@dataclass(frozen=True)
class SpaCornerSpec:
    name: str
    turn_label: str
    s_start: float
    s_end: float
    brake_lead_m: float
    real_min_kph_low: float
    real_min_kph_high: float


# Station windows match Tools/Track/Spa/BuildSpaSurvey.py & SpaSurvey.inl (7,004 m).
SPA_CORNERS: tuple[SpaCornerSpec, ...] = (
    SpaCornerSpec("La Source",    "T1",     235.0,  345.0, 140.0,  55.0,  72.0),
    SpaCornerSpec("Eau Rouge",    "T2",     782.0,  848.0,  40.0, 230.0, 250.0),
    SpaCornerSpec("Raidillon",    "T3",     852.0,  962.0,  20.0, 225.0, 248.0),
    SpaCornerSpec("RaidillonEx",  "T4",     968.0, 1085.0,  20.0, 220.0, 245.0),
    SpaCornerSpec("Les Combes1",  "T5",    2175.0, 2260.0, 190.0,  95.0, 118.0),
    SpaCornerSpec("Les Combes2",  "T6",    2275.0, 2360.0,  25.0, 100.0, 122.0),
    SpaCornerSpec("Malmedy",      "T7",    2400.0, 2520.0,  30.0, 130.0, 155.0),
    SpaCornerSpec("Bruxelles",    "T8",    2790.0, 2970.0, 150.0,  75.0,  95.0),
    SpaCornerSpec("No Name",      "T9",    3125.0, 3245.0,  80.0, 120.0, 145.0),
    SpaCornerSpec("Pouhon 1",     "T10",   3605.0, 3740.0, 110.0, 195.0, 220.0),
    SpaCornerSpec("Pouhon 2",     "T11",   3750.0, 3895.0,  25.0, 190.0, 215.0),
    SpaCornerSpec("Fagnes 1",     "T12",   4290.0, 4388.0, 140.0, 105.0, 125.0),
    SpaCornerSpec("Fagnes 2",     "T13",   4402.0, 4515.0,  25.0, 115.0, 138.0),
    SpaCornerSpec("Campus",       "T14",   4758.0, 4875.0, 120.0, 110.0, 135.0),
    SpaCornerSpec("Stavelot 2",   "T15",   4940.0, 5120.0,  35.0, 155.0, 185.0),
    SpaCornerSpec("Blanchimont1", "T16",   5688.0, 5862.0,  40.0, 240.0, 262.0),
    SpaCornerSpec("Blanchimont2", "T17",   5948.0, 6160.0,  40.0, 235.0, 258.0),
    SpaCornerSpec("Bus Stop 1",   "T18",   6620.0, 6686.0, 180.0,  55.0,  72.0),
    SpaCornerSpec("Bus Stop 2",   "T19",   6694.0, 6762.0,  20.0,  60.0,  78.0),
)

SPA_SECTORS: tuple[tuple[str, float, float], ...] = (
    ("SF-LaSource",    0.0,  400.0),
    ("Descent-ER-Rd", 400.0, 1100.0),
    ("Kemmel-Combes",1100.0, 2540.0),
    ("Brux-NoName",  2540.0, 3300.0),
    ("Pouhon",       3300.0, 3950.0),
    ("Fagnes-Stav",  3950.0, 5200.0),
    ("Blanchimont",  5200.0, 6300.0),
    ("BusStop-Fin",  6300.0, 7005.0),
)

ACTIVE_TRACK = "Silverstone"


def _f(row: dict[str, str], key: str, default: float = 0.0) -> float:
    val = row.get(key)
    if val is None or val == "":
        return default
    try:
        x = float(val)
        return x if math.isfinite(x) else default
    except ValueError:
        return default


def load_csv(path: Path) -> list[dict[str, str]]:
    if not path.exists():
        return []
    with path.open("r", encoding="utf-8", errors="replace", newline="") as f:
        return list(csv.DictReader(f))


def corner_for_station(s_m: float) -> str:
    corners = SPA_CORNERS if ACTIVE_TRACK == "Spa" else bench.CORNERS
    for c in corners:
        if (c.s_start - c.brake_lead_m) <= s_m <= (c.s_end + 25.0):
            return f"{c.name}({c.turn_label})"
    return f"Straight({s_m:.0f}m)"


def split_laps(rows: list[dict[str, str]], lap_key: str | None = None) -> list[list[dict[str, str]]]:
    if not rows:
        return []
    if lap_key and lap_key in rows[0]:
        by_lap: dict[int, list[dict[str, str]]] = {}
        for r in rows:
            idx = int(round(_f(r, lap_key, 0.0)))
            by_lap.setdefault(idx, []).append(r)
        return [by_lap[k] for k in sorted(by_lap)]
    # Infer laps by station wraparound (> 3000 m drop)
    laps: list[list[dict[str, str]]] = [[]]
    prev_s = _f(rows[0], "station_m", 0.0)
    for r in rows:
        s = _f(r, "station_m", 0.0)
        if prev_s - s > 3000.0 and len(laps[-1]) > 500:
            laps.append([])
        laps[-1].append(r)
        prev_s = s
    return laps


def compute_kinematics(rows: list[dict[str, str]]) -> list[dict[str, float]]:
    """Compute per-frame forward/lateral velocity, acceleration (kinematic & force-ledger),
    and longitudinal jerk (g/s) from power.csv rows."""
    out: list[dict[str, float]] = []
    n = len(rows)
    for i, r in enumerate(rows):
        t = _f(r, "time_s")
        dt = max(1e-4, _f(r, "dt_s", 1.0 / 60.0))
        vx = _f(r, "vx_mps")
        vy = _f(r, "vy_mps")
        yaw_rad = math.radians(_f(r, "yaw_deg"))
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
        v_fwd = vx * cy + vy * sy
        v_lat = -vx * sy + vy * cy
        speed_mps = math.hypot(vx, vy)
        yaw_rate_dps = _f(r, "yaw_rate_dps")
        yaw_rate_rad = math.radians(yaw_rate_dps)

        # Force-ledger forward & lateral accelerations (exact Chaos substepped forces)
        f_fwd = _f(r, "loop_force_fwd_N")
        f_right = _f(r, "loop_force_right_N")
        ax_force_g = (f_fwd / GT3_MASS_KG) / GRAVITY
        ay_force_g = (f_right / GT3_MASS_KG) / GRAVITY
        ay_yaw_g = (yaw_rate_rad * speed_mps) / GRAVITY

        rl_fx = _f(r, "rl_fx_N")
        rr_fx = _f(r, "rr_fx_N")
        fl_fx = _f(r, "fl_fx_N")
        fr_fx = _f(r, "fr_fx_N")
        rl_qy = _f(r, "rl_qy")
        rr_qy = _f(r, "rr_qy")

        out.append({
            "i": float(i),
            "time_s": t,
            "dt_s": dt,
            "station_m": _f(r, "station_m"),
            "speed_kph": speed_mps * 3.6,
            "v_fwd": v_fwd,
            "v_lat": v_lat,
            "vx": vx,
            "vy": vy,
            "yaw_rad": yaw_rad,
            "yaw_rate_dps": yaw_rate_dps,
            "body_slip_deg": _f(r, "body_slip_deg"),
            "throttle": _f(r, "throttle"),
            "brake": _f(r, "brake"),
            "brake_eff": _f(r, "brake_eff_pedal"),
            "front_deg": _f(r, "front_deg"),
            "gear": _f(r, "gear"),
            "rpm": _f(r, "front_rpm"),
            "eng_Nm": _f(r, "front_Nm"),
            "shift_cut": _f(r, "shift_cut", 1.0),
            "drive_N": _f(r, "drive_N"),
            "brake_N": _f(r, "brake_N"),
            "rl_fx": rl_fx,
            "rr_fx": rr_fx,
            "rear_fx": rl_fx + rr_fx,
            "front_fx": fl_fx + fr_fx,
            "total_fx": rl_fx + rr_fx + fl_fx + fr_fx,
            "rl_qy": rl_qy,
            "rr_qy": rr_qy,
            "max_rear_qy": max(abs(rl_qy), abs(rr_qy)),
            "rl_slip_deg": math.degrees(_f(r, "rl_slip_rad")),
            "rr_slip_deg": math.degrees(_f(r, "rr_slip_rad")),
            "rl_omega_slip": _f(r, "rl_omega_slip_ratio"),
            "rr_omega_slip": _f(r, "rr_omega_slip_ratio"),
            "abs_active": _f(r, "brake_abs_active"),
            "tc_active": _f(r, "assist_tc_active"),
            "esc_active": _f(r, "assist_esc_active"),
            "ax_force_g": ax_force_g,
            "ay_force_g": ay_force_g,
            "ay_yaw_g": ay_yaw_g,
            "ax_kin_g": 0.0,
            "jx_force_gps": 0.0,
            "jx_kin_gps": 0.0,
        })

    for i in range(n):
        if i > 0:
            dt = max(1e-4, out[i]["time_s"] - out[i - 1]["time_s"])
            dvx = (out[i]["vx"] - out[i - 1]["vx"]) / dt
            dvy = (out[i]["vy"] - out[i - 1]["vy"]) / dt
            cy, sy = math.cos(out[i]["yaw_rad"]), math.sin(out[i]["yaw_rad"])
            # Body-frame longitudinal acceleration (excludes centripetal term!)
            out[i]["ax_kin_g"] = (dvx * cy + dvy * sy) / GRAVITY
            out[i]["jx_force_gps"] = (out[i]["ax_force_g"] - out[i - 1]["ax_force_g"]) / dt
            out[i]["jx_kin_gps"] = (out[i]["ax_kin_g"] - out[i - 1]["ax_kin_g"]) / dt
    return out


def analyze_downshifts(name: str, pwr_path: Path, tel_path: Path | None = None) -> None:
    print(f"\n{'='*92}")
    print(f"ISSUE 1A: DOWNSHIFT JERK & PEDAL CHATTER ANALYSIS — {name}")
    print(f"{'='*92}")
    pwr_rows = load_csv(pwr_path)
    if not pwr_rows:
        print(f"  [MISSING] {pwr_path}")
        return
    laps = split_laps(pwr_rows)
    lap_idx = 1 if len(laps) >= 2 and len(laps[1]) > 1000 else 0
    lap_rows = laps[lap_idx]
    kin = compute_kinematics(lap_rows)

    # Also load telemetry.csv if available for target_kph & offset_m
    tel_by_t: dict[int, dict[str, str]] = {}
    if tel_path and tel_path.exists():
        tel_rows = load_csv(tel_path)
        for tr in tel_rows:
            tel_by_t[int(round(_f(tr, "time_s") * 60.0))] = tr

    # Detect all downshifts and upshifts
    downshifts: list[int] = []
    upshifts: list[int] = []
    for i in range(2, len(kin) - 2):
        g_prev = int(round(kin[i - 1]["gear"]))
        g_cur = int(round(kin[i]["gear"]))
        if g_cur < g_prev and g_cur >= 1:
            downshifts.append(i)
        elif g_cur > g_prev and g_prev >= 1:
            upshifts.append(i)

    # Compare jerk distributions: downshift windows vs upshift windows vs non-shift braking vs non-shift cornering
    ds_mask = [False] * len(kin)
    us_mask = [False] * len(kin)
    for idx in downshifts:
        for k in range(max(0, idx - 6), min(len(kin), idx + 12)):
            ds_mask[k] = True
    for idx in upshifts:
        for k in range(max(0, idx - 4), min(len(kin), idx + 8)):
            us_mask[k] = True

    def stats(vals: list[float]) -> tuple[float, float, float]:
        if not vals:
            return 0.0, 0.0, 0.0
        s = sorted(vals)
        p95 = s[min(len(s) - 1, int(0.95 * len(s)))]
        return sum(s) / len(s), p95, s[-1]

    ds_j = [abs(kin[i]["jx_force_gps"]) for i in range(2, len(kin)) if ds_mask[i]]
    us_j = [abs(kin[i]["jx_force_gps"]) for i in range(2, len(kin)) if us_mask[i] and not ds_mask[i]]
    brk_no_shift_j = [
        abs(kin[i]["jx_force_gps"])
        for i in range(2, len(kin))
        if not ds_mask[i] and not us_mask[i] and kin[i]["brake"] > 0.05
    ]
    all_no_shift_j = [
        abs(kin[i]["jx_force_gps"])
        for i in range(2, len(kin))
        if not ds_mask[i] and not us_mask[i]
    ]
    ds_jk = [abs(kin[i]["jx_kin_gps"]) for i in range(2, len(kin)) if ds_mask[i]]
    brk_no_shift_jk = [
        abs(kin[i]["jx_kin_gps"])
        for i in range(2, len(kin))
        if not ds_mask[i] and not us_mask[i] and kin[i]["brake"] > 0.05
    ]

    print(f"Lap {lap_idx + 1} samples={len(kin)}, downshifts={len(downshifts)}, upshifts={len(upshifts)}")
    print("Longitudinal Jerk |da_x/dt| (g/s) [Force-Ledger | Kinematic]:")
    print(f"  Downshift window [-100,+200ms] : mean={stats(ds_j)[0]:5.2f}  p95={stats(ds_j)[1]:5.2f}  max={stats(ds_j)[2]:6.2f} g/s  | kin p95={stats(ds_jk)[1]:5.2f} max={stats(ds_jk)[2]:6.2f}")
    print(f"  Upshift window   [-67,+133ms]  : mean={stats(us_j)[0]:5.2f}  p95={stats(us_j)[1]:5.2f}  max={stats(us_j)[2]:6.2f} g/s")
    print(f"  Braking (no shift)             : mean={stats(brk_no_shift_j)[0]:5.2f}  p95={stats(brk_no_shift_j)[1]:5.2f}  max={stats(brk_no_shift_j)[2]:6.2f} g/s  | kin p95={stats(brk_no_shift_jk)[1]:5.2f} max={stats(brk_no_shift_jk)[2]:6.2f}")
    print(f"  All non-shift frames           : mean={stats(all_no_shift_j)[0]:5.2f}  p95={stats(all_no_shift_j)[1]:5.2f}  max={stats(all_no_shift_j)[2]:6.2f} g/s")

    # Binary brake-priority throttle cutoff events (throttle > 0.05 while brake crosses 0.02!)
    brake_cutoff_events = []
    for i in range(2, len(kin)):
        b_prev, b_cur = kin[i - 1]["brake"], kin[i]["brake"]
        th_cur = kin[i]["throttle"]
        if (b_prev > 0.02 and b_cur <= 0.02 and th_cur > 0.05) or (b_prev <= 0.02 and b_cur > 0.02 and kin[i - 1]["throttle"] > 0.05):
            # Measure max jerk within [i-1, i+4]
            jmax = max(abs(kin[k]["jx_force_gps"]) for k in range(max(1, i - 1), min(len(kin), i + 4)))
            brake_cutoff_events.append((i, kin[i]["station_m"], corner_for_station(kin[i]["station_m"]), b_prev, b_cur, th_cur, jmax))

    print(f"\nBinary Brake-Priority Cutoff Crossings (brake crosses 0.02 while throttle>0.05): {len(brake_cutoff_events)} events")
    if brake_cutoff_events:
        top_bc = sorted(brake_cutoff_events, key=lambda x: -x[6])[:6]
        for idx, s_m, cname, bp, bc, th, jmax in top_bc:
            print(f"  S={s_m:6.1f}m {cname:<18} brk {bp:.3f}->{bc:.3f} thr={th:.3f} peak|jx|={jmax:5.2f} g/s")

    # Pedal chatter count in braking/cornering zones
    brk_reversals = 0
    thr_reversals = 0
    for i in range(2, len(kin) - 1):
        if kin[i]["brake"] > 0.03 and kin[i]["brake"] < 0.85:
            d1 = kin[i]["brake"] - kin[i - 1]["brake"]
            d2 = kin[i + 1]["brake"] - kin[i]["brake"]
            if d1 * d2 < -1e-4:
                brk_reversals += 1
        if kin[i]["throttle"] > 0.03 and kin[i]["throttle"] < 0.95 and abs(kin[i]["ay_yaw_g"]) > 0.5:
            d1 = kin[i]["throttle"] - kin[i - 1]["throttle"]
            d2 = kin[i + 1]["throttle"] - kin[i]["throttle"]
            if d1 * d2 < -1e-4:
                thr_reversals += 1
    print(f"Mid-corner pedal direction reversals (chatter): brake={brk_reversals}, throttle={thr_reversals}")

    # Per-downshift event table
    print("\nEvery Lap-2 Downshift Event:")
    print(
        f"{'Corner':<17} {'S(m)':>6} {'Gear':>4} {'V(kph)':>6} {'Brk':>4} {'Thr':>4} "
        f"{'|ay|g':>5} {'|Qy|':>4} {'RPM0->1':>11} {'FxPre->Blip->Eng(kN)':>22} "
        f"{'dAx(g)':>6} {'Pk|Jx|':>6} {'dYaw':>5} {'ABS':>3}"
    )
    events = []
    for idx in downshifts:
        lo = max(0, idx - 6)
        hi = min(len(kin), idx + 10)
        pre = kin[max(0, idx - 5)]
        # Blip phase is typically [idx-5 .. idx-1] before Gear decrements at idx
        blip_win = kin[max(0, idx - 5):idx]
        eng_win = kin[idx:min(len(kin), idx + 8)]
        full_win = kin[lo:hi]

        fx_pre = pre["rear_fx"] / 1000.0
        fx_blip_max = max(x["rear_fx"] for x in blip_win) / 1000.0 if blip_win else fx_pre
        fx_eng_min = min(x["rear_fx"] for x in eng_win) / 1000.0 if eng_win else fx_pre
        ax_swing = max(x["ax_force_g"] for x in full_win) - min(x["ax_force_g"] for x in full_win)
        pk_jx = max(abs(x["jx_force_gps"]) for x in full_win)
        pk_jxk = max(abs(x["jx_kin_gps"]) for x in full_win)
        yaw_vals = [x["yaw_rate_dps"] for x in full_win]
        dyaw = max(yaw_vals) - min(yaw_vals)
        rpm0 = pre["rpm"]
        rpm1 = kin[idx]["rpm"]
        cur = kin[idx]
        cname = corner_for_station(cur["station_m"])
        abs_on = 1 if any(x["abs_active"] > 0.5 for x in full_win) else 0
        g_str = f"{int(kin[idx-1]['gear'])}->{int(cur['gear'])}"
        print(
            f"{cname:<17} {cur['station_m']:6.1f} {g_str:>4} {cur['speed_kph']:6.1f} "
            f"{cur['brake']:4.2f} {cur['throttle']:4.2f} {abs(cur['ay_yaw_g']):5.2f} {cur['max_rear_qy']:4.2f} "
            f"{rpm0:5.0f}->{rpm1:5.0f} {fx_pre:6.2f}->{fx_blip_max:6.2f}->{fx_eng_min:6.2f} "
            f"{ax_swing:6.2f} {pk_jx:6.1f} {dyaw:5.1f} {abs_on:3d}"
        )
        events.append((pk_jx, pk_jxk, idx, cname, g_str, fx_pre, fx_blip_max, fx_eng_min, ax_swing))

    # Print detailed 60 Hz frame-by-frame trace for the top 3 highest-jerk downshifts
    top3 = sorted(events, key=lambda x: -x[0])[:3]
    for rank, (pk_jx, pk_jxk, idx, cname, g_str, *_rest) in enumerate(top3, 1):
        print(f"\n  --- Top #{rank} Downshift Frame Trace: {cname} {g_str} (peak |jx|={pk_jx:.1f} g/s, kin={pk_jxk:.1f} g/s) ---")
        print(f"  {'df':>3} {'t_s':>7} {'S_m':>6} {'G':>2} {'RPM':>5} {'ShCut':>5} {'Thr':>4} {'Brk':>4} {'V_kph':>6} {'RearFx':>7} {'FrontFx':>8} {'axF_g':>6} {'jxF':>6} {'ay_g':>5} {'Qy':>4} {'YawR':>6} {'ABS':>3}")
        for k in range(max(0, idx - 6), min(len(kin), idx + 10)):
            x = kin[k]
            mark = "*" if k == idx else " "
            print(
                f"  {k-idx:+3d}{mark}{x['time_s']:7.3f} {x['station_m']:6.1f} {int(x['gear']):2d} {x['rpm']:5.0f} "
                f"{x['shift_cut']:5.2f} {x['throttle']:4.2f} {x['brake']:4.2f} {x['speed_kph']:6.1f} "
                f"{x['rear_fx']:7.0f} {x['front_fx']:8.0f} {x['ax_force_g']:6.2f} {x['jx_force_gps']:6.1f} "
                f"{x['ay_yaw_g']:5.2f} {x['max_rear_qy']:4.2f} {x['yaw_rate_dps']:6.1f} {int(x['abs_active']):3d}"
            )


def analyze_corner_potential(med_dir: Path, high_dir: Path, apx_dir: Path | None = None, prec_dir: Path | None = None) -> None:
    print(f"\n{'='*92}")
    print("ISSUE 1B: CORNER SPEED POTENTIAL (MEDIUM vs HIGH vs STEP 10 PHYSICAL LIMIT vs REAL FIA GT3)")
    print(f"{'='*92}")
    results: dict[str, dict[str, Any]] = {}
    targets = [("Medium", med_dir), ("High", high_dir)]
    if apx_dir and (apx_dir / "power.csv").exists():
        targets.append(("ApxMed", apx_dir))
    if prec_dir and (prec_dir / "power.csv").exists():
        targets.append(("PrecMed", prec_dir))
    for tag, d in targets:
        pwr = d / "power.csv"
        if not pwr.exists():
            print(f"  [MISSING] {pwr}")
            continue
        rep = bench.analyze_capture(pwr, bench.DEFAULT_TRACK_INL, label=tag)
        results[tag] = rep
        tel_path = d / "telemetry.csv"
        if tel_path.exists():
            tel_rows = load_csv(tel_path)
            laps = split_laps(tel_rows, lap_key="lap")
            results[tag]["_tel_lap2"] = laps[1] if len(laps) >= 2 else (laps[0] if laps else [])
        else:
            results[tag]["_tel_lap2"] = []
        pwr_rows = load_csv(pwr)
        plaps = split_laps(pwr_rows)
        results[tag]["_pwr_lap2"] = plaps[1] if len(plaps) >= 2 else (plaps[0] if plaps else [])

    if not results:
        return

    for tag, rep in results.items():
        tt = rep.get("tire_thermal", {})
        print(
            f"  {tag:<7}: Lap2={rep['flying_lap_time_s']:.3f}s (vs real GT3 qual 116.60s: +{rep['flying_lap_time_s']-116.602:.2f}s, "
            f"vs race 118.7s: +{rep['flying_lap_time_s']-118.7:.2f}s), "
            f"peakKph={rep['flying_lap_max_kph']:.1f}, peakLatG={rep['flying_lap_peak_lat_g']:.2f}g, peakBrakeG={rep['flying_lap_peak_brake_g']:.2f}g, "
            f"treadEnd={tt.get('fl_tread_end_c') or 0:.1f}C, muEnd={tt.get('fl_mu_scale_end') or 0:.3f}"
        )

    med_c = {c["corner"]: c for c in results.get("Medium", {}).get("corners", [])}
    hi_c = {c["corner"]: c for c in results.get("High", {}).get("corners", [])}
    apx_c = {c["corner"]: c for c in results.get("ApxMed", {}).get("corners", [])}
    prec_c = {c["corner"]: c for c in results.get("PrecMed", {}).get("corners", [])}

    def corner_tel_stats(lap_rows: list[dict[str, str]], s0: float, s1: float) -> tuple[float, float, float, float]:
        sub = [r for r in lap_rows if s0 <= _f(r, "station_m") <= s1]
        if not sub:
            return 0.0, 0.0, 0.0, 0.0
        min_tgt = min(_f(r, "target_kph") for r in sub)
        min_act = min(_f(r, "speed_kph") for r in sub)
        max_off = max(abs(_f(r, "offset_m")) for r in sub)
        max_slip = max(abs(_f(r, "peak_abs_slip_deg")) for r in sub)
        return min_tgt, min_act, max_off, max_slip

    def sector_time(pwr_rows: list[dict[str, str]], s0: float, s1: float) -> float:
        sub = [r for r in pwr_rows if s0 <= _f(r, "station_m") <= s1]
        if len(sub) < 2:
            return 0.0
        return _f(sub[-1], "time_s") - _f(sub[0], "time_s")

    print("\nCorner-by-Corner Speed, Path Radius & Lateral-G Gap (Lap 2):")
    print(
        f"{'Corner':<11} {'R_act':>5} {'MedV':>5} {'MedTgt':>6} {'HiV':>5} {'HiTgt':>6} "
        f"{'PhysLim':>7} {'RealGT3':>9} {'MedG':>5} {'HiG':>5} {'PhysG':>5} {'Hi-Med':>6} {'dt(Hi-M)':>8}"
    )
    total_med_time_left = 0.0
    total_hi_time_left = 0.0
    med_pwr = results.get("Medium", {}).get("_pwr_lap2", [])
    hi_pwr = results.get("High", {}).get("_pwr_lap2", [])
    apx_pwr = results.get("ApxMed", {}).get("_pwr_lap2", [])
    prec_pwr = results.get("PrecMed", {}).get("_pwr_lap2", [])

    for spec in bench.CORNERS:
        mc = med_c.get(spec.name, {})
        hc = hi_c.get(spec.name, {})
        med_v = mc.get("min_kph", 0.0)
        hi_v = hc.get("min_kph", 0.0)
        med_g = mc.get("peak_lat_g", 0.0)
        hi_g = hc.get("peak_lat_g", 0.0)
        r_act = hc.get("path_radius_m", mc.get("path_radius_m", 0.0))
        phys_v = hc.get("car_phys_limit_kph", mc.get("car_phys_limit_kph", 0.0))
        phys_g = hc.get("car_phys_limit_g", mc.get("car_phys_limit_g", 0.0))
        med_tgt, _, med_off, med_slip = corner_tel_stats(results.get("Medium", {}).get("_tel_lap2", []), spec.s_start, spec.s_end)
        hi_tgt, _, hi_off, hi_slip = corner_tel_stats(results.get("High", {}).get("_tel_lap2", []), spec.s_start, spec.s_end)
        t_med = sector_time(med_pwr, spec.s_start - spec.brake_lead_m, spec.s_end + 30.0)
        t_hi = sector_time(hi_pwr, spec.s_start - spec.brake_lead_m, spec.s_end + 30.0)
        arc_m = spec.s_end - spec.s_start
        v_ref = min(phys_v, spec.real_min_kph_high)
        if med_v > 10.0 and v_ref > med_v:
            total_med_time_left += arc_m * (1.0 / (med_v / 3.6) - 1.0 / (v_ref / 3.6))
        if hi_v > 10.0 and v_ref > hi_v:
            total_hi_time_left += arc_m * (1.0 / (hi_v / 3.6) - 1.0 / (v_ref / 3.6))
        real_str = f"{spec.real_min_kph_low:.0f}-{spec.real_min_kph_high:.0f}"
        print(
            f"{spec.name:<11} {r_act:5.1f} {med_v:5.1f} {med_tgt:6.1f} {hi_v:5.1f} {hi_tgt:6.1f} "
            f"{phys_v:7.1f} {real_str:>9} {med_g:5.2f} {hi_g:5.2f} {phys_g:5.2f} {hi_v - med_v:+6.1f} {t_hi - t_med:+7.3f}s"
        )
    print(f"Estimated pure-corner-arc time left vs min(PhysLim, RealHigh): Medium ~{total_med_time_left:.2f}s, High ~{total_hi_time_left:.2f}s (plus braking & exit carry)")

    # Show where High loses time vs Medium (slip / overspeed / braking / tracking)
    if med_pwr and hi_pwr:
        print("\nHigh vs Medium Diagnostic Breakdown (Lap 2):")
        for tag, pwr_l, tel_l in [("Medium", med_pwr, results["Medium"]["_tel_lap2"]), ("High", hi_pwr, results["High"]["_tel_lap2"])]:
            abs_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "brake_abs_active") > 0.5) / max(1, len(pwr_l))
            tc_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "assist_tc_active") > 0.5) / max(1, len(pwr_l))
            esc_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "assist_esc_active") > 0.5) / max(1, len(pwr_l))
            brk_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "brake") > 0.05) / max(1, len(pwr_l))
            full_thr_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "throttle") > 0.95) / max(1, len(pwr_l))
            max_slip = max((abs(_f(r, "body_slip_deg")) for r in pwr_l), default=0.0)
            p95_slip = sorted(abs(_f(r, "body_slip_deg")) for r in pwr_l)[int(0.95 * len(pwr_l))]
            overspeed_pct = 100.0 * sum(1 for r in tel_l if _f(r, "speed_kph") > _f(r, "target_kph") + 3.0) / max(1, len(tel_l)) if tel_l else 0.0
            underspeed_pct = 100.0 * sum(1 for r in tel_l if _f(r, "speed_kph") < _f(r, "target_kph") - 5.0 and _f(r, "brake") < 0.05) / max(1, len(tel_l)) if tel_l else 0.0
            print(
                f"  {tag:<6}: FullThr={full_thr_pct:5.1f}% Brake={brk_pct:5.1f}% ABS={abs_pct:5.1f}% TC={tc_pct:5.1f}% ESC={esc_pct:5.1f}% "
                f"BodySlip p95/max={p95_slip:.1f}/{max_slip:.1f}deg OverTgt(>3kph)={overspeed_pct:.1f}% UnderTgt(>5kph)={underspeed_pct:.1f}%"
            )

    # Compare PrecisionPace vs ApexHunter clean air (Car 0 in mc2_default vs mc2_rev)
    if apx_pwr and prec_pwr:
        print("\nClean-Air Personality Pace Split (Medium: PrecisionPace Car0 vs ApexHunter Car0, Lap 2):")
        print(f"{'Corner':<11} {'PrecV':>6} {'ApxV':>6} {'PrecG':>6} {'ApxG':>6} {'dt(Prec-Apx)':>12}")
        cum_dt = 0.0
        # Split full track into 10 continuous sectors covering 0..5891m
        sectors = [
            ("Start-Abbey", 0, 380),
            ("Farm-Village", 380, 840),
            ("Loop-Aintree", 840, 1200),
            ("Wellington-Brk", 1200, 1960),
            ("Luffield-Wood", 1960, 2550),
            ("NatStr-Copse", 2550, 3150),
            ("Mag-Beck-Chap", 3150, 4180),
            ("Hangar-Stowe", 4180, 5080),
            ("Vale-Club-Fin", 5080, 5895),
        ]
        for sname, s0, s1 in sectors:
            tp = sector_time(prec_pwr, s0, s1)
            ta = sector_time(apx_pwr, s0, s1)
            dt_s = tp - ta
            cum_dt += dt_s
            p_sub = [r for r in prec_pwr if s0 <= _f(r, "station_m") <= s1]
            a_sub = [r for r in apx_pwr if s0 <= _f(r, "station_m") <= s1]
            pv = min((math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6 for r in p_sub), default=0.0)
            av = min((math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6 for r in a_sub), default=0.0)
            pg = max((abs(math.radians(_f(r, "yaw_rate_dps")) * math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) / GRAVITY) for r in p_sub), default=0.0)
            ag = max((abs(math.radians(_f(r, "yaw_rate_dps")) * math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) / GRAVITY) for r in a_sub), default=0.0)
            print(f"{sname:<14} {pv:6.1f} {av:6.1f} {pg:6.2f} {ag:6.2f} {dt_s:+11.3f}s")
        print(f"  Total sector sum Prec - Apx = {cum_dt:+.3f} s")


def parse_multicar_log(log_path: Path) -> dict[str, Any]:
    if not log_path.exists():
        return {}
    text = log_path.read_text(encoding="utf-8", errors="replace")
    laps: dict[str, list[float]] = {}
    # Car 0 logs "TOUR AI lap=1 time=138.482 s ..."
    for m in re.finditer(r"TOUR AI lap=(\d+) time=([\d.]+) s", text):
        laps.setdefault("CAR0", []).append(float(m.group(2)))
    # Participant cars log "TOUR AI[APX] lap=1 time=139.882 s ..."
    for m in re.finditer(r"TOUR AI\[([^\]]+)\] lap=(\d+) time=([\d.]+) s", text):
        laps.setdefault(m.group(1), []).append(float(m.group(3)))

    cars: list[dict[str, Any]] = []
    pat = re.compile(
        r"TOUR MULTI AI CAR\[(\d+)\] rank=(\d+) driver=(.+?) personality=(.+?) laps=(\d+) "
        r"last=([\d.]+)s best=([\d.]+)s maxKph=([\d.]+) maxErr=([\d.]+)m contactLoss=(\d+) "
        r"walls=(\d+) carContacts=(\d+) severe=(\d+) trailFrac=([\d.]+) trailShare=([\d.]+) "
        r"steerRms=([\d.]+) abbeyBrk=([-\d.]+)m brookBrk=([-\d.]+)m brookMin=([\d.]+) "
        r"stoweBrk=([-\d.]+)m stoweMin=([\d.]+) stoweExit=([\d.]+) rcActive=(\d+) "
        r"sideBySide=(\d+) overtake=(\d+) defend=(\d+) offComp=(\d+) maxRcOff=([\d.]+)m"
    )
    for m in pat.finditer(text):
        idx = int(m.group(1))
        cars.append({
            "car": idx,
            "rank": int(m.group(2)),
            "driver": m.group(3),
            "personality": m.group(4),
            "laps_done": int(m.group(5)),
            "last_s": float(m.group(6)),
            "best_s": float(m.group(7)),
            "max_kph": float(m.group(8)),
            "max_err_m": float(m.group(9)),
            "contacts_loss": int(m.group(10)),
            "walls": int(m.group(11)),
            "car_contacts": int(m.group(12)),
            "severe": int(m.group(13)),
            "trail_frac": float(m.group(14)),
            "trail_share": float(m.group(15)),
            "steer_rms": float(m.group(16)),
            "abbey_brk": float(m.group(17)),
            "brook_brk": float(m.group(18)),
            "brook_min": float(m.group(19)),
            "stowe_brk": float(m.group(20)),
            "stowe_min": float(m.group(21)),
            "stowe_exit": float(m.group(22)),
            "rc_active": int(m.group(23)),
            "side_by_side": int(m.group(24)),
            "overtake": int(m.group(25)),
            "defend": int(m.group(26)),
            "off_comp": int(m.group(27)),
            "max_rc_off": float(m.group(28)),
        })

    # Map participant lap lists by short code order from "TOUR RACE participant" lines
    short_codes: list[str] = ["CAR0"]
    for m in re.finditer(r"TOUR RACE participant car=(\d+) grid=P\d+ driver=(.+?) vehicle=", text):
        pass
    # Collect short codes in order of appearance in TOUR AI[...]
    seen_codes: list[str] = []
    for m in re.finditer(r"TOUR AI\[([^\]]+)\] lap=1 ", text):
        if m.group(1) not in seen_codes:
            seen_codes.append(m.group(1))
    all_codes = ["CAR0"] + seen_codes
    for c in cars:
        i = c["car"]
        code = all_codes[i] if i < len(all_codes) else ""
        c_laps = laps.get(code, [])
        c["lap1_s"] = c_laps[0] if len(c_laps) >= 1 else 0.0
        c["lap2_s"] = c_laps[1] if len(c_laps) >= 2 else c["last_s"]
        c["total_2lap_s"] = c["lap1_s"] + c["lap2_s"]

    status_m = re.search(r"TOUR MULTI AI (PASS|FAIL) cars=(\d+) goalLaps=(\d+) time=([\d.]+) s", text)
    return {
        "status": status_m.group(1) if status_m else "UNKNOWN",
        "cars": cars,
        "laps_raw": laps,
    }


def analyze_launch_stagger(pwr_path: Path) -> None:
    rows = load_csv(pwr_path)
    if not rows:
        return
    print("\nStanding-Start Kinematic Milestones (from Car 0 power.csv):")
    milestones = [8.0, 16.0, 24.0, 50.0, 100.0, 225.0]
    found = {}
    for r in rows[:2000]:
        s = _f(r, "station_m")
        t = _f(r, "time_s")
        v_kph = math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6
        for m in milestones:
            if m not in found and s >= m and s < 1000.0:
                found[m] = (t, v_kph)
    for m in milestones:
        if m in found:
            print(f"  S={m:5.1f}m : t={found[m][0]:6.3f}s, V={found[m][1]:5.1f} km/h")
    # Also finish-line speed at end of Lap 1
    laps = split_laps(rows)
    if laps:
        end_r = laps[0][-1]
        v_end = math.hypot(_f(end_r, "vx_mps"), _f(end_r, "vy_mps"))
        print(f"  Lap 1 finish-line speed = {v_end*3.6:.1f} km/h ({v_end:.2f} m/s) -> pure 8.0m grid stagger time = {8.0/max(1.0, v_end):.3f} s (24m P4 = {24.0/max(1.0, v_end):.3f} s)")


def _spa_corner_metrics(pwr_rows: list[dict[str, str]], tel_rows: list[dict[str, str]]) -> dict[str, dict[str, float]]:
    out: dict[str, dict[str, float]] = {}
    for spec in SPA_CORNERS:
        sub = [r for r in pwr_rows if spec.s_start <= _f(r, "station_m") <= spec.s_end]
        tsub = [r for r in tel_rows if spec.s_start <= _f(r, "station_m") <= spec.s_end]
        if not sub:
            out[spec.name] = {"min_kph": 0.0, "max_kph": 0.0, "peak_lat_g": 0.0, "min_tgt": 0.0, "max_off": 0.0, "min_thr": 0.0, "max_brk": 0.0}
            continue
        speeds = [math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6 for r in sub]
        lat_gs = [abs(math.radians(_f(r, "yaw_rate_dps")) * (math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps"))) / GRAVITY) for r in sub]
        min_tgt = min((_f(r, "target_kph") for r in tsub), default=0.0)
        max_off = max((abs(_f(r, "offset_m")) for r in tsub), default=0.0)
        min_thr = min(_f(r, "throttle") for r in sub)
        max_brk = max(_f(r, "brake") for r in sub)
        out[spec.name] = {
            "min_kph": min(speeds),
            "max_kph": max(speeds),
            "peak_lat_g": max(lat_gs),
            "min_tgt": min_tgt,
            "max_off": max_off,
            "min_thr": min_thr,
            "max_brk": max_brk,
        }
    return out


def analyze_spa_corners(diag_root: Path) -> None:
    print(f"\n{'='*96}")
    print("ISSUE 1B: SPA-FRANCORCHAMPS 19-CORNER BENCHMARK (HIGH vs MEDIUM vs LOW vs SU7 vs REAL FIA GT3)")
    print(f"{'='*96}")
    targets = [
        ("High", diag_root / "gt3_high"),
        ("Medium", diag_root / "gt3_med"),
        ("Low", diag_root / "gt3_low"),
        ("SU7Med", diag_root / "su7_med"),
    ]
    data: dict[str, dict[str, Any]] = {}
    for tag, d in targets:
        pwr = d / "power.csv"
        if not pwr.exists():
            print(f"  [MISSING] {pwr}")
            continue
        pwr_rows = load_csv(pwr)
        plaps = split_laps(pwr_rows)
        p2 = plaps[1] if len(plaps) >= 2 and len(plaps[1]) > 1000 else (plaps[0] if plaps else [])
        tel_path = d / "telemetry.csv"
        t2: list[dict[str, str]] = []
        if tel_path.exists():
            tlaps = split_laps(load_csv(tel_path), lap_key="lap")
            t2 = tlaps[1] if len(tlaps) >= 2 else (tlaps[0] if tlaps else [])
        lap2_s = (_f(p2[-1], "time_s") - _f(p2[0], "time_s")) if len(p2) >= 2 else 0.0
        peak_kph = max((math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6 for r in p2), default=0.0)
        kemmel_sub = [r for r in p2 if 1080.0 <= _f(r, "station_m") <= 2180.0]
        kemmel_kph = max((math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) * 3.6 for r in kemmel_sub), default=0.0)
        peak_lat_g = max((abs(math.radians(_f(r, "yaw_rate_dps")) * math.hypot(_f(r, "vx_mps"), _f(r, "vy_mps")) / GRAVITY) for r in p2), default=0.0)
        max_err = max((abs(_f(r, "offset_m")) for r in t2), default=0.0)
        contacts_loss = sum(1 for r in p2 if _f(r, "contacts", 4.0) < 3.5)
        data[tag] = {
            "pwr": p2,
            "tel": t2,
            "lap2_s": lap2_s,
            "peak_kph": peak_kph,
            "kemmel_kph": kemmel_kph,
            "peak_lat_g": peak_lat_g,
            "max_err": max_err,
            "contacts_loss": contacts_loss,
            "corners": _spa_corner_metrics(p2, t2),
        }
        print(
            f"  {tag:<7}: Lap2={lap2_s:7.3f}s (vs real GT3 24h 136-144s), "
            f"peakKph={peak_kph:5.1f}, Kemmel={kemmel_kph:5.1f}, peakLatG={peak_lat_g:.2f}g, "
            f"maxOff={max_err:.2f}m, contactLoss(L2)={contacts_loss}"
        )

    if "High" not in data and "Medium" not in data:
        return

    print("\n19-Corner Spa Speed, Target, Lateral-G & Off-Track Audit (Lap 2):")
    print(
        f"{'Corner':<13} {'Turn':<4} {'LowV':>5} {'MedV':>5} {'HiV':>5} {'HiTgt':>6} "
        f"{'RealGT3':>9} {'HiG':>5} {'HiThr':>5} {'HiBrk':>5} {'HiOff':>5} {'Hi-Med':>6}"
    )
    for spec in SPA_CORNERS:
        lc = data.get("Low", {}).get("corners", {}).get(spec.name, {})
        mc = data.get("Medium", {}).get("corners", {}).get(spec.name, {})
        hc = data.get("High", {}).get("corners", {}).get(spec.name, {})
        lv = lc.get("min_kph", 0.0)
        mv = mc.get("min_kph", 0.0)
        hv = hc.get("min_kph", 0.0)
        htgt = hc.get("min_tgt", 0.0)
        hg = hc.get("peak_lat_g", 0.0)
        hthr = hc.get("min_thr", 0.0)
        hbrk = hc.get("max_brk", 0.0)
        hoff = hc.get("max_off", 0.0)
        real_str = f"{spec.real_min_kph_low:.0f}-{spec.real_min_kph_high:.0f}"
        print(
            f"{spec.name:<13} {spec.turn_label:<4} {lv:5.1f} {mv:5.1f} {hv:5.1f} {htgt:6.1f} "
            f"{real_str:>9} {hg:5.2f} {hthr:5.2f} {hbrk:5.2f} {hoff:5.2f} {hv - mv:+6.1f}"
        )

    print("\nSpa High vs Medium Diagnostic Breakdown (Lap 2):")
    for tag in ("Low", "Medium", "High", "SU7Med"):
        if tag not in data:
            continue
        pwr_l = data[tag]["pwr"]
        tel_l = data[tag]["tel"]
        if not pwr_l:
            continue
        abs_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "brake_abs_active") > 0.5) / len(pwr_l)
        tc_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "assist_tc_active") > 0.5) / len(pwr_l)
        esc_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "assist_esc_active") > 0.5) / len(pwr_l)
        brk_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "brake") > 0.05) / len(pwr_l)
        full_thr_pct = 100.0 * sum(1 for r in pwr_l if _f(r, "throttle") > 0.95) / len(pwr_l)
        slips = sorted(abs(_f(r, "body_slip_deg")) for r in pwr_l)
        p95_slip = slips[int(0.95 * len(slips))]
        max_slip = slips[-1]
        overspeed_pct = 100.0 * sum(1 for r in tel_l if _f(r, "speed_kph") > _f(r, "target_kph") + 3.0) / max(1, len(tel_l)) if tel_l else 0.0
        print(
            f"  {tag:<6}: FullThr={full_thr_pct:5.1f}% Brake={brk_pct:5.1f}% ABS={abs_pct:5.1f}% TC={tc_pct:5.1f}% ESC={esc_pct:5.1f}% "
            f"BodySlip p95/max={p95_slip:.1f}/{max_slip:.1f}deg OverTgt(>3kph)={overspeed_pct:.1f}%"
        )


def analyze_multicar(diag_root: Path = DIAG_ROOT) -> None:
    print(f"\n{'='*92}")
    print(f"ISSUE 2: MULTI-CAR 1-LAP GAP DECOMPOSITION ({ACTIVE_TRACK.upper()})")
    print(f"{'='*92}")
    cases = [
        ("mc2_default", "2-Car Default (Med: Prec P1 vs Apx P2)"),
        ("mc2_rev", "2-Car Reversed (Med: Apx P1 vs Prec P2)"),
        ("mc2_same_prec", "2-Car IDENTICAL (Med: Prec P1 vs Prec P2)"),
        ("mc2_same_apx", "2-Car IDENTICAL (Med: Apx P1 vs Apx P2)"),
        ("mc2_same_bal", "2-Car IDENTICAL (Med: Bal P1 vs Bal P2)"),
        ("mc2_high", "2-Car Default (High: Prec P1 vs Apx P2)"),
        ("mc2_high_rev", "2-Car Reversed (High: Apx P1 vs Prec P2)"),
        ("mc4_med", "4-Car Grid (Med: Prec/Apx/Apx2/Prec2)"),
        ("mc4_high", "4-Car Grid (High: Prec/Apx/Apx2/Prec2)"),
        ("mc8_med", "8-Car Grid (Med: Full Pack)"),
    ]
    # Also show Solo Lap 1 & Lap 2 baselines
    for solo_name in ["gt3_low", "gt3_med", "gt3_high", "su7_med"]:
        log = diag_root / solo_name / "run.log"
        if log.exists():
            txt = log.read_text(encoding="utf-8", errors="replace")
            ls = [float(m.group(2)) for m in re.finditer(r"TOUR AI lap=(\d+) time=([\d.]+) s", txt)]
            print(f"  Solo Baseline {solo_name:<10}: Lap1={ls[0] if len(ls)>0 else 0:.3f}s  Lap2={ls[1] if len(ls)>1 else 0:.3f}s")

    for folder, label in cases:
        log_path = diag_root / folder / "run.log"
        if not log_path.exists():
            continue
        res = parse_multicar_log(log_path)
        if not res or not res.get("cars"):
            print(f"\n  [{folder}] INCOMPLETE ({res.get('status', 'UNKNOWN')})")
            continue
        cars = res["cars"]
        p1_l1 = cars[0]["lap1_s"]
        p1_l2 = cars[0]["lap2_s"]
        print(f"\n  --- {label} [{res['status']}] ---")
        print(
            f"  {'Car':<3} {'Rk':>2} {'Personality':<15} {'Lap1(s)':>8} {'dL1(s)':>7} {'Lap2(s)':>8} {'dL2(s)':>7} "
            f"{'MaxKph':>6} {'MaxErr':>6} {'RC_act':>6} {'Pass':>5} {'Side':>4} {'OffCmp':>6} {'MaxOff':>6} {'CL':>2} {'W':>2} {'Cnt':>3}"
        )
        for c in cars:
            dl1 = c["lap1_s"] - p1_l1
            dl2 = c["lap2_s"] - p1_l2
            print(
                f"  C{c['car']:<2} P{c['rank']:<1} {c['personality']:<15} {c['lap1_s']:8.3f} {dl1:+7.3f} "
                f"{c['lap2_s']:8.3f} {dl2:+7.3f} {c['max_kph']:6.1f} {c['max_err_m']:5.2f}m "
                f"{c['rc_active']:6d} {c['overtake']:5d} {c['side_by_side']:4d} {c['off_comp']:6d} "
                f"{c['max_rc_off']:5.2f}m {c['contacts_loss']:2d} {c['walls']:2d} {c['car_contacts']:3d}"
            )

    analyze_launch_stagger(diag_root / "gt3_med" / "power.csv")


def main() -> int:
    global ACTIVE_TRACK
    parser = argparse.ArgumentParser(description="AI 2.0 Telemetry & Multi-Car Diagnostic Analyzer")
    parser.add_argument("--track", choices=("Silverstone", "Spa"), default="Silverstone",
                        help="Circuit to analyze (default: Silverstone)")
    parser.add_argument("--diag-root", type=Path, default=None,
                        help="Capture root directory (defaults to Saved/AI2Diag or Saved/AI2Diag_Spa)")
    args = parser.parse_args()

    ACTIVE_TRACK = args.track
    diag_root = args.diag_root or (REPO_ROOT / "Saved" / ("AI2Diag_Spa" if ACTIVE_TRACK == "Spa" else "AI2Diag"))

    analyze_downshifts(f"GT3 Medium (Solo, {ACTIVE_TRACK})", diag_root / "gt3_med" / "power.csv", diag_root / "gt3_med" / "telemetry.csv")
    analyze_downshifts(f"GT3 High (Solo, {ACTIVE_TRACK})", diag_root / "gt3_high" / "power.csv", diag_root / "gt3_high" / "telemetry.csv")
    if ACTIVE_TRACK == "Spa":
        analyze_spa_corners(diag_root)
    else:
        analyze_corner_potential(
            diag_root / "gt3_med",
            diag_root / "gt3_high",
            diag_root / "mc2_rev",
            diag_root / "mc2_default",
        )
    analyze_multicar(diag_root)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
