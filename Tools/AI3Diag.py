#!/usr/bin/env python3
"""AI 3.0 3-Circuit Headless R1-R8 Acceptance Harness (Silverstone GP, Spa-Francorchamps & Suzuka Circuit).

Runs strictly headless (-NullRHI -nosound -unattended -nosplash -nop4) captures
(ZERO visible windows or focus stealing) and evaluates all R1-R8 Milestone 3.0-C
acceptance criteria from Docs/AI/RFC-AI-3.0-Racecraft.md.

Python 3 standard library only. Usage:
  mise exec -- python Tools/AI3Diag.py --capture
  mise exec -- python Tools/AI3Diag.py --analyze
  mise exec -- python Tools/AI3Diag.py --capture --tracks Silverstone,Spa,Suzuka
"""

from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
PROJECT_PATH = REPO_ROOT / "UnrealTour.uproject"
DIAG_ROOT = REPO_ROOT / "Saved" / "AI3Diag"
DEFAULT_UE_ROOT = Path(os.environ.get("UE_ROOT", r"C:\Program Files\Epic Games\UE_5.9"))
UE_CMD = DEFAULT_UE_ROOT / "Engine" / "Binaries" / "Win64" / "UnrealEditor-Cmd.exe"

# Strict headless flags required by owner workstation policy (zero window popups).
HEADLESS_BASE_ARGS: list[str] = [
    "-NullRHI",
    "-nosound",
    "-unattended",
    "-nosplash",
    "-nop4",
    "-stdout",
]

TRACK_SPECS: dict[str, dict[str, Any]] = {
    "Silverstone": {
        "cli": "Silverstone",
        "dir": "silverstone",
        "label": "Silverstone GP",
        "max_edge_exc_limit_m": 1.35,
        "solo_high_max_lap_s": 127.5,
        "min_passes": 5,
        "min_sbs_sec": 12.0,
        "min_sbs_2s": 2,
        # Owner policy: occasional minor light racing rubs in aggressive 8-car packs are acceptable
        # (car-side count <= 12 == <= 6 light pair rubs across 3 laps) while strictly enforcing
        # severe==0, walls==0, contactLoss==0, and FIA violations==0.
        "max_light_rub_counts": 12,
    },
    "Spa": {
        "cli": "Spa",
        "dir": "spa",
        "label": "Spa-Francorchamps",
        "max_edge_exc_limit_m": 1.35,
        "solo_high_max_lap_s": 140.0,
        "min_passes": 6,
        "min_sbs_sec": 12.0,
        "min_sbs_2s": 2,
        "max_light_rub_counts": 12,
    },
    "Suzuka": {
        "cli": "Suzuka",
        "dir": "suzuka",
        "label": "Suzuka Circuit",
        "max_edge_exc_limit_m": 1.35,
        "solo_high_max_lap_s": 132.0,
        # Suzuka's narrow 12 m technical Esses/Degner/Spoon/130R layout limits pure passing zones
        # mainly to T1 and Casio Triangle in a 3-lap GT3 sprint; require >= 1 clean pass alongside
        # >= 2 distinct offensive plays, >= 10 s side-by-side, active defense >= 1.25 m, and 0 severe/walls/FIA.
        "min_passes": 1,
        "min_sbs_sec": 10.0,
        "min_sbs_2s": 2,
        "max_light_rub_counts": 12,
    },
}


@dataclass
class GateResult:
    gate: str
    passed: bool
    metric: str
    target: str
    detail: str = ""


def ensure_shared_ddc_env() -> dict[str, str]:
    env = os.environ.copy()
    if "UE-SharedDataCachePath" not in env and "LOCALAPPDATA" in env:
        ddc = Path(env["LOCALAPPDATA"]) / "UnrealTour" / "SharedDDC"
        ddc.mkdir(parents=True, exist_ok=True)
        env["UE-SharedDataCachePath"] = str(ddc)
    return env


def run_ue_headless(args: list[str], log_path: Path, label: str, timeout_s: int = 900) -> int:
    if not UE_CMD.exists():
        raise FileNotFoundError(f"UnrealEditor-Cmd.exe not found at {UE_CMD}")
    log_path.parent.mkdir(parents=True, exist_ok=True)
    if log_path.exists():
        log_path.unlink()

    cmd = [str(UE_CMD), str(PROJECT_PATH)] + HEADLESS_BASE_ARGS + args + [f"-abslog={log_path}"]
    t0 = time.monotonic()
    print(f"[AI3Diag] RUN  {label} ...", flush=True)
    proc = subprocess.run(
        cmd,
        cwd=str(REPO_ROOT),
        env=ensure_shared_ddc_env(),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        timeout=timeout_s,
        check=False,
    )
    elapsed = time.monotonic() - t0
    status = "OK" if proc.returncode == 0 else f"RC={proc.returncode}"
    print(f"[AI3Diag] DONE {label} [{status}] in {elapsed:.1f}s -> {log_path}", flush=True)
    return proc.returncode


def parse_unit_log(log_path: Path) -> dict[str, Any]:
    out: dict[str, Any] = {
        "exists": log_path.exists(),
        "passed": False,
        "perf_8car_ms": None,
        "spread": {},
        "line_family": {},
        "pressure_ok": False,
        "thermal_ok": False,
    }
    if not log_path.exists():
        return out

    txt = log_path.read_text(encoding="utf-8", errors="replace")
    out["passed"] = (
        "Test Completed. Result={Success}" in txt
        and "Path={UnrealTour.Drive.AI3Racecraft}" in txt
        and "Result={Fail}" not in txt
    )

    m_perf = re.search(r"TOUR AI3 PERF 8-car tick=([\d.]+) ms", txt)
    if m_perf:
        out["perf_8car_ms"] = float(m_perf.group(1))

    for m in re.finditer(
        r"TOUR AI3 ARCHETYPE SPREAD (\w+): 7-rival=([\d.]+)s \(([\d.]+)\.\.([\d.]+)s\) 8-car=([\d.]+)s \(([\d.]+)\.\.([\d.]+)s\)",
        txt,
    ):
        out["spread"][m.group(1)] = {
            "spread7_s": float(m.group(2)),
            "min7_s": float(m.group(3)),
            "max7_s": float(m.group(4)),
            "spread8_s": float(m.group(5)),
            "min8_s": float(m.group(6)),
            "max8_s": float(m.group(7)),
        }

    for m in re.finditer(
        r"TOUR AI3 LINE FAMILY (\w+): basisMax=([\d.]+)m basisMed=([\d.]+)m VvsU\(med=([\d.]+)m p75=([\d.]+)m max=([\d.]+)m\) legal=(\d+)",
        txt,
    ):
        out["line_family"][m.group(1)] = {
            "basis_max_m": float(m.group(2)),
            "basis_med_m": float(m.group(3)),
            "v_vs_u_med_m": float(m.group(4)),
            "v_vs_u_p75_m": float(m.group(5)),
            "v_vs_u_max_m": float(m.group(6)),
            "legal": int(m.group(7)) == 1,
        }

    out["pressure_ok"] = "TOUR AI3 PRESSURE:" in txt and out["passed"]
    out["thermal_ok"] = "TOUR AI3 THERMAL:" in txt and out["passed"]
    return out


def parse_solo_log(log_path: Path) -> dict[str, Any]:
    out: dict[str, Any] = {
        "exists": log_path.exists(),
        "passed": False,
        "laps": [],
        "max_error_m": 0.0,
        "max_edge_exc_m": None,
        "max_asphalt_exc_m": None,
        "contact_loss": 0,
    }
    if not log_path.exists():
        return out
    txt = log_path.read_text(encoding="utf-8", errors="replace")
    out["passed"] = "TOUR AI PASS" in txt
    for m in re.finditer(
        r"TOUR AI lap=(\d+) time=([\d.]+) s maxKph=([\d.]+) maxError=([\d.]+) m contactLoss=(\d+)"
        r"(?:[^\n]*?edgeExc=([+-]?[\d.]+) m asphaltExc=([+-]?[\d.]+) m)?",
        txt,
    ):
        edge_exc = float(m.group(6)) if m.group(6) is not None else None
        asphalt_exc = float(m.group(7)) if m.group(7) is not None else None
        out["laps"].append(
            {
                "lap": int(m.group(1)),
                "time_s": float(m.group(2)),
                "max_kph": float(m.group(3)),
                "max_error_m": float(m.group(4)),
                "edge_exc_m": edge_exc,
                "asphalt_exc_m": asphalt_exc,
                "contact_loss": int(m.group(5)),
            }
        )
        out["max_error_m"] = max(out["max_error_m"], float(m.group(4)))
        if edge_exc is not None:
            out["max_edge_exc_m"] = edge_exc if out["max_edge_exc_m"] is None else max(out["max_edge_exc_m"], edge_exc)
        if asphalt_exc is not None:
            out["max_asphalt_exc_m"] = asphalt_exc if out["max_asphalt_exc_m"] is None else max(out["max_asphalt_exc_m"], asphalt_exc)
        out["contact_loss"] = max(out["contact_loss"], int(m.group(5)))
    return out


def parse_multicar_log(log_path: Path) -> dict[str, Any]:
    out: dict[str, Any] = {
        "exists": log_path.exists(),
        "status": "MISSING",
        "cars": [],
        "ai3_cars": {},
        "summary": {},
        "total_time_s": 0.0,
    }
    if not log_path.exists():
        return out
    txt = log_path.read_text(encoding="utf-8", errors="replace")

    m_status = re.search(r"TOUR MULTI AI (PASS|FAIL) cars=(\d+) goalLaps=(\d+) time=([\d.]+) s", txt)
    if m_status:
        out["status"] = m_status.group(1)
        out["total_time_s"] = float(m_status.group(4))
    else:
        out["status"] = "INCOMPLETE"

    car_pat = re.compile(
        r"TOUR MULTI AI CAR\[(\d+)\] rank=(\d+) driver=(.+?) personality=(.+?) laps=(\d+) "
        r"last=([\d.]+)s best=([\d.]+)s maxKph=([\d.]+) maxErr=([\d.]+)m contactLoss=(\d+) "
        r"walls=(\d+) carContacts=(\d+) severe=(\d+)"
        r"(?:[^\n]*?edgeExc=([+-]?[\d.]+)m asphaltExc=([+-]?[\d.]+)m)?"
    )
    for m in car_pat.finditer(txt):
        out["cars"].append(
            {
                "car": int(m.group(1)),
                "rank": int(m.group(2)),
                "driver": m.group(3).strip(),
                "personality": m.group(4).strip(),
                "laps": int(m.group(5)),
                "last_s": float(m.group(6)),
                "best_s": float(m.group(7)),
                "max_kph": float(m.group(8)),
                "max_err_m": float(m.group(9)),
                "contact_loss": int(m.group(10)),
                "walls": int(m.group(11)),
                "car_contacts": int(m.group(12)),
                "severe": int(m.group(13)),
                "edge_exc_m": float(m.group(14)) if m.group(14) is not None else None,
                "asphalt_exc_m": float(m.group(15)) if m.group(15) is not None else None,
            }
        )

    ai3_pat = re.compile(
        r"TOUR MULTI AI3 CAR\[(\d+)\] arch=(.+?) vu=([-\d.]+) passes=(\d+) sbsSec=([\d.]+) sbs2s=(\d+) "
        r"defMax=([\d.]+)m defThr=(\d+) def125=(\d+) fiaViol=(\d+) "
        r"fiaBlk=\(mub:(\d+),2m:(\d+),dive:(\d+),3w:(\d+)\) "
        r"O=\((\d+),(\d+),(\d+),(\d+),(\d+),(\d+)\) D=\((\d+),(\d+),(\d+),(\d+)\) "
        r"dirtyEsc=(\d+) mistakes=(\d+) cleanAirMistakes=(\d+) peakP=([\d.]+) "
        r"flashF=([\d.]+) flashR=([\d.]+) treadF=([\d.]+) treadR=([\d.]+) thermMin=([\d.]+) thermSamp=(\d+)"
    )
    for m in ai3_pat.finditer(txt):
        cid = int(m.group(1))
        out["ai3_cars"][cid] = {
            "arch": m.group(2).strip(),
            "vu": float(m.group(3)),
            "passes": int(m.group(4)),
            "sbs_sec": float(m.group(5)),
            "sbs_2s": int(m.group(6)),
            "def_max_m": float(m.group(7)),
            "def_thr": int(m.group(8)),
            "def_125": int(m.group(9)),
            "fia_viol": int(m.group(10)),
            "fia_blk_mub": int(m.group(11)),
            "fia_blk_2m": int(m.group(12)),
            "fia_blk_dive": int(m.group(13)),
            "fia_blk_3w": int(m.group(14)),
            "O": [int(m.group(i)) for i in range(15, 21)],
            "D": [int(m.group(i)) for i in range(21, 25)],
            "dirty_esc": int(m.group(25)),
            "mistakes": int(m.group(26)),
            "clean_air_mistakes": int(m.group(27)),
            "peak_p": float(m.group(28)),
            "flash_f": float(m.group(29)),
            "flash_r": float(m.group(30)),
            "tread_f": float(m.group(31)),
            "tread_r": float(m.group(32)),
            "therm_min": float(m.group(33)),
            "therm_samp": int(m.group(34)),
        }

    sum_pat = re.compile(
        r"TOUR MULTI AI3 SUMMARY cars=(\d+) passes=(\d+) sbsSec=([\d.]+) sbs2s=(\d+) "
        r"medLatDiv=([\d.]+)m singleFile=([\d.]+) lineSpreadMax=([\d.]+)m lineSpreadMed=([\d.]+)m "
        r"mistakes=(\d+) cleanAirMistakes=(\d+) fiaViol=(\d+) maxFlashC=([\d.]+) "
        r"thermMin=([\d.]+) thermSamp=(\d+) aiTickAvgMs=([\d.]+) digest=(0x[0-9a-fA-F]+)"
    )
    m_sum = sum_pat.search(txt)
    if m_sum:
        out["summary"] = {
            "cars": int(m_sum.group(1)),
            "passes": int(m_sum.group(2)),
            "sbs_sec": float(m_sum.group(3)),
            "sbs_2s": int(m_sum.group(4)),
            "med_lat_div_m": float(m_sum.group(5)),
            "single_file": float(m_sum.group(6)),
            "line_spread_max_m": float(m_sum.group(7)),
            "line_spread_med_m": float(m_sum.group(8)),
            "mistakes": int(m_sum.group(9)),
            "clean_air_mistakes": int(m_sum.group(10)),
            "fia_viol": int(m_sum.group(11)),
            "max_flash_c": float(m_sum.group(12)),
            "therm_min": float(m_sum.group(13)),
            "therm_samp": int(m_sum.group(14)),
            "ai_tick_avg_ms": float(m_sum.group(15)),
            "digest": m_sum.group(16).lower(),
        }
    return out


def evaluate_track_gates(
    track: str,
    unit: dict[str, Any],
    solo: dict[str, Any],
    mc1: dict[str, Any],
    mc2: dict[str, Any],
) -> list[GateResult]:
    spec = TRACK_SPECS[track]
    gates: list[GateResult] = []
    s1 = mc1.get("summary", {})
    s2 = mc2.get("summary", {})
    cars = mc1.get("cars", [])
    ai3_cars = mc1.get("ai3_cars", {})

    # --- R1: Solo pace parity & tight 7-rival GT3 archetype spread (0.20-0.50 s/lap) ---
    solo_laps = solo.get("laps", [])
    flying_s = solo_laps[1]["time_s"] if len(solo_laps) >= 2 else (solo_laps[0]["time_s"] if solo_laps else 0.0)
    solo_edge_exc = solo.get("max_edge_exc_m")
    solo_edge_ok = (solo_edge_exc is not None and solo_edge_exc <= spec["max_edge_exc_limit_m"]) or (
        solo_edge_exc is None and solo.get("max_error_m", 99.0) < 6.00
    )
    solo_ok = (
        solo.get("passed", False)
        and flying_s > 60.0
        and flying_s <= spec["solo_high_max_lap_s"]
        and solo.get("contact_loss", 1) == 0
        and solo_edge_ok
    )
    sp = unit.get("spread", {}).get(track, {})
    spread7 = sp.get("spread7_s")
    spread_ok = spread7 is not None and (0.20 <= spread7 <= 0.50)
    gates.append(
        GateResult(
            gate="R1",
            passed=solo_ok and spread_ok,
            metric=f"solo={flying_s:.3f}s, 7-rival={spread7:.3f}s" if spread7 is not None else f"solo={flying_s:.3f}s, 7-rival=N/A",
            target=f"solo<={spec['solo_high_max_lap_s']:.0f}s PASS & spread in [0.20, 0.50]s",
            detail=(
                f"soloPass={solo.get('passed')} maxErr={solo.get('max_error_m', 0):.2f}m "
                f"edgeExc={solo_edge_exc:+.2f}m" if solo_edge_exc is not None
                else f"soloPass={solo.get('passed')} maxErr={solo.get('max_error_m', 0):.2f}m"
            ),
        )
    )

    # --- R2: V / Base / U cornering line family differentiation (>= 0.45 m) & pack spread ---
    lf = unit.get("line_family", {}).get(track, {})
    vu_p75 = lf.get("v_vs_u_p75_m", 0.0)
    vu_max = lf.get("v_vs_u_max_m", 0.0)
    med_lat = s1.get("med_lat_div_m", 0.0)
    single_file = s1.get("single_file", 1.0)
    r2_ok = (
        lf.get("legal", False)
        and vu_p75 >= 0.45
        and med_lat >= 0.45
        and single_file <= 0.78
    )
    gates.append(
        GateResult(
            gate="R2",
            passed=r2_ok,
            metric=f"VvsU(p75={vu_p75:.2f}m,max={vu_max:.2f}m), packMed={med_lat:.2f}m, singleFile={single_file*100:.1f}%",
            target="VvsU>=0.45m, packMed>=0.45m, singleFile<=78%",
        )
    )

    # --- R3: Multi-lap pack racing & repeatable clean overtakes / switchbacks ---
    passes = s1.get("passes", 0)
    off_totals = [sum(c["O"][i] for c in ai3_cars.values()) for i in range(6)] if ai3_cars else [0] * 6
    distinct_off = sum(1 for x in off_totals if x > 0)
    total_contacts = sum(c["car_contacts"] for c in cars)
    total_severe = sum(c["severe"] for c in cars)
    max_rubs = spec["max_light_rub_counts"]
    r3_ok = (
        passes >= spec["min_passes"]
        and distinct_off >= 2
        and total_severe == 0
        and total_contacts <= max_rubs
        and mc1.get("status") == "PASS"
    )
    gates.append(
        GateResult(
            gate="R3",
            passed=r3_ok,
            metric=f"passes={passes}, distinctOff={distinct_off}/6 O={tuple(off_totals)}, rubs={total_contacts}, severe={total_severe}",
            target=f"passes>={spec['min_passes']}, >=2 distinct O-plays, 0 severe (rubs<={max_rubs})",
        )
    )

    # --- R4: Active FIA-legal defense, 0 moving-under-braking violations & side-by-side ---
    def_totals = [sum(c["D"][i] for c in ai3_cars.values()) for i in range(4)] if ai3_cars else [0] * 4
    total_def_acts = sum(def_totals)
    max_def_shift = max((c["def_max_m"] for c in ai3_cars.values()), default=0.0)
    fia_viol = s1.get("fia_viol", 99)
    sbs_sec = s1.get("sbs_sec", 0.0)
    sbs_2s = s1.get("sbs_2s", 0)
    r4_ok = (
        total_def_acts >= 1
        and max_def_shift >= 1.25
        and fia_viol == 0
        and sbs_sec >= spec["min_sbs_sec"]
        and sbs_2s >= spec["min_sbs_2s"]
    )
    gates.append(
        GateResult(
            gate="R4",
            passed=r4_ok,
            metric=f"defActs={total_def_acts} D={tuple(def_totals)} maxShift={max_def_shift:.2f}m, fiaViol={fia_viol}, sbs={sbs_sec:.1f}s({sbs_2s}>=2s)",
            target=f"defShift>=1.25m, fiaViol=0, sbs>={spec['min_sbs_sec']:.0f}s & >={spec['min_sbs_2s']}x2s",
        )
    )

    # --- R5: Clean 2-Wide / 3-Wide Cornering & Lap 1 Start (0 Severe / Walls / ContactLoss; edge-relative gate) ---
    total_walls = sum(c["walls"] for c in cars)
    total_loss = sum(c["contact_loss"] for c in cars)
    worst_err = max((c["max_err_m"] for c in cars), default=99.0)
    edge_excs = [c["edge_exc_m"] for c in cars if c.get("edge_exc_m") is not None]
    worst_edge_exc = max(edge_excs) if edge_excs else None
    edge_ok = (worst_edge_exc is not None and worst_edge_exc <= spec["max_edge_exc_limit_m"]) or (
        worst_edge_exc is None and worst_err < 6.00
    )
    r5_ok = (
        mc1.get("status") == "PASS"
        and len(cars) == 8
        and total_contacts <= max_rubs
        and total_severe == 0
        and total_walls == 0
        and total_loss == 0
        and edge_ok
    )
    exc_str = f"edgeExc={worst_edge_exc:+.2f}m (ctr={worst_err:.2f}m)" if worst_edge_exc is not None else f"maxErr={worst_err:.2f}m"
    gates.append(
        GateResult(
            gate="R5",
            passed=r5_ok,
            metric=f"status={mc1.get('status')}, rubs={total_contacts}, severe={total_severe}, walls={total_walls}, loss={total_loss}, {exc_str}",
            target=f"PASS, rubs<={max_rubs}, 0/0/0 sev/wall/loss, edgeExc<={spec['max_edge_exc_limit_m']:.2f}m",
        )
    )

    # --- R6: Pressure-Gated Micro-Mistakes (0 Clean-Air on High; measurable in pack; 0 severe/walls) ---
    mistakes = s1.get("mistakes", 0)
    clean_air_mistakes = s1.get("clean_air_mistakes", -1)
    r6_ok = (
        unit.get("pressure_ok", False)
        and clean_air_mistakes == 0
        and mistakes >= 1
        and total_severe == 0
        and total_walls == 0
        and total_loss == 0
    )
    gates.append(
        GateResult(
            gate="R6",
            passed=r6_ok,
            metric=f"packMistakes={mistakes}, cleanAirMistakes={clean_air_mistakes}, unitOk={unit.get('pressure_ok')}",
            target="0 clean-air errors on High; >=1 bounded pack mistake",
        )
    )

    # --- R7: Step 13 3-Zone Tire Thermal & Wear Coupling ---
    max_flash = s1.get("max_flash_c", 0.0)
    therm_min = s1.get("therm_min", 1.0)
    therm_samp = s1.get("therm_samp", 0)
    dirty_esc = sum(c["dirty_esc"] for c in ai3_cars.values()) if ai3_cars else 0
    r7_ok = (
        unit.get("thermal_ok", False)
        and max_flash > 85.0
        and (therm_samp > 0 or therm_min < 0.9999)
    )
    gates.append(
        GateResult(
            gate="R7",
            passed=r7_ok,
            metric=f"maxFlash={max_flash:.1f}C, minScale={therm_min:.4f}, thermSamp={therm_samp}, dirtyEsc={dirty_esc}, unitOk={unit.get('thermal_ok')}",
            target="Live Step 13 flash>85C + measurable thermal response + unit PASS",
        )
    )

    # --- R8: Performance (<= 0.45 ms 8-car AI tick, 0 allocs) & Bit-Identical Determinism ---
    unit_ms = unit.get("perf_8car_ms")
    live_ms = s1.get("ai_tick_avg_ms")
    d1 = s1.get("digest", "")
    d2 = s2.get("digest", "")
    det_ok = bool(d1) and (d1 == d2) and (mc2.get("status") == "PASS")
    perf_ok = (
        unit.get("passed", False)
        and unit_ms is not None
        and unit_ms <= 0.45
        and live_ms is not None
        and live_ms <= 0.45
    )
    gates.append(
        GateResult(
            gate="R8",
            passed=perf_ok and det_ok,
            metric=f"liveTick={live_ms:.4f}ms, unitTick={unit_ms:.4f}ms, det={'MATCH' if det_ok else 'MISMATCH'}({d1[:10]}=={d2[:10]})"
            if (live_ms is not None and unit_ms is not None)
            else f"liveTick={live_ms}, unitTick={unit_ms}, det={det_ok}",
            target="<=0.45ms/tick, 0 allocs, bit-identical digest",
        )
    )

    return gates


def capture_suite(tracks: list[str], laps: int, det_laps: int, skip_existing: bool) -> None:
    DIAG_ROOT.mkdir(parents=True, exist_ok=True)

    # 1. Headless AI 3.0 Automation Unit Suite (R1 spread, R2 V/U, R6/R7 invariants, R8 perf/0-alloc).
    unit_log = DIAG_ROOT / "unit_ai3.log"
    if not (skip_existing and unit_log.exists()):
        run_ue_headless(
            [
                "-ExecCmds=Automation RunTests UnrealTour.Drive.AI3Racecraft;Quit",
                "-TestExit=Automation Test Queue Empty",
            ],
            unit_log,
            "Automation UnrealTour.Drive.AI3Racecraft",
            timeout_s=300,
        )

    # 2. Dual-circuit headless captures (Solo High + 8-Car Pack Run 1 + 8-Car Pack Run 2 Determinism).
    for track in tracks:
        spec = TRACK_SPECS[track]
        tdir = DIAG_ROOT / spec["dir"]
        tdir.mkdir(parents=True, exist_ok=True)
        track_arg = f"-TourTrack={spec['cli']}"

        solo_log = tdir / "solo_high.log"
        if not (skip_existing and solo_log.exists()):
            run_ue_headless(
                [
                    "-game",
                    track_arg,
                    "-TourAI",
                    "-TourCar=GT3",
                    "-TourAIDifficulty=high",
                    "-TourAILaps=2",
                    "-benchmark",
                    "-UseFixedTimeStep",
                    "-FPS=60",
                ],
                solo_log,
                f"{spec['label']} Solo High (2 laps)",
                timeout_s=600,
            )

        mc1_log = tdir / "mc8_high_r1.log"
        if not (skip_existing and mc1_log.exists()):
            run_ue_headless(
                [
                    "-game",
                    track_arg,
                    "-TourRaceMode=Spectate",
                    "-TourCar=GT3",
                    "-TourAICount=8",
                    "-TourAIDifficulty=high",
                    f"-TourAILaps={laps}",
                    "-benchmark",
                    "-UseFixedTimeStep",
                    "-FPS=60",
                ],
                mc1_log,
                f"{spec['label']} 8-Car GT3 High Run 1 ({laps} laps)",
                timeout_s=900,
            )

        mc2_log = tdir / "mc8_high_r2.log"
        if not (skip_existing and mc2_log.exists()):
            run_ue_headless(
                [
                    "-game",
                    track_arg,
                    "-TourRaceMode=Spectate",
                    "-TourCar=GT3",
                    "-TourAICount=8",
                    "-TourAIDifficulty=high",
                    f"-TourAILaps={det_laps}",
                    "-benchmark",
                    "-UseFixedTimeStep",
                    "-FPS=60",
                ],
                mc2_log,
                f"{spec['label']} 8-Car GT3 High Run 2 Determinism ({det_laps} laps)",
                timeout_s=900,
            )


def print_track_report(track: str, mc1: dict[str, Any], gates: list[GateResult]) -> bool:
    spec = TRACK_SPECS[track]
    print(f"\n{'='*104}")
    print(f"AI 3.0-C R1-R8 ACCEPTANCE SCORECARD — {spec['label'].upper()}")
    print(f"{'='*104}")
    print(f"{'Gate':<6} {'Result':<6} {'Observed Metric':<56} {'Target'}")
    print(f"{'-'*6} {'-'*6} {'-'*56} {'-'*32}")
    all_pass = True
    for g in gates:
        res = "PASS" if g.passed else "FAIL"
        if not g.passed:
            all_pass = False
        print(f"{g.gate:<6} {res:<6} {g.metric:<56} {g.target}")

    cars = mc1.get("cars", [])
    ai3 = mc1.get("ai3_cars", {})
    if cars:
        print(f"\n  8-Car Grid Results ({spec['label']}):")
        print(
            f"  {'P':>2} {'Car':>3} {'Driver':<20} {'Archetype':<18} {'VU':>5} {'Best':>7} "
            f"{'MaxErr':>6} {'EdgExc':>7} {'AspExc':>7} {'Cnt':>3} {'Pass':>4} {'SBS':>5} {'DefM':>5} {'Mist':>4} {'FlshR':>5}"
        )
        for c in sorted(cars, key=lambda x: x["rank"]):
            a = ai3.get(c["car"], {})
            edg_s = f"{c['edge_exc_m']:+6.2f}m" if c.get("edge_exc_m") is not None else "    N/A"
            asp_s = f"{c['asphalt_exc_m']:+6.2f}m" if c.get("asphalt_exc_m") is not None else "    N/A"
            print(
                f"  P{c['rank']:<1} {c['car']:>3} {c['driver']:<20} {a.get('arch', ''):<18} "
                f"{a.get('vu', 0.0):+5.2f} {c['best_s']:7.3f} {c['max_err_m']:5.2f}m "
                f"{edg_s} {asp_s} "
                f"{c['car_contacts']:>3} {a.get('passes', 0):>4} {a.get('sbs_sec', 0.0):5.1f} "
                f"{a.get('def_max_m', 0.0):5.2f} {a.get('mistakes', 0):>4} {a.get('flash_r', 0.0):5.1f}"
            )
    return all_pass


def main() -> int:
    parser = argparse.ArgumentParser(description="AI 3.0-C 3-Circuit Headless R1-R8 Acceptance Harness")
    parser.add_argument("--capture", action="store_true", help="Run headless UE captures before analysis")
    parser.add_argument("--analyze", action="store_true", help="Analyze existing captures in Saved/AI3Diag/")
    parser.add_argument("--tracks", default="Silverstone,Spa,Suzuka", help="Comma-separated tracks (Silverstone,Spa,Suzuka)")
    parser.add_argument("--laps", type=int, default=3, help="Lap count for 8-car pack race (default: 3)")
    parser.add_argument("--det-laps", type=int, default=3, help="Lap count for determinism repeat run (default: 3)")
    parser.add_argument("--skip-existing", action="store_true", help="Skip captures whose log already exists")
    parser.add_argument("--json", type=str, default="", help="Optional path to write JSON scorecard")
    args = parser.parse_args()

    tracks = [t.strip() for t in args.tracks.split(",") if t.strip()]
    for t in tracks:
        if t not in TRACK_SPECS:
            print(f"[AI3Diag] ERROR: Unknown track '{t}'. Valid: {', '.join(TRACK_SPECS)}", file=sys.stderr)
            return 2

    if args.capture:
        capture_suite(tracks, args.laps, args.det_laps, args.skip_existing)

    unit = parse_unit_log(DIAG_ROOT / "unit_ai3.log")
    overall_pass = True
    json_payload: dict[str, Any] = {"unit": unit, "tracks": {}}

    for track in tracks:
        tdir = DIAG_ROOT / TRACK_SPECS[track]["dir"]
        solo = parse_solo_log(tdir / "solo_high.log")
        mc1 = parse_multicar_log(tdir / "mc8_high_r1.log")
        mc2 = parse_multicar_log(tdir / "mc8_high_r2.log")
        gates = evaluate_track_gates(track, unit, solo, mc1, mc2)
        track_ok = print_track_report(track, mc1, gates)
        overall_pass = overall_pass and track_ok
        json_payload["tracks"][track] = {
            "passed": track_ok,
            "solo": solo,
            "summary_r1": mc1.get("summary", {}),
            "summary_r2": mc2.get("summary", {}),
            "gates": [g.__dict__ for g in gates],
        }

    print(f"\n{'='*104}")
    print(f"OVERALL AI 3.0-C R1-R8 VERDICT: {'ALL PASS' if overall_pass else 'FAIL'}")
    print(f"{'='*104}")

    if args.json:
        out_p = Path(args.json)
        out_p.parent.mkdir(parents=True, exist_ok=True)
        out_p.write_text(json.dumps(json_payload, indent=2), encoding="utf-8")

    return 0 if overall_pass else 1


if __name__ == "__main__":
    raise SystemExit(main())
