#!/usr/bin/env python3
"""Silverstone GP Corner-by-Corner Real GT3 Benchmark & Telemetry Tool.

Reads a GT3 Silverstone `power.csv` or `telemetry.csv` (or a capture directory
containing them), automatically isolates the clean flying lap (Lap 2 when >= 2
complete laps are present), measures per-corner and per-straight performance
across all 15 Silverstone GP corners and 3 straights, and compares against:
  1. Track mesh geometry parsed directly from `Source/UnrealTour/Track/Silverstone.inl`
  2. Cited real-world FIA GT3 / British GT / GTWC Europe / ACC GT3 telemetry ranges
  3. Radius-adjusted GT3 expected speed (`sqrt(R_act / R_real)` & tire+aero limit)
  4. Current `TourRacingDriver` AI planner cap (`0.88 * DryMu * g`, zero aero)
     vs the car's true physical tire + aero cornering limit.

Separates every corner's speed/G gap into:
  - Mesh Geometry (imported track corner radius tighter than real FIA Silverstone)
  - AI Planner Cap (TourRacingDriver omitting aero downforce / low brake/drive caps)
  - Vehicle Physics (tire peak mu, tire thermal cooling, brake hardware ceiling, gearing)

Python 3 standard library only.

Usage:
  python Tools/SilverstoneCornerBench.py --self-test
  python Tools/SilverstoneCornerBench.py --csv Saved/SilverstoneBench/baseline_8670cdf/power.csv \\
      --markdown-out report.md --json-out report.json
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import tempfile
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import Any

VERSION = "1.0"
SCHEMA = "silverstone_corner_bench_v1"
REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_TRACK_INL = REPO_ROOT / "Source" / "UnrealTour" / "Track" / "Silverstone.inl"

GRAVITY = 9.81
AIR_DENSITY = 1.225
REAL_SILVERSTONE_LENGTH_M = 5891.0

# Current Huracan GT3 EVO2 vehicle profile (Step 10 Pirelli P Zero DHE + FIA GT3 BoP:
# Source/UnrealTour/Vehicle/Physics/{UltraDrive.h,UltraDrive.cpp,TourBrakeGrip.cpp,TourAero.cpp,TourVehicle.h}).
GT3_SIM_SPEC = {
    "mass_kg": 1300.0,
    "cla_m2": 2.40,
    "cda_m2": 0.95,
    "static_front_share": 0.42,
    "aero_front_share": 0.39,
    "front_roll_share": 0.54,
    "track_m": 1.60,
    "cg_height_m": 0.42,
    "wheel_radius_m": 0.34,
    "dry_mu": 1.58,
    "active_lat_scale": 1.0,
    "load_ref_n": 3200.0,
    "load_slope": 0.104,
    "load_clamp_min": 0.74,
    "load_clamp_max": 1.04,
    "crr": 0.013,
    "peak_power_w": 424743.0,  # Estimated restricted V10, 520 N*m at 7800 rpm
    "drivetrain_eff": 0.92,
    "gear_ratios": (2.85, 1.95, 1.48, 1.20, 1.00, 0.86),
    "final_drive": 4.37,
    "planner_lat_use": 0.88,
    "planner_brake_force_n": 19200.0,  # FVehicleEnvelope default (unset in UseGT3)
    "hardware_max_brake_n": 34340.0,   # Step 10 112 bar cast-iron 6x23.5/4x22.5 mm Brembo ceiling
    "tire_window_low_c": 72.0,
    "tire_window_high_c": 102.0,
}

# Real-world FIA GT3 qualifying-peak slick reference constants (Pirelli P Zero DHE on dry
# rubbered-in Silverstone GP tarmac) for radius-adjusted physics cross-check.
GT3_REAL_SLICK_SPEC = {
    **GT3_SIM_SPEC,
    "dry_mu": 1.62,
    "load_slope": 0.075,
    "load_clamp_max": 1.08,
    "hardware_max_brake_n": 34340.0,
}


@dataclass(frozen=True)
class CornerSpec:
    name: str
    turn_label: str
    s_start: float
    s_end: float
    brake_lead_m: float
    direction: str          # "R", "L", or "S" (chicane/complex)
    kind: str               # "fast", "medium", "slow", "accel_kink"
    heavy_braking: bool
    real_min_kph_low: float
    real_min_kph_high: float
    real_gear: str
    real_lat_g_est: float   # Typical real GT3 lateral G in corner (engineering est)
    real_radius_est_m: float  # Implied real racing-line radius from cited V & G
    real_notes: str

    @property
    def real_min_kph_mid(self) -> float:
        return 0.5 * (self.real_min_kph_low + self.real_min_kph_high)


# Station windows match Source/UnrealTour/Track/CircuitLayout.cpp exactly.
# Cited real-world GT3 speed/gear ranges compiled from Coach Dave Academy,
# Driver61, TrackTitan, British GT / GTWC Europe Silverstone GP guides.
CORNERS: tuple[CornerSpec, ...] = (
    CornerSpec(
        "Abbey", "T1", 225.0, 345.0, 110.0, "R", "fast", False,
        180.0, 210.0, "5", 2.00, 150.0,
        "Fast sweeping right off Hamilton Straight; slight lift / brush brake in GT3.",
    ),
    CornerSpec(
        "Farm", "T2", 410.0, 580.0, 45.0, "L", "accel_kink", False,
        210.0, 230.0, "5", 1.75, 215.0,
        "Flat-out or micro-lift left kink feeding Village braking zone.",
    ),
    CornerSpec(
        "Village", "T3", 720.0, 822.0, 150.0, "R", "slow", True,
        75.0, 90.0, "2", 1.55, 34.5,
        "First heavy braking zone (5th->2nd), tight right into Loop.",
    ),
    CornerSpec(
        "The Loop", "T4", 865.0, 975.0, 45.0, "L", "slow", False,
        75.0, 88.0, "1-2", 1.50, 34.8,
        "Slowest corner on Silverstone GP; tight left hairpin onto Aintree.",
    ),
    CornerSpec(
        "Aintree", "T5", 1030.0, 1180.0, 40.0, "L", "accel_kink", False,
        150.0, 170.0, "3-4", 1.50, 134.0,
        "Flat-out accelerating left sweep launching onto Wellington Straight.",
    ),
    CornerSpec(
        "Brooklands", "T6", 1760.0, 1940.0, 190.0, "L", "slow", True,
        95.0, 110.0, "2-3", 1.55, 53.3,
        "Heavy braking from ~250 km/h off Wellington Straight; tightening late-apex left.",
    ),
    CornerSpec(
        "Luffield", "T7", 1975.0, 2205.0, 35.0, "R", "slow", False,
        90.0, 105.0, "2-3", 1.55, 48.2,
        "Long 180-deg sweeping right; late double-apex for Woodcote drive.",
    ),
    CornerSpec(
        "Woodcote", "T8", 2210.0, 2530.0, 25.0, "R", "accel_kink", False,
        185.0, 215.0, "4-5", 1.60, 196.0,
        "Flat-out accelerating right out of Luffield onto National Pit Straight.",
    ),
    CornerSpec(
        "Copse", "T9", 2850.0, 3080.0, 135.0, "R", "fast", False,
        175.0, 190.0, "4", 2.25, 116.0,
        "Ultra-fast aero-critical right; short brake/lift, high lateral G (~2.1-2.4 g).",
    ),
    CornerSpec(
        "Maggotts", "T10-11", 3410.0, 3650.0, 110.0, "S", "fast", False,
        195.0, 220.0, "4-5", 2.25, 150.0,
        "High-speed L-R entry flick into Maggotts-Becketts complex (~2.0-2.4 g).",
    ),
    CornerSpec(
        "Becketts", "T12-13", 3680.0, 3980.0, 35.0, "S", "medium", False,
        135.0, 160.0, "3-4", 2.10, 81.5,
        "Tightening L-R pivot inside complex; sacrifice entry for Chapel exit.",
    ),
    CornerSpec(
        "Chapel", "T14", 4000.0, 4150.0, 20.0, "L", "accel_kink", False,
        175.0, 205.0, "4-5", 1.85, 154.0,
        "Full-throttle sweeping left launching onto Hangar Straight.",
    ),
    CornerSpec(
        "Stowe", "T15", 4800.0, 5060.0, 190.0, "R", "medium", True,
        115.0, 140.0, "3", 1.95, 65.5,
        "Heavy braking from ~255-265 km/h off Hangar Straight; fast-medium right.",
    ),
    CornerSpec(
        "Vale", "T16", 5355.0, 5425.0, 160.0, "L", "slow", True,
        75.0, 88.0, "2", 1.50, 34.8,
        "Heavy braking downhill into tight left chicane entry before Club.",
    ),
    CornerSpec(
        "Club", "T17-18", 5430.0, 5725.0, 20.0, "R", "slow", False,
        90.0, 102.0, "2-3", 1.55, 46.8,
        "Double-apex right launching back onto Hamilton Start/Finish Straight.",
    ),
)


@dataclass(frozen=True)
class StraightSpec:
    name: str
    s_start: float
    s_end: float  # wraps around 5891 if s_start > s_end
    real_peak_kph_low: float
    real_peak_kph_high: float
    real_notes: str


STRAIGHTS: tuple[StraightSpec, ...] = (
    StraightSpec(
        "Hamilton Straight", 5725.0, 225.0, 232.0, 246.0,
        "Start/finish straight out of Club into Abbey.",
    ),
    StraightSpec(
        "Wellington Straight", 1180.0, 1760.0, 245.0, 258.0,
        "Aintree exit to Brooklands heavy braking zone.",
    ),
    StraightSpec(
        "Hangar Straight", 4150.0, 4800.0, 255.0, 265.0,
        "Longest straight (~770 m) from Chapel to Stowe; GT3 V-max zone.",
    ),
)

REAL_LAP_BENCHMARKS = {
    "qualifying_record_s": 116.569,       # 1:56.569 (2025 British GT, Kirchhofer McLaren 720S GT3 Evo)
    "huracan_qualifying_s": 116.602,      # 1:56.602 (2024 British GT, Mitchell Huracan GT3 EVO2)
    "gtwc_pole_s": 116.637,               # 1:56.637 (2018 Blancpain GTWC Europe, Vaxiviere)
    "dry_practice_race_low_s": 117.908,   # 1:57.908 (Barwell Huracan GT3 EVO2 dry practice)
    "dry_practice_race_high_s": 119.500,  # ~1:59.5 dry race/stint pace
}


def _safe_float(row: dict[str, str], keys: tuple[str, ...], default: float = 0.0) -> float:
    for k in keys:
        if k in row and row[k] not in ("", None):
            try:
                v = float(row[k])
                if math.isfinite(v):
                    return v
            except ValueError:
                pass
    return default


def _has_any(fieldnames: set[str], keys: tuple[str, ...]) -> bool:
    return any(k in fieldnames for k in keys)


def _circumradius(ax: float, ay: float, bx: float, by: float) -> float:
    """Unsigned circumradius (m) from two consecutive chord vectors A and B."""
    cx, cy = ax + bx, ay + by
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    lc = math.hypot(cx, cy)
    cross = abs(ax * by - ay * bx)
    if cross < 1e-8 or la * lb * lc < 1e-8:
        return 9999.0
    return (la * lb * lc) / (2.0 * cross)


def _signed_curvature(p0: tuple[float, float], p1: tuple[float, float], p2: tuple[float, float]) -> float:
    """Signed inverse circumradius (1/m). Positive = right turn in UE XY."""
    ax, ay = p1[0] - p0[0], p1[1] - p0[1]
    bx, by = p2[0] - p1[0], p2[1] - p1[1]
    cx, cy = ax + bx, ay + by
    la = math.hypot(ax, ay)
    lb = math.hypot(bx, by)
    lc = math.hypot(cx, cy)
    denom = la * lb * lc
    if denom < 1e-9:
        return 0.0
    return 2.0 * (ax * by - ay * bx) / denom


def gt3_physical_corner_limit(radius_m: float, spec: dict[str, Any] = GT3_SIM_SPEC) -> tuple[float, float]:
    """Steady-state yaw-balanced GT3 tire + aero cornering speed (km/h) & lateral G.

    Includes 42/58 static weight, 39/61 aero balance, 54% front roll transfer,
    load-sensitive Pirelli slick mu, and modest high-speed ride-height aero gain.
    """
    if radius_m <= 1.0:
        return 0.0, 0.0
    if radius_m >= 5000.0:
        return 290.0, 0.0
    m = float(spec["mass_kg"])
    w = m * GRAVITY
    cla = float(spec["cla_m2"])
    f_stat = float(spec["static_front_share"])
    r_stat = 1.0 - f_stat
    f_aero = float(spec["aero_front_share"])
    r_aero = 1.0 - f_aero
    f_roll = float(spec["front_roll_share"])
    r_roll = 1.0 - f_roll
    track = float(spec["track_m"])
    cg_h = float(spec["cg_height_m"])
    dry_mu = float(spec["dry_mu"]) * float(spec["active_lat_scale"])
    l_ref = float(spec["load_ref_n"])
    l_slope = float(spec["load_slope"])
    l_min = float(spec["load_clamp_min"])
    l_max = float(spec["load_clamp_max"])

    def mu_at(load_n: float) -> float:
        scale = max(l_min, min(l_max, 1.0 - l_slope * (load_n / l_ref - 1.0)))
        return dry_mu * scale

    v = math.sqrt(1.5 * GRAVITY * radius_m)
    for _ in range(30):
        ge_gain = 1.0 + 0.12 * min(1.0, (v / 73.0) ** 2)
        down = 0.5 * AIR_DENSITY * cla * v * v * ge_gain
        ay = v * v / radius_m
        nf = f_stat * w + f_aero * down
        nr = r_stat * w + r_aero * down
        dn_tot = m * ay * cg_h / track
        loads = (
            max(0.0, 0.5 * nf - f_roll * dn_tot),
            max(0.0, 0.5 * nf + f_roll * dn_tot),
            max(0.0, 0.5 * nr - r_roll * dn_tot),
            max(0.0, 0.5 * nr + r_roll * dn_tot),
        )
        fy_f = loads[0] * mu_at(loads[0]) + loads[1] * mu_at(loads[1])
        fy_r = loads[2] * mu_at(loads[2]) + loads[3] * mu_at(loads[3])
        fy_bal = min(fy_f / f_stat, fy_r / r_stat)
        ay_new = fy_bal / m
        v_new = math.sqrt(max(1.0, ay_new * radius_m))
        v = 0.5 * v + 0.5 * v_new
    v_cap = min(v, 78.0)
    return v_cap * 3.6, (v_cap * v_cap / radius_m) / GRAVITY


def planner_corner_limit(radius_m: float, spec: dict[str, Any] = GT3_SIM_SPEC) -> tuple[float, float]:
    """TourRacingDriver::UpdateSpeeds() lateral corner cap (km/h) & lateral G (zero aero)."""
    ay = float(spec["planner_lat_use"]) * float(spec["dry_mu"]) * GRAVITY
    if radius_m >= 5000.0:
        return 290.0, 0.0
    v = min(78.0, math.sqrt(max(1.0, ay * radius_m)))
    return v * 3.6, ay / GRAVITY


def parse_silverstone_inl(path: Path) -> dict[str, Any]:
    """Parse Silverstone.inl and compute centerline length, widths, and corner radii."""
    rows: list[tuple[float, float, float, float, float]] = []
    pat = re.compile(r"^\s*\{([^}]+)\}")
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            m = pat.match(line)
            if not m:
                continue
            vals = [float(x.strip()) * 0.01 for x in m.group(1).split(",")]
            if len(vals) >= 5:
                rows.append((vals[0], vals[1], vals[2], vals[3], vals[4]))
    n = len(rows)
    if n < 10:
        raise ValueError(f"Track file {path} has too few survey rows ({n})")
    ds = [
        math.hypot(rows[(i + 1) % n][0] - rows[i][0], rows[(i + 1) % n][1] - rows[i][1])
        for i in range(n)
    ]
    total_len = sum(ds)
    stations = [0.0]
    for d in ds[:-1]:
        stations.append(stations[-1] + d)
    widths = [2.0 * r[2] for r in rows]

    def along(idx: int) -> tuple[float, float]:
        dx = rows[(idx + 1) % n][0] - rows[(idx - 1) % n][0]
        dy = rows[(idx + 1) % n][1] - rows[(idx - 1) % n][1]
        ln = math.hypot(dx, dy)
        return (dx / ln, dy / ln) if ln > 1e-12 else (1.0, 0.0)

    corner_geom: dict[str, dict[str, Any]] = {}
    for c in CORNERS:
        idxs = [i for i in range(n) if c.s_start <= stations[i] <= c.s_end]
        if not idxs:
            continue
        c_widths = [widths[i] for i in idxs]
        k4 = [(_signed_curvature((rows[(i - 4) % n][0], rows[(i - 4) % n][1]),
                                 (rows[i][0], rows[i][1]),
                                 (rows[(i + 4) % n][0], rows[(i + 4) % n][1])), i)
              for i in idxs]
        k8 = [(_signed_curvature((rows[(i - 8) % n][0], rows[(i - 8) % n][1]),
                                 (rows[i][0], rows[i][1]),
                                 (rows[(i + 8) % n][0], rows[(i + 8) % n][1])), i)
              for i in idxs]
        mk4, im4 = max(k4, key=lambda pair: abs(pair[0]))
        mk8, _ = max(k8, key=lambda pair: abs(pair[0]))
        tot_ang = 0.0
        for j in range(len(idxs) - 1):
            t0 = along(idxs[j])
            t1 = along(idxs[j + 1])
            tot_ang += math.atan2(t0[0] * t1[1] - t0[1] * t1[0], t0[0] * t1[0] + t0[1] * t1[1])
        corner_geom[c.name] = {
            "station_start_m": c.s_start,
            "station_end_m": c.s_end,
            "width_mean_m": round(sum(c_widths) / len(c_widths), 2),
            "width_min_m": round(min(c_widths), 2),
            "centerline_min_r4_m": round(1.0 / abs(mk4), 1) if abs(mk4) > 1e-6 else 9999.0,
            "centerline_min_r8_m": round(1.0 / abs(mk8), 1) if abs(mk8) > 1e-6 else 9999.0,
            "centerline_apex_s_m": round(stations[im4], 1),
            "centerline_apex_dir": "R" if mk4 > 0.0 else "L",
            "net_turn_deg": round(math.degrees(tot_ang), 1),
        }

    return {
        "source_file": str(path),
        "samples": n,
        "centerline_length_m": round(total_len, 3),
        "real_fia_length_m": REAL_SILVERSTONE_LENGTH_M,
        "length_delta_m": round(total_len - REAL_SILVERSTONE_LENGTH_M, 3),
        "step_mean_m": round(total_len / n, 5),
        "width_min_m": round(min(widths), 2),
        "width_max_m": round(max(widths), 2),
        "width_mean_m": round(sum(widths) / n, 2),
        "corners": corner_geom,
    }


def resolve_csv_path(path_arg: Path) -> tuple[Path, str]:
    """Resolve a CSV path or capture directory -> (csv_path, kind='power'|'telemetry')."""
    p = path_arg.resolve()
    if p.is_dir():
        for name, kind in (("power.csv", "power"), ("telemetry.csv", "telemetry")):
            cand = p / name
            if cand.is_file():
                return cand, kind
        raise FileNotFoundError(f"No power.csv or telemetry.csv found in directory {p}")
    if not p.is_file():
        raise FileNotFoundError(f"Capture CSV not found: {p}")
    with p.open("r", encoding="utf-8-sig", newline="") as fh:
        reader = csv.reader(fh)
        header = {c.strip().lower() for c in next(reader, [])}
    kind = "power" if ("vx_mps" in header and "vy_mps" in header) else "telemetry"
    return p, kind


def load_capture_samples(csv_path: Path, kind: str) -> list[dict[str, float]]:
    """Load unified per-frame kinematic & telemetry rows from power.csv or telemetry.csv."""
    samples: list[dict[str, float]] = []
    with csv_path.open("r", encoding="utf-8-sig", newline="") as fh:
        reader = csv.DictReader(fh)
        if not reader.fieldnames:
            raise ValueError(f"Empty CSV: {csv_path}")
        raw_fields = {f.strip().lower(): f for f in reader.fieldnames}
        has_vxy = "vx_mps" in raw_fields and "vy_mps" in raw_fields
        has_force_ledger = "loop_force_fwd_n" in raw_fields and "loop_force_right_n" in raw_fields
        has_temp = "fl_tire_temp_c" in raw_fields
        has_bar = "fl_brake_bar" in raw_fields
        has_disc = "fl_brake_disc_c" in raw_fields

        def get(row: dict[str, str], names: tuple[str, ...], default: float = 0.0) -> float:
            for nm in names:
                orig = raw_fields.get(nm)
                if orig is not None:
                    val = row.get(orig, "")
                    if val != "":
                        try:
                            fv = float(val)
                            if math.isfinite(fv):
                                return fv
                        except ValueError:
                            pass
            return default

        for row in reader:
            t = get(row, ("time_s", "time", "t"))
            dt = get(row, ("dt_s",), default=0.0)
            if dt <= 0.0:
                dt = get(row, ("dt_ms",), default=0.0) * 0.001
            x = get(row, ("x_m", "x"))
            y = get(row, ("y_m", "y"))
            s = get(row, ("station_m", "station"))
            yaw = get(row, ("yaw_deg", "yaw"))
            yaw_r = get(row, ("yaw_rate_dps", "yaw_rate_deg_s"))
            if has_vxy:
                vx = get(row, ("vx_mps",))
                vy = get(row, ("vy_mps",))
                v = math.hypot(vx, vy)
            else:
                v = get(row, ("speed_kph",)) / 3.6
                bslip = get(row, ("body_slip_deg",), default=0.0)
                rad = math.radians(yaw + bslip)
                vx = v * math.cos(rad)
                vy = v * math.sin(rad)
            down_n = get(row, ("down_n",))
            if down_n <= 0.0:
                down_n = get(row, ("aero_front_n",)) + get(row, ("aero_rear_n",))
            drag_n = get(row, ("drag_n", "aero_drag_n"))
            samples.append({
                "t": t,
                "dt": dt,
                "x": x,
                "y": y,
                "vx": vx,
                "vy": vy,
                "v": v,
                "kph": v * 3.6,
                "s": s,
                "yaw_deg": yaw,
                "yaw_rate_dps": yaw_r,
                "lap_col": get(row, ("lap",), default=0.0),
                "target_kph": get(row, ("target_kph",), default=-1.0),
                "offset_m": get(row, ("offset_m",), default=0.0),
                "throttle": get(row, ("throttle",)),
                "brake": get(row, ("brake",)),
                "brake_eff": get(row, ("brake_eff_pedal",), default=-1.0),
                "gear": get(row, ("gear",), default=0.0),
                "drive_n": get(row, ("drive_n",)),
                "brake_n": get(row, ("brake_n",)),
                "drag_n": drag_n,
                "down_n": down_n,
                "aero_front_n": get(row, ("aero_front_n",)),
                "aero_rear_n": get(row, ("aero_rear_n",)),
                "roll_deg": get(row, ("roll_deg",)),
                "body_slip_deg": get(row, ("body_slip_deg",)),
                "ffwd_n": get(row, ("loop_force_fwd_n",)) if has_force_ledger else float("nan"),
                "fright_n": get(row, ("loop_force_right_n",)) if has_force_ledger else float("nan"),
                "fl_temp_c": get(row, ("fl_tire_temp_c",), default=float("nan")) if has_temp else float("nan"),
                "rl_temp_c": get(row, ("rl_tire_temp_c",), default=float("nan")) if has_temp else float("nan"),
                "fl_carc_c": get(row, ("fl_tire_carcass_c",), default=float("nan")) if has_temp else float("nan"),
                "fl_mu_scale": get(row, ("fl_mu_scale",), default=float("nan")) if has_temp else float("nan"),
                "fl_wear_pct": get(row, ("fl_tire_wear_pct",), default=float("nan")) if has_temp else float("nan"),
                "rl_wear_pct": get(row, ("rl_tire_wear_pct",), default=float("nan")) if has_temp else float("nan"),
                "fl_brake_bar": get(row, ("fl_brake_bar",), default=float("nan")) if has_bar else float("nan"),
                "fl_disc_c": get(row, ("fl_brake_disc_c",), default=float("nan")) if has_disc else float("nan"),
                "abs_active": get(row, ("brake_abs_active",), default=0.0),
                "tc_active": get(row, ("assist_tc_active",), default=0.0),
                "contacts": get(row, ("contacts",), default=4.0),
            })
    return samples


def split_complete_laps(samples: list[dict[str, float]]) -> list[list[dict[str, float]]]:
    """Split continuous capture rows into laps by station wrap, dropping short partial laps."""
    if not samples:
        return []
    raw_laps: list[list[dict[str, float]]] = [[]]
    for row in samples:
        if raw_laps[-1] and raw_laps[-1][-1]["s"] > 4500.0 and row["s"] < 800.0:
            raw_laps.append([])
        raw_laps[-1].append(row)
    complete: list[list[dict[str, float]]] = []
    for lap in raw_laps:
        if len(lap) < 30:
            continue
        s_min = min(r["s"] for r in lap)
        s_max = max(r["s"] for r in lap)
        if (s_max - s_min) >= 4500.0:
            complete.append(lap)
    if not complete and raw_laps:
        # Allow synthetic single-lap / partial-track self-tests if non-empty
        complete = [max(raw_laps, key=len)]
    return complete


def _enrich_lap_kinematics(lap: list[dict[str, float]], mass_kg: float) -> list[float]:
    """Compute path-tangent longitudinal G, path-normal lateral G, and cumulative arc length."""
    n = len(lap)
    arc = [0.0] * n
    for i in range(1, n):
        arc[i] = arc[i - 1] + math.hypot(lap[i]["x"] - lap[i - 1]["x"], lap[i]["y"] - lap[i - 1]["y"])

    for i in range(n):
        r = lap[i]
        v = r["v"]
        if 0 < i < n - 1:
            dt2 = lap[i + 1]["t"] - lap[i - 1]["t"]
            if dt2 > 1e-6:
                ax = (lap[i + 1]["vx"] - lap[i - 1]["vx"]) / dt2
                ay = (lap[i + 1]["vy"] - lap[i - 1]["vy"]) / dt2
            else:
                ax = ay = 0.0
        else:
            ax = ay = 0.0
        if v > 1.0:
            tx, ty = r["vx"] / v, r["vy"] / v
            nx, ny = -ty, tx
            a_long_g = (ax * tx + ay * ty) / GRAVITY
            a_lat_g = (ax * nx + ay * ny) / GRAVITY
        else:
            a_long_g = 0.0
            a_lat_g = 0.0
        # Cross-check against force ledger when available (avoid finite-diff spikes)
        if math.isfinite(r["ffwd_n"]) and math.isfinite(r["fright_n"]):
            # Use finite-diff kinematics for path-aligned G, fall back if huge spike
            if abs(a_long_g) > 6.0:
                a_long_g = r["ffwd_n"] / (mass_kg * GRAVITY)
            if abs(a_lat_g) > 6.0:
                a_lat_g = r["fright_n"] / (mass_kg * GRAVITY)
        r["a_long_g"] = a_long_g
        r["a_lat_g"] = a_lat_g
    return arc


def _path_radius_at(lap: list[dict[str, float]], arc: list[float], idx: int, half_span_m: float = 10.0) -> float:
    """Arc-length-spaced 3-point circumradius (m) around sample `idx`."""
    n = len(lap)
    a0 = arc[idx]
    i0 = idx
    while i0 > 0 and (a0 - arc[i0]) < half_span_m:
        i0 -= 1
    i2 = idx
    while i2 < n - 1 and (arc[i2] - a0) < half_span_m:
        i2 += 1
    if i0 == idx or i2 == idx:
        return 9999.0
    ax = lap[idx]["x"] - lap[i0]["x"]
    ay = lap[idx]["y"] - lap[i0]["y"]
    bx = lap[i2]["x"] - lap[idx]["x"]
    by = lap[i2]["y"] - lap[idx]["y"]
    return _circumradius(ax, ay, bx, by)


def _diagnose_corner(
    corner: CornerSpec,
    min_kph: float,
    peak_lat_g: float,
    peak_brk_g: float,
    peak_brk_ped: float,
    r_act_m: float,
    v_phys_car_kph: float,
    v_rad_adj_kph: float,
    t_tread_end_c: float,
) -> list[str]:
    """Classify gap root causes into Mesh Geometry, AI Planner Cap, and Vehicle Physics."""
    tags: list[str] = []
    # 1. Track mesh geometry gap (>12% tighter path radius than real FIA implied radius)
    if r_act_m < 0.88 * corner.real_radius_est_m and corner.kind != "accel_kink":
        tags.append("Mesh Geometry")
    elif r_act_m < 0.80 * corner.real_radius_est_m:
        tags.append("Mesh Geometry")

    # 2. AI planner cap (cornering lateral cap or partial braking pedal)
    ai_lat_capped = (
        corner.kind != "accel_kink"
        and peak_lat_g < 1.42
        and min_kph < 0.94 * v_phys_car_kph
    )
    ai_brk_capped = corner.heavy_braking and peak_brk_g < 1.75 and 0.05 < peak_brk_ped < 0.85
    if ai_lat_capped and ai_brk_capped:
        tags.append("AI Planner Cap (lat+brk)")
    elif ai_lat_capped:
        tags.append("AI Planner Cap (lat)")
    elif ai_brk_capped:
        tags.append("AI Planner Cap (brk)")
    elif corner.kind == "accel_kink" and min_kph < 0.92 * v_rad_adj_kph and peak_lat_g < 1.42:
        tags.append("AI Planner Cap (prev-exit/lat)")

    # 3. True vehicle physics gap (even at full car physical limit on this radius)
    phys_reasons: list[str] = []
    if corner.kind != "accel_kink" and v_phys_car_kph < 0.94 * v_rad_adj_kph:
        phys_reasons.append("mu/aero")
    if math.isfinite(t_tread_end_c) and t_tread_end_c < GT3_SIM_SPEC["tire_window_low_c"]:
        phys_reasons.append("cold-tires")
    if corner.heavy_braking and peak_brk_ped >= 0.85 and peak_brk_g < 1.85:
        phys_reasons.append("brake-ceil")
    if phys_reasons:
        tags.append(f"Vehicle Physics ({'+'.join(phys_reasons)})")

    if not tags:
        tags.append("On Target")
    return tags


def analyze_capture(
    csv_path: Path,
    track_inl: Path | None = DEFAULT_TRACK_INL,
    lap_override: int | None = None,
    label: str = "Baseline",
) -> dict[str, Any]:
    """Run full Silverstone GP corner-by-corner benchmark on a capture CSV or directory."""
    resolved_csv, kind = resolve_csv_path(csv_path)
    samples = load_capture_samples(resolved_csv, kind)
    laps = split_complete_laps(samples)
    if not laps:
        raise ValueError(f"No valid laps found in {resolved_csv}")

    if lap_override is not None:
        if lap_override < 1 or lap_override > len(laps):
            raise ValueError(f"Requested --lap {lap_override}, available complete laps: {len(laps)}")
        lap_idx = lap_override - 1
    else:
        lap_idx = 1 if len(laps) >= 2 else 0

    lap = laps[lap_idx]
    arc = _enrich_lap_kinematics(lap, GT3_SIM_SPEC["mass_kg"])

    geom = parse_silverstone_inl(track_inl) if (track_inl and track_inl.is_file()) else None
    lap_time_s = lap[-1]["t"] - lap[0]["t"]
    lap_path_len_m = arc[-1]
    contact_loss_frames = sum(1 for r in lap if r["contacts"] < 4.0)

    # Tire thermal & brake summary across the flying lap
    fl_temps = [r["fl_temp_c"] for r in lap if math.isfinite(r["fl_temp_c"])]
    rl_temps = [r["rl_temp_c"] for r in lap if math.isfinite(r["rl_temp_c"])]
    fl_mus = [r["fl_mu_scale"] for r in lap if math.isfinite(r["fl_mu_scale"])]
    fl_discs = [r["fl_disc_c"] for r in lap if math.isfinite(r["fl_disc_c"])]
    t_tread_end_c = fl_temps[-1] if fl_temps else float("nan")

    corner_results: list[dict[str, Any]] = []
    for c in CORNERS:
        c_idxs = [i for i, r in enumerate(lap) if c.s_start <= r["s"] <= c.s_end]
        b_start = c.s_start - c.brake_lead_m
        b_idxs = [i for i, r in enumerate(lap) if b_start <= r["s"] <= c.s_end]
        if not c_idxs:
            continue
        entry_kph = lap[c_idxs[0]]["kph"]
        exit_kph = lap[c_idxs[-1]]["kph"]
        imin = min(c_idxs, key=lambda i: lap[i]["kph"])
        min_kph = lap[imin]["kph"]
        apex_s = lap[imin]["s"]
        gears = [int(round(lap[i]["gear"])) for i in c_idxs if lap[i]["gear"] > 0]
        min_gear = min(gears) if gears else 0
        peak_lat_g = max(abs(lap[i]["a_lat_g"]) for i in c_idxs)
        peak_brk_g = max((max(0.0, -lap[i]["a_long_g"]) for i in b_idxs), default=0.0)
        peak_brk_ped = max((lap[i]["brake"] for i in b_idxs), default=0.0)
        bars = [lap[i]["fl_brake_bar"] for i in b_idxs if math.isfinite(lap[i]["fl_brake_bar"])]
        peak_brk_bar = max(bars) if bars else float("nan")
        abs_triggered = any(lap[i]["abs_active"] > 0.5 for i in b_idxs)
        tc_triggered = any(lap[i]["tc_active"] > 0.5 for i in c_idxs)
        max_roll_deg = max(abs(lap[i]["roll_deg"]) for i in c_idxs)
        max_body_slip_deg = max(abs(lap[i]["body_slip_deg"]) for i in c_idxs)
        down_at_apex_n = lap[imin]["down_n"]

        # Actual path radius: minimum arc-length circumradius inside corner window
        r_act_m = min(_path_radius_at(lap, arc, i, half_span_m=10.0) for i in c_idxs)
        r_ctr_m = geom["corners"][c.name]["centerline_min_r4_m"] if (geom and c.name in geom["corners"]) else float("nan")
        width_m = geom["corners"][c.name]["width_mean_m"] if (geom and c.name in geom["corners"]) else float("nan")

        # Theoretical speeds at actual path radius R_act
        v_plan_kph, _ = planner_corner_limit(r_act_m, GT3_SIM_SPEC)
        v_phys_car_kph, g_phys_car = gt3_physical_corner_limit(r_act_m, GT3_SIM_SPEC)
        v_phys_real_kph, g_phys_real = gt3_physical_corner_limit(r_act_m, GT3_REAL_SLICK_SPEC)

        # Radius-adjusted expected GT3 speed:
        # Geometric scaling V_real * sqrt(R_act / R_real) cross-checked with aero+tire limit.
        if c.kind == "accel_kink":
            # Accelerating/flat kinks are bounded by exit acceleration & min(real_mid, aero+tire limit)
            v_geom_scaled = min(c.real_min_kph_mid, c.real_min_kph_mid * math.sqrt(r_act_m / max(1.0, c.real_radius_est_m)))
            v_rad_adj_kph = min(v_geom_scaled, v_phys_real_kph)
        else:
            v_geom_scaled = c.real_min_kph_mid * math.sqrt(r_act_m / max(1.0, c.real_radius_est_m))
            # Blend geometric scaling with real-slick aero+tire model at R_act (captures aero nonlinearity)
            v_rad_adj_kph = 0.5 * (v_geom_scaled + v_phys_real_kph)

        diag_tags = _diagnose_corner(
            c, min_kph, peak_lat_g, peak_brk_g, peak_brk_ped,
            r_act_m, v_phys_car_kph, v_rad_adj_kph, t_tread_end_c,
        )

        corner_results.append({
            "corner": c.name,
            "turn": c.turn_label,
            "kind": c.kind,
            "station_window_m": [c.s_start, c.s_end],
            "width_m": width_m,
            "entry_kph": round(entry_kph, 1),
            "min_kph": round(min_kph, 1),
            "exit_kph": round(exit_kph, 1),
            "apex_station_m": round(apex_s, 1),
            "min_gear": min_gear,
            "real_gear": c.real_gear,
            "peak_lat_g": round(peak_lat_g, 2),
            "peak_brake_g": round(peak_brk_g, 2),
            "peak_brake_pedal": round(peak_brk_ped, 2),
            "peak_brake_bar": round(peak_brk_bar, 1) if math.isfinite(peak_brk_bar) else None,
            "abs_active": abs_triggered,
            "tc_active": tc_triggered,
            "max_roll_deg": round(max_roll_deg, 2),
            "max_body_slip_deg": round(max_body_slip_deg, 2),
            "downforce_apex_n": round(down_at_apex_n, 0),
            "path_radius_m": round(r_act_m, 1),
            "mesh_centerline_r_m": r_ctr_m if math.isfinite(r_ctr_m) else None,
            "real_radius_est_m": c.real_radius_est_m,
            "real_min_kph_range": [c.real_min_kph_low, c.real_min_kph_high],
            "real_min_kph_mid": round(c.real_min_kph_mid, 1),
            "planner_limit_kph": round(v_plan_kph, 1),
            "car_phys_limit_kph": round(v_phys_car_kph, 1),
            "car_phys_limit_g": round(g_phys_car, 2),
            "real_slick_limit_kph": round(v_phys_real_kph, 1),
            "real_slick_limit_g": round(g_phys_real, 2),
            "radius_adjusted_gt3_kph": round(v_rad_adj_kph, 1),
            "delta_vs_rad_adj_kph": round(min_kph - v_rad_adj_kph, 1),
            "delta_vs_real_mid_kph": round(min_kph - c.real_min_kph_mid, 1),
            "diagnosis": " + ".join(diag_tags),
            "diagnosis_tags": diag_tags,
        })

    straight_results: list[dict[str, Any]] = []
    for st in STRAIGHTS:
        if st.s_start < st.s_end:
            s_rows = [r for r in lap if st.s_start <= r["s"] <= st.s_end]
        else:
            s_rows = [r for r in lap if r["s"] >= st.s_start or r["s"] <= st.s_end]
        if not s_rows:
            continue
        rmax = max(s_rows, key=lambda r: r["kph"])
        vmax = rmax["kph"]
        gmax = int(round(rmax["gear"]))
        ratios = GT3_SIM_SPEC["gear_ratios"]
        est_rpm = (
            (vmax / 3.6) / (2.0 * math.pi * GT3_SIM_SPEC["wheel_radius_m"])
            * 60.0 * ratios[max(0, min(5, gmax - 1))] * GT3_SIM_SPEC["final_drive"]
            if gmax > 0 else 0.0
        )
        mid_real = 0.5 * (st.real_peak_kph_low + st.real_peak_kph_high)
        straight_results.append({
            "straight": st.name,
            "station_window_m": [st.s_start, st.s_end],
            "peak_kph": round(vmax, 1),
            "peak_station_m": round(rmax["s"], 1),
            "peak_gear": gmax,
            "est_rpm": round(est_rpm, 0),
            "downforce_n": round(rmax["down_n"], 0),
            "drag_n": round(rmax["drag_n"], 0),
            "real_peak_kph_range": [st.real_peak_kph_low, st.real_peak_kph_high],
            "delta_vs_real_mid_kph": round(vmax - mid_real, 1),
        })

    # Summary statistics across all laps
    all_lap_times = [round(lp[-1]["t"] - lp[0]["t"], 3) for lp in laps]
    max_lat_all = max((c["peak_lat_g"] for c in corner_results), default=0.0)
    max_brk_all = max((c["peak_brake_g"] for c in corner_results), default=0.0)
    max_kph_all = max((r["kph"] for r in lap), default=0.0)

    return {
        "schema": SCHEMA,
        "version": VERSION,
        "label": label,
        "csv_path": str(resolved_csv),
        "csv_kind": kind,
        "total_complete_laps": len(laps),
        "all_lap_times_s": all_lap_times,
        "selected_lap": lap_idx + 1,
        "flying_lap_time_s": round(lap_time_s, 3),
        "flying_lap_path_length_m": round(lap_path_len_m, 1),
        "flying_lap_max_kph": round(max_kph_all, 1),
        "flying_lap_peak_lat_g": round(max_lat_all, 2),
        "flying_lap_peak_brake_g": round(max_brk_all, 2),
        "contact_loss_frames": contact_loss_frames,
        "real_lap_benchmarks": REAL_LAP_BENCHMARKS,
        "lap_delta_vs_huracan_quali_s": round(lap_time_s - REAL_LAP_BENCHMARKS["huracan_qualifying_s"], 3),
        "lap_delta_vs_race_pace_s": round(lap_time_s - 0.5 * (
            REAL_LAP_BENCHMARKS["dry_practice_race_low_s"] + REAL_LAP_BENCHMARKS["dry_practice_race_high_s"]
        ), 3),
        "tire_thermal": {
            "fl_tread_start_c": round(fl_temps[0], 1) if fl_temps else None,
            "fl_tread_end_c": round(fl_temps[-1], 1) if fl_temps else None,
            "rl_tread_start_c": round(rl_temps[0], 1) if rl_temps else None,
            "rl_tread_end_c": round(rl_temps[-1], 1) if rl_temps else None,
            "fl_mu_scale_min": round(min(fl_mus), 4) if fl_mus else None,
            "fl_mu_scale_end": round(fl_mus[-1], 4) if fl_mus else None,
            "max_fl_disc_c": round(max(fl_discs), 1) if fl_discs else None,
            "below_operating_window": bool(fl_temps and fl_temps[-1] < GT3_SIM_SPEC["tire_window_low_c"]),
        },
        "track_geometry": geom,
        "corners": corner_results,
        "straights": straight_results,
    }


def format_lap_time(sec: float) -> str:
    mins = int(sec // 60)
    rem = sec - 60 * mins
    return f"{mins}:{rem:06.3f}"


def render_markdown(report: dict[str, Any]) -> str:
    """Render structured Markdown benchmark report."""
    lines: list[str] = []
    lines.append(f"# Silverstone GP GT3 Corner-by-Corner Benchmark — {report['label']}")
    lines.append("")
    lines.append("## Summary")
    lines.append("")
    lines.append(f"- **Capture**: `{Path(report['csv_path']).name}` (`{report['csv_kind']}`, lap `{report['selected_lap']}` of `{report['total_complete_laps']}`)")
    lines.append(
        f"- **Flying Lap Time**: `{report['flying_lap_time_s']:.3f} s` (`{format_lap_time(report['flying_lap_time_s'])}`) "
        f"vs Real Huracan GT3 EVO2 Qualifying `1:56.602` (`+{report['lap_delta_vs_huracan_quali_s']:.2f} s`) "
        f"/ Dry Race Pace `1:57.9–1:59.5`"
    )
    lines.append(
        f"- **Peak Speed / Lateral G / Braking G**: `{report['flying_lap_max_kph']:.1f} km/h` | "
        f"`{report['flying_lap_peak_lat_g']:.2f} g` lat | `{report['flying_lap_peak_brake_g']:.2f} g` brake | "
        f"`{report['contact_loss_frames']}` contact-loss frames"
    )
    tt = report["tire_thermal"]
    if tt["fl_tread_end_c"] is not None:
        win_note = " (BELOW 72 C Pirelli DHE window)" if tt["below_operating_window"] else " (in 72-102 C window)"
        lines.append(
            f"- **Tire Thermal & Brakes (Flying Lap)**: FL tread `{tt['fl_tread_start_c']} -> {tt['fl_tread_end_c']} C`{win_note}, "
            f"`mu_scale={tt['fl_mu_scale_end']}`, peak FL disc `{tt['max_fl_disc_c']} C`"
        )
    geom = report.get("track_geometry")
    if geom:
        lines.append(
            f"- **Track Mesh (`Silverstone.inl`)**: `{geom['centerline_length_m']:.2f} m` "
            f"(FIA `5891.0 m`, delta `{geom['length_delta_m']:+.2f} m`), width `{geom['width_min_m']}–{geom['width_max_m']} m` "
            f"(mean `{geom['width_mean_m']} m`)"
        )
    lines.append("")

    lines.append("## 15 Silverstone GP Corners (Flying Lap)")
    lines.append("")
    lines.append(
        "| Corner | Window (m) | Entry | Min Apex | Exit | Gear (Sim/Real) | Peak LatG | Peak BrkG | "
        "R_ctr (m) | R_act (m) | Real GT3 Min | Rad-Adj GT3 | Car Phys Lim | Diagnosis |"
    )
    lines.append("|---|---|---:|---:|---:|---|---:|---:|---:|---:|---|---:|---:|---|")
    for c in report["corners"]:
        s0, s1 = c["station_window_m"]
        r_lo, r_hi = c["real_min_kph_range"]
        r_ctr = f"{c['mesh_centerline_r_m']:.1f}" if c["mesh_centerline_r_m"] is not None else "-"
        lines.append(
            f"| **{c['corner']}** ({c['turn']}) | {int(s0)}–{int(s1)} | {c['entry_kph']:.1f} | "
            f"**{c['min_kph']:.1f}** | {c['exit_kph']:.1f} | {c['min_gear']} / {c['real_gear']} | "
            f"{c['peak_lat_g']:.2f} g | {c['peak_brake_g']:.2f} g | {r_ctr} | {c['path_radius_m']:.1f} | "
            f"{r_lo:.0f}–{r_hi:.0f} | {c['radius_adjusted_gt3_kph']:.1f} | {c['car_phys_limit_kph']:.1f} | "
            f"{c['diagnosis']} |"
        )
    lines.append("")

    lines.append("## 3 Major Straights (Flying Lap)")
    lines.append("")
    lines.append("| Straight | Window (m) | Sim Peak (km/h) | Gear / ~RPM | Downforce (N) | Drag (N) | Real GT3 Range (km/h) | Delta vs Real Mid |")
    lines.append("|---|---|---:|---|---:|---:|---|---:|")
    for st in report["straights"]:
        s0, s1 = st["station_window_m"]
        r_lo, r_hi = st["real_peak_kph_range"]
        lines.append(
            f"| **{st['straight']}** | {int(s0)}–{int(s1)} | **{st['peak_kph']:.1f}** | "
            f"G{st['peak_gear']} (~{int(st['est_rpm'])}) | {st['downforce_n']:.0f} | {st['drag_n']:.0f} | "
            f"{r_lo:.0f}–{r_hi:.0f} | {st['delta_vs_real_mid_kph']:+.1f} km/h |"
        )
    lines.append("")
    return "\n".join(lines)


def _print_console_summary(report: dict[str, Any]) -> None:
    print(f"=== SilverstoneCornerBench v{VERSION} — {report['label']} ===")
    print(
        f"Lap {report['selected_lap']}/{report['total_complete_laps']}: "
        f"{report['flying_lap_time_s']:.3f} s ({format_lap_time(report['flying_lap_time_s'])}) | "
        f"Vmax {report['flying_lap_max_kph']:.1f} km/h | "
        f"PeakLat {report['flying_lap_peak_lat_g']:.2f} g | "
        f"PeakBrk {report['flying_lap_peak_brake_g']:.2f} g | "
        f"ContactLoss {report['contact_loss_frames']}"
    )
    print(
        f"{'Corner':<11} {'Entry':>6} {'MinV':>6} {'Exit':>6} {'G':>2} {'LatG':>5} {'BrkG':>5} "
        f"{'Rctr':>5} {'Ract':>5} {'Real':>8} {'RadAdj':>6} {'Phys':>6}  Diagnosis"
    )
    for c in report["corners"]:
        r_lo, r_hi = c["real_min_kph_range"]
        r_ctr = f"{c['mesh_centerline_r_m']:5.1f}" if c["mesh_centerline_r_m"] is not None else "    -"
        print(
            f"{c['corner']:<11} {c['entry_kph']:6.1f} {c['min_kph']:6.1f} {c['exit_kph']:6.1f} "
            f"{c['min_gear']:2d} {c['peak_lat_g']:5.2f} {c['peak_brake_g']:5.2f} "
            f"{r_ctr} {c['path_radius_m']:5.1f} {r_lo:3.0f}-{r_hi:3.0f}  "
            f"{c['radius_adjusted_gt3_kph']:6.1f} {c['car_phys_limit_kph']:6.1f}  {c['diagnosis']}"
        )
    for st in report["straights"]:
        r_lo, r_hi = st["real_peak_kph_range"]
        print(
            f"  {st['straight']:<20}: {st['peak_kph']:5.1f} km/h (G{st['peak_gear']}) "
            f"vs Real {r_lo:.0f}-{r_hi:.0f} km/h (down={st['downforce_n']:.0f} N, drag={st['drag_n']:.0f} N)"
        )


def _generate_synthetic_lap_rows(
    lap_idx: int,
    t0: float,
    speed_scale: float,
    include_power_cols: bool,
) -> tuple[list[dict[str, Any]], float]:
    """Build a physically consistent 5,891 m synthetic Silverstone lap for --self-test."""
    # Construct piecewise curvature & target speed along station 0..5891 m
    dt = 1.0 / 30.0
    s = 0.0
    t = t0
    x, y, heading = 0.0, 0.0, 0.0
    v = 55.0 * speed_scale  # m/s start across finish stripe
    rows: list[dict[str, Any]] = []

    def target_profile(st: float) -> tuple[float, float, float]:
        """Return (target_v_mps, curvature_1_per_m, brake_pedal)."""
        for c in CORNERS:
            r_use = 100.0 if c.name == "Abbey" else (30.0 if c.name == "Village" else 85.0)
            v_tgt = min(70.0, math.sqrt(1.25 * GRAVITY * r_use)) * speed_scale
            if c.s_start <= st <= c.s_end:
                k = (1.0 / r_use) * (1.0 if c.direction != "L" else -1.0)
                return v_tgt, k, 0.0
            if (c.s_start - c.brake_lead_m) <= st < c.s_start:
                brk = 0.72 if c.heavy_braking else 0.65
                return v_tgt, 0.0, brk
        return 72.0 * speed_scale, 0.0, 0.0

    while s < REAL_SILVERSTONE_LENGTH_M:
        v_tgt, k, brk_cmd = target_profile(s)
        if v > v_tgt + 0.5:
            a_long = -15.0 if brk_cmd > 0.5 else -12.0
            brk = brk_cmd if brk_cmd > 0.0 else 0.70
            thr = 0.0
        elif v < v_tgt - 0.5:
            a_long = 5.5
            brk = 0.0
            thr = 1.0
        else:
            a_long = 0.0
            brk = 0.0
            thr = 0.35

        vx = v * math.cos(heading)
        vy = v * math.sin(heading)
        yaw_rate = v * k
        down_n = 0.5 * AIR_DENSITY * GT3_SIM_SPEC["cla_m2"] * v * v
        drag_n = 0.5 * AIR_DENSITY * GT3_SIM_SPEC["cda_m2"] * v * v
        gear = 1 if v < 22 else (2 if v < 32 else (3 if v < 43 else (4 if v < 54 else (5 if v < 65 else 6))))
        row: dict[str, Any] = {
            "time_s": f"{t:.6f}",
            "dt_s": f"{dt:.6f}",
            "x_m": f"{x:.4f}",
            "y_m": f"{y:.4f}",
            "station_m": f"{s:.4f}",
            "yaw_deg": f"{math.degrees(heading):.3f}",
            "yaw_rate_dps": f"{math.degrees(yaw_rate):.3f}",
            "throttle": f"{thr:.3f}",
            "brake": f"{brk:.3f}",
            "gear": str(gear),
            "contacts": "4",
            "roll_deg": f"{(v * v * abs(k) / GRAVITY) * 0.9:.2f}",
            "body_slip_deg": "1.2",
            "aero_front_n": f"{0.44 * down_n:.1f}",
            "aero_rear_n": f"{0.56 * down_n:.1f}",
            "aero_drag_n": f"{drag_n:.1f}",
            "brake_abs_active": "1" if brk > 0.7 else "0",
            "assist_tc_active": "0",
        }
        if include_power_cols:
            row.update({
                "vx_mps": f"{vx:.5f}",
                "vy_mps": f"{vy:.5f}",
                "down_n": f"{down_n:.1f}",
                "drag_n": f"{drag_n:.1f}",
                "drive_n": f"{max(0.0, a_long * 1300.0 + drag_n):.1f}",
                "brake_n": f"{max(0.0, -a_long * 1300.0 - drag_n):.1f}",
                "loop_force_fwd_n": f"{a_long * 1300.0:.1f}",
                "loop_force_right_n": f"{v * v * k * 1300.0:.1f}",
                "fl_tire_temp_c": f"{78.0 - 12.0 * (s / REAL_SILVERSTONE_LENGTH_M) - 4.0 * lap_idx:.1f}",
                "rl_tire_temp_c": f"{78.0 - 10.0 * (s / REAL_SILVERSTONE_LENGTH_M) - 3.0 * lap_idx:.1f}",
                "fl_tire_carcass_c": "74.0",
                "fl_mu_scale": "0.975",
                "fl_tire_wear_pct": "0.35",
                "rl_tire_wear_pct": "0.42",
                "fl_brake_bar": f"{72.0 * brk:.1f}",
                "fl_brake_disc_c": "310.0",
                "brake_eff_pedal": f"{brk:.3f}",
            })
        else:
            row.update({
                "lap": str(lap_idx + 1),
                "speed_kph": f"{v * 3.6:.3f}",
                "target_kph": f"{v_tgt * 3.6:.3f}",
                "offset_m": "0.0",
                "yaw_rate_deg_s": f"{math.degrees(yaw_rate):.3f}",
                "dt_ms": f"{dt * 1000.0:.3f}",
            })
        rows.append(row)

        x += vx * dt
        y += vy * dt
        heading += yaw_rate * dt
        v = max(12.0, v + a_long * dt)
        s += v * dt
        t += dt
    return rows, t


def run_self_test() -> int:
    """Verify parser, flying-lap isolation, geometry audit, physics limits, and outputs."""
    checks = 0

    def assert_check(cond: bool, msg: str) -> None:
        nonlocal checks
        if not cond:
            raise AssertionError(f"SELF-TEST FAIL: {msg}")
        checks += 1

    # 1. Physics model sanity checks
    v_plan_100, g_plan_100 = planner_corner_limit(100.0)
    v_phys_100, g_phys_100 = gt3_physical_corner_limit(100.0, GT3_SIM_SPEC)
    v_real_100, g_real_100 = gt3_physical_corner_limit(100.0, GT3_REAL_SLICK_SPEC)
    expected_plan_g = GT3_SIM_SPEC["planner_lat_use"] * GT3_SIM_SPEC["dry_mu"]
    assert_check(120.0 < v_plan_100 < 135.0 and abs(g_plan_100 - expected_plan_g) < 0.01,
                 f"Planner R=100m limit out of range: {v_plan_100:.1f} kph / {g_plan_100:.2f} g")
    assert_check(v_phys_100 > v_plan_100 + 10.0 and g_phys_100 > 1.65,
                 f"GT3 physical limit must exceed planner with aero: {v_phys_100:.1f} vs {v_plan_100:.1f}")
    # Retain the Step 9 comparison against the 1.44 baseline. The new race
    # compound is closer to the reference, so pin its calculated limit too.
    step9 = dict(GT3_SIM_SPEC, dry_mu=1.44, active_lat_scale=1.016,
                 load_slope=0.085, load_clamp_max=1.08, front_roll_share=0.52,
                 aero_front_share=0.44)
    v_step9, _ = gt3_physical_corner_limit(100.0, step9)
    assert_check(v_real_100 > v_step9 + 5.0 and abs(v_phys_100 - 146.65) < 0.05,
                 "Step 9 reference gap or DHE 100 m corner speed changed")
    assert_check(v_real_100 > v_phys_100 and g_real_100 > g_phys_100,
                 f"Real quali slick limit (mu=1.62) must exceed sim dry_mu=1.58: {v_real_100:.1f} vs {v_phys_100:.1f}")

    # 2. Track geometry parser check (if Silverstone.inl present in workspace)
    if DEFAULT_TRACK_INL.is_file():
        geom = parse_silverstone_inl(DEFAULT_TRACK_INL)
        assert_check(geom["samples"] == 2946, f"Expected 2946 samples, got {geom['samples']}")
        assert_check(abs(geom["centerline_length_m"] - 5891.0) < 1.0,
                     f"Unexpected length {geom['centerline_length_m']}")
        assert_check(len(geom["corners"]) == 15, f"Expected 15 corners, got {len(geom['corners'])}")
        assert_check(55.0 < geom["corners"]["Abbey"]["centerline_min_r4_m"] < 66.0,
                     f"Unexpected Abbey R4 {geom['corners']['Abbey']['centerline_min_r4_m']}")

    # 3. Synthetic 2-lap power.csv + trailing 1-row partial lap 3
    with tempfile.TemporaryDirectory(prefix="silverstone_bench_test_") as tmp:
        tmp_dir = Path(tmp)
        p_csv = tmp_dir / "power.csv"
        lap1_rows, t1 = _generate_synthetic_lap_rows(0, 0.0, 0.94, include_power_cols=True)
        lap2_rows, t2 = _generate_synthetic_lap_rows(1, t1, 1.00, include_power_cols=True)
        # Add 1-row lap 3 wrap tail to verify partial-lap rejection
        tail_row = dict(lap2_rows[0])
        tail_row["time_s"] = f"{t2:.6f}"
        tail_row["station_m"] = "0.8"
        all_rows = lap1_rows + lap2_rows + [tail_row]
        with p_csv.open("w", encoding="utf-8", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(all_rows[0].keys()))
            w.writeheader()
            w.writerows(all_rows)

        md_out = tmp_dir / "bench.md"
        json_out = tmp_dir / "bench.json"
        rep = analyze_capture(p_csv, track_inl=DEFAULT_TRACK_INL if DEFAULT_TRACK_INL.is_file() else None, label="SynthPower")
        assert_check(rep["total_complete_laps"] == 2, f"Expected 2 complete laps, got {rep['total_complete_laps']}")
        assert_check(rep["selected_lap"] == 2, f"Expected auto-selected flying lap 2, got {rep['selected_lap']}")
        assert_check(rep["all_lap_times_s"][1] < rep["all_lap_times_s"][0],
                     f"Lap 2 should be faster than Lap 1: {rep['all_lap_times_s']}")
        assert_check(len(rep["corners"]) == 15, f"Expected 15 corners, got {len(rep['corners'])}")
        assert_check(len(rep["straights"]) == 3, f"Expected 3 straights, got {len(rep['straights'])}")

        by_name = {c["corner"]: c for c in rep["corners"]}
        assert_check(85.0 <= by_name["Abbey"]["path_radius_m"] <= 115.0,
                     f"Synthetic Abbey radius expected ~100m, got {by_name['Abbey']['path_radius_m']}")
        assert_check("Mesh Geometry" in by_name["Abbey"]["diagnosis"],
                     f"Abbey R=100m vs R_real=150m should flag Mesh Geometry: {by_name['Abbey']['diagnosis']}")
        assert_check("AI Planner Cap" in by_name["Abbey"]["diagnosis"],
                     f"Abbey capped at 1.25g should flag AI Planner Cap: {by_name['Abbey']['diagnosis']}")
        assert_check(24.0 <= by_name["Village"]["path_radius_m"] <= 36.0,
                     f"Synthetic Village radius expected ~30m, got {by_name['Village']['path_radius_m']}")
        assert_check(by_name["Village"]["peak_brake_g"] > 1.35,
                     f"Synthetic Village braking G too low: {by_name['Village']['peak_brake_g']}")
        assert_check(rep["tire_thermal"]["below_operating_window"] is True,
                     "Synthetic cooled tire should flag below_operating_window")

        md_text = render_markdown(rep)
        md_out.write_text(md_text, encoding="utf-8")
        json_out.write_text(json.dumps(rep, indent=2), encoding="utf-8")
        assert_check(md_out.is_file() and "| **Abbey**" in md_out.read_text(encoding="utf-8"),
                     "Markdown output missing Abbey row")
        loaded = json.loads(json_out.read_text(encoding="utf-8"))
        assert_check(loaded["schema"] == SCHEMA and len(loaded["corners"]) == 15,
                     "JSON round-trip failed")

        # 4. Synthetic telemetry.csv fallback check
        t_csv = tmp_dir / "telemetry.csv"
        t1_rows, tt1 = _generate_synthetic_lap_rows(0, 0.0, 0.95, include_power_cols=False)
        t2_rows, _ = _generate_synthetic_lap_rows(1, tt1, 1.00, include_power_cols=False)
        with t_csv.open("w", encoding="utf-8", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=list(t1_rows[0].keys()))
            w.writeheader()
            w.writerows(t1_rows + t2_rows)
        rep_t = analyze_capture(t_csv, track_inl=None, label="SynthTelemetry")
        assert_check(rep_t["csv_kind"] == "telemetry" and rep_t["selected_lap"] == 2,
                     f"Telemetry fallback failed: kind={rep_t['csv_kind']} lap={rep_t['selected_lap']}")
        assert_check(len(rep_t["corners"]) == 15 and len(rep_t["straights"]) == 3,
                     "Telemetry fallback missing corners/straights")

    print(f"SILVERSTONE CORNER BENCH SELF-TEST PASS ({checks} checks)")
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Silverstone GP corner-by-corner GT3 telemetry benchmark."
    )
    parser.add_argument("--self-test", action="store_true", help="Run built-in synthetic verification suite.")
    parser.add_argument("--csv", type=Path, help="Path to power.csv, telemetry.csv, or capture directory.")
    parser.add_argument("--track-inl", type=Path, default=DEFAULT_TRACK_INL,
                        help="Path to Silverstone.inl (default: Source/UnrealTour/Track/Silverstone.inl).")
    parser.add_argument("--lap", type=int, default=None, help="Explicit 1-based lap index (default: auto flying lap).")
    parser.add_argument("--label", type=str, default="GT3 Silverstone", help="Label for report headers.")
    parser.add_argument("--markdown-out", type=Path, default=None, help="Write Markdown report to file.")
    parser.add_argument("--json-out", type=Path, default=None, help="Write JSON report to file.")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()

    if not args.csv:
        parser.error("--csv is required unless --self-test is specified.")

    report = analyze_capture(
        csv_path=args.csv,
        track_inl=args.track_inl,
        lap_override=args.lap,
        label=args.label,
    )
    _print_console_summary(report)

    if args.markdown_out:
        args.markdown_out.parent.mkdir(parents=True, exist_ok=True)
        args.markdown_out.write_text(render_markdown(report), encoding="utf-8")
        print(f"Wrote Markdown report: {args.markdown_out}")

    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"Wrote JSON report: {args.json_out}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
