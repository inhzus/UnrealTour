#!/usr/bin/env python3
"""Force consistency diagnostics and SVG evidence graphs for UnrealTour.

Reads a `power.csv` capture (optionally with its `game.log`) from the physics
overhaul and emits:
  * a Markdown + JSON evidence report,
  * standalone SVG force graphs (no third-party packages).

The diagnostics reconstruct the rigid-body force/torque balance from the
logged per-wheel forces:
  * longitudinal force identity   drive_N - brake_N - rolling_N == sum(Fx_wheel)
  * longitudinal balance          sum(Fx_body) - drag_N == m * a_long
  * lateral balance               sum(Fy_body) + aero_side_N == m * a_lat
  * vertical load balance         sum(load_N) == m * g + down_N + m * a_z
  * yaw moment balance            Mz_tire + aero_yaw_Nm == Izz * alpha + Izz * c * r
  * aero drag/downforce vs v^2, grip/friction-circle utilization, unit/sign checks.

`power.csv` velocities are world-frame (m/s); per-wheel fx/fy are wheel-frame
(N) and are rotated into the body frame using Ackermann steering from
`front_deg` (wheelbase 3.0 m, track 1.7 m, Ackermann factor 1.0). The steering
model is inferred from the capture by default (`--steering auto`).

Python 3 standard library only. Tested with Unreal Engine 5.9 bundled
Python 3.13 on Windows. `--self-test` builds a synthetic capture and proves
the parser, diagnostics, SVG output and legacy-header handling.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import shutil
import sys
import tempfile
from pathlib import Path

VERSION = "1.0"
WHEELS = ("fl", "fr", "rl", "rr")
WHEEL_LABEL = {"fl": "FL", "fr": "FR", "rl": "RL", "rr": "RR"}

# Defaults mirror Source/UnrealTour/Vehicle/Physics/{UltraDrive.h,TourMode.cpp}:
# FSpec::Mass = 2435 kg, UE gravity = 9.8 m/s^2, SU7 layout wheelbase 3.0 m,
# track 1.7 m (front arm 1.55 m, rear arm 1.45 m, half track 0.85 m),
# box inertia Z = 5611.863 kg m^2 (also logged by TOUR C4 reference inertia),
# Chassis->SetAngularDamping(0.0) (Step 12: artificial 0.68 s^-1 crutch removed).
DEFAULT_PARAMS = {
    "mass_kg": 2435.0,
    "gravity_mps2": 9.8,
    "wheelbase_m": 3.0,
    "track_m": 1.7,
    "front_arm_m": 1.55,
    "rear_arm_m": 1.45,
    "half_track_m": 0.85,
    "inertia_zz_kgm2": 5611.863,
    "angular_damping": 0.0,
    "air_density": 1.225,
    "cda_expected": 0.72,
    "down_area_baseline": 0.48,
    "gear_efficiency": 0.97,
    "inverter_efficiency": 0.928,
    "regen_efficiency": 0.80,
    "aux_kw": 2.0,
    "ackermann_factor": 1.0,
    "cda_range": (0.60, 0.85),
    "k_down_range": (0.40, 0.56),
}

# Huracan GT3 EVO2 profile (Source/UnrealTour/Vehicle/TourVehicleRegistry.cpp):
# Mass 1300 kg, wheelbase 2.65 m (front 1.54 m, rear 1.11 m), half-track 0.84 m,
# box inertia Z = 1300*(4.66^2+2.05^2)/12 = 2807.78 kg*m^2, CdA 0.95, ClA 2.40.
GT3_PARAMS = {
    **DEFAULT_PARAMS,
    "mass_kg": 1300.0,
    "wheelbase_m": 2.65,
    "track_m": 1.68,
    "front_arm_m": 1.54,
    "rear_arm_m": 1.11,
    "half_track_m": 0.84,
    "inertia_zz_kgm2": 1300.0 * (4.66 * 4.66 + 2.05 * 2.05) / 12.0,
    "cda_expected": 0.95,
    "down_area_baseline": 2.40,
    "cda_range": (0.80, 1.10),
    "k_down_range": (2.00, 2.90),
    "is_gt3": True,
}

# canonical -> accepted header spellings (normalised: BOM stripped, lower-case,
# whitespace removed). New columns may be appended freely; unknown columns are
# ignored and optional columns may be absent in older builds.
HEADER_ALIASES = {
    "time_s": ("time_s", "time", "t"),
    "dt_s": ("dt_s", "dt", "step_s"),
    "x_m": ("x_m", "x"),
    "y_m": ("y_m", "y"),
    "z_m": ("z_m", "z"),
    "vx_mps": ("vx_mps", "vx", "vx_m_s"),
    "vy_mps": ("vy_mps", "vy", "vy_m_s"),
    "vz_mps": ("vz_mps", "vz", "vz_m_s"),
    "yaw_deg": ("yaw_deg", "yaw"),
    "yaw_rate_dps": ("yaw_rate_dps", "yaw_rate_deg_s", "yawrate_dps"),
    "station_m": ("station_m", "station"),
    "throttle": ("throttle", "throttle_input"),
    "brake": ("brake", "brake_input"),
    "front_deg": ("front_deg", "steer_deg", "steer"),
    "contacts": ("contacts",),
    "drive_N": ("drive_n", "applied_drive_n"),
    "brake_N": ("brake_n",),
    "regen_N": ("regen_n",),
    "rolling_N": ("rolling_n",),
    "drag_N": ("drag_n",),
    "down_N": ("down_n",),
    "drive_kW": ("drive_kw",),
    "regen_kW": ("regen_kw",),
    "dc_kW": ("dc_kw",),
    "limit_kW": ("limit_kw",),
    "soc": ("soc",),
    "burst_MJ": ("burst_mj",),
    "front_rpm": ("front_rpm",),
    "rl_rpm": ("rl_rpm",),
    "rr_rpm": ("rr_rpm",),
    "front_Nm": ("front_nm",),
    "rl_Nm": ("rl_nm",),
    "rr_Nm": ("rr_nm",),
    "gear": ("gear",),
    "shift_cut": ("shift_cut",),
    "launch_scale": ("launch_scale",),
    "diff_mode": ("diff_mode",),
    "wx_rad": ("wx_rad",),
    "wy_rad": ("wy_rad",),
    "pitch_rate_dps": ("pitch_rate_dps",),
    "roll_rate_dps": ("roll_rate_dps",),
    "solver_substeps": ("solver_substeps", "substeps"),
    "state_hash": ("state_hash",),
    "physics_mode": ("physics_mode",),
    "pitch_deg": ("pitch_deg",),
    "roll_deg": ("roll_deg",),
    "body_slip_deg": ("body_slip_deg",),
    "aero_drag_N": ("aero_drag_n",),
    "aero_front_N": ("aero_front_n",),
    "aero_rear_N": ("aero_rear_n",),
    "aero_cop_m": ("aero_cop_m",),
    "aero_side_N": ("aero_side_n",),
    "aero_yaw_Nm": ("aero_yaw_nm",),
    "assist_tc_cut": ("assist_tc_cut",),
    "assist_drive_cut": ("assist_drive_cut",),
    "assist_esc_yaw_Nm": ("assist_esc_yaw_nm",),
    "assist_launch_scale": ("assist_launch_scale",),
    "assist_esc_active": ("assist_esc_active",),
    "assist_tc_active": ("assist_tc_active",),
    "steer_ffb": ("steer_ffb",),
    "steer_torque_Nm": ("steer_torque_nm",),
    "loop_force_lag_frames": ("loop_force_lag_frames",),
}
for _w in WHEELS:
    for _f in ("load_N", "vx_mps", "slip_rad", "kappa", "fx_N", "fy_N", "grip_N"):
        _c = f"{_w}_{_f}"
        HEADER_ALIASES[_c] = (_c.lower(),)
    for _f in ("deg", "travel_m", "vcomp_mps", "spring_N", "damper_N", "arb_N",
               "bump_N", "qx", "qy", "combined_g", "tire_temp_C", "tire_carcass_C",
               "tire_wear_pct", "tire_grain_pct", "mu_scale", "relax_alpha_deg",
               "relax_kappa", "align_torque_Nm", "camber_deg", "toe_deg",
               "brake_disc_C", "brake_fade", "abs_active",
               "contact_nx", "contact_ny", "contact_nz"):
        _c = f"{_w}_{_f}"
        HEADER_ALIASES[_c] = (_c.lower(),)

ALIAS_LOOKUP = {}
for _canon, _names in HEADER_ALIASES.items():
    for _name in _names:
        ALIAS_LOOKUP[_name] = _canon

REQUIRED_COLUMNS = (
    "time_s", "vx_mps", "vy_mps", "yaw_deg", "yaw_rate_dps", "front_deg",
    "drive_N", "brake_N", "rolling_N", "down_N",
)
ACTIVE_COLUMNS = tuple(HEADER_ALIASES.keys())


def _clean_header_name(raw: str) -> str:
    return raw.replace("\ufeff", "").strip().lower().replace(" ", "")


def _float(text: str):
    s = text.strip()
    if not s:
        return float("nan")
    try:
        return float(s)
    except ValueError:
        return float("nan")


# ---------------------------------------------------------------------------
# Capture loading
# ---------------------------------------------------------------------------

def read_capture(csv_path: Path):
    """Read power.csv by column name; tolerate BOM/whitespace/extra columns."""
    raw = csv_path.read_bytes()
    text = raw.decode("utf-8-sig", errors="replace")
    lines = [ln for ln in text.splitlines() if ln.strip() != ""]
    if not lines:
        raise ValueError(f"{csv_path}: empty file")
    # Pick delimiter from header.
    head_line = lines[0]
    counts = {",": head_line.count(","), ";": head_line.count(";"), "\t": head_line.count("\t")}
    delimiter = max(counts, key=counts.get)
    if counts[delimiter] == 0:
        delimiter = ","
    rows = list(csv.reader(lines, delimiter=delimiter))
    raw_header = rows[0]
    header_norm = [_clean_header_name(h) for h in raw_header]
    canon_at = {}
    duplicates = []
    unknown = []
    for idx, name in enumerate(header_norm):
        canon = ALIAS_LOOKUP.get(name)
        if canon is None:
            unknown.append(raw_header[idx].strip())
            continue
        if canon in canon_at:
            duplicates.append(raw_header[idx].strip())
            continue
        canon_at[canon] = idx
    missing_required = [c for c in REQUIRED_COLUMNS if c not in canon_at]
    if "drag_N" not in canon_at and "aero_drag_N" not in canon_at:
        missing_required.append("drag_N (or aero_drag_N)")
    if missing_required:
        raise ValueError(
            f"{csv_path}: missing required column(s): {', '.join(missing_required)}"
        )

    # Map the four-wheel groups: 'load' etc. are pseudo columns above.
    needed = set(canon_at.keys()) - {"load", "fx", "fy", "grip", "wheel_vx", "kappa", "slip"}
    wheel_cols = {}
    for w in WHEELS:
        for suffix, group in (("load_N", "load"), ("fx_N", "fx"), ("fy_N", "fy"),
                              ("grip_N", "grip"), ("vx_mps", "wheel_vx"),
                              ("kappa", "kappa"), ("slip_rad", "slip")):
            key = f"{w}_{suffix}"
            if key not in canon_at:
                raise ValueError(f"{csv_path}: missing required wheel column {key}")
            wheel_cols[(w, group)] = canon_at[key]
            needed.add(key)
    if "drag_N" not in needed and "aero_drag_N" in needed:
        # Older build logging only aero_drag_N: reuse it as drag_N.
        canon_at["drag_N"] = canon_at["aero_drag_N"]
        needed.add("drag_N")
    for w in WHEELS:
        for suffix in ("deg", "align_torque_Nm", "brake_fade", "abs_active",
                       "tire_temp_C", "mu_scale", "relax_alpha_deg", "relax_kappa",
                       "contact_nx", "contact_ny", "contact_nz"):
            key = f"{w}_{suffix}"
            if key in canon_at:
                needed.add(key)

    data = {canon: [] for canon in needed}
    state_hashes = []
    misaligned = 0
    invalid_numeric = 0
    bad_rows = 0
    header_len = len(raw_header)
    for row in rows[1:]:
        if len(row) != header_len:
            misaligned += 1
            if len(row) < header_len:
                row = row + [""] * (header_len - len(row))
            else:
                row = row[:header_len]
        ok = True
        for canon in needed:
            idx = canon_at[canon]
            if canon == "state_hash":
                continue
            val = _float(row[idx])
            if not math.isfinite(val):
                invalid_numeric += 1
                ok = False
            data[canon].append(val)
        if "state_hash" in canon_at:
            s = row[canon_at["state_hash"]].strip()
            try:
                state_hashes.append(int(float(s)) if s else 0)
            except ValueError:
                state_hashes.append(0)
        if "physics_mode" in data and not ok:
            pass
        if not ok:
            bad_rows += 1

    # Flatten per-wheel groups into named lists keyed by canonical names.
    flat = {}
    flat["state_hash"] = state_hashes
    for canon in needed:
        if canon == "state_hash":
            continue
        flat[canon] = data[canon]
    for w in WHEELS:
        for suffix, group in (("load_N", "load"), ("fx_N", "fx"), ("fy_N", "fy"),
                              ("grip_N", "grip"), ("vx_mps", "wheel_vx"),
                              ("kappa", "kappa"), ("slip_rad", "slip")):
            flat[f"{w}_{suffix}"] = data[f"{w}_{suffix}"]
    flat["_wheel_groups"] = wheel_cols

    info = {
        "path": str(csv_path),
        "bytes": len(raw),
        "header_field_count": header_len,
        "canonical_columns_present": sorted(k for k in canon_at if k not in
                                            ("load", "fx", "fy", "grip", "wheel_vx", "kappa", "slip")),
        "unknown_columns": unknown,
        "duplicate_columns": duplicates,
        "missing_optional_columns": [c for c in ACTIVE_COLUMNS
                                     if c not in canon_at and c not in REQUIRED_COLUMNS
                                     and c not in ("load", "fx", "fy", "grip", "wheel_vx", "kappa", "slip")],
        "missing_required_columns": missing_required,
        "misaligned_rows": misaligned,
        "invalid_numeric_values": invalid_numeric,
        "bad_rows": bad_rows,
        "delimiter": delimiter,
    }
    return flat, info


def parse_game_log(log_path: Path):
    info = {
        "path": str(log_path),
        "present": False,
        "command_line": None,
        "fps": None,
        "fixed_timestep": False,
        "benchmark": False,
        "physics_compat_flag": False,
        "mode_flag": None,
        "physics_mode": None,
        "mass_kg": None,
        "laps": [],
        "pass_markers": [],
        "aero_peak": None,
    }
    if log_path is None or not Path(log_path).exists():
        return info
    info["present"] = True
    text = Path(log_path).read_text(encoding="utf-8", errors="replace")
    for line in text.splitlines():
        if "LogInit: Command Line:" in line or ("LogCsvProfiler" in line and 'commandline="' in line):
            if info["command_line"] is None or "LogInit: Command Line:" in line:
                info["command_line"] = line.split("Command Line:", 1)[-1].strip() if "Command Line:" in line else line
        if "-FPS=" in line and info["fps"] is None:
            for token in line.replace('"', " ").split():
                if token.startswith("-FPS="):
                    try:
                        info["fps"] = float(token.split("=", 1)[1])
                    except ValueError:
                        pass
                    break
        if "-UseFixedTimeStep" in line:
            info["fixed_timestep"] = True
        if "-benchmark" in line:
            info["benchmark"] = True
        if "-TourPhysicsCompat" in line:
            info["physics_compat_flag"] = True
        if "-TourStraight" in line:
            info["mode_flag"] = "straight"
        elif "-TourAI" in line:
            info["mode_flag"] = "race"
        elif "-TourGroundCheck" in line:
            info["mode_flag"] = "ground-check"
        if "TOUR physics mode=" in line:
            info["physics_mode"] = line.split("TOUR physics mode=", 1)[1].strip().split()[0]
        if "TOUR ready," in line and "mass=" in line:
            try:
                info["mass_kg"] = float(line.split("mass=", 1)[1].strip().split()[0])
            except ValueError:
                pass
        if "TOUR AI lap=" in line:
            info["laps"].append(line.split("TOUR AI lap=", 1)[1].strip())
        for marker in ("TOUR AI PASS", "TOUR AI FAIL", "TOUR STRAIGHT PASS",
                       "TOUR STRAIGHT FAIL", "TOUR GROUND PASS"):
            if marker in line:
                info["pass_markers"].append(marker)
        if "TOUR AERO peak" in line:
            vals = {}
            for token in line.split("TOUR AERO peak", 1)[1].split():
                if "=" in token:
                    k, v = token.split("=", 1)
                    try:
                        vals[k] = float(v)
                    except ValueError:
                        vals[k] = v
            info["aero_peak"] = vals
    return info


# ---------------------------------------------------------------------------
# Physics reconstruction
# ---------------------------------------------------------------------------

def ackermann_pair(center_deg, params):
    """Mirror TourSteering::Ackermann (radians, clamped center, full Ackermann)."""
    wb = max(0.5, params["wheelbase_m"])
    track = max(0.5, params["track_m"])
    center = max(-1.2, min(1.2, math.radians(center_deg)))
    if abs(center) < 1e-9:
        return 0.0, 0.0
    sign = 1.0 if center >= 0 else -1.0
    ac = abs(center)
    radius = wb / max(1e-6, math.tan(ac))
    inner_full = math.atan2(wb, max(0.1, radius - track * 0.5))
    outer_full = math.atan2(wb, max(0.1, radius + track * 0.5))
    ack = max(0.0, min(1.0, params["ackermann_factor"]))
    inner = ac + ack * (inner_full - ac)
    outer = ac + ack * (outer_full - ac)
    return sign * inner, sign * outer


def wheel_deltas(steer_deg, steering_mode, params):
    if steering_mode != "ackermann" or abs(steer_deg) < 1e-9:
        return 0.0, 0.0
    inner, outer = ackermann_pair(steer_deg, params)
    if steer_deg >= 0:
        return outer, inner   # FL outer, FR inner for a right turn
    return inner, outer


def body_forces_at(i, d, deltas, params):
    """Return (Fx_body, Fy_body, Mz_tire, raw_sum_fx) for row i."""
    fl_d, fr_d = deltas
    steer = {"fl": fl_d, "fr": fr_d, "rl": 0.0, "rr": 0.0}
    arms = {
        "fl": (params["front_arm_m"], -params["half_track_m"]),
        "fr": (params["front_arm_m"], params["half_track_m"]),
        "rl": (-params["rear_arm_m"], -params["half_track_m"]),
        "rr": (-params["rear_arm_m"], params["half_track_m"]),
    }
    fx_total = fy_total = mz = raw_fx = 0.0
    for w in WHEELS:
        delta = steer[w]
        cs, sn = math.cos(delta), math.sin(delta)
        fx = d[f"{w}_fx_N"][i]
        fy = d[f"{w}_fy_N"][i]
        raw_fx += fx
        fxb = fx * cs - fy * sn
        fyb = fx * sn + fy * cs
        fx_total += fxb
        fy_total += fyb
        rx, ry = arms[w]
        mz += rx * fyb - ry * fxb
    return fx_total, fy_total, mz, raw_fx


def stats_of(values):
    n = len(values)
    if n == 0:
        return {"n": 0}
    abs_sorted = sorted(abs(v) for v in values)
    def pct(p):
        idx = min(n - 1, max(0, int(math.ceil(p * n)) - 1))
        return abs_sorted[idx]
    return {
        "n": n,
        "mean_signed": sum(values) / n,
        "mean_abs": sum(abs_sorted) / n,
        "rms": math.sqrt(sum(v * v for v in values) / n),
        "p50_abs": pct(0.50),
        "p90_abs": pct(0.90),
        "p95_abs": pct(0.95),
        "p99_abs": pct(0.99),
        "max_abs": abs_sorted[-1],
        "min_signed": min(values),
        "max_signed": max(values),
    }


def derive_capture(d, params, steering_mode):
    """Compute per-row body forces and per-interval residuals."""
    n = len(d["time_s"])
    deltas = []
    for i in range(n):
        deltas.append(wheel_deltas(d["front_deg"][i], steering_mode, params))
    fx_body = [0.0] * n
    fy_body = [0.0] * n
    mz_tire = [0.0] * n
    raw_fx = [0.0] * n
    sum_load = [0.0] * n
    util = {w: [0.0] * n for w in WHEELS}
    grip_sum = [0.0] * n
    for i in range(n):
        fxb, fyb, mz, rfx = body_forces_at(i, d, deltas[i], params)
        fx_body[i] = fxb
        fy_body[i] = fyb
        mz_tire[i] = mz
        raw_fx[i] = rfx
        ld = 0.0
        gs = 0.0
        for w in WHEELS:
            load = d[f"{w}_load_N"][i]
            grip = d[f"{w}_grip_N"][i]
            ld += load
            gs += grip
            # Guard against %.3f CSV decimal quantization noise (0.0005 N on a
            # 0.002 N unloaded inside-wheel denominator can round 0.989 -> 1.118).
            if grip > 0.1:
                util[w][i] = math.hypot(d[f"{w}_fx_N"][i], d[f"{w}_fy_N"][i]) / grip
            else:
                util[w][i] = 0.0
        sum_load[i] = ld
        grip_sum[i] = gs

    mass = params["mass_kg"]
    grav = params["gravity_mps2"]
    izz = params["inertia_zz_kgm2"]
    damping = params["angular_damping"]
    residual = {
        "long_N": [], "lat_N": [], "vert_N": [], "yaw_Nm": [],
        "long_fwd_N": [], "lat_fwd_N": [], "vert_fwd_N": [], "yaw_fwd_Nm": [],
        "id_N": [], "yaw_rate_consistency_dps": [], "time_mid_s": [],
        "a_long": [], "a_lat": [], "a_z": [],
    }
    ident = []
    a_long_row = [0.0] * n
    a_lat_row = [0.0] * n
    speed = [math.hypot(d["vx_mps"][i], d["vy_mps"][i]) for i in range(n)]
    side = d.get("aero_side_N")
    ayaw = d.get("aero_yaw_Nm")
    has_3d_normals = (
        "pitch_deg" in d and "roll_deg" in d
        and all(f"{w}_contact_nx" in d and f"{w}_contact_ny" in d and f"{w}_contact_nz" in d for w in WHEELS)
    )
    arms_3d = {
        "fl": (params["front_arm_m"], -params["half_track_m"]),
        "fr": (params["front_arm_m"], params["half_track_m"]),
        "rl": (-params["rear_arm_m"], -params["half_track_m"]),
        "rr": (-params["rear_arm_m"], params["half_track_m"]),
    }

    def forces_3d_at(row_idx, yaw_rad, pitch_rad, roll_rad):
        """Exact 3D world-frame tire + road-normal + aero projection matching TourContact.h.
        Reduces identically to the 2D flat-plane equations when contact_n == (0,0,1) and pitch==roll==0."""
        cy_l, sy_l = math.cos(yaw_rad), math.sin(yaw_rad)
        cp_l, sp_l = math.cos(pitch_rad), math.sin(pitch_rad)
        cr_l, sr_l = math.cos(roll_rad), math.sin(roll_rad)
        up_b = (-(cr_l * sp_l * cy_l + sr_l * sy_l), -(cr_l * sp_l * sy_l - sr_l * cy_l), cr_l * cp_l)
        rt_b = (sr_l * sp_l * cy_l - cr_l * sy_l, sr_l * sp_l * sy_l + cr_l * cy_l, -sr_l * cp_l)
        fl_d, fr_d = deltas[row_idx]
        st = {"fl": fl_d, "fr": fr_d, "rl": 0.0, "rr": 0.0}
        fx_w = fy_w = fz_w = mz_z = 0.0
        for w in WHEELS:
            cd, sd = math.cos(st[w]), math.sin(st[w])
            lx, ly = cy_l * cd - sy_l * sd, sy_l * cd + cy_l * sd
            nx, ny, nz = d[f"{w}_contact_nx"][row_idx], d[f"{w}_contact_ny"][row_idx], d[f"{w}_contact_nz"][row_idx]
            nl = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nl > 1e-9:
                nx, ny, nz = nx / nl, ny / nl, nz / nl
            else:
                nx, ny, nz = 0.0, 0.0, 1.0
            d_ln = lx * nx + ly * ny
            px, py, pz = lx - nx * d_ln, ly - ny * d_ln, -nz * d_ln
            pl = math.sqrt(px * px + py * py + pz * pz)
            if pl > 1e-9:
                px, py, pz = px / pl, py / pl, pz / pl
            else:
                px, py, pz = lx, ly, 0.0
            qx = ny * pz - nz * py
            qy = nz * px - nx * pz
            qz = nx * py - ny * px
            ql = math.sqrt(qx * qx + qy * qy + qz * qz)
            if ql > 1e-9:
                qx, qy, qz = qx / ql, qy / ql, qz / ql
            wfx = d[f"{w}_fx_N"][row_idx]
            wfy = d[f"{w}_fy_N"][row_idx]
            wfn = d[f"{w}_load_N"][row_idx]
            wx = px * wfx + qx * wfy + nx * wfn
            wy = py * wfx + qy * wfy + ny * wfn
            wz = pz * wfx + qz * wfy + nz * wfn
            fx_w += wx; fy_w += wy; fz_w += wz
            rx_a, ry_a = arms_3d[w]
            ax_w = rx_a * cy_l - ry_a * sy_l
            ay_w = rx_a * sy_l + ry_a * cy_l
            mz_z += ax_w * wy - ay_w * wx
        v2 = math.hypot(d["vx_mps"][row_idx], d["vy_mps"][row_idx])
        dr = d["drag_N"][row_idx]
        dn = d["down_N"][row_idx]
        sd_a = side[row_idx] if side is not None else 0.0
        ay_a = ayaw[row_idx] if ayaw is not None else 0.0
        if v2 > 1e-6:
            fx_w -= dr * d["vx_mps"][row_idx] / v2
            fy_w -= dr * d["vy_mps"][row_idx] / v2
        fx_w += -up_b[0] * dn + rt_b[0] * sd_a
        fy_w += -up_b[1] * dn + rt_b[1] * sd_a
        fz_w += -up_b[2] * dn + rt_b[2] * sd_a
        mz_z += ay_a
        f_long = fx_w * cy_l + fy_w * sy_l
        f_lat = -fx_w * sy_l + fy_w * cy_l
        return f_long, f_lat, fz_w, mz_z

    for i in range(n - 1):
        t0, t1 = d["time_s"][i], d["time_s"][i + 1]
        dt = d["dt_s"][i] if "dt_s" in d else (t1 - t0)
        if not (math.isfinite(dt) and dt > 0.0) or not (t1 > t0):
            dt = t1 - t0
        if not (math.isfinite(dt) and dt > 0.0):
            continue
        yaw = math.radians(d["yaw_deg"][i])
        cy, sy = math.cos(yaw), math.sin(yaw)
        ax = (d["vx_mps"][i + 1] - d["vx_mps"][i]) / dt
        ay = (d["vy_mps"][i + 1] - d["vy_mps"][i]) / dt
        az = (d["vz_mps"][i + 1] - d["vz_mps"][i]) / dt if "vz_mps" in d else 0.0
        a_long = ax * cy + ay * sy
        a_lat = -ax * sy + ay * cy
        a_long_row[i] = a_long
        a_lat_row[i] = a_lat
        drag0 = d["drag_N"][i]
        drag1 = d["drag_N"][i + 1]
        side0 = side[i] if side is not None else 0.0
        side1 = side[i + 1] if side is not None else 0.0
        down0 = d["down_N"][i]
        down1 = d["down_N"][i + 1]
        mz0 = mz_tire[i] + (ayaw[i] if ayaw is not None else 0.0)
        mz1 = mz_tire[i + 1] + (ayaw[i + 1] if ayaw is not None else 0.0)
        r0 = math.radians(d["yaw_rate_dps"][i])
        r1 = math.radians(d["yaw_rate_dps"][i + 1])
        alpha = (r1 - r0) / dt
        # When ContactSim owns the substepped solve (loop_force_lag_frames == 1),
        # row i+1 logs the exact substep-averaged force ledger that moved v[i]->v[i+1].
        # Legacy/straight captures (lag == 0 or absent) use the trapezoid average.
        lag_col = d.get("loop_force_lag_frames")
        use_ledger_bwd = (lag_col is not None and lag_col[i + 1] >= 0.5)
        use_3d = has_3d_normals and use_ledger_bwd and (
            abs(d["pitch_deg"][i + 1]) > 0.25 or abs(d["roll_deg"][i + 1]) > 0.25
            or any(abs(d[f"{w}_contact_nz"][i + 1] - 1.0) > 1e-4 for w in WHEELS)
        )
        if use_3d:
            pitch_m = math.radians(0.5 * (d["pitch_deg"][i] + d["pitch_deg"][i + 1]))
            roll_m = math.radians(0.5 * (d["roll_deg"][i] + d["roll_deg"][i + 1]))
            f3_long, f3_lat, f3_z, f3_mz = forces_3d_at(i + 1, yaw, pitch_m, roll_m)
            residual["long_N"].append(f3_long - mass * a_long)
            residual["lat_N"].append(mass * a_lat - f3_lat)
            residual["vert_N"].append(f3_z - mass * grav - mass * az)
            residual["yaw_Nm"].append(f3_mz - (izz * alpha + izz * damping * 0.5 * (r0 + r1)))
        else:
            avg_fx = fx_body[i + 1] if use_ledger_bwd else 0.5 * (fx_body[i] + fx_body[i + 1])
            avg_fy = fy_body[i + 1] if use_ledger_bwd else 0.5 * (fy_body[i] + fy_body[i + 1])
            avg_load = sum_load[i + 1] if use_ledger_bwd else 0.5 * (sum_load[i] + sum_load[i + 1])
            avg_mz = mz1 if use_ledger_bwd else 0.5 * (mz0 + mz1)
            avg_drag = drag1 if use_ledger_bwd else 0.5 * (drag0 + drag1)
            avg_side = side1 if use_ledger_bwd else 0.5 * (side0 + side1)
            avg_down = down1 if use_ledger_bwd else 0.5 * (down0 + down1)
            residual["long_N"].append(avg_fx - avg_drag - mass * a_long)
            residual["lat_N"].append(mass * a_lat - (avg_fy + avg_side))
            residual["vert_N"].append(avg_load - (mass * grav + avg_down) - mass * az)
            residual["yaw_Nm"].append(avg_mz - (izz * alpha + izz * damping * 0.5 * (r0 + r1)))
        # Forward estimator (row i force vs interval velocity change) for reference.
        residual["long_fwd_N"].append(fx_body[i] - drag0 - mass * a_long)
        residual["lat_fwd_N"].append(mass * a_lat - (fy_body[i] + side0))
        residual["vert_fwd_N"].append(sum_load[i] - (mass * grav + down0) - mass * az)
        residual["yaw_fwd_Nm"].append(mz0 - (izz * alpha + izz * damping * r0))
        residual["a_long"].append(a_long)
        residual["a_lat"].append(a_lat)
        residual["a_z"].append(az)
        residual["time_mid_s"].append(ref_time_mid := 0.5 * (t0 + t1))
        # yaw rate sign/unit check: finite difference of yaw_deg vs logged r.
        dyaw = math.radians(d["yaw_deg"][i + 1] - d["yaw_deg"][i])
        while dyaw > math.pi:
            dyaw -= 2.0 * math.pi
        while dyaw < -math.pi:
            dyaw += 2.0 * math.pi
        residual["yaw_rate_consistency_dps"].append(
            math.degrees(dyaw / dt) - 0.5 * (d["yaw_rate_dps"][i] + d["yaw_rate_dps"][i + 1])
        )
    for i in range(n):
        ident.append(d["drive_N"][i] - d["brake_N"][i] - d["rolling_N"][i] - raw_fx[i])
    residual["id_N"] = ident
    # last row carries previous acceleration for segmentation fallback
    if n > 1:
        a_long_row[n - 1] = a_long_row[n - 2]
        a_lat_row[n - 1] = a_lat_row[n - 2]
    return {
        "deltas": deltas,
        "fx_body": fx_body,
        "fy_body": fy_body,
        "mz_tire": mz_tire,
        "raw_fx": raw_fx,
        "sum_load": sum_load,
        "grip_sum": grip_sum,
        "util": util,
        "speed_mps": speed,
        "a_long_row": a_long_row,
        "a_lat_row": a_lat_row,
        "residual": residual,
    }


def infer_steering(d, params, forced="auto"):
    if forced in ("ackermann", "straight"):
        return forced, {"mode": forced, "method": "forced by CLI"}
    n = len(d["time_s"])
    step = max(1, n // 1500)
    samples = list(range(0, max(0, n - 1), step))
    scores = {}
    mass = params["mass_kg"]
    for mode in ("ackermann", "straight"):
        vals = []
        for i in samples:
            # quick single-row comparison: body force at i vs interval acceleration
            # with the same 1.55/1.45/0.85 arms is unnecessary for the score.
            fxb, fyb, _mz, _raw = body_forces_at(i, d, wheel_deltas(d["front_deg"][i], mode, params), params)
            t0, t1 = d["time_s"][i], d["time_s"][i + 1]
            dt = d["dt_s"][i] if "dt_s" in d else (t1 - t0)
            if not (math.isfinite(dt) and dt > 0):
                continue
            yaw = math.radians(d["yaw_deg"][i])
            cy, sy = math.cos(yaw), math.sin(yaw)
            ax = (d["vx_mps"][i + 1] - d["vx_mps"][i]) / dt
            ay = (d["vy_mps"][i + 1] - d["vy_mps"][i]) / dt
            a_long = ax * cy + ay * sy
            vals.append(abs(fxb - d["drag_N"][i] - mass * a_long))
        vals.sort()
        scores[mode] = vals[len(vals) // 2] if vals else float("inf")
    ack, straight = scores["ackermann"], scores["straight"]
    if ack < straight * 0.85:
        chosen = "ackermann"
    elif straight < ack * 0.85:
        chosen = "straight"
    else:
        chosen = "ackermann"
    return chosen, {
        "mode": chosen,
        "method": "inferred by longitudinal residual p50 (ackermann vs straight wheels)",
        "ackermann_p50_N": ack,
        "straight_p50_N": straight,
    }


# ---------------------------------------------------------------------------
# Segments, aero, checks
# ---------------------------------------------------------------------------

def find_segments(mask, times, min_duration, merge_gap=0.12):
    n = len(mask)
    runs = []
    i = 0
    while i < n:
        if not mask[i]:
            i += 1
            continue
        j = i
        while j + 1 < n and mask[j + 1]:
            j += 1
        runs.append([i, j])
        i = j + 1
    merged = []
    for run in runs:
        if merged and times[run[0]] - times[merged[-1][1]] <= merge_gap:
            merged[-1][1] = run[1]
        else:
            merged.append(run)
    out = []
    for a, b in merged:
        duration = times[b] - times[a]
        if duration >= min_duration:
            out.append((a, b))
    return out


def segment_metrics(kind, a, b, d, deriv):
    times = d["time_s"]
    speed_kph = [v * 3.6 for v in deriv["speed_mps"]]
    def peak(key, lo=a, hi=b):
        seg = deriv["d"][key][lo:hi + 1]
        return max(seg) if seg else 0.0
    seg_speed = speed_kph[a:b + 1]
    seg_alat = [abs(v) for v in deriv["a_lat_row"][a:b + 1]]
    seg_along = deriv["a_long_row"][a:b + 1]
    seg_yaw = [abs(d["yaw_rate_dps"][i]) for i in range(a, b + 1)]
    seg_steer = [abs(d["front_deg"][i]) for i in range(a, b + 1)]
    seg_drive = [d["drive_N"][i] for i in range(a, b + 1)]
    seg_brake = [d["brake_N"][i] for i in range(a, b + 1)]
    seg_drag = [d["drag_N"][i] for i in range(a, b + 1)]
    out = {
        "kind": kind,
        "start_row": a,
        "end_row": b,
        "t_start_s": round(times[a], 3),
        "t_end_s": round(times[b], 3),
        "duration_s": round(times[b] - times[a], 3),
        "v_start_kph": round(seg_speed[0], 2),
        "v_end_kph": round(seg_speed[-1], 2),
        "v_peak_kph": round(max(seg_speed), 2),
        "peak_drive_N": round(max(seg_drive), 1),
        "peak_brake_N": round(max(seg_brake), 1),
        "peak_drag_N": round(max(seg_drag), 1),
        "max_abs_front_deg": round(max(seg_steer), 3),
        "max_abs_yaw_rate_dps": round(max(seg_yaw), 2),
        "max_abs_a_lat_g": round(max(seg_alat) / 9.8, 3),
        "mean_a_long_g": round(sum(seg_along) / len(seg_along) / 9.8, 3),
        "mean_a_lat_g": round(sum(deriv["a_lat_row"][a:b + 1]) / len(seg_along) / 9.8, 3),
    }
    return out


def detect_segments(d, deriv, log_info):
    times = d["time_s"]
    n = len(times)
    throttle = d.get("throttle")
    brake = d.get("brake")
    if throttle is None:
        throttle = [0.0] * n
    if brake is None:
        brake = [0.0] * n
    speed = deriv["speed_mps"]
    accel_mask = [
        (throttle[i] > 0.5 and brake[i] < 0.05 and d["drive_N"][i] > 100.0
         and deriv["a_long_row"][i] > -0.5)
        for i in range(n)
    ]
    brake_mask = [
        (brake[i] > 0.05 and (d["brake_N"][i] > 200.0 or deriv["a_long_row"][i] < -0.5))
        for i in range(n)
    ]
    corner_mask = [
        (abs(deriv["a_lat_row"][i]) > 3.0
         or abs(d["yaw_rate_dps"][i]) > 10.0
         or (abs(d["front_deg"][i]) > 2.5 and speed[i] > 8.0))
        for i in range(n)
    ]
    modes = {"accelerating": (accel_mask, 0.6), "braking": (brake_mask, 0.25),
             "cornering": (corner_mask, 0.4)}
    result = {}
    for kind, (mask, min_d) in modes.items():
        segs = find_segments(mask, times, min_d)
        metrics = []
        for a, b in segs:
            m = segment_metrics(kind, a, b, d, {
                "d": d, "speed_mps": deriv["speed_mps"],
                "a_lat_row": deriv["a_lat_row"], "a_long_row": deriv["a_long_row"],
            })
            metrics.append(m)
        # keep all in JSON but report top 8 by duration for readability
        result[kind] = metrics
    return result


def aero_analysis(d, params):
    rho = params["air_density"]
    n = len(d["time_s"])
    cda = []
    kdown = []
    front_share = []
    drag_down_neg = 0
    max_drag_aero_diff = None
    aero_drag = d.get("aero_drag_N")
    down_diffs = None
    af = d.get("aero_front_N")
    ar = d.get("aero_rear_N")
    if af is not None and ar is not None:
        down_diffs = [d["down_N"][i] - (af[i] + ar[i]) for i in range(n)]
    for i in range(n):
        v = math.hypot(d["vx_mps"][i], d["vy_mps"][i])
        if d["drag_N"][i] < -1.0 or d["down_N"][i] < -1.0:
            drag_down_neg += 1
        if aero_drag is not None:
            diff = abs(d["drag_N"][i] - aero_drag[i])
            if max_drag_aero_diff is None or diff > max_drag_aero_diff:
                max_drag_aero_diff = diff
        if v > 15.0:
            q = 0.5 * rho * v * v
            if q > 1e-6:
                cda.append(d["drag_N"][i] / q)
                kdown.append(d["down_N"][i] / q)
                if af is not None and ar is not None and (af[i] + ar[i]) > 1.0:
                    front_share.append(af[i] / (af[i] + ar[i]))
    out = {
        "v_min_fit_mps": 15.0,
        "samples": len(cda),
        "cda_median_m2": None,
        "cda_p05_m2": None,
        "cda_p95_m2": None,
        "k_down_median_m2": None,
        "k_down_p05_m2": None,
        "k_down_p95_m2": None,
        "front_share_median": None,
        "max_drag_vs_aero_drag_N": max_drag_aero_diff,
        "max_down_vs_front_rear_N": max(abs(v) for v in down_diffs) if down_diffs else None,
        "negative_drag_or_down_rows": drag_down_neg,
        "expected_cda_m2": params["cda_expected"],
        "expected_down_area_baseline_m2": params["down_area_baseline"],
    }
    def pctl(vals, p):
        if not vals:
            return None
        s = sorted(vals)
        idx = min(len(s) - 1, max(0, int(math.ceil(p * len(s))) - 1))
        return s[idx]
    if cda:
        out.update({
            "cda_median_m2": pctl(cda, 0.5),
            "cda_p05_m2": pctl(cda, 0.05),
            "cda_p95_m2": pctl(cda, 0.95),
            "k_down_median_m2": pctl(kdown, 0.5),
            "k_down_p05_m2": pctl(kdown, 0.05),
            "k_down_p95_m2": pctl(kdown, 0.95),
        })
    if front_share:
        out["front_share_median"] = pctl(front_share, 0.5)
    return out


def make_check(check_id, label, status, metrics, tolerance, detail=""):
    return {
        "id": check_id,
        "label": label,
        "status": status,
        "metrics": metrics,
        "tolerance": tolerance,
        "detail": detail,
    }


def evaluate_capture(capture_dir: Path, log_path: Path, params, steering_override="auto"):
    csv_path = capture_dir / "power.csv" if capture_dir.is_dir() else capture_dir
    if not csv_path.exists():
        raise ValueError(f"power.csv not found: {csv_path}")
    d, schema = read_capture(csv_path)
    if log_path is None:
        log_path = csv_path.with_name("game.log")
    log_info = parse_game_log(log_path)
    if log_info.get("mass_kg") and params.get("_mass_from_cli") is not True:
        detected_mass = float(log_info["mass_kg"])
        if detected_mass < 1600.0:
            params = dict(GT3_PARAMS)
        else:
            params = dict(params)
        params["mass_kg"] = detected_mass
        params["_mass_source"] = f"game.log mass={log_info['mass_kg']}"
    elif "_mass_source" not in params:
        params = dict(params)
        params["_mass_source"] = "default TourUltra::FSpec::Mass"
    n = len(d["time_s"])
    if n == 0:
        raise ValueError(f"{csv_path}: no data rows")
    steering_mode, steering_info = infer_steering(d, params, steering_override)
    deriv = derive_capture(d, params, steering_mode)
    res = deriv["residual"]
    W = params["mass_kg"] * params["gravity_mps2"]
    checks = []
    warnings = []

    # --- schema / time integrity -------------------------------------------
    times = d["time_s"]
    non_monotonic = sum(1 for i in range(n - 1) if not (times[i + 1] > times[i]))
    dt_col = d.get("dt_s")
    dt_mismatch = 0
    if dt_col is not None:
        for i in range(n - 1):
            gap = times[i + 1] - times[i]
            if abs(dt_col[i] - gap) > 1e-4:
                dt_mismatch += 1
    schema_ok = (schema["misaligned_rows"] == 0 and schema["invalid_numeric_values"] == 0
                 and non_monotonic == 0 and dt_mismatch == 0)
    checks.append(make_check(
        "schema_and_time", "Header schema, row integrity and time base", "PASS" if schema_ok else "FAIL",
        {
            "rows": n,
            "header_columns": schema["header_field_count"],
            "unknown_columns": len(schema["unknown_columns"]),
            "misaligned_rows": schema["misaligned_rows"],
            "invalid_numeric_values": schema["invalid_numeric_values"],
            "non_monotonic_times": non_monotonic,
            "dt_mismatch_rows": dt_mismatch,
            "duration_s": round(times[-1] - times[0], 4),
            "median_dt_s": round(sorted(times[i + 1] - times[i] for i in range(n - 1))[(n - 2) // 2], 8) if n > 1 else None,
            "median_rate_hz": round(1.0 / sorted(times[i + 1] - times[i] for i in range(n - 1))[(n - 2) // 2], 3) if n > 1 else None,
        },
        "misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s",
        "",
    ))
    if schema["missing_optional_columns"]:
        warnings.append("Columns absent in this build (optionally logged): "
                        + ", ".join(schema["missing_optional_columns"]))
    if schema["unknown_columns"]:
        warnings.append(f"{len(schema['unknown_columns'])} unknown column(s) ignored: "
                        + ", ".join(schema["unknown_columns"][:8])
                        + (" ..." if len(schema["unknown_columns"]) > 8 else ""))
    if not log_info["present"]:
        warnings.append("game.log not found; capture metadata limited to power.csv")

    # --- force identity ----------------------------------------------------
    id_stats = stats_of(res["id_N"])
    id_ok = id_stats["max_abs"] <= 0.5
    checks.append(make_check(
        "force_identity", "Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel)",
        "PASS" if id_ok else "FAIL",
        id_stats, "max abs residual <= 0.5 N",
        "Active mode logs AppliedDriveN in drive_N; compat mode logs DriveN.",
    ))

    # --- longitudinal balance ---------------------------------------------
    long_stats = stats_of(res["long_N"])
    long_out10 = sum(1 for v in res["long_N"] if abs(v) > 0.10 * W) / max(1, len(res["long_N"]))
    long_ok = (long_stats["p50_abs"] <= 0.01 * W and long_stats["p95_abs"] <= 0.03 * W
               and long_stats["p99_abs"] <= 0.08 * W and long_out10 <= 0.01)
    checks.append(make_check(
        "longitudinal_balance", "sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces)",
        "PASS" if long_ok else "FAIL",
        {**long_stats, "outlier_frac_gt10pctW": long_out10,
         "weight_N": W, "p95_pct_weight": 100.0 * long_stats["p95_abs"] / W,
         "p99_pct_weight": 100.0 * long_stats["p99_abs"] / W},
        "p50<=1%W, p95<=3%W, p99<=8%W, frac(|r|>10%W)<=1%",
        "Trapezoid of rows i,i+1 because power.csv logs interval-start forces; spikes at instantaneous ABS/TC cuts are expected.",
    ))

    # --- lateral balance ---------------------------------------------------
    lat_stats = stats_of(res["lat_N"])
    lat_ok = lat_stats["p95_abs"] <= 0.02 * W and lat_stats["p99_abs"] <= 0.05 * W
    checks.append(make_check(
        "lateral_balance", "sum(Fy_body) + aero_side_N == m * a_lat",
        "PASS" if lat_ok else "FAIL",
        {**lat_stats, "p95_pct_weight": 100.0 * lat_stats["p95_abs"] / W,
         "p99_pct_weight": 100.0 * lat_stats["p99_abs"] / W},
        "p95<=2%W, p99<=5%W",
        "Body-frame acceleration from world velocity derivative rotated by yaw; wheel Fy rotated by Ackermann steer.",
    ))
    if d.get("aero_side_N") is None:
        warnings.append("aero_side_N not logged: lateral balance assumes 0 side force (reported as such).")

    # --- vertical load -----------------------------------------------------
    vert_stats = stats_of(res["vert_N"])
    vert_out10 = sum(1 for v in res["vert_N"] if abs(v) > 0.10 * W) / max(1, len(res["vert_N"]))
    vert_ok = (vert_stats["p50_abs"] <= 0.005 * W and vert_stats["p99_abs"] <= 0.02 * W
               and vert_out10 <= 0.005)
    checks.append(make_check(
        "vertical_load", "sum(load_N) == m*g + down_N + m*a_z",
        "PASS" if vert_ok else "FAIL",
        {**vert_stats, "outlier_frac_gt10pctW": vert_out10,
         "gravity_mps2": params["gravity_mps2"],
         "p99_pct_weight": 100.0 * vert_stats["p99_abs"] / W},
        "p50<=0.5%W, p99<=2%W, frac(|r|>10%W)<=0.5%",
        "Uses UE gravity 9.8 m/s^2 and includes vertical acceleration m*a_z.",
    ))
    # peak loads vs weight + downforce (+ vertical inertial force m*a_z)
    peak_idx = max(range(n), key=lambda i: deriv["sum_load"][i])
    peak_load = deriv["sum_load"][peak_idx]
    peak_down = d["down_N"][peak_idx]
    peak_az = 0.0
    if "vz_mps" in d and peak_idx > 0:
        dt_p = d["dt_s"][peak_idx - 1] if "dt_s" in d else (times[peak_idx] - times[peak_idx - 1])
        if math.isfinite(dt_p) and dt_p > 0.0:
            peak_az = (d["vz_mps"][peak_idx] - d["vz_mps"][peak_idx - 1]) / dt_p
    peak_expected = params["mass_kg"] * params["gravity_mps2"] + peak_down + params["mass_kg"] * peak_az
    peak_speed_kph = 3.6 * deriv["speed_mps"][peak_idx]
    peak_excess = peak_load - peak_expected
    # On 3D sloped/banked circuits (e.g. Spa Eau Rouge/Raidillon), use the exact 3D vertical
    # equilibrium residual at peak_idx when contact normals are logged (bit-identical when flat).
    if ("pitch_deg" in d and "roll_deg" in d and peak_idx > 0
            and all(f"{w}_contact_nz" in d for w in WHEELS)
            and any(abs(d[f"{w}_contact_nz"][peak_idx] - 1.0) > 1e-4 for w in WHEELS)):
        peak_excess = res["vert_N"][min(peak_idx - 1, len(res["vert_N"]) - 1)]
        peak_expected = peak_load - peak_excess
    peak_ok = abs(peak_excess) <= 0.05 * W
    checks.append(make_check(
        "peak_load_vs_weight_downforce",
        "Peak total tire load vs m*g + downforce at the same instant",
        "PASS" if peak_ok else "FAIL",
        {
            "peak_total_load_N": round(peak_load, 1),
            "peak_Mg_plus_downforce_N": round(peak_expected, 1),
            "excess_N": round(peak_excess, 1),
            "excess_pct_weight": round(100.0 * peak_excess / W, 3),
            "ratio": round(peak_load / peak_expected, 4) if peak_expected > 0 else None,
            "peak_row": peak_idx,
            "peak_time_s": round(times[peak_idx], 3),
            "peak_speed_kph": round(peak_speed_kph, 2),
            "peak_downforce_N": round(peak_down, 1),
            "max_downforce_N": round(max(d["down_N"]), 1),
            "max_downforce_kph": round(3.6 * deriv["speed_mps"][max(
                range(n), key=lambda i: d["down_N"][i])], 2),
        },
        "|peak_load - (m*g + down_N)| <= 5%W at peak instant",
        "Transient vertical acceleration is reported separately in vertical_load.",
    ))
    # static weight check (settled standstill samples)
    static_vals = [deriv["sum_load"][i] for i in range(n)
                   if deriv["speed_mps"][i] < 0.05 and times[i] > 0.5]
    static_info = {"samples": len(static_vals), "median_load_N": None,
                   "expected_weight_N": round(W, 3), "error_N": None}
    if static_vals:
        s = sorted(static_vals)
        med = s[len(s) // 2]
        static_info.update({"median_load_N": round(med, 2),
                            "error_N": round(med - W, 2),
                            "error_pct": round(100.0 * (med - W) / W, 3)})
        static_ok = abs(med - W) <= 0.01 * W
        checks.append(make_check(
            "static_weight", "Static load sum at standstill vs m*g", "PASS" if static_ok else "FAIL",
            static_info, "|median - m*g| <= 1%W",
            f"{len(static_vals)} settled rows with |v|<0.05 m/s.",
        ))
    else:
        static_info["status"] = "not logged (no settled standstill rows)"

    # --- yaw balance -------------------------------------------------------
    yaw_stats = stats_of(res["yaw_Nm"])
    yaw_ok = (yaw_stats["p50_abs"] <= 150.0 and yaw_stats["p95_abs"] <= 500.0
              and yaw_stats["p99_abs"] <= 1500.0)
    checks.append(make_check(
        "yaw_balance", "Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r",
        "PASS" if yaw_ok else "FAIL",
        {**yaw_stats, "inertia_zz_kgm2": params["inertia_zz_kgm2"],
         "angular_damping_per_s": params["angular_damping"]},
        "p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm",
        "Izz from chassis box inertia (TOUR C4 reference inertia Z=5611.863); damping 0.0 from TourMode.cpp (Step 12).",
    ))
    if d.get("aero_yaw_Nm") is None:
        warnings.append("aero_yaw_Nm not logged: yaw balance assumes 0 aero yaw moment.")
    if d.get("align_torque_Nm") is None and not any(f"{w}_align_torque_Nm" in d for w in WHEELS):
        pass
    else:
        warnings.append("Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.")

    # --- aero --------------------------------------------------------------
    aero = aero_analysis(d, params)
    aero_sub_status = []
    aero_ok = True
    if aero["samples"] == 0:
        aero_status = "not logged"
        aero_detail = "No samples above 15 m/s for drag/downforce vs v^2 fit."
    else:
        cda_lo, cda_hi = params.get("cda_range", (0.60, 0.85))
        kd_lo, kd_hi = params.get("k_down_range", (0.40, 0.56))
        if not (cda_lo <= aero["cda_median_m2"] <= cda_hi):
            aero_ok = False
            aero_sub_status.append(f"CdA median {aero['cda_median_m2']:.4f} outside [{cda_lo:.2f},{cda_hi:.2f}]")
        if not (kd_lo <= aero["k_down_median_m2"] <= kd_hi):
            aero_ok = False
            aero_sub_status.append(f"downforce coefficient {aero['k_down_median_m2']:.4f} outside [{kd_lo:.2f},{kd_hi:.2f}]")
        if aero["max_drag_vs_aero_drag_N"] is not None and aero["max_drag_vs_aero_drag_N"] > 1.0:
            aero_ok = False
            aero_sub_status.append("drag_N != aero_drag_N by >1 N")
        if aero["max_down_vs_front_rear_N"] is not None and aero["max_down_vs_front_rear_N"] > 1.0:
            aero_ok = False
            aero_sub_status.append("down_N != aero_front_N + aero_rear_N by >1 N")
        if aero["front_share_median"] is not None and not (0.25 <= aero["front_share_median"] <= 0.55):
            aero_ok = False
            aero_sub_status.append(f"front downforce share {aero['front_share_median']:.3f} outside [0.25,0.55]")
        if aero["negative_drag_or_down_rows"] > 0:
            aero_ok = False
            aero_sub_status.append("negative drag_N or down_N rows present")
        aero_status = "PASS" if aero_ok else "FAIL"
        aero_detail = "CdA median in [0.60,0.85] m^2, downforce coefficient in [0.40,0.56] m^2, cross-checks <=1 N."
    checks.append(make_check(
        "aero_speed2", "Aero drag/downforce scale with v^2", aero_status, aero,
        "CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N",
        aero_detail + (" " + "; ".join(aero_sub_status) if aero_sub_status else ""),
    ))
    if d.get("aero_drag_N") is None:
        warnings.append("aero_drag_N not logged: drag_N vs aero_drag_N cross-check skipped.")
    if d.get("aero_front_N") is None or d.get("aero_rear_N") is None:
        warnings.append("aero_front_N/aero_rear_N not logged: downforce front/rear split check skipped.")

    # --- grip / friction circle -------------------------------------------
    util_stats = {}
    util_max = 0.0
    saturated_total = 0
    grip_neg = 0
    load_neg = 0
    for w in WHEELS:
        us = deriv["util"][w]
        st = stats_of(us)
        st["max"] = max(us) if us else 0.0
        st["p95"] = sorted(us)[min(len(us) - 1, int(0.95 * len(us)))] if us else 0.0
        st["saturated_rows"] = sum(1 for u in us if u > 0.999)
        util_stats[w] = st
        util_max = max(util_max, st["max"])
        saturated_total += st["saturated_rows"]
        grip_neg += sum(1 for g in d[f"{w}_grip_N"] if g < -1e-6)
        load_neg += sum(1 for ld in d[f"{w}_load_N"] if ld < -1e-6)
    grip_ok = util_max <= 1.01 and grip_neg == 0 and load_neg == 0
    checks.append(make_check(
        "grip_friction_circle", "Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N",
        "PASS" if grip_ok else "FAIL",
        {"max_utilization": round(util_max, 5), "saturated_rows_total": saturated_total,
         "negative_grip_rows": grip_neg, "negative_load_rows": load_neg,
         "per_wheel": util_stats},
        "max utilization <= 1.01; grip_N/load_N >= 0",
        "The solver clamps Fx/Fy to grip_N; fractional saturation is expected at the limit.",
    ))

    # --- units and signs ---------------------------------------------------
    unit_fail = []
    yr_stats = stats_of(res["yaw_rate_consistency_dps"])
    yr_ok = yr_stats["n"] == 0 or yr_stats["p99_abs"] <= 2.0
    if not yr_ok:
        unit_fail.append(f"yaw_rate vs d(yaw)/dt p99={yr_stats['p99_abs']:.2f} deg/s > 2")
    wheel_vx_stats = {"n": 0}
    wvx_all = []
    for w in WHEELS:
        for i in range(n):
            wvx_all.append(abs(d[f"{w}_vx_mps"][i] - deriv["speed_mps"][i]))
    if wvx_all:
        wheel_vx_stats = stats_of(wvx_all)
        if wheel_vx_stats["p99_abs"] > 1.5:
            unit_fail.append(f"wheel contact speed vs vehicle speed p99={wheel_vx_stats['p99_abs']:.2f} m/s > 1.5")
    kappa_max = max((abs(v) for w in WHEELS for v in d[f"{w}_kappa"]), default=0.0)
    slip_max = max((abs(v) for w in WHEELS for v in d[f"{w}_slip_rad"]), default=0.0)
    if kappa_max > 1.5:
        unit_fail.append(f"|kappa| max {kappa_max:.3f} > 1.5")
    if slip_max > 1.5:
        unit_fail.append(f"|slip_rad| max {slip_max:.3f} > 1.5 rad")
    ctrl_bad = 0
    if d.get("throttle") is not None:
        ctrl_bad += sum(1 for v in d["throttle"] if not (-0.01 <= v <= 1.01))
    if d.get("brake") is not None:
        ctrl_bad += sum(1 for v in d["brake"] if not (-0.01 <= v <= 1.01))
    if ctrl_bad:
        unit_fail.append(f"{ctrl_bad} throttle/brake samples outside [0,1]")
    contacts_bad = 0
    if d.get("contacts") is not None:
        contacts_bad = sum(1 for v in d["contacts"] if not (0 <= v <= 4.0001))
        if contacts_bad:
            unit_fail.append(f"{contacts_bad} contacts samples outside [0,4]")
    spin_bad = 0
    for w in WHEELS:
        if f"{w}_deg" in d:
            spin_bad += sum(1 for v in d[f"{w}_deg"] if not (-0.01 <= v <= 360.01))
    if spin_bad:
        unit_fail.append(f"{spin_bad} wheel spin-angle samples outside [0,360] deg")
    substeps_bad = 0
    if d.get("solver_substeps") is not None:
        substeps_bad = sum(1 for v in d["solver_substeps"] if not (v >= 1 and abs(v - round(v)) < 1e-6))
        if substeps_bad:
            unit_fail.append(f"{substeps_bad} solver_substeps values not integer >= 1")
    power_info = {"present": False}
    if params.get("is_gt3"):
        power_info = {"present": False, "status": "N/A (ICE GT3, no EV battery bus)"}
    elif all(d.get(k) is not None for k in ("drive_kW", "regen_kW", "dc_kW")):
        pr = []
        start = 0
        if times[0] <= 1e-9 and d["dc_kW"][0] == 0.0 and d["drive_kW"][0] == 0.0 and d["regen_kW"][0] == 0.0:
            start = 1  # initialisation row before Aux is applied
        for i in range(start, n):
            expected = (params["aux_kw"]
                        + d["drive_kW"][i] / (params["gear_efficiency"] * params["inverter_efficiency"])
                        - params["regen_efficiency"] * d["regen_kW"][i])
            pr.append(d["dc_kW"][i] - expected)
        pst = stats_of(pr)
        power_info = {"present": True, **pst, "ignored_initial_row": start == 1,
                      "max_abs_excluding_start": pst["max_abs"]}
        if pst["p99_abs"] > 0.05 or pst["max_abs"] > 0.05:
            unit_fail.append(f"battery power identity max={pst['max_abs']:.3f} kW > 0.05")
    else:
        power_info = {"present": False, "status": "not logged"}
        warnings.append("drive_kW/regen_kW/dc_kW not all logged: battery power identity check skipped.")
    state_info = {"unique": len(set(d.get("state_hash") or []))}
    if not d.get("state_hash"):
        state_info["status"] = "not logged"
    units_ok = len(unit_fail) == 0
    checks.append(make_check(
        "units_signs", "Unit/sign checks (yaw rate, wheel speed, slips, controls, power)",
        "PASS" if units_ok else "FAIL",
        {
            "yaw_rate_vs_dyaw_dt_dps": yr_stats,
            "wheel_vx_abs_diff_mps": wheel_vx_stats,
            "max_abs_kappa": kappa_max,
            "max_abs_slip_rad": slip_max,
            "control_out_of_range": ctrl_bad,
            "contact_out_of_range": contacts_bad,
            "spin_angle_out_of_range": spin_bad,
            "substeps_invalid": substeps_bad,
            "battery_power_identity_kW": power_info,
            "state_hash_unique": state_info["unique"] if "unique" in state_info else None,
        },
        "yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; |kappa|,|slip|<=1.5; controls [0,1]; power identity <=0.05 kW",
        "; ".join(unit_fail) if unit_fail else "All unit/sign checks passed.",
    ))

    # --- segment detection -------------------------------------------------
    segments = detect_segments(d, deriv, log_info)

    # --- profile / extras --------------------------------------------------
    physics_modes = sorted(set(d.get("physics_mode") or []))
    if physics_modes:
        profile = "active" if physics_modes == [1.0] else ("compat" if physics_modes == [0.0] else "mixed")
    else:
        profile = "legacy/unknown (physics_mode column absent)"
    max_grip_load = max(sum(d[f"{w}_load_N"][i] for w in WHEELS) for i in range(n))
    peak_inputs = {
        "max_throttle": max(d.get("throttle") or [0.0]),
        "max_brake": max(d.get("brake") or [0.0]),
        "max_abs_front_deg": max(abs(v) for v in d["front_deg"]),
        "min_contacts": min(d.get("contacts") or [4.0]),
        "max_speed_kph": round(3.6 * max(deriv["speed_mps"]), 2),
        "mean_speed_kph": round(3.6 * sum(deriv["speed_mps"]) / n, 2),
        "max_abs_a_lat_g": round(max(abs(v) for v in deriv["a_lat_row"]) / 9.8, 3),
        "max_abs_yaw_rate_dps": round(max(abs(v) for v in d["yaw_rate_dps"]), 2),
    }
    force_peaks = {
        "drive_N": {"min": min(d["drive_N"]), "max": max(d["drive_N"])},
        "brake_N": {"min": min(d["brake_N"]), "max": max(d["brake_N"])},
        "rolling_N": {"min": min(d["rolling_N"]), "max": max(d["rolling_N"])},
        "drag_N": {"min": min(d["drag_N"]), "max": max(d["drag_N"])},
        "down_N": {"min": min(d["down_N"]), "max": max(d["down_N"])},
        "sum_load_N": {"min": min(deriv["sum_load"]), "max": max(deriv["sum_load"])},
        "sum_fx_body_N": {"min": min(deriv["fx_body"]), "max": max(deriv["fx_body"])},
        "sum_fy_body_N": {"min": min(deriv["fy_body"]), "max": max(deriv["fy_body"])},
        "sum_mz_tire_Nm": {"min": min(deriv["mz_tire"]), "max": max(deriv["mz_tire"])},
        "solver_substeps_values": sorted(set(d.get("solver_substeps") or [])),
    }
    per_wheel = {}
    for w in WHEELS:
        per_wheel[w] = {
            "max_load_N": round(max(d[f"{w}_load_N"]), 1),
            "max_fx_N": round(max(d[f"{w}_fx_N"]), 1),
            "min_fx_N": round(min(d[f"{w}_fx_N"]), 1),
            "max_fy_N": round(max(d[f"{w}_fy_N"]), 1),
            "min_fy_N": round(min(d[f"{w}_fy_N"]), 1),
            "max_grip_N": round(max(d[f"{w}_grip_N"]), 1),
            "max_utilization": round(util_stats[w]["max"], 4),
            "p99_utilization": round(util_stats[w].get("p99", util_stats[w].get("p99_abs", 0.0)), 4),
            "saturated_rows": util_stats[w]["saturated_rows"],
        }
    extras = {}
    if d.get("assist_tc_active") is not None:
        extras["assist_tc_active_rows"] = sum(1 for v in d["assist_tc_active"] if v > 0.5)
        extras["assist_esc_active_rows"] = sum(1 for v in d.get("assist_esc_active") or [0.0] if v > 0.5)
        extras["max_assist_tc_cut"] = max(d.get("assist_tc_cut") or [0.0])
        extras["max_assist_esc_yaw_Nm"] = max((abs(v) for v in (d.get("assist_esc_yaw_Nm") or [0.0])), default=0.0)
    if d.get("aero_cop_m") is not None:
        extras["aero_cop_m_median"] = sorted(d["aero_cop_m"])[n // 2]

    all_checks = checks
    failed = [c["id"] for c in all_checks if c["status"] == "FAIL"]
    not_logged = [c["id"] for c in all_checks if c["status"] == "not logged"]
    verdict = "PASS" if not failed else "FAIL"
    worst_events = {}
    for key, label, unit in (("long_N", "longitudinal", "N"), ("lat_N", "lateral", "N"),
                             ("vert_N", "vertical", "N"), ("yaw_Nm", "yaw", "N*m")):
        vals = res[key]
        if vals:
            k = max(range(len(vals)), key=lambda i: abs(vals[i]))
            row_i = min(k, n - 1)
            worst_events[key] = {
                "row": k,
                "time_s": round(times[row_i], 3),
                "value": round(vals[k], 2),
                "unit": unit,
                "speed_kph": round(3.6 * deriv["speed_mps"][row_i], 2),
                "throttle": round((d.get("throttle") or [0.0])[row_i], 3),
                "brake": round((d.get("brake") or [0.0])[row_i], 3),
            }
    result = {
        "tool": "ForceGraphReport.py",
        "version": VERSION,
        "csv": str(csv_path),
        "log": str(log_path) if log_info["present"] else None,
        "verdict": verdict,
        "failed_checks": failed,
        "not_logged_checks": not_logged,
        "profile": profile,
        "steering": steering_info,
        "params": {k: v for k, v in params.items() if not k.startswith("_")},
        "mass_source": params.get("_mass_source"),
        "log_info": log_info,
        "schema": schema,
        "row_count": n,
        "checks": all_checks,
        "peak_inputs": peak_inputs,
        "force_peaks": force_peaks,
        "per_wheel": per_wheel,
        "aero": aero,
        "static_weight": static_info,
        "extras": extras,
        "segments": segments,
        "worst_events": worst_events,
        "warnings": warnings,
        "residual_stats": {
            "identity_N": id_stats,
            "longitudinal_N": long_stats,
            "lateral_N": lat_stats,
            "vertical_N": vert_stats,
            "yaw_Nm": yaw_stats,
            "longitudinal_forward_N": stats_of(res["long_fwd_N"]),
            "lateral_forward_N": stats_of(res["lat_fwd_N"]),
            "vertical_forward_N": stats_of(res["vert_fwd_N"]),
            "yaw_forward_Nm": stats_of(res["yaw_fwd_Nm"]),
        },
    }
    return result, d, deriv


# ---------------------------------------------------------------------------
# SVG plotting (standard library only)
# ---------------------------------------------------------------------------

SVG_STYLE = (
    "text{font-family:Arial,Helvetica,sans-serif;fill:#222}"
    ".t{font-size:14px;font-weight:bold}.pt{font-size:12px;font-weight:bold}"
    ".ax{stroke:#444;stroke-width:1;fill:none}.gr{stroke:#e4e4e4;stroke-width:1}"
    ".lb{font-size:10px}.lg{font-size:9.5px}.nt{font-size:9.5px;fill:#555}"
)
COLORS = {
    "drive": "#1f77b4", "brake": "#d62728", "rolling": "#7f7f7f",
    "drag": "#ff7f0e", "net": "#2ca02c", "lat": "#1f77b4", "lat2": "#d62728",
    "mz": "#9467bd", "mz_req": "#ff7f0e",
    "fl": "#1f77b4", "fr": "#d62728", "rl": "#2ca02c", "rr": "#9467bd",
    "long": "#1f77b4", "latres": "#d62728", "vert": "#2ca02c", "yawres": "#9467bd",
}


def esc(text: str) -> str:
    return (str(text).replace("&", "&amp;").replace("<", "&lt;")
            .replace(">", "&gt;").replace('"', "&quot;"))


def nice_ticks(lo, hi, target=5):
    if not (math.isfinite(lo) and math.isfinite(hi)):
        return [0.0, 1.0]
    if hi <= lo:
        pad = 1.0 if lo == 0 else abs(lo) * 0.1
        lo, hi = lo - pad, hi + pad
    span = hi - lo
    raw = span / max(1, target)
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        step = m * mag
        if span / step <= target * 1.6:
            break
    start = math.floor(lo / step) * step
    ticks = []
    v = start
    guard = 0
    while v <= hi + step * 0.5 and guard < 40:
        ticks.append(v)
        v += step
        guard += 1
    return ticks


def fmt_tick(v):
    if abs(v) >= 1000:
        return f"{v:.0f}"
    if abs(v) >= 10:
        return f"{v:.0f}" if abs(v - round(v)) < 1e-6 else f"{v:.1f}"
    if abs(v) >= 1:
        return f"{v:.1f}".rstrip("0").rstrip(".")
    if v == 0:
        return "0"
    return f"{v:.3g}"


def path_d(points):
    if not points:
        return ""
    parts = []
    first = True
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            continue
        parts.append(("M" if first else "L") + f"{x:.1f} {y:.1f}")
        first = False
    return "".join(parts)


def binned_series(xs, series_list, bins=40):
    """Average y-values in equal-width x bins (skips empty bins)."""
    if not xs:
        return [], [[] for _ in series_list]
    lo, hi = min(xs), max(xs)
    if hi <= lo:
        hi = lo + 1e-6
    buckets = [[] for _ in range(bins)]
    for k, x in enumerate(xs):
        b = min(bins - 1, max(0, int((x - lo) / (hi - lo) * bins)))
        buckets[b].append(k)
    out_x = []
    out_y = [[] for _ in series_list]
    for b in buckets:
        if not b:
            continue
        out_x.append(sum(xs[k] for k in b) / len(b))
        for si, ys in enumerate(series_list):
            vals = [ys[k] for k in b if math.isfinite(ys[k])]
            out_y[si].append(sum(vals) / len(vals) if vals else float("nan"))
    return out_x, out_y


def decimate_max_abs(xs, ys, max_points=420):
    n = len(xs)
    if n <= max_points:
        return xs, ys
    buckets = max(1, max_points // 2)
    out_x, out_y = [], []
    for b in range(buckets):
        a = b * n // buckets
        c = (b + 1) * n // buckets
        if c <= a:
            continue
        best = max(range(a, c), key=lambda k: abs(ys[k]) if math.isfinite(ys[k]) else -1)
        out_x.append(xs[best])
        out_y.append(ys[best])
    return out_x, out_y


def strided(xs, ys, max_points=220):
    n = len(xs)
    if n <= max_points:
        return xs, ys
    step = max(1, n // max_points)
    idx = list(range(0, n, step))
    if idx[-1] != n - 1:
        idx.append(n - 1)
    return [xs[k] for k in idx], [ys[k] for k in idx]


def render_panel(panel, x0, y0, pw, ph):
    """Render one plot panel; returns SVG text."""
    title = panel.get("title", "")
    xlabel = panel.get("xlabel", "")
    ylabel = panel.get("ylabel", "")
    series = panel.get("series", [])
    ml, mr, mt, mb = 58, 14, 32, 36
    px0, py0 = x0 + ml, y0 + mt
    px1, py1 = x0 + pw - mr, y0 + ph - mb
    pts = []
    for s in series:
        xs, ys = s.get("xs", []), s.get("ys", [])
        if panel.get("decimate") == "extrema":
            xs, ys = decimate_max_abs(xs, ys, panel.get("max_points", 420))
        elif panel.get("decimate") == "stride":
            xs, ys = strided(xs, ys, panel.get("max_points", 260))
        clean = [(x, y) for x, y in zip(xs, ys) if math.isfinite(x) and math.isfinite(y)]
        pts.append((s, clean))
    x_all = [x for _, c in pts for x, _ in c]
    y_all = [y for _, c in pts for _, y in c]
    if panel.get("zero_line", True):
        y_all.append(0.0)
    if not x_all or not y_all:
        text = esc(panel.get("empty_text", "no data"))
        return (f'<rect x="{x0}" y="{y0}" width="{pw}" height="{ph}" fill="#fafafa" stroke="#bbb"/>'
                f'<text x="{x0 + pw / 2:.1f}" y="{y0 + ph / 2:.1f}" text-anchor="middle" class="lb">{text}</text>')
    xlo, xhi = min(x_all), max(x_all)
    ylo, yhi = min(y_all), max(y_all)
    if xhi <= xlo:
        xhi = xlo + 1.0
    if yhi <= ylo:
        yhi = ylo + 1.0
    ypad = (yhi - ylo) * 0.06 or 1.0
    ylo -= ypad
    yhi += ypad
    if panel.get("zero_line", True) and ylo > 0 and ylo < 0.25 * (yhi - ylo):
        ylo = 0.0
    if panel.get("zero_line", True) and yhi < 0 and -yhi < 0.25 * (yhi - ylo):
        yhi = 0.0

    def sx(x):
        return px0 + (x - xlo) / (xhi - xlo) * (px1 - px0)

    def sy(y):
        return py1 - (y - ylo) / (yhi - ylo) * (py1 - py0)

    out = []
    out.append(f'<text x="{x0 + pw / 2:.1f}" y="{y0 + 15:.1f}" text-anchor="middle" class="pt">{esc(title)}</text>')
    # grid + ticks
    for tx in nice_ticks(xlo, xhi, 5):
        if tx < xlo - 1e-9 or tx > xhi + 1e-9:
            continue
        X = sx(tx)
        out.append(f'<line x1="{X:.1f}" y1="{py0}" x2="{X:.1f}" y2="{py1}" class="gr"/>')
        out.append(f'<text x="{X:.1f}" y="{py1 + 12}" text-anchor="middle" class="lb">{fmt_tick(tx)}</text>')
    for ty in nice_ticks(ylo, yhi, 5):
        if ty < ylo - 1e-9 or ty > yhi + 1e-9:
            continue
        Y = sy(ty)
        out.append(f'<line x1="{px0}" y1="{Y:.1f}" x2="{px1}" y2="{Y:.1f}" class="gr"/>')
        out.append(f'<text x="{px0 - 6}" y="{Y + 3.5:.1f}" text-anchor="end" class="lb">{fmt_tick(ty)}</text>')
    out.append(f'<rect x="{px0}" y="{py0}" width="{px1 - px0}" height="{py1 - py0}" class="ax"/>')
    if panel.get("zero_line", True) and ylo <= 0 <= yhi:
        out.append(f'<line x1="{px0}" y1="{sy(0):.1f}" x2="{px1}" y2="{sy(0):.1f}" stroke="#888" stroke-width="1" stroke-dasharray="3,3"/>')
    # series
    for s, clean in pts:
        if not clean:
            continue
        dpath = path_d([(sx(x), sy(y)) for x, y in clean])
        if not dpath:
            continue
        color = s.get("color", "#1f77b4")
        dash = f' stroke-dasharray="{s["dash"]}"' if s.get("dash") else ""
        width = s.get("width", 1.5)
        out.append(f'<path d="{dpath}" fill="none" stroke="{color}" stroke-width="{width}"{dash}/>')
    # labels
    out.append(f'<text x="{(px0 + px1) / 2:.1f}" y="{y0 + ph - 6:.1f}" text-anchor="middle" class="lb">{esc(xlabel)}</text>')
    out.append(f'<text x="{x0 + 12:.1f}" y="{(py0 + py1) / 2:.1f}" text-anchor="middle" class="lb" transform="rotate(-90 {x0 + 12:.1f} {(py0 + py1) / 2:.1f})">{esc(ylabel)}</text>')
    # legend (top-left inside plot; wrap into columns when many entries)
    entries = [(s.get("label", ""), s.get("color", "#1f77b4"), s.get("dash")) for s, c in pts if c]
    if entries:
        per_col = 8
        cols = max(1, (len(entries) + per_col - 1) // per_col)
        col_w = max(88.0, min(150.0, (px1 - px0 - 8) / cols))
        lx = px0 + 6
        ly = py0 + 12
        out.append(f'<rect x="{lx - 3:.1f}" y="{ly - 10:.1f}" width="{cols * col_w + 4:.1f}" height="{min(per_col, len(entries)) * 12 + 4:.1f}" fill="#ffffff" fill-opacity="0.82" stroke="#ddd" stroke-width="0.6"/>')
        for k, (lab, col, dash) in enumerate(entries):
            col_i = k // per_col
            row_i = k % per_col
            ex = lx + col_i * col_w
            ey = ly + row_i * 12
            dashattr = f' stroke-dasharray="{dash}"' if dash else ""
            out.append(f'<line x1="{ex:.1f}" y1="{ey - 3:.1f}" x2="{ex + 18:.1f}" y2="{ey - 3:.1f}" stroke="{col}" stroke-width="1.8"{dashattr}/>')
            out.append(f'<text x="{ex + 22:.1f}" y="{ey:.1f}" class="lg">{esc(lab)}</text>')
    if panel.get("note"):
        out.append(f'<text x="{px1:.1f}" y="{py1 - 5}" text-anchor="end" class="nt">{esc(panel["note"])}</text>')
    return "".join(out)


def render_svg(layout, panels, total_w, total_h, title, desc=""):
    """layout: list of rows, each row is list of (panel, width_fraction, height_px)."""
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{total_w}" height="{total_h}" '
        f'viewBox="0 0 {total_w} {total_h}" role="img">',
        f'<title>{esc(title)}</title>',
        f'<desc>{esc(desc or title)}</desc>',
        f'<style>{SVG_STYLE}</style>',
        f'<rect x="0" y="0" width="{total_w}" height="{total_h}" fill="#ffffff"/>',
        f'<text x="{total_w / 2:.1f}" y="18" text-anchor="middle" class="t">{esc(title)}</text>',
    ]
    y = 28
    for row in layout:
        row_h = max(item[2] for item in row)
        total_frac = sum(item[1] for item in row)
        x = 6.0
        avail = total_w - 12.0
        for panel, frac, height in row:
            pw = avail * frac / total_frac
            parts.append(render_panel(panel, x, y, pw, height))
            x += pw
        y += row_h
    parts.append("</svg>")
    return "\n".join(parts) + "\n"


# ---------------------------------------------------------------------------
# SVG graph builders
# ---------------------------------------------------------------------------

def _window_rows(d, deriv, seg, margin=0.0):
    n = len(d["time_s"])
    if seg is None:
        return 0, n - 1
    t0 = seg["t_start_s"] - margin
    t1 = seg["t_end_s"] + margin
    return [i for i in range(n) if t0 <= d["time_s"][i] <= t1]


def build_svgs(out_dir: Path, result, d, deriv):
    n = len(d["time_s"])
    times = d["time_s"]
    speed_kph = [v * 3.6 for v in deriv["speed_mps"]]
    segs = result["segments"]
    W = result["params"]["mass_kg"] * result["params"]["gravity_mps2"]
    artifacts = {}

    # (a) longitudinal force breakdown vs speed, acceleration and braking panels
    def long_panel(kind, title):
        idx = []
        for m in segs.get(kind, []):
            idx.extend(range(m["start_row"], m["end_row"] + 1))
        if not idx:
            # fall back to rows where throttle/brake dominates
            if kind == "accelerating":
                idx = [i for i in range(n) if (d.get("throttle") or [0] * n)[i] > 0.5]
            else:
                idx = [i for i in range(n) if (d.get("brake") or [0] * n)[i] > 0.05]
        empty = f"no {kind} samples detected"
        if not idx:
            return {"title": title, "xlabel": "speed (km/h)", "ylabel": "force (N)",
                    "series": [], "empty_text": empty}
        xs = [speed_kph[i] for i in idx]
        series_defs = [
            ("drive_N", "drive", "drive_N"),
            ("brake_N", "brake", "brake_N"),
            ("rolling_N", "rolling", "rolling_N"),
            ("drag_N", "drag", "drag_N"),
            ("net", "net", "sumFx-drag"),
        ]
        ys_lists = []
        for key, _c, _l in series_defs:
            if key == "net":
                ys_lists.append([deriv["fx_body"][i] - d["drag_N"][i] for i in idx])
            else:
                ys_lists.append([d[key][i] for i in idx])
        bx, by = binned_series(xs, ys_lists, bins=36)
        series = []
        for (key, ckey, label), ys in zip(series_defs, by):
            series.append({"label": label, "xs": bx, "ys": ys, "color": COLORS[ckey]})
        return {
            "title": title, "xlabel": "speed (km/h)", "ylabel": "force (N)",
            "series": series, "empty_text": empty,
            "note": f"{len(idx)} rows, 36 speed bins",
        }
    svg_a = render_svg(
        [[(long_panel("accelerating", "Acceleration: longitudinal force breakdown vs speed"), 1, 340),
          (long_panel("braking", "Braking: longitudinal force breakdown vs speed"), 1, 340)]],
        [], 1120, 380,
        f"Longitudinal force breakdown vs speed - {Path(result['csv']).parent.name}",
        "Drive, brake, rolling, aero drag and net longitudinal force (sumFx_body - drag) averaged in speed bins for acceleration and braking windows.",
    )
    artifacts["longitudinal_vs_speed.svg"] = svg_a

    # (b) lateral force and yaw moment for cornering
    corner_idx = []
    for m in segs.get("cornering", []):
        corner_idx.extend(range(m["start_row"], m["end_row"] + 1))
    if corner_idx:
        cxs = [speed_kph[i] for i in corner_idx]
        fy_series = [
            [deriv["fy_body"][i] + (d["aero_side_N"][i] if d.get("aero_side_N") else 0.0) for i in corner_idx],
            [deriv["a_lat_row"][i] * result["params"]["mass_kg"] for i in corner_idx],
        ]
        bx, by = binned_series(cxs, fy_series, bins=36)
        left_panel = {
            "title": "Cornering: lateral force vs speed", "xlabel": "speed (km/h)",
            "ylabel": "lateral force (N)",
            "series": [
                {"label": "sum(Fy_body)+aero_side_N", "xs": bx, "ys": by[0], "color": COLORS["lat"]},
                {"label": "m*a_lat", "xs": bx, "ys": by[1], "color": COLORS["lat2"], "dash": "5,3"},
            ],
            "note": f"{len(corner_idx)} corner rows, 36 speed bins",
        }
        yaw_rate_deg = [d["yaw_rate_dps"][i] for i in corner_idx]
        r0 = [math.radians(d["yaw_rate_dps"][i]) for i in corner_idx]
        r1 = [math.radians(d["yaw_rate_dps"][min(n - 1, i + 1)]) for i in corner_idx]
        dt_i = [d["dt_s"][i] if "dt_s" in d else max(1e-6, times[min(n - 1, i + 1)] - times[i]) for i in corner_idx]
        izz = result["params"]["inertia_zz_kgm2"]
        damp = result["params"]["angular_damping"]
        aero_yaw = d.get("aero_yaw_Nm")
        mz_total = [deriv["mz_tire"][i] + (aero_yaw[i] if aero_yaw else 0.0) for i in corner_idx]
        mz_req = [izz * ((r1[k] - r0[k]) / max(1e-6, dt_i[k])) + izz * damp * 0.5 * (r0[k] + r1[k])
                  for k in range(len(corner_idx))]
        bx2, by2 = binned_series(yaw_rate_deg, [mz_total, mz_req], bins=36)
        right_panel = {
            "title": "Cornering: yaw moment vs yaw rate", "xlabel": "yaw rate (deg/s)",
            "ylabel": "yaw moment (N*m)",
            "series": [
                {"label": "Mz_tire + aero_yaw_Nm", "xs": bx2, "ys": by2[0], "color": COLORS["mz"]},
                {"label": "Izz*alpha + Izz*c*r", "xs": bx2, "ys": by2[1], "color": COLORS["mz_req"], "dash": "5,3"},
            ],
            "note": f"Izz={izz:.3f} kg m^2, c={damp:.2f}/s",
        }
        svg_b = render_svg(
            [[(left_panel, 1, 340), (right_panel, 1, 340)]], [], 1120, 380,
            f"Lateral force and yaw moment during cornering - {Path(result['csv']).parent.name}",
            "Lateral force sum and m*a_lat vs speed; tire+aero yaw moment vs required Izz*alpha+Izz*c*r vs yaw rate.",
        )
    else:
        empty = {"title": "Cornering: lateral force vs speed", "xlabel": "speed (km/h)",
                 "ylabel": "lateral force (N)", "series": [],
                 "empty_text": "no cornering windows detected (|a_lat|<3 m/s^2, |yaw rate|<10 deg/s)"}
        empty2 = dict(empty, title="Cornering: yaw moment vs yaw rate", xlabel="yaw rate (deg/s)",
                      ylabel="yaw moment (N*m)", empty_text="no cornering windows detected")
        svg_b = render_svg([[(empty, 1, 340), (empty2, 1, 340)]], [], 1120, 380,
                           f"Lateral force and yaw moment during cornering - {Path(result['csv']).parent.name}",
                           "No cornering windows detected in this capture.")
    artifacts["lateral_yaw_vs_speed.svg"] = svg_b

    # (c) per-wheel loads / Fx / Fy vs time for a corner (or braking) window
    chosen_seg = None
    chosen_label = "corner"
    if segs.get("cornering"):
        chosen_seg = max(segs["cornering"], key=lambda m: (m["max_abs_a_lat_g"], m["duration_s"]))
        chosen_label = "peak corner"
    elif segs.get("braking"):
        chosen_seg = max(segs["braking"], key=lambda m: m["duration_s"])
        chosen_label = "braking (no cornering window)"
    elif segs.get("accelerating"):
        chosen_seg = max(segs["accelerating"], key=lambda m: m["duration_s"])
        chosen_label = "acceleration (no cornering window)"
    if chosen_seg is not None:
        idx = _window_rows(d, deriv, chosen_seg, margin=0.25)
        if not idx:
            idx = list(range(chosen_seg["start_row"], chosen_seg["end_row"] + 1))
    else:
        idx = list(range(n))
    t_win = [times[i] - times[idx[0]] for i in idx]
    panels = []
    panel_specs = [
        ("load_N", "per-wheel load (N)", "Load per wheel (N)"),
        ("fx_N", "per-wheel Fx (N)", "Longitudinal wheel force Fx (N)"),
        ("fy_N", "per-wheel Fy (N)", "Lateral wheel force Fy (N)"),
    ]
    for suffix, ylabel, ptitle in panel_specs:
        series = []
        for w in WHEELS:
            ys = [d[f"{w}_{suffix}"][i] for i in idx]
            xs, ys2 = strided(t_win, ys, 220)
            series.append({"label": WHEEL_LABEL[w], "xs": xs, "ys": ys2, "color": COLORS[w]})
        panels.append({
            "title": ptitle, "xlabel": "time in window (s)", "ylabel": ylabel,
            "series": series, "decimate": None,
            "note": (f"{chosen_label}: t={chosen_seg['t_start_s']:.2f}-{chosen_seg['t_end_s']:.2f} s, "
                     f"v={chosen_seg['v_start_kph']:.1f}-{chosen_seg['v_end_kph']:.1f} km/h, "
                     f"peak |a_lat|={chosen_seg['max_abs_a_lat_g']:.2f} g") if chosen_seg else "full capture",
        })
    svg_c = render_svg(
        [[(p, 1, 190)] for p in panels], [], 1040, 3 * 190 + 40,
        f"Per-wheel Fx, Fy and load - {chosen_label} window - {Path(result['csv']).parent.name}",
        "FL/FR/RL/RR wheel forces and vertical loads vs time for the selected corner/braking window.",
    )
    artifacts["per_wheel_corner.svg"] = svg_c

    # (d) residual vs time
    tres = [times[i] for i in range(len(deriv["residual"]["long_N"]))]
    force_panel = {
        "title": "Force-sum residuals vs time",
        "xlabel": "time (s)", "ylabel": "residual (N)",
        "series": [
            {"label": "longitudinal: sumFx-drag-m*a_long", "xs": tres,
             "ys": deriv["residual"]["long_N"], "color": COLORS["long"]},
            {"label": "lateral: m*a_lat-(sumFy+side)", "xs": tres,
             "ys": deriv["residual"]["lat_N"], "color": COLORS["latres"]},
            {"label": "vertical: sumLoad-(mg+down)-m*az", "xs": tres,
             "ys": deriv["residual"]["vert_N"], "color": COLORS["vert"]},
        ],
        "decimate": "extrema", "max_points": 420,
        "note": f"trapezoid interval residuals; weight W={W:.0f} N; max-|r| decimation to <=420 pts",
    }
    yaw_panel = {
        "title": "Yaw moment residual vs time",
        "xlabel": "time (s)", "ylabel": "yaw residual (N*m)",
        "series": [
            {"label": "Mz_tire+aeroYaw-(Izz*alpha+Izz*c*r)", "xs": tres,
             "ys": deriv["residual"]["yaw_Nm"], "color": COLORS["yawres"]},
        ],
        "decimate": "extrema", "max_points": 420,
        "note": f"Izz={result['params']['inertia_zz_kgm2']:.3f} kg m^2, c={result['params']['angular_damping']:.2f}/s",
    }
    svg_d = render_svg(
        [[(force_panel, 1, 270)], [(yaw_panel, 1, 210)]], [], 1100, 520,
        f"Force and torque residual vs time - {Path(result['csv']).parent.name}",
        "Interval-averaged force-sum residuals and yaw moment residual vs time.",
    )
    artifacts["force_residuals.svg"] = svg_d

    for name, text in artifacts.items():
        (out_dir / name).write_text(text, encoding="utf-8")
    result["artifacts"] = sorted(artifacts.keys())
    return artifacts


# ---------------------------------------------------------------------------
# Markdown report
# ---------------------------------------------------------------------------

def fmt_val(v, digits=2):
    if v is None:
        return "not logged"
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, (int,)):
        return str(v)
    if isinstance(v, float):
        if not math.isfinite(v):
            return "nan"
        return f"{v:.{digits}f}"
    return str(v)


def mdc(value):
    """Escape a Markdown table cell."""
    return str(value).replace("|", "\\|").replace("\n", " ")


def markdown_report(result):
    cap_name = Path(result["csv"]).parent.name or Path(result["csv"]).name
    lines = []
    lines.append(f"# Force graph report — {cap_name}")
    lines.append("")
    lines.append(f"**Verdict: `TOUR FORCE GRAPH {result['verdict']}`**")
    lines.append("")
    lines.append(f"- Capture: `{result['csv']}`")
    lines.append(f"- Log: `{result['log']}`" if result["log"] else "- Log: not found")
    lines.append(f"- Rows: {result['row_count']} — schema columns: {result['schema']['header_field_count']} — profile: {result['profile']}")
    lines.append(f"- Physics mode flag: `{result['log_info'].get('physics_mode')}`; command-line flags: "
                 f"FPS={result['log_info'].get('fps')}, fixed_timestep={result['log_info'].get('fixed_timestep')}, "
                 f"benchmark={result['log_info'].get('benchmark')}, compat={result['log_info'].get('physics_compat_flag')}")
    lines.append(f"- Steering model: {result['steering']['mode']} ({result['steering'].get('method', '')})")
    lines.append(f"- Mass: {result['params']['mass_kg']:.1f} kg ({result['mass_source']}); "
                 f"g={result['params']['gravity_mps2']} m/s²; Izz={result['params']['inertia_zz_kgm2']} kg·m²; "
                 f"angular damping={result['params']['angular_damping']} s⁻¹")
    lines.append(f"- Tool: ForceGraphReport.py v{result['version']} (Python stdlib only)")
    lines.append("")
    lines.append("## Check summary")
    lines.append("")
    lines.append("| Check | Status | Key metrics | Tolerance |")
    lines.append("|---|---|---|---|")
    for c in result["checks"]:
        m = c["metrics"]
        key = ""
        if c["id"] == "schema_and_time":
            key = (f"rows={m['rows']}, cols={m['header_columns']}, misaligned={m['misaligned_rows']}, "
                   f"invalid={m['invalid_numeric_values']}, rate={fmt_val(m.get('median_rate_hz'), 2)} Hz")
        elif c["id"] == "force_identity":
            key = f"p99={m['p99_abs']:.4f} N, max={m['max_abs']:.4f} N"
        elif c["id"] == "longitudinal_balance":
            key = f"p50={m['p50_abs']:.1f} N ({m['p95_pct_weight']:.2f}%W p95, {m['p99_pct_weight']:.2f}%W p99), max={m['max_abs']:.0f} N"
        elif c["id"] == "lateral_balance":
            key = f"p95={m['p95_abs']:.1f} N ({m['p95_pct_weight']:.2f}%W), p99={m['p99_abs']:.1f} N ({m['p99_pct_weight']:.2f}%W)"
        elif c["id"] == "vertical_load":
            key = f"p50={m['p50_abs']:.2f} N, p95={m['p95_abs']:.2f} N, p99={m['p99_abs']:.2f} N ({m['p99_pct_weight']:.2f}%W), max={m['max_abs']:.0f} N"
        elif c["id"] == "peak_load_vs_weight_downforce":
            key = (f"peak={m['peak_total_load_N']:.0f} N vs m·g+down={m['peak_Mg_plus_downforce_N']:.0f} N "
                   f"(excess {m['excess_N']:+.0f} N, {m['excess_pct_weight']:+.2f}%W) at t={m['peak_time_s']} s, {m['peak_speed_kph']:.1f} km/h")
        elif c["id"] == "static_weight":
            key = f"median={m.get('median_load_N')} N vs m·g={m.get('expected_weight_N')} N ({m.get('samples')} rows)"
        elif c["id"] == "yaw_balance":
            key = f"p50={m['p50_abs']:.1f} N·m, p95={m['p95_abs']:.1f} N·m, p99={m['p99_abs']:.1f} N·m, max={m['max_abs']:.0f} N·m"
        elif c["id"] == "aero_speed2":
            if c["status"] == "not logged":
                key = "not logged (no speed > 15 m/s samples)"
            else:
                key = (f"CdA={m['cda_median_m2']:.4f} m² (p05..p95 {m['cda_p05_m2']:.4f}..{m['cda_p95_m2']:.4f}); "
                       f"down coeff={m['k_down_median_m2']:.4f} m²; front share={fmt_val(m.get('front_share_median'), 3)}; "
                       f"|drag-aero_drag|max={fmt_val(m.get('max_drag_vs_aero_drag_N'), 4)} N")
        elif c["id"] == "grip_friction_circle":
            key = f"max util={m['max_utilization']:.4f}, saturated rows={m['saturated_rows_total']}, neg load/grip={m['negative_load_rows']}/{m['negative_grip_rows']}"
        elif c["id"] == "units_signs":
            key = (f"yaw-rate p99={m['yaw_rate_vs_dyaw_dt_dps']['p99_abs']:.3f} deg/s; wheel vx p99={m['wheel_vx_abs_diff_mps'].get('p99_abs', 0):.3f} m/s; "
                   f"max|kappa|={m['max_abs_kappa']:.3f}; max|slip|={m['max_abs_slip_rad']:.3f}; "
                   f"power max={fmt_val(m.get('battery_power_identity_kW', {}).get('max_abs'), 4)} kW")
        else:
            key = c.get("detail", "")
        lines.append(f"| {mdc(c['label'])} | **{c['status']}** | {mdc(key)} | {mdc(c['tolerance'])} |")
    lines.append("")
    if result["failed_checks"]:
        lines.append(f"**Failed checks:** {', '.join(result['failed_checks'])}")
        lines.append("")
    lines.append("## Statistical detail (absolute residuals)")
    lines.append("")
    lines.append("| Residual | n | mean abs | p50 | p95 | p99 | max | units |")
    lines.append("|---|---|---|---|---|---|---|---|")
    rs = result["residual_stats"]
    labels = [
        ("identity_N", "Force identity drive-brake-rolling-ΣFx(wheel)", "N"),
        ("longitudinal_N", "Longitudinal balance (trapezoid)", "N"),
        ("lateral_N", "Lateral balance (trapezoid)", "N"),
        ("vertical_N", "Vertical load balance (trapezoid, incl. m·az)", "N"),
        ("yaw_Nm", "Yaw moment balance (trapezoid)", "N·m"),
        ("longitudinal_forward_N", "Longitudinal balance (forward sample)", "N"),
        ("lateral_forward_N", "Lateral balance (forward sample)", "N"),
        ("vertical_forward_N", "Vertical balance (forward sample)", "N"),
        ("yaw_forward_Nm", "Yaw balance (forward sample)", "N·m"),
    ]
    for key, lab, unit in labels:
        s = rs[key]
        lines.append(f"| {lab} | {s['n']} | {s['mean_abs']:.3f} | {s['p50_abs']:.3f} | {s['p95_abs']:.3f} | {s['p99_abs']:.3f} | {s['max_abs']:.3f} | {unit} |")
    lines.append("")
    lines.append("Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the")
    lines.append("interval-start force sample against the velocity change of that interval; the forward")
    lines.append("column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous")
    lines.append("throttle/brake/ABS cuts within one frame.")
    lines.append("")
    if result.get("worst_events"):
        lines.append("Worst residual sample per channel (trapezoid estimator):")
        lines.append("")
        lines.append("| Residual | time (s) | value | speed (km/h) | throttle | brake |")
        lines.append("|---|---|---|---|---|---|")
        for key, label in (("long_N", "longitudinal"), ("lat_N", "lateral"),
                           ("vert_N", "vertical"), ("yaw_Nm", "yaw moment")):
            e = result["worst_events"].get(key)
            if not e:
                continue
            lines.append(f"| {label} | {e['time_s']:.2f} | {e['value']:+.1f} {e['unit']} | "
                         f"{e['speed_kph']:.1f} | {e['throttle']:.2f} | {e['brake']:.2f} |")
        lines.append("")
        lines.append("Row 0 is the grid start-up frame where suspension loads ramp from zero; driving")
        lines.append("events are the remaining peaks at abrupt pedal/ABS transitions.")
        lines.append("")
    lines.append("## Force and load peaks")
    lines.append("")
    lines.append("| Channel | min | max |")
    lines.append("|---|---|---|")
    for k, v in result["force_peaks"].items():
        if k == "solver_substeps_values":
            lines.append(f"| {k} | {v} | |")
        else:
            lines.append(f"| {k} | {v['min']:.1f} | {v['max']:.1f} |")
    lines.append("")
    lines.append("## Per-wheel summary")
    lines.append("")
    lines.append("| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |")
    lines.append("|---|---|---|---|---|---|---|---|")
    for w in WHEELS:
        p = result["per_wheel"][w]
        lines.append(f"| {WHEEL_LABEL[w]} | {p['max_load_N']:.1f} | {p['min_fx_N']:.1f}..{p['max_fx_N']:.1f} | "
                     f"{p['min_fy_N']:.1f}..{p['max_fy_N']:.1f} | {p['max_grip_N']:.1f} | {p['max_utilization']:.4f} | "
                     f"{p['p99_utilization']:.4f} | {p['saturated_rows']} |")
    lines.append("")
    lines.append("## Segments")
    lines.append("")
    for kind in ("accelerating", "braking", "cornering"):
        segs = result["segments"][kind]
        lines.append(f"### {kind.capitalize()} — {len(segs)} window(s)")
        lines.append("")
        if not segs:
            lines.append("No windows detected with the segment thresholds (throttle>0.5 / brake>0.05 / |a_lat|>3 m/s² or |yaw rate|>10 deg/s or |steer|>2.5°).")
            lines.append("")
            continue
        lines.append("| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \\|a_lat\\| (g) | mean a_long (g) | max \\|yaw rate\\| (deg/s) | max \\|steer\\| (deg) |")
        lines.append("|---|---|---|---|---|---|---|---|---|---|---|---|")
        for k, s in enumerate(segs[:12], 1):
            lines.append(f"| {k} | {s['t_start_s']:.2f} | {s['t_end_s']:.2f} | {s['duration_s']:.2f} | "
                         f"{s['v_start_kph']:.1f}→{s['v_end_kph']:.1f} | {s['v_peak_kph']:.1f} | {s['peak_drive_N']:.0f} | "
                         f"{s['peak_brake_N']:.0f} | {s['max_abs_a_lat_g']:.3f} | {s['mean_a_long_g']:.3f} | "
                         f"{s['max_abs_yaw_rate_dps']:.1f} | {s['max_abs_front_deg']:.2f} |")
        if len(segs) > 12:
            lines.append("")
            lines.append(f"({len(segs) - 12} further {kind} windows are listed in the JSON report.)")
        lines.append("")
    lines.append("## Aero")
    lines.append("")
    a = result["aero"]
    lines.append(f"- Fit samples (v > {a['v_min_fit_mps']} m/s): {a['samples']}")
    lines.append(f"- Effective CdA: median {fmt_val(a['cda_median_m2'], 4)} m² (p05 {fmt_val(a['cda_p05_m2'], 4)}, p95 {fmt_val(a['cda_p95_m2'], 4)}); expected {a['expected_cda_m2']} m²")
    lines.append(f"- Downforce coefficient down_N/(0.5ρv²): median {fmt_val(a['k_down_median_m2'], 4)} m² (p05 {fmt_val(a['k_down_p05_m2'], 4)}, p95 {fmt_val(a['k_down_p95_m2'], 4)}); baseline DownArea {a['expected_down_area_baseline_m2']} m² (GT ride-height factor raises it up to ~1.09×)")
    lines.append(f"- Front downforce share median: {fmt_val(a.get('front_share_median'), 4)}")
    lines.append(f"- max |drag_N − aero_drag_N|: {fmt_val(a.get('max_drag_vs_aero_drag_N'), 4)} N; max |down_N − (aero_front_N + aero_rear_N)|: {fmt_val(a.get('max_down_vs_front_rear_N'), 4)} N")
    lines.append("")
    if result.get("extras"):
        lines.append("## Extras")
        lines.append("")
        for k, v in result["extras"].items():
            lines.append(f"- {k}: {fmt_val(v, 3)}")
        lines.append("")
    lines.append("## Artifacts")
    lines.append("")
    for name in result.get("artifacts", []):
        lines.append(f"- `{name}` — standalone SVG")
    lines.append(f"- `{cap_name}-force-report.json` — machine-readable report")
    lines.append("")
    if result["warnings"]:
        lines.append("## Warnings and data gaps")
        lines.append("")
        for w in result["warnings"]:
            lines.append(f"- {w}")
        lines.append("")
    if result["not_logged_checks"]:
        lines.append(f"Checks reported as not logged: {', '.join(result['not_logged_checks'])}.")
        lines.append("")
    return "\n".join(lines) + "\n"


def write_report(out_dir: Path, result, d, deriv):
    out_dir.mkdir(parents=True, exist_ok=True)
    cap_name = Path(result["csv"]).parent.name or Path(result["csv"]).stem
    build_svgs(out_dir, result, d, deriv)
    # JSON: omit raw per-row arrays (plots are derived from them).
    json_text = json.dumps(result, indent=2, sort_keys=False)
    (out_dir / f"{cap_name}-force-report.json").write_text(json_text, encoding="utf-8")
    md_text = markdown_report(result)
    (out_dir / "report.md").write_text(md_text, encoding="utf-8")
    return md_text


def print_summary(result, out_dir):
    print(f"TOUR FORCE GRAPH {result['verdict']}")
    print(f"capture: {result['csv']} rows={result['row_count']} profile={result['profile']} steering={result['steering']['mode']}")
    for c in result["checks"]:
        m = c["metrics"]
        if c["id"] == "force_identity":
            extra = f"max={m['max_abs']:.4f}N p99={m['p99_abs']:.4f}N"
        elif c["id"] == "longitudinal_balance":
            extra = f"p50={m['p50_abs']:.1f}N p95={m['p95_abs']:.1f}N p99={m['p99_abs']:.1f}N max={m['max_abs']:.1f}N"
        elif c["id"] == "lateral_balance":
            extra = f"p95={m['p95_abs']:.1f}N p99={m['p99_abs']:.1f}N max={m['max_abs']:.1f}N"
        elif c["id"] == "vertical_load":
            extra = f"p50={m['p50_abs']:.2f}N p95={m['p95_abs']:.2f}N p99={m['p99_abs']:.2f}N max={m['max_abs']:.1f}N"
        elif c["id"] == "peak_load_vs_weight_downforce":
            extra = (f"peak_load={m['peak_total_load_N']:.1f}N Mg+down={m['peak_Mg_plus_downforce_N']:.1f}N "
                     f"excess={m['excess_N']:+.1f}N ratio={m['ratio']:.4f} at t={m['peak_time_s']:.2f}s v={m['peak_speed_kph']:.1f}kph")
        elif c["id"] == "yaw_balance":
            extra = f"p50={m['p50_abs']:.1f}Nm p95={m['p95_abs']:.1f}Nm p99={m['p99_abs']:.1f}Nm max={m['max_abs']:.1f}Nm"
        elif c["id"] == "aero_speed2":
            if c["status"] == "not logged":
                extra = "not logged"
            else:
                extra = f"CdA={m['cda_median_m2']:.4f} k_down={m['k_down_median_m2']:.4f} front_share={fmt_val(m.get('front_share_median'),3)}"
        elif c["id"] == "grip_friction_circle":
            extra = f"max_util={m['max_utilization']:.4f} saturated_rows={m['saturated_rows_total']}"
        elif c["id"] == "units_signs":
            extra = f"yaw_p99={m['yaw_rate_vs_dyaw_dt_dps']['p99_abs']:.3f}dps wheel_vx_p99={m['wheel_vx_abs_diff_mps'].get('p99_abs',0):.3f}m/s max_kappa={m['max_abs_kappa']:.3f}"
        elif c["id"] == "schema_and_time":
            extra = f"rows={m['rows']} cols={m['header_columns']} misaligned={m['misaligned_rows']} rate={fmt_val(m.get('median_rate_hz'),2)}Hz"
        else:
            extra = c.get("detail", "")[:90]
        print(f"  [{c['status']:>10}] {c['id']}: {extra}")
    segs = result["segments"]
    print("  segments: " + ", ".join(f"{k}={len(v)}" for k, v in segs.items()))
    if result["failed_checks"]:
        print("  failed: " + ", ".join(result["failed_checks"]))
    print(f"  output: {out_dir} (report.md, {Path(result['csv']).parent.name or 'capture'}-force-report.json, {len(result.get('artifacts', []))} SVG)")


# ---------------------------------------------------------------------------
# Self-test synthetic capture
# ---------------------------------------------------------------------------

FULL_HEADER = (
    "time_s,dt_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,yaw_deg,yaw_rate_dps,station_m,"
    "throttle,brake,front_deg,contacts,drive_N,brake_N,regen_N,rolling_N,drag_N,down_N,"
    "drive_kW,regen_kW,dc_kW,limit_kW,soc,burst_MJ,front_rpm,rl_rpm,rr_rpm,front_Nm,rl_Nm,rr_Nm,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in
               ("load_N", "vx_mps", "slip_rad", "kappa", "fx_N", "fy_N", "grip_N"))
    + ",pitch_deg,roll_deg,wx_rad,wy_rad,fl_deg,fr_deg,rl_deg,rr_deg,pitch_rate_dps,roll_rate_dps,body_slip_deg,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in
               ("travel_m", "vcomp_mps", "spring_N", "damper_N", "arb_N", "bump_N", "qx", "qy", "combined_g"))
    + ",solver_substeps,state_hash,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in
               ("tire_temp_C", "tire_carcass_C", "tire_wear_pct", "tire_grain_pct", "mu_scale",
                "relax_alpha_deg", "relax_kappa", "align_torque_Nm"))
    + ",gear,shift_cut,launch_scale,diff_mode,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in ("camber_deg", "toe_deg"))
    + ","
    + ",".join(f"{w}_{f}" for w in WHEELS for f in ("brake_disc_C", "brake_fade", "abs_active"))
    + ",aero_drag_N,aero_front_N,aero_rear_N,aero_cop_m,"
    + "assist_tc_cut,assist_drive_cut,assist_esc_yaw_Nm,assist_launch_scale,assist_esc_active,assist_tc_active,"
    + "aero_side_N,aero_yaw_Nm,steer_ffb,steer_torque_Nm,physics_mode,extra_future_col"
)

LEGACY_HEADER = (
    "time_s,dt_s,x_m,y_m,z_m,vx_mps,vy_mps,vz_mps,yaw_deg,yaw_rate_dps,station_m,"
    "throttle,brake,front_deg,contacts,drive_N,brake_N,regen_N,rolling_N,drag_N,down_N,"
    "drive_kW,regen_kW,dc_kW,limit_kW,soc,burst_MJ,front_rpm,rl_rpm,rr_rpm,front_Nm,rl_Nm,rr_Nm,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in
               ("load_N", "vx_mps", "slip_rad", "kappa", "fx_N", "fy_N", "grip_N"))
    + ",pitch_deg,roll_deg,wx_rad,wy_rad,fl_deg,fr_deg,rl_deg,rr_deg,pitch_rate_dps,roll_rate_dps,body_slip_deg,"
    + ",".join(f"{w}_{f}" for w in WHEELS for f in
               ("travel_m", "vcomp_mps", "spring_N", "damper_N", "arb_N", "bump_N", "qx", "qy", "combined_g"))
    + ",solver_substeps,state_hash"
)


def _synthetic_capture(params, legacy=False):
    """Build a kinematically consistent capture that exercises all diagnostics."""
    dt = 1.0 / 60.0
    duration = 14.0
    n = int(duration / dt) + 1
    mass = params["mass_kg"]
    grav = params["gravity_mps2"]
    izz = params["inertia_zz_kgm2"]
    damp = params["angular_damping"]
    rho = params["air_density"]

    # Heading yaw(t): straight until 8 s, then a right-hand corner.
    def yaw_rate_target(t):
        if t < 8.0:
            return 0.0
        if t < 8.8:
            return 0.38 * (t - 8.0) / 0.8
        if t < 13.2:
            return 0.38
        if t < 14.0:
            return 0.38 * max(0.0, (14.0 - t) / 0.8)
        return 0.0

    def speed_target(t):
        if t < 6.5:
            return 4.5 * t
        if t < 8.0:
            return 29.25 - 7.0 * (t - 6.5)
        if t < 10.0:
            return 18.75 + 1.5 * (t - 8.0)
        return 21.75

    times = [round(i * dt, 8) for i in range(n)]
    yaw = [0.0] * n
    yaw_rate = [0.0] * n
    speed = [speed_target(t) for t in times]
    # integrate yaw from target rate; log rate as central derivative (matches d(yaw)/dt)
    for i in range(1, n):
        rmid = 0.5 * (yaw_rate_target(times[i - 1]) + yaw_rate_target(times[i]))
        yaw[i] = yaw[i - 1] + math.degrees(rmid * (times[i] - times[i - 1]))
    for i in range(n):
        yaw[i] = round(yaw[i], 6)
    for i in range(n):
        if i == 0:
            r = (math.radians(yaw[1]) - math.radians(yaw[0])) / (times[1] - times[0])
        elif i == n - 1:
            r = (math.radians(yaw[i]) - math.radians(yaw[i - 1])) / (times[i] - times[i - 1])
        else:
            r = (math.radians(yaw[i + 1]) - math.radians(yaw[i - 1])) / (times[i + 1] - times[i - 1])
        yaw_rate[i] = round(math.degrees(r), 5)
    vx = [round(speed[i] * math.cos(math.radians(yaw[i])), 6) for i in range(n)]
    vy = [round(speed[i] * math.sin(math.radians(yaw[i])), 6) for i in range(n)]
    vz = [0.0] * n
    x = [0.0] * n
    y = [0.0] * n
    for i in range(1, n):
        x[i] = round(x[i - 1] + 0.5 * (vx[i - 1] + vx[i]) * dt, 6)
        y[i] = round(y[i - 1] + 0.5 * (vy[i - 1] + vy[i]) * dt, 6)
    z = [0.5] * n
    front_deg = []
    for i in range(n):
        r = math.radians(yaw_rate[i])
        u = speed[i]
        if u > 1.0 and abs(r) > 1e-6:
            steer = math.degrees(math.atan2(params["wheelbase_m"] * r, u))
        else:
            steer = 0.0
        steered = 4.5 * math.sin((times[i] - 8.0) / 4.0 * math.pi) if 8.0 <= times[i] <= 12.5 else 0.0
        # Use realistic Ackermann centre angle while yawing.
        front_deg.append(round(max(-8.0, min(8.0, steer if abs(steer) > 0.05 else 0.0)), 5))
    throttle = []
    brake_in = []
    for t in times:
        if t < 6.5:
            throttle.append(1.0)
            brake_in.append(0.0)
        elif t < 8.0:
            throttle.append(0.0)
            brake_in.append(0.7)
        else:
            throttle.append(0.4)
            brake_in.append(0.0)
    # Aero / drag from v^2.
    drag = [round(0.5 * rho * speed[i] ** 2 * params["cda_expected"], 3) for i in range(n)]
    down = [round(0.5 * rho * speed[i] ** 2 * params["down_area_baseline"], 3) for i in range(n)]
    aero_front = [round(0.375 * v, 3) for v in down]
    aero_rear = [round(0.625 * v, 3) for v in down]
    # Interval targets for body force / yaw moment.
    n_int = n - 1
    Fx_t = []
    Fy_t = []
    Mz_t = []
    L_t = []
    for i in range(n_int):
        t0, t1 = times[i], times[i + 1]
        dti = t1 - t0
        yawr = math.radians(yaw[i])
        cy, sy = math.cos(yawr), math.sin(yawr)
        ax = (vx[i + 1] - vx[i]) / dti
        ay = (vy[i + 1] - vy[i]) / dti
        al = ax * cy + ay * sy
        at = -ax * sy + ay * cy
        Fx_t.append(mass * al + 0.5 * (drag[i] + drag[i + 1]))
        Fy_t.append(mass * at)
        r0 = math.radians(yaw_rate[i])
        r1 = math.radians(yaw_rate[i + 1])
        alpha = (r1 - r0) / dti
        Mz_t.append(izz * alpha + izz * damp * 0.5 * (r0 + r1))
        L_t.append(mass * grav + 0.5 * (down[i] + down[i + 1]))

    def sequential(targets):
        rows = [0.0] * n
        rows[0] = targets[0]
        for i in range(1, n - 1):
            rows[i] = 2.0 * targets[i - 1] - rows[i - 1]
        rows[n - 1] = targets[-1]
        return rows
    Fx_row = sequential(Fx_t)
    Fy_row = sequential(Fy_t)
    Mz_row = sequential(Mz_t)
    L_row = sequential(L_t)
    # Limits so the 2x2 lateral split stays physical (smooth targets keep this close).
    # Wheel-level synthesis.
    wheel_data = {w: {k: [] for k in ("load_N", "vx_mps", "slip_rad", "kappa", "fx_N", "fy_N", "grip_N")}
                  for w in WHEELS}
    raw_fx = []
    drive_N = []
    brake_N = []
    rolling_N = []
    sigma = 0.00001
    for i in range(n):
        deltas = wheel_deltas(front_deg[i], "ackermann", params)
        dl, dr = deltas
        steer_map = {"fl": dl, "fr": dr, "rl": 0.0, "rr": 0.0}
        # Longitudinal: equal body-frame split; lateral: front/rear split from Mz.
        fxb_each = 0.25 * Fx_row[i]
        fy_f = (Mz_row[i] + params["rear_arm_m"] * Fy_row[i]) / params["wheelbase_m"]
        fy_r = Fy_row[i] - fy_f
        fyb_map = {"fl": 0.5 * fy_f, "fr": 0.5 * fy_f, "rl": 0.5 * fy_r, "rr": 0.5 * fy_r}
        # Load shares with lateral transfer proportional to a_lat.
        a_lat = deriv_a_lat = 0.0
        if 0 < i < n - 1:
            yawr = math.radians(yaw[i])
            cy, sy = math.cos(yawr), math.sin(yawr)
            ax = (vx[i + 1] - vx[i - 1]) / (times[i + 1] - times[i - 1])
            ay = (vy[i + 1] - vy[i - 1]) / (times[i + 1] - times[i - 1])
            a_lat = -ax * sy + ay * cy
        lt = max(-0.08, min(0.08, a_lat / 9.8 * 0.06))
        shares = {"fl": 0.26 - lt, "fr": 0.24 + lt, "rl": 0.25 - lt, "rr": 0.25 + lt}
        for w in WHEELS:
            fxb = fxb_each
            fyb = fyb_map[w]
            d = steer_map[w]
            cs, sn = math.cos(d), math.sin(d)
            fxw = fxb * cs + fyb * sn
            fyw = -fxb * sn + fyb * cs
            if legacy:
                # legacy capture still matches body forces (steering active)
                pass
            load = max(200.0, shares[w] * L_row[i])
            # Keep friction-circle headroom while staying tied to load.
            grip = max(1.25 * load, math.hypot(fxw, fyw) * 1.08)
            wheel_data[w]["load_N"].append(round(load, 3))
            wheel_data[w]["fx_N"].append(round(fxw, 3))
            wheel_data[w]["fy_N"].append(round(fyw, 3))
            wheel_data[w]["grip_N"].append(round(grip, 3))
            wheel_data[w]["vx_mps"].append(round(max(0.0, speed[i] - 0.3 * abs(math.radians(yaw_rate[i]))), 6))
            wheel_data[w]["slip_rad"].append(round(max(-0.5, min(0.5, -fyb / max(1.0, 1.25 * load))), 6))
            wheel_data[w]["kappa"].append(round(max(-0.1, min(0.1, fxb / max(1.0, 1.25 * load) * 0.05)), 6))
        raw = sum(wheel_data[w]["fx_N"][-1] for w in WHEELS)
        raw_fx.append(raw)
        roll = 250.0 if speed[i] > 0.5 else 0.0
        brk = max(0.0, -raw) if brake_in[i] > 0.05 else 0.0
        drv = raw + brk + roll
        drive_N.append(round(drv, 3))
        brake_N.append(round(brk, 3))
        rolling_N.append(round(roll, 3))
    # Battery power identity matches UltraDrive constants.
    drive_kW = []
    regen_kW = []
    dc_kW = []
    for i in range(n):
        dk = max(0.0, drive_N[i]) * speed[i] * 0.5 / 1000.0
        rk = max(0.0, brake_N[i]) * speed[i] * 0.2 / 1000.0
        drive_kW.append(round(dk, 5))
        regen_kW.append(round(rk, 5))
        dc = params["aux_kw"] + dk / (params["gear_efficiency"] * params["inverter_efficiency"]) - params["regen_efficiency"] * rk
        dc_kW.append(round(dc, 5))
    spin = {w: [] for w in WHEELS}
    for w in WHEELS:
        ang = 0.0
        for i in range(n):
            ang = (ang + math.degrees(speed[i] / 0.35 * dt)) % 360.0
            spin[w].append(round(ang, 4))
    rows = []
    header = LEGACY_HEADER if legacy else FULL_HEADER
    cols = header.split(",")
    for i in range(n):
        vals = {}
        for c in cols:
            if c == "time_s":
                vals[c] = f"{times[i]:.8f}"
            elif c == "dt_s":
                vals[c] = f"{dt:.8f}"
            elif c == "x_m":
                vals[c] = f"{x[i]:.6f}"
            elif c == "y_m":
                vals[c] = f"{y[i]:.6f}"
            elif c == "z_m":
                vals[c] = f"{z[i]:.6f}"
            elif c == "vx_mps":
                vals[c] = f"{vx[i]:.6f}"
            elif c == "vy_mps":
                vals[c] = f"{vy[i]:.6f}"
            elif c == "vz_mps":
                vals[c] = f"{vz[i]:.6f}"
            elif c == "yaw_deg":
                vals[c] = f"{yaw[i]:.6f}"
            elif c == "yaw_rate_dps":
                vals[c] = f"{yaw_rate[i]:.5f}"
            elif c == "station_m":
                vals[c] = f"{speed[i] * times[i]:.4f}"
            elif c == "throttle":
                vals[c] = f"{throttle[i]:.5f}"
            elif c == "brake":
                vals[c] = f"{brake_in[i]:.5f}"
            elif c == "front_deg":
                vals[c] = f"{front_deg[i]:.5f}"
            elif c == "contacts":
                vals[c] = "4"
            elif c == "drive_N":
                vals[c] = f"{drive_N[i]:.3f}"
            elif c == "brake_N":
                vals[c] = f"{brake_N[i]:.3f}"
            elif c == "regen_N":
                vals[c] = "0.000"
            elif c == "rolling_N":
                vals[c] = f"{rolling_N[i]:.3f}"
            elif c == "drag_N":
                vals[c] = f"{drag[i]:.3f}"
            elif c == "down_N":
                vals[c] = f"{down[i]:.3f}"
            elif c == "drive_kW":
                vals[c] = f"{drive_kW[i]:.5f}"
            elif c == "regen_kW":
                vals[c] = f"{regen_kW[i]:.5f}"
            elif c == "dc_kW":
                vals[c] = f"{dc_kW[i]:.5f}"
            elif c == "limit_kW":
                vals[c] = "1330.00000"
            elif c == "soc":
                vals[c] = "0.960000000"
            elif c == "burst_MJ":
                vals[c] = "10.950000"
            elif c in ("front_rpm", "rl_rpm", "rr_rpm", "front_Nm", "rl_Nm", "rr_Nm",
                       "pitch_deg", "roll_deg", "wx_rad", "wy_rad", "pitch_rate_dps",
                       "roll_rate_dps", "body_slip_deg"):
                vals[c] = "0.000"
            elif c in ("fl_deg", "fr_deg", "rl_deg", "rr_deg"):
                w = c[:2]
                vals[c] = f"{spin[w][i]:.4f}"
            elif c == "solver_substeps":
                vals[c] = "16"
            elif c == "state_hash":
                vals[c] = str(10000000000000000000 + i)
            elif c == "gear":
                vals[c] = "2"
            elif c == "shift_cut":
                vals[c] = "0.0000"
            elif c == "launch_scale":
                vals[c] = "1.0000"
            elif c == "diff_mode":
                vals[c] = "1"
            elif c in ("aero_drag_N",):
                vals[c] = f"{drag[i]:.3f}"
            elif c == "aero_front_N":
                vals[c] = f"{aero_front[i]:.3f}"
            elif c == "aero_rear_N":
                vals[c] = f"{aero_rear[i]:.3f}"
            elif c == "aero_cop_m":
                vals[c] = "1.8000"
            elif c in ("assist_tc_cut", "assist_drive_cut", "assist_esc_yaw_Nm",
                       "assist_launch_scale", "aero_side_N", "aero_yaw_Nm", "steer_ffb",
                       "steer_torque_Nm"):
                vals[c] = "0.000"
            elif c in ("assist_esc_active", "assist_tc_active"):
                vals[c] = "0"
            elif c == "physics_mode":
                vals[c] = "1"
            elif c == "extra_future_col":
                vals[c] = "unused"
            else:
                # per-wheel suffix fields
                w, suffix = c.split("_", 1)
                if w in WHEELS and suffix in ("load_N", "vx_mps", "slip_rad", "kappa", "fx_N", "fy_N", "grip_N"):
                    vals[c] = f"{wheel_data[w][suffix][i]:.6f}"
                elif w in WHEELS and suffix in ("tire_temp_C", "mu_scale"):
                    vals[c] = "85.000" if suffix == "tire_temp_C" else "1.00000"
                elif w in WHEELS and suffix in ("relax_kappa",):
                    vals[c] = f"{wheel_data[w]['kappa'][i]:.5f}"
                elif w in WHEELS:
                    vals[c] = "0.000"
                else:
                    vals[c] = "0"
        rows.append(",".join(vals.get(c, "0") for c in cols))
    log_text = (
        "LogInit: Command Line: -game -nullrhi -nosound -unattended -benchmark -UseFixedTimeStep "
        "-FPS=60 -TourAI -TourAILaps=1\n"
        "[2026.01.01-00.00.00:000][  0]LogTemp: Display: TOUR physics mode=active\n"
        "[2026.01.01-00.00.00:000][  0]LogTemp: Display: TOUR ready, body=1 mass=2435.0\n"
        "[2026.01.01-00.00.01:000][100]LogTemp: Display: TOUR AI PASS laps=1 station=0.0 m time=14.000 s\n"
    )
    return header + "\n" + "\n".join(rows) + "\n", log_text


def run_self_test():
    print("ForceGraphReport self-test: generating synthetic capture...")
    failures = []
    with tempfile.TemporaryDirectory(prefix="tour-force-selftest-") as td:
        root = Path(td)
        params = dict(DEFAULT_PARAMS)
        for variant, legacy in (("full", False), ("legacy", True)):
            cap_dir = root / f"synth_{variant}"
            cap_dir.mkdir(parents=True, exist_ok=True)
            csv_text, log_text = _synthetic_capture(params, legacy=legacy)
            (cap_dir / "power.csv").write_text(csv_text, encoding="utf-8")
            if not legacy:
                (cap_dir / "game.log").write_text(log_text, encoding="utf-8")
            out_dir = root / f"out_{variant}"
            try:
                result, d, deriv = evaluate_capture(cap_dir, None, dict(params), "auto")
                write_report(out_dir, result, d, deriv)
                if result["verdict"] != "PASS":
                    failures.append(f"{variant}: verdict {result['verdict']} failed={result['failed_checks']}")
                for c in result["checks"]:
                    if c["status"] == "FAIL":
                        failures.append(f"{variant}: check {c['id']} FAIL: {c.get('detail','')} metrics={c['metrics']}")
                for name in ("longitudinal_vs_speed.svg", "lateral_yaw_vs_speed.svg",
                             "per_wheel_corner.svg", "force_residuals.svg"):
                    p = out_dir / name
                    if not p.exists() or p.stat().st_size < 500:
                        failures.append(f"{variant}: missing/small SVG {name}")
                    else:
                        txt = p.read_text(encoding="utf-8")
                        if "<svg" not in txt or "</svg>" not in txt:
                            failures.append(f"{variant}: malformed SVG {name}")
                if not (out_dir / "report.md").exists() or "TOUR FORCE GRAPH PASS" not in (out_dir / "report.md").read_text(encoding="utf-8"):
                    failures.append(f"{variant}: report.md missing PASS verdict")
                if not (out_dir / f"synth_{variant}-force-report.json").exists():
                    failures.append(f"{variant}: JSON report missing")
                if legacy:
                    # legacy must still PASS with missing optional aero/assist/mode cols
                    if result["schema"]["missing_optional_columns"] == []:
                        failures.append("legacy: expected missing optional columns to be reported")
                    if "aero_speed2" in result["failed_checks"]:
                        failures.append("legacy: aero check should not fail when optional cols missing")
                else:
                    if not result["schema"]["unknown_columns"]:
                        failures.append("full: expected unknown extra column to be tolerated")
                    if result["steering"]["mode"] != "ackermann":
                        failures.append("full: expected inferred Ackermann steering")
                    if result["checks"][-1]["status"] not in ("PASS", "not logged"):
                        failures.append("full: units check failed")
            except Exception as exc:  # noqa: BLE001
                failures.append(f"{variant}: exception {type(exc).__name__}: {exc}")
        # Header robustness: reordered columns + BOM + whitespace + quoted header
        try:
            cap_dir = root / "synth_reordered"
            cap_dir.mkdir(parents=True, exist_ok=True)
            csv_text, log_text = _synthetic_capture(dict(DEFAULT_PARAMS), legacy=False)
            lines = csv_text.splitlines()
            header = lines[0].split(",")
            order = list(reversed(range(len(header))))
            new_header = ",".join(" " + header[k] + " " for k in order)
            new_rows = [",".join(row.split(",")[k] for k in order) for row in lines[1:]]
            (cap_dir / "power.csv").write_bytes(("\ufeff" + new_header + "\n" + "\n".join(new_rows) + "\n").encode("utf-8"))
            result, d, deriv = evaluate_capture(cap_dir, None, dict(DEFAULT_PARAMS), "auto")
            if result["verdict"] != "PASS":
                failures.append(f"reordered: verdict {result['verdict']} failed={result['failed_checks']}")
        except Exception as exc:  # noqa: BLE001
            failures.append(f"reordered: exception {type(exc).__name__}: {exc}")
        # Missing required columns must fail cleanly, not crash the CLI.
        try:
            cap_dir = root / "synth_missing"
            cap_dir.mkdir(parents=True, exist_ok=True)
            csv_text, _ = _synthetic_capture(dict(DEFAULT_PARAMS), legacy=True)
            lines = csv_text.splitlines()
            header = [h for h in lines[0].split(",") if h != "drive_N"]
            drop_idx = lines[0].split(",").index("drive_N")
            rows2 = [",".join([v for j, v in enumerate(row.split(",")) if j != drop_idx]) for row in lines[1:10]]
            (cap_dir / "power.csv").write_text(",".join(header) + "\n" + "\n".join(rows2) + "\n", encoding="utf-8")
            try:
                evaluate_capture(cap_dir, None, dict(DEFAULT_PARAMS), "auto")
                failures.append("missing required column: expected ValueError")
            except ValueError:
                pass
        except Exception as exc:  # noqa: BLE001
            failures.append(f"missing: exception {type(exc).__name__}: {exc}")
    if failures:
        for f in failures:
            print("FAIL:", f)
        print("TOUR FORCE GRAPH SELF-TEST FAIL")
        return 1
    print("Synthetic capture verdicts: PASS (full), PASS (legacy header), PASS (reordered/BOM)")
    print("TOUR FORCE GRAPH SELF-TEST PASS")
    return 0


# ---------------------------------------------------------------------------
# CLI
# ---------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Force consistency diagnostics, Markdown/JSON report and SVG force graphs for UnrealTour power.csv captures."
    )
    parser.add_argument("capture_dir", nargs="?", type=Path,
                        help="Capture directory containing power.csv (and optionally game.log), or a power.csv path.")
    parser.add_argument("--out", type=Path, default=None,
                        help="Output directory for report.md, JSON and SVG graphs.")
    parser.add_argument("--log", type=Path, default=None,
                        help="Explicit game.log path (default: <capture_dir>/game.log).")
    parser.add_argument("--self-test", action="store_true",
                        help="Generate a synthetic capture and verify parser, diagnostics, SVG and legacy-header handling.")
    parser.add_argument("--steering", choices=("auto", "ackermann", "straight"), default="auto",
                        help="Wheel-frame steering reconstruction (default auto-infer from residuals).")
    parser.add_argument("--mass", type=float, default=None,
                        help="Override vehicle mass kg (default: game.log mass or 2435.0).")
    parser.add_argument("--gravity", type=float, default=DEFAULT_PARAMS["gravity_mps2"],
                        help="Gravity m/s^2 (default 9.8 UE).")
    parser.add_argument("--inertia-zz", type=float, default=DEFAULT_PARAMS["inertia_zz_kgm2"],
                        help="Yaw inertia kg m^2 (default 5611.863).")
    parser.add_argument("--angular-damping", type=float, default=DEFAULT_PARAMS["angular_damping"],
                        help="Chassis angular damping 1/s (default 0.0; Step 12 removed artificial 0.68 crutch).")
    parser.add_argument("--quiet", action="store_true", help="Suppress per-check summary lines.")
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()
    if args.capture_dir is None:
        parser.error("capture_dir is required unless --self-test is used")
    if args.out is None:
        parser.error("--out is required")
    params = dict(DEFAULT_PARAMS)
    params["gravity_mps2"] = args.gravity
    params["inertia_zz_kgm2"] = args.inertia_zz
    params["angular_damping"] = args.angular_damping
    params["_mass_from_cli"] = args.mass is not None
    if args.mass is not None:
        params["mass_kg"] = args.mass
        params["_mass_source"] = "CLI --mass"
    try:
        result, d, deriv = evaluate_capture(args.capture_dir, args.log, params, args.steering)
        write_report(args.out, result, d, deriv)
    except Exception as exc:  # noqa: BLE001
        print(f"TOUR FORCE GRAPH FAIL")
        print(f"error: {type(exc).__name__}: {exc}")
        return 1
    if not args.quiet:
        print_summary(result, args.out)
    else:
        print(f"TOUR FORCE GRAPH {result['verdict']}")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
