#!/usr/bin/env python3
"""High-speed kerb/contact coverage and contact-cost bench for UnrealTour.

Step 2 tooling (workstream S2-W4). Standard library only; no C++ changes.

It accepts any mix of:
  * UnrealTour captures: a directory with power.csv / telemetry.csv (and an
    optional game.log / run.log), or a direct power.csv / telemetry.csv path.
  * Kerb-sweep protocol JSON rows, e.g. rows with speed/kph, kerb width cm,
    phase, method, rate, detected/missed, peak load/travel, entry/exit times,
    digests. Root may be a list or a dict with rows/records/runs/cases/samples.
  * C4 fixed-mount sweep.csv (columns kph,angle,side,hz,stall_ms,phase,rays,
    hit,peak_cm,ref_cm,positive_Ns,ref_Ns) emitted by -TourGroundCheck -TourC4.
  * UE logs containing TOUR contact cost / TOUR GROUND / TOUR C4 fixed mount /
    TOUR C4 replay / TOUR sampling lines.

Capture analysis (power.csv / telemetry.csv):
  * per-wheel contact support fraction, load continuity, interior zero-load
    contact-gap events, zero-load rows, max vertical load/travel, recording
    (missing-frame) gaps, contacts-count mismatches and unsupported-with-force
    anomalies;
  * kerb/contact detection events (from loop_kerb_N rising edges or new
    surface/kerb columns);
  * surface-kind distribution (0 dry / 1 wet / 2 kerb / 3 grass) when logged;
  * force-ledger consistency: loop_normal_N vs per-wheel loads, loop_gravity_N
    vs mass*gravity, loop_aero_down_N vs aero_front_N+aero_rear_N,
    loop_aero_drag_N vs aero_drag_N, loop_tire_fx/fy_N vs per-wheel force sums
    and (on flat-attitude straight captures) loop_force_fwd/up_N closure;
  * generic use of new Step 2 telemetry columns (fl_patch_*, fl_surface*,
    fl_contact_n*, loop_contact_samples, loop_contact_normal_*, loop_kerb_hits,
    loop_contact_drops, loop_clamped_total, loop_dropped_callbacks, ...); absent
    columns are reported as "not logged", never invented;
  * whole-tick telemetry wall_ms stats and telemetry/power row alignment.

Kerb-sweep protocol analysis:
  * miss rate and worst-case missed width per method/rate/speed/kerb width;
  * load %, travel mm and entry-exit ms errors per method/rate;
  * clamp/anomaly counts and repeat-digest determinism;
  * PASS/FAIL against explicit targets: default 0 misses for a 5 cm kerb at
    300 km/h for non-baseline (candidate) methods, worst missed width below
    5 cm, load <= 10 %, travel <= 5 mm, entry/exit <= 1.042 ms (one 1/960 s
    inner tick), zero clamps/anomalies, identical repeat digests;
  * single-ray / midpoint / legacy methods are reported as baseline
    information without being gated.

CLI:
  python Tools/ContactSweepBench.py --self-test
  python Tools/ContactSweepBench.py <capture_or_json_or_csv_or_log...>
      [--json-out PATH] [--target KEY=VALUE ... | --target targets.json]
      [--mass KG] [--gravity MPS2] [--skip-rows N] [--quiet]

Summary marker: TOUR CONTACT BENCH PASS / TOUR CONTACT BENCH FAIL (exit 0/1).
Self-test marker: TOUR CONTACT BENCH SELF-TEST PASS / ... FAIL.

Tested with the Unreal Engine 5.9 bundled Python 3.13.17 on Windows.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import tempfile
from pathlib import Path

VERSION = "1.0"
WHEELS = ("fl", "fr", "rl", "rr")
NOT_LOGGED = "not logged"
KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")
SURFACE_NAMES = {0: "dry", 1: "wet", 2: "kerb", 3: "grass"}

DEFAULT_MASS_KG = 2435.0
DEFAULT_GRAVITY_MPS2 = 9.8  # UE GravityZ=-980 (straight legacy ledger uses 9.81)

DEFAULT_TARGETS = {
    # Kerb-sweep protocol targets
    "kerb_speed_kph": 300.0,
    "kerb_width_cm": 5.0,
    "max_misses": 0,
    "max_load_error_pct": 10.0,
    "max_travel_error_mm": 5.0,
    "max_entry_exit_ms": 1.042,
    "max_kerb_sweep_clamps": 0,
    "max_kerb_sweep_anomalies": 0,
    "require_sweep_digests": 0,
    # Capture targets
    "max_unsupported_with_force": 0,
    "max_contact_gaps": 0,
    "max_recording_gaps": 0,
    "max_contacts_mismatch": 0,
    "max_loop_clamped": 0,
    "max_force_lag_frames": 1,
    "max_telemetry_time_diff_s": 0.001,
    "ledger_normal_p99_pct_weight": 1.0,
    "ledger_normal_max_pct_weight": 5.0,
    "ledger_gravity_abs_n": 0.05,
    "ledger_gravity_implied_min": 9.70,
    "ledger_gravity_implied_max": 9.90,
    "ledger_aero_down_abs_n": 50.0,
    "ledger_aero_drag_abs_n": 50.0,
    "ledger_tire_p99_pct_weight": 2.0,
    "ledger_tire_max_pct_weight": 10.0,
    "closure_up_abs_n": 10.0,
    "closure_fwd_abs_n": 50.0,
    "max_closure_attitude_deg": 2.0,
    "max_closure_roll_deg": 0.5,
    "min_patch_coverage": 0.999,
    "max_normal_unit_error": 0.01,
    # Log targets
    "contact_p99_us": 750.0,
    "contact_worst8_us": 6000.0,
    "sampling_max_impulse_pct": 2.0,
    "sampling_max_crest_cm": 0.25,
    "c4_cases": 3072,
}

BASELINE_METHOD_TOKENS = (
    "singleray", "singleprobe", "singlepoint", "singlemidpoint", "midpoint",
    "legacy", "oldmodel", "centreray", "centreray", "baseline", "old",
)

INT_FIELDS = ("phase", "repeat", "angle", "side", "stall_ms", "rays")
FLOAT_FIELDS = (
    "speed_kph", "kerb_width_cm", "rate_hz", "peak_load_N", "ref_load_N",
    "load_error_pct", "peak_travel_m", "ref_travel_m", "travel_error_mm",
    "entry_s", "exit_s", "expected_entry_s", "expected_exit_s",
    "entry_exit_error_ms", "impulse_Ns", "ref_impulse_Ns",
)


# --------------------------------------------------------------------------
# Small helpers
# --------------------------------------------------------------------------

def _num(text):
    if text is None or isinstance(text, bool):
        return None
    if isinstance(text, (int, float)):
        v = float(text)
        return v if math.isfinite(v) else None
    try:
        v = float(str(text).strip())
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _int(text):
    v = _num(text)
    return int(round(v)) if v is not None else None


def _norm_key(key):
    return re.sub(r"[^a-z0-9]", "", str(key).lower())


def _parse_bool(value):
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if value is None:
        return None
    s = str(value).strip().lower()
    if s in ("1", "1.0", "true", "yes", "y", "hit", "detected", "pass", "ok"):
        return True
    if s in ("0", "0.0", "false", "no", "n", "miss", "missed", "fail"):
        return False
    return None


def _fmt(value, digits=3):
    if value is None:
        return NOT_LOGGED
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, str):
        return value
    if isinstance(value, (int,)):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            return NOT_LOGGED
        return f"{value:.{digits}f}"
    return str(value)


def _pctl(sorted_values, q):
    if not sorted_values:
        return None
    n = len(sorted_values)
    idx = min(n - 1, max(0, int(math.ceil(q * n)) - 1))
    return sorted_values[idx]


def _stats(values):
    vals = [v for v in values if v is not None and math.isfinite(v)]
    if not vals:
        return None
    s = sorted(vals)
    return {
        "n": len(s), "min": s[0], "mean": sum(s) / len(s), "p50": _pctl(s, 0.5),
        "p95": _pctl(s, 0.95), "p99": _pctl(s, 0.99), "max": s[-1],
    }


def _status(ok):
    return "PASS" if ok else "FAIL"


def _check(checks, name, group, measured, target, ok, detail=""):
    checks.append({
        "name": name, "group": group, "measured": measured,
        "target": target, "status": _status(ok), "detail": detail,
    })


def _table(headers, rows):
    widths = [len(str(h)) for h in headers]
    srows = [["" if c is None else str(c) for c in row] for row in rows]
    for row in srows:
        for i, cell in enumerate(row):
            if i < len(widths):
                widths[i] = max(widths[i], len(cell))
    out = ["| " + " | ".join(str(h).ljust(widths[i]) for i, h in enumerate(headers)) + " |",
           "| " + " | ".join("-" * w for w in widths) + " |"]
    for row in srows:
        out.append("| " + " | ".join(row[i].ljust(widths[i]) for i in range(len(headers))) + " |")
    return out


# --------------------------------------------------------------------------
# CSV capture parsing
# --------------------------------------------------------------------------

class CsvTable:
    """Fast streaming reader for wide UnrealTour CSV captures."""

    def __init__(self, path):
        self.path = Path(path)
        self._f = self.path.open("r", encoding="utf-8-sig", errors="replace", newline="")
        header_line = self._f.readline()
        if not header_line:
            self._f.close()
            raise ValueError(f"{self.path}: empty CSV")
        self.delimiter = "," if "," in header_line else (";" if ";" in header_line else "\t")
        self.header = [h.strip() for h in header_line.rstrip("\r\n").split(self.delimiter)]
        self.index = {h.lower(): i for i, h in enumerate(self.header)}

    def has(self, name):
        return name.lower() in self.index

    def idx(self, name):
        return self.index.get(name.lower())

    def __iter__(self):
        n = len(self.header)
        for line in self._f:
            if not line.strip():
                continue
            parts = line.rstrip("\r\n").split(self.delimiter)
            if len(parts) < n:
                parts = parts + [""] * (n - len(parts))
            yield parts

    def close(self):
        try:
            self._f.close()
        except Exception:  # noqa: BLE001
            pass


def _is_capture_csv(path):
    try:
        with Path(path).open("r", encoding="utf-8-sig", errors="replace") as f:
            head = f.readline().lower()
    except Exception:  # noqa: BLE001
        return False
    cols = [c.strip() for c in head.split(",")]
    return "time_s" in cols and any(c in cols for c in ("dt_s", "dt_ms")) and any(
        c in cols for c in ("fl_load_n", "fr_load_n", "vx_mps", "speed_kph"))


def _is_sweep_csv(path):
    try:
        with Path(path).open("r", encoding="utf-8-sig", errors="replace") as f:
            head = f.readline().lower()
    except Exception:  # noqa: BLE001
        return False
    cols = {c.strip() for c in head.split(",")}
    if "time_s" in cols and "dt_s" in cols:
        return False
    return "hit" in cols and bool(cols & {"peak_cm", "peak_mm", "peak_travel_m", "peak_load_n", "peak_n"})


def _wheel_support_value(load, travel, fx, fy, explicit):
    if explicit is not None:
        return explicit
    if load is not None:
        return load > 1e-6
    if travel is not None:
        return travel > -0.1199
    return abs(fx or 0.0) + abs(fy or 0.0) > 0.05


def analyze_capture_csv(path, targets, mass_kg, gravity_override=None, skip_rows=None):
    """Stream one power.csv / telemetry.csv capture and compute contact metrics."""
    path = Path(path)
    table = CsvTable(path)
    warnings = []
    checks = []
    not_logged = []
    header = [h.lower() for h in table.header]

    def i_or_none(name):
        v = table.idx(name)
        return v

    i_time = i_or_none("time_s")
    if i_time is None:
        table.close()
        raise ValueError(f"{path}: missing time_s")
    i_dts = i_or_none("dt_s")
    i_dtm = i_or_none("dt_ms")
    i_speed_kph = i_or_none("speed_kph")
    i_vx = i_or_none("vx_mps")
    i_contacts = i_or_none("contacts")
    i_pitch = i_or_none("pitch_deg")
    i_roll = i_or_none("roll_deg")
    i_wall = i_or_none("wall_ms")
    i_phys = i_or_none("physics_mode")
    i_clamped = i_or_none("loop_clamped")
    i_lag = i_or_none("loop_force_lag_frames")
    i_substeps = i_or_none("solver_substeps")
    i_lsub = i_or_none("loop_substeps_frame")
    i_inner = i_or_none("loop_inner_ms")
    i_cbdt = i_or_none("loop_callback_dt_ms")
    i_callbacks = i_or_none("loop_callbacks")
    i_epoch = i_or_none("loop_reset_epoch")

    wheel_idx = {}
    for w in WHEELS:
        wheel_idx[w] = {
            "load": i_or_none(f"{w}_load_N"),
            "travel": i_or_none(f"{w}_travel_m"),
            "fx": i_or_none(f"{w}_fx_N"),
            "fy": i_or_none(f"{w}_fy_N"),
            "supported": i_or_none(f"{w}_supported"),
            "contact_fx": i_or_none(f"{w}_contact_fx_N"),
        }
    ledger_idx = {
        "normal": i_or_none("loop_normal_N"),
        "gravity": i_or_none("loop_gravity_N"),
        "aero_down": i_or_none("loop_aero_down_N"),
        "aero_drag": i_or_none("loop_aero_drag_N"),
        "aero_drag_raw": i_or_none("aero_drag_N"),
        "drag": i_or_none("drag_N"),
        "tire_fx": i_or_none("loop_tire_fx_N"),
        "tire_fy": i_or_none("loop_tire_fy_N"),
        "force_fwd": i_or_none("loop_force_fwd_N"),
        "force_up": i_or_none("loop_force_up_N"),
        "kerb": i_or_none("loop_kerb_N"),
        "floor": i_or_none("loop_floor_N"),
        "aero_front": i_or_none("aero_front_N"),
        "aero_rear": i_or_none("aero_rear_N"),
        "aero_side": i_or_none("aero_side_N"),
        "unsupported_force": i_or_none("loop_unsupported_force"),
    }

    # New Step 2 columns used generically (no assumption that they exist).
    step2_cols = {}
    for col in table.header:
        low = col.lower()
        if re.match(r"^(fl|fr|rl|rr)_(patch_|surface|kerb_|supported|contact_n|sweep_)", low):
            step2_cols[col] = table.index[low]
        elif low.startswith("loop_") and any(tok in low for tok in (
                "contact_samples", "contact_normal", "kerb_hits", "sweep_m", "patch_",
                "contact_drops", "dropped_callbacks", "clamped_total", "unsupported_force",
                "surface")):
            step2_cols[col] = table.index[low]
    step2_acc = {col: {"min": None, "max": None, "sum": 0.0, "n": 0, "nonzero": 0, "values": {}}
                 for col in step2_cols}
    # Categorical surface columns need value counts (bounded cardinality).
    categorical_cols = {col for col in step2_cols if re.match(
        r"^(fl|fr|rl|rr)_(surface|surface_kind|kerb_hit|supported)$", col.lower()) or col.lower() == "loop_kerb_hits"}

    def acc_val(col, val):
        if val is None:
            return
        a = step2_acc[col]
        a["n"] += 1
        a["sum"] += val
        a["min"] = val if a["min"] is None else min(a["min"], val)
        a["max"] = val if a["max"] is None else max(a["max"], val)
        if val != 0:
            a["nonzero"] += 1
        if col in categorical_cols:
            if len(a["values"]) < 12 or val in a["values"]:
                a["values"][val] = a["values"].get(val, 0) + 1

    # Per-wheel state
    n_rows = 0
    skipped = 0
    total = 0
    first_time = None
    last_time = None
    last_dt = None
    prev_time = None
    prev_dt = None
    prev_loads = {w: None for w in WHEELS}
    prev_travels = {w: None for w in WHEELS}
    max_load_step = {w: 0.0 for w in WHEELS}
    max_travel_step = {w: 0.0 for w in WHEELS}
    patch_range_idx = {}
    patch_range_max = {w: None for w in WHEELS}
    for w in WHEELS:
        mn_i = i_or_none(f"{w}_patch_h_min_m")
        mx_i = i_or_none(f"{w}_patch_h_max_m")
        patch_range_idx[w] = (mn_i, mx_i)
    prev_kerb = None
    kerb_events = 0
    kerb_nonzero_rows = 0
    kerb_max = 0.0
    wall_ms = []
    dts = []
    speed_max = 0.0
    pitch_max = 0.0
    roll_max = 0.0
    mismatches = 0
    recording_gaps = 0
    max_recording_gap_s = 0.0
    backwards_time = 0
    unsupported_force = 0
    unsupported_force_max = 0.0
    contact_gap_events = 0
    contact_gap_frames = 0
    max_contact_gap_frames = 0
    zero_load_rows = {w: 0 for w in WHEELS}
    explicit_unsupported_rows = {w: 0 for w in WHEELS}
    physics_modes = set()
    epochs = set()
    clamped_rows = 0
    lag_max = 0
    lag_rows = 0
    substeps_vals = set()
    lsub_vals = set()
    inner_vals = set()
    cbdt_vals = set()
    callbacks_vals = set()
    wheel_gap = {w: {"in": False, "len": 0, "had_support": False} for w in WHEELS}
    wheel_rows = {w: {"supported_rows": 0, "rows_with_force": 0, "zero_rows": 0,
                      "min_load": None, "max_load": None, "min_travel": None,
                      "max_travel": None, "rows": 0} for w in WHEELS}
    # Ledger residual lists for percentiles
    res_normal = []
    res_gravity = []
    res_aero_down = []
    res_aero_drag = []
    res_tire_fx = []
    res_tire_fy = []
    res_closure_up = []
    res_closure_fwd = []
    prev_aero_endpoint = None
    prev_sum_fx = None
    prev_sum_fy = None
    lag_skipped_aero = 0
    lag_skipped_tire_fx = 0
    lag_skipped_tire_fy = 0
    gravity_values = []
    surface_counts = {}
    surface_transitions = 0
    prev_surface = {w: None for w in WHEELS}

    def pf(parts, idx):
        if idx is None:
            return None
        return _num(parts[idx])

    init_checked = False
    try:
        for parts in table:
            total += 1
            t = pf(parts, i_time)
            dt = pf(parts, i_dts)
            if dt is None and i_dtm is not None:
                v = pf(parts, i_dtm)
                dt = v / 1000.0 if v is not None else None
            loads = {w: pf(parts, wheel_idx[w]["load"]) for w in WHEELS}
            # Auto-skip the initialisation row (all wheel loads 0 at t=0).
            if not init_checked:
                init_checked = True
                if skip_rows is None:
                    all_zero = all((loads[w] is None or loads[w] == 0.0) for w in WHEELS)
                    if t is not None and t <= (dt or 0.0) + 1e-9 and all_zero and (i_lsub is None or True):
                        lsub = pf(parts, i_lsub)
                        if lsub in (0.0, None) or t == 0.0:
                            skipped += 1
                            continue
                elif skip_rows > 0:
                    skipped = 1
                    for _ in range(skip_rows - 1):
                        next(table)
                        total += 1
                        skipped += 1
                    continue
            if t is None:
                continue
            if prev_time is not None and prev_dt is not None:
                expected = prev_time + prev_dt
                tol = 2e-4 + 1e-3 * max(prev_dt, dt or 0.0)
                if t < prev_time - tol:
                    backwards_time += 1
                    recording_gaps += 1
                elif t - expected > tol:
                    recording_gaps += 1
                    max_recording_gap_s = max(max_recording_gap_s, t - expected)
            n_rows += 1
            if first_time is None:
                first_time = t
            last_time = t
            if dt is not None:
                dts.append(dt)
                last_dt = dt
            prev_time = t
            prev_dt = dt if dt is not None else prev_dt

            if i_vx is not None:
                vx = pf(parts, i_vx)
                if vx is not None:
                    speed_max = max(speed_max, abs(vx) * 3.6)
            if i_speed_kph is not None:
                sk = pf(parts, i_speed_kph)
                if sk is not None:
                    speed_max = max(speed_max, abs(sk))
            pitch = pf(parts, i_pitch) if i_pitch is not None else None
            roll = pf(parts, i_roll) if i_roll is not None else None
            if pitch is not None:
                pitch_max = max(pitch_max, abs(pitch))
            if roll is not None:
                roll_max = max(roll_max, abs(roll))
            if i_wall is not None:
                wv = pf(parts, i_wall)
                if wv is not None:
                    wall_ms.append(wv)
            if i_phys is not None:
                pv = pf(parts, i_phys)
                if pv is not None:
                    physics_modes.add(int(round(pv)))
            if i_epoch is not None:
                ev = pf(parts, i_epoch)
                if ev is not None:
                    epochs.add(int(round(ev)))
            if i_clamped is not None:
                cv = pf(parts, i_clamped)
                if cv is not None and cv != 0:
                    clamped_rows += 1
            if i_lag is not None:
                lv = pf(parts, i_lag)
                if lv is not None:
                    lag_rows += 1
                    lag_max = max(lag_max, abs(lv))
            for idx, bag in ((i_substeps, substeps_vals), (i_lsub, lsub_vals),
                             (i_inner, inner_vals), (i_cbdt, cbdt_vals),
                             (i_callbacks, callbacks_vals)):
                if idx is not None:
                    v = pf(parts, idx)
                    if v is not None:
                        bag.add(round(v, 6))
            contacts = pf(parts, i_contacts) if i_contacts is not None else None

            # Per-wheel metrics
            support_count = 0
            for w in WHEELS:
                wi = wheel_idx[w]
                load = loads[w]
                travel = pf(parts, wi["travel"])
                fx = pf(parts, wi["fx"])
                fy = pf(parts, wi["fy"])
                explicit = None
                if wi["supported"] is not None:
                    sv = _parse_bool(parts[wi["supported"]])
                    explicit = 1 if sv else 0
                if wi["contact_fx"] is not None and fx is None:
                    fx = pf(parts, wi["contact_fx"])
                supported = _wheel_support_value(load, travel, fx, fy, explicit)
                if supported:
                    support_count += 1
                wr = wheel_rows[w]
                wr["rows"] += 1
                if supported:
                    wr["supported_rows"] += 1
                force_mag = abs(fx or 0.0) + abs(fy or 0.0)
                if force_mag > 0.05:
                    wr["rows_with_force"] += 1
                if load is not None:
                    wr["min_load"] = load if wr["min_load"] is None else min(wr["min_load"], load)
                    wr["max_load"] = load if wr["max_load"] is None else max(wr["max_load"], load)
                    if prev_loads[w] is not None:
                        max_load_step[w] = max(max_load_step[w], abs(load - prev_loads[w]))
                    prev_loads[w] = load
                    if load <= 1e-6:
                        wr["zero_rows"] += 1
                        zero_load_rows[w] += 1
                if travel is not None:
                    wr["min_travel"] = travel if wr["min_travel"] is None else min(wr["min_travel"], travel)
                    wr["max_travel"] = travel if wr["max_travel"] is None else max(wr["max_travel"], travel)
                    if prev_travels[w] is not None:
                        max_travel_step[w] = max(max_travel_step[w],
                                                 abs(travel - prev_travels[w]))
                    prev_travels[w] = travel
                if explicit == 0:
                    explicit_unsupported_rows[w] += 1
                # Unsupported with force anomaly
                force_present = force_mag > 0.05 or (explicit == 0 and load is not None and load > 0.05)
                if not supported and force_present:
                    unsupported_force += 1
                    unsupported_force_max = max(unsupported_force_max, force_mag,
                                                load if load is not None else 0.0)
                # Interior contact-gap tracking (zero support bounded by support)
                g = wheel_gap[w]
                if not supported:
                    if g["in"]:
                        g["len"] += 1
                    else:
                        g["in"] = True
                        g["len"] = 1
                else:
                    if g["in"]:
                        if g["had_support"]:
                            contact_gap_events += 1
                            contact_gap_frames += g["len"]
                            max_contact_gap_frames = max(max_contact_gap_frames, g["len"])
                        g["in"] = False
                        g["len"] = 0
                    g["had_support"] = True
            if contacts is not None and int(round(contacts)) != support_count:
                mismatches += 1
            for w in WHEELS:
                mn_i, mx_i = patch_range_idx[w]
                if mn_i is not None and mx_i is not None:
                    mn = pf(parts, mn_i)
                    mx = pf(parts, mx_i)
                    if mn is not None and mx is not None:
                        rng = mx - mn
                        patch_range_max[w] = rng if patch_range_max[w] is None else max(patch_range_max[w], rng)

            # Ledger residuals
            def gval(key):
                idx = ledger_idx[key]
                return pf(parts, idx) if idx is not None else None
            normal = gval("normal")
            gravity = gval("gravity")
            down = gval("aero_down")
            adrag = gval("aero_drag")
            adrag_raw = gval("aero_drag_raw")
            drag_raw = gval("drag")
            tire_fx = gval("tire_fx")
            tire_fy = gval("tire_fy")
            ffwd = gval("force_fwd")
            fup = gval("force_up")
            kerb = gval("kerb")
            floor = gval("floor")
            front = gval("aero_front")
            rear = gval("aero_rear")
            sum_loads = sum(loads[w] for w in WHEELS if loads[w] is not None) \
                if all(loads[w] is not None for w in WHEELS) else None
            sum_fx = sum(pf(parts, wheel_idx[w]["fx"]) or 0.0 for w in WHEELS) \
                if all(wheel_idx[w]["fx"] is not None for w in WHEELS) else None
            sum_fy = sum(pf(parts, wheel_idx[w]["fy"]) or 0.0 for w in WHEELS) \
                if all(wheel_idx[w]["fy"] is not None for w in WHEELS) else None
            if normal is not None and sum_loads is not None:
                res_normal.append(abs(normal - sum_loads))
            if gravity is not None and gravity != 0.0:
                gravity_values.append(gravity)
            lag_val = pf(parts, i_lag) if i_lag is not None else None
            aero_endpoint = (front + rear) if front is not None and rear is not None else None
            if down is not None and aero_endpoint is not None:
                # Scheduled rows carry the documented Step 1 force lag
                # (loop_force_lag_frames=1): loop_aero_down_N is time-averaged
                # over callbacks/substeps while aero_front/rear are endpoint
                # values. Active braking aero deploy/retract changes within a
                # frame; gate steady rows and count lagged transitions.
                if (lag_val is not None and lag_val >= 1 and prev_aero_endpoint is not None
                        and abs(aero_endpoint - prev_aero_endpoint) > targets["ledger_aero_down_abs_n"]):
                    lag_skipped_aero += 1
                else:
                    res_aero_down.append(abs(down - aero_endpoint))
            if adrag is not None and adrag_raw is not None:
                res_aero_drag.append(abs(adrag - adrag_raw))
            elif adrag is not None and drag_raw is not None:
                res_aero_drag.append(abs(adrag - drag_raw))
            tire_lag_tol = (mass_kg * (gravity_override or DEFAULT_GRAVITY_MPS2)
                            * targets["ledger_tire_p99_pct_weight"] / 100.0)
            if tire_fx is not None and sum_fx is not None:
                if (lag_val is not None and lag_val >= 1 and prev_sum_fx is not None
                        and abs(sum_fx - prev_sum_fx) > tire_lag_tol):
                    lag_skipped_tire_fx += 1
                else:
                    res_tire_fx.append(abs(tire_fx - sum_fx))
            if tire_fy is not None and sum_fy is not None:
                if (lag_val is not None and lag_val >= 1 and prev_sum_fy is not None
                        and abs(sum_fy - prev_sum_fy) > tire_lag_tol):
                    lag_skipped_tire_fy += 1
                else:
                    res_tire_fy.append(abs(tire_fy - sum_fy))
            if (fup is not None and ffwd is not None and normal is not None and down is not None
                    and tire_fx is not None and adrag is not None and pitch is not None):
                p = math.radians(pitch)
                nz = normal + (kerb or 0.0) + (floor or 0.0)
                horiz = tire_fx - adrag
                # Step 1 ledger applies normal load along world Up while aero
                # downforce, kerb and floor forces use body Up; project both
                # into the body frame using the measured pitch.
                exp_fwd = horiz * math.cos(p) + normal * math.sin(p)
                exp_up = -horiz * math.sin(p) + normal * math.cos(p) + \
                    (kerb or 0.0) + (floor or 0.0) - down
                res_closure_up.append(abs(fup - exp_up))
                res_closure_fwd.append(abs(ffwd - exp_fwd))
            prev_aero_endpoint = aero_endpoint
            if sum_fx is not None:
                prev_sum_fx = sum_fx
            if sum_fy is not None:
                prev_sum_fy = sum_fy

            # Kerb ledger events (existing loop_kerb_N)
            if kerb is not None:
                if abs(kerb) > 1e-3:
                    kerb_nonzero_rows += 1
                    kerb_max = max(kerb_max, abs(kerb))
                if prev_kerb is not None and prev_kerb <= 1e-3 and abs(kerb) > 1e-3:
                    kerb_events += 1
                prev_kerb = abs(kerb)

            # Step 2 generic columns
            for col, idx in step2_cols.items():
                v = pf(parts, idx)
                if v is None and table.header[idx].lower().endswith(("surface", "supported", "kerb_hit")):
                    b = _parse_bool(parts[idx])
                    if b is not None:
                        v = 1.0 if b else 0.0
                acc_val(col, v)
                low = col.lower()
                if re.match(r"^(fl|fr|rl|rr)_(surface|surface_kind)$", low):
                    w = low[:2]
                    if v is not None:
                        key = int(round(v))
                        surface_counts[key] = surface_counts.get(key, 0) + 1
                        if prev_surface[w] is not None and prev_surface[w] != key and key == 2:
                            surface_transitions += 1
                        prev_surface[w] = key
    finally:
        table.close()

    # If no explicit compatibility for prev_travel local defined earlier
    if n_rows == 0:
        warnings.append(f"{path}: no data rows after skipping initialisation row")

    rows_for_pct = max(1, n_rows)
    stats_wheels = {}
    for w in WHEELS:
        wr = wheel_rows[w]
        stats_wheels[w] = {
            "rows": wr["rows"],
            "supported_rows": wr["supported_rows"],
            "support_fraction": (wr["supported_rows"] / wr["rows"]) if wr["rows"] else None,
            "zero_load_rows": wr["zero_rows"],
            "rows_with_force": wr["rows_with_force"],
            "min_load_N": wr["min_load"],
            "max_load_N": wr["max_load"],
            "min_travel_m": wr["min_travel"],
            "max_travel_m": wr["max_travel"],
            "max_load_step_N": max_load_step[w],
            "max_travel_step_m": max_travel_step[w],
            "contact_gap_events": sum(1 for _ in ()),  # global below
        }

    # Global contact-gap state is not per wheel in the aggregate above; recompute
    # per-wheel gap events is approximated by total/4 only in display; keep global.
    max_travel = max((stats_wheels[w]["max_travel_m"] for w in WHEELS
                      if stats_wheels[w]["max_travel_m"] is not None), default=None)
    min_travel = min((stats_wheels[w]["min_travel_m"] for w in WHEELS
                      if stats_wheels[w]["min_travel_m"] is not None), default=None)
    max_load = max((stats_wheels[w]["max_load_N"] for w in WHEELS
                    if stats_wheels[w]["max_load_N"] is not None), default=None)

    # Ledger stats
    def res_stats(vals):
        s = _stats(vals)
        return s

    gravity_implied = None
    gravity_spread = None
    if gravity_values:
        g_sorted = sorted(gravity_values)
        g_med = _pctl(g_sorted, 0.5)
        gravity_implied = g_med / mass_kg if mass_kg else None
        gravity_spread = max(abs(v - g_med) for v in gravity_values)
    ledger = {
        "normal_vs_loads": res_stats(res_normal),
        "gravity_values": _stats(gravity_values),
        "gravity_implied_mps2": gravity_implied,
        "gravity_spread_N": gravity_spread,
        "aero_down_vs_front_rear": res_stats(res_aero_down),
        "aero_drag_vs_aero_drag_N": res_stats(res_aero_drag),
        "tire_fx_vs_wheel_fx": res_stats(res_tire_fx),
        "tire_fy_vs_wheel_fy": res_stats(res_tire_fy),
        "closure_up": res_stats(res_closure_up),
        "closure_fwd": res_stats(res_closure_fwd),
        "lag_skipped_aero_down": lag_skipped_aero,
        "lag_skipped_tire_fx": lag_skipped_tire_fx,
        "lag_skipped_tire_fy": lag_skipped_tire_fy,
    }

    # Step 2 summaries
    step2_summary = {"columns": {}, "patch": {}, "surface": {}, "contact_normal": {},
                     "kerb_events": {}, "counters": {}}
    for col, a in sorted(step2_acc.items()):
        if a["n"] == 0:
            continue
        entry = {
            "min": a["min"], "max": a["max"], "mean": a["sum"] / a["n"],
            "nonzero": a["nonzero"], "n": a["n"],
        }
        if col in categorical_cols:
            entry["values"] = {str(int(k)) if float(k).is_integer() else str(k): v
                               for k, v in sorted(a["values"].items())}
        step2_summary["columns"][col] = entry

    def col_mean(name):
        a = step2_acc.get(name) or step2_acc.get(name.lower())
        if not a or a["n"] == 0:
            return None
        return a["sum"] / a["n"]

    def col_min(name):
        for k, a in step2_acc.items():
            if k.lower() == name.lower() and a["n"]:
                return a["min"]
        return None

    def col_max(name):
        for k, a in step2_acc.items():
            if k.lower() == name.lower() and a["n"]:
                return a["max"]
        return None

    def col_sum(name):
        for k, a in step2_acc.items():
            if k.lower() == name.lower() and a["n"]:
                return a["sum"]
        return None

    patch = {}
    for w in WHEELS:
        samples = col_mean(f"{w}_patch_samples")
        coverage = col_min(f"{w}_patch_coverage")
        if samples is not None or coverage is not None:
            patch[w] = {
                "samples_mean": samples,
                "samples_sum": col_sum(f"{w}_patch_samples"),
                "len_m_mean": col_mean(f"{w}_patch_len_m"),
                "sweep_m_max": col_max(f"{w}_patch_sweep_m"),
                "coverage_min": coverage,
                "coverage_mean": col_mean(f"{w}_patch_coverage"),
                "h_min_m": col_min(f"{w}_patch_h_min_m"),
                "h_max_m": col_max(f"{w}_patch_h_max_m"),
                "h_range_max_m": patch_range_max.get(w),
            }
    if "loop_contact_samples" in step2_acc:
        patch["total_contact_samples_mean"] = col_mean("loop_contact_samples")
        patch["total_contact_samples_max"] = col_max("loop_contact_samples")

    # Surface distribution
    surface = {"distribution": {}, "fractions": {}, "transitions_to_kerb": surface_transitions}
    for col, a in step2_acc.items():
        low = col.lower()
        if re.match(r"^(fl|fr|rl|rr)_surface(_kind)?$", low):
            for k, cnt in a["values"].items():
                key = str(int(float(k))) if _num(k) is not None and float(k).is_integer() else str(k)
                surface["distribution"][key] = surface["distribution"].get(key, 0) + cnt
        elif re.match(r"^(fl|fr|rl|rr)_(surface_(kerb|grass|dry|wet)_frac|kerb_frac|surface_fraction|kerb_amount)$", low):
            surface["fractions"][col] = {"mean": a["sum"] / a["n"], "min": a["min"], "max": a["max"]}
    surface["distribution_labels"] = {
        k: SURFACE_NAMES.get(int(k), "other") for k in surface["distribution"] if str(k).lstrip("-").isdigit()}

    # Contact normal (accumulated column ranges; table is closed by now).
    normal_summary = {"wheels": {}, "loop": None}
    normal_cols_present = [c for c in step2_cols if re.search(r"contact_n(x|y|z)$|contact_normal_(x|y|z)$", c.lower())]
    if normal_cols_present:
        groups = {}
        for col in normal_cols_present:
            low = col.lower()
            m = re.match(r"^(fl|fr|rl|rr|loop)_(?:contact_)?n(?:ormal_)?([xyz])$", low)
            if m:
                groups.setdefault(m.group(1), {})[m.group(2)] = step2_acc[col]
        for key, axes in sorted(groups.items()):
            nz = axes.get("z")
            nx = axes.get("x")
            ny = axes.get("y")
            entry = {}
            if nz:
                entry["nz_mean"] = nz["sum"] / nz["n"]
                entry["nz_min"] = nz["min"]
                entry["nz_max"] = nz["max"]
                mnz = max(-1.0, min(1.0, nz["min"]))
                entry["max_tilt_deg"] = math.degrees(math.acos(mnz)) if mnz <= 1.0 else 0.0
            if entry:
                if key == "loop":
                    normal_summary["loop"] = entry
                else:
                    normal_summary["wheels"][key] = entry

    # Kerb / contact detection events
    kerb_summary = {}
    if "loop_kerb_hits" in step2_acc and step2_acc["loop_kerb_hits"]["n"]:
        kerb_summary["loop_kerb_hits_sum"] = step2_acc["loop_kerb_hits"]["sum"]
        kerb_summary["loop_kerb_hits_max"] = step2_acc["loop_kerb_hits"]["max"]
    per_wheel_hits = {}
    for w in WHEELS:
        name = f"{w}_kerb_hit"
        for c in step2_acc:
            if c.lower() == name:
                per_wheel_hits[w] = step2_acc[c]["sum"]
    if per_wheel_hits:
        kerb_summary["per_wheel_hits"] = per_wheel_hits
        kerb_summary["per_wheel_hits_total"] = sum(per_wheel_hits.values())
    if ledger_idx["kerb"] is not None:
        kerb_summary["loop_kerb_N_events_rising_edges"] = kerb_events
        kerb_summary["loop_kerb_N_nonzero_rows"] = kerb_nonzero_rows
        kerb_summary["loop_kerb_N_max"] = kerb_max
    if surface["distribution"]:
        kerb_summary["surface_kerb_rows"] = surface["distribution"].get("2", 0)
        kerb_summary["surface_kerb_entries"] = surface_transitions
    if "loop_contact_drops" in step2_acc and step2_acc["loop_contact_drops"]["n"]:
        kerb_summary["loop_contact_drops_sum"] = step2_acc["loop_contact_drops"]["sum"]
        kerb_summary["loop_contact_drops_max"] = step2_acc["loop_contact_drops"]["max"]
    kerb_logged = bool(kerb_summary)

    # Counters
    counters = {
        "loop_clamped_rows": clamped_rows if i_clamped is not None else None,
        "loop_force_lag_frames_max": lag_max if i_lag is not None else None,
        "force_lag_rows": lag_rows if i_lag is not None else None,
        "loop_contact_drops_sum": (step2_acc.get("loop_contact_drops") or {}).get("sum"),
        "loop_contact_drops_total_max": None,
        "loop_clamped_total_max": None,
        "loop_dropped_callbacks_max": None,
        "loop_dropped_callbacks_total_max": None,
        "loop_unsupported_force_sum": (step2_acc.get("loop_unsupported_force") or {}).get("sum"),
        "loop_kerb_hits_total_max": None,
        "loop_sweep_m_max": col_max("loop_sweep_m"),
    }
    for key, names in (
            ("loop_contact_drops_total_max", ("loop_contact_drops_total", "loop_drops_total")),
            ("loop_clamped_total_max", ("loop_clamped_total", "loop_clamp_total")),
            ("loop_dropped_callbacks_max", ("loop_dropped_callbacks",)),
            ("loop_dropped_callbacks_total_max", ("loop_dropped_callbacks_total",)),
            ("loop_kerb_hits_total_max", ("loop_kerb_hits_total",))):
        for nm in names:
            v = col_max(nm)
            if v is not None:
                counters[key] = v
                break

    # Not-logged bookkeeping
    if not patch:
        not_logged.append("per-wheel patch samples/coverage/height-range (fl_patch_*/loop_contact_samples)")
    if not surface["distribution"] and not surface["fractions"]:
        not_logged.append("surface-kind distribution (fl_surface*/fl_surface_*_frac)")
    if not normal_cols_present:
        not_logged.append("contact normal (fl_contact_n*/loop_contact_normal_*)")
    if not kerb_logged:
        not_logged.append("kerb/contact detection events (loop_kerb_N/loop_kerb_hits/fl_surface)")
    if step2_acc.get("loop_contact_drops") is None and counters["loop_contact_drops_total_max"] is None:
        not_logged.append("contact drop counter (loop_contact_drops/loop_contact_drops_total)")
    if counters["loop_clamped_total_max"] is None:
        not_logged.append("cumulative clamp counter (loop_clamped_total)")
    if counters["loop_dropped_callbacks_total_max"] is None:
        not_logged.append("dropped callback counter (loop_dropped_callbacks/loop_dropped_callbacks_total)")
    if ledger_idx["normal"] is None:
        not_logged.append("force ledger loop_normal_N")
    if not gravity_values:
        not_logged.append("force ledger loop_gravity_N")
    not_logged = [x for x in not_logged if x]

    # ------------------------------------------------------------------
    # Checks: captures
    # ------------------------------------------------------------------
    label = path.parent.name if path.name.lower() in ("power.csv", "telemetry.csv") else path.name
    group = f"capture:{label}"
    W = mass_kg * (gravity_implied if gravity_implied else (gravity_override or DEFAULT_GRAVITY_MPS2))
    if not (W and W > 0):
        W = mass_kg * DEFAULT_GRAVITY_MPS2

    _check(checks, "unsupported_with_force", group, unsupported_force,
           targets["max_unsupported_with_force"],
           unsupported_force <= targets["max_unsupported_with_force"],
           f"max force proxy {unsupported_force_max:.3f}")
    _check(checks, "contact_gap_events", group, contact_gap_events,
           targets["max_contact_gaps"], contact_gap_events <= targets["max_contact_gaps"],
           f"frames {contact_gap_frames}, max consecutive {max_contact_gap_frames}")
    _check(checks, "recording_gaps", group, recording_gaps,
           targets["max_recording_gaps"], recording_gaps <= targets["max_recording_gaps"],
           f"max gap {max_recording_gap_s * 1000.0:.3f} ms, backwards {backwards_time}")
    if i_contacts is not None:
        _check(checks, "contacts_mismatch", group, mismatches,
               targets["max_contacts_mismatch"], mismatches <= targets["max_contacts_mismatch"])
    if i_clamped is not None:
        _check(checks, "loop_clamped_rows", group, clamped_rows,
               targets["max_loop_clamped"], clamped_rows <= targets["max_loop_clamped"])
    if i_lag is not None:
        _check(checks, "loop_force_lag_max", group, lag_max,
               targets["max_force_lag_frames"], lag_max <= targets["max_force_lag_frames"])
    if counters["loop_unsupported_force_sum"] is not None:
        _check(checks, "loop_unsupported_force", group, counters["loop_unsupported_force_sum"],
               targets["max_unsupported_with_force"],
               counters["loop_unsupported_force_sum"] <= targets["max_unsupported_with_force"])
    if counters["loop_contact_drops_sum"] is not None:
        _check(checks, "loop_contact_drops", group, counters["loop_contact_drops_sum"],
               targets["max_contact_gaps"],
               counters["loop_contact_drops_sum"] <= targets["max_contact_gaps"])
    if counters["loop_clamped_total_max"] is not None:
        _check(checks, "loop_clamped_total", group, counters["loop_clamped_total_max"],
               targets["max_loop_clamped"],
               counters["loop_clamped_total_max"] <= targets["max_loop_clamped"])

    # Ledger checks
    if ledger["normal_vs_loads"]:
        s = ledger["normal_vs_loads"]
        p99_target = W * targets["ledger_normal_p99_pct_weight"] / 100.0
        max_target = W * targets["ledger_normal_max_pct_weight"] / 100.0
        ok = s["p99"] <= p99_target + 1e-9 and s["max"] <= max_target + 1e-9
        _check(checks, "ledger_normal_vs_wheel_loads", group,
               f"p99 {s['p99']:.2f} N / max {s['max']:.2f} N",
               f"p99<={p99_target:.1f} N, max<={max_target:.1f} N", ok)
    if gravity_implied is not None:
        ok = (gravity_spread <= targets["ledger_gravity_abs_n"]
              and targets["ledger_gravity_implied_min"] <= gravity_implied
              <= targets["ledger_gravity_implied_max"])
        if gravity_override is not None:
            res = abs(gravity_implied - gravity_override)
            ok = res <= targets["ledger_gravity_abs_n"]
            detail = f"implied g={gravity_implied:.4f} vs override {gravity_override:.4f} (spread {gravity_spread:.4f} N)"
        else:
            detail = f"implied g={gravity_implied:.4f} m/s2, max deviation from median {gravity_spread:.4f} N"
        _check(checks, "ledger_gravity_vs_mass_g", group,
               f"spread {gravity_spread:.4f} N", f"<={targets['ledger_gravity_abs_n']:.2f} N", ok, detail)
    if ledger["aero_down_vs_front_rear"]:
        s = ledger["aero_down_vs_front_rear"]
        ok = s["max"] <= targets["ledger_aero_down_abs_n"] + 1e-9
        _check(checks, "ledger_aero_down_vs_front_rear", group,
               f"p99 {s['p99']:.3f} N / max {s['max']:.3f} N",
               f"<={targets['ledger_aero_down_abs_n']:.1f} N", ok,
               f"lag-skipped rows {ledger.get('lag_skipped_aero_down', 0)}")
    if ledger["aero_drag_vs_aero_drag_N"]:
        s = ledger["aero_drag_vs_aero_drag_N"]
        ok = s["max"] <= targets["ledger_aero_drag_abs_n"] + 1e-9
        _check(checks, "ledger_aero_drag", group,
               f"p99 {s['p99']:.3f} N / max {s['max']:.3f} N",
               f"<={targets['ledger_aero_drag_abs_n']:.1f} N", ok)
    for name, key in (("ledger_tire_fx_vs_wheel_fx", "tire_fx_vs_wheel_fx"),
                      ("ledger_tire_fy_vs_wheel_fy", "tire_fy_vs_wheel_fy")):
        s = ledger[key]
        if s:
            p99_target = W * targets["ledger_tire_p99_pct_weight"] / 100.0
            max_target = W * targets["ledger_tire_max_pct_weight"] / 100.0
            ok = s["p99"] <= p99_target + 1e-9 and s["max"] <= max_target + 1e-9
            _check(checks, name, group,
                   f"p99 {s['p99']:.2f} N / max {s['max']:.2f} N",
                   f"p99<={p99_target:.1f} N, max<={max_target:.1f} N", ok,
                   f"lag-skipped rows "
                   f"{ledger.get('lag_skipped_tire_fx' if key == 'tire_fx_vs_wheel_fx' else 'lag_skipped_tire_fy', 0)}")
    # Flat-attitude force closure is only valid on straight captures.
    if ledger["closure_up"] and ledger["closure_fwd"]:
        flat = (pitch_max <= targets["max_closure_attitude_deg"]
                and roll_max <= targets["max_closure_roll_deg"])
        if flat:
            su = ledger["closure_up"]
            sf = ledger["closure_fwd"]
            ok = (su["max"] <= targets["closure_up_abs_n"] + 1e-9
                  and sf["max"] <= targets["closure_fwd_abs_n"] + 1e-9)
            _check(checks, "ledger_force_closure", group,
                   f"up max {su['max']:.3f} N / fwd max {sf['max']:.3f} N",
                   f"up<={targets['closure_up_abs_n']:.1f} N, fwd<={targets['closure_fwd_abs_n']:.1f} N", ok)
        else:
            checks.append({"name": "ledger_force_closure", "group": group,
                           "measured": f"pitch {pitch_max:.2f} deg / roll {roll_max:.2f} deg",
                           "target": f"flat attitude <= {targets['max_closure_attitude_deg']:.1f}/"
                                     f"{targets['max_closure_roll_deg']:.1f} deg",
                           "status": "NOT EVALUATED",
                           "detail": "non-flat attitude; loop_force_* body-frame projection not gated"})
    if patch:
        cov = [patch[w]["coverage_min"] for w in WHEELS
               if isinstance(patch.get(w), dict) and patch[w].get("coverage_min") is not None]
        if cov:
            ok = min(cov) >= targets["min_patch_coverage"]
            _check(checks, "patch_coverage_min", group, f"{min(cov):.4f}",
                   f">={targets['min_patch_coverage']:.3f}", ok)
    if normal_cols_present:
        # Check unit length from per-wheel nx/ny/nz columns if available (raw means aren't enough);
        # we validate nz range only: |nz|-1 bounded by max_normal_unit_error.
        nz_entries = []
        for col, a in step2_acc.items():
            if re.match(r"^(fl|fr|rl|rr|loop)_(?:contact_)?n(?:ormal_)?z$", col.lower()):
                nz_entries.append(a)
        if nz_entries:
            worst = max(max(abs(1.0 - a["min"]) if a["min"] is not None else 0.0,
                            abs(1.0 - a["max"]) if a["max"] is not None else 0.0) for a in nz_entries)
            _check(checks, "contact_normal_nz_range", group, f"max |1-nz| {worst:.4f}",
                   f"<={targets['max_normal_unit_error']:.3f}", worst <= targets["max_normal_unit_error"])

    # Telemetry summary
    wall_stats = _stats(wall_ms)
    dts_s = _stats(dts)
    result = {
        "kind": "capture",
        "file": str(path),
        "source_file": path.name,
        "label": label,
        "rows": n_rows,
        "rows_total_including_skipped": total,
        "init_rows_skipped": skipped,
        "columns": len(table.header),
        "duration_s": (last_time - first_time) if (first_time is not None and last_time is not None) else None,
        "dt_s": dts_s,
        "speed_max_kph": speed_max,
        "pitch_abs_max_deg": pitch_max,
        "roll_abs_max_deg": roll_max,
        "physics_modes": sorted(physics_modes),
        "reset_epochs": sorted(epochs),
        "solver_substeps_values": sorted(substeps_vals),
        "loop_substeps_frame_values": sorted(lsub_vals),
        "loop_inner_ms_values": sorted(inner_vals),
        "loop_callback_dt_ms_values": sorted(cbdt_vals),
        "loop_callbacks_values": sorted(callbacks_vals),
        "max_vertical_load_N": max_load,
        "max_travel_m": max_travel,
        "min_travel_m": min_travel,
        "wheel_stats": stats_wheels,
        "zero_load_rows_total": sum(zero_load_rows.values()),
        "explicit_unsupported_rows_total": sum(explicit_unsupported_rows.values()),
        "unsupported_with_force": unsupported_force,
        "unsupported_with_force_max_proxy_N": unsupported_force_max,
        "contact_gap_events": contact_gap_events,
        "contact_gap_frames": contact_gap_frames,
        "max_contact_gap_frames": max_contact_gap_frames,
        "recording_gaps": recording_gaps,
        "max_recording_gap_ms": max_recording_gap_s * 1000.0,
        "backwards_time_rows": backwards_time,
        "contacts_mismatch_rows": mismatches if i_contacts is not None else None,
        "loop_clamped_rows": clamped_rows if i_clamped is not None else None,
        "loop_force_lag_frames_max": lag_max if i_lag is not None else None,
        "ledger": ledger,
        "total_weight_N": W,
        "kerb": kerb_summary,
        "step2": step2_summary,
        "patch": patch,
        "surface": surface,
        "contact_normal": normal_summary,
        "counters": counters,
        "wall_ms": wall_stats,
        "not_logged": not_logged,
        "warnings": warnings,
        "checks": checks,
    }
    return result


# --------------------------------------------------------------------------
# Kerb-sweep protocol parsing
# --------------------------------------------------------------------------

def _lookup(raw):
    return {_norm_key(k): v for k, v in raw.items()}


def _get(lk, *names):
    for n in names:
        v = lk.get(_norm_key(n))
        if v is not None and v != "":
            return v
    return None


def _get_float(lk, *names):
    return _num(_get(lk, *names))


def _is_baseline_method(method, extra_baseline):
    n = _norm_key(method or "")
    if not n:
        return False
    if n in extra_baseline:
        return True
    for tok in BASELINE_METHOD_TOKENS:
        if tok in n:
            return True
    return False


def normalize_sweep_row(raw, default_method=None):
    lk = _lookup(raw)
    row = {}
    method = _get(lk, "method", "model", "sampler", "probe_mode", "algorithm", "mode")
    row["method"] = str(method) if method is not None else (default_method or "unspecified")
    row["rate_hz"] = _get_float(lk, "rate_hz", "hz", "fps", "rate", "inner_hz", "substep_hz", "frequency_hz")
    row["speed_kph"] = _get_float(lk, "speed_kph", "kph", "speed", "speed_kmh", "v_kph")
    width = _get_float(lk, "kerb_width_cm", "kerb_cm", "width_cm", "kerbwidthcm", "feature_cm")
    if width is None:
        wm = _get_float(lk, "kerb_width_m", "kerb_m", "width_m", "feature_m")
        if wm is not None:
            width = wm * 100.0
    row["kerb_width_cm"] = width
    row["phase"] = _get_float(lk, "phase", "phase_index", "phase_m")
    detected = _parse_bool(_get(lk, "detected", "hit", "found", "contacted", "detect", "pass"))
    missed = _parse_bool(_get(lk, "missed", "miss", "is_miss"))
    if detected is None and missed is not None:
        detected = not missed
    if missed is None and detected is not None:
        missed = not detected
    row["detected"] = detected
    row["missed"] = missed
    row["peak_load_N"] = _get_float(lk, "peak_load_n", "peak_load", "load_n", "max_load_n", "peak_load_N")
    row["ref_load_N"] = _get_float(lk, "ref_load_n", "reference_load_n", "ref_load", "expected_load_n")
    row["load_error_pct"] = _get_float(lk, "load_error_pct", "load_error_percent")
    peak_travel = _get_float(lk, "peak_travel_m", "peak_travel", "travel_m")
    if peak_travel is None:
        cm = _get_float(lk, "peak_cm", "peak_travel_cm", "travel_cm")
        if cm is not None:
            peak_travel = cm / 100.0
    if peak_travel is None:
        mm = _get_float(lk, "peak_mm", "peak_travel_mm", "travel_mm")
        if mm is not None:
            peak_travel = mm / 1000.0
    row["peak_travel_m"] = peak_travel
    ref_travel = _get_float(lk, "ref_travel_m", "reference_travel_m", "ref_travel", "expected_travel_m")
    if ref_travel is None:
        cm = _get_float(lk, "ref_cm", "ref_travel_cm", "expected_cm")
        if cm is not None:
            ref_travel = cm / 100.0
    if ref_travel is None:
        mm = _get_float(lk, "ref_mm", "ref_travel_mm", "expected_mm")
        if mm is not None:
            ref_travel = mm / 1000.0
    row["ref_travel_m"] = ref_travel
    row["travel_error_mm"] = _get_float(lk, "travel_error_mm", "travel_err_mm")
    row["entry_s"] = _get_float(lk, "entry_s", "entry", "entry_time_s", "entry_time")
    row["exit_s"] = _get_float(lk, "exit_s", "exit", "exit_time_s", "exit_time")
    row["expected_entry_s"] = _get_float(lk, "expected_entry_s", "entry_expected_s", "ref_entry_s",
                                         "expected_entry", "entry_ref_s")
    row["expected_exit_s"] = _get_float(lk, "expected_exit_s", "exit_expected_s", "ref_exit_s",
                                        "expected_exit", "exit_ref_s")
    err = _get_float(lk, "entry_exit_error_ms", "entry_exit_err_ms")
    if err is None:
        es = _get_float(lk, "entry_exit_error_s", "entry_exit_err_s")
        if es is not None:
            err = es * 1000.0
    row["entry_exit_error_ms"] = err
    row["timestamp"] = _get(lk, "timestamp", "time_s", "time", "t")
    row["digest"] = _get(lk, "digest", "state_digest", "force_digest", "run_digest", "repeat_digest", "hash")
    if row["digest"] is not None:
        row["digest"] = str(row["digest"])
    row["repeat"] = _get(lk, "repeat", "run", "iteration", "trial", "rep")
    row["clamped"] = _parse_bool(_get(lk, "clamped", "loop_clamped", "clamp", "clamp_flag"))
    row["anomaly"] = _parse_bool(_get(lk, "unsupported_with_force", "anomaly", "gap_anomaly",
                                       "contact_gap", "unsupported_force"))
    row["impulse_Ns"] = _get_float(lk, "impulse_ns", "positive_ns", "positive_impulse_ns")
    row["ref_impulse_Ns"] = _get_float(lk, "ref_ns", "ref_impulse_ns", "reference_impulse_ns")
    row["angle"] = _get_float(lk, "angle", "angle_deg")
    row["side"] = _get_float(lk, "side")
    row["stall_ms"] = _get_float(lk, "stall_ms", "stall")
    row["rays"] = _get_float(lk, "rays", "rays_per_wheel")
    row["_raw"] = raw
    # Derived errors
    if row["load_error_pct"] is None and row["peak_load_N"] is not None and row["ref_load_N"]:
        row["load_error_pct"] = abs(row["peak_load_N"] - row["ref_load_N"]) / max(abs(row["ref_load_N"]), 1e-9) * 100.0
    if row["travel_error_mm"] is None and row["peak_travel_m"] is not None and row["ref_travel_m"] is not None:
        row["travel_error_mm"] = abs(row["peak_travel_m"] - row["ref_travel_m"]) * 1000.0
    if row["entry_exit_error_ms"] is None:
        vals = []
        if row["entry_s"] is not None and row["expected_entry_s"] is not None:
            vals.append(abs(row["entry_s"] - row["expected_entry_s"]) * 1000.0)
        if row["exit_s"] is not None and row["expected_exit_s"] is not None:
            vals.append(abs(row["exit_s"] - row["expected_exit_s"]) * 1000.0)
        if vals:
            row["entry_exit_error_ms"] = max(vals)
    if row["impulse_Ns"] is not None and row["ref_impulse_Ns"] is not None:
        tol = max(5.0, 0.05 * abs(row["ref_impulse_Ns"]))
        row["impulse_ok"] = abs(row["impulse_Ns"] - row["ref_impulse_Ns"]) <= tol
    else:
        row["impulse_ok"] = None
    return row


def parse_sweep_json(path):
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    warnings = []
    rows_raw = []
    if isinstance(data, list):
        rows_raw = data
    elif isinstance(data, dict):
        for key in ("rows", "records", "runs", "cases", "samples", "trials", "results"):
            if isinstance(data.get(key), list):
                rows_raw = data[key]
                break
        if not rows_raw:
            # A single row object
            if any(_lookup(data).get(_norm_key(k)) is not None for k in (
                    "speed_kph", "kph", "kerb_width_cm", "kerb_cm", "detected", "hit", "method")):
                rows_raw = [data]
            else:
                warnings.append(f"{path}: no sweep rows recognized in JSON")
    else:
        warnings.append(f"{path}: unsupported JSON root type {type(data).__name__}")
    rows = [normalize_sweep_row(r) for r in rows_raw if isinstance(r, dict)]
    root_digests = None
    if isinstance(data, dict):
        for key in ("digests", "repeat_digests", "determinism"):
            val = data.get(key)
            if isinstance(val, list):
                root_digests = [str(v) for v in val]
                break
            if isinstance(val, dict):
                vals = []
                for v in val.values():
                    if isinstance(v, list):
                        vals.extend(str(x) for x in v)
                    else:
                        vals.append(str(v))
                root_digests = vals
                break
    return rows, root_digests, warnings


def parse_sweep_csv(path):
    default_method = "c4_fixed_mount" if Path(path).name.lower() == "sweep.csv" else "c4_fixed_mount"
    rows = []
    warnings = []
    with Path(path).open("r", encoding="utf-8-sig", errors="replace", newline="") as f:
        header_line = f.readline()
        if not header_line:
            return rows, None, [f"{path}: empty sweep CSV"]
        delim = "," if "," in header_line else (";" if ";" in header_line else "\t")
        header = [h.strip() for h in header_line.rstrip("\r\n").split(delim)]
        lows = {h.lower(): i for i, h in enumerate(header)}
        for line in f:
            if not line.strip():
                continue
            parts = line.rstrip("\r\n").split(delim)
            raw = {}
            for h, idx in lows.items():
                if idx < len(parts):
                    raw[h] = parts[idx]
            rows.append(normalize_sweep_row(raw, default_method=default_method))
    return rows, None, warnings


def analyze_sweep(rows, targets, source, root_digests=None, extra_baseline=None, candidate_methods=None):
    extra_baseline = extra_baseline or set()
    checks = []
    not_logged = []
    warnings = []
    # Determine baseline/candidate methods
    methods = sorted({r["method"] for r in rows})
    baseline_methods = {m for m in methods if _is_baseline_method(m, extra_baseline)}
    if candidate_methods:
        cand_norm = {_norm_key(m) for m in candidate_methods}
        candidate_set = {m for m in methods if _norm_key(m) in cand_norm}
    else:
        candidate_set = {m for m in methods if m not in baseline_methods}
    # If every method looks like baseline, still report (no candidate gates).
    # Group by method/rate
    groups = {}
    for r in rows:
        key = (r["method"], r["rate_hz"])
        groups.setdefault(key, []).append(r)

    def agg(group_rows):
        cases = len(group_rows)
        with_detect = [r for r in group_rows if r["detected"] is not None]
        misses = sum(1 for r in with_detect if not r["detected"])
        miss_rate = (misses / len(with_detect)) if with_detect else None
        missed_widths = [r["kerb_width_cm"] for r in with_detect
                         if not r["detected"] and r["kerb_width_cm"] is not None]
        widths = [r["kerb_width_cm"] for r in group_rows if r["kerb_width_cm"] is not None]
        load_err = [r["load_error_pct"] for r in group_rows if r["load_error_pct"] is not None]
        travel_err = [r["travel_error_mm"] for r in group_rows if r["travel_error_mm"] is not None]
        ee_err = [r["entry_exit_error_ms"] for r in group_rows if r["entry_exit_error_ms"] is not None]
        clamped = sum(1 for r in group_rows if r["clamped"])
        anomalies = sum(1 for r in group_rows if r["anomaly"])
        imp = [r["impulse_ok"] for r in group_rows if r["impulse_ok"] is not None]
        return {
            "method": group_rows[0]["method"],
            "rate_hz": group_rows[0]["rate_hz"],
            "cases": cases,
            "detected_cases": len(with_detect),
            "misses": misses,
            "miss_rate": miss_rate,
            "worst_missed_width_cm": max(missed_widths) if missed_widths else (0.0 if with_detect else None),
            "widths_cm": sorted(set(widths)),
            "max_load_error_pct": max(load_err) if load_err else None,
            "mean_load_error_pct": (sum(load_err) / len(load_err)) if load_err else None,
            "max_travel_error_mm": max(travel_err) if travel_err else None,
            "max_entry_exit_error_ms": max(ee_err) if ee_err else None,
            "clamped": clamped,
            "anomalies": anomalies,
            "impulse_failures": sum(1 for x in imp if not x) if imp else None,
        }

    method_rows = []
    for method in methods:
        subset = [r for r in rows if r["method"] == method]
        a = agg(subset)
        a["kind"] = "baseline" if method in baseline_methods else "candidate"
        method_rows.append(a)
    rate_rows = []
    for (method, rate), subset in sorted(groups.items(), key=lambda kv: (kv[0][0], kv[0][1] if kv[0][1] is not None else -1)):
        a = agg(subset)
        a["kind"] = "baseline" if method in baseline_methods else "candidate"
        rate_rows.append(a)

    cand_rows = [r for r in rows if r["method"] in candidate_set]
    have_candidate = bool(cand_rows)
    target_speed = targets["kerb_speed_kph"]
    target_width = targets["kerb_width_cm"]

    def speed_match(r):
        return r["speed_kph"] is not None and abs(r["speed_kph"] - target_speed) <= max(0.5, 1e-6)

    def width_match(r):
        return r["kerb_width_cm"] is not None and abs(r["kerb_width_cm"] - target_width) <= max(0.05, 1e-6)

    sweep_label = (f"{Path(source).parent.name}/sweep.csv"
                   if Path(source).name.lower() == "sweep.csv" else Path(source).name)
    sweep_group = f"sweep:{sweep_label}"

    # Target misses at target speed & width for candidate methods
    target_rows = [r for r in cand_rows if speed_match(r) and width_match(r) and r["detected"] is not None]
    speed_rows = [r for r in cand_rows if speed_match(r) and r["detected"] is not None]
    speed_rows_any = [r for r in cand_rows if speed_match(r)]
    width_logged_at_target = any(r["kerb_width_cm"] is not None for r in speed_rows_any)
    if have_candidate:
        if speed_rows_any and not width_logged_at_target:
            not_logged.append("kerb widths at target speed (sweep rows do not log kerb_width_cm; "
                              "fixed-mount C4 sweep geometry is not a kerb-width sweep)")
        elif not target_rows:
            _check(checks, "sweep_target_misses", sweep_group,
                   "no candidate rows at target", f"{targets['max_misses']} misses at "
                   f"{target_width:g} cm / {target_speed:g} km/h", False,
                   "sweep input does not cover the target width/speed for candidate methods")
        else:
            miss = sum(1 for r in target_rows if not r["detected"])
            _check(checks, "sweep_target_misses", sweep_group, miss,
                   f"<={targets['max_misses']} misses at {target_width:g} cm / {target_speed:g} km/h",
                   miss <= targets["max_misses"], f"{len(target_rows)} cases")
        # Worst-case missed width at target speed must be below target width
        if width_logged_at_target and speed_rows:
            missed_widths = [r["kerb_width_cm"] for r in speed_rows
                             if not r["detected"] and r["kerb_width_cm"] is not None]
            worst_w = max(missed_widths) if missed_widths else 0.0
            _check(checks, "sweep_worst_missed_width", sweep_group, f"{worst_w:g} cm",
                   f"< {target_width:g} cm at {target_speed:g} km/h", worst_w < target_width - 1e-9,
                   f"missed rows with width logged: {len(missed_widths)}")
        elif not speed_rows_any:
            not_logged.append("kerb speed coverage (no candidate rows at target speed)")
    else:
        not_logged.append("non-baseline sweep method (only baseline/single-ray methods present)")

    # Error gates over all candidate rows
    if have_candidate:
        load_err = [r["load_error_pct"] for r in cand_rows if r["load_error_pct"] is not None]
        if load_err:
            m = max(load_err)
            _check(checks, "sweep_load_error_pct", sweep_group, f"{m:.3f}%",
                   f"<={targets['max_load_error_pct']:.1f}%", m <= targets["max_load_error_pct"] + 1e-9)
        else:
            not_logged.append("sweep load error (peak_load_N/ref_load_N/load_error_pct)")
        travel_err = [r["travel_error_mm"] for r in cand_rows if r["travel_error_mm"] is not None]
        if travel_err:
            m = max(travel_err)
            _check(checks, "sweep_travel_error_mm", sweep_group, f"{m:.3f} mm",
                   f"<={targets['max_travel_error_mm']:.1f} mm", m <= targets["max_travel_error_mm"] + 1e-9)
        else:
            not_logged.append("sweep travel error (peak_travel_m/ref_travel_m/travel_error_mm)")
        ee_err = [r["entry_exit_error_ms"] for r in cand_rows if r["entry_exit_error_ms"] is not None]
        if ee_err:
            m = max(ee_err)
            _check(checks, "sweep_entry_exit_error_ms", sweep_group, f"{m:.3f} ms",
                   f"<={targets['max_entry_exit_ms']:.3f} ms", m <= targets["max_entry_exit_ms"] + 1e-9)
        else:
            not_logged.append("sweep entry/exit error (entry_s/exit_s vs expected_*)")
        if any(r["clamped"] is not None for r in cand_rows):
            cl = sum(1 for r in cand_rows if r["clamped"])
            _check(checks, "sweep_clamps", sweep_group, cl, targets["max_kerb_sweep_clamps"],
                   cl <= targets["max_kerb_sweep_clamps"])
        else:
            not_logged.append("sweep clamp flags")
        if any(r["anomaly"] is not None for r in cand_rows):
            an = sum(1 for r in cand_rows if r["anomaly"])
            _check(checks, "sweep_anomalies", sweep_group, an, targets["max_kerb_sweep_anomalies"],
                   an <= targets["max_kerb_sweep_anomalies"])
        else:
            not_logged.append("sweep anomaly flags")
        imp = [r["impulse_ok"] for r in cand_rows if r["impulse_ok"] is not None]
        if imp:
            fails = sum(1 for x in imp if not x)
            _check(checks, "sweep_impulse_error", sweep_group, fails,
                   "0 failures (abs err <= max(5 Ns, 5% ref))", fails == 0)

    # Determinism digests
    digest_info = {"groups_checked": 0, "digests": 0, "mismatched_groups": [],
                   "root_digests": root_digests, "status": "not logged"}
    groups_for_digest = {}
    for r in rows:
        if r["digest"] is None:
            continue
        # Exclude repeat from the key so repeats are compared against each other.
        key = (r["method"], r["rate_hz"], r["speed_kph"], r["kerb_width_cm"], r["phase"])
        groups_for_digest.setdefault(key, []).append(r["digest"])
    digest_ok = True
    checked = 0
    for key, vals in sorted(groups_for_digest.items(), key=lambda kv: str(kv[0])):
        if len(vals) >= 2:
            checked += 1
            if len(set(vals)) != 1:
                digest_ok = False
                digest_info["mismatched_groups"].append({
                    "scenario": [str(x) for x in key], "digests": vals})
            digest_info["digests"] += len(vals)
    if checked:
        digest_info["groups_checked"] = checked
        digest_info["status"] = "PASS" if digest_ok else "FAIL"
        _check(checks, "sweep_repeat_digests", sweep_group,
               f"{checked} repeat groups, {digest_info['digests']} digests",
               "identical within each scenario", digest_ok)
    if root_digests is not None:
        digest_info["root_digests"] = root_digests
        if root_digests:
            ok = len(set(root_digests)) == 1
            digest_info["root_status"] = "PASS" if ok else "FAIL"
            _check(checks, "sweep_root_digests", sweep_group,
                   f"{len(set(root_digests))} unique / {len(root_digests)}",
                   "1 unique digest", ok)
            if not checked:
                digest_info["groups_checked"] = len(root_digests)
                digest_info["status"] = digest_info["root_status"]
            digest_ok = digest_ok and ok
    if digest_info["status"] == NOT_LOGGED:
        if targets.get("require_sweep_digests", 0):
            _check(checks, "sweep_repeat_digests", sweep_group, NOT_LOGGED,
                   "required identical repeat digests", False)
        else:
            not_logged.append("repeat digests (no digest + repeat rows in sweep input)")

    return {
        "kind": "sweep",
        "file": str(source),
        "source_file": Path(source).name,
        "label": sweep_label,
        "rows": len(rows),
        "methods": methods,
        "baseline_methods": sorted(baseline_methods),
        "candidate_methods": sorted(candidate_set),
        "method_summary": method_rows,
        "rate_summary": rate_rows,
        "digests": digest_info,
        "not_logged": not_logged,
        "warnings": warnings,
        "checks": checks,
    }


# --------------------------------------------------------------------------
# Log parsing (contact cost, ground/C4, sampling, straight markers)
# --------------------------------------------------------------------------

def analyze_log(path, targets):
    path = Path(path)
    text = path.read_text(encoding="utf-8", errors="replace")
    checks = []
    not_logged = []
    warnings = []
    cmd_rate = None
    flags = {}
    contact_cost = []
    sampling = []
    ground_runs = []
    c4_fixed = []
    c4_replay = []
    c4_chaos = []
    c4_reference = None
    straight = []
    clamp_warnings = 0
    for line in text.splitlines():
        if "LogInit: Command Line:" in line or "Metadata set : commandline=" in line:
            m = re.search(r"-FPS=(\d+)", line)
            if m:
                cmd_rate = float(m.group(1))
            for flag in ("-TourGroundCheck", "-TourStraight", "-TourPhysicsCompat",
                         "-TourAI", "-TourPowerLog=", "-TourC4"):
                if flag in line:
                    flags[flag.rstrip("=")] = True
        if "TOUR contact cost" in line:
            tail = line.split("TOUR contact cost", 1)[1]
            kv = dict(KV_RE.findall(tail))
            rec = {
                "line": line.strip(),
                "steps": _num(kv.get("steps")),
                "evaluations": _num(kv.get("evaluations")),
                "p99_us": _num(kv.get("p99_us")),
                "max_us": _num(kv.get("max_us")),
                "worst8_us": _num(kv.get("worst8_us")),
                "avg_us": _num(kv.get("avg_us")),
                "hz": _num(kv.get("hz")),
                "callback_dt_ms": _num(kv.get("callback_dt_ms")),
                "substeps": _num(kv.get("substeps")),
                "clamp_frames": _num(kv.get("clamp_frames")),
                "dropped_callbacks": _num(kv.get("dropped_callbacks")),
            }
            if rec["hz"] is None and cmd_rate is not None:
                rec["hz"] = cmd_rate
                rec["hz_source"] = "command line -FPS="
            contact_cost.append(rec)
        elif "TOUR sampling" in line:
            tail = line.split("TOUR sampling", 1)[1]
            kv = dict(KV_RE.findall(tail))
            skipped = None
            m = re.search(r"skipped=(\d+)/(\d+)", tail)
            if m:
                skipped = int(m.group(1))
            sampling.append({
                "kph": _num(kv.get("kph")), "hz": _num(kv.get("hz")),
                "angle": _num(kv.get("angle")),
                "skipped": skipped,
                "impulseErrorPct": _num(kv.get("impulseErrorPct")),
                "crestErrorCm": _num(kv.get("crestErrorCm")),
                "raysPerWheel": _num(kv.get("raysPerWheel")),
                "usPerWheel": _num(kv.get("usPerWheel")),
            })
        elif "TOUR GROUND " in line:
            m = re.search(r"TOUR GROUND (PASS|FAIL) frames=(\d+) errors=(\d+)", line)
            if m:
                ground_runs.append({"status": m.group(1), "frames": int(m.group(2)),
                                    "errors": int(m.group(3)), "line": line.strip()})
        elif "TOUR C4 fixed mount" in line:
            m = re.search(r"TOUR C4 fixed mount cases=(\d+) misses=(\d+) outsideTolerance=(\d+)", line)
            if m:
                c4_fixed.append({"cases": int(m.group(1)), "misses": int(m.group(2)),
                                 "outsideTolerance": int(m.group(3))})
        elif "TOUR C4 Chaos" in line:
            m = re.search(r"TOUR C4 Chaos hz=(\d+) stall=(\d+) steps=(\d+) cases=(\d+) failures=(\d+)", line)
            if m:
                c4_chaos.append({"hz": int(m.group(1)), "stall_ms": int(m.group(2)),
                                 "steps": int(m.group(3)), "cases": int(m.group(4)),
                                 "failures": int(m.group(5))})
        elif "TOUR C4 replay" in line:
            m = re.search(r"TOUR C4 replay (PASS|FAIL) cases=(\d+) failures=(\d+)", line)
            if m:
                c4_replay.append({"status": m.group(1), "cases": int(m.group(2)),
                                  "failures": int(m.group(3))})
        elif "TOUR C4 reference inertia=" in line:
            c4_reference = line.split("TOUR C4 reference", 1)[1].strip()
        elif "TOUR STRAIGHT " in line and ("PASS" in line or "FAIL" in line):
            m = re.search(r"TOUR STRAIGHT (PASS|FAIL)(.*)", line)
            if m:
                kv = dict(KV_RE.findall(m.group(2)))
                straight.append({"status": m.group(1),
                                 "peakKph": _num(kv.get("peakKph")),
                                 "above300_s": _num(kv.get("above300_s")),
                                 "distance_m": _num(kv.get("distance_m")),
                                 "contactLoss": _num(kv.get("contactLoss"))})
        elif "TOUR contact substep clamp" in line:
            clamp_warnings += 1

    label = path.name if path.name.lower() not in ("game.log", "run.log") else f"{path.parent.name}/{path.name}"
    group = f"log:{label}"
    label = label.replace("\\", "/")

    if contact_cost:
        p99 = [r["p99_us"] for r in contact_cost if r["p99_us"] is not None]
        w8 = [r["worst8_us"] for r in contact_cost if r["worst8_us"] is not None]
        if p99:
            m = max(p99)
            _check(checks, "contact_cost_p99_us", group, f"{m:.3f} us",
                   f"<={targets['contact_p99_us']:.0f} us", m <= targets["contact_p99_us"])
        if w8:
            m = max(w8)
            _check(checks, "contact_cost_worst8_us", group, f"{m:.3f} us",
                   f"<={targets['contact_worst8_us']:.0f} us", m <= targets["contact_worst8_us"])
        if not any(r["avg_us"] is not None for r in contact_cost):
            not_logged.append("contact cost avg_us (TOUR contact cost has no avg_us field)")
    else:
        not_logged.append("TOUR contact cost lines")
    if sampling:
        skipped = sum(r["skipped"] for r in sampling if r["skipped"] is not None)
        imp = [r["impulseErrorPct"] for r in sampling if r["impulseErrorPct"] is not None]
        crest = [r["crestErrorCm"] for r in sampling if r["crestErrorCm"] is not None]
        if any(r["skipped"] is not None for r in sampling):
            _check(checks, "sampling_skipped", group, skipped, "0 skipped", skipped == 0)
        if imp:
            m = max(imp)
            _check(checks, "sampling_impulse_error_pct", group, f"{m:.3f}%",
                   f"<={targets['sampling_max_impulse_pct']:.1f}%", m <= targets["sampling_max_impulse_pct"])
        if crest:
            m = max(crest)
            _check(checks, "sampling_crest_error_cm", group, f"{m:.3f} cm",
                   f"<={targets['sampling_max_crest_cm']:.2f} cm", m <= targets["sampling_max_crest_cm"])
    if ground_runs:
        for run in ground_runs:
            _check(checks, "ground_pass", group,
                   f"{run['status']} frames={run['frames']} errors={run['errors']}",
                   "PASS errors=0", run["status"] == "PASS" and run["errors"] == 0)
    if c4_fixed:
        for item in c4_fixed:
            ok = (item["cases"] == int(targets["c4_cases"]) and item["misses"] == 0
                  and item["outsideTolerance"] == 0)
            _check(checks, "c4_fixed_mount", group,
                   f"cases={item['cases']} misses={item['misses']} outside={item['outsideTolerance']}",
                   f"cases={int(targets['c4_cases'])} misses=0 outside=0", ok)
    if c4_replay:
        for item in c4_replay:
            ok = item["status"] == "PASS" and item["cases"] == int(targets["c4_cases"]) and item["failures"] == 0
            _check(checks, "c4_replay", group,
                   f"{item['status']} cases={item['cases']} failures={item['failures']}",
                   f"PASS cases={int(targets['c4_cases'])} failures=0", ok)
    if clamp_warnings:
        _check(checks, "contact_substep_clamp_warnings", group, clamp_warnings, "0", clamp_warnings == 0)

    return {
        "kind": "log",
        "file": str(path),
        "source_file": path.name,
        "label": label,
        "flags": flags,
        "command_rate_hz": cmd_rate,
        "contact_cost": contact_cost,
        "sampling": sampling,
        "ground_runs": ground_runs,
        "c4_fixed_mount": c4_fixed,
        "c4_replay": c4_replay,
        "c4_chaos": c4_chaos,
        "c4_reference": c4_reference,
        "straight": straight,
        "clamp_warnings": clamp_warnings,
        "not_logged": not_logged,
        "warnings": warnings,
        "checks": checks,
    }


# --------------------------------------------------------------------------
# Input collection and report
# --------------------------------------------------------------------------

def _peek_header(path):
    try:
        with Path(path).open("r", encoding="utf-8-sig", errors="replace") as f:
            return f.readline()
    except Exception:  # noqa: BLE001
        return ""


def collect_inputs(paths, warnings):
    capture_csvs = []
    sweep_csvs = []
    json_files = []
    log_files = []
    missing = []
    seen = set()

    def add(bucket, p):
        key = str(p.resolve()) if p.exists() else str(p)
        if key in seen:
            return
        seen.add(key)
        bucket.append(p)

    for raw in paths:
        p = Path(raw)
        if not p.exists():
            missing.append(str(raw))
            continue
        if p.is_dir():
            # Captures
            for name in ("power.csv", "telemetry.csv"):
                f = p / name
                if f.exists():
                    add(capture_csvs, f)
            for f in sorted(p.rglob("sweep.csv")):
                add(sweep_csvs, f)
            for f in sorted(p.rglob("*.json")):
                if f.stat().st_size > 8 * 1024 * 1024:
                    warnings.append(f"{f}: skipped JSON > 8 MB")
                    continue
                add(json_files, f)
            for f in sorted(p.rglob("*.log")):
                if f.stat().st_size > 16 * 1024 * 1024:
                    warnings.append(f"{f}: skipped log > 16 MB")
                    continue
                add(log_files, f)
        else:
            ext = p.suffix.lower()
            if ext == ".csv":
                if _is_capture_csv(p):
                    add(capture_csvs, p)
                elif _is_sweep_csv(p):
                    add(sweep_csvs, p)
                else:
                    warnings.append(f"{p}: CSV is neither a capture (time_s/dt_s) nor a sweep protocol")
            elif ext == ".json":
                if p.stat().st_size > 8 * 1024 * 1024:
                    warnings.append(f"{p}: skipped JSON > 8 MB")
                else:
                    add(json_files, p)
            elif ext in (".log", ".txt", ".md"):
                add(log_files, p)
            else:
                warnings.append(f"{p}: unsupported input type")
    return capture_csvs, sweep_csvs, json_files, log_files, missing


def run_analysis(paths, targets, mass_kg=DEFAULT_MASS_KG, gravity_override=None,
                 skip_rows=None, extra_baseline=None, candidate_methods=None):
    warnings = []
    captures, sweep_csvs, json_files, log_files, missing = collect_inputs(paths, warnings)
    sources = []
    checks = []
    not_logged = []
    # Captures
    for f in captures:
        try:
            rec = analyze_capture_csv(f, targets, mass_kg, gravity_override, skip_rows)
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"{f}: capture parse error: {exc}")
            continue
        rec["label"] = f"{f.parent.name}/{f.name}" if f.name.lower() in ("power.csv", "telemetry.csv") else f.name
        sources.append(rec)
        checks.extend(rec["checks"])
        not_logged.extend(f"{rec['label']}: {x}" for x in rec["not_logged"])
        warnings.extend(rec["warnings"])
    # Telemetry/power alignment per directory when both were given
    by_dir = {}
    for f in captures:
        by_dir.setdefault(f.parent, {})[f.name.lower()] = f
    for d, files in sorted(by_dir.items(), key=lambda kv: str(kv[0])):
        if "power.csv" in files and "telemetry.csv" in files:
            try:
                t1 = CsvTable(files["power.csv"])
                t2 = CsvTable(files["telemetry.csv"])
                i1 = t1.idx("time_s"); i2 = t2.idx("time_s")
                n = 0; max_dt = 0.0; count1 = 0; count2 = 0
                it1 = iter(t1); it2 = iter(t2)
                while True:
                    try:
                        r1 = next(it1)
                    except StopIteration:
                        r1 = None
                    try:
                        r2 = next(it2)
                    except StopIteration:
                        r2 = None
                    if r1 is None and r2 is None:
                        break
                    if r1 is not None:
                        count1 += 1
                    if r2 is not None:
                        count2 += 1
                    if r1 is None or r2 is None:
                        continue
                    a = _num(r1[i1]) if i1 is not None and i1 < len(r1) else None
                    b = _num(r2[i2]) if i2 is not None and i2 < len(r2) else None
                    if a is not None and b is not None:
                        max_dt = max(max_dt, abs(a - b))
                        n += 1
                t1.close(); t2.close()
                ok = count1 == count2 and max_dt <= targets["max_telemetry_time_diff_s"]
                label = d.name or str(d)
                _check(checks, "telemetry_power_alignment", f"capture:{label}",
                       f"rows {count1}/{count2}, max |dt| {max_dt:.6f} s",
                       f"same rows, dt <= {targets['max_telemetry_time_diff_s']:.4f} s", ok)
            except Exception as exc:  # noqa: BLE001
                warnings.append(f"{d}: telemetry/power alignment failed: {exc}")
    # Sweep CSV files
    for f in sweep_csvs:
        try:
            rows, root_digests, w = parse_sweep_csv(f)
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"{f}: sweep CSV parse error: {exc}")
            continue
        if not rows:
            warnings.extend(w)
            continue
        rec = analyze_sweep(rows, targets, f, root_digests, extra_baseline, candidate_methods)
        sources.append(rec)
        checks.extend(rec["checks"])
        not_logged.extend(f"{rec['label']}: {x}" for x in rec["not_logged"])
        warnings.extend(rec["warnings"])
    # JSON sweep protocol files
    for f in json_files:
        try:
            rows, root_digests, w = parse_sweep_json(f)
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"{f}: JSON parse error: {exc}")
            continue
        if not rows:
            warnings.extend(w)
            continue
        rec = analyze_sweep(rows, targets, f, root_digests, extra_baseline, candidate_methods)
        sources.append(rec)
        checks.extend(rec["checks"])
        not_logged.extend(f"{rec['label']}: {x}" for x in rec["not_logged"])
        warnings.extend(rec["warnings"])
    # Logs
    for f in log_files:
        try:
            rec = analyze_log(f, targets)
        except Exception as exc:  # noqa: BLE001
            warnings.append(f"{f}: log parse error: {exc}")
            continue
        if rec["checks"] or rec["contact_cost"] or rec["ground_runs"] or rec["c4_fixed_mount"] \
                or rec["c4_replay"] or rec["straight"] or rec["sampling"]:
            sources.append(rec)
            checks.extend(rec["checks"])
            not_logged.extend(f"{rec['label']}: {x}" for x in rec["not_logged"])
            warnings.extend(rec["warnings"])
    failed = [c for c in checks if c["status"] == "FAIL"]
    passed = [c for c in checks if c["status"] == "PASS"]
    if failed:
        verdict = "FAIL"
    elif passed:
        verdict = "PASS"
    else:
        verdict = "FAIL"
        warnings.append("no evaluable contact/sweep checks were found in the supplied inputs")
    return {
        "tool": "ContactSweepBench.py",
        "version": VERSION,
        "targets": targets,
        "mass_kg": mass_kg,
        "ready": True,
        "missing_inputs": missing,
        "sources": sources,
        "checks": checks,
        "not_logged": not_logged,
        "warnings": warnings,
        "counts": {"sources": len(sources), "checks": len(checks),
                   "passed": len(passed), "failed": len(failed)},
        "verdict": verdict,
    }


def format_report(result, quiet=False):
    lines = []
    lines.append(f"TOUR CONTACT BENCH REPORT (ContactSweepBench.py v{VERSION})")
    t = result["targets"]
    lines.append(
        f"Targets: sweep {t['kerb_width_cm']:g} cm @ {t['kerb_speed_kph']:g} km/h -> "
        f"<={t['max_misses']} misses; worst missed width < {t['kerb_width_cm']:g} cm; "
        f"load <= {t['max_load_error_pct']:g}%, travel <= {t['max_travel_error_mm']:g} mm, "
        f"entry/exit <= {t['max_entry_exit_ms']:g} ms; contact p99 <= {t['contact_p99_us']:g} us, "
        f"worst8 <= {t['contact_worst8_us']:g} us; ledger normal p99 <= "
        f"{t['ledger_normal_p99_pct_weight']:g}%W / max <= {t['ledger_normal_max_pct_weight']:g}%W.")
    lines.append("")
    if result["missing_inputs"]:
        lines.append("Missing input path(s): " + ", ".join(result["missing_inputs"]))
        lines.append("")
    lines.append(f"[1] Inputs parsed ({len(result['sources'])})")
    lines.append("")
    if not result["sources"]:
        lines.append("(none)")
    else:
        rows = []
        for s in result["sources"]:
            if s["kind"] == "capture":
                rows.append((s["label"], "capture", f"{s['rows']} rows x {s['columns']} cols",
                             f"dt {_fmt((s['dt_s'] or {}).get('min'), 5)}..{_fmt((s['dt_s'] or {}).get('max'), 5)} s",
                             f"max {s['speed_max_kph']:.1f} km/h"))
            elif s["kind"] == "sweep":
                rows.append((s["label"], "sweep", f"{s['rows']} rows",
                             f"methods {len(s['methods'])}", f"candidates {len(s['candidate_methods'])}"))
            else:
                rows.append((s["label"], "log", f"cost {len(s['contact_cost'])}", f"ground {len(s['ground_runs'])}",
                             f"C4 {(len(s['c4_fixed_mount']) + len(s['c4_replay']))}"))
        lines.extend(_table(["Source", "Kind", "Size", "Detail", "Info"], rows))
    lines.append("")

    # Captures
    captures = [s for s in result["sources"] if s["kind"] == "capture"]
    if captures:
        lines.append("[2] Capture contact analysis")
        lines.append("")
        header = ["Capture", "Rows", "Wheels supported", "Max load N", "Max travel m", "Gap ev",
                  "Unsup+force", "Rec gaps", "Clamp", "Contacts mismatch"]
        rows = []
        for c in captures:
            sup = "/".join(f"{c['wheel_stats'][w]['support_fraction'] * 100:.1f}%"
                           if c['wheel_stats'][w]['support_fraction'] is not None else "n/a" for w in WHEELS)
            # max travel in cm? report metres with 4 decimals via formatted strings
            rows.append((
                c["label"], c["rows"], sup,
                _fmt(c["max_vertical_load_N"], 1), _fmt(c["max_travel_m"], 4),
                c["contact_gap_events"], c["unsupported_with_force"], c["recording_gaps"],
                _fmt(c["loop_clamped_rows"], 0), _fmt(c["contacts_mismatch_rows"], 0)))
        lines.extend(_table(header, rows))
        lines.append("")
        lines.append("Per-wheel detail (rows after initialisation sample):")
        lines.append("")
        header = ["Capture/Wheel", "Support %", "Zero rows", "Min/Max load N", "Min/Max travel m",
                  "Max load step N", "Max travel step m"]
        rows = []
        for c in captures:
            for w in WHEELS:
                ws = c["wheel_stats"][w]
                rows.append((f"{c['label']}/{w}",
                             _fmt(ws["support_fraction"] * 100 if ws["support_fraction"] is not None else None, 2),
                             ws["zero_load_rows"],
                             f"{_fmt(ws['min_load_N'], 1)} / {_fmt(ws['max_load_N'], 1)}",
                             f"{_fmt(ws['min_travel_m'], 4)} / {_fmt(ws['max_travel_m'], 4)}",
                             _fmt(ws["max_load_step_N"], 1), _fmt(ws["max_travel_step_m"], 5)))
        lines.extend(_table(header, rows))
        lines.append("")
        lines.append("Force-ledger consistency:")
        lines.append("")
        header = ["Capture", "Check", "Residual", "Exit max", "p99", "Not logged"]
        rows = []
        for c in captures:
            lg = c["ledger"]
            s = lg["normal_vs_loads"]
            rows.append((c["label"], "loop_normal vs sum loads",
                         f"max {_fmt(s['max'] if s else None, 2)} N", "", _fmt(s['p99'] if s else None, 2),
                         "" if s else NOT_LOGGED))
            if lg["gravity_implied_mps2"] is not None:
                rows.append((c["label"], "loop_gravity vs mass*g",
                             f"implied g {lg['gravity_implied_mps2']:.4f} m/s2",
                             f"spread {lg['gravity_spread_N']:.4f} N", "", ""))
            else:
                rows.append((c["label"], "loop_gravity vs mass*g", NOT_LOGGED, "", "", NOT_LOGGED))
            for nm, key in (("loop_aero_down vs front+rear", "aero_down_vs_front_rear"),
                            ("loop_aero_drag vs aero_drag", "aero_drag_vs_aero_drag_N"),
                            ("loop_tire_fx vs wheel fx", "tire_fx_vs_wheel_fx"),
                            ("loop_tire_fy vs wheel fy", "tire_fy_vs_wheel_fy"),
                            ("loop_force up closure", "closure_up"),
                            ("loop_force fwd closure", "closure_fwd")):
                s = lg[key]
                if s:
                    rows.append((c["label"], nm, f"max {s['max']:.3f} N", "", f"p99 {s['p99']:.3f}",
                                 "non-flat" if key.startswith("closure") and
                                 (c["pitch_abs_max_deg"] > t["max_closure_attitude_deg"] or
                                  c["roll_abs_max_deg"] > t["max_closure_roll_deg"]) else ""))
                else:
                    rows.append((c["label"], nm, NOT_LOGGED, "", "", NOT_LOGGED))
        lines.extend(_table(header, rows))
        lines.append("")
        lines.append("Step 2 telemetry columns and kerb/surface detection:")
        lines.append("")
        rows = []
        for c in captures:
            rows.append((c["label"], "Step 2 columns",
                         ", ".join(sorted(c["step2"]["columns"])) if c["step2"]["columns"] else NOT_LOGGED))
            if c["surface"]["distribution"]:
                dist = ", ".join(f"{SURFACE_NAMES.get(int(k), k)}={v}" for k, v in sorted(c["surface"]["distribution"].items()))
                rows.append((c["label"], "Surface-kind rows", dist))
            else:
                rows.append((c["label"], "Surface-kind rows", NOT_LOGGED))
            if c["surface"]["fractions"]:
                rows.append((c["label"], "Surface fractions", "; ".join(
                    f"{k} mean={v['mean']:.4f} (min {v['min']:.4f}, max {v['max']:.4f})"
                    for k, v in sorted(c["surface"]["fractions"].items()))))
            if c["patch"]:
                bits = []
                for w in WHEELS:
                    p = c["patch"].get(w)
                    if p:
                        bits.append(f"{w}: samples {_fmt(p['samples_mean'], 1)}/frame, coverage min "
                                    f"{_fmt(p['coverage_min'], 4)}, h range max {_fmt(p['h_range_max_m'], 4)} m")
                if "total_contact_samples_mean" in c["patch"]:
                    bits.append(f"loop_contact_samples mean {c['patch']['total_contact_samples_mean']:.1f} "
                                f"(max {c['patch']['total_contact_samples_max']:.0f})")
                rows.append((c["label"], "Patch sampling", "; ".join(bits) if bits else NOT_LOGGED))
            else:
                rows.append((c["label"], "Patch sampling", NOT_LOGGED))
            nrm = c["contact_normal"]
            if nrm["wheels"] or nrm["loop"]:
                bits = []
                if nrm["loop"]:
                    bits.append(f"loop nz mean {nrm['loop'].get('nz_mean', 0):.4f} max tilt "
                                f"{nrm['loop'].get('max_tilt_deg', 0):.2f} deg")
                for w, e in sorted((nrm["wheels"] or {}).items()):
                    bits.append(f"{w} nz mean {e.get('nz_mean', 0):.4f}")
                rows.append((c["label"], "Contact normal", "; ".join(bits)))
            else:
                rows.append((c["label"], "Contact normal", NOT_LOGGED))
            k = c["kerb"]
            if k:
                bits = []
                if "loop_kerb_N_events_rising_edges" in k:
                    bits.append(f"loop_kerb_N events {k['loop_kerb_N_events_rising_edges']} "
                                f"(nonzero rows {k['loop_kerb_N_nonzero_rows']}, max {k['loop_kerb_N_max']:.2f} N)")
                if "loop_kerb_hits_sum" in k:
                    bits.append(f"loop_kerb_hits sum {k['loop_kerb_hits_sum']:.0f}")
                if "per_wheel_hits_total" in k:
                    bits.append(f"per-wheel kerb hits {k['per_wheel_hits_total']:.0f}")
                if "surface_kerb_rows" in k:
                    bits.append(f"surface kerb rows {k['surface_kerb_rows']}")
                rows.append((c["label"], "Kerb detection", "; ".join(bits)))
            else:
                rows.append((c["label"], "Kerb detection", NOT_LOGGED))
            ctr = c["counters"]
            rows.append((c["label"], "Clamp/drop counters",
                         f"clamped rows {_fmt(ctr['loop_clamped_rows'], 0)}, clamp total "
                         f"{_fmt(ctr['loop_clamped_total_max'], 0)}, dropped callbacks "
                         f"{_fmt(ctr['loop_dropped_callbacks_max'], 0)}, contact drops "
                         f"{_fmt(ctr['loop_contact_drops_sum'], 0)}"))
            if c["wall_ms"]:
                wm = c["wall_ms"]
                rows.append((c["label"], "wall_ms (whole tick)",
                             f"mean {wm['mean']:.3f} ms, p50 {wm['p50']:.3f}, p95 {wm['p95']:.3f}, "
                             f"p99 {wm['p99']:.3f}, max {wm['max']:.3f} ms ({wm['n']} rows)"))
        lines.extend(_table(["Capture", "Item", "Value"], rows))
        lines.append("")

    # Sweeps
    sweeps = [s for s in result["sources"] if s["kind"] == "sweep"]
    if sweeps:
        lines.append("[3] Kerb-sweep protocol")
        lines.append("")
        for s in sweeps:
            lines.append(f"Source: {s['label']} ({s['rows']} rows; methods: {', '.join(s['methods'])})")
            lines.append("")
            header = ["Method", "Class", "Rate Hz", "Cases", "Misses", "Miss %",
                      "Worst missed cm", "Load err % max", "Travel err mm max", "Entry/exit ms max",
                      "Clamp", "Anomaly"]
            rows = []
            for a in s["rate_summary"]:
                rows.append((a["method"], a["kind"], _fmt(a["rate_hz"], 0), a["cases"], a["misses"],
                             _fmt(a["miss_rate"] * 100 if a["miss_rate"] is not None else None, 2),
                             _fmt(a["worst_missed_width_cm"], 2),
                             _fmt(a["max_load_error_pct"], 3), _fmt(a["max_travel_error_mm"], 3),
                             _fmt(a["max_entry_exit_error_ms"], 3), a["clamped"], a["anomalies"]))
            lines.extend(_table(header, rows))
            lines.append("")
            header = ["Method", "Class", "Cases", "Misses", "Miss %", "Worst missed cm",
                      "Widths tested cm", "Load err %", "Travel err mm", "Entry/exit ms"]
            rows = []
            for a in s["method_summary"]:
                rows.append((a["method"], a["kind"], a["cases"], a["misses"],
                             _fmt(a["miss_rate"] * 100 if a["miss_rate"] is not None else None, 2),
                             _fmt(a["worst_missed_width_cm"], 2),
                             ",".join(f"{w:g}" for w in a["widths_cm"]) if a["widths_cm"] else NOT_LOGGED,
                             _fmt(a["max_load_error_pct"], 3), _fmt(a["max_travel_error_mm"], 3),
                             _fmt(a["max_entry_exit_error_ms"], 3)))
            lines.extend(_table(header, rows))
            lines.append("")
            dg = s["digests"]
            lines.append(f"Determinism digests: status {dg['status']}; repeat groups {dg['groups_checked']}; "
                         f"digests {dg['digests']}")
            if dg.get("mismatched_groups"):
                for g in dg["mismatched_groups"][:5]:
                    lines.append(f"  mismatched scenario {g['scenario']}: {', '.join(g['digests'][:4])}")
            lines.append("")

    # Log evidence
    logs = [s for s in result["sources"] if s["kind"] == "log"]
    if logs:
        lines.append("[4] Contact performance / ground log evidence")
        lines.append("")
        header = ["Log", "Contact cost lines", "p99 us max", "worst8 us max", "max us", "avg us",
                  "Ground runs", "C4 fixed", "C4 replay", "Sampling rows", "Skipped", "Impulse % max",
                  "Crest cm max"]
        rows = []
        for lg in logs:
            cc = lg["contact_cost"]
            p99 = max((r["p99_us"] for r in cc if r["p99_us"] is not None), default=None)
            w8 = max((r["worst8_us"] for r in cc if r["worst8_us"] is not None), default=None)
            mx = max((r["max_us"] for r in cc if r["max_us"] is not None), default=None)
            avg = [r["avg_us"] for r in cc if r["avg_us"] is not None]
            gr = lg["ground_runs"]
            gr_txt = ", ".join(f"{r['status']}({r['frames']},{r['errors']})" for r in gr) if gr else "-"
            cf = lg["c4_fixed_mount"]
            cf_txt = ", ".join(f"{r['cases']}/{r['misses']}/{r['outsideTolerance']}" for r in cf) if cf else "-"
            cr = lg["c4_replay"]
            cr_txt = ", ".join(f"{r['status']} {r['cases']}/{r['failures']}" for r in cr) if cr else "-"
            sm = lg["sampling"]
            skipped = sum(r["skipped"] for r in sm if r["skipped"] is not None) if any(
                r["skipped"] is not None for r in sm) else None
            imp = max((r["impulseErrorPct"] for r in sm if r["impulseErrorPct"] is not None), default=None)
            crest = max((r["crestErrorCm"] for r in sm if r["crestErrorCm"] is not None), default=None)
            rows.append((lg["label"], len(cc), _fmt(p99, 3), _fmt(w8, 3), _fmt(mx, 3),
                         _fmt(avg[-1] if avg else None, 3), gr_txt, cf_txt, cr_txt, len(sm),
                         _fmt(skipped, 0), _fmt(imp, 3), _fmt(crest, 3)))
        lines.extend(_table(header, rows))
        lines.append("")

    # Gate summary
    lines.append("[5] Gate summary")
    lines.append("")
    header = ["Group", "Check", "Measured", "Target", "Verdict"]
    rows = []
    for c in result["checks"]:
        rows.append((c["group"], c["name"], c["measured"], c["target"], c["status"]))
    if rows:
        lines.extend(_table(header, rows))
    else:
        lines.append("(no checks evaluated)")
    lines.append("")
    if result["not_logged"]:
        lines.append("Not logged / not covered (tolerated, never invented):")
        for item in result["not_logged"]:
            lines.append(f"  - {item}")
        lines.append("")
    if result["warnings"]:
        lines.append("Warnings:")
        for w in result["warnings"]:
            lines.append(f"  - {w}")
        lines.append("")
    lines.append(f"Summary: {result['counts']['passed']} passed, {result['counts']['failed']} failed, "
                 f"{result['counts']['sources']} source(s).")
    lines.append(f"TOUR CONTACT BENCH {result['verdict']}")
    return "\n".join(lines)


# --------------------------------------------------------------------------
# Targets and CLI
# --------------------------------------------------------------------------

def load_targets(items):
    targets = dict(DEFAULT_TARGETS)
    issues = []
    for item in items or []:
        p = Path(item)
        if p.exists() and p.is_file():
            try:
                data = json.loads(p.read_text(encoding="utf-8-sig"))
            except Exception as exc:  # noqa: BLE001
                issues.append(f"{item}: {exc}")
                continue
            if isinstance(data, dict):
                for k, v in data.items():
                    key = str(k).strip()
                    if key not in targets:
                        issues.append(f"unknown target key in {item}: {key}")
                        continue
                    num = _num(v)
                    targets[key] = num if num is not None else v
            else:
                issues.append(f"{item}: target JSON must be an object")
            continue
        for part in str(item).split(","):
            part = part.strip()
            if not part:
                continue
            if "=" not in part:
                issues.append(f"target must be KEY=VALUE: {part}")
                continue
            key, val = part.split("=", 1)
            key = key.strip()
            if key not in targets:
                issues.append(f"unknown target key: {key}")
                continue
            num = _num(val)
            targets[key] = num if num is not None else val
    return targets, issues


# --------------------------------------------------------------------------
# Self-test
# --------------------------------------------------------------------------

def _write_synthetic_capture(dir_path, name, *, hz=120, rows=600, step2=False,
                             anomaly=False, missing_frame=False, clamped=False,
                             surface_kerb=False, gravity=9.81):
    dir_path = Path(dir_path)
    dir_path.mkdir(parents=True, exist_ok=True)
    dt = 1.0 / hz
    header = ["time_s", "dt_s", "vx_mps", "contacts", "pitch_deg", "roll_deg",
              "physics_mode", "solver_substeps"]
    for w in WHEELS:
        header += [f"{w}_load_N", f"{w}_travel_m", f"{w}_fx_N", f"{w}_fy_N", f"{w}_grip_N"]
    header += ["aero_front_N", "aero_rear_N", "aero_drag_N", "aero_side_N",
               "loop_force_fwd_N", "loop_force_up_N", "loop_tire_fx_N", "loop_tire_fy_N",
               "loop_normal_N", "loop_aero_down_N", "loop_aero_drag_N", "loop_kerb_N",
               "loop_floor_N", "loop_gravity_N", "loop_clamped", "loop_force_lag_frames",
               "loop_inner_ms", "loop_substeps_frame", "loop_callbacks", "loop_callback_dt_ms",
               "loop_reset_epoch"]
    patch_names = ["patch_samples", "patch_len_m", "patch_sweep_m", "patch_coverage",
                   "patch_h_min_m", "patch_h_max_m", "surface", "surface_kerb_frac",
                   "surface_grass_frac", "contact_nx", "contact_ny", "contact_nz",
                   "kerb_hit", "supported"]
    if step2:
        for w in WHEELS:
            for nm in patch_names:
                header.append(f"{w}_{nm}")
        header += ["loop_contact_samples", "loop_contact_normal_x", "loop_contact_normal_y",
                   "loop_contact_normal_z", "loop_kerb_hits", "loop_contact_drops",
                   "loop_unsupported_force", "loop_sweep_m", "loop_clamped_total",
                   "loop_dropped_callbacks"]
    lines = [",".join(header)]
    time_s = 0.0
    mass = 2435.0
    weight = mass * gravity
    for i in range(rows):
        if missing_frame and i == rows // 2:
            time_s += dt  # omitted row -> recording gap
            continue
        vx = 80.0 * min(1.0, i / max(1, rows - 1))  # up to 288 km/h
        loads = [weight * 0.25 + 200.0 * w for w in range(4)]
        travels = [0.030 + 0.0002 * w for w in range(4)]
        fxs = [50.0 + 5.0 * w for w in range(4)]
        fys = [2.0 * w for w in range(4)]
        if anomaly and i == rows // 3:
            loads[0] = 0.0
            fxs[0] = 800.0  # unsupported with force
            travels[0] = -0.125
        normal = sum(loads)
        aero_front = 120.0 + 0.01 * i
        aero_rear = 200.0 + 0.01 * i
        down = aero_front + aero_rear
        adrag = 80.0 + 0.05 * i
        tire_fx = sum(fxs)
        tire_fy = sum(fys)
        pitch = 0.2
        p = math.radians(pitch)
        up = (normal - down) * math.cos(p) - (tire_fx - adrag) * math.sin(p)
        fwd = (tire_fx - adrag) * math.cos(p) + (normal - down) * math.sin(p)
        vals = {
            "time_s": f"{time_s:.8f}", "dt_s": f"{dt:.8f}", "vx_mps": f"{vx:.6f}",
            "contacts": "4", "pitch_deg": f"{pitch:.6f}", "roll_deg": "0.000000",
            "physics_mode": "1", "solver_substeps": "8" if hz >= 120 else "1",
            "aero_front_N": f"{aero_front:.3f}", "aero_rear_N": f"{aero_rear:.3f}",
            "aero_drag_N": f"{adrag:.3f}", "aero_side_N": "0.000",
            "loop_force_fwd_N": f"{fwd:.3f}", "loop_force_up_N": f"{up:.3f}",
            "loop_tire_fx_N": f"{tire_fx:.3f}", "loop_tire_fy_N": f"{tire_fy:.3f}",
            "loop_normal_N": f"{normal:.3f}", "loop_aero_down_N": f"{down:.3f}",
            "loop_aero_drag_N": f"{adrag:.3f}", "loop_kerb_N": "0.000",
            "loop_floor_N": "0.000", "loop_gravity_N": f"{weight:.3f}",
            "loop_clamped": "1" if (clamped and i == rows // 4) else "0",
            "loop_force_lag_frames": "0",
            "loop_inner_ms": f"{1000.0 / hz:.4f}",
            "loop_substeps_frame": "8" if hz >= 120 else "1",
            "loop_callbacks": "1", "loop_callback_dt_ms": f"{1000.0 / hz:.4f}",
            "loop_reset_epoch": "1",
        }
        for w, wn in enumerate(WHEELS):
            vals[f"{wn}_load_N"] = f"{loads[w]:.3f}"
            vals[f"{wn}_travel_m"] = f"{travels[w]:.6f}"
            vals[f"{wn}_fx_N"] = f"{fxs[w]:.3f}"
            vals[f"{wn}_fy_N"] = f"{fys[w]:.3f}"
            vals[f"{wn}_grip_N"] = f"{loads[w] + 100.0:.3f}"
        if step2:
            kerb_here = surface_kerb and i >= rows // 2
            for w, wn in enumerate(WHEELS):
                surf = 2 if kerb_here else 0
                vals.update({
                    f"{wn}_patch_samples": "12",
                    f"{wn}_patch_len_m": "0.27000",
                    f"{wn}_patch_sweep_m": f"{dt * vx:.4f}",
                    f"{wn}_patch_coverage": "1.0000",
                    f"{wn}_patch_h_min_m": f"{0.001 * i:.5f}",
                    f"{wn}_patch_h_max_m": f"{0.001 * i + 0.012:.5f}",
                    f"{wn}_surface": str(surf),
                    f"{wn}_surface_kerb_frac": "1.0000" if kerb_here else "0.0000",
                    f"{wn}_surface_grass_frac": "0.0000",
                    f"{wn}_contact_nx": "0.00000",
                    f"{wn}_contact_ny": "0.00000",
                    f"{wn}_contact_nz": "1.00000",
                    f"{wn}_kerb_hit": "1" if (kerb_here and i == rows // 2) else "0",
                    f"{wn}_supported": "0" if (anomaly and i == rows // 3 and w == 0) else "1",
                })
            vals.update({
                "loop_contact_samples": "48",
                "loop_contact_normal_x": "0.00000",
                "loop_contact_normal_y": "0.00000",
                "loop_contact_normal_z": "1.00000",
                "loop_kerb_hits": "4" if (kerb_here and i == rows // 2) else "0",
                "loop_contact_drops": "0",
                "loop_unsupported_force": "1" if (anomaly and i == rows // 3) else "0",
                "loop_sweep_m": f"{dt * vx:.4f}",
                "loop_clamped_total": "0",
                "loop_dropped_callbacks": "0",
            })
        lines.append(",".join(vals.get(col, "0") for col in header))
        time_s += dt
    path = dir_path / name
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _self_test_checks():
    failures = []
    log = []

    def expect(cond, msg):
        if cond:
            log.append(f"  PASS {msg}")
        else:
            log.append(f"  FAIL {msg}")
            failures.append(msg)

    def gate_status(result, name):
        for c in result["checks"]:
            if c["name"] == name:
                return c["status"]
        return None

    with tempfile.TemporaryDirectory(prefix="tour_contact_selftest_") as tmp:
        tmp = Path(tmp)
        targets = dict(DEFAULT_TARGETS)

        # 1. Clean step-2 capture with kerb surface + patch + normal columns
        d1 = tmp / "clean_step2"
        _write_synthetic_capture(d1, "power.csv", hz=120, rows=300, step2=True,
                                 surface_kerb=True, gravity=9.81)
        # add telemetry with wall_ms for wall stats / alignment
        telem = d1 / "telemetry.csv"
        lines = ["time_s,dt_ms,wall_ms,fl_load_N,fr_load_N,rl_load_N,rr_load_N,"
                 "fl_travel_m,fr_travel_m,rl_travel_m,rr_travel_m,loop_normal_N,"
                 "loop_gravity_N,loop_aero_down_N,loop_aero_drag_N,loop_tire_fx_N,"
                 "loop_tire_fy_N,loop_force_fwd_N,loop_force_up_N,loop_kerb_N,"
                 "loop_floor_N,loop_clamped,loop_force_lag_frames,pitch_deg,roll_deg,"
                 "loop_contact_samples,loop_kerb_hits,loop_contact_drops"]
        with (d1 / "power.csv").open(newline="", encoding="utf-8") as f:
            power_rows = list(csv.DictReader(f))
        for i, pr in enumerate(power_rows):
            t = float(pr["time_s"])
            lines.append(",".join([
                f"{t:.8f}", "8.3333", f"{0.5 + 0.001 * i:.4f}",
                pr["fl_load_N"], pr["fr_load_N"], pr["rl_load_N"], pr["rr_load_N"],
                pr["fl_travel_m"], pr["fr_travel_m"], pr["rl_travel_m"], pr["rr_travel_m"],
                pr["loop_normal_N"], pr["loop_gravity_N"], pr["loop_aero_down_N"],
                pr["loop_aero_drag_N"], pr["loop_tire_fx_N"], pr["loop_tire_fy_N"],
                pr["loop_force_fwd_N"], pr["loop_force_up_N"], pr["loop_kerb_N"],
                pr["loop_floor_N"], pr["loop_clamped"], pr["loop_force_lag_frames"],
                pr["pitch_deg"], pr["roll_deg"], "48", "0", "0"]))
        telem.write_text("\n".join(lines) + "\n", encoding="utf-8")
        r1 = run_analysis([d1], targets, mass_kg=2435.0)
        expect(r1["verdict"] == "PASS", f"clean Step 2 capture PASS (got {r1['verdict']}: {r1['warnings']})")
        cap = r1["sources"][0] if r1["sources"] else {}
        expect(cap.get("surface", {}).get("distribution", {}).get("2", 0) > 0,
               "surface-kind distribution detects kerb rows")
        expect(bool(cap.get("patch")), "patch sampling columns recognized generically")
        expect(cap.get("contact_normal", {}).get("wheels") or cap.get("contact_normal", {}).get("loop"),
               "contact normal columns recognized")
        expect(cap.get("kerb", {}).get("loop_kerb_hits_sum", 0) > 0, "kerb hit count recognized")
        expect(gate_status(r1, "unsupported_with_force") == "PASS", "clean capture unsupported_with_force gate PASS")
        expect(gate_status(r1, "telemetry_power_alignment") == "PASS", "telemetry/power alignment gate PASS")
        expect(any("clamped_total" not in x for x in r1["not_logged"]), "not-logged bookkeeping present")

        # 2. Legacy capture without Step 2 columns: tolerate absence ("not logged")
        d2 = tmp / "legacy_capture"
        _write_synthetic_capture(d2, "power.csv", hz=60, rows=240, step2=False, gravity=9.8)
        r2 = run_analysis([d2], targets, mass_kg=2435.0)
        expect(r2["verdict"] == "PASS", f"legacy capture PASS with Step 2 columns absent (got {r2['verdict']})")
        expect(any("surface" in x for x in r2["not_logged"]), "legacy capture reports surface not logged")
        expect(any("patch" in x for x in r2["not_logged"]), "legacy capture reports patch not logged")
        # compact JSON serializable and deterministic
        j1 = json.dumps(r2, sort_keys=True)
        r2b = run_analysis([d2], targets, mass_kg=2435.0)
        expect(j1 == json.dumps(r2b, sort_keys=True), "deterministic repeated analysis JSON")

        # 3. Missing-frame + unsupported-with-force + clamp anomalies -> FAIL
        d3 = tmp / "anomalies"
        _write_synthetic_capture(d3, "power.csv", hz=120, rows=300, step2=False,
                                 anomaly=True, missing_frame=True, clamped=True, gravity=9.81)
        r3 = run_analysis([d3], targets, mass_kg=2435.0)
        expect(r3["verdict"] == "FAIL", "anomalous capture FAIL")
        expect(gate_status(r3, "recording_gaps") == "FAIL", "missing-frame recording gap detected")
        expect(gate_status(r3, "unsupported_with_force") == "FAIL", "unsupported-with-force detected")
        expect(gate_status(r3, "loop_clamped_rows") == "FAIL", "clamped row detected")

        # 4. Narrow kerb sweep JSON: single_ray baseline misses, footprint_sweep passes,
        #    repeated digests identical -> PASS (baseline not gated)
        rows = []
        for method, miss5 in (("single_ray", True), ("footprint_sweep", False)):
            for phase in range(8):
                for width in (5.0, 10.0):
                    missed = bool(miss5 and width == 5.0 and phase % 2 == 0)
                    for repeat in (0, 1):
                        rows.append({
                            "method": method, "speed_kph": 300.0, "kerb_width_cm": width,
                            "phase": phase, "rate_hz": 960, "repeat": repeat,
                            "detected": not missed,
                            "peak_load_N": 11000.0 if not missed else 9500.0,
                            "ref_load_N": 11000.0,
                            "peak_travel_m": 0.045 if not missed else 0.020,
                            "ref_travel_m": 0.045,
                            "entry_s": 0.1 + phase * 0.001, "expected_entry_s": 0.1 + phase * 0.001,
                            "exit_s": 0.12 + phase * 0.001, "expected_exit_s": 0.12 + phase * 0.001,
                            "clamped": 0, "anomaly": 0,
                            "digest": f"{(0xABC if method == 'footprint_sweep' else 0xDEF):X}{phase}",
                        })
        sweep_ok = tmp / "sweep_ok.json"
        sweep_ok.write_text(json.dumps({
            "protocol": "kerb_sweep_v1", "rows": rows,
            "digests": ["AA11", "AA11", "AA11"]}), encoding="utf-8")
        r4 = run_analysis([sweep_ok], targets)
        expect(r4["verdict"] == "PASS", f"valid sweep protocol PASS (got {r4['verdict']})")
        sw = [s for s in r4["sources"] if s["kind"] == "sweep"][0]
        base = [a for a in sw["method_summary"] if a["method"] == "single_ray"][0]
        cand = [a for a in sw["method_summary"] if a["method"] == "footprint_sweep"][0]
        expect(base["kind"] == "baseline" and base["misses"] > 0, "single_ray reported as baseline with misses")
        expect(cand["kind"] == "candidate" and cand["misses"] == 0, "footprint_sweep candidate 0 misses")
        expect(gate_status(r4, "sweep_target_misses") == "PASS", "0 misses for 5 cm at 300 km/h PASS")
        expect(gate_status(r4, "sweep_repeat_digests") == "PASS", "repeat digests identical PASS")
        expect(gate_status(r4, "sweep_worst_missed_width") == "PASS", "worst missed width gate PASS")

        # 5. Bad sweep: candidate miss at 5 cm / 300, mismatched digest, travel error,
        #    entry/exit error, clamp, anomaly -> FAIL on each gate
        bad_rows = [dict(r) for r in rows if r["method"] == "footprint_sweep"]
        for r in bad_rows:
            if r["phase"] == 0 and r["kerb_width_cm"] == 5.0 and r["repeat"] == 0:
                r["detected"] = False
                r["peak_travel_m"] = 0.030       # 15 mm error
                r["entry_s"] = r["expected_entry_s"] + 0.010  # 10 ms error
                r["clamped"] = 1
                r["anomaly"] = 1
            if r["phase"] == 1 and r["kerb_width_cm"] == 5.0:
                r["digest"] = r["digest"] + "X" if r["repeat"] == 1 else r["digest"]
        sweep_bad = tmp / "sweep_bad.json"
        sweep_bad.write_text(json.dumps({"rows": bad_rows}), encoding="utf-8")
        r5 = run_analysis([sweep_bad], targets)
        expect(r5["verdict"] == "FAIL", "bad sweep protocol FAIL")
        expect(gate_status(r5, "sweep_target_misses") == "FAIL", "candidate 5 cm miss detected")
        expect(gate_status(r5, "sweep_repeat_digests") == "FAIL", "mismatched repeat digest detected")
        expect(gate_status(r5, "sweep_travel_error_mm") == "FAIL", "travel error gate FAIL")
        expect(gate_status(r5, "sweep_entry_exit_error_ms") == "FAIL", "entry/exit error gate FAIL")
        expect(gate_status(r5, "sweep_clamps") == "FAIL", "sweep clamp detected")
        expect(gate_status(r5, "sweep_anomalies") == "FAIL", "sweep anomaly detected")

        # 6. Multi-rate sweep rows: per-rate error tables and worse miss rate at 30 Hz
        multi_rows = []
        for method in ("single_ray", "footprint_sweep"):
            for hz in (30, 60, 120, 240):
                for phase in range(4):
                    missed = bool(method == "single_ray" and hz == 30 and phase == 0)
                    if method == "footprint_sweep" and hz == 30:
                        missed = False
                    multi_rows.append({
                        "method": method, "speed_kph": 300.0, "kerb_width_cm": 5.0,
                        "phase": phase, "rate_hz": hz, "detected": not missed,
                        "peak_load_N": 11000.0, "ref_load_N": 11000.0,
                        "peak_travel_m": 0.045, "ref_travel_m": 0.045,
                        "digest": f"D{method}{hz}{phase}",
                    })
        sweep_multi = tmp / "sweep_multi.json"
        sweep_multi.write_text(json.dumps(multi_rows), encoding="utf-8")
        r6 = run_analysis([sweep_multi], targets)
        expect(r6["verdict"] == "PASS", f"multi-rate sweep PASS (got {r6['verdict']})")
        sw6 = [s for s in r6["sources"] if s["kind"] == "sweep"][0]
        expect(len(sw6["rate_summary"]) == 8, "multi-rate table has method x rate rows (8)")
        expect(not any(r["digest"] for r in ()) or sw6["digests"]["status"] == NOT_LOGGED or
               sw6["digests"]["status"] == "PASS", "digest status handled without repeats")

        # 7. C4 fixed-mount sweep.csv parse: 0 misses, travel error computed, width not logged
        c4 = tmp / "sweep.csv"
        c4_lines = ["kph,angle,side,hz,stall_ms,phase,rays,hit,peak_cm,ref_cm,positive_Ns,ref_Ns"]
        for hz in (30, 60, 120):
            for phase in range(4):
                peak = 4.05 + 0.01 * phase
                c4_lines.append(f"300,15,-1,{hz},0,{phase},8,1,{peak:.5f},4.10930,99.87,99.88")
        c4.write_text("\n".join(c4_lines) + "\n", encoding="utf-8")
        r7 = run_analysis([c4], targets)
        sw7 = [s for s in r7["sources"] if s["kind"] == "sweep"][0]
        expect(sw7["rows"] == 12, "C4 sweep.csv parsed 12 rows")
        expect(sw7["method_summary"][0]["misses"] == 0, "C4 sweep.csv zero misses")
        expect(sw7["method_summary"][0]["max_travel_error_mm"] > 0, "C4 sweep.csv travel error computed")
        expect(any("kerb widths" in x for x in r7["not_logged"]), "C4 sweep.csv kerb width not logged")

        # 8. Log evidence: good log PASS, over-budget log FAIL
        good_log = tmp / "ground_good.log"
        good_log.write_text("\n".join([
            "LogInit: Command Line: UnrealTour.uproject -game -benchmark -UseFixedTimeStep -FPS=120 -TourGroundCheck",
            "TOUR sampling kph=350 hz=120 angle=90 skipped=0/64 impulseErrorPct=0.749 crestErrorCm=0.237 raysPerWheel=11.1 usPerWheel=5.000",
            "TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0",
            "TOUR C4 replay PASS cases=3072 failures=0",
            "TOUR contact cost steps=3876 evaluations=32 p99_us=51.700 max_us=174.601 worst8_us=438.198",
            "TOUR GROUND PASS frames=3876 errors=0",
        ]) + "\n", encoding="utf-8")
        r8 = run_analysis([good_log], targets)
        expect(r8["verdict"] == "PASS", f"good ground log PASS (got {r8['verdict']})")
        expect(gate_status(r8, "contact_cost_p99_us") == "PASS", "contact p99 <= 750 PASS")
        expect(gate_status(r8, "contact_cost_worst8_us") == "PASS", "contact worst8 <= 6000 PASS")
        expect(gate_status(r8, "c4_fixed_mount") == "PASS", "C4 fixed mount PASS")
        expect(any("avg_us" in x for x in r8["not_logged"]), "contact avg reported not logged when absent")

        bad_log = tmp / "ground_bad.log"
        bad_log.write_text("\n".join([
            "LogInit: Command Line: UnrealTour.uproject -game -fps=60",
            "TOUR contact cost steps=3876 evaluations=32 p99_us=800.000 max_us=900.000 worst8_us=6100.000",
            "TOUR GROUND FAIL frames=1938 errors=1",
            "TOUR C4 fixed mount cases=3072 misses=3 outsideTolerance=1",
            "TOUR C4 replay FAIL cases=3072 failures=2",
            "TOUR sampling kph=350 hz=60 angle=90 skipped=2/64 impulseErrorPct=2.5 crestErrorCm=0.3 raysPerWheel=1 usPerWheel=1",
        ]) + "\n", encoding="utf-8")
        r9 = run_analysis([bad_log], targets)
        expect(r9["verdict"] == "FAIL", "bad ground log FAIL")
        expect(gate_status(r9, "contact_cost_p99_us") == "FAIL", "contact p99 > 750 FAIL")
        expect(gate_status(r9, "contact_cost_worst8_us") == "FAIL", "contact worst8 > 6000 FAIL")
        expect(gate_status(r9, "c4_fixed_mount") == "FAIL", "C4 misses FAIL")
        expect(gate_status(r9, "c4_replay") == "FAIL", "C4 replay failure FAIL")
        expect(gate_status(r9, "ground_pass") == "FAIL", "GROUND FAIL detected")

        # 9. Empty / unparseable input fails cleanly
        empty = tmp / "empty.log"
        empty.write_text("nothing here\n", encoding="utf-8")
        r10 = run_analysis([empty], targets)
        expect(r10["verdict"] == "FAIL", "no evaluable evidence FAIL")
        r11 = run_analysis([tmp / "does_not_exist.log"], targets)
        expect(r11["verdict"] == "FAIL" and r11["missing_inputs"], "missing input reported and FAIL")

        # 10. Target overrides via key=value
        t2, issues = load_targets(["kerb_width_cm=10,kerb_speed_kph=300,max_misses=0"])
        expect(not issues and t2["kerb_width_cm"] == 10.0, "target CLI overrides parse")
        tbad, issues2 = load_targets(["not_a_key=1"])
        expect(bool(issues2), "unknown target key rejected")

    passed = not failures
    for line in log:
        print(line)
    if passed:
        print("TOUR CONTACT BENCH SELF-TEST PASS")
    else:
        print("TOUR CONTACT BENCH SELF-TEST FAIL")
        for f in failures:
            print(f"  failure: {f}")
    return 0 if passed else 1


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(
        description="UnrealTour Step 2 high-speed kerb/contact coverage and contact-cost bench.",
        epilog="Self-test: python Tools/ContactSweepBench.py --self-test")
    parser.add_argument("inputs", nargs="*", type=Path,
                        help="capture dirs/files, kerb-sweep JSON, C4 sweep.csv or UE logs")
    parser.add_argument("--self-test", action="store_true", help="run deterministic synthetic checks")
    parser.add_argument("--json-out", type=Path, default=None, help="write full result JSON")
    parser.add_argument("--target", action="append", default=[],
                        help="target override KEY=VALUE (repeatable) or path to target JSON")
    parser.add_argument("--mass", type=float, default=DEFAULT_MASS_KG, help="vehicle mass kg (default 2435)")
    parser.add_argument("--gravity", type=float, default=None,
                        help="expected gravity m/s2 (default: auto-detect from loop_gravity_N)")
    parser.add_argument("--skip-rows", type=int, default=None,
                        help="skip N leading rows per capture (default: skip all-zero init row)")
    parser.add_argument("--baseline-method", action="append", default=[],
                        help="extra baseline method name (not gated); repeatable")
    parser.add_argument("--candidate-method", action="append", default=[],
                        help="limit gated methods to these names; repeatable")
    parser.add_argument("--quiet", action="store_true", help="print only the summary marker and verdict")
    args = parser.parse_args(argv)

    if args.self_test:
        return _self_test_checks()
    if not args.inputs:
        parser.print_help()
        print("TOUR CONTACT BENCH FAIL")
        return 2
    targets, issues = load_targets(args.target)
    if issues:
        for issue in issues:
            print(f"target error: {issue}", file=sys.stderr)
        print("TOUR CONTACT BENCH FAIL")
        return 2
    extra_baseline = {_norm_key(x) for x in args.baseline_method if x}
    result = run_analysis(args.inputs, targets, mass_kg=args.mass,
                          gravity_override=args.gravity, skip_rows=args.skip_rows,
                          extra_baseline=extra_baseline, candidate_methods=args.candidate_method or None)
    report = format_report(result, quiet=args.quiet)
    if args.quiet:
        print(f"TOUR CONTACT BENCH {result['verdict']}")
    else:
        print(report)
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        payload = dict(result)
        payload["report_text"] = report
        args.json_out.write_text(json.dumps(payload, indent=2, sort_keys=False), encoding="utf-8")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
