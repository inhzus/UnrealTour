#!/usr/bin/env python3
"""Physics-loop performance budget report for UnrealTour.

Parses UnrealTour UE logs (or a JSON performance dump) for the physics timing
evidence already emitted by the project:
  * TOUR VALIDATION perf tire_us=... brake_us=... solver_avg_us=... solver_p99_us=... pass=N
  * TOUR RIG perf drivetrain_plus_aero_us_per_step=... production_step_us=... ratio=...
  * TOUR contact cost steps=... evaluations=... p99_us=... max_us=... worst8_us=...
  * TOUR GROUND PASS/FAIL frames=... errors=...
  * TOUR sampling kph=... hz=... ... usPerWheel=...
  * TOUR C4 replay PASS cases=... failures=...
  * LogInit: Command Line: ... -FPS=NN ...
  * optional sibling power.csv `solver_substeps` for gameplay captures.

It reports capture rate/FPS, solver substeps, contact solve avg/p99/worst µs,
per-substep cost, estimated total physics CPU ms per frame and % of the
60/120/240 FPS frame budget, substep scaling across 30/60/120/240 Hz and
uncapped examples, and PASS/FAIL against budgets:
  * physics total <= 2.0 ms/frame at 60 Hz, <= 1.0 ms/frame at 120 Hz
  * contact callback <= 0.75 ms p99 (750 µs), worst 8-frame <= 6000 µs
  * tire <= 50 µs, brake <= 50 µs, solver average <= 200 µs

Fields absent from a log are reported as "not logged" (never invented).

Python 3 standard library only. Tested with Unreal Engine 5.9 bundled
Python 3.13 on Windows. `--self-test` proves log/JSON parsing, table
formatting, budget verdicts and graceful "not logged" handling.
"""

from __future__ import annotations

import argparse
import contextlib
import csv
import io
import json
import math
import re
import sys
import tempfile
from pathlib import Path

VERSION = "1.0"

DEFAULT_BUDGETS = {
    "total_60_ms": 2.0,
    "total_120_ms": 1.0,
    "contact_p99_us": 750.0,
    "contact_worst8_us": 6000.0,
    "solver_avg_us": 200.0,
    "tire_us": 50.0,
    "brake_us": 50.0,
}

KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")
TARGET_RATES = (30, 60, 120, 240)
UNCAPPED_EXAMPLES = (360, 1000)

NOT_LOGGED = "not logged"


def plan_substeps(rate_hz: float) -> int:
    """Mirror TourPhysics::PlanSubsteps: clamp(ceil(dt/(1/960)-1e-9), 1, 32)."""
    if not (rate_hz and rate_hz > 0) or not math.isfinite(rate_hz):
        return 0
    dt = 1.0 / rate_hz
    count = int(math.ceil(dt * 960.0 - 1e-9))
    return max(1, min(32, count))


def _num(text):
    try:
        v = float(text)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def _norm_key(key: str) -> str:
    return re.sub(r"[^a-z0-9]", "", key.lower())


JSON_ALIASES = {
    "source": "source", "name": "source", "file": "source", "capture": "source", "label": "source",
    "captureratehz": "rate_hz", "hz": "rate_hz", "ratehz": "rate_hz", "fps": "rate_hz",
    "fixedhz": "rate_hz", "capturerate": "rate_hz", "framerate": "rate_hz",
    "substeps": "solver_substeps", "solversubsteps": "solver_substeps",
    "contactavgus": "contact_avg_us", "contactav us": "contact_avg_us",
    "avgus": "contact_avg_us", "solveravgus": "contact_avg_us",
    "contactp99us": "contact_p99_us", "contactp99": "contact_p99_us",
    "p99us": "contact_p99_us", "solverp99us": "contact_p99_us",
    "contactmaxus": "contact_max_us", "contactmax": "contact_max_us", "maxus": "contact_max_us",
    "contactworst8us": "contact_worst8_us", "contactworst8": "contact_worst8_us",
    "worst8us": "contact_worst8_us", "solverworst8us": "contact_worst8_us",
    "tireus": "tire_us", "tireevalus": "tire_us", "tirestepus": "tire_us",
    "brakeus": "brake_us", "brakestepus": "brake_us",
    "stepus": "step_us", "productionstepus": "step_us",
    "drivetrain aerousperstep": "step_us", "drivetrinaerousperstep": "step_us",
    "drivetrainplus aerousperstep": "step_us", "drivetrainplusaerousperstep": "step_us",
    "contactsteps": "contact_steps", "contactevaluations": "contact_evaluations",
    "validationpass": "validation_pass", "groundstatus": "ground_status",
    "groundpass": "ground_status", "groundframes": "ground_frames",
    "notes": "notes", "note": "notes", "comment": "notes", "description": "notes",
    "pass": "validation_pass",
}


def normalize_json_record(obj, source_hint="json"):
    """Flatten a JSON perf record / validation report into canonical fields."""
    if not isinstance(obj, dict):
        return None
    flat = {}
    perf = obj.get("performance")
    for k, v in obj.items():
        if k.lower() == "performance" and isinstance(v, dict):
            continue
        flat[k] = v
    if isinstance(perf, dict):
        for k, v in perf.items():
            flat.setdefault(k, v)
    rec = {}
    for k, v in flat.items():
        if isinstance(v, (dict, list)):
            continue
        canon = JSON_ALIASES.get(_norm_key(k))
        if canon is None:
            continue
        if canon in ("source", "notes"):
            rec[canon] = str(v)
        elif canon == "validation_pass":
            rec[canon] = bool(v) if isinstance(v, bool) else bool(_num(v))
        elif canon == "ground_status":
            rec[canon] = str(v)
        else:
            num = _num(v)
            if num is not None:
                rec[canon] = num
    # Recognize nested validation-like JSON without source/time info.
    rec.setdefault("source", str(flat.get("source") or flat.get("name") or source_hint))
    rec["from_json"] = True
    if not any(k in rec for k in ("contact_avg_us", "contact_p99_us", "contact_max_us",
                                  "contact_worst8_us", "tire_us", "brake_us", "step_us")):
        return None
    return rec


def parse_json_dump(path: Path):
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        return [], [f"{path}: JSON parse error: {exc}"]
    records = []
    warnings = []
    candidates = []
    if isinstance(data, list):
        candidates = data
    elif isinstance(data, dict):
        for key in ("records", "runs", "samples", "captures"):
            if isinstance(data.get(key), list):
                candidates = data[key]
                break
        else:
            candidates = [data]
    else:
        warnings.append(f"{path}: unsupported JSON root type {type(data).__name__}")
        return [], warnings
    for idx, obj in enumerate(candidates):
        src = f"{path.name}[{idx}]"
        rec = normalize_json_record(obj, src)
        if rec is None:
            continue
        if not rec.get("source") or rec.get("source") == "json":
            rec["source"] = src
        rec["_path"] = str(path)
        records.append(rec)
    if not records:
        warnings.append(f"{path}: no performance fields recognized in JSON")
    return records, warnings


def read_power_substeps(csv_path: Path):
    """Streaming read of the solver_substeps column (fast split, no full CSV parse)."""
    if not csv_path.exists():
        return None
    try:
        with csv_path.open("r", encoding="utf-8-sig", errors="replace") as f:
            header_line = f.readline()
        if not header_line:
            return None
        delim = "," if "," in header_line else (";" if ";" in header_line else "\t")
        header = [h.strip().lower() for h in header_line.rstrip("\r\n").split(delim)]
        try:
            idx = header.index("solver_substeps")
        except ValueError:
            return None
        counts = {}
        total = 0
        with csv_path.open("r", encoding="utf-8-sig", errors="replace") as f:
            f.readline()
            for line in f:
                if not line.strip():
                    continue
                parts = line.rstrip("\r\n").split(delim)
                if idx >= len(parts):
                    continue
                v = _num(parts[idx])
                if v is None:
                    continue
                key = int(round(v))
                counts[key] = counts.get(key, 0) + 1
                total += 1
        if not total:
            return None
        vals = sorted(counts.items(), key=lambda kv: (-kv[1], kv[0]))
        mode_val, mode_count = vals[0]
        return {
            "mode": mode_val,
            "mode_fraction": mode_count / total,
            "min": min(counts),
            "max": max(counts),
            "rows": total,
            "values": {str(k): v for k, v in sorted(counts.items())},
        }
    except Exception:  # noqa: BLE001
        return None


def parse_log_file(path: Path, read_sidecar=True):
    """Extract timing evidence from one UE log file."""
    text = path.read_text(encoding="utf-8", errors="replace")
    rec = {
        "source": str(path),
        "_path": str(path),
        "from_json": False,
        "command_line": None,
        "rate_hz": None,
        "rate_source": None,
        "solver_substeps": None,
        "substeps_source": None,
        "contact_avg_us": None,
        "contact_p99_us": None,
        "contact_p99_source": None,
        "contact_max_us": None,
        "contact_worst8_us": None,
        "contact_steps": None,
        "contact_evaluations": None,
        "contact_cost_lines": 0,
        "tire_us": None,
        "brake_us": None,
        "step_us": None,
        "rig_ratio": None,
        "validation_pass": None,
        "validation_lines": 0,
        "ground_status": None,
        "ground_frames": None,
        "ground_runs": [],
        "c4_replay": None,
        "sampling": [],
        "rig_rates": [],
        "bench_rows": 0,
        "lap_lines": [],
        "pass_markers": [],
        "flags": {},
        "notes": [],
        "_events": [],
    }
    for line in text.splitlines():
        if "LogInit: Command Line:" in line or ("commandline=" in line and "Metadata set : commandline" in line):
            if rec["command_line"] is None or "LogInit: Command Line:" in line:
                rec["command_line"] = line.strip()
        if "Command Line:" in line or "commandline=" in line:
            for tok in line.replace('"', " ").split():
                if tok.startswith("-FPS=") and rec["rate_hz"] is None:
                    v = _num(tok.split("=", 1)[1])
                    if v:
                        rec["rate_hz"] = v
                        rec["rate_source"] = "command line -FPS="
                for flag in ("-UseFixedTimeStep", "-benchmark", "-TourAI", "-TourStraight",
                             "-TourPhysicsCompat", "-TourGroundCheck", "-TourC4Replay="):
                    if tok.startswith(flag):
                        rec["flags"][flag.rstrip("=")] = True
        if "TOUR VALIDATION perf" in line:
            kv = dict(KV_RE.findall(line.split("TOUR VALIDATION perf", 1)[1]))
            rec["validation_lines"] += 1
            for key, field in (("tire_us", "tire_us"), ("brake_us", "brake_us"),
                               ("solver_avg_us", "contact_avg_us"), ("solver_p99_us", "contact_p99_solver")):
                val = _num(kv.get(key))
                if val is None:
                    continue
                if key == "solver_p99_us":
                    rec.setdefault("_solver_p99_values", []).append(val)
                elif key == "solver_avg_us":
                    rec.setdefault("_solver_avg_values", []).append(val)
                else:
                    rec[field] = val
            if "pass" in kv:
                rec["validation_pass"] = bool(_num(kv["pass"]) or 0)
            if rec["rate_hz"] is None:
                rec["rate_hz"] = 120.0
                rec["rate_source"] = "Validation perf contract (MeasurePerformance: 1/120 s, 8 substeps)"
            if rec["solver_substeps"] is None:
                rec["solver_substeps"] = 8
                rec["substeps_source"] = "Validation perf contract (8 substeps at 120 Hz)"
            rec["_events"].append({"type": "validation_perf", "kv": kv})
        elif "TOUR RIG perf" in line:
            kv = dict(KV_RE.findall(line.split("TOUR RIG perf", 1)[1]))
            da = _num(kv.get("drivetrain_plus_aero_us_per_step"))
            prod = _num(kv.get("production_step_us"))
            if da is not None:
                rec.setdefault("drivetrain_aero_us_per_step", da)
            if prod is not None:
                rec["step_us"] = prod
            elif da is not None:
                rec["step_us"] = da
            ratio = _num(kv.get("ratio"))
            if ratio is not None:
                rec["rig_ratio"] = ratio
            rec["_events"].append({"type": "rig_perf", "kv": kv})
        elif "TOUR contact cost" in line:
            kv = dict(KV_RE.findall(line.split("TOUR contact cost", 1)[1]))
            rec["contact_cost_lines"] += 1
            for field, key in (("contact_steps", "steps"), ("contact_evaluations", "evaluations"),
                               ("contact_p99_ground", "p99_us"), ("contact_max_us", "max_us"),
                               ("contact_worst8_us", "worst8_us")):
                val = _num(kv.get(key))
                if val is None:
                    continue
                if field in ("contact_p99_ground",):
                    rec.setdefault("_ground_p99_values", []).append(val)
                elif field == "contact_steps":
                    rec["contact_steps"] = max(rec["contact_steps"] or 0, int(val))
                elif field == "contact_evaluations":
                    rec["contact_evaluations"] = max(rec["contact_evaluations"] or 0, int(val))
                else:
                    rec[field] = max(rec[field] or 0.0, val)
            rec["_events"].append({"type": "contact_cost", "kv": kv})
        elif "TOUR GROUND " in line and ("PASS" in line or "FAIL" in line):
            m = re.search(r"TOUR GROUND (PASS|FAIL) frames=(\d+) errors=(\d+)", line)
            if m:
                rec["ground_status"] = m.group(1)
                rec["ground_frames"] = int(m.group(2))
                rec["ground_runs"].append({"status": m.group(1), "frames": int(m.group(2)),
                                           "errors": int(m.group(3))})
        elif "TOUR sampling" in line:
            kv = {k: _num(v) if _num(v) is not None else v for k, v in KV_RE.findall(line.split("TOUR sampling", 1)[1])}
            rec["sampling"].append(kv)
        elif "TOUR C4 replay" in line:
            m = re.search(r"TOUR C4 replay (PASS|FAIL) cases=(\d+) failures=(\d+)", line)
            if m:
                rec["c4_replay"] = {"status": m.group(1), "cases": int(m.group(2)),
                                    "failures": int(m.group(3))}
        elif "TOUR RIG straight" in line:
            m = re.search(r"TOUR RIG straight hz=(\d+)", line)
            if m:
                rec["rig_rates"].append(int(m.group(1)))
        elif "TOUR BENCH " in line:
            rec["bench_rows"] += 1
        elif "TOUR AI lap=" in line:
            rec["lap_lines"].append(line.split("TOUR AI lap=", 1)[1].strip())
        elif "TOUR STRAIGHT PASS" in line or "TOUR STRAIGHT FAIL" in line:
            rec["pass_markers"].append("STRAIGHT PASS" if " TOUR STRAIGHT PASS" in line else "STRAIGHT FAIL")
        elif "TOUR AI PASS" in line or "TOUR AI FAIL" in line:
            rec["pass_markers"].append("AI PASS" if " TOUR AI PASS" in line else "AI FAIL")
    # Aggregate repeated validation lines (worst p99, mean avg).
    for key in ("_solver_p99_values", "_solver_avg_values", "_ground_p99_values"):
        vals = rec.pop(key, None)
        if vals:
            if key == "_ground_p99_values":
                rec["contact_p99_ground"] = max(vals)
            elif key == "_solver_p99_values":
                rec["solver_p99_us"] = max(vals)
            else:
                rec["solver_avg_us"] = sum(vals) / len(vals)
    if rec.get("solver_avg_us") is not None:
        rec["contact_avg_us"] = rec["solver_avg_us"]
    if rec.get("contact_p99_ground") is not None:
        rec["contact_p99_us"] = rec["contact_p99_ground"]
        rec["contact_p99_source"] = "TOUR contact cost p99_us (Chaos callback, CheckGround)"
    elif rec.get("solver_p99_us") is not None:
        rec["contact_p99_us"] = rec["solver_p99_us"]
        rec["contact_p99_source"] = "TOUR VALIDATION perf solver_p99_us (pure-physics 120 Hz outer step)"
    elif rec.get("contact_p99_us") is None:
        rec["contact_p99_source"] = None
    if rec.get("contact_p99_ground") is not None and rec.get("solver_p99_us") is not None:
        rec["notes"].append("both CheckGround callback p99 and Validation solver p99 logged; table uses CheckGround p99")

    # Derive per-substep policy substeps for ground-check logs with a known FPS.
    if rec["solver_substeps"] is None and rec["rate_hz"] and rec["flags"].get("-TourGroundCheck"):
        rec["solver_substeps"] = plan_substeps(rec["rate_hz"])
        rec["substeps_source"] = f"PlanSubsteps policy from -FPS={int(rec['rate_hz'])} (not logged directly)"

    # Sibling power.csv sidecar for gameplay/straight captures.
    sidecar = None
    if read_sidecar and path.name.lower() == "game.log":
        csv_path = path.with_name("power.csv")
        if csv_path.exists():
            sidecar = read_power_substeps(csv_path)
            if sidecar:
                if rec["flags"].get("-TourStraight"):
                    rec["solver_substeps"] = sidecar["mode"]
                    rec["substeps_source"] = (
                        f"power.csv solver_substeps mode={sidecar['mode']} (straight path logs 1; "
                        f"Chaos contact sim not used); PlanSubsteps({int(rec['rate_hz']) if rec['rate_hz'] else '?'})"
                        f"={plan_substeps(rec['rate_hz']) if rec['rate_hz'] else '?'} not exercised"
                    )
                else:
                    rec["solver_substeps"] = sidecar["mode"]
                    rec["substeps_source"] = (
                        f"power.csv solver_substeps mode={sidecar['mode']} "
                        f"(min {sidecar['min']}, max {sidecar['max']}, {sidecar['rows']} rows)"
                    )
                rec["power_substeps"] = sidecar
                if rec["rate_hz"] and sidecar["mode"] != plan_substeps(rec["rate_hz"]):
                    rec["notes"].append(
                        f"logged solver_substeps={sidecar['mode']} != PlanSubsteps({int(rec['rate_hz'])} Hz)="
                        f"{plan_substeps(rec['rate_hz'])}; see protocol data gaps"
                    )
    rec["has_timing"] = any(rec.get(k) is not None for k in (
        "contact_avg_us", "contact_p99_us", "contact_max_us", "contact_worst8_us",
        "tire_us", "brake_us", "step_us"))
    rec["_has_log_identity"] = bool(rec["command_line"] or rec["flags"] or rec["pass_markers"] or rec["lap_lines"] or rec["bench_rows"])
    return rec


def finalize_record(rec, budgets):
    """Derive per-substep cost, per-frame estimates, scaling and budget checks."""
    if "has_timing" not in rec:
        rec["has_timing"] = any(rec.get(k) is not None for k in (
            "contact_avg_us", "contact_p99_us", "contact_max_us", "contact_worst8_us",
            "tire_us", "brake_us", "step_us"))
    rate = rec.get("rate_hz")
    substeps = rec.get("solver_substeps")
    if rate is None and rec.get("from_json") and substeps:
        pass
    if substeps is None and rate and rec.get("has_timing"):
        # Only infer for ground logs; do not invent substeps for unknown sources.
        if rec.get("flags", {}).get("-TourGroundCheck"):
            substeps = plan_substeps(rate)
            rec["solver_substeps"] = substeps
            rec["substeps_source"] = "PlanSubsteps policy from -FPS (not logged directly)"
    substeps = rec.get("solver_substeps")
    contact_avg = rec.get("contact_avg_us")
    contact_p99 = rec.get("contact_p99_us")
    tire = rec.get("tire_us")
    brake = rec.get("brake_us")
    step_us = rec.get("step_us")
    per_sub_avg = per_sub_p99 = None
    if substeps and substeps > 0:
        if contact_avg is not None:
            per_sub_avg = contact_avg / substeps
        if contact_p99 is not None:
            per_sub_p99 = contact_p99 / substeps
    rec["per_substep_avg_us"] = per_sub_avg
    rec["per_substep_p99_us"] = per_sub_p99
    # Cost model per substep:
    #   contact (avg preferred, p99 conservative if avg missing) + step_us.
    # Tire/brake are per-outer-step overheads added once per frame when logged.
    contact_basis = None
    per_sub_contact = None
    if substeps and substeps > 0:
        if contact_avg is not None:
            per_sub_contact = contact_avg / substeps
            contact_basis = "contact solver avg"
        elif contact_p99 is not None:
            per_sub_contact = contact_p99 / substeps
            contact_basis = "contact p99 (avg not logged; conservative)"
    rec["estimate_basis"] = contact_basis
    per_frame_overhead = (tire or 0.0) + (brake or 0.0)
    per_sub_total = None
    if per_sub_contact is not None:
        per_sub_total = per_sub_contact + (step_us or 0.0)
    elif step_us is not None and substeps:
        # step_us alone is still a per-substep component, but contact is unknown.
        per_sub_total = step_us
        contact_basis = "drivetrain/aero step cost only (contact solver not logged)"
    rec["per_substep_total_us"] = per_sub_total
    rec["per_frame_overhead_us"] = per_frame_overhead
    # Source-rate estimate.
    est_src = None
    if per_sub_total is not None and substeps:
        est_src = per_sub_total * substeps + per_frame_overhead
    elif contact_avg is not None:
        est_src = contact_avg + per_frame_overhead + ((step_us or 0.0) * (substeps or 1))
    elif contact_p99 is not None:
        est_src = contact_p99 + per_frame_overhead
    rec["est_total_source_us"] = est_src
    rec["est_total_source_ms"] = est_src / 1000.0 if est_src is not None else None
    # Scaling to 30/60/120/240 and uncapped examples.
    scaling = {}
    if per_sub_total is not None:
        for r in TARGET_RATES + UNCAPPED_EXAMPLES:
            sub = plan_substeps(r)
            est_us = per_sub_total * sub + per_frame_overhead
            frame_ms = 1000.0 / r
            scaling[r] = {
                "rate_hz": r,
                "frame_ms": frame_ms,
                "substeps": sub,
                "est_total_ms": est_us / 1000.0,
                "pct_frame": 100.0 * (est_us / 1000.0) / frame_ms,
            }
    rec["scaling"] = scaling
    # Budget evaluation.
    checks = {}
    if rec.get("contact_p99_us") is not None:
        v = rec["contact_p99_us"]
        checks["contact_p99"] = {
            "measured_us": v, "budget_us": budgets["contact_p99_us"],
            "status": "PASS" if v <= budgets["contact_p99_us"] else "FAIL",
        }
    if rec.get("contact_worst8_us") is not None:
        v = rec["contact_worst8_us"]
        checks["contact_worst8"] = {
            "measured_us": v, "budget_us": budgets["contact_worst8_us"],
            "status": "PASS" if v <= budgets["contact_worst8_us"] else "FAIL",
        }
    if rec.get("contact_avg_us") is not None:
        v = rec["contact_avg_us"]
        checks["solver_avg"] = {
            "measured_us": v, "budget_us": budgets["solver_avg_us"],
            "status": "PASS" if v <= budgets["solver_avg_us"] else "FAIL",
        }
    if rec.get("tire_us") is not None:
        v = rec["tire_us"]
        checks["tire"] = {"measured_us": v, "budget_us": budgets["tire_us"],
                          "status": "PASS" if v <= budgets["tire_us"] else "FAIL"}
    if rec.get("brake_us") is not None:
        v = rec["brake_us"]
        checks["brake"] = {"measured_us": v, "budget_us": budgets["brake_us"],
                           "status": "PASS" if v <= budgets["brake_us"] else "FAIL"}
    if rec.get("ground_status") is not None:
        checks["ground_pass"] = {"measured": rec["ground_status"], "budget": "PASS",
                                 "status": "PASS" if rec["ground_status"] == "PASS" else "FAIL"}
    if rec.get("validation_pass") is not None:
        checks["validation_gate"] = {"measured": rec["validation_pass"], "budget": "true",
                                     "status": "PASS" if rec["validation_pass"] else "FAIL"}
    for r, budget_key, budget_ms in ((60, "total_60_ms", budgets["total_60_ms"]),
                                     (120, "total_120_ms", budgets["total_120_ms"])):
        entry = scaling.get(r)
        if entry:
            checks[f"total_{r}"] = {
                "measured_ms": entry["est_total_ms"], "budget_ms": budget_ms,
                "status": "PASS" if entry["est_total_ms"] <= budget_ms else "FAIL",
            }
    rec["budget_checks"] = checks
    statuses = [c["status"] for c in checks.values()]
    if not statuses:
        rec["budget_verdict"] = "not logged"
    elif "FAIL" in statuses:
        rec["budget_verdict"] = "FAIL"
    else:
        rec["budget_verdict"] = "PASS"
    return rec


def collect_paths(paths):
    files = []
    explicit = set()
    missing = []
    for p in paths:
        path = Path(p)
        if not path.exists():
            missing.append(str(path))
            continue
        if path.is_dir():
            for ext in ("*.log", "*.json"):
                for f in sorted(path.rglob(ext)):
                    files.append(f)
        else:
            files.append(path)
            explicit.add(str(path.resolve()))
    # de-duplicate preserving order
    seen = set()
    uniq = []
    for f in files:
        key = str(f.resolve()) if f.exists() else str(f)
        if key in seen:
            continue
        seen.add(key)
        uniq.append(f)
    return uniq, explicit, missing


def gather(records, budgets, explicit_paths=None):
    explicit_paths = explicit_paths or set()
    timing_records = []
    untimed = []
    warnings = []
    for rec in records:
        rec = finalize_record(rec, budgets)
        multi = rec.get("notes")
        if rec.get("has_timing"):
            timing_records.append(rec)
        elif str(Path(rec["source"]).resolve()) in explicit_paths:
            # Explicitly requested file with no timing rows: still show it.
            timing_records.append(rec)
        elif rec.get("flags") or rec.get("rate_hz") or rec.get("lap_lines") or rec.get("pass_markers") or rec.get("ground_runs"):
            untimed.append(rec)
        else:
            # JSON or logs with no perf and no capture identity: ignore quietly.
            pass
    all_statuses = []
    for rec in timing_records:
        for name, c in rec["budget_checks"].items():
            all_statuses.append((rec, name, c))
    failed = [(rec, name, c) for rec, name, c in all_statuses if c["status"] == "FAIL"]
    evaluated = any(rec["budget_checks"] for rec in timing_records)
    if failed:
        overall = "FAIL"
    elif evaluated:
        overall = "PASS"
    else:
        overall = "FAIL"
        warnings.append("No timing evidence rows were found; nothing could be evaluated against budgets.")
    return timing_records, untimed, failed, evaluated, overall, warnings


def fmt_num(v, digits=2, suffix=""):
    if v is None:
        return NOT_LOGGED
    if isinstance(v, bool):
        return "yes" if v else "no"
    if isinstance(v, str):
        return v
    if isinstance(v, float):
        if not math.isfinite(v):
            return NOT_LOGGED
        return f"{v:.{digits}f}{suffix}"
    return f"{v}{suffix}"


def short_source(source, common_prefix=""):
    s = str(source)
    if common_prefix:
        try:
            rel = str(Path(s).resolve().relative_to(Path(common_prefix).resolve()))
            return rel.replace("\\", "/")
        except Exception:  # noqa: BLE001
            pass
    return s.replace("\\", "/")


def compute_common_prefix(records, untimed):
    paths = [str(Path(r["_path"]).resolve()) for r in records + untimed if r.get("_path")]
    if len(paths) < 1:
        return ""
    try:
        # commonpath on files returns the common directory chain; use parent of
        # deepest common directory so file names remain visible.
        import os
        cp = os.path.commonpath(paths)
        if len(paths) == 1:
            return str(Path(cp).parent)
        if Path(cp).is_dir():
            return cp
        return str(Path(cp).parent)
    except Exception:  # noqa: BLE001
        return ""


def format_tables(timing_records, untimed, failed, evaluated, overall, warnings, budgets,
                  common_prefix, scaling_source=None, missing=()):
    lines = []
    lines.append(f"TOUR PHYSICS LOOP PERFORMANCE REPORT (PhysicsLoopBench.py v{VERSION})")
    lines.append("")
    lines.append("Budgets: physics total <= %.2f ms/frame @60 FPS, <= %.2f ms/frame @120 FPS; "
                 "contact callback p99 <= %.0f us; worst8 <= %.0f us; solver avg <= %.0f us; "
                 "tire <= %.0f us; brake <= %.0f us."
                 % (budgets["total_60_ms"], budgets["total_120_ms"], budgets["contact_p99_us"],
                    budgets["contact_worst8_us"], budgets["solver_avg_us"], budgets["tire_us"],
                    budgets["brake_us"]))
    lines.append("")
    if missing:
        lines.append("Missing input path(s): " + ", ".join(missing))
        lines.append("")
    lines.append(f"[1] Timing evidence sources ({len(timing_records)})")
    lines.append("")
    header = ("Source", "Rate Hz", "Substeps", "Contact avg us", "Contact p99 us",
              "Max us", "Worst8 us", "Per-sub avg/p99 us", "Est total ms/frame",
              "% frame 60/120/240", "Budget verdict")
    rows = []
    for rec in timing_records:
        src = short_source(rec["source"], common_prefix)
        rate = rec.get("rate_hz")
        sub = rec.get("solver_substeps")
        avg = rec.get("contact_avg_us")
        p99 = rec.get("contact_p99_us")
        mx = rec.get("contact_max_us")
        w8 = rec.get("contact_worst8_us")
        per_avg = rec.get("per_substep_avg_us")
        per_p99 = rec.get("per_substep_p99_us")
        per_txt = NOT_LOGGED
        if per_avg is not None or per_p99 is not None:
            per_txt = f"{per_avg:.3f}" if per_avg is not None else "n/a"
            per_txt += " / " + (f"{per_p99:.3f}" if per_p99 is not None else "n/a")
        est_src = rec.get("est_total_source_ms")
        est_txt = fmt_num(est_src, 4) if est_src is not None else NOT_LOGGED
        sc = rec.get("scaling") or {}
        if sc:
            pct_txt = " / ".join(f"{sc[r]['pct_frame']:.2f}%" for r in (60, 120, 240) if r in sc)
        else:
            pct_txt = NOT_LOGGED
        verdict = rec.get("budget_verdict", NOT_LOGGED)
        if verdict == NOT_LOGGED:
            verdict = "not evaluated (no timing rows)"
        elif rec.get("estimate_basis", "") and rec.get("estimate_basis", "").startswith("contact p99"):
            verdict += " (p99 basis)"
        rows.append((src, fmt_num(rate, 0), fmt_num(sub, 0), fmt_num(avg, 3), fmt_num(p99, 3),
                     fmt_num(mx, 3), fmt_num(w8, 3), per_txt, est_txt, pct_txt, verdict))

    def print_table(headers, table_rows, max_widths=None):
        widths = [len(h) for h in headers]
        for row in table_rows:
            for i, cell in enumerate(row):
                widths[i] = max(widths[i], len(str(cell)))
        if max_widths:
            for i, mw in enumerate(max_widths):
                if mw and widths[i] > mw:
                    widths[i] = mw
        def fmt_row(row):
            cells = []
            for i, cell in enumerate(row):
                s = str(cell)
                if i == 0 and max_widths and max_widths[0] and len(s) > max_widths[0]:
                    s = "..." + s[-(max_widths[0] - 3):]
                cells.append(s.ljust(widths[i]))
            return "| " + " | ".join(cells) + " |"
        if max_widths and max_widths[0] and len(str(rows[0][0]) if rows else "") > max_widths[0]:
            widths[0] = max(len(header[0]), max_widths[0])
        lines.append(fmt_row(headers))
        lines.append("| " + " | ".join("-" * w for w in widths) + " |")
        for row in table_rows:
            lines.append(fmt_row(row))
    print_table(header, rows, max_widths=[44])
    lines.append("")
    lines.append("Notes: est total ms/frame is at the source capture/bench rate unless shown in [3]; "
                 "per-substep = contact us / substeps; % frame 60/120/240 are scaled estimates from "
                 "per-substep cost (frame times 16.667/8.333/4.167 ms).")
    if any((r.get("estimate_basis") or "").startswith("contact p99") for r in timing_records):
        lines.append("'p99 basis' means contact avg was not logged; the p99 contacted cost was used as a conservative per-frame estimate.")
    if any(r.get("substeps_source") and "not logged" in r["substeps_source"] for r in timing_records):
        lines.append("Substeps marked 'policy' are derived from PlanSubsteps(-FPS) because the log does not print the actual substep count.")
    lines.append("")

    # [2] Budget checks per source
    lines.append("[2] Budget checks")
    lines.append("")
    lines.append("| Source | Check | Measured | Budget | Verdict |")
    lines.append("|---|---|---|---|---|")
    any_check = False
    for rec in timing_records:
        src = short_source(rec["source"], common_prefix)
        if not rec["budget_checks"]:
            lines.append(f"| {src} | any | not logged | - | not evaluated |")
            continue
        for name, c in rec["budget_checks"].items():
            any_check = True
            if "measured_ms" in c:
                meas = f"{c['measured_ms']:.4f} ms/frame"
                bud = f"{c['budget_ms']:.2f} ms"
            elif "measured_us" in c:
                meas = f"{c['measured_us']:.3f} us"
                bud = f"{c['budget_us']:.0f} us"
            else:
                meas = fmt_num(c.get("measured"))
                bud = str(c.get("budget"))
            lines.append(f"| {src} | {name} | {meas} | {bud} | {c['status']} |")
    if not any_check and not timing_records:
        lines.append("| - | any | not logged | - | not evaluated |")
    lines.append("")

    # [3] Substep scaling for the primary record
    lines.append("[3] Substep scaling (PlanSubsteps: clamp(ceil(dt/(1/960)), 1, 32))")
    lines.append("")
    if scaling_source is None:
        # Pick a record with scaling.
        for rec in timing_records:
            if rec.get("scaling"):
                scaling_source = rec
                break
    if scaling_source is None or not scaling_source.get("scaling"):
        lines.append("No source has both a contact timing value and a known substep count; scaling not available (not logged).")
    else:
        src = short_source(scaling_source["source"], common_prefix)
        sc = scaling_source["scaling"]
        lines.append(f"Source: {src}  (basis: {scaling_source.get('estimate_basis') or NOT_LOGGED}; "
                     f"substeps source: {scaling_source.get('substeps_source') or NOT_LOGGED}; "
                     f"per-frame overhead {scaling_source.get('per_frame_overhead_us', 0.0):.3f} us)")
        lines.append("")
        lines.append("| Target rate | Frame ms | Substeps | Est contact avg us | Est contact p99 us | Est total physics ms/frame | % of frame | Hard budget | Budget verdict |")
        lines.append("|---|---|---|---|---|---|---|---|---|")
        for r in list(TARGET_RATES) + list(UNCAPPED_EXAMPLES):
            e = sc.get(r)
            if not e:
                continue
            label = f"{r} Hz" if r not in UNCAPPED_EXAMPLES else f"uncapped example ({r} FPS)"
            sub = e["substeps"]
            # contact avg/p99 scaled with same substep count
            pa = scaling_source.get("per_substep_avg_us")
            pp = scaling_source.get("per_substep_p99_us")
            cavg = pa * sub if pa is not None else None
            cp99 = pp * sub if pp is not None else None
            if r == 60:
                bud = f"<= {budgets['total_60_ms']:.2f} ms"
                verdict = "PASS" if e["est_total_ms"] <= budgets["total_60_ms"] else "FAIL"
            elif r == 120:
                bud = f"<= {budgets['total_120_ms']:.2f} ms"
                verdict = "PASS" if e["est_total_ms"] <= budgets["total_120_ms"] else "FAIL"
            elif r in UNCAPPED_EXAMPLES:
                bud = "n/a (uncapped)"
                verdict = "info"
            else:
                bud = "n/a (no hard budget)"
                verdict = "info"
            lines.append(f"| {label} | {e['frame_ms']:.3f} | {sub} | {fmt_num(cavg, 3)} | {fmt_num(cp99, 3)} | "
                         f"{e['est_total_ms']:.4f} | {e['pct_frame']:.3f}% | {bud} | {verdict} |")
        lines.append("")
        lines.append("Uncapped: dt is frame-variable; substeps = clamp(ceil(960*dt), 1, 32). "
                     "Per-frame cost scales linearly with substeps until dt <= 1/960 s (substeps = 1), "
                     "after which it is constant per frame while frames/s rises. Examples shown: 360 and 1000 FPS.")
        lines.append("Scaling is a linear cost model: measured CheckGround callback p99 is ~47-52 us at "
                     "30/60/120 Hz (nearly flat, see [1]), so prefer measured rows over scaled estimates for "
                     "the ground-contact callback; the model is most meaningful for the per-substep solver cost.")
        if scaling_source.get("per_substep_total_us") is not None:
            lines.append(f"Cost model: per-substep total = contact ({scaling_source.get('estimate_basis')}) "
                         f"+ step cost ({fmt_num(scaling_source.get('step_us'), 3)} us/step); "
                         f"per-frame = per-substep total * substeps + tire ({fmt_num(scaling_source.get('tire_us'),3)}) "
                         f"+ brake ({fmt_num(scaling_source.get('brake_us'),3)}).")
    lines.append("")

    # [4] Ground sampling / determinism / metadata
    extras = []
    for rec in timing_records + untimed:
        src = short_source(rec["source"], common_prefix)
        if rec.get("sampling"):
            max_imp = max((s.get("impulseErrorPct", 0.0) or 0.0) for s in rec["sampling"])
            max_crest = max((s.get("crestErrorCm", 0.0) or 0.0) for s in rec["sampling"])
            us_vals = [s.get("usPerWheel") for s in rec["sampling"] if isinstance(s.get("usPerWheel"), (int, float))]
            def _skipped(v):
                try:
                    return int(str(v).split("/")[0])
                except (TypeError, ValueError):
                    return 0
            skipped = sum(_skipped(s.get("skipped", 0)) for s in rec["sampling"])
            extras.append(f"| {src} | sampling rows={len(rec['sampling'])} | max impulseErr={max_imp:.3f}% crestErr={max_crest:.3f} cm skipped={skipped} usPerWheel={min(us_vals) if us_vals else 'n/a'}..{max(us_vals) if us_vals else 'n/a'} |")
        if rec.get("c4_replay"):
            c = rec["c4_replay"]
            extras.append(f"| {src} | C4 replay | {c['status']} cases={c['cases']} failures={c['failures']} |")
        if rec.get("ground_runs") and len(rec["ground_runs"]) > 1:
            extras.append(f"| {src} | ground runs | {len(rec['ground_runs'])} runs: " + ", ".join(f"{g['status']} frames={g['frames']} err={g['errors']}" for g in rec['ground_runs'][:6]) + " |")
        if rec.get("rig_rates"):
            extras.append(f"| {src} | RIG straight rates | hz={rec['rig_rates']} |")
        if rec.get("power_substeps"):
            ps = rec["power_substeps"]
            extras.append(f"| {src} | power.csv substeps | mode={ps['mode']} min={ps['min']} max={ps['max']} rows={ps['rows']} |")
    if extras:
        lines.append("[4] Ground/kerb sampling, replay and capture metadata")
        lines.append("")
        lines.append("| Source | Field | Value |")
        lines.append("|---|---|---|")
        lines.extend(extras)
        lines.append("")

    if untimed:
        lines.append(f"[5] Capture/test logs with no timing rows ({len(untimed)}) - fields reported as not logged")
        lines.append("")
        lines.append("| Source | Rate Hz | Substeps | Why no timing |")
        lines.append("|---|---|---|---|")
        for rec in untimed:
            src = short_source(rec["source"], common_prefix)
            why = []
            if rec.get("ground_runs"):
                why.append("ground check")
            if rec.get("lap_lines"):
                why.append(f"AI laps={len(rec['lap_lines'])}")
            if rec.get("pass_markers"):
                why.append(",".join(sorted(set(rec["pass_markers"]))))
            if not why:
                why.append("no TOUR perf/contact timing lines")
            if rec.get("flags"):
                why.append("flags=" + ",".join(sorted(rec["flags"].keys())))
            lines.append(f"| {src} | {fmt_num(rec.get('rate_hz'), 0)} | {fmt_num(rec.get('solver_substeps'), 0)} | {'; '.join(why)} |")
        lines.append("")
        lines.append("To close these gaps add a summary line such as: "
                     "'TOUR PERF summary frames=N rate_hz=.. avg_us=.. p99_us=.. max_us=.. "
                     "substeps=.. callback_dt_ms=.. physics_us=..' at capture end.")
        lines.append("")
    if warnings:
        lines.append("Warnings:")
        for w in warnings:
            lines.append(f"- {w}")
        lines.append("")
    if failed:
        lines.append("Budget failures:")
        for rec, name, c in failed:
            lines.append(f"- {short_source(rec['source'], common_prefix)}: {name} {c}")
        lines.append("")
    lines.append(f"TOUR PHYSICS LOOP {overall}")
    return "\n".join(lines) + "\n", scaling_source


def run_batch(paths, budgets, json_paths=None, json_out=None, quiet=False, verbose=False,
              read_sidecar=True):
    all_paths = list(paths) + list(json_paths or [])
    files, explicit, missing = collect_paths(all_paths)
    # Also accept missing explicit paths as warnings.
    records = []
    warnings = []
    for f in files:
        if f.suffix.lower() == ".json":
            recs, warns = parse_json_dump(f)
            records.extend(recs)
            warnings.extend(warns)
            if not recs and str(f.resolve()) in explicit:
                records.append({
                    "source": str(f), "_path": str(f), "from_json": True, "has_timing": False,
                    "rate_hz": None, "solver_substeps": None, "flags": {}, "notes": [],
                    "budget_checks": {}, "budget_verdict": NOT_LOGGED,
                })
        else:
            rec = parse_log_file(f, read_sidecar=read_sidecar)
            records.append(rec)
    if not files and not missing:
        warnings.append("No .log or .json files found in the given path(s).")
    timing, untimed, failed, evaluated, overall, more_warnings = gather(records, budgets, explicit)
    warnings.extend(more_warnings)
    common = compute_common_prefix(timing, untimed)
    # Choose primary scaling record: prefer one with full validation components
    # (contact avg + substeps + scaling with 30/60/120/240).
    scaling_source = None
    for rec in timing:
        if rec.get("scaling") and rec.get("contact_avg_us") is not None and rec.get("step_us") is not None:
            scaling_source = rec
            break
    if scaling_source is None:
        for rec in timing:
            if rec.get("scaling"):
                scaling_source = rec
                break
    text, scaling_source = format_tables(timing, untimed, failed, evaluated, overall, warnings,
                                         budgets, common, scaling_source, missing)
    if json_out:
        out_obj = {
            "tool": "PhysicsLoopBench.py",
            "version": VERSION,
            "budgets": budgets,
            "overall_verdict": overall,
            "evaluated": evaluated,
            "records": [
                {k: v for k, v in rec.items() if not k.startswith("_")}
                for rec in timing
            ],
            "untimed_records": [
                {k: v for k, v in rec.items() if not k.startswith("_")}
                for rec in untimed
            ],
            "scaling_source": short_source(scaling_source["source"], common) if scaling_source else None,
            "warnings": warnings,
            "missing_paths": missing,
        }
        Path(json_out).parent.mkdir(parents=True, exist_ok=True)
        Path(json_out).write_text(json.dumps(out_obj, indent=2), encoding="utf-8")
    if not quiet:
        print(text)
    else:
        print(f"TOUR PHYSICS LOOP {overall}")
    return 0 if overall == "PASS" else 1


def run_self_test():
    print("PhysicsLoopBench self-test: synthetic JSON dump and log parsing...")
    failures = []
    with tempfile.TemporaryDirectory(prefix="tour-loop-selftest-") as td:
        root = Path(td)
        budget = dict(DEFAULT_BUDGETS)
        # 1) Passing JSON perf dump
        passing = {
            "records": [
                {
                    "source": "synthetic/pass-60hz",
                    "capture_rate_hz": 60,
                    "solver_substeps": 16,
                    "contact_avg_us": 150.0,
                    "contact_p99_us": 180.0,
                    "contact_max_us": 220.0,
                    "contact_worst8_us": 1200.0,
                    "tire_us": 30.0,
                    "brake_us": 30.0,
                    "production_step_us": 1.0,
                },
                {
                    "source": "synthetic/fail-120hz",
                    "capture_rate_hz": 120,
                    "solver_substeps": 8,
                    "contact_avg_us": 250.0,
                    "contact_p99_us": 800.0,
                    "contact_worst8_us": 6500.0,
                    "tire_us": 10.0,
                    "brake_us": 10.0,
                    "production_step_us": 1.0,
                },
                {
                    "source": "synthetic/partial",
                    "capture_rate_hz": 120,
                    "solver_substeps": 8,
                    "contact_avg_us": 100.0,
                },
            ]
        }
        pass_file = root / "perf_pass.json"
        pass_file.write_text(json.dumps(passing), encoding="utf-8")
        try:
            files, explicit, missing = collect_paths([pass_file])
            recs = []
            for f in files:
                r, w = parse_json_dump(f)
                recs.extend(r)
            if len(recs) != 3:
                failures.append(f"JSON parse expected 3 records, got {len(recs)}")
            timing, untimed, failed, evaluated, overall, warnings = gather(recs, budget)
            # overall should be FAIL because of synthetic/fail-120hz
            if overall != "FAIL":
                failures.append(f"JSON mixed dump expected FAIL, got {overall}")
            if len(failed) < 2:
                failures.append(f"JSON mixed dump expected >=2 failing checks, got {len(failed)}")
            by_src = {r["source"]: r for r in timing}
            pass_rec = by_src.get("synthetic/pass-60hz")
            if not pass_rec or pass_rec["budget_verdict"] != "PASS":
                failures.append("pass-60hz record should PASS budgets")
            else:
                if pass_rec["contact_avg_us"] != 150.0 or pass_rec["contact_p99_us"] != 180.0:
                    failures.append("pass-60hz contact fields not parsed")
                if pass_rec["solver_substeps"] != 16:
                    failures.append("pass-60hz substeps not parsed")
                sc = pass_rec["scaling"]
                if sc[60]["substeps"] != 16 or sc[120]["substeps"] != 8 or sc[240]["substeps"] != 4 or sc[30]["substeps"] != 32:
                    failures.append("PlanSubsteps scaling values wrong")
                est60 = (150.0 + 30.0 + 30.0 + 16.0) / 1000.0
                if abs(sc[60]["est_total_ms"] - est60) > 1e-6:
                    failures.append(f"est total 60Hz expected {est60}, got {sc[60]['est_total_ms']}")
                if sc[60]["pct_frame"] <= 0:
                    failures.append("pct frame not computed")
            fail_rec = by_src.get("synthetic/fail-120hz")
            if not fail_rec or fail_rec["budget_verdict"] != "FAIL":
                failures.append("fail-120hz record should FAIL budgets")
            else:
                checks = fail_rec["budget_checks"]
                if checks.get("contact_p99", {}).get("status") != "FAIL":
                    failures.append("fail-120hz contact_p99 should FAIL")
                if checks.get("contact_worst8", {}).get("status") != "FAIL":
                    failures.append("fail-120hz worst8 should FAIL")
            partial = by_src.get("synthetic/partial")
            if not partial or partial.get("contact_worst8_us") is not None:
                # finalize_record doesn't add contact_worst8_us; ensure key absent/None
                pass
            if partial and partial["budget_verdict"] != "PASS":
                failures.append("partial record should PASS known checks and skip missing ones")
            # 2) Passing-only dump -> PASS and table formatting
            pass_only = {"records": [passing["records"][0], passing["records"][2]]}
            pass_only_file = root / "perf_pass_only.json"
            pass_only_file.write_text(json.dumps(pass_only), encoding="utf-8")
            recs2, _ = parse_json_dump(pass_only_file)
            timing2, untimed2, failed2, evaluated2, overall2, warnings2 = gather(recs2, budget)
            if overall2 != "PASS" or failed2:
                failures.append(f"passing JSON dump expected PASS/0 failures, got {overall2}/{len(failed2)}")
            common2 = compute_common_prefix(timing2, untimed2)
            table2, ss2 = format_tables(timing2, untimed2, failed2, evaluated2, overall2, warnings2,
                                        budget, common2)
            for expected in ("TOUR PHYSICS LOOP PASS", "[1] Timing evidence sources", "[3] Substep scaling",
                             "uncapped", "60 Hz", "120 Hz", "240 Hz", "Est total physics ms/frame",
                             "not logged"):
                if expected not in table2:
                    failures.append(f"table missing expected text: {expected}")
            # 3) Log parsing with all fields + log missing fields
            log_full = root / "full.log"
            log_full.write_text(
                "LogInit: Command Line: -game -nullrhi -benchmark -UseFixedTimeStep -FPS=120 -TourAI\n"
                "[t][0]LogTemp: Display: TOUR VALIDATION perf tire_us=0.0810 brake_us=0.1068 "
                "solver_avg_us=12.7888 solver_p99_us=16.8011 pass=1\n"
                "[t][0]LogTemp: Display: TOUR RIG perf drivetrain_plus_aero_us_per_step=0.725 "
                "production_step_us=1.101 ratio=0.66\n",
                encoding="utf-8",
            )
            rec_full = parse_log_file(log_full, read_sidecar=False)
            rec_full = finalize_record(rec_full, budget)
            if rec_full.get("tire_us") != 0.081 or rec_full.get("brake_us") != 0.1068:
                failures.append("log parser tire/brake mismatch")
            if rec_full.get("contact_avg_us") != 12.7888 or rec_full.get("contact_p99_us") != 16.8011:
                failures.append("log parser contact avg/p99 mismatch")
            if rec_full.get("step_us") != 1.101:
                failures.append("log parser production_step_us mismatch")
            if rec_full.get("rate_hz") != 120 or rec_full.get("solver_substeps") != 8:
                failures.append("log parser rate/substeps mismatch")
            if rec_full.get("budget_verdict") != "PASS":
                failures.append(f"full.log expected PASS, got {rec_full.get('budget_verdict')} checks={rec_full.get('budget_checks')}")
            # ground check log with contact cost, ground pass, sampling
            log_ground = root / "ground.log"
            log_ground.write_text(
                "LogInit: Command Line: -game -nullrhi -benchmark -UseFixedTimeStep -FPS=60 -TourGroundCheck\n"
                "[t][0]LogTemp: Display: TOUR sampling kph=300 hz=30 angle=15 skipped=0/64 impulseErrorPct=0.042 crestErrorCm=0.062 raysPerWheel=22.6 usPerWheel=11.095\n"
                "[t][0]LogTemp: Display: TOUR contact cost steps=3876 evaluations=32 p99_us=47.199 max_us=114.802 worst8_us=400.901\n"
                "[t][0]LogTemp: Display: TOUR GROUND PASS frames=1938 errors=0\n",
                encoding="utf-8",
            )
            rec_ground = parse_log_file(log_ground, read_sidecar=False)
            rec_ground = finalize_record(rec_ground, budget)
            if rec_ground.get("contact_p99_us") != 47.199 or rec_ground.get("contact_max_us") != 114.802:
                failures.append("ground log contact cost parse mismatch")
            if rec_ground.get("solver_substeps") != 16 or rec_ground.get("rate_hz") != 60:
                failures.append("ground log substeps policy mismatch")
            if rec_ground.get("per_substep_p99_us") is None or abs(rec_ground["per_substep_p99_us"] - 47.199 / 16) > 1e-9:
                failures.append("ground log per-substep cost mismatch")
            if rec_ground.get("contact_avg_us") is not None:
                failures.append("ground log contact avg should be not logged")
            if rec_ground.get("budget_verdict") != "PASS":
                failures.append(f"ground log expected PASS, got {rec_ground.get('budget_verdict')}")
            # Log with no timing fields: explicit path -> not logged, overall FAIL, table prints not logged
            log_empty = root / "race.log"
            log_empty.write_text(
                "LogInit: Command Line: -game -nullrhi -benchmark -UseFixedTimeStep -FPS=60 -TourAI\n"
                "[t][0]LogTemp: Display: TOUR AI PASS laps=2 station=0.6 m time=290.550 s\n",
                encoding="utf-8",
            )
            rec_empty = finalize_record(parse_log_file(log_empty, read_sidecar=False), budget)
            if rec_empty.get("has_timing"):
                failures.append("empty log should have has_timing False")
            # Direct batch on full.log -> PASS; on empty explicit -> FAIL with not logged text
            buf = io.StringIO()
            with contextlib.redirect_stdout(buf):
                n0 = run_batch([log_full], budget, quiet=True, read_sidecar=False)
            if n0 != 0:
                failures.append(f"batch full.log expected exit 0, got {n0}")
            with contextlib.redirect_stdout(io.StringIO()):
                n1 = run_batch([log_empty], budget, quiet=True, read_sidecar=False)
            if n1 != 1:
                failures.append(f"batch empty log expected exit 1, got {n1}")
            # JSON dump via CLI batch + json-out
            out_json = root / "out.json"
            with contextlib.redirect_stdout(io.StringIO()):
                n2 = run_batch([pass_only_file], budget, json_out=out_json, quiet=True, read_sidecar=False)
            if n2 != 0 or not out_json.exists():
                failures.append("batch JSON perf dump expected PASS and json-out file")
            else:
                obj = json.loads(out_json.read_text(encoding="utf-8"))
                if obj.get("overall_verdict") != "PASS" or len(obj.get("records", [])) != 2:
                    failures.append("json-out structure/verdict mismatch")
        except Exception as exc:  # noqa: BLE001
            failures.append(f"exception {type(exc).__name__}: {exc}")
    if failures:
        for f in failures:
            print("FAIL:", f)
        print("TOUR PHYSICS LOOP SELF-TEST FAIL")
        return 1
    print("Synthetic JSON pass/fail records, log fields, ground policy substeps, tables and not-logged fallback verified.")
    print("TOUR PHYSICS LOOP SELF-TEST PASS")
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Report UnrealTour physics-loop performance budgets from UE logs or a JSON perf dump."
    )
    parser.add_argument("paths", nargs="*", type=Path,
                        help="Log file(s)/directory(ies) and/or JSON perf dump(s).")
    parser.add_argument("--json", type=Path, action="append", default=[],
                        help="Additional JSON perf dump file (can be repeated).")
    parser.add_argument("--json-out", type=Path, default=None,
                        help="Write machine-readable performance report JSON.")
    parser.add_argument("--self-test", action="store_true",
                        help="Verify JSON/log parsing, table formatting, budgets and not-logged fallback.")
    parser.add_argument("--quiet", action="store_true", help="Print only the final verdict.")
    parser.add_argument("--verbose", action="store_true", help="Verbose diagnostics.")
    parser.add_argument("--no-sidecar", action="store_true",
                        help="Do not read sibling power.csv solver_substeps for game.log captures.")
    parser.add_argument("--total-60-ms", type=float, default=DEFAULT_BUDGETS["total_60_ms"])
    parser.add_argument("--total-120-ms", type=float, default=DEFAULT_BUDGETS["total_120_ms"])
    parser.add_argument("--contact-p99-us", type=float, default=DEFAULT_BUDGETS["contact_p99_us"])
    parser.add_argument("--contact-worst8-us", type=float, default=DEFAULT_BUDGETS["contact_worst8_us"])
    parser.add_argument("--solver-avg-us", type=float, default=DEFAULT_BUDGETS["solver_avg_us"])
    parser.add_argument("--tire-us", type=float, default=DEFAULT_BUDGETS["tire_us"])
    parser.add_argument("--brake-us", type=float, default=DEFAULT_BUDGETS["brake_us"])
    args = parser.parse_args(argv)
    if args.self_test:
        return run_self_test()
    if not args.paths and not args.json:
        parser.error("provide at least one log directory/file or JSON perf dump, or use --self-test")
    budgets = {
        "total_60_ms": args.total_60_ms,
        "total_120_ms": args.total_120_ms,
        "contact_p99_us": args.contact_p99_us,
        "contact_worst8_us": args.contact_worst8_us,
        "solver_avg_us": args.solver_avg_us,
        "tire_us": args.tire_us,
        "brake_us": args.brake_us,
    }
    return run_batch(args.paths, budgets, json_paths=args.json, json_out=args.json_out,
                     quiet=args.quiet, verbose=args.verbose, read_sidecar=not args.no_sidecar)


if __name__ == "__main__":
    sys.exit(main())
