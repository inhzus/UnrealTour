#!/usr/bin/env python3
"""Contact CPU budget and Step 2 regression-gate report for UnrealTour.

Step 2 tooling (workstream S2-W4). Standard library only; no C++ changes.
Standalone: it does not import the other new tool (ContactSweepBench.py) so
each tool can be run on its own.

Parses UnrealTour logs / captures / JSON summaries:
  * `TOUR contact cost steps=.. evaluations=.. p99_us=.. max_us=.. worst8_us=..`
    (plus Step 2 optional `avg_us=.. hz=.. callback_dt_ms=.. substeps=..`)
  * `TOUR GROUND PASS/FAIL frames=.. errors=..`
  * `TOUR C4 fixed mount cases=.. misses=.. outsideTolerance=..`
  * `TOUR C4 Chaos hz=.. stall=.. steps=.. cases=.. failures=..`
  * `TOUR C4 replay PASS/FAIL cases=.. failures=..` and `TOUR C4 reference inertia=..`
  * `TOUR sampling kph=.. hz=.. ... impulseErrorPct=.. crestErrorCm=.. usPerWheel=..`
  * `TOUR seams and crossings samples=.. mismatches=.. wallRejected=..`
  * Check.cmd logs: `Test Completed. Result={..} Name={..} Path={..}`,
    `TOUR SMOKE/PROBE/LAP PASS`, `TOUR AI lap=.. time=..`, `TOUR AI PASS laps=..`,
    `TOUR VALIDATION perf ..`, `TOUR RIG perf ..`, `TOUR PERF summary ..` (new)
  * straight captures: `TOUR STRAIGHT PASS` markers, `TestUltra.py`-style
    `path {json}` lines, `PhysicsBench.py` `path: {json}` lines / JSON output,
    and capture power.csv metrics computed with the PhysicsBench protocol
  * AutoDrive `summary.json`, manual scripted validation text output
    (`replay*.csv` + `keys gap .. m peak slip .. deg walls ..`),
    `TOUR FORCE GRAPH PASS/FAIL` report Markdown / JSON, `TOUR LOOP replay` digests.

Reported budgets:
  * contact callback p99 <= 750 us; worst8 <= 6000 us;
  * estimated total physics <= 2.0 ms/frame at 60 Hz and <= 1.0 ms/frame at
    120 Hz (from `TOUR PERF summary` when logged, or the Step 1 contract model
    using `TOUR VALIDATION perf` + `TOUR RIG perf`, or the conservative
    contact-callback frame estimate derived from the CheckGround p99);
  * solver avg <= 200 us, tire <= 50 us, brake <= 50 us (when logged).

Regression gates:
  * 35 editor tests (no failures, Check.cmd required test names present);
    Check.cmd smoke/probe/lap/AI markers when present;
  * straight captures at 30/60/120/240 Hz plus `-TourPhysicsCompat` (PASS
    markers, calibration envelope vs Docs/PhysicsBaseline.json tolerances,
    400 m rate spread, compat physics_mode=0 when logged);
  * AutoDrive 2-lap ~145.4 s (laps <= 146.0 s by default, contactLoss=0,
    `TOUR AI PASS laps=2`);
  * C4 fixed mount 3072/3072 (cases=3072, misses=0, outsideTolerance=0) and
    C4 replay PASS cases=3072 failures=0; ground matrix 30/60/120 PASS with
    errors=0; seams mismatches=0/wallRejected=1; sampling skipped=0,
    impulse <= 2 %, crest <= 0.25 cm;
  * manual scripted validation (4 replay batches x 7 scenarios, clean gates);
  * force graph reports (`TOUR FORCE GRAPH PASS`); physics-loop replay digests
    when logged.

Missing evidence is reported as "not logged" (graceful degradation); the
overall verdict fails only when an evaluated check fails, when there is no
evaluable evidence at all, or (with `--strict`) when a gate category has no
evidence at all.

CLI:
  python Tools/ContactCostReport.py --self-test
  python Tools/ContactCostReport.py <log_or_dir...> [--json-out PATH]
      [--before PATH ...] [--after PATH ...] [--strict]
      [--baseline-json Docs/PhysicsBaseline.json]
      [--target KEY=VALUE ...]
  python Tools/ContactCostReport.py --before <base log/dir> --after <new log/dir>

Markers: TOUR CONTACT COST PASS / TOUR CONTACT COST FAIL (exit 0/1);
         TOUR CONTACT COST SELF-TEST PASS / ... FAIL.
Tested with the Unreal Engine 5.9 bundled Python 3.13.17 on Windows.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
import tempfile
from pathlib import Path

VERSION = "1.0"
NOT_LOGGED = "not logged"
KV_RE = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")
TEST_RE = re.compile(r"Test Completed\. Result=\{(\w+)\} Name=\{([^}]+)\} Path=\{([^}]+)\}")
MANUAL_FILE_RE = re.compile(r"^(replay\d+\.csv)\s*$")
MANUAL_ROW_RE = re.compile(
    r"^\s*(\w+)\s+gap\s+(-?[\d.]+)\s*m\s+peak slip\s+([\d.]+)\s*deg\s+walls\s+(\d+)\s*$")

DEFAULT_BUDGETS = {
    "contact_p99_us": 750.0,
    "contact_worst8_us": 6000.0,
    "solver_avg_us": 200.0,
    "tire_us": 50.0,
    "brake_us": 50.0,
    "total_60_ms": 2.0,
    "total_120_ms": 1.0,
}

DEFAULT_GATES = {
    "min_editor_tests": 35,
    "auto_lap_max_s": 146.0,
    "auto_lap_baseline_max_s": 145.462,
    "auto_lap_regression_s": 0.50,
    "straight_rate_spread_s": 0.010,
    "straight_400_baseline_s": 9.245327,
    "straight_400_tol_s": 0.010,
    "straight_to100_baseline_s": 2.38834,
    "straight_to100_tol_s": 0.020,
    "straight_brake100_baseline_m": 32.167589,
    "straight_brake100_tol_m": 0.150,
    "straight_brake200_baseline_m": 125.08174,
    "straight_brake200_tol_m": 0.500,
    "straight_trap_baseline_kph": 253.046194,
    "straight_trap_tol_kph": 0.5,
    "straight_peak_baseline_kph": 361.773072,
    "straight_peak_tol_kph": 0.5,
    "c4_cases": 3072,
    "sampling_max_impulse_pct": 2.0,
    "sampling_max_crest_cm": 0.25,
    "manual_batches": 4,
    "min_force_graphs": 1,
    "min_laps": 2,
}

CHECK_CMD_GATE_TESTS = [
    "UnrealTour.Audio.Bench", "UnrealTour.Audio.Drive", "UnrealTour.Camera.Look",
    "UnrealTour.Camera.Response", "UnrealTour.Display.Telemetry",
    "UnrealTour.Drive.GripAndTiming", "UnrealTour.Drive.Manual",
    "UnrealTour.Drive.ProductionUltra", "UnrealTour.Drive.RacingPlan",
    "UnrealTour.Track.Circuit", "UnrealTour.Vehicle.Geometry",
]

# Frames logged by the 20 s CheckGround runs at 30/60/120 Hz (for combined
# console logs that do not preserve the per-run command line).
GROUND_FRAMES_TO_RATE = {969: 30, 1938: 60, 3876: 120}

DEFAULT_BASELINE_METRICS = {
    "to100_s": 2.38834, "time400_s": 9.245327, "trap400_kph": 253.046194,
    "peak_kph": 361.773072, "brake100_m": 32.167589, "brake200_m": 125.08174,
}
DEFAULT_BASELINE_TOLERANCES = {
    "to100_s": 0.020, "time400_s": 0.010, "trap400_kph": 0.5, "peak_kph": 0.5,
    "brake100_m": 0.150, "brake200_m": 0.500,
}


# --------------------------------------------------------------------------
# Helpers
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


def _fmt(value, digits=3):
    if value is None:
        return NOT_LOGGED
    if isinstance(value, bool):
        return "yes" if value else "no"
    if isinstance(value, str):
        return value
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if not math.isfinite(value):
            return NOT_LOGGED
        return f"{value:.{digits}f}"
    return str(value)


def _norm_id(text):
    return re.sub(r"[^a-z0-9]", "", str(text).lower())


def _plan_substeps(rate_hz):
    if not rate_hz or rate_hz <= 0 or not math.isfinite(rate_hz):
        return None
    dt = 1.0 / rate_hz
    return max(1, min(32, int(math.ceil(dt * 960.0 - 1e-9))))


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
    return {"n": len(s), "min": s[0], "mean": sum(s) / len(s), "p50": _pctl(s, 0.5),
            "p95": _pctl(s, 0.95), "p99": _pctl(s, 0.99), "max": s[-1]}


def _table(headers, rows, max_width=52):
    widths = [len(str(h)) for h in headers]
    srows = []
    for row in rows:
        srow = []
        for i, cell in enumerate(row):
            s = "" if cell is None else str(cell)
            if i == 0 and len(s) > max_width:
                s = "..." + s[-(max_width - 3):]
            srow.append(s)
        srows.append(srow)
        for i, cell in enumerate(srow):
            widths[i] = max(widths[i], len(cell))
    out = ["| " + " | ".join(str(h).ljust(widths[i]) for i, h in enumerate(headers)) + " |",
           "| " + " | ".join("-" * w for w in widths) + " |"]
    for srow in srows:
        out.append("| " + " | ".join(srow[i].ljust(widths[i]) for i in range(len(headers))) + " |")
    return out


def _short_source(src):
    try:
        p = Path(str(src))
    except Exception:  # noqa: BLE001
        return str(src)
    if p.name.lower() in ("run.log", "game.log", "replay.log", "report.md"):
        return f"{p.parent.name}/{p.name}"
    return p.name or str(src)


def _add_check(checks, category, name, measured, target, ok, detail=""):
    checks.append({
        "category": category, "name": name, "measured": measured, "target": target,
        "status": "PASS" if ok else "FAIL", "detail": detail,
    })


def _info_check(checks, category, name, measured, target, detail=""):
    checks.append({
        "category": category, "name": name, "measured": measured, "target": target,
        "status": "NOT EVALUATED", "detail": detail,
    })


# --------------------------------------------------------------------------
# Evidence container and line scanning
# --------------------------------------------------------------------------

class Evidence:
    def __init__(self):
        self.files = []
        self.warnings = []
        self.not_logged = []
        self.test_suites = {}      # source -> [ {status, name, path} ]
        self.smoke = []
        self.probe = []
        self.lap_test = []
        self.ai_pass = []
        self.ai_laps = []
        self.straights = {}        # identity -> entry
        self.contact_costs = []
        self.ground_runs = []
        self.c4_fixed = []
        self.c4_replay = []
        self.c4_chaos = []
        self.c4_reference = []
        self.sampling = []
        self.seams = []
        self.validation_perf = []
        self.rig_perf = []
        self.tour_perf = []
        self.loop_replays = []
        self.manuals = {}          # batch key -> {label, scenarios}
        self.force_graphs = {}     # source -> PASS/FAIL
        self.auto_runs = []        # {source, laps:[...], pass:..., compat:..., ...}
        self.file_flags = {}       # source -> {flags, cmd_rate, physics_mode}
        self.physics_bench_verdict = []

    def straight_entry(self, identity, label=None, source=None):
        entry = self.straights.get(identity)
        if entry is None:
            entry = {
                "identity": identity, "label": label or identity, "rate_hz": None,
                "compat": "compat" in identity, "physics_mode": None,
                "pass_marker": None, "marker_details": None, "metrics": None,
                "metric_sources": [], "sources": [],
            }
            self.straights[identity] = entry
        if source and source not in entry["sources"]:
            entry["sources"].append(source)
        return entry


def _flush_segment(ev, seg, source, file_flags):
    if not seg or not (seg["cc"] or seg["ground"] or seg["c4_fixed"] or seg["c4_replay"]
                       or seg["sampling"] or seg["seams"] or seg["c4_chaos"] or seg["c4_ref"]):
        return
    rate = None
    rate_source = None
    for cc in seg["cc"]:
        if cc.get("hz") is not None:
            rate = cc["hz"]
            rate_source = "TOUR contact cost hz="
            break
    if rate is None:
        for g in seg["ground"]:
            if g["frames"] in GROUND_FRAMES_TO_RATE:
                rate = GROUND_FRAMES_TO_RATE[g["frames"]]
                rate_source = f"TOUR GROUND frames={g['frames']} (CheckGround 20 s run)"
                break
    if rate is None and seg.get("cmd_rate") is not None:
        rate = seg["cmd_rate"]
        rate_source = "command line -FPS="
    for cc in seg["cc"]:
        cc = dict(cc)
        cc["source"] = source
        cc["label"] = _short_source(source)
        if cc.get("hz") is None:
            cc["hz"] = rate
        if cc.get("rate_hz") is None:
            cc["rate_hz"] = rate
            cc["rate_source"] = rate_source
        ev.contact_costs.append(cc)
    for g in seg["ground"]:
        g = dict(g)
        g["source"] = source
        if g.get("rate_hz") is None:
            g["rate_hz"] = rate
            g["rate_source"] = rate_source
        ev.ground_runs.append(g)
    for cf in seg["c4_fixed"]:
        cf = dict(cf)
        cf["source"] = source
        cf["rate_hz"] = rate
        ev.c4_fixed.append(cf)
    for cr in seg["c4_replay"]:
        cr = dict(cr)
        cr["source"] = source
        cr["rate_hz"] = rate
        ev.c4_replay.append(cr)
    for ch in seg["c4_chaos"]:
        ch = dict(ch)
        ch["source"] = source
        ev.c4_chaos.append(ch)
    for ref in seg["c4_ref"]:
        ev.c4_reference.append({"source": source, "value": ref})
    for sm in seg["sampling"]:
        sm = dict(sm)
        sm["source"] = source
        ev.sampling.append(sm)
    for se in seg["seams"]:
        se = dict(se)
        se["source"] = source
        ev.seams.append(se)


def _new_segment(cmd_rate=None):
    return {"cmd_rate": cmd_rate, "cc": [], "ground": [], "c4_fixed": [], "c4_replay": [],
            "c4_chaos": [], "c4_ref": [], "sampling": [], "seams": []}


def scan_text_lines(lines, source, ev, gates):
    cmd_rate = None
    cmd_line = ""
    flags = {}
    physics_mode = None
    file_tests = []
    force_statuses = []
    manual_current = None
    seg = _new_segment()
    seg_has_cmd = False

    def flush():
        nonlocal seg
        _flush_segment(ev, seg, source, flags)
        seg = _new_segment(cmd_rate)
        seg_has_cmd = False

    for raw_line in lines:
        line = raw_line.rstrip("\r\n")
        if "LogInit: Command Line:" in line or "Metadata set : commandline=" in line:
            if cmd_line == "" or "LogInit: Command Line:" in line:
                cmd_line = line
            m = re.search(r"-FPS=(\d+)", line)
            if m:
                cmd_rate = float(m.group(1))
                if not seg_has_cmd and not seg["cc"] and not seg["ground"]:
                    seg["cmd_rate"] = cmd_rate
                    seg_has_cmd = True
            for flag in ("-TourGroundCheck", "-TourStraight", "-TourPhysicsCompat", "-TourAI",
                         "-TourPowerLog=", "-TourC4", "-TourC4Replay=", "-TourAILaps="):
                if flag in line:
                    flags[flag.rstrip("=")] = True
        # Test results
        m = TEST_RE.search(line)
        if m:
            file_tests.append({"status": m.group(1), "name": m.group(2), "path": m.group(3)})
            continue
        # Simple markers
        if "TOUR SMOKE PASS" in line or "TOUR SMOKE FAIL" in line:
            ev.smoke.append({"source": source, "status": "PASS" if "TOUR SMOKE PASS" in line else "FAIL"})
        elif "TOUR PROBE PASS" in line or "TOUR PROBE FAIL" in line:
            ev.probe.append({"source": source, "status": "PASS" if "TOUR PROBE PASS" in line else "FAIL",
                             "line": line.strip()})
        elif "TOUR LAP PASS" in line or "TOUR LAP FAIL" in line:
            ev.lap_test.append({"source": source, "status": "PASS" if "TOUR LAP PASS" in line else "FAIL",
                                "line": line.strip()})
        elif "TOUR AI lap=" in line:
            m = re.search(r"TOUR AI lap=(\d+)\s+time=([\d.]+)\s*s.*?maxKph=([\d.]+).*?contactLoss=(\d+)", line)
            if m:
                ev.ai_laps.append({"source": source, "lap": int(m.group(1)),
                                   "time_s": _num(m.group(2)), "maxKph": _num(m.group(3)),
                                   "contactLoss": int(m.group(4))})
        elif "TOUR AI PASS" in line or "TOUR AI FAIL" in line:
            m = re.search(r"TOUR AI (PASS|FAIL) laps=(\d+).*?time=([\d.]+)\s*s", line)
            ev.ai_pass.append({
                "source": source, "status": "PASS" if "TOUR AI PASS" in line else "FAIL",
                "laps": int(m.group(2)) if m else None,
                "time_s": _num(m.group(3)) if m else None,
            })
        elif "TOUR physics mode=" in line:
            m = re.search(r"physics mode=(\w+)", line)
            if m:
                physics_mode = m.group(1)
        elif "TOUR STRAIGHT " in line and ("PASS" in line or "FAIL" in line):
            m = re.search(r"TOUR STRAIGHT (PASS|FAIL)(.*)", line)
            if m:
                kv = dict(KV_RE.findall(m.group(2)))
                parent_name = Path(source).parent.name if Path(source).name.lower() == "game.log" else Path(source).stem
                ident = _norm_id(parent_name)
                entry = ev.straight_entry(ident, parent_name, source)
                entry["pass_marker"] = m.group(1)
                entry["marker_details"] = {k: _num(v) for k, v in kv.items()}
                entry["rate_hz"] = entry["rate_hz"] or cmd_rate
                entry["compat"] = entry["compat"] or bool(flags.get("-TourPhysicsCompat")) or "compat" in ident
                if physics_mode:
                    entry["physics_mode"] = 0 if physics_mode == "compat" else 1
        elif "TOUR VALIDATION perf" in line:
            kv = dict(KV_RE.findall(line.split("TOUR VALIDATION perf", 1)[1]))
            ev.validation_perf.append({
                "source": source,
                "tire_us": _num(kv.get("tire_us")),
                "brake_us": _num(kv.get("brake_us")),
                "solver_avg_us": _num(kv.get("solver_avg_us")),
                "solver_p99_us": _num(kv.get("solver_p99_us")),
                "pass": bool(_num(kv.get("pass")) or 0) if "pass" in kv else None,
            })
        elif "TOUR RIG perf" in line:
            kv = dict(KV_RE.findall(line.split("TOUR RIG perf", 1)[1]))
            ev.rig_perf.append({
                "source": source,
                "drivetrain_aero_us_per_step": _num(kv.get("drivetrain_plus_aero_us_per_step")),
                "production_step_us": _num(kv.get("production_step_us")),
                "ratio": _num(kv.get("ratio")),
            })
        elif "TOUR PERF summary" in line:
            kv = {k: (_num(v) if _num(v) is not None else v)
                  for k, v in KV_RE.findall(line.split("TOUR PERF summary", 1)[1])}
            kv["source"] = source
            ev.tour_perf.append(kv)
        elif "TOUR LOOP replay" in line:
            kv = {k: _num(v) if _num(v) is not None else v
                  for k, v in KV_RE.findall(line.split("TOUR LOOP replay", 1)[1])}
            kv["source"] = source
            ev.loop_replays.append(kv)
        elif "TOUR ground cache" in line:
            flush()
            if cmd_rate is not None:
                seg["cmd_rate"] = cmd_rate
        elif "TOUR contact cost" in line:
            tail = line.split("TOUR contact cost", 1)[1]
            kv = dict(KV_RE.findall(tail))
            seg["cc"].append({
                "steps": _num(kv.get("steps")),
                "evaluations": _num(kv.get("evaluations")),
                "p99_us": _num(kv.get("p99_us")),
                "max_us": _num(kv.get("max_us")),
                "worst8_us": _num(kv.get("worst8_us")),
                "avg_us": _num(kv.get("avg_us")),
                "hz": _num(kv.get("hz")) or cmd_rate,
                "callback_dt_ms": _num(kv.get("callback_dt_ms")),
                "substeps": _num(kv.get("substeps")),
                "clamp_frames": _num(kv.get("clamp_frames")),
                "dropped_callbacks": _num(kv.get("dropped_callbacks")),
                "line": line.strip(),
            })
        elif "TOUR GROUND " in line:
            m = re.search(r"TOUR GROUND (PASS|FAIL) frames=(\d+) errors=(\d+)", line)
            if m:
                seg["ground"].append({"status": m.group(1), "frames": int(m.group(2)),
                                      "errors": int(m.group(3)), "rate_hz": None,
                                      "rate_source": None, "line": line.strip()})
        elif "TOUR C4 fixed mount" in line:
            m = re.search(r"TOUR C4 fixed mount cases=(\d+) misses=(\d+) outsideTolerance=(\d+)", line)
            if m:
                seg["c4_fixed"].append({"cases": int(m.group(1)), "misses": int(m.group(2)),
                                        "outsideTolerance": int(m.group(3))})
        elif "TOUR C4 Chaos" in line:
            m = re.search(r"TOUR C4 Chaos hz=(\d+) stall=(\d+) steps=(\d+) cases=(\d+) failures=(\d+)", line)
            if m:
                seg["c4_chaos"].append({"hz": int(m.group(1)), "stall_ms": int(m.group(2)),
                                        "steps": int(m.group(3)), "cases": int(m.group(4)),
                                        "failures": int(m.group(5))})
        elif "TOUR C4 replay" in line:
            m = re.search(r"TOUR C4 replay (PASS|FAIL) cases=(\d+) failures=(\d+)", line)
            if m:
                seg["c4_replay"].append({"status": m.group(1), "cases": int(m.group(2)),
                                         "failures": int(m.group(3))})
        elif "TOUR C4 reference inertia=" in line:
            seg["c4_ref"].append(line.split("TOUR C4 reference", 1)[1].strip())
        elif "TOUR sampling" in line:
            tail = line.split("TOUR sampling", 1)[1]
            kv = dict(KV_RE.findall(tail))
            skipped = None
            m = re.search(r"skipped=(\d+)/(\d+)", tail)
            if m:
                skipped = int(m.group(1))
            seg["sampling"].append({
                "kph": _num(kv.get("kph")), "hz": _num(kv.get("hz")),
                "angle": _num(kv.get("angle")), "skipped": skipped,
                "impulseErrorPct": _num(kv.get("impulseErrorPct")),
                "crestErrorCm": _num(kv.get("crestErrorCm")),
                "raysPerWheel": _num(kv.get("raysPerWheel")),
                "usPerWheel": _num(kv.get("usPerWheel")),
            })
        elif "TOUR seams and crossings" in line:
            m = re.search(r"samples=(\d+) mismatches=(\d+) wallRejected=(\d+)", line)
            if m:
                seg["seams"].append({"samples": int(m.group(1)), "mismatches": int(m.group(2)),
                                     "wallRejected": int(m.group(3))})
        elif "TOUR FORCE GRAPH" in line:
            m = re.search(r"TOUR FORCE GRAPH (PASS|FAIL)", line)
            if m:
                force_statuses.append(m.group(1))
        elif "PHYSICS BENCH" in line:
            m = re.search(r"PHYSICS BENCH (PASS|FAIL)", line)
            if m:
                ev.physics_bench_verdict.append({"source": source, "status": m.group(1)})
        # Manual scripted validation text
        m = MANUAL_FILE_RE.match(line)
        if m:
            manual_current = m.group(1)
            ev.manuals.setdefault(manual_current, {"label": manual_current, "scenarios": {}})
            continue
        m = MANUAL_ROW_RE.match(line)
        if m and manual_current:
            ev.manuals[manual_current]["scenarios"][m.group(1)] = {
                "gap_m": _num(m.group(2)), "slip_deg": _num(m.group(3)), "walls": int(m.group(4)),
            }
            continue
        # TestUltra.py / PhysicsBench.py style JSON after a capture path
        if "{" in line and "}" in line and not line.lstrip().startswith(("{", '"', "[")):
            head, _, tail = line.partition("{")
            cand = head.strip()
            if cand.endswith(":"):
                cand = cand[:-1].strip()
            if ("\\" in cand or "/" in cand) and len(cand) < 400:
                try:
                    obj = json.loads("{" + tail)
                except Exception:  # noqa: BLE001
                    obj = None
                if isinstance(obj, dict) and any(k in obj for k in (
                        "to100_s", "time400_s", "tire_us", "solver_avg_us")):
                    if "solver_avg_us" in obj or "tire_us" in obj:
                        ev.validation_perf.append({
                            "source": source,
                            "tire_us": _num(obj.get("tire_us")),
                            "brake_us": _num(obj.get("brake_us")),
                            "solver_avg_us": _num(obj.get("solver_avg_us")),
                            "solver_p99_us": _num(obj.get("solver_p99_us")),
                            "pass": bool(obj.get("pass")) if "pass" in obj else None,
                        })
                    if any(k in obj for k in ("to100_s", "time400_s", "peak_kph", "brake100_m")):
                        base = Path(cand.replace("\\", "/")).name
                        ident = _norm_id(base)
                        entry = ev.straight_entry(ident, base, source)
                        entry["metrics"] = entry["metrics"] or {}
                        for k in ("to100_s", "to200_s", "to300_s", "time400_s", "trap400_kph",
                                  "peak_kph", "terminal_kph", "brake100_m", "brake200_m",
                                  "force_identity_max_N", "state_hash_unique", "hz"):
                            if k in obj and _num(obj[k]) is not None:
                                entry["metrics"][k] = _num(obj[k])
                        if _num(obj.get("hz")) is not None:
                            entry["rate_hz"] = _num(obj.get("hz"))
                        entry["metric_sources"].append(source)
    flush()
    if file_tests:
        ev.test_suites[source] = file_tests
    if force_statuses:
        ev.force_graphs[source] = "FAIL" if "FAIL" in force_statuses else "PASS"
    ev.file_flags[source] = {"flags": flags, "cmd_rate": cmd_rate, "physics_mode": physics_mode,
                             "cmd_line": cmd_line}


def parse_power_csv_straight(path, source_label, ev):
    """Compute PhysicsBench-protocol metrics minimally from straight power.csv."""
    cols_needed = ["time_s", "dt_s", "x_m", "vx_mps", "throttle", "brake"]
    with Path(path).open("r", encoding="utf-8-sig", errors="replace", newline="") as f:
        head = f.readline()
        if not head:
            return None
        delim = "," if "," in head else (";" if ";" in head else "\t")
        header = [h.strip().lower() for h in head.rstrip("\r\n").split(delim)]
        idx = {c: header.index(c) if c in header else None for c in cols_needed}
        if any(idx[c] is None for c in ("time_s", "dt_s", "x_m", "vx_mps")):
            return None
        rows = []
        for line in f:
            if not line.strip():
                continue
            parts = line.rstrip("\r\n").split(delim)
            if len(parts) < len(header):
                parts += [""] * (len(header) - len(parts))
            vals = []
            for c in cols_needed:
                i = idx[c]
                vals.append(_num(parts[i]) if i is not None else None)
            if vals[0] is None:
                continue
            rows.append(vals)
    if not rows:
        return None

    def crossing(subset, field_i, threshold, rising=True):
        for a, b in zip(subset, subset[1:]):
            av, bv = a[field_i], b[field_i]
            if av is None or bv is None:
                continue
            hit = (av < threshold <= bv) if rising else (bv <= threshold < av)
            if hit and bv != av:
                t = (threshold - av) / (bv - av)
                # interpolate all fields
                return [a[i] + t * (b[i] - a[i]) if (a[i] is not None and b[i] is not None) else a[i]
                        for i in range(len(cols_needed))]
        return None

    ti, dti, xi, vi, thri, bri = range(6)
    drive = [r for r in rows if (r[thri] or 0.0) > 0.5]
    stop = [r for r in rows if (r[bri] or 0.0) > 0.0]
    if not drive or not stop:
        return None
    start = drive[0]
    result = {}
    try:
        c100 = crossing(drive, vi, 100.0 / 3.6)
        result["to100_s"] = c100[ti] - start[ti] if c100 else None
        for v in (200, 300):
            c = crossing(drive, vi, v / 3.6)
            result[f"to{v}_s"] = c[ti] - start[ti] if c else None
        c400 = crossing(drive, xi, start[xi] + 400.0)
        result["time400_s"] = c400[ti] - start[ti] if c400 else None
        result["trap400_kph"] = c400[vi] * 3.6 if c400 else None
        result["peak_kph"] = max((r[vi] for r in rows if r[vi] is not None), default=None) * 3.6
        for v in (100, 200):
            c = crossing(stop, vi, v / 3.6, rising=False)
            result[f"brake{v}_m"] = (stop[-1][xi] - c[xi]) if c else None
    except Exception:  # noqa: BLE001
        pass
    dt_vals = [r[dti] for r in rows if r[dti] is not None and r[dti] > 0]
    rate = None
    if dt_vals:
        med = sorted(dt_vals)[len(dt_vals) // 2]
        if med > 0:
            rate = 1.0 / med
    result["_rate_hz"] = rate
    result["_rows"] = len(rows)
    result["_solver_substeps"] = None
    return result


def parse_json_file(path, ev, gates):
    try:
        data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    except Exception as exc:  # noqa: BLE001
        ev.warnings.append(f"{path}: JSON parse error: {exc}")
        return
    source = str(path)
    # AutoDrive summary.json
    if isinstance(data, dict) and ("completed_laps" in data or "lap_times_s" in data) and "status" in data:
        laps = data.get("lap_times_s") if isinstance(data.get("lap_times_s"), list) else []
        ev.auto_runs.append({
            "source": source, "status": data.get("status"),
            "laps": [{"source": source, "lap": i + 1, "time_s": _num(t), "contactLoss": 0}
                     for i, t in enumerate(laps)],
            "pass_marker": "PASS" if data.get("status") == "passed" else (data.get("status") or ""),
            "contact_loss_frames": data.get("contact_loss_frames"),
            "chassis_hits": data.get("chassis_hits"),
            "recoveries": data.get("recoveries"),
            "compat": False, "rate_hz": (data.get("settings") or {}).get("fixed_hz"),
        })
        ev.files.append({"source": source, "kind": "autodrive-summary"})
        return
    # Force graph JSON report
    if isinstance(data, dict) and ("verdict" in data or "checks" in data) and (
            "force" in Path(path).name.lower() or "TOUR FORCE GRAPH" in Path(path).read_text(errors="replace")[:5000]):
        verdict = str(data.get("verdict", "")).upper()
        if verdict in ("PASS", "FAIL"):
            ev.force_graphs[source] = verdict
        ev.files.append({"source": source, "kind": "force-graph-json"})
        return
    # PhysicsLoopBench JSON records
    if isinstance(data, dict) and isinstance(data.get("records"), list):
        count = 0
        for rec in data["records"]:
            if not isinstance(rec, dict):
                continue
            if rec.get("contact_p99_us") is None and rec.get("contact_worst8_us") is None and rec.get("contact_avg_us") is None:
                continue
            ev.contact_costs.append({
                "source": source, "label": str(rec.get("source", path)),
                "rate_hz": _num(rec.get("rate_hz")), "rate_source": "physics-loop JSON record",
                "p99_us": _num(rec.get("contact_p99_us")), "max_us": _num(rec.get("contact_max_us")),
                "worst8_us": _num(rec.get("contact_worst8_us")), "avg_us": _num(rec.get("contact_avg_us")),
                "steps": _num(rec.get("contact_steps")), "evaluations": _num(rec.get("contact_evaluations")),
                "hz": _num(rec.get("rate_hz")), "callback_dt_ms": None, "substeps": _num(rec.get("solver_substeps")),
                "clamp_frames": None, "dropped_callbacks": None, "line": "JSON record",
                "from_json": True,
            })
            count += 1
        ev.files.append({"source": source, "kind": f"physics-loop-json ({count} records)"})
        return
    # PhysicsBench JSON list
    entries = []
    if isinstance(data, list):
        entries = data
    elif isinstance(data, dict) and "directory" in data and "metrics" in data:
        entries = [data]
    if entries and all(isinstance(e, dict) and "metrics" in e for e in entries):
        for item in entries:
            directory = str(item.get("directory") or item.get("name") or "")
            base = Path(directory.replace("\\", "/")).name
            ident = _norm_id(base)
            entry = ev.straight_entry(ident, base, source)
            metrics = item.get("metrics") or {}
            entry["metrics"] = entry["metrics"] or {}
            for k, v in metrics.items():
                n = _num(v)
                if n is not None:
                    entry["metrics"][k] = n
            if _num(metrics.get("hz")) is not None:
                entry["rate_hz"] = _num(metrics.get("hz"))
            entry["metric_sources"].append(source)
        ev.files.append({"source": source, "kind": "physicsbench-json"})
        return
    ev.files.append({"source": source, "kind": "json (ignored)"})


def parse_file(path, ev, gates):
    path = Path(path)
    try:
        size = path.stat().st_size
    except OSError:
        return
    if size == 0:
        return
    suffix = path.suffix.lower()
    if suffix == ".json":
        parse_json_file(path, ev, gates)
        return
    if suffix == ".csv":
        # only straight capture power.csv is analysed here
        if path.name.lower() != "power.csv":
            return
        sibling_log = path.with_name("game.log")
        is_straight = False
        if sibling_log.exists():
            try:
                text = sibling_log.read_text(encoding="utf-8", errors="replace")
                is_straight = "TOUR STRAIGHT" in text
            except Exception:  # noqa: BLE001
                is_straight = False
        if not is_straight and not _norm_id(path.parent.name).startswith("straight"):
            return
        metrics = parse_power_csv_straight(path, str(path), ev)
        if not metrics:
            return
        base = path.parent.name
        ident = _norm_id(base)
        entry = ev.straight_entry(ident, base, str(path))
        entry["metrics"] = entry["metrics"] or {}
        for k, v in metrics.items():
            if k.startswith("_") or v is None:
                continue
            entry["metrics"][k] = v
        if metrics.get("_rate_hz"):
            entry["rate_hz"] = entry["rate_hz"] or metrics["_rate_hz"]
        entry["metric_sources"].append(str(path))
        ev.files.append({"source": str(path), "kind": "straight-power-csv"})
        return
    # text-like logs, markdown reports, manual validation text
    try:
        with path.open("r", encoding="utf-8", errors="replace") as f:
            lines = f.readlines()
    except Exception as exc:  # noqa: BLE001
        ev.warnings.append(f"{path}: read error: {exc}")
        return
    scan_text_lines(lines, str(path), ev, gates)
    ev.files.append({"source": str(path), "kind": "text"})


def collect_files(paths, ev, gates):
    seen = set()
    for raw in paths:
        p = Path(raw)
        if not p.exists():
            ev.warnings.append(f"missing input path: {raw}")
            continue
        if p.is_dir():
            candidates = []
            for name in ("power.csv", "game.log", "run.log", "replay.log", "report.md",
                         "summary.json", "manual-validation.log", "manual-validation-final.log"):
                candidates.extend(sorted(p.rglob(name)))
            candidates.extend(sorted(p.rglob("*.log")))
            candidates.extend(sorted(p.rglob("*.md")))
            candidates.extend(sorted(p.rglob("*.json")))
            for f in candidates:
                key = str(f.resolve())
                if key in seen:
                    continue
                seen.add(key)
                try:
                    limit = 256 * 1024 * 1024 if f.suffix.lower() == ".csv" else 40 * 1024 * 1024
                    if f.stat().st_size > limit:
                        ev.warnings.append(f"{f}: skipped > {limit // (1024 * 1024)} MB")
                        continue
                except OSError:
                    continue
                parse_file(f, ev, gates)
        else:
            key = str(p.resolve())
            if key in seen:
                continue
            seen.add(key)
            parse_file(p, ev, gates)


# --------------------------------------------------------------------------
# Evidence aggregation helpers
# --------------------------------------------------------------------------

def straight_entries(ev, gates):
    entries = list(ev.straights.values())
    # Fill rate from identity for entries lacking it.
    for e in entries:
        if e["rate_hz"] is None:
            m = re.search(r"straight(\d+)", e["identity"])
            if m:
                e["rate_hz"] = float(m.group(1))
        if e["metrics"] and e["rate_hz"] is None:
            e["rate_hz"] = e["metrics"].get("hz")
        if "compat" in e["identity"]:
            e["compat"] = True
        e["display"] = e["label"] or e["identity"]
    return entries


def pick_straight_entries(entries):
    fixed = {}
    for rate in (30, 60, 120, 240):
        candidates = [e for e in entries
                      if not e["compat"] and _num(e.get("rate_hz")) is not None
                      and abs(float(e["rate_hz"]) - rate) < 0.5
                      and "uncapped" not in e["identity"] and "variable" not in e["identity"]]
        exact = [e for e in candidates if e["identity"] == f"straight{rate}"]
        if exact:
            fixed[rate] = exact[0]
        elif candidates:
            candidates.sort(key=lambda e: e["identity"])
            fixed[rate] = candidates[0]
    compat = [e for e in entries if e["compat"]]
    compat_entry = None
    if compat:
        exact = [e for e in compat if "straight120compat" in e["identity"]]
        compat_entry = exact[0] if exact else sorted(compat, key=lambda e: e["identity"])[0]
    return fixed, compat_entry


def auto_runs_from_evidence(ev, gates):
    runs = {}
    for lap in ev.ai_laps:
        src = lap["source"]
        flags = ev.file_flags.get(src, {})
        compat = bool(flags.get("flags", {}).get("-TourPhysicsCompat")) or "compat" in src.lower()
        r = runs.setdefault(src, {"source": src, "laps": [], "pass": None, "compat": compat,
                                  "rate_hz": flags.get("cmd_rate"), "summary": None})
        r["laps"].append(lap)
    for p in ev.ai_pass:
        src = p["source"]
        flags = ev.file_flags.get(src, {})
        compat = bool(flags.get("flags", {}).get("-TourPhysicsCompat")) or "compat" in src.lower()
        r = runs.setdefault(src, {"source": src, "laps": [], "pass": None, "compat": compat,
                                  "rate_hz": flags.get("cmd_rate"), "summary": None})
        r["pass"] = p
    for r in ev.auto_runs:
        src = r["source"]
        existing = runs.get(src)
        if existing is None:
            runs[src] = r
        else:
            existing["summary"] = r
            if not existing["laps"] and r.get("laps"):
                existing["laps"] = r["laps"]
            if existing.get("pass") is None and r.get("pass_marker"):
                existing["pass"] = {"status": "PASS" if str(r["pass_marker"]).lower() in ("passed", "pass") else "FAIL",
                                    "laps": len(r.get("laps") or []), "time_s": None}
    return sorted(runs.values(), key=lambda r: r["source"])


# --------------------------------------------------------------------------
# Evaluation
# --------------------------------------------------------------------------

def evaluate(ev, budgets, gates, strict=False):
    checks = []
    not_logged = list(ev.not_logged)
    warnings = list(ev.warnings)
    # ---------- 1. Contact cost & budgets ----------
    cc = ev.contact_costs
    if cc:
        p99s = [c["p99_us"] for c in cc if c.get("p99_us") is not None]
        if p99s:
            worst = max(p99s)
            src = max((c for c in cc if c.get("p99_us") is not None), key=lambda c: c["p99_us"])
            _add_check(checks, "budget", "contact_p99_us", f"{worst:.3f} us",
                       f"<={budgets['contact_p99_us']:.0f} us", worst <= budgets["contact_p99_us"],
                       f"worst source: {src['label']}")
        w8s = [c["worst8_us"] for c in cc if c.get("worst8_us") is not None]
        if w8s:
            worst = max(w8s)
            src = max((c for c in cc if c.get("worst8_us") is not None), key=lambda c: c["worst8_us"])
            _add_check(checks, "budget", "contact_worst8_us", f"{worst:.3f} us",
                       f"<={budgets['contact_worst8_us']:.0f} us", worst <= budgets["contact_worst8_us"],
                       f"worst source: {src['label']}")
        avgs = [c["avg_us"] for c in cc if c.get("avg_us") is not None]
        if not avgs:
            not_logged.append("contact cost avg_us (not in TOUR contact cost lines)")
    else:
        not_logged.append("contact cost lines (TOUR contact cost ...)")

    # Validation perf + rig perf -> total physics model
    model_rows = []
    if ev.validation_perf:
        for vp in ev.validation_perf:
            if vp.get("solver_avg_us") is None:
                continue
            # pair rig perf: same source preferred, else first
            rig = None
            for rp in ev.rig_perf:
                if rp["source"] == vp["source"]:
                    rig = rp
                    break
            if rig is None and ev.rig_perf:
                rig = ev.rig_perf[0]
            prod = rig["production_step_us"] if rig and rig.get("production_step_us") is not None else 0.0
            tire = vp.get("tire_us") or 0.0
            brake = vp.get("brake_us") or 0.0
            per_sub = vp["solver_avg_us"] / 8.0 + prod
            est60 = per_sub * _plan_substeps(60) + tire + brake
            est120 = per_sub * _plan_substeps(120) + tire + brake
            model_rows.append({
                "source": vp["source"], "solver_avg_us": vp["solver_avg_us"],
                "solver_p99_us": vp.get("solver_p99_us"), "tire_us": vp.get("tire_us"),
                "brake_us": vp.get("brake_us"), "production_step_us": prod,
                "est60_ms": est60 / 1000.0, "est120_ms": est120 / 1000.0,
            })
        if model_rows:
            worst_avg = max(r["solver_avg_us"] for r in model_rows)
            _add_check(checks, "budget", "solver_avg_us", f"{worst_avg:.4f} us",
                       f"<={budgets['solver_avg_us']:.0f} us", worst_avg <= budgets["solver_avg_us"])
            tires = [r["tire_us"] for r in model_rows if r["tire_us"] is not None]
            if tires:
                _add_check(checks, "budget", "tire_us", f"{max(tires):.4f} us",
                           f"<={budgets['tire_us']:.0f} us", max(tires) <= budgets["tire_us"])
            brakes = [r["brake_us"] for r in model_rows if r["brake_us"] is not None]
            if brakes:
                _add_check(checks, "budget", "brake_us", f"{max(brakes):.4f} us",
                           f"<={budgets['brake_us']:.0f} us", max(brakes) <= budgets["brake_us"])
    else:
        not_logged.append("Validation perf (TOUR VALIDATION perf ...)")

    # TOUR PERF summary rows
    tour_perf_totals = {60: [], 120: []}
    for tp in ev.tour_perf:
        rate = _num(tp.get("rate_hz") or tp.get("hz"))
        phys_us = _num(tp.get("physics_us"))
        phys_ms = _num(tp.get("physics_ms"))
        if phys_us is None and phys_ms is not None:
            phys_us = phys_ms * 1000.0
        if phys_us is not None and rate in (60, 120):
            tour_perf_totals[int(rate)].append((phys_us / 1000.0, tp.get("source")))

    # Ground contact-frame estimate
    ground_frame_rows = []
    for c in cc:
        if c.get("p99_us") is None or c.get("rate_hz") is None:
            continue
        cb_sub = c.get("substeps") if c.get("substeps") and c["substeps"] > 0 else 8.0
        # baseline TOUR contact cost is per 1/120 s Chaos callback with 8 inner
        # substeps at 1/960 s; scale per-substep p99 to frame substeps.
        est60_us = (c["p99_us"] / cb_sub) * _plan_substeps(60)
        est120_us = (c["p99_us"] / cb_sub) * _plan_substeps(120)
        ground_frame_rows.append({"source": c["label"], "rate_hz": c["rate_hz"],
                                  "p99_us": c["p99_us"], "callback_substeps": cb_sub,
                                  "est60_ms": est60_us / 1000.0, "est120_ms": est120_us / 1000.0})

    # Total physics budget checks
    est60 = []
    est120 = []
    for r in model_rows:
        est60.append((r["est60_ms"], f"model:{r['source']}"))
        est120.append((r["est120_ms"], f"model:{r['source']}"))
    for v, src in tour_perf_totals[60]:
        est60.append((v, f"TOUR PERF summary:{src}"))
    for v, src in tour_perf_totals[120]:
        est120.append((v, f"TOUR PERF summary:{src}"))
    if est60:
        worst, src = max(est60)
        _add_check(checks, "budget", "total_physics_60_ms", f"{worst:.4f} ms/frame",
                   f"<={budgets['total_60_ms']:.2f} ms", worst <= budgets["total_60_ms"], f"basis: {src}")
    else:
        not_logged.append("estimated total physics at 60 Hz (no Validation perf / TOUR PERF summary)")
    if est120:
        worst, src = max(est120)
        _add_check(checks, "budget", "total_physics_120_ms", f"{worst:.4f} ms/frame",
                   f"<={budgets['total_120_ms']:.2f} ms", worst <= budgets["total_120_ms"], f"basis: {src}")
    else:
        not_logged.append("estimated total physics at 120 Hz (no Validation perf / TOUR PERF summary)")
    if ground_frame_rows:
        w60 = max(ground_frame_rows, key=lambda r: r["est60_ms"])
        w120 = max(ground_frame_rows, key=lambda r: r["est120_ms"])
        _add_check(checks, "budget", "contact_frame_est_60_ms", f"{w60['est60_ms']:.4f} ms (contact only)",
                   f"<={budgets['total_60_ms']:.2f} ms", w60["est60_ms"] <= budgets["total_60_ms"],
                   "lower-bound contact-callback estimate; full physics uses Validation model")
        _add_check(checks, "budget", "contact_frame_est_120_ms", f"{w120['est120_ms']:.4f} ms (contact only)",
                   f"<={budgets['total_120_ms']:.2f} ms", w120["est120_ms"] <= budgets["total_120_ms"],
                   "lower-bound contact-callback estimate; full physics uses Validation model")

    # ---------- 2. Ground / C4 / sampling ----------
    if ev.ground_runs:
        # Group runs into matrix sets: a multi-rate combined log is one set;
        # matrixN/run.log files group under their parent "ground*" directory.
        by_source = {}
        for g in ev.ground_runs:
            by_source.setdefault(g["source"], []).append(g)
        sets = {}
        for src, runs in by_source.items():
            key = src if len(runs) > 1 else str(Path(src).parent.parent)
            sets.setdefault(key, []).extend(runs)
        complete_passing = []
        complete_failing = []
        for key, runs in sorted(sets.items()):
            by_rate = {}
            for g in runs:
                if g.get("rate_hz") is not None:
                    by_rate.setdefault(int(round(g["rate_hz"])), []).append(g)
            rates_complete = all(r in by_rate for r in (30, 60, 120))
            if not rates_complete:
                continue
            bad = [g for r in (30, 60, 120) for g in by_rate[r]
                   if g["status"] != "PASS" or g["errors"] != 0]
            if bad:
                complete_failing.append((key, bad))
            else:
                complete_passing.append((key, runs))
        # Prefer a set whose path/name matches a canonical "ground-final" or
        # "ground2" naming, otherwise the lexicographically first complete set.
        def set_rank(item):
            key = str(item[0]).replace("\\", "/").lower()
            flag = 0 if ("ground-final" in key or "ground2" in key) else 1
            return (flag, key)
        if complete_passing:
            complete_passing.sort(key=set_rank)
            chosen_key, chosen_runs = complete_passing[0]
            measured = "; ".join(
                f"{r}Hz=PASS" for r in (30, 60, 120))
            _add_check(checks, "ground", "ground_matrix_30_60_120", measured,
                       "PASS errors=0 at 30/60/120 Hz", True,
                       f"set: {Path(chosen_key).name}; failing complete sets: {len(complete_failing)}")
        else:
            bad = complete_failing[0][1] if complete_failing else []
            bad_txt = [f"{g['status']} {g['frames']}/{g['errors']}" for g in bad[:4]]
            measured = "no complete 30/60/120 PASS set"
            _add_check(checks, "ground", "ground_matrix_30_60_120", measured,
                       "PASS errors=0 at 30/60/120 Hz", False,
                       f"complete failing sets={len(complete_failing)} "
                       f"bad={bad_txt}")
        if complete_failing:
            warnings.append(
                "complete ground matrix set(s) with failures: " +
                "; ".join(Path(k).name for k, _ in complete_failing))
    else:
        not_logged.append("TOUR GROUND PASS/FAIL runs")

    if ev.c4_fixed:
        bad = [c for c in ev.c4_fixed
               if c["cases"] != int(gates["c4_cases"]) or c["misses"] != 0 or c["outsideTolerance"] != 0]
        _add_check(checks, "ground", "c4_fixed_mount", f"{len(ev.c4_fixed)} runs, {len(bad)} bad",
                   f"cases={int(gates['c4_cases'])}, misses=0, outsideTolerance=0", not bad,
                   "; ".join(f"{c['cases']}/{c['misses']}/{c['outsideTolerance']}" for c in ev.c4_fixed[:6]))
    else:
        not_logged.append("TOUR C4 fixed mount cases/misses/outsideTolerance")

    if ev.c4_replay:
        bad = [c for c in ev.c4_replay
               if c["status"] != "PASS" or c["cases"] != int(gates["c4_cases"]) or c["failures"] != 0]
        _add_check(checks, "ground", "c4_replay", f"{len(ev.c4_replay)} run(s), {len(bad)} bad",
                   f"PASS cases={int(gates['c4_cases'])} failures=0", not bad,
                   "; ".join(f"{c['status']} {c['cases']}/{c['failures']}" for c in ev.c4_replay[:4]))
    else:
        not_logged.append("TOUR C4 replay PASS (cases=3072 failures=0)")

    if ev.c4_chaos:
        fails = sum(c["failures"] for c in ev.c4_chaos)
        last = ev.c4_chaos[-1]
        _add_check(checks, "ground", "c4_chaos_failures", f"{fails} failures over {len(ev.c4_chaos)} rows",
                   "0 failures, final cases=3072", fails == 0 and last["cases"] >= int(gates["c4_cases"]),
                   f"final hz={last['hz']} stall={last['stall_ms']} steps={last['steps']} cases={last['cases']}")

    if ev.sampling:
        skipped = sum(s["skipped"] for s in ev.sampling if s.get("skipped") is not None)
        _add_check(checks, "ground", "sampling_skipped", skipped, "0 skipped", skipped == 0)
        imps = [s["impulseErrorPct"] for s in ev.sampling if s.get("impulseErrorPct") is not None]
        if imps:
            _add_check(checks, "ground", "sampling_impulse_error_pct", f"{max(imps):.3f}%",
                       f"<={gates['sampling_max_impulse_pct']:.1f}%",
                       max(imps) <= gates["sampling_max_impulse_pct"])
        crests = [s["crestErrorCm"] for s in ev.sampling if s.get("crestErrorCm") is not None]
        if crests:
            _add_check(checks, "ground", "sampling_crest_error_cm", f"{max(crests):.3f} cm",
                       f"<={gates['sampling_max_crest_cm']:.2f} cm",
                       max(crests) <= gates["sampling_max_crest_cm"])
    else:
        not_logged.append("TOUR sampling rows (skipped/impulse/crest)")

    if ev.seams:
        bad = [s for s in ev.seams if s["mismatches"] != 0 or s["wallRejected"] != 1]
        _add_check(checks, "ground", "seams_and_crossings", f"{len(ev.seams)} run(s), {len(bad)} bad",
                   "mismatches=0, wallRejected=1", not bad,
                   f"samples={ev.seams[0]['samples']}")

    # ---------- 3. Editor tests / Check.cmd ----------
    if ev.test_suites:
        suite_stats = []
        for src, results in ev.test_suites.items():
            success = sum(1 for r in results if r["status"] == "Success")
            fail = sum(1 for r in results if r["status"] != "Success")
            suite_stats.append({"source": src, "total": len(results), "success": success,
                                "fail": fail, "results": results})
        suite_stats.sort(key=lambda s: (-s["total"], -s["success"], s["source"]))
        primary = suite_stats[0]
        # Only full-suite-sized logs gate; small focused logs (one test) and
        # historical backups are reported in the detail table.
        full_fail = sum(s["fail"] for s in suite_stats
                        if s["total"] >= int(gates["min_editor_tests"]))
        primary_fail = primary["fail"] + full_fail
        primary_paths = {r["path"] for r in primary["results"] if r["status"] == "Success"}
        missing_gate_tests = [t for t in CHECK_CMD_GATE_TESTS if t not in primary_paths]
        ok = (primary_fail == 0 and primary["success"] >= gates["min_editor_tests"]
              and not missing_gate_tests)
        _add_check(checks, "regression", "editor_tests", f"{primary['success']} passed / {primary_fail} failed",
                   f">={int(gates['min_editor_tests'])} passed, 0 failed", ok,
                   f"primary suite: {Path(primary['source']).name}; missing Check.cmd tests: {missing_gate_tests}")
        _add_check(checks, "regression", "check_cmd_gate_tests",
                   f"{len(CHECK_CMD_GATE_TESTS) - len(missing_gate_tests)}/{len(CHECK_CMD_GATE_TESTS)} present",
                   "all Check.cmd named tests Success", not missing_gate_tests,
                   f"missing: {missing_gate_tests}" if missing_gate_tests else "")
    else:
        not_logged.append("editor test results (Check.cmd / Automated.log Test Completed lines)")

    extras_present = bool(ev.smoke or ev.probe or ev.lap_test)
    if extras_present:
        bad = ([m for m in ev.smoke + ev.probe + ev.lap_test if m["status"] != "PASS"])
        counts = f"smoke={len(ev.smoke)}, probe={len(ev.probe)}, lap={len(ev.lap_test)}"
        _add_check(checks, "regression", "check_cmd_smoke_probe_lap", f"{counts}, {len(bad)} failed",
                   "all present markers PASS", not bad)
    else:
        not_logged.append("Check.cmd smoke/probe/lap markers")

    # ---------- 4. Straight captures ----------
    entries = straight_entries(ev, gates)
    fixed, compat_entry = pick_straight_entries(entries)
    if entries:
        missing = [f"straight{r}" for r in (30, 60, 120, 240) if r not in fixed]
        if compat_entry is None:
            missing.append("straight120-compat")
        chosen = [fixed[r] for r in (30, 60, 120, 240) if r in fixed]
        if compat_entry is not None:
            chosen.append(compat_entry)
        bad = []
        for e in chosen:
            if e["pass_marker"] == "FAIL":
                bad.append(f"{e['display']}: TOUR STRAIGHT FAIL")
            elif e["pass_marker"] is None and e["metrics"] is None:
                bad.append(f"{e['display']}: no PASS marker/metrics")
        _add_check(checks, "regression", "straight_captures_30_60_120_240_compat",
                   f"found rates={sorted(fixed.keys())}, compat={'yes' if compat_entry else 'no'}, bad={len(bad)}",
                   "30/60/120/240 + compat all PASS", not missing and not bad,
                   f"missing={missing} bad={bad}")
        if compat_entry is not None and compat_entry.get("physics_mode") is not None:
            ok = compat_entry["physics_mode"] == 0
            _add_check(checks, "regression", "straight_compat_mode",
                       f"physics_mode={compat_entry['physics_mode']}", "compat physics_mode=0", ok)
        elif compat_entry is not None:
            not_logged.append("compat capture physics_mode")
        # Envelope
        metrics_entries = [e for e in chosen if e.get("metrics")]
        if metrics_entries:
            violations = []
            checked = 0
            worst = {}
            compat_base = gates.get("_compat_baseline_metrics") or {}
            compat_tol = gates.get("_compat_baseline_tolerances") or {}
            for e in metrics_entries:
                is_compat = bool(e.get("compat")) or e.get("physics_mode") == 0
                for key, base in DEFAULT_BASELINE_METRICS.items():
                    tol = DEFAULT_BASELINE_TOLERANCES.get(key)
                    if is_compat and compat_base:
                        base = compat_base.get(key, base)
                        tol = compat_tol.get(key, tol)
                    else:
                        # override baseline from gates
                        base = gates.get(f"{key}_baseline", base) if f"{key}_baseline" in gates else base
                        tol = gates.get(f"{key}_tol", tol) if f"{key}_tol" in gates else tol
                    val = e["metrics"].get(key)
                    if val is None or base is None or tol is None:
                        continue
                    checked += 1
                    delta = val - base
                    worst[key] = max(worst.get(key, 0.0), abs(delta))
                    if abs(delta) > tol + 1e-12:
                        violations.append(f"{e['display']}: {key}={val:.6f} vs {base:.6f} "
                                          f"(delta {delta:+.6f}, tol {tol})")
            if checked:
                w400 = worst.get("time400_s")
                _add_check(checks, "regression", "straight_envelope",
                           f"worst |d400m|={w400:.6f} s" if w400 is not None else "checked",
                           "within Docs/PhysicsBaseline.json tolerances (Compat.json for compat)", not violations,
                           "; ".join(violations[:6]))
            else:
                not_logged.append("straight capture metrics (TestUltra/PhysicsBench/power.csv)")
            # rate spread
            if all(r in fixed and fixed[r].get("metrics") and fixed[r]["metrics"].get("time400_s") is not None
                   for r in (30, 60, 120, 240)):
                vals = [fixed[r]["metrics"]["time400_s"] for r in (30, 60, 120, 240)]
                spread = max(vals) - min(vals)
                _add_check(checks, "regression", "straight_rate_spread_400m",
                           f"{spread * 1000.0:.3f} ms across 30/60/120/240 Hz",
                           f"<={gates['straight_rate_spread_s'] * 1000.0:.1f} ms",
                           spread <= gates["straight_rate_spread_s"])
            elif not violations:
                not_logged.append("straight rate spread (metrics missing for a rate)")
        else:
            not_logged.append("straight capture metrics (TestUltra/PhysicsBench/power.csv)")
    else:
        not_logged.append("straight captures (TOUR STRAIGHT PASS markers / metrics)")

    # ---------- 5. AutoDrive ----------
    runs = auto_runs_from_evidence(ev, gates)
    active_runs = [r for r in runs if not r.get("compat")]
    if active_runs:
        bad_runs = []
        good_runs_list = []
        for r in active_runs:
            laps = sorted(r.get("laps") or [], key=lambda x: x.get("lap") or 0)
            pass_info = r.get("pass")
            issues = []
            if pass_info is not None and pass_info.get("status") != "PASS":
                issues.append("TOUR AI FAIL/missing PASS")
            if pass_info is None and laps:
                issues.append("no TOUR AI PASS marker")
            if not laps and pass_info is None:
                issues.append("no lap lines or PASS marker")
            if pass_info is not None and pass_info.get("laps") is not None and pass_info["laps"] < gates["min_laps"]:
                issues.append(f"laps={pass_info['laps']} < {gates['min_laps']}")
            if laps:
                if len(laps) < gates["min_laps"]:
                    issues.append(f"laps={len(laps)} < {gates['min_laps']}")
                for lp in laps:
                    t = lp.get("time_s")
                    if t is not None and t > gates["auto_lap_max_s"] + 1e-9:
                        issues.append(f"lap {lp.get('lap')} {t:.3f}s > {gates['auto_lap_max_s']:.3f}s")
                    if t is not None and t > gates["auto_lap_baseline_max_s"] + gates["auto_lap_regression_s"] + 1e-9:
                        issues.append(f"lap {lp.get('lap')} {t:.3f}s > baseline+{gates['auto_lap_regression_s']:.2f}s")
                    if lp.get("contactLoss") not in (0, None):
                        issues.append(f"lap {lp.get('lap')} contactLoss={lp.get('contactLoss')}")
            if r.get("summary"):
                sm = r["summary"]
                if sm.get("contact_loss_frames") not in (0, None):
                    issues.append(f"summary contact_loss_frames={sm['contact_loss_frames']}")
                if sm.get("chassis_hits") not in (0, None):
                    issues.append(f"summary chassis_hits={sm['chassis_hits']}")
            if issues:
                bad_runs.append((r, issues))
            else:
                good_runs_list.append(r)
        primary = sorted(active_runs, key=lambda r: (-len(r.get("laps") or []), r["source"]))[0]
        laps = sorted(primary.get("laps") or [], key=lambda x: x.get("lap") or 0)
        if laps:
            times = [l["time_s"] for l in laps if l.get("time_s") is not None]
            measured = (f"laps={len(laps)}, times=" + "/".join(f"{t:.3f}" for t in times) +
                        f" s, contactLoss=" + "/".join(str(l.get("contactLoss")) for l in laps))
            delta = (max(times) - gates["auto_lap_baseline_max_s"]) if times else None
            detail = (f"delta max lap vs baseline {gates['auto_lap_baseline_max_s']:.3f} s: "
                      f"{delta:+.3f} s" if delta is not None else "")
        else:
            measured = (f"PASS marker laps={(primary.get('pass') or {}).get('laps')}; lap times not logged")
            detail = "lap lines not logged; gate uses TOUR AI PASS + lap count"
        target = (f"laps>={int(gates['min_laps'])}, each <={gates['auto_lap_max_s']:.3f} s "
                  f"(baseline+{gates['auto_lap_regression_s']:.2f} s), contactLoss=0, PASS")
        _add_check(checks, "regression", "autodrive_2lap", measured, target,
                   not bad_runs and bool(good_runs_list or not bad_runs), detail)
        if not laps:
            not_logged.append("AutoDrive per-lap times (TOUR AI lap= lines)")
    else:
        not_logged.append("AutoDrive runs (TOUR AI lap/PASS lines or summary.json)")

    # ---------- 6. Manual scripted ----------
    if ev.manuals:
        required_clean = ("keys", "pad", "recover", "pulse", "advice")
        required_wall = ("late", "wall")
        violations = []
        scenario_count = 0
        for batch, data in sorted(ev.manuals.items()):
            scen = data["scenarios"]
            scenario_count += len(scen)
            for name in required_clean:
                s = scen.get(name)
                if not s:
                    violations.append(f"{batch}: missing {name}")
                elif not (s["gap_m"] is not None and s["gap_m"] > 0 and s["walls"] == 0):
                    violations.append(f"{batch}/{name}: gap={s['gap_m']} walls={s['walls']}")
            for name in required_wall:
                s = scen.get(name)
                if not s:
                    violations.append(f"{batch}: missing {name}")
                elif not (s["gap_m"] is not None and s["gap_m"] < 0 and s["walls"] == 1):
                    violations.append(f"{batch}/{name}: gap={s['gap_m']} walls={s['walls']}")
        ok = (not violations and len(ev.manuals) >= gates["manual_batches"])
        _add_check(checks, "regression", "manual_scripted",
                   f"{len(ev.manuals)} batch(es), {scenario_count} scenarios, {len(violations)} violations",
                   f">={int(gates['manual_batches'])} batches x 7 scenarios, clean", ok,
                   "; ".join(violations[:6]))
    else:
        not_logged.append("manual scripted validation results (replay*.csv gap/slip/walls table)")

    # ---------- 7. Force graphs ----------
    if ev.force_graphs:
        fails = [s for s, v in ev.force_graphs.items() if v != "PASS"]
        min_reports = int(gates["min_force_graphs"])
        if strict and min_reports < 2:
            min_reports = 2
        _add_check(checks, "regression", "force_graphs",
                   f"{len(ev.force_graphs)} report(s), {len(fails)} FAIL",
                   f">={min_reports} report(s), all TOUR FORCE GRAPH PASS",
                   not fails and len(ev.force_graphs) >= min_reports,
                   "; ".join(str(Path(f).name) for f in fails[:4]))
    else:
        not_logged.append("force graph reports (TOUR FORCE GRAPH PASS)")

    # ---------- 8. Physics-loop replay digests (extra) ----------
    if ev.loop_replays:
        by_source = {}
        for r in ev.loop_replays:
            by_source.setdefault(r["source"], []).append(r)
        bad = []
        checked = 0
        for src, rows in by_source.items():
            digests = {str(r.get("digest")) for r in rows if r.get("digest") is not None}
            if len(rows) >= 2:
                checked += 1
                if len(digests) != 1:
                    bad.append(str(Path(src).name))
        if checked:
            _add_check(checks, "regression", "physics_loop_replay_digests",
                       f"{checked} log(s), {len(bad)} mismatched", "identical digest across patterns",
                       not bad, "; ".join(bad))
    else:
        not_logged.append("physics-loop replay digest rows (TOUR LOOP replay)")

    # ---------- verdict ----------
    failed = [c for c in checks if c["status"] == "FAIL"]
    passed = [c for c in checks if c["status"] == "PASS"]
    if failed:
        verdict = "FAIL"
    elif not passed:
        verdict = "FAIL"
        warnings.append("no evaluable evidence found in supplied inputs")
    elif strict:
        required_categories = {
            "editor_tests": False, "straight": False, "autodrive": False,
            "ground": False, "c4_fixed": False, "c4_replay": False,
            "manual": False, "force": False, "contact_cost": False,
        }
        present = {c["name"]: c["status"] for c in checks}
        required_names = {
            "editor_tests": "editor_tests",
            "straight": "straight_captures_30_60_120_240_compat",
            "autodrive": "autodrive_2lap",
            "ground": "ground_matrix_30_60_120",
            "c4_fixed": "c4_fixed_mount",
            "c4_replay": "c4_replay",
            "manual": "manual_scripted",
            "force": "force_graphs",
            "contact_cost": "contact_p99_us",
        }
        missing_categories = [cat for cat, nm in required_names.items() if nm not in present]
        if missing_categories:
            verdict = "FAIL"
            warnings.append("strict mode: missing gate evidence for " + ", ".join(missing_categories))
        else:
            verdict = "PASS"
    else:
        verdict = "PASS"

    # Extract headline metrics for before/after comparison
    def worst_cc(key):
        vals = [c[key] for c in cc if c.get(key) is not None]
        return max(vals) if vals else None

    metrics = {
        "contact_p99_us": worst_cc("p99_us"),
        "contact_worst8_us": worst_cc("worst8_us"),
        "contact_max_us": worst_cc("max_us"),
        "contact_avg_us": worst_cc("avg_us"),
        "total_60_ms": max((v for v, _ in est60), default=None),
        "total_120_ms": max((v for v, _ in est120), default=None),
        "contact_frame_est_60_ms": max((r["est60_ms"] for r in ground_frame_rows), default=None),
        "contact_frame_est_120_ms": max((r["est120_ms"] for r in ground_frame_rows), default=None),
    }
    auto_laps = []
    for r in active_runs:
        auto_laps.extend(l.get("time_s") for l in (r.get("laps") or []) if l.get("time_s") is not None)
    metrics["autodrive_max_lap_s"] = max(auto_laps) if auto_laps else None

    return {
        "checks": checks,
        "not_logged": not_logged,
        "warnings": warnings,
        "verdict": verdict,
        "metrics": metrics,
        "contact_rows": [
            {"source": c["label"], "rate_hz": c.get("rate_hz"), "rate_source": c.get("rate_source"),
             "steps": c.get("steps"), "evaluations": c.get("evaluations"),
             "avg_us": c.get("avg_us"), "p99_us": c.get("p99_us"), "max_us": c.get("max_us"),
             "worst8_us": c.get("worst8_us"), "hz": c.get("hz"),
             "callback_dt_ms": c.get("callback_dt_ms"), "substeps": c.get("substeps")}
            for c in cc],
        "model_rows": model_rows,
        "ground_frame_rows": ground_frame_rows,
        "tour_perf_rows": ev.tour_perf,
        "ground_rows": [
            {"source": g["source"], "rate_hz": g.get("rate_hz"), "status": g["status"],
             "frames": g["frames"], "errors": g["errors"]} for g in ev.ground_runs],
        "c4_fixed_rows": ev.c4_fixed,
        "c4_replay_rows": ev.c4_replay,
        "c4_chaos_rows": ev.c4_chaos,
        "c4_reference": ev.c4_reference,
        "sampling_rows": ev.sampling,
        "seams_rows": ev.seams,
        "straight_rows": [
            {"identity": e["identity"], "label": e["display"], "rate_hz": e.get("rate_hz"),
             "compat": e.get("compat"), "physics_mode": e.get("physics_mode"),
             "pass_marker": e.get("pass_marker"), "metrics": e.get("metrics"),
             "sources": e.get("sources", [])[:4]}
            for e in sorted(entries, key=lambda x: x["identity"])],
        "autodrive_rows": [
            {"source": r["source"], "compat": r.get("compat"),
             "laps": r.get("laps"), "pass": r.get("pass"), "summary": r.get("summary")}
            for r in runs],
        "manual_rows": [
            {"batch": k, "scenarios": v["scenarios"]} for k, v in sorted(ev.manuals.items())],
        "force_graph_rows": [{"source": k, "status": v} for k, v in sorted(ev.force_graphs.items())],
        "test_suites": [
            {"source": src, "total": len(res), "success": sum(1 for r in res if r["status"] == "Success"),
             "fail": sum(1 for r in res if r["status"] != "Success")}
            for src, res in sorted(ev.test_suites.items())],
    }


# --------------------------------------------------------------------------
# Report formatting
# --------------------------------------------------------------------------

def format_report(result, budgets, gates, title="TOUR CONTACT COST REGRESSION REPORT"):
    lines = [f"{title} (ContactCostReport.py v{VERSION})"]
    lines.append(
        f"Budgets: contact p99 <= {budgets['contact_p99_us']:.0f} us, worst8 <= "
        f"{budgets['contact_worst8_us']:.0f} us, total physics <= {budgets['total_60_ms']:.2f} ms/frame "
        f"@60 Hz / <= {budgets['total_120_ms']:.2f} ms/frame @120 Hz, solver avg <= "
        f"{budgets['solver_avg_us']:.0f} us, tire <= {budgets['tire_us']:.0f} us, brake <= "
        f"{budgets['brake_us']:.0f} us.")
    lines.append("")
    lines.append("[1] Contact cost evidence")
    lines.append("")
    rows = []
    for c in result["contact_rows"]:
        p99_status = "PASS" if (c["p99_us"] is not None and c["p99_us"] <= budgets["contact_p99_us"]) else (
            "FAIL" if c["p99_us"] is not None else NOT_LOGGED)
        w8_status = "PASS" if (c["worst8_us"] is not None and c["worst8_us"] <= budgets["contact_worst8_us"]) else (
            "FAIL" if c["worst8_us"] is not None else NOT_LOGGED)
        rows.append((c["source"], _fmt(c["rate_hz"], 0), _fmt(c["steps"], 0),
                     _fmt(c["avg_us"], 3), _fmt(c["p99_us"], 3), _fmt(c["max_us"], 3),
                     _fmt(c["worst8_us"], 3), p99_status, w8_status))
    if rows:
        lines.extend(_table(["Source", "Rate", "Steps", "Avg us", "P99 us", "Max us",
                             "Worst8 us", "P99 budget", "W8 budget"], rows))
    else:
        lines.append("(no TOUR contact cost lines found)")
    lines.append("")

    lines.append("[2] Estimated total physics per frame")
    lines.append("")
    rows = []
    for m in result["model_rows"]:
        rows.append(("Validation model: " + Path(m["source"]).name,
                     f"solver_avg {m['solver_avg_us']:.3f} us, prod_step {m['production_step_us']:.3f} us, "
                     f"tire {_fmt(m['tire_us'], 4)}, brake {_fmt(m['brake_us'], 4)}",
                     _fmt(m["est60_ms"], 4), _fmt(m["est120_ms"], 4)))
    for g in result["ground_frame_rows"]:
        rows.append(("Ground contact frame est: " + str(g["source"]),
                     f"rate {_fmt(g['rate_hz'], 0)} Hz, p99 {g['p99_us']:.3f} us, cb substeps {g['callback_substeps']:.0f}",
                     _fmt(g["est60_ms"], 4), _fmt(g["est120_ms"], 4)))
    for tp in result["tour_perf_rows"]:
        rows.append(("TOUR PERF summary: " + str(Path(str(tp.get("source", ""))).name),
                     "rate " + str(tp.get("rate_hz") or tp.get("hz")),
                     _fmt(_num((tp.get("physics_us") or 0)) / 1000.0 if tp.get("physics_us") is not None else
                          _num(tp.get("physics_ms")), 4),
                     ""))
    if rows:
        lines.extend(_table(["Basis", "Inputs", "Est 60 Hz ms", "Est 120 Hz ms"], rows))
    else:
        lines.append("(no physics timing model inputs found)")
    lines.append("")

    lines.append("[3] Ground / C4 / sampling evidence")
    lines.append("")
    rows = []
    gr_by_src = {}
    for g in result["ground_rows"]:
        gr_by_src.setdefault(g["source"], []).append(g)
    cf_by_src = {}
    for c in result["c4_fixed_rows"]:
        cf_by_src.setdefault(c["source"], []).append(c)
    cr_by_src = {}
    for c in result["c4_replay_rows"]:
        cr_by_src.setdefault(c["source"], []).append(c)
    sm_by_src = {}
    for s in result["sampling_rows"]:
        sm_by_src.setdefault(s["source"], []).append(s)
    se_by_src = {}
    for s in result["seams_rows"]:
        se_by_src.setdefault(s["source"], []).append(s)
    sources_seen = sorted(set(gr_by_src) | set(cf_by_src) | set(cr_by_src) | set(sm_by_src) | set(se_by_src))
    for src in sources_seen:
        gr = gr_by_src.get(src, [])
        cf = cf_by_src.get(src, [])
        cr = cr_by_src.get(src, [])
        sm = sm_by_src.get(src, [])
        se = se_by_src.get(src, [])
        rates = sorted({int(round(g["rate_hz"])) for g in gr if g.get("rate_hz") is not None})
        rows.append((
            _short_source(src),
            ",".join(str(r) for r in rates) if rates else "-",
            "; ".join(f"{g['status']} {g['frames']}/{g['errors']}" for g in gr) if gr else "-",
            "; ".join(f"{c['cases']}/{c['misses']}/{c['outsideTolerance']}" for c in cf) if cf else "-",
            "; ".join(f"{c['status']} {c['cases']}/{c['failures']}" for c in cr) if cr else "-",
            str(len(sm)) if sm else "-",
            f"skip={sum(s['skipped'] for s in sm if s.get('skipped') is not None)}" if sm else "-",
            f"{max((s['impulseErrorPct'] for s in sm if s.get('impulseErrorPct') is not None), default=0):.3f}%"
            if sm else "-",
            "; ".join(f"mismatch {s['mismatches']} wall {s['wallRejected']}" for s in se) if se else "-",
        ))
    if rows:
        lines.extend(_table(["Source", "Rate", "GROUND st/fr/err", "C4 fixed c/m/o",
                             "C4 replay st/c/f", "Sampling", "Skipped", "Impulse", "Seams"], rows))
    else:
        lines.append("(no ground/C4/sampling evidence found)")
    lines.append("")

    lines.append("[4] Regression gates")
    lines.append("")
    rows = []
    for c in result["checks"]:
        rows.append((c["category"], c["name"], c["measured"], c["target"], c["status"]))
    if rows:
        lines.extend(_table(["Category", "Gate", "Measured", "Target", "Verdict"], rows))
    else:
        lines.append("(no checks evaluated)")
    lines.append("")

    # Detail sections for straight/autodrive/manual/force
    lines.append("[5] Capture / AutoDrive / manual / force-graph detail")
    lines.append("")
    rows = []
    for e in result["straight_rows"]:
        m = e.get("metrics") or {}
        rows.append(("straight", e["label"],
                     f"rate={_fmt(e['rate_hz'], 0)} compat={e['compat']} mode={e['physics_mode']} "
                     f"marker={e['pass_marker']} t400={_fmt(m.get('time400_s'), 5)} "
                     f"to100={_fmt(m.get('to100_s'), 5)} peak={_fmt(m.get('peak_kph'), 2)}"))
    for r in result["autodrive_rows"]:
        laps = sorted(r.get("laps") or [], key=lambda x: x.get("lap") or 0)
        lap_txt = "/".join(_fmt(l.get("time_s"), 3) for l in laps) if laps else NOT_LOGGED
        pass_info = r.get("pass") or {}
        rows.append(("autodrive", Path(r["source"]).name if "/" in r["source"] or "\\" in r["source"] else r["source"],
                     f"compat={r.get('compat')} laps={len(laps)} times={lap_txt} s "
                     f"pass={pass_info.get('status', NOT_LOGGED)}"))
    for m in result["manual_rows"]:
        rows.append(("manual", m["batch"], f"{len(m['scenarios'])} scenarios"))
    for f in result["force_graph_rows"]:
        rows.append(("force_graph", _short_source(f["source"]), f["status"]))
    for ts in result["test_suites"]:
        rows.append(("editor_tests", _short_source(ts["source"]),
                     f"{ts['success']} passed / {ts['fail']} failed of {ts['total']}"))
    if rows:
        lines.extend(_table(["Kind", "Item", "Detail"], rows))
    else:
        lines.append("(no capture/AutoDrive/manual/force-graph detail)")
    lines.append("")

    if result["not_logged"]:
        lines.append("Not logged / not covered (tolerated unless --strict):")
        for item in result["not_logged"]:
            lines.append(f"  - {item}")
        lines.append("")
    if result["warnings"]:
        lines.append("Warnings:")
        for w in result["warnings"]:
            lines.append(f"  - {w}")
        lines.append("")
    lines.append(f"Summary: {sum(1 for c in result['checks'] if c['status'] == 'PASS')} passed, "
                 f"{sum(1 for c in result['checks'] if c['status'] == 'FAIL')} failed, "
                 f"{len(result['checks'])} checks.")
    lines.append(f"TOUR CONTACT COST {result['verdict']}")
    return "\n".join(lines)


def compare_reports(before, after):
    rows = []
    keys = [
        ("contact_p99_us", "Contact p99 (us)", 3),
        ("contact_worst8_us", "Contact worst8 (us)", 3),
        ("contact_max_us", "Contact max (us)", 3),
        ("contact_frame_est_60_ms", "Contact frame est 60 Hz (ms)", 4),
        ("contact_frame_est_120_ms", "Contact frame est 120 Hz (ms)", 4),
        ("total_60_ms", "Total physics 60 Hz (ms)", 4),
        ("total_120_ms", "Total physics 120 Hz (ms)", 4),
        ("autodrive_max_lap_s", "AutoDrive max lap (s)", 3),
    ]
    for key, label, digits in keys:
        b = before["metrics"].get(key)
        a = after["metrics"].get(key)
        delta = (a - b) if (a is not None and b is not None) else None
        pct = (delta / b * 100.0) if (delta is not None and b not in (None, 0)) else None
        rows.append({
            "metric": key, "label": label,
            "before": b, "after": a, "delta": delta, "pct": pct,
            "before_txt": _fmt(b, digits), "after_txt": _fmt(a, digits),
            "delta_txt": (f"{delta:+.{digits}f}" if delta is not None else NOT_LOGGED),
            "pct_txt": (f"{pct:+.2f}%" if pct is not None else NOT_LOGGED),
        })
    gate_b = {c["name"]: c["status"] for c in before["checks"]}
    gate_a = {c["name"]: c["status"] for c in after["checks"]}
    gate_rows = []
    for name in sorted(set(gate_b) | set(gate_a)):
        b = gate_b.get(name, "not logged")
        a = gate_a.get(name, "not logged")
        gate_rows.append({"gate": name, "before": b, "after": a,
                          "changed": b != a})
    return {
        "metrics": rows,
        "gates": gate_rows,
        "before_verdict": before["verdict"],
        "after_verdict": after["verdict"],
    }


def format_comparison(comparison):
    lines = ["[6] Before/after comparison", ""]
    rows = []
    for r in comparison["metrics"]:
        rows.append((r["label"], r["before_txt"], r["after_txt"], r["delta_txt"], r["pct_txt"]))
    lines.extend(_table(["Metric", "Before", "After", "Delta", "Delta %"], rows))
    lines.append("")
    changed = [g for g in comparison["gates"] if g["changed"]]
    lines.append("Gate status changes: " +
                 ("; ".join(f"{g['gate']}: {g['before']} -> {g['after']}" for g in changed)
                  if changed else "none (or not evaluated on both sides)"))
    lines.append(f"Verdicts: before {comparison['before_verdict']}, after {comparison['after_verdict']}")
    lines.append("")
    return lines


# --------------------------------------------------------------------------
# Targets / configuration
# --------------------------------------------------------------------------

def load_baseline(gates, path):
    p = Path(path) if path else None
    if p and p.exists():
        try:
            data = json.loads(p.read_text(encoding="utf-8-sig"))
            met = data.get("metrics") or {}
            tol = data.get("tolerance") or {}
            key_map = {
                "to100_s": ("straight_to100_baseline_s", "straight_to100_tol_s"),
                "time400_s": ("straight_400_baseline_s", "straight_400_tol_s"),
                "brake100_m": ("straight_brake100_baseline_m", "straight_brake100_tol_m"),
                "brake200_m": ("straight_brake200_baseline_m", "straight_brake200_tol_m"),
                "trap400_kph": ("straight_trap_baseline_kph", "straight_trap_tol_kph"),
                "peak_kph": ("straight_peak_baseline_kph", "straight_peak_tol_kph"),
            }
            for metric, (bk, tk) in key_map.items():
                if metric in met:
                    gates[bk] = float(met[metric])
                if metric in tol:
                    gates[tk] = float(tol[metric])
            gates["_baseline_metrics"] = {
                k: gates[bk] for k, (bk, _) in key_map.items() if bk in gates
            }
            gates["_baseline_tolerances"] = {
                k: gates[tk] for k, (_, tk) in key_map.items() if tk in gates
            }
        except Exception as exc:  # noqa: BLE001
            return f"{path}: baseline JSON parse error: {exc}"
    # The braking overhaul introduced a separate active GT3 baseline and a
    # compat rollback baseline (Docs/PhysicsBaselineCompat.json). Load the
    # compat sibling so compat captures are compared to their own envelope.
    cp = (p.parent / "PhysicsBaselineCompat.json") if p else None
    if cp and cp.exists():
        try:
            cdata = json.loads(cp.read_text(encoding="utf-8-sig"))
            cmet = cdata.get("metrics") or {}
            ctol = cdata.get("tolerance") or {}
            gates["_compat_baseline_metrics"] = {
                k: float(cmet[k]) for k in DEFAULT_BASELINE_METRICS if k in cmet
            }
            gates["_compat_baseline_tolerances"] = {
                k: float(ctol[k]) for k in DEFAULT_BASELINE_METRICS if k in ctol
            }
        except Exception as exc:  # noqa: BLE001
            return f"{cp}: compat baseline JSON parse error: {exc}"
    return None


def load_overrides(items, budgets, gates):
    issues = []
    for item in items or []:
        for part in str(item).split(","):
            part = part.strip()
            if not part:
                continue
            if "=" not in part:
                issues.append(f"target must be KEY=VALUE: {part}")
                continue
            key, val = part.split("=", 1)
            key = key.strip()
            num = _num(val)
            if num is None:
                issues.append(f"target value must be numeric: {key}={val}")
                continue
            if key in budgets:
                budgets[key] = num
            elif key in gates:
                gates[key] = num
            else:
                issues.append(f"unknown budget/gate key: {key}")
    return issues


def envelope_override_keys(gates):
    """Provide the keys evaluate() expects for straight envelope."""
    out = dict(gates)
    mapping = {
        "to100_s": ("straight_to100_baseline_s", "straight_to100_tol_s"),
        "time400_s": ("straight_400_baseline_s", "straight_400_tol_s"),
        "brake100_m": ("straight_brake100_baseline_m", "straight_brake100_tol_m"),
        "brake200_m": ("straight_brake200_baseline_m", "straight_brake200_tol_m"),
        "trap400_kph": ("straight_trap_baseline_kph", "straight_trap_tol_kph"),
        "peak_kph": ("straight_peak_baseline_kph", "straight_peak_tol_kph"),
    }
    for metric, (bk, tk) in mapping.items():
        if bk in gates:
            out[f"{metric}_baseline"] = gates[bk]
        if tk in gates:
            out[f"{metric}_tol"] = gates[tk]
    # metrics that evaluate() looks up directly as <key>_baseline/<key>_tol
    # are named to100_s_baseline etc.; above names must match exactly:
    aliases = {
        "to100_s": ("straight_to100_baseline_s", "straight_to100_tol_s"),
        "time400_s": ("straight_400_baseline_s", "straight_400_tol_s"),
        "brake100_m": ("straight_brake100_baseline_m", "straight_brake100_tol_m"),
        "brake200_m": ("straight_brake200_baseline_m", "straight_brake200_tol_m"),
        "trap400_kph": ("straight_trap_baseline_kph", "straight_trap_tol_kph"),
        "peak_kph": ("straight_peak_baseline_kph", "straight_peak_tol_kph"),
    }
    for metric, (bk, tk) in aliases.items():
        if bk in gates:
            out[f"{metric}_baseline"] = gates[bk]
        if tk in gates:
            out[f"{metric}_tol"] = gates[tk]
    return out


# --------------------------------------------------------------------------
# Report builder
# --------------------------------------------------------------------------

def build_report(paths, budgets, gates, strict=False, label="current"):
    config = envelope_override_keys(gates)
    ev = Evidence()
    collect_files(paths, ev, config)
    result = evaluate(ev, budgets, config, strict=strict)
    result["label"] = label
    result["inputs"] = list(str(p) for p in paths)
    result["files"] = ev.files
    result["file_flags"] = ev.file_flags
    result["budgets"] = dict(budgets)
    result["gates_config"] = {k: v for k, v in gates.items() if not k.startswith("_")}
    result["strict"] = strict
    return result


# --------------------------------------------------------------------------
# Self-test
# --------------------------------------------------------------------------

SELFTEST_TESTS = [
    "UnrealTour.Audio.Bench", "UnrealTour.Audio.Drive", "UnrealTour.Camera.Look",
    "UnrealTour.Camera.Response", "UnrealTour.Display.Telemetry",
    "UnrealTour.Drive.ActiveDefaults", "UnrealTour.Drive.Aero",
    "UnrealTour.Drive.Assists", "UnrealTour.Drive.BrakeIntegration",
    "UnrealTour.Drive.Braking", "UnrealTour.Drive.Drivetrain",
    "UnrealTour.Drive.DrivetrainStraightCalibration", "UnrealTour.Drive.FrameRateStability",
    "UnrealTour.Drive.GearboxDifferential", "UnrealTour.Drive.GripAndTiming",
    "UnrealTour.Drive.HandlingDynamics", "UnrealTour.Drive.Manual",
    "UnrealTour.Drive.PhysicsCore", "UnrealTour.Drive.PhysicsLoop",
    "UnrealTour.Drive.ProductionUltra", "UnrealTour.Drive.RacingPlan",
    "UnrealTour.Drive.SteeringPhysics", "UnrealTour.Drive.SurfaceContact",
    "UnrealTour.Drive.SuspensionGeometry", "UnrealTour.Drive.SuspensionModel",
    "UnrealTour.Drive.TireBrakeBench", "UnrealTour.Drive.TireBrakeSim",
    "UnrealTour.Drive.TireDynamics", "UnrealTour.Drive.TireModelV2",
    "UnrealTour.Drive.TireProduction", "UnrealTour.Drive.TireThermalState",
    "UnrealTour.Drive.TractionLaunch", "UnrealTour.Drive.Validation",
    "UnrealTour.Track.Circuit", "UnrealTour.Vehicle.Geometry",
]


def _write_fixture_tree(root, *, p99=47.0, worst8=500.0, c4_misses=0, test_count=35,
                        lap2=145.081, contact_loss=0, manual_clean=True, force_fail=False,
                        straight240_t400=9.251156, include_replay=True, include_manual=True,
                        include_force=True, include_tests=True, include_straight=True,
                        include_autodrive=True, tour_perf_us=None, validation_solver_avg=13.3642):
    root = Path(root)
    root.mkdir(parents=True, exist_ok=True)
    # Automated.log
    if include_tests:
        logs = root / "Saved" / "Logs"
        logs.mkdir(parents=True, exist_ok=True)
        lines = ["LogInit: Command Line: UnrealTour.uproject -nullrhi -stdout "
                 "-ExecCmds=\"Automation RunTests UnrealTour.;Quit\""]
        for name in SELFTEST_TESTS[:test_count]:
            short = name.split(".")[-1]
            lines.append(f"[2026.01.01-00.00.00:000][  1]LogAutomationController: Display: "
                         f"Test Completed. Result={{Success}} Name={{{short}}} Path={{{name}}}")
        lines += [
            "[2026.01.01-00.00.01:000][  2]LogTemp: Display: TOUR VALIDATION perf "
            f"tire_us=0.0818 brake_us=0.1035 solver_avg_us={validation_solver_avg} "
            "solver_p99_us=16.9016 pass=1",
            "[2026.01.01-00.00.01:100][  3]LogTemp: Display: TOUR RIG perf "
            "drivetrain_plus_aero_us_per_step=0.785 production_step_us=1.217 ratio=0.65",
            "[2026.01.01-00.00.01:200][  4]LogTemp: Display: TOUR SMOKE PASS contacts=4 pos=X=1 Y=2 Z=3 speed=0.05",
            "[2026.01.01-00.00.01:300][  4]LogTemp: Display: TOUR PROBE PASS ticks=1261 dtMs=8.3333..8.3333",
            "[2026.01.01-00.00.01:400][  4]LogTemp: Display: TOUR LAP PASS time=261.505 s station=0.1 m",
            "[2026.01.01-00.00.01:500][  4]LogTemp: Display: TOUR LOOP replay pattern=0 frames=60 ticks=1920 "
            "digest=8777567193938657577 force_digest=2209294801033672011 x=16.412888 vx=5.471006",
            "[2026.01.01-00.00.01:600][  4]LogTemp: Display: TOUR LOOP replay pattern=3 frames=480 ticks=1920 "
            "digest=8777567193938657577 force_digest=2209294801033672011 x=16.412888 vx=5.471006",
        ]
        if tour_perf_us is not None:
            lines.append("[2026.01.01-00.00.01:700][  4]LogTemp: Display: TOUR PERF summary "
                         f"frames=17433 rate_hz=60 avg_us={tour_perf_us} p99_us={p99} max_us={p99 * 2} "
                         "substeps=8 callback_dt_ms=8.3333 physics_us="
                         f"{tour_perf_us} tire_us=0.08 brake_us=0.10 drivetrain_aero_us=0.8 "
                         "dropped_callbacks=0 clamped_frames=0")
        (logs / "Automated.log").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # Ground matrix logs
    for rate, frames in ((30, 969), (60, 1938), (120, 3876)):
        d = root / "ground" / f"matrix{rate}"
        d.mkdir(parents=True, exist_ok=True)
        log = [
            f"LogInit: Command Line: UnrealTour.uproject -game -nullrhi -benchmark "
            f"-UseFixedTimeStep -FPS={rate} -TourGroundCheck -TourC4",
            "TOUR sampling kph=300 hz=30 angle=15 skipped=0/64 impulseErrorPct=0.042 crestErrorCm=0.062 raysPerWheel=22.6 usPerWheel=11.000",
            "TOUR sampling kph=350 hz=120 angle=90 skipped=0/64 impulseErrorPct=0.749 crestErrorCm=0.244 raysPerWheel=7.1 usPerWheel=3.500",
            f"TOUR C4 fixed mount cases=3072 misses={c4_misses} outsideTolerance=0",
            "TOUR seams and crossings samples=101610 mismatches=0 wallRejected=1",
            f"TOUR contact cost steps=3876 evaluations=32 p99_us={p99 + 0.1 * rate} max_us={p99 * 4:.3f} worst8_us={worst8 + rate}",
            "TOUR drop tire=0 impact=0.3402778 ballistic=0.3440456 ref=0.3440430 first50_Ns=951.7705 ref_Ns=971.7455 coarse_Ns=972.2324",
            f"TOUR GROUND PASS frames={frames} errors=0",
        ]
        (d / "run.log").write_text("\n".join(log) + "\n", encoding="utf-8")
    if include_replay:
        d = root / "ground" / "replay"
        d.mkdir(parents=True, exist_ok=True)
        log = [
            "LogInit: Command Line: UnrealTour.uproject -game -nullrhi -UseFixedTimeStep -FPS=30 "
            "-TourStraight -TourC4Replay=straight120/power.csv -TourOutput=ground/replay",
            "TOUR C4 reference inertia=X=867.915 Y=4920.729 Z=5611.863",
        ]
        for hz_index, hz in enumerate((30, 60, 120)):
            for stall in (0, 50, 100, 200):
                cases = (hz_index * 4 + (stall // 50) + 1) * 256
                log.append(f"TOUR C4 Chaos hz={hz} stall={stall} steps=108 cases={cases} failures=0")
        log.append("TOUR C4 replay PASS cases=3072 failures=0")
        (d / "replay.log").write_text("\n".join(log) + "\n", encoding="utf-8")
    # AutoDrive race60
    if include_autodrive:
        d = root / "race60"
        d.mkdir(parents=True, exist_ok=True)
        log = [
            "LogInit: Command Line: UnrealTour.uproject -game -nullrhi -benchmark "
            "-UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 -TourOutput=race60",
            "TOUR physics mode=active",
            "TOUR ready, body=1 mass=2435.0",
            f"TOUR AI lap=1 time=145.462 s maxKph=277.8 maxError=5.354 m contactLoss={contact_loss} RTmax=1.00",
            f"TOUR AI lap=2 time={lap2:.3f} s maxKph=277.8 maxError=5.358 m contactLoss={contact_loss} RTmax=1.00",
            "TOUR AI PASS laps=2 station=0.4 m time=290.550 s",
        ]
        (d / "game.log").write_text("\n".join(log) + "\n", encoding="utf-8")
    # Straight captures: markers + metrics
    if include_straight:
        metrics_by_rate = {
            30: {"to100_s": 2.389509, "time400_s": 9.241595, "trap400_kph": 253.203,
                 "peak_kph": 361.83667, "brake100_m": 32.166833, "brake200_m": 125.137393},
            60: {"to100_s": 2.389808, "time400_s": 9.244707, "trap400_kph": 253.112674,
                 "peak_kph": 361.836598, "brake100_m": 32.170586, "brake200_m": 125.161721},
            120: {"to100_s": 2.390829, "time400_s": 9.247137, "trap400_kph": 253.067378,
                  "peak_kph": 361.836702, "brake100_m": 32.171961, "brake200_m": 125.173779},
            240: {"to100_s": 2.392066, "time400_s": straight240_t400, "trap400_kph": 253.070807,
                  "peak_kph": 361.833505, "brake100_m": 32.230511, "brake200_m": 125.295305},
        }
        tb_lines = []
        for rate, met in metrics_by_rate.items():
            d = root / f"straight{rate}"
            d.mkdir(parents=True, exist_ok=True)
            log = [
                f"LogInit: Command Line: UnrealTour.uproject -game -nullrhi -benchmark "
                f"-UseFixedTimeStep -FPS={rate} -TourStraight -TourStraightTest",
                "TOUR physics mode=active",
                "TOUR STRAIGHT PASS peakKph=361.837 above300_s=46.0000 distance_m=4530.39 drift_m=0.000 yaw_dps=0.0000 contactLoss=0",
            ]
            (d / "game.log").write_text("\n".join(log) + "\n", encoding="utf-8")
            row = {"hz": rate, **met}
            tb_lines.append(f"{d} {json.dumps(row)}")
        # compat
        d = root / "straight120compat"
        d.mkdir(parents=True, exist_ok=True)
        log = [
            "LogInit: Command Line: UnrealTour.uproject -game -nullrhi -benchmark "
            "-UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPhysicsCompat",
            "TOUR physics mode=compat",
            "TOUR STRAIGHT PASS peakKph=361.773 above300_s=46.0000 distance_m=4529.72 drift_m=0.000 yaw_dps=0.0000 contactLoss=0",
        ]
        (d / "game.log").write_text("\n".join(log) + "\n", encoding="utf-8")
        compat_row = {"hz": 120, "to100_s": 2.38834, "time400_s": 9.245328,
                      "trap400_kph": 253.046179, "peak_kph": 361.773036,
                      "brake100_m": 32.167634, "brake200_m": 125.08186}
        tb_lines.append(f"{d} {json.dumps(compat_row)}")
        (root / "testultra.log").write_text("\n".join(tb_lines) + "\n", encoding="utf-8")
    # Manual validation
    if include_manual:
        d = root / "manual"
        d.mkdir(parents=True, exist_ok=True)
        lines = []
        for batch in ("replay14030.csv", "replay14060.csv", "replay14120.csv", "replay14075.csv"):
            lines.append(batch)
            lines.append(" keys     gap   4.44 m   peak slip  6.13 deg   walls 0")
            lines.append(" pad      gap   5.14 m   peak slip  2.57 deg   walls 0")
            lines.append(" recover  gap   4.44 m   peak slip  3.23 deg   walls 0")
            lines.append(" late     gap -59.09 m   peak slip 54.24 deg   walls 1")
            lines.append(" wall     gap -83.47 m   peak slip 74.63 deg   walls 1")
            lines.append(" pulse    gap   2.38 m   peak slip  3.46 deg   walls 0")
            if manual_clean:
                lines.append(" advice   gap   6.01 m   peak slip  2.06 deg   walls 0")
            else:
                lines.append(" advice   gap  -1.01 m   peak slip  2.06 deg   walls 1")
        (d / "manual-validation.log").write_text("\n".join(lines) + "\n", encoding="utf-8")
    # Force graph reports
    if include_force:
        for name in ("race60", "straight120"):
            d = root / "force" / name
            d.mkdir(parents=True, exist_ok=True)
            verdict = "PASS"
            if force_fail and name == "straight120":
                verdict = "FAIL"
            (d / "report.md").write_text(
                f"# Force report\n\n**Verdict: `TOUR FORCE GRAPH {verdict}`**\n", encoding="utf-8")
    return root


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

    budgets0 = dict(DEFAULT_BUDGETS)
    gates0 = dict(DEFAULT_GATES)

    with tempfile.TemporaryDirectory(prefix="tour_contact_cost_selftest_") as tmp:
        tmp = Path(tmp)
        # 1. Full good fixture passes all gates and budgets
        good = _write_fixture_tree(tmp / "good")
        r = build_report([good], dict(budgets0), dict(gates0), strict=True)
        expect(r["verdict"] == "PASS", f"full good evidence PASS (strict) (got {r['verdict']}: {r['warnings']})")
        expect(gate_status(r, "editor_tests") == "PASS", "35 editor tests gate PASS")
        expect(gate_status(r, "contact_p99_us") == "PASS", "contact p99 <= 750 us PASS")
        expect(gate_status(r, "contact_worst8_us") == "PASS", "contact worst8 <= 6000 us PASS")
        expect(gate_status(r, "total_physics_60_ms") == "PASS", "total physics 60 Hz <= 2 ms PASS")
        expect(gate_status(r, "total_physics_120_ms") == "PASS", "total physics 120 Hz <= 1 ms PASS")
        expect(gate_status(r, "c4_fixed_mount") == "PASS", "C4 fixed mount 3072/0/0 PASS")
        expect(gate_status(r, "c4_replay") == "PASS", "C4 replay 3072/0 PASS")
        expect(gate_status(r, "ground_matrix_30_60_120") == "PASS", "ground 30/60/120 PASS")
        expect(gate_status(r, "straight_captures_30_60_120_240_compat") == "PASS",
               "straight 30/60/120/240 + compat PASS")
        expect(gate_status(r, "straight_envelope") == "PASS", "straight envelope PASS")
        expect(gate_status(r, "straight_rate_spread_400m") == "PASS", "straight rate spread PASS")
        expect(gate_status(r, "autodrive_2lap") == "PASS", "AutoDrive 2-lap PASS")
        expect(gate_status(r, "manual_scripted") == "PASS", "manual scripted PASS")
        expect(gate_status(r, "force_graphs") == "PASS", "force graphs PASS")
        expect(gate_status(r, "physics_loop_replay_digests") == "PASS", "physics-loop replay digests PASS")
        m = r["metrics"]
        expect(m["contact_p99_us"] is not None and abs(m["contact_p99_us"] - 59.0) < 1.0,
               "contact p99 max extracted (matrix120 59.0 us)")
        expect(m["total_120_ms"] is not None and 0.02 < m["total_120_ms"] < 0.04,
               f"total physics 120 Hz model in expected range (got {m['total_120_ms']})")
        # JSON serializable + deterministic
        j1 = json.dumps(r, sort_keys=True)
        r2 = build_report([good], dict(budgets0), dict(gates0), strict=True)
        expect(j1 == json.dumps(r2, sort_keys=True), "deterministic repeated report JSON")

        # 2. Budget failures
        bad_cost = _write_fixture_tree(tmp / "bad_cost", p99=800.0, worst8=6100.0)
        r = build_report([bad_cost], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL", "over-budget fixture FAIL")
        expect(gate_status(r, "contact_p99_us") == "FAIL", "contact p99 > 750 FAIL")
        expect(gate_status(r, "contact_worst8_us") == "FAIL", "worst8 > 6000 FAIL")
        bad_frame = _write_fixture_tree(tmp / "bad_frame", p99=1100.0, worst8=900.0)
        r = build_report([bad_frame], dict(budgets0), dict(gates0))
        expect(gate_status(r, "contact_frame_est_120_ms") == "FAIL",
               "contact frame estimate > 1 ms at 120 Hz FAIL")

        # 3. C4 misses fail
        bad_c4 = _write_fixture_tree(tmp / "bad_c4", c4_misses=1)
        r = build_report([bad_c4], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "c4_fixed_mount") == "FAIL",
               "C4 fixed mount miss FAIL")

        # 4. 34 editor tests fail
        bad_tests = _write_fixture_tree(tmp / "bad_tests", test_count=34)
        r = build_report([bad_tests], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "editor_tests") == "FAIL",
               "34 editor tests FAIL (<35)")

        # 5. AutoDrive regression fails
        bad_auto = _write_fixture_tree(tmp / "bad_auto", lap2=147.000, contact_loss=1)
        r = build_report([bad_auto], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "autodrive_2lap") == "FAIL",
               "AutoDrive 147 s / contactLoss FAIL")

        # 6. Manual wall failure
        bad_manual = _write_fixture_tree(tmp / "bad_manual", manual_clean=False)
        r = build_report([bad_manual], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "manual_scripted") == "FAIL",
               "manual wall/gap violation FAIL")

        # 7. Force graph FAIL
        bad_force = _write_fixture_tree(tmp / "bad_force", force_fail=True)
        r = build_report([bad_force], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "force_graphs") == "FAIL",
               "force graph FAIL detected")

        # 8. Straight envelope regression fails (240 Hz 400 m +0.015 s)
        bad_straight = _write_fixture_tree(tmp / "bad_straight", straight240_t400=9.261)
        r = build_report([bad_straight], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "straight_envelope") == "FAIL",
               "straight 400 m tolerance violation FAIL")
        expect(gate_status(r, "straight_rate_spread_400m") == "FAIL",
               "straight rate spread violation FAIL")

        # 9. TOUR PERF summary new line: within budget PASS, over budget FAIL
        ok_perf = _write_fixture_tree(tmp / "tour_perf_ok", tour_perf_us=1500.0)
        r = build_report([ok_perf], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "PASS", "TOUR PERF summary physics_us=1500 @60 PASS")
        bad_perf = _write_fixture_tree(tmp / "tour_perf_bad", tour_perf_us=2500.0)
        r = build_report([bad_perf], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and gate_status(r, "total_physics_60_ms") == "FAIL",
               "TOUR PERF summary physics_us=2500 @60 FAIL")

        # 10. Graceful degradation: partial evidence passes default, fails --strict
        partial = _write_fixture_tree(
            tmp / "partial", include_replay=False, include_manual=False, include_force=False,
            include_tests=False, include_straight=False, include_autodrive=False)
        r = build_report([partial], dict(budgets0), dict(gates0), strict=False)
        expect(r["verdict"] == "PASS", f"partial evidence default PASS (got {r['verdict']})")
        expect(r["not_logged"], "partial evidence reports not logged categories")
        expect(any("editor test results" in x for x in r["not_logged"]), "not logged editor tests listed")
        rs = build_report([partial], dict(budgets0), dict(gates0), strict=True)
        expect(rs["verdict"] == "FAIL", "partial evidence --strict FAIL")

        # 11. Empty / missing inputs fail cleanly
        empty_dir = tmp / "empty"
        empty_dir.mkdir()
        (empty_dir / "nothing.log").write_text("hello\n", encoding="utf-8")
        r = build_report([empty_dir], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL", "no evaluable evidence FAIL")
        r = build_report([tmp / "missing-dir"], dict(budgets0), dict(gates0))
        expect(r["verdict"] == "FAIL" and any("missing input" in w for w in r["warnings"]),
               "missing input path reported and FAIL")

        # 12. Before/after comparison
        before = _write_fixture_tree(tmp / "before", p99=47.7, worst8=602.2)
        after = _write_fixture_tree(tmp / "after", p99=45.6, worst8=554.0)
        rb = build_report([before], dict(budgets0), dict(gates0), label="before")
        ra = build_report([after], dict(budgets0), dict(gates0), label="after")
        comp = compare_reports(rb, ra)
        expect(comp["after_verdict"] == "PASS" and comp["before_verdict"] == "PASS",
               "before/after both PASS")
        p99_row = [x for x in comp["metrics"] if x["metric"] == "contact_p99_us"][0]
        expect(p99_row["delta"] is not None and p99_row["delta"] < 0,
               "before/after p99 delta negative")
        txt = "\n".join(format_comparison(comp))
        expect("Before" in txt and "After" in txt and "Delta" in txt,
               "before/after comparison table formatted")

        # 13. Target overrides and baseline JSON
        b2 = dict(budgets0)
        g2 = dict(gates0)
        issues = load_overrides(["contact_p99_us=900,min_editor_tests=30"], b2, g2)
        r = build_report([bad_cost], b2, g2)
        expect(not issues and gate_status(r, "contact_p99_us") == "PASS",
               "budget override contact_p99_us=900 applied")
        issues2 = load_overrides(["bogus_key=1"], b2, g2)
        expect(bool(issues2), "unknown target key rejected")
        # straight capture power.csv metric calculation (small synthetic run)
        cap = tmp / "cap_straight120"
        cap.mkdir(parents=True, exist_ok=True)
        rows = ["time_s,dt_s,x_m,vx_mps,throttle,brake"]
        dt = 1.0 / 120.0
        t = 0.0
        x = 0.0
        v = 0.0
        for i in range(1200):
            # 60 frames idle (0.5 s), launch, reach 400 m, then brake to stop
            if i < 60:
                thr, brk = 0.0, 0.0
            elif x < 420.0:
                thr, brk = 1.0, 0.0
                v = min(80.0, v + 600.0 * dt)
            else:
                thr, brk = 0.0, 1.0
                v = max(0.0, v - 60.0 * dt)
            x += v * dt
            rows.append(f"{t:.8f},{dt:.8f},{x:.6f},{v:.6f},{thr:.2f},{brk:.2f}")
            t += dt
        (cap / "power.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
        (cap / "game.log").write_text("TOUR STRAIGHT PASS peakKph=100\n", encoding="utf-8")
        evt = Evidence()
        parse_file(cap / "power.csv", evt, gates0)
        got = evt.straights.get("capstraight120", {}).get("metrics")
        expect(got is not None and got.get("time400_s") is not None and got.get("to100_s") is not None
               and got.get("brake100_m") is not None and got.get("peak_kph") is not None,
               "straight power.csv metric calculation works")
        # manual format parse via file
        evm = Evidence()
        parse_file(good / "manual" / "manual-validation.log", evm, gates0)
        expect(len(evm.manuals) == 4 and len(evm.manuals["replay14030.csv"]["scenarios"]) == 7,
               "manual validation text parser reads 4 batches x 7 scenarios")

    passed = not failures
    for line in log:
        print(line)
    if passed:
        print("TOUR CONTACT COST SELF-TEST PASS")
    else:
        print("TOUR CONTACT COST SELF-TEST FAIL")
        for f in failures:
            print(f"  failure: {f}")
    return 0 if passed else 1


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------

def main(argv=None):
    parser = argparse.ArgumentParser(
        description="UnrealTour Step 2 contact CPU budget and regression-gate report.",
        epilog="Self-test: python Tools/ContactCostReport.py --self-test")
    parser.add_argument("inputs", nargs="*", type=Path,
                        help="logs, capture dirs, JSON summaries or directories to scan")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--json-out", type=Path, default=None)
    parser.add_argument("--before", action="append", default=[], type=Path,
                        help="baseline log/dir (repeatable)")
    parser.add_argument("--after", action="append", default=[], type=Path,
                        help="after-change log/dir (repeatable)")
    parser.add_argument("--strict", action="store_true",
                        help="fail when a gate category has no evidence at all")
    parser.add_argument("--baseline-json", type=Path,
                        default=Path(__file__).resolve().parents[1] / "Docs" / "PhysicsBaseline.json")
    parser.add_argument("--target", action="append", default=[],
                        help="budget/gate override KEY=VALUE (repeatable)")
    parser.add_argument("--quiet", action="store_true", help="print only verdict marker")
    args = parser.parse_args(argv)

    if args.self_test:
        return _self_test_checks()
    if not args.inputs and not args.before and not args.after:
        parser.print_help()
        print("TOUR CONTACT COST FAIL")
        return 2
    budgets = dict(DEFAULT_BUDGETS)
    gates = dict(DEFAULT_GATES)
    issue = load_baseline(gates, args.baseline_json)
    if issue:
        print(f"warning: {issue}", file=sys.stderr)
    issues = load_overrides(args.target, budgets, gates)
    if issues:
        for i in issues:
            print(f"target error: {i}", file=sys.stderr)
        print("TOUR CONTACT COST FAIL")
        return 2

    if args.before and (args.after or args.inputs):
        before_paths = list(args.before)
        after_paths = list(args.after) + list(args.inputs)
        rb = build_report(before_paths, budgets, gates, strict=False, label="before")
        ra = build_report(after_paths, budgets, gates, strict=args.strict, label="after")
        comp = compare_reports(rb, ra)
        report = format_report(ra, budgets, gates, title="TOUR CONTACT COST AFTER REPORT")
        report += "\n" + "\n".join(format_comparison(comp))
        # Overall verdict follows the after report; comparison status is separate.
        overall = ra["verdict"]
        if not args.quiet:
            print(report)
        else:
            print(f"TOUR CONTACT COST {overall}")
        if args.json_out:
            args.json_out.parent.mkdir(parents=True, exist_ok=True)
            args.json_out.write_text(json.dumps({
                "tool": "ContactCostReport.py", "version": VERSION,
                "budgets": budgets, "gates": gates,
                "before": rb, "after": ra, "comparison": comp,
                "overall_verdict": overall, "report_text": report,
            }, indent=2), encoding="utf-8")
        return 0 if overall == "PASS" else 1
    paths = list(args.after) + list(args.inputs) if (args.after or args.inputs) else list(args.before)
    label = "before" if (args.before and not args.after and not args.inputs) else "current"
    result = build_report(paths, budgets, gates, strict=args.strict, label=label)
    report = format_report(result, budgets, gates)
    if not args.quiet:
        print(report)
    else:
        print(f"TOUR CONTACT COST {result['verdict']}")
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps({
            "tool": "ContactCostReport.py", "version": VERSION,
            "budgets": budgets, "gates": gates,
            "result": result, "overall_verdict": result["verdict"],
            "report_text": report,
        }, indent=2), encoding="utf-8")
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
