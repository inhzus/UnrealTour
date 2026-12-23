"""Drivetrain and aero telemetry/benchmark harness.

Parses machine-readable rows emitted by the UnrealTour automation tests:
  TOUR AERO ...        (UnrealTour.Drive.Aero)
  TOUR DRIVETRAIN ...  (Drivetrain, GearboxDifferential, TractionLaunch)
  TOUR RIG ...         (DrivetrainStraightCalibration + perf)
  TOUR PERF ...        (optional external rows)

Subcommands:
  report <log> [--json out.json] [--out out.md]
      Group parsed rows by subsystem/subgroup, print Markdown tables.
  compare <before_dir> <after_dir> [--json out.json]
      Measure two `-TourStraight -TourStraightTest` captures (game.log +
      power.csv) with the same method as Tools/TestUltra.py and print a
      before/after delta table.
  check <log>
      Validate the rig straight-line rows against the documented SU7 Ultra
      calibration envelope and print PASS/FAIL per rate.

Python 3 standard library only.
"""
import argparse
import csv
import importlib.util
import json
import math
import re
import sys
from pathlib import Path

BASELINE = {
    "to100": 2.388,
    "to200": 5.839,
    "to300": 13.992,
    "to350": 23.214,
    "t400": 9.245,
    "trap_kph": 253.05,
    "peak_kph": 361.773,
    "brake100": 32.17,
    "brake200": 125.08,
}

ROW = re.compile(r"TOUR (AERO|DRIVETRAIN|RIG|PERF)\s+(\S+)\s+(.*)$")
KV = re.compile(r"([A-Za-z0-9_]+)=([^\s]+)")


def parse_log(path):
    groups = {}
    for line in Path(path).read_text(errors="replace").splitlines():
        m = ROW.search(line)
        if not m:
            continue
        group, subgroup, rest = m.group(1), m.group(2), m.group(3)
        values = {}
        for k, v in KV.findall(rest):
            try:
                values[k] = float(v)
            except ValueError:
                values[k] = v
        bucket = groups.setdefault(group, {}).setdefault(subgroup, [])
        row = dict(values)
        # Drop the long timestamp prefix duplicates emitted by the log wrapper.
        if row not in bucket:
            bucket.append(row)
    return groups


def fmt(value):
    if isinstance(value, float):
        if value == 0:
            return "0"
        if abs(value) >= 1000:
            return f"{value:.1f}"
        if abs(value) >= 1:
            return f"{value:.4f}".rstrip("0").rstrip(".")
        return f"{value:.6g}"
    return str(value)


def markdown_table(rows):
    if not rows:
        return ""
    keys = []
    for r in rows:
        for k in r:
            if k not in keys:
                keys.append(k)
    lines = ["| " + " | ".join(keys) + " |", "|" + "|".join(["---"] * len(keys)) + "|"]
    for r in rows:
        lines.append("| " + " | ".join(fmt(r.get(k, "")) for k in keys) + " |")
    return "\n".join(lines) + "\n"


def report(log, json_out=None, out_md=None, only=None):
    groups = parse_log(log)
    chunks = [f"# Drivetrain and aero benchmark report\n\nSource log: `{log}`\n"]
    for group in ("AERO", "DRIVETRAIN", "RIG", "PERF"):
        if group not in groups or (only and group not in only):
            continue
        chunks.append(f"\n## {group}\n")
        for subgroup, rows in groups[group].items():
            chunks.append(f"\n### {subgroup} ({len(rows)} rows)\n\n")
            chunks.append(markdown_table(rows))
    text = "".join(chunks)
    if out_md:
        Path(out_md).write_text(text)
    if json_out:
        Path(json_out).write_text(json.dumps(groups, indent=2))
    print(text)


def load_measure():
    path = Path(__file__).with_name("TestUltra.py")
    spec = importlib.util.spec_from_file_location("TestUltra", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.measure


def compare(before_dir, after_dir, json_out=None):
    measure = load_measure()
    a = measure(Path(before_dir))
    b = measure(Path(after_dir))
    keys = [
        "hz", "to100_s", "to200_s", "to300_s", "to350_s", "time400_s", "trap400_kph",
        "peak_kph", "terminal_kph", "brake100_m", "brake200_m", "coast10_kph",
        "coast350_320_s", "peak_dc_kW", "regen_peak_kW", "end_soc", "drift_m", "yaw_dps",
    ]
    lines = [
        "| Metric | Before | After | Delta |",
        "|---|---:|---:|---:|",
    ]
    result = {"before": a, "after": b, "delta": {}}
    for k in keys:
        if k not in a or k not in b:
            continue
        d = b[k] - a[k]
        result["delta"][k] = d
        lines.append(f"| {k} | {a[k]} | {b[k]} | {d:+.6g} |")
    text = "\n".join(lines) + "\n"
    print(text)
    if json_out:
        Path(json_out).write_text(json.dumps(result, indent=2))


def check(log):
    groups = parse_log(log)
    rows = groups.get("RIG", {}).get("straight", [])
    if not rows:
        print("No TOUR RIG straight rows found")
        return 1
    bands = {
        "to100": 0.06, "to200": 0.10, "to300": 0.25, "to350": 0.40,
        "t400": 0.08, "trap_kph": 1.5, "peak_kph": 1.0,
        "brake100": 0.6, "brake200": 2.0,
    }
    ok = True
    for r in sorted(rows, key=lambda x: x.get("hz", 0)):
        failures = []
        for key, band in bands.items():
            if key in r and abs(r[key] - BASELINE[key]) > band:
                failures.append(f"{key}={r[key]} vs {BASELINE[key]}")
        status = "PASS" if not failures else "FAIL: " + ", ".join(failures)
        ok = ok and not failures
        print(f"rig hz={r.get('hz', 0):.0f} to100={r.get('to100', 0):.4f} "
              f"time400={r.get('t400', 0):.4f} trap={r.get('trap_kph', 0):.3f} "
              f"peak={r.get('peak_kph', 0):.3f} brake100={r.get('brake100', 0):.3f} "
              f"brake200={r.get('brake200', 0):.3f} -> {status}")
    return 0 if ok else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = parser.add_subparsers(dest="cmd", required=True)
    p_rep = sub.add_parser("report")
    p_rep.add_argument("log", type=Path)
    p_rep.add_argument("--json", type=Path)
    p_rep.add_argument("--out", type=Path)
    p_rep.add_argument("--only", nargs="*")
    p_cmp = sub.add_parser("compare")
    p_cmp.add_argument("before", type=Path)
    p_cmp.add_argument("after", type=Path)
    p_cmp.add_argument("--json", type=Path)
    p_chk = sub.add_parser("check")
    p_chk.add_argument("log", type=Path)
    args = parser.parse_args()
    if args.cmd == "report":
        report(args.log, args.json, args.out, args.only)
    elif args.cmd == "compare":
        compare(args.before, args.after, args.json)
    elif args.cmd == "check":
        raise SystemExit(check(args.log))


if __name__ == "__main__":
    main()
