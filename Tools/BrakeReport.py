"""Generate a markdown summary of braking-overhaul validation artifacts.

Reads the final artifacts produced by Check.cmd, Measure.cmd, the straight
captures, the stop bench CSV, the AutoDrive capture and the ground check log,
and writes a compact markdown report suitable for a PR/owner handoff.

Python 3 standard library only. Missing artifacts are reported as unavailable
rather than failing the run, so the tool works at any validation stage.
"""
import argparse
import csv
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def read(path, default=""):
    try:
        return Path(path).read_text(errors="replace")
    except OSError:
        return default


def parse_straight_analysis(path):
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None
    rows = {}
    for item in data if isinstance(data, list) else [data]:
        folder = item.get("folder", "")
        m = re.search(r"straight\d+", folder)
        key = m.group(0) if m else folder
        rows[key] = item
    return rows


def parse_bench(path):
    groups = {}
    try:
        with Path(path).open(newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                groups.setdefault(row["path"], {})[row["metric"]] = float(row["value"])
    except OSError:
        return {}
    return groups


def parse_race(path):
    text = read(path)
    out = {}
    for line in text.splitlines():
        m = re.search(r"Lap (\d+) ([\d.]+) s.*peak ([\d.]+) km/h.*min gap ([\d.]+) m", line)
        if m:
            out[int(m.group(1))] = {"lap_s": float(m.group(2)), "peak_kph": float(m.group(3)),
                                    "min_gap_m": float(m.group(4))}
    return out


def parse_check(path):
    text = read(path)
    lines = {}
    for line in text.splitlines():
        for key, pattern in (
            ("smoke", r"(TOUR SMOKE (?:PASS|FAIL)[^\n]*)"),
            ("probe", r"(TOUR PROBE (?:PASS|FAIL)[^\n]*)"),
            ("lap", r"(TOUR LAP (?:PASS|FAIL)[^\n]*)"),
            ("ai", r"(TOUR AI (?:PASS|FAIL)[^\n]*)"),
        ):
            m = re.search(pattern, line)
            if m and key not in lines:
                lines[key] = m.group(1).strip()
    lines["tests_success"] = len(re.findall(r"Test Completed\. Result=\{Success\}", text))
    lines["tests_fail"] = len(re.findall(r"Test Completed\. Result=\{Fail\}", text))
    return lines


def parse_ground(path):
    text = read(path)
    passes = re.findall(r"TOUR GROUND PASS frames=(\d+) errors=(\d+)", text)
    fixed = re.findall(r"TOUR C4 fixed mount cases=(\d+) misses=(\d+) outsideTolerance=(\d+)", text)
    seams = re.findall(r"TOUR seams and crossings samples=(\d+) mismatches=(\d+)", text)
    return {"passes": passes, "c4_fixed": fixed, "seams": seams}


def fmt(value, digits=2):
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


def build_report(final_dir):
    final_dir = Path(final_dir)
    out = []
    out.append("# Braking overhaul validation summary")
    out.append("")
    out.append(f"Artifacts root: `{final_dir}`")
    out.append("")

    check = parse_check(final_dir / "check.log")
    out.append("## Check.cmd")
    if check.get("smoke") or check.get("tests_success"):
        out.append(f"- Automation tests: **{check.get('tests_success', 0)} passed / {check.get('tests_fail', 0)} failed**")
        for key in ("smoke", "probe", "lap", "ai"):
            if check.get(key):
                out.append(f"- `{check[key]}`")
    else:
        out.append("- `check.log` not found")
    out.append("")

    active = parse_straight_analysis(final_dir / "brake-analysis-active.json")
    out.append("## Straight captures (active)")
    if active:
        out.append("| Capture | 0–100 s | 0–200 s | 400 m s / km/h | Peak km/h | 300→100 m / g | 300→0 m | 200→0 m | 100→0 m | At 200 m kph | Pass |")
        out.append("|---|---:|---:|---|---:|---|---:|---:|---:|---:|---|")
        for key in sorted(active):
            r = active[key]
            out.append(
                f"| {key} | {fmt(r.get('to100_s'),4)} | {fmt(r.get('to200_s'),4)} | "
                f"{fmt(r.get('time400_s'),4)} / {fmt(r.get('trap400_kph'),2)} | {fmt(r.get('peak_kph'),2)} | "
                f"{fmt(r.get('brake300_100_m'),2)} / {fmt(r.get('brake300_100_g'),3)} | "
                f"{fmt(r.get('brake300_0_m'),2)} | {fmt(r.get('brake200_0_m'),2)} | "
                f"{fmt(r.get('brake100_0_m'),2)} | {fmt(r.get('at200m_kph'),2)} | {r.get('passed')} |")
    else:
        out.append("- `brake-analysis-active.json` not found")
    out.append("")

    compat = parse_straight_analysis(final_dir / "brake-analysis-compat.json")
    if compat:
        r = next(iter(compat.values()))
        out.append("## Compat rollback capture")
        out.append(f"- 0–100 {fmt(r.get('to100_s'),4)} s, 0–200 {fmt(r.get('to200_s'),4)} s, "
                   f"400 m {fmt(r.get('time400_s'),4)} s / {fmt(r.get('trap400_kph'),2)} km/h, "
                   f"peak {fmt(r.get('peak_kph'),2)} km/h")
        out.append(f"- 300→100 {fmt(r.get('brake300_100_m'),2)} m, 300→0 {fmt(r.get('brake300_0_m'),2)} m, "
                   f"200→0 {fmt(r.get('brake200_0_m'),2)} m, 100→0 {fmt(r.get('brake100_0_m'),2)} m, "
                   f"gates pass: {r.get('passed')}")
        out.append("")

    bench = parse_bench(ROOT / "Saved" / "BrakeOverhaul" / "brake_bench.csv")
    out.append("## Stop harness bench")
    if bench:
        a = bench.get("active", {})
        if a:
            out.append(f"- Active: 300→100 {fmt(a.get('active_300_100_m'),2)} m / {fmt(a.get('active_300_100_g'),3)} g, "
                       f"300→0 {fmt(a.get('active_300_0_m'),2)} m, 200→0 {fmt(a.get('active_200_0_m'),2)} m, "
                       f"100→0 {fmt(a.get('active_100_0_m'),2)} m, peak bulk {fmt(a.get('active_peak_bulk_C'),1)} °C, "
                       f"fade {fmt(a.get('active_min_fade'),4)}, ABS cycles {fmt(a.get('active_abs_cycles'),0)}")
        c = bench.get("compat", {})
        if c:
            out.append(f"- Compat: 300→100 {fmt(c.get('compat_300_100_m'),2)} m, 300→0 {fmt(c.get('compat_300_0_m'),2)} m, "
                       f"200→0 {fmt(c.get('compat_200_0_m'),2)} m, 100→0 {fmt(c.get('compat_100_0_m'),2)} m")
        rates = bench.get("rates", {})
        if rates:
            out.append("- Rates 300→100 m: " + ", ".join(
                f"{hz} Hz {fmt(rates.get(f'rate{hz}_300_100_m'),2)}" for hz in (30, 60, 120, 240) if f"rate{hz}_300_100_m" in rates))
        fade = bench.get("fade", {})
        if fade and "stop1_100_0_m" in fade and "stop10_100_0_m" in fade:
            out.append(f"- 10 × 100→0: first {fmt(fade['stop1_100_0_m'],2)} m, last {fmt(fade['stop10_100_0_m'],2)} m, "
                       f"pad peak {fmt(fade.get('stop1_peak_pad_C'),1)} → {fmt(fade.get('stop10_peak_pad_C'),1)} °C, "
                       f"recovery fade {fmt(fade.get('recovery_fade'),4)}")
        f3 = bench.get("fade300", {})
        if f3 and "stop1_300_100_m" in f3:
            stops = sorted(int(k.split("_")[0][4:]) for k in f3 if k.startswith("stop") and k.endswith("_300_100_m"))
            if stops:
                first, last = stops[0], stops[-1]
                out.append(f"- {len(stops)} × 300→100: first {fmt(f3[f'stop{first}_300_100_m'],2)} m, last {fmt(f3[f'stop{last}_300_100_m'],2)} m, "
                           f"pad peak {fmt(f3.get(f'stop{first}_peak_pad_C'),1)} → {fmt(f3.get(f'stop{last}_peak_pad_C'),1)} °C, "
                           f"min fade {fmt(min(v for k, v in f3.items() if k.endswith('_min_fade')),3)}")
    else:
        out.append("- `Saved/BrakeOverhaul/brake_bench.csv` not found")
    out.append("")

    race = parse_race(final_dir / "racing-validation.log")
    out.append("## AutoDrive")
    if race:
        for lap in sorted(race):
            r = race[lap]
            out.append(f"- Lap {lap}: {fmt(r['lap_s'],3)} s, peak {fmt(r['peak_kph'],1)} km/h, min gap {fmt(r['min_gap_m'],3)} m")
    else:
        out.append("- `racing-validation.log` not found")
    out.append("")

    ground = parse_ground(final_dir / "ground-check.log")
    out.append("## Ground / kerb / C4")
    if ground["passes"] or ground["c4_fixed"]:
        for frames, errors in dict.fromkeys(ground["passes"]):
            out.append(f"- `TOUR GROUND PASS frames={frames} errors={errors}`")
        for cases, misses, outside in dict.fromkeys(ground["c4_fixed"]):
            out.append(f"- C4 fixed mount cases={cases} misses={misses} outsideTolerance={outside}")
        for samples, mismatches in dict.fromkeys(ground["seams"]):
            out.append(f"- seams/crossings samples={samples} mismatches={mismatches}")
    else:
        out.append("- `ground-check.log` not found")
    out.append("")
    out.append("_Generated by Tools/BrakeReport.py from Saved/BrakeOverhaul/final and brake_bench.csv._")
    return "\n".join(out) + "\n"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT / "Saved" / "BrakeOverhaul" / "final")
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()
    report = build_report(args.root)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(report)
        print(f"wrote {args.out}")
    else:
        print(report)


if __name__ == "__main__":
    main()
