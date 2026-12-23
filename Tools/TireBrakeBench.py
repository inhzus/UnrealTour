"""Summarize the Tire Model v2 / Braking System v2 benchmark outputs.

Reads Saved/TireBrake/benchmark.csv and Saved/TireBrake/telemetry_sample.csv
written by the UnrealTour.Drive.TireBrakeBench automation test and prints a
compact table plus a health check of the per-wheel telemetry sample.

Python 3, standard library only.
"""
import argparse
import csv
import json
import math
from pathlib import Path


def read_benchmark(path):
    rows = {}
    with path.open(newline="", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            rows.setdefault(row["path"], {})[row["metric"]] = {
                "value": float(row["value"]),
                "unit": row.get("unit", ""),
            }
    return rows


def check_telemetry(path):
    with path.open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        rows = list(reader)
        fields = reader.fieldnames or []
    require = [
        "time_s", "speed_mps", "dist_m", "fl_load_N", "fl_slip_meas",
        "fl_fx_N", "fl_temp_C", "fl_disc_C", "fl_fade", "fl_abs",
        "fl_brake_Nm", "rl_omega",
    ]
    missing = [name for name in require if name not in fields]
    if missing:
        raise ValueError(f"telemetry missing columns: {missing}")
    if len(rows) < 10:
        raise ValueError("telemetry sample too short")
    max_util = 0.0
    max_temp = 0.0
    max_disc = 0.0
    min_fade = 1.0
    min_omega_ratio = 1e9
    max_slip = 0.0
    for row in rows:
        values = {k: float(v) for k, v in row.items()}
        if not all(math.isfinite(v) for v in values.values()):
            raise ValueError("telemetry contains non-finite values")
        for name in ("fl", "fr", "rl", "rr"):
            max_util = max(max_util, values[f"{name}_util"])
            max_temp = max(max_temp, values[f"{name}_temp_C"])
            max_disc = max(max_disc, values[f"{name}_disc_C"])
            min_fade = min(min_fade, values[f"{name}_fade"])
            if values["speed_mps"] > 5.0:
                max_slip = max(max_slip, max(0.0, -values[f"{name}_slip_meas"]))
                omega_ratio = abs(values[f"{name}_omega"]) * 0.35 / values["speed_mps"]
                min_omega_ratio = min(min_omega_ratio, omega_ratio)
    return {
        "rows": len(rows),
        "final_time_s": float(rows[-1]["time_s"]),
        "final_speed_mps": float(rows[-1]["speed_mps"]),
        "stop_distance_m": float(rows[-1]["dist_m"]),
        "max_utilization": max_util,
        "max_tire_temp_C": max_temp,
        "max_disc_temp_C": max_disc,
        "min_fade": min_fade,
        "max_brake_slip_moving": max_slip,
        "min_wheel_omega_ratio_moving": min_omega_ratio,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    root = Path(__file__).resolve().parents[1]
    parser.add_argument("--benchmark", type=Path, default=root / "Saved" / "TireBrake" / "benchmark.csv")
    parser.add_argument("--telemetry", type=Path, default=root / "Saved" / "TireBrake" / "telemetry_sample.csv")
    parser.add_argument("--json", action="store_true", help="Print machine-readable JSON")
    args = parser.parse_args()

    bench = read_benchmark(args.benchmark)
    telemetry = check_telemetry(args.telemetry) if args.telemetry.exists() else None
    if args.json:
        print(json.dumps({"benchmark": bench, "telemetry": telemetry}, indent=2, sort_keys=True))
        return
    for group in sorted(bench):
        print(f"[{group}]")
        for metric in sorted(bench[group]):
            entry = bench[group][metric]
            unit = f" {entry['unit']}" if entry["unit"] else ""
            print(f"  {metric:<32} {entry['value']:>12.5f}{unit}")
    if telemetry:
        print("[telemetry_sample]")
        for key, value in telemetry.items():
            print(f"  {key:<32} {value}")


if __name__ == "__main__":
    main()
