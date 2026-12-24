"""Stage 1 benchmark tool: compare straight captures against a baseline JSON.

Python 3, standard library only. Each directory must contain power.csv and
game.log from `-TourStraight -TourStraightTest -TourPowerLog=...`. Metrics use
the same protocol as TestUltra.py; extra Stage 1/2 columns are tolerated.
"""
import argparse
import csv
import json
import math
from pathlib import Path

DEFAULT_BASELINE = Path(__file__).resolve().parent.parent / "Docs" / "PhysicsBaseline.json"
COMPAT_BASELINE = Path(__file__).resolve().parent.parent / "Docs" / "PhysicsBaselineCompat.json"


def require(ok, message):
    if not ok:
        raise ValueError(message)


def crossing(rows, field, threshold, rising=True):
    for a, b in zip(rows, rows[1:]):
        if (a[field] < threshold <= b[field]) if rising else (b[field] <= threshold < a[field]):
            t = (threshold - a[field]) / (b[field] - a[field])
            return {k: a[k] + t * (b[k] - a[k]) for k in a}
    raise ValueError(f"Missing crossing of {field} at {threshold}")


def measure(folder):
    folder = Path(folder)
    log = (folder / "game.log").read_text(errors="replace")
    require("TOUR STRAIGHT PASS" in log, "No TOUR STRAIGHT PASS")
    with (folder / "power.csv").open(newline="") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        rows = [{k: float(x) for k, x in r.items()} for r in reader]
    require(rows, "Empty power.csv")
    require(all(math.isfinite(x) for r in rows for x in r.values()), "Non-finite sample")
    for a, b in zip(rows, rows[1:]):
        require(abs(a["time_s"] + a["dt_s"] - b["time_s"]) < 1e-6, "Recording gap")
        require(abs(b["x_m"] - a["x_m"] - a["vx_mps"] * a["dt_s"]) < .02, "Displacement mismatch")
    for r in rows:
        net = r["drive_N"] - r["brake_N"] - r["rolling_N"]
        require(abs(net - sum(r[w + "_fx_N"] for w in ("fl", "fr", "rl", "rr"))) < .005, "Force sum")
        if "loop_tire_fx_N" in r:
            require(abs(r["loop_tire_fx_N"] - sum(r[w + "_fx_N"] for w in ("fl", "fr", "rl", "rr"))) < .05,
                    "Loop ledger tire Fx sum")
        if "loop_normal_N" in r:
            require(abs(r["loop_normal_N"] - sum(r[w + "_load_N"] for w in ("fl", "fr", "rl", "rr"))) < .05,
                    "Loop ledger normal sum")
        if "loop_gravity_N" in r:
            require(abs(r["loop_gravity_N"] - 2435. * 9.81) < .05, "Loop ledger gravity")
        if "loop_clamped" in r:
            require(r["loop_clamped"] == 0, "Physics loop substep clamp")
        if "loop_force_lag_frames" in r:
            require(r["loop_force_lag_frames"] == 0, "Straight capture force lag")
        require(abs(r["dc_kW"] - 2 - r["drive_kW"] / (.97 * .928) + .8 * r["regen_kW"]) < .001,
                "Battery and wheel power disagree")
        for name in ("fl", "fr", "rl", "rr"):
            require(math.hypot(r[name + "_fx_N"], r[name + "_fy_N"]) <= r[name + "_grip_N"] + .01, "Grip")
    drive = [r for r in rows if r["throttle"]]
    require(drive, "No full-throttle samples")
    start = drive[0]
    require(abs(start["vx_mps"]) < .01 and abs(start["x_m"]) < .01, "Not a standing start")
    stop = [r for r in rows if r["brake"]]
    require(stop and stop[-1]["vx_mps"] < .05, "Not stopped")
    span = [r for r in drive if r["time_s"] >= 57]
    result = {
        "to100_s": crossing(drive, "vx_mps", 100 / 3.6)["time_s"] - start["time_s"],
        "to200_s": crossing(drive, "vx_mps", 200 / 3.6)["time_s"] - start["time_s"],
        "to300_s": crossing(drive, "vx_mps", 300 / 3.6)["time_s"] - start["time_s"],
        "peak_kph": max(r["vx_mps"] for r in rows) * 3.6,
        "terminal_kph": sum(r["vx_mps"] for r in span) * 3.6 / len(span),
        "drift_m": max(abs(r["y_m"] - start["y_m"]) for r in rows),
        "yaw_dps": max(abs(r["yaw_rate_dps"]) for r in rows),
        "force_identity_max_N": max(
            abs(r["drive_N"] - r["brake_N"] - r["rolling_N"]
                - sum(r[w + "_fx_N"] for w in ("fl", "fr", "rl", "rr"))) for r in rows),
    }
    trap = crossing(drive, "x_m", start["x_m"] + 400.)
    result["time400_s"] = trap["time_s"] - start["time_s"]
    result["trap400_kph"] = trap["vx_mps"] * 3.6
    for v in (100, 200):
        result[f"brake{v}_m"] = stop[-1]["x_m"] - crossing(stop, "vx_mps", v / 3.6, False)["x_m"]
    if "physics_mode" in fields:
        result["physics_mode"] = int(round(rows[0]["physics_mode"]))
    try:
        x300 = crossing(stop, "vx_mps", 300 / 3.6, False)["x_m"]
        result["brake300_100_m"] = crossing(stop, "vx_mps", 100 / 3.6, False)["x_m"] - x300
        result["brake300_0_m"] = stop[-1]["x_m"] - x300
    except ValueError:
        pass
    if "solver_substeps" in fields:
        result["solver_substeps_min"] = min(r["solver_substeps"] for r in rows)
        result["solver_substeps_max"] = max(r["solver_substeps"] for r in rows)
    if "state_hash" in fields:
        result["state_hash_unique"] = len({int(r["state_hash"]) for r in rows})
    if "loop_inner_ms" in fields:
        result["loop_inner_ms_max"] = max(r["loop_inner_ms"] for r in rows)
    if "loop_force_lag_frames" in fields:
        result["loop_force_lag_frames_max"] = max(r["loop_force_lag_frames"] for r in rows)
    if "loop_clamped" in fields:
        result["loop_clamped_rows"] = sum(1 for r in rows if r["loop_clamped"] != 0)
    extra = {}
    for key in ("tire_temp_C", "tire_wear_pct"):
        cols = [c for c in fields if c.endswith(key) or key in c]
        if cols:
            extra[key + "_max"] = max(max(r[c] for c in cols) for r in rows)
    result.update(extra)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directories", nargs="+", type=Path)
    parser.add_argument("--baseline", type=Path, default=None)
    parser.add_argument("--compat-baseline", type=Path, default=COMPAT_BASELINE)
    parser.add_argument("--json-out", type=Path, default=None)
    args = parser.parse_args()

    baseline_cache = {}

    def load_baseline(path):
        path = Path(path)
        if path not in baseline_cache:
            if path.exists():
                data = json.loads(path.read_text())
                baseline_cache[path] = (data.get("metrics", {}), data.get("tolerance", {}))
            else:
                baseline_cache[path] = ({}, {})
        return baseline_cache[path]
    output = []
    failures = []
    for folder in args.directories:
        try:
            metrics = measure(folder)
        except Exception as exc:  # noqa: BLE001 - report every invalid capture
            failures.append(f"{folder}: {exc}")
            continue
        row = {"directory": str(folder), "metrics": {k: round(v, 6) for k, v in metrics.items()}}
        baseline_path = args.baseline if args.baseline is not None else (
            args.compat_baseline if metrics.get("physics_mode", 1) == 0 else DEFAULT_BASELINE)
        baseline, tolerances = load_baseline(baseline_path)
        row["baseline"] = str(baseline_path)
        if baseline:
            deltas = {}
            for key, ref in baseline.items():
                if key not in metrics:
                    continue
                delta = metrics[key] - ref
                deltas[key] = round(delta, 6)
                limit = tolerances.get(key)
                if limit is not None and abs(delta) > limit:
                    failures.append(f"{folder}: {key}={metrics[key]:.6f} vs baseline {ref:.6f} "
                                    f"(delta {delta:+.6f}, limit {limit})")
            row["deltas_vs_baseline"] = deltas
        output.append(row)
        print(f"{folder}: " + json.dumps(row["metrics"], sort_keys=False))
        if row.get("deltas_vs_baseline"):
            print(f"  deltas: " + json.dumps(row["deltas_vs_baseline"]))
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(output, indent=2))
    if failures:
        for failure in failures:
            print("FAIL:", failure)
        print("PHYSICS BENCH FAIL")
        raise SystemExit(1)
    print("PHYSICS BENCH PASS")


if __name__ == "__main__":
    main()
