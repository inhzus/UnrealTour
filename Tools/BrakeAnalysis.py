"""Braking-overhaul telemetry and stop-test analysis tool.

Python 3 standard library only. Subcommands / modes:

  straight DIR [DIR ...]     analyse -TourStraight capture folders (power.csv + game.log)
  bench CSV                  analyse Saved/BrakeOverhaul/brake_bench.csv (key,value,unit)
  trace CSV                  summarise a per-sample stop trace
  compare A B --key metric   compare two JSON result files

For straight captures the tool computes:
  * 0-100/0-200/0-300, 400 m time/trap, peak speed;
  * 300->100, 300->0, 200->100, 200->0, 100->0 distance, time and average g;
  * deceleration slices with load/Fx/grip, brake pressure, disc/pad/fluid C,
    fade, ABS activity/cycles, aero deploy, regen, EBD;
  * repeated-stop metrics when the bench CSV contains the `fade` group;
  * active-baseline gates (--gates active) or compat gates (--gates compat).

The output is deterministic JSON with a PASS/FAIL summary.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

ACTIVE_BASELINE = {
    "to100_s": 2.38202,
    "to200_s": 5.86526,
    "time400_s": 9.25365,
    "trap400_kph": 252.8307,
    "peak_kph": 361.8365,
    "brake100_m": 26.8965,
    "brake200_m": 102.0943,
    "brake300_100_m": 186.02,
    "brake300_0_m": 212.92,
}
ACTIVE_TOLERANCE = {
    "to100_s": 0.03,
    "to200_s": 0.05,
    "time400_s": 0.02,
    "trap400_kph": 0.8,
    "peak_kph": 1.0,
    "brake100_m": 1.0,
    "brake200_m": 3.0,
    "brake300_100_m": 4.0,
    "brake300_0_m": 5.0,
}
COMPAT_BASELINE = {
    "to100_s": 2.38834,
    "to200_s": 5.83877,
    "time400_s": 9.24533,
    "trap400_kph": 253.046,
    "peak_kph": 361.773,
    "brake100_m": 32.1676,
    "brake200_m": 125.0819,
    "brake300_100_m": 236.86,
    "brake300_0_m": 269.03,
}
COMPAT_TOLERANCE = {
    "to100_s": 0.02,
    "to200_s": 0.04,
    "time400_s": 0.01,
    "trap400_kph": 0.5,
    "peak_kph": 0.5,
    "brake100_m": 0.15,
    "brake200_m": 0.5,
    "brake300_100_m": 1.0,
    "brake300_0_m": 1.5,
}
STOP_GATES = {
    "brake300_100_m_max": 200.0,
    "brake300_100_m_min": 170.0,
    "brake300_0_m_max": 235.0,
    "brake200_0_m_min": 88.0,
    "brake200_0_m_max": 112.0,
    "brake100_0_m_min": 23.0,
    "brake100_0_m_max": 30.0,
    "single_stop_fade_min": 0.98,
    "single_stop_bulk_max_C": 400.0,
    "single_stop_fluid_max_C": 160.0,
}
REQUIRED_COLUMNS = [
    "time_s", "dt_s", "x_m", "vx_mps", "throttle", "brake", "drive_N", "brake_N",
    "rolling_N", "fl_fx_N", "fr_fx_N", "rl_fx_N", "rr_fx_N",
]


def require(ok, message):
    if not ok:
        raise ValueError(message)


def read_csv(path):
    with Path(path).open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        rows = []
        for raw in reader:
            try:
                rows.append({k: float(v) for k, v in raw.items()})
            except (TypeError, ValueError) as exc:
                raise ValueError(f"Non-numeric row in {path}: {exc}") from exc
    require(rows, f"Empty CSV {path}")
    for row in rows:
        for key, value in row.items():
            require(math.isfinite(value), f"Non-finite {key} in {path}")
    return fields, rows


def crossing(rows, field, threshold, rising=True):
    for a, b in zip(rows, rows[1:]):
        cond = (a[field] < threshold <= b[field]) if rising else (b[field] <= threshold < a[field])
        if cond:
            t = (threshold - a[field]) / (b[field] - a[field])
            return {k: a[k] + t * (b[k] - a[k]) for k in a}
    raise ValueError(f"Missing crossing of {field} at {threshold} ({'rising' if rising else 'falling'})")


def stop_between(rows, v0_kph, v1_kph, start_x=None):
    a = crossing(rows, "vx_mps", v0_kph / 3.6, False)
    if v1_kph <= 0:
        b = rows[-1]
    else:
        b = crossing(rows, "vx_mps", v1_kph / 3.6, False)
    dx = b["x_m"] - a["x_m"]
    dt = b["time_s"] - a["time_s"]
    v1 = max(v1_kph, 0.1) / 3.6 if v1_kph > 0 else 0.0
    g = ((v0_kph / 3.6) ** 2 - v1 * v1) / (2.0 * max(dx, 1e-9)) / 9.81
    return {"distance_m": round(dx, 3), "time_s": round(dt, 3), "avg_g": round(g, 4),
            "v0_kph": v0_kph, "v1_kph": v1_kph}


def max_field(rows, pattern):
    best = 0.0
    found = False
    for r in rows:
        for k, v in r.items():
            if pattern in k:
                best = max(best, v)
                found = True
    return best if found else 0.0


def min_field(rows, pattern):
    best = float("inf")
    for r in rows:
        for k, v in r.items():
            if pattern in k:
                best = min(best, v)
    return best if best != float("inf") else 0.0


def slice_metrics(rows, kph_list):
    out = []
    for kph in kph_list:
        try:
            r = crossing(rows, "vx_mps", kph / 3.6, False)
        except ValueError:
            continue
        idx = min(range(len(rows)), key=lambda i: abs(rows[i]["vx_mps"] - kph / 3.6))
        a = rows[max(0, idx - 3)]
        b = rows[min(len(rows) - 1, idx + 3)]
        dt = max(b["time_s"] - a["time_s"], 1e-9)
        g = -(b["vx_mps"] - a["vx_mps"]) / dt / 9.81
        item = {"kph": kph, "decel_g": round(g, 3)}
        for key in ("fl_load_N", "rl_load_N", "fl_fx_N", "rl_fx_N", "fl_grip_N", "rl_grip_N",
                    "fl_brake_bar", "rl_brake_bar", "fl_brake_surface_C", "fl_brake_disc_C",
                    "fl_brake_pad_C", "fl_brake_fluid_C", "fl_brake_fade", "aero_brake_deploy",
                    "down_N", "drag_N", "brake_N", "regen_N", "brake_ebd_front_share",
                    "brake_eff_pedal", "fl_abs_duty", "fl_abs_cycles", "pitch_deg"):
            if key in r:
                item[key] = round(r[key], 4)
        for w in ("fl", "fr", "rl", "rr"):
            if f"{w}_abs_active" in r:
                item[f"{w}_abs"] = int(round(r[f"{w}_abs_active"]))
        out.append(item)
    return out


def analyse_straight(folder, gates="active", kph_slices=(300, 250, 200, 150, 100, 50, 20)):
    folder = Path(folder)
    log = (folder / "game.log").read_text(errors="replace")
    require("TOUR STRAIGHT PASS" in log, f"No TOUR STRAIGHT PASS in {folder}/game.log")
    fields, rows = read_csv(folder / "power.csv")
    for col in REQUIRED_COLUMNS:
        require(col in fields, f"Missing column {col} in {folder}/power.csv")
    require("physics_mode" in fields, "Missing physics_mode column")
    mode = int(round(rows[0]["physics_mode"]))
    drive = [r for r in rows if r["throttle"] > 0]
    start = drive[0]
    require(abs(start["vx_mps"]) < 0.01, "Not a standing start")
    result = {"folder": str(folder), "physics_mode": mode, "rows": len(rows), "columns": len(fields)}
    for v in (100, 200, 300):
        try:
            r = crossing(drive, "vx_mps", v / 3.6)
            result[f"to{v}_s"] = round(r["time_s"] - start["time_s"], 5)
        except ValueError:
            pass
    trap = crossing(drive, "x_m", start["x_m"] + 400.0)
    result["time400_s"] = round(trap["time_s"] - start["time_s"], 5)
    result["trap400_kph"] = round(trap["vx_mps"] * 3.6, 4)
    result["peak_kph"] = round(max(r["vx_mps"] for r in rows) * 3.6, 4)
    result["drift_m"] = round(max(abs(r["y_m"] - start["y_m"]) for r in rows), 4)
    result["yaw_dps"] = round(max(abs(r["yaw_rate_dps"]) for r in rows), 4)
    identity = max(abs(r["drive_N"] - r["brake_N"] - r["rolling_N"] -
                       sum(r[w + "_fx_N"] for w in ("fl", "fr", "rl", "rr"))) for r in rows)
    result["force_identity_max_N"] = round(identity, 4)
    battery = max(abs(r["dc_kW"] - 2.0 - r["drive_kW"] / (0.97 * 0.928) + 0.8 * r["regen_kW"])
                  for r in rows)
    result["battery_identity_max_kW"] = round(battery, 4)
    stop = [r for r in rows if r["brake"] > 0]
    result["brake_start_kph"] = round(stop[0]["vx_mps"] * 3.6, 3)
    result["brake_command_distance_m"] = round(stop[-1]["x_m"] - stop[0]["x_m"], 3)
    pairs = ((300, 100, "brake300_100_m"), (300, 0, "brake300_0_m"), (200, 100, "brake200_100_m"),
             (200, 0, "brake200_0_m"), (100, 0, "brake100_0_m"))
    for v0, v1, key in pairs:
        try:
            m = stop_between(stop, v0, v1)
            result[key] = m["distance_m"]
            result[key.replace("_m", "_s")] = m["time_s"]
            result[key.replace("_m", "_g")] = m["avg_g"]
        except ValueError:
            pass
    if "brake300_100_m" in result:
        result["at200m_kph"] = round(300.0 - (300.0 - 100.0) * 0.0, 3)
        # Find speed at 200 m after the 300 km/h crossing.
        a = crossing(stop, "vx_mps", 300.0 / 3.6, False)
        try:
            r200 = crossing(stop, "x_m", a["x_m"] + 200.0)
            result["at200m_kph"] = round(r200["vx_mps"] * 3.6, 2)
        except ValueError:
            pass
    result["peak_front_surface_C"] = round(max_field(stop, "_brake_surface_C"), 2)
    result["peak_front_bulk_C"] = round(max_field(stop, "_brake_disc_C"), 2)
    result["peak_pad_C"] = round(max_field(stop, "_brake_pad_C"), 2)
    result["peak_fluid_C"] = round(max_field(stop, "_brake_fluid_C"), 2)
    result["min_fade"] = round(min_field(stop, "_brake_fade"), 4)
    # Warm-phase fade excludes the initial cold-pad bite ramp (first 0.25 s).
    warm = [r for r in stop if r["time_s"] >= stop[0]["time_s"] + 0.25]
    result["min_fade_warm"] = round(min_field(warm, "_brake_fade"), 4) if warm else result["min_fade"]
    result["peak_front_pressure_bar"] = round(max(0.0, max_field(stop, "fl_brake_bar")), 2)
    result["abs_cycles_fl"] = int(round(max_field(stop, "fl_abs_cycles")))
    result["abs_active_samples_max_wheels"] = max(
        int(sum(round(r.get(f"{w}_abs_active", 0.0)) for w in ("fl", "fr", "rl", "rr"))) for r in stop)
    result["regen_energy_kWh"] = round(sum(r["regen_kW"] * r["dt_s"] for r in rows) / 3600.0, 5)
    result["max_aero_deploy"] = round(max_field(stop, "aero_brake_deploy"), 4)
    result["max_abs_duty"] = round(max_field(stop, "fl_abs_duty"), 4)
    result["slices"] = slice_metrics(stop, kph_slices)

    baseline = ACTIVE_BASELINE if gates == "active" else COMPAT_BASELINE
    tolerance = ACTIVE_TOLERANCE if gates == "active" else COMPAT_TOLERANCE
    checks = {}

    def gate(name, ok, value):
        checks[name] = {"pass": bool(ok), "value": value}

    if gates in ("active", "compat"):
        for key, ref in baseline.items():
            tol = tolerance.get(key, 1.0)
            if key in result:
                delta = result[key] - ref
                gate(f"baseline:{key}", abs(delta) <= tol, {"measured": result[key], "ref": ref,
                                                             "delta": round(delta, 5), "tol": tol})
    if gates == "active":
        gate("gate:300_100_le_200m", result.get("brake300_100_m", 1e9) <= STOP_GATES["brake300_100_m_max"],
             result.get("brake300_100_m"))
        gate("gate:300_100_ge_170m", result.get("brake300_100_m", 0.0) >= STOP_GATES["brake300_100_m_min"],
             result.get("brake300_100_m"))
        gate("gate:300_0_le_235m", result.get("brake300_0_m", 1e9) <= STOP_GATES["brake300_0_m_max"],
             result.get("brake300_0_m"))
        gate("gate:200_0_band", STOP_GATES["brake200_0_m_min"] <= result.get("brake200_0_m", 0.0)
             <= STOP_GATES["brake200_0_m_max"], result.get("brake200_0_m"))
        gate("gate:100_0_band", STOP_GATES["brake100_0_m_min"] <= result.get("brake100_0_m", 0.0)
             <= STOP_GATES["brake100_0_m_max"], result.get("brake100_0_m"))
        gate("gate:single_stop_fade", result.get("min_fade_warm", 0.0) >= STOP_GATES["single_stop_fade_min"],
             result.get("min_fade_warm"))
        gate("gate:single_stop_bulk_C", result.get("peak_front_bulk_C", 1e9) <= STOP_GATES["single_stop_bulk_max_C"],
             result.get("peak_front_bulk_C"))
        gate("gate:single_stop_fluid_C", result.get("peak_fluid_C", 1e9) <= STOP_GATES["single_stop_fluid_max_C"],
             result.get("peak_fluid_C"))
        gate("gate:force_identity", result["force_identity_max_N"] < 0.01, result["force_identity_max_N"])
        gate("gate:battery_identity", result["battery_identity_max_kW"] < 0.002, result["battery_identity_max_kW"])
    result["gates"] = checks
    result["passed"] = all(c["pass"] for c in checks.values())
    return result


def analyse_bench(path):
    rows = []
    with Path(path).open(newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames or []
        require("path" in fields and "metric" in fields, "Bench CSV needs path,metric,value columns")
        for raw in reader:
            row = dict(raw)
            row["value"] = float(row["value"])
            require(math.isfinite(row["value"]), "Non-finite bench value")
            rows.append(row)
    groups = {}
    for row in rows:
        groups.setdefault(row["path"], {})[row["metric"]] = row["value"]
    checks = {}

    def gate(name, ok, value):
        checks[name] = {"pass": bool(ok), "value": value}

    for prefix in ("active", "compat"):
        if f"{prefix}_300_100_m" in groups.get(prefix, {}):
            g = groups[prefix]
            if prefix == "active":
                gate("bench:active_300_100", g["active_300_100_m"] <= 200.0, g["active_300_100_m"])
                gate("bench:active_300_100_avg_g", g.get("active_300_100_g", 0.0) >= 1.55,
                     g.get("active_300_100_g"))
                gate("bench:active_300_0", g.get("active_300_0_m", 1e9) <= 235.0, g.get("active_300_0_m"))
                gate("bench:active_100_0", 23.0 <= g.get("active_100_0_m", 0.0) <= 30.0, g.get("active_100_0_m"))
                gate("bench:active_200_0", 88.0 <= g.get("active_200_0_m", 0.0) <= 112.0, g.get("active_200_0_m"))
                gate("bench:active_0_400_time", abs(g.get("active_time400_s", 0.0) - 9.24533) <= 0.02,
                     g.get("active_time400_s"))
                gate("bench:active_peak_kph", abs(g.get("active_peak_kph", 0.0) - 361.773) <= 1.0,
                     g.get("active_peak_kph"))
            else:
                gate("bench:compat_100_0", abs(g.get("compat_100_0_m", 0.0) - 32.1676) <= 0.5,
                     g.get("compat_100_0_m"))
                gate("bench:compat_200_0", abs(g.get("compat_200_0_m", 0.0) - 125.0819) <= 1.0,
                     g.get("compat_200_0_m"))
                gate("bench:compat_300_100", abs(g.get("compat_300_100_m", 0.0) - 236.86) <= 1.5,
                     g.get("compat_300_100_m"))
    # Repeated-stop series: fade:stopN_100_0_m
    fade = {k: v for k, v in groups.items() if k == "fade"}
    if fade:
        stops = sorted(((float(k.split("_")[0].replace("stop", "")), v)
                        for k, v in fade["fade"].items() if k.startswith("stop") and "_100_0_m" in k),
                       key=lambda x: x[0])
        if stops:
            first = stops[0][1]
            last = stops[-1][1]
            gate("bench:repeated_last_le_1.15_first", last <= first * 1.15, {"first": first, "last": last})
    result = {"file": str(path), "groups": {k: {mk: round(mv, 5) for mk, mv in sorted(v.items())}
                                            for k, v in sorted(groups.items())},
              "gates": checks, "passed": all(c["pass"] for c in checks.values())}
    return result


def analyse_trace(path):
    fields, rows = read_csv(path)
    out = {"file": str(path), "rows": len(rows), "columns": len(fields)}
    for key in ("speed_mps", "time_s", "vx_mps", "x_m", "decel_g"):
        if key in fields:
            out[f"{key}_min"] = round(min(r[key] for r in rows), 4)
            out[f"{key}_max"] = round(max(r[key] for r in rows), 4)
    for pattern in ("disc_surface", "disc_bulk", "pad_C", "fluid_C", "fade", "abs_duty"):
        cols = [c for c in fields if pattern in c]
        if cols:
            out[f"{pattern}_max"] = round(max(max(r[c] for c in cols) for r in rows), 4)
            out[f"{pattern}_min"] = round(min(min(r[c] for c in cols) for r in rows), 4)
    out["finite"] = all(math.isfinite(v) for r in rows for v in r.values())
    return out


def compare_files(path_a, path_b, key=None):
    a = json.loads(Path(path_a).read_text())
    b = json.loads(Path(path_b).read_text())
    out = {"a": str(path_a), "b": str(path_b), "differences": {}}
    if key:
        out["differences"][key] = {"a": a.get(key), "b": b.get(key)}
        return out
    for k in sorted(set(a) | set(b)):
        if k in ("slices", "gates", "groups"):
            continue
        if a.get(k) != b.get(k):
            out["differences"][k] = {"a": a.get(k), "b": b.get(k)}
    return out


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("straight", "bench", "trace", "compare"), default="straight")
    parser.add_argument("--gates", choices=("active", "compat", "none"), default="active")
    parser.add_argument("--json-out", type=Path, default=None)
    parser.add_argument("--key", default=None)
    parser.add_argument("paths", nargs="+", type=Path)
    args = parser.parse_args(argv)
    try:
        if args.mode == "straight":
            results = [analyse_straight(p, args.gates) for p in args.paths]
        elif args.mode == "bench":
            require(len(args.paths) == 1, "bench expects one CSV")
            results = [analyse_bench(args.paths[0])]
        elif args.mode == "trace":
            results = [analyse_trace(p) for p in args.paths]
        else:
            require(len(args.paths) == 2, "compare expects two JSON files")
            results = [compare_files(args.paths[0], args.paths[1], args.key)]
    except Exception as exc:  # noqa: BLE001 - report every invalid capture
        print(f"BRAKE ANALYSIS ERROR: {exc}", file=sys.stderr)
        return 2
    payload = results if len(results) > 1 else results[0]
    if args.json_out:
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n")
    for r in results:
        if args.mode == "straight":
            print(f"{r['folder']} mode={r['physics_mode']} 0-100={r.get('to100_s')} 0-200={r.get('to200_s')} "
                  f"400m={r.get('time400_s')}/{r.get('trap400_kph')} peak={r.get('peak_kph')} "
                  f"300-100={r.get('brake300_100_m')}m/{r.get('brake300_100_g')}g "
                  f"300-0={r.get('brake300_0_m')}m 200-0={r.get('brake200_0_m')}m 100-0={r.get('brake100_0_m')}m "
                  f"b200kph={r.get('at200m_kph')} surf={r.get('peak_front_surface_C')}C "
                  f"bulk={r.get('peak_front_bulk_C')}C pad={r.get('peak_pad_C')}C fluid={r.get('peak_fluid_C')}C "
                  f"fadeWarm={r.get('min_fade_warm')} absCyc={r.get('abs_cycles_fl')} "
                  f"deploy={r.get('max_aero_deploy')} regen={r.get('regen_energy_kWh')}kWh "
                  f"{'PASS' if r['passed'] else 'FAIL'}")
            for name, gate in r["gates"].items():
                if not gate["pass"]:
                    print(f"  FAIL {name}: {gate['value']}")
        elif args.mode == "bench":
            print(f"{r['file']} {'PASS' if r['passed'] else 'FAIL'} groups={list(r['groups'])}")
            for name, gate in r["gates"].items():
                if not gate["pass"]:
                    print(f"  FAIL {name}: {gate['value']}")
        else:
            print(json.dumps(r, indent=2))
    if args.mode in ("straight", "bench") and not all(r["passed"] for r in results):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
