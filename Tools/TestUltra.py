"""Verify one or more -TourStraight -TourStraightTest gameplay captures.

Python 3, standard library. Give each directory containing game.log and power.csv.
The measurements use world-space X along the level strip and simulation time.
"""
import argparse
import csv
import json
import math
from pathlib import Path


def require(ok, message):
    if not ok:
        raise ValueError(message)


def crossing(rows, field, threshold, rising=True):
    for a, b in zip(rows, rows[1:]):
        if (a[field] < threshold <= b[field] if rising else b[field] <= threshold < a[field]):
            t = (threshold - a[field]) / (b[field] - a[field])
            return {k: a[k]+t*(b[k]-a[k]) for k in a}
    raise ValueError(f"Missing crossing of {field} at {threshold}")


def measure(folder):
    log = (folder / "game.log").read_text(errors="replace")
    require("TOUR STRAIGHT PASS" in log and "TOUR drivetrain=Ultra2025" in log, "No Ultra pass")
    with (folder / "power.csv").open(newline="") as f:
        rows = [{k: float(x) for k, x in r.items()} for r in csv.DictReader(f)]
    require(rows and all(math.isfinite(x) for r in rows for x in r.values()), "Invalid samples")
    for a, b in zip(rows, rows[1:]):
        require(abs(a["time_s"]+a["dt_s"]-b["time_s"]) < 1e-6, "Recording gap")
        require(abs(b["x_m"]-a["x_m"]-a["vx_mps"]*a["dt_s"]) < .02, "Displacement mismatch")
    for r in rows:
        # Axial straight, zero steering. CSV forces are rounded to 0.001 N.
        net = r["drive_N"]-r["brake_N"]-r["rolling_N"]
        require(abs(net-sum(r[w+"_fx_N"] for w in ("fl","fr","rl","rr"))) < .005, "Force sum")
        require(abs(r["dc_kW"]-2-r["drive_kW"]/(.97*.928)+.8*r["regen_kW"]) < .001,
                "Battery and wheel power disagree")
        if r["throttle"]:
            shaft = sum(r[m+"_rpm"]*r[m+"_Nm"]*math.pi/30000 for m in ("front","rl","rr"))
            require(abs(.97*shaft-r["drive_kW"]) < .01, "Shaft power")
        t = r["time_s"] + 1e-6
        require(r["throttle"] == (2 <= t < 62) and r["brake"] == (t >= 72), "Input schedule")
        require(r["contacts"] == 4 and r["front_deg"] == 0, "Contact or steering")
        require(r["dc_kW"] <= r["limit_kW"]+.001 and r["regen_kW"] <= 400.001, "Power limit")
        require(r["front_rpm"] <= 21000 and max(r["rl_rpm"], r["rr_rpm"]) <= 27200, "Overspeed")
        for name in ("fl", "fr", "rl", "rr"):
            require(math.hypot(r[name+"_fx_N"], r[name+"_fy_N"]) <= r[name+"_grip_N"]+.01, "Grip")
    energy_kwh = sum(r["dc_kW"]*r["dt_s"]/3600 for r in rows)
    require(abs(.96-energy_kwh/90-rows[-1]["soc"]) < 1e-6, "SOC energy balance")
    drive = [r for r in rows if r["throttle"]]
    start = drive[0]
    require(abs(start["vx_mps"]) < .01 and abs(start["x_m"]) < .01, "Not a standing start")
    coast = [r for r in rows if not r["throttle"] and r["time_s"] > 61.9 and not r["brake"]]
    stop = [r for r in rows if r["brake"]]
    require(abs(stop[-1]["vx_mps"]) < .05, "Not stopped")
    require(all(not r["regen_N"] and not r["drive_N"] for r in coast), "Coast under power")
    fast = [r for r in drive if r["vx_mps"]*3.6 > 300]
    duration = fast[-1]["time_s"]-fast[0]["time_s"]
    distance = fast[-1]["x_m"]-fast[0]["x_m"]
    require(duration >= 5 and distance > duration*300/3.6 and
            len(fast) == len(drive)-drive.index(fast[0]), "Interrupted or short hold")
    span = [r for r in drive if r["time_s"] >= 57]
    peak = max(r["vx_mps"] for r in rows)*3.6
    terminal = sum(r["vx_mps"] for r in span)*3.6/len(span)
    require(peak-min(r["vx_mps"] for r in span)*3.6 < .5, "No steady terminal plateau")
    drift = max(abs(r["y_m"]-start["y_m"]) for r in rows)
    yaw = max(abs(r["yaw_rate_dps"]) for r in rows)
    require(drift < 5 and yaw < 1, "Directional instability")
    at = {v: crossing(drive, "vx_mps", v/3.6) for v in (100, 200, 300, 350)}
    splits = {f"to{v}_s": r["time_s"]-start["time_s"] for v, r in at.items()}

    def marker(metres):
        return crossing(drive, "x_m", start["x_m"]+metres)

    # Distinguish the instantaneous speed from timing beams 66 feet apart.
    def average66(end_m):
        window = 66*.3048
        return 3.6*window/(marker(end_m)["time_s"]-marker(end_m-window)["time_s"])

    rollout = marker(.3048)
    trap = marker(400)
    quarter = marker(402.336)
    shifted = marker(400+.3048)
    result = dict(hz=round(1/start["dt_s"]), **splits,
                  interval100_200_s=at[200]["time_s"]-at[100]["time_s"],
                  time300m_s=marker(300)["time_s"]-start["time_s"],
                  speed300m_kph=marker(300)["vx_mps"]*3.6,
                  quarter_s=quarter["time_s"]-start["time_s"],
                  quarter_kph=quarter["vx_mps"]*3.6, avg66_quarter_kph=average66(402.336),
                  avg66_400_kph=average66(400),
                  shifted400_s=shifted["time_s"]-rollout["time_s"],
                  shifted400_kph=shifted["vx_mps"]*3.6,
                  rollout_s=rollout["time_s"]-start["time_s"],
                  rollout100_s=at[100]["time_s"]-rollout["time_s"],
                  time400_s=trap["time_s"]-start["time_s"], trap400_kph=trap["vx_mps"]*3.6,
                  peak_kph=peak, terminal_kph=terminal, hold_s=duration, hold_m=distance,
                  coast10_kph=stop[0]["vx_mps"]*3.6, coast10_m=stop[0]["x_m"]-coast[0]["x_m"],
                  coast350_320_s=(crossing(coast, "vx_mps", 320/3.6, False)["time_s"]
                                  - crossing(coast, "vx_mps", 350/3.6, False)["time_s"]),
                  drift_m=drift, yaw_dps=yaw, peak_dc_kW=max(r["dc_kW"] for r in rows),
                  regen_peak_kW=max(r["regen_kW"] for r in rows), end_soc=stop[-1]["soc"])
    for v in (100, 200):
        result[f"brake{v}_m"] = stop[-1]["x_m"]-crossing(stop, "vx_mps", v/3.6, False)["x_m"]
    for key, sample in [("400m", trap), ("300", at[300]), ("350", at[350]), ("terminal", span[-1])]:
        for field in ("drive_N", "drag_N", "rolling_N", "drive_kW", "dc_kW"):
            result[f"{key}_{field}"] = sample[field]
    result = {k: round(x, 6) for k, x in result.items()}
    print(folder, json.dumps(result))
    return result


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--reference", action="store_true", help="Also apply provisional V1 review bands")
    parser.add_argument("directories", nargs="+", type=Path)
    args = parser.parse_args()
    runs = [measure(d) for d in args.directories]
    if args.reference:
        # See Docs/VehiclePhysicsPlan.md. Timing and tires are uncertain, so
        # these flag regressions against a documented assumption, not OEM accuracy.
        for r in runs:
            require(abs(r["time400_s"]-9.13) <= .45, "400 m time outside V1")
            require(abs(r["trap400_kph"]-253.25) <= 8, "400 m instantaneous speed outside V1")
            require(abs(r["brake100_m"]-33.98) <= 3, "100 km/h braking outside V1")
    for key, limit in [("to100_s", .005), ("to200_s", .005), ("to300_s", .005),
                       ("time400_s", .005), ("trap400_kph", .005),
                       ("brake100_m", .01), ("brake200_m", .01)]:
        samples = [r[key] for r in runs]
        require(max(samples) <= (1+limit)*min(samples), f"Rate sensitivity in {key}")
    peaks = [r["terminal_kph"] for r in runs]
    require(max(peaks)-min(peaks) < 1, "Rate sensitivity in terminal speed")
