"""Analytic braking envelope explorer mirroring TourBrakeGrip/TourBrakePlanner.

Python 3 standard library only. Pure point-mass + 2-axle load-transfer model
used to explore calibration targets without launching Unreal:

    python Tools/BrakeModel.py --v0 300 --v1 100 --mu 1.44 --brake-cla .95
    python Tools/BrakeModel.py --target-distance 200 --v0 300 --v1 100 --solve-mu
    python Tools/BrakeModel.py --sweep

The model uses the same equations as TourBrakeGrip::EstimatedStopDistanceM and
TourBrakePlanner::DecelAtSpeed (with planner use factors disabled by default):
wheel normal loads from static distribution + downforce share + weight transfer
m*a*h/L, load-sensitive tire grip, brake torque caps, aero drag, rolling
resistance and gradient. It is an engineering estimate, not a replacement for
the Unreal stop harness.
"""
import argparse
import math

RHO = 1.225
G = 9.81
MASS = 2435.0
CRR = 0.013
WHEELBASE = 3.0
CG_HEIGHT = 0.45
STATIC_FRONT = 0.40
RADIUS = 0.35


def load_mu(load_per_wheel, load_ref=6600.0, slope=0.06, lo=0.74, hi=1.08):
    if load_per_wheel <= 0:
        return 0.0
    return max(lo, min(hi, 1.0 - slope * (load_per_wheel / load_ref - 1.0)))


def decel_at(v, cfg, deploy=1.0, surface_mu=1.0, gradient_deg=0.0):
    q = 0.5 * RHO * v * v
    cla = cfg["cla"] + cfg["brake_cla"] * deploy
    cda = cfg["cda"] + cfg["brake_cda"] * deploy
    down = q * cla * cfg["downforce_use"]
    drag = q * cda
    share = cfg["front_share"]
    static_w = cfg["mass"] * G
    mu = cfg["mu"] * surface_mu
    torque_front = 2.0 * cfg["torque_front"] / RADIUS
    torque_rear = 2.0 * cfg["torque_rear"] / RADIUS
    grade = G * math.sin(math.radians(gradient_deg))
    a = 10.0
    for _ in range(20):
        transfer = cfg["mass"] * a * cfg["cg_height"] / cfg["wheelbase"]
        nf = max(1.0, static_w * STATIC_FRONT + share * down + transfer)
        nr = max(1.0, static_w * (1.0 - STATIC_FRONT) + (1.0 - share) * down - transfer)
        ff = min(nf * mu * load_mu(nf * 0.5, cfg["load_ref"], cfg["load_slope"],
                                   cfg["load_lo"], cfg["load_hi"]), torque_front)
        fr = min(nr * mu * load_mu(nr * 0.5, cfg["load_ref"], cfg["load_slope"],
                                   cfg["load_lo"], cfg["load_hi"]), torque_rear)
        total = cfg["brake_use"] * (ff + fr) + drag + cfg["crr"] * (nf + nr)
        a = total / cfg["mass"] + grade
    return a, {"front_load": nf, "rear_load": nr, "front_grip": ff, "rear_grip": fr,
               "down": down, "drag": drag, "limit": min(ff + fr, torque_front + torque_rear)}


def stop_distance(v0_kph, v1_kph, cfg, deploy=1.0, surface_mu=1.0, gradient_deg=0.0):
    v = v0_kph / 3.6
    end = v1_kph / 3.6
    if v <= end:
        return 0.0, 0.0, 0.0
    dt = 1.0 / 240.0
    x = 0.0
    t = 0.0
    peak_g = 0.0
    while v > end and t < 60.0:
        a, info = decel_at(v, cfg, deploy, surface_mu, gradient_deg)
        a = max(0.2, a)
        peak_g = max(peak_g, a / G)
        nv = max(end, v - a * dt)
        x += 0.5 * (v + nv) * dt
        v = nv
        t += dt
    avg_g = ((v0_kph / 3.6) ** 2 - (v1_kph / 3.6) ** 2) / (2.0 * max(x, 1e-9)) / G
    return x, t, avg_g


def required_mu(v0_kph, v1_kph, distance, base_cfg):
    lo, hi = 0.5, 2.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        cfg = dict(base_cfg)
        cfg["mu"] = mid
        d, _, _ = stop_distance(v0_kph, v1_kph, cfg)
        if d > distance:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


def default_cfg(**overrides):
    cfg = {
        "mass": MASS, "mu": 1.44, "load_ref": 6600.0, "load_slope": 0.06,
        "load_lo": 0.74, "load_hi": 1.08, "cla": 0.48, "cda": 0.72,
        "brake_cla": 0.95, "brake_cda": 0.10, "front_share": 0.44,
        "brake_use": 1.0, "downforce_use": 1.0, "crr": CRR,
        "wheelbase": WHEELBASE, "cg_height": CG_HEIGHT,
        "torque_front": 7286.6, "torque_rear": 3621.5,
    }
    cfg.update(overrides)
    return cfg


def make_table(headers, rows):
    widths = [len(h) for h in headers]
    for row in rows:
        for i, cell in enumerate(row):
            widths[i] = max(widths[i], len(str(cell)))
    line = "  ".join(str(h).ljust(widths[i]) for i, h in enumerate(headers))
    out = [line, "  ".join("-" * widths[i] for i in range(len(headers)))]
    for row in rows:
        out.append("  ".join(str(c).ljust(widths[i]) for i, c in enumerate(row)))
    return "\n".join(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--v0", type=float, default=300.0)
    parser.add_argument("--v1", type=float, default=100.0)
    parser.add_argument("--mu", type=float, default=1.44)
    parser.add_argument("--load-ref", type=float, default=6600.0)
    parser.add_argument("--load-slope", type=float, default=0.06)
    parser.add_argument("--cda", type=float, default=0.72)
    parser.add_argument("--cla", type=float, default=0.48)
    parser.add_argument("--brake-cda", type=float, default=0.10)
    parser.add_argument("--brake-cla", type=float, default=0.95)
    parser.add_argument("--front-share", type=float, default=0.44)
    parser.add_argument("--torque-front", type=float, default=7286.6)
    parser.add_argument("--torque-rear", type=float, default=3621.5)
    parser.add_argument("--deploy", type=float, default=1.0)
    parser.add_argument("--surface-mu", type=float, default=1.0)
    parser.add_argument("--gradient-deg", type=float, default=0.0)
    parser.add_argument("--mass", type=float, default=MASS)
    parser.add_argument("--brake-use", type=float, default=1.0)
    parser.add_argument("--downforce-use", type=float, default=1.0)
    parser.add_argument("--target-distance", type=float, default=200.0)
    parser.add_argument("--solve-mu", action="store_true")
    parser.add_argument("--sweep", action="store_true")
    args = parser.parse_args()
    cfg = default_cfg(mass=args.mass, mu=args.mu, load_ref=args.load_ref, load_slope=args.load_slope,
                      cda=args.cda, cla=args.cla, brake_cda=args.brake_cda, brake_cla=args.brake_cla,
                      front_share=args.front_share, torque_front=args.torque_front,
                      torque_rear=args.torque_rear, brake_use=args.brake_use,
                      downforce_use=args.downforce_use)
    d, t, g = stop_distance(args.v0, args.v1, cfg, args.deploy, args.surface_mu, args.gradient_deg)
    a, info = decel_at(args.v0 / 3.6, cfg, args.deploy, args.surface_mu, args.gradient_deg)
    print(f"stop {args.v0:.0f}->{args.v1:.0f} km/h: distance={d:.2f} m  time={t:.3f} s  avg={g:.3f} g")
    print(f"  at {args.v0:.0f} km/h: decel={a / G:.3f} g front_load={info['front_load']:.0f} N "
          f"rear_load={info['rear_load']:.0f} N front_grip={info['front_grip']:.0f} N "
          f"rear_grip={info['rear_grip']:.0f} N down={info['down']:.0f} N drag={info['drag']:.0f} N")
    req = (args.v0 / 3.6) ** 2 - (args.v1 / 3.6) ** 2
    print(f"  required avg for {args.target_distance:.0f} m: {req / (2 * args.target_distance) / G:.4f} g")
    if args.solve_mu:
        base = dict(cfg)
        base["mu"] = 1.0
        mu = required_mu(args.v0, args.v1, args.target_distance, base)
        print(f"  required dry mu for <= {args.target_distance:.0f} m: {mu:.4f}")
    if args.sweep:
        rows = []
        for mu in (1.22, 1.36, 1.40, 1.44, 1.48, 1.52):
            c = dict(cfg)
            c["mu"] = mu
            d2, _, g2 = stop_distance(args.v0, args.v1, c)
            rows.append([f"{mu:.2f}", f"{d2:.1f}", f"{g2:.3f}"])
        print("\nmu sweep (current aero/hardware):")
        print(make_table(["mu", "300->100 m", "avg g"], rows))
        rows = []
        for dcla in (0.0, 0.4, 0.7, 0.95, 1.2, 1.5):
            c = dict(cfg)
            c["brake_cla"] = dcla
            d2, _, g2 = stop_distance(args.v0, args.v1, c)
            rows.append([f"{dcla:.2f}", f"{d2:.1f}", f"{g2:.3f}"])
        print("\nactive braking aero sweep (mu current):")
        print(make_table(["brake_dClA", "300->100 m", "avg g"], rows))
        rows = []
        for tf in (4500.0, 5500.0, 6500.0, 7286.6):
            c = dict(cfg)
            c["torque_front"] = tf
            d2, _, g2 = stop_distance(args.v0, args.v1, c)
            rows.append([f"{tf:.0f}", f"{d2:.1f}", f"{g2:.3f}"])
        print("\nfront torque sweep:")
        print(make_table(["front Nm", "300->100 m", "avg g"], rows))
        rows = []
        for v0, v1 in ((300, 0), (300, 100), (200, 0), (100, 0)):
            d2, t2, g2 = stop_distance(v0, v1, cfg)
            rows.append([f"{v0}->{v1}", f"{d2:.1f}", f"{t2:.2f}", f"{g2:.3f}"])
        print("\nreference stops (current package):")
        print(make_table(["interval", "m", "s", "avg g"], rows))


if __name__ == "__main__":
    main()
