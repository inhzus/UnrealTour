#!/usr/bin/env python3
"""UnrealTour Step 2 contact footprint / sweep numerical study (Workstream S2-W3).

Headless, standard-library-only numerical validation of high-speed contact
geometry and surface physics for UnrealTour (UE 5.9 GT/road-car, branch
orca/physics-overhaul).  It does not read or write C++ sources and does not
modify the production loop; it builds self-contained reduced-order contact and
quarter-car models with the production SI parameters and measures:

  1. Kerb hit/miss sweep (5 cm, 10 cm, 1.03 m ribbed/raised-cosine kerbs,
     rumble strip) at 300/350/361.8 km/h and 30/60/120/240 Hz outer rates with
     a 1/960 s inner step, over every longitudinal phase and lateral/heading
     offset: single ray (960/1920 Hz), 2/3/4/7 longitudinal probes, multi-point
     footprints (3x3, 3x5, 5x3, 5x5), and swept interval/footprint overlap
     with max / min / weighted effective height.  Exact phase-miss fractions,
     max missed feature width, entry/exit timing, peak load/travel/vertical
     impulse errors vs a fine 1/7680 s reference, and CPU proxies.
  2. Multi-point load/force distribution and lever arms on uneven ground
     (kerb edge, diagonal strip, slopes/banks, grass drop, vertical wall step),
     contact centroid, per-sample normal forces, roll/pitch/yaw moments,
     per-wheel/full-car force ledger closure, flat-ground equivalence, and
     wall-aware vs naive vertical-support behavior.
  3. Rate/frame robustness and determinism: 30/60/120/240 Hz, irregular and
     uncapped frame cadences that execute the same 1/960 s inner ticks produce
     bit-identical digests; phase/alignment sensitivity; inner 960 vs 1920 Hz;
     low-speed and stationary 5 cm kerb detection (0, 0.5, 5, 15 m/s).
  4. Swept/continuous design variants: coverage overlap/gap vs speed, chord and
     substep rate; exact guaranteed-caught feature width; rectangle-overlap
     (heightfield cell/triangle) vs point-lattice query cost; smallest robust
     design that hits ~0% of 5 cm kerbs at 300-361.8 km/h at 960 Hz.
  5. Edge cases: 15/90 degree kerb entry/exit, rumble-strip resonance/aliasing,
     road edge 5 cm lower, stationary kerb edge, simultaneous floor contact,
     barrier wall collision (large height discontinuity), wheel drop/landing
     peak load.

Usage:
    python Tools/ContactFootprintStudy.py
    python Tools/ContactFootprintStudy.py --json-out Docs/PhysicsProgram/Step02-NumericsResults.json
    python Tools/ContactFootprintStudy.py --only exp1,exp3

All experiments are deterministic (no random inputs, no wall-clock data in the
JSON).  Machine-readable rows are printed as ``TOUR CONTACT STUDY ... key=value``
lines followed by a ``TOUR CONTACT STUDY summary ...`` block.  The JSON is
written to Docs/PhysicsProgram/Step02-NumericsResults.json by default.
"""
import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_JSON = ROOT / "Docs" / "PhysicsProgram" / "Step02-NumericsResults.json"

# ---------------------------------------------------------------------------
# UnrealTour SI parameters (source: TourVehicle.h, TourTire.h, SU7Layout,
# Step01-NumericsStudy.md; assumptions marked _assumed_).
# ---------------------------------------------------------------------------
MASS = 2435.0
GRAVITY = 9.81
WHEEL_RADIUS = 0.350
WHEELBASE = 3.0
FRONT_ARM = 1.55
REAR_ARM = 1.45
HALF_TRACK = 0.85
TRACK = 2.0 * HALF_TRACK
MASS_RATIO = MASS / 1300.0

CORNER_MASS = MASS / 4.0                      # 608.75 kg
UNSPRUNG_MASS = 45.0                          # kg _assumed_
WHEEL_RATE_BASE = 51000.0
K_SUSP = WHEEL_RATE_BASE * MASS_RATIO         # 95,526.9 N/m
DAMPER_BUMP_BASE = 4400.0
DAMPER_REBOUND_BASE = 5600.0
C_SUSP = 0.5 * (DAMPER_BUMP_BASE + DAMPER_REBOUND_BASE) * MASS_RATIO
TIRE_K = 220000.0                             # N/m (200-250 kN/m range)
TIRE_C = 1000.0                               # Ns/m _assumed_
TIRE_WIDTH = 0.28                             # m (0.25-0.30 m range)
WIDTH_RANGE = (0.25, 0.30)
CG_HEIGHT = 0.50                              # m (task ~0.5; Step 1 used 0.52)
STATIC_TRAVEL = 5971.8 / K_SUSP               # 0.06251 m at mean corner load
STATIC_FRONT_CORNER = MASS * GRAVITY * REAR_ARM / (2.0 * WHEELBASE)   # 5772.8 N
STATIC_REAR_CORNER = MASS * GRAVITY * FRONT_ARM / (2.0 * WHEELBASE)   # 6170.9 N
STATIC_AVG_CORNER = MASS * GRAVITY / 4.0                              # 5971.8 N
STATIC_LOAD_Q = STATIC_AVG_CORNER             # quarter-car static load
KERB_HEIGHT = 0.022                           # m (2.2 cm raised cosine kerb)
KERB_WIDTHS = (0.05, 0.10, 1.03)
RUMBLE_RIB = 0.05
RUMBLE_PITCH = 0.16
RUMBLE_HEIGHT = 0.010
RUMBLE_RIBS = 10
THR_DETECT = 0.001                            # m (1 mm height detection threshold)
ENTRY_THR = 0.0005                            # m (0.5 mm timing threshold)
INNER_HZ = 960.0
INNER_STEP = 1.0 / INNER_HZ
SPEEDS_KPH = (300.0, 350.0, 361.8)
OUTER_RATES_HZ = (30.0, 60.0, 120.0, 240.0)
MARGIN = 0.0  # placeholder


def kph(v):
    return v / 3.6


def patch_chord(load, k_t=TIRE_K, radius=WHEEL_RADIUS):
    delta = load / k_t
    return 2.0 * math.sqrt(max(0.0, 2.0 * radius * delta - delta * delta)), delta


CHORD_FRONT, DEFL_FRONT = patch_chord(STATIC_FRONT_CORNER)
CHORD_REAR, DEFL_REAR = patch_chord(STATIC_REAR_CORNER)
CHORD_MEAN = 0.5 * (CHORD_FRONT + CHORD_REAR)   # 0.2703 m


# ---------------------------------------------------------------------------
# Small deterministic helpers
# ---------------------------------------------------------------------------
def fnv1a64_bytes(data, h=0xCBF29CE484222325):
    for b in data:
        h ^= b
        h = (h * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def fnv1a64_doubles(values, h=0xCBF29CE484222325):
    for v in values:
        h = fnv1a64_bytes(struct.pack("<d", float(v)), h)
    return h


def pct(a, b):
    if b == 0.0:
        return 0.0 if a == 0.0 else float("inf")
    return (a - b) / abs(b) * 100.0


def rnd(x, n=6):
    return round(float(x), n)


# ---------------------------------------------------------------------------
# 1-D road profiles (height above flat road, only depends on longitudinal x)
# ---------------------------------------------------------------------------
class RectProfile:
    kind = "rect"

    def __init__(self, width, height, x0=0.0):
        self.width = width
        self.height_v = height
        self.x0 = x0

    def height(self, x):
        if self.x0 <= x <= self.x0 + self.width:
            return self.height_v
        return 0.0

    def deriv(self, x):
        return 0.0

    def integral(self, a, b):
        lo = max(a, self.x0)
        hi = min(b, self.x0 + self.width)
        return self.height_v * max(0.0, hi - lo)

    def support_intervals(self, thr):
        if self.height_v <= thr:
            return []
        return [(self.x0, self.x0 + self.width)]

    def max_window(self, a, b):
        lo = max(a, self.x0)
        hi = min(b, self.x0 + self.width)
        if hi <= lo:
            return 0.0, 0.0
        return self.height_v, 0.0

    def min_window(self, a, b):
        if a <= self.x0 and self.x0 + self.width <= b:
            return self.height_v, 0.0
        if b <= self.x0 or a >= self.x0 + self.width:
            return 0.0, 0.0
        # Not fully inside a rectangular plateau: the footprint touches both
        # the plateau and the flat road -> min = 0.
        return 0.0, 0.0

    def max_grad(self):
        return 0.0


class RaisedCosProfile:
    kind = "raised_cos"

    def __init__(self, width, height, x0=0.0):
        self.width = width
        self.height_v = height
        self.x0 = x0
        self.center = x0 + 0.5 * width

    def height(self, x):
        u = (x - self.x0) / self.width
        if u <= 0.0 or u >= 1.0:
            return 0.0
        return 0.5 * self.height_v * (1.0 - math.cos(2.0 * math.pi * u))

    def deriv(self, x):
        u = (x - self.x0) / self.width
        if u <= 0.0 or u >= 1.0:
            return 0.0
        return 0.5 * self.height_v * (2.0 * math.pi / self.width) * math.sin(2.0 * math.pi * u)

    def integral(self, a, b):
        lo = max(a, self.x0)
        hi = min(b, self.x0 + self.width)
        if hi <= lo:
            return 0.0
        w = self.width
        h = self.height_v
        u1 = lo - self.x0
        u2 = hi - self.x0

        def F(u):
            return 0.5 * h * (u - (w / (2.0 * math.pi)) * math.sin(2.0 * math.pi * u / w))

        return F(u2) - F(u1)

    def support_intervals(self, thr):
        if self.height_v <= thr:
            return []
        arg = max(-1.0, min(1.0, 1.0 - 2.0 * thr / self.height_v))
        u_thr = self.width / (2.0 * math.pi) * math.acos(arg)
        return [(self.x0 + u_thr, self.x0 + self.width - u_thr)]

    def max_window(self, a, b):
        if b <= self.x0 or a >= self.x0 + self.width:
            return 0.0, 0.0
        if a <= self.center <= b:
            return self.height_v, 0.0
        if b < self.center:
            hi = min(b, self.x0 + self.width)
            return self.height(hi), self.deriv(hi)
        lo = max(a, self.x0)
        return self.height(lo), self.deriv(lo)

    def min_window(self, a, b):
        if a <= self.x0 + 1e-15 or b >= self.x0 + self.width - 1e-15:
            return 0.0, 0.0
        if b <= self.x0 or a >= self.x0 + self.width:
            return 0.0, 0.0
        ha = self.height(a)
        hb = self.height(b)
        if ha <= hb:
            return ha, self.deriv(a)
        return hb, self.deriv(b)

    def max_grad(self):
        return 0.5 * self.height_v * 2.0 * math.pi / self.width


class RumbleProfile:
    kind = "rumble"

    def __init__(self, n_ribs=RUMBLE_RIBS, rib_width=RUMBLE_RIB,
                 pitch=RUMBLE_PITCH, height=RUMBLE_HEIGHT, x0=None):
        self.n_ribs = n_ribs
        self.rib_width = rib_width
        self.pitch = pitch
        self.height_v = height
        self.length = (n_ribs - 1) * pitch + rib_width
        self.x0 = (-0.5 * self.length) if x0 is None else x0

    def _local(self, x):
        t = x - self.x0
        if t < 0.0 or t >= self.n_ribs * self.pitch:
            return None
        i = int(t // self.pitch)
        if i >= self.n_ribs:
            return None
        u = t - i * self.pitch
        if u <= 0.0 or u >= self.rib_width:
            return None
        return u

    def height(self, x):
        u = self._local(x)
        if u is None:
            return 0.0
        return 0.5 * self.height_v * (1.0 - math.cos(2.0 * math.pi * u / self.rib_width))

    def deriv(self, x):
        u = self._local(x)
        if u is None:
            return 0.0
        return (0.5 * self.height_v * (2.0 * math.pi / self.rib_width)
                * math.sin(2.0 * math.pi * u / self.rib_width))

    def _rib_integral(self, u1, u2):
        w = self.rib_width
        h = self.height_v

        def F(u):
            return 0.5 * h * (u - (w / (2.0 * math.pi)) * math.sin(2.0 * math.pi * u / w))

        return F(max(0.0, min(w, u2))) - F(max(0.0, min(w, u1)))

    def integral(self, a, b):
        lo = max(a, self.x0)
        hi = min(b, self.x0 + self.n_ribs * self.pitch)
        if hi <= lo:
            return 0.0
        i0 = max(0, int((lo - self.x0) // self.pitch))
        i1 = min(self.n_ribs - 1, int((hi - self.x0) // self.pitch))
        total = 0.0
        for i in range(i0, i1 + 1):
            r0 = self.x0 + i * self.pitch
            u1 = max(lo, r0) - r0
            u2 = min(hi, r0 + self.rib_width) - r0
            if u2 > u1:
                total += self._rib_integral(u1, u2)
        return total

    def support_intervals(self, thr):
        if self.height_v <= thr:
            return []
        arg = max(-1.0, min(1.0, 1.0 - 2.0 * thr / self.height_v))
        u_thr = self.rib_width / (2.0 * math.pi) * math.acos(arg)
        out = []
        for i in range(self.n_ribs):
            r0 = self.x0 + i * self.pitch
            out.append((r0 + u_thr, r0 + self.rib_width - u_thr))
        return out

    def max_window(self, a, b):
        # Highest point inside [a,b]: a rib peak or one of the window ends.
        best_val = 0.0
        best_deriv = 0.0
        best_kind = "none"
        ha = self.height(a)
        hb = self.height(b)
        if ha > best_val:
            best_val, best_deriv, best_kind = ha, self.deriv(a), "a"
        if hb > best_val:
            best_val, best_deriv, best_kind = hb, self.deriv(b), "b"
        # rib centres inside window
        t_lo = a - self.x0
        t_hi = b - self.x0
        i0 = max(0, int(math.ceil((t_lo - 0.5 * self.rib_width) / self.pitch)))
        i1 = min(self.n_ribs - 1, int(math.floor((t_hi - 0.5 * self.rib_width) / self.pitch)))
        for i in range(i0, i1 + 1):
            c = self.x0 + i * self.pitch + 0.5 * self.rib_width
            if a <= c <= b:
                if self.height_v > best_val:
                    best_val, best_deriv, best_kind = self.height_v, 0.0, "peak"
                break
        return best_val, best_deriv

    def min_window(self, a, b):
        if b - a >= self.rib_width:
            return 0.0, 0.0
        t = a - self.x0
        i = int(t // self.pitch)
        if i < 0 or i >= self.n_ribs:
            return 0.0, 0.0
        r0 = self.x0 + i * self.pitch
        if a <= r0 or b >= r0 + self.rib_width:
            return 0.0, 0.0
        ha = self.height(a)
        hb = self.height(b)
        if ha <= hb:
            return ha, self.deriv(a)
        return hb, self.deriv(b)

    def max_grad(self):
        return 0.5 * self.height_v * 2.0 * math.pi / self.rib_width


class Feature:
    """A profile extruded over a lateral band [y0, y1]."""

    def __init__(self, profile, y0=-1.0, y1=1.0):
        self.profile = profile
        self.y0 = y0
        self.y1 = y1

    def support_rects(self, thr=THR_DETECT):
        return [(a, b, self.y0, self.y1)
                for (a, b) in self.profile.support_intervals(thr)]


def make_feature(kind, profile_style="rect"):
    """Feature constructors centred at x=0."""
    if kind == "kerb5":
        if profile_style == "cos":
            return Feature(RaisedCosProfile(0.05, KERB_HEIGHT, x0=-0.025))
        return Feature(RectProfile(0.05, KERB_HEIGHT, x0=-0.025))
    if kind == "kerb10":
        if profile_style == "cos":
            return Feature(RaisedCosProfile(0.10, KERB_HEIGHT, x0=-0.05))
        return Feature(RectProfile(0.10, KERB_HEIGHT, x0=-0.05))
    if kind == "kerb103":
        return Feature(RaisedCosProfile(1.03, KERB_HEIGHT, x0=-0.515))
    if kind == "rumble":
        return Feature(RumbleProfile(n_ribs=RUMBLE_RIBS), y0=-1.0, y1=1.0)
    raise ValueError("unknown feature %s" % kind)


# ---------------------------------------------------------------------------
# Footprint probe lattices and method catalogue
# ---------------------------------------------------------------------------
def offsets_1d(n, length):
    if n <= 1:
        return [0.0]
    return [-0.5 * length + i * length / (n - 1) for i in range(n)]


def lattice_2d(nu, nv, length, width):
    us = offsets_1d(nu, length)
    vs = offsets_1d(nv, width) if nv > 1 else [0.0]
    return [(u, v) for u in us for v in vs]


METHOD_BASES = [
    ("ray", {"kind": "point", "nu": 1, "nv": 1}),
    ("probe2", {"kind": "point", "nu": 2, "nv": 1}),
    ("probe3", {"kind": "point", "nu": 3, "nv": 1}),
    ("probe4", {"kind": "point", "nu": 4, "nv": 1}),
    ("probe7", {"kind": "point", "nu": 7, "nv": 1}),
    ("fp3x3", {"kind": "point", "nu": 3, "nv": 3}),
    ("fp3x5", {"kind": "point", "nu": 3, "nv": 5}),
    ("fp5x3", {"kind": "point", "nu": 5, "nv": 3}),
    ("fp5x5", {"kind": "point", "nu": 5, "nv": 5}),
    ("fp7x7", {"kind": "point", "nu": 7, "nv": 7}),
    ("swept_max", {"kind": "swept_max"}),
    ("swept_min", {"kind": "swept_min"}),
    ("swept_weighted", {"kind": "swept_weighted"}),
]


def build_methods():
    methods = {}
    for base, spec0 in METHOD_BASES:
        for rate in (960.0, 1920.0):
            spec = dict(spec0)
            spec["base"] = base
            spec["rate"] = rate
            spec["name"] = "%s_%d" % (base, int(rate))
            methods[spec["name"]] = spec
    # extra inner-rate variants for the coverage/gap sweep
    for base in ("ray", "probe3", "probe7", "swept_max"):
        spec0 = dict(METHOD_BASES[[b[0] for b in METHOD_BASES].index(base)][1])
        for rate in (240.0, 480.0):
            spec = dict(spec0)
            spec["base"] = base
            spec["rate"] = rate
            spec["name"] = "%s_%d" % (base, int(rate))
            methods[spec["name"]] = spec
    for base in ("ray", "swept_max", "swept_weighted", "probe3", "probe7"):
        spec0 = dict(METHOD_BASES[[b[0] for b in METHOD_BASES].index(base)][1])
        spec = dict(spec0)
        spec["base"] = base
        spec["rate"] = 7680.0
        spec["name"] = "%s_7680" % base
        methods[spec["name"]] = spec
    return methods


METHODS = build_methods()
DEFAULT_METHOD_NAMES = [
    "ray_960", "ray_1920",
    "probe2_960", "probe3_960", "probe4_960", "probe7_960",
    "fp3x3_960", "fp3x5_960", "fp5x3_960", "fp5x5_960",
    "swept_max_960", "swept_min_960", "swept_weighted_960",
]
RATE_METHOD_NAMES = [
    "ray_240", "ray_480", "ray_960", "ray_1920",
    "probe3_240", "probe3_480", "probe3_960", "probe3_1920",
    "probe7_960", "probe7_1920",
    "swept_max_240", "swept_max_480", "swept_max_960", "swept_max_1920",
]


# ---------------------------------------------------------------------------
# Exact phase-coverage calculation (measure over one sample-lattice period)
# ---------------------------------------------------------------------------
def intervals_union_measure(intervals, d):
    """Covered fraction of phase circle [0,d) by intervals of lattice offsets."""
    if d <= 0.0:
        return 0.0
    arcs = []
    for a, b in intervals:
        if b <= a:
            continue
        length = b - a
        if length >= d - 1e-13:
            return 1.0
        start = a % d
        end = start + length
        if end <= d:
            arcs.append((start, end))
        else:
            arcs.append((start, d))
            arcs.append((0.0, end - d))
    if not arcs:
        return 0.0
    arcs.sort()
    total = 0.0
    cur_a, cur_b = arcs[0]
    for a, b in arcs[1:]:
        if a <= cur_b + 1e-13:
            if b > cur_b:
                cur_b = b
        else:
            total += cur_b - cur_a
            cur_a, cur_b = a, b
    total += cur_b - cur_a
    return max(0.0, min(1.0, total / d))


def line_interval_in_rect(c0x, c0y, ex, ey, qx, qy, rect):
    x0, x1, y0, y1 = rect
    lo = -1e30
    hi = 1e30
    for base, d, A, B in ((c0x + qx, ex, x0, x1), (c0y + qy, ey, y0, y1)):
        if abs(d) < 1e-14:
            if base < A or base > B:
                return None
        else:
            t1 = (A - base) / d
            t2 = (B - base) / d
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > lo:
                lo = t1
            if t2 < hi:
                hi = t2
            if lo > hi:
                return None
    if hi < lo:
        return None
    return lo, hi


def sweep_overlap_line_interval(c0x, c0y, ex, ey, theta, L, W, rect):
    """Line c(s)=c0+s*e where oriented footprint (L x W, heading theta)
    overlaps axis-aligned rect (SAT conditions -> one s interval)."""
    x0, x1, y0, y1 = rect
    cax = 0.5 * (x0 + x1)
    cay = 0.5 * (y0 + y1)
    ux, uy = math.cos(theta), math.sin(theta)
    vx, vy = -uy, ux
    axes = ((1.0, 0.0), (0.0, 1.0), (ux, uy), (vx, vy))
    lo = -1e30
    hi = 1e30
    for nx, ny in axes:
        r_a = 0.5 * (x1 - x0) * abs(nx) + 0.5 * (y1 - y0) * abs(ny)
        r_b = 0.5 * L * abs(ux * nx + uy * ny) + 0.5 * W * abs(vx * nx + vy * ny)
        r = r_a + r_b
        d0 = (c0x - cax) * nx + (c0y - cay) * ny
        ed = ex * nx + ey * ny
        if abs(ed) < 1e-15:
            if abs(d0) > r + 1e-12:
                return None
        else:
            t1 = (-r - d0) / ed
            t2 = (r - d0) / ed
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > lo:
                lo = t1
            if t2 < hi:
                hi = t2
            if lo > hi:
                return None
    if hi < lo:
        return None
    return lo, hi


def footprint_inside_rect_line_interval(c0x, c0y, ex, ey, theta, L, W, rect):
    """Line interval where all 4 footprint corners lie inside axis-aligned rect."""
    x0, x1, y0, y1 = rect
    ux, uy = math.cos(theta), math.sin(theta)
    vx, vy = -uy, ux
    lo = -1e30
    hi = 1e30
    for su in (-0.5 * L, 0.5 * L):
        for sv in (-0.5 * W, 0.5 * W):
            qx = su * ux + sv * vx
            qy = su * uy + sv * vy
            iv = line_interval_in_rect(c0x, c0y, ex, ey, qx, qy, rect)
            if iv is None:
                return None
            lo = max(lo, iv[0])
            hi = min(hi, iv[1])
            if lo > hi:
                return None
    if hi < lo:
        return None
    return lo, hi


def scenario_params(scenario, L, W):
    if scenario == "straight_full":
        return {"theta": 0.0, "y_at": 0.0, "band": (-1.0, 1.0)}
    if scenario == "straight_edge_clip":
        return {"theta": 0.0, "y_at": 0.15 + 0.5 * W - 0.01, "band": (-0.15, 0.15)}
    if scenario == "diag15_full":
        return {"theta": math.radians(15.0), "y_at": 0.0, "band": (-1.0, 1.0)}
    if scenario == "diag15_edge_clip":
        return {"theta": math.radians(15.0), "y_at": 0.15 + 0.5 * W - 0.02,
                "band": (-0.15, 0.15)}
    if scenario == "angle15":
        return {"theta": math.radians(15.0), "y_at": 0.0, "band": (-1.0, 1.0)}
    if scenario == "angle90":
        return {"theta": math.radians(90.0), "y_at": 0.0, "band": (-0.15, 0.15)}
    raise ValueError("unknown scenario %s" % scenario)


def miss_rate_exact(method, feature, scenario, speed_mps, L, W, thr=THR_DETECT):
    """Exact miss fraction over one full sample-lattice phase period."""
    rate = method["rate"]
    d = speed_mps / rate
    if d <= 0.0:
        raise ValueError("speed must be positive")
    sc = scenario_params(scenario, L, W)
    theta = sc["theta"]
    ex, ey = math.cos(theta), math.sin(theta)
    c0x, c0y = 0.0, sc["y_at"]
    band0, band1 = sc["band"]
    rects = [(a, b, band0, band1)
             for (a, b) in feature.profile.support_intervals(thr)]
    intervals = []
    kind = method["kind"]
    if kind == "point":
        probes = lattice_2d(method["nu"], method["nv"], L, W)
        ux, uy = ex, ey
        vx, vy = -ey, ex
        for u, v in probes:
            qx = u * ux + v * vx
            qy = u * uy + v * vy
            for rect in rects:
                iv = line_interval_in_rect(c0x, c0y, ex, ey, qx, qy, rect)
                if iv is not None:
                    intervals.append(iv)
    elif kind in ("swept_max", "swept_weighted"):
        for rect in rects:
            iv = sweep_overlap_line_interval(c0x, c0y, ex, ey, theta, L, W, rect)
            if iv is not None:
                intervals.append(iv)
    elif kind == "swept_min":
        # geometric detection uses max contact height > thr (rectangle overlap);
        # load-response detection for swept_min is tracked separately.
        for rect in rects:
            iv = sweep_overlap_line_interval(c0x, c0y, ex, ey, theta, L, W, rect)
            if iv is not None:
                intervals.append(iv)
    else:
        raise ValueError("unknown method kind")
    covered = intervals_union_measure(intervals, d)
    return 1.0 - covered


def max_missed_width_straight(method, speed_mps, L):
    d = speed_mps / method["rate"]
    kind = method["kind"]
    if kind == "point":
        if method.get("nu", 1) <= 1:
            return d
        us = offsets_1d(method["nu"], L)
        residues = sorted(set(round(u % d, 12) for u in us))
        gaps = []
        n = len(residues)
        for i in range(n):
            a = residues[i]
            b = residues[(i + 1) % n]
            gap = (b - a) if i + 1 < n else (d - a + residues[0])
            gaps.append(gap)
        return max(gaps) if gaps else d
    if kind in ("swept_max", "swept_min", "swept_weighted"):
        return max(0.0, d - L)
    raise ValueError("unknown kind")


def max_missed_width_min_load(speed_mps, L):
    # swept_min can only raise the wheel when the whole chord is on the raised
    # feature, so any feature narrower than the chord is never supported.
    return L


# ---------------------------------------------------------------------------
# Quarter-car vertical dynamics (production-representative linear model)
# ---------------------------------------------------------------------------
def qc_derivs(state, g, gdx, speed, n0=STATIC_LOAD_Q, bump_stop=False):
    s, u, vs, vu = state
    gd = gdx * speed
    fs = K_SUSP * (u - s) + C_SUSP * (vu - vs)
    if bump_stop:
        comp = STATIC_TRAVEL + (u - s)
        if comp > 0.085:
            over = comp - 0.085
            fs += 2.8e6 * MASS_RATIO * over * over * (1.0 if over > 0 else -1.0)
    tire_inc = TIRE_K * (g - u) + TIRE_C * (gd - vu)
    n_contact = max(0.0, n0 + tire_inc)
    tire_pert = n_contact - n0
    a_s = fs / CORNER_MASS
    a_u = (tire_pert - fs) / UNSPRUNG_MASS
    return [vs, vu, a_s, a_u], n_contact


def qc_rk4_step_const(state, g, gdx, speed, h, n0=STATIC_LOAD_Q):
    """RK4 step with contact height/velocity held over one inner tick
    (production samples the height probe once per substep).  Returns
    y_next, f0, f1 (state derivatives at endpoints for Hermite interpolation)."""
    def deriv(st):
        return qc_derivs(st, g, gdx, speed, n0)[0]

    k1 = deriv(state)
    s2 = [state[i] + 0.5 * h * k1[i] for i in range(4)]
    k2 = deriv(s2)
    s3 = [state[i] + 0.5 * h * k2[i] for i in range(4)]
    k3 = deriv(s3)
    s4 = [state[i] + h * k3[i] for i in range(4)]
    k4 = deriv(s4)
    out = [state[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
           for i in range(4)]
    return out, k1, k4


def qc_hermite(y0, y1, f0, f1, h, frac):
    """Cubic Hermite interpolation of the state inside a tick."""
    t = frac
    t2 = t * t
    t3 = t2 * t
    h00 = 2.0 * t3 - 3.0 * t2 + 1.0
    h10 = t3 - 2.0 * t2 + t
    h01 = -2.0 * t3 + 3.0 * t2
    h11 = t3 - t2
    return [h00 * y0[i] + h10 * h * f0[i] + h01 * y1[i] + h11 * h * f1[i]
            for i in range(4)]


def make_ground_eval(method, profile, L, mode="max"):
    kind = method["kind"]
    if kind == "point":
        us = offsets_1d(method.get("nu", 1), L)
        # For a laterally uniform strip the lateral probes repeat the same
        # longitudinal samples; effective height is max over samples.
        if method.get("nu", 1) <= 1:
            def ground_ray(x):
                return profile.height(x), profile.deriv(x)
            return ground_ray

        def ground_probe(x):
            best_h = -1.0
            best_d = 0.0
            for o in us:
                val = profile.height(x + o)
                if val > best_h:
                    best_h = val
                    best_d = profile.deriv(x + o)
            if best_h <= 0.0:
                return 0.0, 0.0
            return best_h, best_d
        return ground_probe
    if kind == "swept_max":
        def ground_smax(x):
            return profile.max_window(x - 0.5 * L, x + 0.5 * L)
        return ground_smax
    if kind == "swept_min":
        def ground_smin(x):
            return profile.min_window(x - 0.5 * L, x + 0.5 * L)
        return ground_smin
    if kind == "swept_weighted":
        def ground_sw(x):
            a = x - 0.5 * L
            b = x + 0.5 * L
            g = profile.integral(a, b) / L
            d = (profile.height(b) - profile.height(a)) / L
            return g, d
        return ground_sw
    raise ValueError("unknown method kind %s" % kind)


def _interp_crossing(t0, y0, t1, y1, thr):
    if y1 == y0:
        return t1
    frac = (thr - y0) / (y1 - y0)
    frac = max(0.0, min(1.0, frac))
    return t0 + frac * (t1 - t0)


def simulate_load_core(ground_eval, speed, rate, x_start, x_end, t_c,
                       t_win0, t_win1, n0=STATIC_LOAD_Q):
    """Integrate the quarter-car along a path with contact held per inner tick."""
    h = 1.0 / rate
    dx = speed * h
    dist = x_end - x_start
    n_steps = int(math.ceil(dist / dx)) + 2
    state = [0.0, 0.0, 0.0, 0.0]
    peak_load = n0
    peak_travel = 0.0
    g_tick = []
    t_tick = []
    fine_t = []
    fine_n = []
    fine_c = []
    x = x_start
    # Contact is queried once per inner tick (one height probe / sweep query
    # per substep) and held for that substep; the state is integrated with RK4
    # and Hermite sub-samples are used for peak/impulse metrics only.
    for k in range(n_steps):
        g, gdx = ground_eval(x)
        t = k * h
        g_tick.append(g)
        t_tick.append(t)
        y_next, f0, f1 = qc_rk4_step_const(state, g, gdx, speed, h, n0)
        for j in range(4):
            frac = j / 4.0
            ys = qc_hermite(state, y_next, f0, f1, h, frac)
            _, nc = qc_derivs(ys, g, gdx, speed, n0)
            tt = t + frac * h
            fine_t.append(tt)
            fine_n.append(nc)
            fine_c.append(ys[1] - ys[0])
            if nc > peak_load:
                peak_load = nc
            if ys[1] - ys[0] > peak_travel:
                peak_travel = ys[1] - ys[0]
        if k == n_steps - 1:
            fine_t.append(t + h)
            _, nc = qc_derivs(y_next, g, gdx, speed, n0)
            fine_n.append(nc)
            fine_c.append(y_next[1] - y_next[0])
            if nc > peak_load:
                peak_load = nc
            if y_next[1] - y_next[0] > peak_travel:
                peak_travel = y_next[1] - y_next[0]
            break
        state = y_next
        x += dx

    # entry / exit time of effective ground height > ENTRY_THR (linear interp)
    t_entry = None
    t_exit = None
    for k in range(1, len(g_tick)):
        if g_tick[k] > ENTRY_THR and g_tick[k - 1] <= ENTRY_THR:
            t_entry = _interp_crossing(t_tick[k - 1], g_tick[k - 1],
                                       t_tick[k], g_tick[k], ENTRY_THR)
            break
    for k in range(len(g_tick) - 1, 0, -1):
        if g_tick[k - 1] > ENTRY_THR and g_tick[k] <= ENTRY_THR:
            t_exit = _interp_crossing(t_tick[k - 1], g_tick[k - 1],
                                      t_tick[k], g_tick[k], ENTRY_THR)
            break
    if g_tick and g_tick[-1] > ENTRY_THR:
        t_exit = t_tick[-1]

    # fixed-window excess vertical impulse int (N - N0) dt on the fine grid
    def value_at(tt):
        if tt <= fine_t[0]:
            return fine_n[0] - n0
        if tt >= fine_t[-1]:
            return fine_n[-1] - n0
        lo, hi = 0, len(fine_t) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if fine_t[mid] <= tt:
                lo = mid
            else:
                hi = mid
        if fine_t[hi] == fine_t[lo]:
            return fine_n[lo] - n0
        frac = (tt - fine_t[lo]) / (fine_t[hi] - fine_t[lo])
        return ((fine_n[lo] - n0)
                + frac * ((fine_n[hi] - n0) - (fine_n[lo] - n0)))

    impulse = 0.0
    if fine_t[0] < t_win0 < fine_t[-1] and fine_t[0] < t_win1 < fine_t[-1]:
        tt = t_win0
        prev_t = tt
        prev_v = value_at(tt)
        for k in range(len(fine_t)):
            if fine_t[k] <= t_win0 or fine_t[k] >= t_win1:
                continue
            impulse += 0.5 * (prev_v + (fine_n[k] - n0)) * (fine_t[k] - prev_t)
            prev_t = fine_t[k]
            prev_v = fine_n[k] - n0
        impulse += 0.5 * (prev_v + value_at(t_win1)) * (t_win1 - prev_t)
    return {
        "peak_load": peak_load,
        "peak_excess_load": peak_load - n0,
        "peak_travel_delta": peak_travel,
        "impulse_excess": impulse,
        "t_entry_rel": None if t_entry is None else t_entry - t_c,
        "t_exit_rel": None if t_exit is None else t_exit - t_c,
        "entry_time": t_entry,
        "exit_time": t_exit,
        "t_center": t_c,
        "g_peak": max(g_tick) if g_tick else 0.0,
        "load_detected": (peak_load - n0) > 100.0,
        "n_steps": n_steps,
    }


def simulate_load_crossing(profile, speed, method, phase, L,
                           window_after=0.25, n0=STATIC_LOAD_Q):
    """Simulate a straight crossing of a smooth kerb profile.

    Returns metrics: peak contact load, peak dynamic suspension compression,
    fixed-window excess vertical impulse, relative entry/exit times and
    samples for diagnostics.  Feature is centred at x=0.
    """
    rate = method["rate"]
    w = profile.width if hasattr(profile, "width") else getattr(profile, "length", 0.0)
    if hasattr(profile, "length"):
        w = profile.length
    x_start = -(0.5 * L + 0.5 * w + 0.20) + phase
    x_end = 0.5 * L + 0.5 * w + 0.10 + speed * window_after
    ground_eval = make_ground_eval(method, profile, L)
    t_c = (0.0 - x_start) / speed
    t_win0 = t_c - (0.5 * w + 0.5 * L + 0.03) / speed
    t_win1 = t_c + (0.5 * w + 0.5 * L + 0.03) / speed
    return simulate_load_core(ground_eval, speed, rate, x_start, x_end,
                              t_c, t_win0, t_win1, n0)


def make_angled_ground_eval(method, profile, L, W, alpha):
    """Ground height/dx along a path at angle alpha from the strip direction.

    The strip runs along x with cross-section profile across y; wheel heading
    is alpha relative to x, so the along-path normal speed fraction is sin(alpha)
    and the footprint normal interval is
    [-(L|sin a|+W|cos a|)/2, +(L|sin a|+W|cos a|)/2].
    """
    sa = math.sin(alpha)
    ca = math.cos(alpha)
    kind = method["kind"]
    if kind == "point":
        lattice = lattice_2d(method.get("nu", 1), method.get("nv", 1), L, W)
        offs = [u * sa + v * ca for (u, v) in lattice]
        if len(offs) == 1 and abs(offs[0]) < 1e-15:
            def g_ray(x):
                y = x * sa
                return profile.height(y), profile.deriv(y) * sa
            return g_ray

        def g_probe(x):
            y = x * sa
            best_h = -1.0
            best_d = 0.0
            for o in offs:
                val = profile.height(y + o)
                if val > best_h:
                    best_h = val
                    best_d = profile.deriv(y + o) * sa
            if best_h <= 0.0:
                return 0.0, 0.0
            return best_h, best_d
        return g_probe
    if kind == "swept_max":
        xh = 0.5 * (L * abs(sa) + W * abs(ca))

        def g_smax(x):
            y = x * sa
            val, dval_dy = profile.max_window(y - xh, y + xh)
            return val, dval_dy * sa
        return g_smax
    if kind == "swept_min":
        xh = 0.5 * (L * abs(sa) + W * abs(ca))

        def g_smin(x):
            y = x * sa
            val, dval_dy = profile.min_window(y - xh, y + xh)
            return val, dval_dy * sa
        return g_smin
    raise ValueError("angled ground eval supports point/swept_max/swept_min only")


def simulate_load_angle(profile, speed, method_name, alpha, phase, L, W,
                        window_after=0.20, n0=STATIC_LOAD_Q):
    method = METHODS[method_name] if isinstance(method_name, str) else method_name
    rate = method["rate"]
    sa = math.sin(alpha)
    w = profile.width if hasattr(profile, "width") else profile.length
    xh = 0.5 * (L * abs(sa) + W * abs(math.cos(alpha)))
    # in path distance the profile has half-extent w/(2 sin a) and the
    # footprint projection has half-extent xh/sin a
    path_half_profile = 0.5 * w / max(sa, 1e-6)
    path_half_fp = xh / max(sa, 1e-6)
    x_start = -(path_half_profile + path_half_fp + 0.20) + phase
    x_end = path_half_profile + path_half_fp + 0.10 + speed * window_after
    ground_eval = make_angled_ground_eval(method, profile, L, W, alpha)
    t_c = -x_start / speed
    half_contact_path = path_half_profile + path_half_fp + 0.03
    t_win0 = t_c - half_contact_path / speed
    t_win1 = t_c + half_contact_path / speed
    return simulate_load_core(ground_eval, speed, rate, x_start, x_end,
                              t_c, t_win0, t_win1, n0)


def angle_entry_miss_rate(method, feature, angle_deg, speed, L, W):
    """Exact miss fraction for a wheel crossing a strip running along x at angle
    alpha from x (profile across y).  Convert to the 1-D normal coordinate:
    normal speed = v*sin(alpha) and probe normal offsets = u*sin + v*cos."""
    rate = method["rate"]
    d_path = speed / rate
    alpha = math.radians(angle_deg)
    sa = abs(math.sin(alpha))
    if sa < 1e-9:
        return 1.0
    # Along-path lattice spacing d_path projects to normal spacing d_n=d_path*sa.
    d_n = d_path * sa
    intervals = feature.profile.support_intervals(THR_DETECT)
    if not intervals:
        return 1.0
    kind = method["kind"]
    s_intervals = []
    if kind == "point":
        lattice = lattice_2d(method.get("nu", 1), method.get("nv", 1), L, W)
        offs = [u * math.sin(alpha) + v * math.cos(alpha) for (u, v) in lattice]
        for o in offs:
            for a, b in intervals:
                s_intervals.append((a - o, b - o))
    else:
        xh = 0.5 * (L * sa + W * abs(math.cos(alpha)))
        for a, b in intervals:
            s_intervals.append((a - xh, b + xh))
    covered = intervals_union_measure(s_intervals, d_n)
    return 1.0 - covered


def make_load_profile(kind):
    if kind == "kerb103":
        return RaisedCosProfile(1.03, KERB_HEIGHT, x0=-0.515)
    if kind == "kerb030":
        return RaisedCosProfile(0.30, KERB_HEIGHT, x0=-0.15)
    if kind == "kerb010":
        return RaisedCosProfile(0.10, KERB_HEIGHT, x0=-0.05)
    if kind == "kerb005":
        return RaisedCosProfile(0.05, KERB_HEIGHT, x0=-0.025)
    raise ValueError(kind)


_REF_CACHE = {}


def reference_metrics(kind, speed, L, rate=7680.0):
    key = (kind, round(speed, 6), round(L, 6), rate)
    if key in _REF_CACHE:
        return _REF_CACHE[key]
    prof = make_load_profile(kind)
    method = {"kind": "swept_max", "rate": rate}
    met = simulate_load_crossing(prof, speed, method, 0.0, L)
    _REF_CACHE[key] = met
    return met


def evaluate_load_method(kind, speed, method_name, L, n_phases=8):
    prof = make_load_profile(kind)
    method = METHODS[method_name]
    ref = reference_metrics(kind, speed, L)
    d = speed / method["rate"]
    rows = []
    for i in range(n_phases):
        phase = i * d / n_phases
        met = simulate_load_crossing(prof, speed, method, phase, L)
        rows.append(met)
    # aggregate errors vs reference
    def rel_err(val, ref_val, floor):
        if ref_val <= floor:
            return 0.0 if val <= floor else 100.0
        return (val - ref_val) / abs(ref_val) * 100.0

    peak_err = []
    excess_err = []
    travel_err = []
    imp_err = []
    entry_err = []
    exit_err = []
    miss_phases = 0
    for met in rows:
        peak_err.append(rel_err(met["peak_load"], ref["peak_load"], 1.0))
        excess_err.append(rel_err(met["peak_excess_load"], ref["peak_excess_load"], 1.0))
        travel_err.append(rel_err(met["peak_travel_delta"], ref["peak_travel_delta"], 1e-5))
        imp_err.append(rel_err(met["impulse_excess"], ref["impulse_excess"], 1e-4))
        if not met["load_detected"]:
            miss_phases += 1
        if (met["t_entry_rel"] is not None) and (ref["t_entry_rel"] is not None):
            entry_err.append((met["t_entry_rel"] - ref["t_entry_rel"]) * 1000.0)
        if (met["t_exit_rel"] is not None) and (ref["t_exit_rel"] is not None):
            exit_err.append((met["t_exit_rel"] - ref["t_exit_rel"]) * 1000.0)

    def stats(vals):
        if not vals:
            return {"mean": None, "max_abs": None, "min": None}
        return {"mean": sum(vals) / len(vals),
                "max_abs": max(abs(v) for v in vals),
                "min": min(vals)}

    out = {
        "method": method_name,
        "feature": kind,
        "speed_kph": speed * 3.6,
        "speed_mps": speed,
        "rate_hz": method["rate"],
        "n_phases": n_phases,
        "load_miss_fraction": miss_phases / float(n_phases),
        "peak_load_ref_N": ref["peak_load"],
        "peak_excess_ref_N": ref["peak_excess_load"],
        "travel_ref_m": ref["peak_travel_delta"],
        "impulse_ref_Ns": ref["impulse_excess"],
        "entry_ref_ms": None if ref["t_entry_rel"] is None else ref["t_entry_rel"] * 1000.0,
        "exit_ref_ms": None if ref["t_exit_rel"] is None else ref["t_exit_rel"] * 1000.0,
        "peak_load_err_pct": stats(peak_err),
        "peak_excess_err_pct": stats(excess_err),
        "travel_err_pct": stats(travel_err),
        "impulse_err_pct": stats(imp_err),
        "entry_timing_err_ms": stats(entry_err),
        "exit_timing_err_ms": stats(exit_err),
    }
    return out


# ---------------------------------------------------------------------------
# Experiment 1 — kerb hit/miss sweep and load/timing validation
# ---------------------------------------------------------------------------
def run_exp1(emit_rows=True):
    print("=== Experiment 1: kerb hit/miss sweep and load/timing validation ===")
    L = CHORD_MEAN
    W = TIRE_WIDTH
    result = {
        "assumptions": {
            "contact_chord_m": L,
            "chord_front_m": CHORD_FRONT,
            "chord_rear_m": CHORD_REAR,
            "tire_width_m": W,
            "tire_radius_m": WHEEL_RADIUS,
            "kerb_height_m": KERB_HEIGHT,
            "detect_threshold_m": THR_DETECT,
            "entry_threshold_m": ENTRY_THR,
            "point_effective_height": "max over probes",
            "swept_variants": "max/min/weighted (uniform area mean) over footprint interval",
            "load_dynamics": "linear 2-DOF quarter-car, RK4, front/mean corner load 5971.8 N",
            "reference": "7680 Hz continuous swept_max footprint with RK4",
        },
        "miss_rates": {},
        "max_missed_width": {},
        "load_validation": {},
    }
    # Baseline parameters printed as rows
    for name, val in (
        ("chord_mean_m", L), ("chord_front_m", CHORD_FRONT),
        ("chord_rear_m", CHORD_REAR), ("tire_width_m", W),
        ("static_front_corner_N", STATIC_FRONT_CORNER),
        ("static_rear_corner_N", STATIC_REAR_CORNER),
        ("task_approx_front_corner_N", 5959.0),
        ("task_approx_rear_corner_N", 6368.0),
        ("static_avg_corner_N", STATIC_AVG_CORNER),
        ("wheel_rate_N_per_m", K_SUSP), ("damper_c_Ns_per_m", C_SUSP),
        ("tire_k_N_per_m", TIRE_K), ("inner_hz", INNER_HZ),
    ):
        result["assumptions"][name] = val
        if emit_rows:
            print("TOUR CONTACT STUDY param %s=%.6g" % (name, val))

    # --- 1A. Exact miss rates, straight full strip ------------------------
    features = ["kerb5", "kerb10", "kerb103", "rumble", "kerb5_cos"]
    feat_map = {
        "kerb5": make_feature("kerb5", "rect"),
        "kerb10": make_feature("kerb10", "rect"),
        "kerb103": make_feature("kerb103"),
        "rumble": make_feature("rumble"),
        "kerb5_cos": make_feature("kerb5", "cos"),
    }
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        result["miss_rates"][skey] = {}
        for fname in features:
            feat = feat_map[fname]
            result["miss_rates"][skey][fname] = {}
            for mname in DEFAULT_METHOD_NAMES:
                method = METHODS[mname]
                miss = miss_rate_exact(method, feat, "straight_full", speed, L, W)
                rec = {"straight_full": miss}
                for sc in ("straight_edge_clip", "diag15_full", "diag15_edge_clip"):
                    rec[sc] = miss_rate_exact(method, feat, sc, speed, L, W)
                result["miss_rates"][skey][fname][mname] = rec
                if emit_rows and fname in ("kerb5", "kerb10", "kerb103", "rumble"):
                    print("TOUR CONTACT STUDY exp1_miss speed_kph=%.1f feature=%s method=%s "
                          "straight=%.6f edge_clip=%.6f diag15=%.6f diag15_edge=%.6f"
                          % (speed_kph, fname, mname, rec["straight_full"],
                             rec["straight_edge_clip"], rec["diag15_full"],
                             rec["diag15_edge_clip"]))

    # --- 1B. Max missed feature width (straight) --------------------------
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        result["max_missed_width"][skey] = {}
        for mname in DEFAULT_METHOD_NAMES:
            method = METHODS[mname]
            G = max_missed_width_straight(method, speed, L)
            rec = {
                "travel_m": speed / method["rate"],
                "max_missed_width_m": G,
                "guaranteed_hit_width_m": G,
            }
            if method["base"] == "swept_min":
                rec["min_load_max_missed_width_m"] = L
            result["max_missed_width"][skey][mname] = rec
            if emit_rows:
                print("TOUR CONTACT STUDY exp1_width speed_kph=%.1f method=%s "
                      "substep_m=%.6f max_missed_width_m=%.6f guaranteed_width_m=%.6f"
                      % (speed_kph, mname, speed / method["rate"], G, G))

    # --- 1C. Inner-rate coverage table (240/480/960/1920) -----------------
    rate_table = {}
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        rate_table[skey] = {}
        for mname in RATE_METHOD_NAMES:
            method = METHODS[mname]
            feat = feat_map["kerb5"]
            miss5 = miss_rate_exact(method, feat, "straight_full", speed, L, W)
            miss10 = miss_rate_exact(method, feat_map["kerb10"], "straight_full", speed, L, W)
            G = max_missed_width_straight(method, speed, L)
            rec = {
                "rate_hz": method["rate"],
                "substep_m": speed / method["rate"],
                "miss_kerb5": miss5,
                "miss_kerb10": miss10,
                "max_missed_width_m": G,
                "continuous_overlap_m": max(0.0, L - speed / method["rate"]),
                "uncovered_gap_m": max(0.0, speed / method["rate"] - L),
            }
            rate_table[skey][mname] = rec
            if emit_rows and speed_kph == 300.0:
                print("TOUR CONTACT STUDY exp1_rate speed_kph=300 method=%s substep_m=%.6f "
                      "miss_kerb5=%.6f miss_kerb10=%.6f max_missed_width_m=%.6f"
                      % (mname, rec["substep_m"], miss5, miss10, G))
    result["rate_table"] = rate_table

    # --- 1D. Load / timing / impulse validation ---------------------------
    load_features = ["kerb103", "kerb030"]
    load_methods = [
        "ray_960", "ray_1920",
        "probe2_960", "probe3_960", "probe4_960", "probe7_960",
        "fp3x3_960", "fp5x5_960",
        "swept_max_960", "swept_min_960", "swept_weighted_960",
        "swept_max_1920", "swept_weighted_1920",
    ]
    for fkind in load_features:
        result["load_validation"][fkind] = {}
        for speed_kph in SPEEDS_KPH:
            speed = kph(speed_kph)
            skey = "%.1f" % speed_kph
            result["load_validation"][fkind][skey] = {}
            for mname in load_methods:
                rec = evaluate_load_method(fkind, speed, mname, L, n_phases=8)
                result["load_validation"][fkind][skey][mname] = rec
                if emit_rows:
                    print("TOUR CONTACT STUDY exp1_load feature=%s speed_kph=%.1f method=%s "
                          "load_miss=%.3f peak_load_ref_N=%.2f peak_load_err_pct=%.3f "
                          "excess_err_pct=%.3f travel_ref_m=%.5f travel_err_pct=%.3f "
                          "impulse_err_pct=%.3f entry_err_ms=%.3f exit_err_ms=%.3f"
                          % (fkind, speed_kph, mname, rec["load_miss_fraction"],
                             rec["peak_load_ref_N"],
                             rec["peak_load_err_pct"]["mean"],
                             rec["peak_excess_err_pct"]["mean"],
                             rec["travel_ref_m"],
                             rec["travel_err_pct"]["mean"],
                             rec["impulse_err_pct"]["mean"],
                             rec["entry_timing_err_ms"]["mean"] or 0.0,
                             rec["exit_timing_err_ms"]["mean"] or 0.0))

    # Reference convergence check (7680 vs 15360) on kerb030 at 300 km/h
    speed = kph(300.0)
    ref7680 = reference_metrics("kerb030", speed, L, 7680.0)
    ref15360 = reference_metrics("kerb030", speed, L, 15360.0)
    conv = {
        "peak_load_rel_diff": (ref15360["peak_load"] - ref7680["peak_load"]) / ref7680["peak_load"],
        "peak_excess_rel_diff": pct(ref15360["peak_excess_load"], ref7680["peak_excess_load"]) / 100.0,
        "travel_rel_diff": pct(ref15360["peak_travel_delta"], ref7680["peak_travel_delta"]) / 100.0,
        "impulse_rel_diff": pct(ref15360["impulse_excess"], ref7680["impulse_excess"]) / 100.0,
    }
    result["reference_convergence_7680_vs_15360"] = conv
    if emit_rows:
        print("TOUR CONTACT STUDY exp1_refconv feature=kerb030 speed_kph=300 "
              "peak_excess_rel_diff=%.6e travel_rel_diff=%.6e impulse_rel_diff=%.6e"
              % (conv["peak_excess_rel_diff"], conv["travel_rel_diff"],
                 conv["impulse_rel_diff"]))
    return result


# ---------------------------------------------------------------------------
# Experiment 2 — multi-point force distribution, heightfields and moments
# ---------------------------------------------------------------------------
def _normal_from_grad(gx, gy):
    inv = 1.0 / math.sqrt(gx * gx + gy * gy + 1.0)
    return (-gx * inv, -gy * inv, inv)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1],
            a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0])


def _smooth_step01(t):
    if t <= 0.0:
        return 0.0
    if t >= 1.0:
        return 1.0
    return 0.5 * (1.0 - math.cos(math.pi * t))


def _smooth_step01_d(t):
    if t <= 0.0 or t >= 1.0:
        return 0.0
    return 0.5 * math.pi * math.sin(math.pi * t)


class FlatScene:
    name = "flat"

    def height_grad(self, x, y):
        return 0.0, 0.0, 0.0


class PlaneScene:
    """Uniform plane: long slope rises along +x, bank rises along +y."""

    def __init__(self, angle_rad, axis):
        self.name = "plane_%s" % axis
        self.angle = angle_rad
        self.axis = axis
        self.tan = math.tan(angle_rad)

    def height_grad(self, x, y):
        if self.axis == "long":
            return self.tan * x, self.tan, 0.0
        return self.tan * y, 0.0, self.tan

    def normal(self, x, y):
        _, gx, gy = self.height_grad(x, y)
        return _normal_from_grad(gx, gy)


class SmoothKerbHalfspace:
    """Drivable kerb/step face: h = H*S(s/ramp), s along a horizontal direction."""

    def __init__(self, height=KERB_HEIGHT, ramp=0.06, angle_deg=90.0,
                 x0=0.0, y0=0.0):
        self.name = "kerb_halfspace"
        self.height = height
        self.ramp = ramp
        phi = math.radians(angle_deg)
        self.cx, self.cy = math.cos(phi), math.sin(phi)
        self.x0, self.y0 = x0, y0

    def height_grad(self, x, y):
        s = (x - self.x0) * self.cx + (y - self.y0) * self.cy
        t = s / self.ramp
        h = self.height * _smooth_step01(t)
        dhds = self.height * _smooth_step01_d(t) / self.ramp
        return h, dhds * self.cx, dhds * self.cy


class SmoothKerbStrip:
    """Finite-width raised strip with smooth ramps on both sides."""

    def __init__(self, height=KERB_HEIGHT, half_width=0.05, ramp=0.04,
                 angle_deg=25.0, x0=0.0, y0=0.0):
        self.name = "kerb_strip"
        self.height = height
        self.half_width = half_width
        self.ramp = ramp
        self.x0, self.y0 = x0, y0
        phi = math.radians(angle_deg)
        # perpendicular coordinate s = -(x-x0)*sin(phi) + (y-y0)*cos(phi)
        self.sx, self.sy = -math.sin(phi), math.cos(phi)

    def _profile(self, s):
        b = self.half_width
        r = self.ramp
        # rises 0->H over [-b-r,-b], flat H on [-b,b], falls over [b,b+r]
        up = _smooth_step01((s + b + r) / r)
        dn = _smooth_step01((s - b) / r)
        h = self.height * (up - dn)
        dup = _smooth_step01_d((s + b + r) / r) / r
        ddn = _smooth_step01_d((s - b) / r) / r
        d = self.height * (dup - ddn)
        return h, d

    def height_grad(self, x, y):
        s = (x - self.x0) * self.sx + (y - self.y0) * self.sy
        h, dhds = self._profile(s)
        return h, dhds * self.sx, dhds * self.sy


class GrassDropScene:
    """Road x<edge at h=0, grass x>=edge at h=-drop (horizontal faces)."""

    def __init__(self, drop=0.05, axis="y"):
        self.name = "grass_drop"
        self.drop = drop
        self.axis = axis

    def height_grad(self, x, y, edge=0.0):
        coord = y if self.axis == "y" else x
        return (-self.drop if coord >= edge else 0.0), 0.0, 0.0


class VerticalWallScene:
    """Vertical step / wall: h=0 for x<x_wall, h=wall_h for x>=x_wall."""

    def __init__(self, wall_h=0.5, x_wall=0.06):
        self.name = "vertical_wall"
        self.wall_h = wall_h
        self.x_wall = x_wall

    def height_grad(self, x, y):
        return (self.wall_h if x >= self.x_wall else 0.0), 0.0, 0.0


def eval_bed(scene, wx, wy, heading, length, width, nu, nv, n_static,
             cg=(0.0, 0.0, CG_HEIGHT), hub_mode="frozen",
             wall_aware=False, climb_limit=0.12, slope_limit=1.2,
             wall_info=None, plane_settle=True, force_lateral=None,
             edge=0.0):
    """Evaluate a multi-point tire bed (independent unilateral normal springs)
    over a footprint rectangle.

    Each sample i has vertical compression delta_i = delta_target + (h_i - h_ref)
    (hub held at static ride height, vertical penetration), unilateral normal
    magnitude N_i = max(0, k_i * delta_i), force vector N_i * n_i along the
    local ground normal n_i, applied at ground contact point p_i.

    hub_mode="frozen": delta_target = delta0, h_ref = ground height under the
        wheel centre (road datum for grass-drop/wall scenes).
    hub_mode="plane": delta_target = delta0*cos(angle), h_ref = plane height
        under the wheel centre, giving normal load Mg*cos(angle) on a slope.
    """
    delta0 = n_static / TIRE_K
    h_center, gxc, gyc = None, 0.0, 0.0
    if isinstance(scene, GrassDropScene):
        h_center, gxc, gyc = scene.height_grad(wx, wy, edge=edge)
    else:
        h_center, gxc, gyc = scene.height_grad(wx, wy)
    if hub_mode == "plane" and isinstance(scene, PlaneScene):
        theta = scene.angle if plane_settle else 0.0
        delta_target = delta0 * math.cos(theta)
        h_ref = h_center
    else:
        delta_target = delta0
        # frozen suspension snapshot at static road ride height (road datum 0)
        h_ref = 0.0
    probes = lattice_2d(nu, nv, length, width)
    n_samples = len(probes)
    k_i = TIRE_K / n_samples
    ct, st = math.cos(heading), math.sin(heading)
    samples = []
    total_f = [0.0, 0.0, 0.0]
    total_m = [0.0, 0.0, 0.0]
    wall_samples = []
    wall_f = [0.0, 0.0, 0.0]
    wall_m = [0.0, 0.0, 0.0]
    sum_n = 0.0
    sum_nx = 0.0
    sum_ny = 0.0
    sum_nz = 0.0
    for u, v in probes:
        px = wx + u * ct - v * st
        py = wy + u * st + v * ct
        if isinstance(scene, GrassDropScene):
            hi, gxi, gyi = scene.height_grad(px, py, edge=edge)
        else:
            hi, gxi, gyi = scene.height_grad(px, py)
        slope = math.hypot(gxi, gyi)
        is_wall = False
        if wall_aware:
            if abs(hi - h_ref) > climb_limit or slope > slope_limit:
                is_wall = True
        p_i = (px, py, hi)
        if is_wall:
            wall_samples.append({"u": u, "v": v, "x": px, "y": py, "h": hi})
            samples.append({"u": u, "v": v, "x": px, "y": py, "h": hi,
                            "N": 0.0, "fx": 0.0, "fy": 0.0, "fz": 0.0,
                            "wall": True})
            continue
        n_i = _normal_from_grad(gxi, gyi)
        delta = delta_target + (hi - h_ref)
        if force_lateral is not None:
            # optional additional horizontal contact force (not used in bed)
            pass
        n_mag = max(0.0, k_i * delta)
        fx, fy, fz = n_mag * n_i[0], n_mag * n_i[1], n_mag * n_i[2]
        r = (p_i[0] - cg[0], p_i[1] - cg[1], p_i[2] - cg[2])
        m = _cross(r, (fx, fy, fz))
        total_f[0] += fx
        total_f[1] += fy
        total_f[2] += fz
        total_m[0] += m[0]
        total_m[1] += m[1]
        total_m[2] += m[2]
        sum_n += n_mag
        sum_nx += n_mag * px
        sum_ny += n_mag * py
        sum_nz += n_mag * hi
        samples.append({"u": u, "v": v, "x": px, "y": py, "h": hi,
                        "N": n_mag, "fx": fx, "fy": fy, "fz": fz,
                        "nx": n_i[0], "ny": n_i[1], "nz": n_i[2],
                        "delta": delta, "wall": False})
    # Wall-aware horizontal reaction from wall penetration (normal -x)
    if wall_aware and wall_info is not None and wall_samples:
        x_wall = wall_info.get("x", 0.0)
        normal = wall_info.get("normal", (-1.0, 0.0, 0.0))
        k_wall = wall_info.get("k_wall", 5.0e5)
        pen = max(0.0, max(ws["x"] for ws in wall_samples) - x_wall)
        fmag = k_wall * pen
        wall_f = [fmag * normal[0], fmag * normal[1], fmag * normal[2]]
        cp = (x_wall, sum(ws["y"] for ws in wall_samples) / len(wall_samples),
              min(scene.wall_h if hasattr(scene, "wall_h") else 0.3, 0.35))
        r = (cp[0] - cg[0], cp[1] - cg[1], cp[2] - cg[2])
        wm = _cross(r, wall_f)
        wall_m = [wm[0], wm[1], wm[2]]
        total_f[0] += wall_f[0]
        total_f[1] += wall_f[1]
        total_f[2] += wall_f[2]
        total_m[0] += wall_m[0]
        total_m[1] += wall_m[1]
        total_m[2] += wall_m[2]
    centroid = (None, None, None)
    if sum_n > 1e-12:
        centroid = (sum_nx / sum_n, sum_ny / sum_n, sum_nz / sum_n)
    n_vals = [smp["N"] for smp in samples]
    return {
        "total_force": tuple(total_f),
        "total_moment_about_cg": tuple(total_m),
        "normal_sum_N": sum_n,
        "contact_count": sum(1 for nv_ in n_vals if nv_ > 1e-9),
        "sample_count": n_samples,
        "centroid": centroid,
        "samples": samples,
        "wall_sample_count": len(wall_samples),
        "wall_force": tuple(wall_f),
        "wall_moment": tuple(wall_m),
        "n_vals": n_vals,
        "delta0": delta0,
    }


def run_exp2(emit_rows=True):
    print("=== Experiment 2: multi-point load/force distribution and lever arms ===")
    L = CHORD_MEAN
    W = TIRE_WIDTH
    cg = (0.0, 0.0, CG_HEIGHT)
    result = {"assumptions": {
        "chord_m": L, "width_m": W, "cg_height_m": CG_HEIGHT,
        "bed": "5x3 equal-weight independent unilateral tire normal springs (k_t/15 each), ground-normal force vectors",
        "flat_ground": "samples in ground plane; hub at static ride height",
        "slope": "hub along local plane normal at R - delta0*cos(angle), so normal load = Mg*cos(angle)",
        "wall_aware": "samples with |dh|>0.12 m or ground slope >1.2 treated as barrier wall (horizontal normal, no vertical tire support)",
    }}
    # --- A. Flat ground full-car ledger and multi vs single point ---------
    wheels = [
        ("FL", FRONT_ARM, HALF_TRACK, STATIC_FRONT_CORNER),
        ("FR", FRONT_ARM, -HALF_TRACK, STATIC_FRONT_CORNER),
        ("RL", -REAR_ARM, HALF_TRACK, STATIC_REAR_CORNER),
        ("RR", -REAR_ARM, -HALF_TRACK, STATIC_REAR_CORNER),
    ]
    flat = FlatScene()
    per_wheel_flat = {}
    total_f_multi = [0.0, 0.0, 0.0]
    total_m_multi = [0.0, 0.0, 0.0]
    total_f_single = [0.0, 0.0, 0.0]
    total_m_single = [0.0, 0.0, 0.0]
    direct_f = [0.0, 0.0, 0.0]
    direct_m = [0.0, 0.0, 0.0]
    for wname, wx, wy, nstatic in wheels:
        mb = eval_bed(flat, wx, wy, 0.0, L, W, 5, 3, nstatic, cg=cg,
                      hub_mode="frozen")
        sb = eval_bed(flat, wx, wy, 0.0, L, W, 1, 1, nstatic, cg=cg,
                      hub_mode="frozen")
        # ledger closure: sum sample vectors in reverse order vs direct
        rev_f = [0.0, 0.0, 0.0]
        rev_m = [0.0, 0.0, 0.0]
        for smp in reversed(mb["samples"]):
            fv = (smp["fx"], smp["fy"], smp["fz"])
            r = (smp["x"] - cg[0], smp["y"] - cg[1], smp["h"] - cg[2])
            mv = _cross(r, fv)
            for i in range(3):
                rev_f[i] += fv[i]
                rev_m[i] += mv[i]
        for i in range(3):
            total_f_multi[i] += mb["total_force"][i]
            total_m_multi[i] += mb["total_moment_about_cg"][i]
            total_f_single[i] += sb["total_force"][i]
            total_m_single[i] += sb["total_moment_about_cg"][i]
            direct_f[i] += rev_f[i]
            direct_m[i] += rev_m[i]
        wheel_closure_f = math.sqrt(sum((mb["total_force"][i] - rev_f[i]) ** 2 for i in range(3)))
        wheel_closure_m = math.sqrt(sum((mb["total_moment_about_cg"][i] - rev_m[i]) ** 2 for i in range(3)))
        per_wheel_flat[wname] = {
            "multi_normal_N": mb["normal_sum_N"],
            "single_normal_N": sb["normal_sum_N"],
            "force_diff_N": math.sqrt(sum((mb["total_force"][i] - sb["total_force"][i]) ** 2 for i in range(3))),
            "moment_diff_Nm": math.sqrt(sum((mb["total_moment_about_cg"][i] - sb["total_moment_about_cg"][i]) ** 2 for i in range(3))),
            "centroid_offset_from_center_m": 0.0 if mb["centroid"][0] is None else math.hypot(mb["centroid"][0] - wx, mb["centroid"][1] - wy),
            "centroid_z_error_m": 0.0 if mb["centroid"][2] is None else abs(mb["centroid"][2]),
            "ledger_force_residual_N": wheel_closure_f,
            "ledger_moment_residual_Nm": wheel_closure_m,
        }
    closure_f = math.sqrt(sum((total_f_multi[i] - direct_f[i]) ** 2 for i in range(3)))
    closure_m = math.sqrt(sum((total_m_multi[i] - direct_m[i]) ** 2 for i in range(3)))
    flat_rec = {
        "per_wheel": per_wheel_flat,
        "total_force_multi": total_f_multi,
        "total_force_single": total_f_single,
        "total_moment_multi": total_m_multi,
        "total_moment_single": total_m_single,
        "multi_vs_single_force_diff_N": math.sqrt(sum((total_f_multi[i] - total_f_single[i]) ** 2 for i in range(3))),
        "multi_vs_single_moment_diff_Nm": math.sqrt(sum((total_m_multi[i] - total_m_single[i]) ** 2 for i in range(3))),
        "ledger_force_closure_residual_N": closure_f,
        "ledger_moment_closure_residual_Nm": closure_m,
        "expected_weight_N": MASS * GRAVITY,
    }
    result["flat_full_car"] = flat_rec
    if emit_rows:
        print("TOUR CONTACT STUDY exp2_flat_total multi_Fz=%.6f single_Fz=%.6f "
              "force_diff_N=%.3e moment_diff_Nm=%.3e closure_F_N=%.3e closure_M_Nm=%.3e"
              % (total_f_multi[2], total_f_single[2],
                 flat_rec["multi_vs_single_force_diff_N"],
                 flat_rec["multi_vs_single_moment_diff_Nm"],
                 closure_f, closure_m))
        for wname, _, _, _ in wheels:
            pw = per_wheel_flat[wname]
            print("TOUR CONTACT STUDY exp2_flat_wheel wheel=%s multi_normal_N=%.4f "
                  "single_normal_N=%.4f centroid_offset_m=%.3e moment_diff_Nm=%.3e"
                  % (wname, pw["multi_normal_N"], pw["single_normal_N"],
                     pw["centroid_offset_from_center_m"], pw["moment_diff_Nm"]))

    # --- B. Kerb edge / diagonal strip single wheel ------------------------
    uneven_cases = {
        "kerb_edge_lateral": {
            "scene": SmoothKerbHalfspace(angle_deg=90.0, x0=0.0, y0=-0.03),
            "desc": "lateral kerb ramp/plateau under half of footprint",
        },
        "kerb_edge_longitudinal": {
            "scene": SmoothKerbHalfspace(angle_deg=0.0, x0=-0.03, y0=0.0),
            "desc": "longitudinal kerb ramp/plateau under front half of footprint",
        },
        "diagonal_strip": {
            "scene": SmoothKerbStrip(angle_deg=25.0, x0=0.04, y0=0.03,
                                     half_width=0.05, ramp=0.04),
            "desc": "25 deg raised strip crossing footprint asymmetrically",
        },
    }
    uneven_rec = {}
    for cname, cinfo in uneven_cases.items():
        scene = cinfo["scene"]
        mb = eval_bed(scene, 0.0, 0.0, 0.0, L, W, 5, 3,
                      STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen")
        sb = eval_bed(scene, 0.0, 0.0, 0.0, L, W, 1, 1,
                      STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen")
        rec = {
            "desc": cinfo["desc"],
            "multi": {
                "normal_sum_N": mb["normal_sum_N"],
                "force": mb["total_force"],
                "moment": mb["total_moment_about_cg"],
                "centroid": mb["centroid"],
                "contact_count": mb["contact_count"],
                "n_min": min(mb["n_vals"]),
                "n_max": max(mb["n_vals"]),
                "n_vals": mb["n_vals"],
            },
            "single_center": {
                "normal_sum_N": sb["normal_sum_N"],
                "force": sb["total_force"],
                "moment": sb["total_moment_about_cg"],
                "centroid": sb["centroid"],
                "contact_count": sb["contact_count"],
            },
            "normal_sum_diff_N": mb["normal_sum_N"] - sb["normal_sum_N"],
            "force_diff_N": math.sqrt(sum((mb["total_force"][i] - sb["total_force"][i]) ** 2 for i in range(3))),
            "moment_diff_Nm": math.sqrt(sum((mb["total_moment_about_cg"][i] - sb["total_moment_about_cg"][i]) ** 2 for i in range(3))),
        }
        uneven_rec[cname] = rec
        if emit_rows:
            print("TOUR CONTACT STUDY exp2_uneven case=%s multi_N=%.2f single_N=%.2f "
                  "multi_Mx=%.2f multi_My=%.2f multi_Mz=%.2f centroid=(%.4f,%.4f,%.4f) "
                  "n_contact=%d force_diff_N=%.2f moment_diff_Nm=%.2f"
                  % (cname, mb["normal_sum_N"], sb["normal_sum_N"],
                     mb["total_moment_about_cg"][0], mb["total_moment_about_cg"][1],
                     mb["total_moment_about_cg"][2],
                     rec["multi"]["centroid"][0], rec["multi"]["centroid"][1],
                     rec["multi"]["centroid"][2], mb["contact_count"],
                     rec["force_diff_N"], rec["moment_diff_Nm"]))
    result["uneven_single_wheel"] = uneven_rec

    # --- C. Slope and bank full-car equilibrium ----------------------------
    slope_rec = {}
    for angle_deg in (5.0, 10.0):
        angle = math.radians(angle_deg)
        for axis in ("long", "bank"):
            scene = PlaneScene(angle, axis)
            tf = [0.0, 0.0, 0.0]
            tm = [0.0, 0.0, 0.0]
            tf_s = [0.0, 0.0, 0.0]
            tm_s = [0.0, 0.0, 0.0]
            nsum = 0.0
            nsum_s = 0.0
            per_wheel = {}
            for wname, wx, wy, nstatic in wheels:
                mb = eval_bed(scene, wx, wy, 0.0, L, W, 5, 3, nstatic,
                              cg=cg, hub_mode="plane", plane_settle=True)
                sb = eval_bed(scene, wx, wy, 0.0, L, W, 1, 1, nstatic,
                              cg=cg, hub_mode="plane", plane_settle=True)
                for i in range(3):
                    tf[i] += mb["total_force"][i]
                    tm[i] += mb["total_moment_about_cg"][i]
                    tf_s[i] += sb["total_force"][i]
                    tm_s[i] += sb["total_moment_about_cg"][i]
                nsum += mb["normal_sum_N"]
                nsum_s += sb["normal_sum_N"]
                per_wheel[wname] = mb["normal_sum_N"]
            # vertical-only naive single ray on the same slope (no normal tilt)
            naive = eval_bed(scene, 0.0, 0.0, 0.0, L, W, 1, 1,
                             STATIC_AVG_CORNER * 4.0, cg=cg, hub_mode="frozen")
            net_f = (tf[0], tf[1], tf[2] - MASS * GRAVITY)
            accel = (net_f[0] / MASS, net_f[1] / MASS, net_f[2] / MASS)
            expected_normal = MASS * GRAVITY * math.cos(angle)
            expected_lateral_force = MASS * GRAVITY * math.sin(angle)
            expected_drive_accel_mag = GRAVITY * math.sin(angle)
            rec = {
                "angle_deg": angle_deg,
                "axis": axis,
                "normal_sum_multi_N": nsum,
                "normal_sum_single_N": nsum_s,
                "expected_normal_load_N": expected_normal,
                "normal_load_err_pct": (nsum - expected_normal) / expected_normal * 100.0,
                "total_force_multi": tf,
                "total_moment_multi": tm,
                "multi_vs_single_force_diff_N": math.sqrt(sum((tf[i] - tf_s[i]) ** 2 for i in range(3))),
                "multi_vs_single_moment_diff_Nm": math.sqrt(sum((tm[i] - tm_s[i]) ** 2 for i in range(3))),
                "net_force_including_gravity": net_f,
                "accel_multi": accel,
                "accel_magnitude": math.sqrt(sum(a * a for a in accel)),
                "expected_downhill_accel_mag": expected_drive_accel_mag,
                "lateral_force_vector_xy": (tf[0], tf[1]),
                "expected_lateral_force_mag": expected_lateral_force,
                "naive_single_vertical_force": naive["total_force"],
                "naive_single_normal_sum_N": naive["normal_sum_N"],
                "naive_single_lateral_force_mag": math.hypot(naive["total_force"][0], naive["total_force"][1]),
                "vertical_only_contact_lateral_force_mag": 0.0,
                "multi_single_moment_diff_Nm": math.sqrt(sum((tm[i] - tm_s[i]) ** 2 for i in range(3))),
                "per_wheel_normal_N": per_wheel,
            }
            slope_rec["%.0fdeg_%s" % (angle_deg, axis)] = rec
            if emit_rows:
                print("TOUR CONTACT STUDY exp2_slope case=%.0fdeg_%s normal_sum_N=%.3f "
                      "expected_normal_N=%.3f normal_err_pct=%.4f lateral_accel=%.4f "
                      "expected_downhill_accel=%.4f accel_mag=%.4f multi_single_diff=%.3e "
                      "moment_diff_Nm=%.3e"
                      % (angle_deg, axis, nsum, expected_normal,
                         rec["normal_load_err_pct"],
                         math.hypot(accel[0], accel[1]),
                         expected_drive_accel_mag, rec["accel_magnitude"],
                         rec["multi_vs_single_force_diff_N"],
                         rec["multi_single_moment_diff_Nm"]))
    result["slope_bank"] = slope_rec

    # --- D. Grass 5 cm lower: footprint contact loss across edge ----------
    drop = 0.05
    grass = GrassDropScene(drop=drop, axis="y")
    edge_positions = [-0.20 + 0.02 * i for i in range(21)]
    grass_curve = {"edge_positions_m": edge_positions, "multi_5x5": [],
                   "multi_3x3": [], "single_center": []}
    for ep in edge_positions:
        mb = eval_bed(grass, 0.0, 0.0, 0.0, L, W, 5, 5,
                      STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen", edge=ep)
        m3 = eval_bed(grass, 0.0, 0.0, 0.0, L, W, 3, 3,
                      STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen", edge=ep)
        sb = eval_bed(grass, 0.0, 0.0, 0.0, L, W, 1, 1,
                      STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen", edge=ep)
        grass_curve["multi_5x5"].append(mb["normal_sum_N"] / STATIC_FRONT_CORNER)
        grass_curve["multi_3x3"].append(m3["normal_sum_N"] / STATIC_FRONT_CORNER)
        grass_curve["single_center"].append(sb["normal_sum_N"] / STATIC_FRONT_CORNER)

    # linearly interpolated edge positions where load crosses 0.9 / 0.1
    def crossing_x(xs, curve, level):
        for i in range(1, len(xs)):
            if (curve[i - 1] - level) * (curve[i] - level) <= 0 and curve[i - 1] != curve[i]:
                frac = (level - curve[i - 1]) / (curve[i] - curve[i - 1])
                return xs[i - 1] + frac * (xs[i] - xs[i - 1])
        return None

    def transition_width(curve, xs):
        x90 = crossing_x(xs, curve, 0.9)
        x10 = crossing_x(xs, curve, 0.1)
        if x90 is None or x10 is None:
            return None
        return abs(x10 - x90)

    grass_rec = {
        "drop_m": drop,
        "curve": grass_curve,
        "transition_90_to_10_m": {
            "multi_5x5": transition_width(grass_curve["multi_5x5"], edge_positions),
            "multi_3x3": transition_width(grass_curve["multi_3x3"], edge_positions),
            "single_center": transition_width(grass_curve["single_center"], edge_positions),
        },
        "load_at_zero_overlap_multi": grass_curve["multi_5x5"][10],
        "load_at_zero_overlap_single": grass_curve["single_center"][10],
    }
    result["grass_drop_edge"] = grass_rec
    if emit_rows:
        print("TOUR CONTACT STUDY exp2_grass drop_m=%.3f transition_5x5_m=%s "
              "transition_single_m=%s zero_overlap_multi=%.4f zero_overlap_single=%.4f"
              % (drop, grass_rec["transition_90_to_10_m"]["multi_5x5"],
                 grass_rec["transition_90_to_10_m"]["single_center"],
                 grass_rec["load_at_zero_overlap_multi"],
                 grass_rec["load_at_zero_overlap_single"]))

    # --- E. Vertical wall/step static: naive vs wall-aware -----------------
    wall_rec = {}
    for wall_h in (0.3, 0.5, 1.0):
        scene = VerticalWallScene(wall_h=wall_h, x_wall=0.06)
        naive = eval_bed(scene, 0.0, 0.0, 0.0, L, W, 5, 3,
                         STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen",
                         wall_aware=False)
        aware = eval_bed(scene, 0.0, 0.0, 0.0, L, W, 5, 3,
                         STATIC_FRONT_CORNER, cg=cg, hub_mode="frozen",
                         wall_aware=True,
                         wall_info={"x": 0.06, "normal": (-1.0, 0.0, 0.0)})
        rec = {
            "wall_height_m": wall_h,
            "naive_vertical_force_N": naive["total_force"][2],
            "naive_normal_sum_N": naive["normal_sum_N"],
            "naive_ratio_to_static": naive["total_force"][2] / STATIC_FRONT_CORNER,
            "naive_wall_sample_count": naive["wall_sample_count"],
            "wall_aware_vertical_force_N": aware["total_force"][2],
            "wall_aware_normal_sum_N": aware["normal_sum_N"],
            "wall_aware_ratio_to_static": aware["total_force"][2] / STATIC_FRONT_CORNER,
            "wall_aware_horizontal_force_N": aware["wall_force"][0],
            "wall_aware_wall_sample_count": aware["wall_sample_count"],
            "wall_aware_moment_Nm": aware["total_moment_about_cg"],
        }
        wall_rec["%.1fm" % wall_h] = rec
        if emit_rows:
            print("TOUR CONTACT STUDY exp2_wall height_m=%.1f naive_Fz=%.2f "
                  "naive_ratio=%.3f aware_Fz=%.2f aware_ratio=%.3f aware_Fwall_x=%.2f "
                  "wall_samples=%d"
                  % (wall_h, naive["total_force"][2],
                     rec["naive_ratio_to_static"], aware["total_force"][2],
                     rec["wall_aware_ratio_to_static"], aware["wall_force"][0],
                     aware["wall_sample_count"]))
    result["wall_step_static"] = wall_rec
    return result


# ---------------------------------------------------------------------------
# Experiment 3 — rate/frame robustness, determinism, sensitivity, low speed
# ---------------------------------------------------------------------------
def detects_straight_phase(method, feature, speed, phase, length, width):
    """Geometric detection at a given sampling-lattice phase (straight full strip)."""
    d = speed / method["rate"]
    intervals = feature.profile.support_intervals(THR_DETECT)
    if not intervals:
        return False
    kind = method["kind"]
    if kind == "point":
        us = offsets_1d(method.get("nu", 1), length)
        for u in us:
            for a, b in intervals:
                k = math.ceil((a - phase - u) / d)
                pos = phase + k * d + u
                if pos <= b + 1e-15:
                    return True
        return False
    if kind in ("swept_max", "swept_min", "swept_weighted"):
        for a, b in intervals:
            lo = a - 0.5 * length
            hi = b + 0.5 * length
            k = math.ceil((lo - phase) / d)
            pos = phase + k * d
            if pos <= hi + 1e-15:
                return True
        return False
    raise ValueError(kind)


def replay_ticks(n_ticks, speed, h, x_start, method_name, profile, length,
                 frame_ticks):
    """Fixed inner-tick tick-indexed replay; outer frames only group ticks."""
    method = METHODS[method_name]
    ground_eval = make_ground_eval(method, profile, length)
    dx = speed * h
    state = [0.0, 0.0, 0.0, 0.0]
    digest = 0xCBF29CE484222325
    peak_load = STATIC_LOAD_Q
    tick = 0
    frames = 0
    for flen in frame_ticks:
        for _ in range(flen):
            if tick >= n_ticks:
                break
            x = x_start + tick * dx
            g, gdx = ground_eval(x)
            _, ncur = qc_derivs(state, g, gdx, speed, STATIC_LOAD_Q)
            if ncur > peak_load:
                peak_load = ncur
            digest = fnv1a64_doubles([state[0], state[1], state[2], state[3],
                                      ncur, x, g], digest)
            state = qc_rk4_step_const(state, g, gdx, speed, h, STATIC_LOAD_Q)[0]
            tick += 1
        frames += 1
        if tick >= n_ticks:
            break
    h_tick = fnv1a64_doubles(state, digest)
    return {
        "digest": "0x%016x" % h_tick,
        "tick_digest": "0x%016x" % digest,
        "ticks": tick,
        "frames": frames,
        "peak_load_N": peak_load,
        "final_state": state,
    }


def make_tick_frame_cadence(total_ticks, pattern):
    out = []
    i = 0
    remain = total_ticks
    while remain > 0:
        n = pattern[i % len(pattern)]
        i += 1
        n = min(n, remain)
        if n <= 0:
            n = 1
        out.append(n)
        remain -= n
    return out


def lcg(seed):
    state = seed & 0xFFFFFFFFFFFFFFFF
    while True:
        state = (state * 6364136223846793005 + 1442695040888963407) & 0xFFFFFFFFFFFFFFFF
        yield (state >> 33) / float(1 << 31)


def cadence_from_real_dts(dts, h, total_ticks):
    acc = 0.0
    out = []
    for dt in dts:
        acc += dt
        n = int(math.floor((acc + 1e-12) / h))
        if n > 0:
            out.append(n)
            acc -= n * h
        if sum(out) >= total_ticks:
            break
        if len(out) > 100000:
            break
    tot = sum(out)
    if tot < total_ticks:
        out.append(total_ticks - tot)
    elif tot > total_ticks:
        excess = tot - total_ticks
        while excess > 0 and out:
            if out[-1] <= excess:
                excess -= out[-1]
                out.pop()
            else:
                out[-1] -= excess
                excess = 0
    return out


def run_exp3(emit_rows=True):
    print("=== Experiment 3: rate/frame robustness, determinism, sensitivity, low speed ===")
    L = CHORD_MEAN
    W = TIRE_WIDTH
    speed300 = kph(300.0)
    result = {}
    # --- 3A. Tick-indexed replay across outer cadences --------------------
    h = INNER_STEP
    n_ticks = 480
    prof = RaisedCosProfile(1.03, KERB_HEIGHT, x0=-0.515)
    x_start = -120 * speed300 * h
    cadences = {
        "30Hz": make_tick_frame_cadence(n_ticks, [32]),
        "60Hz": make_tick_frame_cadence(n_ticks, [16]),
        "120Hz": make_tick_frame_cadence(n_ticks, [8]),
        "240Hz": make_tick_frame_cadence(n_ticks, [4]),
        "irregular_ticks": make_tick_frame_cadence(n_ticks, [1, 7, 23, 4, 31, 2, 11, 50, 3, 19]),
    }
    rng = lcg(1234567)
    jitter_dts = [0.004 + 0.036 * next(rng) for _ in range(500)]
    cadences["uncapped_jitter"] = cadence_from_real_dts(jitter_dts, h, n_ticks)
    for rate in (57.0, 75.0, 144.0):
        dts = [1.0 / rate] * 1000
        cadences["real_%dHz" % int(rate)] = cadence_from_real_dts(dts, h, n_ticks)

    replay = {}
    base = replay_ticks(n_ticks, speed300, h, x_start, "swept_max_960",
                        prof, L, cadences["30Hz"])
    for cname, frame_ticks in cadences.items():
        if sum(frame_ticks) != n_ticks:
            raise RuntimeError("cadence %s has %d ticks" % (cname, sum(frame_ticks)))
        rec = replay_ticks(n_ticks, speed300, h, x_start, "swept_max_960",
                           prof, L, frame_ticks)
        rec["frame_count"] = len(frame_ticks)
        rec["max_ticks_per_frame"] = max(frame_ticks)
        rec["digest_matches_30Hz"] = (rec["digest"] == base["digest"])
        rec["tick_digest_matches_30Hz"] = (rec["tick_digest"] == base["tick_digest"])
        rec["final_state_max_abs_diff_vs_30Hz"] = max(
            abs(rec["final_state"][i] - base["final_state"][i]) for i in range(4))
        replay[cname] = rec
        if emit_rows:
            print("TOUR CONTACT STUDY exp3_cadence cadence=%s ticks=%d frames=%d "
                  "digest=%s digest_match=%s tick_digest_match=%s final_diff=%.3e"
                  % (cname, rec["ticks"], rec["frames"], rec["digest"],
                     rec["digest_matches_30Hz"], rec["tick_digest_matches_30Hz"],
                     rec["final_state_max_abs_diff_vs_30Hz"]))
    again = replay_ticks(n_ticks, speed300, h, x_start, "swept_max_960",
                         prof, L, cadences["30Hz"])
    short_ticks = n_ticks - 1
    short = replay_ticks(short_ticks, speed300, h, x_start, "swept_max_960",
                         prof, L, make_tick_frame_cadence(short_ticks, [32]))
    h1920 = 1.0 / 1920.0
    rep1920 = replay_ticks(960, speed300, h1920,
                           -240 * speed300 * h1920, "swept_max_1920",
                           prof, L, make_tick_frame_cadence(960, [64]))
    result["cadence_determinism"] = {
        "total_ticks": n_ticks,
        "inner_hz": 960.0,
        "base_digest": base["digest"],
        "cadences": replay,
        "repeat_identical": again["digest"] == base["digest"],
        "repeat_digest": again["digest"],
        "different_tick_count_digest": short["digest"],
        "different_tick_count_differs": short["digest"] != base["digest"],
        "inner_1920_digest": rep1920["digest"],
        "inner_1920_peak_load_N": rep1920["peak_load_N"],
        "inner_960_peak_load_N": base["peak_load_N"],
    }
    if emit_rows:
        print("TOUR CONTACT STUDY exp3_det repeat_identical=%s short_differs=%s "
              "digest=%s short_digest=%s inner_1920_digest=%s"
              % (again["digest"] == base["digest"],
                 short["digest"] != base["digest"], base["digest"],
                 short["digest"], rep1920["digest"]))

    # --- 3B. Small phase / alignment sensitivity --------------------------
    prof030 = RaisedCosProfile(0.30, KERB_HEIGHT, x0=-0.15)
    sensitivity = {"shape": {}, "kerb5_detection_flip": {}}
    delta_list = (0.0001, 0.001, 0.005, 0.01)
    sens_methods = ["ray_960", "probe3_960", "swept_max_960",
                    "swept_weighted_960"]
    base_phases = [i / 16.0 * (speed300 / 960.0) for i in range(16)]
    for mname in sens_methods:
        m = METHODS[mname]
        base_rows = [simulate_load_crossing(prof030, speed300, m, ph, L)
                     for ph in base_phases]
        rec = {}
        for dx in delta_list:
            rel_changes = []
            flips = 0
            for ph, bm in zip(base_phases, base_rows):
                mm = simulate_load_crossing(prof030, speed300, m, ph - dx, L)
                denom = max(1.0, abs(bm["peak_excess_load"]))
                rel_changes.append(abs(mm["peak_excess_load"] - bm["peak_excess_load"]) / denom)
                if mm["load_detected"] != bm["load_detected"]:
                    flips += 1
            rec["%.4fm" % dx] = {
                "mean_rel_peak_change": sum(rel_changes) / len(rel_changes),
                "max_rel_peak_change": max(rel_changes),
                "detection_flip_fraction": flips / len(base_phases),
            }
        sensitivity["shape"][mname] = rec

    feat5 = make_feature("kerb5", "rect")
    n_test = 2048
    d960 = speed300 / 960.0
    base_phase_grid = [(i + 0.5) / n_test * d960 for i in range(n_test)]
    for mname in ("ray_960", "ray_1920", "probe2_960", "probe3_960",
                  "swept_max_960"):
        m = METHODS[mname]
        d = speed300 / m["rate"]
        hits = [detects_straight_phase(m, feat5, speed300, ph, L, W)
                for ph in base_phase_grid]
        rec = {}
        for dx in delta_list:
            flips = 0
            for ph, h0 in zip(base_phase_grid, hits):
                h1 = detects_straight_phase(m, feat5, speed300, ph - dx, L, W)
                if h0 != h1:
                    flips += 1
            rec["%.4fm" % dx] = {
                "hit_fraction": sum(1 for x in hits if x) / n_test,
                "flip_fraction": flips / n_test,
            }
        sensitivity["kerb5_detection_flip"][mname] = rec
        if emit_rows:
            r1 = rec["0.0010m"]
            print("TOUR CONTACT STUDY exp3_sens method=%s shift=1mm "
                  "hit_fraction=%.5f detection_flip=%.5f peak_shape_mean_rel=%s "
                  "peak_shape_max_rel=%s"
                  % (mname, r1["hit_fraction"], r1["flip_fraction"],
                     ("%.5f" % sensitivity["shape"][mname]["0.0010m"]["mean_rel_peak_change"])
                     if mname in sensitivity["shape"] else "n/a",
                     ("%.5f" % sensitivity["shape"][mname]["0.0010m"]["max_rel_peak_change"])
                     if mname in sensitivity["shape"] else "n/a"))
    result["phase_alignment_sensitivity"] = sensitivity

    # --- 3C. Inner rate 960 vs 1920 ---------------------------------------
    rate_cmp = {"miss": {}, "load": {}}
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        rate_cmp["miss"][skey] = {}
        for mname in ("ray_960", "ray_1920", "probe3_960", "probe3_1920",
                      "swept_max_960", "swept_max_1920",
                      "swept_weighted_960", "swept_weighted_1920"):
            m = METHODS[mname]
            rate_cmp["miss"][skey][mname] = {
                "substep_m": speed / m["rate"],
                "miss_kerb5": miss_rate_exact(m, feat5, "straight_full", speed, L, W),
                "max_missed_width_m": max_missed_width_straight(m, speed, L),
            }
        for fkind in ("kerb103", "kerb030"):
            rate_cmp["load"].setdefault(fkind, {})[skey] = {}
            for mname in ("ray_960", "ray_1920", "probe3_960", "probe3_1920",
                          "swept_max_960", "swept_max_1920",
                          "swept_weighted_960", "swept_weighted_1920"):
                rec = evaluate_load_method(fkind, speed, mname, L, n_phases=8)
                rate_cmp["load"][fkind][skey][mname] = {
                    "peak_excess_err_pct_mean": rec["peak_excess_err_pct"]["mean"],
                    "travel_err_pct_mean": rec["travel_err_pct"]["mean"],
                    "impulse_err_pct_mean": rec["impulse_err_pct"]["mean"],
                    "entry_timing_err_ms_mean": rec["entry_timing_err_ms"]["mean"],
                    "load_miss_fraction": rec["load_miss_fraction"],
                }
    result["inner_rate_960_vs_1920"] = rate_cmp
    if emit_rows:
        for skey in ("300.0", "350.0", "361.8"):
            for mname in ("ray_960", "ray_1920", "swept_max_960", "swept_max_1920"):
                r = rate_cmp["miss"][skey][mname]
                print("TOUR CONTACT STUDY exp3_rate speed_kph=%s method=%s substep_m=%.6f "
                      "miss_kerb5=%.6f max_missed_width_m=%.6f"
                      % (skey, mname, r["substep_m"], r["miss_kerb5"],
                         r["max_missed_width_m"]))
            for mname in ("ray_960", "ray_1920", "swept_max_960", "swept_max_1920"):
                r = rate_cmp["load"]["kerb030"][skey][mname]
                print("TOUR CONTACT STUDY exp3_rate_load speed_kph=%s feature=kerb030 "
                      "method=%s peak_excess_err_pct=%.3f travel_err_pct=%.3f "
                      "impulse_err_pct=%.3f entry_ms=%.3f"
                      % (skey, mname, r["peak_excess_err_pct_mean"],
                         r["travel_err_pct_mean"], r["impulse_err_pct_mean"],
                         r["entry_timing_err_ms_mean"] or 0.0))

    # --- 3D. Low-speed and stationary detection ---------------------------
    low_speeds = (0.0, 0.5, 5.0, 15.0)
    low_rec = {"moving_miss": {}, "stationary_longitudinal": {},
               "stationary_2d_patch": {}}
    for spd in low_speeds:
        key = "%.1f" % spd
        if spd > 0.0:
            low_rec["moving_miss"][key] = {}
            for mname in ("ray_960", "probe2_960", "probe3_960", "probe7_960",
                          "swept_max_960"):
                m = METHODS[mname]
                miss = miss_rate_exact(m, feat5, "straight_full", spd, L, W)
                low_rec["moving_miss"][key][mname] = {
                    "substep_m": spd / m["rate"],
                    "miss_kerb5": miss,
                }
                if emit_rows:
                    print("TOUR CONTACT STUDY exp3_low_speed speed_mps=%.1f "
                          "method=%s substep_m=%.6f miss_kerb5=%.6f"
                          % (spd, mname, spd / m["rate"], miss))
    w5 = 0.05
    nplace = 512
    s_lo = -0.5 * L - w5
    s_hi = 0.5 * L
    placements = [s_lo + (i + 0.5) / nplace * (s_hi - s_lo) for i in range(nplace)]
    methods_low = ["ray_960", "probe2_960", "probe3_960", "probe4_960",
                   "probe7_960", "fp3x3_960", "fp3x5_960", "fp5x3_960",
                   "fp5x5_960", "fp7x7_960", "swept_max_960", "swept_min_960"]
    for mname in methods_low:
        m = METHODS[mname]
        probes = lattice_2d(m.get("nu", 1), m.get("nv", 1), L, W) if m["kind"] == "point" else None
        det = 0
        for s in placements:
            if m["kind"] == "point":
                hit = any(s <= u <= s + w5 for (u, _v) in probes)
            else:
                hit = (s <= 0.5 * L) and (s + w5 >= -0.5 * L)
            if hit:
                det += 1
        low_rec["stationary_longitudinal"][mname] = {
            "placement_detect_fraction": det / float(nplace),
            "load_support_fraction": (
                0.0 if m["kind"] == "swept_min" else det / float(nplace)),
        }
        if emit_rows and mname in ("ray_960", "probe3_960", "probe7_960",
                                   "fp3x3_960", "fp5x5_960", "fp7x7_960",
                                   "swept_max_960", "swept_min_960"):
            print("TOUR CONTACT STUDY exp3_stationary_long method=%s detect_fraction=%.4f "
                  "load_support_fraction=%.4f"
                  % (mname, det / float(nplace),
                     low_rec["stationary_longitudinal"][mname]["load_support_fraction"]))
    nxg = 41
    nyg = 41
    sx_list = [(-0.5 * L - w5) + (i + 0.5) / nxg * (L + w5) for i in range(nxg)]
    sy_list = [(-0.5 * W - w5) + (j + 0.5) / nyg * (W + w5) for j in range(nyg)]
    for mname in methods_low:
        m = METHODS[mname]
        probes = lattice_2d(m.get("nu", 1), m.get("nv", 1), L, W) if m["kind"] == "point" else None
        det = 0
        total = len(sx_list) * len(sy_list)
        for sx in sx_list:
            for sy in sy_list:
                if m["kind"] == "point":
                    hit = any(sx <= u <= sx + w5 and sy <= v <= sy + w5
                              for (u, v) in probes)
                else:
                    hit = (sx <= 0.5 * L and sx + w5 >= -0.5 * L
                           and sy <= 0.5 * W and sy + w5 >= -0.5 * W)
                if hit:
                    det += 1
        low_rec["stationary_2d_patch"][mname] = {
            "placement_detect_fraction": det / float(total),
            "grid_points": total,
        }
        if emit_rows and mname in ("ray_960", "probe3_960", "probe7_960",
                                   "fp3x3_960", "fp5x5_960", "fp7x7_960",
                                   "swept_max_960"):
            print("TOUR CONTACT STUDY exp3_stationary_2d method=%s detect_fraction=%.5f"
                  % (mname, det / float(total)))
    low_rec["stationary_note"] = (
        "Placement domain = all kerb/patch positions that overlap the footprint "
        "(swept rectangle covers 100%; point lattices leave gaps at edges/between probes).")
    result["low_speed_stationary"] = low_rec
    return result


# ---------------------------------------------------------------------------
# Experiment 4 — swept/continuous design variants and query-cost comparison
# ---------------------------------------------------------------------------
def _oriented_rect_corners(cx, cy, theta, L, W):
    ct, st = math.cos(theta), math.sin(theta)
    pts = []
    for u, v in ((-0.5 * L, -0.5 * W), (0.5 * L, -0.5 * W),
                 (0.5 * L, 0.5 * W), (-0.5 * L, 0.5 * W)):
        pts.append((cx + u * ct - v * st, cy + u * st + v * ct))
    return pts


def _sat_rect_rect_overlap(rect_a, rect_b):
    """Two convex quads, CCW; SAT overlap with positive area."""
    def axes(poly):
        out = []
        n = len(poly)
        for i in range(n):
            x1, y1 = poly[i]
            x2, y2 = poly[(i + 1) % n]
            ex, ey = x2 - x1, y2 - y1
            # normal
            nx, ny = -ey, ex
            ln = math.hypot(nx, ny)
            if ln > 1e-15:
                out.append((nx / ln, ny / ln))
        return out

    for nx, ny in axes(rect_a) + axes(rect_b):
        amin = amax = rect_a[0][0] * nx + rect_a[0][1] * ny
        for x, y in rect_a[1:]:
            val = x * nx + y * ny
            amin = min(amin, val)
            amax = max(amax, val)
        bmin = bmax = rect_b[0][0] * nx + rect_b[0][1] * ny
        for x, y in rect_b[1:]:
            val = x * nx + y * ny
            bmin = min(bmin, val)
            bmax = max(bmax, val)
        if amax <= bmin + 1e-12 or bmax <= amin + 1e-12:
            return False
    return True


def count_overlapped_cells(theta_deg, L, W, cell, offset=(0.0, 0.0)):
    theta = math.radians(theta_deg)
    corners = _oriented_rect_corners(offset[0], offset[1], theta, L, W)
    xs = [p[0] for p in corners]
    ys = [p[1] for p in corners]
    i0 = int(math.floor(min(xs) / cell)) - 1
    i1 = int(math.ceil(max(xs) / cell)) + 1
    j0 = int(math.floor(min(ys) / cell)) - 1
    j1 = int(math.ceil(max(ys) / cell)) + 1
    cells = []
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            cx0, cx1 = i * cell, (i + 1) * cell
            cy0, cy1 = j * cell, (j + 1) * cell
            cell_rect = [(cx0, cy0), (cx1, cy0), (cx1, cy1), (cx0, cy1)]
            if _sat_rect_rect_overlap(corners, cell_rect):
                cells.append((i, j))
    return cells


def run_exp4(emit_rows=True):
    print("=== Experiment 4: swept/continuous design variants and query cost ===")
    L = CHORD_MEAN
    W = TIRE_WIDTH
    result = {"assumptions": {
        "chord_mean_m": L, "chord_front_m": CHORD_FRONT,
        "chord_rear_m": CHORD_REAR, "width_m": W,
        "coverage_model": "straight longitudinal sampling; footprint chord L; "
                          "swept interval gap = max(0, v/f - L); point probe gap = reservoir max gap mod travel",
        "heightfield_cells": "2 triangles per cell; cell counts sampled at two grid offsets",
    }}
    # --- 4A. Coverage overlap/gap table -----------------------------------
    rates = [240.0, 480.0, 960.0, 1920.0]
    speeds_kph = [0.0, 30.0, 60.0, 120.0, 200.0, 250.0, 300.0, 350.0, 361.8]
    coverage = {}
    for chord_name, chord in (("front", CHORD_FRONT), ("mean", L), ("rear", CHORD_REAR)):
        coverage[chord_name] = {}
        for hz in rates:
            key_hz = "%d" % int(hz)
            coverage[chord_name][key_hz] = {}
            for kph_v in speeds_kph:
                speed = kph(kph_v)
                d = speed / hz
                rec = {
                    "speed_kph": kph_v,
                    "travel_m": d,
                    "overlap_m": max(0.0, chord - d),
                    "gap_m": max(0.0, d - chord),
                    "continuous": d <= chord,
                    "max_missed_width_swept_m": max(0.0, d - chord),
                    "always_caught_width_swept_m": max(0.0, d - chord),
                    "max_missed_width_ray_m": d,
                }
                coverage[chord_name][key_hz]["%.1f" % kph_v] = rec
    result["coverage"] = coverage
    if emit_rows:
        for kph_v in (300.0, 350.0, 361.8):
            for hz in (240, 480, 960, 1920):
                rec = coverage["mean"]["%d" % hz]["%.1f" % kph_v]
                print("TOUR CONTACT STUDY exp4_coverage speed_kph=%.1f rate_hz=%d "
                      "travel_m=%.6f overlap_m=%.6f gap_m=%.6f continuous=%s "
                      "guaranteed_width_swept_m=%.6f ray_max_missed_m=%.6f"
                      % (kph_v, hz, rec["travel_m"], rec["overlap_m"],
                         rec["gap_m"], rec["continuous"],
                         rec["always_caught_width_swept_m"],
                         rec["max_missed_width_ray_m"]))

    # --- 4B. Design variants at 960 Hz: coverage, load, CPU proxy ---------
    feat5 = make_feature("kerb5", "rect")
    feat10 = make_feature("kerb10", "rect")
    feat103 = make_feature("kerb103")
    design_names = ["ray_960", "probe2_960", "probe3_960", "probe4_960",
                    "probe7_960", "fp3x3_960", "fp3x5_960", "fp5x3_960",
                    "fp5x5_960", "fp7x7_960", "swept_max_960", "swept_min_960",
                    "swept_weighted_960"]
    designs = {}
    cpu_proxy = {}
    # representative timing microbenchmark (ns per query, 20000 calls)
    prof_bench = RaisedCosProfile(1.03, KERB_HEIGHT, x0=-0.515)
    n_bench = 20000
    for mname in design_names:
        m = METHODS[mname]
        if m["kind"] == "point":
            n_eval = m.get("nu", 1) * m.get("nv", 1)
            queries = 1
        else:
            n_eval = 1  # analytic interval/rectangle query; heightfield cells counted separately
            queries = 1
        evals_per_s = n_eval * 960.0
        ground_eval = make_ground_eval(m, prof_bench, L)
        t0 = time.perf_counter()
        acc_bench = 0.0
        for i in range(n_bench):
            g, gdx = ground_eval(-0.6 + (i % 1000) * 0.0014)
            acc_bench += g
        dt_bench = (time.perf_counter() - t0) / n_bench * 1e9
        cpu_proxy[mname] = {
            "point_height_evals_per_query": n_eval,
            "queries_per_substep": queries,
            "height_evals_per_substep": n_eval,
            "height_evals_per_s_per_wheel": evals_per_s,
            "relative_to_ray_960": n_eval / 1.0,
            "measured_ns_per_query_python": dt_bench,
        }
        if emit_rows:
            print("TOUR CONTACT STUDY exp4_cpu method=%s point_evals=%d "
                  "evals_per_substep=%d evals_per_s_wheel=%.1f relative_to_ray=%.2f "
                  "measured_ns_per_query=%.1f"
                  % (mname, n_eval, n_eval, evals_per_s, n_eval,
                     dt_bench))
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        designs[skey] = {}
        for mname in design_names:
            m = METHODS[mname]
            rec = {
                "miss_kerb5_straight": miss_rate_exact(m, feat5, "straight_full", speed, L, W),
                "miss_kerb5_edge_clip": miss_rate_exact(m, feat5, "straight_edge_clip", speed, L, W),
                "miss_kerb5_diag15": miss_rate_exact(m, feat5, "diag15_full", speed, L, W),
                "miss_kerb5_diag15_edge": miss_rate_exact(m, feat5, "diag15_edge_clip", speed, L, W),
                "miss_kerb10_straight": miss_rate_exact(m, feat10, "straight_full", speed, L, W),
                "miss_kerb103_straight": miss_rate_exact(m, feat103, "straight_full", speed, L, W),
                "max_missed_width_straight_m": max_missed_width_straight(m, speed, L),
                "continuous_coverage": (speed / m["rate"]) <= L,
                "coverage_gap_m": max(0.0, speed / m["rate"] - L),
            }
            if method_is_swept_min(m):
                rec["min_load_max_missed_width_m"] = max_missed_width_min_load(speed, L)
            designs[skey][mname] = rec
            if emit_rows and mname in ("ray_960", "probe2_960", "probe3_960",
                                       "probe7_960", "fp3x3_960", "fp5x5_960",
                                       "fp7x7_960", "swept_max_960",
                                       "swept_min_960"):
                print("TOUR CONTACT STUDY exp4_design speed_kph=%.1f method=%s "
                      "miss5_straight=%.6f miss5_edge=%.6f miss5_diag15=%.6f "
                      "miss5_diag15_edge=%.6f miss10=%.6f max_missed_width_m=%.6f "
                      "gap_m=%.6f"
                      % (speed_kph, mname, rec["miss_kerb5_straight"],
                         rec["miss_kerb5_edge_clip"], rec["miss_kerb5_diag15"],
                         rec["miss_kerb5_diag15_edge"], rec["miss_kerb10_straight"],
                         rec["max_missed_width_straight_m"], rec["coverage_gap_m"]))
    result["design_variants"] = designs
    result["cpu_proxy"] = cpu_proxy

    # Load/timing comparison at 300 km/h for the design candidates
    speed300 = kph(300.0)
    design_load = {}
    for fkind in ("kerb103", "kerb030"):
        design_load[fkind] = {}
        for mname in ("ray_960", "ray_1920", "probe3_960", "probe7_960",
                      "fp3x3_960", "fp5x5_960", "swept_max_960", "swept_min_960",
                      "swept_weighted_960"):
            rec = evaluate_load_method(fkind, speed300, mname, L, n_phases=8)
            design_load[fkind][mname] = {
                "load_miss_fraction": rec["load_miss_fraction"],
                "peak_excess_err_pct_mean": rec["peak_excess_err_pct"]["mean"],
                "peak_excess_err_pct_max_abs": rec["peak_excess_err_pct"]["max_abs"],
                "travel_err_pct_mean": rec["travel_err_pct"]["mean"],
                "impulse_err_pct_mean": rec["impulse_err_pct"]["mean"],
                "entry_timing_err_ms_mean": rec["entry_timing_err_ms"]["mean"],
                "exit_timing_err_ms_mean": rec["exit_timing_err_ms"]["mean"],
            }
            if emit_rows:
                print("TOUR CONTACT STUDY exp4_load feature=%s method=%s load_miss=%.3f "
                      "peak_excess_err_mean=%.3f peak_excess_err_max_abs=%.3f "
                      "travel_err_mean=%.3f impulse_err_mean=%.3f entry_ms=%.3f"
                      % (fkind, mname, rec["load_miss_fraction"],
                         rec["peak_excess_err_pct"]["mean"],
                         rec["peak_excess_err_pct"]["max_abs"],
                         rec["travel_err_pct"]["mean"],
                         rec["impulse_err_pct"]["mean"],
                         rec["entry_timing_err_ms"]["mean"] or 0.0))
    result["design_load_300kph"] = design_load

    # --- 4C. Heightfield cell / triangle query cost vs point samples ------
    cells = {}
    for cell_size in (0.05, 0.10, 0.25):
        key = "%.2fm" % cell_size
        cells[key] = {}
        for ang in (0, 15, 90):
            counts = []
            for off in ((0.0, 0.0), (0.03, 0.02), (0.05, 0.05)):
                cs = count_overlapped_cells(ang, L, W, cell_size, off)
                counts.append(len(cs))
            cells[key]["%ddeg" % ang] = {
                "cells_touched_mean": sum(counts) / len(counts),
                "cells_touched_max": max(counts),
                "triangles_touched_max": 2 * max(counts),
                "point_samples_equiv_3": 3,
                "point_samples_equiv_7": 7,
                "point_samples_equiv_15": 15,
            }
            if emit_rows:
                print("TOUR CONTACT STUDY exp4_cells cell_m=%s heading_deg=%d "
                      "cells_mean=%.1f cells_max=%d triangles_max=%d"
                      % (key, ang, sum(counts) / len(counts), max(counts),
                         2 * max(counts)))
    result["heightfield_cell_cost"] = cells

    # --- 4D. Minimal robust-design summary ---------------------------------
    summary_rec = {}
    for mname in design_names:
        ok_all = True
        worst = 0.0
        for speed_kph in SPEEDS_KPH:
            skey = "%.1f" % speed_kph
            for field in ("miss_kerb5_straight", "miss_kerb5_edge_clip",
                          "miss_kerb5_diag15", "miss_kerb5_diag15_edge"):
                worst = max(worst, designs[skey][mname][field])
                if designs[skey][mname][field] > 0.001:
                    ok_all = False
        summary_rec[mname] = {
            "hits_5cm_kerb_all_speeds_and_orientations": ok_all,
            "worst_miss_rate_5cm": worst,
            "point_evals_per_substep": cpu_proxy[mname]["height_evals_per_substep"],
            "evals_per_s_per_wheel": cpu_proxy[mname]["height_evals_per_s_per_wheel"],
        }
    result["robust_design_summary"] = summary_rec
    result["recommendation_inputs"] = {
        "swept_interval_continuous_at_960_for_speeds_kph": [
            v for v in (300.0, 350.0, 361.8)
            if (kph(v) / 960.0) <= L],
        "swept_interval_min_rate_for_continuous_at_361_8_kph_hz": kph(361.8) / L,
        "single_ray_min_rate_for_5cm_at_361_8_kph_hz": kph(361.8) / 0.05,
        "probe3_effective_gap_960_at_361_8_kph_m": max_missed_width_straight(
            METHODS["probe3_960"], kph(361.8), L),
        "probe7_effective_gap_960_at_361_8_kph_m": max_missed_width_straight(
            METHODS["probe7_960"], kph(361.8), L),
    }
    if emit_rows:
        for mname, sr in summary_rec.items():
            print("TOUR CONTACT STUDY exp4_summary method=%s robust_5cm=%s "
                  "worst_miss5=%.6f evals_per_substep=%d evals_per_s=%d"
                  % (mname, sr["hits_5cm_kerb_all_speeds_and_orientations"],
                     sr["worst_miss_rate_5cm"], sr["point_evals_per_substep"],
                     int(sr["evals_per_s_per_wheel"])))
        print("TOUR CONTACT STUDY exp4_rec_inputs min_swept_rate_hz=%.1f "
              "min_ray_rate_hz=%.1f probe3_gap_361_8_m=%.6f probe7_gap_361_8_m=%.6f"
              % (result["recommendation_inputs"]["swept_interval_min_rate_for_continuous_at_361_8_kph_hz"],
                 result["recommendation_inputs"]["single_ray_min_rate_for_5cm_at_361_8_kph_hz"],
                 result["recommendation_inputs"]["probe3_effective_gap_960_at_361_8_kph_m"],
                 result["recommendation_inputs"]["probe7_effective_gap_960_at_361_8_kph_m"]))
    return result


def method_is_swept_min(method):
    return method["kind"] == "swept_min"


# ---------------------------------------------------------------------------
# Experiment 5 — edge cases
# ---------------------------------------------------------------------------
def _load_stats(vals):
    if not vals:
        return {"mean": None, "max_abs": None, "min": None}
    return {"mean": sum(vals) / len(vals),
            "max_abs": max(abs(v) for v in vals),
            "min": min(vals)}


def angle_load_aggregate(fkind, speed, mname, alpha, L, W, n_phases=4):
    prof = make_load_profile(fkind)
    method = METHODS[mname]
    ref = simulate_load_angle(prof, speed, {"kind": "swept_max", "rate": 7680.0},
                              alpha, 0.0, L, W)
    d = speed / method["rate"]
    peak_err, excess_err, travel_err, imp_err = [], [], [], []
    entry_err, exit_err = [], []
    misses = 0
    for i in range(n_phases):
        phase = i * d / n_phases
        met = simulate_load_angle(prof, speed, mname, alpha, phase, L, W)
        if not met["load_detected"]:
            misses += 1
        if ref["peak_excess_load"] > 1.0:
            excess_err.append(pct(met["peak_excess_load"], ref["peak_excess_load"]))
        peak_err.append(pct(met["peak_load"], ref["peak_load"]))
        if ref["peak_travel_delta"] > 1e-5:
            travel_err.append(pct(met["peak_travel_delta"], ref["peak_travel_delta"]))
        if abs(ref["impulse_excess"]) > 1e-4:
            imp_err.append(pct(met["impulse_excess"], ref["impulse_excess"]))
        if met["t_entry_rel"] is not None and ref["t_entry_rel"] is not None:
            entry_err.append((met["t_entry_rel"] - ref["t_entry_rel"]) * 1000.0)
        if met["t_exit_rel"] is not None and ref["t_exit_rel"] is not None:
            exit_err.append((met["t_exit_rel"] - ref["t_exit_rel"]) * 1000.0)
    return {
        "method": mname,
        "feature": fkind,
        "speed_kph": speed * 3.6,
        "angle_deg": math.degrees(alpha),
        "ref_peak_load_N": ref["peak_load"],
        "ref_peak_excess_N": ref["peak_excess_load"],
        "ref_travel_m": ref["peak_travel_delta"],
        "ref_impulse_Ns": ref["impulse_excess"],
        "load_miss_fraction": misses / float(n_phases),
        "peak_excess_err_pct": _load_stats(excess_err),
        "travel_err_pct": _load_stats(travel_err),
        "impulse_err_pct": _load_stats(imp_err),
        "entry_timing_err_ms": _load_stats(entry_err),
        "exit_timing_err_ms": _load_stats(exit_err),
    }


def qc_frf(omega):
    """Quarter-car frequency response per unit ground displacement amplitude."""
    ks, cs = K_SUSP, C_SUSP
    kt, ct = TIRE_K, TIRE_C
    ms, mu = CORNER_MASS, UNSPRUNG_MASS
    j = 1j
    a11 = ks + j * omega * cs - omega * omega * ms
    a12 = -(ks + j * omega * cs)
    a21 = a12
    a22 = ks + kt + j * omega * (cs + ct) - omega * omega * mu
    det = a11 * a22 - a12 * a21
    b = kt + j * omega * ct
    S = -a12 * b / det
    U = a11 * b / det
    body_accel = omega * omega * abs(S)
    tire_force = abs(b * (1.0 - U))
    travel = abs(U - S)
    return {"body_accel_per_m": body_accel,
            "tire_force_per_m": tire_force,
            "travel_per_m": travel}


def rumble_fourier_amplitudes(n_harm=4, samples=600):
    """Real Fourier cosine/sine amplitude of the periodic raised-cosine rib profile."""
    pitch = RUMBLE_PITCH
    rib = RUMBLE_RIB
    H = RUMBLE_HEIGHT
    amps = {}
    mean = H * rib / (2.0 * pitch)
    for n in range(1, n_harm + 1):
        re = 0.0
        im = 0.0
        du = rib / samples
        for i in range(samples):
            u = (i + 0.5) * du
            h = 0.5 * H * (1.0 - math.cos(2.0 * math.pi * u / rib))
            ang = 2.0 * math.pi * n * u / pitch
            re += h * math.cos(ang) * du
            im -= h * math.sin(ang) * du
        # complex coefficient c_n = (1/pitch) * integral; real amplitude 2|c_n|
        re /= pitch
        im /= pitch
        amps["n%d" % n] = {
            "real_amplitude_m": 2.0 * math.hypot(re, im),
            "freq_multiple": n,
        }
    return {"mean_lift_m": mean, "harmonics": amps}


def simulate_rumble_steady(mname, speed, duration=0.25, warmup=0.05,
                           n_ribs=None):
    method = METHODS[mname]
    rate = method["rate"]
    h = 1.0 / rate
    dx = speed * h
    pitch = RUMBLE_PITCH
    if n_ribs is None:
        n_ribs = max(30, int(math.ceil((speed * duration + 6.0) / pitch)) + 2)
    prof = RumbleProfile(n_ribs=n_ribs, x0=-2.0)
    ground_eval = make_ground_eval(method, prof, CHORD_MEAN)
    state = [0.0, 0.0, 0.0, 0.0]
    n_steps = int(math.ceil(duration * rate))
    load_vals = []
    acc_vals = []
    x = 0.0
    for k in range(n_steps):
        g, gdx = ground_eval(x)
        deriv, ncur = qc_derivs(state, g, gdx, speed, STATIC_LOAD_Q)
        t = k * h
        if t >= warmup:
            load_vals.append(ncur)
            acc_vals.append(deriv[2])
        state = qc_rk4_step_const(state, g, gdx, speed, h, STATIC_LOAD_Q)[0]
        x += dx
    n = max(1, len(load_vals))
    rms_load = math.sqrt(sum((v - STATIC_LOAD_Q) ** 2 for v in load_vals) / n)
    rms_acc = math.sqrt(sum(v * v for v in acc_vals) / len(acc_vals)) if acc_vals else 0.0
    peak_load = max(load_vals) if load_vals else STATIC_LOAD_Q
    f_exc = speed / pitch
    nearest = round(f_exc / rate)
    f_alias = abs(f_exc - nearest * rate)
    return {
        "method": mname,
        "speed_kph": speed * 3.6,
        "rate_hz": rate,
        "excitation_hz": f_exc,
        "alias_hz_at_rate": f_alias,
        "rms_excess_load_N": rms_load,
        "peak_load_N": peak_load,
        "peak_load_ratio_to_static": peak_load / STATIC_LOAD_Q,
        "rms_sprung_accel_mps2": rms_acc,
        "mean_load_N": sum(load_vals) / n,
    }


def simulate_bed_motion(ground_h, speed, rate, offsets, weights, duration,
                        x_start=0.0, floor_clearance=None,
                        floor_k=5.0e8, floor_c=5.0e5, n0=STATIC_LOAD_Q,
                        monitor_clearance=None):
    """Quarter-car with a 1-D multi-sample unilateral tire bed (spring-only
    tire; suspension spring+damper) and optional body-floor contact."""
    h = 1.0 / rate
    dx = speed * h
    n_steps = int(math.ceil(duration * rate))
    delta0 = n0 / TIRE_K
    ks = [TIRE_K * w for w in weights]
    # state = [s, u, vs, vu]; perturbation about static equilibrium
    state = [0.0, 0.0, 0.0, 0.0]
    peak_load = n0
    min_load = n0
    peak_travel = 0.0
    peak_floor = 0.0
    max_floor_pen = 0.0
    airborne_time = 0.0
    simultaneous_time = 0.0
    clr_monitor = monitor_clearance if monitor_clearance is not None else floor_clearance
    x = x_start

    def derivs(st, h_js, h_floor):
        s, u, vs, vu = st
        fs = K_SUSP * (u - s) + C_SUSP * (vu - vs)
        tire_total = 0.0
        for kj, hj in zip(ks, h_js):
            d = delta0 + hj - u
            if d > 0.0:
                tire_total += kj * d
        tire_pert = tire_total - n0
        floor_f = 0.0
        if floor_clearance is not None:
            clr = floor_clearance + s - h_floor
            if clr < 0.0:
                floor_f = max(0.0, floor_k * (-clr) - floor_c * vs)
        a_s = (fs + floor_f) / CORNER_MASS
        a_u = (tire_pert - fs) / UNSPRUNG_MASS
        return [vs, vu, a_s, a_u], tire_total, floor_f

    def rk4(st, h_js, h_floor):
        k1, _, _ = derivs(st, h_js, h_floor)
        s2 = [st[i] + 0.5 * h * k1[i] for i in range(4)]
        k2, _, _ = derivs(s2, h_js, h_floor)
        s3 = [st[i] + 0.5 * h * k2[i] for i in range(4)]
        k3, _, _ = derivs(s3, h_js, h_floor)
        s4 = [st[i] + h * k3[i] for i in range(4)]
        k4, _, _ = derivs(s4, h_js, h_floor)
        out = [st[i] + (h / 6.0) * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
               for i in range(4)]
        return out, k1, k4

    for k in range(n_steps):
        h_js = [ground_h(x + o) for o in offsets]
        h_floor = ground_h(x)
        y_next, f0, f1 = rk4(state, h_js, h_floor)
        for j in range(4):
            frac = j / 4.0
            ys = qc_hermite(state, y_next, f0, f1, h, frac)
            _, ncur, fcur = derivs(ys, h_js, h_floor)
            if ncur > peak_load:
                peak_load = ncur
            if ncur < min_load:
                min_load = ncur
            comp = ys[1] - ys[0]
            if comp > peak_travel:
                peak_travel = comp
            if fcur > peak_floor:
                peak_floor = fcur
            if clr_monitor is not None:
                pen = -(clr_monitor + ys[0] - h_floor)
                if pen > max_floor_pen:
                    max_floor_pen = pen
            dt_fine = h / 4.0
            if ncur <= 1.0:
                airborne_time += dt_fine
            if ncur > 1.0 and fcur > 1.0:
                simultaneous_time += dt_fine
        _, n_end, f_end = derivs(y_next, h_js, h_floor)
        if n_end > peak_load:
            peak_load = n_end
        if n_end < min_load:
            min_load = n_end
        if f_end > peak_floor:
            peak_floor = f_end
        if clr_monitor is not None:
            pen_end = -(clr_monitor + y_next[0] - h_floor)
            if pen_end > max_floor_pen:
                max_floor_pen = pen_end
        state = y_next
        x += dx
    return {
        "peak_load_N": peak_load,
        "peak_excess_load_N": peak_load - n0,
        "min_load_N": min_load,
        "peak_travel_delta_m": peak_travel,
        "airborne_time_s": airborne_time,
        "peak_floor_force_N": peak_floor,
        "max_floor_penetration_m": max_floor_pen,
        "simultaneous_contact_time_s": simultaneous_time,
        "final_state": state,
    }


def simulate_wall_collision_dynamic(wall_h, speed=30.0, rate=960.0,
                                    wall_aware=True, duration=0.25):
    """Horizontal wall impact plus vertical quarter-car response.

    wall_aware: barrier plane produces horizontal normal force only; the
    vertical ground under the wheel remains flat (no false vertical support).
    naive: heightfield footprint overlap feeds wall_h into the vertical tire
    as ground height (no horizontal wall reaction).
    """
    h = 1.0 / rate
    dx = speed * h
    k_wall = 1.0e8
    c_wall = 1.0e6
    x = -1.0
    vx = speed
    y = [0.0, 0.0, 0.0, 0.0]
    peak_fwall = 0.0
    max_pen = 0.0
    impulse = 0.0
    peak_vload = STATIC_LOAD_Q
    peak_vtravel = 0.0
    max_vspeed = 0.0
    hit = False
    steps = int(math.ceil(duration * rate))
    for k in range(steps):
        pen_fp = x + 0.5 * CHORD_MEAN - 0.0  # wall plane at x=0
        if wall_aware:
            if pen_fp > 0.0:
                hit = True
                pen = pen_fp
                fw = max(0.0, k_wall * pen + c_wall * vx)
                ax = -fw / MASS
                if fw > peak_fwall:
                    peak_fwall = fw
                if pen > max_pen:
                    max_pen = pen
                impulse += fw * h
                g_naive = 0.0
            else:
                ax = 0.0
                g_naive = 0.0
        else:
            if pen_fp > 0.0:
                hit = True
                g_naive = wall_h
            else:
                g_naive = 0.0
            ax = 0.0
        # horizontal RK4 (constant force per tick); state = [x, vx]
        hst = [x, vx]
        k1 = [hst[1], ax]
        hst2 = [hst[0] + 0.5 * h * k1[0], hst[1] + 0.5 * h * k1[1]]
        k2 = [hst2[1], ax]
        hst3 = [hst[0] + 0.5 * h * k2[0], hst[1] + 0.5 * h * k2[1]]
        k3 = [hst3[1], ax]
        hst4 = [hst[0] + h * k3[0], hst[1] + h * k3[1]]
        k4 = [hst4[1], ax]
        x = hst[0] + (h / 6.0) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        vx = hst[1] + (h / 6.0) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        # vertical quarter-car
        _, ncur = qc_derivs(y, g_naive, 0.0, speed, STATIC_LOAD_Q)
        if ncur > peak_vload:
            peak_vload = ncur
        y_next, f0, f1 = qc_rk4_step_const(y, g_naive, 0.0, speed, h, STATIC_LOAD_Q)
        for j in range(4):
            frac = j / 4.0
            ys = qc_hermite(y, y_next, f0, f1, h, frac)
            _, nf = qc_derivs(ys, g_naive, 0.0, speed, STATIC_LOAD_Q)
            if nf > peak_vload:
                peak_vload = nf
            if ys[1] - ys[0] > peak_vtravel:
                peak_vtravel = ys[1] - ys[0]
        y = y_next
        if abs(y[2]) > max_vspeed:
            max_vspeed = abs(y[2])
        if abs(y[3]) > max_vspeed:
            max_vspeed = abs(y[3])
    return {
        "wall_height_m": wall_h,
        "wall_aware": wall_aware,
        "speed_mps": speed,
        "hit": hit,
        "final_x_m": x,
        "final_vx_mps": vx,
        "peak_wall_force_N": peak_fwall,
        "max_wall_penetration_m": max_pen,
        "wall_impulse_Ns": impulse,
        "peak_vertical_load_N": peak_vload,
        "peak_vertical_load_ratio": peak_vload / STATIC_LOAD_Q,
        "peak_vertical_travel_m": peak_vtravel,
        "max_vertical_speed_mps": max_vspeed,
    }


def run_exp5(emit_rows=True):
    print("=== Experiment 5: edge cases ===")
    L = CHORD_MEAN
    W = TIRE_WIDTH
    result = {}

    # --- 5A. Kerb entry/exit at 15 and 90 degrees -------------------------
    angle_det = {}
    feat_map = {"kerb5": make_feature("kerb5", "rect"),
                "kerb10": make_feature("kerb10", "rect"),
                "kerb103": make_feature("kerb103")}
    for ang in (15.0, 90.0):
        akey = "%.0fdeg" % ang
        alpha = math.radians(ang)
        angle_det[akey] = {}
        for speed_kph in SPEEDS_KPH:
            speed = kph(speed_kph)
            skey = "%.1f" % speed_kph
            angle_det[akey][skey] = {}
            for fname in ("kerb5", "kerb10", "kerb103"):
                angle_det[akey][skey][fname] = {}
                for mname in ("ray_960", "ray_1920", "probe3_960",
                              "probe7_960", "swept_max_960"):
                    m = METHODS[mname]
                    miss = angle_entry_miss_rate(m, feat_map[fname], ang,
                                                 speed, L, W)
                    angle_det[akey][skey][fname][mname] = miss
                    if emit_rows and fname in ("kerb5", "kerb10"):
                        print("TOUR CONTACT STUDY exp5_angle_miss angle_deg=%.0f "
                              "speed_kph=%.1f feature=%s method=%s miss=%.6f"
                              % (ang, speed_kph, fname, mname, miss))
    result["kerb_angle_miss"] = angle_det
    angle_load = {}
    speed300 = kph(300.0)
    for ang in (15.0, 90.0):
        akey = "%.0fdeg" % ang
        alpha = math.radians(ang)
        angle_load[akey] = {}
        for fkind in ("kerb103", "kerb030"):
            angle_load[akey][fkind] = {}
            for mname in ("ray_960", "probe3_960", "swept_max_960"):
                rec = angle_load_aggregate(fkind, speed300, mname, alpha,
                                           L, W, n_phases=4)
                angle_load[akey][fkind][mname] = rec
                if emit_rows:
                    print("TOUR CONTACT STUDY exp5_angle_load angle_deg=%.0f feature=%s "
                          "method=%s load_miss=%.3f peak_excess_err_mean=%.3f "
                          "travel_err_mean=%.3f impulse_err_mean=%.3f "
                          "entry_err_ms=%.3f exit_err_ms=%.3f"
                          % (ang, fkind, mname, rec["load_miss_fraction"],
                             rec["peak_excess_err_pct"]["mean"] or 0.0,
                             rec["travel_err_pct"]["mean"] or 0.0,
                             rec["impulse_err_pct"]["mean"] or 0.0,
                             rec["entry_timing_err_ms"]["mean"] or 0.0,
                             rec["exit_timing_err_ms"]["mean"] or 0.0))
    result["kerb_angle_load_300kph"] = angle_load

    # --- 5B. Rumble strip resonance and aliasing --------------------------
    fourier = rumble_fourier_amplitudes()
    amp_fund = fourier["harmonics"]["n1"]["real_amplitude_m"]
    frf_table = {}
    for kph_v in (1.15, 7.70, 30.0, 60.0, 100.0, 200.0, 300.0, 350.0, 361.8):
        speed = kph(kph_v)
        f_exc = speed / RUMBLE_PITCH
        omega = 2.0 * math.pi * f_exc
        fr = qc_frf(omega)
        frf_table["%.2f" % kph_v] = {
            "speed_kph": kph_v,
            "excitation_hz": f_exc,
            "body_accel_mps2": fr["body_accel_per_m"] * amp_fund,
            "tire_force_amplitude_N": fr["tire_force_per_m"] * amp_fund,
            "travel_amplitude_m": fr["travel_per_m"] * amp_fund,
            "tire_force_ratio_to_static": fr["tire_force_per_m"] * amp_fund / STATIC_LOAD_Q,
        }
    # locate peaks over a dense speed grid
    grid = []
    for i in range(1, 1200):
        v_kph = 0.2 * (400.0 / 0.2) ** ((i - 1) / 1198.0)
        speed = kph(v_kph)
        omega = 2.0 * math.pi * speed / RUMBLE_PITCH
        fr = qc_frf(omega)
        grid.append((v_kph, fr["body_accel_per_m"] * amp_fund,
                     fr["tire_force_per_m"] * amp_fund))
    peaks_body = []
    peaks_tire = []
    for i in range(1, len(grid) - 1):
        if grid[i][1] > grid[i - 1][1] and grid[i][1] >= grid[i + 1][1]:
            peaks_body.append({"speed_kph": grid[i][0],
                               "freq_hz": grid[i][0] / 3.6 / RUMBLE_PITCH,
                               "body_accel_mps2": grid[i][1]})
        if grid[i][2] > grid[i - 1][2] and grid[i][2] >= grid[i + 1][2]:
            peaks_tire.append({"speed_kph": grid[i][0],
                               "freq_hz": grid[i][0] / 3.6 / RUMBLE_PITCH,
                               "tire_force_amplitude_N": grid[i][2]})
    peaks_body.sort(key=lambda r: -r["body_accel_mps2"])
    peaks_tire.sort(key=lambda r: -r["tire_force_amplitude_N"])
    # time-domain high speed + wheel-hop-speed checks
    rumble_time = {}
    for speed_kph in SPEEDS_KPH:
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph
        rumble_time[skey] = {}
        for mname in ("ray_960", "ray_1920", "ray_7680",
                      "swept_max_960", "swept_weighted_960",
                      "swept_weighted_7680"):
            rec = simulate_rumble_steady(mname, speed, duration=0.25,
                                         warmup=0.05)
            rumble_time[skey][mname] = rec
            if emit_rows:
                print("TOUR CONTACT STUDY exp5_rumble speed_kph=%.1f method=%s "
                      "excitation_hz=%.2f alias_hz=%.2f rms_excess_load_N=%.1f "
                      "peak_load_N=%.1f peak_ratio=%.3f rms_accel=%.2f"
                      % (speed_kph, mname, rec["excitation_hz"],
                         rec["alias_hz_at_rate"], rec["rms_excess_load_N"],
                         rec["peak_load_N"], rec["peak_load_ratio_to_static"],
                         rec["rms_sprung_accel_mps2"]))
    # wheel-hop resonance time check at 7.70 km/h
    speed_wh = kph(7.70)
    wh_time = {}
    for mname in ("ray_960", "ray_7680", "swept_weighted_960"):
        rec = simulate_rumble_steady(mname, speed_wh, duration=0.8,
                                     warmup=0.4)
        wh_time[mname] = rec
        if emit_rows:
            print("TOUR CONTACT STUDY exp5_rumble_wheelhop speed_kph=7.70 method=%s "
                  "excitation_hz=%.2f alias_hz=%.2f rms_excess_load_N=%.1f "
                  "peak_load_N=%.1f peak_ratio=%.3f rms_accel=%.2f"
                  % (mname, rec["excitation_hz"], rec["alias_hz_at_rate"],
                     rec["rms_excess_load_N"], rec["peak_load_N"],
                     rec["peak_load_ratio_to_static"], rec["rms_sprung_accel_mps2"]))
    result["rumble_strip"] = {
        "rib_width_m": RUMBLE_RIB, "pitch_m": RUMBLE_PITCH,
        "height_m": RUMBLE_HEIGHT,
        "fourier": fourier,
        "frf_table": frf_table,
        "top_body_resonance_peaks": peaks_body[:5],
        "top_tire_resonance_peaks": peaks_tire[:5],
        "time_domain_high_speed": rumble_time,
        "time_domain_wheelhop_speed": wh_time,
        "static_body_accel_amp_at_300kph": frf_table["300.00"]["body_accel_mps2"],
    }
    if emit_rows:
        print("TOUR CONTACT STUDY exp5_rumble_peaks top_body_speed_kph=%.4f "
              "top_body_freq_hz=%.4f top_body_accel=%.3f top_tire_speed_kph=%.4f "
              "top_tire_freq_hz=%.4f top_tire_force_N=%.2f"
              % (peaks_body[0]["speed_kph"], peaks_body[0]["freq_hz"],
                 peaks_body[0]["body_accel_mps2"],
                 peaks_tire[0]["speed_kph"], peaks_tire[0]["freq_hz"],
                 peaks_tire[0]["tire_force_amplitude_N"]))

    # --- 5C. Road edge grass 5 cm lower, wheel drop/landing, floor --------
    bed_methods = [
        ("ray_960", 960.0, [0.0], [1.0]),
        ("bed3_960", 960.0, offsets_1d(3, L), [1.0 / 3.0] * 3),
        ("bed5_960", 960.0, offsets_1d(5, L), [0.2] * 5),
        ("bed7_960", 960.0, offsets_1d(7, L), [1.0 / 7.0] * 7),
        ("bed15_7680_ref", 7680.0, offsets_1d(15, L), [1.0 / 15.0] * 15),
    ]
    edge_rec = {}
    for speed_kph in (54.0, 300.0):
        speed = kph(speed_kph)
        skey = "%.1f" % speed_kph

        def gh_grass(x, drop=0.05):
            return 0.0 if x < 0.0 else -drop

        edge_rec[skey] = {}
        for mname, rate, offs, ws in bed_methods:
            rec = simulate_bed_motion(gh_grass, speed, rate, offs, ws,
                                      duration=0.35, x_start=-0.6, n0=STATIC_LOAD_Q)
            edge_rec[skey][mname] = rec
        ref = edge_rec[skey]["bed15_7680_ref"]
        for mname, _, _, _ in bed_methods:
            rec = edge_rec[skey][mname]
            rec["peak_excess_err_pct"] = pct(rec["peak_excess_load_N"],
                                             ref["peak_excess_load_N"])
            rec["travel_err_pct"] = pct(rec["peak_travel_delta_m"],
                                        ref["peak_travel_delta_m"])
            if emit_rows:
                print("TOUR CONTACT STUDY exp5_grass_edge speed_kph=%.1f method=%s "
                      "min_load_N=%.2f peak_load_N=%.2f peak_excess_err_pct=%.3f "
                      "peak_travel_err_pct=%.3f airborne_s=%.5f"
                      % (speed_kph, mname, rec["min_load_N"], rec["peak_load_N"],
                         rec["peak_excess_err_pct"], rec["travel_err_pct"],
                         rec["airborne_time_s"]))
    result["grass_edge_5cm_drop"] = edge_rec

    # Drops and return step (wheel drop/landing peak load)
    drop_rec = {}
    for drop in (0.05, 0.10):
        speed = 30.0
        skey = "%.2fm" % drop

        def gh_drop(x, drop=drop):
            return 0.0 if x < 0.0 else -drop

        drop_rec[skey] = {}
        for mname, rate, offs, ws in bed_methods:
            rec = simulate_bed_motion(gh_drop, speed, rate, offs, ws,
                                      duration=0.5, x_start=-0.8,
                                      floor_clearance=0.10)
            drop_rec[skey][mname] = rec
        ref = drop_rec[skey]["bed15_7680_ref"]
        for mname, _, _, _ in bed_methods:
            rec = drop_rec[skey][mname]
            rec["peak_excess_err_pct"] = pct(rec["peak_excess_load_N"],
                                             ref["peak_excess_load_N"])
            if emit_rows:
                print("TOUR CONTACT STUDY exp5_drop drop_m=%.2f method=%s "
                      "min_load_N=%.2f peak_load_N=%.2f peak_excess_err_pct=%.3f "
                      "peak_travel_m=%.5f floor_pen_m=%.5f floor_force_N=%.1f"
                      % (drop, mname, rec["min_load_N"], rec["peak_load_N"],
                         rec["peak_excess_err_pct"], rec["peak_travel_delta_m"],
                         rec["max_floor_penetration_m"],
                         rec["peak_floor_force_N"]))
    result["wheel_drop_landing"] = drop_rec

    # Return over a 5 cm step back up to road level at 30 m/s
    def gh_drop_return(x, drop=0.05, length=2.0):
        if x < 0.0:
            return 0.0
        if x < length:
            return -drop
        return 0.0

    return_rec = {}
    for mname, rate, offs, ws in bed_methods:
        rec = simulate_bed_motion(gh_drop_return, 30.0, rate, offs, ws,
                                  duration=0.55, x_start=-0.8)
        return_rec[mname] = rec
    ref_ret = return_rec["bed15_7680_ref"]
    for mname, _, _, _ in bed_methods:
        rec = return_rec[mname]
        rec["peak_excess_err_pct"] = pct(rec["peak_excess_load_N"],
                                         ref_ret["peak_excess_load_N"])
        if emit_rows:
            print("TOUR CONTACT STUDY exp5_drop_return method=%s min_load_N=%.2f "
                  "peak_load_N=%.2f peak_excess_err_pct=%.3f peak_travel_m=%.5f"
                  % (mname, rec["min_load_N"], rec["peak_load_N"],
                     rec["peak_excess_err_pct"], rec["peak_travel_delta_m"]))
    result["drop_return_5cm"] = return_rec

    # Body-floor contact on a 0.12 m full-width smooth crest at 15 m/s
    def gh_hump(x, height=0.12, width=2.0):
        u = (x + 0.5 * width) / width
        if u <= 0.0 or u >= 1.0:
            return 0.0
        return 0.5 * height * (1.0 - math.cos(2.0 * math.pi * u))

    floor_rec = {}
    for label, fc in (("no_floor", None), ("floor_clearance_0.10m", 0.10)):
        floor_rec[label] = {}
        for mname, rate, offs, ws in (bed_methods[0], bed_methods[2],
                                      bed_methods[4], bed_methods[3]):
            rec = simulate_bed_motion(gh_hump, 15.0, rate, offs, ws,
                                      duration=0.8, x_start=-9.0,
                                      floor_clearance=fc,
                                      monitor_clearance=0.10)
            floor_rec[label][mname] = rec
            if emit_rows:
                print("TOUR CONTACT STUDY exp5_floor case=%s method=%s "
                      "peak_load_N=%.2f peak_travel_m=%.5f peak_floor_N=%.1f "
                      "max_floor_pen_m=%.5f simultaneous_s=%.5f"
                      % (label, mname, rec["peak_load_N"],
                         rec["peak_travel_delta_m"], rec["peak_floor_force_N"],
                         rec["max_floor_penetration_m"],
                         rec["simultaneous_contact_time_s"]))
    result["floor_contact_hump"] = floor_rec

    # --- 5D. Barrier wall collision (large height discontinuity) ----------
    wall_dyn = {}
    for wall_h in (0.3, 0.5, 1.0):
        wkey = "%.1fm" % wall_h
        wall_dyn[wkey] = {}
        for aware in (False, True):
            key = "wall_aware" if aware else "naive_heightfield"
            rec = simulate_wall_collision_dynamic(wall_h, speed=30.0,
                                                  rate=960.0, wall_aware=aware)
            wall_dyn[wkey][key] = rec
            if emit_rows:
                print("TOUR CONTACT STUDY exp5_wall_dynamic height_m=%.1f mode=%s "
                      "hit=%s final_vx=%.3f peak_vload_N=%.1f vload_ratio=%.3f "
                      "peak_vtravel_m=%.4f max_vspeed=%.3f peak_wall_force_N=%.1f "
                      "max_wall_pen_m=%.4f wall_impulse_Ns=%.1f"
                      % (wall_h, key, rec["hit"], rec["final_vx_mps"],
                         rec["peak_vertical_load_N"], rec["peak_vertical_load_ratio"],
                         rec["peak_vertical_travel_m"], rec["max_vertical_speed_mps"],
                         rec["peak_wall_force_N"], rec["max_wall_penetration_m"],
                         rec["wall_impulse_Ns"]))
    result["wall_collision_dynamic"] = wall_dyn
    return result


def main():
    ap = argparse.ArgumentParser(description="UnrealTour Step 2 contact footprint study")
    ap.add_argument("--json-out", default=str(DEFAULT_JSON))
    ap.add_argument("--only", default="all",
                    help="comma list of exp1,exp2,exp3,exp4,exp5 (default all)")
    args = ap.parse_args()
    t0 = time.perf_counter()
    only = args.only.strip().lower()
    which = set(x.strip() for x in only.split(",")) if only != "all" else {"exp1", "exp2", "exp3", "exp4", "exp5"}
    result = {"schema": "UnrealTour.Step02.ContactFootprintStudy.v1"}
    if "exp1" in which:
        result["exp1"] = run_exp1()
    if "exp2" in which:
        result["exp2"] = run_exp2()
    if "exp3" in which:
        result["exp3"] = run_exp3()
    if "exp4" in which:
        result["exp4"] = run_exp4()
    if "exp5" in which:
        result["exp5"] = run_exp5()
    out_path = Path(args.json_out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with open(out_path, "w", encoding="utf-8") as fh:
        json.dump(result, fh, indent=1, sort_keys=True)
        fh.write("\n")
    elapsed = time.perf_counter() - t0
    print("TOUR CONTACT STUDY summary json_out=%s elapsed_s=%.3f" % (out_path, elapsed))


if __name__ == "__main__":
    main()
