#!/usr/bin/env python3
"""UnrealTour Step 1 physics-loop numerical study (Workstream W2).

Headless, standard-library-only numerical study of the UnrealTour vehicle
physics loop.  It does not read or write C++ sources; it builds reduced
SI models with the production parameter values from TourVehicle.h /
TourContact.h / TourTire.h and measures:

  1. Integrator comparison (semi-implicit Euler, RK4, damped velocity Verlet,
     implicit midpoint/trapezoidal) on a 1-DOF sprung corner, a 2-DOF
     quarter-car (sprung + unsprung, tire stiffness) and a 3-DOF coupled
     heave/pitch/roll rigid body with the production spring/damper/ARB rates.
  2. Monolithic fixed-step vs fixed outer frame with substeps vs multi-rate
     (fast contact, slower brake/ABS/drivetrain) accuracy and CPU cost proxy.
  3. Contact/kerb spatial sampling and tunneling at 300 km/h with R=0.35 m.
  4. Integration / force-application mismatch: predictor-internal substep
     integration with an outer-frame averaged force vs true per-substep
     body integration (braking proxy, kerb response, yaw response).
  5. Numerical damping/stability at 30-240 Hz, quaternion/rigid-body
     rotation integration and determinism limits.

Usage:
    python Tools/PhysicsLoopNumerics.py
    python Tools/PhysicsLoopNumerics.py --json-out Docs/PhysicsProgram/Step01-NumericsResults.json
    python Tools/PhysicsLoopNumerics.py --only exp1,exp3

Everything is deterministic (no wall-clock or random inputs).  All rows are
printed as machine-readable ``TOUR NUM ... key=value`` lines followed by a
``TOUR LOOP NUMERICS`` summary block.
"""
import argparse
import json
import math
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
DEFAULT_JSON = ROOT / "Docs" / "PhysicsProgram" / "Step01-NumericsResults.json"

# ---------------------------------------------------------------------------
# Production-representative SI parameters (source: TourVehicle.h,
# TourContact.h, TourTire.h, TourCarBody.h, TourPhysicsCore.h).
# ---------------------------------------------------------------------------
MASS = 2435.0
GRAVITY = 9.81
WHEEL_RADIUS = 0.350
WHEELBASE = 3.0
FRONT_ARM = 1.55          # CG to front axle, m (SU7Layout.Front=155 cm)
REAR_ARM = 1.45           # CG to rear axle, m (SU7Layout.Rear=145 cm)
HALF_TRACK = 0.85         # m (SU7Layout.HalfTrack=85 cm)
TRACK = 2.0 * HALF_TRACK
MASS_RATIO = MASS / 1300.0

WHEEL_RATE_BASE = 51000.0                 # N/m at 1300 kg reference
K_SUSP = WHEEL_RATE_BASE * MASS_RATIO     # 95,527.9 N/m at contact
DAMPER_BUMP_BASE = 4400.0                 # Ns/m low-speed compression
DAMPER_REBOUND_BASE = 5600.0              # Ns/m low-speed rebound
DAMPER_KNEE = 0.18                        # m/s
DAMPER_BUMP_HIGH = 0.75
DAMPER_REBOUND_HIGH = 0.50
ARB_FRONT_BASE = 14000.0                  # N/m at contact, 1300 kg
ARB_REAR_BASE = 11000.0
ARB_FRONT = ARB_FRONT_BASE * MASS_RATIO
ARB_REAR = ARB_REAR_BASE * MASS_RATIO
BUMP_STOP_START = 0.085                   # m compression travel
BUMP_STOP_RATE_BASE = 2.8e6               # N/m^2 (force = rate * over^2)
BUMP_STOP_RATE = BUMP_STOP_RATE_BASE * MASS_RATIO
TRAVEL_LIMIT = 0.12
MAX_LOAD_BASE = 14000.0
MAX_LOAD = MAX_LOAD_BASE * MASS_RATIO
SLIP_REGULARISATION = 9.0

CORNER_MASS = MASS / 4.0                              # 608.75 kg
STATIC_CORNER_LOAD = MASS * GRAVITY / 4.0             # 5971.8 N average
STATIC_FRONT_CORNER = MASS * GRAVITY * REAR_ARM / (2.0 * WHEELBASE)
STATIC_REAR_CORNER = MASS * GRAVITY * FRONT_ARM / (2.0 * WHEELBASE)
STATIC_TRAVEL = STATIC_CORNER_LOAD / K_SUSP           # 0.0625 m
UNSPRUNG_MASS = 45.0                                  # kg, future wheel-hop
TIRE_K = 220000.0                                     # N/m (200-250 kN/m range)
TIRE_C = 1000.0                                       # Ns/m assumption
TIRE_K_RANGE = (200000.0, 250000.0)
WHEEL_INERTIA = 1.2                                   # kg m^2, TourTire StepWheel
DAMPER_C_LINEAR = 0.5 * (DAMPER_BUMP_BASE + DAMPER_REBOUND_BASE) * MASS_RATIO

# Box inertia from TourPhysicsCore.h FReplayOptions (4.88 x 1.96 x 0.66 m box).
IXX = MASS * (1.96 * 1.96 + 0.66 * 0.66) / 12.0
IYY = MASS * (4.88 * 4.88 + 0.66 * 0.66) / 12.0
IZZ = MASS * (4.88 * 4.88 + 1.96 * 1.96) / 12.0

INNER_STEP = 1.0 / 960.0
RATES_HZ = (30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 1920.0)
RATES_OUTER_HZ = (30.0, 60.0, 120.0, 240.0)
RATES_INNER_HZ = (240.0, 480.0, 960.0, 1920.0)

# Tire v2 relaxation parameters (TourTire.h FParams production values).
RELAX_LONG_M = 0.08
RELAX_LAT_M = 0.40
RELAX_LOW_SPEED_FLOOR = 3.0
SLIP_SPEED_FLOOR = 1.5
PEAK_SLIP_RATIO = 0.10
PEAK_SLIP_ANGLE = 0.125
SLIDE_GRIP = 0.82
SLIDE_WIDTH = 0.8
DRY_MU = 1.22
LOAD_REF_N = 6000.0
LOAD_SLOPE = 0.08
LOAD_CLAMP_MIN = 0.72
LOAD_CLAMP_MAX = 1.10
DRAG_CDA = 0.72
AIR_DENSITY = 1.225
CG_HEIGHT = 0.52          # m assumption for load transfer proxy
BRAKE_TORQUE_FRONT = 4500.0  # Nm per front wheel
BRAKE_TORQUE_REAR = 2500.0   # Nm per rear wheel


# ---------------------------------------------------------------------------
# Small dense linear algebra helpers (standard library only).
# ---------------------------------------------------------------------------
def mat_zeros(n, m=None):
    m = n if m is None else m
    return [[0.0] * m for _ in range(n)]


def mat_identity(n):
    out = mat_zeros(n)
    for i in range(n):
        out[i][i] = 1.0
    return out


def mat_copy(a):
    return [row[:] for row in a]


def mat_scale(a, s):
    return [[v * s for v in row] for row in a]


def mat_add(a, b, scale_b=1.0):
    return [[a[i][j] + scale_b * b[i][j] for j in range(len(a[0]))]
            for i in range(len(a))]


def mat_vec(a, v):
    return [sum(a[i][j] * v[j] for j in range(len(v))) for i in range(len(a))]


def mat_mul(a, b):
    n, k, m = len(a), len(b), len(b[0])
    return [[sum(a[i][t] * b[t][j] for t in range(k)) for j in range(m)]
            for i in range(n)]


def mat_inv(a):
    n = len(a)
    aug = [row[:] + [1.0 if i == j else 0.0 for j in range(n)]
           for i, row in enumerate(a)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(aug[r][col]))
        if abs(aug[pivot][col]) < 1e-15:
            raise ValueError("Singular matrix")
        if pivot != col:
            aug[col], aug[pivot] = aug[pivot], aug[col]
        p = aug[col][col]
        aug[col] = [v / p for v in aug[col]]
        for r in range(n):
            if r == col:
                continue
            f = aug[r][col]
            if f != 0.0:
                aug[r] = [aug[r][c] - f * aug[col][c] for c in range(2 * n)]
    return [row[n:] for row in aug]


def mat_exp(a):
    """Matrix exponential by scaling/squaring + Taylor series (n is tiny)."""
    n = len(a)
    norm = max(sum(abs(v) for v in row) for row in a)
    if norm == 0.0:
        return mat_identity(n)
    s = max(0, int(math.ceil(math.log2(norm / 0.5)))) if norm > 0.5 else 0
    scaled = mat_scale(a, 1.0 / (2 ** s))
    result = mat_identity(n)
    term = mat_identity(n)
    for k in range(1, 18):
        term = mat_mul(term, scaled)
        term = mat_scale(term, 1.0 / k)
        result = mat_add(result, term)
    for _ in range(s):
        result = mat_mul(result, result)
    return result


# ---------------------------------------------------------------------------
# Production suspension / tire helper laws (pure Python mirrors).
# ---------------------------------------------------------------------------
def damper_force_base(vcomp):
    speed = abs(vcomp)
    compression = vcomp >= 0.0
    low = DAMPER_BUMP_BASE if compression else DAMPER_REBOUND_BASE
    high = DAMPER_BUMP_HIGH if compression else DAMPER_REBOUND_HIGH
    if speed <= DAMPER_KNEE:
        force = low * speed
    else:
        force = low * DAMPER_KNEE + high * low * (speed - DAMPER_KNEE)
    return force if compression else -force


def bump_stop_force_base(travel):
    over = travel - BUMP_STOP_START
    return BUMP_STOP_RATE_BASE * over * over if over > 0.0 else 0.0


def corner_load_production(static_load, travel, vcomp, scale=MASS_RATIO):
    spring = static_load + scale * WHEEL_RATE_BASE * travel
    damper = scale * damper_force_base(vcomp)
    bump = scale * bump_stop_force_base(travel)
    return min(max(spring + damper + bump, 0.0), MAX_LOAD_BASE * scale)


def corner_force_incremental(travel, vcomp, static_load):
    """Dynamic corner force relative to static equilibrium (gravity cancelled)."""
    return corner_load_production(static_load, travel, vcomp) - static_load


def slip_shape(r):
    """TourTire::SlipShape exact normalised shape."""
    if r <= 0.0:
        return 0.0
    if r <= 1.0:
        t = 1.0 - r
        return 1.0 - t * t * t
    z = (r - 1.0) / SLIDE_WIDTH
    return SLIDE_GRIP + (1.0 - SLIDE_GRIP) / (1.0 + z * z)


def load_sensitivity(load_n):
    if load_n <= 0.0:
        return 0.0
    return min(max(1.0 - LOAD_SLOPE * (load_n / LOAD_REF_N - 1.0),
                   LOAD_CLAMP_MIN), LOAD_CLAMP_MAX)


def grip_at_load(load_n, mu=DRY_MU):
    return max(load_n, 0.0) * mu * load_sensitivity(load_n)


def raised_cos_step(t, t0, height, rise):
    if t <= t0:
        return 0.0, 0.0
    if t >= t0 + rise:
        return height, 0.0
    u = (t - t0) / rise
    g = 0.5 * height * (1.0 - math.cos(math.pi * u))
    gd = 0.5 * height * (math.pi / rise) * math.sin(math.pi * u)
    return g, gd


def raised_cos_hump(t, t0, duration, height):
    if t <= t0 or t >= t0 + duration:
        return 0.0, 0.0
    u = (t - t0) / duration
    g = 0.5 * height * (1.0 - math.cos(2.0 * math.pi * u))
    gd = height * (math.pi / duration) * math.sin(2.0 * math.pi * u)
    return g, gd


# ---------------------------------------------------------------------------
# Linear second-order model: M q'' + C q' + K q = F_ext(t), M diagonal.
# State y = [q..., v...].
# ---------------------------------------------------------------------------
class LinearModel:
    def __init__(self, name, mass, k_mat, c_mat, forcing_fn=None):
        self.name = name
        self.mass = list(mass)
        self.n = len(mass)
        self.inv_mass = [1.0 / m for m in mass]
        self.K = [row[:] for row in k_mat]
        self.C = [row[:] for row in c_mat]
        self.forcing_fn = forcing_fn or (lambda t: [0.0] * self.n)
        self.A = mat_zeros(2 * self.n)
        for i in range(self.n):
            self.A[i][self.n + i] = 1.0
            for j in range(self.n):
                self.A[self.n + i][j] = -self.inv_mass[i] * self.K[i][j]
                self.A[self.n + i][self.n + j] = -self.inv_mass[i] * self.C[i][j]
        # D = M^-1 C for the damping-split Verlet half step.
        self.D = [[self.inv_mass[i] * self.C[i][j] for j in range(self.n)]
                  for i in range(self.n)]
        self._tiers = None

    def forcing(self, t):
        return self.forcing_fn(t)

    def accel(self, t, q, v):
        f = self.forcing(t)
        out = []
        for i in range(self.n):
            s = f[i]
            ki = self.K[i]
            ci = self.C[i]
            for j in range(self.n):
                s -= ki[j] * q[j] + ci[j] * v[j]
            out.append(s * self.inv_mass[i])
        return out

    def accel_conservative(self, t, q):
        """Acceleration with the homogeneous damping matrix split out."""
        f = self.forcing(t)
        out = []
        for i in range(self.n):
            s = f[i]
            ki = self.K[i]
            for j in range(self.n):
                s -= ki[j] * q[j]
            out.append(s * self.inv_mass[i])
        return out

    def b_vec(self, t):
        f = self.forcing(t)
        return [0.0] * self.n + [self.inv_mass[i] * f[i] for i in range(self.n)]


class GenericModel:
    """Nonlinear second-order model: ode(t, y) with y=[q..., v...]."""

    def __init__(self, name, n, ode_fn):
        self.name = name
        self.n = n
        self.ode_fn = ode_fn

    def ode(self, t, y):
        return self.ode_fn(t, y)


# ---------------------------------------------------------------------------
# Integrators
# ---------------------------------------------------------------------------
def prepare_linear_scheme(model, scheme, h):
    n = model.n
    if scheme == "implicit_midpoint":
        half = mat_scale(model.A, 0.5 * h)
        lhs = mat_inv(mat_add(mat_identity(2 * n), half, -1.0))
        rhs = mat_add(mat_identity(2 * n), half)
        B = mat_mul(lhs, rhs)
        # forcing contribution: h * (I - h/2 A)^-1 * b(t+h/2)
        return {"B": B, "lhs_h": mat_scale(lhs, h)}
    if scheme == "velocity_verlet":
        exp_half = mat_exp(mat_scale(model.D, -0.5 * h))
        return {"exp_half": exp_half}
    return {}


def step_linear(model, scheme, prep, t, y, h):
    n = model.n
    q = y[:n]
    v = y[n:]
    if scheme == "semi_implicit_euler":
        a = model.accel(t, q, v)
        v_new = [v[i] + h * a[i] for i in range(n)]
        q_new = [q[i] + h * v_new[i] for i in range(n)]
        return q_new + v_new
    if scheme == "rk4":
        k1q = v
        k1v = model.accel(t, q, v)
        q2 = [q[i] + 0.5 * h * k1q[i] for i in range(n)]
        v2 = [v[i] + 0.5 * h * k1v[i] for i in range(n)]
        k2q = v2
        k2v = model.accel(t + 0.5 * h, q2, v2)
        q3 = [q[i] + 0.5 * h * k2q[i] for i in range(n)]
        v3 = [v[i] + 0.5 * h * k2v[i] for i in range(n)]
        k3q = v3
        k3v = model.accel(t + 0.5 * h, q3, v3)
        q4 = [q[i] + h * k3q[i] for i in range(n)]
        v4 = [v[i] + h * k3v[i] for i in range(n)]
        k4q = v4
        k4v = model.accel(t + h, q4, v4)
        q_new = [q[i] + (h / 6.0) * (k1q[i] + 2 * k2q[i] + 2 * k3q[i] + k4q[i])
                 for i in range(n)]
        v_new = [v[i] + (h / 6.0) * (k1v[i] + 2 * k2v[i] + 2 * k3v[i] + k4v[i])
                 for i in range(n)]
        return q_new + v_new
    if scheme == "velocity_verlet":
        # Strang splitting: exact half-step of homogeneous damping C, then
        # conservative velocity Verlet (force at old/new positions), then the
        # second damping half step.  Time-dependent external ground forcing is
        # evaluated at t and t+h respectively.
        exp_half = prep["exp_half"]
        v = mat_vec(exp_half, v)
        a0 = model.accel_conservative(t, q)
        v_half = [v[i] + 0.5 * h * a0[i] for i in range(n)]
        q_new = [q[i] + h * v_half[i] for i in range(n)]
        a1 = model.accel_conservative(t + h, q_new)
        v_new = [v_half[i] + 0.5 * h * a1[i] for i in range(n)]
        v_new = mat_vec(exp_half, v_new)
        return q_new + v_new
    if scheme == "implicit_midpoint":
        B = prep["B"]
        lhs_h = prep["lhs_h"]
        base = mat_vec(B, y)
        b_mid = model.b_vec(t + 0.5 * h)
        add = mat_vec(lhs_h, b_mid)
        return [base[i] + add[i] for i in range(2 * n)]
    raise ValueError("Unknown scheme " + scheme)


def step_generic(model, scheme, t, y, h):
    n = model.n
    if scheme == "semi_implicit_euler":
        d = model.ode(t, y)
        q_new = [y[i] + h * (y[n + i] + h * d[n + i]) for i in range(n)]
        v_new = [y[n + i] + h * d[n + i] for i in range(n)]
        return q_new + v_new
    if scheme == "rk4":
        k1 = model.ode(t, y)
        y2 = [y[i] + 0.5 * h * k1[i] for i in range(2 * n)]
        k2 = model.ode(t + 0.5 * h, y2)
        y3 = [y[i] + 0.5 * h * k2[i] for i in range(2 * n)]
        k3 = model.ode(t + 0.5 * h, y3)
        y4 = [y[i] + h * k3[i] for i in range(2 * n)]
        k4 = model.ode(t + h, y4)
        return [y[i] + (h / 6.0) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i])
                for i in range(2 * n)]
    raise ValueError("Unknown generic scheme " + scheme)


def simulate_linear(model, scheme, h, duration, y0, record=True):
    steps = int(round(duration / h))
    prep = prepare_linear_scheme(model, scheme, h)
    t = 0.0
    y = list(y0)
    times = [0.0] if record else None
    ys = [y[:]] if record else None
    for k in range(steps):
        y = step_linear(model, scheme, prep, t, y, h)
        t = (k + 1) * h
        if record:
            times.append(t)
            ys.append(y[:])
    return t, y, times, ys


def simulate_generic(model, scheme, h, duration, y0, record=True):
    steps = int(round(duration / h))
    t = 0.0
    y = list(y0)
    times = [0.0] if record else None
    ys = [y[:]] if record else None
    for k in range(steps):
        y = step_generic(model, scheme, t, y, h)
        t = (k + 1) * h
        if record:
            times.append(t)
            ys.append(y[:])
    return t, y, times, ys


# ---------------------------------------------------------------------------
# Stability limit helpers (linear stability by growth over many steps).
# ---------------------------------------------------------------------------
def linear_step_matrix(model, scheme, h, prep):
    """2n x 2n one-step amplification matrix (zero external forcing)."""
    n = model.n
    dim = 2 * n
    cols = []
    for j in range(dim):
        basis = [0.0] * dim
        basis[j] = 1.0
        cols.append(step_linear(model, scheme, prep, 0.0, basis, h))
    return [[cols[j][i] for j in range(dim)] for i in range(dim)]


def spectral_growth(model, scheme, h, steps=4000):
    """Return the larger of two seed growth factors after `steps` steps."""
    prep = prepare_linear_scheme(model, scheme, h)
    B = linear_step_matrix(model, scheme, h, prep)
    dim = 2 * model.n
    best = 0.0
    for seed in ([1.0, 0.37, -0.61, 0.83, -0.19, 0.53],
                 [0.61, -0.83, 0.19, 0.53, 1.0, -0.37]):
        v = (seed + [0.31, -0.47, 0.73, -0.11, 0.29, -0.67])[:dim]
        norm0 = math.sqrt(sum(x * x for x in v))
        v = [x / norm0 for x in v]
        max_norm = 1.0
        for _ in range(steps):
            v = mat_vec(B, v)
            norm = math.sqrt(sum(x * x for x in v))
            if not math.isfinite(norm) or norm > 1e12:
                return 1e12
            if norm > max_norm:
                max_norm = norm
        best = max(best, max_norm)
    return best


def critical_h(model, scheme, h_lo=1e-5, h_hi=1.0, steps=4000, tol=1e-4):
    """Bisection for the largest stable h (growth bounded)."""
    if scheme == "implicit_midpoint":
        return None  # A-stable for any linear system with Re(eig)<=0
    if spectral_growth(model, scheme, h_lo, steps) > 50.0:
        return 0.0
    if spectral_growth(model, scheme, h_hi, steps) <= 50.0:
        return h_hi
    lo, hi = h_lo, h_hi
    for _ in range(36):
        mid = 0.5 * (lo + hi)
        if spectral_growth(model, scheme, mid, steps) <= 50.0:
            lo = mid
        else:
            hi = mid
        if hi - lo < tol:
            break
    return lo


# ---------------------------------------------------------------------------
# Experiment 1: integrator comparison
# ---------------------------------------------------------------------------
SCHEMES = ("semi_implicit_euler", "rk4", "velocity_verlet", "implicit_midpoint")
SCHEME_SHORT = {
    "semi_implicit_euler": "SIE",
    "rk4": "RK4",
    "velocity_verlet": "Verlet",
    "implicit_midpoint": "ImplicitMid",
}


def build_1dof_model(c=None):
    c = DAMPER_C_LINEAR if c is None else c
    k = [[K_SUSP]]
    cc = [[c]]
    return LinearModel("1dof_sprung", [CORNER_MASS], k, cc)


def interp_extrema(times, vals, t_min=0.0):
    """Local extrema with parabolic sub-step interpolation.

    Returns a list of (time, value, kind) where kind is +1 for a maximum and
    -1 for a minimum.
    """
    out = []
    n = len(vals)
    h = times[1] - times[0] if n > 1 else 0.0
    for i in range(1, n - 1):
        ym, y0, yp = vals[i - 1], vals[i], vals[i + 1]
        kind = 0
        if y0 >= ym and y0 > yp:
            kind = 1
        elif y0 <= ym and y0 < yp:
            kind = -1
        if not kind or times[i] < t_min:
            continue
        denom = ym - 2.0 * y0 + yp
        if abs(denom) > 1e-18:
            delta = 0.5 * (ym - yp) / denom
            delta = min(max(delta, -0.5), 0.5)
            val = y0 - 0.25 * (ym - yp) * delta
            tt = times[i] + delta * h
        else:
            val = y0
            tt = times[i]
        out.append((tt, val, kind))
    return out


def peak_abs_interp(times, vals):
    """Max |value| with parabolic interpolation between samples."""
    best = max(abs(v) for v in vals)
    if len(vals) < 3:
        return best
    for _tt, val, _kind in interp_extrema(times, vals):
        best = max(best, abs(val))
    return best


def peak_max_interp(times, vals):
    best = max(vals)
    if len(vals) < 3:
        return best
    for _tt, val, kind in interp_extrema(times, vals):
        if kind > 0:
            best = max(best, val)
    return best


STEP_FORCE_N = 2000.0
STEP_FORCE_RISE = 0.02
STEP_HEIGHT_1DOF = STEP_FORCE_N / K_SUSP


def one_dof_step_force(t):
    # Smoothly applied 2 kN step (20 ms raised-cosine rise).
    if t <= 0.0:
        return [0.0]
    if t >= STEP_FORCE_RISE:
        return [STEP_FORCE_N]
    u = t / STEP_FORCE_RISE
    return [0.5 * STEP_FORCE_N * (1.0 - math.cos(math.pi * u))]


def one_dof_step_metrics(times, ys, model):
    n = len(ys)
    x = [y[0] for y in ys]
    v = [y[1] for y in ys]
    acc = []
    for i in range(n):
        acc.append(model.accel(times[i], [x[i]], [v[i]])[0])
    peak_accel = peak_abs_interp(times, acc)
    peak_disp = peak_max_interp(times, x)
    final = STEP_HEIGHT_1DOF
    overshoot_pct = (peak_disp - final) / final * 100.0
    threshold = 0.02 * final
    settle = 0.0
    for i in range(n - 1, -1, -1):
        if abs(x[i] - final) > threshold:
            settle = times[i]
            break
    extrema = interp_extrema(times, [xi - final for xi in x], t_min=0.05)
    pos_peaks = [(tt, val) for tt, val, kind in extrema if kind > 0 and val > 0.0]
    zeta_eff = float("nan")
    freq_eff = float("nan")
    if len(pos_peaks) >= 2:
        p1, p2 = pos_peaks[0], pos_peaks[1]
        if p1[1] > 0.0 and p2[1] > 0.0:
            r = p1[1] / p2[1]
            lnr = math.log(r)
            zeta_eff = lnr / math.sqrt(4.0 * math.pi * math.pi + lnr * lnr)
        period = p2[0] - p1[0]
        if period > 0.0:
            freq_eff = 1.0 / period
    return {
        "peak_accel": peak_accel,
        "peak_disp": peak_disp,
        "overshoot_pct": overshoot_pct,
        "settling_time_s": settle,
        "zeta_eff": zeta_eff,
        "freq_eff_hz": freq_eff,
    }


def energy_1dof_metrics(times, ys, k=K_SUSP, m=CORNER_MASS):
    e0 = 0.5 * k * ys[0][0] ** 2 + 0.5 * m * ys[0][1] ** 2
    energies = [0.5 * k * y[0] ** 2 + 0.5 * m * y[1] ** 2 for y in ys]
    max_exc = max(abs(e - e0) for e in energies) / e0
    end = abs(energies[-1] - e0) / e0
    return max_exc * 100.0, end * 100.0


def build_quarter_car_linear(c_s=None, c_t=None, k_t=None):
    k_s = K_SUSP
    c_s = DAMPER_C_LINEAR if c_s is None else c_s
    k_t = TIRE_K if k_t is None else k_t
    c_t = TIRE_C if c_t is None else c_t
    k = [[k_s, -k_s], [-k_s, k_s + k_t]]
    cc = [[c_s, -c_s], [-c_s, c_s + c_t]]
    model = LinearModel("quarter_car_linear", [CORNER_MASS, UNSPRUNG_MASS], k, cc)
    return model


def energy_linear_model_metrics(times, ys, model):
    k = model.K
    m = model.mass
    n = model.n
    def energy(y):
        eq = 0.0
        for i in range(n):
            for j in range(n):
                eq += 0.5 * k[i][j] * y[i] * y[j]
        ev = 0.0
        for i in range(n):
            ev += 0.5 * m[i] * y[n + i] * y[n + i]
        return eq + ev
    e0 = energy(ys[0])
    energies = [energy(y) for y in ys]
    max_exc = max(abs(e - e0) for e in energies) / e0
    end = abs(energies[-1] - e0) / e0
    return max_exc * 100.0, end * 100.0


def make_quarter_ground(model, ground_fn):
    """Attach a ground bump forcing function to a linear quarter-car.

    ground_fn(t) returns (g, g_dot) at the tire contact.
    Generalized force on unsprung coordinate u is k_t*g + c_t*g_dot.
    """
    def forcing(t):
        g, gd = ground_fn(t)
        return [0.0, TIRE_K * g + TIRE_C * gd]
    model.forcing_fn = forcing
    return model


def build_quarter_car_production(ground_fn):
    static_load = STATIC_CORNER_LOAD
    travel0 = STATIC_TRAVEL

    def ode(t, y):
        s, u, vs, vu = y
        g, gd = ground_fn(t)
        travel = travel0 + (u - s)
        travel = min(max(travel, -TRAVEL_LIMIT), TRAVEL_LIMIT)
        vcomp = vu - vs
        fs = corner_force_incremental(travel, vcomp, static_load)
        tire_inc = TIRE_K * (g - u) + TIRE_C * (gd - vu)
        ft = max(0.0, static_load + tire_inc) - static_load
        a_s = fs / CORNER_MASS
        a_u = (-fs + ft) / UNSPRUNG_MASS
        return [vs, vu, a_s, a_u]

    return GenericModel("quarter_car_production", 2, ode)


def quarter_car_metrics(times, ys, model, mode="step", step_height=0.04):
    n = len(ys)
    s = [y[0] for y in ys]
    u = [y[1] for y in ys]
    vs = [y[2] for y in ys]
    vu = [y[3] for y in ys]
    acc_s = []
    travel = []
    for i in range(n):
        travel_i = STATIC_TRAVEL + (u[i] - s[i])
        travel.append(travel_i - STATIC_TRAVEL)
        acc_s.append(model.accel(times[i], [s[i], u[i]], [vs[i], vu[i]])[0])
    peak_accel = peak_abs_interp(times, acc_s)
    peak_travel = peak_abs_interp(times, travel)
    if mode == "step":
        final = step_height
        peak_disp = max(s)
        overshoot = (max(s) - final) / final * 100.0 if final != 0 else 0.0
        threshold = 0.02 * abs(final)
        settle = 0.0
        for i in range(n - 1, -1, -1):
            if abs(s[i] - final) > threshold:
                settle = times[i]
                break
    else:
        peak_disp = max(abs(x) for x in s)
        overshoot = 0.0
        settle = 0.0
    return {
        "peak_sprung_accel": peak_accel,
        "peak_sprung_disp": peak_disp,
        "peak_travel": peak_travel,
        "overshoot_pct": overshoot,
        "settling_time_s": settle,
    }


def build_coupled_body_model(c=None):
    c = DAMPER_C_LINEAR if c is None else c
    corners = [
        (FRONT_ARM, -HALF_TRACK),
        (FRONT_ARM, HALF_TRACK),
        (-REAR_ARM, -HALF_TRACK),
        (-REAR_ARM, HALF_TRACK),
    ]
    a_vecs = [[1.0, x, y] for x, y in corners]
    n = 3
    k = mat_zeros(n)
    cc = mat_zeros(n)
    for a in a_vecs:
        for i in range(n):
            for j in range(n):
                k[i][j] += K_SUSP * a[i] * a[j]
                cc[i][j] += c * a[i] * a[j]
    # Anti-roll bars: front axle corners 0/1, rear 2/3; K_arb * b b^T with
    # b = a_L - a_R (gives K_arb * track^2 roll stiffness per axle).
    for (left, right, karb) in ((0, 1, ARB_FRONT), (2, 3, ARB_REAR)):
        b = [a_vecs[left][i] - a_vecs[right][i] for i in range(n)]
        for i in range(n):
            for j in range(n):
                k[i][j] += karb * b[i] * b[j]
    model = LinearModel("coupled_heave_pitch_roll", [MASS, IYY, IXX], k, cc)

    def make_forcing(ground_fn):
        def forcing(t):
            g, gd = ground_fn(t)  # lists of 4 corner ground heights/velocities
            out = [0.0, 0.0, 0.0]
            for ci, a in enumerate(a_vecs):
                f_corner = K_SUSP * g[ci] + c * gd[ci]
                for i in range(n):
                    out[i] += a[i] * f_corner
            for (left, right, karb) in ((0, 1, ARB_FRONT), (2, 3, ARB_REAR)):
                b = [a_vecs[left][i] - a_vecs[right][i] for i in range(n)]
                diff = g[left] - g[right]
                for i in range(n):
                    out[i] += karb * b[i] * diff
            return out
        return forcing

    return model, a_vecs, make_forcing


def coupled_metrics(times, ys, model=None, final_q=None):
    n = len(ys)
    z = [y[0] for y in ys]
    th = [y[1] for y in ys]
    ph = [y[2] for y in ys]
    vz = [y[3] for y in ys]
    vth = [y[4] for y in ys]
    vph = [y[5] for y in ys]
    # accelerations from model.accel at each state (forcing included)
    az = []
    for i in range(n):
        a = model.accel(times[i], [z[i], th[i], ph[i]], [vz[i], vth[i], vph[i]])
        az.append(a[0])
    peak_heave_accel = peak_abs_interp(times, az)
    peak_pitch = peak_abs_interp(times, th)
    peak_roll = peak_abs_interp(times, ph)
    peak_heave = peak_abs_interp(times, z)
    if final_q is not None:
        z_final = final_q[0]
        overshoot = ((max(z) - z_final) / z_final * 100.0) if z_final != 0.0 else 0.0
    else:
        z_final = 0.0
        overshoot = 0.0
    # Settling of heave: last time |z - z_final| exceeds 2% of the final
    # static heave (or 2% of peak heave if the final heave is tiny).
    threshold = 0.02 * (abs(z_final) if abs(z_final) > 1e-6 else peak_heave)
    settle = 0.0
    for i in range(n - 1, -1, -1):
        if abs(z[i] - z_final) > threshold:
            settle = times[i]
            break
    return {
        "peak_heave_accel": peak_heave_accel,
        "peak_heave_disp": peak_heave,
        "peak_pitch_rad": peak_pitch,
        "peak_roll_rad": peak_roll,
        "overshoot_pct": overshoot,
        "final_heave_m": z_final,
        "settling_time_s": settle,
    }


def energy_coupled_metrics(times, ys, model):
    k = model.K
    m = model.mass
    def energy(y):
        q = y[:3]
        v = y[3:]
        eq = 0.0
        for i in range(3):
            for j in range(3):
                eq += 0.5 * k[i][j] * q[i] * q[j]
        ev = 0.0
        for i in range(3):
            ev += 0.5 * m[i] * v[i] * v[i]
        return eq + ev
    e0 = energy(ys[0])
    energies = [energy(y) for y in ys]
    max_exc = max(abs(e - e0) for e in energies) / e0
    end = abs(energies[-1] - e0) / e0
    return max_exc * 100.0, end * 100.0


def experiment1(emit_rows=True):
    """Run Experiment 1 and return its result dict."""
    print("=== Experiment 1: integrator comparison ===")
    result = {
        "parameters": {
            "mass_total_kg": MASS,
            "corner_mass_kg": CORNER_MASS,
            "mass_ratio": MASS_RATIO,
            "wheel_rate_base_N_per_m": WHEEL_RATE_BASE,
            "wheel_rate_effective_N_per_m": K_SUSP,
            "damper_linear_effective_Ns_per_m": DAMPER_C_LINEAR,
            "arb_front_N_per_m": ARB_FRONT,
            "arb_rear_N_per_m": ARB_REAR,
            "tire_k_N_per_m": TIRE_K,
            "tire_c_Ns_per_m": TIRE_C,
            "unsprung_mass_kg": UNSPRUNG_MASS,
            "wheelbase_m": WHEELBASE,
            "track_m": TRACK,
            "inertia_kgm2": [IXX, IYY, IZZ],
        },
        "modes": {},
        "schemes": {},
    }

    # --- Natural frequencies and CFL/eigenfrequency margins -----------------
    wn_sprung = math.sqrt(K_SUSP / CORNER_MASS)
    zeta_sprung = DAMPER_C_LINEAR / (2.0 * math.sqrt(K_SUSP * CORNER_MASS))
    fn_sprung = wn_sprung / (2.0 * math.pi)
    # quarter-car 2-DOF undamped eigenfrequencies (sprung + unsprung)
    a_q = CORNER_MASS * UNSPRUNG_MASS
    b_q = K_SUSP * UNSPRUNG_MASS + (K_SUSP + TIRE_K) * CORNER_MASS
    c_q = K_SUSP * TIRE_K
    disc = math.sqrt(b_q * b_q - 4.0 * a_q * c_q)
    lam_low = (b_q - disc) / (2.0 * a_q)
    lam_high = (b_q + disc) / (2.0 * a_q)
    f_body_coupled = math.sqrt(lam_low) / (2.0 * math.pi)
    f_wheelhop = math.sqrt(lam_high) / (2.0 * math.pi)
    h_sprung_critical_analytic = 2.0 * (math.sqrt(1.0 + zeta_sprung ** 2) - zeta_sprung) / wn_sprung
    result["modes"] = {
        "sprung_1dof": {
            "omega_n_rad_s": wn_sprung,
            "f_n_hz": fn_sprung,
            "zeta": zeta_sprung,
            "h_critical_semi_implicit_analytic_s": h_sprung_critical_analytic,
            "h_critical_over_h_960": h_sprung_critical_analytic / INNER_STEP,
            "samples_per_period_at_1_960": 1.0 / (fn_sprung * INNER_STEP),
        },
        "quarter_car_modes": {
            "omega_body_rad_s": math.sqrt(lam_low),
            "f_body_hz": f_body_coupled,
            "omega_wheelhop_rad_s": math.sqrt(lam_high),
            "f_wheelhop_hz": f_wheelhop,
            "tire_k_N_per_m": TIRE_K,
            "unsprung_mass_kg": UNSPRUNG_MASS,
            "h_critical_undamped_2_over_omega_s": 2.0 / math.sqrt(lam_high),
            "h_critical_over_h_960": (2.0 / math.sqrt(lam_high)) / INNER_STEP,
            "samples_per_wheelhop_period_at_1_960": 1.0 / (f_wheelhop * INNER_STEP),
        },
    }
    # Tire stiffness range wheel-hop mode
    hop_range = {}
    for kt in TIRE_K_RANGE + (TIRE_K,):
        aq = CORNER_MASS * UNSPRUNG_MASS
        bq = K_SUSP * UNSPRUNG_MASS + (K_SUSP + kt) * CORNER_MASS
        cq = K_SUSP * kt
        dq = math.sqrt(bq * bq - 4.0 * aq * cq)
        lam_h = (bq + dq) / (2.0 * aq)
        om = math.sqrt(lam_h)
        hop_range[str(int(kt))] = {
            "f_hz": om / (2.0 * math.pi),
            "omega_rad_s": om,
            "h_crit_2_over_omega_s": 2.0 / om,
            "margin_at_1_960": (2.0 / om) / INNER_STEP,
        }
    result["modes"]["wheelhop_vs_tire_stiffness"] = hop_range

    # Reference values for 1-DOF step response (RK4 at 1/7680 s)
    h_ref = 1.0 / 7680.0
    m1 = build_1dof_model()
    m1_step = build_1dof_model()
    m1_step.forcing_fn = one_dof_step_force
    _, _, t_ref, y_ref = simulate_linear(m1_step, "rk4", h_ref, 2.0, [0.0, 0.0])
    ref1 = one_dof_step_metrics(t_ref, y_ref, m1_step)
    t_pk = math.pi / (wn_sprung * math.sqrt(1.0 - zeta_sprung ** 2))
    exact_overshoot = math.exp(-zeta_sprung * math.pi
                               / math.sqrt(1.0 - zeta_sprung ** 2)) * 100.0
    result["modes"]["sprung_1dof"]["exact"] = {
        "step_force_N": STEP_FORCE_N,
        "step_rise_s": STEP_FORCE_RISE,
        "static_deflection_m": STEP_HEIGHT_1DOF,
        "overshoot_pct": exact_overshoot,
        "first_peak_time_s": t_pk,
        "damped_frequency_hz": wn_sprung * math.sqrt(1.0 - zeta_sprung ** 2)
                                / (2.0 * math.pi),
        "zeta_exact": zeta_sprung,
    }

    # --- 1-DOF table at h = 1/240..1/1920 -----------------------------------
    print("--- 1-DOF sprung mass (m=608.75 kg, k=95.53 kN/m, c=9365 Ns/m) ---")
    one_dof_table = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        one_dof_table[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(m1_step, scheme, h, 2.0, [0.0, 0.0])
            met = one_dof_step_metrics(ts_, ys_, m1_step)
            met["peak_accel_error_pct"] = (met["peak_accel"] / ref1["peak_accel"] - 1.0) * 100.0
            met["overshoot_error_pct_rel"] = ((met["overshoot_pct"] / ref1["overshoot_pct"] - 1.0) * 100.0)
            met["settling_error_ms"] = (met["settling_time_s"] - ref1["settling_time_s"]) * 1000.0
            met["zeta_error_pct"] = ((met["zeta_eff"] / zeta_sprung - 1.0) * 100.0)
            damped_fn = wn_sprung * math.sqrt(1.0 - zeta_sprung ** 2) / (2.0 * math.pi)
            met["freq_error_pct"] = ((met["freq_eff_hz"] / damped_fn - 1.0) * 100.0)
            one_dof_table[key][scheme] = met
            if emit_rows:
                print("TOUR NUM exp1 model=1dof h=%s scheme=%s peak_accel_err_pct=%.4f "
                      "overshoot_pct=%.4f settle_err_ms=%.3f zeta_eff=%.5f freq_eff_hz=%.6f"
                      % (key, SCHEME_SHORT[scheme], met["peak_accel_error_pct"],
                         met["overshoot_pct"], met["settling_error_ms"],
                         met["zeta_eff"], met["freq_eff_hz"]))
    result["modes"]["sprung_1dof"]["reference"] = ref1
    result["modes"]["sprung_1dof"]["h_table"] = one_dof_table

    # Undamped energy drift over 10 s (bounded vs secular)
    print("--- 1-DOF undamped energy over 10 s ---")
    energy_table = {}
    m1u = build_1dof_model(c=0.0)
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        energy_table[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(m1u, scheme, h, 10.0, [0.05, 0.0])
            max_exc, end = energy_1dof_metrics(ts_, ys_)
            energy_table[key][scheme] = {
                "max_energy_excursion_pct": max_exc,
                "end_drift_pct": end,
            }
            if emit_rows:
                print("TOUR NUM exp1_energy model=1dof_undamped h=%s scheme=%s "
                      "max_excursion_pct=%.6e end_drift_pct=%.6e"
                      % (key, SCHEME_SHORT[scheme], max_exc, end))
    result["energy_1dof_undamped_10s"] = energy_table

    # Quarter-car undamped energy over 10 s (initial suspension displacement)
    mqu = build_quarter_car_linear(c_s=0.0, c_t=0.0)
    energy_qc = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        energy_qc[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(mqu, scheme, h, 10.0,
                                             [0.05, 0.0, 0.0, 0.0])
            max_exc, end = energy_linear_model_metrics(ts_, ys_, mqu)
            energy_qc[key][scheme] = {
                "max_energy_excursion_pct": max_exc,
                "end_drift_pct": end,
            }
            if emit_rows:
                print("TOUR NUM exp1_energy model=quarter_car_undamped h=%s scheme=%s "
                      "max_excursion_pct=%.6e end_drift_pct=%.6e"
                      % (key, SCHEME_SHORT[scheme], max_exc, end))
    result["energy_quarter_car_undamped_10s"] = energy_qc

    # --- Quarter-car linear and production nonlinear ------------------------
    print("--- Quarter-car 2-DOF (sprung + 45 kg unsprung, tire 220 kN/m) ---")
    bump_t0 = 0.05
    bump_rise = 0.02
    bump_H = 0.04
    bump_T = bump_rise

    def kerb_ground(t):
        return raised_cos_step(t, bump_t0, bump_H, bump_rise)

    mq = build_quarter_car_linear()
    make_quarter_ground(mq, kerb_ground)
    _, _, tq_ref, yq_ref = simulate_linear(mq, "rk4", h_ref, 2.0, [0.0, 0.0, 0.0, 0.0])
    refq = quarter_car_metrics(tq_ref, yq_ref, mq, mode="step", step_height=bump_H)
    qc_table = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        qc_table[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(mq, scheme, h, 2.0, [0.0, 0.0, 0.0, 0.0])
            met = quarter_car_metrics(ts_, ys_, mq, mode="step", step_height=bump_H)
            met["peak_accel_error_pct"] = (met["peak_sprung_accel"] / refq["peak_sprung_accel"] - 1.0) * 100.0
            met["peak_travel_error_pct"] = (met["peak_travel"] / refq["peak_travel"] - 1.0) * 100.0
            met["overshoot_error_pct_rel"] = ((met["overshoot_pct"] / refq["overshoot_pct"] - 1.0) * 100.0)
            met["settling_error_ms"] = (met["settling_time_s"] - refq["settling_time_s"]) * 1000.0
            qc_table[key][scheme] = met
            if emit_rows:
                print("TOUR NUM exp1 model=quarter_car_linear h=%s scheme=%s "
                      "peak_accel_err_pct=%.4f peak_travel_err_pct=%.4f "
                      "overshoot_pct=%.3f settle_err_ms=%.3f"
                      % (key, SCHEME_SHORT[scheme], met["peak_accel_error_pct"],
                         met["peak_travel_error_pct"], met["overshoot_pct"],
                         met["settling_error_ms"]))
    result["quarter_car_linear"] = {"reference": refq, "h_table": qc_table}

    # Quarter-car production nonlinear (digressive asymmetric damper + bump stop)
    mqp = build_quarter_car_production(kerb_ground)
    _, _, tqp_ref, yqp_ref = simulate_generic(mqp, "rk4", h_ref, 2.0, [0.0, 0.0, 0.0, 0.0])

    def production_qc_metrics(times, ys, model):
        # recompute true instantaneous sprung acceleration from the nonlinear law
        accs = []
        travels = []
        forces = []
        for i in range(len(ys)):
            y = ys[i]
            g, gd = kerb_ground(times[i])
            s, u, vs, vu = y
            travel = STATIC_TRAVEL + (u - s)
            vcomp = vu - vs
            fs = corner_force_incremental(travel, vcomp, STATIC_CORNER_LOAD)
            accs.append(fs / CORNER_MASS)
            travels.append(u - s)
            forces.append(fs)
        peak_accel = peak_abs_interp(times, accs)
        peak_travel = peak_abs_interp(times, travels)
        peak_force = peak_abs_interp(times, forces)
        return {
            "peak_sprung_accel": peak_accel,
            "peak_travel": peak_travel,
            "peak_susp_force": peak_force,
        }

    refqp = production_qc_metrics(tqp_ref, yqp_ref, mqp)
    qcp_table = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        qcp_table[key] = {}
        for scheme in ("semi_implicit_euler", "rk4"):
            try:
                _, _, ts_, ys_ = simulate_generic(mqp, scheme, h, 2.0, [0.0, 0.0, 0.0, 0.0])
                met = production_qc_metrics(ts_, ys_, mqp)
                met["peak_accel_error_pct"] = (met["peak_sprung_accel"] / refqp["peak_sprung_accel"] - 1.0) * 100.0
                met["peak_force_error_pct"] = (met["peak_susp_force"] / refqp["peak_susp_force"] - 1.0) * 100.0
            except (OverflowError, ValueError):
                met = {"peak_accel_error_pct": float("inf"),
                       "peak_force_error_pct": float("inf")}
            qcp_table[key][scheme] = met
            if emit_rows:
                print("TOUR NUM exp1 model=quarter_car_production h=%s scheme=%s "
                      "peak_accel_err_pct=%.4f peak_force_err_pct=%.4f"
                      % (key, SCHEME_SHORT[scheme], met["peak_accel_error_pct"],
                         met["peak_force_error_pct"]))
    result["quarter_car_production"] = {"reference": refqp, "h_table": qcp_table}

    # --- Coupled 3-DOF heave/pitch/roll rigid body --------------------------
    print("--- Coupled 3-DOF heave/pitch/roll rigid body ---")
    mb, a_vecs, make_forcing = build_coupled_body_model()
    kerb_t0 = 0.05
    kerb_rise = 0.03
    kerb_H = 0.03

    def body_ground(t):
        # front-left single-wheel step bump (30 mm rise over 30 ms)
        g, gd = raised_cos_step(t, kerb_t0, kerb_H, kerb_rise)
        return [g, 0.0, 0.0, 0.0], [gd, 0.0, 0.0, 0.0]

    mb.forcing_fn = make_forcing(body_ground)
    _, _, tb_ref, yb_ref = simulate_linear(mb, "rk4", h_ref, 2.0,
                                           [0.0] * 6)
    f_inf = mb.forcing_fn(1.0)
    q_final = mat_vec(mat_inv(mb.K), f_inf)
    refb = coupled_metrics(tb_ref, yb_ref, mb, q_final)
    body_table = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        body_table[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(mb, scheme, h, 2.0, [0.0] * 6)
            met = coupled_metrics(ts_, ys_, mb, q_final)
            met["peak_accel_error_pct"] = (met["peak_heave_accel"] / refb["peak_heave_accel"] - 1.0) * 100.0
            met["peak_pitch_error_pct"] = (met["peak_pitch_rad"] / refb["peak_pitch_rad"] - 1.0) * 100.0
            met["peak_roll_error_pct"] = (met["peak_roll_rad"] / refb["peak_roll_rad"] - 1.0) * 100.0
            met["settling_error_ms"] = (met["settling_time_s"] - refb["settling_time_s"]) * 1000.0
            met["overshoot_error_pct_rel"] = ((met["overshoot_pct"] / refb["overshoot_pct"] - 1.0) * 100.0)
            body_table[key][scheme] = met
            if emit_rows:
                print("TOUR NUM exp1 model=coupled_3dof h=%s scheme=%s "
                      "peak_accel_err_pct=%.4f peak_pitch_err_pct=%.4f peak_roll_err_pct=%.4f "
                      "settle_err_ms=%.3f"
                      % (key, SCHEME_SHORT[scheme], met["peak_accel_error_pct"],
                         met["peak_pitch_error_pct"], met["peak_roll_error_pct"],
                         met["settling_error_ms"]))
    result["coupled_3dof"] = {"reference": refb, "h_table": body_table}

    # Coupled undamped energy drift over 10 s
    print("--- Coupled 3-DOF undamped energy over 10 s ---")
    mbu, _, _ = build_coupled_body_model(c=0.0)
    mbu.forcing_fn = lambda t: [0.0, 0.0, 0.0]
    body_energy = {}
    for hz in RATES_INNER_HZ:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        body_energy[key] = {}
        for scheme in SCHEMES:
            _, _, ts_, ys_ = simulate_linear(mbu, scheme, h, 10.0,
                                             [0.03, 0.01, 0.01, 0.0, 0.0, 0.0])
            max_exc, end = energy_coupled_metrics(ts_, ys_, mbu)
            body_energy[key][scheme] = {"max_energy_excursion_pct": max_exc,
                                        "end_drift_pct": end}
            if emit_rows:
                print("TOUR NUM exp1_energy model=coupled_3dof_undamped h=%s scheme=%s "
                      "max_excursion_pct=%.6e end_drift_pct=%.6e"
                      % (key, SCHEME_SHORT[scheme], max_exc, end))
    result["energy_coupled_undamped_10s"] = body_energy

    # --- Stability limits ---------------------------------------------------
    print("--- Stability limits (max stable h, bisection) ---")
    stability = {}
    models_for_stability = {
        "1dof_sprung": m1,
        "quarter_car_2dof": mq,
        "coupled_3dof": mb,
    }
    for name, model in models_for_stability.items():
        stability[name] = {}
        for scheme in SCHEMES:
            hcrit = critical_h(model, scheme)
            stability[name][scheme] = {
                "h_critical_s": hcrit,
                "margin_at_1_960": (hcrit / INNER_STEP) if hcrit is not None else None,
                "unconditionally_stable": hcrit is None,
            }
            if emit_rows:
                print("TOUR NUM exp1_stability model=%s scheme=%s h_critical=%s margin_1_960=%s"
                      % (name, SCHEME_SHORT[scheme],
                         ("unconditional" if hcrit is None else "%.6f" % hcrit),
                         ("inf" if hcrit is None else "%.2f" % (hcrit / INNER_STEP))))
    # Unstable outer-frame-only h=1/30,1/60,1/120 for semi-implicit Euler:
    outer_only_stability = {}
    for scheme in ("semi_implicit_euler", "rk4"):
        row = {}
        for hz in RATES_OUTER_HZ:
            h = 1.0 / hz
            try:
                growth = spectral_growth(mq, scheme, h, steps=1000)
                row["1/%d" % int(hz)] = {
                    "growth_factor_1000_steps": growth,
                    "stable": growth < 50.0,
                }
            except (OverflowError, ValueError):
                row["1/%d" % int(hz)] = {"growth_factor_1000_steps": float("inf"),
                                         "stable": False}
        outer_only_stability[scheme] = row
        if emit_rows:
            for hz in RATES_OUTER_HZ:
                r = row["1/%d" % int(hz)]
                print("TOUR NUM exp1_outer_only model=quarter_car_2dof scheme=%s rate_hz=%d "
                      "stable=%s growth=%.3e"
                      % (SCHEME_SHORT[scheme], int(hz), r["stable"],
                         r["growth_factor_1000_steps"]))
    result["stability"] = stability
    for kt in TIRE_K_RANGE:
        mqk = build_quarter_car_linear(k_t=kt)
        hcrit = critical_h(mqk, "semi_implicit_euler")
        key = "quarter_car_2dof_tire_%dk" % int(kt / 1000.0)
        stability[key] = {
            "semi_implicit_euler": {
                "h_critical_s": hcrit,
                "margin_at_1_960": hcrit / INNER_STEP if hcrit is not None else None,
                "unconditionally_stable": False,
            }
        }
        if emit_rows:
            print("TOUR NUM exp1_stability model=%s scheme=SIE h_critical=%.6f margin_1_960=%.2f"
                  % (key, hcrit, hcrit / INNER_STEP))
    result["outer_only_stability"] = outer_only_stability
    result["stability_modes"] = result["modes"]

    return result


# ---------------------------------------------------------------------------
# Experiment 2: substep rate / multi-rate comparison
# ---------------------------------------------------------------------------
DOWNFORCE_AREA = 0.48
ROLLING_CRR = 0.013
BRAKE_V0 = 100.0 / 3.6
ABS_TARGET_SLIP = 0.105
ABS_SLIP_LOW = 0.075
ABS_SLIP_HIGH = 0.15
ABS_MIN_SPEED = 2.5


def brake_core_step(v, omega_f, omega_r, relax_f, relax_r, brake_on_f,
                    brake_on_r, a_prev, h, abs_due, relax_due, dt_relax,
                    use_relax, relax_mode, mu, load_transfer):
    """One inner braking substep's force/persistent-state update.

    Body speed v is supplied by the caller (predictor speed in the averaged
    outer-frame pattern, actual body speed in true substep integration).
    Returns (a_x, new persistent state, raw slip info, abs release count).
    """
    r = WHEEL_RADIUS
    inertia = WHEEL_INERTIA
    releases = 0
    if abs_due:
        for axle, (om, was) in enumerate(((omega_f, brake_on_f),
                                          (omega_r, brake_on_r))):
            raw_k = (om * r - v) / max(v, SLIP_SPEED_FLOOR)
            ab = abs(raw_k)
            if v <= ABS_MIN_SPEED:
                flag = True
            elif ab > ABS_SLIP_HIGH:
                flag = False
            elif ab < ABS_SLIP_LOW:
                flag = True
            else:
                flag = was
            if axle == 0:
                brake_on_f = flag
            else:
                brake_on_r = flag
            if was and not flag:
                releases += 1
    down = 0.5 * AIR_DENSITY * DOWNFORCE_AREA * v * v
    if load_transfer:
        nf_axle = (MASS * GRAVITY * REAR_ARM / WHEELBASE
                   - MASS * a_prev * CG_HEIGHT / WHEELBASE + 0.4 * down)
    else:
        nf_axle = MASS * GRAVITY * REAR_ARM / WHEELBASE + 0.4 * down
    nr_axle = (MASS * GRAVITY + down) - nf_axle
    nf_axle = max(0.0, nf_axle)
    nr_axle = max(0.0, nr_axle)
    nf_wheel = 0.5 * nf_axle
    nr_wheel = 0.5 * nr_axle
    raw_f = (omega_f * r - v) / max(v, SLIP_SPEED_FLOOR)
    raw_r = (omega_r * r - v) / max(v, SLIP_SPEED_FLOOR)
    raw_f = min(max(raw_f, -2.0), 2.0)
    raw_r = min(max(raw_r, -2.0), 2.0)
    if not use_relax or relax_mode == "none":
        relax_f = raw_f
        relax_r = raw_r
    elif relax_due:
        v_eff = max(v, RELAX_LOW_SPEED_FLOOR)
        tau = RELAX_LONG_M / v_eff
        alpha = (1.0 - math.exp(-dt_relax / tau)) if relax_mode == "exact" else (dt_relax / tau)
        relax_f += (raw_f - relax_f) * alpha
        relax_r += (raw_r - relax_r) * alpha
        if not math.isfinite(relax_f):
            relax_f = 0.0
        if not math.isfinite(relax_r):
            relax_r = 0.0
        relax_f = min(max(relax_f, -2.0), 2.0)
        relax_r = min(max(relax_r, -2.0), 2.0)
    grip_f = grip_at_load(nf_wheel, mu)
    grip_r = grip_at_load(nr_wheel, mu)
    k_eff_f = relax_f if (use_relax and relax_mode != "none") else raw_f
    k_eff_r = relax_r if (use_relax and relax_mode != "none") else raw_r
    shape_f = slip_shape(min(abs(k_eff_f), 2.0) / PEAK_SLIP_RATIO)
    shape_r = slip_shape(min(abs(k_eff_r), 2.0) / PEAK_SLIP_RATIO)
    fx_f_wheel = grip_f * shape_f * (1.0 if k_eff_f >= 0.0 else -1.0)
    fx_r_wheel = grip_r * shape_r * (1.0 if k_eff_r >= 0.0 else -1.0)
    fx_total = 2.0 * fx_f_wheel + 2.0 * fx_r_wheel
    drag = 0.5 * AIR_DENSITY * DRAG_CDA * v * v
    rolling = ROLLING_CRR * (MASS * GRAVITY + down)
    f_total = fx_total - drag - rolling
    a_x = f_total / MASS

    def wheel_next(omega, brake_on, tmax, grip, fx_wheel, raw_k):
        brake_dir = -1.0 if omega < -1e-6 else 1.0
        t_brake = tmax if brake_on else 0.0
        k_long = grip * 3.0 / PEAK_SLIP_RATIO
        if abs(raw_k) <= 1.05 * PEAK_SLIP_RATIO:
            slope = k_long / max(v, SLIP_SPEED_FLOOR)
        else:
            slope = 0.0
        damp = max(0.25, 1.0 + (h / inertia) * r * r * slope)
        net_torque = -fx_wheel * r - brake_dir * t_brake
        candidate = omega + (h / inertia) * net_torque / damp
        if not math.isfinite(candidate):
            candidate = 0.0
        if brake_on and (candidate * brake_dir < 0.0 or omega * candidate < 0.0):
            candidate = 0.0
        elif candidate < 0.0:
            candidate = 0.0
        return candidate

    omega_f_new = wheel_next(omega_f, brake_on_f, BRAKE_TORQUE_FRONT,
                             grip_f, fx_f_wheel, raw_f)
    omega_r_new = wheel_next(omega_r, brake_on_r, BRAKE_TORQUE_REAR,
                             grip_r, fx_r_wheel, raw_r)
    return (a_x, omega_f_new, omega_r_new, relax_f, relax_r,
            brake_on_f, brake_on_r, raw_f, raw_r, releases)


def braking_run(hz, duration=8.0, abs_hz=None, relax_hz=None, relax_mode="exact",
                mu=DRY_MU, v0=BRAKE_V0, stop_speed=0.5, use_relax=True,
                load_transfer=True, trace=False):
    """Longitudinal 100-0 braking proxy, true per-substep body integration.

    Wheel spin uses production StepWheel-style backward-Euler tire-slope
    damping; tire force uses the production SlipShape and load sensitivity;
    relaxation is exact-exponential (production) or explicit Euler.  ABS is
    a per-axle hysteresis controller at ``abs_hz`` on measured raw slip
    (window 0.075..0.15 around 0.105; below 2.5 m/s ABS holds the brakes on).
    """
    h = 1.0 / hz
    abs_hz = hz if abs_hz is None else min(abs_hz, hz)
    relax_hz = hz if relax_hz is None else min(relax_hz, hz)
    abs_every = max(1, int(round(hz / abs_hz)))
    relax_every = max(1, int(round(hz / relax_hz)))
    max_steps = int(round(duration / h))
    r = WHEEL_RADIUS
    v = v0
    x = 0.0
    omega_f = v0 / r
    omega_r = v0 / r
    relax_f = 0.0
    relax_r = 0.0
    brake_on_f = True
    brake_on_r = True
    a_prev = 0.0
    slipsum = 0.0
    max_abs_slip = 0.0
    max_decel = 0.0
    abs_releases = 0
    stopped = False
    stop_distance = None
    stop_time = None
    steps_done = 0
    trace_rows = [] if trace else None
    next_trace_t = 0.0
    for k in range(max_steps):
        t = k * h
        abs_due = (k % abs_every == 0)
        relax_due = (relax_every == 1) or (k > 0 and k % relax_every == 0)
        (a_x, omega_f, omega_r, relax_f, relax_r, brake_on_f, brake_on_r,
         raw_f, raw_r, rel) = brake_core_step(
            v, omega_f, omega_r, relax_f, relax_r, brake_on_f, brake_on_r,
            a_prev, h, abs_due, relax_due, relax_every * h, use_relax,
            relax_mode, mu, load_transfer)
        abs_releases += rel
        v_new = v + h * a_x
        if v_new <= 0.0:
            v_new = 0.0
        x_new = x + v_new * h
        max_abs_slip = max(max_abs_slip, abs(raw_f), abs(raw_r))
        slipsum += 0.5 * (abs(raw_f) + abs(raw_r)) * h
        max_decel = max(max_decel, -a_x)
        steps_done = k + 1
        v, x = v_new, x_new
        a_prev = a_x
        if trace and t >= next_trace_t:
            trace_rows.append({
                "t": round(t, 5), "v": round(v, 4), "x": round(x, 4),
                "omega_f": round(omega_f, 3), "omega_r": round(omega_r, 3),
                "relax_f": round(relax_f, 4), "relax_r": round(relax_r, 4),
                "brake_f": brake_on_f, "brake_r": brake_on_r,
                "ax": round(a_x, 3),
            })
            next_trace_t += 0.1
        if v <= stop_speed:
            decel = max(-a_x, 0.05)
            stop_distance = x + v * v / (2.0 * decel)
            stop_time = (k + 1) * h + v / decel
            stopped = True
            break
    if not stopped:
        stop_distance = x
        stop_time = duration
    out = {
        "stopping_distance_m": stop_distance,
        "stopping_time_s": stop_time,
        "final_speed_mps": v,
        "final_omega_front": omega_f,
        "final_omega_rear": omega_r,
        "mean_abs_slip": slipsum / max(stop_time or duration, 1e-9),
        "max_abs_slip": max_abs_slip,
        "abs_releases": abs_releases,
        "peak_decel_mps2": max_decel,
        "stopped": stopped,
        "dynamics_hz": hz,
        "abs_hz_effective": hz / abs_every,
        "relax_hz_effective": hz / relax_every,
        "relax_mode": relax_mode if use_relax else "none",
        "steps": steps_done,
    }
    if trace:
        out["trace"] = trace_rows
    return out


def braking_run_averaged_outer(outer_hz, inner_hz=960.0, abs_hz=None,
                               relax_hz=None, relax_mode="exact", duration=8.0,
                               mu=DRY_MU, v0=BRAKE_V0, stop_speed=0.5,
                               use_relax=True, load_transfer=True):
    """Current-pattern braking: predictor integrates inner substeps and
    accumulates the outer-frame average acceleration; the actual body (v,x)
    is advanced once per outer frame with that average (semi-implicit Euler).
    Persistent wheel/relax/ABS state comes from the predictor output.
    """
    h = 1.0 / inner_hz
    outer_dt = 1.0 / outer_hz
    n_sub = max(1, int(round(outer_dt / h)))
    h = outer_dt / n_sub
    abs_hz = inner_hz if abs_hz is None else min(abs_hz, inner_hz)
    relax_hz = inner_hz if relax_hz is None else min(relax_hz, inner_hz)
    abs_every = max(1, int(round(inner_hz / abs_hz)))
    relax_every = max(1, int(round(inner_hz / relax_hz)))
    r = WHEEL_RADIUS
    v = v0
    x = 0.0
    omega_f = v0 / r
    omega_r = v0 / r
    relax_f = 0.0
    relax_r = 0.0
    brake_on_f = True
    brake_on_r = True
    a_prev = 0.0
    slipsum = 0.0
    max_abs_slip = 0.0
    max_decel = 0.0
    abs_releases = 0
    max_frames = int(math.ceil(duration / outer_dt))
    stopped = False
    stop_distance = None
    stop_time = None
    frames_done = 0
    for frame in range(max_frames):
        vp = v
        xp = x
        a_avg = 0.0
        for j in range(n_sub):
            k = frame * n_sub + j
            abs_due = (k % abs_every == 0)
            relax_due = (relax_every == 1) or (k > 0 and k % relax_every == 0)
            (a_x, omega_f, omega_r, relax_f, relax_r, brake_on_f, brake_on_r,
             raw_f, raw_r, rel) = brake_core_step(
                vp, omega_f, omega_r, relax_f, relax_r, brake_on_f,
                brake_on_r, a_prev, h, abs_due, relax_due, relax_every * h,
                use_relax, relax_mode, mu, load_transfer)
            abs_releases += rel
            a_avg += a_x / n_sub
            a_prev = a_x
            max_abs_slip = max(max_abs_slip, abs(raw_f), abs(raw_r))
            slipsum += 0.5 * (abs(raw_f) + abs(raw_r)) * h
            max_decel = max(max_decel, -a_x)
            if j < n_sub - 1:
                vp += a_x * h
                xp += vp * h
        v_new = v + a_avg * outer_dt
        if v_new <= 0.0:
            v_new = 0.0
        x_new = x + v_new * outer_dt
        frames_done = frame + 1
        v, x = v_new, x_new
        if v <= stop_speed:
            decel = max(-a_avg, 0.05)
            stop_distance = x + v * v / (2.0 * decel)
            stop_time = (frame + 1) * outer_dt + v / decel
            stopped = True
            break
    if not stopped:
        stop_distance = x
        stop_time = duration
    return {
        "stopping_distance_m": stop_distance,
        "stopping_time_s": stop_time,
        "mean_abs_slip": slipsum / max(stop_time or duration, 1e-9),
        "max_abs_slip": max_abs_slip,
        "abs_releases": abs_releases,
        "peak_decel_mps2": max_decel,
        "stopped": stopped,
        "outer_hz": outer_hz,
        "inner_hz": inner_hz,
        "substeps_per_frame": n_sub,
        "abs_hz_effective": inner_hz / abs_every,
        "relax_hz_effective": inner_hz / relax_every,
        "relax_mode": relax_mode if use_relax else "none",
        "frames": frames_done,
    }


# ---------------------------------------------------------------------------
# Yaw response proxy (2-DOF bicycle with production SlipShape lateral law)
# ---------------------------------------------------------------------------
YAW_STEER_RAD = 0.035      # 2.0 deg step
YAW_START_S = 0.10
YAW_RISE_S = 0.02


def yaw_core_step(vy, r_yaw, vx, steer, relax_f, relax_r, h, relax_due,
                  dt_relax, use_relax=True, relax_mode="exact"):
    """One inner yaw substep: returns force accelerations and new relax."""
    speed_denom = max(vx, 1.0)
    alpha_f_raw = math.atan((vy + FRONT_ARM * r_yaw) / speed_denom) - steer
    alpha_r_raw = math.atan((vy - REAR_ARM * r_yaw) / speed_denom)
    alpha_f_raw = min(max(alpha_f_raw, -1.4), 1.4)
    alpha_r_raw = min(max(alpha_r_raw, -1.4), 1.4)
    if not use_relax or relax_mode == "none":
        relax_f, relax_r = alpha_f_raw, alpha_r_raw
    elif relax_due:
        tau = RELAX_LAT_M / max(vx, RELAX_LOW_SPEED_FLOOR)
        alpha = (1.0 - math.exp(-dt_relax / tau)) if relax_mode == "exact" else (dt_relax / tau)
        relax_f += (alpha_f_raw - relax_f) * alpha
        relax_r += (alpha_r_raw - relax_r) * alpha
        relax_f = min(max(relax_f, -1.4), 1.4)
        relax_r = min(max(relax_r, -1.4), 1.4)
    af_eff = relax_f if (use_relax and relax_mode != "none") else alpha_f_raw
    ar_eff = relax_r if (use_relax and relax_mode != "none") else alpha_r_raw
    fz_f = MASS * GRAVITY * REAR_ARM / WHEELBASE
    fz_r = MASS * GRAVITY * FRONT_ARM / WHEELBASE
    grip_f = 2.0 * grip_at_load(0.5 * fz_f, DRY_MU)
    grip_r = 2.0 * grip_at_load(0.5 * fz_r, DRY_MU)
    shape_f = slip_shape(min(abs(af_eff), 1.4) / PEAK_SLIP_ANGLE)
    shape_r = slip_shape(min(abs(ar_eff), 1.4) / PEAK_SLIP_ANGLE)
    fy_f = -grip_f * shape_f * (1.0 if af_eff >= 0.0 else -1.0)
    fy_r = -grip_r * shape_r * (1.0 if ar_eff >= 0.0 else -1.0)
    cosd = math.cos(steer)
    fy_total = fy_f * cosd + fy_r
    mz = FRONT_ARM * fy_f * cosd - REAR_ARM * fy_r
    return (fy_total / MASS, mz / IZZ, relax_f, relax_r, fy_total)


def yaw_metrics(times, r_list, vy_list, vx):
    peak_yaw = peak_abs_interp(times, r_list)
    peak_sideslip = peak_abs_interp(times, [math.atan(v / vx) for v in vy_list]) * 180.0 / math.pi
    # final steady yaw rate = mean over last 0.2 s
    n = len(times)
    tail = [i for i in range(n) if times[i] >= times[-1] - 0.2]
    final_yaw = sum(r_list[i] for i in tail) / max(len(tail), 1)
    rise_time = float("nan")
    if abs(final_yaw) > 1e-9:
        target = 0.9 * abs(final_yaw)
        for i in range(n):
            if abs(r_list[i]) >= target:
                # linear interpolation between samples
                if i == 0:
                    rise_time = times[i]
                else:
                    y0 = abs(r_list[i - 1])
                    y1 = abs(r_list[i])
                    frac = (target - y0) / (y1 - y0) if y1 != y0 else 0.0
                    rise_time = times[i - 1] + frac * (times[i] - times[i - 1])
                break
    overshoot = ((peak_yaw - abs(final_yaw)) / abs(final_yaw) * 100.0) if abs(final_yaw) > 1e-9 else 0.0
    return {
        "peak_yaw_rate_rad_s": peak_yaw,
        "final_yaw_rate_rad_s": final_yaw,
        "peak_yaw_rate_dps": peak_yaw * 180.0 / math.pi,
        "yaw_rise_time_90_s": rise_time,
        "yaw_overshoot_pct": overshoot,
        "peak_sideslip_deg": peak_sideslip,
    }


def yaw_run(hz, duration=3.0, relax_hz=None, use_relax=True,
            relax_mode="exact", steer_rad=YAW_STEER_RAD, vx=BRAKE_V0):
    """True per-substep 2-DOF yaw step-steer proxy."""
    h = 1.0 / hz
    relax_hz = hz if relax_hz is None else min(relax_hz, hz)
    relax_every = max(1, int(round(hz / relax_hz)))
    steps = int(round(duration / h))
    vy = 0.0
    r_yaw = 0.0
    relax_f = 0.0
    relax_r = 0.0
    times, rs, vys = [0.0], [0.0], [0.0]
    for k in range(steps):
        t = k * h
        steer, _ = raised_cos_step(t, YAW_START_S, steer_rad, YAW_RISE_S)
        relax_due = (relax_every == 1) or (k > 0 and k % relax_every == 0)
        ay_force, ar_force, relax_f, relax_r, _ = yaw_core_step(
            vy, r_yaw, vx, steer, relax_f, relax_r, h, relax_due,
            relax_every * h, use_relax, relax_mode)
        vy_new = vy + h * (ay_force - vx * r_yaw)
        r_new = r_yaw + h * ar_force
        vy, r_yaw = vy_new, r_new
        times.append((k + 1) * h)
        rs.append(r_yaw)
        vys.append(vy)
    met = yaw_metrics(times, rs, vys, vx)
    met.update({
        "dynamics_hz": hz,
        "relax_hz_effective": hz / relax_every,
        "relax_mode": relax_mode if use_relax else "none",
        "vx_mps": vx,
        "steer_rad": steer_rad,
    })
    return met


def yaw_run_averaged_outer(outer_hz, inner_hz=960.0, relax_hz=None,
                           use_relax=True, relax_mode="exact", duration=3.0,
                           steer_rad=YAW_STEER_RAD, vx=BRAKE_V0):
    """Current-pattern yaw: predictor substeps, averaged force/torque applied
    to the actual body once per outer frame."""
    h = 1.0 / inner_hz
    outer_dt = 1.0 / outer_hz
    n_sub = max(1, int(round(outer_dt / h)))
    outer_dt = n_sub * h
    relax_hz = inner_hz if relax_hz is None else min(relax_hz, inner_hz)
    relax_every = max(1, int(round(inner_hz / relax_hz)))
    max_frames = int(math.ceil(duration / outer_dt))
    vy_body = 0.0
    r_body = 0.0
    relax_f = 0.0
    relax_r = 0.0
    times, rs, vys = [0.0], [0.0], [0.0]
    for frame in range(max_frames):
        vy_p = vy_body
        r_p = r_body
        ay_avg = 0.0
        ar_avg = 0.0
        for j in range(n_sub):
            k = frame * n_sub + j
            t = k * h
            steer, _ = raised_cos_step(t, YAW_START_S, steer_rad, YAW_RISE_S)
            relax_due = (relax_every == 1) or (k > 0 and k % relax_every == 0)
            ay_force, ar_force, relax_f, relax_r, _ = yaw_core_step(
                vy_p, r_p, vx, steer, relax_f, relax_r, h, relax_due,
                relax_every * h, use_relax, relax_mode)
            ay_avg += ay_force / n_sub
            ar_avg += ar_force / n_sub
            if j < n_sub - 1:
                vy_p += h * (ay_force - vx * r_p)
                r_p += h * ar_force
        vy_body += outer_dt * (ay_avg - vx * r_body)
        r_body += outer_dt * ar_avg
        times.append((frame + 1) * outer_dt)
        rs.append(r_body)
        vys.append(vy_body)
    met = yaw_metrics(times, rs, vys, vx)
    met.update({
        "outer_hz": outer_hz,
        "inner_hz": inner_hz,
        "substeps_per_frame": n_sub,
        "relax_hz_effective": inner_hz / relax_every,
        "relax_mode": relax_mode if use_relax else "none",
        "frames": max_frames,
    })
    return met


def simulate_averaged_accel(accel_fn, n, outer_hz, inner_hz, duration, y0):
    """Generic current-pattern outer-frame averaged force application.

    accel_fn(t, y) -> n accelerations for y = [q..., v...].  The predictor
    copies the body state at frame start, runs N inner semi-implicit Euler
    substeps sampling acceleration at each substep, and accumulates the mean.
    The body is advanced once per outer frame with that mean acceleration
    (semi-implicit Euler).  Returns times, body states and applied mean
    accelerations at outer-frame boundaries.
    """
    h = 1.0 / inner_hz
    outer_dt = 1.0 / outer_hz
    n_sub = max(1, int(round(outer_dt / h)))
    outer_dt = n_sub * h
    frames = int(math.ceil(duration / outer_dt))
    yb = list(y0)
    times = [0.0]
    ys = [yb[:]]
    applied_acc = [[0.0] * n]
    for frame in range(frames):
        yp = yb[:]
        acc_avg = [0.0] * n
        for j in range(n_sub):
            k = frame * n_sub + j
            t = k * h
            a = accel_fn(t, yp)
            for i in range(n):
                acc_avg[i] += a[i] / n_sub
            if j < n_sub - 1:
                for i in range(n):
                    v_new = yp[n + i] + h * a[i]
                    yp[i] = yp[i] + h * v_new
                    yp[n + i] = v_new
        y_new = yb[:]
        for i in range(n):
            v_new = yb[n + i] + outer_dt * acc_avg[i]
            y_new[i] = yb[i] + outer_dt * v_new
            y_new[n + i] = v_new
        yb = y_new
        times.append((frame + 1) * outer_dt)
        ys.append(yb[:])
        applied_acc.append(acc_avg)
    return times, ys, applied_acc


def relaxation_stability_table():
    """Explicit-Euler stability and exact-exponential timing error."""
    rows = {}
    for name, length in (("longitudinal", RELAX_LONG_M), ("lateral", RELAX_LAT_M)):
        rows[name] = {"length_m": length,
                      "cases": {}}
        for label, speed in (("100_kph", BRAKE_V0),
                             ("300_kph", 300.0 / 3.6),
                             ("low_speed_floor_3mps", RELAX_LOW_SPEED_FLOOR)):
            v_eff = max(speed, RELAX_LOW_SPEED_FLOOR)
            lam = v_eff / length
            tau = 1.0 / lam
            hcrit = 2.0 / lam
            fcrit = lam / 2.0
            rates = {}
            for hz in RATES_HZ:
                h = 1.0 / hz
                lamh = lam * h
                rates["%d" % int(hz)] = {
                    "lambda_h": lamh,
                    "explicit_euler_stable": lamh < 2.0,
                    "exact_step_decay_factor": math.exp(-lamh),
                    "explicit_euler_factor": abs(1.0 - lamh),
                }
            rows[name]["cases"][label] = {
                "speed_mps": speed,
                "lambda_per_s": lam,
                "tau_s": tau,
                "explicit_h_critical_s": hcrit,
                "explicit_f_critical_hz": fcrit,
                "explicit_margin_at_960": hcrit / INNER_STEP,
                "rates": rates,
            }
    # Timing error of exact-exponential relaxation driven by a linear slip ramp
    # 0 -> 0.10 over 0.04 s and held, sampled with zero-order hold at each rate
    # (100 km/h).  This isolates the rate dependence of a slow relaxation
    # update when the target slip changes between ticks.
    step_rows = {}
    ramp_T = 0.04
    ramp_target = 0.10
    t_end = 0.1
    for name, length in (("longitudinal", RELAX_LONG_M), ("lateral", RELAX_LAT_M)):
        v_eff = BRAKE_V0
        tau = length / v_eff
        a = ramp_target / ramp_T
        y_T = a * (ramp_T - tau * (1.0 - math.exp(-ramp_T / tau)))
        cont = ramp_target + (y_T - ramp_target) * math.exp(-(t_end - ramp_T) / tau)
        step_rows[name] = {"tau_s": tau, "t_end_s": t_end,
                           "ramp_T_s": ramp_T, "continuous_value": cont,
                           "rates": {}}
        for hz in RATES_HZ:
            dt = 1.0 / hz
            n = int(round(t_end / dt))
            rel = 0.0
            alpha = 1.0 - math.exp(-dt / tau)
            for i in range(n):
                t = i * dt
                target = min(a * t, ramp_target)
                rel += (target - rel) * alpha
            step_rows[name]["rates"]["%d" % int(hz)] = {
                "fraction": rel,
                "error_pct": (rel / cont - 1.0) * 100.0,
            }
    return rows, step_rows


def experiment2(emit_rows=True):
    print("=== Experiment 2: substep rate / multi-rate comparison ===")
    result = {}
    # --- A. Bump peak response: production nonlinear 2-DOF quarter-car -----
    bump_t0 = 0.05
    kerb_T = 0.30 / 30.0   # 0.30 m kerb at 30 m/s = 10 ms
    kerb_H = 0.05
    def kerb_ground(t):
        return raised_cos_hump(t, bump_t0, kerb_T, kerb_H)

    mqp = build_quarter_car_production(kerb_ground)
    h_ref = 1.0 / 7680.0
    _, _, tr, yr = simulate_generic(mqp, "rk4", h_ref, 1.5, [0.0, 0.0, 0.0, 0.0])

    def prod_metrics(times, ys):
        accs, travels, forces = [], [], []
        for i, y in enumerate(ys):
            g, gd = kerb_ground(times[i])
            s, u, vs, vu = y
            travel = STATIC_TRAVEL + (u - s)
            vcomp = vu - vs
            fs = corner_force_incremental(travel, vcomp, STATIC_CORNER_LOAD)
            accs.append(fs / CORNER_MASS)
            travels.append(u - s)
            forces.append(fs)
        return {
            "peak_sprung_accel": peak_abs_interp(times, accs),
            "peak_travel": peak_abs_interp(times, travels),
            "peak_susp_force": peak_abs_interp(times, forces),
        }

    ref_bump = prod_metrics(tr, yr)
    bump_table = {"reference": ref_bump, "monolithic": {}}
    print("--- Bump peak (5 cm kerb, 0.30 m at 30 m/s = 10 ms; production 2-DOF) ---")
    bump_rates = (240.0, 480.0, 960.0, 1920.0, 3840.0, 7680.0)
    for hz in bump_rates:
        h = 1.0 / hz
        key = "1/%d" % int(hz)
        bump_table["monolithic"][key] = {}
        for scheme in ("semi_implicit_euler", "rk4"):
            _, _, ts_, ys_ = simulate_generic(mqp, scheme, h, 1.5, [0.0, 0.0, 0.0, 0.0])
            met = prod_metrics(ts_, ys_)
            met["peak_accel_error_pct"] = (met["peak_sprung_accel"] / ref_bump["peak_sprung_accel"] - 1.0) * 100.0
            met["peak_travel_error_pct"] = (met["peak_travel"] / ref_bump["peak_travel"] - 1.0) * 100.0
            bump_table["monolithic"][key][scheme] = met
            if emit_rows:
                print("TOUR NUM exp2_bump h=%s scheme=%s peak_accel_err_pct=%.4f "
                      "peak_travel_err_pct=%.4f peak_accel=%.3f peak_travel=%.4f"
                      % (key, SCHEME_SHORT[scheme], met["peak_accel_error_pct"],
                         met["peak_travel_error_pct"], met["peak_sprung_accel"],
                         met["peak_travel"]))
    # Substep equivalence: outer 30/60/120/240 with 32/16/8/4 substeps of
    # 1/960 s and per-substep body integration gives the same inner-step
    # trajectory as the monolithic 1/960 s run (verified bit-exactly in exp5).
    substep_equiv = {}
    for outer_hz in RATES_OUTER_HZ:
        n_sub = int(round(960.0 / outer_hz))
        substep_equiv["%d" % int(outer_hz)] = {
            "substeps": n_sub,
            "inner_h_s": (1.0 / outer_hz) / n_sub,
            "peak_accel_error_pct_vs_ref": bump_table["monolithic"]["1/960"]
                ["semi_implicit_euler"]["peak_accel_error_pct"],
            "peak_accel": bump_table["monolithic"]["1/960"]
                ["semi_implicit_euler"]["peak_sprung_accel"],
            "per_substep_body_integration": True,
        }
    bump_table["outer_with_substeps_960"] = substep_equiv
    result["bump_peak"] = bump_table
    # Minimum rate for <1% bump peak, per integrator
    min_rate_bump = {}
    for scheme in ("semi_implicit_euler", "rk4"):
        found = None
        for hz in bump_rates:
            err = bump_table["monolithic"]["1/%d" % int(hz)][scheme]["peak_accel_error_pct"]
            if abs(err) < 1.0:
                found = hz
                break
        min_rate_bump[scheme] = found
    result["bump_min_inner_rate_hz_for_1pct"] = min_rate_bump

    # --- B. Braking proxy ---------------------------------------------------
    print("--- Braking proxy (100-0 km/h, 4 wheels, production SlipShape/loads) ---")
    ref_brake = braking_run(7680.0, abs_hz=960.0, relax_hz=7680.0, relax_mode="exact")
    result["braking_proxy"] = {
        "reference": ref_brake,
        "model_assumptions": {
            "mass_kg": MASS,
            "wheel_inertia_kgm2": WHEEL_INERTIA,
            "brake_torque_front_rear_Nm_per_wheel": [BRAKE_TORQUE_FRONT, BRAKE_TORQUE_REAR],
            "mu_dry": DRY_MU,
            "cg_height_m": CG_HEIGHT,
            "drag_CdA": DRAG_CDA,
            "downforce_area": DOWNFORCE_AREA,
            "rolling_Crr": ROLLING_CRR,
            "abs_window": [ABS_SLIP_LOW, ABS_SLIP_HIGH],
            "abs_min_speed": ABS_MIN_SPEED,
            "relax_long_m": RELAX_LONG_M,
            "relax_speed_floor_mps": RELAX_LOW_SPEED_FLOOR,
        },
        "monolithic": {},
        "integration_sweep_abs960": {},
        "abs_rate_sweep": {},
        "relax_rate_sweep": {},
    }
    if emit_rows:
        print("TOUR NUM exp2_brake reference h=1/7680 abs_hz=960 relax_hz=7680 "
              "stop_m=%.4f stop_s=%.4f mean_slip=%.4f max_slip=%.4f abs_releases=%d"
              % (ref_brake["stopping_distance_m"], ref_brake["stopping_time_s"],
                 ref_brake["mean_abs_slip"], ref_brake["max_abs_slip"],
                 ref_brake["abs_releases"]))
    for hz in RATES_INNER_HZ:
        key = "1/%d" % int(hz)
        r = braking_run(hz)
        r["stop_error_pct"] = (r["stopping_distance_m"] / ref_brake["stopping_distance_m"] - 1.0) * 100.0
        result["braking_proxy"]["monolithic"][key] = r
        if emit_rows:
            print("TOUR NUM exp2_brake mode=monolithic h=%s stop_m=%.4f err_pct=%.4f "
                  "mean_slip=%.4f max_slip=%.4f abs_releases=%d"
                  % (key, r["stopping_distance_m"], r["stop_error_pct"],
                     r["mean_abs_slip"], r["max_abs_slip"], r["abs_releases"]))
    # Integration sweep with ABS fixed at 960 Hz (isolates integration +
    # relaxation-at-dynamics-rate effects from controller rate).
    for hz in RATES_INNER_HZ:
        key = "1/%d" % int(hz)
        r = braking_run(hz, abs_hz=960.0, relax_hz=hz, relax_mode="exact")
        r["stop_error_pct"] = (r["stopping_distance_m"] / ref_brake["stopping_distance_m"] - 1.0) * 100.0
        result["braking_proxy"]["integration_sweep_abs960"][key] = r
        if emit_rows:
            print("TOUR NUM exp2_brake mode=integration_abs960 h=%s stop_m=%.4f err_pct=%.4f"
                  % (key, r["stopping_distance_m"], r["stop_error_pct"]))
    # ABS/brake controller rate sweep with contact/wheel/relax dynamics at 960 Hz
    for abs_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        key = "%d" % int(abs_hz)
        r = braking_run(960.0, abs_hz=abs_hz, relax_hz=960.0, relax_mode="exact")
        r["stop_error_pct"] = (r["stopping_distance_m"] / ref_brake["stopping_distance_m"] - 1.0) * 100.0
        result["braking_proxy"]["abs_rate_sweep"][key] = r
        if emit_rows:
            print("TOUR NUM exp2_abs_rate dynamics_hz=960 abs_hz=%s stop_m=%.4f err_pct=%.4f "
                  "mean_slip=%.4f max_slip=%.4f abs_releases=%d"
                  % (key, r["stopping_distance_m"], r["stop_error_pct"],
                     r["mean_abs_slip"], r["max_abs_slip"], r["abs_releases"]))
    # Relaxation update rate sweep (contact/wheel/ABS at 960 Hz)
    for relax_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        key = "%d" % int(relax_hz)
        r = braking_run(960.0, abs_hz=960.0, relax_hz=relax_hz, relax_mode="exact")
        r["stop_error_pct"] = (r["stopping_distance_m"] / ref_brake["stopping_distance_m"] - 1.0) * 100.0
        result["braking_proxy"]["relax_rate_sweep"][key] = r
        if emit_rows:
            print("TOUR NUM exp2_relax_rate relax_hz=%s stop_m=%.4f err_pct=%.4f"
                  % (key, r["stopping_distance_m"], r["stop_error_pct"]))

    # Explicit vs exact relaxation stability table
    relax_stab, relax_step = relaxation_stability_table()
    result["relaxation_stability"] = relax_stab
    result["relaxation_step_error_exact_exponential"] = relax_step
    if emit_rows:
        for name in ("longitudinal", "lateral"):
            for label in ("100_kph", "300_kph", "low_speed_floor_3mps"):
                c = relax_stab[name]["cases"][label]
                print("TOUR NUM exp2_relax_stability kind=%s speed=%s lambda=%.2f "
                      "explicit_f_crit_hz=%.2f explicit_margin_at_960=%.3f "
                      "explicit_stable_at_960=%s"
                      % (name, label, c["lambda_per_s"], c["explicit_f_critical_hz"],
                         c["explicit_margin_at_960"],
                         c["rates"]["960"]["explicit_euler_stable"]))
            for rate, row in relax_step[name]["rates"].items():
                print("TOUR NUM exp2_relax_exact_error kind=%s rate_hz=%s error_pct=%.5f"
                      % (name, rate, row["error_pct"]))

    # Lateral tire relaxation update rate on the yaw step-steer proxy
    yaw_base = yaw_run(960.0, duration=3.0, relax_hz=960.0, use_relax=True,
                       relax_mode="exact")
    yaw_relax_sweep = {}
    for relax_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        key = "%d" % int(relax_hz)
        r = yaw_run(960.0, duration=3.0, relax_hz=relax_hz, use_relax=True,
                    relax_mode="exact")
        r["peak_yaw_error_pct"] = (
            r["peak_yaw_rate_rad_s"] / yaw_base["peak_yaw_rate_rad_s"] - 1.0) * 100.0
        r["rise_time_error_ms"] = (
            r["yaw_rise_time_90_s"] - yaw_base["yaw_rise_time_90_s"]) * 1000.0
        r["peak_sideslip_error_pct"] = (
            r["peak_sideslip_deg"] / yaw_base["peak_sideslip_deg"] - 1.0) * 100.0
        yaw_relax_sweep[key] = r
        if emit_rows:
            print("TOUR NUM exp2_yaw_relax relax_hz=%s peak_yaw_err_pct=%.4f "
                  "rise_err_ms=%.3f sideslip_err_pct=%.4f"
                  % (key, r["peak_yaw_error_pct"], r["rise_time_error_ms"],
                     r["peak_sideslip_error_pct"]))
    result["yaw_relax_rate_sweep"] = yaw_relax_sweep

    # --- C. Multi-rate scheme comparison ------------------------------------
    print("--- Multi-rate schemes (bump peak + braking proxy + cost proxy) ---")
    schemes = [
        ("mono_240", 240.0, 240.0, 240.0, 0.0),
        ("mono_480", 480.0, 480.0, 480.0, 0.0),
        ("mono_960", 960.0, 960.0, 960.0, 0.0),
        ("mono_1920", 1920.0, 1920.0, 1920.0, 0.0),
        ("outer30_sub960", 960.0, 960.0, 960.0, 960.0),
        ("outer60_sub960", 960.0, 960.0, 960.0, 960.0),
        ("outer120_sub960", 960.0, 960.0, 960.0, 960.0),
        ("outer240_sub960", 960.0, 960.0, 960.0, 960.0),
        ("fast960_abs120_drive60", 960.0, 120.0, 960.0, 60.0),
        ("fast960_abs60_drive60", 960.0, 60.0, 960.0, 60.0),
        ("fast960_abs30_drive60", 960.0, 30.0, 960.0, 60.0),
        ("fast1920_abs120_drive60", 1920.0, 120.0, 1920.0, 60.0),
        ("fast1920_abs240_drive120", 1920.0, 240.0, 1920.0, 120.0),
        ("fast960_abs240_relax120", 960.0, 240.0, 120.0, 120.0),
    ]
    multi_table = {}
    for name, contact_hz, abs_hz, relax_hz, drive_hz in schemes:
        # Bump error from monolithic contact-rate row (per-substep body).
        bump_key = "1/%d" % int(contact_hz)
        bump_err = bump_table["monolithic"][bump_key]["semi_implicit_euler"]["peak_accel_error_pct"]
        rec = braking_run(contact_hz, abs_hz=abs_hz, relax_hz=relax_hz, relax_mode="exact")
        rec["stop_error_pct"] = (rec["stopping_distance_m"] / ref_brake["stopping_distance_m"] - 1.0) * 100.0
        # CPU cost proxy: main force evaluations per wheel per simulated second.
        contact_evals = contact_hz
        wheel_evals = contact_hz
        abs_evals = rec["abs_hz_effective"]
        drive_evals = drive_hz / 4.0  # vehicle-level controller shared by 4 wheels
        total_evals = contact_evals + wheel_evals + abs_evals + drive_evals
        rec.update({
            "scheme": name,
            "contact_hz": contact_hz,
            "abs_hz_requested": abs_hz,
            "relax_hz_requested": relax_hz,
            "drivetrain_hz": drive_hz,
            "bump_peak_error_pct": bump_err,
            "contact_force_evals_per_wheel_s": contact_evals,
            "wheel_spin_evals_per_wheel_s": wheel_evals,
            "abs_evals_per_wheel_s": abs_evals,
            "drivetrain_evals_per_wheel_s": drive_evals,
            "total_force_evals_per_wheel_s": total_evals,
        })
        multi_table[name] = rec
        if emit_rows:
            print("TOUR NUM exp2_multirate scheme=%s contact_hz=%.0f abs_hz=%.0f "
                  "relax_hz=%.0f drive_hz=%.0f bump_err_pct=%.4f stop_err_pct=%.4f "
                  "evals_per_wheel_s=%.1f"
                  % (name, contact_hz, rec["abs_hz_effective"], rec["relax_hz_effective"],
                     drive_hz, bump_err, rec["stop_error_pct"], total_evals))
    result["multirate_schemes"] = multi_table

    # Minimum inner rate for braking tolerance (<0.5% stopping distance proxy)
    min_rate_brake = None
    for hz in (240.0, 480.0, 960.0, 1920.0):
        r = result["braking_proxy"]["integration_sweep_abs960"]["1/%d" % int(hz)]
        if abs(r["stop_error_pct"]) < 0.5:
            min_rate_brake = hz
            break
    result["braking_min_inner_rate_hz_for_0p5pct"] = min_rate_brake
    result["minimum_inner_rate"] = {
        "bump_peak_lt_1pct_hz": min_rate_bump,
        "stopping_distance_lt_0p5pct_hz": min_rate_brake,
    }
    return result


def experiment3(emit_rows=True):
    print("=== Experiment 3: contact/kerb spatial sampling and tunneling ===")
    v = 300.0 / 3.6
    r = WHEEL_RADIUS
    # Contact patch chord from static tire deflection delta = N / k_t.
    def patch_length(load, k_t):
        delta = load / k_t
        val = 2.0 * r * delta - delta * delta
        return 2.0 * math.sqrt(max(val, 0.0)), delta

    lcp_f, defl_f = patch_length(STATIC_FRONT_CORNER, TIRE_K)
    lcp_r, defl_r = patch_length(STATIC_REAR_CORNER, TIRE_K)
    lcp = 0.5 * (lcp_f + lcp_r)
    footprint = {
        "tire_radius_m": r,
        "tire_k_N_per_m": TIRE_K,
        "static_front_corner_load_N": STATIC_FRONT_CORNER,
        "static_rear_corner_load_N": STATIC_REAR_CORNER,
        "static_front_deflection_m": defl_f,
        "static_rear_deflection_m": defl_r,
        "contact_patch_chord_front_m": lcp_f,
        "contact_patch_chord_rear_m": lcp_r,
        "contact_patch_chord_mean_m": lcp,
    }
    for kt in TIRE_K_RANGE:
        lf, df = patch_length(STATIC_FRONT_CORNER, kt)
        lr, dr = patch_length(STATIC_REAR_CORNER, kt)
        footprint["tire_k_%d" % int(kt)] = {
            "deflection_front_m": df, "deflection_rear_m": dr,
            "chord_mean_m": 0.5 * (lf + lr),
        }

    def plan_substeps(outer_hz, max_substep=INNER_STEP, max_substeps=32):
        dt = 1.0 / outer_hz
        count = max(1, int(math.ceil(dt / max_substep)))
        count = min(count, max_substeps)
        return count

    rates = (30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 1920.0)
    per_outer = {}
    per_substep = {}
    for hz in rates:
        dt = 1.0 / hz
        n = plan_substeps(hz)
        h_in = dt / n
        d_frame = v * dt
        d_sub = v * h_in
        per_outer["%d" % int(hz)] = {
            "outer_hz": hz,
            "policy_substeps": n,
            "outer_frame_distance_m": d_frame,
            "substep_h_s": h_in,
            "substep_hz": 1.0 / h_in,
            "substep_distance_m": d_sub,
            "motion_blur_samples_per_frame": d_frame / lcp,
            "footprint_overlap_if_one_probe_per_substep": (
                1.0 - d_sub / lcp if d_sub < lcp else 0.0),
        }
        per_substep["%d" % int(hz)] = {
            "hz": hz,
            "distance_m": v / hz,
            "samples_per_5cm_feature": 0.05 / (v / hz),
            "samples_per_10cm_feature": 0.10 / (v / hz),
            "max_feature_width_guaranteed_missed_single_ray_m": v / hz,
        }
    # Point-sampling miss probability for a feature of width w at each rate.
    features = (0.05, 0.075, 0.10)
    miss = {}
    for hz in rates:
        d = v / hz
        key = "%d" % int(hz)
        miss[key] = {}
        for w in features:
            miss[key]["%.3f_m" % w] = {
                "spacing_m": d,
                "miss_probability": max(0.0, 1.0 - w / d) if w < d else 0.0,
                "expected_samples_inside": w / d,
                "guaranteed_at_least_one_sample": w >= d,
            }
    # Footprint probing: n equally spaced probes across the contact patch
    # chord, repeated each substep at travel d.  The union of probe positions
    # along the route has residues offset mod d; the largest gap in that union
    # is the widest feature that can still slip between probes.
    def probe_max_gap(n_probes, d, span):
        if n_probes <= 1:
            return d
        offsets = [span * i / (n_probes - 1) for i in range(n_probes)]
        residues = sorted(set(round(o % d, 12) for o in offsets))
        gaps = []
        for i in range(len(residues)):
            a = residues[i]
            b = residues[(i + 1) % len(residues)]
            gap = (b - a) if i + 1 < len(residues) else (d - a + residues[0])
            gaps.append(gap)
        return max(gaps)

    probing = {"span_m": lcp, "configs": {}}
    for n_probes in (1, 2, 3, 4, 7):
        cfg = {}
        for hz in (30.0, 240.0, 480.0, 960.0, 1920.0):
            d = v / hz
            cfg["%d" % int(hz)] = {
                "max_gap_m": probe_max_gap(n_probes, d, lcp),
            }
        cfg["probe_spacing_m"] = lcp / (n_probes - 1) if n_probes > 1 else None
        cfg["guaranteed_feature_width_m"] = (
            lcp / (n_probes - 1) if n_probes > 1 else None)
        probing["configs"]["%d_probes" % n_probes] = cfg

    # Segment-sweep footprint: footprint intervals overlap when travel per
    # substep < chord; uncovered gap width = max(0, travel - chord).
    segment = {}
    for hz in rates:
        d = v / hz
        segment["%d" % int(hz)] = {
            "travel_m": d,
            "overlap_m": max(0.0, lcp - d),
            "gap_m": max(0.0, d - lcp),
            "continuous_coverage": d <= lcp,
        }
    # Required sampling to guarantee a 5 cm / 10 cm kerb at 300 km/h.
    def required(feature_width):
        f_req = v / feature_width
        samples_per_substep_960 = math.ceil((v / 960.0) / feature_width)
        samples_per_substep_1920 = math.ceil((v / 1920.0) / feature_width)
        probes_across_patch = math.ceil(lcp / feature_width) + 1
        return {
            "single_ray_min_rate_hz": f_req,
            "point_samples_per_1_960_substep": samples_per_substep_960,
            "point_samples_per_1_1920_substep": samples_per_substep_1920,
            "uniform_probes_across_patch": probes_across_patch,
        }

    result = {
        "speed_kph": 300.0,
        "speed_mps": v,
        "wheel_radius_m": r,
        "footprint": footprint,
        "per_outer_frame_and_substep": per_outer,
        "monolithic_per_substep_distance": per_substep,
        "single_ray_miss_probability": miss,
        "footprint_point_probing": probing,
        "footprint_segment_sweep": segment,
        "required_sampling_for_feature": {
            "5cm": required(0.05),
            "10cm": required(0.10),
        },
    }
    if emit_rows:
        print("--- Footprint ---")
        print("TOUR NUM exp3 footprint chord_front_m=%.4f chord_rear_m=%.4f "
              "chord_mean_m=%.4f defl_front_m=%.4f defl_rear_m=%.4f"
              % (lcp_f, lcp_r, lcp, defl_f, defl_r))
        for key, row in per_outer.items():
            print("TOUR NUM exp3 outer_hz=%s substeps=%d frame_dist_m=%.4f "
                  "substep_dist_m=%.4f substep_hz=%.1f overlap_frac=%.4f"
                  % (key, row["policy_substeps"], row["outer_frame_distance_m"],
                     row["substep_distance_m"], row["substep_hz"],
                     row["footprint_overlap_if_one_probe_per_substep"]))
        for key, row in per_substep.items():
            print("TOUR NUM exp3 rate_hz=%s dist_per_step_m=%.4f "
                  "samples_per_5cm=%.3f samples_per_10cm=%.3f max_missed_width_m=%.4f"
                  % (key, row["distance_m"], row["samples_per_5cm_feature"],
                     row["samples_per_10cm_feature"],
                     row["max_feature_width_guaranteed_missed_single_ray_m"]))
        for hz in ("30", "240", "480", "960", "1920"):
            print("TOUR NUM exp3_miss rate_hz=%s miss5cm=%.4f miss7p5cm=%.4f "
                  "miss10cm=%.4f"
                  % (hz, miss[hz]["0.050_m"]["miss_probability"],
                     miss[hz]["0.075_m"]["miss_probability"],
                     miss[hz]["0.100_m"]["miss_probability"]))
        for n_probes in (1, 2, 3, 7):
            cfg = probing["configs"]["%d_probes" % n_probes]
            print("TOUR NUM exp3_probe probes=%d spacing_m=%s "
                  "max_gap_at_960_m=%.4f max_gap_at_1920_m=%.4f "
                  "max_gap_at_240_m=%.4f"
                  % (n_probes,
                     ("%.4f" % cfg["probe_spacing_m"]) if cfg["probe_spacing_m"] is not None else "na",
                     cfg["960"]["max_gap_m"], cfg["1920"]["max_gap_m"],
                     cfg["240"]["max_gap_m"]))
        for hz in ("240", "480", "960", "1920"):
            row = segment[hz]
            print("TOUR NUM exp3_segment rate_hz=%s gap_m=%.4f overlap_m=%.4f "
                  "continuous=%s"
                  % (hz, row["gap_m"], row["overlap_m"], row["continuous_coverage"]))
        for w in ("5cm", "10cm"):
            rw = result["required_sampling_for_feature"][w]
            print("TOUR NUM exp3_required feature=%s min_ray_rate_hz=%.1f "
                  "samples_per_substep_960=%d samples_per_substep_1920=%d "
                  "probes_across_patch=%d"
                  % (w, rw["single_ray_min_rate_hz"],
                     rw["point_samples_per_1_960_substep"],
                     rw["point_samples_per_1_1920_substep"],
                     rw["uniform_probes_across_patch"]))
    return result


def experiment4(emit_rows=True):
    print("=== Experiment 4: integration / force-application mismatch ===")
    inner_hz = 960.0
    h_in = 1.0 / inner_hz
    result = {
        "pattern": {
            "current": "Predictor integrates N inner semi-implicit Euler substeps from the outer-frame body state, samples force at each substep, accumulates F_avg=(1/N)sum(F_j), applies F_avg once per outer frame to the actual body (outer semi-implicit Euler). Persistent wheel/relax/ABS/tire state is carried from the predictor output; predictor is re-seeded from the body at the next frame.",
            "true_substep": "Body and all states advance each inner substep h=1/960 s with force evaluated at the same state (monolithic inner rate).",
            "outer_solver_assumption": "Chaos outer frame integration approximated as semi-implicit Euler with the averaged force; absolute body solver differences not modelled.",
        },
        "inner_hz": inner_hz,
        "outer_rates_hz": [30.0, 60.0, 120.0, 240.0, 480.0, 960.0],
    }

    # --- A. Braking mismatch -------------------------------------------------
    print("--- Braking mismatch (100-0 proxy) ---")
    truth_brake = braking_run(inner_hz, abs_hz=inner_hz, relax_hz=inner_hz,
                              relax_mode="exact")
    ref_7680 = braking_run(7680.0, abs_hz=960.0, relax_hz=7680.0,
                           relax_mode="exact")
    brake_table = {
        "true_substep_960": truth_brake,
        "physical_reference_7680": ref_7680,
        "averaged_outer": {},
    }
    for outer_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        r = braking_run_averaged_outer(outer_hz, inner_hz=inner_hz,
                                       abs_hz=inner_hz, relax_hz=inner_hz,
                                       relax_mode="exact")
        r["stopping_distance_error_pct"] = (
            r["stopping_distance_m"] / truth_brake["stopping_distance_m"] - 1.0) * 100.0
        r["stopping_time_error_pct"] = (
            r["stopping_time_s"] / truth_brake["stopping_time_s"] - 1.0) * 100.0
        r["abs_releases_vs_true"] = r["abs_releases"] - truth_brake["abs_releases"]
        brake_table["averaged_outer"]["%d" % int(outer_hz)] = r
        if emit_rows:
            print("TOUR NUM exp4_brake outer_hz=%d stop_m=%.4f err_pct=%.4f "
                  "stop_s=%.4f time_err_pct=%.4f abs_releases=%d (true=%d)"
                  % (int(outer_hz), r["stopping_distance_m"],
                     r["stopping_distance_error_pct"], r["stopping_time_s"],
                     r["stopping_time_error_pct"], r["abs_releases"],
                     truth_brake["abs_releases"]))
    result["braking"] = brake_table

    # --- B. Kerb response mismatch: production 2-DOF quarter-car ------------
    print("--- Kerb response mismatch (5 cm, 0.30 m at 30 m/s; 2-DOF) ---")
    t0 = 0.05
    kerb_T = 0.30 / 30.0
    kerb_H = 0.05
    def kerb_ground(t):
        return raised_cos_hump(t, t0, kerb_T, kerb_H)
    mqp = build_quarter_car_production(kerb_ground)
    y0q = [0.0, 0.0, 0.0, 0.0]

    def qc_prod_metrics(times, ys):
        accs, travels = [], []
        for i, y in enumerate(ys):
            s, u, vs, vu = y
            travel = STATIC_TRAVEL + (u - s)
            vcomp = vu - vs
            fs = corner_force_incremental(travel, vcomp, STATIC_CORNER_LOAD)
            accs.append(fs / CORNER_MASS)
            travels.append(u - s)
        return {
            "peak_sprung_accel": peak_abs_interp(times, accs),
            "peak_travel": peak_abs_interp(times, travels),
        }

    _, _, t_sub, y_sub = simulate_generic(mqp, "semi_implicit_euler", h_in,
                                          1.5, y0q)
    truth_kerb = qc_prod_metrics(t_sub, y_sub)
    kerb_table = {"true_substep_960": truth_kerb, "averaged_outer": {}}
    accel_fn_q = lambda t, y: mqp.ode(t, y)[2:]
    for outer_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        times, ys, applied = simulate_averaged_accel(
            accel_fn_q, 2, outer_hz, inner_hz, 1.5, y0q)
        # Applied acceleration is held over the outer frame; use max |a_avg|.
        peak_accel_applied = max(abs(a[0]) for a in applied)
        travel = [y[1] - y[0] for y in ys]
        peak_travel = peak_abs_interp(times, travel)
        rec = {
            "peak_sprung_accel_applied": peak_accel_applied,
            "peak_travel": peak_travel,
            "accel_error_pct": (peak_accel_applied / truth_kerb["peak_sprung_accel"] - 1.0) * 100.0,
            "travel_error_pct": (peak_travel / truth_kerb["peak_travel"] - 1.0) * 100.0,
            "substeps_per_frame": max(1, int(round((1.0 / outer_hz) / h_in))),
        }
        kerb_table["averaged_outer"]["%d" % int(outer_hz)] = rec
        if emit_rows:
            print("TOUR NUM exp4_kerb_qc outer_hz=%d peak_accel_applied=%.3f "
                  "accel_err_pct=%.3f travel_err_pct=%.3f"
                  % (int(outer_hz), peak_accel_applied, rec["accel_error_pct"],
                     rec["travel_error_pct"]))
    result["kerb_quarter_car"] = kerb_table

    # --- C. Kerb response mismatch: coupled 3-DOF linear body ---------------
    print("--- Kerb response mismatch (coupled 3-DOF heave/pitch/roll) ---")
    mb, a_vecs, make_forcing = build_coupled_body_model()
    def body_ground(t):
        g, gd = raised_cos_hump(t, t0, kerb_T, 0.04)
        return [g, 0.0, 0.0, 0.0], [gd, 0.0, 0.0, 0.0]
    mb.forcing_fn = make_forcing(body_ground)
    y0b = [0.0] * 6
    _, _, tb, yb = simulate_linear(mb, "semi_implicit_euler", h_in, 1.5, y0b)
    truth_body = coupled_metrics(tb, yb, mb)
    body_table = {"true_substep_960": truth_body, "averaged_outer": {}}
    accel_fn_b = lambda t, y: mb.accel(t, y[:3], y[3:])
    for outer_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        times, ys, applied = simulate_averaged_accel(
            accel_fn_b, 3, outer_hz, inner_hz, 1.5, y0b)
        peak_heave_accel = max(abs(a[0]) for a in applied)
        pitch = peak_abs_interp(times, [y[1] for y in ys])
        roll = peak_abs_interp(times, [y[2] for y in ys])
        rec = {
            "peak_heave_accel_applied": peak_heave_accel,
            "peak_pitch_rad": pitch,
            "peak_roll_rad": roll,
            "heave_accel_error_pct": (peak_heave_accel / truth_body["peak_heave_accel"] - 1.0) * 100.0,
            "pitch_error_pct": (pitch / truth_body["peak_pitch_rad"] - 1.0) * 100.0,
            "roll_error_pct": (roll / truth_body["peak_roll_rad"] - 1.0) * 100.0,
        }
        body_table["averaged_outer"]["%d" % int(outer_hz)] = rec
        if emit_rows:
            print("TOUR NUM exp4_kerb_body outer_hz=%d heave_accel_err_pct=%.3f "
                  "pitch_err_pct=%.3f roll_err_pct=%.3f"
                  % (int(outer_hz), rec["heave_accel_error_pct"],
                     rec["pitch_error_pct"], rec["roll_error_pct"]))
    result["kerb_coupled_3dof"] = body_table

    # --- D. Yaw response mismatch -------------------------------------------
    print("--- Yaw response mismatch (2 deg step steer at 100 km/h) ---")
    truth_yaw = yaw_run(inner_hz, duration=3.0, relax_hz=inner_hz,
                        use_relax=True, relax_mode="exact")
    yaw_table = {"true_substep_960": truth_yaw, "averaged_outer": {}}
    for outer_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0):
        r = yaw_run_averaged_outer(outer_hz, inner_hz=inner_hz,
                                   relax_hz=inner_hz, use_relax=True,
                                   relax_mode="exact", duration=3.0)
        r["peak_yaw_error_pct"] = (
            r["peak_yaw_rate_rad_s"] / truth_yaw["peak_yaw_rate_rad_s"] - 1.0) * 100.0
        r["final_yaw_error_pct"] = (
            r["final_yaw_rate_rad_s"] / truth_yaw["final_yaw_rate_rad_s"] - 1.0) * 100.0
        r["rise_time_error_ms"] = (r["yaw_rise_time_90_s"] - truth_yaw["yaw_rise_time_90_s"]) * 1000.0
        r["peak_sideslip_error_pct"] = (
            r["peak_sideslip_deg"] / truth_yaw["peak_sideslip_deg"] - 1.0) * 100.0
        yaw_table["averaged_outer"]["%d" % int(outer_hz)] = r
        if emit_rows:
            print("TOUR NUM exp4_yaw outer_hz=%d peak_yaw=%.4f err_pct=%.3f "
                  "rise_err_ms=%.2f sideslip_err_pct=%.3f final_yaw_err_pct=%.3f"
                  % (int(outer_hz), r["peak_yaw_rate_rad_s"],
                     r["peak_yaw_error_pct"], r["rise_time_error_ms"],
                     r["peak_sideslip_error_pct"], r["final_yaw_error_pct"]))
    result["yaw"] = yaw_table

    # Rate sensitivity summary: max abs error over 30-240 Hz outer rates
    def max_abs_err(subkey, errkey):
        return max(abs(v[errkey]) for k, v in
                   result[subkey]["averaged_outer"].items()
                   if float(k) <= 240.0)
    result["rate_sensitivity_30_240_max_abs_error_pct"] = {
        "braking_stopping_distance_pct": max_abs_err("braking", "stopping_distance_error_pct"),
        "braking_stopping_time_pct": max_abs_err("braking", "stopping_time_error_pct"),
        "kerb_qc_peak_accel_pct": max_abs_err("kerb_quarter_car", "accel_error_pct"),
        "kerb_qc_peak_travel_pct": max_abs_err("kerb_quarter_car", "travel_error_pct"),
        "kerb_body_heave_accel_pct": max_abs_err("kerb_coupled_3dof", "heave_accel_error_pct"),
        "kerb_body_pitch_pct": max_abs_err("kerb_coupled_3dof", "pitch_error_pct"),
        "yaw_peak_rate_pct": max_abs_err("yaw", "peak_yaw_error_pct"),
        "yaw_rise_time_ms": max(abs(v["rise_time_error_ms"]) for k, v in
                                result["yaw"]["averaged_outer"].items()
                                if float(k) <= 240.0),
        "yaw_peak_sideslip_pct": max_abs_err("yaw", "peak_sideslip_error_pct"),
    }
    result["recommendation"] = {
        "apply_forces": "per_substep_to_body",
        "summary": "Outer-frame averaging of inner forces is the dominant error source at 30-120 Hz for kerb transients and introduces timing/phase errors in braking and yaw; accumulate impulses but integrate the body per substep (or move the body into the fixed-step solver).",
        "chaos_options": [
            "Preferred: run the chassis rigid body at the inner fixed step (1/960 s or 1/1920 s) in the pure-physics solver and mirror the pose/velocity into Chaos (kinematic or teleported collision proxy) so Contact/Tire/Suspension forces are integrated per substep with deterministic order.",
            "If Chaos must own the dynamic body: raise the Chaos solver tick/substep rate for the vehicle (or use the async physics tick at a fixed 1/960 s) and apply the substep impulse via SetLinearImpulse/SetAngularImpulse inside that callback; verify UE 5.9 Chaos callback invocation granularity against project substepping settings.",
            "Minimum fallback when only one outer-frame impulse is possible: evaluate the predictor at the outer-frame midpoint and apply the impulse once at the outer frame end; it reduces time smearing but does not remove within-frame body-state lag and is not equivalent to per-substep integration.",
        ],
    }
    return result


def _quat_norm(q):
    n = math.sqrt(sum(x * x for x in q))
    if n <= 0.0:
        return (1.0, 0.0, 0.0, 0.0)
    return tuple(x / n for x in q)


def _quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _quat_rotate(q, v):
    qv = (0.0, v[0], v[1], v[2])
    qc = (q[0], -q[1], -q[2], -q[3])
    r = _quat_mul(_quat_mul(q, qv), qc)
    return (r[1], r[2], r[3])


def _quat_angle_deg(q1, q2):
    dot = abs(sum(a * b for a, b in zip(q1, q2)))
    dot = min(1.0, max(-1.0, dot))
    return 2.0 * math.acos(dot) * 180.0 / math.pi


def _fnv1a_doubles(values, seed=1469598103934665603):
    h = seed
    mask = (1 << 64) - 1
    for x in values:
        if not math.isfinite(x):
            x = float("nan")
        if x == 0.0:
            x = 0.0  # canonicalise -0.0
        for byte in struct.pack(">d", x):
            h ^= byte
            h = (h * 1099511628211) & mask
    return h


def experiment5(emit_rows=True):
    print("=== Experiment 5: numerical damping/stability and determinism ===")
    result = {}
    h_ref = 1.0 / 7680.0
    h_in = 1.0 / 960.0

    # --- A. Numerical damping / stability at 30-240 Hz without substeps -----
    print("--- Rate robustness at 30-240 Hz without substeps ---")
    m1_step = build_1dof_model()
    m1_step.forcing_fn = one_dof_step_force
    _, _, tr, yr = simulate_linear(m1_step, "rk4", h_ref, 2.0, [0.0, 0.0])
    ref1 = one_dof_step_metrics(tr, yr, m1_step)
    rate_1dof = {}
    for hz in (30.0, 60.0, 120.0, 240.0):
        key = "1/%d" % int(hz)
        rate_1dof[key] = {}
        for scheme in SCHEMES:
            try:
                _, _, ts_, ys_ = simulate_linear(m1_step, scheme, 1.0 / hz, 2.0,
                                                 [0.0, 0.0])
                met = one_dof_step_metrics(ts_, ys_, m1_step)
                met["peak_accel_error_pct"] = (
                    met["peak_accel"] / ref1["peak_accel"] - 1.0) * 100.0
                met["overshoot_error_pct_rel"] = (
                    met["overshoot_pct"] / ref1["overshoot_pct"] - 1.0) * 100.0
                met["settling_error_ms"] = (
                    met["settling_time_s"] - ref1["settling_time_s"]) * 1000.0
                met["zeta_error_pct"] = (
                    met["zeta_eff"] / (DAMPER_C_LINEAR / (2.0 * math.sqrt(K_SUSP * CORNER_MASS))) - 1.0) * 100.0
                met["stable"] = True
            except (OverflowError, ValueError):
                met = {"stable": False}
            rate_1dof[key][scheme] = met
            if emit_rows:
                if met.get("stable"):
                    print("TOUR NUM exp5_rate model=1dof h=%s scheme=%s stable=True "
                          "peak_accel_err_pct=%.4f overshoot_err_pct=%.3f "
                          "settle_err_ms=%.3f zeta_eff=%.5f"
                          % (key, SCHEME_SHORT[scheme],
                             met["peak_accel_error_pct"],
                             met["overshoot_error_pct_rel"],
                             met["settling_error_ms"], met["zeta_eff"]))
                else:
                    print("TOUR NUM exp5_rate model=1dof h=%s scheme=%s stable=False"
                          % (key, SCHEME_SHORT[scheme]))
    result["one_dof_no_substep"] = rate_1dof

    # Quarter-car linear step bump at outer rates without substeps
    bump_t0 = 0.05
    def step_ground(t):
        return raised_cos_step(t, bump_t0, 0.04, 0.02)
    mq = build_quarter_car_linear()
    make_quarter_ground(mq, step_ground)
    _, _, tqr, yqr = simulate_linear(mq, "rk4", h_ref, 2.0, [0.0] * 4)
    refq = quarter_car_metrics(tqr, yqr, mq, mode="step", step_height=0.04)
    rate_qc = {}
    for hz in (30.0, 60.0, 120.0, 240.0):
        key = "1/%d" % int(hz)
        rate_qc[key] = {}
        for scheme in ("semi_implicit_euler", "rk4"):
            try:
                _, _, ts_, ys_ = simulate_linear(mq, scheme, 1.0 / hz, 2.0,
                                                 [0.0] * 4)
                if not all(math.isfinite(v) for y in ys_[-10:] for v in y) or any(
                        abs(v) > 1e6 for y in ys_ for v in y):
                    raise OverflowError
                met = quarter_car_metrics(ts_, ys_, mq, mode="step",
                                          step_height=0.04)
                met["peak_accel_error_pct"] = (
                    met["peak_sprung_accel"] / refq["peak_sprung_accel"] - 1.0) * 100.0
                met["peak_travel_error_pct"] = (
                    met["peak_travel"] / refq["peak_travel"] - 1.0) * 100.0
                met["stable"] = True
            except (OverflowError, ValueError):
                met = {"stable": False}
            rate_qc[key][scheme] = met
            if emit_rows:
                if met.get("stable"):
                    print("TOUR NUM exp5_rate model=quarter_car h=%s scheme=%s "
                          "stable=True peak_accel_err_pct=%.3f travel_err_pct=%.3f"
                          % (key, SCHEME_SHORT[scheme],
                             met["peak_accel_error_pct"],
                             met["peak_travel_error_pct"]))
                else:
                    print("TOUR NUM exp5_rate model=quarter_car h=%s scheme=%s "
                          "stable=False" % (key, SCHEME_SHORT[scheme]))
    result["quarter_car_no_substep"] = rate_qc

    # --- B. Production angular damping factor vs rate ------------------------
    print("--- Production angular damping (W *= 1 - 0.68 Dt) ---")
    damp = {"exact_per_s": math.exp(-0.68), "rates": {}}
    for hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 1920.0):
        n = int(round(hz))
        retention = (1.0 - 0.68 / hz) ** n
        damp["rates"]["%d" % n] = {
            "retention_per_s": retention,
            "error_pct_vs_exact": (retention / math.exp(-0.68) - 1.0) * 100.0,
            "error_pct_vs_960_inner": None,
        }
    ret_960 = damp["rates"]["960"]["retention_per_s"]
    for k in damp["rates"]:
        damp["rates"][k]["error_pct_vs_960_inner"] = (
            damp["rates"][k]["retention_per_s"] / ret_960 - 1.0) * 100.0
    result["angular_damping"] = damp
    if emit_rows:
        for k, row in damp["rates"].items():
            print("TOUR NUM exp5_damping rate_hz=%s retention_per_s=%.6f "
                  "err_vs_exact_pct=%.4f err_vs_960_pct=%.4f"
                  % (k, row["retention_per_s"], row["error_pct_vs_exact"],
                     row["error_pct_vs_960_inner"]))

    # --- C. Rotation integration --------------------------------------------
    print("--- Rotation integration: quaternion step vs exact / rigid body ---")
    omega = (1.5, 0.5, 2.0)
    wmag = math.sqrt(sum(x * x for x in omega))
    T = 10.0
    axis = tuple(x / wmag for x in omega)
    theta = wmag * T
    q_exact = (math.cos(0.5 * theta),
               math.sin(0.5 * theta) * axis[0],
               math.sin(0.5 * theta) * axis[1],
               math.sin(0.5 * theta) * axis[2])
    quat_table = {}
    for hz in (30.0, 60.0, 120.0, 240.0, 480.0, 960.0, 1920.0):
        h = 1.0 / hz
        q = (1.0, 0.0, 0.0, 0.0)
        steps = int(round(T / h))
        for _ in range(steps):
            dq = (1.0, 0.5 * h * omega[0], 0.5 * h * omega[1],
                  0.5 * h * omega[2])
            q = _quat_norm(_quat_mul(dq, q))
        err_deg = _quat_angle_deg(q, q_exact)
        quat_table["%d" % int(hz)] = {
            "orientation_error_deg_10s": err_deg,
            "per_step_angle_rad": wmag * h,
        }
        if emit_rows:
            print("TOUR NUM exp5_quat rate_hz=%d orientation_error_deg_10s=%.6f "
                  "step_angle_rad=%.5f"
                  % (int(hz), err_deg, wmag * h))
    result["quaternion_first_order_error"] = quat_table

    # Torque-free asymmetric rigid body: production FBody.Advance vs exact
    # Euler-equation + quaternion RK4 reference (gyroscopic term included).
    inertia = (IXX, IYY, IZZ)
    wb0 = (0.8, 1.5, 0.3)
    T_rb = 5.0
    def rb_deriv(state):
        q = state[0:4]
        wb = state[4:7]
        ix, iy, iz = inertia
        # omega x (I omega)
        lx, ly, lz = ix * wb[0], iy * wb[1], iz * wb[2]
        cx = wb[1] * lz - wb[2] * ly
        cy = wb[2] * lx - wb[0] * lz
        cz = wb[0] * ly - wb[1] * lx
        wbd = (-cx / ix, -cy / iy, -cz / iz)
        qv = (0.0, wb[0], wb[1], wb[2])
        qd = _quat_mul(q, qv)
        qd = tuple(0.5 * x for x in qd)
        return qd + wbd

    def rb_step_rk4(state, h):
        k1 = rb_deriv(state)
        s2 = [state[i] + 0.5 * h * k1[i] for i in range(7)]
        k2 = rb_deriv(s2)
        s3 = [state[i] + 0.5 * h * k2[i] for i in range(7)]
        k3 = rb_deriv(s3)
        s4 = [state[i] + h * k3[i] for i in range(7)]
        k4 = rb_deriv(s4)
        out = [state[i] + (h / 6.0) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i])
               for i in range(7)]
        return list(_quat_norm(out[0:4])) + out[4:7]

    def rb_energy_momentum(q, wb):
        ix, iy, iz = inertia
        e = 0.5 * (ix * wb[0] ** 2 + iy * wb[1] ** 2 + iz * wb[2] ** 2)
        l2 = (ix * wb[0]) ** 2 + (iy * wb[1]) ** 2 + (iz * wb[2]) ** 2
        return e, math.sqrt(l2)

    st = [1.0, 0.0, 0.0, 0.0] + list(wb0)
    steps_ref = int(round(T_rb / h_ref))
    for _ in range(steps_ref):
        st = rb_step_rk4(st, h_ref)
    q_rb_ref = tuple(st[0:4])
    wb_ref = tuple(st[4:7])
    e0, l0 = rb_energy_momentum((1.0, 0.0, 0.0, 0.0), wb0)
    e_ref, l_ref = rb_energy_momentum(q_rb_ref, wb_ref)
    rb_table = {
        "case": "torque-free asymmetric box tumbling stress case; initial body-frame omega (0.8, 1.5, 0.3) rad/s",
        "initial_body_omega_rad_s": list(wb0),
        "reference_final_quat": list(q_rb_ref),
        "reference_energy_rel_error_pct": (e_ref / e0 - 1.0) * 100.0,
        "reference_momentum_rel_error_pct": (l_ref / l0 - 1.0) * 100.0,
        "production_scheme": {
            "note": "FBody.Advance with torque=0 and damping=0: W remains constant in world frame (no gyroscopic term); orientation uses first-order normalised quaternion.",
        },
        "rates": {},
    }
    for hz in (30.0, 60.0, 120.0, 240.0, 960.0):
        h = 1.0 / hz
        q = (1.0, 0.0, 0.0, 0.0)
        W = list(wb0)  # initial world = body at identity
        steps = int(round(T_rb / h))
        for _ in range(steps):
            # torque = 0, damping excluded to isolate gyroscopic/inertia
            dq = (1.0, 0.5 * h * W[0], 0.5 * h * W[1], 0.5 * h * W[2])
            q = _quat_norm(_quat_mul(dq, q))
        # compute body-frame omega, energy and momentum implied by fixed W
        qc = (q[0], -q[1], -q[2], -q[3])
        wb_implied = _quat_rotate(qc, W)
        e_num, l_num = rb_energy_momentum(q, wb_implied)
        err = _quat_angle_deg(q, q_rb_ref)
        rb_table["rates"]["%d" % int(hz)] = {
            "orientation_error_deg_5s": err,
            "energy_rel_error_pct": (e_num / e0 - 1.0) * 100.0,
            "momentum_magnitude_rel_error_pct": (l_num / l0 - 1.0) * 100.0,
            "implied_body_omega_rad_s": list(wb_implied),
        }
        if emit_rows:
            print("TOUR NUM exp5_rigidbody rate_hz=%d orientation_err_deg=%.3f "
                  "energy_err_pct=%.3f momentum_err_pct=%.3f"
                  % (int(hz), err, (e_num / e0 - 1.0) * 100.0,
                     (l_num / l0 - 1.0) * 100.0))
    result["rigid_body_rotation"] = rb_table

    # --- D. Determinism -----------------------------------------------------
    print("--- Determinism and floating-point grouping ---")
    det = {}
    # D1. Same-rate repeatability (quarter-car step, inner 1/960)
    def run_qc_single(duration=2.0):
        m = build_quarter_car_linear()
        make_quarter_ground(m, step_ground)
        _, y_end, _, ys = simulate_linear(m, "semi_implicit_euler", h_in,
                                          duration, [0.0] * 4)
        return _fnv1a_doubles(y_end), list(y_end)

    dig1, y1 = run_qc_single()
    dig2, y2 = run_qc_single()
    det["repeat_same_rate"] = {
        "digest_1": hex(dig1),
        "digest_2": hex(dig2),
        "bit_identical": dig1 == dig2 and y1 == y2,
        "max_abs_diff": max(abs(a - b) for a, b in zip(y1, y2)),
    }
    if emit_rows:
        print("TOUR NUM exp5_det repeat_same_rate bit_identical=%s digest=%s"
              % (det["repeat_same_rate"]["bit_identical"], hex(dig1)))

    # D2. Same inner h=1/960, different outer grouping, canonical inner clock
    # (time = global inner step * h; body integrated per inner substep).
    def run_grouped(outer_hz, canonical_clock=True, duration=2.0):
        h = h_in
        outer_dt = 1.0 / outer_hz
        n_sub = max(1, int(round(outer_dt / h)))
        if canonical_clock:
            h_use = h
            use_outer_dt = n_sub * h
        else:
            use_outer_dt = outer_dt
            h_use = outer_dt / n_sub
        frames = int(round(duration / use_outer_dt))
        model = build_quarter_car_linear()
        def clock_ground(t):
            return raised_cos_step(t, bump_t0, 0.04, 0.02)
        make_quarter_ground(model, clock_ground)
        prep = prepare_linear_scheme(model, "semi_implicit_euler", h_use)
        y = [0.0] * 4
        for frame in range(frames):
            for j in range(n_sub):
                if canonical_clock:
                    k = frame * n_sub + j
                    t = k * h_use
                else:
                    t = frame * use_outer_dt + j * h_use
                y = step_linear(model, "semi_implicit_euler", prep, t, y, h_use)
        return _fnv1a_doubles(y), list(y), h_use, use_outer_dt

    grouping = {}
    canonical_y = None
    canonical_dig = None
    for outer_hz in (30.0, 60.0, 120.0, 240.0):
        dig, y, h_use, outer_used = run_grouped(outer_hz, True)
        if canonical_y is None:
            canonical_y = y
            canonical_dig = dig
        grouping[str(int(outer_hz))] = {
            "canonical_clock": True,
            "digest": hex(dig),
            "bit_identical_to_other_rates": dig == canonical_dig and y == canonical_y,
            "h_used_s": h_use,
            "outer_dt_used_s": outer_used,
        }
    for outer_hz in (30.0, 60.0, 120.0, 240.0):
        dig, y, h_use, outer_used = run_grouped(outer_hz, False)
        grouping["outer_clock_%d" % int(outer_hz)] = {
            "canonical_clock": False,
            "digest": hex(dig),
            "bit_identical_to_canonical": dig == canonical_dig and y == canonical_y,
            "max_abs_state_diff_vs_canonical": max(abs(a - b) for a, b in zip(y, canonical_y)),
            "h_used_s": h_use,
            "h_equals_1_960": h_use == h_in,
            "outer_dt_used_s": outer_used,
        }
        if emit_rows:
            print("TOUR NUM exp5_det outer_clock outer_hz=%d bit_identical=%s "
                  "max_diff=%.3e h_equals_1_960=%s"
                  % (int(outer_hz), grouping["outer_clock_%d" % int(outer_hz)]["bit_identical_to_canonical"],
                     grouping["outer_clock_%d" % int(outer_hz)]["max_abs_state_diff_vs_canonical"],
                     grouping["outer_clock_%d" % int(outer_hz)]["h_equals_1_960"]))
    for outer_hz in (30.0, 60.0, 120.0, 240.0):
        g = grouping[str(int(outer_hz))]
        if emit_rows:
            print("TOUR NUM exp5_det canonical outer_hz=%d bit_identical=%s digest=%s "
                  "h_used=%.17g"
                  % (int(outer_hz), g["bit_identical_to_other_rates"], g["digest"],
                     g["h_used_s"]))
    det["same_inner_h_outer_grouping"] = grouping

    # D2b. Non-divisor outer frame rates with PlanSubsteps' ceil policy:
    # h_planned = Dt / ceil(Dt / (1/960)) is not 1/960, so the inner step
    # varies with frame time and the trajectory changes.
    def run_nondivisor(outer_hz, duration=2.0):
        outer_dt = 1.0 / outer_hz
        n_sub = max(1, min(32, int(math.ceil(outer_dt / h_in - 1e-9))))
        h_use = outer_dt / n_sub
        frames = int(round(duration * outer_hz))
        model = build_quarter_car_linear()
        def clock_ground(t):
            return raised_cos_step(t, bump_t0, 0.04, 0.02)
        make_quarter_ground(model, clock_ground)
        prep = prepare_linear_scheme(model, "semi_implicit_euler", h_use)
        y = [0.0] * 4
        for frame in range(frames):
            for j in range(n_sub):
                t = frame * outer_dt + j * h_use
                y = step_linear(model, "semi_implicit_euler", prep, t, y, h_use)
        return _fnv1a_doubles(y), y, n_sub, h_use, frames * n_sub

    nondiv = {}
    for outer_hz in (57.0, 75.0, 144.0):
        dig, y, n_sub, h_use, steps = run_nondivisor(outer_hz)
        nondiv["%.0f" % outer_hz] = {
            "outer_hz": outer_hz,
            "policy_substeps": n_sub,
            "h_planned_s": h_use,
            "h_planned_diff_from_1_960_s": h_use - h_in,
            "inner_hz_actual": 1.0 / h_use,
            "inner_steps_for_2s": steps,
            "digest": hex(dig),
            "bit_identical_to_canonical_1_960": dig == canonical_dig and y == canonical_y,
            "max_abs_state_diff_vs_canonical": max(abs(a - b) for a, b in zip(y, canonical_y)),
        }
        if emit_rows:
            print("TOUR NUM exp5_det nondivisor outer_hz=%.0f substeps=%d "
                  "h_planned=%.9f inner_hz=%.2f bit_identical=%s max_diff=%.3e"
                  % (outer_hz, n_sub, h_use, 1.0 / h_use,
                     nondiv["%.0f" % outer_hz]["bit_identical_to_canonical_1_960"],
                     nondiv["%.0f" % outer_hz]["max_abs_state_diff_vs_canonical"]))
    det["nondivisor_outer_frames"] = nondiv

    # D3. Sequential force-sum order (N-substep average) round-off
    vals = [1000.0 * math.sin(0.1 * i + 0.3) + 12000.0 for i in range(32)]
    def sum_seq(seq):
        s = 0.0
        for x in seq:
            s += x
        return s
    def sum_pair(seq):
        if len(seq) <= 1:
            return seq[0] if seq else 0.0
        m = len(seq) // 2
        return sum_pair(seq[:m]) + sum_pair(seq[m:])
    sf = sum_seq(vals)
    sr = sum_seq(list(reversed(vals)))
    sp = sum_pair(vals)
    def ulp_diff(a, b):
        return abs(struct.unpack(">q", struct.pack(">d", a))[0]
                   - struct.unpack(">q", struct.pack(">d", b))[0])
    det["force_sum_order"] = {
        "forward": sf,
        "reversed": sr,
        "pairwise": sp,
        "forward_digest": hex(_fnv1a_doubles([sf])),
        "reversed_digest": hex(_fnv1a_doubles([sr])),
        "pairwise_digest": hex(_fnv1a_doubles([sp])),
        "forward_vs_reversed_ulp": ulp_diff(sf, sr),
        "forward_vs_pairwise_ulp": ulp_diff(sf, sp),
        "forward_vs_reversed_rel_diff": abs(sf - sr) / max(abs(sf), 1e-300),
        "forward_vs_pairwise_rel_diff": abs(sf - sp) / max(abs(sf), 1e-300),
        "bit_identical_reversed": sf == sr,
        "bit_identical_pairwise": sf == sp,
    }
    if emit_rows:
        print("TOUR NUM exp5_det force_sum_32 forward_vs_reversed_ulp=%d "
              "forward_vs_pairwise_ulp=%d rel_diff_rev=%.3e"
              % (ulp_diff(sf, sr), ulp_diff(sf, sp),
                 det["force_sum_order"]["forward_vs_reversed_rel_diff"]))
    # D4. dt division rounding check for 30/60/120/240 -> N substeps
    dt_checks = {}
    for outer_hz in (30.0, 60.0, 120.0, 240.0, 480.0, 57.0, 75.0, 144.0):
        outer_dt = 1.0 / outer_hz
        n_sub = max(1, min(32, int(math.ceil(outer_dt / h_in - 1e-9))))
        h_planned = outer_dt / n_sub
        dt_checks["%d" % int(outer_hz)] = {
            "n_sub": n_sub,
            "outer_over_inner": outer_dt / h_in,
            "h_planned_s": h_planned,
            "h_planned_bits_equal_1_960": h_planned == h_in,
            "h_planned_diff_s": h_planned - h_in,
        }
    det["dt_rounding"] = dt_checks
    det["cross_machine_notes"] = [
        "Same binary, same machine, fixed inputs: repeated runs are bit-identical (verified above).",
        "Same inner h=1/960 with per-substep body integration and a canonical integer-step clock is bit-identical across outer frame rates 30/60/120/240 Hz (verified above).",
        "For the standard 30/60/120/240 Hz rates, outer-clock grouping (t = frame*outer_dt + j*h_planned) measured bit-identical to the canonical inner-step clock because h_planned == 1/960 exactly and the grouped time grid coincides; non-divisor outer rates (e.g. 57/75/144 Hz) make PlanSubsteps ceil produce a frame-dependent inner h != 1/960 and trajectories diverge (see nondivisor_outer_frames).",
        "Any outer-frame averaging or N-dependent reduction order changes low bits even when inner h is identical; force_sum_order measured the ULP sensitivity.",
        "Cross-machine bit-identical replay requires identical build/compiler flags (no fast-math/FMA contraction differences), identical Chaos solver/thread configuration and reduction order, identical libm results and no wall-clock/random inputs. UE Chaos multithreaded/SIMD rigid-body integration is not guaranteed bit-identical across machines/builds; verify with the deterministic replay digest on target hardware, or keep the authoritative vehicle body in the fixed-step pure-physics loop and mirror pose to Chaos.",
    ]
    result["determinism"] = det
    return result


# ---------------------------------------------------------------------------
# Output / CLI
# ---------------------------------------------------------------------------
def build_summary(results):
    """Collect the headline measured numbers for the summary block and JSON."""
    s = {}
    rh = results["meta"]["parameters"]
    s["parameters"] = {
        "mass_kg": rh["mass_kg"],
        "corner_mass_kg": rh["corner_mass_kg"],
        "k_susp_N_per_m": rh["k_susp_N_per_m"],
        "damper_linear_Ns_per_m": rh["damper_linear_Ns_per_m"],
        "tire_k_N_per_m": rh["tire_k_N_per_m"],
        "unsprung_mass_kg": rh["unsprung_mass_kg"],
        "inner_step_s": rh["inner_step_s"],
    }
    e1 = results.get("experiment1_integrators")
    if e1:
        m = e1["modes"]
        s["modes"] = {
            "f_sprung_hz": m["sprung_1dof"]["f_n_hz"],
            "zeta_sprung": m["sprung_1dof"]["zeta"],
            "f_body_coupled_hz": m["quarter_car_modes"]["f_body_hz"],
            "f_wheelhop_hz": m["quarter_car_modes"]["f_wheelhop_hz"],
            "wheelhop_samples_per_period_at_1_960": m["quarter_car_modes"]["samples_per_wheelhop_period_at_1_960"],
            "sprung_hcrit_sie_s": m["sprung_1dof"]["h_critical_semi_implicit_analytic_s"],
            "sprung_margin_at_1_960": m["sprung_1dof"]["h_critical_over_h_960"],
            "wheelhop_hcrit_undamped_s": m["quarter_car_modes"]["h_critical_undamped_2_over_omega_s"],
            "wheelhop_margin_at_1_960": m["quarter_car_modes"]["h_critical_over_h_960"],
            "wheelhop_vs_tire": m["wheelhop_vs_tire_stiffness"],
        }
        ints = {
            "1dof": {},
            "quarter_car_linear": {},
            "quarter_car_production": {},
            "coupled_3dof": {},
        }
        for scheme in SCHEMES:
            r = e1["modes"]["sprung_1dof"]["h_table"]["1/960"][scheme]
            ints["1dof"][scheme] = {
                "peak_accel_err_pct": r["peak_accel_error_pct"],
                "overshoot_pct": r["overshoot_pct"],
                "settle_err_ms": r["settling_error_ms"],
                "zeta_eff": r["zeta_eff"],
            }
            r = e1["quarter_car_linear"]["h_table"]["1/960"][scheme]
            ints["quarter_car_linear"][scheme] = {
                "peak_accel_err_pct": r["peak_accel_error_pct"],
                "peak_travel_err_pct": r["peak_travel_error_pct"],
                "overshoot_pct": r["overshoot_pct"],
                "settle_err_ms": r["settling_error_ms"],
            }
            r = e1["coupled_3dof"]["h_table"]["1/960"][scheme]
            ints["coupled_3dof"][scheme] = {
                "peak_accel_err_pct": r["peak_accel_error_pct"],
                "peak_pitch_err_pct": r["peak_pitch_error_pct"],
                "peak_roll_err_pct": r["peak_roll_error_pct"],
                "settle_err_ms": r["settling_error_ms"],
            }
        for scheme, r in e1["quarter_car_production"]["h_table"]["1/960"].items():
            ints["quarter_car_production"][scheme] = {
                "peak_accel_err_pct": r.get("peak_accel_error_pct"),
                "peak_force_err_pct": r.get("peak_force_error_pct"),
            }
        s["integrators_at_1_960"] = ints
        s["energy_1dof_undamped_at_1_960"] = e1["energy_1dof_undamped_10s"]["1/960"]
        s["energy_quarter_car_undamped_at_1_960"] = e1["energy_quarter_car_undamped_10s"]["1/960"]
        s["energy_coupled_undamped_at_1_960"] = e1["energy_coupled_undamped_10s"]["1/960"]
        s["stability"] = {
            model: {
                scheme: {
                    "h_critical_s": row.get("h_critical_s"),
                    "margin_at_1_960": row.get("margin_at_1_960"),
                    "unconditionally_stable": row.get("unconditionally_stable", False),
                }
                for scheme, row in rows.items()
            }
            for model, rows in e1["stability"].items()
        }
        s["outer_only_stability"] = e1["outer_only_stability"]
    e2 = results.get("experiment2_rates")
    if e2:
        bm = e2["bump_peak"]["monolithic"]
        s["bump_peak_error_pct"] = {
            "semi_implicit_euler": {k: v["semi_implicit_euler"]["peak_accel_error_pct"]
                                     for k, v in bm.items()},
            "rk4": {k: v["rk4"]["peak_accel_error_pct"] for k, v in bm.items()},
        }
        s["bump_min_inner_rate_hz_for_1pct"] = e2["bump_min_inner_rate_hz_for_1pct"]
        bp = e2["braking_proxy"]
        s["braking_proxy"] = {
            "reference_1_7680_stop_m": bp["reference"]["stopping_distance_m"],
            "monolithic": {k: {"stop_m": v["stopping_distance_m"],
                               "err_pct": v["stop_error_pct"]}
                           for k, v in bp["monolithic"].items()},
            "abs_rate_sweep_err_pct": {k: v["stop_error_pct"]
                                       for k, v in bp["abs_rate_sweep"].items()},
            "relax_rate_sweep_err_pct": {k: v["stop_error_pct"]
                                         for k, v in bp["relax_rate_sweep"].items()},
            "minimum_inner_rate": e2["minimum_inner_rate"],
        }
        s["relaxation_stability_summary"] = {
            name: {
                label: {
                    "lambda_per_s": c["lambda_per_s"],
                    "explicit_f_crit_hz": c["explicit_f_critical_hz"],
                    "explicit_margin_at_1_960": c["explicit_margin_at_960"],
                }
                for label, c in e2["relaxation_stability"][name]["cases"].items()
            }
            for name in ("longitudinal", "lateral")
        }
        s["multirate_schemes"] = {
            name: {
                "contact_hz": r["contact_hz"],
                "abs_hz": r["abs_hz_effective"],
                "relax_hz": r["relax_hz_effective"],
                "drive_hz": r["drivetrain_hz"],
                "bump_err_pct": r["bump_peak_error_pct"],
                "stop_err_pct": r["stop_error_pct"],
                "evals_per_wheel_s": r["total_force_evals_per_wheel_s"],
            }
            for name, r in e2["multirate_schemes"].items()
        }
        s["yaw_relax_rate_sweep"] = {
            k: {"peak_yaw_err_pct": v["peak_yaw_error_pct"],
                "rise_err_ms": v["rise_time_error_ms"],
                "sideslip_err_pct": v["peak_sideslip_error_pct"]}
            for k, v in e2["yaw_relax_rate_sweep"].items()
        }
    e3 = results.get("experiment3_sampling")
    if e3:
        s["sampling"] = {
            "speed_mps": e3["speed_mps"],
            "wheel_radius_m": e3["wheel_radius_m"],
            "contact_patch_chord_mean_m": e3["footprint"]["contact_patch_chord_mean_m"],
            "outer_frame_distance_m": {k: v["outer_frame_distance_m"]
                                       for k, v in e3["per_outer_frame_and_substep"].items()},
            "substep_distance_m": {k: v["substep_distance_m"]
                                   for k, v in e3["per_outer_frame_and_substep"].items()},
            "monolithic_distance_m": {k: v["distance_m"]
                                      for k, v in e3["monolithic_per_substep_distance"].items()},
            "miss_probability_single_ray": {
                hz: {w: e3["single_ray_miss_probability"][hz][w]["miss_probability"]
                     for w in ("0.050_m", "0.100_m")}
                for hz in ("30", "240", "480", "960", "1920")
            },
            "footprint_probe_max_gap_m": {
                probes: {hz: cfg[hz]["max_gap_m"] for hz in ("240", "960", "1920")}
                for probes, cfg in e3["footprint_point_probing"]["configs"].items()
            },
            "segment_sweep_960": e3["footprint_segment_sweep"]["960"],
            "segment_sweep_240": e3["footprint_segment_sweep"]["240"],
            "required": e3["required_sampling_for_feature"],
        }
    e4 = results.get("experiment4_mismatch")
    if e4:
        s["mismatch"] = {
            "braking_averaged_outer": {
                k: {"stop_err_pct": v["stopping_distance_error_pct"],
                    "time_err_pct": v["stopping_time_error_pct"]}
                for k, v in e4["braking"]["averaged_outer"].items()},
            "kerb_qc_averaged_outer": {
                k: {"accel_err_pct": v["accel_error_pct"],
                    "travel_err_pct": v["travel_error_pct"]}
                for k, v in e4["kerb_quarter_car"]["averaged_outer"].items()},
            "kerb_body_averaged_outer": {
                k: {"heave_accel_err_pct": v["heave_accel_error_pct"],
                    "pitch_err_pct": v["pitch_error_pct"],
                    "roll_err_pct": v["roll_error_pct"]}
                for k, v in e4["kerb_coupled_3dof"]["averaged_outer"].items()},
            "yaw_averaged_outer": {
                k: {"peak_yaw_err_pct": v["peak_yaw_error_pct"],
                    "rise_err_ms": v["rise_time_error_ms"],
                    "sideslip_err_pct": v["peak_sideslip_error_pct"]}
                for k, v in e4["yaw"]["averaged_outer"].items()},
            "max_abs_errors_30_240": e4["rate_sensitivity_30_240_max_abs_error_pct"],
            "recommendation": e4["recommendation"],
        }
    e5 = results.get("experiment5_stability_determinism")
    if e5:
        det = e5["determinism"]
        s["damping_stability"] = {
            "production_damping_retention_error_pct": {
                k: v["error_pct_vs_exact"] for k, v in e5["angular_damping"]["rates"].items()},
            "quaternion_error_deg_10s": {
                k: v["orientation_error_deg_10s"] for k, v in e5["quaternion_first_order_error"].items()},
            "rigidbody_orientation_error_deg_5s": {
                k: v["orientation_error_deg_5s"]
                for k, v in e5["rigid_body_rotation"]["rates"].items()},
        }
        s["determinism"] = {
            "repeat_same_rate_bit_identical": det["repeat_same_rate"]["bit_identical"],
            "same_inner_h_outer_grouping": {
                k: v["bit_identical_to_other_rates"]
                for k, v in det["same_inner_h_outer_grouping"].items()
                if "bit_identical_to_other_rates" in v},
            "outer_clock_bit_identical": {
                k.replace("outer_clock_", ""): v["bit_identical_to_canonical"]
                for k, v in det["same_inner_h_outer_grouping"].items()
                if k.startswith("outer_clock_")},
            "nondivisor_outer_frames": {
                k: {"h_planned_s": v["h_planned_s"],
                    "inner_hz_actual": v["inner_hz_actual"],
                    "bit_identical": v["bit_identical_to_canonical_1_960"],
                    "max_abs_state_diff": v["max_abs_state_diff_vs_canonical"]}
                for k, v in det["nondivisor_outer_frames"].items()},
            "force_sum_32": {
                "forward_vs_reversed_ulp": det["force_sum_order"]["forward_vs_reversed_ulp"],
                "forward_vs_pairwise_ulp": det["force_sum_order"]["forward_vs_pairwise_ulp"],
                "bit_identical_reversed": det["force_sum_order"]["bit_identical_reversed"],
            },
            "cross_machine_notes": det["cross_machine_notes"],
        }
    s["recommendation"] = {
        "integrate_body": "Apply forces per inner substep to the rigid body (not averaged over an outer frame); keep an inner step of 1/960 s (semi-implicit Euler) as the baseline stability point and raise the inner step to 1/1920 s or switch to RK4/implicit midpoint if narrow-kerb peak acceleration error must stay <1%.",
        "contact_sampling": "Use a footprint segment sweep (or >=7 evenly spread probes across the ~0.27 m chord) per substep; a single center ray at 1/960 s has 42.4% miss probability for a 5 cm kerb at 300 km/h and at 30 Hz outer frames 98.2%.",
        "controller_rates": "Run tire relaxation, wheel spin and ABS/brake at the inner contact rate (960 Hz or exact-exponential relaxation at >=480 Hz with a slower ABS controller is unsafe: bang-bang ABS at 120 Hz gives 22% stopping-distance error); drivetrain torque updates can run slower (60-120 Hz).",
        "determinism": "Quantise physics time onto a fixed inner tick accumulator; the standard 30/60/120/240 Hz outer rates map exactly to 1/960 s, but non-divisor frame times change the inner h under PlanSubsteps and trajectories diverge; use canonical integer-step clock and fixed reduction order for bit-identical same-machine replays; cross-machine Chaos bit-identity requires explicit verification.",
    }
    return s


def print_summary(summary):
    print("")
    print("TOUR LOOP NUMERICS ================================================================")
    def row(key, value):
        print("TOUR LOOP NUMERICS %s=%s" % (key, value))
    p = summary.get("parameters", {})
    row("mass_kg", p.get("mass_kg"))
    row("corner_mass_kg", p.get("corner_mass_kg"))
    row("k_susp_N_per_m", round(p.get("k_susp_N_per_m", 0.0), 2))
    row("damper_linear_Ns_per_m", round(p.get("damper_linear_Ns_per_m", 0.0), 2))
    row("tire_k_N_per_m", p.get("tire_k_N_per_m"))
    row("unsprung_mass_kg", p.get("unsprung_mass_kg"))
    row("inner_step_s", p.get("inner_step_s"))
    if "modes" in summary:
        m = summary["modes"]
        row("f_sprung_hz", round(m["f_sprung_hz"], 4))
        row("f_wheelhop_hz", round(m["f_wheelhop_hz"], 4))
        row("wheelhop_samples_per_period_at_1_960", round(m["wheelhop_samples_per_period_at_1_960"], 1))
        row("sprung_hcrit_sie_s", round(m["sprung_hcrit_sie_s"], 6))
        row("sprung_margin_at_1_960", round(m["sprung_margin_at_1_960"], 2))
        row("wheelhop_hcrit_undamped_s", round(m["wheelhop_hcrit_undamped_s"], 6))
        row("wheelhop_margin_at_1_960", round(m["wheelhop_margin_at_1_960"], 2))
        for kt, rowv in m["wheelhop_vs_tire"].items():
            row("wheelhop_tire_%s_f_hz" % kt, round(rowv["f_hz"], 4))
            row("wheelhop_tire_%s_margin_1_960" % kt, round(rowv["margin_at_1_960"], 2))
    if "integrators_at_1_960" in summary:
        ints = summary["integrators_at_1_960"]
        for model in ("1dof", "quarter_car_linear", "quarter_car_production", "coupled_3dof"):
            for scheme, r in ints.get(model, {}).items():
                if r.get("peak_accel_err_pct") is None or not math.isfinite(r["peak_accel_err_pct"]):
                    continue
                print("TOUR LOOP NUMERICS integrator model=%s scheme=%s peak_accel_err_pct=%.4f"
                      % (model, scheme, r["peak_accel_err_pct"]))
        for model, rowv in summary.get("energy_1dof_undamped_at_1_960", {}).items():
            print("TOUR LOOP NUMERICS energy_1dof_undamped scheme=%s max_excursion_pct=%.5f "
                  "end_drift_pct=%.5f"
                  % (model, rowv["max_energy_excursion_pct"], rowv["end_drift_pct"]))
        for model, rowv in summary.get("energy_coupled_undamped_at_1_960", {}).items():
            print("TOUR LOOP NUMERICS energy_coupled_undamped scheme=%s max_excursion_pct=%.5f "
                  "end_drift_pct=%.5f"
                  % (model, rowv["max_energy_excursion_pct"], rowv["end_drift_pct"]))
        for model in ("1dof_sprung", "quarter_car_2dof", "coupled_3dof",
                      "quarter_car_2dof_tire_200k", "quarter_car_2dof_tire_250k"):
            for scheme, r in summary.get("stability", {}).get(model, {}).items():
                if r["h_critical_s"] is None:
                    print("TOUR LOOP NUMERICS stability model=%s scheme=%s h_critical=unconditional"
                          % (model, scheme))
                else:
                    print("TOUR LOOP NUMERICS stability model=%s scheme=%s h_critical_s=%.6f margin_1_960=%.2f"
                          % (model, scheme, r["h_critical_s"], r["margin_at_1_960"]))
    if "bump_peak_error_pct" in summary:
        for scheme in ("semi_implicit_euler", "rk4"):
            for hkey, err in summary["bump_peak_error_pct"][scheme].items():
                if hkey in ("1/240", "1/480", "1/960", "1/1920", "1/3840", "1/7680"):
                    print("TOUR LOOP NUMERICS bump_peak scheme=%s h=%s peak_accel_err_pct=%.4f"
                          % (scheme, hkey, err))
        row("bump_min_rate_1pct_sie_hz", summary["bump_min_inner_rate_hz_for_1pct"].get("semi_implicit_euler"))
        row("bump_min_rate_1pct_rk4_hz", summary["bump_min_inner_rate_hz_for_1pct"].get("rk4"))
        bp = summary["braking_proxy"]
        row("braking_reference_stop_m", round(bp["reference_1_7680_stop_m"], 4))
        for hkey, r in bp["monolithic"].items():
            print("TOUR LOOP NUMERICS braking_monolithic h=%s stop_m=%.4f err_pct=%.4f"
                  % (hkey, r["stop_m"], r["err_pct"]))
        row("braking_abs_rate_sweep_err_pct", bp["abs_rate_sweep_err_pct"])
        row("braking_relax_rate_sweep_err_pct", bp["relax_rate_sweep_err_pct"])
        row("minimum_inner_rate", bp["minimum_inner_rate"])
        for name, rv in summary["multirate_schemes"].items():
            if name in ("mono_240", "mono_480", "mono_960", "mono_1920",
                        "fast960_abs120_drive60", "fast1920_abs240_drive120"):
                print("TOUR LOOP NUMERICS multirate scheme=%s contact_hz=%.0f abs_hz=%.0f "
                      "bump_err_pct=%.4f stop_err_pct=%.4f evals_per_wheel_s=%.0f"
                      % (name, rv["contact_hz"], rv["abs_hz"], rv["bump_err_pct"],
                         rv["stop_err_pct"], rv["evals_per_wheel_s"]))
        for k, rv in summary.get("yaw_relax_rate_sweep", {}).items():
            print("TOUR LOOP NUMERICS yaw_relax relax_hz=%s peak_yaw_err_pct=%.4f rise_err_ms=%.3f"
                  % (k, rv["peak_yaw_err_pct"], rv["rise_err_ms"]))
    if "sampling" in summary:
        sp = summary["sampling"]
        row("sampling_speed_mps", round(sp["speed_mps"], 4))
        row("contact_patch_chord_mean_m", round(sp["contact_patch_chord_mean_m"], 4))
        for hz in ("30", "240", "960", "1920"):
            print("TOUR LOOP NUMERICS sampling rate_hz=%s outer_frame_dist_m=%.4f "
                  "substep_dist_m=%.4f monolithic_dist_m=%.4f miss_5cm=%.4f miss_10cm=%.4f"
                  % (hz, sp["outer_frame_distance_m"][hz],
                     sp["substep_distance_m"][hz],
                     sp["monolithic_distance_m"][hz],
                     sp["miss_probability_single_ray"][hz]["0.050_m"],
                     sp["miss_probability_single_ray"][hz]["0.100_m"]))
        row("required_5cm", sp["required"]["5cm"])
        row("required_10cm", sp["required"]["10cm"])
        row("segment_sweep_960", sp["segment_sweep_960"])
        row("segment_sweep_240", sp["segment_sweep_240"])
        for probes, d in sp["footprint_probe_max_gap_m"].items():
            print("TOUR LOOP NUMERICS probe probes=%s max_gap_240=%.4f max_gap_960=%.4f "
                  "max_gap_1920=%.4f"
                  % (probes, d["240"], d["960"], d["1920"]))
    if "mismatch" in summary:
        mm = summary["mismatch"]
        for k, v in mm["braking_averaged_outer"].items():
            if k in ("30", "60", "120", "240"):
                print("TOUR LOOP NUMERICS mismatch_braking outer_hz=%s stop_err_pct=%.4f"
                      % (k, v["stop_err_pct"]))
        for k, v in mm["kerb_qc_averaged_outer"].items():
            if k in ("30", "60", "120", "240"):
                print("TOUR LOOP NUMERICS mismatch_kerb_qc outer_hz=%s accel_err_pct=%.3f "
                      "travel_err_pct=%.3f"
                      % (k, v["accel_err_pct"], v["travel_err_pct"]))
        for k, v in mm["kerb_body_averaged_outer"].items():
            if k in ("30", "60", "120", "240"):
                print("TOUR LOOP NUMERICS mismatch_kerb_body outer_hz=%s heave_accel_err_pct=%.3f "
                      "pitch_err_pct=%.3f roll_err_pct=%.3f"
                      % (k, v["heave_accel_err_pct"], v["pitch_err_pct"], v["roll_err_pct"]))
        for k, v in mm["yaw_averaged_outer"].items():
            if k in ("30", "60", "120", "240"):
                print("TOUR LOOP NUMERICS mismatch_yaw outer_hz=%s peak_yaw_err_pct=%.4f "
                      "rise_err_ms=%.2f sideslip_err_pct=%.4f"
                      % (k, v["peak_yaw_err_pct"], v["rise_err_ms"],
                         v["sideslip_err_pct"]))
        row("mismatch_max_abs_30_240", mm["max_abs_errors_30_240"])
        row("force_application_recommendation", mm["recommendation"]["apply_forces"])
    if "damping_stability" in summary:
        ds = summary["damping_stability"]
        for k, v in ds["production_damping_retention_error_pct"].items():
            if k in ("30", "60", "120", "240", "960"):
                print("TOUR LOOP NUMERICS angular_damping rate_hz=%s retention_err_pct=%.4f"
                      % (k, v))
        for k, v in ds["quaternion_error_deg_10s"].items():
            if k in ("30", "60", "120", "240", "960"):
                print("TOUR LOOP NUMERICS quaternion rate_hz=%s orientation_err_deg_10s=%.5f"
                      % (k, v))
        for k, v in ds["rigidbody_orientation_error_deg_5s"].items():
            if k in ("30", "240", "960"):
                print("TOUR LOOP NUMERICS rigidbody rate_hz=%s orientation_err_deg_5s=%.3f"
                      % (k, v))
        det = summary["determinism"]
        row("det_repeat_bit_identical", det["repeat_same_rate_bit_identical"])
        row("det_same_inner_h_grouping", det["same_inner_h_outer_grouping"])
        row("det_outer_clock_bit_identical", det["outer_clock_bit_identical"])
        row("det_nondivisor", det["nondivisor_outer_frames"])
        row("det_force_sum_32", det["force_sum_32"])
    if "recommendation" in summary:
        for key, value in summary["recommendation"].items():
            row("recommendation_%s" % key, value)
    print("TOUR LOOP NUMERICS ================================================================")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json-out", type=Path, default=DEFAULT_JSON,
                        help="JSON results path (default: %(default)s)")
    parser.add_argument("--only", default="",
                        help="comma list of experiments to run (exp1..exp5)")
    args = parser.parse_args()
    t0 = time.time()
    only = [s.strip().lower() for s in args.only.split(",") if s.strip()]
    results = {
        "meta": {
            "title": "UnrealTour Step 1 physics-loop numerical study",
            "script": "Tools/PhysicsLoopNumerics.py",
            "python": sys.version.split()[0],
            "standard_library_only": True,
            "inner_step_s": INNER_STEP,
            "parameters": {
                "inner_step_s": INNER_STEP,
                "mass_kg": MASS,
                "gravity_mps2": GRAVITY,
                "wheel_radius_m": WHEEL_RADIUS,
                "wheelbase_m": WHEELBASE,
                "track_m": TRACK,
                "corner_mass_kg": CORNER_MASS,
                "k_susp_N_per_m": K_SUSP,
                "damper_linear_Ns_per_m": DAMPER_C_LINEAR,
                "arb_front_N_per_m": ARB_FRONT,
                "arb_rear_N_per_m": ARB_REAR,
                "tire_k_N_per_m": TIRE_K,
                "tire_c_Ns_per_m": TIRE_C,
                "unsprung_mass_kg": UNSPRUNG_MASS,
                "inertia_kgm2_xx_yy_zz": [IXX, IYY, IZZ],
                "relax_long_m": RELAX_LONG_M,
                "relax_lat_m": RELAX_LAT_M,
            },
        }
    }
    if not only or "exp1" in only:
        results["experiment1_integrators"] = experiment1()
    if not only or "exp2" in only:
        results["experiment2_rates"] = experiment2()
    if not only or "exp3" in only:
        results["experiment3_sampling"] = experiment3()
    if not only or "exp4" in only:
        results["experiment4_mismatch"] = experiment4()
    if not only or "exp5" in only:
        results["experiment5_stability_determinism"] = experiment5()
    results["meta"]["runtime_s"] = round(time.time() - t0, 3)
    summary = build_summary(results)
    results["summary"] = summary
    args.json_out.parent.mkdir(parents=True, exist_ok=True)
    args.json_out.write_text(json.dumps(results, indent=2, sort_keys=False))
    print("TOUR NUM JSON written: %s" % args.json_out)
    print("TOUR NUM runtime_s=%.2f" % results["meta"]["runtime_s"])
    print_summary(summary)


if __name__ == "__main__":
    main()
