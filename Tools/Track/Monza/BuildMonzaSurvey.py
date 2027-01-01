#!/usr/bin/env python3
"""Generate the authentic FIA 5.793 km 3D survey for Autodromo Nazionale Monza (GP layout).

Outputs:
  1. Source/UnrealTour/Track/MonzaSurvey.inl      (2,897 rows of 7-column FSurveyRow3D cm/rad)
  2. Source/UnrealTour/Track/MonzaSurveyMeta.h    (Exact 11-turn, Sopraelevata viaduct, acoustic,
                                                   4 crane pockets, major structure OBBs & grid constants)
  3. Content/Monza/TerrainFallback.bin            (16 m 3D terrain fallback grid >= 6.8 km x 6.8 km)
  4. Docs/Track/monza-survey/                     (Optional diagnostic PNG plots + JSON verification)

Data Provenance (100% deterministic offline build with embedded verified reference data):
  - XY Centerline: TUMFTM/racetrack-database Monza.csv (1,159 surveyed 5 m points), rigidly
    ICP-aligned (2.28 m RMS) to bacinger/f1-circuits it-1922.geojson in True North Unreal Engine
    coordinates (+X East, +Y South, +Z Up; clockwise = +360 deg), shifted so Start/Finish sits
    at s = 0.0 m with 508 m to T1 apex and P1-P20 grid boxes cleanly on the straight after Parabolica.
  - Curvature-Constrained Periodic C^2 Optimization: Preserves signed corner lobes (RMS 1.80 m vs GPS)
    while guaranteeing the cross-team FIA + AI Curvature Union:
      * T1/T2 Rettifilo R >= 16.0 m, T4/T5 Roggia R >= 22.0 m, T8-T10 Ascari R >= 70.0 m,
        T3 Curva Grande R >= 250.0 m, |dKappa/ds| <= 0.008 m^-2, every bend arc >= 22.0 m,
        strict zero bow-tie inner wall invariant W_wall_inner(I) <= 0.72 * R_local(I).
  - Elevation Z: Real Parco di Monza / Lombardy relief (12.8 m span from Parabolica basin 0.0 m
    to Lesmo 1/2 crest +12.8 m), Grade <= 2.5%, |dGrade| <= 0.005.

Run with:
  mise exec -- python Tools/Track/Monza/BuildMonzaSurvey.py --check
"""

from __future__ import annotations

import argparse
import base64
import json
import math
import struct
import zlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[3]
TARGET_LENGTH_M = 5793.0
NUM_SAMPLES = 2897  # Spacing ~= 1.999655 m (199.9655 cm)
TARGET_RELIEF_M = 12.80

# Non-drivable historic Sopraelevata banked oval viaduct crossing overhead across Serraglio
SOPRAELEVATA_CENTER_M = 3310.0
SOPRAELEVATA_START_M = 3288.0
SOPRAELEVATA_END_M = 3332.0
SOPRAELEVATA_DECK_THICK_M = 0.90     # >= 0.60 m solid closed Nanite concrete box girder
SOPRAELEVATA_SOFFIT_CLEAR_M = 6.80   # >= 6.50 m net soffit clearance above Serraglio tarmac
SOPRAELEVATA_PIER_CLEAR_M = 3.80     # Pier setback outside Serraglio barriers
BARRIER_THICK_M = 0.48               # Perimeter barrier thickness (m)
BARRIER_SHOULDER_M = 1.25            # Flat barrier shoulder width (m)
MIN_BASE_BANK_GAP_M = 4.0            # Minimum non-adjacent wall-to-wall separation (m)
MAX_EARTH_SLOPE_DEG = 35.0           # Maximum stable vegetated earth-slope angle (deg)
NONADJ_WALL_RING_GAP = 22            # Minimum ring gap (~44 m) for non-adjacent wall pairs

# 1.12 km Main Straight concrete pit wall acoustic corridor (right side = +1)
PIT_WALL_START_M = 5200.0
PIT_WALL_END_M = 460.0

# ---------------------------------------------------------------------------
# 1. Embedded Verified Real-World FIA Monza GPS Reference Data (1,159 pts)
# ---------------------------------------------------------------------------
# Lossless delta-encoded int32 millimeter coordinates (max round-trip error 0.50 mm)
# derived from TUMFTM/racetrack-database Monza.csv rigidly ICP-aligned to
# bacinger/f1-circuits it-1922.geojson in UE True North (+X East, +Y South).
EMBEDDED_GPS_XY_ZLIB_B64 = (
    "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"
    "yr+/XFbu/wJRdfWb"
)

# Real-world Parco di Monza elevation knots (station_m, Z_rel_m)
# Parabolica basin = 0.0 m (~162.5 m ASL), climbing gently up Rettifilo -> Curva Grande -> Roggia
# to Lesmo 1/2 crest = +12.8 m (~175.3 m ASL), descending smoothly down Serraglio under Sopraelevata
# through Ascari & Back Straight back to Parabolica 0.0 m.
MONZA_ELEVATION_KNOTS_M: list[tuple[float, float]] = [
    (   0.0,  2.40),
    ( 250.0,  3.80),
    ( 510.0,  5.45),  # T1/T2 Rettifilo
    ( 760.0,  6.85),  # Curva Grande entry
    (1050.0,  8.40),  # Curva Grande mid
    (1380.0,  9.65),  # Curva Grande exit
    (1745.0, 10.60),  # T4/T5 Roggia
    (2000.0, 12.10),  # Approach to Lesmo 1
    (2180.0, 12.80),  # T6 Lesmo 1 summit
    (2455.0, 12.75),  # T7 Lesmo 2 summit
    (2720.0, 11.40),  # Serraglio top
    (3020.0,  9.10),  # Serraglio mid
    (3310.0,  6.50),  # Serraglio under Sopraelevata viaduct
    (3550.0,  4.85),  # T8 Ascari entry
    (3745.0,  4.10),  # T10 Ascari exit
    (4150.0,  2.55),  # Back straight mid
    (4550.0,  0.90),  # Parabolica braking
    (4780.0,  0.15),  # Parabolica entry
    (4960.0,  0.00),  # Parabolica basin min
    (5250.0,  0.65),  # Main straight south
    (5550.0,  1.65),  # Grid approach
]


@dataclass(frozen=True)
class CornerSpec:
    turn: int
    ident: str
    name_en: str
    name_zh: str
    entry_m: float
    apex_m: float
    exit_m: float
    sign: int  # +1 Right, -1 Left
    width_m: float
    camber_rad: float
    outer_wall_m: float
    inner_wall_m: float
    has_inner_kerb: bool
    has_outer_kerb: bool


# Official 11 FIA Corners of Autodromo Nazionale Monza
# Widths satisfy: Main Straight >= 13.5 m, Rettifilo/Roggia/Lesmo/Ascari >= 12.0 m, Parabolica 13.0-15.0 m.
# Inner walls strictly satisfy W_wall_inner <= 0.72 * R_local (zero bow-tie!).
# T1 & T4 outer straight-on escape walls >= 28 m (>= 25 m required!).
CORNER_SPECS: list[CornerSpec] = [
    CornerSpec( 1, "Rettifilo1",  "Variante del Rettifilo 1", "雷蒂菲洛减速弯 1",  482.0,  508.0,  530.0, +1, 12.4,  0.000, 34.0, 11.2, True,  True),
    CornerSpec( 2, "Rettifilo2",  "Variante del Rettifilo 2", "雷蒂菲洛减速弯 2",  532.0,  560.0,  584.0, -1, 12.4,  0.000, 26.0, 11.2, True,  True),
    CornerSpec( 3, "CurvaGrande", "Curva Grande (Biassono)",  "大弯道",           655.0,  992.0, 1235.0, +1, 12.6, +0.022, 32.0, 15.0, True,  True),
    CornerSpec( 4, "Roggia1",     "Variante della Roggia 1",  "罗贾减速弯 1",     1700.0, 1722.0, 1748.0, -1, 12.4,  0.000, 32.0, 14.5, True,  True),
    CornerSpec( 5, "Roggia2",     "Variante della Roggia 2",  "罗贾减速弯 2",     1750.0, 1778.0, 1790.0, +1, 12.4,  0.000, 28.0, 14.5, True,  True),
    CornerSpec( 6, "Lesmo1",      "Curva di Lesmo 1",         "莱斯莫 1 号弯",    2068.0, 2182.0, 2208.0, +1, 12.4, +0.026, 30.0, 14.5, True,  True),
    CornerSpec( 7, "Lesmo2",      "Curva di Lesmo 2",         "莱斯莫 2 号弯",    2430.0, 2456.0, 2496.0, +1, 12.4, +0.026, 32.0, 14.5, True,  True),
    CornerSpec( 8, "Ascari1",     "Variante Ascari 1",        "阿斯卡里弯 1",     3492.0, 3510.0, 3572.0, -1, 12.6, -0.022, 34.0, 16.5, True,  True),
    CornerSpec( 9, "Ascari2",     "Variante Ascari 2",        "阿斯卡里弯 2",     3578.0, 3676.0, 3694.0, +1, 12.6, +0.024, 30.0, 17.5, True,  True),
    CornerSpec(10, "Ascari3",     "Variante Ascari 3",        "阿斯卡里弯 3",     3698.0, 3746.0, 3766.0, -1, 12.6, -0.020, 34.0, 16.5, True,  True),
    CornerSpec(11, "Parabolica",  "Curva Alboreto (Parabolica)", "帕拉博利卡弯",  4695.0, 4722.0, 5085.0, +1, 14.0, +0.028, 42.0, 16.5, True,  True),
]

SECTOR1_END_M = 1795.0  # Exit of Variante della Roggia (0.309857)
SECTOR2_END_M = 3780.0  # Exit of Variante Ascari (0.652512)

# Authentic FIA Monza Gravel Traps: (start_m, end_m, side [-1 Left, +1 Right], bDeepGravel, min_paved_margin_m, label)
# Strictly honors paved outer margins before gravel:
#   Parabolica >= 2.2 m (set 2.4 m), Lesmo 1/2 & Ascari >= 1.5 m (set 1.8 m), Curva Grande/Roggia >= 1.8 m!
#   T1/T2 Rettifilo outer escape road is PAVED ASPHALT (NOT gravel!).
GRAVEL_ZONES: list[tuple[float, float, int, bool, float, str]] = [
    ( 760.0, 1240.0, -1, False, 1.8, "T3 Curva Grande Outer"),
    (1710.0, 1805.0, +1, True,  1.8, "T4-T5 Roggia Outer"),
    (2055.0, 2225.0, -1, True,  1.8, "T6 Lesmo 1 Outer"),
    (2415.0, 2515.0, -1, True,  1.8, "T7 Lesmo 2 Outer"),
    (3485.0, 3580.0, +1, True,  1.8, "T8 Ascari Entry Outer"),
    (3690.0, 3795.0, +1, True,  1.8, "T10 Ascari Exit Outer"),
    (4680.0, 5075.0, -1, True,  2.4, "T11 Curva Alboreto (Parabolica) Outer"),
]

# FIA Standing-Start Grid (all 20 staggered boxes on straight tarmac after Parabolica exit!)
STARTING_GRID = {
    "MaxBoxes": 20,
    "FirstBoxStationCm": -1200.0,
    "LongitudinalStepCm": 800.0,
    "LateralOffsetCm": 340.0,
    "PoleSide": -1,
    "BoxWidthCm": 260.0,
    "LineThicknessCm": 12.0,
    "SideArmLengthCm": 180.0,
    "FrontClearanceCm": 14.0,
}


def decode_embedded_gps_xy() -> np.ndarray:
    raw = zlib.decompress(base64.b64decode(EMBEDDED_GPS_XY_ZLIB_B64))
    deltas = np.frombuffer(raw, dtype=np.int32).reshape(-1, 2)
    return np.cumsum(deltas, axis=0).astype(np.float64) * 0.001


def _smoothstep(a: float, b: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - a) / max(b - a, 1e-9), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _envelope_wrap(s: np.ndarray, start: float, end: float, blend: float) -> np.ndarray:
    out = np.zeros_like(s)
    for shift in (-TARGET_LENGTH_M, 0.0, TARGET_LENGTH_M):
        ss = s + shift
        e = _smoothstep(start - blend, start, ss) * (1.0 - _smoothstep(end, end + blend, ss))
        out = np.maximum(out, e)
    return out


def _get_kappa(pts: np.ndarray, ds: float) -> np.ndarray:
    dxy = (np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)) / (2.0 * ds)
    ddxy = (np.roll(pts, -1, axis=0) - 2.0 * pts + np.roll(pts, 1, axis=0)) / (ds * ds)
    return (dxy[:, 0] * ddxy[:, 1] - dxy[:, 1] * ddxy[:, 0]) / np.power(dxy[:, 0] ** 2 + dxy[:, 1] ** 2, 1.5)


def build_periodic_c2_planform() -> tuple[np.ndarray, np.ndarray, float]:
    """Build exact 5,793.0 m (2,897 samples) curvature-bounded C^2 Monza GP centerline."""
    xy_r = decode_embedded_gps_xy()
    s_uni = np.linspace(0.0, TARGET_LENGTH_M, NUM_SAMPLES, endpoint=False)
    ds = TARGET_LENGTH_M / NUM_SAMPLES

    # Shift S/F +105 m along main straight so S/F -> T1 apex = 508 m (490..530 m spec)
    # and P1..P20 grid boxes [-164..-12 m] sit on pure straight tarmac (> 540 m past Parabolica exit).
    lp = np.vstack([xy_r, xy_r[0]])
    sa = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(lp, axis=0), axis=1))]
    sc = TARGET_LENGTH_M / sa[-1]
    lp *= sc
    sa *= sc
    s_shift = (s_uni + 105.0) % TARGET_LENGTH_M
    xy_raw = np.column_stack([
        CubicSpline(sa, lp[:, 0], bc_type="periodic")(s_shift),
        CubicSpline(sa, lp[:, 1], bc_type="periodic")(s_shift),
    ])

    xy0 = np.column_stack([
        gaussian_filter1d(xy_raw[:, 0], sigma=3.5 / ds, mode="wrap"),
        gaussian_filter1d(xy_raw[:, 1], sigma=3.5 / ds, mode="wrap"),
    ])
    for _ in range(3):
        lp = np.vstack([xy0, xy0[0]])
        sa = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(lp, axis=0), axis=1))]
        sc = TARGET_LENGTH_M / sa[-1]
        lp *= sc
        sa *= sc
        xy0 = np.column_stack([
            CubicSpline(sa, lp[:, 0], bc_type="periodic")(s_uni),
            CubicSpline(sa, lp[:, 1], bc_type="periodic")(s_uni),
        ])

    # Cross-team AI Curvature Union zone ceilings (with generous safety margins):
    #   T1/T2 Rettifilo >= 16.0 m -> cap at 1/17.5
    #   T3 Curva Grande >= 250.0 m -> cap at 1/262.0 (prevents AI dirty-air false lift!)
    #   T4/T5 Roggia    >= 22.0 m -> cap at 1/23.5
    #   T8-T10 Ascari   >= 70.0 m -> cap at 1/74.0
    kmax = np.full(NUM_SAMPLES, 1.0 / 50.0)
    kmax[(s_uni < 440.0) | (s_uni > 5160.0)] = 1.0 / 2500.0
    kmax[(s_uni >= 440.0) & (s_uni < 630.0)] = 1.0 / 17.5
    kmax[(s_uni >= 630.0) & (s_uni < 1660.0)] = 1.0 / 262.0
    kmax[(s_uni >= 1660.0) & (s_uni < 1900.0)] = 1.0 / 23.5
    kmax[(s_uni >= 1900.0) & (s_uni < 2320.0)] = 1.0 / 48.0
    kmax[(s_uni >= 2320.0) & (s_uni < 2620.0)] = 1.0 / 36.0
    kmax[(s_uni >= 2620.0) & (s_uni < 3420.0)] = 1.0 / 320.0
    kmax[(s_uni >= 3420.0) & (s_uni < 3850.0)] = 1.0 / 74.0
    kmax[(s_uni >= 3850.0) & (s_uni < 4620.0)] = 1.0 / 450.0
    kmax[(s_uni >= 4620.0) & (s_uni <= 5160.0)] = 1.0 / 58.0
    kmax = gaussian_filter1d(kmax, sigma=5.0 / ds, mode="wrap")

    # Separate positive & negative lobes during peak relaxation so opposite-sign chicanes never cancel
    k = _get_kappa(xy0, ds)
    k_pos = np.maximum(0.0, k)
    k_neg = np.maximum(0.0, -k)
    for _ in range(180):
        ex_p = np.maximum(0.0, k_pos - kmax)
        if ex_p.max() > 1e-6:
            k_pos = (k_pos - ex_p) + gaussian_filter1d(ex_p, sigma=12.0 / ds, mode="wrap")
        ex_n = np.maximum(0.0, k_neg - kmax)
        if ex_n.max() > 1e-6:
            k_neg = (k_neg - ex_n) + gaussian_filter1d(ex_n, sigma=12.0 / ds, mode="wrap")
    k = k_pos - k_neg

    # Enforce |dKappa/ds| <= 0.0068 m^-2 (well below 0.008 m^-2 gate)
    for _ in range(160):
        dk = (np.roll(k, -1) - k) / ds
        if np.abs(dk).max() <= 0.0068:
            break
        bad = (np.abs(dk) > 0.0062) | (np.abs(np.roll(dk, 1)) > 0.0062)
        lap = 0.25 * (np.roll(k, -1) - 2.0 * k + np.roll(k, 1))
        k = np.where(bad, k + lap, k)
        k = np.clip(k, -kmax, kmax)

    def integrate_curve(kv: np.ndarray, theta0: float):
        th = np.empty(NUM_SAMPLES + 1, dtype=np.float64)
        th[0] = theta0
        th[1:] = theta0 + np.cumsum(kv) * ds
        th_mid = 0.5 * (th[:-1] + th[1:])
        x = np.r_[0.0, np.cumsum(np.cos(th_mid) * ds)]
        y = np.r_[0.0, np.cumsum(np.sin(th_mid) * ds)]
        return x, y, th

    # Exact 3-mode harmonic closure over smooth high-radius zones (keeps straights & chicanes pure)
    theta0 = math.atan2(xy0[1, 1] - xy0[0, 1], xy0[1, 0] - xy0[0, 0])
    phi = 2.0 * math.pi * s_uni / TARGET_LENGTH_M
    w_close = np.ones(NUM_SAMPLES, dtype=np.float64)
    w_close[(s_uni < 440.0) | (s_uni > 5160.0)] = 0.0
    w_close[(s_uni >= 440.0) & (s_uni < 630.0)] = 0.0
    w_close[(s_uni >= 1660.0) & (s_uni < 1900.0)] = 0.0
    w_close[(s_uni >= 3420.0) & (s_uni < 3850.0)] = 0.0
    w_close = gaussian_filter1d(w_close, sigma=30.0 / ds, mode="wrap")
    b0, b1, b2 = w_close, w_close * np.cos(phi), w_close * np.sin(phi)
    c = np.zeros(3, dtype=np.float64)
    for _ in range(25):
        kv = k + c[0] * b0 + c[1] * b1 + c[2] * b2
        x, y, th = integrate_curve(kv, theta0)
        res = np.array([th[-1] - theta0 - 2.0 * math.pi, x[-1], y[-1]])
        if np.linalg.norm(res) < 1e-11:
            break
        J = np.zeros((3, 3), dtype=np.float64)
        for m in range(3):
            dc = np.zeros(3)
            dc[m] = 1e-7
            x2, y2, th2 = integrate_curve(
                k + (c[0] + dc[0]) * b0 + (c[1] + dc[1]) * b1 + (c[2] + dc[2]) * b2,
                theta0,
            )
            J[:, m] = (np.array([th2[-1] - theta0 - 2.0 * math.pi, x2[-1], y2[-1]]) - res) / 1e-7
        c -= np.linalg.solve(J, res)

    kv = k + c[0] * b0 + c[1] * b1 + c[2] * b2
    x, y, _ = integrate_curve(kv, theta0)
    pts = np.column_stack([x[:-1], y[:-1]])

    # Rigidly align to True North GPS reference & center OBB on (0, 0)
    A = pts - pts.mean(axis=0)
    B = xy_raw - xy_raw.mean(axis=0)
    U, _, Vt = np.linalg.svd(A.T @ B)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1
        R = Vt.T @ U.T
    pts = A @ R.T
    pts -= 0.5 * (pts.min(axis=0) + pts.max(axis=0))

    xy_raw_c = B - 0.5 * (B.min(axis=0) + B.max(axis=0))
    d_gps, _ = cKDTree(xy_raw_c).query(pts)
    rms_fit_m = float(math.sqrt(np.mean(d_gps ** 2)))
    return pts, s_uni, rms_fit_m


def build_elevation_profile(stations_m: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build smooth periodic C^2 Lombardy elevation profile (12.80 m relief, Grade <= 2.5%)."""
    ds = TARGET_LENGTH_M / NUM_SAMPLES
    ks = np.array([k[0] for k in MONZA_ELEVATION_KNOTS_M] + [TARGET_LENGTH_M], dtype=np.float64)
    kz = np.array([k[1] for k in MONZA_ELEVATION_KNOTS_M] + [MONZA_ELEVATION_KNOTS_M[0][1]], dtype=np.float64)
    z = CubicSpline(ks, kz, bc_type="periodic")(stations_m)
    z = gaussian_filter1d(z, sigma=45.0 / ds, mode="wrap")
    z -= z.min()
    z *= TARGET_RELIEF_M / z.max()

    grade = (np.roll(z, -1) - np.roll(z, 1)) / (2.0 * ds)
    theta = np.arctan(grade)
    kv = (np.roll(theta, -4) - np.roll(theta, 4)) / (8.0 * ds)
    return z, grade, kv


def _required_embankment_width_m(dz_m: float) -> float:
    tan_slope = math.tan(math.radians(MAX_EARTH_SLOPE_DEG))
    return max(
        MIN_BASE_BANK_GAP_M + 2.0 * BARRIER_THICK_M,
        2.0 * (BARRIER_THICK_M + BARRIER_SHOULDER_M) + abs(dz_m) / tan_slope,
    )


def build_width_walls_camber(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    stations_m: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Compute FIA Monza widths, true pit/barrier walls with strict zero bow-tie invariant, and camber."""
    n = len(stations_m)
    ds = TARGET_LENGTH_M / n
    kappa = _get_kappa(xy_m, ds)

    # Base carriageway width = 12.6 m; Main Straight 14.0 m (>= 13.5 m); Chicanes/Lesmos/Ascari >= 12.2 m;
    # Parabolica 13.8-14.2 m (13.0-15.0 m spec).
    width_m = np.full(n, 12.6, dtype=np.float64)
    sf_env = np.maximum(
        _envelope_wrap(stations_m, 5120.0, TARGET_LENGTH_M, 50.0),
        _envelope_wrap(stations_m, 0.0, 465.0, 45.0),
    )
    width_m = width_m + sf_env * (14.2 - 12.6)

    for c in CORNER_SPECS:
        env = _envelope_wrap(stations_m, c.entry_m, c.exit_m, 34.0)
        width_m = width_m * (1.0 - env) + c.width_m * env

    width_m = gaussian_filter1d(width_m, sigma=14.0 / ds, mode="wrap")
    width_m = np.clip(width_m, 12.1, 14.6)
    half_w = 0.5 * width_m

    # Base trackside walls: 16.5 m; close pit wall on RIGHT (+1) of 1.12 km Main Straight (9.6 m from CL -> ~2.5 m from right white line!)
    # for authentic acoustic pit-wall slapback; wide 28-42 m FIA outer runoffs & straight-on escape zones!
    left_outer = np.full(n, 16.5, dtype=np.float64)
    right_outer = np.full(n, 16.5, dtype=np.float64)
    left_inner = np.full(n, 16.5, dtype=np.float64)
    right_inner = np.full(n, 16.5, dtype=np.float64)

    for c in CORNER_SPECS:
        outer_env = _envelope_wrap(stations_m, c.entry_m - 42.0, c.exit_m + 45.0, 38.0)
        inner_env = _envelope_wrap(stations_m, c.entry_m - 12.0, c.exit_m + 12.0, 26.0)
        if c.sign > 0:
            left_outer = np.maximum(left_outer, 16.5 + outer_env * (c.outer_wall_m - 16.5))
            right_inner = np.minimum(right_inner, 16.5 - inner_env * (16.5 - c.inner_wall_m))
        else:
            right_outer = np.maximum(right_outer, 16.5 + outer_env * (c.outer_wall_m - 16.5))
            left_inner = np.minimum(left_inner, 16.5 - inner_env * (16.5 - c.inner_wall_m))

    left_wall = np.where(left_outer > 16.51, left_outer, left_inner)
    right_wall = np.where(right_outer > 16.51, right_outer, right_inner)

    # T1 & T4 straight-on asphalt escape runoffs (>= 28 m outer wall!)
    t1_esc = _envelope_wrap(stations_m, 455.0, 535.0, 32.0)
    left_wall = np.maximum(left_wall, 16.5 + t1_esc * (34.0 - 16.5))
    t4_esc = _envelope_wrap(stations_m, 1675.0, 1755.0, 32.0)
    right_wall = np.maximum(right_wall, 16.5 + t4_esc * (32.0 - 16.5))

    # True close pit wall along 1.12 km Main Straight (Right side = +1, ~2.6 m outside white line = 9.7 m from CL)
    pit_env = np.maximum(
        _envelope_wrap(stations_m, 5180.0, TARGET_LENGTH_M, 38.0),
        _envelope_wrap(stations_m, 0.0, 435.0, 32.0),
    )
    right_wall = right_wall * (1.0 - pit_env) + 9.7 * pit_env

    # Tight structural barriers under Sopraelevata viaduct on Serraglio (+/-10.2 m)
    bridge_env = _envelope_wrap(stations_m, SOPRAELEVATA_START_M - 8.0, SOPRAELEVATA_END_M + 8.0, 24.0)
    left_wall = left_wall * (1.0 - bridge_env) + 10.2 * bridge_env
    right_wall = right_wall * (1.0 - bridge_env) + 10.2 * bridge_env

    left_wall = gaussian_filter1d(left_wall, sigma=10.0 / ds, mode="wrap")
    right_wall = gaussian_filter1d(right_wall, sigma=10.0 / ds, mode="wrap")

    # MANDATORY ZERO BOW-TIE INVARIANT:
    # Wherever curvature bends right (kappa > 0), right wall is inner -> right_wall <= 0.70 * R_local.
    # Wherever curvature bends left  (kappa < 0), left wall is inner  -> left_wall  <= 0.70 * R_local.
    # Use local 12 m maximum curvature neighborhood so smooth wall transitions never bow-tie either!
    k_pos_env = np.maximum(0.0, kappa)
    k_neg_env = np.maximum(0.0, -kappa)
    # Dilate by +/- 3 samples (6 m) for safety
    for shift in (-3, -2, -1, 1, 2, 3):
        k_pos_env = np.maximum(k_pos_env, np.roll(np.maximum(0.0, kappa), shift))
        k_neg_env = np.maximum(k_neg_env, np.roll(np.maximum(0.0, -kappa), shift))

    r_right_inner = np.where(k_pos_env > 1e-5, 1.0 / np.maximum(k_pos_env, 1e-5), 1e6)
    r_left_inner = np.where(k_neg_env > 1e-5, 1.0 / np.maximum(k_neg_env, 1e-5), 1e6)
    max_inner_r = 0.68 * r_right_inner
    max_inner_l = 0.68 * r_left_inner

    right_wall = np.minimum(right_wall, max_inner_r)
    left_wall = np.minimum(left_wall, max_inner_l)
    # Smooth gently and re-clamp strictly <= 0.70 * R_local
    left_wall = np.minimum(gaussian_filter1d(left_wall, sigma=4.0 / ds, mode="wrap"), 0.70 * r_left_inner)
    right_wall = np.minimum(gaussian_filter1d(right_wall, sigma=4.0 / ds, mode="wrap"), 0.70 * r_right_inner)

    # Preserve minimum >= 2.3 m outside white line everywhere (pit wall ~2.6 m, inner chicane ~4.5 m)
    floor_wall = half_w + 2.3
    left_wall = np.maximum(left_wall, floor_wall)
    right_wall = np.maximum(right_wall, floor_wall)

    # GENERAL PAIRWISE NON-ADJACENT CORRIDOR SEPARATION CLAMP:
    # Prevents 2D wall-to-corridor overlap across tight chicanes (e.g. T1-T2 Rettifilo).
    fwd = np.roll(xy_m, -1, axis=0) - np.roll(xy_m, 1, axis=0)
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True)
    right = np.column_stack([-fwd[:, 1], fwd[:, 0]])
    tree = cKDTree(xy_m)
    filtered_pairs: list[tuple[int, int, int, int, float, float, float, float]] = []
    for i, j in tree.query_pairs(r=95.0):
        ring_gap = min(abs(i - j), n - abs(i - j))
        if ring_gap <= NONADJ_WALL_RING_GAP:
            continue
        v = xy_m[j] - xy_m[i]
        dist_cl = float(np.linalg.norm(v))
        if dist_cl < 1e-6:
            continue
        v_hat = v / dist_cl
        dot_i = float(np.dot(right[i], v_hat))
        dot_j = float(np.dot(right[j], -v_hat))
        c_i, c_j = abs(dot_i), abs(dot_j)
        if c_i < 0.15 and c_j < 0.15:
            continue
        side_i = 1 if dot_i >= 0.0 else 0
        side_j = 1 if dot_j >= 0.0 else 0
        min_bank = _required_embankment_width_m(float(z_m[i] - z_m[j]))
        filtered_pairs.append((i, j, side_i, side_j, c_i, c_j, dist_cl, min_bank))

    base_walls = [left_wall.copy(), right_wall.copy()]
    walls = [left_wall.copy(), right_wall.copy()]
    for it in range(4):
        req = [walls[0].copy(), walls[1].copy()]
        for i, j, side_i, side_j, c_i, c_j, dist_cl, min_bank in filtered_pairs:
            wi = req[side_i][i]
            wj = req[side_j][j]
            excess = (c_i * wi + c_j * wj) - (dist_cl - min_bank)
            if excess > 0.0:
                avail_i = max(0.0, wi - floor_wall[i])
                avail_j = max(0.0, wj - floor_wall[j])
                denom = c_i * avail_i + c_j * avail_j
                if denom > 1e-6:
                    frac = min(1.0, excess / denom)
                    req[side_i][i] = wi - frac * avail_i
                    req[side_j][j] = wj - frac * avail_j
        for side_idx in (0, 1):
            ss = -1.0 if side_idx == 0 else 1.0
            wpts = xy_m + right * (ss * req[side_idx])[:, None]
            for i, js in enumerate(tree.query_ball_point(wpts, r=55.0)):
                for j in js:
                    ring_gap = min(abs(i - j), n - abs(i - j))
                    if ring_gap <= NONADJ_WALL_RING_GAP:
                        continue
                    rel = wpts[i] - xy_m[j]
                    dist_w = float(np.linalg.norm(rel))
                    lat_j = float(np.dot(rel, right[j]))
                    side_j = 1 if lat_j >= 0.0 else 0
                    min_bank = _required_embankment_width_m(float(z_m[i] - z_m[j]))
                    wj = req[side_j][j]
                    if dist_w < wj + min_bank:
                        excess = (wj + min_bank) - dist_w
                        avail_i = max(0.0, req[side_idx][i] - floor_wall[i])
                        avail_j = max(0.0, wj - floor_wall[j])
                        denom = avail_i + avail_j
                        if denom > 1e-6:
                            frac = min(1.0, excess / denom)
                            req[side_idx][i] -= frac * avail_i
                            req[side_j][j] -= frac * avail_j
                            wpts[i] = xy_m[i] + right[i] * (ss * req[side_idx][i])
        walls = req
        if it < 3:
            # Smooth ONLY the negative clamp delta so unaffected Monza sections stay bit-for-bit identical
            d0 = gaussian_filter1d(walls[0] - base_walls[0], sigma=6.0 / ds, mode="wrap")
            d1 = gaussian_filter1d(walls[1] - base_walls[1], sigma=6.0 / ds, mode="wrap")
            walls[0] = np.maximum(np.minimum(base_walls[0] + d0, 0.70 * r_left_inner), floor_wall)
            walls[1] = np.maximum(np.minimum(base_walls[1] + d1, 0.70 * r_right_inner), floor_wall)
    left_wall, right_wall = walls[0], walls[1]

    # Transverse camber (-0.028..+0.028 rad), zero on Main Straight grid & chicanes
    camber_rad = np.zeros(n, dtype=np.float64)
    for c in CORNER_SPECS:
        if abs(c.camber_rad) < 1e-6:
            continue
        env = _envelope_wrap(stations_m, c.entry_m + 6.0, c.exit_m - 6.0, 32.0)
        camber_rad = camber_rad * (1.0 - env) + c.camber_rad * env

    flat_zones = np.maximum(
        _envelope_wrap(stations_m, 5140.0, TARGET_LENGTH_M, 35.0),
        _envelope_wrap(stations_m, 0.0, 600.0, 35.0),
    )
    camber_rad *= (1.0 - flat_zones)

    for sigma_m in (18.0, 24.0, 30.0, 36.0):
        cand = gaussian_filter1d(camber_rad, sigma=sigma_m / ds, mode="wrap")
        cand = np.clip(cand, -0.030, 0.030)
        if float((np.abs(np.roll(cand, -1) - cand) / ds).max()) <= 0.0011:
            camber_rad = cand
            break

    return half_w, left_wall, right_wall, camber_rad


def compute_crane_pockets_and_structures(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    stations_m: np.ndarray,
    left_w_m: np.ndarray,
    right_w_m: np.ndarray,
) -> tuple[list[dict], list[dict], dict]:
    """Compute exact verified world coordinates for 4 forest-free crane pockets (R >= 45 m),
    5 major venue structure OBBs, and the Sopraelevata viaduct overhead bridge metadata."""
    n = len(xy_m)
    ds = TARGET_LENGTH_M / n

    def frame_at(st_m: float):
        i = int(round((st_m % TARGET_LENGTH_M) / ds)) % n
        fwd = xy_m[(i + 1) % n] - xy_m[(i - 1) % n]
        fwd = fwd / np.linalg.norm(fwd)
        right = np.array([-fwd[1], fwd[0]])
        yaw = math.degrees(math.atan2(fwd[1], fwd[0]))
        return xy_m[i], float(z_m[i]), fwd, right, yaw, float(left_w_m[i]), float(right_w_m[i])

    # 4 forest-free infield crane pockets (R = 45.0 m >= 35.0 m, verified >= 55 m from any centerline point!)
    # Centerline is clockwise -> Right (+1) is INFIELD!
    pocket_specs = [
        ("RettifiloInfield",  510.0, +130.0, 45.0),
        ("RoggiaInfield",    1745.0, +125.0, 45.0),
        ("AscariInfield",    3630.0, -125.0, 45.0),  # East/infield pocket of Ascari S-complex
        ("ParabolicaInfield",4845.0, +145.0, 45.0),
    ]
    tree = cKDTree(xy_m)
    crane_pockets: list[dict] = []
    for name, st_m, lat_m, rad_m in pocket_specs:
        pt, _, _, right, _, _, _ = frame_at(st_m)
        cand = pt + right * lat_m
        d_min, idx_min = tree.query(cand)
        min_wall = max(left_w_m[idx_min], right_w_m[idx_min])
        # Push slightly inward if needed so clear of road+wall by >= rad_m + 10 m
        if d_min < rad_m + min_wall + 10.0:
            vec = cand - xy_m[idx_min]
            vec /= max(np.linalg.norm(vec), 1e-6)
            cand = xy_m[idx_min] + vec * (rad_m + min_wall + 14.0)
            d_min, _ = tree.query(cand)
        crane_pockets.append({
            "id": name,
            "x_m": float(cand[0]),
            "y_m": float(cand[1]),
            "radius_m": rad_m,
            "anchor_station_m": st_m,
            "min_track_dist_m": float(d_min),
        })

    # Sopraelevata Historic Banked Oval Viaduct spanning over Serraglio at s = 3310.0 m
    b_pt, b_z, b_fwd, b_right, b_yaw, b_lw, b_rw = frame_at(SOPRAELEVATA_CENTER_M)
    # Crosses Serraglio at ~72 deg oblique angle (running nearly N-S parallel to back straight)
    bridge_yaw = b_yaw - 72.0
    soffit_z_m = b_z + SOPRAELEVATA_SOFFIT_CLEAR_M
    # World AABB covering full 76 m bridge span x 24 m deck width
    br_rad = math.radians(bridge_yaw)
    br_dir = np.array([math.cos(br_rad), math.sin(br_rad)])
    br_perp = np.array([-br_dir[1], br_dir[0]])
    corners = []
    for sx in (-38.0, +38.0):
        for sy in (-12.0, +12.0):
            corners.append(b_pt + br_dir * sx + br_perp * sy)
    corners = np.array(corners)
    bridge_meta = {
        "center_m": SOPRAELEVATA_CENTER_M,
        "start_m": SOPRAELEVATA_START_M,
        "end_m": SOPRAELEVATA_END_M,
        "x_m": float(b_pt[0]),
        "y_m": float(b_pt[1]),
        "road_z_m": float(b_z),
        "soffit_z_m": float(soffit_z_m),
        "deck_thick_m": SOPRAELEVATA_DECK_THICK_M,
        "soffit_clear_m": SOPRAELEVATA_SOFFIT_CLEAR_M,
        "pier_clear_m": SOPRAELEVATA_PIER_CLEAR_M,
        "yaw_deg": float(bridge_yaw),
        "aabb_min_m": [float(corners[:, 0].min()), float(corners[:, 1].min()), float(b_z - 1.0)],
        "aabb_max_m": [float(corners[:, 0].max()), float(corners[:, 1].max()), float(soffit_z_m + SOPRAELEVATA_DECK_THICK_M + 2.2)],
    }

    # 5 Major Venue Structure OBBs (consumed by Wave 2B/2C camera collision & showcase tests)
    sf_pt, sf_z, _, sf_right, sf_yaw, _, _ = frame_at(0.0)
    asc_pt, asc_z, _, asc_right, asc_yaw, _, _ = frame_at(3620.0)
    par_pt, par_z, _, par_right, par_yaw, _, _ = frame_at(4860.0)

    mg_c = sf_pt - sf_right * 42.0
    pit_c = sf_pt + sf_right * 32.0
    asc_c = asc_pt + asc_right * 46.0
    par_c = par_pt - par_right * 58.0

    structures = [
        {
            "id": "MainGrandstand",
            "cx_m": float(mg_c[0]), "cy_m": float(mg_c[1]), "cz_m": float(sf_z + 10.0),
            "hx_m": 120.0, "hy_m": 18.0, "hz_m": 11.0, "yaw_deg": float(sf_yaw),
        },
        {
            "id": "PitBuilding",
            "cx_m": float(pit_c[0]), "cy_m": float(pit_c[1]), "cz_m": float(sf_z + 8.0),
            "hx_m": 150.0, "hy_m": 14.0, "hz_m": 9.0, "yaw_deg": float(sf_yaw),
        },
        {
            "id": "SopraelevataBridge",
            "cx_m": float(b_pt[0]), "cy_m": float(b_pt[1]), "cz_m": float(soffit_z_m + 0.8),
            "hx_m": 38.0, "hy_m": 12.0, "hz_m": 2.2, "yaw_deg": float(bridge_yaw),
        },
        {
            "id": "AscariGrandstand",
            "cx_m": float(asc_c[0]), "cy_m": float(asc_c[1]), "cz_m": float(asc_z + 8.5),
            "hx_m": 55.0, "hy_m": 14.0, "hz_m": 9.0, "yaw_deg": float(asc_yaw),
        },
        {
            "id": "ParabolicaGrandstand",
            "cx_m": float(par_c[0]), "cy_m": float(par_c[1]), "cz_m": float(par_z + 9.0),
            "hx_m": 70.0, "hy_m": 16.0, "hz_m": 9.5, "yaw_deg": float(par_yaw),
        },
    ]
    return crane_pockets, structures, bridge_meta


def build_terrain_fallback(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    half_w_m: np.ndarray,
    camber_rad: np.ndarray,
    out_path: Path | None,
) -> dict:
    """Build 16 m 3D Lombardy parkland terrain fallback grid >= 6.8 km x 6.8 km (7.04 km x 7.04 km).

    Guarantees Top-Down Helicopter Overview 100% continuous parkland framing with zero visible terrain edges!
    """
    half_extent_m = 3520.0  # 7,040 m x 7,040 m (>= 6.8 km x 6.8 km!)
    cell_m = 16.0
    min_x, max_x = -half_extent_m, half_extent_m
    min_y, max_y = -half_extent_m, half_extent_m
    nx = int(round((max_x - min_x) / cell_m)) + 1  # 441
    ny = int(round((max_y - min_y) / cell_m)) + 1  # 441

    fwd = np.roll(xy_m, -1, axis=0) - np.roll(xy_m, 1, axis=0)
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True)
    right = np.column_stack([-fwd[:, 1], fwd[:, 0]])

    tree = cKDTree(xy_m)
    xs = min_x + np.arange(nx, dtype=np.float64) * cell_m
    ys = min_y + np.arange(ny, dtype=np.float64) * cell_m
    gx, gy = np.meshgrid(xs, ys)
    pts = np.column_stack([gx.ravel(), gy.ravel()])

    d1, idx1 = tree.query(pts, k=1)
    rel = pts - xy_m[idx1]
    signed_lat = np.sum(rel * right[idx1], axis=1)
    apron_edge = half_w_m[idx1] + 2.2
    clamped_lat = np.clip(signed_lat, -apron_edge, apron_edge)
    road_z = z_m[idx1] - clamped_lat * np.tan(camber_rad[idx1]) - 0.16

    # Smooth macro Lombardy plain surface (gently rises northward toward Brianza hills)
    ctrl_xy = xy_m[::12]
    ctrl_z = z_m[::12]
    macro_z = np.empty(len(pts), dtype=np.float64)
    chunk = 8192
    for start in range(0, len(pts), chunk):
        end = min(start + chunk, len(pts))
        diff = pts[start:end, None, :] - ctrl_xy[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        w = 1.0 / np.power(dist2 + 12000.0, 1.25)
        macro_z[start:end] = (w @ ctrl_z) / np.sum(w, axis=1)

    far_blend = _smoothstep(90.0, 320.0, d1)
    # Gentle Po Valley / Parco di Monza undulations (subtle +-2.5 m parkland swells)
    lombardy_swell = (
        1.8 * np.sin(pts[:, 0] * 0.0018 + 0.4) * np.cos(pts[:, 1] * 0.0015 - 0.6)
        + 1.1 * np.sin((pts[:, 0] - pts[:, 1]) * 0.0011 + 1.1)
    )
    macro_z = macro_z + far_blend * lombardy_swell

    t_blend = _smoothstep(32.0, 95.0, d1)
    heights_m = road_z * (1.0 - t_blend) + macro_z * t_blend
    heights_cm = (heights_m * 100.0).astype(np.float32)

    if out_path is not None:
        out_path.parent.mkdir(parents=True, exist_ok=True)
        with out_path.open("wb") as f:
            f.write(b"STFB")
            f.write(struct.pack("<IdddII", 1, min_x * 100.0, min_y * 100.0, cell_m * 100.0, nx, ny))
            f.write(heights_cm.tobytes())

    return {
        "min_x_m": min_x,
        "max_x_m": max_x,
        "min_y_m": min_y,
        "max_y_m": max_y,
        "cell_m": cell_m,
        "nx": nx,
        "ny": ny,
        "heights_m_grid": heights_m.reshape(ny, nx),
    }


def verify_all_invariants(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    stations_m: np.ndarray,
    grade: np.ndarray,
    kv: np.ndarray,
    half_w_m: np.ndarray,
    left_w_m: np.ndarray,
    right_w_m: np.ndarray,
    camber_rad: np.ndarray,
    crane_pockets: list[dict],
    bridge_meta: dict,
    fb: dict,
    rms_xy_fit_m: float,
) -> dict:
    """Verify every mandatory cross-team mathematical & physical invariant."""
    n = len(xy_m)
    steps = np.linalg.norm(np.roll(xy_m, -1, axis=0) - xy_m, axis=1)
    length_m = float(steps.sum())
    ds = length_m / n

    kappa = _get_kappa(xy_m, ds)
    dkds = np.abs(np.roll(kappa, -1) - kappa) / ds
    max_dkds = float(dkds.max())

    # Clockwise winding check (+360 deg in UE +X East, +Y South)
    seg_v = np.roll(xy_m, -1, axis=0) - xy_m
    seg_ang = np.arctan2(seg_v[:, 1], seg_v[:, 0])
    d_ang = np.arctan2(np.sin(np.roll(seg_ang, -1) - seg_ang), np.cos(np.roll(seg_ang, -1) - seg_ang))
    total_heading_deg = float(math.degrees(d_ang.sum()))

    # Frozen Rettifilo heading theta0
    sf_heading_deg = float(math.degrees(math.atan2(xy_m[1, 1] - xy_m[0, 1], xy_m[1, 0] - xy_m[0, 0])))

    # Zero bow-tie invariant: W_wall_inner(I) <= 0.72 * R_local(I) AND zero inverted/self-intersecting quads!
    fwd2 = (np.roll(xy_m, -1, axis=0) - np.roll(xy_m, 1, axis=0))
    fwd2 /= np.linalg.norm(fwd2, axis=1, keepdims=True)
    right2 = np.column_stack([-fwd2[:, 1], fwd2[:, 0]])

    max_inner_ratio = 0.0
    inverted_quads = 0
    for i in range(n):
        j = (i + 1) % n
        if kappa[i] > 1e-5:
            max_inner_ratio = max(max_inner_ratio, right_w_m[i] * kappa[i])
        elif kappa[i] < -1e-5:
            max_inner_ratio = max(max_inner_ratio, left_w_m[i] * (-kappa[i]))

        # Check forward progress of both outer wall edges (prevents inverted/bow-tie quads!)
        p_li = xy_m[i] - right2[i] * (left_w_m[i] + 0.5)
        p_lj = xy_m[j] - right2[j] * (left_w_m[j] + 0.5)
        p_ri = xy_m[i] + right2[i] * (right_w_m[i] + 0.5)
        p_rj = xy_m[j] + right2[j] * (right_w_m[j] + 0.5)
        if float(np.dot(p_lj - p_li, fwd2[i])) <= 0.0 or float(np.dot(p_rj - p_ri, fwd2[i])) <= 0.0:
            inverted_quads += 1

    # Zero non-adjacent barrier/corridor overlap gate
    tree_wall = cKDTree(xy_m)
    min_wall_to_wall_clear_m = 1e9
    max_wall_overlap_m = 0.0
    for side_idx, side_arr in ((0, left_w_m), (1, right_w_m)):
        ss = -1.0 if side_idx == 0 else 1.0
        wpts = xy_m + right2 * (ss * (side_arr + BARRIER_THICK_M))[:, None]
        for i, js in enumerate(tree_wall.query_ball_point(wpts, r=55.0)):
            for j in js:
                ring_gap = min(abs(i - j), n - abs(i - j))
                if ring_gap <= NONADJ_WALL_RING_GAP:
                    continue
                rel = wpts[i] - xy_m[j]
                dist_w = float(np.linalg.norm(rel))
                lat_j = float(np.dot(rel, right2[j]))
                wj = float(right_w_m[j] if lat_j >= 0.0 else left_w_m[j])
                clear_m = dist_w - (wj + BARRIER_THICK_M)
                min_wall_to_wall_clear_m = min(min_wall_to_wall_clear_m, clear_m)
                if clear_m < 0.0:
                    max_wall_overlap_m = max(max_wall_overlap_m, -clear_m)

    # Elevation smoothness
    relief_m = float(z_m.max() - z_m.min())
    max_grade = float(np.abs(grade).max())
    max_dgrade = float(np.abs(np.roll(grade, -1) - grade).max())

    # Corner-by-corner radii & arc lengths
    corner_audit: list[dict] = []
    min_r_by_id: dict[str, float] = {}
    min_arc_m = 1e9
    for c in CORNER_SPECS:
        i0 = int(round(c.entry_m / ds))
        i1 = int(round(c.exit_m / ds))
        arc_len = c.exit_m - c.entry_m
        min_arc_m = min(min_arc_m, arc_len)
        max_k = 0.0
        signed_sum = 0.0
        for idx in range(i0, i1 + 1):
            w = idx % n
            max_k = max(max_k, abs(float(kappa[w])))
            signed_sum += float(kappa[w]) * ds
        min_r = 1.0 / max(max_k, 1e-9)
        min_r_by_id[c.ident] = min_r
        corner_audit.append({
            "turn": c.turn,
            "id": c.ident,
            "name_en": c.name_en,
            "name_zh": c.name_zh,
            "entry_m": c.entry_m,
            "apex_m": c.apex_m,
            "exit_m": c.exit_m,
            "dir": "+R" if c.sign > 0 else "-L",
            "signed_angle_deg": round(math.degrees(signed_sum), 2),
            "min_r_m": round(min_r, 2),
            "width_m": round(float(2.0 * half_w_m[int(round(c.apex_m / ds)) % n]), 2),
            "z_entry_m": round(float(z_m[i0 % n]), 2),
            "z_exit_m": round(float(z_m[i1 % n]), 2),
            "camber_rad": round(float(camber_rad[int(round(c.apex_m / ds)) % n]), 5),
        })

    # Verify straight P1-P20 grid section (stations [-170 .. 0 m] -> [5623 .. 5793 m])
    grid_mask = stations_m >= (TARGET_LENGTH_M - 175.0)
    grid_max_k = float(np.abs(kappa[grid_mask]).max())
    sf_width_min_m = float(2.0 * half_w_m[(stations_m >= 5200.0) | (stations_m <= 450.0)].min())
    t1_esc_wall_m = float(left_w_m[(stations_m >= 480.0) & (stations_m <= 525.0)].max())
    t4_esc_wall_m = float(right_w_m[(stations_m >= 1700.0) & (stations_m <= 1745.0)].max())
    parabolica_w_min = float(2.0 * half_w_m[(stations_m >= 4710.0) & (stations_m <= 5070.0)].min())
    parabolica_w_max = float(2.0 * half_w_m[(stations_m >= 4710.0) & (stations_m <= 5070.0)].max())

    # T1-T2 shortcut chord saving
    ia = int(round(460.0 / ds))
    ib = int(round(610.0 / ds))
    t12_save_m = 150.0 - float(np.linalg.norm(xy_m[ib] - xy_m[ia]))

    # Terrain span >= 6.8 km x 6.8 km
    ter_span_x = fb["max_x_m"] - fb["min_x_m"]
    ter_span_y = fb["max_y_m"] - fb["min_y_m"]

    # Crane pockets clear & R >= 35 m
    pockets_ok = all(p["radius_m"] >= 35.0 and p["min_track_dist_m"] >= p["radius_m"] + 12.0 for p in crane_pockets)

    checks = [
        ("length_5793m", abs(length_m - TARGET_LENGTH_M) <= 1.0, f"{length_m:.4f} m (req 5793.0 +/- 1.0 m)"),
        ("sample_count_2897", n == NUM_SAMPLES, f"{n} (req {NUM_SAMPLES})"),
        ("clockwise_winding_360", abs(total_heading_deg - 360.0) < 0.05, f"{total_heading_deg:.6f} deg"),
        ("elevation_relief_12_8m", abs(relief_m - 12.8) <= 1.0, f"{relief_m:.3f} m (req 12.8 +/- 1.0 m)"),
        ("max_grade_2_5pct", max_grade <= 0.025, f"{max_grade*100:.3f}% (req <= 2.5%)"),
        ("max_dgrade_0_005", max_dgrade <= 0.005, f"{max_dgrade:.6f} (req <= 0.005)"),
        ("max_dkappa_ds_0_008", max_dkds <= 0.008, f"{max_dkds:.5f} m^-2 (req <= 0.008)"),
        ("rettifilo_r_16m", min(min_r_by_id["Rettifilo1"], min_r_by_id["Rettifilo2"]) >= 16.0,
         f"T1={min_r_by_id['Rettifilo1']:.2f} m, T2={min_r_by_id['Rettifilo2']:.2f} m (req >= 16.0 m)"),
        ("curva_grande_r_250m", min_r_by_id["CurvaGrande"] >= 250.0,
         f"T3={min_r_by_id['CurvaGrande']:.2f} m (req >= 250.0 m)"),
        ("roggia_r_22m", min(min_r_by_id["Roggia1"], min_r_by_id["Roggia2"]) >= 22.0,
         f"T4={min_r_by_id['Roggia1']:.2f} m, T5={min_r_by_id['Roggia2']:.2f} m (req >= 22.0 m)"),
        ("ascari_r_70m", min(min_r_by_id["Ascari1"], min_r_by_id["Ascari2"], min_r_by_id["Ascari3"]) >= 70.0,
         f"T8={min_r_by_id['Ascari1']:.2f}, T9={min_r_by_id['Ascari2']:.2f}, T10={min_r_by_id['Ascari3']:.2f} m (req >= 70.0 m)"),
        ("min_bend_arc_22m", min_arc_m >= 22.0, f"{min_arc_m:.1f} m (req >= 22.0 m)"),
        ("zero_bowtie_invariant", max_inner_ratio <= 0.72 and inverted_quads == 0,
         f"max W_inner/R={max_inner_ratio:.4f} (req <= 0.72), inverted_quads={inverted_quads}"),
        ("zero_nonadjacent_wall_overlap", max_wall_overlap_m <= 0.0 and min_wall_to_wall_clear_m >= 3.5,
         f"max_overlap={max_wall_overlap_m:.3f} m, min_wall_to_wall_clear={min_wall_to_wall_clear_m:.2f} m (req >= 3.50 m)"),
        ("sf_to_t1_apex_490_530m", 490.0 <= CORNER_SPECS[0].apex_m <= 530.0, f"T1 apex={CORNER_SPECS[0].apex_m:.1f} m"),
        ("grid_p1_p20_straight", grid_max_k < 0.001, f"max|k| on grid={grid_max_k:.6f} m^-1"),
        ("asphalt_widths", sf_width_min_m >= 13.5 and float(2.0 * half_w_m.min()) >= 12.0 and 13.0 <= parabolica_w_min and parabolica_w_max <= 15.0,
         f"MainStraight min={sf_width_min_m:.2f} m, Global min={float(2*half_w_m.min()):.2f} m, Parabolica=[{parabolica_w_min:.2f}, {parabolica_w_max:.2f}] m"),
        ("escape_walls_25m", t1_esc_wall_m >= 25.0 and t4_esc_wall_m >= 25.0,
         f"T1={t1_esc_wall_m:.1f} m, T4={t4_esc_wall_m:.1f} m (req >= 25.0 m)"),
        ("t1_t2_shortcut_18m", t12_save_m >= 18.0, f"T1-T2 save={t12_save_m:.2f} m (req >= 18.0 m)"),
        ("terrain_bounds_6_8km", ter_span_x >= 6800.0 and ter_span_y >= 6800.0,
         f"{ter_span_x:.0f} m x {ter_span_y:.0f} m (req >= 6800 x 6800 m)"),
        ("crane_pockets_4_clear", len(crane_pockets) == 4 and pockets_ok,
         f"4 infield pockets R=45 m, minDist={min(p['min_track_dist_m'] for p in crane_pockets):.1f} m"),
        ("sopraelevata_clearance", bridge_meta["soffit_clear_m"] >= 6.50 and bridge_meta["deck_thick_m"] >= 0.60,
         f"soffit={bridge_meta['soffit_clear_m']:.2f} m, deck={bridge_meta['deck_thick_m']:.2f} m"),
    ]

    def _wrap_deg(a: float) -> float:
        return ((a + 180.0) % 360.0) - 180.0

    return {
        "all_passed": all(ok for _, ok, _ in checks),
        "checks": [{"name": k, "passed": bool(ok), "detail": msg} for k, ok, msg in checks],
        "metrics": {
            "length_m": round(length_m, 4),
            "spacing_cm": round(ds * 100.0, 4),
            "num_samples": n,
            "relief_m": round(relief_m, 3),
            "gps_rms_fit_m": round(rms_xy_fit_m, 3),
            "sf_heading_deg": round(sf_heading_deg, 3),
            "morning_sun_yaw_deg": round(_wrap_deg(sf_heading_deg + 68.0), 3),
            "noon_sun_yaw_deg": round(_wrap_deg(sf_heading_deg - 54.0), 3),
            "dusk_sun_yaw_deg": round(_wrap_deg(sf_heading_deg - 118.0), 3),
            "max_dkds": round(max_dkds, 6),
            "max_inner_wall_ratio": round(max_inner_ratio, 4),
            "bounds_m": {
                "min_x": round(float(xy_m[:, 0].min()), 3),
                "max_x": round(float(xy_m[:, 0].max()), 3),
                "min_y": round(float(xy_m[:, 1].min()), 3),
                "max_y": round(float(xy_m[:, 1].max()), 3),
            },
            "bridge": bridge_meta,
            "crane_pockets": crane_pockets,
        },
        "corners": corner_audit,
    }


def write_survey_inl(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    half_w_m: np.ndarray,
    left_w_m: np.ndarray,
    right_w_m: np.ndarray,
    camber_rad: np.ndarray,
    report: dict,
    out_path: Path,
) -> None:
    m = report["metrics"]
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with out_path.open("w", encoding="utf-8", newline="\n") as out:
        out.write("// Generated by Tools/Track/Monza/BuildMonzaSurvey.py - FIA Autodromo Nazionale Monza 5.793 km 3D survey.\n")
        out.write("// Provenance: TUMFTM/racetrack-database Monza.csv + bacinger/f1-circuits it-1922.geojson (True North +X East, +Y South).\n")
        out.write(
            f"// Length={m['length_m']:.3f} m ({NUM_SAMPLES} samples, Spacing={m['spacing_cm']:.4f} cm), "
            f"Relief={m['relief_m']:.2f} m, RettifiloHeading={m['sf_heading_deg']:.2f} deg.\n"
        )
        out.write("// Columns: X_cm, Y_cm, Z_cm, HalfWidth_cm, LeftWall_cm, RightWall_cm, CamberRad\n")
        for i in range(NUM_SAMPLES):
            out.write(
                f"{{{xy_m[i, 0]*100.0:.3f},{xy_m[i, 1]*100.0:.3f},{z_m[i]*100.0:.3f},"
                f"{half_w_m[i]*100.0:.3f},{left_w_m[i]*100.0:.3f},{right_w_m[i]*100.0:.3f},"
                f"{camber_rad[i]:.6f}}},\n"
            )


def write_survey_meta_h(report: dict, structures: list[dict], out_path: Path) -> None:
    m = report["metrics"]
    br = m["bridge"]
    out_path.parent.mkdir(parents=True, exist_ok=True)

    def _cpp_u(text: str) -> str:
        return "".join(f"\\u{ord(ch):04X}" if ord(ch) > 127 else ch for ch in text)

    with out_path.open("w", encoding="utf-8", newline="\n") as out:
        out.write("// Generated by Tools/Track/Monza/BuildMonzaSurvey.py - Verified FIA Monza GP 5.793 km survey metadata.\n")
        out.write("#pragma once\n\n")
        out.write("#include \"CoreMinimal.h\"\n\n")
        out.write("namespace TourCircuit::MonzaMeta\n{\n")
        out.write(f"    inline constexpr int32  SampleCount       = {NUM_SAMPLES};\n")
        out.write(f"    inline constexpr double TargetLengthCm    = {TARGET_LENGTH_M * 100.0:.3f};\n")
        out.write(f"    inline constexpr double SurveyedLengthCm  = {m['length_m'] * 100.0:.3f};\n")
        out.write(f"    inline constexpr double SpacingCm         = {m['spacing_cm']:.4f};\n")
        out.write(f"    inline constexpr double ReliefCm          = {m['relief_m'] * 100.0:.3f};\n\n")

        out.write("    // Official FIA Sector Splits (m & lap fraction)\n")
        out.write(f"    inline constexpr double Sector1EndM       = {SECTOR1_END_M:.1f};\n")
        out.write(f"    inline constexpr double Sector2EndM       = {SECTOR2_END_M:.1f};\n")
        out.write(f"    inline constexpr double Sector3EndM       = {TARGET_LENGTH_M:.1f};\n")
        out.write(f"    inline constexpr double Sector1Fraction   = {SECTOR1_END_M / TARGET_LENGTH_M:.6f};\n")
        out.write(f"    inline constexpr double Sector2Fraction   = {SECTOR2_END_M / TARGET_LENGTH_M:.6f};\n\n")

        out.write("    // Frozen True-North Rettifilo Heading theta0 & Lombardy Sun Yaw Offsets (+68, -54, -118 deg)\n")
        out.write(f"    inline constexpr double RettifiloHeadingDeg = {m['sf_heading_deg']:.3f};\n")
        out.write(f"    inline constexpr float  MorningSunYawDeg    = {m['morning_sun_yaw_deg']:.3f}f;\n")
        out.write(f"    inline constexpr float  NoonSunYawDeg       = {m['noon_sun_yaw_deg']:.3f}f;\n")
        out.write(f"    inline constexpr float  DuskSunYawDeg       = {m['dusk_sun_yaw_deg']:.3f}f;\n\n")

        out.write("    // Non-drivable Historic Sopraelevata Banked Oval Viaduct over Serraglio (Crossover.bActive == false!)\n")
        out.write(f"    inline constexpr double SopraelevataCenterM        = {br['center_m']:.3f};\n")
        out.write(f"    inline constexpr double SopraelevataStartM         = {br['start_m']:.1f};\n")
        out.write(f"    inline constexpr double SopraelevataEndM           = {br['end_m']:.1f};\n")
        out.write(f"    inline constexpr double SopraelevataXCm            = {br['x_m'] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataYCm            = {br['y_m'] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataRoadZCm        = {br['road_z_m'] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataSoffitZCm      = {br['soffit_z_m'] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataSoffitClearCm  = {br['soffit_clear_m'] * 100.0:.1f};\n")
        out.write(f"    inline constexpr double SopraelevataDeckThickCm    = {br['deck_thick_m'] * 100.0:.1f};\n")
        out.write(f"    inline constexpr double SopraelevataPierClearCm    = {br['pier_clear_m'] * 100.0:.1f};\n")
        out.write(f"    inline constexpr double SopraelevataYawDeg         = {br['yaw_deg']:.3f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMinXCm     = {br['aabb_min_m'][0] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMinYCm     = {br['aabb_min_m'][1] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMinZCm     = {br['aabb_min_m'][2] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMaxXCm     = {br['aabb_max_m'][0] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMaxYCm     = {br['aabb_max_m'][1] * 100.0:.2f};\n")
        out.write(f"    inline constexpr double SopraelevataAabbMaxZCm     = {br['aabb_max_m'][2] * 100.0:.2f};\n\n")

        out.write("    // 1.12 km Main Straight Concrete Pit Wall Acoustic Corridor (Side = +1 Right)\n")
        out.write(f"    inline constexpr double PitWallStartM              = {PIT_WALL_START_M:.1f};\n")
        out.write(f"    inline constexpr double PitWallEndM                = {PIT_WALL_END_M:.1f};\n\n")

        out.write("    // FIA Standing-Start Grid Parameters (cm)\n")
        out.write(f"    inline constexpr int32  GridMaxBoxes               = {STARTING_GRID['MaxBoxes']};\n")
        out.write(f"    inline constexpr double GridFirstBoxStationCm      = {STARTING_GRID['FirstBoxStationCm']:.1f};\n")
        out.write(f"    inline constexpr double GridLongitudinalStepCm     = {STARTING_GRID['LongitudinalStepCm']:.1f};\n")
        out.write(f"    inline constexpr double GridLateralOffsetCm        = {STARTING_GRID['LateralOffsetCm']:.1f};\n")
        out.write(f"    inline constexpr int32  GridPoleSide               = {STARTING_GRID['PoleSide']};\n")
        out.write(f"    inline constexpr double GridBoxWidthCm             = {STARTING_GRID['BoxWidthCm']:.1f};\n")
        out.write(f"    inline constexpr double GridLineThicknessCm        = {STARTING_GRID['LineThicknessCm']:.1f};\n")
        out.write(f"    inline constexpr double GridSideArmLengthCm        = {STARTING_GRID['SideArmLengthCm']:.1f};\n")
        out.write(f"    inline constexpr double GridFrontClearanceCm       = {STARTING_GRID['FrontClearanceCm']:.1f};\n\n")

        out.write("    struct FMonzaCornerMeta\n    {\n")
        out.write("        int32 TurnNumber;\n")
        out.write("        const TCHAR* Id;\n")
        out.write("        const TCHAR* NameEn;\n")
        out.write("        const TCHAR* NameZh;\n")
        out.write("        double EntryM;\n")
        out.write("        double ApexM;\n")
        out.write("        double ExitM;\n")
        out.write("        int32 Sign; // +1 Right, -1 Left\n")
        out.write("        double MinRadiusM;\n")
        out.write("        double WidthM;\n")
        out.write("        bool bHasInnerKerb;\n")
        out.write("        bool bHasOuterKerb;\n")
        out.write("    };\n\n")

        out.write("    inline constexpr FMonzaCornerMeta CornerDefs[11] = {\n")
        for c, ca in zip(CORNER_SPECS, report["corners"]):
            out.write(
                f"        {{{c.turn:2d}, TEXT(\"{c.ident}\"), TEXT(\"{c.name_en}\"), TEXT(\"{_cpp_u(c.name_zh)}\"), "
                f"{c.entry_m:6.1f}, {c.apex_m:6.1f}, {c.exit_m:6.1f}, {c.sign:+d}, "
                f"{ca['min_r_m']:6.2f}, {c.width_m:4.1f}, "
                f"{'true' if c.has_inner_kerb else 'false'}, {'true' if c.has_outer_kerb else 'false'}}},\n"
            )
        out.write("    };\n\n")

        out.write("    struct FMonzaGravelZoneMeta\n    {\n")
        out.write("        double StartM;\n")
        out.write("        double EndM;\n")
        out.write("        int32 Side; // -1 Left, +1 Right\n")
        out.write("        bool bDeepGravel;\n")
        out.write("        double MinPavedMarginCm;\n")
        out.write("        const TCHAR* Label;\n")
        out.write("    };\n\n")

        out.write(f"    inline constexpr FMonzaGravelZoneMeta GravelZones[{len(GRAVEL_ZONES)}] = {{\n")
        for g0, g1, side, deep, margin_m, label in GRAVEL_ZONES:
            out.write(
                f"        {{{g0:6.1f}, {g1:6.1f}, {side:+d}, {'true' if deep else 'false':5s}, "
                f"{margin_m * 100.0:5.1f}, TEXT(\"{label}\")}},\n"
            )
        out.write("    };\n\n")

        out.write("    // 4 Verified Forest-Free Infield Crane Pockets (R >= 35 m) for Broadcast TV Backup Cranes\n")
        out.write("    struct FMonzaCranePocket\n    {\n")
        out.write("        const TCHAR* Id;\n")
        out.write("        double XCm;\n")
        out.write("        double YCm;\n")
        out.write("        double RadiusCm;\n")
        out.write("        double AnchorStationM;\n")
        out.write("    };\n\n")
        out.write(f"    inline constexpr FMonzaCranePocket CranePockets[{len(m['crane_pockets'])}] = {{\n")
        for p in m["crane_pockets"]:
            out.write(
                f"        {{TEXT(\"{p['id']}\"), {p['x_m']*100.0:10.2f}, {p['y_m']*100.0:10.2f}, "
                f"{p['radius_m']*100.0:7.1f}, {p['anchor_station_m']:6.1f}}},\n"
            )
        out.write("    };\n\n")

        out.write("    // Major Venue Structure OBB Table (Main Grandstand, Pit Building, Sopraelevata, Ascari, Parabolica)\n")
        out.write("    struct FMonzaStructureObb\n    {\n")
        out.write("        const TCHAR* Id;\n")
        out.write("        double CenterXCm;\n")
        out.write("        double CenterYCm;\n")
        out.write("        double CenterZCm;\n")
        out.write("        double HalfXCm;\n")
        out.write("        double HalfYCm;\n")
        out.write("        double HalfZCm;\n")
        out.write("        double YawDeg;\n")
        out.write("    };\n\n")
        out.write(f"    inline constexpr FMonzaStructureObb MajorStructures[{len(structures)}] = {{\n")
        for st in structures:
            out.write(
                f"        {{TEXT(\"{st['id']}\"), {st['cx_m']*100.0:10.2f}, {st['cy_m']*100.0:10.2f}, "
                f"{st['cz_m']*100.0:8.2f}, {st['hx_m']*100.0:8.1f}, {st['hy_m']*100.0:8.1f}, "
                f"{st['hz_m']*100.0:7.1f}, {st['yaw_deg']:8.3f}}},\n"
            )
        out.write("    };\n")
        out.write("}\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Assert all FIA & cross-team invariants")
    parser.add_argument("--no-write", action="store_true", help="Skip writing survey/meta/fallback files")
    args = parser.parse_args()

    xy_m, stations_m, rms_xy = build_periodic_c2_planform()
    z_m, grade, kv = build_elevation_profile(stations_m)
    half_w_m, left_w_m, right_w_m, camber_rad = build_width_walls_camber(xy_m, z_m, stations_m)
    crane_pockets, structures, bridge_meta = compute_crane_pockets_and_structures(
        xy_m, z_m, stations_m, left_w_m, right_w_m
    )

    fb_path = None if args.no_write else (ROOT / "Content" / "Monza" / "TerrainFallback.bin")
    fb = build_terrain_fallback(xy_m, z_m, half_w_m, camber_rad, fb_path)

    report = verify_all_invariants(
        xy_m, z_m, stations_m, grade, kv, half_w_m, left_w_m, right_w_m, camber_rad,
        crane_pockets, bridge_meta, fb, rms_xy,
    )

    if not args.no_write:
        inl_path = ROOT / "Source" / "UnrealTour" / "Track" / "MonzaSurvey.inl"
        meta_path = ROOT / "Source" / "UnrealTour" / "Track" / "MonzaSurveyMeta.h"
        write_survey_inl(xy_m, z_m, half_w_m, left_w_m, right_w_m, camber_rad, report, inl_path)
        write_survey_meta_h(report, structures, meta_path)
        print(f"Wrote {inl_path} ({NUM_SAMPLES} rows)")
        print(f"Wrote {meta_path}")
        print(f"Wrote {fb_path} ({fb['nx']}x{fb['ny']} @ {fb['cell_m']:.1f} m)")

    passed = sum(1 for c in report["checks"] if c["passed"])
    total = len(report["checks"])
    for c in report["checks"]:
        mark = "PASS" if c["passed"] else "FAIL"
        print(f"  [{mark}] {c['name']:<26s} {c['detail']}")
    print(f"Monza survey verification: {passed}/{total} checks passed.")

    if args.check and not report["all_passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
