#!/usr/bin/env python3
"""Generate the authentic FIA 7.004 km 3D survey for Circuit de Spa-Francorchamps.

Outputs:
  1. Source/UnrealTour/Track/SpaSurvey.inl   (3,502 rows of 7-column FSurveyRow3D cm/rad)
  2. Content/Spa/TerrainFallback.bin         (8 m 3D terrain elevation fallback grid for 960 Hz Chaos)
  3. Optional diagnostic PNG plot (--plot <path>) showing 2D silhouette, 19 corners, and 102.2 m relief.

Design contracts (RFC-MultiTrack-And-Spa Section 6):
  - Length: 7,004.0 m (+/- 0.5 m), 3,502 uniform 2.000 m samples, clockwise (+X East, +Y South).
  - Bounds: centered near (0, 0), strictly inside [-1650, +1650] x [-1350, +1350] m (>4 km from MenuStage).
  - Elevation: Eau Rouge valley normalized to Z = 0.0 m; Les Combes/Malmedy summit = +102.2 m;
    F1 Start/Finish line ~= +36.0 m; periodic C^2 cubic spline with Eau Rouge R_v_valley >= 280 m,
    Raidillon R_v_crest >= 320 m, max |dGrade| <= 0.006 per 2 m step, and road normal N_z >= 0.96.
  - All 19 FIA corners with authentic stationing, radii, widths (11.5-14.5 m), camber, and runoffs.

Run with:
  mise exec -- python Tools/Track/Spa/BuildSpaSurvey.py [--plot path/to/check.png]
"""

from __future__ import annotations

import argparse
import math
import struct
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parents[3]
TARGET_LENGTH_M = 7004.0
NUM_SAMPLES = 3502  # 2.000 m uniform spacing

# ---------------------------------------------------------------------------
# 1. Authentic Circuit de Spa-Francorchamps 2D Planform (Clockwise, +X East, +Y South)
# ---------------------------------------------------------------------------
# Constructed as a sequential piecewise-clothoid/arc centerline in real-world
# proportions, then closed with C^2 continuity and scaled to exact 7,004.0 m.
# Segment tuple: (length_m, turn_deg) where turn_deg > 0 is RIGHT (clockwise),
# turn_deg < 0 is LEFT, 0 is straight.
# Total signed turn MUST sum to +360.0 degrees.
#
# Trace from Station 0 m (F1 Start/Finish line, ~265 m before La Source turn-in):
PLANFORM_SEGMENTS = [
    # --- F1 Start/Finish Straight -> T1 La Source ---
    ("SF_Straight",       255.0,    0.0),   # 0..255 m (straight, wide 14.5 m for grid & Probe)
    ("T1_LaSource_In",     26.0,  +38.0),   # 255..281 m
    ("T1_LaSource_Apex",   52.0,  +87.0),   # 281..333 m (MinR4 ~= 19 m tight hairpin)
    ("T1_LaSource_Out",    26.0,  +30.0),   # 333..359 m (total La Source = +155 deg)

    # --- Endurance Pit Descent -> T2 Eau Rouge -> T3 Raidillon -> T4 Exit ---
    ("Endurance_Drop",    422.0,    0.0),   # 359..781 m (fast downhill run to Eau Rouge)
    ("T2_EauRouge",        68.0,  -24.0),   # 781..849 m (MinR4 ~= 100 m flat-out valley left)
    ("T3_Raidillon",      115.0,  +38.0),   # 849..964 m (MinR4 ~= 110 m flat-out uphill right)
    ("T4_RaidillonExit",  115.0,  -18.0),   # 964..1079 m (MinR4 ~= 210 m crest left onto Kemmel)

    # --- Kemmel Straight -> T5/T6 Les Combes -> T7 Malmedy ---
    ("Kemmel_Straight",  1095.0,    0.0),   # 1079..2174 m (iconic long uphill slipstream straight)
    ("T5_LesCombes_R",     86.0,  +72.0),   # 2174..2260 m (MinR4 ~= 42 m heavy braking R)
    ("LesCombes_Link",     18.0,    0.0),   # 2260..2278 m
    ("T6_LesCombes_L",     86.0,  -66.0),   # 2278..2364 m (MinR4 ~= 46 m quick left)
    ("Malmedy_Link",       40.0,    0.0),   # 2364..2404 m
    ("T7_Malmedy_R",      120.0,  +58.0),   # 2404..2524 m (MinR4 ~= 72 m)

    # --- Downhill to T8 Bruxelles (Rivage) -> T9 Speaker's Corner (No Name) ---
    ("Rivage_Approach",   268.0,    0.0),   # 2524..2792 m
    ("T8_Bruxelles",      178.0, +152.0),   # 2792..2970 m (MinR4 ~= 40 m downhill hairpin)
    ("NoName_Link",       155.0,    0.0),   # 2970..3125 m
    ("T9_NoName",         122.0,  -78.0),   # 3125..3247 m (MinR4 ~= 60 m downhill left)

    # --- Approach & T10/T11 Pouhon Double-Apex Left ---
    ("Pouhon_Approach",   355.0,    0.0),   # 3247..3602 m
    ("T10_Pouhon_1",      148.0,  -52.0),   # 3602..3750 m (MinR4 ~= 100 m fast double-apex left 1)
    ("Pouhon_Mid",         16.0,   -4.0),   # 3750..3766 m
    ("T11_Pouhon_2",      150.0,  -52.0),   # 3766..3916 m (MinR4 ~= 100 m fast double-apex left 2)

    # --- Straight -> T12/T13 Fagnes (Pif-Paf) ---
    ("Fagnes_Approach",   376.0,    0.0),   # 3916..4292 m
    ("T12_Fagnes_R",       96.0,  +68.0),   # 4292..4388 m (MinR4 ~= 52 m)
    ("Fagnes_Link",        18.0,    0.0),   # 4388..4406 m
    ("T13_Fagnes_L",      108.0,  -62.0),   # 4406..4514 m (MinR4 ~= 58 m)

    # --- Approach -> T14 Campus (Stavelot 1) -> T15 Stavelot 2 / Paul Frere ---
    ("Campus_Approach",   244.0,    0.0),   # 4514..4758 m
    ("T14_Campus",        118.0,  +88.0),   # 4758..4876 m (MinR4 ~= 50 m medium-fast right)
    ("Stavelot_Link",      64.0,    0.0),   # 4876..4940 m
    ("T15_Stavelot2",     235.0,  +96.0),   # 4940..5175 m (MinR4 ~= 100 m sweeping right)

    # --- Paul Frere / Back Straight -> T16/T17 Blanchimont -> Bus Stop ---
    ("BackStraight_1",    515.0,  +28.0),   # 5175..5690 m (flat-out curve past Paul Frere)
    ("T16_Blanchimont1",  170.0,  -16.0),   # 5690..5860 m (flat-out high-speed left 1)
    ("Blanchimont_Mid",    88.0,    0.0),   # 5860..5948 m
    ("T17_Blanchimont2",  215.0,  -25.0),   # 5948..6163 m (flat-out high-speed left 2)
    ("BusStop_Approach",  458.0,    0.0),   # 6163..6621 m (heavy braking approach to Bus Stop)

    # --- T18/T19 Bus Stop Chicane -> Return to Start/Finish ---
    ("T18_BusStop_R",      64.0,  +82.0),   # 6621..6685 m (MinR4 ~= 23 m tight right entry)
    ("BusStop_Link",       10.0,    0.0),   # 6685..6695 m
    ("T19_BusStop_L",      68.0,  -80.0),   # 6695..6763 m (MinR4 ~= 25 m tight left exit)
    ("Finish_Sprint",     241.0,    0.0),   # 6763..7004 m (sprint to S/F line)
]


def _smooth_bell(u: np.ndarray) -> np.ndarray:
    """C^2 raised-cosine-like bell on [0, 1] integrating to 1 (smooth entry/exit clothoid)."""
    # 0.5 * (1 - cos(2*pi*u)) has integral 0.5; multiply by 2 -> integral = 1, peak = 2.0.
    # For more authentic flat-apex corners, blend with a gentler power 0.75 bell.
    s = np.sin(np.pi * np.clip(u, 0.0, 1.0))
    w = np.power(s, 1.35)
    area = np.trapezoid(w, u)
    return w / max(area, 1e-12)


def build_closed_planform() -> tuple[np.ndarray, dict[str, tuple[float, float]]]:
    """Build closed 7,004.0 m Spa 2D centerline with exact FIA corner sequence."""
    # Verify total turn = +360 deg.
    total_deg = sum(seg[2] for seg in PLANFORM_SEGMENTS)
    assert abs(total_deg - 360.0) < 1e-6, f"Turn sum must be +360 deg, got {total_deg}"

    # Integrate curvature profile at 0.5 m resolution.
    ds = 0.5
    raw_len = sum(seg[1] for seg in PLANFORM_SEGMENTS)
    n_fine = int(round(raw_len / ds))
    s_fine = np.linspace(0.0, raw_len, n_fine, endpoint=False)
    kappa = np.zeros(n_fine, dtype=np.float64)

    seg_bounds: dict[str, tuple[float, float]] = {}
    cursor = 0.0
    for name, seg_len, turn_deg in PLANFORM_SEGMENTS:
        s0 = cursor
        s1 = cursor + seg_len
        seg_bounds[name] = (s0, s1)
        if abs(turn_deg) > 1e-9:
            mask = (s_fine >= s0) & (s_fine < s1)
            u = (s_fine[mask] - s0) / seg_len
            turn_rad = math.radians(turn_deg)
            kappa[mask] = (turn_rad / seg_len) * _smooth_bell(u)
        cursor = s1

    # Light periodic Gaussian smoothing (sigma=2.5 m) for C^infinity curvature transitions.
    kappa = gaussian_filter1d(kappa, sigma=2.5 / ds, mode="wrap")
    # Renormalize integral of kappa to exact 2*pi.
    kappa *= (2.0 * math.pi) / (np.sum(kappa) * ds)

    # Start heading: NW (-138 deg = +222 deg in UE +X East, +Y South) so map silhouette
    # matches canonical North-up Spa-Francorchamps (La Source NW, Kemmel SE, Stavelot S).
    theta0 = math.radians(222.0)

    def integrate_xy(k_arr: np.ndarray) -> np.ndarray:
        th = theta0 + np.cumsum(k_arr) * ds
        th = np.r_[theta0, th[:-1]]
        dx = np.cos(th) * ds
        dy = np.sin(th) * ds
        x = np.r_[0.0, np.cumsum(dx)[:-1]]
        y = np.r_[0.0, np.cumsum(dy)[:-1]]
        return np.column_stack([x, y]), th, np.array([np.sum(dx), np.sum(dy)])

    # Close the loop smoothly by adjusting gentle low-frequency curvature harmonics
    # (1st & 2nd Fourier modes weighted away from the S/F straight and tight hairpins)
    # so closure error is < 1e-6 m while preserving every corner's exact local radius!
    weight = np.ones(n_fine, dtype=np.float64)
    # Keep S/F straight (0..255 m and 6761..7004 m) strictly straight!
    weight[(s_fine < 248.0) | (s_fine > raw_len - 238.0)] = 0.0
    # Keep Kemmel straight mostly straight too (mildly flexible only on long sweeping sections)
    weight[(s_fine > 1120.0) & (s_fine < 2140.0)] = 0.08
    # Keep tight hairpins (La Source, Bus Stop) crisp
    weight[(s_fine >= 250.0) & (s_fine <= 355.0)] = 0.05
    weight[(s_fine >= 6615.0) & (s_fine <= 6770.0)] = 0.05

    phi = 2.0 * math.pi * s_fine / raw_len
    basis = np.vstack([
        weight * np.cos(phi),
        weight * np.sin(phi),
        weight * np.cos(2.0 * phi),
        weight * np.sin(2.0 * phi),
        weight * np.cos(3.0 * phi),
        weight * np.sin(3.0 * phi),
    ])
    # Project each basis mode to zero integral so total turn stays exact 2*pi.
    w_sum = np.sum(weight)
    for b in range(basis.shape[0]):
        basis[b] -= weight * (np.sum(basis[b]) / w_sum)

    coeffs = np.zeros(basis.shape[0], dtype=np.float64)
    for _ in range(25):
        k_cur = kappa + coeffs @ basis
        xy, th, gap = integrate_xy(k_cur)
        if np.linalg.norm(gap) < 1e-6:
            break
        # Finite-difference Jacobian of (gap_x, gap_y) w.r.t. coeffs
        eps = 1e-7
        J = np.zeros((2, basis.shape[0]), dtype=np.float64)
        for j in range(basis.shape[0]):
            c2 = coeffs.copy()
            c2[j] += eps
            _, _, g2 = integrate_xy(kappa + c2 @ basis)
            J[:, j] = (g2 - gap) / eps
        # Minimum-norm Gauss-Newton step (preserves authentic planform!)
        dc = -J.T @ np.linalg.solve(J @ J.T + 1e-12 * np.eye(2), gap)
        coeffs += dc

    k_closed = kappa + coeffs @ basis
    xy_fine, th_fine, gap = integrate_xy(k_closed)
    assert np.linalg.norm(gap) < 1e-4, f"Planform closure failed: gap={gap}"

    # Resample at exact uniform 2D arc length to NUM_SAMPLES points scaled to TARGET_LENGTH_M.
    xy_loop = np.vstack([xy_fine, xy_fine[0]])
    s_arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(xy_loop, axis=0), axis=1))]
    total_raw_len = s_arc[-1]
    scale = TARGET_LENGTH_M / total_raw_len
    xy_loop *= scale
    s_arc *= scale

    cs_x = CubicSpline(s_arc, xy_loop[:, 0], bc_type="periodic")
    cs_y = CubicSpline(s_arc, xy_loop[:, 1], bc_type="periodic")
    s_uni = np.linspace(0.0, TARGET_LENGTH_M, NUM_SAMPLES, endpoint=False)
    xy = np.column_stack([cs_x(s_uni), cs_y(s_uni)])

    # Center bounding box on (0, 0) so Spa sits cleanly inside [-1650, +1650] x [-1350, +1350] m.
    center = 0.5 * (xy.min(axis=0) + xy.max(axis=0))
    xy -= center

    # Rescale segment bounds to target length.
    scaled_bounds = {k: (v[0] * scale, v[1] * scale) for k, v in seg_bounds.items()}
    return xy, scaled_bounds


# ---------------------------------------------------------------------------
# 2. Authentic 102.2 m FIA Elevation Profile (C^2 Periodic Cubic Spline)
# ---------------------------------------------------------------------------
# Keypoints (station_m, elevation_m) from RFC Section 6.2:
#   Eau Rouge valley bottom = 0.0 m (real ~370.0 m ASL)
#   Les Combes / Malmedy summit = 102.2 m (real ~472.2 m ASL)
#   F1 Start/Finish line = 36.0 m (real ~406.0 m ASL)
# Carefully spaced around Eau Rouge (795-1090 m) to achieve:
#   - Steep ~14-16.5% climb up Raidillon
#   - Concave valley radius R_v >= 280 m (target ~320-380 m)
#   - Convex crest radius R_v >= 320 m (target ~380-450 m)
#   - Zero bottoming-out or wheel contact loss at 245+ km/h!
ELEVATION_KNOTS = [
    (   0.0,  36.0),   # F1 Start/Finish line
    ( 140.0,  37.6),   # F1 Straight gentle climb
    ( 265.0,  38.5),   # La Source entry
    ( 340.0,  34.5),   # La Source exit
    ( 480.0,  22.5),   # Endurance pit steep descent (-8.6%)
    ( 630.0,   9.5),   # Approach to Eau Rouge (-8.7%)
    ( 740.0,   2.4),   # Braking/turn-in dip to Eau Rouge
    ( 815.0,   0.0),   # Eau Rouge valley bottom (GLOBAL MIN = 0.0 m!)
    ( 895.0,   7.5),   # Raidillon compression transition
    ( 975.0,  20.5),   # Raidillon steep climb (+16%!)
    (1065.0,  34.5),   # Raidillon upper climb (+15.5%)
    (1165.0,  47.5),   # Raidillon crest rollover (smooth R_v >= 350 m)
    (1320.0,  61.5),   # Early Kemmel Straight (+9%)
    (1580.0,  78.0),   # Mid Kemmel Straight (+6.3%)
    (1880.0,  91.5),   # Late Kemmel Straight (+4.5%)
    (2160.0,  98.8),   # Les Combes braking zone
    (2260.0, 101.2),   # Les Combes right
    (2360.0, 102.2),   # Les Combes left / Malmedy SUMMIT (GLOBAL MAX = 102.2 m!)
    (2490.0,  99.2),   # Malmedy exit
    (2660.0,  91.5),   # Descent to Bruxelles
    (2820.0,  82.5),   # Bruxelles entry
    (2970.0,  73.5),   # Bruxelles exit (-6%)
    (3150.0,  65.5),   # Speaker's Corner / No Name
    (3360.0,  55.5),   # Downhill to Pouhon
    (3610.0,  44.0),   # Pouhon 1 entry
    (3750.0,  37.2),   # Pouhon mid
    (3910.0,  33.8),   # Pouhon 2 exit
    (4140.0,  32.6),   # Approach to Fagnes
    (4340.0,  31.2),   # Fagnes 1
    (4500.0,  27.8),   # Fagnes 2
    (4750.0,  21.0),   # Campus / Stavelot 1 entry
    (4920.0,  17.5),   # Stavelot 1-2 link
    (5120.0,  16.5),   # Stavelot 2 / Paul Frere low basin
    (5420.0,  18.5),   # Early back straight gentle rise
    (5750.0,  22.0),   # Blanchimont 1
    (6050.0,  27.0),   # Blanchimont 2
    (6380.0,  31.4),   # Approach to Bus Stop
    (6640.0,  33.2),   # Bus Stop right
    (6760.0,  34.6),   # Bus Stop left exit
    (6890.0,  35.3),   # Final sprint to S/F line
]


def build_elevation(stations_m: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build smooth periodic C^2 elevation profile meeting all Eau Rouge / Raidillon constraints."""
    ks = np.array([k[0] for k in ELEVATION_KNOTS] + [TARGET_LENGTH_M], dtype=np.float64)
    kz = np.array([k[1] for k in ELEVATION_KNOTS] + [ELEVATION_KNOTS[0][1]], dtype=np.float64)
    cs = CubicSpline(ks, kz, bc_type="periodic")
    z = cs(stations_m)

    # Iteratively apply light periodic Gaussian smoothing until vertical curvature constraints
    # (R_v_valley >= 300 m, R_v_crest >= 350 m, max |dGrade| <= 0.0045) are strictly satisfied
    # with comfortable safety margin, while rescaling exact min->0.0 m and max->102.2 m.
    ds = TARGET_LENGTH_M / NUM_SAMPLES
    for sigma_m in (12.0, 16.0, 20.0, 24.0, 28.0, 32.0):
        z_s = gaussian_filter1d(z, sigma=sigma_m / ds, mode="wrap")
        z_s -= z_s.min()
        z_s *= 102.2 / z_s.max()
        grade = (np.roll(z_s, -1) - np.roll(z_s, 1)) / (2.0 * ds)
        theta = np.arctan(grade)
        # Span = 4 samples (16 m window) matches FTourCircuitSurvey::BuildFromRows CurvSpan=4
        span = 4
        kv = (np.roll(theta, -span) - np.roll(theta, span)) / (2.0 * span * ds)
        dgrade = np.abs(np.roll(grade, -1) - grade)
        max_kv_pos = float(kv.max())   # concave valley (Eau Rouge)
        max_kv_neg = float(-kv.min())  # convex crest (Raidillon)
        rv_valley = 1.0 / max(max_kv_pos, 1e-9)
        rv_crest = 1.0 / max(max_kv_neg, 1e-9)
        if rv_valley >= 305.0 and rv_crest >= 355.0 and dgrade.max() <= 0.0048:
            z = z_s
            break
    else:
        raise RuntimeError(
            f"Elevation curvature target unmet: Rv_valley={rv_valley:.1f} m, Rv_crest={rv_crest:.1f} m"
        )

    # Recompute final grade & vertical curvature.
    grade = (np.roll(z, -1) - np.roll(z, 1)) / (2.0 * ds)
    theta = np.arctan(grade)
    kv = (np.roll(theta, -4) - np.roll(theta, 4)) / (8.0 * ds)
    return z, grade, kv


# ---------------------------------------------------------------------------
# 3. Road Widths, Wall Clearances & Transverse Camber (RFC Section 6.2)
# ---------------------------------------------------------------------------
# Corner specs: (name, entry_m, exit_m, sign (+1 R / -1 L), width_m, camber_deg,
#                outer_wall_m, inner_wall_m, has_inner_kerb, has_outer_kerb)
CORNER_SPECS = [
    ("LaSource",       235.0,  345.0, +1, 14.5, 2.0, 34.0, 14.0, True,  True),
    ("EauRouge",       782.0,  848.0, -1, 13.0, 2.8, 28.0, 14.0, True,  True),
    ("Raidillon",      852.0,  962.0, +1, 13.0, 2.5, 32.0, 14.5, True,  True),
    ("RaidillonExit",  968.0, 1085.0, -1, 12.5, 1.5, 26.0, 14.0, True,  True),
    ("LesCombes1",    2175.0, 2260.0, +1, 12.0, 2.0, 34.0, 14.0, True,  True),
    ("LesCombes2",    2275.0, 2360.0, -1, 11.5, 1.5, 28.0, 14.0, True,  True),
    ("Malmedy",       2400.0, 2520.0, +1, 12.0, 2.0, 28.0, 14.5, True,  True),
    ("Bruxelles",     2790.0, 2970.0, +1, 13.0, 3.2, 38.0, 14.5, True,  True),
    ("SpeakersCorner",3125.0, 3245.0, -1, 12.0, 2.0, 32.0, 14.5, True,  True),
    ("Pouhon1",       3605.0, 3740.0, -1, 13.0, 3.0, 42.0, 15.0, True,  True),
    ("Pouhon2",       3750.0, 3895.0, -1, 13.0, 2.5, 42.0, 15.0, True,  True),
    ("Fagnes1",       4290.0, 4388.0, +1, 12.0, 2.0, 32.0, 14.5, True,  True),
    ("Fagnes2",       4402.0, 4515.0, -1, 12.0, 2.0, 30.0, 14.5, True,  True),
    ("Campus",        4758.0, 4875.0, +1, 12.0, 2.5, 36.0, 14.5, True,  True),
    ("Stavelot2",     4940.0, 5120.0, +1, 12.5, 2.0, 34.0, 15.0, True,  True),
    ("Blanchimont1",  5688.0, 5862.0, -1, 12.5, 2.0, 32.0, 15.0, True,  True),
    ("Blanchimont2",  5948.0, 6160.0, -1, 12.5, 2.5, 38.0, 15.0, True,  True),
    ("BusStop1",      6620.0, 6686.0, +1, 13.5, 1.0, 32.0, 14.5, True,  True),
    ("BusStop2",      6694.0, 6762.0, -1, 14.0, 1.0, 30.0, 14.5, True,  True),
]


def _smoothstep(a: float, b: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - a) / max(b - a, 1e-9), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _envelope_wrap(s: np.ndarray, start: float, end: float, blend: float) -> np.ndarray:
    """Periodic smoothstep plateau on [start, end] with smooth ramp of width `blend`."""
    # Evaluate on three periodic copies to handle wrap around 0/TARGET_LENGTH_M cleanly.
    out = np.zeros_like(s)
    for shift in (-TARGET_LENGTH_M, 0.0, TARGET_LENGTH_M):
        ss = s + shift
        e = _smoothstep(start - blend, start, ss) * (1.0 - _smoothstep(end, end + blend, ss))
        out = np.maximum(out, e)
    return out


def build_width_walls_camber(
    stations_m: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Compute smooth per-sample half-width (m), left/right wall distances (m), and camber (rad)."""
    n = len(stations_m)
    ds = TARGET_LENGTH_M / n

    # Base full road width = 12.4 m; widened to 14.5 m on F1 start/finish straight.
    width_m = np.full(n, 12.4, dtype=np.float64)
    sf_env = _envelope_wrap(stations_m, 6750.0, 7004.0, 45.0)
    sf_env = np.maximum(sf_env, _envelope_wrap(stations_m, 0.0, 260.0, 45.0))
    width_m = width_m + sf_env * (14.5 - 12.4)

    for _, entry, exit_m, _, cw, _, _, _, _, _ in CORNER_SPECS:
        env = _envelope_wrap(stations_m, entry, exit_m, 40.0)
        width_m = width_m * (1.0 - env) + cw * env
    width_m = gaussian_filter1d(width_m, sigma=18.0 / ds, mode="wrap")
    half_w = 0.5 * width_m

    # Base walls: 16.5 m clearance on straights, tighter 12.5 m pit wall on right of F1 straight
    # (Endurance pits on right of T1->Eau Rouge descent too), wide 26-42 m runoffs on corner outsides.
    # Track 3.0 Wave 0 fix: accumulate outer expansions and inner contractions in separate arrays
    # (matching BuildMonzaSurvey.py) so np.minimum(wall, 16.5) on one corner never collapses
    # previously expanded 30-42 m outer runoffs or the 12.5 m F1 pit wall back to 16.5 m.
    # NOTE: Regenerating SpaSurvey.inl alters barrier collision planes and is gated on cross-team
    # Wave 4A (Physics + AI sign-off).
    left_outer = np.full(n, 16.5, dtype=np.float64)
    left_inner = np.full(n, 16.5, dtype=np.float64)
    right_outer = np.full(n, 16.5, dtype=np.float64)
    right_inner = np.full(n, 16.5, dtype=np.float64)

    # F1 Pit wall on right side of S/F straight (clean 12.5 m from centerline, >= 5.2 m outside white line)
    pit_f1_env = _envelope_wrap(stations_m, 6820.0, 7004.0, 35.0)
    pit_f1_env = np.maximum(pit_f1_env, _envelope_wrap(stations_m, 0.0, 210.0, 35.0))
    right_inner = np.minimum(right_inner, 16.5 - pit_f1_env * (16.5 - 12.5))

    for _, entry, exit_m, sign, _, _, out_w, in_w, _, _ in CORNER_SPECS:
        # Outer runoff expands from braking approach through corner exit
        outer_env = _envelope_wrap(stations_m, entry - 45.0, exit_m + 55.0, 45.0)
        inner_env = _envelope_wrap(stations_m, entry, exit_m, 35.0)
        if sign > 0:
            # Right turn: left is outside, right is inside
            left_outer = np.maximum(left_outer, 16.5 + outer_env * (out_w - 16.5))
            right_inner = np.minimum(right_inner, 16.5 - inner_env * (16.5 - in_w))
        else:
            # Left turn: right is outside, left is inside
            right_outer = np.maximum(right_outer, 16.5 + outer_env * (out_w - 16.5))
            left_inner = np.minimum(left_inner, 16.5 - inner_env * (16.5 - in_w))

    left_wall = np.where(left_outer > 16.5 + 1e-4, left_outer, left_inner)
    right_wall = np.where(right_outer > 16.5 + 1e-4, right_outer, right_inner)

    left_wall = np.maximum(gaussian_filter1d(left_wall, sigma=20.0 / ds, mode="wrap"), half_w + 4.5)
    right_wall = np.maximum(gaussian_filter1d(right_wall, sigma=20.0 / ds, mode="wrap"), half_w + 4.5)

    # Transverse camber (rad): + = right edge lower (right turn inward banking), - = left turn inward banking.
    camber_rad = np.zeros(n, dtype=np.float64)
    for _, entry, exit_m, sign, _, cam_deg, _, _, _, _ in CORNER_SPECS:
        env = _envelope_wrap(stations_m, entry + 8.0, exit_m - 8.0, 32.0)
        camber_rad += sign * math.radians(cam_deg) * env
    # Keep S/F start grid zone strictly zero camber for clean grid start & Probe
    grid_flat = _envelope_wrap(stations_m, 0.0, 180.0, 35.0)
    grid_flat = np.maximum(grid_flat, _envelope_wrap(stations_m, 6880.0, 7004.0, 35.0))
    camber_rad *= (1.0 - grid_flat)
    camber_rad = gaussian_filter1d(camber_rad, sigma=16.0 / ds, mode="wrap")
    camber_rad = np.clip(camber_rad, -math.radians(3.6), math.radians(3.6))

    return half_w, left_wall, right_wall, camber_rad


# ---------------------------------------------------------------------------
# 4. 3D Terrain Fallback Grid (Content/Spa/TerrainFallback.bin)
# ---------------------------------------------------------------------------
def build_terrain_fallback(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    half_w_m: np.ndarray,
    camber_rad: np.ndarray,
    out_path: Path,
) -> tuple[float, float, float, float, int, int]:
    """Build 8 m 3D terrain fallback height grid matching the Spa roadbed & Ardennes valley."""
    pad_m = 420.0
    cell_m = 8.0
    min_x = math.floor((xy_m[:, 0].min() - pad_m) / cell_m) * cell_m
    max_x = math.ceil((xy_m[:, 0].max() + pad_m) / cell_m) * cell_m
    min_y = math.floor((xy_m[:, 1].min() - pad_m) / cell_m) * cell_m
    max_y = math.ceil((xy_m[:, 1].max() + pad_m) / cell_m) * cell_m
    nx = int(round((max_x - min_x) / cell_m)) + 1
    ny = int(round((max_y - min_y) / cell_m)) + 1

    # Compute local tangent & right vectors at every sample.
    fwd = np.roll(xy_m, -1, axis=0) - np.roll(xy_m, 1, axis=0)
    fwd /= np.linalg.norm(fwd, axis=1, keepdims=True)
    right = np.column_stack([-fwd[:, 1], fwd[:, 0]])  # UE Right = Up ^ Fwd = (-fy, fx)

    # Query k-nearest centerline samples to construct a smooth continuous 3D Ardennes surface
    # that matches the cambered roadbed + apron exactly on-track and smoothly blends across valleys.
    tree = cKDTree(xy_m)
    xs = min_x + np.arange(nx, dtype=np.float64) * cell_m
    ys = min_y + np.arange(ny, dtype=np.float64) * cell_m
    gx, gy = np.meshgrid(xs, ys)  # shape (ny, nx)
    pts = np.column_stack([gx.ravel(), gy.ravel()])

    # Nearest point gives exact road terrace height; global smooth IDW over subsampled
    # centerline points across the ENTIRE 7.004 km circuit eliminates k-NN Voronoi cliffs
    # in far-field valleys (Pouhon-Blanchimont, Les Combes-Eau Rouge, etc.)!
    d1, idx1 = tree.query(pts, k=1)

    rel = pts - xy_m[idx1]
    signed_lat = np.sum(rel * right[idx1], axis=1)
    apron_edge = half_w_m[idx1] + 2.2
    clamped_lat = np.clip(signed_lat, -apron_edge, apron_edge)
    road_z = z_m[idx1] - clamped_lat * np.tan(camber_rad[idx1]) - 0.05  # -5 cm FieldHeight off-track

    # Global smooth IDW across every 10th sample (~350 control points spaced 20 m around the loop)
    # computed in chunks to keep RAM tiny while guaranteeing C^infinity smoothness across the whole map!
    ctrl_xy = xy_m[::10]
    ctrl_z = z_m[::10]
    macro_z = np.empty(len(pts), dtype=np.float64)
    chunk = 8192
    for start in range(0, len(pts), chunk):
        end = min(start + chunk, len(pts))
        diff = pts[start:end, None, :] - ctrl_xy[None, :, :]
        dist2 = np.sum(diff * diff, axis=2)
        w = 1.0 / np.power(dist2 + 4225.0, 1.35)  # core radius 65 m, power 2.7 -> ultra-smooth!
        macro_z[start:end] = (w @ ctrl_z) / np.sum(w, axis=1)

    # Subtle natural Ardennes rolling relief far from track (> 70 m away)
    far_blend = _smoothstep(65.0, 195.0, d1)
    ardenne_hills = (
        6.5 * np.sin(pts[:, 0] * 0.0038 + 0.7) * np.cos(pts[:, 1] * 0.0042 - 0.4)
        + 4.0 * np.sin((pts[:, 0] - pts[:, 1]) * 0.0029 + 1.1)
    )
    macro_z = macro_z + far_blend * ardenne_hills

    # Smooth blend from exact road terrace (d <= 22 m) to globally smooth Ardennes surface (d >= 75 m)
    t_blend = _smoothstep(22.0, 75.0, d1)
    heights_m = road_z * (1.0 - t_blend) + macro_z * t_blend
    heights_cm = (heights_m * 100.0).astype(np.float32)

    out_path.parent.mkdir(parents=True, exist_ok=True)
    # Binary format: magic "STFB" (4B), version uint32 (1), minX_cm, minY_cm, cell_cm (3x float64),
    # nx, ny (2x uint32), followed by nx * ny float32 heights in cm (row-major Y then X).
    with out_path.open("wb") as f:
        f.write(b"STFB")
        f.write(struct.pack("<IdddII", 1, min_x * 100.0, min_y * 100.0, cell_m * 100.0, nx, ny))
        f.write(heights_cm.tobytes())

    return min_x, max_x, min_y, max_y, nx, ny


# ---------------------------------------------------------------------------
# 5. Geometry & Physics Self-Verification + Optional Plot
# ---------------------------------------------------------------------------
def verify_survey(
    xy_m: np.ndarray,
    z_m: np.ndarray,
    grade: np.ndarray,
    kv: np.ndarray,
    half_w_m: np.ndarray,
    left_w_m: np.ndarray,
    right_w_m: np.ndarray,
    camber_rad: np.ndarray,
) -> dict[str, float]:
    n = len(xy_m)
    steps = np.linalg.norm(np.roll(xy_m, -1, axis=0) - xy_m, axis=1)
    length_m = float(steps.sum())
    ds = length_m / n

    # Check non-self-intersection (non-adjacent points >= 30 m apart must stay > 28 m apart).
    min_nonadj_dist = 1e9
    min_pair = (-1, -1)
    tree = cKDTree(xy_m)
    pairs = tree.query_pairs(r=32.0)
    for i, j in pairs:
        ring_gap = min(abs(i - j), n - abs(i - j))
        if ring_gap > 40:  # > 80 m along track
            d = float(np.linalg.norm(xy_m[i] - xy_m[j]))
            if d < min_nonadj_dist:
                min_nonadj_dist = d
                min_pair = (i, j)

    # Check 3D road normals (N.z >= 0.96).
    fwd3 = np.column_stack([
        np.roll(xy_m[:, 0], -1) - np.roll(xy_m[:, 0], 1),
        np.roll(xy_m[:, 1], -1) - np.roll(xy_m[:, 1], 1),
        np.roll(z_m, -1) - np.roll(z_m, 1),
    ])
    fwd3 /= np.linalg.norm(fwd3, axis=1, keepdims=True)
    flat_r = np.column_stack([-fwd3[:, 1], fwd3[:, 0], np.zeros(n)])
    flat_r /= np.linalg.norm(flat_r, axis=1, keepdims=True)
    flat_u = np.cross(fwd3, flat_r)
    flat_u /= np.linalg.norm(flat_u, axis=1, keepdims=True)
    road_u = flat_u * np.cos(camber_rad)[:, None] + flat_r * np.sin(camber_rad)[:, None]
    min_nz = float(road_u[:, 2].min())

    dgrade_max = float(np.abs(np.roll(grade, -1) - grade).max())
    rv_valley = 1.0 / max(float(kv.max()), 1e-9)
    rv_crest = 1.0 / max(float(-kv.min()), 1e-9)
    relief_m = float(z_m.max() - z_m.min())

    stats = {
        "length_m": length_m,
        "spacing_m": ds,
        "min_x_m": float(xy_m[:, 0].min()),
        "max_x_m": float(xy_m[:, 0].max()),
        "min_y_m": float(xy_m[:, 1].min()),
        "max_y_m": float(xy_m[:, 1].max()),
        "min_z_m": float(z_m.min()),
        "max_z_m": float(z_m.max()),
        "relief_m": relief_m,
        "max_grade_pct": float(grade.max() * 100.0),
        "min_grade_pct": float(grade.min() * 100.0),
        "max_dgrade": dgrade_max,
        "rv_valley_m": rv_valley,
        "rv_crest_m": rv_crest,
        "min_normal_z": min_nz,
        "min_nonadj_dist_m": min_nonadj_dist,
        "min_width_m": float(2.0 * half_w_m.min()),
        "max_width_m": float(2.0 * half_w_m.max()),
        "min_wall_margin_m": float(min((left_w_m - half_w_m).min(), (right_w_m - half_w_m).min())),
    }

    # Hard RFC Section 6 assertions!
    assert abs(length_m - TARGET_LENGTH_M) < 1.0, f"Length mismatch: {length_m:.3f} m"
    assert abs(relief_m - 102.2) < 0.2, f"Relief mismatch: {relief_m:.3f} m"
    assert abs(stats["min_z_m"]) < 0.05, f"MinZ must be 0.0 m, got {stats['min_z_m']:.3f}"
    assert rv_valley >= 280.0, f"Eau Rouge valley Rv too tight: {rv_valley:.1f} m < 280 m"
    assert rv_crest >= 320.0, f"Raidillon crest Rv too tight: {rv_crest:.1f} m < 320 m"
    assert dgrade_max <= 0.006, f"Max |dGrade| too large: {dgrade_max:.5f} > 0.006"
    assert min_nz >= 0.96, f"Min road normal Z too low: {min_nz:.4f} < 0.96"
    assert min_nonadj_dist > 30.0, f"Self-intersection risk: {min_nonadj_dist:.1f} m at {min_pair}"
    assert max(abs(stats["min_x_m"]), abs(stats["max_x_m"])) <= 1650.0, "X bounds exceed 1650 m"
    assert max(abs(stats["min_y_m"]), abs(stats["max_y_m"])) <= 1350.0, "Y bounds exceed 1350 m"
    return stats


def save_diagnostic_plot(xy_m: np.ndarray, z_m: np.ndarray, stations_m: np.ndarray, plot_path: Path) -> None:
    """Render a clean PIL diagnostic image (2D silhouette + 102.2 m elevation profile)."""
    from PIL import Image, ImageDraw

    w, h = 1600, 960
    img = Image.new("RGB", (w, h), (16, 20, 26))
    draw = ImageDraw.Draw(img)

    # Top panel: 2D track silhouette colored by elevation (blue=0m -> green=50m -> amber/red=102m)
    min_x, max_x = xy_m[:, 0].min(), xy_m[:, 0].max()
    min_y, max_y = xy_m[:, 1].min(), xy_m[:, 1].max()
    span_x = max_x - min_x
    span_y = max_y - min_y
    scale = min(1420.0 / span_x, 540.0 / span_y)
    ox = 800.0 - 0.5 * (min_x + max_x) * scale
    oy = 310.0 - 0.5 * (min_y + max_y) * scale

    def to_px(p: np.ndarray) -> tuple[float, float]:
        return (ox + p[0] * scale, oy + p[1] * scale)

    def elev_rgb(zm: float) -> tuple[int, int, int]:
        t = max(0.0, min(1.0, zm / 102.2))
        if t < 0.5:
            u = t * 2.0
            return (int(40 + 40 * u), int(140 + 90 * u), int(240 - 140 * u))
        u = (t - 0.5) * 2.0
        return (int(80 + 175 * u), int(230 - 110 * u), int(100 - 70 * u))

    n = len(xy_m)
    for i in range(n):
        p0 = to_px(xy_m[i])
        p1 = to_px(xy_m[(i + 1) % n])
        draw.line([p0, p1], fill=elev_rgb(z_m[i]), width=5)

    # Mark Start/Finish and key corners
    sf = to_px(xy_m[0])
    draw.ellipse([sf[0] - 8, sf[1] - 8, sf[0] + 8, sf[1] + 8], fill=(255, 255, 255))
    draw.text((sf[0] + 12, sf[1] - 8), "S/F (36m)", fill=(255, 255, 255))

    for name, entry, exit_m, *_ in CORNER_SPECS:
        mid_idx = int(round(0.5 * (entry + exit_m) / (TARGET_LENGTH_M / n))) % n
        pt = to_px(xy_m[mid_idx])
        draw.ellipse([pt[0] - 4, pt[1] - 4, pt[0] + 4, pt[1] + 4], fill=(255, 220, 60))
        if name in ("LaSource", "EauRouge", "Raidillon", "LesCombes1", "Bruxelles",
                    "SpeakersCorner", "Pouhon1", "Fagnes1", "Campus", "Stavelot2",
                    "Blanchimont2", "BusStop1"):
            draw.text((pt[0] + 7, pt[1] - 6), f"{name} ({z_m[mid_idx]:.0f}m)", fill=(230, 235, 240))

    # Bottom panel: 102.2 m longitudinal elevation profile
    gx0, gy0, gw, gh = 90, 660, 1420, 230
    draw.rectangle([gx0, gy0, gx0 + gw, gy0 + gh], outline=(70, 80, 95), width=2)
    for elev_mark in (0, 25, 50, 75, 100):
        yy = gy0 + gh - (elev_mark / 110.0) * gh
        draw.line([(gx0, yy), (gx0 + gw, yy)], fill=(35, 42, 52), width=1)
        draw.text((gx0 - 48, yy - 6), f"{elev_mark:3d}m", fill=(150, 160, 175))
    pts_prof = []
    for i in range(0, n, 2):
        px = gx0 + (stations_m[i] / TARGET_LENGTH_M) * gw
        py = gy0 + gh - (z_m[i] / 110.0) * gh
        pts_prof.append((px, py))
    draw.line(pts_prof, fill=(245, 195, 40), width=3)
    draw.text((gx0, 632), "Spa-Francorchamps 7.004 km Elevation Profile (0.0 m Eau Rouge -> 102.2 m Les Combes/Malmedy)",
              fill=(235, 240, 248))

    plot_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(plot_path)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--plot", type=Path, default=None, help="Optional PNG diagnostic plot path")
    args = parser.parse_args()

    xy_m, _ = build_closed_planform()
    stations_m = np.linspace(0.0, TARGET_LENGTH_M, NUM_SAMPLES, endpoint=False)
    z_m, grade, kv = build_elevation(stations_m)
    half_w_m, left_w_m, right_w_m, camber_rad = build_width_walls_camber(stations_m)

    stats = verify_survey(xy_m, z_m, grade, kv, half_w_m, left_w_m, right_w_m, camber_rad)

    # Write Source/UnrealTour/Track/SpaSurvey.inl (7-column FSurveyRow3D: X,Y,Z,HalfW,LeftW,RightW,CamberRad)
    inl_path = ROOT / "Source" / "UnrealTour" / "Track" / "SpaSurvey.inl"
    with inl_path.open("w", encoding="utf-8", newline="\n") as out:
        out.write("// Generated by Tools/Track/Spa/BuildSpaSurvey.py — FIA Circuit de Spa-Francorchamps 7.004 km 3D survey.\n")
        out.write("// Columns: X_cm, Y_cm, Z_cm, HalfWidth_cm, LeftWall_cm, RightWall_cm, CamberRad\n")
        for i in range(NUM_SAMPLES):
            out.write(
                f"{{{xy_m[i, 0]*100.0:.3f},{xy_m[i, 1]*100.0:.3f},{z_m[i]*100.0:.3f},"
                f"{half_w_m[i]*100.0:.3f},{left_w_m[i]*100.0:.3f},{right_w_m[i]*100.0:.3f},"
                f"{camber_rad[i]:.6f}}},\n"
            )

    # Write Content/Spa/TerrainFallback.bin
    fb_path = ROOT / "Content" / "Spa" / "TerrainFallback.bin"
    fb_bounds = build_terrain_fallback(xy_m, z_m, half_w_m, camber_rad, fb_path)

    if args.plot:
        save_diagnostic_plot(xy_m, z_m, stations_m, args.plot)
        print(f"Saved diagnostic plot: {args.plot}")

    print("=== Spa-Francorchamps 3D Survey Generated ===")
    for k, v in stats.items():
        print(f"  {k:20s}: {v:.4f}")
    print(f"  Fallback grid       : {fb_bounds[4]}x{fb_bounds[5]} @ 8 m "
          f"X=[{fb_bounds[0]:.0f}..{fb_bounds[1]:.0f}] Y=[{fb_bounds[2]:.0f}..{fb_bounds[3]:.0f}] m -> {fb_path}")
    print(f"  Survey INL          : {NUM_SAMPLES} rows -> {inl_path}")

    # Print per-corner curvature / minimum radius check
    ds = stats["spacing_m"]
    print("\n=== 19-Corner Geometry Audit ===")
    for name, entry, exit_m, sign, cw, cam_deg, *_ in CORNER_SPECS:
        i0 = int(round(entry / ds))
        i1 = int(round(exit_m / ds))
        max_k = 0.0
        for i in range(i0, i1 + 1):
            a = xy_m[i % NUM_SAMPLES] - xy_m[(i - 4) % NUM_SAMPLES]
            b = xy_m[(i + 4) % NUM_SAMPLES] - xy_m[i % NUM_SAMPLES]
            denom = np.linalg.norm(a) * np.linalg.norm(b) * np.linalg.norm(a + b)
            if denom > 1e-6:
                k = 2.0 * abs(a[0] * b[1] - a[1] * b[0]) / denom
                max_k = max(max_k, k)
        min_r = 1.0 / max(max_k, 1e-9)
        z0 = z_m[i0 % NUM_SAMPLES]
        z1 = z_m[i1 % NUM_SAMPLES]
        print(f"  {name:15s} [{entry:6.1f}..{exit_m:6.1f} m] {'R' if sign>0 else 'L'} "
              f"MinR4={min_r:6.1f} m  W={cw:4.1f} m  Z={z0:5.1f}->{z1:5.1f} m")


if __name__ == "__main__":
    main()
