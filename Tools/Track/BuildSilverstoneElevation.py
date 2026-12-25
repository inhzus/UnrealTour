"""Generate authentic FIA Silverstone GP 3D elevation (Z) & corner camber (CamberRad)
columns in Source/UnrealTour/Track/Silverstone.inl.

Keeps columns 0..4 (X, Y, HalfWidth, LeftWall, RightWall) bit-identical to the
committed FIA-refined 5,891 m layout, and appends columns 5..6 (Z_cm, CamberRad)
so all existing 5-column parsers remain 100% backwards-compatible while C++
consumes full 3D elevation and banking (compatible with RFC-MultiTrack-And-Spa
FSurveyRow3D).

The 2D macro elevation formula matches Source/UnrealTour/Track/CircuitElevation.cpp
identically so road, Venue.bin, 50 Nanite venue meshes, decals, furniture, barriers,
and terrain share one exact single-source-of-truth height surface.

Usage:
    mise exec -- python Tools/Track/BuildSilverstoneElevation.py [--check]
"""

from __future__ import annotations

import argparse
import math
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
INL_PATH = ROOT / "Source/UnrealTour/Track/Silverstone.inl"

# Exact mirror of TourCircuit::MacroElevationCm in CircuitElevation.cpp (units: metres).
LOBES = (
    # (cx_m, cy_m, rx_m, ry_m, amp_m)
    ( 420.0,  845.0, 960.0, 505.0, +12.5),  # Becketts / Chapel / Hangar Straight plateau
    (-320.0,  150.0, 620.0, 420.0,  +1.0),  # Stowe -> Vale gentle descent shoulder
    (1380.0,  220.0, 720.0, 540.0,  +5.0),  # Copse -> Maggotts climb
)

# Authentic FIA Silverstone GP 18 bends: (start_m, end_m, sign, target_camber_rad)
# Positive CamberRad = right edge lower (inward banking for right-hand corners).
# Negative CamberRad = left edge lower (inward banking for left-hand corners).
# Kept subtle (0.0030..0.0042 rad = 0.30%..0.42% = 4.5..6.3 cm across 15 m track),
# matching Silverstone's flat airfield heritage with authentic single-plane FIA
# superelevation while preserving 10/10 ForceGraph balance.
BEND_CAMBER = (
    ( 225.0,  345.0, +1, 0.0030),  # Abbey
    ( 410.0,  580.0, -1, 0.0032),  # Farm
    ( 720.0,  822.0, +1, 0.0038),  # Village
    ( 865.0,  975.0, -1, 0.0038),  # The Loop
    (1030.0, 1180.0, -1, 0.0032),  # Aintree
    (1760.0, 1940.0, -1, 0.0038),  # Brooklands
    (1975.0, 2205.0, +1, 0.0040),  # Luffield
    (2210.0, 2530.0, +1, 0.0035),  # Woodcote
    (2850.0, 3080.0, +1, 0.0035),  # Copse
    (3410.0, 3530.0, -1, 0.0032),  # Maggotts 1
    (3535.0, 3650.0, +1, 0.0035),  # Maggotts 2
    (3680.0, 3820.0, -1, 0.0036),  # Becketts 1
    (3830.0, 3980.0, +1, 0.0036),  # Becketts 2
    (4000.0, 4150.0, -1, 0.0032),  # Chapel
    (4800.0, 5060.0, +1, 0.0042),  # Stowe
    (5355.0, 5425.0, -1, 0.0036),  # Vale
    (5430.0, 5510.0, +1, 0.0036),  # Club 1
    (5515.0, 5725.0, +1, 0.0038),  # Club 2
)


def _raw_elev_m(xm: np.ndarray, ym: np.ndarray) -> np.ndarray:
    z = np.zeros_like(xm, dtype=np.float64)
    for cx, cy, rx, ry, amp in LOBES:
        z += amp * np.exp(-0.5 * (((xm - cx) / rx) ** 2 + ((ym - cy) / ry) ** 2))
    return z


def macro_elevation_cm(x_cm: np.ndarray, y_cm: np.ndarray) -> np.ndarray:
    xm = x_cm * 0.01
    ym = y_cm * 0.01
    z0 = float(_raw_elev_m(np.array([0.0]), np.array([-100.0]))[0])
    raw = _raw_elev_m(xm, ym) - z0
    dx = (xm - 0.0) / 170.0
    dy = (ym + 100.0) / 130.0
    r = np.sqrt(dx * dx + dy * dy)
    t = np.clip((r - 0.45) / 1.55, 0.0, 1.0)
    flat_mask = t * t * (3.0 - 2.0 * t)
    return (raw * flat_mask) * 100.0


def _smoothstep(edge0: float, edge1: float, x: np.ndarray) -> np.ndarray:
    t = np.clip((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def compute_camber_rad(stations_m: np.ndarray) -> np.ndarray:
    camber = np.zeros_like(stations_m, dtype=np.float64)
    blend_m = 32.0
    for start_m, end_m, sign, mag in BEND_CAMBER:
        env = _smoothstep(start_m - blend_m, start_m + 12.0, stations_m) * (
            1.0 - _smoothstep(end_m - 12.0, end_m + blend_m, stations_m)
        )
        camber += float(sign) * mag * env
    # Keep Hamilton Straight start/finish zone dead-level (0 camber near station 0 / 5891)
    start_clear = _smoothstep(80.0, 175.0, stations_m) * (
        1.0 - _smoothstep(5740.0, 5820.0, stations_m)
    )
    camber *= start_clear
    # Slight Gaussian smoothing across 9 samples (~18 m) for C2 curvature continuity
    radius = 12
    kx = np.arange(-radius, radius + 1, dtype=np.float64)
    kernel = np.exp(-0.5 * (kx / 3.5) ** 2)
    kernel /= kernel.sum()
    padded = np.concatenate([camber[-radius:], camber, camber[:radius]])
    camber = np.convolve(padded, kernel, mode="valid")
    # Force exact 0 camber at start grid indices [0..35] and [N-35..N-1]
    n = len(camber)
    idx = np.arange(n)
    grid_mask = _smoothstep(35.0, 80.0, idx) * (1.0 - _smoothstep(n - 80.0, n - 35.0, idx))
    camber *= grid_mask
    return np.clip(camber, -0.0085, 0.0085)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify Silverstone.inl without modifying it")
    args = parser.parse_args()

    lines = INL_PATH.read_text(encoding="utf-8").splitlines()
    row_pat = re.compile(r"^\s*\{([^}]+)\}")
    raw_rows = []
    for line in lines:
        m = row_pat.match(line)
        if m:
            vals = [float(v.strip()) for v in m.group(1).split(",")]
            raw_rows.append(vals[:5])

    arr = np.array(raw_rows, dtype=np.float64)
    n = len(arr)
    assert n == 2946, f"Expected 2946 survey samples, got {n}"

    spacing_m = 5891.0 / n
    stations_m = np.arange(n, dtype=np.float64) * spacing_m
    z_cm = macro_elevation_cm(arr[:, 0], arr[:, 1])
    camber_rad = compute_camber_rad(stations_m)

    dz_m = (np.roll(z_cm, -1) - np.roll(z_cm, 1)) * 0.01
    grade = dz_m / (2.0 * spacing_m)
    relief_m = (z_cm.max() - z_cm.min()) * 0.01
    print(
        f"Silverstone P2.2 Elevation: samples={n}, Z=[{z_cm.min()*0.01:+.3f}, {z_cm.max()*0.01:+.3f}] m "
        f"(relief={relief_m:.3f} m), Z[0]={z_cm[0]:.6f} cm, grade[0]={grade[0]*100:.5f}%"
    )
    print(
        f"Grades: |g| p50={np.percentile(np.abs(grade),50)*100:.3f}%, "
        f"p95={np.percentile(np.abs(grade),95)*100:.3f}%, max={np.abs(grade).max()*100:.3f}%"
    )
    print(
        f"Camber: range=[{math.degrees(camber_rad.min()):+.3f}, {math.degrees(camber_rad.max()):+.3f}] deg "
        f"([{camber_rad.min()*100:+.3f}%, {camber_rad.max()*100:+.3f}%]), camber[0]={camber_rad[0]:.6f} rad"
    )

    assert 11.0 <= relief_m <= 15.0, f"Relief {relief_m:.3f} m outside FIA 11-15 m target"
    assert abs(z_cm[0]) < 1e-6, f"Grid Z[0]={z_cm[0]} must be 0"
    assert abs(grade[0]) < 1e-5, f"Grid grade[0]={grade[0]} must be 0"
    assert abs(camber_rad[0]) < 1e-9, f"Grid camber[0]={camber_rad[0]} must be 0"
    assert z_cm.min() > -250.0, f"Min Z {z_cm.min()} cm must stay well above -300 cm"

    out_lines = [
        "// Generated by BuildSilverstone.py; high-speed corners refined by RefineSilverstoneCorners.py; "
        "FIA 3D elevation & camber by BuildSilverstoneElevation.py. CC BY 4.0, see CREDITS.md.",
        "// Columns: X_cm, Y_cm, HalfWidth_cm, LeftWall_cm, RightWall_cm, Z_cm, CamberRad",
    ]
    for i in range(n):
        x, y, hw, lw, rw = arr[i]
        out_lines.append(
            f"{{{x:.3f},{y:.3f},{hw:.3f},{lw:.3f},{rw:.3f},{z_cm[i]:.3f},{camber_rad[i]:.6f}}},"
        )
    new_text = "\n".join(out_lines) + "\n"

    if args.check:
        current = INL_PATH.read_text(encoding="utf-8")
        if current != new_text:
            raise SystemExit("Silverstone.inl is out of sync with BuildSilverstoneElevation.py")
        print("Silverstone.inl matches BuildSilverstoneElevation.py exactly.")
        return

    INL_PATH.write_text(new_text, encoding="utf-8", newline="\n")
    print(f"Wrote 7-column 3D survey to {INL_PATH}")


if __name__ == "__main__":
    main()
