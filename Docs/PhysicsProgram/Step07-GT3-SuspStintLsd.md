# Step 7 — GT3 Double-Wishbone Suspension, Tire Stint & Drexler LSD (Code-First)

## Summary of Changes
1. **GT3 Double-Wishbone Kinematics & Öhlins TTX36 4-Way Dampers (`TourSuspensionGeometry.{h,cpp}`, `TourVehicle.h`, `TourContact.h`)**:
   - Added `TourSuspension::FVehicleGeometry::MakeGT3()` (2.65 m wheelbase, 1.67/1.66 m track, 0.42 m CG, 0.340 m tire radius, `-0.98°` negative camber gain per 40 mm bump, `6.34°` caster, `0.034 m` front roll-center, `17.7%` front anti-dive, `18.0%` rear anti-squat).
   - Added `TourVehicle::Gt3Susp` (`CornerLoadGT3`, `AntiRollGT3`, `DamperForceGT3`) with race coilover wheel rates (`76/84 kN/m`), Öhlins TTX36 asymmetric digressive dampers (`6,000 / 8,200 Ns/m` low-speed, `0.10 m/s` blow-off knee, `0.36 / 0.30` high-speed kerb blow-off), race ARBs (`20 / 15.5 kN/m`), and progressive packers.
   - Wired `GetSuspensionLutGT3()` and zero-sum wishbone anti-dive / anti-squat pitch load transfer into `TourContact.h` for GT3 active mode (SU7 path unchanged).
2. **Multi-Lap GT3 Pirelli DHE Slick Stint Model (`TourTire.cpp`, `UltraDrive.h`)**:
   - Coupled ideal-gas cavity pressure to bulk carcass/air temperature (`0.70 * CarcassC + 0.30 * TreadC`) instead of surface flash temperature.
   - Configured Pirelli P Zero DHE GT3 stint constants (`72–102 °C` window, `85 °C` peak, overheat falloff to `0.78` at `135 °C`, `155 kPa` cold fill → `186 kPa` hot target, `14,500 J/K` carcass mass, `0.0045/MJ` stint wear, `78 °C` warm-grid start).
3. **GT3 Drexler Mechanical LSD (`UltraDrive.{h,cpp}`)**:
   - Set Huracán GT3 EVO2 1.5-way Drexler clutch-pack LSD parameters (`90 Nm` preload, `0.45` power ramp, `0.60` coast ramp, `1.5 rad/s` engagement reference).

## Before / After Metrics (GT3 Huracán EVO2)
| Metric | Before (Step 6 `3983da5`) | After (Step 7) |
|---|---:|---:|
| `100 → 0` / `200 → 0` braking | `28.51 m` (`-1.45°`) / `104.45 m` (`-1.55°`) | **`28.41 m` (`-0.83°`) / `104.14 m` (`-0.94°`)** |
| GT3 2-lap AutoDrive | `143.242 / 139.744 s` (`maxErr 5.21 m`) | **`143.195 / 139.762 s` (`maxErr 5.10 m`)** |
| SU7 2-lap AutoDrive | `138.128 / 137.660 s` | **`138.108 / 137.669 s`** (zero regression) |
| ForceGraph `vertical_load` max | `501.7 N` | **`7.1 N`** (`10/10 PASS`) |
| ForceGraph `longitudinal_balance` max | `465.9 N` | **`107.5 N`** (`10/10 PASS`) |
| Tire stint (cold → peak → hot) | Single warmup | **`40.0 °C/162.8 kPa (0.885)` → `80.3 °C/174.9 kPa (0.994)` → `126.6 °C/190.1 kPa (0.836)`**, wear `0.0275 → 0.0633` |
| Drexler LSD (preload / power / coast) | `80 Nm` / `0.45` / `0.30` | **`126.0 Nm` / `960.0 Nm` (`TL=-60, TR=1860`) / `486 vs 396 Nm`** |

## Parameter Provenance & Matching Tests
| Parameter | Value & Unit | Source / Rationale | Matching Test |
|---|---|---|---|
| `MakeGT3()` hardpoints | WB `2.65 m`, track `1.67/1.66 m`, CG `0.42 m` | Real: Huracán GT3 EVO2 double-wishbone geometry | `GT3Step7SuspStintLsd` (susp_gt3) |
| `Gt3Susp::Front/RearWheelRateNPerM` | `76,000 / 84,000 N/m` | Real: ~2.45–2.60 Hz GT3 aero-supporting spring rates | `GT3Step7SuspStintLsd`, `GT3LimitAndTransients` |
| `Gt3Susp::LowSpeedBump/ReboundNsPerM` | `6,000 / 8,200 Ns/m` | Real: Öhlins TTX36 low-speed pitch/roll control | `GT3Step7SuspStintLsd` (susp_gt3) |
| `Gt3Susp::DamperKneeMps` / `HighSpeed*` | `0.10 m/s`, `0.36 / 0.30` | Real: Öhlins shim-stack high-speed kerb blow-off | `GT3Step7SuspStintLsd` (kerb strike) |
| `Gt3Susp::AntiRollFront/RearNPerM` | `20,000 / 15,500 N/m` | Real/Est: 42/58 mid-engine GT3 roll stiffness balance | `GT3LimitAndTransients` (transients) |
| `CavityGasCarcassWeight` | `0.70` (dimensionless) | Physics: cavity inflation gas couples mainly to carcass | `GT3Step7SuspStintLsd` (tire_stint) |
| `Gt3Cold/OptimalPressureKPa` | `155 / 186 kPa` (`22.5 / 27.0 psi`) | Real: Pirelli P Zero DHE GT3 ideal-gas hot target | `GT3Step7SuspStintLsd` (tire_stint) |
| `Gt3WindowLow/High/HotTempC` / `HotGrip` | `72 / 102 / 135 °C`, `0.78` | Real: Pirelli DHE GT3 thermal window & overheat drop | `GT3Step7SuspStintLsd` (tire_stint) |
| `Gt3CarcassHeatCapacityJPerK` / `WearRate` | `14,500 J/K`, `0.0045/MJ` | Real/Est: race slick carcass mass & 30–45 min stint wear | `GT3Step7SuspStintLsd` (tire_stint) |
| `LsdPreloadNm` / `PowerLock` / `CoastLock` | `90 Nm`, `0.45`, `0.60`, `1.5 rad/s` | Real: Huracán GT3 Drexler 1.5-way clutch-pack LSD | `GT3Step7SuspStintLsd` (lsd_gt3) |

## Verification Summary (on `orca/physics-overhaul`)
- `Build.cmd`: PASS (0 errors).
- `Check.cmd -ExistingBuild`: **65/65** automated tests PASS (including new `UnrealTour.Drive.GT3Step7SuspStintLsd`), Smoke, Probe, LapTest, SU7 AutoDrive PASS.
- `ForceGraphReport.py`: GT3 **10/10 PASS**, SU7 **10/10 PASS**.
- `DriverAssistBench.py`: `--self-test` **181/181 PASS**, GT3 **65/65 PASS**, SU7 **68/68 PASS**.
- Canonical `C:\Users\suun\code\UnrealTour` `main` intentionally left untouched pending `gt3-paint` integration coordination.
