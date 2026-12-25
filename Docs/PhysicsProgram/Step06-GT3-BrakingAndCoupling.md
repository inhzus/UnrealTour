# Step 6 — GT3 Braking Calibration & Live Subsystem Coupling (Code-First)

## Summary of Changes
1. **Real FIA GT3 Cast-Iron Braking Calibration (`UltraDrive.h`, `TourMode.cpp`)**:
   - Replaced inherited SU7 Ultra carbon-ceramic/brake-by-wire/6600 N wheel-load defaults on the Huracán GT3 EVO2 profile with FIA GT3 regulations-compliant grey cast-iron rotors (380 mm F / 355 mm R), Pagid RSL29-class race pad friction curve, Brembo 6-piston F / 4-piston R mechanical hydraulic calipers (72 bar dual-master, 95 ms build tau), and GT3 static wheel load reference (`3200 N`, `LoadSlope = 0.085`).
   - Wired `TireState.Compound.LoadRefN` and `LoadSlope` into `FBrakeCue::Update` (`TourMode.cpp`) so the corner brake cue matches the GT3 load-sensitive tire model.
   - Fixed `RunGt3Stop` initial gear/RPM (`4th` at 200 km/h, `2nd` at 100 km/h) so braking validation does not start in 1st gear.
2. **Live Tire Thermal/Wear & Aero Coupling (`UltraDrive.h`, `UltraDrive.cpp`, `TourDriverAssistTests.cpp`)**:
   - Coupled B1 measured wheelspin/lockup slip (`EffKappa = max(|RelaxKappa|, |WheelSlipMeasured|)`) into `TO.SlipPowerW` so live lockups and TC-off wheelspin drive tread heating and wear.
   - Set GT3 outer tread thermal capacity to `Gt3TreadHeatCapacityJPerK = 3800 J/K` (`2.1 kg` thin race-slick outer tread × `1800 J/(kg·K)`) so cold slicks measurably warm up and gain grip during driving.
   - Verified live aero ride-height/pitch/roll/yaw coupling in `TourContact::Solve` (braking dive shifts CoP forward `1.483 → 1.214 m`; cornering roll produces asymmetric wheel downforce `ΔDown = 48.6 N`; sideslip generates restoring side force `502.6 N` and yaw moment `45.0 Nm`).
3. **Bench Interval Fix (`Tools/DriverAssistBench.py`)**:
   - Fixed `ebd_share_slew` to compute row-to-row elapsed time from `times[i] - times[i - 1]` (falling back to `dt[i]` only if `time_s` is absent), resolving a 9.5× off-by-one startup interval artifact without loosening any gate limits.

## Before / After Metrics (GT3 Huracán EVO2)
| Metric | Before (Step 5 `d6cab99`) | After (Step 6) | Real FIA GT3 Target |
|---|---:|---:|---|
| `100 → 0 km/h` braking | `25.19 m` (`1.66 g`) | **`28.51 m` (`1.49 g`)** | `26–32 m` (`1.4–1.6 g`) |
| `200 → 0 km/h` braking | `88.56 m` (`2.20 g`) | **`104.45 m` (`1.70 g`)** | `100–115 m` (`1.5–1.9 g`) |
| GT3 2-lap AutoDrive | `143.98 / 140.62 s` | **`143.242 / 139.744 s`** | `0` contact loss |
| SU7 2-lap AutoDrive | `138.12 / 137.67 s` | **`138.128 / 137.660 s`** | Zero regression |
| Cold slick warmup (8 s) | Static (`12 kJ/K`) | **`45.0 → 48.4 °C`, μ `0.918 → 0.927`, wear `> 0`** | Live thermal/wear |
| Braking dive CoP shift | Unchecked live | **`1.483 → 1.214 m`**, `ΔDown=48.6 N`, `Fy=502.6 N`, `Mz=45.0 Nm` | Live aero coupling |

## Parameter Provenance & Matching Tests
| Parameter | Value & Unit | Source / Rationale | Matching Test |
|---|---|---|---|
| `Gt3StaticWheelLoadRefN` | `3200 N` | Real: `1300 kg × 9.81 / 4 = 3188 N` static per-wheel load | `GT3LimitAndTransients` (brake_stop) |
| `Gt3SlickLoadSlope` | `0.085` (1/LoadRefN) | Real/Est: Pirelli P Zero DHE GT3 slick load sensitivity | `GT3LimitAndTransients` (brake_stop) |
| `Gt3TreadHeatCapacityJPerK` | `3800 J/K` | Real/Est: `2.1 kg` thin slick tread × `1800 J/(kg·K)` rubber Cp | `GT3LimitAndTransients` (tire_thermal) |
| `Gt3CastIronDensityKgM3` / `Cp` | `7200 kg/m³`, `480 J/(kg·K)` | Real: FIA GT3 mandated grey cast-iron rotors | `GT3LimitAndTransients` (brake_stop) |
| `Gt3Front/RearDiscRadiusM` | `0.190 m` / `0.1775 m` | Real: 380 mm F / 355 mm R Huracán GT3 EVO2 rotors | `GT3LimitAndTransients` (brake_stop) |
| `Gt3Front/RearPadMeanRadiusM` | `0.1425 m` / `0.133 m` | Real: `0.75 × OuterRadiusM` swept pad centroid | `GT3LimitAndTransients` (brake_stop) |
| `Gt3Front/RearPadMuOptimal` | `0.50` / `0.48` | Real: Pagid RSL29 / Brembo sintered race pad on cast iron | `GT3LimitAndTransients` (brake_stop) |
| `Gt3PadColdFraction` / `OptimalLowC` | `0.86`, `150 °C` | Real: Race pad cold bite below operating window | `GT3LimitAndTransients` (brake_stop) |
| `Gt3Front/RearPistonDiameterM` | `0.022 m` | Real/Est: 6-piston F / 4-piston R Brembo equivalent area | `GT3LimitAndTransients` (brake_stop) |
| `Gt3MasterMaxPressureBar` | `72 bar` | Real: FIA GT3 dual-master-cylinder mechanical line pressure | `GT3LimitAndTransients` (brake_stop) |
| `Gt3BrakeAttack/ReleaseTauS` | `0.095 s` / `0.055 s` | Real/Est: Mechanical hydraulic build/release lag (`bBrakeByWire=false`) | `GT3LimitAndTransients` (brake_stop) |

## Verification Summary
- `Build.cmd`: PASS (0 errors).
- `Check.cmd -ExistingBuild`: **64/64** automated tests PASS (including tightened `GT3LimitAndTransients` + `GT3Profile`), Smoke, Probe, LapTest, SU7 AutoDrive PASS.
- `ForceGraphReport.py`: GT3 **10/10 PASS**, SU7 **10/10 PASS**, self-test PASS.
- `DriverAssistBench.py`: `--self-test` **181/181 PASS**, GT3 **65/65 PASS**, SU7 **68/68 PASS**.
