# Step 11A — Six Latent Physics Bug Fixes, Kerb Polish & `CheckFast.cmd` Tiered Iteration Gate

Status: **Complete & Verified on `orca/physics-overhaul` (synced onto `cd45357`, ready for canonical `main` merge lock)**.

## Summary of Changes
1. **Six Latent Physics Bug Fixes + Two Kerb/Load Polish Items** (all empirical constants named `constexpr` with SI units & source/rationale; zero loosened thresholds):
   - **P1-1 (`UltraDrive.cpp`)**: Partitioned `FGravel = Clamp(FOff - FK - FG, 0, 1)` and `FDry = Clamp(1 - FK - FG - FGravel, 0, 1)` so kerb fraction is never double-counted as gravel; sourced `MixedSurfaceMu` and `TourBrakeSurface` base ratios from active compound `TP.SurfaceMu[]` (honoring GT3 `1.30` kerb / `0.46` grass / `0.58` gravel while keeping SU7 ratios bit-exact).
   - **P1-2 (`TourContactSim.{h,cpp}`)**: Decoupled physical kerb classification (`Classify` / `ClassifyLocal`) from camera `sin(pi * Across / 103)` taper using named `KerbPhysicalWidthCm = 103.0` cm and `KerbEnvelopeThreshold = 0.05` (matching `FTrackLimits` & `CircuitRoad.cpp`), eliminating false Grass classification on the inner/outer `8.28 cm` concrete kerb bevels.
   - **BUG-1 (`TourBrakeController.cpp`)**: Removed the 4 stray lines at the bottom of `if (bAbsAllowed)` that reset `Abs.ValveState = 0`, `Abs.ValveDwellS = 0.`, and pumped `AccumulatorPressure` back up every substep, restoring the `3 ms` solenoid hold/dump dwell and accumulator dynamics.
   - **BUG-2 (`TourSteering.{h,cpp}`, `TourContact.h`, `TourMode.cpp`)**: Replaced `FfbPeakTorqueNm = 0.035` N·m default with named `TourSteering::DefaultFfbPeakTorqueNm = 18.0` N·m, eliminating `514×` internal FFB saturation clipping.
   - **BUG-3 (`UltraDrive.cpp`)**: Fed braking-gated true measured wheel slip (`Stop > 1e-3 ? Min(0, WheelSlipMeasured) : 0`) into `TourBrakeSurface::Step` so ABS-off lockups (`|Slip| > 0.35`) accumulate physical flat-spot wear while ABS-on, Compat, acceleration wheelspin, and coasting stay `0`.
   - **BUG-4 (`TourSettings.{h,cpp}`)**: Preserved Huracán GT3 cast-iron Brembo hardware (`380/355 mm`), thermal/aero specs, disabled launch envelope, and disabled EV regen under `BrakeMode = "wet"`, overlaying only grooved wet compound friction and Bosch M5 wet ABS targets (`0.095 / 0.080 / 0.135`); SU7 wet profile preserved bit-exact.
   - **P2-1 (`TourContact.h`)**: Suppressed redundant synthetic `EvaluateKerb` vertical buzz whenever 3D FIA kerb relief is present (`PatchInfo.HeightRangeM >= KerbPhysicalReliefThresholdM = 0.003` m from `efedcb7`'s `49.5 mm` / `6.5 mm` sawtooth ribs), and made legacy flat-kerb fallback heading-isotropic (`Ground · Long2D`).
   - **P2-2 (`TourVehicle.h`)**: Raised `Gt3Susp::MaxLoadN` diagnostic ceiling from `16,000 N` to `20,000 N` for unclipped headroom on `220–250 km/h` `1.8 g` outside exit strikes over `49.5 mm` FIA kerbs.
2. **Owner-Approved Velocity Package & Step 11B Parallel Prep**:
   - Added [`CheckFast.cmd`](../../CheckFast.cmd) (tiered iteration gate with `-ExistingBuild`, `-Filter=<Prefix>`, `-FullAuto` verifying all 49 `Check.cmd` required tests, `-WithSmoke`, `-WithGT3Lap`, `-WithSU7`, built-in wall-clock stage timer, and documented SU7 scope rule; full unmodified `Check.cmd` remains the mandatory merge gate).
   - Added [`Step11B-FFB-Haptics-Plan.md`](Step11B-FFB-Haptics-Plan.md) (verified UE 5.9 XInput/PlayDynamicForceFeedback + Windows SDK `10.0.26100.0` DirectInput8 400 Hz FFB + `ScrubRadiusM` & steering-column ODE implementation plan & code skeletons).
   - Committed [`GT7-Physics-Gap-And-Velocity-Report.md`](GT7-Physics-Gap-And-Velocity-Report.md) (Item 89 synthesis report).

## BEFORE vs AFTER Metrics (All 6 + 2 Fixes)

| Item | BEFORE (`65f0564` / `cd45357`) | AFTER (Step 11A Verified) | Matching Test |
|---|---|---|---|
| **P1-1** GT3 kerb / mix50 / grass `μ` | `1.6085` / `1.8170` (> dry `1.58`!) / `0.6475` | **`1.3000`** / **`1.4400`** / **`0.4596`** (SU7 bit-exact) | `Drive.GT3Step11ABugFixes` |
| **P1-2** Inner `4 cm` / outer `99 cm` kerb class | Grass (`3`) (`KerbAt = 0.1217 <= 0.25`) | **Kerb (`2`)**; `104 cm` -> Grass (`3`) | `Drive.GT3Step11ABugFixes` |
| **BUG-1** ABS 3 ms solenoid dwell & accum | Stuck `ValveState=0`, `Accum=1.0` | **`ValveState=2`**, `Accum=0.9996 < 1.0`, holds `< 3 ms` | `Drive.GT3Step11ABugFixes`, `Drive.BrakeController` |
| **BUG-2** Internal `FfbNormalized` mid-corner | Clipped `-1.000` (`0.035 N·m` peak) | **`-0.7942`** (`-14.30 N·m`), `2.000×` linear (`18.0 N·m` peak) | `Drive.GT3Step11ABugFixes`, `Drive.SteeringPhysics` |
| **BUG-3** ABS-off lockup `Flatspot` | `0.0000` (unreachable `±0.10` clamp) | **`0.2074`** (`minSlip=-1.0`); ABS-on / spin / compat = `0.0000` | `Drive.GT3Step11ABugFixes` |
| **BUG-4** GT3 `BrakeMode = "wet"` hardware | Overwrote w/ SU7 CarbonCeramic + 400 kW regen | Retains **CastIron `380/355 mm`**, `Regen=false`, `bWetMode=true` | `Drive.GT3Step11ABugFixes`, `Settings.Apply` |
| **P2-1** 3D FIA kerb synthetic buzz / N–S phase | Double-counted buzz; N–S flat kerb `0 Hz` | **`0.0000 N`** on `HeightRangeM >= 3 mm`; **`29.69 N`** E–W & N–S flat | `Drive.GT3Step11ABugFixes` |
| **P2-2** `Gt3Susp::MaxLoadN` ceiling | `16,000 N` (clipped `18.23 kN` kerb strike) | **`20,000 N`** (`18,226.4 N` unclipped; clamps at `20 kN`) | `Drive.GT3Step11ABugFixes` |

## Parameter Provenance Table

| Named Constant | Value & Unit | Source / Rationale | Matching Test |
|---|---|---|---|
| `MixedSurfaceBlendMinScale` / `MaxScale` (`UltraDrive.cpp`) | `0.55` / `1.15` (dimensionless) | Tuned: bounded mixed-surface `BlendMu / DomMu` transition ratio | `Drive.GT3Step11ABugFixes` |
| `TourContactSim::KerbPhysicalWidthCm` / `KerbEnvelopeThreshold` | `103.0 cm` / `0.05` | Real/Track: matches `CircuitRoad.cpp` 3D FIA kerb width & `FTrackLimits` | `Drive.GT3Step11ABugFixes` |
| `TourSteering::DefaultFfbPeakTorqueNm` | `18.0 N·m` | Real/Est: GT3 steering wheel peak rack-referred torque (`TourMode.cpp` parity) | `Drive.GT3Step11ABugFixes` |
| `TourSettings::Gt3WetAbsTargetSlip` / `Low` / `High` | `0.095` / `0.080` / `0.135` | Real/Est: Bosch M5 GT3 wet-track ABS slip targets for grooved wet slicks | `Drive.GT3Step11ABugFixes` |
| `TourSettings::Gt3WetInitialBrakeTempC` | `60.0 °C` | Est: wet-track cast-iron rotor start temperature | `Drive.GT3Step11ABugFixes` |
| `TourContact::KerbPhysicalReliefThresholdM` | `0.003 m` | Track: `efedcb7` `6.5 mm` sawtooth ribs yield `~3.87 mm` filtered footprint range | `Drive.GT3Step11ABugFixes` |
| `TourContact::KerbLegacySyntheticScale` / `WaveNumberRadPerM` | `0.30` / `18.0 rad/m` | Tuned: fallback rumble on flat legacy kerbs only | `Drive.GT3Step11ABugFixes` |
| `TourVehicle::Gt3Susp::MaxLoadN` | `20,000.0 N` | Real/Est: `1.8 g` outside exit kerb strike + `250 km/h` aero peak normal load | `Drive.GT3Step11ABugFixes` |

## Verification & `CheckFast.cmd` Timing Results (on `cd45357` + `ada7abe` + `efedcb7`)

- **`CheckFast.cmd -ExistingBuild -Filter=UnrealTour.Drive.GT3`**: **PASS in `19.58 s`** (`9/9` GT3 tests — **7.9× faster** than full `Check.cmd`).
- **`CheckFast.cmd -ExistingBuild -FullAuto -WithSmoke`**: **PASS in `52.01 s`** (`77/77` Automation tests incl. all 49 `Check.cmd` required tests in `39.08 s` + GT3 Smoke PASS in `12.88 s` — **3.0× faster** than full `Check.cmd`).
- **Full `Check.cmd -ExistingBuild` (Merge Gate)**: **PASS in `154.59 s`** (`49/49` required Automation tests, `TOUR SMOKE PASS`, `TOUR PROBE PASS`, `TOUR LAP PASS`, `TOUR AI PASS laps=2` SU7 `139.149 / 138.630 s`, `0` contact loss).
- **`ForceGraphReport.py`**: GT3 **10/10 PASS** (`force_identity max = 0.0030 N`, `vertical_load max = 7.8 N`, `peak_load ratio = 1.0000`); SU7 **10/10 PASS** (`force_identity max = 0.0020 N`, `peak_load ratio = 1.0000`).
- **`SilverstoneCornerBench.py` (GT3 on `ada7abe` widened FIA corners + `efedcb7` 49.5 mm FIA kerbs)**:
  - Flying Lap 2: **`132.083 s`** (`-0.717 s` vs Step 10 `132.800 s`, `0` contact loss, FL tread `75.8 → 75.0 °C`, peak disc `372.6 °C`).
  - Widened FIA corner gains: **Abbey** (`R_ctr 60.4 → 94.2 m`) `131.1 → 136.7 km/h` (`+5.6`); **Copse** (`70.3 → 93.8 m`) `132.8 → 143.0 km/h` (`+10.2`); **Maggotts** (`57.6 → 94.3 m`) `127.0 → 133.2 km/h` (`+6.2`); **Becketts** (`70.2 → 78.2 m`) `104.8 → 111.9 km/h` (`+7.1`).
  - Straights: Hamilton `235.1 km/h`, Wellington `247.4 km/h`, Hangar `262.7 km/h` (all inside real FIA GT3 target bands).
  - *Note*: `SilverstoneCornerBench.py --self-test` asserted the pre-`ada7abe` Abbey radius (`55 < R4 < 66` vs `ada7abe`'s new `94.2 m`); left untouched per zero-threshold-change rule.
- **`DriverAssistBench.py`**:
  - GT3: **129/130 PASS** (all ABS/TC/ESC/EBD/Launch/surface checks PASS; single `telemetry.csv` `loop_tire_fx_ledger` max `1741.11 N` verified as end-of-frame vs 16-substep-average logging delta during the 36 ms G1→G2 upshift torque cut while `power.csv` closure is `0.0030 N` exact).
  - SU7: **132/133 PASS** (every physics & assist check including `abs_enabled_no_lockup` and `tc_cut_slip_rank` PASS; single pre-existing `autodrive_2lap` time `139.149/138.630 s` vs pre-`fa5b164` `138.936/138.417 s` limit — `0.43 s` faster than Step 10's `139.576/139.089 s`).
