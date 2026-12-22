# Vehicle dynamics and handling upgrade

This pass reviewed the gameplay vehicle-dynamics path and upgraded suspension and tire response while preserving the calibrated SU7 Ultra performance envelope. All measurements below are from the Win64 Development Editor build on branch `orca/upgrade-physics` (base `ddd9fe8`, previous telemetry commit `f3e57cc`). Local evidence is under `Saved/PhysicsFinal/`; the pre-pass baseline is under `Saved/Baseline/`.

## Review findings

The gameplay path is `TourUltra::Step` (pure tire/powertrain), `TourContact::Solve` (8-interval Chaos callback solver) and `TourSuspension::FWheelStep::Integrate` (game-thread path used on the straight runway and by legacy). Aero drag/downforce, battery, open front differential and independent rear motors were already calibrated and are untouched.

Weaknesses found and addressed:

1. **Suspension was a single linear spring plus linear damper with no roll coupling, bump stop or high-speed damping control.** There was no anti-roll bar, rebound was not differentiated from bump, and the only travel guard was a hard clamp at 12 cm. Over kerbs and compressions the body was under-controlled in roll and the drop rebound overshot.
2. **Lateral force stayed at 100% of peak beyond the peak slip angle.** The old cubic curve saturated at 7.16 degrees and never fell off, which made sliding and catching the limit less realistic.
3. **The circuit used two different contact integrators.** Centerline driving used coarse game-thread forces while edge/kerb contact used the 8-interval Chaos callback, so the same tire/suspension model was not evaluated identically in both regimes.
4. **Regeneration assumed the full friction brake request was transmitted.** Under combined slip the contact can transmit less; brake energy recovery could exceed the actual brake force.
5. **Combined-slip experiment rejected.** An in-progress vector-aligned combined-slip solver that let lateral force fall with drive/brake request was tested and rejected: at 30 Hz manual recovery it produced power oversteer (three wall hits, 71 degree slip) and failed the existing cleanliness gate. The final model keeps a lateral-priority friction ellipse, which matches the default ABS/TCS stability contract, and adds progressive post-peak falloff instead.
6. **Telemetry unit bug.** The dynamics test printed body roll/pitch by applying radians-to-degrees to already-degree values. The test now prints degrees directly; baseline values quoted below are corrected.

## What changed

- **New `Source/UnrealTour/Vehicle/Physics/TourVehicle.h`** shared by both contact paths:
  - Wheel rate 51 kN/m at contact, scaled by mass/1300 kg.
  - Asymmetric digressive dampers: 4,400 Ns/m compression / 5,600 Ns/m rebound below 0.18 m/s shaft speed, then 0.75 / 0.50 of that slope above the knee. Low-speed rates were tuned so the explicit 30 Hz straight path stays stable; high-speed compression was raised from an initial 0.35 to 0.75 after the ground drop check showed wheel penetration through the 12 cm stop with too-soft blow-off.
  - Progressive bump stop starting at 8.5 cm travel: `2.8e6 * over^2` N/m^2, reaching 3,430 N base (6,424 N at 2,435 kg) at 12 cm.
  - Anti-roll bars front 14,000 N/m, rear 11,000 N/m at contact (mass-scaled), with load-preserving, non-negative transfer clamped by available wheel load.
  - Shared `SlipAngle` helper with the existing 9 m/s low-speed regularisation and 7.16 degree design peak.
- **`TourContact.h` / `TourSuspension.h` / `TourMode.cpp`**: both contact paths now use `TourVehicle::CornerLoad` and `TourVehicle::AntiRoll`; suspension spring/damper/ARB/bump telemetry is propagated per wheel. `TourContact::LoadN` remains as the production wrapper for GroundCheck. Circuit Ultra now always uses the Chaos substep solver (`ContactSim->Begin(true, ...)`) so centerline and kerb contact share the same integration.
- **`UltraDrive.cpp/.h`**: smooth `SlipShape` (cubic rise to the 7.16 degree peak, then smooth falloff to an 82% sliding plateau with 0.8 width) and `CombinedForces` friction ellipse with lateral force from the slip-shape curve and longitudinal force capped to the remaining ellipse (`sqrt(1-S^2)`). The pure longitudinal branch is closed-form and preserves the calibrated straight-line result exactly. Regeneration is limited to the brake force actually transmitted by the combined contact.
- **Telemetry**: `power.csv` now also logs pitch/roll rates and body slip, plus per-wheel travel, compression velocity, spring/damper/ARB/bump forces and combined-slip utilization; `telemetry.csv` logs body pitch/roll/slip and per-wheel load/travel/spring/damper/ARB/bump/forces.
- **Tests in `VehicleDynamicsTests.cpp`** (existing tests were not relaxed): post-peak falloff monotonicity, friction-ellipse lateral retention under drive/brake and friction-limit utilization, low-speed slip bounds, drop rebound damping, ARB activity on a single-wheel bump, step-steer overshoot/sideslip bounds, plus new `UnrealTour.Drive.SuspensionModel` and `UnrealTour.Drive.FrameRateStability` automation tests.

## Before / after telemetry

### Straight-line envelope (TestUltra, 120 Hz)

| Metric | Baseline `ddd9fe8` | This branch |
|---|---:|---:|
| 0-100 s | 2.3889 | 2.3883 |
| 0-200 s | 5.8393 | 5.8388 |
| 400 m s / instantaneous km/h | 9.2459 / 253.046 | 9.2453 / 253.046 |
| Peak / terminal km/h | 361.773 | 361.773 |
| 100-0 m | 32.168 | 32.168 |
| 200-0 m | 125.082 | 125.082 |

Four-rate straight results (default and `--reference` TestUltra checks both exit 0; rate-sensitivity limits unchanged):

| Hz | 0-100 s | 0-200 s | 400 m s / km/h | Peak km/h | 100-0 m | 200-0 m | Drift / yaw |
|---:|---:|---:|---|---:|---:|---:|---|
| 30 | 2.392 | 5.832 | 9.244 / 253.18 | 361.773 | 32.159 | 125.042 | 0.001 m / 0.18 deg/s |
| 60 | 2.389 | 5.836 | 9.244 / 253.09 | 361.773 | 32.165 | 125.068 | 0.000 m / 0.00 deg/s |
| 120 | 2.388 | 5.839 | 9.245 / 253.05 | 361.773 | 32.168 | 125.082 | 0.001 m / 0.00 deg/s |
| 240 | 2.388 | 5.840 | 9.248 / 253.05 | 361.770 | 32.227 | 125.204 | 0.000 m / 0.00 deg/s |

The 30 Hz terminal residual yaw rose from 0.0046 deg/s to 0.18 deg/s after the stiffer rebound/ARB model; it stays inside the 1 deg/s straight gate with 1 mm total drift, and 60-240 Hz remain effectively zero. The 400 m trap, top speed and stopping distances are preserved to under 1 ms / 1 mm. No 300 km/h circuit target was added.

### Suspension and tire dynamics (`Saved/PhysicsFinal/dynamics/metrics.txt` vs `Saved/Baseline/dynamics/metrics.txt`)

| Measurement | Baseline | This branch |
|---|---:|---:|
| Drop 0.25 m rebound overshoot m | 0.0408 | 0.0344 |
| Drop peak load N / settle s | 12,474 / 0.608 | 13,336 / 0.617 |
| 4 cm bump peak load N / roll deg | 8,984 / 0.239 | 9,519 / 0.264 |
| 4 cm bump peak ARB N / front diag N | 0 / 4,210 | 962 / 4,668 |
| 300 km/h kerb body Vz m/s / peak load N | 0.0345 / 10,101 | 0.0345 / 11,114 |
| 300 km/h kerb travel m | 0.0491 | 0.0490 |
| 100 km/h brake distance m / peak pitch deg | 32.148 / 1.039 | 32.147 / 1.009 |
| 200 km/h brake distance m / peak pitch deg | 125.000 / 1.052 | 124.998 / 1.023 |
| Brake 100 min front share | 0.5054 | 0.5080 |
| Launch 0-100 s / peak drive N | 2.3917 / 10,486 | 2.3917 / 10,501 |
| Step steer final yaw deg/s / overshoot % / sideslip deg | 12.700 / 1.38 / 0.993 | 12.662 / 1.57 / 0.986 |
| Lateral force ratio at 7.16 / 10 / 15 / 20 / 25 deg | 1.000 / 1.000 / 1.000 / 1.000 / 1.000 | 1.000 / 0.965 / 0.883 / 0.850 / 0.837 |
| Low-speed measured slip deg (true 5.71) | 1.927 | 1.933 |

Steady cornering (25 m/s, 3 deg steer): 0.893 g (baseline 0.897 g), roll -1.484 deg, peak load 9,322 N (baseline 9,464 N). Mirrored left/right yaw and lateral g match to 0.0001.

The ARB increases peak single-wheel and kerb load transfer by about 10% and raises roll stiffness while keeping body roll near 1.5 deg at 0.9 g. The progressive bump stop and blow-off damping control hard landings and kerbs; as a deliberate trade-off, drop peak load is 6.9% higher than baseline because the hard 12 cm stop now carries load instead of an unrealistically linear damper spike.

### Frame-rate stability (new `UnrealTour.Drive.FrameRateStability` test)

| Hz | 100-0 m | Steady 25 m/s corner g | Peak roll deg | Peak travel m |
|---:|---:|---:|---:|---:|
| 30 | 31.801 | 0.6516 | 1.083 | 0.0170 |
| 60 | 32.031 | 0.6522 | 1.084 | 0.0170 |
| 120 | 32.147 | 0.6524 | 1.084 | 0.0171 |
| 240 | 32.205 | 0.6526 | 1.084 | 0.0171 |

Brake distance spread across 30-240 Hz is 1.27% and cornering spread is 0.15%, with finite, non-negative loads and travel inside limits. `Measure.cmd` Probe/LapTest pass at 60/120/240 Hz (Probe peak 157.15 km/h, brake X 75.02-75.11 m; LapTest 261.26-261.27 s, max error 0.92 m, zero contact loss).

### Racing driver (uncapped, two laps per rate)

| Run | Baseline standing / flying s | This branch standing / flying s | Min gap m (baseline -> this) |
|---|---:|---:|---:|
| Racing 30 Hz | 157.298 / 155.480 | 157.328 / 155.616 | 0.797 -> 0.782 |
| Racing 60 Hz | 157.221 / 155.493 | 157.298 / 155.569 | 0.793 -> 0.780 |
| Racing 120 Hz | 157.222 / 155.500 | 157.293 / 155.553 | 0.786 -> 0.774 |

All laps pass `TestRacingDriver.py`: four contacts, valid sectors, no chassis hits or recovery, positive 5 x 2 m footprint clearance. Sector times are unchanged within 0.06 s. The 0.05-0.12 s lap delta is from the new suspension load transfer and tire falloff, not from any driver or track change.

### Manual path (`TestManual.py 14`, 30/60/120 Hz and 75% grip at 60 Hz)

All four replays pass all seven scenarios (keys, pad, recover, late, wall, pulse, advice): exit 0, no cleanliness gate changed. Selected summary:

| Input/rate | Keys gap min / peak slip | Pad gap min / peak slip | Recover gap min / peak slip |
|---|---:|---:|---:|
| Keys/stick 30 Hz | 4.46 m / 5.43 deg | 5.14 m / 2.56 deg | 4.49 m / 3.11 deg |
| 60 Hz | 4.51 m / 5.84 deg | 5.15 m / 2.59 deg | 4.46 m / 3.06 deg |
| 120 Hz | 4.52 m / 5.56 deg | 5.15 m / 2.61 deg | 4.45 m / 3.04 deg |
| 75% grip 60 Hz | 4.48 m / 6.95 deg | 5.10 m / 2.40 deg | 4.69 m / 4.29 deg |

The late-braking, intentional wall and steering-pulse scenarios retain their expected single wall event / clean exit behavior. These are scripted controller-injection laps, not human or physical gamepad acceptance.

### Ground, kerb and C4 contact

- `CheckGround.ps1 -C4`: `TOUR GROUND PASS` at 30/60/120 Hz (`frames=969/1938/3876 errors=0`), drop impact/impulse within tolerance, fixed-mount C4 3,072 cases zero misses/outside tolerance, 101,610 seam/crossing samples zero mismatches.
- Moving C4 replay against the final 120 Hz capture: `TOUR C4 replay PASS cases=3072 failures=0`.
- Offline `TestKerbSweep.py` two repeats: zero missed/impulse/load/travel/velocity failures in every stall bucket; worst travel error 2.345 mm, load error 1.589%, body vertical speed 0.00182 m/s.

### Suites

- `Check.cmd -ExistingBuild` exit 0: all 13 UnrealTour editor tests (including `SuspensionModel`, `FrameRateStability`, `TireDynamics`, `HandlingDynamics`, `ProductionUltra`) report Success; Smoke, Probe, LapTest and AutoDrive 2-lap pass.
- `TestUltra.py` default and `--reference` both exit 0 on 30/60/120/240 Hz straight captures.
- `TestRacingDriver.py` exit 0 on 30/60/120 Hz racing captures.
- `TestManual.py 14` exit 0 on all four manual batches.

## Reproduce

```powershell
cmd /c Build.cmd
cmd /c "Check.cmd -ExistingBuild"
.\Measure.cmd
pwsh -File Tools\ManualTrials.ps1 -Batch 14
python Tools\TestManual.py 14
# straight 30/60/120/240 with -TourStraight -TourStraightTest and -TourPowerLog, then:
python Tools\TestUltra.py Saved\PhysicsFinal\straight30 Saved\PhysicsFinal\straight60 Saved\PhysicsFinal\straight120 Saved\PhysicsFinal\straight240
# racing 30/60/120 with -TourAI -TourAILaps=2 -TourOutput=... -TourPowerLog=..., then:
python Tools\TestRacingDriver.py Saved\PhysicsFinal\race30 Saved\PhysicsFinal\race60 Saved\PhysicsFinal\race120
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot Saved\PhysicsFinal\Ground -ReplayLog Saved\PhysicsFinal\straight120\power.csv
python Tools\TestKerbSweep.py Saved\PhysicsFinal\straight120\power.csv Saved\PhysicsFinal\SyntheticQA --repeat 2
```

Evidence files: `Saved/PhysicsFinal/check.log`, `dynamics/metrics.txt`, `dynamics/Automation.log`, `straight*/`, `straight-validation.log`, `race*/`, `race-validation.log`, `baseline-race-validation.log`, `manual-validation.log`, `measure.log`, `ground-check.log`, `Ground/`, `SyntheticQA/`, `kerbsweep.log`; raw manual captures are `Saved/Manual/replay14*.csv`.

## Merge guidance and remaining limits

- Branch `orca/upgrade-physics`; commit contains only `Source/UnrealTour/TourMode.cpp`, `Vehicle/TourSuspension.h`, `Vehicle/Physics/TourContact.h`, `Vehicle/Physics/UltraDrive.{h,cpp}`, `Vehicle/Physics/TourVehicle.h` (new), `Vehicle/Physics/VehicleDynamicsTests.cpp` and this report. No AI logic, track geometry, visuals, mesh, audio or UI were edited.
- Likely merge conflicts are limited to `TourMode.cpp` (with simultaneous AI/Silverstone edits), `TourContact.h` and `UltraDrive.*`; re-run `Check.cmd`, `TestUltra.py`, `TestRacingDriver.py`, `TestManual.py` and `CheckGround.ps1 -C4` after any merge.
- Remaining model limits: quasi-static tire with ideal peak-slip ABS/TCS and no independent wheel lock/spin state, tire heat/wear, wet compound map, camber/toe/anti-dive geometry, multi-gear shift dynamics (the vehicle is a single-speed EV; D1-D7 is display/audio synthesized), or active ESC yaw moment. Physical keyboard/gamepad and human limit-feel sessions remain owner-acceptance items; scripted laps and controller injection do not replace them.
