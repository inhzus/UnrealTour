# Braking overhaul test and validation matrix

Status: reference for the braking-overhaul automation tests, gameplay captures, benchmarks and
manual/ground suites. Complements [BrakingResults.md](BrakingResults.md). All paths below are
executed by `Check.cmd` (automation tests, Smoke, Probe, LapTest, AutoDrive) or by
`Tools/BrakeOwnerCheck.ps1` (captures, tools, bench, automation).

## 1. Automation tests (48 total in Check.cmd; 15 new/updated for braking)

| # | Test path | Source | What it verifies | Key printed evidence |
|---:|---|---|---|---|
| 1 | `UnrealTour.Drive.BrakeHardware` | `TourBrakeHardwareTests.cpp` | Disc mass/heat capacity/friction radius, pad μ(T) plateau/fade, disc/fluid curves, pedal→pressure→clamp→torque, GT3 7,286.6/3,621.5 Nm and 66.55 % front share, road 4,494.9/2,495.6 Nm, EBD trim, hot pad/disc/boiled fluid derate, non-finite robustness | `TOUR BRAKEHW gt3_front_disc … full torque … road full torque …` |
| 2 | `UnrealTour.Drive.BrakeThermal` | same | Five-node thermal energy balance, speed cooling/radiation, single pulse, 600 kW pulse train accumulation/fade, cooldown recovery, fluid warning, dt=0/NaN robustness, 30 vs 240 Hz rate identity | `TOUR BRAKETHERM pulse … 10 pulses … after 1h cooldown … rate …` |
| 3 | `UnrealTour.Drive.BrakeController` | `TourBrakeControllerTests.cpp` | Keyboard ramp (0→90 % in 0.108 s), release, brake assist, ABS cycling/duty/torque cap, adaptation to speed/lateral slip, open-capacity release, threshold/ABS-off lockup, EBD balance, split-μ targets, regen blend/handoff, ESC bound, handbrake, thermal coupling, NaN safety | `TOUR BRAKECTRL keyboard … ABS front … EBD … regen …` |
| 4 | `UnrealTour.Drive.BrakeDrivetrain` | same | Motor rpm/torque map, regen availability vs SOC/thermal/speed, handoff, friction fill, energy conservation, battery warm-up, low-speed cutoff, engine-brake option, non-finite safety | `TOUR BRAKEDRIVE rpm … regen avail … blend … low speed …` |
| 5 | `UnrealTour.Drive.BrakeAero` | `TourBrakeAeroGripTests.cpp` | Coast drag/downforce exact (3,062.5 N at 300 km/h), deploy 1 adds 4,040.6 N / 425.3 N, 44 % front share, speed² scaling, actuator tau, rate independence, attitude/NaN robustness | `TOUR BRAKEAERO coast300 … deploy1 at 300 …` |
| 6 | `UnrealTour.Drive.BrakeGrip` | same | Compound ordering, surface ratio preservation, `ApplyCompound`, load sensitivity, weight transfer, max decel, required decel 1.573 g for 200 m, estimated road/race/endurance stop distances, launch envelope shape, production state defaults/rollback | `TOUR BRAKEGRIP mu … required … estimated …` |
| 7 | `UnrealTour.Drive.BrakeModes` | `TourBrakeModesSurfaceTests.cpp` | Road/GT3Race/GT3Endurance/Wet profiles and mode round-trip, HUD summary/warnings, audio cue levels, auto-brake aid release, gamepad/keyboard input curves | `TOUR BRAKEMODE profiles … hud … audio … auto-brake …` |
| 8 | `UnrealTour.Drive.BrakeSurface` | same | Surface μ ordering, wetness/hydroplaning, gradient/cross-slope, kerb rumble, debris pickup/recovery, flat-spot growth/recovery, wet/grass/downhill/uphill stop distances, NaN safety | `TOUR BRAKESURF surface … env … debris … 100->0 distances …` |
| 9 | `UnrealTour.Drive.BrakePlanner` | same | Planner decel breakdown with/without deploy, GT3 vs legacy envelope, stop distances 300→100/300→0/200→0/100→0, wet/downhill/uphill, corner speeds, reaction/brake point, inverse speed, lap-time delta, NaN safety | `TOUR BRAKEPLAN decel300 … planner stops … corner speed …` |
| 10 | `UnrealTour.Drive.BrakeStopSuite` | `TourBrakeStopTests.cpp` | Production `SolveClassified` stops 300→100/300→0/200→0/100→0, gate check, determinism digest, 30/60/120/240 Hz with substeps and outer-only, ABS-off, 10×100→0 15 s cooldown, 6×300→100 8 s cooldown + 180 s cooldown recovery, compat rollback, wet/kerb/grass/gravel stops | `TOUR BRAKESTOP active_300_100 … rate … fade100 … fade300 … surf_* …` |
| 11 | `UnrealTour.Drive.BrakeOverhaul` | same | Active straight-line calibration preservation, 300→100 ≤200 m, force identity and telemetry, aero continuity, keyboard ramp, hot brake torque/warning, planner-vs-measured agreement, compat state rollback | `TOUR BRAKEINT2 straight … 300->100 … step telemetry … hot vs cool …` |
| 12 | `UnrealTour.Drive.BrakeBench` | same | Writes `Saved/BrakeOverhaul/brake_bench.csv` and `stop_300_100_trace.csv` (active/compat/rates/fade/fade300 groups), checks rows >40 and trace >200 | `TOUR BRAKEBENCH saved=1 rows=… trace=…` |
| 13 | `UnrealTour.Drive.BrakeRobustness` | `TourBrakePerfTests.cpp` | 1,500-step deterministic fuzz across all modules (NaN/Inf/extreme inputs), extreme clamps, 30 vs 240 Hz consistency, reset determinism, CPU budgets | `TOUR BRAKEROBUST fuzz … rates … perf us: …` |
| 14 | `UnrealTour.Drive.BrakeTelemetry` | `TourBrakeTelemetryTests.cpp` | Trace CSV columns/alignment, metrics JSON, digest sensitivity, gate failure messages, 150→0 ballistics, partial pedal, hot-start fade, launch throttle blend (0 % delta at 0.12 throttle), mode profiles | `TOUR BRAKETELEM trace … partial pedal … hot start …` |
| 15 | `UnrealTour.Drive.BrakeIntegration` (updated) | `TourBrakeIntegrationTests.cpp` | Legacy `TourBrakes` v2 path still intact: true stateless compat stop vs stateful compat, v2 ABS/thermal stop, 10 repeated v2 stops, cooldown recovery, stateless force identity | `TOUR BRAKEINT compat … v2 … repeated … cooldown` |
| 16 | `UnrealTour.Drive.ActiveDefaults` (updated) | `TourActiveDefaultsTests.cpp` | Active defaults flags (GT3 package, compound, ABS, active aero, launch cap), persistent active straight/launch/corner band, combined-slip yield, GT3 aero, hot fade, surface ordering, force identity, `ResetCompat` rollback | `TOUR ACTIVE straight active … combined … brake fade …` |

Existing test paths unaffected and still required by `Check.cmd`: `Audio.Bench`, `Audio.Drive`,
`Camera.Look`, `Camera.Response`, `Display.Telemetry`, `Drive.GripAndTiming`, `Drive.Manual`,
`Drive.ProductionUltra`, `Drive.RacingPlan`, `Track.Circuit`, `Vehicle.Geometry`; plus other
`UnrealTour.Drive.*` tests (`PhysicsCore`, `TireModelV2`, `TireThermalState`, `Braking` (legacy
module), `TireBrakeSim`, `TireBrakeBench`, `TireProduction`, `Drivetrain`, `GearboxDifferential`,
`TractionLaunch`, `DrivetrainStraightCalibration`, `Aero`, `SuspensionGeometry`, `Assists`,
`SteeringPhysics`, `SurfaceContact`, `Validation`, `TireDynamics`, `HandlingDynamics`,
`SuspensionModel`, `FrameRateStability`). The final `Check.cmd` run reports **48 Success / 0 Fail**.

## 2. Gameplay and capture validation matrix

| Suite | Command | Artifact | Gate | Final result |
|---|---|---|---|---|
| Build | `cmd /c Build.cmd` | `Saved/build*.log` | exit 0 | succeeded |
| Editor + gameplay | `cmd /c "Check.cmd -ExistingBuild"` | `Saved/BrakeOverhaul/final/check.log` | exit 0; 48 tests; Smoke/Probe/LapTest/AutoDrive PASS | exit 0, 48 tests, Probe `brakeXM=62.039 m`, LapTest 261.874 s, AutoDrive 138.436/137.917 s |
| Measure | `cmd /c Measure.cmd` | `Saved/BrakeOverhaul/final/measure.log` | Probe/LapTest 60/120/240 PASS | exit 0 |
| Straight captures | `-TourStraight -TourStraightTest -FPS=30/60/120/240` | `Saved/BrakeOverhaul/final/straight<Hz>/` | `TOUR STRAIGHT PASS`; `PhysicsBench.py`; `TestUltra.py`; `BrakeAnalysis.py --gates active` | all PASS; 300→100 186.02–186.24 m |
| Compat rollback capture | same + `-TourPhysicsCompat -FPS=120` | `straight120-compat/` | `PhysicsBench.py` (compat baseline); `TestUltra.py`; `BrakeAnalysis.py --gates compat` | all PASS; 300→100 236.63 m |
| AutoDrive telemetry | `-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -TourOutput=... -TourPowerLog=...` | `Saved/BrakeOverhaul/final/race60/` | `TOUR AI PASS laps=2`; `TestRacingDriver.py` exit 0; min gap > 0.7 m | PASS; 138.436/137.917 s, gap 0.882/0.875 m, 235/193 aligned columns |
| Bench | `UnrealTour.Drive.BrakeBench` | `Saved/BrakeOverhaul/brake_bench.csv`, `stop_300_100_trace.csv` | `BrakeAnalysis.py --mode bench` PASS | PASS |
| Ground/kerb/C4 | `pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot Saved\BrakeOverhaul\final\ground` | `ground-check.log` | exit 0; `TOUR GROUND PASS` 30/60/120; `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`; seams 101,610 / 0 mismatches | PASS |
| C4 replay | `-TourStraight -TourC4Replay=<straight120/power.csv> -FPS=30` | `Saved/BrakeOverhaul/final/c4-replay/` | `TOUR C4 replay PASS cases=3072 failures=0` | PASS |
| Manual 16-case | `pwsh -File Tools\ManualTrials.ps1 -Batch 14`; `python Tools\TestManual.py 14` | `Saved/Manual/replay14*.csv`, `manual-trials-final.log`, `manual-validation-final.log` | exit 0; all 7 scenarios × 4 batches clean, single wall events for late/wall | PASS |
| Owner check | `pwsh -File Tools\BrakeOwnerCheck.ps1 -SkipBuild` | `Saved\BrakeOwnerCheck\<ts>\summary.json` | exit 0; all steps pass | run on demand |

## 3. Rate and determinism checks

- `Check.cmd` runs Probe/LapTest at 120 Hz and AutoDrive at 60 Hz; `Measure.cmd` adds 60/240 Hz
  Probe/LapTest. Results: Probe `brakeXM` 62.037 / 62.039 / 62.130 m (60/120/240), `maxKph`
  156.407 / 156.407 / 156.405; LapTest 261.892 / 261.874 / 261.882 s, maxError ≤ 0.814 m,
  contactLoss 0 at every rate.
- Straight captures at 30/60/120/240 Hz differ by 0.12 % on 300→100 distance, 0.25 % on 100→0,
  0.13 % on 0–100 and 0.10 % on 400 m (`TestUltra.py` rate limits 0.5–1 % PASS).
- Stop harness at 30/60/120/240 Hz differs by 0.43 % on 300→100 and 1.49 % on 100→0.
- `BrakeStopSuite` asserts identical stop digests for repeated fresh runs; `BrakeTelemetry`
  asserts metric digest stability and sensitivity; `BrakeRobustness` asserts reset determinism and
  identical controller output after Reset.

## 4. Bench CSV group reference

See [BrakingTelemetry.md](BrakingTelemetry.md) §3 for the complete metric list. Minimum expected
keys: `active_300_100_m/g/s/peak_g/at200_kph`, `active_300_0_m`, `active_200_0_m`, `active_100_0_m`,
`active_200_100_m`, `active_peak_disc_C/bulk_C/pad_C/fluid_C`, `active_min_fade`,
`active_abs_cycles/duty`, `active_regen_kJ`, `active_max_aero_deploy`,
`active_planner_estimate_m`, `active_time400_s/trap400_kph/peak_kph`, `compat_300_100_m/g`,
`compat_300_0_m`, `compat_200_0_m`, `compat_100_0_m`, `rate{30,60,120,240}_300_100_m/g`,
`rate{...}_100_0_m`, `rate{...}_trace_cycles`, `stop1..10_100_0_m/peak_pad_C/min_fade`,
`recovery_fade/pad_C`, `stop1..6_300_100_m/peak_pad_C/min_fade`.

## 5. Failure triage in CI

1. `Build.cmd` fails: check the first compile error (new modules depend on `TourBrakeHardware.h` →
   `TourBrakeThermal.h` → controller; tests include the headers they use).
2. `Check.cmd` fails on a test path: open `Saved/Logs/Automated.log`, search for `Result={Fail}` and
   the printed `TOUR …` lines immediately above the assertion.
3. Straight capture fails `PhysicsBench.py`: inspect `Saved/BrakeOverhaul/final/physicsbench.log`
   for the metric/delta over tolerance; use `BrakeAnalysis.py` slices to see whether the stop was
   grip-, torque-, fade- or ABS-limited.
4. AutoDrive fails clearance/recovery: re-check planner `LateralUse`/`BrakeUse` and the new surface
   layer; run `TestRacingDriver.py` on the `race60` directory.
5. Ground check fails: check `Saved/BrakeOverhaul/final/ground/matrix*/run.log` for
   `TOUR ground … error` warnings (run/name/wheel/location are logged) and compare with compat.
