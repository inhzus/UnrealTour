# Vehicle physics overhaul results

Branch `orca/physics-overhaul`, based on `main` `5f11717` (physics commit `08bf963`). Plan: [PhysicsOverhaulPlan.md](PhysicsOverhaulPlan.md). All measurements are Win64 Development Editor builds on this branch with fixed timestep; raw logs are under `Saved/PhysicsOverhaul/` (untracked) and baseline captures under `Saved/Baseline/`.

## Baseline (main 5f11717, own worktree build, 2026-12-23)

`Saved/Baseline/straight{30,60,120,240}`:

| Hz | 0–100 s | 0–200 s | 400 m s / km/h | Peak km/h | 100–0 m | 200–0 m | Drift / yaw |
|---:|---:|---:|---|---:|---:|---:|---|
| 30 | 2.39153 | 5.83246 | 9.24388 / 253.178 | 361.773 | 32.159 | 125.042 | 0.001 m / 0.182°/s |
| 60 | 2.38875 | 5.83601 | 9.24433 / 253.092 | 361.773 | 32.165 | 125.068 | 0.000 m / 0.000°/s |
| 120 | 2.38834 | 5.83877 | 9.24533 / 253.046 | 361.773 | 32.168 | 125.082 | 0.001 m / 0.000°/s |
| 240 | 2.38822 | 5.84022 | 9.24799 / 253.050 | 361.770 | 32.227 | 125.204 | 0.000 m / 0.000°/s |

Baseline `Check.cmd -ExistingBuild` passes all 13 editor tests, Smoke, Probe, LapTest and AutoDrive 2-lap. Baseline `UnrealTour.Drive.*` tests pass (33.7 s wall for the Drive subset). Baseline reference JSON: `Docs/PhysicsBaseline.json`.

## Stage 1 — Measurement, telemetry and solver foundation

Commit: `ce0af08` Stage 1: fixed-step policy, deterministic replay, telemetry hashes and benchmark suite.

### What changed

- `TourPhysicsCore.{h,cpp}`: `FStepPolicy` (`MaxSubstep = 1/960 s`, min 1, max 32), `PlanSubsteps` (30/60/120/240 Hz → 32/16/8/4 substeps, zero for non-positive/non-finite dt), bounded `FAccumulator`, canonical FNV-1a `HashDoubles`/`HashBody`/`HashFinalState`, deterministic `RunReplay` (flat-road production solver, digest over forces/state/battery per frame).
- `TourContactSim.cpp`: Chaos callback now uses `PlanSubsteps(Dt)` instead of hard-coded 8 intervals; feedback samples and diagnostics sized for `MaxSubsteps=32`; `Substeps` and `SubstepsLast` propagated; `FTourGroundCheck::Outer` takes the actual substep count.
- `TourPhysicsBench.cpp`: pure-physics reference benchmarks: straight 2 s idle / 60 s full pedal / 10 s coast / full brake, launch, 100–0, 200–0, steady corner, slalom and step steer, all through the production `TourContact::Solve` contract.
- Telemetry: appended `solver_substeps,state_hash` to `power.csv` and `telemetry.csv` without reordering existing columns.
- Tests: `UnrealTour.Drive.PhysicsCore` (policy, accumulator, hash, replay determinism/sensitivity/rate convergence, reference benchmark bands).
- Tooling: `Tools/PhysicsBench.py` compares straight captures against `Docs/PhysicsBaseline.json` (metrics, force-sum/battery/grip validation, deltas, JSON output).

### Acceptance evidence

- `UnrealTour.Drive.PhysicsCore` and all existing `UnrealTour.Drive.*` tests pass (`Saved/PhysicsOverhaul/stage1/drive-tests.log`, exit 0).
- Policy table: 30 Hz 32 substeps / 60 Hz 16 / 120 Hz 8 / 240 Hz 4, inner step 1.041667 ms in every case.
- Replay determinism: repeated 2 s steering/brake replay digest identical (`12770312339937835520`), final pose identical; changed steering input changes digest; 30/60/120/240 Hz final speed spread < 1 %.
- Pure benchmark at 120 Hz: 0–100 2.3858 s, 0–200 5.8386 s, 400 m 9.2443 s / 253.016 km/h, peak 361.780 km/h, 100–0 32.141 m, 200–0 124.982 m; steady 25 m/s / 3° 0.8930 g (roll 1.504°); slalom peak 0.5164 g; step steer 12.662°/s with 1.57 % overshoot and 0.986° sideslip.
- Straight captures (30/60/120/240 Hz) unchanged from baseline within 0.003 s / 0.13 km/h; `PhysicsBench.py`: `PHYSICS BENCH PASS` for all four rates (`Saved/PhysicsOverhaul/stage1/bench.log`, `bench.json`). Telemetry new columns finite; `state_hash_unique` ≈ one per row.
- `Check.cmd -ExistingBuild` exit 0: all editor tests including the new `PhysicsCore` pass; Smoke PASS; Probe 60 Hz PASS (`maxKph=157.149`, `brakeXM=75.020`, `contactLoss=0`); LapTest PASS (`261.262 s`, `maxError=0.916 m`, `contactLoss=0`); AutoDrive 2-lap PASS (`145.135 s` / `144.893 s`, `contactLoss=0`).
- Stage 1 adds 360 lines of test/tool code; Stage 1 totals ~700 new/changed lines across 5 new files and 9 modified files.

## Stage 2 — Tire model v2

Commit: `239fd56` Stage 2: stateful tire model v2 with relaxation, combined slip, surfaces and thermal state.

### What changed

- New `TourTire.{h,cpp}`: `ESurface` (DryAsphalt/WetAsphalt/Kerb/Grass/Gravel), `FParams`, `FSurfaceParams`, `FTireState`, `FInputs`, `FOutputs`; `SlipCurve`/`GripAtLoad`/`SurfaceMu`/`SurfaceCrrScale`; `ThermalGripScale`/`WearGripScale`; `Relax` (exact exponential relaxation with τ = σ / max(v, v_floor), first call initialises to raw slip); `Evaluate` (LateralPriority compatibility mode and true slip-vector FrictionEllipse mode, camber thrust, pneumatic-trail self-aligning torque, friction-circle clamp); `StepThermal` (frictional heat from `|Fx·κ·v| + |Fy·tan(α)·v|`, hysteresis heat, convective + speed-dependent cooling, tread↔carcass exchange, flat calibrated grip window 75–110 °C, wear, cold-slip graining/recovery, heat-cycle counter); `StepWheel`/`FWheelDynamicsState` (torque-driven wheel spin/lock with slip ratio, combined lateral capacity loss when locked, static locking at standstill, thermal update).
- `UltraDrive.{h,cpp}`: `FContact` surface/wetness/camber fields; `FVehicleState` (4× tire state, params, mode, transient/thermal flags); stateful `Step(...,FVehicleState*,Dt)` overload with persistent lateral relaxation, thermal/wear grip scaling, surface rolling resistance, surface friction, tire telemetry, optional longitudinal transient and FrictionEllipse combined mode. The 6-argument/stateless path remains the exact calibrated compatibility path. `Grip`/`SlipShape` delegate to `TourTire`.
- `TourContact.h`/`TourContactSim.cpp`/`TourMode.{h,cpp}`: persistent `FVehicleState` flows through Chaos callback input/feedback and `Car.TireState`, reset on `ReturnToGrid`.
- Telemetry: appended per-wheel `tire_temp_C,tire_carcass_C,tire_wear_pct,tire_grain_pct,mu_scale,relax_alpha_deg,relax_kappa,align_torque_Nm` to `power.csv` and `telemetry.csv`.
- Tests: new `UnrealTour.Drive.TireModelV2` (surface ordering, load sensitivity, compatibility table, aligning torque/camber, friction-ellipse combined grid, relaxation timing/rate independence, thermal/wear/graining/heat cycles, wheelspin/lock, production relaxation/telemetry/surface override).

### Acceptance evidence (`UnrealTour.Drive.TireModelV2` and production captures)

- All `UnrealTour.Drive.*` tests pass (including the new `TireModelV2`): `Saved/PhysicsOverhaul/stage2/drive-tests.log`, exit 0.
- Measured tire metrics (`TOUR TIRE` rows):
  - surfaces: dry 1.2200, kerb 1.0492, wet 0.7564, gravel 0.5612, grass 0.5000; half-wet dry asphalt 0.9882.
  - load sensitivity: effective μ 1.29157 (1,600 N), 1.26555 (3,200 N), 1.23952 (4,800 N), 1.18747 (8,000 N); high-load clamp 1.22×0.72.
  - compatibility lateral: peak at 7.1620° ratio 1.000000; 10° 0.964538; 15° 0.882687; 20° 0.849898; 25° 0.836834 (matches pre-overhaul table).
  - aligning torque: peak 179.835 Nm at 4.26°, 5.987 Nm at 20°; zero at 0° and restoring sign.
  - friction ellipse grid max utilization 1.000000; lateral yield at 5°: −5445.8 N (κ=0) → −4539.8 N (κ=0.05) → −3165.1 N (κ=0.10).
  - relaxation: τ=0.0200 s at 20 m/s; force fraction at τ 0.647 (exponential discretisation); rate test 30/60/120/240 Hz identical to 1e-6.
  - thermal: 85.00 → 85.24 °C over 5 s of high-slip running; wear 4e-6; graining peak 4.25e-4 → 0 recovered; hot-run bounded below 200 °C; heat-cycle counter increments/resets/increments.
  - wheel dynamics: moderate drive slip κ=0.016 (< peak 0.10); high torque spins past peak; locked wheel lateral force −384 N vs free rolling −5576 N.
  - production relaxation: step from 2° to 5° at 30 m/s gives first response −4280.7 N vs steady −4872.3 N, settling to −4872.3 N within 1 s; ellipse production max utilization 0.9737.
- Straight captures (30/60/120/240 Hz) with persistent production state and `PhysicsBench.py`: `PHYSICS BENCH PASS` (`Saved/PhysicsOverhaul/stage2/bench.log`). At 120 Hz: 0–100 2.38834 s, 0–200 5.83876 s, 400 m 9.24533 s / 253.046 km/h, peak 361.773 km/h, 100–0 32.1676 m, 200–0 125.0819 m (baseline deltas ≤ 1e-4). Max logged tire temperature 85.045 °C, max wear 0.0007 %; new tire telemetry columns present and finite.
- `Check.cmd -ExistingBuild` exit 0: all editor tests plus `TireModelV2` pass; Smoke PASS; Probe 60 Hz PASS (`maxKph=157.149`, `brakeXM=75.013`, `contactLoss=0`); LapTest PASS (`261.263 s`, `maxError=0.904 m`, `contactLoss=0`); AutoDrive 2-lap PASS (`145.166 s` / `144.928 s`, `contactLoss=0`).
- Known limits: default thermal grip window is deliberately flat 75–110 °C to preserve the calibrated envelope; narrower window/wear tuning is exposed through `TourTire::FParams` for owner feel acceptance. Longitudinal relaxation and full FrictionEllipse are implemented and tested but not the default production combined mode (keeps the existing ideal ABS/TCS force identity and lateral-priority contract). Wheel aerodynamic drag/rolling resistance off-track use the surface table.

## Stage 3 — Drivetrain, differential, gearbox/shift, regen and launch logic

Commit: `830c187` Stage 3: drivetrain torque curves, gearbox shifts, differentials, energy, launch control and telemetry. Status: implemented and verified below.

### What changed (Stage 3)

- New `TourDrivetrain.{h,cpp}` (pure POD, no allocations, safe for the Chaos callback state):
  - `FTorqueCurve`: analytic production curve matching `TourUltra::FMotor::TorqueNm` operation-for-operation, plus multi-point table interpolation/clamping and power computation.
  - `FShiftConfig`/`FShiftState`/`StepGearbox`: configurable gear ratios/final drive, wheel↔motor rpm conversion, auto up/down schedule with hysteresis, manual requests, shift-cut timer (torque interrupt), rev-match blip timer. Default is a single gear with launch/shift inactive.
  - `FDifferentialConfig`/`SplitAxle`: open, clutch LSD (preload, power/coast ramp, locking torque cap), locked and torque-vectoring modes; total axle torque preserved and non-negative clamp.
  - `FEnergyState`/`StepEnergy`: DC power limit (SOC-dependent peak, rated + burst, SOC energy), regen 400 kW / SOC / charge taper, low-speed regen blend, SOC and burst recovery accounting; `FrictionFillN` blends friction brake with transmitted regen.
  - `FLaunchConfig`/`FLaunchState`/`StepLaunch`: arming at standstill full throttle, ramped slip target, proportional torque cut, over-slip abort timer, run/abort counters.
  - `FConfig`/`FState`/`StepState`: aggregate frame step returning shift cut, gear, launch scale, diff mode and blip.
- `UltraDrive.{h,cpp}`: `FVehicleState` now holds `DriveConfig`/`DriveState`; production `TourUltra::Step` uses the analytic torque curves (bit-identical to `FMotor`), gearbox shift cut, launch control hook and exposes `Gear`, `ShiftCut`, `LaunchScale`, `DiffMode`. Defaults keep the single-speed open-diff EV allocation exact.
- Telemetry: appended `gear,shift_cut,launch_scale,diff_mode` to `power.csv` and `telemetry.csv` (104 telemetry columns and 146 power columns verified equal per row on a 2-lap capture).
- Tests: new `UnrealTour.Drive.Drivetrain` covering torque curves, gearbox/shift cut/rev-match, differential modes, energy/regen/SOC/burst/friction fill, launch control behaviour and deterministic wheel-dynamics launch, and production integration.

### Acceptance evidence (Stage 3)

- `UnrealTour.Drive.Drivetrain` and all existing `Drive.*` tests pass (`Saved/PhysicsOverhaul/stage3/drive-tests.log`, exit 0).
- Measured (`TOUR DRIVE` rows): analytic curve max difference from `FMotor` 0.000e+00 and base power 288,000 / 425,000 W; upshift cut 0.125 s at 120 Hz for 0.12 s configuration; open diff 2000/2000 Nm, LSD 1500/2500 Nm (lock 500 Nm drive, 900 Nm coast); launch simulation with control 2.5708 s to 100 km/h, repeat difference 0.000000 s, peak slip 0.9218 vs 12.1584 without launch control (no-LC 2.8292 s); production gearbox shift cut removes drive torque and reports gear 2; production launch control arms with `Runs=1`; default drivetrain telemetry neutral (gear 1, cut 1, launch 1, diff 0).
- Straight captures (30/60/120/240 Hz) with Stage 3 build identical to Stage 2 within 1e-6 s / 0.001 km/h (`Saved/PhysicsOverhaul/stage3/bench.log`): at 120 Hz 0–100 2.38834 s, 0–200 5.838764 s, 400 m 9.245328 s / 253.046 km/h, peak 361.773 km/h, 100–0 32.1676 m, 200–0 125.0819 m; `PhysicsBench.py` PASS; `TestUltra.py` exit 0.
- `Check.cmd -ExistingBuild` exit 0: all editor tests pass (13 original + `PhysicsCore`, `TireModelV2`, `Drivetrain`); Smoke PASS; Probe 60 Hz PASS (`maxKph=157.149`, `brakeXM=75.013`, `contactLoss=0`); LapTest PASS (`261.263 s`, `maxError=0.904 m`, `contactLoss=0`); AutoDrive 2-lap PASS (`145.166 s` / `144.928 s`, `contactLoss=0`).
- Racing capture at 60 Hz with telemetry: `TestRacingDriver.py` exit 0, lap 1 145.166 s, lap 2 144.928 s, min gap 0.700 m, no invalidity/contact loss; `telemetry.csv` 104 columns / 17,406 rows and `power.csv` 146 columns / 17,406 rows, all rows column-aligned.
- Known limits: generalized multi-gear, LSD/vectoring and launch control are implemented and tested through `FVehicleState.DriveConfig`/`TourDrivetrain` but production defaults remain the calibrated single-speed open-differential EV; launch control is off by default to preserve the straight-line envelope; the battery remains the existing energy/burst proxy (no cell temperature or inverter thermal model); shift-cut/rev-match are not yet exercised by any production multi-gear vehicle or HUD gear state.

## Code, test and documentation totals (Stages 1–3)

- New C++ source/tests (lines): `TourPhysicsCore.h` 105, `TourPhysicsCore.cpp` 154, `TourPhysicsBench.cpp` 335, `TourPhysicsTests.cpp` 196, `TourTire.h` 184, `TourTire.cpp` 316, `TourTireTests.cpp` 465, `TourDrivetrain.h` 155, `TourDrivetrain.cpp` 320, `TourDrivetrainTests.cpp` 352 — **2,582 new C++ lines**; modified existing physics/telemetry/test files add ~290 lines (3,288 lines in `Source/Tools` diff vs `dc790a7`).
- Tooling/docs: `Tools/PhysicsBench.py` 138 lines, `Docs/PhysicsBaseline.json` 25, `Docs/PhysicsOverhaulPlan.md` 625, `Docs/PhysicsOverhaulResults.md` this file — **~900 lines**.
- New automation tests: 3 (`UnrealTour.Drive.PhysicsCore`, `UnrealTour.Drive.TireModelV2`, `UnrealTour.Drive.Drivetrain`), joining the 13 existing editor test paths; total 16 automation tests run by `Check.cmd`.
- New telemetry columns: power.csv +22 (solver_substeps, state_hash, 4×8 tire state, 4 drivetrain fields), telemetry.csv +22.

## What remains (Stages 4–10) and how to continue

Stages 1–3 are complete on this branch. Stages 4–10 are specified in [PhysicsOverhaulPlan.md](PhysicsOverhaulPlan.md) and not yet implemented:

1. **Stage 4 — Suspension geometry and 3D dynamics**: add `TourSuspensionGeometry` double-wishbone hardpoint solver (camber/toe/caster/trail/roll-centre/anti-dive/anti-squat/motion ratio), sprung/unsprung split with wheel-hop state, camber/toe feed into `TourTire`, 3D inertia refinement, optional chassis flex, `UnrealTour.Drive.SuspensionGeometry` test.
2. **Stage 5 — Braking system**: `TourBrakes` hydraulic torque vs pedal/bias, disc thermal fade/recovery, per-wheel ABS using `TourTire::StepWheel`, handbrake, ESC brake-delta interface, regen blend; keep 100–0 32.17 m / 200–0 125.08 m; `UnrealTour.Drive.Braking` test.
3. **Stage 6 — Aerodynamics**: `TourAero` maps for drag/downforce, ride-height/ground effect, pitch/roll/yaw balance, cooling/drafting; keep 3,062.5 N drag at 300 km/h and 361.77 km/h top speed; `UnrealTour.Drive.Aero` test.
4. **Stage 7 — Assists and torque vectoring**: `TourAssists` TC/ESC/launch/diff modes/vectoring expressed as torque/brake interventions with per-mode presets and intervention telemetry; off mode equal to baseline; `UnrealTour.Drive.Assists` test.
5. **Stage 8 — Steering, input and FFB physics**: Ackermann/rack geometry, self-aligning torque using `TourTire::FOutputs::AlignTorqueNm`, progressive keyboard/gamepad curves, FFB/motion feel hooks; `UnrealTour.Drive.SteeringPhysics` test.
6. **Stage 9 — Surface/contact/environment**: full surface map (kerb rumble, wet, gravel), slope/camber force, floor contact, barrier response; re-run C4/CheckGround/kerb sweep; `UnrealTour.Drive.SurfaceContact` test.
7. **Stage 10 — Validation, calibration and performance**: scenario library (skidpad/slalom/braking/launch/aero/kerb/endurance), regression bands JSON, CPU step-cost budgets, 30–240 Hz robustness, full regression runner and owner acceptance protocol; `UnrealTour.Drive.Validation`/`Performance` tests.

Continuation commands from this worktree:

```powershell
# edit next stage, then build and run the targeted editor tests
cmd /c Build.cmd
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe' "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.Drive.;Quit" -TestExit="Automation Test Queue Empty" -abslog="$PWD\Saved\overhaul-drive.log"
cmd /c "Check.cmd -ExistingBuild"
# straight capture + benchmark (UE bundled python if no system python):
$ue='C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$py='C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe'
# for each Hz in 30,60,120,240: run -TourStraight -TourStraightTest -TourPowerLog=Saved\PhysicsOverhaul\<stage>\straight$hz\power.csv
& $py Tools\PhysicsBench.py Saved\PhysicsOverhaul\<stage>\straight*
# racing + manual + ground:
#   -TourAI -TourAILaps=2 -TourOutput=<dir> -TourPowerLog=<dir>\power.csv -> & $py Tools\TestRacingDriver.py <dir>
#   pwsh -File Tools\ManualTrials.ps1 -Batch 14 ; & $py Tools\TestManual.py 14
#   pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot Saved\PhysicsOverhaul\<stage>\Ground
git add <stage files> ; git commit -m "Stage N: ..."   # local only, no push
```

### Owner acceptance protocol for the completed stages

Scripted tests and telemetry cannot replace human feel sign-off. For Stage 2/3 acceptance the owner should run `Play.cmd` (manual keyboard + gamepad) and `DriveAI.cmd`:

1. Low-speed stop/start, full-throttle launch from rest, 100–0 and a trail-braking corner entry: confirm throttle/brake force builds progressively, no snatch or oscillation, and ABS/TCS behaviour stays composed.
2. Step steer and slalom at 80–160 km/h and a fast corner plus kerb: confirm turn-in is responsive without a vague delay (lateral relaxation σ=0.40 m default can be tuned through `TourTire::FParams::RelaxLatM`), the limit is catchable, and kerb/off-track excursions do not snap.
3. Check tire telemetry in `power.csv` (temperature/wear/relax/align columns) after a stint; optionally request a Stage 2 follow-up to narrow the 75–110 °C full-grip window or enable FrictionEllipse launch/TC defaults if the baseline-compatible setting feels too conservative.
4. `DriveAI.cmd` (or `-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60`) should report `TOUR AI PASS laps=2` with zero contact loss; note any lap-time or balance change relative to the recorded 145.2 s / 144.9 s laps.

## Final verification (Stages 1–3)

- **Manual scripted regression**: `pwsh -File Tools\ManualTrials.ps1 -Batch 14` exit 0 and `TestManual.py 14` exit 0 across all four batches (keys/pad/recover/late/wall/pulse/advice at 30/60/120 Hz and 75 % grip 60 Hz). Sample rows: keys gap 4.39 m / peak slip 7.61° (75 % grip batch), pad gap 5.10 m / 2.42°, recover 4.66 m / 4.37°, intentional wall 1 wall event, pulse 3.35 m / 4.89°, advice 6.01 m / 2.08°. Logs: `Saved/PhysicsOverhaul/stage3/manual-trials.log`, `manual-validation.log`.
- **Ground/kerb matrix**: `Tools\Vehicle\CheckGround.ps1` exit 0 at 30/60/120 Hz (`TOUR GROUND PASS frames=3876 errors=0`), 0 skipped kerb phases across 300/350 km/h and 15°/90°, impulse error ≤ 0.75 %, crest error ≤ 0.25 cm, 101,610 seam/crossing samples with 0 mismatches, contact solver cost p99 41.7 µs / worst 8 frames 353.9 µs. Log: `Saved/PhysicsOverhaul/stage3/ground-check.log`.
- **Commits on `orca/physics-overhaul`** (local, not pushed):
  - `dc790a7` Add ten-stage vehicle physics overhaul plan
  - `ce0af08` Stage 1: fixed-step policy, deterministic replay, telemetry hashes and benchmark suite
  - `239fd56` Stage 2: stateful tire model v2 with relaxation, combined slip, surfaces and thermal state
  - `830c187` Stage 3: drivetrain torque curves, gearbox shifts, differentials, energy, launch control and telemetry
  - final docs commit: closes out results/plan status
- Working tree base for integration: branch `orca/physics-overhaul` from main `5f11717`; only `Source/UnrealTour/Vehicle/Physics/*`, `TourMode.{h,cpp}`, `TourGroundCheck.{h,cpp}`, `TourPowerLog.cpp`, `TourRecording.cpp`, `Tools/PhysicsBench.py` and `Docs/*` touched.
## Canonical tire/brakes reconciliation (parallel track B)

Decision: adopted track B's `TourTire` (helper worktree `orca/physics-tire-brakes`, commits `5e823a0`/`205e455`) as the single canonical tire implementation and merged its `TourBrakes`, `TourTireBrakeSim`, tests, benchmark, `Docs/TireBrakingModel.md` and `Tools/TireBrakeBench.py` into this branch. The lead's earlier Stage 2 `TourTire` was replaced because track B's module is a superset (five-surface table with absolute rolling resistance, toe/steer offsets, camber grip loss, pressure state, stiffer wheel-dynamics solver, brake stack, deterministic 4-wheel harness and five automation tests including bit-identical compatibility); our production `FVehicleState` integration, telemetry, persistent relaxation/thermal plumbing and benchmark/replay tests were retained and adapted to the canonical API. Production keeps a calibrated tire-thermal parameter profile (`HeatFraction=.05`, slow cooling, flat 75-110 C window, no pressure-grip penalty) and the `LateralPriority` combined mode as defaults so the straight-line envelope is unchanged (120 Hz: 0-100 2.38834 s, 400 m 9.245328 s / 253.046 km/h, peak 361.773 km/h, 100-0 32.1676 m, 200-0 125.0819 m; `PhysicsBench.py` PASS at 30/60/120/240 Hz), while module defaults and configurable `FVehicleState` fields expose the more aggressive thermal profile, `FrictionEllipse` combined slip and `bLongitudinalTransient`. Added `UnrealTour.Drive.TireProduction` for production integration; canonical module tests are `TireModelV2`, `TireThermalState`, `Braking`, `TireBrakeSim` and `TireBrakeBench` (all Drive tests pass, exit 0). `TourBrakes` is present and tested in the module/harness; production braking wiring lands in Stage 5.

## Stage 4 — Suspension geometry and 3D rigid-body dynamics

Commit: Stage 4 (suspension geometry module + telemetry).

### What changed

- New `TourSuspensionGeometry.{h,cpp}`: corner-local double-wishbone solver (`FHardpoints`, `FCornerGeometry::AtTravel`) that numerically solves lower/upper arm rotations and upright rotation for a target wheel travel; outputs camber, toe/bump steer (tie-rod length constraint solved by bisection), caster, scrub radius, mechanical trail, motion ratio / wheel-rate scale, track change, front-view instant centre and roll-centre height, side-view anti-dive / anti-squat and axle roll-centre average. `FVehicleGeometry::MakeSU7()` provides front/rear hardpoints for the SU7 envelope; `ComputeBoxInertia` and `ComputeInertiaTensor` provide 3D rigid-body inertia with parallel-axis CG shifts; `StepUnsprung` integrates an unsprung wheel-hop corner (tire spring/damper + suspension wheel rate/damper + progressive travel stops) with semi-implicit substeps ≤ 1/960 s.
- Production telemetry: appended per-wheel `fl/fr/rl/rr_camber_deg` and `_toe_deg` to `power.csv` and `telemetry.csv` from the geometry solver at the logged suspension travel. Production force path stays on the calibrated single-mass `CornerLoad`/`AntiRoll` envelope by default (geometry coupling, active camber/toe grip and unsprung mass model remain opt-in through the module/`FVehicleState` configuration; rollback is the existing `TourVehicle.h` path).
- Test: new `UnrealTour.Drive.SuspensionGeometry` covering static/monotonic kinematics, symmetry, caster/scrub/trail, motion ratio, roll-centre height, anti-dive/squat, inertia positivity/parallel-axis shift and unsprung bump convergence.

### Acceptance evidence

- Measured (`TOUR SUSPGEO` rows): static camber 0.0000°, toe 0.0000°, caster 4.160°, scrub −0.0167 m, trail 0.0167 m, motion ratio 0.6007, roll-centre height 0.1055 m (rear 0.1017 m), anti-dive 45.43 %, front anti-squat 10.26 %; bump 8 cm camber −1.9076° (monotonic), bump steer 0.5439°, track change −0.0078 m, motion ratio 0.6075; droop 6 cm camber +0.9548°; inertia Ixx/Iyy/Izz 867.9 / 4920.7 / 5611.9 kg·m², elevated CG +0.30 m raises Ixx/Iyy by parallel-axis terms; unsprung 4 cm bump peak travel 0.0322 m, peak load 8153.8 N, minimum load 5502.5 N, settles to 0.00000 m / 0.00000 m/s.
- `UnrealTour.Drive.*` all pass (exit 0), including existing HandlingDynamics/SuspensionModel/FrameRateStability and new SuspensionGeometry.
- Straight 120 Hz capture after Stage 4 passes (`TOUR STRAIGHT PASS peakKph=361.773`) with unchanged 120 Hz envelope (PhysicsBench PASS); telemetry columns align and include camber/toe.
- Known limits: default production corner loads still use the calibrated `TourVehicle` spring/damper/ARB/bump-stop model; the kinematic geometry and unsprung model are available and tested but not force-coupled by default to keep the calibrated envelope and rate stability. Owner visual/feel acceptance for geometry coupling (camber curves, anti-dive pitch, wheel-hop) remains open.

## Stage 5 — Braking system integration

Commit: Stage 5 (TourBrakes wired into production `TourUltra::Step`).

### What changed

- `UltraDrive.{h,cpp}`: `FVehicleState` now owns `TourBrakes::FBrakeSpec BrakeSpec` and `TourBrakes::FBrakeState BrakeState` (reset on spawn/ReturnToGrid); `UltraDrive::Step` calls `TourBrakes::Step` once per substep across all four wheels with pedal, speed, estimated wheel slip, tire longitudinal capacity and radius, then applies the returned friction torque to the existing calibrated force-request path (capped by tire ellipse capacity). Default spec is `FBrakeSpec::ProductionCompat()` (exact 4,500/2,500 Nm caps, linear pedal, no ABS/fade/lag) so the calibrated envelope is exact; `FVehicleState.bBrakeV2=true` with `FBrakeSpec()` enables the full v2 stack (pad bite, pressure lag, bias, thermal disc fade/recovery, ABS feed-forward/feedback, handbrake/ESC hooks and regen blending).
- `FOutput`/`FWheel` brake telemetry: `DiscTempC`, `BrakeFade`, `AbsScale`, `bAbsActive`, `HandbrakeNm`, pressures and regen energy; appended per-wheel `brake_disc_C,brake_fade,abs_active` columns to `power.csv` and `telemetry.csv` (166 columns × aligned rows at 120 Hz).
- Tests: new `UnrealTour.Drive.BrakeIntegration` covering persistent compatibility stop, v2 ABS/thermal stop, 10 repeated stops with fade then 180 s cooldown recovery, and stateless brake telemetry/force identity. Existing `UnrealTour.Drive.Braking`, `TireBrakeSim`, `TireBrakeBench` module tests remain canonical.

### Acceptance evidence

- `BRAKEINT`: compatibility stateless 100–0 32.1469 m = stateful 32.1469 m (exact old stop; max disc 143.89 °C, fade 1.0); v2 100–0 32.1469 m with ABS active 1016 wheel-steps, max disc 120.86 °C, tire 85.03 °C; 10 repeated v2 100–0 stops lengthen 32.147 → 41.210 m (+28.2 %), peak disc 612.56 °C, minimum fade 0.450; 180 s cooldown at 35 m/s recovers disc to 137.06 °C and fade to 1.000.
- All `UnrealTour.Drive.*` tests pass (exit 0); 120 Hz straight capture `TOUR STRAIGHT PASS peakKph=361.773`, `PhysicsBench.py` PASS with identical envelope and aligned 166-column telemetry.
- Known limits: production default intentionally keeps ProductionCompat braking to preserve the exact stop envelope and rate sensitivity; v2 ABS uses a simplified slip estimate in the force-request path (full wheel-dynamics ABS is validated in `TireBrakeSim`/`TireBrakeBench`); handbrake and ESC per-wheel delta hooks are exposed in `TourBrakes`/`BrakeInput` but not yet bound to a new default control or Stage 7 ESC output.

## Canonical drivetrain/aero reconciliation (parallel track C) and Stage 6 — Aerodynamics

Decision: adopted track C's modules from helper worktree `orca/physics-drivetrain-aero` (commits `c49e96a`/`66022c5`) as canonical for the single `TourDrivetrain` implementation and for `TourAero`: `TourDrivetrain.{h,cpp}` (PCHIP torque tables, calibrated Ultra motor wrapper, multi-speed gearbox with cut/engage/rev-match, open/LSD/locked/vectoring differentials with capacity clamping, battery/SOC/burst/thermal model, regen blending, reference TC and launch control, mode presets and assist handshake), `TourAero.{h,cpp}` (calibrated Production map plus GT road-car ground-effect/attitude/cooling/drafting map), `TourDrivetrainAeroRig.{h,cpp}`, their five automation tests (`Aero`, `Drivetrain`, `GearboxDifferential`, `TractionLaunch`, `DrivetrainStraightCalibration`), `Docs/DrivetrainAeroModel.md` and `Tools/DrivetrainAeroReport.py/.ps1`. The lead's earlier Stage 3 POD `TourDrivetrain` was removed in favour of the canonical richer module; production `TourUltra::Step` returns to the calibrated motor allocation and keeps the neutral drivetrain telemetry fields, while the canonical module + rig + tests own the generalized gearbox/differential/TC/launch/aero behaviour. `TourUltra::Drag`/`Downforce` now delegate to `TourAero::FAeroMap::Production()` through `TourAero::DragAtSpeed`/`DownforceAtSpeed`, numerically identical to the previous scalar formulas; production telemetry additionally logs `aero_drag_N,aero_front_N,aero_rear_N,aero_cop_m` from `TourAero::Evaluate` (170 power columns at 120 Hz, aligned). All Drive tests pass (exit 0), including the five helper C tests and the existing 13-path suite; 120 Hz straight capture is unchanged and `PhysicsBench.py` PASS.

### Stage 6 evidence (adopted + integrated)

- Canonical `TourAero` test (`UnrealTour.Drive.Aero`) passes: calibrated Production map reproduces drag/downforce curves and 40/60 split at the level reference; GT road-car map adds ground-effect/ride-height sensitivity with stall floor, pitch/roll/yaw balance, cooling drag, yaw drag and drafting with monotonic/lookup behaviour; `TourDrivetrainStraightCalibration` validates 0–400 m, top speed, braking and rates within the documented envelope (per `Docs/DrivetrainAeroModel.md`).
- Production integration: `Drag(300/3.6)=3062.5 N` and `Downforce` exact, top speed 361.773 km/h, 0–100 2.38834 s, 400 m 9.245328 s / 253.046 km/h, 100–0 32.1676 m, 200–0 125.0819 m at 120 Hz (identical to baseline deltas ≤ 1e-4); `PhysicsBench.py` PASS.
- Known limits: production uses the calibrated Production aero map (sensitivities off) to preserve the envelope; the richer GT road-car map, ride-height/pitch/roll coupling and drafting are implemented/tested in the module and rig, with activation requiring setup/owner tuning (and ride-height inputs from Stage 4). The generalized production drivetrain path uses the canonical module in tests/rig; production `TourUltra::Step` keeps the calibrated allocation, so gearbox/TC/launch selectors are not yet bound to a default input/HUD mode.

## Stage 7 — Stability/traction assists, torque vectoring and driver aids

Commit: Stage 7 (`TourAssists` module + `UnrealTour.Drive.Assists`).

### What changed

- New `TourAssists.{h,cpp}`: per-mode config table (`ForMode(Comfort/Sport/Race/Wet/Off)`) built on the canonical `TourDrivetrain::Preset` for TC level/target slip/vector/launch plus ESC level table with strict ordering Wet > Comfort > Sport > Race > Off; traction control with per-driven-wheel slip-target cuts, independent up/down slew limits, brake cutoff and low-speed gate; stability control with first-order yaw-rate filter, yaw-rate target from steering/speed/understeer gradient, yaw error + sideslip correction, bounded yaw moment, brake-based vectoring (positive moment brakes left wheels, negative brakes right; front/rear split) and oversteer drive trimming; armed launch control ramp with repeatability, abort timer/latch and end-speed completion; `FAssistHandshake` conversion for the canonical drivetrain (`DriveCut[4]`, `LaunchScale`, `YawMomentRequestNm`, `BrakeDeltaNm[4]`). `Off` mode returns exactly zero cuts, zero moment, zero brake deltas and launch scale 1.
- Assists are torque/yaw/brake interventions only (no hidden grip multiplier), deterministic POD state.

### Acceptance evidence

- `UnrealTour.Drive.Assists` passes (exit 0). Measured (`TOUR ASSISTS` rows): mode ordering TC Wet .90 > Comfort .75 > Sport .45 > Race .20 > Off 0; ESC .95/.80/.45/.20/0; vector .60/.50/.40/.30/0; TC cut 0.427 with max per-step change 0.1333 (= 16/s × 1/120 s), non-driven wheels uncut, recovery/brake/low-speed gates verified; understeer yaw moment +275 Nm with brake deltas FL 34.0 / RL 22.6 Nm and zero right-wheel deltas; sideslip-only event requests negative corrective moment and trims drive torque; deadband idle; launch ramp scale 0.875, deterministic repeat difference 0.00000, unarmed/Off neutral, overslip abort latches and end-speed completion verified.
- Known limits: `TourAssists` is validated as a standalone pure module and converts directly to `TourDrivetrain::FAssistHandshake`; production `TourUltra::Step` still runs the calibrated unassisted allocation by default (assists are opt-in through `Drivetrain`/mode presets), and ESC brake deltas are not yet routed into the production `TourBrakes` input by default.

## Stage 8 — Steering, input and driver-interface physics

Commit: Stage 8 (`TourSteering` module + `UnrealTour.Drive.SteeringPhysics`).

### What changed

- New `TourSteering.{h,cpp}`: `FSteerGeometry` + `Ackermann(CenterAngle)` closed-form turn-centre geometry with configurable Ackermann factor (0 = parallel, 1 = full Ackermann), steering-wheel-to-centre-angle mapping with lock clamp and steering ratio, `FeedbackFromTire` self-aligning/kingpin/steering-wheel torque and bounded [-1,1] FFB normalization with servo torque clamp, progressive input/pedal curves (deadzone remap, exponent, linear scale), `StepSteer` filter with digital tap/return/reverse rates and analog wheel rate (consistent across substeps), and bounded motion-feel hooks (`FovOffsetDeg`, `HorizonRollDeg`, `BoomPitchDeg`, `HeaveOffsetM`, `ShakeAmplitude` from roll/pitch/heave/G/kerb).
- Production `ManualSteer` and input mapping are intentionally left unchanged to preserve scripted manual/AutoDrive gates; `TourSteering` is available as the canonical basis for FFB/HUD/camera/owner tuning and Stage 10 motion hooks.

### Acceptance evidence

- `UnrealTour.Drive.SteeringPhysics` passes (exit 0). Measured (`TOUR STEER` rows): Ackermann 20° gives inner 22.0883° / outer 18.2600° matching the closed-form reference to <1e-9; left/right mirror and zero-angle exact; parallel mode equal angles. Steering wheel ratio and lock clamp verified; FFB pos −1.0 / neg +1.0, wheel torque −14.296 Nm from −4000 N with monotonic magnitude to servo saturation ±35 Nm; steering tap 100 ms 0.4084 rad equal at 30/120 Hz, release 200 ms 0.0453 rad, 1 s hold 0.9948 rad, reversal crosses zero within 100 ms, analog filter consistent across 60/120 Hz substeps; motion feel FOV 2.25°, roll −0.525°, pitch −0.40°, heave 0.007 m, shake 0.275 bounded.
- Known limits: steering geometry/Ackermann/FFB basis and motion hooks are validated in the module but not yet wired into `ATourDriver` camera/FFB presentation or replacing `ManualSteer` by default (keeps existing manual behavior and selected feel tuning for owner acceptance).

## Stage 9 — Track/surface contact and environment physics

Commit: Stage 9 (`TourSurface` module + `UnrealTour.Drive.SurfaceContact`).

### What changed

- New `TourSurface.{h,cpp}`: surface material table (`FSurfaceMaterial`) for Asphalt/Kerb/Grass/Gravel/WetAsphalt/Painted/Wall with friction, rolling resistance, relaxation scale, kerb rumble amplitude/frequency, wet sensitivity, restitution and wall friction; `FEnvironment` with wetness, ambient/track temperature and rubbered-line effect; `Classify(paved, kerb, beyond, gravel)`; `EvaluateSlope` returning downhill/lateral acceleration, normal load and friction capacity on inclines/camber; `EvaluateKerb` rumble with speed-scaled frequency/amplitude, phase/time response and load-bounded vertical force; `EvaluateFloor` ride-height/pitch/roll floor contact with progressive spring, damping, floor clamp, friction drag and per-axle forces; `ReflectBarrier` restitution in [0,0.6] and Coulomb friction with energy loss and impulse telemetry.
- Production surface selection continues to use the canonical `TourTire` surface table (`DryAsphalt`/`Grass` + optional `SurfaceKind`/`Wetness` overrides) and calibrated scalar rolling resistance; `TourSurface` supplies the environment/kerb/floor/barrier layer for Stage 10 and owner tuning; physical track geometry and contact sampling are unchanged.

### Acceptance evidence

- `UnrealTour.Drive.SurfaceContact` passes (exit 0). Measured (`TOUR SURFACE` rows): dry 1.220, kerb 1.080, wet 0.920, gravel 0.600, grass 0.500, wall 0.800; rolling resistance ordering verified; wetness monotonically reduces asphalt μ; rubbered line μ 1.2932, hot track μ 1.2505; slope 10° downhill accel 1.7035 m/s² (= g sin 10°), normal load 19,321.9 N, friction 21,254.1 N; kerb 30 m/s 18 Hz / 0.022 m amplitude / 400 N bounded force, 90 m/s 54 Hz / 0.0348 m, standstill zero; floor nominal no contact, 0.015 m ride gives 3,600 N, deeper contact increases force, 2° dive lowers front ride to 0.000 m with 4,500 N and 2,475 N drag; barrier (10, −5, 0) m/s at restitution 0.4/friction 0.3 exits (7.900, 2.000, 0) m/s with 10,500 N·s normal impulse, 3,150 N·s tangential impulse and 43,942.5 J energy loss; zero restitution stops normal motion, restitution clamps at 0.6, separating bodies unchanged.
- Known limits: `TourSurface` kerb/floor/barrier/slope responses are validated as a module and are not yet force-coupled into the default `TourContact::Solve` path (avoiding track/C4/AutoDrive regressions); kerb grip/rumble integration with the existing mesh sampling and C4 replay remains a Stage 10/owner tuning task; wet hydroplaning is represented only as a bounded friction reduction, not a standing-water film.

## Stage 10 — Validation, calibration and performance

Commit: Stage 10 (`TourValidation` module + `UnrealTour.Drive.Validation`).

### What changed

- New `TourValidation.{h,cpp}`: `DefaultBands` (14 scenario/calibration gates), `RunSuite(Hz)` running the pure-physics straight/launch/brake200/brake100/corner/slalom/step-steer benchmarks plus aero drag at 300 km/h and dry grip at 6,000 N, `CheckCalibration` against the `Docs/PhysicsBaseline.json` baseline values with plan tolerances, `RunRateRobustness` across 30/120/240 Hz for launch/brake100/corner spreads, `MeasurePerformance` (tire stateful eval µs, brake step µs, production contact solve avg/p99 µs vs budgets 50/50/200/750 µs), deterministic digest and JSON report (`ToJson`).
- Test `UnrealTour.Drive.Validation`: asserts every scenario/calibration gate, rate spreads < 3 %, CPU budgets, report JSON structure, full-suite determinism.

### Acceptance evidence (`TOUR VALIDATION` rows)

- Scenarios at 120 Hz: 0–100 2.38585 s, 400 m 9.24426 s / 253.016 km/h, peak 361.780 km/h, 100–0 32.1469 m, 200–0 124.9977 m, 25 m/s / 3° corner 0.89298 g, slalom peak 0.51639 g, step steer 12.6619°/s with 1.57 % overshoot, max travel 0.03289 m, min brake load 3,399.2 N, aero drag at 300 km/h 3,062.500 N, dry grip at 6,000 N 7,320.000 N — all 14 gates pass.
- Calibration deltas vs baseline: 0–100 −0.00249 s (tol 0.02), 400 m −0.00107 s (tol 0.01), trap −0.030 km/h (tol 0.5), peak +0.0065 km/h (tol 0.5), 100–0 −0.0208 m (tol 0.15), 200–0 −0.0842 m (tol 0.5) — all pass.
- Rate robustness 30/120/240 Hz: launch spread 0.0047 %, brake100 spread 1.2702 %, corner spread 0.1793 % (< 3 % gates).
- Performance: tire stateful eval 0.1232 µs, brake step 0.1050 µs (four wheels), production contact solve avg 12.18 µs / p99 13.70 µs — well under 50/50/200/750 µs budgets; deterministic repeat digest equal.
- Known limits: pure-physics scenario suite validates the force/kinematic model; full-game AutoDrive/manual/lap/kerb evidence is recorded in the final validation section once the final all-stage build is run, and owner physical keyboard/gamepad feel acceptance remains required (protocol below).

## Final validation after all ten stages (branch tip e141324 + this docs commit)

- **Build / full editor suite**: `cmd /c Build.cmd` succeeded; `cmd /c "Check.cmd -ExistingBuild"` exit 0 with **33 editor automation tests all Result={Success} (0 fail)** covering all 13 original paths plus `Drive.PhysicsCore`, `Drive.TireModelV2`, `Drive.TireThermalState`, `Drive.Braking`, `Drive.TireBrakeSim`, `Drive.TireBrakeBench`, `Drive.TireProduction`, `Drive.Drivetrain`, `Drive.GearboxDifferential`, `Drive.TractionLaunch`, `Drive.DrivetrainStraightCalibration`, `Drive.Aero`, `Drive.SuspensionGeometry`, `Drive.BrakeIntegration`, `Drive.Assists`, `Drive.SteeringPhysics`, `Drive.SurfaceContact`, `Drive.Validation`; Smoke `TOUR SMOKE PASS contacts=4 speed=0.05`, Probe 60 Hz `TOUR PROBE PASS maxKph=157.149 brakeXM=75.013 contactLoss=0`, LapTest `TOUR LAP PASS time=261.263 s maxError=0.904 m contactLoss=0`, AutoDrive 2-lap `TOUR AI PASS laps=2` (145.166 s / 144.950 s, contactLoss=0). Logs: `Saved/PhysicsOverhaul/final/check.log`.
- **Straight captures 30/60/120/240 Hz** (`Saved/PhysicsOverhaul/final/straight*`): all `TOUR STRAIGHT PASS`; 120 Hz 0–100 2.38834 s, 0–200 5.838764 s, 400 m 9.245328 s / 253.046 km/h, peak 361.773 km/h, 100–0 32.1676 m, 200–0 125.0819 m (baseline deltas ≤ 1e-4); `Tools/PhysicsBench.py` PASS and `Tools/TestUltra.py` exit 0 across the four rates; max logged tire temp 85.021 °C, wear 0.0007 %.
- **Racing 60 Hz 2-lap with telemetry** (`Saved/PhysicsOverhaul/final/race60`): `Tools/TestRacingDriver.py` exit 0, lap 1 145.166 s / lap 2 144.950 s, min gap 0.700 m, no contact loss or invalidity; `telemetry.csv` 128 columns / 17,407 rows and `power.csv` 170 columns / 17,407 rows, all rows column-aligned.
- **Ground/kerb matrix** (`Saved/PhysicsOverhaul/final/ground-check.log`): `CheckGround.ps1` exit 0, `TOUR GROUND PASS frames=3876 errors=0`, 0 skipped kerb phases, 101,610 seam/crossing samples with 0 mismatches, contact cost p99 44.9 µs / worst 8 frames 395.8 µs.
- **Manual scripted regression**: `pwsh -File Tools\ManualTrials.ps1 -Batch 14` exit 0 and `Tools/TestManual.py 14` exit 0 (all 7 scenarios × 4 batches; e.g. late wall 1 event, wall 1 event, pulse/advice no walls). Logs: `Saved/PhysicsOverhaul/final/manual-trials.log`, `manual-validation.log`.
- **Totals vs plan commit `dc790a7`**: 60 files changed, **13,950 insertions / 698 deletions** across `Source`, `Tools`, `Docs`; 23 automation tests in `Vehicle/Physics` (18 new plus 5 existing) and 33 editor tests overall; new docs `PhysicsOverhaulPlan.md` (exactly ten stages, all checklist items complete), `PhysicsOverhaulResults.md`, `TireBrakingModel.md` (track B), `DrivetrainAeroModel.md` (track C), `PhysicsBaseline.json`; tools `PhysicsBench.py`, `TireBrakeBench.py`, `DrivetrainAeroReport.py/.ps1`.

### Completed commits on `orca/physics-overhaul` (local, not pushed)

`dc790a7` plan; `ce0af08` Stage 1; `239fd56` Stage 2; `830c187` Stage 3; `c1b41f7` Stage 1-3 docs; `2d0b33a` canonical TourTire/TourBrakes integration; `59ebce9` Stage 4; `1547cdf` Stage 5; `b77e8a4` Stage 6 (canonical drivetrain/aero reconciliation); `9e664aa` Stage 7; `1e699c2` Stage 8; `2b84405` Stage 9; `e141324` Stage 10; final docs commit closes out results/plan status.

### Consolidated known limits

- Production defaults preserve the calibrated envelope: `LateralPriority` combined slip, calibrated tire thermal profile (flat 75–110 °C window, no pressure-grip penalty), `ProductionCompat` braking, `Production()` aero map and single-speed calibrated EV allocation remain default; the richer modes (FrictionEllipse + longitudinal transient, `bBrakeV2` ABS/fade, GT road-car aero map, multi-speed gearbox/LSD/TC/launch, assists, steering geometry/FFB, surface/kerb/floor/barrier layer, suspension geometry/unsprung mass) are implemented, tested and exposed for opt-in/owner tuning rather than force-coupled into the default path.
- Owner physical keyboard/gamepad feel acceptance and final tuning of the opt-in modes remain open; use the owner protocol and continuation commands recorded earlier in this document and in `Docs/PhysicsOverhaulPlan.md`.
