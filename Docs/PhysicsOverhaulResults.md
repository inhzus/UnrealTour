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

- New `TourAssists.{h,cpp}`: per-mode config table (`ForMode(Comfort/Sport/Race/Wet/Off)`) built on the canonical `TourDrivetrain::Preset` for TC level/target slip/vector/launch plus ESC level table with strict ordering Wet > Comfort > Sport > Race > Off; traction control with per-driven-wheel slip-target cuts, independent up/down slew limits, brake cutoff and low-speed gate; stability control with first-order yaw-rate filter, yaw-rate target from steering/speed/understeer gradient, yaw error + sideslip correction, bounded yaw moment, brake-based vectoring (positive moment brakes right wheels, negative brakes left; corrected during activation so braking right wheels produces a right-turn moment; front/rear split) and oversteer drive trimming; armed launch control ramp with repeatability, abort timer/latch and end-speed completion; `FAssistHandshake` conversion for the canonical drivetrain (`DriveCut[4]`, `LaunchScale`, `YawMomentRequestNm`, `BrakeDeltaNm[4]`). `Off` mode returns exactly zero cuts, zero moment, zero brake deltas and launch scale 1.
- Assists are torque/yaw/brake interventions only (no hidden grip multiplier), deterministic POD state.

### Acceptance evidence

- `UnrealTour.Drive.Assists` passes (exit 0). Measured (`TOUR ASSISTS` rows): mode ordering TC Wet .90 > Comfort .75 > Sport .45 > Race .20 > Off 0; ESC .95/.80/.45/.20/0; vector .60/.50/.40/.30/0; TC cut 0.427 with max per-step change 0.1333 (= 16/s × 1/120 s), non-driven wheels uncut, recovery/brake/low-speed gates verified; understeer yaw moment +275 Nm with brake deltas FR 34.0 / RR 22.6 Nm and zero left-wheel deltas; positive sideslip requests positive corrective moment +112.5 Nm (drive trimming on oversteer); deadband idle; launch ramp scale 0.875, deterministic repeat difference 0.00000, unarmed/Off neutral, overslip abort latches and end-speed completion verified.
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

### Consolidated known limits (before activation)

- The pre-activation branch preserved the calibrated envelope with `LateralPriority` combined slip, `ProductionCompat` braking, `Production()` aero and no assists; the richer modes were opt-in only. The activation pass below makes FrictionEllipse + longitudinal transient, BrakeV2, GT aero, TourAssists, TourSteering and TourSurface (classification/kerb/floor/barrier) the gameplay default while keeping `-TourPhysicsCompat`/`ResetCompat()` for rollback and existing tests.
- Owner physical keyboard/gamepad feel acceptance and final tuning remain open; use the owner protocol below.

## Activation + tuning pass — default gameplay (branch tip after c8cdfc9)

### Enabled defaults

- **Tires (`TourTire`/`TourUltra::Step`)**: `Combined=FrictionEllipse`, `bLongitudinalTransient=true`, `bTransient/bThermal=true`, production flat 75–110 °C thermal profile and wear 2e-5; production relaxation `RelaxLatM=.26 m`, `RelaxLongM=.03 m`, `LowSpeedFloorMps=3 m/s`. Active FrictionEllipse uses the helper ellipse slip-vector for lateral force while blending longitudinal force from the relaxed ellipse value (`TO.Fx`) to the calibrated request/ellipse allocation (`FxBase`) with `|Qy|` from `.02` to `.15`, so straight launch/braking keeps longitudinal relaxation and corner-exit traction preserves the calibrated pace; `CombinedLateralYield=.15` (lateral yields under drive/brake demand; 5°/full-throttle test shows 4,949.87 N coast → 4,887.47 N powered, −62.4 N) and `ActiveLateralGripScale=1.016` offsets tan-normalisation loss and keeps AutoDrive ~145 s (corner benchmark 0.8944 g vs compat 0.8930 g). Coast snaps `RelaxKappa` to the rolling-only target so the straight force/coast contract stays exact. `Out.DriveN` remains demand-based (zero under brake/lift for manual logs/cues); new `Out.AppliedDriveN` carries the transmitted force satisfying `AppliedDriveN − BrakeN − RollingN == ΣFx` in power.csv.
- **Brakes (`TourBrakes`/`Step` brake stack)**: `bBrakeV2=true`, full ABS/fade/bias/pedal-curve/release stack active; production-calibrated spec overrides `DiscHeatCapacityJPerK=15000`, `FadeStartC=680 °C`, `FadeEndC=1000 °C`, `MinFade=.5`, `PressureReleaseTau=.03 s`. This keeps a single 300→0 straight calibration stop fade-free (peak disc ≈546 °C on a clean AutoDrive lap, fade 1.0) and leaves repeated-stop/intense-stint fade active; canonical module defaults (`3600 J/K`, 360 °C fade start, …) remain untouched for `BrakeV2`/helper tests. Production ABS/routing feeds front/rear bias, estimated brake slip, tire longitudinal capacity, and ESC brake deltas.
- **Aero (`TourAero`)**: production active path evaluates `FAeroMap::GTRoadCar()` (static map; `CoolingDragCdA=0` because base CdA already includes nominal cooling; ride-height .90, pitch .55, pitch-total −.06, roll .28, roll-total loss .03, yaw drag .85, yaw downforce loss .18, side area 2.15, side-force coeff 1.60, CpBehindCg .25, drafting .36/.14/25) with ride height `0.10 − mean axle travel` (clamped .015–.45 m), body pitch/roll/yaw from quaternion and velocity, applied as per-wheel downforce at each contact arm plus body side force and yaw moment in `TourContact::Solve` and at each axle location in the straight path. Level straight drag/downforce equals the calibrated Production curves, so 400 m/top speed are preserved; GT ground-effect/pitch/roll/yaw/side-force/drafting are live (`UnrealTour.Drive.ActiveDefaults` verifies downforce increase at low ride height and nonzero side/yaw force).
- **Assists (`TourAssists`)**: `FConfig::ProductionGT()` (Sport label, subtle): TC level .25 with combined-slip effective target .11 and max cut .60 (straight peak slip .10 so launch envelope is untouched), ESC level .35 with yaw gain 900 Nm/(rad/s), sideslip gain 1,800 Nm/rad, max ±900 Nm, yaw deadband .02 rad/s, sideslip threshold .075 rad (~4.3°), min speed 8 m/s, brake share .55 with front share .55, oversteer drive trim max .35, vector level .30; launch level 1, initial scale 1.0, ramp .5 s, abort slip .45/.15 s, end 28 m/s (armed/telemetry active, neutral ramp to preserve 0–100/400 m). Assists are torque/yaw/brake interventions only; ESC brake deltas route into `TourBrakes::FBrakeInput::EscTorqueDeltaNm`; sign convention verified: positive right-turn yaw moment brakes right wheels (FR/RR) and ESC yaw-rate + sideslip terms are corrective.
- **Steering (`TourSteering`)**: `ManualSteer` now delegates to `TourSteering::StepSteer` with the historical digital/return/reverse/analog rates (5.25/11/13/11); `FManualInput::Demand` uses `TourSteering::ApplyCurve` with deadzone .11 and `QuadraticMix=.48` (bit-equivalent to the old `X*(.52+.48|X|)` law). Front wheel directions use `TourSteering::Ackermann` (wheelbase 3.0 m, track 1.70 m, Ackermann factor 1.0) in `SolveClassified` and the straight path. FFB basis `FeedbackFromTire` (front lateral force + align torque, peak 18 N·m, servo 30 N·m) is computed each tick and logged as `steer_ffb`/`steer_torque_Nm`; camera/motion hooks remain unmodified.
- **Surfaces (`TourSurface`/`TourTire`)**: `FTourTiles::Classify` and the straight path classify dry asphalt (0), kerb (2) and grass (3); non-dry `SurfaceKind` uses the `TourTire` surface load-sensitive friction and rolling table while dry asphalt keeps the averaged `MeanGripN`/`.013` path for straight parity. Kerb rumble applies `EvaluateKerb` vertical force at 30% gain at kerb contact arms; floor/bottoming uses `EvaluateFloor` with ground-relative `0.10 − mean travel` ride height, production `FFloorConfig{Clearance .025 m, Stiffness 60 kN/m, Damper 1.5 kNs/m, MaxForce 25 kN}`, applied as a CG vertical stop + floor friction drag (stable on drop/kerb landing and active only in extreme compression/dive); Armco barrier hits in `NotifyHit` apply `TourSurface::Lookup(Wall)` restitution/friction via `ReflectBarrier` when pre-impact normal speed < −0.5 m/s is recoverable from the reported impulse.
- **Retained**: single-speed SU7 Ultra EV allocation (front open diff pair, independent rear motors, DC budget shares, regen cap), calibrated thermal profile, battery/SOC and shaft-power contracts.
- **Rollback switch**: `-TourPhysicsCompat` command-line flag on `Play.cmd`/`DriveAI.cmd` (aliases: direct `UnrealEditor ... -game ... -TourPhysicsCompat`), parsed in `ATourDriver::BeginPlay`, applied in `ReturnToGrid`, and passed through `FVehicleState` to `Solve`; API equivalent `FVehicleState::ResetCompat()`. The 6-argument `Step` overload and `Solve(..., nullptr)` always use `ResetCompat()`, so existing stateless calibration/parity tests and benchmarks keep the old behavior. Geometry/unsprung camber/toe remains telemetry-only in `TourSuspensionGeometry`.

### Changed targets and justification

No calibrated envelope target was changed. Active production values stay inside the original baseline tolerances:

- **Pure-physics active persistent state (120 Hz, `UnrealTour.Drive.ActiveDefaults`)**: 0–100 2.39113 s (+0.00279 s vs 2.38834), 0–200 5.84218 s (+0.00342 s), 400 m 9.24873 s (+0.00340 s), trap 253.040 km/h (−0.006), peak 361.844 km/h (+0.071), 100–0 32.144 m (−0.024 m), 200–0 125.072 m (−0.010 m); launch 2.38639 s, corner 0.8944 g, combined-slip lateral yield verified, active BrakeV2 hot fade 0.656/8,437.5 N vs cool 1.0/10,540.8 N at load 9 kN. All assertions pass.
- **Gameplay straight captures** (`Saved/PhysicsOverhaul/active/straight30/60/120/240`, all `TOUR STRAIGHT PASS`): 120 Hz 0–100 2.390829 s (+0.00249), 0–200 5.839853 s (+0.00109), 400 m 9.247137 s (+0.00181 s, tol .01), trap 253.067 km/h (+0.021, tol .5), peak 361.837 km/h (+0.064, tol .5), 100–0 32.172 m (+0.0044, tol .15), 200–0 125.174 m (+0.092, tol .5); max tire temp 85.021 °C, wear 0.0007 %, force identity max 0.002 N; `PhysicsBench.py` PASS across all four rates (30/60/120/240 deltas all within tolerance) and `TestUltra.py` exit 0. **Compat rollback** capture (`straight120-compat`, `-TourPhysicsCompat`) reproduces baseline to ≤1.5e-4 (0–100 2.38834 s, 400 m 9.245328 s, 100–0 32.16763 m, peak 361.7730 km/h), `PhysicsBench.py` PASS, `TestUltra.py` exit 0.
- **AutoDrive active** (`-TourAI -TourAILaps=2 -FPS=60`): `TOUR AI PASS laps=2`, lap 1 145.460 s / lap 2 145.079 s (compat rollback 145.160/144.925 s; +0.30/+0.15 s, +0.2 %), maxKph 277.5, contactLoss 0, min gap 0.771/0.766 m, no collisions/recovery; `Tools/TestRacingDriver.py` exit 0; `telemetry.csv` 139 columns / 17,433 rows and `power.csv` 181 columns / 17,433 rows, all rows aligned (`physics_mode=1`). Brake disc peak on the clean lap ≈546 °C (<680 fade start), fade 1.0.
- **Editor tests**: 34/34 `Result={Success}` (0 fail): 33 previous tests plus `UnrealTour.Drive.ActiveDefaults` covering default mode flags, persistent active straight/launch/brake/corner envelope, combined-slip lateral yield, assist intervention, GT aero, BrakeV2 fade, surface kerb/grass override, applied-force identity, and `ResetCompat` rollback.
- **Check.cmd gameplay gates**: Smoke `TOUR SMOKE PASS`, Probe `TOUR PROBE PASS maxKph=157.182 yawDegS=7.274 offsetM=1.696 brakeXM=75.049 contactLoss=0` (compat baseline maxKph 157.149/brakeXM 75.013), LapTest `TOUR LAP PASS time=261.505 s maxError=0.950 m contactLoss=0` (compat 261.263 s/0.904 m; both within gates), AutoDrive pass above.
- **Ground/kerb/C4**: `Tools/Vehicle/CheckGround.ps1 -C4` exit 0 with `TOUR GROUND PASS frames=3876 errors=0`, `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`, seams/crossings 101,610 samples 0 mismatches, contact cost p99 51.7 µs (budget 750 µs); C4 replay of active 120 Hz runway `TOUR C4 replay PASS cases=3072 failures=0`; drop landing no launch/instability.
- **Manual scripted regression**: `Tools/ManualTrials.ps1 -Batch 14` + `Tools/TestManual.py 14` exit 0 (all 7 scenarios × 4 batches: keys/pad/recover/pulse/advice clean, late/wall single wall event; e.g. 60 Hz keys gap 4.47 m peak slip 6.58°, pad 5.15 m/2.60°, recover 4.42 m/3.18°, wall 1 event/0.09°, pulse 2.36 m/3.42°, advice 6.01 m/2.07°). `drive_n==0` under brake/lift preserved; no spin/wall-hit regressions.
- **Racing telemetry columns added** (both headers and rows updated identically): `assist_tc_cut, assist_drive_cut, assist_esc_yaw_Nm, assist_launch_scale, assist_esc_active, assist_tc_active, aero_side_N, aero_yaw_Nm, steer_ffb, steer_torque_Nm, physics_mode` → telemetry 128→139 columns, power 170→181 columns.

### Tuning knobs

| Area | Knob / location | Current active value & effect |
|---|---|---|
| Tire combined/relaxation | `FVehicleState::Reset` (`UltraDrive.h`): `Params.RelaxLatM/.RelaxLongM`, `CombinedLateralYield`, `ActiveLateralGripScale` | .26 m / .03 m (quicker turn-in, calibrated 0–100/400 m), .15 lateral yield under drive/brake, 1.016 lateral scale; raise/lower for more aggressive combined slip vs lap pace |
| Tire thermal/wear | `Params` in `FVehicleState::Reset` | flat 75–110 °C window, `HeatFraction .05`, `TreadHeatCapacity 30000`, wear 2e-5; straight max 85.0 °C / 0.0007 % |
| Brakes | `FVehicleState::Reset` production `BrakeSpec` overrides; module defaults in `TourBrakes.cpp` | `DiscHeatCapacityJPerK 15000`, `FadeStartC 680`, `FadeEndC 1000`, `MinFade .5`, `PressureReleaseTau .03`; module default spec untouched for fade/ABS unit tests; lower `FadeStartC`/capacity for more fade |
| Aero | `GTMap` static in `UltraDrive.cpp` (clones `GTRoadCar()` with `CoolingDragCdA=0`); `FVehicleState.Aero*` inputs set in `TourContact.h` / `TourMode.cpp` | GT sensitivities listed above; lower ride/pitch/yaw sensitivities or side-force coeff for subtler aero, raise for stronger GT ground-effect |
| Assists | `TourAssists::FConfig::ProductionGT()` (`TourAssists.cpp`) | TC .25/target .11, ESC .35/900/1800/max 900, vector .30, launch ramp neutral 1.0; edit TC target/ESC thresholds for grip level, launch initial/ramp for launch feel |
| Steering/FFB | `TourSteering::FSteerGeometry` (Contact/straight Ackermann factor 1.0), `TourMode.cpp` FFB call (`18 N·m` peak, `30 N·m` servo), `TourManual.h` filters/rates | Ackermann factor 0..1, FFB peak; manual rates 5.25/11/13/11; gamepad `.11` deadzone + `.48` quadratic mix |
| Surfaces | `TourContactSim.cpp` `FTourTiles::Classify`; `TourContact.h` kerb gain `.30`, `FloorCfg`; `TourRecording.cpp` wall material in `NotifyHit` | dry/kerb/grass classification; kerb rumble strength; floor clearance/stiffness/drag; wall restitution/friction from `TourSurface::Lookup(Wall)` |
| Rollback | `-TourPhysicsCompat` / `FVehicleState::ResetCompat()` | restores `LateralPriority`, no longitudinal transient, `ProductionCompat` brakes, `Production()` aero, no assists/surfaces/steering geometry; stateless overloads always compat |

### Owner test protocol

1. `Play.cmd` (normal active defaults) — keyboard and gamepad: launch/top-speed straight, trail-brake + throttle through Becketts/Maggotts and Luffield, kerb/off-track stability, repeated hard stops (ABS + fade after sustained abuse), barrier contact, and confirm no unexpected spin or wall hit; compare A/B with `Play.cmd -TourPhysicsCompat`.
2. `DriveAI.cmd` (or `-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -TourOutput=<dir> -TourPowerLog=<dir>\power.csv`) — expect clean 2-lap ~145 s, `physics_mode=1`, live `assist_*`, `aero_*`, `steer_ffb` telemetry; compare `DriveAI.cmd -TourPhysicsCompat`.
3. Automated acceptance: `Build.cmd`; `Check.cmd`; straight 30/60/120/240 captures + `Tools/PhysicsBench.py` + `Tools/TestUltra.py`; `Tools/TestRacingDriver.py <race-dir>`; `pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot <dir>`; `pwsh -File Tools\ManualTrials.ps1 -Batch 14` + `python Tools/TestManual.py 14` (UE bundled Python).
4. Acceptance gates: active straight within baseline tolerances; AutoDrive 2 laps clean and ~145 s; 16-lap scripted manual regression clean with single intentional wall events only; C4/kerb/ground PASS; 34 editor tests PASS; owner confirms GT-like progressive/catchable feel and no keyboard/gamepad stability regressions.

### Activation validation artifacts

`Saved/PhysicsOverhaul/active/`: `check-final2.log`, `straight{30,60,120,240}/`, `physicsbench.log`/`physicsbench.json`, `testultra.log`, `straight120-compat/`, `physicsbench-compat.log`, `testultra-compat.log`, `race60-final/` + `racing-validation.log`, `ground-check-final.log`, `ground-final/`, `c4-replay-final/`, `manual-trials-final.log`, `manual-validation-final.log`, `active.log`, `assists.log`.

### Remaining known limits after activation

- Suspension geometry (`TourSuspensionGeometry` camber/toe, roll-centre, unsprung mass) is still not force-coupled in production; camber/toe columns remain telemetry from `MakeSU7()`.
- `TourSurface` classifier distinguishes dry asphalt/kerb/grass only on Silverstone; wet asphalt/gravel/painted/wall-slope responses remain module-level/test-only, and drafting factor is held at 0 (no opponent wake coupling).
- Launch control is enabled/armed/telemetry-active but neutral (`LaunchInitialScale=1.0`) to preserve the calibrated 0–100/400 m envelope; raise/lower `LaunchInitialScale`/ramp for a more pronounced launch feel.
- Brake fade is calibrated so a clean lap and single 300→0 straight stop stay fade-free (production capacity 15 kJ/K, fade start 680 °C); sustained repeated stops/stints fade. Helper module default spec retains the stronger 10-stop fade evidence.
- AutoDrive active laps are +0.30/+0.15 s (0.2 %) vs compat (~145.46/145.08 s), still ~145 s and clean; owner can trade `ActiveLateralGripScale`/`RelaxLatM` if faster laps are preferred.

## Long-term physics program — Step 1: physics loop (research → design → implementation → evidence)

Decision record and full evidence: [Docs/PhysicsProgram/Step01-PhysicsLoop.md](PhysicsProgram/Step01-PhysicsLoop.md), with companion workstream reports [Step01-Research-CaseStudies.md](PhysicsProgram/Step01-Research-CaseStudies.md), [Step01-NumericsStudy.md](PhysicsProgram/Step01-NumericsStudy.md), [Step01-CodeAudit.md](PhysicsProgram/Step01-CodeAudit.md), [Step01-BenchmarkProtocol.md](PhysicsProgram/Step01-BenchmarkProtocol.md) and [after-Step-1 force-graph evidence](PhysicsProgram/evidence/Step01/after/README.md). Four specialist workers were dispatched in parallel (`loop-research`, `loop-numerics`, `loop-audit`, `loop-bench`); the lead synthesized the decision and integrated/validated the changes on this branch.

### What changed on `orca/physics-overhaul` (additive/loop-core focus)

- **Fixed-step policy and host facts**: verified from UE 5.9 source that project `Config/DefaultEngine.ini` Chaos substepping (`MaxSubstepDeltaTime=1/120 s`, `MaxSubsteps=24`) invokes the Tour callback once per 1/120 s engine substep with the same input packet. Fixed `PlanSubsteps` float-derived delta handling (previously 1/120 s planned 9 substeps and 1/240 s planned 5, so the active 60 Hz capture logged `solver_substeps=9` with inner h ≈0.926 ms); after the fix active 60 Hz logs `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, `loop_inner_ms=1.0417` (8×2=16 inner ticks at 1/960 s per frame, matching 30/60/120/240 → 32/16/8/4). Added `FSubstepPlan::RequestedSubsteps/bClamped`, `FSimClock` fixed-tick accumulator with `Alpha`, and per-frame clamp diagnostics.
- **Reference fixed-tick loop (`TourPhysicsCore`)**: `RunFixedTickReplay` + `FSimClock` advance body and stateful force model together at every inner tick; tick-indexed input schedule; `bSubstepIntegration` replay option. Pure benchmarks (`TourPhysicsBench`) now run inner-tick integration and tick-sampled controls. Replay digest becomes bit-identical across 30/60/120/240/960 Hz and an irregular 22-frame cadence (`digest=8777567193938657577`, force digest `2209294801033672011`), and pure rate spread drops from 1.2702% brake / 0.1793% corner to 0.0013% / 0.0000% (launch 0.0047%→0.0000%).
- **Force/torque ledger and telemetry (`TourContact`, `TourContactSim`, `TourPowerLog`/`TourRecording`)**: new `FForceLedger` sums tire Fx/Fy, normal, aero drag/downforce/side, kerb, floor, gravity (informational), per-bucket torques and drive/brake/rolling/regen/aligning-torque telemetry; Newton–Euler residual `1.066e-13 m/s²`, static vertical residual `0.0000 N`, single-substep ledger matches `FOutput`. Appended 22 `loop_*` columns to `power.csv` (203 columns) and `telemetry.csv` (161 columns): inner step, clamp, body-frame force/torque totals, tire/load/downforce/drag/kerb/floor/gravity sums, aligning torque, force lag (`1` scheduled/`0` straight), callback dt/count, substeps/frame, reset epoch. New `Tools/ForceGraphReport.py` + `Tools/PhysicsLoopBench.py`; after-change evidence passes `TOUR FORCE GRAPH PASS` (race60 p99 long 851.8 N, lateral 129.9 N, vertical 8.57 N, yaw 319.0 N·m; peak load +1.46% of weight from vertical acceleration) and `TOUR PHYSICS LOOP PASS`.
- **Audit P0 correctness fixes**: value-initialized `FPoint` and moved surface classification after support (was reading uninitialized/stale `Supported`); static corner load uses actual `-State.Gravity` (9.80 in production; static balance 0.0000 N); reset epoch discards stale callback futures after `ReturnToGrid` and resets spin; `Begin` guards null callback; hoisted Ackermann trig out of the inner substep loop; `TourUltra::Step` no longer constructs/resets `FVehicleState Local` when a persistent state is supplied (production path). Shared files touched are documented in the Step 1 decision record; no tire/brake/aero/assist/steering/surface calibration constants changed.
- **New test**: `UnrealTour.Drive.PhysicsLoop` covers policy/clamp/clock, force-ledger and Newton–Euler/vertical closure, cross-cadence bit-identical replay, integrator comparison, inner-rate sweep on the real force model and high-speed kerb stability; suite is now 35 editor automation tests (all pass).

### Step 1 measured results

- **Tests/gates**: `Build.cmd` succeeded; `Check.cmd -ExistingBuild` exit 0 with 35/35 editor tests Success; Smoke PASS; Probe PASS (`maxKph=157.182`, `brakeXM=75.048`, `contactLoss=0`); LapTest PASS (`261.505 s`, `maxError=0.950 m`); AutoDrive PASS (`145.462 s` / `145.081 s`, +0.002 s vs prior active); CheckGround `TOUR GROUND PASS frames=3876 errors=0`, C4 fixed mount 3,072 cases 0 misses/outside, seams 101,610 samples 0 mismatches, contact cost p99 45.6 µs / worst8 554 µs.
- **Calibration preserved**: straight captures 30/60/120/240 Hz all `TOUR STRAIGHT PASS`, `PhysicsBench.py` PASS (120 Hz: 0–100 2.390829 s, 0–200 5.839853 s, 400 m 9.247137 s / 253.067 km/h, peak 361.837 km/h, 100–0 32.1720 m, 200–0 125.1738 m — identical to the activation results); compat rollback 120 Hz 0–100 2.388340 s, 400 m 9.245328 s, 100–0 32.1676 m, peak 361.773 km/h (baseline delta ≤1.2e-4), `PhysicsBench.py` PASS; `TestUltra.py` exit 0.
- **Uncapped/variable frame-rate finding**: a true variable-frame straight capture (no fixed timestep, `t.MaxFPS 0`) completed with 151,191 rows, dt 0.5–71.6 ms (14–2000 fps), `TOUR STRAIGHT PASS` and `TestUltra.py` exit 0; `PhysicsBench.py` flags only `time400_s=9.255787` (+0.01046 s vs strict 0.01 s band) while all other metrics pass. The legacy straight game-tick path is not fixed-step; this is recorded as a Step 2 unification item, not a fixed-rate regression.
- **Performance**: `TourValidation` solver avg/p99 16.61/31.70 µs baseline → 13.36–13.85/16.90–18.30 µs after (`tire` 0.126→0.082–0.104 µs, `brake` 0.161→0.104–0.124 µs); `PhysicsLoopBench.py` estimates 0.0233 ms/frame physics at 120 Hz (0.28% of frame) / 0.0464 ms at 60 Hz, all budgets PASS; per-substep 1.67/2.11 µs; 960→1920 Hz doubles 100–0 benchmark CPU (15.8→31.4 ms).
- **Remaining limits (Step 1)**: Chaos body pose still integrates once per 120 Hz engine callback with averaged force (Step 2: async fixed-dt or pure fixed-step authoritative body); single-ray contact misses narrow kerbs at 300+ km/h (Step 2 footprint segment sweep; W2: 42.4% miss for 5 cm at 960 Hz); aligning torque is steering/FFB-only (`loop_align_torque_Nm`); gyroscopic/exponential rotation, slope normal, wheel-spin DOF and brake/regen/ABS ordering remain for later steps (brake/regen is the braking-overhaul worker's domain); host-jitter can trip worst-frame contact budget; cross-machine Chaos bit-identity not proven. Proposed Step 2 outline: [ProgramPlan.md](PhysicsProgram/ProgramPlan.md) §3 and [Step01-PhysicsLoop.md](PhysicsProgram/Step01-PhysicsLoop.md) §7.

## Main integration validation (merge commit `db1cb7e`)

`orca/physics-overhaul` (`3b23c2a`) was already based on `main` `5f11717` (merge-base == `main`), so the merge into `main` was clean with no conflicts; the branch diff only touches `Source/UnrealTour/Vehicle/Physics/*`, `TourMode.{h,cpp}`, `TourGroundCheck.{h,cpp}`, `TourPowerLog.cpp`, `TourRecording.cpp`, `Tools/*` bench scripts and `Docs/*`, leaving the merged sound, track, vehicle, visuals and AI changes from `5f11717` intact (`git diff 5f11717 db1cb7e -- Content` empty; no asset/material regeneration needed). Evidence is under `Saved/PhysicsIntegration/`.

- **Build / full editor suite**: `cmd /c Build.cmd` exit 0; `cmd /c Check.cmd` exit 0 with **34/34 editor automation tests Success (0 fail)** including `Audio.Bench`, `Audio.Drive`, every `Drive.*` physics module and `Drive.ActiveDefaults`; Smoke `TOUR SMOKE PASS contacts=4`; Probe `TOUR PROBE PASS maxKph=157.182 brakeXM=75.049 contactLoss=0`; LapTest `TOUR LAP PASS time=261.505 s maxError=0.950 m contactLoss=0`; AutoDrive 2-lap `TOUR AI PASS laps=2` with 145.460 s / 145.079 s and 0 contact loss (`Check.log`, `Saved/Logs/Automated.log`, `Smoke.log`, `Probe.log`, `LapTest.log`, `AutoDrive.log`).
- **Straight-line captures**: `Saved/PhysicsIntegration/straight{30,60,120,240}` all `TOUR STRAIGHT PASS`; `Tools/PhysicsBench.py` PASS (`physicsbench.json`) and `Tools/TestUltra.py` default and `--reference` exit 0. At 120 Hz: 0–100 2.390829 s, 400 m 9.247137 s / 253.067 km/h, peak 361.837 km/h, 100–0 32.171961 m, 200–0 125.173779 m. **Compat rollback** `straight120-compat` (`-TourPhysicsCompat`): 0–100 2.388340 s, 400 m 9.245328 s / 253.046 km/h, peak 361.773 km/h, 100–0 32.167634 m, 200–0 125.081860 m; baseline deltas ≤ 1.5e-4, `PhysicsBench.py` PASS (`physicsbench-compat.log`).
- **Racing**: active `race60` 2 laps 145.460 / 145.079 s (compat `race60-compat` 145.160 / 144.918 s), min gap 0.766 m (compat 0.707 m), 0 hits / contact loss / recoveries; `Tools/TestRacingDriver.py` exit 0 on both.
- **Manual batch 14**: `Tools/ManualTrials.ps1 -Batch 14` and `Tools/TestManual.py 14` exit 0 across all 7 scenarios × 4 batches (30/60/120 Hz and 75 % grip at 60 Hz); intentional `late`/`wall` single wall events only, keys/pad/recover/pulse/advice clean (`ManualTrials-14.log`, `TestManual-14.log`).
- **Ground / kerb / C4**: `Tools/Vehicle/CheckGround.ps1 -C4` exit 0, `TOUR GROUND PASS frames=969/1938/3876 errors=0` at 30/60/120 Hz; seams/crossings 101,610 samples 0 mismatches; fixed-mount C4 3072 cases 0 misses / 0 outside tolerance; C4 replay `TOUR C4 replay PASS cases=3072 failures=0` (`CheckGround-C4.log`, `Ground/`). `Tools/TestKerbSweep.py straight120 SyntheticQA --repeat 2` exit 0 with 0 missed/impulse/load/travel/velocity/numeric/budget failures, worst travel 2.345 mm, load 1.573 %, body Vz 0.00182 m/s (`TestKerbSweep.log`).
- **Measure.cmd 60/120/240 Hz**: exit 0; Probe 157.182 / 157.182 / 157.181 km/h, brakeX 75.047 / 75.049 / 75.139 m, contactLoss=0; LapTest 261.513 / 261.505 / 261.516 s, maxError 0.950 / 0.950 / 0.962 m, contactLoss=0 (`Measure.log`).
- **Audio unchanged**: `Audio.Bench` and `Audio.Drive` Success; `Tools/Audio/Measure-Audio.ps1` metrics (`Audio/metrics.md`) identical line-for-line to the prior `Saved/MergeFinal/Audio/metrics.md`; `Engine_FullThrottleSweep` −11.9 LUFS / −7.5 dBTP / RMS −14.885 dBFS, `Mix_GT_Demo` −11.5 LUFS / −7.1 dBTP; `Audio.Drive` peak 0.4265 and layered steady ratios match the original report.
- **Rendered smoke**: `TourPhoto` 1600×900 (`-TourPhoto -TourSilverstone -benchmark`) exit 0 with 5 shots `ScreenShot00061..00065`, props `tyre=1010 cone=12 extinguisher=6 hayRound=124 haySquare=254`, rendered frame inspected (`Render/TourPhoto.log`).
- **Launchers**: `Saved/PhysicsIntegration/launchers.log` — `Play.cmd -TourSequence` rendered active 29 sequence frames + screenshots clean exit; `Play.cmd -TourSmoke -TourPhysicsCompat` passes with `TOUR physics mode=compat`; `DriveAI.cmd -TourSmoke` active passes; `DriveAI.cmd` 1-lap active 145.460 s / compat 145.160 s, 0 contact loss, clean exits. Sketchfab `doctor` OK and `selftest.py` 7/7 (`Sketchfab-doctor.log`, `Sketchfab-selftest.log`).
- **Collision layers unchanged**: 6 wall layers (0, 1, 2, 13, 31, 34) = 290,112 verts / 161,686 tris; 6 ground layers (32, 44, 52, 55, 56, 59) = 131,364 verts / 138,013 tris; 57 layers, 3648 tree sites; identical counts to the prior `5f11717` capture (`TrackCollisionLayers.txt`).

## Main integration validation — Step 1 (merge commit `aaa696e`)

Merged `orca/physics-overhaul` through `e2bf8af` into `main` (`aaa696e`): the only conflict was `Docs/PhysicsOverhaulResults.md`, where both sides appended a section at EOF; resolved by preserving both the Step 1 section and the prior main integration validation record. All source merges were clean; the Step 1 branch changes are additive on shared physics/telemetry files and leave the sound/track/vehicle/visuals/AI changes untouched (`git diff 22209de HEAD -- Content` empty, no asset regeneration). Evidence under `Saved/PhysicsIntegration/step1/`.

- **Build / full editor suite**: `cmd /c Build.cmd` exit 0; `cmd /c Check.cmd` exit 0 with **35/35 editor automation tests Success (0 fail)**, including the new `UnrealTour.Drive.PhysicsLoop`; Smoke `TOUR SMOKE PASS contacts=4`; Probe `TOUR PROBE PASS maxKph=157.182 brakeXM=75.048 contactLoss=0`; LapTest `TOUR LAP PASS time=261.505 s maxError=0.950 m contactLoss=0`; AutoDrive 2-lap `TOUR AI PASS laps=2` 145.462 s / 145.081 s, 0 contact loss (`Build.log`, `Check.log`, `Automated.log`, `Smoke.log`, `Probe.log`, `LapTest.log`, `AutoDrive.log`).
- **Straight-line captures**: `straight{30,60,120,240}` all `TOUR STRAIGHT PASS`; `PhysicsBench.py` PASS (`physicsbench.json`); `TestUltra.py` default and `--reference` exit 0. At 120 Hz: 0–100 2.390829 s, 0–200 5.839853 s, 400 m 9.247137 s / 253.067 km/h, peak 361.837 km/h, 100–0 32.171961 m, 200–0 125.173779 m. **Compat rollback** `straight120-compat` (`-TourPhysicsCompat`): 0–100 2.388340 s, 400 m 9.245328 s, peak 361.773 km/h, 100–0 32.167634 m, 200–0 125.081860 m; baseline deltas ≤ 1.2e-4, `PhysicsBench.py` PASS and `TestUltra.py` exit 0.
- **Known limit — variable-frame straight capture**: a true uncapped capture (`straight-variable`, no `-benchmark`/`-UseFixedTimeStep`/`-FPS`, `-ExecCmds="t.MaxFPS 0"`) captured 155,203 rows with dt 0.5–77.2 ms (12.9–2000 fps), `TOUR STRAIGHT PASS`, and `TestUltra.py` exit 0; `PhysicsBench.py` flags only `time400_s=9.255737` (+0.01041 s vs the strict 0.01 s tolerance, 0.41 ms over) while every other metric is within band. This is the documented Step 1 legacy-straight-path rate sensitivity (the straight game-tick path is not fixed-step; see Step 1 §5.3 and ProgramPlan Step 2), not a fixed-rate regression; tests and tolerances were not weakened.
- **Racing**: active `race60` 2 laps 145.462 / 145.081 s, min gap 0.771/0.766 m, 0 contact loss; compat `race60-compat` 145.156 / 144.908 s, min gap 0.708/0.707 m, 0 contact loss; `TestRacingDriver.py` exit 0 on both.
- **Force graph / loop telemetry / replay determinism**: `Tools/ForceGraphReport.py --self-test` PASS; reports on new 203-column active captures print `TOUR FORCE GRAPH PASS` (`race60`: 17,433 rows, 0 misaligned, identity 0.002 N, long p99 851.8 N, lateral p99 129.9 N, vertical p99 8.57 N, yaw p99 319.0 N·m, peak load +1.46 % of weight; `straight120`: 9,448 rows, identity 0.002 N, static weight pass, long p99 37.9 N). `telemetry-check.log` verifies power.csv 203 columns / telemetry.csv 161 columns with aligned rows and 22 appended `loop_*` columns on both; race60 logs `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, `loop_inner_ms=1.0417`, `loop_force_lag_frames=1`, `loop_clamped=0`, `loop_reset_epoch=1` (row 1 is the pre-step reset row), straight120 logs `solver_substeps=1`, `loop_force_lag_frames=0`. `UnrealTour.Drive.PhysicsLoop` replay digest is bit-identical across 60/120/240/480/960/1920-frame and 22-frame irregular cadences: `digest=8777567193938657577`, `force_digest=2209294801033672011`, 1920 ticks; `Tools/PhysicsLoopBench.py --self-test` and run over `Automated.log` print `TOUR PHYSICS LOOP PASS` (`physics-loop.json`).
- **Manual batch 14**: `Tools/ManualTrials.ps1 -Batch 14` and `Tools/TestManual.py 14` exit 0 across all 7 scenarios × 4 batches (30/60/120 Hz and 75 % grip at 60 Hz); intentional `late`/`wall` single wall events only (`ManualTrials-14.log`, `TestManual-14.log`).
- **Ground / kerb / C4**: `Tools/Vehicle/CheckGround.ps1 -C4` exit 0; `TOUR GROUND PASS frames=969/1938/3876 errors=0` at 30/60/120 Hz; seams/crossings 101,610 samples 0 mismatches; fixed-mount C4 3,072 cases 0 misses / 0 outside tolerance; C4 replay `TOUR C4 replay PASS cases=3072 failures=0` (`CheckGround-C4.log`). `Tools/TestKerbSweep.py straight120 SyntheticQA --repeat 2` exit 0, 0 missed/impulse/load/travel/velocity/numeric/budget failures, worst travel 2.345 mm, load 1.573 %, body Vz 0.00182 m/s (`TestKerbSweep.log`).
- **Measure.cmd 60/120/240 Hz**: exit 0; Probe 157.182 / 157.182 / 157.182 km/h, brakeX 75.046 / 75.048 / 75.138 m, contactLoss=0; LapTest 261.513 / 261.505 / 261.516 s, maxError 0.950 / 0.950 / 0.963 m, contactLoss=0 (`Measure.log`).
- **Audio unchanged**: `Audio.Bench` and `Audio.Drive` Success; `Measure-Audio.ps1` `Audio/metrics.md` is identical line-for-line to `Saved/MergeFinal/Audio/metrics.md`; `Audio.Drive` peak 0.4265 and layered steady ratios unchanged.
- **Rendered smoke**: `TourPhoto` 1600×900 (`-TourPhoto -TourSilverstone -benchmark`) exit 0 with 5 shots `ScreenShot00066..00070`, props `tyre=1010 cone=12 extinguisher=6 hayRound=124 haySquare=254` (`Render/TourPhoto.log`).
- **Launchers**: `launchers.log` — `Play.cmd -TourSequence` rendered active 29 sequence frames + screenshots clean exit; `Play.cmd -TourSmoke -TourPhysicsCompat` passes (`physics mode=compat`); `DriveAI.cmd -TourSmoke` active passes; `DriveAI.cmd` 1-lap active 145.462 s / compat 145.156 s, 0 contact loss, clean exits.
- **Collision layers unchanged**: 6 wall layers (0, 1, 2, 13, 31, 34) = 290,112 verts / 161,686 tris; 6 ground layers (32, 44, 52, 55, 56, 59) = 131,364 verts / 138,013 tris; 57 layers, 3648 tree sites; identical to the prior capture (`TrackCollisionLayers.txt`).
