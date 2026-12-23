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

Commit: see `git log` ("Stage 1 ...").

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

Commit: "Stage 2: stateful tire model v2 ..." (see `git log`).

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

Status: implemented and verified below.
