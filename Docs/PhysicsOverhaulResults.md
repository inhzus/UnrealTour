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
