# UnrealTour long-term physics improvement program

Status: active program on branch `orca/physics-overhaul` (worktree `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul`). Local-only commits; never push or modify `main`/other worktrees from this program. This document is the standing charter and step queue; each step has its own research/design/decision/evidence document under `Docs/PhysicsProgram/`.

## 1. Owner requirements and working rules

The owner wants a permanent, patient, high-rigour physics improvement program that adopts mature sim-racing practice, one well-researched step at a time, without rushing a whole rewrite. Every step must:

1. **Research** credible sources (official simulator developer notes/blogs/interviews, peer-reviewed or textbook vehicle dynamics, engine source/docs). Cite URLs and separate vendor statements from community estimates; never invent numbers.
2. **Design** the change in detail: interfaces, data structures, loop ordering, units/signs, rollback switches and invariants.
3. **Compare multiple different alternatives** with pros/cons and measured or cited numbers. Record why the alternatives lose.
4. **Choose the best design for UnrealTour** and document the decision, calibration impact and compatibility strategy.
5. **Implement and validate** with automated tests, benchmarks, captures, force-graph evidence and the existing regression gates.
6. **Record** decisions, measured evidence, risks/rollback, remaining limits and the proposed next step.
7. **Dispatch specialist agents in parallel** for each step's distinct workstreams (research, numerical study, code audit, benchmark/tooling, etc.), then synthesize the decision as the program lead.

Physics is expressed in SI units throughout (`Source/UnrealTour/Vehicle/Physics/`): every real force/torque (drive, brake, lateral/cornering, tire combined/normal, drag, downforce, rolling, gravity/slope, steering/aligning, aero/side/yaw) must be computed in real units, summed explicitly, and turned into motion by a Newton–Euler integrator; telemetry and force graphs must prove it. Keep sound/track/vehicle/AI integration, the 30/60/120/240 Hz determinism contract, the calibrated envelope (400 m ~9.245 s / ~253 km/h, peak ~361.8 km/h, 100–0 ~32.17 m, 200–0 ~125.08 m, AutoDrive ~145 s or better), the editor test suite and `-TourPhysicsCompat` rollback intact. Other workers run in parallel (main integration worker; braking-overhaul worker on `braking-overhaul` based on this branch): keep edits focused on the step's core, additive/conflict-minimal on shared files (`TourContact`, `TourMode`, `UltraDrive`, `TourPhysicsCore`), and document every shared-file edit.

## 2. Program baseline (after the ten-stage overhaul + activation)

- Branch base: `orca/physics-overhaul` @ `3b23c2a` (ten-stage overhaul activated; `-TourPhysicsCompat` rollback).
- Active production path: Chaos async pre-simulate callback (`TourContactSim.cpp`) runs the force model in inner fixed substeps (`TourPhysics::PlanSubsteps`, target `h <= 1/960 s`) on a semi-implicit predictor, commits averaged force/torque impulses to the Chaos rigid body; anchors are in `TourContact.h`, `UltraDrive.{h,cpp}`, `TourTire`, `TourBrakes`, `TourAero`, `TourAssists`, `TourSteering`, `TourSurface`, `TourSuspensionGeometry`, `TourDrivetrain`.
- Straight-line calibration captures (`-TourStraight`) use the legacy game-tick straight path (`FWheelStep::Integrate` + `TourUltra::Step` once per frame + `AddForceAtLocation`) and are validated by `Tools/PhysicsBench.py`/`Tools/TestUltra.py`.
- Pure-physics reference path (`TourContact::Solve`, `TourPhysicsBench`, `TourReplay`, `TourValidation`) is used by editor automation tests and validation bands.

## 3. Step queue

| Step | Focus | Status | Document |
|---:|---|---|---|
| 1 | **Physics loop**: fixed-step/substep policy, integrator, force summation/ledger, engine/host integration, determinism, input/render interpolation, force telemetry & graphs, performance | **Complete (this step)** | [Step01-PhysicsLoop.md](Step01-PhysicsLoop.md), [Step01-Research-CaseStudies.md](Step01-Research-CaseStudies.md), [Step01-NumericsStudy.md](Step01-NumericsStudy.md), [Step01-CodeAudit.md](Step01-CodeAudit.md), [Step01-BenchmarkProtocol.md](Step01-BenchmarkProtocol.md) |
| 2 | **Contact/kerb sampling & fixed-step unification**: footprint segment sweep / multi-probe contact, wheel travel sampling at 300+ km/h, route straight path through the fixed-tick loop (or retire it), deterministic body/async fixed-dt track, input timestamp/interpolation, reset/clamp host hardening | Proposed | planned `Step02-ContactAndLoopUnification.md` |
| 3 | **Steering/aligning torque & suspension geometry coupling**: steering DOF/kingpin compliance, apply self-aligning torque to the physical steering path, force-couple camber/toe/anti-dive/roll-centre and unsprung mass | Proposed | planned `Step03-SteeringAndGeometry.md` |
| 4 | **Wheel spin, brake/regen/ABS ordering & braking physics**: real wheel angular dynamics, ABS on measured slip, regen blend before brake torque, handbrake/ESC application, brake thermal coupling; coordinate with braking-overhaul worker | Proposed | planned `Step04-WheelBrakeRegen.md` |
| 5 | **Slope/ground-normal contact frame and surface environment**: road-plane normal/longitudinal/lateral decomposition, camber/bank, wet/gravel/painted surfaces, kerb/floor load redistribution | Proposed | planned `Step05-SlopeSurface.md` |
| 6 | **Tire transient/thermal/wear validation on the fixed loop**: relaxation/thermal substepping, pressure/temperature/grip coupling, endurance consistency | Proposed | planned `Step06-TireTransients.md` |
| 7 | **Drivetrain/differential/gearbox integration**: move generalized drivetrain/diff/TC/launch from module to production path without losing calibration | Proposed | planned `Step07-DrivetrainIntegration.md` |
| 8 | **Aero coupling & high-speed stability**: aero map ride-height/pitch/roll/yaw in the fixed loop, drag/side/downforce center-of-pressure validity, high-speed kerb/crest limits | Proposed | planned `Step08-AeroHighSpeed.md` |
| 9 | **Validation, determinism & performance hardening**: active callback captures across rates, replay digest scope, CPU budgets, host-jitter tolerance and soak tests | Proposed | planned `Step09-ValidationPerf.md` |
| 10 | **Owner feel & calibration acceptance**: structured human test protocol (keyboard/gamepad/wheel), telemetry overlays, tuning knobs and rollback | Proposed | planned `Step10-OwnerFeel.md` |

Steps are ordered by loop/stability leverage: contact sampling and fixed-step unification come before adding more DOFs; steering/geometry and wheel/brake dynamics come before tire-thermal tuning; every step preserves the prior step's evidence and rollback.

## 4. Step 1 outcome summary

- Research, numerics, audit and benchmark workstreams were dispatched to four specialist Orca workers (`loop-research`, `loop-numerics`, `loop-audit`, `loop-bench`); their reports are committed alongside the lead's synthesis.
- Implemented on `orca/physics-overhaul`: explicit force/torque ledger (`TourContact::FForceLedger`), fixed inner-tick reference loop (`FSimClock`, `RunFixedTickReplay`) and inner-tick benchmarks, float-derived callback dt policy fix (8/4 not 9/5 substeps), clamp diagnostics and loop telemetry (`loop_*` columns), reset epoch/lifecycle hardening, uninitialized `FPoint`/surface-classification fix, actual-gravity static load, hoisted Ackermann trig, and removal of the per-substep `FVehicleState` construction in production; new `UnrealTour.Drive.PhysicsLoop` test; all 35 editor tests and `Check.cmd` gates pass.
- Measured: rate spread on pure benchmarks drops from 1.27% brake / 0.18% corner to 0.0013% / 0.0000%; replay digests become bit-identical across 30/60/120/240 Hz, 960 Hz and jittered frame cadence with equal inner ticks; solver avg/p99 drop from 16.6/31.7 µs to ~13.4/16.9 µs; active callback logs 8 substeps/callback and 16 substeps/frame at 60 Hz with 1.0417 ms inner step; active race60 force graph passes with 203 aligned telemetry columns; AutoDrive lap times unchanged within 0.002 s.
- Remaining limits (documented in Step 1 and assigned to Step 2+): Chaos body still integrates at the engine outer step (120 Hz) with averaged force, legacy straight captures are game-tick rates, single-ray contact still misses narrow kerbs at 300+ km/h (numerics: 42% miss for 5 cm at 960 Hz), aligning torque is steering/FFB-only, gyroscopic/exponential rotation and slope normal are not yet in the loop, braking/regen ordering is left to the braking-overhaul worker.
