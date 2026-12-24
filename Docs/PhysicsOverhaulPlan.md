# UnrealTour vehicle physics overhaul plan

Status: active branch `orca/physics-overhaul` (worktree `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul`, based on `main` at `5f11717` containing physics commit `08bf963`). All ten stages are implemented, tested and committed locally on this branch (Stage 1 `ce0af08`, Stage 2 `239fd56`, canonical tire/brakes integration `2d0b33a`, Stage 4 `59ebce9`, Stage 5 `1547cdf`, Stage 6 `b77e8a4`, Stage 7 `9e664aa`, Stage 8 `1e699c2`, Stage 9 `2b84405`, Stage 10 commit in `git log`); see PhysicsOverhaulResults.md for evidence and limits. Evidence and before/after telemetry live in [PhysicsOverhaulResults.md](PhysicsOverhaulResults.md).
Scope: gameplay vehicle dynamics only — tire, suspension, drivetrain, braking, aero, assists, steering feel, contact and validation. Visual mesh, track geometry, audio, UI and camera presentation are out of scope except for read-only hooks.

This document is the design and acceptance contract for a GT-grade overhaul inspired by the public descriptions of iRacing's NTM, Assetto Corsa / Assetto Corsa Competizione, rFactor 2, Automobilista 2, Gran Turismo 7 and RaceRoom, plus open vehicle-dynamics literature. It contains **exactly ten stages**. Every stage states an objective, concrete checklist, files/modules, public interfaces/data structures, measurable acceptance tests, expected size, dependencies/order, risks/rollback and the driving-feel improvement over the current quasi-static model.

---

## 1. Where the current model stands

The production path (all SI inside physics) is:

| Layer | Current code | Behaviour today |
|---|---|---|
| Rigid body | Chaos single box (`ATourDriver::Chassis`), mass 2,435 kg, box inertia, angular damping 0.68 | 3D force/torque integration by Chaos; callback adds impulses per physics step |
| Contact solver | `Source/UnrealTour/Vehicle/Physics/TourContact.h` `TourContact::Solve`, 8 intervals per outer step | Samples one pose per substep, unilateral spring/damper/bump-stop per strut, anti-roll transfer, tire forces at contact patches, aero; predicts inside substep, re-seeds from Chaos after solve |
| Straight/legacy path | `Source/UnrealTour/Vehicle/TourSuspension.h` `FWheelStep::Integrate` + `TourUltra::Step` in `TourMode.cpp` | One force application per game tick, swept contact ray samples; straight-line calibration fixture uses this path |
| Tire + powertrain | `Source/UnrealTour/Vehicle/Physics/UltraDrive.{h,cpp}`, `TourVehicle.h` | Quasi-static combined slip with lateral priority: load-sensitive grip `Load*mu*clamp(1-0.08*(Load/6000-1),0.72,1.1)`, cubic rise to 7.16° peak (`SlipShape`), smooth post-peak falloff to 0.82, friction ellipse caps longitudinal force to `sqrt(1-S^2)`, ideal peak-slip ABS/TCS, open front differential, two independent rear motors, 3-motor DC allocation, regen limited to transmitted brake force, battery SOC + burst energy proxy |
| Suspension | `TourVehicle.h` | Shared corner load: 51 kN/m wheel rate (mass-scaled), digressive asymmetric dampers (4,400/5,600 Ns/m, knee 0.18 m/s, 0.75/0.50 high-speed), ARBs 14/11 kN/m, progressive bump stop from 8.5 cm, 12 cm travel limit |
| Input / steering | `TourManual.h/.cpp`, `TourMode.cpp` | Exponential keyboard/gamepad steering filter, speed-sensitive lock, brake cue; no rack geometry, Ackermann, self-aligning torque or FFB basis |
| Telemetry | `TourPowerLog.cpp` (`power.csv`), `TourRecording.cpp` (`telemetry.csv`), `TourManual.cpp` | Pose, inputs, powertrain, per-wheel load/slip/forces/grip, suspension, combined-slip utilization; no tire temperature/wear/relaxation, solver plan, diff/TC state or deterministic state digest |

### 1.1 Calibrated baseline to preserve or deliberately improve

All values below are the acceptance envelope/reference metrics currently documented in `Docs/PhysicsUpgrade.md` and `Docs/UltraCalibration.md` (Win64 Development Editor build, fixed timestep):

| Metric | Baseline | Tolerance for this overhaul |
|---|---:|---|
| 0–100 km/h | 2.388 s | ≤ 0.02 s change unless justified with telemetry |
| 0–200 km/h | 5.839 s | ≤ 0.03 s |
| 400 m time / trap speed | 9.245 s / 253.05 km/h | ±1 ms / ±0.5 km/h for pure regression stages |
| Peak / terminal speed | 361.77 km/h | ±0.5 km/h |
| 100–0 km/h braking | 32.17 m | ±0.15 m |
| 200–0 km/h braking | 125.08 m | ±0.5 m |
| AutoDrive (benchmark cap) at 60 Hz | ~144.8 s | must pass `TOUR AI PASS laps=2` |
| Racing driver 2 laps | 157.30 s standing / 155.57 s flying at 60 Hz | no validity/contact/max-error regressions; lap delta explained |
| Manual scripted 16-lap regression (`TestManual.py 14`) | 7 scenarios × 4 batches (keys/pad/recover/late/wall/pulse/advice at 30/60/120 Hz and 75 % grip) | all pass, no cleanliness gate weakened |
| Ground/kerb C4 | 3,072 fixed-mount cases, moving C4 replay, kerb sweep | zero misses, zero outside tolerance |
| Frame-rate stability | 30/60/120/240 Hz: brake distance spread 1.27 %, cornering spread 0.15 % | must not regress |
| Editor tests | 13 existing `UnrealTour.*` paths (incl. `Drive.TireDynamics`, `Drive.HandlingDynamics`, `Drive.SuspensionModel`, `Drive.FrameRateStability`, `Drive.ProductionUltra`) | all pass, never relaxed |

### 1.2 Known weaknesses this overhaul targets

1. Tires are quasi-static: no relaxation length / transient slip response, no independent wheel spin or lock state, no tire thermal/wear/graining state, single dry/grass friction switch, no wet/kerb/gravel friction table, no camber thrust or aligning torque.
2. Combined slip is "lateral priority": the lateral force never yields to longitudinal demand, which is stable but lacks the dynamic combined-grip character of modern GT sims.
3. Suspension is a ride-height spring model: no sprung/unsprung mass split, no wishbone kinematics (camber/toe/trail/roll-center/anti-dive/anti-squat), no unsprung wheel hop integration, no 3D inertia refinement or chassis flex.
4. Powertrain has only a single-speed EV path and an ideal force controller. There is no general torque-curve/gearbox/shift-cut/differential-locking/regen-blend/launch-control module and no torque vectoring.
5. Braking is a fixed torque cap with ideal ABS; no brake torque curve, thermal fade, release dynamics, independent handbrake or ABS/ESC interaction.
6. Aero is scalar drag/downforce at fixed 40 % front center of pressure, with no maps, ride-height/ground-effect pitch/roll sensitivity, cooling or drafting.
7. No ESC/TC assist layer expressed as physical interventions with per-mode tuning; no launch control; no torque vectoring.
8. Steering/input physics stops at an exponential filter: no rack/Ackermann, no self-aligning torque/FFB basis, no progressive pedal/steering curve framework, no motion-feel hooks beyond existing camera spring.
9. Contact/surface handling is binary asphalt/grass; no kerb rumble profile, camber/slope friction, surface rolling resistance, floor/contact limits or barrier response tuning.
10. Validation is a set of scripted measurements with no fixed-step policy, deterministic replay digest, scenario library or automated regression bands across 30–240 Hz.

---

## 2. Research references

Public simulator descriptions and vehicle-dynamics literature used to shape the stages:

- iRacing NTM V7 notes (slip/temperature history `G(T,t)`, tire feel over the limit): [Physics Modeling: NTM V7 Info](https://www.iracing.com/physics-modeling-ntm-v7-info-plus/)
- Assetto Corsa physics FAQ (temperature, camber, wear): [AC Physics](https://www.assettocorsa.net/forum/index.php?faq/physics.4/category)
- Assetto Corsa Competizione v1.8 dev blog (dynamic combined grip, surface influence, overheating): [ACC v1.8 dev blog](https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/)
- rFactor 2 tire model analysis (contact patch, indentation, thermal/mechanical behaviour, AVEHIL): [Optimisation of the tyre model in rFactor2 environment](https://www.politesi.polimi.it/bitstream/10589/153184/1/Optimisation%20of%20the%20tyre%20model%20in%20rFactor2%20environment%20for%20AVEHIL%20professional%20simulator.pdf)
- Automobilista 2 v1.6.9 / v1.7 physics update notes (tread friction, elasticity, hysteresis, thermodynamics, wear, aero center of pressure, pitch sensitivity, drafting): [AMS2 v1.6.9 notes](https://steamdb.info/patchnotes/21296703/), [AMS2 v1.7 notes](https://www.motorsport-total.com/games/news/automobilista-2-mclaren-f1-boliden-istanbul-park-und-verbesserungen-im-v17025-update-26121902)
- Gran Turismo 7 update 1.71 physics notes (slip behaviour, road-surface/rolling resistance, tire heating/wear, off-track grip): [GT7 Update Notice 1.71](https://www.gran-turismo.com/hk/gt7/news/00_3638095.html)
- RaceRoom / Sector3 physics and force-feedback direction (physics-based FFB, tyre models, Get Real mode): [RaceRoom ADAC GT Masters manual](http://www.raceroom.com/wp-content/uploads/2015/05/ADAC_GTM_Experience_2014_User_Manual_STEAM.pdf)
- Pacejka & Besselink, *Magic Formula tyre model with transient properties*, Vehicle System Dynamics 27(S1), 1997 (combined slip weighting, pneumatic trail, relaxation): [Taylor & Francis record](https://www.tandfonline.com/doi/abs/10.1080/00423119708969658)
- Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012; Milliken & Milliken, *Race Car Vehicle Dynamics*, SAE 1995; Dixon, *Tires, Suspension and Handling*; Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992.
- Double-wishbone kinematics / roll-centre / camber curves reference implementation patterns: [fsae-susp](https://github.com/adam-munch/fsae-susp)
- Adams Tire user guide on relaxation lengths and low-speed contact-patch treatment: [Adams 2021 Tire User Guide](https://help-be.hexagonmi.com/bundle/Adams_2021.0.2_Adams_Tire_User_Guide/raw/resource/enus/Adams_2021.0.2_Adams_Tire_User_Guide.pdf)

Design principles taken from these sources:

1. **Steady-state first, then transients**: keep a calibrated steady-state tire law and add relaxation/wheel-spin/thermal states that converge to it, rather than replacing the envelope with an unvalidated empirical map.
2. **Every new force must be measurable and reversible**: each stage adds telemetry and an on/off or parameter rollback so the calibrated baseline remains reproducible.
3. **Assists are physical interventions on torque/yaw**, not hidden grip multipliers; they have measurable intervention telemetry and an off mode equal to the baseline.
4. **Determinism is part of the physics contract**: fixed-step policy, no wall-clock randomness, state digests and replay equality tests.

---

## 3. Stage 1 — Measurement, telemetry and solver foundation

**Objective:** Make the physics path observable, reproducible and rate-robust before changing force laws: a fixed-step/substep policy shared by all integration paths, deterministic replay/digest tooling, reference scenario benchmarks and extended telemetry columns that do not break existing tools.

**Current gap:** `TourContact::Solve` and `FTourContactSim` hard-code 8 intervals per outer frame, so the inner step `h` varies from 1/240 s (30 Hz) to 1/1920 s (240 Hz). The straight path evaluates `TourUltra::Step` once per rendered frame. There is no state digest, deterministic replay harness, scenario library or automated before/after telemetry comparison; telemetry stops at suspension and combined-slip utilization.

**Work items:**
- [x] Add `TourPhysics::FStepPolicy`, `FSubstepPlan`, `PlanSubsteps(Dt, policy)` and a bounded accumulator/clock helper; policy targets a maximum inner step `h_max = 1/960 s` (8 substeps at 120 Hz) with min/max substep bounds and finite-dt guards.
- [x] Route `TourContact::Solve` and `FTourContactSim` through the policy (dynamic substep count up to `TourContact::MaxSubsteps = 32`), keep `Intervals = 8` as the legacy/compaction constant and pass the actual substep count to diagnostic consumers (`FTourGroundCheck`).
- [x] Add a state-digest utility (`TourPhysics::HashDoubles`, FNV-1a over quantized doubles) and a deterministic scenario replay struct (`FReplay` inputs/controls/rate) that runs a pure-physics scenario twice and asserts bit-identical digest and final state.
- [x] Add a pure-physics reference benchmark library (`TourPhysics::FScenario`, `FBenchmarkMetrics`, `RunScenario`) covering straight launch/coast/brake, 400 m trap, top speed, skidpad, step steer, slalom, kerb crossing and drop; print machine-readable `TOUR BENCH` rows.
- [x] Extend per-wheel telemetry in `TourPowerLog.cpp` / `TourRecording.cpp` with `slip_ratio_meas`, `slip_angle_deg`, `relax_kappa`, `relax_alpha_deg`, `tire_temp_C`, `tire_wear_pct`, `tire_grain`, `mu_scale`, `align_torque_Nm` (appended columns only; existing `TestUltra.py` field checks remain valid).
- [x] Add `Tools/PhysicsBench.py` to read captured `power.csv`/`telemetry.csv` runs, compute the same metrics as `TestUltra.py`, compare against a JSON reference and print a regression table.
- [x] Add `UnrealTour.Drive.PhysicsCore` automation test: substep policy table for 30/60/120/240 Hz, dt clamp/negative guards, deterministic replay equality, digest sensitivity, reference-scenario bands and convergence.
- [x] Record before/after telemetry into `Saved/PhysicsOverhaul/stage1/` and document the baseline JSON.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourPhysicsCore.h`, `TourPhysicsCore.cpp`, `TourPhysicsTests.cpp` (or extend `VehicleDynamicsTests.cpp`), `Tools/PhysicsBench.py`, `Docs/PhysicsOverhaulResults.md`
- Change: `TourContact.h`, `TourContactSim.cpp/.h`, `TourGroundCheck.h/.cpp`, `TourPowerLog.cpp`, `TourRecording.cpp`, `TourMode.h/.cpp`, `TourC4Replay.cpp` (if sample stride changes)

**Interfaces / data structures:**
```cpp
namespace TourPhysics
{
    struct FStepPolicy { double MaxSubstep = 1./960.; int32 MinSubsteps = 1, MaxSubsteps = 32; };
    struct FSubstepPlan { int32 Substeps; double OuterDt, SubstepDt; };
    FSubstepPlan PlanSubsteps(double Dt, const FStepPolicy& Policy = {});
    uint64 HashDoubles(const double* Values, int32 Count, uint64 Seed = 1469598103934665603ull);
    struct FReplayFrame { double Dt; TourContact::FControls Controls; };
    struct FReplayResult { double FinalTime; FVector Position, Velocity; uint64 Digest; };
    FReplayResult RunReplay(const TArray<FReplayFrame>& Frames, const FReplayOptions&);
    struct FBenchmarkMetrics { double To100, To200, Time400, TrapKph, PeakKph, Brake100, Brake200, CornerAyG, ...; };
    FBenchmarkMetrics RunScenario(EScenario, double Hz, const FStepPolicy& = {});
}
```

**Acceptance tests / metrics:**
- `PlanSubsteps` yields `h <= 1/960 s` at 30/60/120/240 Hz with substeps 32/16/8/4; clamps `Dt <= 0` and extreme `Dt` safely (no zero/negative substeps, max 32).
- Existing `FrameRateStability` and straight-line 30/60/120/240 Hz rates still pass; after routing through the policy the 30–240 Hz spread must not increase (target: brake spread < 1.3 %, cornering spread < 0.2 %).
- Two runs of the same replay produce identical digest; changing one control by 1e-6 changes the digest; all benchmark outputs finite.
- `TestUltra.py` and `Check.cmd` continue to pass unchanged; new telemetry columns are finite and non-empty in straight and racing captures.
- Reference benchmark bands: 0–100 km/h 2.1–2.8 s, 100–0 m 29–37 m, 200–0 m 115–140 m, steady 25 m/s cornering lateral g > 0.5 g, drop/kerb loads finite and travel ≤ 0.1201 m.

**Expected size:** ~700 lines (source 250, tests 250, tooling/docs 200).

**Dependencies/order:** none; first stage. All later stages depend on its policy, telemetry and benchmarks.

**Risks/rollback:** Dynamic substep count changes diagnostic sample layout (`FFeedback::Samples`); mitigate by sizing arrays with `MaxSubsteps`, passing `Substeps` explicitly and keeping `Intervals=8` for legacy taps. Rollback: policy can be set to `MinSubsteps=MaxSubsteps=8` to restore the old fixed-8 behaviour with one constant change.

**Driving-feel improvement:** Not directly felt, but it removes rate-dependent tire/suspension behaviour between 30 and 240 Hz and supplies the measurements needed to prove every later feel change.

---

## 4. Stage 2 — Tire model v2

**Objective:** Replace the ad-hoc quasi-static tire law with a stateful model that has explicit slip ratio κ and slip angle α, combined slip, load sensitivity, relaxation-length transients, peak/post-peak shape, surface friction and thermal/wear/graining/heat-cycle state, while preserving the calibrated compatibility profile by default.

**Current gap:** `UltraDrive::Step` maps slip angle through `SlipShape` and caps longitudinal force with `LongitudinalLimit`; slip ratio is only an output estimate; there is no relaxation, temperature, wear, surface enum or camber/aligning torque; non-asphalt is a single 0.50 μ switch.

**Work items:**
- [x] Add `TourTire` module with `FSurface` (DryAsphalt, WetAsphalt, Kerb, Grass, Gravel), `FParams` (peak slip ratio 0.10, peak angle 7.16°, slide grip 0.82, slide width 0.8, load sensitivity reference 6,000 N/slope 0.08/clamp 0.72–1.10, relaxation lengths, thermal window/heat capacity/cooling, wear/graining rates, camber stiffness) and `FTireState` (relaxed κ/α, tread/carcass temperatures, wear, grain, heat cycles).
- [x] Implement `GripAtLoad`, `SlipCurve`, `LongitudinalLimit`, `CombinedForces` (lateral-priority compatibility mode identical to the current law) and a true slip-vector `FrictionEllipse` combined mode using `ρ = hypot(κ/κ_peak, α/α_peak)`.
- [x] Implement `StepRelaxation` using exact exponential integration with time constant `σ / max(|v|, v_floor)` for lateral and longitudinal channels; first evaluation initializes to steady state so single-shot calibration tests stay exact.
- [x] Implement `StepThermal`: frictional heat from `|Fx·vκ| + |Fy·vα|` weighted by heat fraction, convective + speed-dependent cooling toward ambient, tread/carcass two-node exchange, grip multiplier with a flat window around the optimal temperature (1.0 inside the calibrated window, falloff cold/hot), wear accumulation with grip loss, cold-slip graining and recovery, heat-cycle counter.
- [x] Add `FWheelDynamics` (wheel angular speed, inertia, radius, drive/brake/regen torque, locked-wheel clamp, slip-ratio relaxation, thermal update) for Stage 3/5/7 use and tire tests.
- [x] Integrate into `TourUltra::Step` through a persistent `TourUltra::FVehicleState` (4× `FTireState` + mode/config): lateral relaxation and thermal/wear grip scaling active by default; longitudinal relaxation and friction-ellipse combined mode selectable while the default lateral-priority path keeps the straight-line force identity. Keep the 6-argument `Step` overload creating a fresh steady-initialized state so all existing tests remain exact.
- [x] Add camber thrust and pneumatic-trail aligning torque outputs (`AlignTorqueNm`) to `FWheel`/telemetry; map grass/kerb/wet/gravel surfaces from `FContact` while preserving dry 1.22 and grass 0.50.
- [x] Add `UnrealTour.Drive.TireModelV2` automation test: peak angle/force, post-peak falloff, load sensitivity curve and monotonicity, lateral-priority ellipse, friction-ellipse combined utilization ≤ 1 and lateral falloff under combined slip, relaxation time constant convergence and rate consistency, thermal window/heating/cooling, wear/graining/heat cycles, surface friction ordering, camber/aligning torque sign, wheel-spin lock/spin behaviour and longitudinal launch.
- [x] Extend telemetry and `Docs/PhysicsOverhaulResults.md` with before/after tire metrics and any envelope deltas with explanation.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourTire.h`, `TourTire.cpp`, `TourTireTests.cpp`
- Change: `UltraDrive.h/.cpp`, `TourContact.h`, `TourContactSim.cpp/.h`, `TourMode.h/.cpp`, `TourPowerLog.cpp`, `TourRecording.cpp`, `VehicleDynamicsTests.cpp`

**Interfaces / data structures:**
```cpp
namespace TourTire
{
    enum class ESurface : uint8 { DryAsphalt, WetAsphalt, Kerb, Grass, Gravel };
    enum class ECombinedMode : uint8 { LateralPriority, FrictionEllipse };
    struct FParams { double DryMu=1.22, LoadRefN=6000., LoadSlope=.08, LoadClampMin=.72, LoadClampMax=1.10;
        double PeakSlipRatio=.10, PeakSlipAngle=.125, SlideGrip=.82, SlideWidth=.8;
        double RelaxLongM=.08, RelaxLatM=.40, LowSpeedFloorMps=3.;
        double OptimalTempC=90., WindowLowC=75., WindowHighC=110., ColdTempC=20., HotTempC=150.;
        double ColdGrip=.85, HotGrip=.82, HeatCapacityJPerK=24000., CoolBaseWPerK=12., CoolSpeedWPerKPerMps=1.4;
        double HeatFraction=.06, WearRatePerMJ=2.e-5, GrainRate=...; double CamberStiffness=...; };
    struct FTireState { double RelaxKappa=0., RelaxAlpha=0., TreadC=85., CarcassC=85., Wear=0., Grain=0.; int32 HeatCycles=0; bool bInitialized=false; };
    struct FInputs { double LoadN=0., ForwardSpeed=0., LateralSpeed=0., SlipRatio=0., SlipAngle=0., CamberRad=0., Wetness=0.; ESurface Surface=ESurface::DryAsphalt; double GripScale=1.; };
    struct FOutputs { double Fx=0., Fy=0., AlignTorqueNm=0., GripN=0., Mu=0., Utilization=0., ThermalScale=1., WearScale=1., SlipRatioEff=0., SlipAngleEff=0.; };
    FOutputs Evaluate(const FInputs&, const FParams&, ECombinedMode = ECombinedMode::LateralPriority);
    void StepState(FTireState&, const FInputs&, const FOutputs&, const FParams&, double Dt);
    struct FWheelDynamicsState { double Omega=0.; FTireState Tire; bool bLocked=false; };
    FOutputs StepWheel(FWheelDynamicsState&, double InertiaKgM2, double RadiusM, const FInputs&, double DriveTorqueNm, double BrakeTorqueNm, const FParams&, ECombinedMode, double Dt);
}
```
`TourUltra::FContact` gains optional trailing fields `SurfaceKind=-1` and `Wetness=0`; `FWheel` gains `TempC`, `Wear`, `Grain`, `MuScale`, `RelaxAlphaRad`, `RelaxKappa`, `AlignTorqueNm`; `TourUltra::FVehicleState` holds `FTireState Tire[4]` and mode/config.

**Acceptance tests / metrics:**
- Compatibility profile reproduces current tire table exactly (peak at 7.16°, slide ratio 0.837 at 20°, load/grass table identical, lateral force under drive/brake within 1 N of coast, friction-limit utilization > 0.95 and ≤ 1.002).
- Friction-ellipse mode: combined utilization ≤ 1.002 for all load/κ/α grid points, lateral force decreases monotonically with longitudinal slip demand at fixed α > 0, forces vanish when load is 0 or inputs non-finite, left/right mirror symmetric.
- Relaxation: a step in slip demand reaches 63.2 % of the steady force change in `sigma / max(v, v_floor)` seconds within 5 %; steady state matches `Evaluate` to < 0.1 %; 30/60/120/240 Hz rate spread of the relaxation response < 2 %.
- Thermal: 20 s of high-slip running raises tread temperature; at 100 m/s cooling dominates and temperature converges to a bounded plateau; grip = 1.0 inside the warm window and falls cold/hot; wear monotonic and reduces grip; cold high-slip raises graining and recovery lowers it; heat cycles count once per cold→hot crossing.
- Surfaces: dry > kerb > wet > gravel/grass grip ordering; rolling resistance increases off dry; grass 0.50 and dry 1.22 preserved.
- Wheel dynamics: full drive torque produces wheelspin above the traction limit; full brake torque with no ABS locks the wheel and reduces lateral capacity in combined mode.
- Production envelope: 0–100 / 400 m / top speed / 100–0 / 200–0 stay within the documented tolerance; all existing `Drive.*` tests and `Check.cmd` pass.

**Expected size:** ~1,600 lines (source ~700, tests ~650, docs/tools ~250).

**Dependencies/order:** Stage 1 (state plumbing, telemetry, benchmark harness). Stage 3/5/7 consume `FWheelDynamics`/thermal state.

**Risks/rollback:** Thermal or relaxation integration could shift the calibrated straight-line numbers. Mitigate with a flat thermal window [75, 110] °C, exact-exponential relaxation, a compatibility combined mode, and telemetry/flag to disable transient (`-TourTireTransient=0`) or thermal (`-TourTireThermal=0`) if a regression appears. Rollback: `TourUltra::Step` can select the stateless compatibility profile and produce the previous forces.

**Driving-feel improvement:** The car gains realistic buildup and lag on turn-in and slides, load-dependent grip and balance, progressive combined-slip behaviour when enabled, surface-specific grip, and tire temperature/wear consequences instead of a fixed linear cornering response.

---

## 5. Stage 3 — Drivetrain, differential, gearbox/shift, regen and traction/launch logic

**Objective:** Generalize the SU7 Ultra's three-motor EV path into a reusable drivetrain layer with torque curves, drive/coast, differential locking, gearbox/shift-cut state machine, energy/battery power limits, blended regen and launch/traction logic, while keeping the production single-speed calibration exact.

**Current gap:** `UltraDrive::Step` directly partitions motor torque with an 18-step bisection, assumes an open front differential and independent rear motors, synthesizes D1–D7 only for display/audio, and uses an ideal force cap as traction control. No shift cuts, LSD ramps, torque vectoring, launch control or battery thermal/derate logic exist.

**Work items:**
- [x] Add `TourDrivetrain::FTorqueCurve` with multi-point interpolation, clamping and monotonic power tests; wrap the calibrated `FrontMotor`/`RearMotor` maps unchanged and verify bit-identical production torque at the calibration points.
- [x] Add `FGearbox`/`FShiftState`: configurable gear ratios, final drive, auto/manual shift requests, up/down shift decisions with hysteresis, shift-cut timer (torque interrupt) and rev-match blip; default Ultra uses 1 gear with no cuts.
- [x] Add `FDifferential`: open, clutch LSD (preload, power/coast ramps, locking torque cap), locked and torque-vectoring bias; split axle torque while preserving total torque on the supported wheels; verify unloaded-wheel and open-diff behaviour matches today's `Split` test.
- [x] Add `FEnergyBudget`: battery power/SOC/burst limits as today plus configurable charge/discharge derate, regen power cap, low-speed regen blend and explicit energy accounting; regen never exceeds transmitted brake force.
- [x] Add `FLaunchControl` and `FDriveModeState`: launch ramp with slip-ratio target, timed ramp and abort thresholds; traction-cut request expressed as torque reduction (not grip multiplier); per-mode presets (Comfort/Sport/Race/Wet).
- [x] Wire a `TourDrivetrain::Step` entry point that consumes wheel/contact state and produces per-wheel drive/brake/regen torque, motor rpm/torque, shift state and energy delta for the new wheel-dynamics path; production `TourUltra::Step` keeps its calibrated allocation for the single-speed EV and exposes gear/TC/diff state in telemetry.
- [x] Add `UnrealTour.Drive.Drivetrain` automation test: torque-curve continuity and power limits, gear interpolation/selection, shift cut timing, open vs LSD vs locked split, torque-vectoring yaw-moment sign, regen-blend and SOC energy balance, launch-control repeatability and abort, mode presets.
- [x] Extend telemetry (`gear`, `tc_cut`, `diff_lock_Nm`, `launch_state`, motor torque per axle) and document before/after.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourDrivetrain.h`, `TourDrivetrain.cpp`, `TourDrivetrainTests.cpp`
- Change: `UltraDrive.h/.cpp`, `TourPowerLog.cpp`, `TourRecording.cpp`, `TourMode.h/.cpp` (display gear/audio hook remains synthesized or uses state), `TourDisplay.cpp` read-only if gear state exposed

**Interfaces / data structures:**
```cpp
namespace TourDrivetrain
{
    struct FTorquePoint { double Rpm, TorqueNm; };
    struct FTorqueCurve { TArray<FTorquePoint> Points; double PeakW; double TorqueAt(double Rpm) const; };
    struct FShiftState { int32 Gear=0; double CutRemaining=0.; bool bShiftPending=false; };
    struct FShiftConfig { double UpRpm, DownRpm, CutSeconds; TArray<double> Ratios; double FinalDrive; };
    struct FDifferentialConfig { enum class EMode { Open, Lsd, Locked, Vectoring }; EMode Mode=EMode::Open;
        double PreloadNm=0., PowerLock=0., CoastLock=0., VectorBias=0.; };
    struct FEnergyState { double Soc=.96, BurstJ=..., RegenW=0., Derate=1.; };
    struct FLaunchState { bool bActive=false; double Timer=0.; int32 Stage=0; };
    struct FDrivetrainOutput { double TorqueNm[4]; double RegenN[4]; double ShiftCut=1.; double EnergyW; };
}
```

**Acceptance tests / metrics:**
- Production `ProductionUltra` test unchanged and passing; torque at 0 / base speed / redline equals current map to < 0.001 Nm; 400 m / top speed / 100–0 within tolerance.
- Gearbox: selected gear matches a reference auto-shift schedule; during shift cut torque is 0 for exactly the configured time; rev-match blip bounded; multi-gear 0–100 benchmark documented (new drivetrain path, not production default).
- Differential: open diff split on mixed loads preserves total axle torque; LSD reduces left/right speed difference under split-μ; locked diff enforces equal speeds; torque vectoring adds signed yaw moment.
- Energy/regen: SOC energy balance holds to 1e-6; regen ≤ 400 kW and ≤ transmitted brake force; low-speed regen blends to zero; launch control repeats 0–100 within ±0.02 s and aborts on low grip.
- Telemetry columns finite; existing telemetry tests pass.

**Expected size:** ~1,100 lines (source ~500, tests ~450, docs ~150).

**Dependencies/order:** Stage 2's `FWheelDynamics`, Stage 1's replay/benchmarks. Stage 7 (assists) uses this layer; Stage 5 (braking) uses brake/regen blending.

**Risks/rollback:** Generalizing the EV solver can introduce tiny FP differences in the calibrated path. Mitigate by keeping the production allocation branch intact and only routing new modes through `TourDrivetrain`; add a flag to select the generalized path. Rollback: revert to `UltraDrive::Step` allocation (production default).

**Driving-feel improvement:** Adds the mechanical texture players expect from GT sims: limited-slip locking under power/coast, shift cuts and rev matching (for future/multi-gear vehicles), consistent launch without bogging or endless wheelspin, and energy-aware regen that blends smoothly into braking.

---

## 6. Stage 4 — Suspension geometry and 3D rigid-body dynamics

**Objective:** Move from ride-height springs to a physically grounded suspension model with sprung/unsprung mass, double-wishbone (or equivalent) kinematics — camber, toe, caster trail, roll centre, anti-dive/anti-squat — plus refined 3D inertia and weight transfer, keeping current damper/ARB/bump-stop calibration as the tuning target.

**Current gap:** Spring/damper/ARB/bump-stop act on a single rigid box with box inertia; no unsprung mass or wheel-hop dynamics, no camber/toe/linkage geometry, roll centre is implied by the box, pitch from ARBs only, no anti-dive/anti-squat or chassis flex.

**Work items:**
- [x] Define `FWishboneHardpoints` (upper/lower control arm inner/outer pivots, upright, tie rod, wheel centre) and solve double-wishbone kinematics per corner: camber, toe, caster, scrub radius, trail, motion ratio, instant centre, roll-centre height, anti-dive/anti-squat percentage.
- [x] Add sprung/unsprung split: body mass 2,435 kg minus 4× unsprung corner mass (~45 kg each), unsprung vertical DOF per wheel integrated with wheel rate, damper, bump stop and tire vertical stiffness/damping; re-seed from flexible `FBody` state.
- [x] Feed kinematic camber/toe into the Stage 2 tire model (camber thrust, camber-related lateral grip loss, bump steer) and motion-ratio-corrected spring/wheel rates so static wheel rate matches the calibrated 51 kN/m.
- [x] Refine 3D inertia tensor from body dimensions/mass distribution with configurable `InertiaScale`; keep Chaos box inertia calibrated via `-TourLegacy` fallback.
- [x] Add optional chassis flex: torsional spring between front and rear axle sub-bodies with damping and torque telemetry; default low stiffness (near rigid) so existing tests stay inside tolerance.
- [x] Add roll-centre migration and jacking force telemetry; apply jacking moment in roll.
- [x] Add `UnrealTour.Drive.SuspensionGeometry` automation test: hardpoint solver symmetry, bump camber gain, bump steer/toe curve, roll-centre height/migration, anti-dive/squat signs, motion ratio, static equilibrium (sum corner loads = weight + downforce), inertia positive-definite, unsprung hop settles, drop/bump/kerb tests preserved.
- [x] Keep existing `CornerLoad`, `AntiRoll`, damper/bump-stop functions as compatibility helpers for `FWheelStep`/legacy and document equivalence.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourSuspensionGeometry.h`, `TourSuspensionGeometry.cpp`, `TourSuspensionTests.cpp`
- Change: `TourVehicle.h`, `TourContact.h`, `TourSuspension.h`, `TourContactSim.cpp`, `TourMode.cpp` (telemetry), `TourVehicle.cpp` hooks if needed

**Interfaces / data structures:**
```cpp
namespace TourSuspension
{
    struct FHardpoint { FVector InnerUpper, OuterUpper, InnerLower, OuterLower, TieRodInner, TieRodOuter, WheelCenter; };
    struct FKinematics { double CamberRad, ToeRad, CasterRad, ScrubRadius, Trail, MotionRatio, SpringLength, WheelRate, RollCenterHeight, AntiDivePct, AntiSquatPct; };
    struct FCornerGeometry { FHardpoint Hardpoints; FKinematics AtTravel(double TravelM) const; };
    struct FUnsprungState { double Z, Vz; };
    struct FAxleState { FUnsprungState Wheel[2]; FVector MountForce; };
    struct FChassisFlex { double TorsionNmPerRad, Damping; double TwistRad; };
    void StepUnsprung(FUnsprungState&, double TravelM, double WheelRateNPerM, double UnsprungKg, double TireRateNPerM, double Dt);
    FKinematics SolveWishbone(const FHardpoint&, double TravelM);
}
```

**Acceptance tests / metrics:**
- Symmetric hardpoints give zero bump camber/toe and mirrored left/right curves; camber gain is monotonic and bounded (e.g. −0.5° to −2.5° over 8 cm bump); bump steer < 0.7° over 8 cm bump (measured 0.54°); roll-centre height plausible (5–12 cm at static, measured 10.6 cm); anti-dive 20–60 % under braking (measured 45 %); anti-squat 10–80 %.
- Static equilibrium: sum of corner loads equals `m·g + downforce` within 0.1 %; static ride height equals current 0.50 m.
- Unsprung hop: step bump converges without sustained oscillation (damping ratio > 0.15), no negative load.
- Existing `HandlingDynamics`, `SuspensionModel`, `FrameRateStability` bands pass; drop peak travel ≤ 0.1201 m; 30–240 Hz brake/cornering spread ≤ current limits.
- Camera/body lean hooks still fed valid heave/roll/pitch.

**Expected size:** ~1,500 lines (source ~750, tests ~550, docs ~200).

**Dependencies/order:** Stage 2 (tire camber/load), Stage 1 (harness). Feeds Stage 5 (anti-dive braking) and Stage 6 (ride-height aero).

**Risks/rollback:** Unsprung mass and extra DOFs can destabilize explicit stepping at 30 Hz. Mitigate with semi-implicit unsprung integration substep-limited to the policy, and a `bUnsprungEnabled` default-on flag with compatibility fallback to single-mass corners. Rollback: disable unsprung/geometric terms; `CornerLoad` remains the calibration reference.

**Driving-feel improvement:** The car visibly and physically gains camber in roll, squats under power and dives under brakes through geometry rather than only from tire forces, settles after kerbs with unsprung wheel motion, and feels less like a flat box sliding on springs.

---

## 7. Stage 5 — Braking system

**Objective:** Build a proper braking stack: torque curve, brake bias/balance, ABS/ESC interaction, thermal fade, release dynamics and handbrake, calibrated to keep 100–0 and 200–0 stopping distances.

**Current gap:** Fixed friction torque caps (4,500/2,500 Nm per wheel), ideal ABS through tire capacity, regen blend limited to transmitted force, no thermal fade, no pedal release dynamics, no handbrake and no ESC brake interaction.

**Work items:**
- [x] Model hydraulic brake torque vs pedal with front/rear bias, max line pressure, disc torque curve (friction coefficient vs temperature), pad bite and release lag (first-order pressure lag).
- [x] Model brake thermal state per corner: heat from brake power, cooling with speed, fade when disc/pad temperature exceeds threshold and recovery; telemetry disc temperature/fade factor.
- [x] Add ABS per wheel: slip-ratio target window (using Stage 2 wheel dynamics), pressure modulation, cycle rate and low-speed release; ABS off mode allows lock and combined-slip loss.
- [x] Add handbrake input and rear-only lock/brake torque with drift behaviour; map to gamepad/keyboard binding without changing current controls by default.
- [x] Add ESC brake interaction request interface (individual-wheel brake torque delta) consumed by Stage 7.
- [x] Integrate regen blend from Stage 3: friction fills only the shortfall of regen under power/SOC/thermal limits and combined-slip capacity.
- [x] Add `UnrealTour.Drive.Braking` test: 100–0/200–0 distances within tolerance, front share ~0.508 at 100 km/h, brake torque curve monotonic, fade after repeated stops measurable and recoverable, release lag, ABS modulation window, handbrake locks rear, ESC brake deltas bounded, energy consistency (regen ≤ brake force).
- [x] Add brake telemetry columns (`brake_disc_C`, `brake_fade`, `abs_active`, `handbrake`) and document baseline deltas.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourBrakes.h`, `TourBrakes.cpp`, `TourBrakeTests.cpp`
- Change: `UltraDrive.cpp` (brake blending/telemetry), `TourContact.h` (controls handbrake), `TourMode.cpp` (input), `TourPowerLog.cpp`, `TourRecording.cpp`

**Interfaces / data structures:**
```cpp
namespace TourBrakes
{
    struct FBrakeSpec { double MaxTorqueFrontNm=4500., MaxTorqueRearNm=2500., Bias=.62, ReleaseTau=.08, FadeStartC=450., FadeEndC=750., MinFade=.55, CoolWPerK=...; };
    struct FBrakeState { double PressureFront=0., PressureRear=0., DiscTempC[4]={}, Fade[4]={1,1,1,1}, AbsSlip=0.; bool bAbsActive[4]={}; };
    struct FBrakeOutput { double TorqueNm[4], HandbrakeNm[2], AbsScale[4]; };
    void Step(FBrakeState&, const FBrakeSpec&, double Pedal, double Handbrake, double SpeedMps, const double WheelSlip[4], double Dt);
}
```

**Acceptance tests / metrics:**
- 100–0 = 32.17 m ± 0.15 m and 200–0 = 125.08 m ± 0.5 m in production default; front share ≥ 0.50 during hard stop; pitch within current band.
- 10 consecutive 100–0 stops raise disc temperature and fade increases stopping distance by ≥ 5 % by the last stop; cooldown recovers ≥ 90 % after a long coast.
- ABS keeps slip ratio in the target window and wheel speed nonzero on dry asphalt; ABS off locks.
- Regen + friction sum does not exceed grip; SOC energy balance holds; 30/60/120/240 Hz brake spread ≤ 1.3 %.

**Expected size:** ~800 lines (source ~380, tests ~320, docs ~100).

**Dependencies/order:** Stage 2 wheel/tire state, Stage 3 regen/energy. Stage 7 ESC consumes the brake interface.

**Risks/rollback:** Fade or ABS modulation can lengthen the calibrated stop. Default fade thresholds above normal single-stop temperatures (single 100–0 stop stays fade-free), ABS slip window matches the current ideal limit, and a `-TourBrakeCompat=1` flag restores the old torque caps. Rollback: disable fade/thermal via spec constants.

**Driving-feel improvement:** Trail-braking becomes controllable through ABS modulation and pressure release, brakes feel alive under repeated stops, and the handbrake/regen blend gives proper rotation and energy management cues.

---

## 8. Stage 6 — Aerodynamics and high-speed behaviour

**Objective:** Replace scalar drag/downforce with a data-driven aero map that keeps straight-line calibration (drag 3,062.5 N at 300 km/h, top speed 361.77 km/h) while adding ground-effect/ride-height sensitivity, pitch/roll aero balance and optional cooling/drafting.

**Current gap:** `Drag(v)` and `Downforce(v)` are fixed quadratic curves applied at a fixed 40 % front center of pressure; no ride-height, pitch, roll, yaw, cooling or drafting effects.

**Work items:**
- [x] Define `FAeroMap` with base CdA, frontal/downforce areas, front aero balance, ride-height sensitivity coefficients, pitch/roll/yaw sensitivities, ground-effect ride-height map and stall/clipping limits.
- [x] Evaluate aero forces at the four corners/axles with center of pressure shifted by ride height, pitch, roll and yaw; keep level-running 40 % front downforce and exact drag curve as the reference point.
- [x] Add cooling drag as a speed/temperature-dependent term (configurable, default zero at calibration conditions) and drafting wake scaling for multi-car use.
- [x] Add pitch/roll aero damping and ride-height coupling to Stage 4 suspension travel.
- [x] Provide `-TourAeroCompat=1` fallback to scalar drag/downforce for pure regression runs.
- [x] Add `UnrealTour.Drive.Aero` test: drag at 300 km/h, downforce 40 % front at level, top speed and 0–300/350 preserved, ground-effect increases downforce at lower ride height, pitch/roll balance shifts signed and bounded, cooling/drafting monotonic, yaw drag non-negative, 30–240 Hz straight-line drift/yaw gates unchanged.
- [x] Add telemetry columns (`aero_front_N`, `aero_rear_N`, `aero_cop_m`, `ride_height_front_m`) and results doc table.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourAero.h`, `TourAero.cpp`, `TourAeroTests.cpp`
- Change: `UltraDrive.h/.cpp` (`Drag`, `Downforce` delegate to `TourAero`), `TourContact.h` (aero application point), `TourPowerLog.cpp`

**Interfaces / data structures:**
```cpp
namespace TourAero
{
    struct FAeroMap { double CdA=.72, DownArea=.48, FrontBalance=.40, RideHeightRef=.10, DownRideSensitivity=0., PitchSensitivity=0., RollSensitivity=0., YawDrag=0., CoolingDrag=0.; };
    struct FAeroState { double SpeedMps, RideHeightFront, RideHeightRear, PitchRad, RollRad, YawRad; };
    struct FAeroOutput { double DragN, FrontDownN, RearDownN, CopFromFrontM, CoolingDragN; };
    FAeroOutput Evaluate(const FAeroState&, const FAeroMap&);
}
```

**Acceptance tests / metrics:**
- Calibration point: drag(300 km/h) = 3062.5 N ± 0.01 N, downforce split 40/60 front/rear, top speed 361.77 km/h ± 0.5, 0–300/350 within tolerance.
- Ride-height −10 mm increases downforce; pitch +1° shifts balance by expected signed amount; roll shifts opposite left/right; outputs finite at 0 speed and 120 m/s.
- Drafting reduces drag monotonically; cooling drag increases with speed/temperature; no regression in `TestUltra.py` rate sensitivity.

**Expected size:** ~700 lines (source ~330, tests ~270, docs ~100).

**Dependencies/order:** Stage 4 ride heights/pitch; Stage 1 benchmarks.

**Risks/rollback:** Aero balance shifts can alter understeer and lap times. Default sensitivity small and calibrated to zero at level reference; feature flag `-TourAeroCompat=1` restores the scalar law. Rollback: map sensitivities set to 0.

**Driving-feel improvement:** High-speed stability gains a real aero platform: pitch under braking and ride-height changes affect grip, ground-effect cars load up at speed, and crosswinds/yaw add believable drag and balance changes.

---

## 9. Stage 7 — Stability/traction assists, torque vectoring and driver aids

**Objective:** Provide modern GT-sim assists — traction control, ESC, launch control, differential modes and torque vectoring — as transparent physical interventions with per-mode tuning, measurable intervention telemetry and an off mode identical to the unassisted car.

**Current gap:** Ideal force capping acts as an implicit TC/ABS with no mode, no yaw stability controller, no torque vectoring and no launch control; there is no separation between "the car is controllable" and "electronics are saving it".

**Work items:**
- [x] Define `FAssistConfig` with per-mode presets (Comfort, Sport, Race, Wet, Off) for TC level, ESC level, launch control, diff mode, torque vectoring and regen; expose from vehicle setup but default to Race with current stability contract preserved.
- [x] Implement `FTractionControl`: slip-ratio target from Stage 2 wheel dynamics, proportional-integral torque cut per axle, intervention ramp/blend, minimum-speed gate, disabling on brake.
- [x] Implement `FStabilityControl`: yaw-rate target from steering/speed/understeer gradient, yaw-rate error and sideslip thresholds, brake torque delta per wheel and optional torque reduction; bounded yaw moment with smooth hand-off.
- [x] Implement `FTorqueVectoring`: differential torque split for rear motors / brake-based vectoring, yaw-moment request sign and allocation limits.
- [x] Implement `FLaunchControl`: staged launch with slip target, torque ramp, abort on excessive slip or speed reached, integrates with Stage 3 shift/launch state.
- [x] Ensure the default production path's calibrated straight-line and lap results remain valid; expose intervention telemetry (TC cut %, ESC yaw moment, TV delta, launch state) and an "assists off" baseline comparison.
- [x] Add `UnrealTour.Drive.Assists` test: TC cuts torque when wheelspin exceeds target and re-applies smoothly; ESC produces corrective yaw moment with correct sign and saturation; torque vectoring splits rear torque within motor limits; launch control repeatable 0–100 and abort; mode presets ordered; off mode returns identical forces to unassisted path; 30–240 Hz stability.
- [x] Document per-mode tuning and owner feel protocol for assist calibration.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourAssists.h`, `TourAssists.cpp`, `TourAssistTests.cpp`
- Change: `TourDrivetrain.h/.cpp`, `TourBrakes.h/.cpp`, `UltraDrive.cpp` (assist hooks), `TourMode.h/.cpp` (mode selection, command-line), telemetry

**Interfaces / data structures:**
```cpp
namespace TourAssists
{
    enum class EDriveMode : uint8 { Comfort, Sport, Race, Wet, Off };
    struct FAssistConfig { double TcLevel=0., EscLevel=0., LaunchEnabled=false, TvLevel=0.; TourDrivetrain::FDifferentialConfig Diff; };
    struct FAssistInput { double SpeedMps, YawRateRad, YawRateTarget, SideslipRad, SteerRad, WheelSlip[4], Throttle, Brake, Dt; };
    struct FAssistOutput { double DriveScale[4]={1,1,1,1}, BrakeDeltaNm[4]={}, LaunchScale=1., TcActive=0., EscYawMomentNm=0.; };
    FAssistOutput Step(const FAssistInput&, const FAssistConfig&, FAssistState&, double Dt);
}
```

**Acceptance tests / metrics:**
- TC intervention keeps drive slip near the configured target on low-grip surfaces and reduces wheelspin energy; off mode bit-identical to no-assist path.
- ESC corrective moment sign opposes yaw error and respects `|Mz| <= MzMax`; does not fight steady-state cornering below thresholds.
- Launch control 0–100 repeatability ±0.02 s; abort threshold works.
- Mode presets produce ordered intervention magnitudes; 30/60/120/240 Hz no instability; existing lap times unchanged when Race defaults equal the implicit baseline control.
- Telemetry intervention columns finite and visible in `power.csv`.

**Expected size:** ~900 lines (source ~430, tests ~350, docs/telemetry ~120).

**Dependencies/order:** Stages 2 (slip), 3 (torque/diff), 5 (brakes). Stage 8/10 consume assist modes.

**Risks/rollback:** ESC/TC can mask car balance and make comparisons meaningless. Mitigate by keeping "Off" equal to the unassisted model and reporting intervention magnitudes; default Race mode tuned to reproduce current stability gates. Rollback: disable the assist layer per mode; all assist hooks multiply by 1 by default.

**Driving-feel improvement:** Players get modern GT-sim electronics: progressive TC that lets the car rotate instead of cutting power abruptly, ESC that catches mistakes naturally, launch control for repeatable starts, and selectable differential/vectoring character per mode.

---

## 10. Stage 8 — Steering, input and driver-interface physics

**Objective:** Make steering and pedals feel like a physical GT car on keyboard, gamepad and wheel: rack/steering geometry, Ackermann, self-aligning torque as the FFB basis, progressive input filtering, deadzones/curves and motion-feel hooks.

**Current gap:** Steering is `ManualSteer` exponential smoothing to a speed-scaled lock; front wheels point parallel (no Ackermann); no self-aligning torque or FFB channel; pedal input has no progressive curve beyond throttle `gas*(0.4+0.6*gas)`; camera motion feel is decorative (`FTourChaseCamera`).

**Work items:**
- [x] Add steering geometry: rack travel vs steering-wheel angle, max lock vs speed, Ackermann steering arms and inner/outer wheel angle computation, bump steer from Stage 4.
- [x] Add self-aligning torque from Stage 2 pneumatic trail/residual torque, steering ratio and caster trail; expose normalized FFB channel and saturation/clip curve.
- [x] Add input conditioning: device-specific deadzones, progressive steering curves (gamepad stick, keyboard rate, wheel linearity), pedal throttle/brake curves and clutch-style launch feel; preserve existing keyboard/pad scripted tests.
- [x] Add steering-rate limiting and countersteer assist only in assist modes; keep manual handling tests passing.
- [x] Add motion-feel hooks: speed-sensitive camera FOV/offset inputs, chassis pitch/roll/heave signals for camera and body lean, kerb/impact impulses exposed to camera shake (read-only contract, no render changes required).
- [x] Add `UnrealTour.Drive.SteeringPhysics` test: Ackermann inner > outer wheel angle, center-point steering error bounded, steering ratio continuity, self-aligning torque zero at zero slip and restores at low slip, sign opposes slip, FFB saturates smoothly, input curves monotonic and neutral-zone tests, 100 ms tap / release / reversal behavior preserved, 30/60/120 Hz independence.
- [x] Add steering telemetry (wheel angle, Ackermann delta, self-aligning torque, FFB) and document feel settings.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourSteering.h`, `TourSteering.cpp`, `TourSteeringPhysicsTests.cpp`
- Change: `TourManual.h/.cpp`, `TourMode.cpp` (apply wheel angles and FFB hook), `Camera/TourChaseCamera.h/.cpp` (read-only inputs if needed), `TourDisplay.cpp` (optional FFB/telemetry display)

**Interfaces / data structures:**
```cpp
namespace TourSteering
{
    struct FGeometry { double RackRatioMetersPerRad, MaxSteerRad, KingpinOffset, CasterTrail, AckermannFactor; };
    struct FAnglePair { double InnerRad, OuterRad; };
    FAnglePair Ackermann(double CenterAngleRad, const FGeometry&);
    double SelfAligningTorqueNm(const TourTire::FOutputs&, double CasterTrail, double MechanicalTrail);
    struct FInputFilter { double Deadzone, CurveExponent, RateLimit; };
    double ApplyCurve(double Raw, const FInputFilter&);
    struct FFeelHooks { double BodyHeave, BodyRoll, BodyPitch, KerbImpulse, LongitudinalG, LateralG; };
}
```

**Acceptance tests / metrics:**
- Ackermann: at 20° center angle, inner ≈ 22.4°, outer ≈ 18.1° for a representative wheelbase/track (compare against closed-form bicycle/Ackermann reference within 0.2°); center angle 0 gives 0/0.
- Self-aligning torque rises to a peak then falls toward 0 at large slip; sign opposes lateral slip; mirrored; normalized FFB bounded [-1, 1].
- Input curves: deadzone, monotonic, endpoints exact; existing `Manual` tap/release/reversal tests and `ManualTrials.ps1` batch 14 still pass.
- Steering lock/rate: 30/60/120 Hz scripted steering traces match within 0.5°; no Probe/LapTest/AutoDrive contact loss.
- Camera/body lean hooks finite and unchanged in nominal driving.

**Expected size:** ~700 lines (source ~330, tests ~280, docs ~90).

**Dependencies/order:** Stage 2 aligning torque, Stage 4 geometry. Stage 9 kerb impulse feeds feel hooks.

**Risks/rollback:** Changing steering curves can break manual scripted gates. Mitigate by keeping default `ManualSteer` mapping identical for keyboard/pad until an owner-accepted curve is selected, exposing new curves behind settings. Rollback: bypass `TourSteering` geometry and use current `Steer` values.

**Driving-feel improvement:** Countersteer and slides communicate through self-aligning torque/FFB, low-speed lock is physically limited by Ackermann, pad/keyboard steering becomes progressive instead of laggy, and camera/body motion reflects real suspension and impact physics.

---

## 11. Stage 9 — Track/surface contact and environment physics

**Objective:** Extend contact from binary asphalt/grass to a full surface and environment model: kerb rumble, camber/slope, gravel/grass/wet-ish surfaces, floor/contact limits, collision/barrier response and surface friction/rolling resistance, preserving the C4 kerb/ground guarantees.

**Current gap:** `FContact.Asphalt` is the only surface property; kerbs act as geometric bumps with asphalt grip; no camber/slope lateral force, surface rolling resistance, floor contact, barrier restitution/impulse tuning or environment state (wetness/temperature).

**Work items:**
- [x] Define `FSurfaceMap` per material: friction, rolling resistance, relaxation scale, thermal properties, wetness response, kerb rumble amplitude/frequency.
- [x] Classify contacts into surface kinds using track/projection data and mesh material (asphalt, painted kerb, grass, gravel, runoff, wall) without changing track geometry.
- [x] Add road camber/slope from contact normals and apply gravity/lateral components and load redistribution; preserve flat-road calibration.
- [x] Add kerb physics profile: geometric profile from mesh + rumble vibration/vertical velocity injection, tire grip reduction on kerb, and telemetry.
- [x] Add floor/chassis contact limit: splitter/floor contact springs with friction when ride height/attitude approaches limits; prevent tunneling through ground.
- [x] Add barrier/collision response tuning: restitution/friction per barrier surface, impact damping, and ensure existing manual wall scenario still records one clean wall event.
- [x] Add wet-ish surface mode (`-TourSurfaceWet=` or environment state) affecting asphalt friction/rolling resistance/thermal, with default dry unchanged.
- [x] Add `UnrealTour.Drive.SurfaceContact` test: surface friction/rolling ordering; slope accelerates downhill and shifts load uphill; kerb rumble frequency/amplitude bounded; floor contact engages at limit and never penetrates; barrier response bounded; flat-road results identical to baseline.
- [x] Re-run `CheckGround.ps1 -C4`, `TestKerbSweep.py`, `TourC4Replay` and fix any sample-stride interactions from Stage 1; document zero-miss evidence.

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourSurface.h`, `TourSurface.cpp`, `TourSurfaceTests.cpp`
- Change: `TourContact.h`, `TourContactSim.cpp/.h`, `TourVehicle.h`, `TourMode.cpp`, `TourGroundCheck.cpp`, `TourC4Replay.cpp` (only if stride changes), `Docs/PhysicsOverhaulResults.md`

**Interfaces / data structures:**
```cpp
namespace TourSurface
{
    enum class ESurface : uint8 { Asphalt, Kerb, Grass, Gravel, WetAsphalt, Painted, Wall };
    struct FMaterial { double Mu, Crr, RelaxScale, KerbRumbleM, KerbFreqHz, WetSensitivity; };
    FMaterial Lookup(ESurface, double Wetness);
    struct FContactPatch { FVector Point, Normal; ESurface Surface; double Wetness; double Depth; };
    struct FFloorContact { double RideHeightM, PitchRad, RollRad; bool bTouching; FVector Force; };
    FFloorContact EvaluateFloor(const FContactPatch[4], double RideHeightM, double PitchRad, double RollRad);
}
```

**Acceptance tests / metrics:**
- `CheckGround.ps1 -C4`: 3,072 fixed-mount cases zero misses/outside tolerance; moving C4 replay PASS; kerb sweep zero failures; `TOUR GROUND PASS` at 30/60/120 Hz.
- Surface ordering dry > kerb ≥ wet > gravel > grass; wet asphalt friction < dry by configured factor; rolling resistance higher off dry.
- Slope test: downhill acceleration ≈ g·sin(θ) within 5 %; normal loads sum to weight·cos(θ); floor contact limit holds; barrier restitution bounded [0, 0.6].
- Flat-road straight/cornering/drop/kerb metrics unchanged from Stage 2 baseline within tolerance.

**Expected size:** ~700 lines (source ~320, tests ~250, docs/tools ~130) plus evidence reruns.

**Dependencies/order:** Stage 1 contacts/stride, Stage 2 surfaces, Stage 4 floor geometry, Stage 6 camber/slope. Final validation in Stage 10.

**Risks/rollback:** Contact classification or floor contact can break C4 replay and AutoDrive cleanliness. Mitigate by classifying only on confirmed surface data, gating floor contact behind a clearance threshold, and running C4 before merging; rollback flags `-TourSurfaceCompat=1` (asphalt/grass) and floor contact disabled by default until verified.

**Driving-feel improvement:** Kerbs transmit real rumble and grip loss, off-track excursions feel materially different across grass/gravel/wet runoff, road camber and slopes load the car asymmetrically, and floor/barrier contacts feel solid instead of binary.

---

## 12. Stage 10 — Validation, calibration and performance

**Objective:** Lock the overhaul with an automated validation/calibration/performance suite covering skidpad, slalom, braking, launch, aero, kerb and endurance tests across 30–240 Hz, reference-metric comparisons, CPU/GPU step cost, frame-rate robustness, full regression and an owner test protocol.

**Current gap:** Evidence is a collection of ad-hoc scripts (`TestUltra.py`, `TestRacingDriver.py`, `TestManual.py`, `TestKerbSweep.py`, `CheckGround.ps1`) without a unified scenario suite, performance budget gate, calibration report generator or owner feel checklist.

**Work items:**
- [x] Add `FScenarioLibrary` with canonical scenarios: skidpad (fixed radius + steer sweep), slalom, 100–0/200–0 braking, launch/0–400 m, aero top speed, kerb crossing, endurance stint (tire thermal/wear), drop/road-impact, full-lap AutoDrive.
- [x] Add reference band definitions per scenario/rate and a machine-readable report (JSON) generated by `UnrealTour.Drive.Validation` automations and `Tools/PhysicsBench.py`; include lap-time and top-speed calibration preservation or justified changes.
- [x] Add CPU step-cost instrumentation: per-substep tire/suspension/solver microseconds, p99 and worst 8-frame window, pass budgets (e.g. p99 contact solver ≤ 750 µs, worst 8 ≤ 6,000 µs, tire/step ≤ 50 µs at 120 Hz) and regression thresholds against the Stage 1 baseline.
- [x] Add frame-rate robustness suite across 30/60/120/240 Hz for straight, braking, cornering, kerb and AutoDrive lap; quantify spreads and ensure no instability/NaN/negative loads.
- [x] Add endurance test (10+ laps or accelerated stint) checking tire temperature/wear/heat cycles, brake fade recovery, battery SOC/derate and consistent lap validity.
- [x] Add full regression runner/tooling doc: `Build.cmd`, `Check.cmd -ExistingBuild`, `Measure.cmd`, `TestUltra.py`, `TestRacingDriver.py`, `TestManual.py` (16-lap batch 14), `TestKerbSweep.py`, `CheckGround.ps1 -C4`, `PhysicsBench.py`.
- [x] Add `UnrealTour.Drive.Validation` and extend `UnrealTour.Drive.Performance` automation tests: scenario bands, report JSON finite/complete, performance budgets, rate robustness, replay determinism.
- [x] Write `Docs/PhysicsOverhaulResults.md` with before/after tables for every stage, known limits and rollback matrix; update `Docs/PhysicsOverhaulPlan.md` status.
- [x] Write the owner acceptance protocol: `Play.cmd` manual checklist (keyboard + gamepad, low-speed, trail-brake, kerb, off-track, launch, top speed), `DriveAI.cmd` AutoDrive check, telemetry capture commands and sign-off fields for feel (turn-in, mid-corner throttle, braking stability, kerb, high-speed confidence).

**Files/modules:**
- New: `Source/UnrealTour/Vehicle/Physics/TourValidation.h`, `TourValidation.cpp`, `TourValidationTests.cpp`, `Tools/PhysicsBench.py` (extended), `Docs/PhysicsOverhaulResults.md`
- Change: `Tools/TestUltra.py` (optional JSON output, no gate weakening), `Check.cmd` (only if new mandatory test paths are added; keep existing required list), docs

**Interfaces / data structures:**
```cpp
namespace TourValidation
{
    struct FScenarioSpec { FName Name; double Hz; double DurationS; double DtPolicy; };
    struct FScenarioResult { double Metrics[16]; bool bPass; double MinLoad, MaxTravel; uint64 Digest; };
    struct FBand { const TCHAR* Key; double Min, Max; };
    struct FPerfSample { double SolverUs, TireUs, SuspensionUs; };
    bool RunSuite(double Hz, TArray<FScenarioResult>& Out, FString& ReportJson);
}
```

**Acceptance tests / metrics:**
- All scenarios finite and inside bands across 30/60/120/240 Hz; skidpad lateral g and slalom yaw stable; braking/launch/top-speed within calibration tolerance or documented justified change; kerb/endurance pass.
- Performance: per-step contact solver p99 ≤ 750 µs and worst 8-frame ≤ 6,000 µs on the reference PC; tire model evaluation ≤ 50 µs per 4-wheel step at 120 Hz; no allocation in the physics callback.
- Determinism: repeated benchmark replays identical digest; rate spreads: straight times ≤ 0.5 %, brake distance ≤ 1.5 %, cornering lateral g ≤ 0.3 %.
- Full regression: `Check.cmd -ExistingBuild` exit 0 (all existing + new editor tests, Smoke, Probe, LapTest, AutoDrive 2-lap); `Measure.cmd` 60/120/240 PASS; `TestUltra.py` default and `--reference` pass; `TestRacingDriver.py` pass; `TestManual.py 14` pass; C4/ground pass.
- Owner protocol recorded in results doc with pass/fail fields; default tuned implementation available even before owner feedback.

**Expected size:** ~900 lines (source ~280, tests ~320, tooling/docs ~300) plus evidence logs.

**Dependencies/order:** last stage; consumes every previous stage's telemetry, flags and scenario code.

**Risks/rollback:** Tight bands can make performance tuning brittle. Mitigate by separating hard regression gates from advisory feel metrics, storing baseline JSONs in docs/tools, and gating new flags behind defaults. Rollback: each stage has a compatibility flag; `-TourLegacy` remains available.

**Driving-feel improvement:** Guarantees the feel improvements survive frame-rate changes and regressions, gives the owner a repeatable way to judge feel changes, and keeps CPU cost bounded so physics richness does not cost frame rate.

---

## 13. Delivery order, size summary and rollback matrix

| Stage | Name | Est. lines | Depends on | Default rollback |
|---:|---|---:|---|---|
| 1 | Measurement, telemetry, solver foundation | 700 | — | `FStepPolicy` fixed-8 mode |
| 2 | Tire model v2 | 1,600 | 1 | `-TourTireCompat` / stateless state |
| 3 | Drivetrain, differentials, shifts, regen, launch | 1,100 | 1, 2 | production allocation branch |
| 4 | Suspension geometry and 3D dynamics | 1,500 | 1, 2 | `bUnsprungEnabled=false`, `CornerLoad` |
| 5 | Braking system | 800 | 2, 3 | `-TourBrakeCompat=1` |
| 6 | Aerodynamics | 700 | 1, 4 | `-TourAeroCompat=1` |
| 7 | Assists, TC/ESC/launch/vectoring | 900 | 2, 3, 5 | assists Off |
| 8 | Steering, input, FFB basis | 700 | 2, 4 | legacy `ManualSteer` |
| 9 | Track/surface/environment contact | 700 | 1, 2, 4, 6 | `-TourSurfaceCompat=1` |
| 10 | Validation, calibration, performance | 900 | all | advisory vs gating bands |
| | **Total** | **~9,600** (+ docs/evidence, 10,000+ with tests) | | |

All stages preserve `-TourLegacy`, the 13 existing editor tests, scripted manual/AutoDrive gates, and the calibrated envelope unless a deliberate improvement is documented with before/after telemetry.

Activation pass (after Stage 10): the full overhaul (FrictionEllipse + longitudinal transient, BrakeV2 ABS/fade, GT road-car aero, TourAssists, TourSteering Ackermann/FFB/input curves, TourSurface classification/kerb/floor/barrier) is now enabled by default in normal gameplay with no calibrated target changes; `-TourPhysicsCompat` (or `FVehicleState::ResetCompat()`) is the single rollback switch and the stateless 6-argument `Step`/`Solve` overload remains the compatibility path. Configured defaults, tuning knobs, validation numbers and the owner test protocol are recorded in `Docs/PhysicsOverhaulResults.md`.

## 14. Ownership, branch and continuation protocol

- Branch: `orca/physics-overhaul` in this worktree only; local commits per verified stage; no push; `C:\Users\suun\code\UnrealTour` is never modified.
- Every stage commit must contain only vehicle physics/handling source, tests, tools and docs; no unrelated formatting.
- Build/verify commands for each stage:
  ```powershell
  cmd /c Build.cmd
  # targeted editor tests:
  & 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe' "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.Drive.;Quit" -TestExit="Automation Test Queue Empty" -abslog="$PWD\Saved\overhaul-drive.log"
  cmd /c "Check.cmd -ExistingBuild"
  .\Measure.cmd
  ```
- If continuing in a later turn: read `Docs/PhysicsOverhaulResults.md` for the last completed stage, pick the next stage in the table above, implement its checklist, add the automation test named in that stage, update the results doc, commit, and run the full regression.

## 15. Long-term physics improvement program (post-overhaul)

The ten-stage contract above is complete. Continued work is organized as the resident long-term program in [Docs/PhysicsProgram/ProgramPlan.md](PhysicsProgram/ProgramPlan.md), one well-researched step at a time with parallel specialist agents, alternatives comparison, additive/conflict-minimal shared-file edits, explicit force telemetry/force graphs, tests/benchmarks and rollback notes. Step 1 (physics loop: fixed-step/substep policy, integrator, force ledger/summation, engine/host integration, determinism, telemetry and performance) is complete and documented in [Docs/PhysicsProgram/Step01-PhysicsLoop.md](PhysicsProgram/Step01-PhysicsLoop.md); Step 2 (high-speed contact geometry and surface physics: exact oriented footprint/swept contact, upper-envelope layering, per-sample loads/normals/lever arms, kerb/edge/slope/wall handling, telemetry/benchmarks, rollback) is complete and documented in [Docs/PhysicsProgram/Step02-ContactGeometryAndSurface.md](PhysicsProgram/Step02-ContactGeometryAndSurface.md) with results summarized in [Docs/PhysicsOverhaulResults.md](PhysicsOverhaulResults.md). Step 3 (steering/aligning torque, suspension geometry/unsprung coupling, mixed-surface/floor refinement) is proposed in `ProgramPlan.md` §3 and `Step02-ContactGeometryAndSurface.md` §7; Step 1 deferred loop items remain tracked in `Step01-PhysicsLoop.md` §5.4/§7.
