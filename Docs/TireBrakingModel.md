# Tire Model v2 and Braking System v2

Status: implemented on branch `orca/physics-tire-brakes` (parallel track B, worktree
`C:\Users\suun\orca\workspaces\UnrealTour\physics-tire-brakes`, based on local `main` at
`5f11717` containing physics commit `08bf963`). The branch adds only new files under
`Source/UnrealTour/Vehicle/Physics/` and `Tools/`; no shared production file was modified,
so the lead/contact/drivetrain/aero tracks can merge it without conflicts.

The modules are deterministic, pure gameplay physics (SI units, no UObjects, no allocators,
no world access, no wall-clock randomness). They implement Stages 2 and 5 of
`Docs/PhysicsOverhaulPlan.md` with the planned `TourTire` / `TourBrakes` namespaces while
also providing a production-compatibility profile and an optional stateful wheel/brake path.

## 1. Research and design sources

The model follows public descriptions of GT/touring sim tire and brake behavior and
classical vehicle-dynamics formulations:

- iRacing NTM V7 description of temperature/time-dependent tire grip `G(T,t)` and feel over
  the limit: [Physics Modeling: NTM V7 Info](https://www.iracing.com/physics-modeling-ntm-v7-info-plus/)
- Assetto Corsa Competizione v1.8 dev blog: tire temperature/pressure coupling, surface
  overheating and combined-grip feel: [ACC v1.8 dev blog](https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/)
- ScienceDirect overviews of Pacejka Magic Formula combined slip and relaxation length:
  [Magic Formula overview](https://www.sciencedirect.com/topics/engineering/magic-formula),
  [Contact patch / transient slip overview](https://www.sciencedirect.com/topics/engineering/contact-patch)
- Adams Tire user guide on combined slip, relaxation lengths and low-speed contact-patch
  treatment: [Adams 2021 Tire User Guide](https://help-be.hexagonmi.com/bundle/Adams_2021.0.2_Adams_Tire_User_Guide/raw/resource/enus/Adams_2021.0.2_Adams_Tire_User_Guide.pdf)
- rFactor 2 tire-model analysis (contact patch, thermal/mechanical behavior):
  [Optimisation of the tyre model in rFactor2 environment](https://www.politesi.polimi.it/bitstream/10589/153184/1/Optimisation%20of%20the%20tyre%20model%20in%20rFactor2%20environment%20for%20AVEHIL%20professional%20simulator.pdf)
- Automobilista 2 physics update notes (tread friction, thermodynamics, wear):
  [AMS2 v1.6.9 notes](https://steamdb.info/patchnotes/21296703/)
- Gran Turismo 7 update 1.71 physics notes (tire heating/wear, off-track grip):
  [GT7 Update Notice 1.71](https://www.gran-turismo.com/hk/gt7/news/00_3638095.html)
- RaceRoom / Sector3 physics direction:
  [RaceRoom ADAC GT Masters manual](http://www.raceroom.com/wp-content/uploads/2015/05/ADAC_GTM_Experience_2014_User_Manual_STEAM.pdf)
- Pacejka & Besselink, *Magic Formula tyre model with transient properties*, Vehicle System
  Dynamics 27(S1), 1997: [Taylor & Francis record](https://www.tandfonline.com/doi/abs/10.1080/00423119708969658)
- Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012; Milliken & Milliken, *Race Car
  Vehicle Dynamics*, SAE 1995; Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992.

Design choices taken from those sources and the project plan:

1. **Steady-state compatibility first.** The default `FParams` and
   `ECombinedMode::LateralPriority` reproduce the existing `TourUltra::Grip`,
   `SlipShape`, `LongitudinalLimit` and `CombinedForces` laws exactly, so the calibrated
   envelope can be preserved while new physics is introduced.
2. **Normalized slip-vector combined slip.** `FrictionEllipse` resolves force along the
   combined slip vector using a Pacejka-like normalized slip magnitude `rho`; lateral force
   falls as drive/brake demand rises, and peak/post-peak behavior remains smooth.
3. **Stateful transients converge to steady state.** Relaxation uses exact exponential
   integration with `tau = sigma / max(|v|, v_floor)`; first evaluation initializes to the
   current slip so single-shot compatibility tests stay exact.
4. **Thermal/wear/graining is bounded, monotonic and reset-able.** A two-node tread/carcass
   thermal model drives a flat optimal window, cold/hot grip falloff, wear, cold graining,
   heat cycles and pressure rise without hidden state.
5. **Braking is a physical torque stack, not a fixed cap.** Pedal curve/pad bite, pressure
   lag, front/rear bias, disc thermal fade, slip-based ABS with tire-capacity feed-forward,
   handbrake, bounded ESC deltas and regen blending all expose per-wheel telemetry.

## 2. Files and public APIs

| File | Contents |
|---|---|
| `Source/UnrealTour/Vehicle/Physics/TourTire.h/.cpp` | Tire Model v2: slip/combined slip, load sensitivity, camber/toe/steer, aligning torque, surfaces, relaxation, thermal/wear/graining/pressure/heat cycles, wheel dynamics |
| `Source/UnrealTour/Vehicle/Physics/TourBrakes.h/.cpp` | Braking System v2: pedal/bias/lag, disc thermal/fade, ABS, handbrake, ESC deltas, regen blending, telemetry |
| `Source/UnrealTour/Vehicle/Physics/TourTireBrakeSim.h/.cpp` | Deterministic 4-wheel integration harness matching `TourContact::Solve` suspension/ARB/aero/prediction loop on flat ground |
| `Source/UnrealTour/Vehicle/Physics/TourTireTests.cpp` | `UnrealTour.Drive.TireModelV2`, `UnrealTour.Drive.TireThermalState` |
| `Source/UnrealTour/Vehicle/Physics/TourBrakeTests.cpp` | `UnrealTour.Drive.Braking` |
| `Source/UnrealTour/Vehicle/Physics/TourTireBrakeSimTests.cpp` | `UnrealTour.Drive.TireBrakeSim` |
| `Source/UnrealTour/Vehicle/Physics/TourTireBrakeBench.cpp` | `UnrealTour.Drive.TireBrakeBench` benchmark/telemetry harness |
| `Tools/TireBrakeBench.py` | Summarizes `Saved/TireBrake/benchmark.csv` and validates `telemetry_sample.csv` |

### 2.1 `namespace TourTire`

```cpp
enum class ESurface : uint8 { DryAsphalt, WetAsphalt, Kerb, Grass, Gravel };
enum class ECombinedMode : uint8 { LateralPriority, FrictionEllipse };

struct FParams;      // friction, slip curve, surface table, relaxation, thermal, wear, pressure
struct FTireState;   // relaxed slips, tread/carcass C, wear, grain, heat cycles, pressure
struct FInputs;      // load, speed, slip ratio/angle, camber, toe, steer, wetness, surface, grip scale
struct FOutputs;     // Fx, Fy, align torque, grip, mu, utilization, thermal/wear/pressure scales,
                     // effective/relaxed slips, slip power, rolling resistance, camber thrust, telemetry
struct FWheelDynamicsState; // Omega, tire state, locked flag, wheel angle
```

Key functions:

- `FParams ProductionCompatParams();`
- `double SurfaceMu(ESurface, double Wetness, const FParams&);`
- `double SurfaceRollingResistance(ESurface, double Wetness, const FParams&);`
- `double LoadSensitivity(double LoadN, const FParams&);`
- `double GripAtLoad(double LoadN, ESurface, double Wetness, const FParams&);`
- `double GripAtLoadMu(double LoadN, double MuSurface, const FParams&);`
- `double SlipShape(double R, const FParams&);`
- `double LongitudinalLimit(double Qy, const FParams&);`
- `double ThermalGripScale(double TempC, const FParams&);`
- `double WearGripScale(const FTireState&, const FParams&);`
- `double PressureGripScale(double PressureKPa, const FParams&);`
- `void InitState/ResetState/InitWheelState(...);`
- `FOutputs Evaluate(const FInputs&, const FParams&, ECombinedMode = LateralPriority);`
- `FOutputs EvaluateSteadyWithState(const FTireState&, const FInputs&, const FParams&, ECombinedMode);`
- `FOutputs EvaluateStateful(FTireState&, const FInputs&, const FParams&, ECombinedMode, double Dt);`
- `void StepState(FTireState&, const FInputs&, const FOutputs&, const FParams&, double Dt);`
- `void CombinedForcesRequest(double GripN, double Qy, double FxRequest, double& Qx, double& Fx, double& Fy, double& G, const FParams&);`
- `FOutputs StepWheel(FWheelDynamicsState&, double InertiaKgM2, double RadiusM, const FInputs&, double DriveTorqueNm, double BrakeTorqueNm, const FParams&, ECombinedMode, double Dt);`

### 2.2 `namespace TourBrakes`

```cpp
struct FBrakeSpec;   // caps, bias, pedal curve, attack/release lag, disc thermal/fade, ABS, handbrake, ESC, regen
struct FBrakeState;  // pressure front/rear, per-wheel disc C, fade, ABS scale/active/cycles, regen energy
struct FBrakeInput;  // pedals, speed, per-wheel slip/speed, ABS enable, tire capacity, regen available, ESC delta
struct FBrakeOutput; // TorqueNm, FrictionTorqueNm, HandbrakeNm, RegenTorqueNm, EscTorqueNm, AbsScale,
                     // DiscTempC, Fade, bAbsActive, BrakePowerW, RegenPowerW/EnergyJ, pressure telemetry
```

Key functions:

- `FBrakeSpec FBrakeSpec::ProductionCompat();` — exact 4,500/2,500 Nm caps and linear pedal.
- `double PedalTorqueCurve(double Pedal, const FBrakeSpec&);`
- `double FadeFactor(double DiscTempC, const FBrakeSpec&);`
- `double CoolingWPerK(double SpeedMps, const FBrakeSpec&);`
- `double RegenSpeedFactor(double SpeedMps, const FBrakeSpec&);`
- `void ResetState(FBrakeState&, const FBrakeSpec&);`
- `FBrakeOutput Step(FBrakeState&, const FBrakeSpec&, const FBrakeInput&, double Dt);`
- `FBrakeOutput Step(FBrakeState&, const FBrakeSpec&, double Pedal, double Handbrake, double SpeedMps, const double WheelSlip[4], double Dt);`

### 2.3 `namespace TourTireBrakeSim`

- `InitSimState`, `StepSim`, `RunStraightBrake`, `RunSteadyCorner`.
- `FSimConfig::ProductionCompat()` (lateral-priority force-request path matching
  `TourContact::Solve`) and `FSimConfig::TireV2()` (wheel dynamics + ABS + thermal/relaxation
  + friction-ellipse combined slip).
- `FSimStepOutput`/`FWheelTelemetry` expose per-wheel load, slip ratio/angle, Fx/Fy, GripN,
  Mu, utilization, align torque, slip power, tread/disc temperature, wear/grain/pressure,
  fade, ABS scale/active, wheel omega, brake/regen torque and locked/supported flags.

## 3. Model details

### 3.1 Slip, combined slip and load sensitivity

- **Slip ratio** is `kappa = (omega*R - v) / max(|v|, SlipSpeedFloorMps)` clamped to
  `MaxSlipRatio`; **slip angle** is the contact-patch angle minus steering and toe offsets.
  The vehicle harness uses the same `TourVehicle::SlipAngle` low-speed regularization.
- **Load sensitivity** matches production:
  `mu = SurfaceMu * clamp(1 - LoadSlope*(Load/LoadRef - 1), LoadClampMin, LoadClampMax)`.
- **Slip shape** is the existing cubic rise to `R=1` and smooth fall to `SlideGrip` with
  `SlideWidth`: `g(R)=1-(1-R)^3` for `R<=1`, `SlideGrip+(1-SlideGrip)/(1+z^2)` above.
- **`LateralPriority`** (compatibility): lateral force follows the slip-angle shape untouched
  by drive/brake; longitudinal force is capped by the remaining ellipse
  `GripN*sqrt(1-S^2)`. `CombinedForcesRequest` reproduces `TourUltra::CombinedForces`
  including the closed-form pure-longitudinal inverse.
- **`FrictionEllipse`**: normalized slip vector
  `sx = kappa/PeakSlipRatio`, `sy = -tan(alpha)/tan(PeakSlipAngle)`,
  `rho = hypot(sx, sy)`, total force `GripN * g(rho)` along `(sx, sy)`. This gives smooth
  peak/post-peak behavior, utilization `<= 1`, monotonic lateral-force loss under drive/brake
  and natural lockup behavior (`kappa = -1` retains only the sliding plateau and nearly no
  lateral capacity).
- **Surface table** (`SurfaceMu` / `SurfaceRolling`): Dry 1.22 / 0.013, Wet 0.92 / 0.016,
  Kerb 1.08 / 0.015, Grass 0.50 / 0.045, Gravel 0.60 / 0.060; ordering
  dry > kerb > wet > gravel > grass. `Wetness` blends dry asphalt toward wet and increases
  rolling resistance. Dry 1.22 and grass 0.50 are preserved exactly.
- **Camber/toe/steer**: positive `SteerRad`/`ToeRad` rotates the wheel right (subtracts from
  slippage demand); positive camber adds a camber thrust `GripN*CamberStiffness*sin(camber)`
  toward the lean and reduces lateral grip with a bounded quadratic camber penalty.
- **Aligning torque**: pneumatic trail `Trail0/(1+4*rho^2)` multiplied by lateral force,
  opposing the slip angle, zero at zero slip, peaking at low slip and falling post-peak.
- **Low-speed guards**: NaN/infinite inputs and zero/negative load produce finite zero force;
  huge slips are clamped; slip-speed/relaxation denominators have floors (`1.5` / `3.0 m/s`).

### 3.2 Relaxation

`RelaxLongM=0.08 m`, `RelaxLatM=0.40 m`, surface-scaled; exact update:
`tau = sigma / max(|v|, LowSpeedFloorMps)`, `x += (target-x)*(1-exp(-Dt/tau))`.
The first stateful call initializes to the input slip (steady); later calls respond with the
exact exponential. Measured 63.2% force times at 30 m/s: lateral 0.01306 s vs 0.01333 s
expected, longitudinal 0.00260 s vs 0.00267 s expected (both within 2.1%). Frame-rate spread
of the transient across 30/60/120/240 Hz is < 0.1% in the test.

### 3.3 Thermal, wear, graining, heat cycles and pressure

- Two-node tread/carcass temperatures (`TreadC`, `CarcassC`) integrate slip power
  `|Fx*v_slip_x| + |Fy*v_slip_y|` with `HeatFraction`/`CarcassHeatFraction`, conduction
  `TreadCarcassWPerK`, speed-dependent cooling `CoolBase + CoolSpeed*|v|`, bounded to
  `[MinTreadC, MaxTreadC]`.
- Grip window is flat `[75, 110] C` (`ThermalGripScale=1`), falling linearly to `ColdGrip=0.85`
  at 20 C and `HotGrip=0.82` at 150 C (clamped outside).
- `Wear` accumulates per MJ of slip energy (`WearRatePerMJ`), `Grain` accumulates under cold
  high slip (`GrainColdRatePerMJ`) and recovers in the warm window (`GrainRecoveryPerS`),
  `HeatCycles` increments once per cold -> hot crossing and re-arms below `HotResetC`;
  `WearGripScale` combines wear, graining and heat-cycle grip loss. Cold pressure is raised
  by ideal-gas heating to `PressureKPa`; `PressureGripScale` mildly penalizes deviation from
  `PressureOptimalKPa`.
- `InitState`/`ResetState` reset all state deterministically (default 85 C, zero wear/grain,
  zero cycles/energy).

### 3.4 Wheel dynamics

`StepWheel` integrates `I*dOmega/dt = Drive - BrakeDir*Brake - Fx*R - rolling torque` with
substeps `<= 1/960 s`, backward-Euler damping of the rising tire longitudinal slope
(`LongitudinalStiffnessNPerKappa`), and brake locking that clamps `Omega` at zero and sets
`bLocked`. Lateral force follows the selected combined mode, so a locked wheel loses lateral
capacity in `FrictionEllipse` mode. The step is stable at 30-240 Hz, handles standstill with
zero torque/finite forces, and produces wheelspin under excess drive torque.

### 3.5 Braking system

- **Pedal/torque**: `PedalTorqueCurve = clamp(Pedal,0,1)^PedalExponent` (`0.90` default gives
  a stronger initial pad bite; `1.0` is linear); front/rear bias `FrontBias=.62` with
  per-wheel caps 4,500 Nm front / 2,500 Nm rear; `FBrakeSpec::ProductionCompat()` uses
  `FrontBias=4500/7000`, linear pedal, zero lags, no ABS/fade/handbrake/ESC and reproduces
  the old caps exactly.
- **Pressure lag**: exact first-order attack/release toward target pressure (`PressureAttackTau`,
  `PressureReleaseTau=0.08 s`), giving rate-independent release (`30-240 Hz` spread < 1e-6).
- **Thermal/fade**: per-corner disc temperature integrates friction power
  `|friction torque|*|wheel speed|/Radius` with `DiscHeatFraction`, speed cooling and exact
  exponential update. `FadeFactor` is 1 below `FadeStartC=360 C`, falls linearly to
  `MinFade=0.45` at `FadeEndC=560 C`, and recovers when cooled. One 200-0 stop peaks at
  313 C (fade-free); ten repeated 100-0 stops with 5 s coasts peak at 516 C and fade to 0.571.
- **ABS**: per-wheel slip-based modulation. When tire longitudinal capacity is supplied
  (`FBrakeInput::TireLongitudinalCapacityN`), the controller computes a feed-forward scale
  `AbsFeedForwardFraction * CapN * Radius / base torque` and multiplies it by proportional
  slip feedback `1 - AbsFeedbackGain*(SlipBrake - AbsTargetSlip)` (slip target 0.105,
  clamped scale `[0.02,1]`). Without capacity it falls back to exponential release
  (`AbsReleaseRatePerSec`) / linear re-apply (`AbsApplyRatePerSec`) with low/high slip
  hysteresis, and all ABS releases at low speed (`AbsMinSpeedMps=2.5`). Telemetry exposes
  `AbsScale`, `bAbsActive` and cycle counts.
- **Handbrake/ESC**: handbrake applies rear-only torque (`HandbrakeTorqueRearNm=5000` per
  rear wheel) bypassing ABS; ESC deltas are clamped to `+/-MaxEscDeltaNm=2000` and cannot
  make friction torque negative.
- **Regen blending**: `AvailableRegenTorqueNm` (after caller's motor/SOC/thermal limits) is
  blended by `RegenSpeedFactor = smoothstep(0, 1.4 m/s, speed)`. Regen displaces service
  friction; when regen is active, total friction+regen is capped by
  `TireLongitudinalCapacityN * Radius` and friction fills any shortfall. With no regen,
  friction is deliberately uncapped so ABS-off lockup remains possible. Tests verify
  `RegenPowerW <= 400 kW`, regen force `<= PeakRegenG*m*g`, and regen+friction `<=` tire
  capacity, matching the existing `TourUltra` regen limits.

## 4. Before / after telemetry

Measured from the `UnrealTour.Drive.TireBrakeBench` automation test on this worktree
(Win64 Development Editor, deterministic physics; production baseline through
`TourContact::Solve`, module paths through `TourTireBrakeSim`). Full CSV:
`Saved/TireBrake/benchmark.csv`, per-wheel telemetry sample:
`Saved/TireBrake/telemetry_sample.csv` (written by the test; `Saved/` is gitignored).

| Path | 100-0 m | 200-0 m | 25 m/s, 2 deg Ay g | 25 m/s, 3 deg Ay g |
|---|---:|---:|---:|---:|
| Production `TourContact::Solve` baseline | 32.1469 | 124.9977 | 0.6524 | 0.8930 |
| `TourTireBrakeSim` compatibility profile | 32.1469 | 124.9977 | 0.6402 | - |
| Tire Model v2 + Brakes v2 (ABS, friction ellipse, thermal/relaxation) | 32.2991 | 125.3298 | 0.6308 | 0.8669 |
| TireV2, ABS disabled (lockup) | 38.4156 | - | - | - |

The compatibility harness is bit-identical to the production braking distance (32.1469 /
124.9977 m) and sits inside the documented calibrated envelope (32.17 +/- 0.15 m,
125.08 +/- 0.5 m). TireV2 with ABS stays inside the same envelope (+0.129 m, +0.250 m) with
front load share 0.496-0.721, peak pitch ~1.0 deg, peak wheel slip 0.102, minimum moving
wheel-speed ratio 0.886 and ABS modulation active. Lockup lengthens 100-0 by 6.3 m and
loses lateral capacity.

| Metric | Value |
|---|---:|
| Combined braking in corner (25 m/s, 2 deg, 0.8 brake, 0.25 s) — TireV2 coast / brake lateral force | 9346.7 N / 5151.2 N |
| Combined braking in corner — deceleration | 11.65 m/s^2 |
| Combined braking in corner — compatibility lateral force (coast / brake) | 9212.8 N / 9295.5 N |
| 100-0 distance on dry / kerb / wet / gravel / grass | 32.30 / 36.35 / 42.53 / 64.65 / 77.36 m |
| Repeated-stop fade: stop 1 -> stop 10 distance / disc temp / fade | 32.30 -> 35.64 m (+10.34%) / 516.1 C / 0.571 |
| Cooldown after 180 s at 35 m/s | fade 0.571 -> 1.000 (100% of loss recovered) |
| Single 100-0 stop disc peak / tire peak | 112.0 C / 85.5 C (thermally fade-free) |

Frame-rate independence (TireV2, 30/60/120/240 Hz):

| Hz | 100-0 m | 25 m/s, 2 deg corner Ay g |
|---:|---:|---:|
| 30 | 31.9447 | 0.63004 |
| 60 | 32.1760 | 0.63075 |
| 120 | 32.2991 | 0.63109 |
| 240 | 32.3384 | 0.63118 |
| Spread | 1.232 % | 0.182 % |

Both are within the plan targets (brake spread < 1.3 %, cornering spread < 0.2 %).

## 5. Tests added and validation

New automation tests (EEditorContext / EngineFilter, under `Source/UnrealTour/Vehicle/Physics/`):

1. `UnrealTour.Drive.TireModelV2` (`TourTireTests.cpp`): production grip/slip/combined
   compatibility (within 1e-6 N, `CombinedForcesRequest` within 1e-9), peak angle 7.16 deg /
   slide ratio 0.8499 at 20 deg, friction-ellipse finite grid / utilization <= 1.002 /
   signs / lateral monotonic loss / mirror symmetry, NaN and zero-load guards, relaxation
   time constants and rate consistency, camber/toe/steer/aligning torque, wheelspin, lockup
   and lateral loss, standstill stability, bit-identical repeatability.
2. `UnrealTour.Drive.TireThermalState` (`TourTireTests.cpp`): grip window/flatness,
   heating from 20 s high slip (85 -> 96 C, 0.708 MJ, wear 0.0014), high-speed cooling and
   bounded plateau (137.6 C at 100 m/s, T750 vs T800 < 0.25 K), wear accumulation/grip loss
   and reset, cold graining and warm recovery, heat-cycle count per cold -> hot crossing,
   surface friction ordering/rolling resistance/wetness.
3. `UnrealTour.Drive.Braking` (`TourBrakeTests.cpp`): production caps, monotonic pedal
   curve and pad bite, bias/front share (.62/.70), pressure attack/release exact exponential
   and 30-240 Hz rate independence, fade curve and thermal rate independence, friction caps
   vs production, ABS feed-forward/fallback/low-speed/off, handbrake rear-only, ESC bounds,
   regen blending/energy/Ultra regen limits, ten-stop fade +10.34 % distance and cooldown.
4. `UnrealTour.Drive.TireBrakeSim` (`TourTireBrakeSimTests.cpp`): calibrated 100-0/200-0
   envelope for compatibility and TireV2, ABS vs lockup, surface braking distances,
   steady-state cornering mirror/grip, combined braking-in-corner trade-off, handbrake rear
   lock, low-speed stability and launch, bit-identical repeatability, 30-240 Hz brake/corner
   spread, single-stop thermal warm-up without fade.
5. `UnrealTour.Drive.TireBrakeBench` (`TourTireBrakeBench.cpp`): production vs compat vs
   TireV2 metrics, combined corner study, rate/surface/fade sweeps, performance timing, CSV
   benchmark and per-wheel telemetry sample export, regression assertions.

All five new tests pass in targeted runs, and the full `Check.cmd` run (existing automation
suite + new tests + Smoke/Probe/LapTest/AutoDrive) is recorded in the final validation
section below. Existing tests were not modified or weakened.

### Validation log (final run)

- `Build.cmd`: exit 0 (Win64 Development Editor, `UnrealTourEditor`).
- `Check.cmd`: exit 0. `Saved/Logs/Automated.log` contains 20 completed automation tests,
  **20 Success / 0 Fail** (15 pre-existing + 5 new). The 11 paths checked explicitly by
  `Check.cmd` all report `Test Completed. Result={Success}`:
  `Audio.Bench`, `Audio.Drive`, `Camera.Look`, `Camera.Response`, `Display.Telemetry`,
  `Drive.GripAndTiming`, `Drive.Manual`, `Drive.ProductionUltra`, `Drive.RacingPlan`,
  `Track.Circuit`, `Vehicle.Geometry`. Existing physics tests `Drive.TireDynamics`,
  `Drive.HandlingDynamics`, `Drive.SuspensionModel` and `Drive.FrameRateStability` also
  report Success, plus the five new tests `Drive.TireModelV2`, `Drive.TireThermalState`,
  `Drive.Braking`, `Drive.TireBrakeSim` and `Drive.TireBrakeBench`.
- `Smoke`: `TOUR SMOKE PASS contacts=4 ... speed=0.05`.
- `Probe`: `TOUR PROBE PASS ticks=1261 maxKph=157.150 brakeXM=75.020 contactLoss=0`.
- `LapTest`: `TOUR LAP PASS time=261.262 s maxError=0.916 m contactLoss=0`.
- `AutoDrive` (2 laps at 60 Hz): `TOUR AI PASS laps=2 time=290.033 s`
  (lap 1 145.136 s, lap 2 144.893 s, contactLoss=0).
- No production shared file changed, so existing manual/AutoDrive/track physics runs on the
  original code path are unaffected by this branch's additions.

## 6. Performance

Measured inside `UnrealTour.Drive.TireBrakeBench` on the development machine (single
thread, editor build, 4-wheel 120 Hz step):
- `TourTire::EvaluateStateful` (one stateful tire evaluation including relaxation,
  thermal/wear update): ~0.125 microseconds/call.
- `TourBrakes::Step` (four wheels, thermal + ABS + regen): ~0.096 microseconds/call.
- Full `TourTireBrakeSim::StepSim` at 120 Hz (4 wheels, 8 intervals, suspension/ARB/aero,
  wheel dynamics, ABS, tire state): ~0.011 ms per outer physics step.
- Existing production `TourContact::Solve` at 120 Hz: ~0.0019 ms per outer step.

The v2 path is roughly 6x the cost of the current quasi-static contact solve but remains
well under 0.02 ms per 120 Hz frame on one core (about 0.1% of a 16.7 ms frame), so a
5,000 Hz inner loop or multiple cars remain affordable. Timings are hardware-dependent and
printed as `TOUR TIREBRAKE PERF` for comparison.

## 7. How the lead should integrate

The modules are merge-friendly new files. Recommended wiring into the lead's Stage 1/2/5
contact path:

1. **Tire compatibility (zero-behaviour-change first).** Keep existing `TourUltra::Grip`,
   `SlipShape`, `LongitudinalLimit`, `CombinedForces` as wrappers or delegate them to
   `TourTire::GripAtLoad`, `SlipShape`, `LongitudinalLimit`, `CombinedForcesRequest` with
   `ProductionCompatParams()`; identity is verified to < 1e-6 N in `TireModelV2`.
2. **State plumbing.** Add to the persistent vehicle physics state (plan Stage 1/2):
   `TourTire::FTireState Tire[4];`, `TourTire::FWheelDynamicsState Wheel[4];`,
   `TourBrakes::FBrakeState Brakes;`, plus config flags/modes. Call
   `TourTire::InitState`/`InitWheelState` and `TourBrakes::ResetState` on spawn/reset.
3. **Contact loop (`TourContact::Solve` / `TourContactSim`).** At 120 Hz with 8 intervals,
   use the existing `H = Dt/N` (or cap at `1/960 s`):
   - Map `FContact` to `TourTire::FInputs` (`LoadN`, `SpeedMps`, `SlipAngleRad`,
     `Surface = Asphalt ? DryAsphalt : Grass`, optional `Wetness`/`Kerb`).
   - Build one `TourBrakes::FBrakeInput` for all four wheels per interval with
     `WheelSlipRatio[I]` measured from `Wheel[I].Omega` and `U`, `WheelSpeedMps[I] =
     Omega*Radius`, `TireLongitudinalCapacityN[I]` from the tire steady/prelim output
     (`GripN * LongitudinalLimit(-slipAngle/PeakSlipAngle)`), and `AvailableRegenTorqueNm[I]`
     from the existing `FBattery`/motor regen limit (never more than
     `BrakeOut.TorqueNm[I] + Regen` capacity). Call `TourBrakes::Step` **once per interval**
     (not per wheel).
   - Call `TourTire::StepWheel(Wheel[I], InertiaKgM2, Radius, Inputs, DriveTorqueNm,
     Brakes.Output.TorqueNm[I] + Brakes.Output.RegenTorqueNm[I], Params, Mode, H)` and use
     `Fx + RollingResistanceN` (clamped inside `GripN`) and `Fy` for the contact force.
     For a quasi-static first step, `TourTire::EvaluateStateful` with the relaxed slip state
     gives the same force law and thermal/relaxation without wheel spin.
   - The simulation harness `TourTireBrakeSim.cpp` is a working reference for this loop
     (suspension/ARB/aero/force application copied from `TourContact::Solve`).
4. **Braking integration.** `FBrakeSpec::ProductionCompat()` reproduces the old caps for
   rollback; the default v2 spec adds pad bite, release lag, fade, ABS and regen blending.
   Expose controls from `FControls` (`Brake`, optional `Handbrake`), map per-wheel ESC deltas
   from Stage 7, and append telemetry columns from `FWheelTelemetry`/`FBrakeOutput`:
   `slip_ratio_meas`, `slip_angle_deg`, `tire_temp_C`, `tire_wear_pct`, `mu_scale`,
   `align_torque_Nm`, `brake_disc_C`, `brake_fade`, `abs_active`, `abs_scale`, `handbrake`.
5. **Rollback flags.** Because production shared files are untouched, the lead can stage
   integration: compatibility profile (identical forces/times), then enable relaxation,
   thermal, wheel dynamics and friction-ellipse/ABS behind config flags or command-line
   switches (e.g. `-TourTireCompat=1`, `-TourTireTransient=0`, `-TourTireThermal=0`,
   `-TourBrakeCompat=1`) and compare using `TourTireBrakeSim` / `TireBrakeBench`.
6. **Expected envelope/re-tuning notes.** On the harness, TireV2 with default ABS/thermal/
   friction ellipse lands at 32.30 m / 125.33 m for 100-0 / 200-0 (within the calibrated
   tolerance). Steady cornering lateral g is about 1.5 % lower than compatibility at 2-3 deg
   steering because `FrictionEllipse` uses `tan(alpha)` normalization and includes
   relaxation; if the lead wants exact baseline handling before tuning, start with
   `LateralPriority` and enable `FrictionEllipse` deliberately. AutoDrive/manual/track heat
   and lap calibration remain to be validated on the integrated branch.

## 8. Tuning knobs and limitations

### Tuning knobs

- **Tire model (`TourTire::FParams`)**: `DryMu`, `LoadRefN/LoadSlope/LoadClamp*`,
  `PeakSlipRatio/PeakSlipAngle/SlideGrip/SlideWidth`, surface `SurfaceMu/SurfaceRolling/
  SurfaceRelaxScale` tables, `RelaxLongM/RelaxLatM/LowSpeedFloorMps/SlipSpeedFloorMps`,
  `CamberStiffness/CamberRefRad/CamberGripLoss/PneumaticTrailM`, thermal window/cold/hot
  temperatures and grip factors, `TreadHeatCapacityJPerK/CarcassHeatCapacityJPerK`,
  `HeatFraction/CarcassHeatFraction`, cooling rates, wear/graining/heat-cycle rates,
  pressure constants.
- **Wheel dynamics**: `InertiaKgM2` (per corner, 1.2 default), radius, drive/brake torque
  split; `StepWheel` substep bound is `1/960 s`.
- **Brakes (`TourBrakes::FBrakeSpec`)**: `MaxTorqueFrontNm/MaxTorqueRearNm`, `FrontBias`,
  `PedalExponent`, `PressureAttackTau/PressureReleaseTau`, disc heat capacity/fraction,
  cooling, `FadeStartC/FadeEndC/MinFade`, `AbsTargetSlip/AbsSlipLow/AbsSlipHigh/
  AbsFeedForwardFraction/AbsFeedbackGain/AbsApplyRatePerSec/AbsReleaseRatePerSec/
  AbsMinScale/AbsMinSpeedMps`, `HandbrakeTorqueRearNm`, `MaxEscDeltaNm`,
  `RegenMinSpeedMps/RadiusM`.
- **Harness**: `FSimConfig` drive torque caps, wheel inertia, speed-hold gains, surface/
  wetness/camber/toe, regen/ESC inputs, per-wheel rates.
- **Benchmark/tuning workflow**: `UnrealTour.Drive.TireBrakeBench` writes
  `Saved/TireBrake/benchmark.csv` and `telemetry_sample.csv`; run
  `python Tools/TireBrakeBench.py` (or `--json`) to summarize and check telemetry
  finiteness. `Saved/TireBrake/telemetry_sample.csv` is a 100-0 TireV2 stop at 120 Hz with
  all per-wheel tire/brake telemetry columns.

### Known limitations / simplifications

- Tire thermal/wear/graining is a documented simplified state: two thermal nodes, lumped
  wear fraction, cold graining and heat cycles, not a full viscoelastic tread compound or
  tread-depth/compound map; pressure is ideal-gas-derived with a mild grip penalty.
- Surface friction is a five-entry table plus wetness blend; no standing-water
  hydroplaning curve, camber/slope-dependent friction or temperature-dependent surface mu.
- Aligning torque is pneumatic trail times lateral force; no separate residual torque,
  caster trail or steering/FFB channel (Stage 8 consumes it later).
- Combined slip is a normalized slip-vector friction ellipse with the calibrated slip-shape
  curve; no full Pacejka Magic Formula coefficient set or brush contact-patch model, though
  `CombinedForcesRequest` preserves the production force-request path.
- ABS uses tire-capacity feed-forward when supplied and proportional slip feedback; if the
  caller omits `TireLongitudinalCapacityN`, the fallback rate controller can lock or oscillate
  at coarse caller rates because it does not know tire grip. The full vehicle harness always
  supplies capacity and runs wheel/tire substeps at `<= 1/960 s`.
- Brake thermal state is a single lumped disc per corner (no separate pad/caliper node or
  handbrake drum model); fade is a linear function of disc temperature between thresholds.
- Production integration (`TourContact`, `TourMode`, telemetry files, auto-drive laps) is
  intentionally not modified on this branch to avoid conflicts with parallel tracks. The
  full-track/lap/heat-cycle and manual-driving behavior therefore remains on the current
  production model until the lead wires the harness loop/flags above and recalibrates.

## 9. Reproduce

```powershell
cmd /c Build.cmd
# Targeted new tests:
& "$env:UE_ROOT\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "$PWD\UnrealTour.uproject" `
  -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  "-ExecCmds=Automation RunTests UnrealTour.Drive.TireModelV2+UnrealTour.Drive.TireThermalState+UnrealTour.Drive.TireBrakeSim+UnrealTour.Drive.Braking+UnrealTour.Drive.TireBrakeBench;Quit" `
  "-TestExit=Automation Test Queue Empty" "-abslog=$PWD\Saved\Logs\TireBrakeTests.log"
# Full project validation (existing editor tests, new tests, smoke/probe/lap/AutoDrive):
cmd /c Check.cmd
# Benchmark/telemetry summary (standard-library Python 3):
python Tools\TireBrakeBench.py
```
