# Braking overhaul calibration guide

Status: companion to [BrakingOverhaulPlan.md](BrakingOverhaulPlan.md),
[BrakingResults.md](BrakingResults.md) and [BrakingCalibration.json](BrakingCalibration.json).
This guide explains every active-default calibration knob, the equations behind it, measured
sensitivities, and safe retuning recipes for owners and future physics work.

## 1. Where the defaults live

| Area | Source of truth | Reset hook | Compat rollback |
|---|---|---|---|
| Active package flags / defaults | `FVehicleState::Reset()` in `UltraDrive.h` | `Reset()` on spawn and `ReturnToGrid` | `ResetCompat()` restores the pre-overhaul profile |
| Compound / launch envelope | `TourBrakeGrip::RaceSlickGT3()`, `FLaunchEnvelopeSpec::Default()` | applied to `Params` and `LaunchEnvelope` | `RoadPS4S()`, `LaunchEnvelope.bEnabled=false` |
| Brake hardware | `TourBrakeHardware::FPackageSpec::GT3RaceSprint()` | stored in `BrakeControllerConfig.Hardware` | `ProductionCompat` brakes (4,500/2,500 Nm) |
| Thermal tuning | `TourBrakeThermal::FTuning::GT3Sprint()` | per-corner in `FControllerState.Thermal[4]` | `bEnableThermal=false` in compat |
| Controller (pedal/ABS/EBD/regen) | `TourBrakeController::FControllerConfig::GT3Race()` | stored in `BrakeControllerConfig` | `FControllerConfig::Compat()` |
| Active braking aero | `TourBrakeAero::FActiveAeroSpec::GT3Race()` | stored in `AeroBrakeSpec` / `AeroBrakeState` | `FActiveAeroSpec::Baseline()` |
| Regen | `TourBrakeDrivetrain::FRegenSpec::Production()` | stored in `RegenSpec` / `RegenState` | same spec, controller blend disabled |
| Surface / debris / flat-spot | `TourBrakeSurface::Lookup()` table, `BrakeSurfaceState` | stepped in `TourUltra::Step` | `bBrakeSurfaceActive=false` |
| Planner / AutoDrive envelope | `TourBrakePlanner::FBrakeEnvelope::GT3Race()` | `FVehicleEnvelope::UseUltra`, `FBrakeCue::Update` | planner not used by compat physics |
| Modes / setups | `TourBrakeModes::FSetupProfile::{Road,GT3Race,GT3Endurance,Wet}()` | `-TourBrakeMode=<mode>` in `TourMode.cpp` | `-TourPhysicsCompat` |

Every state is POD/SI and reset deterministically. No calibration value lives in a hidden global:
change the preset function or pass a modified struct in tests/benchmarks.

## 2. Governing equations

### 2.1 Stop requirement

A stop between speeds `v0` and `v1` over distance `d` requires average net deceleration
`a = (v0² − v1²) / (2 d)`. For 300→100 km/h:

```
Δ(v²) = 83.333² − 27.778² = 6172.84 m²/s²
d = 200 m  -> 15.432 m/s² = 1.573 g
d = 190 m  -> 16.244 m/s² = 1.656 g
d = 185 m  -> 16.683 m/s² = 1.701 g
```

Net deceleration sums tire force (front + rear, load-sensitive, friction-limited), aerodynamic
drag, rolling resistance and gradient:

```
a_net = [ min(Nf·μf, Tfront/R)·cos(δ) + min(Nr·μr, Trear/R) + ρ/2·(CdA + ΔCdA_brake·D)·v²
          + Crr·(W + ρ/2·(ClA + ΔClA_brake·D)·v²) + W·sin(gradient) ] / m
```

with `μi = μ_surface · load_sensitivity(Ni/2) · debris · flatspot · thermal`, wheel loads from
static distribution + downforce distribution + weight transfer `m·a·h/L`, and `D ∈ [0,1]` the active
aero deploy.

### 2.2 Current values and why

| Parameter | Value | Contribution to 300→100 |
|---|---:|---|
| Tire dry μ | 1.44 (road 1.22) | +18 % tire force; main enabler |
| Load ref / slope | 6,600 N / 0.06 (road 6,000 / 0.08) | keeps front axle grip under 9–10 kN load |
| Base aero | CdA 0.72 / ClA 0.48 | unchanged for top speed / 0–400 m |
| Braking aero | ΔClA 0.95 / ΔCdA 0.10, 44 % front | +4.04 kN downforce and +0.43 kN drag at 300 km/h, +0.07–0.10 g high-speed average |
| Brake torque | 7,286.6 / 3,621.5 Nm per wheel at full pedal (66.55 % front) | 2.62 g torque capacity vs 1.67 g baseline; front tire demand at 1.65 g is ~26 kN vs 25.7 kN old front capacity |
| Launch envelope | road-envelope cap with TractionGain 1.02, drive slip on road grip | preserves 0–100/0–200/0–400 and top speed while braking uses race grip |

Measured sensitivity (harness, 120 Hz, full pedal, 300→100 m / average g):

| Change | 300→100 m | Δ vs current 188.1 m |
|---|---:|---:|
| Current default | 188.1 | — |
| Dry μ 1.44 → 1.40 (estimated with `EstimatedStopDistanceM`) | ~193 | +5 m |
| Dry μ 1.44 → 1.48 | ~183 | −5 m |
| ΔClA 0.95 → 1.20 (estimated) | ~180 | −8 m |
| ΔClA 0.95 → 0.00 (no active aero) | ~213 | +25 m |
| Base ClA 0.48 → 0.48 (unchanged) | — | keeps top speed 361.8 km/h |
| Front torque 7.4 → 5.0 kNm (front-limited) | ~205–215 | front torque becomes limiting |

The measured active cut at 120 Hz is 186.02 m (gameplay straight, 1.691 g) and 188.07 m (harness,
1.673 g); both meet the ≤200 m gate with 12–14 m margin. Do not reduce μ or ΔClA below roughly 1.41
and 0.80 without re-checking 300→100 ≤ 200 m and AutoDrive corner safety.

## 3. Knob reference

### 3.1 Tire compound and launch envelope (`TourBrakeGrip`)

| Knob | Default | Safe range | Effect / notes |
|---|---:|---|---|
| `FCompoundSpec::DryMu` | 1.44 | 1.35–1.52 | +0.01 μ ≈ −1 m on 300→100; raising above 1.5 changes cornering balance and AutoDrive planner |
| `WetMu/KerbMu/GrassMu/GravelMu` | scaled 0.92/1.08/0.50/0.60 | keep ordering | ratios preserved relative to road table; used by surface layer |
| `LoadRefN` / `LoadSlope` | 6,600 / 0.06 | 6,000–7,000 / 0.04–0.08 | lower slope = flatter grip under load transfer; too low over-grips rear axle |
| `PeakSlipRatio` | 0.10 | 0.08–0.12 | shared with ABS target; keep ABS target ≤ peak |
| `FLaunchEnvelopeSpec::TractionGain` | 1.02 | 0.98–1.06 | forward drive cap multiplier; 1.00 gives 400 m ≈ 9.261 s, 1.04 gives ≈ 9.247 s |
| `bEnabled` | true | — | off for road profile/compat |
| Throttle blend in `UltraDrive.cpp` | SmoothStep 0.25–0.85 | — | cap applies to high-power launches only; light partial throttle stays direct |

Launch cap logic in `UltraDrive::Step`:

```
FullDriveForce = FullDriveN(Speed, LimitW)
OldTraction    = Σ GripAtLoad(Load_i, 1.22, 6000, 0.08) * GripScale_i
EnvScale       = clamp(OldTraction * TractionGain / FullDriveForce, 0.15, 1.0)
Demand        *= lerp(1, EnvScale, SmoothStep(0.25, 0.85, Gas))
```

Drive slip/compliance uses `DriveGripN` (road-envelope grip) so the motor rpm/top-speed contract
also matches the pre-overhaul capture; braking and cornering use `W.GripN` (race compound).

### 3.2 Brake hardware (`TourBrakeHardware`)

| Knob | Default | Effect |
|---|---:|---|
| Front disc | 410 mm OD, 170 mm ID, 44 mm, ρ 2,300, cp 1,400, ε 0.90 | 11.06 kg, 15.49 kJ/K bulk+face capacity; surface share 22 % |
| Rear disc | 390 mm OD, 160 mm ID, 40 mm | slightly lower cooling/thermal mass, 64 % of front torque |
| Front pad | μ_opt 0.60, optimal 55–520 °C, fade 560→780 °C, min 0.45 | cold factor 0.99; race pad fade is the first fade to appear |
| Rear pad | μ_opt 0.58, same temperature curve | biased lower to keep front torque share 66.6 % |
| Front caliper | 6 × 24 mm, radius 0.15375 m, efficiency 0.97 | full torque 7,287 Nm at 150 bar |
| Rear caliper | 4 × 24 mm, radius 0.14625 m | 3,622 Nm at 123 bar (rear line factor 0.82) |
| Master cylinder | max 150 bar, dead travel 0.035, exponent 0.94 | pedal → line pressure; BBW boost implied by direct pressure map |
| RearLinePressureFactor | 0.82 | proportioning valve; lower = more front bias, less rear lock margin |
| EBD share limits | 0.55–0.76 | dynamic front share bounded by controller; actual share follows front tire capacity |
| Fluid | onset 290 °C, dry boil 340 °C, min scale 0.22 | racing fluid; road package onset 150/dry 230/min 0.28 |
| Handbrake / ESC | 4,200 Nm rear / 2,500 Nm | rear-only handbrake; ESC delta bounded per wheel |

Changing caliper pistons scales torque as `N_pistons × d²`, disc radius scales torque linearly, pad
μ scales torque linearly. Check `FrontTorqueShare()` stays near 0.65–0.68 and `TotalFullPedalTorque`
stays ≥ 2.5 g equivalent (≥ 20.5 kN·m total).

### 3.3 Thermal/fade (`TourBrakeThermal`)

| Knob | Default | Effect |
|---|---:|---|
| `SurfaceMassShare` | 0.22 | surface node capacity = 22 % of disc; higher = lower surface spikes, slower pad heat |
| `SurfaceToBulkWPerK` | 3,000 | surface→bulk conduction; higher lowers surface/bulk lag |
| `PadToBulkWPerK` | 350 | pad→disc conduction; keeps pad near disc bulk during stops |
| `PadToCaliperWPerK` | 14 | low value insulates caliper/fluid (real shims/insulation) |
| `CaliperToFluidWPerK` | 75 | fluid heating rate; raising it raises fluid boil risk on long stints |
| `FluidToAirWPerK` | 3 | slow fluid cooling; 180 s cooldown still drops fluid to near ambient |
| `DiscToAirBase` / `SpeedCoef` | 12 W/K / 1.90 W/K per √(m/s) | convection at 40 m/s ≈ 24 W/K per corner × duct ≈ 30 W/K |
| Radiation | ε 0.90, area 0.52 m² | 23.6 kW at 700 °C surface; dominant above ~550 °C |
| `PadFadeStartC` / `EndC` / `MinFade` | 560 / 780 °C / 0.45 | controls fade onset; hardware pad spec must match these |
| `DiscFadeStartC` | 800 °C (hardware curve 800–980 °C) | surface glazing/oxidation fade |
| `FluidWarnC` | 220 °C (warning), boil onset 290 °C | HUD/audio warning threshold |

Thermal substeps are fixed to ≤ 1/240 s, so changing outer Hz never changes results. Cooling
scales with `DuctAirflowFactor(speed, 1) × coolingScale` (debris or surface).

### 3.4 Pedal, ABS, EBD, regen (`TourBrakeController` / `TourBrakeDrivetrain`)

| Knob | Default | Effect |
|---|---:|---|
| `KeyboardAttackPerS` / `ReleasePerS` | 9 / 14 | 0→90 % in 0.108 s; release faster; progressive keyboard feel |
| `AnalogDeadzone` / `AnalogExponent` | 0.04 / 1.0 | gamepad trigger curve; use 1.35 for a softer tip-in |
| `bBrakeAssist` / threshold / target | true / 0.72 / 1.0 | emergency full-pedal boost on rapid press or raw ≥ 0.72 |
| `Abs.TargetSlip` | 0.10 | equals tire peak; lowering to 0.095 costs ~1–2 m on 300→100; raising above 0.105 risks oscillations |
| `LowSlip` / `HighSlip` | 0.088 / 0.135 | ABS active window/cycle detection hysteresis |
| `ApplyRatePerS` / `ReleaseRatePerS` | 5 / 35 | pressure build vs dump; release must stay much faster than apply for stability |
| `FeedbackGain` | 10 | slip error → torque modulation; higher increases cycling frequency, lower weakens slip tracking |
| `HighSpeedSlipReduction` | 0.008 by 90 m/s | careful high-speed ABS stability |
| `LateralSlipPenalty` | 0.25 | lowers target slip under high lateral utilization (trail braking) |
| `MinSpeedMps` | 2.0 | ABS hands back full torque below walking speed |
| `Ebd.BaseFrontShare` / limits / slew | 0.668 / 0.55–0.76 / 8 s⁻¹ | dynamic balance trimmed to tire capacity share |
| Regen `PeakRegenW` / `PeakRegenG` | 400 kW / 0.6 g | production energy caps (must match `FSpec` for `TestUltra.py`) |
| Regen handoff | 0→1.4 m/s | smooth regen→friction handoff at rest |
| Battery thermal proxy | ambient 35, derate 45–60 °C, min 0.25 | slow pack heat from 2 % of regen power; never truncates short stops |

### 3.5 Active braking aero (`TourBrakeAero`)

| Knob | Default | Effect |
|---|---:|---|
| `BaseClA` / `BaseCdA` | 0.48 / 0.72 | must equal GT production curves; changing breaks top speed / 400 m calibration |
| `BrakeDeltaClA` / `BrakeDeltaCdA` | 0.95 / 0.10 | +0.95 ClA ≈ −10 to −14 m on 300→100; +0.10 CdA adds 0.43 kN drag at 300 km/h |
| `BrakeFrontShare` | 0.44 | front downforce share under braking (base 0.40); 0.46 gives more dive stability / less rear grip |
| `PedalThreshold` / `MinSpeed` | 0.06 / 6 m/s | deploy gating; 0.06 deploys even for light braking above 6 m/s |
| `AttackTauS` / `ReleaseTauS` | 0.12 / 0.18 | actuator lag; at 300→100 deploy reaches ~0.4 by 300 km/h and 1.0 by ~250 km/h |
| Speed blend | 8→28 m/s | avoids downforce/drag discontinuity at low speed |

### 3.6 Planner / AutoDrive envelope (`TourBrakePlanner`)

| Knob | Default | Effect |
|---|---:|---|
| `BrakeUse` | 0.92 | scales tire braking force in planner decel; 0.95 raises AI corner-entry aggression, known safe at 0.95 for the race envelope? Current planner uses 0.92 in `DecelAtSpeed` and AutoDrive `UpdateSpeeds` uses 0.95 for the speed profile |
| `LateralUse` | 0.88 | corner speed `sqrt(0.88·μ_eff·g·R)`; 0.90 is faster, reduces clearance |
| `DownforceUse` | 0.85 | accounts for dynamic pitch/ride-height uncertainty |
| `ReactionTimeS` | 0.60 | reaction distance for brake points and manual cue |
| `BrakeTorqueFront/RearNm` | 7,300 / 3,660 | matches hardware preset; planner decel is torque-capped if lowered |
| `WheelbaseM` / `CgHeightM` | 3.0 / 0.45 | load transfer in planner decel |

Current AutoDrive re-planning uses `Grip = 1.44·GripScale` for corners, `DriveGrip = 1.22·GripScale`
for forward traction, `BrakeForce = Mass·DecelAtSpeed(80 m/s)`, `BrakeUse=0.95`, `LateralUse=0.88`
(see `FVehicleEnvelope::UseUltra` and `FRacingDriver::UpdateSpeeds`). It produced 138.507 / 137.965 s
laps with ≥ 0.878 m clearance and zero contact loss.

## 4. Measured sensitivity and budget

| Target | Current | Constraint / how to move |
|---|---|---|
| 300→100 ≤ 200 m | 186.0 m gameplay / 188.1 m harness | raise μ, ΔClA, or front torque; each +0.02 μ ≈ −2 m |
| 300→0 ≤ 235 m | 212.9 m | follows 300→100 |
| 100→0 23–30 m | 26.9–27.7 m | low-speed grip + downforce; ΔClA has small effect at 100 km/h |
| 0–100 2.388 ±0.03 s | 2.382 s | adjust `FLaunchEnvelopeSpec::TractionGain` ±0.02 changes 0–100 by ∓0.005 s and 400 m by ∓0.007 s |
| 400 m 9.245 ±0.02 s | 9.249–9.258 s | same; or `LaunchEnvelope::LowSpeedScale`/throttle blend |
| Peak 361.8 ±1.0 km/h | 361.837 km/h | keep base CdA 0.72 and `DriveGripN` road-envelope slip; do not change `BaseClA`/`BaseCdA` |
| Single stop fade ≥0.98 | 0.998 | keep pad/disc near ambient; do not lower pad fade start below ~450 °C |
| Single stop bulk ≤400 °C | 190 °C | disc thermal mass/cooling; raising μ raises peak slightly |
| ABS cycles ≥5, no lockup | 19 (harness), 111 (straight 120 Hz) | `TargetSlip`, feedback gain and valve rates; `MinSpeedMps` gates low-speed cycling |
| 2-lap AutoDrive clean ≤145 s | 138.0 s, 0.878 m clearance | planner `LateralUse`/`BrakeUse` or `ActiveLateralGripScale` |
| CPU | controller 4w 0.83 µs, solver p99 ≤ 750 µs | thermal substeps/step count; keep thermal ≤ 1/240 s |
| Rate spread ≤3 % | 0.12 % straight / 0.43 % harness | fixed inner substep; avoid explicit Euler without limits |

## 5. Retuning recipes

### 5.1 Make 300→100 shorter/longer by 10 m

1. Prefer `FCompoundSpec::DryMu` for a uniform change (braking + cornering) and update planner
   (it reads a static `FBrakeEnvelope::GT3Race()`): change `FBrakeEnvelope::Mu` to match, then
   re-run `UnrealTour.Drive.BrakePlanner` and `BrakeStopSuite`.
2. Or change `FActiveAeroSpec::BrakeDeltaClA` by ∓0.20 m² (braking-only, preserves cornering balance
   and top speed since deploy=0 off-brake); update `FBrakeEnvelope::BrakeDeltaClA` to match.
3. Re-run `BrakeOwnerCheck.ps1` and confirm 300→100, 300→0, 200→0, 100→0, rate spread, and AutoDrive
   clearance. Never change `BaseClA`/`BaseCdA` to fix braking: that breaks top speed and 400 m.

### 5.2 Restore 0–400 m / top speed exactly

1. Keep full-throttle `Gas=1` (throttle blend = 1) so the launch cap applies.
2. Adjust `FLaunchEnvelopeSpec::TractionGain` in small steps: lowering by 0.01 slows 0–100 by ~0.003 s
   and 400 m by ~0.004 s; trap speed moves ~0.05 km/h.
3. If top speed drifts, verify `DriveGripN` still uses the road envelope in `UltraDrive.cpp`
   (`Compliance[I]` uses `DriveGripN`), `BaseCdA` is 0.72, and `TourBrakeAero` does not deploy when
   `Brake == 0` (deploy target 0, state decays to 0).

### 5.3 Tune ABS feel

- Harsh/cyclic pedal: lower `FeedbackGain` (10 → 6) and/or lower `Abs.TargetSlip` (0.10 → 0.095);
  raise `ApplyRatePerS` slightly only if braking distance remains ≤200 m.
- Too much free travel / dead pedal: lower `AnalogDeadzone` (0.04 → 0.02) and/or
  `Master.PedalDeadTravel` (0.035 → 0.02); check STOP distance and `BrakeController` ramp tests.
- Keyboard feels too binary: lower `KeyboardAttackPerS` (9 → 6) for a slower ramp; check
  `BrakeController` 0→90 % time in the 0.10–0.16 s band.

### 5.4 Tune fade/endurance

- Single stop should stay fade-free: keep peak pad well below `PadFadeStartC`. If a stronger
  braking package pushes pad past ~450 °C in one stop, raise `PadFadeStartC`/`EndC` together (e.g.
  620/860 °C) and `MinFade` 0.50.
- AutoDrive stints: if lap 2 fluid or pad warnings are undesirable, lower `CaliperToFluidWPerK`
  (75 → 55), raise `FluidWarnC`/boil onset only if fluid spec (SRF wet 270 / dry 320 °C) allows, or
  increase `DiscToAirSpeedWPerKPerMps` (1.9 → 2.2). Re-run `BrakeStopSuite` `fade`/`fade300` gates.
- Repeated 300→100 stops: temperature accumulation is set by disc capacity and cooldown; do not
  make cooling infinite or fade disappears and the test loses meaning. Keep 180 s cooldown recovery
  above 0.98 fade.

### 5.5 Tune AutoDrive / manual braking

- AutoDrive lap time is governed by `FVehicleEnvelope::UseUltra` (`Grip=1.44*GripScale`,
  `BrakeForce` from planner) and `FRacingDriver::UpdateSpeeds` (`LateralUse=0.88`, `BrakeUse=0.95`).
  Raising `LateralUse` to 0.90 nets ~1 s per lap but reduces clearance; always run
  `TestRacingDriver.py` and require `min gap > 0.7 m` and zero contact loss.
- Manual cue `FBrakeCue` uses conservative `LateralUse=0.56`, `BrakeUse=0.62`, `Reaction=0.6`,
  no aero; `TestManual.py` advice checks warning 0.47–0.7 s before braking and entry speed within
  target +3 km/h. Do not make the cue less conservative without re-running those gates.
- The scripted `late` manual crash applies steering lock at 255 m (instead of the pre-overhaul
  225 m) because the GT3-grip car turns tighter at Abbey; `TestManual.py` gates are unchanged.

## 6. Validation workflow for any calibration change

```powershell
cmd /c Build.cmd
pwsh -File Tools\BrakeOwnerCheck.ps1 -SkipBuild
# or targeted:
$ue='C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.Brake;Quit" -TestExit="Automation Test Queue Empty" `
  -abslog="$PWD\Saved\BrakeOverhaul\brake-tests.log"
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot Saved\BrakeOverhaul\final\ground
pwsh -File Tools\ManualTrials.ps1 -Batch 14
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe' Tools\TestManual.py 14
```

Required artifacts after a change: `Saved/BrakeOverhaul/final/check.log`, `measure.log`,
`straight{30,60,120,240}/`, `straight120-compat/`, `physicsbench.log`, `testultra*.log`,
`brake-analysis-*.json`, `race60/`, `ground-check.log`, `Saved/BrakeOverhaul/brake_bench.csv`,
`manual-trials-final.log`, `manual-validation-final.log`, and updated `Docs/BrakingCalibration.json`
and `Docs/BrakingResults.md`.

## 7. Failure triage

| Symptom | Likely knob / cause | First check |
|---|---|---|
| 300→100 > 200 m | μ, ΔClA, front torque, or ABS target too low | `BrakeAnalysis` slices: if `fl_fx_N` ≈ `fl_grip_N` on all wheels → grip/aero; if front brake torque < capacity → hardware/bias/EBD |
| 300→0 fades | `FadeStartC` too low or disc capacity too low | peak pad/bulk from bench; keep single-stop fade ≥0.98 |
| 0–100/400 m changed | launch cap disabled or `TractionGain` too high; base CdA changed | straight capture `to100/time400/trap` vs `Docs/PhysicsBaseline.json`; check `DriveGripN` compliance |
| Top speed changed | active aero deploys while coasting, or base CdA changed | straight capture `aero_brake_deploy` max outside braking must be 0; `drag` at 300 km/h must be 3,062.5 N |
| AutoDrive off-track | planner grip/brake use too high or corner clearance below 0.7 m | `TestRacingDriver.py` min gap; lower `LateralUse`/`BrakeUse` |
| Manual advice timing fails | cue too aggressive or reaction too short | `TestManual.py 14`; cue uses planner with 0.56/0.62/0.6 |
| Wet/grass stop wrong | surface table or `CoolingScale`/debris state | `Drive.BrakeSurface` and `BrakeStopSuite` section 8 |
| Ground check fails on kerb run | drive trajectory changed at light throttle | `Drive.BrakeHardware`/straight; keep launch cap throttle blend so light throttle matches legacy |
| Regen/SOC identity fails | `AvailableRegenForceN` diverged from `FSpec` limits | `TestUltra.py` battery identity; `Drive.BrakeDrivetrain` |
