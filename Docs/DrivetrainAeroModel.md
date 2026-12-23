# Drivetrain, Differential, Gearbox, Regen and Aerodynamics model

Branch `orca/physics-drivetrain-aero` (worktree `C:\Users\suun\orca\workspaces\UnrealTour\physics-drivetrain-aero`, based on local `main` at `5f11717`). This is parallel track C of the ten-stage physics overhaul: Stages 3 (drivetrain/differential/gearbox/shift/regen/traction/launch) and 6 (aerodynamics) plus the drivetrain-owned parts of Stage 7 (TC / launch / torque-vectoring handshake and per-mode presets), implemented as new pure-physics modules with unit tests, an integration rig, a benchmark harness and no production behaviour regression.

**Production impact in one line:** `TourUltra::Step` still owns the calibrated SU7 allocation; the only shared-file edit is `UltraDrive.cpp` delegating `Drag()`/`Downforce()` to the aero module's calibrated `Production()` map, which is numerically identical to the previous scalar formulas. All 15 pre-existing editor tests, Smoke, Probe, LapTest, AutoDrive and the four-rate straight captures match the documented baseline (`Check.cmd -ExistingBuild` exit 0).

## 1. Files and line counts

| File | Lines | Purpose |
|---|---:|---|
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrain.h` | 453 | Drivetrain API: torque curves, gearbox/shift state, differential, battery/energy, TC/launch/assist handshake, mode presets, motor units, per-step input/output/state |
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrain.cpp` | 1176 | Implementations; calibrated SU7 path mirrors `TourUltra::Step` allocation |
| `Source/UnrealTour/Vehicle/Physics/TourAero.h` | 156 | Aero map, state, output, evaluation and lookup table API |
| `Source/UnrealTour/Vehicle/Physics/TourAero.cpp` | 244 | Production and GT road-car maps, ground effect/pitch/roll/yaw/cooling/drafting |
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrainAeroRig.h` | 76 | Deterministic pure-physics straight-line rig + CSV trace API |
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrainAeroRig.cpp` | 424 | Suspension/rigid-body heave-pitch integration mirroring the production straight path |
| `Source/UnrealTour/Vehicle/Physics/TourAeroTests.cpp` | 290 | `UnrealTour.Drive.Aero` |
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrainTests.cpp` | 1166 | `UnrealTour.Drive.Drivetrain`, `Drive.GearboxDifferential`, `Drive.TractionLaunch` |
| `Source/UnrealTour/Vehicle/Physics/TourDrivetrainAeroRigTests.cpp` | 269 | `UnrealTour.Drive.DrivetrainStraightCalibration` (calibration, rates, coast, launch, GT aero, perf) |
| `Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp` | +13/-2 | `Drag`/`Downforce` delegate to `TourAero::FAeroMap::Production()` (bit-identical) |
| `Tools/DrivetrainAeroReport.py` | ~205 | Python 3 telemetry report / capture compare / calibration check |
| `Tools/DrivetrainAeroReport.ps1` | ~215 | PowerShell 7 harness: report, calibration check, before/after capture compare |

Total new physics and test code: **4,254 lines** (source 2,529, tests 1,725), plus ~420 lines of harness tools and this document. No AI, track, tire, brake, suspension, visual, audio or UI files were edited.

## 2. Research basis and citations

Design ideas were taken from public descriptions of current simulators and vehicle-dynamics literature. These sources describe models; none contains UnrealTour data or code, and the calibrated SU7 numbers remain those of `Docs/UltraCalibration.md`.

- **Assetto Corsa Competizione v1.8 dev blog** (Kunos, 2021): mixed-frequency physics up to 400 Hz, rewritten dynamic combined grip, surface/temperature interaction, throttle and launch-control behaviour. Used to justify deterministic fixed-step evaluation, slip-target TC and launch-control state machines separated from tire grip: <https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/>
- **Assetto Corsa physics FAQ** (Kunos): tire temperature/camber/wear and combined-slip behaviour background: <https://www.assettocorsa.net/forum/index.php?faq/physics.4/category>
- **iRacing NTM V7 technical blog** (D. Kaemmer, 2018): physically-based carcass/rubber modelling, first-principles rolling drag and why empirical lookup curves should be reserved for calibrated knobs. Used as the rationale for keeping calibrated curves as an explicit compatibility map and adding physical maps/tables behind config: <https://www.iracing.com/physics-modeling-ntm-v7-info-plus/>
- **rFactor 2 physics/engine guide** (gear files, transmission ratios, differential types: open, viscous LSD, clutch LSD with locking percentages) and the Politecnico di Milano rFactor 2 tyre-model thesis: <https://motorlaps.com/car-physics-rfactor2.php>, <https://www.politesi.polimi.it/bitstream/10589/153184/1/Optimisation%20of%20the%20tyre%20model%20in%20rFactor2%20environment%20for%20AVEHIL%20professional%20simulator.pdf>
- **Automobilista 2 v1.6.9 / v1.7 physics notes**: revised centre of pressure across aero elements, pitch/yaw sensitivity, drafting and differential behaviour; ride-height/ground-effect trade-off (lower is faster until bottoming/stall): <https://steamdb.info/patchnotes/21296703/>, <https://racinggames.gg/article/automobilista-2-v170-adds-free-mclaren-f1-cars-istanbul-park-and-its-big-ai-overhaul-yet>, <https://steamcommunity.com/sharedfiles/filedetails?id=3511705326>
- **Gran Turismo 7 update 1.71 physics notes**: optimized traction-control intervention, slip-ratio control, ABS/cornering-brake behaviour, rolling resistance and surface handling: <https://www.gran-turismo.com/hk/gt7/news/00_3638095.html>
- **RaceRoom / Sector3 ADAC GT Masters manual**: physics-based FFB, tyre models, "Get Real" handling philosophy: <http://www.raceroom.com/wp-content/uploads/2015/05/ADAC_GTM_Experience_2014_User_Manual_STEAM.pdf>
- **Limited-slip differential literature**: clutch LSD preload/ramp/locking-torque working range and torque-sensitive ramps (University of Liège / core.ac.uk): <https://core.ac.uk/download/511992030.pdf>. Sim-racing tuning explanations of ACC GT3 preload/ramps in power/coast: <https://www.simracingnation.com/articles/tuning-gt3-diff-preload-in-assetto-corsa-competizione>, <https://www.simracing.org.uk/smf/index.php?topic=10716.msg194180>
- **Traction control slip-target and proportional torque cut** description (EcuTek documentation surfaced in research): TC aims to hold a small target slip rather than eliminate all slip: <https://ecutek.atlassian.net/wiki/plugins/viewsource/viewpagesrc.action?pageId=1758625801>
- **Aero maps vs attitude**: Racecar Engineering, "Why F1 teams would be lost without aero maps" — downforce as a multi-dimensional function of ride height, roll, yaw and pitch, with ride-height balance shifts: <https://www.racecar-engineering.com/articles/f1/why-f1-teams-would-be-lost-without-aero-maps/>
- **Books**: Pacejka & Besselink, *Magic Formula tyre model with transient properties*, Vehicle System Dynamics 27(S1), 1997 (<https://www.tandfonline.com/doi/abs/10.1080/00423119708969658>); Pacejka, *Tire and Vehicle Dynamics*, 3rd ed., 2012; Milliken & Milliken, *Race Car Vehicle Dynamics*, SAE 1995; Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992; Dixon, *Tires, Suspension and Handling*.
- **SU7 calibration sources** (already documented in `Docs/UltraCalibration.md` and carried unchanged): Autohome SU7 Ultra production test <https://www.autohome.com.cn/drive/202503/1304491.html>; Xiaomi Ultra announcement <https://www.mi.com/uk/discover/article/?id=4361> and clarification <https://www.mi.com/ke/discover/article/?id=5205>. Motor maps, gear reductions, battery burst model and masses are unchanged.

Design principles adopted from these sources: deterministic fixed-step math; calibrated compatibility map exact at the reference point; every new force expressed as a physical quantity with telemetry and an off switch; assists expressed as torque/yaw interventions, not hidden grip multipliers; optional lookup tables for setup data with deterministic interpolation.

## 3. Drivetrain module (`TourDrivetrain`)

### 3.1 Torque curves and motor model

`FTorqueCurve` supports two deterministic sources:

- `FTorqueCurve::FromUltraMotor(Motor)` wraps the calibrated `TourUltra::FrontMotor`/`RearMotor` maps unchanged. `TorqueAt()` delegates directly to `FMotor::TorqueNm()`, so the wrapper is bit-exact (measured max error over 0…MaxRpm+500 every 37 rpm: **0.000e+00 Nm**). Base rpm: front **5,500.4 rpm**, rear **6,391.3 rpm**; stall 500 / 635 Nm; redlines 21,000 / 27,200 rpm; peak 288 + 2×425 = 1,138 kW.
- `FTorqueCurve::FromPoints(points, RpmLimit)` builds a multi-point engine/motor table with monotone cubic Hermite (PCHIP, Fritsch–Carlson) interpolation, clamped endpoints, hard rpm limiter (`TorqueAt(RpmLimit)=0`), sorted/duplicate-cleaned points and computed `PeakW`. The test table (0–7,500 rpm, 450 Nm peak) yields 238.8 kW, base rpm 5,206, max 1-rpm step 0.657 Nm (continuous, no overshoot) and is used by `MakeSingleMotorEV` and `MakeGT6Speed`.

Motor units (`FMotorUnit`) bind a curve to a wheel mask (FL/FR/RL/RR bits), a fixed reduction (`FixedReduction`), and an optional differential for two-wheel units. Gearbox ratio × final drive multiplies every unit's reduction. The SU7 Ultra preset is three units: front unit drives FL|FR through an open differential (`FixedReduction = 7.5`); RL and RR are two independent single-wheel rear units (`FixedReduction = 9.5`).

### 3.2 Drive / coast / regen phases and pedal map

- `Gas = Brake > 0 ? 0 : clamp(Pedal, 0, 1)`; pedal map `Gas * (ThrottleMapMin + (1 - ThrottleMapMin) * Gas)` with `ThrottleMapMin = 0.4` in the calibrated/Off preset (exactly the production `Gas*(.4+.6*Gas)`).
- `EDrivePhase` reports `Coast` (no pedal/brake, no drive), `Drive`, `Regen` (braking with recovered energy) and `Brake` (braking without regen). Rolling resistance `Crr * Load` and aero drag act in every phase.
- Wheel torque requests are exposed both as forces (`DriveForceN`, `BrakeForceN`, `RegenForceN`, `RollingForceN`) and torques (`*TorqueNm` at the wheel) together with resolved friction-ellipse forces (`FxN`, `LateralN`), slip ratio, slip demand, tread speed and capacity. `FDrivetrainOutput` carries per-motor rpm/torque/power, gear, shift cut, launch, TC, diff lock, yaw moment, battery state and energy accounting.

### 3.3 Gearbox, shift cut, engagement and rev-match

`FGearboxConfig` holds forward ratios (empty = single speed 1.0), `FinalDrive`, auto/manual flags, `UpRpm`/`DownRpm` with throttle gates and `MinShiftIntervalSeconds`, `ShiftCutSeconds`, `CutTorqueScale`, `EngageSeconds`/`EngageStartScale` (clunk re-engagement ramp), `RevMatchSeconds`/`RevMatchTorqueNm`/`RevMatchGainNmPerRpm`/`RevMatchTargetRatio`, reverse ratio and `RatioForGear()`.

`StepGearbox()` state machine (called once per step before torque allocation):

1. If a cut has elapsed (`CutRemaining <= 0`), engage the pending gear, reset the interval timer, start the engagement ramp and clear blip state.
2. If no shift is pending, auto shifting is enabled, the minimum interval and engagement have elapsed, request up/down according to rpm hysteresis.
3. `RequestShift()` starts a torque cut of exactly `ShiftCutSeconds` (quantised to the step: 0.10 s = 12 steps at 120 Hz = 0.1000 s measured); during the cut `TorqueScale = CutTorqueScale` (0 = full interrupt). Downshifts schedule a bounded rev-match blip computed from the rpm error to `targetRpm = EngineRpm × ratioTarget/ratioCurrent × RevMatchTargetRatio`, clamped to `RevMatchTorqueNm`; upshifts never blip.
4. After the cut, the engagement ramp rises monotonically from `EngageStartScale` to 1 over `EngageSeconds`.

The gearbox scale multiplies drive torque before motor allocation. Shift decisions use the primary motor-unit rpm computed from driven wheel speed, current gear ratio, final drive and fixed reduction. The SU7 calibration keeps a single ratio (1.0), final drive 1.0, no cuts and no blips, so the production path is untouched.

Measured GT 6-speed test (`MakeGT6Speed`: 3.2/2.1/1.55/1.20/0.97/0.80, final 3.9, 7,300/3,600 rpm, 0.10 s cut, 0.08 s engage, 240 Nm blip cap): **4 upshifts, 3 downshifts, max gear 5, 84 cut steps = 0.700 s, drive force exactly 0 during every cut, max downshift blip 240.0 Nm, 0 upshift blips**; up/down shift speeds match the reference rpm/final-drive schedule within the minimum-interval band (max deviation 0.378 m/s vs allowed 0.875+0.05 m/s).

### 3.4 Differential

`Split(config, state, totalWheelTorque, speedL, speedR, capacityL, capacityR, radius, yawRequest, halfTrack)` returns per-wheel torques, transferred locking torque and yaw moment.

| Mode | Rule |
|---|---|
| `Open` | Equal torque `T/2` to both wheels; limited by `min(|T/2|, capL, capR)` so one unloaded wheel can transmit nothing and mixed grip limits both wheels (matches the production open front-differential split). |
| `Lsd` | `Lock = Preload + ramp*|T| + Viscous*|ωL-ωR|`, capped by `LockingTorqueCapNm`; `ramp = PowerLock` on drive, `CoastLock` on coast. Direction `clamp((ωL-ωR)/LockSpeedRef, -1, 1)` transfers torque from the faster wheel to the slower wheel; each wheel clamped to its capacity. |
| `Locked` | Spool: equal wheel speeds, total torque distributed by capacity share, re-balanced when one wheel clips its capacity, so all available torque reaches the loaded wheel. |
| `Vectoring` | Open base split plus `VectorBias*T` and `YawMomentRequestNm*Radius/(2*HalfTrack)` (positive request = more left torque = right-turn yaw moment); clamped to capacities and conserved where possible. |

Torque-vectoring yaw moment sign convention: positive yaw request adds torque to the left wheel, `Mz = HalfTrack*(TorqueLeft - TorqueRight)/Radius` (positive turns right, matching UE positive yaw). For independent single-wheel motors on the same axle (SU7 rear), `Step` converts `YawMomentRequestNm * Mode.VectorLevel` into a signed force bias `±Mz/(2*HalfTrack)` added to each unit's force bound before the motor bisection, so the split is limited by each motor's torque curve, power share and tire capacity. `FDrivetrainOutput::VectorYawMomentNm` reports the realised drive-torque yaw moment.

Measured unit examples (total 400 Nm): open 200/200; open with one cap 100 → 100/100 (capped); LSD drive (preload 50, power 0.30, speeds 2/0 rad/s) Lock 170 → L 30.0 / R 370.0 Nm, coast (coast 0.10) Lock 80; cap 100 → Lock 100 → 100/300; viscous 0.5 → Lock 171; locked with caps 100/500 → 66.7/333.3 preserving 400; vectoring request 1000 Nm at 0.35 m radius / 0.85 m half-track → ±205.88 Nm → yaw moment exactly 1000.0 Nm. Through `Step`: production split test with unloaded FL and RR gives front 0/0, RL 7,320 N / RR 0; LSD with RL faster under split μ transfers 600 Nm lock (RL 2,650.7 N / RR 6,079.3 N); SU7 independent-rear vectoring request 1,000 Nm at 70 m/s gives RL 4,549.9 N / RR 3,452.3 N and 932.9 Nm realised yaw moment.

### 3.5 Battery, SOC, sustainable vs peak power

`FEnergyConfig` defaults equal the calibrated SU7 model in `UltraDrive.h`:

```text
Peak(SOC) = lerp(800 kW, 1330 kW, clamp((SOC-0.20)/0.70, 0, 1)) * clamp(SOC/0.20, 0, 1)
AvailableW(Dt) = min(Peak(SOC), RatedW + BoostJ/Dt, SOC*UsableJ/Dt) * DischargeDerate * ThermalDerate
BoostJ' = clamp(BoostJ + min(BurstRecoveryW, RatedW - DCWatts)*Dt, 0, BurstJ)
RegenAcceptanceW(Dt) = min(PeakRegenW*Charge, (1-SOC)*UsableJ/(Dt*RegenEfficiency))
  with Charge = clamp((1-SOC)/RegenSocTaper, 0, 1) * ChargeDerate * ThermalChargeDerate
```

with `UsableJ = 90 kWh`, `RatedW = 600 kW` (sustainable), `PeakW = 1330 kW`, `BurstJ = (Peak-Rated)*15 s = 10.95 MJ`, recovery 50 kW, `PeakRegenW = 400 kW`, `RegenEfficiency = 0.80`, `RegenSocTaper = 0.04`. `AvailableW` and `RegenAcceptanceW` match `TourUltra::FBattery::AvailableW` to < 1e-6 W across SOC 0…1 and dt 1/240…1 s.

Energy accounting is explicit: `AdvanceEnergy()` Kahan-sums signed DC energy (`NetDcJ`), gross discharge and recovered energy, and derives `Soc = InitialSoc - NetDcJ/UsableJ`. Over a 20 s drive/brake cycle: discharged 5.102788 MJ, recovered 3.498000 MJ, net 1.604788 MJ, end SOC 0.715046951, `|(SOC0-SOC)*UsableJ - NetDcJ| = 1.05e-8 J`, `|Discharged - Recovered - NetDcJ| = 2.33e-10 J` (test tolerance 1e-6 J).

Measured battery behaviour: fresh pack delivers 1.33 MW; after 15 s at 1.33 MW `BoostJ = 0` and `AvailableW = 600,000 W = RatedW` (sustained limit 45% of initial); 10 s at 540 kW recovers the bucket at 50 kW/s and restores > 640 kW; SOC 0.20 gives 800 kW, SOC 0.10 tapers, SOC 0 gives 0. Configurable `DischargeDerate` / `ChargeDerate` scale limits linearly. The optional lumped pack thermal model (`bThermalEnabled`, off by default so calibration is unaffected) heats the pack from configurable drive/regen loss fractions, cools toward ambient, and derates discharge (above `DerateStartC` to `DerateEndC`, floor `DerateMin`) and regen acceptance (above `RegenDerateStartC`); in the test, 60 s at 1 MW reaches 59.2 °C and 0.55 derate (330 kW limit) while light use stays at 25.7 °C / 1.0.

### 3.6 Regen blending

Per motor unit, regeneration is the minimum of (a) motor torque capability at current rpm, (b) the unit's share of pack acceptance divided by loaded tread speed, (c) the calibrated deceleration ceiling `PeakRegenG*Mass*g/N`, and (d) the brake force actually transmitted by the combined contact (`min(BrakeL, BrakeR)` from resolved `Fx + RollingN`), multiplied by `SmoothStep(0, RegenBlendSpeed=1.4 m/s, Tread)`. Friction brake fills the difference; wheel longitudinal force already includes the total brake request, so regen only re-labels recovered energy and motor reaction torque. `RegenStrength` (mode) and `FAssistHandshake::RegenScale` scale acceptance.

Measured braking from 30 m/s for 4 s at 50 % SOC: peak regen **388.68 kW** (cap 400 kW), max regen force 14,332.4 N, recovered 1,235.78 kJ, SOC 0.50000 → 0.50381, regen force ≤ brake force on every step, DC identity holds. Low-speed fade (full brake, 50 % SOC): regen force 0 / 436.6 / 6,137.1 / 10,209.7 / 13,961.1 / 14,332.4 N at 0 / 0.2 / 0.7 / 1.0 / 1.4 / 2.0 m/s (production fades on loaded tread speed, which under full brake is ≈ 0.9 × vehicle speed); SOC 0.98 tapers acceptance, SOC 1.0 recovers nothing.

### 3.7 Traction control, launch control, presets and assist handshake

Reference traction controller (`FTractionConfig`, `FTcState`): per driven wheel a feed-forward cut brings the quasi-static slip demand (`PeakSlip * requested force / grip`) to `TargetSlipRatio`; PI trims residual error on measured slip or model slip; cut is slew-limited (`CutRiseRatePerSec = 16/s`, `CutFallRatePerSec = 6/s`, so max 0.133 cut per 120 Hz step), clamped to `MaxCut = 0.95`, enabled only above `MinSpeedMps`, disabled on brake, and released on grip recovery. `TcLevel` scales the feedback aggressiveness. On the ideal friction-capped compatibility tire, a target equal to the peak slip (0.10) yields peak force (as production's ideal TCS does); targets below peak visibly trade drive force for slip margin (Wet preset 0.07). Measured at 8 m/s, full throttle, grip scale 0.35, target 0.07 (Sport gains): unassisted drive 9,043.8 N → TC-controlled average 6,068.3 N (max 6,188.3 N, 67 % of capacity), max cut 0.933, max cut step 0.1333 (= 16 × 1/120), grip recovered to 1.0 → drive 18,062.2 N and final cut 0.694. Wet cuts more than Race (max 0.909 vs 0.771) on the same input; Off mode reports zero cut.

Launch control (`FLaunchConfig`, `FLaunchState`): armed by the driver (`FDrivetrainInput::bLaunchArmed`) and enabled by the mode; activates with ≥ 90 % pedal, no brake and speed below `MaxSpeedMps`; ramps torque from `InitialTorqueScale` to 1 over `RampSeconds` (smoothed), runs full slip control against `TargetSlipRatio` while active (TC level forced to ≥ 1), reports stages `Ramping/Full/Aborted/Completed`, deactivates at `MaxSpeedMps` and aborts after `AbortSlipRatio` is exceeded for `AbortSeconds`. Abort latches until disarmed. Measured on the rig: armed Race launch repeats 0–100 km/h at **2.3937 s** twice (delta 0.0000 s, identical digest; unassisted 2.3862 s, ramp costs 7.5 ms), completes at 12 m/s; with grip scale 0.45 and abort threshold 0.18 it activates and then aborts on sustained slip (TC max cut 0.735, 0–100 5.33 s). Unarmed and Wet-mode arming are inert.

Mode presets (`Preset(EDriveMode)`, applied by `ApplyMode()`):

| Field | Comfort | Sport | Race | Wet | Off (calibrated/unassisted) |
|---|---:|---:|---:|---:|---:|
| ThrottleMapMin | 0.50 | 0.35 | 0.25 | 0.65 | 0.40 |
| TorqueScale | 1.0 | 1.0 | 1.0 | 0.85 | 1.0 |
| RegenStrength | 0.65 | 0.85 | 1.0 | 0.45 | 1.0 |
| Launch enabled | yes | yes | yes | no | no |
| Launch ramp s / initial scale | 1.4 / 0.55 | 0.8 / 0.65 | 0.5 / 0.75 | 2.0 / 0.35 | 0 / 1.0 |
| Launch target / abort slip | 0.09 / 0.32 | 0.10 / 0.38 | 0.12 / 0.45 | 0.07 / 0.28 | 0.10 / 0.35 |
| TC level / target slip | 0.75 / 0.09 | 0.45 / 0.10 | 0.20 / 0.12 | 0.90 / 0.07 | 0 / 0.10 |
| Vector level | 0.50 | 0.40 | 0.30 | 0.60 | 0 |
| Front / rear diff (2-wheel units) | Open / LSD | Open / LSD | Open / Vectoring | Open / LSD | Open / Open |

Ordering tests assert: TC level Wet > Comfort > Sport > Race > Off = 0; target slip Wet < Comfort < Sport < Race; vector level Wet > Comfort > Sport > Race > Off = 0; launch ramp Race < Sport < Comfort < Wet; launch initial scale Race > Sport > Comfort > Wet; throttle responsiveness Race < Sport < Off < Comfort < Wet; regen Race = Off > Sport > Comfort > Wet; Wet torque scale < 1. `EDriveMode::Off` is neutral and bit-identical to the unassisted production path (deterministic repeat test).

`FAssistHandshake` is the Stage 7/brake-helper interface: per-wheel `DriveCut[4]` (torque cut fraction), global `LaunchScale`, `YawMomentRequestNm` (positive = right turn; divided between independent left/right motors or passed to a vectoring differential, scaled by `Mode.VectorLevel`), `BrakeDeltaNm[4]` (ESC brake-based vectoring, passed through unchanged in `FDrivetrainOutput::BrakeDeltaNm`) and `RegenScale`. With cuts of 0.5 front / 0.25 rear plus `LaunchScale = 0.8` at 60 m/s the drive force drops 13,376.6 → 7,537.5 N and the brake delta passes through as 123.4 Nm.

## 4. Aerodynamics module (`TourAero`)

### 4.1 Conventions and map

Body frame +X forward, +Y right, +Z up. `PitchRad > 0` = nose up (braking dive is negative); `RollRad > 0` = right side down; `YawRad > 0` = velocity has a rightward (+Y) component relative to the body (sideslip to the right). Downforce is positive in N along −Z, drag positive along −X. `CopFromFrontM` is measured behind the front axle; with a 40 % front axle load share it is 60 % of the wheelbase = **1.8 m**, and with the SU7 CG 1.55 m behind the front axle that is **0.25 m behind the CG**, exactly where `TourMode`/`TourContact` apply production downforce (`0.40*Base - Rear = -0.25 m`). `FrontDownN`/`RearDownN` are axle reactions (40 % / 60 % at the level reference).

`FAeroMap` parameters: `AirDensity`, `CdA`, `DownArea`, `FrontBalance`, `WheelbaseM`, `CgFromFrontAxleM`, `TrackM`, reference front/rear ride heights, `RideHeightSensitivity`, stall/min/max heights and factors, optional front/rear ride-height lookup tables, `PitchSensitivity`, `PitchTotalSensitivity`, `RollSensitivity`, `RollTotalLoss`, `YawDrag`, `YawDownforceLoss`, `SideArea`, `SideForceCoeff`, `SideForceMaxCoeff`, `AeroCpBehindCgM`, cooling drag onset/full temperatures and `CoolingDragCdA`, drafting strength/loss/decay/min factor.

```text
BaseDragN   = 0.5 * rho * CdA * v^2
DownBaseN   = 0.5 * rho * DownArea * v^2
Ground(h)   = 1 + Sens*(Ref-h)/Ref          [analytic, clamped; collapse to StallDownforceFactor below StallRideHeightM]
              or linear clamped interpolation of the optional lookup table
FrontWeight = FrontBalance * GroundFront * (1 - kPitch*pitch)
RearWeight  = (1-FrontBalance) * GroundRear * (1 + kPitch*pitch)
TotalMult   = (1 + PitchTotalSens*pitch) * (1 - YawDownLoss*sin^2(yaw)) * (1 - DraftDownLoss*draft) * (1 - RollLoss*|roll|)
DownforceN  = DownBaseN * (FrontWeight + RearWeight) * TotalMult
FrontDownN  = DownforceN * FrontWeight/(FrontWeight+RearWeight);  RearDownN = DownforceN - FrontDownN
RollShift   = clamp(RollSensitivity*roll, -0.45, 0.45)
DragN       = (BaseDragN + BaseDragN*max(0,YawDrag)*sin^2(yaw)) * clamp(1 - DraftStrength*draft, DraftMin, 1)
              + 0.5*rho*CoolingDragCdA*v^2*clamp((CoolantTempC-CoolOpen)/(CoolFull-CoolOpen), 0, 1)
SideForceN  = 0.5*rho*SideArea*v^2 * clamp(-SideForceCoeff*yaw, ±SideForceMaxCoeff)
YawMomentNm = -CpBehindCgM * SideForceN        [restoring for CP behind CG]
PitchMomentNm = DownforceN * CpBehindCgM       [positive nose-up]
RollMomentNm  = 0.5*TrackM*(RightDownN - LeftDownN)  [positive right-side-down]
DraftStrengthAtGap(gap, v) = exp(-gap / (DraftingDecayM * clamp(0.4 + v/50, 0.5, 2.5)))
```

`FAeroMap::Production()` has all sensitivities, cooling drag and drafting at zero. At the level reference (`LevelState`) `Evaluate()` reproduces `TourUltra::Drag()` and `TourUltra::Downforce()` exactly (test tolerance 1e-9 over 0…432 km/h; `Drag(300 km/h) = 3062.500 N`, downforce 2041.667 N = 816.667 front + 1225.000 rear, CP 1.8 m / 0.25 m behind CG, zero pitch/yaw/roll moments). `UltraDrive.cpp` calls `DragAtSpeed`/`DownforceAtSpeed` with this map, so production captures are bit-compatible (verified below).

`FAeroMap::GTRoadCar()` adds small road-car sensitivities while keeping the exact same level reference: ride-height sensitivity 0.90 (10 mm lower → +9 % downforce until stall below 30 mm), pitch balance 0.55/rad (nose-up unloads the front and loads the rear), pitch total −0.06/rad, roll balance 0.28/rad with 0.03/rad total loss, yaw drag 0.85·CdA·sin², yaw downforce loss 0.18·sin², side area 2.15 m² with side-force slope 1.6/rad (cap 1.1), cooling drag 0.045 m² opening between 70–120 °C, drafting strength 0.36 with 0.14 downforce loss and 25 m decay (extended with speed).

### 4.2 Aero force report and comparison with the current scalar model

At the level reference the new aero module equals the current model by construction:

| Speed km/h | Drag N | Downforce N | Front N | Rear N | CP from front m |
|---:|---:|---:|---:|---:|---:|
| 60 | 122.500 | 81.667 | 32.667 | 49.000 | 1.800 |
| 100 | 340.278 | 226.852 | 90.741 | 136.111 | 1.800 |
| 200 | 1,361.111 | 907.407 | 362.963 | 544.444 | 1.800 |
| 300 | 3,062.500 | 2,041.667 | 816.667 | 1,225.000 | 1.800 |
| 350 | 4,168.403 | 2,778.935 | 1,111.574 | 1,667.361 | 1.800 |
| 361.773 (peak) | 4,453.545 | 2,969.030 | 1,187.612 | 1,781.418 | 1.800 |

GT road-car map sensitivities at 300 km/h / reference unless noted:

| Effect | Measurement |
|---|---|
| Ride height −10 mm / +10 mm (both axles) | downforce 2,225.42 N (+9.00 %) / 1,857.92 N (−9.00 %); factors 1.090 / 0.910 |
| Stall below 30 mm | factor collapses smoothly to 0.35 at 15 mm; `bStalledFront/Rear` flags; front share falls below 40 % |
| Pitch −1° (brake dive) vs +1° (squat) at 250 km/h | front 573.17 → 561.10 N (base 567.12 N); front share 0.4046 → 0.3954; CP from front 1.78615 → 1.81380 m (rearward for nose-up); total downforce 1416.58 → 1419.06 N (base 1417.8 N; the 0.6 rear share means nose-down loads the smaller front share and slightly lowers total); pitch moment 0.25 m × downforce |
| Roll ±0.03 rad | +0.03: left 696.38 / right 720.17 N; mirrored exactly; roll moment ±; corner sum equals total |
| Yaw 0.15 rad at 300 km/h | drag 3,120.63 N (+58.13 yaw drag), downforce 2,033.46 N (−0.4 %), side force −2,194.79 N, restoring yaw moment +548.70 N·m; mirrored for −yaw |
| Cooling drag at 300 km/h | 0 N at 25 °C, 76.56 N at 90 °C, 191.41 N at 120 °C; at 150 km/h full open 47.85 N |
| Drafting wake strength | gap 0/5/15/60 m: 1.000 / 0.8825 / 0.6873 / 0.2231; at 10 m: 0.513 at 10 m/s vs 0.819 at 80 m/s; drag decreases and downforce non-increasing with draft factor |
| Lookup-table ride height | linear clamped interpolation, exact at knots/midpoints, clamps ends, unsorted tables sorted deterministically, replaces analytic curve |

Deliberate changes: none to production aero. In the rig, enabling the GT map with suspension attitude changes 400 m time by −0.0009 s (9.2441 → 9.2432 s), trap speed +0.017 km/h (253.010 → 253.027), peak speed +0.059 km/h (361.756 → 361.815) and raises downforce at 300 km/h by 6.74 % (2,968.8 → 3,228.2 N) from ground effect under aero compression and pitch. This is the intended high-speed aero platform; `Production()` (or a zero-sensitivity map) restores the scalar behaviour exactly as a `-TourAeroCompat`-style fallback.

## 5. Straight-line rig, calibration and rate stability

`TourDrivetrainAeroRig::RunStraight` is a pure deterministic straight-line simulation mirroring the production straight path: shared `TourVehicle::CornerLoad`/`AntiRoll` corner loads, one rigid body with heave/pitch (SU7 pitch inertia, 0.68/s angular damping, semi-implicit Euler, one force application per outer step), one `TourDrivetrain::Step` per frame, one `TourAero::Evaluate` per frame with downforce applied per axle, production schedule (settle, full throttle 2–62 s, coast to 72 s, full brake to stop), initial 0.51 m, 96 % SOC. It returns metrics, a deterministic 64-bit FNV-1a digest over state/forces, and an optional telemetry trace with `TraceCsvHeader()`/`TraceCsvRow()`.

### 5.1 New drivetrain + aero path vs production calibration (all rates)

| Hz | 0–100 s | 0–200 s | 0–300 s | 0–350 s | 400 m s / km/h | Peak / terminal km/h | 100–0 m | 200–0 m | Peak DC / regen kW | End SOC |
|---:|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|
| 30 | 2.3873 | 5.8291 | 13.9803 | 23.2265 | 9.2284 / 252.990 | 361.756 / 361.756 | 31.785 | 124.267 | 1,122.1 / 400.0 | 0.840745 |
| 60 | 2.3865 | 5.8347 | 13.9936 | 23.2462 | 9.2388 / 253.003 | 361.756 / 361.756 | 32.021 | 124.756 | 1,122.1 / 400.0 | 0.840693 |
| 120 | 2.3862 | 5.8375 | 14.0003 | 23.2560 | 9.2441 / 253.010 | 361.756 / 361.756 | 32.141 | 125.002 | 1,122.1 / 400.0 | 0.840667 |
| 240 | 2.3861 | 5.8390 | 14.0037 | 23.2610 | 9.2468 / 253.013 | 361.756 / 361.756 | 32.201 | 125.125 | 1,122.1 / 400.0 | 0.840654 |
| **Baseline (main)** | 2.388 | 5.839 | 13.992 | 23.214 | 9.245 / 253.05 | 361.773 | 32.17 | 125.08 | 1,122 / 400 | ~0.841 |

Rate spread 30–240 Hz: 0–100 **0.0503 %**, 400 m **0.1987 %**, peak speed **0.000 km/h**, 100–0 braking **1.3071 %** (documented baseline `FrameRateStability` spread 1.27 %). Rig deviations from the production Chaos path are ≤ 0.0018 s (0–100), ≤ 0.0166 s (400 m), ≤ 0.08 km/h (trap/peak), ≤ 0.08 m (200–0): the rig uses semi-implicit Euler instead of Chaos integration/damping. `ProductionUltra` and the real captures remain the calibrated contract.

### 5.2 Production before/after captures (`-TourStraight -TourStraightTest`)

The before columns are the baseline documented in `Docs/PhysicsUpgrade.md` (same rates, main at `5f11717`); after columns are fresh captures in this worktree (`Saved/DrivetrainAero/straight{30,60,120,240}`), measured with `Tools/DrivetrainAeroReport.ps1 -BeforeDir/-AfterDir` (same crossings, force/power/input/contact/grip checks and SOC balance as `Tools/TestUltra.py`; 0 violations in every run).

| Hz | Run | 0–100 s | 0–200 s | 400 m s / km/h | Peak km/h | 100–0 m | 200–0 m | Drift m / yaw °/s |
|---:|---|---:|---:|---|---:|---:|---:|---|
| 30 | Before | 2.392 | 5.832 | 9.244 / 253.18 | 361.773 | 32.159 | 125.042 | 0.001 / 0.18 |
| 30 | After | 2.3915 | 5.8325 | 9.2439 / 253.178 | 361.773 | 32.159 | 125.042 | 0.001 / 0.182 |
| 60 | Before | 2.389 | 5.836 | 9.244 / 253.09 | 361.773 | 32.165 | 125.068 | 0.000 / 0.00 |
| 60 | After | 2.3888 | 5.8360 | 9.2443 / 253.092 | 361.773 | 32.165 | 125.068 | 0.000 / 0.000 |
| 120 | Before | 2.388 | 5.839 | 9.245 / 253.05 | 361.773 | 32.168 | 125.082 | 0.001 / 0.00 |
| 120 | After | 2.3883 | 5.8388 | 9.2453 / 253.046 | 361.773 | 32.168 | 125.082 | 0.001 / 0.000 |
| 240 | Before | 2.388 | 5.840 | 9.248 / 253.05 | 361.770 | 32.227 | 125.204 | 0.000 / 0.00 |
| 240 | After | 2.3882 | 5.8402 | 9.2480 / 253.050 | 361.770 | 32.227 | 125.204 | 0.000 / 0.000 |

All four runs print `TOUR STRAIGHT PASS`: 30 Hz `above300_s=45.9667 distance_m=4526.93`; 60 Hz `45.9833 / 4528.34`; 120 Hz `46.0000 / 4529.72`; 240 Hz `46.0000 / 4529.65`. Timings, peak speed, drift and yaw match the documented baseline table; the 120 Hz hold distance differs from the older `Docs/UltraCalibration.md` figure (4,529.65 m) by only 0.07 m over 4.5 km (0.0016 %). Peak DC 1,121.3–1,121.9 kW, regen 400.0 kW, end SOC 0.840807–0.840913.

### 5.3 Coast-down, repeatability, launch and GT aero checks

- **Coast-down:** over 1,200 coast samples (`Pedal = Brake = 0`, Vx > 20 m/s) `m*Ax = -(DragN + RollingN)` with max balance error **1.82e-12 N** and drag error vs `TourUltra::Drag(Vx)` of **0.000 N**; deceleration at 320 km/h **1.5725 m/s²**; coast 350→320 km/h **4.8825 s** vs baseline 4.885 s.
- **Repeatability:** two 120 Hz runs produce identical digests, metrics and bit-identical traces. Drivetrain steps from identical state are bit-identical over 600 steps; non-finite inputs and dt ≤ 0 return finite/zero output without advancing state.
- **Launch control on the rig:** armed Race launch repeats 0–100 at 2.3937 s (twice, identical digest; 0.0075 s slower than unassisted Off 2.3862 s from the ramp); low-grip abort triggers (activated, aborted, TC max cut 0.735); unarmed and Wet arming are inert.
- **GT aero with attitude:** 400 m 9.2432 s / 253.027 km/h, peak 361.815 km/h, downforce 6.74 % above scalar at 300 km/h, 0.6 % above scalar at max, min ride height 0.0658 m (no stall).
- **Integration smoke:** the rig exercises drivetrain + aero + suspension + rigid-body heave/pitch end-to-end; all existing production tests pass unchanged.

### 5.4 Performance cost per step

Measured in the automation test (10,000 iterations after warm-up, Win64 Development Editor build, this machine): `TourDrivetrain::Step` (3 motor units, 18-step bisection, diff, TC, energy) + `TourAero::Evaluate` (GT map) ≈ **0.69–0.81 µs per step** vs `TourUltra::Step` alone **0.50–0.63 µs per step**, i.e. **1.08–1.35×** the current production powertrain step. At 120 Hz this is ≈ 0.1 ms/simulation-second (negligible against the contact solver and Chaos frame; the quantities are pure double arithmetic, no allocation inside `Step`/`Evaluate`). Timing varies with machine load; rerun for local figures.

## 6. Tests, build and validation

New automation tests (EditorContext | EngineFilter):

| Path | Focus |
|---|---|
| `UnrealTour.Drive.Aero` | Calibration parity, 60–362 km/h table, ride height/ground effect/stall/table, pitch/roll/yaw balance signs and mirror symmetry, cooling, drafting, non-finite guards, repeatability |
| `UnrealTour.Drive.Drivetrain` | Ultra torque wrapper bit-exactness, PCHIP table continuity/limits, 1,800-step production parity vs `TourUltra::Step` (no mismatches; force diff 3.6e-12 N, DC 2.3e-10 W, SOC 2.2e-14), battery sustain/recovery/SOC/thermal/derates/energy balance, regen blending/taper/fade/grip, mode preset ordering and Off neutrality, telemetry guards, repeatability |
| `UnrealTour.Drive.GearboxDifferential` | Shift cut timing (12 steps = 0.1000 s), zero torque in cut, engagement ramp monotonicity, rev-match bound, manual/auto hysteresis, GT 6-speed full-path shift schedule, open/LSD/locked/vectoring splits, Step-level LSD split-μ and torque vectoring (diff and independent rear motors), production split test |
| `UnrealTour.Drive.TractionLaunch` | TC intervention/slew/release/measured-slip/Wet>Race ordering, launch state machine/ramp/completion/abort/disarm, external assist cuts/launch scale/brake passthrough/yaw request gating |
| `UnrealTour.Drive.DrivetrainStraightCalibration` | 30/60/120/240 Hz calibration, rate spread, digest/trace repeatability, coast-down balance, launch repeatability/abort on rig, GT aero attitude run, per-step performance |

Validation commands run in this worktree:

```powershell
cmd /c Build.cmd                      # exit 0
cmd /c "Check.cmd -ExistingBuild"     # exit 0
# straight captures (one per rate):
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe' "$PWD\UnrealTour.uproject" `
  -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=120 `
  -TourStraight -TourStraightTest "-TourPowerLog=$PWD\Saved\DrivetrainAero\straight120\power.csv" `
  "-abslog=$PWD\Saved\DrivetrainAero\straight120\game.log"
pwsh -File Tools\DrivetrainAeroReport.ps1 -Log Saved\Logs\Automated.log -Check
pwsh -File Tools\DrivetrainAeroReport.ps1 -BeforeDir <before> -AfterDir <after>
# Python equivalents (where Python 3 is installed):
python Tools/DrivetrainAeroReport.py report Saved/Logs/Automated.log
python Tools/DrivetrainAeroReport.py check Saved/Logs/Automated.log
```

`Check.cmd -ExistingBuild` result: **exit 0**, **20 editor tests all Success** (15 pre-existing: Audio.Bench, Audio.Drive, Camera.Look, Camera.Response, Display.Telemetry, Drive.FrameRateStability, Drive.GripAndTiming, Drive.HandlingDynamics, Drive.Manual, Drive.ProductionUltra, Drive.RacingPlan, Drive.SuspensionModel, Drive.TireDynamics, Track.Circuit, Vehicle.Geometry; 5 new: Drive.Aero, Drive.Drivetrain, Drive.DrivetrainStraightCalibration, Drive.GearboxDifferential, Drive.TractionLaunch), the 13 paths in `Check.cmd`'s explicit list all pass, and Smoke/Probe/LapTest/AutoDrive pass identically to the baseline (`TOUR SMOKE PASS contacts=4`, `TOUR PROBE PASS maxKph=157.150 brakeXM=75.020`, `TOUR LAP PASS time=261.262 s maxError=0.916 m`, `TOUR AI PASS laps=2 time=290.033 s` — same numbers as before this branch). Note: Python is not installed in this worktree session, so the straight captures were validated with the equivalent PowerShell harness (`Tools/DrivetrainAeroReport.ps1`, 0 violations); the Python script shares the same logic and is provided for parity with existing tools.

## 7. Integration instructions for the lead

The production path is untouched except for the aero delegation. To adopt the new architecture in Stages 2/3/6/7:

1. **Drivetrain into a wheel-dynamics path (`TourContact::Solve` / `TourContactSim` / `TourMode`):**
   - Own one persistent `TourDrivetrain::FDrivetrainState` beside `TourUltra::FBattery` (it contains the energy state, shift, TC, launch and last slip). Initialize with `TourDrivetrain::Reset(State, Config, InitialSoc)`; copy/restore it across the Chaos producer→consumer boundary like `FBattery` (or store it inside the callback). All members are plain values (`FDrivetrainState` has no heap data; `FDrivetrainConfig` holds `TArray`s built once at setup).
   - Build `FDrivetrainConfig` once with `FDrivetrainConfig::MakeUltraConfig(EDriveMode::Off)` for exact production behaviour, or `Race/Sport/Comfort/Wet` for assists (use `ApplyMode` when the driver changes mode). For Stage 2 wheel dynamics, feed measured wheel speeds/omegas through `FWheelInput::SpeedMps`, `LoadN`, `SlipAngleRad`, `bAsphalt`, `GripScale`, `MeanGripN` (the production `MeanGripN` contract is preserved) and optionally `bUseMeasuredSlip`/`MeasuredSlipRatio`.
   - Per substep or per outer step fill `FDrivetrainInput` (`Pedal`, `Brake`, `VehicleSpeedMps`, `Dt`, `bLaunchArmed`, `FAssistHandshake`), call `TourDrivetrain::Step`, and consume `Out.Wheel[i].FxN`, `LateralN`, `DriveForceN`, `DriveTorqueNm`, `BrakeForceN`, `RegenForceN`, `RollingForceN`, `SlipRatio`, `TreadMps` and `Out.Motor`. At one force application per outer frame with `MakeUltraConfig(Off)` the output is identical to `TourUltra::Step` (parity test max errors above), so switching the production allocation to `TourDrivetrain::Step` is safe for the straight envelope.
   - Telemetry: `Out.Gear`, `ShiftCut`, `ShiftBlipNm`, `TcCut`/`TcCutWheel`, `LaunchStage`/`LaunchScale`, `DiffLockTorqueNm[2]`, `VectorYawMomentNm`, motor rpm/torque per unit, `Phase`, `Soc`, `BoostJ`, `DcW`/`LimitW`/`DriveW`/`RegenW`, `DischargedJ`/`RecoveredJ`/`NetDcJ`. Stage 1's `TourPowerLog` can append these columns without changing existing ones.
   - Determinism: `Step` has no randomness, no allocations and no order dependence on `TArray` contents beyond motor order; fixed-step dt changes only produce the rate spreads reported above. For Stage 1 replay digests include `Energy.Soc`, `BoostJ`, `Shift.Gear`, `Launch.Stage`, `Tc.Cut`, and wheel `FxN`.
2. **Aero into contact/track (`TourContact::Solve`, `TourMode`):**
   - Build `TourAero::FAeroState` from the rigid-body pose: `SpeedMps` = speed, `RideHeightFrontM/RearM` from suspension travel or raycast ground clearance (reference ≈ 0.10 m level), `PitchRad` nose-up positive (UE `FRotator().Pitch` is nose-up; rigid-body angular velocity `W.Y` positive pitches nose down in the `TourContact::FBody` quaternion convention — pass `-OmegaY`-derived pitch or integrate the pitch angle directly and negate if needed), `RollRad` right-side-down positive, `YawRad` = body sideslip to the right (`atan2(V_right, V_forward)`), `DraftFactor` from `FAeroMap::DraftStrengthAtGap(gap, speed)` or a multi-car wake query, `CoolantTempC` from a coolant model if available.
   - Apply `Aero.DragN` along `-V_hat` and `Aero.DownforceN` at the center of pressure (`FVector Forward * (CgFromFrontAxleM - Aero.CopFromFrontM)`), or equivalently `Aero.FrontDownN` at the front axle and `Aero.RearDownN` at the rear axle (identical net force and pitch moment), plus `SideForceN` at the CP and `YawMomentNm` for crosswind/sideslip. Use `PitchMomentNm`/`RollMomentNm` only if not already implied by applying the forces at the axles; applying per-axle forces is the physically consistent option.
   - Start with `FAeroMap::Production()` (bit-identical to today's `TourUltra::Drag`/`Downforce`; this is also the `-TourAeroCompat` fallback), then opt into `FAeroMap::GTRoadCar()` or a tuned map once ride-height/pitch state is wired. The rig demonstrates the GT map changes the straight envelope by < 0.001 s / 0.06 km/h while adding the 6.7 % high-speed downforce platform.
   - Optional aero telemetry: `FrontDownN`, `RearDownN`, `CopFromFrontM`, `CpBehindCgM`, `FrontBalanceEff`, `DragN`, `YawDragN`, `CoolingDragN`, `RideHeightFactorFront/Rear`, `PitchFactorFront/Rear`, `DraftDragFactor`, `SideForceN`, `YawMomentNm`, `PitchMomentNm`.
3. **Assists (Stage 7 / brake helper):** the Stage 7 `TourAssists::Step` can fill `FAssistHandshake` each step: `DriveCut[i]` (TC/ESC torque cuts), `YawMomentRequestNm` (ESC/TV request; drivetrain allocates it and applies `Mode.VectorLevel`), `BrakeDeltaNm[i]` (brake-based ESC/vectoring; the brake layer consumes it via `FDrivetrainOutput::BrakeDeltaNm`), `RegenScale` and `LaunchScale`. `Config.Launch.bEnabled` and `Input.bLaunchArmed` gate launch control; launch/traction presets come from `Preset(mode)`/`ApplyMode`.
4. **Vehicle presets:** use `MakeUltraConfig` for the SU7; `MakeGT6Speed` (6-speed IC, LSD rear axle, clutch cut/engagement/rev-match) and `MakeSingleMotorEV` (single rear motor, open/LSD diff) as templates for other vehicles; add units (each `FMotorUnit` with a `WheelMask`, curve, reduction and differential) for e-motor layouts up to 4 units.
5. **Merge notes:** only `UltraDrive.cpp` is modified in shared code (include `TourAero.h`, two function bodies). `TourMode`, `TourContact`, `TourPowerLog`, `TourRecording`, existing tests and docs are untouched, so the branch should merge cleanly beside the Stage 1/2/5 tracks; if `UltraDrive.cpp` has conflicting edits, keep the `TourAero::DragAtSpeed`/`DownforceAtSpeed` bodies and the `TourAero.h` include.

## 8. Tuning knobs

| Area | Knob | Location | Default | Effect |
|---|---|---|---|---|
| Torque | `Curve.Points`, `RpmLimit` | `FMotorConfig` | Ultra wrappers / GT table | Power/torque shape, limiter |
| Torque | `FixedReduction` | `FMotorConfig` | 7.5 / 9.5 (SU7) | Motor-to-wheel gearing |
| Gearbox | `Ratios`, `FinalDrive`, `UpRpm`, `DownRpm`, `MinShiftIntervalSeconds` | `FGearboxConfig` | single ratio / 3.9 GT | Shift schedule and spacing |
| Gearbox | `ShiftCutSeconds`, `CutTorqueScale`, `EngageSeconds`, `EngageStartScale` | `FGearboxConfig` | 0 EV / 0.10 s, 0.08 s GT | Cut and clunk timing |
| Gearbox | `RevMatchSeconds`, `RevMatchTorqueNm`, `RevMatchGainNmPerRpm`, `RevMatchTargetRatio` | `FGearboxConfig` | 0.16 s, 240 Nm GT | Downshift blip |
| Differential | `Mode`, `PreloadNm`, `PowerLock`, `CoastLock`, `LockingTorqueCapNm`, `ViscousNmPerRadPerSec`, `VectorBias`, `LockSpeedRefRadPerSec` | `FDifferentialConfig` | Open / GT LSD | Locking, split, vectoring |
| Energy | `RatedW`, `PeakW`, `BurstJ`, `BurstRecoveryW`, `LowSocPeakW`, `LowSocStart`, `LowSocFull`, `PeakRegenW`, `PeakRegenG`, `RegenSocTaper`, `RegenBlendSpeedMps`, `DischargeDerate`, `ChargeDerate` | `FEnergyConfig` | SU7 calibration | Sustain/peak/charge limits |
| Energy | `bThermalEnabled`, `PackHeatCapacityJPerK`, `PackCoolWPerK`, `DerateStartC/EndC/Min` | `FEnergyConfig` | off | Pack thermal derate |
| TC | `Level`, `TargetSlipRatio`, `ProportionalGain`, `IntegralGain`, `IntegralLimit`, `CutRiseRatePerSec`, `CutFallRatePerSec`, `MaxCut`, `MinSpeedMps` | `FTractionConfig` | 0 (Off) | TC authority/target |
| Launch | `bEnabled`, `RampSeconds`, `InitialTorqueScale`, `TargetSlipRatio`, `MaxSpeedMps`, `MinPedal`, `AbortSlipRatio`, `AbortSeconds` | `FLaunchConfig` | disabled | Launch ramp/slip/abort |
| Modes | Table fields | `Preset(EDriveMode)` | section 3.7 | One-line per-mode tuning |
| Aero | `CdA`, `DownArea`, `FrontBalance`, `WheelbaseM`, `CgFromFrontAxleM` | `FAeroMap` | 0.72, 0.48, 0.40 | Base drag/downforce/balance |
| Aero | `RideHeightSensitivity`, `StallRideHeightM`, `StallDownforceFactor`, `Min/MaxGroundEffectFactor`, tables | `FAeroMap` | 0 / 0.90 GT | Ground effect and stall |
| Aero | `PitchSensitivity`, `PitchTotalSensitivity`, `RollSensitivity`, `RollTotalLoss` | `FAeroMap` | 0 / 0.55, −0.06, 0.28, 0.03 GT | Attitude balance |
| Aero | `YawDrag`, `YawDownforceLoss`, `SideArea`, `SideForceCoeff`, `SideForceMaxCoeff`, `AeroCpBehindCgM` | `FAeroMap` | 0 / GT values | Crosswind/yaw forces |
| Aero | `CoolingDragCdA`, `CoolingOpenTempC`, `CoolingFullTempC` | `FAeroMap` | 0 / 0.045 m², 70–120 °C GT | Cooling drag |
| Aero | `DraftingStrength`, `DraftingDownforceLoss`, `DraftingDecayM`, `DraftingMinFactor` | `FAeroMap` | 0 / 0.36, 0.14, 25 m GT | Multi-car tow |
| Rig/tests | `Hz`, schedule, `GripScale`, `bLaunchArmed`, `FixedPedal/Brake`, `bUseAeroAttitude` | `FRigConfig` | production schedule | Scenario harness |

## 9. Remaining limitations and next steps

- **Wheel rotational dynamics / true slip measurement:** the drivetrain resolves force requests against the existing quasi-static tire capacity (production compatibility). Measuring real wheelspin requires Stage 2's `FWheelDynamics`; the drivetrain already accepts `MeasuredSlipRatio`/`bUseMeasuredSlip` and exposes per-wheel torques for it. Until then, TC at a target equal to the peak slip (0.10) leaves force at the traction limit by design; targets below peak visibly reduce force.
- **ESC/ABS controllers:** only the handshake and passthrough exist here; `TourAssists` (Stage 7) and the brake helper own the controllers. Brake-based torque vectoring deltas are passed through, not applied to friction brakes in this module.
- **Production path not switched:** production still calls `TourUltra::Step` and the scalar aero application (via the delegated `Production()` map). The rig proves the new path reproduces the envelope, but the lead must wire `TourDrivetrain::Step`/`TourAero::Evaluate` into `TourContact::Solve`/`TourContactSim` to expose shift/diff/TC/aero telemetry in `power.csv` and make assists selectable in-game.
- **Aero model scope:** quasi-steady map, no unsteady wake/aeroelasticity, no per-corner floor/kerb aero, no wet/aquaplaning effect, no multi-car CFD; drafting requires the caller to supply `DraftFactor` from `DraftStrengthAtGap` or a traffic query. Aero forces are applied in the rig per axle; the lead's contact solver must choose the same application point for consistency.
- **Powertrain scope:** no full hybrid/ERS energy split, no engine thermal/fuel model, no torque-converter/automatic-clutch slip, no driveline torsional vibration (clunk is a torque-ramp telemetry abstraction); reverse gear ratio is defined in `FGearboxConfig` but the Step scheduling only indexes forward gears 1..N.
- **Battery thermal model** is a lumped 0-D approximation and is off by default; the production energy proxy remains the calibrated burst/SOC model. Cell-level aging/temperature-dependent resistance is out of scope.
- **Calibration evidence caveat:** the straight captures were validated with a PowerShell replication of `TestUltra.py` because Python was not installed in this session; when Python is available, run `python Tools/TestUltra.py --reference Saved/DrivetrainAero/straight*` to confirm with the canonical script. The rig is a deterministic validation harness, not a replacement for `ProductionUltra`/`Check.cmd` gating.

## 10. Evidence files

- Build/check logs: `Saved/build8.log`, `Saved/final-check.log` (Check.cmd -ExistingBuild exit 0), `Saved/drive7.log` (targeted `UnrealTour.Drive.` run, all 13 `Drive.*` tests pass: 8 pre-existing + 5 new).
- Rig/benchmark report: `Saved/DrivetrainAero/rig-report.md`, `rig-report.json`, `report-stdout.txt`.
- Straight captures and measurements: `Saved/DrivetrainAero/straight{30,60,120,240}/{game.log,power.csv}`, `Saved/DrivetrainAero/straight-metrics.json`, `compare-sanity.txt`.
- Branch/commits: `orca/physics-drivetrain-aero` — `c49e96a` (modules, tests, rig, tools) and the documentation commit containing this file.
