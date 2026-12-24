# Step 3 (S3-W2) — UnrealTour driver-assist architecture audit and alternatives design

Status: **design + code audit deliverable** for the resident physics-program lead.
Branch `orca/assist-design` (worktree `C:\Users\suun\orca\workspaces\UnrealTour\assist-design`), base `main`
`2dd6429` (Step 1 loop + GT3 braking overhaul + Step 2 footprint contact merged). Scope: read-only review;
**no C++/Tools/existing-doc edits**. Only file created: this document. SI unless suffixed; refs are `path:line`
relative to repo root; settings-branch refs are prefixed `orca/settings-page:`.

## 0. Recommendation at a glance

**Chosen architecture: Alternative B — hybrid wheel-dynamics observer with calibrated force serving.**
Deliver it first as **B0** (explicit per-wheel `omega` state and measured slip drive ABS/EBD/ESC/TC/launch,
nominal force path stays the calibrated request path bit-for-bit, and lock/spin/saturation transitions apply
calibrated force and lateral-grip loss), then **B1** (full force serving/torque-led wheel dynamics) only after
the B0 calibration and determinism gates pass. Alternative A (full `StepWheel` force generation by default) is
kept as an opt-in validation target; C is the observer-only first slice of B0; D leaves the owner's physics-fidelity
gap open.

| Question | Answer (evidence / estimate) |
|---|---|
| Are the owner gaps real on merged main? | **Yes, all four categories (A–D) are valid**, with nuance. The braking overhaul already delivered real slip-target ABS cycling, EBD, brake modes, 5-node thermal, regen coordination and calibration; what remains is the *plant/assist architecture*: production still has no wheel rotational DOF, measured slip is really the previous command, ABS-off cannot lock, per-wheel TC/vectoring is collapsed/unwired, and `VectorLevel`/`LaunchLevel` are dead in production. |
| Most consequential audit findings | (1) `RelaxKappa` is inverse-mapped from force request and clamped to `±PeakSlipRatio` (`UltraDrive.cpp:496-517`; `TourTire.cpp:469-496`), so controller lockup thresholds >0.32 (`TourBrakeController.cpp:360,374`) and flat-spot slip >0.35 (`TourBrakeSurface.cpp:176-188`) are effectively unreachable in production. (2) `TourAssists::Step` returns per-wheel cuts but `UltraDrive.cpp:209-215` keeps only `max` and scales global demand; vector level is never read in `TourAssists::Step`. (3) The generalized per-wheel PI TC/launch/diff/vectoring/mode module `TourDrivetrain` is not called by production `TourUltra::Step`. (4) `TourSettings` `Vector`/`Launch` knobs therefore have no production effect; `-TourBrakeMode=wet` does not set track wetness. |
| Current calibration baseline to protect | Active GT3 main baseline at 120 Hz: 0–100 2.38202 s, 0–200 5.86526 s, 400 m 9.25365 s / 252.831 km/h, peak 361.837 km/h, 100–0 26.897 m, 200–0 102.094 m, 300–100 186.02 m, 300–0 212.92 m; AutoDrive 2-lap 138.431/137.911 s; compat 0–100 2.38834 s, 400 m 9.24533 s, peak 361.773 km/h, 100–0 32.168 m. Sources: `Docs/PhysicsBaseline.json`, `Docs/PhysicsBaselineCompat.json`, `Docs/BrakingResults.md:16-34`, `Docs/PhysicsOverhaulResults.md:388-404`. |
| Main baseline risk | **B0: low if flat-exact bypass is kept** (straight/brake nominal path executes legacy arithmetic unless a lock/spin/assist event fires). **B1/A: medium–high** because replacing the force law with measured wheel slip changes launch/braking/AutoDrive equilibrium; owner re-baseline or calibrated mapping is required (`BrakingOverhaulPlan.md:746-757`). |
| Determinism / CPU | Deterministic explicit fixed-substep state, no RNG/time/allocation; new state belongs in `FVehicleState` and fixed-substep ordering. Cost estimate: 4-wheel observer/tire evaluation **≈0.5–2 µs per inner substep** based on measured tire stateful eval 0.1232 µs (`PhysicsOverhaulResults.md:255-257`) → **+6–16 µs/frame at 120 Hz (8 substeps)**, **+25–65 µs/frame at 30 Hz (32 substeps)**; active contact callback p99 is ~206–227 µs against a 750 µs budget (`Step02-ContactGeometryAndSurface.md:170-172`), so feasible but must be measured. |
| Settings/CLI contract | Preserve `TourSettings::ApplyPhysics` fields exactly: `BrakeControllerConfig.Abs.bEnabled`, `Ebd.bEnabled`, `AssistConfig.TcLevel/EscLevel/VectorLevel/LaunchLevel` (`orca/settings-page:Source/UnrealTour/TourSettings.cpp:964-993`). INI keys are `[Brakes] ABS/EBD`, `[Assists] TC/ESC/Vector/Launch` (`orca/settings-page:.../TourSettings.cpp:370-384`). Note: the current settings branch does **not** parse `-TourABS/-TourEBD/-TourTC/-TourESC/-TourVector/-TourLaunch` as CLI flags yet (`.../TourSettings.cpp:789-926`); only `-TourPhysicsCompat`, `-TourPhysicsMode=`, `-TourBrakeMode=`, `-TourBrakeAssist`, `-TourGripScale=` exist. Add the six flags as additive aliases to the same fields. |
| Telemetry column count correction | Merged main actually writes **309 `power.csv` columns** (`TourPowerLog.cpp:34-68`) and **267 `telemetry.csv` columns** (`TourRecording.cpp:79-114`), because braking added 54 columns onto the 255/213 Step-2-only base. New columns must be appended after the current tail (per-wheel brake columns), not after a 255/213 assumption; update docs/tool assertions that hardcode 255/213. |

## 1. Baseline audit and owner-gap validity check

### 1.1 What production actually runs (current main)

Production active circuit path: `FTourContactSim` registers the Chaos pre-simulate callback (`TourContactSim.cpp:147-207`),
plans substeps with `MaxSubstep=1/960 s` (`TourContactSim.cpp:172-178, 209-218`), and calls
`SolveClassifiedFootprint` (`TourContact.h:349-846`) with the persistent `FVehicleState`/`FBattery`.
Straight/legacy path (`TourMode.cpp:750-866`) runs the same `TourUltra::Step` once per game tick with a simpler contact sample.

Order inside `SolveClassifiedFootprint` per inner substep (`TourContact.h:431-845`):
1. Per-wheel footprint query, support/travel, spring/damper/bump load, ARB, contact centroid arm, slip angle, dominant
   `SurfaceKind`, global `Wetness` into `Result.Tires[I]` (`TourContact.h:493-676`).
2. Vehicle body state into assists: `AssistYawRateRad`, `AssistSteerRad`, `AssistSideslipRad` (`TourContact.h:681-696`; straight path
   `TourMode.cpp:820-835`).
3. `TourUltra::Step(Result.Tires, Speed, Pedal, Brake, Battery, Vehicle, H)` (`TourContact.h:697-698`).
4. Tire/aero/kerb/floor forces applied at arms, `FForceLedger` built and averaged (`TourContact.h:699-844`).

Order inside `TourUltra::Step` (`UltraDrive.cpp:87-661`):
1. Active aero/airbrake (`:112-178`); battery DC limit and wheel budget (`:179-181`); pedal curve/brake priority (`:184-186`).
2. `TourAssists::Step` with slip from `Tire[I].RelaxKappa`, `WheelGripN=Load*1.2`, all four wheels `bDrivenWheel=true`,
   launch armed heuristically (`:188-223`); only `MaxCut` scales global `Demand` (`:209-215`); per-wheel `BrakeDeltaNm`
   stored for the brake controller (`:213, :364`).
3. Calibrated `LaunchEnvelope` drive cap (`:231-248`); `TourBrakeSurface::Step` (`:252-282`); per-wheel `GripN`, capacity,
   compliance, lateral relaxation `Qy` (`:283-343`).
4. `TourBrakeController::Step` with `SlipRatio=RelaxKappa`, `WheelSpeedMps=C[I].SpeedMps`, ESC deltas, regen availability
   (`:348-429`); `TourBrakeDrivetrain::Step` (`:426-428`).
5. Motor allocation loop M=0 front open diff, M=1/2 independent rear (`:469-608`): solve per-unit force `Low`, compute
   `W.SlipRatio`/`TreadMps`, invert request to `KappaTarget` → filter `RelaxKappa` (`:496-517`), evaluate combined-slip
   force (`:518-563`), motor rpm, regen allocation (`:572-607`).
6. Force identity `AppliedDriveN` (`:609-619`); tire thermal/wear state step (`:621-656`); pack advance (`:657-660`).

### 1.2 Current main calibration and performance envelope (from committed docs/tests)

| Measurement | Current active main | Compat rollback / tolerance | Source |
|---|---:|---|---|
| 0–100 km/h | 2.38202 s (pure benchmark 2.38235) | active tol ±0.03 s; compat 2.38834 ±0.02 s | `PhysicsBaseline.json`, `BrakingResults.md:179-187,259-266` |
| 0–200 km/h | 5.86526 s | active tol ±0.05 s; compat 5.83876 ±0.03 s | same |
| 400 m / trap / peak | 9.25365 s / 252.831 / 361.837 | active tol ±0.02 s / ±0.8 / ±1.0; compat 9.24533 / 253.046 / 361.773 | same |
| 100–0 / 200–0 / 300–100 / 300–0 | 26.897 / 102.094 / 186.02 / 212.92 m | active tol ±1.0 / ±3.0 / ±4.0 / ±5.0 m; compat 32.168 / 125.082 / 236.86 / 269.03 m | `PhysicsBaseline*.json`, `BrakingResults.md:16-34` |
| Stop harness 300→100 | 188.07 m, 1.673 g, 19 cycles, duty 0.971, EBD 0.705 | gate ≤200 m and ≥1.55 g; 180–205 m outer-step; 30–240 Hz spread <3 % | `BrakingResults.md:210-224`, `TourBrakeValidation.cpp:388-401`, `TourBrakeStopTests.cpp:45-113` |
| Repeated stops | 10×100→0 ratio 1.000; 6×300→100 ratio 1.004, fade min 0.567 then recovers | last ≤1.15× first; no lockout; recovery fade 1.000 | `BrakingResults.md:226-245`, `TourBrakeStopTests.cpp:127-176` |
| AutoDrive 2-lap 60 Hz | 138.431 / 137.911 s, gap 0.882/0.875 m, 0 contact loss | Check.cmd gate `TOUR AI PASS laps=2`; older Step-2 doc baseline 145.462/145.081 s was pre-braking | `PhysicsOverhaulResults.md:392-403`, `BrakingResults.md:268-286` |
| Straight spread 30–240 Hz | 0.12 % 300→100; 0.10 % 400 m | documented rate gates; replay digest contract from Step 1 | `BrakingResults.md:179-187`, `Step01-PhysicsLoop.md:220-231` |
| Performance references | controller 4-wheel 0.834 µs; drivetrain step 0.110 µs; hardware 0.103 µs; active contact callback p99 206–227 µs / worst8 1.64–1.97 ms | budgets 750/6000 µs callback; validation budgets 50/50/200/750 µs; physics 0.023/0.046 ms/frame | `BrakingResults.md:302-309`, `Step02-ContactGeometryAndSurface.md:130,170-172`, `Step01-PhysicsLoop.md:230-231` |

The active default is GT3-class (`Compound=RaceSlickGT3()` μ=1.44; `BrakeControllerConfig=GT3Race()`; active aero; launch
traction envelope), while compat restores RoadPS4S μ=1.22, ProductionCompat brakes, no assists/surface/footprint
(`UltraDrive.h:158-288`, `BrakingResults.md:313-332`). Any assist redesign must keep both profiles' evidence intact.

### 1.3 Owner gap validity matrix (A physics/architecture, B control/calibration, C UX/tuning, D testing/evidence)

#### A — Physics/architecture fidelity: VALID, mostly open in production

| Area | What exists on merged main | What is missing / mismatch (with refs) | Test coverage |
|---|---|---|---|
| Wheel rotational DOF / measured slip | `TourTire::StepWheel` with `FWheelDynamicsState` substepping, backward-Euler tire-slope damping, lock handling; `TourTireBrakeSim` full-vehicle harness (ProductionCompat vs TireV2) | Production `TourUltra::Step` never calls `StepWheel`; it inverts force request to `KappaTarget` (`UltraDrive.cpp:496-502`) and filters `RelaxKappa` (`:503-517`); `FInputs` to `TourTire::Evaluate` uses that relaxed command (`:519-530`), not actual `omega`. `W.SlipRatio`/`TreadMps` are force-request-based (`:496-497`). | `StepWheel`/lock/lateral-loss tested in `TourTireTests.cpp` and `TourTireBrakeSimTests.cpp:66-80,235-270`; module only, not production loop. |
| ABS on/off and lockup | Slip-target ABS with capacity feed-forward, feedback, apply/release rates, cycling counter, duty, split-μ target trim (`TourBrakeController.cpp:306-382`); EBD capacity-share target (`:222-254`); brake assist, handbrake, ESC delta hooks, regen blend | ABS `Measured` is `-RelaxKappa` capped at ~0.10 (`TourBrakeController.cpp:306-308`), not wheel slip. `bLocked` requires `Measured>0.32 && RequestTotal>CapTorque*1.02` (`:360,374`), unreachable in active straight braking because `KappaTarget` max is `PeakSlipRatio=0.10` (`UltraDrive.cpp:501-502`). With ABS off, scale stays 1 but `W.BrakeN` is still hard-capped at tire capacity (`UltraDrive.cpp:387-392`), so ABS-off cannot lock, flat-spot (`TourBrakeSurface.cpp:176-188` needs slip>0.35) or lose lateral/steering grip. `BrakingResults.md:414-417` explicitly documents this limit. `TourBrakeStopTests.cpp:115-125` only checks finite and distance≥70 m from 200→50, not lockup/steering. | Controller synthetic closed-loop cycling (`TourBrakeControllerTests.cpp:68-150`); threshold-mode lock test uses synthetic slip (`:125-150`); production ABS-off test is weak (`TourBrakeStopTests.cpp:115-125`). |
| TC / launch | Simple proportional TC with slew and brake/low-speed gates (`TourAssists.cpp:116-140`); launch ramp/abort state (`:190-241`); calibrated launch traction cap (`UltraDrive.cpp:231-248`) | Production TC input slip = `sqrt(kappa^2 + combined lateral)` with `kappa=max(0,RelaxKappa)` (`UltraDrive.cpp:200-203`); `WheelGripN=max(1,Load*1.2)` not real μ/load capacity (`:204`); target `.11` is above the `.10` max command slip, so TC is latent on dry straight/solitary slip and only trims combined-slip cornering. Per-wheel `DriveCut[4]` collapsed to global `MaxCut` (`:209-215`), so no per-wheel cut exists. `ProductionGT` launch initial scale is 1.0 and abort threshold 0.45 (`TourAssists.cpp:65-70`), both neutral/inert against ≤0.10 slip; launch toggle therefore has no production effect. | `TourAssistsTests.cpp:80-117,169-220` tests module only; `TourDrivetrainTests.cpp:970-1133` tests reference TC/launch module only; no production TC/launch intervention test beyond telemetry band (`TourActiveDefaultsTests.cpp:107-119`). |
| ESC / vectoring | ESC yaw-rate+sideslip P-ish controller, deadbands, bounded yaw moment, brake deltas, oversteer drive trim (`TourAssists.cpp:142-188`); sign convention positive moment brakes right wheels (`:164-178`); ESC deltas routed to brake controller (`UltraDrive.cpp:364`) | `FInput` has only speed/steer/yaw/sideslip/throttle/brake/slip/grip/launch (`TourAssists.h:45-53`): no lateral g, roll/roll rate, yaw accel, steer rate, brake pressure, surface μ/wetness. Fixed thresholds/gains, no speed scheduling beyond min gate. `VectorLevel` is never referenced inside `TourAssists::Step` (only set in `ForMode`/`ProductionGT`), so the vectoring slider is inert; drive torque vectoring is not in production motor allocation (`UltraDrive.cpp:469-608`). ESC brake deltas are applied with `RequestTotal = Hyd + Esc` (`TourBrakeController.cpp:300-302`) and work at pedal 0 in principle, but ABS is gated on `PedalEff>.01` (`:314-315`), output pressure telemetry excludes the ESC-added pressure (`:384-399,417`), and authority is tiny: `EscMaxYawMomentNm*.35 = 315 Nm` per wheel in ProductionGT (`TourAssists.cpp:54,168-178`). | `TourAssistsTests.cpp:119-167` signed moment/brake-side/deadband unit tests; `TourActiveDefaultsTests.cpp:95-119` one-step telemetry sign test; no sine-steer/lift-off/slalom/combined pedal-0 production test. |
| Per-wheel TC + tri-motor allocation + drivetrain | Reference `TourDrivetrain` has feed-forward+PI per-wheel TC, per-wheel cuts, launch stages, independent-rear vectoring, LSD/locked/vectoring differential split, energy/battery thermal, mode presets (`TourDrivetrain.h:217-292,361-452`; `TourDrivetrain.cpp:510-612,749-1176`) | Production bypasses `TourDrivetrain::Step`: custom motor loop shares DC budget by peak power and solves equal front pair / independent rear pair (`UltraDrive.cpp:469-608`); no per-wheel TC/vector torque bias, no driver-mode presets wired (`ProductionGT` fixed in `Reset()` (`UltraDrive.h:206`)), no gearbox shift path, no motor/inverter temperature or derate, no pack thermal on discharge (`FBattery::AvailableW` only SOC/burst/SOC energy, `UltraDrive.h:44-49`; battery thermal exists only as a regen proxy in `TourBrakeDrivetrain.cpp:197-200`). Front open diff is approximated by min capacity + equal force (`UltraDrive.cpp:476-496`), so wheel spin-up on one side is not represented. | `DrivetrainStraightCalibration` matches Off mode to production (`TourDrivetrainTests.cpp:118-209`); presets/TC/diff/launch/handshake tested in module (`:427-1164`), but no production path uses them. |
| EBD / brake balance | Dynamic front axle share from front tire capacity share, clamped 0.55–0.76, slew-limited (`TourBrakeController.cpp:222-254`); per-wheel ESC torque cap; hardware proportioning valve + EBD trim | Axle-level only; no per-wheel capacity allocation or combined-load per-wheel trim; `SurfaceMuScale` split-μ enters ABS target (`:310-312`) but EBD target ignores left/right split; `TourBrakeSurface::FState::Spread` is declared and never updated/read (`TourBrakeSurface.h:77`); fade is per-corner hardware scale but EBD balance does not account for asymmetric pad fade or brake torque limits per corner (`TourBrakeController.cpp:292-303,386-399`). | Controller unit tests for EBD balance/split-μ target (`TourBrakeControllerTests.cpp`), EBD range telemetry (`BrakingResults.md:96-99`); no per-wheel EBD/fade interaction or split-μ full-vehicle test. |
| Regen / brake ordering | `TourBrakeController` allocates regen torque inside `TotalAfterAbs` (`:386-399`) and updates brake thermal from friction service only (`:401-407`); `TourBrakeDrivetrain` computes availability per group/SOC/thermal/handoff (`TourBrakeDrivetrain.cpp:142-203`); motor loop re-computes regen from transmitted brake force (`UltraDrive.cpp:572-607`) | Two regen computations exist (brake-controller telemetry/thermal vs motor-loop allocation/energy) with different per-wheel/group constraints; `Out.Wheel.BrakeTotalTorqueNm` is controller total (includes regen) while `W.RegenN` is motor-loop regen, with no single authoritative regen blend; `RegenBlendScale` handoff is in controller but motor loop uses its own speed smoothstep. No separate regen-reduction policy for ESC/TC interventions. | Battery/regen identities and handoff tested (`TourBrakeControllerTests.cpp`, `TourDrivetrainTests.cpp:343-420`, `TestUltra.py` in docs); no test asserts controller regen == motor regen per wheel. |
| Handbrake | Handbrake modeled in `TourBrakes` and `TourBrakeController` (rear only, bypasses ABS) (`TourBrakeController.cpp:281,397-398`; `TourBrakes.cpp:220-222`) | Production `TourUltra::Step` has no handbrake input; `FContact`/`FControls`/`FInput` have no handbrake; active path sets `BIn.Handbrake=0` and `CB.Handbrake` defaults 0 (`UltraDrive.cpp:350-368,432-448`); `TourMode` has no handbrake key binding. | Module tests only (`TourBrakeControllerTests.cpp:243-253`, `TourBrakes.cpp` tests, `TourTireBrakeSimTests.cpp:180-202`). |
| Surface/weather | Step 2 per-sample footprint classification, fractions (`KerbFraction`, `GrassFraction`, `OffTrackFraction`), normals, dominant kind and 52 telemetry columns (`TourContact.h:167-200,493-620`; `TourContactSim.cpp:194-199`); `TourBrakeSurface` 8-surface/weather/wetness/kerb/debris/flatspot module (`TourBrakeSurface.h:10-102`); `TourTire` 5-surface table with wetness (`TourTire.h:24-32,62-64`) | `Result.Tires[I]` receives only dominant `SurfaceKind` and global `Wetness` (`TourContact.h:672-676`); fractions are used only for kerb rumble (`:792-804`) and logging; no per-sample friction/rolling/thermal blend. `TourUltra::Step` maps only 5 kinds and a max wetness (`UltraDrive.cpp:260-281`). `FControls.Wetness` defaults 0 and only tests set it (`TourContact.h:40-43`; `TourBrakeValidation.cpp:76-78`); `-TourBrakeMode=wet` sets profile `Wetness`/`Surface` (`TourBrakeModes.cpp:61-75`) but `TourMode.cpp:151-172` never copies it to `TireState`/controls, and `TourSettings::ApplyPhysics` also ignores profile wetness (`orca/settings-page:.../TourSettings.cpp:964-993`). Track classifier is dry/kerb/grass only (`TourMode.cpp:798-799`; `TourContactSim.cpp:194`); no weather map/dry-wet surface map in production; hydroplaning is module-only; flat-spot dead in production (see ABS row). | Step 2 footprint tests (`TourContactFootprintTests.cpp`), surface ordering tests (`TourTireProductionTests.cpp:84-102`, `TourBrakeModesSurfaceTests.cpp:183-279`), stop harness wet/grass/gravel (`TourBrakeStopTests.cpp:206-235`); no mixed-fraction or weather-map full-vehicle test. |

#### B — Control/calibration: PARTIALLY CLOSED (braking calibrated); assist loops uncalibrated/latent

What the braking overhaul already improved (keep): progressive pedal/brake assist, 5-node thermal/fade, per-wheel slip-target ABS
cycling with target adaptation to speed/lateral/split-μ, dynamic EBD, launch traction envelope preserving 0–100/400 m,
active braking aero, regen limits/handoff, and rate robustness (`BrakingResults.md:88-130,179-187`; `TourBrakeController.cpp:24-101`).

Still missing / miscalibrated:
- **ABS slip source:** `WheelSpeedMps` fed to the controller is contact patch speed `C[I].SpeedMps`, not `omega*R`
  (`UltraDrive.cpp:357`; `TourBrakeController.cpp:295-297`), and `SlipRatio` is `RelaxKappa` from the previous force request
  (`UltraDrive.cpp:358`). The controller's `FF` feed-forward and `Measured` feedback therefore regulate a proxy; real slip
  tracking/cycling will change when measured wheel slip is used and requires recalibration of `FAbsConfig` target/rates.
- **TC/launch calibration:** target `.11` > peak command `.10`; grip proxy `Load*1.2`; no feed-forward or integral; per-wheel cut
  output unused; `ProductionGT` launch ramp neutral; `TourDrivetrain::Preset` targets (Race .12, Sport .10, Comfort .09, Wet .07;
  `TourDrivetrain.cpp:510-594`) are not connected to production `AssistConfig`. No drive-mode → assist-level translation in
  `TourSettings::ApplyPhysics` (only raw slider fields).
- **ESC calibration:** fixed gains `900 Nm/(rad/s)` / `1800 Nm/rad`, threshold `.075 rad` (~4.3°), deadband `.02 rad/s`, min
  speed 8 m/s (`TourAssists.cpp:51-62`); no speed/lateral-g/roll/steer-rate scheduling; brake delta bound 315 Nm/wheel so
  intervention is mostly cosmetic; no explicit vehicle-state estimator for yaw acceleration or roll.
- **EBD calibration:** follows front capacity share but ignores combined per-wheel load allocation, asymmetric fade, surface
  split and ESC/TC brake requests. `Capacity[I]` already includes lateral utilization (`UltraDrive.cpp:339`), so EBD reacts to
  combined load indirectly, but not per-wheel.
- **Mode/profile consistency:** `TourBrakeModes::ForMode` profiles (road/sport/race/wet/endurance/custom) are applied at
  `TourMode.cpp:151-172`, but `wet` wetness/surface fields are unused; drive mode presets and brake modes are two separate
  systems with no mapping (`TourBrakeModes.cpp:78-93` vs `TourDrivetrain.cpp:510-594`).
- **Sensor/estimator inputs:** only yaw rate, steer, sideslip are provided to assists (`TourContact.h:692-695`,
  `TourMode.cpp:831-834`); no lateral acceleration, yaw acceleration, steer rate (can be derived from history), brake
  pressure, or per-wheel surface μ into `TourAssists::FInput`.

#### C — UX/tuning: PARTIALLY CLOSED (settings shell exists; assist effect/observability incomplete)

- `TourSettings` exposes ABS/EBD/TC/ESC/Vector/Launch toggles/sliders with defaults matching `ProductionGT` levels
  (`orca/settings-page:.../TourSettings.h:71-81`, `.../TourSettings.cpp:370-384`) and applies them in `ApplyPhysics`
  (`.../TourSettings.cpp:964-993`). However: `VectorLevel` is unused by `TourAssists::Step`; `LaunchLevel` is effectively
  neutral in `ProductionGT`; `bBrakeAssist` setting drives the corner-entry aid (`TourMode.cpp` settings branch
  `ApplyPhysicsSettings`: `bBrakeAssistAid = Settings.bBrakeAssist`), not the emergency pedal-assist (always on in GT3Race);
  no settings UI for per-assist mode curves or wetness/weather; CLI lacks six assist flags on the settings branch.
- HUD: `TourDisplay` draws only a compact brake line `BRK/BAR/DISC/PAD/FLUID/FADE [ABS] [ASSIST]` (`TourDisplay.cpp:338-342`)
  and four tire load/heat boxes (`:345-361`); `FTourTelemetry` has only brake warning/ABS/assist flags (`TourDisplay.h:23-25`).
  No TC/ESC/VEC/LAUNCH indicators, no per-wheel ABS/lock/slip/omega, no EBD/vector telemetry display.
- Audio: `TourBrakeModes::UpdateAudioCues` produces squeal/grind/ABS pulse/fade/fluid cues (`TourBrakeModes.cpp:165-184`)
  but is called only in tests/perf harness (`TourBrakePerfTests.cpp:197-199`), not wired to `UTourAudioComponent`
  (`TourMode.cpp:961-970` publishes speed/gear/rpm/throttle/G/heave only); no TC/ESC/launch audio cues.
- FFB: `FfbNormalized` comes only from tire lateral force + aligning torque (`TourMode.cpp:889-899`; `TourSteering.cpp:58-61`),
  no ABS pulse or TC/ESC feedback force.
- Visual wheel spin uses `TreadMps` (`TourContact.h:805`; `TourMode.cpp:858-865`; `TourContactSim.cpp:347-353`), not
  `omega`, so lock/spin would still not show visually.

#### D — Testing/evidence: STRONG for braking/Step 1/Step 2 modules; gaps for assist integration

- Existing relevant test paths (module + production): `Drive.ActiveDefaults`, `Drive.Brake*` (15 paths in braking matrix),
  `Drive.Assists`, `Drive.Drivetrain`, `Drive.TractionLaunch`, `Drive.GearboxDifferential`, `Drive.TireModelV2`,
  `Drive.TireBrakeSim`, `Drive.TireProduction`, `Drive.ContactFootprint`, `Drive.PhysicsLoop`, `Drive.PhysicsCore`,
  `Drive.FrameRateStability`, `Drive.Validation`, plus gameplay gates (`Check.cmd`, Probe/LapTest/AutoDrive, straight
  captures, Ground/C4, manual 14-case). `Docs/BrakingTestMatrix.md:10-36` and `Docs/PhysicsProgram/Step02-ContactGeometryAndSurface.md:122-165`.
- Gaps: (1) no production-level test that `VectorLevel` changes torque split/yaw; (2) no production ABS-off lockup/steering-loss
  test (controller threshold test uses injected slip; stop test only `>=70 m` and finite); (3) no production per-wheel TC cut
  test or front open-diff/rear-independent-motor allocation test; (4) no split-μ/mixed-fraction full-vehicle ABS/EBD/ESC test;
  (5) no ESC sine-steer/lift-off/slalom test; (6) no production launch staging/repeatability test (module launch only, production
  neutral); (7) no settings/CLI contract test on main (settings branch has `TourSettingsTests`/`TourSettingsUiTests`, not yet
  merged); (8) HUD/audio cue module tests exist but production wiring is untested; (9) determinism digest covers Step 1 replay
  (`PhysicsLoop`) and stop digest (`BrakeStopSuite`), not new closed-loop assist state; (10) performance fuzz/rates cover braking
  modules but not a production wheel-DOF/assist plant; (11) telemetry column-count docs/tools disagree with merged main
  (255/213 documented vs 309/267 actual headers).

#### Modern racing-game reference patterns (qualitative; existing program research citations)

No vendor publishes complete assist-controller internals; the comparison below uses the public sources already collected in
[Step01-Research-CaseStudies.md](Step01-Research-CaseStudies.md) and [Step02-Research-ContactMethods.md](Step02-Research-ContactMethods.md);
it is a pattern check, not an invented numeric benchmark.

| Sim / source | Assist / physics pattern | Our status on merged main and target |
|---|---|---|
| rFactor 2 / Studio 397 | Physics-level traction-control and anti-lock systems; `ABSSampleRate` defaults to the physics rate (400 Hz in `Step01-Research-CaseStudies.md` [S7]) | Our ABS controller runs at 1/960 inner (good rate) but regulates a command-derived slip proxy; target measured wheel slip/omega at the inner rate (B0/B1). |
| ACC (Kunos) | 400 Hz critical components, wetness/temperature/off-line grip dynamics, per-car setup and FFB [A2] | We have wetness/surface tables and modules, but production passes only dominant surface + zero global wetness; target per-sample fractions/weather map and `TourBrakeMode=wet` wiring. |
| Gran Turismo 7 | Official assist-settings changes and tyre/suspension/kerb/aero updates; detailed assist internals undisclosed [S15]/[G4] | We have a settings shell (ABS/EBD/TC/ESC/Vector/Launch) but `VectorLevel`/`LaunchLevel` are inert and HUD/audio cues are not wired; target effective, observable controls. |
| iRacing | High-rate tyre force model; FFB/telemetry delivery is a separate bounded output contract [S1-S4] | Our FFB is tyre-align only and ABS/TC/ESC/launch audio cues are module-only; target bounded FFB/audio pulses + append-only telemetry/HUD. |
| BeamNG.drive | Per-node wheel/contact friction on wet/gravel/grass surfaces; fixed 0.5 ms physics; deterministic timing alone not a full determinism guarantee [B1-B2/S16-S18] | Our 1/960 fixed substeps are comparable; target per-wheel spin/lock with surface-fraction friction and explicit determinism digests for new state. |
| Forza Motorsport (2023) | Distributed 8-points/tire contact at 360 Hz [F1] | Step 2 already added distributed footprint contact; this workstream closes the remaining per-wheel force/assist dynamics gap rather than contact sampling. |

## 2. Architecture alternatives compared

### 2.1 Option definitions

**A — Full physical per-wheel rotational DOF replacing quasi-static `RelaxKappa` in production.**
Per wheel, keep `FWheelDynamicsState { omega, Tire, bLocked }` and integrate
`I_w * dω/dt = T_drive - T_brake - F_x(κ_m, α, μ, F_z) * R + T_rolling`, with `κ_m = (ωR - v)/max(|v|, v_floor)` clamped, using
the already-implemented `TourTire::StepWheel` substepping/backward-Euler damping (`TourTire.cpp:498-566`) and `EvaluateInternal`
friction-ellipse law (`:91-142`). ABS/TC/ESC/launch operate on measured `ω`/κ and real torques; locked wheels lose lateral
capacity in `FrictionEllipse` (tested `TourTireBrakeSimTests.cpp:66-80`). Motor allocation uses `ω*R` as motor speed; front open
diff splits torque equally; rear independent motors get independent torque/vectoring.

**B — Hybrid/observer wheel state coupled to calibrated force/request path.**
Keep the production calibrated force request/ellipse path as the nominal authority, but add explicit per-wheel `ω` state and
integrate the same rotational equation with a calibrated force-serving law: `ω`/measured slip drive ABS/TC/ESC/launch/telemetry;
nominal no-lock/no-spin driving reproduces the current force request exactly (flat-exact bypass), while lock/spin/saturation
transitions move longitudinal force to the post-peak/sliding branch and lateral capacity to the locked/spun branch. Front/rear
torque allocation is actuator-aware (open front pair, independent rear motors) and vectoring uses `VectorLevel`.

**C — Force-request coupling with a slip-tracking observer only (no force-law replacement).**
Keep `KappaTarget`/`RelaxKappa` and the existing force request unchanged; add an explicit wheel-speed observer (or slip-tracking
filter with the same `I_w` equation) to produce `measured_slip`, `omega`, `locked`, `spinning` for ABS/TC/launch/telemetry and
trigger saturation/steering-loss factors only when a lock/spin flag is asserted. This is the lowest-risk slice of B0.

**D — Keep production as-is and only wire existing modules/presets.**
No wheel state; connect `TourDrivetrain::Step` outputs (`DriveCut[4]`, `YawMomentRequestNm`, `LaunchScale`, presets) and
`TourSettings` levels to existing `TourAssists`/motor allocation, fix `VectorLevel`/`LaunchLevel`, add HUD/telemetry. Minimal
physics change; owner gap A remains open (ABS-off cannot lock; slip remains command proxy), and wiring two similar assist stacks
without a single plant risks double control and calibration drift.

### 2.2 Comparison table

| Criterion | A — full wheel DOF | B — hybrid observer + force serving (recommended) | C — observer only | D — wire modules as-is |
|---|---|---|---|---|
| Physical fidelity | Highest: emergent lock/spin/launch, real wheel speed, locked-wheel steering loss; open-diff spin; torque-led allocation | High for control/telemetry and lock/spin events; nominal force law stays calibrated; full torque-led dynamics deferred to B1 | Medium: wheels show lock/spin, ABS/TC use measured slip; nominal force response still request-driven; steering loss only if flag-gated | Low: still no wheel DOF; ABS-off/lock/spin remain proxies; fixes wiring/presets only |
| Implementation size / conflicts | New production state + call-site reorder in `UltraDrive`/`TourContact`; rewrite force/relaxation/lateral blend, regen/brake ordering, motor allocation, thermal; high conflict surface with settings branch (`TourSettings::ApplyPhysics`, `TourMode`); `TourTire`/`TourBrakeController` inputs mostly reusable | Additive `FAssistPlant` in `FVehicleState`; reuse `TourTire::StepWheel`/evaluator; adapter to `TourDrivetrain`; guarded force-serving branch in `TourUltra::Step`; keep settings fields untouched (low–medium conflicts) | Smallest production change: observer state + measured-slip plumbing + telemetry; low conflicts | Small wiring change but requires editing `UltraDrive`/`TourAssists`/`TourContact`; no new plant; conflicts low |
| Calibration / baseline risk | **High:** replaces calibrated force law. The overhaul rejected unlimited race-μ μ=1.44 launch (0–100 ~2.04 s, 0–200 ~5.45 s, 400 m ~8.95 s; `BrakingOverhaulPlan.md:754-757`); `TourTireBrakeSim` v2 bands are 100–0 29–37 m, 200–0 115–140 m (`TourTireBrakeSimTests.cpp:56-62`) vs active 26.9/102.1 m, so a full-DOF production default needs full recalibration and owner sign-off | **Low–medium for B0:** nominal straight/brake/corner follows legacy arithmetic via flat-exact gate; changes only when lock/spin/assist fires (expected: ABS-off stops longer and loses steering; ABS-on within documented ±1 m 100–0 / ±4 m 300–100 / ±0.02 s 400 m until recalibrated). **B1 medium–high** like A | **Low:** nominal force/braking/launch unchanged; only controller slip source changes (can be feature-flagged and retuned) | **Very low:** baseline preserved by construction; gaps remain |
| Determinism | Good if fixed substep; must include `omega`/tire state in digest; `StepWheel` already rate-stable 30–240 Hz | Good: deterministic explicit state in `FVehicleState`, fixed ordering, no hidden state/time/RNG; flat-exact branch reproducible; digest extension required | Good: same explicit observer state; adds fixed-step state | Good: existing deterministic modules; adding them may introduce new state/history that needs digest coverage |
| CPU (estimate) | 4× wheel integration + evaluation per inner substep ≈0.5–2 µs/substep (based on 0.123 µs stateful eval; 4 wheels + damping), ≈+6–16 µs/frame at 120 Hz/8 substeps, ≈+25–65 µs at 30 Hz/32 substeps; `StepWheel` internal substeps must stay 1 at 1/960 h (cap at 1 when h≤1/960; `TourTire.cpp:514-516`). Existing active contact callback p99 206–227 µs (budget 750) leaves room but must measure | Similar 4-wheel `omega` integration plus force-serving branch; expected +0.3–1.5 µs/substep in B0 (observer/controller), B1 approaches A; per-frame estimate under +10 µs at 120 Hz; measure on production callback and `TourValidation` | Lowest: observer + slip update ≈0.2–0.8 µs/substep | Negligible direct CPU; but wiring `TourDrivetrain::Step` (currently 0.110 µs standalone) into production adds allocation-free arithmetic and needs state |
| Test/evidence burden | High: retune/regress straight, stops, launch, corner, AutoDrive, manual, C4/Ground, rates, replay, owner feel | Medium–high: B0 adds new plant/assist tests and no-regression gates; B1 adds calibration study; re uses `StepWheel` tests | Medium: new measured-slip/lock tests + controller re-tune | Low–medium: wiring/preset tests; cannot evidence closure of physics gap |
| Settings/CLI compatibility | Must preserve all `ApplyPhysics` fields; risk of different semantics for levels; new switches needed | Good: honor exact fields; `VectorLevel`/`LaunchLevel` become real; additive rollback flags; keep settings branch contract unchanged | Good: same fields; no new modes required initially | Good: best compatibility, but sliders still only partially effective unless semantics fixed |
| Rollback | `-TourPhysicsCompat` only avoids it if kept out of active; otherwise feature flag `-TourWheelDynamics=off` | Two switches: `-TourAssistPlant=legacy|b0|b1` (or `bWheelObserver/bWheelForceServing`) + existing compat/brake mode | One switch (`bWheelObserver=false`) restores current path exactly | Existing flags only |

### 2.3 Why B (B0 first) wins, and what would make us choose A later

- **It closes the right gap at the right risk.** The owner's priority is physical/architectural fidelity (lock/spin/launch
  emergent, measured-slip ABS/TC/ESC, per-wheel actuation) without losing the hard-won braking/straight calibration. B0 gives
  real wheel state and meaningful ABS-off/lock/spin/lateral-loss behavior while keeping the calibrated nominal force request
  path bit-identical when no saturation/assist event occurs; it also fixes dead settings (`VectorLevel`, `LaunchLevel`) and
  wires one plant instead of duplicating `TourAssists` vs `TourDrivetrain`.
- **A is the long-term end-state, not a safe first slice.** `TourTireBrakeSim` proves `StepWheel` stability and lock behavior,
  but production also has the GT combined-slip blend (`UltraDrive.cpp:518-555`), active aero, launch envelope, regen/thermal
  coupling and two contact paths; replacing force generation at once would invalidate many calibrated gates simultaneously.
  B1 can evolve B toward A by making the force-serving branch authoritative behind the same state/interfaces.
- **C alone is insufficient** because the owner explicitly expects ABS-off lockup to be visibly/physically meaningful
  (force saturation/steering loss), not just a telemetry flag; B0 includes C's observer plus gated force saturation/steering loss.
- **D cannot satisfy owner gap A/C**, and makes the architecture harder to converge later (two assist controllers, no omega).

## 3. Recommended design and concrete first-pass slice

### 3.1 Target interfaces and state (additive, POD, no allocations)

Recommended new/extended structures (names indicative; preserve existing public names used by tests/docs):

```cpp
namespace TourAssistPlant {
    struct FWheelState {
        double OmegaRadS = 0.;        // integrated wheel speed, + = forward
        double SlipMeas = 0.;         // (omega*R - v)/max(|v|, floor), clamped
        double SlipPowerW = 0.;
        double LockSeverity = 0.;     // 0..1 smoothed |slip| beyond lock threshold
        double SpinSeverity = 0.;     // 0..1 smoothed drive spin beyond target
        double MotorTorqueNm = 0.;    // last applied drive/regen torque
        double BrakeTorqueNm = 0.;    // last applied friction+regen+ESC+handbrake
        double TireFxN = 0., TireFyN = 0.;
        double MotorTempC = 35., MotorDerate = 1.;
        bool bLocked = false, bSpinning = false;
        bool bObserverValid = false;
    };
    struct FVehiclePlant {
        FWheelState Wheel[4];
        double MotorTempC[3] = {35.,35.,35.};   // front, RL, RR
        double MotorDerate[3] = {1.,1.,1.};
        double LateralG = 0., YawAccelRadS2 = 0., RollRad = 0., RollRateRadS = 0.;
        double SteerRateRadS = 0., BrakePressureBar = 0.;
        double PackTempC = 35., PackDerate = 1.;
        double LastYawMomentNm = 0.;
        bool bInitialized = false;
    };
    struct FConfig {
        bool bEnabled = true;         // B0 plant on
        bool bForceServing = false;   // B1: measured-slip force serving; B0 gates by slip thresholds
        bool bLockSteeringLoss = true;
        bool bWheelTorqueLed = false; // B1 opt-in
        double WheelInertiaFrontKgM2 = 1.2, WheelInertiaRearKgM2 = 1.2;
        double LockSlipOn = .35, LockSlipOff = .12, SpinSlipOn = .20, SpinSlipOff = .08;
        double SlideLongScale = .82;  // matches TourTire::FParams::SlideGrip
        double LockLatScale = .15;    // bounded lateral capacity when locked/spun
        double ServoGainNPerSlip = 60000.; // calibrated later; B1 only
    };
}
```

Additive production state in `FVehicleState` (`UltraDrive.h:118-158`): `TourAssistPlant::FVehiclePlant Plant;`
`TourAssistPlant::FConfig PlantConfig;` and `PlantInput` fields (`Assist*` are already there: yaw/steer/sideslip;
add `AssistLateralG`, `AssistYawAccel`, `AssistRoll`, `AssistSteerRate` filled in `TourContact.h:681-696` and
`TourMode.cpp:820-835`). Reset both in `FVehicleState::Reset()`/`ResetCompat()`; include `Omega`/`SlipMeas` in any new
digest. This keeps settings-branch fields (`AssistConfig`, `BrakeControllerConfig`) untouched.

Extend `FContact` (`UltraDrive.h:51-64`) for surface/weather: `double SurfaceFraction[8]` (or `[TourTire::SurfaceCount]`
plus kerb/grass/offtrack when only Step-2 fractions exist), `double TrackTempC`, `double WaterFilm`, `double Wetness`
(already), `double MuScaleByKind[8]` optional. Keep default `SurfaceKind<0` behavior identical. `TourContact` already computes
per-sample `KindW[8]` for the footprint (`TourContact.h:559-570`) and `FContactPatchInfo` fractions; pass the weighted vector
into `FContact` and telemetry.

Extend `TourAssists` inputs (`TourAssists.h:45-53`) additively: `LateralAccelG`, `RollRad`, `RollRateRadS`, `YawAccelRadS2`,
`SteerRateRadS`, `BrakePressureBar`, `SurfaceMu`, `Wetness`, `WheelSpeedMps[4]`, `WheelOmegaRadS[4]`, `MeasuredSlipRatio[4]`,
`WheelSlipActive[4]`, `DriveMode`/`EscMode`. Keep old fields/defaults so existing module tests compile unchanged. Extend
`FConfig` with speed-scheduled tables (fixed small arrays, no TArray in callback state), `VectorLevel` consumed in `Step`,
`LaunchTargetSlipBySurface`/`LaunchHold/Stage`, `EscMode` (`Off/On/Sport`), and `TcFeedForwardGain/PiGains` matching
`TourDrivetrain::FTractionConfig` (`TourDrivetrain.h:217-235`).

### 3.2 Concrete first-pass slice, prioritized by impact/risk

**Slice 0 — foundation (highest impact, low risk):** add `TourAssistPlant` state/observer/telemetry, wire measured slip/omega,
add settings/CLI mapping, and preserve legacy arithmetic when disabled. Concretely:
- In `TourUltra::Step`, after loads/grip/surface effective μ and before controllers, predict/read per-wheel `OmegaRadS` from
  `VS.Plant.Wheel[I]` (init from `C[I].SpeedMps/R` on reset), compute `SlipMeas` with the same denominator/floor as
  `TourTire.cpp:509-510`; use `OmegaRadS*R` for controller `WheelSpeedMps` and `SlipMeas` for ABS/TC/EBD/ESC inputs.
- Keep `VS.Tire[I].RelaxKappa`/current force branch as the nominal path (`bForceServing=false`, no lock/spin event → exact
  same expressions as today); route new path only when `VS.PlantConfig.bEnabled && (lock/spin/assist event)` or B1 flag.
- Integrate `omega` after the applied drive/brake torques are known (see §3.3) with a bounded 1-step Euler or reuse
  `TourTire::StepWheel` with `H` (substeps≤1 at 1/960). Add telemetry fields; rollback `-TourAssistPlant=legacy` /
  `FVehicleState::bAssistPlant=false` and existing `-TourPhysicsCompat`.

**(a) Production wheel-spin/lockup coupling (first pass B0; B1 later):**
- State/equation: `I_w * dω/dt = T_drive - T_brake - sign(ω)*T_roll - F_x R` with `I_w` 1.2 kg·m² default (same as
  `TourTireBrakeSim::FSimConfig::WheelInertiaKgM2`, `TourTireBrakeSim.h:40`); use backward-Euler tire-slope damping as
  `TourTire.cpp:532-549` to remain stable at 1/960 and 30–240 Hz outer rates. At standstill, brake torque holds `ω=0` via
  candidate sign clamp (`TourTire.cpp:540-544`); reverse roll sign follows `C[I].SpeedMps<0` existing branch.
- ABS-off (`TourBrakeControllerConfig.Abs.bEnabled=false` or `-TourABS=0`): controller scale stays 1; wheel decelerates under
  friction+regen+handbrake torque; when `SlipMeas` exceeds lock threshold and brake torque > peak torque, `bLocked=true`,
  `omega→0`, longitudinal force transitions from calibrated peak (`GripN*SlipShape`/request cap) to sliding branch
  (`SlideGrip=.82` or calibrated lock force), lateral capacity scales down by calibrated `LockLatScale`/`FrictionEllipse`
  (locked wheel lateral loss evidence in `TourTireTests.cpp` / `PhysicsOverhaulResults.md:64`), and `TourBrakeSurface` receives
  real `|SlipMeas|` so flat-spot growth (`TourBrakeSurface.cpp:176-188`) and steering loss become live. Release when brake
  pedal drops and `|SlipMeas|` decays, restoring capacity smoothly (no discontinuous snap; reset lock on standstill).
- ABS-on: controller now sees measured slip + true `WheelSpeedMps`; it should hold longitudinal slip around target without lock
  (`TourBrakeController.cpp:314-382`); keep the existing capacity feed-forward as initial calibration and tune
  `FAbsConfig.TargetSlip/FeedbackGain/ReleaseRate` against baselines. `bLocked` telemetry becomes meaningful; `bThresholdMode`
  is exposed as an explicit manual/threshold setting or future `-TourABS=threshold`.
- Launch/spin: TC/launch see measured drive slip; lock/spin flags/slip power drive telemetry, HUD and flat-spot/thermals.
- Calibration guardrail: with `bForceServing=false` and no lock/spin/assist trigger, the nominal force path stays identical; with
  ABS-off lock active, expect ABS-off stops longer than ABS-on (standalone `TourTireBrakeSimTests.cpp:79` requires >0.5 m and
  locked omega ratio<0.05); production active ABS-on stop gates remain `CheckActiveGates` (`TourBrakeValidation.cpp:388-401`).
  If any baseline gate fails, keep B0 observer/telemetry but leave `bForceServing=false` until retuned; document before/after.

**(b) Per-wheel TC (feed-forward + PI) and tri-motor rear torque-vector allocation:**
- TC architecture: move/align with `TourDrivetrain::Step` reference (currently `:922-980`): per-wheel `SlipEst` from
  `Plant.Wheel[I].SlipMeas`; target clip `TcTargetSlipRatio` scheduled by speed/surface/gear and mode; feed-forward cut uses
  known nominal force `(BaseNomForce - BrakeN)/GripN`; PI trims residual error; per-wheel cut state with independent
  rise/fall slew (`CutRiseRatePerSec=16`, `CutFallRatePerSec=6`, `MaxCut=.95` defaults in `TourDrivetrain.h:217-228`);
  `TcLevel` scales authority; brake/low-speed gates; Off/level=0 exact neutral. Actuator mapping for SU7 Ultra:
  - **Front (open differential, one motor FL+FR):** motor torque split equally left/right; per-wheel motor torque cuts cannot act
    on one front wheel only. Apply axle torque cut as the weighted/max of FL/FR cuts (choose max for intervention safety, or
    min-force-preserving average documented), and allow individual front brake-based TC/ESC trim through `EscTorqueDeltaNm`
    if needed; wheel dynamics (B0/B1) models the resulting front wheel spin/open-diff behavior.
  - **Rear (independent RL/RR motors):** independent per-wheel torque cut `DriveCut[2]`/`DriveCut[3]` applied directly to
    each rear motor; TC can cut one rear wheel independently; no brake cross-talk required in first pass.
  - **Drive budget:** per-motor torque remains limited by motor torque map (`FrontMotor/RearMotor`, `UltraDrive.h:41-42`),
    `WheelBudget` DC share/SOC/burst (`UltraDrive.h:44-49`; `UltraDrive.cpp:179-181`), per-wheel capacity and vector request;
    keep total `AppliedDriveN - BrakeN - RollingN == ΣFx` identity (`UltraDrive.cpp:609-619`).
- Tri-motor rear torque vectoring: add `VectorLevel` (0..1) and yaw moment request from ESC/driver-mode into production
  allocation. Desired yaw moment `M_z` converts to rear force bias `ΔF = M_z/(2*HalfTrackM)` (same form as reference
  `TourDrivetrain.cpp:1004-1023`, `HalfTrackM=.85` default `TourDrivetrain.h:315`); apply `T_RL = T_base + ΔF*R`,
  `T_RR = T_base - ΔF*R` bounded by each motor map, wheel capacity, `MaxCut`, total demand and DC budget; positive yaw moment
  biases left wheel more (right turn) as reference; front open diff remains symmetric; `VectorLevel=0` or Off mode = `ΔF=0`
  exactly. Apply yaw-moment request from ESC plus optional driver-mode sport/race bias (tunable presets, default symmetric).
- Thermal/SOC limits: add `MotorTempC[3]`/linear derate proxy (e.g., heat from `T^2*ω`/`I^2` loss proxy, cool with speed, derate
  start/end settings; exact values calibrated in follow-up, not invented here) and optionally pack thermal (`TourDrivetrain::
  FEnergyConfig` has all fields but `bThermalEnabled=false` by default; `TourDrivetrain.cpp` tests cover it). Keep `FBattery`
  SOC/peak/burst behavior exact when derates=1; derates only under sustained stress (document thresholds in calibration guide).
- Drive-mode/assist-level presets: use one config source. Preserve `TourSettings::ApplyPhysics` fields as authoritative
  overrides: after `ApplyPhysics` sets `TcLevel/EscLevel/VectorLevel/LaunchLevel`, the plant reads those exact values; optional
  `-TourDriveMode=comfort|sport|race|wet|off` seeds the `ForMode`/`Preset` table before slider overrides (if no explicit
  settings override), not replacing them. Preserve mode ordering tests (`TourAssistsTests.cpp:20-44`,
  `TourDrivetrainTests.cpp:427-468`). `Off` must produce zero cuts/vector/launch/brake-delta.

**(c) Richer ESC / vectoring / launch / EBD behavior:**
- Inputs/estimator: add to `TourAssists::FInput` and fill from `TourContact`/`TourMode` body state: `LateralAccelG`
  (from `V×W` right component / `(F_lat/M)/g`), `RollRad/RollRate`, `YawAccelRadS2` (filtered derivative of yaw rate),
  `SteerRateRadS` (derivative of `AssistSteerRad`), `BrakePressureBar` (front mean), `SurfaceMu`/`Wetness`, per-wheel
  `MeasuredSlipRatio`, `Omega/OmegaRef`. First-order filters with fixed `Dt` and deterministic init; no `TArray`/alloc.
- ESC modes and speed scheduling: add `EEscMode {Off, On, Sport}` or map `EscLevel` + `EscMode`; thresholds/gains scheduled by
  speed (e.g., piecewise-linear fixed tables `SpeedBreakpoints[]`, 4–5 points) and surface μ (lower μ → earlier intervention,
  reduced max moment to avoid over-correction); yaw acceleration/sideslip-rate damping terms; deadband/min-speed preserved
  (`TourAssistsTests.cpp:156-166`); `Off` exactly neutral. Keep yaw-rate target `V*tan(δ)/(Wb+K*V²)` (`TourAssists.cpp:94-101`)
  and existing sign convention; bound `EscMaxYawMomentNm`.
- Brake-based ESC/vectoring at pedal 0 and ABS coordination: produce explicit `EscBrakeRequestNm[4]` (torque at wheel) separate
  from `Hyd.TorqueAtPressureNm`; convert requested yaw moment to left/right brake torque (`Force=M_z/Track`, torque `*R`), choose
  front/rear share by config and availability; clamp per-wheel by (a) tire capacity remaining (combined with lateral
  `Capacity[I]`), (b) hardware maximum pressure/fade/thermal (`Hyd.LinePressureBar`, `CombinedFade`), (c) `MaxEscDeltaNm`,
  (d) slew/duty limits and (e) ABS state; add ESC pressure into `PressureBar` telemetry (currently only ABS-modulated hydraulic
  pressure), step thermal power from total friction including ESC, and let ABS/EBD account for ESC torque in total request when
  pedal >0; at pedal 0 allow ESC brake torque through the dedicated path (do not gate ABS on `PedalEff>.01` for ESC-induced
  slip; use a separate ESC-ABS window or bound by capacity). Simultaneously reduce regen torque when ESC/TC intervenes (add
  `RegenScale` handshake-like limit from plant to controller; reference `TourDrivetrain::FAssistHandshake::RegenScale`,
  `TourDrivetrain.h:265-272`).
- Launch: unify `TourAssists` and `TourDrivetrain` launch state into one production state machine with explicit stages
  `Inactive/Staging/Armed/Ramping/Full/Aborted/Completed` (reference enum `TourDrivetrain.h:249-260`), holding brake at
  standstill, arming on throttle >~0.9 with brake >~0.2 or explicit staging input (define control contract: current production
  arms when `Gas>.9 && Stop<.05 && Speed<1`, `UltraDrive.cpp:207`; keep that default for automatic launches and add staging/hold
  when handbrake/threshold input is available), ramp initial torque/ramp time per mode, target slip scheduled by surface
  μ/wetness and axle, abort on sustained overslip/brake/reverse/low-μ, completion at end speed, counters/telemetry; keep launch
  traction envelope `LaunchEnvelope` as master calibration cap so 0–100/0–200/400 m baseline stays within `PhysicsBaseline.json`
  tolerances; in `ProductionGT` either keep neutral ramp for calibration or use slip-controlled ramp with explicit evidence.
- EBD: replace single axle front share with per-wheel allocation:
  1. Compute per-wheel `CapTorque[I] = Capacity[I]*R` (already combined-slip/lateral/thermal scaled) and hardware max torque from
     hydraulic/fade;
  2. Compute desired front/rear axle share from total capacity share and combined-load transfer (load sensitivity), clamped
     `MinFrontShare..MaxFrontShare`; keep slew;
  3. Allocate per-wheel targets `T_req[I] = share_axle * Total * CapTorque[I]/ΣCap_axle` (bounded by hardware and capacity),
     trimming per-wheel to avoid lock when slip approaches target (EBD-ABS coordination); split-μ/kerb per-wheel μ enters
     `Capacity[I]` and `SurfaceMuScale[I]`;
  4. On asymmetric fade/fluid pressure, reallocate within axle and across axles while preserving yaw stability (document
     grace limits); if front fade reduces front capability, EBD may shift rear within clamp and reduce total torque, never
     exceed rear capacity; `Ebd.bEnabled=false` restores fixed `BaseFrontShare`.
- Handbrake: thread an explicit `Handbrake` input through `FControls`/`FContact`/`TourUltra::Step`/brake controller (rear-only,
  bypasses ABS as module does), bind a key/cursor in `TourMode`/`TourManual` (not in first code slice unless UI is approved);
  wheel dynamics makes rear lock/drift visible.

**(d) Surface/weather coupling from Step 2 per-sample fractions and wet/dry maps:**
- At `SolveClassifiedFootprint`, compute per-wheel weighted fractions for dry/wet/kerb/grass/gravel (extend `KindW[8]` already
  present at `TourContact.h:559-570`; `FContactPatchInfo` currently logs kerb/grass/offtrack, extend to `surface_wet_frac`,
  `surface_gravel_frac`, `surface_painted_frac` etc. additively), and pass `SurfaceFraction[]`, `Wetness`, `WaterFilm`,
  `TrackTempC` in `FContact`. On the straight path, compute equivalent fractions from `Patches[I]` (dry/grass/kerb as today).
- Effective per-wheel tire properties: weighted `Mu_k` (using `TourTire::SurfaceMu(kind, wetness, temp)` / compound surface
  table), rolling resistance, relaxation scale, thermal grip profile, and brake-surface `MuScale`/debris/flatspot. Use weighted
  μ/rolling before `GripN`/`Capacity`/`CombinedForcesRequest`; pass weighted μ scale into ABS/EBD/ESC/TC surface scheduling.
  Add route/weather map (dry/wet/standing water per station/weather state; not present in `TourMode`/`FControls` today,
  `TourContact.h:40-43`) and wire `-TourBrakeMode=wet`/settings wet mode to set `Wetness`/`Surface` in `FVehicleState` and
  `FControls` (current profile fields are unused, `TourBrakeModes.cpp:61-75`, `TourMode.cpp:151-172`).
- Calibration guard: if all fractions are dry asphalt with wetness 0 (the flat track case), execute the existing scalar path
  bit-for-bit; `dry_surface` fast path must preserve current active straight/brake/AutoDrive captures. Surface fraction
  blending/7–8 class material table is otherwise shared with Step 2/Step 5 scope (`ProgramPlan.md:32`; Step 2 delayed full
  mixed-surface blending, `Step02-ContactGeometryAndSurface.md:179`), so implement the interface and dry-exact path first,
  then enable full mixing with evidence.

**(e) Telemetry/HUD/audio/FFB observability and settings/CLI contract:**
- Telemetry: append after current real tail (`power.csv` after per-wheel brake columns in `TourPowerLog.cpp:66-67,181-188`;
  `telemetry.csv` after per-wheel brake columns in `TourRecording.cpp:112-113,229-235`). Suggested additive fields:
  - Aggregate: `assist_plant_mode` (legacy/b0/b1), `assist_esc_mode`, `assist_launch_stage`, `assist_launch_target_slip`,
    `assist_launch_timer_s`, `assist_vector_yaw_Nm`, `assist_tc_active_wheels`, `assist_esc_brake_total_Nm`,
    `motor_temp_front_C`, `motor_temp_rl_C`, `motor_temp_rr_C`, `motor_derate_min`, `weather_wetness`, `weather_water_film`.
  - Per wheel: `wheel_omega_rad_s`, `wheel_speed_mps` (omega*R), `slip_measured`, `wheel_locked`, `wheel_spinning`,
    `tc_cut`, `drive_torque_Nm`, `brake_torque_Nm` (authoritative total incl. ESC/regen), `esc_brake_delta_Nm`,
    `regen_torque_Nm` (single-source), `motor_torque_Nm`, `motor_temp_C`, `surface_dry_frac`, `surface_wet_frac`,
    `surface_kerb_frac`/`surface_grass_frac` (already exist; keep order), `surface_gravel_frac`, `surface_painted_frac`.
  - Keep existing columns/order/meaning unchanged; update `Docs/BrakingTelemetry.md` and `Step02` docs to the actual
    309/267 base; add a header-alignment test that compares writer count to expected constant.
- HUD: add fields to `FTourTelemetry` (`TourDisplay.h:9-39`): per-wheel `AbsActive/Locked/SlipMeas/Omega/TcCut`,
  aggregate `TcActive/EscActive/VectorActive/LaunchStage/LaunchScale/EbdActive/MotorDerate/SurfaceWet`; draw a compact
  assist strip/telemetry page in `TourDisplay.cpp` near the brake line (`:338-342`) without removing existing brake/tire
  readouts; populate from `Powertrain`/`TireState.Plant` in `TourMode.cpp:948-959`; ensure HUD reads only telemetry, never
  feeds back physics (`TourDisplay.h:8`).
- Audio/FFB: wire `TourBrakeModes::UpdateHud`/`UpdateAudioCues` into production `ATourDriver` (currently tests only,
  `TourBrakePerfTests.cpp:197-199`) and add TC/ESC/launch/ABS pulse cues to `Sound` (`TourMode.cpp:961-970`); extend
  `UTourAudioComponent` publish struct additively; FFB: add bounded ABS pulse/TC/ESC torque cue to `FfbNormalized`/steering
  torque computation (`TourMode.cpp:889-899`) after owner tuning; keep `TourSteering::FeedbackFromTire` pure module behavior.
- Settings/CLI compatibility map (exact contract preserved):
  - `TourSettings::ApplyPhysics` (`orca/settings-page:.../TourSettings.cpp:964-993`) currently: compat -> `ResetCompat()`;
    active -> `Reset()`, optional `BrakeMode` profile if != race, then
    `Abs.bEnabled=Settings.bAbs`, `Ebd.bEnabled=Settings.bEbd`, `AssistConfig.TcLevel=Settings.TcLevel`,
    `EscLevel=Settings.EscLevel`, `VectorLevel=Settings.VectorLevel`, `LaunchLevel=Settings.bLaunchControl?1:0`.
    New plant reads those exact fields (`VS.PlantConfig`/controllers) after `ApplyPhysics`; do not rename/replace them.
  - INI keys unchanged: `[Physics] Mode/GripScale`, `[Brakes] Mode/Assist/ABS/EBD`, `[Assists] TC/ESC/Vector/Launch`
    (`orca/settings-page:.../TourSettings.cpp:360-384`). `Validate` clamps TC/ESC/Vector 0..1
    (`.../TourSettings.cpp:618-635`) and defaults match `ProductionGT` (.25/.35/.30; launch on).
  - CLI: keep existing branch flags; add additive `-TourABS=0|1`, `-TourEBD=0|1`, `-TourTC=<0..1>`, `-TourESC=<0..1>`,
    `-TourVector=<0..1>`, `-TourLaunch=0|1` parsed into the same fields (document that settings branch currently has no
    such parser; `ParseCommandLine` at `.../TourSettings.cpp:789-926` only handles physics/brake mode/brake assist/grip).
    Add `-TourAssistPlant=legacy|b0|b1`, `-TourWheelDynamics=0|1`, `-TourSurfaceMix=0|1` as rollback/validation switches.
  - Brake mode wetness: either fix `ApplyPhysics`/`TourMode` on merge to copy `Profile.Wetness/Surface` into vehicle/controls
    (recommended, preserving field names) or document Wet as compound/controller-only until weather map lands; test both paths.
  - Automated captures must stay deterministic: settings branch ignores saved INI when automated (`Cli.bIgnoreUserSettings`,
    `.../TourSettings.cpp:789-926`), preserving existing straight/Check captures unless flags/settings explicitly passed.

### 3.3 Loop and substep integration ordering (where in `UltraDrive::Step`)

Keep the existing `TourContact` outer structure (contact geometry → loads → `TourUltra::Step` → forces → ledger → advance).
Inside `TourUltra::Step` use this deterministic order each inner substep:

```
(0) TourContact: footprint/loads/slip angle + surface fractions/weather -> FContact[4]
(1) Aero Step + battery limit/budget (existing)
(2) Surface/weather weighted mu/rolling/relaxation -> GripN/Capacity (dry-exact fast path)
(3) Plant inputs: read/advance estimator (lat G, roll, yaw accel, steer rate, brake pressure)
    + wheel omega/slip prediction from previous Plant state (first substep init from speed/R)
(4) Mode/launch pre-state: staging/armed/ramp scale, drive-mode torque scale, demand
(5) Speed/load-dependent assist targets (TC/ESC/launch target slip)
(6) Brake controller Step: pedal -> EBD per-wheel -> ABS using measured slip/omega*R
    -> ESC/vectoring brake request (pedal>=0, capacity/pressure/duty/thermal limits)
    -> regen blend (single source, handshake regen scale)
(7) Assists Step: TC per-wheel feed-forward+PI, ESC yaw/sideslip/roll/yaw-accel, launch cuts,
    vector yaw request; map per-wheel DriveCut to actuators (front pair vs rear independent)
(8) Motor allocation: per-unit motor torques from actual omega*R (front open diff equal split;
    rear independent + vector bias); SOC/burst/motor-temp derate/limits; per-wheel tc cuts;
    regen displacement in same pass as brake controller; force budget identity
(9) Wheel dynamics/force serving: integrate omega (I_w*domega/dt = T_drive - T_brake - Fx*R - roll);
    compute measured slip; nominal path stays legacy unless lock/spin/force-serving; apply
    sliding/drop-lateral capacity on lock/spin; compute Fx/Fy/AlignTorque; update tire
    relaxation/thermal/wear and brake thermal from actual friction power (+ESC/handbrake)
(10) Telemetry/state: fill Output/Plant, AppliedDriveN identity, pack advance, writes
```

Rationale for controller-before-wheel-integration: production controllers run once per inner substep; using the current
`Plant.Wheel[I].Omega` (previous substep) for measured slip introduces ≤1/960 s lag, is deterministic, avoids an algebraic
loop, and is well below ABS/TC timescales (ABS release rate 35/s; TC slew 16/s). If closed-loop lag is measurable in B1,
add one fixed predictor-corrector pass using the substep-start torques, not extra iterations that depend on branch outcomes.
No physics time-step change: `PlanSubsteps`/1/960 contract stays (`TourPhysicsCore.h:24-33`). The straight path (`TourMode.cpp:835`)
calls the same `TourUltra::Step` and gets the same plant; `TourContactSim` carries `FVehicleState` through callback feedback
(`TourContactSim.cpp:161,200-202,240,281`), so new state must be copied/reset there (`Invalidate`/`Reset` at `TourContactSim.cpp:356-369`).

### 3.4 Calibration guardrails and flat-exactness

1. **Two-tier behavior:** `legacy` (current math, exact) vs `b0`/`b1`; `b0` uses observer/controllers but executes current force
   expressions whenever no lock/spin/saturation flag is active; `b1` uses force serving measured slip. `-TourPhysicsCompat` /
   `ResetCompat` always runs legacy compat exactly; stateless `Step`/`Solve(...,nullptr)` unchanged.
2. **Protected baselines/numbers (must pass before merge):** `Docs/PhysicsBaseline.json` active tolerances (0–100 ±0.03 s,
   0–200 ±0.05 s, 400 m ±0.02 s, trap ±0.8, peak ±1.0, 100–0 ±1.0 m, 200–0 ±3.0 m, 300–100 ±4.0 m, 300–0 ±5.0 m);
   `Docs/PhysicsBaselineCompat.json` compat tolerances (0.02/0.03/0.01/0.5/0.5/0.15/0.5/3/4); stop gates 170–200 m/≥1.55 g,
   190–235 m, 88–112 m, 23–30 m (`TourBrakeValidation.cpp:388-401`); ActiveDefaults bands (`TourActiveDefaultsTests.cpp:42-79`);
   AutoDrive 2-lap ≤145 s clean (`TestRacingDriver`); straight captures 30/60/120/240 fixed and compat; Ground/C4.
3. **No hidden grip/tolerance tricks:** assists remain torque/brake/yaw-delta interventions, never hidden μ multipliers
   (`TourAssists.h:12-16`); no tolerance widening without explicit owner re-baseline record with before/after evidence.
4. **Force/energy/ledger identities:** `AppliedDriveN - BrakeN - RollingN == ΣFx` (`BrakeTelemetry.md:139-140`);
   battery identity `dc_kW - 2 - drive_kW/(0.97·0.928) + 0.8·regen_kW == 0` (`BrakeTelemetry.md:141`); grip circle per wheel
   (`hypot(fx,fy) ≤ grip_N + 0.01`, `BrakeTelemetry.md:143`); ledger validates (`TourContact.h:138-163`).
5. **Determinism:** all new state POD in `FVehicleState`/`Plant`, constant substep, no `FMath::Rand`, no wall clock/UObject/Win;
   add new fields to replay hash/digest tests; reproducible across 30/60/120/240 Hz and repeated runs.
6. **Rollback switches:** `bAssistPlant` / `-TourAssistPlant=legacy` (one switch back to current), `bWheelObserver=false`,
   `bForceServing=false`, `bSurfaceMix=false`, existing `-TourPhysicsCompat`, `-TourContactLegacy`, brake-mode/ABS/EBD flags.
   Each switch must be test-covered and documented in README/owner commands.

### 3.5 Deliverable boundary: safe in this implementation pass vs numbered follow-ups

**Safe in the first implementation pass (after lead approval; this audit itself changes no code):**
- B0 plant observer + measured slip/omega state and telemetry; flat-exact legacy bypass; settings/CLI mapping (exact fields);
  ABS-off lock → sliding force/steering loss/flat-spot; ABS-on measured-slip regains lock-free cycling; per-wheel rear TC and
  front axle TC mapping; rear independent torque vectoring with `VectorLevel`; ESC expanded inputs/modes + pedal-0 brake delta
  coordination + regen reduction; unified launch stages with surface-μ target slip (calibration-neutral default); per-wheel
  EBD with combined load/fade/split-μ; Step-2 surface fraction + weather interfaces with dry-exact fast path; HUD/audio/FFB
  wiring; focused tests/benches/perf/determinism; telemetry column-count correction and append-only columns.

**Numbered follow-ups (do not force into first pass):**
1. **B1 full wheel-DOF force serving** (measured-slip tire law replacing request/ellipse blend, torque-led ABS/TC/launch,
   open-diff wheelspin, front/rear brake-regen single-source ordering), full calibration/retune and AutoDrive/manual owner feel.
2. **Full generalized drivetrain integration**: gearbox/shift cut, LSD/locked/vectoring across all powertrains, motor and pack
   thermal, `TourDrivetrain::Step` as sole motor allocator (replace duplicate production allocation) — aligns with ProgramPlan
   Step 7.
3. **Full mixed-surface material table and route/weather map**: 7–8 surface classification from track, wet/dry/standing water,
   painted/gravel/debris, per-sample friction blending and planner/AutoDrive weather recalibration — aligns with Step 2/5.
4. **Assist calibration library and drive-mode UI**: mode curves/speed schedules per Comfort/Sport/Race/Wet/Off and surface,
   owner feel tuning, staging/hold control bindings (handbrake/buttons), audio assets and FFB tuning.
5. **HUD/telemetry polish and tooling**: dedicated assist telemetry page, plots/analysis gates, column update in
   `ForceGraphReport`/capture tools, docs synchronization; owner physical sign-off.
6. **A opt-in research mode**: full `StepWheel` production mode behind `-TourWheelDynamics=full` for A/B study, using B1
   state/interfaces; only promote to default with evidence.

## 4. Validation plan (integrated full-vehicle tests/benches, quantitative gates)

### 4.1 Test/bench matrix

| # | Scenario / bench | Method / harness | Quantitative acceptance criteria | No-regression requirement |
|---:|---|---|---|---|
| 1 | ABS on/off emergency stop (100→0, 200→0, 300→100, 300→0) | `TourBrakeValidation::RunStop` through production `SolveClassified`; also steering variant with yaw/offset; compare `Abs.bEnabled` true/false | ABS-on gates unchanged: 300→100 170–200 m & ≥1.55 g (target ≤198 m ≥1.6 g), 300→0 190–235 m, 200→0 88–112 m, 100→0 23–30 m, no lock flag (`TourBrakeValidation.cpp:388-401`; `TourBrakeStopTests.cpp:57-68`); ABS-off: wheel locks (`omega` ratio <0.05, `|slip|` >0.8) and stops ≥0.5 m longer than ABS-on at 100→0; finite/stable; straight drift <0.05 m until lock allowed, lateral/steer loss measurable | Active/compat straight captures within `PhysicsBaseline*.json` tolerance; stop digest deterministic; 30/60/120/240 spread <3 % (`TourBrakeStopTests.cpp:79-113`) |
| 2 | ABS-off straight/steer lockup | `RunStop`/new steer-stop harness with ABS off, moderate/full brake, steering input; production plant observer | `bLocked` true on sustained slip; longitudinal force moves to sliding branch (≈0.82 of peak or calibrated); lateral/steering capacity reduced (locked vs free rolling lateral force drop, cf. `PhysicsOverhaulResults.md:64`); flat-spot grows only under lock (`TourBrakeSurface.cpp:176-188`); release recovers capacity monotonically; no NaN | No lock/flat-spot in ABS-on stops; compat unchanged (no plant); no hidden grip scale |
| 3 | Combined-slip trail braking | Corner brake bench (`TourPhysicsBench`/new `RunCornerBrake`) at 25–40 m/s, steer 2–5°, brake ramp, ABS on/off; active FrictionEllipse vs compat | Lateral force under braking < coast lateral force (friction ellipse trade-off already tested `TourActiveDefaultsTests.cpp:81-119`); decel within physical range; yaw/sideslip bounded and no spin/crash across rate sweep 30–240 Hz; ABS-off lock degrades steering as expected | `ActiveDefaults` combined-slip/force identity/corner band `.75–1.05 g` unchanged; AutoDrive clean |
| 4 | Split-μ and mixed-surface ABS/TC/ESC | Flat/surface harness with FL/FR different μ (dry/wet or dry/ice surrogate via `SurfaceMuScale`/surface fractions), stop/accel/sine steer; `TourBrakeStopTests` wet/kerb/grass/gravel path (`:206-235`) | Per-wheel ABS targets differ with μ (split-mu gain) and EBD/ESC apply corrective yaw moment with correct sign, bounded moment; stop straight/no spin; surface stop ordering dry < wet < gravel < grass? (documented ordering: dry 27.65, wet 35.08, gravel 60.74, grass 72.92 m? 100→0 results `BrakingResults.md:247-255`; tests require wet 1.15–1.70× dry and ordering `TourTireProductionTests.cpp:84-102`); per-sample fraction blend sums to dry-exact | Dry flat path bit-identical to current; no changes to contact footprint/Ground/C4; compat unchanged |
| 5 | Wet/dry mode maps | `TourBrakeModes::ForMode(Wet)` profile + weather map into `FControls`/`FVehicleState`; straight captures `-TourBrakeMode=wet`; planner `TourBrakePlanner` env | Wet mode sets wetness/surface and wet compound; 100→0 lengthens 15–70 % (`TourBrakeStopTests.cpp:228-230`); wet 300→100 > dry and finite/stable; planner wet stop > dry +20 m (`TourBrakeModesSurfaceTests.cpp:336`); no hydroplane instability; dry mode = active baseline | Dry race capture baseline unchanged; BrakeMode road/sport/endurance ordering preserved (`TourBrakeModesSurfaceTests.cpp:20-56`) |
| 6 | TC corner-exit per-wheel spin | Plant bench: rear independent motors, low-μ/one-side-slip × throttle, corner-exit sweep; log per-wheel `tc_cut`, `omega`, `slip_measured`; compare TC level 0/.25/.45/.9 | TC cuts per wheel (RL/RR independent; front open-diff axle cut) with rise/fall slew bounds (`TourDrivetrain.h:217-228`); measured slip held near target (target .08–.12 by mode), recovery re-applies torque; brake/Off gates exact zero; off mode zero cuts; wet cuts ≥ race on same low-μ input (`TourDrivetrainTests.cpp:1053-1067`) | `TourAssists`/`TourDrivetrain` module tests pass; straight launch/0–400 m unaffected at calibration defaults; force/grip identities hold |
| 7 | ESC sine-steer / lift-off / slalom | Full-vehicle bench (`TourPhysicsBench` slalom/step-steer extended + new sine/lift-off) at 25–70 m/s; ESC Off/Sport/On levels; log yaw error/moment/brake deltas | Yaw moment sign corrective for understeer/oversteer, bounded ≤ `EscMaxYawMomentNm`; no intervention inside deadbands/Off; lift-off/slalom yaw/sideslip bounded and lower with ESC on vs off (quantify e.g. peak sideslip/overshoot reduction target set in test after calibration, no invented value); pedal-0 ESC brake deltas work and stay within pressure/capacity/thermal limits; stable across 30–240 Hz | Straight-line no ESC intervention (existing `BrakingDiagnosis`/ActiveDefaults), baseline captures unchanged; Assist Off neutral |
| 8 | Torque-vector cornering | Steady corner + throttle ramp with rear independent motors; compare VectorLevel 0/.3/1; log `VectorYawMomentNm`, per-motor torque, yaw/steer | `VectorLevel=0` symmetric torque (`|Mz|<1e-6`, cf. `TourDrivetrainTests.cpp:961`); level>0 produces monotonic bias/yaw moment with correct sign, bounded by capacity/motor/SOC; total force identity holds; no wheelspin/lock instability; no drive vectoring under braking (`Gas<=.01` gate) | Off mode neutral; straight acceleration symmetric; TC/ESC combined tests pass |
| 9 | Launch 0–100 repeatability / staging | Production launch bench (`RunLaunchBenchmark`, fixed tick) with armed/unarmed/Off, Wet/surface low-μ, stages/log; `TourTireBrakeSim`/stop harness | Armed launch enters Ramping→Full (or abort), scale monotonic/bounded, repeat runs identical (module repeat diff 0, `TourAssistsTests.cpp:188-195`; reference `TourDrivetrainTests.cpp:1070-1133`); 0–100 within `PhysicsBaseline.json` ±0.03 s (currently 2.382 s), 0–200 ±0.05 s, 400 m ±0.02 s, trap/peak tolerance; abort on sustained overslip/low μ latches and clears on disarm; Wet/Off no launch; settings Launch=0 disables arming/ramp; staging/hold holds car then releases cleanly | Straight baseline exact/tolerance; TC/ESC states reset on ReturnToGrid; no launch on wet/Off; deterministic |
| 10 | EBD/fade interaction | Stop harness repeated stops (`10×100→0`, `6×300→100`) plus asymmetric hot-pad setup and split-μ; log per-wheel EBD/thermal | Repeated stop gates unchanged (`BrakingResults.md:226-245`): last/first ratio ≤1.15, 10-stop ratio 1.000, 6×300→100 ratio 1.004, fade detected min ≤.98 then recovery to 1.000 after 180 s; EBD share stays .55–.76, per-wheel caps respect capacity/hardware/fade; hot vs cool brake force reduced; no lockout/warnings regression | `TourBrakeStopTests.cpp` active/compat gates; `TourActiveDefaults` hot fade test (`:140-160`); rate robustness |
| 11 | Presets ordering / settings contract | Module tests + new production settings test using `TourSettings::ApplyPhysics` on a `FVehicleState` copy (build settings code on merge) | Mode ordering Wet>Comfort>Sport>Race>Off for TC/ESC/Vector; target slip Wet<Comfort<Sport<Race; launch Wet/Off off, Comfort/Sport/Race on; levels map exactly to `Abs.bEnabled/Ebd.bEnabled/TcLevel/EscLevel/VectorLevel/LaunchLevel`; Off mode zero cuts/moment/brake/launch; CLI flags and INI keys produce same state; `VectorLevel`/`LaunchLevel` now observably change plant outputs | Settings branch `TourSettingsTests`/`TourSettingsUiTests` pass; existing defaults unchanged; compat ignores levels after ResetCompat |
| 12 | HUD/telemetry indicators | New append-only columns test; HUD snapshot/unit; audio cue state; FFB bounds | Headers/rows aligned; column count equals expected current+new; all new values finite/plausible (e.g., omega=0 when locked, slip=± measured, cuts 0..1); `FTourTelemetry` populated each tick; `UpdateHud/UpdateAudioCues` called in production; existing columns unchanged names/order; `ForceGraphReport`/`PhysicsBench`/`BrakeAnalysis` pass with updated column expectations | Existing 309/267-column tools must be updated/verified; old captures parse; no stdout/CSV regression in gameplay gates |
| 13 | Determinism/replay digest | Fixed-tick replay (`TourPhysicsCore`) with new plant; repeated straight/race captures; compare SHA-256/digest | Repeated fresh runs byte-identical/bit-identical metrics (existing stop digest, replay digest `8777567193938657577`/force `2209294801033672011`, `PhysicsOverhaulResults.md:379,396`); replay state/force digest across 30/60/120/240 Hz, 960 Hz fixed and irregular cadence identical over equal ticks; new `Omega`/slip/lock fields included in hash; no uninitialized state across Reset/ReturnToGrid | All existing `PhysicsLoop`/`BrakeStopSuite` determinism tests; C4 replay 3072/0; no time/BSP/order nondeterminism |
| 14 | Performance / stability | `TourValidation::MeasurePerformance`, `BrakeRobustness` fuzz, active callback cost, new plant microbench | New 4-wheel plant/controller budget measured and reported; target ≤+2 µs/substep B0 / ≤+5 µs B1 and total active callback p99 ≤750 µs, worst8 ≤6000 µs (`Step02-ContactGeometryAndSurface.md:170`); `TourValidation` budgets 50/50/200/750 µs unchanged; fuzz 1,500 iterations NaN/Inf/extreme → 0 failures; 30 vs 240 Hz rate agreement within documented spreads (straight 0.12 %, harness 0.43 %, stop <3 %); no allocations in callback | Existing performance budgets PASS; no AutoDrive/Probe/LapTest/C4/Ground regressions |

### 4.2 Explicit no-regression matrix (must all pass before merge)

- **Step 1 loop:** `PhysicsLoop` fixed-tick replay digests identical across cadences; force ledger/Newton–Euler residual;
  Smoke/Probe/LapTest gates; no change to `PlanSubsteps`/1/960 contract (`Step01-PhysicsLoop.md:197-231`).
- **Step 2 contact:** `ContactFootprint` tests; GroundCheck 30/60/120 `TOUR GROUND PASS`; C4 fixed mount 3072/0/0 and replay
  `TOUR C4 replay PASS cases=3072 failures=0`; seams 101,610/0; kerb sweep bench 127 checks; flat path exact
  (`Step02-ContactGeometryAndSurface.md:122-147`); telemetry columns append-only/aligned (fix count docs to 309/267).
- **Braking overhaul:** `BrakeHardware/Thermal/Controller/Drivetrain/Aero/Grip/Modes/Surface/Planner/StopSuite/Overhaul/
  Bench/Robustness/Telemetry/Integration` all pass; active/compat stop gates, run-to-run digests, fade/recovery, rates
  (`BrakingTestMatrix.md:10-36`); owner tool `BrakeOwnerCheck.ps1 -SkipBuild` exit 0.
- **ActiveDefaults:** active default flags, straight/launch/brake/corner bands, combined-slip yield, force identity, hot fade,
  surface ordering, `ResetCompat` rollback (`TourActiveDefaultsTests.cpp:18-173`).
- **Check/AutoDrive/straight/C4/Ground:** `Check.cmd` exit 0 (all `UnrealTour.` tests; current reports 49 tests at braking merge
  plus Step 2's `ContactFootprint`), `TOUR AI PASS laps=2` clean with current 138.4 s (≤145 s gate), straight captures 30/60/120/240
  + compat via `PhysicsBench.py`/`TestUltra.py`/`BrakeAnalysis.py`, manual batch 14 + `TestManual.py 14`, `CheckGround.ps1 -C4`.
- **Settings branch coordination:** no edits to `TourSettings.*` in this workstream; when merged, run its `TourSettingsTests`/
  `TourSettingsUiTests`, verify `ApplyPhysics` output fields, defaults, `PhysicsMode=Compat`, INI precedence and automated-run
  setting isolation remain intact. Shared production files (`UltraDrive.*`, `TourContact.h`, `TourMode.*`, `TourPowerLog.cpp`,
  `TourRecording.cpp`, `TourAssists.*`, `TourBrakeController.*`) stay additive/conflict-minimal; document every shared edit.

### 4.3 Evidence and owner acceptance

- Add evidence under `Docs/PhysicsProgram/evidence/Step03/` (or successor Step 4/7): new plant/assist microbench, before/after
  straight captures 30/60/120/240 + compat, stop suites ABS on/off, wet/split-μ/slalom/sine/lift-off/launch logs, replay digests,
  callback cost, HUD screenshots/telemetry samples; run `Build.cmd`, `Check.cmd`, `BrakeOwnerCheck.ps1 -SkipBuild`,
  `CheckGround.ps1 -C4`, straight captures + `PhysicsBench.py`/`TestUltra.py`/`BrakeAnalysis.py`, `TestRacingDriver.py`,
  `ManualTrials.ps1 -Batch 14` + `TestManual.py 14`.
- Owner physical sign-off still required for feel: ABS-off lock/steer catchability, trail braking, TC/ESC intervention
  smoothness, torque-vector turn-in, launch repeatability, wet mode, pedal/keyboard/gamepad feel vs `-TourPhysicsCompat` and
  `-TourBrakeMode=road`.

### 4.4 Open questions / decisions needed from lead

1. Approve B0 default (plant observer + force gating) vs keep B0 opt-in behind `-TourAssistPlant=b0` until calibration complete;
   decision affects whether first-pass default captures change or remain byte-identical.
2. Resolve merged-main telemetry count (309/267) in docs/tools and confirm which branch's column expectations tools must accept.
3. Confirm front open-diff TC policy: axle-level cut = max(FL,FR) vs weighted average, and whether front individual wheel brake
   trim is allowed for TC/ESC; confirm rear torque-vector authority cap and motor thermal thresholds.
4. Confirm `-TourBrakeMode=wet` should set actual track wetness/surface (recommended) vs remain compound/controller-only;
   confirm weather map ownership (`TourMode`/track vs Step 2/5 surface workstream).
5. Confirm source of `TourSettings::ApplyPhysics` semantics for drive modes: keep six raw sliders authoritative vs add a
   `DriveMode` preset selector that seeds them; keep INI/CLI keys stable in either case.
6. Confirm whether launch staging/hold control is bound to handbrake/button now or deferred; confirm launch default remains
   calibration-neutral (`LaunchInitialScale=1.0`) until owner feel calibration.

## 5. Reference map (read-only audit anchors)

- Assist/drivetrain: `Source/UnrealTour/Vehicle/Physics/TourAssists.{h,cpp}`, `TourDrivetrain.{h,cpp}`,
  `TourDrivetrainTests.cpp` (TC/diff/launch/handshake), `TourAssistsTests.cpp`.
- Brake/regen: `TourBrakes.{h,cpp}`, `TourBrakeController.{h,cpp}`, `TourBrakeDrivetrain.{h,cpp}`,
  `TourBrakeHardware.{h,cpp}`, `TourBrakeThermal.{h,cpp}`, `TourBrakeGrip.{h,cpp}`, `TourBrakeModes.{h,cpp}`,
  `TourBrakeSurface.{h,cpp}`, `TourBrakePlanner.{h,cpp}`, `TourBrakeValidation.{h,cpp}`, `BrakingResults.md`,
  `BrakingTestMatrix.md`, `BrakingTelemetry.md`, `BrakingOverhaulPlan.md`.
- Tire/contact/loop: `TourTire.{h,cpp}`, `TourTireBrakeSim.{h,cpp}`, `TourContact.h`, `TourContactSim.{h,cpp}`,
  `TourPhysicsCore.{h,cpp}`, `TourMode.{h,cpp}`, `TourDisplay.{h,cpp}`, `TourPowerLog.cpp`, `TourRecording.cpp`,
  `Docs/PhysicsProgram/ProgramPlan.md`, `Step01-PhysicsLoop.md`, `Step02-ContactGeometryAndSurface.md`.
- Settings contract (read-only): `orca/settings-page:Source/UnrealTour/TourSettings.h`,
  `orca/settings-page:Source/UnrealTour/TourSettings.cpp` (`ApplyPhysics` at `:964-993`; options `:370-384`; CLI `:789-926`).
