# Step 4 — GT3-Only Setup, Realistic GT3 V10 Gearbox/Engine/Display, and Step 4–6 Physics Implementation

Status: **complete on `orca/physics-overhaul`** (based on merged `main` `c7fdff0`). Code-first implementation note per owner direction (minimal docs, maximum working C++).

## 1. What was implemented in C++

### 1.1 GT3-Only Track Setup Cleanup (`TourSettings.{h,cpp}`, `TourBrakeModes.{h,cpp}`, `TourRacingDriver.cpp`)
- Retired non-GT3 car setup alternatives (`Road`, `Sport`, `Endurance`, `Custom`) and user-facing `Physics Mode` / `Brake Package` rows from the Settings UI (`Options()` reduced from 33 to 31; `PhysicsBrakes` from 10 to 8).
- GT3 Race/Track (`GT3Race`) is the sole production vehicle setup for both selectable cars (Lamborghini Huracán GT3 and Xiaomi SU7 Ultra). Wet weather track condition (`Wet()` / `-TourBrakeMode=wet` / `-TourWetness=`) remains supported as a weather overlay on the GT3 package.
- Hidden dev/regression rollback `-TourPhysicsCompat` remains available strictly for compat regression tests (`PhysicsBench.py`, `ActiveDefaults`).

### 1.2 Realistic GT3 5.2L V10 NA Engine, Race Clutch, 6-Speed Sequential Gearbox & Display (`UltraDrive.{h,cpp}`, `TourContact.h`, `TourMode.cpp`, `TourDisplay.{h,cpp}`, `Audio/TourSound.{h,cpp}`)
- **5.2L NA V10 Engine (`I_e = 0.22 kg·m²`)**: true crankshaft ODE (`I_e dω_e/dt = T_comb + T_idle - T_fric - T_clutch`) with realistic V10 torque curve (570 Nm @ 6,500 rpm, 470.7 kW @ 8,250 rpm), race idle 1,450 rpm with anti-stall idle control, electronic throttle body lag (`tau = 22 ms`), RPM- and throttle-dependent engine braking/pumping losses (active off-throttle **including while braking**), and hard ignition-cut rev limiter bounce at 8,600 rpm (130 rpm hysteresis).
- **Race Clutch & 6-Speed Sequential Dog-Ring Gearbox**:
  - Ratios: 1st `2.85`, 2nd `1.95`, 3rd `1.48`, 4th `1.20`, 5th `1.00`, 6th `0.86`, Reverse `2.90`, Final Drive `4.37` (drivetrain efficiency `0.92`).
  - Race clutch (`950 Nm` capacity) with semi-implicit lock coupling, progressive low-speed launch engagement, anti-stall disengagement, and **launch preload/hold** (brake + throttle at standstill opens clutch and holds engine at ~4,800 rpm with zero wheel drive).
  - Shift ECU: `50 ms` flat-shift upshift ignition torque cut + `25 ms` dog re-engagement ramp; `35 ms` downshift throttle blip/rev-match (`0.45–0.95` throttle, **fires even while braking**); over-rev protection refusing unsafe downshifts (`> 96%` redline); `140 ms` shift cooldown; manual paddle shift inputs (`LeftShift`/`RB` up, `LeftControl`/`LB` down) with `2.5 s` manual hold window before auto-shift assists.
  - Strict **throttle/brake priority**: braking suppresses driver throttle (no throttle-brake fighting), while preserving engine braking and ECU downshift blips.
  - **Mechanical RWD LSD** via `TourDrivetrain::Split` (`Preload = 80 Nm`, `PowerLock = 0.45`, `CoastLock = 0.30`, `Viscous = 40 Nm/(rad/s)`, `Cap = 650 Nm`) + TC/Launch cuts wired into GT3 rear-axle torque.
- **True Displayed RPM, HUD & Audio Sync**:
  - HUD displays true physics crankshaft RPM (`Powertrain.EngineRpm`), sequential gear, shift-state badges (`LIMIT`, `CUT`, `BLIP`, `OVR-REV`, `CLUTCH`), limiter rev-strip flash, and GT3 manual paddle prompt (`Shift/Ctrl / LB/RB Shift`).
  - `TourSound::FVoice` consumes physics-driven `bPhysicsGearbox`, `PhysicsShiftCut`, `PhysicsBlip`, and `bPhysicsLimiter` directly on GT3 (no synthetic blip RPM offset or fake cut timer desync), while preserving SU7 EV audio behavior.

### 1.3 Step 4 Assist Fidelity & B1 Wheel Dynamics (`UltraDrive.cpp`, `TourBrakeController.{h,cpp}`, `TourAssists.{h,cpp}`)
- **B1 Continuous Wheel Rotational ODE**: removed the Step 3 B0 bypass; wheel inertia (`I_w = 1.2 kg·m²`) integrates on every substep using a semi-implicit tire-slip damped step unconditionally stable at 30–1920 Hz, preserving SU7 calibrated envelopes while keeping ABS-off lockup and TC-off wheelspin emergent.
- **Wheel-Speed Sensor & Hydraulic Valve/Pump Model**: 48-tooth tone-ring quantization (`100 Hz` period, optional deterministic noise), solenoid valve state (`Apply`/`Hold`/`Dump`) with `3 ms` minimum dwell (1920 Hz chatter guard), and hydraulic accumulator pressure/pump recovery in `TourBrakeController`.
- **Thermal-Hydraulic EBD/ESC Arbitration**: per-wheel EBD left/right trim and ESC brake deltas weight by each corner's live thermal-hydraulic fade headroom (`PadFade * DiscFade * FluidFade`), shedding load from faded corners (zero-sum per axle, neutral when symmetric).
- **SOC/Thermal-Aware & Coast/Regen TV**: `TourAssists` scales rear-motor TV by battery SOC/thermal headroom and outputs `RegenVectorBias` for off-throttle differential rear regen vectoring.

### 1.4 Step 5 Steering/Suspension/Floor & Step 6 Surface/Hydroplaning (`TourContact.h`, `UltraDrive.cpp`)
- **Suspension Camber & Bump-Steer Toe Coupling**: precomputed 17-node `FSuspensionLut` from `TourSuspension::FVehicleGeometry` feeds dynamic camber and bump-steer toe deltas into `TourTire` at 960 Hz with negligible CPU overhead (flat `Travel=0` remains exact).
- **Physical Steering Feedback & Wheel Gyroscopic Precession**: `TourSteering::FeedbackFromTire` computes kingpin/aligning-torque FFB in the fixed loop; steered front wheels apply bounded gyroscopic roll precession torque under steering rate.
- **Continuous Wetness & Hydroplaning**: `MixedSurfaceMu` blends kerb/grass/off-track fractions and applies continuous wetness + high-speed standing-water hydroplaning grip decay (`> 22 m/s`, `Wetness > 0.35`, neutral when dry).

### 1.5 Low/High-Speed Steering & Handling Diagnosis + Upgrade (`TourContact.h`, `TourSteering.{h,cpp}`, `TourMode.cpp`)
- **Objective Root-Cause Confirmation (game physics/input bugs, NOT user setup)**:
  1. **Low-speed steering 22× too slow**: `TourMode.cpp` passed `Input * Limit` (degrees, up to 33°) into `TourDrive::ManualSteer`, whose rates (`5.25 / 11 / 13 / 11 s⁻¹`) are normalized `[-1, +1]` rates — taking **4.25 s** to reach full lock at 30 km/h and **2.0 s** to unwind! Fixed by filtering normalized `Steer / Limit` through `ManualSteer`, then scaling by `Limit` (~0.19 s to full lock, ~0.09 s unwind at every speed).
  2. **Low-speed slip regularisation crushed front grip**: `TourVehicle::SlipRegularisation = 9.0 m/s` (32.4 km/h) cut slip angles by 2–3× below 30 km/h. In the active 960 Hz fixed-tick solver (`TourContact.h`), lowered to `ActiveSlipFloorMps = 2.0 m/s` (7.2 km/h, Pacejka/MF-Tyre standard; compat/30 Hz keeps `9.0 m/s`).
  3. **High-speed steering limit collapsed**: `33 / (1 + 0.00053 * kph²)` clamped road-wheel angle to **1.49° at 200 km/h** and **0.97° at 250 km/h** (< 15% of slick peak slip angle `7.16°`). Replaced on active driving with `TourSteering::PhysicalSteerLimitDeg` (`atan(L·a_y/v²) + 1.15·α_peak`), giving **26.0° @ 36 km/h**, **10.1° @ 144 km/h**, **8.9° @ 252 km/h** (compat and open-loop `Probe` keep historical formula).

### 1.6 Accurate Corner Braking Cue & GT7-Style Bottom-Center HUD (`TourManual.{h,cpp}`, `TourMode.cpp`, `TourDisplay.cpp`)
- **Root Cause**: `FBrakeCue::Update` previously zeroed all aero (`BaseClA = BrakeDeltaClA = BaseCdA = 0`) and slashed grip utilization to `LateralUse = 0.56`, `BrakeUse = 0.62`, `Reaction = 0.60 s`, predicting corner speeds 10–45% slower and braking 85+ m too early.
- **Upgrade**: `TourMode.cpp` now passes the vehicle's actual `FBrakeEnvelope` (`MassKg`, `BaseClA`, `BrakeDeltaClA`, `BaseCdA`, `BrakeDeltaCdA`, wet factor) into `FBrakeCue::Update`, using realistic `CueLateralUse = 0.88`, `CueBrakeUse = 0.88`, `CueReactionTimeS = 0.25 s`. On Silverstone T1 approach: target speed rises from `90.1` → `100.7 km/h` and braking point shifts `+85.6 m` later.
- **GT7-Style Bottom-Center HUD**: moved cue from top-left (`36, 119`) to a compact bottom-center pill (`Mid-146, Y-122`) above the brake/rev cluster that shifts to high-contrast pulsing red/amber (`HudRed`/`Amber`) + red bottom accent line when braking is needed.

### 1.7 Batch 2 Physics & Tooling (`UltraDrive.cpp`, `TourContact.h`, `Audio/TourSound.cpp`, `Tools/`)
- Single-source-of-truth 7-surface lookup (`TourSurface::Lookup`) in `MixedSurfaceMu`; `FSuspensionLut` extended with `AntiDivePct`/`AntiSquatPct`/`RollCenterHeightM`; GT3 10-cylinder 4-stroke V10 audio firing cadence (`RPM / 24 Hz` per bank = 5 cyl/bank vs 6-cyl `RPM / 40 Hz`); GT3 auto-detection added to `Tools/ForceGraphReport.py` and `Tools/DriverAssistBench.py`.

## 2. Verification & Results

- **Build**: `Build.cmd` succeeded (0 errors).
- **Editor Tests (`Check.cmd`)**: **62/62 Success / 0 Fail** (61 prior + new `UnrealTour.Drive.GT3GearboxAndStep4`), Smoke/Probe/LapTest PASS.
- **GT3 Huracán (Primary Focus)**:
  - `GT3Profile` straight sim: 0–100 **3.43 s**, 0–200 **7.58 s**, peak **292.6 km/h**, gears 1–6 (5 shifts), peak 8,601 rpm (intentional realistic recalibration vs prior 3.31/7.26 s due to 50 ms shift cuts + progressive launch clutch).
  - GT3 AutoDrive 2 laps (60 Hz): Lap 1 **143.983 s**, Lap 2 **140.624 s**, peak 266.1 km/h, `contactLoss=0`, `TOUR AI PASS`; telemetry aligned 17,077/17,077 rows (400/358 cols), gears `[1..6]`, 143 shift-cut frames, force identity max `0.0020 N`.
- **SU7 Ultra (Baseline Preservation)**:
  - AutoDrive 2 laps (60 Hz): **138.460 / 137.882 s** (`contactLoss=0`; matches prior 138.436/137.917 s).
  - Straight 120 Hz active: 0–100 **2.382016 s**, 400 m **9.253650 s**, 300→100 **186.020 m**, 100→0 **26.897 m** (`PhysicsBench PASS`, `TestUltra` exit 0, `DriverAssistBench PASS` 212 checks, `ForceGraphReport PASS` on 400-col `su7-straight120` & `su7-race60`).
  - Compat 120 Hz: `PhysicsBench PASS` (0–100 2.38834 s, 400 m 9.24533 s, 100→0 32.168 m).
- **Ground/C4 & Performance**: `CheckGround.ps1 -C4` PASS at 30/60/120 Hz (`errors=0`, C4 fixed 3072/0/0, seams 101,610/0, C4 replay PASS 3072/0), contact p99 **~360 µs**, worst8 **~2.79 ms** (within 750/6000 µs budgets). `DriverAssistStudy.py --validate --fast` exit 0.

## 3. Parameter Provenance (Measured-Real vs Estimated/Tuned)

| Parameter | Value / Units | Category | Source / Rationale |
|---|---|---|---|
| GT3 curb mass | `1,300 kg` | Real | Huracán GT3 EVO2 homologation dry/race class mass |
| 5.2L V10 peak torque / power | `570 N·m @ 6,500 rpm`, `470.7 kW @ 8,250 rpm` | Real | 5,204 cc NA V10 dyno curve (`V10Table` 9 breakpoints, `P = T·ω`) |
| V10 idle / redline | `1,450 rpm` / `8,600 rpm` | Real | GT3 race V10 idle & rev limit |
| Xtrac 6-speed ratios + final | `2.85 / 1.95 / 1.48 / 1.20 / 1.00 / 0.86`, `R 2.90`, `FD 4.37` | Real/Class | GT3 sequential track ratio set (~293.3 km/h kinematic 6th redline @ R=0.340 m) |
| GT3 aero (`CdA` / `ClA` / balance) | `0.95 m²` / `2.40 m²` / `44% F` | Real/Class | Fixed-wing GT3 aerodynamic map |
| Engine crank+flywheel inertia | `0.22 kg·m²` | Estimated | Lightweight race flywheel + V10 rotating assembly |
| Race clutch torque capacity | `950 N·m` | Estimated | 3-plate sintered carbon/metallic GT3 clutch |
| Shift cut / blip / engagement | `50 ms` / `35 ms` / `25 ms` | Estimated | Dog-ring sequential pneumatic/ECU timing |
| Mechanical RWD LSD | `80 N·m` preload, `0.45` power / `0.30` coast, `650 N·m` cap | Estimated | Ramp-angle clutch-pack GT3 differential |
| Wheel+tire+rotor inertia (`I_w`) | `1.2 kg·m²` | Estimated | Shared across B1 wheel ODE and front-wheel gyroscopic torque |
| ABS tone-ring sensor / valve dwell | `48 teeth @ 100 Hz` / `3 ms` min dwell | Real/Estimated | Standard 48-tooth wheel-speed encoder + 1920 Hz solenoid guard |
| Hydroplaning onset / max loss | `22–75 m/s`, `Wet > 0.35`, max `-22%` | Estimated/Tuned | Standing-water speed-squared grip decay (neutral when dry) |
| Active low-speed slip floor | `TourContact::ActiveSlipFloorMps = 2.0 m/s` (7.2 km/h) | Real/Standard | Pacejka/MF-Tyre 960 Hz low-speed slip regularisation (`GT3GearboxAndStep4` 14.4 km/h test: +29.5% turn-in vs 9.0 m/s compat) |
| Steering envelope (`FSteerEnvelopeParams`) | `SlipAngleReserveScale = 1.15`, `MinSlipFloorScale = 0.85`, `26°` GT3 lock | Real/Derived | Bicycle kinematics `atan(L·a_y/v²) + 1.15·α_peak`; tested in `GT3GearboxAndStep4` & `SteeringHandlingAcceptance` (30–250 km/h) |
| Corner braking cue (`FBrakeCueConfig`) | `LateralUse = 0.88`, `BrakeUse = 0.88`, `ReactionTimeS = 0.25 s` | Real/Tuned | Alerted human reaction (250 ms) + 12% margin under live tire+aero limit (`TourBrakePlanner::LateralAccelG` downforce fix); tested across GT3/SU7 dry & wet |
| GT3 aero splitter stall height | `TourAero::GT3Race().StallRideHeightM = 0.018 m` | Estimated/Tuned | Race splitter stalls on floor bottoming (18 mm) rather than road-car 30 mm during 260 km/h braking dive |
| V10 audio firing cadence | `RPM / 24 Hz` per bank (5 cyl/bank) | Real | 4-stroke 10-cylinder kinematics `(5/2)*(RPM/60)` vs 6-cyl `RPM / 40 Hz` |
| Tire relaxation / SU7 launch cap | `RelaxLong=0.03 m`, `LaunchEnvelope` | Tuned | Isolated empirical calibration preserving SU7 0–100/400 m baselines |

## 4. Final Acceptance Verification (Items 58, 60–63, Merged `main` `d880cc0`)

- **Steering & Handling (`UnrealTour.Drive.SteeringHandlingAcceptance`, simulated inputs — no physical DirectInput/RawInput FFB wheel hardware attached)**:
  - `keyboard_sim`: 30 km/h `limit=26.00°`, `lock95=0.583 s` (down from `4.25 s`), `ret05=0.283 s`, `overshoot=0`, `R=10.32 m` (`0.65 g` @ 60% lock); 120/200/250 km/h lane change `peakYaw=26.1/34.5/40.4 dps`, `finalYaw=0.00 dps`, `flips=0`.
  - `gamepad_sim`: 30 km/h `lock95=0.283 s`, `ret05=0.283 s`, `overshoot=0`, `R=10.32 m`; 120/200/250 km/h `peakYaw=19.2/27.4/34.7 dps`, `finalYaw=0.00 dps`, `flips=0`.
  - `wheel_sim`: 30 km/h `lock95=0.167 s`, `ret05=0.167 s`, `overshoot=0`, `R=10.32 m`; 120/200/250 km/h `peakYaw=35.8/39.8/42.2 dps`, `finalYaw=0.00 dps`, `flips=0`, `peakFfb=1.000`.
- **Independent Silverstone Corner Speeds vs `FBrakeCue` (after `TourBrakePlanner::LateralAccelG` downforce fix `Mu * N/(m*g)`)**:
  - **GT3 Dry**: Mean `Cue/Actual` = **0.963** (T1 Abbey `104.9` vs `124.5 km/h`, braking `+87.8 m` later than legacy `90.1 km/h`; T3 Village `64.0` vs `66.0`; T4 Loop `60.2` vs `60.1`; T9 Copse `117.9` vs `124.9`; T15 Stowe `124.5` vs `115.0`).
  - **GT3 Wet** (`161.889 / 158.331 s`, `contactLoss=0`): Mean `Cue/Actual` = **0.949** (T1 Abbey `91.8` vs `110.3`; T3 Village `56.3` vs `59.4`; T4 Loop `53.0` vs `53.1`; T9 Copse `103.0` vs `110.7`).
  - **SU7 Dry**: Mean `Cue/Actual` = **0.901** (T1 Abbey `100.0` vs `125.4`; T3 Village `62.4` vs `68.4`; T9 Copse `111.5` vs `125.4`; T15 Stowe `117.2` vs `116.0`).
- **ForceGraphReport (zero loosened thresholds)**:
  - Fixed `TourPowerLog.cpp` / `FForceLedger::WheelGripN` (log substep-averaged `ContactSim->Ledger` matching Chaos impulse), `TourContactSim.cpp` spin-angle `[0,360)` wrap, `UltraDrive.cpp` GT3 upshift clutch disengagement + brake priority, and `ForceGraphReport.py` ICE GT3 battery-bus N/A + `loop_force_lag_frames==1` alignment + `m*a_z` at peak load.
  - **GT3 uncapped 2-lap**: **10/10 PASS** (`longitudinal_balance` p95 `115.9 N` / p99 `191.1 N`, `peak_load` excess `0.0 N`, `units_signs` PASS), `DriverAssistBench` **129/129 PASS**.
  - **SU7 uncapped 2-lap & straight 120 Hz**: **10/10 PASS** (`longitudinal_balance` max `177.9 N`), `DriverAssistBench` **132/132** & **80/80 PASS**, `PhysicsBench` active & compat **PASS**.
- **Multi-Resolution HUD Screenshots & FPS (`Docs/HUD/`)**:
  - Verified normal vs red/amber braking pill, `-TourNoCue` toggle, zero overlap (two-row bottom-left hint bar), and GT3 RPM/gear/shift-cut sync across `720p`, `900p`, `16x10` (`1920x1200`), `ultrawide` (`2560x1080`), and `4k` (`3840x2160`).
  - Rendered FPS (`-TourMeasure`, 1600x900, 300 frames): **GT3 92.10 FPS**, **SU7 83.40 FPS**.
