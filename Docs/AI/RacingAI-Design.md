# UnrealTour Racing AI Driver Architecture & Calibration

## 1. Layered Architecture

The racing AI system separates offline route/speed planning, closed-loop driving-technique control, difficulty calibration, and player brake-cue guidance into four clean layers that drive exclusively through real vehicle inputs (`Steering`, `Throttle`, `Brake`) on the unmodified Chaos + `UltraDrive` physics stack:

1. **Shared Physics-Coupled Out-in-Out & Speed-Profile Solver (`TourBrakePlanner`)**
   - `SolveOutInOutLine`: Multigrid Nesterov-accelerated projected gradient solver over strides `{8, 4, 2, 1}` minimizing weighted squared curvature $\int w(s)\,\kappa(s)^2\,ds$ with asymmetric exit-opening weights (late-apex / early-straightening out-in-out geometry) and per-side apex-kerb bounds derived from Silverstone's survey widths (`CircuitLayout::Width`) and inside apex-kerb zones (`CircuitLayout::Bends`).
   - `SolveSpeedProfile`: Forward-backward two-pass midpoint speed integration coupled directly to the active vehicle's real physics envelope (`FBrakeEnvelope`): mass, tire $\mu$ and load sensitivity (`LoadMu`), aerodynamic downforce and drag (`BaseClA`, `BaseCdA`, active aero braking `BrakeDeltaClA`/`BrakeDeltaCdA`), caliper brake torque limits (`TourBrakeHardware::FullPedalTorqueNm`), longitudinal weight transfer (braking dive and RWD exit squat), and drivetrain force curves (Huracan GT3 V10 RWD vs SU7 Ultra tri-motor AWD + live DC battery budget).
   - `BuildRouteBrakePlan` & `EvaluateRouteBrakeCue`: Produce a unified `FRouteBrakePlan` shared directly between High-tier AI and the player's HUD braking cue / `-TourBrakeAssist` (`TourManual::FBrakeCue`).

2. **Advanced Driving-Technique Closed-Loop Controller (`TourDrive::FRacingDriver::Drive`)**
   - **Friction-Ellipse Trail-Braking (循迹刹车)**: Uses live lateral utilization $r_{\text{lat}} = \min(1, a_y / a_{y,\max}(v))$ (from measured yaw rate + planned curvature) to shape corner-entry brake pressure along $(1 - r_{\text{lat}}^2)^p$, blending from early straight-line brake shedding on `Low` to the exact friction ellipse ($p = 0.50$) + gentle front-loading understeer trim on `High`, with smooth hydraulic release and automatic overspeed recovery so brakes never disarm under front understeer.
   - **Limit-Handling & Stability**: Combines rear-axle pure pursuit, grip-faded Stanley cross-track stabilization, yaw-rate damping, deadband-gated active rear-slip countersteer, front-tire washout clamping near slick peak slip angle, and friction-circle exit throttle modulation with asymmetric slew shaping.
   - **Racecraft Lateral-Offset Hook**: `SetLateralOffset(OffsetMeters, BlendRateMps)` smoothly blends passing/defending/avoidance offsets perpendicular to the racing line while clamping against local track width (preserving $\ge 0.55\text{ m}$ edge clearance) and trimming corner speed proportionally.

3. **Three-Tier Physical Difficulty System (`Low` / `Medium` / `High`)**
   - Exposed via CLI (`-TourAIDifficulty=Low|Medium|High`), persistent INI (`[AI] Difficulty=low|medium|high`), and `TourSettings::ESettingId::AiDifficulty` (default `Medium`).
   - Differentiated strictly through physical driving skill (racing-line corridor, apex-kerb proximity, friction-circle utilization, aero confidence, trail-braking depth, steering/pedal dynamics, and deterministic low-frequency human imperfection on `Low`) — zero artificial top-speed caps.

4. **High-Tier AI ↔ Player Braking Cue / Brake Assist Synergy**
   - `ATourDriver::InitDrive` builds `SharedHighBrakePlan` via `FRacingDriver::BuildSharedHighPlan` for the active vehicle (GT3 or SU7) and passes it to `TourDrive::FBrakeCue::Update`.
   - Live HUD corner targets (`Cue.TargetKph`, `Cue.MarginM`, `Cue.bBrake`) and `-TourBrakeAssist` directly reflect the High-tier AI's true achievable out-in-out apex speeds and braking initiation stations, adjusted cleanly for live tire grip / wet mode and human reaction time (`0.25 s`).

---

## 2. Named Calibration Table (SI Units & Rationale)

All empirical parameters live as named fields in `TourDrive::FAIDifficultyProfile`, `TourBrakePlanner::FRacingLineConfig`, `TourBrakePlanner::FSpeedProfileConfig`, and `TourDrive::FVehicleEnvelope::UseUltra` (and are asserted in `UnrealTour.Drive.RacingAI`):

| Parameter | Unit | Low | Medium (Default) | High | Rationale / Source |
|---|---|---:|---:|---:|---|
| `EdgeMarginM` | m | 2.60 | 1.80 | 0.90 | Lateral edge reserve; Medium preserves $\ge 1.80\text{ m}$ baseline invariant |
| `MaxOffsetM` | m | 3.10 | 4.75 | 4.85 | Centerline excursion ceiling (strictly $< 6.0\text{ m}$ `MaxDeviation` gate) |
| `ApexKerbAllowanceM` | m | 0.00 | 0.00 | 0.45 | Inward clearance bonus on inside apex kerb zones (`CircuitRoad` kerb windows) |
| `ExitCurvatureWeight` | — | 0.30 | 0.65 | 0.95 | Asymmetric exit-opening penalty prioritizing late-apex / early throttle |
| `CorridorBlend` | — | 0.72 | 1.00 | 1.00 | Pulls `Low` closer to centerline without artificial steering noise |
| `LateralUse` | — | 0.72 | 0.82 | 0.935 | Cornering friction-circle budget (fraction of live tire + aero limit) |
| `BrakeUse` | — | 0.70 | 0.82 | 0.93 | Straight braking friction-circle budget |
| `DownforceUse` | — | 0.55 | 0.74 | 0.91 | Aero downforce confidence in speed solver |
| `ThrottleGripUse` | — | 0.74 | 0.85 | 0.96 | Corner-exit driven-axle traction circle budget |
| `TrailBrakeExponent` | — | 1.35 | 0.78 | 0.50 | Exponent $p$ in $(1-r_{\text{lat}}^2)^p$; $0.50$ = exact friction ellipse |
| `TrailBrakeBlend` | — | 0.15 | 0.55 | 1.00 | Controller trail-braking bleed authority (0 = early shed, 1 = full ellipse) |
| `MaxBrakePedal` | — | 0.78 | 0.90 | 1.00 | Straight-line peak brake demand ceiling |
| `BrakeAnticipationS` | s | 0.16 | 0.12 | 0.11 | Anticipates braking onset to offset GT3 `95 ms` hydraulic build lag |
| `ThrottleRampPerS` | 1/s | 1.80 | 3.50 | 8.50 | Progressive throttle application slew rate |
| `BrakeReleaseRatePerS` | 1/s | 4.00 | 6.00 | 10.00 | Smooth trail-brake release into apex |
| `SteerBandwidthHz` | 1/s | 8.50 | 16.00 | 24.00 | Commanded steering responsiveness (avoids 2nd-order lag with 7 Hz rack) |
| `LookaheadTimeS` | s | 0.58 | 0.50 | 0.45 | Pure-pursuit preview horizon |
| `StanleyGainPerS` | 1/s | 0.05 | 0.10 | 0.15 | Grip-faded cross-track trim (fades out near peak slip) |
| `CountersteerGain` | — | 0.45 | 0.72 | 1.05 | Active rear-slip countersteer stabilization gain |
| `FrontWashoutLimitGain` | — | 0.30 | 0.65 | 1.00 | Front slip-angle washout clamp near slick `PeakAngle` (`7.16°`) |
| `SlipReserveStartRad` | rad | 0.075 | 0.095 | 0.118 | Slip threshold before confidence pace back-off |
| `RecoveryStartM` | m | 0.90 | 0.92 | 0.95 | Cross-track distance before off-line recovery speed trim |
| `PaceJitterAmplitude` | — | 0.025 | 0.005 | 0.000 | Deterministic low-frequency pace imperfection (`0` at station 0 & `High`) |
| `LineJitterAmplitudeM` | m | 0.28 | 0.04 | 0.00 | Deterministic lateral wander (`0` on `High`) |
| `ActiveAeroBrakePlanFraction` | — | 0.60 | 0.60 | 0.60 | Effective SU7 airbrake delta-ClA/CdA in planner (`120 ms` deploy lag + partial trail pedal) |

---

## 3. Verified Silverstone Results (Step 9 Main `3ea621d`, 60 FPS Fixed-Timestep 2-Lap Runs)

All 6 AFTER runs passed both `TOUR AI PASS laps=2` (zero contact loss, zero collisions, zero off-track, `MaxDeviation < 6.00 m`) and strict `Tools/TestRacingDriver.py` 5×2 m corner-clearance verification (`min gap > 0`):

| Vehicle | Tier | Lap 1 (Standing) | Lap 2 (Flying) | Delta vs BEFORE (Lap 2) | Max Offset | Min Edge Gap (5×2 m) | Deep Trail-Brake Frames (`brk>0.15 & \|str\|>0.15`) | Peak Brake |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| **Huracan GT3** | BEFORE (`71d6673`) | 143.218 s | 139.731 s | — | 5.11 m | 1.145 m | — | 0.89 |
| **Huracan GT3** | **Low** | 152.733 s | **149.348 s** | +9.617 s | 2.84 m | 3.274 m | 221 | 0.78 |
| **Huracan GT3** | **Medium** | 140.142 s | **136.575 s** | **-3.156 s** | 5.25 m | 0.919 m | 509 | 0.65 |
| **Huracan GT3** | **High** | 137.079 s | **133.575 s** | **-6.156 s** | 5.92 m | 0.189 m | **1,114** | **1.00** |
| **SU7 Ultra** | BEFORE (`71d6673`) | 138.119 s | 137.673 s | — | 5.29 m | 0.870 m | — | 0.84 |
| **SU7 Ultra** | **Low** | 149.532 s | **149.472 s** | +11.799 s | 3.07 m | 3.063 m | 260 | 0.78 |
| **SU7 Ultra** | **Medium** | 139.576 s | **139.089 s** | +1.416 s | 5.27 m | 0.887 m | 584 | 0.90 |
| **SU7 Ultra** | **High** | 136.744 s | **136.715 s** | **-0.958 s** | 5.80 m | 0.304 m | **1,197** | **1.00** |

### Out-in-Out Curvature & Shared Brake-Cue Alignment (Step 9 Physics)
- **Step 9 Physics Alignment**: `TourBrakePlanner::SolveSpeedProfile` RWD `DriveAccelAt` uses staggered `RearLoadRefN = 3725 N` (`TourUltra::FVehicleState::RearLoadRefN`), and `TourMode.cpp` fallback `CueEnv` syncs front/rear brake torques dynamically via `TourBrakeHardware::FullPedalTorqueNm` (Step 9's 102 bar / 23.5–22.5 mm Brembo hardware).
- **Out-in-out RMS curvature** across Silverstone (2,946 samples): Centerline `0.00917 1/m` → `Low 0.00836` (-8.8%) → `Medium 0.00793` (-13.5%) → `High 0.00793` (-13.5%, with apex-kerb inside widening up to `4.85 m`).
- **Abbey (T1) GT3 Brake-Cue Synergy**: High-tier AI apex `139.2 km/h`, zero-reaction High-aligned shared cue `139.2 km/h` (0.0 km/h delta), player cue (`0.25 s` reaction, `0.88` use) `134.5 km/h`, wet cue `117.1 km/h`, legacy zero-aero cue `90.1 km/h`, braking initiation `152.0 m`.
- **Stowe (T15) GT3 Brake-Cue Alignment**: High-tier AI braking initiation `4,729.1 m`, zero-reaction High-aligned shared cue trigger `4,708.0 m` (21.1 m alignment on a 269 km/h approach).

---

## 4. Automated Test Coverage & Cross-Team Scope

- `UnrealTour.Drive.RacingPlan`: Preserved existing planner bounds, slip reserve, speed cap, and grip-sensitivity gates untouched.
- `UnrealTour.Drive.RacingAI`: Exercises every named `FAIDifficultyProfile` constant, verifies out-in-out curvature reduction & track/kerb bounds for GT3 & SU7, verifies monotonic planned pace (`High < Medium < Low`), verifies friction-ellipse trail-braking bleed & High > Low trail share, verifies oversteer countersteer stabilization, and verifies racecraft lateral-offset blending & track-edge clamping.
- `UnrealTour.Drive.BrakeCueSynergy`: Verifies shared High-tier `TourBrakePlanner::FRouteBrakePlan` alignment with `TourDrive::FBrakeCue` at Abbey (T1) and Stowe (T15) for both GT3 and SU7, plus wet-grip margin shift.
- `UnrealTour.Settings.Model`: Verifies `ESettingId::AiDifficulty` default (`Medium`), option cycling, INI round-trip (`[AI] Difficulty`), clamping, and `-TourAIDifficulty=Low|Medium|High` CLI override.
- **Cross-domain touchpoints** (zero core vehicle physics modifications; zero UI/HUD layout file changes):
  - `physics`: Extended `TourBrakePlanner.h/.cpp` with additive route/speed-profile solver functions and `FBrakeEnvelope` fields (all existing APIs and defaults bit-compatible).
  - `ui`: Added `ESettingId::AiDifficulty` to `TourSettings.h/.cpp` (`ECategory::Driving`, rendered automatically by existing generic Settings UI without touching `TourDisplay.cpp` or `TourMenu*`).
