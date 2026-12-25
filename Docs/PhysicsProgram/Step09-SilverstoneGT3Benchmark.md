# Step 9 — Driving Feel, High-Speed Stability, Braking, Fender Clearance & Silverstone GP GT3 Benchmark

Status: **Complete & Verified (`Check.cmd` PASS, 14/14 physics tests PASS, GT3 & SU7 Smokes PASS, `ForceGraphReport` 10/10 both cars, `DriverAssistBench` 130/130 GT3 & 133/133 SU7)**.

> **Data Provenance Separation**
> - **Cited Real-World / Pro GT3**: Published British GT / GT World Challenge Europe lap records, Huracán GT3 EVO2 homologation specs, and GT3 Silverstone track guides/telemetry (Section 6).
> - **Simulated Game Runs**: Deterministic 60 Hz (`960 Hz` Chaos inner substep) headless 2-lap Silverstone captures (`-TourCar=GT3 -TourAI -TourAILaps=2 -TourIgnoreUserSettings`, flying **Lap 2**, `0` contact-loss frames) and deterministic unit/coupled physics benches (`GT3Step9FeelStabilityBraking`, `SteeringPhysics`, `SteeringHandlingAcceptance`).
> - **Engineering Estimates**: Implied real FIA corner racing-line radii `R_real_est = V_real² / a_lat_real`, steady-state yaw-balanced GT3 tire+aero corner limits, and 96%-utilization point-mass lap-time decomposition on the exact Lap 2 trajectory.

---

## 0. Part 1 — Root-Cause Audit & Quantitative Before/After Fixes

### 0.1 Root Causes Diagnosed (Owner Feedback)
1. **Sloppy post-steering-release feel ("转向结束之后还是感觉很吃屎") — ALL THREE layers stacked**:
   - **Chase Camera (`TourChaseCamera`)**: `YawLagGainSec = 0.17 s` (`7.0°` max) and `OrbitLateralDegPerG = 2.6°/g` swung the camera boom `-6.4° to -8.7°` off heading and mismatched `LateralFreq = 16 rad/s` vs `YawLagFreq = 13 rad/s` (`0.35°` phase drift), taking `0.63–1.00 s` to settle after release.
   - **Steering Return (`TourSteering`)**: `ReturnRatePerS = 11 s⁻¹` (`267 ms` 95%→5% unwind) and `ReverseRatePerS = 13 s⁻¹` lagged human countersteer/unwind.
   - **Chassis Yaw Settle**: Negative aero weathervane stability (`CpBehindCg = -3.9 cm`) and rear load-sensitivity oversteer left residual yaw taking `0.867 s` to decay below `2°/s` at 200 km/h.
2. **High-speed oversteer ("高速时又有点转弯过度")**:
   - GT3 `FrontBalance = 0.44` > static `0.42` placed aero Center of Pressure **in front of CG** (`CopFromFrontM = 1.483 m` vs `CgFromFrontAxleM = 1.537 m`, `CpBehindCg = -5.3 cm`), reversing `AeroYawMomentNm` into destabilizing positive yaw feedback (`250 km/h` sweeper peak slip **`18.90°`**!).
   - Uniform `LoadRefN = 3,200 N` penalized the heavier 58% rear axle (`μ_rear < μ_front`), zero static rear toe-in lacked mechanical straight-line/sweeper damping, and raw manual steering gave `8.87°` wheel lock at 250 km/h.
3. **Sluggish / long braking ("刹车需要刹很久")**:
   - `72 bar` / `22 mm` pistons capped front brake force at `6,230 N` vs `8,214 N` downforce-assisted tire grip at 250 km/h (`fUtil = 0.71`, `absDuty = 0.00` — torque-starved!), compounded by `KeyboardAttackPerS = 9/s` (`117 ms` rise lag) and `95 ms` hydraulic attack tau (`250→80 km/h` took `136.57 m` cold, `1.83 g` peak).
4. **Heavy-braking front-wheel fender clip ("重刹车前轮穿模到蒙版上边")**:
   - Measured directly from `SM_GT3_Shell` vertex buffer: static tire top is `18.00 cm`, exterior outer fender arch top (`Y = +15 cm`) is **`21.70 cm`** (`3.70 cm` clearance). Under 250 km/h `2.25 g` braking without a front heave packer, front jounce reached `3.72–4.02 cm > 3.70 cm` (physically poking up to `+3.2 mm` through the outer fender). SU7 (`SM_Sable_Shell`) had `8.2–11.5 cm` clearance (`5.21 cm` max jounce) and received an earlier `75 mm` progressive bump stop for braking+kerb/roll margin.

### 0.2 Quantitative Before (`8670cdf`) vs After (Step 9)

| Subsystem / Metric | Before (`8670cdf`) | After (Step 9) | Delta |
|---|---:|---:|---:|
| **Post-release KB 80 kph**: steer ret / yaw<2dps / cam<0.5° / orbit | `0.267s` / `0.450s` / `0.633s` / `-8.45°` | **`0.150s` / `0.317s` / `0.333s` / `-2.78°`** | `-44% / -30% / -47% / -67%` |
| **Post-release KB 140 kph**: yaw<2dps / cam<0.5° / orbit | `0.633s` / `0.783s` / `-6.91°` | **`0.433s` / `0.400s` / `-2.39°`** | `-32% / -49% / -65%` |
| **Post-release KB 200 kph**: yaw<2dps / cam<0.5° / orbit / aim | `0.867s` / `1.000s` / `-6.40°` / `-3.04°` | **`0.467s` / `0.400s` / `-2.18°` / `-1.27°`** | `-46% / -60% / -66% / -58%` |
| **Post-release Pad 200 kph**: yaw<2dps / cam<0.5° / overshoot | `0.833s` / `0.967s` / `0.00°` | **`0.450s` / `0.367s` / `0.00°`** | `-46% / -62%` |
| **Post-release Whl 200 kph**: yaw<2dps / cam<0.5° / slipPeak | `0.733s` / `0.867s` / `4.47°` | **`0.483s` / `0.400s` / `2.52°`** | `-34% / -54% / -44%` |
| **Chase cam Sway vs YawLag phase drift / reversal overshoot** | `0.348–0.361°` (`16` vs `13 rad/s`) | **`0.000°` (`22` vs `22 rad/s`), `0.0000°` over** | `-100%` |
| **HS manual steer authority** (`200 / 250 kph`, countersteer unlock) | `9.22° / 8.87°` | **`5.92° / 4.79°` (`100%` unlocked on catch)** | `-36% / -46%` |
| **HS sweeper `250 kph` (`steer=2.8°`)**: peak slip / `CpBehindCg` | `18.90°` / `-0.039 m` | **`1.98°` / `+0.124 m`** | `-90%` slip / stable CoP |
| **HS sweeper `180 / 220 kph` (`steer=2.8°`)**: peak slip | `18.26°` / `19.18°` | **`2.45°` / `2.08°`** | `-87% / -89%` |
| **`250 kph` lane-change maxSlip** (KB / Pad / Whl) | `13.30°` / `10.20°` / `12.22°` | **`4.30°` / `3.78°` / `4.09°`** (`0` flips) | `-68% / -63% / -67%` |
| **Braking `250→80` cold KB**: dist / peakG / t90ms / absDuty | `136.57 m` / `1.83 g` / `117 ms` / `0.00` | **`126.70 m` / `2.35 g` / `67 ms` / `0.97`** | `-9.9 m / +0.52 g / -50 ms` |
| **Braking `250→80` warm analog**: dist / peakG / t15g / absDuty | `127.35 m` / `2.07 g` / `50 ms` / `0.34` | **`126.35 m` / `2.36 g` / `33 ms` / `0.98`** | `-1.0 m / +0.29 g / -17 ms` |
| **Braking `200→0` cold / warm KB**: dist / peakG / t90ms | `104.73 / 100.66 m`, `1.68 / 1.85 g`, `117 ms` | **`100.00 / 99.93 m`, `1.97 / 1.96 g`, `50 ms`** | In real GT3 `95–112 m` |
| **Braking `100→0` cold / warm KB**: dist / peakG / t90ms | `28.91 / 28.62 m`, `1.46 / 1.59 g`, `100 ms` | **`27.83 / 27.80 m`, `1.58 / 1.58 g`, `50 ms`** | `-1.1 m / -50 ms` |
| **Heavy-brake front jounce (`GT3`, arch top `+3.70 cm`)** | `3.72 cm` (`4.02 cm` @2.25g → `+3.2 mm` clip) | **`3.16 cm` phys / `3.06 cm` vis (`+5.4 mm` clear)** | Clip eliminated |
| **Heavy-brake front jounce (`SU7`, arch top `+8.20 cm`)** | `5.21 cm` (`BumpStopStart = 85 mm`) | **`5.21 cm` (`BumpStopStart = 75 mm`, `+3.0 cm` clear)** | Earlier kerb/roll guard |
| **GT3 upshift jerk (`GT3RollAndShiftQuality`)** | `20.7 g/s` | **`15.1 g/s`** (`upRpmErr=127`, `downRpmErr=9`) | `-27%` |

### 0.3 Parameter Provenance & Matching Tests

| Parameter | Value & Unit | Source / Rationale | Matching Test |
|---|---|---|---|
| `FTourChaseCamera::FTuning` (`Lateral/YawLagFreqRadS`, `YawLagGainSec`, `MaxDeg`, `Orbit/AimDegPerG`) | `22.0/22.0 rad/s`, `0.065 s`, `2.5°`, `0.85/0.65°/g` | Tuned: phase-matched critically damped chase cam, zero reversal overshoot | `Camera.Response`, `SteeringPhysics`, `GT3Step9FeelStabilityBraking` |
| `TourSteering::FInputFilter` (`ReturnRate`, `ReverseRate`, `WheelRate`) | `18.0`, `22.0`, `16.0 s⁻¹` | Tuned: crisp `150–167 ms` return & `33 ms` reversal while preserving tap feel | `Drive.Manual`, `SteeringPhysics`, `SteeringHandlingAcceptance` |
| `TourSteering::FHighSpeedSteerParams` (`TaperStart/End`, `HighSpeedAuthorityScale`, countersteer unlock) | `33.33–65.28 m/s`, `0.54×`, `2–6°` slip / `6.9–20.1°/s` yaw | Physics/Tuned: manual high-speed gain taper, 100% unlocked on countersteer | `SteeringPhysics`, `GT3Step9FeelStabilityBraking` |
| `FAeroMap::GT3Race().FrontBalance` / `FrontAeroBalance` | `0.39` (`CopFromFrontM = 1.617 m`, `CpBehindCg = +0.080..0.125 m`) | Real: mid-engine FIA GT3 rear-of-CG aero balance (`38–40%` front) | `Drive.Aero`, `GT3LimitAndTransients`, `GT3Step9FeelStabilityBraking` |
| `Gt3FrontLoadRefN` / `Gt3RearLoadRefN` | `2,915 N` / `3,725 N` | Real: staggered Pirelli P Zero DHE 305/645-18 F vs 325/705-18 R on 42/58 car | `GT3LimitAndTransients`, `GT3Step9FeelStabilityBraking`, `ForceGraphReport` |
| `Gt3Susp::AntiRollFrontNPerM` / `RearNPerM` | `25,500` / `14,500 N/m` (`54%` F roll share, `40 kN/m` total) | Real/Est: planted high-speed & trail-brake balance without inside-front lift | `GT3RollAndShiftQuality`, `GT3LimitAndTransients` |
| `Gt3StaticRearToeInRad` | `+0.20°` / side (`+0.40°` total) | Real: FIA GT3 static rear toe-in (zero straight net force, yaw damping) | `GT3Step9FeelStabilityBraking`, `SteeringHandlingAcceptance` |
| `Gt3Susp::FrontHeavePackerStartM` / `RateNPerM2` & `BumpStopStartM` / `RateNPerM2` | `0.021 m` / `2.4e7 N/m²` (symmetric heave); `0.042 m` / `8.0e6 N/m²` | Real: FIA GT3 front third/heave polyurethane packer protects `37 mm` arch without stiffening single-wheel kerb hits | `GT3Step9FeelStabilityBraking`, `GT3Step7SuspStintLsd` (`kerbPeak=8861 N`) |
| `TourVehicle::BumpStopStart` / `BumpStopRateBase` (SU7) | `0.075 m` / `3.4e6 N/m²` | Est: earlier progressive stop (`>5×` rise preserved, straight stop bit-exact) | `SuspensionModel`, `GT3Step9FeelStabilityBraking` |
| `Gt3Front/RearPistonDiameterM`, `Gt3MasterMaxPressureBar`, `Gt3BrakeBaseFrontBias` | `23.5 / 22.5 mm`, `102 bar`, `0.61` | Real: Huracán GT3 EVO2 Brembo 6F/4R (MoTeC 95–115 bar, 60–63% F bias) | `GT3Step9FeelStabilityBraking`, `GT3LimitAndTransients`, `BrakeStopSuite` |
| `Gt3BrakeAttack/ReleaseTauS`, `Gt3Keyboard/AnalogBrakeAttackPerS`, `Gt3AbsApply/ReleaseRatePerS`, `Gt3PadColdFraction`, `Gt3WarmGridBrakeTempC` | `35/30 ms`, `18/20/32 s⁻¹`, `8/40 s⁻¹`, `0.90`, `110 °C` | Real/Est: braided race lines, Bosch M5 ABS rates, warm formation-lap cast-iron pads | `GT3Step9FeelStabilityBraking`, `BrakeStopSuite` |
| `Gt3HeatFraction` / `Gt3CoolSpeedWPerKPerMps` | `0.065` / `0.16 W/(K·m/s)` | Real/Est: holds Pirelli DHE slicks inside `72–102 °C` operating window on Silverstone | `GT3Step7SuspStintLsd`, `SilverstoneCornerBench` (`72.7/75.1 °C`) |
| `ShiftCutDrivelineTauS` / `AutoDownLugRpm` | `0.020 s` / `3,500 RPM` | Est/Tuned: half-shaft torsional unload compliance + mid-corner lat-G downshift guard | `GT3RollAndShiftQuality` (`15.1 g/s`), `GT3GearboxAndStep4` |

---

## 1. Track Mesh Geometry (`Silverstone.inl`) vs Real FIA Silverstone GP

Measured directly from [`Source/UnrealTour/Track/Silverstone.inl`](../../Source/UnrealTour/Track/Silverstone.inl) (`2,946` survey stations generated from the SketchFab Silverstone 2024 Blender GLB by `Tools/Track/BuildSilverstone.py`) and station windows in [`Source/UnrealTour/Track/CircuitLayout.cpp`](../../Source/UnrealTour/Track/CircuitLayout.cpp):

- **Centerline Length**: **`5,890.917 m`** vs real FIA Silverstone GP **`5,891.0 m`** (delta **`-0.083 m`**, `0.001%` — exact scale).
- **Survey Spacing**: mean `1.99963 m` (`1.99867–1.99967 m`).
- **Full Asphalt Width**: `12.38–17.18 m`, mean **`14.64 m`** (real FIA Silverstone GP: `12–15 m` — matches real track width).
- **Lap 2 Actual AI Path Length**: `5,864.0 m` (`-26.9 m` shorter than centerline via inside apexes).

### Corner-by-Corner Mesh Geometry Audit

| Corner | Station Window (m) | Mean Width (m) | Mesh Centerline `Min R4` / `Min R8` (m) | Net Turn (°) | Baseline AI Path `R_act` (m) | Implied Real FIA `R_real` (m) [Est] | `R_act / R_real` | Geometry Verdict |
|---|---|---:|---:|---:|---:|---:|---:|---|
| **Abbey** (T1) | 225–345 | 14.93 | 60.4 / 62.3 | +58.1 (R) | 102.8 | ~150.0 | **0.69×** | **Significantly tighter** than FIA Abbey (~31% smaller R) |
| **Farm** (T2) | 410–580 | 14.71 | 126.7 / 130.9 | -47.2 (L) | 159.5 | ~215.0 | **0.74×** | Tighter kink; flat-out accel curve |
| **Village** (T3) | 720–822 | 16.69 | 23.0 / 24.2 | +111.2 (R) | 30.9 | ~34.5 | 0.90× | Close to real FIA Village |
| **The Loop** (T4) | 865–975 | 15.61 | 20.4 / 21.2 | -141.7 (L) | 25.0 | ~34.8 | **0.72×** | Tighter hairpin apex (~28% smaller R) |
| **Aintree** (T5) | 1030–1180 | 14.60 | 30.6 / 37.5 | -59.5 (L) | 97.9 | ~134.0 | **0.73×** | Sharp local centerline kink (`30.6 m`), widened by line to `97.9 m` |
| **Brooklands** (T6) | 1760–1940 | 14.86 | 35.3 / 37.3 | -124.8 (L) | 52.8 | ~53.3 | 0.99× | **Matches real FIA Brooklands** |
| **Luffield** (T7) | 1975–2205 | 14.74 | 50.1 / 51.6 | +188.2 (R) | 47.1 | ~48.2 | 0.98× | **Matches real FIA Luffield** |
| **Woodcote** (T8) | 2210–2530 | 14.26 | 150.4 / 156.2 | +57.5 (R) | 203.5 | ~196.0 | 1.04× | **Matches real FIA Woodcote** |
| **Copse** (T9) | 2850–3080 | 14.15 | 70.3 / 81.4 | +78.0 (R) | 99.7 | ~116.0 | **0.86×** | **~14% tighter** than FIA Copse (plus `FitLine` edge margin) |
| **Maggotts** (T10–11) | 3410–3650 | 14.57 | 57.6 / 59.3 | +23.2 (S) | 95.4 | ~150.0 | **0.64×** | **Significantly tighter** T11 right-hand apex (`R4 = 57.6 m`) |
| **Becketts** (T12–13) | 3680–3980 | 14.91 | 70.2 / 70.5 | +39.1 (S) | 63.6 | ~81.5 | **0.78×** | **~22% tighter** pivot at T13 right transition |
| **Chapel** (T14) | 4000–4150 | 15.02 | 112.6 / 114.9 | -32.2 (L) | 154.3 | ~154.0 | 1.00× | **Matches real FIA Chapel** |
| **Stowe** (T15) | 4800–5060 | 14.65 | 82.6 / 85.2 | +119.9 (R) | 85.2 | ~65.5 | 1.30× | Slightly wider apex radius than FIA Stowe (longer `120°` arc) |
| **Vale** (T16) | 5355–5425 | 14.76 | 18.9 / 20.8 | -94.7 (L) | 30.5 | ~34.8 | 0.88× | Slightly tighter chicane entry |
| **Club** (T17–18) | 5430–5725 | 14.55 | 30.1 / 30.5 | +171.0 (R) | 33.7 | ~46.8 | **0.72×** | Tighter first apex (`30.1 m`), second apex `63.8 m` |

**Key Geometry Separation**:
- Because `Silverstone.inl` has materially tighter high-speed corner radii at **Abbey (`0.69×`)**, **Maggotts (`0.64×`)**, **Becketts (`0.78×`)**, and **Copse (`0.86×`)**—and `TourRacingDriver::FitLine` additionally reserves `1.8 m` from each asphalt edge (`P.Bound ≤ 4.75 m`), leaving `~2–3 m` of usable kerb-to-kerb width unused—**raw simulated minimum speeds in those 4 corners cannot physically equal real FIA GT3 speeds without unphysical grip (`>3.0 g`)**.
- All vehicle physics evaluations MUST therefore compare against **Radius-Adjusted GT3 Expected Speed (`Rad-Adj`)** at the measured path radius `R_act`, while using geometrically faithful corners (**Brooklands `0.99×`, Luffield `0.98×`, Woodcote `1.04×`, Chapel `1.00×`, Village `0.90×`, Stowe**) as direct 1-to-1 benchmarks.

---

## 2. Corner-by-Corner, Straight & Lap-Time Benchmark (Baseline `8670cdf` vs Post-Step-9 vs Real GT3)

### 2.1 Flying Lap Summary & Lap-Time Decomposition

| Metric | Cited Real FIA GT3 | Baseline `8670cdf` (AutoDrive Lap 2) | Post-Step-9 (AutoDrive Lap 2) | Car @ 96% Phys Limit [Est] | Real-Slick (`μ=1.62`) on Mesh [Est] |
|---|---:|---:|---:|---:|---:|
| **Flying Lap Time** | **`1:56.569–1:56.602`** (Quali) / **`1:57.9–1:59.5`** (Race) | `2:19.900` (`139.900 s`) | **`2:20.883`** (`140.883 s`)* | `2:05.54` (`125.54 s`) | `1:59.63` (`119.63 s`) |
| **Delta vs Huracán Quali (`116.602 s`)** | `0.00 s` | `+23.30 s` | `+24.28 s`* | `+8.94 s` | `+3.03 s` |
| **Peak Speed (Hangar Straight)** | `255–265 km/h` | `264.1 km/h` (G6) | **`264.1 km/h`** (G6) | `~279.9 km/h` | `~280.8 km/h` |
| **Peak Cornering Lateral G** | `2.0–2.5 g` (Copse / Maggotts) | `1.36 g` (`1.21–1.36 g`) | **`1.37 g`** (`1.20–1.37 g`, AI-capped) | `1.53–1.78 g` | `1.70–2.05 g` |
| **Peak Braking Decel G (AI / Manual)** | `1.9–2.2 g` (240+ km/h) → `1.4–1.5 g` | `1.92 g` (AI) / `1.83–2.07 g` (Man) | **`2.00 g` (AI)** / **`2.35–2.39 g` (Man)** | `2.10–2.35 g` | `2.10–2.35 g` |
| **Tire Tread Temp (End of Lap 2)** | `80–95 °C` (`72–102 °C` window) | `64.1 °C` FL / `65.8 °C` RL (`μ=0.973`) | **`72.7 °C` FL / `75.1 °C` RL (`μ=0.997`)** | — | — |
| **Contact Loss Frames** | `0` | `0` (`maxError 5.12 m`) | **`0`** (`maxError 5.12 m`) | — | — |

*\*Post-Step-9 AI Lap 2 (`+0.98 s` vs baseline) reflects `TourRacingDriver` (`ai` team domain, intentionally untouched) still capping lateral targets at `1.27 g` / `19.2 kN` brake while our new mid-corner lat-G downshift inhibit cleanly holds one gear higher in Luffield/Copse/Becketts/Chapel rather than kicking down mid-corner. Every heavy braking zone gained `+0.18 to +0.45 g` peak braking decel and tire grip rose from `0.973 -> 0.997`.*

**Decomposition of the Baseline Gap (`~23.3 s` vs `116.60 s`)**:
1. **`~14.36 s` (`62%`) — `TourRacingDriver` AI Planner Cap (`ai` team domain)**: Omitting aero downforce in `UpdateSpeeds()`, leaving `BrakeForce = 19.2 kN` unset in `UseGT3()`, and budgeting `0.42` driven grip share instead of `0.58`.
2. **`~5.91 s` (`25%`) — Vehicle Physics (`DryMu = 1.44` ceiling; cooling & brake torque now FIXED in Step 9)**: Step 9 eliminated lap-long tire cooling (`64→75 °C`, `+2.4%` grip restored) and high-speed brake torque starvation (`1.83→2.35 g`). Remaining physics ceiling gap is purely dry slick peak friction (`DryMu = 1.44` vs rubbered-in Pirelli DHE qualifying `~1.60–1.65`, preserved deliberately so all existing `Drive.GripAndTiming`/`BrakeStopSuite` gates stay unmodified).
3. **`~3.03 s` (`13%`) — Track Mesh Geometry & Edge Margin (`track` / `ai` team domain)**: Tighter high-speed radii at Abbey/Copse/Maggotts/Becketts/Loop/Club + `FitLine` `1.8 m` edge reserve.

### 2.2 All 15 Silverstone GP Corners (Flying Lap 2)

| Corner | Cited Real GT3 Min (km/h) / Gear | Baseline `8670cdf` Min (km/h) / LatG / BrkG | Post-Step-9 Entry / **Min** / Exit (km/h) | Post Gear | Post LatG / **BrkG** | `R_act` (m) | Rad-Adj GT3 (km/h) | Car Phys Limit (km/h) | Remaining Gap Diagnosis |
|---|---|---:|---|---:|---:|---:|---:|---:|---|
| **Abbey** (T1) | 180–210 / G5 | 125.5 / 1.23 / 1.46 g | 147.4 / **124.9** / 145.6 | 4 | 1.21 / **1.91 g** | 103.8 | 159.2 | 145.9 | Mesh Geometry + AI Planner (lat) + DryMu |
| **Farm** (T2) | 210–230 / G5 | 161.6 / 1.31 / 0.81 g | 171.0 / **161.4** / 175.9 | 4 | 1.31 / **1.13 g** | 159.7 | 189.6 | 189.5 | Mesh Geometry + AI Planner (prev-exit/lat) |
| **Village** (T3) | 75–90 / G2 | 68.1 / 1.24 / 1.89 g | 94.6 / **67.8** / 99.8 | 2 | 1.22 / **1.89 g** | 31.1 | 79.4 | 75.8 | AI Planner Cap (lat) |
| **The Loop** (T4) | 75–88 / G1–2 | 59.9 / 1.22 / 1.47 g | 89.4 / **59.4** / 96.6 | 1 | 1.23 / **1.49 g** | 25.0 | 70.4 | 67.6 | Mesh Geometry + AI Planner (lat) |
| **Aintree** (T5) | 150–170 / G3–4 | 120.2 / 1.23 / 0.70 g | 130.2 / **119.5** / 145.4 | 3 | 1.22 / **0.90 g** | 99.2 | 137.6 | 142.2 | Mesh Geometry + AI Planner (prev-exit/lat) |
| **Brooklands** (T6) | 95–110 / G2–3 | 90.4 / 1.27 / 1.50 g | 135.0 / **90.6** / 122.6 | 3 | 1.27 / **1.68 g** | 53.0 | 104.5 | 100.4 | AI Planner Cap (lat+brk) |
| **Luffield** (T7) | 90–105 / G2–3 | 83.9 / 1.27 / 1.24 g | 109.1 / **83.9** / 138.9 | 3 | 1.26 / **1.52 g** | 47.0 | 98.2 | 94.1 | AI Planner Cap (lat) |
| **Woodcote** (T8) | 185–215 / G4–5 | 141.7 / 1.36 / 0.49 g | 141.8 / **141.8** / 204.6 | 3 | 1.37 / **0.53 g** | 203.1 | 200.0 | 222.2 | AI Planner Cap (prev-exit/lat) |
| **Copse** (T9) | 175–190 / G4 | 125.7 / 1.28 / 1.54 g | 181.1 / **125.3** / 158.0 | 5 | 1.27 / **1.99 g** | 100.2 | 161.4 | 143.0 | Mesh Geometry + AI Planner (lat) + DryMu |
| **Maggotts** (T10–11) | 195–220 / G4–5 | 119.7 / 1.21 / 1.61 g | 220.2 / **119.3** / 141.9 | 4 | 1.20 / **1.65 g** | 96.9 | 158.4 | 140.3 | Mesh Geometry + AI Planner (lat) + DryMu |
| **Becketts** (T12–13) | 135–160 / G3–4 | 100.8 / 1.29 / 1.21 g | 154.8 / **101.0** / 129.8 | 4 | 1.28 / **1.53 g** | 63.9 | 124.5 | 111.1 | Mesh Geometry + AI Planner (lat) + DryMu |
| **Chapel** (T14) | 175–205 / G4–5 | 142.0 / 1.31 / 0.40 g | 139.9 / **139.9** / 184.1 | 4 | 1.28 / **0.29 g** | 155.7 | 190.0 | 186.5 | AI Planner Cap (prev-exit/lat) |
| **Stowe** (T15) | 115–140 / G3 | 115.1 / 1.27 / 1.52 g | 171.3 / **115.0** / 148.2 | 4 | 1.26 / **1.78 g** | 84.9 | 142.1 | 130.1 | AI Planner Cap (lat) + DryMu |
| **Vale** (T16) | 75–88 / G2 | 66.9 / 1.21 / 1.92 g | 91.6 / **66.5** / 85.0 | 2 | 1.21 / **2.00 g** | 30.5 | 78.0 | 75.0 | Mesh Geometry + AI Planner (lat) |
| **Club** (T17–18) | 90–102 / G2–3 | 68.8 / 1.34 / 1.16 g | 89.5 / **68.7** / 160.1 | 2 | 1.35 / **1.41 g** | 34.4 | 83.6 | 79.9 | Mesh Geometry + AI Planner (lat) |

### 2.3 Three Major Straights (Flying Lap 2)

| Straight | Station Window (m) | Cited Real GT3 Peak (km/h) | Baseline `8670cdf` Peak (km/h) | Post-Step-9 Peak (km/h) | Sim Gear | Post Downforce / Drag (N) | Notes |
|---|---|---:|---:|---:|---|---:|---|
| **Hamilton Straight** | 5725–225 | 232–246 | 231.4 | **231.4** | G5 | 6,728 / 2,403 | Limited by AI Club exit (`68.7` vs `90–102`) & early Abbey lift |
| **Wellington Straight** | 1180–1760 | 245–258 | 247.5 | **247.7** | G6 | 7,820 / 2,753 | Matches real GT3 range cleanly |
| **Hangar Straight** | 4150–4800 | 255–265 | 264.1 | **264.1** | G6 | 9,044 / 3,131 | Matches real GT3 V-max; see BoP note in Section 3.4 |

---

## 3. Physics Status & Cross-Team Handoffs

### 3.1 Fixed in Step 9 (Physics Domain — Done)
- **Tire Thermal Cooling (`UltraDrive.h`)**: Updated GT3 slick `HeatFraction` (`0.05 → 0.065`) and `CoolSpeedWPerKPerMps` (`0.28 → 0.16`). End-of-Lap-2 tread temperatures rose from `64.1 / 65.8 °C` (`μ = 0.973`) to **`72.7 / 75.1 °C`** (`μ = 0.997`), eliminating cold-tire grip loss across all 15 corners.
- **High-Speed Braking Torque & Latency (`UltraDrive.h`)**: Upgraded GT3 Brembo 6F/4R hardware (`23.5/22.5 mm` pistons, `102 bar`, `61%` front bias, `35/30 ms` braided lines, `18/20/32 s⁻¹` pedal ramp, `110 °C` warm grid pads). Manual `250→80 km/h` jumped from `1.83 → 2.35 g` (`absDuty 0.00 → 0.97`, `-9.9 m`, `-50 ms` bite latency), and even AI-capped Silverstone braking rose `+0.18 to +0.45 g` at Abbey (`1.91 g`), Copse (`1.99 g`), Brooklands (`1.68 g`), Stowe (`1.78 g`), and Vale (`2.00 g`).
- **High-Speed Aero/Tire/Toe Stability & Fender Clearance (`TourAero.cpp`, `TourVehicle.h`, `TourContact.h`, `UltraDrive.h`, `TourSteering`, `TourChaseCamera`)**: Moved GT3 aero CoP behind CG (`FrontBalance = 0.39`, `CpBehindCg = +10.5 to +12.5 cm`), staggered Pirelli DHE load refs (`2,915 / 3,725 N`), `25.5/14.5 kN/m` ARBs, `+0.20°/side` static rear toe-in, front third/heave packer (`21 mm` onset, `3.16 cm << 3.70 cm` arch clearance), matched `22 rad/s` chase camera (`-60%` settle, `0.00°` overshoot), and speed-tapered manual steering (`0.54×` @235+ km/h, 100% unlocked on countersteer).

### 3.2 Recommended Cross-Team Follow-Ups (Outside Physics Domain)
- **`ai` team (`Source/UnrealTour/TourRacingDriver.cpp`, ~14.4 s/lap)**:
  1. Include speed-squared aero downforce + drag in `UpdateSpeeds()` (currently plans constant `0.88 * DryMu * g = 1.27 g` with zero aero, capping Abbey/Copse/Maggotts/Becketts `+15 to +43 km/h` below the car's physical limit).
  2. Set `BrakeForce` explicitly in `FVehicleEnvelope::UseGT3()` (currently left at `19,200 N` default instead of `~28–30 kN` downforce-assisted GT3 peak).
  3. Set `DrivenGripFraction = 0.58` (rear static weight share) rather than `min(0.42, 0.58) = 0.42`, and relax `FitLine()` `1.8 m` edge reserve to allow realistic kerb-to-kerb apex use.
- **`track` team (`Source/UnrealTour/Track/Silverstone.inl`, ~3.0 s/lap)**:
  - Centerline length (`5,890.92 m`) and width (`14.64 m`) match FIA Silverstone exactly; if closer 1-to-1 corner speeds are desired at Abbey (`0.69×`), Maggotts (`0.64×`), Becketts (`0.78×`), and Copse (`0.86×`), widening those 4 spline radii would align raw minimum speeds with real FIA GT3 telemetry.
- **BoP Power / Slick Peak Friction Note (Future Physics Step)**:
  - Once `ai` utilizes full aero + late Stowe braking, unrestricted `470.7 kW` (`640 PS`) road-spec V10 power will push Hangar V-max toward `~275–280 km/h` (real FIA GT3 BoP runs `~410–435 kW` with restrictors), while raising `DryMu` from `1.44 → ~1.60` (matching rubbered-in Pirelli DHE slicks) would recover the remaining `~5.9 s` corner-speed gap on real-radius curves.

---

## 4. Verification Gate Summary (Step 9)

- `Build.cmd` + `Check.cmd -ExistingBuild`: **PASS** (all automated tests + SU7 Smoke + Probe + LapTest + 2-lap SU7 AutoDrive, `contactLoss = 0`).
- `UnrealTour.Drive.GT3Step9FeelStabilityBraking` + `GT3RollAndShiftQuality` + `GT3LimitAndTransients` + `GT3Step7SuspStintLsd` + `GT3GearboxAndStep4` + `SteeringHandlingAcceptance` + `SteeringPhysics` + `Camera.Look/Response` + `BrakeStopSuite`: **14/14 PASS** (zero loosened thresholds).
- GT3 Smoke (`-TourCar=GT3 -TourSmoke`): **PASS** (`contacts=4 Z=50.000 speed=0.00`).
- GT3 2-lap AutoDrive: **PASS** (`laps=2 contactLoss=0 Vmax=264.1 km/h`).
- `Tools/ForceGraphReport.py`: **10/10 PASS** GT3 (`peak_load ratio=1.0000`, `front_share=0.374`, `force_identity max=0.002 N`) & **10/10 PASS** SU7 (`ratio=0.9999`) + self-test PASS.
- `Tools/DriverAssistBench.py`: **130/130 PASS** GT3 & **133/133 PASS** SU7 + self-test `181/181` PASS.
- `Tools/SilverstoneCornerBench.py`: self-test `22/22` PASS + Post-Step-9 GT3 report verified.

---

## 5. Reproducible Benchmark Commands

```powershell
# 1. Verify benchmark tool self-test (stdlib-only Python 3)
python Tools/SilverstoneCornerBench.py --self-test

# 2. Capture 2-lap GT3 Silverstone telemetry (headless 60 Hz fixed timestep)
$dir = "$PWD\Saved\SilverstoneBench\post_step09_gt3"
New-Item -ItemType Directory -Path $dir -Force | Out-Null
& "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" `
  "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -benchmark -UseFixedTimeStep -FPS=60 -TourCar=GT3 -TourAI -TourAILaps=2 -TourIgnoreUserSettings `
  "-TourOutput=$dir" "-TourPowerLog=$dir\power.csv" "-abslog=$dir\ai_gt3.log"

# 3. Run corner-by-corner benchmark & ForceGraph / DriverAssist reports
python Tools/SilverstoneCornerBench.py --csv "$dir\power.csv" --label "Post-Step-9" `
  --markdown-out "$dir\bench_post_step09.md" --json-out "$dir\bench_post_step09.json"
python Tools/ForceGraphReport.py "$dir\power.csv" --log "$dir\ai_gt3.log" --out "$dir\force_graph"
python Tools/DriverAssistBench.py "$dir" "$dir\ai_gt3.log" "$dir\force_graph\report.md" --vehicle gt3 --gates none
```

---

## 6. Cited Real-World Sources

1. **2025 British GT Silverstone 500 Pole & All-Time GT3 Lap Record (`1:56.569`, Marvin Kirchhöfer, McLaren 720S GT3 Evo)**:
   - DailySportscar — https://www.dailysportscar.com/2025/04/26/optimum-mclaren-takes-silverstone-500-pole.html
   - British GT Official 2025 Silverstone 500 Results — https://www.britishgt.com/results?filter_season=2025&filter_meeting=102&filter_session=13
2. **2024 British GT Silverstone 500 Qualifying (`1:56.602`, Sandy Mitchell, #78 Barwell Motorsport Lamborghini Huracán GT3 EVO2)**:
   - DailySportscar — https://www.dailysportscar.com/2024/04/27/2-seas-mercedes-on-pole-for-silverstone-500.html
3. **GT World Challenge Europe / Blancpain Endurance Cup Silverstone Qualifying (`1:56.637`–`1:56.802`)**:
   - GT World Challenge Europe — https://www.gt-world-challenge-europe.com/
4. **Silverstone GP GT3 Corner-by-Corner Speeds, Gears & Braking Guides (Abbey through Club, Wellington & Hangar Straights)**:
   - Coach Dave Academy Silverstone ACC GT3 Track Guide — https://coachdaveacademy.com/tutorials/silverstone-track-guide/
   - Driver61 Definitive Track Guide to Silverstone GP Circuit — https://driver61.com/the-definitive-track-guide-to-silverstone-gp-circuit/
   - TrackTitan Silverstone GT3 Telemetry & Corner Guides — https://www.tracktitan.io/
5. **Lamborghini Huracán GT3 EVO2 Technical Specifications (5.2L V10, 6-speed sequential, 380/355 mm steel rotors, 6F/4R calipers, Bosch ABS, Pirelli P Zero 305/645-18 / 325/680-18 F & 325/705-18 R slicks, 2,648 mm wheelbase)**:
   - Lamborghini Squadra Corse — https://www.lamborghini.com/en-en/motorsport/motorsport-models/huracan-gt3-evo2
   - Official Silverstone GP FIA Circuit Length (`5.891 km` / `5,891 m`, 18 corners, `~770 m` Hangar Straight) — https://www.silverstone.co.uk/
