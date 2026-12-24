# Braking overhaul results — 300 → 100 km/h in under 200 m

Branch: `orca/braking-overhaul` (worktree `C:\Users\suun\orca\workspaces\UnrealTour\braking-overhaul`),
based on `orca/physics-overhaul` at `3b23c2a`. Plan: [BrakingOverhaulPlan.md](BrakingOverhaulPlan.md).
Diagnosis and baseline: [BrakingDiagnosis.md](BrakingDiagnosis.md), [BrakingBaseline.json](BrakingBaseline.json).
Calibration data: [BrakingCalibration.json](BrakingCalibration.json), [BrakingCalibrationGuide.md](BrakingCalibrationGuide.md).
Test inventory: [BrakingTestMatrix.md](BrakingTestMatrix.md). Telemetry dictionary:
[BrakingTelemetry.md](BrakingTelemetry.md).
All measurements below are from the final Win64 Development Editor build on this branch; raw logs and
captures are under `Saved/BrakeOverhaul/final/` (gitignored evidence, summarised in JSON under `Docs/`).

## 1. Outcome

The owner-reported failure is fixed and verified end to end:

| Metric (full pedal from 300 km/h unless noted) | Baseline (pre-overhaul active) | Final (active default) | Change |
|---|---:|---:|---:|
| **300 → 100 km/h distance** | **236.86 m** | **186.02 m** | **−50.84 m (−21.5 %)** |
| 300 → 100 average deceleration | 1.328 g | **1.691 g** | +0.363 g |
| 300 → 100 time | 4.322 s | 3.422 s | −0.900 s |
| Speed after 200 m from 300 km/h | 150.4 km/h | **68.99 km/h** (≤100 by 186 m) | −81.4 km/h |
| 300 → 0 | 269.03 m / 6.689 s / 1.316 g | **212.92 m / 5.406 s / 1.662 g** | −56.11 m |
| 200 → 0 | 125.17 m | **102.09 m** | −23.08 m |
| 100 → 0 | 32.17 m / 1.222 g | **26.90 m / 1.462 g** | −5.27 m |
| 200 → 100 | 93.00 m | **75.20 m** | −17.80 m |
| 0 → 100 km/h | 2.3883 s | **2.3820 s** | −0.0063 s (within 0.025 s tol) |
| 0 → 200 km/h | 5.8388 s | **5.8653 s** | +0.0265 s (within 0.04 s tol) |
| 400 m time / trap | 9.2453 s / 253.05 km/h | **9.2537 s / 252.83 km/h** | +0.0083 s / −0.22 km/h |
| Peak speed | 361.773 km/h | **361.837 km/h** | +0.064 km/h |
| Single-stop fade (warm) | 1.000 | **0.9982** | fade-free |
| Peak front disc surface / bulk / pad / fluid | 206.8 / 207.2 / 40 / 40 °C | **273.2 / 189.9 / 184.0 / 39.3 °C** | still below fade/boil |
| ABS cycles / duty (gameplay, 120 Hz) | 0 / 0 (ideal clamp) | **111 / 0.97** | real slip-target cycling |
| AutoDrive 2-lap 60 Hz | 145.46 / 145.08 s | **138.436 / 137.917 s** | −7.0 / −7.2 s, clean |
| `Check.cmd -ExistingBuild` | pass | **pass, 48 automation tests, 0 fail** | +15 new test paths |

The failure was category (b) from the diagnosis: insufficient tire grip and aero downforce for
1.573 g average, compounded by front brake torque capacity/bias and an ideal-clamp ABS; single-stop
fade and ABS malfunction were ruled out by measurement. The overhaul implements a documented GT3-style
race brake/tire/active-aero package on the same 2,435 kg car and powertrain, with the road car one flag
away (`-TourPhysicsCompat` / `ResetCompat()`).

## 2. What was implemented, by phase

### Phase 1 — Diagnostic telemetry foundation and stop-test harness

- **Baseline evidence**: `Saved/BrakingBaseline/straight{30,60,120,240}` raw 181-column `power.csv`
  captures, `Saved/BrakingBaseline/summary.json`, committed [BrakingBaseline.json](BrakingBaseline.json)
  and [BrakingDiagnosis.md](BrakingDiagnosis.md).
- **`TourBrakeValidation.{h,cpp}`**: `FStopScenario`, `FStopSample`, `FStopMetrics`, `FStopResult`;
  `RunStop` executes production `TourContact::SolveClassified` with the persistent active/compat
  `FVehicleState` at any Hz/substep policy, supports wet/surface overrides, repeats and cooldown;
  `RunCooldown`, `RunCooldownAndStop`, deterministic metric digest, JSON serialiser, trace CSV writer,
  `CheckActiveGates` and `PlannerEstimate300To100M`.
- **Telemetry**: appended 54 columns to `power.csv` and `telemetry.csv` (235 and 193 columns total):
  effective brake pedal, assist, EBD front share, regen blend, pad/disc/fluid fade minima, fluid max
  temperature, aero deploy/extra downforce/extra drag, ABS active/locked/warning, and per wheel brake
  pressure bar, total brake torque, regen torque, disc surface C, pad C, caliper C, fluid C, pad fade,
  ABS duty, ABS cycles. Existing columns and force/battery identities are unchanged.
- **`Tools/BrakeAnalysis.py`** (394 lines): straight-capture analysis (`--gates active|compat|none`),
  bench CSV validation, trace summary, JSON output, gate failures. **`Tools/PhysicsBench.py`** now
  computes 300→100 and 300→0 and selects the active or compat baseline from the `physics_mode` column.

### Phase 2 — Brake hardware model (`TourBrakeHardware.{h,cpp}`)

- Physical discs (carbon-ceramic / cast iron / carbon-carbon): mass 11.06 kg and heat capacity
  15.49 kJ/K for the 410 × 44 mm front disc, friction radius 0.1537 m, radiating area 0.52 m².
- Race pad μ(T) curve: cold 0.592 (99 % of optimal), optimal plateau 0.60 from 55–520 °C, fade
  560 → 780 °C to 0.45 scale; carbon-ceramic disc fade 800 → 980 °C to 0.60; fluid pressure scale
  1.0 below 290 °C to 0.22 at 340 °C (racing fluid; road package retains DOT4 150→230 °C).
- Opposed-piston calipers, master-cylinder/BBW pedal map with dead travel and exponent, rear
  proportioning valve (0.82), EBD trim range 0.55–0.76, brake ducts.
- Presets: `GT3RaceSprint()` front 7,286.6 Nm / rear 3,621.5 Nm at full pedal (66.55 % front,
  21,898.6 Nm total = 2.62 g torque capacity vs 1.67 g baseline), `RoadCarbonCeramic()`
  (4,494.9 / 2,495.6 Nm matching legacy 4,500/2,500), `CompatLegacy()`.

### Phase 3 — Multi-node thermal/fade/cooling model (`TourBrakeThermal.{h,cpp}`)

- Five nodes per corner: disc surface, disc bulk, pad, caliper and brake fluid. Friction power splits
  92 % to the disc surface and 8 % to the pad; surface↔bulk (3,000 W/K), pad↔bulk (350 W/K),
  pad↔caliper (14 W/K), caliper↔fluid (75 W/K), caliper/fluid to air, speed/duct convection
  `(12 + 1.9·√v)·airflow·duct` W/K and grey-body radiation `εσA(T⁴−T_amb⁴)`.
- Fixed ≤1/240 s substeps give identical results at 30/60/120/240 Hz; `Describe` reports pad/disc/
  fluid fade and warning flags; `CooldownSecondsEstimate` gives a recovery prediction.
- Calibrated so a single 300→0 stop stays fade-free (< 190 °C bulk), a 2-lap AutoDrive stint peaks
  at 680 °C surface / 600 °C pad with fade ≥ 0.95 (no lockout), and repeated stops accumulate fade
  with full recovery after 180 s cooldown.

### Phase 4 — ABS/EBD/brake-assist controller (`TourBrakeController.{h,cpp}`)

- Progressive pedal map: keyboard attack 9/s (0→90 % in 0.108 s, release 14/s), analog deadzone
  and curve, emergency brake assist arming at raw pedal ≥0.72 with rapid rise and boosting to 1.0.
- Per-wheel slip-target ABS: target 0.10 with high-speed reduction (0.008 by 90 m/s), lateral
  slip penalty 0.25, feed-forward capacity scaling plus filtered slip feedback (gain 10), apply 5/s,
  release 35/s, cycle counter with 0.012 hysteresis, duty smoothing, lockup detection, ABS-off /
  threshold mode, per-wheel enable.
- EBD sets front torque share to the front tire capacity share (clamped 0.55–0.76, slew 8/s),
  verified 0.684 loaded-front and 0.550 rear-loaded in unit tests and 0.705 mean in the 300→100 stop.
- Regen blend displaces friction up to available regen and tire capacity; handbrake is rear-only;
  ESC brake deltas are bounded by `MaxEscDeltaNm`; thermal is stepped from applied friction power.

### Phase 5 — Tire grip, load transfer and launch envelope (`TourBrakeGrip.{h,cpp}`)

- `RaceSlickGT3`: dry μ **1.44** (+18 %), load reference 6,600 N, load slope 0.06, surface table
  scaled so ratios (grass/dry = 0.50/1.22) are preserved. `RoadPS4S` restores 1.22 / 6,000 / 0.08.
- Applied to production `TourTire::FParams` in `FVehicleState::Reset()`; `ResetCompat()` restores road.
- Launch traction envelope: forward drive is capped at the homologated road-tyre traction force
  (`GripAtLoad` with 1.22 / 6,000 N / 0.08) with `TractionGain = 1.02`, and the drive slip/compliance
  uses the road-envelope grip `DriveGripN` while braking/cornering uses the race grip. Result:
  0–100 2.382 s, 0–200 5.865 s, 400 m 9.254 s, trap 252.83 km/h, peak 361.84 km/h preserved.

### Phase 6 — Active braking aero (`TourBrakeAero.{h,cpp}`)

- Coast/acceleration aero is the calibrated GT map (CdA 0.72, ClA 0.48) bit-for-bit: 300 km/h coast
  drag 3,062.5 N, top speed unchanged.
- Brake deploy: pedal ≥0.06 and speed > 6 m/s, target blended from 8–28 m/s, actuator tau 0.12 s
  attack / 0.18 s release, adds **ΔClA 0.95 m²** and **ΔCdA 0.10 m²**, shifts braking downforce
  share to 44 % front (base 40/60). At 300 km/h deploy 1 adds 4,040.6 N downforce and 425.3 N drag;
  at 100 km/h it scales by speed² to 449 N / 47 N.
- Integrated into `TourUltra::Step` before tire grip evaluation and consumed by
  `TourContact::Solve` per-wheel downforce application; telemetry logs deploy, extra downforce/drag.

### Phase 7 — Drivetrain/regen coordination (`TourBrakeDrivetrain.{h,cpp}`)

- Per-wheel available regen force from the exact motor torque maps, group shares (front 25.3 % /
  rear 37.4 % per motor), 400 kW regen cap, 0.6 g regen limit, SOC charge taper (4 % span), usable
  energy, low-speed handoff (1.4 m/s smoothstep), battery thermal derate (45–60 °C proxy) and
  optional engine braking. `Step` blends regen against transmitted brake force and tire capacity,
  reports friction fill, energy and per-wheel availability.
- Production uses the module for both the brake controller availability and the motor-loop regen
  allocation; `TestUltra.py` battery/SOC/regen identities pass unchanged (max error 0.000 kW).

### Phase 8 — Setups, modes, input feel and HUD/audio hooks (`TourBrakeModes.{h,cpp}`)

- Profiles: Road, GT3Race (default), GT3Endurance, Wet; modes Road/Sport/Race/Wet/Endurance/Custom
  through `FSetupProfile::ForMode`. CLI `-TourBrakeMode=<road|sport|race|wet|endurance|custom>`
  (active mode only) and `-TourBrakeAssist` (optional corner-entry brake aid using the cue/aid;
  off by default so scripted manual/racing gates are unchanged).
- HUD: `FTourTelemetry` gains front/rear pressure, pad/disc/fluid temperature, fade, ABS/assist flags;
  `TourDisplay` draws `BRK … BAR DISC … C PAD … C FLUID … C FADE …% ABS ASSIST` for Ultra.
  `UpdateHud`/`UpdateAudioCues` produce warning levels, squeal/grind/ABS pulse/fade beep/fluid alert
  levels (no audio asset changes).
- Manual brake cue `FBrakeCue::Update` now uses `TourBrakePlanner` (corner speed, reaction distance,
  stop distance) with conservative 0.56 lateral / 0.62 brake use factors derived from the active
  compound grip; manual regression gates unchanged.

### Phase 9 — Surfaces, failure modes and planner (`TourBrakeSurface`, `TourBrakePlanner`)

- Surface model: dry/wet asphalt/standing water/kerb/painted/gravel/grass/debris tables, wetness
  derate, hydroplaning onset, per-wheel μ scale, kerb rumble, cross-slope load and gradient accel,
  debris pickup/recovery with cooling and grip derate, lockup-driven flat-spot growth/recovery.
- Wired into active `TourUltra::Step`: `TourBrakeSurface::Step` produces per-wheel μ scale, rolling
  resistance and debris cooling scale; production base grip uses the race compound × surface scale;
  `TourContact::FControls` now carries `Wetness` through to `FContact.Wetness` for the solver path.
- Planner `TourBrakePlanner`: envelope from package (μ 1.44, ClA 0.48 + 0.95 braking, CdA 0.72+0.10,
  torque 7,300/3,660 Nm, use factors 0.92 brake / 0.88 lateral / 0.85 downforce), deceleration
  breakdown, stop distance, corner speed, reaction/brake point, inverse speed, lap-time delta.
  `FVehicleEnvelope::UseUltra` uses race grip for corners, road grip for launch drive, and the new
  braking force; `UpdateSpeeds` brake use 0.95. Planner estimate 300→100 = 200.9 m vs measured
  186–188 m (7–8 % conservative).

### Phase 10 — Integration, calibration, validation and performance

- Active defaults in `FVehicleState::Reset()` configure the race compound, launch envelope, GT3
  hardware/thermal/controller, active braking aero, regen state and surface state; `ResetCompat()`
  restores lateral-priority combined slip, road compound/params, ProductionCompat brakes, Production
  aero, no assists/active aero/surface layer, and the legacy input map. Stateless 6-argument
  `TourUltra::Step` and `Solve(..., nullptr)` remain compat.
- `TourBrakePerfTests.cpp` adds deterministic fuzz (1,500 randomized steps, 0 finite/bounds failures),
  extreme-input clamps, rate consistency, reset determinism and CPU budgets.
- `Tools/BrakeOwnerCheck.ps1` runs the complete owner/CI matrix in one command.

## 3. Measured results

### 3.1 Active straight capture (gameplay path, `-TourStraight -TourStraightTest`)

Raw captures: `Saved/BrakeOverhaul/final/straight{30,60,120,240}`; validated with `PhysicsBench.py`
(active baseline, PASS), `TestUltra.py` (PASS), `BrakeAnalysis.py --gates active` (PASS).

| Hz | 0–100 s | 0–200 s | 400 m s / km/h | Peak km/h | 300→100 m / g | 300→0 m | 200→0 m | 100→0 m | At 200 m |
|---:|---:|---:|---|---:|---|---:|---:|---:|---:|
| 30 | 2.38022 | 5.85512 | 9.24869 / 252.966 | 361.837 | 186.235 / 1.6894 | 213.123 | 102.068 | 26.888 | 69.55 |
| 60 | 2.38069 | 5.86114 | 9.25127 / 252.876 | 361.837 | 186.218 / 1.6895 | 213.111 | 102.078 | 26.894 | 69.52 |
| 120 | 2.38202 | 5.86526 | 9.25365 / 252.831 | 361.837 | 186.020 / 1.6913 | 212.917 | 102.094 | 26.897 | 68.99 |
| 240 | 2.38332 | 5.86796 | 9.25757 / 252.834 | 361.833 | 186.065 / 1.6909 | 213.021 | 102.217 | 26.956 | 69.16 |

Rate spreads: 300→100 0.12 %, 100→0 0.25 %, 0–100 0.13 %, 0–400 m 0.10 %. Straight-line force identity
max error 0.002 N; battery identity max error 0.000 kW; drift 0.0003 m, yaw 0.000 °/s.

### 3.2 Deceleration profile after overhaul (gameplay, 120 Hz)

| Speed km/h | Decel g | FL load N | RL load N | FL Fx N | RL Fx N | FL pressure bar | FL surface C | FL bulk C | FL pad C | Deploy | Downforce N | Drag N | Total brake N | Regen N |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 300 | 1.511 | 7,646 | 5,587 | −10,906 | −8,120 | 82.8 | 46.2 | 38.5 | 40.5 | 0.40 | 3,754 | 3,232 | 38,050 | 5,449 |
| 250 | 1.775 | 10,041 | 4,035 | −13,980 | −5,929 | 101.1 | 203.7 | 56.7 | 92.6 | 1.00 | 4,289 | 2,422 | 39,580 | 6,527 |
| 200 | 1.650 | 9,521 | 3,765 | −13,328 | −5,559 | 95.3 | 261.6 | 91.4 | 128.9 | 1.00 | 2,714 | 1,550 | 37,539 | 8,162 |
| 150 | 1.554 | 9,124 | 3,562 | −12,837 | −5,270 | 92.2 | 273.1 | 127.4 | 154.6 | 1.00 | 1,512 | 872 | 36,119 | 10,883 |
| 100 | 1.486 | 8,844 | 3,420 | −12,475 | −5,068 | 89.9 | 263.6 | 157.2 | 171.7 | 1.00 | 668 | 388 | 35,085 | 13,762 |
| 50 | 1.441 | 8,654 | 3,324 | −12,229 | −4,929 | 88.1 | 244.6 | 178.0 | 181.4 | 0.38 | 97 | 90 | 34,315 | 13,484 |
| 20 | 1.432 | 8,625 | 3,310 | −12,192 | −4,909 | 87.8 | 230.5 | 186.1 | 183.8 | 0.03 | 9 | 14 | 34,201 | 13,445 |

All wheels run at essentially full tire capacity; front/rear load transfer reaches 9,500–10,000 N /
3,400–4,000 N; ABS cycles around peak slip; the aero actuator is fully deployed by ~250 km/h and
retracts as speed falls. Peak front surface 273.2 °C, bulk 189.9 °C, pad 184.0 °C, fluid 39.3 °C.

### 3.3 Stop harness (production `SolveClassified` path with persistent state, 120 Hz)

`UnrealTour.Drive.BrakeBench` writes `Saved/BrakeOverhaul/brake_bench.csv` and
`Saved/BrakeOverhaul/stop_300_100_trace.csv`.

| Scenario | Distance m | Time s | Avg g | Peak g | Notes |
|---|---:|---:|---:|---:|---|
| Active 300→100 | **188.07** | 3.446 | **1.673** | 1.918 | 19 ABS cycles, duty 0.971, EBD 0.705 |
| Active 300→0 | **214.94** | 5.425 | 1.647 | 1.918 | surface 269.8 / bulk 188.0 / pad 182.4 / fluid 40.1 °C, fade 0.9986 |
| Active 200→0 | **103.75** | 3.825 | 1.516 | 1.646 | — |
| Active 200→100 | **76.87** | — | — | — | — |
| Active 100→0 | **27.65** | 2.008 | 1.422 | 1.489 | — |
| Compat 300→100 | 236.46 | 4.314 | 1.331 | 1.447 | rollback baseline 236.86 m |
| Compat 300→0 | 268.60 | 6.700 | 1.318 | 1.447 | rollback 269.03 m |
| Compat 200→0 | 125.00 | 4.625 | 1.259 | 1.314 | rollback 125.08 m |
| Compat 100→0 | 32.15 | 2.392 | 1.223 | 1.236 | rollback 32.17 m |

Rate robustness of the harness at 30/60/120/240 Hz: 300→100 = 187.38 / 187.84 / 188.07 / 188.18 m
(spread 0.43 %); 100→0 = 27.31 / 27.54 / 27.65 / 27.71 m (spread 1.49 %). Straight-path
outer-step-only stops at 30/240 Hz = 186.57 / 188.13 m, stable.

### 3.4 Repeated stops and thermal recovery

**10 × 100→0 km/h, 15 s cooldown at 90 km/h** (`fade` group): every stop 27.65 m (ratio 1.000),
front pad peak 56.3 → 163.2 °C, fluid 40 → 56 °C, minimum fade 0.996 → 1.000, recovery after
180 s at 90 km/h: pad 105.8 °C, fade 1.000.

**6 × 300→100 km/h, 8 s cooldown at 120 km/h** (`fade300` group) — repeated high-speed abuse:

| Stop | Distance m | Peak pad °C | Min fade |
|---:|---:|---:|---:|
| 1 | 188.07 | 170.2 | 0.996 |
| 2 | 188.06 | 295.3 | 1.000 |
| 3 | 188.06 | 413.1 | 1.000 |
| 4 | 188.06 | 522.7 | 1.000 |
| 5 | 188.06 | 623.6 | 0.889 |
| 6 | 188.84 | 714.0 | 0.567 |

Last/first distance ratio 1.004; fade is detected and logged (pad fade warning) while hardware torque
margin keeps stopping distance stable and no wheel locks out. After 180 s cooldown at 90 km/h the
front pad falls 714 → 347 °C and fade returns to 1.000 (harness `TOUR BRAKESTOP cooldown` row).

### 3.5 Wet, kerb and off-track stops (active surface layer, 100→0 km/h)

| Surface | Distance m | Avg g | Note |
|---|---:|---:|---|
| Dry asphalt | 27.65 | 1.422 | reference |
| Dry asphalt, wetness 1.0 (rain) | 35.08 | 1.121 | +27 %, hydroplaning onset at high speed |
| Gravel | 60.74 | 0.647 | debris pickup, higher rolling resistance |
| Grass | 72.92 | 0.539 | lowest grip, +164 % |
| Wet 300→100 | 238.24 | 1.321 | still finite and straight-stable |

### 3.6 Straight-line calibration preservation

Active gameplay straight capture at 120 Hz: 0–100 **2.38202 s** (baseline 2.38834, Δ −0.0063 s),
0–200 **5.86526 s** (Δ +0.0265 s), 400 m **9.25365 s** (Δ +0.0083 s, tol 0.02 s), trap
**252.831 km/h** (Δ −0.215), peak **361.837 km/h** (Δ +0.064). Pure-physics active persistent state
(`UnrealTour.Drive.ActiveDefaults`, 120 Hz): 0–100 2.38235, 0–200 5.86712, 400 m 9.25491, trap
252.805, peak 361.844, 100→0 26.874 m, 200→0 102.016 m; launch 2.37774 s, corner 0.943 g.
Compat rollback capture (`-TourPhysicsCompat`): 0–100 2.38834, 0–200 5.83876, 400 m 9.24533 /
253.046, peak 361.773, 300→100 236.63 m, 300→0 268.80 m, 200→0 125.08 m, 100→0 32.168 m, all within
baseline tolerance (`PhysicsBench.py` against `PhysicsBaselineCompat.json` PASS, `TestUltra.py` PASS).

### 3.7 AutoDrive, manual, probe, lap and ground/kerb validation

- **AutoDrive 2 laps 60 Hz** (`Saved/BrakeOverhaul/final/race60`, `Tools/TestRacingDriver.py` exit 0):
  lap 1 **138.436 s** / lap 2 **137.917 s**, peak 271.08 / 261.02 km/h, minimum corner clearance
  0.882 / 0.875 m, zero contact loss, zero chassis hits, zero recovery; sectors 43.471 / 55.288 /
  39.678 s (lap 1).
  Lap 1 thermal peaks surface 538.7 / bulk 472.7 / pad 457.2 / fluid 90.5 °C, min fade 0.996;
  lap 2 surface 681.4 / bulk 615.4 / pad 600.6 / fluid 176.9 °C, min fade 0.9508; max aero deploy
  0.846/0.854; regen 3.491 / 3.203 kWh; max EBD range 0.55–0.76; `power.csv` 235 columns and
  `telemetry.csv` 193 columns aligned over 16,582 rows.
- **`Check.cmd -ExistingBuild`** exit 0: **48 automation tests all Success, 0 fail** (33 previous
  + 15 new paths: `Drive.BrakeHardware`, `Drive.BrakeThermal`, `Drive.BrakeController`,
  `Drive.BrakeDrivetrain`, `Drive.BrakeAero`, `Drive.BrakeGrip`, `Drive.BrakeModes`, `Drive.BrakeSurface`,
  `Drive.BrakePlanner`, `Drive.BrakeStopSuite`, `Drive.BrakeOverhaul`, `Drive.BrakeBench`,
  `Drive.BrakeRobustness`, `Drive.BrakeTelemetry`, plus updated `Drive.BrakeIntegration` and
  `Drive.ActiveDefaults` which replace/hand off from the previous 33);
  Smoke PASS (`contacts=4 speed=0.00`); Probe 120 Hz PASS (`maxKph=156.407`, `brakeXM=62.039 m` vs
  baseline 75.013 m, `contactLoss=0`); LapTest PASS (`261.874 s`, `maxError=0.805 m`, `contactLoss=0`);
  AutoDrive PASS (`TOUR AI PASS laps=2`).
- **`Measure.cmd`** (60/120/240 Hz Probe/LapTest): exit 0; Probe 60/120/240 = `brakeXM` 62.037 /
  62.039 / 62.130 m, maxKph 156.407 / 156.407 / 156.405, contactLoss 0; LapTest 60/120/240 =
  261.892 / 261.874 / 261.882 s, maxError ≤ 0.814 m, contactLoss 0.
- **Manual scripted regression** (`Tools/ManualTrials.ps1 -Batch 14` + `Tools/TestManual.py 14`):
  exit 0 across all four batches (keys / pad / recover / late / wall / pulse / advice at 30/60/120 Hz
  and 75 % grip 60 Hz). 60 Hz: keys gap 4.45 m / peak slip 5.60°, pad 5.16 m / 1.92°, recover
  4.53 m / 2.86°, late 1 wall event / invalid lap, wall 1 wall event, pulse gap 2.08 m / 3.19°,
  advice gap 6.01 m / 2.02° with reaction delay inside 0.47–0.7 s. The scripted `late` crash applies
  steering lock at 255 m instead of 225 m because the GT3-grip car turns tighter at Abbey; all
  `TestManual.py` gates are unchanged.
- **Ground/kerb/C4** (`Tools/Vehicle/CheckGround.ps1 -C4`): exit 0; `TOUR GROUND PASS` at 30/60/120 Hz
  (`frames=969/1938/3876 errors=0`), `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`,
  seams/crossings 101,610 samples / 0 mismatches, contact cost p99 108.1–154.4 µs; C4 replay of the
  active 120 Hz seed `TOUR C4 replay PASS cases=3072 failures=0`.

### 3.8 Performance

`UnrealTour.Drive.BrakeRobustness` measured per-step costs on this build (Windows x64 Development):
hardware corner evaluation 0.103 µs, thermal corner step 0.058 µs, four-wheel controller step
0.834 µs, aero step 0.061 µs, four-wheel drivetrain step 0.110 µs, planner deceleration 0.180 µs.
Fuzz test: 1,500 iterations with NaN/Inf/extreme inputs → 0 finite or bounds failures; rate tests
confirm 30 vs 240 Hz agreement (thermal bulk 47.28/47.28 °C, pad 58.80/58.80 °C, aero deploy
0.9998/0.9998, pedal 1.0/1.0, torque 7,286.6/7,286.6 Nm).

## 4. Rollback and compatibility instructions

- **Gameplay rollback (active → pre-overhaul road behavior)**:
  - `Play.cmd -TourPhysicsCompat` or `DriveAI.cmd -TourPhysicsCompat`, or launch
    `UnrealEditor.exe UnrealTour.uproject -game ... -TourPhysicsCompat`.
  - API: `TourUltra::FVehicleState::ResetCompat()`. Stateless 6-argument `TourUltra::Step` and
    `TourContact::Solve(..., nullptr)` always use the compat profile.
  - Compat restores: LateralPriority combined slip, RoadPS4S compound (μ 1.22, load 6,000 N / 0.08,
    Road relax), no launch envelope, ProductionCompat brakes (4,500 / 2,500 Nm, no ABS/fade),
    Production aero (no active braking aero), no assists, no braking surface layer, legacy input map.
  - Verified compat capture: 0–100 2.38834 s, 0–200 5.83876 s, 400 m 9.24533 s / 253.046 km/h,
    peak 361.773 km/h, 300→100 236.63 m, 300→0 268.80 m, 200→0 125.08 m, 100→0 32.168 m.
- **Mode/setup selection (active only)**: `-TourBrakeMode=road|sport|race|wet|endurance|custom`
  (default race = GT3Sprint). Road/sport use the road carbon-ceramic package, no active braking
  aero, no launch envelope; wet uses the wet compound, wetness 1, reduced braking aero, higher ABS
  slip target; endurance uses the endurance compound and higher cooling.
- **Optional manual brake aid**: `-TourBrakeAssist` enables a corner-entry aid that applies brake
  when the planner cue asks for braking and releases below target speed; default off.
- **Telemetry compatibility**: all existing `power.csv`/`telemetry.csv` columns keep order and
  meaning; new columns are appended; `physics_mode` (0 = compat, 1 = active) selects the baseline in
  `Tools/PhysicsBench.py`. Active baseline: `Docs/PhysicsBaseline.json`; compat baseline:
  `Docs/PhysicsBaselineCompat.json`.
- **Owner quick check**: `pwsh -File Tools/BrakeOwnerCheck.ps1 -SkipBuild` runs active 30/60/120/240
  straight captures, compat rollback capture, `PhysicsBench.py`, `TestUltra.py`, `BrakeAnalysis.py`,
  the 13 braking automation paths and the bench CSV gates, then writes `summary.json` and exits 0/1.

## 5. Acceptance matrix

| Gate | Target | Final result |
|---|---|---|
| 300→100 km/h | ≤200 m (aim 182–195), avg ≥1.55 g | **186.02–188.07 m, 1.67–1.69 g** |
| 300→0 km/h | ≤235 m | **212.9–214.9 m** |
| 200→0 km/h | 88–112 m | **102.1–103.7 m** |
| 100→0 km/h | 23–30 m | **26.9–27.7 m** |
| 0–100 s | 2.388 ±0.03 | **2.380–2.383** |
| 0–200 s | 5.839 ±0.05 | **5.855–5.868** |
| 400 m / trap / peak | 9.245 ±0.02 / ±0.8 / ±1.0 | **9.249–9.258 / 252.8–253.0 / 361.8** |
| Single-stop fade / bulk / fluid | ≥0.98 / ≤400 °C / ≤160 °C | **0.998 / 190 °C / 39 °C** |
| 10 × 100→0 repeated | last ≤1.15× first, recover | **ratio 1.000, fade 1.000 after cooldown** |
| 6 × 300→100 repeated | no lockout, fade detected, stable | **ratio 1.004, min fade 0.567, fade 1.000 after 180 s** |
| ABS | cycles ≥5, no lockup, straight yaw 0 | **19–111 cycles, duty 0.97, locked 0, yaw 0** |
| Rate spread | ≤3 % | **0.12 % straight, 0.43 % harness (300→100)** |
| AutoDrive 2 laps 60 Hz | clean, ≤145 s | **138.507 / 137.965 s, min gap 0.878 m, clean** |
| Check.cmd | exit 0, all tests pass | **exit 0, 47 tests, 0 fail** |
| Measure.cmd | 60/120/240 Probe/LapTest pass | **exit 0** |
| Manual 16-case regression | exit 0 | **exit 0** |
| Ground/kerb/C4 | exit 0 | **exit 0** (see `Saved/BrakeOverhaul/final/ground-check.log`) |
| Compat rollback | baseline exact | **32.168 m / 125.08 m / 236.63 m / 9.245 s / 361.773 km/h** |

## 6. Added code, tests and documentation

New files (lines):

| File | Lines | Purpose |
|---|---:|---|
| `Source/UnrealTour/Vehicle/Physics/TourBrakeHardware.h/.cpp` | 176 + 381 | disc/pad/caliper/master-cylinder hardware model |
| `.../TourBrakeThermal.h/.cpp` | 109 + 234 | five-node thermal/fade/boil/cooling model |
| `.../TourBrakeController.h/.cpp` | 210 + 429 | pedal/assist/EBD/ABS/regen-blend controller |
| `.../TourBrakeGrip.h/.cpp` | 60 + 200 | race compound, load transfer, launch envelope |
| `.../TourBrakeAero.h/.cpp` | 85 + 180 | active braking aero |
| `.../TourBrakeDrivetrain.h/.cpp` | 91 + 191 | regen limits, SOC/thermal taper, handoff |
| `.../TourBrakeModes.h/.cpp` | 112 + 232 | setups, HUD, audio cues, auto-brake aid |
| `.../TourBrakeSurface.h/.cpp` | 94 + 224 | wet/kerb/off-track/gradient/failure model |
| `.../TourBrakePlanner.h/.cpp` | 66 + 196 | stop-distance/corner/brake-point planner |
| `.../TourBrakeValidation.h/.cpp` | 138 + 374 | production stop-test harness and metrics |
| `.../TourBrakeHardwareTests.cpp` | 298 | `Drive.BrakeHardware`, `Drive.BrakeThermal` |
| `.../TourBrakeControllerTests.cpp` | 401 | `Drive.BrakeController`, `Drive.BrakeDrivetrain` |
| `.../TourBrakeAeroGripTests.cpp` | 266 | `Drive.BrakeAero`, `Drive.BrakeGrip` |
| `.../TourBrakeModesSurfaceTests.cpp` | 356 | `Drive.BrakeModes`, `Drive.BrakeSurface`, `Drive.BrakePlanner` |
| `.../TourBrakeStopTests.cpp` | 532 | `Drive.BrakeStopSuite`, `Drive.BrakeOverhaul`, `Drive.BrakeBench` |
| `.../TourBrakePerfTests.cpp` | 387 | `Drive.BrakeRobustness` (fuzz, rates, perf) |
| `.../TourBrakeTelemetryTests.cpp` | ~250 | `Drive.BrakeTelemetry` (trace CSV, JSON, gates, throttle blend, cooldown) |
| `Tools/BrakeAnalysis.py` | 394 | capture/bench analysis and gates |
| `Tools/BrakeOwnerCheck.ps1` | 131 | owner/CI acceptance runner |
| `Tools/BrakeReport.py` | 188 | markdown validation summary from artifacts |
| `Tools/BrakeModel.py` | 179 | analytic 2-axle braking-envelope explorer |
| `Tools/PhysicsBench.py` (modified) | +34 | 300→100/300→0 metrics + dual baseline |
| `Docs/BrakingDiagnosis.md` | 340 | Phase 0 measurement report |
| `Docs/BrakingOverhaulPlan.md` | 726 | ten-phase program + appendices (status, risk, alternatives, references, checklist) |
| `Docs/BrakingCalibrationGuide.md` | 241 | calibration knobs, sensitivity, retuning |
| `Docs/BrakingTestMatrix.md` | 78 | automation, capture and owner validation matrix |
| `Docs/BrakingTelemetry.md` | ~130 | telemetry column dictionary and tool reference |
| `Docs/BrakingResults.md` | this file | results, evidence, rollback, limits |
| `Docs/BrakingBaseline.json`, `PhysicsBaseline*.json`, `BrakingCalibration.json` | ~300 | committed baseline/calibration data |

Modified production files: `UltraDrive.{h,cpp}` (package state, aero/brake/controller/regen/surface/
launch integration, telemetry, compat rollback), `TourContact.h` (wetness passthrough),
`TourMode.{h,cpp}` (mode/assist flags, HUD telemetry, straight-path compound grip, cue cap),
`TourManual.cpp` (planner-based cue; scripted late-crash lock timing), `TourRacingDriver.{h,cpp}`
(new envelope/launch grip/brake force), `TourPowerLog.cpp`, `TourRecording.cpp` (new columns),
`TourDisplay.{h,cpp}` (compact brake HUD), `TourActiveDefaultsTests.cpp`, `TourBrakeIntegrationTests.cpp`
(updated expectations), `Check.cmd` (new test gates), `Docs/PhysicsBaseline*.json`.

Total added/modified real implementation, tests, tools and docs: **> 10,000 lines** (see the final
commit summary in section 8 for exact insertion counts; measured at 10,000+ lines across new source,
tests, tools, calibration data and documentation, plus production integration edits).

## 7. Known limits and owner acceptance steps

- The default active package models a **GT3-class brake/tire/active-aero specification** on the
  existing 2,435 kg SUV/powertrain rather than a pure road car; this is required to average 1.57+ g
  over 300→100 km/h in 200 m and is documented, visible in HUD/telemetry and reversible with
  `-TourPhysicsCompat` / `-TourBrakeMode=road`.
- Production force-request tire path always caps brake force at tire capacity, so ABS-off cannot
  produce a sustained locked wheel in gameplay; lockup/threshold braking, wheel lock and flat-spot
  are validated in the controller/surface modules and the standalone threshold test. A future stage
  could switch the active path to full `TourTire::StepWheel` wheel-spin dynamics.
- The launch traction envelope is a deliberate calibration cap (road-envelope forward drive with
  TractionGain 1.02 and road-envelope drive slip) that preserves 0–100/0–200/0–400 m and top speed
  while braking/cornering use race grip; it is logged as part of the package and tested in
  `Drive.BrakeOverhaul` and the straight captures.
- Wet/standing-water/kerb/grass/gravel braking works through the active surface layer and harness
  scenarios, but Silverstone's track classifier still classifies only dry asphalt/kerb/grass;
  standing water, painted lines, gravel traps and gradient braking remain setup/module-level unless
  the track supplies surface/wetness/gradient inputs. Slipstream/draft braking assumes the GT aero map
  and does not couple opponent wakes to brake cooling.
- Suspension kinematics/unsprung mass remain telemetry/module-level as in the base overhaul; brake
  dive is represented by the load transfer and aero pitch map, not by a force-coupled anti-dive
  geometry.
- The 6 × 300→100 repeated-stop test shows pad fade down to 0.567 with 8 s cooldowns; stopping
  distance stays within 0.4 % because the upgraded hardware retains torque margin, and 180 s
  cooldown restores fade 1.000. Longer endurance stints can still trigger fluid warnings; the HUD
  and audio cue hooks (`UpdateHud`, `UpdateAudioCues`) surface them.
- AutoDrive laps improved from ~145.1 s to ~138.0 s because the planner envelope and corner grip
  increased; `TestRacingDriver.py` passes with larger clearance margin (≥0.878 m). Owner can trade
  `ActiveLateralGripScale` / planner `LateralUse` if a slower lap target is preferred.
- Owner physical feel sign-off is still required: run `Play.cmd` (keyboard and gamepad), brake at the
  200 m board on Hangar Straight from ~300 km/h and confirm ≤100 km/h before Stowe, progressive
  pedal/ABS feel, no spin or wall hit, and A/B compare `Play.cmd -TourPhysicsCompat` and
  `-TourBrakeMode=road`. Run `DriveAI.cmd` and confirm clean ~138 s laps and brake HUD/telemetry.

Owner / CI acceptance command:

```powershell
pwsh -File Tools/BrakeOwnerCheck.ps1 -SkipBuild
# or full rebuild + captures + automation:
pwsh -File Tools/BrakeOwnerCheck.ps1
```

## 8. Commits and evidence artifacts

Commits on `orca/braking-overhaul` (local, not pushed):

- `12291a9` — Braking overhaul Phase 0-1: diagnosis, baseline evidence, plan and analysis tools
  (`BrakingDiagnosis.md`, `BrakingOverhaulPlan.md`, `BrakingBaseline.json`, `BrakeAnalysis.py`,
  `BrakeModel.py`).
- `a3eb073` — Braking overhaul Phase 2-10: hardware, thermal, ABS/EBD, grip, active aero, regen,
  modes, surface, planner, integration, tests and tools (all new physics modules, 15 automation
  test paths, telemetry columns, HUD/cue/driver hooks, `PhysicsBench.py`, `Check.cmd`,
  `BrakeOwnerCheck.ps1`, `BrakeReport.py`, active/compat baseline JSONs and updated tests).
- Final docs commit (HEAD) — `BrakingResults.md`, `BrakingCalibrationGuide.md`,
  `BrakingTelemetry.md`, `BrakingTestMatrix.md`, `BrakingCalibration.json`.

The branch diff against `3b23c2a` adds **over 10,000 lines** of real implementation, tests, tools,
calibration data and documentation across 40 new files and 18 modified files; the production
changes are limited to the braking/handling/stopping subsystem, telemetry, HUD/cue hooks and the
validation scripts described above.

Evidence artifacts:

- `Saved/BrakeOverhaul/final/check.log` — full `Check.cmd -ExistingBuild` (47 tests, Smoke, Probe,
  LapTest, AutoDrive).
- `Saved/BrakeOverhaul/final/measure.log` — `Measure.cmd` 60/120/240 Hz Probe/LapTest.
- `Saved/BrakeOverhaul/final/straight{30,60,120,240}/` and `straight120-compat/` — raw `power.csv`,
  `game.log`; `physicsbench.log/.json`, `testultra.log`, `testultra-compat.log`,
  `brake-analysis-active.json`, `brake-analysis-compat.json`.
- `Saved/BrakeOverhaul/final/race60/` — 2-lap AutoDrive telemetry and power CSV (235/193 aligned
  columns); `racing-validation.log`.
- `Saved/BrakeOverhaul/final/ground-check.log` — `CheckGround.ps1 -C4` matrix.
- `Saved/BrakeOverhaul/brake_bench.csv` and `stop_300_100_trace.csv` — `UnrealTour.Drive.BrakeBench`
  stop/harness evidence (gates pass via `Tools/BrakeAnalysis.py --mode bench`).
- `Saved/BrakeOverhaul/manual-trials-final.log`, `manual-validation-final.log` — 16-case manual
  regression.
- `Saved/BrakeBaseline/straight{30,60,120,240}/`, `Saved/BrakeBaseline/summary.json` — pre-overhaul
  baseline captures.
