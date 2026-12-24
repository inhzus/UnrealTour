# UnrealTour braking, stopping and high-speed deceleration overhaul plan

Status: active program on branch `orca/braking-overhaul`, worktree
`C:\Users\suun\orca\workspaces\UnrealTour\braking-overhaul`, based on
`orca/physics-overhaul` at `3b23c2a`. Diagnosis: [BrakingDiagnosis.md](BrakingDiagnosis.md)
and [BrakingBaseline.json](BrakingBaseline.json). Results after implementation:
[BrakingResults.md](BrakingResults.md).

Owner problem: the car reaches 300 km/h and then cannot brake to 100 km/h within 200 m
of road even with full pedal, which ruins driving. Measured baseline: 300→100 km/h in
236.86 m (1.328 g average), 150.4 km/h remaining after 200 m; 300→0 in 269.03 m;
100→0 in 32.17 m; 200→0 in 125.17 m. Root cause: category (b) — tire grip 1.22 and
aero downforce ClA 0.48 m² deliver only 1.30→1.22 g, front brake torque capacity is
64.3 % of a 1.67 g static total, ABS is an ideal capacity clamp, and no component
models the thermal/fluid/fade path honestly; fade and ABS are not the single-stop cause.

Scope: braking / handling-under-braking / stopping subsystem only — brake hardware,
thermal/fade, ABS/ESC/EBD/assist controller, braking tire grip and weight transfer,
braking aero, regen coordination, setup/modes/input/HUD hooks, surface/gradient failure
modes, AutoDrive/manual braking planner and validation. Visuals, audio asset generation,
track geometry, vehicle meshes and AI pathing beyond braking are out of scope except
minimal read-only hooks.

The program contains **ten phases**. Each phase lists concrete tasks, files/modules,
interfaces, measured acceptance gates and expected size. Target: **10,000+ lines** of
real implementation, tests, tools, calibration data and documentation, no padding.

---

## 0. Design contract and calibration targets

### 0.1 Physics math

For constant net deceleration `a` between speeds `v0` and `v1`, `d = (v0² − v1²)/(2a)`.
300→100 km/h requires `a = 15.432 m/s² = 1.573 g` over 200 m, 1.656 g over 190 m and
1.701 g over 185 m. Drag contributes 0.128 g at 300 km/h but only 0.014 g at 100 km/h;
rolling contributes ~0.013 g; therefore the tire+brake system must average ~1.50 g over
300→100 and stay above ~1.43 g at 100 km/h.

### 0.2 Target package (default active gameplay)

| Item | Baseline | Overhaul default |
|---|---|---|
| Tire compound | road, μ = 1.22, load slope 0.08/6 kN | race slick, **μ = 1.44**, load ref 6,600 N, slope 0.06, peak κ = 0.10, scaled surface table preserving ratios |
| Base aero (coast/accel) | CdA 0.72, ClA 0.48, 40/60 | **unchanged** (preserves top speed 361.8 km/h and 0–400 m 9.245 s) |
| Braking aero | none | active airbrake: **ΔClA 0.95 m², ΔCdA 0.10 m²**, 44 % front, deploy lag ~0.12 s, only when braking |
| Brake hardware | 4,500 / 2,500 Nm per wheel, 40 kN total (1.67 g), 64.3 % front | 410 mm carbon-ceramic 6-piston front / 390 mm 4-piston rear, **7,400 / 3,700 Nm per wheel**, ~66.7 % front, ~160 bar line pressure |
| Thermal | single-node disc, 15 kJ/K, fade 680–1000 °C | 4-node per corner (disc surface, disc bulk, pad, caliper/fluid), radiation + speed/duct convection, pad fade, disc fade, fluid boil/soft pedal, cooldown recovery |
| ABS / EBD | first-order capacity feed-forward clamp, 0 cycles | per-wheel slip-target ABS (~0.095 target, apply/release rates, cycling, high-speed stability, split-μ, ABS-off threshold mode), EBD dynamic balance, brake assist |
| Input | keyboard binary, raw trigger | progressive keyboard ramp, gamepad trigger curve/deadzone, emergency brake assist, optional auto-brake corner aid |
| Regen | inline limit formula | explicit per-wheel available regen torque (motor/battery/SOC/thermal), friction fill, low-speed handoff, identical DC/SOC identity |
| Straight calibration | 2.388 s / 9.245 s / 253.05 / 361.77 | **preserved** via calibrated launch traction envelope; 0–400 m within ±12 ms, top speed ±0.6 km/h |

### 0.3 Acceptance gates (measured)

| Gate | Baseline | Target |
|---|---:|---:|
| 300→100 km/h full pedal, 120 Hz | 236.86 m | **≤ 200 m, aim 182–195 m**, avg 1.60–1.72 g |
| 300→0 km/h | 269.03 m | ≤ 230 m |
| 200→0 km/h | 125.17 m | 92–108 m |
| 100→0 km/h | 32.17 m | 25–29 m |
| 0–100 / 0–200 s | 2.388 / 5.839 | 2.388 ± 0.025 / 5.839 ± 0.04 |
| 400 m / trap / peak | 9.245 s / 253.05 / 361.77 | 9.245 ± 0.012 s / ±0.6 km/h / ±0.6 km/h |
| Single 300→0 stop fade | 1.000 | 1.000, bulk disc < 350 °C, fluid < 160 °C |
| 10 repeated stops (short cooldown) | +28 % at 100→0 legacy | last stop ≤ 1.15× first, no lockout, recovers ≥ 0.98 fade after 180 s cooldown |
| ABS | 0 cycles, perfect clamp | cycling duty 5–80 %, ≥ 5 cycles/stop, zero lockup, zero straight yaw |
| Rate robustness 30/60/120/240 Hz | ≤ 1.3 % | 300→100 spread < 3 %, 0–400 spread < 1 % |
| AutoDrive 2 laps 60 Hz | 145.46 / 145.08 s | clean, **~145 s or better**, zero contact loss |
| Compat rollback | baseline exact | 100→0 32.17 m, 200→0 125.08 m, 9.245 s, 361.77 km/h unchanged |
| CPU cost | brake step 0.105 µs | full package step ≤ 5 µs per wheel, solver p99 ≤ 750 µs |

### 0.4 Research basis

- Porsche 992 GT3 RS active DRS/airbrake and braking distances 28.0 m (100→0),
  96–97 m (200→0): [Porsche press kit](https://newsroom.porsche.com:443/dam/jcr:46a23375-e7ee-4507-a577-d9761b784d33/992%20911%20GT3%20RS%20Press%20Kit%201.pdf),
  [DRIVAR](https://en.drivar.de/porsche-992-gt3-rs), [FastestLaps](https://FastestLaps.com/comparisons/vmlvsoui5urm).
- Porsche 911 GT3 Cup 2.65 g at >230 bar: [motorsport.uol.com.br](https://motorsport.uol.com.br/porsche/news/semana-decisiva-da-porsche-cup-no-estoril-traz-duas-etapas-e-a-freada-mais-intensa-do-ano/10753848/);
  GT3 RS vs GT3 Cup telemetry: [MotorTrend](https://www.motortrend.com/reviews/2023-porsche-911-gt3-rs-vs-gt3-cup-race-car-comparison-test);
  996 GT3 owner 1.2–1.55 g logs: [Rennlist](https://rennlist.com/forums/997-gt2-gt3-forum/715560-deceleration-g-force-readings.html).
- Xiaomi SU7 Ultra 100→0 30.8 m and 10 × 180→0 no fade: [Xiaomi](https://www.mi.com/global/discover/article?id=3768&wptouch_preview_theme=enabled).
- Formula 1 >5.5 g braking: [RTBF](https://beta.rtbf.be/article/le-gp-du-canada-tueur-de-freins-6246363).
- Brake fluid DOT 4 dry ≥230 °C / wet ≥155 °C and racing SRF dry >320 °C / wet >270 °C:
  [Penrite](https://www.penriteoil.com.au/assets/tech_pdfs/Choosing%20the%20right%20Brake%20Fluid%20-%20June%202017.docx.pdf),
  [Castrol SRF](https://msdspds.castrol.com/bpglis/FusionPDS.nsf/Files/E6A79E3643C1F098802584A10046CF92/$File/bpxe-8mtgl8.pdf).
- Carbon-ceramic disc properties (ρ 2,100–2,300 kg/m³, cp 1,000–1,550 J/kgK, k 66–121 W/mK):
  [IOP](https://beta.iopscience.iop.org/article/10.1088/1742-6596/2827/1/012011/pdf),
  [ScienceDirect](https://www.sciencedirect.com/science/article/pii/S2949822826003473).
- Pad friction vs temperature/fade: [Pagid RSL datasheet](https://www.design911.co.uk/uploads/images/product/pagid/Pagid_RSL_Friction-Compound.pdf).
- Brake thermal models (heat partition, convection/radiation, disc/caliper nodes):
  [TandF NASCAR disc/caliper thermal](https://www.tandfonline.com/doi/pdf/10.1080/00423114.2024.2342534),
  [Politecnico di Torino brake thermal thesis](https://webthesis.biblio.polito.it/secure/14229/1/tesi.pdf),
  [KoreaScience convection/radiation disc](https://www.koreascience.kr/article/CFKO200810335358724.pdf).
- ABS slip-ratio targets (0.1–0.3, classic ~0.2): [IEEE ABS slip control](https://ieeexplore.ieee.org/document/4413846).
- Simulator brake/tire coupling references: [iRacing brake modeling](https://support.iracing.com/helpdesk/attachments/31070601751)
  (rotor glow 650–750 °C, wheel-rim heating, ABS balance/temperature display),
  [iRacing NTM V7](https://www.iracing.com/physics-modeling-ntm-v7-info-plus/),
  [ACC v1.8 dev blog](https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/),
  Pacejka *Tire and Vehicle Dynamics* (3rd ed., 2012), Milliken & Milliken *Race Car Vehicle
  Dynamics* (SAE, 1995), Gillespie *Fundamentals of Vehicle Dynamics* (SAE, 1992).

### 0.5 Engineering trade-offs

1. **Road car vs GT race machine**: a 2,435 kg road SU7 Ultra on 1.22 μ tires cannot
   physically average 1.57 g on a 200 m straight; the owner explicitly wants the 300→100
   envelope to work, so the default package models a GT3-style race brake/tire/aero
   specification (still on the same mass and powertrain), with the old behavior one flag
   away (`-TourPhysicsCompat`). This is communicated in the HUD/telemetry and docs rather
   than hidden as an unexplained μ inflation.
2. **Grip vs straight-line calibration**: raising dry μ to 1.44 improves acceleration as
   well as braking. To preserve the validated 0–100/0–200/0–400 m and 361.8 km/h targets,
   a calibrated traction envelope limits forward drive to the old road-envelope force
   below ~50 m/s; braking, cornering and ABS use the full race grip. The envelope is a
   named, logged calibration table, not an accidental side effect.
3. **Active aero only under braking**: fixed high downforce would reduce top speed through
   induced drag and change 0–400 m. Active airbrake deployment (Porsche 992 GT3 RS concept)
   adds high-speed braking force without touching coast/acceleration aero, preserving
   361.8 km/h and 404→400 m calibration while giving 0.1–0.2 g under braking.
4. **Slip-target ABS with cycling vs ideal clamp**: the ideal clamp is stable but hides
   slip control and gives zero pedal feedback; the new controller cycles pressure around
   peak slip with realistic rates and logs duty/cycles, at the cost of a small (<2 %)
   deceleration margin, calibrated into the target.
5. **Honest thermal model vs single-stop target**: real carbon-ceramic/race discs absorb a
   300→100 stop to ~250–350 °C with little fade, so single-stop fade must stay 1.0. The
   multi-node model still exposes pad fade, disc fade, fluid boil and cooldown so repeated
   stops and endurance stints behave measurably and predictably.
6. **Planner conservatism**: AutoDrive and the manual brake cue plan with use factors
   below the theoretical maximum (lateral 0.88–0.90, braking 0.92–0.95 of grip) and
   ignore some downforce, leaving margin for transients and combined slip. Faster laps
   come from the measured higher envelope, not from removing safety margins.
7. **Determinism and rate stability**: all new modules are pure POD/SI, fixed substep
   thermal updates, exponential filters for pedal/aero deploy, anti-windup ABS; no
   allocations, UObjects, clocks or randomness inside the physics step. Every new state
   is reset from `FVehicleState::Reset()` and `ResetCompat()`.

---

## Phase 1 — Diagnostic telemetry foundation and stop-test harness

Objective: make braking measurable end-to-end (before changing physics) and create a
repeatable harness for 300→100, 300→0, 200→0, 100→0, repeated stops, per-corner traces
and determinism/rate tests.

Tasks:
1. Capture baseline straight runs at multiple rates into `Saved/BrakingBaseline/` and
   compute exact crossing metrics, deceleration profile, per-wheel loads/Fx/slip, brake
   force, regen, downforce/drag, disc temperatures and fade.
2. Write `Docs/BrakingDiagnosis.md` with the measured baseline, math verification,
   real-car comparison, Silverstone corner analysis and quantified change requirements.
3. Commit `Docs/BrakingBaseline.json` (compact 120 Hz extract) and `Saved/BrakingBaseline/summary.json`.
4. Add `TourBrakeValidation` stop-test types: `FStopScenario`, `FStopMetrics`,
   `FStopSample`, `FStopTrace`, `FStopResult` with per-wheel records (load, grip, Fx, slip,
   brake torque, pressure, disc surface/bulk, pad, caliper/fluid temperature, fade, ABS
   scale/duty/cycles, regen torque, bias).
5. Implement `RunStopTest(hz, state, config, scenario)` on the production
   `TourContact::Solve` path with fixed timestep policy, deterministic reset, exact speed
   crossing interpolation, optional trace retention, and repeated-stop cooldown loop.
6. Add analytic helpers: `RequiredDecelG(v0,v1,d)`, `StoppingDistance(v0,v1,g)`,
   `AverageG(v0,v1,d)`, and envelope comparison for gates.
7. Add deterministic replay digest of the stop metrics and a trace CSV writer for
   `Saved/BrakeOverhaul/` (bench artifact).
8. Extend gameplay telemetry (`power.csv` and `telemetry.csv`, appended columns):
   effective brake pedal, per-wheel brake pressure bar, friction torque, disc surface/bulk
   C, pad C, fluid C, pad fade, fluid fade, ABS duty, ABS cycles, aero deploy/down/drag,
   EBD front share, brake warning. Maintain all existing force/battery identities.
9. Extend `Tools/BrakeAnalysis.py` (or `PhysicsBench.py` mode) to parse `power.csv` and
   bench CSV, compute 300→100/300→0/200→0/100→0, repeated-stop and failure metrics, apply
   gates and emit JSON.
10. Add `UnrealTour.Drive.StopSuite` automation test covering baseline/production stop
    scenarios at 30/60/120/240 Hz, repeated stops, determinism and gate checks.
11. Acceptance gates: baseline numbers reproduced within 0.2 m / 0.01 g; harness
    reproducible bit-for-bit on repeat; trace columns finite; `Build.cmd` passes.
12. Expected size: ~700 lines C++ harness/tests + ~350 lines Python + ~500 lines diagnosis.

---

## Phase 2 — Brake hardware model

Objective: replace the fixed 4,500/2,500 Nm torque caps with a physical disc/pad/
caliper/master-cylinder/BBW torque model and upgraded GT3-spec hardware.

Files/modules: `Source/UnrealTour/Vehicle/Physics/TourBrakeHardware.{h,cpp}`,
tests in `TourBrakeTests` extension or `TourBrakeOverhaulTests.cpp`.

Interfaces:
- `EDiscMaterial { CastIron, CarbonCeramic, CarbonCarbon }`, `EPadCompound { Street, Endurance, Sprint, Race }`.
- `FDiscSpec { outer radius, inner radius, thickness, vented, cross-drilled, density,
  specific heat, conductivity, emissivity, cooling area factor, duct efficiency, mass() }`.
- `FPadSpec { compound, cold/optimal/hot μ, friction face count, pad area, pad mass,
  heat capacity, fade start/end surface C, min fade, bite exponent, compressibility }`.
- `FCaliperSpec { piston count, piston diameter m, pad mean radius m, fluid type,
  dry/wet boil C, compliance m/bar, knockback, max line pressure bar }`.
- `FMasterCylinderSpec { max pressure bar, boost ratio, pedal dead travel, attack/release
  pressure lag s, bias front fraction, BBW flag, EBD range }`.
- `FBrakeCornerSpec { disc, pad, caliper, wheel radius, corner id }`.
- `FPackageSpec { front, rear, master, brake duct front/rear, mass, handbrake torque,
  front/rear torque share }`.
- Presets: `RoadCarbonCeramicSU7Ultra()` (4,500/2,500 Nm equivalent), `GT3RaceSprint()`
  (7,400/3,700 Nm), `CompatLegacy()`.
- Functions: `DiscMassKg`, `DiscHeatCapacityJPerK`, `PadMuAtTemp`, `DiscFadeAtTemp`,
  `FluidBoilFactor`, `PressureFromPedal`, `ClampForceN`, `BrakeTorqueNm`,
  `CornerHydraulics(package, pedal, corner, thermal)`.

Tasks:
1. Define material/disc/pad/caliper/master-cylinder structs and presets with documented
   physical dimensions and derived torque/heat capacity.
2. Implement disc mass, friction radius, heat capacity and pad contact area.
3. Implement pad μ(T) curve with cold bite, optimal plateau, fade ramp and minimum μ;
   test monotonicity/bounds.
4. Implement disc fade/glazing curve at high surface temperature for carbon-ceramic.
5. Implement pedal → hydraulic pressure map (BBW boost, dead travel, exponent);
   verify 0→1 monotonicity, 160 bar at full pedal, bias split front/rear.
6. Implement clamp force and torque vs pressure/speed/temperature; verify GT3 front/rear
   torque at full pedal and thermal derate.
7. Implement corner capacity check against tire capacity and bias/EBD trim hooks.
8. Implement brake duct/airflow factor and master-cylinder compliance (soft pedal when
   fluid boils: pressure loss factor from fluid fade).
9. Implement handbrake and ESC delta hooks per wheel with bounded torque.
10. Tests `UnrealTour.Drive.BrakeHardware`: torque curve, bias, pad/disc fade bounds,
    fluid boil, pressure lag, package comparisons, finite/robust to non-finite inputs.
11. Acceptance gates: GT3 package front torque ≥ 7,000 Nm/wheel and bias ≥ 66 % front;
    full-pedal total torque ≥ 2.5 g; road package reproduces old caps; 4-wheel step cost
    ≤ 2 µs.
12. Expected size: ~350 header + ~450 source + ~350 tests = ~1,150 lines.

---

## Phase 3 — Multi-node thermal, fade, cooling and recovery model

Objective: model disc surface/bulk, pad, caliper and fluid temperature with physical
heating/cooling, pad fade, disc fade, fluid boil, warnings and cooldown recovery.

Files/modules: `TourBrakeThermal.{h,cpp}`, tests in `TourBrakeOverhaulTests.cpp` or
`TourBrakeThermalTests.cpp`.

Interfaces:
- `FThermalSpec { front disc/pad/caliper/fluid nodes, ambient C, initial C,
  conductance surface↔bulk W/K, bulk↔pad, pad↔caliper, caliper↔fluid,
  convection base/speed W/K, radiation emissivity, area, duct factor, min/max C }`.
- `FThermalState { discSurfaceC, discBulkC, padC, caliperC, fluidC, heatInputJ,
  coolingJ, peak temps, warning flags, boil time s, initialized }`.
- `FThermalInput { frictionPowerW, speedMps, airflowFactor, dt, pedal }`.
- `FThermalOutput { padMuScale, discFadeScale, fluidPressureScale, combinedFade,
  warning flags (pad fade %, fluid boil risk), heat flux W, cooling W }`.
- Functions: `ResetThermal`, `StepCorner`, `CoolingConductanceWPerK`,
  `RadiationPowerW`, `PadMuFromState`, `FluidPressureFactor`, `CooldownSecondsTo`.
- Presets: road ceramic (large mass, fade starts ~600 °C), GT3 sprint (race pad fade
  ~450–520 °C, carbon-ceramic disc fade ~700 °C, racing fluid boil 300 °C), endurance
  (larger mass, cooler running).

Tasks:
1. Derive node heat capacities from disc/pad/caliper specs (kg × cp).
2. Implement friction heat partition (~92 % disc surface, 8 % pad) and power/cooling
   bookkeeping.
3. Implement surface↔bulk conduction with time constant; bulk thermal mass determines
   single-stop temperature rise.
4. Implement convection (base + speed × duct airflow) and grey-body radiation
   `εσA(T⁴−T_amb⁴)` from the disc surfaces.
5. Implement pad node heating via contact and pad μ fade curve.
6. Implement caliper/fluid node conduction and fluid boil pressure loss/soft-pedal
   thresholds (DOT4/racing fluid), plus boil-risk warning.
7. Implement exact-exponential or bounded substep integration stable at 30–240 Hz and
   robust to dt clamps/non-finite inputs.
8. Implement cooldown helpers (predicted time to fade-free temp at a given speed) and
   recovery tests.
9. Calibrate GT3 spec: single 300→100/300→0 fade-free under limits; 10 repeated stops
   with 20 s cooldown accumulate temperature, last stop ≤ 1.15× first, 180 s cooldown
   restores fade ≥ 0.98.
10. Telemetry: expose all node temps, fade factors and warnings from the controller.
11. Tests `UnrealTour.Drive.BrakeThermal`: energy balance (ΔT within 3 % of Q/C),
    monotonic heating/cooling, speed-dependent cooling, radiation at high T, fade
    thresholds, boil, repeated stops, cooldown, finite robustness.
12. Expected size: ~300 header + ~450 source + ~350 tests = ~1,100 lines.

---

## Phase 4 — ABS / EBD / brake-assist controller and input mapping

Objective: real per-wheel slip-target ABS with cycling and stability, dynamic EBD,
brake assist for keyboard/gamepad, ABS-off threshold option, ESC/regen interaction.

Files/modules: `TourBrakeController.{h,cpp}`, tests `TourBrakeControllerTests.cpp`.
Depends on Phases 2–3.

Interfaces:
- `FPedalConfig { deadzone, exponent, keyboard attack/release rate, analog filter,
  brake-assist threshold/gain/ramp, auto-brake input scale }`.
- `FAbsConfig { enabled, target slip, low/high slip, apply/release rate per s,
  min speed, high-speed slip reduction, lateral yield, split-mu gain, max cycles,
  fault mode }`.
- `FEbdConfig { base front share, dynamic gain, min/max share, rear slip margin }`.
- `FControllerConfig { hardware package, thermal spec, pedal, abs, ebd, regen blend }`.
- `FControllerInput { raw pedal, speed, wheel speeds, slip ratios, tire capacity N,
  tire lateral utilization, surface mu, ESC deltas, handbrake, available regen torque,
  yaw rate/steer/sideslip, dt }`.
- `FControllerOutput { effective pedal, per-wheel pressure bar, friction torque,
  regen torque, total torque, ABS scale/active/duty/cycles/lockup, pad/disc/fluid fade,
  temperatures, EBD front share, warnings }`.
- `FControllerState { pedal state, per-wheel ABS states, EBD state, thermal states,
  initialized }`.
- Functions: `MapPedal`, `StepPedal`, `StepABS`, `StepEBD`, `StepBrakeAssist`,
  `StepFriction`, `ResetController`, `Step`.
- Presets: `GT3RaceConfig()` (active default), `RoadConfig()`, `CompatConfig()`.

Tasks:
1. Implement progressive pedal mapping: analog deadzone/exponent, keyboard attack
   (0→1 ~0.10–0.14 s) and faster release, optional brake assist (fast press above
   threshold boosts to full), telemetry of raw vs effective pedal.
2. Implement per-wheel ABS with capacity feed-forward, slip feedback (measured or
   estimated), valve apply/release rate limits, cycle counter and duty accumulator.
3. Implement high-speed stability: reduce target slip and limit pressure rate with
   speed and lateral utilization; preserve lateral grip under trail braking.
4. Implement split-μ per-wheel ABS and ESC yaw/brake-force vectoring hooks; verify
   differential pressure and yaw moment sign.
5. Implement EBD dynamic front/rear balance from front/rear load and capacity with
   bounded share and rear slip protection.
6. Implement ABS-off / threshold-braking mode (manual threshold, lockup detection,
   reduced lateral capacity) and ABS fault failure mode.
7. Implement friction+regen total torque blend: regen limited to available and tire
   capacity, friction fills shortfall, low-speed handoff, never over-brakes.
8. Implement handbrake rear-only bypass and bounded ESC delta application.
9. Integrate thermal step per corner from applied friction power and expose fades.
10. Tests `UnrealTour.Drive.BrakeController`: pedal ramp/assist/release, ABS cycling
    and duty, slip target tracking, high-speed stability, split-μ, EBD balance, ABS-off
    lockup, regen blend/handoff, handbrake/ESC bounds, finite robustness.
11. Acceptance gates: on dry straight the controller delivers ≥ 98 % of tire capacity
    while cycling ≥ 5 cycles/stop; keyboard 0→90 % in 0.10–0.16 s; ABS-off wheel can
    lock; split-μ yaw moment sign correct; step cost ≤ 2 µs/wheel.
12. Expected size: ~420 header + ~600 source + ~450 tests = ~1,470 lines.

---

## Phase 5 — Tire grip, load transfer and compound coordination for braking

Objective: introduce the race compound and braking grip envelope while preserving
straight-line acceleration calibration via a documented traction envelope.

Files/modules: `TourBrakeGrip.{h,cpp}`, tests in `TourBrakeOverhaulTests.cpp`.
Interacts with `TourTire::FParams`/`FVehicleState`.

Interfaces:
- `FCompoundSpec { name, dryMu, wetMu, surface table, load ref/slope/clamps,
  peak slip, slide grip, thermal window, rolling resistance, cold/hot grip,
  brakeMuScale, corneringMuScale }`.
- Presets: `RoadPS4S()` (1.22, 6000 N, 0.08), `RaceSlickGT3()` (1.44, 6600 N, 0.06),
  `WetIntermediate()`, `EnduranceSlick()`.
- `FLaunchEnvelopeSpec { speedLowMps, speedHighMps, roadMu, load ref/slope,
  blend shape }`.
- Functions: `ApplyCompound(const FCompoundSpec&, TourTire::FParams&)`,
  `GripAtLoadN`, `AxleBrakeCapacityN`, `WeightTransferN`, `MaxDecelG`,
  `LaunchEnvelopeScale(speed, config)`, `EstimatedStopDistance(cfg, v0, v1)`.
- Integration: `FVehicleState::Reset()` applies the GT3 compound to `Params`
  (surface table scaled to preserve ratios), stores `bBrakePackage=true`,
  `bLaunchEnvelope=true`; `ResetCompat()` restores the road compound.

Tasks:
1. Define compound and launch-envelope structs and presets.
2. Implement compound application to `TourTire::FParams` (surface table, load
   sensitivity, thermal flags) without breaking module defaults.
3. Implement weight-transfer and axle capacity helper for planning/tests.
4. Implement launch traction envelope scale so 0→100/0→200/0→400 m remain within
   tolerance while braking/cornering use full race grip.
5. Wire launch-envelope scale into production motor demand/torque allocation.
6. Wire compound grip into the straight (non-Chaos) path so `MeanGripN` uses the active
   compound, and into the circuit path via `Params`.
7. Add tests for load sensitivity, compound ordering, grip ratios, weight transfer,
   launch-envelope preservation, estimated vs measured stop distance.
8. Calibrate with the stop harness: μ 1.44 + active aero 0.95 gives 300→100 in
   182–195 m; 100→0 25–29 m; 200→0 92–108 m.
9. Ensure AutoDrive cornering/braking planner uses new compound with use margins.
10. Ensure manual cue uses a conservative envelope from the new compound.
11. Acceptance: straight accel metrics preserved; 300→100 gate; corner benchmark
    active band updated; compat unchanged.
12. Expected size: ~240 header + ~360 source + ~250 tests = ~850 lines.

---

## Phase 6 — Active braking aero and dive/stability

Objective: add active airbrake downforce/drag under braking while leaving base
coast/acceleration aero identical.

Files/modules: `TourBrakeAero.{h,cpp}`, tests `TourBrakeAeroTests.cpp`.
Interacts with `TourAero` and `TourContact::Solve`.

Interfaces:
- `FActiveAeroSpec { baseClA, baseCdA, deltaClA, deltaCdA, frontShareBrake,
  minSpeedMps, pedalThreshold, attackTauS, releaseTauS, speedBlendMps,
  cooling drag/duct spec, ride-height/pitch sensitivities }`.
- `FAeroBrakeState { deploy 0..1, target, lastSpeed, coolingOpen, initialized }`.
- `FAeroBrakeInput { speedMps, brakePedal, pitchRad, rollRad, yawRad, ride heights,
  coolantC, draft, dt }`.
- `FAeroBrakeOutput { dragN, downforceN, frontDownN, rearDownN, wheelDownN[4],
  deploy, extraDownN, extraDragN, frontBalance, copFromFrontM, pitchMomentNm,
  sideForceN, yawMomentNm, coolingAirflow }`.
- Functions: `MakeGT3Spec()`, `Evaluate(spec, state, input)` (pure, step deploy),
  `StaticEvaluate` (no state change), `DragAtSpeed`, `DownforceAtSpeed`,
  `CoolingAirflow`.

Tasks:
1. Define active aero spec/preset and state.
2. Implement deploy target (brake pedal threshold + speed ramp) with first-order
   attack/release and rate bounds (deterministic across 30–240 Hz).
3. Implement base GT aero evaluation reuse (GT map identical at deploy 0).
4. Implement extra downforce/drag scaling `0.5 ρ ΔC v²` and front/rear balance shift.
5. Implement per-wheel downforce distribution and side/yaw force continuity.
6. Implement pitch/dive/roll effect and center-of-pressure telemetry.
7. Implement cooling airflow factor feeding brake thermal ducts.
8. Wire into production `UltraDrive::Step` (replacing direct GT aero evaluation when
   package active), ensuring coast/accel drag/downforce bit-identical at deploy 0.
9. Verify top speed and 0–400 m unchanged (deploy 0 at full throttle/coast).
10. Tests `UnrealTour.Drive.BrakeAero`: deploy lag/release, force scaling at
    100/200/300/350 km/h, front share shift, coast drag unchanged, cooling airflow,
    finite robustness.
11. Acceptance: at 300 km/h deploy 1 adds ~4.0 kN downforce and ~0.43 kN drag; coast
    drag at 300 km/h stays 3,062.5 N; top speed 361.8 ± 0.6 km/h.
12. Expected size: ~230 header + ~350 source + ~250 tests = ~830 lines.

---

## Phase 7 — Drivetrain, regen and energy coordination under braking

Objective: explicit per-wheel available regen torque limited by motor, battery power,
SOC, charge taper and thermal derate; friction fills shortfall; identical energy
identity.

Files/modules: `TourBrakeDrivetrain.{h,cpp}`, tests `TourBrakeDrivetrainTests.cpp`.

Interfaces:
- `FRegenSpec { peakRegenW, peakRegenG, usableJ, regenEfficiency, auxW,
  socFullTaperStart, socEmptyCutoff, chargePowerTaperStart, batteryTempRefC,
  batteryTempDerateStartC, batteryTempDerateEndC, minSpeedMps, handoffSpeedMps,
  frictionBlendTauS, motorPeakW/ratedW/ratio/stall, engineBrakeNm (optional),
  downshiftBlend }`.
- `FRegenState { soc, batteryTempC, regenEnergyJ, regenPowerW, frictionFillN,
  blendScale, derate flags, motorBrakeTorqueNm }`.
- `FRegenOutput { availableTorqueNm[4], regenTorqueNm[4], frictionFillTorqueNm[4],
  totalRegenForceN, regenPowerW, energyJ, blendScale, thermalDerate, socTaper }`.
- Functions: `AvailableRegenTorquePerWheel`, `StepRegen`, `SocTaper`,
  `BatteryThermalDerate`, `LowSpeedHandoff`, `EngineBrakeTorque`.

Tasks:
1. Define config/state with defaults matching production `TourUltra::FSpec`.
2. Implement motor rpm/torque limit per axle and per-wheel regen torque cap.
3. Implement battery power limit, SOC/charge taper, usable energy constraint and
   battery temperature derate.
4. Implement low-speed handoff (smoothstep 0→~5 km/h) and friction fill.
5. Integrate into production regen allocation so `power.csv` DC/SOC/regen identity
   in `TestUltra.py` is preserved.
6. Feed per-wheel available regen torque into the brake controller blend.
7. Telemetry: regen blend, friction fill, derate reasons, battery temp proxy.
8. Tests: limits, taper, thermal derate, low-speed handoff, friction fill,
   conservation (torque never exceeds requested/capacity), production energy identity.
9. Verify peak regen ≤ 400 kW and regen force ≤ transmitted brake force.
10. Verify 300→100 stop time with regen enabled vs disabled differs only in energy,
    not deceleration limit.
11. Acceptance: existing `TestUltra.py` battery identity passes; regen energy within
    2 % of baseline under equivalent stops; no regen under coast.
12. Expected size: ~230 header + ~320 source + ~220 tests = ~770 lines.

---

## Phase 8 — Vehicle setups, modes, input feel and HUD/audio hooks

Objective: expose setup/mode presets (Road/GT3 Race/Wet/Endurance/Custom), progressive
keyboard/gamepad brake input, optional auto-brake/corner-entry aid, HUD and audio cue
hooks.

Files/modules: `TourBrakeModes.{h,cpp}`, tests `TourBrakeModesTests.cpp`, minimal hooks
in `TourDisplay.{h,cpp}`, `TourMode.cpp`, `TourManual.cpp`.

Interfaces:
- `EBrakeMode { Road, Sport, Race, Wet, Endurance, Custom }`,
  `ESetupPreset { RoadCarbonCeramic, GT3Sprint, GT3Endurance, Wet }`.
- `FSetupProfile { preset, compound, hardware package, aero spec, regen spec,
  controller config, ebd config, pedal config, start temp, notes }`.
- `FProfiles::ForMode(mode, gripScale)` with `GT3Race` as default.
- `FHudState { front/rear disc surface/bulk C, pad C, fluid C, fade %, warnings,
  pressure bar, effective pedal, ABS active/duty, EBD share, decel g, aero deploy,
  stopping-distance estimate at current speed }`.
- `FAudioCue { brake squeal 0..1, grind 0..1, ABS pulse Hz/level, fade warning beep,
  fluid boil alert }`.
- `FAutoBrakeState { enabled, targetDecel, outputPedal, cornerAhead, marginM }`.
- Functions: `UpdateHud`, `UpdateAudioCues`, `AutoBrakePedal` (planner-based corner
  entry aid), `MapGamepadBrake`, `KeyboardBrakeRamp`.

Tasks:
1. Define mode/setup/profile structs and presets; resolve default GT3 race profile.
2. Wire setup selection into `FVehicleState` (constructor/reset) with rollback to road.
3. Implement HUD state update and compact HUD brake line (pressure/temp/fade/ABS).
4. Implement audio cue levels (no asset edits) and expose in telemetry.
5. Implement gamepad trigger deadzone/curve and keyboard attack ramp in controller.
6. Implement optional auto-brake corner-entry aid using the planner envelope (off by
   default; CLI flag).
7. Update `TourManual` brake cue to use conservative new envelope.
8. Ensure manual scripted regression (keys/pad/recover/pulse/advice) stays clean and
   `TestManual.py` gates unchanged.
9. Tests: profile resolution/ordering, HUD warnings, audio cues, input curves,
   auto-brake target tracking, compat mode reports road profile.
10. Document owner controls and flags (`-TourPhysicsCompat`, `-TourBrakeAssist`,
    `-TourBrakeMode=`).
11. Acceptance: manual 7 scenarios × 4 batches pass; HUD/audio cues finite and
    bounded; keyboard ramp nominal; no logging format break for TestManual.
12. Expected size: ~300 header + ~450 source + ~300 tests + HUD hook ~60 = ~1,100 lines.

---

## Phase 9 — Surface, kerb, off-track, gradient, wet and failure modes + planner recalibration

Objective: model braking on wet/kerb/grass/gravel, gradients, split-μ, debris pickup,
flat-spot and lockup failures; recalibrate AutoDrive and manual brake planning for the
new deceleration envelope.

Files/modules: `TourBrakeSurface.{h,cpp}`, `TourBrakePlanner.{h,cpp}`, updates to
`TourRacingDriver.cpp`, `TourManual.cpp`, `TourMode.cpp`; tests
`TourBrakeSurfaceTests.cpp`, `TourBrakePlannerTests.cpp`.

Interfaces (surface):
- `EBrakeSurface { DryAsphalt, WetAsphalt, StandingWater, Kerb, Painted, Gravel, Grass, Debris }`.
- `FSurfaceBrakeSpec { mu, rolling, wetness derate, hydroplane speed, kerb rumble/grip,
  debris cooling factor, flat-spot wear rate, lockup grip loss }`.
- `FEnvironment { wetness, track temp C, gradient deg, cross-slope deg, surface per wheel,
  kerb per wheel, debris 0..1, flatspot[4] }`.
- `FEnvironmentBrakeOutput { muScale[4], gradeAccelMps2, normalLoadScale,
  waterFilm, debrisCoolingScale, flatspotGripScale, warnings }`.
- Functions: `EvaluateSurface`, `GradientAccel`, `UpdateDebris`, `UpdateFlatSpot`,
  `StepFailureModes`, `BrakingDistanceOnSurface`.

Interfaces (planner):
- `FBrakeEnvelope { mass, gravity, mu, loadRef/slope, baseClA, brakeDeltaClA,
  baseCdA, brakeDeltaCdA, crr, frontShare, brakeTorqueFront/Rear, regenG,
  reactionTimeS, lateralUse, brakeUse, downforceUse }`.
- `FBrakeEnvelope::FromPackage(package, compound, aero, gripScale)`.
- `FDecelBreakdown { tireFrontN, tireRearN, dragN, rollingN, regenN, downforceN,
  totalMps2, g }`.
- Functions: `DecelAtSpeed(env, speed, deploy, surfaceMu)`, `StopDistance(env, v0, v1)`,
  `CornerSpeed(env, radius, lateralUse)`, `BrakePoint(env, station, cornerEntry,
  cornerSpeed, reactionTime)`, `EnvelopeDecelUsedByAI(env, speed, lateralShare)`.
- Integration: `FVehicleEnvelope::UseUltra` fills envelope from `TourBrakePlanner`;
  `UpdateSpeeds` uses speed-dependent corner/brake limits and downforce-aware envelope;
  `FBrakeCue::Update` uses planner for target/margin; `TourMode::TargetKph` conservative
  decel updated.

Tasks:
1. Define surface/env structs/presets and evaluation for wet/standing water/kerb/
   painted/gravel/grass with per-wheel mu scaling and hydroplane onset.
2. Implement gradient and cross-slope effects on normal load and decel.
3. Implement debris pickup (off-track) reducing cooling/grip temporarily and recovery.
4. Implement lockup-driven flat-spot and wheel-lock severity with grip/rumble effects.
5. Implement split-μ/kerb yaw asymmetry hooks into controller/ESC.
6. Implement planner envelope, decel breakdown, stop distance, corner speed and
   brake-point helpers with tests matching measured harness within 5 %.
7. Recalibrate `TourRacingDriver` envelope/use factors and run AutoDrive 2-lap at 60 Hz
   with telemetry; require clean laps and lap time ≤ 145 s (target ~138–143 s).
8. Recalibrate `FBrakeCue` and manual cue/pace; run scripted manual regression batches.
9. Update `TourMode::TargetKph` and Probe/LapTest expectations if needed.
10. Tests: wet/kerb/grass/gravel order, gradient uphill/downhill, standing water,
    debris recovery, flat-spot, planner distances and AI envelope.
11. Acceptance: surface ordering and gradient physics pass; AutoDrive clean ≤ 145 s;
    manual suite passes; LapTest/Probe pass; C4/ground checks pass.
12. Expected size: ~260 header + ~380 source + ~280 tests (surface) + ~300 header +
    ~400 source + ~280 tests (planner) + driver edits ~120 = ~2,020 lines.

---

## Phase 10 — Integration, calibration, validation, performance and owner acceptance

Objective: wire the whole package into production defaults with compat rollback and
telemetry, run the complete validation matrix, document before/after evidence.

Files/modules: `UltraDrive.{h,cpp}`, `TourContact.h` (if required), `TourMode.cpp`,
`TourManual.cpp`, `TourRacingDriver.cpp`, `TourPowerLog.cpp`, `TourRecording.cpp`,
`TourValidation.{h,cpp}` (active gates), `Docs/BrakingResults.md`,
`Docs/BrakingCalibration.json`, `Tools/BrakeAnalysis.py`, `Tools/PhysicsBench.py`,
`Check.cmd`, new tests, `TourBrakeBench.cpp`.

Tasks:
1. Wire `FVehicleState::Reset()` to build GT3 race package (compound, hardware,
   thermal, aero, controller, regen, HUD) and `ResetCompat()` to restore the road
   package with existing `TourBrakes`/aero/tire params.
2. Route active `UltraDrive::Step` through the new controller + aero + regen package;
   keep compat path and stateless overloads bit-compatible with `3b23c2a`.
3. Preserve `AppliedDriveN = ΣFx + BrakeN + RollingN` and battery/regen identities.
4. Append telemetry columns to `power.csv` and `telemetry.csv`; verify alignment and
   finiteness.
5. Update `TourActiveDefaults` and active validation gates for the new braking values
   while keeping acceleration/top-speed tolerances; keep pure-physics compat
   validation unchanged.
6. Update `Docs/PhysicsBaseline.json` or add dual-baseline handling in `PhysicsBench.py`
   (compat vs active by `physics_mode` column); update `BrakingCalibration.json`.
7. Add `TourBrakeBench` bench test writing stop matrix CSV/trace under `Saved/BrakeOverhaul/`.
8. Run `Build.cmd`, full automation suite, `Check.cmd`, `Measure.cmd` (30/60/120/240 Hz),
   `TestUltra.py`, `PhysicsBench.py`, straight captures + `BrakeAnalysis.py`.
9. Run AutoDrive 2 laps 60 Hz + `TestRacingDriver.py`; run ground/kerb C4 matrix;
   run manual 16-case regression (`ManualTrials.ps1` + `TestManual.py`).
10. Measure before/after: 300→100, 300→0, 200→0, 100→0, decel profile, peak temps,
    fade, ABS duty/cycles, regen, 10-stop repeated results, lap times, CPU cost.
11. Write `Docs/BrakingResults.md` with implementation per phase, commits, line counts,
    gates, rollback instructions and remaining limits/owner protocol.
12. Commit verified work locally in phase-sized commits; clean tree; no leftover
    processes; send worker_done report.

Acceptance gates:
- 300→100 ≤ 200 m (aim 182–195 m), avg ≥ 1.60 g; 300→0 ≤ 230 m; 200→0 92–108 m;
  100→0 25–29 m; single stop fade 1.0; repeated 10 stops controlled/recover.
- 0–100 2.388 ± 0.025 s; 0–200 5.839 ± 0.04 s; 400 m 9.245 ± 0.012 s; trap
  253.05 ± 0.6; peak 361.8 ± 0.6; 30/60/120/240 rate spread within 3 % (accel 1 %).
- AutoDrive clean 2 laps ~145 s or better; `TestRacingDriver.py` exit 0; manual suite
  exit 0; ground C4 exit 0; `Check.cmd` exit 0; compat rollback reproduces baseline.
- All new automation tests pass; solver p99 ≤ 750 µs; `TestUltra.py` compatible.
- Total added real code/tests/docs ≥ 10,000 lines.

Expected size: ~300 lines integration/telemetry + ~550 lines tests/bench +
~300 lines tools + ~1,400 lines results/calibration/plan/diagnosis updates.

---

## Appendix A — Files and line budget summary

| Area | Files | Expected lines |
|---|---|---:|
| `TourBrakeHardware` | .h/.cpp | ~800 |
| `TourBrakeThermal` | .h/.cpp | ~750 |
| `TourBrakeController` | .h/.cpp | ~1,020 |
| `TourBrakeGrip` | .h/.cpp | ~600 |
| `TourBrakeAero` | .h/.cpp | ~580 |
| `TourBrakeDrivetrain` | .h/.cpp | ~550 |
| `TourBrakeModes` | .h/.cpp | ~750 |
| `TourBrakeSurface` | .h/.cpp | ~640 |
| `TourBrakePlanner` | .h/.cpp | ~700 |
| `TourBrakeValidation` / bench | .h/.cpp | ~1,000 |
| Automation tests | Test .cpp files | ~2,200 |
| Production integration/telemetry/driver edits | existing files | ~1,000 |
| Python tools + calibration JSON | Tools/Docs | ~800 |
| Docs (Diagnosis, Plan, Results, Calibration) | Docs | ~3,500 |
| **Total** | | **~15,000+** |

## Appendix B — Rollback and compatibility

- Gameplay rollback: `Play.cmd -TourPhysicsCompat` / `DriveAI.cmd -TourPhysicsCompat`
  or `FVehicleState::ResetCompat()` restores LateralPriority combined slip, road
  compound, `ProductionCompat` brakes (4,500/2,500 Nm, no ABS/fade), Production aero,
  no assists, no brake package, original input mapping.
- Stateless 6-argument `TourUltra::Step` and `TourContact::Solve(..., nullptr)` always
  use compat, preserving legacy pure-physics tests and baseline JSON.
- Active-only telemetry columns are appended; existing columns keep their order and
  semantics. `physics_mode` (0 compat, 1 active) allows downstream tools to select the
  appropriate baseline.
- Every new state is reset deterministically; no hidden globals; compat and active
  paths are both covered by automation tests.

## Appendix C — Owner acceptance protocol

1. `Play.cmd` (active default): drive to ~300 km/h on Hangar Straight, brake at the
   200 m board for Stowe and confirm the car slows to ≤100 km/h before turn-in, with
   progressive keyboard/gamepad pedal feel, ABS cycling (no lockup), stable straight
   line, and fade warning only after repeated hard stops.
2. Compare A/B with `Play.cmd -TourPhysicsCompat`: old road feel / longer stops.
3. `DriveAI.cmd` (or `-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60`):
   clean 2-lap `TOUR AI PASS`, lap ~145 s or better, zero contact loss, brake telemetry
   showing disc/pad/fluid temperatures, ABS, aero deploy and EBD.
4. Automated: `Build.cmd`, `Check.cmd`, `Measure.cmd`, `Tools/BrakeAnalysis.py`,
   `Tools/TestUltra.py`, `Tools/TestRacingDriver.py`, `Tools/Vehicle/CheckGround.ps1 -C4`,
   `Tools/ManualTrials.ps1 -Batch 14` + `Tools/TestManual.py 14`.
5. Report any feel issue (pedal ramp, ABS harshness, fade onset, lap time) with the
   telemetry CSV and the `-TourBrakeMode=` / `-TourPhysicsCompat` setting used.

---

## Appendix D — Implementation status and measured acceptance

All ten phases were implemented and validated on `orca/braking-overhaul`. Measured results
are recorded in [BrakingResults.md](BrakingResults.md) and [BrakingCalibration.json](BrakingCalibration.json).

| Phase | Files/modules | Test path(s) | Expected | Implemented | Status |
|---|---|---|---:|---:|---|
| 1 Diagnostic + harness | `TourBrakeValidation`, `BrakeAnalysis.py`, telemetry columns, baseline captures | `Drive.BrakeStopSuite`, `Drive.BrakeBench` | ~1,550 | ~1,900 | complete |
| 2 Brake hardware | `TourBrakeHardware.{h,cpp}` | `Drive.BrakeHardware` | ~1,150 | ~1,200 | complete |
| 3 Thermal/fade | `TourBrakeThermal.{h,cpp}` | `Drive.BrakeThermal` | ~1,100 | ~1,000 | complete |
| 4 ABS/controller | `TourBrakeController.{h,cpp}` | `Drive.BrakeController` | ~1,470 | ~1,350 | complete |
| 5 Tire grip / launch | `TourBrakeGrip.{h,cpp}`, `UltraDrive` hooks | `Drive.BrakeGrip`, straight captures | ~850 | ~900 | complete |
| 6 Active braking aero | `TourBrakeAero.{h,cpp}` | `Drive.BrakeAero` | ~830 | ~750 | complete |
| 7 Regen/drivetrain | `TourBrakeDrivetrain.{h,cpp}` | `Drive.BrakeDrivetrain` | ~770 | ~750 | complete |
| 8 Modes/HUD/input | `TourBrakeModes.{h,cpp}`, Display/Mode/Manual hooks | `Drive.BrakeModes` | ~1,100 | ~1,050 | complete |
| 9 Surface/planner | `TourBrakeSurface`, `TourBrakePlanner`, driver/manual hooks | `Drive.BrakeSurface`, `Drive.BrakePlanner` | ~2,020 | ~1,800 | complete |
| 10 Integration/validation | `UltraDrive`, `TourContact`, telemetry, tools, tests, docs | `Drive.BrakeOverhaul`, `Drive.BrakeRobustness`, `Drive.BrakeTelemetry`, `Check.cmd` | ~2,550 | ~2,600 | complete |

Measured gates:

- 300→100 km/h: **186.02 m** (gameplay 120 Hz, 1.691 g) and **188.07 m** (harness, 1.673 g);
  speed at 200 m after 300 km/h = 68.99 km/h. Target ≤200 m met with 12–14 m margin.
- 300→0: 212.92 m; 200→0: 102.09 m; 100→0: 26.90 m; 200→100: 75.20 m.
- 0–100: 2.38202 s; 0–200: 5.86526 s; 400 m: 9.25365 s / 252.83 km/h; peak: 361.837 km/h.
- Single-stop fade 0.9982, peak surface 273.2 °C, bulk 189.9 °C, pad 184.0 °C, fluid 39.3 °C.
- 10 × 100→0 with 15 s cooldown: last/first ratio 1.000, fade recovers to 1.000.
- 6 × 300→100 with 8 s cooldown: last/first ratio 1.004, fade min 0.567, 180 s cooldown restores 1.000.
- 30/60/120/240 Hz 300→100 spread 0.12 % (straight) / 0.43 % (harness); 100→0 spread 1.49 %.
- AutoDrive 2 laps 60 Hz: **138.436 / 137.917 s**, min gap 0.875–0.882 m, zero contact loss.
- `Check.cmd` exit 0 with **48 automation tests** (33 previous + 15 new paths), Smoke, Probe
  (`brakeXM=62.039 m`), LapTest (`261.874 s`) and AutoDrive pass.
- `Measure.cmd` exit 0 at 60/120/240 Hz; manual 16-case regression exit 0; ground/kerb/C4 matrix
  exit 0 with C4 replay `cases=3072 failures=0`.
- Compat rollback: 300→100 236.63 m, 300→0 268.80 m, 200→0 125.08 m, 100→0 32.168 m,
  0–100 2.38834 s, 400 m 9.24533 s, peak 361.773 km/h.

## Appendix E — Risk register

| # | Risk | Likelihood | Impact | Mitigation / evidence |
|---:|---|---|---|---|
| 1 | Higher grip/aero breaks 0–400 m or top-speed calibration | High without mitigation | High | Launch traction envelope with `TractionGain 1.02`, road-envelope drive slip, base aero unchanged; straight captures 9.249–9.258 s, peak 361.84 km/h |
| 2 | AutoDrive drives beyond the new envelope and hits a kerb/wall | Medium | High | Planner uses 0.88 lateral / 0.95 brake use, 0.85 downforce use; 2-lap test min gap 0.875 m, zero contact loss, 4 rates Probe/LapTest |
| 3 | Repeated high-speed braking causes thermal lockout/fade collapse | Medium | High | 5-node thermal model with radiation/convection, large carbon-ceramic mass, fade starts 560–780 °C pad / 800–980 °C disc; 6×300→100 min fade 0.567, no lockout, 1.004 distance ratio |
| 4 | ABS cycling destabilizes the car or lengthens stops | Medium | Medium | Slip feedback filtered, valve rates asymmetric, target at peak, feedback gain 10, hysteresis cycle counter; straight yaw 0, locked 0, 300→100 1.67 g |
| 5 | EBD over-biases front and under-uses rear brakes | Medium | Medium | EBD target follows front tire capacity share, clamped 0.55–0.76; verified 0.705 mean front share and both axles at capacity in slices |
| 6 | Regen change breaks battery/SOC identity or energy recovery | Low | High | `TourBrakeDrivetrain::AvailableRegenForceN` reproduces production `FSpec` limits; `TestUltra.py` battery identity 0.000 kW, regen cap 400 kW, SOC balance within 1e-6 |
| 7 | Runtime cost exceeds solver budget | Low | Medium | POD/SI modules, one controller call per substep, fixed ≤1/240 s thermal substeps; controller 0.83 µs, solver p99 108 µs under 750 µs budget |
| 8 | Rate sensitivity at 30/240 Hz | Medium | Medium | Fixed inner substeps in `TourContact::Solve`, rate-limited pressure changes, exponential actuators; 300→100 spread 0.12–0.43 % |
| 9 | Compat rollback drifts from the pre-overhaul baseline | Medium | High | `ResetCompat()` restores every package flag/param/state; compat straight capture and harness stops within 0.3 m of baseline |
| 10 | Manual scripted tests break because grip/brake feel changed | Medium | Medium | `FBrakeCue` uses planner with conservative use factors; scripted late-crash lock timing recalibrated to 255 m without changing `TestManual.py` gates; 16-case regression exit 0 |
| 11 | Ground/kerb scripted check breaks because partial throttle response changes | Medium | Medium | Launch cap applies only at high-power throttle via SmoothStep(0.25–0.85); 60 Hz kerb crossing mismatch fixed; ground matrix + C4 replay pass |
| 12 | Telemetry columns shift or break downstream parsers | Low | Medium | New columns strictly appended after `physics_mode`; existing columns order/semantics preserved except documented brake_disc/fade meaning; `power.csv` 235 / `telemetry.csv` 193 aligned |
| 13 | Wet/kerb/off-track surface layer double-scales grip | Medium | Medium | Surface table scaled to match TourTire ratios and replaces the dry surface path for active only; module tests plus wet/grass/gravel stop harness gates |
| 14 | Owner perceives the race package as "not the road car" | Medium | Medium | Documented GT3 package, HUD telemetry, `-TourBrakeMode=road` and `-TourPhysicsCompat` rollback, owner A/B protocol |

## Appendix F — Alternatives considered and trade-offs

1. **Raise only brake torque (keep μ 1.22 / ClA 0.48)** — rejected. At μ 1.22 the tires saturate
   at 1.30 g at 300 km/h and 1.22 g at 100 km/h; more torque cannot exceed tire capacity, so
   300→100 stays ~237 m. Diagnosis measured all four wheels at capacity with ABS active.
2. **Raise tire μ to GT3 slick levels but keep passive aero** — rejected as insufficient or
   calibration-breaking. μ 1.44 alone gives ~198–203 m (estimated) with a smaller margin, and
   fixed high downforce to gain the rest would reduce top speed and 0–400 m through induced drag.
   Active braking aero adds the high-speed downforce only when decelerating (Porsche 992 GT3 RS
   airbrake concept) while leaving coast CdA 0.72/ClA 0.48 exact.
3. **Increase base ClA permanently to 1.43 m²** — rejected. Would add ~4 kN downforce at 300 km/h
   and also at 360 km/h top speed; to keep 361.8 km/h with realistic induced drag would require
   reducing drag elsewhere or increasing power, breaking the calibrated powertrain envelope and
   GT3 RS-like airbrake behaviour.
4. **Keep the ideal capacity-clamp ABS** — rejected for feel/realism. It stops well but has no
   slip feedback, no valve cycling, no duty/cycle telemetry, no ABS-off threshold mode and hides
   pedal modulation. The new slip-target controller cycles around 0.10 with realistic rates and
   costs <0.1 m after calibration.
5. **Keep single-node disc thermal model with 15 kJ/K and 680 °C fade** — rejected as dishonest
   under the new energy loads. At 300→100 the new package sheds 7.5 MJ in 3.4 s; a single node
   cannot separate surface spikes, pad fade, fluid heating or cooldown properly. The 5-node model
   shows single-stop fade-free, 2-lap AutoDrive mild fade and repeated-stop fade/recovery.
6. **Wheel-spin dynamics (`TourTire::StepWheel`) for production brake force** — not adopted in this
   phase. The existing force-request/combined-slip path is deterministic, fast and preserves the
   calibrated straight-line and race force identities. `StepWheel`, lockup and flat-spot are
   validated in module tests; full wheel-spin coupling remains a future enhancement listed in
   Known limits.
7. **Change mass/powertrain or lower the 300 km/h requirement** — not considered; the owner asked
   for the car to stop from 300 to 100 in 200 m while preserving the 0–400 m and top-speed
   calibration, so mass, motors, battery and drag remain unchanged.
8. **Unlimited launch grip (no traction cap)** — rejected. μ 1.44 improved 0–100 to ~2.04 s,
   0–200 to ~5.45 s and 400 m to ~8.95 s, breaking the validated straight-line benchmarks. The
   capped launch envelope preserves the documented 0–100/0–200/0–400 m/top-speed targets while
   still using race grip for braking and cornering.

## Appendix G — Reference data used for calibration

Real-world braking references and how they were used:

| Reference | Published data | Why it matters here |
|---|---|---|
| Porsche 911 GT3 RS (992) | 100→0 28.0 m; 200→0 96–97 m; active DRS/airbrake at emergency braking from high speed | GT3-class active aero + slick + carbon-ceramic benchmark; our 100→0 26.9 m and 200→0 102.1 m sit around the GT3 RS envelope (slightly better low speed from μ 1.44, slightly longer 200→0 because mass 2,435 kg vs ~1,450 kg) |
| Porsche 911 GT3 Cup (992) | 2.65 g peak, >230 bar line pressure at Estoril; slicks, fixed aero | Upper bound for peak GT racing decel and brake pressure; our hardware max 150 bar × calipers gives ~7.3/3.6 kNm per wheel and ~1.7–1.9 g peak (lower because 2,435 kg and road-derived suspension/ESC) |
| Xiaomi SU7 Ultra road car | 100→0 30.8 m, carbon-ceramic discs, 10 consecutive 180→0 without fade | Baseline road car reference; our compat 100→0 32.17 m (model prior) and active road mode approximate this; the race mode exceeds it by design |
| Formula 1 | >5.5 g peak at ~185 km/h | Shows the upper limit of slick + high downforce + carbon-carbon; not targeted here |
| 996 GT3 owner logs | 1.2–1.55 g peak braking on R-compound | Realistic GT road/race tire range; our active 1.69 g average at high speed relies on the extra active aero + μ 1.44 |
| DOT 4 / racing fluid data | DOT 4 dry ≥230 °C, wet ≥155 °C; SRF wet >270 °C, dry >320 °C | Fluid boil curves: road package 150→230 °C; GT3 fluid onset 290 °C, dry 340 °C |
| Carbon-ceramic disc material | ρ 2,100–2,300 kg/m³, cp 1,000–1,550 J/kgK, k 66–121 W/mK | GT3 front disc 11.06 kg, 15.49 kJ/K derived from 410×44 mm, ρ 2,300, cp 1,400 |
| Pad friction vs temperature | Race/endurance pads hold μ ≈ 0.55–0.62 to ~450–500 °C then fade | GT3 pad μ_opt 0.60 front / 0.58 rear, plateau to 520 °C, fade 560→780 °C to 0.45 |
| Brake thermal literature | Disc/caliper multi-node thermal models, heat partition ~90/10, convection + radiation, caliper/fluid conduction | 5-node model: 92/8 partition, linearized grey-body radiation, speed/duct convection, insulated caliper/fluid path |
| ABS literature | Optimal slip 0.1–0.3; classic target ~0.2; slip-ratio control | Tire model peak at κ = 0.10, so race ABS targets 0.10 with speed/lateral adaptation and cycling |
| Simulator references (iRacing, ACC, GT7, rFactor 2) | Rotor glow ~650–750 °C, brake temperature HUD, ABS levels, tire/brake thermal coupling | HUD warning thresholds (disc glow ≥650 °C), fade/fluid warnings, telemetry layout and stop-test protocol |

Physics sanity checks:

- 300→100 in 200 m = 15.432 m/s² = 1.573 g. Baseline measured 1.328 g (deficit 0.245 g);
  active measured 1.691 g (margin 0.118 g, distance 186.0 m).
- Kinetic energy shed 300→100 = 7.51 MJ; at 186 m over 3.42 s that is ~2.2 MW average total,
  ~0.8 MW per front corner peak — consistent with carbon-ceramic GT brakes and the modeled
  273 °C surface / 190 °C bulk single-stop rise.
- Torque capacity 21.9 kN·m total = 62.5 kN wheel force = 2.62 g at static weight, >1.5× the tire
  demand at 300 km/h; front hardware 7.29 kN·m per wheel > the ~4.4 kN·m front tire torque demand
  at 1.65 g.
- Static aero check: 0.5·1.225·0.72·(83.33)² = 3,062.5 N drag at 300 km/h, matching the calibrated
  contract; active ΔCdA 0.10 adds 425 N, ΔClA 0.95 adds 4,041 N downforce.
- Rolling + drag contribution over 300→100 averages ~0.06 g + 0.013 g, so tire deceleration averages
  ~1.61 g (measured total 1.69 g).

## Appendix H — Glossary

| Term | Meaning |
|---|---|
| Active package | Default gameplay braking overhaul (GT3RaceSprint hardware/thermal/controller + race compound + active braking aero + launch envelope + surface layer) |
| Compat / rollback | Pre-overhaul behavior restored by `-TourPhysicsCompat` or `ResetCompat()` |
| EBD | Electronic brake-force distribution, dynamic front/rear brake torque share |
| ABS scale | Torque multiplier applied by the slip controller to the requested friction torque (≤1) |
| Brake deploy | 0..1 actuator state of the active braking aero (airbrake) |
| Launch traction envelope | Calibrated cap on forward drive that preserves 0–100/0–200/0–400 m/top speed |
| Pad fade | μ reduction when pad temperature exceeds its fade start |
| Disc fade | Friction reduction when disc surface exceeds its fade range |
| Fluid fade | Hydraulic pressure loss when fluid approaches boiling/soft pedal |
| Swept volume / heat capacity | Physical disc annulus volume × density and mass × specific heat |
| Surface layer | `TourBrakeSurface` environment evaluation for wetness, kerb, off-track, debris, flat-spot and gradient |
| Planner envelope | Conservative deceleration/corner-speed model used by AutoDrive and manual cue |
| Stop harness | `TourBrakeValidation::RunStop` driving production `TourContact::SolveClassified` |

## Appendix I — Owner acceptance checklist

- [ ] `Play.cmd` launches on the active default; HUD shows `BRK … BAR DISC … PAD … FLUID … FADE`
      and the brake line turns amber under ABS and red on warnings.
- [ ] On Hangar Straight at ~300 km/h, braking at the 200 m board slows the car to ≤100 km/h
      before Stowe with a stable straight line and no lockup.
- [ ] Keyboard braking ramps in (~0.11 s), gamepad travel is progressive, brake assist engages
      on a sudden full press, and releasing is prompt.
- [ ] ABS cycles under full pedal on dry asphalt (audible/feel pulse; telemetry `abs_cycles` and
      `brake_duty` populated) without wheel lock or yaw.
- [ ] After 5–6 repeated hard 300→100 stops, fade warning appears, braking stays controllable and
      recovers after a cooldown lap; single 300→0 stop is fade-free.
- [ ] Wet/grass/gravel excursions stop predictably, debris/flat-spot warnings appear when
      applicable, and rejoining asphalt recovers grip.
- [ ] `Play.cmd -TourPhysicsCompat` reproduces the pre-overhaul road behavior (32.2 m 100→0,
      ~237 m 300→100) for A/B comparison; `-TourBrakeMode=road` gives the road carbon-ceramic
      package without active braking aero.
- [ ] `DriveAI.cmd` runs clean ~138 s laps with zero contact loss and live brake telemetry.
- [ ] `pwsh -File Tools/BrakeOwnerCheck.ps1 -SkipBuild` exits 0 with all gates passing.
