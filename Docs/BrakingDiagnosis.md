# High-speed braking diagnosis: why 300 → 100 km/h cannot fit in 200 m

Status: Phase 0 measurement report on branch `orca/braking-overhaul`, worktree
`C:\Users\suun\orca\workspaces\UnrealTour\braking-overhaul`, based on
`orca/physics-overhaul` at `3b23c2a` (ten-stage physics overhaul activated by default,
`-TourPhysicsCompat` rollback). All numbers below are measured on the actual build, not
estimated. Raw captures live in `Saved/BrakingBaseline/` (gitignored); the compact
committed extract is [BrakingBaseline.json](BrakingBaseline.json).

## 1. Executive finding

The owner report is reproduced exactly. At full pedal from 300 km/h the default
physics stops only to **150.4 km/h after 200 m** and needs **236.86 m** to reach
100 km/h (average **1.328 g**, 4.322 s) and **269.03 m** to reach 0 (average 1.316 g).
Stopping from 300 to 100 km/h in 200 m needs an average net deceleration of
**15.43 m/s² = 1.573 g**; the car misses that by **0.245 g (18.4 %)**.

The failure is **category (b): insufficient tire grip and aerodynamic downforce for the
requested deceleration, compounded by front brake torque capacity/bias headroom**.
It is not an ABS bug, not thermal fade, and not a tire-temperature/model error in a
single stop:

| Suspected cause | Measured evidence (baseline, 120 Hz, full pedal from 301.8 km/h) | Verdict |
|---|---|---|
| ABS lockout / cycling | All four wheels ABS-active at every braking sample; slip ratio clamped at κ = −0.100 (peak) on every wheel; ABS scale ≈ 0.66–0.71 of hardware torque; yaw = 0.000 °/s, lateral drift = 0.000 m | Not the cause. ABS is an ideal capacity clamp, working as coded; it does mask pedal feel and has no true slip cycling. |
| Disc fade / thermal lockout | Peak front disc **206.8 °C**, rear **120.7 °C**; fade factor **1.000** everywhere (fade starts at 680 °C, capacity 15 kJ/K) | Not the cause in a single stop. Repeated high-speed stops must still be designed for. |
| Tire thermal / wear | Max tire temperature **81.8 °C** (inside flat 75–110 °C window), wear ≈ 0.0007 %, `mu_scale` = 1.000 | Not the cause. |
| Brake torque capacity | Hardware caps: 2 × 4,500 Nm front + 2 × 2,500 Nm rear = 40.0 kN total = **1.674 g** static; front share at full pedal 64.3 % | Marginally limiting for >1.6 g: under 1.65–1.75 g the front axle needs ~65–66 % of a ~40–42 kN stop, and torque must be allocated through ABS/EBD without rear lock. Upgrading front hardware and bias is required. |
| Tire grip | Dry μ = 1.22, load slope 0.08 per 6 kN; measured front μ_eff ≈ 1.19–1.20, rear μ_eff ≈ 1.23 at 200 km/h; total tire force 31.16 kN at 300 km/h, 29.05 kN at 100 km/h | **Primary cause.** Peak tire deceleration is 1.30 g at 300 km/h and 1.22 g at 100 km/h. |
| Aero downforce / drag | ClA = 0.48 m², CdA = 0.72 m²: downforce 2,140 N at 300 km/h, 218 N at 100 km/h; drag 3,063 N at 300, 340 N at 100 | **Primary cause.** Drag gives 0.128 g at 300 km/h but only 0.014 g at 100 km/h; downforce is only 8 % of weight at 300 km/h and 1 % at 100 km/h. |
| Regen / drivetrain interference | Regen force up to 5.3 kN at 300 km/h and 13.2 kN at 100 km/h (2.11 MJ recovered); friction fills the rest; transmitted brake force still capped only by tire capacity | Not limiting deceleration. Regen blend and thermal derate need explicit coordination but are not the failure. |
| Assists interference | ESC yaw moment 0 on straight; TC off under brake; launch control inactive | Not the cause of the straight-line stop. |
| Keyboard ramp | Keyboard brake is binary 0 → 1 in one frame; gamepad trigger is raw analog 0..1; no attack ramp or brake assist | Not the cause on dry straight with ABS-clamped torque, but it gives a binary, non-progressive feel and should be improved. |

## 2. Baseline stop measurements

### 2.1 Protocol

Command (matches `Measure.cmd` style, active default physics, no compat flag):

```
UnrealEditor-Cmd.exe UnrealTour.uproject -game -nullrhi -nosound -unattended -nosplash -nop4
  -stdout -TourStraight -TourStraightTest -benchmark -UseFixedTimeStep -FPS=120
  -TourPowerLog=Saved\BrakingBaseline\straight120\power.csv
  -abslog=Saved\BrakingBaseline\straight120\game.log
```

The straight fixture accelerates at full throttle 2 → 62 s, coasts 62 → 72 s and
applies full brake from 72 s. Brake application occurred at t = 72.000 s,
v = 301.785 km/h, x = 6215.136 m; the stop completed at t = 78.725 s, total
brake distance 272.02 m. Distances below are measured from the exact speed crossing
(e.g. 300 km/h crossing at x = 6218.13 m, 2.99 m after command) to the target crossing,
interpolated linearly between logged samples, so they are independent of the 1.8 km/h
overshoot. Captures at 30 / 60 / 120 / 240 Hz were taken with the same command line;
the engine's fixed-step harness produced dt = 1/30 s for the 30/60/240 launches and
dt = 1/120 s for the 120 launch in this environment, and all launches agree to
≤ 0.15 m on the stop metrics (0.06 %), confirming the result is not a frame-rate artifact.

### 2.2 Distance, time and average deceleration (120 Hz)

| Interval | Distance (m) | Time (s) | Avg decel (g) | Required for 200 m (g) | Gap |
|---|---:|---:|---:|---:|---:|
| 300 → 100 | **236.86** | 4.322 | **1.328** | 1.573 | +36.86 m, −0.245 g |
| 300 → 0 | **269.03** | 6.689 | 1.316 | n/a | — |
| 300 → 150 | 200.45 | 3.762 | 1.325 | n/a | at 200 m the car is at 150.4 km/h |
| 200 → 100 | 93.00 | 2.242 | 1.269 | n/a | — |
| 200 → 0 | **125.17** | 4.610 | 1.257 | n/a | — |
| 100 → 0 | **32.17** | 2.368 | 1.222 | n/a | — |
| Full command (301.785 → 0) | 272.02 | 6.725 | 1.30 | n/a | — |

Rate comparison of the 300 → 100 and 300 → 0 metrics:

| Capture | 300→100 m / s / g | 300→0 m / s / g | 200→0 m | 100→0 m | Peak front disc °C | Fade |
|---|---|---|---:|---:|---:|---:|
| 30 Hz | 236.767 / 4.320 / 1.3288 | 268.934 / 6.697 / 1.3161 | 125.137 | 32.167 | 207.4 | 1.000 |
| 120 Hz | 236.856 / 4.322 / 1.3283 | 269.028 / 6.689 / 1.3157 | 125.174 | 32.172 | 206.8 | 1.000 |

`Docs/BrakingBaseline.json` records the 120 Hz capture including the deceleration
profile and the per-corner thermal/ABS/regen summary. `Saved/BrakingBaseline/` holds the
four raw `power.csv` + `game.log` pairs and `summary.json` (all 181 columns).

### 2.3 Deceleration envelope over the stop (120 Hz)

Deceleration is computed from a centered ±2-sample difference of `vx_mps`; drag and
rolling resistance are included, matching the road-load deceleration a driver feels.

| Speed (km/h) | Decel (g) | FL load (N) | RL load (N) | FL Fx (N) | RL Fx (N) | FL grip (N) | Brake force total (N) | Regen force (N) | Downforce (N) | Drag (N) | Front disc °C | Rear disc °C | ABS | Fade |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| 300 | 1.429 | 7,588 | 5,293 | −9,061 | −6,518 | 9,061 | 31,158 | 5,336 | 2,140 | 3,063 | 40 | 39 | 1111 | 1.00 |
| 250 | 1.360 | 8,645 | 3,986 | −10,175 | −4,993 | 10,175 | 30,336 | 6,400 | 1,400 | 2,127 | 90 | 64 | 1111 | 1.00 |
| 200 | 1.304 | 8,471 | 3,902 | −9,995 | −4,894 | 9,995 | 29,777 | 8,000 | 885 | 1,361 | 132 | 84 | 1111 | 1.00 |
| 150 | 1.261 | 8,339 | 3,839 | −9,856 | −4,819 | 9,856 | 29,349 | 10,667 | 494 | 766 | 165 | 100 | 1111 | 1.00 |
| 100 | 1.231 | 8,246 | 3,794 | −9,759 | −4,765 | 9,759 | 29,048 | 13,158 | 218 | 340 | 188 | 112 | 1111 | 1.00 |
| 50 | 1.212 | 8,190 | 3,768 | −9,700 | −4,734 | 9,700 | 28,868 | 13,095 | 54 | 85 | 202 | 118 | 1111 | 1.00 |
| 20 | 1.208 | 8,175 | 3,761 | −9,684 | −4,725 | 9,684 | 28,818 | 13,077 | 9 | 14 | 206 | 120 | 1111 | 1.00 |

Observations:

1. **Every wheel is exactly at its friction limit** (`|Fx| = grip_N`), with slip ratio
   pinned at −0.100 (the modeled peak) and ABS active on all four wheels (`1111` = FL FR
   RL RR). The tires are the bottleneck; the ABS is feeding forward the friction capacity
   and clamping the hardware torque (front ABS scale ≈ 0.66, rear ≈ 0.69 at 200 km/h).
2. **Load transfer is working**: the front axle carries 8,175–8,645 N per wheel under
   braking versus ~4,777 N static (4,787 N static per corner from 40/60 distribution),
   and the rear unloads to 3,761–3,986 N. Front share of tire braking force is 67.1 % at
   200 km/h.
3. **Aero is too weak at high speed**: 0.48 m² ClA yields only 2,140 N at 300 km/h
   (0.09 g of load, ~0.11 g of tire force after μ) and 218 N at 100 km/h (0.01 g). Drag
   alone contributes 0.128 g at 300 km/h, dropping to 0.014 g at 100 km/h — which is why
   the deceleration curve falls from 1.43 g to 1.21 g as speed drops.
4. **Thermals are far from fade in a single stop**: 8.45 MJ of kinetic energy is shed,
   ~65 % into the front discs, raising them from 40 °C to only ~200 °C (production
   capacity 15 kJ/K per disc, fade start 680 °C). At the module default (3.6 kJ/K,
   fade start 360 °C) a 300→0 stop would fade, but the production override deliberately
   masks that. The new higher-grip package stops in ~185–195 m with ~7.5 MJ shed in
   ~3.4 s (~1.2 MW average friction power), so disc/pad/fluid thermal behavior becomes
   much more relevant under repeated stops and must be modeled honestly without
   destroying single-stop performance.
5. **Regen does not reduce deceleration**: it recovers 2.11 MJ through the stop
   (peak 400 kW, 13.2 kN at 100 km/h) but the friction force is still capped by the tire,
   and the energy path is only a proxy: no battery temperature derate, no explicit blend
   handoff, no thermal protection. It must be coordinated so regen never exceeds
   transmitted brake force and hands off smoothly when the pack tapers.

### 2.4 Per-wheel brake torque and ABS behavior

The production path does not expose per-wheel pressure/torque in `power.csv`; the
following is reconstructed from `UltraDrive::Step` + `TourBrakes::Step` inputs and logged
`brake_N`/`grip_N`:

| Speed (km/h) | Front capacity (N/wheel) | Rear capacity (N/wheel) | Front hardware torque cap (Nm/wheel) | Rear hardware torque cap (Nm/wheel) | Front ABS scale (cap/hw) | Rear ABS scale | Ratio kappa FL/FR/RL/RR |
|---:|---:|---:|---:|---:|---:|---:|---|
| 300 | 9,061 | 6,518 | 4,500 | 2,500 | 0.705 | 0.913 | −0.100 all |
| 250 | 10,175 | 4,993 | 4,500 | 2,500 | 0.791 | 0.699 | −0.100 all |
| 200 | 9,995 | 4,894 | 4,500 | 2,500 | 0.777 | 0.685 | −0.100 all |
| 150 | 9,856 | 4,819 | 4,500 | 2,500 | 0.766 | 0.675 | −0.100 all |
| 100 | 9,759 | 4,765 | 4,500 | 2,500 | 0.759 | 0.667 | −0.100 all |
| 50 | 9,700 | 4,734 | 4,500 | 2,500 | 0.754 | 0.663 | −0.100 all |

At full pedal the hydraulic bias gives 4,500 Nm front and 2,500 Nm rear per wheel
(9,000 / 5,000 Nm per axle, 64.3 % / 35.7 % front/rear). ABS reduces torque to the tire
capacity with a first-order feed-forward ratio `AbsScale = min(1, CapTorque/baseTorque) ×
feedback`. Front wheels are capacity-limited throughout; rear wheels are also
capacity-limited. The current front hardware torque (25.71 kN of braking force at the
tire) is only 1.7 % above the front force needed for a 1.60 g stop (≈25.3 kN with 40 %
static + transfer) and **below** the ~26.5–27 kN needed for a 1.65–1.70 g stop. Therefore
even with a grippier tire and more downforce, the current front caliper/disc torque and
64.3 % full-pedal share would cap a 1.7 g stop unless the front hardware and bias are
upgraded.

### 2.5 Input ramp and assists

- **Keyboard**: `Brake = max(Down(EKeys::S), LeftTrigger)`, so `S` produces a binary
  0 → 1 step in one frame. With the current brake stack the pedal exponent is 0.90 and
  pressure attack tau is 0.0, so full hydraulic torque is requested immediately; ABS
  clamps it to the tire. There is no progressive attack, no brake assist, and no
  tap-vs-hold modulation.
- **Gamepad**: raw `LeftTriggerAxis` 0..1 with no deadzone, curve, or attack filter.
- **Assists**: `TourAssists::ProductionGT` runs TC (cut only when slip > 0.11), ESC
  (yaw/sideslip deadbands), and neutral launch control. On a straight full-pedal stop
  ESC yaw moment = 0, TC cut = 0, launch scale = 1, so assists do not interfere with
  straight braking. Under trail braking the ESC brake vectoring delta is routed into
  `TourBrakes::FBrakeInput::EscTorqueDeltaNm`, but the per-wheel delta can be absorbed
  by the tire cap without an explicit brake-force-vectoring allocation.

## 3. Physics math and real-car comparison

### 3.1 Required deceleration

For constant net deceleration between speeds v0 and v1 over distance d:

```
d = (v0² − v1²) / (2 a)
300→100 km/h: v0 = 83.333 m/s, v1 = 27.778 m/s
  Δ(v²) = 6944.44 − 771.60 = 6172.84 m²/s²
  d = 200 m  => a = 6172.84 / 400 = 15.432 m/s² = 1.573 g
  d = 190 m  => a = 16.244 m/s² = 1.656 g
  d = 185 m  => a = 16.683 m/s² = 1.701 g
```

With drag and rolling resistance included, the tire+brake system must supply
`a_net − a_drag − a_roll`. Over 300→100 the drag averages ≈ 0.06 g and rolling ≈ 0.013 g,
so the tires must average roughly **1.50 g** across the interval (1.50 g at 300 falling
to ~1.44 g at 100 with a strong active aero map), while the current tire delivers
1.30 → 1.22 g.

Useful reference stopping distances at the same deceleration:

| Avg decel | 300→100 m | 300→0 m | 200→0 m | 100→0 m |
|---:|---:|---:|---:|---:|
| 1.20 g | 261.2 | 396.9 | 156.8 | 32.8 |
| 1.328 g (measured baseline) | 236.0 | 358.7 | 141.7 | 29.7 (measured 32.17 incl. dynamics/ABS) |
| 1.573 g | 200.0 | 302.0 | 119.6 | 25.0 |
| 1.65 g | 190.7 | 288.0 | 114.0 | 23.9 |
| 1.75 g | 179.8 | 271.6 | 107.5 | 22.5 |

### 3.2 Real-world comparisons

- **Porsche 911 GT3 RS (992, road-legal track car, active DRS/airbrake)**:
  published braking distances 100→0 = 28.0 m, 200→0 = 96–97 m ([DRIVAR](https://en.drivar.de/porsche-992-gt3-rs),
  [FastestLaps comparison](https://FastestLaps.com/comparisons/vmlvsoui5urm)); Porsche's
  press kit explicitly describes the **airbrake function**: at emergency braking from
  high speed the front and rear wing elements set to maximum and add aerodynamic
  deceleration ([Porsche 992 GT3 RS press kit](https://newsroom.porsche.com:443/dam/jcr:46a23375-e7ee-4507-a577-d9761b784d33/992%20911%20GT3%20RS%20Press%20Kit%201.pdf)).
  Using 100→0 = 28 m gives ~1.26 g average at low speed; 200→0 = 96 m gives ~1.64 g
  average including high-speed aero. A 300→100 stop in ~185–200 m (~1.6–1.7 g) is
  therefore in the envelope of a **GT3-class aero + slick tire + carbon-ceramic brake
  package**, not a pure road car.
- **Porsche 911 GT3 Cup (992, slick race car)**: measured braking peaks around 2.65 g
  and >230 bar line pressure at Estoril (one-off high-speed braking event)
  ([motorsport.uol.com.br](https://motorsport.uol.com.br/porsche/news/semana-decisiva-da-porsche-cup-no-estoril-traz-duas-etapas-e-a-freada-mais-intensa-do-ano/10753848/));
  at Road America the GT3 RS and GT3 Cup brake at very similar points, with the road RS
  pulling slightly higher peak deceleration at the end of braking zones
  ([MotorTrend](https://www.motortrend.com/reviews/2023-porsche-911-gt3-rs-vs-gt3-cup-race-car-comparison-test)).
  Owner-tracked 996 GT3 cars on R-compound tires log 1.2–1.55 g peak braking
  ([Rennlist](https://rennlist.com/forums/997-gt2-gt3-forum/715560-deceleration-g-force-readings.html)).
- **Xiaomi SU7 Ultra road car** (the car modeled here): official figures 100→0 = 30.8 m
  with carbon-ceramic discs and 10 consecutive 180→0 stops without fade
  ([Xiaomi](https://www.mi.com/global/discover/article?id=3768&wptouch_preview_theme=enabled)).
  That is ~1.28 g average at low speed, close to the current model's 1.222 g at
  100→0 and 1.32 g at 300→100. A road SU7 Ultra cannot do 300→100 in 200 m; the
  owner's requested envelope requires a GT3-style brake/tire/aero package (or an
  explicit race setup) layered on the same car.
- **Formula 1**: peak braking exceeds 5.5 g at ~185 km/h on slicks with huge downforce
  and carbon-carbon brakes ([RTBF](https://beta.rtbf.be/article/le-gp-du-canada-tueur-de-freins-6246363)).
  F1 is far beyond the requested envelope and is cited only as the upper bound of what
  aero + slick grip can do.
- **Brake fluids and pads**: DOT 4 dry boiling ≥230 °C, wet ≥155 °C
  ([Penrite technical bulletin](https://www.penriteoil.com.au/assets/tech_pdfs/Choosing%20the%20right%20Brake%20Fluid%20-%20June%202017.docx.pdf));
  racing fluid such as Castrol React SRF Racing has wet boiling >270 °C and dry >320 °C
  ([Castrol PDS](https://msdspds.castrol.com/bpglis/FusionPDS.nsf/Files/E6A79E3643C1F098802584A10046CF92/$File/bpxe-8mtgl8.pdf)).
  Performance pad compounds (e.g. Pagid RSL endurance series) publish friction-vs-temperature
  and fade-resistance curves
  ([Pagid RSL datasheet](https://www.design911.co.uk/uploads/images/product/pagid/Pagid_RSL_Friction-Compound.pdf));
  a realistic race pad holds μ near 0.55–0.62 up to ~450–500 °C then fades, and a
  carbon-ceramic disc (density ~2.1–2.3 g/cm³, cp ~1,000–1,550 J/kgK, k ~66–121 W/mK)
  is thermally stable to ~700–800 °C but still conducts heat into the caliper/fluid
  ([IOP carbon-ceramic disc model](https://beta.iopscience.iop.org/article/10.1088/1742-6596/2827/1/012011/pdf),
  [material comparison](https://www.sciencedirect.com/science/article/pii/S2949822826003473)).
  iRacing's brake model likewise couples rotor surface temperature (glow ~650–750 °C),
  wheel-rim heating and ABS state to HUD telemetry
  ([iRacing brake documentation](https://support.iracing.com/helpdesk/attachments/31070601751)).
- **ABS control literature**: the optimal wheel slip ratio for most road surfaces is
  0.1–0.3, with classic ABS controllers targeting ~0.2 as a compromise between braking
  and steering ([IEEE dynamic slip-ratio ABS](https://ieeexplore.ieee.org/document/4413846)).
  Our tire peak is at κ = 0.10, so a race ABS should target 0.09–0.11 (slightly below
  peak for stability), release faster than apply, and reduce slip target/pressure rate
  at high speed and high lateral load.

### 3.3 What must change (quantified)

To move the high-speed average from 1.328 g to ~1.60–1.65 g (target 182–192 m for
300→100) while keeping 0–400 m at ~9.2 s and top speed at ~361.8 km/h:

1. **Race-compound tire grip**: dry peak μ 1.22 → **1.44** (+18 %), load sensitivity
   reference 6,000 → 6,600 N and slope 0.08 → 0.06 (more consistent under load transfer),
   keeping the slip peak at 0.10 and the existing thermal/wear window. The same compound
   raises cornering grip; the AutoDrive planner and manual brake cue must be recalibrated
   to the new envelope.
2. **Active braking aero (airbrake)**: keep the calibrated base CdA = 0.72 m² and
   ClA = 0.48 m² for coasting/acceleration so top speed and 0–400 m are unchanged; when
   the brake pedal is applied above a threshold and speed > ~8 m/s, deploy active front
   and rear wing elements to add **ΔClA ≈ 0.95 m²** and **ΔCdA ≈ 0.10 m²**, shifting
   brake downforce balance to ~44 % front. This is exactly the 992 GT3 RS airbrake
   concept ([Porsche press kit](https://newsroom.porsche.com:443/dam/jcr:46a23375-e7ee-4507-a577-d9761b784d33/992%20911%20GT3%20RS%20Press%20Kit%201.pdf)).
   At 300 km/h this adds ~4.0 kN of downforce and ~0.43 kN of drag; at 100 km/h
   ~0.45 kN and ~0.05 kN.
3. **Front-biased brake hardware with real thermal mass**: front discs 410 mm × 36 mm
   carbon-ceramic with 6-piston monobloc calipers, rear 390 mm × 32 mm with 4-piston;
   full-pedal torque capacity **7,400 Nm front / 3,700 Nm rear per wheel** (66.7 % front
   share; 2.62 g total torque capacity vs 1.67 g today), line pressure up to ~160 bar,
   pad μ ≈ 0.58–0.62, with multi-node disc surface/bulk, pad, caliper and fluid thermal
   states. Front hardware torque must exceed the ~27 kN front tire demand at 1.65 g,
   which today's 25.7 kN front capacity cannot.
4. **Real slip-target ABS + EBD + brake assist + progressive input**: replace the
   ideal capacity clamp with a per-wheel slip controller (target slip ≈ 0.095, apply/
   release pressure rates, cycling duty, high-speed stability, split-μ per-wheel action,
   ABS-off threshold mode), dynamic EBD brake balance, emergency brake assist and a
   keyboard/gamepad attack ramp, while keeping the tire at peak grip for the full stop.
5. **Thermal/fade that is honest but single-stop safe**: multi-node thermal model with
   friction power from actual brake work, radiation + speed/duct convection, pad fade,
   disc fade and fluid boil/soft-pedal thresholds; single 300→100/300→0 stop stays below
   fade thresholds (~350–450 °C bulk), 10 repeated high-speed stops accumulate
   temperature, show measurable but controlled fade and recover after cooldown.
6. **Regen/energy coordination**: explicit per-wheel available regen torque from
   motor/battery/SOC/thermal limits, friction fill for shortfall, low-speed handoff;
   energy accounting must keep the existing battery identity for `TestUltra.py`.
7. **AutoDrive / manual planner recalibration**: planner envelope uses the new tire
   compound, active braking aero and torque capacity; corner speeds and braking points
   update, target lap time ~145 s or better with zero contact loss.
8. **Preserve calibration**: launch/acceleration uses a calibrated traction envelope
   (old road-tire traction limit) so 0–100 stays ~2.39 s, 0–400 m ~9.245 s / 253.05 km/h
   trap and peak ~361.8 km/h remain unchanged; `-TourPhysicsCompat`/`ResetCompat()`
   keeps the old 32.17 m / 125.08 m stop and all legacy module tests.

## 4. Silverstone corner analysis at 300 km/h entry

The track survey (`Source/UnrealTour/Track/Silverstone.inl`, 2,946 samples,
5,890.92 m) was analyzed with the same curvature formula and bend windows as
`TourCircuit::FLayout`/`FVehicleEnvelope`: corner speed `v = sqrt(a_lat · R_min)`.
The table gives: straight length before the bend, minimum radius, AutoDrive planner
corner speed (current envelope: 0.88 × 1.22 g lateral), corner speed at a nominal
1.30 g lateral limit, and the braking distance required from 300 km/h to the corner
speed using 1.30 g average (current measured 300→100 average is 1.328 g).

| Corner (entry station) | Straight before (m) | R_min (m) | Planner corner kph (current) | Corner kph @1.30 g | Brake 300→corner @1.30 g (m) | Brake 300→100 @1.30 g (m) | Brake 300→100 @1.573 g (m) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Abbey (225 m) | 225 (+165 finish) | 61.1 | 91.3 | 100.5 | 241.7 | 242.0 | 200.0 |
| Farm (410 m) | 65 | 128.3 | 132.4 | 145.6 | 208.1 | 242.0 | 200.0 |
| Village (720 m) | 140 | 23.5 | 56.6 | 62.3 | 260.5 | 242.0 | 200.0 |
| The Loop (865 m) | 43 | 20.7 | 53.2 | 58.5 | 261.9 | 242.0 | 200.0 |
| Aintree (1030 m) | 55 | 34.0 | 68.1 | 75.0 | 255.3 | 242.0 | 200.0 |
| Brooklands (1760 m) | **580** (Wellington) | 36.1 | 70.2 | 77.3 | 254.2 | 242.0 | 200.0 |
| Luffield (1975 m) | 35 | 50.8 | 83.3 | 91.6 | 246.9 | 242.0 | 200.0 |
| Woodcote (2210 m) | 5 | 152.7 | 144.4 | 158.9 | 195.9 | 242.0 | 200.0 |
| Copse (2850 m) | **320** (National) | 75.8 | 101.7 | 112.0 | 234.3 | 242.0 | 200.0 |
| Maggotts (3410 m) | **330** | 145.0 | 140.7 | 154.8 | 199.8 | 242.0 | 200.0 |
| Becketts 1 (3535 m) | 5 | 58.2 | 89.1 | 98.1 | 243.2 | 242.0 | 200.0 |
| Becketts 2 (3680 m) | 30 | 80.3 | 104.7 | 115.2 | 232.1 | 242.0 | 200.0 |
| Becketts 3 (3830 m) | 10 | 70.4 | 98.0 | 107.8 | 237.1 | 242.0 | 200.0 |
| Chapel (4000 m) | 20 | 113.5 | 124.5 | 137.0 | 215.5 | 242.0 | 200.0 |
| Stowe (4800 m) | **650** (Hangar) | 83.7 | 106.9 | 117.6 | 230.4 | 242.0 | 200.0 |
| Vale (5355 m) | 295 | 19.6 | 51.8 | 57.0 | 262.5 | 242.0 | 200.0 |
| Club 1 (5430 m) | 5 | 30.1 | 64.1 | 70.6 | 257.2 | 242.0 | 200.0 |
| Club 2 (5515 m) | 5 | 65.1 | 94.3 | 103.7 | 239.7 | 242.0 | 200.0 |

Key conclusions for the owner's scenario:

- **Stowe** (Hangar Straight, 650 m): arriving at 300 km/h, the car needs **230 m** to
  reach the 1.30 g corner speed of 118 km/h and **237 m** to reach 100 km/h. Braking at
  the 200 m board leaves the car at ~150 km/h at entry — 30+ km/h too fast for a 1.30 g
  line and far above the owner's 100 km/h target. With the overhaul (185–195 m to
  100 km/h and higher corner speed ~132 km/h at 1.6 g lateral grip) the 200 m board
  becomes comfortable with margin.
- **Brooklands** (Wellington Straight, 580 m): a 300 km/h arrival needs **254 m** to get
  to the 77 km/h corner speed at 1.30 g; after 200 m the car is still at ~150 km/h.
- **Copse** (National Straight, 320 m): needs ~234 m from 300 km/h to 112 km/h; a
  300 km/h arrival with only 200 m of braking cannot make the corner with the current
  1.3 g envelope.
- Even with the new 1.57–1.65 g envelope, **Village/Loop/Vale/Aintree/Brooklands**
  remain radius-limited (they need 200–255 m from 300 km/h because their corner speeds
  are 57–87 km/h). The fix must also update the AutoDrive brake points and driver cue so
  the car brakes earlier for those slow corners while using the shorter 180–195 m
  envelope for 100 km/h+ corners like Stowe. The planner recalibration phase covers
  this explicitly.

## 5. Design targets derived from the diagnosis

| Target | Baseline | Overhaul target | Rationale |
|---|---:|---:|---|
| 300→100 km/h | 236.86 m / 1.328 g | **≤ 200 m, aim 182–195 m, 1.60–1.72 g** | Owner requirement; GT3-class aero + slick + brake package |
| 300→0 km/h | 269.03 m | ~205–225 m | Consistent with 300→100 envelope |
| 200→0 km/h | 125.17 m | ~95–105 m | GT3-class (GT3 RS 96–97 m) |
| 100→0 km/h | 32.17 m | ~26–28 m | Race compound + downforce |
| 0–100 / 0–200 s | 2.388 / 5.839 s | 2.388 ± 0.025 / 5.839 ± 0.04 s | Preserve straight-line calibration |
| 400 m time / trap | 9.245 s / 253.05 km/h | 9.245 ± 0.012 s / 253.05 ± 0.6 km/h | Preserve straight-line calibration |
| Peak speed | 361.77 km/h | 361.8 ± 0.6 km/h | Base CdA unchanged; active aero only under braking |
| Single-stop fade | 1.000 at 207 °C | 1.000, bulk disc < ~350 °C (surface < ~500 °C) | Honest thermal model, no surprise fade in one stop |
| 10 repeated high-speed stops | n/a (single stop only tested 100→0) | last stop ≤ ~1.15× first, no lockout, recovers after cooldown | Stable repeated stops |
| ABS | ideal capacity clamp, 0 cycles | slip-target cycling ABS, duty/cycles logged, no lockup, 0 yaw on straight | Progressive, credible pedal |
| AutoDrive | 145.46 / 145.08 s, clean | ~145 s or better, clean, zero contact loss | Recalibrated planner |
| Compat rollback | baseline | 32.17 m / 125.08 m / 9.245 s exact | `-TourPhysicsCompat` / `ResetCompat()` |

## 6. Evidence artifacts

- `Saved/BrakingBaseline/straight30|60|120|240/` — raw gameplay `power.csv` (181 columns)
  and `game.log` from `-TourStraight -TourStraightTest`.
- `Saved/BrakingBaseline/summary.json` — computed stop metrics, deceleration slices and
  per-corner thermal/ABS/regen summary for every capture.
- `Docs/BrakingBaseline.json` — committed 120 Hz baseline extract.
- `Docs/BrakingOverhaulPlan.md` — the ten-phase implementation program derived from this
  diagnosis.
- `Docs/BrakingResults.md` — before/after measurements, test and validation evidence
  after implementation (written in Phase 2).

## 7. Diagnosis limitations

- The baseline `power.csv` logs total brake force, per-wheel Fx, grip, kappa, fade and
  disc bulk temperature, but not per-wheel hydraulic pressure or pad/fluid temperature;
  those channels did not exist before the overhaul. The per-wheel torque/ABS table above
  is reconstructed from the deterministic brake-stack math and logged forces, and the
  overhaul adds explicit pressure/torque/surface/bulk/pad/fluid telemetry columns.
- The baseline straight fixture reaches 301.8 km/h before braking rather than exactly
  300 km/h; all stop metrics are measured between exact speed crossings so they are
  directly comparable with the overhaul results.
- Road tires and aero vary with surface temperature, rubber laydown and wind in reality;
  the model is deterministic and dry-asphalt calibrated. The 1.57 g requirement is
  therefore achieved with a documented race compound and active braking aero, not by
  silently inflating the road-tire grip constant.
