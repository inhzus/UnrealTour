# RFC: AI 3.0 — Holistic Multi-Dimensional FIA GT3 Racecraft Architecture

- **Document ID:** `RFC-AI-3.0-Racecraft`
- **Status:** Proposed (Architecture & Cross-Team Review)
- **Owner / Lead Team:** `ai` (Cross-Team Touchpoints: `physics`, `infra`)
- **Target Branch:** `orca/ai-3.0-rfc` (branched from `origin/main` `0a6702b`; docs-only RFC, zero runtime code changes)
- **Benchmark Targets:** Real FIA GT3 (GT World Challenge Europe / Spa 24h) & Gran Turismo Sophy racecraft principles, evaluated across **Silverstone GP (5,891 m, 18 bends, 11.1 m relief)**, **Spa-Francorchamps (7,004 m, 19 bends, 102.2 m relief)**, and future `FTourCircuitSurvey`-backed circuits.

---

## Executive Summary

AI 2.0 (`orca/ai-2.0-b` through `481c4de`) solved UnrealTour's foundational solo driving, downshift jerk, 3D elevation planning, and 0-contact pack stability problems. However, the Item 143 multi-car racecraft audit revealed a structural ceiling in AI 2.0's reactive pairwise architecture:

| Metric (Item 143 Audit — Silverstone & Spa GT3 Packs) | AI 2.0 Observed | FIA GT3 / AI 3.0 Target |
|---|---|---|
| Completed genuine on-track overtakes (20 races) | **0 / 20 (0%)** | **>= 4–10 clean overtakes / 3-lap 8-car race** |
| Single-file train occupancy | **99.2% – 100%** | **<= 75% (sustained multi-line & 2-wide combat)** |
| Median inter-car lateral line divergence | **9.1 – 12.3 cm** | **>= 0.45 – 1.20 m natural geometric spread** |
| Active defensive maneuvers | **Near-zero (~0%)** | **>= 15% of threatened corner approaches** |
| Safety & stability (contacts / walls / `contactLoss`) | **0 / 0 / 0** | **0 / 0 / 0 (strictly preserved)** |

An incremental AI 2.5 threshold tune cannot solve this because AI 2.0's racecraft sterility is **architectural**:
1. **Braking-Zone Overtake Lockout:** `TourRaceSession.cpp:693-715` forcibly zeroes `HoldTimerS` and cancels every pass condition the moment `AheadAccelClamped < -1.2 m/s²`, while widening `EffectiveInlineM` to `~3.95 m` and triggering `bConvergingLaterally` out to `7.5 m` lateral separation.
2. **Punitive Off-Line Deceleration Approximation:** `TourRacingDriver.cpp:1013-1044` applies a flat `0.68x` straight-line braking capacity multiplier from `108 m` out (`SafeBrakeDecelMps2`), forcing an inside-passing car to brake **60–95 m too early** instead of solving the actual displaced geometric arc and friction-ellipse approach.
3. **Single-Scalar Curvature Blindness:** `TourModeRace.cpp:283-295` collapses the road ahead into a single `max(|K|)` scalar, giving the AI zero awareness of straight-braking-exit chains, switchback leverage, or linked S-bend risk.
4. **No Predictive Trajectory Safety:** Without 2–4 s kinodynamic trajectory prediction `(s(t), n(t), v(t))`, AI 2.0 relies on conservative static lockout walls (`bInMidCorner`, `bSlowHairpinDoorWedge`, `bCornerWedgeTrailing`) to keep 0 contacts — which simultaneously kills wheel-to-wheel racing.
5. **Clone-Rail Homogeneity:** Two near-identical profiles (`ApexHunter` vs `PrecisionPace`, `ExitCurvatureWeightDelta = ±0.10`) solved through the same TUMFTM QP converge to within `~10 cm`, with zero pressure-induced execution variance and zero coupling to Step 13 `TourTireMF62` 3-zone tire thermals.
6. **Non-Functional Defense:** `TourRaceSession.cpp:950-980` only defends in a razor-thin `11–24 m` window requiring `AbsUpK ∈ (0.0018, 0.0045)` (which excludes actual straights!) and shifts by only `0.59–0.69 m` — leaving the inside wide open.

**AI 3.0** replaces this reactive heuristic layer with a **six-pillar, modular, physics-faithful racecraft architecture** under `Source/UnrealTour/AI/`:
1. **Multi-Corner Tactical Horizon & Strategic Planning** (track-agnostic 2–3 corner chain graph from `FTourCircuitSurvey`, overtake opportunity valuation, realistic 65–70 m decaying GT3 wake + front-biased dirty-air model, stint/lap-phase strategy).
2. **360° Dynamic Occupancy, Corridor Graph & 2–4 s Kinodynamic Trajectory Prediction** (continuous TTC, lateral overlap probability, exact off-line feasible arc speed, and true 2-wide / 3-wide lane partitioning).
3. **Full FIA GT3 Offensive & Defensive Maneuver Engine** (utility + game-theoretic tactical state machine covering 6 offensive plays, 4 defensive plays, and a formal FIA Rules of Engagement contract).
4. **Clone-Rail Elimination** (orthogonal 6-axis Driver DNA vector, V-line vs U-line vs dirty-air escape trajectory families, physics-grounded human micro-mistakes under sustained pressure/heat, and Step 13 MF6.2 3-zone thermal coupling).
5. **Clean Modular C++ Decomposition** (breaking the 2,500-line `TourRacingDriver.cpp` + `TourRaceSession.cpp` monolith into 6 focused modules with strict zero-heap-per-tick and CPU latency budgets for 8–16 car grids).
6. **Phased Delivery (`3.0-A` / `3.0-B` / `3.0-C`) & Unforgiving CI Gates (`R1–R8`)** verified by `Tools/AI3Diag.py` and UE Automation Tests.

> **Physics Realism Invariant (Non-Negotiable):** AI 3.0 NEVER uses arcade 95 m+ slipstreams, artificial rubber-banding, speed multipliers, or scripted crashes. Effective aerodynamic tow is strictly bounded to realistic FIA GT3 wake physics (**65–70 m smooth decay, strongest at 15–50 m**, with physical lateral wake-width geometry and asymmetric front-biased dirty-air downforce washout). Every overtake and defensive stand emerges from authentic motorsport geometry, braking physics, tire thermals, and multi-corner racecraft.

---

## 0. Current Codebase Audit & Structural Bottlenecks

A line-level audit of UnrealTour's current AI, track, and vehicle physics stack identifies exact strengths to preserve and bottlenecks to replace:

| Subsystem | Current Implementation (`file:line`) | Strengths to Preserve | Structural Bottleneck for Multi-Car Racecraft |
|---|---|---|---|
| **Line & Speed Planner** | `TourBrakePlanner.cpp:415-720` (`SolveOutInOutLine`, `SolveSpeedProfile`) | Fast cyclic-banded SQP/PDAS TUMFTM min-curvature solver; full 3D `Grade` & `VerticalCurvInvM` support (Spa 102.2 m relief); bit-deterministic. | Produces a single rigid optimal rail per car; no precomputed multi-line corridor families (`V-Line`, `U-Line`, `Inside-Lane`, `Outside-Lane`); no corner-chain strategic graph. |
| **Low-Level Controller** | `TourRacingDriver.cpp:860-1405` (`FRacingDriver::Drive`) | Single-stage steering bandwidth (no 7 Hz lag), curvature feedforward + understeer gradient, Stanley + countersteer, zero brake/throttle deadzone overlap, pre-downshift advisory (`ComputeAdvisoryShift`). | 1,419-line monolith; crude `InsideRadiusLossFactor = 1.25` + `0.68x` straight braking penalty (`L1013-1044`); zero awareness of `TourTireMF62` 3-zone tire temperatures/grip; static `MaxRacecraftLatM = 3.50/3.75 m` clamp ignores actual road width (`7.2–8.6 m` half-width). |
| **Multi-Car Racecraft** | `TourRaceSession.cpp:477-986` (`EvaluateRacecraft`) & `TourModeRace.cpp:247-305` | Launch corridor (`0–130 m`), wrap-safe station math, standings, `AeroDraft` plumbing into `ATourDriver::TireState`. | Pairwise greedy (`ClosestAhead`/`ClosestSide`/`ClosestBehind`); `UpcomingK` is a single scalar; `bAheadBraking` kills every pass attempt; `EffectiveInlineM` & `bConvergingLaterally` lock cars into single file; defense window misses straights and only shifts `0.6 m`. |
| **Aerodynamics** | `TourAero.h:106-111`, `TourAero.cpp:113, 146-152, 207-227` | Pure SI deterministic `Evaluate()`; `DraftStrengthAtGap()` already exists; GT3 `CdA = 0.95`, `ClA = 2.40`, `FrontBalance = 0.39`. | `DraftSenseRangeM = 48.0 m` cuts off valid 50–70 m GT3 tow; `DraftDownforce` applies a uniform `-14%` to front & rear equally, missing real GT3 **front-splitter-biased dirty-air washout** (~18–20% front vs ~8–10% rear). |
| **Tire Physics (Step 13)** | `TourTireMF62.h:290-463`, `UltraDrive.h:291-294`, `UltraDrive.cpp:1694-1727` | Full Pacejka MF6.2 + 3-zone (`Inner/Mid/Outer`), `FlashC[3]` (`tau = 1.5 s`, overheat onset `125 °C`), `CarcassC`, `GasRimC`, `PressureKPa`, `EffectiveGripScale` already live in `VS.Thermal3Zone[4]` and `FOutput::Wheel[4]`. | **Completely unread by AI.** `FRacingDriver` drives identically on `72 °C` fresh slicks, `90 °C` optimal slicks, or `135 °C` blistered flash-overheated front tires. |
| **Track Survey** | `TourCircuitSurvey.h:59-136`, `TourTrackRegistry.cpp:18-320` | Immutable 3D `FTourCircuitSurvey` with `Bends` (`EntryCm`, `ExitCm`, `SignedAngleRad`, `MinRadiusM`), `HalfWidthsCm`, `LeftWallsCm`, `RightWallsCm`, `Grade`, `CamberRad`, `VerticalCurvInvM`. | Survey exposes raw `Bends[]` only; no precomputed **Corner-Chain Tactical Topology** (straight lengths, braking energy, linked-complex grouping, passing-zone score). |

---

## 1. Dimension 1: Multi-Corner Tactical Horizon & Strategic Planning

Real FIA GT3 drivers never evaluate a corner in isolation. Entering La Source (Spa T1), a driver is already optimizing exit speed for the 1.8 km climb through Eau Rouge/Raidillon onto Kemmel Straight; entering Brooklands (Silverstone T6), a driver evaluates whether to attack immediately on the inside or stay wide to claim the inside line for Luffield (T7) and launch onto the National Pit Straight.

### 1.1 Track-Agnostic Corner-Chain Topology (`FTacticalCircuitGraph`)

Built once at `Plan()` time solely from `FTourCircuitSurvey` + the baseline `FRouteBrakePlan` (**zero hardcoded corner names or station indices**; works identically on Silverstone, Spa, and any future circuit):

1. **Segment Extraction:** Partition the closed loop into alternating **Straights** (`|K| < 0.0022 m⁻¹` for `>= 45 m`) and **Corners** (merged from `FTourCircuitSurvey::Bends` plus curvature peaks where `|K| >= 0.0022 m⁻¹`, grouping consecutive bends separated by `< 110 m` into a **Linked Complex** such as Maggotts–Becketts–Chapel, Brooklands–Luffield, Les Combes–Malmedy, Eau Rouge–Raidillon, or Bus Stop).
2. **Per-Corner Physics Metadata (Computed Automatically from `FRouteBrakePlan`):**
   - `EntryStationM`, `BrakePointM`, `ApexStationM`, `ExitStationM`, `TurnSign` (`+1` right, `-1` left).
   - `PrecedingStraightM`, `FollowingStraightM`: arc lengths of approach and exit full-throttle zones.
   - `EntrySpeedMps`, `MinApexSpeedMps`, `BrakingEnergyJPerKg = 0.5 * (V_entry² - V_apex²)` and `BrakingDistM`.
   - `MinUsableWidthM`: minimum asphalt width across `[BrakePointM - 40 m, ExitStationM + 30 m]` minus `2 * CarWidth` — directly quantifies 2-wide / 3-wide feasibility.
   - `PeakAeroLatG`: `V_apex² * |K_apex| / g` — automatically identifies high-speed aero-committed sweepers (Eau Rouge/Raidillon, Maggotts, Blanchimont, Copse) vs heavy-braking passing zones (La Source, Les Combes, Bus Stop, Brooklands, Stowe, Vale/Club).
   - `bIsLinkedComplex`, `NextCornerSign`, `GapToNextCornerM`, `ComplexId`.

### 1.2 Multi-Corner Overtake Opportunity Valuation (2–3 Corner Horizon)

For every upcoming corner $c_0$ (and linked chain $c_0 \to c_1 \to c_2$ within `350–650 m`), the Tactical Planner computes a continuous **Overtake Opportunity Score** $U_{\text{pass}}(c_0) \in [0, 1]$ and **Exit-Leverage Score** $U_{\text{exit}}(c_0) \in [0, 1]$:

$$U_{\text{pass}}(c_0) = \operatorname{clamp}\Big(0.35\,\Phi_{\text{brk}}(E_{\text{brk}}) + 0.30\,\Phi_{\text{str}}(L_{\text{pre}}) + 0.20\,\Phi_{\text{wid}}(W_{\text{min}}) + 0.15\,\Phi_{\text{grade}} - P_{\text{aero}}(G_{\text{aero}}) - P_{\text{link}}(c_0, c_1),\; 0,\; 1\Big)$$

where:
- $\Phi_{\text{brk}}(E_{\text{brk}}) = \operatorname{smoothstep}(600, 2600, \tfrac{1}{2}(V_{\text{entry}}^2 - V_{\text{apex}}^2))$ rewards heavy-braking zones (e.g., Kemmel → Les Combes `265 → 100 km/h`, Hangar → Stowe `260 → 120 km/h`, Wellington → Brooklands, Bus Stop, La Source).
- $\Phi_{\text{str}}(L_{\text{pre}}) = \operatorname{smoothstep}(180, 750, L_{\text{pre}})$ rewards long tow-building straights.
- $\Phi_{\text{wid}}(W_{\text{min}}) = \operatorname{smoothstep}(9.5, 14.5, W_{\text{min}})$ rewards generous overtaking width.
- $P_{\text{aero}}(G_{\text{aero}}) = 0.75 \cdot \operatorname{smoothstep}(1.20, 1.65, G_{\text{aero}}) \cdot \operatorname{smoothstep}(45, 58, V_{\text{apex}})$ **automatically suppresses suicide lunges** into high-speed aero-committed corners (Eau Rouge/Raidillon, Maggotts–Becketts, Blanchimont, Pouhon entry) without a single hardcoded turn index!
- $P_{\text{link}}(c_0, c_1)$ evaluates **2-corner handover geometry**: if $c_1$ starts within `120 m` of $c_0$ with opposite turn direction (`TurnSign(c1) == -TurnSign(c0)`), an **Outside Sweep** at $c_0$ becomes the **Inside Track Position** for $c_1$ (high value for `OutsideSweep`), whereas a shallow inside dive at $c_0$ gets trapped on the outside of $c_1$.

Simultaneously, the **Exit-Leverage Score**:
$$U_{\text{exit}}(c_0) = \operatorname{smoothstep}(220, 900, L_{\text{post}}(c_0)) \cdot \operatorname{smoothstep}(25, 65, V_{\text{top}} - V_{\text{apex}})$$
tells a trailing car behind a defender at La Source, Aintree, Chapel, or Luffield: *"Do NOT waste 0.3 s fighting side-by-side through a low-percentage entry; square off the apex for a `+4 km/h` exit onto the upcoming 800 m straight and complete a clean tow pass into the next heavy braking zone!"*

### 1.3 Realistic FIA GT3 Slipstream Wake & Dirty-Air Physics (65–70 m Envelope)

Per the Owner's strict realism directive, AI 3.0 enforces authentic FIA GT3 aerodynamics (matching ACC / iRacing GT3 / GT7 Real and real telemetry from GT World Challenge Europe):

- **Longitudinal Wake Envelope (`<= 70 m` Hard Physics Range):**
  - Effective tow window: **`0 m` to `70 m`** bumper-to-bumper (~`0.0–1.0 s` at `250 km/h`), **strictly zero** beyond `70.0 m`.
  - Smooth distance decay calibrated to real GT3 wake measurements: strongest at **`15–50 m`** (peak drag reduction `~28–34%` at `<= 10 m`, `~18–24%` at `25 m`, `~9–13%` at `45 m`, tapering smoothly to `~2–4%` at `65 m` and `0%` at `70 m` via a $C^1$ cosine taper over `[58 m, 70 m]`).
  - Net straight-line tow gain on Kemmel / Hangar / Wellington: **`+4 to +8 km/h`** (`~0.12–0.22 s` closure per 800 m straight) — enough to draw alongside before the braking board when exiting within `0.6 s`, never an arcade slingshot from `95 m` back!
- **Lateral Wake-Cone Geometry:**
  - Wake half-width expands realistically with turbulent shear mixing:
    $$W_{\text{wake}}(d) = 0.5 \cdot W_{\text{lead}} + 0.25 + 0.028 \cdot d \quad (\text{capped at } 3.2\text{ m})$$
  - Lateral overlap uses a raised super-Gaussian across `|dn| / W_wake(d)` so moving `1.8–2.4 m` out of the lead car's slipstream sheds `> 75%` of the tow cleanly — rewarding **late pull-outs** timed right before the braking zone.
- **Asymmetric Front-Biased Dirty-Air Downforce Washout (Physics Hook):**
  - Real GT3 front splitters and diveplanes suffer far more from turbulent wake than the elevated rear wing. At normalized `DraftFactor = d ∈ [0, 1]`:
    - **Front downforce loss:** up to **`-19%`** (`DraftFrontDownforceLoss = 0.19`)
    - **Rear downforce loss:** up to **`-9%`** (`DraftRearDownforceLoss = 0.09`)
    - Net total downforce loss remains `~-13%` (preserving AI 2.0 total aero balance), while shifting aero balance `~2.4%` rearward — producing authentic high-speed understeer in Maggotts/Becketts, Copse, Pouhon, and Blanchimont!
  - **AI Dirty-Air Escape Line:** When following within `8–35 m` through a high-speed aero corner (`PeakAeroLatG > 1.25 g`) without an immediate pass window, AI 3.0 deliberately offsets **`0.7–1.4 m` laterally out of the wake** to feed clean air to the front splitter, preserve front tire surface temperatures, and carry stronger exit speed onto the following straight!
- **Timing-the-Pull-Out Policy:**
  - While on a straight (`L_to_brake > D_pullout`), stay tucked inside `|dn| <= 0.45 m` of the lead car to maximize tow (`Drafting`).
  - Compute `D_pullout(V, dV, |dn_target|) = V * t_lane_change + D_brake_margin` (typically **`55–110 m` before the braking board**, ~`0.9–1.6 s` lateral transition at `2.2–3.0 m/s`).
  - Read the defender's lateral velocity `dn_lead / dt` and position relative to the inside edge:
    - If defender stays on the racing line (leaving `>= W_car + 0.9 m` inside), execute **Late-Pull Inside Attack**.
    - If defender commits early to the inside (`Defending`), evaluate **Outside Sweep** vs **Switchback / Over-Under** rather than blindly driving into a closed door.

### 1.4 Strategic Patience, Race Phase & Pack Economics

`FTacticalContext` modulates tactical utility weights continuously without fake pace hacks:

| Race Phase / Context | Strategic Behavior |
|---|---|
| **Lap 1 Standing Start & Cold-Pack Survival (`TotalProgressM < 900 m`)** | Preserve launch corridors through T1 braking; raise 3-wide self-preservation threshold; widen side-by-side margin by `+0.25 m`; reject low-probability dives (`U_pass < 0.55`) until pack settles after the opening complex. |
| **Mid-Race Setup (`Lap 1+`, `LapsRemaining > 1`)** | Optimize multi-corner net time: if a pack battle is costing `> 0.6 s/lap` while a breakaway leader is `< 3.5 s` ahead, prioritize drafting and clean high-`U_pass` straight/braking passes over low-percentage mid-corner side-by-side scrubbing. |
| **Closing-Lap Urgency (`FinalLap` or `< 40%` of final lap remaining)** | Lower overtake commitment threshold by `15–20%`, increase defensive assertiveness (`+0.20`), and unlock full thermal tire budget (accepting higher `FlashC` to complete a last-lap move into Stowe/Vale/Club or Bus Stop). |
| **Thermal Recovery Mode (`MaxFlashC > 122 °C` or `MeanTreadC > 103 °C`)** | Prioritize dirty-air escape offset, reduce late-braking aggression slightly (`-0.025 BrakeUse`), and favor smooth exit-traction switchbacks until front/rear rubber cools back into the `75–102 °C` Pirelli DHE sweet spot. |

---

## 2. Dimension 2: 360° Spatial Awareness, 2-Wide / 3-Wide Pack Geometry & 2–4 s Predictive Trajectory Safety

AI 2.0's core safety dilemma was: *"Either enforce huge static lateral lockouts that prevent collisions (and prevent overtakes), or relax lockouts and cause contacts."* AI 3.0 breaks this dilemma completely with **continuous 360° occupancy tracking and 2–4 s kinodynamic trajectory prediction**.

### 2.1 Unified 360° Dynamic Occupancy & Corridor Graph (`FSpatialField`)

Each tick, `TourAISpatialField` builds a fixed-capacity, zero-allocation **360° Frenet Spatial Neighborhood** around `Ego` covering all rival cars within `[-65 m, +140 m]` longitudinally (up to `MaxTrackedNeighbors = 12` closest cars, supporting 8-car and 16-car grids seamlessly):

1. **8-Sector 360° Awareness:** Every nearby rival is classified continuously (not mutually exclusively) into angular/Frenet sectors:
   - `FrontCenter`, `FrontLeft`, `FrontRight` (ahead in current or adjacent lanes, `ds > L_comb`)
   - `AlongsideLeft`, `AlongsideRight` (any longitudinal overlap `|ds| <= L_comb + 0.8 m`)
   - `RearQuarterLeft`, `RearQuarterRight` (blind-spot rear-quarter overlap / dive threat, `ds ∈ [-(L_comb + 14 m), -L_comb]`)
   - `RearCenter` (mirror threat / slipstream attacker closing fast from behind, `ds ∈ [-45 m, -L_comb]`)
2. **Continuous Lateral Corridor Graph (`FCorridorSlice[K]`):**
   - At `K = 8` lookahead time horizons `t_k ∈ {0.0, 0.25, 0.5, 1.0, 1.5, 2.0, 3.0, 4.0}` seconds, project the track's legal asphalt interval `[LeftBound(s_k), RightBound(s_k)]` and subtract every predicted rival footprint `[n_j(t_k) - W_j/2 - margin, n_j(t_k) + W_j/2 + margin]`.
   - The remaining free intervals form a **Dynamic Free-Corridor Graph** (at most 4 disjoint open lanes per horizon slice: e.g., `Inside`, `Middle`, `Outside`).
   - A candidate maneuver is **geometrically feasible** if and only if a continuous, collision-free path of width `>= W_ego + 2 * ClearMargin(t_k)` connects `t_0` through `t_H`!

### 2.2 2–4 s Kinodynamic Trajectory Prediction & Continuous TTC

Instead of assuming rivals move at constant velocity or magically vanish at braking markers, `PredictNeighborTrajectory()` rolls every tracked neighbor forward over **`H = 3.5 s`** (`N_steps = 14`, `dt_pred = 0.25 s`, analytically vectorized with zero heap allocations):

- **Longitudinal Dynamics $s_j(t), v_j(t)$:**
  - Blend neighbor's observed acceleration `a_j(0)` (exponentially decayed with `tau = 0.45 s`) into the circuit's reference braking/cornering envelope `V_ref(s_j)` scaled by that car's observed pace ratio `rho_j = clamp(v_j(0) / V_ref(s_j(0)), 0.82, 1.06)`.
  - Crucially, this predicts **when the car ahead WILL brake** (`0.5–2.5 s` before it touches the pedal!) AND predicts **our own exact stopping curve alongside it** — eliminating the panic `bAheadBraking` cliff completely!
- **Lateral Dynamics $n_j(t), \dot{n}_j(t)$:**
  - Estimate each rival's lateral velocity $\dot{n}_j = \text{LPF}(\Delta n_j / \Delta t)$ and lateral intent (relaxing smoothly toward either the optimal racing line `n_opt(s)` or holding a committed defensive/side-by-side lane when overlapped with another car).
  - Model lateral uncertainty growth $\sigma_n(t) = \sigma_0 + 0.18 \cdot t$ (capped at `0.55 m`) to compute a smooth **Lateral Overlap Probability** $P_{\text{overlap}}(t)$ and **Minimum Separation Distance** $d_{\min}(t)$ between `Ego`'s candidate trajectory and every neighbor $j$.
- **Continuous Safety Metrics:**
  - `MinTTC_S`: earliest time $t \in [0, 3.5\text{ s}]$ where longitudinal and lateral inflated bounding boxes intersect (`99.0 s` if clear).
  - `MinClearanceM`: minimum lateral gap during any longitudinal overlap window.
  - `bBrakingZoneOverlapSafe`: true when Ego can brake to `V_corner_offline` on its assigned lane while maintaining `>= 0.55 m` door-to-door clearance and `>= 1.2 m` longitudinal buffer to any car *in the same lane*.
  - **Result:** If Ego has cleanly established a parallel lane (`|dn| >= W_comb + 0.55 m` with zero predicted lateral convergence), Ego is **NOT** capped by the rival car's braking speed! Both cars brake side-by-side into Stowe, Brooklands, Les Combes, or Bus Stop just like real GT3 drivers.

### 2.3 Exact Off-Line Feasible Arc Speed (Replacing AI 2.0's `0.68x` Penalty)

One of the single biggest blockers to overtaking in AI 2.0 is `TourRacingDriver.cpp:1013-1044`, where an inside-passing car suffers a flat `0.68x` straight-line braking capacity cut (`SafeBrakeDecelMps2`) starting `108 m` before the corner — making late-braking passes mathematically impossible!

AI 3.0 replaces this with an **Exact Displaced-Arc Coupled ggv Solver (`TourAITrajectorySolver`)**:
1. **Exact Displaced Path Curvature:** Given a smooth lane trajectory $n(s)$ transitioning into an `Inside` or `Outside` corridor at an upcoming corner, compute the actual 2D displaced points $\mathbf{p}(s) = \mathbf{c}(s) + n(s)\,\hat{\mathbf{n}}(s)$ across `[0, 180 m]` at `6 m` resolution (30 points, `< 15 µs` CPU) and evaluate exact discrete curvature $\kappa_{\text{eff}}(s)$ (automatically accounting for both tighter inside radius AND the entry-angle straightening/tightening transition!).
2. **True Friction-Ellipse Backward Speed Integration:** Integrate backward from the displaced apex speed $v_{\text{apex}}(s) = \sqrt{a_{y,\max}(v, \text{dirtyAir}, \text{thermal}) / |\kappa_{\text{eff}}(s)|}$ using the **real coupled friction ellipse**:
   $$a_{x,\text{brake}}(s) = a_{x,\max}(v, \text{dirtyAir}, \text{thermal}) \cdot \left(1 - \left(\frac{v^2 |\kappa_{\text{eff}}(s)|}{a_{y,\max}}\right)^2\right)^p$$
   - On the **straight approach** (`|kappa_eff| ≈ 0`), the passing car gets **100% of its real straight-line braking capacity** (never `0.68x`!) — allowing genuine out-braking and late-braking dives!
   - Once **turning in** (`|kappa_eff|` rises), longitudinal deceleration smoothly tapers along the exact Pirelli DHE friction ellipse so the tighter inside arc never washes out into the outside car!

### 2.4 True 2-Wide & 3-Wide Pack Protocol

- **Explicit Dynamic Lane Partitioning (`ELaneSlot::Inside`, `Middle`, `Outside`):**
  - Whenever `>= 1` car is longitudinally overlapped (or predicted to overlap at turn-in within `1.8 s`), the corridor width `[LeftAsphaltSafe, RightAsphaltSafe]` is partitioned into non-overlapping lanes respecting each car's current ordering (no lane-crossing through a rival).
  - **2-Wide Allocation:** Each car receives at least `W_car + Margin_edge` (`>= 2.0 + 0.55 m` from asphalt edge — removing AI 2.0's artificial `MaxRacecraftLatM = 3.50 m` cap that threw away `~2.5 m` of real Silverstone/Spa asphalt!) plus a guaranteed **`>= 0.75 m` door-to-door buffer** (`0.95 m` in high-speed bends). On Silverstone (`12.4–17.2 m` wide) and Spa (`11.0–15.0 m` wide), two `2.0 m`-wide GT3 cars comfortably fit 2-wide through nearly every corner on the calendar!
  - **3-Wide Self-Preservation Protocol:**
    - On wide straights (`W >= 11.5 m`), 3-wide (`Inside / Middle / Outside`) is permitted while `|K| < 0.0035 m⁻¹` and clear door-to-door spacing is `>= 0.55 m`.
    - When approaching a narrowing bend or braking zone (`L_to_brake < 140 m` or `W_min < 3 * W_car + 3.0 m`), the **3-wide trailing/squeezed car** (prioritizing: (a) rear-most axle, then (b) outside-trapped car, then (c) middle car with lowest `RacecraftBoldness`) executes a smooth, early **Strategic Lift (`-1.5 to -3.0 m/s` over `1.0 s`)** to tuck cleanly behind one of the front two cars *before* turn-in — preventing 3-into-1 chicane pileups without sudden emergency brake-checks.

---

## 3. Dimension 3: Full FIA GT3 Offensive & Defensive Maneuver Library

Instead of AI 2.0's nested `if/else` priority tree inside a single 500-line function, AI 3.0 implements a **clean, extensible Utility + Game-Theoretic Tactical Engine (`TourAIManeuverEngine`)** backed by a formal FIA Sporting Regulations contract.

### 3.1 Architecture: Utility Scoring + Hysteresis Commit FSM

Every tick (at 60 Hz, with tactical re-evaluation hysteresis so maneuvers never chatter), the Maneuver Engine evaluates candidate plays against the current `FSpatialField`, `FTacticalCircuitGraph`, `FDriverDNA`, and `FThermalState`:

```mermaid
flowchart TB
    SF["360° Spatial Field &<br/>2–4s Trajectory Predictor"] --> UTIL["Tactical Utility &<br/>Game-Theoretic Payoff Matrix"]
    TG["Multi-Corner Circuit Graph<br/>(2–3 Corner Horizon)"] --> UTIL
    DNA["Driver DNA &<br/>Race Phase / Thermals"] --> UTIL
    UTIL --> FIA["FIA Rules of Engagement<br/>Hard Constraint Filter"]
    FIA --> FSM["Maneuver Commit FSM<br/>(6 Offensive / 4 Defensive /<br/>2-Wide / 3-Wide / Clear)"]
    FSM --> SOLV["Displaced-Arc Trajectory<br/>& Coupled ggv Speed Solver"]
    SOLV --> CTRL["FRacingDriver Low-Level<br/>Tracking Controller"]
```

For each feasible play $m$, the engine computes expected net utility:
$$J(m) = w_{\text{gain}} \cdot \mathbb{E}[\Delta\text{Pos}(m)] + w_{\text{time}} \cdot \mathbb{E}[\Delta t_{2\text{-corner}}(m)] - w_{\text{risk}} \cdot R_{\text{collision}}(m) - w_{\text{therm}} \cdot \Delta T_{\text{tire}}(m) + B_{\text{DNA}}(m) + B_{\text{hyst}}(m)$$
where $B_{\text{hyst}}(m)$ prevents indecisive oscillation once committed, while any violation of the **FIA Hard Constraint Filter** or `MinTTC_S < TTC_abort` immediately transitions to a clean, predictable abort/yield trajectory.

### 3.2 Complete Offensive Playbook (6 Plays)

| # | Play (`EManeuverType`) | Trigger Conditions & Track Geometry | Execution Profile (`(s, n, v)` Plan) | Abort / Handoff Rule |
|---|---|---|---|---|
| **O1** | **`SlipstreamLatePullInside`** | Trailing `<= 65 m` on straight (`L_pre >= 220 m`), live `AeroDraft > 0.10`, predicted gap at `D_pullout` `<= 14 m`, inside corridor open (`>= W_car + 0.85 m`). | Stay tucked in wake (`|dn| <= 0.4 m`) to build `+4–8 km/h` tow; snap smoothly to inside lane at `D_pullout` (`55–110 m` pre-braking); brake on exact displaced-arc ggv curve to establish front-axle overlap before turn-in. | If defender covers inside before `D_pullout` -> hand off seamlessly to **O3 (`OutsideSweep`)** or **O4 (`OverUnderCutback`)**. |
| **O2** | **`InsideLateBrakeDive`** | Gap `<= 10 m` into heavy braking zone (`U_pass >= 0.50`), positive braking advantage (later brake DNA, fresher/cooler tires, or tow speed), inside lane open. | Commit laterally **before** braking onset; utilize full straight-line braking capacity (`100%`, never `0.68x`) with deeper trail-braking (`TrailBrakeExponent` down to `0.50`), aiming for tight inside apex without washing past the mid-track 2-wide boundary. | **Anti-Dive-Bomb Rule:** If predicted overlap at turn-in fails `FrontAxle >= RearAxle` (`FIA Overlap Gate`), abort cleanly into **O4 (`OverUnderCutback`)** or tuck in behind — zero kamikaze lunges! |
| **O3** | **`OutsideSweepMomentum`** | Defender covers inside tightly OR linked next corner turns opposite (`TurnSign(c1) == -TurnSign(c0)`, e.g., Brooklands→Luffield, Les Combes T5→T6). | Hold wide outside corridor (`Right/LeftAsphalt - margin`) to preserve a larger radius $R_{\text{out}} > R_{\text{in}}$; carry `+4–8 km/h` higher mid-corner momentum alongside the defender, respecting `1 car width` on the inside, to emerge with the inside line for $c_1$. | If defender runs cleanly to the outer exit curb with >half-car lead -> tuck behind in exit slipstream. |
| **O4** | **`OverUnderCutback`** | Defender aggressively parks on the tight inside line (`|n_def - n_inside| < 1.5 m`) into a slow/medium corner followed by a medium/long straight (`U_exit >= 0.45`, e.g., La Source, Luffield, Vale/Club, Bus Stop). | Deliberately brake `8–15 m` earlier on the wider outside entry, pivot sharply with a **V-shape late apex** behind the defender's deeper/slower tight-radius apex, straighten the wheel early, and drive underneath on full RWD traction out of the corner. | If defender holds mid-track (leaving no undercut lane) -> transition to `Drafting` on exit straight. |
| **O5** | **`DummyFeint`** | Straight-line approach `220–120 m` pre-braking, gap `8–22 m`, against a reactive/assertive defender (`EstDefenderAssertiveness > 0.55`), both lanes currently open. | Execute a brief, crisp `0.55 s` lateral show (`1.0–1.4 m` toward the inside) well before braking (`> 140 m` out). If defender burns its **single FIA defensive move** to cover inside, immediately snap back to the unguarded outside (for **O3** or **O4**); if defender ignores the feint, stay committed into **O1**. | Strict 1-feint-per-straight cap; never executes within `110 m` of braking zone (zero zig-zagging). |
| **O6** | **`SustainedSideBySide`** | Any play **O1–O5** reaches turn-in or exit with active longitudinal overlap (`|ds| <= L_comb + 0.5 m`). | Engage **2-Wide Corridor Partitioning** across 2+ linked corners; re-solve exact displaced-arc speed every tick for `Inside` or `Outside` lane; maintain strict FIA `1 car width + margin` until one car clears by `>= 2.5 m` longitudinal buffer. | Once `ds > L_comb + 2.5 m`, execute smooth `SafeRejoin` (`<= 1.6 m/s` blend rate) without chopping the rival's nose. |

### 3.3 Complete Defensive Playbook (4 Plays)

| # | Play (`EManeuverType`) | Trigger Conditions | Execution Profile | FIA Compliance Enforcement |
|---|---|---|---|---|
| **D1** | **`ProactiveOneMoveInside`** | Challenger behind within `6–32 m` (`0.1–0.6 s`) on a straight approaching a passing zone (`U_pass >= 0.40`), closing `> 0.6 m/s` OR carrying `AeroDraft > 0.15`, **before** braking (`L_to_brake >= 95 m`, `Ego.Accel > -1.0 m/s²`). | Make **one decisive, smooth move** (`1.8–2.6 m/s` slew) to claim the inside defensive corridor (`InsideBound + 0.8–1.4 m`, leaving `< 1 car width` on the inside so the attacker cannot dive inside). Hold line straight through braking! | **Hard Latch `DefendMovesUsedThisStraight = 1`:** Once used, ZERO second defensive move allowed. If returning toward the racing line before braking, MUST leave **`>= 1 car width + 0.45 m`** outside if any attacker overlap exists. **ZERO lateral movement once braking begins!** |
| **D2** | **`MidTrackSqueeze`** | Challenger closing moderately (`gap 12–28 m`, `dV < 1.2 m/s`) into a medium-speed corner where full inside defense would cost too much exit speed (`U_exit >= 0.55`). | Position in the mid-track corridor (`~1.5–2.2 m` off the inside edge) — squeezing the attacker's inside angle to make a dive unattractive while preserving ~85% of optimal corner radius and exit velocity. | Hold steady line into braking; if attacker commits outside anyway, seamlessly enter **O6 (`SustainedSideBySide`)** leaving full outside room. |
| **D3** | **`ExitProtectionDefense`** | Attacker drew alongside on entry or forced Ego onto a tight inside defensive line (`D1`) into a corner with high `U_exit`. | Intentionally compromise entry speed slightly (`-2 to -4 km/h`) to park near the apex on a tight V-line, blocking the undercut corridor and prioritizing early throttle straight-line traction to defeat **O4 (`OverUnderCutback`)**. | Never weave on exit; maintain legal 1-car-width boundary if attacker remains overlapped outside. |
| **D4** | **`MultiCarMirrorManagement`** | P2 is attacking from `6–20 m` behind AND P3 is within `15 m` behind P2 (`2+` threats in rear sectors). | Evaluate 3-car game-theoretic payoff: avoid aggressive late-braking or deep inside parking against P2 that bleeds `> 0.4 s` exit speed and opens the door to *both* P2 and P3; prefer **D2 (`MidTrackSqueeze`)** or cleanly conceding inside to P2 while holding momentum to keep P3 behind. | Preserves full 360° awareness of both `RearQuarterLeft` and `RearQuarterRight`. |

### 3.4 Formal FIA Rules of Engagement & Racing Etiquette Contract

Every maneuver output passes through a deterministic, non-bypassable **FIA Etiquette Verifier (`EnforceFIAContract`)** before reaching `TourAITrajectorySolver`:

1. **Overlap & Right-to-Space Definition (FIA GT3 / International Sporting Code Appendix L):**
   - **Inside Attack at Turn-In:** Attacker earns the right to racing room on the inside if its **front axle is alongside or ahead of the defender's rear axle** (`ds_front_to_rear >= -0.35 m`) at the defender's turn-in point (`40 m` before apex). If earned, defender MUST leave `>= W_attacker + 0.65 m` to the inside asphalt edge through apex and exit.
   - **Outside Hold at Apex/Exit:** Outside car earns racing room on exit if its **front axle is alongside or ahead of the inside car's mirror/mid-chassis** (`ds >= -1.8 m`) at the apex. Inside car MUST NOT drift to the outer exit curb until clear (`ds > L_comb + 2.2 m`).
   - **No Dive-Bombing:** If attacker lacks overlap before turn-in and cannot safely reach the apex without crossing the defender's corridor, the attack is **prohibited** (re-routed to follow or switchback).
2. **One Defensive Move Only:** `FRacecraftMemory::DefendMovesUsedThisStraight` increments on any defensive lateral shift `> 0.55 m` away from the racing line on a given straight segment and resets only after passing the next corner apex. A second defensive change of direction on the same straight is hard-blocked.
3. **Zero Moving Under Braking (Hard Lock):** Once `BrakePedal > 0.08` OR `Ego.AccelMps2 < -2.2 m/s²` in a braking zone with any rival within `22 m` behind (`RearCenter` or `RearQuarter`), lateral lane target changes *toward* the rival's lane are **strictly frozen** (`MaxDefensiveSlewUnderBraking = 0.0 m/s`); Ego tracks only the natural road curvature at its established lateral coordinate `n_locked`.
4. **Clean Rejoin & Track Limits:** After completing a pass, Ego holds its lane until `RearBumperGapM >= 3.5 m` (or `>= 2.2 m` with positive pull-away `dV > 1.5 m/s`) before blending back at `<= 1.6 m/s`. Track-limit margins keep all 4 wheels inside `HalfWidth - HalfCarWidth - 0.35 m` (`maxErr < 5.75 m` on Silverstone, `< 5.55 m` on Spa, 0 `contactLoss`).

---

## 4. Dimension 4: Breaking Clone-Rail Uniformity — Driver DNA, Line Families, Pressure Micro-Mistakes & Step 13 Thermals

Even with perfect passing logic, a field of 8 identical robots running millimeter-identical lines with zero human variance looks unnatural and produces few organic overtaking windows. AI 3.0 breaks the clone-rail effect across **four physics-grounded mechanisms** — with **zero artificial speed multipliers, zero rubber-banding, and zero scripted crashes**.

### 4.1 Orthogonal 6-Axis Driver DNA Vector (`FDriverDNA`)

Replace AI 2.0's 2 narrow profiles (`ApexHunter` / `PrecisionPace`) with a continuous, deterministic, **orthogonal 6-axis Driver DNA vector** (each axis in `[-1, +1]` or `[0, 1]`), supporting both **8 named FIA GT3 archetypes** for default grids and custom/procedural field generation:

| DNA Axis | Range | Physical & Tactical Meaning (Zero Fake Speed Cheats) |
|---|---|---|
| `LineStyleVU` | `[-1.0 .. +1.0]` | **`-1.0` = U-Shape Rolling Momentum** (wide sweeping arc, higher mid-corner `V_min`, earlier entry turn-in); **`+1.0` = V-Shape Late-Apex** (deeper straight braking, sharper rotation, earlier full-throttle straightening). |
| `BrakeAggression` | `[0.0 .. 1.0]` | Trail-braking depth (`TrailBrakeExponent ∈ [0.50, 0.88]`), brake anticipation (`0.085–0.135 s`), and willingness to commit to **O2 (`InsideLateBrakeDive`)**. |
| `RacecraftBoldness` | `[0.0 .. 1.0]` | Overtake utility risk appetite, willingness to hold **O3 (`OutsideSweep`)** and **O6 (`SustainedSideBySide`)**, and 3-wide persistence threshold. |
| `DefenseCommitment` | `[0.0 .. 1.0]` | Tendency to execute **D1 (`ProactiveOneMoveInside`)** early vs **D2 (`MidTrackSqueeze`)**, and resistance to **O5 (`DummyFeint`)**. |
| `PressureComposure` | `[0.0 .. 1.0]` | Resistance to rear-pressure execution variance (`1.0` = ice-cold pro; `0.3` = sweats under `< 0.5 s` sustained pressure, creating realistic small brake/apex micro-mistakes). |
| `TireManagement` | `[0.0 .. 1.0]` | Thermal aggression vs conservation: high values proactively use dirty-air escape lines and trim slip above `115 °C` flash skin; low values push peak slip hard early in a stint, risking late-stint thermal fade. |

**Iso-Pace Field Spread Calibration:**
- At any given difficulty tier (`Low` / `Medium` / `High`), the 8 default grid archetypes are calibrated so **solo clean-air pace spans a realistic GT3 field spread of `~0.15–0.85 s/lap`** (tight front-runners within `0.25 s/lap`, natural midfield spread `0.3–0.6 s/lap`) — achieved purely through different corner-by-corner trade-offs (`V-line` vs `U-line`, brake-entry vs exit-traction, thermal style) rather than flat speed caps.
- **8 Default GT3 Grid Archetypes** (backward-compatible with `EAIPersonality` CLI parsing via mapping + new archetype names):
  1. *The Late-Braker (`ApexHunter`)*: `V-Line (+0.75)`, `Brake (0.92)`, `Bold (0.88)`, `Defend (0.72)`, `Composure (0.75)`, `TireMgmt (0.40)`
  2. *The Momentum Master (`PrecisionPace`)*: `U-Line (-0.80)`, `Brake (0.45)`, `Bold (0.58)`, `Defend (0.50)`, `Composure (0.92)`, `TireMgmt (0.90)`
  3. *The Tactical Strategist (`Balanced`)*: `Neutral (+0.10)`, `Brake (0.68)`, `Bold (0.70)`, `Defend (0.75)`, `Composure (0.85)`, `TireMgmt (0.78)`
  4. *The Defensive Wall*: `V-Line (+0.45)`, `Brake (0.65)`, `Bold (0.62)`, `Defend (0.95)`, `Composure (0.82)`, `TireMgmt (0.65)`
  5. *The Tire Whisperer*: `U-Line (-0.55)`, `Brake (0.50)`, `Bold (0.65)`, `Defend (0.55)`, `Composure (0.88)`, `TireMgmt (0.96)`
  6. *The Switchback Artist*: `V-Line (+0.90)`, `Brake (0.72)`, `Bold (0.82)`, `Defend (0.60)`, `Composure (0.78)`, `TireMgmt (0.70)`
  7. *The Qualifying Charger*: `U-Line (-0.30)`, `Brake (0.95)`, `Bold (0.92)`, `Defend (0.68)`, `Composure (0.52)`, `TireMgmt (0.28)` *(fast early, vulnerable under pressure & hot tires!)*
  8. *The Opportunist*: `Neutral (-0.15)`, `Brake (0.75)`, `Bold (0.85)`, `Defend (0.48)`, `Composure (0.68)`, `TireMgmt (0.62)`

### 4.2 Geometric Line Family Diversity (0.4–1.5 m Real Divergence)

Why did AI 2.0 only produce `9.1–12.3 cm` lateral divergence? Because `SolveOutInOutLine` only varied `ExitCurvatureWeight` by `±0.10`.

AI 3.0 precomputes **3 distinct, physically valid TUMFTM QP basis splines** per circuit (cached once per circuit/vehicle envelope and shared across all cars, `< 4 ms` total startup cost!):
1. **`Line_U` (Minimum-Curvature Rolling Momentum):** `ExitCurvatureWeight = 0.05`, `PeakCurvatureWeightPower = 0.70`, symmetric wide-radius arcs maximizing mid-corner apex velocity.
2. **`Line_Base` (Balanced Optimal):** `ExitCurvatureWeight = 0.30`, `PeakCurvatureWeightPower = 0.50`.
3. **`Line_V` (Late-Apex Square-Off):** `ExitCurvatureWeight = 1.15`, `PeakCurvatureWeightPower = 0.20`, plus explicit **late-apex longitudinal phase shift** (`+8 to +16 m` delayed apex weighting inside `WExit[I]` with smooth `CurvatureRateWeight = 12.0` to guarantee zero V-kink instability!).

Each driver blends its personal nominal racing line from `(Line_U, Line_Base, Line_V)` according to `DNA.LineStyleVU` AND can dynamically shift its blend corner-by-corner during a race (e.g., switching temporarily toward `Line_V` to set up an **O4 (`OverUnderCutback`)**, or adding a `0.7–1.4 m` **Dirty-Air Escape Offset** when following in high-speed corners). Across an 8-car grid, this produces **`0.45–1.50 m` of genuine, authentic geometric line diversity** through Brooklands, Luffield, Stowe, Vale/Club, La Source, Bruxelles, Pouhon, and Bus Stop!

### 4.3 Physics-Grounded Human Micro-Mistakes Under Pressure (Zero Scripted Crashes)

Real GT3 overtakes frequently begin with a tiny `0.05–0.15 s` human imperfection induced by **sustained mirror pressure** or **degrading front/rear tire grip** — never a fake spin-out or wall hit.

AI 3.0 maintains a deterministic, per-car **Cognitive Pressure Integrator** $P_{\text{stress}} \in [0, 1]$:
- Builds smoothly when a rival sits within **`< 0.65 s` behind** (`GapTimeS < 0.65`) or alongside across consecutive corners (`tau_rise = 4.5 s`), amplified by `(1.0 - DNA.PressureComposure)` and thermal stress (`FlashC > 118 °C`).
- Decays smoothly in clean air (`tau_decay = 6.0 s`).
- Drives **bounded, deterministic, physics-safe micro-perturbations** (seeded strictly by `(CarIndex, LapIndex, CornerId)` for 100% CI determinism):
  1. **Brake-Point Micro-Jitter:** `+15 to +35 ms` delayed brake onset (`+1.0 to +2.4 m` at `250 km/h`) at heavy braking zones when `P_stress > 0.45` — causes a slight `+0.4 to +0.8 m` deeper apex run (still strictly inside asphalt bounds via the edge guardrail!), organically opening a classic **switchback / inside run** for the chaser!
  2. **Apex Turn-In Drift:** `±0.25 to ±0.65 m` mild mid-corner line washout when `P_stress > 0.50` and front tires are warm (`FrontFlashC > 115 °C`).
  3. **Exit Throttle Hesitation:** `30–70 ms` brief traction hesitation (`-8% to -14%` throttle for `0.25 s`) when rear `FlashC > 122 °C` under high pressure — giving the trailing car `+2–3 km/h` better exit drive onto the following straight!
- **Safety Invariant:** Every micro-mistake is filtered through the exact same **FIA Etiquette Verifier**, **2–4 s Trajectory Safety Guard**, and **Asphalt Edge Guardrail**. A micro-mistake can NEVER induce a car-to-car contact, wall collision, or `contactLoss`.

### 4.4 Step 13 `TourTireMF62` 3-Zone Thermal Coupling

`UltraDrive.h` (`VS.Thermal3Zone[4]`) already models the Pirelli P Zero DHE GT3 slick with 3 lateral zones (`Inner / Mid / Outer`), fast `FlashC[3]` (`tau = 1.5 s`, overheat onset `125 °C`, max `-22%` transient loss), bulk `TreadC[3]` (optimal window `75–105 °C`), `CarcassC`, `GasRimC`, `PressureKPa` (optimal `186 kPa`), and `EffectiveGripScale`.

AI 3.0 closes the loop by passing a lightweight read-only `FAITireThermalSnapshot` into `FRacingDriver::Drive()` and `TourAITacticalPlanner`:

```cpp
struct FAITireThermalSnapshot
{
    double FrontMeanTreadC = 85.0;
    double RearMeanTreadC = 85.0;
    double FrontMaxFlashC = 85.0;   // Peak of FL/FR Inner/Mid/Outer flash skin (C)
    double RearMaxFlashC = 85.0;    // Peak of RL/RR Inner/Mid/Outer flash skin (C)
    double FrontGripScale = 1.0;    // Min(FL, FR) EffectiveGripScale * WearGripScale
    double RearGripScale = 1.0;     // Min(RL, RR) EffectiveGripScale * WearGripScale
    double FrontPressureKPa = 186.0;
    double RearPressureKPa = 186.0;
    bool bValid = false;
};
```

How AI 3.0 uses this live physical state:
1. **Live Grip-Scaled Braking & Cornering Budget:** Scale effective `PeakLatMps2` and `BrakeCapN` dynamically by `0.5 * (FrontGripScale + RearGripScale)` (and split front-vs-rear balance: when `FrontGripScale < RearGripScale - 0.03`, shift `UndersteerFf` and reduce turn-in entry speed proportionally to prevent MF6.2 front washout).
2. **Cold-Tire Lap 1 Ramp (`TreadC < 74 °C`):** Smoothly adapts to the real `78 °C` warm-grid / cool-brake opening corners without abrupt ABS/washout spikes.
3. **Dirty-Air Front Scrub Feedback:** Sustained close following (`AeroDraft > 0.30` in corners) lowers front downforce (`-19%`), increasing front slip angle $\alpha_f$ and heating `FrontMaxFlashC` toward `120–130 °C`. AI 3.0 detects rising `FrontMaxFlashC` and responds authentically by:
   - Pulling onto a **Dirty-Air Escape Offset** (`0.8–1.4 m`) in fast sweepers (Maggotts, Copse, Pouhon);
   - Triggering a tactical **pass-now-or-drop-back-to-0.8s** decision rather than mindlessly cooking the front slicks `0.2 s` off a rival's bumper for 3 laps!
4. **Thermal Stint Differential Creates Natural Late-Race Overtakes:** A `Qualifying Charger` (`TireMgmt = 0.28`) who pushes `105 °C` bulk / `128 °C` flash by Lap 3 naturally loses `2–4%` real MF6.2 mechanical grip, allowing a `Tire Whisperer` (`TireMgmt = 0.96`, still in the `88–95 °C` window) to genuinely hunt them down and overtake on pure Step 13 tire physics!

---

## 5. Dimension 5: Clean Modular C++ Architecture & File Decomposition

To eliminate the `TourRacingDriver.cpp` (1,419 lines) + `TourRaceSession.cpp` (1,078 lines) monolith and enable parallel development and focused unit testing, AI 3.0 introduces a clean, layered module layout under **`Source/UnrealTour/AI/`**.

### 5.1 Proposed Directory & File Structure

```text
Source/UnrealTour/
├── AI/                                      [NEW MODULAR AI 3.0 LAYER]
│   ├── TourAIDriverProfile.h / .cpp         # Orthogonal 6-axis FDriverDNA, 8 GT3 archetypes, difficulty/personality bridge
│   ├── TourAICircuitTopology.h / .cpp       # Track-agnostic FTacticalCircuitGraph (straights, corners, linked complexes, U_pass/U_exit)
│   ├── TourAISpatialField.h / .cpp          # 360° dynamic occupancy, 2–4 s kinodynamic trajectory predictor, corridor graph, TTC
│   ├── TourAITacticalPlanner.h / .cpp       # Multi-corner horizon evaluator, race phase, pressure integrator, thermal strategy
│   ├── TourAIManeuverEngine.h / .cpp        # Utility + game-theoretic 6-offense / 4-defense FSM + FIA Etiquette Verifier
│   ├── TourAITrajectorySolver.h / .cpp      # Multi-line V/U basis blending, exact displaced-arc curvature & coupled ggv speed solver
│   └── TourAIRacecraftTypes.h               # Shared POD structs (FAITireThermalSnapshot, FAerodynamicWakeSample, FManeuverPlan, FCorridorSlice)
├── TourRacingDriver.h / .cpp                # Slimmed orchestrator + low-level lateral/longitudinal tracking controller & FVehicleEnvelope
├── TourRaceSession.h / .cpp                 # Grid builder, standings, session coordinator invoking AI/ modules + rich AI 3.0 telemetry stats
└── Mode/TourModeRace.cpp                    # Thin UE actor glue: builds FCarTrackState + FAITireThermalSnapshot, feeds FRacingDriver & ATourDriver
```

**Design Rule:** Every file under `Source/UnrealTour/AI/` is **pure C++ (CoreMinimal math/containers only, zero `UWorld` / `AActor` / `UObject` dependencies)** so the entire AI 3.0 stack can be unit-tested headlessly in milliseconds in `TourMultiCarAITests.cpp` and `TourAI3RacecraftTests.cpp` with exact bit-for-bit determinism!

### 5.2 Exact Cross-Module & Cross-Team Data Contracts

```mermaid
flowchart LR
    SURV["FTourCircuitSurvey<br/>(Track)"] --> TOPO["TourAICircuitTopology<br/>(Once per Circuit)"]
    PLAN["TourBrakePlanner<br/>(V/Base/U QP Splines)"] --> TOPO
    PLAN --> SOLV["TourAITrajectorySolver"]

    SESSION["TourRaceSession<br/>(All Cars State + Standings)"] --> SPAT["TourAISpatialField<br/>(360° + 2–4s Predict)"]
    AERO["TourAero<br/>(65–70m Wake & Dirty Air)"] <--> SPAT
    TIRE["TourTireMF62<br/>(3-Zone Thermal Snapshot)"] --> TACT["TourAITacticalPlanner"]
    TIRE --> SOLV

    TOPO --> TACT
    SPAT --> TACT
    DNA["TourAIDriverProfile<br/>(6-Axis DNA)"] --> TACT
    TACT --> MAN["TourAIManeuverEngine<br/>(6 Off / 4 Def + FIA Gate)"]
    SPAT --> MAN
    MAN --> SOLV
    SOLV --> DRV["FRacingDriver::Drive()<br/>(Low-Level Controller)"]
    DRV --> PHYS["UltraDrive / ATourDriver<br/>(Steer, Thr, Brk, AdvShift, AeroDraft)"]
```

#### Key Data Contracts:
1. **`FTourCircuitSurvey` → `TourAICircuitTopology` (Zero Track Changes Required):**
   - Consumes existing immutable `Line`, `StationsCm`, `HalfWidthsCm`, `Grade`, `CamberRad`, `VerticalCurvInvM`, and `Bends[]` directly. Zero changes needed in `Track/`.
2. **`TourBrakePlanner` → `TourAITrajectorySolver` (Zero Breaking Changes):**
   - Reuses existing `SolveOutInOutLine()` and `SolveSpeedProfile()`. Only requires adding an optional `ApexPhaseShiftM` parameter (default `0.0`, preserving 100% bit-identical AI 2.0 plans) or weighting helper inside `TourBrakePlanner` for clean `Line_V` / `Line_U` basis generation.
3. **`TourAero` ↔ `TourAISpatialField` (Small, Clean `physics` Cross-Team Hook):**
   - Update GT3 wake constants in `FAeroMap::GT3Race()` and `DraftStrengthAtGap()`:
     - Realistic GT3 decay (`DraftingMaxRangeM = 70.0`, smooth cosine cutoff `[58, 70 m]`, peak drag reduction `DraftingStrength = 0.34`, `DraftingDecayM = 28.0`).
     - Split `DraftingDownforceLoss` into `DraftingFrontDownforceLoss = 0.19` and `DraftingRearDownforceLoss = 0.09` (defaulting both to `DraftingDownforceLoss` for non-GT3 maps so all existing SU7 & aero unit tests stay 100% bit-identical!).
   - See **Section 6.3** for the exact cross-team coordination contract with `physics`.
4. **`TourTireMF62` / `UltraDrive` → `FRacingDriver` (Read-Only, Zero Physics Behavior Change):**
   - `ATourDriver` already owns `TireState.Thermal3Zone[4]` and `Powertrain.Wheel[4]`. `TourModeRace.cpp` populates `FAITireThermalSnapshot` (8 doubles, stack-allocated POD) and passes it to `UpdateRaceSession()` and `FRacingDriver::Drive()`. Zero changes to `TourTireMF62` solver math!
5. **`TourRaceSession` Compatibility:**
   - Preserves `BuildGrid()`, `ComputeStandings()`, `FCarTrackState`, and `ERacecraftState` (extended with granular `EManeuverType` telemetry enum while keeping legacy `ERacecraftState` mapping for HUD/Display compatibility).

### 5.3 Real-Time Performance, Memory & Determinism Budgets

All AI 3.0 tick logic runs on the Game Thread at 60 Hz (`16.67 ms` frame budget shared with rendering and Chaos sync):

| Budget Metric | 8-Car Grid Target | 16-Car Grid Target | Architectural Guarantee |
|---|---|---|---|
| **Total AI 3.0 CPU time / tick** | **`<= 0.45 ms`** (`~55 µs/car`) | **`<= 1.10 ms`** (`~68 µs/car`) | Pre-allocated fixed-size scratch buffers (`TStaticArray` / member `TArray::Reset()` with reserved capacity); `O(N * K_neighbors)` with `K_neighbors <= 8` spatial culling. |
| **Per-tick heap allocations** | **0 allocs / tick** | **0 allocs / tick** | All trajectory arrays (`14` horizon steps), corridor slices (`8` slices × `4` intervals), and displaced-arc samples (`30` points) are fixed-size stack/member arrays (`TStaticArray`). Verified by unit-test allocator check. |
| **Startup `Plan()` cost (3 basis lines + topology)** | **`<= 12 ms` total** (shared per circuit + vehicle) | **`<= 14 ms` total** | `FTacticalCircuitGraph` and `(Line_U, Line_Base, Line_V)` basis splines are cached per `(CircuitId, VehicleId, Difficulty)` and shared immutably via `TSharedPtr<const FCircuitAIBasis>`. |
| **Determinism** | **100% bit-deterministic** | **100% bit-deterministic** | Zero `FMath::Rand()`, zero wall-clock timers, zero pointer-address sorting; all tie-breakers and micro-mistake hashes use deterministic `(CarIndex, LapIndex, SegmentId)` mixing. |

---

## 6. Dimension 6: Phased Delivery Roadmap & Quantitative Acceptance Gates (`R1–R8`)

AI 3.0 is structured into **3 cleanly testable, independently mergeable milestones** so every step ships verified racecraft gains without destabilizing the 0-contact solo or multi-car CI baseline.

### 6.1 Phased Delivery Roadmap (`3.0-A` / `3.0-B` / `3.0-C`)

#### Milestone 3.0-A: Modular Foundation, 360° Predictive Corridor, Realistic 65–70 m Wake & True Off-Line Braking
- **Scope:**
  - Create `Source/UnrealTour/AI/` module skeleton (`TourAIRacecraftTypes.h`, `TourAISpatialField.h/.cpp`, `TourAITrajectorySolver.h/.cpp`) and extract racecraft logic out of `TourRaceSession.cpp` & `TourRacingDriver.cpp`.
  - Implement **360° Dynamic Occupancy** + **2–4 s Kinodynamic Trajectory Prediction** + continuous **TTC / Lateral Overlap Probability** replacing the `bAheadBraking` cancellation cliff and `EffectiveInlineM = 3.95 m` / `bConvergingLaterally = 7.5 m` lockouts.
  - Replace AI 2.0's crude `0.68x` off-line speed cap with the **Exact Displaced-Arc Coupled ggv Solver** (`TourAITrajectorySolver`) and release full legal asphalt width (removing the artificial `3.50 m` cap).
  - Coordinate with `physics` to land the realistic **65–70 m decaying GT3 wake** + **front-biased dirty-air downforce washout** (`19%` front / `9%` rear) in `TourAero`.
- **Exit Proof:** First real, repeatable wheel-to-wheel braking-zone and slipstream overtakes on Silverstone (Wellington→Brooklands, Hangar→Stowe) and Spa (Kemmel→Les Combes, Bus Stop) with **0 contacts, 0 wall hits, 0 `contactLoss`**, and unchanged solo pace.

#### Milestone 3.0-B: Multi-Corner Tactical Horizon, Full 10-Play FIA Maneuver Engine & 2-Wide / 3-Wide Protocol
- **Scope:**
  - Implement `TourAICircuitTopology` (`FTacticalCircuitGraph` with automatic corner-chain extraction, `U_pass`, `U_exit`, `P_aero`, linked-complex handover — zero hardcoded turn indices).
  - Implement `TourAITacticalPlanner` (2–3 corner lookahead, race-phase strategy, pull-out timing) and `TourAIManeuverEngine` (all **6 Offensive Plays O1–O6**, all **4 Defensive Plays D1–D4**, and the hard **FIA Etiquette Verifier**).
  - Implement explicit **2-Wide & 3-Wide Corridor Partitioning** + 3-wide self-preservation strategic lift before narrowing chicanes.
  - Add headless unit test suite `TourAI3RacecraftTests.cpp` validating every offensive play, defensive play, FIA one-move limit, zero moving-under-braking, anti-dive-bomb rejection, and 3-wide lift deterministically.
- **Exit Proof:** Multi-corner sustained side-by-side battles through Brooklands–Luffield and Les Combes–Malmedy, proactive FIA one-move defense on Kemmel & Hangar straights, switchback/over-under passes at La Source & Vale/Club, and 100% FIA etiquette compliance.

#### Milestone 3.0-C: Clone-Rail Elimination — 6-Axis Driver DNA, V/U Line Families, Pressure Micro-Mistakes & Step 13 Thermal Coupling
- **Scope:**
  - Implement `TourAIDriverProfile` (6-axis orthogonal `FDriverDNA`, 8 calibrated FIA GT3 grid archetypes, shared `Line_U / Line_Base / Line_V` TUMFTM QP basis caching).
  - Wire **Dirty-Air Escape Offsets** in high-speed aero corners, **Cognitive Pressure Integrator** + physics-safe bounded micro-mistakes, and read-only **Step 13 `TourTireMF62` 3-Zone Thermal Coupling** (`FAITireThermalSnapshot`).
  - Deliver **`Tools/AI3Diag.py`** extending `AI2Diag.py` with automated scoring of all 8 acceptance gates (`R1–R8`), lateral distribution histograms, maneuver breakdown tables, FIA compliance audits, and side-by-side / overtake replay timelines.
  - Full spectacle calibration & verification across **2-car, 4-car, and 8-car 3-lap GT3 races on both Silverstone GP and Spa-Francorchamps** (plus SU7 Ultra mixed-class regression).
- **Exit Proof:** Full pass on all gates **R1–R8** on both Silverstone and Spa; owner live-spectate sign-off.

---

### 6.2 Unforgiving Quantitative CI Acceptance Gates (`R1–R8`)

Evaluated automatically by **`Tools/AI3Diag.py`** and UE Automation Tests (`UnrealTour.Drive.MultiCarAI`, `UnrealTour.Drive.SpaMultiCarAI`, `UnrealTour.Drive.AI3Racecraft`) on **3-lap 8-car GT3 Spectate races (Medium & High)** on **both Silverstone GP and Spa-Francorchamps**:

| Gate | Dimension | Exact Quantitative Metric | AI 2.0 Baseline | **AI 3.0 Hard Acceptance Gate** |
|---|---|---|---|---|
| **R1** | **Genuine Completed Overtakes** | Clean, sustained on-track position changes (excluding Lap 1 launch `< 350 m` and off-track/recovery passes) per 3-lap 8-car race | `0` (0 / 20 runs) | **`>= 5` completed passes** on Silverstone AND **`>= 6` completed passes** on Spa (with `>= 2` distinct offensive play types triggered, e.g. Slipstream/Dive + Switchback/Outside) |
| **R2** | **Breaking Single-File Clone Rails** | (a) Median inter-car lateral divergence at matched stations (in pack `< 1.5 s` gaps); (b) Single-file train occupancy fraction (`|dn| < 0.35 m` when gap `< 1.2 s`) | `9.1–12.3 cm` / `99.2–100%` | **Median lateral divergence `>= 0.45 m`** (target `0.55–1.10 m`); **Single-file occupancy `<= 78%`** |
| **R3** | **Active Defensive Racecraft** | Fraction of threatened passing-zone approaches (`gap 6–30 m`, closing `> 0.6 m/s`, `U_pass >= 0.40`) where the lead car executes a decisive `>= 1.2 m` defensive positioning move (`D1/D2/D3`) | `~0%` (`< 0.65 m` tiny twitch) | **`>= 20%`** of threatened approaches on Silverstone & Spa, with mean defensive shift `>= 1.25 m` |
| **R4** | **Sustained Wheel-to-Wheel Combat** | Total car-seconds of active `SideBySide` (`2-Wide` / `3-Wide`) combat per 3-lap 8-car race, including `>= 1` sustained multi-second (`>= 2.0 s`) battle | `< 0.5 car-s` (aborted instantly) | **`>= 12.0 car-seconds`** of clean side-by-side racing per 3-lap 8-car race, with **`>= 2` battles lasting `>= 2.0 s`** |
| **R5** | **Zero-Contact Safety & Track-Limit Integrity** | `carContacts`, `severeCarCollisions`, `walls` (`Collisions`), `contactLoss`, and `maxErr` across ALL 8 cars | `0 / 0 / 0 / 0`, `maxErr < 5.75 m` | **Strictly `0` car contacts, `0` severe collisions, `0` wall hits, `0` `contactLoss`**, `100%` valid laps, `maxErr < 5.75 m` (Silverstone) / `< 5.55 m` (Spa) |
| **R6** | **FIA Etiquette & Physics Realism Compliance** | (a) Moving-under-braking violations (`|dn_toward_rival| > 0.35 m` while `Brake > 0.08` & rival `< 20 m` behind); (b) Double-move defensive violations; (c) Slipstream force strictly `== 0.0` at `gap > 70.0 m`; (d) Zero dive-bomb contacts | Unaudited | **`0` moving-under-braking violations**, **`0` double-move violations**, **`0.0` draft force at `gap > 70.0 m`**, **`100%` 1-car-width compliance** during overlap |
| **R7** | **Solo Pace, Monotonicity & Thermal Coupling Preservation** | (a) Solo GT3 flying lap times & `High < Medium < Low` monotonicity; (b) Downshift jerk `<= 5.0 g/s` & brake reversals `<= 20/lap`; (c) Verifiable Step 13 thermal grip response (`FlashC > 125 °C` measurably adjusts pace & escape offset) | AI 2.0 R3 PASS | **Solo pace regression `<= 0.25 s/lap`**, strict `High < Med < Low`, AI 2.0 G1–G5 gates 100% green, thermal coupling unit-test verified |
| **R8** | **Real-Time CPU, Memory & Determinism** | Game-thread AI tick cost (8-car / 16-car), per-tick heap allocations, and replay determinism across repeated headless runs | Unbudgeted | **`<= 0.45 ms/tick` (8 cars)** / **`<= 1.10 ms/tick` (16 cars)**, **`0` heap allocs/tick**, **bit-identical standings & maneuver log** across repeated runs |

---

### 6.3 Cross-Team Dependencies & Coordination Matrix

AI 3.0 is intentionally designed to keep **`> 95%` of work self-contained within the `ai` team**, with only **two small, clean, non-breaking cross-team touchpoints**:

| Partner Team | Touchpoint & Exact Files | Required Change | Backward-Compatibility Guarantee | Needed By |
|---|---|---|---|---|
| **`physics`** | `Source/UnrealTour/Vehicle/Physics/TourAero.h/.cpp` | 1. Calibrate `FAeroMap::GT3Race()` wake decay to realistic **65–70 m** smooth envelope (`DraftingMaxRangeM = 70.0`, smooth cosine taper `[58, 70 m]`, `DraftingDecayM = 28.0`, `DraftingStrength = 0.34`).<br>2. Add optional asymmetric front/rear dirty-air downforce loss fields (`DraftingFrontDownforceLoss = 0.19`, `DraftingRearDownforceLoss = 0.09` on `GT3Race()`; `<= 0` sentinel falls back to scalar `DraftingDownforceLoss` on all other maps). | **100% bit-identical** for solo free-air runs (`DraftFactor == 0`), SU7 Ultra, and all existing `TourAeroTests` / `PhysicsOverhaul` benchmarks. | **Milestone 3.0-A** |
| **`physics`** *(Optional Read-Only Verification)* | `Source/UnrealTour/Vehicle/Physics/UltraDrive.h`, `TourTireMF62.h` | **No physics math changes required.** Confirm `ATourDriver::TireState.Thermal3Zone[4]` and `Powertrain.Wheel[4]` remain safe to read on Game Thread after Chaos `Finish()` (already read today for `power.csv` telemetry). | Zero changes to physics simulation. | **Milestone 3.0-C** |
| **`infra`** | `Tools/AI3Diag.py`, CI gate integration, StandingStart Phase 3 merge ordering | 1. Land `orca/ai-standing-start` (`4ff79ff`) in StandingStart Phase 3 **before** rebasing Milestone `3.0-A` so standing-start launch revving + 5-red-lights integration stays clean.<br>2. Register `UnrealTour.Drive.AI3Racecraft` and `R1–R8` gates into CI acceptance once `3.0-A/B/C` land. | Non-breaking; AI 2.0 unit tests (`MultiCarAI`, `SpaMultiCarAI`) remain green throughout every milestone. | **Pre-3.0-A** & **Milestone 3.0-C** |

---

## 7. Summary of Key Innovations: AI 2.0 vs Rejected AI 2.5 vs AI 3.0

| Capability | AI 2.0 (Current) | Rejected AI 2.5 Concept | **AI 3.0 (This RFC)** |
|---|---|---|---|
| **Tactical Horizon** | Single scalar `max(\|K\|)` | Slightly longer scalar lookahead | **Full 2–3 corner `FTacticalCircuitGraph`** (`U_pass`, `U_exit`, `P_aero`, linked-complex handover) |
| **Spatial & Safety Model** | Pairwise closest car + `bAheadBraking` kill switch & `3.95–7.5 m` inline lockouts | Relaxed static thresholds | **360° Dynamic Occupancy + 2–4 s Kinodynamic Trajectory Predictor + Continuous Corridor Graph & TTC** |
| **Off-Line Cornering Speed** | Crude `0.68x` straight braking penalty (`60–95 m` early braking!) | Tweaked multiplier | **Exact Displaced-Arc Curvature + Coupled Friction-Ellipse ggv Solver** |
| **Aero Wake & Dirty Air** | `48 m` cutoff, uniform `-14%` downforce | Risked arcade `95 m` slipstream | **Strict FIA GT3 65–70 m decaying wake + asymmetric front-biased dirty-air washout (`-19% F / -9% R`) + Dirty-Air Escape Line** |
| **Offensive / Defensive Plays** | 1 basic pass + broken `0.6 m` defense | Slightly wider defense | **6 Offensive Plays (O1–O6) + 4 Defensive Plays (D1–D4) + Formal FIA Rules of Engagement Verifier** |
| **Field Diversity & Human Feel** | 2 near-identical profiles (`9–12 cm` spread), zero thermal awareness | Minor weight tweaks | **6-Axis Orthogonal Driver DNA + 8 Archetypes + Shared V/Base/U QP Line Families (`0.45–1.5 m` spread) + Pressure Micro-Mistakes + Step 13 MF6.2 3-Zone Thermal Coupling** |
| **Code Architecture** | 2,500-line monolith across 2 files | More `if` branches in monolith | **6 pure-C++ modules under `Source/UnrealTour/AI/`**, `0` heap allocs/tick, `<= 0.45 ms` (8 cars), 100% deterministic |

---

## 8. Open Questions for Owner Sign-Off Before Milestone 3.0-A

1. **Aero Wake Tuning Authority:** Confirm `physics` team ownership for the small `TourAero::FAeroMap::GT3Race()` 65–70 m wake & asymmetric front/rear dirty-air split (`-19% F / -9% R`) in Milestone `3.0-A`, or approve `ai` submitting a PR co-reviewed by `physics`.
2. **Grid Pace Spread Philosophy:** Confirm whether the default 8-car Spectate grid should run a **tight competitive spread (`~0.15–0.45 s/lap` across P1–P8 for dense pack battles)** or a **broader real GT World Challenge field spread (`~0.50–1.00 s/lap` with natural front-runners vs midfielders)**. *(Recommended: tight `0.20–0.50 s/lap` on default Spectate so all 8 cars stay in multi-corner combat over 3-lap sessions, with broader spread available via DNA presets.)*
3. **Human Micro-Mistakes on High Difficulty:** Confirm whether `High` difficulty should retain subtle pressure-induced micro-mistakes (`~15–25 ms` brake-point jitter under `< 0.5 s` sustained rear pressure) for lifelike pro racing, or keep `High` strictly zero-error on clean-air solo laps (recommended: **zero error in clean air on `High`, subtle pressure/thermal-only micro-variance when actively hunted `< 0.6 s` in multi-car traffic**, preserving `R7` solo hotlap purity!).
