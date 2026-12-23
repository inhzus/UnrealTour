# Step 01 Research: Physics-loop architectures, numerical literature and UE 5.9 / Chaos integration

Status: research and design note for the resident physics program lead. No C++ or config changes are made by this
workstream. Branch `orca/loop-research`, based on `orca/physics-overhaul` at `3b23c2a`.
Evidence was collected on 2026-12-23. Citations were fetched directly or verified from indexed bibliographic/source records; access limits are stated explicitly in the reference list.

Evidence labels used below:

- **[P] Primary/confirmed**: developer/company publication, official documentation, or UE 5.9 engine source on this
  machine (`C:\Program Files\Epic Games\UE_5.9`, `Build.version` 5.9.0, CL 61469031, `++UE5+Release-5.9`).
- **[S] Secondary**: reputable interview/press repost or third-party documentation of a primary statement.
- **[C] Community estimate**: forum/test measurement, not a vendor statement.
- **[U] Unverified**: no credible public source found; do not treat as a requirement or fact.

---

## 1. Mature simulator loop architectures

### 1.1 Summary table

| Product | Physics cadence and inner rates | Ordering / subsystem notes | Host, threading and output | Replay / determinism | Sources |
|---|---|---|---|---|---|
| **iRacing** | Physics forces at **360 Hz**; forces are evaluated **twice per update step**, so player tyre-force evaluations are at least `4 x 2 x 360 = 2880/s`, more on kerbs. | Tyre force is the high-rate work; chassis physics step is 360 Hz. Community/secondary repost of iRacing: game logic runs at **60 Hz**, with an inner loop of 6 physics samples (360 Hz) per 60 Hz tick. Exact per-wheel ordering and brake/drivetrain rates are not public. | Physics is decoupled from FFB delivery: 360 Hz FFB samples are sent to wheel firmware in 60 Hz batches (reported ~16 ms added latency). | Replay/determinism policy not documented publicly. | [S1]–[S4] |
| **rFactor 2 / Studio 397** | **400 Hz physics**, **2400 Hz tyres** ("400 Hz (and 2400 Hz for the tyres)"). Studio 397 docs use 400 Hz as the default physics rate for ABS sampling. | Tyre/contact-patch model (TGM, brush/QSA, localised point accelerations) runs faster than the chassis step. Exact force-sum and per-subsystem order not published. | Physics thread hosts plugins directly; Studio 397 rewrote timing code for 400/2400 Hz and warned that slow plugins delay the physics thread. FFB commonly reported at 400 Hz **[C]**. | Replay format exists; deterministic-replay guarantees not publicly documented. | [S5]–[S9] |
| **Assetto Corsa** | **333 Hz physics**; 3 ms budget per step. | FFB runs with physics but skips steps via `FF_SKIP_STEPS` (default 1, ~150 Hz). | If physics cannot finish in 3 ms the game runs slower than real time (slow motion). | Not documented publicly. | [S10] |
| **Assetto Corsa Competizione** | **400 Hz** (v1.8+); all critical components (tyres, suspensions, springs, dampers) and FFB update at 400 Hz. | v1.8 introduced "variable component tick frequency" and multithreading instead of a monolithic engine loop. At 250 km/h (69 m/s) tyre/ground detection moved from every 21 cm (v1.7) to 17 cm (v1.8). | Multithreaded job division; FFB 400 Hz. | Not documented publicly. | [S11] |
| **Automobilista 2 (Reiza / Madness)** | **720 Hz physics** and up to 360 Hz controller tick (Madness originally 600 Hz physics/controller). | Reiza notes audio, physics and controller tick rates interact and "ought to remain somewhat in sync"; audio was raised above AMS1's 120 Hz. AMS1 (same Reiza custom engine lineage): 720 Hz physics, plugin/FFB rate capped at 360 Hz. | Project CARS-era Madness statement (2015): physics runs independently of render/main threads on 2 cores at 600 Hz, pushing positions to a render bridge at 600 Hz; PhysX is only 50 Hz and is not used for SETA tyres or chassis constraints. | Not documented publicly. | [S12]–[S14] |
| **Gran Turismo 7 (Polyphony)** | **[U]** No public fixed-step rate, substep count or integrator description found. Official update notices describe model changes (suspension geometry, damping, tyre heating/wear, kerb stability, ride-height aero), not the loop. | Unknown. Any specific GT7 Hz/substep figure should be treated as unverified. | Unknown. | Unknown. | [S15] |
| **BeamNG.drive** | **2000 Hz physics = fixed 0.5 ms simulation steps** by default on a dedicated physics thread; `-physicsfps` can change it (e.g. 4000 Hz) but 2000 Hz is the supported standard. | Graphics frames are variable and independent; each physics step advances exactly 0.5 ms; node/beam soft-body, collisions, friction, aero etc. run in the physics core. | At frame start BeamNG predicts the next frame time and computes the number of 0.5 ms steps to reach it; below 20 FPS it enters slow motion. UI has its own update cycle. | Deterministic Mode fixes physics timing independent of rendering (speed factors), but documentation explicitly says it "does not (yet) lead to deterministic simulation for every scenario". | [S16]–[S18] |
| **RaceRoom** | **Fixed 400 Hz physics**, guaranteed by running multiple physics ticks inside one logic loop to catch up when the CPU is slow. | Physics behaviour is intended to be identical for everyone; FFB was historically tied to logic-loop rate (degraded in large grids), now optimised to hold 400 Hz. | Separate physics/output rate from logic loop; no further substep detail published. | Not documented publicly. | [S19] |
| **Le Mans Ultimate** | Official: **400 Hz physics** engine (pMotor 2.5, derived from rFactor 2; brush tyre model) drives FFB. Community measurement reports ~2400 Hz internal update and 400 Hz FFB every 6th cycle **[C]**. | Studio 397 / rFactor 2 lineage. | 400 Hz physics directly translated to FFB per official page. | Not documented publicly. | [S20], [S21] |

### 1.2 What the mature sims actually share

1. **Fixed-step inner simulation is the norm, even when the outer frame is variable.** Rates span roughly 333–720 Hz
   for rigid-car sims and 2000 Hz for BeamNG's soft-body structural model. None of the fetched sources describes a
   variable-step game physics loop for the vehicle chassis.
2. **The highest-rate work is tyre/contact, not the chassis.** rFactor 2 runs tyres at 2400 Hz while chassis physics
   runs at 400 Hz; iRacing evaluates tyre forces twice per 360 Hz step (≥2880 force evaluations/s); ACC moved the
   whole critical set plus contact detection to 400 Hz and made component tick rates selectable. Brake/drivetrain
   sub-rates are not publicly specified by any of these vendors.
3. **The physics thread is decoupled from rendering and game logic.** Madness pushes positions to a render bridge at
   physics rate; BeamNG predicts frame time and runs 0.5 ms steps on its own thread; RaceRoom does catch-up ticks in
   the logic loop; ACC uses multithreaded jobs; rFactor 2 explicitly keeps plugins on the physics thread and had to
   fix timing code to hold 400/2400 Hz reliably.
4. **FFB has its own delivery constraint.** iRacing sends 360 Hz samples in 60 Hz batches for wheel-firmware
   playback; AC skips FFB steps by default (~150 Hz); AMS caps FFB/plugins at 360 Hz even with 720 Hz physics;
   RaceRoom now holds 400 Hz FFB alongside fixed 400 Hz physics. FFB rate should be designed as an output contract,
   not assumed equal to the physics rate.
5. **Determinism is rarely guaranteed by the vendor loop.** BeamNG is the only fetched vendor that publishes an
   explicit deterministic-timing mode, and it still warns that other nondeterminism sources remain. For UnrealTour,
   replay equality therefore needs its own contract, not an assumption inherited from any simulator or engine.
6. **Real-time overrun is handled explicitly.** AC slows down (3 ms/step budget); RaceRoom catches up with multiple
   ticks; BeamNG enters slow motion below 20 FPS; rFactor 2 warns higher rates increase the chance of falling out of
   real time. Silent time loss is the failure mode to avoid in our loop.

---

## 2. Numerical and vehicle-dynamics literature

### 2.1 Integrator comparison for stiff vehicle systems

For the linear oscillator `x'' + 2*gamma*x' + omega0^2*x = 0` (`omega0 = sqrt(k/m)`, `gamma = c/(2m)`), the
textbook stability results are:

| Scheme | Order | Force evals/step | Stability (undamped) | Damping / energy behaviour | Fit for UnrealTour |
|---|---:|---:|---|---|---|
| Explicit Euler (`x` then `v` using old state) | 1 | 1 | **Unstable for any h > 0** (amplification `sqrt(1+(h*omega)^2) > 1`). With linear damping stable only for `h <= 2*gamma/omega0^2 = c/k`, which collapses as `c -> 0`. | Adds energy at high frequency; worst choice for springs/dampers. | **Reject** for suspension/tire dynamics. [N1], [N5] |
| **Semi-implicit (symplectic) Euler** (velocity first, then position with new velocity) | 1 | 1 | **Stable for `h*omega0 < 2`**; with explicit linear damping the condition is `(h*omega0)^2 + 4*zeta*(h*omega0) <= 4` (derived from the 2x2 update matrix). | Conserves energy on average; symplectic form avoids secular energy drift on oscillatory modes. | **Default**; matches Chaos rigid-body integration [U7]. |
| Velocity Verlet | 2 | 1 | Stable for `h*omega0 < 2`. | Good long-term energy behaviour; needs force at predicted new position (awkward with velocity-dependent tire/damper laws). | Acceptable alternative; not needed for Step 1. [N1], [N2] |
| Classical RK4 | 4 | 4 | Imaginary-axis stability limit `|h*omega0| <= 2*sqrt(2) ~= 2.83`; not A-stable. | No symplectic energy guarantee; 4x force cost; small stability gain over semi-implicit Euler for oscillatory modes. | Not cost-effective for full vehicle force model. [N1] |
| Implicit Euler | 1 | implicit solve | Unconditionally stable (A/L-stable) for the linear oscillator. | Strong numerical damping; kills stiff modes but distorts handling/energy. | Use only locally for a very stiff DOF if needed. [N1], [N3] |
| Trapezoidal (Crank–Nicolson) | 2 | implicit solve | A-stable; not L-stable; stiff modes oscillate/ring as `z -> -inf`. | No numerical damping at high frequency. | Not preferred for stiff contact. [N3] |
| **TR-BDF2** (trapezoid + BDF2, Bank et al. 1985) | 2 | implicit solve | A- and L-stable. | Controlled damping of stiff modes; standard in stiff circuit/device simulation. | Candidate only if a new stiff DOF (e.g. wheel spin/hydraulics) cannot be substepped cheaply. [N3], [N4] |

Notes and limits:

- Hairer, Nørsett & Wanner (1993) and Hairer, Lubich & Wanner (2006) are the reference texts for stability regions,
  stiff order reduction, symplectic integrators and energy behaviour [N1], [N2], [N3]. Erin Catto's GDC 2015
  "Numerical Methods" slides give the game-physics version: semi-implicit Euler is conditionally stable, "conserves
  energy on average", is cheap, and implicit Euler is stable but damped [N5].
- **UnrealTour stiffness check (illustrative, from current code constants):** `WheelRateBase = 51,000 N/m` at
  the 1,300 kg reference mass (2.0 Hz ride frequency) scales with the 2,435 kg car to ~95.5 kN/m per corner;
  `DamperBumpBase = 4,400 Ns/m` / `DamperReboundBase = 5,600 Ns/m` give damping ratios ~0.54 / ~0.69. The
  undamped semi-implicit limit is `h < 2/12.5 rad/s ~= 0.16 s`; the damped bound is ~0.08 s. Even a worst-case
  bump-stop slope plus unsprung wheel-hop mode (say 40 kg unsprung, ~0.5 MN/m combined rate, `omega ~= 110 rad/s`)
  gives `2/omega ~= 18 ms`, still ~17x larger than our 1/960 s (1.04 ms) inner step. The binding constraints are
  therefore **tire relaxation, contact/kerb sampling, and any future wheel-spin/unsprung DOFs**, not the main
  ride spring. (Assumed unsprung mass and bump-stop range are estimates, not measured.)
- **Energy drift/numerical damping:** symplectic Euler/Verlet do not have secular energy drift on oscillatory
  modes [N2]; explicit Euler pumps energy; implicit/trapezoidal options add numerical damping. Any future switch
  to implicit integration must be evaluated against handling/energy fidelity, not just stability.

### 2.2 Tire relaxation-length transient integration

- Pacejka's *Tire and Vehicle Dynamics* (3rd ed., 2012) is the standard reference for relaxation length and
  transient tire behaviour [N8]. A widely used single-contact-point linear transient form (Pacejka; also derived
  in Hackl 2019, Eq. 2.31) is
  `sigma_c * d(alpha')/dt + |v_x| * alpha' = -v_sy*`, with relaxation length `sigma_c` of the order of half a
  contact-patch length [N11]. In time-constant form the slip state obeys `tau * d(s)/dt + s = s_target`,
  `tau = sigma / |v|`.
- **Adams/Tire** exposes the same mechanism as a linear transient model with longitudinal/lateral relaxation
  lengths (`TRANSIENT = 'YES'`, `REL_LEN_LON`, `REL_LEN_LAT`, sample value 0.3 m) [N12]. The online help page
  returned 403 on direct fetch, so this is recorded as vendor documentation seen through the search index rather
  than a full-text read.
- **UnrealTour already uses the right numerical form.** `TourTire.cpp` `UpdateRelaxation` uses exact exponential
  updates `s += (s_target - s) * (1 - exp(-Dt/tau))` with `RelaxLongM = 0.08 m`, `RelaxLatM = 0.40 m`, and a
  3 m/s low-speed floor [L2]. At 300 km/h (`v = 83.3 m/s`), `tau_long = 0.96 ms` and `tau_lat = 4.8 ms`; at
  100 km/h, 2.9 ms / 14.4 ms; at the 3 m/s floor, 26.7 ms / 133 ms. Since the inner step is 1.04 ms, the
  longitudinal relaxation time can be **smaller than one step**. At 300 km/h an explicit Euler update has error
  amplification `1 - h/tau = -0.085` (sign-alternating overshoot) whereas the exact error amplification is
  `exp(-h/tau) = +0.338` (exact step fraction `0.662`), and explicit Euler goes unstable if `tau < h/2`. Keep exact
  exponential (or exponential Euler) updates.
- **Substep coupling caveat:** exact exponential is exact only for a piecewise-constant target. `s_target` changes
  every inner step with slip/load/surface, so evaluate the target and relaxation once per inner step at 1/960 s
  (already the design), not once per outer solver step. If the force law is later evaluated at multiple contact
  points, relax each point's slip or use a relaxation state updated at the same rate as the target.

### 2.3 Contact/kerb sampling and wheel footprint / tunneling

- Discrete ground sampling can skip a kerb edge or narrow bump when the distance travelled per sample exceeds the
  feature width. Studio 397's ACC v1.8 blog quantifies exactly this: at 250 km/h the car travels 69 m/s, so
  tyre/ground detection moved from every 21 cm at 333 Hz to every 17 cm at 400 Hz (a 20% improvement), which they
  credit for better kerb/tyre and spring/damper behaviour [S11]. Multiplying ACC's own numbers: `69/333 = 20.7 cm`
  and `69/400 = 17.25 cm`.
- **UnrealTour today:** one midpoint sample per wheel per inner substep in `TourContact::SolveClassified`
  (`P.Ground = Mount + Speed*(0.5*H)`), with `H = 1/960 s` at the 1/960 policy [L1]. At 250 km/h the sample
  spacing is `69.4/960 = 7.2 cm` (3.6 cm half-step offset around the pose); at 361 km/h (~100 m/s) it is ~10.4 cm.
  That is already finer than 400 Hz ACC (17 cm), but still a single point: a kerb edge or thin ridge narrower than
  ~7–10 cm can be missed or hit one step late, and the 0.5-step prediction only accounts for translation, not yaw
  and roll motion between steps.
- **Mitigations to evaluate in Step 1 design (no code change here):** (a) sample at least start/end of the step
  (`Mount` and predicted `Mount + Speed*H`) or two points per wheel when yaw rate/speed exceed a threshold;
  (b) add a swept query or conservative footprint test against kerb/floor height fields; (c) track surface
  transitions with hysteresis and a per-step surface classification; (d) use higher inner rate only for contact
  sampling if profiling shows cost, rather than globally. Chaos's own CCD does not cover our custom height-field
  queries, so tunneling analysis must be ours.

### 2.4 Force/torque summation and Newton–Euler consistency

- Rigid-body dynamics: `F_total = sum_i F_i` (plus gravity), `tau_com = sum_i (r_i x F_i)`, and body-frame
  inertia satisfies `I * omega_dot + omega x (I * omega) = tau_com`; see Featherstone [N7], Milliken & Milliken
  [N9], Gillespie [N10]. Applying tire, aero and floor forces at their contact/CP points as `r x F` is the correct
  torque bookkeeping; internal suspension forces must cancel between chassis and unsprung bodies and must not be
  double-counted when unsprung DOFs are added.
- **Chaos integration order (UE 5.9 source):** `FPBDRigidsEvolutionGBF::Integrate(Dt)` updates velocity first
  (`V += Acceleration*Dt`, `W += AngularAcceleration*Dt`, plus impulses; drag/damping after by default; optional
  gyroscopic adjustment), then `P += V*Dt` and rotation from `W`; it clears `LinearImpulse` and `AngularImpulse`
  each step [U7]. This is semi-implicit Euler. UnrealTour's predictor `FBody::Advance` also updates velocity before
  position [L1], but uses a first-order normalized quaternion update and a predictor-only angular damping
  (`W *= 1 - 0.68*Dt`) that is not committed.
- **Current UnrealTour commit path:** `TourContact::SolveClassified` sums per-substep forces/torques and averages
  `Force/N`, `Torque/N`; `Commit` adds `Force*Dt` and `Torque*Dt` as impulses via `SetLinearImpulse` /
  `SetAngularImpulse` without writing pose/velocity, and the next callback re-seeds from Chaos [L1], [L3]. This is
  the right ownership boundary (Chaos is the only rigid-body integrator), but it is a **first-order split**:
  nonlinear forces are averaged over the outer dt and applied as one impulse, while Chaos integrates the chassis
  once per callback. Convergence tests in Step 1 should quantify this split error against halving the outer dt.

---

## 3. Unreal Engine 5.9 / Chaos integration facts

### 3.1 Callback API and loop placement

- `Chaos::TSimCallbackObject<TInput,TOutput,TOptions>` is the supported physics-step callback API. The external
  (game thread) side pushes inputs at its own rate; the internal (physics) side consumes inputs by timestamp and
  can emit one output per step [U3]. `ISimCallbackObject` header comments require callbacks to be **pure**:
  "same inputs ... exact same output and ... same simulation changes", because resimulation caches results; it
  also supports ordering via `ExecutionOrder` [U3].
- `OnPreSimulate_Internal()` is called before a simulation step and its header explicitly notes: **"not once per
  sub-step when sub-stepping is enabled"** [U3]. Per-integration-substep work requires registering
  `PreIntegrate`, `PostIntegrate`, `PreSolve` or `PostSolve` options instead [U3]. Our current custom inner loop
  (`SolveClassified` calling `State.Advance` N times) lives entirely inside `OnPreSimulate_Internal` and is not
  affected by this, but any future move to Chaos-owned substepping must respect it.
- `GetDeltaTime_Internal()`/`GetSimTime_Internal()` supply the solver step dt and sim time; `GetDeltaTime_Internal`
  is the per-solver-step dt (`MLastDt`), not the render frame dt when substepping splits a frame [U3], [U7].
- `FAsyncPhysicsTickCallback` (the `Tick Physics Async` path) is itself a `TSimCallbackObject` with
  `Presimulate | RunOnFrozenGameThread`; its `AsyncPhysicsTickComponent`/`Actor` callbacks therefore still run on
  the game thread. Epic staff (Sergio Gardeazabal, Epic, Feb 2025) confirm this and recommend implementing a
  dedicated `TSimCallbackObject` for physics-step-level work; the async tick has a non-trivial performance impact
  and is kicked off by the game thread (not 1:1 with GT frames) [U4].

### 3.2 Fixed vs variable dt, substepping and async physics (UE 5.9 defaults vs UnrealTour)

| Setting / mechanism | UE 5.9 default (source) | UnrealTour (`Config/DefaultEngine.ini`) | Behaviour in source |
|---|---|---|---|
| `bSubstepping` | `false` | **`true`** | With substepping, `FChaosScene::SetUpForFrame` clamps frame dt to `min(frame, MaxSubsteps*MaxSubstepDeltaTime)` and sets solver max dt/substeps. | [U2], [U7] |
| `MaxSubstepDeltaTime` | `1/60 s` | **`0.008333334 s` (1/120)** | Non-async split: `NumSteps = ceil(Dt / MaxDeltaTime)` (capped by `MaxSubsteps`); each step's `InternalDt = Dt/NumSteps`. | [U7] |
| `MaxSubsteps` | `6` | **`24`** | `SetUpForFrame` clamps frame dt to `MaxSubsteps*MaxSubstepDeltaTime` (0.2 s here; excess time is dropped/slow motion). Defaults for non-substep non-async `MaxPhysicsDeltaTime = 1/30`. | [U7] |
| `bTickPhysicsAsync` | `false` | **not set → false** | Only when true does `FPhysScene_Chaos` pass `AsyncFixedTimeStepSize` as the solver's fixed dt. | [U7] |
| `AsyncFixedTimeStepSize` | `1/30 s` | n/a | Fixed step when async: `AccumulatedTime += Dt; NumSteps = floor(AccumulatedTime/InternalDt); InternalDt = AsyncDt`. `InDt == 0` is a special flush case that integrates leftover accumulated time with variable dt. | [U7] |
| `p.MaxPhysicsStepsPerGameTick` | `3` | default | In `DoNoBlock` async mode, steps beyond the cap are dropped; `p.AsyncPhysicsBlockMode` default `0` blocks on past GT frames, `2` does not block and may drop steps. | [U7] |
| Async interpolation | `p.UseAsyncInterpolation=1`, `p.AsyncInterpolationMultiplier=2` | default | Interpolation looks back a multiple of fixed dt; block mode `1` guarantees a future output for interpolation from 2 frames back. | [U7] |
| `bEnableEnhancedDeterminism` | `false` | not set | Calls `Solver->SetIsDeterministic(...)`; `p.Chaos.Solver.Deterministic` overrides (`-1` config, `0` off, `1` on). | [U7] |
| `PhysicsPrediction` (network resim) | experimental, off | not set | Requires `Tick Physics Async`; caches rewind data on the client when enabled. | [U7] |

Key consequences:

- **Substepping and async physics are mutually exclusive** per Epic staff (March 2025): "Substepping Async is not
  used anymore and should be deprecated ... Substepping and Async Physics are mutually exclusive. In Async Physics
  if you want a smaller dt, you just set the Async dt to the smaller value you want" [U5].
- **Time can be lost silently.** The scene clamps frame dt to `MaxSubsteps*MaxSubstepDeltaTime`; inside the solver,
  if `NumSteps` hits `MaxSubsteps` it caps `InternalDt = MaxDeltaTime` and drops the remainder. In the fixed async
  loop the non-blocking catch-up cap can drop steps; `PBDRigidsSolver.cpp` comments that its outer loop can lose
  energy if the timestep is below `MinDeltaTime` or if substeps are exhausted (logging warnings in checked builds)
  [U7]. Any production loop must log/count dropped or clamped time and shape the slowdown policy deliberately.
- **Epic's own substepping documentation** says UE 5 uses a variable frame rate, the physics engine works best
  with small fixed time steps, and sub-stepping divides frame time into sub-steps; the number depends on the max
  sub-step delta time and Max Substeps; collision callbacks are delayed until the final sub-step and can produce
  multiple callbacks per frame [U2].
- **Game-thread-fed controls are the weak point for network/resim.** Epic's "Networked Physics - Fundamentals"
  tutorial (written for UE 5.8) states that networked physics requires Chaos to run with a fixed delta time for
  deterministic client/server results, and that fixed delta time in Chaos requires running Chaos async; it also
  says never to read/write data directly across game and physics threads (marshal through AsyncInput/AsyncOutput),
  keep all simulation-affecting input/state complete so a resimulation does not desync, and notes that simulated
  proxies always desync because they forward-predict without knowing actual inputs for predicted frames [U6].
  The tutorial page is client-rendered; these points were recovered from its indexed text/search excerpts and
  match UE 5.9 source (`PhysicsPrediction` experimental, `UAsyncPhysicsInputComponent::ServerRPCBufferInput` is
  `Server, unreliable`, input is buffered by `ServerFrame`) [U6], [U7].
- **Server/client resim requirements:** `UAsyncPhysicsInputComponent` separates `GetDataToWrite()` (GT, should not
  be called from async tick) from `GetDataToConsume()` (async tick, read-only), buffering replicas by
  `ServerFrame` [U7]. Resim in `PBDRigidsSolver.cpp` replays frames at `GetAsyncDeltaTime()` fixed dt and can
  coalesce frames under budget pressure; callbacks must be pure or cached results will not match. For UnrealTour
  this means all vehicle state that affects forces (tire relaxation, thermal, battery, brake/ABS state, assists)
  must be either in the marshalled input/state or deterministically derivable inside the callback; current
  `FInput` carries `Controls`, `Battery`, `Vehicle` state and `FOutput` returns updated `Battery`/`Vehicle` [L1].

### 3.3 Determinism and multithreaded solver caveats in Chaos

- Determinism is opt-in and multi-layered: `FPBDRigidsSolver::IsDetemerministic()` is true if the solver flag is
  set, `MRewindData` exists, `p.Chaos.Solver.Deterministic >= 1`, or network physics prediction is enabled [U7].
  With the flag on, `FPBDRigidsEvolutionGBF::SetIsDeterministic` enables deterministic collision-constraint
  handling (midphase sorting, because "we detect collisions in parallel, so order is non-deterministic without
  additional processing") and deterministic `IslandManager` ordering [U7]. This costs "a bit more resources" per
  the settings header [U7].
- Solver partitioning changes the deterministic solve order: `p.Chaos.Solver.PartitionManager.Partitioning=2`
  (spatial regions) is documented as "a different but deterministic solve order, so results differ from the serial
  solve: validate your scenes" [U7]. Therefore determinism claims must pin solver settings/threading/partitioning,
  not just dt.
- **Multithreaded solver caveats:** Epic staff describe physics as "go[ing] wide across multiple threads at
  different stages of a single physics step" [U4]; parallel collision detection, island management and task
  scheduling all need explicit ordering to be deterministic. Floating-point reductions across threads and
  compiler contraction also matter for bit-exact digests. For UnrealTour's own callback, the force loop is a
  fixed per-wheel order loop (no parallel reduction), which is good; keep it that way and avoid reading GT state.
- **Render interpolation:** When async is enabled, Chaos provides its own interpolation (`p.UseAsyncInterpolation`,
  `p.AsyncInterpolationMultiplier`) [U7]; when it is not enabled (UnrealTour today), render interpolation must be
  supplied by the game. In either case, rendering must be a read-only consumer of physics history/state.

### 3.4 Current UnrealTour loop as found in the repository

| Element | Where | Current behaviour |
|---|---|---|
| Project physics config | `Config/DefaultEngine.ini` | `bSubstepping=True`, `MaxSubstepDeltaTime=0.008333334` (1/120), `MaxSubsteps=24`; async not enabled; `t.MaxFPS=120`. Test/tool scripts run `-UseFixedTimeStep -FPS=120/60/...` [L4]. |
| Substep policy | `TourPhysicsCore.{h,cpp}` [L4] | `FStepPolicy{MaxSubstep=1/960, MinSubsteps=1, MaxSubsteps=32}`; `PlanSubsteps` uses `ceil(Dt/MaxSubstep)` clipped, zero for bad dt; targets constant 1/960 inner step (8 steps at 120 Hz, 16 at 60 Hz, 4 at 240 Hz, 32 at 30 Hz when callback receives the whole frame). |
| Callback | `TourContactSim.cpp` `FTourContactCallback` [L1] | `TSimCallbackObject<FInput,FFeedback>` with default Presimulate; `OnPreSimulate_Internal` reads body from `FSingleParticlePhysicsProxy::GetPhysicsThreadAPI()`, gets `Dt = GetDeltaTime_Internal()`, calls `PlanSubsteps(Dt)`, runs `SolveClassified(... N=Substeps ...)`, averages loads, and `Commit(*Body, Out.Result, Dt)`. Outputs are drained on GT in `Finish(Dt)`, which warns and invalidates the lap if output time does not match frame dt. |
| Inner force loop | `TourContact.h` `SolveClassified` [L1] | For each inner step: one midpoint ground sample per wheel, unilateral spring/damper/bump-stop, anti-roll transfer, tire slip/force (including exact-exponential relaxation via `TourUltra::Step`), aero, floor contact; sum forces/torques about COM with `Arm[I] ^ F`; `Record`; average `Force/N`/`Torque/N`; advance local `FBody` predictor semi-implicitly to next substep. |
| Commit | `TourParticle.h` [L3] | Adds `Force*(100*Dt)` and `Torque*(10000*Dt)` (cm/kg unit conversion) to Chaos `LinearImpulse`/`AngularImpulse`; never writes pose/velocity; next callback re-seeds from Chaos. |
| Unsprung/tire internal integration | `TourSuspensionGeometry.cpp`, `TourTire.cpp` [L5] | `StepUnsprung` and `StepWheel` already substep internally at ≤1/960 s; tire thermal substeps at ≤0.05 s; relaxation exact-exponential. |

**Baseline observations for Step 1:** (1) Under project substepping, `PlanSubsteps(Dt)` sees the Chaos solver
step dt (≤1/120), not the render frame dt: a 30 Hz frame becomes four ~1/120 solver steps, each with 8 inner
substeps (32 total), while a 240 Hz frame gives 1/240 with 4 inner substeps. This is good for constant 1/960 inner
dt, but the callback invocation count and output count are not one-per-render-frame; telemetry and replay must
record `Substeps` per callback (already in `FFeedback`) and `solver_substeps`/`state_hash` columns (already added
in the overhaul telemetry). (2) The predictor's damping (`0.68/s`) and quaternion update are not identical to
Chaos's integration; the predictor is only a force-evaluation device and never feeds pose back, so this is
acceptable for now but should be documented and checked for convergence. (3) `SolveClassified` commits an average
force over the outer solver dt; a halved-outer-dt convergence test is the right proof.

---

## 4. Comparison of loop design alternatives

| Alternative | Pros | Cons | Evidence | Verdict for UnrealTour Step 1 |
|---|---|---|---|---|
| **A. Monolithic fixed-step loop** (own rigid body, own collision) | Total control of order, determinism and timing; simple to reason about. | Duplicates Chaos collision/CCD/queries and UE replication; loses engine features and networking path; high maintenance; major rewrite. | Classic fixed-step sims (BeamNG, rF2/ACC rates); Chaos already owns body integration and constraints [U7]. | **No** — keep Chaos as body/collision authority. |
| **B. Fixed outer + multi-rate inner substeps inside Chaos callback** (current shape, hardened) | Matches mature-sim pattern (high-rate force/tire inside fixed chassis step); preserves Chaos body, collision, CCD and networking hooks; 1/960 inner is finer than 400–720 Hz commercial rates for forces; direct control of relaxation/contact sampling. | Two integrators (predictor vs Chaos) with first-order force averaging; outer dt depends on Chaos solver step when substepping; `OnPreSimulate` is not per Chaos substep; callback timing/catch-up must be monitored. | rF2 400/2400 Hz, iRacing force 2x per step, ACC 400 Hz/contact distance, current tests. [S1], [S5], [S11], [U3] | **Yes, Step 1 default** — make the force contract explicit and add convergence/determinism proofs. |
| **C. Decoupled per-subsystem rates** (tire, suspension, drivetrain, brakes each own tick rate) | Cost control; ACC-style "variable component tick frequency"; can run tire faster than brake/thermal. | Cross-rate coupling/aliasing; synchronization and interpolation complexity; harder determinism and replay; telemetry ordering complexity; needs profiling evidence to justify. | ACC v1.8 variable component tick rates; rF2 multi-rate tyre/physics. [S11], [S5] | **Not yet** — consider per-subsystem exponential/substep only for specific expensive or stiff stages (e.g. thermal, relaxation) after profiling. |
| **D. Variable-step / implicit solver** | Handles very stiff systems and larger steps; implicit damping stabilises wheel-hop/contact modes; TR-BDF2 is A/L-stable. | Nonlinear solves per step; cost and real-time jitter; numerical damping changes handling/energy; hard to make deterministic and replayable; overkill for current stiffness bounds. | Hairer & Wanner, TR-BDF2, Catto. [N1], [N3], [N4], [N5] | **No for Step 1** — use exact exponential for relaxation and semi-implicit ≤1/960 for new DOFs; revisit if Stage 4/5 adds very stiff wheel/bake modes that fail step-halving tests. |
| **E. Chaos-native async fixed dt + custom force callback** | Engine-owned fixed physics clock independent of render; async tasks and interpolation; required path for networked resim/prediction; `TSimCallbackObject` gives physics-step execution with marshalled inputs. | `Tick Physics Async` is marked experimental; async tick callbacks run on GT (custom callback needed); catch-up drops steps if capped; substepping and async mutually exclusive; project-wide compatibility (other actors/components) and input replication work; async is not default in 5.9. | UE 5.9 source/settings and Epic staff statements. [U2], [U4], [U5], [U6], [U7] | **Target after Step 1 gate** — add a fixed-async validation track; switch default only after determinism, compatibility and performance pass. |

---

## 5. Recommendations for UnrealTour Step 1

### 5.1 Decision summary

| Area | Recommendation | Evidence / acceptance |
|---|---|---|
| Authority / loop order | Chaos remains sole rigid-body integrator (`Integrate`, semi-implicit Euler). UnrealTour callback is a pure force model: read PT state → consume timestamped input → for each inner substep sample ground/kerb/floor at midpoint (optionally start/end), compute suspension/ARB → tire relaxation → tire/brake/drivetrain/aero → sum `F = ΣF_i`, `τ = Σ(r_i×F_i)` → advance predictor with the same semi-implicit order → commit **one** averaged impulse to Chaos per solver step. Never write pose/velocity; re-seed each callback. | Matches Chaos `Integrate` order [U7], current contract [L1]/[L3], Newton–Euler [N7], mature-sim pattern [S1], [S5], [S11]. |
| Default rates | Target outer solver step **120 Hz (1/120 s)**, inner force/contact step **1/960 s (1.0417 ms) = 8 inner substeps** per 1/120 callback; for a callback receiving the whole frame, 30/60/240 Hz outer gives 32/16/4 inner substeps. Keep max 32 inner substeps and guard bad dt. Raise project `MaxSubsteps` from 24 to at least 32 if >0.2 s hitches should not silently lose time (and log clamps); keep `MaxSubstepDeltaTime=1/120`. | 1/960 inner is finer than 400–720 Hz commercial force rates; current policy already tests 30/60/120/240 Hz [L4]. |
| Integrator | Semi-implicit Euler for chassis (Chaos) and predictor; exact-exponential relaxation (already) and exponential/semi-implicit treatment for future unsprung/wheel-spin DOFs at ≤1/960. Do **not** adopt RK4 or a global implicit solver in Step 1. Align predictor rotation with Chaos's angular integration or use the exponential map; document/remove predictor-only `0.68/s` damping if it affects predicted contact state. | Stability/energy analysis [N1]–[N5]; current stiffness bounds ≤0.16 s vs 1.04 ms; convergence tests required. |
| Input sampling/interpolation | Capture controls on GT with timestamp; marshal through the callback input queue keyed to physics step/time; hold or linearly interpolate inputs between bracketing GT samples for multi-step solver frames; latch discrete events (shift/ABS reset/mode) on the first affected step; never read GT state or wall clock in callback. Include input digest in telemetry/replay. | Callback purity and timestamped input marshalling [U3], [U6]; network tutorial requires complete input in AsyncInput. |
| Render interpolation | Renderer reads physics history; interpolate chassis/wheel transforms with `alpha = physicsAccumulator / renderDt` (or use Chaos async interpolation when async is enabled). Never feed rendered pose/velocity back into the callback. FFB/audio consume timestamped physics outputs at a fixed rate, independent of render. | Engine async interpolation [U7]; iRacing/AC/AMS/RaceRoom show FFB cadence is an output contract, not equal to physics rate [S2], [S10], [S13], [S19]. |
| Determinism | Contract: same binary/platform + same timestamped inputs + fixed dt ⇒ bit-identical state digest. Pin solver settings (`p.Chaos.Solver.Deterministic=1` or `bEnableEnhancedDeterminism=true` for replay/network validation, measure cost), fixed threading/partitioning, no GT reads/random/wall time, pure callback. Current `-UseFixedTimeStep` test path stays the regression gate; add an **async fixed-dt 120 Hz** validation track (`bTickPhysicsAsync=True`, `AsyncFixedTimeStepSize=1/120`, `bSubstepping=False`) and only switch the production default after gate passes. | Chaos determinism flags/ordering caveats [U7]; async fixed dt requirement for network/resim [U6]; BeamNG shows deterministic timing alone is not sufficient [S18]. |
| Telemetry / proof | Record per step: outer dt, Chaos step dt, planned/actual substeps, inner h, solver time, input digest, state digest, force/torque sums, per-wheel contact/load/relaxation state, clamped/dropped step counters. Add tests: (1) substep policy & dt guards; (2) step-halving convergence (1/480 → 1/960 → 1/1920) for launch/brake/corner/kerb/drop; (3) replay digest equality repeated and across fixed schedules (30/60/120/240 and async 120); (4) contact/kerb edge sweep vs speed (up to top speed) and footprint sampling; (5) stability sweep for relaxation, bump stops, damping and any unsprung mode; (6) performance p99/worst-window against existing Stage 1/10 budgets and per-stage breakdown. | Existing `TourPhysics` tests/replay/hash [L4]; Stage 1 plan budgets; ACC contact-distance evidence [S11]; numerical/relaxation analysis above. |

### 5.2 Loop order (concrete, per UnrealTour solver step)

1. **Begin solver step** (`OnPreSimulate_Internal`, physics-thread state): read `GetDeltaTime_Internal()` and
   `GetSimTime_Internal()`; read Chaos body state via `Read(*Body, gravity)`; pull the input/state record matching
   this physics step (controls, battery, vehicle persistent state); validate dt/inputs.
2. **Plan**: `PlanSubsteps(Dt, FStepPolicy{MaxSubstep=1/960, ...})`; record outer dt, `N`, `h = Dt/N`; note
   callback dt may be a Chaos solver substep, not a render frame.
3. **For each inner substep `j = 0..N-1`**:
   1. predicted pose/speeds → wheel mount/contact midpoints (`Mount + Speed*(h/2)`), with optional end-of-step
      sample for high speed/yaw or kerb-adjacent wheels;
   2. surface height + surface kind (asphalt/kerb/grass/…) + floor; unilateral suspension/anti-roll;
   3. tire relaxation (exact exponential for current slip state), tire combined-slip forces, brake/drivetrain/
      battery/thermal state;
   4. aero/floor forces at their centers of pressure/contact; sum all forces and torques about COM:
      `F = Σ F_i`, `τ = Σ (r_i × F_i)` (exclude gravity owned by Chaos, include it in predictor);
   5. accumulate `F/N`, `τ/N`; advance local predictor for the next substep with semi-implicit Euler (velocity
      first, then position; exponential/renormalised rotation), matching Chaos's integration order.
4. **Commit once**: add averaged `F*Dt` / `τ*Dt` as linear/angular impulses to the Chaos body; do not set pose or
   velocity. Preserve any external impulses as `Commit` does today.
5. **Publish output**: write per-wheel diagnostic samples, averaged loads, `Substeps`, `solver_dt`, digests and
   any state needed by GT; GT drains outputs with time validation (keep the current mismatch warning/invalid-lap
   behaviour, and also log when Chaos clamped/dropped solver steps).

### 5.3 Open questions to close before locking Step 1

1. **Production clock choice:** stay on Chaos substepping with fixed-frame test/benchmark mode, or adopt async
   fixed `1/120` for gameplay? Async gives an engine-owned fixed clock independent of render and enables resim,
   but is experimental and changes GT/PT synchronization project-wide. The report recommends keeping current
   substepping as the Step 1 baseline and gating an async track; the lead must decide the migration order.
2. **Is 120 Hz outer enough for feel and accuracy?** 1/960 inner gives very high force rate, but chassis/Chaos
   state updates and output samples are at 120 Hz (or 240 Hz if async fixed step is set higher). Decide with
   step-halving error and FFB/telemetry latency measurements, not intuition.
3. **Contact sampling density:** one midpoint ray per wheel per 1/960 s (7.2 cm at 250 km/h, 10.4 cm at 361 km/h)
   vs two-point/swept sampling for kerbs and floor edges. Decide after a speed/kerb-edge sweep and cost measurement.
4. **Future DOFs:** unsprung mass, wheel spin, brake pressure lag and tire thermal will add stiffness; define
   now that any new DOF must pass an `h <= 2/omega_max` (damped tighter) check and a step-halving test, using
   exact exponential or semi-implicit substeps ≤1/960 before considering implicit/TR-BDF2.
5. **Determinism scope:** bit-exact only within one build/platform, or cross-platform/tolerance-based? This
   determines whether `bEnableEnhancedDeterminism` and pinned solver partition/threading are required in
   production, and what the benchmark digest contract can promise.
6. **Networking scope:** if multiplayer/rollback is planned soon, the pure-callback + complete-input/resim
   contract and `PhysicsPrediction` (experimental) must be designed now; if not, `UAsyncPhysicsInputComponent`
   rewind capture can remain out of scope but the callback purity rules should still be kept.
7. **Public-source gaps:** GT7 loop rates/substeps are unverified; brake/drivetrain sub-rates are unpublished for
   all referenced sims; rFactor 2 thesis full text and Adams online help were blocked by HTTP 403 (only abstract
   / index snippets verified). Do not let those gaps become invented numbers in later stages.

---

## References

### Simulator and vendor sources

- **[S1]** Dave Kaemmer (iRacing), "Physics Modeling: NTM V7 Info (plus more)", 2 March 2018, FAQ 11. https://www.iracing.com/physics-modeling-ntm-v7-info-plus/ — "360 Hz ... we calculate forces twice per update step ... 4x2x360 = 2880 times per second ... IEEE floats." (fetched; page shows Dave Kaemmer / 2 March 2018 in the article header; a footer author blurb is a site-template artefact).
- **[S2]** iRacing Support, "2023 Season 2 Release Notes [2023.03.07.02]": 360 Hz FFB mode for Logitech wheels, `enableFFB360HzInterpolated`. https://support.iracing.com/support/solutions/articles/31000169445-2023-season-2-release-notes-2023-03-07-02-
- **[S3]** iRacing Support, "2024 Season 2 Patch 1 Release Notes [2024.03.13.01]": Simucube 360 Hz mode enabled. https://support.iracing.com/support/solutions/articles/31000172730-2024-season-2-patch-1-release-notes-2024-03-13-01-
- **[S4]** SimXperience forum, "360hz Support for iRacing", reply by Bernard Villers Jr quoting iRacing: "we run our physics at 60 Hz ... inner loop at 360 Hz ... can't update the wheel more than 60 times a second ... wheel firmware ... adds 16 ms of latency." https://www.simxperience.com/forum/accuforce-v2-community-q-a-3/360hz-support-for-iracing-984 (secondary repost; original iRacing forum thread was OAuth-gated and could not be fetched).
- **[S5]** Studio 397, "Roadmap Update July 2019", 31 July 2019: timing code rewritten to run "400 Hz (and 2400 Hz for the tyres)"; plugins run directly on the physics thread. https://www.studio-397.com/2019/07/roadmap-update-july-2019/
- **[S6]** Studio 397 Forum, "Physics/FFB rates upgrade?", Marek Lesniak (Studio 397 Car Team), 18 March 2017: higher rates increase CPU impact and risk of not running in real time. https://forum.studio-397.com/index.php?threads/physics-ffb-rates-upgrade.54771/page-2
- **[S7]** Studio 397 Developers Guide, "Using the new Traction Control and Anti-Lock Brake system", last modified 28 September 2022: `ABSSampleRate` defaults to "the physics rate (400hz)". https://docs.studio-397.com/pages/viewpage.action?pageId=86638599
- **[S8]** Studio 397, "Return of the development blog, point-based accelerations for TGM (QSA) analysis", 25 December 2017: contact-patch/TGM localized accelerations, `CalcPointAccel`, stability limits in batch tests. https://www.studio-397.com/2017/12/6512/
- **[S9]** Domenico Preiti, "Optimisation of the tyre model in rFactor2 environment for AVEHIL professional simulator", MSc thesis, Politecnico di Milano, AY 2018/2019 (handle 10589/153184; abstract/indexed contents verified: brush model, contact-patch temperature, `.tgm` realtime/QSA parameters; full PDF returned HTTP 403). https://hdl.handle.net/10589/153184
- **[S10]** Kunos Simulazioni official forum, "Physics and FF frequency": Stefano Casillo (KS Dev Team), 31 March 2016 (333 Hz physics; `FF_SKIP_STEPS=1` default halves FFB rate; post #656986/#656991) and 11 April 2016 (physics thread `PHY > 100%` means unable to finish in 3 ms/step; slow motion; post #667481). https://www.assettocorsa.net/forum/index.php?threads/physics-and-ff-frequency.31453/ and `/page-4`
- **[S11]** Aristotelis (Kunos), "ACC Blog - Assetto Corsa Competizione v1.8 dev blog", 24 November 2021. https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/
- **[S12]** Renato Simioni (Reiza Studios), "Reiza September 2019 Development Update", 1 October 2019: physics tick 600 → 720 Hz, controller up to 360 Hz, audio/physics/controller coupling. https://forum.reizastudios.com/threads/reiza-september-2019-development-update.6837/
- **[S13]** Renato Simioni (Reiza Studios), "Pure FFB" forum thread, 10 March 2016: AMS1 physics tick 720 Hz; FFB/plugin rate capped at 360 Hz; rate changes (physics 360→720, plugins 90→360, input 100→500 Hz). https://forum.reizastudios.com/threads/pure-ffb.61/
- **[S14]** PC Gamer / Steam news, "Project CARS studio denies it intentionally crippled performance on AMD cards", 19 May 2015 (Slightly Mad Studios statement: PhysX 50 Hz, SETA/chassis custom, physics independent of render/main threads on 2 cores at 600 Hz, push to render bridge at 600 Hz). https://www.pcgamer.com/project-cars-studio-denies-it-intentionally-crippled-performance-on-amd-cards/
- **[S15]** Gran Turismo official, "Car Physics Simulation Model and Assist Settings Changes Notice (Update 1.31)", 30 March 2023 (suspension geometry/damping, tyre heating/wear/kerbs, aero ride height; no loop rates disclosed). https://www.gran-turismo.com/world/gt7/news/00_1462138.html ; update 1.71 notice also cites tyre/suspension physics revisions (search-indexed): https://www.gran-turismo.com/hk/gt7/news/00_3638095.html
- **[S16]** BeamNG Documentation, "Architecture", last modified 15 April 2025 (physics 2000 updates/s; graphics variable; UI separate cycle). https://documentation.beamng.com/beamng_tech/architecture/
- **[S17]** BeamNG Documentation, "Tight Coupling", last modified 18 April 2025 (exact 0.5 ms physics steps/2000 Hz, separate physics thread, frame prediction, 20 FPS slow-motion floor, `-physicsfps`). https://docs.beamng.com/beamng_tech/tools/cosimulationeditor/tight_coupling/
- **[S18]** BeamNG Documentation, "Deterministic Mode", last modified 13 May 2026 (`setPhysicsSpeedFactor`, constant timing decoupled from rendering; "does not (yet) lead to deterministic simulation for every scenario"). https://documentation.beamng.com/beamng_tech/deterministic_mode/
- **[S19]** RaceRoom Racing Experience, "Big Force Feedback Update", Steam announcement, 20 October 2026: fixed 400 Hz physics guaranteed by multiple ticks in one logic loop; FFB rate optimised to 400 Hz. https://steamcommunity.com/games/211500/announcements/detail/692023294602249639
- **[S20]** Le Mans Ultimate official, "The Game": pMotor 2.5 derived from rFactor 2, brush tyre model, 400 Hz physics engine directly translated to FFB. https://lemansultimate.com/the-game/
- **[S21]** Le Mans Ultimate community forum, "I measured FFB update rate using various methods" [C]: users measure ~400 Hz FFB and infer 2400 Hz internal update (every 6th cycle). Not a vendor statement. http://community.lemansultimate.com/index.php?threads/i-measured-ffb-update-rate-using-various-methods.17507/

### Numerical and vehicle-dynamics literature

- **[N1]** E. Hairer, S. P. Nørsett, G. Wanner, *Solving Ordinary Differential Equations I: Nonstiff Problems*, 2nd ed., Springer, 1993, DOI 10.1007/978-3-540-78862-1.
- **[N2]** E. Hairer, C. Lubich, G. Wanner, *Geometric Numerical Integration: Structure-Preserving Algorithms for Ordinary Differential Equations*, 2nd ed., Springer, 2006, DOI 10.1007/3-540-30666-8.
- **[N3]** E. Hairer, G. Wanner, *Solving Ordinary Differential Equations II: Stiff and Differential-Algebraic Problems*, 2nd ed., Springer, 1996, DOI 10.1007/978-3-642-05221-7.
- **[N4]** R. E. Bank, W. M. Coughran Jr., W. Fichtner, E. H. Grosse, D. J. Rose, R. K. Smith, "Transient Simulation of Silicon Devices and Circuits", IEEE Trans. CAD, 1985, DOI 10.1109/TCAD.1985.1270142 (TR-BDF2, A/L-stable second-order single-step method; see also Stanford TCAD TR/BDF2 note: http://gloworm.stanford.edu/tcad/programs/alamode-96.11.03/node90.html).
- **[N5]** E. Catto (Blizzard), "Numerical Methods", GDC 2015 slides: explicit vs semi-implicit vs implicit Euler; semi-implicit conditionally stable, conserves energy on average. https://box2d.org/files/ErinCatto_NumericalMethods_GDC2015.pdf
- **[N6]** K. Erleben, "Stable, robust, and versatile multibody dynamics animation", PhD thesis, University of Copenhagen, 2004; K. Erleben et al., *Physics-Based Animation*, Charles River Media, 2005, ISBN 9781584503804. No joint "Erleben/Spitzer" work could be verified; the closest verified sources are these and *Game Physics Pearls* (van den Bergen & Gregorius, eds., 2010, ISBN 9781439865552).
- **[N7]** R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008, DOI 10.1007/978-1-4899-7560-7.
- **[N8]** H. B. Pacejka (with I. Besselink), *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann/SAE, 2012, ISBN 978-0-08-097016-5 (relaxation length and transient tyre behaviour).
- **[N9]** W. F. Milliken, D. L. Milliken, *Race Car Vehicle Dynamics*, SAE, 1995, ISBN 1-56091-526-9.
- **[N10]** T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE, 1992, ISBN 1-56091-199-9.
- **[N11]** A. Hackl, "Enhanced Tyre Modelling for Vehicle Dynamics Control Systems", PhD thesis, Graz University of Technology, 2019: single-contact-point transient slip equation (Eq. 2.31) and relaxation length discussion. https://repository.tugraz.at/publications/g66jk-8d360
- **[N12]** Adams/Tire Online Help, "Transient tire response" (Hexagon, 2025.2/2026.1): linear transient model with `REL_LEN_LON`/`REL_LEN_LAT` (sample 0.3 m). Vendor page returned 403 on direct fetch; text verified via search-indexed documentation copies. https://documentation.hexagon.com/bundle/adams_help_2025.2/page/adams_tire/Transient_tire_response.html

### Unreal Engine 5.9, Chaos and Epic statements

- **[U1]** Epic Developer Community, "Physics Settings in the Unreal Engine Project Settings" (UE 5.9): framerate fields (`Tick Physics Async`, `Async Fixed Time Step Size`, `Max Substep Delta Time`, `Max Substeps`, experimental warnings). https://dev.epicgames.com/documentation/en-us/unreal-engine/physics-settings-in-the-unreal-engine-project-settings
- **[U2]** Epic Developer Community, "Physics Sub-Stepping in Unreal Engine" (UE 5.9): sub-stepping divides frame time, Max Substep Delta Time/Max Substeps semantics, collision callbacks delayed to final sub-step. https://dev.epicgames.com/documentation/en-us/unreal-engine/physics-sub-stepping-in-unreal-engine
- **[U3]** Epic API docs, `ISimCallbackObject` / `TSimCallbackObject` (5.7–5.8 docs; UE 5.9 source): https://dev.epicgames.com/documentation/en-us/unreal-engine/API/Runtime/Chaos/ISimCallbackObject and local `Engine/Source/Runtime/Experimental/Chaos/Public/Chaos/SimCallbackObject.h` [U7].
- **[U4]** Epic Developer Community Forums, "Is Async Physics Tick really async?" — Sergio Gardeazabal (Epic) replies 25 February 2025, 20 March 2025; catch-up tasks, GT/PT state, dedicated `TSimCallbackObject` recommendation, physics goes wide across threads within a step. https://forums.unrealengine.com/t/is-async-physics-tick-really-async/2353151
- **[U5]** Epic Developer Community Forums, "Relationship between `Tick Physics Async` and `Substepping`" — Sergio Gardeazabal (Epic), 17 March 2025: `Substepping Async` deprecated; substepping and async physics are mutually exclusive; set async dt instead. https://forums.unrealengine.com/t/relationship-between-tick-physics-async-and-substepping/2395435
- **[U6]** Epic Developer Community tutorial, "Networked Physics - Fundamentals" (written for UE 5.8): fixed delta time requires Chaos async; marshalling across GT/PT; input/state completeness for resimulation; simulated proxies always desync. https://dev.epicgames.com/community/learning/tutorials/5E4w/unreal-engine-networked-physics-fundamentals (client-rendered page; text recovered from indexed content; consistent with UE 5.9 source)
- **[U7]** Local UE 5.9 source, `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\`: `Engine/Classes/PhysicsEngine/PhysicsSettings.h` (property docs), `Engine/Private/PhysicsEngine/PhysicsSettings.cpp` (defaults: `bSubstepping=false`, `bTickPhysicsAsync=false`, `AsyncFixedTimeStepSize=1/30`, `MaxSubstepDeltaTime=1/60`, `MaxSubsteps=6`, `bEnableEnhancedDeterminism=false`), `PhysicsCore/Private/ChaosScene.cpp` (`SetUpForFrame`), `Experimental/Chaos/Private/Chaos/Framework/PhysicsSolverBase.cpp` (fixed-dt accumulator, `p.MaxPhysicsStepsPerGameTick=3`, `p.AsyncPhysicsBlockMode`, interpolation CVars), `Experimental/Chaos/Private/PBDRigidsSolver.cpp` (substep/rewind/callback invocation), `Experimental/Chaos/Private/Chaos/PBDRigidsEvolutionGBF.cpp` (`Integrate` semi-implicit order; `SetIsDeterministic`), `Experimental/Chaos/Private/Chaos/Collision/CollisionConstraintAllocator.cpp` (midphase sorting), `Experimental/Chaos/Private/Chaos/Evolution/SolverPartitionManager.cpp` (partition solve-order caveat), `PhysicsCore/Public/PhysicsSettingsCore.h` (`bEnableEnhancedDeterminism`), `Engine/Private/PhysicsEngine/Experimental/PhysScene_Chaos.cpp` (`FAsyncPhysicsTickCallback`, async fixed dt wiring), `Engine/Private/PhysicsEngine/AsyncPhysicsInputComponent.cpp` and `Engine/Public/Physics/AsyncPhysicsInputComponent.h`.

### Local UnrealTour code referenced

- **[L1]** `Source/UnrealTour/Vehicle/Physics/TourContact.h` (`SolveClassified`), `TourContactSim.cpp` (`FTourContactCallback::OnPreSimulate_Internal`, `Finish`), `TourVehicle.h` (corner rates/dampers/anti-roll).
- **[L2]** `Source/UnrealTour/Vehicle/Physics/TourTire.h` / `TourTire.cpp` (`RelaxLongM`, `RelaxLatM`, `LowSpeedFloorMps`, `UpdateRelaxation` exact exponential).
- **[L3]** `Source/UnrealTour/Vehicle/Physics/TourParticle.h` (`Read`, `Commit` via `SetLinearImpulse`/`SetAngularImpulse`).
- **[L4]** `Source/UnrealTour/Vehicle/Physics/TourPhysicsCore.h` / `.cpp` (`FStepPolicy`, `PlanSubsteps`, `FAccumulator`, hashes, replay/benchmarks), `Config/DefaultEngine.ini` (physics framerate), `Check.cmd` / `Measure.cmd` (`-UseFixedTimeStep -FPS=...`).
- **[L5]** `Source/UnrealTour/Vehicle/Physics/TourSuspensionGeometry.cpp` (`StepUnsprung` substeps ≤1/960 s), `TourTire.cpp` (`StepWheel` substeps ≤1/960 s), `UltraDrive.cpp` (`FVehicleState` relaxation/transient plumbing).
