# Step 1 — Physics loop: research, alternatives, decision, implementation and evidence

Status: **complete on `orca/physics-overhaul`** (local commits; not pushed). Program charter and step queue: [ProgramPlan.md](ProgramPlan.md).
Companion workstream reports (committed in full):

- [Step01-Research-CaseStudies.md](Step01-Research-CaseStudies.md) — mature-sim loop architectures, numerical literature, UE 5.9 / Chaos facts, full reference list.
- [Step01-NumericsStudy.md](Step01-NumericsStudy.md) + [`Step01-NumericsResults.json`](Step01-NumericsResults.json) + `Tools/PhysicsLoopNumerics.py` — quantitative integrator/substep/contact/mismatch study.
- [Step01-CodeAudit.md](Step01-CodeAudit.md) — line-level audit of the loop, ordering, force/torque completeness, telemetry, engine integration and performance risks.
- [Step01-BenchmarkProtocol.md](Step01-BenchmarkProtocol.md) + `Tools/PhysicsLoopBench.py` + `Tools/ForceGraphReport.py` + [evidence](evidence/Step01/) — measurement protocol, performance budgets, force-graph reports.

## 1. Decision at a glance

| Area | Decision for UnrealTour Step 1 | Why (evidence) |
|---|---|---|
| Loop authority | **Keep Chaos as the sole rigid-body/collision integrator.** The UnrealTour callback is a pure force model: read body state → consume latched controls → run inner fixed-step force/contact/tire/brake/aero loop on a semi-implicit predictor → commit **one averaged impulse** to Chaos per engine callback. Never write Chaos pose/velocity. | Chaos owns collision/CCD/network hooks and already integrates semi-implicitly; mature sims use high-rate force loops inside a lower-rate chassis step (iRacing 360 Hz force loop with 2 force evaluations per step = 2,880/s; rFactor 2 400 Hz chassis / 2400 Hz tyres; ACC v1.8 400 Hz critical components). A custom monolithic body (alternative A) would duplicate collision/CCD and be a rewrite. |
| Fixed-step policy | **Inner h = 1/960 s default**, `MaxSubsteps=32`, 8 inner substeps per 1/120 s engine callback; 30/60/120/240 Hz frames execute 32/16/8/4 inner ticks. Fix float-derived callback delta handling so 1/120 s and 1/240 s plan 8/4 substeps (not 9/5). Flag clamped frames in telemetry. | UE passes `GetDeltaTime_Internal()` from float-derived seconds (`1/120 s = 0.0083333337679…`), which previously planned 9 substeps at ≤120 Hz; the active race capture now logs `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, `loop_inner_ms=1.0417` at 60 Hz. Numerical study: 1/960 SIE stability margin 85.7× (sprung), 45.3× (coupled), 7.10× with a future 45 kg unsprung / 220 kN/m tire; braking proxy error +0.346%. |
| Integrator | **Semi-implicit (symplectic) Euler** for body/predictor at 1/960 s; **exact-exponential** relaxation and damping where added; no global implicit/RK4 rewrite in Step 1. Reference fixed-tick loop integrates the body on every inner tick. | Measured in C++ at 1/960 s: semi-implicit Euler energy ratio 0.9934 over 2 s (bounded) vs explicit Euler 1.4220; RK4 6e-12 but 4× force evaluations; velocity Verlet 0.99997 but damping splitting complexity; W2 shows SIE braking +0.35% and body modes <1%, with kerb-peak error 5.19% for a 10 ms narrow kerb (addressed in Step 2 contact work, not by rewriting the whole loop). |
| Reference/pure loop | **Fixed inner-tick loop** (`FSimClock`, `RunFixedTickReplay`, inner-tick benchmarks) where the body and stateful force model advance at the same h; outer frame cadence only schedules ticks. | Replay digests become **bit-identical** across 30/60/120/240 Hz, 960 Hz and an irregular 22-frame cadence for equal tick inputs (`digest=8777567193938657577`); legacy outer-frame integration gave four different trajectories/digests. Pure benchmark rate spread drops from 1.2702% brake / 0.1793% corner to 0.0013% / 0.0000%. |
| Force summation | Add explicit `TourContact::FForceLedger` with named buckets (tire longitudinal/lateral, normal, aero drag/downforce/side, kerb, floor, gravity informational, per-term torques, drive/brake/rolling/regen, aligning-torque telemetry) summed once and validated against `Result.Force/Torque`. | Independent Newton–Euler check: `m·Δv/h − (applied + gravity)` residual `1.066e-13 m/s²`; static vertical balance residual `0.0000 N`; single-substep ledger matches and produces non-circular force proof; force graph checks pass on 203-column active capture. |
| Telemetry & alignment | Append `loop_*` columns to `power.csv`/`telemetry.csv`: inner step, clamp, force/torque in body axes, tire/load/downforce/drag/kerb/floor/gravity sums, aligning torque, force lag, callback dt/count, substeps/frame, reset epoch. Document that scheduled rows carry previous-interval forces (lag=1) while straight rows are same-frame aligned. | Audit finding #2: scheduled rows previously logged previous `Finish()` forces beside current pose/inputs; `solver_substeps` reported the last callback (8) instead of total per frame. New columns make the contract explicit and measurable; `loop_force_lag_frames=1` is logged on the callback path, `0` on straight. |
| Correctness fixes | Fix uninitialized `FPoint::Supported` read before assignment (surface classification), use the actual gravity in static corner load (9.80 production vs 9.81 before), reset epoch/invalidated futures on `ReturnToGrid`, hoist Ackermann trig out of the inner loop, avoid constructing/resetting `FVehicleState Local` when a persistent state is supplied. | Audit P0 list; static vertical residual 0.0000 N; 35/35 editor tests and `Check.cmd` gates pass; AutoDrive 145.462/145.081 s (+0.002 s vs before); contact solve p99 31.7→16.9 µs. |
| Input / render interpolation | Step 1: latched game-tick controls held across inner ticks on the Chaos path (documented); fixed-tick reference loop samples controls per inner tick; `FSimClock::Alpha` exposes interpolation fraction. Timestamped input interpolation and render interpolation history are **Step 2**. | Audit §1.5: controls are sampled once per render tick and held across all substeps; latency = up to one render tick + physics step + finish. Fixing this requires touching input/presentation marshalling together with the Step 2 fixed-step host clock; Step 1 proves per-tick input sampling is deterministic and removes aliasing in benchmarks. |
| Contact sampling | Keep existing midpoint single-ray contact in Step 1; quantify the risk; **Step 2** implements footprint/segment sweep. | W2: at 300 km/h (83.3 m/s) single-ray travel is 8.68 cm per 1/960 s; a 5 cm kerb is missed 42.4% of the time at 960 Hz (98.2% at 30 Hz), while a footprint segment sweep gives continuous coverage at ≥480 Hz (18.3 cm overlap at 960 Hz). Changing contact now would alter C4/kerb/AutoDrive gates without a dedicated design. |

## 2. Research synthesis

### 2.1 Mature simulator loop architectures (full citations in [Step01-Research-CaseStudies.md](Step01-Research-CaseStudies.md) §1)

| Simulator | Documented loop/rates | Architecture takeaway | Source |
|---|---|---|---|
| iRacing | 60 Hz outer physics, 360 Hz inner loop; tyre forces computed **twice** per update (2,880 tyre-force evaluations/s at 4 tyres); IEEE float path | High-rate force/tyre loop inside a lower-rate chassis/render tick; FFB/telemetry are output contracts | Kaemmer, *NTM V7 Info* (2018): https://www.iracing.com/physics-modeling-ntm-v7-info-plus/ |
| rFactor 2 / Studio 397 | 400 Hz physics, 2400 Hz tyres (2019 timing rewrite); plugins run on the physics thread; ABS sample rate defaults to physics rate (400 Hz) | Chassis and tyre/contact sub-rates are decoupled; tyre/contact is 6× the chassis rate | Studio 397 Roadmap July 2019: https://www.studio-397.com/2019/07/roadmap-update-july-2019/ ; Studio 397 TC/ABS guide: https://docs.studio-397.com/pages/viewpage.action?pageId=86638599 |
| Assetto Corsa / ACC | AC 333 Hz physics (FFB can skip steps); ACC v1.8 runs critical components at 400 Hz with variable component tick frequency; explicitly quantifies tyre/ground detection changing from 21 cm to 17 cm per update at 250 km/h | Component tick rates vary by subsystem; contact detection spatial resolution is a first-class design constraint | Kunos forum "Physics and FF frequency" (2016): https://www.assettocorsa.net/forum/index.php?threads/physics-and-ff-frequency.31453/ ; ACC v1.8 dev blog (2021): https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/ |
| Automobilista 2 / Reiza | 720 Hz physics tick (raised from 600 Hz in 2019), controller up to 360 Hz, audio/controller coupled | 600–720 Hz chassis rates are mature-industry normal | Reiza September 2019 development update: https://forum.reizastudios.com/threads/reiza-september-2019-development-update.6837/ |
| BeamNG.drive | Own physics thread, fixed 0.5 ms steps (2000 Hz), frame prediction, deterministic mode decouples physics timing from rendering but does not guarantee determinism for every scenario | Dedicated fixed-step physics thread is the cleanest determinism path if engine ownership permits; fixed timing alone is not determinism | BeamNG Architecture: https://documentation.beamng.com/beamng_tech/architecture/ ; Tight Coupling: https://docs.beamng.com/beamng_tech/tools/cosimulationeditor/tight_coupling/ ; Deterministic Mode: https://documentation.beamng.com/beamng_tech/deterministic_mode/ |
| RaceRoom / Le Mans Ultimate | RaceRoom fixed 400 Hz physics with multiple ticks per logic loop and 400 Hz FFB; LMU pMotor 2.5 derived from rFactor 2, 400 Hz physics translated directly to FFB | 400 Hz chassis + direct FFB mapping is a proven public target; tyre sub-rates are unpublished for LMU | RaceRoom FFB update: https://steamcommunity.com/games/211500/announcements/detail/692023294602249639 ; LMU: https://lemansultimate.com/the-game/ |
| Gran Turismo 7 | Official physics notices describe suspension/tyre/kerb/aero changes but **do not publish loop rates, substep counts or integrator** | Avoid inventing GT7 numbers; treat it as a feel/feature reference only | GT7 1.31 notice: https://www.gran-turismo.com/world/gt7/news/00_1462138.html ; 1.71 notice: https://www.gran-turismo.com/hk/gt7/news/00_3638095.html |

Common practice: fixed chassis tick well above render rate, faster tyre/contact/suspension sub-steps, pure physics state decoupled from rendering, FFB/telemetry at fixed cadence, and explicit contact-resolution reasoning. UnrealTour's 1/960 s inner force step is finer than the public 400–720 Hz chassis rates; the gap is that Chaos currently integrates the chassis body at the engine callback step (1/120 s) with an averaged force.

### 2.2 Numerical and vehicle-dynamics literature

- Explicit Euler is not acceptable for stiff suspension/wheel modes; semi-implicit (symplectic) Euler is stable for `h·ω < 2` (tighter with damping) and conserves energy on average; RK4 is 4th order at 4× force evaluations; implicit midpoint/trapezoidal is A-stable but needs Newton/linearization for nonlinear tire/bump-stop forces (Hairer–Nørsett–Wanner, *Solving ODEs I*; Hairer–Lubich–Wanner, *Geometric Numerical Integration*; Catto, *Numerical Methods* GDC 2015: https://box2d.org/files/ErinCatto_NumericalMethods_GDC2015.pdf).
- Tire relaxation length is a first-order slip transient (`dκ/dt = (κ_target−κ)/τ`, `τ = σ/max(v,v_floor)`); exact exponential integration is stable at any rate while explicit Euler becomes unstable at low rates (Pacejka *Tire and Vehicle Dynamics*; Hackl PhD 2019: https://repository.tugraz.at/publications/g66jk-8d360; Adams Tire transient guide).
- Newton–Euler rigid-body dynamics requires summing every force and torque about the centre of mass and integrating inertia in the body frame (Featherstone, *Rigid Body Dynamics Algorithms*; Milliken & Milliken; Gillespie).
- Contact sampling at speed: a single centre ray per substep leaves spatial gaps proportional to `v·h`; wheel footprint arc (`r·Δθ`) is ~0.27 m at 300 km/h for a 1/960 s step; probing/segment sweep is required for narrow kerbs.

### 2.3 UE 5.9 / Chaos integration facts (verified against installed engine source in [Step01-CodeAudit.md](Step01-CodeAudit.md) §1.1 and §4)

- Project config `Config/DefaultEngine.ini` sets `bSubstepping=True`, `MaxSubstepDeltaTime=0.008333334` (intended 1/120 s), `MaxSubsteps=24`, and does not enable `bTickPhysicsAsync` (sync solver mode).
- With substepping, `FChaosScene::SetUpForFrame` and `FPhysicsSolverBase::AdvanceAndDispatch_External` split a game frame into `ceil(frameDt / MaxSubstepDeltaTime)` PushData steps (capped at 24; excess frame time beyond 0.2 s is dropped). Each PushData invokes `OnPreSimulate_Internal` with the **same** callback input pointer and `GetDeltaTime_Internal() = frameDt / NumSteps ≤ 1/120 s`. `GetDeltaTime_Internal()` is float-derived in practice (`1/120 s ≈ 0.0083333337679 s`).
- Therefore the contract is: **per engine callback** `PlanSubsteps(dt)` sees at most 1/120 s (8 inner substeps at 1/960 s); a 60 Hz game frame runs 2 callbacks (2×8=16 inner ticks), 30 Hz runs 4 (32 ticks), 120 Hz runs 1 (8 ticks), 240 Hz runs 1 with 4 ticks. `PlanSubsteps` must treat float round-off as an exact multiple (fixed in Step 1; previously 9 substeps/callback at ≤120 Hz and 5 at 240 Hz).
- `Commit` adds SI impulses in UE cm/kg/s units (`SetLinearImpulse(Force*100*Dt)`, `SetAngularImpulse(Torque*10000*Dt)`); Chaos consumes them in that solver step and integrates gravity/damping/collision itself.
- `Tick Physics Async` (fixed async step 1/120 s) and substepping are mutually exclusive in UE 5.9 and async is marked experimental; async fixed dt gives an engine-owned fixed clock and resim capability but requires callback purity and project-wide adoption (Epic physics settings docs: https://dev.epicgames.com/documentation/en-us/unreal-engine/physics-settings-in-the-unreal-engine-project-settings ; substepping docs: https://dev.epicgames.com/documentation/en-us/unreal-engine/physics-sub-stepping-in-unreal-engine ; Epic staff async discussion: https://forums.unrealengine.com/t/is-async-physics-tick-really-async/2353151).
- Determinism caveats: Chaos multithreading/partitioning, callback impurity, float ordering; `HashBody` quantises values while raw-double replay hashes are exact within one build/machine. Cross-machine bit-identity through Chaos is not guaranteed and is an explicit Step 2+ validation question.

## 3. Alternatives compared (with measured numbers)

### 3.1 Loop/host architecture

| Alternative | Pros | Cons | Evidence/numbers | Verdict |
|---|---|---|---|---|
| A. Monolithic fixed-step loop owning body+collision | Total control, simple timing/determinism | Duplicates Chaos collision/CCD/networking; rewrite; conflicts with main integration | BeamNG/iRacing show the pattern but require owning the whole physics thread; Chaos already integrates body/collision | Reject for Step 1 |
| B. Chaos outer + fixed inner force substeps (hardened) | Keeps Chaos body/collision; 1/960 force rate; matches industry pattern; low risk; preserves `-TourPhysicsCompat` | Body pose integrates at engine outer step (120 Hz) with averaged force; legacy straight path is separate; single-ray contact | Active capture after fix: 8 substeps/callback, 2 callbacks/frame, 16/frame at 60 Hz, inner 1.0417 ms; solver 13.4 µs avg; 35 tests pass; lap times +0.002 s | **Chosen for Step 1** |
| C. Decoupled per-subsystem rates | Cost control | Cross-rate aliasing/synchronization; determinism harder; needs profiling justification | Numerical study: ABS at 120/240/480 Hz gives +22.4/+4.6/+0.97% stopping error; drivetrain at 60–120 Hz is negligible; current full substep cost is only 1.67 µs/substep | Defer; keep ABS/brake/relax/tire at 1/960; consider drivetrain/thermal rate split only in Step 2+ |
| D. Variable-step/implicit solver | Handles very stiff DOFs; larger steps | Nonlinear Newton cost, numerical damping changes feel, hard real-time determinism | W2: implicit midpoint error 0.0015–0.15% at 1/960; RK4 0.0002–0.012% but 4× evaluations; current stiffness margins are 7–86× | Reject as global replacement; consider RK4/implicit only for contact/suspension path in Step 2 |
| E. UE async fixed 120 Hz physics | Engine-owned fixed clock independent of render; resim/network path | Experimental; mutually exclusive with substepping; project-wide compatibility; callback must be pure per input | UE 5.9 settings/source; async discussion | Target after Step 2 gate (validate active fixed-tick track) |

### 3.2 Integrator (1/960 s, representative suspension mode ω=13 rad/s, ζ=0.35, measured in `UnrealTour.Drive.PhysicsLoop`)

| Integrator | Error vs fine RK4 reference at 2 s (state norm) | Undamped energy ratio after 2 s | Evaluations/step | W2 kerb 10 ms error at 1/960 | Verdict |
|---|---:|---:|---:|---:|---|
| Explicit Euler | 2.13e-5* (unstable growth if stiff/long) | **1.42198** (energy gain) | 1 | — | Reject |
| **Semi-implicit Euler** | 9.78e-5 | 0.99337 (bounded numerical damping) | 1 | 5.19% (2.41% at 1/1920) | **Keep production body/inner integrator** |
| Velocity Verlet (damped split) | 2.28e-7 | 0.99997 | 1 + split prep | 0.003–0.36% | Alternative if energy-critical; damping split complexity |
| RK4 | 6.15e-12 | 1.000000000 | 4 | 0.012% | Best accuracy; too costly for whole loop; candidate for contact-only in Step 2 |
| Implicit midpoint | — | ~1e-10% drift | matrix solve/Newton | 0.0015–0.15% | Step 2 candidate if stiff DOFs added |

*The damped oscillator decays strongly over 2 s so absolute errors are small; undamped energy growth separates methods clearly. Stability at 1/960 s: `ω·h = 0.01354` (sprung), `74.5·h = 0.0776` (wheel-hop), critical h for semi-implicit Euler 0.0893 s / 47.2 ms coupled (W2), 7.10× margin with future unsprung mass.

### 3.3 Inner rate on the real production force model (`UnrealTour.Drive.PhysicsLoop`, 120 Hz outer)

| Inner rate | 100–0 brake (m) | 0–100 launch (s) | 400 m time (s) / trap (km/h) | Peak (km/h) | 100–0 CPU (ms) | W2 narrow-kerb SIE error | Verdict |
|---:|---:|---:|---|---:|---:|---:|---|
| 240 Hz | 32.2045 | 2.38597 | — | — | 4.0 | 34.1% | Too coarse for kerb/peak |
| 480 Hz | 32.2334 | 2.38593 | 9.24729 / 253.061 | 361.780 | 7.7 | 13.3% | Braking <0.5%, still weak on kerb peaks |
| **960 Hz** | **32.2482** | **2.38592** | **9.24797 / 253.062** | **361.780** | **15.8** | **5.19%** | **Default** (braking +0.35% vs continuous proxy; stability margin 7–86×) |
| 1920 Hz | 32.2555 | 2.38591 | 9.24831 / 253.062 | 361.780 | 31.4 | 2.41% | Optional/Step 2 for contact peaks; doubles CPU |

Pure benchmark envelope at 960 Hz is inside all baseline tolerances (0–100 +0.0006 s, 400 m +0.0026 s, brake100 +0.0806 m vs baseline; all `TourValidation`/`ActiveDefaults` doors pass). Straight gameplay captures (legacy game-tick path) are unchanged from the activated baseline at all four rates.

### 3.4 Force application: averaged outer force vs per-inner-substep body

| Scheme | Measured behaviour | Verdict |
|---|---|---|
| Legacy outer-frame body with averaged force (`bSubstepIntegration=false`) | Replay at 30 vs 240 Hz: x=21.3317/21.1435, vx=13.7228/13.7538, digests `3480828998087117115` vs `13531659526115404955`; four distinct digests at 30/60/120/240; W2 braking mismatch −1.38% at 30 Hz, kerb peak −71.5% (quarter-car) / −99.5% (coupled heave) at 30 Hz | Reject for reference/benchmark loop; retained only for legacy comparison |
| **Fixed inner-tick body integration** (`FSimClock`/`RunFixedTickReplay`, `bSubstepIntegration=true`) | Identical state/digests across 30/60/120/240/960 Hz and 22-frame irregular jitter (`8777567193938657577`, force digest `2209294801033672011`, x=16.412888, vx=5.471006); 1920 ticks=2.000000 s; one-entry input change changes digest | **Chosen for pure/reference loop and benchmarks** |
| Chaos production callback | Cannot integrate pose per inner tick inside `OnPreSimulate` (Chaos owns integration); commits averaged force per 1/120 s engine callback | Documented Step 1 compatibility constraint; Step 2 target is an async fixed-dt 120/240 Hz track or a pure fixed-step authoritative vehicle body mirrored to Chaos; current inner force rate already 1/960 |

### 3.5 Contact sampling and tunneling (W2 §7; kept for Step 2)

At 300 km/h (83.33 m/s) single-ray travel per tick: 2.78 m (30 Hz), 1.39 m (60), 0.694 m (120), 0.347 m (240), 0.174 m (480), 0.0868 m (960), 0.0434 m (1920). Policy substep travel is 8.68 cm; contact chord 27.0 cm. Single-ray miss probability for a 5 cm kerb: 98.2% at 30 Hz, 42.4% at 960 Hz; guaranteed hit needs ≥1,667 Hz or multiple probes. Three probes at 960 Hz gives a 3.85 cm effective gap; footprint segment sweep gives continuous coverage at ≥480 Hz (18.3 cm overlap at 960 Hz). Decision: keep current ray in Step 1 (avoid destabilizing C4/kerb/AutoDrive gates), implement footprint sweep + kerb-edge speed sweep in Step 2.

## 4. Design implemented in Step 1

### 4.1 Loop order (active callback and fixed-tick reference)

```
Game thread frame (ATourDriver::Tick, TG_PrePhysics)
  sample/filter inputs, route projection, lap timing
  ContactSim->Begin(...)                       [latches Controls, Battery, TireState, Epoch, Policy]
        |
Chaos solver: N_engine PushData steps (<=1/120 s each; same input packet)
  OnPreSimulate_Internal (physics thread)
    Read(*Body, gravity)  -> SI body state (m, pose, velocity, angular velocity, inertia)
    Plan = PlanSubsteps(dt_callback, Policy)   [float-tolerant; h<=1/960; bClamped flag]
    SolveClassified(Body, Controls, Battery, dt, N, ...)
      for J = 0..N-1 (h = dt/N):
        1. pose/steer: Ackermann wheel directions (trig hoisted out of J loop)
        2. per corner: midpoint contact height, support, surface kind (after support!), travel,
           CornerLoad(static using actual gravity, spring, damper, bump) -> ARB
        3. per corner contact loads/slips -> TourUltra::Step(...) at h:
             aero map (GT/scalar) -> battery limit -> assists (TC/ESC/launch) ->
             tire grip/relaxation (exact exponential) -> brakes (bias/lag/fade/ABS) ->
             drivetrain torques/combined slip (FrictionEllipse or LateralPriority) ->
             regen derivation -> thermal/wear -> battery advance
        4. force summation into FForceLedger buckets: tire Fx/Fy, normal, aero drag/down/side,
           kerb, floor; torque = sum(arm x F) + aero yaw; gravity informational;
           drive/brake/rolling/regen and aligning-torque telemetry
        5. Result.Force/Torque += (F,T)/N; Result.Ledger += StepLedger/N
        6. Record(J, h, ...) diagnostics; predictor State.Advance(F,T,h) for J+1<N
    Commit(*Body, Out.Result, dt)   [averaged SI impulse -> Chaos cm/kg/s; Chaos adds gravity/damping]
    Out: Result, Battery, Vehicle, Substeps, SubstepH, bClamped, Epoch
        |
Game thread post-actor tick: ContactSim->Finish(dt)
  drain outputs; drop frames with stale Epoch; sum time/substeps/callbacks;
  time-weighted average Ledger; update Patches/Contacts/Kerb/Spin; telemetry uses loop_* snapshot
```

Reference/benchmark fixed-tick loop (`RunFixedTickReplay`, `FRunState::StepTick`): every inner tick runs `Solve(Body, Controls, Battery, h, 1, ...)` then `Body.Advance(R.Force, R.Torque, h)` with persistent state (when supplied) and tick-indexed input schedule. Outer frame deltas only schedule how many ticks run; `FSimClock::Alpha` is the leftover fraction for render interpolation.

### 4.2 Interfaces and data structures added/changed

```cpp
// TourPhysicsCore.h
enum class EIntegrator : uint8 { ExplicitEuler, SemiImplicitEuler, VelocityVerlet, RK4 };
struct FStepPolicy { double MaxSubstep=1./960.; int32 MinSubsteps=1, MaxSubsteps=32;
                     EIntegrator Integrator=EIntegrator::SemiImplicitEuler; };
struct FSubstepPlan { int32 Substeps=0; double OuterDt=0.,SubstepDt=0.;
                      int32 RequestedSubsteps=0; bool bClamped=false; };
struct FSimClock { double TickHz=960., MaxFrameDt=.25, Accumulator=0., Alpha=0.;
                   int64 Tick=0; int32 ClampedFrames=0, InvalidFrames=0;
                   int32 Advance(double Dt); double Time() const; double Step() const; };
void IntegrateOscillator(EIntegrator,double& X,double& V,double Omega,double Zeta,double Force,double Dt);
double OscillatorEnergy(double X,double V,double Omega);
// FReplayOptions gains bSubstepIntegration=true; FReplayResult gains sample force/torque/load rows
struct FInputScheduleEntry { double Time,Pedal,Brake,Steer,Grip; };
FFixedTickResult RunFixedTickReplay(const TArray<double>& FrameDts,
    const TArray<FInputScheduleEntry>& Schedule, const FFixedTickOptions& = {});

// TourContact.h
struct FForceLedger { TireLongitudinal, TireLateral, Normal, AeroDrag, AeroDownforce, AeroSide,
    Kerb, Floor, Applied, Gravity, Total; TorqueTire, TorqueNormal, TorqueAero, TorqueKerb,
    TorqueFloor, Torque; WheelFx[4], WheelFy[4], WheelFz[4]; NormalSumN, DownforceN, DragN,
    GravityN; AppliedDriveN, BrakeN, RollingN, RegenN, AlignTorqueSumNm;
    Reset(), Add(), Scale(), Validate(RelativeTolerance) };
struct FResult { FVector Force, Torque; TourUltra::FOutput Power; TourUltra::FContact Tires[4];
                 double Rotation[4]; FForceLedger Ledger; };
// FPoint now value-initialized; surface classification moved after support; static load uses -State.Gravity

// TourContactSim.h
FTourContactSim gains: Invalidate(), InnerStepMs, SubstepsFrame, CallbacksLast, CallbackDtMs,
    SolverInnerHz, Epoch, Ledger; FInput/FFeedback carry Epoch, Policy, SubstepH, bClamped;
// -TourPhysicsInnerHz=<120..1920> optional experimental inner-rate override

// Telemetry appended to power.csv and telemetry.csv (203 / 161 columns on the active race capture):
// solver_substeps,state_hash,...,aero_side_N,aero_yaw_Nm,steer_ffb,steer_torque_Nm,physics_mode,
// loop_inner_ms,loop_clamped,loop_force_fwd_N,loop_force_right_N,loop_force_up_N,
// loop_torque_fwd_Nm,loop_torque_right_Nm,loop_torque_yaw_Nm,loop_tire_fx_N,loop_tire_fy_N,
// loop_normal_N,loop_aero_down_N,loop_aero_drag_N,loop_kerb_N,loop_floor_N,loop_gravity_N,
// loop_force_lag_frames,loop_callback_dt_ms,loop_callbacks,loop_substeps_frame,
// loop_align_torque_Nm,loop_reset_epoch
```

Semantics: `loop_force_*` are body-frame projections of the averaged applied ledger (Chaos world force excluding gravity); `loop_gravity_N = m·|g|` uses the actual world gravity (`23863.0 N` at 9.80 m/s²); `loop_normal_N` is the averaged suspension normal sum; `loop_aero_down_N` is total aero downforce; `loop_force_lag_frames=1` on the scheduled callback path (forces belong to the interval ending at the current pose) and `0` on the same-frame straight path; `loop_align_torque_Nm` is the steering-system self-aligning torque sum (FFB basis, deliberately not a chassis yaw torque).

### 4.3 Why this design is the best for UnrealTour

1. It preserves Chaos ownership, collision/CCD, existing calibration and `-TourPhysicsCompat`, while making the force loop's timing/determinism explicit and measurable.
2. It fixes real correctness bugs found by the audit (uninitialized `FPoint`, 9/5 substep drift, gravity mismatch, stale futures after reset) without retuning tire/brake/aero parameters.
3. It gives a non-circular force proof: a complete ledger, Newton–Euler residual 1e-13, vertical balance, per-bucket telemetry and force graphs, instead of the tautological `AppliedDriveN = ΣFx + Brake + Rolling` check.
4. It delivers the reference fixed-tick loop that makes pure validation rate-exact and provides the concrete target for Step 2's production fixed-step/async/body-unification work.
5. It improves hot-loop performance (solver avg −19%, p99 −47%) rather than adding cost for the inner-rate proof.

## 5. Validation and evidence

### 5.1 Build, tests and gates (all on the Step 1 commit)

- `cmd /c Build.cmd` succeeded.
- `Check.cmd -ExistingBuild` exit 0: **35/35 editor tests `Result={Success}`** (34 previous + new `UnrealTour.Drive.PhysicsLoop`); Smoke `TOUR SMOKE PASS contacts=4 speed=0.05`; Probe `TOUR PROBE PASS maxKph=157.182 yawDegS=7.274 offsetM=1.696 brakeXM=75.048 contactLoss=0`; LapTest `TOUR LAP PASS time=261.505 s maxError=0.950 m contactLoss=0`; AutoDrive 2-lap `TOUR AI PASS laps=2` (145.462 s / 145.081 s, +0.002 s vs prior active).
- `Tools/Vehicle/CheckGround.ps1 -C4`: `TOUR GROUND PASS frames=3876 errors=0`; `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`; seams/crossings 101,610 samples 0 mismatches; contact cost p99 45.6 µs, worst8 554 µs. (A concurrent first run hit a one-frame 26.2 ms OS/GC hitch and tripped the worst8 budget; an isolated rerun passed cleanly — host-jitter sensitivity noted as a risk.)
- `PowerLog`/`Telemetry` race capture: 203 power columns / 161 telemetry columns, 17,433 rows each, all rows column-aligned; `Tools/TestRacingDriver.py` exit 0.

### 5.2 Physics-loop evidence (`Saved/PhysicsProgram/step1-drive-tests.log`, `physicsloop-final.log`)

- Policy: 30/60/120/240/480/960/1920 Hz → 32/16/8/4/2/1/1 substeps; inner 1.041667 ms up to 960 Hz; float-derived `1/120 s` → 8 substeps (not 9), `1/240 s` → 4 (not 5); 20 Hz frame is flagged clamped (32 substeps requested 48, inner 1.5625 ms) rather than silently accepted.
- Fixed-tick replay: 7 cadence patterns (30/60/120/240/480/960/1920-Jitter) all execute 1,920 ticks = 2.000000 s and produce **identical** `digest=8777567193938657577`, `force_digest=2209294801033672011`, x=16.412888, vx=5.471006; changing one schedule entry changes both digests; legacy outer-frame replay differs by rate (`3480828998087117115` vs `13531659526115404955`).
- Force ledger: `Validate(1e-5)` true in accel/brake/corner/coast and single-substep cases; `Applied == Result.Force`, `Torque == Result.Torque`, `Gravity` recorded informational; normal sum matches per-wheel Fz; static balance residual 0.0000 N; single-substep aero/drive/brake/rolling match `FOutput` exactly; longitudinal identity on averaged ledger holds; aligning torque finite/separate (corner case |align torque| > 1 N·m); first-substep kerb classification 2/2/2/2 with kerb ledger force recorded.
- Newton–Euler: 120-tick acceleration residual `1.066e-13 m/s²`; coasting energy ratio 0.9793 (drag/rolling remove energy, no gain).
- Integrator table and inner-rate table in §3.2–3.3; kerb stability at 300/361.8 km/h: max travel 0.0485/0.0497 m (limit 0.12), max load 11,021.5/11,320.3 N (limit ~26 kN), final Vz 0.0013/0.0017 m/s (settles).
- Rate robustness (`TourValidation`): launch 0.0047%→**0.0000%**, brake 1.2702%→**0.0013%**, corner 0.1793%→**0.0000%**.
- Replay convergence (`PhysicsCore`): 30/60/120/240 Hz final state and digest identical (`8532947248309753706`).

### 5.3 Calibration and gameplay captures (`Saved/PhysicsProgram/step1/`)

Straight captures (`-TourStraight -TourStraightTest -UseFixedTimeStep -FPS=<rate>`; active defaults):

| Hz | 0–100 s | 0–200 s | 400 m s / km/h | Peak km/h | 100–0 m | 200–0 m |
|---:|---:|---:|---|---:|---:|---:|
| 30 | 2.389509 | 5.829074 | 9.241595 / 253.203 | 361.837 | 32.1668 | 125.1374 |
| 60 | 2.389808 | 5.835677 | 9.244707 / 253.113 | 361.837 | 32.1706 | 125.1617 |
| 120 | 2.390829 | 5.839853 | 9.247137 / 253.067 | 361.837 | 32.1720 | 125.1738 |
| 240 | 2.392066 | 5.842656 | 9.251156 / 253.071 | 361.834 | 32.2305 | 125.2953 |
| 120 compat | 2.388340 | 5.838764 | 9.245328 / 253.046 | 361.773 | 32.1676 | 125.0819 |
| uncapped/variable | 2.394440 | 5.846066 | 9.255787 / 253.077 | 361.819 | 32.2817 | 125.4019 |

- `Tools/PhysicsBench.py` **PASS** for 30/60/120/240 and compat; delta vs baseline within all tolerances at all four fixed rates; compat rollback matches baseline to ≤1.2e-4. `Tools/TestUltra.py` exit 0 for fixed captures and uncapped.
- The uncapped run (`Saved\PhysicsProgram\step1\straight-variable`, no fixed step, `t.MaxFPS 0`) captured 151,191 rows with dt from 0.5 ms to 71.6 ms (14–2000 fps) and `TOUR STRAIGHT PASS`; `PhysicsBench.py` flags only `time400_s = 9.255787` (+0.01046 s vs the strict 0.01 s baseline band), while all other metrics pass. Explanation: the legacy straight game-tick path applies forces/tire state once per frame (not on the fixed inner loop), so its semi-implicit outer integration converges to a slightly different continuum value at high rate (30 Hz 9.2416 → 120 Hz 9.2471 → variable ~9.2558) and rare 71 ms hitches alias control/contact steps. This is the strongest practical argument for Step 2 unifying or retiring the straight path; it is **not** a regression of the fixed-rate envelope.
- AutoDrive race60: 145.462 s / 145.081 s, maxKph 277.8, contactLoss 0, `physics_mode=1`; `TestRacingDriver.py` exit 0; loop telemetry rows: `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, `loop_inner_ms=1.0417`, `loop_callback_dt_ms=8.3333`, `loop_force_lag_frames=1`, epoch=1, clamped=0.
- Force graph evidence: `Docs/PhysicsProgram/evidence/Step01/after/` — `TOUR FORCE GRAPH PASS` on new 203-column race60 and straight120 captures. Race60: longitudinal residual p50 29.8 N / p95 140.6 / p99 851.8; lateral p99 129.9; vertical p50 0.90 / p99 8.57; yaw p50 11.8 N·m / p95 94.6 / p99 319.0; peak load 25,924.4 N vs m·g+down 25,552.4 N (+371.9 N, +1.46% weight, vertical acceleration); aero fit CdA 0.7202 m², k_down 0.4914, front share 0.367; grip util max 1.0000 (6,637 saturated rows). Example ledger row: `loop_normal_N=24,863.5` vs `loop_gravity_N=23,863.0 + loop_aero_down_N=992.0 = 24,855.0` (8.5 N vertical-acceleration difference). Straight120: static weight check passes; longitudinal p99 37.9 N; lateral p99 0.3 N; peak load 27,104.0 vs 27,056.2 N (+0.18%).
- Performance (`Saved\PhysicsProgram\step1\physics-loop-after.json`, `Tools/PhysicsLoopBench.py`): baseline `solver_avg 16.61 µs / p99 31.70 µs` → after `13.36–13.85 µs / 16.90–18.30 µs` (variance across runs); per-substep 1.67/2.11 µs; estimated total physics budget 0.0233 ms/frame at 120 Hz (0.28% of an 8.33 ms frame), 0.0464 ms at 60 Hz (0.28%), 0.0926 ms at 30 Hz; `TOUR PHYSICS LOOP PASS`. Ground contact callback p99 ~45.6–56.5 µs, worst8 ~0.55 ms, well under 750/6000 µs budgets when not hit by an OS hitch. CPU cost scales linearly with substeps (960→1920 Hz doubles 100–0 CPU: 15.8→31.4 ms for 100–0 benchmark pair).

### 5.4 Audit findings addressed vs deferred

Addressed in Step 1: `FPoint` uninitialized/surface-classification order; stale `Supported` on every substep; 9/5 substep float-drift bug; `solver_substeps` vs total per-frame mismatch (now both logged); silent clamp (flagged + telemetry); actual-gravity static load (vertical balance 0.0000 N); per-substep `FVehicleState` construction removed in production (performance); Ackermann trig hoisted; reset epoch/stale future discard + spin reset; explicit non-circular force/torque ledger + telemetry + force graphs; replay determinism/rate-independence proof; `HashFinalState`/`FAccumulator` still available (FSimClock supersedes accumulator in new loop); docs reconciled for these items.

Deferred to Step 2+ (documented, not hidden): Chaos body pose still integrates at outer 120 Hz with averaged force; straight game-tick path not unified; single-ray contact can miss narrow kerbs (W2 quantified); aligning torque is steering/FFB-only (`AlignTorqueSumNm` ledger field; no chassis steering DOF yet); gyroscopic term and exact quaternion/exponential damping not in `FBody::Advance`; slope/ground-plane normal decomposition; wheel spin DOF/`StepWheel` not called in production; regen blending dead / `BrakeN` friction-only / ABS uses estimated slip / reverse-roll hardcoded 4500–2500 N·m — left to the braking-overhaul worker (`ctx_35fe0e118b72`) and Step 4; aero downforce not instantaneously in tire `LoadN` (suspension dynamics lag); ESC yaw request logged only (brake deltas applied); telemetry scheduled-row pose/force lag documented via `loop_force_lag_frames`; `t.MaxFPS=120` gameplay runs variable frame dt; host-jitter can trip worst-frame budget; ground-C4 moving replay not rerun after Step 1 (fixed-mount matrix rerun passed).

## 6. Risks, rollback and coordination

- Rollback: `-TourPhysicsCompat` / `FVehicleState::ResetCompat()` still reproduces the pre-overhaul compat straight capture (delta ≤1.2e-4, `PhysicsBench.py` PASS). Step 1 code changes can be reverted per commit; new telemetry columns are append-only and existing tools (`TestUltra.py`, `PhysicsBench.py`, `ForceGraphReport.py`) parse 203-column captures; `loop_*` columns are diagnostic and do not feed physics. `TourPhysicsInnerHz` override is opt-in.
- Shared files touched (documented as required): `TourContact.h` (force ledger, FPoint init, classification order, gravity static, hoisted steering trig, aligning-torque telemetry), `TourContactSim.{h,cpp}` (policy/epoch/loop telemetry), `TourMode.cpp` (2 lines in `ReturnToGrid`: `ContactSim->Invalidate()`, spin reset), `UltraDrive.cpp` (placement-new Local only when no persistent state; include `<new>`), `TourPowerLog.cpp`/`TourRecording.cpp` (append-only columns), `TourPhysicsCore.{h,cpp}`/`TourPhysicsBench.cpp`/new `TourPhysicsLoopTests.cpp`. No changes to `TourBrakes.*`, `TourTire.*`, `TourDrivetrain.*`, `TourAero.*`, `TourAssists.*`, `TourSteering.*`, `TourSurface.*`, `TourMode.h`, `TourPhysicsTests.cpp` or calibration constants.
- Coordination: braking-overhaul worker (`ctx_35fe0e118b72`) is based on this branch and owns `TourBrakes`/brake-regen-ABS ordering; main integration worker may cherry-pick Step 1 commits; keep diffs additive on shared files.
- Risks: telemetry consumers outside this repo may assume 181/139 column counts (append-only tolerated by current tools); changing `FPoint` classification can alter kerb/off-track edge cases slightly (CheckGround/C4/Check passed); engine substepping is marked experimental in UE 5.9; worst8 contact budget is sensitive to host scheduling hitches; variable-frame gameplay through the straight path shows the documented rate sensitivity; cross-machine Chaos bit-identity is not proven.

## 7. Proposed Step 2 outline (next step for owner approval)

> Status note: Step 2 is complete — see [Step02-ContactGeometryAndSurface.md](Step02-ContactGeometryAndSurface.md). The footprint/segment contact and sweep items below were implemented with exact triangle-footprint queries + generic 9×9 fallback; straight-path/body-determinism/input-interpolation items remain open and are tracked in Step 2 §6–§7 and ProgramPlan §3.

**Title: Contact/kerb sampling and fixed-step loop unification.** Research/design/compare/implement in small verified sub-steps:

1. **Footprint/segment contact sampling** in `FTourTiles::Sample`/`SolveClassified`: replace the single midpoint height probe with a wheel contact-chord footprint (start/end/mid or interval min/max) per substep; measure kerb miss rate at 300/350/361 km/h vs current single ray; validate against C4/CheckGround/AutoDrive and W2's required ≥480 Hz / 3.85 cm gap analysis; keep a rollback switch.
2. **Retire or unify the legacy straight game-tick path** so `-TourStraight` captures run the same fixed-tick loop (or a documented reduced-order equivalent) and the uncapped/variable capture passes the strict 400 m band; decide with owner if straight-path continuum shift (9.245 vs ~9.256 at fine h) is acceptable/calibrated.
3. **Deterministic production body path validation**: evaluate UE 5.9 async fixed-dt 120/240 Hz (`bTickPhysicsAsync`, `bSubstepping=False`, pure input/state callback, accumulator/catch-up caps) or a pure fixed-step authoritative vehicle body mirrored to Chaos; prove active callback rate invariance/digest and keep `-UseFixedTimeStep` gates; measure CPU/FFB latency.
4. **Input timestamp/interpolation and render interpolation**: timestamp controls on game thread, bracketed interpolation/hold across inner ticks, `FSimClock::Alpha` render interpolation for chassis/wheels/FFB, latency measurement.
5. **Host hardening**: log dropped/ clamped engine steps, callback dt/substep/clamp counters as done here, add reset-epoch automation coverage, test worst-frame hitches and CPU budgets at 30/60/120/240/uncapped.
6. **Contact/suspension integrator decision**: evaluate RK4/implicit midpoint for the contact/suspension sub-path (W2 kerb peak error 5.19% SIE vs 0.012% RK4 at 1/960) and exponential quaternion/gyroscopic integration, using step-halving and kerb-edge sweeps before adopting.

Deliverables: `Docs/PhysicsProgram/Step02-ContactAndLoopUnification.md`, new tests (`UnrealTour.Drive.ContactSampling`, `PhysicsLoop` extensions), C4/Ground/AutoDrive/straight/uncapped evidence, updated plan/results, rollback documentation.

## 8. Specialist agents dispatched for Step 1

| Agent (Orca dispatch) | Workstream | Commit / files | Key findings synthesized above |
|---|---|---|---|
| `loop-research` (`ctx_e146e136e6f2`) | Mature-sim case studies, numerical literature, UE 5.9/Chaos facts | `33e47e0` → [Step01-Research-CaseStudies.md](Step01-Research-CaseStudies.md) (404 lines) | iRacing 360 Hz/2 force evals; rF2 400/2400 Hz; ACC 400 Hz + contact distance; BeamNG 2000 Hz own thread; UE substepping/async facts; recommends keeping Chaos + 1/960 + semi-implicit; source gaps (GT7 rates, rF2 thesis/Adams 403). |
| `loop-numerics` (`ctx_b49941359ad7`) | Integrator/substep/contact/tunneling/mismatch numerical study | `058d62b` → [Step01-NumericsStudy.md](Step01-NumericsStudy.md), [results JSON](Step01-NumericsResults.json), `Tools/PhysicsLoopNumerics.py` | SIE 1/960 errors <2% body / +0.35% braking / 5.19% kerb; RK4/Verlet/implicit table; stability margins 7–86×; single-ray miss 42.4% for 5 cm at 960 Hz; segment sweep recommended; ABS needs inner rate; per-substep body integration recommended. |
| `loop-audit` (`ctx_102746b990c8`) | Line-level code audit: loop, order, force matrix, engine, telemetry, performance | `032ee0a` → [Step01-CodeAudit.md](Step01-CodeAudit.md) (575 lines) | 14 findings: FPoint UB, scheduled-row lag, aero/load lag, FFB-only aligning torque, Chaos substep callback behavior, averaged-force mismatch, `FVehicleState Local` per substep, dead regen/estimated ABS slip, tautological force identity, last-substep Power, input aliasing, no reset epoch, validation gaps, slope normal; P0/P1/P2 recommendations. |
| `loop-bench` (`ctx_281a9e3fe8a4`) | Benchmark protocol, performance budgets, force-graph tooling/evidence | `d467fdd` → [Step01-BenchmarkProtocol.md](Step01-BenchmarkProtocol.md), `Tools/ForceGraphReport.py`, `Tools/PhysicsLoopBench.py`, `evidence/Step01/` | Baseline capture diagnostics (force residuals, load closure, aero fit, grip util); perf tool (`TOUR PHYSICS LOOP PASS`); found `solver_substeps=9` anomaly and missing uncapped/timing data; force graph reports/SVGs. |

The lead synthesized the four workstreams, selected the Step 1 design, implemented the code/telemetry/tests/tools integration, regenerated all captures/evidence on the Step 1 build and wrote this decision record. No agent touched another's files; all worker commits were local-only and integrated by copying/committing on `orca/physics-overhaul`.

## 9. Equation/unit sanity reference

- Linear: `m·dv/dt = ΣF_wheel + F_aero + m·g` (Chaos owns `m·g`; `Result.Force` excludes gravity; ledger `Gravity` is informational). Measured residual `1.066e-13 m/s²` on the fixed-tick loop.
- Angular: `I_world·dω/dt + ω×I_world·ω = Σ(r_i × F_i) + M_yaw_aero − c_ang·I·ω` (`c_ang=0.68/s`; gyroscopic and exact inertia update deferred to Step 2; predictor/damping match tested). `Torque` ledger sums `Arm×F` per component; aero yaw moment is an explicit torque bucket; aligning torque is a separate steering moment (`AlignTorqueSumNm`) and not a chassis torque.
- Vertical static: `Σ LoadN = m·|g_actual|` (production 9.80 → 23,863.0 N; static residual 0.0000 N); at speed `Σ LoadN + F_down ≈ m·g + m·a_z`, measured p99 8.57 N residual in the race capture.
- Units: SI internally (m, kg, s, N, N·m, rad); Chaos boundary converts cm/kg (`*100`, `*10000` in `TourParticle.h`); telemetry columns carry explicit `_N`/`_Nm`/`_ms` suffixes.
