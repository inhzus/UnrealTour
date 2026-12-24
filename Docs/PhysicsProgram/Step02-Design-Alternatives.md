# Step 2 (S2-W2) — High-speed contact design and alternatives

Status: **design + code audit deliverable** for the resident physics-program lead. Branch `orca/contact-design`
(worktree `C:\Users\suun\orca\workspaces\UnrealTour\contact-design`), base `orca/physics-overhaul` tip `e2bf8af`.
Scope: read-only review; **no C++/Tools/existing-doc edits**; only file created is this document. SI unless suffixed; refs `path:line`.

## 0. Recommendation at a glance

**Chosen: Alternative E — hybrid swept-footprint contact.** Production `FTourTiles` gets an exact oriented-
**swept-rectangle vs triangle** overlap query on a read-only 1 m fine spatial hash, with per-triangle surface
material and area-weighted overlap samples; arbitrary `Height(P,Beyond)` callbacks (pure tests, C4 strip replay,
flat benchmarks) get a deterministic multi-probe fallback. Existing `Solve`/`SolveClassified` semantics stay
bit-identical for current callers; the Chaos callback opts into `SolveFootprint` gated by
`FVehicleState::bContactFootprint` plus `-TourContactLegacy`/`-TourPhysicsCompat` rollback. Flat/dry patches take
a **bFlat fast path executing the exact legacy arithmetic** (bit-identical calibration/captures); kerbs/edges/
slopes get continuous coverage, smooth load transfer and contact points. Contact-plane normals/slopes are
captured in Step 2 but forces stay world-Up (defer normal decomposition to Step 5 per [ProgramPlan.md](ProgramPlan.md)).

| Question | Answer (evidence / estimate) |
|---|---|
| Why the single ray fails | One midpoint probe per wheel per 1/960 s substep travels 8.68 / 10.13 / 10.47 cm at 300 / 350 / 361.8 km/h; 5 cm feature miss 42.4% / 50.6% / 52.2% (lattice `1-w/d`; W2 [Step01-NumericsStudy.md](Step01-NumericsStudy.md) §7). 1920 Hz leaves 4.34 / 5.06 / 5.23 cm → still 0 / 1.3 / 4.5% miss >345.6 km/h and no leading-edge/partial contact. |
| Coverage of E at policy rate | Swept length = chord 0.2703 m + substep travel; zero gap while travel < chord → continuous up to **933 km/h at 960 Hz inner** for every outer rate 30–240 Hz (PlanSubsteps holds `h=1/960`). 960 Hz overlap 18.34 / 16.90 / 16.56 cm at 300 / 350 / 361.8 km/h. |
| Cost of E (estimate) | Same 32 wheel-queries per 120 Hz callback as today, one triangle-clip query per wheel-substep on fine cells + 1 local route projection instead of point Sample + duplicate projection. Est. contact p99 **50–130 µs** (baseline 47.2–51.7 µs, budget 750 µs), worst8 **0.5–1.5 ms** (baseline 401–602 µs, budget 6000 µs); benchmark required. |
| Why not A/B/D | A: 2× full physics CPU (100–0 pair 15.8→31.4 ms), 30 Hz needs `MaxSubsteps≥64`/larger buffers, still misses at 361.8 km/h. B: 15 naive probes ≈0.7 ms p99/>6 ms worst8; even optimized ~100–200 µs and spacing not conservative. D1: tied to Chaos collision, unreproducible in pure tests; D2 adopted as production query core of E. |
| Determinism / rollback | Immutable read-only mesh data, fixed mesh-index/sample order, no alloc/UObject/random/time in callback; flat path reproduces legacy digests. Switches: `bContactFootprint` default true, `ResetCompat()` false, `-TourContactLegacy`, `-TourPhysicsCompat`, `-TourContactSweep=0`. |

## 1. Current contact path audit

### 1.1 Exact call flows

**Production Chaos callback** (`ContactSim` created only for Ultra+circuit+non-straight, `TourMode.cpp:163`;
`Begin` at `:670`; `Finish` in `PoseWheels` at `:244`):
```
ATourDriver::Tick: ContactSim->Begin(true, Road.Edge, {Pedal,Brake,Steer,GripScale})  TourMode.cpp:670
  -> FInput{Proxy,Tiles,Edge,Controls,Battery,Vehicle,Policy,Epoch,Gravity,Serial++} TourContactSim.cpp:192-211
Chaos PushData (<=1/120 s under Config/DefaultEngine.ini bSubstepping):
  OnPreSimulate_Internal (physics thread)                                    TourContactSim.cpp:123-171
    Read(*Body, Gravity) -> SI FBody{X,V,W,R,Moment,gravity}                 TourParticle.h:9-12
    PlanSubsteps(Dt,Policy) -> N, h=Dt/N<=1/960, bClamped                    TourContactSim.cpp:142
    SolveClassified(Body,Controls,Battery,Dt,N,
      Height = Tiles->Sample(Point, Cmd->Edge, Beyond), Record = samples/loads/Invalid,
      Out.Result, &Vehicle, Classify = Tiles->Classify(P.Ground, Edge, P.Beyond)) TourContactSim.cpp:148-164
    Commit(*Body, Out.Result, Dt): SetLinearImpulse(F*100*Dt), SetAngularImpulse(T*10000*Dt) TourParticle.h:14-20
PoseWheels -> ContactSim->Finish(Dt): drain futures, drop stale Epoch, time-average Ledger,
  Patches=last substep Tires, Beyond=last sample, Amount=KerbAt(Route.Project(...)), spins, GroundCheck
```
**Straight/legacy path** (`!Scheduled`; `-TourStraight`, legacy, C4 fixed-mount): `ATourDriver::Tick` runs
`TourDrive::FWheelStep::Integrate` (`TourMode.cpp:711-738`; `TourSuspension.h:19-76`):
`Count=clamp(ceil(max(|Delta_xy|/10cm,|Delta_z|/1.5cm)),1,40)`, `Delta=0` unless `NearEdge||FastVertical`
(`TourMode.cpp:665,708-709`) → normally **one engine trace at the current hub**; near edges a 10 cm-step sweep
of `ATourTrack::TraceGround` (`LandscapeMesh`+`Ground`, `ImpactNormal.Z>.7`, `bStartPenetrating` rejected,
`TourTrack.cpp:91-100`), `Travel=clamp(50cm-Hit.Distance,-12,12)` (`TourSuspension.h:7-14`). `TourUltra::Step`
runs **once per game frame** (`TourMode.cpp:797`), forces applied via `AddForceAtLocation` (`:825`). Step 2
should leave this path untouched (calibration/rollback; already 10 cm swept near edges). **C4 fixtures**:
fixed-mount `TourGroundCheck::CheckSampling` (`TourGroundCheck.cpp:215-279`) uses engine `SampleWheel` traces
for 3072 cases (2 speeds×2 angles×2 sides×3 Hz×4 stalls×32 phases) vs a 5 mm reference; `TourC4Replay`
(`TourC4Replay.cpp`) calls `Solve` with analytic `FStrip::Height` for 3072 trial cases (4 wheel rows each) vs
converging `Fine(3840..61440)`.

### 1.2 Per-substep solver sequence (`SolveClassified`, `TourContact.h:180-393`)

| Step | Behaviour |
|---|---|
| Setup `:184-212` | `H=Dt/N`; steer trig/Ackermann `SteerGeom{Base 3.0 m, Track 1.7 m, factor 1}` hoisted per callback; `FFloorConfig{Clearance .025, Stiff 60000, Damper 1500, MaxForce 25000}`. |
| Pose/steer `:215-224` | `Forward=R.GetForwardVector`, `Back=Forward.GetSafeNormal2D()`, `Front` rotated; `LongWheel={FrontL,FrontR,Back,Back}` (Ackermann). |
| Per-wheel probe `:230-255` | `Arm=R.RotateVector(.01*Axle(I))` (mount from CG, m); `Mount=X+Arm`; `Speed=V+(W^Arm)`; **midpoint** `Ground=Mount+Speed*(.5H)`; `Ground.Z=Height(Ground,Beyond)`; `Raw=.50+Ground.Z-Mount.Z-Speed.Z*(.5H)`; `Supported=Raw>=-.12&&Raw<.50`; `Travel=Clamp(Raw,-.12,.12)`; `SurfaceKind=Supported?Classify(P):-1`. |
| Load/ARB `:244-256` | `Static=Mass*(-Gravity or 9.81)*(I<2?Rear:Front)/(2*Base)`; `Vcomp=-Speed.Z` (start of substep); `CornerLoad(Static,Travel,Vcomp,Ratio)`; `Load=Supported?Corner.Load:0`; `AntiRoll(Ratio,TravelAll,LoadAll,ArbAll)` clamps transfer to available inner load, loads `[0,MaxLoad*Ratio]` (`TourVehicle.h:51-77`). |
| Contact arm/state `:257-268` | `Arm.Z=Supported?Ground.Z-X.Z:Arm.Z-.62`; `At=V+(W^Arm)`; `U=At\|Long`; `Slip=SlipAngle(...)` (`atan2` with max(\|U\|,9) denominator); fills `FContact` (`LoadN,U,Slip,Asphalt=Beyond<=0,GripScale,MeanGripN=-1,TravelM,Vcomp,Spring,Damper,ARB,BumpStop,SurfaceKind`). |
| Tire/brake/aero `:269-289` | Aero telemetry state + `TourUltra::Step(Tires, \|V\|, Pedal, Brake, Battery, Vehicle, H)` (`UltraDrive.cpp:87-480`): aero map, assists, tire grip/relaxation, brakes, drivetrain/combined slip, regen, thermal, battery. |
| Forces `:292-377` | Aero drag/side; per wheel `Fl=Long*Fx`, `Flat=(UpVector^Long)*Fy`, `Fn=UpVector*LoadN` at `Arm`; kerb rumble `EvaluateKerb(Kerb,\|V\|,Ground.X*18,Load,0)*.30` along body `Up` when `SurfaceKind==Kerb`; floor `EvaluateFloor(RideProxy=.10-.25ΣTravel,-Pitch,0,Vz,\|V\|)` along body `Up` at CG only (no torque, no tire-load reduction). |
| Ledger/record `:378-391` | Every term once into named `FForceLedger` buckets; `Applied=Force`, `Torque=Torque`, informational `Gravity`; `Ledger.Add(Step,1/N)`; `Record(J,H,State,Samples,Result)`; force/torque averaged; `if (J+1<N) State.Advance(F,T,H)` (semi-implicit predictor, `W*=1-.68H`). |

### 1.3 What is sampled, state granularity, units, traps

- **Sampled**: exactly **one point + one height** per wheel per inner substep at the midpoint-predicted contact
  centre (`P.Ground` XY = mount + velocity×H/2); no sweep, chord/width or tire radius/shape (flat-plane/world-Z heightfield).
- **`FTourTiles::Sample`** (`TourContactSim.cpp:47-65`): m→cm (`P*=100`), local 21-segment `Route.Project(P2D,Edge)`
  (`TourRoute.h:57-83`), `Beyond=Patch.Distance-Width(Patch.Edge)` in **cm**; Z starts at `TourCircuit::FieldHeight=-5 cm`
  (grass 5 cm below road, `CircuitScenery.h:8`) inside field box `|X-48000|<=201600 && |Y|<=160000` cm else `-1e6`;
  scans triangles in the 5 m cell (`Key=floor(P/500)`), XY barycentric test (`|D|=|((B-A)^(C-A)).Z|>1e-8`, `U,V>=0,U+V<=1`),
  takes **max Z**, returns `Z*.01` m. Tiles include every collision-enabled `"Circuit"` section (road section 4 +
  imported ground layers; Armco is separate and not in tiles).
- **`Classify`** (`TourContactSim.cpp:69-78`): **second** `Route.Project`, `Across=cross(Patch.Tangent,Cm-Patch.Point)`,
  `Amount=KerbAt(Along,Across,Width)` (`TourChaseCamera.cpp:27-45`); `Beyond<=1e-6→0` dry, `Amount>.25→2` kerb, else
  `3` grass, in `TourTire::ESurface` indices (0 dry,1 wet,2 kerb,3 grass,4 gravel, `TourTire.h:24-31`). **Trap:**
  `TourSurface::ESurface` is a different enum (Asphalt=0,Kerb=1,Grass=2,...); only `TourTire::ESurface` fits
  `FContact::SurfaceKind`.
- **`FPoint`** (`TourContact.h:44-49`): `Ground` (m), `Travel` (m, ±.12), `Beyond` (**cm**, mixed with SI; consumed as
  boolean/`Classify`), `Supported`. `FFeedback` copies `Samples[32][4]` + `Normal[128]` in tests (`TourContactSim.cpp:97-114`).
  **Per-wheel state only; no per-sample state exists.**
- **`FContact`** (`UltraDrive.h:46-59`): per-wheel `LoadN,SpeedMps,SlipAngleRad,Asphalt,GripScale,MeanGripN=-1,
  TravelM,VcompMps,SpringN,DamperN,ArbN,BumpStopN,SurfaceKind,Wetness=0,CamberRad=0`. **`FWheel`** (`UltraDrive.h:61-76`):
  `GripN,Fx/LongitudinalN(),LateralN,DriveN,BrakeN,RegenN,RollingN,SlipRatio,TreadMps,Qx/Qy/CombinedG,TempC/Wear/...,
  AlignTorqueNm`. Surface mapping `UltraDrive.cpp:206-253`: `SurfaceKind>=0→TourTire::ESurface`; `SurfaceKind==0` (dry)
  uses `MeanGripN>=0 ? MeanGripN : GripAtLoad(Load,Dry)` (bit-exact dry/calibration path); non-dry override uses
  surface table (`GripAtLoad`, `SurfaceRollingResistance`, `SurfaceRelaxScale`); friction-ellipse combined slip `:346-381`.
- **Telemetry**: `FForceLedger` buckets + `TourLoopTelemetry::FValues` (`TourContactSim.h:38-140`); 203-column
  `power.csv`/161-column `telemetry.csv`; `loop_*` append-only. `Finish` takes `Patches` from the **last substep**,
  `Beyond` from last sample, `Amount/Kerb` via full `Route.Project` per kerb wheel on GT (`TourContactSim.cpp:265-289`).

### 1.4 Why the single ray misses

Contact chord from static tire deflection (W2 §7): front 0.2659 m, rear 0.2746 m, mean 0.2703 m. Single-ray
spacing `d=v/960`: 8.68 cm @300 km/h (83.33 m/s), 10.13 cm @350 (97.22), 10.47 cm @361.8 (100.5). A 5 cm
perpendicular feature misses with probability `1-5/d` for random alignment (`d>5 cm`); 1920 Hz halves `d`.
Guarantee boundary at 1920 Hz is `v=0.05*1920=96 m/s=345.6 km/h`; 361.8 needs ≥2010 Hz. Even guaranteed hits
only occur when the **centre** reaches the kerb, so leading-edge contact (~3.2 ms earlier at 300 km/h),
partial-patch load split and surface blending are absent. Current kerb geometry: six strips at cuts
0/15/34/60/84/103 cm, height `H*(1-cos(2πT))`, peak `2H=4.4 cm` (`CircuitRoad.cpp:58-109`; `FStrip`
mirrors it, `TourC4Replay.cpp:61-77`).

| Speed km/h | Travel @960 | 5 cm miss @960 | Travel @1920 | 5 cm miss @1920 | 10 cm miss @960 | Sweep overlap @960 |
|---:|---:|---:|---:|---:|---:|---:|
| 300 | 8.68 cm | **42.4%** | 4.34 cm | 0% | 0% | 18.34 cm (continuous) |
| 350 | 10.13 cm | **50.6%** | 5.06 cm | 1.3% | 1.3% | 16.90 cm (continuous) |
| 361.8 | 10.47 cm | **52.2%** | 5.23 cm | 4.5% | 4.5% | 16.56 cm (continuous) |

### 1.5 Constraints and regression envelope

| Constraint | Evidence / source | Risk if contact changes naively |
|---|---|---|
| Flat-road calibration | Straight 30/60/120/240 Hz: 400 m 9.2416–9.2512 s, peak 361.834, 100–0 32.1668–32.2305 m, 200–0 125.14–125.30 m; `-TourPhysicsCompat` delta ≤1.2e-4 ([Step01-PhysicsLoop.md](Step01-PhysicsLoop.md) §5.3) | Any extra probe/algebra on flat shifts travel/load bits; must keep exact path |
| C4 fixed 3072 cases | `CheckGround.ps1 -C4`, 0 misses/outside; contact p99 47–52 µs, worst8 401–602 µs | Uses engine trace, but GroundCheck `Support/Measure` invariants on `P.Ground/P.Travel` must hold when callback enables footprint |
| C4 replay 3072 cases | `TourC4Replay` `Solve` + `FStrip`; entry/exit ±1/Outer, impulse ±5%/5 Ns, travel ±5 mm, load ±10%, unload/flight | Changing `Solve` default moves entry/exit/peak; keep legacy default + footprint replay gate |
| GroundCheck matrix | 26 runs (`TourGroundCheck.cpp:26-40`), 30/60/120 Hz, 3876 frames, `TOUR GROUND PASS`; `Support` checks `\|Visible-Ground\|<=.05 cm`, `\|Travel\|<=12.001` | `P.Ground` must be an actual mesh point height (centre probe), not footprint mean |
| AutoDrive ~145.4 s | 145.462/145.081 s, 0 contact loss, 2-lap gate | Kerb timing/impulse near kerbs; validate + rollback |
| 35 editor tests | `Drive.PhysicsLoop`, `PhysicsCore`, `ActiveDefaults`, tire/brake/surface/geometry tests | Legacy `Solve` source-pattern/unit tests must keep passing |
| 203-column telemetry | `TourPowerLog.cpp:57-58`, `TourRecording.cpp`; append-only consumers | No rename/reorder; new fields append-only |
| Determinism | Fixed-tick replay bit-identical 30/60/120/240/jitter (digest 8777567193938657577); production callback per engine substep | Query order/TMap iteration/alloc/threading break digests |
| CPU budgets | Contact p99 ≤750 µs, worst8 ≤6000 µs, total ≤2 ms @60 Hz / ≤1 ms @120 Hz ([Step01-BenchmarkProtocol.md](Step01-BenchmarkProtocol.md) §7) | Extra probes or per-sample `Route::Project`/`KerbAt` loops could exceed |

## 2. Alternatives compared

### 2.1 Summary

| Alt | Coverage/accuracy @300–361.8 km/h | Cost (est. contact/120 Hz callback, 32 wheel-substeps) | Determinism/engine/tests | Complexity | Verdict |
|---|---|---|---|---|---|
| **A. 1920 Hz single ray** | Travel 4.34/5.06/5.23 cm; 5 cm miss 0/1.3/4.5%; no lead-edge/partial contact; SIE kerb peak 5.19→2.41% | 2× queries (64/wheel-substeps); full physics 2× (100–0 15.8→31.4 ms); p99 ~2× ≈95–104 µs; needs `MaxSubsteps≥64`+buffers; 30 Hz clamps to 1/960 | Deterministic, low engine risk, no new data | Low | **Reject as solution**; keep as stress override |
| **B. Multi-probe grid (5×3/7×1)** | 5 long spacing 6.75 cm (not conservative for 5 cm); 7 long spacing 4.5 cm or 7×3=21 for guarantee; supports partial contact/normal/surface | Naive Sample+Classify ×15 ≈0.7 ms p99, ~8.3 ms worst8 (over budget); cached route/cells 3–5 µs/wheel-substep ≈100–200 µs p99, 2–4 ms worst8 | Deterministic; no engine changes; no exact triangle guarantee | Medium | **Reject as production**; reduced lattice as generic fallback |
| **C. Swept segment/interval generic** | Zero gap when travel<chord; min/max or plane fit; generic `Height` not analytic | 1 query/wheel-substep ~1–2× baseline | Deterministic; generic callback still lattice-limited | Medium | Merged into E production concept |
| **D1. Full Chaos convex tire** | Highest fidelity (real patch/normals/impulses) | High/unknown inside callback; Chaos collision coupling | Not callable synchronously in pre-sim; cross-machine determinism/replay risk; pure tests impossible | Very high | **Reject for Step 2** |
| **D2. Triangle-mesh footprint overlap (hash)** | Exact continuous triangle coverage; area/centroid/plane/material | Same as E: 1 query/wheel-substep on 1 m fine cells (~2–10 candidates); est. 50–130 µs p99, 0.5–1.5 ms worst8 | Immutable read-only data, mesh order deterministic, pure-test provider | Medium | **Recommended core** (production half of E) |
| **E. Hybrid D2 + generic probes + staged normal** | Production exact continuous; fallback deterministic lattice; world-Up initially, normal captured for Step 5 | Production est. 50–130 µs p99, 0.5–1.5 ms worst8; fallback only for non-tile tests | Best determinism/rollback/testability; flat fast path bit-exact; additive API | Medium | **Chosen** |

### 2.2-2.6 Detail and why each loses / E wins

- **A (1920 Hz only)**: minimal code (existing `-TourPhysicsInnerHz=1920`, `TourContactSim.cpp:174-180`), lowers kerb
  peak error, no new structures; but doubles **all** subsystems (tire/brake/drivetrain too, measured 100–0 CPU
  15.8→31.4 ms), doubles contact p99 to ~95–104 µs (within 750 µs), needs `MaxSubsteps`/`FFeedback`/`GroundCheck`
  buffer growth for 30 Hz (request 64 clamps to 32 → 1/960 unless raised), still misses 5 cm at 361.8 km/h, gives
  only 1–2 samples across 10 cm, no chord/width/edge blending. Useful sensitivity sweep, not a robust footprint model.
- **B (multi-point grid)**: design per wheel/substep: longitudinal 5 stations `{-13.5,-6.75,0,+6.75,+13.5} cm` with
  weights `{.125,.25,.25,.25,.125}`, lateral 3 stations `{-W/2,0,+W/2}` with `{.25,.5,.25}` (`W=0.265 m` front,
  `0.305 m` rear from 265/35 R21 and 305/30 R21, `Docs/UltraCalibration.md:49`, `ProfileCheck.py:41-42`), 15 probes,
  per-sample `CornerLoad` parallel springs, weighted contact point, cached-route per-sample `Classify/KerbAt`,
  normal from gradient. Simple and callback-agnostic, but naive cost multiplies baseline (47–52 µs p99 / 401–602 µs
  worst8) by ~15 (~0.7–0.8 ms p99, 6–9 ms worst8, at/over budget); optimized still ~100–200 µs and 6.75–8.9 cm
  spacing leaves sub-5 cm gaps unless 7×3 (21 probes); no exact guarantee between probes. Keep only reduced fallback
  (default 7 long×1 lat or 5×3).
- **C (swept interval generic)**: swept interval `[center±(vH/2+L/2)]` gives zero gap when `vH<chord` (960 Hz:
  overlap 18.3/16.9/16.6 cm at 300/350/361.8; policy holds for all outer rates 30–240 Hz; zero gap to 933 km/h
  inner) and captures lead-edge contact. Pure min/max jumps at overlap onset and loses partial load distribution
  unless area/weight samples are kept; generic `Height` callback cannot be queried analytically; plane fit across
  kerb edge ill-conditioned. Its production form is D2; fallback handles callbacks.
- **D1 (Chaos convex/triangle tire)**: richest physics (real tire enveloping, steep faces, manifold contact) and
  natural if the chassis body moves into Chaos collision; but pre-sim callbacks cannot safely issue world/scene
  queries, double-counts Chaos chassis collision/averaged impulses, manifold order is not deterministic/reproducible
  in pure tests/C4 replay, and calibration changes wholesale. Defer.
- **D2 (mesh overlap query)**: exact oriented-rectangle vs triangle clip in XY; area fractions give continuous
  height/load/surface weights, centroid gives contact point, triangle plane gives exact height and normal; read-only
  build-time mesh/hash/material; deterministic; cheap on 1 m cells. Cons: needs build-time triangle material and
  fine cells (~few MB), coplanar/stacked triangles must be handled deterministically, production-only (fallback
  needed for arbitrary callbacks), still a heightfield (vertical faces not drivable). Adopted as production query core.
- **E (hybrid, chosen)**: combines D2 production query + deterministic generic fallback + flat fast path + staged
  normal, preserving every existing caller/digest/gate while removing tunneling and adding footprint load/edge
  behavior. Medium complexity split into additive pieces; rollback is a flag/CLI.

## 3. Recommended design (Alternative E)

### 3.1 Interfaces and data structures (additive, SI, no callback allocations)

```cpp
namespace TourContact {
constexpr int32 MaxFootprintSamples=24;
struct FFootprintSample { FVector Position, Normal; double Weight=0., HeightM=0., AreaM2=0.; int32 SurfaceKind=-1; };
struct FFootprintSpec {
    FVector Center=FVector::ZeroVector;       // midpoint wheel centre Mount+Speed*(.5H), XY used
    FVector Forward=FVector::ForwardVector;   // unit horizontal wheel longitudinal (Ackermann)
    FVector Lateral=FVector::UpVector;        // unit horizontal lateral = UpVector ^ Forward
    FVector WheelVelocity=FVector::ZeroVector; double HalfLengthM=.135; // chord 0.27/2
    double HalfWidthM=.1325;                  // front .265/2, rear .305/2 (per axle)
    double SweepHalfM=0., SubstepH=0.; int32 EdgeHint=0; // SweepHalf=.5*H*|Velocity.xy|
};
struct FFootprintResult {
    FPoint Point; FVector Normal=FVector::UpVector, ContactPoint=FVector::ZeroVector; // Point legacy-compatible
    double SlopeLong=0.,SlopeLat=0.,SampleWeightSum=0.,MinHeightM=0.,MaxHeightM=0.,MeanHeightM=0.;
    double SupportedFraction=0.,KerbFraction=0.; int32 SurfaceKind=-1; bool bMixedSurface=false,bFlat=false;
    double SurfaceFrac[TourTire::SurfaceCount]={}; int32 NumSamples=0; // Samples stack scratch, never in FFeedback
    FFootprintSample Samples[MaxFootprintSamples];
};
using FFootprintQueryFn=bool(*)(void*,const FFootprintSpec&,FFootprintResult&);
struct FFootprintQuery { void* Context=nullptr; FFootprintQueryFn Query=nullptr; bool IsValid() const; };
}
// Existing Solve/SolveClassified bodies unchanged (legacy callers keep digests).
template<typename Query,typename Observe,typename Classify>
void SolveFootprint(FBody,FControls,TourUltra::FBattery&,double Dt,int32 N,Query&& Footprint,
    Observe&& Record,FResult&,TourUltra::FVehicleState*,Classify&&);
template<typename Surface> struct FGenericFootprint { Surface&& Height; /* deterministic lattice */ };
```
`FPoint`/`FFeedback` stay unchanged (`Samples[32][4]`, `Normal[128]`), preserving packet size, GroundCheck inputs
and 203-column telemetry. `FFootprintResult` is stack-local per wheel/substep; optional compact diagnostics
(`bOverflow`, `bSweepGap`) may be exposed in `FResult` or append-only `loop_contact_*` columns later.

### 3.2 `FTourTiles` additions and production query algorithm

Build once on GT in the constructor (`TourContactSim.cpp:20-45`), immutable afterwards:
1. **Per-triangle data** (`FTriangle`): keep `A,AB,AC,Inv`; add unit `Normal`, `MinZ/MaxZ`, XY `Bounds`, and
   `uint8 Material` in `TourTire::ESurface` indices at the triangle centroid with the existing rule
   (`Beyond=Route.Project(centroid,Edge).Distance-Width`; `KerbAt>.25→2 Kerb`; `Beyond<=1e-6→0 Dry`; else `3 Grass`;
   optional `-TourContactSurfaceV2` maps gravel/wet layers to 4 Gravel/1 Wet; default keeps 0/2/3 so calibration/
   off-track behavior is unchanged). Road strips are built aligned with edge/kerb cuts (`CircuitRoad.cpp:58-118`),
   so boundaries coincide with triangle edges; validate against the 101,610-point seam/classification set.
2. **Spatial hashes**: keep 5 m `Cells` for `Sample`; add `FineCells` at 100 cm (1 m) AABB insertion. Swept footprint
   AABB spans 1–4 fine cells → ~2–10 deduped candidate triangles (road strips ~15–23 cm wide × ~2 m row length,
   `Spacing≈2 m`). Deterministic insertion order = mesh index order; query only `Find` cell arrays, never iterate
   `TMap`; fine-cell memory est. a few MB (log bytes with existing `TOUR ground cache` line). Base field stays
   analytic (`FieldHeight=-5 cm` inside field box, else -1e6).
3. **Query** (`QueryFootprint(Spec, Out)`): build swept rectangle in wheel frame `(Forward,Lateral)`: longitudinal
   `[-HalfLengthM-SweepHalfM,+HalfLengthM+SweepHalfM]`, lateral `[-HalfWidthM,+HalfWidthM]`. If `vH>chord` (only
   clamped frames) split into `Nseg=Clamp(ceil(2*SweepHalfM/(2*HalfLengthM)),1,4)` equal sub-rectangles and merge
   weights (bounded cost, no gap). Compute AABB, gather candidates from `FineCells` in fixed X/Y order into stack
   `Indices[128]` deduped by linear scan/ascending triangle index; overflow → deterministic centerline 7-probe
   fallback + diagnostic. For each triangle (`|D|>1e-8`) clip XY triangle against 4 rectangle half-planes
   (Sutherland–Hodgman, 3→≤7 vertices in wheel frame): discard area ≤1e-12 m²; compute overlap `Area`,
   `Weight=Area/Area(rect)`, centroid and plane height `h`, unit normal, material; accumulate `Samples[]` (cap 24;
   excess contributes to sums only), `SurfaceFrac`, weighted `ContactPoint`, `Min/Max/MeanHeight`, weighted normals.
   Add virtual base-field sample if inside field box with weight `clamp(1-ΣTriWeight,0,1)` at `FieldHeight`, Grass,
   Up. Normalize deterministically without silently hiding overlaps (validate track has no non-coplanar stacked
   triangles). Fill legacy `Point` from **one centre point sample** (`Point.Ground={Center.X,Center.Y,CenterHeight}`,
   `Beyond` cm) so `GroundCheck` `Height(Point)` matches `Ground` within 0.05 cm. Return `bFlat=NumSamples>0 &&
   MaxHeight-MinHeight<=1e-9 && !bMixedSurface` (flat road = single height, dry surface).

### 3.3 Generic fallback (`FGenericFootprint`)

For arbitrary `Height(P,Beyond)` callbacks, C4 strips and synthetic tests: deterministic lattice over the same
swept rectangle with longitudinal `N_u=Clamp(ceil((L+2*SweepHalf)/0.045)+1,3,15)` stations (7 at sweep=0, spacing
4.5 cm; 9 at 300 km/h 1/960 total 0.3568 m, spacing 4.46 cm ≤5 cm; bounded 15), lateral `N_v=1` default
(centerline; sufficient for 1D strips) or `N_v=3` at `{-W/2,0,+W/2}` for edge tests, weights symmetric/binary-exact
(sum 1). Each station calls `Height` and classifier into a `FFootprintSample`; all heights equal within 1e-9 + single
dry/unknown surface → `bFlat=true` (legacy fast path). Analytic providers (`FStrip` footprint replay) may implement
their own interval/sampling and set weights accordingly. Existing `Solve`/`SolveClassified` never use the fallback,
so C4 replay/legacy tests are unchanged unless a test explicitly opts in.

### 3.4 Loop integration and aggregation

`SolveFootprint` mirrors `SolveClassified` (`TourContact.h:213-392`), replacing only the per-corner height block:
1. Same substep pose/steer/Ackermann (`:215-224`). Per corner `ArmBase=R.RotateVector(.01*Axle(I))`, `Mount=X+ArmBase`,
   `Speed=V+(W^ArmBase)`; build `FFootprintSpec{Center=Mount+Speed*(.5H), Forward=LongWheel[I],
   Lateral=UpVector^LongWheel[I], WheelVelocity=Speed, HalfLengthM=.135, HalfWidthM=(I<2?.1325:.1525),
   SweepHalfM=(bSweep?.5*H*Speed.Size2D():0), SubstepH=H, EdgeHint=CmdEdge}`; call provider once into stack `FO`.
2. **Flat fast path** (`bFlat` + single surface): exact legacy formulas/statement order at `FO.Point.Ground/Beyond`
   and centre classifier result (`:238-267`), guaranteeing bit-identical flat road/captures/digests.
3. **Non-flat**: per sample `Raw_k=.50+Height_k-Mount.Z-Speed.Z*(.5H)`, `Supported_k=Raw_k>=-.12&&Raw_k<.50`,
   `Travel_k=Clamp(Raw_k,-.12,.12)`; per supported sample `Static_k=Static*w_k`,
   `Part=CornerLoad(Static_k,Travel_k,Vcomp,Ratio*w_k)`; sum `Load/Spring/Damper/BumpStop` over supported samples
   (unsupported weights contribute zero). Wheel `Travel=Σ_supp w_k Travel_k / Σ_supp w_k` (or `-.12` if none),
   `Supported=any sample supported`, `P.Travel=weighted Travel`, `P.Ground`=centre point, `P.Beyond`=centre cm;
   `Static` keeps `-State.Gravity` (9.80 prod).
4. ARB: feed weighted `TravelAll`/total `LoadAll` to `AntiRoll` (`:256`) as today; transfer added to total load/`ArbN`;
   no per-sample ARB state.
5. Contact point/lever arm: `WeightedOffset=Σ_supp w_k*(u_k*Forward+v_k*Lateral)` from wheel-centre offsets (not
   midpoint translation); `Arm=ArmBase+WeightedOffset`, `Arm.Z=GroundSupportHeight-State.X.Z` (weighted supported
   sample height; flat reproduces legacy). `At=V+(W^Arm)`, `U=At|Long`, `Slip=SlipAngle(...)` identical to `:260-264`.
6. `FContact` per wheel: `LoadN`=ARB total, `SpeedMps=U`, `SlipAngleRad=Slip`, `Asphalt=Beyond<=0`, `GripScale=Input.Grip`,
   `MeanGripN=-1` on single dry asphalt (calibration path), suspension telemetry weighted, `SurfaceKind`=dominant/
   maintained single, `Wetness=0`, `CamberRad=0`; mixed surface fills additive `SurfaceFrac`/`bMixedSurface`.
7. `TourUltra::Step` stays once per substep with aggregate load/surface; **all persistent state stays per-wheel**
   (tire relaxation/thermal/brake/battery); samples are stateless spatial weights (no per-sample tire state explosion).
8. Forces/ledger: still world-Up `Fn=Up*Load`, `Fx` along `Long`, `Fy` along `Up^Long`, applied at `Arm`; kerb rumble
   condition `KerbFraction>0.25 && Supported`, amplitude scaled by `clamp(KerbFraction,0,1)`, phase
   `ContactPoint.X*18` (equals legacy on full kerb); floor uses weighted `AvgTravel` unchanged; ledger buckets and
   `Validate` invariants hold because sums enter each bucket once. `Record` signature/fields and predictor unchanged.

### 3.5 Surface classification and selection

- Per sample provider returns `TourTire::ESurface` index (production build-time material; generic provider calls
  classifier with one cached local route projection per wheel-substep, samples using `EdgeHint±3` or classifier
  contract). `SurfaceFrac[s]=Σ w_k [SurfaceKind_k==s]`; dominant `SurfaceKind` = argmax with fixed tie-break
  `DryAsphalt,WetAsphalt,Kerb,Grass,Gravel`; `KerbFraction=SurfaceFrac[Kerb]`, `bMixedSurface=(#fractions>.01)>1`.
- Flat/dry single-surface sets `SurfaceKind=0,Asphalt=true,MeanGripN=-1,bMixedSurface=false` → exact
  `UltraDrive.cpp:217-220` dry path. For mixed edge contact add additive `FContact::bool bMixedSurface=false; double
  SurfaceFrac[TourTire::SurfaceCount]={};` and a guarded `UltraDrive.cpp` branch when `bMixedSurface && VS.bSurfaceActive`:
  `BaseGrip=Σ frac_s*GripAtLoad(LoadN,s,Wetness,TP)`, `Crr=Σ frac_s*SurfaceRollingResistance(s,Wetness,TP)`,
  `RelaxScale=Σ frac_s*SurfaceRelaxScale[s]` (pass effective surface into tire evaluate). When false, existing code
  is untouched, so flat/dry/all existing tests are bit-identical. If zero `UltraDrive` edits are preferred in Step 2,
  dominant-only selection is the fallback (defer blending to Step 5).
- Wetness stays 0 (no environment plumbing; `WetAsphalt` only if a future interface sets it). Gravel from imported
  ground layers stays mapped to Grass by default to preserve current `Classify` 0/2/3 and off-track/AI gates; enable
  gravel behind `-TourContactSurfaceV2` only after dedicated descent tests.

### 3.6 Flat-exactness / calibration safeguards

1. Legacy `Solve`/`SolveClassified` source/behaviour verbatim; production uses `SolveFootprint` only when
   `Vehicle && Vehicle->bContactFootprint`.
2. `bFlat` fast path uses exact legacy arithmetic at the centre point (no weighted sum/shifted arm/blend)
   when all sample heights equal within 1e-9 and single surface → forces/state bit-identical to Step 1 on
   flat dry road (straight captures, flat benchmarks, replay digests expected unchanged).
3. Non-flat path runs only on real kerbs/edges/ground offsets/drops/slopes. SI units guard: `Ground` m,
   `Travel` m, `Arm` m, `Beyond` cm only at Height boundary; keep `FPoint.Ground` m (`GroundCheck` `*100` at
   `TourContactSim.cpp:276`). Constants `.50` ride height, `.12` droop, midpoint `Speed.Z*.5H`,
   `CornerLoad`/`AntiRoll`/`MassScale` untouched; new constants foot half-chord `.135` m and half-width
   `.1325/.1525` m (cite 0.2703 m chord, 265/305 mm widths) exposed for tuning.
4. Tests assert flat `SolveFootprint` equals `SolveClassified` bit-for-bit when `bFlat=true`; straight/
   physics-loop digests unchanged.

### 3.7 Slope, camber and contact-plane normal

Production `Normal` = normalized area-weighted average of overlapping triangle unit normals (flat road
exactly `(0,0,1)`); `SlopeLong/Lat = dh/du,dh/dv` over footprint/plane, clamped; for mixed kerb seams where
normals disagree strongly use mean-height central differences, clamp `Normal.Z>=.5`, fallback Up if
non-finite or height spread exceeds threshold. Step 2 keeps **world-Up force application** (`Fn=Up*Load`,
`Fx/Fy` along `Long`/`Up^Long`) to preserve calibration and avoid kerb-ramp normal noise; `Normal/Slope`
exposed for tests/telemetry/Step 5. Optional `FVehicleState::bContactNormal` (default false): `Fn=Normal*
Load`, project `Long/Lateral` onto contact plane (`Long-=Normal*(Long|Normal)`, normalize; `Lateral=
Normal^Long`), scale static load by `|Normal·Up|`; adopt only after Step 5 slope/camber/seam gates.
`CamberRad` stays 0 (wheel geometry is Step 3). Synthetic tests: 0/5/10° slopes, 3° camber, crown, two-plane
seam, kerb ramp — exact plane normals, no seam spikes, flat exactness, world-Up forces unchanged when flag
off.

### 3.8 Edge cases

- **Low speed/stationary**: `SweepHalf≈0`, flat fast path exact; near kerb edge overlap weight acts as
  probability fraction (parallel weighted springs), so leading-edge onset is partial/progressive (no
  teleport, no creep/jitter); stationary steering rotates rectangle via Ackermann `Forward`.
- **Drop/landing**: all `Raw<-.12` → `Supported=false`, `Load=0`, `Travel=-.12`, no tire forces (`!Supported =>
  zero forces` invariant preserved); touchdown when any sample enters `Raw>=-.12`; weighted spring/damper impulse
  validated against `DropReference` 7680/15360 Hz and GroundCheck drop tolerances (`|Land-Expected|<=1/120`, `|Ns-ref|<=10%`).
- **Steep wall/barrier**: ignore triangles with plane `Normal.Z<.7` (matches `TraceGround`
  `ImpactNormal.Z>.7`, `TourTrack.cpp:98`); samples `Raw>=.50` unsupported (legacy upper bound); Armco is
  separate Chaos collision; `ReflectBarrier` module stays outside callback.
- **Clamped frames**: subdivide sweep (bounded 4) and otherwise set `bSweepGap` + generic 7-probe fallback; never
  silently leave a gap. Floor uses weighted `AvgTravel`; floor remains CG-only no-torque/no-load reduction.
  GroundCheck `P.Ground` centre height keeps `|Visible-Ground|<=.05 cm`, `Travel` ±.12 m, `Crossed` bit
  (`Point.Z>3 cm`) still triggers on 4.4 cm kerb crests.

## 4. Engine integration considerations

- **Callback purity/cost**: `OnPreSimulate_Internal` (`TourContactSim.cpp:123`) runs on the physics
  thread/task graph. `QueryFootprint` uses only stack scratch (no allocations, no UObject/world/log, no TMap
  insertion/iteration, no full route search); `FTourTiles` is built once on GT and read-only; `TSharedPtr`
  only copied on GT in `Begin` (existing). Cost components: 1 local route projection (21 segments) per
  wheel-substep, fine-cell candidate gather (~2–10 tris), ≤4-half-plane clip per triangle, aggregates,
  centre point sample. Baseline 47.2–51.7 µs p99 / 401–602 µs worst8; target footprint stays ≤~2–3×
  baseline and far below 750/6000 µs, total physics ≤2 ms @60 Hz / ≤1 ms @120 Hz. Add `avg_us`/mode
  counters to `TOUR contact cost` during implementation. Memory: `FTriangle` ~48→96 B, ~135k road-section
  triangles (23 strips×2946 rows×2) + imported ground layers, fine cells ~1–4 MB ints + TMap overhead;
  measure/log at build.
- **Determinism/threading**: immutable inputs, ascending mesh-index candidate order, fixed lattice order,
  fixed surface tie-break, no time/random/unordered iteration. Footprint depends only on inner `h`/state,
  so fixed-tick replay digests remain cadence-invariant; production flat path reproduces legacy digest.
  Scratch is per-callback stack; no shared mutable state in tiles; `Serial/Battery/Vehicle` handling same as
  Step 1. Cross-machine Chaos bit-identity remains unproven (documented Step 1 limit).
- **Rollback/fallback matrix**: `FVehicleState::bContactFootprint=true` default active; `ResetCompat()` /
  `-TourPhysicsCompat` sets false (legacy point probe); new `-TourContactLegacy` forces production legacy
  `SolveClassified`; `-TourContactSweep=0` disables swept extension (footprint only, diagnostic);
  `-TourContactSurfaceV2` opt-in gravel/wet; `-TourPhysicsInnerHz` existing override. Missing/empty tiles,
  zero candidates, candidate overflow or non-finite query → deterministic point-sample/legacy or bounded
  generic fallback + diagnostic counter, no crash/alloc. `Vehicle==nullptr`, `-TourStraight` (`FWheelStep`),
  C4 replay (`Solve`) and `FFeedback` remain untouched; stale-epoch future outputs still dropped.

## 5. Test and benchmark plan

New implementation deliverables (not created here): editor test `UnrealTour.Drive.ContactFootprint`,
extensions to `TourPhysicsLoopTests`/`TourGroundCheck`/`TourC4Replay` flags (`-ContactMode
footprint|legacy`), `Tools/ContactFootprintBench.py` sweep analyzer and `CheckGround.ps1 -C4` mode/sweep
options; add `avg_us` to `TOUR contact cost`.
1. **Unit/flat/ledger tests**: legacy `Solve`/`SolveClassified` outputs/digests unchanged; flat
   `SolveFootprint` bit-equal to legacy with `bFlat=true`; synthetic triangle-clip areas/candidate dedup/
   rotated+15°/45°/90° crossings/seam at cell boundary/base-field weight/surface fractions/plane normals;
   `bFlat` false when any height differs; `FForceLedger::Validate(1e-5)` on partial kerb/edge/drop;
   `Applied==Force`, `Torque==Torque`, `ΣWheelFz==NormalSumN`, independent Newton–Euler residual <1e-6,
   static flat balance 0.0000 N, contact-arm torque check, `!Supported => zero tire forces/load`.
2. **Tunneling/coverage sweeps**: features 5 cm step, 10 cm step, real 1.03 m kerb profile (cuts/ramp,
   peak 4.4 cm), 5/10 cm rumble strips, raised-cosine/1D strip, lateral edge offsets 0/25/50/75/100%,
   diagonal 15°/45°/90°, both sides; speeds 300/350/361.8 km/h; outer rates 30/60/120/240 Hz fixed +
   uncapped/irregular/hitch (clamped) frames. Assert **0 misses** footprint at policy 960 Hz inner; entry/
   exit time vs converged fine-footprint reference (or documented chord/lead-edge shift), peak travel
   ±5 mm, load ±10%, impulse ±5%/5 Ns; compare legacy single-ray miss rates (42.4/50.6/52.2%, 1920 Hz
   0/1.3/4.5%); assert `bSweepGap==0` on policy frames and deterministic fallback when `vH>=chord`.
3. **Regression matrix**: `Check.cmd -ExistingBuild` 35 existing + new tests, Smoke/Probe/LapTest gates;
   `CheckGround.ps1 -C4` fixed 3072 cases 0 misses/outside, GroundCheck 30/60/120 Hz 26-run matrix 3876
   frames 0 errors, `TOUR GROUND PASS`, drop impulse/landing, seams 101,610 samples 0 mismatches, contact
   p99/max/worst8; C4 replay 3072 cases (a) legacy unchanged pass and (b) new footprint replay 0 failures
   vs footprint-aware converged reference/tolerances; straight 30/60/120/240/compat/variable
   `PhysicsBench.py` PASS + `TestUltra.py` exit 0; AutoDrive 2-lap `TOUR AI PASS` ~145.4 s,
   `TestRacingDriver.py` exit 0, 0 contact loss; race capture 203 columns aligned + `ForceGraphReport.py`
   PASS. Slope/camber synthetic tests (normal accuracy, flat exactness, optional `bContactNormal`);
   steep wall/barrier; floor+kerb; low-speed/stationary; drop.
4. **Determinism/performance measurements**: repeated runs bit-identical; fixed-tick replay across
   30/60/120/240/jitter with footprint provider identical digest; flag/sample change changes digest; no
   allocations; `TOUR contact cost` p99/max/worst8 at 30/60/120/240/uncapped footprint vs legacy vs
   1920 Hz; callback avg, total physics ms/frame vs 2/1 ms budgets; candidate/clip counts; memory log;
   host-jitter worst8 repeated runs.

## 6. Risks, rollback, open questions, proposed split

| Risk | Likelihood/impact | Mitigation |
|---|---|---|
| Flat/dry calibration or digest drift | High/Critical if naive | Legacy default + bFlat exact path + bit-exact test + straight/compat gates before enabling |
| C4/GroundCheck invariant break (`P.Ground` visible match, travel bounds, kerb cross) | Medium/High | Keep `P.Ground` centre-probe height; weighted travel bounded; run 3072+3072+26-run+drop gates; rollback flag |
| Kerb/edge classification seams (build-time material vs point Classify/KerbAt) | Medium/Medium | Validate 101,610 seam points; strip-aligned mesh; identical material rule; cached-route fallback; SurfaceV2 opt-in |
| Cost/worst8 regression, candidate explosion, fine-cell memory | Medium/High | 1 m fine cells, dedup cap, flat fast path, overflow fallback, benchmark + memory log, 1 query/wheel-substep |
| Aggregation feel (area mean vs max, kerb load, ARB/contact arm) | Medium/Medium | Expose half-width/length/pressure/sweep tunables; compare C4/kerb/AutoDrive/telemetry; legacy fallback; owner acceptance Step 10 |
| Clamped frames / sweep gap | Low/Medium | Bounded subdivision, `bSweepGap` diagnostic, generic 7-probe fallback |
| `FContact` blend touches `UltraDrive.cpp` (shared) | Medium/Medium | Additive default-false fields + guarded branch or dominant-only fallback; coordinate with lead |
| Telemetry/tool assumptions (203 cols) | Low/Medium | No column changes in core; append-only if added; update tools/tests |
| Cross-machine Chaos determinism | Known/Medium | Same-build query deterministic; keep Step 1 contract statement |

**Rollback**: runtime `-TourContactLegacy`/`-TourPhysicsCompat`/`bContactFootprint=false`; compile-time legacy solver retained; additive changes isolated so Step 1 commits/files stay revertible.
**Open questions**: (1) C4 replay: keep legacy as compatibility gate and add a footprint gate, or update existing
gate/tolerances? (recommended both); (2) footprint chord/width/weighting: fixed 0.27 m×265/305 mm uniform-area
weights (proposed) vs load-dependent chord/parabolic pressure later; lateral 3-station in production or tests only?;
(3) surface blending via additive `FContact`/`UltraDrive` branch, or dominant-only defer to Step 5?; (4) also unify
legacy straight path onto fixed-tick loop in Step 2 (separate loop workstream; leaving legacy keeps exact captures);
(5) gravel/wet classification and new append-only `loop_contact_*` columns now or later?; (6) normal application
timing (capture-only Step 2 recommended vs enable `bContactNormal` now).
**Proposed split**: S2-a (this audit/design) → S2-b (core: `FTourTiles` fine cells/material/query,
`FGenericFootprint`, `SolveFootprint`, flags/rollback, flat fast path, `Drive.ContactFootprint`, sweep bench,
perf/memory evidence, dominant-surface first) → S2-c (surface blending/kerb fraction/SurfaceV2, C4 footprint replay,
AutoDrive/straight/ground captures, force graphs, final Step02 decision doc) → S2-d (parallel lead loop-unification
workstream; Step 5 slope/camber normal application using captured normals/slopes).

## 7. References (internal evidence)

- [ProgramPlan.md](ProgramPlan.md) §1–3; [Step01-PhysicsLoop.md](Step01-PhysicsLoop.md) §3.5, §4, §5.3, §7;
  [Step01-NumericsStudy.md](Step01-NumericsStudy.md) §6.1, §6.3, §7, §9.4 (chord 0.2703 m, miss/probe/
  sweep tables, 960 Hz overlap 18.3 cm, kerb peak 5.19%/2.41% SIE, determinism);
  [Step01-CodeAudit.md](Step01-CodeAudit.md) §1–2 (order, units traps, slope-normal finding #14, force
  matrix); [Step01-BenchmarkProtocol.md](Step01-BenchmarkProtocol.md) §7 (contact p99 47.2–51.7 µs,
  worst8 401–602 µs, budgets 750/6000 µs and 2/1 ms, C4/Ground gates, tool gaps).
- Source: `Source/UnrealTour/Vehicle/Physics/{TourContact.h,TourContactSim.h,TourContactSim.cpp,
  TourVehicle.h,UltraDrive.h,UltraDrive.cpp,TourSurface.h,TourSurface.cpp,TourPhysicsCore.h,
  TourPhysicsCore.cpp,TourPhysicsBench.cpp,TourPhysicsTests.cpp,TourPhysicsLoopTests.cpp,TourTire.h}`,
  `Source/UnrealTour/Vehicle/TourSuspension.h`, `Source/UnrealTour/TourMode.cpp`,
  `Source/UnrealTour/TourGroundCheck.cpp`, `Source/UnrealTour/TourC4Replay.cpp`,
  `Source/UnrealTour/Track/{TourTrack.cpp,CircuitRoad.cpp,CircuitLayout.h,CircuitScenery.h}`,
  `Source/UnrealTour/TourRoute.h`, `Source/UnrealTour/Camera/TourChaseCamera.cpp`,
  `Tools/Vehicle/CheckGround.ps1`, `Tools/TestKerbSweep.py`, `Docs/UltraCalibration.md`.
- Worktree/branch: `C:\Users\suun\orca\workspaces\UnrealTour\contact-design`, `orca/contact-design`, base
  `e2bf8af`. No C++/Tools/existing-doc files were modified by this workstream.
