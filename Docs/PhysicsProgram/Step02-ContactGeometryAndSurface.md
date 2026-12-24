# Step 2 — High-speed contact geometry and surface physics: research, alternatives, decision, implementation and evidence

Status: **complete on `orca/physics-overhaul`** (local commits; not pushed). Previous step: [Step01-PhysicsLoop.md](Step01-PhysicsLoop.md). Program charter and step queue: [ProgramPlan.md](ProgramPlan.md).
Companion workstream reports (committed in full):

- [Step02-Research-ContactMethods.md](Step02-Research-ContactMethods.md) — mature-sim contact/tire-patch methods, contact-mechanics literature, UE 5.9/Chaos capabilities, full reference list.
- [Step02-Design-Alternatives.md](Step02-Design-Alternatives.md) — current contact-path audit, alternatives comparison, interface design, engine integration, test/rollback plan.
- [Step02-Numerics-ContactValidation.md](Step02-Numerics-ContactValidation.md) + [`Step02-NumericsResults.json`](Step02-NumericsResults.json) + `Tools/ContactFootprintStudy.py` — standalone footprint/sweep miss, envelope, load/lever-arm, slope, wall, rumble, rate and determinism validation.
- [Step02-BenchmarkAndRegressionPlan.md](Step02-BenchmarkAndRegressionPlan.md) + `Tools/ContactSweepBench.py` + `Tools/ContactCostReport.py` + [evidence](evidence/Step02/) — before/after protocol, contact-cost budgets, kerb-sweep bench and regression gates.

## 1. Decision at a glance

| Area | Decision for UnrealTour Step 2 | Why (measured evidence) |
|---|---|---|
| Contact geometry | **Exact oriented footprint rectangle vs track triangles per wheel per inner substep** (`TourContactGeometry::FTriangleField::QueryRectangle`), using the existing immutable 5 m spatial hash + exact Sutherland–Hodgman triangle clipping; generic height callbacks use a deterministic **9×9 probe grid** (`GenericFootprintQuery`). | Legacy single midpoint ray misses 42.4% of 5 cm kerbs at 300 km/h at 1/960 s (our C++ 64-phase test: 27/64 at 300, 32/64 at 350, 34/64 at 361.8 km/h; W3 independent: 42.40/50.63/52.24%). Rectangle footprint misses **0/64 at all three speeds**, 0 on diagonal 5 cm strips, 0 on lateral edge clips, and 0/64 stationary/low-speed cases; W3 swept rectangle 0% miss for every kerb width at 300–361.8 km/h. |
| Coverage / tunneling proof | Footprint chord **0.270 m × 0.280 m** (length/width) queried at the mid-substep predicted pose; substep travel is 8.68/10.13/10.47 cm at 300/350/361.8 km/h < chord, so successive footprints overlap continuously (18.34/16.90/16.56 cm overlap; continuous up to ~933 km/h at 960 Hz). | 0 misses across 64 phases at 300/350/361.8 km/h; matrix30/60/120 GroundCheck and AutoDrive drive over real kerbs/edges cleanly; W3 confirms continuous coverage at ≥372 Hz for 361.8 km/h and wall/step classification thresholds. |
| Support height / layering | **Upper-envelope resolution**: area-weighted overlap samples from triangles, filtered so only samples on the highest non-steep surface at their own XY remain (plus target upper-envelope background-field filtering). On a uniform/flat patch the solver collapses to the exact legacy midpoint arithmetic. | Real-circuit discovery: the `Circuit` mesh contains overlapping imported ground/turf sections ~3 cm above the road; naive averaging gave 3 cm height range everywhere and 1.5 cm effective travel bias. Envelope filtering restored exact Step 1 values on flat track (AutoDrive 145.462/145.081 s, Probe/LapTest identical, straight captures identical) while preserving kerb/edge detection. |
| Force distribution / lever arms | Non-uniform patches distribute **normal force across active contact samples** at each sample's actual 3-D ground point and normal (`PatchForce`), with tire tangential force applied at the weighted contact centroid in the contact plane; `P.Ground` remains an actual mesh sample point for GroundCheck invariants. Uniform/flat patches take the exact legacy single-point path. | C++ kerb-edge test: 50/50 road/kerb footprint → load 6812.3 N (vs 5773 N static front), `KerbFraction=0.500`, coverage 1.0, distributed normal torque `(3630.0, −429.9, 0.0) N·m`, ledger validates. Slope 5° test: normal `(−0.0872, 0, 0.9962)`, downhill normal component −4124.3 N. W3 independent 5×3 bed flat force/moment diff 0 N / 3.6e-12 N·m. |
| Surface physics | Per-sample surface classification (`ClassifyLocal` using cached route projection; no per-sample `Route::Project`) with area/weight fractions logged; production tire step receives dominant weighted surface (`SurfaceKind`), kerb rumble triggers at kerb fraction ≥10%. Full 7-surface material table/mixed-friction blending and gravel/wet/painted production coupling remain Step 5. | Surface fractions and contact normals are in telemetry for every wheel; kerb fraction test 0.500; flat road exact asphalt; active race60 stays surface 0; W1/W2/RaceRoom/ACC evidence supports per-sample material as the target; implementation keeps route-based 0/2/3 classification for compatibility. |
| Wall / step / steep geometry | Steep triangles (>60° from vertical) are skipped as non-drivable ground; samples with raw compression outside `[−0.12, 0.50]` are excluded; a >**0.12 m** height jump inside a non-uniform footprint treats the raised samples as a barrier/step (no vertical support). Chaos CCD/Armco collision still owns physical barrier response. | 1 m wall test: load sum 12.3 kN < 1.5× weight, normal_z 1.0; partial 0.3 m step: load sum 23,887 N = 1.00× weight, normal_z 1.0. W3: naive heightfield wall gives 5.6–37.8× static load and 5.5–18.3 m/s false launch; wall-aware keeps 1.00× static. Uniform top-plateau cases are still Chaos/barrier geometry responsibility (documented limit). |
| Floor / barrier | Existing floor contact (`TourSurface::EvaluateFloor`, CG average ride height) and barrier coupling (`NotifyHit` + `TourSurface::ReflectBarrier`) are unchanged; footprint carries per-sample normals/loads for tire/suspension contact only. | Floor/barrier tests and C4 wall rejection pass; floor footprint coupling is proposed in Step 3/5 rather than risking envelope/barrier gates in this step. |
| Engine / rollback | `FVehicleState::bContactFootprint=true` in active `Reset()`, `false` in `ResetCompat()`; `-TourContactLegacy` forces legacy single-ray contact in either mode, `-TourPhysicsCompat` restores full compat. No UObject/allocator/random/time in footprint query. C4 fixed-mount and C4 replay keep their legacy/stateless path; active footprint is validated by new `UnrealTour.Drive.ContactFootprint`, GroundCheck matrix and active captures. | `-TourContactLegacy` Probe reproduces Step 1 exactly (`maxKph=157.182 yawDegS=7.274 offsetM=1.696 brakeXM=75.048`); compat straight 120 reproduces baseline to ≤1.2e-4. |
| Telemetry / benchmarks | Append 13 per-wheel contact columns ×4 = 52 columns to `power.csv`/`telemetry.csv` (255/213 total): `patch_samples, patch_supported, patch_coverage, patch_len_m, patch_sweep_m, patch_h_min_m, patch_h_max_m, surface, surface_kerb_frac, surface_grass_frac, contact_nx, contact_ny, contact_nz`. | All 17,433 race60 rows column-aligned; `ContactSweepBench.py` **PASS** (127 checks, 16 sources), `ContactCostReport.py` **PASS** (26 checks), `ForceGraphReport.py` **PASS** on 255-column race60/straight120, `PhysicsBench.py` PASS 30/60/120/240/compat. |

## 2. Research synthesis (full citations in [Step02-Research-ContactMethods.md](Step02-Research-ContactMethods.md) §1–§3, §7)

- **Industry direction is distributed contact, not one point.** Forza moved from 1 contact point/tire at ~60 Hz to **8 points/tire at 360 Hz** (C. Esaki, Forza Monthly May 2021 via Gamereactor: https://www.gamereactor.eu/expect-a-huge-generational-leap-for-next-forza-motorsport/). BeamNG's pressure wheel evaluates normal force and friction **per contacting tire node** (default `numRays` 10, vanilla 16; 2000 Hz fixed steps; https://docs.beamng.com/modding/vehicle/sections/wheels/ and https://documentation.beamng.com/api/matlab-simulink/main/simulink/fundamentals.html). RaceRoom's Oct 2026 contact model evaluates **whole patch shape/movement against exact touched polygons** for kerb edges/sausage kerbs at fixed 400 Hz (https://store.steampowered.com/news/app/211500/view/1847286114028791). ACC v1.8 runs critical components at 400 Hz and quantifies 250 km/h ground-detection spacing improving 21 cm → 17 cm (https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/). iRacing's NTM V7 has a physically based carcass that sets patch location/size/pressure with belt dynamics (https://www.iracing.com/physics-modeling-ntm-v7-info-plus/); rFactor 2's QSA/TGM is point-based over the contact patch (https://www.studio-397.com/2017/12/6512/); SETA/Project CARS uses FE carcass elements plus a finite-difference contact-patch grid (Slightly Mad repost: https://www.assettocorsa.net/forum/index.php?threads/project-cars-2.42706/page-24). GT7 publishes no contact algorithm (GT7 1.31 notice: https://www.gran-turismo.com/world/gt7/news/00_1462138.html).
- **Contact-mechanics literature** gives patch chord `2√(2Rδ−δ²)` ≈ **0.2703 m** for R=0.35 m, k_t=220 kN/m at static load (0.266 m front / 0.275 m rear), rectangular brush patch length `a≈0.135 m` and zero-slip trail `a/3≈0.045 m` — matching the project's existing `PneumaticTrailM=0.045 m`; pressure distribution/trail shrinks with slip (Pacejka *Tire and Vehicle Dynamics* 3rd ed. 2012, DOI 10.1016/C2010-0-68548-8; Milliken & Milliken 1995; Gillespie 1992; SWIFT/FTire short-wavelength contact notes; Adams One-Point-Follower/MF-Tyre help). Single-point models require geometric enveloping for wavelengths below 2–3× contact length; **distributed patch contact is the physically correct answer** for kerbs/rumble/short obstacles.
- **UE 5.9 / Chaos** has triangle-mesh/heightfield `Raycast`, `OverlapGeom`, `SweepGeom`, `SweepGeomCCD` primitives, but Chaos Vehicles still uses one raycast/spherecast per wheel; the project's `FTourTiles` immutable triangle cache is the deterministic substrate (inspected engine sources in W1 §3). Chaos CCD on the chassis box handles barriers/walls; contact footprint queries should remain deterministic read-only mesh queries on the physics thread with no allocations/UObject calls.
- **Step 1 numerical baseline** ([Step01-NumericsStudy.md](Step01-NumericsStudy.md) §7): single ray travel 8.68 cm at 300 km/h means 42.4% miss for 5 cm features; 1920 Hz still misses 4.48% at 361.8 km/h; continuous coverage needs ≥372 Hz at 361.8 km/h for a 0.27 m chord; swept segment sweep or conservative probe grid (spacing <5 cm) is the minimum robust design.

## 3. Alternatives compared (with measured/cited numbers)

| Alternative | Miss / accuracy evidence | CPU / complexity | Determinism / engine fit | Verdict |
|---|---|---|---|---|
| **A. Single ray at higher inner rate** (1920 Hz, 1/1920 s) | W3: 0% miss at 300 km/h, still **1.26% at 350**, **4.48% at 361.8 km/h**; max missed width 5.06–5.23 cm; no leading-edge/partial contact; Step 1 measured 100–0 pair CPU 15.8→31.4 ms (2×). | 2× substeps, needs MaxSubsteps≥64 at 30 Hz; still not a contact patch. | Simple, deterministic, but cannot model load distribution/lever arms. | Reject |
| **B. Multi-probe footprint grid** (2/3/4/7 longitudinal, optional lateral; generic fallback) | W3: probe3 straight/diagonal 0% for 5 cm rectangular kerb but **100% miss on 1 cm lateral edge clip**, **0.62% miss raised-cosine at 361.8 km/h**; probe2/4 worse (31.1/17.5/10.4% at speeds); stationary 5 cm 2-D patch: 3×3 21.5%, 5×5 57.2%, 7×7 100%. Our **9×9 generic fallback** (spacing 3.5 cm, covering radius 2.43 cm) gives **0/36 misses** across orientations/offsets stationary. | W2 estimate naive 15 probes ≈0.7 ms p99/>6 ms worst8; our generic 9×9 only used for pure callbacks/active unit tests, not production active track. | Deterministic; spacing must be < feature width in both axes. | Use as **generic callback fallback**, not production geometry |
| **C. Swept interval/rectangle query** (oriented rectangle vs triangles, exact clipping) | Our C++: **0/64 misses** at 300/350/361.8 km/h, 0 diagonal, lateral edge hit, 0/64 low-speed/stationary; W3 swept_max_960 vs 1/7680 continuous ref: **0% miss**, entry/exit −0.16/−0.36 ms, travel −0.13%/+0.33%, impulse +1.37%/+2.99% on 1.03/0.30 m kerbs; narrow 0.30 m kerb peak excess −11% mean at 960 Hz (temporal sampling limit, −2.6–3.8% at 1920 Hz). | Our measured active contact callback: p99 **206–227 µs** at 30/60/120 Hz, worst8 **1.64–1.97 ms**, max 290–316 µs (budgets 750/6000 µs); cache 42.07 MB vs 25.05 MB baseline. | Exact mesh-index/order deterministic; one query/wheel-substep, no alloc; flat/uniform collapse exact legacy. | **Chosen: production query core** |
| **D1. Chaos convex tire/heightfield collision** | Physically detailed but tied to Chaos contact solver; cannot reproduce in pure tests; adds bodies/constraints/CCD cost; vendor evidence uses custom contact queries feeding force models, not convex tires. | High engine integration/collision risk, nondeterministic/repro in pure bench. | W1/W2/U1–U4. | Reject for Step 2 |
| **D2. Triangle-mesh footprint overlap / heightfield envelope (hybrid E)** | Adopted as core of chosen design; adds exact envelope layering fix discovered on real track; per-sample normals/steep flags; route-based classification cached once per footprint. | Medium complexity in new pure `TourContactGeometry` module; 5 m spatial hash retained (W2 proposed 1 m fine hash optional optimization). | No allocations in callback; all arrays/samples fixed; deterministic overflow merge. | **Chosen (E)** |
| **E. Hybrid: production triangle footprint + generic 9×9 fallback + flat-exact legacy path** | Footprint rectangle 0% misses; generic 9×9 0/36 stationary arbitrary 5 cm strips; flat/road exact legacy values (AutoDrive 145.462/145.081 s, Probe/LapTest/straight identical); kerb-edge distributed loads/moments; slope normals; wall/step guards. | 4–5× baseline contact p99 but well inside 750 µs budget; total physics budgets remain PASS; 36 editor tests, C4/Ground 3072/3072, manual batch 14 pass. | Rollback via `bContactFootprint=false`, `-TourContactLegacy`, `-TourPhysicsCompat`; C4/stateless callers unchanged. | **Chosen** |

**Chosen design: Alternative E (hybrid swept-footprint contact).** It is the smallest design that fixes the high-speed miss/tunneling limit with continuous exact coverage, gives physically correct per-sample normal loads/lever arms and contact normals, preserves flat-road calibration bit-for-bit through an exact collapse path, and stays within all performance and determinism budgets.

## 4. Design implemented

### 4.1 Modules and interfaces

New pure module `Source/UnrealTour/Vehicle/Physics/TourContactGeometry.{h,cpp}` (no UObject/allocator in queries):

```cpp
namespace TourContactGeometry
{
constexpr int32 MaxFootprintSamples=96;
struct FFootprintSample { FVector Ground; double HeightM,AlongM,LateralM,Weight; int32 SurfaceKind; double Beyond; FVector Normal; };
struct FFootprint {
    int32 Count; FFootprintSample Samples[MaxFootprintSamples];
    FVector Center,LongAxis,LatAxis; double HalfLengthM=.135,HalfWidthM=.14;
    double CenterHeightM,CenterBeyond,MinHeightM,MaxHeightM; int32 CenterSurfaceKind;
    bool bOverlapHit,bFieldCoverage; int32 TrianglesTested; Reset(); AddSample();
};
class FTriangleField {
    struct FTriangle { FVector A,AB,AC; double Inv; FVector2D MinXY,MaxXY; FVector Normal; bool bSteep; };
    TArray<FTriangle> Faces; TMap<FIntPoint,TArray<int32>> Cells;
    void AddTriangleCm(A,B,C); void BuildCells();
    double SamplePointM(PointM,DefaultHeightM,bool& bHit,bool bSkipSteep=false) const;
    struct FRectResult { ... samples, CoveredArea, MinHeightM,MaxHeightM, bSweptHit, TrianglesTested };
    void QueryRectangle(CenterM,LongAxis,LatAxis,HalfLengthM,HalfWidthM,DefaultHeightM,bFieldValid,FRectResult&) const;
};
}
```

Key algorithm details:
- **Rectangle query**: gathers candidate triangles from the 5 m spatial hash using a fixed 256-entry stack array + 256-slot open-addressing hash set (candidate-order deterministic; overflow falls back to a complete face scan, never silently drops); transforms triangle vertices into footprint local cm coordinates; clips each triangle polygon against the rectangle with Sutherland–Hodgman; computes polygon area fraction/centroid via shoelace, and evaluates **Z from the original triangle plane at the XY centroid** (not the shoelace Z formula). Triangles with normal >60° from vertical (`bSteep`) are skipped as non-drivable; downward normals are flipped.
- **Upper-envelope resolution**: each overlap sample's centroid is re-queried with `SamplePointM(..., bSkipSteep=true)`; samples hidden below a higher overlapping mesh layer are discarded. Background field residual samples are also discarded when a higher triangle covers their location. This fixed a real-track layering artifact (imported ground sections ~3 cm above the road) that otherwise biased every wheel by ~1.5 cm.
- **Generic fallback** `GenericFootprintQuery`: 9×9 probes over the same 0.27×0.28 m patch (long spacing 3.375 cm, lateral 3.5 cm; covering radius 2.43 cm < 2.5 cm half-width of a 5 cm strip) → any 5 cm strip at any orientation/phase is touched at any speed, including stationary. Normal is computed from a least-squares plane fit and only used when the grid residual is ≤2e-4 m (avoids inventing a fake slope normal across a step discontinuity; falls back to world Up).
- **Flat-exactness**: if all patch samples equal the center height within 1e-7 m, share the center surface kind, and have normals within 1e-5 of Up, the solver executes the exact legacy midpoint arithmetic (`P.Ground=Center`, same travel/load/force/torque order). Otherwise it runs the distributed footprint path.

### 4.2 Solver integration (`TourContact.h`, `TourContactSim.cpp`)

- `SolveClassifiedFootprint` takes a `FootprintQuery` functor; `SolveClassified` wraps it with `GenericFootprintQuery` so existing callers keep working; `TourContactSim` calls `SolveClassifiedFootprint` with `FTourTiles::QueryFootprint`.
- `FVehicleState::bContactFootprint` (active `Reset()` true, `ResetCompat()` false) gates the footprint path; `-TourContactLegacy` forces legacy single-ray; `-TourPhysicsCompat` restores full compat. Legacy path is byte-for-byte the previous single midpoint probe (C4 replay/stateless benchmarks/compat captures unchanged).
- `FTourTiles` now owns `FTriangleField Field`; constructor feeds mesh triangles and logs triangles/cells/bytes (`261,707` triangles, `17,410` cells, `42,067,016` bytes). `Sample`/`Classify` keep legacy semantics; `ClassifyLocal` computes per-sample surface kind from one cached route projection at the footprint center (`Beyond = |Across| − Width`, `KerbAt`); `QueryFootprint` fills `FFootprint` samples with per-sample surface kinds, Beyond, envelope center height (`bSkipSteep=true`), and overlap hit flag. A 5 m cell grid was retained over W2's proposed 1 m fine hash; the measured p99 budget is comfortably met.
- Per inner substep per wheel:
  1. Predict midpoint wheel center `Center = Mount + Speed·(0.5h)`; axes = horizontal wheel heading `Long` and `Up × Long`; query footprint (`HalfLength=.135`, `HalfWidth=.14`).
  2. For each sample compute legacy raw compression `Raw = 0.50 + Height − Mount.Z − Speed.Z·0.5h`; exclude outside `[−0.12, 0.50]`; if footprint height span >0.12 m, exclude raised samples above `min+0.12` as barrier/step (no wall climb). Weighted effective travel `RawEff = Σw·Raw/Σw`, effective ground height `Σw·Height/Σw`, contact centroid offset from weighted local offsets.
  3. Select dominant active surface by weight (center-kind tie break), compute kerb/grass/off-track fractions; `P.Ground` is a real active sample ground point (highest height, then largest weight) so `TourGroundCheck::Support` visual/raycast invariant stays valid; `P.Normal` is weighted sample normal.
  4. Compute ARB and corner spring/damper/bump load from effective travel exactly as before.
  5. Tire `TourUltra::Step` receives effective load, slip velocity at the contact centroid arm, and dominant `SurfaceKind` (or −1 when surface physics inactive).
  6. Force loop: uniform/legacy patches use the exact legacy single-point force/torque; non-uniform patches apply tangential tire force in the contact plane at the weighted centroid arm and distribute normal load across active samples along each sample normal at each sample 3-D arm (`Sarm = Point − State.X`). `FForceLedger` buckets and `Validate()` remain intact; kerb rumble triggers if `SurfaceKind==Kerb` or kerb fraction ≥10%; floor contact and aero force application are unchanged.
- Telemetry: appended per-wheel columns (13 × 4 = 52; power 255 / telemetry 213): `patch_samples, patch_supported, patch_coverage, patch_len_m, patch_sweep_m, patch_h_min_m, patch_h_max_m, surface, surface_kerb_frac, surface_grass_frac, contact_nx, contact_ny, contact_nz`. Scheduled rows carry time-averaged patch stats and force lag 1 (Step 1 contract); straight rows fill a same-frame single-sample summary (patch length/sweep 0, normal Up).

### 4.3 Design diagram (per wheel per inner substep)

```
State(pose,V,W) --predict midpoint--> Center, Long, Lat
   |                                      |
   |                     FTourTiles::QueryFootprint(Center,Long,Lat, .135,.14)
   |                        Route.Project(center) -> cached patch/Beyond/width
   |                        FTriangleField.QueryRectangle (spatial hash -> candidates ->
   |                          clip triangle vs rectangle -> overlap polygons:
   |                          area fraction, centroid XY, plane Z, normal; skip steep;
   |                          upper-envelope filter vs SamplePointM(skipSteep);
   |                          residual field sample envelope-filtered)
   v
FFootprint (samples with height, local offset, area weight, normal, surface, beyond)
   |  uniform/flat? --yes--> exact legacy midpoint arithmetic (bit-identical)
   |  no
   v
active samples: Raw in [-.12,.50], step-barrier >.12m guard
   -> effective travel/height/centroid, dominant surface + fractions
   -> CornerLoad + ARB -> TourUltra::Step (load, slip at centroid arm, surface)
   -> tangential Fx/Fy at centroid in contact plane + normal load distributed per sample
   -> FForceLedger buckets + Result.Patch telemetry + Force/Torque
```

## 5. Validation and evidence

### 5.1 Automated tests and gates (final build, `Saved\Logs\`)

- `cmd /c Build.cmd`: succeeded.
- **36/36 editor automation tests `Result={Success}`** (35 Step 1 tests + new `UnrealTour.Drive.ContactFootprint`); no failures.
- `Check.cmd -ExistingBuild` exit 0:
  - Smoke `TOUR SMOKE PASS contacts=4 pos=X=4178.820 Y=-9544.044 Z=49.886 speed=0.05` (identical Step 1);
  - Probe `TOUR PROBE PASS maxKph=157.182 yawDegS=7.274 offsetM=1.696 brakeXM=75.048 contactLoss=0` (identical Step 1);
  - LapTest `TOUR LAP PASS time=261.505 s maxError=0.950 m contactLoss=0` (identical Step 1);
  - AutoDrive `TOUR AI PASS laps=2` — **145.462 s / 145.081 s**, maxKph 277.8, contactLoss 0 (identical Step 1).
- `CheckGround.ps1 -C4` + C4 replay (`Saved\PhysicsProgram\step2\ground-final`):
  - 30/60/120 Hz `TOUR GROUND PASS` frames 969/1938/3876 errors=0; `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`; seams/crossings 101,610 samples 0 mismatches; C4 replay `PASS cases=3072 failures=0`.
  - Contact callback cost p99 **211.3 / 206.4 / 226.7 µs** at 30/60/120 Hz, worst8 **1699 / 1637 / 1972 µs**, max 290–316 µs (budgets p99 ≤750 µs, worst8 ≤6000 µs).
- Manual scripted regression `Tools\ManualTrials.ps1 -Batch 14` + `Tools\TestManual.py 14`: exit 0, all 7 scenarios × 4 batches clean (e.g. 60 Hz keys gap 4.46 m / peak slip 6.33°, pad 5.15 m / 2.61°, recover 4.41 m / 3.15°, wall 1 event / 0.09°, pulse 2.34 m / 3.40°, advice 6.01 m / 2.07°; late/wall single wall event).
- Rollback `-TourContactLegacy` Probe: exact Step 1 values (157.182/7.274/1.696/75.048).

### 5.2 New `UnrealTour.Drive.ContactFootprint` evidence (`Saved\PhysicsProgram\step2-patch8.log`)

- Flat triangle field query: samples=2, coverage=1.000000, weight=1.000000, centroid (0,0), height 0, normals Up.
- **5 cm kerb sweep at 1/960 s, 64 phases covering a full substep lattice** (`kerb_sweep.json` → `ContactSweepBench.py`):
  - 300 km/h (travel 8.681 cm): legacy single ray **27/64 misses = 42.2%**; footprint rectangle **0/64 misses**, peak detected height range 0.0300 m.
  - 350 km/h (travel 10.127 cm): legacy **32/64 = 50.0%**; footprint **0/64**.
  - 361.8 km/h (travel 10.469 cm): legacy **34/64 = 53.1%**; footprint **0/64**.
  - `ContactSweepBench` aggregate over 192 cases: footprint 0 misses (0.00%, worst missed width 0 cm); legacy 93 misses (48.44%, worst missed width 5.00 cm) — **TOUR CONTACT BENCH PASS**.
- Diagonal 5 cm strip (30°, 32 positions): 0 misses; longitudinal strip clipped at lateral edge inside 14 cm half-width: hit; stationary 5 cm strip at 36 orientations/offsets with generic 9×9 fallback: 0 misses; stationary/low-speed (0/0.5/5/15 m/s) kerb under patch edge not under center: 0/64 misses.
- Kerb-edge per-sample test: load0 6812.3 N, normal (0,0,32484.8), distributed normal torque (3630.0, −429.9, 0.0) N·m, range 0.0300 m, kerb fraction 0.500, coverage 1.000, ledger validates.
- Slope 5°: patch normal (−0.0872, 0, 0.9962); normal force (−4124.3, 0, 47141.2) N; ledger validates.
- Steep wall: 1 m wall load sum 12,341.8 N (<1.5× weight), normal_z 1.000; partial 0.3 m step load sum 23,887.4 N = **1.00× weight**, normal_z 1.000 (no wall-climb spike).
- Drop landing from 0.5 m: final z 0.4980 m, final vz 0.0005 m/s, max load 75,971.7 N (<4× weight), max travel 0.1200 m; rumble strip (5 cm ribs / 20 cm pitch / 2 cm high): height 0.0000–0.0200 m continuous; all finite.
- **Determinism**: 0.4 s active-footprint fixed-tick replay (kerb field, pedal/steer inputs indexed by inner tick) at 30 Hz (32 ticks/frame) vs 240 Hz (4 ticks/frame): identical final pose/time and **digest 16196963432884325803**.

### 5.3 Independent numerical validation ([Step02-Numerics-ContactValidation.md](Step02-Numerics-ContactValidation.md))

- 5 cm kerb miss at 300/350/361.8 km/h: single ray 960 Hz **42.40/50.63/52.24%**, ray 1920 Hz **0/1.26/4.48%**, swept_max 960 Hz **0/0%**; probe3 straight/diagonal 0% but **100% miss on lateral edge clip** and 0.62% miss on raised-cosine at 361.8; 2/4 probes 31.1/17.5/10.4%.
- Swept max 960 Hz vs 1/7680 s continuous sweep: 1.03 m kerb peak +0.19%, travel −0.13%, impulse +1.37%, entry/exit −0.16 ms; 0.30 m kerb peak excess **−11.0% mean at 960 Hz** (plateau 0.36 ms < substep 1.04 ms; −2.6 to −3.8% at 1920 Hz), travel +0.33%, impulse +2.99%. This is the documented temporal-resolution limit (sub-tick contact interpolation/1920 contact path proposed for Step 3+).
- Wall-aware classification: 1.00× static vertical load vs naive heightfield 5.6–37.8× static + 5.5–18.3 m/s false launch; multi-point flat bed force/moment diff 0 N / 3.6e-12 N·m; slopes exact Mg·cosθ normal and g·sinθ downhill; determinism digest `0xc7c7eb7fbfe8e321` identical across 30/60/120/240 Hz, irregular/jittered cadences and 57/75/144 Hz runs with 480 inner ticks.
- Edge cases: 15°/90° crossing, rumble strip aliasing (ray 9.3–10.6× static peak vs swept 1.52–1.62×), grass drop spreading contact loss over tire width, floor crest 0.65–0.71 MN floor force with penetration 2.4–2.5 mm, low-speed/stationary (ray detects only 2.9% of 2-D 5×5 cm placements; swept rectangle 100%).

### 5.4 Calibration, straight captures, AutoDrive and force graphs (`Saved\PhysicsProgram\step2\`)

- Straight captures (`-TourStraight -TourStraightTest -UseFixedTimeStep -FPS=<rate>`) unchanged from Step 1/baseline; `PhysicsBench.py` **PASS** for 30/60/120/240 and compat; `TestUltra.py` exit 0:
  - 30 Hz: 0–100 2.389509 s, 0–200 5.829074 s, 400 m 9.241595 s / 253.203 km/h, peak 361.837 km/h, 100–0 32.1668 m, 200–0 125.1374 m;
  - 60 Hz: 2.389808 / 5.835677 / 9.244707 s / 253.113 / 361.837 / 32.1706 / 125.1617;
  - 120 Hz: 2.390829 / 5.839853 / 9.247137 s / 253.067 / 361.837 / 32.1720 / 125.1738;
  - 240 Hz: 2.392066 / 5.842656 / 9.251156 s / 253.071 / 361.834 / 32.2305 / 125.2953;
  - 120 Hz compat: 2.388340 / 5.838764 / 9.245328 s / 253.046 / 361.773 / 32.1676 / 125.0819 (baseline delta ≤1.2e-4).
- Active AutoDrive 2-lap capture (`Saved\PhysicsProgram\step2\race60`): 17,433 rows, 255 power columns / 213 telemetry columns aligned; laps 145.462 s / 145.081 s, maxKph 277.8, contactLoss 0, `TestRacingDriver.py` exit 0; loop telemetry `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, inner 1.0417 ms; patch telemetry flat track: `patch_samples` mean 1.35 (range 1.0–2.56 triangles), `patch_coverage=1.0`, `patch_len_m=0.27`, `patch_sweep_m=0.2701–0.3504`, `patch_h_min/max=0.0`, `surface=0`, `contact_nz=1.0`.
- Force graph after evidence ([evidence/Step02/after/](evidence/Step02/after/README.md)): `TOUR FORCE GRAPH PASS` on 255-column race60 (`cols=255 misaligned=0`; longitudinal p50 29.8 / p99 851.8 N, lateral p99 129.9 N, vertical p50 0.90 / p99 8.57 N, yaw p50 11.8 / p99 319.0 N·m, peak load 25,924 N vs 25,552 N weight+down, aero CdA 0.7202, grip util 1.0) and straight120 (`static_weight` pass, longitudinal p99 37.9 N, peak load +0.18%).
- Contact tools: `ContactSweepBench.py` **TOUR CONTACT BENCH PASS** (127 checks passed, 0 failed, 16 sources; kerb sweep targets 0 misses / worst missed width <5 cm; captures force/normal/coverage/fallback checks; Ground/C4/sampling checks all pass); `ContactCostReport.py` **TOUR CONTACT COST PASS** (26 checks passed, 0 failed; 30/60/120 Hz ground, C4 fixed/replay, sampling, straight rates/spread 9.561 ms ≤10 ms, compat rollback, AutoDrive ≤146 s, 36/36 editor tests, physics-loop replay digests). Not-logged items are explicitly tolerated: avg contact cost (only p99/max/worst8 logged), sweep load/travel/entry-exit error fields in C++ JSON (covered independently by W3), cumulative clamp/drop counters, force-graph markers in the cost report.

### 5.5 Performance and memory

- Contact callback p99 206–227 µs (30/60/120 Hz), worst8 1.64–1.97 ms, max 290–316 µs: within 750/6000 µs budgets, with 4–5× cost vs single-ray baseline (44–56 µs p99) due to exact clipping/envelope queries. Real-track cache memory 42.07 MB vs 25.05 MB baseline (+17 MB for stored AABB/normals/steep flags). No per-frame heap allocation in the callback; fixed stack arrays and deterministic overflow merges.
- Static physics microbenchmark (`TourValidation` compat/stateless single-ray path) remains solver avg/p99 13.35/15.70 µs; active contact cost is the dominant new term at ~0.21–0.23 ms per 120 Hz frame callback; `ContactCostReport` frame-budget estimates remain well inside the 2.0 ms @60 Hz / 1.0 ms @120 Hz physics budgets.
- Inner-rate scaling remains available via `-TourPhysicsInnerHz=<120..1920>`; 1920 Hz halves substep travel (4.3–5.2 cm at 300–361.8 km/h) and W3 shows narrow-kerb peak error improves from −11% to −2.6–3.8% while doubling contact CPU. The wall/step guard keeps 0.3–1.0 m obstacles at 1.00× static load.

## 6. Risks, rollback, coordination and deliberate limits

- **Rollback**: `-TourContactLegacy` disables footprint in active mode (verified Probe exact Step 1); `-TourPhysicsCompat` / `FVehicleState::ResetCompat()` disables footprint and active physics; C4 fixed-mount/replay, stateless `Solve` (Vehicle=nullptr), and straight captures keep the legacy path. New columns are append-only; old tools (ForceGraphReport, PhysicsBench, TestUltra, TestRacingDriver) parse 255/213 columns; new `ContactSweepBench`/`ContactCostReport` are standalone stdlib tools.
- **Shared files touched**: `TourContact.h` (footprint solver path, `FContactPatchInfo`, `FPoint` fields, `FVehicleState::bContactFootprint` use, wall/step guard, distributed normals, envelope/representative point), `TourContactSim.{h,cpp}` (FTriangleField refactor, QueryFootprint, per-frame PatchInfo averaging, 52 telemetry columns), `TourMode.cpp` (`-TourContactLegacy` parse in BeginPlay/ReturnToGrid), `UltraDrive.h` (trailing `bContactFootprint` flag only; no tire/brake/aero/assist changes), `TourPowerLog.cpp`/`TourRecording.cpp` (append-only columns), new `TourContactGeometry.{h,cpp}`, new `TourPhysicsContactFootprintTests.cpp`. No changes to `TourBrakes.*`, `TourTire.*`, `TourDrivetrain.*`, `TourAero.*`, `TourAssists.*`, `TourSteering.*`, `TourSurface.*`, or calibration constants. Braking-overhaul worker internals untouched.
- **Deliberate limits**:
  1. Single-surface selection per wheel (dominant area); mixed-surface friction blending/7-surface material table (gravel/wet/painted) remains for Step 5. Surface fractions and per-sample normals are already logged so the blend can be added without new geometry work.
  2. C4 moving replay and C4 fixed mount do not exercise the new active footprint (they use compat/straight legacy paths); active footprint is covered by the new 5 cm/kerb/slope/wall/edge tests, GroundCheck active matrix at 30/60/120 Hz and active AutoDrive/Probe/LapTest.
  3. Walls/barriers remain Chaos CCD/Armco collision responsibility; footprint skips >60° triangles and excludes raised samples in >12 cm partial steps, but a wheel wholly on a flat 0.3 m+ top plateau in a synthetic heightfield is not blocked horizontally (no wall normal force in the suspension model).
  4. Narrow-kerb peak-force temporal accuracy at 960 Hz: 0.30 m raised-cosine kerb peak excess averages −11% (max 32–44%) due to plateau shorter than substep; geometry coverage is exact. Sub-tick contact interpolation or an optional 1920 Hz contact path is proposed for Step 3.
  5. Floor contact still uses CG-average ride height rather than per-sample floor footprint; barrier/floor coupling remains Step 5.
  6. Contact cost p99 is 4–5× baseline (still 3–4× under budget); a 1 m fine spatial hash and build-time per-triangle material IDs (W2) are optional CPU/classification improvements.
  7. GroundCheck worst8 budget remains sensitive to host OS scheduling hitches (one earlier concurrent run hit a 26 ms hitch and failed worst8; isolated final run passed 1.64–1.97 ms).

## 7. Proposed Step 3 outline

**Title: Steering/aligning torque, suspension geometry coupling and mixed-surface contact refinement.**

1. **Mixed-surface tire friction blending and material table**: use the per-sample `SurfaceKind`/fractions now logged to blend grip/rolling/thermal properties across kerb/asphalt/grass/gravel/wet/painted (TourSurface 7-class table) in `TourUltra::Step` or a wrapper; keep single-surface fast path when uniform; validate against `ActiveDefaults` surface tests, GroundCheck kerb matrix, AutoDrive kerbs/off-track and force graph ledger.
2. **Footprint floor/barrier coupling**: extend the footprint query to include floor/splitter contact height and barrier/wall samples with horizontal normals; evaluate floor load along actual floor contact points instead of CG average; validate wall/step/crest tests and `NotifyHit` reflection parity.
3. **Steering DOF and aligning torque**: apply `AlignTorqueSumNm`/pneumatic trail to a physical steering/kingpin compliance path (or correctly as chassis yaw moment via contact offset) rather than FFB-only; align with existing `TourSteering`, Ackermann and manual/scripted gates; prove force/torque ledger balance.
4. **Suspension geometry/unsprung mass coupling**: force-couple camber/toe/anti-dive/roll-centre and unsprung wheel-hop dynamics at 1/960 (or evaluate 1920 Hz contact path / sub-tick contact interpolation for narrow-kerb peak accuracy using W3's −11% → −2.6–3.8% result).
5. **C4 footprint replay gate + performance optimization**: add a parallel footprint replay/validation gate, evaluate 1 m fine spatial hash/material cache, and prove 30/60/120/240/uncapped determinism/performance budgets.

Deliverables: `Docs/PhysicsProgram/Step03-SteeringGeometryAndSurface.md` (or split), new tests/benchmarks, updated `ProgramPlan.md`, `PhysicsOverhaulResults.md`, evidence under `Docs/PhysicsProgram/evidence/Step03/`, rollback switches, full regression matrix.

## 8. Specialist agents dispatched for Step 2

| Agent (Orca dispatch) | Workstream | Commit / files | Key findings synthesized above |
|---|---|---|---|
| `contact-research` (`ctx_fe792706b0e9`) | Mature-sim/engine contact methods, contact-mechanics literature, UE 5.9/Chaos capabilities | `43abb76` → [Step02-Research-ContactMethods.md](Step02-Research-ContactMethods.md) (447 lines) | Forza 8 pts/tire at 360 Hz; BeamNG pressure-wheel nodes; RaceRoom exact polygon patch; ACC 400 Hz 17 cm detection; iRacing carcass/patch; SETA FE patch grid; GT7 undisclosed; brush trail a/3=0.045 m matches project; Chaos Vehicles still single ray/spherecast; recommends swept footprint + per-sample normal/material. |
| `contact-design` (`ctx_e1ecd75c7965`) | Current-code audit, alternatives comparison, interface/engine/test design | `90eafa7` → [Step02-Design-Alternatives.md](Step02-Design-Alternatives.md) (450 lines) | Recommends hybrid swept-footprint (Alternative E): exact oriented swept-rectangle-vs-triangle query, area-weighted samples, generic fallback, `bContactFootprint` + `-TourContactLegacy`/`-TourPhysicsCompat` rollback, flat-exact fast path; includes CPU estimates and regression/rollback plan; open questions on C4/floor/mixed-surface. |
| `contact-numerics` (`ctx_641a1f5e8d0b`) | Standalone numerical prototype/validation | `ec0d99e` → [Step02-Numerics-ContactValidation.md](Step02-Numerics-ContactValidation.md), [results JSON](Step02-NumericsResults.json), `Tools/ContactFootprintStudy.py` | Miss rates 42.4/50.6/52.2% ray960, 0% swept_max; swept vs continuous ref errors; narrow-kerb peak −11% at 960 Hz; probe3 lateral edge 100% miss; stationary 2-D miss; slope Mg cosθ/g sinθ, wall-aware 1.00× static vs naive 5.6–37.8×; deterministic digest across cadences; recommends swept footprint + max envelope + wall/step >0.12 m/45° + sub-tick/1920 for peak accuracy. |
| `contact-bench` (`ctx_025c17a1569f`) | Benchmark/regression protocol, contact cost/kerb-sweep tooling | `68baf16` → [Step02-BenchmarkAndRegressionPlan.md](Step02-BenchmarkAndRegressionPlan.md), `Tools/ContactSweepBench.py`, `Tools/ContactCostReport.py`, `evidence/Step02/` | Baseline contact cost/inputs, 73-column proposed telemetry, kerb-sweep JSON schema, regression matrix and rollback criteria; self-tested tools (51/45 checks); baseline race60/straight/AutoDrive/C4 numbers. |

The lead synthesized the four workstreams, selected Alternative E with exact 5 m-hash triangle footprint queries and upper-envelope layering plus generic 9×9 fallback, implemented the module/solver/telemetry/tests/rollback, regenerated all captures/evidence on the final build, and wrote this decision record. All worker commits were local-only and integrated by copying/committing on `orca/physics-overhaul`.

## 9. Key references (full list in [Step02-Research-ContactMethods.md](Step02-Research-ContactMethods.md) §7)

- Forza 8-contact-point/tire at 360 Hz: https://www.gamereactor.eu/expect-a-huge-generational-leap-for-next-forza-motorsport/
- BeamNG pressure wheels: https://docs.beamng.com/modding/vehicle/sections/wheels/ ; fixed 2000 Hz: https://documentation.beamng.com/api/matlab-simulink/main/simulink/fundamentals.html
- RaceRoom exact polygon patch contact: https://store.steampowered.com/news/app/211500/view/1847286114028791
- ACC v1.8 400 Hz and 21→17 cm detection: https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/
- iRacing NTM V7 carcass/patch: https://www.iracing.com/physics-modeling-ntm-v7-info-plus/ ; rFactor 2 QSA patches: https://www.studio-397.com/2017/12/6512/
- Pacejka *Tire and Vehicle Dynamics* 3rd ed. 2012, DOI 10.1016/C2010-0-68548-8; Milliken & Milliken (SAE R-146, 1995); Gillespie (SAE R-114, 1992); SETA/Project CARS patch grid repost: https://www.assettocorsa.net/forum/index.php?threads/project-cars-2.42706/page-24
- UE 5.9 Chaos triangle-mesh/heightfield query APIs and substepping/callback sources inspected in W1 §3 and [Step01-CodeAudit.md](Step01-CodeAudit.md).
