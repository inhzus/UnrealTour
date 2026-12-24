# Step 02 Research: Mature-sim contact/tire-patch methods, literature and UE 5.9 / Chaos capabilities

Status: pure research and analysis for the UnrealTour physics program lead (workstream S2-W1). No C++, tool, config or
existing-doc changes are made by this workstream. Branch `orca/contact-research`, based on `orca/physics-overhaul` at
`e2bf8af`. Evidence collected 2026-12-23 from fetched vendor pages, publisher/indexed literature records, the installed
UE 5.9 engine source (`Engine\Build\Build.version`: 5.9.0, CL 61469031, `++UE5+Release-5.9`) and the project source.
Evidence labels: **[P]** primary/fetched; **[S]** secondary/indexed (publisher 403 or PDF not fetchable; limits in refs);
**[C]** community/third-party; **[U]** unverified/undisclosed; **[E]** estimate or derivation from quoted inputs.

## 0. Decision-useful summary

1. **The industry direction is distributed contact, not one point.** Forza went from 1 contact point at 60 Hz to 8
   points/tire at 360 Hz [F1]; BeamNG's pressure wheel evaluates normal force and friction **per contacting tire node**
   [B1]; RaceRoom's Oct 2026 contact model evaluates the **whole patch shape and movement against the exact polygons
   touched** for kerb edges and sausage kerbs [R1]; Project CARS/SETA used a finite-difference contact-patch grid over a
   discretized tread [P1]; ACC moved critical components to 400 Hz, cutting 250 km/h detection spacing 21 cm -> 17 cm [A2].
2. **Single-point sampling remains the Step 1 limit.** At 1/960 s one midpoint probe advances 8.68 cm at 300 km/h and
   10.47 cm at 361.8 km/h, missing a 5 cm kerb 42.4% / 52.2% by the geometric miss model; even 1920 Hz misses 4.5% at
   361.8 km/h [E, Step 1]. A single probe needs **>=1667 Hz (300 km/h) / >=2010 Hz (361.8 km/h)** for guaranteed 5 cm hits.
3. **A footprint sweep or phase-independent footprint grid is the minimum robust design.** For the ~0.2703 m static
   chord [Step 1, R=0.35 m, k_t=220 kN/m], a swept segment covers continuously from **308 Hz at 300 km/h / 372 Hz at
   361.8 km/h**; at 960 Hz overlaps are 18.35 cm (67.9% of chord) and 16.56 cm (61.3%). A fixed grid needs spacing
   **<5 cm**: **7 longitudinal probes** across 0.2703 m (4.50 cm) guarantee 5 cm features; 4 probes give 9.01 cm for 10 cm.
4. **Recommended shape: hybrid.** Keep Chaos for chassis/barrier/CCD; extend immutable `FTourTiles` to return height,
   triangle normal and material/surface id; per wheel per inner substep query a **swept longitudinal footprint interval
   at 3 lateral offsets** (or 3x7 point grid if sweep is deferred); distribute suspension load over supported samples;
   apply each sample force at its contact point with its own normal/material; keep floor and barrier as separate sets.
5. **Per-sample forces fix lever arms, not only tunneling.** Current contact applies one normal load at one point under
   the wheel centre along world up, and keeps pneumatic trail in the tire model (`PneumaticTrailM = 0.045 m`). A patch
   yields geometric aligning torque and pitch/roll moments; a rigid brush in full adhesion gives zero-slip trail
   `a/3 = 0.045 m` for the 0.2703 m chord, matching the current default, while pressure distribution shapes sliding
   onset, saturation and post-peak trail (elastic carcass raises trail toward ~`0.5a`) [E][T5][T6].
6. **UE 5.9 has query primitives, not a tire-footprint contact solver.** Chaos offers triangle-mesh/heightfield
   `Raycast`, `OverlapGeom`, `SweepGeom` and `SweepGeomCCD` for sphere/box/capsule/convex; Chaos Vehicles itself still
   does one raycast or spherecast per wheel [U1-U4]. `FTourTiles` is the right deterministic substrate; missing pieces
   are normals/material IDs, multi-sample/sweep queries and cached cell/route lookups.
7. **Surface classification must move to per-sample triangle material plus route fallback.** Production currently emits
   only 0 dry / 2 kerb / 3 grass from `KerbAt` and `Route::Project`, though `TourSurface` owns seven surface classes.
8. **Do not make the tire a Chaos convex collider in Step 2.** A rigid convex tire cannot represent carcass patch load
   distribution and adds bodies/constraints/CCD cost; the vendor evidence is custom contact queries feeding a force model.

## 1. Mature simulator contact / tire-patch methods

### 1.1 Summary table

| Product | Contact representation | Sampling / rate / offsets | Kerb, edge, surface handling | Floor / barrier | Sources (grade) |
|---|---|---|---|---|---|
| **iRacing (NTM V6/V7)** | Physical carcass determines **where/how large the patch is**, its pressure, and how the tread belt/patch moves and steers relative to the rim; patch treated as mass on longitudinal/lateral/vertical/torsional springs. V7 adds belt dynamics and carcass-derived rolling drag. Exact sample count/pattern: **[U]**. | Force model 360 Hz, forces evaluated **twice per 360 Hz update**; 360 Hz FFB mode plays six physics samples per 60 Hz wheel update [Step 1 S1-S4]. Samples/offsets: **[U]**. | Tyre forces depend on surface, wetness, rubber, pressure/temperature/speed; kerb contact algorithm not public. | Not detailed in tyre blogs; walls are rigid-body collision. | [I1] 24 May 2010; [I2] 2 Mar 2018; Step 1 S1-S4 [P]/[S]. |
| **rFactor 2 / Studio 397 (TGM, QSA/CPM)** | Contact-patch model (CPM) before 2017; QSA computes **localized accelerations across the patch**; patch length grows with speed/load; patch points drive thermal/conductance models. TGM/TBC modes in Developer Mode; TGM described as thermo-mechanical brush-type model [C/secondary]. | 400 Hz physics, 2400 Hz tyres [S2]. Patch point count/spacing: **[U]**. | Longer patch raises trailing-edge slip speed/heat; detailed kerb-edge algorithm not public. | Not publicly detailed. | [S1] 25 Dec 2017; [S2] 31 Jul 2019; [S3] thesis [P]/[S]. |
| **Assetto Corsa (v7/v10)** | Official v10 is a complete tyre-model rewrite; pressure affects footprint/response, radius depends on angular velocity. Contact query count **[U]**. Third-party CSP extension "Extended Raytracing for Tire Collision Detection and Contact Patch Movement" exposes lateral/longitudinal rays per side (0 = one middle ray), `MAX_RAY_ANGLE=60` deg swept per side, low-speed ray doubling; implies base collision is ray-based, base count **[C]**. | 333 Hz [A3; AC1]; CSP adds optional rays for patch movement. | CSP rays sweep edges/kerbs; Kunos official kerb algorithm **[U]**. | Not detailed publicly. | [A1] 14 Jul 2016 [P]; [AC1] CSP wiki [C]; [A3] [S]. |
| **ACC (v1.8+)** | Single-point tyre model with multi-axial flex/camber/vibration and 400 Hz contact detection; at 250 km/h detection spacing 21 cm (v1.7, 333 Hz) -> 17 cm (v1.8), credited with better kerb/spring/damper behaviour. Point count **[U]**. | 400 Hz for tyres, suspension, springs, dampers, FFB; variable component tick; 17 cm detection at 250 km/h. | New camber model for kerb riding, 2-wheel moments, lateral forces on longitudinal bumps/kerbs, inner/mid/outside wear; rubber bumpstops absorb kerbs/jumps; physics-level tyre vibration. | Not detailed in blog. | [A2] 24 Nov 2021 [P]. |
| **Automobilista 2 (SETA/STM)** | Tyre split into many small patches; patch offset/deformation feeds mechanical trail; carcass network of flex control points. Source SETA/STM description: FE carcass elements + **finite-difference contact-patch grid**; patch size/shape/pressure from carcass, road forces transferred back. | 720 Hz physics [Step 1 S12], controller up to 360 Hz; grid resolution **[U]**. | Per-patch flat-spot impulses; tread spring/damping/hysteresis; surface rubber/wetness; exact kerb geometry **[U]**. | Undertray/aero ride-height coupling revised, bottoming fixed; barriers not detailed. | [M1] 31 Oct 2020; [M2] 13 Nov 2020; [M3] 25 Jul 2023; [M4] 30 Apr 2023 [P]; [P1] [S]. |
| **Gran Turismo 7** | No public contact geometry, sampling count, ray/mesh method or loop rate found. Yamauchi says contact-patch behaviour and graining are the hardest physics problem: patch changes with heat, wear and track state and is not easy to compute in real time. | **[U]**. | **[U]**; notices cite tyre/kerb stability revisions only. | **[U]**. | [G1] 24 Aug 2026 [S]; [G2] evo URL (no body); [G3] DiePresse (indexed quote); [G4] [S]. |
| **BeamNG.drive** | Pressure wheel: real-time physical tyre of **nodes, beams, triangles**; anisotropic radial beams soft in compression/strong in extension; ground contact per tire node; normal/friction use that node's load (not wheel total). | 2000 Hz fixed 0.5 ms steps [B2]. `numRays` default 10, most vanilla 16 (10-20); more rays smoother at low speed but more CPU and earlier instability. | Per-node static/sliding friction, load sensitivity (`noLoadCoef`/`loadSensitivitySlope`/`fullLoadCoef`), Stribeck, tread roughness; materials include `RUMBLE_STRIP`, wet asphalt, gravel, grass, ice, cobblestone; conicity/camber. | Optional tyre-triangle collision with own/other vehicles (`triangleCollision` default false, CPU cost); body/walls normal rigid collision. | [B1] docs 0.40.2.0 [P]; [B2] [P]. |
| **RaceRoom** | Oct 2026: contact model takes **whole tyre contact-patch shape and movement into account and evaluates it against the exact polygon shapes it touches**. Prior method not published. | Fixed 400 Hz physics (multiple ticks per logic loop to catch up); FFB optimised to 400 Hz. Polygon/contact sampling counts **[U]**. | Explicitly fixes kerb edges, sausage kerbs, two-wheeling, rollover; "kerbs, steps and grass edges now slow or push the wheel as it rides up and down them"; fewer FFB artifacts. | Not detailed. | [R1] 21 Oct 2026; [R2] 21 Oct 2026; [R3] 20 Oct 2026 [P]. |
| **Le Mans Ultimate** | pMotor 2.5 derived from rFactor 2; official store text says "advanced brush model" for slip angles and flat spots; 400 Hz physics directly to FFB. Further contact geometry **[U]**. | 400 Hz official; ~2400 Hz internal tyre is community inference [Step 1 S21, C]. | Not detailed. | Not detailed. | [L1] Steam appdetails, 2026-12-23 [P]; [L2] [P]/[C]. |
| **Project CARS / SETA** | Three coupled sims: FE carcass elements, tread/contact-patch finite-difference grid, heat transfer. Patch size/shape/pressure from carcass; tread forces transferred to carcass. | Grid resolution **[U]**; Madness physics 600 Hz in 2015 SMS statement [Step 1 S14]. | Componentized grip per tread element (deformation/adhesion/tack/tearing/cut), water, roughness; flatspots/hydroplaning emergent; kerb algorithm not detailed. | Not detailed. | [P1] repost, 1 May 2017 [S]. |
| **Forza Motorsport (2023)** | Chris Esaki (Forza Monthly May 2021): prior titles had **one contact point/tire at ~60 Hz**; new model has **8 points/tire at 360 Hz**, called 48x (some quote 40x) tire-collision fidelity. | 8 points/tire, 360 Hz; offsets/layout **[U]**. | Not detailed. | Not detailed. | [F1] Gamereactor 7 Jun 2021 [S, direct quote]. |
| **Codemasters / F1** | No credible public contact-geometry/sampling disclosure found. | **[U]**. | **[U]**. | **[U]**. | Gap; not used as evidence. |

### 1.2 What the vendor statements support (and do not)

- **Copy geometry, not a magic count.** Only Forza states a count (8 points/tire at 360 Hz) [F1]; BeamNG makes `numRays`
  tunable because more rays cost CPU and stability [B1]; ACC reports spatial detection distance (17 cm at 250 km/h) [A2];
  RaceRoom reports shape/polygon evaluation without a count [R1]. Our 5 cm requirement is stricter than any published
  spacing and must be derived from geometry (Section 5.1), not copied.
- **High-rate contact is paired with more than one point or a measured spatial resolution:** ACC 17 cm at 250 km/h [A2];
  Forza 8 points/tire at 360 Hz [F1]; BeamNG per-node at 2000 Hz [B1][B2]; RaceRoom exact touch polygons [R1]; rFactor 2
  patch points/QSA at 2400 Hz tyres [S1][S2].
- **Kerbs/edges are an explicit acceptance target:** ACC v1.8 names tyre-to-kerb and camber-on-kerb improvements [A2];
  RaceRoom names kerb edges, sausage kerbs and steps [R1-R2]; iRacing's 2010 blog cites curb hits as an empirical-model
  weakness [I1].
- **Community inference is marked:** AC per-side ray controls are CSP extension features [AC1]; rFactor 2 brush/TGM and
  2400 Hz internal rate are secondary/community [S3, Step 1], while 400/2400 Hz timing is official [S2]; GT7 has only
  difficulty statements [G1-G3].
- **Surface handling is per-material/per-region:** BeamNG ground materials + per-node friction [B1]; RaceRoom actual
  polygon [R1]; ACC wetness/temperature/off-line grip dynamics [A2]. No fetched tyre-contact source details floor or
  barrier contact; vendor silence is "not disclosed", not "unnecessary" (Section 5.5).

## 2. Vehicle-dynamics tire contact-patch literature

### 2.1 Geometry, load and inflation

- **Rigid-circle chord (baseline):** for radius `R` and vertical deflection `delta`, `L = 2*sqrt(2*R*delta - delta^2)`
  [E, Pythagoras; Step 1 numerics]. With project `FSpec::Radius = 0.350 m`, Step 1 assumed `k_t = 220 kN/m` and static
  loads give `delta` = 26.24 mm front / 28.05 mm rear and `L` = **0.2659 / 0.2746 m** (mean 0.2703 m). This is a rigid
  geometric estimate, not a measured footprint: `FSpec::Radius` is an effective rolling radius and pneumatic tires
  flatten differently with belt/carcass deflection.
- **Load and inflation matter independently.** SAE 2019 couples vertical load and inflation pressure in side-force
  characteristics [T1]; an indexed thesis summary of Smiley (1958) and Dodge (1981) states that if load and pressure
  change while holding deflection constant, contact-area dimensions do not change, and gives a deflection relation
  combining load, pressure, width and diameter [T2]. A fixed chord is a first-order baseline; patch length/width should
  follow load (later pressure/temperature) or sampled geometric overlap.
- **Patch shape is not a line or rectangle.** SETA derives patch size, shape and pressure distribution from the carcass
  FE model [P1]; FTire fits simulated footprint boundaries to measured contact-patch bitmaps [FT2]; the simplest brush
  model uses rectangular half-length `a`, half-width `b` and parabolic normal pressure [T3].
- **A ~0.27 m footprint sees a 5 cm feature partially.** The patch is 5.4x wider than the kerb; the leading edge climbs
  while the trailing edge remains on flat ground. Single-point models cannot express partial-kerb contact or load
  redistribution across the patch, which is why RaceRoom's polygon contact and SETA's grid exist [R1][P1].

### 2.2 Multi-point tire models and load distribution

- **Brush / Fiala / Pacejka:** bristles over `[-a, a]`; parabolic pressure `sigma_z(x)=sigma_z0*[1-(x/a)^2]`,
  `sigma_z0=3*Fz/(8ab)` (or `3*Fz/(4ab)` by width convention), with adhesion and sliding regions as slip grows [T4/T3].
  In full adhesion the rigid brush gives `Fy = 2*c_py*a^2*alpha`, `Mz = -(2/3)*c_py*a^3*alpha`, hence zero-slip trail
  `Mz/Fy = a/3`; the pressure profile sets the local friction limit and sliding onset (for parabolic pressure,
  `lambda = 1 - theta*|tan(alpha)|`), so it changes saturation force and post-peak trail [T6 indexed excerpt]. Pacejka
  notes an elastic carcass improves the simple model's trail toward `t ~ 0.5a` (stretched-string model) [T5].
- **Cattaneo-Mindlin:** Cattaneo (1938) and Mindlin (1949) solved tangential elastic contact with an outer slip annulus
  growing inward as tangential force rises; the continuum basis for partial/micro-slip later approximated by brush models
  [T7][T8].
- **Semi-physical models:** MF-Tyre is empirical Magic Formula with a single contact point follower by default;
  **MF-Swift** adds a rigid-ring belt, an enveloping contact model for short wavelengths/discrete obstacles, still uses
  single-point contact for slip and a phase-leading network for pneumatic trail [T9][T10]. **SWIFT-Tyre** (van Oosten &
  Pacejka, 2000) targets belt vibrations to ~60 Hz, slip variations with wavelengths >0.2 m, discrete obstacles and
  test-data validation [T11][T12]. Pacejka states that wavelengths below ~2-3x contact length require geometric
  filtering for single-point contact, and SWIFT adds an enveloping filter plus effective rolling radius variation [T13].
- **FTire:** rigid rim surrounded by a flexible belt/ring of interconnected elements with its own contact processor;
  ride/durability frequencies to ~120 Hz, obstacles of wavelength around half the contact patch length; footprint
  geometry/contact elements calibrated to measured footprints [FT1-FT2][T12]. It is the strongest literature precedent
  for a deformable multi-element patch against short obstacles.
- **Adams Tire:** four tire-road contact methods documented; "One Point Follower Contact" is the default for 2D road,
  3D spline, OpenCRG and RGR roads; FTire can use internal contact methods on all road types; forces/torques typically
  applied at the centre of the tire-road surface contact patch [T9 indexed vendor docs; direct page 403]. Adams/Tire
  exposes longitudinal/lateral relaxation lengths (sample 0.3 m) [T14 via Step 1].
- **Distributed load and force application:** if total load `N` is split across samples with weights `w_i` (sum 1),
  `N_i=w_i*N`; resultant moment about the wheel centre is `sum(r_i x F_i)`. A symmetric longitudinal pressure profile
  gives lateral-force offset = pneumatic trail; an asymmetric leading-edge kerb hit applies normal load ahead of the
  wheel centre and creates real pitch/roll moments through 3-D offsets. A single midpoint gives zero geometric trail.

### 2.3 Contact normal on slopes, camber and kerbs

- The contact normal is the surface normal, not world up. On banked/cambered ground the normal reaction tilts and gravity
  has an in-plane component; `TourSurface::EvaluateSlope` already computes downhill acceleration/normal load/lateral
  capacity for a prescribed slope, but production contact still applies `Up * LoadN` and uses world-up force axes.
- Camber thrust and camber behaviour are standard Pacejka/Milliken material [T4][T15]; ACC explicitly ties camber to
  lateral force on longitudinal bumps/kerbs and kerb-riding load [A2]; BeamNG models camber via geometry conicity and
  per-node contact [B1]. Straddling a kerb edge puts samples on different planes (asphalt/ramp/top), so one averaged
  normal is wrong; per-sample normals/forces are needed for two-wheeling/rollover, which RaceRoom also cites [R1].
- `ATourTrack::TraceGround` rejects hits with `ImpactNormal.Z <= 0.7` and returns only the first hit; fine for a single
  road ray, insufficient for a wheel edge straddling asphalt and a kerb/step.

### 2.4 Effective rolling radius, step climb, wheel hop and aligning torque

- **Effective rolling radius:** free rolling gives `V = Re*Omega`; loaded radius satisfies `Rl < Re < R`, with Pacejka
  approximation `Re = R - d0*[D*atan(B*d/d0)+E*d/d0]` [T16][T4]. Project `FSpec::Radius = 0.350 m` is already the
  effective rolling radius. A 5 cm step changes both loaded radius and instantaneous contact geometry; a height-only
  single point cannot produce the rearward contact normal and step-climb drag.
- **Step/kerb climb:** when the leading patch meets a step shorter than the patch while the trailing part is still low,
  the resultant normal tilts backward/upward, creating lift and longitudinal drag. RaceRoom's 2026 notes state kerbs,
  steps and grass edges "slow or push the wheel as it rides up and down them" [R2]; SWIFT/FTire enveloping filters target
  the same short-wavelength obstacle interaction [T11-T13, FT1-FT2]. UnrealTour's production classifier only adds kerb
  rumble when a single point is over a kerb; no leading-edge step load is modelled.
- **Aligning torque / pneumatic trail:** aligning torque rises with slip then falls as the patch saturates; expressed as
  side force times trail, and trail shrinks with slip [T4-T6; project `TourTire.cpp` uses `Trail =
  PneumaticTrailM/(1+4*Rho^2)`]. In a distributed brush, trail emerges from the shear force distribution and its moment
  arm. For a rigid brush in full adhesion, zero-slip trail is `a/3` regardless of pressure shape [T6]; elastic-carcass
  models reach ~`0.5a` [T5]. At the 0.2703 m chord (`a=0.13515 m`), `a/3 = 0.04505 m` equals the project default
  `PneumaticTrailM = 0.045 m`. Pressure/load-distribution shape must still be calibrated for where sliding begins and
  how trail falls after peak (e.g. `lambda=1-theta*|tan(alpha)|` for parabolic pressure) [T6]; this is a concrete Step 2
  proof obligation (slip sweep vs trail).
- **Wheel hop:** a self-sustaining longitudinal/vertical vibration of driven wheels; a 2025 bifurcation study shows
  inflation pressure and vertical load affect onset [T17]. Distributed contact plus exact relaxation/load coupling
  changes effective longitudinal stiffness/damping behind wheel-hop and brake-hop; a single point with uniform slip
  cannot represent leading/trailing-edge stick-slip phase differences. Add force-ripple/frequency metrics as validation.

### 2.5 Standing textbooks

Pacejka & Besselink, *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012, ISBN 978-0-08-097016-5, DOI
10.1016/C2010-0-68548-8 [T4] is primary for brush, relaxation, effective rolling radius, SWIFT and pneumatic trail.
Milliken & Milliken, *Race Car Vehicle Dynamics*, SAE R-146, 1995, ISBN 978-1-56091-526-3 [T15], and Gillespie,
*Fundamentals of Vehicle Dynamics*, SAE R-114, 1992, DOI 10.4271/R-114 [T18], cover load transfer, force application and
ride/wheel-hop context. Full text was not fetched; bibliographic records were verified via publisher/indexed citations.

## 3. UE 5.9 / Chaos contact capabilities and what UnrealTour already owns

### 3.1 Chaos collision and query surface (source-verified, UE 5.9.0 CL 61469031)

- **Collision classes.** Simple collision uses implicit shapes (sphere, capsule, box, convex); complex collision uses the
  asset triangle mesh. `UProceduralMeshComponent` builds collision only from sections with `FProcMeshSection::bEnableCollision`
  true; `bUseComplexAsSimpleCollision` defaults to **true** (procedural triangles are the simple collision surface), and
  the class header warns the feature is experimental and may change substantially [U1]. `ATourTrack` uses a `UProceduralMeshComponent`
  "Circuit" plus a landscape mesh; `FTourTiles` reads only sections with `bEnableCollision`.
- **Triangle mesh / heightfield primitives.** `Chaos::FTriangleMesh` stores triangles with a hierarchical spatial hash;
  `FTriangleMeshImplicitObject` exposes `Raycast`, `OverlapGeom` (sphere/box/capsule/convex), `SweepGeom` and
  `SweepGeomCCD` for each query shape [U2]. `Chaos::FHeightField` exposes `Raycast`, `Overlap`, `OverlapGeom`,
  `SweepGeom`, `SweepGeomCCD`, `GetHeightAt`, `GetNormalAt`, `GetMaterialIndexAt`, `IsHole`; CCD sweep implementations
  exist in `HeightField.cpp` and `TriangleMeshImplicitObject.cpp` [U3]. These are physics-thread C++ APIs, not a
  Blueprint wheel-footprint query.
- **Scene queries.** `UPrimitiveComponent::LineTraceComponent` / `SweepComponent` and `UWorld::LineTraceSingleByChannel`
  / `SweepSingleByChannel` execute one ray or one swept shape per call, not a multi-point footprint [U1]. The Chaos
  Vehicles plugin uses per-wheel `ESweepShape::Raycast` or `Spherecast`, sets `bTraceComplex` for complex sweeps, and
  offers `p.Vehicle.BatchQueries` to batch suspension raycasts; `p.Vehicle.ShowRaycastMaterial` visualises the physics
  material hit by a wheel ray [U2]. So stock UE vehicle contact is one ray/spherecast per wheel, like our current path.
- **CCD.** `FBodyInstance::bUseCCD` defaults false; `SetUseCCD` toggles it; Chaos stores the particle flag
  (`SetCCDEnabled`) and applies CCD sweeps in the solver's post-collision phase. CVars in `CCDUtilities.cpp`:
  `p.Chaos.CCD.EnableThresholdBoundsScale = 0.4` (sweep when displacement exceeds 0.4 x smallest bound extent; 0 always,
  <0 disables), `p.Chaos.CCD.AllowedDepthBoundsScale = 0.2`, resweep default true, clipping allowed when budgets run
  out, `ConstraintMaxProcessCount` initialised to 1 (comment says "Default is 2": source inconsistency), 4 correction
  iterations [U4]. Project chassis is a simulated `UBoxComponent` (244x98x33 cm half extents) with `Chassis->SetUseCCD(true)`
  at `TourMode.cpp:113`; CCD protects the rigid body against walls/ground impacts and does **not** sample our wheel force
  model or replace footprint probes.
- **Physics callback contract.** `Chaos::ISimCallbackObject` / `TSimCallbackObject` run on the physics thread.
  `OnPreSimulate_Internal()` is documented as **not once per sub-step when sub-stepping is enabled**;
  `OnPreIntegrate_Internal()` / `OnPostIntegrate_Internal()` run once per sub-step but require registering
  `ESimCallbackOptions::PreIntegrate` / `PostIntegrate`. External inputs are const internal data; the header expects
  callbacks to be pure/deterministic because re-simulation caches and skips identical callbacks [U5]. Production uses
  `OnPreSimulate_Internal()`, runs its own inner fixed-step loop (`PlanSubsteps`, h <= 1/960 s) and commits an averaged
  force/impulse once per callback [project source; Step 1].
- **Determinism / performance.** Engine provides deterministic plumbing (e.g. `FPBDCollisionConstraints::SetIsDeterministic`)
  and the pure-callback contract, but no universal cross-platform bit-identical guarantee was found; prove with digests
  and extend them to contact outputs. Chaos's BVH/spatial structures accelerate mesh queries, but point-in-triangle on a
  cached tile is cheaper than general mesh overlap/sweeps; batching exists in Chaos Vehicles because per-wheel queries are
  hot [U2]. No engine microsecond figures for footprint queries were found; measure in the existing loop benchmark.

### 3.2 What UnrealTour already owns (no edits made here)

| Existing piece | What it does now | Gap for Step 2 |
|---|---|---|
| `FTourTiles` (`TourContactSim.cpp`) | Immutable copy of drivable "Circuit" ProceduralMesh triangles with `bEnableCollision`; 5 m XY cells (`floor(P/500cm)`); `Sample(P,Edge,Beyond)` projects to route, tests candidate cell triangles by 2-D barycentric containment, returns max height `Z` (m) with field-height fallback; `Classify` uses `FTourChaseCamera::KerbAt` -> 0 dry / 2 kerb / 3 grass. | No normal, material/surface id or triangle index; point query only (no segment/sweep/overlap); 5 m cells hold many triangles; cache built once at construction (static track assumption, no invalidation); `Classify` repeats route projection and kerb lookup. |
| `TourContact::SolveClassified` (`TourContact.h`) | Per wheel per substep one midpoint probe `P.Ground = Mount + Speed*(0.5*H)`, `Z = Height(...)`; travel clamp `[-0.12,0.12] m` (support `Raw >= -0.12 && Raw < 0.50`); normal force `Up*LoadN`; horizontal wheel-axis forces; arm `Arm` with `Arm.Z = Ground.Z - State.X.Z`; one surface per wheel; additive kerb rumble when `SurfaceKind==Kerb`; floor proxy from mean travel/pitch via `EvaluateFloor` applied at CG as vertical stop + drag. | Single point misses 5 cm features at 300-361.8 km/h; no surface normal/contact frame; no patch load/trail/lever-arm; floor ignores actual ground under splitter; rumble is additive rather than geometry; no barrier query (Chaos handles walls/CCD). |
| `FWheelStep::Integrate` (`TourSuspension.h`) | Legacy game-tick straight path: equal-time slices along constant-velocity path, `Steps=max(Delta.Size2D()/10cm, abs(Delta.Z)/1.5cm)`, `Count=clamp(ceil(Steps),1,40)`, one `SampleWheel` trace per slice (`TraceGround` 50+12 cm, normal Z > 0.7), averaged grip/load/travel. | Better than one midpoint (10 cm spacing resolves 103 cm kerb at 350 km/h/30 Hz with 33 rays) but still misses 5 cm ~50% at 10 cm spacing and is a separate path; Step 2 should unify both on the footprint model. |
| `TourSurface` (`TourSurface.h/.cpp`) | Seven classes `Asphalt=0, Kerb=1, Grass=2, Gravel=3, WetAsphalt=4, Painted=5, Wall=6`; material lookup (`Asphalt 1.22`, `Kerb 1.08`, `Wet 0.92`, `Painted 1.02`, `Gravel 0.60`, `Grass 0.50`, `Wall 0.80`), wetness/rubber/temp scaling; `Classify`, `EvaluateSlope`, `EvaluateKerb`, `EvaluateFloor`, `ReflectBarrier`. | Production only emits 0/2/3; no triangle material routing; enum order differs from `TourTire::ESurface` (`DryAsphalt=0, WetAsphalt=1, Kerb=2, Grass=3, Gravel=4`); slope/floor/barrier helpers not driven by actual patch geometry. |
| `FContact` / `TourTire` | One `FContact` per wheel (Load, Speed, SlipAngle, Asphalt, GripScale, suspension state, SurfaceKind, Wetness, Camber); `TourTire` handles load sensitivity, combined slip, relaxation, camber, trail `0.045/(1+4*Rho^2)`, aligning torque; `AlignTorqueSumNm` goes to ledger/steering, not a patch body torque. | Needs weighted sample array/struct per wheel and per-sample load/surface/normal/application point; keep scalar path for rollback/calibration. |
| Chassis / track / host | Simulated `UBoxComponent` 2435 kg, CCD on, damping 0.68/0/0.008; callback via `CreateAndRegisterSimCallbackObject_External`; `FTourTiles` cached in `FTourContactSim`; `ATourTrack::TraceGround` line-traces Landscape/Ground and rejects Z<=0.7; Armco collides via Chaos. | Keep Chaos body/CCD/walls; contact samples must stay pure and lock-free; track mesh assumed static; validate/prepare any dynamic mesh change. |

## 4. Contact-geometry alternatives compared

**A** accuracy for 5 cm kerb/edge at 300-361.8 km/h; **B** edge/normal/load resolution; **C** CPU expectation per wheel
per 1/960 s substep, 4 wheels [E]; **D** determinism / integration risk; **E** evidence quality.

| Alternative | A: Accuracy / tunneling | B: Resolution / edge physics | C: CPU expectation [E] | D: Determinism / risk | E: Evidence | Verdict |
|---|---|---|---|---|---|---|
| **1. Single center ray** (current production; Chaos Vehicles base; older Forza; AC base concept) | 960 Hz misses 5 cm 42.4% (300 km/h) / 52.2% (361.8 km/h); needs >=1667/2010 Hz for guarantee; no leading-edge timing. | 1 point/normal/surface; zero geometric trail; no two-wheel/kerb-edge split. | 1 query/wheel/substep = 3,840/s total; cheapest. | Deterministic and already integrated (`FTourTiles::Sample`); cannot meet Step 2 goal. | Strong (current code, Step 1 numerics, ACC spacing, Forza baseline). | **Reject** except debug/compat fallback. |
| **2. Fixed multi-point grid** (Forza 8-point direction; BeamNG per-node analogy) | 7 longitudinal (4.50 cm) x 3 lateral = phase-independent 5 cm guarantee; 3 probes (13.5 cm) relies on phase interleaving (Step 1: 3.85 cm effective at 300 km/h), not guaranteed. | Per-sample height/normal/surface; quadrature gives load/CP; lateral spacing catches partial kerb width. | 9-21 samples/wheel/substep = 34,560-80,640 tile samples/s; cached lookups maybe a few us/substep; benchmark required. | Deterministic; low algorithmic risk; medium speed/cache risk. | Strong. | **Acceptable minimum** if sweep is deferred. |
| **3. Swept segment / CCD capsule along chord** (Step 1; SWIFT/FTire enveloping analogy) | Continuous coverage when travel < chord: >=308 Hz (300 km/h) / >=372 Hz (361.8); at 960 Hz overlap 18.35/16.56 cm (67.9%/61.3%); any width touched, force magnitude still needs substep integration. | Segment gives entry/exit crossings, normals/materials and min/max height; 3 lateral segments cover tire width; capsule sweep possible via Chaos `SweepGeom`. | 1-3 segment queries/wheel/substep (11,520/s at 3 lateral) plus crossing samples; likely <= 21 point samples if on tile hash; Chaos capsule heavier. | Deterministic pure tile sweep; medium complexity (segment-triangle at cell boundaries, crossing order). | Strong for tunneling/geometry; moderate for force distribution. | **Recommended core** with 3 lateral offsets (or footprint rectangle). |
| **4. Triangle-mesh footprint overlap query** (RaceRoom exact polygons; SETA grid; Chaos overlap) | Exact for any polygon edge/kerb in footprint; no sampling gaps; load weighted by overlap area; limited only by tessellation/footprint model. | Best edge fidelity: all intersecting triangles, exact crossings, per-triangle normal/material, partial contact area, two-wheeling/rollover and sausage kerbs. | Highest custom cost (polygon-triangle clipping/BVH; 5 m cells too coarse; Chaos `OverlapGeom` heavy); must budget/measure. | Deterministic if pure/immutable; high algorithm/integration risk and calibration surface. | Strong vendor need (RaceRoom); thin performance/algorithm evidence. | **Target end-state** if grid/sweep cannot reproduce partial patch edges; too heavy for first increment unless scoped. |
| **5. Full convex tire + heightfield rigid body** | CCD avoids tunneling but rigid tire has no carcass/patch deformation; contact is a stiff constraint, not pressure distribution. | Manifold gives points/normals but tire is not deformable; patch not flat; extra DOFs/constraints complicate wheel-hop/relaxation. | High: extra bodies/constraints/CCD per car; 20-car AI grid risks budget. | High risk to calibration, replay digest, AI, Step 1 loop contract. | Mixed; industry calls full FEM offline-only (iRacing [I2]). | **Reject**; keep Chaos CCD for chassis/barriers only. |
| **6. Hybrid production-style** (recommended: immutable tile sweep/grid + per-sample normal/material + distributed loads + Chaos CCD for body/barriers) | Meets 5 cm guarantee at 960 Hz (sweep overlap >16 cm or 4.5 cm probe spacing); preserves 1/960 inner loop and force ledger. | Per-sample normal/material, load weights, geometric CP/trail, partial kerb width, slope/camber frames; floor/barrier separate. | 3 swept queries or 9-21 cached samples/wheel/substep; must measure against Step 1 contact benchmark (solver avg ~13.4 us/substep before new queries). | Deterministic pure C++ on immutable tiles; incremental, rollback-switchable, compatible with compat mode. | Strongest combined vendor, literature and project evidence. | **Choose**; stage probes -> sweep -> overlap. |

## 5. Recommendations for UnrealTour Step 2

### 5.1 Minimum probe/sweep design for 5 cm features at 300-361.8 km/h, 960 Hz

For `v=km/h/3.6`, inner step `h=1/960 s`, travel `d=v*h`, idealized worst-case point-probe miss probability for width
`w` is `max(0, 1-w/d)` [E, same model as Step 1 numerics]:

| Speed | Travel/substep @960 Hz | Single-probe miss (5 / 7.5 / 10 cm) | Min single-probe Hz for 5 cm | Chord sweep overlap (0.2703 m chord) | Min sweep Hz for overlap | 7-probe spacing |
|---:|---:|---|---:|---:|---:|---:|
| 300.0 km/h (83.33 m/s) | 8.68 cm | 42.4% / 13.6% / 0.0% | 1,667 Hz | 18.35 cm (67.9%) | 308 Hz | 4.50 cm |
| 320.0 km/h (88.89 m/s) | 9.26 cm | 46.0% / 19.0% / 0.0% | 1,778 Hz | 17.77 cm (65.7%) | 329 Hz | 4.50 cm |
| 340.0 km/h (94.44 m/s) | 9.84 cm | 49.2% / 23.8% / 0.0% | 1,889 Hz | 17.19 cm (63.6%) | 349 Hz | 4.50 cm |
| 361.8 km/h (100.50 m/s) | 10.47 cm | 52.2% / 28.4% / 4.5% | 2,010 Hz | 16.56 cm (61.3%) | 372 Hz | 4.50 cm |

Rate reference at 300 km/h: 30 Hz 277.78 cm (98.2% miss), 60 Hz 138.89 cm (96.4%), 120 Hz 69.44 cm (92.8%), 240 Hz
34.72 cm (85.6%), 480 Hz 17.36 cm (71.2%), 960 Hz 8.68 cm (42.4%), 1920 Hz 4.34 cm (0.0%). At 361.8 km/h, 1920 Hz
spacing 5.23 cm still misses 4.5% of 5 cm kerbs; a 5 cm single-probe guarantee needs >2 kHz after the substep policy is
fixed. `FWheelStep::Integrate`'s 10 cm slicing is not phase-independent for 5 cm either; unify the straight path on the
footprint model rather than only tuning slice length [E; Step 1].

**Step 2 query contract:**
1. **Footprint half-length:** `a = 0.5*sqrt(2*R*delta - delta^2)` with `delta = N_i/k_t`; calibrate `k_t` (Step 1 used
   220 kN/m), clamp `a` (e.g. 0.10-0.18 m at nominal loads), optional cap from actual geometric contact.
2. **Swept interval:** per wheel per substep take start `P0 = Mount + Arm` projected down and end `P1 = P0 + V_wheel*h`
   (no future render-pose traces); query `[P0 - a*f, P1 + a*f]` along wheel forward `f` at **3 lateral offsets**
   (inner/centre/outer, e.g. `-w/2, 0, +w/2`; expose tire width `w` ~0.25 m as data). If no sweep yet, sample
   **7 longitudinal x 3 lateral** points (4.50 cm spacing) at 960 Hz; 3x3 only as interim with interleaving caveat.
3. **Return per sample:** `{Z, face normal, triangle/material id or surface class, supported, longitudinal s}`; add
   `SamplePatch`/overload without changing legacy `Sample` semantics; cache cell lookup and route projection per
   wheel/substep; review 5 m cell size/locality for footprint cells.
4. **Proof:** phase-offset kerb test (5 cm, 0.30 m raised-cosine kerb as Step 1 numerics) at 300 and 361.8 km/h across
   >=20 substep phases: 100% detection for grid and sweep, single-ray control reproduces ~42%/52% miss. Also test 2 cm
   kerb, 5 cm vertical step, 10 cm sausage kerb, diagonal kerb crossing, banked/cambered surfaces.

### 5.2 Per-sample load, force and lever-arm treatment

- Compute total wheel normal load `N_wheel` once from suspension/tire spring-damper-bumpstop (including anti-roll/load
  transfer as today). Split across supported samples with weights summing to 1: start with area/uniform weights over
  supported footprint fraction; expose a load-distribution shape parameter (uniform vs parabolic) to calibrate trail.
  A rigid brush gives zero-slip `a/3` (~0.045 m, matching current default) in full adhesion; pressure shape changes
  sliding onset and post-peak trail, and elastic-carcass literature is ~`0.5a` [T5][T6]. Record the chosen distribution
  and validate trail vs slip against the current steering/FFB feel.
- Per sample `i`: derive surface from its triangle/material id (route fallback), evaluate existing `TourTire` slip/load
  law with `N_i` and shared wheel slip state (or per-sample relaxation if edge slip differs), and compute forces in the
  sample contact frame (tangent perpendicular to sample normal). Sum forces and torques `sum(r_i x F_i)` about the CM
  using the actual 3-D contact point, not one `Ground.Z` arm. This yields geometric aligning torque in yaw, pitch from
  leading-edge kerb load, roll from inner/outer height difference (two-wheeling).
- Apply normal reaction along sample normal `n_i`, not world up; on flat ground this matches today, on slopes/camber/kerbs
  it gives correct load split automatically. Keep existing scalar `AlignTorque` only for FFB/telemetry compatibility; do
  not add both geometric patch moment and empirical trail moment to the chassis.
- Maintain invariant `sum_i N_i = N_wheel` (tolerance), finite checks, and `-TourPhysicsCompat`/legacy scalar rollback;
  confirm straight-line calibration and AutoDrive lap remain within the accepted band.

### 5.3 Surface classification strategy

- Store a small surface id and face normal per `FTourTiles` triangle at build time, from ProceduralMesh
  material/section slots if authored, or mapped once on the game thread from `CircuitRoad`/route metadata (never in the
  callback). Per sample classify from triangle id with current `Route::Project` + `KerbAt` as fallback for existing
  painted 103 cm bands.
- Aggregate supported surface fractions per wheel by load/area weights (e.g. 60% asphalt/40% kerb while straddling a
  kerb) for friction and telemetry instead of one class per wheel.
- Canonicalize enum indices: `TourSurface::ESurface` (7 classes) vs `TourTire::ESurface` (5 classes) have different
  ordering (`Kerb=2` in TourTire, `Kerb=1` in TourSurface; `WetAsphalt=1` vs 4). Use one enum or explicit conversion
  table; add hysteresis/minimum residence distance; reduce additive kerb rumble where geometric kerb load already carries
  the impulse to avoid double-counting.
- Keep tiles immutable after build; if a track mesh updates, rebuild/invalidate on the game thread with an epoch.

### 5.4 Slope / camber / normal handling

- Replace world-up normal with per-sample tile normals; build tangent frames (`tangent = normalize(cross(n, wheel_forward))`,
  lateral `n x tangent`) for slip/force axes. Use `TourSurface::EvaluateSlope` as validation oracle on a single inclined
  plane (downhill accel, normal load, lateral capacity); real tile geometry should reproduce it without extra approximation.
- Camber is the angle between wheel plane/axis and sample normal; keep camber thrust/grip scaling in `TourTire` but per
  sample. Do not average normals across a sharp kerb edge into a fictitious plane.
- Retain wall rejection for near-vertical faces, but allow kerb/ramp faces in footprint samples (lower Z threshold or
  use `Wall` material to separate barriers); test 10-degree bank, 15-degree camber, kerb ramp at 300 km/h.

### 5.5 Barrier / wall / floor considerations

- **Barriers/walls:** keep Chaos rigid-body collision + chassis CCD as the sole barrier solver; `TraceGround` already
  notes Armco still blocks the chassis, and `ReflectBarrier` is an analytic test/compat helper, not world collision. Do
  not add barrier forces to the wheel contact model; if wheel-wall scrape telemetry is wanted, make it a separate
  read-only channel and preserve `ReflectBarrier` invariants (restitution [0,0.6], friction, non-increasing energy).
- **Floor/splitter:** current `EvaluateFloor` is a 2-D proxy using mean suspension travel and pitch/roll, 25 mm clearance,
  CG vertical stop + drag (`FFloorConfig`). Step 2 should query actual ground height/normal at floor reference points
  (at least front-centre, rear-centre, side edges from pitch/roll, or 4 corners) against `FTourTiles`, compute
  penetration/force with existing stiffness/damper/max-force limits, and apply per-point forces (real pitch/roll moments
  and drag) in a separate contact set from tires. Keep floor out of tire load transfer; feed actual ride heights to aero.
- **Tile cache:** exclude or mark `Wall` geometry so barriers never generate tire normal load or act as kerb ramps.

### 5.6 Telemetry and proof obligations

Add/verify in the existing 203-column loop/force telemetry and automation suite (names for lead/design worker):
- **Sampling columns (per wheel):** sample count, supported fraction, max gap/effective spacing, sweep overlap (m),
  first-hit time in substep, contact normal `(nx,ny,nz)`, surface mix fractions, tile-query microseconds (min/avg/p99).
- **Load/lever-arm columns:** load-sum vs suspension-load error, contact-patch centre-of-pressure offset (m), geometric
  vs empirical pneumatic trail (m), geometric aligning torque (Nm), kerb impulse/peak load/peak force per hit, floor
  state/force/points.
- **Proof tests:** (1) 5 cm kerb phase sweep at 300/361.8 km/h: 100% hit, single-ray control ~42%/52% miss; (2) 2 cm kerb,
  10 cm sausage kerb, vertical step vs ramp; (3) partial-width kerb straddle -> load-weighted surface mix and roll
  moment; (4) inclined plane/banked corner matches `EvaluateSlope`; (5) kerb edge/two-wheeling nonzero pitch/roll/trail
  moment; (6) load-sum/finite invariants every substep; (7) determinism digests bit-identical across 30/60/120/240 Hz
  with equal inner ticks including new outputs; (8) contact-path benchmark within recorded Step 1 budget (record us,
  target not assumed); (9) editor tests, `Check.cmd`, straight-line calibration captures, AutoDrive lap within noise;
  (10) floor crest/kerb and barrier collision regression with CCD.

### 5.7 Open questions

1. Actual tire dimensions/construction: unloaded radius vs `FSpec::Radius`, section width, vertical stiffness `k_t`,
   pressure/temperature dependence. Step 1's R=0.35 m/k_t=220 kN/m are assumptions.
2. Does "Circuit" ProcMesh contain geometric kerbs/steps, or only 103 cm painted bands classified procedurally by
   `KerbAt`? If the latter, geometry queries cannot see kerb height without track/kerb-profile extension.
3. Swept segment immediately or start with 3 lateral x 7 longitudinal probes? Sweep has better continuity/edge crossings
   but needs segment-triangle math; grid is simpler and deterministic.
4. Per-sample relaxation states vs one state per wheel with per-sample load/surface forces? Memory/state-digest cost
   must be justified by slip/edge tests.
5. Load-distribution shape calibration to preserve current 0.045 m pseudo-trail/steering feel while producing physical
   geometric trail/moments.
6. Can `OnPreIntegrate_Internal`/`OnPostIntegrate_Internal` (per Chaos sub-step) integrate the body per inner tick later
   (Step 2/9), and what is the cost/timing change? Step 1 keeps averaged `OnPreSimulate` commit.
7. Multi-car performance: 20+ AI cars x 4 wheels with 3x7 probes or sweeps at 960 Hz inside budget? Measure cache/cells.
8. Wet/painted/gravel material data on real meshes and transition/hysteresis thresholds are undefined.

## 6. Source gaps and access limits

- **GT7:** contact algorithm, sampling, rates and surface classification not publicly disclosed [U]; evo original page
  returned no body and DiePresse only navigation, so quote basis is fetched AllKeyShop summary plus indexed quotes.
- **AC:** official per-wheel ray/point counts not published; CSP per-side ray API is third-party [C]; 333 Hz from Kunos
  forum thread as compiled in Step 1. **rFactor 2:** `.tgm`/QSA patch counts not published; thesis PDF HTTP 403
  (abstract/indexed contents only). **LMU:** internal tyre rate beyond official 400 Hz is community inference.
- **Codemasters/F1, RaceRoom pre-2026 contact, and all vendors' floor/barrier algorithms:** no credible public source found.
- **Paywalled/blocked references** (Pacejka, Milliken, Gillespie, Johnson, Adams/Tire HTML, FTire/SWIFT PDFs, several
  ScienceDirect topic pages) were verified only at bibliographic/indexed-excerpt level; claims are standard textbook/
  vendor statements labelled [S]/[T]. **Project inputs** (tire width, patch shape, vertical stiffness) are assumptions/
  open questions; no measured tire data exists in the repo to verify them.

## 7. References

### Mature simulators and engine documentation
- [I1] Dave Kaemmer (iRacing), "The Sticking Points in Modeling Tires", 24 May 2010, https://www.iracing.com/the-sticking-points-in-modeling-tires/ [P, fetched] — physically based tyre model, contact-patch stretching/sliding, curb-hit motivation, FEM offline for real-time.
- [I2] Dave Kaemmer (iRacing), "Physics Modeling: NTM V7 Info (plus more)", 2 Mar 2018, https://www.iracing.com/physics-modeling-ntm-v7-info-plus/ [P, fetched] — carcass determines patch location/size/pressure, patch moves/steers relative to rim, V7 belt dynamics/rolling drag.
- [S1] Studio 397, "Return of the development blog, point-based accelerations for TGM (QSA) analysis", 25 Dec 2017, https://www.studio-397.com/2017/12/6512/ [P, fetched] — localized patch accelerations, longer patch at speed/load, QSA/TGM point-based model.
- [S2] Studio 397, "Roadmap Update July 2019", 31 Jul 2019, https://www.studio-397.com/2019/07/roadmap-update-july-2019/ [P, fetched] — 400 Hz physics / 2400 Hz tyres; plugins on physics thread.
- [S3] D. Preiti, "Optimisation of the tyre model in rFactor2 environment for AVEHIL professional simulator", MSc thesis, Politecnico di Milano, 2018/19, https://hdl.handle.net/10589/153184 [S, abstract/indexed contents; PDF HTTP 403] — brush model, QSA contact area/pressure/force-point tests.
- [S4] rFactor 2 Steam store page, appdetails API fetched 2026-12-23, https://store.steampowered.com/app/365960/rFactor_2/ [P store text] — painted-line thickness affects grip; tyre model.
- [A1] AC Support (Kunos), "Assetto Corsa v1.7 and RED PACK available!", 14 Jul 2016, https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-v1-7-and-red-pack-available.34325/ [P, fetched] — v10 rewrite, pressure/temperature/radius changes, realigning-force fix.
- [A2] Aristotelis (Kunos), "ACC Blog - Assetto Corsa Competizione v1.8 dev blog", 24 Nov 2021, https://www.assettocorsa.net/forum/index.php?threads/assetto-corsa-competizione-v1-8-dev-blog.70216/ [P, fetched] — 400 Hz, 21->17 cm detection at 250 km/h, camber/kerb/two-wheel, bumpstops, tyre vibration.
- [A3] S. Casillo (Kunos), "Physics and FF frequency", AC forum, 31 Mar 2016, https://www.assettocorsa.net/forum/index.php?threads/physics-and-ff-frequency.31453/ [S via Step 1 S10] — 333 Hz physics, slow motion.
- [AC1] acc-extension-config wiki "Cars – Tyre Physics", https://raw.githubusercontent.com/wiki/ac-custom-shaders-patch/acc-extension-config/Cars-%E2%80%93-Tyre-Physics.md [C, fetched] — CSP extended raytracing (`LATERAL_RAYS`/`LONGITUDINAL_RAYS` per side, `MAX_RAY_ANGLE=60`, `DISABLE_RAY_DOUBLING`), AC 333 Hz reference; third-party not Kunos.
- [M1] Reiza, "Automobilista 2 V1.0.5.0 RELEASED!", 31 Oct 2020, https://store.steampowered.com/news/app/1066890/view/3884878205222220630 [P, Steam API] — SETA patch offset/deformation for mechanical trail; tyre split into many small patches/flat spots.
- [M2] Reiza, "Automobilista 2 V1.0.5.5 & Nurburgring Pack RELEASED!", 13 Nov 2020, https://store.steampowered.com/news/app/1066890/view/3872494575592329454 [P, Steam API] — SETA contact-patch offset coordinate conversion.
- [M3] Reiza, "Automobilista 2 V1.5 Physics Development Update", 25 Jul 2023, https://store.steampowered.com/news/app/1066890/view/5124584051988623248 [P, Steam API] — STM carcass network/flex control points, deflection/longitudinal/lateral/sidewall tuning, tread spectral analysis.
- [M4] Reiza, "Automobilista 2 April 2023 Development Update", 30 Apr 2023, https://store.steampowered.com/news/app/1066890/view/5133583642663332278 [P, Steam API] — SETA/old pMotor interaction and carcass spring-rate issue.
- [M5] Reiza, "Reiza September 2019 Development Update", 1 Oct 2019, https://forum.reizastudios.com/threads/reiza-september-2019-development-update.6837/ [S via Step 1 S12] — 720 Hz physics/controller rates.
- [G1] R. Messina (AllKeyShop), "Gran Turismo Creator Details Eight-Month Car Builds and Tire Physics", 24 Aug 2026, https://www.allkeyshop.com/blog/gran-turismo-creator-car-builds-tire-physics-news-r/ [S, fetched] — contact patch changes with heat/wear/state; graining; real-time difficulty.
- [G2] evo, "Gran Turismo creator Kazunori Yamauchi on the challenges of car game development", https://www.evo.co.uk/features/209047/gran-turismo-creator-kazunori-yamauchi-on-the-challenges-of-car-game-development [S, fetch returned no body] — original interview linked by [G1].
- [G3] DiePresse, "Gran-Turismo-Gründer Yamauchi über die Grenzen der Simulation", 23 Aug 2026, https://www.diepresse.com/20532647/gran-turismo-gruender-yamauchi-ueber-die-grenzen-der-simulation [S, fetch returned navigation only; indexed quote on contact-point changes].
- [G4] Gran Turismo official, "Car Physics Simulation Model and Assist Settings Changes Notice (Update 1.31)", 30 Mar 2023, https://www.gran-turismo.com/world/gt7/news/00_1462138.html [S via Step 1 S15] — no loop/contact algorithm disclosure.
- [B1] BeamNG Documentation, "Pressure Wheels" (0.40.2.0), https://docs.beamng.com/modding/vehicle/sections/wheels/ [P, fetched] — node/beam/triangle pressure wheel, per-node normal/friction, numRays default 10/vanilla 16, materials, load sensitivity, Stribeck, triangleCollision default false.
- [B2] BeamNG Documentation, "Fundamental Concepts", https://documentation.beamng.com/api/matlab-simulink/main/simulink/fundamentals.html [P, fetched] — fixed 0.5 ms / 2000 Hz physics steps.
- [R1] RaceRoom, "RaceRoom Historic Update 2026 is Out Now!", 21 Oct 2026, https://store.steampowered.com/news/app/211500/view/1847286114028791 [P, Steam API] — whole patch shape/movement against exact polygons, kerb edges/sausage kerbs, two-wheeling, 400 Hz fixed physics/FFB.
- [R2] RaceRoom, "Patch Notes - 21st October 2026", https://store.steampowered.com/news/app/211500/view/1847286114028790 [P, Steam API] — kerbs/steps/grass edges slow or push wheel; polygon contact wording.
- [R3] RaceRoom, "Big Force Feedback Update", 20 Oct 2026, https://store.steampowered.com/news/app/211500/view/1846651706694690 [P via Step 1 S19 and Steam API listing] — fixed 400 Hz guaranteed by multiple ticks per logic loop.
- [L1] Le Mans Ultimate Steam store description, appdetails API fetched 2026-12-23, https://store.steampowered.com/app/2399420/Le_Mans_Ultimate/ [P, fetched] — pMotor 2.5 from rFactor 2, "brush" tyre model/flat spots, 400 Hz physics directly to FFB.
- [L2] Le Mans Ultimate official "The Game" page, https://lemansultimate.com/the-game/ [P via Step 1 S20] and Le Mans Ultimate community forum FFB-rate measurement thread, http://community.lemansultimate.com/index.php?threads/i-measured-ffb-update-rate-using-various-methods.17507/ [C via Step 1 S21] — pMotor 2.5/brush/400 Hz official; ~2400 Hz internal tyre update is community inference only.
- [P1] "Seta Tire Model Described" (Slightly Mad Studios / Andrew Weber; reposted on Kunos forum 1 May 2017 quoting virtualr.net 2014), https://www.assettocorsa.net/forum/index.php?threads/project-cars-2.42706/page-24 [S, fetched repost] — FE carcass elements, finite-difference contact-patch grid, carcass-derived patch size/shape/pressure, forces transferred to carcass.
- [F1] J. Mäki (Gamereactor), "Expect a 'huge, generational leap' for next Forza Motorsport", 7 Jun 2021, https://www.gamereactor.eu/expect-a-huge-generational-leap-for-next-forza-motorsport/ [S, fetched] — quotes Chris Esaki (Forza Monthly May 2021): 1 point at ~60 Hz before, 8 points/tire at 360 Hz now.

### Vehicle-dynamics literature
- [T4] H. B. Pacejka (contrib. I. Besselink), *Tire and Vehicle Dynamics*, 3rd ed., Butterworth-Heinemann, 2012, ISBN 978-0-08-097016-5, DOI 10.1016/C2010-0-68548-8 [S, bibliographic record verified; full text not fetched] — brush, relaxation, SWIFT, effective rolling radius, pneumatic trail.
- [T15] W. F. Milliken, D. L. Milliken, *Race Car Vehicle Dynamics*, SAE R-146, 1995, ISBN 978-1-56091-526-3, https://www.sae.org/books/race-car-vehicle-dynamics-r-146 [S publisher record; full text not fetched].
- [T18] T. D. Gillespie, *Fundamentals of Vehicle Dynamics*, SAE R-114, 1992, DOI 10.4271/R-114, ISBN 978-0-7680-2333-6 [S search-verified].
- [T1] K. Guo, P. Chen, N. Xu, C. Yang, et al., "Tire Side Force Characteristics with the Coupling Effect of Vertical Load and Inflation Pressure", SAE Int. J. Veh. Dyn., Stab., NVH 3(1):19-30, 2019, https://doi.org/10.4271/10-03-01-0002 [S, metadata/abstract indexed].
- [T2] J. Gerthoffert thesis, HAL tel-02981763, https://theses.hal.science/tel-02981763 [S indexed excerpt; PDF not fetched] — Smiley (1958)/Dodge (1981) on load/inflation at constant deflection and contact-area dimensions; deflection relation.
- [T3] HAL thesis tel-00601774, https://theses.hal.science/tel-00601774/document [S indexed excerpt] — rectangular brush patch `a,b`; parabolic normal pressure `p0=3Fz/(4ab)`.
- [T5] ScienceDirect topic "Pneumatic Trail" (Pacejka chapter excerpt), https://www.sciencedirect.com/topics/engineering/pneumatic-trail [S indexed; direct fetch 403] — trail as moment/side-force ratio, shrinks with slip, elastic carcass `t ~ 0.5a` (Pacejka 1966).
- [T6] ScienceDirect topic "Motorcycle Tyre"/"Carcass Compliance" (Pacejka excerpt), https://www.sciencedirect.com/topics/engineering/carcass-compliance [S indexed; direct fetch 403] — brush-model pure side slip equations `Fy=2*c_py*a^2*alpha`, `Mz=-(2/3)*c_py*a^3*alpha` (zero-slip trail `a/3`), parabolic pressure and sliding-onset factor `lambda=1-theta*|tan(alpha)|`, trail shrinks with slip; MF-Swift 60-80 Hz/0.1-0.2 m/phase-leading network.
- [T7] K. L. Johnson, *Contact Mechanics*, Cambridge University Press, 1985, DOI 10.1017/CBO9781139171731 [S bibliographic record] — Cattaneo (1938)/Mindlin (1949) tangential partial slip.
- [T8] R. Azizian, PhD thesis, Polytechnique Montreal, 2012, https://publications.polymtl.ca/1027/1/2012_RezaAzizian.pdf [S indexed excerpt] — quotes Cattaneo 1938/Mindlin 1949/Johnson 1955 tangential stress distribution.
- [T9] Hexagon/MSC Adams Tire help, "Contact Methods" and "Force Calculations", https://documentation.hexagon.com/bundle/adams_help_2025.2/page/adams_tire/Contact_Methods.html and https://documentation-be.hexagon.com/bundle/adams_help_2026.1.1/page/adams_tire/Force_Calculations.html [S indexed; direct HTML/PDF HTTP 403] — four contact methods, One Point Follower default except FTire, forces at centre of tire-road contact patch; MF-Tyre/MF-Swift help excerpt (single-point slip, phase-leading trail, 2d short-wavelength contact method B=4).
- [T10] TNO Delft Tyre MF-Tyre/MF-Swift help PDF (Altair 2020.1), https://2020.help.altair.com/2020.1/hwdesktop/mv/topics/motionview/MFTyre-MFSwift_Help.pdf [S indexed] — single-point slip contact, phase-leading network, short-wavelength contact.
- [T11] J. J. M. van Oosten, H. B. Pacejka, "SWIFT-Tyre: an accurate tyre model for ride and handling studies also at higher frequencies and short road wavelengths", ADAMS User Conference 2000, http://www.mscsoftware.com/support/library/conf/adams/na/2000/13_TNO_swift_tyre_ride_handling.pdf [S indexed abstract; URL redirects, PDF not fetched] — rigid ring, 60 Hz belt, wavelengths >0.2 m, discrete obstacles, Magic Formula.
- [T12] ScienceDirect topic "Fiala Model" (indexed excerpt), https://www.sciencedirect.com/topics/engineering/fiala-model [S indexed; direct fetch 403] — FTire rigid rim + elastic belt/ring elements, 120 Hz, obstacles around half contact patch length; Gipser (1999).
- [T13] Pacejka, "Dynamic Tire Response to Short Road Unevennesses" (first-page indexed excerpt), https://www.sciencedirect.com/sdfe/pdf/download/eid/3-s2.0-B9780080970165000103/first-page-pdf [S indexed] — wavelengths <2-3x contact length need geometric filtering for single-point models; SWIFT enveloping filter and effective rolling radius variation.
- [T14] Adams/Tire Online Help, "Transient tire response" (`REL_LEN_LON`/`REL_LEN_LAT`, sample 0.3 m) as cited in Step 1 [N12] [S indexed; vendor page 403].
- [T16] ScienceDirect topics "Effective Rolling Radius"/"Loaded Radius" (Pacejka excerpts), https://www.sciencedirect.com/topics/engineering/loaded-radius [S indexed; direct fetch 403] — `V=Re*Omega`, `Rl<Re<R`, `Re=R-d0*[D*atan(B*d/d0)+E*d/d0]`.
- [T17] Y. Yang, J. Knowles, G. Mavros, "Bifurcation Analysis of Wheel Hop Considering the Influence of Tire Inflation Pressure and Vertical Load", ASME J. Comput. Nonlinear Dyn. 20(12):121002, 2025, DOI 10.1115/1.4069328, https://asmedigitalcollection.asme.org/computationalnonlinear/article-abstract/20/12/121002/1220011 [S abstract indexed] — wheel hop self-sustaining vibration; pressure/load affect onset.
- [FT1] M. Gipser, "FTire: a physically based application-oriented tyre model for use with detailed MBS and finite-element suspension models", Vehicle System Dynamics 43(1):76-91, 2005, DOI 10.1080/00423110500139940 [S, publisher page 403; metadata indexed].
- [FT2] M. Gipser, "FTire Software: Advances in Modelization and Data Supply", 2006, https://www.cosin.eu/wp-content/uploads/FTire_akron_2006.pdf [S indexed excerpts; PDF fetch unsupported] — belt geometry/contact processor, road models, contact-element placement, footprint bitmap fitting.

### UE 5.9 / Chaos engine sources (local inspection, UE 5.9.0 CL 61469031)
- [U1] `Engine\Source\Runtime\Engine\Classes\Components\PrimitiveComponent.h/.cpp`; `Engine\Plugins\Runtime\ProceduralMeshComponent\Source\ProceduralMeshComponent\Public\ProceduralMeshComponent.h` and `Private\ProceduralMeshComponent.cpp` — `SetUseCCD`, `LineTraceComponent`, `SweepComponent`, `FProcMeshSection::bEnableCollision`, `bUseComplexAsSimpleCollision` default true, `UpdateCollision`, experimental warning.
- [U2] `Engine\Source\Runtime\Experimental\Chaos\Public\Chaos\TriangleMesh.h`, `TriangleMeshImplicitObject.h`, `Private\Chaos\TriangleMeshImplicitObject.cpp`; `Engine\Plugins\Experimental\ChaosVehiclesPlugin\Source\ChaosVehicles\Private\ChaosWheeledVehicleMovementComponent.cpp` — triangle-mesh Raycast/OverlapGeom/SweepGeom/SweepGeomCCD; per-wheel Raycast/Spherecast, `bTraceComplex`, `p.Vehicle.BatchQueries`, `p.Vehicle.ShowRaycastMaterial`.
- [U3] `Engine\Source\Runtime\Experimental\Chaos\Public\Chaos\HeightField.h`, `Private\Chaos\HeightField.cpp` — heightfield Raycast/OverlapGeom/SweepGeom/SweepGeomCCD, `GetNormalAt`, `GetMaterialIndexAt`, `GetHeightAt`.
- [U4] `Engine\Source\Runtime\Experimental\Chaos\Private\Chaos\CCDUtilities.cpp`; `Runtime\PhysicsCore\Private\ChaosEngineInterface.cpp` (`SetCcdEnabled_AssumesLocked`); `Runtime\Engine\Private\PhysicsEngine\BodyInstance.cpp` (`bUseCCD` default false) — CCD CVars/solver application.
- [U5] `Engine\Source\Runtime\Experimental\Chaos\Public\Chaos\SimCallbackObject.h`, `SimCallbackInput.h` — `OnPreSimulate_Internal` not per sub-step; `OnPreIntegrate_Internal`/`OnPostIntegrate_Internal` per sub-step; input marshalling; pure/deterministic callback contract.
- [U6] Epic Developer Community, "Vehicle Debug Commands in Unreal Engine" (UE 5.9) and "Set Use CCD" Blueprint API, https://dev.epicgames.com/documentation/en-us/unreal-engine/vehicle-debug-commands-in-unreal-engine and https://dev.epicgames.com/documentation/en-us/unreal-engine/BlueprintAPI/Physics/SetUseCCD [S indexed] — corroborates source.
- [U7] Step 1 research refs [U1]-[U6] in `Docs/PhysicsProgram/Step01-Research-CaseStudies.md` — Physics Sub-Stepping, Project Settings, Async Physics Tick and `TSimCallbackObject` notes [S/P via Step 1].

### UnrealTour project sources inspected (no modifications)
- [PR1] `Source/UnrealTour/Vehicle/Physics/TourContactSim.cpp/.h` — `FTourTiles` immutable triangle cache (5 m cells, point `Sample`, `Classify` 0/2/3), callback registration, substep policy.
- [PR2] `Source/UnrealTour/Vehicle/Physics/TourContact.h` — `SolveClassified` midpoint probe, `FForceLedger`, world-up normal, floor proxy, kerb rumble, aligning telemetry.
- [PR3] `Source/UnrealTour/Vehicle/TourSuspension.h` — legacy `FWheelStep::Integrate` swept ray slices/`SampleWheel`; `Source/UnrealTour/Track/TourTrack.cpp` — `TraceGround` line trace/normal-Z filter.
- [PR4] `Source/UnrealTour/Vehicle/Physics/TourSurface.h/.cpp` — seven surface classes/material table, slope, kerb rumble, floor, barrier helpers.
- [PR5] `Source/UnrealTour/Vehicle/Physics/TourTire.h/.cpp`, `UltraDrive.h`, `TourPhysicsCore.h/.cpp` — `FContact`, `PneumaticTrailM=.045`, `SurfaceKind`, `FSpec::Radius=.350`, `PlanSubsteps` 1/960 policy.
- [PR6] `Source/UnrealTour/TourMode.cpp` — simulated `UBoxComponent` chassis, `Chassis->SetUseCCD(true)`, body setup.
- [PR7] `Docs/PhysicsProgram/Step01-NumericsStudy.md`, `Step01-Research-CaseStudies.md`, `Step01-PhysicsLoop.md` — Step 1 tunneling/probe tables, rates, loop design and evidence baseline.
