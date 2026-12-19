# UnrealTour | The first convincing lap

**Vehicle dynamics design review and implementation plan · Windows · UE 5.9 · Xbox controller**

Prepared against Git revision `58fbe6f`. This is a proposal for the next driving model. The statements about current behavior come from reading the checked-in code. Calculations below are examples with declared assumptions. All targets, budgets and tuning values are provisional. The current automated checks exercise only the prototype. Chapter 21 lists the work needed to measure the proposed model.

## Decision in one page

Keep Chaos responsible for the rigid car, its motion through space, collisions and constraints. Give one C++ simulation ownership of the four wheel speeds, the load and slip at each patch, suspension support, power and brake torques, and the controller aids. Evaluate that simulation at the physics cadence. Start the comparison at **120 physics steps per second** with a 240 Hz reference and smaller internal wheel steps when required. Reserve the game thread for sampling controls, displaying the result and managing sessions. Leave lighting, further model work and new player-facing tuning menus outside this decision.

**First priority is the connection between wheel rotation and the road.** Right now the program imagines a drive force and draws a wheel that rotates according to the speed of the ground. You can slide sideways. You cannot meaningfully spin up a driven wheel, lock a wheel with the brake, feel that locked wheel regain rotation or regulate it with a genuine slip controller. Adding stronger grip to that model would still leave the right trigger disconnected from those events.

The car should give you three distinct answers to the same right-hand bend. At restrained entry speed it should take the line with a small stick movement. With too much entry speed it should push toward the outside, then tighten its line as you unwind the steering and reduce speed. With a controlled entry followed by more power, the rear should begin to rotate. You should be able to catch that rotation through a small steering correction and a partial trigger release. If you keep demanding full power on a saturated rear axle with the aids reduced, a spin should remain possible.

The most important comparison is how broad the useful range of those inputs feels. A car that turns exactly once when the stick passes a particular point, or always spins in the same two frames after a trigger threshold, fails even if its fastest lap is perfect. A car that cannot make a mistake after a deliberately bad entry also fails. The target is an approachable, repeatable time-trial car with enough warning to learn from a missed corner.

**What would earn approval.** We should be able to replay a powered exit, show which tire first lost reserve, explain the resulting rotation, and demonstrate how two different corrections change the outcome. The same recorded physics commands should give comparable trajectories when the renderer runs at different frame rates. A change to a spring or tire parameter should produce a numerical diagnosis before anyone opens a game window. Finally a player should be able to identify the effect from the controller and chase camera without watching engineering graphs.

### How to read this report

| Question | Chapters |
| --- | --- |
| Why does the current car feel wrong? | 1–2 |
| What runs in Unreal and how often? | 3–4 |
| How does the wheel know what it is driving on? | 5–6 |
| How do grip, wheelspin and sliding work? | 7–10 |
| How are power, brakes and air forces applied? | 11–13 |
| What should the controller and assists do? | 14–15 |
| How do we test it without repeated manual drives? | 16–19 |
| How do we switch models and schedule the work? | 20–21 |

## 1. Work backward from what the driver should feel

### 1.1 The reference corner

Use a right turn with a marked braking point, a late apex and a straight exit. For development keep a repeatable flat test fixture even as the main environment becomes more interesting. A 70 m constant-radius arc and a 100 m circle give two predictable reference cases. A straight at least 400 m long allows acceleration, braking and a runoff area. The public track can instead include variable radii, crests and visual landmarks. A single lap time around that larger track will mix many effects and make a poor first diagnostic.

Imagine entering the 70 m bend at 90 km/h. At 25 m/s the simple lateral acceleration estimate is `v²/R = 8.93 m/s²`, about 0.91 g. At 105 km/h on the identical line it is 12.15 m/s², about 1.24 g. Those fifteen kilometres per hour raise the demand by about 36%. The driver needs a warning that the second entry leaves much less grip for residual braking. A steering map that turns down road-wheel angle automatically until both speeds trace the same line would obscure that lesson.

At 90 km/h a small brake release near turn-in should free some of the front contact's capacity to turn. It will also begin to unload the front as the body settles. These effects can oppose one another. The answer depends on how much pressure remains and which axle is near saturation. A blanket instruction to add front grip whenever the brake is pressed would erase the very distinction we want the player to learn.

In the second half of the bend, the right trigger should buy acceleration while consuming some rear cornering capacity. A gentle squeeze may stabilize the car as load moves rearward. A much larger squeeze can exceed available grip, spin up the driven wheels and increase rotation. A good configuration makes the region between those behaviors broad enough to explore on the Xbox trigger.

### 1.2 Preserve the difference between understeer and oversteer

Understeer in this context means the car needs more steer for a given radius as lateral demand rises, or reaches a front limit and runs wider. Oversteer refers to the opposite balance and, in a severe transient, a rear loss of lateral support that permits rapid rotation. Neither is adequately identified by one number. A large yaw rate may be correct in a hairpin. An appreciable body sideslip may be completely stable in a controlled slide.

For a push at the front, inspect steering angle, actual curvature, front versus rear slip, axle lateral force, residual brake demand and where the driver's line went. For an exit slide, inspect rear spin, left-to-right torque distribution, rear lateral force, body slip and yaw acceleration. Before changing any coefficient, identify the first quantity to depart from its ordinary range. If the wheel speeds jump before the body moves, check torque and integration. If the vertical load vanishes first, check road sampling and suspension. If the driver's requested steering reverses while delivered steering still points into the bend, check input filtering.

### 1.3 A simple default setup

Choose one coherent dry configuration and keep it under version control. The player asked for a game without mechanical tuning chores. Engineering will need extensive tuning access, ideally in data files and an internal inspector. The driving experience should start immediately with predictable automatic shifting, anti-lock braking, restrained traction control and a modest steering aid. A separate development switch should reveal the unaided behavior for alignment, skidpad and stability tests.

Avoid trying to infer another title's proprietary settings. Use the reference games to discuss the character of the experience. Ask whether the driver can place the car, sense a slide in time, choose how much risk to take and understand why an extra tenth was lost. Those questions remain meaningful when the track, controller and car are original.

## 2. Forensic review of the first prototype

### 2.1 What already works in our favor

The baseline has a rigid chassis with contact-point forces, independent contact queries at four locations and a visible wheel pose API. Its mass is set to 1,300 kg. Front hard points are 1.40 m ahead of the assumed centre of mass, rear points 1.30 m behind, and both sides lie 0.82 m off centre. Nominal radius is 0.34 m. These give us a useful reference car with 2.70 m wheelbase and 1.64 m track. Confirm the true Chaos mass frame and the latest model's wheel centres before accepting the coordinates as final.

`Source/UnrealTour/TourDrive.h` already reduces effective friction as normal load rises, caps the vector sum of the two tangential force components and returns zero traction without support. The initial code therefore contains a meaningful idea of shared capacity. Preserve tests for those invariants even when replacing the equations.

`Source/UnrealTour/TourMode.cpp` adds force at a contact position. This lets the chassis rotate under braking and acceleration. It avoids having to prescribe a decorative pitch angle. Keep the physical principle, then make the location, normal and magnitude defensible on banked roads. We should also preserve the ability to run a scripted drive without a screen and the separation between wheel graphics and the moving chassis.

### 2.2 Why the current throttle is difficult to tune

For each rear tire the prototype requests approximately `pedal × min(4400, 175000/max(1, |u|))` newtons, where `u` is the longitudinal speed in m/s. Below 39.8 m/s, about 143 km/h, full throttle requests 4,400 N per driven tire. With no other forces the two rear tires would accelerate 1,300 kg at about 6.77 m/s². The initial launch and a 130 km/h corner exit draw on nearly the same requested force at equal pedal position. There is no selected gear, shift interruption or available engine torque curve to distinguish them.

At the nominal static rear load, approximately 3,306 N per side at 9.81 m/s², the present dry model allows roughly 4,417 N of vector force. Thus the demand is very close to static capacity even before a meaningful cornering request. Under acceleration the load changes, and lateral force competes for the same capacity. The exact result depends on chassis motion. The problem is what happens to excess drive demand. The vector is scaled back, then wheel rotation advances from `u / 0.34`. There is no physical state where excess torque can speed up the wheel. Consequently a controller rumble triggered by graphical wheelspin would have no reliable event to report.

The current brake calculation subtracts a velocity-scaled force from the request. Near zero speed that term fades and the drive term can still be positive. Holding both pedals can therefore behave strangely at launch. The mechanical version must allow a stationary brake to react against applied torque up to its capacity, then slip when that capacity is exceeded.

### 2.3 Lateral behavior has a built-in low-speed compromise

The current effective slip angle uses `atan2(v_side, max(9, |u|))`. At a forward speed of 3 m/s with sideways velocity 0.30 m/s the estimate is about 1.91°. Using the rolling velocity directly gives about 5.71°. The floor makes the car less sensitive when moving slowly. That can help stability but also changes cornering behavior at speeds all the way up to roughly 32 km/h.

The cubic curve reaches a plateau at `|angle| = 1/8 rad`, about 7.16°. At 3° it already requests around 80% of the nominal lateral capacity. Beyond the plateau a larger angle alone cannot produce a gradual decline toward sliding friction. The combined vector cap does reduce lateral force under throttle, but that reduction follows the requested force directly. There is little control over how quickly the contact builds or releases elastic distortion. This motivates independent treatment of low speed, rolling response and the post-peak region.

### 2.4 The road is effectively one global switch

At the baseline revision the centre position and the circle radius determine one `OnRoad` flag for all wheels. Crossing an edge can change the nominal coefficient from 1.34 to 0.61 at the same instant on all four corners. A car with two tires on grass should develop a left-to-right imbalance, especially while braking. The current model cannot represent this case. An arbitrary circuit also breaks the geometric assumption even on clean asphalt.

The ray runs down world Z. Longitudinal and lateral directions are constructed in the horizontal plane. Vertical force points upward regardless of the hit normal. These choices were defensible on an analytic plane. At a bank or hill they can generate tangential forces in the wrong plane and make a bump look like a change in available grip. Contact location, surface identity, race validity and timing need separate definitions.

### 2.5 Substepping does not by itself resample our tires

The pawn computes loads and contact forces in its regular pre-physics tick. `Config/DefaultEngine.ini` enables substepping with a maximum step near 1/120 s and up to eight divisions. Unreal can carry the applied force through smaller steps, but that does not call this pawn's tire function again at every new contact velocity. [Epic's substepping explanation](https://dev.epicgames.com/documentation/unreal-engine/physics-substepping-in-unreal-engine?lang=en-US) describes how it maintains a frame's force during smaller physics intervals. A 30 FPS rendering run can therefore evaluate a rapidly changing tire much less frequently than a 120 FPS run. This can also change the apparent damping of a stiff suspension.

Two other issues deserve attention. The camera update and force calculation share the same tick, and the code returns early when a controller or visual body is unavailable. A temporarily missing model should have no effect on tire support. Finally, the present smoke check confirms a minimum X displacement, four final contacts, approximate height and low final speed. A car that skidded off course and came to a stop against a wall could satisfy parts of this check. Keep it for startup coverage and add causal tests of the drive itself.

## 3. One authority for motion, one authority for contact forces

### 3.1 Ownership and boundaries

The project currently uses a physics box and custom wheel forces. Retain that hybrid arrangement. Adding the stock Chaos Wheeled Vehicle movement component on top of these forces would risk applying another set of suspension or tire forces. Decide ownership in one place and validate at initialization that no second wheel solver is active. The chassis retains normal Chaos behavior for barrier contact, impact response, rotation, gravity and integration of forces. Our driving module calculates the physical inputs that enter that solver.

A practical split follows. Names here describe proposed code rather than files already present.

| Component | Owns | Must be independently verifiable |
| --- | --- | --- |
| `VehicleSpec` | Immutable geometry, masses, wheel rates, tables, assist profiles and limits | Units, table ordering, permitted ranges and version |
| `DriverCommand` | Sample sequence, sample time, steering, pedals, buttons, assist preset and reset request | Input replay, ordering, dead zones and loss of device |
| `BodySample` | Mass-frame pose, velocity, angular velocity, mass and inertia at step start | Coordinate conversions and point velocity |
| `RoadQuery` | Surface identity, local basis, geometry and relative velocity at each support | Synthetic planes, banks, edges, crests and seams |
| `CornerState` | Wheel spin, suspension history, transient slip, contact state and brake pressure | Free wheel, locked wheel, lift-off and recontact |
| `PowertrainState` | Engine angular speed, shift phase, clutch state, final drive and differential | No energy gain from coupling or gear changes |
| `AssistState` | Controller shaping, ABS pressure state, traction and optional yaw support | Unassisted equality, limits and release |
| `StepResult` | World-space forces and moments at declared application points, graphics state, telemetry | Momentum, unit conversions, finite values and signs |
| `ChaosAdapter` | Safe transfer between the solver and the portable model | Callback cadence, registration, lifetime and actual response |

Put the mathematical parts in a small C++ library with explicit dependency direction. It should compile in a simple command-line test target and inside the Unreal runtime module. Give it ordinary value types, fixed-size arrays and a narrow vector API. Avoid dependence on actors, scene queries, rendering assets or engine time. A test should be able to pass four samples of an imaginary road and receive physical outputs without loading Unreal. The same force code must run in the shipping vehicle. Parallel formulas in a test-only script are useful as independent references, but they cannot prove that the production function ran correctly.

### 3.2 Coordinates and units form a public contract

Use metres, seconds, kilograms, radians, newtons, newton metres and watts within the dynamics library. Convert at the Chaos boundary and again at presentation. Suffix any variable that crosses the boundary with its actual unit. Never infer whether a value is angular velocity in degrees from its approximate size.

At rest take local X forward, Y right and Z up. Use the following scalar sign conventions in telemetry. A positive steering angle turns the front wheels to the right. Positive yaw rotates the vehicle's forward direction toward its right. Forward wheel rotation means the tire tread at the bottom moves backward relative to the hub. Positive longitudinal slip occurs when the tread speed associated with forward spin exceeds forward road speed. Positive lateral slip velocity means the hub moves toward wheel right, so the tire pushes toward wheel left.

Do a basis test in the actual engine. Provide a known positive yaw motion and record both the local angular velocity and the velocity of a point ahead of the mass centre. Verify the point moves toward vehicle right. Then rotate the car 90° in world space and repeat. This catches a surprisingly costly class of bugs involving rotator conventions, handedness and transformations. Keep the pure mathematical cross-product convention explicit, especially where angular velocity crosses the adapter. Use a transformed direction for a normal and a transformed position for a contact point.

| Check | Expected value under the standard centimetre-based rigid-body interface |
| --- | --- |
| 100 km/h road speed | 27.7778 m/s internally and about 2,777.78 cm/s at the boundary |
| 4,000 N force | 400,000 kg·cm/s² passed to a native force interface expecting centimetre units |
| 500 N·m torque | 5,000,000 kg·cm²/s² if using the corresponding native torque interface |
| 0.34 m wheel radius | 34 cm in the mesh |
| 2,000 kg·m² yaw inertia | 20,000,000 kg·cm² when converted to a centimetre inertia representation |
| 90 degrees per second | π/2 rad/s inside calculations |

Some interfaces take impulses, some take force and some expose changes of velocity directly. Verify the actual method before applying a factor from this table. A force submitted as a force should enter the solver once per interval without multiplying by time. If using an impulse interface, accumulate the integral of force over the step and submit the impulse once. Applying both is a doubling error. Unit-test with 1,300 N acting through the centre of a 1,300 kg test body for one second, with all other forces and damping disabled. The projected speed increase should approach 1 m/s. Move that line of action laterally by a metre and check for the corresponding 1,300 N·m yaw moment with the correct sign.

### 3.3 Step data and the order of operations

Use a single function with explicit inputs, a small persistent state and a complete output. A step is easier to inspect when its phases follow physical causality. The following sketch describes data flow.

```text
step specification, previous state, commands, body, four contacts, h
    validate finite inputs, configuration version and reset epoch
    update driver requests and derive rack angle
    resolve independent road frames and vertical support
    compute simultaneous left and right anti-roll contributions
    read previous wheel speeds and estimate current axle demand
    resolve gear, clutch, engine torque and limited-slip coupling
    update brake pressures and bounded traction assistance
    solve wheel rotation against combined contact forces over h
    assemble forces, application positions and aerodynamic loads
    predict alert flags and collect output for this sequence
    publish next state and result
```

When terms are coupled, give them a defined solution instead of relying on the order of a loop. Compute both sides of an axle from the same starting pair of states before applying a coupling torque. Compute all spring forces before deciding how much anti-roll support can transfer. Treat assist corrections based on the previous sample as such and account for that one-step delay. If a second pass is used inside the interval, state exactly which quantities are being recomputed and whether they advance time.

Store a reset epoch with each command and output. A teleport must clear previous tire distortion, suspension velocity history, wheel angular speeds, gear-change phase, feedback integrators and pending camera impulses. An earlier physics snapshot arriving after reset must be ignored. Session best and selected driver settings can survive a reset, while current lap validity and partial checkpoint progress should clear.

### 3.4 Choosing a mass representation

Use a single rigid sprung assembly with four massless vertical contacts and rotational wheel inertia for the first iteration. Its total translating mass includes the wheels. Wheel angular inertia is a distinct energy store that makes rotation cost torque. This approximation does not resolve wheel hop or unsprung vertical acceleration. Restrict bump and kerb claims accordingly. A physically detailed second stage could split out four unsprung masses if measurements show that contact over pavement features is the limiting problem.

A uniform box with the current dimensions of roughly 4.36 × 1.92 × 0.66 m and a mass of 1,300 kg would have an ideal uniform-box yaw inertia of approximately `m(length² + width²)/12 ≈ 2459 kg·m²`. This is a sanity estimate, not a measurement of either the actual game body or a GT car. Log the inertia returned by the solver after mass override and shape creation. Rotational response depends on the distribution of mass. Changing a decorative spoiler must not silently change the centre of gravity. Decouple collision proxies from visual geometry and recheck the actual inertia tensor when the proxy changes.

## 4. Time, execution and the Chaos boundary

### 4.1 Fixed stepping must be observable

Use 1/120 s as the candidate vehicle interval. Verify it by logging every internal callback's actual duration, solver time, sequence number, number of wheel evaluations and render frame ID. At a constant 60 FPS render cadence the long-term average should be about two vehicle evaluations per displayed frame. At 30 FPS it should be about four. Individual frames can differ because presentation and physics scheduling are asynchronous. A histogram of durations is stronger evidence than a project setting.

The installed 5.9 source declares `bTickPhysicsAsync` and `AsyncFixedTimeStepSize` in `Engine/Source/Runtime/Engine/Classes/PhysicsEngine/PhysicsSettings.h`. It marks the async path experimental. The local `Runtime/Experimental/Chaos/Public/Chaos/SimCallbackObject.h` exposes pre-simulation work, internal solver timing and producer/consumer data access. Review [Epic's callback interface](https://dev.epicgames.com/documentation/unreal-engine/API/Runtime/Chaos/ISimCallbackObject) with those exact installed headers before committing to a particular callback specialization.

The preferred experiment is a registered solver callback for the vehicle, fixed asynchronous physics enabled in a test configuration and an immutable input stream. First run it with a body on a flat surface and a constant known force. Ensure there is exactly one submission per step. Compare measured momentum to the force integral. Then add road contact, followed by steering and the drivetrain. If the callback timing or state lifetime cannot be made reliable on this installed version, retain a synchronous reference test and evaluate a supported physics tick hook with the same signatures. Do not silently substitute game tick frequency and label the result 120 Hz.

### 4.2 Thread responsibilities

The game thread samples input events, compiles a vehicle spec, spawns or removes the body and manages user sessions. It hands the physics side small immutable messages carrying an increasing sequence, a time stamp and the current epoch. The physics side owns the mutable simulation state, reads the solver's current transform and velocities and applies results through the legal internal interface. The render side consumes published poses and contact values. It may interpolate two snapshots for visual smoothness. It cannot modify the next tire result.

A callback must not chase arbitrary pointers to the pawn, player controller, visual mesh or HUD. Bind to a validated physics handle through the engine's supported lifetime mechanism. Establish a safe teardown path before accepting a session that can destroy or replace the pawn. Repeatedly launch, return to grid, reload the track and stop a session while callbacks are active. Any late output referencing an earlier generation is discarded. Test running 100 reset cycles without increasing the count of registered callbacks.

The first fixed-rate experiment should use an analytic, immutable surface description. A world trace known to work on the game thread should not be assumed safe in a solver callback. For the circuit, consider a prepared collision ribbon with a spatial search index published when the track loads. Static geometry can be queried as pure data. For moving objects or more complex collision, use a supported physics-query interface verified on the installed build. Keep barrier interaction with Chaos. Compare ribbon height against actual surface collision in editor validation before driving.

### 4.3 Input age and overload handling

At 120 Hz a physics step lasts 8.33 ms. A controller sampled once per 60 FPS game frame can only provide about one new sample every 16.67 ms. A higher physical cadence allows finer force calculation between samples. It cannot reconstruct a button press that the input layer never received. Queue timestamped button edges so a press and release within one frame can be delivered once. Treat analog samples as a history. For interactive play hold the most recent eligible sample, then apply rate limits using the physics interval. In recorded replay use the identical selection rule.

Track the age of the command at each step and the interval from a command reaching the game to the first eligible tire response. Also record the time from that response to display submission. These numbers help separate a slow stick filter from a delayed physics queue or a long rendering frame. They do not include unmeasured controller radio or display hardware delay. Where actual end-to-end delay matters, validate with independent physical observation.

Start a stress scenario with 60 FPS render pacing, inject one 100 ms stall and one 250 ms stall, then check queue length, lost edges, stale commands and maximum force. In 100 ms a nominal 120 Hz solver would normally take twelve steps. Eight steps cover about 66.7 ms, showing why a capped catch-up strategy needs a policy. Use the engine's scheduling semantics and monitor them before adding any custom backlog. Never advance a second virtual chassis inside a catch-up loop while Chaos advances only once.

If physics time has genuinely been lost, flag the session's timing integrity. Do not save a personal best earned while simulation time was dropped. When input is stale because focus was lost or a gamepad disconnected, stop applying sticky throttle, reduce steering safely toward neutral and offer pause or controlled deceleration. A held brake should have an explicit policy. Test recovery with a trigger physically pressed at reconnection so the car cannot lurch before control is deliberately resumed.

### 4.4 Error and performance budget

For the first measurement reserve a provisional 0.5 ms at the 99th percentile per vehicle step for our own code and road queries on this PC. This is a design budget subject to profiling. At 120 steps per second that represents at most about 60 ms of CPU time per second if every step took the entire budget. Measure solver, rendering and telemetry overhead separately. A high frame rate in an empty scene says little about collision query cost on a finished circuit.

Compare 60, 120 and 240 Hz physics using the same time-stamped input tape, solver settings where possible and traffic-free fixtures. Retain 120 Hz if trajectories converge enough for the predeclared tolerances and the controller feels responsive. Increase the rate only after locating the error. If most disagreement comes from stiff wheel rotation near rest, a local implicit wheel solver can be cheaper and more accurate than doubling all Chaos work. If the discrepancy appears only over sharp road changes, improve surface sampling first.

## 5. The road as four independent contacts

### 5.1 Separate physical support, material and lap validity

At the reviewed revision, `ATourTrack` supplies a 100 m radius, 7.5 m half-width and a flat collision box extending 160 m either side of the origin. Use that layout as the first road provider. At each supported contact compute the absolute difference between its horizontal radius and 100 m. Classify it as asphalt below 7.5 m and grass otherwise. Leave `FLap` on the existing centre test for this comparison. A future noncircular course can replace the provider with the strips in §5.2 and use route progress for timing. Record both route and surface revisions in replays.

A tire needs more information than distance from the nearest centreline. Return a validity flag, the location of support, the local surface normal, height or suspension travel, a surface ID, grip profile, rolling resistance and a continuity ID for contact history. Support for a moving surface would also require local ground velocity. The dry racing circuit can assume zero ground velocity in its first version.

Separate three questions in code and telemetry.

1. **Is the wheel supported?** The answer controls spring compression, normal force and the ability to transmit traction.
2. **What is it touching?** The answer selects friction, roughness and resistance. A painted strip on legal pavement and a concrete runoff area may have similar support and different grip.
3. **Is the lap legal?** Timing rules decide the consequence of leaving the permitted area. A rule violation should not secretly alter physical traction.

A legal kerb can be bumpy. An illegal paved shortcut can be smooth. These are useful regression fixtures because they expose mistaken coupling between race logic and the tire interface.

### 5.2 Contact search at track scale

Treat the route as a sequence of indexed strips with coherent distance along the lap. Use the previous patch's strip as the first candidate, test its neighbors, and fall back to a broader spatial lookup when the vehicle jumps, resets or leaves the usual corridor. Avoid searching the complete course once per wheel per solver step. Four tires at 120 Hz already produce 480 centre queries each second, before any shoulder samples.

At a close hairpin an adjacent section can be geometrically nearer than the section the tires are driving on. Select among candidates using lateral extent, height, orientation and continuity. A plane below a bridge must not take support away from the road on the bridge. Never bind a wheel to a surface beyond its droop reach to preserve continuity. A teleport or large jump should clear the cached segment. Keep the geometric collision decision separate from which checkpoint the session expects next.

Every sampled segment should have finite tangents, a stable upward normal and consistent edge orientation. During track import or generation, check for zero-length segments, discontinuous widths, inverted winding, coincident road surfaces and missing material assignments. Draw both the selected contact and the fallback candidate in the developer view. When a tire abruptly loses load near a seam, identify which triangle or strip was selected on both sides.

A useful geometry acceptance test drives an analytic flat route across every segment join with constant speed and no suspension motion. The height change attributable to a join should be below the declared surface tolerance, provisionally 1 mm. At the present wheel rate a 1 mm change contributes about 51 N of elastic support error. If interpreted as a real compression in one 120 Hz step it also corresponds to 0.12 m/s, potentially another 528 N with the old damping. That calculation explains why tiny visual seams can have very visible handling consequences.

### 5.3 Build a contact frame with a defined sign

Let `n` be the unit road normal pointing away from the supporting surface. Rotate the wheel's forward guide by the rack angle around its steering axis, then remove the component normal to the road. Normalize the result to form `t`. Compute the rightward lateral direction `s` from the cross product of `n` and `t`, validating its sign against the vehicle-right vector on a flat surface. Reject degenerate projections, such as pointing almost vertically onto a wall. An impact against a guardrail belongs to the chassis collision solver.

Use the rigid body's velocity at the effective contact position. In mathematical vectors this is `v_com + ω × (p − p_com)`. Subtract the ground velocity before projecting onto `t` and `s`. This accounts for differences between front and rear velocities during yaw. Do not separately add another yaw correction if the engine already returned velocity at that point. Account for modeled upright motion in a more detailed version if it becomes significant. A massless contact approximation should state exactly which part of the upright velocity it neglects.

On a 10° bank a 4,000 N normal has a horizontal component of magnitude about 695 N. A purely vertical approximation loses that component. A similar problem occurs on a ramp when forward tire force is held in world XY. Check that `dot(t,n)` and `dot(s,n)` remain near zero and that friction does no work along the local normal. A coasting car on an incline should respond to gravity without an invented extra downhill acceleration from the tire model.

### 5.4 Contact footprint and kerbs

Begin with a single support query per tire on clean asphalt and a well-defined effective rolling radius. Include a mode with two shoulder samples and a centre sample near material boundaries. This gives a limited footprint without claiming a deformable tire. Weight the centre more heavily to start, for example 50% centre and 25% each shoulder. Weight only valid supporting patches in a manner consistent with support. A shoulder hanging above a ditch must not increase grip by inheriting a full normal load for free.

For a tire that straddles paint and asphalt, blend the local surface coefficients using the chosen pressure weights. Apply one tire load and calculate one resulting force. If one side encounters a raised kerb, fit a local support plane or use an envelope based on the wheel radius and the reachable surface. A simple average of a high kerb and empty space can create a fictitious ramp. Select the simplest method that passes a recorded slow crossing and a faster crossing at an angle. [Project Chrono's tire model overview](https://api.projectchrono.org/wheeled_tire.html) is useful background on contact approximations and the distinction between steady handling and obstacle response.

Keep a physical kerb profile independent of decorative bevels. A shallow profile can be sampled analytically at a higher cadence than thin mesh strips. At 50 m/s the car moves roughly 0.417 m per 120 Hz step. A 0.20 m isolated raised feature may be missed entirely. Resolve such features using a swept footprint or a smooth physical envelope and test multiple starting phases. Increasing visual polygon count alone does not cure spatial aliasing.

### 5.5 Surface-specific behavior

Start from dry asphalt with normalized surface factor 1.00. Express other surfaces as multipliers of the reference coefficient. For exploration only, try dry painted kerb near 0.90–1.00, paved runoff near 0.85–1.00 and firm grass near 0.45–0.65. These are hypotheses for a fictional track. Actual friction varies with material, moisture and construction. A color on the ground is insufficient evidence about the friction coefficient. The design should allow one track material ID to select a different table later without rewriting the tire solver.

Grass should also offer a distinct resistance to rolling or sliding. Add this as a dissipative force or torque with a recorded energy cost. Avoid a one-frame speed multiplier on entering the grass. The right wheels leaving asphalt under power should make the right rear more likely to spin and change the differential's behavior. Under hard braking the larger left braking force on the asphalt should generate a yaw moment toward that side. Reverse the surface labels and verify the yaw sign reverses.

## 6. Suspension, pitch, roll and load transfer

### 6.1 Establish a static equilibrium before attempting handling

The current `TourCoachwork::Hub` positions match the four suspension origins in X and Y. Their Z offset is −16 cm. With 34 cm radius the tread reaches the ground when the chassis origin is 50 cm high. Keep that relationship in the neutral pose test and measure the actual centre of mass separately. For a 1,300 kg mass, gravity 9.81 m/s², front distance 1.40 m and rear distance 1.30 m, the total weight is 12,753 N. On level ground without aero the front axle carries `12753 × 1.30 / 2.70 ≈ 6140 N` and the rear approximately 6,613 N. Each front wheel carries roughly 3,070 N and each rear about 3,306 N. With actual engine gravity near 9.80 m/s² these numbers shift slightly. Read the actual gravity and recalculate the preload for tests.

Use a reference ride height and model displacement from that height. Positive compression means reduced wheel-to-body distance. Define the elastic reaction as static preload plus wheel rate multiplied by compression. Alternatively use a spring free length chosen to produce the correct load at the design height. Pick one convention. Adding preload on top of the entire free-length compression would support the car twice.

When a tire leaves the ground, its support must be zero even if a visual wheel is at its travel limit. On contact the tire can push the chassis. A massless wheel model cannot pull it down toward the road. If unloading and damping would produce a negative normal force, project it to zero and make the transition visible in diagnostics. If the clamping occurs repeatedly during steady driving, inspect contact continuity and damper sign before increasing grip.

### 6.2 Start with wheel rates, then decide if linkage detail matters

The baseline elastic term of 510 N per centimetre corresponds to 51,000 N/m at the wheel. The idealized quarter-car frequency for a supported mass of 325 kg is `sqrt(51000/325)/(2π) ≈ 1.99 Hz`. The implied static compression from a free spring would be about 62.5 mm. With the present coefficient of 4,400 N·s/m the corresponding ideal damping ratio is `4400/(2 sqrt(51000 × 325)) ≈ 0.54`. Those are useful scales when debugging, even though actual chassis modes are coupled.

A compact way to set separate axle rates is to choose a target ride frequency and infer the wheel rate from `k = m_corner (2π f)²`. For 313 kg supported at one front corner and 2.05 Hz, the result is about 51.9 kN/m. For 337 kg and 2.10 Hz at the rear the result is 58.7 kN/m. Start near these values only after verifying the active mass model. A later model with unsprung masses must recalculate the supported sprung mass. See [OptimumG's spring and damper design note](https://optimumg.com/wp-content/uploads/2020/01/SpringsDampers_Tech_Tip_1.pdf) for the connection between ride frequency, mass and spring selection.

If a model uses a physical coil spring operating through a rocker, label the ratio explicitly. With a spring that compresses 0.8 m for every metre of wheel travel, the ideal wheel rate is the spring rate multiplied by 0.8². A 52 kN/m wheel rate therefore requires approximately 81.25 kN/m at the spring. Some references define the reciprocal motion ratio. Confusing these definitions creates large changes in stiffness. Store wheel rates directly for now. The first detailed model can later add camber and toe versus travel as measured curves without making the player adjust suspension geometry.

### 6.3 Damping and stops

Compute a suspension compression rate from relative hub-to-support motion projected along the chosen support coordinate. Include motion due to body rotation. A well-defined road derivative or a persistent valid compression history is preferable to blindly differencing two unrelated hit points. Clear that history after teleporting and when contact switches to a discontinuous surface. During recontact use actual approach speed to estimate impact damping. Resetting every landing to zero normal velocity can make it appear artificially soft.

For a first passive damper use separate compression and rebound slopes. A simple trial might use 3,500 N·s/m in compression and 4,500 N·s/m in rebound near zero shaft speed. Above a chosen knee around 0.15 m/s, reduce the incremental slope for bump compliance. Maintain continuity with the force already reached at the knee. At 0.25 m/s compression with a 3,500 low-speed slope and 1,600 high-speed slope the damper contributes `3500 × 0.15 + 1600 × 0.10 = 685 N`. A formula switching straight to `1600 × 0.25` would jump backward at the knee.

Check damper work using the relative motion coordinate. Over a symmetric compression and extension cycle the damper should dissipate energy. A spring should return its stored energy within integration tolerance. A sign error can appear as a car that launches from a kerb with more speed than it arrived. First verify these properties using a driven single-corner fixture with prescribed displacement. Then run the body over a bump and compare suspension velocity, force and body motion.

Replace the baseline fixed 14 kN force clip as the ordinary method of handling extreme travel. Use increasing bump-stop force in the last fraction of compression and a sensible droop limit. Keep a generous diagnostic safety ceiling for pathological input, count every activation and fail normal dry-lap acceptance if it is used. The ceiling prevents corrupt data from destroying a run. It should never be the component responsible for ordinary suspension tuning.

### 6.4 Roll coupling and the difference between load and load transfer

Treat anti-roll bars as a coupling between the two sides of a given axle. With wheel rates expressed at the contact coordinate, define a coupling contribution `ΔF = k_bar (x_left − x_right)`. Add it to the left support and subtract it from the right when left compression is greater. Under equal heave this term must vanish. When the right side moves deeper into compression, its contribution increases instead. The total axle contribution from the bar is zero whenever both sides can support the requested transfer.

Example with 20 mm more compression on the outside and `k_bar = 15,000 N/m` gives 300 N more load outside and 300 N less inside. The outside-minus-inside load difference increases by 600 N. If the inside wheel has only 180 N available, limit the pair in this simple model to the available 180 N before removing support. Never let one side contribute the full 300 N while clipping only the negative side of its pair. At extensive lift the massless approximation loses fidelity. Use the case to decide whether an explicit unsprung axle model justifies its cost.

For an approximate flat steady corner, lateral transfer across the vehicle is `m a_y h / track` with the same track width front and rear and the assumed centre height. At 1 g lateral acceleration with a centre 0.50 m above the ground, `1300 × 9.81 × 0.50 / 1.64 ≈ 3888 N` moves from the inside pair to the outside pair. The outside pair then carries approximately 10,265 N and the inside pair 2,488 N. The difference is twice the transferred load. This is a scale check with gravity, road and inertia assumptions. Do not add the calculated transfer as an extra wheel force when the chassis and suspension are already producing it.

The front-to-rear distribution of that lateral transfer matters. With a load-sensitive tire, more unequal loads on one axle generally reduce the sum of the peaks available to that axle when both tires can otherwise be used. Increasing the front proportion can make front saturation arrive earlier. The exact outcome depends on tire curves, travel and other constraints. [OptimumG's roll discussion](https://optimumg.com/rolling-about/) helps distinguish elastic body response and the larger balance of forces. Measure the steering requirement, axle loads and yaw response together after a bar change.

### 6.5 Braking, pitch and the reference load path

At 1 g braking the idealized frontward transfer is `1300 × 9.81 × 0.50 / 2.70 ≈ 2362 N`. That moves the front axle to approximately 8,502 N and the rear to 4,251 N before aerodynamic effects. This puts roughly two thirds of the weight on the front. The brake fraction chosen later should be tested in this context. Short transients can differ from the settled values, especially when pitch damping is active. If telemetry shows constant axle loads during a long braking pulse, inspect contact placement and suspension force direction before tuning the brakes.

Use a straight, flat, high-grip braking fixture. Establish constant deceleration long enough for the initial pitch oscillation to settle. Check that measured axle normal sums are close to the total weight plus aero and any small vertical acceleration term. Compute the restoring pitch moment about the actual centre of mass. Large imbalance without angular acceleration suggests a hidden constraint or incorrectly counted torque. Run an equivalent acceleration pulse to verify the direction reverses. This catches a common failure where visual dive looks believable while tire forces still use resting load.

## 7. The tire model that gives the trigger meaning

### 7.1 Make wheel rotation a physical state

Store signed angular speed `ω` in rad/s for every wheel. At the rolling radius `R` the forward equivalent tread speed is `Rω`. If the non-spinning point velocity in §5.3 projects along the wheel as speed `u`, the difference `Rω − u` measures longitudinal slip speed. A driven tire spinning faster than a free-rolling tire develops a forward road force. A wheel slowed by the brake develops a rearward road force while the car travels forward. The force also acts on the rotating tire with a torque that tends to reduce that mismatch.

For forward rolling at ordinary speed define dimensionless slip `κ = (Rω − u) / |u|`. At 30 m/s a free 0.34 m wheel rotates at approximately 88.24 rad/s or 843 rpm. Increasing it to 97.06 rad/s produces roughly 10% positive slip. A stationary wheel on the same moving car has slip −1. When the car itself is stationary this definition is singular. Chapter 9 specifies a separate low-speed treatment. Use a signed velocity difference in the numerator and a positive denominator to preserve consistent reverse traction signs even before reverse gear is exposed to the player.

Keep the lateral definition independent of wheel spin. Let `v` denote projected wheel-right speed. Define the effective rolling angle as `α = atan2(v, |u|)` in radians for ordinary running. It describes the relative motion at the tire. A leftward correction can reduce this angle even while the body still points well away from its path. Body sideslip and wheel slip angle serve different diagnostic purposes. A front wheel pointed directly into the vehicle's direction of travel may have very little local lateral slip while its steering angle relative to the body is large.

[The MathWorks tire-road interaction reference](https://www.mathworks.com/help/sdl/ref/tireroadinteractionmagicformula.html) provides useful comparisons for slip definitions and low-speed handling. Record our particular convention in replay headers. Changing a denominator can alter reported peak slip even if the observed wheel and road speeds do not change. Store both speeds so old captures remain interpretable.

### 7.2 Define a force law the team can calibrate

Begin with an intentionally compact, brush-inspired analytic response. It should capture a nearly linear low-slip range, saturation, a smooth peak, a declining branch and a bounded sliding plateau. Its role is to produce understandable, adjustable response for the fictional car. Detailed motorsport fidelity requires tire measurements we do not possess. A more complicated model with guessed parameters could leave those same uncertainties harder to diagnose.

At any instant choose positive peak capacities `Dx` and `Dy` from the actual normal load, the reference coefficients and the surface. One candidate for the normal-load term is

```text
loadFactor = clamp(1 − sensitivity × (Fz / Fref − 1), minimum, maximum)
Dx = Fz × muX × surfaceX × loadFactor
Dy = Fz × muY × surfaceY × loadFactor
```

Use a smooth roll-off near extremes if the hard bounds become visible in telemetry. Return zero force at zero load before any division. For an initial comparison try `Fref = 3200 N`, sensitivity 0.09 and bounds 0.73 to 1.1, retaining the first prototype's approximate scale. Let the two peak coefficients start equal at 1.34 to isolate the change in response. Later distinguish longitudinal and lateral grip only if the braking and circle data require it.

Check the load curve with a concrete pair. Two equally loaded tires at 3,200 N produce a combined nominal peak of 8,576 N. Splitting that same 6,400 N across 4,800 and 1,600 N gives factors 0.955 and 1.045. The respective peaks are about 6,143 and 2,240 N, totaling 8,383 N. The pair lost about 193 N, roughly 2.25%. This example describes isolated peak capacity. The actual car may use different slips at the two contacts. Its observed lateral force can be lower for several reasons.

### 7.3 An explicit combined-slip equation

Define scale parameters `κp` for longitudinal peak slip and `αp` for lateral peak angle. Try `κp = 0.11` and `αp = 0.125 rad` for the first reference sweep. These are tunable starting values. Preserve the value in radians rather than storing a mix of degrees and radians. Let `qx = κ / κp`, `qy = −α / αp` and `r = sqrt(qx² + qy²)`. The negative sign on the lateral demand causes the force to oppose rightward motion. Use a single normalized shape `g(r)`.

```text
r ≤ 1        g = 1 − (1 − r)³
r > 1        z = (r − 1) / width
             g = sliding + (1 − sliding) / (1 + z²)

r > epsilon  Fx = Dx × g × qx / r
             Fy = Dy × g × qy / r
near zero    Fx ≈ 3 Dx × qx
             Fy ≈ 3 Dy × qy
```

The branches meet at 1 with zero first derivative. Start a dry test with `sliding = 0.82` and `width = 0.8`. Greater width keeps the tire near peak longer before the sliding branch falls appreciably. A higher sliding fraction increases the residual force during a developed slide. Decreasing either parameter too far can make entry into a slide abrupt. Test their effects separately. If the linear initial slope proves too steep, introduce an independent stiffness control with a monotonic cubic interpolation and retest stability.

This is one compact design, not a formal reproduction of the complete Fiala or Pacejka equations. It has a useful algebraic property. For positive capacities, `(Fx/Dx)² + (Fy/Dy)² = g² ≤ 1` up to numerical tolerance. It makes the force ellipse testable from a telemetry row. It does not account for all differences between combined braking and traction observed in measured tires. If the law cannot reproduce the selected balance across both cases, replace only the force function behind a stable interface. [MathWorks' combined-slip wheel description](https://www.mathworks.com/help/vdynblks/ref/combinedslipwheel2dof.html) illustrates a more elaborate alternative and the additional calibration information required.

A numerical example clarifies why this construction matters. With one 3,200 N tire on our reference asphalt and demand `qx = 0.6, qy = −0.8`, the tire sits at its normalized peak. It can produce roughly +2,573 N drive and −3,430 N lateral force. At the same lateral slip with very little longitudinal slip, the tire could make approximately −4,254 N laterally. Adding throttle can therefore release around 824 N of lateral support at this one wheel even without a significant change in steering. That is the connection the player should discover through practice.

### 7.4 Transient response without hiding instability

A real contact needs distance to establish its deformation. In the game a useful first approximation is a first-order response in travelled distance for the lateral state. With relaxation length `Lα`, update the effective slip using a fraction `1 − exp(−|u| h / Lα)` of the difference to the kinematic value. A nominal 0.45 m at 30 m/s corresponds to a 15 ms time constant. The 120 Hz update would close about 43% of the difference in one step. At 10 m/s the same tire takes three times as long. These are illustrative parameters to evaluate alongside the controller filter.

Use an instantaneous rolling longitudinal law with the stable wheel solve in chapter 8 first. Add a separate longitudinal deformation state only when a test demonstrates that spin-up or lock recovery is too abrupt. Any such state becomes part of the numerical stability problem. Filtering both contact force and slip and then smoothing chassis motion can create three hidden delays at once. A driver correcting a slide will feel the sum of the delays. Instrument the raw slip, filtered slip, force and resultant yaw separately.

At loss of support discard stale force and transition transient variables toward a relaxed state. Recontact after a jump should respond to current tread and ground speeds. Carrying a loaded tire's previous force through the air creates an artificial steering impulse. If load changes across a short kerb gap, define the continuity rule with time and distance limits and compare sudden recontact to a deliberately sustained airborne condition.

## 8. A stable wheel and torque solve

### 8.1 Account for where the torque went

For a forward-rotating wheel with inertia `I` use the torque balance

```text
I × dω/dt = Tdrive + Tcoupling − Tbrake_signed − Trolling_signed − R × Fx
```

Here `Fx` is the road force on the vehicle along the wheel's forward direction. Braking torque opposes angular velocity or the impending motion at rest. The reaction from a positive drive force slows the driven wheel. At a rolling non-driven wheel under braking, `Fx` is normally negative and its reaction helps keep the wheel spinning. These signs are essential. A wrong sign can cause runaway angular velocity or create energy on a coasting tire.

Take a wheel with inertia 1.5 kg·m², tire radius 0.34 m, delivered driving torque 1,400 N·m, road force 3,000 N and opposing losses of 20 N·m. Net torque is 360 N·m and angular acceleration is 240 rad/s². Held for one 120 Hz step, those values would add 2 rad/s, equivalent to 0.68 m/s at the tread. The next force evaluation must see that changed slip. At the example's road speed of 30 m/s that would change the slip ratio by about 0.023 if road speed were held fixed. It is a large fraction of the illustrative peak. This is why a naive discrete update can noticeably oscillate.

Compute wheel angle from integrated angular speed, preferably with the mean of the old and new velocities within each interval. The renderer can wrap the angle after integration. Preserve a continuous representation for interpolation across a wrap. In a locked-wheel slide the vehicle may travel a considerable distance with little visible wheel rotation. When the throttle spins the rear wheels, their rotation must visibly differ from the free front wheels. A graphic effect that always obeys road speed cannot communicate these events.

### 8.2 Estimate stiffness before choosing an integrator

The proposed longitudinal low-slip slope near zero at the reference load is about `3 × 4288 / 0.11 = 116945 N` per unit slip. With a frozen hub speed the approximate wheel relaxation rate from the road reaction is `λ = R² Cκ / (I |u|)`. With the example inertia and radius, at 30 m/s this is about 300 per second. Forward Euler for a decaying scalar state is stable only when `0 < hλ < 2`. At 120 Hz the product here is roughly 2.5. At 10 m/s it rises to about 7.5. Coupling to the body and an evolving contact can change the exact values. This simple calculation already rules out trusting a single explicit wheel update across the whole speed range.

An easy mistake is to add wheel damping until this oscillation vanishes. That can hide the instability while severely distorting free rotation and braking. Instead compare an implicit numerical solve against a fine-step reference on an isolated wheel. A bounded internal subdivision is also possible, but near zero speed the denominator must still be treated separately. Do not let an unbounded loop consume the frame when a car comes to rest.

### 8.3 Recommended numerical procedure

For the first rolling branch, hold the hub input, normal load, steering angle and effective lateral slip constant within one short local subinterval. Solve for a new angular velocity `w` satisfying

```text
H(w) = I (w − ω_old) − h [Tnet − R Fx(w)] = 0
```

With fixed applied torque and a known force bound `Dx`, the solution must lie between `ω_old + h(Tnet − R Dx)/I` and `ω_old + h(Tnet + R Dx)/I`. This is a useful bracket for the signed moving branch. Split positive and negative branches when the friction brake may arrest rotation. At zero rotation test whether a feasible holding brake exists. Include any speed-dependent torque in the residual or bound it conservatively. An implicit calculation that inserts a spurious brake torque when the wheel changes sign will still chatter.

Near the linear branch a derivative-based prediction provides a good initial estimate. Permit a Newton step only when its slope is usable and the resulting velocity remains in the valid local bracket. Fall back to bisection or safeguarded secant iterations. The descending force branch can make the residual non-monotone. A sign-changing bracket alone gives no guarantee of choosing the physically continuous solution when several roots exist. Detect a slope reversal or an implausible branch jump, reduce the subinterval and select the solution connected to the previous state. Use a predefined upper bound on subdivisions and report failures with the input state.

Test a quasi-static torque sweep increasing from free rolling through peak into wheelspin and decreasing toward rolling again. Compare the fine-step reference, the safeguarded result and the branch history. An apparent hysteresis loop might arise from the integration method rather than from the modeled system. Plot the wheel acceleration and residual as well as force. Hold the driving torque briefly above peak road resistance. The wheel must be able to accelerate beyond peak slip. A solver that always finds a convenient low-slip equilibrium can behave like an invisible traction controller.

Accumulate the road reaction over every local subdivision and apply the time-weighted mean force `Σ(Fᵢ Δtᵢ) / h` to the chassis over the enclosing physics interval. Close the torque balance by using the same tire force in both the wheel solve and the submitted chassis force. Avoid using the final subinterval's force as though it had acted over the entire duration. The difference is especially visible during rapid release of a locked wheel.

## 9. Crawling, stopping and restarting

### 9.1 Replace the broad speed floor with an explicit regime

A rolling-slip denominator near zero creates a badly conditioned calculation. A large denominator floor sidesteps the singularity by changing how the car feels at all low speeds. Use a bounded low-speed branch based on relative contact velocity and the ability of the tires to hold. Blend to the rolling model over a narrow, measured band. An initial experiment could use predominantly low-speed behavior below 0.6 m/s and full rolling behavior beyond 2.0 m/s. Vary the band against launch and deceleration tests.

A stationary burnout has a low hub speed and high wheel tread speed. Give the transition a second criterion based on circumferential speed so that high slip at a stationary hub reaches the sliding limit. Conversely, a locked wheel with zero spin on a fast-moving car must remain in the rolling/sliding branch. A single condition such as wheel rpm below a threshold cannot distinguish the two cases. Inspect the transition from both directions at several acceleration rates and check that force changes continuously.

### 9.2 A bounded low-speed contact

One candidate is a tangential elastic displacement state per wheel, updated from the relative speed between the bottom of the tire and the supporting road. Accumulate displacement in a persistent local tangent frame. Compute a restoring reaction from elastic distortion with a dissipative component. Project that force onto the same load-dependent ellipse as the rolling model. If it saturates, limit or back-calculate the stored distortion to represent sliding. Letting distortion grow without bound would create a long, unrealistic pull when the driver lets go.

Transform the previous tangent state into the new contact basis as the wheels steer. Spinning the steering at a standstill should not manufacture a large lateral launch. A short stationary scrub may occur in more sophisticated models. Keep the initial effect bounded and monitor contact work. Clear or dissipate this state across a true support discontinuity, at reset and on very large changes in surface orientation.

An alternative is a constrained impulse that attempts to cancel relative tangential velocity over the step, limited by available grip and accounting for both the chassis effective mass and wheel inertia. This approach can hold on a slope with little drift but requires careful coupling among four simultaneous contacts. Applying four independent impulses sized to stop the entire car will overshoot. Compare one approach at a time against the same incline, coast and launch fixtures. Select the displacement model first if it proves stable and the implementation remains small.

### 9.3 Brake hold and release tests

With a requested brake torque limit `B` evaluate the torque required to keep a near-zero wheel at rest. If the required reaction lies within `[−B, B]`, solve for that reaction and keep the angular velocity at zero. If the required torque exceeds capacity, apply the limiting reaction in the opposing direction and allow motion. This rule should work under engine torque, on a grade and during a slow rollback. Do not reverse the sign of the wheel merely because a discrete brake pulse was numerically larger than its remaining momentum.

A stopped 1,300 kg car on an 8% grade sees about 1,017 N of downhill gravity along the slope. The four tires and applied brakes must collectively react that demand. Compare the predicted holding force with measured drift. A first test allows less than 5 cm motion over ten seconds at a sufficient brake command on dry asphalt. With the brakes and throttle released and no automatic hill hold, the car should begin to roll in the correct direction. Releasing the brake must not trigger a stored spring impulse larger than the available grip.

For a clean launch, initialize the engine at idle, a working clutch strategy, zero wheel spin and a relaxed contact. Run trigger ramps to 10%, 30%, 60% and full travel. Measure the time until first motion, peak wheel slip, acceleration ripple, any unintended backward travel and whether the tires return to rolling when the throttle is lifted. A mild launch should feel smooth. A full launch with traction control disabled should expose the actual available torque and traction balance. Reset and repeat after an intentional spin to verify that no previous slip state contaminates the start.

## 10. Sliding, drifting and catching the car

### 10.1 Define the events before adding any steering help

A player may call several different events sliding. A locked front tire on entry, a rear tire spinning while the body is straight, mild slip at all four tires in a fast corner and sustained countersteer with an angled body are different states. Keep their classifications separate in the development display. The classifications should describe measured behavior and supply test markers. They should never switch the car into a separate scripted motion.

For forward running define body sideslip `β = atan2(v_body_right, u_body_forward)` with a low-speed validity flag. In a right turn where the nose has rotated farther right than the velocity direction, the velocity in body coordinates points left and β may be negative. Use signed yaw rate `r_yaw` and its filtered derivative to distinguish a settling slide from increasing rotation. At a sufficiently high forward speed a rough reference yaw rate is `u tan(δ) / wheelbase` for average road-wheel angle δ. Cap the reference when lateral demand would exceed the plausible envelope. This kinematic target becomes unreliable under countersteer, large sideslip and near standstill. It is a diagnostic, never a command to force the body around the corner.

For a uniformly loaded axle record front and rear summed side force and an axle utilization indicator, but keep the four individual values available. A nearly unloaded inside tire can reach full normalized slip with negligible effect on the trajectory. Weighting the slip summary by load prevents it from dominating a chart. In addition to actual force usage log normalized slip demand `r` from chapter 7. On the descending branch a tire can show a lower force utilization while sliding much more. Calling that extra grip reserve would be misleading.

### 10.2 The transition from grip to rotation

Use a flat rear-drive test corner and establish a repeatable entry at approximately 0.75–0.85 g. Apply the same steering and a sequence of trigger ramps over 0.3, 0.6 and 1.2 seconds. Include both increasing and decreasing torque. Disable traction control for the reference run. Observe the first driven tire reaching its peak, the change in rear side force, the shift of the force resultant relative to the mass centre and the time at which yaw accelerates.

A useful estimate of the size of the effect comes from the earlier 824 N example. If each rear tire were to lose 824 N of lateral support at a lever arm of 1.30 m, the incremental yaw moment would be around 2,142 N·m. With an illustrative yaw inertia of 2,459 kg·m² this gives about 0.87 rad/s² extra yaw acceleration at that instant. Held for 0.25 seconds with all else fixed, the change in yaw rate would approach 12.5°/s. Actual forces and body motion change throughout that interval. The estimate shows why a quarter-second delay in controller response matters.

In the displayed chase view the player should see the relationship between the nose, road tangent and direction of travel. A camera that immediately locks to chassis yaw can mask the onset, while a camera that perfectly follows the path can conceal the driver's own correction. During development draw a short velocity arrow in a diagnostic replay, with the camera locked to its documented setting. Keep the diagnostic off in ordinary play. Evaluate any later camera changes against the same saved run so improved orientation does not get mistaken for improved grip.

### 10.3 Sustaining a slide

For a test driver or a scripted feedback driver, attempt a moderate powered slide on a wide constant-radius pad. Look for a few seconds in which the car is still traveling around the circle, the yaw rate remains bounded and body sideslip is significantly larger than in the grip run. A useful exploratory window is 8–18° of body sideslip for 1.5 seconds at a moderate speed, with the rear axle operating beyond its peak and the front retaining usable lateral response. This is a test condition for the model's continuity. Requiring every novice to do it would conflict with the time-trial focus.

During sustain the rear tires should still produce lateral support and enough drive to offset drag and sliding losses. If the car simply glides sideways for a long distance with no throttle, inspect the sliding force, load and energy loss. If it immediately snaps straight even at high spin, inspect the yaw damping, differential coupling and residual rear cornering force. If it can circle forever at an impossible power level, plot engine power, kinetic energy, potential energy, brake work, tire dissipation and dissipative aid work over the entire maneuver.

Reject a model that keeps the car on a target angle through a direct yaw command. A sustained angle should require the driver to balance torque and steering. A small steering safety margin and a gentle, bounded traction intervention are reasonable in the default controller profile. They must remain visible in the logs and disable cleanly in the reference vehicle.

### 10.4 Recovery and overcorrection

Capture a state just after the rear crosses peak grip. Save the complete wheel, tire, suspension, body, steering, powertrain and assist state as well as the road location. Replay several branches from that same state. In the first branch maintain excessive power. In the second partially release the trigger and steer toward the travel direction. In the third close the throttle abruptly and apply maximum opposite steering. In the fourth correct normally but hold the correction after body slip has crossed zero.

A successful second branch should reduce rear wheelspin, allow the rear to recover lateral force, reduce excess yaw and let the driver smoothly centre the stick. The first branch should show an appreciable performance cost. The third may create a second disturbance due to weight transfer and engine braking. The fourth should demonstrate why lingering opposite steering can produce a slide in the other direction. The desired default profile makes reasonable correction forgiving while preserving those differences. Test increasing delay between the onset marker and each correction in 50 ms increments. Plot success, maximum β, minimum distance to the road edge and time to settle.

For an early benchmark define a moderate event from a specific repeatable fixture. Aim to recover after a 200 ms correction delay with peak absolute sideslip below 25°, no second peak larger than half the first and return to within 3° of the settled reference within two seconds. These are testable provisional targets for that event. The player may prefer a different balance. If the target fails, inspect delivered steering first, then the rear tire transition, differential release and damper behavior. Avoid globally making the whole car harder to rotate to fix a single recovery case.

## 11. Torque delivery, gears and the rear differential

### 11.1 A physically bounded fictional engine

Keep the car rear-wheel drive with a six-speed sequential transmission controlled automatically in ordinary driving. A naturally aspirated engine with a broad, readable midrange fits the intended character. The following example torque curve gives an adjustable shape without copying any manufacturer's data.

| Engine rpm | Full-load crank torque, N·m | Approximate crank power, kW |
| --- | ---: | ---: |
| 1,000 | 220 | 23 |
| 2,500 | 390 | 102 |
| 4,000 | 485 | 203 |
| 5,500 | 535 | 308 |
| 6,500 | 530 | 361 |
| 7,500 | 515 | 404 |
| 8,200 | 450 | 386 |

Compute power as torque times crankshaft angular speed. The example produces roughly 404 kW at 7,500 rpm, before driveline losses. Use continuous interpolation that stays within the measured or chosen range. Extrapolating a spline beyond the limiter could add power where it should be falling. Store a separate closed-throttle torque curve to describe pumping and friction losses. Interpolate between overrun and full-load torque using an explicit response curve for the trigger. Keep idle regulation bounded and disengage the clutch as needed near standstill.

A midrange trigger should leave room to add power gradually. For a simple starting curve, the positive demand fraction could be `0.65 p + 0.35 p²` with p in [0,1]. Half travel yields about 41%. Compare that to a linear trigger before combining it with an ECU-style filter. A heavy input filter, a nonlinear pedal, clutch smoothing and traction control can together create a large unresponsive region. Monitor every stage of torque request and choose one owner for each desired effect.

### 11.2 Gearing and the shift decision

Try a final drive of 3.70 and ratios 2.95, 2.12, 1.63, 1.31, 1.10 and 0.94. With 0.34 m rolling radius and 8,200 rpm the ideal rolling speeds at that rpm are approximately 96, 134, 174, 217, 258 and 302 km/h. These are gearing limits without slip. Top speed can be much lower due to air resistance, available space and the torque curve.

At 6,500 rpm in third gear with 530 N·m and an illustrative 92% motoring efficiency, the axle receives around `530 × 1.63 × 3.70 × 0.92 = 2941 N·m`. Splitting equally gives about 1,470 N·m per rear tire, equivalent to 4,325 N of longitudinal force at the rolling radius before losses or acceleration of rotating components. This leaves little room for simultaneous cornering at the reference static load. A shift into fourth on corner exit therefore changes the balance of the car in a way the player can perceive.

Use wheel speeds to derive driveline speed when the clutch is engaged. A conventional symmetric differential's carrier speed is the mean of the two axle speeds under the chosen gearing. The faster wheel alone should not set engine rpm. When slipping the clutch, integrate engine angular momentum and compute the torque reacting on both sides of the clutch. If using a rigid locked clutch approximation, account for reflected engine inertia in gear. Adding separate full engine acceleration and a reflected inertia term for the same locked shaft double-counts its energy.

Choose automatic upshifts by comparing predicted wheel torque after the shift with current wheel torque, constrained by the redline and a minimum time in gear. Avoid chattering up and down when the trigger oscillates near a threshold. A downshift requires a permitted post-shift rpm, a sufficient reason such as deceleration or renewed acceleration, and a check on destabilizing rear torque when cornering. Use explicit phases for cutting torque, changing ratio, matching speed and reapplying power. Start evaluating interruptions around 80–150 ms. A full shift should be visible in telemetry without the steering becoming briefly unresponsive.

### 11.3 Differential coupling with a testable energy sign

A fixed equal split is a useful early reference. It often leaves an unloaded inside tire spinning while the outside has capacity. Add a simple clutch-type limited-slip approximation with preload, an additional capacity proportional to applied axle torque and differing drive and coast settings. [MathWorks' limited-slip differential overview](https://www.mathworks.com/help/sdl/ref/limitedslipdifferential.html) explains the purpose of the coupling between the two output speeds.

Let `Δω = ω_left − ω_right`. Define a transfer torque `Tc` with the same sign as the speed difference and a magnitude limited by clutch capacity. The left output receives `Ta/2 − Tc`, the right receives `Ta/2 + Tc`. Their sum is the input axle torque. The change in mechanical power from the transfer is `−Tc Δω`. Under a passive coupling this must be non-positive. A positive value at appreciable speed difference and without active power input is an immediate numerical warning.

For example, at 2,400 N·m axle input, left speed 110 rad/s, right speed 100 rad/s and a 150 N·m transfer, the sides get 1,050 and 1,350 N·m respectively. The coupling dissipates 1,500 W while it slips. Over 0.2 seconds at these values this is 300 J. There is no need to model temperature to test the energy sign. Include the loss in the audit even if the clutch never fades in normal gameplay.

At very small speed differences a hard sign switch can introduce chatter. Begin with a bounded, smooth speed-dependent coupling that approaches the selected clutch capacity. For high preload use a static locking constraint if it proves necessary. Limit the discrete coupling impulse so it cannot exchange the sign of the two velocities by itself in a single step. Treat tire reaction and coupling together or use sufficiently fine internal wheel intervals. Check that reducing coupling returns the equal split and that reversing the test turn reverses which side is faster.

On a constant-radius corner the outside tire must rotate faster even with perfect rolling. A 1.64 m track on a 50 m radius implies an approximate left-to-right speed difference of 3.28% of centre speed. Avoid interpreting every speed difference as wheelspin. Excess coast locking may make the car reluctant to turn. Excess drive locking may increase the tendency for both tires to break loose together. Tune the two independently after the open reference is stable.

## 12. Braking and maintaining control at the limit

### 12.1 Torque request and bias

Model the brake trigger as a demand for a bounded hydraulic or equivalent torque request. Use a front fraction and the remainder at the rear, then divide each axle's demand between its wheels. At zero assistance on a consistent surface the driver should be able to exceed available grip. The pedal cannot become a perfect deceleration control by looking up instantaneous maximum tire force.

For a first example use 6,800 N·m total maximum brake torque across four wheels and a 64% front fraction. Full pedal asks for 2,176 N·m at each front and 1,224 at each rear. At 0.34 m these correspond to around 6,400 N and 3,600 N before wheel deceleration. At the static loads the front request exceeds the roughly 4.1 kN peak per tire, while the rear request falls below its roughly 4.4 kN peak. The changing axle loads under braking will move the actual locking order. Record front and rear first-lock time at multiple pedal levels rather than assuming a bias from the static balance alone.

The initial straight-line estimate for a stop from 100 km/h at constant 1.1 g is `v²/(2a) ≈ 35.75 m` after deceleration begins. This is an illustrative scale, with no reaction time or pressure buildup. A 100 ms interval spent coasting at the same speed adds about 2.78 m. Report distance from trigger onset and distance above an agreed brake-pressure threshold separately. A change to the trigger curve can materially change the first figure without affecting the tire's maximum braking capability.

### 12.2 ABS behavior

For the accessible default use an individual wheel brake regulator. Its measured input should include signed longitudinal slip, angular deceleration, local speed, wheel support and current pressure. Use an apply, hold and release cycle with hysteresis. A candidate on dry asphalt might begin releasing at κ ≤ −0.14 and reapply above −0.08 during forward braking at normal speed, starting around a pure-slip peak of 0.11. Under combined cornering reduce the target to leave lateral capacity. Tune these numbers with the actual force model. [MathWorks' ABS example](https://www.mathworks.com/help/simulink/slref/modeling-an-anti-lock-braking-system.html) is a useful reference for the role of slip feedback.

Allow the regulator to release faster than it rebuilds pressure, with bounded rates and an explicit update cadence. Disable normal regulation below a low-speed threshold and transition to the stationary brake hold. A lifting wheel may decelerate rapidly while transmitting almost no force. Prevent excessive release from continuing into touchdown. Test forward and reverse velocities at the level of the brake component even when reverse driving is not available in the UI.

Validate braking on dry uniform asphalt, split grip, a bank, a gentle turn and a rough surface. Measure residual steering authority with a controlled steer step during heavy braking. An ABS algorithm that minimizes distance on a perfectly straight fixture while leaving no room for the driver to change direction misses the driving objective. Compare a locked reference, the regulated car and a skilled scripted threshold brake. Save pressure and slip traces for every wheel when a run gets worse.

## 13. Aerodynamics and the cost of speed

Add aerodynamic load after mechanical grip and weight transfer are consistent at low and medium speeds. Use relative air velocity, a declared reference area and coefficients or directly specified area products. For the initial dry, still-air case let `q = 0.5 ρ v²` and use drag `q CdA` against the direction of travel. A positive downforce area product gives `q ClA` toward the road under the stated sign convention. This follows the force scaling described by [NASA's drag equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/). A fictional GT body needs calibrated coefficients. Visual wing area alone is not a measured downforce curve.

The baseline code multiplies velocity in m/s by its speed and 46 in centimetre force units. After conversion the drag coefficient in SI is about 0.46 multiplying `v²`. At 50 m/s that is about 1,150 N. At air density 1.225 kg/m³ this corresponds to an effective drag area of approximately 0.75 m². Use this as a continuity check when replacing that expression. Do not retain both drag terms. The existing chassis linear damping also consumes momentum. Measure coasting with it disabled before settling on rolling and air resistance.

For an initial downforce example try a combined area product of 1.4 m² split 43% front and 57% rear. At 50 m/s and that density, force is roughly 2,144 N. Applied at the corresponding axle positions, the front receives about 922 N and the rear about 1,222 N before the aero pitch moment or compliance changes the distribution. At half the speed the corresponding downforce falls to one quarter. Verify the sprung displacement from these loads. With front wheel rate near 52 kN/m, 461 N per front tire represents nearly 9 mm of compression, enough to affect available bump travel.

Apply aerodynamic forces through physical points relative to the chassis and let the suspension carry the result into the tires. Never add the same downward load directly to each tire after applying it to the body. Specify the drag line of action if pitch from drag matters. For large yaw, reverse motion, flights or inversion attenuate the simplistic forward-flow approximation. An upside-down car should not gain spurious propulsion or stick to an overhead surface because a full forward-flight aerodynamic coefficient was reused blindly.

Two high-value experiments are a neutral coast from 180 km/h with rolling resistance characterized independently and a pair of long-radius corners at different speeds but similar lateral acceleration. The first constrains the drag estimate. The second helps distinguish high-speed balance changes from ordinary load-sensitive tires. Tune aerodynamic balance only after the lower-speed reference is accepted. Otherwise extra rear downforce can conceal a poor rear recovery model that will reappear on a tight bend.

## 14. Xbox steering and pedal response

### 14.1 Make small changes repeatable

The left thumb covers a short travel while controlling the full range of wheel angles. Steering should be precise enough for a fast straight and fast enough to catch a slide. Test both as primary requirements. A single large smoothing constant may help the straight and destroy the recovery. A single fast linear curve may make recovery possible but leave the driver weaving at speed.

Capture the values delivered by Unreal on the actual controller. Record neutral stick motion for ten seconds, then centre it after several deflections from both directions. Record the maximum left and right readings and whether the stick reaches them while being held diagonally. Check both triggers independently and simultaneously. The current direct analog calls and the configured input component may apply processing in different places. Inspect the observed values before adding another dead zone. Microsoft discusses controller variation in [its XInput guidance](https://learn.microsoft.com/en-us/windows/win32/xinput/getting-started-with-xinput). Unreal also distinguishes [dead-zone types](https://dev.epicgames.com/documentation/unreal-engine/API/Plugins/EnhancedInput/EDeadZoneType?lang=en-US).

Use a single steering calibration stage. In a one-axis scheme take measured X, subtract the neutral offset, normalize to each side's travel, and rescale the useful interval beyond a dead band. A first candidate is `d = 0.06` if the measured noise permits, compared to the original 0.11. Let `s = sign(x) × clamp((|x| − d)/(1 − d), 0, 1)`. For precision try `0.55 s + 0.45 s³`. At half normalized deflection the output is about 0.331. Compare that to the old shaped value of 0.38 at the same normalized deflection. Neither is automatically superior. Count how often a driver has to reverse corrections and whether they can reliably place the outside wheels near the line.

If the player guides the stick along the upper rim, a radial dead zone with a suitable X projection may feel different from one-axis normalization. Record a slow sweep around the rim. Looking at the raw values and delivered steering together reveals dead sections or unexpected jumps. Avoid using the vertical axis for an unrelated gameplay action during this trial. The right stick can remain dedicated to looking around the car.

### 14.2 Speed sensitivity with a physical interpretation

The first prototype caps front steer near 5.24° at 100 km/h and 3° at high speeds. A steady ideal 100 m radius with a 2.70 m wheelbase requires about `atan(2.70/100) = 1.55°` before tire slip. A 30 m radius requires about 5.14°. A driver asking for a 30 m turn at 100 km/h is demanding far more lateral acceleration than ordinary dry grip permits. The cap should make steering usable without preventing a driver from overloading a tire.

Map the maximum requested steer against speed with a smooth monotone curve. Start with a generous low-speed lock near 32°, then test representative points around 19° at 35 km/h, 9° at 70 km/h, 5.5° at 100 km/h, 3.7° at 150 km/h and 2.8° near 220 km/h. Check the curve for derivative discontinuities and the effect of braking while holding the stick. Rapidly increasing the cap during a stop can unexpectedly tighten the line. Rate-limit the change in target steering in actual angle units.

At small radius use an adjustable fraction of geometric Ackermann steering. An ideal low-speed pair for radius R measured at the rear axle is `atan(L/(R − t/2))` on the inside and `atan(L/(R + t/2))` outside, with wheelbase L and front track t. For 10 m these are about 16.4° and 14.0°. Establish which wheel is inside from signed turn direction. Near zero steer use a continuous limit to keep the calculation finite. Compare parallel steer and partial Ackermann for front scrub, turning radius and steady grip. Race-car high-speed steering geometry need not follow the ideal low-speed construction exactly.

### 14.3 Steering rates and emergency corrections

Separate target generation from the rate at which the rack moves. Compare an exponential filter with exact discrete fraction `1 − exp(−h/τ)` to an angle-rate limiter. The first has a consistent time constant over changing frame intervals. The second directly limits how fast the front wheels can rotate. A combination can be useful if neither dominates the entire response. Start from a time constant near 60–90 ms in ordinary steering, then measure the full system delay. A 75 ms first-order response needs roughly 173 ms to reach 90% of its target before any additional delays.

A countersteering request should be able to move quickly through centre. In a detected rear slide, widen the allowed angle toward the travel direction using measured body slip and bounded additional authority. Only do this when the player is actually asking for corrective steer. An aggressive ordinary-speed cap may otherwise leave the driver unable to align the front tires during a 12° body slide. Keep correction authority continuous while grip recovers. If the aid removes the extra angle instantaneously, a second unintended motion can follow.

Record a step, a rapid reversal, a short correction, a sinusoidal sweep and a slow stick ramp at multiple speeds. Measure 10%, 50% and 90% response times, peak angle, neutral return error and the separation between requested and delivered steering. Then repeat inside a slide. The objective is easy placement during ordinary driving and enough immediate response to make the recovery window usable.

### 14.4 Feedback and keyboard parity

Use modest rumble for the onset of front scrub, a distinguishable driven-wheel spin cue and brief pulses linked to actual ABS intervention. Test what the connected controller and Unreal output path can reproduce. Do not assume independently addressable trigger motors. A single combined vibration signal should still be informative. Taper steady rumble during a long slide and preserve the transition cue on recovery. Cap the total strength and offer a simple disable option. Log requested amplitudes with their sources to diagnose constant vibration before testing on hardware.

Keyboard input should pass through the same physical pedals and wheel model. Convert binary steer to an analog request with a controlled rise, quicker release and predictable tap response. A short key press should produce a small course correction. Holding a key should reach sufficient lock for a tight bend. Avoid pretending keyboard precision is the same as an analog trigger. Validate that the main circuit remains navigable and that keyboard reset, window focus loss and switching back to the controller cannot leave a pedal stuck.

## 15. Assistance with clear limits

### 15.1 Establish the unaided car first

Keep a reference mode that disables traction intervention, electronic yaw aid, extra countersteer and ABS while retaining a defined steering input path. Track assists by state and actual applied intervention. If a disabled feature still changes torque, the comparison is invalid. Verify exact equality of its output and input for representative steps before enabling it in the default.

In normal play use automatic gears, anti-lock braking, modest traction control and the calibrated steering response. Add a separate yaw aid only if recovery tests still fail with an otherwise credible vehicle. The decision should be based on the driver losing authority in documented situations. Broadly increasing angular damping can make slides look easier while also removing rapid turn-in, rotation during trail braking and the character of a rear-drive car.

### 15.2 Traction control

Use both driven wheel slip values, their loads, the current forward velocity and the available engine torque. A starting policy gives the driver full request through ordinary low-slip running. Above an upper threshold, reduce positive engine torque at a bounded rate. As slip returns below a lower threshold, restore torque more gradually. Reference the thresholds to the chosen tire peak. An initial dry exploration might begin intervention around +0.14 to +0.17 and release toward +0.09 to +0.11, depending on combined slip and the selected forgiveness.

A nearly unloaded inside wheel should not reduce the whole car to idle. Weight the event by load and compare the other driven tire. A split-grip launch may benefit from a small wheel-specific brake and the differential. Account for that brake's heat or energy loss and expose it as a separate action. A programmed torque reduction should never increase engine torque above the driver's original positive request or interfere with the player's braking priority.

During launch, use the low-speed state from chapter 9 and an explicit spin-speed limit with smooth transition into ratio regulation. Intervene when there is sustained driven-wheel excess, then recover without repeated surges. A ramp in trigger position should generate a generally predictable increase in acceleration up to the traction limit. Plot engine request, allowed torque, actual axle torque and both rear tire slips. A repeating sawtooth tied to the control update period suggests excessive gain, delay or insufficient separation between release and reapply thresholds.

### 15.3 Optional yaw support

A basic safety aid can compare measured motion to a conservative curvature estimate, available grip and body sideslip. Require persistence and an increasing adverse yaw trend before intervention. Give priority to restoring the player's control through a small reduction in excess drive torque. Only a later iteration should consider selective braking. Compute its desired yaw moment and choose a wheel with remaining capacity and the proper moment arm. Account for the deceleration cost and the interaction with ABS. Reject any intervention whose measured effect increases the unwanted yaw.

As a first guardrail limit both duration and magnitude, taper on recovery and suppress ordinary corrective action during steady intentional countersteer unless the selected default explicitly protects against spins. Test a deliberate Scandinavian-style direction change, a slow hairpin, a fast lane change and the same maneuvers on split grip. False positives here may be more frustrating than a small amount of recoverable oversteer.

## 16. Telemetry that explains a bad corner

### 16.1 Record a causal sequence

Give each run a short manifest containing the source revision, executable build, vehicle spec hash, track revision, surface-table revision, controller map, assist flags, simulation cadence, active world gravity, reset epoch, test name and initial state. Record actual start conditions alongside intended ones. A test specifying 100 km/h that actually began at 93 km/h cannot support a comparable stopping distance.

For every vehicle step capture solver time and interval, input ID and age, raw steering, road-wheel target, delivered left/right angles, pedals, selected gear, engine rpm, requested and delivered torque, clutch state and assist authority. For the chassis include pose, body velocities, angular rates, derived accelerations, yaw and sideslip, centre-of-mass height, route progress, lateral route offset, current support count and collision flags.

For each wheel include support ID, normal, contact position, surface mix, travel and rate, spring, damper and bar terms, normal force, longitudinal and lateral road velocities, angular velocity, slip speed, slip ratio, raw and effective lateral angle, normalized combined demand, peak capacities, actual forces, drive, brake and coupling torque, saturation and intervention flags. If storage becomes excessive, distinguish a compact always-on diagnostic stream from a full capture around a problem. Never omit the raw data required to recompute the reported metric.

A useful starting memory estimate is 200 float values plus 64 bytes of IDs and flags per step. At 120 Hz that is roughly 104 kB per second and about 3.1 MB for a thirty-second ring, before padding and extra double-precision fields. Use a bounded producer queue, write data outside the solver and count dropped records. A missing row in an automated acceptance run should invalidate the relevant comparison.

### 16.2 What to show the developer

Provide three synchronized views. A top-down trajectory with a timestamp cursor shows where the complaint happened. A body plot shows steering, braking, throttle, yaw rate and sideslip. A wheel plot shows normal load, normalized demand, longitudinal slip, lateral angle, wheel speed and measured force. Provide a toggle for the selected axle and a force ellipse with the current contact point. Pair each force ellipse with the demand marker so a post-peak loss cannot be mistaken for unused capacity.

Mark first saturation of a loaded tire, support loss, braking onset, brake release, shift start, TC action, maximum yaw acceleration and recovery. For a driver-reported bad exit save the preceding five seconds and the next three. Compare an earlier successful run using both time since throttle application and distance along the track. Time alignment helps investigate causality. Distance alignment helps investigate differences in placement.

### 16.3 Root-cause examples

If the rear steps out on a flat exit, inspect whether rear drive torque rose before slip increased. A drop in rear support one frame earlier points toward a seam or suspension problem. A sudden jump in delivered torque at constant pedal may instead be a gear or traction-control issue. If the first anomaly is lateral speed at one wheel, compare its basis and angular-velocity contribution. The first signal that changed unexpectedly is more informative than the largest later spike in yaw.

If the car feels unresponsive on turn-in, compare input age, target rack angle, actual rack angle, front slip and front force. Correct angle with slow force growth implicates tire relaxation or low normal load. Rapid force growth with little yaw suggests inertia, damping or a conflicting axle response. A narrow line traced correctly in telemetry but perceived as slow may be a presentation issue. Mark it for camera review and leave the physical coefficients unchanged until the distinction is clear.

## 17. Tests that isolate the first wrong force

### 17.1 Preserve the current baseline

Run `Build.cmd` followed by `Check.cmd -ExistingBuild` from the project root. The first builds the Development editor target. The second checks the existing module, runs the `UnrealTour.` automation group, looks for three named successes in `Saved/Logs/Automated.log` and launches a separate headless game. Keep those checks passing throughout the transition.

| Existing check | What a pass establishes | What remains untested |
| --- | --- | --- |
| `UnrealTour.Drive.GripAndTiming` | Zero airborne force, one combined force bound and sign, lower grass grip, invalid then valid lap | Wheel dynamics, a continuous force curve and live lap behavior |
| `UnrealTour.Track.Skidpad` | Grid orientation, initial travel direction and barrier geometry count | Support height and material beneath a moving wheel |
| `UnrealTour.Vehicle.Geometry` | Procedural mesh checks including neutral tire height, wheelbase and track | Alignment through steer, bump and rebound |
| `-TourSmoke` | After 4.5 s, four trace hits, X above 10 m, chassis Z within 5 cm of 50 cm and speed below 10 km/h | Peak speed, stopping distance, positive load at each hit and the path between start and finish |

The smoke driver requests 60% throttle for the first 2.5 s, then full brake, with a constant 0.055 steering input. Its fixed 120 FPS launch cannot show how often tire forces update during a slow render frame. Preserve its log in `Saved/Logs/Smoke.log`. Add separate proposed tests under `UnrealTour.Drive.` and check for each expected success by name. Removing a test from discovery must fail the corresponding check.

### 17.2 Fast tests without a scene

Run these against the same C++ functions used in play. Use double precision for independent reference calculations. Begin with relative error of 10⁻⁵ for algebraic comparisons, with an absolute floor of 10⁻⁶ in the stated SI unit near zero. Use the separate integration tolerances below for accumulated motion. Report the exact failing inputs.

| Proposed case | Input | Expected result |
| --- | --- | --- |
| `PatchBasis` | Flat, ±10° bank, 90° rotated body and a degenerate guide parallel to the normal | Valid axes are orthonormal and point the expected way. The degenerate case returns no tire force |
| `ForceEnvelope` | Sweep zero, 1,600, 3,200, 4,800 and 8,000 N over both slip signs and surfaces. Include points just either side of the peak | Finite output, zero unsupported force, continuous peak, ellipse bound and mirrored signs. At the §7.3 mixed peak expect +2,572.8 and −3,430.4 N |
| `SpinBalance` | Free wheel at 30 m/s, then the prescribed constant torques and force in §8.1 | Zero initial slip at 30/0.34 rad/s. The prescribed pulse adds 2 rad/s in 1/120 s |
| `Hold` | Start at zero spin with a 500 N·m brake limit. Apply ±400 then ±600 N·m net external torque on a bench without ground contact | Hold exactly for the first pair. Accelerate in the applied direction under the remaining 100 N·m for the second |
| `PairBalance` | Swap the fast wheel in §11.3 and swap the compressed side in §6.4 | Transfer reverses, shaft torque sum stays fixed, coupling loses 1,500 W in either case and the bar adds zero net axle load |
| `Reset` | Inject a previous-epoch command and pose after a spin and reset | First eligible state matches a fresh grid start. No stale command, assist, wheel angle or road history survives. Best lap survives |

Test the sign of contact work on a stationary road with the instantaneous law. Combined power delivered to chassis and wheel is `Fx (u − Rω) + Fy v`. It must be non-positive. An elastic contact can return stored energy briefly. For that case include the change in stored energy over a closed cycle before judging the sign. Keep the brake and differential work separate so one excessive loss cannot disguise another source of energy.

### 17.3 Numerical reference for the wheel

Clamp hub speed at 10 and 30 m/s in separate runs. Start at free rolling, 3,200 N load, zero lateral slip and no losses. Ramp drive torque from zero to 1,800 N·m in one second, hold for 0.25 s, then ramp down over one second. The peak opposing road torque is about 1,458 N·m. During the hold the wheel must accelerate by at least `(1800 − 0.34 × 4288) / 1.5 ≈ 228 rad/s²`. Start again from free rolling, ramp brake torque to 1,800 N·m in one second, hold for 0.25 s, then release in one step. Check the moving and stationary branches separately.

Use an independent fine integration of the same force law at 1/3,840 s and halve that interval again. Compare integrated longitudinal impulse and final spin. Require the reference pair to agree within 0.1% using floors of 1 N·s and 1 rad/s in the relative-error denominators. Refine again if necessary. Compare production against the converged reference with a provisional 1% limit and a one-vehicle-step tolerance for peak crossing and lock. Split intervals at commanded events. Save residuals, branch choices and subdivision counts. Any exhausted solve budget fails this test.

## 18. Replay and handling acceptance

### 18.1 Make the comparison reproducible

A run consists of the §16 manifest, an initial state, a time-ordered command file, a step trace and a summary of measured outcomes. Write each to a unique directory under a proposed `Saved/VehicleRuns/` path. Keep short approved inputs and expected metrics under source control. Long traces belong with the build artifacts. Include units, wheel order (front left, front right, rear left, rear right) and schema version. Reject incompatible captures before computing differences.

For a pure model test replay the recorded body and contact samples to isolate a calculation. For a trajectory test replay **only the commands** and let Chaos and the road provider generate every subsequent body and contact sample. Feeding a recorded body back into the latter test would hide errors in force application. Preload the commands before the first step and use a common simulation clock. Test live controller sampling separately.

Settle on a dry plane for two seconds before a stationary trial. For a moving start initialize the wheels to their local rolling speeds, align the driveline and allow a lead-in until the measured speed is within 0.5 km/h of target. Record the state at the start line. If a full solver snapshot cannot be restored faithfully, rerun the common lead-in and verify matching pose, velocity, loads and slip before branching.

### 18.2 The minimum driving suite

| Fixture | Repeatable action | Proposed acceptance |
| --- | --- | --- |
| Static and grade | Settle on level ground, then test both signs of an 8% grade with brake held and released | Each settled axle within 1% of §6.1 using measured gravity. Less than 5 cm drift in 10 s under brake. Roll downhill after release |
| Launch and coast | Ramp each §9.3 pedal request over 1 s, hold for 2 s, then disengage drive on a level straight | No reverse launch. Driven overspeed appears under excess torque with aids off. Total mechanical energy decreases on a dissipative coast |
| Stop and steer | From 100 km/h apply full brake on the straight. Repeat with a 1° road-wheel step for 0.3 s starting 0.5 s into braking | Unaided lock and release visible. With ABS, no sustained lock over 0.1 s above 10 m/s and a yaw response toward the steer request |
| Split grip | Brake from 80 km/h with the right pair on grass, then mirror the materials. Disable yaw support | Larger initial braking force on asphalt. Initial yaw toward asphalt in each run. No change to grip from toggling the lap-valid flag alone |
| Circle | Hold 100 m radius both ways at 60, 80, 100 and 110 km/h using a bounded steering driver | Record mean rack angle, axle loads and lateral acceleration over 3 s of settled running. Mirrored steering magnitudes within 3% on a symmetric setup. Report an unreachable radius explicitly |
| Entry and exit | Use the 70 m bend at 90 and 105 km/h with the same steer tape, then perform the separate powered exit below | Higher entry speed produces greater outward error at the same arc station. A timely partial lift and correction improves the powered exit |
| Seam and lift | Cross a flat join at 50 m/s at four offsets a quarter step apart, then traverse a deliberate gap | Flat join error below 1 mm with no false lift. In the gap all unsupported forces vanish and spin remains live. No stale damper impulse on return |

A split-grip test is possible even on the current skidpad. Place the chassis at (0 m, −106.9 m) heading +X. With the stated track width, the left hubs are at Y = −107.72 m and the right hubs at −106.08 m. Including their X offsets, both left tires are outside the 107.5 m outer radius while both right tires and the chassis centre remain on asphalt. Check the initial four material IDs and lap flag there. Use a straight surface split for the full stop so road curvature cannot move the remaining tires onto grass.

For stopping distance, integrate horizontal path length from first brake command to the first speed below 0.5 m/s sustained for 0.5 s. Use the start of that dwell as the endpoint. Also report distance from 10% of full requested brake torque and speed at that threshold. Compare like starting speeds. The constant-deceleration example in §12.1 is a scale check.

For the exit use 84 km/h on the 70 m arc, about 0.79 g. Settle the turn, freeze the steering request and ramp toward full power over 0.6 s. Use direct axle torque in P0 and a fixed gear once the drivetrain exists. Mark the first rear tire carrying at least 20% of static corner load with normalized demand at or above one for two consecutive steps. Verify positive driven slip and growing excess yaw. A missing event means the fixture did not exercise recovery. Calibrate the initial pedal and torque limit or gear once with assists off, then freeze the inputs.

Branch as in §10.4. Start the moderate correction 200 ms after the marker, halve the pedal request and steer toward travel over 0.15 s, then unwind as sideslip returns. Save the actual input sequence. Compare peak sideslip, secondary peak, time to settle and edge margin against the uncorrected run and the §10.4 targets. Repeat with the default assists using the same command times. If traction control prevents onset, report prevention separately from a successful catch.

### 18.3 Separate frame pacing from integration error

1. Run each straight and stable corner tape three times at fixed 120 Hz physics and 60 FPS presentation. Check reset state, command IDs, step counts and within-condition spread first.
2. Keep physics at 120 Hz and repeat with presentation capped at 30, 60 and 120 FPS. Log achieved pacing. Over the first five seconds of stable motion aim for maximum horizontal separation below 0.10 m, wrapped heading difference below 0.5° and speed difference below 0.2 m/s at equal solver times.
3. Hold presentation fixed and compare 60, 120 and 240 Hz physics at common timestamps. Use 240 Hz as a comparison, subject to further refinement if needed. Aim for 120 Hz stopping distance within 1% and settled circle steer within 3% of the reference. For a spin compare onset, peak and recovery classification. A small timing shift can dominate final position after a spin.
4. Repeat the §4.3 stalls separately. Fail on duplicate button edges, stale throttle after device loss, unreported time loss or a personal best accepted during lost simulation time. Record degraded timing separately from steady pacing.

Use the worst run for the gate and report the median alongside it. On failure save the first divergent step and the preceding second of data. Check command selection, contact identity, wheel reaction and body response in that order before adjusting tolerances.

## 19. Driver review and cost on the target PC

### 19.1 Can a driver tell what happened?

Give each tester a familiarization lap, then three attempts per profile in alternating order. Use one Xbox pad, the same camera, the same car and the same dry route. Hide the profile name and the engineering overlay. Compare two builds that differ in one control or assist setting. Include a driver who is learning the route and one who can repeat the reference line. Record attempts individually. A small playtest can expose a failure without establishing a population preference.

Ask the driver to place the outside wheels near a marker, release the brake into the bend and add power on exit. Immediately after each attempt ask which end lost grip first, what correction they made and whether the car responded in time. Match the answer to the first loaded tire over peak, steering reversal, pedal release and yaw trace. Count clean exits, unintended steering reversals and missed markers. If a driver describes a late correction, compare command age, delivered angle and force onset before changing the steering map.

For approval, have each tester demonstrate a clean conservative entry, recognize a deliberate front push and recover a moderate exit slide twice in three attempts on the default profile. Verify that reduced assistance still permits a costly mistake. Retain a short keyboard run covering a tap, held turn, full brake, reset and focus loss. A stuck pedal, a reset that starts with residual torque or loss of steering during a shift blocks the change.

### 19.2 Match visible wheels to the trace

Run the game with `-TourPhoto` on the real RHI. At this revision it takes a chase shot and an inspection shot under `Saved/Screenshots/` and exits. Check neutral ride height, tire contact and visible alignment. The photo sequence supplies no scripted throttle or brake. Add separate moving captures for a locked front, a spinning rear, a loaded outside wheel and landing after a crest. Match the wheel angle change to the integral of spin between the two **presentation** samples. Account for interpolation and angle wrap. Inspect slow motion before diagnosing reversed rotation from a pair of still frames.

### 19.3 Profile the vehicle separately from the scene

Use the same resolution, renderer settings, camera path and frame cap on the RTX 5070 Ti machine. Record CPU, GPU, build configuration and achieved frame times. Warm up the course, then collect three 60 s runs each of the prototype, the candidate with ordinary telemetry and the candidate with full capture. Include an edge crossing, a low-speed stop and a powered exit. Use uncapped timing for a separate throughput measurement if the cap masks differences.

Measure median, 95th and 99th percentile CPU time per physics step for contact search, suspension, wheel solve, assists and publication. Also report total game, render and GPU frame times, callback count, solver backlog, query count, maximum subdivisions and dropped rows. Four steps in a slow frame can turn 0.5 ms per step into 2 ms of work. Report the actual per-frame sum and any waits on the critical path.

Start with the §4.4 target of 0.5 ms at the 99th percentile for one car including road queries and ordinary telemetry. Require zero missing steps or trace rows in acceptance runs. If the budget fails, use the trace to identify the largest contributor. Cache neighboring strips, restrict shoulder sampling to boundaries or move formatting off the solver as appropriate. Rerun the same tapes after each change. Accept a lower cadence only if the trajectory and recovery gates still pass.

## 20. Integration and release decisions

### 20.1 Keep a single force owner during migration

Leave the existing model as the default during development. Select the candidate at session start with a development-only option. Record the selected model and version in every run. A comparison run may calculate the other model from read-only samples, but only the selected model may submit forces. Record the number of submissions per body and step. Running both support loops would double the effective spring preload.

| Boundary at the reviewed revision | First implementation change | Keep working throughout |
| --- | --- | --- |
| `TourMode.cpp` and `TourMode.h` | Split command sampling and presentation from force submission in `ATourDriver::Tick`. Route reset through one epoch change | Grid, inspection, controller and keyboard bindings, lap validity and best time |
| `TourDrive.h` | Keep the prototype force function for comparison. Place the new value types, math and tests under a proposed `Source/UnrealTour/Drive/` directory | Existing grip tests and `FLap` behavior |
| `Track/TourTrack.h` | Snapshot the skidpad dimensions and ground bounds into immutable road data. Agree strip format with the course owner before adding a second provider | Existing geometry, collision and race timing |
| `Vehicle/TourCarBody.cpp` | Feed `SetWheelPose` steer degrees, integrated spin degrees and vertical offset in cm from one published snapshot | Four-wheel order, neutral pose and brake lights |
| `Check.cmd` | Once new cases exist, require named successes and a separate candidate smoke result | Prototype checks during migration and a nonzero exit on regression |

Prove the callback first in an isolated test world. A change to the world physics clock can affect the prototype even when the candidate is disabled. Have the lead review any project-wide setting separately. Record and restore the original scheduling mode for baseline comparisons. On a course with a different timing or road API, adapt only the provider and session boundary before reusing the tests.

### 20.2 Decide when to switch

Keep the prototype selectable until the candidate passes the fast tests, the driving suite, controller review and performance comparison. Archive the last known good build, spec and command tapes together. At the switch rerun both the normal startup path and the explicit comparison path. Mark scores with the model revision so different handling rules need not compete for a best time.

If a callback outlives a pawn, a solver produces a non-finite value, a wheel applies unsupported traction or timing data is lost, fail the affected run and preserve its last valid samples. Stop the trial safely. Return to the approved model on a fresh session and restore the matching scheduler. Swapping force laws in the middle of a corner would invalidate both the replay and the lap.

## 21. Prioritized implementation plan

**Schedule P0 first.** Its deliverable is a drivable, opt-in skidpad car with measurable wheelspin, brake lock and recovery. Scale the trigger linearly to a provisional 3,600 N·m maximum rear axle torque with equal split, direct bounded brakes and the existing steering map for this milestone. This keeps the first decision independent of engine tuning, automatic shifts and assistance.

Estimates are engineering days including implementation, tests and one review pass. They assume one physics engineer working sequentially, access to the target PC and short reviews by the named collaborators. They exclude new course construction and time to resolve engine defects. Each row is a separate reviewable change. All changes retain the existing build and check sequence.

| Priority and ID | Days | Depends on | Work and review owner | Evidence required to close |
| --- | ---: | --- | --- | --- |
| P0 A | 1–2 | None | Physics records the prototype smoke run, defines SI types, wheel order, commands and trace schema | Baseline logs, replayable inputs, manifest and neutral pose check |
| P0 B | 2–3 | A | Physics and lead prove the Chaos hook, timing, unit conversion, reset and teardown in a test world | 1 m/s force test, signed offset moment, step histogram at three frame caps and 100 resets without a leaked callback |
| P0 C | 2–3 | A | Physics implements the §7 force law and §8 bounded wheel solve in isolation | Envelope, work sign and torque sweep pass §17 including convergence at both speeds |
| P0 D | 2–3 | B | Physics implements four contacts, support and damping using the flat provider. Track and vehicle owners review dimensions | Static axle loads, bank basis, per-wheel material selection, lift and seam tests |
| P0 E | 3–4 | C, D | Physics connects wheel reaction, low-speed hold, direct torques and published poses behind the development switch | Launch, grade, lock and release, split-grip yaw, fixed-rate replay and an unaided powered exit with two distinct corrections |
| P1 F | 2–3 | E | Physics adds engine, clutch, six ratios and shift logic, then compares open and limited-slip drive | Power and shaft audit, downshift limit, no shift hunting and mirrored differential tests |
| P1 G | 2–3 | F | Physics calibrates axle rates, bar balance, brake bias, drag and downforce in that order | Settled circle, load transfer, straight stop and coast traces with assists off |
| P1 H | 2–3 | G | Physics and input reviewer calibrate the pad and keyboard, then add ABS and traction control independently | Disabled-path equality, steer under braking, 200 ms recovery comparison and device-loss test |
| P1 I | 2–3 | H | Physics and lead run the full matrix, driver review, real-RHI comparison and rollback rehearsal | §§18–20 evidence attached to the decision to enable the candidate by default |

**Review dates in engineering days.** Reserve 10–15 days for A–E and a further 8–12 days for F–I, giving 18–27 days to a default-switch decision. Review B on day 3–5 before committing to a project-wide physics clock. If B fails, continue C independently and time-box a synchronous hook experiment before revising D. With another engineer C can run alongside B. At E, stop and diagnose any failure to distinguish power-on spin from brake lock before booking drivetrain tuning.

**P2 follows measured needs.** If the release course already uses elevation or kerbs, schedule the strip provider and swept footprint after D and require the seam and crest tests on that course before I. Allow 3–5 additional days once the track data contract is available. Otherwise retain the skidpad for approval and defer that work. Budget 1–2 days for rumble after H if hardware review finds weak cues. Revisit yaw assistance only after a recorded failed recovery with adequate steering authority. Defer unsprung masses and tire temperature until a repeatable test identifies a limitation of the simpler model.
