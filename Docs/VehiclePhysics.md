# UnrealTour | The first convincing lap

**Vehicle dynamics design review and implementation plan · Windows · UE 5.9 · Xbox controller**

Prepared against Git revision `58fbe6f`. This is a proposal for the next driving model. The statements about current behavior come from reading the checked-in code. Calculations below are examples with declared assumptions. Performance budgets, acceptance bands, test results we want and parameters to try are proposals. New measurements require a later implementation and test run.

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
| What order should we build and approve it in? | 20–21 |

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

