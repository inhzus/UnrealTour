# Vehicle selection and showroom contract

Read `TourVehicleRegistry::All()` in catalogue order. Persist the stable
`Id`, resolve imported strings with `Find()` and pass `-TourCar=<Id>` at
launch. Missing or unknown selections use the first entry, SU7. A live switch
requires a new body and driver. The current selector reads the command line.

| UI field | Source | GT3 value |
|---|---|---|
| Name / compact label | DisplayName / ShortName | Lamborghini Huracan GT3 / HURACAN GT3 |
| Class / drive | Category / Drivetrain | GT3 / RWD |
| Finish | TourMenu::GetPaint | Iron Dames #83 by default, six optional finishes |
| Simulation inputs | MassKg, PeakPowerW, PeakTorqueNm | 1,300 kg, 470.7 kW, 570 Nm |
| Geometry | LengthM, WidthM, HeightM, WheelbaseM | 4.66, 2.05, 1.17, 2.65 m |
| Attribution | CreditLine, SourceUrl, Adaptation | Show all three in credits |

Model identifies the catalogue vehicle. Kind selects the physics family.
Only show combustion engine speeds and ratios for a compatible powertrain.
SU7 power and torque are simulation values, including the sum of stall
torques across three motors. See [published versus simulated specs](Vehicle.md#physics-implementation)
and [sources](References.md) before labelling values as manufacturer data.

## Static preview

For a GT3 preview independent of the running pawn, use the entry's
`AssetPath(TEXT("SM"), TEXT("Shell"))` and the same helper with Wheel
or Brake plus corner index 0..3 (FL, FR, RL, RR). Mount both at
`GT3Layout.Hub(I)` in centimetres. Steer both and spin only the wheel.
The root is 50 cm above the road. Frame the body centre at +34.5 cm along
local X (BodyCentreCm). Allow 2.19 m across mirrors and 1.57 m for the antenna.
For a thumbnail use [front three-quarter](renders/front34.jpg). Keep soft
side illumination on the wheel faces and a long reflection over the shoulders.
Use `ATourCarBody::SetPaintVariant` to replace the magenta base and matching
wing lettering through the BODY material mask. Keep the other slots intact.
See [paint IDs and persistence](../MainMenu.md#paint-variants).

[Compare all seven finishes](comparisons/paint.jpg) from two angles in the
showroom and in daylight at Silverstone. Blu Abissale and Verde Smeraldo show
the shoulder reflections especially well. Arancio Corsa offers the strongest
contrast with the black graphics.

For the live car read `ATourDriver::Vehicle()` after BeginPlay. The loaded
body supplies that entry even if GT3 mesh loading fell back to SU7.
Use the BRAKELIGHT dynamic instance for brake intensity. Keep showroom-only
lights out of the track actor.

## Adding another car

Add an EKind, a layout and an entry in TourVehicleRegistry.cpp, with unique
aliases, credited artwork, validated SI data and camera framing. Select the
matching physics family and explicitly set different drivetrain parameters.
Extend the body assembly for the new layout and asset convention, plus the
planner and telemetry if the drivetrain is new. Update the AutoDrive allowlist,
catalogue count and alias tests. Verify slots, axle signs, floor contact,
launch, braking and two laps before exposing the entry.
