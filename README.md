# UnrealTour

Open **Play.cmd** on Windows to build and run the current project in a separate game window. UE 5.9 and the VS 2022 C++ tools are required. Set UE_ROOT for a non-default installation. Close the game before rebuilding. The two actors are created at runtime, so press Play in the editor to see them if you open UnrealTour.uproject instead.

## Driving

| Action | Xbox | Keyboard |
| --- | --- | --- |
| Throttle | RT | W |
| Brake | LT | S |
| Steer | Left stick | A / D |
| Return to the start | Y | R |
| Toggle inspection | B | C |
| Orbit in inspection | Right stick | Arrow keys |
| Zoom in inspection | | Page Up / Page Down |
| Quit standalone | | Esc |

Start from the grid and follow the right-hand bend. A full clockwise circuit as seen on the map with +X up and +Y right counts as a lap. Crossing the edge invalidates that lap. A reset preserves your session best. Inspection hides the HUD and leaves the car live, so brake first.

## Development

- **Progress.cmd** refreshes local worktree changes, the most recent commit and build timestamps. Press Q to close. It reads disk state, so it cannot tell whether an agent is thinking.
- **Check.cmd** compiles, runs the three UnrealTour automation tests and runs an unattended acceleration and braking check. Use `Check.cmd -ExistingBuild` to test a loaded module without rebuilding it. Inspect Saved/Logs/Automated.log and Smoke.log for details.
- **Tools/CreateSurfaces.py** regenerates the shared materials via the Unreal Python commandlet. The generated assets are tracked with Git LFS.
- The car and track geometry are generated in Source/UnrealTour/Vehicle and Source/UnrealTour/Track. TourMode.cpp owns the single-player session, camera, chassis forces and controls. TourDrive.h contains the grip and timing calculations.

The first build uses a simplified tire force curve and power-limited rear drive. The chassis uses Chaos with substepping enabled. Wheel force sampling runs at the game tick rate. This is an early handling prototype without a gearbox, reverse, detailed wheel slip dynamics or audio.
