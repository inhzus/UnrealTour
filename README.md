# UnrealTour

UnrealTour is an Unreal Engine 5.9 driving prototype for Windows. The [SU7 Max model](Tools/Vehicle/SU7.md) uses a provisional [Ultra drivetrain](Docs/UltraRuntime.md) on the 2024 Silverstone Grand Prix circuit. A second selectable car, the [Lamborghini Huracan GT3](Docs/GT3Vehicle/Vehicle.md) (mid-engine 5.2 V10, 6-speed sequential, RWD), can be driven with `-TourCar=GT3`.

## Prerequisites

- Windows 10/11
- Unreal Engine 5.9 (defaults to `C:\Program Files\Epic Games\UE_5.9`; set `UE_ROOT` for a custom installation)
- Visual Studio 2022 with C++ desktop build tools
- Git LFS for the processed vehicle, materials and Silverstone venue. Run `git lfs pull` if a fresh checkout contains pointer files. Gameplay needs no source archives, Blender installation or pre-existing `Saved` files. See the [model credits](CREDITS.md).
- Python 3.14 via [mise](https://mise.jdx.dev/) for the analysis and benchmark scripts in `Tools/` (pinned in `.mise.toml`; run `mise trust`, `mise install` and `mise run python:deps` from the repo root, then `mise exec -- python Tools/<script>.py`).

Close any running UnrealTour game or editor before rebuilding. The car and circuit are spawned at runtime, so press **Play** if you open `UnrealTour.uproject` in the editor directly.

## Python tooling environment

The Python analysis and benchmark scripts under `Tools/` use a Python 3.14 environment managed by [mise](https://mise.jdx.dev/). The repository pins the interpreter in `.mise.toml` and the required packages (`numpy`, `scipy`, `Pillow`) in `Tools/requirements.txt`. From the repository root (or a worktree after `mise trust`):

~~~powershell
mise trust
mise install
mise run python:deps
mise exec -- python Tools/PhysicsBench.py --help
~~~

With mise shims or `mise activate` enabled, plain `python` resolves to the pinned interpreter. Asset-generation scripts under `Tools/Vehicle/` and `Tools/Track/` that import `bpy`/`mathutils` run through Blender's bundled Python (`blender --background --python ...`) rather than the system interpreter.

## Quick Start (Double-Click)

- **Play.cmd** builds the editor module and starts **manual** driving.
- **Run-AutoDrive.cmd** (no arguments) or **DriveAI.cmd** builds the editor module and starts the [racing driver](Docs/UltraRacing.md) with no lap limit or requested speed cap (`-TourAI`).
  - The mouse cursor is shown automatically in AI mode.
  - Press **Esc** or click the red **EXIT [Esc]** button below the lap box to shut down cleanly.
  - **V** cycles views. Hold the right mouse button and drag to look around. Release it to recenter and restore the cursor. The AI retains control of the car. Bounded benchmark laps ignore mouse orbit.
  - An invalid lap, fall or stall shows `RECOVERING`. The racing driver continues without a teleport. If stuck, exit and relaunch.
  - Optional extra flags can be passed to `DriveAI.cmd` from a terminal, for example `DriveAI.cmd -TourCap=120`.

For a level 10 km test strip use `.\Play.cmd -TourStraight`. For the earlier driving model use `-TourLegacy`. The bounded benchmark still selects its original driver unless you pass `-TourAI` directly. See the [combined steering and wheel tests](Docs/ContactAndCornering.md) for the current results and limits during frame stalls.

## Settings (F1 / gamepad Start)

Press **F1** (keyboard) or **Start/Options** (gamepad) in any interactive `Play.cmd` or `DriveAI.cmd` session to open the in-game Settings screen. It covers physics/brake package, assists, brakes/ABS/EBD, steering input feel, camera/FOV/HUD, window/resolution/VSync/FPS/scalability/reflections/clouds, audio mix and a controls/bindings summary. Changes are staged in the menu; **Save & Apply** applies them live and writes `Saved/UserSettings.ini`, **Reset Defaults** stages factory defaults, and **Esc / F1 / B** closes without saving. The file loads automatically on the next `Play.cmd`/`DriveAI.cmd` launch; explicit command-line flags override saved values for that launch. See [Docs/Settings.md](Docs/Settings.md) for the full option/config-key table, precedence, reset instructions and screenshots.

## Main Menu (`Menu.cmd`)

- **Menu.cmd** builds the editor module and opens the in-game main menu: vehicle selection (**Xiaomi SU7 Ultra** and **Lamborghini Huracán GT3**) and paint/livery selection with a live 3D showroom preview, Silverstone circuit information and a live top-down 3D relief map background, then **Start Drive**.
- **Menu.cmd -TourAI** starts AutoDrive after the menu. `Play.cmd -TourMenu` and `DriveAI.cmd -TourMenu` open the same menu. The menu is opt-in: launchers without `-TourMenu` keep the direct quick start, and smoke, probe, lap, photo, straight and bounded AI runs ignore `-TourMenu`.
- Controls: Up/Down or W/S moves focus, Left/Right or A/D (or D-pad) changes the focused selector, Enter/Space/A activates, G or F1 opens Settings, Tab toggles details on Vehicle and Circuit, Esc/B goes back or quits from Home, and the mouse clicks buttons and paint swatches. During manual or interactive AI driving press **M** to return to the menu.
- Selections persist in `Saved/Config/MainMenu.ini` (defaults in `Config/DefaultMenu.ini`; command-line overrides `-TourCar=`, `-TourVehicle=`, `-TourPaint=`, `-TourTrack=`, `-TourVariation=`, `-TourMapView=`). The selected vehicle and paint are applied to the next drive from either launcher.
- `-TourMenuCapture` writes real in-game screenshots to `Saved/MainMenu/` and exits; `-TourMenuBench=5` logs menu frame times. See [Docs/MainMenu.md](Docs/MainMenu.md) for architecture, extensibility, settings integration and evidence.

## GT3 car selection

[Studio and track review](Docs/GT3Vehicle/RefactorAndAestheticPass.md) | [Rebuild the assets](Docs/GT3Vehicle/Pipeline.md) | [Menu integration](Docs/GT3Vehicle/MenuIntegration.md)

Select **Lamborghini Huracán GT3** in the Main Menu (`Menu.cmd`) or pass `-TourCar=GT3` (alias `-TourVehicle=GT3`) to either launcher to drive the Lamborghini Huracán GT3 (Iron Dames #83, CC BY 4.0, model by toddeppe) instead of the default SU7:

```powershell
.\Play.cmd -TourCar=GT3
.\DriveAI.cmd -TourCar=GT3
.\Run-AutoDrive.cmd -Car GT3 -Laps 2 -Headless
```

The GT3 uses the same active physics stack with its own profile (1,300 kg,
42/58 weight split, 470 kW / 570 Nm V10, six-speed automatic sequential
gearbox, RWD with a locking differential, slicks, fixed-wing aero and
race brakes with ABS/EBD but no regen). The HUD shows the car name, gear
1-6, engine rpm and a 8,600 rpm strip; the petrol racing voice follows the
real engine rpm and shifts. `-TourCar=SU7` (the default) is unchanged, and
`-TourPhysicsCompat`/`-TourLegacy` still apply to the SU7 only. See
[Docs/GT3Vehicle/Vehicle.md](Docs/GT3Vehicle/Vehicle.md) for the model,
specs, physics profile, HUD hook notes and validation evidence.

## Driving sound

`Play.cmd` and `DriveAI.cmd` start with a synthesized petrol-style racing six built like a GT race-car machine: two detuned three-into-one exhaust banks with load/RPM-dependent saturation and formants, induction honk, valve and gear-mesh mechanicals, turbo spool/blow-off, shift cut/clunk/rev-match blip, overrun crackle and an ignition-cut limiter. Tyres add stereo roar, squeal, kerb rattle and brake texture; wind uses four filtered stereo bands; short early reflections widen the engine while keeping mono compatibility. **V** changes the camera and the sound perspective. **R** resets the car, battery and sound in manual driving. The D1–D7 indicator and rev strip follow the synthesized shifts. MOTOR shows the faster rear motor's RPM, SOC shows battery charge and signed kW shows battery draw or recovery.

Use `.\Play.cmd -NoTourAudio` or `.\DriveAI.cmd -NoTourAudio` to silence the car. In the game console, set `tour.Audio.Master 0.5` for half gain, or `tour.Audio.Engine 0` to keep only road and wind. The other trims are `tour.Audio.Tires` and `tour.Audio.Wind`. All four accept 0 to 1 and default to 1. See [audio notes and checks](Docs/VehicleAudio.md), the [before/after refinement report with renders and measurements](Docs/AudioEvidence/Report.md), and the [short stereo drive](Docs/SU7-Probe.wav).

## Display and render scale

Both launchers default to borderless fullscreen at desktop resolution. The window is DPI-aware, so Windows text scaling no longer stretches a smaller game image. The scene defaults to 100% scale with TSR anti-aliasing, up to 16× anisotropic filtering and no camera velocity blur. The latter prevents fast wheel rotation from smearing the spokes across the sidewalls and calipers.

Use either launcher with these optional arguments in PowerShell.

~~~powershell
# Render at 125% on each axis, then resolve to desktop resolution
.\Play.cmd '-ExecCmds="r.ScreenPercentage 125"'
.\DriveAI.cmd '-ExecCmds="r.ScreenPercentage 125"'
# Explicit window size for a lighter GPU load
.\Play.cmd -windowed -ResX=1600 -ResY=900
~~~

At 3840×2160, 125% shades 4800×2700 pixels per frame, about 56% more than native. Start at 100% for driving. Add `-TourDisplayInfo` to log `TOUR PIXELS` in `Saved/Logs/UnrealTour.log`. The renderer reports the primary scene and output rectangles on changes and again at frame 60. Use the settled values after startup commands run. TSR history size is a separate setting.

## Manual Driving (`Play.cmd`)

| Action | Xbox | Keyboard and mouse |
| --- | --- | --- |
| Throttle | RT | W |
| Brake | LT | S |
| Steer | Left stick | A / D |
| Toggle manual Ultra corner and braking advice | | B |
| Return to the start | Y | R |
| Cycle close chase, far chase and hood views | | V |
| Look around | Right stick | Hold right mouse button and drag |
| Look back | Hold right-stick click (R3) | Hold C |
| Glance left or right | | Hold Q or E |
| Toggle inspection | B | I |
| Open / close Settings | Start / Options | F1 |
| Orbit in inspection | Right stick | Arrow keys |
| Zoom in inspection | | Page Up / Page Down |
| Show model credits with the HUD visible, including during AutoDrive | | Hold K |
| Return to the main menu | | M |
| Quit standalone | | Esc |

In close and far chase, you can orbit a full circle. Release the mouse button or center the stick to spring back behind the car. In hood view the camera turns in place and rises to clear the SU7 roof when you look back. Glances switch immediately while held and restore your driving view on release.

The Ultra corner panel estimates an entry speed from the surveyed radius, current lateral position and available tire grip. L and R indicate turn direction. Brake on the straight when BRAKE appears and release progressively before turning. This estimate includes reaction time. It cannot account for every line or surface change. It never changes steering or pedals. Tap A/D for small changes and hold for more lock. Keyboard B toggles advice for this drive. Controller B still enters inspection.

Manual circuit drives save car state and normalized demands locally at up to 10 Hz in `Saved/Manual/drive.csv`. Armco contacts and resets add events. The file rotates at about 4 MiB and at the next start, retaining one `previous.csv`. No raw keyboard events are stored. See the [manual comparison](Docs/ManualCornering.html) for tests and limits.

Start on Hamilton Straight and follow the right-hander at Abbey. A clockwise lap of the [Silverstone GP circuit](Tools/Track/README.md) measures 5,890.92 m. Crossing the road edge invalidates that lap. A reset preserves your session best. Inspection hides the HUD and leaves the car live, so brake first. See [credits](CREDITS.md) for the model attributions.

## Camera and profile checks

TSR now retains up to 32 samples to reduce shimmer on thin trackside geometry. See the [render stability report](Docs/Rendering/RenderQualityReport.md) for the stationary and moving capture check.

For a repeatable moving wheel check, run `.\Play.cmd -TourSequence -benchmark -UseFixedTimeStep -FPS=60`. This development check uses the player controller to accelerate and glance to both sides. It saves 29 frames in `Saved/Screenshots/WindowsEditor` and exits. Frames 120 and 150 show stationary wheels, 210–215 and 240–245 show low speed, and 476–481 and 508–513 show high speed. Keep the same 60 Hz simulation step across comparisons. Run `.\DriveAI.cmd -TourMeasure -benchmark -UseFixedTimeStep -FPS=60` separately for 300 timed frames after a 100-frame warmup.

To check mouse capture on a real game window, run the following with either launcher. Keep the game in focus until the test exits. The test sends right-button and relative motion events through Slate, checks the first click after capture loss, rotates more than one turn in each chase view, releases and checks recentering. It also checks that the AI cursor is freed. Physical mouse hardware and operating system focus changes are outside the test.

~~~powershell
.\Play.cmd -benchmark -UseFixedTimeStep -FPS=60 '-ExecCmds="Automation RunTests UnrealTour.Camera.PointerDrag;Quit"' '-TestExit="Automation Test Queue Empty"'
~~~

Use **V** during manual driving or AutoDrive to change views. For repeatable photos, run the following in PowerShell from the project root after building.

```powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor.exe'
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourPhoto -TourSide -Sample=38 -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Scalability 3"
```

`Saved/Screenshots/WindowsEditor` receives the rear driving view, front and rear three-quarter views, then left and right profiles under matched lighting. The first three shots use the requested track sample. The profiles use a fixed mark at 3,800 m in Becketts. Omit `-TourSide` to finish with a wide overview instead.

Add `-TourDetails` to the command with `-TourSide` for three more frames. The straight rear view shows the diffuser and wing mounts. The low rear three-quarter view on the start straight shows the paint, glazing and dry road sheen. The head-on view shows the lamps and front fascia.

For comparison with the SU7 Ultra photographs, add `-TourReference` alongside `-TourSide -TourDetails`. The left profile, right profile and straight rear use estimated full-frame equivalent lenses of 80, 33 and 104 mm respectively. Omit this option for repeatable comparisons with the original track cameras.

To test manual look controls through the player controller and capture nine HUD views, run the standalone input test at its fixed 60 Hz step. Omit `-TourLookShots` to skip screenshots.

```powershell
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -TourLookShots -ExecCmds="Scalability 3,Automation RunTests UnrealTour.Camera.LookInput;Quit" -TestExit="Automation Test Queue Empty"
```

For moving shots, run `.\Run-AutoDrive.cmd -ExistingBuild -Laps 1 -Shots 25,3720,5510` to capture Hamilton Straight, Becketts and Club. To calculate average rendered FPS, divide 1000 by the mean `wall_ms` after skipping the initial zero row in `telemetry.csv`. Screenshot capture time contributes to that average. The `-Hz` option sets the simulation step.

## Autonomous Driving CLI (`Run-AutoDrive.cmd`)

Passing any argument to **Run-AutoDrive.cmd** invokes **Tools/AutoDrive.ps1** non-interactively (using `-nullrhi` when `-Headless` is set, or `-RenderOffscreen` when rendered — no visible window is opened). Bounded CLI runs never hide a reset: any off-track invalidation, chassis hit, wheel contact loss, missing screenshot, or lap timeout fails the run.

### Parameters

| Parameter | Default | Allowed / Notes |
| --- | --- | --- |
| `-Laps` | `2` | Integer `1..1000`. Number of clean laps required. |
| `-TimeoutSeconds` | `600` | Integer `1..86400`. Wall-clock timeout for the game process. |
| `-Hz` | `60` | `30`, `60`, or `120`. Fixed simulation timestep (`-benchmark -UseFixedTimeStep -FPS=<Hz>`). |
| `-CapKph` | `173` | Integer `100..173`. Maximum AI target speed in km/h. |
| `-Car` | `SU7` | `SU7` or `GT3`. Adds `-TourCar=<Car>` to the game launch (GT3 uses its own physics profile). |
| `-Output` | Auto timestamp | Path to a **new** directory (must not already exist). Defaults to `Saved\AutoDrive\yyyyMMdd-HHmmss-fff`. |
| `-Shots` | `150,800,1800,2500` (rendered) | Comma-separated station metres along lap 1 (`^\d+(,\d+)*$`, within `0..5890`). Rendered mode only. |
| `-Headless` | Off | Runs with `-nullrhi` for fastest physics/telemetry verification. Cannot be combined with `-Shots`. |
| `-ExistingBuild` | Off | Skips `Build.cmd` and reuses `Binaries\Win64\UnrealEditor-UnrealTour.dll`. |

### Fresh Output Directories

Every CLI run requires a fresh output directory and refuses to overwrite an existing one:

- Omit `-Output` to auto-create `Saved\AutoDrive\<yyyyMMdd-HHmmss-fff>`.
- Pass `-Output "<path>"` with a directory that does **not** exist yet (quote paths containing spaces). If the directory already exists, `Tools/AutoDrive.ps1` throws immediately with exit code `1` and leaves the existing directory untouched.
- Each run writes:
  - `summary.json` — structured run result, settings, lap times, error/speed metrics, screenshot paths, and `unavailable` telemetry fields (`gear`, `handbrake`, `longitudinal_slip_ratio`, `health`, `wear`, `damage`, `gpu_ms`). Also printed to stdout.
  - `telemetry.csv` — per-tick simulation time, `dt_ms`, `wall_ms`, station, lateral offset, pose, speed/target speed, inputs, wheel contacts, slip, lap validity, hits, and capture markers.
  - `game.log` — full Unreal Engine log for the run.
  - `build.log` — `Build.cmd` output (when `-ExistingBuild` is omitted).
  - `station-XXXXm.png` — `1600x900` offscreen PNGs at each requested `-Shots` station (rendered runs only).

### Exit Codes

| Exit Code | `summary.json` `status` | Meaning |
| --- | --- | --- |
| `0` | `passed` | Game exited `0`, logged `TOUR AI PASS laps=<Laps>`, completed all laps with zero hits/contact loss/recoveries, and produced every requested screenshot. |
| `1` | `failed` | Invalid arguments, existing `-Output` directory (aborts before creating `summary.json`), missing UE 5.9 executable or project DLL, build failure, `-Headless` combined with `-Shots`, telemetry write error, or failed AI lap criteria. |
| `124` | `timeout` | Exceeded `-TimeoutSeconds`. Only that launch's process handle is terminated; `summary.json` records `status: "timeout"` and `exit_code: 124`. |

## Test Examples

Run these from the repository root in PowerShell or `cmd.exe` (using `-ExistingBuild` after running `Build.cmd` once):

```powershell
# 1. Core build, editor tests, Smoke, Probe, LapTest and two racing laps (headless)
.\Check.cmd
.\Check.cmd -ExistingBuild

# 2. Fixed-timestep sweep across 60 / 120 / 240 Hz (headless)
.\Measure.cmd

# 3. Headless 2-lap AutoDrive baseline (auto-creates a fresh timestamped output folder)
.\Run-AutoDrive.cmd -Laps 2 -Hz 60 -Headless -ExistingBuild

# 4. Speed-capped headless run with an explicit fresh output path containing spaces
.\Run-AutoDrive.cmd -Laps 2 -Hz 60 -CapKph 110 -Headless -ExistingBuild -Output "Saved\AutoDrive\Cap 110 Run"

# 5. Offscreen rendered 1-lap run with custom 1600x900 station screenshots (no visible window)
.\Run-AutoDrive.cmd -Laps 1 -Hz 30 -Shots 160,205,350,1400,2250 -ExistingBuild -Output "Saved\AutoDrive\Rendered Run"

# 6. Verify timeout handling (expected exit code 124, summary.json status = "timeout")
.\Run-AutoDrive.cmd -Laps 2 -TimeoutSeconds 1 -Headless -ExistingBuild -Output "Saved\AutoDrive\Timeout Check"
echo $LASTEXITCODE

# 7. Verify fresh-output guard rejects an existing directory (expected exit code 1)
.\Run-AutoDrive.cmd -Laps 1 -Headless -ExistingBuild -Output "Saved\AutoDrive\Rendered Run"
echo $LASTEXITCODE
```

### Isolated Offscreen Exit & Manual Startup Tests

Three `ClientContext` Unreal automation tests in `Source/UnrealTour/TourAutoDriveTests.cpp` exercise the real `FSceneViewport` -> `UGameViewportClient` -> `APlayerController` -> `AHUD` / `ATourDriver` input and shutdown paths offscreen without opening visible windows or injecting OS input:

```powershell
$ueRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$ue = Join-Path $ueRoot 'Engine\Binaries\Win64\UnrealEditor.exe'
$proj = (Resolve-Path .\UnrealTour.uproject).Path

# AI Escape exit + clean shutdown (also verifies -TourCap in unlimited -TourAI mode)
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourAI -TourCap=120 -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ExitEsc" -abslog="$PWD\Saved\Logs\VerifyExitEsc.log"

# AI clickable EXIT HUD hitbox (rejects outside click, exits on button click) + clean shutdown
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourAI -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ExitButton" -abslog="$PWD\Saved\Logs\VerifyExitButton.log"

# Normal manual startup without AI (no auto inputs, no cursor/hitbox, ExitAutoDrive guard) + manual Esc quit
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ManualStartup" -abslog="$PWD\Saved\Logs\VerifyManualStartup.log"
```

Each test exits `0` and logs `TOUR VERIFY <TestName> PASS` along with `LogExit: Game engine shut down` and `LogExit: Exiting.`.

**Coverage boundary:** These offscreen tests verify in-engine Slate viewport key/mouse routing, HUD hitbox geometry and click dispatch, manual-mode isolation, and clean engine shutdown. They do **not** replace manual live-window checks for OS window focus/activation, physical hardware mouse hover styling on a visible Win32 window, Windows DPI scaling quirks, or interactive double-click UX from Explorer.

## Troubleshooting

- **Unreal Engine 5.9 not found**: Set `UE_ROOT` to your UE 5.9 installation directory (the folder containing `Engine\Binaries\Win64\UnrealEditor.exe`), then rerun.
- **Build failed or DLL locked**: Close any running `UnrealTour` window or Unreal Editor process before building. Inspect the console output or `<output>\build.log`. If C++ sources have not changed, pass `-ExistingBuild`.
- **`Choose a new output directory. Already exists at ...` (exit code `1`)**: Pass a new `-Output` path or omit `-Output` so `AutoDrive.ps1` generates a fresh timestamped folder under `Saved\AutoDrive\`.
- **`Screenshots require rendering. Omit -Headless.` (exit code `1`)**: `-Shots` requires GPU rendering (`-RenderOffscreen`). Remove `-Headless` to capture PNGs, or omit `-Shots` for headless runs.
- **Timeout (exit code `124`)**: Increase `-TimeoutSeconds`, reduce `-Laps`, use `-Headless` when screenshots are not needed, or lower `-Hz` to `30` for offscreen rendered runs. First-time shader compilation can also extend startup time.
- **Benign `HttpListener unable to bind to 127.0.0.1:8000` / MCP errors in logs**: Occurs if another Unreal Editor or local service holds port `8000`; does not affect AutoDrive runs or test results.
- **Interactive AI window ignores driving keys or needs focus to exit** — AI controls the car. Use **V** and right-drag for the camera. Click inside the game window to regain focus, then press **Esc** or click **EXIT [Esc]**.
- **Opening `UnrealTour.uproject` directly in the Editor**: The car and circuit spawn at runtime, so press **Play**. AutoDrive only activates in standalone `-game` sessions launched with `-TourAI` or `-TourAILaps=N`, never in Editor/PIE.

## Development

- **Progress.cmd** refreshes local worktree changes, the most recent commit and build timestamps. Press `Q` to close. It reads disk state, so it cannot tell whether an agent is thinking.
- **Check.cmd** compiles and checks eleven editor tests covering sound, cameras, instruments, controls, power, racing, track and vehicle geometry. `UnrealTour.Audio.Bench` also writes deterministic 48 kHz sound renders to `Saved\AudioEvidence\Latest\`; `Tools/Audio/Measure-Audio.ps1` measures loudness, peaks, DC, stereo width and spectral bands (see `Tools/Audio/README.md`). It then runs headless smoke, lane change, LapTest and two consecutive racing laps. Inspect `Automated.log`, `Smoke.log`, `Probe.log`, `LapTest.log` and `AutoDrive.log` in `Saved\Logs`.
- **Physics references** include the [original prototype review](Docs/VehiclePhysics.md), [SU7 Ultra plan](Docs/VehiclePhysicsPlan.md), [shaft calibration](Docs/UltraCalibration.md) and [combined contact and steering results](Docs/ContactAndCornering.md).
- **Tools/CreateSurfaces.py** regenerates the shared materials via the Unreal Python commandlet. The generated assets are tracked with Git LFS.
- **Source layout**: Car and track geometry live in `Source/UnrealTour/Vehicle` and `Source/UnrealTour/Track`. `TourMode.cpp` owns the single-player session, camera, chassis forces, manual/AI controls, and exit handling; `TourDisplay.cpp` draws the HUD and clickable AI `EXIT` hitbox; `TourRecording.cpp` writes `telemetry.csv` and station screenshots; `TourAutoDriveTests.cpp` contains the isolated offscreen `ClientContext` exit and manual-startup tests; `TourDrive.h` contains grip and timing math.

The first build uses a simplified tire force curve and power-limited rear drive. The chassis uses Chaos with substepping enabled. Wheel force sampling runs at the game tick rate. This is an early handling prototype without a gearbox, reverse, detailed wheel slip dynamics or audio.
