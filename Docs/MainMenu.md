# Main Menu, Vehicle Selection and Live 3D Track Map

UnrealTour now has an in-game main menu rendered by the game's real HUD
(`ATourDisplay` canvas UI) over a live 3D scene. The menu offers vehicle and
paint selection with a rotating 3D showroom preview, Silverstone circuit
information with a selectable layout row, and a live top-down 3D relief map of
the surveyed Silverstone layout that animates continuously. Everything is
driven by the existing project data (`TourCircuit::FLayout`, `Silverstone.inl`,
`TourUltra::FSpec`/`FMotor`, `ATourCarBody` and `M_Car`, `M_Coachwork`).

![Default menu: live 3D Silverstone relief map and 3D showroom preview](MainMenu/menu-01-default.png)

| State | Screenshot |
| --- | --- |
| Default: Lightning Yellow, Orbit view, Start Drive focused | [menu-01-default.png](MainMenu/menu-01-default.png) |
| Space Silver selected, Paint row focused | [menu-02-paint-silver.png](MainMenu/menu-02-paint-silver.png) |
| Obsidian Black, Top-Down map view, Circuit row focused | [menu-03-track-topdown.png](MainMenu/menu-03-track-topdown.png) |
| Lightning Yellow, Cinematic map view, Map View row focused | [menu-04-cinematic.png](MainMenu/menu-04-cinematic.png) |
| 3840x2160 capture (JPEG) | [menu-4k-default.jpg](MainMenu/menu-4k-default.jpg) |

The 1600x900 PNGs and the 4K JPEG were captured in the real standalone game
process (`UnrealEditor.exe ... -game -RenderOffscreen -TourMenu -TourMenuCapture`)
through the engine's screenshot request; they are not offline or tool renders.

## Opening, bypassing and automation

| Command | Result |
| --- | --- |
| `Menu.cmd` | Builds and opens the main menu. **Start Drive** begins manual driving. |
| `Menu.cmd -TourAI` | Opens the main menu; **Start Drive** begins interactive AutoDrive. |
| `Play.cmd -TourMenu` | Same as `Menu.cmd` (manual after Start). |
| `DriveAI.cmd -TourMenu` | Same as `Menu.cmd -TourAI`. |
| `Play.cmd` / `DriveAI.cmd` without `-TourMenu` | Unchanged direct quick start; no menu, but the persisted paint selection is still applied. |
| Press **M** while manual or interactive AI driving | Tears the drive down cleanly and reopens the menu. |

`Menu.cmd` is the only new launcher; `Play.cmd` and `DriveAI.cmd` are untouched
and forward extra arguments after their fixed flags. All existing command-line
flags and tests are preserved. The menu is strictly opt-in with `-TourMenu` and
is ignored when any existing test, photo or bounded benchmark flag is present:
`-TourSmoke`, `-TourProbe`, `-TourLapTest`, `-TourPhoto`, `-TourStraightTest`,
`-TourSequence`, `-TourLookShots`, `-TourMeasure`, `-TourGroundCheck`,
`-TourC4Replay`, `-TourKestrel` or `-TourAILaps=N` (N > 0). `Check.cmd` passes
none of these with `-TourMenu`, so every existing test runs its direct grid
start unchanged.

### Menu command-line hooks

| Flag | Purpose |
| --- | --- |
| `-TourMenu` | Open the main menu in a standalone `-game` session (not editor/PIE). |
| `-TourNoMenuSave` | Read config/CLI but never write `Saved/Config/MainMenu.ini` (used by tests and captures). |
| `-TourMenuCapture` | Scripted real in-game screenshot capture: default, Space Silver/Paint focus, Obsidian Black/Top-Down/Circuit focus, Cinematic/Map View focus; exits when done and never saves config. |
| `-TourMenuShotDir=<dir>` | Output folder for capture shots (default `Saved/MainMenu`). |
| `-TourMenuBench=<seconds>` | Warm up 45 frames, then log `TOUR MENU BENCH seconds=.. frames=.. avgMs=.. p99Ms=.. fps=.. viewport=WxH` after the sample window and exit. Combine with `-ExecCmds="t.MaxFPS 0"` to remove the 120 FPS cap. |
| `-TourVehicle=`, `-TourPaint=`, `-TourTrack=`, `-TourVariation=`, `-TourMapView=` | Highest-precedence selection overrides (IDs are case-insensitive). |
| `-TourMenuNoCapture` | Diagnostic: skips the showroom render-target update to measure its cost. Not needed for normal use. |

Reproduce the screenshots in PowerShell from the repository root:

```powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor.exe'
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 `
  -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding `
  -TourMenu -TourMenuCapture -TourNoMenuSave -abslog="$PWD\Saved\Logs\MenuCapture.log"
# 4K capture into Saved/MainMenu4K
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=3840 -ResY=2160 `
  -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding `
  -TourMenu -TourMenuCapture -TourNoMenuSave "-TourMenuShotDir=$PWD\Saved\MainMenu4K"
```

## Controls

The menu works with keyboard, mouse and gamepad. The navigation order is:
Vehicle -> Paint -> Circuit -> Layout -> Map View -> Start Drive -> Settings ->
Quit (default focus is **Start Drive**).

| Action | Keyboard | Mouse | Gamepad |
| --- | --- | --- | --- |
| Move focus between rows | Up/Down or W/S | - | D-pad Up/Down |
| Change focused selector (vehicle, paint, circuit, layout, map view) | Left/Right or A/D | `<` / `>` arrows, paint swatches | D-pad Left/Right, LB/RB (vehicle/circuit) |
| Activate focused row (Start/Settings/Quit, or cycle a selector) | Enter or Space | Click button | A (bottom face button) |
| Focus Start Drive and activate | - | Click **Start Drive** | Start (Special Right) |
| Jump between vehicle and circuit columns | Tab | - | - |
| Open Settings (hook, see below) | G | Click **Settings** | - |
| Quit game | Esc | Click **Quit** | B (right face button) |
| Back to menu while driving | M | - | - |

On-screen hints repeat the keyboard/gamepad/mouse controls along the bottom bar
and the panel footers.

## File map

### Added

| File | Role |
| --- | --- |
| `Menu.cmd` | Launcher: builds and starts the game with `-TourMenu`. |
| `Config/DefaultMenu.ini` | Shipped menu defaults (`[MainMenu]` selections, `[Settings] Command`). |
| `Source/UnrealTour/Menu/TourMenuModel.h/.cpp` | Pure, world-free registry (vehicles, paints, tracks, variations, map views), state machine, config read/write and precedence. |
| `Source/UnrealTour/Menu/TourMenuMap.h/.cpp` | Pure geometry builder: converts `TourCircuit::FLayout` into `FTrackVisualData` and a sectioned `FMapMesh` (terrain, skirt, road, kerbs, emissive lines, gantry, trees, pulse path, table). |
| `Source/UnrealTour/Menu/TourMenuStage.h/.cpp` | `ATourMenuStage` actor: procedural mesh sections + materials, orthographic camera animation, animated lap pulse, showroom scene, `ATourCarBody` preview and `SceneCaptureComponent2D` render target. |
| `Source/UnrealTour/Menu/TourMenuUI.h/.cpp` | Canvas menu drawing (`ATourDisplay::DrawMainMenu`), hitbox routing (`ATourDisplay::HandleMenuHitBox`), settings hook (`TourMenu::SetSettingsHook` / `OpenSettings`). |
| `Source/UnrealTour/Menu/TourMenuTests.cpp` | Editor automation tests `UnrealTour.Menu.Registry`, `.State`, `.Config`, `.Map`. |
| `Source/UnrealTour/Menu/TourMenuGameTests.cpp` | ClientContext in-game test `UnrealTour.Menu.Flow` (real HUD, stage, camera, input, drive start, M round-trip). |
| `Docs/MainMenu.md`, `Docs/MainMenu/*` | This document and evidence screenshots. |

### Changed

| File | Change |
| --- | --- |
| `Source/UnrealTour/TourMode.h/.cpp` | `BeginPlay` split into menu opt-in + `InitDrive()`; added `EnterMenu`, `StartDriveFromMenu`, `TickMenu`, `ApplyMenuCamera`, menu action helpers, `M` key return-to-menu, paint application in `InitDrive`, `Camera` ortho handling in `CalcCamera`, and the `bMenuOverlay` integration guard. No physics, AI, audio, replay or telemetry logic was changed. |
| `Source/UnrealTour/TourDisplay.h/.cpp` | Menu draw/click hooks in `DrawHUD`/`NotifyHitBoxClick`; manual and AI hint bars gained `M Menu`. Driving HUD unchanged. |
| `Source/UnrealTour/Vehicle/TourCarBody.h/.cpp` | Added `SetPaintVariant(Color, Metallic, Roughness)` and a cached `PaintMaterial` MID pointer for the Paint finish. Geometry and existing material setup untouched. |
| `Check.cmd` | Test-name list now also requires `Menu.Config`, `Menu.Map`, `Menu.Registry`, `Menu.State`. |
| `README.md` | Short Main Menu section and `M` key row. |

## Vehicle selection and paint variants

The registry currently holds one vehicle entry (`su7-ultra`), matching the one
car model in the project:

| Field | Value | Source |
| --- | --- | --- |
| Name | Xiaomi SU7 Ultra | `ATourCarBody` / `Tools/Vehicle/SU7.md` |
| Category | Electric hyper-saloon | - |
| Drivetrain | Tri-motor AWD (1 front + 2 rear, torque vectoring) | `TourUltra::FrontMotor`, `RearMotor` |
| Peak / rated power | 1,330 kW / 600 kW | `FSpec::PeakW`, `FSpec::RatedW` |
| Motor power | 1,138 kW (288 + 2 x 425 kW) | `FrontMotor.PeakW`, `RearMotor.PeakW` |
| Combined torque | 1,770 N m (500 + 2 x 635 N m) | `FrontMotor.StallNm`, `RearMotor.StallNm` |
| Mass (curb + driver) | 2,435 kg | `FSpec::Mass` |
| 0-100 km/h | 2.39 s | 120 Hz simulation, `Docs/UltraRuntime.md` / `Docs/IntegratedSU7.md` |
| Top speed | 362 km/h | 120 Hz runway peak, `Docs/IntegratedSU7.md` |
| Battery | 90 kWh usable, 96% initial SOC | `FSpec::UsableJ`, `FBattery::Soc` |

The UI labels the 0-100 and top-speed figures as project simulation estimates.

### Paint variants

Paint variants are real supported variants: each recolours the shared Paint
finish on the coachwork material (body paint and the paint-coloured livery
stripes) through `ATourCarBody::SetPaintVariant`. The livery decals, carbon,
wheels and calipers are unchanged.

| ID | Name | Finish parameters |
| --- | --- | --- |
| `lightning-yellow` | Lightning Yellow (default) | original `Finishes[Paint]` colour (1.0, 0.44, 0.003), metallic 0.36, roughness 0.16 |
| `space-silver` | Space Silver | (0.44, 0.47, 0.52), metallic 0.86, roughness 0.20 |
| `pearl-white` | Pearl White | (0.86, 0.86, 0.83), metallic 0.22, roughness 0.17 |
| `obsidian-black` | Obsidian Black | (0.016, 0.018, 0.024), metallic 0.62, roughness 0.12 |

The selected paint is applied to both the showroom preview and the spawned
drive body in `InitDrive()`, including direct `Play.cmd` / `DriveAI.cmd`
launches without the menu.

### Extending vehicles

1. Add an `FVehicleEntry` to `BuildVehicles()` in `TourMenuModel.cpp` with a
   stable lowercase ID, UI text, numeric stats and `Paints` entries.
2. The carousel, preview swatches, stats tiles and config persistence pick it
   up automatically. Paint swatch widths are computed from `Paints.Num()`.
3. A genuinely new car model also needs body/physics wiring: `ATourCarBody`
   currently builds the SU7 static-mesh body (or the procedural fallback) and
   `InitDrive()`/`TourMode` always use `SU7Layout` and the `TourUltra` envelope.
   Add body selection keyed by the vehicle ID in `ATourCarBody`/`InitDrive()`
   before exposing the entry to players; the menu registry deliberately does
   not list unsupported cars.

## Track selection

| Field | Silverstone value | Source |
| --- | --- | --- |
| ID | `silverstone-2024-gp` | registry |
| Name / region | Silverstone Circuit, Northamptonshire, UK | - |
| Layout variation | `gp-2024` "2024 Grand Prix" (only surveyed variation) | `TourCircuit::FLayout` |
| Length | 5.891 km (5,891.0 m computed from the 2,946 sample loop) | `CircuitLayout.cpp` / `Silverstone.inl` |
| Corners | 18 numbered bends, 15 named complexes (Abbey to Club) | `FLayout::Bends` |
| Width | 12.38-17.18 m full width | surveyed half-widths 6.19-8.59 m |
| Samples | 2,946 | `TourCircuit::Samples` |
| Sectors | 3, split at `FTourTelemetry::SplitOne/Bins` (178/600) and `SplitTwo/Bins` (419/600) | `TourDisplay.h` |
| Layout source | `Tools/Track/BuildSilverstone.py` -> `Source/UnrealTour/Track/Silverstone.inl` | documented in `Tools/Track/README.md` |

The right panel shows length, corner count, sector count, the layout row,
description, region, the 18 bend labels (`T01`..`T18`, matching the in-game
brake-cue turn numbers), a sector/start/turn legend and the map-view selector.

### Extending tracks

1. Add an `FTrackEntry` to `BuildTracks()` in `TourMenuModel.cpp`: stable ID,
   info fields, `SampleCount`, `BendLabels` and one or more `Variations`.
2. Add a layout provider branch in `BuildTrackVisualData()` (`TourMenuMap.cpp`)
   that fills `FTrackVisualData` in display space (1:100: 1 real metre =
   1 display centimetre, points centred on the map origin) with visual half
   widths, bend ranges and apex samples. `FTrackVisualData` is entirely
   data-driven: the renderer, corner markers, kerbs, start gantry, pulse path,
   terrain fit and camera framing all come from it. The `UnrealTour.Menu.Map`
   test builds a synthetic oval through the same path to prove the renderer
   accepts new layouts.
3. `ATourMenuStage::ApplyState()` compares the selected track and variation IDs
   and rebuilds the relief mesh (`RebuildCount` increments), so changing the
   selected map visibly replaces the 3D background.
4. Gameplay currently has one circuit: `ATourTrack`, `CircuitLayout`,
   `ATourMode::InitDrive()` and `TourRoute` are wired to Silverstone. Adding a
   second drivable track requires the matching track/collision/route builder
   and a track selector in `StartDriveFromMenu()`; until then the registry has
   one track and one variation and the selected ID is persisted and logged.

## How the 3D top-down track background is built

### Real data -> tabletop relief model

- `BuildTrackVisualData()` reads `TourCircuit::FLayout` from the surveyed
  `Silverstone.inl` (2,946 centreline rows, per-sample half widths, 18 bends).
  Coordinates are centred and scaled to a 1:100 diorama (1 real metre = 1 cm;
  the circuit is about 19.7 m x 14.9 m on the virtual table).
- Visual road half-widths are the surveyed half-widths multiplied by
  `MapWidthExaggeration = 2.2` so the ribbon reads clearly at full-map scale
  while keeping the real width variation (12.4-17.2 m becomes clearly varying
  ribbon width). The layout shape, bend positions and sector fractions are
  unmodified survey data.
- **Elevation**: the Silverstone survey is flat, so the diorama applies a
  cosmetic analytic relief `MapHeightAt(x, y)` (about +/-33 display-cm over
  the tile) and drapes the track ribbon, terrain and trees over it. This is
  purely visual; physics remains flat.
- `BuildTrackMapMesh()` produces five mesh sections uploaded to one
  `UProceduralMeshComponent`:
  1. **Ground** (`M_Car` matte MID, vertex-coloured): 120 x ~100 terrain grid
     conformed to the circuit corridor (terrain meets the road edge 1.9 cm
     below the road surface), turf/field/mown-verge colour variation, extruded
     diorama skirt with soil/slate strata, and 74 deterministic low-poly
     parkland trees grouped in the same matte material.
  2. **Road** (`M_Car` glossy clear-coat MID): 5-station asphalt ribbon per
     sample with per-sample shading, 2.4 cm road slab sides, and the dark
     glossy studio table disc under the diorama.
  3. **Kerbs** (`M_Car` MID): raised red/white alternating blocks every three
     samples inside each bend range (plus 3 samples before/after), on both
     sides, with outer faces.
  4. **Lines** (`M_Car` emissive MID, Glow 2.4): 1.95 cm sector-coloured edge
     lines (S1 ice, S2 amber, S3 mint), dashed centre line, white sector gate
     bars at the two split bins, 10 x 2 start/finish checker, 18 floating gold
     octahedral corner-apex markers on the outside of each bend, the emissive
     strip under the start gantry and the thin cyan rim ring on the table.
  5. **Accents** (`M_Car` metallic MID): start/finish gantry with two pylons
     and a beam across the track.
- All quad/triangle windings are oriented with `FMeshSection::QuadFacing` /
  `TriFacing` so front faces agree with the authored normals. `M_Car` is
  two-sided and flips back-face normals; unoriented terrain rendered black
  before this check.
- **Animated lap pulse**: `FMapMesh` also stores a 737-point centreline path
  with arc length and widths. `ATourMenuStage::UpdatePulse()` keeps a fixed
  28-quad ribbon on a separate procedural mesh and updates positions/colours
  each frame (`UpdateMeshSection`) so a warm-white comet (7.5% of the lap,
  16 s per lap) sweeps continuously around the circuit with a sine envelope
  and tapered width.

### Orthographic camera over the map

- The pawn's own `UCameraComponent` is switched to
  `ECameraProjectionMode::Orthographic` in `EnterMenu()`. The component's
  automatic ortho-plane calculation is disabled (`SetAutoCalculateOrthoPlanes(false)`,
  `SetUpdateOrthoPlanes(false)`); with the camera 32 m above the diorama the
  auto planes clipped the terrain completely. Explicit near/far planes
  (1 / 12,000 cm) are applied every frame in `ATourDriver::ApplyMenuCamera()`.
- Camera pose comes from `ATourMenuStage::GetCameraView()`:
  target = stage origin (map origin at X = 600,000 cm, 6 km from the
  Silverstone venue, so the real venue is never in frame), distance 3,200 cm
  along the view axis, fitted ortho width
  `max(FitWidth * 1.12, FitHeight * 1.12 * aspect) / zoom`, so the whole
  diorama fits at 16:9, 16:10 and ultrawide.
- Three selectable views are smooth functions of the stage clock, blended
  with an exponential (`1 - exp(-dt * 2.6)`) pitch/zoom interpolation and
  shortest-angle yaw blending:
  - **Orbit** (default): pitch -66 deg, continuous turntable yaw 4.2 deg/s,
    breathing zoom 1.02 +/- 0.022.
  - **Top-Down**: pitch -86 deg, north-up yaw sweep +/-20 deg at 0.16 rad/s,
    zoom 1.03 +/- 0.012.
  - **Cinematic**: pitch -53 deg, yaw -34 +/- 34 deg at 0.20 rad/s, closer
    zoom 0.86 +/- 0.018.
- Lighting, sky atmosphere, volumetric clouds, skylight and post-processing
  are the existing `ATourTrack` / `FTourLookDev` setup (`M_Car` gives the
  glossy road and table Lumen reflections of the sky and lights). The menu
  stage is a spawned actor at the map origin, with its own procedural meshes
  and no collision.

### Vehicle showroom preview

- `ATourMenuStage` spawns the real `ATourCarBody` at the stage's showroom
  location (local 0, 12,000, 50.5 cm) on a turntable rotating at 16 deg/s,
  front wheels steered 14 deg, with the existing `M_ContactAO` grounding
  decal, dark glossy floor disc, dark matte cylindrical backdrop, emissive
  floor rings and vertical backdrop slits. The preview uses the same
  `SetPaintVariant` call as the drive body.
- A `USceneCaptureComponent2D` at a front-left three-quarter position
  (FOV 36 deg) renders the showroom to a 768 x 480 `UTextureRenderTarget2D`
  (`SCS_FinalColorLDR`, `FTourLookDev` post-process settings). Capture is
  forced on selection changes and otherwise runs every second frame (`(CaptureFrame % 2) == 0`,
  about 30 Hz at 60 FPS). Lumen GI/reflections are disabled on the capture's
  show flags: sky light and the directional sun still light the car through
  the coachwork clear coat, while removing a ~8-10 ms per-frame cost at
  1080p. The HUD draws the render target as an opaque `FCanvasTileItem` in the
  preview box.

## Configuration and precedence

Defaults: `Config/DefaultMenu.ini` (checked in):

```ini
[MainMenu]
Vehicle=su7-ultra
Paint=lightning-yellow
Track=silverstone-2024-gp
Variation=gp-2024
MapView=orbit

[Settings]
Command=
```

User selections persist in `Saved/Config/MainMenu.ini`, written by
`TourMenu::WriteUserConfig()` on every menu selection change (suppressed by
`-TourNoMenuSave`, capture and benchmark modes). Precedence, lowest to highest:

1. Built-in registry defaults (first vehicle, first paint, first track, first
   variation, Orbit).
2. `Config/DefaultMenu.ini`.
3. `Saved/Config/MainMenu.ini` (user file).
4. Command-line overrides `-TourVehicle=`, `-TourPaint=`, `-TourTrack=`,
   `-TourVariation=`, `-TourMapView=`.

Unknown or missing IDs are ignored and leave the current valid selection in
place; IDs are matched case-insensitively; index lookups always wrap so a
stale config cannot index out of range. `LoadMenuState()` runs in
`ATourDriver::BeginPlay()` for every standalone session (menu or direct), so
the next drive honours the persisted paint selection even from `Play.cmd` /
`DriveAI.cmd` without the menu. `StartDriveFromMenu()` logs the applied
vehicle/paint/track/view and `InitDrive()` reapplies the paint to the spawned
body.

## Settings page integration

The menu exposes a dedicated Settings entry (row between Start Drive and Quit,
key **G**, click **Settings**) without depending on the settings-page branch's
files:

- **Hook API** (`Menu/TourMenuUI.h`):
  ```cpp
  namespace TourMenu {
      using FSettingsHook = TFunction<bool(ATourDriver&)>;
      void SetSettingsHook(FSettingsHook Hook);
      bool OpenSettings(ATourDriver& Owner);
  }
  ```
  `OpenSettings()` calls the registered hook; a `true` return means the panel
  handled the request. If no hook is registered it executes the `[Settings] Command`
  console command from the menu config if non-empty; otherwise it logs
  `TOUR MENU settings requested (no settings provider registered)` and shows
  the status line `SETTINGS PANEL NOT INSTALLED / SEE Docs/MainMenu.md` for
  3.5 s.
- **Wiring the settings panel** (settings-page branch, two options):
  1. Register a hook after the settings system is ready, for example in
     `ATourDriver::BeginPlay()` or from the settings module's init:
     ```cpp
     TourMenu::SetSettingsHook([](ATourDriver& Car) {
         // open the settings panel for Car; draw it in ATourDisplay::DrawHUD
         Car.bMenuOverlay = true; // suspend menu navigation until it closes
         return true;
     });
     ```
  2. Or register a console command such as `OpenTourSettings` and set
     `[Settings] Command=OpenTourSettings` in `Config/DefaultMenu.ini` or
     `Saved/Config/MainMenu.ini`.
- **Overlay suspension**: while `ATourDriver::bMenuOverlay` is true the menu
  still renders its 3D background and panels, but `TickMenu` ignores keyboard
  and gamepad input after the animation/capture/benchmark blocks and
  `ATourDisplay::HandleMenuHitBox` ignores menu clicks (`return false`), so
  the settings panel can own input and hitboxes. Clear the flag when the
  settings panel closes.
- **Drawing order**: the settings page can draw its panel after
  `ATourDisplay::DrawMainMenu()` in `ATourDisplay::DrawHUD()` (the natural
  merge point is the `if (Car->IsInMenu()) { DrawMainMenu(); return; }` line
  in `TourDisplay.cpp`), or replace the body of `ATourDisplay::DrawMainMenu()`
  / `TourMenu::OpenSettings()` in `Menu/TourMenuUI.cpp`.
- **Config isolation**: the menu owns only `Config/DefaultMenu.ini` and
  `Saved/Config/MainMenu.ini` and the Helpers in `Menu/TourMenuModel.*`. It
  does not write `GameUserSettings.ini` or any settings config, so the
  settings page's config file and precedence can remain separate. If the
  settings page wants a persisted menu hint, use the existing `[Settings]`
  section (`Command=`).

## Validation and tests

### Deterministic automation tests (editor/nullrhi, run by `Check.cmd`)

| Test | Coverage |
| --- | --- |
| `UnrealTour.Menu.Registry` | Vehicle/track registries, stats matching `TourUltra::FSpec`/`FMotor`, unique paint IDs, default paint, 18 bends/2,946 samples/5,891 m/width range, variation wrapping, map-view round trips, Silverstone visual data conversion, unknown-track rejection. |
| `UnrealTour.Menu.State` | Default state, wrapping for paint/vehicle/track/variation/map view/focus, focus order, selector adjustment vs action rows, activation commands, status expiry, safe resolution of out-of-range persisted indices. |
| `UnrealTour.Menu.Config` | Shipped `DefaultMenu.ini` contents, missing-file handling, user config round trip, precedence defaults < user < CLI, unknown value fallback, settings command precedence, case-insensitive IDs, partial-layer merging. |
| `UnrealTour.Menu.Map` | Silverstone mesh sections, finite/normalised vertex streams and valid indices, triangle budget, elevation spread > 25 cm, table below terrain, closed monotonic pulse path, deterministic rebuild, synthetic second layout (oval) builds different geometry through the same renderer, `QuadFacing` orientation check. |

### In-game ClientContext test

`UnrealTour.Menu.Flow` runs in a real standalone game session with the real
rendered HUD, stage, showroom capture, orthogonal camera and Slate viewport
input:

```powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor.exe'
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 `
  -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourMenu -TourNoMenuSave `
  '-ExecCmds=Automation RunTests UnrealTour.Menu.Flow' -abslog="$PWD\Saved\Logs\MenuFlow.log"
```

It verifies: menu state, cursor/click flags, live stage (built from Silverstone
data, > 40,000 triangles, elevation relief), live preview target/car, POV is
orthographic over the map origin, all menu hitboxes exist, the Settings hook
fires from key G, keyboard focus navigation (Down/Up and repeated Up),
paint cycling with Left/Right, gamepad D-pad map-view cycling, mouse click on
a paint swatch, mouse click on Start Drive (menu closes, stage torn down,
exactly one drive body spawns, route initialised, zero inputs, cursor hidden,
selected paint retained, perspective camera restored, menu hitboxes gone),
**M** returns to the menu with selection intact, Enter restarts the drive, and
Esc exits cleanly. The test logs `TOUR VERIFY MenuFlow PASS`.

### Results

- `Build.cmd`: succeeded.
- `UnrealTour.Menu.Registry/State/Config/Map`: 4/4 Success in the full
  `Automation RunTests UnrealTour.` pass (and exit 0 when run as a filter).
- `UnrealTour.Menu.Flow`: `TOUR VERIFY MenuFlow PASS`, exit 0, clean
  `LogExit: Exiting.`
- Full `Automation RunTests UnrealTour.` (the first step of `Check.cmd`):
  52 of 53 tests Success, including all four menu tests and every test name
  listed in `Check.cmd`. The single failure is
  `UnrealTour.Drive.ActiveDefaults` ("Active 400 m time stays in calibrated
  tolerance": measured `time400=9.25866 s`, baseline `9.245327 s`, tolerance
  `0.012 s`; `to100=2.38246`, `time400` delta about 13 ms). This is a
  pre-existing failure on the base commit `6477b1b`: the branch does not
  change any physics file (`git diff 6477b1b -- Source/UnrealTour/Vehicle/Physics`
  is empty) and `TourActiveDefaultsTests` only exercises
  `TourPhysicsCore`/`UltraDrive`. Because `Check.cmd` stops on the first
  failed automation test, `Check.cmd -ExistingBuild` exits 1 after that step;
  its remaining stages were run individually with the same commands:
  - Smoke: exit 0, `TOUR SMOKE PASS contacts=4 pos=X=2924.467 Y=-9709.864 Z=49.979 speed=0.00`
  - Probe: exit 0, `TOUR PROBE PASS ticks=1261 dtMs=8.3333..8.3333 maxKph=156.407 yawDegS=7.668 offsetM=1.710 brakeXM=62.035 finalKph=0.000 contactLoss=0`
  - LapTest: exit 0, `TOUR LAP PASS time=261.874 s station=0.0 m maxError=0.805 m contactLoss=0 ticks=31425 dtMs=8.3333..8.3333`
  - AutoDrive: exit 0, `TOUR AI PASS laps=2 station=0.5 m time=276.350 s` (laps 138.431 s / 137.911 s, 0 contact losses)
- Existing ClientContext tests (same offscreen commands as `README.md`):
  `UnrealTour.AutoDrive.ExitEsc` PASS, `UnrealTour.AutoDrive.ExitButton`
  PASS, `UnrealTour.AutoDrive.ManualStartup` PASS (exit 0 each).
- Performance (`-TourMenuBench=5 -ExecCmds="t.MaxFPS 0"`, rendered offscreen,
  shared machine with parallel work running):

| Resolution | Frames / seconds | Avg frame | p99 frame | FPS |
| --- | --- | ---: | ---: | ---: |
| 1920x1080 | 536 / 5.00 s | 9.35 ms | 16.82 ms | 106.9 |
| 3840x2160 | 249 / 5.00 s | 20.18 ms | 23.64 ms | 49.6 |

The 4K path is GPU-bound by the full-screen 3D scene; the HUD and panels are
drawn at native 4K and remain crisp. The showroom capture with Lumen disabled
adds little to those numbers; enabling Lumen on the capture added roughly
8-10 ms at 1080p and was removed for that reason.

## Limitations

- One vehicle model (Xiaomi SU7 Ultra) and one surveyed circuit layout
  (Silverstone GP 2024). The registries, carousel UI, config and mesh renderer
  are built for more entries, but adding a playable car or circuit also needs
  physics/body/track wiring as described above.
- Track layout variations are supported by the data model and UI (the row
  wraps through `Variations`), but only one variation is currently supplied.
- Paint variants only recolour the body Paint finish; liveries/decals, wheels,
  calipers, aero parts and setup/brake/assist settings are not selectable from
  the menu (setup/assist options belong to the settings page hook).
- The menu relief elevation is a cosmetic analytic function; the Silverstone
  survey and physics surface are flat. Road ribbon widths are exaggerated
  2.2x for legibility at full-circuit zoom.
- The showroom capture renders without Lumen GI/reflections for performance;
  it still uses the real car body, `M_Coachwork` materials, sun/sky lighting
  and post-processing.
- Benchmark numbers were measured with the project's offscreen renderer on a
  machine also running other agents' work; interactive vsync, OS focus and
  physical gamepad hardware were not measured.
- `Check.cmd` currently reports the pre-existing
  `UnrealTour.Drive.ActiveDefaults` physics-calibration failure described
  above; it is unrelated to the menu and should be resolved by the physics /
  braking owners (or the calibrated baseline/tolerance updated on main).
- The settings panel itself is not part of this branch; the menu provides the
  entry, hook API, overlay guard and `[Settings] Command` fallback documented
  above.

## Merge guidance and expected conflicts

- New files are confined to `Menu.cmd`, `Config/DefaultMenu.ini`,
  `Source/UnrealTour/Menu/*`, `Docs/MainMenu.md` and `Docs/MainMenu/*`.
  `Source/UnrealTour/Vehicle/TourCarBody.*` adds only the paint API.
- The settings-page branch likely also touches `TourMode.*`, `TourDisplay.*`,
  `Config/` and `README.md`. Keep both sides' hooks when merging:
  - `TourMode::BeginPlay`: keep our `LoadMenuState`/`-TourMenu` block and
    `InitDrive()` split; settings initialisation/precedence goes after or in
    `BeginPlay` without removing the menu opt-in. Our `bMenuOverlay` guard in
    `TickMenu`/`HandleMenuHitBox` is the intended settings overlay hook.
  - `TourDisplay::DrawHUD` / `NotifyHitBoxClick`: keep
    `if (Car->IsInMenu()) { DrawMainMenu(); return; }` and
    `if (HandleMenuHitBox(BoxName)) return;`; add the settings panel draw/click
    around them (draw settings after `DrawMainMenu()` when `bMenuOverlay`).
  - `README.md`: both branches add a section near Quick Start; keep both.
  - `Check.cmd`: keep `Menu.Config Menu.Map Menu.Registry Menu.State` in the
    test-name list alongside any new settings test names.
- Nothing in physics, AI, audio, telemetry, replay, track or vehicle geometry
  was modified, so braking/track/vehicle work should merge cleanly.
