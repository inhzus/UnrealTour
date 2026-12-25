# Main Menu, Vehicle Selection and Live 3D Track Map

UnrealTour now has an in-game main menu rendered by the game's real HUD
(`ATourDisplay` canvas UI) over a live 3D scene. The menu offers vehicle and
paint selection with a rotating 3D showroom preview, Silverstone circuit
information with a selectable layout row, and a live top-down 3D relief map of
the surveyed Silverstone layout that animates continuously. Everything is
driven by the existing project data (`TourCircuit::FLayout`, `Silverstone.inl`,
`TourUltra::FSpec`/`FMotor`, `ATourCarBody` and `M_Car`, `M_Coachwork`).

![Home with the live circuit and showroom](MainMenu/900p/home.png)

See the [visual redesign and viewport gallery](MainMenuVisualRedesign.md) for the current
screens, original captures, integration decisions and verification. Home keeps all eight
quick controls available. Open Vehicle or Circuit for a larger preview and details.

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
| `-TourMenuCapture` | Capture Home, two vehicle states, four circuit states, Settings and the return to Home. Exits without saving selections. |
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
| Activate, open Vehicle or Circuit, or confirm a preview | Enter or Space | Click button | A (bottom face button) |
| Start Drive on Home | - | Click **Start Drive** | Start (Special Right) |
| Jump between Vehicle and Circuit on Home | Tab | - | - |
| Open Settings | G or F1 | Click **Settings** | Start on a selection page |
| Quit from Home or go back on a selection page | Esc | **Quit** or **Back** | B (right face button) |
| Back to menu while driving | M | - | - |

On Vehicle and Circuit, use Up/Down or Left/Right to preview a paint or camera.
Tab or gamepad X switches between the options and details. Enter or A saves the
preview. Esc or B restores the prior choice. The checkmark identifies the committed
selection. Home arrows and swatches apply immediately. Holding a navigation key
repeats after 420 ms at 135 ms intervals. Confirm and Back never auto-repeat.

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
| `Source/UnrealTour/Vehicle/TourCarBody.h/.cpp` | `SetPaintVariant` drives the SU7 Paint or GT3 BODY dynamic material. |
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

The Huracan GT3 opens in Iron Dames #83 (`iron-dames-83`). Choose Alba Pearl
(`alba`), Blu Abissale (`abissale`), Arancio Corsa (`corsa`), Verde Smeraldo
(`smeraldo`), Titanio Satin (`titanio`) or Giallo Volt (`volt`). For example,
`Menu.cmd -TourCar=GT3 -TourPaint=smeraldo` previews the emerald finish.
The active car uses the existing `[MainMenu]` Paint key. Selections for
other vehicles are stored by vehicle ID in `[VehiclePaint]`.

The GT3 BODY material isolates magenta in the #83 texture and blends colour,
metallic, roughness and clear coat only within that coverage. The original
finish sets Repaint to zero. If the source livery changes, check the chroma
thresholds in `Tools/Vehicle/CreateGT3Materials.py` against the new artwork.
To rebuild only the body material from imported textures, run that commandlet
with both `GT3_MATERIALS_ONLY=1` and `GT3_BODY_ONLY=1`.

Each SU7 variant recolours the shared Paint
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

The Circuit page shows the selected camera, track width, layout, region, direction,
length, turns and sector count. Open Corner guide to see all 18 numbered bends.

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
     below the road surface), graphite field and verge shading, extruded
     diorama skirt with soil/slate strata, and 74 deterministic low-poly
     parkland trees grouped in the same matte material.
  2. **Road** (`M_Car` glossy clear-coat MID): 5-station asphalt ribbon per
     sample with per-sample shading, 2.4 cm road slab sides, and the dark
     glossy studio table disc under the diorama.
  3. **Kerbs** (`M_Car` MID): raised red/white alternating blocks every three
     samples inside each bend range (plus 3 samples before/after), on both
     sides, with outer faces.
  4. **Lines** (`M_Car` emissive MID, Glow 2.4): 1.95 cm sector-coloured edge
     lines (S1 silver, S2 amber, S3 steel), dashed centre line, white sector gate
     bars at the two split bins, 10 x 2 start/finish checker, 18 floating gold
     octahedral corner-apex markers on the outside of each bend, the emissive
     amber notch above the start gantry and the neutral rim ring on the table.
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
  along the view axis. Each frame projects the route samples onto camera right and
  up, fits their bounding box inside the available stage with about 10% padding
  per side, then offsets the view to center the route. The Circuit page rotates
  the view by a further 90 degrees to use the landscape preview area.
- Three selectable views are smooth functions of the stage clock, blended
  with an exponential (`1 - exp(-dt * 2.6)`) pitch/zoom interpolation and
  shortest-angle yaw blending:
  - **Orbit** (default): pitch -66 deg, continuous turntable yaw 4.2 deg/s,
    breathing zoom 1.02 +/- 0.022.
  - **Top-Down**: pitch -86 deg, near-vertical yaw sweep +/-20 deg at 0.16 rad/s,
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
  (FOV 36 deg) renders the showroom to a 1152 x 720 `UTextureRenderTarget2D`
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
`TourMenu::WriteUserConfig()` on Home changes or selection confirmation (suppressed by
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

The pawn resolves Settings once at startup, before the menu or direct-drive branch.
The registered `TourMenu::SetSettingsHook` calls `ATourDriver::OpenSettings()`.
A custom hook may take over. If a hook is cleared or declines, a configured
`[Settings] Command` runs, otherwise the built-in panel opens.

While Settings is open, `bMenuOverlay` suppresses menu drawing and hit targets.
`TickMenu` handles only the overlay controls and returns on the closing frame.
The stage, page, draft, focus and camera selection survive the round trip. F1,
Esc, Start or B closes Settings. Start on Home still launches a drive. During a
drive, F1 or Start opens Settings and M returns to Home outside Settings.
`Saved/UserSettings.ini` and `Saved/Config/MainMenu.ini` remain independent.
See [Settings](Settings.md) for the option and override reference.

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

The expanded flow also checks Settings taking exclusive control and restoring Home,
mouse preview and rollback on Vehicle, camera confirmation, the corner guide and
a Settings round trip from that guide. See [current results](MainMenuVisualRedesign.md).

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
