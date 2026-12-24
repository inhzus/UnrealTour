# Settings visual redesign

[Before, d48c523](Settings/before/settings-physics.png) · [Current](Settings/settings-physics.png) · [Main Menu design handoff](UI/MainMenuRedesign.md)

![Settings with the Physics and Brakes category selected](Settings/settings-physics.png)

## Design and implementation

The live track remains visible through a dim layer. Three rounded graphite cards separate
category navigation, editable values and the focused option. Driving and Audio leave space
below their shorter lists for the car. The instrument drawings are static category symbols.
They do not represent live telemetry.

- `Source/UnrealTour/TourDisplayMenu.h` contains the shared `TourMenu` palette and
  `FSurface` Canvas helpers. The kit has no settings model dependency. It uses engine fonts,
  measured wrapping, rounded rectangles, top-lit cards, brand stripes and footer keycaps.
  There is no scene blur pass, material, plugin or new content asset.
- White marks the focused row. Amber identifies active categories, enabled switches,
  filled slider segments, pending changes and interactive marks. Switches include ON/OFF
  labels. Save errors use red. The category rail interpolates at speed 22 and snaps for
  automation and screenshot capture. Values update immediately.
- `TourDisplay.cpp` owns the instrument art, layout and hit testing. Content uses a centered
  1600 by 900 stage scaled by the smaller viewport ratio. The backdrop extends to all edges.
  The center column fits up to 11 rows. Descriptions wrap using the same font as rendering.
  The bottom line shows a factory value, slider bounds and increment, or action hint.
- `TourMode` enables the pointer when Settings opens from manual driving, restores capture
  on close and routes clicks through the existing adjust and activate methods. A caller
  that already shows the cursor retains ownership. Click the slider track to set a value.
  Dragging is not implemented. Keyboard and gamepad actions remain available.
- The menu state machine, configuration keys, save path, CLI precedence, hooks and vehicle
  simulation are unchanged. See [Settings](Settings.md) for controls and reproduction commands.

## Viewport gallery

| 1600 × 900 | 1600 × 900 | 1600 × 900 |
| --- | --- | --- |
| [Physics & Brakes](Settings/settings-physics.png) | [Driving & Assists](Settings/settings-driving.png) | [Camera & Display](Settings/settings-camera-display.png) |
| [Audio](Settings/settings-audio.png) | [Controls](Settings/settings-controls.png) | [System](Settings/settings-system.png) |

Physics scaling samples at [1280 × 720](Settings/settings-720p-physics.png) and
[3840 × 2160](Settings/settings-4k-physics.png). All eight images are direct
`-TourSettingsShot` game viewport captures.

## Verification

- `Build.cmd` succeeded. `Check.cmd -ExistingBuild` returned 0 with 51 successful editor
  tests including Settings.Model and Settings.Apply. Smoke, probe, lap and two AI laps passed.
- The separate 1600 × 900 offscreen `UnrealTour.Settings.UI` viewport run reported
  `TOUR VERIFY SettingsUI PASS` and a successful test result. It exercised keyboard,
  gamepad, save, reset and discard against a temporary INI. Pointer clicks and motion
  were not exercised by this automation. No test assertions changed.
- Offscreen `Play.cmd` and `DriveAI.cmd` with `-TourSmoke -TourUseUserSettings` both
  reported `TOUR SMOKE PASS` and loaded the temporary `Saved/UserSettings.ini`
  fixture with Compat, Road, 80% grip and 35% master volume. The fixture was removed.
- Parallel editor instances reported port 8000 already occupied and one capture could
  not rotate the manual driving CSV. The screenshots and automation completed. The
  launcher checks used separate telemetry output and a separate listener port.
- Inspected all six pages at 1600 × 900, Physics at 720p and 4K, and the 11-row
  Camera & Display page at 1680 × 1050 and 2520 × 1080. No clipping was visible.
