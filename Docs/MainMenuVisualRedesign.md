# Unified Main Menu and Settings

[Original menu](MainMenu/before/menu-01-default.png) · [Original captures](MainMenu/before/) · [Design system](UI/MainMenuRedesign.md) · [Bindings and configuration](MainMenu.md)

![Home with the live showroom and Silverstone relief model](MainMenu/900p/home.png)

## How to use it

Run `Menu.cmd` for manual driving or `Menu.cmd -TourAI` for AutoDrive. Start Drive is
focused on entry. Play and DriveAI still start directly unless given `-TourMenu`.

- **Home** keeps the original eight focus positions, selector arrows and paint
  swatches. Enter on Vehicle or Circuit, click its summary or click the preview card
  to open the corresponding page. The central view is the original procedural scene.
- **Vehicle** shows the rotating drive body. Preview a finish with the arrow keys,
  D-pad or mouse. Tab or X toggles the technical data. Values come from the registry.
- **Circuit** uses the same list for Orbit, Top-Down and Cinematic. Tab or X shows
  the 18 numbered turns. The route, lap pulse and start marker stay live.
- **Confirm** writes the preview. **Back** restores the choice marked by the check
  and the previous Home focus. Home shortcuts apply and save immediately.
- **Settings** opens from the Home button, G or F1. Start opens Settings on a
  selection page and launches a drive on Home. Closing Settings returns to the
  exact menu page and selection. M returns from an interactive drive.

## Viewport evidence

The nine states in each column were captured with the standalone renderer and
`FScreenshotRequest`. The combined capture visits Settings and closes it through
the pawn hooks. The separate input test drives the real viewport.

| State | 1600 × 900 | 1280 × 720 | 3840 × 2160 | 1680 × 1050 | 2520 × 1080 |
| --- | --- | --- | --- | --- | --- |
| Home | [PNG](MainMenu/900p/home.png) | [PNG](MainMenu/720p/home.png) | [PNG](MainMenu/4k/home.png) | [PNG](MainMenu/tall/home.png) | [PNG](MainMenu/wide/home.png) |
| Vehicle | [PNG](MainMenu/900p/vehicle.png) | [PNG](MainMenu/720p/vehicle.png) | [PNG](MainMenu/4k/vehicle.png) | [PNG](MainMenu/tall/vehicle.png) | [PNG](MainMenu/wide/vehicle.png) |
| Vehicle Details | [PNG](MainMenu/900p/vehicle-details.png) | [PNG](MainMenu/720p/vehicle-details.png) | [PNG](MainMenu/4k/vehicle-details.png) | [PNG](MainMenu/tall/vehicle-details.png) | [PNG](MainMenu/wide/vehicle-details.png) |
| Track | [PNG](MainMenu/900p/track.png) | [PNG](MainMenu/720p/track.png) | [PNG](MainMenu/4k/track.png) | [PNG](MainMenu/tall/track.png) | [PNG](MainMenu/wide/track.png) |
| Top Down | [PNG](MainMenu/900p/top-down.png) | [PNG](MainMenu/720p/top-down.png) | [PNG](MainMenu/4k/top-down.png) | [PNG](MainMenu/tall/top-down.png) | [PNG](MainMenu/wide/top-down.png) |
| Cinematic | [PNG](MainMenu/900p/cinematic.png) | [PNG](MainMenu/720p/cinematic.png) | [PNG](MainMenu/4k/cinematic.png) | [PNG](MainMenu/tall/cinematic.png) | [PNG](MainMenu/wide/cinematic.png) |
| Track Details | [PNG](MainMenu/900p/track-details.png) | [PNG](MainMenu/720p/track-details.png) | [PNG](MainMenu/4k/track-details.png) | [PNG](MainMenu/tall/track-details.png) | [PNG](MainMenu/wide/track-details.png) |
| Settings | [PNG](MainMenu/900p/settings.png) | [PNG](MainMenu/720p/settings.png) | [PNG](MainMenu/4k/settings.png) | [PNG](MainMenu/tall/settings.png) | [PNG](MainMenu/wide/settings.png) |
| Return | [PNG](MainMenu/900p/return.png) | [PNG](MainMenu/720p/return.png) | [PNG](MainMenu/4k/return.png) | [PNG](MainMenu/tall/return.png) | [PNG](MainMenu/wide/return.png) |

## Implementation and integration

`Menu/TourMenuUI.cpp` draws through `TourDisplayMenu.h`. Both menus use one
centered stage, common type sizes, graphite cards, white focus, amber accents and
keycaps. Hitboxes use that same viewport origin and scale. The rail moves toward
the new row at interpolation speed 22. A fresh showroom selection restarts a 200 ms
fade. Capture and automation use immediate focus. The stage continues to animate.

The orthographic camera projects the sampled pulse path onto its right and up axes,
fits the resulting bounds every frame and centers them in the available opening.
Circuit uses a landscape orientation. The three sectors use silver, amber and steel.
The gantry carries an amber notch. The showroom uses a 1152 × 720 target with
Lumen disabled on the capture, a full studio floor and paired wall lights.

- **99bfd51** merged main through b33b5e1. The calibration test is identical to
  main. The shared settings reset path reapplies the contact rollback flag, and the
  AI envelope receives the resolved grip, compatibility mode and brake package.
- **df7a651** merged orca/main-menu at 265884a. Both test lists and README sections
  were retained. Settings resolves before the menu or drive split. The overlay wins
  HUD and input routing, including the closing frame. M is blocked during edits.
- **5fc2661** merged main through 73e332d including the Python tooling changes.
  The integration changes no vehicle physics source.

## Verification

| Check | Result |
| --- | --- |
| `Build.cmd` and `Check.cmd -ExistingBuild` | Succeeded. 56 editor tests passed including ActiveDefaults, ContactFootprint, Settings.Model/Apply and Menu.Config/Map/Registry/State. |
| Smoke and Probe | Passed. Probe peak 156.407 km/h, brake distance 62.035 m. |
| LapTest and AutoDrive | Passed. Lap time 261.874 s, maximum error 0.805 m, two AI laps in 276.350 s. |
| `Menu.cmd -TourMenu` with Menu.Flow | Passed. Mouse, keyboard and controller events, preview and rollback, details, Settings capture of input, Start, M, restart and exit. |
| `Play.cmd` and `DriveAI.cmd` with offscreen smoke | Both entered directly and passed. The temporary user profile loaded with Compat, Road and 80% grip. The AI launch overrode those to active physics, Race, 90% grip and a 130 km/h cap. Unrelated audio and steering gains remained intact. |

The launch tests used `-TourSmoke -UseFixedTimeStep -FPS=120 -TourUseUserSettings`
with a separate telemetry directory. Menu.Flow wrote Pearl White and Top-Down to
`Saved/Config/MainMenu.ini`. These tests use synthesized controller events.
They do not establish physical controller behavior or interactive display latency.

A second menu launch reloaded Pearl White and Top-Down. Explicit paint and camera flags
selected Space Silver and Cinematic instead. Both temporary profiles were removed after
verification. The independent Settings.UI viewport test passed its save, reset and
discard sequence. The four editor Menu tests also passed as a separate filter.

## Visual checks and performance

The gallery contains 45 direct viewport captures. Additional checks at 1920 × 1080
and 2560 × 1440 used the same nine states. The initial Orbit text wrapped into the
width label at 1080p and 21:9. The shortened descriptions now occupy a single line.
The original menu captures are in [before](MainMenu/before/).

Five-second offscreen samples used `-TourMenu -TourMenuBench=5 -TourNoMenuSave`
and `-ExecCmds="t.MaxFPS 0"` on a GeForce RTX 5070 Ti. The original reference used
the same sample duration. These are short local measurements.

| Viewport | Frames | Mean | p99 | FPS | Previous reference |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1920 × 1080 | 556 | 9.025 ms | 11.878 ms | 110.80 | 106.9 |
| 3840 × 2160 | 256 | 19.613 ms | 24.039 ms | 50.99 | 49.6 |

The first pass shared the GPU with another rendered session and measured 74.91 FPS
at 1080p and 50.90 at 4K. The table uses the repeat without competing rendered runs.
Some editor startup logs reported a port 8000 binding conflict and condition errors
before the automation queue began. All 56 UnrealTour tests reported success.
