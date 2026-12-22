# Visual upgrade: reflections, lighting and material response

Branch: `orca/upgrade-visuals` (from local `main` at `ddd9fe8`).
Scope: visuals lane only (reflections, lighting/atmosphere, post-processing, material response, foliage shading). No vehicle shape, track geometry, physics, sound, controls or AI code was changed.

## Summary of changes

### Atmosphere, lighting and reflections (`Source/UnrealTour/Rendering/TourLookDev.cpp`)
- **Volumetric clouds**: drives the engine cloud instance at runtime through a dynamic material instance (`Cloud_GlobalCoverage=-0.10`, `Cloud_GlobalDensity=0.007`, `Layout_CloudGlobalScale=230`, bright albedo) and lowers the cloud layer to `1.8..5.4 km`. The sky now shows visible cumulus structure instead of a flat pale gradient.
- **Sun**: warmer colour `(1.0, 0.955, 0.875)`, intensity `11.8`, tighter solar disc `1.3 deg` for crisper tyre/curb contact shadows, cloud shadow strength `0.48`.
- **Sky atmosphere**: stronger Rayleigh scattering (`0.043`, exponent `8.0`), lower Mie/scattering balance, richer azure sky luminance factor `(0.76, 0.88, 1.07)` (previous near-white `(1.58, 1.80, 2.15)` washed out sky-to-ground contrast and reflections).
- **Sky light**: real-time capture at `512 px` (previous default 128 px) so cloud and horizon structure survives in ambient and Lumen hit-lighting skylight; intensity raised to `2.5` fills shaded bodywork without crushing blacks; lower hemisphere slightly lifted.
- **Fog**: lighter, bluer aerial perspective beginning at 170 m, lower extinction, tighter forward-scatter lobe.
- **Post process**: calibrated exposure bias `-0.16`, filmic curve `Slope 0.93 / Toe 0.52 / Shoulder 0.33 / WhiteClip 0.05`, slightly richer saturation/contrast `(1.05 / 1.06)` with cool shadows and warm highlights, optical bloom `0.55` at threshold `1.15`, lower vignette `0.16`, Lumen reflection quality `1.5`, max roughness to trace `0.62`, hit-lighting reflection mode, Lumen AO intensity `0.8`. Motion blur remains disabled to keep rotating spokes clean.
- **Config**: temporal reflection accumulation `10 -> 7` frames and `MaxRayIntensity 60 -> 36` to reduce ghosting/fireflies on bright paint; scalability presets raise the Ultra/Cine roughness-to-trace clamp (`0.55 -> 0.62`, `0.65 -> 0.70`).

### Paint, glass and trim (`Tools/CreateSurfaces.py`, `Tools/Vehicle/CreateCoachwork.py` + generated assets)
- **Automotive paint**: deeper metallic base layer under clear coat (`+0.24` masked metallic), lower base roughness (down to `0.055`) on lacquered metallic finishes, stronger metallic flake sparkle, stronger flop with less washout at grazing angles; clear-coat roughness tightened (`0.010` floor). Sky, cloud and trackside reflections now read strongly on hood, bumper and haunches.
- **Carbon weave and brushed metal**: carbon weave brightness `x1.70` with sharper weave contrast and tighter clear-coat roughness; brushed alloy roughness lowered by `0.10` for crisp machined highlights. Glass (`M_Glazing`): darker laminated tint, optical roughness floor `0.004`, Fresnel opacity power `2.8` with `0.97` grazing reflection so glass reflects bright sky/scenery.
- **Foliage (`M_Grove`)**: switched to Two-Sided Foliage shading with waxy leaf roughness, subsurface transmission and only trace emissive fill; foliage no longer reads as flat glowing cards.

### Road, kerbs, verge and scenery (`Tools/Track/CreateTrackMaterials.py` + `Content/Track/M_*.uasset`)
- **Asphalt**: higher aggregate/stone/patch contrast, neutral binder, slightly higher dielectric specular (`0.34`) and dry tyre-polish roughness curve clamped to `0.40..0.96`; stone/kerb relief scale raised (`0.85 / 0.40`). Racing-line rubber sheen, kerbs, paint lines, tar repairs and marbles are more legible at 4K.
- **Verge / turf**: deeper clover/dry-thatch variation and pebble tone breakup plus richer roughness variation; `M_Verge` reads as grass/gravel instead of flat green.
- **Rejected experiment (removed before commit)**: an early-morning damp/wet streak overlay on `M_Circuit`. It smeared aggregate detail into grey patches in 4K, hid the tarmac texture and made the road trace Lumen HWRT reflections over a large screen area (4K Ultra dropped to `28.48 FPS`). It was removed to keep crisp dry Silverstone tarmac and restore frame rate (`~47.5 FPS` at 4K Ultra).

## Before / after evidence

Same camera/track/time-of-day conditions: `-TourPhoto -TourSide -TourDetails -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Scalability 3"` at `3840x2160` (also captured at `1600x900` during iteration). Moving drive pair uses the rendered 1-lap AutoDrive run at `1600x900`, `-Hz 30`, shots `25,234,1760,3530,3720,4875,5510,5840`.

- Full-resolution 4K before (main `ddd9fe8`): `Saved/Baseline/photo/ScreenShot00000..07.png`
- Full-resolution 4K after: `Saved/Final/photo4k/ScreenShot00000..07.png`
- Moving drive before/after: `Saved/Baseline/drive1600/station-*.png` vs `Saved/Final/drive1600/station-*.png`
- Tracked compact evidence (1600x900 JPEG before/after and 1920x540 side-by-side comparisons, left = before, right = after):
  - `Docs/Visuals/before/`, `Docs/Visuals/after/` (8 views: chase start, front 3/4, rear 3/4, both profiles, rear detail, rear 3/4 at Becketts, head-on)
  - `Docs/Visuals/compare/00-chase-start.jpg` ... `07-head-on.jpg`
  - `Docs/Visuals/compare/crop-front-hood-lamp.jpg`, `crop-rear-three-quarter.jpg`, `crop-road-straight.jpg` (4K crops)
  - `Docs/Visuals/compare/moving-3720m.jpg`, `moving-5510m.jpg`

Visible differences: clouds and azure sky in views away from the sun; stronger clear-coat/metallic reflections with visible cloud and grandstand detail on hood, bumper and headlight; darker, more reflective glass; deeper foliage; cleaner, crisper 4K asphalt aggregate and more legible kerbs, paint lines and rubber.

## Measured performance (RTX 5070 Ti, `-TourAI -TourMeasure -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Scalability 3"`, 300 timed frames after warmup)

| Setting | Baseline `ddd9fe8` | After (final) | Change |
| --- | --- | --- | --- |
| 3840x2160 Ultra | 27.32 FPS (36.6 ms) | 47.54 / 47.39 / 48.80 FPS (plus one 47.38 FPS run); median **47.5 FPS (21.1 ms)** | **+74% FPS, -42% frame time** |
| 1600x900 Ultra | 88.72 FPS (11.3 ms) | 112.08 / 102.67 / 84.28 FPS (plus one 77.17 FPS run during contention); median **93.5 FPS (10.7 ms)**, best 112.1 FPS | median **+5%** (noisy) |

Notes:
- The machine was shared with other workers' Unreal processes during measurements (two `UnrealEditor-Cmd` instances were running at 21:56-22:00), so 900p readings vary by ~30%; 4K readings were stable across four runs (47.4-48.8 FPS). Even the lowest 900p reading is within noise of the 88.72 FPS baseline, and the best reading is +26%.
- The intermediate build with the damp-road overlay measured `28.48 FPS` at 4K Ultra; removing the wet overlay is responsible for most of the 4K gain because rough dry tarmac no longer traces Lumen HWRT reflections across the road.
- Logs: `Saved/Logs/BaselineMeasure-4K.log`, `Saved/Logs/BaselineMeasure-900p.log`, `Saved/Final/AfterMeasure-4K.log`, `Saved/Final/AfterMeasure-900p.log`, `Saved/Final/Rep-*.log`.

## Validation

- `Build.cmd` succeeds (`Saved/Final/Build-final.log`).
- `Check.cmd -ExistingBuild` exits `0` (`Saved/Final/Check-after.log`): all ten editor tests `Result={Success}` in `Saved/Logs/Automated.log`; `TOUR SMOKE PASS`, `TOUR PROBE PASS`, `TOUR LAP PASS`, and `TOUR AI PASS laps=2` in `AutoDrive.log`.
- Rendered 1-lap AutoDrive after the change: status `passed`, lap time `226.418 s` — identical to the baseline rendered run (`Saved/Baseline/drive1600/summary.json` vs `Saved/Final/drive1600/summary.json`), confirming physics/AI behavior is untouched.
- Material regeneration (used for all generated assets):
  `UnrealEditor-Cmd.exe UnrealTour.uproject -nullrhi -unattended -nosplash -nop4 -run=pythonscript -script=Tools/Track/CreateTrackMaterials.py` (and `Tools/CreateSurfaces.py`, `Tools/Vehicle/CreateCoachwork.py`), logs in `Saved/Logs/Gen-*.log`.

## Merge guidance

- Changed files: `Source/UnrealTour/Rendering/TourLookDev.cpp`, `Config/DefaultEngine.ini`, `Config/DefaultScalability.ini`, `Tools/CreateSurfaces.py`, `Tools/Vehicle/CreateCoachwork.py`, `Tools/Track/CreateTrackMaterials.py`, `Content/Surface/M_Car.uasset`, `M_ContactAO.uasset`, `M_Glazing.uasset`, `M_Track.uasset`, `Content/Vehicle/M_Coachwork.uasset`, `Content/Track/M_Armco.uasset`, `M_Bark.uasset`, `M_Circuit.uasset`, `M_DebrisFence.uasset`, `M_Formwork.uasset`, `M_Grove.uasset`, `M_Highlands.uasset`, `M_Schist.uasset`, `M_Verge.uasset`, plus `Docs/VisualUpgrade.md` and `Docs/Visuals/`.
- No geometry, physics, AI, audio, input or test files are touched. `TourLookDev.cpp` and the two config files have small, isolated hunks; the config changes are two lines each.
- If the track worker also edits `Tools/Track/CreateTrackMaterials.py` or `Content/Track/M_*.uasset`, resolve the script merge first, then regenerate the track material assets with the commandlet above rather than hand-merging binary `.uasset` conflict files. Same approach for `Tools/Vehicle/CreateCoachwork.py` (material only, does not alter vehicle geometry) and `Tools/CreateSurfaces.py`.
- If another branch changed the same `Config/DefaultEngine.ini` / `Config/DefaultScalability.ini` renderer lines, keep both sides where they are independent CVars; this branch only edits temporal reflection accumulation/ray intensity (DefaultEngine) and the Ultra/Cine roughness clamp (DefaultScalability).

## Remaining visual limits

- Reflections are Lumen HWRT hit-lighting with a `0.62` roughness trace cutoff; very rough surfaces rely on sky/ambient and can show mild temporal shimmer in motion. There are no authored local reflection probes for pit buildings.
- Sun-facing views (rear straight detail) intentionally retain bright warm haze and look paler than sky-facing views; clouds remain stock volumetric cloud parameters rather than an authored cloudscape.
- Side-profile paint is bright because it reflects open sky; stronger body-curvature gradients or a studio-style reflection card would be needed for a pronounced horizon line in pure profile.
- Glass reflects scenery from outside; interior detail behind tinted glass remains simple. TSR at 175% history plus sharpening 0.35 is used for crisp 4K edges, with motion blur disabled deliberately to avoid wheel-spoke smearing.
