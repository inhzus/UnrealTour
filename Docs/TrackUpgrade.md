# Silverstone track, surface and environment upgrade

Branch: `orca/upgrade-track` (from local `main` at `ddd9fe8`).
Scope: track, road surface, venue/roadside props and trackside environment only.
No vehicle, physics tuning, sound, controls, AI logic, reflection or lighting code
was changed.

## What changed

1. **Venue re-import with restored trackside detail** (`Tools/Track/BuildSilverstoneVenue.py`,
   `Content/Silverstone/Venue.bin`, `Content/Track/Silverstone/T_SS_*.uasset`).
   The supplied Silverstone 2024 GLB (`silverstone.glb`, SHA-256 `2dcf28cb…`) is read
   directly under Blender's bundled Python (with `mathutils.kdtree`; pure-NumPy
   fallback). The venue grew from 41 to **57 layers**: the 41 original layers are
   preserved and 16 authentic detail layers are restored:

   | Source layer(s) | Content |
   | --- | --- |
   | 7, 48 | marshal posts / marshals |
   | 9, 43, 45, 47 | barrier/fence additions, Mercedes Sprinter rescue vehicle, added trackside signage/equipment, misc trackside objects |
   | 10 | distance boards |
   | 11, 15 | TV broadcast equipment and camera operators |
   | 12 | tractors |
   | 14, 62-65 | gazebo tents and event flags |
   | 69 | masked alpha detail (boards / signage) |

   Branded "OZ Modellino" banners (layers 60, 61), source skid decals that
   z-fight the procedural road (4-6) and unused normal/aerial layers (53, 54, 57)
   remain excluded to respect brand rules and avoid visible seams.
2. **Per-layer surface response** (`Source/UnrealTour/Track/CircuitVenue.cpp`,
   `Tools/Track/ImportSilverstone.py`, `Content/Track/Silverstone/M_Venue.uasset`,
   `M_Wire.uasset`). `Venue.bin` format 2025 stores a material style (0-13) per layer.
   `M_Venue` and `M_Wire` expose `Roughness`, `Metallic`, `Specular` and `Emissive`
   scalar parameters, driven per layer by dynamic material instances (galvanised steel,
   tyre rubber, concrete, gravel, asphalt runoff, painted kerbs, wire catch fence,
   glazing, cloth, foliage, masked signage, etc.). No extra material assets are needed.
3. **English countryside terrain** (`Source/UnrealTour/Track/CircuitScenery.cpp`,
   `CircuitScenery.h`, `TourTrack.cpp`). The flat airfield crop grid is replaced by a
   2 m terrain grid covering the circuit and fields (-1.6 km to +2.5 km in X, ±1.6 km
   in Y). Inside the circuit and along the verge is mown parkland turf; outside is a
   warped hedged field patchwork with arable row variation, and beyond 300 m from the
   centreline gentle clay-ridge swells rise into a rolling horizon. Tree belts follow
   the outer swells. **Every terrain vertex within 300 m of the centreline stays at
   the original flat physics plane (−5 cm)**, and the terrain section has collision
   disabled, so gameplay geometry is unchanged. The terrain has *fewer* triangles
   than the old crop grid (65,600 vs 134,400) and 33,166 vertices.
4. **Terrain material** (`Tools/Track/CreateTrackMaterials.py`, `Content/Track/M_Verge.uasset`).
   `M_Verge` now paints turf, arable/ploughed/pasture fields, crop rows and dark
   hedgerows from world-space UVs and a per-vertex turf mask in UV1, with relief and
   roughness driven by the existing noise textures.
5. **English parkland trees from Sketchfab** (`Tools/Track/BuildParklandTrees.py`,
   `Tools/Track/ImportParklandTrees.py`, `Source/UnrealTour/Track/CircuitScenery.cpp`,
   `Content/Track/SM_EnglishBeech.uasset`, `SM_EnglishOak.uasset`, `SM_OldOak.uasset`
   and their texture/material/material-instance assets). The old low-poly
   "Valley Maple" roadside tree instances are replaced with three CC-BY English
   broadleaves processed from Sketchfab downloads through the `orca/sketchfab-tools`
   tooling (see [CREDITS.md](../CREDITS.md); source packages stay in the git-ignored
   `Saved/Sketchfab/<uid>/`, attribution copies in `Docs/TrackUpgrade/sketchfab/`):
   - `SM_EnglishBeech` — "Beech tree" by evolveduk, 6,017 tris, masked leaf atlas
     with normal maps.
   - `SM_EnglishOak` — spreading oak from "Realistic Tree Pack — Oak, Birch, Pine &
     Willow" by sattorov-murodjon, 96,469 tris (limited to ~10% of tree sites as a
     dense hero oak).
   - `SM_OldOak` — "Oak tree" by massive-graphisme (@greg-l), 7,112 tris.
   `BuildParklandTrees.py` runs headless Blender, joins each model into Bark+Leaves
   slots, re-centres it on the trunk base, normalises it to 10 m tall so the existing
   `Height/1000` instance scaling still yields 6.1-15.4 m trees, and stores textures
   (≤1024 px, leaf alpha preserved). `ImportParklandTrees.py` creates the `M_ParklandBark`,
   `M_ParklandBarkFlat`, `M_ParklandLeaf` (masked, two-sided, soft emissive lift) and
   `M_ParklandLeafFlat` materials plus per-tree material instances and imports the
   three Nanite static meshes with collision disabled. `CircuitScenery.cpp` now
   instances 395 beech, 66 English oak, 314 old oak, 56 alpine fir and 4,155 shrubs
   (831 3D trees and 4,155 shrubs; ~11.0M Nanite triangles of tree geometry at full
   detail). Tree sites and the distant canopy-card belts are unchanged.
6. **Trackside props from Sketchfab** (`Tools/Track/BuildTrackProps.py`,
   `Tools/Track/ImportTrackProps.py`, `Source/UnrealTour/Track/CircuitScenery.cpp`,
   `Content/Track/SM_TyreStack.uasset`, `SM_TrafficCone.uasset`,
   `SM_FireExtinguisher.uasset`, `SM_HayBaleRound.uasset`, `SM_HayBaleSquare.uasset`
   and their textures/material instances). Four CC-BY Sketchfab models were
   processed through headless Blender and Unreal's Python import pipeline (full
   licence record in [`SketchfabAssets.md`](TrackUpgrade/SketchfabAssets.md)
   and `Docs/TrackUpgrade/sketchfab/`):
   - `SM_TyreStack` ("Old, dirty, stacked tires" by ZiemniaQ): decimated to 1,040
     tris, 1.40 m tall. 1,010 instances form continuous tyre walls 95 cm outside
     the surveyed barrier line at Abbey, Brooklands, Copse, Stowe, Vale and Club
     (two stacks per 2 m station, on the flat terrain plane at −5.6 cm, collision
     disabled). Clearly visible at Copse, Stowe and Club in the TourPhoto and
     AutoDrive cameras.
   - `SM_TrafficCone` (cone mesh from "Road Barrier Collection" by Miguel
     Teixeira, 520 tris, 76 cm) and `SM_FireExtinguisher` (Loïc, 2,792 tris,
     62 cm): 12 cones and 6 extinguishers form marshal equipment caches 190 cm
     behind the barrier at one station per tyre-wall corner.
   - `SM_HayBaleRound` / `SM_HayBaleSquare` ("Hay Bales" by FrodoUndead, 2,492 /
     780 tris): 124 round bales and 254 square bales (127 paired sites) are
     scattered across the outer field patchwork 175–560 m from the centreline,
     placed on the terrain height field (including the rolling swells beyond
     300 m) with random yaw and 0.85–1.15 scale.
   All props sit outside the barriers on the visual terrain (no collision
   components, no drivable surface changes).
7. **Fixes made during continuation verification**
   - `M_Verge` custom node failed to compile (HLSL does not allow free function
     definitions inside a material Custom node); rewritten as a local struct with
     member functions like `M_Schist`.
   - New terrain triangles were wound counter-clockwise (back-face culled); reversed
     to UE clockwise-from-above winding.
   - Removed stale unused `T_SS_4/5/6.uasset` assets left from an earlier import pass.
   - `BuildSilverstone.py` no longer overwrites `Venue.bin` with the old 41-layer
     2024 format; it now only regenerates the physics survey `Silverstone.inl` and
     points to `BuildSilverstoneVenue.py`.
   - `ImportParklandTrees.py` initially left `WorldGridMaterial` on the imported tree
     slots because `static_materials` is a copy; it now uses `mesh.set_material()`
     and verifies the saved slot materials.

No road width, centreline, kerb or drivable surface height was changed. Collision
layers are still exactly the original six wall layers (0, 1, 2, 13, 31, 34; 161,686
triangles) and six flat ground layers (32, 44, 52, 55, 56, 59; 138,013 triangles) at
the original flat heights. Verified against the saved original `Venue.bin`: identical
vertex/triangle counts for every collision layer.

## References collected

- Formula 1 — "What's in a name? The history behind Silverstone's iconic corners"
  (18 bends; Abbey T1, Farm T2, Village T3, The Loop T4, Aintree T5, Brooklands T6,
  Luffield T7, Woodcote T8, Copse T9, Maggotts/Becketts/Chapel T10-14, Stowe T15,
  Vale T16, Club T17/18):
  https://www.formula1.com/en/latest/article/whats-in-a-name-the-history-behind-silverstones-iconic-corners.4Q3miKVCXBkz5rKtyYnL5z
- Formula 1 — 2024 British Grand Prix facts and driver verdict (5.891 km, 18 turns,
  5 g through Maggotts/Becketts/Chapel):
  https://www.formula1.com/en/latest/article/need-to-know-the-most-important-facts-stats-and-trivia-ahead-of-the-2024-british.3OknzgCmrIA3x5wzs7adIX
- Motorsport.com — 2024 track-limits update (gravel-trap and white-line changes at
  Copse and Stowe):
  https://www.motorsport.com/f1/news/f1s-austria-track-limits-solution-deployed-at-silverstone-too/10631374/
- F1 Chronicle — Silverstone corner-by-corner track guide (Abbey flat-out right,
  Farm left kink, Village/Loop complex, Aintree onto Wellington Straight, Brooklands,
  Luffield/Woodcote, Copse, Maggotts/Becketts/Chapel, Stowe, Vale/Club):
  https://f1chronicle.com/silverstone-track-guide-a-corner-by-corner-breakdown/
- Oversteer48 — Hamilton Straight and Wing/pit-complex spectator layout:
  https://oversteer48.com/silverstone-hamilton-straight
- The Athletic — Silverstone track breakdown (turns 1-14, Wellington Straight):
  https://www.nytimes.com/athletic/4672223/2024/07/04/silverstone-circuit-british-grand-prix-f1/
- Supplied source model: *Silverstone Circuit 2024 layout* Blender GLB export
  (v4.4.56, SHA-256 `2dcf28cbe7a3f7831bb0331db7a6f6965bc990e0d3768c620252d0dbf6141a9e`),
  credited in `CREDITS.md`.

## Circuit layout and corner verification

Survey length is 5,890.92 m (official 5.891 km) with 2,946 uniform stations and 18
bends, driven clockwise. Corner sequence, directions and station windows in
`Source/UnrealTour/Track/CircuitLayout.cpp` match the real 2024 GP circuit:

| Turn | Name | Stations (m) | Direction | Notes / reference check |
| --- | --- | --- | --- | --- |
| 1 | Abbey | 225-345 | Right | flat-out right onto Farm; kerb and run-off present |
| 2 | Farm | 410-580 | Left | quick left kink, pit exit merges near here |
| 3 | Village | 720-822 | Right | tight right, heavy braking |
| 4 | The Loop | 865-975 | Left | slowest hairpin, ~90 km/h |
| 5 | Aintree | 1030-1180 | Left | opens onto Wellington Straight |
| 6 | Brooklands | 1760-1940 | Left | end of Wellington Straight, long braking |
| 7 | Luffield | 1975-2205 | Right | long sustained right |
| 8 | Woodcote | 2210-2530 | Right | sweeping right onto old pit straight |
| 9 | Copse | 2850-3080 | Right | fast right; grandstands and run-off |
| 10-14 | Maggotts / Becketts / Chapel | 3410-3530 L, 3535-3650 R, 3680-3820 L, 3830-3980 R, 4000-4150 L | alternating | high-speed esses onto Hangar Straight |
| 15 | Stowe | 4800-5060 | Right | end of Hangar Straight; gravel and grandstands |
| 16 | Vale | 5355-5425 | Left | hard braking |
| 17-18 | Club | 5430-5510, 5515-5725 | Right | final complex onto Hamilton Straight |
| - | Hamilton Straight | 5725-wrap-225 | Straight | start/finish, Wing/pit complex, grid boxes, "Silverstone" gantry |

Sector splits used by the HUD/tests are at 1,747.6 m and 4,114.2 m. The 2024
track-limits solution (extended gravel at Copse/Stowe, white-line positioning) is
already represented in the supplied 2024 model's kerb/run-off/gravel layers (32, 44,
59); those layers were kept at their original geometry and heights. No obvious
layout mismatch was found; no layout correction was needed or made.

## Before / after evidence

Source PNGs (1600×900, Scalability 3, offscreen):

- Before (main `ddd9fe8`): `Saved/Analysis/Baseline/base_0.png` … `base_4.png`
- After (branch): `Saved/Analysis/v10/shot_0.png` … `shot_4.png`
- In-game rendered lap (AutoDrive, 173 km/h benchmark driver, 8 stations):
  `Saved/AutoDrive/TrackUpgradeProps/station-0025m.png` … `station-5840m.png`

Committed copies (JPEG q88, 1600×900) in `Docs/TrackUpgrade/`:

- `before-01-hamilton-straight-wing.jpg` / `after-01-hamilton-straight-wing.jpg`
- `before-02-becketts-maggotts.jpg` / `after-02-becketts-maggotts.jpg`
- `before-03-stowe.jpg` / `after-03-stowe.jpg`
- `before-04-club.jpg` / `after-04-club.jpg`
- `before-05-aerial-overview.jpg` / `after-05-aerial-overview.jpg`
- `lap-01-hamilton-straight.jpg`, `lap-02-abbey.jpg`, `lap-03-brooklands.jpg`,
  `lap-04-copse.jpg`, `lap-05-becketts.jpg`, `lap-06-stowe.jpg`, `lap-07-club.jpg`,
  `lap-08-club-exit.jpg`
- `detail-tyre-wall-stowe.jpg`, `detail-tyre-wall-club.jpg` (crops of the new
  tyre walls from the TourPhoto Stowe and Club cameras)

Visual result: the infinite-looking airfield crop grid is replaced by hedged English
field patchwork and rolling horizon, turf is brighter and more natural, and the
trackside gains flags, rescue/service vehicles, cranes, marshals, cameras, distance
boards, tents, textured English beech/oak trees replacing the low-poly alpine
maples, stacked-tyre walls and marshal caches at the main braking corners, and hay
bales across the surrounding farmland, while the road, kerbs, run-offs, Wing, pit
building, gantry, grandstands, bridges and catch fencing keep their surveyed
placement.

## Validation (all run on 2026-12-22 local time, built from this branch)

- **Build**: `.\Build.cmd` — `UnrealTourEditor Win64 Development` succeeded
  (UnrealEditor-UnrealTour.dll rebuilt after the final C++ edit).
- **Full editor/headless suite**: `.\Check.cmd -ExistingBuild` — exit 0.
  - Editor automation: `UnrealTour.Audio.Drive`, `Camera.Look`, `Camera.Response`,
    `Display.Telemetry`, `Drive.GripAndTiming`, `Drive.Manual`, `Drive.ProductionUltra`,
    `Drive.RacingPlan`, `Track.Circuit`, `Vehicle.Geometry` — all `Success`.
  - `TOUR SMOKE PASS` (4 contacts), `TOUR PROBE PASS` (max 157.181 km/h, 0 contact loss),
    `TOUR LAP PASS` (261.245 s, 0.913 m max error, 0 contact loss),
    `TOUR AI PASS laps=2` (lap 1 157.221 s, lap 2 155.493 s, 0 hits/contact loss/recovery).
    Lap times match the main-branch baseline in `Docs/IntegratedSU7.md`
    (157.221 / 155.493 s), confirming unchanged driving physics/route.
- **Fixed-timestep sweep**: `.\Measure.cmd` — Probe and LapTest PASS at 60, 120 and
  240 Hz (LapTest 261.235 / 261.245 / 261.259 s; Probe max 157.222 / 157.181 /
  157.160 km/h).
- **Kerb / surface / ground check**: `-TourGroundCheck -benchmark -UseFixedTimeStep -FPS=60`
  → `TOUR GROUND PASS frames=1938 errors=0`; `seams and crossings samples=101610
  mismatches=0 wallRejected=1`; kerb sampling impulse error ≤ 0.749 %, crest error
  ≤ 0.244 cm, 0 skipped cases; contact cost p99 40.099 µs (limit 750 µs); wheel drop
  check passed. Wheels CSV in `Saved/GroundTrackUpgrade/wheels.csv`.
- **Rendered in-game lap**: `Tools/AutoDrive.ps1 -ExistingBuild -Laps 1 -Hz 60
  -Shots 25,300,1800,2900,3720,4875,5510,5840 -Output Saved\AutoDrive\TrackUpgradeProps`
  → `passed`, exit 0, lap 226.405 s (173 km/h benchmark driver), 0 hits / 0 contact
  loss / 0 recoveries, 8 screenshots. 13,584 frames: mean 9.235 ms (108.28 FPS),
  p50 9.062 ms, p99 11.066 ms, max 493.4 ms (first-use hitch/shader warm-up; includes
  screenshot capture). The previous tree-only build measured 109.06 FPS in the same
  way (`Saved/AutoDrive/TrackUpgradeTrees`), so the props add no measurable 900p cost
  in this window; the earlier terrain-only build measured 90.72 FPS in a noisier
  window (`Saved/AutoDrive/TrackUpgradeLap`).
- **Kerbs/surface recheck after props**: `-TourGroundCheck` → `TOUR GROUND PASS
  frames=1938 errors=0`; `seams and crossings samples=101610 mismatches=0
  wallRejected=1`; contact cost p99 32.499 µs, max 560.7 µs (limits 750 / 6000 µs);
  ground cache unchanged at 261,707 triangles / 17,410 cells (`Saved/Logs/GroundCheckProps.log`).
- **Clean rendered throughput reference run** (`-TourAI -TourAILaps=1
  -UseFixedTimeStep -FPS=60 -FixedSeed -NOINI -DeterministicAudio`, 1600×900,
  `Scalability 3`, no screenshots): `TOUR AI PASS laps=1`, lap 157.221 s; 9,433
  frames, mean 17.376 ms (57.55 FPS), p99 35.579 ms. This run overlapped with other
  workers' UnrealEditor processes on the same machine (canonical and vehicle
  worktrees were rendering concurrently), so it is not directly comparable to the
  earlier isolated-machine 123.005 FPS (Epic) figure in `Docs/IntegratedSU7.md`.
- **Geometry/content cost**: venue 41 → 57 layers, 1,321,135 → 1,836,823 vertices and
  738,207 → 1,067,045 triangles (+515,688 vertices, +328,838 triangles, +44.5 % venue
  triangles); `Venue.bin` 39.3 MB → 55.1 MB; 57 layer textures. Terrain triangles
  dropped from 134,400 to 65,600 vertices 33,166. Physics ground cache is unchanged
  in scale (261,707 triangles vs 261,705 baseline, 17,410 cells, 25,052,168 bytes;
  the 2-triangle delta is two sliver faces crossing the 1e-8 area filter, the six
  ground layers themselves have identical triangle counts).
  Parkland trees add 3 Nanite static meshes (6,017 / 96,469 / 7,112 triangles), 9
  textures (≤1024 px), 4 base materials and 6 material instances; 775 new tree
  instances replace 853 old maple instances (~11.0M Nanite source triangles,
  51.6k triangles per site averaged over the 16% of tree sites that are 3D).
  Trackside props add 5 non-Nanite static meshes (1,040 / 520 / 2,792 / 2,492 / 780
  triangles), 7 textures (≤1024 px), 2 base materials and 4 material instances;
  instances: 1,010 tyre stacks (~1.05M tris), 12 cones, 6 extinguishers, 124 round
  and 254 square hay bales (~0.51M tris) — about 1.58M prop triangles in total,
  all instanced with collision disabled.

## Merge guidance

- Source files touched: `Source/UnrealTour/Track/CircuitScenery.cpp`,
  `CircuitScenery.h`, `CircuitVenue.cpp`, `TourTrack.cpp`;
  `Tools/Track/CreateTrackMaterials.py`, `ImportSilverstone.py`,
  `BuildSilverstone.py`, new `BuildSilverstoneVenue.py`, `BuildParklandTrees.py`,
  `ImportParklandTrees.py`, `BuildTrackProps.py`, `ImportTrackProps.py`,
  `Tools/Track/README.md`, `CREDITS.md`, `Docs/TrackUpgrade/SketchfabAssets.md`.
- Content (Git LFS): `Content/Silverstone/Venue.bin`,
  `Content/Track/Silverstone/M_Venue.uasset`, `M_Wire.uasset`, the 57 `T_SS_*.uasset`
  (41 modified + 16 new), `Content/Track/M_Verge.uasset` plus the other `M_*.uasset`
  regenerated by `CreateTrackMaterials.py`, and the new tree assets
  (`SM_EnglishBeech`, `SM_EnglishOak`, `SM_OldOak`, `T_EnglishBeech_*`,
  `T_EnglishOak_*`, `T_OldOak_*`, `M_ParklandBark*`, `M_ParklandLeaf*`, `MI_*`),
  and the prop assets (`SM_TyreStack`, `SM_TrafficCone`, `SM_FireExtinguisher`,
  `SM_HayBaleRound`, `SM_HayBaleSquare`, `T_TyreStack_*`, `T_TrafficCone_*`,
  `T_FireExtinguisher_*`, `T_HayBaleRound_Base`, `M_PropSurface*`, `MI_TyreStack`,
  `MI_TrafficCone`, `MI_FireExtinguisher`, `MI_HayBale`).
- Likely conflicts: only other workers editing the same track files. The
  reflections/visual worker owns `Source/UnrealTour/Rendering/**` and surface
  materials; `M_Circuit`/`M_Verge` live in `Content/Track/` and may be regenerated by
  both — if both branches touch them, re-run `CreateTrackMaterials.py` from the merged
  `Tools/Track/CreateTrackMaterials.py`. The AI worker changes `TourRacingDriver`/
  route planning, not these files. No reflection, lighting, vehicle, sound, input or
  AI logic was edited.
- Run the rebuild chain in `Tools/Track/README.md` (BuildSilverstoneVenue.py →
  ImportSilverstone.py → CreateTrackMaterials.py → BuildParklandTrees.py →
  ImportParklandTrees.py → BuildTrackProps.py → ImportTrackProps.py) if content
  is regenerated; the committed `.uasset`/`.bin` files are already consistent on
  this branch. The Sketchfab source packages are not committed; re-download them
  by UID as listed in `Tools/Track/README.md` and `SketchfabAssets.md`.

## Remaining limitations

- The environment remains the supplied Silverstone 2024 model plus procedural parkland;
  it is not a photoreal scan. Grandstand crowds and far terrain fields are stylised,
  and the new terrain is single 65.6k-triangle procedural mesh (no Nanite/LODs).
- Distant tree belts remain crossed alpha cards (`M_Grove`); only the ~24% of tree
  sites that use 3D instances were upgraded. The spreading `SM_EnglishOak` is 96k
  triangles and is capped at ~10% of 3D sites; a clean 4K Ultra benchmark should
  confirm its cost on lower-end GPUs.
- Trackside props are placed from the surveyed centreline/wall distances and fixed
  field grid, not hand-authored against individual venue meshes; they are visual
  only (no collision) and intentionally sit just outside the barriers. The marshal
  extinguishers/cones are small at typical TV camera distances. Pit boards, extra
  crowd barriers and replacement grandstands were evaluated but left out for
  material/texture budget and to avoid conflicting with the supplied 2024 venue.
- Weather/lighting was not changed (owned by the visual worker); only material
  response parameters per venue layer and the `M_Verge` terrain material were added.
- FPS benchmark was contaminated by concurrent workers; a clean isolated 4K/Ultra
  throughput measurement should be repeated after all workers merge.
- Branded sponsor artwork in the supplied model beyond the retained "Silverstone"
  gantry/Hilton lettering is limited to what the source model contains; new
  Sky/garish sponsor banners were not invented.
