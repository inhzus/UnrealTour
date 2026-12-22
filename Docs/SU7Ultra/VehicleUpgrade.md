# Xiaomi SU7 Ultra vehicle upgrade

Branch `orca/upgrade-vehicle`, worktree `C:\Users\suun\orca\workspaces\UnrealTour\upgrade-vehicle`,
started from local main `ddd9fe8`. This report covers the continuation pass that
finished the work left uncommitted by the interrupted previous worker and polished
the model, materials and evidence for the owner's fidelity requirements.

## Starting point inspected on resume

- `git status` had uncommitted changes to `Content/Vehicle/{Sable,SM_Sable_*,M_Coachwork}.uasset`,
  `Source/UnrealTour/Vehicle/TourCarBody.cpp`, and `Tools/Vehicle/{CreateCoachwork,ExportSable,ImportSableStaticMeshes}.py`,
  plus untracked `Tools/Vehicle/RefineSU7Ultra.py` and `Tools/Vehicle/RenderSU7.py`.
- The earlier pass had already replaced the placeholder body with the CC-BY SU7
  Max conversion, warped it to 5.112 × 1.970 × 1.467 m, added the fixed wing,
  side livery, splitter/diffuser/skirts, carbon mirror caps, ceramic rotors,
  yellow calipers, rim pinstripes, 20 finishes and updated coachwork shader.
- Its final asset import (`Saved/Sable.bin`, 105,754 triangles) happened after
  its last `Check.cmd` run, so the final content had not been re-validated.
  There was no reference sheet, no side-by-side comparison evidence, no
  commit, and the renders showed several visible fidelity defects: the wing
  strut saddle sat behind the trailing edge, the wing airfoil was reversed,
  endplates were oversized dark checkered paddles instead of the reference
  body-colour fin with carbon cap, the side band did not taper, mirror/endplate
  carbon previews read as blocky checks, the front plate letter "l" was hidden
  by the curved plate, the hood lacked the dual-duct vents, the caliper text
  floated off its mounting face, and the in-game paint was a pale lemon rather
  than the reference golden Lightning Yellow.

## Reference research

Full source links, specs table and local crop index are in
[References.md](References.md). Official dimensions used for the stance check:
5115 × 1970 × 1465 mm with a 3000 mm wheelbase (fixed-wing body). The model
measures 5112.2 × 1970 × 1466.7 mm (2241 mm over mirrors) with axles at UE
X +155 / -145 cm, i.e. within 3 mm of length, 2 mm of width and 2 mm of height
with the wheelbase and wheel radius untouched. Left and right side profile
renders were compared against the official yellow Classic press-car profile
(`Docs/SU7Ultra/comparisons/profile_left_vs_reference.jpg` and
`profile_right_vs_reference.jpg`, the right reference being the mirrored
official left profile): roofline/glasshouse arc, hood length, front/rear
overhang split, rear haunch, wheel-arch fill, livery taper and wing silhouette
line up with the reference.

## Changes made in this continuation pass

### Geometry (`Tools/Vehicle/RefineSU7Ultra.py`, rebuilt from `Saved/baseline_SU7.blend`)

- **Fixed rear wing**
  - Blade airfoil flipped to the correct orientation: rounded leading edge
    faces forward (+X), sharp trailing edge sits aft (-X) and rises 1.6 cm
    for downforce; inverted camber -2.2 cm, thickness 4.7 cm, chord 31.4–34 cm,
    swept tips, 1.6 m span.
  - Endplates rebuilt from a dense Catmull-Rom closed curve as a body-coloured
    swept fin hanging below the blade tip, with a carbon tip cap along the top
    edge, matching the yellow Classic press car (official photos show painted
    outer endplate surfaces and a carbon blade).
  - Twin triangular pylon/brace frames moved so their saddle meets the blade
    underside at 46–82% chord (the previous saddle was behind the trailing edge
    at -2.284…-2.178 while the blade ended at -2.10); smaller plinths sit on
    the deck at y ±0.37–0.44 m with legs 8 mm thick.
- **Side livery (`Side livery band`, `Side Ultra script`)** — reshaped to the
  official Classic band: raked leading edge behind the front arch
  (x ≈ 0.485 bottom / 0.465 top at z -0.185/-0.118), constant 6.7 cm height
  across the front door, then a linear taper from x = -0.28 down to a point on
  the bottom edge at x = -0.98, ending ahead of the rear wheel arch.
- **Dual-duct hood + badge** — added two sculpted teardrop hood vents (dark
  recessed insert conforming to the hood surface, surrounded by a raised
  body-colour lip crown with dense curved sampling) spanning x 1.90–2.255 m,
  angled inboard toward the nose like the official carbon dual-duct hood. The
  gold-framed dark MI badge moved to the nose (x = 2.30 m) where it covers the
  source model's dark oval emblem recess, matching the 24K-gold carbon badge
  position.
- **Front number plate** — built as a gently bowed near-planar show plate that
  bridges the bumper recess instead of following the crease (which previously
  made the plate bulge ahead of the planar "l" stroke and hid it); front
  lettering now reads "SU7 Ultra" cleanly from every angle.
- **Brakes** — caliper profile flattened on its outboard face so the "Akebono"
  lettering sits on the surface instead of 1.5 cm in front of the waisted
  profile; lettering reduced to 60 × 11 mm so it fits between spokes; rotor
  drilling changed from 3 × 12 large holes to 4 × 16 smaller holes
  (r 128/150/172/194 mm), denser like a track carbon-ceramic disc.
- **Side skirt trim** — slimmed (height 16 → 8 mm, shorter run to x -0.90…0.78)
  so it reads as the reference brushed-alloy insert rather than a chrome ledge.
- **Carbon-fibre mirror caps** retained as Carbon (confirmed correct from the
  official feature sheet's carbon-mirror-cap callout), now reading as fine
  weave instead of blocky checks.

### Materials and shading

- `Source/UnrealTour/Vehicle/TourCarBody.cpp`: Paint retuned from linear
  (1, .56, .006) to (1, .44, .003), metallic .36, flake .62 to produce the
  reference saturated golden Lightning Yellow in sunlight (in-game sampled
  paint moved from pale lemon ≈ RGB 239,216,97 to rich gold); Ceramic retuned
  to a darker graphite carbon-ceramic friction face (metallic .64, roughness
  .36, coat .08, brushed .58). `CreateCoachwork.py` / `M_Coachwork.uasset`
  shader is unchanged from the earlier pass (procedural flakes, clearcoat,
  2×2 twill carbon, brushed metal, rubber grain).
- `Tools/Vehicle/RenderSU7.py`: carbon preview material rebuilt from coarse
  checker blocks (7.7 cm cells) to a 2 cm-scale rotated twill weave with
  subtle bump; Clearcoat lowered for a darker carbon read; tail-light emission
  toned down so no channels clip to white; darker tinted glass, ceramic rotor
  and smoked trim; right-hand views now mirror the studio lighting so left and
  right profile renders are lit identically; paint default tuned to #FFB400.

### Asset pipeline

- Re-exported from `Saved/baseline_SU7.blend` → `Saved/SU7.blend` →
  `Saved/Sable.bin` + five FBX static meshes, rebuilt the C++ module, re-imported
  all five `SM_Sable_*` assets and the `Sable` fallback, and re-ran validation
  and benchmarks against the final content.

## Validation results

All commands ran in this worktree on the final assets.

| Check | Result | Evidence |
|---|---|---|
| `Build.cmd` (UnrealTourEditor Win64 Development) | Succeeded (TourCarBody.cpp compiled, DLL linked, 12.6 s) | `Saved/SU7Ultra/build_v2.log` |
| Static mesh import (`ImportSableStaticMeshes.py`) | Exit 0; all 5 assets imported and verified | `Saved/SU7Ultra/import_static_v2.log`, `Saved/Logs/UnrealTour-backup-2026.12.22-14.01.43.log` |
| Shell bounds | min (-250.0, -112.0, -39.1), max (261.2, 112.0, 96.7) cm | slot list: Paint, Carbon, Inlet, Glass, Ivory, Alloy, Red, WhiteLED, Smoked, TailLens, Gunmetal, TailBrake, Stripe |
| WheelL/R bounds | ±36.0 cm radius, Y ±12.5 cm; slots Alloy, Rubber, Gunmetal, Inlet, Caliper, Ceramic | same log |
| BrakeL/R bounds | outboard invariants hold (BrakeL Y -7.8…-0.6, BrakeR Y +0.6…+7.8) | same log |
| `Sable` fallback import + `UnrealTour.Vehicle.Geometry` | Exit 0; Test Completed Result=Success; 45 sections, 112,883 triangles | `Saved/SU7Ultra/geom_import_v2.log`, `Saved/Logs/UnrealTour.log` |
| `Check.cmd -ExistingBuild` | Exit 0 | `Saved/SU7Ultra/check_v2.log` |
| 10 automation tests | Audio.Drive, Camera.Look, Camera.Response, Display.Telemetry, Drive.GripAndTiming, Drive.Manual, Drive.ProductionUltra, Drive.RacingPlan, Track.Circuit, Vehicle.Geometry all Result={Success} | `Saved/Logs/Automated.log` |
| Smoke | `TOUR SMOKE PASS contacts=4 ... speed=0.04` | `Saved/Logs/Smoke.log` |
| Probe (lane change/brake) | `TOUR PROBE PASS ... maxKph=157.181 ... brakeXM=75.060 ... contactLoss=0` | `Saved/Logs/Probe.log` |
| LapTest | `TOUR LAP PASS time=261.245 s ... contactLoss=0 ticks=31350` | `Saved/Logs/LapTest.log` |
| AutoDrive | `TOUR AI PASS laps=2 station=0.2 m time=312.717 s`; laps 157.221 / 155.493 s, maxKph 267.4, contactLoss 0 (identical to earlier pass) | `Saved/Logs/AutoDrive.log` |

Physics, collision, wheel/steering/suspension pivots, HUD and track were not
modified. The only C++ changes are the finish table/material parameters and the
geometry test's expected shell dimensions. Wheel pivots remain at
X +155/-145, Y ±85, Z -14 cm; `ExportSable.py` enforces them and verified 7/7
required wing objects on export.

### Performance and asset budget

Vehicle asset triangles: 105,754 (previous pass) → **112,883** (+7,129, +6.7%);
shell static mesh 74,195 tris / 13 slots, wheels 8,696 tris / 6 slots each,
brakes 976 tris / 2 slots each. Section count is unchanged at 45; no new
texture assets and no extra material slots. In-game render benchmark command:
`-game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -TourMeasure -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Scalability 3"`
(warm shader cache, machine idle, interleaved baseline = main `HEAD` Content
swapped into the same worktree with the same binary, new = final Content):

| Run | Baseline main Content FPS | Final Content FPS |
|---|---:|---:|
| Warm-up (excluded) | 116.30 | 114.27 |
| 1 | 113.43 | 115.95 |
| 2 | 111.89 | 111.53 |
| 3 | 115.07 | 115.09 |
| Median | 113.43 | 115.09 |
| Mean | 113.46 | 114.19 |

Logs: `Saved/Logs/Measure_v4_{WarmNew,WarmBase,New_1..3,Base_1..3}.log`.
The difference is within run-to-run noise (median +1.5%, mean +0.6%); there is
no measurable frame-rate regression from the added detail. Earlier paired
runs while other workers' UnrealEditor processes were active were too noisy
(33–115 FPS) and are not used. Previous-pass warm measurement was 105.66 FPS
(`Saved/Logs/Measure_after_1.log`); the final build reached 115.95 FPS in the
quiet paired runs.

## Visual deliverables

Raw 1600 × 900 outputs and logs stay in `Saved/SU7Ultra/` (gitignored); curated
JPEG copies are committed under `Docs/SU7Ultra/`.

- **Blender studio renders (16 views, 1600×900, Cycles 96 samples)**:
  `Saved/SU7Ultra/final_after/after_{left,right,front,rear,top,front34,rear34,rear34_right,wheel,wheel_rear,wing,low_front,low_rear,front_detail,rear_detail,caliper}.png`
  and committed copies in `Docs/SU7Ultra/renders/`.
- **In-game TourPhoto captures (1600×900 at Silverstone, 38 samples, Scalability 3)**:
  `Saved/SU7Ultra/ingame_v2/ingame_00..07.png` and committed copies in
  `Docs/SU7Ultra/ingame/` (`00_rear_chase_hud`, `01_front34`, `02_rear34`,
  `03_left_profile`, `04_right_profile`, `05_rear`, `06_rear34_right`, `07_front`).
- **Side-by-side vs real reference photos** (`Docs/SU7Ultra/comparisons/`):
  - `profile_left_vs_reference.jpg` (left side profile vs official yellow press car)
  - `profile_right_vs_reference.jpg` (right side profile vs mirrored official left profile)
  - `front_vs_reference.jpg` (front orthographic vs official silver front 3/4)
  - `rear_vs_reference.jpg` (rear orthographic vs official rear close-up)
  - `front34_vs_reference.jpg`, `rear34_vs_reference.jpg`
  - `wheel_vs_reference.jpg`, `wing_vs_reference.jpg`, `hood_vs_reference.jpg`
- **Before/after progression** (`Docs/SU7Ultra/comparisons/`):
  - Blender: `before_after_blender_left.jpg`, `before_after_blender_rear34.jpg`,
    `before_after_wing_closeup.jpg`, `before_after_wheel.jpg` (before =
    `Saved/SU7Ultra/before_final` baseline captures from session start).
  - In-game three stages (main baseline → earlier pass → final):
    `ingame_progression_left.jpg`, `ingame_progression_rear.jpg`,
    `ingame_progression_front.jpg`.
- **Reference crops** committed for self-contained review: `Docs/SU7Ultra/references/`.

Before → after highlights visible in the sheets: the wing now has a forward
leading edge, dark fine carbon blade, body-colour swept endplates with carbon
caps and mid-chord twin struts; the side band tapers to a point with the
"Ultra" cut-out script; the hood shows the two raised dual-duct vents and gold
MI badge; the paint is saturated golden yellow in game; the plate lettering is
complete; carbon mirror caps and aero parts show fine 2 cm twill; the wheel
shows a drilled graphite carbon-ceramic rotor, yellow Akebono caliper and
yellow rim-lip pinstripe.

## Merge guidance

- Touched files are confined to the vehicle lane:
  - `Content/Vehicle/{M_Coachwork,Sable,SM_Sable_Shell,SM_Sable_WheelL,SM_Sable_WheelR,SM_Sable_BrakeL,SM_Sable_BrakeR}.uasset`
    (Git LFS; all 7 modified vs main)
  - `Source/UnrealTour/Vehicle/TourCarBody.cpp` (finish table, material params, geometry test bounds)
  - `Tools/Vehicle/{CreateCoachwork,ExportSable,ImportSableStaticMeshes}.py` (modified)
  - `Tools/Vehicle/{RefineSU7Ultra,RenderSU7}.py`, `Tools/Vehicle/MakeComparisonSheets.ps1`, `Tools/Vehicle/SU7.md` (new/updated)
  - `Docs/SU7Ultra/` (new documentation, renders, in-game screenshots, comparisons, references)
- No track, rendering/lighting, AI driving, physics or HUD source files were
  modified, so the reflection/lighting, track and AI lanes should merge without
  conflicts. The only plausible conflict is `TourCarBody.cpp` if another
  worker edits the same finish table/enum (keep the 20-finish order and the
  `Stripe`/`Ceramic` slots) or `Content/Vehicle/*.uasset` if another worker
  also re-imports the vehicle (re-run the Blender + `ImportSableStaticMeshes.py`
  + `ImportSable` pipeline above after resolving). Git LFS 3.7.1 is required.
- Raw reference photos and logs stay under gitignored `Saved/SU7Ultra/`; the
  committed comparison sheets and curated reference crops are documentation
  only and are not loaded by the game.

## Remaining limitations

- Wheels remain the CC-BY source SU7 Max 5-spoke rims with added yellow
  pinstripe, ceramic rotor and caliper; they are not the exact 21" U-spoke
  forged design from the official option list.
- Front and rear bumper shells remain Max-derived with added Ultra splitter,
  canards, diffuser and carbon trim; the full Ultra bumper intake geometry and
  active front/rear aero details are approximated.
- Hood ducts are conformal relief meshes (dark inserts with raised lips), not
  cut-through ducts, and the roof remains the source tinted glass panel rather
  than a separate 1.7 m² carbon roof skin. The cabin interior is the simplified
  source occupancy mesh.
- Lettering ("SU7 Ultra", "Ultra", "Akebono", "MI", "xiaomi", "北京小米") uses
  Blender font geometry rather than the exact brand typeface; right downforce
  figures/aero balance are not simulated.
- The local reference set contains no straight-on front press photo; the front
  sheet pairs the orthographic render with the official front 3/4 reference.
  There is no right-side official photo in the set, so the right profile check
  uses the horizontally mirrored official left profile.
- Earlier performance samples were noisy while other workers' UnrealEditor
  processes were running; only the quiet interleaved runs are reported.
