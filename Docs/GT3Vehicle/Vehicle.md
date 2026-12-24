# Lamborghini Huracan GT3 vehicle

Branch `orca/gt3-vehicle`, worktree
`C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools`, started from local
main `6477b1b`. This document covers the selectable GT3 car: model source and
licence, processing pipeline, real specs, physics profile, selection, HUD and
audio hooks, validation evidence, benchmark results and limitations.

## 1. Model, licence and attribution

| Field | Value |
|---|---|
| Model | **Lamborghini Huracan GT3** (Iron Dames #83 livery) |
| Author | **toddeppe** — https://sketchfab.com/toddeppe |
| Source | https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110 |
| UID | `96b91c8d81ba4152bb4c7e3c0e59a110` |
| Licence | **CC BY 4.0** — https://creativecommons.org/licenses/by/4.0/ (embedded in glTF `asset.extras` and Sketchfab API metadata) |
| Downloaded | 2026-12-24 via `Tools/Sketchfab/sketchfab.ps1 download ... --out Saved/GT3Vehicle/source --force` |
| Raw package | glTF archive 72.7 MiB, 22 files / 93.3 MiB extracted, 19 textures, 6 materials, 109 meshes, 818,329 glTF triangles, 0 animations |
| Attribution record | `Saved/GT3Vehicle/source/ATTRIBUTION.txt` / `.json` (raw package stays git-ignored); credit added to `CREDITS.md` |

Required credit (keep with distributed builds):

> [Lamborghini Huracan GT3](https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110)
> by [toddeppe](https://sketchfab.com/toddeppe) is licensed under
> [Creative Commons Attribution 4.0 International](https://creativecommons.org/licenses/by/4.0/).

Changes made by UnrealTour: normalized scale/origin/wheel pivots, split into
body/wheels/calipers, reduced secondary texture maps to 1K (base colour/livery
maps kept at 2K), built Unreal PBR materials (masked body, translucent
glass/lights, dedicated brake-light emissive slot), split the brake-light mesh
out of the glass slot, and added the GT3 physics/HUD profile. No endorsement
by the author, team, manufacturers or sponsors is implied. The Iron Dames
livery and sponsor marks belong to their respective owners; the CC BY licence
covers the model, not trademark rights.

Candidate comparison (19 models evaluated, rejected re-uploads/AI/ripped
assets): `SketchfabEvaluation.md`. Reference links and Wikimedia photo
credits: `References.md`.

## 2. Asset statistics and quality bar

| Item | SU7 Ultra (bar) | Huracan GT3 (shipped) |
|---|---:|---:|
| Triangles | 112,883 | **818,327** (7.2x) |
| Shell / wheels / brakes | 74,195 / 4x8,696 / 4x976 | 729,713 / 4x18,802 or 18,801 / 4x3,352 |
| Static mesh assets | 5 (`SM_Sable_*`) | **9** (`SM_GT3_Shell`, `SM_GT3_WheelFL/FR/RL/RR`, `SM_GT3_BrakeFL/FR/RL/RR`) |
| Source parts | 45 sections | 109 source meshes merged into 9 assets |
| Material slots | 20 procedural finishes | 5 shell slots + 2 wheel slots + 1 brake slot: `BODY, CHASSIS, GLASS, BRAKELIGHT, INTERIOR, TIRE, WHEEL` |
| Materials | 1 procedural master (`M_Coachwork`) | 4 masters (`M_GT3Coachwork`, `M_GT3Body`, `M_GT3Interior`, `M_GT3Glass`) + 7 instances (`MI_GT3_*`) |
| Textures | none (procedural) | **19 PBR maps**: 4 at 2048 px (BODY base/ORM/normal, GLASS base) and 15 at 1024 px (CHASSIS/INTERIOR/TIRE/WHEEL base/ORM/normal, GLASS emissive/ORM/normal) |
| Livery | procedural stripes/decals | 2K UV-mapped Iron Dames #83 livery, sponsor decals, carbon, tire lettering |

Content breakdown by source material: BODY 505,425 tris (18 parts), INTERIOR
193,624 tris (23 parts), WHEEL 78,886 tris (32 parts), CHASSIS 20,628 tris
(16 parts), TIRE 9,728 tris (4 parts), GLASS 9,646 tris (15 parts), BRAKELIGHT
390 tris (1 part). Measured model dimensions: **4.660 m long, 2.192 m over
mirrors (2.05 m body), 1.569 m to antenna tip (1.17 m roof), 2.650 m
wheelbase**, 42/58 static weight split, 0.7992 m hub half track, normalized
0.340 m rolling radius. Blender shell bounds: X -1.985..2.674 m, Y
-1.097..1.095 m, Z +0.047..1.569 m above ground.

The model includes a full interior (roll cage, seat, harness, steering wheel,
window net, dash), engine bay/cover, exhausts, diffuser, rear wing, splitter,
dive planes, vents, headlights/DRLs/tail lights, drilled rotors, Brembo
calipers, centre-lock wheels and suspension components. Studio renders are in
`renders/`, in-game captures in `ingame/`, and side-by-side comparisons with
real Iron Dames #83 photos in `comparisons/` (`side_right_vs_reference.jpg`,
`side_left_vs_reference.jpg`, `rear34_vs_reference.jpg`,
`rear_vs_reference.jpg`, `front34_vs_reference.jpg`). The livery, wing,
splitter, diffuser, wheels, stance and sponsor layout line up with the real
car; the model carries Michelin tire lettering and the 2023/24 #83 livery.

## 3. Processing pipeline

Full rebuild commands and hierarchy analysis are in `Tools/Vehicle/GT3.md`.
Summary:

1. `Tools/Vehicle/PrepareGT3.py` bakes glTF transforms, centres the car,
   places the origin at the CG (42% front static share) and 50 cm above the
   ground, scales front/rear wheel+brake assemblies about their hubs to a
   shared 0.340 m rolling radius, splits Shell / 4 Wheels / 4 Brakes, and
   exports 9 FBX files plus `GT3.blend` and `gt3_manifest.json`.
   `Glass-BrakeLight` is split into its own `BRAKELIGHT` slot. UV layers are
   reduced to 4 channels for BODY/INTERIOR (UV0 base colour, UV1
   metallic-roughness, UV2 normal, UV3 occlusion) and 1 channel for the rest.
2. `Tools/Vehicle/PrepareGT3Textures.py` writes UE-ready 2K/1K PNGs.
3. `Tools/Vehicle/CreateGT3Materials.py` imports 19 textures (sRGB/linear,
   normal maps with Flip Green Channel for DirectX) and builds the master
   materials and material instances.
4. `Tools/Vehicle/ImportGT3Assets.py` imports the 9 FBX static meshes with
   the same settings as `ImportSableStaticMeshes.py` (normals + MikkTSpace,
   `convert_scene`, no collision), assigns the `MI_GT3_*` instances by slot
   name, and asserts bounds, hub pivots, slots and materials.
5. `Tools/Vehicle/RenderGT3.py` + `Tools/Vehicle/MakeGT3ComparisonSheets.ps1`
   produce the studio renders and comparison sheets.

Runtime rendering: `ATourCarBody::BeginPlay` loads the 9 static meshes when
the registry selects `GT3`, hides the procedural Kestrel meshes, attaches
each wheel/caliper mesh at `GT3Layout.Hub(I)`, reuses the existing wheel spin
/ steer pose code and creates a dynamic instance of `MI_GT3_BrakeLight` on
the `BRAKELIGHT` slot so braking raises `EmissiveStrength` from 2.4 to 9.0.
All other GT3 materials are baked onto the meshes (no runtime finish lookup).
`GT3Layout` is `{Front 153.7, Rear 111.3, HalfTrack 79.92, Radius 34.0}` cm.

## 4. Real car specs and physics profile

Real Huracan GT3 EVO2 data and sources are in `References.md`:

| Parameter | Real car (published) | Game profile |
|---|---|---|
| Engine | 5,204 cc NA V10, mid-rear | NA V10 torque curve, idle 1,300 rpm, upshift 8,400, redline 8,600 rpm |
| Power | 470 kW / 640 PS at 8,250 rpm | 470.7 kW peak at 8,250 rpm (`PeakPowerW`) |
| Torque | 570 Nm at 6,500 rpm | 570 Nm plateau 4.2k-7.0k rpm, ~545 Nm at 8,250, soft limiter at 8,600 |
| Gearbox | 6-speed sequential, RWD, mechanical locking differential | 6-speed auto-sequential ratios `{2.85, 1.95, 1.48, 1.20, 1.00, 0.86}`, final 4.37, efficiency 0.92, 0.04 s shift cut, engine braking 55 Nm, load-share LSD sharing clamped 25-75% per rear wheel |
| Weight | 1,250 kg base; BoP 1,330-1,370 kg with ballast | **1,300 kg** (driver/fuel included) |
| Distribution | 42 / 58 front/rear | 42/58; front axle +153.7 cm, rear -111.3 cm from CG |
| Dimensions | 4,555 x 2,050 x 1,103 mm; wheelbase 2,648 mm; track ~1,680/1,640 mm | model 4,660 x 2,050 body (2,192 mirrors) x 1,170 roof; wheelbase 2,650 mm; hub track 1,598 mm |
| Tyres | Michelin slicks | `TourBrakeGrip::FCompoundSpec::RaceSlickGT3()` (DryMu 1.44, load-sensitive, thermal/wear state) |
| Aerodynamics | Fixed wing, carbon floor/diffuser; more downforce than GT3 EVO | `TourAero::FAeroMap::GT3Race()`: **ClA 2.40, CdA 0.95, 44% front downforce**, pitch/roll/yaw/draft sensitivities, per-wheel downforce, no active airbrake |
| Brakes | Brembo calipers, iron rotors, ABS/EBD | `TourBrakeController::FControllerConfig::GT3Race()` hardware/thermal, ABS+EBD with base front share 0.58 (range 0.42-0.78, reference share 0.42), **no regen** (`FRegenSpec` zeroed, controller regen off) |

### Physics implementation

- `TourVehicleRegistry` (`Source/UnrealTour/Vehicle/TourVehicleRegistry.h/.cpp`)
  is the single source of truth for both vehicles: id, display names, credit,
  mass, wheel layout, engine/gearbox and aero parameters. `Selected()` reads
  `-TourCar=<id>` (case-insensitive; aliases `GT3`, `Huracan`, `Huracan-GT3`,
  `Lamborghini`, `Lambo`, and `SU7`, `Ultra`, `Xiaomi`); anything else logs a
  warning and falls back to SU7.
- `TourUltra::FVehicleProfile` (`UltraDrive.h`) is embedded in
  `FVehicleState`. Defaults equal the calibrated SU7 values, so every SU7
  path is unchanged. `ATourDriver::BeginPlay` calls
  `TireState.ApplyProfile(TourVehicleRegistry::MakeProfile(CarSpec))`; for the
  GT3 profile `Reset()` enables slicks, disables the road launch-traction cap,
  turns off regen, sets GT3 EBD/assists and resets the gearbox state.
- `TourContact.h` / `TourParticle.h` / `TourContactSim.cpp`: the solver uses
  the profile's mass, axle positions, half track and wheel radius when the
  profile is GT3; the SU7 branch executes the original expressions verbatim so
  the calibrated SU7 envelope stays bit-identical (verified against baseline).
  FBody carries `MassKg` (default `FSpec::Mass`).
- `UltraDrive.cpp::Step`: a GT3 branch evaluates the fixed-wing aero map,
  disables regen torque/energy, and runs the RWD drivetrain: engine rpm from
  rear wheel speed through the selected gear, clutch-slip launch revs, shift
  schedule with 40 ms torque cut, engine braking off throttle, rear torque split
  by loaded capacity, and per-wheel tire force evaluation reusing the existing
  FrictionEllipse / combined-slip / thermal state code. Front wheels never
  receive drive force; the EV battery is never drained. `Out.Rpm[0..2]` and
  `Out.Gear` carry engine rpm and sequential gear for HUD/audio.
- `TourContactSim` aero application already supports per-wheel downforce when
  `bAeroGT` is set, so the GT3 uses the same path; `TourMode.cpp` applies
  downforce at the profile axle positions on the non-scheduled path and uses
  `TireState.Profile.MassKg`/`WheelRadiusM` everywhere.
- `Chassis` collision box for GT3 is 230 x 100 x 30 cm (SU7 remains
  244 x 98 x 33); mass is overridden to 1,300 kg.
- Grip scale (`-TourGripScale=`) and brake mode overrides
  (`-TourBrakeMode=`) still work; `-TourPhysicsCompat` and `-TourLegacy` apply
  to the SU7 only (the GT3 profile always runs active physics).
- AI planner: `FVehicleEnvelope::UseGT3` (`TourRacingDriver.cpp`) models the
  GT3 with 1,300 kg, 0.58 rear-driven grip share, 1.44 slick mu, 470.7 kW
  wheel power, 18.4 kN first-gear force, GT3 drag and an 81 m/s redline top
  speed; `SetPowerBudget` is skipped for GT3.

### Measured behaviour

- `UnrealTour.Drive.GT3Profile` (pure physics, 30 s straight launch, 240 Hz):
  **0-100 km/h 3.31 s, 0-200 km/h 7.26 s, 292.4 km/h max, 6th gear, 5 shifts,
  max rpm 8,572, front drive exactly 0, battery SOC unchanged (0.96)**.
- `UnrealTour.Vehicle.GT3`: registry aliases, profile geometry, all 9 GT3
  static meshes, material slots/instances, shell bounds (466.0 x 219.2 x
  152.2 cm), wheel radius/pivots (34 cm, centred) and brake bounds pass.
- In-game: `-TourCar=GT3 -TourSmoke` → `TOUR SMOKE PASS contacts=4
  pos=X=2079.4 speed=0.00`; racing-driver AutoDrive
  (`-TourCar=GT3 -TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60`):
  laps **142.857 s / 139.762 s**, max **268.7 km/h**, max error 5.084 m, 0
  contact-loss frames, `TOUR AI PASS laps=2`; benchmark AutoDrive
  (`Run-AutoDrive.cmd -Car GT3 -Laps 1 -Hz 60 -CapKph 173 -Headless`):
  1 lap **229.0 s**, max 170.1 km/h, max error 0.674 m, 0 chassis hits, 0
  contact loss (same clean result rendered with station screenshots:
  `Saved/AutoDrive/GT3-shots/station-*.png`).

## 5. Selecting and driving the GT3

```powershell
# Manual driving with the HUD and chase/inspection camera
.\Play.cmd -TourCar=GT3

# Interactive AutoDrive
.\DriveAI.cmd -TourCar=GT3

# Headless or rendered benchmark AutoDrive
.\Run-AutoDrive.cmd -Car GT3 -Laps 2 -Headless -ExistingBuild
.\Run-AutoDrive.cmd -Car GT3 -Laps 1 -Shots 150,800,1800 -ExistingBuild

# Direct game command (used for validation)
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -TourCar=GT3 -TourSmoke -UseFixedTimeStep -FPS=120
```

- Default (no `-TourCar`) remains **SU7**; every existing script, test and
  benchmark is unchanged. `-TourCar=SU7` is equivalent to the default.
- Alias ids accepted: `GT3`, `Huracan`, `Huracan-GT3`, `Lamborghini`, `Lambo`.
  Unknown ids log `TOUR car='...' is not a known vehicle; using SU7.`
- HUD (`TourDisplay.cpp`): under the track title the car name is shown
  (`LAMBORGHINI HURACAN GT3` / `XIAOMI SU7 ULTRA`); for GT3 the centre frame
  shows gear **1-6** (plain integer), speed, `V10 5.2 / <rpm> RPM / 6-SPEED
  SEQUENTIAL`, wheel power in kW, brake pressures/disc/pad/fluid temperatures
  and an 8,600 rpm rev strip. Holding **K** shows model credits: Silverstone
  (Dave Love SketchFab, CC BY 4.0) and the Huracan GT3 (toddeppe, CC BY 4.0).
- Audio: `TourMode` feeds the real engine gear and rpm (`Powertrain.Gear`,
  `Powertrain.Rpm[0]`) to the existing petrol racing voice, which adds shift
  cuts/blips/clunks, limiter, overrun and gear whine from those values;
  `TourSound.cpp` accepts up to 9,000 rpm (SU7's tach never exceeds 8,200, so
  its audio is unchanged). The synthesizer remains the project's racing-six
  design; a dedicated V10/10-cylinder voicing was not authored (limitation).
- Reset (`R`/`Y`) calls `TireState.Reset()`, which keeps the GT3 profile and
  resets gearbox, rpm state, tires and brakes. Changing car requires relaunching
  with a different `-TourCar=` value.
- Camera: GT3 chase boom is pulled in 10% (`Mount*=0.90`) and photo/inspection
  targets are shifted +34.5 cm forward to the body centre so the car is framed
  like the SU7.

## 6. Integration notes for main-menu / settings workers

There is no vehicle-selection registry on main yet (the main-menu/settings
branches in this repository had no vehicle code at the time of writing), so
this branch introduces a small, self-contained catalogue and selector:

- **Catalogue**: `TourVehicleRegistry::All()` returns `FVehicleEntry` records
  (`Id`, `DisplayName`, `ShortName`, `CreditLine`, `Kind`, physical specs,
  `LengthM/WidthM/HeightM/WheelbaseM`). `All()[0]` is `SU7`, `All()[1]` is
  `GT3`; `ByKind(EKind)` returns a stable entry.
- **Selection**: the game reads `-TourCar=<Id>` via
  `TourVehicleRegistry::Selected()`. A menu/settings UI can list `All()`,
  persist the chosen `Id`, and pass `-TourCar=<Id>` when launching
  `Play.cmd`/`DriveAI.cmd`/`UnrealEditor.exe` (or append it to the AutoDrive
  options). Unknown values fall back to SU7 with a log warning. A future
  in-game switch would need to spawn a new driver/body (the profile is applied
  in `ATourDriver::BeginPlay`).
- **Display names**: `SU7` → "Xiaomi SU7 Ultra" (`SU7 ULTRA`), `GT3` →
  "Lamborghini Huracan GT3" (`HURACAN GT3`). Use `CreditLine` for a credit
  panel: GT3 → "Lamborghini Huracan GT3 by toddeppe / CC BY 4.0".
- **Code hooks**: `ATourCarBody::IsGT3()` / `GT3Layout` / `Layout()`,
  `ATourDriver::IsGT3()`, `TourUltra::FVehicleProfile::bGT3()`,
  `TourRacingDriver.h::FVehicleEnvelope::UseGT3`. The new test
  `UnrealTour.Vehicle.GT3` checks the registry, assets and materials.
- **Merge conflicts**: no main-menu/settings files are touched. The only
  shared files are `TourMode.cpp/.h`, `TourDisplay.cpp/.h`,
  `TourSound.cpp`, `TourRacingDriver.*`, physics headers, `CREDITS.md`,
  `README.md`, `Check.cmd` and `Tools/AutoDrive.ps1`; keep changes in those
  files small when merging.

## 7. Validation

Environment: Windows, UE 5.9, Blender 5.3.1, PowerShell 7.6.11, RTX-class
GPU (same machine as the SU7 work).

### Build and automation tests

- `Build.cmd` → **Result: Succeeded**.
- `Check.cmd -ExistingBuild` runs the full automation suite: **50 tests
  succeed, 1 fails — `UnrealTour.Drive.ActiveDefaults`**. That failure is
  **pre-existing on pristine main `6477b1b`**: the straight-line 400 m time is
  9.25866 s against tolerance 9.245327 ± 0.012 s (9.257327 upper bound), i.e.
  13.3 ms over; the identical number was reproduced by stashing this branch's
  tracked changes, moving the new source files aside, rebuilding main and
  running the same test. It is left untouched (braking-overhaul calibration,
  outside this task's lane).
- New tests both pass: `UnrealTour.Vehicle.GT3` (assets/registry/materials)
  and `UnrealTour.Drive.GT3Profile` (RWD V10 launch/top-speed envelope).
- Because Check.cmd stops at the failing `ActiveDefaults` entry before its
  game runs, the remaining Check.cmd game steps were run directly with the
  same arguments: SU7 `-TourSmoke` → `TOUR SMOKE PASS` (contacts=4, speed
  0.00); `-TourProbe` → `TOUR PROBE PASS`; `-TourLapTest` → `TOUR LAP PASS`
  (261.857 s, max error 0.805 m, 0 contact loss); `-TourAI -TourAILaps=2` →
  `TOUR AI PASS laps=2` (138.398 s / 137.921 s, 271.1 km/h, 0 contact loss).
  GT3 runs are listed in section 4.

### Rendered FPS benchmark (`-TourMeasure`, 300 frames after warm-up, Scalability 3)

Command: `UnrealEditor.exe UnrealTour.uproject -game -RenderOffscreen -windowed
-ResX=<w> -ResY=<h> -ForceRes -unattended -nosound -nosplash -nop4
-NoLiveCoding -TourMeasure -benchmark -UseFixedTimeStep -FPS=60
-ExecCmds="Scalability 3"` with `-TourCar=GT3` for the GT3 runs and without it
for the SU7 runs. Clean interleaved runs on an idle machine (warm-up
excluded); logs in `Saved/GT3Vehicle/measure_*.log`, raw results in
`Saved/GT3Vehicle/benchmark_final.txt`:

| Resolution | Run | SU7 Ultra FPS | GT3 FPS |
|---|---|---:|---:|
| 1600x900 | 1 | 101.25 | 96.78 |
| 1600x900 | 2 | 106.76 | 103.77 |
| 1600x900 | 3 | 103.44 | 101.50 |
| 1600x900 | **Median** | **103.44** | **101.50** |
| 1600x900 | Mean | 103.82 | 100.68 |
| 3840x2160 | 1 | 43.96 | 43.75 |
| 3840x2160 | 2 | 44.68 | 43.79 |
| 3840x2160 | **Mean** | **44.32** | **43.77** |

Warm-ups excluded: GT3 1600x900 = 101.85 FPS, GT3 4K = 43.94 FPS. The GT3
trails the SU7 by **1.9% on the 1600x900 median** (-2.8% / -2.5% on runs 1-3,
mean -3.0%) and by **1.2% at 4K**, i.e. about the same as run-to-run noise and
well above 60 FPS at 1600x900. Before the machine was quiet, two other
workers' UnrealEditor processes (including a rendered main-menu run) were
active on the same machine; contended samples from that period (SU7 58-92 FPS,
GT3 65-100 FPS at 1600x900) are not used.

### Evidence paths

- Raw source, manifest, logs, renders, benchmark logs (git-ignored):
  `Saved/GT3Vehicle/` (`source/`, `GT3.blend`, `GT3Meshes/`, `gt3_manifest.json`,
  `renders/`, `measure_*.log`, `benchmark_final.txt`, `photo_gt3_final.log`,
  `build_gt3.log`, `check_gt3.log`).
- In-game captures: `Saved/Screenshots/WindowsEditor/ScreenShot00000..00007.png`
  and `Saved/AutoDrive/GT3-shots/station-*.png`; curated copies in
  `Docs/GT3Vehicle/ingame/` (`00_rear_chase_hud.jpg`, `01_front34_low.jpg`,
  `02_rear34_low.jpg`, `03_left_profile.jpg`, `04_right_profile.jpg`,
  `05_rear.jpg`, `06_rear34.jpg`, `07_front.jpg`,
  `08_autodrive_150m_hud.jpg`, `09_autodrive_800m_hud.jpg`,
  `10_autodrive_1800m_hud.jpg`).
- Blender studio renders (16 views, 1600x900, Cycles 48 samples + denoise):
  `Docs/GT3Vehicle/renders/*.jpg`.
- Real-reference comparison sheets: `Docs/GT3Vehicle/comparisons/*.jpg`;
  Wikimedia reference photos and credits in `Docs/GT3Vehicle/references/` and
  `References.md`.
- Raw downloads, attribution records, evaluation thumbnails and search JSON:
  `Saved/GT3Vehicle/source/`, `Saved/GT3Vehicle/search*/`, `Saved/GT3Vehicle/inspect*/`.

## 8. Performance and asset budget

- Vehicle geometry: **818,327 triangles** in 9 static mesh assets (full
  source detail, no decimation). On-disk `Content/Vehicle/GT3` is ~70.8 MB
  across 9 mesh `.uasset`, 19 texture `.uasset`, 4 master materials and 7
  material instances (Git LFS). Runtime textures: 4 x 2K + 15 x 1K PBR maps.
- The GT3 is ~7x the SU7 triangle count but only one car is drawn; the clean
  benchmark above shows a 1.9% median drop at 1600x900 (103.44 -> 101.50 FPS)
  and 1.2% at 4K (44.32 -> 43.77 FPS). Earlier runs
  taken while Blender or other work was active on the same machine were too
  noisy (SU7 58-92 FPS, GT3 65-100 FPS at 1600x900) and are excluded.
- `PrepareGT3.py --decimate balanced|game` is available to collapse interior,
  fastener, engine-cover and body detail (ratio plan printed with
  `--materialize-decimation`) and re-run the UE import if a lower-spec target
  needs a cheaper LOD. Tested export: `balanced` produces 507,470 tris
  (shell 418,856 tris, 24.7 MiB FBX) versus 818,327 full; it has not been
  imported or FPS-benchmarked in UE because the full-detail build only costs
  ~2-3% FPS. The shipped build keeps full detail.

## 9. Limitations and remaining work

- **Model/licence**: single Iron Dames #83 livery; no damage/dirt variants,
  no openable doors, simple antenna; interior is static (no rig). Livery and
  sponsor marks are third-party trademarks; CC BY 4.0 covers the model only.
  Alternative original candidates were either lower fidelity (takeoverteam
  Huracan GT3) or generic (toddeppe "Race Car 01"); see `SketchfabEvaluation.md`.
- **Estimated physics data**: published power/torque/weight/dimensions are used;
  torque-curve shape, gear ratios/final drive, aero ClA/CdA/balance, EBD base
  bias and CG height proxy are engineering estimates (no public GT3 aero map
  or gear ratios). BoP power/weight limits are not modelled (fixed 1,300 kg,
  640 PS).
- **Drivetrain model**: auto-clutch launch approximation, no selectable
  reverse gear (same control scheme as the SU7, where the pedal only
  accelerates forward/brakes), simplified locking-differential load share
  (not a torque-bias differential), no transmission/engine thermal model.
- **Brakes/tyres**: reuse the project's GT3-class brake hardware/thermal/ABS/EBD
  and RaceSlickGT3 tire model; regen disabled. All-wheel tire thermal/wear
  states still run.
- **Audio**: uses the existing synthesized racing-six petrol voice driven by
  the real engine rpm/gear with shift cuts; no V10-specific cylinder count or
  exhaust voicing.
- **HUD**: GT3 gear/rpm are real drivetrain values; the static SU7 brake/handbrake
  labels remain the shared HUD layout. No dedicated GT3 telemetry page.
- **Camera**: chase boom scaled 0.90 and photo/inspection focus shifted
  +34.5 cm; hood view uses a 15 cm rear sightline lift (SU7 uses 95 cm).
- **Selection UI**: only the `-TourCar=` command-line/registry selector exists;
  no in-game menu row yet (hooks documented above). `AutoDrive.ps1` adds
  `-Car SU7|GT3`.
- **Pre-existing test failure**: `UnrealTour.Drive.ActiveDefaults` fails on
  pristine main by 13.3 ms on the 400 m straight benchmark; Check.cmd
  therefore exits non-zero at that entry even though all 50 other automation
  tests and every game step pass. Fixing it belongs to the braking/physics
  calibration owner (adjust `TourActiveDefaultsTests.cpp` tolerance or the
  active-defaults calibration); this branch does not touch it.
- **Asset size**: full-detail 818k-tri shell + 19 textures add ~71 MB of LFS
  content; if repository size matters more than close-up fidelity, use the
  decimation option or reduce the texture set in `CreateGT3Materials.py`.
- **Glass**: the GLASS slot uses a translucent material with the source alpha
  and emissive map; complex overlapping translucent parts (window net, lenses)
  can sort differently from the Blender reference in some camera angles.
