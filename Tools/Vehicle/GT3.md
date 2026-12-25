# Lamborghini Huracan GT3 vehicle assets

Adapted from [Lamborghini Huracan GT3](https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110)
by [toddeppe](https://sketchfab.com/toddeppe), licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Keep this credit
with distributed builds containing the model; see `CREDITS.md` and
`Docs/GT3Vehicle/References.md`.

The raw Sketchfab package, prepared blends, textures and FBX files stay in
git-ignored `Saved/GT3Vehicle/`; only the processed Unreal assets
(`Content/Vehicle/GT3/*.uasset`) are committed (Git LFS).

## Pipeline

See [the reproducible recipe](../../Docs/GT3Vehicle/Pipeline.md) for prerequisites,
alternate exports, material-only rebuilds and measurement.

| Step | Script / command | Output |
|---|---|---|
| 1. Download | `Tools/Sketchfab/sketchfab.ps1 download 96b91c8d81ba4152bb4c7e3c0e59a110 --out Saved/GT3Vehicle/source --force` | `Saved/GT3Vehicle/source/` (glTF + 19 textures + `ATTRIBUTION.txt/json`) |
| 2. Normalize + split + export | `blender -b --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/PrepareGT3.py -- Saved/GT3Vehicle/source/scene.gltf --out Saved/GT3Vehicle --decimate none` | `Saved/GT3Vehicle/GT3.blend`, `Saved/GT3Vehicle/GT3Meshes/SM_GT3_{Shell,WheelFL,FR,RL,RR,BrakeFL,FR,RL,RR}.fbx`, `Saved/GT3Vehicle/gt3_manifest.json` |
| 3. UE textures | `blender -b --factory-startup --python-exit-code 1 -P Tools/Vehicle/PrepareGT3Textures.py` | `Saved/GT3Vehicle/textures_ue/T_GT3_*.png` (BODY/GLASS colour 2K, all secondary maps 1K) |
| 4. Textures + materials | `UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript -script=Tools/Vehicle/CreateGT3Materials.py -nullrhi -nosound -unattended -nosplash -nop4` | `/Game/Vehicle/GT3/T_GT3_*`, `M_GT3Coachwork`, `M_GT3Body`, `M_GT3Interior`, `M_GT3Glass`, `MI_GT3_*` |
| 5. Static meshes | `UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript -script=Tools/Vehicle/ImportGT3Assets.py -nullrhi -nosound -unattended -nosplash -nop4` | `/Game/Vehicle/GT3/SM_GT3_*` (9 assets, materials assigned, bounds/pivots verified) |
| 6. Studio renders | `blender -b --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/RenderGT3.py -- --views all --samples 48` | `Saved/GT3Vehicle/renders/*.jpg` |
| 7. Comparison sheets | `Tools/Vehicle/MakeGT3ComparisonSheets.ps1` | `Docs/GT3Vehicle/comparisons/*.jpg` |

Exact commands (PowerShell, from the worktree root):

```powershell
$bl = (Get-Command blender.exe -ErrorAction Stop).Source
$ue = Join-Path $env:UE_ROOT 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'

& Tools/Sketchfab/sketchfab.ps1 doctor
& Tools/Sketchfab/sketchfab.ps1 download 96b91c8d81ba4152bb4c7e3c0e59a110 --out Saved/GT3Vehicle/source --force
& $bl --background --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/PrepareGT3.py -- Saved/GT3Vehicle/source/scene.gltf --out Saved/GT3Vehicle --decimate none
& $bl --background --factory-startup --python-exit-code 1 -P Tools/Vehicle/PrepareGT3Textures.py
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\CreateGT3Materials.py" -nullrhi -nosound -unattended -nosplash -nop4
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\ImportGT3Assets.py" -nullrhi -nosound -unattended -nosplash -nop4
& $bl --background --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/RenderGT3.py -- --views all --samples 48
.\Tools\Vehicle\MakeGT3ComparisonSheets.ps1
```

## Source hierarchy and split

The Sketchfab glTF contains 109 mesh nodes under four part groups
(`Chassis_n3d_2`, `Body_n3d_19`, `Glass_n3d_37`, `Interior_n3d_54`) plus four
wheel-pivot empties (`Wheel_LF/RF/LR/RR`, `Tire_LF/RF/LR/RR`), each with
`Wheel-Rim`, `Wheel-Hub`, `Wheel-Disc`, `Wheel-Nut`, `Wheel-Steel`,
`Wheel-Caliper`, `Wheel-BrakePad` and `Wheel-Aluminum` children.

- **Shell (`SM_GT3_Shell`)**: body, glazing, chassis, interior. 729,713 tris,
  464,049 vertices, slots `BODY, CHASSIS, GLASS, BRAKELIGHT, INTERIOR`.
  The `Glass-BrakeLight` mesh is split into its own `BRAKELIGHT` slot so the
  game can raise its emissive when braking. Four UV channels are exported for
  `BODY`/`INTERIOR`.
- **Wheels (`SM_GT3_WheelFL/FR/RL/RR`)**: tire, rim, hub, brake rotor/hat,
  center-lock nut and steel hardware, pivot at the hub centre. 18,802 tris
  front / 18,801 tris rear, slots `TIRE, WHEEL`.
- **Brakes (`SM_GT3_BrakeFL/FR/RL/RR`)**: Brembo caliper, pads and bracket,
  pivot at the hub centre (steers with the wheel, does not spin). 3,352 tris
  each, slot `WHEEL`.

## Normalization

Measured on the raw glTF: front axle X +1.1925 m, rear axle X -1.4575 m
(wheelbase 2.6500 m), hub Y +0.7723 / -0.8263 m (0.0271 m off-centre),
tire radii 0.3338 m front / 0.3435 m rear, ground at Z = 0.

`PrepareGT3.py` applies:

- centring in Y and shifting X so the chassis origin sits at the CG with a
  42/58 static weight split: front axle +1.537 m (153.7 cm), rear axle
  -1.113 m (111.3 cm) from the origin;
- half track 0.7992 m (79.92 cm);
- per-axle scaling of the wheel + brake assembly about each hub centre so the
  rolling radius is exactly 0.340 m (front x1.0187, rear x0.9898) and the hubs
  sit at Z = 0.340 m above the ground;
- ground placed at chassis-local Z = -50 cm (chassis actor origin 50 cm above
  the road, matching Sable);
- model faces +X, +Y left in Blender (Unreal import converts to +X forward,
  +Y right, centimetres).

`--decimate balanced|game` can collapse interior/fastener/engine detail for a
smaller LOD (tested export: `balanced` yields 507,470 tris, shell 418,856 tris
and a 24.7 MiB shell FBX vs 40.1 MiB full), but the shipped build uses
`--decimate none` (full 818,327 tris) because the in-game frame-rate cost is
only ~2-3% at 1600x900 and ~1% at 4K; see `Docs/GT3Vehicle/Vehicle.md`.

## UVs and materials

- `BODY` and `INTERIOR` sample base colour on UV0, metallic-roughness on UV1,
  normal on UV2 and occlusion on UV3 (glTF `TEXCOORD_0..3`); `CHASSIS`,
  `GLASS`, `TIRE` and `WHEEL` use UV0 only. `PrepareGT3.py` drops unused UV
  layers (keeps 4 for BODY/INTERIOR, 1 for the rest) so the FBX stays lean.
- The `*_metallicRoughness.png` maps are ORM-packed: R = occlusion,
  G = roughness, B = metallic.
- `BODY` alpha is used as an opacity mask (cutouts); `GLASS` alpha is used as
  opacity in the translucent material plus the emissive map for lights.
- Normal maps are OpenGL-style in glTF; `CreateGT3Materials.py` enables
  `flip_green_channel` on import for Unreal's DirectX convention.
- Material instances assigned to the mesh slots:

| Slot | Material instance | Parent | Textures |
|---|---|---|---|
| `BODY` | `MI_GT3_Body` | `M_GT3Body` (masked, 4 UV) | `BODY` base 2K, ORM 2K, normal 2K |
| `CHASSIS` | `MI_GT3_Chassis` | `M_GT3Coachwork` (opaque) | `CHASSIS` base/ORM/normal 1K |
| `GLASS` | `MI_GT3_Glass` | `M_GT3Glass` (translucent, emissive) | `GLASS` base 2K, emissive 1K, ORM/normal 1K |
| `BRAKELIGHT` | `MI_GT3_BrakeLight` | `M_GT3Glass` (EmissiveStrength 2.4) | same `GLASS` textures |
| `INTERIOR` | `MI_GT3_Interior` | `M_GT3Interior` (opaque, 4 UV) | `INTERIOR` base/ORM/normal 1K |
| `TIRE` | `MI_GT3_Tire` | `M_GT3Coachwork` | `TIRE` base/ORM/normal 1K |
| `WHEEL` | `MI_GT3_Wheel` | `M_GT3Coachwork` | `WHEEL` base/ORM/normal 1K |

Texture inputs include `BaseColorTex`, `MRTex`, `NormalTex` (and
`AOTex`, `EmissiveTex`, `OpacityScale`, `EmissiveStrength` for the masked /
translucent parents). The masked body exposes `ClearCoat` and `CoatRoughness`. Shared single-UV surfaces expose `MinRoughness`. The runtime `ATourCarBody` loads the nine static
meshes, creates a dynamic instance of `MI_GT3_BrakeLight` for the
`BRAKELIGHT` slot and drives its `EmissiveStrength` from `SetBrakeIntensity`
(2.4 idle to 9.0 under braking).

## Engine / game wiring

- Registry and selection: `Source/UnrealTour/Vehicle/TourVehicleRegistry.h/.cpp`
  (`-TourCar=GT3`, default `SU7`; aliases `Huracan`, `Huracan-GT3`, `Lamborghini`).
- Layout: `GT3Layout{153.7, 111.3, 79.92, 34.0}` in `TourCarBody.h`.
- Physics profile: `TourUltra::FVehicleProfile` in `UltraDrive.h/.cpp`,
  applied in `ATourDriver::BeginPlay` via `TourVehicleRegistry::MakeProfile`.
- HUD/audio: `TourDisplay.cpp` shows the GT3 name, gear 1-6, engine rpm and
  an 8,600 rpm strip; `TourSound.cpp` accepts up to 9,000 rpm for the GT3 voice.
- Tests: `UnrealTour.Vehicle.GT3` (assets/slots/bounds/materials in
  `TourGT3Tests.cpp`) and `UnrealTour.Drive.GT3Profile` (RWD launch/top-speed
  envelope), both added to `Check.cmd`.

See `Docs/GT3Vehicle/Vehicle.md` for full validation results and limitations.
