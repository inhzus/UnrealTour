# Xiaomi SU7 vehicle

Adapted from [Xiaomi SU7](https://sketchfab.com/3d-models/xiaomi-su7-ca2cda599f5341068c992c9f44551bf9) by [Mona x Supercars](https://sketchfab.com/Car2022), [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Keep this credit with distributed builds containing the model.

Neither ZIP included a readme or license. The Sketchfab listing matches the supplied filename, exact source archive size (17,491,975 bytes) and 92,410 triangles. The OBJ header identifies Roblox Studio as the exporter. The supplied ZIP has SHA-256 `08311174e475cf3a227a042af2dd30028717b53226bba11f0bc56f14de91e5b4`.

## Changes

The source is the SU7 Max. Its 84 OBJ groups use 24 materials with 13 diffuse PNGs and one normal and specular map each. The conversion preserves the body panels, lights, glazing, wheels, rotors and cabin silhouettes. It simplifies hidden interior geometry, samples the rim and lamp atlases into material slots and replaces the remaining low-resolution maps with the project shaders. `RefineSU7Ultra.py` then upgrades the prepared conversion toward the production Ultra: it lifts/widens/lengthens the body to the official 5115 × 1970 × 1465 mm stance (wheelbase unchanged at 3000 mm), rebuilds the fixed carbon rear wing (forward-facing rounded leading edge, raised trailing edge, painted swept endplates with carbon tip caps, twin triangular struts mounted at mid-chord on deck plinths), and adds the Classic tapered side livery with "Ultra" script, dual-duct hood vents with gold MI badge, carbon mirror caps, carbon-ceramic drilled rotors, yellow Akebono-style calipers, yellow rim pinstripes, slimmer side-skirt trim, front splitter and rear diffuser. The bumpers and wheels retain their Max designs. Reference dimensions, links and crops are in `Docs/SU7Ultra/References.md`.

The car faces +X. After refinement the body measures 5.112 m long (splitter to diffuser), 1.970 m wide (2.24 m with mirrors) and 1.467 m high from the road. The chassis origin sits 50 cm above the ground. Wheel centers in UE centimeters are at X +155 and −145, Y ±85 and Z −14. The tires have a 36 cm rolling radius. The four wheel and four caliper components share left and right assets. Each caliper steers without spinning. Glass, lights and body are separate Blender meshes batched into the shell by finish. Runtime material assignment depends on slot names. `TorCarBody.cpp` now knows 20 finishes, adding `Ceramic` (brake rotors) and `Stripe` (Classic livery).

## Ground contact checks

After building, run `Tools/Vehicle/CheckGround.ps1` from PowerShell. Pass
`-Shots` to capture side views during the 30 Hz run. This runs an isolated
game at 30, 60 and 120 Hz, with fixed time steps and no input required.
Each rate writes `run.log` and `wheels.csv` in `Saved/Ground/matrix<rate>`.
The CSV has one row per wheel per frame, ordered FL, FR, RL, RR. Lengths
are centimetres and forces are newtons.

- `visible_cm`, `hit_cm` and `travel_cm` refer to the last supported sample
  used for forces. Every sample is checked against the original graphics
  triangles. A missing surface is −999 and full droop is −12.
- `rays`, `fraction`, `peak_cm` and `load_N` describe the full step. Load
  includes unsupported intervals at zero. `pose_cm` is the final travel
  after Chaos steps the chassis. `gap_cm` is the final hub height minus
  the mesh radius and visible surface height at the hub. Negative values
  indicate penetration. The measure uses the tire centreline and nominal
  mesh bounds, so it excludes individual tread vertices and sidewall tilt.
- `shadow` reports mesh shadow casting. `ao_depth_cm` measures the ground
  in the grounding decal's projection axis, with a half-depth of 18 cm.
  These are geometric checks. Inspect the PNGs for actual lighting.

Forces normally use one sample in the flat interior. Near an edge or during
rapid vertical motion the wheel
path uses constant mount velocity over one game tick and up to 40 equal
time intervals, normally at most 10 cm horizontally and 1.5 cm vertically.
Beyond 4 m horizontally or 60 cm vertically per frame the
intervals grow. This approximates the impulse for the frame. It cannot
resolve chassis acceleration or impacts inside that frame. The displayed
wheel always samples the final position and may pass a whole crest between
rendered frames. The diagnostic compares 768 synthetic passes over both
kerbs to 5 mm reference steps, with additional real driving, wall, partial
support, full droop and landing cases.

## Rebuild

Extract the provided ZIP and its nested `source/su7.zip` in a new directory outside the repository. Keep the inner OBJ, MTL and PNGs together. With the editor closed, run these commands from the repository root in PowerShell, substituting the extracted path.

~~~powershell
$bl = 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe'
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$obj = 'C:\path\to\extracted\2024 Xiaomi SU7.obj'
& $bl -b --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/PrepareSU7.py -P Tools/Vehicle/ExportSable.py -- $obj
.\Build.cmd
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\ImportSableStaticMeshes.py" -nullrhi -nosound -unattended -nosplash -nop4
& $ue "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -ImportSable '-ExecCmds=Automation RunTests UnrealTour.Vehicle.Geometry;Quit' '-TestExit=Automation Test Queue Empty'
.\Check.cmd -ExistingBuild
~~~

Check each exit code before continuing. The generated editable scene, binary and FBXs live under `Saved`. The import updates `Content/Vehicle/SM_Sable_*` and the `Sable` fallback. The older `SableRefined.blend` and its profile tools describe the previous vehicle and use different pivots.

### Ultra refinement pass (from the prepared scene)

`Saved/baseline_SU7.blend` is the prepared pre-refine scene (copy it from
`Saved/SU7.blend` after `PrepareSU7.py` and before running the refine script).
`RefineSU7Ultra.py` is not idempotent (it warps the body once), so always start
from the prepared scene, not from an already refined `Saved/SU7.blend`:

~~~powershell
$bl = 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe'
& $bl -b Saved\baseline_SU7.blend --factory-startup --disable-autoexec --python-exit-code 1 -P Tools\Vehicle\RefineSU7Ultra.py -P Tools\Vehicle\ExportSable.py
.\Build.cmd
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\ImportSableStaticMeshes.py" -nullrhi -nosound -unattended -nosplash -nop4
& $ue "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -ImportSable '-ExecCmds=Automation RunTests UnrealTour.Vehicle.Geometry;Quit' '-TestExit=Automation Test Queue Empty'
.\Check.cmd -ExistingBuild
~~~

The coachwork material is rebuilt separately with `CreateCoachwork.py`
(`UnrealEditor-Cmd.exe UnrealTour.uproject -run=pythonscript -script=Tools/Vehicle/CreateCoachwork.py -nullrhi -nosound -unattended -nosplash -nop4`).
Studio renders, in-game TourPhoto captures and comparison sheets:

~~~powershell
& $bl -b Saved\SU7.blend --factory-startup --disable-autoexec --python-exit-code 1 -P Tools\Vehicle\RenderSU7.py -- --outdir Saved/SU7Ultra/final_after --prefix after --views all --resx 1600 --resy 900 --samples 96
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourPhoto -TourSide -TourDetails -TourReference -Sample=38 -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Scalability 3" -abslog="$PWD\Saved\Logs\Photo.log"
.\Tools\Vehicle\MakeComparisonSheets.ps1
~~~

Deliverable renders, in-game screenshots, reference crops and comparison
sheets are under `Docs/SU7Ultra/`; raw outputs and logs stay in
`Saved/SU7Ultra/`. See `Docs/SU7Ultra/VehicleUpgrade.md` for measurements.
