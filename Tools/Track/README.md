# Silverstone GP

The game uses the [credited Silverstone 2024 model](../../CREDITS.md).
Git LFS stores the processed venue and textures. The raw GLB is only
needed when regenerating them.

## Rebuild from the source export

Extract only `source/silverstone.glb` from the supplied archive into an
empty directory outside this worktree. The supplied model is Blender's
glTF export. The converter reads its JSON, mesh buffers and PNG data
directly and checks the file digest before parsing. Install NumPy and
SciPy into a Python 3 environment (Blender's bundled Python works for the
venue converter and gives it a fast KD-tree). From the repository root run

```powershell
# Survey and physics cross-sections -> Source/UnrealTour/Track/Silverstone.inl
python Tools/Track/BuildSilverstone.py ..\_silverstone-src\silverstone.glb
# Render venue -> Content/Silverstone/Venue.bin + Saved/SilverstoneImport
& 'C:\Program Files\Blender Foundation\Blender 5.3\5.3\python\bin\python.exe' Tools/Track/BuildSilverstoneVenue.py ..\_silverstone-src\silverstone.glb
# Refine Abbey / Copse / Maggotts / Becketts high-speed splines to FIA Silverstone radii within Venue.bin clearances
python Tools/Track/RefineSilverstoneCorners.py --apply
python Tools/Track/RefineSilverstoneCorners.py --check
.\Build.cmd
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportSilverstone.py"
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/CreateTrackMaterials.py"
.\Check.cmd -ExistingBuild
```

Close this project's game and editor before importing. `BuildSilverstone.py`
resamples asphalt cross-sections into the 2,946 rows of
`Source/UnrealTour/Track/Silverstone.inl`. Each row holds XY, half-width
and two approximate fence clearances in centimetres. The fitted loop
uses the GP path through the short-course junctions, with the timing
gantry at station zero. The racing surface is flat. Suspension follows the
road mesh including the raised kerbs, six imported ground layers and the
underlying field at −5 cm. The road and apron strips share subdivision
points across survey rows to keep the collision triangles watertight.

`BuildSilverstoneVenue.py` writes `Content/Silverstone/Venue.bin` (format
2025, 57 indexed layers) and stages the layer textures in
`Saved/SilverstoneImport`. The first 41 layers are the original Silverstone
2024 venue; 16 restored layers add marshals, flags, distance boards, rescue
vehicles, broadcast cameras, paddock tents, race equipment and masked
detail (source layers 7, 9, 10, 11, 12, 14, 15, 43, 45, 47, 48, 62-65 and
69). Branded "OZ Modellino" banners (60, 61), source skid decals that
z-fight the procedural road (4-6) and unused normal/aerial layers (53, 54,
57) stay out. Z is relative to nearby terrain. Actual wall triangles
provide collision including the pit openings; the collision set is still
exactly the original six wall layers (0, 1, 2, 13, 31, 34) and six flat
ground layers (32, 44, 52, 55, 56, 59) at their unchanged heights. None of
the added layers collide. Leaving the main road invalidates the lap even
when driving through the pits. Each layer stores a material style (0-13)
that `CircuitVenue.cpp` maps to roughness, metallic, specular and emissive
parameters on the shared `M_Venue` / `M_Wire` dynamic material instances.

`CircuitScenery.cpp` builds the English lowland parkland terrain: a 2 m
grid over the circuit and surrounding fields with mown parkland turf
inside, a hedged field patchwork outside and gentle clay-ridge swells
beyond 300 m from the centreline. Every vertex within 300 m of the
centreline stays on the flat physics plane at −5 cm, so venue props and the
drivable corridor are untouched; the tree belts follow the outer swells.
`M_Verge` in `CreateTrackMaterials.py` paints turf, arable fields and
hedgerows from world-space UVs and the per-vertex turf mask in UV1. Unreal
custom material nodes cannot declare free functions; `M_Verge` and
`M_Schist` use a local struct with member functions instead.

## English parkland trees (Sketchfab CC-BY)

The roadside broadleaf trees (`SM_EnglishBeech`, `SM_EnglishOak`, `SM_OldOak`)
are processed from three CC-BY models downloaded with the Sketchfab tooling
from branch `orca/sketchfab-tools` (credits in `CREDITS.md`). Keep the token
and raw downloads out of git; the tool stores packages under
`Saved/Sketchfab/<uid>/`. From the repository root:

```powershell
# Download the three source packages by UID (skip if already present)
& 'C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1' download 0983d8933531491f9be71c669e8a907b --out Saved/Sketchfab/0983d8933531491f9be71c669e8a907b
& 'C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1' download 57b29f264f6b49fa8e15f59d56986d7c --out Saved/Sketchfab/57b29f264f6b49fa8e15f59d56986d7c
& 'C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1' download 3dc59560f2d24345bdbe65c44636453b --out Saved/Sketchfab/3dc59560f2d24345bdbe65c44636453b
# Join/normalise meshes to 10 m, export FBX and resize textures -> Saved/ParklandTrees
& 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildParklandTrees.py
# Import textures, M_Parkland* materials, MIs and Nanite meshes -> /Game/Track
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportParklandTrees.py"
```

`CircuitScenery.cpp` instances them through `FRoadside` (Nanite instanced
static meshes, collision disabled) for the ~24% of tree sites that use 3D
trees instead of the crossed canopy cards: beech ~50%, old oak ~40% and the
spreading `SM_EnglishOak` ~10%. `BuildParklandTrees.py` expects material slot
names `Bark` + `Leaves` and exports `Saved/ParklandTrees/manifest.json`;
`ImportParklandTrees.py` assigns per-tree material instances by slot name and
enables Nanite. The earlier `SM_ValleyMaple` asset is no longer placed.

## Trackside props (Sketchfab CC-BY)

Five further CC-BY meshes (`SM_TyreStack`, `SM_TrafficCone`,
`SM_FireExtinguisher`, `SM_HayBaleRound`, `SM_HayBaleSquare`) are processed
from `Saved/Sketchfab/props/<key>/` after downloading with the Sketchfab CLI
(UIDs, licences and attribution in `Docs/TrackUpgrade/SketchfabAssets.md`):

```powershell
$sk = 'C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1'
& $sk download f9d64bd1fdde49fe8571f83f59114663 --out Saved/Sketchfab/props/tires
& $sk download bbc824137db540cabcccb0091fcd3222 --out Saved/Sketchfab/props/roadbarrier
& $sk download 5676b179b3b744c0aaae53a3dcea2300 --out Saved/Sketchfab/props/extinguisher
& $sk download 6b775049e57e4d9da87977905493ebfb --out Saved/Sketchfab/props/haybales
& 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildTrackProps.py
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportTrackProps.py"
```

`BuildTrackProps.py` decimates the tyre stack to 42% (1,040 tris), rescales
each prop to real size, centres it on its base and writes textures ≤1024 px
plus `Saved/TrackProps/manifest.json`. `ImportTrackProps.py` builds
`M_PropSurface`/`M_PropSurfaceFlat`, the four `MI_*` material instances and
the non-Nanite static meshes. `CircuitScenery.cpp` then places them:
`TracksideProps()` lines 1,010 tyre stacks 95 cm outside the barrier at
Abbey, Brooklands, Copse, Stowe, Vale and Club with cone/extinguisher caches,
and `HayBales()` scatters round and square bales over the outer field terrain
using the same height field as the terrain mesh. All props are visual only.

## Review the circuit

```powershell
& $ue "$PWD/UnrealTour.uproject" -game -TourPhoto -TourSilverstone -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -benchmark -UseFixedTimeStep -FPS=60 '-ExecCmds=Scalability 3'
.\Run-AutoDrive.cmd -ExistingBuild -Laps 1 -Shots 25,234,1760,3530,3720,4875,5510,5840
```

TourPhoto saves Hamilton Straight, Maggotts–Becketts, Stowe, Club and
an aerial overview to `Saved/Screenshots/WindowsEditor`. AutoDrive
saves chase views and timing data to `Saved/AutoDrive`.

## Legacy Summit circuit

The following instructions document the old Summit source assets.
The Blender scene, airfield and tower are archived. To reproduce the
legacy import and export switches, use the previous Summit revision.
The current circuit still uses the roadside assets described below.

The game builds the road, track limits, collision rails and timing route from
`CircuitLayout.cpp`. Blender uses the same 1,500 samples and render meshes as
references. The editable `Race Control` and `Airfield` collections feed the
two game assets. Both append to the existing opaque and glass venue sections
with collision disabled. Blender uses metres with Y reversed from Unreal.

## Rebuild the roadside meshes

The runtime places separate Nanite instance batches for firs, maples, shrubs
and two types of fractured schist.
The batches have collision and navigation disabled. The valley switches to
crossed atlas planes beyond 48 m from the barrier, and the older outer
shelterbelts stay at least 48.7 m from the centreline. Neither the spline nor
the collision mesh depends on these assets.

From the repository root, regenerate the five static meshes with Blender 5.3
and UE 5.9. The importer uses the existing `M_Schist` material. Its world-space
strata, occlusion, relief and moss are defined in `CreateTrackMaterials.py`.

```powershell
$blender = 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe'
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $blender -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildRoadside.py
& $blender -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildSchist.py
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportRoadside.py"
```

The vegetation FBX files go in `Saved/Roadside`. UV0 carries per-vertex
light variation and the palette index. The stone FBX files go in
`Saved/Schist`. Pass `-SchistOnly` to the importer to leave vegetation untouched.

## Edit the saved scene

Open `SummitCircuit.blend` in Blender 5.3. Edit the two collections above.
Use mesh objects and material viewport colours. Material names starting with
`Glass` select the glass section. The exporter checks the airfield objects'
XY bounds against a 15 m centreline clearance, including roof overhangs.

From the project root in PowerShell, build the project and export the saved
changes. Keep the paths below for the other commands on this page.

```powershell
.\Build.cmd
$blender = 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe'
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$project = "$PWD\UnrealTour.uproject"
$test = @('-nullrhi','-nosound','-unattended','-nosplash','-nop4','-stdout',
          '-ExecCmds=Automation RunTests UnrealTour.Track.Circuit;Quit',
          '-TestExit=Automation Test Queue Empty')
& $blender -b Tools/Track/SummitCircuit.blend --python-exit-code 1 -P Tools/Track/ExportTower.py
```

Import the resulting binaries from `Saved`. Pass only the switches for the
assets you edited. This overwrites the corresponding uassets.

```powershell
& $ue $project @test -ImportAirfield -ImportTower
.\Check.cmd -ExistingBuild
& $ue $project -game -TourPhoto -Sample=105 -RenderOffscreen -ResX=1600 -ResY=900 -nosound -nosplash -unattended -nop4
```

Inspect the views in `Saved/Screenshots/WindowsEditor`. The NullRHI tests do
not exercise material compilation. The circuit shader uses two UV sets for
road station and lateral offset, plus rubber position and corner load. Load
above 1 drives additional braking marks on approach to tighter turns.

## In-game scenery

`CircuitScenery.cpp` builds the mountain terrain, trees, exposed rock,
steel rails and gallery in Unreal. These extra render sections have no
collision and are outside the Blender export. `BarrierAt` shares the
road's widening profile with the terrain and visible steel. Keep the
gallery on the straight between turns 6 and 7. Its supports assume the
normal 19.2 m barrier offset on both sides. Use `-TourPhoto -Sample=806`
to review the roof slots, `-Sample=113` for the first cutting and
`-Sample=1465` for the pit approach.

## Regenerate from project data

**BuildCircuit.py replaces the blend file**, including manual edits. Save a
copy before regenerating. Use this path for changes to the procedural layout
or `Airfield.py`. The first command exports the procedural layers without the
two imported collections. The second generates the foliage atlas if missing
and also rebuilds its Unreal texture and material.

```powershell
& $ue $project @test -ExportCircuit
if (!(Test-Path Saved/T_Grove.png)) {
    & $ue $project -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/CreateGroves.py"
}
& $blender -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildCircuit.py
```

The build also exports both binaries and renders `Saved/SummitCircuit.png`
and `Saved/SummitOverview.png`. Run the import and checks above. The Blender
preview uses vertex paint. The Unreal materials add the detailed surface
patterns. Run the following after changing the shader script or rebuilding
the grove atlas, since CreateGroves.py also writes a basic grove material.

```powershell
& $ue $project -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/CreateTrackMaterials.py"
```
