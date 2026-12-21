# Summit alpine circuit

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
