# Sketchfab assets used by the Silverstone track upgrade

Branch `orca/upgrade-track`. All assets were downloaded with the
`orca/sketchfab-tools` CLI (`Tools/Sketchfab/sketchfab.ps1` from
`C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools`), which enforces the
license gate and writes `ATTRIBUTION.txt` / `ATTRIBUTION.json` next to each
download. The API token is read from the machine's token file and is never
printed or committed. Raw downloads live only in git-ignored
`Saved/Sketchfab/`; copies of the attribution records are committed in
`Docs/TrackUpgrade/sketchfab/` (and `Saved/ATTRIBUTION/` for local review).

Every model below is **CC Attribution 4.0 International**
(<https://creativecommons.org/licenses/by/4.0/>): commercial use and
modification are allowed and the author must be credited. Credits are also
recorded in [`CREDITS.md`](../../CREDITS.md).

## Used assets

| Asset (in-game) | Sketchfab title | Author | License | UID / URL | Processing and use |
| --- | --- | --- | --- | --- | --- |
| `SM_EnglishBeech` | Beech tree | evolveduk | CC BY 4.0 | `0983d8933531491f9be71c669e8a907b` · <https://sketchfab.com/3d-models/beech-tree-0983d8933531491f9be71c669e8a907b> | Joined to Bark+Leaves mesh, re-centred, 10 m normalised, 6,017 tris; leaf/bark textures ≤1024 px; 395 instances. |
| `SM_EnglishOak` | Realistic Tree Pack — Oak, Birch, Pine & Willow | sattorov-murodjon | CC BY 4.0 | `57b29f264f6b49fa8e15f59d56986d7c` · <https://sketchfab.com/3d-models/realistic-tree-pack-oak-birch-pine-willow-57b29f264f6b49fa8e15f59d56986d7c> | Spreading English oak from the pack; joined, 10 m normalised, 96,469 tris; textures ≤1024 px; 66 instances. |
| `SM_OldOak` | Oak tree | massive-graphisme (@greg-l) | CC BY 4.0 | `3dc59560f2d24345bdbe65c44636453b` · <https://sketchfab.com/3d-models/oak-tree-3dc59560f2d24345bdbe65c44636453b> | Re-centred and rescaled from huge source units to 10 m (7,112 tris); 1024 px bark/leaf textures; 314 instances. |
| `SM_TyreStack` | Old, dirty, stacked tires, PBR textures [free] | ZiemniaQ | CC BY 4.0 | `f9d64bd1fdde49fe8571f83f59114663` · <https://sketchfab.com/3d-models/old-dirty-stacked-tires-pbr-textures-free-f9d64bd1fdde49fe8571f83f59114663> | Decimated 42 % to 1,040 tris, scaled to 1.40 m tall, 1024 px base/normal; 1,010 instances forming tyre walls behind the barriers at Abbey, Brooklands, Copse, Stowe, Vale and Club. |
| `SM_TrafficCone` | Road Barrier Collection | Miguel Teixeira (@miguelteixeira.11) | CC BY 4.0 | `bbc824137db540cabcccb0091fcd3222` · <https://sketchfab.com/3d-models/road-barrier-collection-bbc824137db540cabcccb0091fcd3222> | Only the `Cone` mesh is used (520 tris), scaled to 76 cm; its 3 textures (≤1024 px); 12 instances in marshal caches. |
| `SM_FireExtinguisher` | Fire Extinguisher | Loïc (@loichuet1) | CC BY 4.0 | `5676b179b3b744c0aaae53a3dcea2300` · <https://sketchfab.com/3d-models/fire-extinguisher-5676b179b3b744c0aaae53a3dcea2300> | Scaled from 2 m to 62 cm real height (2,792 tris), base/normal ≤1024 px; 6 instances in marshal caches. |
| `SM_HayBaleRound`, `SM_HayBaleSquare` | Hay Bales | FrodoUndead | CC BY 4.0 | `6b775049e57e4d9da87977905493ebfb` · <https://sketchfab.com/3d-models/hay-bales-6b775049e57e4d9da87977905493ebfb> | Both meshes kept (2,492 and 780 tris), scaled 0.75 to farm size, one shared 1024 px texture; 124 round + 254 square bales scattered on the outer field terrain. |

Total Sketchfab geometry added: 3 tree meshes, 5 prop meshes, 16 textures
(≤1024 px), 6 base materials and 10 material instances; raw
downloads are not committed.

## Downloaded but not used

These candidates were inspected under `Saved/Sketchfab/props/` and left out
of the build (no game assets or attribution required):

- `42e680a0171246f8854918ac03e4c33c` Pit Board (Alex Werner) — 11 materials /
  10 textures for one small prop; skipped to keep the material/texture budget.
- `23c4dfca76a24bf0b21894847867af2a` and `426e2d6eb39b4947856332aec6be4fb4`
  Barrier & Traffic Cone Packs (Sabri Ayeş) — 17/8 materials and ~100 MB of
  textures; heavy for the benefit.
- `4f3bd911404a4952bedc5c9aa5f5d9e3` Race Track Props: Starting Lights
  (formula models maker) — the venue already has the Silverstone start gantry.
  Note: `bbc824137db540cabcccb0091fcd3222` also contains a metal barrier with
  police text and concrete/wooden barriers; those meshes were not used.

## Rebuild

```powershell
# Re-download the seven used models by UID into Saved/Sketchfab/ (token needed)
$sk = 'C:\Users\suun\orca\workspaces\UnrealTour\sketchfab-tools\Tools\Sketchfab\sketchfab.ps1'
& $sk download 0983d8933531491f9be71c669e8a907b --out Saved/Sketchfab/0983d8933531491f9be71c669e8a907b
& $sk download 57b29f264f6b49fa8e15f59d56986d7c --out Saved/Sketchfab/57b29f264f6b49fa8e15f59d56986d7c
& $sk download 3dc59560f2d24345bdbe65c44636453b --out Saved/Sketchfab/3dc59560f2d24345bdbe65c44636453b
& $sk download f9d64bd1fdde49fe8571f83f59114663 --out Saved/Sketchfab/props/tires
& $sk download 5676b179b3b744c0aaae53a3dcea2300 --out Saved/Sketchfab/props/extinguisher
& $sk download bbc824137db540cabcccb0091fcd3222 --out Saved/Sketchfab/props/roadbarrier
& $sk download 6b775049e57e4d9da87977905493ebfb --out Saved/Sketchfab/props/haybales
# Process under headless Blender, then import through Unreal's Python commandlet
& 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildParklandTrees.py
& 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe' -b --factory-startup --python-exit-code 1 -P Tools/Track/BuildTrackProps.py
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportParklandTrees.py"
& $ue "$PWD/UnrealTour.uproject" -nullrhi -unattended -nop4 -run=pythonscript "-script=$PWD/Tools/Track/ImportTrackProps.py"
```

## License summary

All seven used models: **CC BY 4.0** — attribution required, commercial use
and modification permitted. Attribution records:

- `Docs/TrackUpgrade/sketchfab/beech-0983d893-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/oak-pack-57b29f26-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/old-oak-3dc59560-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/prop-tyres-f9d64bd1-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/prop-extinguisher-5676b179-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/prop-roadbarrier-bbc82413-ATTRIBUTION.{txt,json}`
- `Docs/TrackUpgrade/sketchfab/prop-haybales-6b775049-ATTRIBUTION.{txt,json}`

No endorsement by the authors, Sketchfab, Silverstone or any racing series is
implied.
