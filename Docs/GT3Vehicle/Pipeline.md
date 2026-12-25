# GT3 asset pipeline

Run from the repository root in PowerShell with Blender 5.3 on PATH, UE_ROOT
pointing at the UE 5.9 installation, Git LFS objects present and the editor
closed. Blender supplies bpy. Unreal supplies the Python editor plugin.
Use [the command sequence](../../Tools/Vehicle/GT3.md#pipeline) for a full rebuild.

## Source and attribution

Acquire [Lamborghini Huracan GT3](https://sketchfab.com/3d-models/lamborghini-huracan-gt3-96b91c8d81ba4152bb4c7e3c0e59a110)
by [toddeppe](https://sketchfab.com/toddeppe) under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). Check the UID and
download metadata before processing. Keep the original scene, buffers, maps and
ATTRIBUTION files together under Saved/GT3Vehicle/source. Skip the download
when rebuilding from a verified package. Include [credits and changes](../../CREDITS.md)
with distributed derivatives. The [reference photos](References.md) are separately
licensed and used only for comparison.

## Rebuild order

1. **PrepareGT3.py** bakes the source transforms, centres the mesh, normalizes
   tire radii and groups the shell, wheels and fixed calipers. Source LF/RF/LR/RR
   become FL/FR/RL/RR. The output is GT3.blend, gt3_manifest.json and nine
   FBXs in GT3Meshes. Check 2.65 m wheelbase, 0.34 m radius and 818,327 triangles.
   The shell preserves custom corner normals and four UV sets. Packed float
   arrays avoid a separate list of Python tuples for 8.76 million UV pairs.
2. **PrepareGT3Textures.py** checks all 19 inputs before writing. It accepts
   optional `-- --source <textures-directory> --out <directory>`. Only colour
   and emissive maps use sRGB. The target is textures_ue, with four 2048 and
   fifteen 1024 images. Check that names match the import plan.
3. **CreateGT3Materials.py** imports the maps, flips normal green for DirectX,
   rebuilds four graphs and sets seven instances. BODY and INTERIOR read
   base, packed roughness/metal, normal and AO on UV0/1/2/3 respectively.
   The other slots use UV0. For shader iteration alone, set
   `$env:GT3_MATERIALS_ONLY = '1'` before this commandlet and remove the
   variable afterwards. This mode requires the existing texture assets.
4. **ImportGT3Assets.py** checks the manifest filenames and byte sizes before
   replacing meshes, then verifies slot assignment, bounds and hub pivots.
   Always use the matching manifest and FBXs. Run Build.cmd and Check.cmd.
   Stable object names allow reruns without duplicate assets. Unreal package
   identifiers and FBX timestamps can change between exports.
5. **RenderGT3.py** loads the prepared blend and builds a temporary Cycles
   studio. Use `--views front34,wheel_front` for iteration or `--views all
   --samples 48` for all 16 JPEGs. OptiX is preferred with CPU fallback.
   Blender shows the source maps and a coat approximation. Validate Unreal
   shading separately. **MakeGT3ComparisonSheets.ps1** uses the tracked
   references and the saved renders. To reproduce sheets directly from Git,
   pass `-RenderDir Docs/GT3Vehicle/renders`.
6. **MeasureGT3.ps1** interleaves the two cars after a GT3 warm-up per resolution.
   Its CSV marks warm-ups as run 0 and overlapping processes as Overlap=True.
   The script retries overlapping jobs. Keep raw logs under Saved.

## Alternative detail levels

Use a separate directory to avoid overwriting the shipping FBXs.

```powershell
$prep = @('-b','--factory-startup','--disable-autoexec','--python-exit-code','1',
    '-P','Tools/Vehicle/PrepareGT3.py','--','Saved/GT3Vehicle/source',
    '--decimate','balanced','--out','Saved/GT3Vehicle/balanced')
blender @prep --plan-only
blender @prep
blender -b --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/RenderGT3.py -- --blend Saved/GT3Vehicle/balanced/GT3.blend --out Saved/GT3Vehicle/balanced/views --views core
```

The older --materialize-decimation flag remains an alias for --plan-only.
Balanced uses per-part collapse ratios and retains the wheel assemblies.
The tested shell drops from 729,713 to 418,856 triangles and from 40.1 to
24.7 MiB FBX. The total drops to 507,470. The more aggressive game preset
remains experimental. Neither preset installs a runtime LOD. Before promoting
one, compare identical views at transition distances, especially vent slats,
the wing and silhouettes, and repeat the Unreal measurements. Keep the
full-detail version for near views until that comparison supports a change.
