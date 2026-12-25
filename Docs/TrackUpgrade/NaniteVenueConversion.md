# Silverstone Nanite StaticMesh Conversion (Item 94)

Branch: `orca/track` (based on `ada7abe`)  
Hardware: NVIDIA GeForce RTX 5070 Ti, AMD Ryzen 7 9700X, DX12 SM6, UE 5.9 (`Scalability 3` / Epic, `3840x2160` native).

## 1. Architecture & Offline Cook Pipeline

Replaced runtime `UProceduralMeshComponent` rendering of Silverstone `Venue.bin` static venue structures, masked catch-fencing/lattices, guardrails, tyre walls, and architectural glazing with 50 offline-cooked, spatially partitioned Nanite `UStaticMesh` assets under `Content/Track/Silverstone/Nanite/` (18.8 MiB total, tracked via Git LFS `*.uasset`), indexed by `Content/Silverstone/VenueNanite.manifest`.

| Asset Group | Asset Pattern | Tile Size | Meshes | Cooked Tris | Nanite Shape | Lumen SDF / Cards | Runtime `bAffectDistanceFieldLighting` |
|---|---|---:|---:|---:|---|---|---|
| Opaque Venue Structures (34 layers) | `SM_VenueStruct_*` | 400 m | 20 | 661,353 | `None` | Enabled / 24 cards | `true` |
| Masked Wire / Catch Fencing (5 layers) | `SM_VenueWire_*` | 600 m | 10 | 104,566 | `PreserveArea` | Disabled / 0 cards | `false` (no false solid-wall AO) |
| Guardrails (`L0, L2, L13, L31`) | `SM_Guardrail_*` | 600 m | 9 | 142,806 | `None` | Enabled / 12 cards | `true` |
| Tyre Walls (`L1, L34`) | `SM_TyreWall_*` | 600 m | 10 | 18,836 | `None` | Enabled / 12 cards | `true` |
| Architectural Glazing (`L21,25,26,29,37`) | `SM_VenueGlass` | Single | 1 | 1,315 | `None` | Enabled / 12 cards | `true` |
| **Total** | | | **50** | **928,876** | | | |

- **Reproducible cooker**: `mise exec -- python Tools/Track/CookSilverstoneNanite.py` (invokes `Build.cmd` and `UnrealEditor-Cmd.exe ... -run=CookSilverstoneNanite` implemented in `Source/UnrealTour/Track/CookSilverstoneNanite.h/.cpp`).
- **Local-origin recentering**: Each tile is recentered at its tight AABB center so Nanite position quantization stays sub-millimeter and Lumen Mesh Distance Fields / Surface Cache cards fit tightly around The Wing, Hilton, grandstands, and bridges.
- **Bit-exact vertex colors**: Encodes `FVector4f(FLinearColor(Tint.ToFColor(false)))` into `FMeshDescription` so `FStaticMeshBuilder`'s `ToFColor(true)` produces identical GPU `FColor` bytes to the prior procedural mesh path.
- **Collision & Geometry Preservation (100%)**:
  - `Guardrails` (`UTourBarrierMesh` `"Armco"`, L0 section 0 preserved for `TourGroundCheck`) and `TyreBarriers` (`L1, L34`) remain active Chaos collision components (`BlockAll`, `QueryAndPhysics`, `ArmcoPhysMat` / `TyreBarrierPhysMat`) and switch to `SetVisibility(false); SetHiddenInGame(true); SetCastShadow(false);` once Nanite visual tiles load.
  - All 30 venue structure collision layers (`582,210` car-height tris on `TrackStructures`), all `1,010` tyre stacks (`40,400` tris on `TyreStackCollision` + `SM_TyreStack`), all `20` dynamic knockable props (2 boards + 12 cones + 6 extinguishers), `LandscapeMesh` (`SetCastShadow(false)`), `49.5 mm` FIA kerbs (`minNormalZ >= 0.975`), `36,690` 3D grass tufts, 4 refined corners (`ada7abe`), and `73f6a28` infield architecture/paving/trees are 100% preserved.
  - Zero dead duplicate procedural geometry is created on `VenueStructures` when Nanite assets load (procedural fallback stays intact only if cooked assets are absent).

## 2. 4K Epic Performance & VSM / Lumen Quantification

Measured on idle RTX 5070 Ti with `-RenderOffscreen -ResX=3840 -ResY=2160 -TourAI -TourMeasure -benchmark -UseFixedTimeStep -FPS=60 -csvcaptureframes=380 -csvGpuStats -ExecCmds="Scalability 3"` (280 steady-state frames after 100-frame warmup):

| Metric (4K Epic, 3840x2160) | SU7 BEFORE (`ada7abe`) | SU7 AFTER (Nanite) | SU7 Delta | GT3 BEFORE (`ada7abe`) | GT3 AFTER (Nanite) | GT3 Delta |
|---|---:|---:|---:|---:|---:|---:|
| **Mean FPS** | 66.10 | **68.07** | **+3.0% (+1.97)** | 65.69 | **68.67** | **+4.5% (+2.98)** |
| **1% Low FPS (p99 ms)** | 60.18 (16.62 ms) | **61.47 (16.27 ms)** | **-0.35 ms (-2.1%)** | 59.25 (16.88 ms) | **61.74 (16.20 ms)** | **-0.68 ms (-4.0%)** |
| **Total GPU (ms)** | 14.365 | **13.971** | **-0.393 ms (-2.7%)** | 14.478 | **13.851** | **-0.627 ms (-4.3%)** |
| **ShadowDepths (ms)** | 1.926 | **1.140** | **-0.787 ms (-40.8%)** | 2.083 | **1.273** | **-0.810 ms (-38.9%)** |
| **ShadowProjection (ms)** | 1.093 | **1.037** | **-0.056 ms (-5.1%)** | 1.105 | **1.049** | **-0.056 ms (-5.1%)** |
| **Basepass (ms)** | 0.769 | **0.472** | **-0.297 ms (-38.6%)** | 0.815 | **0.588** | **-0.227 ms (-27.9%)** |
| **NaniteVisBuffer (ms)** | 0.613 | 0.806 | +0.194 ms | 0.607 | 0.709 | +0.103 ms |
| **RHI DrawCalls** | 618.0 | **284.9** | **-53.9% (-333)** | 578.0 | **244.8** | **-57.7% (-333)** |
| **DrawCall / Basepass** | 172.7 | **38.0** | **-78.0%** | 162.0 | **25.0** | **-84.6%** |
| **DrawCall / ShadowDepths** | 118.6 | **53.0** | **-55.3%** | 108.5 | **40.0** | **-63.1%** |
| **RHI Primitives Drawn** | 2.83M | **1.28M** | **-54.6%** | 4.50M | **2.73M** | **-39.2%** |
| **VSM Non-Nanite Overflow Warnings** | 1 | **0** | **-100% (Eliminated)** | 1 | **0** | **-100% (Eliminated)** |
| **`bUsedWithNanite` Warnings** | 0 | **0** | Clean | 0 | **0** | Clean |

## 3. Visual Parity & Lumen Surface Cache GI Verification

See side-by-side comparison sheet: [nanite-venue-before-after.jpg](nanite-venue-before-after.jpg).

- **Unlocked Lumen Surface Cache GI bounce**: On Hamilton Straight (Shot 0), warm afternoon sunlight now bounces via Lumen Surface Cache cards onto the shaded Wing underside (`delta RGB = [+5.47, +4.52, +3.23]`) and Hilton facade (`delta RGB = [+1.38, +1.03, +0.92]`), and softly lifts the shadowed Club grandstands (`delta RGB = [+0.25, +0.35, +0.35]`).
- **Zero visual regression**: Becketts (`MAE 0.62/255`), Stowe (`MAE 0.58/255`), Club (`MAE 0.51/255`), and Full Circuit Overview (`MAE 0.98/255`) confirm pixel-accurate geometry, UVs, textures, catch fencing, glazing, kerbs, and guardrails.

## 4. Verification Summary

- `Build.cmd`: Succeeded (0 errors, 0 warnings).
- `Check.cmd -ExistingBuild`: All automation suites passed, including:
  - `UnrealTour.Track.BarrierCollisions` (Turn 1 Abbey Chaos tyre impact `92.6%` KE absorbed, `0.0 km/h` rebound, zero pass-through; Hamilton Straight Armco scrape clean; all 50 Nanite venue/guardrail/tyrewall/glass components & Lumen SDF flags verified).
  - `UnrealTour.Track.Circuit` (all 4 refined FIA corners preserved).
  - `UnrealTour.Track.KerbsAndGrass` (`49.5 mm` FIA kerbs, `minNormalZ >= 0.975`, `36,690` 3D grass tufts, `0` on-track violations).
  - SU7 `-TourSmoke`, `-TourProbe`, `-TourLapTest`, `-TourAI -TourAILaps=2` all PASS.
- GT3 `-TourSmoke` (`-TourVehicle=GT3`): `TOUR SMOKE PASS` (`GT3V10RWD`, 50 Nanite meshes loaded).

## 5. Cross-Team Merge Notes (`visuals` `84311f2` & `performance`)

- **For `visuals` (`84311f2`)**:
  1. **Single MID hook in `CircuitVenue.cpp`**: All venue, guardrail, tyre-wall, ground, and knockable-board layers share one `CreateLayerMat(...)` lambda in `LoadVenue()`. Adding `NormalStrength`, `GroundAO`, and `SatScale` there automatically binds across all 50 Nanite meshes with zero extra plumbing.
  2. **Dedicated Wing glass slot in `TourTrack.cpp`**: `SM_VenueGlass` exposes slot 0 (`Glass`) on `ATourTrack::VenueGlass`; binding `GlassMullions = 1.f` to the `M_Car` glass MID applies directly to `VenueGlass->SetMaterial(0, MID)` without touching `LandscapeMesh` section 1.
  3. **Material `MATUSAGE_NANITE` flag**: `M_Venue.uasset`, `M_Wire.uasset`, and `M_Car.uasset` require `MATUSAGE_NANITE` enabled (added in `Tools/Track/ImportSilverstone.py` and `Tools/CreateSurfaces.py`). When rebasing/merging `84311f2`'s rebuilt material `.uasset`s, preserve those two `set_base_material_usage(..., MATUSAGE_NANITE)` calls and re-save the 3 material assets so packaged builds have zero shader fallback.
- **For `performance`**:
  1. Resolves the flagged `Guardrails` VSM Non-Nanite Marking Job Queue overflow follow-up from `Docs/Performance/PerformanceReport.md` (`1 -> 0` warnings, `-0.79..-0.81 ms` `ShadowDepths`, `-54..-58%` total draw calls).
  2. `ATourTrack::SetTrackRenderingVisible()` preserves dynamic Menu hiding by toggling `VenueStructures` recursively (hiding all 50 Nanite child components) while keeping collision-only `Guardrails` and `TyreBarriers` permanently hidden.
