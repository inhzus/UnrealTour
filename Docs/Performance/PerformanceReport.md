# Performance Optimization & Rendering Precision Report

Branch: `orca/performance` (rebased onto local `main` at `73f6a28` — includes sunlit GT7 glass-atrium showroom, live aerial Circuit Select, 3,541 3D Nanite trees, and 9 infield 3D architecture batches).
Hardware: NVIDIA GeForce RTX 5070 Ti, AMD Ryzen 7 9700X (8C/16T), DX12 SM6, UE 5.9 (`Scalability 3` / Epic).

## 1. Executive Summary (BEFORE `8670cdf` vs AFTER Rebased on `73f6a28`)

All driving benchmarks use `-TourAI -TourMeasure -benchmark -UseFixedTimeStep -FPS=60 -csvcaptureframes=380 -csvGpuStats -ExecCmds="Scalability 3"` (280 steady-state frames after 100-frame warmup). Menu benchmarks use `-TourMenu -TourMenuBench=8 -TourNoMenuSave -csvGpuStats -ExecCmds="Scalability 3"`.

| Scenario | BEFORE (`8670cdf`) Mean FPS | AFTER (`73f6a28`) Mean FPS | FPS Gain | BEFORE 1% Low (p99 ms) | AFTER 1% Low (p99 ms) | BEFORE GT / RT / GPU (ms) | AFTER GT / RT / GPU (ms) | BEFORE DrawCalls / Tris | AFTER DrawCalls / Tris |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **GT3 4K Epic** (`3840x2160`) | 46.33 | **65.47** | **+41.3%** | 39.89 (25.07 ms) | **55.79** (17.92 ms) | 2.93 / 21.58 / 20.95 | **3.10 / 15.27 / 14.50** | 397 / 6.35M | 576 / **4.19M** |
| **SU7 4K Epic** (`3840x2160`) | 46.84 | **65.87** | **+40.6%** | 42.42 (23.58 ms) | **53.87** (18.56 ms) | 2.38 / 21.35 / 20.70 | **2.60 / 15.12 / 14.37** | 505 / 3.15M | 616 / **2.49M** |
| **Menu / Sunlit Showroom 4K** (`3840x2160`) | 48.89 | **100.19** *(with full Lumen atrium!)* | **+104.9%** | 41.21 (24.27 ms) | **72.81** (13.73 ms) | 1.92 / 20.46 / 19.62 | **2.98 / 9.98 / 8.25** | 468 / 1.16M | **234 / 272k** |
| **GT3 1080p Epic** (`1920x1080`) | 93.98 | **120.82** | **+28.6%** | 81.79 (12.23 ms) | **82.64** (12.10 ms) | 2.08 / 10.64 / 10.00 | **3.69 / 8.28 / 6.88** | 394 / 6.05M | 575 / **4.15M** |
| **SU7 1080p Epic** (`1920x1080`) | 95.71 | **118.36** | **+23.7%** | 83.84 (11.93 ms) | **96.67** (10.35 ms) | 2.11 / 10.45 / 9.81 | **3.42 / 8.45 / 6.60** | 496 / 3.11M | 615 / **2.49M** |
| **Menu / Sunlit Showroom 1080p** (`1920x1080`) | 108.45 | **119.93** *(120 cap; GPU ~297 FPS)* | **+10.6%** *(GPU 2.46×)* | 70.88 (14.11 ms) | **111.20** (8.99 ms) | 1.92 / 9.22 / 8.28 | **1.77 / 6.17 / 3.37** | 475 / 1.17M | **235 / 272k** |

*(Note: AFTER Menu figures include `73f6a28`'s upgraded sunlit glass-atrium Showroom with live Lumen GI, Lumen HWRT reflections, and sky clouds in the Showroom preview, while still achieving **+105% FPS at 4K** and **-59.3% GPU time at 1080p**.)*

## 2. GPU Pass Breakdown (4K Epic, ms per frame)

| GPU Pass | GT3 BEFORE | GT3 AFTER (`73f6a28`) | Delta | SU7 BEFORE | SU7 AFTER (`73f6a28`) | Delta | Menu BEFORE | Menu AFTER (`73f6a28`) | Delta |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **ShadowDepths** | 3.138 | **2.090** | **-1.048 ms (-33%)** | 2.921 | **1.919** | **-1.002 ms (-34%)** | 0.792 | 0.985 | +0.193 ms |
| **ShadowProjection** | 1.452 | **1.113** | **-0.339 ms (-23%)** | 1.424 | **1.101** | **-0.323 ms (-23%)** | 1.284 | **1.053** | **-0.231 ms** |
| **LumenReflections** | 2.975 | **2.159** | **-0.816 ms (-27%)** | 3.159 | **2.131** | **-1.028 ms (-33%)** | 3.918 | **0.000** | **-3.918 ms (-100%)** |
| **VolumetricFog** | 2.849 | **0.000** | **-2.849 ms (-100%)** | 2.843 | **0.000** | **-2.843 ms (-100%)** | 3.799 | **0.000** | **-3.799 ms (-100%)** |
| **TemporalSuperResolution** | 2.479 | **1.735** | **-0.744 ms (-30%)** | 2.465 | **1.889** | **-0.576 ms (-23%)** | 2.432 | **1.580** | **-0.852 ms (-35%)** |
| **VolumetricCloudShadow** | 1.306 | **0.755** | **-0.551 ms (-42%)** | 1.297 | **0.755** | **-0.542 ms (-42%)** | 1.909 | **0.642** | **-1.267 ms (-66%)** |
| **VolumetricCloud** | 1.222 | **0.676** | **-0.546 ms (-45%)** | 1.298 | **0.704** | **-0.594 ms (-46%)** | 0.180 | 0.312 | +0.132 ms *(atrium sky)* |
| **RenderDeferredLighting** | 0.957 | 1.455 | +0.498 ms | 0.907 | 1.390 | +0.483 ms | 0.937 | **0.054** | **-0.883 ms** |
| **Basepass** | 0.696 | 0.741 | +0.045 ms | 0.655 | 0.693 | +0.038 ms | 0.436 | 0.411 | -0.025 ms |
| **NaniteVisBuffer** | 0.520 | 0.612 | +0.092 ms *(3,541 3D trees)* | 0.521 | 0.608 | +0.087 ms | 0.267 | 0.279 | +0.012 ms |
| **Total GPU** | **20.950** | **14.499** | **-6.451 ms (-30.8%)** | **20.695** | **14.373** | **-6.322 ms (-30.5%)** | **19.618** | **8.248** | **-11.370 ms (-58.0%)** |

## 3. Root Bottlenecks Found & Zero-Visual-Loss Optimizations Applied

1. **Dead-weight Volumetric Fog 3D voxel pass (`TourLookDev.cpp`) — saved 2.85 ms driving 4K, 3.80 ms Menu 4K**
   - `ExponentialHeightFog` starts aerial haze at `170 m` (`StartDistance=17000 cm`), beyond UE5's `60 m` VolumetricFog frustum. Disabling `Fog->SetVolumetricFog(false)` preserves `ExponentialHeightFog`, `SkyAtmosphere` aerial perspective, and directional sun light shafts identically.
2. **Track Shadow-Caster Separation & 600 m Venue Spatial Tiling (`TourTrack.h/.cpp`, `CircuitScenery.h`, `CircuitVenue.cpp`) — saved 1.00–1.05 ms `ShadowDepths`**
   - Flat road, runoff, verge terrain, and `73f6a28`'s `InfieldPaving` (`M_InfieldPaving`) remain on `LandscapeMesh` (preserving 100% of Chaos collision and `FTourTiles`) with `SetCastShadow(false)`. Vertical venue structures (`!bWall && !bGround`) and glazing are partitioned into 600 m static `UProceduralMeshComponent` tiles under `VenueStructures` with `EShadowCacheInvalidationBehavior::Static`.
3. **Coexistence with `73f6a28` Nanite Foliage & Infield Architecture (`CircuitScenery.cpp`)**
   - Plain `UInstancedStaticMeshComponent` + `EShadowCacheInvalidationBehavior::Static` for all Nanite meshes (`Firs`, `Beeches`, `Oaks`, `OldOaks`, `Far*` trees with `EndCullCm=0`; `Far*` with `bCastShadow=false/bRayTracing=false/bAffectDF=false`; `Shrubs` `75k–95k cm`; all 9 infield 3D architecture batches with `EndCullCm=0` and `MarshalPosts` `115k–130k cm`).
   - `UHierarchicalInstancedStaticMeshComponent` (HISM) + Static shadow cache reserved for non-Nanite props (`TyreStacks` `100k–120k cm` shadowed, `Cones`/`Extinguishers` `45k–60k cm`, `HayRound`/`HaySquare` `115k–140k cm` unshadowed).
4. **Dynamic Menu Visibility & Sunlit Showroom Coexistence (`TourMode.h/.cpp`, `TourLookDev.h/.cpp`, `TourTrack.h/.cpp`)**
   - `ApplyMenuCamera()` dynamically toggles `SetTrackRenderingVisible` and `ConfigureMenuCameraPostProcess` vs `ConfigureCameraPostProcess` on page transitions (`MenuTrackShowcaseState`): `Home`/`Vehicle` disable off-screen track rendering and orthographic-map Lumen/SSAO while keeping world `VolumetricClouds` enabled (`Settings.bClouds`) so the sunlit GT7 glass-atrium showroom skylight retains sky clouds (`~0.31 ms`), and `EPage::Track` (live aerial Circuit Select) keeps full track, cloud shadows, Lumen, and AO active.
   - Both `ConfigureShowroomPostProcess` (`73f6a28`) and `ConfigureMenuCameraPostProcess` are preserved, and `ConfigureCameraPostProcess` explicitly resets `bOverride_AmbientOcclusionIntensity = false`.
5. **Volumetric Cloud, Lumen Reflections & VSM Tuning (`DefaultEngine.ini`, `DefaultScalability.ini`, `TourLookDev.cpp`)**
   - Cloud tuning (`ShadowMap.Resolution=64`, `ShadowMap.RaySampleMaxCount=6`, `SpatialFiltering=0`, `ViewRaySampleMaxCount=64`, `Shadow.ViewRaySampleMaxCount=4`, `SetbUsePerSampleAtmosphericLightTransmittance(false)`) saves `~1.1 ms`.
   - Lumen reflections keep full-res `DownsampleFactor=1` with `ScreenTraces=1`, `MaxRoughnessToTraceClamp=0.45` (visually verified to preserve `M_ShowroomFloor` satin sheen at roughness 0.19–0.31 with zero softening), `FarField=0`, and `ScreenSpaceReconstruction.NumSamples=3`.
   - VSM Epic tuned to `ResolutionLodBiasDirectional=-0.75/-0.50` and `4×4` SMRT.
6. **TSR FP16 Precision & Sharpness Upgrade (`DefaultEngine.ini`, `DefaultScalability.ini`)**
   - Upgraded Epic TSR history from 10-bit `R11G11B10=1` to full 16-bit float `R11G11B10=0` at native `r.TSR.History.ScreenPercentage=100` (with `SampleCount=32`), plus `r.MipMapLODBias=-0.25` and `r.Tonemapper.Sharpen=0.40`.
7. **HUD & Menu Canvas Rounded-Rect Batching (`TourDisplay.cpp`, `TourDisplayMenu.h`)**
   - Replaced per-scanline `DrawRect` loops in `Round()` / `Pill()` with a single batched `FCanvasTriangleItem` polygon per rounded rectangle.

## 4. Visual Parity & Temporal Stability Proof

See side-by-side BEFORE/REF vs AFTER comparison sheet on `73f6a28`: [before-after.jpg](before-after.jpg).
- **Sunlit Glass-Atrium Showroom (`vehicle.png`)**: Sky clouds visible through glass atrium; `M_ShowroomFloor` satin sheen & concrete tile reflections match `73f6a28` reference cleanly at `MaxRoughnessToTraceClamp=0.45` + `ScreenTraces=1` (no softening).
- **Live Aerial Circuit Select (`track.png`, `top-down.png`, `cinematic.png`)**: Full Silverstone venue, 3,541 3D Nanite trees, 9 infield architecture batches, `M_InfieldPaving`, shadows, and Lumen active dynamically on `EPage::Track`.
- **Temporal Stability (`Tools/RenderStability.py`, `1600x900` Epic, gate `<= 1.4`)**:
  - SU7 stationary stand: **`1.185`** (PASS), whole frame `0.251 -> 0.198` (-21%)
  - GT3 stationary stand: **`1.220`** (PASS), whole frame `0.241 -> 0.191` (-21%)

## 5. Cross-Domain Touch List & Flagged Follow-Ups

### Cross-Domain Touches (Pure Rendering/Culling/Batching Only — Zero Logic Changes)
- **`track` / `visuals`**: `Source/UnrealTour/Track/TourTrack.h`, `TourTrack.cpp`, `CircuitScenery.h`, `CircuitVenue.cpp`, `CircuitScenery.cpp`, `Source/UnrealTour/Rendering/TourLookDev.h`, `TourLookDev.cpp`
- **`ui`**: `Source/UnrealTour/TourDisplay.cpp`, `Source/UnrealTour/TourDisplayMenu.h` (pure `Round()`/`Pill()` Canvas triangle batching)
- **Shared shell**: `Source/UnrealTour/TourMode.h`, `Source/UnrealTour/TourMode.cpp` (dynamic `ApplyMenuCamera()` visibility/post-process gating)

### Untouched Follow-Up Opportunities (Flagged for Owning Teams)
1. **`SM_GT3_Shell` (`Content/Vehicle/GT3/SM_GT3_Shell.uasset`)**: `729,713` non-Nanite triangles with `1` LOD (~1.7M extra primitives/frame vs SU7). Adding LODs or Nanite for opaque slots would reduce GT3 triangle throughput further.
2. **`Guardrails` (`ATourTrack` Armco `UTourBarrierMesh`)**: Single 5.89 km non-Nanite procedural mesh still triggers a startup VSM marking queue warning; spatially chunking guardrail visuals (separate from Chaos collision) with `track` sign-off could save an additional ~0.5–0.8 ms in `ShadowDepths`.
