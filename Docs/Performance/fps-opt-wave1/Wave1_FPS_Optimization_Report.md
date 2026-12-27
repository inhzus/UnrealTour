# UnrealTour — FPS Optimization Wave 1 Core (Option B) Verification Report

- **Branch**: `orca/perf-fps-opt-wave1` (based on canonical `main` `5bdad2a`)
- **Authoritative RFC**: Item 292 Option B (`item292_fps_optimization_rfc.md`)
- **Hardware**: NVIDIA GeForce RTX 5070 Ti (16 GB GDDR7), AMD Ryzen 7 9700X, Windows 11 26H2, UE 5.9.0 (`PCD3D_SM6`, D3D12, `TOUR_NO_DLSS=1`, Native TSR)
- **Test Methodology**: Strictly headless offscreen (`-RenderOffScreen -unattended -nosplash -nosound`) serialized under `Tools/WithGpuLock.ps1` with verified idle GPU (`Pre-GPU: 1–3% util, 4.1–4.3 GB VRAM`), 8-car GT3 dense pack (`-TourCar=GT3 -TourSpectate -TourAICount=8 -TourFocusCar=7`), steady-state window frames `100..320` (and `100..380` for 1440p).

---

## 1. Implemented Wave 1 Scope (Option B Core)

1. **[T1.1] VolumetricCloud ShadowMap & SkyAO 2048px Bug Fix** (`Config/DefaultEngine.ini`):
   - Replaced nonexistent `r.VolumetricCloud.ShadowMap.Resolution=32` with valid UE 5.9 CVars `r.VolumetricCloud.ShadowMap.MaxResolution=64` and `r.VolumetricCloud.SkyAO.MaxResolution=64` while keeping `RaySampleMaxCount=6`, volumetric clouds, and soft cloud shadows 100% active on Epic.
   - Cut `GPU/VolumetricCloudShadow` from `0.946 ms` to **`0.061–0.062 ms` (-93.4%)** across all 3 circuits.
2. **[T1.3 + T1.4 + T2.1–T2.4 + T3.1] 5-Tier Scalability Presets & Racing Camera PP Unlock** (`Config/DefaultScalability.ini`, `TourLookDev.h/.cpp`, `TourModeCamera.cpp`, `TourModeMenu.cpp`, `TourSettings.cpp`):
   - Added complete, cleanly differentiated 5-tier presets (`Low @0`, `Medium @1`, `High @2`, `Epic @3` [default], `Ultra @Cine`) across `GlobalIlluminationQuality`, `ReflectionQuality`, `ShadowQuality`, `AntiAliasingQuality`, `PostProcessQuality`, `EffectsQuality`, `TextureQuality`, `FoliageQuality`, and `ViewDistanceQuality`.
   - **Optimized Epic (`@3`)**: Lumen ScreenProbeGather `DownsampleFactor=32`, `RadianceCache.ProbeResolution=16`, `NumProbesToTraceBudget=100`, `IrradianceFormat=1`, `StochasticInterpolation=1`, `TwoSidedFoliageBackfaceDiffuse=0`, `TranslucencyVolume.GridPixelSize=64`, `TraceFromVolume=0`, `FrontLayer.Allow=0`, `MaxRoughnessToTraceClamp=0.25`, `HitLighting.Allowed=1` (preserved for car paint!), VSM `ResolutionLodBiasDirectional=0.0 / Moving=0.0`, `SMRT 2x2`, `ContactShadows=1`, `TSR R11G11B10=1`, `UpdateQuality=2`, `RejectionAntiAliasingQuality=1`, `SceneColorFormat=3`, `LightShaftQuality=0`.
   - **Showroom & Ultra Hero Preservation**: Removed hardcoded racing PP overrides (`FrontLayer`, `MaxRoughness`, `RayLightingMode`, `UpdateSpeed=2.0 -> 1.0`) and disabled unused Sun light shafts; added `FTourLookDev::SetShowroomHeroRendering(bool)` so Showroom keeps full FrontLayer glazing reflections, `0.45` roughness trace clamp, and `16px` ScreenProbeGather while restoring the active scalability tier when entering Circuit Showcase or racing. All Item 237 & Item 274 anti-ghosting CVars remain 100% intact.
   - Updated `TourSettings` Quality UI label for tier 4 to `Ultra` (`极致` in zh-CN) while retaining `"cinematic"` key compatibility and accepting `"ultra"` as an alias.
3. **[T1.5] Movable Knockable Props VSM/HWRT/Cull Hygiene** (`Source/UnrealTour/Track/CircuitCollisions.cpp`):
   - Disabled `CastShadow`, `bVisibleInRayTracing`, and `bAffectDistanceFieldLighting` and set `450 m` draw-distance culling (`45000 cm`) on all 40 movable knockable prop visuals without altering rigid-body physics.
4. **[T1.6] Rival Car HWRT & Distant Caliper Hygiene** (`Source/UnrealTour/Vehicle/TourCarBody.h/.cpp`):
   - Disabled `StaticShell->bVisibleInRayTracing` at `DistantFar` (`>65 m`), added hysteresis-gated wheel/caliper HWRT disable beyond `18 m` (re-enable `<15 m`), and hid sub-pixel brake calipers beyond `30 m` (re-show `<26 m`). Showroom hero cars and close/player cars remain 100% untouched.
5. **[T1.7] 1440p/120 FPS CPU & Streaming Stutter Elimination** (`Config/DefaultEngine.ini`, `Config/DefaultScalability.ini`, `Menu/TourSlate.cpp`, `Mode/TourModeDrive.cpp`, `Mode/TourModeRace.cpp`):
   - Set `r.Streaming.PoolSize=2048` and `r.Streaming.AmortizeCPUToGPUCopy=1` (both `[SystemSettings]` and `[TextureQuality@3]`).
   - Added discrete HUD state snapshot + 60 Hz active-HUD repaint pacing (and zero wasted repaints while paused/results are static) in `STourRoot::Present`, preserving instant discrete updates and full automation test behavior.
   - Tightened wheel track-limit `Route.Project3D` search radius around `NearEdge` (`Radius=6`, early-out when `!bActive`), and skipped HUD-only instrument smoothing for unfocused AI cars plus per-wheel audio telemetry for distant unfocused AI cars (`>225 m`), preserving 100% bit-identical physics, AI, and FIA track-limits determinism.

---

## 2. Clean Uncontended Benchmark Results (RTX 5070 Ti, 8-Car GT3 Pack)

| Scenario | Baseline (`71a6246`) | Wave 1 (`orca/perf-fps-opt-wave1`) | Uplift / Delta |
|---|---:|---:|---:|
| **Silverstone GP — 4K Native TSR (100%) Epic (`sg=3`)** | 63.78–65.68 FPS (14.43–14.80 ms GPU, 56.1–59.7 1% Low) | **87.62 FPS** (**10.67 ms** GPU, **76.02 FPS** 1% Low) | **+21.9 to +23.8 FPS (+33.4%–+37.4%)**, -3.76 to -4.13 ms GPU |
| **Spa-Francorchamps — 4K Native TSR (100%) Epic (`sg=3`)** | 66.36 FPS (14.20 ms GPU, 54.82 1% Low) | **88.91 FPS** (**10.45 ms** GPU, **73.40 FPS** 1% Low) | **+22.55 FPS (+34.0%)**, -3.75 ms GPU |
| **Suzuka GP — 4K Native TSR (100%) Epic (`sg=3`)** | 64.57 FPS (14.71 ms GPU) | **86.82 FPS** (**10.34 ms** GPU) | **+22.25 FPS (+34.5%)**, -4.37 ms GPU |
| **Silverstone GP — 1440p Native TSR (100%) Epic (`sg=3`)** | 84.64 FPS (10.46 ms GPU, **50.28 1% Low**, GT 6.26 ms, 33.2 ms spike) | **139.50 FPS** (**5.97 ms** GPU, **105.84 FPS** 1% Low, GT 4.64 ms) | **+54.86 FPS (+64.8%)**, **+55.56 FPS (+110.5%) 1% Low**, -1.62 ms GT |
| **Silverstone GP — 4K Native High (`sg=2`)** | ~81–83 FPS est. | **91.20 FPS** (10.20 ms GPU, 82.06 1% Low, 4,361 MB VRAM) | Clean High tier step (-637 MB VRAM vs Epic) |
| **Silverstone GP — 4K Native Ultra (`sg=4` / `@Cine`)** | — | **59.01 FPS** (15.94 ms GPU, 52.68 1% Low, 5,608 MB VRAM) | Full-res reflections + FrontLayer + SPG=16 hero preset |
| **Silverstone GP — 4K Epic TSR 75%** | — | **7.25 ms GPU** (138 FPS GPU-equivalent) | High-refresh 4K upscaled headroom |

---

## 3. Quality, Build & Regression Gates

- **Clean-Tree Unity Build** (`TOUR_NO_DLSS=1`, `Build.cmd -NoDLSS -DisableAdaptiveUnity`): **PASS** (0 errors, 0 compiler warnings).
- **Automated Regression Suite** (`CheckFast.cmd -ExistingBuild -FullAuto`): **168/168 PASS** (0 failed, including all 56 `Check.cmd` required tests, updated `TourLookDevPerfTests`, `V4BottomHud`, `TourGT3Tests`, `TourSoundTests`, `ShowcaseCameras`).
- **Canonical Silverstone `RenderStability`** (`1600x900` Epic solo, `Tools/RenderStability.py --max-stand-delta 1.40`): **PASS** (`stationary.stand.mean_delta = 0.752 <= 1.40`, `frame = 0.448`, `pit = 0.329`, `line = 0.264`, `rear = 0.436`, `road = 0.297`).
- **Visual Quality Verification PNGs** (all visually inspected):
  - `silverstone-4k-epic-8car-pack.png` — 4K Native TSR Epic 8-car GT3 pack on Silverstone GP.
  - `silverstone-1080p-epic-pack-midlap.png` — 1080p Epic 8-car GT3 pack mid-lap (119 FPS / 8.4 ms live overlay).
  - `spa-1080p-epic-8car-pack.png` — 1080p Epic 8-car GT3 pack on Spa-Francorchamps.
  - `suzuka-1080p-epic-8car-pack.png` — 1080p Epic 8-car GT3 pack on Suzuka GP.
  - `showroom-hero-gt3.png` — Huracán GT3 Iron Dames #83 in Menu Showroom (full FrontLayer glazing + basalt floor reflections preserved).
  - `showroom-hero-amg.png` — Mercedes-AMG GT3 Evo Red Bull #3 in Menu Showroom (zero visual regression).
