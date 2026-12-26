# Wave B-1: 4K Main Menu Showroom & Slate Performance Optimization Report

Branch: `orca/perf-wave-b1-menu` (branched from `main` at `cd11f86` — Wave A+C + Item 173 CIRCUIT 3-view switcher).  
Hardware: NVIDIA GeForce RTX 5070 Ti, AMD Ryzen 7 9700X (8C/16T), DX12 SM6, UE 5.9.  
Profile Mode: **Native 4K (`3840x2160`) TSR 100% Epic (`Scalability 3`), uncapped (`t.MaxFPS 0; r.VSync 0`), strictly offscreen (`-RenderOffScreen -unattended -nosplash -nosound`) under `Tools/WithGpuLock.ps1`**.

## 1. Before vs After — 4K Native TSR Epic Menu Profiling

| Menu Screen (4K Native TSR Epic) | Before (`cd11f86`) Avg FPS (1% Low) | After Wave B-1 Avg FPS (1% Low) | FPS Gain | Before GPU ms | After GPU ms | LumenRefl ms (B → A) | Lights ms (B → A) | ShadowD ms (B → A) | CloudShad / DOF ms (B → A) | SlateUI Blur / p99 ms (B → A) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **HOME Showroom (SU7 Ferrari Red)** | 34.20 (31.51) | **57.20 (53.34)** | **+67.3%** (+69.3% 1%L) | 28.01 | **16.78** (-40.1%) | 5.55 → **3.92** | 8.68 → **4.56** | 1.71 → **0.94** | 0.81 / 1.17 → **0.00 / 0.00** | 2→2 / 1.52 → **0.37** |
| **GARAGE (Huracán GT3 LOD0)** | 33.05 (28.21) | **56.11 (52.39)** | **+69.8%** (+85.7% 1%L) | 28.97 | **17.10** (-41.0%) | 5.70 → **3.88** | 8.66 → **4.60** | 2.25 → **1.02** | 1.01 / 1.12 → **0.00 / 0.00** | 3→2 / 1.53 → **0.07** |
| **SETTINGS (Display over Showroom)** | ~29–34* | **62.86 (55.29)** | **~+85–115%** | ~29–34* | **16.28** | ~5.6 → **3.94** | ~8.7 → **4.35** | ~1.7 → **0.68** | ~0.8 / 1.1 → **0.00 / 0.00** | 2→2 (k96→32) / **0.96** |
| **CIRCUIT Silverstone (3-View)** | 53.15 (41.70) | **77.00 (66.68)** | **+44.9%** (+59.9% 1%L) | 16.87 | **12.25** (-27.4%) | 1.07 → **0.74** | 0.30 → 0.30 | 1.17 → **0.56** | 1.63 / 0.00 → **0.83 / 0.00** | 4/5→2 / 2.35 → **0.10** |
| **CIRCUIT Spa (3-View)** | 64.3 GPU-eq† | **84.9 GPU-eq†** | **+32.0% GPU** | 15.54 | **11.78** (-24.2%) | 0.93 → **0.58** | 0.32 → 0.32 | 0.72 → **0.50** | 0.86 / 0.00 → **0.85 / 0.00** | 4/5→2 / 1.72 → **0.38** |

*\*Before Settings baseline was ~29–34 FPS on `b02fad7` / `cd11f86` (same Showroom backdrop + 96-tap 4K Settings Drawer blur); `TOUR MENU BENCH` on HOME SU7 independently verified `56.65 FPS` (`avgMs=17.652`, `p99Ms=20.627`, `3840x2160`).*  
*†Spa GPU-bound throughput (`1000 / GPU ms`): `15.54 ms -> 11.78 ms` (`64.3 -> 84.9 FPS` GPU-equivalent).*

## 2. Implemented Wave B-1 Optimizations

1. **Fixed `SetShowroomVisible(false)` Visibility & Shadow Leak (`Menu/TourMenuStage.h/.cpp`)**
   - `SetShowroomVisible(false)` (idempotent per state change) now hides `ShowroomGalleryComp`, `PreviewCar` (all visual components, LOD1 proxies, and grounding decal), and all 6 studio `URectLightComponent`s while disabling shadow casting, ray tracing, and distance-field contribution on CIRCUIT showcase.
   - `SetShowroomVisible(true)` cleanly restores the gallery, preview car, LOD1 proxies, and active studio rig on HOME / GARAGE / SETTINGS.
2. **Showroom 4K Lumen Reflections, Studio Rig, LOD1 RT/Shadow Proxy, CloudAO & DOF (`Rendering/TourLookDev.cpp`, `Menu/TourMenuStage.cpp`)**
   - Tuned `ConfigureShowroomPostProcess` Lumen Reflections from `2-bounce / 1.50-quality / 0.55-roughness` to `1-bounce / 1.0-quality / 0.45-roughness` while keeping HitLighting reflections and manual `-0.86 EV` exposure intact.
   - Consolidated the studio rig to **1 shadow-casting key `RectLight`** (`StudioOverheadBank`, `ShadowResolutionScale=0.5`, tightened `AttenuationRadius=1000`) plus **2 non-shadow-casting soft fill/rim `RectLights`** (`StudioKeySoftbox` widened to incorporate flank sheen, `StudioCoolRimStrip` with `IndirectLightingIntensity=0`, `AttenuationRadius=1150`), cutting `GPU/Lights` from `8.68 ms` to `4.56 ms` (`-47.5%`).
   - Added locked **LOD1 sibling RT/shadow proxy** components (`bHiddenInGame=true`, `bCastHiddenShadow=true`, `bAffectIndirectLightingWhileHidden=true`, `bVisibleInRayTracing=true`, sharing live `UMaterialInstanceDynamic` paint slots) for multi-LOD `PreviewCar` meshes while keeping **100% lossless LOD0 visual meshes** in the main raster pass (cutting GT3 `ShadowDepths` from `2.25 ms` to `1.02 ms`, `-54.7%`).
   - Disabled `SkyLight->bCloudAmbientOcclusion` and `Sun->bCastCloudShadows` while in the covered Showroom (`VolumetricCloudShadow: 0.81–1.01 ms -> 0.00 ms`) and restored both cleanly on CIRCUIT and `EndPlay()` (on-track driving).
   - Disabled Showroom CircleDOF (`DepthOfFieldFocalDistance = 0.f`, `bOverride_DepthOfFieldFstop = false`), eliminating `1.12–1.17 ms` GPU cost with sharper 4K car & gallery detail.
3. **4K Slate Blur Budget, Minimap RDP Decimation & Dirty-Flag `STourRoot::Present` (`Menu/TourSlate.cpp`, `HUD/TourDisplayMinimap.cpp`)**
   - Capped 4K `SBackgroundBlur` kernels (`96 -> 32`, `64 -> 24`, `33 -> 16`) and merged adjacent CIRCUIT right-column cards into a single pass (`4/5 -> 2` max blur passes per menu page), slashing 4K `SlateUI` GPU p99 by `75–96%`.
   - Added iterative curvature-adaptive Ramer-Douglas-Peucker decimation (`< 0.12 px` chord error at native 4K, preserving exact sector boundaries and `TourMenu::DiagramPoints()` contract) and screen-space polyline caching for both Menu `FPanel::Map` and in-race `FPanel::DrawMinimap`.
   - Added state-snapshot dirty-flag gating + deferred `CommitHover()` in `STourRoot::Present()` so static menu frames skip redundant `Invalidate(EInvalidateWidgetReason::Paint)` calls while live in-race HUD (`Page == 4`) and reveal animations remain unconditionally refreshed.

## 3. Visual Parity & Verification

| Capture (`3840x2160`) | Mean Luminance (Before → After) | Center ROI Highlight Clip ≥254 (Before → After) | Notes |
|---|---:|---:|---|
| `before-home-su7-4k.png` → `after-home-su7-4k.png` | 52.7 → 51.2 | 0.116% → 0.119% (DRL LEDs only; 0% paint clip) | Clearcoat depth, grounding shadow, satin floor reflections preserved |
| `before-garage-gt3-4k.png` → `after-garage-gt3-4k.png` | 51.7 → 50.6 | **0.000% → 0.000%** | Lossless LOD0 bodywork & Iron Dames #83 livery |
| `before-circuit-silverstone-4k.png` → `after-circuit-silverstone-4k.png` | 83.8 → 83.6 | — | Crisp 4K decimated diagram, Item 173 3-view switcher, 2-pass frosted glass |
| `before-circuit-spa-4k.png` → `after-circuit-spa-4k.png` | 59.7 → 60.0 | — | Crisp Spa diagram, Eau Rouge/Raidillon aerial & 3-view switcher intact |
| `before-settings-display-4k.png` → `after-settings-display-4k.png` | 52.9 → 52.3 | 8.670% → 8.670% (white selection bar) | Clean 32-tap frosted glass drawer |

- **Clean-Tree Full Unity Build (`Build.cmd -NoDLSS -DisableAdaptiveUnity`)**: PASS (0 errors, 0 warnings)
- **Headless `-NullRHI` `CheckFast.cmd -ExistingBuild -Domain=UI`**: PASS (100% Menu + Settings tests)
- **Headless `-NullRHI` `CheckFast.cmd -ExistingBuild -Filter=UnrealTour.PerfOverlay.+UnrealTour.Display.`**: PASS (8/8 including `WaveACInvariants` & `WaveB1MenuInvariants`)
- **Offscreen `-RenderOffScreen` `UnrealTour.Menu.Flow`**: PASS (`TOUR VERIFY MenuFlow PASS`, including Showroom visibility/RectLight/Gallery/CloudAO runtime checks)
- **Offscreen `-RenderOffScreen` `UnrealTour.Settings.UI`**: PASS (`TOUR VERIFY SettingsUI PASS`)
