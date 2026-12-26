# Porsche 911 GT3 R (992) — Vehicle Model & Handoff Specification

**Vehicle ID:** `Porsche992GT3R`
**Display Name:** Porsche 911 GT3 R (992)
**Livery:** AO Racing #80 "Rexy" (IMSA WeatherTech GTD Pro)
**Asset Root:** `/Game/Vehicle/Porsche992GT3R` (`Content/Vehicle/Porsche992GT3R/`, 40 `.uasset` files, **24.82 MiB** total via Git LFS)
**Owner Team:** `vehicle` (Item 187 Inaugural Mission)
**Downstream Handoff Targets:** `infra` (Item 188 multi-GT3 registry), `physics` (rear-engine 39/61 dynamics), `audio` (4.2L NA Flat-6 9,250 RPM voice)

---

## 1. Selection Rationale & Lineup Contrast

UnrealTour's existing roster pairs an AWD tri-motor EV sedan (**Xiaomi SU7 Ultra**, Lightning Yellow) with a mid-engine NA V10 supercar (**Lamborghini Huracán GT3 EVO2**, Iron Dames #83 Pink). Evaluating downloadable CC-BY FIA GT3 candidates (Porsche 911 GT3 R (992), Mercedes-AMG GT3 Evo, BMW M4 GT3, Ferrari 296 GT3), the **Porsche 911 GT3 R (992)** delivers the strongest three-axis differentiation and highest source mesh fidelity:

| Contrast Axis | Lamborghini Huracán GT3 EVO2 (Existing) | Porsche 911 GT3 R (992) (New) |
|---|---|---|
| **Silhouette & Livery** | Low wedge Italian supercar, Iron Dames #83 Pink/White | Iconic 911 teardrop roofline, round 4-point LED headlights, wide rear haunches, swan-neck wing, full-width 992 red lightbar, AO Racing #80 "Rexy" Emerald Green |
| **Layout & Weight Split** | Mid-engine RWD, **42/58** static weight distribution, 2,650 mm wheelbase | **Rear-engine** RWD, **39/61** static weight distribution (classic pendulum trail-braking + superior slow-corner traction), nimble **2,519 mm** wheelbase (-131 mm shorter) |
| **Powertrain & Audio** | 5.2L odd-firing NA V10, 8,600 RPM redline | **4.2L NA Flat-6** (boxer 1-6-2-4-3-5), **9,250 RPM** mechanical chainsaw scream |
| **Model Fidelity vs Budget** | 818,327 tris, 70.8 MiB UE content | **469,988 tris** (5× denser tire mesh than AMG GT3 Evo: 2,880 vs 576 tris/tire), **24.82 MiB** UE content, exact 1:1 Porsche Motorsport body dimensions |

### Candidate Summary
- **Adopted:** `Porsche 992 GT3R (Rexy)` by `toddeppe` (UID `858bfc7639cd44d2bc0f9c1963d00161`, CC BY 4.0) — 106 clean parts, 469,988 tris, 4K body/interior & 2K secondary PBR maps, clean wheel/caliper hierarchy, exact 4,619 × 2,049 mm body dimensions, 2,880-tri tires.
- **Evaluated & Runner-Up:** `Mercedes Benz AMG GT3 Red Bull` by `toddeppe` (UID `83c34fe5c0d64d838bc3c5e0f2d7f56a`, CC BY 4.0) — clean 420k-tri front-mid V8 candidate, kept as a strong future third GT3 option; edged out here by the Porsche's 5× smoother tire geometry (2,880 vs 576 tris/tire) and sharper contrast in rear-engine 39/61 handling + 9,250 RPM flat-6 acoustics.

---

## 2. Source & Attribution Record

| Field | Value |
|---|---|
| Title | **Porsche 992 GT3R (Rexy)** |
| Author | **toddeppe** — https://sketchfab.com/toddeppe |
| Base Model Credit | **MattDoesBlender** — https://sketchfab.com/MattDoesBlender |
| Source URL | https://sketchfab.com/3d-models/porsche-992-gt3r-rexy-858bfc7639cd44d2bc0f9c1963d00161 |
| Sketchfab UID | `858bfc7639cd44d2bc0f9c1963d00161` |
| License | **CC BY 4.0** — https://creativecommons.org/licenses/by/4.0/ |
| Raw Download | Git-ignored `Saved/Porsche992GT3R/source/` (with `ATTRIBUTION.txt` / `ATTRIBUTION.json`); credit appended to `CREDITS.md` |

---

## 3. Real-World vs Modeled Proportions

| Dimension | Real Porsche 911 GT3 R (992) Spec | Modeled / Normalized Value | Delta |
|---|---:|---:|---:|
| **Body Length (excl. wing overhang)** | 4,619 mm | **4,619.3 mm** | +0.3 mm (+0.01%) |
| **Overall Length (incl. swan-neck wing)** | ~4,750–4,770 mm | **4,767.8 mm** | Nominal |
| **Body Width (front / rear)** | 2,039 mm front / 2,050 mm rear | **2,049.1 mm** | -0.9 mm (-0.04%) |
| **Overall Height (to wing/roofline)** | ~1,250 mm (wing) / 1,215 mm (roof) | **1,246.1 mm** (wing) / **1,215.9 mm** (roof) | -3.9 mm |
| **Wheelbase** | 2,507 mm | **2,519.0 mm** | +12.0 mm (+0.48%, concentric in arches) |
| **Track (Centerline)** | ~1,630–1,660 mm | **1,630.0 mm** (`81.50 cm` half-track) | Nominal FIA GT3 |
| **Front Splitter Ground Clearance** | ~58.0 mm (FIA GT3 static ride height) | **58.00 mm** | 0.00 mm (exact) |
| **Front Slick Tire (30/68-18)** | 680 mm dia × ~305–320 mm width | **680.0 mm dia × 318.0 mm width** | Exact FIA GT3 |
| **Rear Slick Tire (31/71-18)** | 710 mm dia × ~325–360 mm width | **680.0 mm normalized dia × 358.0 mm width** | Shared 34.0 cm game radius, +40 mm stagger |

---

## 4. Fine-Modeling & Optimization Summary

All geometry refinement is reproducible via `Tools/Vehicle/PreparePorsche992GT3R.py`:

1. **Coordinate Frame & CG Origin Normalization**: Rotated `+90°` around Z into UnrealTour's vehicle frame (`+X` forward, `+Y` left in Blender -> `+X` forward, `+Y` right in UE cm). Actor origin `(0, 0, 0)` placed at the **39/61 rear-engine CG** (`+153.66 cm` behind front axle, `-98.24 cm` ahead of rear axle) and `50.0 cm` above the ground plane (`Z = -50.0 cm` road plane).
2. **Exact FIA 58.0 mm Front Splitter Calibration**: Baked directly into `SM_Porsche992GT3R_Shell` (`splitter_clearance_mm = 58.00 mm`, mid-floor `49.71 mm`) — requires **zero** runtime `StaticShellLiftM` offset!
3. **Wheel Width, Rolling Radius & Zero-Wobble Hub Pivots (Item 162/163 Lesson)**:
   - Front tires normalized from `325.0 mm` -> **`318.0 mm`** (`scale_y = 0.9786`), rear tires normalized from `405.0 mm` -> **`358.0 mm`** (`scale_y = 0.8841`) with inverse-transpose split-normal transformation so sidewall & spoke shading stays physically accurate.
   - All 4 wheels normalized to exact **`34.0 cm` (`0.340 m`)** rolling radius with hub-centered pivots (`<= 0.2 mm` center error -> **zero spin wobble**).
4. **Source Defect Repairs**:
   - Replaced broken untextured `material_0` on `Wheel-RF-ValveStem_108` by Y-mirroring the clean `Wheel-LF-ValveStem_78` (with valid `WHEEL` UVs and outward normals).
   - Fixed ~15° left/right brake caliper pitch asymmetry in the source glTF by Y-mirroring `LF -> RF` and `RR -> LR` with proper winding/normal flips (`0.1 mm` L/R caliper symmetry).
   - Compensated rear caliper lateral Y offset (`disc_off_y * (scale_y - scale_xz)`) so every 391 mm slotted brake rotor sits dead-center inside its caliper pad slot after rear width normalization.
5. **Headlight / Brake-Light Split & Zero-Ghosting Glass Hygiene (Item 164 Lesson)**:
   - Split `Glass-LED_47` at `X = 0`: front 4-point Porsche LED DRLs (`4,320 tris`) stay in `GLASS`; rear FIA rain-light LEDs (`528 tris`), full-width 992 `RedLightBar` (`730 tris`), `TailLights` (`2,306 tris`), and `RainLight` (`52 tris`) move to the dedicated **`BRAKELIGHT`** slot (`3,616 tris` total) for dynamic `EmissiveStrength` boosting (`2.4` idle -> `9.0` braking).
   - Synthesized two dedicated 1K emissive masks (`T_Porsche992GT3R_GLASS_Emissive` for front cool-white 4-point LEDs and `T_Porsche992GT3R_BRAKELIGHT_Emissive` for rear crimson lightbar/brakes/rainlight).
   - Set **`output_translucent_velocity = True`** on `M_Porsche992GT3R_Glass` (verified by hard assertion) alongside `TLM_SURFACE_PER_PIXEL_LIGHTING`, `allow_front_layer_translucency = True`, `screen_space_reflections = True`, and Fresnel optical glass opacity/roughness -> **zero high-speed rear ghosting under Lumen/TSR**.
6. **Material Consolidation & UV/LOD Optimization (Item 178/179 Lesson)**:
   - Stripped unused `UV1..UV3` channels (all Porsche PBR textures sample `UV0` exclusively), cutting FBX vertex payload and runtime vertex fetch.
   - Consolidated to the exact 7-slot UnrealTour GT3 contract (`BODY`, `CHASSIS`, `GLASS`, `BRAKELIGHT`, `INTERIOR` on Shell; `TIRE`, `WHEEL` on Wheels; `WHEEL` on Brakes) with 20 PBR maps (4 × 2K + 16 × 1K).
   - Used `BLEND_MASKED` (`0.333`) for `BODY` (clear-coat + optional Rexy green `Repaint` chroma mask), `CHASSIS` (grilles), and `INTERIOR` (see-through racing window safety net).
   - Disabled Nanite on mixed masked/translucent shell and built precision multi-LODs via `Tools/Vehicle/OptimizePorsche992GT3RLODs.py`:

| Asset | LOD0 (Hero) | LOD1 (Gameplay) | LOD2 (Mid AI) | LOD3 (Far AI) | Slots |
|---|---:|---:|---:|---:|---|
| `SM_Porsche992GT3R_Shell` | 421,036 tris / 328,920 v (ss 1.00) | ~105k tris / 103,683 v (ss 0.85) | ~34k tris / 38,491 v (ss 0.35) | ~12k tris / 15,272 v (ss 0.14) | `BODY, CHASSIS, GLASS, BRAKELIGHT, INTERIOR` |
| `SM_Porsche992GT3R_WheelFL/FR` | 10,986 tris / 7,777–7,992 v (ss 1.00) | ~5.5k tris / 4,490–4,652 v (ss 0.32) | ~3.3k tris / 2,828–2,948 v (ss 0.12) | — | `TIRE, WHEEL` |
| `SM_Porsche992GT3R_WheelRL/RR` | 10,986 tris / 7,777 v (ss 1.00) | ~5.5k tris / 4,492–4,495 v (ss 0.32) | ~3.3k tris / 2,826–2,830 v (ss 0.12) | — | `TIRE, WHEEL` |
| `SM_Porsche992GT3R_BrakeFL/FR/RL/RR` | 1,252 tris / 1,238–3,624 v (ss 1.00) | ~440 tris / 593–1,278 v (ss 0.22) | ~190 tris / 287–548 v (ss 0.08) | — | `WHEEL` |
| **Total (Complete Vehicle LOD0)** | **469,988 tris / 364,148 verts** | — | — | — | **7 consolidated slots** |

---

## 5. Wheel-to-Fender & Inner Liner Clearance Verification

Measured against exact steered + cambered tire cylinders (`r = 340 mm`, front `318 mm @ -3.4° camber`, rear `358 mm @ -2.5° camber`, `81.5 cm` half-track, `58.0 mm` static splitter height). `779` hidden inner wheel-well liner vertices (`Chassis-Underbody` / `Chassis-Black`) were recessed away from the full-lock sweep envelope without altering any exterior painted bodywork, splitter, or diffuser surface.

| Corner & Steer Angle | Vertical Fender-Arch Clearance Over Tire | Min 3D Body Clearance | Min 3D Inner Liner Clearance (Before -> After) |
|---|---:|---:|---:|
| **FL @ 0° (static)** | **+68.53 mm** | +36.28 mm | +17.93 mm -> **+23.85 mm** |
| **FL @ -25° (full lock)** | **+48.71 mm** | +26.53 mm | +14.89 mm -> **+26.54 mm** |
| **FL @ +25° (full lock)** | **+42.80 mm** | +25.23 mm | +2.75 mm -> **+25.23 mm** |
| **FR @ 0° (static)** | **+68.53 mm** | +36.20 mm | -110.43 mm -> **+23.82 mm** |
| **FR @ -25° (full lock)** | **+42.78 mm** | +25.19 mm | -114.78 mm -> **+25.19 mm** |
| **FR @ +25° (full lock)** | **+48.69 mm** | +26.47 mm | -115.87 mm -> **+26.47 mm** |
| **RL @ 0° (static)** | **+66.52 mm** | +27.96 mm | -140.29 mm -> **+30.23 mm** |
| **RR @ 0° (static)** | **+66.52 mm** | +28.02 mm | -128.02 mm -> **+30.15 mm** |

All four corners clear the painted fender arch crown by **+42.8 mm to +68.5 mm** at static ride height and ±25° full steering lock (exceeding the mandatory `>= 40 mm` requirement), with zero inner-liner interference. Recommended visual bump ceiling for `physics`/`infra`: `VisualArchBumpMaxFrontM = 0.038` m, `VisualArchBumpMaxRearM = 0.045` m.

---

## 6. Exact Geometric Handoff Contract (`infra` & `physics`)

All values below are verified directly against the imported UE 5.9 `.uasset` bounding boxes (`Saved/Porsche992GT3R/ue_import_bounds.json`, UE left-handed `+X` forward, `+Y` right, `+Z` up, cm, chassis origin at CG `Z = 50.0 cm` above road):

```cpp
// FTourWheelLayout { Front, Rear, HalfTrack, Radius } in cm:
inline constexpr FTourWheelLayout Porsche992GT3RLayout{153.66, 98.24, 81.50, 34.0};

// Chaos welded collision box (covers body X=[-205.14, +261.79] cm, width 204.91 cm, sill-to-belt 64 cm):
inline const FVector Porsche992GT3RCollisionExtentCm(233.46, 102.45, 32.0);
inline const FVector Porsche992GT3RCollisionCenterOffsetCm(28.33, 0.0, 0.0);
```

| Parameter | Exact Value | Notes |
|---|---|---|
| **AssetRoot** | `/Game/Vehicle/Porsche992GT3R` | Standard `SM_Porsche992GT3R_{Shell,WheelFL..RR,BrakeFL..RR}` & `MI_Porsche992GT3R_BrakeLight` naming |
| **Wheelbase** | **251.90 cm** (`2.5190 m`) | `Front = +153.66 cm`, `Rear = 98.24 cm` (`-98.24 cm` X) |
| **Static Weight Split** | **39.0% front / 61.0% rear** | `Rear / Wheelbase = 98.24 / 251.90 = 0.3900` |
| **Track / Half-Track** | **163.00 cm** / **81.50 cm** | Symmetric F/R hub centerlines (`FL/RL Y=-81.50 cm`, `FR/RR Y=+81.50 cm`) |
| **Hub Coordinates (UE cm)** | FL `(+153.66, -81.50, -16.00)` / FR `(+153.66, +81.50, -16.00)` / RL `(-98.24, -81.50, -16.00)` / RR `(-98.24, +81.50, -16.00)` | Tire bottom rests at `Z = -50.00 cm` |
| **Tire Diameters & Widths** | **68.00 cm** (`r = 34.00 cm`) × **31.80 cm** front / **35.80 cm** rear | Exact FIA GT3 stagger (+40 mm rear) |
| **Shell UE Bounds (cm)** | `min = (-214.99, -102.46, -45.03)`, `max = (+261.79, +102.45, +74.61)` | Size `476.78 × 204.91 × 119.64 cm` |
| **Front Nose Ahead of CG** | **`+261.79 cm`** | Front splitter tip (`FrontNoseAheadCm = 261.79`) |
| **Front Overhang (ahead of front axle)** | **`108.13 cm`** | `261.79 - 153.66` |
| **Rear Overhang (behind rear axle)** | **`106.89 cm`** (body) / **`116.75 cm`** (swan-neck wing) | Body tail `X = -205.14 cm`; wing endplate `X = -214.99 cm` |
| **Body Geometric Centre X** | **`+28.33 cm`** | For Showroom/chase camera framing (`BodyCentreCm = 28.33`) |
| **Static Splitter / Floor Height** | **`58.00 mm`** splitter / **`49.71 mm`** mid-floor | Baked into shell -> **`StaticShellLiftM = 0.0`!** |
| **Static Camber** | **`-3.4°` front / `-2.5°` rear** | Matches FIA GT3 slick alignment |
| **Real Car Reference (for `physics` & `audio`)** | 4,194 cc NA Flat-6 (9,250 RPM redline, ~416 kW / 565 PS BoP, 6-spd sequential RWD, 1,250 kg dry / ~1,300–1,330 kg BoP, 39/61 rear-engine) | Reference only — `physics` & `audio` own final BoP/DSP tuning |

---

## 7. Reproducible Pipeline Commands

```powershell
$bl = 'C:\Program Files\Blender Foundation\Blender 5.3\blender.exe'
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$env:TOUR_NO_DLSS = '1'

# 1. Download CC-BY 4.0 glTF package into git-ignored Saved/
& Tools/Sketchfab/sketchfab.ps1 download 858bfc7639cd44d2bc0f9c1963d00161 --out Saved/Porsche992GT3R/source --force

# 2. Fine-model, normalize, symmetrize calipers, recess liners, export 9 FBX + .blend + manifest
& $bl --background --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/PreparePorsche992GT3R.py -- Saved/Porsche992GT3R/source/scene.gltf --out Saved/Porsche992GT3R

# 3. Prepare 2K/1K PBR textures + synthesized front DRL & rear brake-light emissive maps
& $bl --background --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/PreparePorsche992GT3RTextures.py

# 4. Headless UE 5.9 texture/material import, mesh import, and precision multi-LOD build
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\CreatePorsche992GT3RMaterials.py" -NullRHI -nosound -unattended -nosplash -nop4
& $ue "$PWD\UnrealTour.uproject" -run=pythonscript "-script=$PWD\Tools\Vehicle\ImportPorsche992GT3RAssets.py" -NullRHI -nosound -unattended -nosplash -nop4
& $ue "$PWD\UnrealTour.uproject" "-ExecutePythonScript=$PWD\Tools\Vehicle\OptimizePorsche992GT3RLODs.py" -NullRHI -nosound -unattended -nosplash -nop4

# 5. Headless Cycles multi-angle verification renders
& $bl --background --factory-startup --disable-autoexec --python-exit-code 1 -P Tools/Vehicle/RenderPorsche992GT3R.py -- --views verify --samples 48
```

---

## 8. Multi-Angle Verification Renders

All 9 studio verification PNGs (1600×900, Cycles OptiX denoised, AgX tone mapping, `-3.4°/-2.5°` static GT3 camber) are committed under `Docs/Vehicles/Porsche992GT3R/renders/`:

- `renders/front34.png` — Front 3/4 hero (AO Racing #80 Rexy livery, splitter, 4-point LEDs, swan-neck wing)
- `renders/rear34.png` — Rear 3/4 hero (911 haunches, full-width 992 red lightbar, diffuser, twin exhausts)
- `renders/left_profile.png` — Side profile (2,519 mm wheelbase, 58 mm FIA stance, concentric arches)
- `renders/front.png` — Front elevation (2,049 mm width, 1,630 mm track, dive planes, symmetry)
- `renders/rear.png` — Rear elevation (swan-neck struts, rear diffuser, FIA rain light, roll cage)
- `renders/top.png` — Top plan view (coke-bottle aerodynamics, hood extractor duct, wing chord)
- `renders/wheel_front_closeup.png` — Front wheel/caliper close-up (318 mm slick, 391 mm slotted rotor, low-CG caliper)
- `renders/wheel_rear_closeup.png` — Rear wheel/caliper close-up (358 mm staggered slick, symmetrized rear caliper)
- `renders/wheel_steer_lock.png` — **+25° full-lock steer proof** (zero fender/liner/caliper clipping)
