# UnrealTour

**UnrealTour** is an Unreal Engine 5.9 GT3 motorsport racing simulator for Windows featuring 4 surveyed FIA Grade 1 circuits, 5 homologated FIA GT3 race cars plus the Xiaomi SU7 Ultra, a 960 Hz Pacejka MF6.2 physics engine, AI 4.5 multi-car racecraft, dynamic weather and rain simulation, a broadcast Spectate TV Director, and real-time motorsport audio.

[Circuits](#circuits) · [Vehicles](#vehicles) · [Core Systems & Highlights](#core-systems--highlights) · [Controls](#controls) · [Quick Start](#quick-start) · [Developer Guide](Docs/DEVELOPMENT.md) · [Credits](CREDITS.md)

![3-wide FIA GT3 battle featuring the Huracan GT3, Porsche 911 GT3 R, and Mercedes-AMG GT3 Evo with the integrated Bottom HUD Proximity Radar](Docs/HUD/bottom-proximity-radar/02_pack_battle_rails_and_dock.png)

---

## Quick Start

1. **Prerequisites**: Windows 10/11, Unreal Engine 5.9 (`C:\Program Files\Epic Games\UE_5.9` or set `UE_ROOT`), Visual Studio 2022 with C++ desktop build tools, and Git LFS (`git lfs pull`).
2. **Launch the game**: Double-click **`Play.cmd`** (or **`Menu.cmd`**) to compile if needed and open the in-game **Scheme A2 Main Menu**.
   - Choose **Race** (default: Player + 7 AI, 3 laps, FIA track-limits steward), **Qualifying** (Solo or +1 AI, unlimited hotlaps), or **Spectate** (up to 8 AI with FIA Broadcast TV Director).
   - Pick your car, livery, circuit, Time of Day, Weather, Tire Compound (`Auto` / `Slick` / `Wet`), AI difficulty, and optional custom AI driver lineup, then press **Enter / Start Race**.
3. **Direct AutoDrive**: Double-click **`DriveAI.cmd`** to launch straight into an interactive AI showcase session.

> For build flags (`Build.cmd`, `TOUR_NO_DLSS=1`), tiered test gates (`CheckFast.cmd`, `Check.cmd`), GPU lock serialization (`Tools/WithGpuLock.ps1`), CLI overrides, automation scripts, and repository architecture, see the **[Developer Guide](Docs/DEVELOPMENT.md)**.

---

## Circuits

UnrealTour includes **4 surveyed FIA Grade 1 circuits** with real elevation profiles and circuit altitudes, calibrated 2K CC0 PBR surfaces (`TrackMaterialCore`) and shared venue architecture (`TrackArchKit`), 3D FIA-specification kerbs and drains, trackside weathering, Nanite venue geometry, and live trackside signals (**90 dynamic FIA marshal LED panels** — 18 Silverstone, 25 Spa, 23 Suzuka, 24 Monza — **19 split windsocks** driven by live wind direction and 4-tier droop, and 5-red-lights start gantries):

| Circuit | Location | Length | Turns | Elevation | Direction | Signature Features |
| --- | --- | ---: | ---: | ---: | --- | --- |
| **Silverstone Circuit** *(2024 Grand Prix)* | Northamptonshire, UK | 5,891 m | 18 | 11.1 m | Clockwise | The Wing pit complex, Abbey, Copse, Maggotts–Becketts–Chapel Esses |
| **Circuit de Spa-Francorchamps** *(FIA GT3 24h GP)* | Stavelot, Belgium | 7,004 m | 19 | 102.2 m | Clockwise | 16.8% Eau Rouge / Raidillon climb, Kemmel Straight, Pouhon, Blanchimont, red-yellow kerbs |
| **Suzuka Circuit** *(FIA International GP)* | Mie Prefecture, Japan | 5,807 m | 18 | 40.4 m | Figure-8 | Rhythmic uphill S-Curves, 60.07° 3D Crossover Bridge, 130R, Casio Triangle, rotating Ferris Wheel |
| **Autodromo Nazionale Monza** *(FIA Grand Prix)* | Lombardy, Italy | 5,793 m | 11 | 12.8 m | Clockwise | 340+ km/h straights, Tricolore kerbs, Parco di Monza parkland, Sopraelevata viaduct, Parabolica |

| Silverstone GP — Hamilton Straight & The Wing | Spa-Francorchamps — Eau Rouge & Raidillon |
| :---: | :---: |
| ![Silverstone GP start grid and The Wing pit complex](Docs/Track/anticartoon-wave2b/01-silverstone-grid-gantry-pitwall.png) | ![Spa-Francorchamps Eau Rouge and Raidillon uphill climb](Docs/Track/anticartoon-wave2a/06-spa-eaurouge-raidillon-fence-sponsors.png) |
| **Suzuka Circuit — FIA Grade 1 Grid & Ferris Wheel** | **Autodromo Nazionale Monza — Prima Variante (Rettifilo)** |
| ![Suzuka Circuit main straight, start gantry, and Ferris Wheel](Docs/Track/anticartoon-wave2c/02-suzuka-grid-ferris-masts.png) | ![Autodromo Nazionale Monza morning light approaching Rettifilo with Tricolore kerbs](Docs/Visuals/monza-wave2a/01_monza_morning_clear_rettifilo.png) |

---

## Vehicles

UnrealTour features a **GT3-first roster of 5 distinct FIA GT3 race cars**—each with its own Balance-of-Performance (BoP) engine architecture, weight distribution, suspension geometry, aero map, acoustic profile, and exhaust layout—plus the **Xiaomi SU7 Ultra** electric hyper-saloon (**34 liveries and factory finishes** across the garage):

| Vehicle | Class | Powertrain & Layout | Power / Torque | Redline | Mass | Finishes |
| --- | --- | --- | --- | ---: | ---: | ---: |
| **Lamborghini Huracán GT3 EVO2** | FIA GT3 | 5.2L NA V10 · Mid 42/58 · RWD 6-spd | 425 kW / 554 N·m | 8,600 rpm | 1,300 kg | 6 *(Iron Dames #83 + 5)* |
| **Porsche 911 GT3 R (992)** | FIA GT3 | 4.2L NA Flat-6 · Rear 39/61 · RWD 6-spd | 427 kW / 499 N·m | 9,250 rpm | 1,305 kg | 5 *(AO Racing #80 Rexy + 4)* |
| **Mercedes-AMG GT3 Evo** | FIA GT3 | 6.2L NA V8 · Front-Mid 51/49 · RWD 6-spd | 423 kW / 635 N·m | 7,200 rpm | 1,330 kg | 6 *(Red Bull #3 + 5)* |
| **BMW M4 GT3** | FIA GT3 | 3.0L Twin-Turbo I6 · Front 50/50 · RWD 6-spd | 425 kW / 650 N·m | 7,300 rpm | 1,325 kg | 5 *(Team WRT #46 Rossi + 4)* |
| **McLaren 720S GT3** | FIA GT3 | 4.0L Twin-Turbo V8 · Mid 42/58 · RWD 6-spd | 419 kW / 640 N·m | 8,000 rpm | 1,290 kg | 5 *(Inception Racing #70 + 4)* |
| **Xiaomi SU7 Ultra** | Track EV | Tri-Motor AWD Electric · Torque Vectoring | 1,330 kW / 1,770 N·m | — | 2,435 kg | 7 *(Lightning Yellow + 6)* |

| Scheme A2 Garage — Lamborghini Huracán GT3 | 8-Car Multi-Manufacturer GT3 Starting Grid |
| :---: | :---: |
| ![Scheme A2 Garage showcasing the Lamborghini Huracan GT3 Iron Dames #83 and all 6 vehicles](Docs/UI/menu-redesign-a2/02_garage_gt3_paints_zh.png) | ![8-car diverse GT3 starting grid on the main straight](Docs/Vehicles/wave-b-clean-paints/08_live_8car_diverse_grid.png) |
| **Porsche 911 GT3 R (992)** | **Mercedes-AMG GT3 Evo** |
| ![Porsche 911 GT3 R (992) in GT Silver Metallic](Docs/Vehicles/wave-b-clean-paints/03_porsche_gt_silver.png) | ![Mercedes-AMG GT3 Evo in Solarbeam Yellow](Docs/Vehicles/wave-b-clean-paints/02_amg_solarbeam_yellow.png) |
| **BMW M4 GT3** | **McLaren 720S GT3** |
| ![BMW M4 GT3 in Isle of Man Green](Docs/Vehicles/wave-b-clean-paints/01_bmw_isle_of_man_green.png) | ![McLaren 720S GT3 in Papaya Spark](Docs/Vehicles/wave-b-clean-paints/05_mclaren_papaya_spark.png) |

---

## Core Systems & Highlights

### 960 Hz Vehicle Dynamics & Pacejka MF6.2 Tire Physics (Physics 1.6)
- **Deterministic 960 Hz Substep Solver**: Fixed `1/960 s` semi-implicit Euler inner loop (`TourPhysicsCore`), producing cadence-invariant vehicle dynamics across 30 / 60 / 120 / 240 Hz outer frame rates, paired with 16-vertex boat-tapered chamfered collision hulls.
- **Pacejka MF6.2 Slick & Wet Tire Model**: Pirelli P Zero DHE GT3 slicks, Pirelli WHB wet tires (with NASA hydroplaning and worn-tread water-drain coupling), and SU7 semi-slicks featuring load-dependent peak slip angles, dynamic relaxation length, combined-slip weighting, pneumatic-trail sign reversal past peak slip, 3-phase wear/blistering, and a **3-zone (Inner / Mid / Outer) + flash-surface + brake-radiant** thermal and hot-pressure model.
- **Chassis, Suspension, Aero & Drivetrains**: 17-node 3D suspension kinematics LUT with Caster + KPI camber coupling and Cellasto packers; circuit GT3 aero trim packages with circuit-altitude air density and wind-field coupling; elastic driveline, Drexler multi-plate LSD, 6-speed pneumatic sequential GT3 gearboxes (upshift ignition cut, downshift auto-blip), FIA mechanical dual-master brake balance bar, Bosch-inspired ABS / TC1 & TC2 / ESC, opt-in fuel-stint mass/CG coupling, and tri-motor AWD torque vectoring with blended regen braking on the SU7 Ultra.
- **Tiered Collision Damage & 400 Hz FFB**: 6-zone mechanical/aero collision damage (`Off` / `Light` auto-repair / `Realistic`) and a 64-byte cache-line-aligned lock-free 5-channel FFB snapshot (`FTourFfbSnapshot`: main tie-rod rim torque plus kerb impulse, surface texture, wheel modal/flatspot harmonic, ABS/lockup pulse, and collision rim shock, with independent road-detail gain).

![BMW M4 GT3 approaching Turn 1 at Suzuka showing clean mirror/endplate rendering, active wine-red Prepare Brake Cue, and 3-zone tire temperatures](Docs/Vehicles/mirror-endplate-fix/01_bmw_m4_suzuka_farchase_mirror_wing.png)

### AI 4.5 Physics-Unified Racecraft & Multi-Car Battles
- **Unified Physics-Aware Planning & Control**: All 6 cars share a coupled dual-axle friction-circle trajectory solver and unified capability view (`FAIVehicleCapabilityView`), paired with single-frame centerline Frenet preview control and a C¹ analytical Smooth-CBF-QP lateral safety filter.
- **Frenet Lattice & 10-Play FIA Tactical Playbook**: 9-candidate C² Frenet lattice with 360° spatial occupancy, topology-adaptive launch homotopy, reciprocal 2-wide corridors, 6 offensive and 4 defensive plays, 95 m GT3 slipstream & asymmetric dirty-air downforce washout (`-14%` front / `-6%` rear), plus wet-line / dynamic dry-line selection and puddle braking.
- **Motorsport Race Loops**: Yellow-flag stationary/slow obstacle scan and bypass, Blue Flag lapping courtesy, Qualifying flying-lap etiquette, deterministic per-corner humanization on Low/Medium difficulty, and a custom **6-Axis AI Driver DNA** lineup editor.

![AI Lineup and 6-Axis Driver DNA Radar Chart customizer in Scheme A2 UI](Docs/UI/menu-redesign-a2/05_ai_lineup_bipolar_radar_zh.png)

### Dynamic Time-of-Day, Weather & Rain v2.1
- **4×8 Atmosphere Matrix & Tire Compounds**: Select **Auto (Local Time)**, **Morning**, **Noon**, or **Dusk** paired with **8 weather presets** (`Clear`, `Cloudy`, `Overcast`, `Light Rain`, `Heavy Rain`, `Dry → Rain`, `Rain → Dry`, `Dynamic`) and `Auto` / `Slick` / `Wet` tire selection. Each circuit carries latitude-tuned sun angles, aerial scattering, height fog, volumetric cloud density, exposure grading, and throttled SkyLight recapture.
- **20 Hz Wet-Track & Dry-Line PDE**: Per-circuit drainage zones and an 8-chunk parallel wetness PDE evolve standing water and car-swept dry racing lines in real time across physics hydroplaning, AI wet-line planning, audio, and rendering.
- **Rain v2.1 GPU VFX & Wet Shading**: Native UE 5.9 Niagara GPU rain (`NS_TourRainGPU`, 20,000 active particle budget across near bokeh, mid rain with rival aero-wake and SceneDepth collisions, far storm curtain, and collision micro-splashes), true-water F0 anisotropic wet BRDF, 4-channel Lagarde raindrop ripples and tire-over-puddle wakes, and Voronoi camera lens drops.

| Silverstone · Dusk Clear | Spa-Francorchamps · Morning Cloudy | Suzuka · Dusk Cloudy |
| :---: | :---: | :---: |
| ![Silverstone GP at Dusk Clear](Docs/Visuals/tod-weather/silverstone_dusk_clear.png) | ![Spa-Francorchamps at Morning Cloudy](Docs/Visuals/tod-weather/spa_morning_cloudy.png) | ![Suzuka Circuit at Dusk Cloudy](Docs/Visuals/tod-weather/suzuka_dusk_cloudy.png) |

### Broadcast Spectate TV Director
- **67 Curated FIA Broadcast Camera Rigs**: Hand-placed across all 4 circuits (**16** Silverstone, **18** Spa, **16** Suzuka including Underpass Portal & Crossover/130R, **17** Monza including Sopraelevata Portal & infield cranes) plus a procedural rig fallback for future circuits.
- **Smart Framing & Occlusion Safety**: Dual-layer analytical + visibility Line-of-Sight occlusion guard with automatic backup cuts, critically damped optical zoom servo, velocity lead-space tracking, and smooth **2-car battle midpoint framing**.
- **Opt-In Auto-Battle Director**: Toggle with **`B`** (or Gamepad **`X`**) in Spectate TV mode to automatically track the hottest wheel-to-wheel battle on circuit with dwell locks and 12 s manual-override protection.

| Broadcast TV Director — Suzuka Crossover & 130R | Autodromo Nazionale Monza — Sopraelevata Viaduct |
| :---: | :---: |
| ![Broadcast TV Director tracking a multi-car pack across the Suzuka 3D Crossover Bridge](Docs/Visuals/tv-director-wave1/06_suzuka_crossover_130r.png) | ![Huracan GT3 passing under the historic Monza Sopraelevata viaduct](Docs/Visuals/monza-wave2a/04_monza_noon_clear_sopraelevata_bridge.png) |

### Scheme A2 Menu, Bilingual UI & Motorsport HUD
- **Scheme A2 Main Menu & Circuit Showcase**: Left-rail navigation with live 3D Vehicle Showroom, 3-mode **Circuit Showcase Cameras** (`Aerial` / `Overview` / `Trackside`) synchronized with a clipped camera-POV 2D minimap frustum, and full **English / 简体中文 (zh-CN)** hot-swappable UI localization across menus, settings, pause, and race results.
- **Read-Only Bindings Reference (`06 BINDINGS`)**: Context-aware Driving and Spectate Xbox gamepad callout schematics plus a zero-scroll Keyboard Matrix mapped 1:1 to live engine handlers.
- **Strictly English-Only Motorsport HUD**: High-contrast opaque charcoal & amber instrument strip featuring 3-zone tire thermals, live ABS/TCS/downshift-blip pedal modulation bars, 2D G-meter, progressive wine-red corner Brake Cue, FIA 5-red-lights start gantry (clean broadcast lights-out fade), English FIA flag alerts & sector yellow bars, always-visible minimap wind compass, left-wing mechanical/aero damage indicator, zero-CJK weather strip & `SLICK`/`WET` compound badge, and the **Bottom HUD Integrated Proximity Radar** (3-way perimeter LED alert rails + flush auto-show `PROX 26M` right micro-dock).

| Scheme A2 Home — Live Showroom & Session Setup | Live Circuit Showcase — 4-Track Selector & POV Map |
| :---: | :---: |
| ![Scheme A2 Main Menu Home screen in English with Dusk Overcast session setup](Docs/UI/tod-weather-menu/02_home_dusk_overcast_en.png) | ![Scheme A2 Circuit Showcase displaying Monza GP with 4-circuit tabs and camera POV minimap](Docs/UI/monza-wave2c/03_circuit_monza_orbit_en.png) |
| **Settings 06 · Bindings (English — Spectate)** | **Settings 06 · Bindings (简体中文 — Driving)** |
| ![Read-only Gamepad Bindings schematic in English for Spectate context](Docs/UI/settings-bindings/02_bindings_gamepad_spectate_en.png) | ![Read-only Gamepad Bindings schematic in Simplified Chinese for Driving context](Docs/UI/settings-bindings/01_bindings_gamepad_driving_zh.png) |

### Rendering, Exhaust Backfire VFX & Performance (Performance 1.3)
- **Audio-Synced GT3 Exhaust Backfire**: Pooled zero-allocation combustion flame lances (50–150 ms blue-white plasma core fading into an amber tail) with dynamic tarmac/diffuser bounce light, exact per-car exhaust tip placement (including Mercedes-AMG bilateral side exits), Monza 6→1 rapid-cascade damping, and strict EV exclusion on SU7 Ultra.
- **Lumen HWRT & Runtime Optimizations**: Filmic ACES lighting, Lumen Hardware Ray Tracing GI/reflections, optional NVIDIA DLSS / Ray Reconstruction / Reflex / Frame Generation, opaque shadow proxies, runtime `r.AnisotropicMaterials` wetness hysteresis gating, 256×256 periodic Voronoi lens and wet-spray LUTs with forward-pack spray quotas, async menu prewarming and texture streaming amortization, mirror & rear-wing endplate geometry across all 6 cars, and tire skidmark/smoke/spray VFX.

| Lamborghini Huracán GT3 — Twin Rear Backfire | Mercedes-AMG GT3 Evo — Side-Exit Backfire |
| :---: | :---: |
| ![Lamborghini Huracan GT3 twin rear exhaust backfire flame and diffuser bounce light](Docs/Visuals/gt3-exhaust-backfire/01_huracan_dusk_overcast_pop.png) | ![Mercedes-AMG GT3 Evo side-exit exhaust backfire flame illuminating the tarmac](Docs/Visuals/gt3-exhaust-backfire/03_amg_gt3_dusk_overcast_pop.png) |

### Real-Time Motorsport Audio DSP (Audio 1.3)
- **Lock-Free 8-Bus Submix & 960 Hz Powertrain Coupling**: Zero-allocation real-time synthesis (`TourSound::FVoice`) combining **156 WAV samples** (`Content/Audio/Samples/`) with a 960 Hz powertrain telemetry bridge across 6 per-vehicle acoustic profiles (NA V10, NA Flat-6, NA Cross-Plane V8, Twin-Turbo I6, Flat-Plane TT V8, and 800V Tri-Motor EV), 4-band stationary physical formants, and a 64-tap cabin/exhaust FIR convolver.
- **Spatial Zones, Rain DSP & Offline Capture**: Dual-Anchor 3D spatial rival pool (4 Hero + 3 Mid-Field voices), 330 km/h resampling anti-aliasing & monotonic Doppler, 4-circuit 1D `FAcousticZone` reflections (underpass bridges, concrete pit walls, barrier canyons, grandstands, and forest corridors), Rain v2.1 rain-bed / cabin-drop / dry-line hiss / puddle-splash DSP, 12 ms symmetric TV camera hard-cut crossfades, per-wheel tire/kerb/gravel/brake/ABS DSP, and deterministic 48 kHz offline WAV capture (`-TourCaptureAudioWav`).

---

## Controls

All bindings below match the live engine input handlers and the in-game **Settings → 06 Bindings** screen:

| Category | Action | Keyboard & Mouse | Xbox / Gamepad |
| --- | --- | --- | --- |
| **Driving** | Throttle / Brake (Reverse from stop) | `W` / `S` | `RT` / `LT` |
| | Steer Left / Right | `A` / `D` | Left Stick (`LS`) |
| | Shift Up / Down *(GT3 6-spd sequential)* | `Left Shift` / `Left Ctrl` | `RB` / `LB` |
| | Recover to Track *(off-track, flipped, or stuck)* | `R` or `Y` | `Y` |
| | Toggle Corner Brake Cue HUD *(Driving)* | `B` | — |
| **Camera** | Cycle Camera *(Close · Far · Hood · TV in Spectate)* | `V` | `View` |
| | Free Look Orbit *(spring recenter on release)* | Hold `RMB` + Drag | Right Stick (`RS`) |
| | Rear Glance / Side Glance | Hold `C` / Hold `Q` or `E` | Hold `R3` |
| | Toggle Car Inspect Mode *(Arrows orbit · PgUp/PgDn zoom)* | `I` | `B` |
| **Spectate** | Previous / Next Focus Car *(or click Standings)* | `[` / `]` or `Tab` | `LB` / `RB` |
| | Jump Directly to Car Slot | `1` – `9` | — |
| | Force Next TV Camera Rig *(TV Broadcast active)* | `C` | `R3` |
| | Toggle Auto-Battle Director *(TV Broadcast active)* | `B` | `X` |
| | Skip Finish / Open Race Results | `Enter` or `Space` | `A` |
| **System** | Pause Menu / Back | `Esc` | `Menu` / `B` |
| | Open / Close Settings | `F1` | — *(via Menu/Pause)* |
| | Quick Return to Main Menu | `M` | — |
| | Cycle Perf Overlay *(Off · Compact · Detailed)* | `F3` | — |
| | Physics Debug Overlay / Compact Toggle | `F6` / `F7` (`Shift+F6`) | — |

---

## Documentation

- **[Developer Guide](Docs/DEVELOPMENT.md)** — Building (`Build.cmd`), `TOUR_NO_DLSS=1`, tiered test gates (`CheckFast.cmd`, `Check.cmd`), CLI launch flags, GPU lock & showcase automation (`Tools/WithGpuLock.ps1`, `Tools/PublishBuildShowcaseLap.ps1`), repository architecture, and troubleshooting.
- **[Model & Asset Credits](CREDITS.md)** — Vehicle and venue 3D asset attributions and licenses.
- **[Main Menu Architecture](Docs/MainMenu.md)** · **[Settings Reference](Docs/Settings.md)** · **[HUD Specification](Docs/HUD/HUD-FullOverhaul-Spec.md)**
- **[Physics Program Plan](Docs/PhysicsProgram/ProgramPlan.md)** · **[AI 3.0+ Racecraft RFC](Docs/AI/RFC-AI-3.0-Racecraft.md)** · **[Vehicle Audio Notes](Docs/VehicleAudio.md)** · **[DLSS 4 Integration](Docs/Performance/DLSS4.md)**
