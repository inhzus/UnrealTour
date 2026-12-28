# UnrealTour Developer Guide

Technical reference for building, testing, automating, and extending **UnrealTour** (Unreal Engine 5.9, Windows). For the player-facing overview, circuits, vehicles, and controls, see [README.md](../README.md).

---

## 1. Prerequisites & Environment Setup

- **OS**: Windows 10 / 11 (x64)
- **Engine**: Unreal Engine 5.9 (defaults to `C:\Program Files\Epic Games\UE_5.9`; set `UE_ROOT` for a custom installation)
- **Compiler**: Visual Studio 2022 with C++ desktop development tools
- **Assets**: Git LFS for processed vehicle meshes, materials, and venue assets (`git lfs pull` after a fresh clone). Gameplay requires no source archives, Blender installation, or pre-existing `Saved/` files.
- **Python Tooling**: Python `3.14.3` managed via [mise](https://mise.jdx.dev/) (pinned in `.mise.toml`, packages `numpy`, `scipy`, and `pillow` pinned in `Tools/requirements.txt`):

```powershell
mise trust
mise install
mise run python:deps
mise exec -- python Tools/PhysicsBench.py --help
```

Asset-generation scripts under `Tools/Vehicle/` and `Tools/Track/` that import `bpy`/`mathutils` run via Blender's bundled Python (`blender --background --python ...`).

> Close any running `UnrealTour` standalone game or Unreal Editor process before rebuilding so `UnrealEditor-UnrealTour.dll` is not locked.

---

## 2. Building (`Build.cmd`)

`Build.cmd` compiles the `UnrealTourEditor Win64 Development` target through Unreal Build Tool (UBT) with cross-worktree build locking (`Tools/WithBuildLock.ps1`), CPU throttling, UE 5.9 UBA Cache acceleration (`Tools/BuildWithUbaCache.ps1` + `Tools/EnsureUbaCacheService.ps1`), shared DDC setup, and automatic DLSS plugin management.

### Common Commands

```powershell
# Default build (canonical repo enables DLSS if available; git worktrees default TOUR_NO_DLSS=1)
.\Build.cmd

# Explicit no-DLSS build (fast worktree/CI iteration)
.\Build.cmd -NoDLSS
# or via environment variable:
$env:TOUR_NO_DLSS = "1"; .\Build.cmd

# Explicit DLSS 4.5 build (ensures Plugins/DLSS & Streamline* via Tools/InstallDLSS.ps1)
.\Build.cmd -WithDLSS

# One-click fallback: bypass UBA Cache + junction and use plain UBA Local Executor
.\Build.cmd -NoUbaCache
# or via environment variable:
$env:TOUR_NO_UBA_CACHE = "1"; .\Build.cmd

# Inspect or stop the local persistent UBA Cache Service
.\Tools\EnsureUbaCacheService.ps1 -Status
.\Tools\EnsureUbaCacheService.ps1 -Stop

# Preview resolved UBT command, lock settings, UBA Cache, and DLSS policy without compiling
.\Build.cmd -DryRun

# Override parallel compile actions
.\Build.cmd -MaxParallelActions=6
```

### Cross-Worktree UBA Cache & SharedPCH Acceleration

To eliminate redundant ~100–130 s full module rebuilds and ~70 s / 2.6 GB cold Engine SharedPCH builds across Orca worktrees, `Build.cmd` runs UE 5.9's native **Unreal Build Accelerator (UBA) Cache** inside `Global\UnrealTourBuildLock`:

1. **Unlicensed XGE Disabled**: Both `-NoXGE` and `%APPDATA%\Unreal Engine\UnrealBuildTool\BuildConfiguration.xml` (`<bAllowXGE>false</bAllowXGE>`) ensure UBT uses `UBAExecutor` and strictly honors `-MaxParallelActions=4` + `BelowNormal` CPU priority.
2. **Persistent Local `UbaCacheService.exe`**: Auto-started silently in the background on demand by `Tools/EnsureUbaCacheService.ps1` (listening on `127.0.0.1:1349`, HTTP status on `1350`, bounded to `20 GB` / 7-day expiration under `%LOCALAPPDATA%\UnrealTour\UbaCache`). `<CacheLinkActions>false</CacheLinkActions>` skips uploading ~148 MB DLL+PDB pairs on small edits so single-file incremental builds stay fast (~5–7 s).
3. **Lock-Scoped Fixed Junction + Engine SharedPCH Hardlink**: For non-canonical feature worktrees, `Tools/BuildWithUbaCache.ps1` binds a temporary fixed NTFS junction (`%LOCALAPPDATA%\UnrealTour\BuildRoot\UnrealTour`) while holding `Global\UnrealTourBuildLock`, hardlinks the version-keyed Engine SharedPCH template (`%LOCALAPPDATA%\UnrealTour\SharedPCH\<UE-CL-MSVC-DLSS>\`, falling back gracefully if cross-volume), and **always removes the temporary junction in a guaranteed `try/finally` block**.
4. **Canonical Safe Guard**: The canonical repository (`C:\Users\suun\code\UnrealTour`) defaults to native-path mode (UBA Cache on `127.0.0.1:1349` + XGE disabled, without the temporary junction) to preserve native Visual Studio PDB source paths and canonical DLSS intermediates. Override explicitly with `-WithUbaJunction` / `TOUR_UBA_JUNCTION=1` or `-NoUbaJunction` / `TOUR_UBA_JUNCTION=0`.
5. **One-Click Fallback Switch**: Set `TOUR_NO_UBA_CACHE=1` or pass `-NoUbaCache` to immediately bypass UBA Cache, the fixed junction, and SharedPCH hardlinking and revert to plain UBA Local Executor (`-NoXGE -nocache`) with zero code edits. If `UbaCacheService.exe` is unavailable, `Build.cmd` also degrades automatically to plain UBA Local Executor without blocking the build.

### Build Environment Variables

| Variable | Default | Description |
| --- | --- | --- |
| `UE_ROOT` | `C:\Program Files\Epic Games\UE_5.9` | Unreal Engine 5.9 installation directory. |
| `UE-SharedDataCachePath` | `%LOCALAPPDATA%\UnrealTour\SharedDDC` | Shared Derived Data Cache directory across worktrees. |
| `TOUR_NO_DLSS` | `0` (canonical) / `1` (worktree) | Set `1` to disable NVIDIA DLSS / Streamline plugin ensure & cache steps. |
| `TOUR_WITH_DLSS` | `0` | Set `1` to force DLSS plugin compilation in a non-canonical worktree. |
| `TOUR_BUILD_MAX_ACTIONS` | `4` | Default UBT `-MaxParallelActions` cap (`0` disables the cap). |
| `TOUR_BUILD_PRIORITY` | `BelowNormal` | Process priority passed to `Tools/WithBuildLock.ps1` (e.g. `Normal`, `BelowNormal`). |
| `TOUR_NO_BUILD_LOCK` | `0` | Set `1` to bypass the global cross-worktree build mutex (also disables shared fixed junction). |
| `TOUR_NO_UBA_CACHE` | `0` | One-click fallback switch: set `1` (or pass `-NoUbaCache`) to bypass UBA Cache, fixed junction, and SharedPCH hardlink. |
| `TOUR_UBA_JUNCTION` | `1` (worktree) / `0` (canonical) | Override lock-scoped fixed junction mode (`1` = force on, `0` = native path). |
| `TOUR_NO_SHARED_PCH` | `0` | Set `1` to skip Engine SharedPCH hardlinking while keeping UBA Cache enabled. |
| `TOUR_UBA_CACHE_DIR` | `%LOCALAPPDATA%\UnrealTour\UbaCache` | Local cache storage directory for `UbaCacheService.exe`. |
| `TOUR_UBA_CACHE_CAPACITY_GB` | `20` | Disk capacity cap (GB) for `UbaCacheService.exe`. |

---

## 3. Testing & Verification Gates

UnrealTour uses a **two-tier testing policy**: fast domain-scoped iteration via `CheckFast.cmd`, and a strict full merge gate via `Check.cmd`.

### Fast Iteration Gate (`CheckFast.cmd`)

Runs targeted Automation tests in a single headless `UnrealEditor-Cmd.exe` boot (~20–45 s on a fresh binary), optionally followed by smoke or lap verification:

```powershell
# Domain-scoped unit/automation test presets (skip rebuild with -ExistingBuild)
.\CheckFast.cmd -ExistingBuild -Domain=Physics
.\CheckFast.cmd -ExistingBuild -Domain=UI
.\CheckFast.cmd -ExistingBuild -Domain=Audio
.\CheckFast.cmd -ExistingBuild -Domain=Track
.\CheckFast.cmd -ExistingBuild -Domain=AI
.\CheckFast.cmd -ExistingBuild -Domain=Perf

# Run ALL UnrealTour.* automation tests in one UE boot (skips Smoke/Probe/Lap/AI boots)
.\CheckFast.cmd -ExistingBuild -FullAuto

# Custom test prefix + GT3 smoke / 1-lap GT3 AI / GPU lock / circuit selection
.\CheckFast.cmd -ExistingBuild "-Filter=UnrealTour.Drive.GT3" -WithSmoke -WithGpuLock
.\CheckFast.cmd -ExistingBuild -Domain=AI -Track=Monza -WithGT3Lap -WithGpuLock

# Include SU7 smoke + 2-lap SU7 AutoDrive (use when touching shared GT3/SU7 physics)
.\CheckFast.cmd -ExistingBuild -FullAuto -WithSU7

# Print resolved stages without executing
.\CheckFast.cmd -DryRun -FullAuto -WithSmoke
```

| `-Domain` Preset | Automation Test Filter |
| --- | --- |
| `Physics` | `UnrealTour.Drive.` |
| `UI` | `UnrealTour.Menu.+UnrealTour.Settings.` |
| `Audio` | `UnrealTour.Audio.` |
| `Track` | `UnrealTour.Track.` |
| `AI` | `UnrealTour.Drive.Racing+UnrealTour.Drive.MultiCar+UnrealTour.Drive.BrakeCue+UnrealTour.Drive.TrackLimits` |
| `Perf` | `UnrealTour.PerfOverlay.+UnrealTour.Settings.` |

### Mandatory Merge Gate (`Check.cmd`)

Always run full unmodified `Check.cmd` before merging changes to `main`:

```powershell
# Full build + all discovered UnrealTour.* automation tests + Smoke + Probe + LapTest + 2-lap AutoDrive
.\Check.cmd

# Reuse an up-to-date binary or test a specific circuit (Silverstone|Spa|Suzuka|Monza)
.\Check.cmd -ExistingBuild
.\Check.cmd -ExistingBuild -Track=Spa
.\Check.cmd -ExistingBuild -Track=Suzuka
.\Check.cmd -ExistingBuild -Track=Monza
```

What `Check.cmd` enforces:
1. Runs `Automation RunTests UnrealTour.` headless (`-nullrhi -nosound`) and verifies **100% pass rate** across all discovered tests (`>= 81` discovered tests plus fixed regression baseline paths).
2. Runs headless **Smoke** (`-TourSmoke`, 120 Hz), **Probe** (`-TourProbe`, 120 Hz), **LapTest** (`-TourLapTest`, 120 Hz), and **2-lap AutoDrive** (`-TourAI -TourAILaps=2`, 60 Hz).
3. Writes logs to `Saved/Logs/Automated.log`, `Smoke*.log`, `Probe*.log`, `LapTest*.log`, and `AutoDrive*.log`. Override CPU priority with `TOUR_TEST_PRIORITY` (default `BelowNormal`).

### Fixed-Timestep & Offscreen Input Checks

```powershell
# Fixed-timestep sweep (Probe & LapTest at 60 / 120 / 240 Hz, headless)
.\Measure.cmd

# Offscreen Slate viewport exit, hitbox, manual startup, and camera pointer tests
$ueRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$ue = Join-Path $ueRoot 'Engine\Binaries\Win64\UnrealEditor.exe'
$proj = (Resolve-Path .\UnrealTour.uproject).Path

& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourAI -TourCap=120 -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ExitEsc"
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -TourAI -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ExitButton"
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -ExecCmds="Automation RunTests UnrealTour.AutoDrive.ManualStartup"
& $ue $proj -game -RenderOffscreen -windowed -ResX=1600 -ResY=900 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -ExecCmds="Automation RunTests UnrealTour.Camera.LookInput;Quit" -TestExit="Automation Test Queue Empty"
```

---

## 4. Launchers, CLI Flags & Config Precedence

### Batch Launchers

| Script | Behavior |
| --- | --- |
| `Play.cmd` | Builds if needed and launches fullscreen into the Main Menu (`-TourMenu`). Pass `-TourDirect` to skip the menu and spawn directly on the grid. |
| `Menu.cmd` | Launches fullscreen into the Main Menu (`-TourMenu`). Pass `-TourAI` to enter AutoDrive after starting from the menu. |
| `DriveAI.cmd` | Builds if needed and starts interactive AutoDrive (`-TourAI`). |
| `Preview.cmd` | Windowed `1600x900` dev preview (`Preview.cmd`, `Preview.cmd ai`, `Preview.cmd -Build`, `Preview.cmd -DryRun`). |
| `Run-AutoDrive.cmd` | With no args, calls `DriveAI.cmd`. With any arguments, delegates to `Tools/AutoDrive.ps1` for bounded non-interactive runs. |
| `Progress.cmd` | Local terminal dashboard showing worktree status, latest commit, and build timestamps (`Q` to close). |

### CLI Switches

Command-line flags override saved user selections in `Saved/Config/MainMenu.ini` and `Saved/UserSettings.ini` (factory defaults live in `Config/DefaultMenu.ini`):

| Flag | Values / Example | Description |
| --- | --- | --- |
| `-TourCar=` / `-TourVehicle=` | `GT3`, `Porsche992GT3R`, `MercedesAmgGT3Evo`, `BmwM4GT3`, `McLaren720SGT3`, `SU7` | Select player/focus vehicle (also accepts aliases like `huracan`, `992`, `amg`, `m4`, `720s`). |
| `-TourPaint=` | e.g. `iron-dames-83`, `rexy-80`, `papaya-spark` | Select livery/paint ID for the active vehicle. |
| `-TourTrack=` | `Silverstone`, `Spa`, `Suzuka`, `Monza` (or slug IDs) | Select active FIA circuit. |
| `-TourRaceMode=` | `race`, `qualifying`, `spectate` | Select session mode. |
| `-TourAICount=` | `0..8` *(mode-dependent)* | Override AI opponent count. |
| `-TourLaps=` | `1..99` | Override race lap count. |
| `-TourTimeOfDay=` | `auto`, `morning`, `noon`, `dusk` | Select time-of-day recipe (`-TourMockLocalHour=0..23` mocks OS hour for `auto`). |
| `-TourWeather=` | `clear`, `cloudy`, `overcast`, `light-rain`, `heavy-rain`, `dry-to-rain`, `rain-to-dry`, `dynamic` | Select weather preset. |
| `-TourMapView=` | `orbit`, `topdown`, `cinematic` | Select Circuit Showcase camera view. |
| `-TourDirect` | *(flag)* | Bypass Main Menu when using `Play.cmd`. |
| `-TourAI` / `-TourAILaps=N` | `-TourAI`, `-TourAILaps=2`, `-TourCap=120` | Interactive or bounded AI driving with optional speed cap (km/h). |
| `-TourTvAutoBattle` / `-TourNoTvCam` | *(flags)* | Enable Spectate Auto-Battle Director at start, or disable Broadcast TV camera. |
| `-NoTourAudio` | *(flag)* | Disable vehicle audio engine. |
| `-TourCaptureMovieDir=<dir>` | directory path | Capture full Slate-composited HUD + viewport frames offscreen. |
| `-TourCaptureAudioWav=<path>` | `.wav` path | Synthesize frame-synchronized 48 kHz stereo PCM WAV via `TourSound::FOfflineWavCapturer`. |
| `-TourStraight` | *(flag)* | Spawn on the level 10 km straight test strip. |
| `-TourDisplayInfo` | *(flag)* | Log settled primary scene/output resolutions (`TOUR PIXELS`) to `Saved/Logs/UnrealTour.log`. |
| `-TourMenuCapture` / `-TourMenuBench=N` | *(flags)* | Capture Main Menu screenshots to `Saved/MainMenu/` or benchmark menu frame times. |

### Runtime Console & Render Scale

```powershell
# Render at 125% screen percentage, or launch in a lighter 1600x900 window
.\Play.cmd '-ExecCmds="r.ScreenPercentage 125"'
.\Play.cmd -windowed -ResX=1600 -ResY=900
```

Audio bus gain CVars (accept `0..1`, default `1`): `tour.Audio.Master`, `tour.Audio.Engine`, `tour.Audio.Tires`, `tour.Audio.Wind`.

Manual circuit drives also log 10 Hz state and normalized control telemetry to `Saved/Manual/drive.csv` (rotating at ~4 MiB into `previous.csv`).

---

## 5. Automation, GPU Lock & Showcase Pipeline

### GPU Lock Wrapper (`Tools/WithGpuLock.ps1`)

Serializes concurrent GPU benchmarks, visual captures, and rendered smoke tests across worktrees using a named Windows OS mutex (`Global\UnrealTourGpuBench`) with abandoned-mutex recovery and exact child exit-code propagation:

```powershell
.\Tools\WithGpuLock.ps1 -- cmd /c "CheckFast.cmd -ExistingBuild -WithSmoke"
.\Tools\WithGpuLock.ps1 -TimeoutMinutes 20 -- UnrealEditor-Cmd.exe UnrealTour.uproject -game -TourSmoke
.\Tools\WithGpuLock.ps1 -SelfTest
```

### Bounded AutoDrive CLI (`Run-AutoDrive.cmd` / `Tools/AutoDrive.ps1`)

Non-interactive AutoDrive runner (offscreen `-RenderOffscreen` or headless `-nullrhi`). Requires a fresh output directory (auto-created under `Saved\AutoDrive\<timestamp>` when `-Output` is omitted) and writes `summary.json`, `telemetry.csv`, `game.log`, `build.log`, and `station-XXXXm.png` shots. Exit codes: `0` (`passed`), `1` (`failed`), `124` (`timeout`).

```powershell
# Headless 2-lap baseline
.\Run-AutoDrive.cmd -Laps 2 -Hz 60 -Headless -ExistingBuild

# GT3 rendered 1-lap run with station captures
.\Run-AutoDrive.cmd -Car GT3 -Laps 1 -Hz 60 -Shots 150,800,1800,2500 -ExistingBuild
```

### Post-Build Showcase Lap Publisher (`Tools/PublishBuildShowcaseLap.ps1`)

Captures an offscreen 4K UHD (`3840x2160 @ 30fps`) 1-lap, 8-car pure-GT3 High-difficulty Spectate race at Epic quality under `Tools/WithGpuLock.ps1`:
- Uniformly picks from the 5 combustion GT3 models (zero EVs by default), Close Chase rear camera (`-Camera Close` by default; explicit `-Camera` overrides supported), P3/P4 focus slot surrounded by all 5 GT3 manufacturers, and any registered circuit; supports optional `-Weather` overrides (`clear` default; also accepts `cloudy`, `overcast`, `light-rain`, `heavy-rain`, `dry-to-rain`, `rain-to-dry`, `dynamic`).
- Captures full composited HUD + bottom proximity radar (`-TourCaptureMovieDir`) alongside frame-synchronized 48 kHz stereo PCM audio (`-TourCaptureAudioWav`).
- Muxes to a 4K UHD (`3840x2160 @ 30fps`) H.264 (`High@L5.1`, `yuv420p`, CRF 20) + 192 kbps AAC faststart MP4 via `ffmpeg`, verifies A/V stream integrity, loudness, and sync delta, and publishes by default to Google Drive (`G:\我的云端硬盘\Video\UnrealTour\`) with DriveFS upload verification and latest-1 retention (or local-only via `-SkipUpload`).

```powershell
# Dry-run 4K showcase configuration verification (default clear weather)
.\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot "$PWD" -Car Porsche992GT3R -Track Suzuka -Camera Close -GridPos 3 -DryRun

# Dry-run 4K showcase with rain-to-dry weather override
.\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot "$PWD" -Weather rain-to-dry -DryRun

# Local-only offscreen 4K capture without cloud upload
.\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot "$PWD" -Track Monza -SkipUpload -SaveMp4CopyPath "Saved\Showcase\monza_lap.mp4"
```

---

## 6. Repository Structure

```text
UnrealTour/
├── Build.cmd / Check.cmd / CheckFast.cmd / Measure.cmd   # Build & verification gates
├── Play.cmd / Menu.cmd / DriveAI.cmd / Preview.cmd       # Interactive launchers
├── Run-AutoDrive.cmd / Progress.cmd                      # CLI AutoDrive & status dashboard
├── Config/                                               # Engine & DefaultMenu.ini configs
├── Content/                                              # LFS-tracked vehicle, track & audio assets
├── Source/UnrealTour/
│   ├── AI/             # AI 4.3 spatial field, Frenet lattice, maneuver engine, tactical planner, DNA profiles
│   ├── Audio/          # 8-bus lock-free DSP (TourSound, TourAudioPowertrain/Rivals/Spatial/TiresBrakes/Voices)
│   ├── Camera/         # Chase/hood camera, FIA Broadcast TV Director & curated 4-track rig database
│   ├── HUD/            # Slate HUD, instruments, minimap, proximity radar, start lights, pause & race results
│   ├── Input/          # FFB channel & wheel device pipeline
│   ├── Menu/           # Scheme A2 menu model/stage/UI, circuit diagram, localization (EN/zh-CN), bindings data
│   ├── Mode/           # Split ATourDriver modules (Drive, Race, Camera, Audio, Menu, Settings, Capture, Prewarmer)
│   ├── Rendering/      # LookDev, 3x3 atmosphere recipes, DLSS/upscaling, exhaust backfire VFX, tire VFX, PerfOverlay
│   ├── Track/          # Track registry, 3D circuit surveys & builders (Silverstone, Spa, Suzuka, Monza), Nanite cookers
│   ├── Vehicle/        # Vehicle registry, body actor, suspension, 6-car geometry/livery specs
│   │   └── Physics/    # 960 Hz TourPhysicsCore, Pacejka MF6.2 tires, brakes, aero, assists, drivetrain, collisions
│   └── Tour*.h/.cpp    # Top-level game mode, display host, race session/rules, settings, atmosphere types
├── Tools/              # Python analysis/benchmarks, Blender asset pipelines, AutoDrive, GPU/build lock & showcase scripts
└── Docs/               # Design RFCs, physics program evidence, visual/audio reports & specifications
```

---

## 7. Documentation Index

| Area | Documents |
| --- | --- |
| **Architecture & Infra** | [TourMode Architecture](Infra/TourMode-Architecture.md) · [Hotspot Split](Infra/HotspotSplit-Architecture.md) · [Workflow Tooling](Infra/WorkflowTooling.md) · [Multi-Track & Spa RFC](Infra/RFC-MultiTrack-And-Spa.md) · [Standing Start RFC](Infra/RFC-StandingStart-FiveRedLights.md) |
| **Physics & Tires** | [Physics Program Plan](PhysicsProgram/ProgramPlan.md) · [Physics Overhaul Results](PhysicsOverhaulResults.md) · [Drivetrain & Aero Model](DrivetrainAeroModel.md) · [Tire Braking Model](TireBrakingModel.md) · [Contact & Cornering](ContactAndCornering.md) · [Ultra Runtime](UltraRuntime.md) |
| **AI Racecraft** | [AI 3.0+ Racecraft RFC](AI/RFC-AI-3.0-Racecraft.md) · [AI 2.0 Diagnosis](AI/AI-2.0-Diagnosis-And-Architecture.md) · [Racing AI Design](AI/RacingAI-Design.md) |
| **Vehicles** | [Huracán GT3 Spec](GT3Vehicle/Vehicle.md) · [Porsche 911 GT3 R Spec](Vehicles/Porsche992GT3R/Model-Spec.md) · [Mercedes-AMG GT3 Evo Spec](Vehicles/MercedesAmgGT3Evo/Model-Spec.md) · [BMW M4 GT3 Spec](Vehicles/BmwM4GT3/Model-Spec.md) · [McLaren 720S GT3 Spec](Vehicles/McLaren720SGT3/Model-Spec.md) · [Model Credits](../CREDITS.md) |
| **UI, Menu & HUD** | [Main Menu](MainMenu.md) · [Menu Redesign](UI/MainMenuRedesign.md) · [Settings](Settings.md) · [HUD Full Overhaul Spec](HUD/HUD-FullOverhaul-Spec.md) · [Perf Overlay RFC](Infra/RFC-PerfOverlayHUD.md) |
| **Rendering & Perf** | [DLSS 4 Integration](Performance/DLSS4.md) · [Performance Report](Performance/PerformanceReport.md) · [Render Quality Report](Rendering/RenderQualityReport.md) |
| **Audio** | [Vehicle Audio Notes](VehicleAudio.md) · [Audio Refinement Report](AudioEvidence/Report.md) |

---

## 8. Troubleshooting

- **Unreal Engine 5.9 not found**: Set `UE_ROOT` to your UE 5.9 installation directory (the folder containing `Engine\Binaries\Win64\UnrealEditor.exe`) and rerun.
- **Build failed or DLL locked**: Close any running `UnrealTour` window or Unreal Editor instance before running `Build.cmd`. Pass `-ExistingBuild` to test scripts when C++ sources have not changed.
- **`Choose a new output directory. Already exists at ...` (exit code `1`)**: Pass a non-existent `-Output` path or omit `-Output` so `Tools/AutoDrive.ps1` generates a fresh timestamped folder under `Saved\AutoDrive\`.
- **`Screenshots require rendering. Omit -Headless.` (exit code `1`)**: `-Shots` requires `-RenderOffscreen`; remove `-Headless` to capture PNGs, or omit `-Shots` for headless runs.
- **Timeout (exit code `124`)**: Increase `-TimeoutSeconds`, reduce `-Laps`, use `-Headless` when screenshots are not needed, or lower `-Hz`. First-time shader compilation can also extend startup duration.
- **Benign port `8000` `HttpListener` errors in logs**: Occurs when another Unreal Editor or local service holds port `8000`; does not affect gameplay, AutoDrive, or test outcomes.
- **Opening `UnrealTour.uproject` directly in Unreal Editor**: The car and circuit spawn at runtime, so press **Play**. AutoDrive flags (`-TourAI`, `-TourAILaps=N`) activate only in standalone `-game` sessions, not Editor PIE.
