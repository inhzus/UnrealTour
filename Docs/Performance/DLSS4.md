# DLSS 4.5 on the RTX 5070 Ti

## Compatibility and installation

[NVIDIA's engine support page](https://developer.nvidia.com/rtx/dlss) lists UE 5.8 as the latest regular plugin and UE 5.9 **Preview 2 only** as experimental. NVIDIA advises against shipping the beta. Keep native TSR as the default. Use the plugin in a development checkout only.

The [public 8.9.1 archive](https://developer.nvidia.com/downloads/assets/gameworks/downloads/secure/dlss/ue-dlss-5.9/8.9.1/2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip) downloaded without authentication. It contains NGX 310.9.16 and Streamline 2.14.16. Its editor binaries target CL 60738873. The local UE 5.9.0 editor uses CL 61469031. The installer checks SHA-256, extracts DLSS, StreamlineCore, StreamlineNGXCommon, StreamlineDLSSG and StreamlineReflex, and omits prebuilt editor modules and Intermediate files. Build locally. Do not change module build IDs. No separate SDK installation is needed.

## Automatic zero-touch provisioning

Users never need to run a setup script manually. `Build.cmd` (called by `Play.cmd`, `DriveAI.cmd`, and `Check.cmd`) automatically invokes `Tools\InstallDLSS.ps1 -Ensure` whenever any of the 5 NVIDIA plugin descriptors is absent:

- Checks for an NVIDIA GPU and reuses a machine-local verified cache at `%LOCALAPPDATA%\UnrealTour\Cache\2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip` (downloading once with SHA-256 verification if uncached).
- Extracts the five plugin directories into local `Plugins/` (which stays outside Git via `.gitignore`) so every checkout on the machine builds with DLSS 4.5 ready out of the box.
- Gracefully falls back to native TSR (`TOUR_WITH_NVIDIA=0`) without failing the build if `TOUR_NO_DLSS=1`, no NVIDIA GPU is detected, or the machine is offline without a cached archive.

`Play.cmd` is the single clean user entry point: it launches directly into the Main Menu (`-TourMenu`) so users choose vehicle, track, race mode / AI count, and DLSS / Reflex / RR / Frame Generation in-game without CLI flags (pass `-TourDirect` for a quick dev grid start).

## Persistent Settings & C++ UI Contract (for `ui` / Item 90)

Upscaling settings are first-class fields on `TourSettings::FTourSettings`, persisted under `[Upscaling]` in `Saved/UserSettings.ini` and applied live at runtime in `ATourDriver::ApplyRuntimeSettings()`. Existing CLI flags (`-TourUpscaler`, `-TourRR`, `-TourReflex`, `-TourFG`) remain intact strictly as automated test/dev backdoor overrides (`DefaultGame.ini` < `Saved/UserSettings.ini` < CLI).

| `ESettingId` | `FTourSettings` field | `UserSettings.ini` (`[Upscaling]`) | CLI backdoor override | Values |
|---|---|---|---|---|
| `Upscaler` | `EUpscaler Upscaler` | `Mode` | `-TourUpscaler=` | `Native` (`native`), `TsrQuality` (`tsr_quality`, 75%), `TsrBalanced` (`tsr_balanced`, 67%), `DlssQuality` (`dlss_quality`), `DlssBalanced` (`dlss_balanced`), `DlssPerformance` (`dlss_performance`) |
| `Reflex` | `bool bReflex` | `Reflex` | `-TourReflex=` | `0` / `1` (auto-enabled when FG > 0; disabling clears FG to `0`) |
| `RayReconstruction` | `bool bRayReconstruction` | `RayReconstruction` | `-TourRR=` | `0` / `1` (requires active DLSS mode and hardware ray tracing) |
| `FrameGeneration` | `int32 FrameGeneration` | `FrameGeneration` | `-TourFG=` | `0` (Off), `2` (2x), `3` (3x), `4` (4x); requires Reflex and real-time window present |

**Capability & runtime status API (`Source/UnrealTour/TourSettings.h`, `TourLookDev.h`)**:

- `TourSettings::QueryUpscalingCapabilities()` returns `FUpscalingCapabilities` (`bNvidiaPluginsCompiled`, `bDlssAvailable`, `bDlssQualitySupported` / `Balanced` / `Performance`, `bRayReconstructionAvailable`, `bReflexAvailable`, `bFrameGenerationAvailable`, `bFg2xSupported` / `3x` / `4x`, `bRealTimePresent`, plus human-readable `*UnavailableReason` strings).
- Convenience queries: `IsDLSSAvailable(&Reason)`, `IsRRAvailable(&Reason)`, `IsReflexAvailable(&Reason)`, `IsFGAvailable(&Reason)`, `IsUpscalerModeAvailable(Mode, &Reason)`, `IsFGMultiplierAvailable(Mult, &Reason)`.
- UI row gating helper: `IsSettingAvailable(ESettingId, Draft, [Caps,] &Reason)` (flags `RayReconstruction` unavailable when `Draft.Upscaler` is TSR, and propagates hardware/plugin unavailability reasons).
- Runtime apply result: `ATourDriver::LastUpscalingApply` (`FUpscalingApplyResult` returned by `FTourLookDev::ApplyUpscaling(Options, bRuntimeSwitch)`) reports `AppliedMode`, `AppliedScreenPercentage`, `bDlssActive`, `bRayReconstructionActive`, `bReflexActive`, `AppliedFrameGeneration`, `bRequiresRestart` (`false` — all four switch live), and `StatusMessage`.

Use `-TourUpscaler=DLSSQuality -TourReflex=1` for SR transformer preset M. Add `-TourRR=1` for NVIDIA's RR denoiser and `-TourFG=2` for 2×. RR uses its own model selection. The plugin manages Lumen reflection reconstruction and denoiser CVars. Missing DLSS support falls back to native TSR. Offscreen rendering lacks Reflex markers. Fixed-time benchmarks skip the max tick rate handler that runs Reflex, causing Streamline's eFailReflexNotDetectedAtRuntime assertion after about 200 frames. The integration keeps Reflex and FG off in those modes. Runtime checks remain enabled.

## Measurement

Windows DX12 SM6, Ryzen 7 9700X, RTX 5070 Ti, driver 616.92. GT3 at 3840×2160 Epic. The historical 13d1a74 measurement used offscreen fixed-time simulation. The real-time matrix uses a real window and real time with Reflex enabled for comparability with FG. Each CSV uses frames 101–380. Rendered FPS is 1000 divided by mean FrameTime. Low FPS uses the 99th percentile frame time. The presentation count comes from ten Streamline samples per run. An estimated output rate uses that count times rendered FPS. This cannot measure display refresh, input latency or frame pacing. Other Unreal sessions shared this PC, so treat single-run differences with caution.

```powershell
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe' "$PWD\UnrealTour.uproject" -game -windowed -ResX=3840 -ResY=2160 -ForceRes -unattended -nosound -nosplash -nop4 -NoLiveCoding -csvcaptureframes=380 -csvGpuStats '-ExecCmds=Scalability 3' -TourCar=GT3 -TourAI -TourMeasure -TourScaleShot -TourUpscaler=DLSSQuality -TourRR=1 -TourReflex=1 -TourFG=2
```

Use the log's `TOUR upscaler`, `TOUR PIXELS`, NGX feature creation and `TOUR Streamline presented` records to verify the actual path. The optional screenshot fires at frame 80 before timing. For aligned captures use `-benchmark -UseFixedTimeStep -FPS=60` with FG off.

### Fixed-step runs

Use this series for the closest comparison with the previous GT3 result. All new captures use a 4K window, fixed 60 Hz simulation and the same camera frame. Reflex and FG are off.

| GT3 mode | Rendered FPS | 1% low | GPU ms | Upscaler ms |
|---|---:|---:|---:|---:|
| Native TSR at 13d1a74, historical offscreen | 65.47 | 55.79 | 14.50 | 1.74 |
| Native TSR with plugins installed | 66.01 | 60.34 | 13.99 | 1.59 |
| DLSS Quality | 80.88 | 70.72 | 11.31 | 3.05 |
| DLSS Balanced | 90.69 | 78.99 | 10.00 | 2.53 |
| Quality + RR | 66.35 | 59.85 | 14.01 | 5.93 |
| Balanced + RR | 76.54 | 68.40 | 12.02 | 4.76 |

Quality delivered 22.5% more rendered frames than the new native run. Balanced gained 37.4%. The RR pass cost most of the Quality gain. For testing on this GPU, start with Quality and Reflex. Keep RR and FG opt-in.

[Compare the full frame and 1:1 crops](dlss4-before-after.jpg). The GT3 roofline, vents and wing remain distinct. The fine grandstand railings appear more continuous in the DLSS captures. The RR capture shows a brighter thin highlight down the rear glass. These stills cannot establish zero ghosting or validate generated frames.

### Real-time runs

| GT3 mode | Rendered FPS | 1% low | GPU ms | Upscaler ms | Presents per render | Estimated output FPS |
|---|---:|---:|---:|---:|---:|---:|
| Native TSR | 63.95 | 59.43 | 14.40 | 1.74 | 1 | 63.95 |
| DLSS Quality | 75.75 | 59.58 | 11.61 | 3.11 | 1 | 75.75 |
| DLSS Balanced | 75.48 | 22.58 | 10.23 | 2.59 | 1 | 75.48 |
| Quality + RR | 43.86 | 32.73 | 19.46 | 8.61 | 1 | 43.86 |
| Balanced + RR | 39.38 | 18.28 | 20.13 | 8.09 | 1 | 39.38 |
| Quality + RR + 2× | 54.90 | 50.34 | 14.50 | 6.02 | 2 | 109.80 |
| Quality + RR + 3× | 40.20 | 38.05 | 17.21 | 7.25 | 3 | 120.60 |
| Quality + RR + 4× | 31.12 | 29.07 | 18.23 | 7.72 | 4 | 124.48 |

Balanced overlapped menu automation, Quality + RR overlapped compilation and Balanced + RR overlapped UI automation. These runs verify mode selection and frame presentation. Their lows and relative costs need an isolated repeat. FG estimates include synthetic frames. The GT3 simulation runs at the rendered rate.

### Verification

- Fresh local build from the official archive succeeded on CL 61469031 with all five NVIDIA modules and no plugin source edits. A second clean project build succeeded with no NVIDIA plugins. Non-NVIDIA hardware was unavailable for a runtime check.
- Build.cmd and Check.cmd passed, with 68 automation successes, SU7 smoke, probe, lap and two-lap AI. Separate GT3 smoke, UnrealTour.Menu.Flow and UnrealTour.Settings.UI passed. Concurrent editor processes logged a local MCP port conflict. No requested test failed.
- Fixed-step regression requested 2× with RR and finished 400 frames with Reflex and FG both off. Real-time runs reported 2, 3 and 4 presents respectively, in all ten samples for each mode.

## Review notes

- **UI / Item 90** can use `TourSettings::FUpscaling` and the startup keys. Keep FG controls capability-aware, show its Reflex dependency, and require a restart for changes. No menu layout, settings registry, input mapping or HUD changes.
- **Visuals / Item 88** can compare GT3 paint, glass and fence detail with RR both ways. Verify motion through sunlight transitions and fast disocclusion before enabling RR by default. No lighting, exposure, material or post-process art values changed.
