# DLSS 4.5 on the RTX 5070 Ti

## Compatibility and installation

[NVIDIA's engine support page](https://developer.nvidia.com/rtx/dlss) lists UE 5.8 as the latest regular plugin and UE 5.9 **Preview 2 only** as experimental. NVIDIA advises against shipping the beta. Keep native TSR as the default. Use the plugin in a development checkout only.

The [public 8.9.1 archive](https://developer.nvidia.com/downloads/assets/gameworks/downloads/secure/dlss/ue-dlss-5.9/8.9.1/2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip) downloaded without authentication. It contains NGX 310.9.16 and Streamline 2.14.16. Its editor binaries target CL 60738873. The local UE 5.9.0 editor uses CL 61469031. The installer checks SHA-256, extracts DLSS, StreamlineCore, StreamlineNGXCommon, StreamlineDLSSG and StreamlineReflex, and omits prebuilt editor modules and Intermediate files. Build locally. Do not change module build IDs. No separate SDK installation is needed.

From a fresh checkout with a UE C++ toolchain, run the following in PowerShell.

```powershell
.\Tools\InstallDLSS.ps1
.\Build.cmd
```

Pass `-Archive <zip-path>` to reuse the same official package. This worktree already has the plugins. The installer refuses to overwrite existing plugin directories. The five directories stay outside Git. Skip installation on machines using only TSR. Rebuild after changing the plugin set.

## Startup controls

CLI values override the `[Tour.Upscaling]` section of `Config/DefaultGame.ini`. The defaults leave existing rendering intact.

| INI key | CLI | Values |
|---|---|---|
| Mode | `-TourUpscaler=` | Native, TSRQuality (75%), TSRBalanced (67%), DLSSQuality (66.7%), DLSSBalanced (58%) |
| RayReconstruction | `-TourRR=` | 0 or 1, requires active DLSS and ray tracing |
| Reflex | `-TourReflex=` | 0 or 1 |
| FrameGeneration | `-TourFG=` | 0 (off), 2, 3 or 4. Requires Reflex and a supported presentation mode |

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
