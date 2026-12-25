# Gameplay shimmer on Hamilton Straight

The reproducible issue was fine, high-contrast detail changing at rest, especially grandstand supports and pit fencing. In UE 5.9, TSR used 16 samples with a 175% Epic history at native output. Raising only `r.TSR.History.SampleCount` to 32 in [DefaultEngine.ini](../../Config/DefaultEngine.ini) halved the frequency of large changes on the grandstand. Live Lumen hit lighting, cloud shadows, glass, motion vectors, native resolution and all display controls remain in place.

## Evidence

RTX 5070 Ti, DX12, Epic, 1600×900, fixed 60 Hz simulation. Each value averages 15 absolute differences between successive 8-bit luma images. The stand occupies x 360–649, y 200–299. The moving view includes actual motion and changing reflections, so only the stationary stand gates the test.

| Measurement | SU7 before → after | GT3 before → after |
|---|---:|---:|
| Stationary whole frame | 0.402 → 0.325 | 0.399 → 0.323 |
| Grandstand | 1.776 → 1.151 | 1.817 → 1.171 |
| Stand pixels changing by >10 levels | 2.38% → 1.19% | 2.42% → 1.23% |
| Pit fencing | 0.588 → 0.437 | 0.576 → 0.418 |
| Start line | 1.089 → 1.022 | 0.923 → 0.831 |
| Moving car region | 1.389 → 1.310 | 3.824 → 3.723 |

| View | SU7 | GT3 |
|---|---|---|
| Stationary mean absolute change, amplified 14× and reduced to half size | [Before](su7-before-delta.png) · [After](su7-after-delta.png) | [Before](gt3-before-delta.png) · [After](gt3-after-delta.png) |
| Unedited acceleration frame 360 | [Before](su7-before-drive.png) · [After](su7-after-drive.png) | [Before](gt3-before-drive.png) · [After](gt3-after-drive.png) |

SU7 diagnostic runs without Lumen reflections, diffuse GI or shadows gave whole-frame deltas of 0.411, 0.436 and 0.446 respectively. Raising history resolution alone to 200% gave 0.405. More aggressive rejection and velocity filtering plus lower sharpening reduced shimmer further but softened moving detail. The selected change keeps the original rejection and velocity limits. See the engine's `PostProcess/TemporalSuperResolution.cpp` and [Epic's Lumen performance guide](https://dev.epicgames.com/documentation/unreal-engine/lumen-performance-guide-for-unreal-engine).

## Repeat

Run after building and installing the [Python dependencies](../../README.md#python-tooling-environment). Archive any previous `Saved/Rendering/frame-*.png` files first. Repeat with `-TourCar=GT3`. To reproduce the previous setting use `-ExecCmds="Scalability 3,r.TSR.History.SampleCount 16"`.

~~~powershell
$ue = 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
& $ue "$PWD\UnrealTour.uproject" -game -RenderOffscreen -windowed -ForceRes -ResX=1600 -ResY=900 `
  -unattended -nosound -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 `
  -TourSequence -TourStability -ExecCmds="Scalability 3"
mise exec -- python Tools/RenderStability.py Saved/Rendering --max-stand-delta 1.4 --heatmap Saved/Rendering/delta.png
~~~

The development probe records frames 128–143 at rest, presses W at 160 and records 360–375 at speed. Check the log for the actual sample count, scene size and speeds. The optional 1.4 threshold separates both baseline runs from both fixed runs here. Recalibrate if the camera, track or renderer changes.

## Limits

Some lamp, road-edge and moving detail variation remains. A startup non-Nanite virtual shadow marking queue warning also occurred, without a correlated recurring flash in the bursts. These captures did not reproduce a whole-screen blackout or test physical display tearing, variable refresh, every track sector or every quality tier. A larger history can retain transient highlights longer.

## Validation

Build and Check passed, including 61 editor tests, smoke, probe, lap and two SU7 AI laps. GT3 smoke and two AI laps passed separately. Rendered Play, DriveAI, Menu, Settings.UI and Menu.Flow passed. The optional metric gate failed both original captures and passed both updated captures.

Shared-GPU offscreen FPS with 100 warm-up and 300 timed gameplay frames at Epic, then three-second menu runs.

| View | 900p (menu 1080p) | 4K |
|---|---:|---:|
| SU7 16 samples | 78.47 | 34.13 |
| SU7 32 samples | 76.17 | 31.84 |
| GT3 32 samples | 74.55 | 32.89 |
| Menu 32 samples | 74.87 | 30.68 |

Another application used 24% of the GPU 3D engine during a 4K sample. The observed SU7 differences were −2.9% and −6.7% with variable contention. The historical idle targets remain unverified.
