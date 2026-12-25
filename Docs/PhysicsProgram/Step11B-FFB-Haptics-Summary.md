# Step 11B Integration Summary: Gamepad 4-Channel Haptics, 400 Hz DirectInput8 Wheel FFB & Physical Steering Column/EPS

**Branch**: `orca/physics-step11b` (rebased cleanly onto canonical `main` at `53c04f2`, preserving AI 2.0 Phase 2A intact on `orca/physics-ai2-phase2a` at `3549283`)
**Scope**: Full integration of `physics-1` (`52ffcf0` -> `60fd295`) and `physics-2` (`6b21535` -> `5efdfe7`) plus thin runtime glue routed cleanly into the modular `TourMode` architecture (`TourMode.{h,cpp}`, `Mode/TourModeDrive.cpp`, `Mode/TourModeSettings.cpp`, `Mode/TourModeMenu.cpp`), `TourContactSim`, `TourSettings`, `TourRecording`, `Check.cmd`, and `CheckFast.cmd`.

---

## 1. Integrated Teammate Deliverables (Reviewed & Preserved)

1. **`physics-1` (`a164f1a`, cherry-picked from `52ffcf0`)**
   - `Source/UnrealTour/Input/TourHaptics.{h,cpp}`: Pure SI 4-channel gamepad haptics synthesizer (`LeftLarge` chassis/kerb/impact/engine low-frequency rumble, `RightLarge` longitudinal brake-ABS/rear-traction/shift rumble, `LeftSmall` front-axle understeer slip/scrub buzz, `RightSmall` rear-axle oversteer slip/gravel/curb buzz), with smooth envelope filtering and zero allocations.
   - `Source/UnrealTour/Vehicle/Physics/TourSteering.{h,cpp}` & `TourContact.h`: Physical tie-rod FFB torque using active `TourSuspensionGeometry::MakeGT3()` `TrailM` (`+24.67 mm`) and `ScrubRadiusM` (`-16.44 mm`) for `Fx` brake-pull torque, steering-column inertia/damping ODE, and GT3 electric power steering (`FEpsParams`) running inside the 960 Hz contact substep.
   - `Source/UnrealTour/Vehicle/Physics/TourStep11BTests.cpp`: `UnrealTour.Drive.Step11BHapticsAndSteering` covering all SI haptics channels, `ScrubRadius` pull torque, trail alignment, column ODE stability, and GT3 EPS assist curves.

2. **`physics-2` (`1b079f3`, cherry-picked from `6b21535`)**
   - `Source/UnrealTour/Input/TourFfbChannel.h`: Lock-free 960 Hz -> 400 Hz atomic snapshot/config exchange channel (`FTourFfbSnapshot`, `FTourFfbConfig`, `FTourFfbChannel`) with `<15 ns` publish overhead and zero heap allocations.
   - `Source/UnrealTour/Input/TourWheelDevice.{h,cpp}`: Dedicated 400 Hz Windows DirectInput8 (`dinput8.lib`, `dxguid.lib`) wheel FFB worker thread and wheel/pedal/paddle input poller, remaining completely dormant (`0` background threads) when no FFB wheel is attached or in headless/automation runs.
   - `Source/UnrealTour/Input/TourFfbPipelineTests.cpp`: `UnrealTour.Drive.Step11BFfbPipeline` verifying lock-free snapshot monotonicity, gain/damping/invert/soft-lock shaping, watchdog torque zeroing, and headless zero-thread dormancy.
   - `Source/UnrealTour/UnrealTour.Build.cs`: Resolved cherry-pick merge cleanly with `5939050` so all three Win64 libraries (`dxgi.lib`, `dinput8.lib`, `dxguid.lib`) are linked.
   - **Unity-build hygiene fix**: Added `#ifdef RGB / #undef RGB / #endif` right after `#include "Windows/HideWindowsPlatformTypes.h"` in `Source/UnrealTour/Input/TourWheelDevice.cpp` so Win32 `wingdi.h`'s `RGB(r,g,b)` macro cannot leak into `Menu/TourSlate.cpp` during unity builds.

---

## 2. Step 11B Integration Glue

1. **`TourContactSim.{h,cpp}` (960 Hz Lock-Free Snapshot Publisher)**
   - Owns `TSharedRef<FTourFfbChannel> FfbChannel` with `GetFfbChannel()` and `SetFfbConfig(...)`.
   - Publishes `FTourFfbSnapshot` lock-free at 960 Hz inside `OnPreSimulate_Internal()` (rack torque `Step.Power.SteeringWheelTorqueNm`, steering angle/rate, front kerb vertical impulse, live `BrakeControllerState.Abs` pulse, speed, and monotonic timestamp) and resets cleanly in `Stop()` / `Invalidate()`.
   - Named SI constants with provenance:
     - `FfbKerbImpulseNmPerM = 60.0` (N·m/m front kerb height-rate impulse gain)
     - `FfbKerbImpulseMaxNm = 3.0` (N·m peak superimposed kerb impulse)
     - `FfbAbsPulseMaxNm = 0.90` (N·m peak ABS solenoid pedal/column vibration)
     - `FfbAbsBaseHz = 8.0`, `FfbAbsSpanHz = 8.0` (Hz Bosch M5 8–16 Hz ABS pulse band)

2. **`TourSettings.{h,cpp}` & `TourSettingsTests.cpp` (`[Controls]` Schema)**
   - Preserves all `5939050` `[Upscaling]` (DLSS 4.5 / TSR) and `[Telemetry]` (`PerfOverlayMode`) settings intact.
   - Adds 5 `[Controls]` settings:
     - `GamepadHaptics` (bool, default `true`)
     - `FfbGain` (float, default `1.00`, range `0.00–1.50` / 0–150%)
     - `FfbDamping` (float, default `0.15`, range `0.00–1.00` / 0–100%)
     - `FfbInvert` (bool, default `false`)
     - `WheelRotationDeg` (choice, default `540`, choices `360 / 540 / 720 / 900`)
   - Updated `TourSettingsTests.cpp` option count (`37 -> 42`), Controls count (`3 -> 8`), defaults, choice count (`4`), INI round-trip, and `Validate()` clamp assertions without loosening any existing check.

3. **`TourMode.{h,cpp}`, `Mode/TourModeDrive.cpp`, `Mode/TourModeSettings.cpp`, `Mode/TourModeMenu.cpp` & `TourRecording.cpp` (Runtime Haptics & DirectInput8 Lifecycle)**
   - Follows `Docs/Infra/TourMode-Architecture.md` (`2ffb0d2`) cleanly: `InitHardwareWheelDevice`, `SyncWheelDeviceConfig`, `StopGamepadHaptics`, `UpdateGamepadHaptics`, and DirectInput8 wheel/pedal/paddle polling live in `Mode/TourModeDrive.cpp`; runtime settings sync lives in `Mode/TourModeSettings.cpp`; lifecycle teardown lives in `TourMode.cpp` (`EndPlay`) and `Mode/TourModeMenu.cpp` (`EnterMenu`).
   - Wires `TourHaptics::FHapticsState` and 4 persistent `FDynamicForceFeedbackHandle` slots calling `PC->PlayDynamicForceFeedback(...)` (`Start`/`Update`/`Stop`) so UE 5.9's `ProcessForceFeedbackAndHaptics` never overwrites motor outputs.
   - Automatically silences and stops all 4 haptics handles in headless (`IsRunningCommandlet` / `-nullrhi`), automation, menu, pause, AI auto-drive, unfocused window, connected FFB wheel, and `EndPlay`.
   - Captures `NotifyHit` collision impulse delta-V (`PendingImpactDeltaVMps`) in `TourRecording.cpp` alongside `0edaa6f`'s `TriggerImpactAudio` and feeds it into `TourHaptics` impact channel.
   - Wires `TUniquePtr<FTourWheelDevice>` init, `[Controls]` FFB config synchronization, DirectInput8 wheel/pedal/paddle input polling, and deterministic shutdown.

4. **Test Gates (`Check.cmd` & `CheckFast.cmd`)**
   - Registered both `Drive.Step11BHapticsAndSteering` and `Drive.Step11BFfbPipeline` in `Check.cmd` and `CheckFast.cmd` (now **51** required tests in `Check.cmd`; **81** total editor automation tests including Item 101 & Item 121 tooling; `-Domain=Physics` covers all `UnrealTour.Drive.*` tests).

---

## 3. Verification Results on Rebased `53c04f2` (All Green, Zero Loosened Thresholds)

| Gate / Benchmark | Result | Key Metrics |
|---|---|---|
| `Build.cmd` (unity-build) | **PASS** | `61.33 s`, **0 errors, 0 warnings** |
| `CheckFast.cmd -ExistingBuild -Domain=Physics` | **PASS** | All `UnrealTour.Drive.*` physics & Step 11B tests PASS |
| `CheckFast.cmd -ExistingBuild -FullAuto -WithSmoke` | **PASS** | `48.89 s` total (`81/81` Automation tests PASS, `51/51` required tests; GT3 Smoke PASS in `10.84 s`) |
| `Check.cmd -ExistingBuild` (full merge gate) | **PASS** | `81/81` Automation tests (`51/51` required), `TOUR SMOKE PASS`, `TOUR PROBE PASS`, `TOUR LAP PASS`, `TOUR AI PASS laps=2` SU7 `139.149 s / 138.630 s`, `0` contact loss |
| `UnrealTour.Settings.UI` (1600×900 offscreen ClientContext) | **PASS** | `TOUR VERIFY SettingsUI PASS`, `Result={Success}`, including Item 101 DLSS/RR/Upscaler checks |
| `UnrealTour.Menu.Flow` (1600×900 offscreen ClientContext, `-TourMenu`) | **PASS** | `TOUR VERIFY MenuFlow PASS`, exit `0` |
| `ForceGraphReport.py` — **GT3** (2-lap Silverstone) | **10/10 PASS** | `force_identity max=0.0030 N`, `peak_load ratio=1.0000`, Lap 2 `132.089 s`, `maxKph=262.7`, `contactLoss=0` |
| `ForceGraphReport.py` — **SU7** (2-lap Silverstone) | **10/10 PASS** | `force_identity max=0.0020 N`, `peak_load ratio=1.0000`, Lap 2 `138.630 s`, `maxKph=269.0`, `contactLoss=0` |

---

## 4. Merge Readiness

- `orca/physics-ai2-phase2a` remains untouched at `3549283` for `infra` Phase 3 acceptance.
- Fast-forwarded cleanly onto canonical `C:\Users\suun\code\UnrealTour` `main` and pushed to `origin/main`.
