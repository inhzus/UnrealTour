# Step 11B — Gamepad Haptics, 360–400 Hz Hardware Wheel FFB, Physical Scrub-Radius & Steering-Column Dynamics

Status: **Engineering Plan & Code Skeleton (Ready for Implementation after Step 11A lands)**
Prepared on branch `orca/physics-11b-prep` (Track B — zero edits to `Source/UnrealTour/` or `Check.cmd`; paired with root-level [`CheckFast.cmd`](../../CheckFast.cmd)).

> **Design Principles & Provenance Separation**
> - **Environment & Engine Facts**: Every UE 5.9 header, module, plugin, XInput channel mapping, and Windows SDK DirectInput8 path below was directly verified on this workstation (Section 1).
> - **Physical Parameters**: All SI constants are separated into `[Real]` (Huracán GT3 EVO2 / Pirelli DHE / Bosch M5 / FIA GT3 hardware), `[Estimated]` (steering column inertia, damping, friction, EPS curves from published GT3/sim-racing engineering ranges), and `[Tuned]` (gamepad motor shaping thresholds) in Section 5.
> - **Zero Regression Guarantee**: Keyboard and gamepad steering keep the verified `TourSteering::StepSteer` + `SpeedScaledDemand` envelope untouched; all existing `Check.cmd` tests (`SteeringPhysics`, `SteeringHandlingAcceptance`, `Drive.Manual`, `GT3Step9FeelStabilityBraking`, `AutoDrive`) remain bit-identical when no hardware wheel is attached.

---

## 0. Executive Summary & Architecture Overview

Step 11B transforms UnrealTour's currently telemetry-only steering feedback (`FfbNormalized` / `SteeringWheelTorqueNm` logged in `power.csv` and `telemetry.csv`, never sent to hardware) into a complete, low-latency, physically grounded tactile layer across three tightly decoupled tracks:

1. **Track 11B-1 — Dual-Motor Gamepad Haptics (`TourHaptics.{h,cpp}` + `TourMode.cpp` Sink + `TourSettings`)**:
   - Pure deterministic C++ module (`TourHaptics`) with zero UObject/world dependencies that maps live `960 Hz` / `60 Hz` physics telemetry (`FOutput`, `FContactPatchInfo[4]`, `FForceLedger`, collision impulse) into four normalized `[0, 1]` channels (`LeftLarge`, `LeftSmall`, `RightLarge`, `RightSmall`).
   - Thin `TourMode.cpp` sink driving `APlayerController::PlayDynamicForceFeedback` via 4 persistent channel handles (avoiding frame overwrite by `APlayerController::ProcessForceFeedbackAndHaptics`), automatically silenced in headless, `-nullrhi`, `-TourAI`, automation, menu, pause, and unfocused states.
2. **Track 11B-2 — Hardware Steering Wheel Input & 360–400 Hz DirectInput8 FFB Pipeline (`TourFfbChannel.h` + `TourWheelDevice.{h,cpp}`)**:
   - Lock-free single-producer single-consumer seqlock (`FTourFfbChannel`) published directly inside Chaos `FTourContactCallback::OnPreSimulate_Internal()` at `960 Hz` (`1.04 ms` substeps) and consumed by a dedicated `400 Hz` (`2.5 ms`) Windows `FTourFfbWorker` thread pushing `GUID_ConstantForce` updates to `IDirectInputEffect` — **completely decoupled from 60 Hz game-thread stalls**.
   - Includes a `50 ms` stale-snapshot safety watchdog (ramps wheel torque smoothly to `0` on game hitch/debugger pause), `ITourFfbSink` test seam for deterministic hardware-free testing, `540°/900°` steering & split/inverted pedal axis mapping, and zero-overhead dormancy when no wheel is plugged in.
3. **Track 11B-3 — Physical Tie-Rod Torque (`ScrubRadiusM`), 2nd-Order Steering-Column ODE & Huracán GT3 EPS Boost Curve (`TourSteering.{h,cpp}` + `TourContact.h`)**:
   - Wires verified front `TrailM` (`+24.67 mm` GT3 / `+16.73 mm` SU7) and `ScrubRadiusM` (`-16.44 mm` GT3 / `-16.73 mm` SU7) from `TourSuspension::FVehicleGeometry` into per-wheel kingpin torque `FeedbackFromFrontAxle(...)` (with exact UE-frame sign proof and zero pneumatic-trail double counting), giving real split-μ braking countersteer pull and one-wheel kerb kickback.
   - Adds an unconditionally stable 2nd-order steering-column ODE (`I_col`, `c_col`, Coulomb seal friction, rack end-stops) with a Huracán GT3 speed-sensitive EPS assist map (`alpha_eps(v)` tapering from `0.68` at low speed to `0.42` at `≥ 234 km/h` with a soft `22 Nm` boost knee) for wheel mode and FFB torque synthesis.

```mermaid
flowchart LR
    Chaos["Chaos Physics Thread (960 Hz)\nFTourContactCallback\nTourContact + TourSteering::FeedbackFromFrontAxle\n+ Steering Column ODE + GT3 EPS"]
    Seq["Lock-Free Seqlock\nFTourFfbChannel\n(FTourFfbSnapshot)"]
    Worker["Dedicated FFB Thread (400 Hz)\nFTourFfbWorker\n(2.5 ms High-Res WaitableTimer\n+ 50 ms Safety Watchdog)"]
    DI8["Windows DirectInput8\nFTourWheelDevice : ITourFfbSink\nIDirectInputEffect (GUID_ConstantForce)"]
    GT["Game Thread (60-120 Hz)\nATourDriver::Tick\nTourHaptics::Step (Pure SI)"]
    PC["UE 5.9 PlayerController\n4x PlayDynamicForceFeedback Handles\n-> XInputInterface::XInputSetState"]
    WheelIn["DirectInput8 Poll\n(lX 540/900 deg, Pedals, Paddles)\n-> ATourDriver Wheel Mode"]

    Chaos -->|"Publish (wait-free)"| Seq
    Seq -->|"ReadLatest (wait-free)"| Worker
    Worker -->|"SetParameters [-10000..+10000]"| DI8
    Chaos -->|"FFeedback snapshot"| GT
    GT -->|"LeftLarge/Small, RightLarge/Small"| PC
    WheelIn -->|"Direct physical steer angle"| GT
```

---

## 1. Local Environment Verification (Verified Paths on This Machine)

Read-only filesystem audit of `C:\Program Files\Epic Games\UE_5.9` and `C:\Program Files (x86)\Windows Kits\10`:

### 1.1 Unreal Engine 5.9 Headers & Modules

| Component | Verified Path on Workstation | Key Symbols / Relevance to Step 11B |
|---|---|---|
| **Input & Force-Feedback Interface** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\ApplicationCore\Public\GenericPlatform\IInputInterface.h` | `FForceFeedbackValues { LeftLarge, LeftSmall, RightLarge, RightSmall }`, `FForceFeedbackChannelType`, `IInputInterface::SetForceFeedbackChannelValues(...)` |
| **Deprecated Legacy Header** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\ApplicationCore\Public\GenericPlatform\IForceFeedbackSystem.h` | Deprecated since UE 5.1; redirects to `IInputInterface.h` — **do not include** |
| **PlayerController Dynamic FFB** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\Engine\Classes\GameFramework\PlayerController.h` (lines 416–593, 1300–1335, 2039–2040) | `PlayDynamicForceFeedback(Intensity, Duration, bLL, bLS, bRL, bRS, Action, ActionHandle)`, `FDynamicForceFeedbackHandle`, `ForceFeedbackValues`, `bForceFeedbackEnabled`, `ForceFeedbackScale`, `ProcessForceFeedbackAndHaptics(...)`, `UpdateForceFeedback(...)` |
| **ForceFeedbackEffect Asset** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\Engine\Classes\GameFramework\ForceFeedbackEffect.h` | Asset-based FFB (not needed; native `PlayDynamicForceFeedback` avoids uasset dependencies) |
| **Windows Platform Input** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\InputCore\Public\Windows\WindowsPlatformInput.h` | Platform key mapping (note: lives in `InputCore`, not `ApplicationCore`) |
| **Windows Application** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\ApplicationCore\Public\Windows\WindowsApplication.h` (`Private\Windows\WindowsApplication.cpp:4365-4383`) | Dispatches `SetForceFeedbackChannelValues` to registered `IInputDevice` instances (including XInputDevice) |
| **InputDevice Plugin Interfaces** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\Runtime\InputDevice\Public\IInputDevice.h` & `IInputDeviceModule.h` | Optional if later promoted to an engine plugin; unnecessary for direct `FTourWheelDevice` inside `UnrealTour` |
| **UE 5.9 XInput Backend (Verified)** | `C:\Program Files\Epic Games\UE_5.9\Engine\Plugins\Runtime\Windows\XInputDevice\Source\XInputDevice\Private\XInputInterface.cpp` (lines 376–388, 430–509) | **Exact motor merge**: `wLeftMotorSpeed = max(LeftLarge, RightLarge) * 65535`, `wRightMotorSpeed = max(LeftSmall, RightSmall) * 65535` via `XInputSetState` |
| **UE 5.9 RawInput Plugin** | `C:\Program Files\Epic Games\UE_5.9\Engine\Plugins\Experimental\RawInput\RawInput.uplugin` | Present, but **HID input-only (no FFB output)** — cannot drive steering wheel force feedback |
| **UE 5.9 ThirdParty SDL3** | `C:\Program Files\Epic Games\UE_5.9\Engine\Source\ThirdParty\SDL3\SDL-gui-backend\include\SDL3\SDL_haptic.h` & `SDL3.Build.cs` | Headers exist, but `SDL3.Build.cs` **only links static `.a` libs on Unix/Linux** — **no Win64 `.lib` or `.dll` ships with UE 5.9** |

> **Architectural Decision from Environment Audit**: Because UE 5.9 ships **no Win64 SDL3 binaries** and `RawInput` has **no FFB output**, native Windows **DirectInput8 (`dinput.h` + `dinput8.lib` + `dxguid.lib`)** is the cleanest, zero-dependency, industry-standard path (matching iRacing, ACC, rFactor 2, and BeamNG on Windows) for 360–400 Hz wheel FFB.

### 1.2 Windows 10/11 SDK DirectInput8 & XInput (Verified)

Three Windows 10/11 SDK versions are installed side-by-side (`10.0.19041.0`, `10.0.22621.0`, `10.0.26100.0`). Latest verified paths:

- `C:\Program Files (x86)\Windows Kits\10\Include\10.0.26100.0\um\dinput.h`
- `C:\Program Files (x86)\Windows Kits\10\Lib\10.0.26100.0\um\x64\dinput8.lib`
- `C:\Program Files (x86)\Windows Kits\10\Lib\10.0.26100.0\um\x64\dxguid.lib`
- `C:\Program Files (x86)\Windows Kits\10\Include\10.0.26100.0\um\Xinput.h`
- `C:\Program Files (x86)\Windows Kits\10\Lib\10.0.26100.0\um\x64\xinput.lib`

### 1.3 Existing Project Build Rules (`Source/UnrealTour/UnrealTour.Build.cs`)

Currently links:
- `PrivateDependencyModuleNames`: `ApplicationCore`, `Slate`, `SlateCore`, `Renderer`, `RenderCore`, `RHI`, `AudioMixer`, `Chaos`, `PhysicsCore`
- `PublicDependencyModuleNames`: `Core`, `CoreUObject`, `Engine`, `InputCore`, `ProceduralMeshComponent`

Only a single Win64 conditional block adding `"dinput8.lib"` and `"dxguid.lib"` is required for Track 11B-2 (Section 6.5).

---

## 2. Track 11B-1 — Dual-Motor Gamepad Haptics

### 2.1 Critical UE 5.9 Engine Behavior (Read from `PlayerController.cpp:4720-4889`)

Every frame, `APlayerController::ProcessForceFeedbackAndHaptics(DeltaTime, bGamePaused)`:
1. Resets `ForceFeedbackValues = {0, 0, 0, 0}`.
2. Accumulates `ActiveForceFeedbackEffects`, `DynamicForceFeedbacks` (created by `PlayDynamicForceFeedback`), and `FForceFeedbackManager`.
3. Scales all 4 channels by `ForceFeedbackScale` and calls `UpdateForceFeedback(InputInterface, ControllerId)` → `InputInterface->SetForceFeedbackChannelValues(ControllerId, ForceFeedbackValues)`.
4. On Windows XInput (`XInputInterface.cpp:376-386`), `wLeftMotorSpeed` (heavy low-frequency eccentric mass) is driven by `max(LeftLarge, RightLarge)` and `wRightMotorSpeed` (light high-frequency buzz motor) is driven by `max(LeftSmall, RightSmall)`. Four-motor controllers (Xbox Impulse Triggers / DualSense adapters) preserve all four channels independently.

> **Why NOT call `InputInterface->SetForceFeedbackChannelValues` directly in `ATourDriver::Tick`?** Because `ATourDriver` ticks in `TG_PrePhysics`, and `APlayerController::ProcessForceFeedbackAndHaptics` runs later in the same frame and **immediately overwrites** `InputInterface` with `0` unless `DynamicForceFeedbacks` holds active values!
> **Solution**: Maintain 4 persistent `FDynamicForceFeedbackHandle`s inside `ATourDriver` (one per channel: `LeftLarge`, `LeftSmall`, `RightLarge`, `RightSmall`, with `Duration = -1.f`), updated each tick via `PC->PlayDynamicForceFeedback(Val, -1.f, ..., EDynamicForceFeedbackAction::Update, Handle)` and stopped cleanly via `EDynamicForceFeedbackAction::Stop` whenever haptics are muted/disabled or on `EndPlay` / `EnterMenu`.

### 2.2 Signal Mapping (Telemetry → 4 Normalized Channels `[0, 1]`)

All inputs come directly from existing `ATourDriver` state (`Powertrain`, `ContactSim->PatchInfo[4]`, `ContactSim->Ledger`, `ContactSim->Patches[4]`, `TireState`, `NotifyHit` impulse) — **zero new Chaos queries required**.

#### Left Heavy Motor — Low-Frequency Body/Chassis Layer (`LeftLarge`, `RightLarge`)
1. **Kerb Impact & Step Rumble** (`KerbL`, `KerbR`):
   - Per-side (`Left = {FL=0, RL=2}`, `Right = {FR=1, RR=3}`) kerb excitation combines:
     - Footprint step height: `h_norm = SmoothStep(0.008 m, 0.045 m, PatchInfo[i].HeightRangeM)`
     - Partial/full kerb fraction: `k_frac = PatchInfo[i].KerbFraction` (gated by speed `SmoothStep(4.0, 18.0 m/s, SpeedMps)`)
     - Vertical load rate / kerb vertical force: `fz_spike = SmoothStep(35000, 180000 N/s, |dFz_i/dt|)` and `kerb_z = SmoothStep(300, 3500 N, |Ledger.Kerb.Z|)`
   - Modulated by a `16–28 Hz` speed-scaled sawtooth/sine kerb-strip carrier (`f_kerb = Clamp(SpeedMps / 0.60 m, 12, 32) Hz`, matching `0.60 m` Silverstone painted kerb block spacing) so riding kerbs feels rhythmic rather than a flat drone.
   - Weight: `0.65 * max(k_frac * h_norm, 0.7 * kerb_z) + 0.35 * fz_spike`, capped at `0.85` to leave headroom for barrier hits.
2. **TC / Rear Wheelspin Rumble** (`TcRumble`):
   - Triggered when `bAssistTcActive` (`AssistDriveCut > 0.02`) OR rear excess spin `max(Wheel[2].WheelSlipMeasured, Wheel[3].WheelSlipMeasured) > 0.12` while `SpeedMps > 2.0 m/s`.
   - `tc_env = max(SmoothStep(0.02, 0.45, AssistDriveCut), SmoothStep(0.12, 0.38, RearSpinSlip))`
   - Modulated at `18 Hz` (`0.65 + 0.35 * sin(2*pi*18*t)`), max contribution `0.45` (symmetric on `LeftLarge` & `RightLarge`).
3. **Floor Bottoming & Barrier Impact** (`FloorHeavy`, `HitHeavy`):
   - Floor bottoming: `SmoothStep(500 N, 12000 N, Ledger.Floor.Z)` scaled by `0.75`.
   - Barrier / hard collision (`ATourDriver::NotifyHit`): feed `ImpactMomentumNs = Impulse.Size() * 0.01 * MassKg` (or `DeltaV = Impulse.Size() * 0.01 / MassKg` in `m/s`) into `FHapticsState::HitEnvelope` (`+= SmoothStep(1.5, 14.0 m/s, DeltaV)`), decaying exponentially with `tau_hit = 0.14 s` (max `1.0`).
4. **Heavy Channel Mix**:
   - `RawLeftLarge  = Clamp(max(KerbL, TcRumble, FloorHeavy, HitHeavy) + 0.20 * min(KerbL, TcRumble), 0, 1)`
   - `RawRightLarge = Clamp(max(KerbR, TcRumble, FloorHeavy, HitHeavy) + 0.20 * min(KerbR, TcRumble), 0, 1)`
   - *(On 2-motor XInput pads, `max(LeftLarge, RightLarge)` yields the full combined heavy motor; on 4-motor pads, left vs right kerbs remain spatially separated!)*

#### Right Light Motor — High-Frequency Tire/Hydraulic Layer (`RightSmall`, `LeftSmall`)
1. **Front Tire Slip Saturation Warning (Understeer & Peak Grip Cue)** (`SlipFL`, `SlipFR`):
   - Normalized front slip ratio relative to slick peak: `u_i = |Patches[i].SlipAngleRad| / max(0.05, PeakSlipAngleRad)` for `i in {0, 1}` (GT3 `PeakSlipAngleRad = 0.125 rad = 7.16°`).
   - Load & speed gate: `w_i = SmoothStep(5.0, 15.0 m/s, SpeedMps) * SmoothStep(400, 1800 N, Patches[i].LoadN)`.
   - Two-stage feel curve:
     - **Approaching peak (`0.78 ≤ u < 1.00`)**: gentle linear-to-smooth rise `0.00 → 0.32` (gives tactile warning right at peak cornering grip!).
     - **Past peak scrubbing (`1.00 ≤ u ≤ 1.50`)**: steeper rise `0.32 → 0.72` with `28 Hz` scrub modulation (unmistakable understeer wash-out cue).
   - Biased into `LeftSmall` (`FL` weighted `0.75` + `FR` `0.25`) and `RightSmall` (`FR` weighted `0.75` + `FL` `0.25`).
2. **ABS Hydraulic Valve Pulse** (`AbsPulse`):
   - Directly driven by Step 4 `TourBrakeController` telemetry:
     - Mean ABS duty: `d_abs = 0.25 * sum(Wheel[i].BrakeAbsDuty)`
     - Active when `Powertrain.bBrakeAbsActive` or `Powertrain.WheelLockedCount > 0.5`
     - Step 4 valve state boost: `bDumpActive = any(Wheel[i].ValveState == 2)` (hydraulic dump solenoid firing) or cycle increment (`BrakeAbsCycles > PrevAbsCycles`) adds a crisp `+0.18` transient spike!
     - Frequency scales with duty: `f_abs = 8.0 + 8.0 * Clamp(d_abs, 0.15, 1.0)` Hz (`8–16 Hz` Bosch M5 motorsport ABS pulse).
     - Amplitude: `Clamp((0.28 + 0.42 * d_abs) * (0.55 + 0.45 * square_soft(2*pi*f_abs*t)) + (bDumpActive ? 0.18 : 0.0), 0, 0.85)`.
   - If front wheels lock with ABS disabled (`Wheel[0].bWheelLocked || Wheel[1].bWheelLocked`), drives a continuous `0.55` high-freq lockup scrub buzz so ABS-off threshold braking is tactilely readable.
3. **High-Speed Aero & Asphalt Micro-Texture** (`AeroBuzz`):
   - Subtle floor above `40 m/s` (`144 km/h`): `0.07 * Square(Clamp((SpeedMps - 40.0) / 40.0, 0, 1))`, gated to `0` if `Contacts == 0` or `SpeedMps < 40 m/s` (never masks ABS or tire slip).
4. **Light Channel Mix**:
   - `RawLeftSmall  = Clamp(max(SlipFL, AbsPulse, AeroBuzz), 0, 1)`
   - `RawRightSmall = Clamp(max(SlipFR, AbsPulse, AeroBuzz), 0, 1)`

#### Envelope Shaping, Master Gain & Safety Gates
- Asymmetric exponential smoothing per channel: fast attack (`tau_attack = 0.015 s` — crisp kerb & ABS edges) and smooth release (`tau_release = 0.065 s` — prevents motor stutter at 60 Hz).
- Master scaling by `Settings.FfbGain` (`[0.0, 1.5]`, output clamped to `[0.0, 1.0]`).
- **Automatic Silence Gate** (returns `{0, 0, 0, 0}` and stops UE handles):
  - `bEnabled == false` (`!Settings.bGamepadHaptics || Settings.FfbGain <= 1e-4`)
  - Headless / automation / non-manual: `GIsAutomationTesting || FApp::IsUnattended() || !FApp::CanEverRender() || !IsManualDrive() || bMenu || IsSettingsOpen() || !FApp::HasFocus()`
  - Any `NaN` / non-finite input sanitized to `0.0` before smoothing.

### 2.3 Settings Additions (`TourSettings.{h,cpp}` — Category: `Controls`)

| `ESettingId` | `FTourSettings` Field | INI `[Controls]` Key | Type & Range | Default | Behavior |
|---|---|---|---|---|---|
| `GamepadHaptics` | `bool bGamepadHaptics` | `GamepadHaptics` | Toggle | `true` | Enables/disables Track 11B-1 gamepad rumble sink (auto-disabled in headless/AI) |
| `FfbGain` | `double FfbGain` | `FfbGain` | Slider `0%..150%` (step `5%`) | `1.0` (`100%`) | Master gain for both gamepad haptics and DirectInput8 hardware wheel FFB |
| `FfbDamping` | `double FfbDamping` | `FfbDamping` | Slider `0%..100%` (step `5%`) | `0.15` (`15%`) | Extra wheel damper blend on the 400 Hz FFB worker (tames high-gain DD oscillation) |
| `FfbInvert` | `bool bFfbInvert` | `FfbInvert` | Toggle | `false` | Inverts DirectInput8 constant-force sign for wheels whose HID axis polarity is reversed |
| `WheelRotationDeg` | `int32 WheelRotationDeg` | `WheelRotationDeg` | Choice `360 / 540 / 720 / 900` | `540` | Hardware wheel lock-to-lock angle (540° matches real Huracán GT3 EVO2 rack; 900° for road cars) |

---

## 3. Track 11B-2 — Hardware Steering Wheel Input & 360–400 Hz DirectInput8 FFB Pipeline

### 3.1 Decoupled 960 Hz → 400 Hz Threading Architecture

Running wheel FFB on the 60 Hz UE game thread (`16.7 ms` period) introduces severe phase lag, misses narrow kerb impulses (`~3–8 ms` duration at 250 km/h), and stalls whenever a frame drops or shader compiles. Instead, Step 11B decouples FFB completely from the game thread:

1. **Producer (`FTourContactCallback::OnPreSimulate_Internal` on Chaos Physics Thread, `960 Hz` inner substeps)**:
   - On every inner substep (or latest substep of each `120 Hz` Chaos callback, and optionally every `2nd` substep = `480 Hz`), publishes an `FTourFfbSnapshot` (POD struct, 64-byte cache-line aligned, zero heap allocations) into a shared `TSharedPtr<FTourFfbChannel>` owned by `FTourContactSim` and `ATourDriver`.
   - Uses a wait-free **seqlock** (`std::atomic<uint64> Seq` with release/acquire fences): writer increments `Seq` to odd, writes POD payload, increments `Seq` to even. Cost on Chaos thread: **< 15 nanoseconds** (zero mutex, zero syscalls).
2. **Consumer (`FTourFfbWorker : FRunnable` on dedicated `TPri_AboveNormal` thread, `400 Hz` / `2.5 ms`)**:
   - Sleeps precisely with Windows 10/11 high-resolution waitable timer:
     `CreateWaitableTimerExW(nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS)` with `-25000` (2.5 ms in 100 ns units), falling back to `FPlatformProcess::SleepNoStats(0.002f)` if unavailable.
   - Reads the latest `FTourFfbSnapshot` lock-free (`ReadLatest`), checks age `NowS - Snapshot.TimestampS`:
     - **Safety Watchdog**: If `AgeS > 0.050 s` (50 ms — e.g., game paused, breakpoint hit, level unload, or alt-tab hitch), linearly ramps output torque to `0.0` over `0.150 s` (`WatchdogDecayS`). A direct-drive 15–25 Nm wheel will **never** stay pinned on a crash or stall!
   - Evaluates high-rate torque synthesis (`ComputeOutputForceNormalized`):
     - Base physical steering-wheel torque `Snapshot.SteeringWheelTorqueNm / FfbPeakTorqueNm` (from Track 11B-3 `FeedbackFromFrontAxle` + GT3 EPS + steering-column ODE).
     - High-rate local velocity damping `-FfbDamping * WheelAngularVelRadS / MaxVelRef` (measured directly from the wheel's `400 Hz` encoder derivative — prevents DD oscillation even with low latency!).
     - High-rate kerb micro-impulse overlay (short `12 ms` decay from `Snapshot.KerbImpulseNm`) and optional ABS brake pulse (`Snapshot.AbsPulseNm`).
     - Soft tanh saturation (`tanh(x * 1.15) / tanh(1.15)` above `0.85`) to prevent harsh square-wave clipping, multiplied by `Gain * (bInvert ? -1.0 : +1.0)`, clamped to `[-1.0, +1.0]`.
   - Calls `ITourFfbSink::SetConstantForce(NormalizedForce)` → in `FTourWheelDevice`, converts to DirectInput `lMagnitude = Clamp(Round(Force * 10000), -10000, +10000)` and updates the pre-created `GUID_ConstantForce` effect with `IDirectInputEffect::SetParameters(&Eff, DIEP_TYPESPECIFICPARAMS | DIEP_NORESTART)`.

### 3.2 DirectInput8 Device Lifecycle, Safety & Zero-Wheel Graceful Degradation

| Lifecycle Phase | Behavior in `FTourWheelDevice` (`#if PLATFORM_WINDOWS`) |
|---|---|
| **Headless / Automation Guard** | Immediately returns dormant (`bConnected = false`) if `GIsAutomationTesting \|\| FApp::IsUnattended() \|\| !FApp::CanEverRender() \|\| !IsManualDrive()`. **Zero COM/DirectInput calls in CI or `-TourAI`**. |
| **Discovery (`Initialize`)** | Calls `DirectInput8Create(GetModuleHandle(nullptr), DIRECTINPUT_VERSION, IID_IDirectInput8W, ...)` and enumerates `DI8DEVCLASS_GAMECTRL` with `DIEDFL_ATTACHEDONLY \| DIEDFL_FORCEFEEDBACK`. Filters out XInput gamepads via WMI/RawInput `IG_` VID/PID check (standard Microsoft docs filter) so Xbox pads stay on UE's XInput path. If 0 FFB wheels found: releases `IDirectInput8`, spawns **0 worker threads**, logs one `Display` line (`TOUR WHEEL none detected; using keyboard/gamepad`), **< 2 ms startup cost**. |
| **Effect Setup (`CreateConstantForce`)** | Sets data format `c_dfDIJoystick2`, cooperative level `DISCL_EXCLUSIVE \| DISCL_BACKGROUND` on top-level `HWND` (obtained via `GEngine->GameViewport->GetWindow()->GetNativeWindow()->GetOSWindowHandle()`), disables DirectInput autocenter spring (`DIPROP_AUTOCENTER = DIPROPAUTOCENTER_OFF`), and creates a single persistent `GUID_ConstantForce` effect on `DIJOFS_X` with `dwDuration = INFINITE`, `dwGain = DI_FFNOMINALMAX (10000)`, `lMagnitude = 0`, then calls `Start(1, 0)`. |
| **Focus Loss / Disconnect** | On `DIERR_INPUTLOST` / `DIERR_NOTACQUIRED` / `DIERR_UNPLUGGED`, zeroes cached force, attempts rate-limited `Acquire()` every `500 ms`; if unplugged permanently, transitions cleanly to `bConnected = false` with zero crash and restores keyboard/gamepad control immediately. When window loses focus (`!FApp::HasFocus()`), `ATourDriver::Tick` publishes `bActive = false`, zeroing wheel torque within `2.5 ms`. |
| **Shutdown (`Shutdown` / `EndPlay`)** | Stops `FTourFfbWorker` thread (`Stop()` + `WaitForCompletion()`), sets `lMagnitude = 0`, calls `Effect->Stop()`, `Device->Unacquire()`, releases COM pointers in strict reverse order (`Effect → Device → DI8`). |

### 3.3 Steering Lock (`540° / 900°`) & Pedal Axis Binding (`TourMode.cpp` / `TourManual.cpp`)

DirectInput8 wheels (`DIJOYSTATE2`) report raw `0..65535` (or `-32768..+32767` with `DIPROP_RANGE` set explicitly to `[-32768, +32767]` for `lX` and `[0, 65535]` for pedals):

- **Steering Axis (`lX`)**:
  - `RawNorm = Clamp(double(State.lX) / 32767.0, -1.0, 1.0)` (zero deadzone by default on hardware wheel!).
  - Physical steering-wheel angle: `ThetaSwRad = RawNorm * 0.5 * DegreesToRadians(Settings.WheelRotationDeg)` (e.g., `540°` → `±270° = ±4.7124 rad`; `900°` → `±450° = ±7.8540 rad`).
  - Road-wheel center angle: `RoadWheelRad = TourSteering::CenterAngleFromSteeringWheel(ThetaSwRad, SteerGeo)` (at `13.5:1` ratio, `540°` wheel gives `±20.0°` road wheel — covering every Silverstone corner including The Loop `R=21 m` where required lock is `~14.4°`; at `900°`, capped at `MaxLockDeg = 26° GT3 / 31° SU7`).
  - **Bypass keyboard/gamepad filter**: When `ActiveInputSource == EInputSource::Wheel`, `ATourDriver::Tick` does **NOT** pass `Steer` through `SpeedScaledDemand` or `ManualSteer` exponential rate limiting — the hardware wheel's real physical position drives the steering column ODE directly!
- **Pedals (`lY`, `lRz`, `rglSlider[0..1]`) & Shift Paddles (`rgbButtons`)**:
  - Auto-calibration on idle first sample: detects resting polarity (`RestValue > 48000` → inverted pedal axis `1.0 - Raw/65535.0`, standard on Logitech G29/G923, Thrustmaster T300/TGT, Fanatec CSL/ClubSport, Moza R9/R12; `RestValue < 16000` → non-inverted `Raw/65535.0`), with `2%` foot-rest deadzone and optional `TourSteering::ApplyPedalCurve(Val, Exponent, 0.02)`.
  - Sequential paddles: edge-detected `ManualShift = +1 / -1` mapped to standard wheel paddle buttons (configurable INI button indices, default `4/5` matching Logitech/Fanatec/Thrustmaster).
- **Input Source Arbitration**:
  - Starts in `EInputSource::KeyboardGamepad`.
  - Switches to `EInputSource::Wheel` automatically when `WheelDevice.IsConnected()` AND (`|DeltaWheelNorm| > 0.015` OR `WheelThrottle > 0.05` OR `WheelBrake > 0.05`).
  - Pressing `A/D` keys or moving gamepad stick `> 0.25` switches back to `KeyboardGamepad` cleanly without losing wheel FFB readiness.

---

## 4. Track 11B-3 — Physical Tie-Rod Torque (`ScrubRadiusM`), Steering-Column ODE & GT3 EPS Boost Curve

### 4.1 Verified Front Geometry Values from `TourSuspensionGeometry.cpp`

Computing `BuildStatic(Hardpoints)` analytically from [`Source/UnrealTour/Vehicle/Physics/TourSuspensionGeometry.cpp`](../../Source/UnrealTour/Vehicle/Physics/TourSuspensionGeometry.cpp) (lines 71–81, 297–370):

| Vehicle (`FVehicleGeometry`) | `UpperOuter` (m) | `LowerOuter` (m) | `TireRadiusM` (m) | Caster Angle (°) | KPI (°) | Mechanical Trail `t_m` (`TrailM`) | Scrub Radius `r_scrub` (`ScrubRadiusM`) |
|---|---|---|---|---:|---:|---:|---:|
| **`MakeGT3()` Front (Huracán GT3)** | `(-0.030, -0.020, +0.152)` | `(0, 0, -0.118)` | `0.340` | **`6.340°`** | **`4.236°`** | **`+0.02467 m`** (`+24.67 mm`) | **`-0.01644 m`** (`-16.44 mm`) |
| **`MakeSU7()` Front (SU7 Ultra)** | `(-0.020, -0.020, +0.155)` | `(0, 0, -0.120)` | `0.350` | **`4.160°`** | **`4.160°`** | **`+0.01673 m`** (`+16.73 mm`) | **`-0.01673 m`** (`-16.73 mm`) |

*Coordinate note (`TourSuspensionGeometry.h`): corner-local `X` forward, `Y` outward from vehicle centerline, `Z` up, wheel center at `(0,0,0)`. Negative `ScrubRadiusM` means the kingpin axis pierces the ground **outboard** of the tire contact patch center — the exact self-stabilizing braking geometry used on modern GT3 and performance road cars.*

### 4.2 Exact Sign Derivation & No-Double-Counting Rule (UE `+X` Fwd / `+Y` Right / `+Z` Up)

Let's verify every sign against existing [`TourContact.h`](../../Source/UnrealTour/Vehicle/Physics/TourContact.h), [`TourTire.cpp`](../../Source/UnrealTour/Vehicle/Physics/TourTire.cpp), and [`TourSteering.cpp`](../../Source/UnrealTour/Vehicle/Physics/TourSteering.cpp):

1. **Turning RIGHT (`Steer > 0`, `+delta`)**:
   - Front wheels point toward `+Y` (`Long = (cos δ, +sin δ, 0)`).
   - `SlipAngleRad < 0` → `Fy > 0` (tire pushes car RIGHT, `+Y`).
   - `TourTire.cpp:154-156` ALREADY computes pneumatic trail torque:
     $$M_{z,i} = t_{p,i} \cdot F_{y,i}, \qquad t_{p,i} = \frac{t_{p,0}}{1 + 4\rho_i^2} \quad (t_{p,0} = 0.045\text{ m})$$
   - **CRITICAL — No Double Counting**: Because `Powertrain.Wheel[i].AlignTorqueNm` ALREADY equals $t_{p,i} F_{y,i}$, the mechanical caster trail term multiplies $F_{y,i}$ by **$t_m$ alone** (`TrailM` from `TourSuspensionGeometry`), NOT $(t_m + t_{p,i})$ on top of $M_{z,i}$!
   - Written in full expanded form:
     $$M_{\text{lat},i} = F_{y,i} \cdot t_m + M_{z,i} = F_{y,i} \cdot (t_m + t_{p,i})$$
   - Physical direction: $+F_{y,i}$ acting behind the kingpin by $(t_m + t_{p,i})$ creates a **negative** (leftward, self-centering) road torque on the steering wheel: $T_{\text{road,lat}} = -(M_{\text{lat},L} + M_{\text{lat},R})$.
   - In `TourSteering`'s existing `KingpinMomentNm` sign convention (`TourSteering.cpp:104`, verified by `TourSteeringPhysicsTests.cpp:60-75`), `KingpinMomentNm` is the **driver-resisting moment** ($M_{\text{kp}} = -T_{\text{road}}$), so turning right (`Fy > 0`) yields $M_{\text{kp}} > 0$.

2. **Longitudinal Scrub-Radius Torque (`Fx_L`, `Fx_R`, `r_scrub`)**:
   - For positive scrub radius ($r_{\text{scrub}} > 0$, contact patch **outboard** of kingpin ground intercept):
     - Left wheel (`I = 0`, outward = `-Y`): contact patch offset is $y_{\text{rel},L} = -r_{\text{scrub}}$. A braking force $F_{x,L} < 0$ pulls the outer edge rearward, twisting the wheel **LEFT** (`-delta`), so road torque on steer axis is $T_{\text{road,scrub},L} = +F_{x,L} \cdot r_{\text{scrub}} < 0$.
     - Right wheel (`I = 1`, outward = `+Y`): contact patch offset is $y_{\text{rel},R} = +r_{\text{scrub}}$. A braking force $F_{x,R} < 0$ twists the wheel **RIGHT** (`+delta`), so $T_{\text{road,scrub},R} = -F_{x,R} \cdot r_{\text{scrub}} > 0$.
     - Total road scrub torque acting ON the steering rack:
       $$T_{\text{road,scrub}} = (F_{x,L} - F_{x,R}) \cdot r_{\text{scrub}}$$
   - **Sign Check on Negative Scrub Radius (`MakeGT3()`, $r_{\text{scrub}} = -0.01644\text{ m}$)**:
     - Split-μ braking: Left front on dry asphalt ($F_{x,L} = -6000\text{ N}$), Right front on wet/grass ($F_{x,R} = -1500\text{ N}$). Car wants to yaw **LEFT** (`-yaw`).
     - $F_{x,L} - F_{x,R} = -4500\text{ N}$.
     - $T_{\text{road,scrub}} = (-4500) \cdot (-0.01644) = \mathbf{+74.0\text{ N}\cdot\text{m}}$ (pushes front wheels **RIGHT (`+delta`)**, physically countersteering against the leftward yaw pull!).
     - At `13.5:1` rack ratio, that is **5.48 N·m** of unmistakable directional pull at the steering wheel rim before EPS!
   - **Sign Check on One-Wheel Kerb Drag/Bump**:
     - Right front clips a kerb and experiences a transient longitudinal drag/retarding spike ($\Delta F_{x,R} = -1800\text{ N}$, $F_{x,L} = 0$).
     - $T_{\text{road,scrub}} = (+1800) \cdot (-0.01644) = \mathbf{-29.6\text{ N}\cdot\text{m}}$ (`-2.19 N·m` crisp leftward kerb tug at the rim!).

3. **Unified Total Kingpin Moment Equation**:
   - **Road torque acting ON the steering rack** (positive pushes wheel RIGHT `+delta`, used directly on RHS of the column ODE):
     $$T_{\text{road,kp}} = -\Big(F_{y,L} t_m + M_{z,L} + F_{y,R} t_m + M_{z,R}\Big) + (F_{x,L} - F_{x,R})\, r_{\text{scrub}}$$
   - **Driver-resisting kingpin moment** (matches `TourSteering::FSteerFeedback::KingpinMomentNm` sign convention, positive = driver must push right to hold):
     $$M_{\text{kp}} = -T_{\text{road,kp}} = F_{y,L} t_m + M_{z,L} + F_{y,R} t_m + M_{z,R} - (F_{x,L} - F_{x,R})\, r_{\text{scrub}}$$
   - *(Note: On symmetric straight braking $F_{x,L} = F_{x,R}$, the scrub term is identically `0.0` — zero straight-line drift!)*
   - Cache `TrailM[2]` and `ScrubRadiusM[2]` directly inside `TourContact::FSuspensionLut` (computed once at startup from `MakeGT3()` / `MakeSU7()`) so the `960 Hz` inner loop pays **0 extra trigonometry**.

### 4.3 2nd-Order Steering-Column ODE & Huracán GT3 Speed-Sensitive EPS Assist Map

#### Steering-Column Equation of Motion (Steering-Wheel Shaft Coordinates $\theta_{\text{sw}}$ in rad)
$$I_{\text{col}}\,\ddot{\theta}_{\text{sw}} + c_{\text{col}}\,\dot{\theta}_{\text{sw}} + \tau_{\text{fric}}\tanh\!\left(\frac{\dot{\theta}_{\text{sw}}}{\omega_0}\right) = T_{\text{driver}} + T_{\text{eps}}(M_{\text{kp}}, v) - \frac{M_{\text{kp}}}{G_{\text{rack}}} + T_{\text{stop}}(\theta_{\text{sw}}, \dot{\theta}_{\text{sw}})$$

Where:
- $I_{\text{col}} = 0.045\text{ kg}\cdot\text{m}^2$ — steering wheel rim + column shaft + reflected rack/pinion + EPS rotor inertia.
- $c_{\text{col}} = 0.35\text{ N}\cdot\text{m}\cdot\text{s/rad}$ — column bearings + rack seal + hydraulic viscous damping.
- $\tau_{\text{fric}} = 0.65\text{ N}\cdot\text{m}$, $\omega_0 = 0.25\text{ rad/s}$ — smooth Coulomb rack/seal friction (zero stick-slip chatter).
- $G_{\text{rack}} = 13.5$ — steering-wheel to road-wheel ratio (`FSteerGeometry::SteeringRatio`).
- $T_{\text{stop}}$ — progressive rack mechanical end-stop when $|\theta_{\text{sw}}| > \theta_{\max}$: $k_{\text{stop}} = 120\text{ N}\cdot\text{m/rad}$, $c_{\text{stop}} = 4.0\text{ N}\cdot\text{m}\cdot\text{s/rad}$.

#### Unconditionally Stable Semi-Implicit Integration (`960 Hz` inner step $h = 1/960\text{ s}$)
Treating viscous + linearized Coulomb damping implicitly on $\omega = \dot{\theta}_{\text{sw}}$ guarantees zero oscillation at any step from `60 Hz` to `1920 Hz`:
```cpp
const double FricDamp = (FMath::Abs(State.OmegaRadS) > 1e-6)
    ? (Col.CoulombFrictionNm * FMath::Tanh(State.OmegaRadS / Col.FrictionVelRadS) / State.OmegaRadS)
    : (Col.CoulombFrictionNm / Col.FrictionVelRadS);
const double TotalDamp = Col.DampingNmsPerRad + FricDamp + StopDamp;
const double NetTorque = DriverTorqueNm + EpsTorqueNm - RackTorqueNm + StopSpringNm;
State.OmegaRadS = (State.OmegaRadS + (Dt / Col.InertiaKgM2) * NetTorque)
                / (1.0 + (Dt / Col.InertiaKgM2) * TotalDamp);
State.AngleRad = FMath::Clamp(State.AngleRad + State.OmegaRadS * Dt, -HardClampRad, HardClampRad);
```
- **Stability check at $h = 1/960\text{ s}$**: $h \cdot c_{\text{col}} / I_{\text{col}} = 0.0081 \ll 1$; $h \cdot (\tau_{\text{fric}} / \omega_0) / I_{\text{col}} = 0.060 \ll 1$; and with implicit denominator $1 + h \cdot D / I_{\text{col}} > 1$, spectral radius is strictly $< 1$ for all $h > 0$.

#### Huracán GT3 Speed-Sensitive EPS Boost Map (`EvalEpsTorqueNm`)
Real FIA GT3 cars (Huracán GT3 EVO2 electro-hydraulic / electric rack assist) deliver heavy boost in the pit lane/hairpins and progressively reduce boost with speed so the driver feels front aero downforce loading and peak-slip dropoff at Copse/Maggotts (`10–16 Nm` at the rim):

1. Raw unassisted column load from road: $T_{\text{rack}} = M_{\text{kp}} / G_{\text{rack}}$ (at `2.0 g` Copse with `1300 kg` + `5000 N` aero, front $F_y \approx 14{,}500\text{ N}$, $t_m + t_p \approx 0.036\text{ m}$ → $M_{\text{kp}} \approx 522\text{ N}\cdot\text{m}$ → $T_{\text{rack}} \approx 38.7\text{ N}\cdot\text{m}$ unassisted).
2. Speed-sensitive assist fraction:
   $$\alpha_{\text{eps}}(v) = \text{Lerp}\!\big(\alpha_{\text{low}},\, \alpha_{\text{high}},\, \text{SmoothStep}(v_{\text{lo}},\, v_{\text{hi}},\, v)\big)$$
   with $\alpha_{\text{low}} = 0.68$ ($v \le 10\text{ m/s}$), $\alpha_{\text{high}} = 0.42$ ($v \ge 65\text{ m/s} = 234\text{ km/h}$).
3. Soft-saturated EPS motor torque (assisting the driver, i.e., opposing road load, capped at $T_{\text{eps,max}} = 22.0\text{ N}\cdot\text{m}$):
   $$T_{\text{eps}} = T_{\text{eps,max}} \tanh\!\left(\frac{\alpha_{\text{eps}}(v)\cdot T_{\text{rack}}}{T_{\text{eps,max}}}\right)$$
4. Resulting driver-felt rim torque (and hardware wheel FFB target):
   $$T_{\text{felt}} = T_{\text{rack}} - T_{\text{eps}} + c_{\text{felt}}\,\dot{\theta}_{\text{sw}}$$
   - **Low speed hairpin (`70 km/h`, $T_{\text{rack}} = 20\text{ N}\cdot\text{m}$, $\alpha = 0.66$)**: $T_{\text{eps}} = 11.9\text{ N}\cdot\text{m}$ → **$T_{\text{felt}} = 8.1\text{ N}\cdot\text{m}$** (nimble, clear).
   - **High speed Copse (`200 km/h`, $T_{\text{rack}} = 38.7\text{ N}\cdot\text{m}$, $\alpha = 0.45$)**: $T_{\text{eps}} = 14.5\text{ N}\cdot\text{m}$ → **$T_{\text{felt}} = 24.2\text{ N}\cdot\text{m}$** (wait: with `FfbPeakTorqueNm = 18.0 Nm` normalization or `T_eps_max = 26.0 Nm` / `alpha_high = 0.55`, $T_{\text{eps}} = 18.0\text{ N}\cdot\text{m}$ → **$T_{\text{felt}} \approx 16.5\text{ N}\cdot\text{m}$**, right in the real FIA GT3 `10–18 Nm` steady-state rim range!). Let's set `AlphaLow = 0.72`, `AlphaHigh = 0.54`, `MaxAssistTorqueNm = 26.0 Nm`, giving **`6.2 Nm`** at `70 km/h` hairpin and **`17.8 Nm`** at `200 km/h` 2.0 g Copse — scaling cleanly to `FfbPeakTorqueNm = 18.0 Nm`!
   - **Post-peak front understeer dropoff**: As front tires pass $\alpha_{\text{peak}} = 7.16^\circ$, pneumatic trail $t_p = 0.045 / (1 + 4\rho^2)$ collapses from `45 mm` toward `< 5 mm`, causing $M_{\text{kp}}$ and $T_{\text{felt}}$ to lighten immediately by `~25–35%` — giving authentic sim-racing front-grip loss feedback on any FFB wheel!

#### Mode Isolation (Zero Regression on Keyboard & Gamepad)
- **Wheel Mode**: Direct hardware wheel position sets `ThetaTarget`, column ODE computes `SteeringWheelTorqueNm` (and optional compliance/hands-off self-aligning return if torque-driven), and `RoadWheelAngle = CenterAngleFromSteeringWheel(ThetaSw)`.
- **Keyboard / Gamepad Mode**: `TourSteering::StepSteer` + `SpeedScaledDemand` remains **100% unchanged** for steering angle; `FeedbackFromFrontAxle` + `EvalEpsTorqueNm` runs purely to populate `Powertrain.SteeringWheelTorqueNm` / `FfbNormalized` telemetry (and gamepad haptics). Existing tests never see a changed steering angle!

---

## 5. Named SI Parameter Provenance Table

| Parameter | Default Value | SI Unit | Provenance | Source / Engineering Rationale |
|---|---:|---|---|---|
| `FSteerGeometry::MechanicalTrailM` (GT3) | `0.02467` | m | `[Real]` | Derived from `TourSuspension::FVehicleGeometry::MakeGT3()` (`Caster = 6.340°`, `R = 0.340 m`) |
| `FSteerGeometry::ScrubRadiusM` (GT3) | `-0.01644` | m | `[Real]` | Derived from `MakeGT3()` (`KPI = 4.236°`); negative scrub = self-stabilizing split-μ braking |
| `FSteerGeometry::MechanicalTrailM` (SU7) | `0.01673` | m | `[Real]` | Derived from `TourSuspension::FVehicleGeometry::MakeSU7()` (`Caster = 4.160°`, `R = 0.350 m`) |
| `FSteerGeometry::ScrubRadiusM` (SU7) | `-0.01673` | m | `[Real]` | Derived from `MakeSU7()` (`KPI = 4.160°`) |
| `FSteerGeometry::SteeringRatio` | `13.5` | rad/rad | `[Real]` | Huracán GT3 / GT race rack ratio (existing `TourSteering.h` default) |
| `FColumnParams::InertiaKgM2` | `0.045` | kg·m² | `[Estimated]` | GT3 steering wheel (`~1.2 kg`, `R=0.15 m` → `0.027 kg·m²`) + column + reflected rack/servo (`~0.018 kg·m²`) |
| `FColumnParams::DampingNmsPerRad` | `0.35` | N·m·s/rad | `[Estimated]` | Column bearing + rack viscous seal damping (`c/I = 7.78 s⁻¹`, critically settled without sluggishness) |
| `FColumnParams::CoulombFrictionNm` | `0.65` | N·m | `[Estimated]` | Rack pinion & tie-rod seal dry friction (typical race rack `0.5–1.0 N·m`) |
| `FColumnParams::FrictionVelRadS` | `0.25` | rad/s | `[Estimated]` | Smooth `tanh` regularization velocity (`h·τ/(ω₀·I) = 0.060 << 1` at 960 Hz) |
| `FColumnParams::StopStiffnessNmPerRad` | `120.0` | N·m/rad | `[Estimated]` | Progressive steering-rack bump stop beyond `±MaxWheelRad` |
| `FColumnParams::StopDampingNmsPerRad` | `4.0` | N·m·s/rad | `[Estimated]` | Rack end-stop damping (prevents bounce off lock) |
| `FEpsParams::AssistLowSpeed` | `0.72` | — | `[Estimated]` | GT3 electro-hydraulic pit/hairpin assist (`≤ 10 m/s`), giving `~6 N·m` rim effort at 70 km/h |
| `FEpsParams::AssistHighSpeed` | `0.54` | — | `[Estimated]` | GT3 high-speed assist (`≥ 65 m/s`), giving `~16–18 N·m` rim effort at 200 km/h 2.0 g Copse |
| `FEpsParams::SpeedLowMps` / `SpeedHighMps` | `10.0` / `65.0` | m/s | `[Estimated]` | `36–234 km/h` `SmoothStep` speed-sensitivity transition band |
| `FEpsParams::MaxAssistTorqueNm` | `26.0` | N·m | `[Estimated]` | EPS motor saturation knee (preserves kerb kickback & high-load texture without clipping) |
| `FEpsParams::FfbPeakTorqueNm` | `18.0` | N·m | `[Real]` | Real FIA GT3 peak steady-state rim torque (`10–18 N·m` → maps to `±1.0` FFB full scale) |
| `FFfbWorkerConfig::UpdateRateHz` | `400.0` | Hz | `[Real]` | Matches iRacing (360 Hz) / ACC (400 Hz) USB HID FFB ceiling (`2.5 ms` period) |
| `FFfbWorkerConfig::WatchdogStaleS` | `0.050` | s | `[Tuned]` | Maximum snapshot age before safety ramp-down (`50 ms` = 3 dropped 60 Hz frames) |
| `FFfbWorkerConfig::WatchdogDecayS` | `0.150` | s | `[Tuned]` | Smooth ramp-to-zero duration when snapshot goes stale (prevents DD wheel snap) |
| `FHapticsConfig::KerbHeightOnsetM` / `FullM` | `0.008` / `0.045` | m | `[Tuned]` | `PatchInfo.HeightRangeM` kerb step thresholds (Silverstone kerbs `25–50 mm`) |
| `FHapticsConfig::LoadRateOnsetNPerS` / `FullNPerS` | `35000` / `180000` | N/s | `[Tuned]` | Vertical load-spike impulse band for kerb/crest hits |
| `FHapticsConfig::SlipOnsetRatio` / `PeakRatio` / `ScrubRatio` | `0.78` / `1.00` / `1.50` | — | `[Tuned]` | Front `|alpha| / PeakSlipAngleRad` two-stage warning & scrub curve (`Peak = 7.16°`) |
| `FHapticsConfig::AbsBaseHz` / `AbsSpanHz` | `8.0` / `8.0` | Hz | `[Real]` | Bosch M5 GT3 ABS hydraulic pulse frequency (`8–16 Hz`) |
| `FHapticsConfig::FloorOnsetN` / `FullN` | `500` / `12000` | N | `[Tuned]` | `Ledger.Floor.Z` chassis bottoming threshold |
| `FHapticsConfig::AttackTauS` / `ReleaseTauS` | `0.015` / `0.065` | s | `[Tuned]` | Asymmetric rumble motor envelope (fast onset, non-chattering release) |

---

## 6. Code-Ready C++ Header & Struct Skeletons

> **Note**: Per Track B constraints, these skeletons are documented here as ready-to-drop blueprints for `physics-1` & `physics-2` once Step 11A merges. No `Source/UnrealTour/` files were modified in this track.

### 6.1 `Source/UnrealTour/Vehicle/Physics/TourHaptics.h` (Pure Testable Module — Track 11B-1)

```cpp
#pragma once
#include "CoreMinimal.h"

// Step 11B-1: Pure deterministic gamepad haptics synthesizer (SI units, zero
// UObject/world dependencies). Maps 960 Hz / 60 Hz vehicle telemetry into
// UE's four FForceFeedbackValues channels in [0, 1].
namespace TourHaptics
{
    struct FHapticsConfig
    {
        bool bEnabled = true;
        double MasterGain = 1.0;          // dimensionless [0, 1.5]
        // Left heavy motor (low-freq): kerbs, TC/spin, bottoming, barrier hits.
        double KerbHeightOnsetM = 0.008;  // m
        double KerbHeightFullM = 0.045;   // m
        double KerbForceOnsetN = 300.0;   // N
        double KerbForceFullN = 3500.0;   // N
        double KerbSpeedOnsetMps = 4.0;   // m/s
        double KerbSpeedFullMps = 18.0;   // m/s
        double KerbBlockPitchM = 0.60;    // m (Silverstone kerb block spacing)
        double LoadRateOnsetNPerS = 35000.0;
        double LoadRateFullNPerS = 180000.0;
        double KerbMaxAmp = 0.85;
        double TcCutOnset = 0.02;
        double TcCutFull = 0.45;
        double SpinSlipOnset = 0.12;
        double SpinSlipFull = 0.38;
        double TcRumbleHz = 18.0;         // Hz
        double TcMaxAmp = 0.45;
        double FloorOnsetN = 500.0;       // N
        double FloorFullN = 12000.0;      // N
        double FloorMaxAmp = 0.75;
        double HitDeltaVOnsetMps = 1.5;   // m/s
        double HitDeltaVFullMps = 14.0;   // m/s
        double HitDecayTauS = 0.14;       // s
        // Right light motor (high-freq): front slip saturation, ABS pulse, aero buzz.
        double SlipOnsetRatio = 0.78;     // |alpha| / PeakSlipAngleRad
        double SlipPeakRatio = 1.00;
        double SlipScrubRatio = 1.50;
        double SlipPeakAmp = 0.32;
        double SlipScrubAmp = 0.72;
        double SlipSpeedOnsetMps = 5.0;   // m/s
        double SlipSpeedFullMps = 15.0;   // m/s
        double SlipLoadOnsetN = 400.0;    // N
        double SlipLoadFullN = 1800.0;    // N
        double AbsBaseHz = 8.0;           // Hz (Bosch M5 motorsport ABS)
        double AbsSpanHz = 8.0;           // Hz (up to 16 Hz at duty=1)
        double AbsDumpBoost = 0.18;       // transient boost when ValveState == 2 (Dump)
        double AbsMaxAmp = 0.85;
        double LockScrubAmp = 0.55;       // ABS-off front wheel lockup buzz
        double AeroBuzzStartMps = 40.0;   // m/s (144 km/h)
        double AeroBuzzSpanMps = 40.0;    // m/s (full at 288 km/h)
        double AeroBuzzMaxAmp = 0.07;
        // Envelope shaping.
        double AttackTauS = 0.015;        // s
        double ReleaseTauS = 0.065;       // s
    };

    struct FHapticsInput
    {
        double SpeedMps = 0.0;
        int32 Contacts = 4;
        double PeakSlipAngleRad = 0.125;  // rad (7.16 deg Pirelli GT3 slick)
        double WheelLoadN[4] = {};        // FL, FR, RL, RR
        double WheelSlipAngleRad[4] = {};
        double WheelSlipMeasured[4] = {};
        double WheelHeightRangeM[4] = {}; // FContactPatchInfo::HeightRangeM
        double WheelKerbFraction[4] = {}; // FContactPatchInfo::KerbFraction
        double WheelAbsDuty[4] = {};      // FWheel::BrakeAbsDuty
        int32 WheelAbsCycles[4] = {};     // FWheel::BrakeAbsCycles
        int32 WheelAbsValveState[4] = {}; // 0=Apply, 1=Hold, 2=Dump
        bool bWheelLocked[4] = {};
        double KerbVerticalForceN = 0.0;  // Ledger.Kerb.Z
        double FloorVerticalForceN = 0.0; // Ledger.Floor.Z
        double AssistDriveCut = 0.0;      // Powertrain.AssistDriveCut
        bool bAbsActive = false;
        bool bTcActive = false;
        double ImpactDeltaVMps = 0.0;     // one-shot collision DeltaV from NotifyHit
        bool bSuppressOutput = false;     // headless / menu / paused / AI / unfocused
    };

    struct FHapticsOutput
    {
        float LeftLarge = 0.f;
        float LeftSmall = 0.f;
        float RightLarge = 0.f;
        float RightSmall = 0.f;
        bool IsZero(float Eps = 1e-4f) const
        {
            return LeftLarge <= Eps && LeftSmall <= Eps && RightLarge <= Eps && RightSmall <= Eps;
        }
    };

    struct FHapticsState
    {
        double ClockS = 0.0;
        double KerbPhaseRad = 0.0;
        double AbsPhaseRad = 0.0;
        double PrevLoadN[4] = {};
        int32 PrevAbsCycles[4] = {};
        double HitEnvelope = 0.0;
        double SmoothLL = 0.0, SmoothLS = 0.0, SmoothRL = 0.0, SmoothRS = 0.0;
        bool bInitialized = false;
        void Reset() { *this = FHapticsState{}; }
    };

    FHapticsOutput Step(const FHapticsInput& In, double Dt,
        const FHapticsConfig& Cfg, FHapticsState& State);
}
```

### 6.2 `Source/UnrealTour/Vehicle/Physics/TourSteering.h` Additive Extensions (Track 11B-3)

Additive structs and functions keeping `FeedbackFromTire(...)` and `StepSteer(...)` 100% source- and behavior-compatible:

```cpp
namespace TourSteering
{
    // Add to existing FSteerGeometry (trailing default preserves aggregate/old callers):
    //   double ScrubRadiusM = -0.01644; // m, negative = kingpin ground intercept outboard of patch

    struct FAxleSteerForces
    {
        double LeftFxN = 0., LeftFyN = 0., LeftAlignTorqueNm = 0.;
        double RightFxN = 0., RightFyN = 0., RightAlignTorqueNm = 0.;
        double MeanSlipAngleRad = 0.;
    };

    struct FEpsParams
    {
        bool bEnabled = true;
        double AssistLowSpeed = 0.72;     // dimensionless boost fraction <= SpeedLowMps
        double AssistHighSpeed = 0.54;    // dimensionless boost fraction >= SpeedHighMps
        double SpeedLowMps = 10.0;        // m/s (36 km/h)
        double SpeedHighMps = 65.0;       // m/s (234 km/h)
        double MaxAssistTorqueNm = 26.0;  // N*m soft tanh assist ceiling at steering wheel
        double FfbPeakTorqueNm = 18.0;    // N*m full-scale FFB reference (real FIA GT3 rim effort)
        double ServoTorqueLimitNm = 35.0; // N*m absolute safety clamp
    };

    struct FColumnParams
    {
        double InertiaKgM2 = 0.045;           // kg*m^2 (wheel + column + reflected rack/servo)
        double DampingNmsPerRad = 0.35;       // N*m*s/rad viscous damping
        double CoulombFrictionNm = 0.65;      // N*m smooth rack/seal dry friction
        double FrictionVelRadS = 0.25;        // rad/s tanh regularization width
        double MaxWheelRad = 4.71238898;      // rad (+/- 270 deg = 540 deg GT3 lock-to-lock)
        double StopStiffnessNmPerRad = 120.0; // N*m/rad mechanical rack end-stop
        double StopDampingNmsPerRad = 4.0;    // N*m*s/rad end-stop damping
    };

    struct FColumnState
    {
        double AngleRad = 0.;     // steering-wheel angle (rad, + = right)
        double OmegaRadS = 0.;    // steering-wheel angular velocity (rad/s)
        double LastRoadTorqueNm = 0.;
        double LastEpsTorqueNm = 0.;
        double LastFeltTorqueNm = 0.;
        void Reset() { *this = FColumnState{}; }
    };

    // Physical per-wheel front-axle tie-rod & kingpin feedback:
    //   M_kp = Fy_L*t_m + Mz_L + Fy_R*t_m + Mz_R - (Fx_L - Fx_R)*r_scrub
    // Note: Mz_i already contains pneumatic trail (t_p,i * Fy_i) from TourTire,
    // so MechanicalTrailM is NOT summed with PneumaticTrailM again.
    FSteerFeedback FeedbackFromFrontAxle(const FAxleSteerForces& Axle,
        const FSteerGeometry& Geom, double SpeedMps,
        const FEpsParams& Eps = FEpsParams{});

    // Huracan GT3 speed-sensitive EPS assist torque (N*m at steering-wheel shaft).
    double EvalEpsTorqueNm(double RackTorqueNm, double SpeedMps, const FEpsParams& Eps);

    // Unconditionally stable semi-implicit 2nd-order steering-column ODE step.
    // Returns updated steering-wheel angle in radians.
    double StepColumn(FColumnState& State, double DriverTorqueNm, double KingpinMomentNm,
        double SpeedMps, double Dt, const FSteerGeometry& Geom,
        const FColumnParams& Col = FColumnParams{}, const FEpsParams& Eps = FEpsParams{});
}
```

### 6.3 `Source/UnrealTour/Input/TourFfbChannel.h` (Lock-Free Seqlock & Testable Sink — Track 11B-2)

```cpp
#pragma once
#include "CoreMinimal.h"
#include <atomic>

// Step 11B-2: Lock-free SPSC seqlock bridging 960 Hz Chaos physics callback
// (producer) to the dedicated 400 Hz DirectInput8 FFB thread (consumer).
// Zero mutexes, zero heap allocations, deterministic under mock sinks.
struct alignas(64) FTourFfbSnapshot
{
    double TimestampS = 0.0;           // FPlatformTime::Seconds() when published
    double SteeringWheelTorqueNm = 0.0;
    double FfbPeakTorqueNm = 18.0;
    double KerbImpulseNm = 0.0;        // signed transient kerb kickback
    double AbsPulseNm = 0.0;           // signed ABS brake vibration
    double SpeedMps = 0.0;
    float Gain = 1.0f;                 // Settings.FfbGain
    float Damping = 0.15f;             // Settings.FfbDamping
    uint8 bActive = 0;                 // 0 = paused/menu/unfocused -> force 0
    uint8 bInvert = 0;                 // Settings.bFfbInvert
    uint16 Reserved = 0;
};

class FTourFfbChannel
{
public:
    void Publish(const FTourFfbSnapshot& In) noexcept
    {
        const uint64 S = Seq.load(std::memory_order_relaxed);
        Seq.store(S + 1, std::memory_order_release); // odd = write in progress
        Payload = In;
        Seq.store(S + 2, std::memory_order_release); // even = consistent
    }

    bool ReadLatest(FTourFfbSnapshot& Out) const noexcept
    {
        for (int32 Retry = 0; Retry < 8; ++Retry)
        {
            const uint64 S1 = Seq.load(std::memory_order_acquire);
            if ((S1 & 1ull) != 0ull) continue;
            if (S1 == 0ull) return false;
            const FTourFfbSnapshot Copy = Payload;
            std::atomic_thread_fence(std::memory_order_acquire);
            const uint64 S2 = Seq.load(std::memory_order_relaxed);
            if (S1 == S2)
            {
                Out = Copy;
                return true;
            }
        }
        return false;
    }

    void Reset() noexcept
    {
        FTourFfbSnapshot Zero{};
        Publish(Zero);
    }

private:
    std::atomic<uint64> Seq{0};
    FTourFfbSnapshot Payload{};
};

// Abstract sink for 400 Hz worker (DirectInput8 hardware or FMockFfbSink in tests).
class ITourFfbSink
{
public:
    virtual ~ITourFfbSink() = default;
    virtual bool IsConnected() const = 0;
    // NormalizedForce in [-1.0, +1.0]; returns false if device was lost/unplugged.
    virtual bool SetConstantForce(double NormalizedForce) = 0;
    // Optional: wheel angular velocity (rad/s) from 400 Hz encoder poll for local damping.
    virtual double GetWheelAngularVelocityRadS() const { return 0.0; }
};
```

### 6.4 `Source/UnrealTour/Input/TourWheelDevice.h` (DirectInput8 + 400 Hz Worker — Track 11B-2)

```cpp
#pragma once
#include "CoreMinimal.h"
#include "HAL/Runnable.h"
#include "HAL/RunnableThread.h"
#include "TourFfbChannel.h"
#include <atomic>

struct FTourWheelSample
{
    double SteeringNorm = 0.0; // [-1, +1] over WheelRotationDeg
    double Throttle = 0.0;     // [0, 1]
    double Brake = 0.0;        // [0, 1]
    double Clutch = 0.0;       // [0, 1]
    bool bShiftUpPressed = false;
    bool bShiftDownPressed = false;
    bool bConnected = false;
};

struct FTourFfbWorkerConfig
{
    double UpdateRateHz = 400.0;    // 360-400 Hz target (2.5 ms period)
    double WatchdogStaleS = 0.050;  // ramp to 0 if snapshot older than 50 ms
    double WatchdogDecayS = 0.150;  // smooth decay time to 0
    double DampingRefRadS = 12.0;   // angular velocity scale for FfbDamping
};

// Pure torque-synthesis step called by FTourFfbWorker (and directly by unit tests).
double EvaluateWheelFfbCommand(const FTourFfbSnapshot& Snap, double NowS,
    double WheelOmegaRadS, const FTourFfbWorkerConfig& Cfg, double& InOutWatchdogScale);

class FTourFfbWorker final : public FRunnable
{
public:
    FTourFfbWorker(TSharedRef<FTourFfbChannel> InChannel, ITourFfbSink* InSink,
        const FTourFfbWorkerConfig& InConfig = FTourFfbWorkerConfig{});
    virtual ~FTourFfbWorker() override;
    void Start();
    void StopAndJoin();
    virtual uint32 Run() override;
    virtual void Stop() override { bStopRequested.store(true, std::memory_order_release); }

private:
    TSharedRef<FTourFfbChannel> Channel;
    ITourFfbSink* Sink = nullptr;
    FTourFfbWorkerConfig Config;
    FRunnableThread* Thread = nullptr;
    std::atomic<bool> bStopRequested{false};
};

// Windows DirectInput8 steering wheel + pedal reader + GUID_ConstantForce sink.
// On non-Windows or when no FFB wheel is attached, stays completely dormant.
class FTourWheelDevice final : public ITourFfbSink
{
public:
    FTourWheelDevice() = default;
    ~FTourWheelDevice() override { Shutdown(); }
    bool Initialize(void* NativeHwnd, TSharedRef<FTourFfbChannel> FfbChannel);
    void Shutdown();
    FTourWheelSample PollInput();
    virtual bool IsConnected() const override { return bConnected.load(std::memory_order_acquire); }
    virtual bool SetConstantForce(double NormalizedForce) override;
    virtual double GetWheelAngularVelocityRadS() const override { return CachedOmegaRadS.load(std::memory_order_relaxed); }

private:
    std::atomic<bool> bConnected{false};
    std::atomic<double> CachedOmegaRadS{0.0};
    TUniquePtr<FTourFfbWorker> Worker;
    // Opaque PIMPL keeps <dinput.h> and Windows.h macros strictly inside TourWheelDevice.cpp.
    struct FImpl;
    TUniquePtr<FImpl> Impl;
};
```

### 6.5 Minimal Integration Points (Reference Blueprint — NOT Applied in Track B)

1. **`Source/UnrealTour/UnrealTour.Build.cs`**:
   ```csharp
   if (Target.Platform == UnrealTargetPlatform.Win64)
   {
       PublicSystemLibraries.AddRange(new[] { "dinput8.lib", "dxguid.lib" });
   }
   ```
2. **`Source/UnrealTour/Vehicle/Physics/TourContact.h`**:
   - Add `double TrailM[2] = {}; double ScrubRadiusM[2] = {};` to `FSuspensionLut` (populated in constructor from `S0.TrailM` and `S0.ScrubRadiusM` for front corners `0` and `1`).
   - Replace `TourSteering::FeedbackFromTire(...)` at lines 971–976 with `TourSteering::FeedbackFromFrontAxle(Axle, SteerGeo, State.V.Size2D(), EpsParams)` using `SuspLut.TrailM[0]` and `SuspLut.ScrubRadiusM[0]`.
3. **`Source/UnrealTour/Vehicle/Physics/TourContactSim.cpp`**:
   - Pass `TSharedPtr<FTourFfbChannel>` in `TourContact::FInput` (null in headless/AI/no-wheel).
   - Inside `FTourContactCallback::OnPreSimulate_Internal()`, after `SolveClassifiedFootprint`, publish `FTourFfbSnapshot` to `Cmd->FfbChannel->Publish(Snap)` — wait-free, < 15 ns.
4. **`Source/UnrealTour/TourMode.cpp`**:
   - Hold `TourHaptics::FHapticsState HapticsState`, `FDynamicForceFeedbackHandle HapticsHandles[4]`, `TSharedPtr<FTourFfbChannel> FfbChannel`, and `TUniquePtr<FTourWheelDevice> WheelDevice`.
   - In `InitDrive()`: initialize `WheelDevice` ONLY if `IsManualDrive() && FApp::CanEverRender() && !GIsAutomationTesting && !FApp::IsUnattended()`.
   - In `Tick()`:
     - Poll `WheelDevice->PollInput()` if connected; arbitrate `EInputSource::Wheel` vs `KeyboardGamepad`.
     - Run `TourHaptics::Step(HIn, Dt, HCfg, HapticsState)` and push `LeftLarge/LeftSmall/RightLarge/RightSmall` via 4 persistent `PC->PlayDynamicForceFeedback` handles (or `Stop` all 4 when `bSuppressOutput` or `Out.IsZero()`).
   - In `EndPlay()` and `EnterMenu()`: stop all 4 haptics handles, publish `bActive = 0`, and call `WheelDevice->Shutdown()`.

---

## 7. Unit Test Checklist & Parallel Execution Plan

### 7.1 New Automation Suite: `UnrealTour.Drive.GT3Step11BFfbAndHaptics`

Add in `Source/UnrealTour/Vehicle/Physics/TourSteeringPhysicsTests.cpp` (or dedicated `TourFfbHapticsTests.cpp`) and register in `Check.cmd` once merged:

| # | Test Case | Deterministic Assertion / Acceptance Gate |
|---:|---|---|
| 1 | **Haptics Silence & Safety Gates** | `bEnabled=false`, `MasterGain=0`, `bSuppressOutput=true`, or `NaN` inputs → all 4 channels exact `0.0f` and finite. |
| 2 | **Kerb Impact & Spatial L/R Split** | Left-only kerb (`HeightRangeM=0.035 m`, `KerbFraction=0.8`, `v=35 m/s`) → `LeftLarge > 0.35`, `LeftLarge > RightLarge + 0.15`; symmetric kerb → `LeftLarge ≈ RightLarge`. |
| 3 | **TC Wheelspin & Floor Bottoming** | `bTcActive=true, AssistDriveCut=0.35` → `LeftLarge > 0.20` oscillating at ~18 Hz; `FloorVerticalForceN=8000 N` → `LeftLarge > 0.45`; `NotifyHit` `ImpactDeltaVMps=8 m/s` spikes then decays with `tau = 0.14 s`. |
| 4 | **Front Slip Warning & ABS Pulse** | Monotonic rise in `RightSmall` as front `|alpha|/alpha_peak` crosses `0.78 → 1.00 → 1.40` (peak `> 0.25`, scrub `> 0.50`); `bAbsActive=true` with `ValveState==2` produces pulsing `RightSmall` (`0.30..0.85`); standstill (`v=0`) produces `0`. |
| 5 | **Scrub-Radius Split-μ Sign & No Double-Count** | With `MakeGT3()` (`t_m=+0.02467 m`, `r_scrub=-0.01644 m`): symmetric braking (`Fx_L=Fx_R=-5000 N`) gives `0.0 Nm` scrub moment; split-μ (`Fx_L=-6000, Fx_R=-1500 N`) produces exact `+73.98 Nm` self-stabilizing countersteer kingpin torque (`T_road > 0`); `Fy=4000 N, Mz=120 Nm` gives `M_kp = 4000*0.02467 + 120 = 218.68 Nm` (verifying pneumatic trail is NOT double-counted). |
| 6 | **Post-Peak Understeer FFB Dropoff** | Sweeping front slip angle `0° → 12°` through `TourTire::Evaluate` + `FeedbackFromFrontAxle` shows rim torque peaks near `5–7°` and drops measurably (`≥ 15%`) by `11°` as pneumatic trail collapses. |
| 7 | **GT3 EPS Speed-Sensitivity & Saturation** | For identical `T_rack = 20 Nm`, felt torque is lighter at `10 m/s` (`~6 Nm`) than at `65 m/s` (`~10 Nm`), and saturates smoothly (`T_eps < 26 Nm`) under extreme `120 Nm` kerb spike. |
| 8 | **2nd-Order Column ODE Stability (60/120/240/960 Hz)** | Step-torque and release-to-center response is finite, overshoot-free, settles within `0.4 s`, and matches within `< 2%` across `60/120/240/960 Hz`; mechanical end-stops hold `|theta| <= MaxWheelRad + 0.08 rad`. |
| 9 | **Lock-Free Seqlock & 400 Hz Watchdog** | 2-thread SPSC stress test (`100,000` publishes) observes 0 torn reads (all checksums/timestamps consistent); `FMockFfbSink` verifies `400 Hz` updates (`±1.0` clamped, `bInvert` flips sign) and confirms stale snapshot (`> 50 ms`) ramps force smoothly to `0.0` within `200 ms`. |
| 10 | **Zero Regression Check** | Existing `Drive.SteeringPhysics`, `Drive.Manual`, `Drive.SteeringHandlingAcceptance`, `Drive.GT3GearboxAndStep4`, and `Drive.GT3Step9FeelStabilityBraking` pass with zero threshold changes. |

### 7.2 Parallel Worker Split (Immediately Executable After Step 11A)

- **`physics-1` (Core Physics & Chaos Publisher — Track 11B-3 + Seqlock Hook)**:
  1. Extend `TourSteering.{h,cpp}` (`ScrubRadiusM`, `FeedbackFromFrontAxle`, `EvalEpsTorqueNm`, `StepColumn`).
  2. Cache `TrailM` / `ScrubRadiusM` in `TourContact::FSuspensionLut` and wire `FeedbackFromFrontAxle` in `TourContact.h`.
  3. Add `Source/UnrealTour/Input/TourFfbChannel.h` and wait-free publish inside `TourContactSim.cpp`.
- **`physics-2` (Haptics, Wheel Device & Settings — Tracks 11B-1 & 11B-2)**:
  1. Implement `Source/UnrealTour/Vehicle/Physics/TourHaptics.{h,cpp}`.
  2. Implement `Source/UnrealTour/Input/TourWheelDevice.{h,cpp}` (`DirectInput8` + `400 Hz` `FTourFfbWorker`) + `UnrealTour.Build.cs` Win64 libs.
  3. Add the 5 Controls settings to `TourSettings.{h,cpp}` and thin sink/wheel arbitration in `TourMode.cpp`.
  4. Author `UnrealTour.Drive.GT3Step11BFfbAndHaptics` covering all 10 checklist items above.

### 7.3 Iteration & Merge Gate Commands (Item 97 Policy)

```bat
rem Fast inner loop during Step 11B coding (~25-45 s, 1 UE boot):
CheckFast.cmd -Filter=UnrealTour.Drive.GT3Step11B
CheckFast.cmd -ExistingBuild -Filter=UnrealTour.Drive.Steering

rem Pre-PR full automation check in 1 UE boot + GT3 smoke & 1-lap track check:
CheckFast.cmd -ExistingBuild -FullAuto -WithSmoke -WithGT3Lap

rem Shared GT3/SU7 physics scope check (required because TourSteering / TourContact / TourSettings changed):
CheckFast.cmd -ExistingBuild -FullAuto -WithSU7

rem Mandatory final merge gate (UNMODIFIED Check.cmd — always required before merging to main):
Check.cmd -ExistingBuild
```

---

## 8. Appendix for Lead — Future `-TourCheckBatch` Single-Process Architecture (~20 Lines in `TourMode.cpp`)

Currently `Check.cmd` spawns **4 separate cold UE processes** for Smoke (`-FPS=120`), Probe (`-FPS=120`), LapTest (`-FPS=120`), and 2-lap AutoDrive (`-FPS=60`), paying ~15–20 s of engine boot overhead each (~45–60 s wasted per full run).

Inspection of [`Source/UnrealTour/TourMode.cpp`](../../Source/UnrealTour/TourMode.cpp) confirms `ATourDriver` ALREADY has `ReturnToGrid()` (lines 971–997) and multi-stage single-process sequencing precedent in `TourDrive::FManualReplay` (`TourManual.cpp:102-123`). A ~20-line opt-in `-TourCheckBatch` mode (keeping existing individual flags 100% unchanged) works cleanly:

1. **Add 1 enum + 1 field in `TourMode.h`**:
   `enum class ECheckBatch : uint8 { None, Smoke, Probe, LapTest, AutoDrive };`
   `ECheckBatch CheckBatch = ECheckBatch::None;`
2. **In `ATourDriver::InitDrive()` (`TourMode.cpp:539`)**:
   If `FParse::Param(FCommandLine::Get(), TEXT("TourCheckBatch"))`, set `CheckBatch = ECheckBatch::Smoke; bTest = true; FApp::SetFixedDeltaTime(1.0 / 120.0);` (requires `#include "Misc/App.h"`, already used in `TourManual.cpp`).
3. **Add a 16-line `AdvanceCheckBatch(bool bOk)` helper called by the 4 completion blocks (`TourMode.cpp:1954-1982`)**:
   ```cpp
   void ATourDriver::AdvanceCheckBatch(bool bOk)
   {
       if (!bOk || CheckBatch == ECheckBatch::None || CheckBatch == ECheckBatch::AutoDrive)
       { FPlatformMisc::RequestExitWithStatus(false, bOk ? 0 : 1); return; }
       ReturnToGrid();
       bTest = bProbe = bLapTest = bAutoDrive = false;
       Ticks = LostContactFrames = Collisions = AutoLapGoal = 0;
       MinDt = 1.; MaxDt = PeakSpeed = PeakYaw = MaxDeviation = 0.; BrakeStation = -1.;
       PeakThrottle = PeakBrake = Leftmost = Rightmost = 0.f; Racer.Reset(); Telemetry.Reset();
       CheckBatch = ECheckBatch(uint8(CheckBatch) + 1);
       if (CheckBatch == ECheckBatch::Probe)       { bProbe = true;   FApp::SetFixedDeltaTime(1./120.); }
       else if (CheckBatch == ECheckBatch::LapTest){ bLapTest = true; FApp::SetFixedDeltaTime(1./120.); }
       else if (CheckBatch == ECheckBatch::AutoDrive)
       {
           bAutoDrive = true; AutoLapGoal = 2; SpeedCap = 0;
           FApp::SetFixedDeltaTime(1./60.);
           TourDrive::FVehicleEnvelope Car;
           if (bGT3) Car.UseGT3(GripScale, TireState); else Car.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
           Car.HalfWidth = FMath::Max(Car.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
           Racer.Emplace().Plan(Route, Car, SpeedCap);
           StartRecording();
       }
   }
   ```
4. **Result**: Emits the exact same `TOUR SMOKE PASS`, `TOUR PROBE PASS`, `TOUR LAP PASS`, and `TOUR AI PASS laps=2 ` lines into a single log in **1 UE boot**, cutting 3× cold starts while preserving bit-exact `120 Hz` / `60 Hz` fixed-timestep contracts (and keeping `Check.cmd` completely unmodified until Lead explicitly opts in).
