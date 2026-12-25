# Physics & UI Integration Pass 1 Results

Integration pass 1 merges the unified modern Settings + Main Menu UI (`orca/settings-page` @ `11fc739`) and Physics Program Step 3 driver-assist systems (`orca/physics-overhaul` @ `796c82f`) onto `main` (base `73e332d`), wires Step 3 CLI assist flags/aliases into `TourSettings` and `TourMode` precedence, and validates the combined build end-to-end.

> [!NOTE]
> `orca/gt3-vehicle` (GT3 vehicle work-in-progress) is intentionally excluded from this pass and will be integrated in Integration Pass 2.

## Merge Summary & Conflict Resolutions

- **Merged branches** (both based on `main` @ `73e332d`):
  1. `orca/settings-page` @ `11fc739` — unified graphite/white/amber Canvas UI kit (`TourDisplayMenu.h`), Settings screen (`TourSettings.*`, `TourSettingsTests.cpp`, `TourSettingsUiTests.cpp`), Main Menu (`Source/UnrealTour/Menu/*`, `Menu.cmd`, `-TourMenu`), persistent `Saved/UserSettings.ini` / `Saved/Config/MainMenu.ini`, docs and 45 captures.
  2. `orca/physics-overhaul` @ `796c82f` — Step 3 hybrid B0 wheel dynamics, per-wheel TC + rear torque vectoring, 5-mode ABS + per-wheel EBD trim, ESC sensor/preset extensions + pedal-0 ESC/ABS coordination, launch modes 0/1/2, mixed-surface/wet friction blending, 91-column telemetry append (400 power / 358 telemetry columns), 3 new tests, `Tools/DriverAssistBench.py` / `Tools/DriverAssistStudy.py`, docs and evidence.
- **Shared files & resolutions**:
  - `Check.cmd`: kept all editor automation tests from both branches (`Settings.Model`, `Settings.Apply`, `Menu.Config`, `Menu.Map`, `Menu.Registry`, `Menu.State`, and `Drive.DriverAssistControl`, `Drive.DriverAssistVehicle`, `Drive.DriverAssistContract`) alongside all prior tests.
  - `Source/UnrealTour/TourMode.cpp`: unified `BeginPlay` and `ReturnToGrid` physics initialization through `ApplyRuntimeSettings` / `ApplyPhysicsSettings` so `TourSettings`, `TourContactLegacy`, Step 3 CLI assist overrides, initial `Powertrain` ABS/EBD HUD state (`AbsMode`, `AbsLevel`, `bEbdEnabled`), and `TOUR assists ...` startup logging all stay synchronized across startup, live Settings UI edits, and grid resets.
  - `Source/UnrealTour/TourDisplay.h` & `Source/UnrealTour/TourDisplay.cpp`: auto-merged cleanly, preserving both the unified Settings/Main Menu Canvas overlay and Step 3 HUD indicators (`ABS/ABS*/ABS OFF/ASSIST/TC/ESC/TV/LAUNCH/LOCK`).

## CLI & Settings Precedence Wiring

- **`TourSettings.h` / `TourSettings.cpp`**:
  - Extended `FCliOverrides` and `ParseCommandLine` with all Step 3 CLI flags and settings-key aliases: `-TourDriveMode=` / `-TourAssistPreset=`, `-TourABS=` / `ABS=` / `-TourAbsMode=`, `-TourEBD=` / `EBD=` / `-TourEbdPerWheel=`, `-TourTC=` / `TC=`, `-TourESC=` / `ESC=`, `-TourVector=` / `Vector=`, `-TourLaunch=` / `Launch=` / `-TourLaunchMode=`, `-TourWetness=`, `-TourWheelDynamics=`, `-TourWheelSensor=`.
  - Updated `Resolve` so `defaults < saved < CLI` precedence applies Step 3 presets first and then explicit per-assist CLI overrides (while ignoring assist CLI overrides in `Compat` rollback mode and continuing to ignore saved files during deterministic tests unless `-TourUseUserSettings` / `-TourSettingsFile=` is set).
  - Updated `ApplyPhysics` to call `TourBrakeController::ResetState(..., Profile.InitialTempC)` for non-race brake modes (preserving `BrakeMode=wet -> bWetMode` and thermal init) and keep `Abs.Mode` synchronized with `Settings.bAbs` (`EAbsMode::Off` when toggled off, `EAbsMode::Default` when toggled back on from `Off`), without altering `FVehicleState::Reset()` defaults.
  - Added `ApplyCliAssistOverrides(Cli, Settings, State)` to apply non-UI Step 3 CLI extras (preset internals, `AbsMode`, `EbdPerWheel`, `LaunchMode`, `Wetness`, `WheelDynamics`, `WheelSensor`) while letting live Settings UI edits win and leaving `Compat` untouched.
- **`TourSettingsTests.cpp`**:
  - Added unit coverage for all Step 3 CLI flags/aliases, preset resolution, compat ignoring assist overrides, `BrakeMode=wet -> bWetMode`, `bAbs=false -> EAbsMode::Off`, live ABS-off overriding startup `AbsMode`, and `ApplyCliAssistOverrides`.

## Validation Results

All validation evidence is saved under `Saved/PhysicsIntegration/step3_ui/`.

### Build, Editor & ClientContext Automation

| Suite / Check | Result | Details |
|---|---|---|
| `Build.cmd` | PASS | Clean UnrealTourEditor Win64 Development build (0 errors) |
| `Check.cmd` Editor Automation | **59 / 59 PASS** | 0 failures (56 settings/menu/base + 3 Step 3 driver-assist tests) |
| `Check.cmd` Smoke | PASS | `contacts=4 pos=X=2924.326 Y=-9707.045 Z=49.979 speed=0.00` |
| `Check.cmd` Probe | PASS | `ticks=1261 maxKph=156.407 yawDegS=7.668 offsetM=1.593 brakeXM=62.033 contactLoss=0` |
| `Check.cmd` LapTest | PASS | `time=261.877 s station=0.2 m maxError=0.807 m contactLoss=0` |
| `Check.cmd` AutoDrive (active 2-lap, 60 Hz) | PASS | Lap 1 `138.536 s` (`maxKph=270.9`, `maxError=5.272 m`, `contactLoss=0`), Lap 2 `138.024 s` (`maxError=5.277 m`, `contactLoss=0`) |
| `UnrealTour.Settings.UI` (offscreen ClientContext) | PASS | `TOUR VERIFY SettingsUI PASS`, `Result={Success}` |
| `UnrealTour.Menu.Flow` (offscreen ClientContext, `-TourMenu`) | PASS | `TOUR VERIFY MenuFlow PASS` |
| Persistence + Step 3 CLI precedence smoke | PASS | Loaded `PrecedenceTest.ini` (`grip=0.850`, `road`, `ebd=0`, `esc=0.60`, `vector=0.50`, `launch=0`), CLI overrode `abs=1 abs_mode=weak tc=0.15 launch_mode=2 wet=1`, `TOUR SMOKE PASS` |
| `DriveAI` compat 1-lap (60 Hz) | PASS | `lap=1 time=144.933 s maxKph=274.7 maxError=5.412 m contactLoss=0` |
| `TourPhoto` (offscreen 1280x720) | PASS | Exit code 0 |

### Calibrated Straight-Line, Braking & Assist Benchmarks

- **`Tools/BrakeOwnerCheck.ps1 -SkipBuild -SkipAutomation`**: **11 / 11 gates PASS** (`straight_30Hz`, `straight_60Hz`, `straight_120Hz`, `straight_240Hz`, `straight_120Hz_compat`, `PhysicsBench.py`, `TestUltra.py` active + compat, `BrakeAnalysis.py` active + compat).
- **Active 120 Hz calibrated metrics** (exact baseline match):
  - `0-100 km/h`: **2.382016 s**
  - `0-200 km/h`: **5.865264 s**
  - `0-300 km/h`: **14.014610 s**
  - `400 m`: **9.253650 s** (`252.831 km/h`)
  - `Peak speed`: **361.837 km/h** (`361.836526 km/h`)
  - `300-100 m`: **186.0206 m**
  - `100-0 m`: **26.8965 m**
  - `Force identity max`: **0.002 N**
- **Compat 120 Hz rollback** (unchanged):
  - `0-100 km/h`: **2.388340 s**, `0-200 km/h`: **5.838764 s**, `400 m`: **9.245328 s**, `Peak`: **361.773 km/h**, `300-100 m`: **236.630 m**, `100-0 m`: **32.1676 m**.
- **`Tools/DriverAssistBench.py`**:
  - `--self-test`: **PASS (181 checks)**
  - Active 30/60/120/240 Hz rates: **PASS (321 passed, 0 failed)**
  - Variants (`--gates none` per variant): `compat`, `road` (`300-100=236.90 m`, `100-0=32.17 m`), `abs_off` (`300-100=221.63 m`, `100-0=32.67 m`), `tc_off` (`400m=9.2816 s`, `peak=360.67 km/h`), `wet` (`0-100=2.700 s`, `400m=9.560 s`, `300-100=238.15 m`, `100-0=34.83 m`) — all **PASS**.
- **`Tools/DriverAssistStudy.py --validate --fast`**: **PASS** (exit 0, 2.57 s).

### Force Graphs, Telemetry Alignment, Contact Geometry & Replay Determinism

- **`Tools/ForceGraphReport.py`**:
  - `straight120` (`power.csv`): **TOUR FORCE GRAPH PASS** (`cols=400`, `rows=9296`, `misaligned=0`, `force_identity max=0.0020 N`).
  - `race60` (`power.csv`): **TOUR FORCE GRAPH PASS** (`cols=400`, `rows=8313`, `misaligned=0`).
- **Telemetry column alignment & Step 1 loop ordering**:
  - `power.csv`: **400 columns**, `0` misaligned rows (Step 1 loop columns preserved at index 108, Step 3 91-column block appended).
  - `telemetry.csv`: **358 columns**, `0` misaligned rows (Step 1 loop columns preserved at index 66, Step 3 91-column block appended).
- **`Tools/Vehicle/CheckGround.ps1 -C4`**: **PASS** (exit 0; 30/60/120 Hz frames `969 / 1938 / 3876`, `errors=0`, `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`, sampling `skipped=0/64`).
- **Bit-identical replay determinism** (3 independent 120 Hz straight captures):
  - SHA-256 (`straight120`, `replay_a`, `replay_b`): `B9EB8D9359E0D36738A6D29CDCA75B0A83902E8010C1DB158A2D4FF260295ECF` (**100% bit-identical**).

## Known Limits & Next Pass

- Inherited Step 1 / Braking / Step 2 / Step 3 deliberate limits documented in `Docs/PhysicsOverhaulResults.md` and `Docs/PhysicsProgram/Step03-DriverAssists.md` remain unchanged (e.g., B0 calibrated authority vs B1 measured-slip force serving deferred to Step 4; road-mode thermal fade on multi-lap AutoDrive; interactive owner keyboard/gamepad A/B sign-off).

---

# Integration Pass 2 Results — Lamborghini Huracán GT3 + Unified Main Menu Wiring

Integration pass 2 merges `orca/gt3-vehicle` @ `5295324` (Lamborghini Huracán GT3, Iron Dames #83, CC BY 4.0 by toddeppe) onto `main` (Pass 1 head `76ed421`), wires GT3 directly into the unified graphite/white/amber Main Menu and live 3D showroom, and re-validates the complete combined stack.

## Merge Summary & Conflict Resolutions

- **Merged branch**: `orca/gt3-vehicle` @ `5295324` (39 LFS-tracked assets under `Content/Vehicle/GT3`, total **70.78 MiB**).
- **Conflict resolutions (6 files)**:
  - `Check.cmd`: preserved all 61 editor automation tests (59 from Pass 1 + `Drive.GT3Profile` + `Vehicle.GT3`).
  - `README.md`: kept both Settings / Main Menu documentation and GT3 car selection instructions, updated for Main Menu GT3 selection and `-TourCar=GT3` / `-TourVehicle=GT3`.
  - `Source/UnrealTour/TourDisplay.cpp`: kept both the active vehicle display name (`Y=214`) and `F1   SETTINGS` (`Y=228`) in the top-right HUD block.
  - `Source/UnrealTour/TourMode.h`: kept all Main Menu members alongside `Vehicle()` and `IsGT3()`.
  - `Source/UnrealTour/TourMode.cpp`: unified vehicle spawning (`SpawnActorDeferred<ATourCarBody>` with `SetRequestedVehicle`), GT3 profile application inside `ApplyPhysicsSettings` (always active physics, preserving Settings UI assist/brake toggles and Step 3 CLI overrides), deterministic test isolation of `MainMenu.ini` (matching `TourSettings`), `Car.UseGT3(...)` planner selection, `CameraScale` + `HeightOffsetCm` camera framing, and Step 3 HUD indicators + GT3 sequential gear/RPM.
  - `Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp`: preserved RWD driven-wheel mask (`bGT3 ? (I>=2) : true`) with all Step 3 assist inputs, zeroed regen torque for GT3 while retaining `AssistRegenScale` for SU7, placed the GT3 RWD V10 6-speed sequential block before Step 3 wheel rotational dynamics (using `WheelRadius` and populating `WheelDriveTorqueRequestNm` for GT3 rear wheels) so both SU7 and GT3 share the Step 3 wheel observer cleanly.

## GT3 ↔ Unified Main Menu Wiring

- **`TourCarBody.{h,cpp}`**: added `SetRequestedVehicle(const TourVehicleRegistry::FVehicleEntry*)` so both `ATourMenuStage` and `ATourDriver` can spawn any registered car dynamically (defaulting to `TourVehicleRegistry::Selected()`), and guarded `SetPaintVariant` to skip fixed-livery GT3 artwork.
- **`TourMenuModel.{h,cpp}`**: populated `TourMenu::Vehicles()` from `TourVehicleRegistry::All()` with **Xiaomi SU7 Ultra** (`su7-ultra`, default, 4 paints) and **Lamborghini Huracán GT3** (`huracan-gt3`, `470.7 kW`, `570 Nm`, `1300 kg`, `5.2L V10 RWD (6-spd)`, `Iron Dames #83`, CC BY 4.0 credit). Added `-TourCar=` CLI support alongside `-TourVehicle=` and registry alias resolution (`GT3`, `huracan`, `SU7`) in `ApplyConfig`.
- **`TourMenuStage.{h,cpp}`**: dynamically swaps the live 3D showroom `ATourCarBody` when switching between SU7 and GT3, adjusts showroom camera framing for `BodyCentreCm` / `CameraScale`, and skips paint overrides on GT3.
- **`TourMenuUI.cpp`**: shows combustion/GT3 technical specs (`Drivetrain`, `Peak power`, `Peak torque`, `Mass`, `Dimensions`, `Wheelbase`, `Finish`) on the Vehicle Details tab when `bCombustion` is true, keeping EV battery/SOC fields for SU7.
- **`TourMenuTests.cpp`**: extended `Menu.Registry`, `Menu.State`, and `Menu.Config` to cover two vehicles, GT3 specs/livery/credits, vehicle cycling, and `GT3` alias + `MainMenu.ini` persistence round-trips.

## Pass 2 Validation Results

Evidence is saved under `Saved/PhysicsIntegration/gt3_pass2/`.

| Suite / Check | Result | Details |
|---|---|---|
| `Build.cmd` | PASS | Clean UnrealTourEditor Win64 Development build (0 errors) |
| `Check.cmd` Editor Automation | **61 / 61 PASS** | 0 failures (59 Pass 1 + `Drive.GT3Profile` + `Vehicle.GT3`) |
| `Check.cmd` SU7 Smoke / Probe / LapTest / AutoDrive | PASS | Active 2-lap `138.536 s` / `138.024 s` (`contactLoss=0`, exact match to Pass 1) |
| `UnrealTour.Settings.UI` & `UnrealTour.Menu.Flow` | PASS | `TOUR VERIFY SettingsUI PASS` & `TOUR VERIFY MenuFlow PASS` |
| GT3 Smoke (`-TourCar=GT3`) | PASS | `TOUR SMOKE PASS contacts=4 pos=X=2079.360 Y=-9803.681 Z=49.993 speed=0.00` |
| GT3 2-lap AutoDrive (`-TourCar=GT3`, 60 Hz) | PASS | Lap 1 `142.871 s`, Lap 2 `139.766 s`, `maxKph=268.7`, `maxError=5.085 m`, `contactLoss=0` |
| GT3 120 Hz Straight (`-TourCar=GT3`) | Expected | `peakKph=288.867`, `drift_m=0.000`, `yaw_dps=0.0000`, `contactLoss=0` (SU7 >300 km/h test threshold does not apply to 289 km/h GT3) |
| GT3 Menu Showroom Capture (`-TourMenu -TourCar=GT3 -TourMenuCapture`) | PASS | Live Huracán GT3 Iron Dames #83 rendered on turntable; 9 screenshots captured (`Saved/MainMenu/*.png`) |
| `Tools/BrakeOwnerCheck.ps1` | **11 / 11 PASS** | Active 30/60/120/240 Hz + 120 Hz compat + `PhysicsBench.py` + `TestUltra.py` + `BrakeAnalysis.py` |
| `Tools/DriverAssistBench.py` & `DriverAssistStudy.py` | PASS | Self-test (181), active rates, compat, and `--validate --fast` all PASS |
| `Tools/ForceGraphReport.py` & CSV Alignment | PASS | `straight120` PASS (`400` power cols, `0` misaligned); `gt3_race60` (`400` power / `358` telemetry cols, `16959` rows, `0` misaligned) |
| `Tools/Vehicle/CheckGround.ps1 -C4` | PASS | `3072/3072`, `969 / 1938 / 3876` frames, `0` errors |
| Replay Determinism (120 Hz straight SHA-256) | **Bit-identical to Pass 1** | `B9EB8D9359E0D36738A6D29CDCA75B0A83902E8010C1DB158A2D4FF260295ECF` |

### Clean-Idle Performance Benchmarks (SU7 vs GT3)

| Benchmark | Resolution | SU7 Ultra | Huracán GT3 |
|---|---|---|---|
| Main Menu (`-TourMenuBench=5`) | 1920 × 1080 | **109.79 FPS** (`9.109 ms avg`, `12.399 ms p99`) | **106.00 FPS** (`9.434 ms avg`, `13.166 ms p99`) |
| Main Menu (`-TourMenuBench=5`) | 3840 × 2160 | **49.35 FPS** (`20.265 ms avg`, `23.527 ms p99`) | **48.48 FPS** (`20.628 ms avg`, `23.862 ms p99`) |
| Rendered Probe (10.5 s, uncapped) | 1600 × 900 | `1136 ticks` (~**108.2 FPS**, `contactLoss=0`) | `1102 ticks` (~**105.0 FPS**, `contactLoss=0`) |
| Rendered Probe (10.5 s, uncapped) | 3840 × 2160 | `473 ticks` (~**45.0 FPS**, `contactLoss=0`) | `474 ticks` (~**45.1 FPS**, `contactLoss=0`) |

### Known Limits (Pass 2)
- Single circuit (Silverstone 2024 GP); GT3 uses the shared synthesized racing-six audio voice driven by real V10 RPM/shifts; GT3 aero/gearing are estimated race parameters; no reverse gear; full 818,327-triangle GT3 geometry retained (`70.78 MiB` in Git LFS); inherited Step 1–3 physics limits unchanged.

