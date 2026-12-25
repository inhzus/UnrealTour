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
- `orca/gt3-vehicle` (GT3 vehicle package) remains on its own branch/worktree and will be integrated in Integration Pass 2.
