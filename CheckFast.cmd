@echo off
setlocal enabledelayedexpansion

rem ============================================================================
rem CheckFast.cmd - Owner-Approved Tiered Iteration Gate (Item 97)
rem ============================================================================
rem
rem OWNER-APPROVED TIERED VELOCITY POLICY (Item 97):
rem   1. Iteration Gate (this script: CheckFast.cmd)
rem      Fast developer/agent inner loop during Step implementation and tuning.
rem      Default mode builds (unless -ExistingBuild) and runs Automation tests
rem      for -Filter=UnrealTour.Drive. in ONE UnrealEditor-Cmd.exe launch
rem      (~20-45 s when binary is fresh), without paying the 4 extra UE cold
rem      boots of Smoke + Probe + LapTest + AutoDrive.
rem
rem   2. SU7 Scope Rule
rem      During Step iteration, only run full SU7 2-lap AutoDrive +
rem      DriverAssistBench (-WithSU7) when changes touch shared GT3/SU7 physics
rem      code paths:
rem        TourContact*, UltraDrive*, TourTire*, TourBrake*,
rem        TourSteering*, TourSettings*
rem      GT3-isolated changes only need Automation RunTests coverage for SU7
rem      (e.g. -Filter=UnrealTour.Drive. or -FullAuto) during iteration.
rem
rem   3. Mandatory Merge Gate (Check.cmd - UNMODIFIED)
rem      Full unmodified Check.cmd (all 56 required Automation tests + Smoke + Probe +
rem      LapTest + 2-lap AutoDrive) ALWAYS gates merging into main with zero
rem      loosened thresholds. Never bypass Check.cmd for merge sign-off.
rem
rem Future optimization note (for Lead - do not edit TourMode.cpp here):
rem   See Docs/PhysicsProgram/Step11B-FFB-Haptics-Plan.md (Section 8) for the
rem   ~20-line -TourCheckBatch single-process architecture to run Smoke, Probe,
rem   LapTest, and 2-lap AutoDrive in a single UE boot.
rem
rem USAGE:
rem   CheckFast.cmd [options]
rem
rem OPTIONS:
rem   -ExistingBuild      Skip Build.cmd when UnrealEditor-UnrealTour.dll is fresh.
rem   -Domain=<Team>      Domain-scoped test preset (Item 121):
rem                         Physics -> UnrealTour.Drive.
rem                         UI      -> UnrealTour.Menu.+UnrealTour.Settings.
rem                         Audio   -> UnrealTour.Audio.
rem                         Track   -> UnrealTour.Track.
rem                         AI      -> UnrealTour.Drive.Racing+UnrealTour.Drive.MultiCar+UnrealTour.Drive.BrakeCue+UnrealTour.Drive.TrackLimits
rem                         Perf    -> UnrealTour.PerfOverlay.+UnrealTour.Settings.
rem                       Note: Accepts both -Domain=UI and -Domain UI.
rem   -Filter=<Prefix>    Automation test prefix (default: UnrealTour.Drive.).
rem                       Examples: -Filter=UnrealTour.Drive.GT3
rem                                 -Filter=UnrealTour.
rem                       Note: In PowerShell, quote "-Filter=UnrealTour.Drive.GT3"
rem                       or pass -Filter UnrealTour.Drive.GT3 so PowerShell does
rem                       not split dots after =.
rem   -FullAuto           Shortcut: run ALL UnrealTour. Automation tests in one
rem                       UE launch and verify every Check.cmd test passed
rem                       (56 required tests, 0 failures), skipping the 4 extra
rem                       Smoke/Probe/LapTest/AutoDrive cold boots.
rem   -WithSmoke          Also run GT3 smoke (-TourSmoke -TourCar=GT3, 120 FPS).
rem   -WithGT3Lap         Also run 1-lap GT3 AutoDrive (-TourAI -TourCar=GT3
rem                       -TourAILaps=1, 60 FPS) for fast track verification.
rem   -WithSU7            Also run SU7 smoke + 2-lap SU7 AutoDrive (required
rem                       during iteration when shared GT3/SU7 physics changed).
rem   -WithGpuLock        Serialize Smoke/Lap/AutoDrive game stages through
rem                       Tools\WithGpuLock.ps1 (Global\UnrealTourGpuBench).
rem   -Track=<Circuit>    Circuit selector (Silverstone|Spa|Suzuka|Monza; default Silverstone).
rem   -DryRun             Print resolved stages and commands without running
rem                       Build.cmd or UnrealEditor-Cmd.exe.
rem   -Help / -h / /?     Show this usage banner and exit 0.
rem
rem EXAMPLES:
rem   CheckFast.cmd -ExistingBuild -Domain=Physics
rem   CheckFast.cmd -ExistingBuild -Domain=UI
rem   CheckFast.cmd -ExistingBuild -Domain=AI -WithSmoke -WithGpuLock
rem   CheckFast.cmd -ExistingBuild -Filter=UnrealTour.Drive.GT3
rem   CheckFast.cmd -ExistingBuild -FullAuto -WithSmoke
rem   CheckFast.cmd -Filter=UnrealTour.Drive. -WithGT3Lap
rem   CheckFast.cmd -ExistingBuild -FullAuto -WithSU7
rem ============================================================================

set "REPO_DIR=%~dp0"
cd /d "!REPO_DIR!"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
set "UE_CMD=%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
set "PROJECT_PATH=!REPO_DIR!UnrealTour.uproject"
set "LOG_DIR=!REPO_DIR!Saved\Logs"
set "GPU_LOCK_SCRIPT=!REPO_DIR!Tools\WithGpuLock.ps1"
if not defined UE-SharedDataCachePath if defined LOCALAPPDATA set "UE-SharedDataCachePath=%LOCALAPPDATA%\UnrealTour\SharedDDC"

rem --- Default headless test CPU priority (Item 285; override via TOUR_TEST_PRIORITY=Normal) ---
set "TEST_PRIORITY=BelowNormal"
if defined TOUR_TEST_PRIORITY set "TEST_PRIORITY=!TOUR_TEST_PRIORITY!"
set "TEST_PRIORITY_FLAG="
if /i "!TEST_PRIORITY!"=="BelowNormal" set "TEST_PRIORITY_FLAG=/BELOWNORMAL"
if /i "!TEST_PRIORITY!"=="Normal" set "TEST_PRIORITY_FLAG=/NORMAL"
if /i "!TEST_PRIORITY!"=="Idle" set "TEST_PRIORITY_FLAG=/LOW"
if /i "!TEST_PRIORITY!"=="Low" set "TEST_PRIORITY_FLAG=/LOW"
if /i "!TEST_PRIORITY!"=="AboveNormal" set "TEST_PRIORITY_FLAG=/ABOVENORMAL"
if /i "!TEST_PRIORITY!"=="High" set "TEST_PRIORITY_FLAG=/HIGH"
if not defined TEST_PRIORITY_FLAG (
    echo [CheckFast] WARNING: Unknown TOUR_TEST_PRIORITY="!TEST_PRIORITY!"; defaulting to BelowNormal.
    set "TEST_PRIORITY=BelowNormal"
    set "TEST_PRIORITY_FLAG=/BELOWNORMAL"
)

rem --- Default CLI flags ---
set "EXISTING_BUILD=0"
set "DOMAIN="
set "DOMAIN_FILTER="
set "FILTER=UnrealTour.Drive."
set "FILTER_EXPLICIT=0"
set "FULL_AUTO=0"
set "WITH_SMOKE=0"
set "WITH_GT3_LAP=0"
set "WITH_SU7=0"
set "WITH_GPU_LOCK=0"
set "TRACK=Silverstone"
set "TRACK_CLI="
set "TRACK_SUFFIX="
set "DRY_RUN=0"

rem --- Parse CLI arguments (handles -Filter=X, "-Filter=X", and -Filter X) ---
:parse_args
if "%~1"=="" goto args_done
set "ARG=%~1"
if /i "!ARG!"=="-Help" goto show_help
if /i "!ARG!"=="--help" goto show_help
if /i "!ARG!"=="-h" goto show_help
if /i "!ARG!"=="/?" goto show_help
if /i "!ARG!"=="-ExistingBuild" (
    set "EXISTING_BUILD=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-FullAuto" (
    set "FULL_AUTO=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-WithSmoke" (
    set "WITH_SMOKE=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-WithGT3Lap" (
    set "WITH_GT3_LAP=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-WithSU7" (
    set "WITH_SU7=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-WithGpuLock" (
    set "WITH_GPU_LOCK=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-DryRun" (
    set "DRY_RUN=1"
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-Track" goto parse_track_next
if /i "!ARG:~0,7!"=="-Track=" (
    set "TRACK_RAW=!ARG:~7!"
    call :resolve_track "!TRACK_RAW!"
    if errorlevel 1 exit /b 2
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-Domain" goto parse_domain_next
if /i "!ARG:~0,8!"=="-Domain=" (
    set "DOMAIN_RAW=!ARG:~8!"
    if "!DOMAIN_RAW!"=="" (
        echo [CheckFast] ERROR: -Domain= requires a team domain ^(Physics^|UI^|Audio^|Track^|AI^|Perf^).
        exit /b 2
    )
    call :resolve_domain "!DOMAIN_RAW!"
    if errorlevel 1 exit /b 2
    shift /1
    goto parse_args
)
if /i "!ARG!"=="-Filter" goto parse_filter_next
if /i "!ARG:~0,8!"=="-Filter=" (
    set "FILTER=!ARG:~8!"
    if "!FILTER!"=="" (
        echo [CheckFast] ERROR: -Filter= requires a non-empty test prefix.
        exit /b 2
    )
    set "FILTER_EXPLICIT=1"
    shift /1
    goto parse_args
)
echo [CheckFast] ERROR: Unknown option "!ARG!". Run CheckFast.cmd -Help for usage.
exit /b 2

:parse_domain_next
shift /1
if "%~1"=="" (
    echo [CheckFast] ERROR: -Domain requires a team domain ^(Physics^|UI^|Audio^|Track^|AI^|Perf^).
    exit /b 2
)
set "NEXT_ARG=%~1"
if "!NEXT_ARG:~0,1!"=="-" (
    echo [CheckFast] ERROR: -Domain requires a team domain value, got option "!NEXT_ARG!".
    exit /b 2
)
call :resolve_domain "!NEXT_ARG!"
if errorlevel 1 exit /b 2
shift /1
goto parse_args

:resolve_domain
set "D_IN=%~1"
if /i "!D_IN!"=="Physics" (
    set "DOMAIN=Physics"
    set "DOMAIN_FILTER=UnrealTour.Drive."
    exit /b 0
)
if /i "!D_IN!"=="UI" (
    set "DOMAIN=UI"
    set "DOMAIN_FILTER=UnrealTour.Menu.+UnrealTour.Settings."
    exit /b 0
)
if /i "!D_IN!"=="Audio" (
    set "DOMAIN=Audio"
    set "DOMAIN_FILTER=UnrealTour.Audio."
    exit /b 0
)
if /i "!D_IN!"=="Track" (
    set "DOMAIN=Track"
    set "DOMAIN_FILTER=UnrealTour.Track."
    exit /b 0
)
if /i "!D_IN!"=="AI" (
    set "DOMAIN=AI"
    set "DOMAIN_FILTER=UnrealTour.Drive.Racing+UnrealTour.Drive.MultiCar+UnrealTour.Drive.BrakeCue+UnrealTour.Drive.TrackLimits"
    exit /b 0
)
if /i "!D_IN!"=="Perf" (
    set "DOMAIN=Perf"
    set "DOMAIN_FILTER=UnrealTour.PerfOverlay.+UnrealTour.Settings."
    exit /b 0
)
echo [CheckFast] ERROR: Unknown -Domain="!D_IN!". Valid domains: Physics, UI, Audio, Track, AI, Perf.
exit /b 2

:parse_filter_next
shift /1
if "%~1"=="" (
    echo [CheckFast] ERROR: -Filter requires a non-empty test prefix.
    exit /b 2
)
set "NEXT_ARG=%~1"
if "!NEXT_ARG:~0,1!"=="-" (
    echo [CheckFast] ERROR: -Filter requires a test prefix value, got option "!NEXT_ARG!".
    exit /b 2
)
set "FILTER=!NEXT_ARG!"
set "FILTER_EXPLICIT=1"
shift /1
goto parse_args

:parse_track_next
shift /1
if "%~1"=="" (
    echo [CheckFast] ERROR: -Track requires a circuit name ^(Silverstone^|Spa^|Suzuka^|Monza^).
    exit /b 2
)
set "NEXT_ARG=%~1"
if "!NEXT_ARG:~0,1!"=="-" (
    echo [CheckFast] ERROR: -Track requires a circuit name, got option "!NEXT_ARG!".
    exit /b 2
)
call :resolve_track "!NEXT_ARG!"
if errorlevel 1 exit /b 2
shift /1
goto parse_args

:resolve_track
set "T_IN=%~1"
if /i "!T_IN!"=="Silverstone" (
    set "TRACK=Silverstone"
    set "TRACK_CLI="
    set "TRACK_SUFFIX="
    exit /b 0
)
if /i "!T_IN!"=="silverstone-2024-gp" (
    set "TRACK=Silverstone"
    set "TRACK_CLI="
    set "TRACK_SUFFIX="
    exit /b 0
)
if /i "!T_IN!"=="Spa" (
    set "TRACK=Spa"
    set "TRACK_CLI=-TourTrack=Spa "
    set "TRACK_SUFFIX=_Spa"
    exit /b 0
)
if /i "!T_IN!"=="spa-francorchamps-gp" (
    set "TRACK=Spa"
    set "TRACK_CLI=-TourTrack=Spa "
    set "TRACK_SUFFIX=_Spa"
    exit /b 0
)
if /i "!T_IN!"=="Suzuka" (
    set "TRACK=Suzuka"
    set "TRACK_CLI=-TourTrack=Suzuka "
    set "TRACK_SUFFIX=_Suzuka"
    exit /b 0
)
if /i "!T_IN!"=="suzuka-gp" (
    set "TRACK=Suzuka"
    set "TRACK_CLI=-TourTrack=Suzuka "
    set "TRACK_SUFFIX=_Suzuka"
    exit /b 0
)
if /i "!T_IN!"=="Monza" (
    set "TRACK=Monza"
    set "TRACK_CLI=-TourTrack=Monza "
    set "TRACK_SUFFIX=_Monza"
    exit /b 0
)
if /i "!T_IN!"=="monza-gp" (
    set "TRACK=Monza"
    set "TRACK_CLI=-TourTrack=Monza "
    set "TRACK_SUFFIX=_Monza"
    exit /b 0
)
echo [CheckFast] ERROR: Unknown -Track="!T_IN!". Valid circuits: Silverstone, Spa, Suzuka, Monza.
exit /b 2

:show_help
echo CheckFast.cmd - Owner-Approved Tiered Iteration Gate (Item 97 + Item 121)
echo.
echo Usage: CheckFast.cmd [-ExistingBuild] [-Domain=Team] [-Filter=Prefix] [-FullAuto] [-WithSmoke] [-WithGT3Lap] [-WithSU7] [-WithGpuLock] [-DryRun]
echo.
echo   -ExistingBuild      Skip Build.cmd when UnrealEditor-UnrealTour.dll is already fresh.
echo   -Domain=Team        Domain-scoped Automation test preset:
echo                         Physics : UnrealTour.Drive.
echo                         UI      : UnrealTour.Menu.+UnrealTour.Settings.
echo                         Audio   : UnrealTour.Audio.
echo                         Track   : UnrealTour.Track.
echo                         AI      : UnrealTour.Drive.Racing+UnrealTour.Drive.MultiCar+UnrealTour.Drive.BrakeCue+UnrealTour.Drive.TrackLimits
echo                         Perf    : UnrealTour.PerfOverlay.+UnrealTour.Settings.
echo   -Filter=Prefix      Automation test filter prefix (default: UnrealTour.Drive.).
echo   -FullAuto           Run ALL UnrealTour. Automation tests in 1 UE boot and verify all 56 Check.cmd required tests.
echo   -WithSmoke          Run GT3 smoke (-TourSmoke -TourCar=GT3 -FPS=120).
echo   -WithGT3Lap         Run 1-lap GT3 AutoDrive (-TourAI -TourCar=GT3 -TourAILaps=1 -FPS=60).
echo   -WithSU7            Run SU7 smoke + 2-lap SU7 AutoDrive (use when touching shared GT3/SU7 physics).
echo   -WithGpuLock        Wrap Smoke/Lap/AutoDrive game stages with Tools\WithGpuLock.ps1.
echo   -DryRun             Show resolved stages/commands without invoking Build.cmd or UnrealEditor-Cmd.exe.
echo.
echo Policy reminder: Full unmodified Check.cmd ALWAYS gates merging into main.
exit /b 0

:args_done
if not "!DOMAIN!"=="" (
    if "!FILTER_EXPLICIT!"=="1" (
        echo [CheckFast] NOTE: Explicit -Filter="!FILTER!" overrides -Domain=!DOMAIN!.
    ) else (
        set "FILTER=!DOMAIN_FILTER!"
    )
)
if "!FULL_AUTO!"=="1" (
    if "!FILTER_EXPLICIT!"=="1" (
        echo [CheckFast] NOTE: -FullAuto overrides -Filter="!FILTER!" to "UnrealTour."
    ) else if not "!DOMAIN!"=="" (
        echo [CheckFast] NOTE: -FullAuto overrides -Domain=!DOMAIN! ^("!FILTER!"^) to "UnrealTour."
    )
    set "FILTER=UnrealTour."
)

call :now_cs TOTAL_START_CS TOTAL_START_STR
echo ============================================================================
echo [CheckFast] START !TOTAL_START_STR!
echo [CheckFast] Repo           : !REPO_DIR!
echo [CheckFast] ExistingBuild  : !EXISTING_BUILD!   DryRun      : !DRY_RUN!
echo [CheckFast] Domain         : !DOMAIN!   FullAuto    : !FULL_AUTO!
echo [CheckFast] Filter         : !FILTER!   Track       : !TRACK!
echo [CheckFast] WithSmoke GT3  : !WITH_SMOKE!   WithGT3Lap  : !WITH_GT3_LAP!   WithSU7 : !WITH_SU7!   WithGpuLock : !WITH_GPU_LOCK!
echo [CheckFast] TestPriority   : !TEST_PRIORITY! ^(!TEST_PRIORITY_FLAG!^)
echo [CheckFast] SharedDDC      : !UE-SharedDataCachePath!
echo ============================================================================

if not "!DRY_RUN!"=="1" (
    if not exist "!LOG_DIR!" mkdir "!LOG_DIR!"
    if defined UE-SharedDataCachePath if not exist "!UE-SharedDataCachePath!" mkdir "!UE-SharedDataCachePath!" >nul 2>&1
)

rem ----------------------------------------------------------------------------
rem Stage 1: Build (skipped if -ExistingBuild)
rem ----------------------------------------------------------------------------
if "!EXISTING_BUILD!"=="0" (
    call :now_cs STAGE_START_CS STAGE_START_STR
    echo [CheckFast] [Stage: Build] START !STAGE_START_STR!
    if "!DRY_RUN!"=="1" (
        echo [CheckFast] [DryRun] call "!REPO_DIR!Build.cmd"
    ) else (
        call "!REPO_DIR!Build.cmd"
        if errorlevel 1 (
            call :fail_stage "Build" "!STAGE_START_CS!" "Build.cmd returned non-zero exit code"
            exit /b 1
        )
    )
    call :end_stage "Build" "!STAGE_START_CS!"
) else (
    echo [CheckFast] [Stage: Build] SKIPPED [-ExistingBuild]
)

if not "!DRY_RUN!"=="1" (
    if not exist "!REPO_DIR!Binaries\Win64\UnrealEditor-UnrealTour.dll" (
        echo [CheckFast] ERROR: Missing "!REPO_DIR!Binaries\Win64\UnrealEditor-UnrealTour.dll". Run without -ExistingBuild.
        exit /b 1
    )
    if not exist "!UE_CMD!" (
        echo [CheckFast] ERROR: UnrealEditor-Cmd.exe not found at "!UE_CMD!". Set UE_ROOT and retry.
        exit /b 1
    )
)

rem ----------------------------------------------------------------------------
rem Stage 2: Automation RunTests (single UE launch)
rem ----------------------------------------------------------------------------
set "AUTO_LOG=!LOG_DIR!\CheckFast_Automated.log"
call :now_cs STAGE_START_CS STAGE_START_STR
echo [CheckFast] [Stage: Automation !FILTER!] START !STAGE_START_STR!
if "!DRY_RUN!"=="1" (
    echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests !FILTER!;Quit" -TestExit="Automation Test Queue Empty" -abslog="!AUTO_LOG!"
) else (
    if exist "!AUTO_LOG!" del /f /q "!AUTO_LOG!" >nul 2>&1
    start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests !FILTER!;Quit" -TestExit="Automation Test Queue Empty" -abslog="!AUTO_LOG!"
    if errorlevel 1 (
        call :fail_stage "Automation !FILTER!" "!STAGE_START_CS!" "UnrealEditor-Cmd.exe exited non-zero - see !AUTO_LOG!"
        exit /b 1
    )
    if not exist "!AUTO_LOG!" (
        call :fail_stage "Automation !FILTER!" "!STAGE_START_CS!" "Automation log not produced at !AUTO_LOG!"
        exit /b 1
    )

    set "PASS_COUNT=0"
    set "FAIL_COUNT=0"
    for /f %%C in ('findstr /i /c:"Test Completed. Result={Success}" "!AUTO_LOG!" ^| find /c /v ""') do set "PASS_COUNT=%%C"
    for /f %%C in ('findstr /i /c:"Test Completed. Result={" "!AUTO_LOG!" ^| findstr /i /v /c:"Result={Success}" ^| find /c /v ""') do set "FAIL_COUNT=%%C"

    echo [CheckFast] Automation summary: !PASS_COUNT! passed, !FAIL_COUNT! failed [filter=!FILTER!]
    if "!PASS_COUNT!"=="0" (
        call :fail_stage "Automation !FILTER!" "!STAGE_START_CS!" "0 tests matched filter !FILTER! - verify test prefix"
        exit /b 1
    )
    if !FAIL_COUNT! GTR 0 (
        echo [CheckFast] Failed tests:
        findstr /i /c:"Test Completed. Result={" "!AUTO_LOG!" | findstr /i /v /c:"Result={Success}"
        call :fail_stage "Automation !FILTER!" "!STAGE_START_CS!" "!FAIL_COUNT! Automation test failures - see !AUTO_LOG!"
        exit /b 1
    )

    if "!FULL_AUTO!"=="1" (
        set "REQ_MISSING=0"
        for %%T in (Audio.Bench Audio.Drive Audio.SampleBankAndProfiles Camera.Look Camera.Response Display.Telemetry Drive.GripAndTiming Drive.TrackLimits Drive.Manual Drive.ProductionUltra Drive.RacingPlan Drive.RacingAI Drive.MultiCarAI Drive.BrakeCueSynergy Drive.ActiveDefaults Drive.DriverAssistControl Drive.DriverAssistVehicle Drive.DriverAssistContract Drive.GT3GearboxAndStep4 Drive.SteeringHandlingAcceptance Drive.GT3LimitAndTransients Drive.GT3Step11ABugFixes Drive.GT3Phase2ASmoothDrivetrain Drive.Step11BHapticsAndSteering Drive.Step11BFfbPipeline Drive.Step12RoadRoughness Drive.Step12UnsprungAndDamping Drive.Step13TireMF62 Drive.Step13TireIntegration Drive.GT3Profile Drive.BrakeHardware Drive.BrakeThermal Drive.BrakeController Drive.BrakeDrivetrain Drive.BrakeAero Drive.BrakeGrip Drive.BrakeModes Drive.BrakeSurface Drive.BrakePlanner Drive.BrakeStopSuite Drive.BrakeOverhaul Drive.BrakeBench Drive.BrakeIntegration Drive.BrakeRobustness Drive.BrakeTelemetry Settings.Model Settings.Apply Menu.Config Menu.Map Menu.Registry Menu.State Track.Circuit Track.BarrierCollisions Track.KerbsAndGrass Vehicle.Geometry Vehicle.GT3) do (
            findstr /i /c:"Test Completed. Result={Success}" "!AUTO_LOG!" | findstr /i /c:"Path={UnrealTour.%%T}" >nul
            if errorlevel 1 (
                echo [CheckFast] MISSING/FAILED Check.cmd required test: UnrealTour.%%T
                set /a "REQ_MISSING+=1"
            )
        )
        if !REQ_MISSING! GTR 0 (
            call :fail_stage "Automation -FullAuto" "!STAGE_START_CS!" "!REQ_MISSING! Check.cmd required test failures"
            exit /b 1
        )
        echo [CheckFast] -FullAuto verified all 56 Check.cmd required Automation tests passed.
    )
)
call :end_stage "Automation !FILTER!" "!STAGE_START_CS!"

rem ----------------------------------------------------------------------------
rem Stage 3 (Optional): GT3 Smoke (-WithSmoke)
rem ----------------------------------------------------------------------------
if "!WITH_SMOKE!"=="1" (
    set "SMOKE_GT3_LOG=!LOG_DIR!\CheckFast_Smoke_GT3!TRACK_SUFFIX!.log"
    call :now_cs STAGE_START_CS STAGE_START_STR
    echo [CheckFast] [Stage: GT3 Smoke] START !STAGE_START_STR!
    if "!DRY_RUN!"=="1" (
        if "!WITH_GPU_LOCK!"=="1" (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -TourCar=GT3 -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_GT3_LOG!"
        ) else (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -TourCar=GT3 -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_GT3_LOG!"
        )
    ) else (
        if exist "!SMOKE_GT3_LOG!" del /f /q "!SMOKE_GT3_LOG!" >nul 2>&1
        if "!WITH_GPU_LOCK!"=="1" (
            start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -TourCar=GT3 -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_GT3_LOG!"
        ) else (
            start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -TourCar=GT3 -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_GT3_LOG!"
        )
        if errorlevel 1 (
            call :fail_stage "GT3 Smoke" "!STAGE_START_CS!" "UnrealEditor-Cmd.exe exited non-zero - see !SMOKE_GT3_LOG!"
            exit /b 1
        )
        findstr /c:"TOUR SMOKE PASS" "!SMOKE_GT3_LOG!"
        if errorlevel 1 (
            call :fail_stage "GT3 Smoke" "!STAGE_START_CS!" "TOUR SMOKE PASS not found in !SMOKE_GT3_LOG!"
            exit /b 1
        )
    )
    call :end_stage "GT3 Smoke" "!STAGE_START_CS!"
)

rem ----------------------------------------------------------------------------
rem Stage 4 (Optional): GT3 1-Lap AutoDrive (-WithGT3Lap)
rem ----------------------------------------------------------------------------
if "!WITH_GT3_LAP!"=="1" (
    set "LAP_GT3_LOG=!LOG_DIR!\CheckFast_Lap_GT3!TRACK_SUFFIX!.log"
    call :now_cs STAGE_START_CS STAGE_START_STR
    echo [CheckFast] [Stage: GT3 1-Lap AI] START !STAGE_START_STR!
    if "!DRY_RUN!"=="1" (
        if "!WITH_GPU_LOCK!"=="1" (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourCar=GT3 -TourAILaps=1 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!LAP_GT3_LOG!"
        ) else (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourCar=GT3 -TourAILaps=1 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!LAP_GT3_LOG!"
        )
    ) else (
        if exist "!LAP_GT3_LOG!" del /f /q "!LAP_GT3_LOG!" >nul 2>&1
        if "!WITH_GPU_LOCK!"=="1" (
            start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourCar=GT3 -TourAILaps=1 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!LAP_GT3_LOG!"
        ) else (
            start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourCar=GT3 -TourAILaps=1 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!LAP_GT3_LOG!"
        )
        if errorlevel 1 (
            call :fail_stage "GT3 1-Lap AI" "!STAGE_START_CS!" "UnrealEditor-Cmd.exe exited non-zero - see !LAP_GT3_LOG!"
            exit /b 1
        )
        findstr /c:"TOUR AI PASS laps=1 " "!LAP_GT3_LOG!"
        if errorlevel 1 (
            call :fail_stage "GT3 1-Lap AI" "!STAGE_START_CS!" "TOUR AI PASS laps=1 not found in !LAP_GT3_LOG!"
            exit /b 1
        )
    )
    call :end_stage "GT3 1-Lap AI" "!STAGE_START_CS!"
)

rem ----------------------------------------------------------------------------
rem Stage 5 (Optional): SU7 Scope Gate (-WithSU7) - Smoke + 2-Lap AutoDrive
rem ----------------------------------------------------------------------------
if "!WITH_SU7!"=="1" (
    set "SMOKE_SU7_LOG=!LOG_DIR!\CheckFast_Smoke_SU7!TRACK_SUFFIX!.log"
    call :now_cs STAGE_START_CS STAGE_START_STR
    echo [CheckFast] [Stage: SU7 Smoke] START !STAGE_START_STR!
    if "!DRY_RUN!"=="1" (
        if "!WITH_GPU_LOCK!"=="1" (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_SU7_LOG!"
        ) else (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_SU7_LOG!"
        )
    ) else (
        if exist "!SMOKE_SU7_LOG!" del /f /q "!SMOKE_SU7_LOG!" >nul 2>&1
        if "!WITH_GPU_LOCK!"=="1" (
            start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_SU7_LOG!"
        ) else (
            start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourSmoke -UseFixedTimeStep -FPS=120 -abslog="!SMOKE_SU7_LOG!"
        )
        if errorlevel 1 (
            call :fail_stage "SU7 Smoke" "!STAGE_START_CS!" "UnrealEditor-Cmd.exe exited non-zero - see !SMOKE_SU7_LOG!"
            exit /b 1
        )
        findstr /c:"TOUR SMOKE PASS" "!SMOKE_SU7_LOG!"
        if errorlevel 1 (
            call :fail_stage "SU7 Smoke" "!STAGE_START_CS!" "TOUR SMOKE PASS not found in !SMOKE_SU7_LOG!"
            exit /b 1
        )
    )
    call :end_stage "SU7 Smoke" "!STAGE_START_CS!"

    set "AI_SU7_LOG=!LOG_DIR!\CheckFast_AutoDrive_SU7!TRACK_SUFFIX!.log"
    call :now_cs STAGE_START_CS STAGE_START_STR
    echo [CheckFast] [Stage: SU7 2-Lap AI] START !STAGE_START_STR!
    if "!DRY_RUN!"=="1" (
        if "!WITH_GPU_LOCK!"=="1" (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!AI_SU7_LOG!"
        ) else (
            echo [CheckFast] [DryRun] start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!AI_SU7_LOG!"
        )
    ) else (
        if exist "!AI_SU7_LOG!" del /f /q "!AI_SU7_LOG!" >nul 2>&1
        if "!WITH_GPU_LOCK!"=="1" (
            start "" /b /wait !TEST_PRIORITY_FLAG! powershell -NoProfile -ExecutionPolicy Bypass -File "!GPU_LOCK_SCRIPT!" -- "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!AI_SU7_LOG!"
        ) else (
            start "" /b /wait !TEST_PRIORITY_FLAG! "!UE_CMD!" "!PROJECT_PATH!" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout !TRACK_CLI!-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="!AI_SU7_LOG!"
        )
        if errorlevel 1 (
            call :fail_stage "SU7 2-Lap AI" "!STAGE_START_CS!" "UnrealEditor-Cmd.exe exited non-zero - see !AI_SU7_LOG!"
            exit /b 1
        )
        findstr /c:"TOUR AI PASS laps=2 " "!AI_SU7_LOG!"
        if errorlevel 1 (
            call :fail_stage "SU7 2-Lap AI" "!STAGE_START_CS!" "TOUR AI PASS laps=2 not found in !AI_SU7_LOG!"
            exit /b 1
        )
    )
    call :end_stage "SU7 2-Lap AI" "!STAGE_START_CS!"
)

call :now_cs TOTAL_END_CS TOTAL_END_STR
call :elapsed_fmt "!TOTAL_START_CS!" "!TOTAL_END_CS!" TOTAL_ELAPSED
echo ============================================================================
if "!DRY_RUN!"=="1" (
    echo [CheckFast] DRY-RUN OK   END !TOTAL_END_STR!   TOTAL !TOTAL_ELAPSED!
) else (
    echo [CheckFast] PASS         END !TOTAL_END_STR!   TOTAL !TOTAL_ELAPSED!
)
echo [CheckFast] Reminder: Run full unmodified Check.cmd before merging to main.
echo ============================================================================
exit /b 0

rem ============================================================================
rem Subroutines: Wall-clock timing and stage reporting (pure cmd, zero overhead)
rem ============================================================================
:now_cs
set "RAW_T=%TIME: =0%"
set "T_HH=!RAW_T:~0,2!"
set "T_MM=!RAW_T:~3,2!"
set "T_SS=!RAW_T:~6,2!"
set "T_CC=!RAW_T:~9,2!"
set /a "T_VAL=((1!T_HH!-100)*360000)+((1!T_MM!-100)*6000)+((1!T_SS!-100)*100)+(1!T_CC!-100)"
set "%~1=!T_VAL!"
if not "%~2"=="" set "%~2=!RAW_T!"
exit /b 0

:elapsed_fmt
set /a "DIFF_CS=%~2-%~1"
if !DIFF_CS! LSS 0 set /a "DIFF_CS+=8640000"
set /a "EL_SEC=DIFF_CS/100"
set /a "EL_REM=DIFF_CS%%100"
if !EL_REM! LSS 10 set "EL_REM=0!EL_REM!"
set "%~3=!EL_SEC!.!EL_REM!s"
exit /b 0

:end_stage
call :now_cs STAGE_END_CS STAGE_END_STR
call :elapsed_fmt "%~2" "!STAGE_END_CS!" STAGE_ELAPSED
echo [CheckFast] [Stage: %~1] END !STAGE_END_STR!   ELAPSED !STAGE_ELAPSED!
exit /b 0

:fail_stage
call :now_cs STAGE_END_CS STAGE_END_STR
call :elapsed_fmt "%~2" "!STAGE_END_CS!" STAGE_ELAPSED
call :elapsed_fmt "!TOTAL_START_CS!" "!STAGE_END_CS!" TOTAL_ELAPSED
echo [CheckFast] [Stage: %~1] FAIL !STAGE_END_STR!   ELAPSED !STAGE_ELAPSED!   TOTAL !TOTAL_ELAPSED!
echo [CheckFast] ERROR: %~3
exit /b 1
