@echo off
setlocal
cd /d "%~dp0"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
set "UE_CMD=%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
set "TEST_PRIORITY=BelowNormal"
if defined TOUR_TEST_PRIORITY set "TEST_PRIORITY=%TOUR_TEST_PRIORITY%"
set "TEST_PRIORITY_FLAG="
if /i "%TEST_PRIORITY%"=="BelowNormal" set "TEST_PRIORITY_FLAG=/BELOWNORMAL"
if /i "%TEST_PRIORITY%"=="Normal" set "TEST_PRIORITY_FLAG=/NORMAL"
if /i "%TEST_PRIORITY%"=="Idle" set "TEST_PRIORITY_FLAG=/LOW"
if /i "%TEST_PRIORITY%"=="Low" set "TEST_PRIORITY_FLAG=/LOW"
if /i "%TEST_PRIORITY%"=="AboveNormal" set "TEST_PRIORITY_FLAG=/ABOVENORMAL"
if /i "%TEST_PRIORITY%"=="High" set "TEST_PRIORITY_FLAG=/HIGH"
if not defined TEST_PRIORITY_FLAG (
  echo [Check] WARNING: Unknown TOUR_TEST_PRIORITY="%TEST_PRIORITY%"; defaulting to BelowNormal.
  set "TEST_PRIORITY=BelowNormal"
  set "TEST_PRIORITY_FLAG=/BELOWNORMAL"
)
set "EXISTING_BUILD=0"
set "TRACK_CLI="
set "TRACK_SUFFIX="
:parse_check_args
if "%~1"=="" goto check_args_done
if /i "%~1"=="-ExistingBuild" (
  set "EXISTING_BUILD=1"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=Spa" (
  set "TRACK_CLI=-TourTrack=Spa "
  set "TRACK_SUFFIX=_Spa"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=spa-francorchamps-gp" (
  set "TRACK_CLI=-TourTrack=Spa "
  set "TRACK_SUFFIX=_Spa"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=Suzuka" (
  set "TRACK_CLI=-TourTrack=Suzuka "
  set "TRACK_SUFFIX=_Suzuka"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=suzuka-gp" (
  set "TRACK_CLI=-TourTrack=Suzuka "
  set "TRACK_SUFFIX=_Suzuka"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=Monza" (
  set "TRACK_CLI=-TourTrack=Monza "
  set "TRACK_SUFFIX=_Monza"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=monza-gp" (
  set "TRACK_CLI=-TourTrack=Monza "
  set "TRACK_SUFFIX=_Monza"
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=Silverstone" (
  shift /1
  goto parse_check_args
)
if /i "%~1"=="-Track=silverstone-2024-gp" (
  shift /1
  goto parse_check_args
)
shift /1
goto parse_check_args
:check_args_done
if "%EXISTING_BUILD%"=="1" goto runchecks
call "%~dp0Build.cmd"
if errorlevel 1 exit /b 1
:runchecks
if not exist "%~dp0Binaries\Win64\UnrealEditor-UnrealTour.dll" exit /b 1
set "AUTO_LOG=%~dp0Saved\Logs\Automated.log"
if exist "%AUTO_LOG%" del /q "%AUTO_LOG%"
if exist "%AUTO_LOG%" exit /b 1
start "" /b /wait %TEST_PRIORITY_FLAG% "%UE_CMD%" "%~dp0UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.;Quit" -TestExit="Automation Test Queue Empty" -abslog="%AUTO_LOG%"
if errorlevel 1 exit /b 1
rem Require one successful completion for every path discovered by the UnrealTour. filter.
powershell -NoProfile -Command ^
  "$ErrorActionPreference='Stop'; $tests=@{}; $passed=@{}; $count=0;" ^
  "foreach ($line in [IO.File]::ReadLines($env:AUTO_LOG)) {" ^
  "  if ($line -match 'LogAutomationCommandLine: Display:\s+Found (\d+) automation tests') { $count=[int]$Matches[1] }" ^
  "  if ($line -match 'LogAutomationCommandLine: Display:\s+(UnrealTour\..+?)\s*$') { $tests.Add($Matches[1],1) }" ^
  "  if ($line -match 'Test Completed\. Result=\{([^}]+)\}.*Path=\{(UnrealTour\.[^}]+)\}') {" ^
  "    if ($Matches[1] -ne 'Success') { throw $line }; $passed.Add($Matches[2],1)" ^
  "  }" ^
  "}; foreach ($name in $tests.Keys) { if (!$passed.ContainsKey($name)) { throw ('Missing success for '+$name) } };" ^
  "Write-Host '[Check] Discovered' $count 'listed' $tests.Count 'passed' $passed.Count;" ^
  "if ($count -lt 81 -or $tests.Count -ne $count -or $passed.Count -ne $count) { exit 1 }"
if errorlevel 1 exit /b 1

rem Fixed regression baseline only. New tests are covered by discovery above.
for %%T in (Audio.Bench Audio.Drive Audio.SampleBankAndProfiles Camera.Look Camera.Response Display.Telemetry Drive.GripAndTiming Drive.TrackLimits Drive.Manual Drive.ProductionUltra Drive.RacingPlan Drive.RacingAI Drive.MultiCarAI Drive.BrakeCueSynergy Drive.ActiveDefaults Drive.DriverAssistControl Drive.DriverAssistVehicle Drive.DriverAssistContract Drive.GT3GearboxAndStep4 Drive.SteeringHandlingAcceptance Drive.GT3LimitAndTransients Drive.GT3Step11ABugFixes Drive.GT3Phase2ASmoothDrivetrain Drive.Step11BHapticsAndSteering Drive.Step11BFfbPipeline Drive.GT3Profile Drive.BrakeHardware Drive.BrakeThermal Drive.BrakeController Drive.BrakeDrivetrain Drive.BrakeAero Drive.BrakeGrip Drive.BrakeModes Drive.BrakeSurface Drive.BrakePlanner Drive.BrakeStopSuite Drive.BrakeOverhaul Drive.BrakeBench Drive.BrakeIntegration Drive.BrakeRobustness Drive.BrakeTelemetry Settings.Model Settings.Apply Menu.Config Menu.Map Menu.Registry Menu.State Track.Circuit Track.BarrierCollisions Track.KerbsAndGrass Vehicle.Geometry Vehicle.GT3) do (
  findstr /i /c:"Test Completed. Result={Success}" "%~dp0Saved\Logs\Automated.log" | findstr /i /c:"Path={UnrealTour.%%T}" >nul
  if errorlevel 1 exit /b 1
)
start "" /b /wait %TEST_PRIORITY_FLAG% "%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout %TRACK_CLI%-TourSmoke -UseFixedTimeStep -FPS=120 -abslog="%~dp0Saved\Logs\Smoke%TRACK_SUFFIX%.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR SMOKE PASS" "%~dp0Saved\Logs\Smoke%TRACK_SUFFIX%.log"
if errorlevel 1 exit /b 1
for %%T in (Probe LapTest) do (
  start "" /b /wait %TEST_PRIORITY_FLAG% "%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout %TRACK_CLI%-Tour%%T -benchmark -UseFixedTimeStep -FPS=120 -abslog="%~dp0Saved\Logs\%%T%TRACK_SUFFIX%.log"
  if errorlevel 1 exit /b 1
)
findstr /c:"TOUR PROBE PASS" "%~dp0Saved\Logs\Probe%TRACK_SUFFIX%.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR LAP PASS" "%~dp0Saved\Logs\LapTest%TRACK_SUFFIX%.log"
if errorlevel 1 exit /b 1
rem Check the transition into a flying lap with the same racing driver as DriveAI.cmd.
start "" /b /wait %TEST_PRIORITY_FLAG% "%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout %TRACK_CLI%-TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="%~dp0Saved\Logs\AutoDrive%TRACK_SUFFIX%.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR AI PASS laps=2 " "%~dp0Saved\Logs\AutoDrive%TRACK_SUFFIX%.log"
exit /b %errorlevel%
