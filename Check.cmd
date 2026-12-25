@echo off
setlocal
cd /d "%~dp0"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
set "UE_CMD=%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
if /i "%~1"=="-ExistingBuild" goto runchecks
call "%~dp0Build.cmd"
if errorlevel 1 exit /b 1
:runchecks
if not exist "%~dp0Binaries\Win64\UnrealEditor-UnrealTour.dll" exit /b 1
"%UE_CMD%" "%~dp0UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.;Quit" -TestExit="Automation Test Queue Empty" -abslog="%~dp0Saved\Logs\Automated.log"
if errorlevel 1 exit /b 1
for %%T in (Audio.Bench Audio.Drive Audio.SampleBankAndProfiles Camera.Look Camera.Response Display.Telemetry Drive.GripAndTiming Drive.TrackLimits Drive.Manual Drive.ProductionUltra Drive.RacingPlan Drive.RacingAI Drive.MultiCarAI Drive.BrakeCueSynergy Drive.ActiveDefaults Drive.DriverAssistControl Drive.DriverAssistVehicle Drive.DriverAssistContract Drive.GT3GearboxAndStep4 Drive.SteeringHandlingAcceptance Drive.GT3LimitAndTransients Drive.GT3Step11ABugFixes Drive.Step11BHapticsAndSteering Drive.Step11BFfbPipeline Drive.GT3Profile Drive.BrakeHardware Drive.BrakeThermal Drive.BrakeController Drive.BrakeDrivetrain Drive.BrakeAero Drive.BrakeGrip Drive.BrakeModes Drive.BrakeSurface Drive.BrakePlanner Drive.BrakeStopSuite Drive.BrakeOverhaul Drive.BrakeBench Drive.BrakeIntegration Drive.BrakeRobustness Drive.BrakeTelemetry Settings.Model Settings.Apply Menu.Config Menu.Map Menu.Registry Menu.State Track.Circuit Track.BarrierCollisions Track.KerbsAndGrass Vehicle.Geometry Vehicle.GT3) do (
  findstr /i /c:"Test Completed. Result={Success}" "%~dp0Saved\Logs\Automated.log" | findstr /i /c:"Path={UnrealTour.%%T}" >nul
  if errorlevel 1 exit /b 1
)
"%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout -TourSmoke -UseFixedTimeStep -FPS=120 -abslog="%~dp0Saved\Logs\Smoke.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR SMOKE PASS" "%~dp0Saved\Logs\Smoke.log"
if errorlevel 1 exit /b 1
for %%T in (Probe LapTest) do (
  "%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout -Tour%%T -benchmark -UseFixedTimeStep -FPS=120 -abslog="%~dp0Saved\Logs\%%T.log"
  if errorlevel 1 exit /b 1
)
findstr /c:"TOUR PROBE PASS" "%~dp0Saved\Logs\Probe.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR LAP PASS" "%~dp0Saved\Logs\LapTest.log"
if errorlevel 1 exit /b 1
rem Check the transition into a flying lap with the same racing driver as DriveAI.cmd.
"%UE_CMD%" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout -TourAI -TourAILaps=2 -benchmark -UseFixedTimeStep -FPS=60 -abslog="%~dp0Saved\Logs\AutoDrive.log"
if errorlevel 1 exit /b 1
findstr /c:"TOUR AI PASS laps=2 " "%~dp0Saved\Logs\AutoDrive.log"
exit /b %errorlevel%
