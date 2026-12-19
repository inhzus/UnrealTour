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
for %%T in (Drive.GripAndTiming Track.Circuit Vehicle.Geometry) do (
  findstr /i /c:"Test Completed. Result={Success}" "%~dp0Saved\Logs\Automated.log" | findstr /i /c:"UnrealTour.%%T" >nul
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
exit /b %errorlevel%
