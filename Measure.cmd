@echo off
setlocal
cd /d "%~dp0"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
if not exist "%~dp0Binaries\Win64\UnrealEditor-UnrealTour.dll" exit /b 1
set "FAILED=0"
for %%F in (60 120 240) do (
  for %%T in (Probe LapTest) do (
    echo Running %%T at %%F Hz
    "%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "%~dp0UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout -Tour%%T -benchmark -UseFixedTimeStep -FPS=%%F -abslog="%~dp0Saved\Logs\%%T-%%F.log" >nul
    if errorlevel 1 set "FAILED=1"
    findstr /c:"TOUR PROBE PASS" /c:"TOUR LAP PASS" /c:"TOUR PROBE FAIL" /c:"TOUR LAP FAIL" "%~dp0Saved\Logs\%%T-%%F.log"
    if errorlevel 1 set "FAILED=1"
  )
)
exit /b %FAILED%
