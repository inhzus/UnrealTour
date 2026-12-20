@echo off
setlocal EnableExtensions
cd /d "%~dp0"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
set "UE_EXE=%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor.exe"
set "PROJECT=%~dp0UnrealTour.uproject"
set "MODE=player"
set "DO_BUILD=0"
set "DRY_RUN=0"
set "RESX=1600"
set "RESY=900"
set "EXTRA="

:parse
if "%~1"=="" goto parsed
if /i "%~1"=="-help" goto usage
if /i "%~1"=="--help" goto usage
if /i "%~1"=="/?" goto usage
if /i "%~1"=="ai" (set "MODE=ai" & shift & goto parse)
if /i "%~1"=="-ai" (set "MODE=ai" & shift & goto parse)
if /i "%~1"=="player" (set "MODE=player" & shift & goto parse)
if /i "%~1"=="-player" (set "MODE=player" & shift & goto parse)
if /i "%~1"=="-build" (set "DO_BUILD=1" & shift & goto parse)
if /i "%~1"=="-dryrun" (set "DRY_RUN=1" & shift & goto parse)
set "EXTRA=%EXTRA% %1"
shift
goto parse

:parsed
if not exist "%UE_EXE%" (
  echo Unreal Engine 5.9 was not found at "%UE_EXE%". Set UE_ROOT to your UE 5.9 directory.
  exit /b 1
)
if not exist "%PROJECT%" (
  echo Project file not found: "%PROJECT%"
  exit /b 1
)
if not exist "%~dp0Binaries\Win64\UnrealEditor-UnrealTour.dll" set "DO_BUILD=1"

if "%DO_BUILD%"=="1" (
  if "%DRY_RUN%"=="1" (
    echo [DryRun] Would run: call "%~dp0Build.cmd"
  ) else (
    call "%~dp0Build.cmd"
    if errorlevel 1 (
      echo Build failed. Close any running UnrealTour window and review the output above.
      exit /b 1
    )
  )
)

set "ARGS="%PROJECT%" -game -windowed -ResX=%RESX% -ResY=%RESY% -NoSplash -NoLiveCoding -ExecCmds="r.Shadow.Virtual.AllowScreenOverflowMessages 0""
if /i "%MODE%"=="ai" set "ARGS=%ARGS% -TourAI"
if defined EXTRA set "ARGS=%ARGS%%EXTRA%"

if "%DRY_RUN%"=="1" (
  echo [DryRun] Mode: %MODE%
  echo [DryRun] Executable: "%UE_EXE%"
  echo [DryRun] Arguments: %ARGS%
  exit /b 0
)

start "" "%UE_EXE%" %ARGS%
exit /b 0

:usage
echo UnrealTour Local Preview Launcher
echo.
echo Usage:
echo   Preview.cmd                  Launch playable manual driving preview (builds if needed)
echo   Preview.cmd ai               Launch live interactive AutoDrive preview
echo   Preview.cmd -Build           Rebuild C++ module before launching
echo   Preview.cmd ai -Build        Rebuild and launch AutoDrive preview
echo   Preview.cmd -DryRun          Verify paths/module and print launch command without opening a window
echo.
echo Controls:
echo   W / RT = Throttle    S / LT = Brake    A/D / Left Stick = Steer
echo   R / Y  = Reset       C / B  = Inspect  Esc = Quit
exit /b 0
