@echo off
setlocal
cd /d "%~dp0"
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
if not exist "%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor.exe" (
  echo Unreal Engine 5.9 was not found. Set UE_ROOT to its installation directory.
  pause
  exit /b 1
)
if not exist "Source\UnrealTour\TourMode.cpp" (
  echo The track and car have not been integrated yet.
  pause
  exit /b 1
)
call "%~dp0Build.cmd"
if errorlevel 1 (
  echo Build failed. Close any running UnrealTour editor or game and review the output above.
  pause
  exit /b 1
)
rem Launches directly into the Main Menu (choose car, track, race mode/AI count,
rem and DLSS/Reflex/Frame Gen in Settings). Pass -TourDirect for quick dev grid start.
start "" "%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor.exe" "%~dp0UnrealTour.uproject" -game -fullscreen -NoSplash -NoLiveCoding -TourMenu %*
