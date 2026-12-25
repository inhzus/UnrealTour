@echo off
setlocal
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
if /i "%TOUR_NO_DLSS%"=="1" goto build
for %%P in (DLSS StreamlineCore StreamlineNGXCommon StreamlineDLSSG StreamlineReflex) do (
  if not exist "%~dp0Plugins\%%P\%%P.uplugin" goto ensure_dlss
)
goto build
:ensure_dlss
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0Tools\InstallDLSS.ps1" -Ensure
:build
call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" UnrealTourEditor Win64 Development -Project="%~dp0UnrealTour.uproject" -WaitMutex -NoHotReloadFromIDE
exit /b %errorlevel%
