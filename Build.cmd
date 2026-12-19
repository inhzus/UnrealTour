@echo off
setlocal
if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" UnrealTourEditor Win64 Development -Project="%~dp0UnrealTour.uproject" -WaitMutex -NoHotReloadFromIDE
exit /b %errorlevel%
