@echo off
setlocal
if "%~1"=="" goto interactive
powershell.exe -NoLogo -NoProfile -NonInteractive -ExecutionPolicy Bypass -File "%~dp0Tools\AutoDrive.ps1" %*
exit /b %errorlevel%

:interactive
call "%~dp0DriveAI.cmd"
exit /b %errorlevel%
