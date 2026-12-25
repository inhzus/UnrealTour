@echo off
setlocal enabledelayedexpansion

if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
if not defined UE-SharedDataCachePath if defined LOCALAPPDATA set "UE-SharedDataCachePath=%LOCALAPPDATA%\UnrealTour\SharedDDC"

set "REPO_DIR=%~dp0"
set "CANONICAL_REPO=C:\Users\suun\code\UnrealTour"
if defined TOUR_CANONICAL_REPO set "CANONICAL_REPO=%TOUR_CANONICAL_REPO%"

rem --- Parse optional Build.cmd wrapper flags while passing unknown args to UBT ---
set "CLI_DLSS="
set "DRY_RUN=0"
set "EXTRA_UBT_ARGS="
:parse_build_args
if "%~1"=="" goto build_args_done
if /i "%~1"=="-WithDLSS" (
  set "CLI_DLSS=1"
  shift /1
  goto parse_build_args
)
if /i "%~1"=="-NoDLSS" (
  set "CLI_DLSS=0"
  shift /1
  goto parse_build_args
)
if /i "%~1"=="-DryRun" (
  set "DRY_RUN=1"
  shift /1
  goto parse_build_args
)
set "EXTRA_UBT_ARGS=!EXTRA_UBT_ARGS! %1"
shift /1
goto parse_build_args
:build_args_done

rem --- Detect canonical repo vs non-canonical git worktree ---
rem In a git worktree, .git is a file; in canonical main repo, .git is a directory.
set "IS_CANONICAL=0"
set "REPO_DIR_NO_SLASH=!REPO_DIR!"
if "!REPO_DIR_NO_SLASH:~-1!"=="\" set "REPO_DIR_NO_SLASH=!REPO_DIR_NO_SLASH:~0,-1!"
if /i "!REPO_DIR_NO_SLASH!"=="!CANONICAL_REPO!" set "IS_CANONICAL=1"
if exist "!REPO_DIR!.git\nul" set "IS_CANONICAL=1"

rem --- Resolve DLSS policy (Item 121): canonical defaults ON, feature worktrees default OFF ---
set "DLSS_ENABLED=!IS_CANONICAL!"
if /i "%TOUR_WITH_DLSS%"=="1" set "DLSS_ENABLED=1"
if /i "%TOUR_NO_DLSS%"=="1" set "DLSS_ENABLED=0"
if "!CLI_DLSS!"=="1" set "DLSS_ENABLED=1"
if "!CLI_DLSS!"=="0" set "DLSS_ENABLED=0"

if "!DLSS_ENABLED!"=="0" (
  set "TOUR_NO_DLSS=1"
  if "!IS_CANONICAL!"=="0" if not "!CLI_DLSS!"=="0" (
    echo [Build] Non-canonical worktree detected: defaulting TOUR_NO_DLSS=1 ^(use -WithDLSS or TOUR_WITH_DLSS=1 for DLSS 4.5^).
  )
  if exist "!REPO_DIR!Plugins\DLSS\DLSS.uplugin" (
    echo [Build] NOTE: Local Plugins\DLSS is already present in this worktree; run Tools\InstallDLSS.ps1 -Remove to build without DLSS.
  )
) else (
  set "TOUR_NO_DLSS=0"
)

if "!DRY_RUN!"=="1" (
  echo [Build][DryRun] RepoDir        : !REPO_DIR!
  echo [Build][DryRun] IsCanonical    : !IS_CANONICAL!
  echo [Build][DryRun] DLSS_ENABLED   : !DLSS_ENABLED! ^(TOUR_NO_DLSS=!TOUR_NO_DLSS!^)
  echo [Build][DryRun] SharedDDC      : !UE-SharedDataCachePath!
  if "!DLSS_ENABLED!"=="1" (
    echo [Build][DryRun] Ensure DLSS    : powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -Ensure
  )
  echo [Build][DryRun] UBT Command    : call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" UnrealTourEditor Win64 Development -Project="!REPO_DIR!UnrealTour.uproject" -WaitMutex -NoHotReloadFromIDE!EXTRA_UBT_ARGS!
  if "!DLSS_ENABLED!"=="1" (
    echo [Build][DryRun] Cache DLSS     : powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -SavePrecompiledCache
  )
  exit /b 0
)

if defined UE-SharedDataCachePath if not exist "!UE-SharedDataCachePath!" mkdir "!UE-SharedDataCachePath!" >nul 2>&1

if "!DLSS_ENABLED!"=="0" goto build
set "NEED_DLSS_ENSURE=0"
for %%P in (DLSS StreamlineCore StreamlineNGXCommon StreamlineDLSSG StreamlineReflex) do (
  if not exist "!REPO_DIR!Plugins\%%P\%%P.uplugin" set "NEED_DLSS_ENSURE=1"
  if not exist "!REPO_DIR!Plugins\%%P\Binaries\Win64\UnrealEditor.modules" set "NEED_DLSS_ENSURE=1"
)
if "!NEED_DLSS_ENSURE!"=="1" (
  powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -Ensure
)

:build
call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" UnrealTourEditor Win64 Development -Project="!REPO_DIR!UnrealTour.uproject" -WaitMutex -NoHotReloadFromIDE!EXTRA_UBT_ARGS!
set "BUILD_RC=%errorlevel%"
if not "!BUILD_RC!"=="0" exit /b !BUILD_RC!

if "!DLSS_ENABLED!"=="1" (
  if exist "!REPO_DIR!Plugins\DLSS\Binaries\Win64\UnrealEditor.modules" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -SavePrecompiledCache
  )
)
exit /b 0
