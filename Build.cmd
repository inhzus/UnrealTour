@echo off
setlocal enabledelayedexpansion

if not defined UE_ROOT set "UE_ROOT=C:\Program Files\Epic Games\UE_5.9"
if not defined UE-SharedDataCachePath if defined LOCALAPPDATA set "UE-SharedDataCachePath=%LOCALAPPDATA%\UnrealTour\SharedDDC"

set "REPO_DIR=%~dp0"
set "CANONICAL_REPO=C:\Users\suun\code\UnrealTour"
if defined TOUR_CANONICAL_REPO set "CANONICAL_REPO=%TOUR_CANONICAL_REPO%"
set "BUILD_LOCK_SCRIPT=!REPO_DIR!Tools\WithBuildLock.ps1"
set "UBA_BUILD_SCRIPT=!REPO_DIR!Tools\BuildWithUbaCache.ps1"
set "UE_BUILD_BAT=%UE_ROOT%\Engine\Build\BatchFiles\Build.bat"

rem --- Parse optional Build.cmd wrapper flags while passing unknown args to UBT ---
set "CLI_DLSS="
set "CLI_NO_UBA_CACHE=0"
set "CLI_UBA_JUNCTION="
set "CLI_MAX_ACTIONS=0"
set "DRY_RUN=0"
set "EXTRA_UBT_ARGS="
:parse_build_args
if "%~1"=="" goto build_args_done
set "ARG_RAW=%~1"
if /i "!ARG_RAW!"=="-WithDLSS" (
  set "CLI_DLSS=1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-NoDLSS" (
  set "CLI_DLSS=0"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-NoUbaCache" (
  set "CLI_NO_UBA_CACHE=1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-WithUbaJunction" (
  set "CLI_UBA_JUNCTION=1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-NoUbaJunction" (
  set "CLI_UBA_JUNCTION=0"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-DryRun" (
  set "DRY_RUN=1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW:~0,20!"=="-MaxParallelActions=" (
  set "CLI_MAX_ACTIONS=1"
  set "EXTRA_UBT_ARGS=!EXTRA_UBT_ARGS! %1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW:~0,20!"=="-MaxParallelActions:" (
  set "CLI_MAX_ACTIONS=1"
  set "EXTRA_UBT_ARGS=!EXTRA_UBT_ARGS! %1"
  shift /1
  goto parse_build_args
)
if /i "!ARG_RAW!"=="-MaxParallelActions" (
  if not "%~2"=="" (
    set "CLI_MAX_ACTIONS=1"
    set "EXTRA_UBT_ARGS=!EXTRA_UBT_ARGS! -MaxParallelActions=%~2"
    shift /1
    shift /1
    goto parse_build_args
  )
)
set "EXTRA_UBT_ARGS=!EXTRA_UBT_ARGS! %1"
shift /1
goto parse_build_args
:build_args_done

rem --- Global build lock & gaming-friendly CPU throttling (Item 285) ---
rem Enforce <= 1 concurrent UE build across all worktrees (TOUR_NO_BUILD_LOCK=1 bypasses).
set "BUILD_LOCK_ENABLED=1"
if /i "%TOUR_NO_BUILD_LOCK%"=="1" set "BUILD_LOCK_ENABLED=0"

rem Default UBT parallel compile actions to 4 (half of 8-core workstation); 0 disables cap.
set "BUILD_MAX_ACTIONS=4"
if defined TOUR_BUILD_MAX_ACTIONS set "BUILD_MAX_ACTIONS=!TOUR_BUILD_MAX_ACTIONS!"
set "ACTIONS_CHECK="
for /f "delims=0123456789" %%A in ("!BUILD_MAX_ACTIONS!") do set "ACTIONS_CHECK=%%A"
if "!BUILD_MAX_ACTIONS!"=="" set "ACTIONS_CHECK=EMPTY"
if defined ACTIONS_CHECK (
  echo [Build] WARNING: Invalid TOUR_BUILD_MAX_ACTIONS="!BUILD_MAX_ACTIONS!"; defaulting to 4.
  set "BUILD_MAX_ACTIONS=4"
)

set "UBT_ACTION_ARG="
if "!CLI_MAX_ACTIONS!"=="0" (
  if !BUILD_MAX_ACTIONS! GTR 0 set "UBT_ACTION_ARG= -MaxParallelActions=!BUILD_MAX_ACTIONS!"
)

rem Default build process priority to BelowNormal (override with TOUR_BUILD_PRIORITY=Normal).
set "BUILD_PRIORITY=BelowNormal"
if defined TOUR_BUILD_PRIORITY set "BUILD_PRIORITY=!TOUR_BUILD_PRIORITY!"

set "LOCK_WRAPPER_FLAGS=-Priority "!BUILD_PRIORITY!""
if "!BUILD_LOCK_ENABLED!"=="0" set "LOCK_WRAPPER_FLAGS=!LOCK_WRAPPER_FLAGS! -NoLock"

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

rem --- Resolve UBA Cache & Fixed Junction policy (Item 434) ---
rem One-click fallback: TOUR_NO_UBA_CACHE=1 or -NoUbaCache bypasses UBA Cache + junction.
set "UBA_CACHE_ENABLED=1"
if /i "%TOUR_NO_UBA_CACHE%"=="1" set "UBA_CACHE_ENABLED=0"
if "!CLI_NO_UBA_CACHE!"=="1" set "UBA_CACHE_ENABLED=0"

rem Fixed junction defaults ON for non-canonical feature worktrees and OFF for canonical
rem (preserving native VS PDB paths & canonical DLSS graph while still using UBA Cache).
set "UBA_JUNCTION_ENABLED=0"
if "!IS_CANONICAL!"=="0" set "UBA_JUNCTION_ENABLED=1"
if /i "%TOUR_UBA_JUNCTION%"=="1" set "UBA_JUNCTION_ENABLED=1"
if /i "%TOUR_UBA_JUNCTION%"=="0" set "UBA_JUNCTION_ENABLED=0"
if "!CLI_UBA_JUNCTION!"=="1" set "UBA_JUNCTION_ENABLED=1"
if "!CLI_UBA_JUNCTION!"=="0" set "UBA_JUNCTION_ENABLED=0"
if "!UBA_CACHE_ENABLED!"=="0" set "UBA_JUNCTION_ENABLED=0"
if "!BUILD_LOCK_ENABLED!"=="0" set "UBA_JUNCTION_ENABLED=0"

set "UBA_WRAPPER_FLAGS="
if "!UBA_CACHE_ENABLED!"=="0" set "UBA_WRAPPER_FLAGS=!UBA_WRAPPER_FLAGS! -NoUbaCache"
if "!CLI_UBA_JUNCTION!"=="1" set "UBA_WRAPPER_FLAGS=!UBA_WRAPPER_FLAGS! -JunctionOverride 1"
if "!CLI_UBA_JUNCTION!"=="0" set "UBA_WRAPPER_FLAGS=!UBA_WRAPPER_FLAGS! -JunctionOverride 0"

if "!DRY_RUN!"=="1" (
  echo [Build][DryRun] RepoDir        : !REPO_DIR!
  echo [Build][DryRun] IsCanonical    : !IS_CANONICAL!
  echo [Build][DryRun] DLSS_ENABLED   : !DLSS_ENABLED! ^(TOUR_NO_DLSS=!TOUR_NO_DLSS!^)
  echo [Build][DryRun] BuildLock      : !BUILD_LOCK_ENABLED! ^(TOUR_NO_BUILD_LOCK=%TOUR_NO_BUILD_LOCK%^)
  echo [Build][DryRun] BuildPriority  : !BUILD_PRIORITY!
  echo [Build][DryRun] MaxActions     : !BUILD_MAX_ACTIONS! ^(UBT flag:!UBT_ACTION_ARG!^)
  echo [Build][DryRun] UbaCache       : !UBA_CACHE_ENABLED! ^(TOUR_NO_UBA_CACHE=%TOUR_NO_UBA_CACHE%^)
  echo [Build][DryRun] UbaJunction    : !UBA_JUNCTION_ENABLED! ^(TOUR_UBA_JUNCTION=%TOUR_UBA_JUNCTION%^)
  echo [Build][DryRun] SharedDDC      : !UE-SharedDataCachePath!
  if "!DLSS_ENABLED!"=="1" (
    echo [Build][DryRun] Ensure DLSS    : powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -Ensure
  )
  echo [Build][DryRun] UBT Command    : powershell -NoProfile -ExecutionPolicy Bypass -File "!BUILD_LOCK_SCRIPT!" !LOCK_WRAPPER_FLAGS! -- "!UBA_BUILD_SCRIPT!" -RepoDir "!REPO_DIR_NO_SLASH!" -UeRoot "!UE_ROOT!" -DlssEnabled "!DLSS_ENABLED!" -IsCanonical "!IS_CANONICAL!" -LockHeld "!BUILD_LOCK_ENABLED!"!UBA_WRAPPER_FLAGS! --ubt -WaitMutex -NoHotReloadFromIDE!UBT_ACTION_ARG!!EXTRA_UBT_ARGS!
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
powershell -NoProfile -ExecutionPolicy Bypass -File "!BUILD_LOCK_SCRIPT!" !LOCK_WRAPPER_FLAGS! -- "!UBA_BUILD_SCRIPT!" -RepoDir "!REPO_DIR_NO_SLASH!" -UeRoot "!UE_ROOT!" -DlssEnabled "!DLSS_ENABLED!" -IsCanonical "!IS_CANONICAL!" -LockHeld "!BUILD_LOCK_ENABLED!"!UBA_WRAPPER_FLAGS! --ubt -WaitMutex -NoHotReloadFromIDE!UBT_ACTION_ARG!!EXTRA_UBT_ARGS!
set "BUILD_RC=!errorlevel!"
if not "!BUILD_RC!"=="0" exit /b !BUILD_RC!

if "!DLSS_ENABLED!"=="1" (
  if exist "!REPO_DIR!Plugins\DLSS\Binaries\Win64\UnrealEditor.modules" (
    powershell -NoProfile -ExecutionPolicy Bypass -File "!REPO_DIR!Tools\InstallDLSS.ps1" -SavePrecompiledCache
  )
)
exit /b 0
