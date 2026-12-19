@echo off
setlocal
cd /d "%~dp0"
:refresh
cls
echo UnrealTour   /   LOCAL WORK   /   %time:~0,8%
echo Branch, last commit, uncommitted changes and last editor module build
echo --------------------------------------------------------------
for /f "tokens=1,*" %%A in ('git worktree list --porcelain ^| findstr /b "worktree "') do (
  echo.
  git -C "%%B" log -1 --format="%%h   %%s   (%%cr)"
  git -C "%%B" status --branch --short --untracked-files=all
  if exist "%%B\Binaries\Win64\UnrealEditor-UnrealTour.dll" (
    for %%F in ("%%B\Binaries\Win64\UnrealEditor-UnrealTour.dll") do echo Module built   %%~tF
  ) else echo No module built in this folder yet
)
echo.
echo Refreshes every 4s.  Q closes.  These are disk changes, not agent state.
choice /c QW /n /t 4 /d W >nul
if errorlevel 2 goto refresh
