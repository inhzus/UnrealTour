#requires -Version 5.1
# UnrealTour Sketchfab CLI wrapper.
# Finds a suitable Python interpreter (Blender 5.3's bundled Python by default)
# and forwards every argument to sketchfab.py.
#
# Usage from any worktree:
#   & Tools/Sketchfab/sketchfab.ps1 search --query "racing kart" --license cc0,by
#   & Tools/Sketchfab/sketchfab.ps1 inspect <uid>
#   & Tools/Sketchfab/sketchfab.ps1 download <uid> --out Saved/Sketchfab/<uid>
#   & Tools/Sketchfab/sketchfab.ps1 import Saved/Sketchfab/<uid>
#
# Environment overrides:
#   SKETCHFAB_PYTHON  Python executable to use
#   SKETCHFAB_BLENDER Blender executable (its bundled Python is used if present)
$ErrorActionPreference = 'Stop'

$scriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$cli = Join-Path $scriptDir 'sketchfab.py'

function Find-SketchfabPython {
    if ($env:SKETCHFAB_PYTHON) {
        if (Test-Path -LiteralPath $env:SKETCHFAB_PYTHON) { return $env:SKETCHFAB_PYTHON }
    }
    $blenderCandidates = New-Object System.Collections.Generic.List[string]
    if ($env:SKETCHFAB_BLENDER) { $blenderCandidates.Add($env:SKETCHFAB_BLENDER) }
    if ($env:ProgramFiles) {
        $blenderCandidates.Add((Join-Path $env:ProgramFiles 'Blender Foundation\Blender 5.3\blender.exe'))
    }
    foreach ($blender in $blenderCandidates) {
        if (-not $blender -or -not (Test-Path -LiteralPath $blender)) { continue }
        $root = Split-Path -Parent $blender
        $versionDirs = Get-ChildItem -LiteralPath $root -Directory -ErrorAction SilentlyContinue | Sort-Object Name -Descending
        foreach ($dir in $versionDirs) {
            $candidate = Join-Path $dir.FullName 'python\bin\python.exe'
            if (Test-Path -LiteralPath $candidate) { return $candidate }
        }
    }
    $cmd = Get-Command python.exe -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    return $null
}

$python = Find-SketchfabPython
if (-not $python) {
    [Console]::Error.WriteLine('sketchfab: no Python interpreter found. Set SKETCHFAB_PYTHON or SKETCHFAB_BLENDER, or install Blender 5.3.')
    exit 2
}
$env:PYTHONUTF8 = '1'
$env:PYTHONIOENCODING = 'utf-8'
& $python $cli @args
exit $LASTEXITCODE
