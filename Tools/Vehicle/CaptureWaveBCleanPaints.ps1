<#
.SYNOPSIS
    Strictly offscreen 1080p visual verification capture for Wave B Clean UV 4-Channel PaintMask
    System + Garage Split-Swatches + Smart 8-Car AI Grid Diversity Curator under
    Docs/Vehicles/wave-b-clean-paints/ (wrapped in Tools/WithGpuLock.ps1, BelowNormal priority).
#>
param(
    [switch]$InnerRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoDir = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$Project = Join-Path $RepoDir 'UnrealTour.uproject'
$UeRoot  = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$UeExe   = Join-Path $UeRoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$GpuLock = Join-Path $RepoDir 'Tools\WithGpuLock.ps1'
$OutDir  = Join-Path $RepoDir 'Docs\Vehicles\wave-b-clean-paints'
$GridTmp = Join-Path $RepoDir 'Saved\WaveB_GridShot'
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
New-Item -ItemType Directory -Force -Path $GridTmp | Out-Null

function Invoke-OffscreenUe {
    param([string]$Label, [string[]]$UeArgs, [int]$TimeoutSec = 180)
    Write-Host "=== WAVE B CAPTURE: $Label ==="
    $p = Start-Process -FilePath $UeExe -ArgumentList $UeArgs -NoNewWindow -PassThru
    $null = $p.Handle
    try { $p.PriorityClass = [System.Diagnostics.ProcessPriorityClass]::BelowNormal } catch {}
    if (-not $p.WaitForExit($TimeoutSec * 1000)) {
        try { $p.Kill() } catch {}
        throw "UE offscreen capture '$Label' timed out after ${TimeoutSec}s"
    }
    if ($null -ne $p.ExitCode -and $p.ExitCode -ne 0) {
        throw "UE offscreen capture '$Label' failed with exit code $($p.ExitCode)"
    }
}

if (-not $InnerRun) {
    $psExe = (Get-Process -Id $PID).Path
    & $psExe -NoProfile -ExecutionPolicy Bypass -File $GpuLock -TimeoutMinutes 25 -- $psExe -NoProfile -ExecutionPolicy Bypass -File $PSCommandPath -InnerRun
    exit $LASTEXITCODE
}

$env:TOUR_NO_DLSS = '1'

$MenuBase = @(
    $Project, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound',
    '-nop4', '-ResX=1920', '-ResY=1080', '-ForceRes', '-TourMenu', '-TourNoMenuSave'
)

$ShowroomShots = @(
    @{ File = '01_bmw_isle_of_man_green.png';  Car = 'BmwM4GT3';          Paint = 'isle-of-man-green'; Page = 'vehicle' },
    @{ File = '02_amg_solarbeam_yellow.png';   Car = 'MercedesAmgGT3Evo'; Paint = 'solarbeam-yellow';  Page = 'vehicle' },
    @{ File = '03_porsche_gt_silver.png';      Car = 'Porsche992GT3R';    Paint = 'gt-silver';         Page = 'vehicle' },
    @{ File = '04_huracan_arancio_borealis.png'; Car = 'GT3';             Paint = 'arancio-borealis';  Page = 'vehicle' },
    @{ File = '05_mclaren_papaya_spark.png';   Car = 'McLaren720SGT3';    Paint = 'papaya-spark';      Page = 'vehicle' },
    @{ File = '06_su7_parrot_green_clean.png'; Car = 'SU7';               Paint = 'verdant-emerald';   Page = 'vehicle' },
    @{ File = '07_garage_swatch_picker.png';   Car = 'GT3';               Paint = 'bianco-tricolore';  Page = 'vehicle' }
)

foreach ($s in $ShowroomShots) {
    $outPath = Join-Path $OutDir $s.File
    Invoke-OffscreenUe $s.File ($MenuBase + @(
        "-TourCar=$($s.Car)",
        "-TourPaint=$($s.Paint)",
        "-TourMenuPage=$($s.Page)",
        "-TourMenuShot=$outPath",
        '-TourMenuShotAt=5.0',
        '-ExecCmds=DisableAllScreenMessages'
    ))
}

# 8. Live 8-car diverse Silverstone mixed GT3 grid (Player in Huracan Iron Dames #83 + 7 curated AI)
$GridArgs = @(
    $Project, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound',
    '-nop4', '-ResX=1920', '-ResY=1080', '-ForceRes', '-NoMenu',
    '-TourCar=GT3', '-TourPaint=iron-dames-83', '-TourRaceMode=race', '-TourAICount=7',
    "-TourGridShot=$GridTmp"
)
Invoke-OffscreenUe '08_live_8car_diverse_grid.png' $GridArgs
$overview = Join-Path $GridTmp '01-initial-overview.png'
if (-not (Test-Path $overview)) {
    throw "Expected 8-car grid overview shot missing at $overview"
}
Copy-Item $overview (Join-Path $OutDir '08_live_8car_diverse_grid.png') -Force

Write-Host "ALL 8 WAVE B VISUAL PROOF PNGS CAPTURED IN $OutDir"
Get-ChildItem $OutDir -Filter '*.png' | Sort-Object Name | Format-Table Name, Length -AutoSize
