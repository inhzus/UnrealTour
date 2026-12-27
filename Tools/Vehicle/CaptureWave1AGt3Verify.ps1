<#
.SYNOPSIS
    Strictly offscreen 1080p visual verification capture for all 3 Wave 1A GT3 cars
    under Docs/Vehicles/gt3-wave1a/ (wrapped in Tools/WithGpuLock.ps1, BelowNormal priority).

.DESCRIPTION
    Captures for each of MercedesAmgGT3Evo, BmwM4GT3, and McLaren720SGT3:
      1. Showroom 3/4 view (<slug>-showroom-34.png)
      2. Showroom Rear view (<slug>-showroom-rear.png, proving Showroom Brake=0.0)
      3. Rear Taillight Audit: close-brake0, close-brake1, distant28m-brake0, distant28m-brake1
      4. On-Track Chase Framing (<slug>-chase-track.png)
      5. Left & Right Side Profiles (<slug>-side-left.png, <slug>-side-right.png)
#>
param(
    [string[]]$Cars = @('MercedesAmgGT3Evo', 'BmwM4GT3', 'McLaren720SGT3'),
    [switch]$InnerRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoDir = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
$Project = Join-Path $RepoDir 'UnrealTour.uproject'
$UeRoot  = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$UeExe   = Join-Path $UeRoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$GpuLock = Join-Path $RepoDir 'Tools\WithGpuLock.ps1'
$OutDir  = Join-Path $RepoDir 'Docs\Vehicles\gt3-wave1a'
$ShotDir = Join-Path $RepoDir 'Saved\Screenshots\WindowsEditor'
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$Common = @(
    $Project, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound',
    '-nop4', '-ResX=1920', '-ResY=1080', '-ForceRes', '-NoMenu'
)

function Invoke-OffscreenUe {
    param([string]$Label, [string[]]$UeArgs, [int]$TimeoutSec = 180)
    Write-Host "=== CAPTURE: $Label ==="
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
    & $psExe -NoProfile -ExecutionPolicy Bypass -File $GpuLock -TimeoutMinutes 25 -- $psExe -NoProfile -ExecutionPolicy Bypass -File $PSCommandPath -InnerRun -Cars ($Cars -join ',')
    exit $LASTEXITCODE
}

if ($Cars.Count -eq 1 -and $Cars[0].Contains(',')) {
    $Cars = $Cars[0].Split(',') | ForEach-Object { $_.Trim() } | Where-Object { $_ }
}

foreach ($car in $Cars) {
    $slug = $car.ToLowerInvariant()

    # 1. Showroom 3/4 (menu mode requires -TourMenu!)
    $menuCommon = @(
        $Project, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound',
        '-nop4', '-ResX=1920', '-ResY=1080', '-ForceRes', '-TourMenu', "-TourCar=$car", '-TourNoMenuSave'
    )
    Invoke-OffscreenUe "$car Showroom 3/4" ($menuCommon + @(
        "-TourMenuShot=$(Join-Path $OutDir "$slug-showroom-34.png")",
        '-TourMenuPage=vehicle', '-TourMenuShotAt=2.0'
    ))

    # 2. Showroom Rear (proves Brake=0.0 idle in Showroom)
    Invoke-OffscreenUe "$car Showroom Rear" ($menuCommon + @(
        "-TourMenuShot=$(Join-Path $OutDir "$slug-showroom-rear.png")",
        '-TourMenuPage=vehicle', '-TourMenuRear', '-TourMenuShotAt=2.0'
    ))

    # 3. Taillight Audit (Close Brake=0 vs Brake=1 + Distant >35m Brake=0 vs Brake=1)
    Invoke-OffscreenUe "$car Taillight Audit" ($Common + @(
        "-TourCar=$car", "-TourTaillightAudit=$OutDir"
    ))

    # 4. On-Track Chase Framing (with HUD clearance)
    Invoke-OffscreenUe "$car Chase Framing" ($Common + @(
        "-TourCar=$car",
        "-TourHudShot=$(Join-Path $OutDir "$slug-chase-track.png")",
        '-TourHudShotAt=2.0'
    ))

    # 5. Left & Right Side Profiles via -TourPhoto -TourSide (extract shots 4 & 5)
    if (Test-Path $ShotDir) {
        Get-ChildItem $ShotDir -Filter 'ScreenShot*.png' | Remove-Item -Force -ErrorAction SilentlyContinue
    }
    Invoke-OffscreenUe "$car Left/Right Side Profiles" ($Common + @(
        "-TourCar=$car", '-TourPhoto', '-TourSide'
    ))
    $shots = @(Get-ChildItem $ShotDir -Filter 'ScreenShot*.png' -ErrorAction SilentlyContinue | Sort-Object Name)
    if ($shots.Count -ge 5) {
        Copy-Item $shots[3].FullName (Join-Path $OutDir "$slug-side-left.png") -Force
        Copy-Item $shots[4].FullName (Join-Path $OutDir "$slug-side-right.png") -Force
        Write-Host "  Saved side profiles: $slug-side-left.png, $slug-side-right.png (from $($shots.Count) shots)"
    } else {
        Write-Warning "Expected >=5 screenshots for $car side profiles, found $($shots.Count)"
    }
}
Write-Host "ALL WAVE 1A GT3 VERIFICATION PNGS CAPTURED IN $OutDir"
Get-ChildItem $OutDir -Filter '*.png' | Sort-Object Name | Format-Table Name, Length -AutoSize
