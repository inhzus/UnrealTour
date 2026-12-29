<#
.SYNOPSIS
    Reproducible Performance 2.0 Wave 2.1 4K 120Hz DLSS 4.5, Native TSR Dynamic Resolution,
    <= 8 GB VRAM Tiering, Showroom RT Pool, and RenderStability Verification Gate.

.DESCRIPTION
    Serializes every UE 5.9 GPU benchmark and visual capture strictly through Tools/WithGpuLock.ps1
    with -RenderOffScreen -unattended -nosplash -nosound -nop4. Produces CSV metrics, logs,
    visual parity screenshots, RenderStability JSON/heatmaps, and a machine-readable JSON summary.
#>
[CmdletBinding()]
param(
    [string]$OutDir = '',
    [ValidateSet('After', 'Before')]
    [string]$Side = 'After',
    [switch]$IncludeShots,
    [switch]$IncludeStability,
    [switch]$SkipDlssRuns
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoDir = Split-Path -Parent $PSScriptRoot
$Uproject = Join-Path $RepoDir 'UnrealTour.uproject'
$GpuLock  = Join-Path $RepoDir 'Tools\WithGpuLock.ps1'
$UeRoot   = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$UeExe    = Join-Path $UeRoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'

if ([string]::IsNullOrWhiteSpace($OutDir)) {
    $OutDir = Join-Path $RepoDir "Saved\Profiling\Perf20Wave21\$($Side.ToLowerInvariant())"
}
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null

$CsvSearchDirs = @(
    $OutDir,
    (Join-Path $RepoDir 'Saved\Profiling\CSV'),
    (Join-Path $env:LOCALAPPDATA 'UnrealEngine\5.9\Saved\Profiling\CSV')
)

function Invoke-CsvProbe {
    param([string]$Tag, [string[]]$ExtraArgs, [string]$ExecCmds, [int]$CsvFrames = 300)
    $logPath = Join-Path $OutDir "$Tag.log"
    $csvTarget = Join-Path $OutDir "$Tag.csv"
    if (Test-Path $logPath) { Remove-Item -Force $logPath }
    if (Test-Path $csvTarget) { Remove-Item -Force $csvTarget }
    $startTime = Get-Date
    $ueArgs = @(
        $Uproject, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound', '-nop4'
    ) + $ExtraArgs + @("-csvcaptureframes=$CsvFrames", '-csvGpuStats', "-ExecCmds=$ExecCmds", "-abslog=$logPath")
    Write-Host "[$Side][CSV] === $Tag ==="
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    & powershell -NoProfile -ExecutionPolicy Bypass -File $GpuLock -TimeoutMinutes 15 -- $UeExe @ueArgs
    $rc = $LASTEXITCODE
    $sw.Stop()
    Write-Host ("[$Side][CSV] {0} rc={1} ({2:N1}s)" -f $Tag, $rc, $sw.Elapsed.TotalSeconds)
    if ($rc -ne 0) { throw "UE probe $Tag failed with exit code $rc (see $logPath)" }
    if (-not (Test-Path $csvTarget)) {
        $newest = $null
        foreach ($d in $CsvSearchDirs) {
            if (Test-Path $d) {
                $cand = Get-ChildItem -Path $d -Filter '*.csv' -File -ErrorAction SilentlyContinue |
                    Where-Object { $_.LastWriteTime -ge $startTime.AddSeconds(-2) -and $_.Name -like 'Profile(*' } |
                    Sort-Object LastWriteTime -Descending | Select-Object -First 1
                if ($cand -and ($null -eq $newest -or $cand.LastWriteTime -gt $newest.LastWriteTime)) { $newest = $cand }
            }
        }
        if ($newest) {
            Copy-Item -LiteralPath $newest.FullName -Destination $csvTarget -Force
            Write-Host "[$Side][CSV] Copied $($newest.Name) -> $Tag.csv ($($newest.Length) B)"
        } else {
            Write-Warning "[$Side][CSV] Missing CSV for $Tag!"
        }
    }
}

function Invoke-Shot {
    param([string]$Tag, [string[]]$ExtraArgs, [string]$ExecCmds, [string]$SrcFile, [string]$DstName)
    $dst = Join-Path $OutDir $DstName
    $log = Join-Path $OutDir "$Tag.log"
    if ($SrcFile -and (Test-Path $SrcFile)) { Remove-Item -Force $SrcFile }
    if (Test-Path $dst) { Remove-Item -Force $dst }
    $ueArgs = @(
        $Uproject, '-game', '-RenderOffScreen', '-unattended', '-nosplash', '-nosound', '-nop4'
    ) + $ExtraArgs + @("-ExecCmds=$ExecCmds", "-abslog=$log")
    Write-Host "[$Side][Shot] === $Tag ==="
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    & powershell -NoProfile -ExecutionPolicy Bypass -File $GpuLock -TimeoutMinutes 10 -- $UeExe @ueArgs
    $rc = $LASTEXITCODE
    $sw.Stop()
    Write-Host ("[$Side][Shot] {0} rc={1} ({2:N1}s)" -f $Tag, $rc, $sw.Elapsed.TotalSeconds)
    if ($rc -ne 0) { throw "Shot capture $Tag failed with exit code $rc (see $log)" }
    if ($SrcFile -and (Test-Path $SrcFile)) { Copy-Item -LiteralPath $SrcFile -Destination $dst -Force }
}

function Invoke-RenderStability {
    param([string]$Tag, [string]$Weather)
    $renderDir = Join-Path $RepoDir 'Saved\Rendering'
    if (Test-Path $renderDir) {
        Get-ChildItem -Path $renderDir -Filter 'frame-*.png' -ErrorAction SilentlyContinue | Remove-Item -Force
    }
    $logPath = Join-Path $OutDir "stability_$Tag.log"
    $jsonOut = Join-Path $OutDir "stability_$Tag.json"
    $heatmap = Join-Path $OutDir "stability_${Tag}_delta.png"
    if (Test-Path $logPath) { Remove-Item -Force $logPath }
    $ueArgs = @(
        $Uproject, '-game', '-RenderOffScreen', '-windowed', '-ForceRes', '-ResX=1600', '-ResY=900',
        '-unattended', '-nosound', '-nosplash', '-nop4', '-NoLiveCoding', '-benchmark',
        '-UseFixedTimeStep', '-FPS=60', '-TourCar=GT3', '-TourRaceMode=Qualifying', '-TourTrack=silverstone',
        "-TourWeather=$Weather", '-TourTimeOfDay=noon', '-TourSequence', '-TourStability',
        '-ExecCmds=Scalability 3', "-abslog=$logPath"
    )
    Write-Host "[$Side][Stability] === $Tag ($Weather) ==="
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    & powershell -NoProfile -ExecutionPolicy Bypass -File $GpuLock -TimeoutMinutes 15 -- $UeExe @ueArgs
    $rc = $LASTEXITCODE
    $sw.Stop()
    Write-Host ("[$Side][Stability] UE rc={0} ({1:N1}s)" -f $rc, $sw.Elapsed.TotalSeconds)
    if ($rc -ne 0) { throw "RenderStability UE run $Tag failed with exit code $rc" }
    $pyOut = & python (Join-Path $RepoDir 'Tools\RenderStability.py') $renderDir --max-stand-delta 1.40 --heatmap $heatmap 2>&1
    $pyRc = $LASTEXITCODE
    $pyOut | Out-File -FilePath $jsonOut -Encoding utf8
    Write-Host "[$Side][Stability] RenderStability.py rc=$pyRc"
    Write-Host ($pyOut -join "`n")
    if ($pyRc -ne 0) { throw "RenderStability.py gate failed for $Tag (rc=$pyRc)" }
}

$BaseCmd = 'Scalability 3, t.MaxFPS 0, r.VSync 0, r.GPUStatsMaxQueriesPerFrame 2048'

function TrackArgs4k {
    param([string]$Track, [string]$Weather, [string]$Upscaler = 'Native', [string[]]$Extra = @())
    return @('-ResX=3840', '-ResY=2160', '-TourCar=GT3', '-TourSpectate',
             '-TourAICount=8', '-TourFocusCar=7', '-TourNoTvCam',
             "-TourTrack=$Track", "-TourWeather=$Weather", '-TourTimeOfDay=noon',
             "-TourUpscaler=$Upscaler", '-TourMeasure') + $Extra
}

$MenuGt34k = @('-ResX=3840', '-ResY=2160', '-TourMenu', '-TourCar=GT3', '-TourMenuBench=6', '-TourNoMenuSave')

# 1. Showroom 4K RT Pool & 8 GB VRAM Tier
Invoke-CsvProbe -Tag 'menu_gt3_4k'        -ExtraArgs $MenuGt34k                               -ExecCmds $BaseCmd -CsvFrames 240
Invoke-CsvProbe -Tag 'menu_gt3_4k_vram8gb'-ExtraArgs ($MenuGt34k + @('-TourVramBudgetMB=8192')) -ExecCmds $BaseCmd -CsvFrames 240

# 2. Silverstone Clear 4K (Native TSR, TSR DynamicRes 120Hz, DLSS 4.5 Q/B/P + RR)
Invoke-CsvProbe -Tag 'silv_clear_4k_native' -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'Native') -ExecCmds $BaseCmd -CsvFrames 300
Invoke-CsvProbe -Tag 'silv_clear_4k_dynres' -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'TSRDynamic' @('-TourDynamicResTargetFps=100', '-TourDynamicResMinPct=75', '-TourDynamicResMaxPct=100')) -ExecCmds $BaseCmd -CsvFrames 300
if (-not $SkipDlssRuns) {
    Invoke-CsvProbe -Tag 'silv_clear_4k_dlssq'    -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'DLSSQuality')               -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_clear_4k_dlssb'    -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'DLSSBalanced')              -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_clear_4k_dlssp'    -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'DLSSPerformance')           -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_clear_4k_dlssq_rr' -ExtraArgs (TrackArgs4k 'silverstone' 'clear' 'DLSSQuality' @('-TourRR=1')) -ExecCmds $BaseCmd -CsvFrames 300
}

# 3. Silverstone HeavyRain 4K (Native TSR, TSR DynamicRes 90Hz, DLSS 4.5 Q/B/P, <= 8 GB VRAM Tier)
Invoke-CsvProbe -Tag 'silv_rain_4k_native'        -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'Native') -ExecCmds $BaseCmd -CsvFrames 300
Invoke-CsvProbe -Tag 'silv_rain_4k_dynres'        -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'TSRDynamic' @('-TourDynamicResTargetFps=90', '-TourDynamicResMinPct=75', '-TourDynamicResMaxPct=100')) -ExecCmds $BaseCmd -CsvFrames 300
Invoke-CsvProbe -Tag 'silv_rain_4k_vram8gb'       -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'Native' @('-TourVramBudgetMB=8192')) -ExecCmds $BaseCmd -CsvFrames 300
if (-not $SkipDlssRuns) {
    Invoke-CsvProbe -Tag 'silv_rain_4k_dlssq'        -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'DLSSQuality')     -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_rain_4k_dlssb'        -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'DLSSBalanced')    -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_rain_4k_dlssp'        -ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'DLSSPerformance') -ExecCmds $BaseCmd -CsvFrames 300
    Invoke-CsvProbe -Tag 'silv_rain_4k_vram8gb_dlssq'-ExtraArgs (TrackArgs4k 'silverstone' 'heavyrain' 'DLSSQuality' @('-TourVramBudgetMB=8192')) -ExecCmds $BaseCmd -CsvFrames 300
}

# 4. Optional Visual Parity Reference Shots (Showroom GT3/SU7/Garage + On-Track Clear/HeavyRain + 8GB Tier)
if ($IncludeShots) {
    $ShowroomGt3Shot = Join-Path $OutDir 'shot_showroom_gt3_4k.png'
    $ShowroomSu7Shot = Join-Path $OutDir 'shot_showroom_su7_4k.png'
    $ShowroomGarageShot = Join-Path $OutDir 'shot_showroom_garage_4k.png'
    Invoke-Shot -Tag 'shot_showroom_gt3_4k'    -ExtraArgs @('-ResX=3840','-ResY=2160','-ForceRes','-TourMenu','-TourCar=GT3','-TourNoMenuSave',"-TourMenuShot=$ShowroomGt3Shot",'-TourMenuShotAt=2.0') -ExecCmds 'Scalability 3' -SrcFile '' -DstName 'shot_showroom_gt3_4k.png'
    Invoke-Shot -Tag 'shot_showroom_su7_4k'    -ExtraArgs @('-ResX=3840','-ResY=2160','-ForceRes','-TourMenu','-TourCar=SU7','-TourNoMenuSave',"-TourMenuShot=$ShowroomSu7Shot",'-TourMenuShotAt=2.0') -ExecCmds 'Scalability 3' -SrcFile '' -DstName 'shot_showroom_su7_4k.png'
    Invoke-Shot -Tag 'shot_showroom_garage_4k' -ExtraArgs @('-ResX=3840','-ResY=2160','-ForceRes','-TourMenu','-TourCar=GT3','-TourMenuPage=garage','-TourNoMenuSave',"-TourMenuShot=$ShowroomGarageShot",'-TourMenuShotAt=2.0') -ExecCmds 'Scalability 3' -SrcFile '' -DstName 'shot_showroom_garage_4k.png'

    $Hud4kBase = @('-ResX=3840','-ResY=2160','-ForceRes','-UseFixedTimeStep','-FPS=60','-TourCar=GT3',
                   '-TourSpectate','-TourAICount=8','-TourFocusCar=7','-TourNoTvCam','-TourHudShot')
    $pfx = "p20_${Side}"
    Invoke-Shot -Tag 'shot_silv_clear_4k' -ExtraArgs ($Hud4kBase + @('-TourTrack=silverstone','-TourWeather=clear',    '-TourTimeOfDay=noon',"-TourHudShotTag=${pfx}_silv_clear")) -ExecCmds 'Scalability 3' -SrcFile (Join-Path $RepoDir "Saved\HudShots\${pfx}_silv_clear-normal.png") -DstName 'shot_silv_clear_4k.png'
    Invoke-Shot -Tag 'shot_silv_rain_4k'  -ExtraArgs ($Hud4kBase + @('-TourTrack=silverstone','-TourWeather=heavyrain','-TourTimeOfDay=noon',"-TourHudShotTag=${pfx}_silv_rain"))  -ExecCmds 'Scalability 3' -SrcFile (Join-Path $RepoDir "Saved\HudShots\${pfx}_silv_rain-normal.png")  -DstName 'shot_silv_rain_4k.png'
    Invoke-Shot -Tag 'shot_silv_rain_8gb_4k' -ExtraArgs ($Hud4kBase + @('-TourTrack=silverstone','-TourWeather=heavyrain','-TourTimeOfDay=noon','-TourVramBudgetMB=8192',"-TourHudShotTag=${pfx}_silv_rain_8gb")) -ExecCmds 'Scalability 3' -SrcFile (Join-Path $RepoDir "Saved\HudShots\${pfx}_silv_rain_8gb-normal.png") -DstName 'shot_silv_rain_8gb_4k.png'
}

# 5. Optional RenderStability Gate (<= 1.40, zero loosened thresholds)
if ($IncludeStability) {
    Invoke-RenderStability -Tag 'silv_clear' -Weather 'clear'
    Invoke-RenderStability -Tag 'silv_rain'  -Weather 'heavyrain'
}

Write-Host "[$Side] Perf 2.0 Wave 2.1 Gate COMPLETE -> $OutDir"
