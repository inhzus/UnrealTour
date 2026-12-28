<#
.SYNOPSIS
    Post-Build Epic 1-Lap Random-Car / Random-Camera OSS Showcase Publisher for UnrealTour.

.DESCRIPTION
    Selects a uniform-random vehicle (all 6 playable vehicles), camera mode
    (Close Chase, Far Chase, Hood, TV Director), and circuit (all registered
    circuits, auto-extensible when new tracks such as Monza land), runs 1 full
    lap at Epic quality strictly offscreen under Tools/WithGpuLock.ps1 against
    an already-built project root (default: canonical C:\Users\suun\code\UnrealTour,
    zero rebuild), encodes a mobile/browser-ready 1080p H.264 faststart MP4 via
    ffmpeg, uploads it to Alibaba Cloud OSS via Tools/UploadOssShowcase.py
    (reading ~/.aws/credentials [unrealtour-oss] at runtime — zero secrets in
    repo/scripts/logs), verifies the 7-day presigned HTTPS GET URL, cleans up
    temporary raw PNG frames and scratch files, and outputs a structured summary.

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot C:\Users\suun\code\UnrealTour

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -Car Porsche992GT3R -Track Suzuka -Camera TvDirector -DryRun
#>

[CmdletBinding()]
param(
    [string]$ProjectRoot = 'C:\Users\suun\code\UnrealTour',
    [string]$Car = '',
    [string]$Track = '',
    [string]$Camera = '',
    [ValidateSet('Low', 'Medium', 'High', 'Epic', 'Ultra')]
    [string]$Quality = 'Epic',
    [ValidateRange(15, 60)]
    [int]$Fps = 30,
    [ValidateRange(640, 3840)]
    [int]$Width = 1920,
    [ValidateRange(360, 2160)]
    [int]$Height = 1080,
    [ValidateSet('Low', 'Medium', 'High')]
    [string]$AiDifficulty = 'High',
    [ValidateRange(2, 8)]
    [int]$SpectateAiCount = 4,
    [ValidateSet('auto', 'morning', 'noon', 'dusk')]
    [string]$TimeOfDay = 'noon',
    [ValidateSet('clear', 'cloudy', 'overcast')]
    [string]$Weather = 'clear',
    [string]$OssProfile = 'unrealtour-oss',
    [string]$OssBucket = 'inhzus',
    [string]$OssEndpoint = 'oss-cn-hangzhou.aliyuncs.com',
    [string]$OssPrefix = 'unrealtour/showcase',
    [ValidateRange(1, 30)]
    [int]$ExpiresDays = 7,
    [ValidateRange(60, 7200)]
    [int]$CaptureTimeoutSeconds = 1800,
    [ValidateRange(5, 240)]
    [int]$GpuLockTimeoutMinutes = 35,
    [string]$SampleFramesDir = '',
    [string]$SaveMp4CopyPath = '',
    [string]$JsonOutputPath = '',
    [switch]$SkipUpload,
    [switch]$KeepLocalFiles,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$ScriptDir = $PSScriptRoot
$GpuLockScript = Join-Path $ScriptDir 'WithGpuLock.ps1'
$OssUploadScript = Join-Path $ScriptDir 'UploadOssShowcase.py'

function Write-ShowcaseLog {
    param([string]$Message, [string]$Level = 'INFO')
    $ts = (Get-Date).ToString('HH:mm:ss')
    switch ($Level) {
        'WARN'  { Write-Warning "[ShowcaseLap][$ts] $Message" }
        'ERROR' { Write-Host "[ShowcaseLap][$ts][ERROR] $Message" -ForegroundColor Red }
        'OK'    { Write-Host "[ShowcaseLap][$ts][OK] $Message" -ForegroundColor Green }
        default { Write-Host "[ShowcaseLap][$ts] $Message" }
    }
}

function Get-CryptoRandomIndex {
    param([int]$Count)
    if ($Count -le 1) { return 0 }
    $bytes = New-Object byte[] 4
    $rng = [System.Security.Cryptography.RandomNumberGenerator]::Create()
    try {
        $limit = [uint64][uint32]::MaxValue - (([uint64][uint32]::MaxValue + 1UL) % [uint64]$Count)
        while ($true) {
            $rng.GetBytes($bytes)
            $val = [BitConverter]::ToUInt32($bytes, 0)
            if ($val -le $limit) {
                return [int]($val % [uint32]$Count)
            }
        }
    } finally {
        $rng.Dispose()
    }
}

function Resolve-VehicleCatalog {
    return @(
        [pscustomobject]@{
            CliId       = 'SU7'
            Slug        = 'su7-ultra'
            DisplayName = 'Xiaomi SU7 Ultra'
            Aliases     = @('su7', 'su7-ultra', 'su7 ultra', 'xiaomi su7 ultra', 'ultra')
        },
        [pscustomobject]@{
            CliId       = 'GT3'
            Slug        = 'huracan-gt3'
            DisplayName = 'Lamborghini Huracan GT3'
            Aliases     = @('gt3', 'huracan', 'huracan-gt3', 'huracan gt3', 'lamborghini huracan gt3')
        },
        [pscustomobject]@{
            CliId       = 'Porsche992GT3R'
            Slug        = 'porsche-992-gt3-r'
            DisplayName = 'Porsche 911 GT3 R (992)'
            Aliases     = @('porsche992gt3r', 'porsche-992-gt3-r', 'porsche 992 gt3 r', 'porsche 911 gt3 r (992)', '992', 'porsche')
        },
        [pscustomobject]@{
            CliId       = 'MercedesAmgGT3Evo'
            Slug        = 'amg-gt3-evo'
            DisplayName = 'Mercedes-AMG GT3 Evo'
            Aliases     = @('mercedesamggt3evo', 'mercedes-amg-gt3-evo', 'amg-gt3-evo', 'amg gt3 evo', 'mercedes-amg gt3 evo', 'amg')
        },
        [pscustomobject]@{
            CliId       = 'BmwM4GT3'
            Slug        = 'bmw-m4-gt3'
            DisplayName = 'BMW M4 GT3'
            Aliases     = @('bmwm4gt3', 'bmw-m4-gt3', 'bmw m4 gt3', 'm4', 'bmw')
        },
        [pscustomobject]@{
            CliId       = 'McLaren720SGT3'
            Slug        = 'mclaren-720s-gt3'
            DisplayName = 'McLaren 720S GT3'
            Aliases     = @('mclaren720sgt3', 'mclaren-720s-gt3', 'mclaren 720s gt3', '720s', 'mclaren')
        }
    )
}

function Resolve-TrackCatalog {
    param([string]$RootPath)

    $known = [ordered]@{
        'silverstone-2024-gp' = [pscustomobject]@{
            CliId       = 'silverstone-2024-gp'
            Slug        = 'silverstone'
            DisplayName = 'Silverstone Circuit'
            Aliases     = @('silverstone', 'silverstone-2024-gp', 'silverstone gp', 'silverstone circuit')
        }
        'spa-francorchamps-gp' = [pscustomobject]@{
            CliId       = 'spa-francorchamps-gp'
            Slug        = 'spa'
            DisplayName = 'Circuit de Spa-Francorchamps'
            Aliases     = @('spa', 'spa-francorchamps', 'spa-francorchamps-gp', 'circuit de spa-francorchamps')
        }
        'suzuka-gp' = [pscustomobject]@{
            CliId       = 'suzuka-gp'
            Slug        = 'suzuka'
            DisplayName = 'Suzuka Circuit'
            Aliases     = @('suzuka', 'suzuka-gp', 'suzuka circuit')
        }
    }

    # Auto-discover additional circuits registered in TourTrackRegistry.cpp (e.g., Monza when landed).
    $registryCpp = Join-Path $RootPath 'Source\UnrealTour\Track\TourTrackRegistry.cpp'
    if (Test-Path -LiteralPath $registryCpp) {
        $lines = Get-Content -LiteralPath $registryCpp -ErrorAction SilentlyContinue
        for ($idx = 0; $idx -lt $lines.Count; $idx++) {
            if ($lines[$idx] -match 'TrackId\s*=\s*FName\s*\(\s*TEXT\s*\(\s*"([^"]+)"\s*\)\s*\)') {
                $tid = $Matches[1].Trim()
                if (-not $known.Contains($tid)) {
                    $disp = $tid
                    for ($j = $idx + 1; $j -lt [Math]::Min($lines.Count, $idx + 6); $j++) {
                        if ($lines[$j] -match 'DisplayName\s*=\s*TEXT\s*\(\s*"([^"]+)"\s*\)') {
                            $disp = $Matches[1].Trim()
                            break
                        }
                    }
                    $slug = ($tid.ToLowerInvariant() -replace '-gp$','' -replace '[^a-z0-9]+','-').Trim('-')
                    $known[$tid] = [pscustomobject]@{
                        CliId       = $tid
                        Slug        = $slug
                        DisplayName = $disp
                        Aliases     = @($tid.ToLowerInvariant(), $slug, $disp.ToLowerInvariant())
                    }
                }
            }
        }
    }

    return @($known.Values)
}

function Resolve-CameraCatalog {
    # Exact gameplay & broadcast camera modes supported by UnrealTour on c6dc7eb
    # (TourChaseCamera::EView::{Close, Far, Hood} + Spectate Broadcast TV Director).
    return @(
        [pscustomobject]@{
            Id          = 'Close'
            Slug        = 'close-chase'
            DisplayName = 'Close Chase'
            IniView     = 'close'
            IsTvDirector = $false
            Aliases     = @('close', 'close-chase', 'close chase', 'chase')
        },
        [pscustomobject]@{
            Id          = 'Far'
            Slug        = 'far-chase'
            DisplayName = 'Far Chase'
            IniView     = 'far'
            IsTvDirector = $false
            Aliases     = @('far', 'far-chase', 'far chase')
        },
        [pscustomobject]@{
            Id          = 'Hood'
            Slug        = 'hood'
            DisplayName = 'Hood'
            IniView     = 'hood'
            IsTvDirector = $false
            Aliases     = @('hood', 'cowl', 'bonnet')
        },
        [pscustomobject]@{
            Id          = 'TvDirector'
            Slug        = 'tv-director'
            DisplayName = 'TV Director'
            IniView     = 'close'
            IsTvDirector = $true
            Aliases     = @('tvdirector', 'tv-director', 'tv director', 'tv', 'broadcast', 'spectate')
        }
    )
}

function Select-CatalogItem {
    param(
        [array]$Catalog,
        [string]$Requested,
        [string]$KindName
    )
    if ([string]::IsNullOrWhiteSpace($Requested)) {
        $pickIdx = Get-CryptoRandomIndex -Count $Catalog.Count
        return $Catalog[$pickIdx]
    }
    $norm = $Requested.Trim().ToLowerInvariant()
    foreach ($item in $Catalog) {
        if ($item.Aliases -contains $norm) { return $item }
        if (($item.PSObject.Properties.Name -contains 'CliId') -and $item.CliId.ToLowerInvariant() -eq $norm) { return $item }
        if (($item.PSObject.Properties.Name -contains 'Id') -and $item.Id.ToLowerInvariant() -eq $norm) { return $item }
        if ($item.Slug.ToLowerInvariant() -eq $norm) { return $item }
        if ($item.DisplayName.ToLowerInvariant() -eq $norm) { return $item }
    }
    $valid = ($Catalog | ForEach-Object { $_.DisplayName }) -join ', '
    throw "Unknown $KindName '$Requested'. Valid options: $valid"
}

function Get-GitShortSha {
    param([string]$RepoPath)
    try {
        $sha = (& git -C $RepoPath rev-parse --short HEAD 2>$null | Out-String).Trim()
        if ($LASTEXITCODE -eq 0 -and -not [string]::IsNullOrWhiteSpace($sha)) {
            return $sha
        }
    } catch { }
    return 'unknown'
}

function Find-ToolPath {
    param([string]$Name)
    $cmd = Get-Command $Name -ErrorAction SilentlyContinue
    if ($cmd) { return $cmd.Source }
    throw "Required tool '$Name' was not found on PATH."
}

function Write-ShowcaseSettingsIni {
    param(
        [string]$Path,
        [string]$IniCameraView,
        [string]$QualityPreset,
        [string]$Difficulty
    )
    $qualityKey = switch ($QualityPreset.ToLowerInvariant()) {
        'low'    { 'low' }
        'medium' { 'medium' }
        'high'   { 'high' }
        'epic'   { 'epic' }
        'ultra'  { 'cinematic' }
        default  { 'epic' }
    }
    $diffKey = $Difficulty.ToLowerInvariant()
    $iniText = @"
[Interface]
Language=en

[AI]
Difficulty=$diffKey
SpeedCapKph=0

[Camera]
View=$IniCameraView
FovOffsetDeg=0
HeightOffsetCm=0

[Display]
Hud=true
ProximityRadar=true
PerfOverlay=off
WindowMode=default
Resolution=default
VSync=false
FpsCap=120
Quality=$qualityKey
Reflections=true
Clouds=true

[Upscaling]
Mode=native
Reflex=false
RayReconstruction=false
FrameGeneration=0
"@
    Set-Content -LiteralPath $Path -Value $iniText -Encoding ASCII
}

function Parse-LapTimeFromLog {
    param([string]$LogPath, [bool]$IsTvDirector)
    if (-not (Test-Path -LiteralPath $LogPath)) { return $null }
    $content = Get-Content -LiteralPath $LogPath -ErrorAction SilentlyContinue
    if (-not $content) { return $null }

    foreach ($line in $content) {
        if ($line -match 'TOUR AI lap=1 time=([\d.]+)') {
            return [math]::Round([double]$Matches[1], 3)
        }
    }
    foreach ($line in $content) {
        if ($line -match 'TOUR FINISH car=0\s+\[[^\]]+\]\s+laps=1\s+rawTime=([\d.]+)s') {
            return [math]::Round([double]$Matches[1], 3)
        }
    }
    if ($IsTvDirector) {
        foreach ($line in $content) {
            if ($line -match 'TOUR MULTI AI (?:PASS|FAIL) cars=\d+ goalLaps=\d+ time=([\d.]+)\s*s') {
                return [math]::Round([double]$Matches[1], 3)
            }
        }
    }
    return $null
}

# --- Main flow ---
$resolvedProjectRoot = [System.IO.Path]::GetFullPath($ProjectRoot)
$uprojectPath = Join-Path $resolvedProjectRoot 'UnrealTour.uproject'
$moduleDll = Join-Path $resolvedProjectRoot 'Binaries\Win64\UnrealEditor-UnrealTour.dll'
$ueRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$ueExe = Join-Path $ueRoot 'Engine\Binaries\Win64\UnrealEditor.exe'

if (-not (Test-Path -LiteralPath $uprojectPath)) {
    throw "UnrealTour.uproject not found at '$uprojectPath'."
}
if (-not (Test-Path -LiteralPath $moduleDll)) {
    throw "Built project module not found at '$moduleDll'. Build canonical main before publishing a showcase lap."
}
if (-not (Test-Path -LiteralPath $ueExe)) {
    throw "UnrealEditor.exe not found at '$ueExe'. Set UE_ROOT to your UE 5.9 install directory."
}
if (-not (Test-Path -LiteralPath $GpuLockScript)) {
    throw "GPU lock wrapper not found at '$GpuLockScript'."
}
if (-not $SkipUpload -and -not (Test-Path -LiteralPath $OssUploadScript)) {
    throw "OSS upload helper not found at '$OssUploadScript'."
}

$ffmpegExe = Find-ToolPath 'ffmpeg'
$ffprobeExe = Find-ToolPath 'ffprobe'
$miseExe = if (-not $SkipUpload) { Find-ToolPath 'mise' } else { '' }

$vehicles = Resolve-VehicleCatalog
$tracks = Resolve-TrackCatalog -RootPath $resolvedProjectRoot
$cameras = Resolve-CameraCatalog

$chosenCar = Select-CatalogItem -Catalog $vehicles -Requested $Car -KindName 'vehicle'
$chosenTrack = Select-CatalogItem -Catalog $tracks -Requested $Track -KindName 'track'
$chosenCamera = Select-CatalogItem -Catalog $cameras -Requested $Camera -KindName 'camera'

$commitSha = Get-GitShortSha -RepoPath $resolvedProjectRoot
$stamp = (Get-Date).ToString('yyyyMMdd_HHmmss')
$prefixClean = $OssPrefix.Trim('/')
$fileStem = '{0}_{1}_{2}_{3}_{4}' -f $stamp, $commitSha, $chosenTrack.Slug, $chosenCar.Slug, $chosenCamera.Slug
$objectKey = '{0}/{1}.mp4' -f $prefixClean, $fileStem

Write-ShowcaseLog ("Selected Showcase Run: commit={0} track={1} ({2}) car={3} ({4}) camera={5} quality={6} {7}x{8}@{9}fps tod={10} weather={11}" -f `
    $commitSha, $chosenTrack.DisplayName, $chosenTrack.CliId, $chosenCar.DisplayName, $chosenCar.CliId, `
    $chosenCamera.DisplayName, $Quality, $Width, $Height, $Fps, $TimeOfDay, $Weather)
Write-ShowcaseLog ("Target OSS ObjectKey: {0}" -f $objectKey)

$workDir = Join-Path $resolvedProjectRoot ("Saved\ShowcaseLap\work_{0}" -f $fileStem)
$settingsIniPath = Join-Path $workDir 'showcase_settings.ini'
$gameLogPath = Join-Path $workDir 'game.log'
$mp4Path = Join-Path $workDir ("{0}.mp4" -f $fileStem)
$screenshotsDir = Join-Path $resolvedProjectRoot 'Saved\Screenshots\WindowsEditor'

# Build UnrealEditor arguments (strictly offscreen, unattended, zero popups, zero fullscreen).
$ueArgs = @(
    ('"{0}"' -f $uprojectPath),
    '-game',
    '-RenderOffscreen',
    '-windowed',
    ('-ResX={0}' -f $Width),
    ('-ResY={0}' -f $Height),
    '-ForceRes',
    '-unattended',
    '-nosound',
    '-nosplash',
    '-nop4',
    '-NoLiveCoding',
    '-benchmark',
    '-UseFixedTimeStep',
    ('-FPS={0}' -f $Fps),
    '-DUMPMOVIE',
    '-TourNoMenuSave',
    ('-TourSettingsFile="{0}"' -f $settingsIniPath),
    ('-TourTrack={0}' -f $chosenTrack.CliId),
    ('-TourCar={0}' -f $chosenCar.CliId),
    ('-TourAIDifficulty={0}' -f $AiDifficulty.ToLowerInvariant()),
    ('-TourTimeOfDay={0}' -f $TimeOfDay),
    ('-TourWeather={0}' -f $Weather),
    '-TourAILaps=1',
    ('-TourOutput="{0}"' -f $workDir),
    ('-abslog="{0}"' -f $gameLogPath)
)

if ($chosenCamera.IsTvDirector) {
    $ueArgs += @(
        '-TourSpectate',
        '-TourTvCam',
        '-TourCustomAILineup=false',
        ('-TourAICount={0}' -f $SpectateAiCount),
        '-TourFocusCar=0'
    )
} else {
    $ueArgs += @('-TourAI')
}

if ($DryRun) {
    $drySummary = [ordered]@{
        DryRun       = $true
        CommitSha    = $commitSha
        ProjectRoot  = $resolvedProjectRoot
        Track        = $chosenTrack.DisplayName
        TrackId      = $chosenTrack.CliId
        Car          = $chosenCar.DisplayName
        CarId        = $chosenCar.CliId
        Camera       = $chosenCamera.DisplayName
        CameraId     = $chosenCamera.Id
        Quality      = $Quality
        Resolution   = ('{0}x{1}' -f $Width, $Height)
        Fps          = $Fps
        TimeOfDay    = $TimeOfDay
        Weather      = $Weather
        ObjectKey    = $objectKey
        UeExe        = $ueExe
        UeArgs       = $ueArgs
    }
    $drySummary | ConvertTo-Json -Depth 5
    exit 0
}

# Advisory check for live UnrealEditor processes (never kill any running UnrealEditor process!).
$runningUe = @(Get-Process -Name 'UnrealEditor', 'UnrealEditor-Cmd' -ErrorAction SilentlyContinue)
if ($runningUe.Count -gt 0) {
    $desc = ($runningUe | ForEach-Object { "$($_.ProcessName)(PID=$($_.Id))" }) -join ', '
    Write-ShowcaseLog "Advisory: existing Unreal process(es) detected: $desc. Will serialize cleanly via WithGpuLock without disturbing them." 'WARN'
}

$null = New-Item -ItemType Directory -Force -Path $workDir
Write-ShowcaseSettingsIni -Path $settingsIniPath -IniCameraView $chosenCamera.IniView -QualityPreset $Quality -Difficulty $AiDifficulty

$captureWallSec = 0.0
$encodeWallSec = 0.0
$capturedFrameCount = 0
$usedStartFrame = 0
$ueExitCode = -1
$uploadResult = $null

try {
    # Serialize GPU capture and raw MovieFrame staging inside WithGpuLock so concurrent
    # visual jobs never overwrite or mix MovieFrame*.png sequences.
    Write-ShowcaseLog ("Acquiring GPU lock and launching offscreen 1-lap capture (timeout={0}s)..." -f $CaptureTimeoutSeconds)
    $capClock = [Diagnostics.Stopwatch]::StartNew()

    $framesStageDir = Join-Path $workDir 'frames'
    $null = New-Item -ItemType Directory -Force -Path $framesStageDir

    & $GpuLockScript -TimeoutMinutes $GpuLockTimeoutMinutes -CanonicalRepo $resolvedProjectRoot -ScriptBlock {
        if (Test-Path -LiteralPath $screenshotsDir) {
            Get-ChildItem -LiteralPath $screenshotsDir -Filter 'MovieFrame*.png' -File -ErrorAction SilentlyContinue |
                Remove-Item -Force -ErrorAction SilentlyContinue
        }

        $proc = Start-Process -FilePath $ueExe -WorkingDirectory $resolvedProjectRoot -ArgumentList $ueArgs -PassThru -WindowStyle Hidden
        $null = $proc.Handle
        $timedOut = -not $proc.WaitForExit(1000 * $CaptureTimeoutSeconds)
        if ($timedOut) {
            if (-not $proc.HasExited) {
                $proc.Kill()
                $proc.WaitForExit()
            }
            if (Test-Path -LiteralPath $screenshotsDir) {
                Get-ChildItem -LiteralPath $screenshotsDir -Filter 'MovieFrame*.png' -File -ErrorAction SilentlyContinue |
                    Remove-Item -Force -ErrorAction SilentlyContinue
            }
            $global:LASTEXITCODE = 124
            return
        }

        # Move captured MovieFrame*.png into our private workDir before releasing the GPU mutex.
        if (Test-Path -LiteralPath $screenshotsDir) {
            Get-ChildItem -LiteralPath $screenshotsDir -Filter 'MovieFrame*.png' -File -ErrorAction SilentlyContinue |
                Move-Item -Destination $framesStageDir -Force
        }

        $global:LASTEXITCODE = $proc.ExitCode
        return
    }
    $ueExitCode = $LASTEXITCODE
    $capClock.Stop()
    $captureWallSec = [math]::Round($capClock.Elapsed.TotalSeconds, 2)

    $frameFiles = @(Get-ChildItem -LiteralPath $framesStageDir -Filter 'MovieFrame*.png' -File -ErrorAction SilentlyContinue | Sort-Object Name)
    $capturedFrameCount = $frameFiles.Count
    Write-ShowcaseLog ("UE capture finished: exit={0}, frames={1}, wall={2}s" -f $ueExitCode, $capturedFrameCount, $captureWallSec)

    if ($ueExitCode -eq 124) {
        throw "UnrealEditor capture timed out after ${CaptureTimeoutSeconds}s. See $gameLogPath"
    }
    if ($capturedFrameCount -lt 30) {
        throw "Too few frames captured ($capturedFrameCount). Check $gameLogPath"
    }

    # Verify lap completion in log (allow exit 0; warn loudly or fail if 0 laps completed).
    $lapTimeSec = Parse-LapTimeFromLog -LogPath $gameLogPath -IsTvDirector $chosenCamera.IsTvDirector
    $aiPassed = (Test-Path -LiteralPath $gameLogPath) -and (
        (Select-String -LiteralPath $gameLogPath -Pattern 'TOUR AI PASS laps=1|TOUR MULTI AI PASS' -Quiet)
    )
    if ($ueExitCode -ne 0 -and -not $aiPassed) {
        $tailLines = if (Test-Path -LiteralPath $gameLogPath) { (Get-Content -LiteralPath $gameLogPath -Tail 20) -join "`n" } else { '(no log)' }
        throw "UE 1-lap capture exited with code $ueExitCode without lap PASS.`n$tailLines"
    }
    if (-not $aiPassed) {
        Write-ShowcaseLog "Warning: did not see explicit PASS marker in game.log (exit=$ueExitCode, lapTimeSec=$lapTimeSec)." 'WARN'
    }

    # Skip dark unrendered init frame 0 when frame 1+ exists and frame 0 is tiny/blank.
    $frame0 = Join-Path $framesStageDir 'MovieFrame00000.png'
    $frame1 = Join-Path $framesStageDir 'MovieFrame00001.png'
    $usedStartFrame = 0
    if ((Test-Path -LiteralPath $frame0) -and (Test-Path -LiteralPath $frame1)) {
        $len0 = (Get-Item -LiteralPath $frame0).Length
        $len1 = (Get-Item -LiteralPath $frame1).Length
        if ($len0 -lt ($len1 * 0.25)) {
            $usedStartFrame = 1
            Write-ShowcaseLog ("Skipping dark init MovieFrame00000.png ({0} bytes vs frame1 {1} bytes)." -f $len0, $len1)
        }
    }

    # Encode 1080p H.264 yuv420p faststart MP4 via ffmpeg.
    Write-ShowcaseLog ("Encoding H.264 faststart MP4 ({0}x{1} @ {2}fps, crf=21)..." -f $Width, $Height, $Fps)
    $encClock = [Diagnostics.Stopwatch]::StartNew()
    $ffmpegArgs = @(
        '-y',
        '-hide_banner',
        '-loglevel', 'warning',
        '-framerate', ([string]$Fps),
        '-start_number', ([string]$usedStartFrame),
        '-i', (Join-Path $framesStageDir 'MovieFrame%05d.png'),
        '-c:v', 'libx264',
        '-preset', 'medium',
        '-crf', '21',
        '-pix_fmt', 'yuv420p',
        '-movflags', '+faststart',
        $mp4Path
    )
    & $ffmpegExe @ffmpegArgs
    if ($LASTEXITCODE -ne 0) {
        throw "ffmpeg encoding failed with exit code $LASTEXITCODE."
    }
    $encClock.Stop()
    $encodeWallSec = [math]::Round($encClock.Elapsed.TotalSeconds, 2)

    if (-not (Test-Path -LiteralPath $mp4Path) -or (Get-Item -LiteralPath $mp4Path).Length -le 0) {
        throw "Encoded MP4 is missing or empty at '$mp4Path'."
    }

    # Immediately delete bulky raw PNG sequence once MP4 is verified on disk.
    Remove-Item -LiteralPath $framesStageDir -Recurse -Force -ErrorAction SilentlyContinue
    Write-ShowcaseLog ("Encoded MP4 in {0}s and purged {1} raw PNG frames." -f $encodeWallSec, $capturedFrameCount) 'OK'

    # Probe final MP4 metadata via ffprobe.
    $probeJsonRaw = (& $ffprobeExe -v error -print_format json -show_format -show_streams $mp4Path | Out-String)
    if ($LASTEXITCODE -ne 0) {
        throw "ffprobe failed on '$mp4Path'."
    }
    $probe = $probeJsonRaw | ConvertFrom-Json
    $vStream = $probe.streams | Where-Object { $_.codec_type -eq 'video' } | Select-Object -First 1
    if (-not $vStream) {
        throw "No video stream detected in '$mp4Path'."
    }
    $durationSec = [math]::Round([double]$probe.format.duration, 2)
    $fileSizeBytes = [int64](Get-Item -LiteralPath $mp4Path).Length
    $fileSizeMB = [math]::Round($fileSizeBytes / 1MB, 2)
    $resolutionText = '{0}x{1}' -f $vStream.width, $vStream.height
    $fpsMeasured = $Fps
    if ($vStream.avg_frame_rate -match '^(\d+)/(\d+)$' -and [double]$Matches[2] -gt 0) {
        $fpsMeasured = [math]::Round([double]$Matches[1] / [double]$Matches[2], 2)
    }

    # Optional: extract 3 evenly spaced sample frames (20%, 50%, 80%) for visual QA inspection.
    $sampledFrames = @()
    if (-not [string]::IsNullOrWhiteSpace($SampleFramesDir)) {
        $null = New-Item -ItemType Directory -Force -Path $SampleFramesDir
        $fracs = @(0.20, 0.50, 0.80)
        for ($k = 0; $k -lt $fracs.Count; $k++) {
            $tSec = [math]::Round([math]::Max(0.5, $durationSec * $fracs[$k]), 2)
            $samplePng = Join-Path $SampleFramesDir ('sample_{0}_{1}pct.png' -f ($k + 1), [int]($fracs[$k] * 100))
            & $ffmpegExe -y -hide_banner -loglevel error -ss ([string]$tSec) -i $mp4Path -frames:v 1 $samplePng
            if ($LASTEXITCODE -eq 0 -and (Test-Path -LiteralPath $samplePng)) {
                $sampledFrames += $samplePng
            }
        }
    }

    # Optional: copy MP4 to a caller-specified archive path before cleanup.
    if (-not [string]::IsNullOrWhiteSpace($SaveMp4CopyPath)) {
        $copyParent = Split-Path -Parent $SaveMp4CopyPath
        if ($copyParent) { $null = New-Item -ItemType Directory -Force -Path $copyParent }
        Copy-Item -LiteralPath $mp4Path -Destination $SaveMp4CopyPath -Force
    }

    # Upload to Alibaba Cloud OSS via mise-managed Python stdlib script.
    $presignedUrl = ''
    $expiresUtc = ''
    $ossVerify = $null
    if (-not $SkipUpload) {
        Write-ShowcaseLog ("Uploading {0} MB MP4 to OSS ({1}/{2})..." -f $fileSizeMB, $OssBucket, $objectKey)
        $pyOut = (& $miseExe exec -- python $OssUploadScript `
            --file $mp4Path `
            --object-key $objectKey `
            --profile $OssProfile `
            --bucket $OssBucket `
            --endpoint $OssEndpoint `
            --expires-days $ExpiresDays `
            --json | Out-String).Trim()
        if ($LASTEXITCODE -ne 0) {
            throw "OSS upload failed (exit=$LASTEXITCODE): $pyOut"
        }
        $uploadResult = $pyOut | ConvertFrom-Json
        $presignedUrl = [string]$uploadResult.presigned_url
        $expiresUtc = if ($uploadResult.expires_utc -is [DateTime]) {
            $uploadResult.expires_utc.ToUniversalTime().ToString('yyyy-MM-ddTHH:mm:ssZ')
        } else {
            [string]$uploadResult.expires_utc
        }
        $ossVerify = [ordered]@{
            PutStatus           = $uploadResult.put_status
            GetRangeStatus      = $uploadResult.get_range_status
            SignedHeadStatus    = $uploadResult.signed_head_status
            DirectHeadStatus    = $uploadResult.direct_head_status
            VerifiedContentType = $uploadResult.verified_content_type
            VerifiedLengthBytes = $uploadResult.verified_content_length
        }
        Write-ShowcaseLog ("OSS upload + verification PASS (GET_RANGE={0}, SIGNED_HEAD={1}, Content-Type={2})." -f `
            $uploadResult.get_range_status, $uploadResult.signed_head_status, $uploadResult.verified_content_type) 'OK'
    }

    $summary = [ordered]@{
        Status          = 'succeeded'
        ObjectKey       = $objectKey
        PresignedUrl    = $presignedUrl
        ExpiresUtc      = $expiresUtc
        Bucket          = $OssBucket
        Endpoint        = $OssEndpoint
        CommitSha       = $commitSha
        Track           = $chosenTrack.DisplayName
        TrackId         = $chosenTrack.CliId
        Car             = $chosenCar.DisplayName
        CarId           = $chosenCar.CliId
        Camera          = $chosenCamera.DisplayName
        CameraId        = $chosenCamera.Id
        Quality         = $Quality
        TimeOfDay       = $TimeOfDay
        Weather         = $Weather
        Resolution      = $resolutionText
        Fps             = $fpsMeasured
        VideoCodec      = [string]$vStream.codec_name
        DurationSec     = $durationSec
        FileSizeMB      = $fileSizeMB
        FileSizeBytes   = $fileSizeBytes
        LapTimeSec      = $lapTimeSec
        FramesCaptured  = $capturedFrameCount
        CaptureWallSec  = $captureWallSec
        EncodeWallSec   = $encodeWallSec
        OssVerification = $ossVerify
        SampleFrames    = $sampledFrames
    }

    $summaryJson = $summary | ConvertTo-Json -Depth 6
    if (-not [string]::IsNullOrWhiteSpace($JsonOutputPath)) {
        $jsonParent = Split-Path -Parent $JsonOutputPath
        if ($jsonParent) { $null = New-Item -ItemType Directory -Force -Path $jsonParent }
        Set-Content -LiteralPath $JsonOutputPath -Value $summaryJson -Encoding UTF8
    }

    Write-Output $summaryJson
} finally {
    # Always clean up temporary MovieFrame PNGs and (unless -KeepLocalFiles / -SkipUpload) the local workDir.
    if (Test-Path -LiteralPath $workDir) {
        $framesCleanup = Join-Path $workDir 'frames'
        if (Test-Path -LiteralPath $framesCleanup) {
            Remove-Item -LiteralPath $framesCleanup -Recurse -Force -ErrorAction SilentlyContinue
        }
        if (-not $KeepLocalFiles -and (-not $SkipUpload -or $null -eq $uploadResult)) {
            if (-not $SkipUpload -and $null -ne $uploadResult) {
                Remove-Item -LiteralPath $workDir -Recurse -Force -ErrorAction SilentlyContinue
            }
        }
    }
}
