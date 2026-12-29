<#
.SYNOPSIS
    Post-Build Epic 4K 1-Lap 8-Car Pure-GT3 Race Showcase Publisher (v6: Async Raw-Frame Pipe to ffmpeg h264_nvenc + 4K 3840x2160@30fps Default + Pure-GT3 Grid + Default Rear Chase Camera + P3/P4 Focus + Live HUD + Synced Game Audio + Weather Override + Google Drive Default).

.DESCRIPTION
    Selects a uniform-random combustion GT3 race car (5 GT3 models -- ZERO EVs by default),
    the game default rear chase camera (Close Chase -- FTourChaseCamera::EView::Close /
    TourSettings::ECameraView::Close, index 0, INI View=close; no Hood or TV Director by
    default; explicit -Camera override remains supported), focus grid slot (P3 or P4 --
    0-based car index 2 or 3 -- placing the chosen GT3 into that exact slot surrounded by all 5 GT3 manufacturers on an
    8-car pure-GT3 grid), and circuit (all registered circuits, auto-extensible when new tracks
    such as Monza land). Runs a real 8-car High-difficulty Spectate Race for 1 full lap at Epic
    quality (default 4K UHD 3840x2160 @ 30 FPS fixed-timestep; optional -Weather override supporting
    clear/cloudy/overcast/light-rain/heavy-rain/dry-to-rain/rain-to-dry/dynamic) strictly offscreen
    under Tools/WithGpuLock.ps1 with:
      1) Full composited viewport + live English-only in-race Slate HUD & bottom proximity radar
         piped asynchronously as raw BGRA frames directly to ffmpeg h264_nvenc (-TourCaptureVideoOut,
         with automatic probe/fallback to libx264; legacy -TourCaptureMovieDir PNG sequence mode
         remains supported via -CaptureMode PngSequence),
      2) 8-car High-difficulty pure-GT3 wheel-to-wheel pack focused on P3 or P4 (ZERO EVs on grid),
      3) Frame-synchronized 48 kHz stereo PCM game audio (-TourCaptureAudioWav)
         synthesized directly from TourSound::FVoice in lockstep with each captured
         30 FPS video frame (zero speaker playback, zero WASAPI loopback drift).
    Fast-muxes the NVENC/x264 H.264 stream (-c:v copy, High@L5.1, yuv420p) + 192 kbps AAC faststart
    MP4 via ffmpeg, verifies both streams + exact frame count + audio loudness (non-silent,
    non-clipping) + A/V sync duration delta, extracts optional SampleFramesDir proof PNGs directly
    from the final MP4, publishes by default to Google Drive (G:\<My Drive>\Video\UnrealTour\) via
    local copy (verifying the destination file exists and matches byte size), immediately retains
    only the single latest showcase MP4 by default (pruning older *.mp4 files unless they contain
    '_keep' or -KeepPrevious is specified), and returns cleanly WITHOUT polling GoogleDriveFS
    SQLite for cloud upload completion (pass -WaitForCloudUpload to opt in to DriveFS SQLite cloud
    upload polling), cleans up temporary files, and outputs a structured JSON summary.
    Alibaba Cloud OSS upload (-Destination Oss) remains available only as an explicit
    non-default opt-in (reading ~/.aws/credentials [unrealtour-oss] at runtime -- zero
    secrets in repo/scripts/logs).

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot C:\Users\suun\code\UnrealTour

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -ProjectRoot C:\Users\suun\code\UnrealTour -WaitForCloudUpload

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -Car Porsche992GT3R -Track Suzuka -Camera Close -GridPos 3 -DryRun

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -Weather rain-to-dry -DryRun

.EXAMPLE
    .\Tools\PublishBuildShowcaseLap.ps1 -Destination Oss -Track Silverstone -DryRun
#>

[CmdletBinding()]
param(
    [string]$ProjectRoot = 'C:\Users\suun\code\UnrealTour',
    [string]$Car = '',
    [string]$Track = '',
    [string]$Camera = 'Close',
    [ValidateRange(0, 8)]
    [int]$GridPos = 0,
    [ValidateSet('Low', 'Medium', 'High', 'Epic', 'Ultra')]
    [string]$Quality = 'Epic',
    [ValidateRange(15, 60)]
    [int]$Fps = 30,
    [ValidateRange(640, 3840)]
    [int]$Width = 3840,
    [ValidateRange(360, 2160)]
    [int]$Height = 2160,
    [ValidateSet('Low', 'Medium', 'High')]
    [string]$AiDifficulty = 'High',
    [ValidateRange(2, 8)]
    [int]$SpectateAiCount = 8,
    [ValidateSet('auto', 'morning', 'noon', 'dusk')]
    [string]$TimeOfDay = 'noon',
    [ValidateSet('clear', 'cloudy', 'overcast', 'light-rain', 'heavy-rain', 'dry-to-rain', 'rain-to-dry', 'dynamic')]
    [string]$Weather = 'clear',
    [ValidateSet('VideoPipe', 'PngSequence')]
    [string]$CaptureMode = 'VideoPipe',
    [ValidateSet('auto', 'h264_nvenc', 'libx264')]
    [string]$VideoEncoder = 'auto',
    [string]$VideoPreset = '',
    [ValidateRange(0, 51)]
    [int]$VideoQuality = 0,
    [ValidateRange(0, 100000)]
    [int]$MaxFrames = 0,
    [ValidateSet('GoogleDrive', 'Oss')]
    [string]$Destination = 'GoogleDrive',
    [string]$GoogleDriveDir = '',
    [switch]$WaitForCloudUpload,
    [ValidateRange(15, 3600)]
    [int]$DriveUploadTimeoutSeconds = 900,
    [switch]$KeepPrevious,
    [string]$OssProfile = 'unrealtour-oss',
    [string]$OssBucket = 'inhzus',
    [string]$OssEndpoint = 'oss-cn-hangzhou.aliyuncs.com',
    [string]$OssPrefix = 'unrealtour/showcase',
    [ValidateRange(1, 30)]
    [int]$ExpiresDays = 7,
    [ValidateRange(60, 7200)]
    [int]$CaptureTimeoutSeconds = 2400,
    [ValidateRange(5, 240)]
    [int]$GpuLockTimeoutMinutes = 45,
    [string]$SampleFramesDir = '',
    [string]$SaveMp4CopyPath = '',
    [string]$JsonOutputPath = '',
    [switch]$SkipUpload,
    [switch]$KeepLocalFiles,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# --- Named Pipeline Constants (unit + rationale; zero raw magic numbers) ---
$PIPELINE_VERSION               = 'v6-4k-nvenc-pipe'
$DEFAULT_NVENC_PRESET           = 'p4'
$DEFAULT_NVENC_CQ               = 19
$DEFAULT_X264_PRESET            = 'medium'
$DEFAULT_X264_CRF               = 20
$VIDEO_PROFILE                  = 'high'
$VIDEO_PIXEL_FORMAT             = 'yuv420p'
$H264_LEVEL_42                  = '4.2'
$H264_LEVEL_51                  = '5.1'
$H264_LEVEL_52                  = '5.2'
$H264_L42_MAX_WIDTH_PX          = 1920
$H264_L42_MAX_HEIGHT_PX         = 1080
$H264_L51_MAX_PIXELS_PER_SEC    = [int64]3840 * 2160 * 30
$AUDIO_CODEC                    = 'aac'
$AUDIO_BITRATE_KBPS             = 192
$AUDIO_SAMPLE_RATE_HZ           = 48000
$AUDIO_CHANNELS                 = 2
$WAV_HEADER_MIN_BYTES           = 44
$MIN_CAPTURED_FRAMES            = 30
$MAX_AV_SYNC_DELTA_SEC          = 0.25
$MIN_AUDIO_MEAN_DB              = -60.0
$MIN_AUDIO_MAX_DB               = -30.0
$MAX_AUDIO_PEAK_DB              = 0.05
$SAMPLE_FRAME_FRACTIONS         = @(0.10, 0.50, 0.85)
$SAMPLE_FRAME_MIN_TIME_SEC      = 0.5
$LEGACY_DARK_FRAME0_SIZE_RATIO  = 0.25
$DRIVE_SETTLE_SECONDS           = 6.0
$DRIVE_POLL_INTERVAL_SECONDS    = 2
$DRIVE_IDLE_TIMEOUT_SECONDS     = 30
$EXIT_CODE_TIMEOUT              = 124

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
        $limit = [uint64][uint32]::MaxValue - (([uint64][uint32]::MaxValue + [uint64]1) % [uint64]$Count)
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
    # v3/v4 Showcase Policy: Default random selection pool contains ONLY the 5 combustion GT3 race cars
    # (DefaultPool = $true). SU7 Ultra remains resolvable strictly via explicit -Car SU7 override
    # and is NEVER picked by default or placed into the 8-car AI grid.
    return @(
        [pscustomobject]@{
            CliId       = 'GT3'
            Slug        = 'huracan-gt3'
            DisplayName = 'Lamborghini Huracan GT3'
            IsGt3       = $true
            DefaultPool = $true
            Aliases     = @('gt3', 'huracan', 'huracan-gt3', 'huracan gt3', 'lamborghini huracan gt3')
        },
        [pscustomobject]@{
            CliId       = 'Porsche992GT3R'
            Slug        = 'porsche-992-gt3-r'
            DisplayName = 'Porsche 911 GT3 R (992)'
            IsGt3       = $true
            DefaultPool = $true
            Aliases     = @('porsche992gt3r', 'porsche-992-gt3-r', 'porsche 992 gt3 r', 'porsche 911 gt3 r (992)', '992', 'porsche')
        },
        [pscustomobject]@{
            CliId       = 'MercedesAmgGT3Evo'
            Slug        = 'amg-gt3-evo'
            DisplayName = 'Mercedes-AMG GT3 Evo'
            IsGt3       = $true
            DefaultPool = $true
            Aliases     = @('mercedesamggt3evo', 'mercedes-amg-gt3-evo', 'amg-gt3-evo', 'amg gt3 evo', 'mercedes-amg gt3 evo', 'amg')
        },
        [pscustomobject]@{
            CliId       = 'BmwM4GT3'
            Slug        = 'bmw-m4-gt3'
            DisplayName = 'BMW M4 GT3'
            IsGt3       = $true
            DefaultPool = $true
            Aliases     = @('bmwm4gt3', 'bmw-m4-gt3', 'bmw m4 gt3', 'm4', 'bmw')
        },
        [pscustomobject]@{
            CliId       = 'McLaren720SGT3'
            Slug        = 'mclaren-720s-gt3'
            DisplayName = 'McLaren 720S GT3'
            IsGt3       = $true
            DefaultPool = $true
            Aliases     = @('mclaren720sgt3', 'mclaren-720s-gt3', 'mclaren 720s gt3', '720s', 'mclaren')
        },
        [pscustomobject]@{
            CliId       = 'SU7'
            Slug        = 'su7-ultra'
            DisplayName = 'Xiaomi SU7 Ultra'
            IsGt3       = $false
            DefaultPool = $false
            Aliases     = @('su7', 'su7-ultra', 'su7 ultra', 'xiaomi su7 ultra', 'ultra')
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
    # v4 Showcase Policy: Default selection uses UnrealTour's default rear chase view
    # (Close Chase -- FTourChaseCamera::EView::Close / TourSettings::ECameraView::Close, index 0,
    # INI [Camera] View=close). Far Chase, Hood (first-person), and TV Director remain available
    # strictly via explicit -Camera override and are excluded from default selection (DefaultPool = $false).
    return @(
        [pscustomobject]@{
            Id           = 'Close'
            Slug         = 'close-chase'
            DisplayName  = 'Close Chase'
            IniView      = 'close'
            IsTvDirector = $false
            DefaultPool  = $true
            Aliases      = @('close', 'close-chase', 'close chase', 'chase', 'default', 'rear-chase', 'rear chase', 'default-chase', 'default chase')
        },
        [pscustomobject]@{
            Id           = 'Far'
            Slug         = 'far-chase'
            DisplayName  = 'Far Chase'
            IniView      = 'far'
            IsTvDirector = $false
            DefaultPool  = $false
            Aliases      = @('far', 'far-chase', 'far chase')
        },
        [pscustomobject]@{
            Id           = 'Hood'
            Slug         = 'hood'
            DisplayName  = 'Hood (First-Person)'
            IniView      = 'hood'
            IsTvDirector = $false
            DefaultPool  = $false
            Aliases      = @('hood', 'cowl', 'bonnet', 'fpv', 'first-person', 'firstperson', 'cockpit')
        },
        [pscustomobject]@{
            Id           = 'TvDirector'
            Slug         = 'tv-director'
            DisplayName  = 'TV Director'
            IniView      = 'close'
            IsTvDirector = $true
            DefaultPool  = $false
            Aliases      = @('tvdirector', 'tv-director', 'tv director', 'tv', 'broadcast', 'spectate')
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
        $pool = @($Catalog | Where-Object {
            -not ($_.PSObject.Properties.Name -contains 'DefaultPool') -or $_.DefaultPool
        })
        if ($pool.Count -eq 0) {
            throw "Default selection pool for $KindName is empty."
        }
        $pickIdx = Get-CryptoRandomIndex -Count $pool.Count
        return $pool[$pickIdx]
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

function Build-ShowcaseGridSlots {
    param(
        [pscustomobject]$ChosenCar,
        [int]$TotalCars,
        [int]$FocusIndex
    )
    # Pure combustion GT3 field (all 5 GT3 manufacturers, ZERO EVs on the AI race grid).
    # Places the focus vehicle cleanly at $FocusIndex (P3 or P4 by default) surrounded by
    # distinct GT3 rivals ahead and behind so every manufacturer appears on track.
    $gt3All = @('GT3', 'Porsche992GT3R', 'MercedesAmgGT3Evo', 'BmwM4GT3', 'McLaren720SGT3')
    $slots = New-Object string[] $TotalCars
    $otherGt3 = @($gt3All | Where-Object { $_ -ne $ChosenCar.CliId })
    $slots[$FocusIndex] = $ChosenCar.CliId
    $cursor = 0
    for ($i = 0; $i -lt $TotalCars; $i++) {
        if ($i -eq $FocusIndex) { continue }
        if ($cursor -lt $otherGt3.Count) {
            $slots[$i] = $otherGt3[$cursor]
        } else {
            $slots[$i] = $gt3All[($cursor - $otherGt3.Count) % $gt3All.Count]
        }
        $cursor++
    }
    return $slots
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

[Audio]
MasterVolume=1.0
EngineVolume=1.0
RivalVolume=1.0
TireVolume=1.0
WindVolume=1.0
MenuMusicVolume=0.0

[Upscaling]
Mode=native
Reflex=false
RayReconstruction=false
FrameGeneration=0
"@
    Set-Content -LiteralPath $Path -Value $iniText -Encoding ASCII
}

function Parse-ShowcaseLogMetrics {
    param([string]$LogPath)
    $result = [ordered]@{
        Passed               = $false
        FocusLapTime         = $null
        FocusRank            = $null
        Frames               = $null
        AudioRmsDb           = $null
        AudioPeakDb          = $null
        PipeClosed           = $false
        PipeEncoder          = ''
        PipeFramesRequested  = $null
        PipeFramesCaptured   = $null
        PipeFramesWritten    = $null
        PipeAvgReadbackMs    = $null
        PipeAvgWallMs        = $null
        PipeWallSec          = $null
        PipeStalls           = $null
        PipeFfmpegExit       = $null
    }
    if (-not (Test-Path -LiteralPath $LogPath)) { return $result }
    $content = Get-Content -LiteralPath $LogPath -ErrorAction SilentlyContinue
    if (-not $content) { return $result }

    foreach ($line in $content) {
        if ($line -match 'TOUR SHOWCASE CAPTURE PASS\s+laps=\d+\s+focusCar=\d+\s+focusRank=(\d+)\s+focusLapTime=([\d.]+)s.*frames=(\d+).*audioRmsDb=([-\d.]+)\s+audioPeakDb=([-\d.]+)') {
            $result.Passed = $true
            $result.FocusRank = [int]$Matches[1]
            $result.FocusLapTime = [math]::Round([double]$Matches[2], 3)
            $result.Frames = [int]$Matches[3]
            $result.AudioRmsDb = [math]::Round([double]$Matches[4], 1)
            $result.AudioPeakDb = [math]::Round([double]$Matches[5], 1)
        }
        if ($line -match 'TOUR CAPTURE VIDEO PIPE closed=(\d+)\s+encoder=(\S+)\s+path=.*\s+framesRequested=(\d+)\s+framesCaptured=(\d+)\s+framesWritten=(\d+)\s+avgReadbackMs=([\d.]+)\s+avgWallMs=([\d.]+)\s+wallSec=([\d.]+)\s+stalls=(\d+)\s+bytes=\d+\s+ffmpegExit=(-?\d+)') {
            $result.PipeClosed = ([int]$Matches[1] -eq 1)
            $result.PipeEncoder = [string]$Matches[2]
            $result.PipeFramesRequested = [int]$Matches[3]
            $result.PipeFramesCaptured = [int]$Matches[4]
            $result.PipeFramesWritten = [int]$Matches[5]
            $result.PipeAvgReadbackMs = [math]::Round([double]$Matches[6], 2)
            $result.PipeAvgWallMs = [math]::Round([double]$Matches[7], 2)
            $result.PipeWallSec = [math]::Round([double]$Matches[8], 2)
            $result.PipeStalls = [int]$Matches[9]
            $result.PipeFfmpegExit = [int]$Matches[10]
        }
    }
    return $result
}

function Get-DefaultGoogleDriveDir {
    # Construct 'G:\<My Drive (zh-CN)>\Video\UnrealTour' via Unicode codepoints so this script
    # stays pure ASCII and immune to Windows PowerShell 5.1 vs pwsh BOM/codepage differences.
    $myDriveZh = -join ([char[]]@(0x6211, 0x7684, 0x4E91, 0x7AEF, 0x786C, 0x76D8))
    return (Join-Path (Join-Path 'G:\' $myDriveZh) 'Video\UnrealTour')
}

function Invoke-DriveFsDbQuery {
    param(
        [string]$MiseExePath,
        [string]$FileName,
        [string]$ParentFolderName,
        [int64]$ExpectedSizeBytes
    )
    $pyCode = @'
import glob, json, os, shutil, sqlite3, sys, tempfile, time

file_name = sys.argv[1]
parent_name = sys.argv[2]
expected_size = int(sys.argv[3])

root = os.path.join(os.environ.get('LOCALAPPDATA', ''), 'Google', 'DriveFS')
dbs = sorted(glob.glob(os.path.join(root, '*', 'metadata_sqlite_db')))
if not dbs:
    print(json.dumps({'found_db': False, 'error': 'DriveFS metadata_sqlite_db not found'}))
    sys.exit(0)

def open_drivefs_db_ro(db_path, tmp_dir):
    tmp_db = os.path.join(tmp_dir, 'metadata_sqlite_db')
    copied = False
    for attempt in range(5):
        try:
            shutil.copy2(db_path, tmp_db)
            for ext in ('-wal', '-shm'):
                src_ext = db_path + ext
                if os.path.exists(src_ext):
                    shutil.copy2(src_ext, tmp_db + ext)
            copied = True
            break
        except OSError:
            time.sleep(0.25)
    target = tmp_db if copied else db_path
    con = sqlite3.connect('file:' + target + '?mode=ro', uri=True, timeout=5.0)
    con.text_factory = bytes
    return con

best = None
for db in dbs:
    tmp_dir = tempfile.mkdtemp(prefix='drivefs_ro_')
    try:
        con = open_drivefs_db_ro(db, tmp_dir)
        cur = con.cursor()
        ops_rows = cur.execute('SELECT id, proto FROM operations').fetchall()
        ops_count = len(ops_rows)
        fn_bytes = file_name.encode('utf-8')
        ops_for_file = sum(1 for _, p in ops_rows if p and fn_bytes in p)

        matched = None
        if file_name:
            rows = cur.execute(
                'SELECT stable_id, id, local_title, file_size, is_folder, trashed '
                'FROM items WHERE local_title = ? AND is_folder = 0 AND trashed = 0',
                (file_name,)
            ).fetchall()
            for sid, cid_b, title_b, fsize, is_folder, trashed in rows:
                cid = cid_b.decode('utf-8', 'replace') if cid_b else ''
                parent_ok = True
                if parent_name:
                    p_ids = [r[0] for r in cur.execute(
                        'SELECT parent_stable_id FROM stable_parents WHERE item_stable_id = ?',
                        (sid,)
                    ).fetchall()]
                    parent_ok = False
                    for pid in p_ids:
                        prow = cur.execute('SELECT local_title FROM items WHERE stable_id = ?', (pid,)).fetchone()
                        if prow and prow[0] and prow[0].decode('utf-8', 'replace').lower() == parent_name.lower():
                            parent_ok = True
                            break
                if not parent_ok:
                    continue
                props = [
                    k.decode('utf-8', 'replace')
                    for (k,) in cur.execute(
                        'SELECT key FROM item_properties WHERE item_stable_id = ?', (sid,)
                    ).fetchall()
                ]
                canceled = ('upload-canceled' in props) or ('do-not-upload' in props)
                cid_valid = bool(cid) and len(cid) >= 10 and (not cid.lower().startswith('local'))
                size_ok = (expected_size <= 0) or (int(fsize or 0) == expected_size)
                ops_for_item = ops_for_file
                if cid_valid:
                    cid_bytes = cid.encode('utf-8')
                    ops_for_item = max(ops_for_item, sum(1 for _, p in ops_rows if p and cid_bytes in p))
                candidate = {
                    'found_db': True,
                    'db_path': db,
                    'found_item': True,
                    'stable_id': int(sid),
                    'cloud_id': cid,
                    'cloud_id_valid': cid_valid,
                    'file_size': int(fsize or 0),
                    'expected_size': expected_size,
                    'size_matches': size_ok,
                    'upload_canceled': canceled,
                    'operations_total': ops_count,
                    'operations_for_item': ops_for_item,
                    'uploaded': bool(cid_valid and size_ok and (not canceled) and ops_for_item == 0),
                }
                if matched is None or candidate['uploaded']:
                    matched = candidate
                    if matched['uploaded']:
                        break
        con.close()
        if matched is not None:
            best = matched
            if matched['uploaded']:
                break
        elif best is None:
            best = {
                'found_db': True,
                'db_path': db,
                'found_item': False,
                'operations_total': ops_count,
                'operations_for_item': ops_for_file,
                'uploaded': False,
            }
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)

print(json.dumps(best or {'found_db': False, 'uploaded': False}))
'@
    $raw = ($pyCode | & $MiseExePath exec -- python - $FileName $ParentFolderName ([string]$ExpectedSizeBytes) | Out-String).Trim()
    if ($LASTEXITCODE -ne 0 -or [string]::IsNullOrWhiteSpace($raw)) {
        throw "DriveFS metadata query failed (exit=$LASTEXITCODE): $raw"
    }
    return ($raw | ConvertFrom-Json)
}

function Wait-GoogleDriveUpload {
    param(
        [string]$MiseExePath,
        [string]$TargetPath,
        [int64]$ExpectedSizeBytes,
        [int]$TimeoutSeconds = 300
    )
    $fileName = Split-Path -Leaf $TargetPath
    $parentName = Split-Path -Leaf (Split-Path -Parent $TargetPath)
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $lastState = $null
    $uploadedSinceSec = $null

    while ($clock.Elapsed.TotalSeconds -lt $TimeoutSeconds) {
        $state = Invoke-DriveFsDbQuery -MiseExePath $MiseExePath -FileName $fileName -ParentFolderName $parentName -ExpectedSizeBytes $ExpectedSizeBytes
        $lastState = $state
        if ($state.PSObject.Properties.Name -contains 'upload_canceled' -and $state.upload_canceled) {
            throw "GoogleDriveFS marked '$fileName' as upload-canceled / do-not-upload."
        }
        if ($state.uploaded) {
            # Wait briefly for global operations queue to hit 0 (or settle 6s with item uploaded & 0 item ops).
            if ($state.operations_total -eq 0) {
                $clock.Stop()
                return [pscustomobject]@{
                    Verified          = $true
                    CloudId           = [string]$state.cloud_id
                    CloudUrl          = ('https://drive.google.com/file/d/{0}/view' -f $state.cloud_id)
                    FileSizeBytes     = [int64]$state.file_size
                    OperationsPending = [int]$state.operations_total
                    ElapsedSec        = [math]::Round($clock.Elapsed.TotalSeconds, 2)
                    DriveDbPath       = [string]$state.db_path
                }
            }
            if ($null -eq $uploadedSinceSec) {
                $uploadedSinceSec = $clock.Elapsed.TotalSeconds
            } elseif (($clock.Elapsed.TotalSeconds - $uploadedSinceSec) -ge $DRIVE_SETTLE_SECONDS) {
                $clock.Stop()
                return [pscustomobject]@{
                    Verified          = $true
                    CloudId           = [string]$state.cloud_id
                    CloudUrl          = ('https://drive.google.com/file/d/{0}/view' -f $state.cloud_id)
                    FileSizeBytes     = [int64]$state.file_size
                    OperationsPending = [int]$state.operations_total
                    ElapsedSec        = [math]::Round($clock.Elapsed.TotalSeconds, 2)
                    DriveDbPath       = [string]$state.db_path
                }
            }
        }
        Start-Sleep -Seconds $DRIVE_POLL_INTERVAL_SECONDS
    }

    $diag = if ($lastState) { ($lastState | ConvertTo-Json -Compress) } else { 'no-state' }
    throw ("Timed out after {0}s waiting for GoogleDriveFS to upload '{1}'. Last state: {2}" -f $TimeoutSeconds, $fileName, $diag)
}

function Wait-DriveFsOperationsIdle {
    param(
        [string]$MiseExePath,
        [int]$TimeoutSeconds = $DRIVE_IDLE_TIMEOUT_SECONDS
    )
    $clock = [Diagnostics.Stopwatch]::StartNew()
    while ($clock.Elapsed.TotalSeconds -lt $TimeoutSeconds) {
        $state = Invoke-DriveFsDbQuery -MiseExePath $MiseExePath -FileName '' -ParentFolderName '' -ExpectedSizeBytes 0
        if ($state.found_db -and $state.operations_total -eq 0) {
            return $true
        }
        Start-Sleep -Seconds $DRIVE_POLL_INTERVAL_SECONDS
    }
    return $false
}

function Prune-OldShowcaseMp4s {
    param(
        [string]$DirectoryPath,
        [string]$KeepFileName
    )
    $removed = @()
    $existing = @(Get-ChildItem -LiteralPath $DirectoryPath -Filter '*.mp4' -File -ErrorAction SilentlyContinue)
    foreach ($f in $existing) {
        if ($f.Name -ieq $KeepFileName) { continue }
        if ($f.Name -match '_keep') { continue }
        Remove-Item -LiteralPath $f.FullName -Force -ErrorAction Stop
        $removed += $f.Name
    }
    return $removed
}

function Measure-AudioVolumeDb {
    param(
        [string]$FfmpegPath,
        [string]$MediaPath
    )
    $prevPref = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $rawOut = (& $FfmpegPath -hide_banner -i $MediaPath -vn -af volumedetect -f null NUL 2>&1 | Out-String)
        $rc = $LASTEXITCODE
    } finally {
        $ErrorActionPreference = $prevPref
    }
    if ($rc -ne 0) {
        throw "ffmpeg volumedetect failed (exit=$rc) on '$MediaPath'."
    }
    $meanDb = $null
    $maxDb = $null
    if ($rawOut -match 'mean_volume:\s*([-\d.]+|-inf)\s*dB') {
        $meanDb = if ($Matches[1] -eq '-inf') { [double]::NegativeInfinity } else { [math]::Round([double]$Matches[1], 1) }
    }
    if ($rawOut -match 'max_volume:\s*([-\d.]+|-inf)\s*dB') {
        $maxDb = if ($Matches[1] -eq '-inf') { [double]::NegativeInfinity } else { [math]::Round([double]$Matches[1], 1) }
    }
    if ($null -eq $meanDb -or $null -eq $maxDb) {
        throw "Could not parse volumedetect output for '$MediaPath': $rawOut"
    }
    return [pscustomobject]@{
        MeanVolumeDb = $meanDb
        MaxVolumeDb  = $maxDb
    }
}

# --- Main flow ---
$resolvedProjectRoot = [System.IO.Path]::GetFullPath($ProjectRoot)
$uprojectPath = Join-Path $resolvedProjectRoot 'UnrealTour.uproject'
$moduleDll = Join-Path $resolvedProjectRoot 'Binaries\Win64\UnrealEditor-UnrealTour.dll'
$ueRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$ueExe = Join-Path $ueRoot 'Engine\Binaries\Win64\UnrealEditor.exe'
$resolvedGoogleDriveDir = if ([string]::IsNullOrWhiteSpace($GoogleDriveDir)) { Get-DefaultGoogleDriveDir } else { $GoogleDriveDir }

if (-not (Test-Path -LiteralPath $uprojectPath)) {
    throw "UnrealTour.uproject not found at '$uprojectPath'."
}
if (-not (Test-Path -LiteralPath $moduleDll)) {
    throw "Built project module not found at '$moduleDll'. Build the project before publishing a showcase lap."
}
if (-not (Test-Path -LiteralPath $ueExe)) {
    throw "UnrealEditor.exe not found at '$ueExe'. Set UE_ROOT to your UE 5.9 install directory."
}
if (-not (Test-Path -LiteralPath $GpuLockScript)) {
    throw "GPU lock wrapper not found at '$GpuLockScript'."
}
if (-not $SkipUpload -and $Destination -eq 'Oss' -and -not (Test-Path -LiteralPath $OssUploadScript)) {
    throw "OSS upload helper not found at '$OssUploadScript'."
}

$ffmpegExe = Find-ToolPath 'ffmpeg'
$ffprobeExe = Find-ToolPath 'ffprobe'
$needsMise = (-not $SkipUpload) -and (($Destination -eq 'Oss') -or ($Destination -eq 'GoogleDrive' -and $WaitForCloudUpload))
$miseExe = if ($needsMise) { Find-ToolPath 'mise' } else { '' }

$vehicles = Resolve-VehicleCatalog
$tracks = Resolve-TrackCatalog -RootPath $resolvedProjectRoot
$cameras = Resolve-CameraCatalog

$chosenCar = Select-CatalogItem -Catalog $vehicles -Requested $Car -KindName 'vehicle'
$chosenTrack = Select-CatalogItem -Catalog $tracks -Requested $Track -KindName 'track'
$chosenCamera = Select-CatalogItem -Catalog $cameras -Requested $Camera -KindName 'camera'

# Uniform random P3 or P4 focus slot unless overridden via -GridPos 1..8.
$chosenGridPos = if ($GridPos -ge 1 -and $GridPos -le $SpectateAiCount) { $GridPos } else { @(3, 4)[(Get-CryptoRandomIndex -Count 2)] }
$focusCarIndex = $chosenGridPos - 1
$gridPosLabel = 'P{0}' -f $chosenGridPos
$gridSlots = Build-ShowcaseGridSlots -ChosenCar $chosenCar -TotalCars $SpectateAiCount -FocusIndex $focusCarIndex
$gridSlotsCsv = $gridSlots -join ','

$weatherNorm = $Weather.ToLowerInvariant()
$weatherSuffix = if ($weatherNorm -ne 'clear') { '_{0}' -f $weatherNorm } else { '' }
$videoProfile = $VIDEO_PROFILE
$effectiveVideoQuality = if ($VideoQuality -gt 0) {
    $VideoQuality
} elseif ($CaptureMode -eq 'PngSequence' -or $VideoEncoder -eq 'libx264') {
    $DEFAULT_X264_CRF
} else {
    $DEFAULT_NVENC_CQ
}
$effectiveVideoPreset = if (-not [string]::IsNullOrWhiteSpace($VideoPreset)) {
    $VideoPreset
} elseif ($CaptureMode -eq 'PngSequence' -or $VideoEncoder -eq 'libx264') {
    $DEFAULT_X264_PRESET
} else {
    $DEFAULT_NVENC_PRESET
}
$h264Level = if (([int64]$Width * [int64]$Height * [int64]$Fps) -gt $H264_L51_MAX_PIXELS_PER_SEC) {
    $H264_LEVEL_52
} elseif ($Width -gt $H264_L42_MAX_WIDTH_PX -or $Height -gt $H264_L42_MAX_HEIGHT_PX) {
    $H264_LEVEL_51
} else {
    $H264_LEVEL_42
}

$commitSha = Get-GitShortSha -RepoPath $resolvedProjectRoot
$stamp = (Get-Date).ToString('yyyyMMdd_HHmmss')
$prefixClean = $OssPrefix.Trim('/')
$fileStem = '{0}_{1}_{2}_{3}_{4}_p{5}{6}' -f $stamp, $commitSha, $chosenTrack.Slug, $chosenCar.Slug, $chosenCamera.Slug, $chosenGridPos, $weatherSuffix
$mp4FileName = '{0}.mp4' -f $fileStem
$objectKey = '{0}/{1}' -f $prefixClean, $mp4FileName
$driveTargetPath = Join-Path $resolvedGoogleDriveDir $mp4FileName
$myDrivePrefix = ('G:\' + (-join ([char[]]@(0x6211, 0x7684, 0x4E91, 0x7AEF, 0x786C, 0x76D8))) + '\')
$driveRelFolder = if ($resolvedGoogleDriveDir.StartsWith($myDrivePrefix, [System.StringComparison]::OrdinalIgnoreCase)) {
    $resolvedGoogleDriveDir.Substring($myDrivePrefix.Length).Trim('\').Replace('\', '/')
} else {
    (Split-Path -Leaf $resolvedGoogleDriveDir)
}
$driveRelPath = '{0}/{1}' -f $driveRelFolder, $mp4FileName

Write-ShowcaseLog ("Selected Showcase Run ({0}): commit={1} track={2} ({3}) car={4} ({5}) gridPos={6} (focusIdx={7}) field={8}x{9} camera={10} (id={11}, iniView={12}) quality={13} {14}x{15}@{16}fps mode={17} encoder={18} preset={19} h264={20}@L{21}/q{22} tod={23} weather={24} dest={25}" -f `
    $PIPELINE_VERSION, $commitSha, $chosenTrack.DisplayName, $chosenTrack.CliId, $chosenCar.DisplayName, $chosenCar.CliId, `
    $gridPosLabel, $focusCarIndex, $SpectateAiCount, $AiDifficulty, $chosenCamera.DisplayName, `
    $chosenCamera.Id, $chosenCamera.IniView, `
    $Quality, $Width, $Height, $Fps, $CaptureMode, $VideoEncoder, $effectiveVideoPreset, $videoProfile, $h264Level, $effectiveVideoQuality, $TimeOfDay, $weatherNorm, $Destination)
Write-ShowcaseLog ("Grid Lineup (P1..P{0}): {1}" -f $SpectateAiCount, $gridSlotsCsv)
if ($Destination -eq 'GoogleDrive') {
    Write-ShowcaseLog ("Target Google Drive Path: {0} (keepPrevious={1}, waitForCloudUpload={2})" -f $driveTargetPath, [bool]$KeepPrevious, [bool]$WaitForCloudUpload)
} else {
    Write-ShowcaseLog ("Target OSS ObjectKey: {0}" -f $objectKey)
}

$workDir = Join-Path $resolvedProjectRoot ("Saved\ShowcaseLap\work_{0}" -f $fileStem)
$framesStageDir = Join-Path $workDir 'frames'
$rawVideoMp4Path = Join-Path $workDir 'capture_video.mp4'
$audioWavPath = Join-Path $workDir 'capture_audio.wav'
$settingsIniPath = Join-Path $workDir 'showcase_settings.ini'
$gameLogPath = Join-Path $workDir 'game.log'
$mp4Path = Join-Path $workDir ("{0}.mp4" -f $fileStem)

$camModeArg = if ($chosenCamera.IsTvDirector) { '-TourTvCam' } else { '-TourNoTvCam' }

# Build UnrealEditor arguments (strictly offscreen, unattended, zero popups, zero fullscreen,
# HUD-composited async raw-frame pipe via -TourCaptureVideoOut (or legacy -TourCaptureMovieDir)
# + locked 48 kHz stereo WAV via -TourCaptureAudioWav).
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
    '-TourNoMenuSave',
    ('-TourSettingsFile="{0}"' -f $settingsIniPath),
    ('-TourTrack={0}' -f $chosenTrack.CliId),
    ('-TourCar={0}' -f $chosenCar.CliId),
    '-TourSpectate',
    ('-TourAICount={0}' -f $SpectateAiCount),
    '-TourLaps=1',
    '-TourSkipStartCountdown',
    ('-TourAIDifficulty={0}' -f $AiDifficulty.ToLowerInvariant()),
    '-TourCustomAILineup=true',
    ('-TourAIVehicleSlots={0}' -f $gridSlotsCsv),
    ('-TourFocusCar={0}' -f $focusCarIndex),
    $camModeArg,
    ('-TourTimeOfDay={0}' -f $TimeOfDay),
    ('-TourWeather={0}' -f $weatherNorm)
)

if ($CaptureMode -eq 'VideoPipe') {
    $ueArgs += ('-TourCaptureVideoOut="{0}"' -f $rawVideoMp4Path)
    $ueArgs += ('-TourCaptureVideoCodec={0}' -f $VideoEncoder)
    $ueArgs += ('-TourCaptureFfmpeg="{0}"' -f $ffmpegExe)
    if (-not [string]::IsNullOrWhiteSpace($VideoPreset)) {
        $ueArgs += ('-TourCaptureVideoPreset={0}' -f $VideoPreset)
    }
    if ($VideoQuality -gt 0) {
        $ueArgs += ('-TourCaptureVideoCq={0}' -f $VideoQuality)
    }
} else {
    $ueArgs += ('-TourCaptureMovieDir="{0}"' -f $framesStageDir)
}

$ueArgs += ('-TourCaptureAudioWav="{0}"' -f $audioWavPath)
if ($MaxFrames -gt 0) {
    $ueArgs += ('-TourCaptureMaxFrames={0}' -f $MaxFrames)
} else {
    $ueArgs += '-TourCaptureLaps=1'
}
$ueArgs += ('-TourOutput="{0}"' -f $workDir)
$ueArgs += ('-abslog="{0}"' -f $gameLogPath)

if ($DryRun) {
    $drySummary = [ordered]@{
        DryRun          = $true
        PipelineVersion = $PIPELINE_VERSION
        CaptureMode     = $CaptureMode
        CommitSha       = $commitSha
        ProjectRoot     = $resolvedProjectRoot
        Destination     = $Destination
        Track           = $chosenTrack.DisplayName
        TrackId         = $chosenTrack.CliId
        Car             = $chosenCar.DisplayName
        CarId           = $chosenCar.CliId
        GridPos         = $gridPosLabel
        FocusCarIndex   = $focusCarIndex
        RaceCarCount    = $SpectateAiCount
        AiDifficulty    = $AiDifficulty
        GridLineup      = $gridSlots
        Camera          = $chosenCamera.DisplayName
        CameraId        = $chosenCamera.Id
        CameraIniView   = $chosenCamera.IniView
        Quality         = $Quality
        Resolution      = ('{0}x{1}' -f $Width, $Height)
        Fps             = $Fps
        MaxFrames       = $MaxFrames
        VideoCodec      = 'h264'
        VideoEncoder    = $VideoEncoder
        VideoPreset     = $effectiveVideoPreset
        VideoProfile    = $videoProfile
        VideoLevel      = $h264Level
        VideoCrf        = $effectiveVideoQuality
        PixelFormat     = $VIDEO_PIXEL_FORMAT
        FastStart       = $true
        TimeOfDay       = $TimeOfDay
        Weather         = $weatherNorm
        HudComposited   = $true
        VideoPipeOut    = if ($CaptureMode -eq 'VideoPipe') { $rawVideoMp4Path } else { '' }
        AudioCaptureWav = $audioWavPath
        FileName           = $mp4FileName
        GoogleDriveDir     = $resolvedGoogleDriveDir
        GoogleDrivePath    = $driveTargetPath
        GoogleDriveRel     = $driveRelPath
        WaitForCloudUpload = [bool]$WaitForCloudUpload
        PruneImmediately   = ($Destination -eq 'GoogleDrive' -and -not [bool]$KeepPrevious -and -not [bool]$WaitForCloudUpload)
        KeepPrevious       = [bool]$KeepPrevious
        ObjectKey       = if ($Destination -eq 'Oss') { $objectKey } else { '' }
        UeExe           = $ueExe
        UeArgs          = $ueArgs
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
if ($CaptureMode -eq 'PngSequence') {
    $null = New-Item -ItemType Directory -Force -Path $framesStageDir
}
Write-ShowcaseSettingsIni -Path $settingsIniPath -IniCameraView $chosenCamera.IniView -QualityPreset $Quality -Difficulty $AiDifficulty

$captureWallSec = 0.0
$encodeWallSec = 0.0
$capturedFrameCount = 0
$usedStartFrame = 0
$ueExitCode = -1
$actualVideoEncoder = $VideoEncoder
$uploadResult = $null
$publishSucceeded = $false

try {
    Write-ShowcaseLog ("Acquiring GPU lock and launching offscreen 8-car HUD+Audio capture (mode={0}, timeout={1}s)..." -f $CaptureMode, $CaptureTimeoutSeconds)
    $capClock = [Diagnostics.Stopwatch]::StartNew()

    & $GpuLockScript -TimeoutMinutes $GpuLockTimeoutMinutes -CanonicalRepo $resolvedProjectRoot -ScriptBlock {
        $proc = Start-Process -FilePath $ueExe -WorkingDirectory $resolvedProjectRoot -ArgumentList $ueArgs -PassThru -WindowStyle Hidden
        $null = $proc.Handle
        $timedOut = -not $proc.WaitForExit(1000 * $CaptureTimeoutSeconds)
        if ($timedOut) {
            if (-not $proc.HasExited) {
                $proc.Kill()
                $proc.WaitForExit()
            }
            $global:LASTEXITCODE = $EXIT_CODE_TIMEOUT
            return
        }
        $global:LASTEXITCODE = $proc.ExitCode
        return
    }
    $ueExitCode = $LASTEXITCODE
    $capClock.Stop()
    $captureWallSec = [math]::Round($capClock.Elapsed.TotalSeconds, 2)

    $wavExists = (Test-Path -LiteralPath $audioWavPath) -and ((Get-Item -LiteralPath $audioWavPath).Length -gt $WAV_HEADER_MIN_BYTES)
    $wavBytes = if ($wavExists) { (Get-Item -LiteralPath $audioWavPath).Length } else { 0 }
    $logMetrics = Parse-ShowcaseLogMetrics -LogPath $gameLogPath

    if ($CaptureMode -eq 'VideoPipe') {
        $rawVideoExists = (Test-Path -LiteralPath $rawVideoMp4Path) -and ((Get-Item -LiteralPath $rawVideoMp4Path).Length -gt 0)
        $rawVideoBytes = if ($rawVideoExists) { (Get-Item -LiteralPath $rawVideoMp4Path).Length } else { 0 }
        if ($null -ne $logMetrics.PipeFramesWritten) {
            $capturedFrameCount = $logMetrics.PipeFramesWritten
        } elseif ($null -ne $logMetrics.Frames) {
            $capturedFrameCount = $logMetrics.Frames
        }
        if (-not [string]::IsNullOrWhiteSpace($logMetrics.PipeEncoder)) {
            $actualVideoEncoder = $logMetrics.PipeEncoder
        }
        Write-ShowcaseLog ("UE video-pipe capture finished: exit={0}, encoder={1}, frames={2}, rawVideoBytes={3}, wavBytes={4}, avgWallMs={5}, wall={6}s" -f `
            $ueExitCode, $actualVideoEncoder, $capturedFrameCount, $rawVideoBytes, $wavBytes, $logMetrics.PipeAvgWallMs, $captureWallSec)

        if ($ueExitCode -eq $EXIT_CODE_TIMEOUT) {
            throw "UnrealEditor capture timed out after ${CaptureTimeoutSeconds}s. See $gameLogPath"
        }
        if (-not $rawVideoExists) {
            throw "Async video pipe MP4 missing or empty at '$rawVideoMp4Path'. Check $gameLogPath"
        }
        if ($capturedFrameCount -lt $MIN_CAPTURED_FRAMES) {
            throw "Too few frames captured ($capturedFrameCount < $MIN_CAPTURED_FRAMES). Check $gameLogPath"
        }
        if (-not $wavExists) {
            throw "Synchronized capture WAV missing or empty at '$audioWavPath'. Check $gameLogPath"
        }
        if ($ueExitCode -ne 0 -and -not $logMetrics.Passed) {
            $tailLines = if (Test-Path -LiteralPath $gameLogPath) { (Get-Content -LiteralPath $gameLogPath -Tail 25) -join "`n" } else { '(no log)' }
            throw "UE 8-car showcase capture exited with code $ueExitCode without PASS.`n$tailLines"
        }
        if (-not $logMetrics.Passed) {
            Write-ShowcaseLog "Warning: did not see explicit TOUR SHOWCASE CAPTURE PASS marker in game.log (exit=$ueExitCode)." 'WARN'
        }

        # Fast stream-copy remux: video stream is already H.264 High@L5.1 yuv420p from NVENC/x264 pipe;
        # mux 48 kHz stereo AAC (192 kbps) +faststart in < 1s with zero video re-encoding.
        Write-ShowcaseLog ("Fast-muxing {0} H.264 stream (-c:v copy) + 48 kHz Stereo AAC {1}k faststart MP4..." -f $actualVideoEncoder, $AUDIO_BITRATE_KBPS)
        $encClock = [Diagnostics.Stopwatch]::StartNew()
        $ffmpegArgs = @(
            '-y',
            '-hide_banner',
            '-loglevel', 'warning',
            '-i', $rawVideoMp4Path,
            '-i', $audioWavPath,
            '-map', '0:v:0',
            '-map', '1:a:0',
            '-c:v', 'copy',
            '-c:a', $AUDIO_CODEC,
            '-b:a', ('{0}k' -f $AUDIO_BITRATE_KBPS),
            '-ar', ([string]$AUDIO_SAMPLE_RATE_HZ),
            '-ac', ([string]$AUDIO_CHANNELS),
            '-shortest',
            '-movflags', '+faststart',
            $mp4Path
        )
        & $ffmpegExe @ffmpegArgs
        if ($LASTEXITCODE -ne 0) {
            throw "ffmpeg stream-copy + AAC muxing failed with exit code $LASTEXITCODE."
        }
        $encClock.Stop()
        $encodeWallSec = [math]::Round($encClock.Elapsed.TotalSeconds, 2)

        if (-not (Test-Path -LiteralPath $mp4Path) -or (Get-Item -LiteralPath $mp4Path).Length -le 0) {
            throw "Muxed MP4 is missing or empty at '$mp4Path'."
        }

        if (-not $KeepLocalFiles) {
            Remove-Item -LiteralPath $rawVideoMp4Path -Force -ErrorAction SilentlyContinue
            Remove-Item -LiteralPath $audioWavPath -Force -ErrorAction SilentlyContinue
        }
        Write-ShowcaseLog ("Muxed H.264+AAC MP4 (-c:v copy) in {0}s ({1} frames)." -f $encodeWallSec, $capturedFrameCount) 'OK'
    } else {
        $actualVideoEncoder = 'libx264'
        $frameFiles = @(Get-ChildItem -LiteralPath $framesStageDir -Filter 'MovieFrame*.png' -File -ErrorAction SilentlyContinue | Sort-Object Name)
        $capturedFrameCount = $frameFiles.Count
        Write-ShowcaseLog ("UE capture finished: exit={0}, frames={1}, wavBytes={2}, wall={3}s" -f $ueExitCode, $capturedFrameCount, $wavBytes, $captureWallSec)

        if ($ueExitCode -eq $EXIT_CODE_TIMEOUT) {
            throw "UnrealEditor capture timed out after ${CaptureTimeoutSeconds}s. See $gameLogPath"
        }
        if ($capturedFrameCount -lt $MIN_CAPTURED_FRAMES) {
            throw "Too few frames captured ($capturedFrameCount < $MIN_CAPTURED_FRAMES). Check $gameLogPath"
        }
        if (-not $wavExists) {
            throw "Synchronized capture WAV missing or empty at '$audioWavPath'. Check $gameLogPath"
        }

        if ($ueExitCode -ne 0 -and -not $logMetrics.Passed) {
            $tailLines = if (Test-Path -LiteralPath $gameLogPath) { (Get-Content -LiteralPath $gameLogPath -Tail 25) -join "`n" } else { '(no log)' }
            throw "UE 8-car showcase capture exited with code $ueExitCode without PASS.`n$tailLines"
        }
        if (-not $logMetrics.Passed) {
            Write-ShowcaseLog "Warning: did not see explicit TOUR SHOWCASE CAPTURE PASS marker in game.log (exit=$ueExitCode)." 'WARN'
        }

        # Skip dark unrendered init frame 0 if ever present (and trim audio identically to maintain 0 ms A/V lock).
        $frame0 = Join-Path $framesStageDir 'MovieFrame00000.png'
        $frame1 = Join-Path $framesStageDir 'MovieFrame00001.png'
        $usedStartFrame = 0
        if ((Test-Path -LiteralPath $frame0) -and (Test-Path -LiteralPath $frame1)) {
            $len0 = (Get-Item -LiteralPath $frame0).Length
            $len1 = (Get-Item -LiteralPath $frame1).Length
            if ($len0 -lt ($len1 * $LEGACY_DARK_FRAME0_SIZE_RATIO)) {
                $usedStartFrame = 1
                Write-ShowcaseLog ("Skipping dark init MovieFrame00000.png ({0} bytes vs frame1 {1} bytes) and trimming audio 1 frame." -f $len0, $len1)
            }
        }

        # Mux H.264 (High@L5.1 for 4K@30fps, yuv420p) + 48 kHz stereo AAC (192 kbps) +faststart MP4 via ffmpeg.
        Write-ShowcaseLog ("Muxing H.264 ({0}@L{1}, {2}, crf={3}) + 48 kHz Stereo AAC {4}k faststart MP4 ({5}x{6} @ {7}fps)..." -f $videoProfile, $h264Level, $VIDEO_PIXEL_FORMAT, $effectiveVideoQuality, $AUDIO_BITRATE_KBPS, $Width, $Height, $Fps)
        $encClock = [Diagnostics.Stopwatch]::StartNew()
        $ffmpegArgs = @(
            '-y',
            '-hide_banner',
            '-loglevel', 'warning',
            '-framerate', ([string]$Fps),
            '-start_number', ([string]$usedStartFrame),
            '-i', (Join-Path $framesStageDir 'MovieFrame%05d.png')
        )
        if ($usedStartFrame -gt 0) {
            $trimSec = [math]::Round($usedStartFrame / [double]$Fps, 6)
            $ffmpegArgs += @('-ss', ([string]$trimSec))
        }
        $ffmpegArgs += @(
            '-i', $audioWavPath,
            '-c:v', 'libx264',
            '-preset', $effectiveVideoPreset,
            '-profile:v', $videoProfile,
            '-level:v', $h264Level,
            '-crf', ([string]$effectiveVideoQuality),
            '-pix_fmt', $VIDEO_PIXEL_FORMAT,
            '-c:a', $AUDIO_CODEC,
            '-b:a', ('{0}k' -f $AUDIO_BITRATE_KBPS),
            '-ar', ([string]$AUDIO_SAMPLE_RATE_HZ),
            '-ac', ([string]$AUDIO_CHANNELS),
            '-shortest',
            '-movflags', '+faststart',
            $mp4Path
        )
        & $ffmpegExe @ffmpegArgs
        if ($LASTEXITCODE -ne 0) {
            throw "ffmpeg H.264+AAC muxing failed with exit code $LASTEXITCODE."
        }
        $encClock.Stop()
        $encodeWallSec = [math]::Round($encClock.Elapsed.TotalSeconds, 2)

        if (-not (Test-Path -LiteralPath $mp4Path) -or (Get-Item -LiteralPath $mp4Path).Length -le 0) {
            throw "Encoded MP4 is missing or empty at '$mp4Path'."
        }

        # Immediately delete bulky raw PNG sequence + raw WAV once MP4 is verified on disk (unless -KeepLocalFiles).
        if (-not $KeepLocalFiles) {
            Remove-Item -LiteralPath $framesStageDir -Recurse -Force -ErrorAction SilentlyContinue
            Remove-Item -LiteralPath $audioWavPath -Force -ErrorAction SilentlyContinue
        }
        Write-ShowcaseLog ("Muxed H.264+AAC MP4 in {0}s ({1} frames)." -f $encodeWallSec, $capturedFrameCount) 'OK'
    }

    # Probe final MP4 metadata via ffprobe (require BOTH H.264 High yuv420p video AND 48 kHz stereo AAC audio).
    $probeJsonRaw = (& $ffprobeExe -v error -print_format json -show_format -show_streams $mp4Path | Out-String)
    if ($LASTEXITCODE -ne 0) {
        throw "ffprobe failed on '$mp4Path'."
    }
    $probe = $probeJsonRaw | ConvertFrom-Json
    $vStream = $probe.streams | Where-Object { $_.codec_type -eq 'video' } | Select-Object -First 1
    $aStream = $probe.streams | Where-Object { $_.codec_type -eq 'audio' } | Select-Object -First 1
    if (-not $vStream) {
        throw "No video stream detected in '$mp4Path'."
    }
    if (-not $aStream) {
        throw "No audio stream detected in '$mp4Path'. Expected 48 kHz stereo AAC."
    }
    if ([string]$vStream.codec_name -ne 'h264') {
        throw "Unexpected video codec '$($vStream.codec_name)' (expected h264)."
    }
    if ([string]$vStream.pix_fmt -ne $VIDEO_PIXEL_FORMAT) {
        throw "Unexpected video pixel format '$($vStream.pix_fmt)' (expected $VIDEO_PIXEL_FORMAT)."
    }
    if ([int]$vStream.width -ne $Width -or [int]$vStream.height -ne $Height) {
        throw ("Unexpected video resolution {0}x{1} (expected {2}x{3})." -f $vStream.width, $vStream.height, $Width, $Height)
    }
    $probedNbFrames = 0
    if (($vStream.PSObject.Properties.Name -contains 'nb_frames') -and $vStream.nb_frames) {
        $probedNbFrames = [int]$vStream.nb_frames
        $expectedStreamFrames = $capturedFrameCount - $usedStartFrame
        if ($expectedStreamFrames -gt 0 -and $probedNbFrames -ne $expectedStreamFrames) {
            throw ("Video frame count mismatch: ffprobe nb_frames={0} vs captured={1}." -f $probedNbFrames, $expectedStreamFrames)
        }
    }
    if ([string]$aStream.codec_name -ne $AUDIO_CODEC -or [int]$aStream.sample_rate -ne $AUDIO_SAMPLE_RATE_HZ -or [int]$aStream.channels -ne $AUDIO_CHANNELS) {
        throw ("Unexpected audio stream format: codec={0}, rate={1}, channels={2} (expected {3}, {4}, {5})." -f `
            $aStream.codec_name, $aStream.sample_rate, $aStream.channels, $AUDIO_CODEC, $AUDIO_SAMPLE_RATE_HZ, $AUDIO_CHANNELS)
    }

    $durationSec = [math]::Round([double]$probe.format.duration, 2)
    $videoDurSec = if ($vStream.duration) { [math]::Round([double]$vStream.duration, 3) } else { $durationSec }
    $audioDurSec = if ($aStream.duration) { [math]::Round([double]$aStream.duration, 3) } else { $durationSec }
    $avSyncDeltaSec = [math]::Round([math]::Abs($videoDurSec - $audioDurSec), 3)
    if ($avSyncDeltaSec -gt $MAX_AV_SYNC_DELTA_SEC) {
        throw ("A/V duration mismatch {0}s exceeds {1}s budget (video={2}s, audio={3}s)." -f $avSyncDeltaSec, $MAX_AV_SYNC_DELTA_SEC, $videoDurSec, $audioDurSec)
    }

    # Verify real non-silent, non-clipping audio levels via ffmpeg volumedetect.
    $vol = Measure-AudioVolumeDb -FfmpegPath $ffmpegExe -MediaPath $mp4Path
    Write-ShowcaseLog ("Audio QA: codec=aac 48000Hz 2ch dur={0}s (delta={1}s) mean={2} dB max={3} dB" -f `
        $audioDurSec, $avSyncDeltaSec, $vol.MeanVolumeDb, $vol.MaxVolumeDb) 'OK'
    if ([double]::IsNegativeInfinity($vol.MeanVolumeDb) -or $vol.MeanVolumeDb -lt $MIN_AUDIO_MEAN_DB -or $vol.MaxVolumeDb -lt $MIN_AUDIO_MAX_DB) {
        throw ("Audio track appears silent (mean={0} dB, max={1} dB)." -f $vol.MeanVolumeDb, $vol.MaxVolumeDb)
    }
    if ($vol.MaxVolumeDb -gt $MAX_AUDIO_PEAK_DB) {
        throw ("Audio track clips above 0 dBFS (max={0} dB)." -f $vol.MaxVolumeDb)
    }

    $fileSizeBytes = [int64](Get-Item -LiteralPath $mp4Path).Length
    $fileSizeMB = [math]::Round($fileSizeBytes / 1MB, 2)
    $resolutionText = '{0}x{1}' -f $vStream.width, $vStream.height
    $fpsMeasured = $Fps
    if ($vStream.avg_frame_rate -match '^(\d+)/(\d+)$' -and [double]$Matches[2] -gt 0) {
        $fpsMeasured = [math]::Round([double]$Matches[1] / [double]$Matches[2], 2)
    }

    # Optional: extract 3 sampled frames (10% start/T1 pack, 50% mid-lap battle, 85% late-lap) fast (~1s) directly from final MP4.
    $sampledFrames = @()
    if (-not [string]::IsNullOrWhiteSpace($SampleFramesDir)) {
        $null = New-Item -ItemType Directory -Force -Path $SampleFramesDir
        for ($k = 0; $k -lt $SAMPLE_FRAME_FRACTIONS.Count; $k++) {
            $tSec = [math]::Round([math]::Max($SAMPLE_FRAME_MIN_TIME_SEC, $durationSec * $SAMPLE_FRAME_FRACTIONS[$k]), 2)
            $samplePng = Join-Path $SampleFramesDir ('sample_{0}_{1}pct.png' -f ($k + 1), [int]($SAMPLE_FRAME_FRACTIONS[$k] * 100))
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

    # Publish verified MP4 to selected destination (default: Google Drive via GoogleDriveFS;
    # Alibaba Cloud OSS only when explicitly opted in via -Destination Oss).
    $presignedUrl = ''
    $expiresUtc = ''
    $ossVerify = $null
    $googleDriveResult = $null
    $prunedPreviousFiles = @()
    $publishSucceeded = $false

    if (-not $SkipUpload) {
        if ($Destination -eq 'GoogleDrive') {
            $driveRoot = [System.IO.Path]::GetPathRoot($resolvedGoogleDriveDir)
            if (-not (Test-Path -LiteralPath $driveRoot)) {
                throw "Google Drive mount '$driveRoot' is not available. Ensure Google Drive for Desktop (GoogleDriveFS) is running."
            }
            $driveFsProc = @(Get-Process -Name 'GoogleDriveFS' -ErrorAction SilentlyContinue)
            if ($WaitForCloudUpload -and $driveFsProc.Count -eq 0) {
                throw "GoogleDriveFS process is not running; cannot verify cloud upload to '$resolvedGoogleDriveDir'."
            } elseif ($driveFsProc.Count -eq 0) {
                Write-ShowcaseLog "Advisory: GoogleDriveFS process is not running; local copy to '$resolvedGoogleDriveDir' will proceed without cloud upload verification." 'WARN'
            }
            if (-not (Test-Path -LiteralPath $resolvedGoogleDriveDir)) {
                $null = New-Item -ItemType Directory -Force -Path $resolvedGoogleDriveDir
                Write-ShowcaseLog ("Created Google Drive folder: {0}" -f $resolvedGoogleDriveDir)
            }
            Write-ShowcaseLog ("Copying {0} MB verified MP4 to Google Drive ({1})..." -f $fileSizeMB, $driveTargetPath)
            Copy-Item -LiteralPath $mp4Path -Destination $driveTargetPath -Force
            if (-not (Test-Path -LiteralPath $driveTargetPath)) {
                throw "Failed to copy MP4 to Google Drive target '$driveTargetPath'."
            }
            $copiedLen = [int64](Get-Item -LiteralPath $driveTargetPath).Length
            if ($copiedLen -ne $fileSizeBytes) {
                throw ("Copied file size mismatch on Google Drive ({0} bytes vs expected {1} bytes)." -f $copiedLen, $fileSizeBytes)
            }
            Write-ShowcaseLog ("Copied verified MP4 to Google Drive folder: {0} ({1} bytes)." -f $driveTargetPath, $copiedLen) 'OK'

            $driveVerify = $null
            if ($WaitForCloudUpload) {
                Write-ShowcaseLog ("Waiting for GoogleDriveFS cloud upload completion (timeout={0}s)..." -f $DriveUploadTimeoutSeconds)
                $driveVerify = Wait-GoogleDriveUpload `
                    -MiseExePath $miseExe `
                    -TargetPath $driveTargetPath `
                    -ExpectedSizeBytes $fileSizeBytes `
                    -TimeoutSeconds $DriveUploadTimeoutSeconds
                Write-ShowcaseLog ("Google Drive cloud upload VERIFIED: cloudId={0} size={1}B elapsed={2}s pendingOps={3}" -f `
                    $driveVerify.CloudId, $driveVerify.FileSizeBytes, $driveVerify.ElapsedSec, $driveVerify.OperationsPending) 'OK'
            } else {
                Write-ShowcaseLog "Skipping GoogleDriveFS cloud upload wait (default; pass -WaitForCloudUpload to poll DriveFS SQLite). Google Drive will sync in the background." 'OK'
            }

            if (-not $KeepPrevious) {
                $prunedPreviousFiles = @(Prune-OldShowcaseMp4s -DirectoryPath $resolvedGoogleDriveDir -KeepFileName $mp4FileName)
                if ($prunedPreviousFiles.Count -gt 0) {
                    Write-ShowcaseLog ("Pruned {0} older showcase MP4(s) from Google Drive: {1}" -f `
                        $prunedPreviousFiles.Count, ($prunedPreviousFiles -join ', '))
                    if ($WaitForCloudUpload) {
                        $null = Wait-DriveFsOperationsIdle -MiseExePath $miseExe -TimeoutSeconds $DRIVE_IDLE_TIMEOUT_SECONDS
                    }
                }
            }

            $googleDriveResult = [ordered]@{
                Directory           = $resolvedGoogleDriveDir
                FilePath            = $driveTargetPath
                DriveRelativePath   = $driveRelPath
                FileName            = $mp4FileName
                LocalCopyVerified   = $true
                WaitForCloudUpload  = [bool]$WaitForCloudUpload
                CloudUploadVerified = ($null -ne $driveVerify)
                CloudId             = if ($null -ne $driveVerify) { $driveVerify.CloudId } else { '' }
                CloudUrl            = if ($null -ne $driveVerify) { $driveVerify.CloudUrl } else { '' }
                VerifiedSizeBytes   = if ($null -ne $driveVerify) { $driveVerify.FileSizeBytes } else { $copiedLen }
                UploadElapsedSec    = if ($null -ne $driveVerify) { $driveVerify.ElapsedSec } else { $null }
                OperationsPending   = if ($null -ne $driveVerify) { $driveVerify.OperationsPending } else { $null }
                PrunedPreviousFiles = $prunedPreviousFiles
                KeepPrevious        = [bool]$KeepPrevious
            }
            $publishSucceeded = $true
        } else {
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
            $publishSucceeded = $true
            Write-ShowcaseLog ("OSS upload + verification PASS (GET_RANGE={0}, SIGNED_HEAD={1}, Content-Type={2})." -f `
                $uploadResult.get_range_status, $uploadResult.signed_head_status, $uploadResult.verified_content_type) 'OK'
        }
    }

    $summary = [ordered]@{
        Status             = 'succeeded'
        PipelineVersion    = $PIPELINE_VERSION
        CaptureMode        = $CaptureMode
        Destination          = $Destination
        FileName             = $mp4FileName
        LocalDestinationPath = if ($Destination -eq 'GoogleDrive' -and -not $SkipUpload) { $driveTargetPath } elseif (-not [string]::IsNullOrWhiteSpace($SaveMp4CopyPath)) { $SaveMp4CopyPath } else { '' }
        GoogleDrive          = $googleDriveResult
        ObjectKey          = if ($Destination -eq 'Oss') { $objectKey } else { '' }
        PresignedUrl       = $presignedUrl
        ExpiresUtc         = $expiresUtc
        Bucket             = if ($Destination -eq 'Oss') { $OssBucket } else { '' }
        Endpoint           = if ($Destination -eq 'Oss') { $OssEndpoint } else { '' }
        CommitSha          = $commitSha
        Track              = $chosenTrack.DisplayName
        TrackId            = $chosenTrack.CliId
        Car                = $chosenCar.DisplayName
        CarId              = $chosenCar.CliId
        GridPos            = $gridPosLabel
        FocusCarIndex      = $focusCarIndex
        FocusFinishRank    = $logMetrics.FocusRank
        RaceCarCount       = $SpectateAiCount
        AiDifficulty       = $AiDifficulty
        GridLineup         = $gridSlots
        Camera             = $chosenCamera.DisplayName
        CameraId           = $chosenCamera.Id
        CameraIniView      = $chosenCamera.IniView
        HudComposited      = $true
        Quality            = $Quality
        TimeOfDay          = $TimeOfDay
        Weather            = $weatherNorm
        Resolution         = $resolutionText
        Fps                = $fpsMeasured
        VideoCodec         = [string]$vStream.codec_name
        VideoEncoder       = $actualVideoEncoder
        VideoProfile       = $videoProfile
        VideoLevel         = $h264Level
        VideoCrf           = $effectiveVideoQuality
        PixelFormat        = [string]$vStream.pix_fmt
        AudioCodec         = [string]$aStream.codec_name
        AudioSampleRate    = [int]$aStream.sample_rate
        AudioChannels      = [int]$aStream.channels
        AudioBitrateKbps   = $AUDIO_BITRATE_KBPS
        AudioDurationSec   = $audioDurSec
        AvSyncDeltaSec     = $avSyncDeltaSec
        AudioMeanDb        = $vol.MeanVolumeDb
        AudioMaxDb         = $vol.MaxVolumeDb
        DurationSec        = $durationSec
        FileSizeMB         = $fileSizeMB
        FileSizeBytes      = $fileSizeBytes
        LapTimeSec         = $logMetrics.FocusLapTime
        FramesCaptured     = $capturedFrameCount
        FramesProbed       = $probedNbFrames
        PipeAvgReadbackMs  = $logMetrics.PipeAvgReadbackMs
        PipeAvgWallMs      = $logMetrics.PipeAvgWallMs
        PipeStalls         = $logMetrics.PipeStalls
        CaptureWallSec     = $captureWallSec
        EncodeWallSec      = $encodeWallSec
        OssVerification    = $ossVerify
        SampleFrames       = $sampledFrames
    }

    $summaryJson = $summary | ConvertTo-Json -Depth 6
    if (-not [string]::IsNullOrWhiteSpace($JsonOutputPath)) {
        $jsonParent = Split-Path -Parent $JsonOutputPath
        if ($jsonParent) { $null = New-Item -ItemType Directory -Force -Path $jsonParent }
        Set-Content -LiteralPath $JsonOutputPath -Value $summaryJson -Encoding UTF8
    }

    Write-Output $summaryJson
} finally {
    # Always clean up temporary raw video/PNGs/WAV and (unless -KeepLocalFiles / -SkipUpload) the local workDir.
    if (Test-Path -LiteralPath $workDir) {
        if (-not $KeepLocalFiles) {
            if (Test-Path -LiteralPath $rawVideoMp4Path) {
                Remove-Item -LiteralPath $rawVideoMp4Path -Force -ErrorAction SilentlyContinue
            }
            if (Test-Path -LiteralPath $framesStageDir) {
                Remove-Item -LiteralPath $framesStageDir -Recurse -Force -ErrorAction SilentlyContinue
            }
            if (Test-Path -LiteralPath $audioWavPath) {
                Remove-Item -LiteralPath $audioWavPath -Force -ErrorAction SilentlyContinue
            }
            if (-not $SkipUpload -and $publishSucceeded) {
                Remove-Item -LiteralPath $workDir -Recurse -Force -ErrorAction SilentlyContinue
            }
        }
    }
}
