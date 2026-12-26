[CmdletBinding()]
param(
    [ValidateRange(1,1000)][int]$Laps = 2,
    [ValidateRange(1,86400)][int]$TimeoutSeconds = 600,
    [ValidateSet(30,60,120)][int]$Hz = 60,
    [ValidateRange(100,173)][int]$CapKph = 173,
    [string]$Output,
    [ValidatePattern('^\d+(,\d+)*$')][string]$Shots,
    [ValidatePattern('^[A-Za-z0-9_-]+$')][string]$Car = 'SU7',
    [switch]$Headless,
    [switch]$ExistingBuild
)

$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (!$Output) { $Output = Join-Path $root ("Saved\AutoDrive\" + (Get-Date -Format 'yyyyMMdd-HHmmss-fff')) }
$dir = $ExecutionContext.SessionState.Path.GetUnresolvedProviderPathFromPSPath($Output)
if (Test-Path -LiteralPath $dir) { throw "Choose a new output directory. Already exists at $dir" }
$null = New-Item -ItemType Directory -Path $dir
if (!$env:UE_ROOT) { $env:UE_ROOT = 'C:\Program Files\Epic Games\UE_5.9' }
$exe = Join-Path $env:UE_ROOT 'Engine\Binaries\Win64\UnrealEditor.exe'
$settings = [ordered]@{
    project = "$root\UnrealTour.uproject"
    engine = $exe
    laps = $Laps
    timeout_s = $TimeoutSeconds
    fixed_hz = $Hz
    speed_cap_kph = $CapKph
    car = $Car
    rendered = !$Headless
    capture_m = @()
    camera = 'chase'
    output = $dir
}
$result = [ordered]@{
    status = 'failed'
    exit_code = 1
    settings = $settings
    unavailable = @('gear','handbrake','longitudinal_slip_ratio','health','wear','damage','gpu_ms')
    completed_laps = 0
    failed_laps = 0
    lap_times_s = @()
    recovery_requests = 0
    recoveries = 0
    chassis_hits = 0
    contact_loss_frames = 0
    screenshots = @()
}

try {
    if (!(Test-Path -LiteralPath $exe)) { throw "Unreal Engine 5.9 was not found at $exe. Set UE_ROOT to its installation directory." }
    if (!$ExistingBuild) {
        & "$root\Build.cmd" > "$dir\build.log"
        if ($LASTEXITCODE) { throw "Build failed. See $dir\build.log" }
    }
    if (!(Test-Path -LiteralPath "$root\Binaries\Win64\UnrealEditor-UnrealTour.dll")) { throw 'Missing project module' }
    $options = @(
        ('"{0}"' -f $settings.project), '-game', '-unattended', '-nosound', '-nosplash', '-nop4', '-NoLiveCoding',
        '-benchmark', '-UseFixedTimeStep', "-FPS=$Hz", "-TourAILaps=$Laps", "-TourCap=$CapKph",
        ('-TourOutput="{0}"' -f $dir), ('-abslog="{0}\game.log"' -f $dir)
    )
    if ($Headless) {
        if ($Shots) { throw 'Screenshots require rendering. Omit -Headless.' }
        $options += '-nullrhi'
    } else {
        if (!$Shots) { $Shots = '150,800,1800,2500' }
        $settings.capture_m = @($Shots.Split(',') | ForEach-Object { [int]$_ } | Sort-Object -Unique)
        $options += @('-RenderOffscreen','-windowed','-ResX=1600','-ResY=900','-ForceRes',
            '-ExecCmds="r.Shadow.Virtual.AllowScreenOverflowMessages 0"',
            ('-TourShots=' + ($settings.capture_m -join ',')))
    }
    if ($Car -ne 'SU7') { $options += "-TourCar=$Car" }
    $settings.arguments = $options
    $clock = [Diagnostics.Stopwatch]::StartNew()
    $game = Start-Process -FilePath $exe -WorkingDirectory $root -ArgumentList $options -PassThru -WindowStyle Hidden
    if (!$game.WaitForExit(1000*$TimeoutSeconds)) {
        $result.status = 'timeout'
        $result.exit_code = 124
        # Only this launch's process handle is eligible for termination.
        if (!$game.HasExited) { $game.Kill(); $game.WaitForExit() }
    }
    $result.wall_s = [math]::Round($clock.Elapsed.TotalSeconds,3)
    $result.game_exit_code = $game.ExitCode
    $csv = "$dir\telemetry.csv"
    if (Test-Path -LiteralPath $csv) {
        $header = Get-Content -LiteralPath $csv -TotalCount 1
        $tail = Get-Content -LiteralPath $csv -Tail 2
        $row = @($header; $tail) | ConvertFrom-Csv | Where-Object { $_.capture_m -match '^-?\d+$' } | Select-Object -Last 1
        if ($row) {
            $result.completed_laps = [int]$row.completed
            $result.recovery_requests = [int]$row.recovery_required
            $result.chassis_hits = [int]$row.chassis_hits
            $result.contact_loss_frames = [int]$row.contact_loss_frames
            $result.max_error_m = [double]$row.max_error_m
            $result.max_kph = [double]$row.max_kph
            $result.sim_s = [double]$row.time_s
            $result.station_m = [double]$row.station_m
        }
    }
    $passed = $false
    if (Test-Path -LiteralPath "$dir\game.log") {
        foreach ($line in (Select-String -LiteralPath "$dir\game.log" -Pattern 'TOUR AI lap=\d+ time=([\d.]+)')) {
            $result.lap_times_s += [double]$line.Matches[0].Groups[1].Value
        }
        $passed = Select-String -LiteralPath "$dir\game.log" -SimpleMatch "TOUR AI PASS laps=$Laps " -Quiet
    }
    foreach ($m in $settings.capture_m) {
        $image = Join-Path $dir ('station-{0:d4}m.png' -f $m)
        if ((Test-Path -LiteralPath $image) -and (Get-Item -LiteralPath $image).Length -gt 0) {
            $result.screenshots += $image
        }
    }
    if ($result.status -ne 'timeout' -and $game.ExitCode -eq 0 -and $passed -and
        $result.completed_laps -eq $Laps -and $result.lap_times_s.Count -eq $Laps -and
        $result.screenshots.Count -eq $settings.capture_m.Count) {
        $result.status = 'passed'
        $result.exit_code = 0
    } elseif ($row -and $result.completed_laps -lt $Laps) {
        $result.failed_laps = 1
    }
} catch {
    $result.error = $_.Exception.Message
}
$json = $result | ConvertTo-Json -Depth 5
[IO.File]::WriteAllText("$dir\summary.json", $json)
Write-Output $json
exit $result.exit_code
