# Run after Build.cmd. Rendering is opt-in so the normal matrix stays off the GPU.
param([switch]$Shots, [switch]$C4)

$ErrorActionPreference = 'Stop'
$root = Resolve-Path (Join-Path $PSScriptRoot '../..')
$engine = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$editor = Join-Path $engine 'Engine/Binaries/Win64/UnrealEditor-Cmd.exe'
$project = Join-Path $root 'UnrealTour.uproject'
foreach ($rate in 30,60,120) {
    $output = Join-Path $root "Saved/Ground/matrix$rate"
    New-Item -ItemType Directory -Force -Path $output | Out-Null
    $log = Join-Path $output 'run.log'
    $mode = if ($Shots -and $rate -eq 30) { '-RenderOffscreen' } else { '-nullrhi' }
    $extra = @()
    if ($C4) { $extra += '-TourC4' }
    & $editor $project -game -nosound -NoLiveCoding -unattended -nosplash -nop4 -benchmark -UseFixedTimeStep "-FPS=$rate" -TourGroundCheck "-TourOutput=$output" "-abslog=$log" -ModelContextProtocolPort=18692 $mode -windowed -ResX=1280 -ResY=720 @extra
    if ($LASTEXITCODE -ne 0 -or !(Select-String -Path $log -SimpleMatch 'TOUR GROUND PASS' -Quiet)) {
        throw "Ground check failed at $rate Hz. See $log"
    }
    Select-String -Path $log -Pattern 'TOUR (sampling|seams|C4|GROUND)' | ForEach-Object Line
}
