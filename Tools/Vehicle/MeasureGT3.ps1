# Run after Build.cmd. Reject overlapping editor, shader, Blender and C++ jobs.
[CmdletBinding()]
param([string]$Output, [int]$IdleTimeoutSeconds = 900)
$ErrorActionPreference = 'Stop'
$root = (Resolve-Path "$PSScriptRoot/../..").Path
if (!$Output) { $Output = Join-Path $root ("Saved/GT3Vehicle/fps-" + (Get-Date -Format 'yyyyMMdd-HHmmss')) }
$dir = (New-Item -ItemType Directory -Path $Output).FullName
$engine = if ($env:UE_ROOT) { $env:UE_ROOT } else { Join-Path $env:ProgramFiles 'Epic Games/UE_5.9' }
$exe = Join-Path $engine 'Engine/Binaries/Win64/UnrealEditor.exe'
function Get-CompetingJob([int]$ExceptId = -1) {
    Get-Process -Name UnrealEditor,UnrealEditor-Cmd,ShaderCompileWorker,blender,cl,link -ErrorAction SilentlyContinue |
        Where-Object { $_.Id -ne $ExceptId }
}
function Measure-CarRun($Car, $Width, $Height, $Index) {
    $deadline = (Get-Date).AddSeconds($IdleTimeoutSeconds)
    $attempt = 0
    do {
        while (Get-CompetingJob) {
            if ((Get-Date) -gt $deadline) { throw 'No idle measurement window' }
            Start-Sleep -Seconds 4
        }
        $attempt++
        $log = Join-Path $dir "${Car}_${Width}_${Index}_$attempt.log"
        $arguments = @("`"$root/UnrealTour.uproject`"", '-game', '-RenderOffscreen', '-windowed',
            "-ResX=$Width", "-ResY=$Height", '-ForceRes', '-unattended', '-nosound', '-nosplash',
            '-nop4', '-NoLiveCoding', '-TourMeasure', '-benchmark', '-UseFixedTimeStep', '-FPS=60',
            '-ExecCmds="Scalability 3"', "-abslog=`"$log`"")
        if ($Car -ne 'SU7') { $arguments += "-TourCar=$Car" }
        $job = Start-Process -FilePath $exe -ArgumentList $arguments -WindowStyle Hidden -PassThru
        $busy = $false
        while (!$job.WaitForExit(1500)) {
            if (Get-CompetingJob $job.Id) { $busy = $true }
        }
        $match = Select-String -Path $log -Pattern 'TOUR PERFORMANCE ([0-9.]+) FPS 300 frames'
        if ($job.ExitCode -ne 0 -or !$match) { throw "Measurement failed. See $log" }
        $fps = $match.Matches[0].Groups[1].Value
        $row = [pscustomobject]@{Car=$Car; Width=$Width; Run=$Index; FPS=$fps; Overlap=$busy; Log=$log}
        $row | Export-Csv (Join-Path $dir 'runs.csv') -NoTypeInformation -Append
        Write-Host "$Car $Width run $Index $fps FPS overlap=$busy"
        if ($busy -and (Get-Date) -gt $deadline) { throw 'Repeated overlapping editor jobs' }
    } while ($busy)
}
foreach ($size in @(@(1600,900,3), @(3840,2160,2))) {
    Measure-CarRun GT3 $size[0] $size[1] 0
    foreach ($i in 1..$size[2]) {
        foreach ($car in 'SU7','GT3') { Measure-CarRun $car $size[0] $size[1] $i }
    }
}
