# Braking-overhaul acceptance runner for owners and CI.
#
# Rebuilds (optional), runs the active and compat straight captures at
# 30/60/120/240 Hz, executes the braking automation tests and validates the
# captures with PhysicsBench.py, TestUltra.py and BrakeAnalysis.py.
#
# Usage:
#   pwsh -File Tools\BrakeOwnerCheck.ps1                    # full check
#   pwsh -File Tools\BrakeOwnerCheck.ps1 -SkipBuild         # use existing DLL
#   pwsh -File Tools\BrakeOwnerCheck.ps1 -SkipStraight      # tests + bench only
#   pwsh -File Tools\BrakeOwnerCheck.ps1 -OutputRoot Saved\BrakeOwner
#
# Exit code 0 only when every gate passes.
param(
    [switch]$SkipBuild,
    [switch]$SkipStraight,
    [switch]$SkipAutomation,
    [string]$OutputRoot = "",
    [ValidateSet(30, 60, 120, 240)][int[]]$Rates = @(30, 60, 120, 240)
)
$ErrorActionPreference = 'Stop'
$root = Split-Path -Parent $PSScriptRoot
if (!$OutputRoot) { $OutputRoot = Join-Path $root "Saved\BrakeOwnerCheck\$(Get-Date -Format 'yyyyMMdd-HHmmss')" }
$OutputRoot = [IO.Path]::GetFullPath($OutputRoot)
New-Item -ItemType Directory -Force -Path $OutputRoot | Out-Null
$engine = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$editor = Join-Path $engine 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$project = Join-Path $root 'UnrealTour.uproject'
$python = Join-Path $engine 'Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe'
if (!(Test-Path -LiteralPath $python)) {
    $python = (Get-Command python -ErrorAction SilentlyContinue).Source
    if (!$python) { throw 'Python 3 was not found (checked UE bundled Python and PATH).' }
}
if (!(Test-Path -LiteralPath $editor)) { throw "UnrealEditor-Cmd.exe was not found at $editor. Set UE_ROOT." }

$summary = [ordered]@{
    started = (Get-Date).ToString('s')
    root = $root
    output = $OutputRoot
    rates = @($Rates)
    steps = [ordered]@{}
    status = 'failed'
}
$failures = New-Object System.Collections.Generic.List[string]

function Step-Result([string]$Name, [bool]$Ok, [string]$Detail) {
    $summary.steps[$Name] = [ordered]@{ pass = $Ok; detail = $Detail }
    $tag = if ($Ok) { 'PASS' } else { 'FAIL' }
    Write-Output ("[{0}] {1}: {2}" -f $tag, $Name, $Detail)
    if (!$Ok) { $failures.Add("${Name}: $Detail") | Out-Null }
}

# 1. Build.
if (!$SkipBuild) {
    $buildLog = Join-Path $OutputRoot 'build.log'
    & cmd /c "`"$root\Build.cmd`"" *> $buildLog
    $ok = ($LASTEXITCODE -eq 0)
    Step-Result 'build' $ok $(if ($ok) { 'Build.cmd succeeded' } else { "Build failed, see $buildLog" })
    if (!$ok) { $summary.finished = (Get-Date).ToString('s'); $summary | ConvertTo-Json -Depth 6 | Set-Content (Join-Path $OutputRoot 'summary.json'); exit 1 }
} else {
    Step-Result 'build' (Test-Path (Join-Path $root 'Binaries\Win64\UnrealEditor-UnrealTour.dll')) 'skipped rebuild; DLL exists'
}

# 2. Straight captures (active at every rate plus one compat rollback capture).
if (!$SkipStraight) {
    foreach ($rate in $Rates) {
        $dir = Join-Path $OutputRoot "straight$rate"
        New-Item -ItemType Directory -Force -Path $dir | Out-Null
        & $editor $project -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
            -TourStraight -TourStraightTest -benchmark -UseFixedTimeStep "-FPS=$rate" `
            "-TourPowerLog=$dir\power.csv" "-abslog=$dir\game.log" *> (Join-Path $dir 'stdout.log')
        $log = Get-Content (Join-Path $dir 'game.log') -Raw -ErrorAction SilentlyContinue
        $ok = ($LASTEXITCODE -eq 0) -and ($log -match 'TOUR STRAIGHT PASS')
        Step-Result "straight_${rate}Hz" $ok $(if ($ok) { 'TOUR STRAIGHT PASS' } else { "exit=$LASTEXITCODE" })
    }
    $compatDir = Join-Path $OutputRoot 'straight120-compat'
    New-Item -ItemType Directory -Force -Path $compatDir | Out-Null
    & $editor $project -game -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
        -TourStraight -TourStraightTest -benchmark -UseFixedTimeStep '-FPS=120' -TourPhysicsCompat `
        "-TourPowerLog=$compatDir\power.csv" "-abslog=$compatDir\game.log" *> (Join-Path $compatDir 'stdout.log')
    $compatLog = Get-Content (Join-Path $compatDir 'game.log') -Raw -ErrorAction SilentlyContinue
    $compatOk = ($LASTEXITCODE -eq 0) -and ($compatLog -match 'TOUR STRAIGHT PASS')
    Step-Result 'straight_120Hz_compat' $compatOk $(if ($compatOk) { 'TOUR STRAIGHT PASS' } else { "exit=$LASTEXITCODE" })

    $activeDirs = @()
    foreach ($rate in $Rates) { $activeDirs += (Join-Path $OutputRoot "straight$rate") }
    $benchLog = Join-Path $OutputRoot 'physicsbench.log'
    & $python (Join-Path $root 'Tools\PhysicsBench.py') @activeDirs $compatDir `
        "--json-out=$OutputRoot\physicsbench.json" *> $benchLog
    $benchOk = ($LASTEXITCODE -eq 0) -and ((Get-Content $benchLog -Raw) -match 'PHYSICS BENCH PASS')
    Step-Result 'physicsbench' $benchOk $(if ($benchOk) { 'PHYSICS BENCH PASS' } else { "see $benchLog" })

    $ultraLog = Join-Path $OutputRoot 'testultra.log'
    & $python (Join-Path $root 'Tools\TestUltra.py') @activeDirs *> $ultraLog
    $ultraOk = ($LASTEXITCODE -eq 0)
    Step-Result 'testultra_active' $ultraOk $(if ($ultraOk) { 'rate sensitivity and identities pass' } else { "see $ultraLog" })

    $ultraCompatLog = Join-Path $OutputRoot 'testultra-compat.log'
    & $python (Join-Path $root 'Tools\TestUltra.py') $compatDir *> $ultraCompatLog
    $ultraCompatOk = ($LASTEXITCODE -eq 0)
    Step-Result 'testultra_compat' $ultraCompatOk $(if ($ultraCompatOk) { 'compat rollback capture passes' } else { "see $ultraCompatLog" })

    $analysisLog = Join-Path $OutputRoot 'brake-analysis.log'
    & $python (Join-Path $root 'Tools\BrakeAnalysis.py') --gates active @activeDirs `
        "--json-out=$OutputRoot\brake-analysis-active.json" *> $analysisLog
    $activeAnalysisOk = ($LASTEXITCODE -eq 0)
    Step-Result 'brake_analysis_active' $activeAnalysisOk $(if ($activeAnalysisOk) { '300->100 <= 200 m and all active gates pass' } else { "see $analysisLog" })

    & $python (Join-Path $root 'Tools\BrakeAnalysis.py') --gates compat $compatDir `
        "--json-out=$OutputRoot\brake-analysis-compat.json" *> (Join-Path $OutputRoot 'brake-analysis-compat.log')
    $compatAnalysisOk = ($LASTEXITCODE -eq 0)
    Step-Result 'brake_analysis_compat' $compatAnalysisOk $(if ($compatAnalysisOk) { 'compat baseline gates pass' } else { 'see brake-analysis-compat.log' })
}

# 3. Braking automation tests (includes BrakeBench writing Saved/BrakeOverhaul/brake_bench.csv).
if (!$SkipAutomation) {
    $testLog = Join-Path $OutputRoot 'brake-automation.log'
    & $editor $project -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
        '-ExecCmds=Automation RunTests UnrealTour.Drive.Brake;Quit' `
        '-TestExit=Automation Test Queue Empty' "-abslog=$testLog" *> (Join-Path $OutputRoot 'automation-stdout.log')
    $text = Get-Content $testLog -Raw -ErrorAction SilentlyContinue
    $failed = [regex]::Matches($text, 'Result=\{Fail\}').Count
    $passed = [regex]::Matches($text, 'Result=\{Success\}').Count
    $ok = ($failed -eq 0) -and ($passed -ge 13)
    Step-Result 'brake_automation' $ok "passed=$passed failed=$failed"
    $benchCsv = Join-Path $root 'Saved\BrakeOverhaul\brake_bench.csv'
    if (Test-Path -LiteralPath $benchCsv) {
        & $python (Join-Path $root 'Tools\BrakeAnalysis.py') --mode bench $benchCsv *> (Join-Path $OutputRoot 'bench-analysis.log')
        $benchToolOk = ($LASTEXITCODE -eq 0)
        Step-Result 'brake_bench' $benchToolOk $(if ($benchToolOk) { 'bench CSV gates pass' } else { 'see bench-analysis.log' })
    } else {
        Step-Result 'brake_bench' $false 'Saved\BrakeOverhaul\brake_bench.csv was not produced'
    }
}

$summary.finished = (Get-Date).ToString('s')
$summary.failures = @($failures)
$summary.status = if ($failures.Count -eq 0) { 'passed' } else { 'failed' }
$json = $summary | ConvertTo-Json -Depth 6
Set-Content -LiteralPath (Join-Path $OutputRoot 'summary.json') -Value $json
Write-Output $json
if ($failures.Count -eq 0) { exit 0 } else { exit 1 }
