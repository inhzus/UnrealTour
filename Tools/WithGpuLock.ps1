<#
.SYNOPSIS
    GPU & Visual Benchmark Mutex Wrapper for UnrealTour multi-agent workflows.

.DESCRIPTION
    Acquires a named Windows OS mutex (default: Global\UnrealTourGpuBench) so
    that concurrent GPU benchmarks, visual captures, and rendered smoke tests
    serialize cleanly without fighting over GPU frame pacing or VRAM.

    Handles AbandonedMutexException cleanly so a crashed process never deadlocks
    subsequent callers, warns cleanly if a user fullscreen UnrealEditor.exe is
    running in canonical C:\Users\suun\code\UnrealTour (without killing it), and
    propagates the exact child exit code while releasing the mutex in finally {}.

    Uses manual $args parsing before '--' (or the first non-wrapper token) so
    child command switches such as -game, -nullrhi, -NoProfile, or -abslog=...
    are never hijacked by PowerShell's parameter binder (works identically in
    Windows PowerShell 5.1, PowerShell 7+, and cmd.exe -File invocations).

.EXAMPLE
    .\Tools\WithGpuLock.ps1 -- cmd /c "CheckFast.cmd -ExistingBuild -WithSmoke"

.EXAMPLE
    .\Tools\WithGpuLock.ps1 -TimeoutMinutes 20 -- UnrealEditor-Cmd.exe UnrealTour.uproject -game -TourSmoke

.EXAMPLE
    .\Tools\WithGpuLock.ps1 -ScriptBlock { & ".\CheckFast.cmd" -ExistingBuild -WithSmoke }

.EXAMPLE
    .\Tools\WithGpuLock.ps1 -SelfTest
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# Defaults
$MutexName = 'Global\UnrealTourGpuBench'
$TimeoutMinutes = 15
$CanonicalRepo = 'C:\Users\suun\code\UnrealTour'
$Command = ''
$Arguments = @()
$ScriptBlock = $null
$SelfTest = $false
$Quiet = $false
$RemainingArgs = @()

# Parse wrapper options up to '--' or first positional executable token
$rawArgs = @($args)
$i = 0
while ($i -lt $rawArgs.Count) {
    $tok = $rawArgs[$i]
    if ($tok -is [string] -and $tok -eq '--') {
        $i++
        if ($i -lt $rawArgs.Count) {
            $RemainingArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
        }
        break
    }
    if ($tok -is [string]) {
        switch -Regex ($tok) {
            '^-MutexName$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-MutexName requires a value.' }
                $MutexName = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-TimeoutMinutes$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-TimeoutMinutes requires an integer value.' }
                $TimeoutMinutes = [int]$rawArgs[$i + 1]
                if ($TimeoutMinutes -lt 1 -or $TimeoutMinutes -gt 240) { throw '-TimeoutMinutes must be between 1 and 240.' }
                $i += 2; continue
            }
            '^-CanonicalRepo$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-CanonicalRepo requires a path.' }
                $CanonicalRepo = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-Command$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Command requires an executable path.' }
                $Command = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-Arguments$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Arguments requires an argument array.' }
                $val = $rawArgs[$i + 1]
                if ($val -is [System.Array]) { $Arguments = @($val | ForEach-Object { [string]$_ }) }
                else { $Arguments = @([string]$val) }
                $i += 2; continue
            }
            '^-ScriptBlock$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-ScriptBlock requires a scriptblock.' }
                $sb = $rawArgs[$i + 1]
                if ($sb -is [scriptblock]) { $ScriptBlock = $sb }
                else { $ScriptBlock = [scriptblock]::Create([string]$sb) }
                $i += 2; continue
            }
            '^-SelfTest$' {
                $SelfTest = $true; $i++; continue
            }
            '^-Quiet$' {
                $Quiet = $true; $i++; continue
            }
            '^(-Help|--help|-h|/\?)$' {
                Write-Host 'Usage: WithGpuLock.ps1 [-MutexName <name>] [-TimeoutMinutes <1..240>] [-CanonicalRepo <path>] [-Quiet] (-- <exe> [args...] | -Command <exe> [-Arguments <args[]>] | -ScriptBlock { ... } | -SelfTest)'
                exit 0
            }
            default {
                # First non-wrapper token starts the child command + args verbatim
                $RemainingArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
                $i = $rawArgs.Count
                break
            }
        }
    } else {
        $RemainingArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
        break
    }
}

function Write-GpuLog {
    param([string]$Message, [string]$Level = 'INFO')
    if ($Quiet -and $Level -eq 'INFO') { return }
    $ts = (Get-Date).ToString('HH:mm:ss.fff')
    if ($Level -eq 'WARN') {
        Write-Warning "[WithGpuLock][$ts] $Message"
    } elseif ($Level -eq 'ERROR') {
        Write-Error "[WithGpuLock][$ts] $Message" -ErrorAction Continue
    } else {
        Write-Host "[WithGpuLock][$ts] $Message"
    }
}

function Warn-CanonicalUnrealEditor {
    param([string]$RepoPath)
    if ([string]::IsNullOrWhiteSpace($RepoPath)) { return }
    $normRepo = $RepoPath.TrimEnd('\', '/').ToLowerInvariant()
    try {
        $procs = Get-CimInstance -ClassName Win32_Process -Filter "Name = 'UnrealEditor.exe'" -ErrorAction Stop
        foreach ($p in $procs) {
            $cmdLine = [string]$p.CommandLine
            if ([string]::IsNullOrWhiteSpace($cmdLine)) { continue }
            $lower = $cmdLine.ToLowerInvariant()
            if ($lower.Contains($normRepo)) {
                $isFullscreen = ($lower -match '(^|\s)-fullscreen(\s|$)')
                $modeTag = if ($isFullscreen) { 'fullscreen game' } else { 'editor/game' }
                Write-GpuLog "Detected live canonical UnrealEditor.exe ($modeTag, PID=$($p.ProcessId)) in $RepoPath. Proceeding without disturbing the user window; GPU timing may be affected." 'WARN'
            }
        }
    } catch {
        # Best-effort advisory check; never block execution if CIM is unavailable.
    }
}

function Invoke-GpuLockSelfTest {
    $testMutex = "Global\UnrealTourGpuBench_SelfTest_$PID"
    $tempDir = Join-Path ([System.IO.Path]::GetTempPath()) "UnrealTour_GpuLockTest_$PID"
    New-Item -ItemType Directory -Force -Path $tempDir | Out-Null
    $eventLog = Join-Path $tempDir 'events.log'
    $scriptPath = $PSCommandPath

    try {
        Write-GpuLog "Running concurrent serialization self-test (mutex=$testMutex)..."

        $workerTemplate = @'
$log = '{0}'
$id  = '{1}'
$rc  = {2}
$t0  = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
Add-Content -LiteralPath $log -Value "$id,ENTER,$t0" -Encoding UTF8
Start-Sleep -Milliseconds 600
$t1  = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
Add-Content -LiteralPath $log -Value "$id,EXIT,$t1" -Encoding UTF8
exit $rc
'@

        $w1Path = Join-Path $tempDir 'w1.ps1'
        $w2Path = Join-Path $tempDir 'w2.ps1'
        Set-Content -LiteralPath $w1Path -Value ($workerTemplate -f $eventLog, 'W1', 0) -Encoding UTF8
        Set-Content -LiteralPath $w2Path -Value ($workerTemplate -f $eventLog, 'W2', 7) -Encoding UTF8

        $psExe = (Get-Process -Id $PID).Path
        $qScript = '"' + $scriptPath + '"'
        $qPsExe  = '"' + $psExe + '"'
        $qW1     = '"' + $w1Path + '"'
        $qW2     = '"' + $w2Path + '"'
        $p1 = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $testMutex, '-TimeoutMinutes', '1', '-Quiet',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qW1
        )
        $null = $p1.Handle
        Start-Sleep -Milliseconds 120
        $p2 = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $testMutex, '-TimeoutMinutes', '1', '-Quiet',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qW2
        )
        $null = $p2.Handle

        $p1.WaitForExit()
        $p2.WaitForExit()

        if ($p1.ExitCode -ne 0) {
            throw "Worker W1 expected exit code 0, got $($p1.ExitCode)"
        }
        if ($p2.ExitCode -ne 7) {
            throw "Worker W2 expected propagated exit code 7, got $($p2.ExitCode)"
        }

        $lines = @(Get-Content -LiteralPath $eventLog -Encoding UTF8 | Where-Object { $_ -and $_.Trim().Length -gt 0 })
        if ($lines.Count -ne 4) {
            throw "Expected 4 lock trace events, got $($lines.Count): $($lines -join '; ')"
        }

        $events = foreach ($line in $lines) {
            $parts = $line.Split(',')
            [pscustomobject]@{
                Worker = $parts[0]
                Kind   = $parts[1]
                TimeMs = [int64]$parts[2]
            }
        }

        # Strict serialization invariant: second ENTER must happen after first EXIT.
        $okOrder = (
            $events[0].Kind -eq 'ENTER' -and
            $events[1].Kind -eq 'EXIT' -and
            $events[0].Worker -eq $events[1].Worker -and
            $events[2].Kind -eq 'ENTER' -and
            $events[3].Kind -eq 'EXIT' -and
            $events[2].Worker -eq $events[3].Worker -and
            $events[0].Worker -ne $events[2].Worker -and
            $events[2].TimeMs -ge $events[1].TimeMs
        )

        if (-not $okOrder) {
            throw "Lock overlap detected! Trace: $($lines -join ' | ')"
        }

        $gapMs = $events[2].TimeMs - $events[1].TimeMs
        Write-GpuLog "SELF-TEST PASS: W1 & W2 serialized cleanly (order=$($events[0].Worker)->$($events[2].Worker), handoff=${gapMs}ms, exit codes 0 & 7 propagated)."
        return 0
    } finally {
        Remove-Item -LiteralPath $tempDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}

if ($SelfTest) {
    $code = Invoke-GpuLockSelfTest
    exit $code
}

# Resolve target command
$resolvedCmd = $Command
$resolvedArgs = @($Arguments)

if (-not $ScriptBlock -and [string]::IsNullOrWhiteSpace($resolvedCmd) -and $RemainingArgs.Count -gt 0) {
    $resolvedCmd = $RemainingArgs[0]
    if ($RemainingArgs.Count -gt 1) {
        $resolvedArgs = @($RemainingArgs[1..($RemainingArgs.Count - 1)])
    }
}

if (-not $ScriptBlock -and [string]::IsNullOrWhiteSpace($resolvedCmd)) {
    Write-GpuLog "Usage: WithGpuLock.ps1 [-MutexName <name>] [-TimeoutMinutes <int>] (-- <exe> [args...] | -Command <exe> [-Arguments <args[]>] | -ScriptBlock { ... } | -SelfTest)" 'ERROR'
    exit 2
}

$mutex = $null
$acquired = $false
$exitCode = 1

try {
    $mutex = [System.Threading.Mutex]::new($false, $MutexName)
    $timeoutMs = $TimeoutMinutes * 60 * 1000
    $waitStart = [System.Diagnostics.Stopwatch]::StartNew()

    Write-GpuLog "Waiting for GPU mutex '$MutexName' (timeout=${TimeoutMinutes}m, PID=$PID)..."
    try {
        $acquired = $mutex.WaitOne($timeoutMs)
    } catch [System.Threading.AbandonedMutexException] {
        # Previous owner crashed or was terminated without releasing; ownership is now ours.
        $acquired = $true
        Write-GpuLog "Acquired abandoned GPU mutex '$MutexName' (previous holder exited abnormally)." 'WARN'
    }

    $waitStart.Stop()
    if (-not $acquired) {
        Write-GpuLog "Timed out after ${TimeoutMinutes}m waiting for GPU mutex '$MutexName'." 'ERROR'
        exit 124
    }

    Write-GpuLog ("Acquired GPU mutex '{0}' after {1:N2}s." -f $MutexName, $waitStart.Elapsed.TotalSeconds)
    Warn-CanonicalUnrealEditor -RepoPath $CanonicalRepo

    if ($ScriptBlock) {
        $global:LASTEXITCODE = 0
        & $ScriptBlock
        if ($null -ne $LASTEXITCODE) {
            $exitCode = [int]$LASTEXITCODE
        } else {
            $exitCode = 0
        }
    } else {
        $global:LASTEXITCODE = 0
        & $resolvedCmd @resolvedArgs
        if ($null -ne $LASTEXITCODE) {
            $exitCode = [int]$LASTEXITCODE
        } else {
            $exitCode = 0
        }
    }
} finally {
    if ($acquired -and $null -ne $mutex) {
        try {
            $mutex.ReleaseMutex()
            Write-GpuLog "Released GPU mutex '$MutexName' (exit=$exitCode)."
        } catch {
            Write-GpuLog "Failed to release GPU mutex '$MutexName': $($_.Exception.Message)" 'WARN'
        }
    }
    if ($null -ne $mutex) {
        $mutex.Dispose()
    }
}

exit $exitCode
