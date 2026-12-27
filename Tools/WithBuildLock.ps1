<#
.SYNOPSIS
    Global Cross-Worktree Build Concurrency Lock & CPU Priority Wrapper for UnrealTour.

.DESCRIPTION
    Acquires a named Windows OS mutex (default: Global\UnrealTourBuildLock) so
    that at most one UE C++ compilation runs at a time across ALL worktrees on
    the workstation, preventing CPU/RAM saturation and foreground game stutter.

    - Uses a kernel-level OS mutex with blocking WaitOne() (zero busy-spinning).
    - Automatically recovers from crashed or force-killed lock holders via
      AbandonedMutexException (zero stuck lockfiles).
    - Prints one clear status line ("Waiting for UnrealTour build lock...") when
      another build currently holds the lock, then waits quietly until it finishes.
    - Sets the process CPU priority (default: BelowNormal, overridable via
      -Priority or TOUR_BUILD_PRIORITY) so the launched build and all inherited
      child compiler processes yield cleanly to foreground applications/games.
    - Bypassable via -NoLock or TOUR_NO_BUILD_LOCK=1 (default ON).

    Uses manual $args parsing before '--' (or the first non-wrapper token) so
    child switches such as -Project=..., -WaitMutex, -MaxParallelActions=4, or
    -DisableAdaptiveUnity are never hijacked by PowerShell's parameter binder
    (works identically in Windows PowerShell 5.1, PowerShell 7+, and cmd.exe).

.EXAMPLE
    .\Tools\WithBuildLock.ps1 -- cmd /c "Build.bat UnrealTourEditor Win64 Development ..."

.EXAMPLE
    .\Tools\WithBuildLock.ps1 -Priority BelowNormal -- "C:\Program Files\Epic Games\UE_5.9\Engine\Build\BatchFiles\Build.bat" UnrealTourEditor Win64 Development

.EXAMPLE
    .\Tools\WithBuildLock.ps1 -SelfTest
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# Defaults
$MutexName = 'Global\UnrealTourBuildLock'
$TimeoutMinutes = 30
$Priority = if (-not [string]::IsNullOrWhiteSpace($env:TOUR_BUILD_PRIORITY)) { $env:TOUR_BUILD_PRIORITY } else { 'BelowNormal' }
$NoLock = ($env:TOUR_NO_BUILD_LOCK -eq '1')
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
            '^-Priority$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Priority requires a value (Idle|Low|BelowNormal|Normal|AboveNormal|High).' }
                $Priority = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-NoLock$' {
                $NoLock = $true; $i++; continue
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
                Write-Host 'Usage: WithBuildLock.ps1 [-MutexName <name>] [-TimeoutMinutes <1..240>] [-Priority <BelowNormal|Normal|Idle|AboveNormal|High>] [-NoLock] [-Quiet] (-- <exe> [args...] | -Command <exe> [-Arguments <args[]>] | -ScriptBlock { ... } | -SelfTest)'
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

function Write-BuildLockLog {
    param([string]$Message, [string]$Level = 'INFO')
    if ($Quiet -and $Level -eq 'INFO') { return }
    $ts = (Get-Date).ToString('HH:mm:ss.fff')
    if ($Level -eq 'WARN') {
        Write-Warning "[WithBuildLock][$ts] $Message"
    } elseif ($Level -eq 'ERROR') {
        Write-Error "[WithBuildLock][$ts] $Message" -ErrorAction Continue
    } else {
        Write-Host "[WithBuildLock][$ts] $Message"
    }
}

function Resolve-PriorityClass {
    param([string]$Name)
    $norm = if ($null -eq $Name) { '' } else { $Name.Trim().ToLowerInvariant() }
    switch ($norm) {
        ''            { return [System.Diagnostics.ProcessPriorityClass]::BelowNormal }
        'belownormal' { return [System.Diagnostics.ProcessPriorityClass]::BelowNormal }
        'normal'      { return [System.Diagnostics.ProcessPriorityClass]::Normal }
        'idle'        { return [System.Diagnostics.ProcessPriorityClass]::Idle }
        'low'         { return [System.Diagnostics.ProcessPriorityClass]::Idle }
        'abovenormal' { return [System.Diagnostics.ProcessPriorityClass]::AboveNormal }
        'high'        { return [System.Diagnostics.ProcessPriorityClass]::High }
        default {
            Write-BuildLockLog "Unknown priority '$Name'; defaulting to BelowNormal." 'WARN'
            return [System.Diagnostics.ProcessPriorityClass]::BelowNormal
        }
    }
}

function Open-BuildMutex {
    param([string]$Name)
    try {
        return [System.Threading.Mutex]::new($false, $Name)
    } catch [System.UnauthorizedAccessException] {
        if ($Name.StartsWith('Global\', [System.StringComparison]::OrdinalIgnoreCase)) {
            $fallback = 'Local\' + $Name.Substring(7)
            Write-BuildLockLog "Access denied creating '$Name'; falling back to '$fallback'." 'WARN'
            return [System.Threading.Mutex]::new($false, $fallback)
        }
        throw
    }
}

function Invoke-BuildLockSelfTest {
    $testMutex = "Global\UnrealTourBuildLock_SelfTest_$PID"
    $tempDir = Join-Path ([System.IO.Path]::GetTempPath()) "UnrealTour_BuildLockTest_$PID"
    New-Item -ItemType Directory -Force -Path $tempDir | Out-Null
    $scriptPath = $PSCommandPath
    $psExe = (Get-Process -Id $PID).Path

    try {
        # ----------------------------------------------------------------------
        # Test 1: Strict concurrent serialization, wait notice, priority, exit codes
        # ----------------------------------------------------------------------
        Write-BuildLockLog "Self-test 1/3: Concurrent serialization + priority + exit code propagation (mutex=$testMutex)..."
        $eventLog = Join-Path $tempDir 'events.log'
        $w2Out = Join-Path $tempDir 'w2_stdout.log'
        $w2Err = Join-Path $tempDir 'w2_stderr.log'

        $workerTemplate = @'
$log = '{0}'
$id  = '{1}'
$rc  = {2}
$prio = [System.Diagnostics.Process]::GetCurrentProcess().PriorityClass.ToString()
$t0  = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
Add-Content -LiteralPath $log -Value "$id,ENTER,$t0,$prio" -Encoding UTF8
Start-Sleep -Milliseconds 650
$t1  = [DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()
Add-Content -LiteralPath $log -Value "$id,EXIT,$t1,$prio" -Encoding UTF8
exit $rc
'@

        $w1Path = Join-Path $tempDir 'w1.ps1'
        $w2Path = Join-Path $tempDir 'w2.ps1'
        Set-Content -LiteralPath $w1Path -Value ($workerTemplate -f $eventLog, 'W1', 0) -Encoding UTF8
        Set-Content -LiteralPath $w2Path -Value ($workerTemplate -f $eventLog, 'W2', 7) -Encoding UTF8

        $qScript = '"' + $scriptPath + '"'
        $qPsExe  = '"' + $psExe + '"'
        $qW1     = '"' + $w1Path + '"'
        $qW2     = '"' + $w2Path + '"'

        $p1 = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $testMutex, '-TimeoutMinutes', '1', '-Priority', 'BelowNormal',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qW1
        )
        $null = $p1.Handle
        Start-Sleep -Milliseconds 180

        $p2 = Start-Process -FilePath $psExe -PassThru -NoNewWindow -RedirectStandardOutput $w2Out -RedirectStandardError $w2Err -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $testMutex, '-TimeoutMinutes', '1', '-Priority', 'Normal',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qW2
        )
        $null = $p2.Handle

        $p1.WaitForExit()
        $p2.WaitForExit()

        if ($p1.ExitCode -ne 0) { throw "W1 expected exit code 0, got $($p1.ExitCode)" }
        if ($p2.ExitCode -ne 7) { throw "W2 expected propagated exit code 7, got $($p2.ExitCode)" }

        $w2StdoutText = if (Test-Path -LiteralPath $w2Out) { Get-Content -LiteralPath $w2Out -Raw } else { '' }
        if ($w2StdoutText -notmatch 'Waiting for UnrealTour build lock\.\.\.') {
            throw "Expected contended waiter W2 to print 'Waiting for UnrealTour build lock...', got: $w2StdoutText"
        }

        $lines = @(Get-Content -LiteralPath $eventLog -Encoding UTF8 | Where-Object { $_ -and $_.Trim().Length -gt 0 })
        if ($lines.Count -ne 4) {
            throw "Expected 4 lock trace events, got $($lines.Count): $($lines -join '; ')"
        }

        $events = foreach ($line in $lines) {
            $parts = $line.Split(',')
            [pscustomobject]@{
                Worker   = $parts[0]
                Kind     = $parts[1]
                TimeMs   = [int64]$parts[2]
                Priority = $parts[3]
            }
        }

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

        $w1Prio = ($events | Where-Object { $_.Worker -eq 'W1' } | Select-Object -First 1).Priority
        $w2Prio = ($events | Where-Object { $_.Worker -eq 'W2' } | Select-Object -First 1).Priority
        if ($w1Prio -ne 'BelowNormal') { throw "Expected W1 child priority BelowNormal, got $w1Prio" }
        if ($w2Prio -ne 'Normal') { throw "Expected W2 child priority Normal, got $w2Prio" }

        $gapMs = $events[2].TimeMs - $events[1].TimeMs
        Write-BuildLockLog "Self-test 1/3 PASS: $($events[0].Worker)->$($events[2].Worker) serialized cleanly (handoff=${gapMs}ms, wait notice printed, priorities BelowNormal & Normal verified, exit codes 0 & 7 propagated)."

        # ----------------------------------------------------------------------
        # Test 2: Crash/kill recovery (OS auto-releases abandoned mutex immediately)
        # ----------------------------------------------------------------------
        $crashMutex = "Global\UnrealTourBuildLock_CrashTest_$PID"
        Write-BuildLockLog "Self-test 2/3: Holder crash/kill recovery (mutex=$crashMutex)..."
        $readyFile = Join-Path $tempDir 'holder_ready.txt'
        $recoveredFile = Join-Path $tempDir 'waiter_recovered.txt'

        $holderPath = Join-Path $tempDir 'holder.ps1'
        $recoverPath = Join-Path $tempDir 'recover.ps1'

        Set-Content -LiteralPath $holderPath -Encoding UTF8 -Value @"
Set-Content -LiteralPath '$readyFile' -Value `$PID -Encoding UTF8
Start-Sleep -Seconds 30
"@
        Set-Content -LiteralPath $recoverPath -Encoding UTF8 -Value @"
Set-Content -LiteralPath '$recoveredFile' -Value ([DateTimeOffset]::UtcNow.ToUnixTimeMilliseconds()) -Encoding UTF8
exit 0
"@

        $qHolder  = '"' + $holderPath + '"'
        $qRecover = '"' + $recoverPath + '"'

        $pHolder = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $crashMutex, '-TimeoutMinutes', '1',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qHolder
        )
        $null = $pHolder.Handle

        # Wait until holder has actually acquired the mutex and entered its payload
        $waitReady = [System.Diagnostics.Stopwatch]::StartNew()
        while (-not (Test-Path -LiteralPath $readyFile) -and $waitReady.ElapsedMilliseconds -lt 10000) {
            Start-Sleep -Milliseconds 50
        }
        if (-not (Test-Path -LiteralPath $readyFile)) {
            if (-not $pHolder.HasExited) { $pHolder.Kill() }
            throw 'Holder process failed to signal mutex acquisition within 10s.'
        }

        # Start waiter while holder owns the mutex
        $pWaiter = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
            '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
            '-MutexName', $crashMutex, '-TimeoutMinutes', '1',
            '--', $qPsExe, '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qRecover
        )
        $null = $pWaiter.Handle
        Start-Sleep -Milliseconds 250

        # Hard-kill the holder wrapper (and its child sleep script if still alive)
        $killSw = [System.Diagnostics.Stopwatch]::StartNew()
        $childPidText = (Get-Content -LiteralPath $readyFile -Raw).Trim()
        if (-not $pHolder.HasExited) { $pHolder.Kill() }
        if ($childPidText -match '^\d+$') {
            Stop-Process -Id ([int]$childPidText) -Force -ErrorAction SilentlyContinue
        }
        $pHolder.WaitForExit()

        # Waiter must recover immediately via OS-released AbandonedMutexException
        $recoveredInTime = $pWaiter.WaitForExit(10000)
        $killSw.Stop()
        if (-not $recoveredInTime) {
            $pWaiter.Kill()
            throw 'Waiter remained stuck after holder was killed!'
        }
        if ($pWaiter.ExitCode -ne 0 -or -not (Test-Path -LiteralPath $recoveredFile)) {
            throw "Waiter failed after holder kill (exit=$($pWaiter.ExitCode), recoveredFile=$(Test-Path -LiteralPath $recoveredFile))."
        }

        Write-BuildLockLog ("Self-test 2/3 PASS: Hard-killed holder released OS mutex cleanly; waiter recovered in {0}ms (exit=0)." -f $killSw.ElapsedMilliseconds)

        # ----------------------------------------------------------------------
        # Test 3: -NoLock / TOUR_NO_BUILD_LOCK=1 bypass while mutex is held
        # ----------------------------------------------------------------------
        $bypassMutex = "Global\UnrealTourBuildLock_BypassTest_$PID"
        Write-BuildLockLog "Self-test 3/3: TOUR_NO_BUILD_LOCK=1 bypass verification..."
        $held = Open-BuildMutex -Name $bypassMutex
        $heldAcquired = $false
        try {
            $heldAcquired = $held.WaitOne(0)
            if (-not $heldAcquired) { throw 'Could not acquire bypass test mutex.' }

            $prevBypass = $env:TOUR_NO_BUILD_LOCK
            $env:TOUR_NO_BUILD_LOCK = '1'
            try {
                $bypassSw = [System.Diagnostics.Stopwatch]::StartNew()
                $pBypass = Start-Process -FilePath $psExe -PassThru -NoNewWindow -ArgumentList @(
                    '-NoProfile', '-ExecutionPolicy', 'Bypass', '-File', $qScript,
                    '-MutexName', $bypassMutex, '-TimeoutMinutes', '1',
                    '--', $qPsExe, '-NoProfile', '-Command', 'exit 0'
                )
                $null = $pBypass.Handle
                $done = $pBypass.WaitForExit(5000)
                $bypassSw.Stop()
                if (-not $done -or $pBypass.ExitCode -ne 0) {
                    if (-not $done) { $pBypass.Kill() }
                    throw "Bypass process failed or blocked while TOUR_NO_BUILD_LOCK=1 (done=$done, exit=$($pBypass.ExitCode))."
                }
                Write-BuildLockLog ("Self-test 3/3 PASS: TOUR_NO_BUILD_LOCK=1 bypassed held mutex cleanly in {0}ms." -f $bypassSw.ElapsedMilliseconds)
            } finally {
                if ($null -eq $prevBypass) { Remove-Item Env:TOUR_NO_BUILD_LOCK -ErrorAction SilentlyContinue }
                else { $env:TOUR_NO_BUILD_LOCK = $prevBypass }
            }
        } finally {
            if ($heldAcquired) { $held.ReleaseMutex() }
            $held.Dispose()
        }

        Write-BuildLockLog 'ALL SELF-TESTS PASSED (3/3).'
        return 0
    } finally {
        Remove-Item -LiteralPath $tempDir -Recurse -Force -ErrorAction SilentlyContinue
    }
}

if ($SelfTest) {
    $code = Invoke-BuildLockSelfTest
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
    Write-BuildLockLog "Usage: WithBuildLock.ps1 [-MutexName <name>] [-TimeoutMinutes <int>] [-Priority <BelowNormal|Normal|Idle|AboveNormal|High>] [-NoLock] (-- <exe> [args...] | -Command <exe> [-Arguments <args[]>] | -ScriptBlock { ... } | -SelfTest)" 'ERROR'
    exit 2
}

# Apply requested CPU priority to this wrapper so all child build processes inherit it.
$targetPriority = Resolve-PriorityClass -Name $Priority
try {
    [System.Diagnostics.Process]::GetCurrentProcess().PriorityClass = $targetPriority
} catch {
    Write-BuildLockLog "Could not set process priority to '$targetPriority': $($_.Exception.Message)" 'WARN'
}

$mutex = $null
$acquired = $false
$exitCode = 1

try {
    if (-not $NoLock) {
        $mutex = Open-BuildMutex -Name $MutexName
        $timeoutMs = $TimeoutMinutes * 60 * 1000
        $waitStart = [System.Diagnostics.Stopwatch]::StartNew()

        # Non-blocking probe first so uncontended builds stay quiet and contended builds print one clear status line.
        try {
            $acquired = $mutex.WaitOne(0)
        } catch [System.Threading.AbandonedMutexException] {
            $acquired = $true
            Write-BuildLockLog "Recovered abandoned build lock '$MutexName' (previous holder exited abnormally)." 'WARN'
        }

        if (-not $acquired) {
            Write-Host 'Waiting for UnrealTour build lock...'
            try {
                $acquired = $mutex.WaitOne($timeoutMs)
            } catch [System.Threading.AbandonedMutexException] {
                $acquired = $true
                Write-BuildLockLog "Recovered abandoned build lock '$MutexName' (previous holder exited abnormally)." 'WARN'
            }
        }

        $waitStart.Stop()
        if (-not $acquired) {
            Write-BuildLockLog "Timed out after ${TimeoutMinutes}m waiting for build lock '$MutexName'." 'ERROR'
            exit 124
        }
    }

    # Keep ErrorActionPreference='Continue' during child execution so native stderr output
    # never triggers premature PowerShell 5.1 termination when stderr is redirected.
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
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
        $ErrorActionPreference = $prevEap
    }
} finally {
    if ($acquired -and $null -ne $mutex) {
        try {
            $mutex.ReleaseMutex()
        } catch {
            Write-BuildLockLog "Failed to release build lock '$MutexName': $($_.Exception.Message)" 'WARN'
        }
    }
    if ($null -ne $mutex) {
        $mutex.Dispose()
    }
}

exit $exitCode
