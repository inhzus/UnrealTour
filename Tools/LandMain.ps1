<#
.SYNOPSIS
    One-Click Canonical Main Landing Pipeline for UnrealTour.

.DESCRIPTION
    Safely lands a verified feature worktree branch onto canonical
    C:\Users\suun\code\UnrealTour (main) with strict serialization, conflict
    safety, worktree validation, canonical Build + SU7/GT3 Smoke, automatic
    GitHub push, and stale/merged worktree reporting.

    Pipeline stages:
      1. Acquire OS mutex Global\UnrealTourMainMerge + lockfile with PID/timestamp
         and stale-lock guard.
      2. Verify clean working trees on both current worktree and canonical main,
         and verify no live UnrealEditor process is locking canonical DLLs.
      3. Rebase current branch onto canonical main (auto-aborts cleanly on conflict).
      4. Run worktree gate (default Full: Build.cmd + full Check.cmd -ExistingBuild;
         or Fast: Build.cmd + CheckFast.cmd -ExistingBuild).
      5. Fast-forward canonical main (git merge --ff-only), run canonical Build.cmd
         and canonical SU7 + GT3 -TourSmoke checks.
      6. Auto-push canonical main to origin using the Windows OpenSSL + gh credential
         recipe (clears GITHUB_TOKEN/GH_TOKEN; transient push failure logs a clear
         warning without reverting local main).
      7. Report stale/merged zombie worktrees (read-only by default; opt-in
         -PruneMergedWorktrees removes only strictly clean & merged worktrees).
      8. Always release lockfile and OS mutex in finally {}.

.EXAMPLE
    .\Tools\LandMain.ps1 -DryRun

.EXAMPLE
    .\Tools\LandMain.ps1

.EXAMPLE
    .\Tools\LandMain.ps1 -SkipWorktreeBuild -CheckMode Full

.EXAMPLE
    .\Tools\LandMain.ps1 -CheckMode Fast -FastDomain Physics -PruneMergedWorktrees
#>
[CmdletBinding()]
param(
    [string]$CanonicalRepo = 'C:\Users\suun\code\UnrealTour',
    [ValidateSet('Full', 'Fast')]
    [string]$CheckMode = 'Full',
    [ValidateSet('', 'Physics', 'UI', 'Audio', 'Track', 'AI', 'Perf')]
    [string]$FastDomain = '',
    [switch]$SkipWorktreeBuild,
    [switch]$SkipPush,
    [switch]$PruneMergedWorktrees,
    [ValidateRange(5, 3600)]
    [int]$LockTimeoutSeconds = 300,
    [ValidateRange(5, 1440)]
    [int]$StaleLockMinutes = 90,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$MutexName = 'Global\UnrealTourMainMerge'
$LockDir = if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealTour\Locks' } else { Join-Path ([System.IO.Path]::GetTempPath()) 'UnrealTour\Locks' }
$LockFile = Join-Path $LockDir 'main-merge.lock.json'
$UeRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$UeCmd = Join-Path $UeRoot 'Engine\Binaries\Win64\UnrealEditor-Cmd.exe'

function Write-LandLog {
    param([string]$Message, [string]$Level = 'INFO')
    $ts = (Get-Date).ToString('HH:mm:ss')
    switch ($Level) {
        'WARN'  { Write-Warning "[LandMain][$ts] $Message" }
        'ERROR' { Write-Host "[LandMain][$ts][ERROR] $Message" -ForegroundColor Red }
        'DRY'   { Write-Host "[LandMain][$ts][DryRun] $Message" -ForegroundColor Cyan }
        'OK'    { Write-Host "[LandMain][$ts][OK] $Message" -ForegroundColor Green }
        default { Write-Host "[LandMain][$ts] $Message" }
    }
}

function Normalize-PathKey {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return '' }
    try {
        return ([System.IO.Path]::GetFullPath($Path)).TrimEnd('\', '/').ToLowerInvariant()
    } catch {
        return $Path.TrimEnd('\', '/').ToLowerInvariant()
    }
}

function Invoke-GitCapture {
    param(
        [string]$RepoDir,
        [string[]]$GitArgs,
        [switch]$AllowFailure
    )
    $out = & git -C $RepoDir @GitArgs 2>&1
    $rc = $LASTEXITCODE
    if (-not $AllowFailure -and $rc -ne 0) {
        $text = ($out | Out-String).Trim()
        throw "git -C '$RepoDir' $($GitArgs -join ' ') failed (exit=$rc): $text"
    }
    return [pscustomobject]@{
        ExitCode = $rc
        Lines    = @($out | ForEach-Object { [string]$_ })
        Text     = (($out | Out-String).Trim())
    }
}

function Get-RepoUnrealProcesses {
    param([string]$RepoPath)
    $norm = Normalize-PathKey $RepoPath
    $hits = @()
    try {
        $procs = Get-CimInstance -ClassName Win32_Process -Filter "Name = 'UnrealEditor.exe' OR Name = 'UnrealEditor-Cmd.exe'" -ErrorAction Stop
        foreach ($p in $procs) {
            $cmdLine = [string]$p.CommandLine
            if ([string]::IsNullOrWhiteSpace($cmdLine)) { continue }
            $normCmd = $cmdLine.Replace('/', '\').ToLowerInvariant()
            if ($normCmd.Contains($norm)) {
                $hits += [pscustomobject]@{
                    ProcessId   = [int]$p.ProcessId
                    Name        = [string]$p.Name
                    CommandLine = $cmdLine
                    IsFullscreen = ($normCmd -match '(^|\s)-fullscreen(\s|$)')
                }
            }
        }
    } catch {
        Write-LandLog "Unable to enumerate UnrealEditor processes via CIM ($($_.Exception.Message)); continuing." 'WARN'
    }
    return $hits
}

function Invoke-CheckedCommand {
    param(
        [string]$Label,
        [string]$WorkingDirectory,
        [string]$FilePath,
        [string[]]$ArgumentList = @()
    )
    if ($DryRun) {
        $argStr = ($ArgumentList | ForEach-Object { if ($_ -match '\s') { '"' + $_ + '"' } else { $_ } }) -join ' '
        Write-LandLog "[$Label] (cwd=$WorkingDirectory) $FilePath $argStr" 'DRY'
        return
    }
    Write-LandLog "[$Label] Starting..."
    $sw = [System.Diagnostics.Stopwatch]::StartNew()
    Push-Location -LiteralPath $WorkingDirectory
    try {
        $global:LASTEXITCODE = 0
        & $FilePath @ArgumentList
        $rc = if ($null -ne $LASTEXITCODE) { [int]$LASTEXITCODE } else { 0 }
    } finally {
        Pop-Location
    }
    $sw.Stop()
    if ($rc -ne 0) {
        throw "[$Label] Failed with exit code $rc after $([math]::Round($sw.Elapsed.TotalSeconds, 1))s."
    }
    Write-LandLog ("[$Label] Passed in {0:N1}s." -f $sw.Elapsed.TotalSeconds) 'OK'
}

function Invoke-CanonicalSmoke {
    param(
        [string]$RepoDir,
        [string]$CarTag,
        [string]$ExtraCarArg,
        [string]$LogFileName
    )
    $projectFile = Join-Path $RepoDir 'UnrealTour.uproject'
    $logDir = Join-Path $RepoDir 'Saved\Logs'
    $logPath = Join-Path $logDir $LogFileName
    $ueArgs = @($projectFile, '-game', '-nullrhi', '-nosound', '-unattended', '-nosplash', '-nop4', '-stdout', '-TourSmoke')
    if (-not [string]::IsNullOrWhiteSpace($ExtraCarArg)) {
        $ueArgs += $ExtraCarArg
    }
    $ueArgs += @('-UseFixedTimeStep', '-FPS=120', "-abslog=$logPath")

    if ($DryRun) {
        Write-LandLog "[Canonical $CarTag Smoke] `"$UeCmd`" $($ueArgs -join ' ')" 'DRY'
        return
    }

    if (-not (Test-Path -LiteralPath $UeCmd)) {
        throw "UnrealEditor-Cmd.exe not found at '$UeCmd'. Set UE_ROOT and retry."
    }
    if (-not (Test-Path -LiteralPath $logDir)) {
        New-Item -ItemType Directory -Force -Path $logDir | Out-Null
    }
    if (Test-Path -LiteralPath $logPath) {
        Remove-Item -LiteralPath $logPath -Force -ErrorAction SilentlyContinue
    }

    Invoke-CheckedCommand -Label "Canonical $CarTag Smoke" -WorkingDirectory $RepoDir -FilePath $UeCmd -ArgumentList $ueArgs
    if (-not (Test-Path -LiteralPath $logPath)) {
        throw "[Canonical $CarTag Smoke] Expected log not produced: $logPath"
    }
    $passMatch = Select-String -LiteralPath $logPath -SimpleMatch 'TOUR SMOKE PASS' -Quiet
    if (-not $passMatch) {
        throw "[Canonical $CarTag Smoke] 'TOUR SMOKE PASS' not found in $logPath"
    }
    Write-LandLog "[Canonical $CarTag Smoke] Verified TOUR SMOKE PASS." 'OK'
}

function Invoke-SafeCanonicalPush {
    param([string]$RepoDir)
    $pushArgs = @(
        '-C', $RepoDir,
        '-c', 'http.sslBackend=openssl',
        '-c', 'credential.helper=',
        '-c', 'credential.helper=!gh auth git-credential',
        'push', 'origin', 'main'
    )

    if ($SkipPush) {
        Write-LandLog "Skipping git push origin main (-SkipPush)." 'WARN'
        return $true
    }
    if ($DryRun) {
        Write-LandLog "[Push] (clear GITHUB_TOKEN & GH_TOKEN) git $($pushArgs -join ' ')" 'DRY'
        return $true
    }

    Write-LandLog "[Push] Pushing canonical main to origin (OpenSSL + gh credential helper)..."
    $savedGitHubToken = $env:GITHUB_TOKEN
    $savedGhToken = $env:GH_TOKEN
    try {
        Remove-Item Env:GITHUB_TOKEN -ErrorAction SilentlyContinue
        Remove-Item Env:GH_TOKEN -ErrorAction SilentlyContinue
        $out = & git @pushArgs 2>&1
        $rc = $LASTEXITCODE
        $outText = ($out | Out-String).Trim()
        if ($rc -ne 0) {
            Write-LandLog "Transient git push origin main failed (exit=$rc). Local canonical main was NOT reverted. Retry manually with:" 'WARN'
            Write-LandLog "  Remove-Item Env:GITHUB_TOKEN,Env:GH_TOKEN -ErrorAction SilentlyContinue; git -C `"$RepoDir`" -c http.sslBackend=openssl -c credential.helper= -c `"credential.helper=!gh auth git-credential`" push origin main" 'WARN'
            if ($outText) { Write-LandLog "Push output: $outText" 'WARN' }
            return $false
        }
        if ($outText) { Write-LandLog $outText }
        Write-LandLog "[Push] Pushed origin/main cleanly." 'OK'
        return $true
    } finally {
        if ($null -ne $savedGitHubToken) { $env:GITHUB_TOKEN = $savedGitHubToken }
        if ($null -ne $savedGhToken) { $env:GH_TOKEN = $savedGhToken }
    }
}

function Get-ParsedWorktrees {
    param([string]$RepoDir)
    $res = Invoke-GitCapture -RepoDir $RepoDir -GitArgs @('worktree', 'list', '--porcelain')
    $items = @()
    $cur = $null
    foreach ($line in $res.Lines) {
        if ([string]::IsNullOrWhiteSpace($line)) {
            if ($null -ne $cur) { $items += [pscustomobject]$cur; $cur = $null }
            continue
        }
        if ($line.StartsWith('worktree ')) {
            if ($null -ne $cur) { $items += [pscustomobject]$cur }
            $cur = [ordered]@{
                Path     = $line.Substring(9).Trim()
                Head     = ''
                Branch   = ''
                Detached = $false
                Bare     = $false
                Locked   = $false
                Prunable = $false
            }
        } elseif ($null -ne $cur) {
            if ($line.StartsWith('HEAD ')) { $cur.Head = $line.Substring(5).Trim() }
            elseif ($line.StartsWith('branch ')) { $cur.Branch = $line.Substring(7).Trim().Replace('refs/heads/', '') }
            elseif ($line -eq 'detached') { $cur.Detached = $true }
            elseif ($line -eq 'bare') { $cur.Bare = $true }
            elseif ($line.StartsWith('locked')) { $cur.Locked = $true }
            elseif ($line.StartsWith('prunable')) { $cur.Prunable = $true }
        }
    }
    if ($null -ne $cur) { $items += [pscustomobject]$cur }
    return $items
}

function Invoke-WorktreeAudit {
    param(
        [string]$CanonicalDir,
        [string]$CurrentDir
    )
    $normCanonical = Normalize-PathKey $CanonicalDir
    $normCurrent = Normalize-PathKey $CurrentDir
    $worktrees = Get-ParsedWorktrees -RepoDir $CanonicalDir
    $staleOrMerged = @()

    foreach ($wt in $worktrees) {
        $normWt = Normalize-PathKey $wt.Path
        if ($normWt -eq $normCanonical -or $normWt -eq $normCurrent) { continue }

        $exists = Test-Path -LiteralPath $wt.Path
        if (-not $exists -or $wt.Prunable) {
            $staleOrMerged += [pscustomobject]@{
                Path       = $wt.Path
                Branch     = if ($wt.Branch) { $wt.Branch } else { '(detached)' }
                Status     = 'MISSING/PRUNABLE'
                SafeRemove = $true
            }
            continue
        }

        $isMerged = $false
        if ($wt.Head) {
            $anc = Invoke-GitCapture -RepoDir $CanonicalDir -GitArgs @('merge-base', '--is-ancestor', $wt.Head, 'main') -AllowFailure
            $isMerged = ($anc.ExitCode -eq 0)
        }
        if (-not $isMerged) { continue }

        $st = Invoke-GitCapture -RepoDir $wt.Path -GitArgs @('status', '--porcelain') -AllowFailure
        $isClean = ($st.ExitCode -eq 0 -and [string]::IsNullOrWhiteSpace($st.Text))
        $liveUe = @(Get-RepoUnrealProcesses -RepoPath $wt.Path)
        $hasLiveUe = ($liveUe.Count -gt 0)
        $safe = ($isClean -and (-not $wt.Locked) -and (-not $hasLiveUe))

        $statusLabel = if ($wt.Locked) {
            'MERGED (LOCKED)'
        } elseif ($hasLiveUe) {
            'MERGED (ACTIVE UE)'
        } elseif (-not $isClean) {
            'MERGED (DIRTY)'
        } else {
            'MERGED & CLEAN'
        }

        $staleOrMerged += [pscustomobject]@{
            Path       = $wt.Path
            Branch     = if ($wt.Branch) { $wt.Branch } else { '(detached)' }
            Status     = $statusLabel
            SafeRemove = $safe
        }
    }

    if ($staleOrMerged.Count -eq 0) {
        Write-LandLog "[WorktreeAudit] No stale or merged zombie worktrees found."
        return
    }

    Write-LandLog "[WorktreeAudit] Found $($staleOrMerged.Count) stale/merged worktree(s):" 'WARN'
    foreach ($entry in $staleOrMerged) {
        Write-LandLog ("  - {0} [{1}] -> {2}" -f $entry.Path, $entry.Branch, $entry.Status)
    }

    if (-not $PruneMergedWorktrees) {
        Write-LandLog "[WorktreeAudit] Read-only summary (pass -PruneMergedWorktrees to remove strictly clean & merged worktrees)."
        return
    }

    $hasMissing = @($staleOrMerged | Where-Object { $_.Status -eq 'MISSING/PRUNABLE' }).Count -gt 0
    if ($hasMissing) {
        if ($DryRun) {
            Write-LandLog "[WorktreeAudit] git -C `"$CanonicalDir`" worktree prune" 'DRY'
        } else {
            Invoke-GitCapture -RepoDir $CanonicalDir -GitArgs @('worktree', 'prune') | Out-Null
            Write-LandLog "[WorktreeAudit] Pruned missing worktree metadata." 'OK'
        }
    }

    foreach ($entry in $staleOrMerged) {
        if ($entry.Status -eq 'MISSING/PRUNABLE') { continue }
        if (-not $entry.SafeRemove) {
            Write-LandLog "[WorktreeAudit] Keeping $($entry.Path) ($($entry.Status) - never removes dirty/locked/active worktrees)."
            continue
        }
        if ($DryRun) {
            Write-LandLog "[WorktreeAudit] git -C `"$CanonicalDir`" worktree remove `"$($entry.Path)`"" 'DRY'
        } else {
            $rm = Invoke-GitCapture -RepoDir $CanonicalDir -GitArgs @('worktree', 'remove', $entry.Path) -AllowFailure
            if ($rm.ExitCode -eq 0) {
                Write-LandLog "[WorktreeAudit] Removed merged clean worktree: $($entry.Path)" 'OK'
            } else {
                Write-LandLog "[WorktreeAudit] Could not remove $($entry.Path): $($rm.Text)" 'WARN'
            }
        }
    }
}

# ============================================================================
# Main execution wrapped in OS Mutex + Lockfile finally {} guard
# ============================================================================
$mutex = $null
$mutexAcquired = $false
$lockFileOwned = $false

try {
    # Stage 1: Acquire OS mutex + lockfile with stale-lock guard
    $mutex = [System.Threading.Mutex]::new($false, $MutexName)
    Write-LandLog "Acquiring canonical main merge lock ($MutexName, timeout=${LockTimeoutSeconds}s)..."
    try {
        $mutexAcquired = $mutex.WaitOne($LockTimeoutSeconds * 1000)
    } catch [System.Threading.AbandonedMutexException] {
        $mutexAcquired = $true
        Write-LandLog "Reclaimed abandoned OS mutex '$MutexName' (previous holder exited abnormally)." 'WARN'
    }

    if (-not $mutexAcquired) {
        if (Test-Path -LiteralPath $LockFile) {
            $holderInfo = Get-Content -LiteralPath $LockFile -Raw -ErrorAction SilentlyContinue
            Write-LandLog "Lock currently held by: $holderInfo" 'WARN'
        }
        throw "Timed out after ${LockTimeoutSeconds}s waiting for $MutexName."
    }

    New-Item -ItemType Directory -Force -Path $LockDir | Out-Null
    if (Test-Path -LiteralPath $LockFile) {
        $staleReason = 'unparseable lockfile'
        try {
            $existing = Get-Content -LiteralPath $LockFile -Raw -Encoding UTF8 | ConvertFrom-Json
            $existingPid = [int]$existing.pid
            $startedUtc = [DateTime]::Parse([string]$existing.startedAtUtc).ToUniversalTime()
            $ageMin = ([DateTime]::UtcNow - $startedUtc).TotalMinutes
            $alive = $null -ne (Get-Process -Id $existingPid -ErrorAction SilentlyContinue)
            if ($alive -and $ageMin -lt $StaleLockMinutes) {
                # Mutex was acquired, so this indicates PID reuse or orphaned file from another context.
                $staleReason = "orphaned lockfile while OS mutex was free (PID=$existingPid, age=$([math]::Round($ageMin, 1))m)"
            } elseif (-not $alive) {
                $staleReason = "dead PID=$existingPid (branch=$($existing.branch), age=$([math]::Round($ageMin, 1))m)"
            } else {
                $staleReason = "exceeded stale threshold ${StaleLockMinutes}m (PID=$existingPid, age=$([math]::Round($ageMin, 1))m)"
            }
        } catch {
            # Keep default staleReason
        }
        Write-LandLog "Reclaiming stale lockfile '$LockFile' ($staleReason)." 'WARN'
        Remove-Item -LiteralPath $LockFile -Force -ErrorAction SilentlyContinue
    }

    # Resolve current worktree & canonical repo
    $worktreeRoot = (Invoke-GitCapture -RepoDir (Get-Location).Path -GitArgs @('rev-parse', '--show-toplevel')).Text
    $currentBranch = (Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('symbolic-ref', '--short', 'HEAD') -AllowFailure).Text
    if ([string]::IsNullOrWhiteSpace($currentBranch)) {
        throw "Current worktree '$worktreeRoot' is in detached HEAD state. Check out a feature branch first."
    }

    $lockPayload = [ordered]@{
        pid          = $PID
        host         = $env:COMPUTERNAME
        user         = $env:USERNAME
        branch       = $currentBranch
        worktree     = $worktreeRoot
        dryRun       = [bool]$DryRun
        startedAtUtc = [DateTime]::UtcNow.ToString('o')
    }
    Set-Content -LiteralPath $LockFile -Value ($lockPayload | ConvertTo-Json -Depth 4) -Encoding UTF8
    $lockFileOwned = $true
    Write-LandLog "Lock acquired (PID=$PID, branch=$currentBranch, dryRun=$([bool]$DryRun))." 'OK'

    # Stage 2: Pre-flight validation on current worktree & canonical repo
    if (-not (Test-Path -LiteralPath $CanonicalRepo)) {
        throw "Canonical repository not found at '$CanonicalRepo'."
    }
    $normWorktree = Normalize-PathKey $worktreeRoot
    $normCanonical = Normalize-PathKey $CanonicalRepo
    if ($normWorktree -eq $normCanonical) {
        throw "LandMain.ps1 must be run from a feature worktree, not directly inside canonical '$CanonicalRepo'."
    }
    if ($currentBranch -eq 'main') {
        throw "Current worktree branch is 'main'. Switch to your feature branch before landing."
    }

    $canonicalBranch = (Invoke-GitCapture -RepoDir $CanonicalRepo -GitArgs @('symbolic-ref', '--short', 'HEAD') -AllowFailure).Text
    if ($canonicalBranch -ne 'main') {
        throw "Canonical repo '$CanonicalRepo' is on branch '$canonicalBranch' (expected 'main')."
    }

    $preflightHasWarnings = $false
    $wtStatus = (Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('status', '--porcelain')).Text
    if (-not [string]::IsNullOrWhiteSpace($wtStatus)) {
        if ($DryRun) {
            $preflightHasWarnings = $true
            Write-LandLog "Current worktree '$worktreeRoot' has uncommitted changes (live run would abort here)." 'WARN'
        } else {
            throw "Current worktree '$worktreeRoot' is dirty. Commit or stash changes before landing.`n$wtStatus"
        }
    }

    $canonStatus = (Invoke-GitCapture -RepoDir $CanonicalRepo -GitArgs @('status', '--porcelain')).Text
    if (-not [string]::IsNullOrWhiteSpace($canonStatus)) {
        if ($DryRun) {
            $preflightHasWarnings = $true
            Write-LandLog "Canonical repo '$CanonicalRepo' has uncommitted changes (live run would abort here)." 'WARN'
        } else {
            throw "Canonical repo '$CanonicalRepo' is dirty. Refusing to touch canonical main.`n$canonStatus"
        }
    }

    # Check live UnrealEditor processes locking canonical DLLs
    $liveCanonicalUe = @(Get-RepoUnrealProcesses -RepoPath $CanonicalRepo)
    if ($liveCanonicalUe.Count -gt 0) {
        foreach ($proc in $liveCanonicalUe) {
            $tag = if ($proc.IsFullscreen) { 'fullscreen game' } else { $proc.Name }
            Write-LandLog "Live $tag (PID=$($proc.ProcessId)) is running against canonical '$CanonicalRepo' and may lock DLLs." 'WARN'
        }
        if ($DryRun) {
            Write-LandLog "Live UnrealEditor detected in canonical repo (live run would abort cleanly without killing the window)." 'DRY'
        } else {
            throw "Aborting cleanly because live UnrealEditor process(es) are using canonical '$CanonicalRepo'. Close the game/editor window and retry."
        }
    } elseif (-not $preflightHasWarnings) {
        Write-LandLog "Pre-flight clean: worktree & canonical clean, canonical on main, no live canonical UnrealEditor." 'OK'
    } else {
        Write-LandLog "Pre-flight check finished with DryRun warnings above; canonical on main, no live canonical UnrealEditor." 'WARN'
    }

    # Stage 3: Rebase current branch onto canonical main
    $mainSha = (Invoke-GitCapture -RepoDir $CanonicalRepo -GitArgs @('rev-parse', 'main')).Text
    $headSha = (Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rev-parse', 'HEAD')).Text
    $countsText = (Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rev-list', '--left-right', '--count', "$mainSha...$headSha")).Text
    $countParts = $countsText -split '\s+'
    $behindMain = [int]$countParts[0]
    $aheadMain = [int]$countParts[1]
    Write-LandLog ("Branch '{0}' ({1}) vs canonical main ({2}): ahead={3}, behind={4}" -f $currentBranch, $headSha.Substring(0, 7), $mainSha.Substring(0, 7), $aheadMain, $behindMain)

    if ($aheadMain -eq 0 -and $behindMain -eq 0) {
        Write-LandLog "Branch '$currentBranch' is already identical to canonical main ($($mainSha.Substring(0, 7))). Nothing to land."
        Invoke-WorktreeAudit -CanonicalDir $CanonicalRepo -CurrentDir $worktreeRoot
        exit 0
    }

    if ($behindMain -gt 0) {
        if ($DryRun) {
            Write-LandLog "[Rebase] git -C `"$worktreeRoot`" rebase $mainSha (auto-aborts on conflict)" 'DRY'
        } else {
            Write-LandLog "[Rebase] Rebasing '$currentBranch' onto canonical main ($($mainSha.Substring(0, 7)))..."
            $rb = Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rebase', $mainSha) -AllowFailure
            if ($rb.ExitCode -ne 0) {
                Write-LandLog "[Rebase] Conflict detected! Automatically running 'git rebase --abort'..." 'ERROR'
                Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rebase', '--abort') -AllowFailure | Out-Null
                throw "Rebase onto main ($($mainSha.Substring(0, 7))) failed with conflicts and was cleanly aborted:`n$($rb.Text)"
            }
            $headSha = (Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rev-parse', 'HEAD')).Text
            Write-LandLog "[Rebase] Cleanly rebased onto main. New HEAD=$($headSha.Substring(0, 7))." 'OK'
        }
    } else {
        Write-LandLog "[Rebase] Already linear descendant of canonical main."
    }

    # Re-check ahead count after rebase (in case commits were already upstream)
    if (-not $DryRun) {
        $postAhead = [int](Invoke-GitCapture -RepoDir $worktreeRoot -GitArgs @('rev-list', '--count', "$mainSha..$headSha")).Text
        if ($postAhead -eq 0) {
            Write-LandLog "After rebase, 0 new commits remain ahead of canonical main. Nothing to merge."
            Invoke-WorktreeAudit -CanonicalDir $CanonicalRepo -CurrentDir $worktreeRoot
            exit 0
        }
    }

    # Stage 4: Worktree Gate (before touching canonical main!)
    if (-not $SkipWorktreeBuild) {
        Invoke-CheckedCommand -Label 'Worktree Build' -WorkingDirectory $worktreeRoot -FilePath 'cmd.exe' -ArgumentList @('/c', 'Build.cmd')
    } else {
        Write-LandLog "[Worktree Build] Skipped (-SkipWorktreeBuild)."
    }

    if ($CheckMode -eq 'Full') {
        Invoke-CheckedCommand -Label 'Worktree Full Check.cmd' -WorkingDirectory $worktreeRoot -FilePath 'cmd.exe' -ArgumentList @('/c', 'Check.cmd', '-ExistingBuild')
    } else {
        $fastArgs = @('/c', 'CheckFast.cmd', '-ExistingBuild')
        if (-not [string]::IsNullOrWhiteSpace($FastDomain)) {
            $fastArgs += "-Domain=$FastDomain"
        } else {
            $fastArgs += '-FullAuto'
        }
        Invoke-CheckedCommand -Label 'Worktree Fast CheckFast.cmd' -WorkingDirectory $worktreeRoot -FilePath 'cmd.exe' -ArgumentList $fastArgs
    }

    # Stage 5: Fast-Forward Canonical main + Canonical Build + SU7 & GT3 Smoke
    if ($DryRun) {
        Write-LandLog "[Canonical Merge] git -C `"$CanonicalRepo`" merge --ff-only $headSha" 'DRY'
    } else {
        Write-LandLog "[Canonical Merge] Fast-forwarding canonical main to $($headSha.Substring(0, 7))..."
        Invoke-GitCapture -RepoDir $CanonicalRepo -GitArgs @('merge', '--ff-only', $headSha) | Out-Null
        Write-LandLog "[Canonical Merge] Canonical main is now at $($headSha.Substring(0, 7))." 'OK'
    }

    Invoke-CheckedCommand -Label 'Canonical Build (DLSS active)' -WorkingDirectory $CanonicalRepo -FilePath 'cmd.exe' -ArgumentList @('/c', 'Build.cmd')
    Invoke-CanonicalSmoke -RepoDir $CanonicalRepo -CarTag 'SU7' -ExtraCarArg '' -LogFileName 'LandMain_Smoke_SU7.log'
    Invoke-CanonicalSmoke -RepoDir $CanonicalRepo -CarTag 'GT3' -ExtraCarArg '-TourCar=GT3' -LogFileName 'LandMain_Smoke_GT3.log'

    # Stage 6: Auto git push origin main before releasing lock
    $pushOk = Invoke-SafeCanonicalPush -RepoDir $CanonicalRepo

    # Stage 7: Zombie / Stale / Merged Worktree Audit
    Invoke-WorktreeAudit -CanonicalDir $CanonicalRepo -CurrentDir $worktreeRoot

    if ($DryRun) {
        Write-LandLog "DRY-RUN COMPLETE: lock tested cleanly, canonical main untouched." 'OK'
    } elseif ($pushOk) {
        Write-LandLog "LAND COMPLETE: '$currentBranch' ($($headSha.Substring(0, 7))) landed on canonical main, verified (Build + SU7/GT3 Smoke), and pushed to origin/main." 'OK'
    } else {
        Write-LandLog "LAND COMPLETE WITH PUSH WARNING: '$currentBranch' ($($headSha.Substring(0, 7))) landed and verified on local canonical main, but origin push failed transiently (see warning above)." 'WARN'
    }
    exit 0
} catch {
    Write-LandLog $_.Exception.Message 'ERROR'
    exit 1
} finally {
    if ($lockFileOwned -and (Test-Path -LiteralPath $LockFile)) {
        try {
            $owner = Get-Content -LiteralPath $LockFile -Raw -Encoding UTF8 | ConvertFrom-Json
            if ([int]$owner.pid -eq $PID) {
                Remove-Item -LiteralPath $LockFile -Force -ErrorAction SilentlyContinue
            }
        } catch {
            Remove-Item -LiteralPath $LockFile -Force -ErrorAction SilentlyContinue
        }
    }
    if ($mutexAcquired -and $null -ne $mutex) {
        try {
            $mutex.ReleaseMutex()
            Write-LandLog "Released canonical main merge lock ($MutexName)."
        } catch {
            Write-LandLog "Failed to release mutex '$MutexName': $($_.Exception.Message)" 'WARN'
        }
    }
    if ($null -ne $mutex) {
        $mutex.Dispose()
    }
}
