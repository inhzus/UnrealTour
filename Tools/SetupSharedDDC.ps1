<#
.SYNOPSIS
    Configure and inspect the machine-local shared UE 5.9 DerivedDataCache (DDC)
    for multi-worktree UnrealTour development.

.DESCRIPTION
    Creates the machine-local content-addressed DDC directory (default:
    %LOCALAPPDATA%\UnrealTour\SharedDDC) and configures the UE-SharedDataCachePath
    environment variable so all UnrealTour git worktrees share compiled shaders,
    textures, and Nanite derived data while keeping Intermediate/ strictly isolated
    per worktree.

    Works together with the UnrealTourShared store defined in
    Config/DefaultEngine.ini (ZenLocal -> UnrealTourShared -> ZenShared -> Cloud).

.EXAMPLE
    .\Tools\SetupSharedDDC.ps1

.EXAMPLE
    .\Tools\SetupSharedDDC.ps1 -Status

.EXAMPLE
    .\Tools\SetupSharedDDC.ps1 -Path "D:\UnrealCache\UnrealTourSharedDDC" -DryRun
#>
[CmdletBinding()]
param(
    [string]$Path = $(if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealTour\SharedDDC' } else { Join-Path ([System.IO.Path]::GetTempPath()) 'UnrealTour\SharedDDC' }),
    [switch]$NoPersistUserEnv,
    [switch]$Status,
    [switch]$DryRun
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoRoot = Split-Path -Parent $PSScriptRoot
$DefaultEngineIni = Join-Path $RepoRoot 'Config\DefaultEngine.ini'
$ZenDataDir = if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealEngine\Common\Zen\Data' } else { '' }
$DefaultFallbackDir = if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealEngine\Common\UnrealTour\SharedDDC' } else { '' }

function Get-DirSummary {
    param([string]$DirPath)
    if ([string]::IsNullOrWhiteSpace($DirPath) -or -not (Test-Path -LiteralPath $DirPath)) {
        return 'not created yet'
    }
    try {
        $files = @(Get-ChildItem -LiteralPath $DirPath -Recurse -File -ErrorAction SilentlyContinue)
        $bytes = ($files | Measure-Object -Property Length -Sum).Sum
        if ($null -eq $bytes) { $bytes = 0 }
        $mb = [math]::Round($bytes / 1MB, 1)
        return ("exists ({0} files, {1:N1} MB)" -f $files.Count, $mb)
    } catch {
        return 'exists (size unavailable)'
    }
}

$resolvedPath = [System.IO.Path]::GetFullPath($Path)
$procEnv = [Environment]::GetEnvironmentVariable('UE-SharedDataCachePath', 'Process')
$userEnv = [Environment]::GetEnvironmentVariable('UE-SharedDataCachePath', 'User')
$localEnv = [Environment]::GetEnvironmentVariable('UE-LocalDataCachePath', 'Process')
$iniConfigured = (Test-Path -LiteralPath $DefaultEngineIni) -and (Select-String -LiteralPath $DefaultEngineIni -SimpleMatch 'UnrealTourShared=' -Quiet)

if ($Status) {
    Write-Host '=== UnrealTour Shared UE 5.9 DDC Status ==='
    Write-Host "Repo DefaultEngine.ini   : $(if ($iniConfigured) { 'OK (UnrealTourShared graph configured)' } else { 'MISSING UnrealTourShared entry' })"
    Write-Host "Target SharedDDC Path    : $resolvedPath ($(Get-DirSummary $resolvedPath))"
    Write-Host "Process UE-SharedDataCachePath : $(if ($procEnv) { $procEnv } else { '<unset>' })"
    Write-Host "User    UE-SharedDataCachePath : $(if ($userEnv) { $userEnv } else { '<unset>' })"
    Write-Host "Process UE-LocalDataCachePath  : $(if ($localEnv) { $localEnv } else { '<unset - ZenLocal default>' })"
    if ($ZenDataDir) {
        Write-Host "UE 5.9 ZenLocal Data     : $ZenDataDir ($(Get-DirSummary $ZenDataDir))"
    }
    if ($DefaultFallbackDir -and $DefaultFallbackDir -ne $resolvedPath) {
        Write-Host "INI Default Fallback Dir : $DefaultFallbackDir ($(Get-DirSummary $DefaultFallbackDir))"
    }
    Write-Host 'Isolation Guarantee      : Intermediate/ and Binaries/ remain strictly per-worktree (never shared).'
    exit 0
}

if (-not $iniConfigured) {
    Write-Warning "Config/DefaultEngine.ini at '$DefaultEngineIni' does not contain UnrealTourShared. Pull latest main or check Config/DefaultEngine.ini."
}

if ($DryRun) {
    Write-Host "[SetupSharedDDC][DryRun] Would ensure directory: $resolvedPath"
    Write-Host "[SetupSharedDDC][DryRun] Would set Process env UE-SharedDataCachePath=$resolvedPath"
    if (-not $NoPersistUserEnv) {
        Write-Host "[SetupSharedDDC][DryRun] Would persist User env UE-SharedDataCachePath=$resolvedPath"
    }
    Write-Host "[SetupSharedDDC][DryRun] Intermediate/ remains strictly per-worktree."
    exit 0
}

if (-not (Test-Path -LiteralPath $resolvedPath)) {
    New-Item -ItemType Directory -Force -Path $resolvedPath | Out-Null
    Write-Host "[SetupSharedDDC] Created shared DDC folder: $resolvedPath"
} else {
    Write-Host "[SetupSharedDDC] Using existing shared DDC folder: $resolvedPath ($(Get-DirSummary $resolvedPath))"
}

[Environment]::SetEnvironmentVariable('UE-SharedDataCachePath', $resolvedPath, 'Process')
Write-Host "[SetupSharedDDC] Set Process UE-SharedDataCachePath=$resolvedPath"

if (-not $NoPersistUserEnv) {
    [Environment]::SetEnvironmentVariable('UE-SharedDataCachePath', $resolvedPath, 'User')
    Write-Host "[SetupSharedDDC] Persisted User UE-SharedDataCachePath=$resolvedPath (applies automatically to new shells/worktrees)."
} else {
    Write-Host "[SetupSharedDDC] Skipped persisting User env (-NoPersistUserEnv)."
}

Write-Host "[SetupSharedDDC] Ready. Content-addressed DDC is shared across worktrees; Intermediate/ remains strictly per-worktree."
exit 0
