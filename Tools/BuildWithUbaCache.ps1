<#
.SYNOPSIS
    Lock-scoped UBA Cache + Fixed NTFS Junction + Engine SharedPCH Hardlink
    wrapper invoked by Build.cmd inside Tools\WithBuildLock.ps1.

.DESCRIPTION
    Executes inside the Global\UnrealTourBuildLock mutex acquired by
    Tools\WithBuildLock.ps1 so that:
      1. Unlicensed XGE is always disabled (-NoXGE + BuildConfiguration.xml).
      2. Persistent local UbaCacheService.exe (127.0.0.1:1349) is ensured on
         demand with zero console popup and bounded disk storage.
      3. For non-canonical feature worktrees (or when TOUR_UBA_JUNCTION=1),
         binds a single fixed NTFS directory junction
         (%LOCALAPPDATA%\UnrealTour\BuildRoot\UnrealTour -> <RepoDir>),
         hardlinks the Engine SharedPCH template (with matching UE/CL/MSVC/DLSS
         key + ActionHistory.bin) so all worktrees get ~100% cross-worktree UBA
         cache hits and save ~2.6 GB + ~70s cold PCH compile each, and ALWAYS
         removes the temporary junction in a guaranteed try/finally block.
      4. Canonical C:\Users\suun\code\UnrealTour defaults to safe native-path
         mode (still disabling XGE and using UBA Cache on 127.0.0.1:1349) so
         Visual Studio PDB source paths and canonical DLSS intermediates stay
         untouched unless TOUR_UBA_JUNCTION=1 is explicitly requested.
      5. Supports one-click fallback via TOUR_NO_UBA_CACHE=1 or -NoUbaCache
         (bypasses UBA Cache + junction + SharedPCH hardlink and runs plain UBA
         Local Executor with -NoXGE -nocache).

    Uses manual $args parsing before '--' so UBT switches such as
    -MaxParallelActions=4, -WaitMutex, -NoHotReloadFromIDE, or -Clean are
    passed verbatim without PowerShell parameter-binding interference.
#>

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

$RepoDir = ''
$UeRoot = if (-not [string]::IsNullOrWhiteSpace($env:UE_ROOT)) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$Target = 'UnrealTourEditor'
$Platform = 'Win64'
$Configuration = 'Development'
$DlssEnabled = $false
$IsCanonical = $false
$LockHeld = $true
$NoUbaCache = ($null -ne $env:TOUR_NO_UBA_CACHE -and $env:TOUR_NO_UBA_CACHE.Trim() -eq '1')
$JunctionOverride = if ($null -ne $env:TOUR_UBA_JUNCTION) { $env:TOUR_UBA_JUNCTION.Trim() } else { '' }
$UbtArgs = @()

$rawArgs = @($args)
$i = 0
while ($i -lt $rawArgs.Count) {
    $tok = $rawArgs[$i]
    if ($tok -is [string] -and ($tok -eq '--' -or $tok -eq '--ubt')) {
        $i++
        if ($i -lt $rawArgs.Count) {
            $UbtArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
        }
        break
    }
    if ($tok -is [string]) {
        switch -Regex ($tok) {
            '^-RepoDir$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-RepoDir requires a value.' }
                $RepoDir = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-UeRoot$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-UeRoot requires a value.' }
                $UeRoot = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-Target$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Target requires a value.' }
                $Target = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-Platform$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Platform requires a value.' }
                $Platform = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-Configuration$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-Configuration requires a value.' }
                $Configuration = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            '^-DlssEnabled$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-DlssEnabled requires 0 or 1.' }
                $DlssEnabled = ([string]$rawArgs[$i + 1] -eq '1'); $i += 2; continue
            }
            '^-IsCanonical$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-IsCanonical requires 0 or 1.' }
                $IsCanonical = ([string]$rawArgs[$i + 1] -eq '1'); $i += 2; continue
            }
            '^-LockHeld$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-LockHeld requires 0 or 1.' }
                $LockHeld = ([string]$rawArgs[$i + 1] -eq '1'); $i += 2; continue
            }
            '^-NoUbaCache$' {
                $NoUbaCache = $true; $i++; continue
            }
            '^-JunctionOverride$' {
                if ($i + 1 -ge $rawArgs.Count) { throw '-JunctionOverride requires a value (0|1).' }
                $JunctionOverride = [string]$rawArgs[$i + 1]; $i += 2; continue
            }
            default {
                $UbtArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
                $i = $rawArgs.Count
                break
            }
        }
    } else {
        $UbtArgs = @($rawArgs[$i..($rawArgs.Count - 1)] | ForEach-Object { [string]$_ })
        break
    }
}

if ([string]::IsNullOrWhiteSpace($RepoDir)) {
    $RepoDir = Split-Path -Parent $PSScriptRoot
}
$RepoDir = $RepoDir.TrimEnd('\', '/')
$UeBuildBat = Join-Path $UeRoot 'Engine\Build\BatchFiles\Build.bat'
$EnsureServiceScript = Join-Path $PSScriptRoot 'EnsureUbaCacheService.ps1'

if (-not (Test-Path -LiteralPath $UeBuildBat)) {
    Write-Error "[Build][UbaCache] Unreal Engine Build.bat not found at '$UeBuildBat'."
    exit 1
}

function Ensure-NtfsWin32Type {
    if ('UnrealTourNtfsWin32' -as [type]) { return }
    $code = @'
using System;
using System.Runtime.InteropServices;

public static class UnrealTourNtfsWin32
{
    private const uint GENERIC_READ = 0x80000000;
    private const uint FILE_SHARE_READ = 0x00000001;
    private const uint FILE_SHARE_WRITE = 0x00000002;
    private const uint FILE_SHARE_DELETE = 0x00000004;
    private const uint OPEN_EXISTING = 3;
    private const uint FILE_ATTRIBUTE_NORMAL = 0x80;
    private static readonly IntPtr INVALID_HANDLE_VALUE = new IntPtr(-1);

    [StructLayout(LayoutKind.Sequential)]
    private struct FILETIME
    {
        public uint dwLowDateTime;
        public uint dwHighDateTime;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct BY_HANDLE_FILE_INFORMATION
    {
        public uint FileAttributes;
        public FILETIME CreationTime;
        public FILETIME LastAccessTime;
        public FILETIME LastWriteTime;
        public uint VolumeSerialNumber;
        public uint FileSizeHigh;
        public uint FileSizeLow;
        public uint NumberOfLinks;
        public uint FileIndexHigh;
        public uint FileIndexLow;
    }

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern bool CreateHardLinkW(
        string lpFileName,
        string lpExistingFileName,
        IntPtr lpSecurityAttributes);

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern IntPtr CreateFileW(
        string lpFileName,
        uint dwDesiredAccess,
        uint dwShareMode,
        IntPtr lpSecurityAttributes,
        uint dwCreationDisposition,
        uint dwFlagsAndAttributes,
        IntPtr hTemplateFile);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool GetFileInformationByHandle(
        IntPtr hFile,
        out BY_HANDLE_FILE_INFORMATION lpFileInformation);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool CloseHandle(IntPtr hObject);

    public static int CreateHardLink(string newLinkPath, string existingFilePath)
    {
        if (CreateHardLinkW(newLinkPath, existingFilePath, IntPtr.Zero))
        {
            return 0;
        }
        return Marshal.GetLastWin32Error();
    }

    public static string GetFileIdentity(string path)
    {
        IntPtr h = CreateFileW(
            path,
            GENERIC_READ,
            FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
            IntPtr.Zero,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            IntPtr.Zero);
        if (h == INVALID_HANDLE_VALUE)
        {
            return null;
        }
        try
        {
            BY_HANDLE_FILE_INFORMATION info;
            if (!GetFileInformationByHandle(h, out info))
            {
                return null;
            }
            return string.Format("{0:X8}:{1:X8}:{2:X8}", info.VolumeSerialNumber, info.FileIndexHigh, info.FileIndexLow);
        }
        finally
        {
            CloseHandle(h);
        }
    }

    public static uint GetLinkCount(string path)
    {
        IntPtr h = CreateFileW(
            path,
            GENERIC_READ,
            FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE,
            IntPtr.Zero,
            OPEN_EXISTING,
            FILE_ATTRIBUTE_NORMAL,
            IntPtr.Zero);
        if (h == INVALID_HANDLE_VALUE)
        {
            return 0;
        }
        try
        {
            BY_HANDLE_FILE_INFORMATION info;
            if (!GetFileInformationByHandle(h, out info))
            {
                return 0;
            }
            return info.NumberOfLinks;
        }
        finally
        {
            CloseHandle(h);
        }
    }
}
'@
    Add-Type -TypeDefinition $code -Language CSharp | Out-Null
}

$script:LastUbtExitCode = 1

function Invoke-UbtDirect {
    param(
        [string]$ProjectFile,
        [string[]]$ExtraFlags
    )
    $allArgs = @($Target, $Platform, $Configuration, "-Project=$ProjectFile")
    if ($ExtraFlags.Count -gt 0) {
        $allArgs += $ExtraFlags
    }
    if ($UbtArgs.Count -gt 0) {
        $allArgs += $UbtArgs
    }

    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $global:LASTEXITCODE = 0
        & $UeBuildBat @allArgs
        if ($null -ne $LASTEXITCODE) {
            $script:LastUbtExitCode = [int]$LASTEXITCODE
        } else {
            $script:LastUbtExitCode = 0
        }
    } finally {
        $ErrorActionPreference = $prevEap
    }
}

function Test-IsReparsePoint {
    param([string]$Path)
    if (-not [System.IO.Directory]::Exists($Path)) { return $false }
    try {
        $attrs = [System.IO.File]::GetAttributes($Path)
        return (($attrs -band [System.IO.FileAttributes]::ReparsePoint) -ne 0)
    } catch {
        return $false
    }
}

function Remove-SafeJunction {
    param([string]$Path)
    if ([string]::IsNullOrWhiteSpace($Path)) { return $true }
    if (-not [System.IO.Directory]::Exists($Path)) { return $true }

    if (-not (Test-IsReparsePoint -Path $Path)) {
        Write-Warning "[Build][UbaCache] Refusing to remove '$Path': path exists and is NOT a reparse point/junction."
        return $false
    }

    try {
        [System.IO.Directory]::Delete($Path, $false)
    } catch {
        # Fallback to cmd rmdir (which only unlinks a junction, never deletes target contents).
        $prevEap = $ErrorActionPreference
        $ErrorActionPreference = 'Continue'
        try {
            & cmd.exe /c "rmdir `"$Path`"" 2>$null | Out-Null
        } finally {
            $ErrorActionPreference = $prevEap
        }
    }

    if ([System.IO.Directory]::Exists($Path)) {
        Write-Warning "[Build][UbaCache] Failed to remove temporary junction '$Path'."
        return $false
    }
    return $true
}

function Get-ShortSha256Hex {
    param([string]$Text)
    $sha = [System.Security.Cryptography.SHA256]::Create()
    try {
        $bytes = [System.Text.Encoding]::UTF8.GetBytes($Text)
        $hash = $sha.ComputeHash($bytes)
        return ([System.BitConverter]::ToString($hash).Replace('-', '').ToLowerInvariant()).Substring(0, 8)
    } finally {
        $sha.Dispose()
    }
}

function Get-UeChangelistTag {
    param([string]$EngineRoot)
    $verFile = Join-Path $EngineRoot 'Engine\Build\Build.version'
    if (Test-Path -LiteralPath $verFile) {
        try {
            $v = Get-Content -LiteralPath $verFile -Raw -Encoding UTF8 | ConvertFrom-Json
            return "UE$($v.MajorVersion).$($v.MinorVersion).$($v.PatchVersion)-CL$($v.Changelist)"
        } catch {}
    }
    return 'UE5.9-CLunknown'
}

function Get-MsvcVersionTag {
    $candidates = @()
    $vsBase = 'C:\Program Files\Microsoft Visual Studio\2022'
    if (Test-Path -LiteralPath $vsBase) {
        $msvcDirs = @(Get-ChildItem -Path "$vsBase\*\VC\Tools\MSVC\*" -Directory -ErrorAction SilentlyContinue)
        foreach ($d in $msvcDirs) {
            if ($d.Name -match '^\d+\.\d+\.\d+$') {
                $candidates += $d.Name
            }
        }
    }
    if ($candidates.Count -eq 0) { return 'MSVCunknown' }
    $sorted = @($candidates | Sort-Object { [version]$_ } -Descending)
    return "MSVC$($sorted[0])"
}

function Test-UbtArgsCleanOrRebuild {
    foreach ($a in $UbtArgs) {
        if ($a -match '^-(Clean|Rebuild)$') { return $true }
    }
    return $false
}

function Test-SameVolume {
    param([string]$PathA, [string]$PathB)
    $rootA = [System.IO.Path]::GetPathRoot([System.IO.Path]::GetFullPath($PathA))
    $rootB = [System.IO.Path]::GetPathRoot([System.IO.Path]::GetFullPath($PathB))
    return ($rootA -ieq $rootB)
}

function Test-SharedPchTemplateValid {
    param(
        [string]$TemplateDir,
        [string]$ExpectedJunctionPath,
        [string[]]$InputFiles,
        [string[]]$OutputFiles
    )
    $manifestFile = Join-Path $TemplateDir 'manifest.json'
    if (-not (Test-Path -LiteralPath $manifestFile)) { return $false }
    try {
        $m = Get-Content -LiteralPath $manifestFile -Raw -Encoding UTF8 | ConvertFrom-Json
        if ([string]$m.junctionPath -ine $ExpectedJunctionPath) { return $false }
        $ahSrc = Join-Path $TemplateDir 'ActionHistory.bin'
        if (-not (Test-Path -LiteralPath $ahSrc)) { return $false }
        $edDir = Join-Path $TemplateDir 'UnrealEd'
        foreach ($f in $InputFiles) {
            if (-not (Test-Path -LiteralPath (Join-Path $edDir $f))) { return $false }
        }
        foreach ($f in $OutputFiles) {
            $fp = Join-Path $edDir $f
            if (-not (Test-Path -LiteralPath $fp)) { return $false }
        }
        $pchInfo = Get-Item -LiteralPath (Join-Path $edDir $OutputFiles[0])
        if ($pchInfo.Length -ne [int64]$m.pchLength) { return $false }
        if ($pchInfo.Length -le 0) { return $false }
        return $true
    } catch {
        return $false
    }
}

function Set-FileReadOnly {
    param([string]$Path, [bool]$ReadOnly)
    if (-not (Test-Path -LiteralPath $Path)) { return }
    try {
        $attrs = [System.IO.File]::GetAttributes($Path)
        if ($ReadOnly) {
            if (($attrs -band [System.IO.FileAttributes]::ReadOnly) -eq 0) {
                [System.IO.File]::SetAttributes($Path, ($attrs -bor [System.IO.FileAttributes]::ReadOnly))
            }
        } else {
            if (($attrs -band [System.IO.FileAttributes]::ReadOnly) -ne 0) {
                [System.IO.File]::SetAttributes($Path, ($attrs -band (-bnot [System.IO.FileAttributes]::ReadOnly)))
            }
        }
    } catch {}
}

function Remove-HardlinkedWorktreeFile {
    param([string]$WorktreeFile, [string]$TemplateFile = '')
    if (-not (Test-Path -LiteralPath $WorktreeFile)) { return }
    $wasReadOnly = $false
    try {
        $attrs = [System.IO.File]::GetAttributes($WorktreeFile)
        $wasReadOnly = (($attrs -band [System.IO.FileAttributes]::ReadOnly) -ne 0)
        if ($wasReadOnly) {
            [System.IO.File]::SetAttributes($WorktreeFile, ($attrs -band (-bnot [System.IO.FileAttributes]::ReadOnly)))
        }
        [System.IO.File]::Delete($WorktreeFile)
    } finally {
        # Because NTFS ReadOnly lives on the inode, re-protect the template
        # immediately after unlinking the worktree entry (under build lock).
        if ($wasReadOnly -and -not [string]::IsNullOrWhiteSpace($TemplateFile) -and (Test-Path -LiteralPath $TemplateFile)) {
            Set-FileReadOnly -Path $TemplateFile -ReadOnly $true
        }
    }
}

function Unlink-SharedPchIfLinked {
    param([string]$WorktreeRoot, [string[]]$OutputFiles, [string]$TemplateRoot = '')
    $wtEdDir = Join-Path $WorktreeRoot 'Intermediate\Build\Win64\x64\UnrealTourEditor\Development\UnrealEd'
    if (-not (Test-Path -LiteralPath $wtEdDir)) { return }
    Ensure-NtfsWin32Type
    $unlinkedAny = $false
    foreach ($f in $OutputFiles) {
        $wtFile = Join-Path $wtEdDir $f
        if (-not (Test-Path -LiteralPath $wtFile)) { continue }
        $links = [UnrealTourNtfsWin32]::GetLinkCount($wtFile)
        if ($links -gt 1) {
            $wtId = [UnrealTourNtfsWin32]::GetFileIdentity($wtFile)
            $matchingTpl = ''
            if (-not [string]::IsNullOrWhiteSpace($TemplateRoot) -and (Test-Path -LiteralPath $TemplateRoot)) {
                $tplCandidates = @(Get-ChildItem -LiteralPath $TemplateRoot -Directory -ErrorAction SilentlyContinue)
                foreach ($td in $tplCandidates) {
                    $cand = Join-Path $td.FullName "UnrealEd\$f"
                    if ((Test-Path -LiteralPath $cand) -and ([UnrealTourNtfsWin32]::GetFileIdentity($cand) -eq $wtId)) {
                        $matchingTpl = $cand
                        break
                    }
                }
            }
            Remove-HardlinkedWorktreeFile -WorktreeFile $wtFile -TemplateFile $matchingTpl
            $unlinkedAny = $true
        }
    }
    if ($unlinkedAny) {
        Write-Host '[Build][UbaCache] Unlinked worktree SharedPCH hardlinks before non-junction build (shared template preserved).'
    }
}

function Sync-SharedPchBeforeBuild {
    param(
        [string]$WorktreeRoot,
        [string]$TemplateDir,
        [string]$KeyName,
        [string]$JunctionPath,
        [string[]]$InputFiles,
        [string[]]$OutputFiles
    )
    $result = [pscustomobject]@{
        TemplateExisted = $false
        LinkedToTemplate = $false
        TemplatePchId = $null
    }

    if (-not (Test-SharedPchTemplateValid -TemplateDir $TemplateDir -ExpectedJunctionPath $JunctionPath -InputFiles $InputFiles -OutputFiles $OutputFiles)) {
        return $result
    }

    $result.TemplateExisted = $true

    if (-not (Test-SameVolume -PathA $WorktreeRoot -PathB $TemplateDir)) {
        Write-Host "[Build][UbaCache] SharedPCH hardlink skipped (cross-volume: '$WorktreeRoot' vs '$TemplateDir'); UBT will compile SharedPCH locally."
        return $result
    }

    Ensure-NtfsWin32Type

    $tplEdDir = Join-Path $TemplateDir 'UnrealEd'
    $tplPch = Join-Path $tplEdDir $OutputFiles[0]
    $tplPchId = [UnrealTourNtfsWin32]::GetFileIdentity($tplPch)
    if ([string]::IsNullOrWhiteSpace($tplPchId)) { return $result }
    $result.TemplatePchId = $tplPchId

    $wtTargetDir = Join-Path $WorktreeRoot 'Intermediate\Build\Win64\x64\UnrealTourEditor'
    $wtEdDir = Join-Path $wtTargetDir 'Development\UnrealEd'
    $wtPch = Join-Path $wtEdDir $OutputFiles[0]
    $wtActionHistory = Join-Path $wtTargetDir 'ActionHistory.bin'

    # Fast-path check: already hardlinked to the exact template inode + all files
    # present + rsp still points to the fixed junction with timestamp <= pch.
    if ((Test-Path -LiteralPath $wtPch) -and (Test-Path -LiteralPath $wtActionHistory)) {
        $wtPchId = [UnrealTourNtfsWin32]::GetFileIdentity($wtPch)
        if ($wtPchId -eq $tplPchId) {
            $allPresent = $true
            foreach ($f in ($InputFiles + $OutputFiles)) {
                if (-not (Test-Path -LiteralPath (Join-Path $wtEdDir $f))) {
                    $allPresent = $false
                    break
                }
            }
            if ($allPresent) {
                $wtRspPath = Join-Path $wtEdDir $InputFiles[3]
                $wtRspItem = Get-Item -LiteralPath $wtRspPath
                $wtPchItem = Get-Item -LiteralPath $wtPch
                $wtRspText = Get-Content -LiteralPath $wtRspPath -Raw -Encoding UTF8 -ErrorAction SilentlyContinue
                $normJunctionFwd = $JunctionPath.Replace('\', '/')
                if (
                    -not [string]::IsNullOrWhiteSpace($wtRspText) -and
                    ($wtRspText.IndexOf($normJunctionFwd, [System.StringComparison]::OrdinalIgnoreCase) -ge 0) -and
                    ($wtRspItem.LastWriteTimeUtc -le $wtPchItem.LastWriteTimeUtc)
                ) {
                    $result.LinkedToTemplate = $true
                    return $result
                }
            }
        }
    }

    try {
        if (-not (Test-Path -LiteralPath $wtEdDir)) {
            New-Item -ItemType Directory -Force -Path $wtEdDir | Out-Null
        }

        # Copy the 4 small UBT-generated input files preserving their original
        # timestamps (strictly <= compiled output timestamps).
        foreach ($f in $InputFiles) {
            $src = Join-Path $tplEdDir $f
            $dst = Join-Path $wtEdDir $f
            Set-FileReadOnly -Path $dst -ReadOnly $false
            Copy-Item -LiteralPath $src -Destination $dst -Force
            $srcItem = Get-Item -LiteralPath $src
            $dstItem = Get-Item -LiteralPath $dst
            $dstItem.LastWriteTimeUtc = $srcItem.LastWriteTimeUtc
        }

        # Hardlink the 4 compiled output artifacts (~2.7 GB total) in <5 ms,
        # keeping the shared template inode ReadOnly so native builds can never
        # overwrite it in-place.
        foreach ($f in $OutputFiles) {
            $src = Join-Path $tplEdDir $f
            $dst = Join-Path $wtEdDir $f
            if (Test-Path -LiteralPath $dst) {
                Remove-HardlinkedWorktreeFile -WorktreeFile $dst -TemplateFile $src
            }
            $win32Err = [UnrealTourNtfsWin32]::CreateHardLink($dst, $src)
            if ($win32Err -ne 0) {
                throw "CreateHardLinkW failed for '$f' (Win32 error $win32Err)."
            }
            Set-FileReadOnly -Path $src -ReadOnly $true
        }

        # Seed UnrealTourEditor\ActionHistory.bin (contains only SharedPCH entries).
        Copy-Item -LiteralPath (Join-Path $TemplateDir 'ActionHistory.bin') -Destination $wtActionHistory -Force

        $result.LinkedToTemplate = $true
        Write-Host "[Build][UbaCache] Linked shared Engine PCH ($KeyName) -> saved ~2.6 GB & cold PCH compile."
    } catch {
        Write-Warning "[Build][UbaCache] SharedPCH hardlink fallback ($($_.Exception.Message)); UBT will build SharedPCH normally."
        # Clean up any partial links so UBT never sees a half-seeded PCH state.
        foreach ($f in $OutputFiles) {
            $dst = Join-Path $wtEdDir $f
            if (Test-Path -LiteralPath $dst) {
                Remove-Item -LiteralPath $dst -Force -ErrorAction SilentlyContinue
            }
        }
        $result.LinkedToTemplate = $false
    }

    return $result
}

function Save-SharedPchAfterBuild {
    param(
        [string]$WorktreeRoot,
        [string]$TemplateDir,
        [string]$KeyName,
        [string]$JunctionPath,
        [string[]]$InputFiles,
        [string[]]$OutputFiles,
        [pscustomobject]$PreState
    )

    if (-not (Test-SameVolume -PathA $WorktreeRoot -PathB (Split-Path -Parent $TemplateDir))) {
        return
    }

    Ensure-NtfsWin32Type

    $wtTargetDir = Join-Path $WorktreeRoot 'Intermediate\Build\Win64\x64\UnrealTourEditor'
    $wtEdDir = Join-Path $wtTargetDir 'Development\UnrealEd'
    $wtPch = Join-Path $wtEdDir $OutputFiles[0]
    $wtActionHistory = Join-Path $wtTargetDir 'ActionHistory.bin'

    if (-not (Test-Path -LiteralPath $wtPch) -or -not (Test-Path -LiteralPath $wtActionHistory)) {
        return
    }

    # Verify all required files exist in worktree before saving.
    foreach ($f in ($InputFiles + $OutputFiles)) {
        if (-not (Test-Path -LiteralPath (Join-Path $wtEdDir $f))) { return }
    }

    $currentPchId = [UnrealTourNtfsWin32]::GetFileIdentity($wtPch)
    if ([string]::IsNullOrWhiteSpace($currentPchId)) { return }

    # Decide whether to populate/refresh template:
    # - Populate when template did not exist yet.
    # - Refresh ONLY if we had linked to template AND UBT still recompiled PCH
    #   (indicated by a new NTFS file ID), meaning toolchain/engine changed.
    $shouldSave = $false
    if (-not $PreState.TemplateExisted) {
        $shouldSave = $true
    } elseif ($PreState.LinkedToTemplate -and ($currentPchId -ne $PreState.TemplatePchId)) {
        $shouldSave = $true
    }

    if (-not $shouldSave) { return }

    # Confirm the PCH rsp was actually built through the fixed junction path.
    $rspText = Get-Content -LiteralPath (Join-Path $wtEdDir $InputFiles[3]) -Raw -Encoding UTF8 -ErrorAction SilentlyContinue
    $normJunctionFwd = $JunctionPath.Replace('\', '/')
    if ([string]::IsNullOrWhiteSpace($rspText) -or ($rspText.IndexOf($normJunctionFwd, [System.StringComparison]::OrdinalIgnoreCase) -lt 0)) {
        return
    }

    $templateRoot = Split-Path -Parent $TemplateDir
    if (-not (Test-Path -LiteralPath $templateRoot)) {
        New-Item -ItemType Directory -Force -Path $templateRoot | Out-Null
    }

    $stageDir = "$TemplateDir.staging.$PID"
    try {
        if (Test-Path -LiteralPath $stageDir) {
            Remove-Item -LiteralPath $stageDir -Recurse -Force -ErrorAction SilentlyContinue
        }
        $stageEdDir = Join-Path $stageDir 'UnrealEd'
        New-Item -ItemType Directory -Force -Path $stageEdDir | Out-Null

        foreach ($f in $InputFiles) {
            $src = Join-Path $wtEdDir $f
            $dst = Join-Path $stageEdDir $f
            Copy-Item -LiteralPath $src -Destination $dst -Force
            $srcItem = Get-Item -LiteralPath $src
            $dstItem = Get-Item -LiteralPath $dst
            $dstItem.LastWriteTimeUtc = $srcItem.LastWriteTimeUtc
        }

        # Hardlink the 4 compiled outputs into the template staging directory
        # (instant <1 ms, 0 extra disk space; worktree & template share inode)
        # and mark them ReadOnly so non-junction tools cannot overwrite in-place.
        foreach ($f in $OutputFiles) {
            $src = Join-Path $wtEdDir $f
            $dst = Join-Path $stageEdDir $f
            $win32Err = [UnrealTourNtfsWin32]::CreateHardLink($dst, $src)
            if ($win32Err -ne 0) {
                throw "CreateHardLinkW save failed for '$f' (Win32 error $win32Err)."
            }
            Set-FileReadOnly -Path $dst -ReadOnly $true
        }

        Copy-Item -LiteralPath $wtActionHistory -Destination (Join-Path $stageDir 'ActionHistory.bin') -Force

        $pchItem = Get-Item -LiteralPath $wtPch
        $manifest = [ordered]@{
            key          = $KeyName
            junctionPath = $JunctionPath
            pchLength    = [int64]$pchItem.Length
            pchLastWrite = $pchItem.LastWriteTimeUtc.ToString('o')
            sourceRepo   = $WorktreeRoot
            savedAtUtc   = [DateTime]::UtcNow.ToString('o')
        }
        Set-Content -LiteralPath (Join-Path $stageDir 'manifest.json') -Value ($manifest | ConvertTo-Json -Depth 4) -Encoding UTF8

        if (Test-Path -LiteralPath $TemplateDir) {
            foreach ($oldF in $OutputFiles) {
                Set-FileReadOnly -Path (Join-Path $TemplateDir "UnrealEd\$oldF") -ReadOnly $false
            }
            Remove-Item -LiteralPath $TemplateDir -Recurse -Force
        }
        Move-Item -LiteralPath $stageDir -Destination $TemplateDir
        Write-Host "[Build][UbaCache] Saved shared Engine PCH template ($KeyName) -> $TemplateDir"
    } catch {
        Write-Warning "[Build][UbaCache] SharedPCH template save skipped ($($_.Exception.Message))."
        if (Test-Path -LiteralPath $stageDir) {
            Remove-Item -LiteralPath $stageDir -Recurse -Force -ErrorAction SilentlyContinue
        }
    }
}

$baseLocalDir = if (-not [string]::IsNullOrWhiteSpace($env:LOCALAPPDATA)) {
    Join-Path $env:LOCALAPPDATA 'UnrealTour'
} else {
    Join-Path ([System.IO.Path]::GetTempPath()) 'UnrealTour'
}
$pchTemplateRoot = if (-not [string]::IsNullOrWhiteSpace($env:TOUR_SHARED_PCH_DIR)) {
    $env:TOUR_SHARED_PCH_DIR.TrimEnd('\', '/')
} else {
    Join-Path $baseLocalDir 'SharedPCH'
}
$pchInputs = @(
    'SharedDefinitions.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.cpp',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h.obj.rsp'
)
$pchOutputs = @(
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h.pch',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h.obj',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h.dep.json',
    'SharedPCH.UnrealEd.Project.ValApi.ValExpApi.Cpp20.h.sarif'
)

# ==============================================================================
# 1. One-click fallback switch: TOUR_NO_UBA_CACHE=1 or -NoUbaCache
# ==============================================================================
if ($NoUbaCache) {
    Write-Host '[Build][UbaCache] Bypassed (TOUR_NO_UBA_CACHE=1 / -NoUbaCache): using plain UBA Local Executor on native path.'
    Unlink-SharedPchIfLinked -WorktreeRoot $RepoDir -OutputFiles $pchOutputs -TemplateRoot $pchTemplateRoot
    Invoke-UbtDirect -ProjectFile (Join-Path $RepoDir 'UnrealTour.uproject') -ExtraFlags @('-NoXGE', '-nocache')
    exit $script:LastUbtExitCode
}

# ==============================================================================
# 2. Ensure user BuildConfiguration.xml + persistent local UbaCacheService.exe
# ==============================================================================
$cacheReady = $false
if (Test-Path -LiteralPath $EnsureServiceScript) {
    $ensureParams = @{
        Ensure            = $true
        EnsureBuildConfig = $true
        UeRoot            = $UeRoot
        Quiet             = $true
    }
    if ($LockHeld) { $ensureParams['LockHeld'] = $true }
    $prevEap = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        $global:LASTEXITCODE = 0
        & $EnsureServiceScript @ensureParams
        $cacheReady = ($LASTEXITCODE -eq 0)
    } catch {
        Write-Warning "[Build][UbaCache] EnsureUbaCacheService error: $($_.Exception.Message)"
        $cacheReady = $false
    } finally {
        $ErrorActionPreference = $prevEap
    }
}

if (-not $cacheReady) {
    Write-Warning '[Build][UbaCache] Local UbaCacheService unavailable; falling back cleanly to plain UBA Local Executor.'
    Unlink-SharedPchIfLinked -WorktreeRoot $RepoDir -OutputFiles $pchOutputs -TemplateRoot $pchTemplateRoot
    Invoke-UbtDirect -ProjectFile (Join-Path $RepoDir 'UnrealTour.uproject') -ExtraFlags @('-NoXGE', '-nocache')
    exit $script:LastUbtExitCode
}

# ==============================================================================
# 3. Resolve lock-scoped Fixed Junction policy
#    - Non-canonical feature worktrees: ON by default (cross-worktree cache hits)
#    - Canonical repo: OFF by default (keeps native VS PDB paths & DLSS graph;
#      still uses UBA Cache on 127.0.0.1:1349 + XGE disabled)
#    - Overridable via TOUR_UBA_JUNCTION=1|0; forced OFF if TOUR_NO_BUILD_LOCK=1
# ==============================================================================
$useJunction = (-not $IsCanonical)
if ($JunctionOverride -eq '1') { $useJunction = $true }
elseif ($JunctionOverride -eq '0') { $useJunction = $false }

if ($useJunction -and (-not $LockHeld)) {
    Write-Host '[Build][UbaCache] Global build lock bypassed (TOUR_NO_BUILD_LOCK=1); skipping shared fixed junction and using native path.'
    $useJunction = $false
}

if (-not $useJunction) {
    Unlink-SharedPchIfLinked -WorktreeRoot $RepoDir -OutputFiles $pchOutputs -TemplateRoot $pchTemplateRoot
    Invoke-UbtDirect -ProjectFile (Join-Path $RepoDir 'UnrealTour.uproject') -ExtraFlags @('-NoXGE')
    exit $script:LastUbtExitCode
}

# ==============================================================================
# 4. Bind Lock-Scoped Fixed Junction + SharedPCH Hardlink + Guaranteed Cleanup
# ==============================================================================
$junctionParent = if (-not [string]::IsNullOrWhiteSpace($env:TOUR_UBA_JUNCTION_ROOT)) {
    $env:TOUR_UBA_JUNCTION_ROOT.TrimEnd('\', '/')
} else {
    Join-Path $baseLocalDir 'BuildRoot'
}
$junctionPath = Join-Path $junctionParent 'UnrealTour'

# Clean any stale junction left behind by a hard-killed prior process.
if (-not (Remove-SafeJunction -Path $junctionPath)) {
    Write-Warning "[Build][UbaCache] Cannot bind fixed junction '$junctionPath'; falling back to native path."
    Unlink-SharedPchIfLinked -WorktreeRoot $RepoDir -OutputFiles $pchOutputs -TemplateRoot $pchTemplateRoot
    Invoke-UbtDirect -ProjectFile (Join-Path $RepoDir 'UnrealTour.uproject') -ExtraFlags @('-NoXGE')
    exit $script:LastUbtExitCode
}

$sharedPchEnabled = (
    ($env:TOUR_NO_SHARED_PCH -ne '1') -and
    ($Target -ieq 'UnrealTourEditor') -and
    ($Platform -ieq 'Win64') -and
    ($Configuration -ieq 'Development') -and
    (-not (Test-UbtArgsCleanOrRebuild))
)

$hasLocalDlss = $DlssEnabled -and (Test-Path -LiteralPath (Join-Path $RepoDir 'Plugins\DLSS\DLSS.uplugin'))
$dlssTag = if ($hasLocalDlss) { 'WithDLSS' } else { 'NoDLSS' }
$ueTag = Get-UeChangelistTag -EngineRoot $UeRoot
$msvcTag = Get-MsvcVersionTag
$junctionHash = Get-ShortSha256Hex -Text $junctionPath.ToLowerInvariant()
$pchKey = "${ueTag}-${msvcTag}-${dlssTag}-${junctionHash}"
$pchTemplateDir = Join-Path $pchTemplateRoot $pchKey

$junctionBound = $false
$exitCode = 1
try {
    if (-not (Test-Path -LiteralPath $junctionParent)) {
        New-Item -ItemType Directory -Force -Path $junctionParent | Out-Null
    }

    New-Item -ItemType Junction -Path $junctionPath -Target $RepoDir | Out-Null
    $junctionBound = $true

    $junctionUproject = Join-Path $junctionPath 'UnrealTour.uproject'
    if (-not (Test-Path -LiteralPath $junctionUproject)) {
        throw "Junction bound to '$RepoDir' but '$junctionUproject' is missing."
    }

    $prePchState = $null
    if ($sharedPchEnabled) {
        $prePchState = Sync-SharedPchBeforeBuild `
            -WorktreeRoot $RepoDir `
            -TemplateDir $pchTemplateDir `
            -KeyName $pchKey `
            -JunctionPath $junctionPath `
            -InputFiles $pchInputs `
            -OutputFiles $pchOutputs
    } else {
        Unlink-SharedPchIfLinked -WorktreeRoot $RepoDir -OutputFiles $pchOutputs -TemplateRoot $pchTemplateRoot
    }

    Invoke-UbtDirect -ProjectFile $junctionUproject -ExtraFlags @('-NoXGE')
    $exitCode = $script:LastUbtExitCode

    if ($exitCode -eq 0 -and $sharedPchEnabled -and $null -ne $prePchState) {
        Save-SharedPchAfterBuild `
            -WorktreeRoot $RepoDir `
            -TemplateDir $pchTemplateDir `
            -KeyName $pchKey `
            -JunctionPath $junctionPath `
            -InputFiles $pchInputs `
            -OutputFiles $pchOutputs `
            -PreState $prePchState
    }
} finally {
    if ($junctionBound -or [System.IO.Directory]::Exists($junctionPath)) {
        [void](Remove-SafeJunction -Path $junctionPath)
    }
}

exit $exitCode
