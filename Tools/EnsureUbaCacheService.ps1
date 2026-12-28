<#
.SYNOPSIS
    Manages the persistent local UE 5.9 UbaCacheService.exe daemon and user-level
    UnrealBuildTool BuildConfiguration.xml for UnrealTour cross-worktree caching.

.DESCRIPTION
    - Auto-starts UE 5.9 UbaCacheService.exe in the background with zero console
      popup, detached from the caller's console/process group and without
      inheriting stdout/stderr pipes.
    - Enforces bounded local cache storage under %LOCALAPPDATA%\UnrealTour\UbaCache
      (default 20 GB cap, 7-day unused entry expiration).
    - Safely configures %APPDATA%\Unreal Engine\UnrealBuildTool\BuildConfiguration.xml
      to disable unlicensed XGE (<bAllowXGE>false</bAllowXGE>) and enable local
      UBA Cache with <CacheLinkActions>false</CacheLinkActions>, refusing to modify
      the XML while another UnrealBuildTool process is active.
    - Works identically in Windows PowerShell 5.1 and PowerShell 7+ (pwsh).

.EXAMPLE
    .\Tools\EnsureUbaCacheService.ps1 -Ensure

.EXAMPLE
    .\Tools\EnsureUbaCacheService.ps1 -Status

.EXAMPLE
    .\Tools\EnsureUbaCacheService.ps1 -EnsureBuildConfig -LockHeld

.EXAMPLE
    .\Tools\EnsureUbaCacheService.ps1 -Stop
#>

[CmdletBinding()]
param(
    [switch]$Ensure,
    [switch]$Status,
    [switch]$Stop,
    [switch]$EnsureBuildConfig,
    [switch]$LockHeld,
    [switch]$Quiet,
    [string]$UeRoot = $(if (-not [string]::IsNullOrWhiteSpace($env:UE_ROOT)) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }),
    [string]$BindHost = $(if (-not [string]::IsNullOrWhiteSpace($env:TOUR_UBA_CACHE_HOST)) { $env:TOUR_UBA_CACHE_HOST } else { '127.0.0.1' }),
    [int]$Port = $(if ($env:TOUR_UBA_CACHE_PORT -match '^\d+$') { [int]$env:TOUR_UBA_CACHE_PORT } else { 1349 }),
    [int]$HttpPort = $(if ($env:TOUR_UBA_CACHE_HTTP_PORT -match '^\d+$') { [int]$env:TOUR_UBA_CACHE_HTTP_PORT } else { 1350 }),
    [string]$CacheDir = $(if (-not [string]::IsNullOrWhiteSpace($env:TOUR_UBA_CACHE_DIR)) { $env:TOUR_UBA_CACHE_DIR } elseif (-not [string]::IsNullOrWhiteSpace($env:LOCALAPPDATA)) { Join-Path $env:LOCALAPPDATA 'UnrealTour\UbaCache' } else { Join-Path ([System.IO.Path]::GetTempPath()) 'UnrealTour\UbaCache' }),
    [int]$CapacityGb = $(if ($env:TOUR_UBA_CACHE_CAPACITY_GB -match '^\d+$') { [int]$env:TOUR_UBA_CACHE_CAPACITY_GB } else { 20 }),
    [int]$ExpirationSec = $(if ($env:TOUR_UBA_CACHE_EXPIRATION_SEC -match '^\d+$') { [int]$env:TOUR_UBA_CACHE_EXPIRATION_SEC } else { 604800 }),
    [int]$StartTimeoutMs = 6000
)

Set-StrictMode -Version Latest
$ErrorActionPreference = 'Stop'

# Default to -Ensure when no explicit mode switch is provided.
if (-not ($Ensure -or $Status -or $Stop -or $EnsureBuildConfig)) {
    $Ensure = $true
}

if ($CapacityGb -lt 1) { $CapacityGb = 1 }
if ($ExpirationSec -lt 3600) { $ExpirationSec = 3600 }

$ServiceExe = Join-Path $UeRoot 'Engine\Binaries\Win64\UnrealBuildAccelerator\x64\UbaCacheService.exe'
$UbtConfigPath = if (-not [string]::IsNullOrWhiteSpace($env:APPDATA)) {
    Join-Path $env:APPDATA 'Unreal Engine\UnrealBuildTool\BuildConfiguration.xml'
} else {
    ''
}

function Write-UbaLog {
    param([string]$Message, [string]$Level = 'INFO')
    if ($Quiet -and $Level -eq 'INFO') { return }
    if ($Level -eq 'WARN') {
        Write-Warning "[UbaCache] $Message"
    } elseif ($Level -eq 'ERROR') {
        Write-Error "[UbaCache] $Message" -ErrorAction Continue
    } else {
        Write-Host "[UbaCache] $Message"
    }
}

function Test-TcpPortOpen {
    param([string]$TargetHost, [int]$TargetPort, [int]$TimeoutMs = 250)
    $client = $null
    try {
        $client = [System.Net.Sockets.TcpClient]::new()
        $async = $client.BeginConnect($TargetHost, $TargetPort, $null, $null)
        if (-not $async.AsyncWaitHandle.WaitOne($TimeoutMs, $false)) {
            return $false
        }
        $client.EndConnect($async)
        return $true
    } catch {
        return $false
    } finally {
        if ($null -ne $client) {
            try { $client.Close() } catch {}
            try { $client.Dispose() } catch {}
        }
    }
}

function Ensure-Win32DetachedLauncherType {
    if ('UnrealTourUbaDetachedLauncher' -as [type]) { return }
    $code = @'
using System;
using System.ComponentModel;
using System.Runtime.InteropServices;

public static class UnrealTourUbaDetachedLauncher
{
    private const uint CREATE_NEW_PROCESS_GROUP = 0x00000200;
    private const uint CREATE_NO_WINDOW = 0x08000000;
    private const uint DETACHED_PROCESS = 0x00000008;
    private const uint CREATE_BREAKAWAY_FROM_JOB = 0x01000000;
    private const uint STARTF_USESHOWWINDOW = 0x00000001;
    private const short SW_HIDE = 0;

    [StructLayout(LayoutKind.Sequential, CharSet = CharSet.Unicode)]
    private struct STARTUPINFO
    {
        public int cb;
        public string lpReserved;
        public string lpDesktop;
        public string lpTitle;
        public int dwX;
        public int dwY;
        public int dwXSize;
        public int dwYSize;
        public int dwXCountChars;
        public int dwYCountChars;
        public int dwFillAttribute;
        public uint dwFlags;
        public short wShowWindow;
        public short cbReserved2;
        public IntPtr lpReserved2;
        public IntPtr hStdInput;
        public IntPtr hStdOutput;
        public IntPtr hStdError;
    }

    [StructLayout(LayoutKind.Sequential)]
    private struct PROCESS_INFORMATION
    {
        public IntPtr hProcess;
        public IntPtr hThread;
        public uint dwProcessId;
        public uint dwThreadId;
    }

    [DllImport("kernel32.dll", CharSet = CharSet.Unicode, SetLastError = true)]
    private static extern bool CreateProcessW(
        string lpApplicationName,
        string lpCommandLine,
        IntPtr lpProcessAttributes,
        IntPtr lpThreadAttributes,
        bool bInheritHandles,
        uint dwCreationFlags,
        IntPtr lpEnvironment,
        string lpCurrentDirectory,
        ref STARTUPINFO lpStartupInfo,
        out PROCESS_INFORMATION lpProcessInformation);

    [DllImport("kernel32.dll", SetLastError = true)]
    private static extern bool CloseHandle(IntPtr hObject);

    public static int StartHiddenDetached(string exePath, string arguments, string workingDirectory)
    {
        STARTUPINFO si = new STARTUPINFO();
        si.cb = Marshal.SizeOf(typeof(STARTUPINFO));
        si.dwFlags = STARTF_USESHOWWINDOW;
        si.wShowWindow = SW_HIDE;

        string cmdLine = "\"" + exePath + "\" " + arguments;
        PROCESS_INFORMATION pi;
        uint baseFlags = DETACHED_PROCESS | CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP;

        // First try breaking away from any caller Job Object (e.g. CI/IDE runner).
        bool ok = CreateProcessW(
            exePath,
            cmdLine,
            IntPtr.Zero,
            IntPtr.Zero,
            false,
            baseFlags | CREATE_BREAKAWAY_FROM_JOB,
            IntPtr.Zero,
            workingDirectory,
            ref si,
            out pi);

        if (!ok)
        {
            ok = CreateProcessW(
                exePath,
                cmdLine,
                IntPtr.Zero,
                IntPtr.Zero,
                false,
                baseFlags,
                IntPtr.Zero,
                workingDirectory,
                ref si,
                out pi);
        }

        if (!ok)
        {
            throw new Win32Exception(Marshal.GetLastWin32Error());
        }

        int pid = (int)pi.dwProcessId;
        if (pi.hThread != IntPtr.Zero) CloseHandle(pi.hThread);
        if (pi.hProcess != IntPtr.Zero) CloseHandle(pi.hProcess);
        return pid;
    }
}
'@
    Add-Type -TypeDefinition $code -Language CSharp | Out-Null
}

function Get-RunningUbaCacheProcesses {
    return @(Get-Process -Name 'UbaCacheService' -ErrorAction SilentlyContinue)
}

function Invoke-EnsureUbaCacheService {
    if (Test-TcpPortOpen -TargetHost $BindHost -TargetPort $Port -TimeoutMs 250) {
        Write-UbaLog "Service already online at ${BindHost}:${Port} (dir=$CacheDir)."
        return $true
    }

    if (-not (Test-Path -LiteralPath $ServiceExe)) {
        Write-UbaLog "UbaCacheService.exe not found at '$ServiceExe'." 'WARN'
        return $false
    }

    $startMutex = $null
    $acquired = $false
    try {
        try {
            $startMutex = [System.Threading.Mutex]::new($false, 'Global\UnrealTourUbaCacheStart')
        } catch [System.UnauthorizedAccessException] {
            $startMutex = [System.Threading.Mutex]::new($false, 'Local\UnrealTourUbaCacheStart')
        }

        try {
            $acquired = $startMutex.WaitOne(10000)
        } catch [System.Threading.AbandonedMutexException] {
            $acquired = $true
        }
        if (-not $acquired) {
            Write-UbaLog 'Timed out waiting for UbaCacheService startup mutex.' 'WARN'
            return (Test-TcpPortOpen -TargetHost $BindHost -TargetPort $Port -TimeoutMs 250)
        }

        # Re-check after acquiring startup mutex.
        if (Test-TcpPortOpen -TargetHost $BindHost -TargetPort $Port -TimeoutMs 250) {
            Write-UbaLog "Service already online at ${BindHost}:${Port}."
            return $true
        }

        if (-not (Test-Path -LiteralPath $CacheDir)) {
            New-Item -ItemType Directory -Force -Path $CacheDir | Out-Null
        }

        $argList = @(
            "`"-dir=$CacheDir`"",
            "-port=${BindHost}:${Port}",
            "-http=${HttpPort}",
            "-capacity=${CapacityGb}",
            "-expiration=${ExpirationSec}",
            '-notips'
        )
        $argString = $argList -join ' '
        $fullCmdLine = "`"$ServiceExe`" $argString"

        $pidStarted = 0
        # Primary: Win32_Process.Create via CIM/WMI launches completely outside
        # any caller Windows Job Object (survives agent/CI subshell exits) with
        # ShowWindow=0 (zero console popup) and zero inherited handles.
        try {
            $startup = New-CimInstance -ClassName Win32_ProcessStartup -Property @{ ShowWindow = [uint16]0 } -ClientOnly
            $res = Invoke-CimMethod -ClassName Win32_Process -MethodName Create -Arguments @{
                CommandLine               = $fullCmdLine
                CurrentDirectory          = $CacheDir
                ProcessStartupInformation = $startup
            }
            if ($null -ne $res -and [uint32]$res.ReturnValue -eq 0 -and [int]$res.ProcessId -gt 0) {
                $pidStarted = [int]$res.ProcessId
            }
        } catch {
            $pidStarted = 0
        }

        if ($pidStarted -le 0) {
            Ensure-Win32DetachedLauncherType
            $pidStarted = [UnrealTourUbaDetachedLauncher]::StartHiddenDetached($ServiceExe, $argString, $CacheDir)
        }

        $sw = [System.Diagnostics.Stopwatch]::StartNew()
        while ($sw.ElapsedMilliseconds -lt $StartTimeoutMs) {
            if (Test-TcpPortOpen -TargetHost $BindHost -TargetPort $Port -TimeoutMs 200) {
                $sw.Stop()
                Write-Host "[UbaCache] Started persistent UbaCacheService (PID=$pidStarted, ${BindHost}:${Port}, http=${HttpPort}, cap=${CapacityGb}GB, dir=$CacheDir) in $($sw.ElapsedMilliseconds)ms."
                return $true
            }
            Start-Sleep -Milliseconds 100
        }

        $sw.Stop()
        Write-UbaLog "UbaCacheService (PID=$pidStarted) did not open ${BindHost}:${Port} within ${StartTimeoutMs}ms." 'WARN'
        return $false
    } finally {
        if ($acquired -and $null -ne $startMutex) {
            try { $startMutex.ReleaseMutex() } catch {}
        }
        if ($null -ne $startMutex) {
            $startMutex.Dispose()
        }
    }
}

function Set-XmlChildValue {
    param(
        [System.Xml.XmlDocument]$Doc,
        [System.Xml.XmlElement]$Parent,
        [string]$Name,
        [string]$Value,
        [string]$NamespaceUri
    )
    $existing = $null
    foreach ($node in $Parent.ChildNodes) {
        if ($node.NodeType -eq [System.Xml.XmlNodeType]::Element -and $node.LocalName -eq $Name) {
            $existing = $node
            break
        }
    }
    if ($null -eq $existing) {
        $existing = $Doc.CreateElement($Name, $NamespaceUri)
        $existing.InnerText = $Value
        [void]$Parent.AppendChild($existing)
        return $true
    }
    if ($existing.InnerText -ne $Value) {
        $existing.InnerText = $Value
        return $true
    }
    return $false
}

function Get-OrCreateXmlSection {
    param(
        [System.Xml.XmlDocument]$Doc,
        [System.Xml.XmlElement]$Root,
        [string]$Name,
        [string]$NamespaceUri
    )
    foreach ($node in $Root.ChildNodes) {
        if ($node.NodeType -eq [System.Xml.XmlNodeType]::Element -and $node.LocalName -eq $Name) {
            return [System.Xml.XmlElement]$node
        }
    }
    $sec = $Doc.CreateElement($Name, $NamespaceUri)
    [void]$Root.AppendChild($sec)
    return $sec
}

function Invoke-EnsureBuildConfig {
    if ([string]::IsNullOrWhiteSpace($UbtConfigPath)) {
        Write-UbaLog 'APPDATA is not set; skipping BuildConfiguration.xml update.' 'WARN'
        return $false
    }

    # Safety guard: NEVER touch user-level BuildConfiguration.xml while any
    # UnrealBuildTool process is actively running (protects concurrent builds).
    $activeUbt = @(Get-Process -Name 'UnrealBuildTool' -ErrorAction SilentlyContinue)
    if ($activeUbt.Count -gt 0) {
        Write-UbaLog "Active UnrealBuildTool process detected (PID=$($activeUbt[0].Id)); skipping BuildConfiguration.xml update to avoid disturbing a live build." 'WARN'
        return $false
    }

    $ownsBuildMutex = $false
    $buildMutex = $null
    try {
        if (-not $LockHeld) {
            try {
                $buildMutex = [System.Threading.Mutex]::new($false, 'Global\UnrealTourBuildLock')
            } catch [System.UnauthorizedAccessException] {
                $buildMutex = [System.Threading.Mutex]::new($false, 'Local\UnrealTourBuildLock')
            }
            try {
                $ownsBuildMutex = $buildMutex.WaitOne(0)
            } catch [System.Threading.AbandonedMutexException] {
                $ownsBuildMutex = $true
            }
            if (-not $ownsBuildMutex) {
                Write-UbaLog 'Global build lock is currently held by another build; skipping BuildConfiguration.xml update.' 'WARN'
                return $false
            }
        }

        # Re-check active UBT under lock.
        $activeUbt2 = @(Get-Process -Name 'UnrealBuildTool' -ErrorAction SilentlyContinue)
        if ($activeUbt2.Count -gt 0) {
            Write-UbaLog "Active UnrealBuildTool process detected (PID=$($activeUbt2[0].Id)); skipping BuildConfiguration.xml update." 'WARN'
            return $false
        }

        $ns = 'https://www.unrealengine.com/BuildConfiguration'
        $doc = [System.Xml.XmlDocument]::new()
        $doc.PreserveWhitespace = $false

        $loadedExisting = $false
        if (Test-Path -LiteralPath $UbtConfigPath) {
            try {
                $raw = Get-Content -LiteralPath $UbtConfigPath -Raw -Encoding UTF8
                if (-not [string]::IsNullOrWhiteSpace($raw)) {
                    $doc.LoadXml($raw)
                    if ($null -ne $doc.DocumentElement -and $doc.DocumentElement.LocalName -eq 'Configuration') {
                        $loadedExisting = $true
                        if (-not [string]::IsNullOrWhiteSpace($doc.DocumentElement.NamespaceURI)) {
                            $ns = $doc.DocumentElement.NamespaceURI
                        }
                    }
                }
            } catch {
                $loadedExisting = $false
            }
        }

        $changed = $false
        if (-not $loadedExisting) {
            $doc = [System.Xml.XmlDocument]::new()
            $decl = $doc.CreateXmlDeclaration('1.0', 'utf-8', $null)
            [void]$doc.AppendChild($decl)
            $root = $doc.CreateElement('Configuration', $ns)
            [void]$doc.AppendChild($root)
            $changed = $true
        }

        $rootEl = $doc.DocumentElement
        $bcEl = Get-OrCreateXmlSection -Doc $doc -Root $rootEl -Name 'BuildConfiguration' -NamespaceUri $ns
        $ubaEl = Get-OrCreateXmlSection -Doc $doc -Root $rootEl -Name 'UnrealBuildAccelerator' -NamespaceUri $ns

        $cacheEndpoint = "${BindHost}:${Port}"
        $desiredBc = [ordered]@{
            'bAllowXGE'         = 'false'
            'bAllowUBAExecutor' = 'true'
            'bUseVFS'           = 'false'
        }
        $desiredUba = [ordered]@{
            'bDisableRemote'   = 'true'
            'Cache'            = $cacheEndpoint
            'WriteCache'       = 'True'
            'RequireVFS'       = 'false'
            'CacheLinkActions' = 'false'
            'bPrintSummary'    = 'false'
        }

        foreach ($kv in $desiredBc.GetEnumerator()) {
            if (Set-XmlChildValue -Doc $doc -Parent $bcEl -Name $kv.Key -Value $kv.Value -NamespaceUri $ns) {
                $changed = $true
            }
        }
        foreach ($kv in $desiredUba.GetEnumerator()) {
            if (Set-XmlChildValue -Doc $doc -Parent $ubaEl -Name $kv.Key -Value $kv.Value -NamespaceUri $ns) {
                $changed = $true
            }
        }

        if (-not $changed) {
            Write-UbaLog "BuildConfiguration.xml already up-to-date ($UbtConfigPath)."
            return $true
        }

        $parentDir = Split-Path -Parent $UbtConfigPath
        if (-not (Test-Path -LiteralPath $parentDir)) {
            New-Item -ItemType Directory -Force -Path $parentDir | Out-Null
        }

        $settings = [System.Xml.XmlWriterSettings]::new()
        $settings.Indent = $true
        $settings.IndentChars = '  '
        $settings.NewLineChars = "`r`n"
        $settings.Encoding = [System.Text.UTF8Encoding]::new($false)

        $tmpPath = "$UbtConfigPath.tmp.$PID"
        $writer = [System.Xml.XmlWriter]::Create($tmpPath, $settings)
        try {
            $doc.Save($writer)
        } finally {
            $writer.Close()
        }

        Move-Item -LiteralPath $tmpPath -Destination $UbtConfigPath -Force
        Write-Host "[UbaCache] Updated user BuildConfiguration.xml ($UbtConfigPath): bAllowXGE=false, Cache=$cacheEndpoint, CacheLinkActions=false."
        return $true
    } finally {
        if ($ownsBuildMutex -and $null -ne $buildMutex) {
            try { $buildMutex.ReleaseMutex() } catch {}
        }
        if ($null -ne $buildMutex) {
            $buildMutex.Dispose()
        }
    }
}

function Invoke-StopUbaCacheService {
    $procs = @(Get-RunningUbaCacheProcesses)
    if ($procs.Count -eq 0) {
        Write-UbaLog 'No running UbaCacheService process found.'
        return
    }
    foreach ($p in $procs) {
        try {
            Stop-Process -Id $p.Id -Force -ErrorAction Stop
            Write-Host "[UbaCache] Stopped UbaCacheService (PID=$($p.Id))."
        } catch {
            Write-UbaLog "Failed to stop UbaCacheService (PID=$($p.Id)): $($_.Exception.Message)" 'WARN'
        }
    }
}

function Show-UbaCacheStatus {
    $tcpOk = Test-TcpPortOpen -TargetHost $BindHost -TargetPort $Port -TimeoutMs 250
    $httpOk = Test-TcpPortOpen -TargetHost $BindHost -TargetPort $HttpPort -TimeoutMs 250
    $procs = @(Get-RunningUbaCacheProcesses)

    $fileCount = 0
    $totalBytes = [int64]0
    if (Test-Path -LiteralPath $CacheDir) {
        $files = @(Get-ChildItem -LiteralPath $CacheDir -Recurse -File -ErrorAction SilentlyContinue)
        $fileCount = $files.Count
        foreach ($f in $files) { $totalBytes += $f.Length }
    }
    $sizeMb = [math]::Round($totalBytes / 1MB, 2)

    Write-Host '=== UnrealTour UBA Cache Service Status ==='
    Write-Host "Service Executable : $ServiceExe ($(if (Test-Path -LiteralPath $ServiceExe) { 'FOUND' } else { 'MISSING' }))"
    Write-Host "TCP Endpoint       : ${BindHost}:${Port} ($(if ($tcpOk) { 'ONLINE' } else { 'OFFLINE' }))"
    Write-Host "HTTP Status Port   : http://${BindHost}:${HttpPort}/ ($(if ($httpOk) { 'ONLINE' } else { 'OFFLINE' }))"
    if ($procs.Count -gt 0) {
        foreach ($p in $procs) {
            $wsMb = [math]::Round($p.WorkingSet64 / 1MB, 1)
            Write-Host "Running Process    : PID=$($p.Id), WorkingSet=${wsMb} MB"
        }
    } else {
        Write-Host 'Running Process    : NONE'
    }
    Write-Host "Cache Directory    : $CacheDir ($fileCount files, $sizeMb MB, cap=${CapacityGb} GB, expire=${ExpirationSec}s)"
    Write-Host "UBT User Config    : $UbtConfigPath ($(if ($UbtConfigPath -and (Test-Path -LiteralPath $UbtConfigPath)) { 'PRESENT' } else { 'ABSENT' }))"
}

if ($Stop) {
    Invoke-StopUbaCacheService
    exit 0
}

if ($Status) {
    Show-UbaCacheStatus
    exit 0
}

$ok = $true
if ($EnsureBuildConfig) {
    if (-not (Invoke-EnsureBuildConfig)) {
        $ok = $false
    }
}

if ($Ensure) {
    if (-not (Invoke-EnsureUbaCacheService)) {
        $ok = $false
    }
}

if ($ok) { exit 0 } else { exit 1 }
