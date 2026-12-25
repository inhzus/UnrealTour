# Automatic & manual provisioning + precompiled binary caching for NVIDIA UE 5.9 Preview 2 DLSS 4.5 plugins.
# Called automatically by Build.cmd with -Ensure (zero-touch, idempotent, non-fatal) and
# -SavePrecompiledCache (after a successful DLSS build).
# Can also be run manually with -Archive <zip>, -Force, -RestorePrecompiledCache, -NoPrecompiledCache,
# -CacheStatus, or -Remove.
[CmdletBinding()]
param(
    [string]$Archive,
    [switch]$Ensure,
    [switch]$Force,
    [switch]$SavePrecompiledCache,
    [switch]$RestorePrecompiledCache,
    [switch]$NoPrecompiledCache,
    [switch]$CacheStatus,
    [switch]$Remove
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$Root = Split-Path -Parent $PSScriptRoot
$Plugins = @('DLSS', 'StreamlineCore', 'StreamlineNGXCommon', 'StreamlineDLSSG', 'StreamlineReflex')
$ArchiveName = '2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip'
$ExpectedSha256 = '774182B2ABACB536DB1E46B3B272919BF77BD4DD65D2C2C2A1142A5BDAB41576'
$DownloadUrl = "https://developer.nvidia.com/downloads/assets/gameworks/downloads/secure/dlss/ue-dlss-5.9/8.9.1/$ArchiveName"
$UeRoot = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
$PrecompiledMarker = '// UnrealTour:PrecompiledCache'
$PrecompiledLine = 'bUsePrecompiled = (Target.Platform == UnrealTargetPlatform.Win64 && Target.Configuration == UnrealTargetConfiguration.Development && Target.Type == TargetType.Editor); // UnrealTour:PrecompiledCache'

function Get-UeVersionInfo {
    $verFile = Join-Path $UeRoot 'Engine\Build\Build.version'
    if (Test-Path -LiteralPath $verFile) {
        try {
            $v = Get-Content -LiteralPath $verFile -Raw -Encoding UTF8 | ConvertFrom-Json
            return [pscustomobject]@{
                Major      = [int]$v.MajorVersion
                Minor      = [int]$v.MinorVersion
                Patch      = [int]$v.PatchVersion
                Changelist = [string]$v.Changelist
                Key        = "UE$($v.MajorVersion).$($v.MinorVersion).$($v.PatchVersion)-CL$($v.Changelist)-Win64-Development-$($ExpectedSha256.Substring(0, 12))"
            }
        } catch {
            # Fall through to unknown version key
        }
    }
    return [pscustomobject]@{
        Major      = 5
        Minor      = 9
        Patch      = 0
        Changelist = 'unknown'
        Key        = "UE5.9-CLunknown-Win64-Development-$($ExpectedSha256.Substring(0, 12))"
    }
}

$SharedCacheDir = if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealTour\Cache' } else { Join-Path $Root 'Saved' }
$SharedCacheZip = Join-Path $SharedCacheDir $ArchiveName
$UeInfo = Get-UeVersionInfo
$PrecompiledCacheRoot = Join-Path $SharedCacheDir 'DLSSPrecompiled'
$PrecompiledKeyDir = Join-Path $PrecompiledCacheRoot $UeInfo.Key
$ManifestPath = Join-Path $PrecompiledKeyDir 'manifest.json'

function Test-AllPluginsInstalled {
    foreach ($Name in $Plugins) {
        if (!(Test-Path -LiteralPath "$Root/Plugins/$Name/$Name.uplugin")) { return $false }
    }
    return $true
}

function Test-AllPluginBinariesPresent {
    param([string]$BasePluginsDir, [string]$ExpectedBuildId = '')
    foreach ($Name in $Plugins) {
        $modulesFile = Join-Path $BasePluginsDir "$Name\Binaries\Win64\UnrealEditor.modules"
        if (!(Test-Path -LiteralPath $modulesFile)) { return $false }
        try {
            $modJson = Get-Content -LiteralPath $modulesFile -Raw -Encoding UTF8 | ConvertFrom-Json
            if ($ExpectedBuildId -and $ExpectedBuildId -ne 'unknown' -and ([string]$modJson.BuildId -ne $ExpectedBuildId)) {
                return $false
            }
            foreach ($prop in $modJson.Modules.PSObject.Properties) {
                $dllName = [string]$prop.Value
                $modName = [string]$prop.Name
                $dllPath = Join-Path $BasePluginsDir "$Name\Binaries\Win64\$dllName"
                if (!(Test-Path -LiteralPath $dllPath)) { return $false }
                $libPath = Join-Path $BasePluginsDir "$Name\Intermediate\Build\Win64\x64\UnrealEditor\Development\$modName\UnrealEditor-$modName.lib"
                if (!(Test-Path -LiteralPath $libPath)) { return $false }
            }
        } catch {
            return $false
        }
    }
    return $true
}

function Test-PrecompiledCacheValid {
    if (!(Test-Path -LiteralPath $ManifestPath)) { return $false }
    try {
        $m = Get-Content -LiteralPath $ManifestPath -Raw -Encoding UTF8 | ConvertFrom-Json
        if ([string]$m.key -ne $UeInfo.Key) { return $false }
        if ([string]$m.archiveSha256 -ne $ExpectedSha256) { return $false }
        if ($UeInfo.Changelist -ne 'unknown' -and ([string]$m.ueChangelist -ne $UeInfo.Changelist)) { return $false }
        return (Test-AllPluginBinariesPresent -BasePluginsDir (Join-Path $PrecompiledKeyDir 'Plugins') -ExpectedBuildId $UeInfo.Changelist)
    } catch {
        return $false
    }
}

function Set-PluginBuildCsPrecompiledFlag {
    param([string]$PluginsDir, [bool]$Enable)
    foreach ($Name in $Plugins) {
        $srcDir = Join-Path $PluginsDir "$Name\Source"
        if (!(Test-Path -LiteralPath $srcDir)) { continue }
        $buildFiles = @(Get-ChildItem -LiteralPath $srcDir -Recurse -Filter '*.Build.cs' -File -ErrorAction SilentlyContinue)
        foreach ($bf in $buildFiles) {
            $raw = Get-Content -LiteralPath $bf.FullName -Raw -Encoding UTF8
            if ($raw -match 'ModuleType\.External') { continue }

            $hasMarker = $raw.Contains($PrecompiledMarker)
            if ($Enable -and -not $hasMarker) {
                $updated = [regex]::Replace(
                    $raw,
                    '(:\s*base\s*\(\s*Target\s*\)\s*\{)',
                    "`$1`r`n`t`t$PrecompiledLine",
                    1
                )
                if ($updated -ne $raw) {
                    Set-Content -LiteralPath $bf.FullName -Value $updated -Encoding UTF8 -NoNewline
                }
            } elseif (-not $Enable -and $hasMarker) {
                $updated = [regex]::Replace(
                    $raw,
                    '(?m)^\s*bUsePrecompiled\s*=\s*[^\r\n]*// UnrealTour:PrecompiledCache\r?\n?',
                    ''
                )
                if ($updated -ne $raw) {
                    Set-Content -LiteralPath $bf.FullName -Value $updated -Encoding UTF8 -NoNewline
                }
            }
        }
    }
}

function Save-PrecompiledDlssCache {
    if ($NoPrecompiledCache -or $env:TOUR_NO_DLSS_CACHE -eq '1') { return }
    $workPlugins = Join-Path $Root 'Plugins'
    if (!(Test-AllPluginBinariesPresent -BasePluginsDir $workPlugins -ExpectedBuildId $UeInfo.Changelist)) {
        return
    }
    if (-not $Force -and (Test-PrecompiledCacheValid)) {
        return
    }

    $cacheMutex = [System.Threading.Mutex]::new($false, 'Global\UnrealTourDlssCache')
    $acquired = $false
    try {
        try {
            $acquired = $cacheMutex.WaitOne(30000)
        } catch [System.Threading.AbandonedMutexException] {
            $acquired = $true
        }
        if (-not $acquired) {
            Write-Warning 'Skipping DLSS precompiled cache save (cache mutex busy).'
            return
        }
        if (-not $Force -and (Test-PrecompiledCacheValid)) {
            return
        }

        New-Item -ItemType Directory -Force -Path $PrecompiledCacheRoot | Out-Null
        $stageDir = Join-Path $PrecompiledCacheRoot "$($UeInfo.Key).staging.$PID"
        if (Test-Path -LiteralPath $stageDir) {
            Remove-Item -LiteralPath $stageDir -Recurse -Force -ErrorAction SilentlyContinue
        }
        New-Item -ItemType Directory -Force -Path $stageDir | Out-Null

        $moduleCount = 0
        foreach ($Name in $Plugins) {
            $srcPlugin = Join-Path $workPlugins $Name
            $dstPlugin = Join-Path $stageDir "Plugins\$Name"

            # 1. Copy Binaries\Win64 (*.dll, *.pdb, UnrealEditor.modules, UnrealEditor.uclasses)
            $srcBin = Join-Path $srcPlugin 'Binaries\Win64'
            $dstBin = Join-Path $dstPlugin 'Binaries\Win64'
            New-Item -ItemType Directory -Force -Path $dstBin | Out-Null
            Copy-Item -Path (Join-Path $srcBin '*') -Destination $dstBin -Recurse -Force

            # 2. Copy UHT generated headers (Intermediate\Build\Win64\UnrealEditor\Inc)
            $srcInc = Join-Path $srcPlugin 'Intermediate\Build\Win64\UnrealEditor\Inc'
            if (Test-Path -LiteralPath $srcInc) {
                $dstInc = Join-Path $dstPlugin 'Intermediate\Build\Win64\UnrealEditor\Inc'
                New-Item -ItemType Directory -Force -Path $dstInc | Out-Null
                Copy-Item -Path (Join-Path $srcInc '*') -Destination $dstInc -Recurse -Force
            }

            # 3. Copy MSVC import libraries (.lib) needed when UnrealTour links plugin modules
            $modJson = Get-Content -LiteralPath (Join-Path $srcBin 'UnrealEditor.modules') -Raw -Encoding UTF8 | ConvertFrom-Json
            foreach ($prop in $modJson.Modules.PSObject.Properties) {
                $modName = [string]$prop.Name
                $srcLib = Join-Path $srcPlugin "Intermediate\Build\Win64\x64\UnrealEditor\Development\$modName\UnrealEditor-$modName.lib"
                $dstLibDir = Join-Path $dstPlugin "Intermediate\Build\Win64\x64\UnrealEditor\Development\$modName"
                if (Test-Path -LiteralPath $srcLib) {
                    New-Item -ItemType Directory -Force -Path $dstLibDir | Out-Null
                    Copy-Item -LiteralPath $srcLib -Destination (Join-Path $dstLibDir "UnrealEditor-$modName.lib") -Force
                    $moduleCount++
                }
            }
        }

        $manifest = [ordered]@{
            key           = $UeInfo.Key
            ueVersion     = "$($UeInfo.Major).$($UeInfo.Minor).$($UeInfo.Patch)"
            ueChangelist  = $UeInfo.Changelist
            archiveName   = $ArchiveName
            archiveSha256 = $ExpectedSha256
            plugins       = $Plugins
            moduleCount   = $moduleCount
            sourceRepo    = $Root
            savedAtUtc    = [DateTime]::UtcNow.ToString('o')
        }
        Set-Content -LiteralPath (Join-Path $stageDir 'manifest.json') -Value ($manifest | ConvertTo-Json -Depth 4) -Encoding UTF8

        if (Test-Path -LiteralPath $PrecompiledKeyDir) {
            Remove-Item -LiteralPath $PrecompiledKeyDir -Recurse -Force
        }
        Move-Item -LiteralPath $stageDir -Destination $PrecompiledKeyDir
        Write-Host "[InstallDLSS] Saved precompiled DLSS 4.5 cache ($moduleCount modules) -> $PrecompiledKeyDir"
    } finally {
        if ($acquired) {
            try { $cacheMutex.ReleaseMutex() } catch {}
        }
        $cacheMutex.Dispose()
    }
}

function Restore-PrecompiledDlssCache {
    if ($NoPrecompiledCache -or $env:TOUR_NO_DLSS_CACHE -eq '1') { return $false }
    if (!(Test-PrecompiledCacheValid)) { return $false }

    $workPlugins = Join-Path $Root 'Plugins'
    if (!(Test-AllPluginsInstalled)) { return $false }

    $cachedPlugins = Join-Path $PrecompiledKeyDir 'Plugins'
    foreach ($Name in $Plugins) {
        $srcPlugin = Join-Path $cachedPlugins $Name
        $dstPlugin = Join-Path $workPlugins $Name

        $srcBin = Join-Path $srcPlugin 'Binaries\Win64'
        $dstBin = Join-Path $dstPlugin 'Binaries\Win64'
        New-Item -ItemType Directory -Force -Path $dstBin | Out-Null
        Copy-Item -Path (Join-Path $srcBin '*') -Destination $dstBin -Recurse -Force

        $srcInc = Join-Path $srcPlugin 'Intermediate\Build\Win64\UnrealEditor\Inc'
        if (Test-Path -LiteralPath $srcInc) {
            $dstInc = Join-Path $dstPlugin 'Intermediate\Build\Win64\UnrealEditor\Inc'
            New-Item -ItemType Directory -Force -Path $dstInc | Out-Null
            Copy-Item -Path (Join-Path $srcInc '*') -Destination $dstInc -Recurse -Force
        }

        $srcDev = Join-Path $srcPlugin 'Intermediate\Build\Win64\x64\UnrealEditor\Development'
        if (Test-Path -LiteralPath $srcDev) {
            $dstDev = Join-Path $dstPlugin 'Intermediate\Build\Win64\x64\UnrealEditor\Development'
            New-Item -ItemType Directory -Force -Path $dstDev | Out-Null
            Copy-Item -Path (Join-Path $srcDev '*') -Destination $dstDev -Recurse -Force
        }
    }

    Set-PluginBuildCsPrecompiledFlag -PluginsDir $workPlugins -Enable $true
    Write-Host "[InstallDLSS] Restored precompiled DLSS 4.5 binaries from cache ($($UeInfo.Key)); skipping 91 plugin C++ compile actions."
    return $true
}

function Test-HasNvidiaGpu {
    try {
        $Adapters = Get-CimInstance -ClassName Win32_VideoController -ErrorAction Stop
        foreach ($Gpu in $Adapters) {
            if ($Gpu.Name -match 'NVIDIA' -or $Gpu.AdapterCompatibility -match 'NVIDIA') {
                return $true
            }
        }
    } catch {
        # If WMI/CIM is unavailable, do not block provisioning.
        return $true
    }
    return $false
}

function Test-ArchiveValid([string]$Path) {
    if ([string]::IsNullOrWhiteSpace($Path) -or !(Test-Path -LiteralPath $Path)) { return $false }
    for ($Attempt = 0; $Attempt -lt 2; ++$Attempt) {
        try {
            return (Get-FileHash -LiteralPath $Path -Algorithm SHA256).Hash -eq $ExpectedSha256
        } catch {
            if ($Attempt -eq 0) { Start-Sleep -Milliseconds 300 }
        }
    }
    return $false
}

# --- Fast standalone modes ---
if ($CacheStatus) {
    $cacheValid = Test-PrecompiledCacheValid
    $installed = Test-AllPluginsInstalled
    $localBins = Test-AllPluginBinariesPresent -BasePluginsDir (Join-Path $Root 'Plugins') -ExpectedBuildId $UeInfo.Changelist
    Write-Host '=== UnrealTour DLSS 4.5 Precompiled Cache Status ==='
    Write-Host "UE Version / CL      : $($UeInfo.Major).$($UeInfo.Minor).$($UeInfo.Patch) (CL $($UeInfo.Changelist))"
    Write-Host "Cache Key            : $($UeInfo.Key)"
    Write-Host "Cache Directory      : $PrecompiledKeyDir"
    Write-Host "Precompiled Cache    : $(if ($cacheValid) { 'VALID (ready for instant restore)' } else { 'EMPTY (will populate automatically on next DLSS build)' })"
    Write-Host "Worktree Plugins     : $(if ($installed) { 'INSTALLED' } else { 'NOT INSTALLED (TSR-only)' })"
    Write-Host "Worktree DLSS DLLs   : $(if ($localBins) { 'PRESENT (matching CL)' } else { 'ABSENT' })"
    exit 0
}

if ($Remove) {
    $removed = 0
    foreach ($Name in $Plugins) {
        $PluginDir = Join-Path $Root "Plugins\$Name"
        if (Test-Path -LiteralPath $PluginDir) {
            Remove-Item -Recurse -Force -LiteralPath $PluginDir
            $removed++
        }
    }
    Write-Host "[InstallDLSS] Removed $removed local NVIDIA DLSS/Streamline plugin directorie(s) from $Root\Plugins."
    exit 0
}

if ($SavePrecompiledCache) {
    try {
        Save-PrecompiledDlssCache
    } catch {
        Write-Warning "DLSS precompiled cache save skipped ($($_.Exception.Message))."
    }
    exit 0
}

if ($RestorePrecompiledCache) {
    if (!(Test-AllPluginsInstalled)) {
        throw 'Cannot restore precompiled DLSS cache before plugins are extracted. Run InstallDLSS.ps1 -Ensure first.'
    }
    $ok = Restore-PrecompiledDlssCache
    if (-not $ok) {
        Write-Warning "No valid precompiled DLSS cache found for $($UeInfo.Key); UBT will compile DLSS plugins from source."
        exit 1
    }
    exit 0
}

try {
    if ($Ensure) {
        if ($env:TOUR_NO_DLSS -eq '1') {
            Write-Host 'DLSS auto-provisioning disabled via TOUR_NO_DLSS=1 (using native TSR).'
            exit 0
        }
        if (Test-AllPluginsInstalled) {
            if (!(Test-AllPluginBinariesPresent -BasePluginsDir (Join-Path $Root 'Plugins') -ExpectedBuildId $UeInfo.Changelist)) {
                [void](Restore-PrecompiledDlssCache)
            }
            exit 0
        }
        if (!$Force -and !$Archive -and !(Test-HasNvidiaGpu)) {
            Write-Host 'No NVIDIA GPU detected; skipping optional DLSS 4.5 plugins (using native TSR).'
            exit 0
        }
    } elseif (!$Force) {
        foreach ($Name in $Plugins) {
            if (Test-Path -LiteralPath "$Root/Plugins/$Name") {
                throw "Already installed or partially present: Plugins/$Name (pass -Force to reinstall or -Ensure for idempotent check)"
            }
        }
    }

    if (!$Archive) {
        $Candidates = @(
            $SharedCacheZip,
            (Join-Path $Root "Saved\$ArchiveName"),
            (Join-Path $Root 'Saved\Nvidia.zip')
        )
        foreach ($Candidate in $Candidates) {
            if (Test-ArchiveValid $Candidate) {
                $Archive = $Candidate
                break
            }
        }
        if (!$Archive) {
            New-Item -ItemType Directory -Force $SharedCacheDir | Out-Null
            $TempZip = "$SharedCacheZip.part"
            Write-Host "Provisioning NVIDIA DLSS 4.5 UE 5.9 plugins into local cache ($SharedCacheZip)..."
            if (Get-Command curl.exe -ErrorAction SilentlyContinue) {
                & curl.exe -fsSL --retry 2 -o $TempZip $DownloadUrl
                if ($LASTEXITCODE) { throw "curl.exe failed with exit code $LASTEXITCODE" }
            } else {
                Invoke-WebRequest -UseBasicParsing -Uri $DownloadUrl -OutFile $TempZip
            }
            if (!(Test-ArchiveValid $TempZip)) {
                Remove-Item -Force $TempZip -ErrorAction SilentlyContinue
                throw 'Unexpected NVIDIA archive SHA-256. Verify the download before proceeding.'
            }
            Move-Item -Force $TempZip $SharedCacheZip
            $Archive = $SharedCacheZip
        } elseif ($Archive -ne $SharedCacheZip -and !(Test-Path -LiteralPath $SharedCacheZip)) {
            try {
                New-Item -ItemType Directory -Force $SharedCacheDir | Out-Null
                Copy-Item -LiteralPath $Archive -Destination $SharedCacheZip -Force
            } catch {
                # Non-fatal if cache seed copy fails.
            }
        }
    } elseif (!(Test-ArchiveValid $Archive)) {
        throw 'Unexpected NVIDIA archive SHA-256. Verify the download before proceeding.'
    }

    # Remove any partial plugin directories before extraction.
    foreach ($Name in $Plugins) {
        $PluginDir = Join-Path $Root "Plugins\$Name"
        if (Test-Path -LiteralPath $PluginDir) {
            Remove-Item -Recurse -Force $PluginDir
        }
    }

    Write-Host "Extracting NVIDIA DLSS 4.5 plugins from $Archive..."
    $Paths = $Plugins | ForEach-Object { "Plugins/$_/" }
    # Build UE modules locally (or restore precompiled binaries from machine cache);
    # NVIDIA bundles editor binaries for CL 60738873.
    tar.exe -xf $Archive -C $Root --exclude '*/Binaries/Win64' --exclude '*/Intermediate' --exclude '*/Binaries/ThirdParty/WinArm64' --exclude '*/Binaries/ThirdParty/Win64/[Dd]evelopment' @Paths
    if ($LASTEXITCODE) { throw 'Could not extract the NVIDIA plugins.' }
    foreach ($Name in $Plugins) {
        if (!(Test-Path -LiteralPath "$Root/Plugins/$Name/$Name.uplugin")) {
            throw "Missing plugin $Name after extraction."
        }
    }

    $restored = Restore-PrecompiledDlssCache
    if (-not $restored) {
        Set-PluginBuildCsPrecompiledFlag -PluginsDir (Join-Path $Root 'Plugins') -Enable $false
        Write-Host 'NVIDIA DLSS 4.5 plugins ready (will compile once and populate precompiled cache; local Plugins/ stays outside Git).'
    }
} catch {
    if ($Ensure) {
        Write-Warning "Optional DLSS 4.5 provisioning skipped ($($_.Exception.Message)); falling back to native TSR."
        exit 0
    }
    throw
}
