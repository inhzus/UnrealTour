# Automatic & manual provisioning for NVIDIA UE 5.9 Preview 2 DLSS 4.5 plugins.
# Called automatically by Build.cmd with -Ensure (zero-touch, idempotent, non-fatal).
# Can also be run manually with optional -Archive <zip-path> or -Force.
[CmdletBinding()]
param(
    [string]$Archive,
    [switch]$Ensure,
    [switch]$Force
)
$ErrorActionPreference = 'Stop'
$ProgressPreference = 'SilentlyContinue'

$Root = Split-Path -Parent $PSScriptRoot
$Plugins = @('DLSS', 'StreamlineCore', 'StreamlineNGXCommon', 'StreamlineDLSSG', 'StreamlineReflex')
$ArchiveName = '2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip'
$ExpectedSha256 = '774182B2ABACB536DB1E46B3B272919BF77BD4DD65D2C2C2A1142A5BDAB41576'
$DownloadUrl = "https://developer.nvidia.com/downloads/assets/gameworks/downloads/secure/dlss/ue-dlss-5.9/8.9.1/$ArchiveName"

function Test-AllPluginsInstalled {
    foreach ($Name in $Plugins) {
        if (!(Test-Path -LiteralPath "$Root/Plugins/$Name/$Name.uplugin")) { return $false }
    }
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

try {
    if ($Ensure) {
        if ($env:TOUR_NO_DLSS -eq '1') {
            Write-Host 'DLSS auto-provisioning disabled via TOUR_NO_DLSS=1 (using native TSR).'
            exit 0
        }
        if (Test-AllPluginsInstalled) {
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

    $SharedCacheDir = if ($env:LOCALAPPDATA) { Join-Path $env:LOCALAPPDATA 'UnrealTour\Cache' } else { Join-Path $Root 'Saved' }
    $SharedCacheZip = Join-Path $SharedCacheDir $ArchiveName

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
    # Build UE modules locally; NVIDIA bundles editor binaries for CL 60738873.
    tar.exe -xf $Archive -C $Root --exclude '*/Binaries/Win64' --exclude '*/Intermediate' --exclude '*/Binaries/ThirdParty/WinArm64' --exclude '*/Binaries/ThirdParty/Win64/[Dd]evelopment' @Paths
    if ($LASTEXITCODE) { throw 'Could not extract the NVIDIA plugins.' }
    foreach ($Name in $Plugins) {
        if (!(Test-Path -LiteralPath "$Root/Plugins/$Name/$Name.uplugin")) {
            throw "Missing plugin $Name after extraction."
        }
    }
    Write-Host 'NVIDIA DLSS 4.5 plugins ready (local Plugins/ stays outside Git).'
} catch {
    if ($Ensure) {
        Write-Warning "Optional DLSS 4.5 provisioning skipped ($($_.Exception.Message)); falling back to native TSR."
        exit 0
    }
    throw
}
