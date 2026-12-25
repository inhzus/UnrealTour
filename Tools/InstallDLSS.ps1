# Run from this checkout before Build.cmd. NVIDIA UE 5.9 Preview 2 only.
[CmdletBinding()]
param([string]$Archive)
$ErrorActionPreference = 'Stop'
$Root = Split-Path -Parent $PSScriptRoot
$Plugins = @('DLSS','StreamlineCore','StreamlineNGXCommon','StreamlineDLSSG','StreamlineReflex')
foreach ($Name in $Plugins) {
    if (Test-Path -LiteralPath "$Root/Plugins/$Name") { throw "Already installed or partially present: Plugins/$Name" }
}
if (!$Archive) {
    New-Item -ItemType Directory -Force "$Root/Saved" | Out-Null
    $Archive = "$Root/Saved/2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip"
    if (!(Test-Path -LiteralPath $Archive)) {
        Invoke-WebRequest -Uri "https://developer.nvidia.com/downloads/assets/gameworks/downloads/secure/dlss/ue-dlss-5.9/8.9.1/2026.11.24_ue5.9_preview2_dlss4.5plugin_v8.9.1_beta.zip" -OutFile $Archive
    }
}
if ((Get-FileHash -LiteralPath $Archive -Algorithm SHA256).Hash -ne '774182B2ABACB536DB1E46B3B272919BF77BD4DD65D2C2C2A1142A5BDAB41576') {
    throw 'Unexpected NVIDIA archive. Verify the download before proceeding.'
}
$Paths = $Plugins | ForEach-Object { "Plugins/$_/" }
# Build UE modules locally. NVIDIA bundles editor binaries for CL 60738873.
tar.exe -xf $Archive -C $Root --exclude '*/Binaries/Win64' --exclude '*/Intermediate' --exclude '*/Binaries/ThirdParty/WinArm64' --exclude '*/Binaries/ThirdParty/Win64/[Dd]evelopment' @Paths
if ($LASTEXITCODE) { throw 'Could not extract the NVIDIA plugins.' }
foreach ($Name in $Plugins) {
    if (!(Test-Path -LiteralPath "$Root/Plugins/$Name/$Name.uplugin")) { throw "Missing plugin $Name" }
}
