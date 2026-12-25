#requires -Version 5.1
# Compose side-by-side comparison sheets for the GT3 car:
# top = UnrealTour Blender studio render, bottom = real Iron Dames reference
# photo (Wikimedia Commons, CC BY-SA; cropped to 16:9).
param(
    [string]$RenderDir = (Join-Path $PSScriptRoot '..\..\Saved\GT3Vehicle\renders'),
    [string]$RefDir = (Join-Path $PSScriptRoot '..\..\Docs\GT3Vehicle\references'),
    [string]$OutDir = (Join-Path $PSScriptRoot '..\..\Docs\GT3Vehicle\comparisons')
)
$ErrorActionPreference = 'Stop'
Add-Type -AssemblyName System.Drawing

$RenderDir = (Resolve-Path -LiteralPath $RenderDir).Path
$RefDir = (Resolve-Path -LiteralPath $RefDir).Path
$null = New-Item -ItemType Directory -Force -Path $OutDir
$OutDir = (Resolve-Path -LiteralPath $OutDir).Path

$W = 1600; $H = 900; $Bar = 36
$font = New-Object System.Drawing.Font('Segoe UI', 13, [System.Drawing.FontStyle]::Bold)
$brush = [System.Drawing.Brushes]::White
$barBrush = New-Object System.Drawing.SolidBrush([System.Drawing.Color]::FromArgb(18, 20, 24))

function Draw-Fit($graphics, $image, [int]$x, [int]$y, [int]$w, [int]$h) {
    $graphics.DrawImage($image, (New-Object System.Drawing.Rectangle($x, $y, $w, $h)))
}

# name -> render file, reference file, crop (x, y, w, h) in the 1920x1440 reference, mirror, labels
$sheets = @(
    @{ name = 'side_right_vs_reference'; render = 'right_profile.jpg'; ref = 'ref_01_wgi23_02.jpg'; crop = @(210, 405, 1360, 765); mirror = $false;
       top = 'UnrealTour Blender render: right profile (Huracan GT3, Iron Dames #83; model by toddeppe, CC BY 4.0)';
       bottom = 'Track photo - Iron Dames Huracan GT3 EVO2 #83, Watkins Glen 2023 (SmackJam, Wikimedia Commons, CC BY-SA 4.0; cropped)' },
    @{ name = 'side_left_vs_reference'; render = 'left_profile.jpg'; ref = 'ref_01_wgi23_02.jpg'; crop = @(210, 405, 1360, 765); mirror = $true;
       top = 'UnrealTour Blender render: left profile (Huracan GT3, Iron Dames #83; model by toddeppe, CC BY 4.0)';
       bottom = 'Real reference (mirrored): Iron Dames Huracan GT3 EVO2 #83, Watkins Glen 2023 (SmackJam, CC BY-SA 4.0; cropped, flipped)' },
    @{ name = 'rear34_vs_reference'; render = 'rear34.jpg'; ref = 'ref_04_wgi23_07.jpg'; crop = @(494, 480, 992, 558); mirror = $false;
       top = 'UnrealTour Blender render: rear three-quarter (Huracan GT3, Iron Dames #83; model by toddeppe, CC BY 4.0)';
       bottom = 'Track photo - Iron Dames Huracan GT3 EVO2 #83, Watkins Glen 2023 (SmackJam, Wikimedia Commons, CC BY-SA 4.0; cropped)' },
    @{ name = 'rear_vs_reference'; render = 'rear.jpg'; ref = 'ref_04_wgi23_07.jpg'; crop = @(360, 437, 1136, 639); mirror = $false;
       top = 'UnrealTour Blender render: rear view (Huracan GT3, Iron Dames #83; model by toddeppe, CC BY 4.0)';
       bottom = 'Track photo - Iron Dames Huracan GT3 EVO2 #83, Watkins Glen 2023 (SmackJam, Wikimedia Commons, CC BY-SA 4.0; cropped)' },
    @{ name = 'front34_vs_reference'; render = 'front34.jpg'; ref = 'ref_03_wgi23_05.jpg'; crop = @(186, 503, 560, 315); mirror = $false;
       top = 'UnrealTour Blender render: front three-quarter (Huracan GT3, Iron Dames #83; model by toddeppe, CC BY 4.0)';
       bottom = 'Track photo - Iron Dames Huracan GT3 EVO2 #83, Watkins Glen 2023 (SmackJam, Wikimedia Commons, CC BY-SA 4.0; cropped)' }
)

foreach ($s in $sheets) {
    $renderPath = Join-Path $RenderDir $s.render
    $refPath = Join-Path $RefDir $s.ref
    if (!(Test-Path -LiteralPath $renderPath)) { throw "Missing render: $renderPath" }
    if (!(Test-Path -LiteralPath $refPath)) { throw "Missing reference: $refPath" }
    $canvas = New-Object System.Drawing.Bitmap($W, (2 * ($Bar + $H)))
    $g = [System.Drawing.Graphics]::FromImage($canvas)
    $g.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
    $g.SmoothingMode = [System.Drawing.Drawing2D.SmoothingMode]::HighQuality
    $g.TextRenderingHint = [System.Drawing.Text.TextRenderingHint]::ClearTypeGridFit
    $g.Clear([System.Drawing.Color]::FromArgb(18, 20, 24))

    $g.FillRectangle($barBrush, 0, 0, $W, $Bar)
    $g.DrawString($s.top, $font, $brush, 12, 7)
    $renderImg = [System.Drawing.Image]::FromFile($renderPath)
    try { Draw-Fit $g $renderImg 0 $Bar $W $H } finally { $renderImg.Dispose() }

    $y2 = $Bar + $H
    $g.FillRectangle($barBrush, 0, $y2, $W, $Bar)
    $g.DrawString($s.bottom, $font, $brush, 12, $y2 + 7)
    $refImg = [System.Drawing.Image]::FromFile($refPath)
    try {
        $crop = $s.crop
        if ($crop[0] + $crop[2] -gt $refImg.Width -or $crop[1] + $crop[3] -gt $refImg.Height) {
            throw "Crop outside reference bounds for $($s.name)"
        }
        if ($s.mirror) {
            $panel = New-Object System.Drawing.Bitmap($W, $H)
            $pg = [System.Drawing.Graphics]::FromImage($panel)
            $pg.InterpolationMode = [System.Drawing.Drawing2D.InterpolationMode]::HighQualityBicubic
            $srcRect = New-Object System.Drawing.Rectangle($crop[0], $crop[1], $crop[2], $crop[3])
            $dstRect = New-Object System.Drawing.Rectangle(0, 0, $W, $H)
            $pg.DrawImage($refImg, $dstRect, $srcRect, [System.Drawing.GraphicsUnit]::Pixel)
            $pg.Dispose()
            $panel.RotateFlip([System.Drawing.RotateFlipType]::RotateNoneFlipX)
            $g.DrawImage($panel, 0, $y2 + $Bar, $W, $H)
            $panel.Dispose()
        } else {
            $srcRect = New-Object System.Drawing.Rectangle($crop[0], $crop[1], $crop[2], $crop[3])
            $dstRect = New-Object System.Drawing.Rectangle(0, ($y2 + $Bar), $W, $H)
            $g.DrawImage($refImg, $dstRect, $srcRect, [System.Drawing.GraphicsUnit]::Pixel)
        }
    } finally { $refImg.Dispose() }
    $g.Dispose()
    $encoder = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq 'image/jpeg' }
    $params = New-Object System.Drawing.Imaging.EncoderParameters(1)
    $params.Param[0] = New-Object System.Drawing.Imaging.EncoderParameter([System.Drawing.Imaging.Encoder]::Quality, [long]88)
    $outPath = Join-Path $OutDir ($s.name + '.jpg')
    $canvas.Save($outPath, $encoder, $params)
    $params.Dispose()
    $canvas.Dispose()
    Write-Host "Wrote $outPath"
}
