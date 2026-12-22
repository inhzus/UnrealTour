param(
  [string]$Root = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path,
  [string]$OutDir = 'Docs\SU7Ultra\comparisons'
)
# Compose labelled side-by-side sheets from Blender studio renders, in-game
# TourPhoto captures and web reference crops. Reference photos stay in
# Saved\SU7Ultra\refs (gitignored); only the comparison sheets and a small
# attributed reference set are copied into Docs\SU7Ultra.
Add-Type -AssemblyName System.Drawing
$ErrorActionPreference = 'Stop'
$work = Join-Path $Root 'Saved\SU7Ultra'
$render = Join-Path $work 'final_after'
$before = Join-Path $work 'before_final'
$crops = Join-Path $work 'refs\crops'
$ingBefore = Join-Path $work 'ingame_before'
$ingPrev = Join-Path $work 'ingame_after'
$ingFinal = Join-Path $work 'ingame_v2'
$out = Join-Path $Root $OutDir
New-Item -ItemType Directory -Force -Path $out | Out-Null

function New-Mirrored([string]$src, [string]$dst) {
  $img = [System.Drawing.Image]::FromFile($src)
  $img.RotateFlip([System.Drawing.RotateFlipType]::RotateNoneFlipX)
  $img.Save($dst, [System.Drawing.Imaging.ImageFormat]::Png)
  $img.Dispose()
}
$mirrorSide = Join-Path $work 'refs\crops\side_yellow_mirror.png'
New-Mirrored (Join-Path $crops 'side_yellow.png') $mirrorSide

function New-Sheet {
  param(
    [string]$FileName,
    [string]$Title,
    [object[]]$Panels,
    [int]$CellW = 800,
    [int]$ImgH = 450
  )
  $n = $Panels.Count
  $margin = 16; $gap = 12; $titleH = 54; $labelH = 34; $footH = 26
  $w = $margin * 2 + $n * $CellW + ($n - 1) * $gap
  $h = $margin * 2 + $titleH + $labelH + $ImgH + $footH
  $bmp = New-Object System.Drawing.Bitmap $w, $h
  $g = [System.Drawing.Graphics]::FromImage($bmp)
  $g.SmoothingMode = 'AntiAlias'
  $g.InterpolationMode = 'HighQualityBicubic'
  $g.PixelOffsetMode = 'HighQuality'
  $g.TextRenderingHint = 'AntiAliasGridFit'
  $g.Clear([System.Drawing.Color]::FromArgb(13, 17, 23))
  $titleFont = New-Object System.Drawing.Font('Segoe UI', 19, [System.Drawing.FontStyle]::Bold)
  $labelFont = New-Object System.Drawing.Font('Segoe UI', 11.5, [System.Drawing.FontStyle]::Bold)
  $footFont = New-Object System.Drawing.Font('Segoe UI', 9.5, [System.Drawing.FontStyle]::Regular)
  $white = [System.Drawing.Brushes]::White
  $light = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(205, 214, 224))
  $muted = New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(140, 152, 166))
  $g.DrawString($Title, $titleFont, $white, $margin, $margin - 2)
  for ($i = 0; $i -lt $n; $i++) {
    $p = $Panels[$i]
    $x0 = $margin + $i * ($CellW + $gap)
    $g.DrawString($p.Label, $labelFont, $light, $x0, $margin + $titleH - 6)
    $imgY = $margin + $titleH + $labelH
    $cell = New-Object System.Drawing.Rectangle $x0, $imgY, $CellW, $ImgH
    $g.FillRectangle((New-Object System.Drawing.SolidBrush ([System.Drawing.Color]::FromArgb(22, 27, 34))), $cell)
    if (Test-Path $p.Path) {
      $img = [System.Drawing.Image]::FromFile($p.Path)
      $scale = [Math]::Min($CellW / $img.Width, $ImgH / $img.Height)
      $dw = [int]($img.Width * $scale); $dh = [int]($img.Height * $scale)
      $dx = $x0 + [int](($CellW - $dw) / 2); $dy = $imgY + [int](($ImgH - $dh) / 2)
      $g.DrawImage($img, $dx, $dy, $dw, $dh)
      $img.Dispose()
    } else {
      $g.DrawString("MISSING: $($p.Path)", $footFont, $muted, $x0 + 8, $imgY + 8)
    }
    if ($p.Source) {
      $g.DrawString($p.Source, $footFont, $muted, $x0, $imgY + $ImgH + 4)
    }
  }
  $g.Dispose()
  $codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq 'image/jpeg' }
  $enc = New-Object System.Drawing.Imaging.EncoderParameters 1
  $enc.Param[0] = New-Object System.Drawing.Imaging.EncoderParameter ([System.Drawing.Imaging.Encoder]::Quality), ([long]92)
  $dst = Join-Path $out $FileName
  $bmp.Save($dst, $codec, $enc)
  $bmp.Dispose()
  Write-Output "sheet $FileName"
}

$refSource = 'Reference: Xiaomi SU7 Ultra official press photos (xiaomiev.com/ultra)'

# --- Fidelity versus real references ---------------------------------------
New-Sheet 'profile_left_vs_reference.jpg' 'Left side profile: Blender studio render (bottom/left) vs real Xiaomi SU7 Ultra' @(
  @{ Label = 'Blender render - left orthographic profile'; Path = (Join-Path $render 'after_left.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - left side profile (official yellow Classic press car)'; Path = (Join-Path $crops 'side_yellow.png'); Source = $refSource }
)
New-Sheet 'profile_right_vs_reference.jpg' 'Right side profile: Blender studio render vs reference (horizontally mirrored)' @(
  @{ Label = 'Blender render - right orthographic profile'; Path = (Join-Path $render 'after_right.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - right side profile (mirrored from the official left profile)'; Path = $mirrorSide; Source = $refSource }
)
New-Sheet 'front34_vs_reference.jpg' 'Front three-quarter: Blender studio render vs official press photo' @(
  @{ Label = 'Blender render - front 3/4'; Path = (Join-Path $render 'after_front34.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - front 3/4 (official silver press car)'; Path = (Join-Path $crops 'front_silver.png'); Source = $refSource }
)
New-Sheet 'rear34_vs_reference.jpg' 'Rear three-quarter: Blender studio render vs official press photo' @(
  @{ Label = 'Blender render - rear 3/4'; Path = (Join-Path $render 'after_rear34.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - rear 3/4 (official yellow Classic press car)'; Path = (Join-Path $crops 'rear34_yellow.png'); Source = $refSource }
)
New-Sheet 'front_vs_reference.jpg' 'Front view: Blender orthographic render vs official front 3/4 reference' @(
  @{ Label = 'Blender render - front orthographic'; Path = (Join-Path $render 'after_front.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - front reference (official silver press car, 3/4 angle)'; Path = (Join-Path $crops 'front_silver.png'); Source = $refSource }
)
New-Sheet 'rear_vs_reference.jpg' 'Rear view: Blender orthographic render vs official rear photo' @(
  @{ Label = 'Blender render - rear orthographic'; Path = (Join-Path $render 'after_rear.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - rear (official yellow Classic press car)'; Path = (Join-Path $crops 'wing_zoom.png'); Source = $refSource }
)
New-Sheet 'wing_vs_reference.jpg' 'Fixed rear wing detail: Blender studio render vs official press photo' @(
  @{ Label = 'Blender render - fixed carbon wing, struts and painted endplate'; Path = (Join-Path $render 'after_wing.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - fixed wing, twin triangular struts and endplate'; Path = (Join-Path $crops 'wing_zoom.png'); Source = $refSource }
)
New-Sheet 'wheel_vs_reference.jpg' 'Wheel, brake and side-skirt detail: Blender render vs official press photo' @(
  @{ Label = 'Blender render - front wheel, carbon-ceramic rotor, yellow caliper'; Path = (Join-Path $render 'after_wheel.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - front wheel, ceramic rotor, yellow caliper and pinstripe'; Path = (Join-Path $crops 'wheel_silver_zoom.png'); Source = $refSource }
)
New-Sheet 'hood_vs_reference.jpg' 'Hood detail: Blender studio render vs official dual-duct carbon-hood photo' @(
  @{ Label = 'Blender render - dual-duct hood, twin stripes and gold MI badge'; Path = (Join-Path $render 'after_front_detail.png'); Source = 'Tools/Vehicle/RenderSU7.py from Saved/SU7.blend' },
  @{ Label = 'Real car - dual-duct hood and Classic twin stripes'; Path = (Join-Path $crops 'hood_hoodvet.png'); Source = $refSource }
)

# --- Before / after progression --------------------------------------------
New-Sheet 'before_after_blender_left.jpg' 'Blender left profile - before (starting baseline) vs after' @(
  @{ Label = 'Before: baseline SU7 conversion with placeholder wing, no livery'; Path = (Join-Path $before 'before_left.png'); Source = 'Saved/SU7Ultra/before_final/before_left.png' },
  @{ Label = 'After: Ultra stance, tapered Classic livery, painted-endplate wing'; Path = (Join-Path $render 'after_left.png'); Source = 'Saved/SU7Ultra/final_after/after_left.png' }
)
New-Sheet 'before_after_blender_rear34.jpg' 'Blender rear 3/4 - before (starting baseline) vs after' @(
  @{ Label = 'Before: baseline SU7 conversion with earlier provisional wing'; Path = (Join-Path $before 'before_rear34.png'); Source = 'Saved/SU7Ultra/before_final/before_rear34.png' },
  @{ Label = 'After: fixed carbon wing with body-colour endplates, twin struts, clean carbon weave'; Path = (Join-Path $render 'after_rear34.png'); Source = 'Saved/SU7Ultra/final_after/after_rear34.png' }
)
New-Sheet 'before_after_wing_closeup.jpg' 'Fixed rear wing close-up - before vs after' @(
  @{ Label = 'Before: provisional wing with oversized endplate and coarse carbon preview'; Path = (Join-Path $before 'before_wing.png'); Source = 'Saved/SU7Ultra/before_final/before_wing.png' },
  @{ Label = 'After: forward leading edge, raised trailing edge, painted fin + carbon cap, mid-chord saddle'; Path = (Join-Path $render 'after_wing.png'); Source = 'Saved/SU7Ultra/final_after/after_wing.png' }
)
New-Sheet 'before_after_wheel.jpg' 'Front wheel detail - before vs after' @(
  @{ Label = 'Before: plain rotor, orange caliper, no pinstripe'; Path = (Join-Path $before 'before_wheel.png'); Source = 'Saved/SU7Ultra/before_final/before_wheel.png' },
  @{ Label = 'After: drilled carbon-ceramic rotor, yellow Akebono caliper, yellow rim pinstripe'; Path = (Join-Path $render 'after_wheel.png'); Source = 'Saved/SU7Ultra/final_after/after_wheel.png' }
)

# --- In-game progression (three stages) ------------------------------------
New-Sheet 'ingame_progression_left.jpg' 'In-game left profile at Silverstone - baseline vs earlier pass vs final' @(
  @{ Label = 'Before: main baseline in-game (pale paint, no livery, old wing)'; Path = (Join-Path $ingBefore 'ScreenShot00003.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_before' },
  @{ Label = 'Earlier pass: taper/livery/wing first added (paler paint)'; Path = (Join-Path $ingPrev 'ScreenShot00003.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_after' },
  @{ Label = 'Final: saturated Lightning Yellow, tapered livery, painted wing endplate'; Path = (Join-Path $ingFinal 'ingame_03.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_v2' }
) -CellW 600 -ImgH 400
New-Sheet 'ingame_progression_rear.jpg' 'In-game rear view at Silverstone - baseline vs earlier pass vs final' @(
  @{ Label = 'Before: baseline rear with provisional curved wing'; Path = (Join-Path $ingBefore 'ScreenShot00005.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_before' },
  @{ Label = 'Earlier pass: fixed wing, yellow calipers, ceramic rotors'; Path = (Join-Path $ingPrev 'ScreenShot00005.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_after' },
  @{ Label = 'Final: painted endplates, carbon tip caps, refined wing mounts'; Path = (Join-Path $ingFinal 'ingame_05.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_v2' }
) -CellW 600 -ImgH 400
New-Sheet 'ingame_progression_front.jpg' 'In-game front view at Silverstone - baseline vs earlier pass vs final' @(
  @{ Label = 'Before: baseline front'; Path = (Join-Path $ingBefore 'ScreenShot00007.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_before' },
  @{ Label = 'Earlier pass: first livery and splitter'; Path = (Join-Path $ingPrev 'ScreenShot00007.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_after' },
  @{ Label = 'Final: saturated paint, dual-duct hood, MI badge, clean plate lettering'; Path = (Join-Path $ingFinal 'ingame_07.png'); Source = 'TourPhoto, Saved/SU7Ultra/ingame_v2' }
) -CellW 600 -ImgH 400

# --- Curated deliverable copies --------------------------------------------
$rendersOut = Join-Path $Root 'Docs\SU7Ultra\renders'
$ingameOut = Join-Path $Root 'Docs\SU7Ultra\ingame'
$refsOut = Join-Path $Root 'Docs\SU7Ultra\references'
New-Item -ItemType Directory -Force -Path $rendersOut, $ingameOut, $refsOut | Out-Null
$codec = [System.Drawing.Imaging.ImageCodecInfo]::GetImageEncoders() | Where-Object { $_.MimeType -eq 'image/jpeg' }
function Save-Jpeg([string]$src, [string]$dst, [long]$quality = 90) {
  if (-not (Test-Path $src)) { Write-Output "skip missing $src"; return }
  $img = [System.Drawing.Image]::FromFile($src)
  $enc = New-Object System.Drawing.Imaging.EncoderParameters 1
  $enc.Param[0] = New-Object System.Drawing.Imaging.EncoderParameter ([System.Drawing.Imaging.Encoder]::Quality), $quality
  $img.Save($dst, $codec, $enc)
  $img.Dispose()
}
Get-ChildItem $render -Filter '*.png' | ForEach-Object { Save-Jpeg $_.FullName (Join-Path $rendersOut ($_.BaseName + '.jpg')) 90 }
$ingMap = @{
  'ingame_00.png'='00_rear_chase_hud.jpg'; 'ingame_01.png'='01_front34.jpg'; 'ingame_02.png'='02_rear34.jpg';
  'ingame_03.png'='03_left_profile.jpg'; 'ingame_04.png'='04_right_profile.jpg'; 'ingame_05.png'='05_rear.jpg';
  'ingame_06.png'='06_rear34_right.jpg'; 'ingame_07.png'='07_front.jpg'
}
foreach ($k in $ingMap.Keys) { Save-Jpeg (Join-Path $ingFinal $k) (Join-Path $ingameOut $ingMap[$k]) 90 }
foreach ($n in 'side_yellow','front_silver','rear34_yellow','wing_zoom','wheel_silver_zoom','hood_hoodvet','lights_detail','front34_silver') {
  Save-Jpeg (Join-Path $crops ($n + '.png')) (Join-Path $refsOut ($n + '.jpg')) 88
}
Write-Output 'done'
