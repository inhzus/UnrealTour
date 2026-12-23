param(
    [Parameter(Mandatory=$true)][string[]]$Path,
    [string]$OutFile = ''
)

# Measures 48 kHz stereo WAV renders with ffmpeg (EBU R128 loudness, true peak,
# clipping/DC stats, spectral band balance) and a small PCM reader for stereo
# correlation and peak sample deltas. Requires ffmpeg on PATH.

if (-not ('TourAudioMeter' -as [type])) {
Add-Type -TypeDefinition @'
using System;
using System.IO;
public static class TourAudioMeter
{
    public struct Stats
    {
        public double Duration, RmsL, RmsR, PeakL, PeakR, Corr, MidRms, SideRms, MaxDelta;
        public int Frames;
    }
    public static Stats Analyze(string path)
    {
        byte[] b = File.ReadAllBytes(path);
        int pos = 12; int dataOff = -1, dataLen = 0, channels = 2, rate = 48000, bits = 16;
        while (pos + 8 <= b.Length)
        {
            string id = System.Text.Encoding.ASCII.GetString(b, pos, 4);
            int len = BitConverter.ToInt32(b, pos + 4);
            if (id == "fmt ")
            {
                channels = BitConverter.ToInt16(b, pos + 10);
                rate = BitConverter.ToInt32(b, pos + 12);
                bits = BitConverter.ToInt16(b, pos + 22);
            }
            else if (id == "data") { dataOff = pos + 8; dataLen = len; break; }
            pos += 8 + len + (len & 1);
        }
        Stats s = new Stats();
        if (dataOff < 0 || channels != 2 || bits != 16) return s;
        int frames = dataLen / 4;
        int stride = dataLen / frames;
        double l2 = 0, r2 = 0, m2 = 0, s2 = 0;
        double pl = 0, pr = 0;
        int prevL = 0, prevR = 0; double md = 0;
        for (int i = 0; i < frames; ++i)
        {
            int o = dataOff + i * stride;
            double l = BitConverter.ToInt16(b, o) / 32768.0;
            double r = BitConverter.ToInt16(b, o + 2) / 32768.0;
            l2 += l * l; r2 += r * r;
            double m = 0.5 * (l + r), d = 0.5 * (l - r);
            m2 += m * m; s2 += d * d;
            double al = Math.Abs(l), ar = Math.Abs(r);
            if (al > pl) pl = al; if (ar > pr) pr = ar;
            if (i > 0)
            {
                double dl = Math.Abs((int)BitConverter.ToInt16(b, o) - prevL);
                double dr = Math.Abs((int)BitConverter.ToInt16(b, o + 2) - prevR);
                if (dl > md) md = dl; if (dr > md) md = dr;
            }
            prevL = BitConverter.ToInt16(b, o); prevR = BitConverter.ToInt16(b, o + 2);
        }
        s.Frames = frames;
        s.Duration = frames / (double)rate;
        s.RmsL = Math.Sqrt(l2 / frames); s.RmsR = Math.Sqrt(r2 / frames);
        s.PeakL = pl; s.PeakR = pr;
        s.MidRms = Math.Sqrt(m2 / frames); s.SideRms = Math.Sqrt(s2 / frames);
        s.Corr = (m2 + s2) > 0 ? (m2 - s2) / (m2 + s2) : 0;
        s.MaxDelta = md / 32768.0;
        return s;
    }
}
'@
}

$files = @()
foreach ($p in $Path) {
    if (Test-Path $p -PathType Container) { $files += Get-ChildItem $p -Filter *.wav | Sort-Object Name }
    else { $files += Get-Item $p }
}
$bands = @(
    @('sub<80','lowpass=f=80'),
    @('low80-250','highpass=f=80,lowpass=f=250'),
    @('lowmid250-1k','highpass=f=250,lowpass=f=1000'),
    @('mid1k-4k','highpass=f=1000,lowpass=f=4000'),
    @('pres4k-10k','highpass=f=4000,lowpass=f=10000'),
    @('air10k+','highpass=f=10000')
)
$octaves = @(
    @('25-50','highpass=f=25,lowpass=f=50'),
    @('50-100','highpass=f=50,lowpass=f=100'),
    @('100-200','highpass=f=100,lowpass=f=200'),
    @('200-400','highpass=f=200,lowpass=f=400'),
    @('400-800','highpass=f=400,lowpass=f=800'),
    @('800-1.6k','highpass=f=800,lowpass=f=1600'),
    @('1.6-3.2k','highpass=f=1600,lowpass=f=3200'),
    @('3.2-6.4k','highpass=f=3200,lowpass=f=6400'),
    @('6.4-12.8k','highpass=f=6400,lowpass=f=12800'),
    @('12.8k+','highpass=f=12800')
)
$lines = New-Object System.Collections.Generic.List[string]
$lines.Add('# Audio measurements (48 kHz stereo PCM16)')
$lines.Add('')
$lines.Add('| File | Dur s | LUFS | LRA LU | dBTP | RMS dBFS | Peak dBFS | DC | L/R corr | Side/Mid dB | Max delta FS |')
$lines.Add('|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|')
foreach ($f in $files) {
    $root = if ($env:UE_ROOT) { $env:UE_ROOT } else { 'C:\Program Files\Epic Games\UE_5.9' }
    $eb = ffmpeg -hide_banner -nostats -i $f.FullName -af 'ebur128=peak=true:framelog=quiet' -f null - 2>&1 | Out-String
    $I = [regex]::Match($eb, 'I:\s+(-?[\d\.]+) LUFS').Groups[1].Value
    $LRA = [regex]::Match($eb, 'LRA:\s+(-?[\d\.]+) LU').Groups[1].Value
    $TP = [regex]::Match($eb, 'Peak:\s+(-?[\d\.]+) dBFS').Groups[1].Value
    $st = ffmpeg -hide_banner -nostats -i $f.FullName -af 'astats=metadata=0:reset=0' -f null - 2>&1 | Out-String
    $rms = [regex]::Matches($st, 'RMS level dB:\s+(-?[\d\.]+)') | Select-Object -Last 1
    $pk = [regex]::Matches($st, 'Peak level dB:\s+(-?[\d\.]+)') | Select-Object -Last 1
    $dc = [regex]::Matches($st, 'DC offset:\s+(-?[\d\.]+)') | Select-Object -Last 1
    $s = [TourAudioMeter]::Analyze($f.FullName)
    $sm = if ($s.MidRms -gt 0) { [Math]::Round(20*[Math]::Log10([Math]::Max($s.SideRms, 1e-9)/$s.MidRms), 2) } else { -99 }
    $lines.Add(('| {0} | {1:F2} | {2} | {3} | {4} | {5} | {6} | {7} | {8:F3} | {9} | {10:F4} |' -f $f.Name, $s.Duration, $I, $LRA, $TP, $rms.Groups[1].Value, $pk.Groups[1].Value, $dc.Groups[1].Value, $s.Corr, $sm, $s.MaxDelta))
    $vals = @()
    foreach ($b in $bands) {
        $o = ffmpeg -hide_banner -nostats -i $f.FullName -af "$($b[1]),astats=metadata=0:reset=0" -f null - 2>&1 | Out-String
        $r = [regex]::Matches($o, 'RMS level dB:\s+(-?[\d\.]+)') | Select-Object -Last 1
        $vals += ('{0} {1}' -f $b[0], $r.Groups[1].Value)
    }
    $lines.Add(('  Bands dBFS: ' + ($vals -join ' | ')))
    $ovals = @()
    $total = [double]$rms.Groups[1].Value
    foreach ($b in $octaves) {
        $o = ffmpeg -hide_banner -nostats -i $f.FullName -af "$($b[1]),astats=metadata=0:reset=0" -f null - 2>&1 | Out-String
        $r = [regex]::Matches($o, 'RMS level dB:\s+(-?[\d\.]+)') | Select-Object -Last 1
        $ovals += ('{0} {1:F1}' -f $b[0], ([double]$r.Groups[1].Value - $total))
    }
    $lines.Add(('  Octave rel dB: ' + ($ovals -join ' | ')))
}
$text = ($lines -join "`n")
if ($OutFile) { Set-Content -Path $OutFile -Value $text -Encoding UTF8 }
$text
