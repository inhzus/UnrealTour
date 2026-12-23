param(
    [string]$Log,
    [switch]$Check,
    [string]$BeforeDir,
    [string]$AfterDir,
    [string]$OutMarkdown,
    [string]$JsonOut
)
# Drivetrain / aero telemetry and benchmark harness (PowerShell 7+).
#   -Log <automation.log>                 print Markdown tables of TOUR AERO / DRIVETRAIN / RIG rows
#   -Log <automation.log> -Check          validate TOUR RIG straight rows against the SU7 calibration envelope
#   -BeforeDir <dir> -AfterDir <dir>      compare two -TourStraight -TourStraightTest captures
#                                         (same checks and interpolation as Tools/TestUltra.py)
$ErrorActionPreference = 'Stop'

$Baseline = @{
    to100 = 2.388; to200 = 5.839; to300 = 13.992; to350 = 23.214
    t400 = 9.245; trap_kph = 253.05; peak_kph = 361.773
    brake100 = 32.17; brake200 = 125.08; coast350_320 = 4.885
}
$Bands = @{ to100 = .06; to200 = .10; to300 = .25; to350 = .40; t400 = .08
    trap_kph = 1.5; peak_kph = 1.0; brake100 = .6; brake200 = 2.0 }

function Get-TourRows([string]$Path) {
    $groups = [ordered]@{}
    $seen = [System.Collections.Generic.HashSet[string]]::new()
    foreach ($line in Get-Content $Path -ErrorAction Stop) {
        if ($line -notmatch 'TOUR (AERO|DRIVETRAIN|RIG|PERF)\s+(\S+)\s+(.*)$') { continue }
        $group = $Matches[1]; $sub = $Matches[2]; $rest = $Matches[3] -replace '\s*\[log\].*$',''
        if (-not $seen.Add("$group|$sub|$rest")) { continue }
        $row = [ordered]@{}
        foreach ($m in [regex]::Matches($rest, '([A-Za-z0-9_]+)=([^\s]+)')) {
            $raw = $m.Groups[2].Value
            $num = 0.0
            if ([double]::TryParse($raw, [System.Globalization.NumberStyles]::Float,
                    [System.Globalization.CultureInfo]::InvariantCulture, [ref]$num)) { $row[$m.Groups[1].Value] = $num }
            else { $row[$m.Groups[1].Value] = $raw }
        }
        if (-not $groups.Contains($group)) { $groups[$group] = [ordered]@{} }
        if (-not $groups[$group].Contains($sub)) { $groups[$group][$sub] = [System.Collections.Generic.List[object]]::new() }
        $groups[$group][$sub].Add($row)
    }
    return $groups
}

function Format-Value($v) {
    if ($v -is [double] -or $v -is [int]) {
        if ($v -eq 0) { return '0' }
        if ([math]::Abs($v) -ge 1000) { return '{0:F1}' -f $v }
        if ([math]::Abs($v) -ge 1) { return ('{0:F4}' -f $v).TrimEnd('0').TrimEnd('.') }
        return '{0:G6}' -f $v
    }
    return "$v"
}

function Write-Report([string]$Path, [string]$OutMd, [string]$Json) {
    $groups = Get-TourRows $Path
    $sb = [System.Text.StringBuilder]::new()
    [void]$sb.AppendLine("# Drivetrain and aero benchmark report")
    [void]$sb.AppendLine("")
    [void]$sb.AppendLine("Source log: ``$Path``")
    foreach ($group in @('AERO','DRIVETRAIN','RIG','PERF')) {
        if (-not $groups.Contains($group)) { continue }
        [void]$sb.AppendLine("")
        [void]$sb.AppendLine("## $group")
        foreach ($sub in $groups[$group].Keys) {
            $rows = $groups[$group][$sub]
            [void]$sb.AppendLine("")
            [void]$sb.AppendLine("### $sub ($($rows.Count) rows)")
            [void]$sb.AppendLine("")
            $keys = [System.Collections.Generic.List[string]]::new()
            foreach ($r in $rows) { foreach ($k in $r.Keys) { if (-not $keys.Contains($k)) { $keys.Add($k) } } }
            [void]$sb.AppendLine('| ' + ($keys -join ' | ') + ' |')
            [void]$sb.AppendLine('|' + ((@('---') * $keys.Count) -join '|') + '|')
            foreach ($r in $rows) {
                $cells = foreach ($k in $keys) { if ($r.Contains($k)) { Format-Value $r[$k] } else { '' } }
                [void]$sb.AppendLine('| ' + ($cells -join ' | ') + ' |')
            }
        }
    }
    $text = $sb.ToString()
    Write-Output $text
    if ($OutMd) { Set-Content -Path $OutMd -Value $text -Encoding utf8 }
    if ($Json) { $groups | ConvertTo-Json -Depth 6 | Set-Content -Path $Json -Encoding utf8 }
}

function Test-Calibration([string]$Path) {
    $groups = Get-TourRows $Path
    $rows = @($groups['RIG']['straight'])
    $ok = $true
    foreach ($r in ($rows | Sort-Object { $_['hz'] })) {
        $fails = @()
        foreach ($key in $Bands.Keys) {
            if ($r.Contains($key) -and [math]::Abs($r[$key] - $Baseline[$key]) -gt $Bands[$key]) {
                $fails += "$key=$($r[$key]) vs $($Baseline[$key])"
            }
        }
        $status = if ($fails.Count -eq 0) { 'PASS' } else { 'FAIL: ' + ($fails -join ', ') }
        if ($fails.Count -gt 0) { $ok = $false }
        Write-Output ("rig hz={0:F0} to100={1:F4} time400={2:F4} trap={3:F3} peak={4:F3} brake100={5:F3} brake200={6:F3} -> {7}" -f `
            $r['hz'], $r['to100'], $r['t400'], $r['trap_kph'], $r['peak_kph'], $r['brake100'], $r['brake200'], $status)
    }
    if (-not $ok) { exit 1 }
}

function Get-CaptureMetrics([string]$Dir) {
    $gameLog = Get-Content (Join-Path $Dir 'game.log') -Raw
    if ($gameLog -notmatch 'TOUR STRAIGHT PASS' -or $gameLog -notmatch 'TOUR drivetrain=Ultra2025') { throw "No Ultra pass in $Dir" }
    $csv = Import-Csv (Join-Path $Dir 'power.csv')
    $cols = $csv[0].PSObject.Properties.Name
    $rows = [System.Collections.Generic.List[object]]::new()
    foreach ($r in $csv) {
        $h = [ordered]@{}
        foreach ($k in $cols) { $h[$k] = [double]$r.$k }
        $rows.Add($h)
    }
    function Cross([System.Collections.Generic.List[object]]$data, [string]$field, [double]$threshold, [bool]$rising) {
        for ($i = 1; $i -lt $data.Count; $i++) {
            $a = $data[$i - 1]; $b = $data[$i]
            $hit = if ($rising) { ($a[$field] -lt $threshold) -and ($b[$field] -ge $threshold) } else { ($a[$field] -gt $threshold) -and ($b[$field] -le $threshold) }
            if ($hit) {
                $t = ($threshold - $a[$field]) / ($b[$field] - $a[$field])
                $out = @{}
                foreach ($k in $a.Keys) { $out[$k] = $a[$k] + $t * ($b[$k] - $a[$k]) }
                return $out
            }
        }
        throw "Missing crossing of $field at $threshold"
    }
    $viol = [System.Collections.Generic.List[string]]::new()
    $energy = 0.0
    for ($i = 0; $i -lt $rows.Count; $i++) {
        $r = $rows[$i]
        if ($i -gt 0) {
            $p = $rows[$i - 1]
            if ([math]::Abs($p.time_s + $p.dt_s - $r.time_s) -gt 1e-6) { $viol.Add("gap@$i") }
            if ([math]::Abs(($r.x_m - $p.x_m) - $p.vx_mps * $p.dt_s) -gt .02) { $viol.Add("disp@$i") }
        }
        $net = $r.drive_N - $r.brake_N - $r.rolling_N
        $sumfx = $r.fl_fx_N + $r.fr_fx_N + $r.rl_fx_N + $r.rr_fx_N
        if ([math]::Abs($net - $sumfx) -ge .005) { $viol.Add("fxsum@$i") }
        if ([math]::Abs($r.dc_kW - 2 - $r.drive_kW / (.97 * .928) + .8 * $r.regen_kW) -ge .001) { $viol.Add("power@$i") }
        if ($r.throttle -ne 0) {
            $shaft = ($r.front_rpm * $r.front_Nm + $r.rl_rpm * $r.rl_Nm + $r.rr_rpm * $r.rr_Nm) * [math]::PI / 30000.0
            if ([math]::Abs(.97 * $shaft - $r.drive_kW) -ge .01) { $viol.Add("shaft@$i") }
        }
        $t = $r.time_s + 1e-6
        $expT = if (($t -ge 2) -and ($t -lt 62)) { 1 } else { 0 }
        $expB = if ($t -ge 72) { 1 } else { 0 }
        if ($r.throttle -ne $expT -or $r.brake -ne $expB) { $viol.Add("sched@$i") }
        if ($r.contacts -ne 4 -or $r.front_deg -ne 0) { $viol.Add("contact@$i") }
        if ($r.dc_kW -gt $r.limit_kW + .001 -or $r.regen_kW -gt 400.001) { $viol.Add("limit@$i") }
        if ($r.front_rpm -gt 21000 -or [math]::Max($r.rl_rpm, $r.rr_rpm) -gt 27200) { $viol.Add("overspeed@$i") }
        foreach ($w in @('fl', 'fr', 'rl', 'rr')) {
            $g = $r."${w}_grip_N"; $fx = $r."${w}_fx_N"; $fy = $r."${w}_fy_N"
            if ([math]::Sqrt($fx * $fx + $fy * $fy) -gt $g + .01) { $viol.Add("grip@${i}:$w") }
        }
        $energy += $r.dc_kW * $r.dt_s / 3600.0
    }
    $last = $rows[$rows.Count - 1]
    if ([math]::Abs(.96 - $energy / 90.0 - $last.soc) -ge 1e-6) { $viol.Add("socbalance") }
    $drive = @($rows | Where-Object { $_.throttle -eq 1 })
    $start = $drive[0]
    if ([math]::Abs($start.vx_mps) -ge .01 -or [math]::Abs($start.x_m) -ge .01) { $viol.Add("start") }
    $coast = @($rows | Where-Object { $_.throttle -eq 0 -and $_.time_s -gt 61.9 -and $_.brake -eq 0 })
    $stop = @($rows | Where-Object { $_.brake -eq 1 })
    if ($stop[$stop.Count - 1].vx_mps -ge .05) { $viol.Add("notstopped") }
    foreach ($r in $coast) { if ($r.regen_N -ne 0 -or $r.drive_N -ne 0) { $viol.Add("coastpower"); break } }
    $span = @($drive | Where-Object { $_.time_s -ge 57 })
    $peak = ($rows | ForEach-Object { $_.vx_mps } | Measure-Object -Maximum).Maximum * 3.6
    $terminal = ($span | ForEach-Object { $_.vx_mps } | Measure-Object -Average).Average * 3.6
    $drift = ($rows | ForEach-Object { [math]::Abs($_.y_m - $start.y_m) } | Measure-Object -Maximum).Maximum
    $yaw = ($rows | ForEach-Object { [math]::Abs($_.yaw_rate_dps) } | Measure-Object -Maximum).Maximum
    if ($drift -ge 5 -or $yaw -ge 1) { $viol.Add("instability") }
    $at = @{}
    foreach ($v in @(100, 200, 300, 350)) { $at[$v] = Cross $drive 'vx_mps' ($v / 3.6) $true }
    $trap = Cross $drive 'x_m' ($start.x_m + 400) $true
    $b100 = Cross $stop 'vx_mps' (100 / 3.6) $false
    $b200 = Cross $stop 'vx_mps' (200 / 3.6) $false
    return [ordered]@{
        hz = [math]::Round(1 / $start.dt_s)
        to100_s = [math]::Round($at[100].time_s - $start.time_s, 4)
        to200_s = [math]::Round($at[200].time_s - $start.time_s, 4)
        to300_s = [math]::Round($at[300].time_s - $start.time_s, 4)
        to350_s = [math]::Round($at[350].time_s - $start.time_s, 4)
        time400_s = [math]::Round($trap.time_s - $start.time_s, 4)
        trap400_kph = [math]::Round($trap.vx_mps * 3.6, 3)
        peak_kph = [math]::Round($peak, 3)
        terminal_kph = [math]::Round($terminal, 3)
        brake100_m = [math]::Round($stop[$stop.Count - 1].x_m - $b100.x_m, 3)
        brake200_m = [math]::Round($stop[$stop.Count - 1].x_m - $b200.x_m, 3)
        coast10_kph = [math]::Round($stop[0].vx_mps * 3.6, 2)
        coast10_m = [math]::Round($stop[0].x_m - $coast[0].x_m, 2)
        peak_dc_kW = [math]::Round((($rows | ForEach-Object { $_.dc_kW } | Measure-Object -Maximum).Maximum), 1)
        regen_peak_kW = [math]::Round((($rows | ForEach-Object { $_.regen_kW } | Measure-Object -Maximum).Maximum), 1)
        end_soc = [math]::Round($last.soc, 6)
        drift_m = [math]::Round($drift, 3)
        yaw_dps = [math]::Round($yaw, 3)
        violations = $viol.Count
    }
}

function Compare-Captures([string]$Before, [string]$After, [string]$Json) {
    $a = Get-CaptureMetrics $Before
    $b = Get-CaptureMetrics $After
    $keys = @('hz','to100_s','to200_s','to300_s','to350_s','time400_s','trap400_kph','peak_kph',
              'terminal_kph','brake100_m','brake200_m','coast10_kph','coast10_m','peak_dc_kW','regen_peak_kW',
              'end_soc','drift_m','yaw_dps','violations')
    $lines = @('| Metric | Before | After | Delta |','|---|---:|---:|---:|')
    foreach ($k in $keys) {
        $d = $b[$k] - $a[$k]
        $lines += ('| {0} | {1} | {2} | {3:+0.######;-0.######;0} |' -f $k, $a[$k], $b[$k], $d)
    }
    $text = $lines -join "`n"
    Write-Output $text
    if ($Json) { @{ before = $a; after = $b } | ConvertTo-Json -Depth 4 | Set-Content -Path $Json -Encoding utf8 }
}

if ($Log) {
    if ($Check) { Test-Calibration $Log } else { Write-Report $Log $OutMarkdown $JsonOut }
}
if ($BeforeDir -and $AfterDir) { Compare-Captures $BeforeDir $AfterDir $JsonOut }
