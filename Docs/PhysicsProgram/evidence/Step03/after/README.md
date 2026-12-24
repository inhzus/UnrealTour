# Step 3 after-change driver-assist evidence

Generated on the frozen Step 3 build (`orca/physics-overhaul` based on merged main `73e332d` = Step 1 loop + GT3 braking overhaul + Step 2 contact footprint + mise tooling). Raw captures/logs remain git-ignored under `Saved\PhysicsProgram\step3\`; this folder holds the small committed after-evidence subset. Parent `evidence/Step03/README.md` is the pre-Step-3 baseline index/contract.

## Files

| File | Source | What it shows |
|---|---|---|
| `driver-assist-default.log` | `Tools/DriverAssistBench.py` on final `straight120` + `race60` | **TOUR ASSIST BENCH PASS** — 212 checks passed, 0 failed, 2 not logged, 2 not applicable, 9 info; straight 400 columns 9,296 rows: 0–100 2.382016 s, 400 m 9.253650 s, 300→100 186.0206 m, 100→0 26.8965 m (matches `Docs/PhysicsBaseline.json`); race60 400/358 columns, 16,594 rows aligned; ABS/EBD/TC/ESC/vector/launch/surface/HUD/telemetry contract gates pass. |
| `driver-assist-rates.log` | DriverAssistBench on final `straight30/60/120/240` (`--gates none`) | **PASS** — 261 checks; rate captures 0–100 2.38022/2.38069/2.38202/2.38332 s, 400 m 9.24869/9.25127/9.25365/9.25757 s, 300→100 186.243/186.216/186.021/186.068 m, 100→0 26.888/26.894/26.897/26.956 m; rate spread within 12 ms limit (compute from log/JSON). |
| `driver-assist-compat.log` | DriverAssistBench on final `straight120compat` | **PASS** — 63 checks; compat inferred `abs=False,ebd=False,tc=esc=vector=launch=0`; 0–100 2.388340 s, 400 m 9.245328 s, 300→100 236.630 m, 100→0 32.1676 m, matching `PhysicsBaselineCompat.json`. |
| `driver-assist-straight120-abs_off.log` | `-TourAbs=0` capture | **PASS** 65 checks; ABS-off 0–100 2.382016 s unchanged, 400 m 9.253650 s, **300→100 221.629 m**, **100→0 32.6672 m** (vs 186.02/26.90 ABS on); lockup observable and no ABS-active; emergent production lockup/slide coupling. |
| `driver-assist-straight120-tc_off.log` | `-TourTc=0 -TourLaunch=0` capture | **PASS** 64 checks; TC-off **0–100 2.60785 s**, **400 m 9.46908 s** (vs 2.38202/9.25365 TC on), 300→100 186.320, 100→0 26.8963; wheelspin slip/slide telemetry observed; correlation gate skipped by tool for uncontrolled TC-off spin. |
| `driver-assist-straight120-wet.log` | `-TourBrakeMode=wet` capture | **PASS** 64 checks, 1 not applicable (dry lock gate skipped on wet); 0–100 **2.92355 s**, 400 m **9.77882 s**, 300→100 **272.364 m**, 100→0 **37.9210 m**; `surface_wet_frac=1` / wet mode; `bWetMode` wired through brake-mode profile. |
| `driver-assist-straight120-drive_race.log` | `-TourDriveMode=race` capture | **PASS** 65 checks; Race preset TC 0.20/ESC 0.20/vector 0.30/launch mode 2 (pro staged): 0–100 **2.43919 s**, 400 m **9.30961 s**, 300→100 186.0206, 100→0 26.8965. |
| `physicsbench.json` | `Tools/PhysicsBench.py` final active 30/60/120/240 captures | `PHYSICS BENCH PASS`; active baseline deltas ≤0.002 s / ≤0.124 m within `Docs/PhysicsBaseline.json` tolerances. |
| `race60-force-report.md` | `Tools/ForceGraphReport.py` final 400-column race60 | `TOUR FORCE GRAPH PASS`; schema cols=400 misaligned=0 rate 60 Hz; force identity max 0.002 N; peak load 28,077.7 N vs Mg+down 27,412.7 N (+665 N, ratio 1.0243) at 108.25 s/251.1 km/h; longitudinal p99 1425.9 N, lateral p99 161.3 N, vertical p99 12.37 N; yaw/grip/aero gates pass. |
| `straight120-force-report.md` | `Tools/ForceGraphReport.py` final 400-column straight120 | `TOUR FORCE GRAPH PASS`; static weight check, force identity/peak/vertical/aero gates pass. |
| `tests-and-gates-summary.log` | Final `Check.cmd -ExistingBuild`, full automation log, `Ground/C4` final log | **53/53 editor tests Success** (50 merged-main + new `DriverAssistControl`, `DriverAssistVehicle`, `DriverAssistContract`); Smoke/Probe/Lap/AutoDrive lines; AutoDrive **138.536/138.024 s** (prior 138.436/137.917, +0.10 s within W4 acceptance +0.50 s); new test printed metrics; Ground 30/60/120 PASS frames 969/1938/3876 errors=0, C4 fixed 3072/0/0, seams 101610/0, C4 replay PASS 3072/0; contact callback p99 214.2/238.1/236.6 µs, worst8 1741.5/2171.5/2257.7 µs (budgets 750/6000 µs). |

Tool updates on top of the W4 contract (documented in [Step03-BenchmarkAndRegressionPlan.md](../../Step03-BenchmarkAndRegressionPlan.md)): DriverAssistBench now applies merged-main lag-aware skipping for the Step 1 force-lag loop ledger (`loop_aero_down_ledger`, `loop_tire_fx_ledger`, `loop_tire_fy_ledger`, same convention as main's `b33b5e1` fixes for Step 2 tools) and skips the `slip_vs_drive_torque` linear-correlation gate when TC is off (physical uncontrolled wheelspin saturates independent of speed-falling motor torque). `--self-test` remains **181 checks PASS**.

## Commands used

```powershell
$ue = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$py = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
$s  = "$PWD\Saved\PhysicsProgram\step3"
# Automation tests / Check:
$ue "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.;Quit" -TestExit="Automation Test Queue Empty" -abslog="$PWD\Saved\PhysicsProgram\step3\full-tests-final2.log"
cmd /c "Check.cmd -ExistingBuild"
# Straight captures (default, variants, compat) at 30/60/120/240:
$ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPowerLog="$s\straight120\power.csv" -abslog="$s\straight120\game.log"
# Variants: add -TourAbs=0 / -TourTc=0 -TourLaunch=0 / -TourBrakeMode=wet / -TourDriveMode=race; compat add -TourPhysicsCompat.
# AutoDrive race60:
$ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 -TourOutput="$s\race60" -TourPowerLog="$s\race60\power.csv" -abslog="$s\race60\game.log"
# Ground/C4:
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$s\ground-final" -ReplayLog "$s\straight120\power.csv"
# Validation:
& $py Tools\PhysicsBench.py "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" --json-out "$s\physicsbench.json"
& $py Tools\PhysicsBench.py "$s\straight120compat"
& $py Tools\TestUltra.py "$s\straight120"
& $py Tools\TestRacingDriver.py "$s\race60"
& $py Tools\ForceGraphReport.py "$s\race60" --out "$s\force-race60"
& $py Tools\ForceGraphReport.py "$s\straight120" --out "$s\force-straight120"
& $py Tools\DriverAssistBench.py "$s\straight120" "$s\race60" --json-out "$s\driver-assist-default.json"
& $py Tools\DriverAssistBench.py "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" --gates none --json-out "$s\driver-assist-rates.json"
& $py Tools\DriverAssistBench.py "$s\straight120compat" --gates none --json-out "$s\driver-assist-compat.json"
& $py Tools\DriverAssistBench.py "$s\straight120-abs_off" --gates none --json-out "$s\driver-assist-straight120-abs_off.json"
& $py Tools\DriverAssistBench.py "$s\straight120-tc_off" --gates none --json-out "$s\driver-assist-straight120-tc_off.json"
& $py Tools\DriverAssistBench.py "$s\straight120-wet" --gates none --json-out "$s\driver-assist-straight120-wet.json"
& $py Tools\DriverAssistBench.py "$s\straight120-drive_race" --gates none --json-out "$s\driver-assist-straight120-drive_race.json"
& $py Tools\DriverAssistBench.py --self-test
```

Note: variant captures use `--gates none` because the tool's straight-line envelope gates intentionally compare each capture against the default calibrated envelope; the default/rates/compat/active gates are covered by the default, rates and compat PASS runs. Tool JSON payloads (`driver-assist-*.json`) are under git-ignored `Saved\PhysicsProgram\step3\` (not copied here to keep the committed evidence compact); their report logs are committed in this folder. Worker numerics study (`Step03-NumericsResults.json`) is committed under `Docs/PhysicsProgram/`.
