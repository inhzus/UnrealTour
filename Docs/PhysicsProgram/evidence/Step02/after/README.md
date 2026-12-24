# Step 2 after-change contact/force evidence

Generated on the Step 2 build (`orca/physics-overhaul`) from final captures/logs under `Saved/PhysicsProgram/step2/` (untracked) and committed here as the after-change evidence subset. The parent `evidence/Step02/README.md` + `baseline-contact-cost-summary.md` are the pre-Step-2 baseline. Parent worktree files were not modified during capture generation.

## Files

| File | Source | What it shows |
|---|---|---|
| `race60-force-report.md` + 4 SVGs | `Saved/PhysicsProgram/step2/race60` (60 Hz AutoDrive 2-lap, 17,433 rows, **255 power columns**, `physics_mode=1`) | `TOUR FORCE GRAPH PASS`: schema/time cols=255 misaligned=0, force identity max 0.002 N, longitudinal p50 29.8 / p99 851.8 N, lateral p95 64.5 / p99 129.9 N, vertical p50 0.90 / p99 8.57 N, peak load 25,924 N vs m·g+down 25,552 N (+1.56%W), yaw p50 11.8 / p99 319.0 N·m, aero CdA 0.7202 / k_down 0.4914 / front 0.367, grip util 1.0; laps 145.462/145.081 s, contactLoss 0. |
| `straight120-force-report.md` + 2 SVGs | `Saved/PhysicsProgram/step2/straight120` (120 Hz straight, 9,448 rows, 255 columns) | `TOUR FORCE GRAPH PASS`: static weight check passes, longitudinal p99 37.9 N, lateral p99 0.3 N, peak load +0.18%, aero CdA 0.7200. |
| `contact-sweep-report.log` | `Tools/ContactSweepBench.py` on `kerb_sweep.json`, race60, straight30/60/120/240/compat, ground-final matrix 30/60/120 logs | **TOUR CONTACT BENCH PASS** (127 checks passed, 0 failed, 16 sources): footprint 192 cases 0 misses / 0.00%, legacy 93/192 = 48.44% misses (worst missed width 5 cm); capture column/coverage/force checks; Ground/C4/sampling checks all pass. |
| `kerb_sweep.json` | `UnrealTour.Drive.ContactFootprint` 64-phase kerb sweep JSON | 3 speeds × 64 phases × {legacy_single_ray, footprint_rectangle}; footprint 0/64 misses at 300/350/361.8 km/h; legacy 27/64 (42.2%), 32/64 (50.0%), 34/64 (53.1%). |
| `contact-cost-report.log` | `Tools/ContactCostReport.py` on final Automated.log, Probe/LapTest/AutoDrive logs, captures, physicsbench.json, ground-final | **TOUR CONTACT COST PASS** (26 checks passed, 0 failed): contact p99 211.3/206.4/226.7 µs and worst8 1699/1637/1972 µs at 30/60/120 Hz (budgets 750/6000 µs); C4 fixed/replay 3072/0; Ground PASS 969/1938/3876 frames errors=0; sampling skipped 0/impulse 0.749%/crest 0.244 cm; straight spread 9.561 ms ≤10 ms; compat pass; AutoDrive ≤146 s; 36/36 editor tests; replay digests match. |
| `physicsbench.json` | `Tools/PhysicsBench.py` final 30/60/120/240 captures | `PHYSICS BENCH PASS`; 120 Hz 0–100 2.390829 s, 400 m 9.247137 s / 253.067 km/h, peak 361.837 km/h, 100–0 32.1720 m, 200–0 125.1738 m; compat delta ≤1.2e-4. |

Final ground/C4 log summary (`Saved\PhysicsProgram\step2\ground-final.log`): matrix30/60/120 `TOUR GROUND PASS` frames=969/1938/3876 errors=0; `TOUR C4 fixed mount cases=3072 misses=0 outsideTolerance=0`; `TOUR seams and crossings samples=101610 mismatches=0 wallRejected=1`; `TOUR C4 replay PASS cases=3072 failures=0`.

## Exact commands used (from worktree root)

```powershell
$ue = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$py = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
$s  = "$PWD\Saved\PhysicsProgram\step2"
# Editor tests:
$ue "$PWD\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout -ExecCmds="Automation RunTests UnrealTour.;Quit" -TestExit="Automation Test Queue Empty" -abslog="$PWD\Saved\Logs\Automated.log"
# Straight captures 30/60/120/240 and compat (per rate):
$ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPowerLog="$s\straight120\power.csv" -abslog="$s\straight120\game.log"
# AutoDrive 2-lap capture:
$ue "$PWD\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 -TourOutput="$s\race60" -TourPowerLog="$s\race60\power.csv" -abslog="$s\race60\game.log"
# Ground/C4 matrix and C4 replay:
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$s\ground-final" -ReplayLog "$s\straight120\power.csv"
# Force graphs:
& $py Tools\ForceGraphReport.py "$s\race60" --out "$s\force-race60"
& $py Tools\ForceGraphReport.py "$s\straight120" --out "$s\force-straight120"
# Contact sweep and cost reports:
& $py Tools\ContactSweepBench.py "$s\kerb_sweep.json" "$s\race60" "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" "$s\straight120compat" "$s\ground-final\matrix30\run.log" "$s\ground-final\matrix60\run.log" "$s\ground-final\matrix120\run.log" --json-out "$s\contact-sweep-report.json"
& $py Tools\ContactCostReport.py "$PWD\Saved\Logs\Automated.log" "$PWD\Saved\Logs\Probe.log" "$PWD\Saved\Logs\LapTest.log" "$PWD\Saved\Logs\AutoDrive.log" "$s\race60" "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" "$s\straight120compat" "$s\physicsbench.json" "$s\ground-final" --json-out "$s\contact-cost-report.json"
# Kerb sweep JSON is emitted by the automation test UnrealTour.Drive.ContactFootprint to Saved/PhysicsProgram/step2/kerb_sweep.json.
```

Not-logged/tolerated items reported by the tools: sweep load/travel/entry-exit error fields in the C++ JSON (covered independently by W3 numerics), contact `avg_us` in `TOUR contact cost`, cumulative clamp/drop counters, and force-graph/manual rows in the cost report. Manual scripted regression was run separately (`Tools\ManualTrials.ps1 -Batch 14` + `Tools\TestManual.py 14`, exit 0); its CSV/logs stay under `Saved/` (not committed).
