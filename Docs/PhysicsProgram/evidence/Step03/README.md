# Step 3 driver-assist benchmark/contract — evidence index

> After-Step-3 evidence (final 400/358-column captures, DriverAssistBench PASS logs, PhysicsBench, force reports, test/gate summary) is in [`after/README.md`](after/README.md). The baseline/contract text below is the pre-Step-3 W4 index.

Step 3 (driver-assist comparison, telemetry/HUD/CLI/settings contract and
regression planning) evidence index for workstream S3-W4. This folder contains
**no large captures**; raw captures stay under git-ignored `Saved\` and the
parent worktree. It holds the compact baseline summary below and points to the
committed protocol/tooling.

## Contents

| File | What it is |
|---|---|
| `README.md` | This index: where merged-main baseline evidence lives, how Step 3 after-evidence is produced/named, and the compact baseline summary. |
| [`../../Step03-BenchmarkAndRegressionPlan.md`](../../Step03-BenchmarkAndRegressionPlan.md) | Exact before/after measurement protocol, data gaps, proposed additive telemetry/log/HUD/CLI/settings fields compatible with `orca/settings-page` @ `23ca47d`, quantitative acceptance matrix, performance/determinism budgets and rollback criteria. |
| `Tools/DriverAssistBench.py` (repo root `Tools\`) | Python 3 stdlib-only driver-assist/regression bench: `--self-test` -> `TOUR ASSIST BENCH SELF-TEST PASS (181 checks)`; normal marker `TOUR ASSIST BENCH PASS/FAIL`; `--json-out`, `--quiet`, `--strict`, `--gates`, `--baseline`, `--target`. |

## Where the merged-main baseline evidence lives

Merged baseline commit: `2dd6429a1eba4a1ebd835aa9c0ae33715037f35e` (`main` =
braking overhaul `6477b1b`/`32f3286` + Step 2 `937268b`). The workstream only
read existing evidence; no parent/other-worktree files were written.

| Evidence | Path | Notes |
|---|---|---|
| Active straight baseline 120 Hz (merged main target) | `Docs\PhysicsBaseline.json`; summary in `Docs\BrakingResults.md` §3.1-3.2, `Docs\BrakingCalibration.json` (`measured_active.straight_120Hz`) | 0–100 **2.38202 s**, 400 m **9.25365 s / 252.83071 km/h**, peak **361.8365 km/h**, 300→100 **186.02 m**, 300→0 212.92 m, 200→0 102.09 m, 100→0 **26.8965 m**. Raw captures were on the braking-overhaul worktree `Saved\BrakeOverhaul\final\straight{30,60,120,240}` (branch merged at `6477b1b`) and are **not present in this workspace**; re-capture into `Saved\PhysicsProgram\Step03\baseline\` (§3.2 of the plan) before Step 3 changes. |
| Compat straight baseline | `Docs\PhysicsBaselineCompat.json`; `Docs\BrakingResults.md` §3.6 | 0–100 2.38834 s, 400 m 9.24533 s / 253.046 km/h, peak 361.773 km/h, 300→100 236.63 m, 100→0 32.168 m. |
| Braking-overhaul telemetry/test contract | `Docs\BrakingTelemetry.md`, `Docs\BrakingTestMatrix.md`, `Docs\BrakingResults.md`, `Docs\BrakingCalibration.json` | 235 power / 193 telemetry cols on the braking branch; 48 automation tests Success/0 Fail on final `Check.cmd`; stop harness 300→100 188.07 m / 19 ABS cycles / duty 0.971 / EBD 0.705; AutoDrive **138.436 / 137.917 s**, contactLoss 0; Probe `brakeXM=62.039 m`; LapTest 261.874 s. |
| Step 1 physics loop evidence | `Docs\PhysicsProgram\Step01-BenchmarkProtocol.md`, `Step01-PhysicsLoop.md`, `Step01-NumericsResults.json`, `Step01-CodeAudit.md`; parent read-only `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1\` and `Saved\Logs\` | 35/35 editor tests at `e2bf8af`; solver avg/p99 13.3642/16.9016 us; total physics 0.0233 ms @120 Hz / 0.0464 ms @60 Hz; replay digest `8777567193938657577` / force digest `2209294801033672011`; Step 1 straight120 0–100 2.390829 s / 400 m 9.247137 s / 100→0 32.172 m; Step 1 race60 AutoDrive 145.462/145.081 s. |
| Step 2 contact/surface evidence | `Docs\PhysicsProgram\evidence\Step02\after\` (`race60-force-report.md`, `straight120-force-report.md`, `kerb_sweep.json`, `contact-sweep-report.log`, `contact-cost-report.log`, `physicsbench.json`, `README.md`); parent read-only `...\Saved\PhysicsProgram\step2\` (`ground-final`, `force-race60`, `force-straight120`, captures) | **Caveat:** parent `step2\` captures are branch `937268b` pre-braking-merge (255 power / 213 telemetry cols, AutoDrive 145.462/145.081 s, straight 120 0–100 2.390829 s / 400 m 9.247137 s / 100→0 32.172 m). They are Step 2 evidence, not the merged-main baseline. Kerb sweep: footprint 0/192 misses vs legacy 93/192 (48.44 %); C4 fixed/replay 3072/0/0; Ground 30/60/120 PASS 969/1938/3876; sampling worst impulse 0.749 % / crest 0.244 cm / skipped 0/64; contact p99 211.3/206.4/226.7 us, worst8 1699/1637/1972 us. |
| Merged schema on `2dd6429` | `Source\UnrealTour\TourPowerLog.cpp` lines 34-67, `Source\UnrealTour\TourRecording.cpp` lines 79-113 | **309 power / 267 telemetry columns** = base 181/139 + loop 22 + Step 2 patch/surface 52 + braking 54; last column `rr_abs_cycles`. Append Step 3's proposed 91-column block after `rr_abs_cycles` in both writers (400 power / 358 telemetry). |
| Settings branch contract | `git show 23ca47d:Source/UnrealTour/TourSettings.h`, `TourSettings.cpp` (`ApplyPhysics` lines 964-996), `TourSettingsTests.cpp`, `Check.cmd`, `Docs\Settings.md` | Branch `orca/settings-page` @ `23ca47d` based on `6477b1b`, not merged. Keys `[Brakes] ABS/EBD`, `[Assists] TC/ESC/Vector/Launch`; defaults `1/1/0.25/0.35/0.30/1`; maps into `BrakeControllerConfig.Abs.bEnabled`, `Ebd.bEnabled`, `AssistConfig.TcLevel/EscLevel/VectorLevel/LaunchLevel`. No CLI overrides for these yet (proposed additive flags in plan §5.5). |

## Compact baseline summary (merged `2dd6429` target, from committed docs)

| Quantity | Baseline |
|---|---:|
| Straight 120 Hz active: 0–100 / 400 m / trap / peak | 2.38202 s / 9.25365 s / 252.831 km/h / 361.837 km/h |
| Straight 120 Hz active: 300→100 / 100→0 / 300→0 / 200→0 | 186.02 m / 26.90 m / 212.92 m / 102.09 m |
| Straight 30/60/120/240: 300→100 spread / 400 m spread | 186.235/186.218/186.020/186.065 m (0.12 %) / 9.24869–9.25757 s (8.88 ms) |
| Compat straight: 0–100 / 400 m / peak / 100→0 | 2.38834 s / 9.24533 s / 361.773 km/h / 32.168 m |
| AutoDrive 2-lap 60 Hz | 138.436 s / 137.917 s, min gap 0.882/0.875 m, contactLoss 0 |
| Editor tests | 48 Success / 0 Fail on braking final (`Check.cmd` gates 27 named paths on merged main; record fresh merged count) |
| Stop harness 120 Hz: 300→100 / cycles / duty / EBD | 188.07 m / 19 / 0.971 / 0.705; 100→0 27.65 m; rate spread 0.431 % / 1.485 % |
| Ground 30/60/120 Hz / C4 fixed / C4 replay | PASS 969/1938/3876 errors=0 / 3072-0-0 / PASS 3072-0 |
| Contact p99 / worst8 (30/60/120 Hz) | 211.3/206.4/226.7 us / 1699/1637/1972 us |
| Physics loop digests | replay `8777567193938657577`, force `2209294801033672011` |
| Assist bench self-test | `TOUR ASSIST BENCH SELF-TEST PASS (181 checks)` |

## Where Step 3 after-evidence goes

Use a fresh directory per label (do not reuse `step1`/`step2`/baseline):

```text
Saved\PhysicsProgram\Step03\<label>\
  Automated.log Smoke.log Probe.log LapTest.log AutoDrive.log
  Assist.log Settings-tests.log              (after Step 3/settings tests exist)
  straight30\ straight60\ straight120\ straight240\ straight120-compat\
  straight120-abs_off\ straight120-ebd_off\ straight120-tc_off\ straight120-tc_high\
  straight120-esc_off\ straight120-esc_high\ straight120-vec_off\ straight120-vec_high\
  straight120-launch_off\ straight120-wet\
  straight-uncapped\ straight-variable\
  race60\                                   (power.csv + telemetry.csv + game.log; alignment + HUD)
  ground\matrix30\ matrix60\ matrix120\     (run.log, wheels.csv, sweep.csv)
  ground-replay\replay.log ground-replay-2\replay.log
  physicsbench.json
  driver-assist-straights.json driver-assist-race60.json driver-assist-after.json
  force-race60\report.md force-straight120\report.md
  manual-validation.log
```

Copy only small reports/JSON/marker logs into a committed
`Docs\PhysicsProgram\evidence\Step03\after\` folder if the lead wants permanent
Step 3 evidence (keep it small; leave large CSV/SVG captures under `Saved\`).
Suggested committed subset: `@README.md`, `driver-assist-after.log`/`.json`
summary, `driver-assist-straights.json`, `physicsbench.json`,
`force-race60/report.md`, `force-straight120/report.md`, `contact-cost-report.log`,
`ContactSweepBench` summary and the `TOUR ASSIST scenario/PASS` lines (no raw
captures).

Commands to reproduce baseline/after and run the bench are in
[`../../Step03-BenchmarkAndRegressionPlan.md`](../../Step03-BenchmarkAndRegressionPlan.md)
§3; quick verification:

```powershell
$py = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
& $py Tools\DriverAssistBench.py --self-test
& $py Tools\DriverAssistBench.py "Saved\PhysicsProgram\Step03\after-step3" --strict `
  --json-out "Saved\PhysicsProgram\Step03\after-step3\driver-assist-after.json"
```
