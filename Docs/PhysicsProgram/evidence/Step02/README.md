# Step 2 contact geometry & surface physics — evidence index

> Baseline vs after: this folder holds the **pre-Step-2** baseline summary/protocol notes produced by the `contact-bench` worker from Step 1 captures (`e2bf8af`). The **after-Step-2** evidence (255-column force graphs, `kerb_sweep.json`, contact sweep/cost reports, physicsbench) is in [`after/`](after/README.md).

This folder is the Step 2 evidence index for workstream S2-W4 (benchmark/
tooling/regression planning). It contains **no large captures**: Step 1
captures remain read-only in the parent worktree
`C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\` and Step 1
force-graph evidence is committed under `Docs\PhysicsProgram\evidence\Step01\`.
Only a small baseline contact-cost summary is copied here.

## Contents

| File | What it is |
|---|---|
| `README.md` | This index: where baseline evidence lives, how Step 2 evidence is produced and named. |
| `baseline-contact-cost-summary.md` | Compact Step 1 (`e2bf8af`) contact baseline numbers extracted read-only from the parent worktree with `ContactCostReport.py` / `ContactSweepBench.py` (well under 150 KB). |

## Protocol and tooling

- Measurement protocol, exact commands, acceptance/regression matrix, rollback
  criteria, data gaps and proposed Step 2 telemetry/log fields:
  [`../../Step02-BenchmarkAndRegressionPlan.md`](../../Step02-BenchmarkAndRegressionPlan.md).
- Coverage/cost bench: `Tools/ContactSweepBench.py`
  (`TOUR CONTACT BENCH PASS/FAIL`, `--self-test`).
- CPU budget + regression gates + before/after: `Tools/ContactCostReport.py`
  (`TOUR CONTACT COST PASS/FAIL`, `--self-test`).

## Where the baseline Step 1 evidence lives (read-only parent worktree)

Parent root: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul`
(branch `orca/physics-overhaul`, Step 1 at `e2bf8af`).

| Evidence | Path | Notes |
|---|---|---|
| Step 1 60 Hz AutoDrive capture (203 power cols / 161 telemetry cols) | `Saved\PhysicsProgram\step1\race60\{power.csv,telemetry.csv,game.log}` | 17,433 rows; laps 145.462 / 145.081 s; `TOUR AI PASS laps=2` |
| Step 1 straight captures 30/60/120/240/compat | `Saved\PhysicsProgram\step1\straight{30,60,120,240}\`, `straight120compat\` | 203 cols; `TOUR STRAIGHT PASS`; metrics in `step1\physicsbench.json` |
| Step 1 uncapped/variable straight | `Saved\PhysicsProgram\step1\straight-uncapped\`, `straight-variable\` | uncapped logged fixed 33.3 ms dt; variable 151,191 rows, dt 0.5..37.0 ms, 400 m 9.255787 s (+10.46 ms, over 10 ms tolerance) |
| Step 1 ground/C4 matrix (passing set) | `Saved\PhysicsProgram\step1\ground2\matrix{30,60,120}\{run.log,sweep.csv}` | contact p99 42.599 / 46.100 / 45.598 us; worst8 331.003 / 366.502 / 553.999 us; C4 3072/0/0 |
| Step 1 ground matrix with host-hitch failure | `Saved\PhysicsProgram\step1\ground\matrix30\run.log` (PASS), `ground\matrix60\run.log` (FAIL, worst8 27000.502 us) | keep as documented host-jitter flake; `ground2` rerun passed |
| Step 1 Check.cmd logs (35 editor tests) | `Saved\Logs\{Automated,Smoke,Probe,LapTest,AutoDrive}.log` | `Automated.log` 35/35 Success (2026.12.23-14:15); smoke/probe/lap/AI PASS |
| Step 1 PhysicsLoop test + perf JSON | `Saved\PhysicsProgram\step1\physicsloop-final.log`, `physics-loop-after.json` | solver avg/p99 13.3642/16.9016 us; total physics 0.0233 ms @120 Hz |
| Step 1 force graphs | `Docs\PhysicsProgram\evidence\Step01\after\` (committed in this worktree), generated from `Saved\PhysicsProgram\step1\force-race60\` and `force-straight120\` | `TOUR FORCE GRAPH PASS` on race60 and straight120 |
| Pre-Step-1 baseline captures (3b23c2a) | `Saved\PhysicsOverhaul\active\{race60,straight30,straight60,straight120,straight240,straight120-compat}\` | 181 power cols; used for Step 1 before/after |
| Pre-Step-1 C4 replay determinism | `Saved\PhysicsOverhaul\active\c4-replay-final\replay.log` | `TOUR C4 replay PASS cases=3072 failures=0`; inertia X=867.915 Y=4920.729 Z=5611.863 |
| Pre-Step-1 manual scripted validation | `Saved\PhysicsOverhaul\active\manual-validation-final.log` | 4 replay batches x 7 scenarios clean (not rerun after Step 1; Step 2 must rerun) |
| Step 1 numerics (42.4 % 5 cm kerb miss at 960 Hz) | `Docs\PhysicsProgram\Step01-NumericsStudy.md`, `Step01-NumericsResults.json` | single ray 42.4 % miss at 960 Hz; chord 0.2703 m; sweep continuous >= 480 Hz |

## Where Step 2 evidence goes (created by the lead's after-change runs)

Use a fresh directory per label, e.g.
`<worktree>\Saved\PhysicsProgram\Step02\<label>\` (git-ignored `Saved/`):

```
Saved\PhysicsProgram\Step02\<label>\
  Automated.log Smoke.log Probe.log LapTest.log AutoDrive.log
  straight30\ straight60\ straight120\ straight240\ straight120-compat\
  straight-uncapped\ straight-variable\
  race60\            (power.csv + telemetry.csv + game.log)
  ground\matrix30\ matrix60\ matrix120\   (run.log, sweep.csv, wheels.csv)
  ground-replay\replay.log
  kerb-sweep\run1\kerb-sweep.json  run2\kerb-sweep.json
  manual-validation.log
  force-race60\report.md  force-straight120\report.md
  physicsbench.json  contact-sweep-*.json  contact-cost-after.json  contact-cost-before-after.json
```

Copy only small reports/JSON into a committed evidence folder if the lead
wants a permanent Step 2 evidence commit (keep it small: reports, JSON
summaries and self-test markers; leave large CSV/SVG captures under `Saved\`).
