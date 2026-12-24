# Step 1 contact baseline summary (parent worktree, read-only)

Extracted on branch `orca/contact-bench` (commit before Step 2) from the
parent worktree `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul`
on branch `orca/physics-overhaul` at `e2bf8af` (Step 1 complete). The parent
worktree was not modified. Full protocol and data gaps:
[`../../Step02-BenchmarkAndRegressionPlan.md`](../../Step02-BenchmarkAndRegressionPlan.md).

## Tools and commands

```powershell
$py = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
$s = "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1"
& $py Tools\ContactSweepBench.py --self-test      # TOUR CONTACT BENCH SELF-TEST PASS
& $py Tools\ContactCostReport.py --self-test      # TOUR CONTACT COST SELF-TEST PASS
& $py Tools\ContactSweepBench.py "$s\race60"
& $py Tools\ContactSweepBench.py "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" "$s\straight120compat"
& $py Tools\ContactSweepBench.py "$s\ground2"
& $py Tools\ContactCostReport.py "$s\race60" "$s\straight30" "$s\straight60" "$s\straight120" "$s\straight240" "$s\straight120compat" "$s\ground2" "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\Logs\Automated.log" --json-out baseline-contact-cost.json
```

`ContactCostReport.py` on that Step 1 evidence set printed
`TOUR CONTACT COST PASS` (23 gates passed, 0 failed; missing: contact
`avg_us`, moving C4 replay, Check.cmd smoke/probe/lap markers from
`$s\ground2` alone, manual validation, force-graph reports — all supplied
elsewhere in the parent worktree or listed as gaps). `ContactSweepBench.py`
reported `TOUR CONTACT BENCH PASS` on `race60`, the five straight captures
and `ground2`.

## Contact CPU baseline

| Source | Rate Hz | Contact p99 us | Max us | Worst8 us | Contact frame est ms @60/@120 | Budget |
|---|---:|---:|---:|---:|---|---|
| `step1\ground2\matrix30\run.log` | 30 | 42.599 | 98.001 | 331.003 | 0.0852 / 0.0426 | PASS (<=750 / <=6000 us) |
| `step1\ground2\matrix60\run.log` | 60 | 46.100 | 119.299 | 366.502 | 0.0922 / 0.0461 | PASS |
| `step1\ground2\matrix120\run.log` | 120 | 45.598 | 146.899 | 553.999 | 0.0912 / 0.0456 | PASS |
| `step1\ground\matrix30\run.log` | 30 | 51.603 | 208.899 | 621.703 | n/a | PASS |
| `step1\ground\matrix60\run.log` | 60 | 56.498 | 26225.101 | 27000.502 | n/a | host scheduling hitch; `GROUND FAIL frames=1938 errors=1` (ground2 rerun passed) |
| Pre-Step-1 `active\ground-final\matrix30/60/120` | 30/60/120 | 47.702 / 47.199 / 51.700 | 399.802 / 114.802 / 174.601 | 602.208 / 400.901 / 438.198 | n/a | PASS |

`ContactSweepBench.py` on `step1\ground2` sweep artifacts: 3072 C4 cases
(1024 per rate), 0 misses, max travel error 2.115 mm, max impulse error
0.05807 N·s, no kerb-width/entry-exit columns. Sampling (12 rows per rate):
`skipped=0/64`, worst `impulseErrorPct=0.749 %`, worst `crestErrorCm=0.244 cm`,
`usPerWheel` 2.611..15.892. `TOUR seams and crossings samples=101610
mismatches=0 wallRejected=1`; `TOUR C4 fixed mount cases=3072 misses=0
outsideTolerance=0`; `TOUR GROUND PASS frames=969/1938/3876 errors=0`.

Pure physics (`Saved\Logs\Automated.log`, `step1\physics-loop-after.json`):
`tire_us=0.0818`, `brake_us=0.1035`, `solver_avg_us=13.3642`,
`solver_p99_us=16.9016`, `drivetrain_plus_aero_us_per_step=0.785`,
`production_step_us=1.217`, estimated total physics **0.0233 ms/frame @120 Hz
/ 0.0464 ms/frame @60 Hz** (budgets <=1.0 / <=2.0 ms).

Pre-Step-1 C4 replay (`active\c4-replay-final\replay.log`): inertia
X=867.915 Y=4920.729 Z=5611.863; 12 `TOUR C4 Chaos` rows (30/60/120 Hz x
stall 0/50/100/200, cumulative cases 256..3072, 0 failures);
`TOUR C4 replay PASS cases=3072 failures=0`. Not rerun after Step 1.

## Capture contact baseline (`step1\race60`, 17,432 rows after init row)

| Metric | Value |
|---|---|
| Support / anomalies | 100 % support on all wheels; unsupported-with-force 0; contact gaps 0; recording gaps 0; contacts mismatch 0; `loop_clamped` rows 0; max `loop_force_lag_frames` 1 |
| Max load / travel | 11,206.5 N (FL) / 0.0420 m (FL); min travel -0.0369 m (RR) |
| Ledger: `loop_normal_N` vs sum loads | p99 36.25 N, max 329.82 N (target p99 <=1 %W = 238.6 N, max <=5 %W = 1193.2 N) |
| Ledger: gravity | `loop_gravity_N=23,863.0 N`, implied g 9.8000 m/s2, spread 0.0000 N |
| Ledger: aero | down vs front+rear p99 4.465 N / max 8.120 N; drag vs `aero_drag_N` p99 5.183 N / max 7.098 N |
| Ledger: tire force sums | fx p99 250.22 N / max 1208.09 N; fy p99 280.08 N / max 519.95 N |
| Kerb/floor | `loop_kerb_N` and `loop_floor_N` are 0 on every row |
| Step 2 telemetry | patch/coverage/normal/surface/kerb-hit/drop/clamp-total columns all `not logged` |
| Whole gameplay tick | `telemetry.csv wall_ms` mean 0.548 ms, p95 1.072, p99 1.218, max 11.812 ms |
| Loop cadence | 8 substeps/callback, 2 callbacks, 16 substeps/frame, callback dt 8.3333 ms, inner 1.0417 ms |
| AutoDrive | 145.462 s / 145.081 s, `TOUR AI PASS laps=2`, maxKph 277.8, contactLoss 0 |

## Straight baseline (`step1\straight*`, 203 columns)

| Capture | Rows | 400 m s | Trap km/h | Peak km/h | 100-0 m | 200-0 m | 400 m delta vs baseline |
|---|---:|---:|---:|---:|---:|---:|---:|
| straight30 | 2,363 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | -0.003732 |
| straight60 | 4,725 | 9.244707 | 253.113 | 361.837 | 32.1706 | 125.1617 | -0.000620 |
| straight120 | 9,448 | 9.247137 | 253.067 | 361.837 | 32.1720 | 125.1738 | +0.001810 |
| straight240 | 18,895 | 9.251156 | 253.071 | 361.834 | 32.2305 | 125.2953 | +0.005829 |
| straight120compat (`physics_mode=0`) | 9,449 | 9.245328 | 253.046 | 361.773 | 32.1676 | 125.0819 | +0.000001 |
| straight-uncapped (`-benchmark`) | 2,363 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | -0.003732 (dt fixed 33.33 ms) |
| straight-variable (no `-benchmark`) | 151,191 | **9.255787** | 253.077 | 361.819 | 32.2817 | 125.4019 | **+0.010460** (over 10 ms tolerance; `PhysicsBench.py` FAIL) |

Straight ledger: normal vs sum loads max 0.002 N; implied g 9.81 (23887.35 N);
aero_down max 0.001 N; `loop_tire_fx/fy` max 0.002 N; flat closure max up
0.326 N / fwd 35.043 N; `loop_kerb_N`/`loop_floor_N` 0 everywhere;
`solver_substeps=1`, `loop_reset_epoch=0` (legacy straight path, Chaos contact
callback not exercised); max travel 0.0341..0.0348 m; max wheel load
9417.9..9656.6 N.

## Regression gate baseline

| Gate | Step 1 baseline | Source |
|---|---|---|
| Editor tests | 35/35 Success; 11/11 Check.cmd gate tests | `Saved\Logs\Automated.log` (2026.12.23-14:15) |
| Check.cmd extras | SMOKE/PROBE/LAP/AI all PASS; AI laps=2 | `Saved\Logs\{Smoke,Probe,LapTest,AutoDrive}.log` |
| Straight 30/60/120/240 + compat | all PASS; rate spread 9.561 ms; worst |d400m| 5.829 ms | `step1\straight*`, `step1\physicsbench.json` |
| AutoDrive 2-lap | 145.462 / 145.081 s, contactLoss 0, PASS | `step1\race60\game.log` |
| C4 fixed / replay | 3072/0/0 per ground run; replay (pre-Step-1) 3072/0 | `step1\ground2`, `active\c4-replay-final\replay.log` |
| Ground 30/60/120 | PASS errors=0 (passing set `ground2`) | `step1\ground2\matrix*\run.log` |
| Manual scripted | pre-Step-1 4 batches x 7 scenarios clean (rerun required) | `active\manual-validation-final.log` |
| Force graphs | Step 1 after 2/2 PASS (race60, straight120) | `Docs\PhysicsProgram\evidence\Step01\after\` |
| Physics-loop replay digests | digest 8777567193938657577 / force 2209294801033672011 identical across 7 frame patterns | `step1\physicsloop-final.log` |

Key baseline gaps for Step 2 (full list in plan §4): no per-wheel patch
samples/coverage/max height range, surface-kind distribution, contact normal,
kerb hit count or drop/clamp-total counters in telemetry; no high-speed 5 cm
kerb-width sweep capture (`loop_kerb_N`=0 on all baseline rows); `TOUR contact
cost` lacks avg/hz/callback dt/substeps; `straight-uncapped` was not truly
variable; moving C4 replay and manual validation were not rerun after Step 1;
host scheduling hitches can trip `worst8` (keep failed + rerun logs); Chaos
gravity is 9.8 while the legacy straight ledger uses 9.81.
