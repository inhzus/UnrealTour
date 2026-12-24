# Step 2 Contact Geometry & Surface Physics — Benchmark and Regression Plan

Workstream S2-W4 (tooling + benchmark/regression planning) for the UnrealTour
physics program, Step 2: high-speed contact geometry and surface physics.
This document is the before/after measurement contract for Step 2: exact
commands, the measured Step 1 baseline (with exact paths), the contact data
gaps, proposed additive telemetry/log fields for the lead to implement, and
the acceptance/regression matrix with budgets and rollback criteria.

No C++ source, existing tool or existing document was edited by this
workstream. New files committed on branch `orca/contact-bench` (worktree
`C:\Users\suun\orca\workspaces\UnrealTour\contact-bench`):

- `Tools/ContactSweepBench.py` — high-speed kerb/contact coverage + contact
  cost bench for captures, logs and kerb-sweep protocol JSON/CSV; `--self-test`.
- `Tools/ContactCostReport.py` — contact CPU budget and Step 2 regression
  gate report (before/after); standalone (does not import the other tool);
  `--self-test`.
- `Docs/PhysicsProgram/Step02-BenchmarkAndRegressionPlan.md` — this plan.
- `Docs/PhysicsProgram/evidence/Step02/README.md` + small baseline summary.

Baseline (parent worktree, read-only):
`C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul` on branch
`orca/physics-overhaul` at `e2bf8af` (Step 1 complete). Pre-Step-1 captures
under `Saved\PhysicsOverhaul\` (`3b23c2a`) and Step 1 captures under
`Saved\PhysicsProgram\step1\` were read read-only; the parent worktree was not
written to.

---

## 1. Environment, tool verification and self-tests

| Item | Value |
|---|---|
| Engine | Unreal Engine 5.9, `C:\Program Files\Epic Games\UE_5.9` |
| Project | `<worktree>\UnrealTour.uproject` |
| Python | UE bundled `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe` (**3.13.17**, verified). System `python` is the Windows Store stub; `py` is not installed. Always call the bundled interpreter. |
| Dependencies | Both tools: Python 3 standard library only (`argparse`, `csv`, `json`, `math`, `re`, `sys`, `tempfile`, `pathlib`). No numpy/matplotlib. |
| Self-tests | `& $py Tools\ContactSweepBench.py --self-test` -> `TOUR CONTACT BENCH SELF-TEST PASS` (51 checks, exit 0); `& $py Tools\ContactCostReport.py --self-test` -> `TOUR CONTACT COST SELF-TEST PASS` (45 checks, exit 0). |
| Summary markers | `TOUR CONTACT BENCH PASS/FAIL` (exit 0/1); `TOUR CONTACT COST PASS/FAIL` (exit 0/1). |
| `--quiet` | Both tools print only the summary marker (useful in scripts). |
| JSON output | `--json-out <path>` writes the full structured result (sources, metrics, checks, verdicts, report text). |

Commands run for this workstream (all from the `contact-bench` worktree with
`$py` above; parent captures/logs read-only):

```powershell
& $py Tools\ContactSweepBench.py --self-test
& $py Tools\ContactCostReport.py --self-test
$s = "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1"
$p = "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsOverhaul"
# Step 1 captures / sweeps / logs (read-only)
& $py Tools\ContactSweepBench.py "$s\race60" --json-out "$env:TEMP\csb_race60.json"        # PASS
& $py Tools\ContactSweepBench.py "$s\straight30" "$s\straight60" "$s\straight120" `
   "$s\straight240" "$s\straight120compat" --json-out "$env:TEMP\csb_straights.json"    # PASS
& $py Tools\ContactSweepBench.py "$s\ground2" --json-out "$env:TEMP\csb_ground2.json"     # PASS
& $py Tools\ContactSweepBench.py "$s\ground\matrix60\run.log" --quiet                    # FAIL (host hitch, see 3.5)
& $py Tools\ContactCostReport.py "$p\active" --json-out "$env:TEMP\ccr_active.json"        # FAIL only editor_tests=34 (pre-Step-1 snapshot)
& $py Tools\ContactCostReport.py "$s\race60" "$s\straight30" "$s\straight60" "$s\straight120" `
   "$s\straight240" "$s\straight120compat" "$s\ground2" `
   "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\Logs\Automated.log" `
   --json-out "$env:TEMP\ccr_step1.json"                                                 # PASS (22 gates, 0 failed)
```

### 1.1 Tool design choices (documented)

- **Two standalone tools.** `ContactSweepBench.py` validates *contact coverage*
  (per-wheel support/load continuity, kerb/contact events, ledger consistency,
  kerb-width sweep miss rates and load/travel/entry-exit errors, plus parsed
  `TOUR contact cost`/`TOUR GROUND`/`TOUR C4` log lines).
  `ContactCostReport.py` validates *cost and acceptance gates* (contact CPU
  budgets, estimated total physics ms/frame, 35 editor tests, straight
  envelope, AutoDrive, C4/Ground, manual scripted, force graphs, before/after
  comparison). They share no import so either can be copied/run alone; both
  parse the same log grammars.
- **Tolerance of absent fields.** Missing optional or new Step 2 columns are
  printed as `not logged` and never fabricated. Absent gate evidence is
  `not logged` and tolerated by default in `ContactCostReport.py`; `--strict`
  fails when a gate category has no evidence at all. `ContactSweepBench.py`
  fails when there is no evaluable evidence or any evaluated check fails.
- **Baseline methods are informational.** In a sweep protocol JSON,
  `single_ray`, `single_probe`, `midpoint`, `legacy`, `old`, `center_ray` are
  reported with their miss rates/worst missed width but not gated; other
  methods (e.g. `footprint_sweep`) are candidates and are PASS/FAIL gated.
- **Force ledger check scope.** `loop_normal_N` vs sum of per-wheel loads,
  `loop_gravity_N` vs `mass*g`, `loop_aero_down_N` vs `aero_front_N+aero_rear_N`,
  `loop_aero_drag_N` vs `aero_drag_N`, `loop_tire_fx/fy_N` vs per-wheel force
  sums are checked on every capture. `loop_force_fwd_N`/`loop_force_up_N`
  closure is only gated on flat-attitude captures (`|pitch| <= 2 deg`,
  `|roll| <= 0.5 deg`, i.e. straight captures); on cornering captures the
  body-frame projection depends on slip/roll and is reported as
  `NOT EVALUATED (non-flat attitude)`.
- **Gravity auto-detect.** Baseline `loop_gravity_N` is `2435*9.8 = 23863.0` in
  the Chaos path (`Saved\PhysicsProgram\step1\race60`) but `2435*9.81 =
  23887.35` in the legacy straight ledger (`straight120`). The tool therefore
  reports the implied g and requires it to be constant (max deviation from
  median <= 0.05 N) and within [9.70, 9.90] m/s2 unless `--gravity` is given.
  This baseline split is recorded as a gap (§4).
- **Contact frame cost model.** `TOUR contact cost` is logged per 1/120 s Chaos
  callback (baseline `steps=3876` and `frames=969/1938/3876` at 30/60/120 Hz
  give 4/2/1 callbacks per frame; each callback runs `PlanSubsteps(120)=8`
  inner substeps at 1/960 s). `ContactCostReport.py` therefore reports:
  (1) the measured p99/worst8 as logged; (2) a conservative contact-callback
  frame estimate `p99 / callback_substeps * PlanSubsteps(rate)` (default
  callback_substeps=8 when the log does not carry `substeps=`; new logs carry
  it); (3) the full-physics estimate from `TOUR VALIDATION perf` +
  `TOUR RIG perf` using the Step 1 contract model
  `((solver_avg/8 + production_step_us) * PlanSubsteps(rate) + tire + brake)/1000`
  ms; and (4) `TOUR PERF summary physics_us` directly when the Step 2 build
  emits it. All available estimates are budget-checked against 2.0 ms @60 Hz /
  1.0 ms @120 Hz.
- **Ground matrix grouping.** A directory scan may contain historical
  experimental logs. Ground gate evaluates complete 30/60/120 Hz run sets
  (a combined console log, or `ground*/matrix{30,60,120}/run.log` group);
  a complete set with any FAIL/errors fails the gate; otherwise a complete
  PASS set is required. Older incomplete/focused runs remain in the evidence
  table.

---

## 2. Step 1 measured baseline relevant to contact (exact paths)

All paths below are in the parent worktree
`C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\`.
`$s = Saved\PhysicsProgram\step1`, `$a = Saved\PhysicsOverhaul\active`,
`$f = Saved\PhysicsOverhaul\final`, `$L = Saved\Logs`.

### 2.1 Contact tunneling / high-speed coverage (numerical baseline)

Source: `Docs\PhysicsProgram\Step01-NumericsStudy.md` (in this worktree),
`Docs\PhysicsProgram\Step01-NumericsResults.json`
(`experiment3_sampling`), and `Tools/PhysicsLoopNumerics.py`.

| Quantity at 300 km/h (83.33 m/s) | Step 1 baseline |
|---|---|
| Single center-ray travel per inner tick | 2.78 m @30 Hz, 1.39 @60, 0.694 @120, 0.347 @240, 0.0868 @960 (policy 1/960 s), 0.0434 @1920 |
| 5 cm kerb miss probability, single ray | **98.2 % @30 Hz, 42.4 % @960 Hz**, 0 % only at >= 1667 Hz (1920 Hz gives 1.152 samples mean) |
| 7.5 cm kerb miss probability, single ray | 13.6 % @960 Hz |
| 10 cm kerb, single ray | 0 % @960 Hz (1.152 samples mean) |
| Contact patch chord (static deflection) | 0.2659 m front / 0.2746 m rear, mean **0.2703 m** |
| Footprint segment sweep coverage | continuous at >= 480 Hz (18.3 cm overlap at 960 Hz; gap 0.0); gap 0.077 m @240 Hz, 0.424 m @120 Hz |
| Point-probe alternative | 3 probes @960 Hz -> 3.85 cm effective max gap; 7 probes -> 4.5 cm spacing; 2 probes leave 7.7 cm gap @960 Hz |
| W2 recommendation | footprint segment sweep per substep at 1/960 s (or >= 3 probes + interleave) |

No UnrealTour capture in the parent worktree contains a high-speed 5 cm kerb
width sweep. The existing `TOUR C4 fixed mount` `sweep.csv` uses the 1.03 m
kerb geometry on a fixed vertical mount (see §2.5), so the 42.4 % figure is
a numerical prediction that Step 2 must convert into measured sweep evidence.

### 2.2 Step 1 60 Hz AutoDrive capture (`$s\race60`, commit `e2bf8af`)

Paths: `$s\race60\{power.csv,telemetry.csv,game.log}` (203 power columns,
161 telemetry columns, 17,433 rows each incl. row 0 initialisation;
`physics_mode=1`). `ContactSweepBench.py` analysis (17,432 rows after
excluding the all-zero row 0):

| Metric | Step 1 baseline |
|---|---|
| Laps / pass marker | `TOUR AI lap=1 time=145.462 s`, `lap=2 time=145.081 s`, `TOUR AI PASS laps=2 station=0.4 m time=290.550 s`; maxKph 277.8, contactLoss 0 (`$s\race60\game.log`) |
| Loop cadence | `solver_substeps=8`, `loop_callbacks=2`, `loop_substeps_frame=16`, `loop_inner_ms=1.0417`, `loop_callback_dt_ms=8.3333`, `loop_clamped=0`, `loop_force_lag_frames=1`, `loop_reset_epoch=1` |
| Per-wheel support | 100.00 % rows supported after init for all four wheels; 0 zero-load rows after init; max load step 970.6 N (RR), max travel step 4.83 mm |
| Max vertical load / travel | **11,206.5 N** (FL) / **0.0420 m** (FL); min travel -0.0369 m (RR); min load 1072.2 N (FR) |
| Contact/gap anomalies | unsupported-with-force 0, interior contact gaps 0, recording gaps 0, contacts mismatch 0, clamp rows 0 |
| Force ledger | `loop_normal_N` vs sum loads: p99 **36.25 N**, max **329.82 N**; `loop_gravity_N` = 23,863.0 N, implied g **9.8000 m/s2**, spread 0.0000 N; `loop_aero_down_N` vs front+rear: p99 4.465 N, max 8.120 N; `loop_aero_drag_N` vs `aero_drag_N`: p99 5.183 N, max 7.098 N; `loop_tire_fx_N` vs sum fl/fr/rl/rr `fx`: p99 250.22 N, max 1208.09 N; `loop_tire_fy_N`: p99 280.08 N, max 519.95 N (outer-sample vs averaged-ledger lag) |
| Kerb/floor ledger | `loop_kerb_N` and `loop_floor_N` are **0 on all 17,432 rows** (no kerb hit/ledger force on the AI line in this capture) |
| Surface / patch / normal telemetry | **not logged** (no `fl_surface*`, `fl_patch_*`, `fl_contact_n*`, `loop_contact_samples`, `loop_contact_normal_*`, `loop_contact_drops`, `loop_clamped_total`, `loop_dropped_callbacks` columns) |
| Telemetry alignment | power/telemetry rows 17,433/17,433, max `|dt|` 1.0e-6 s; both 17,433 rows |
| `telemetry.csv wall_ms` (whole tick) | mean **0.548 ms**, p50 0.475, p95 1.072, p99 **1.218 ms**, max 11.812 ms (whole tick, not physics-only) |

### 2.3 Step 1 straight captures (`$s\straight*`)

Paths: `$s\straight30\`, `straight60\`, `straight120\`, `straight240\`,
`straight120compat\`, `straight-uncapped\`, `straight-variable\`
(`power.csv` 203 columns + `game.log`; metrics from `$s\physicsbench.json`
and verified with `Tools\PhysicsBench.py`):

| Capture | Rows | dt s | 0-100 s | 400 m s | Trap km/h | Peak km/h | 100-0 m | 200-0 m | Force ID max N | `solver_substeps` |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| straight30 | 2,363 | 0.033333 | 2.389509 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | 0.002 | 1 |
| straight60 | 4,725 | 0.016667 | 2.389808 | 9.244707 | 253.113 | 361.837 | 32.1706 | 125.1617 | 0.002 | 1 |
| straight120 | 9,448 | 0.008333 | 2.390829 | 9.247137 | 253.067 | 361.837 | 32.1720 | 125.1738 | 0.002 | 1 |
| straight240 | 18,895 | 0.004167 | 2.392066 | 9.251156 | 253.071 | 361.834 | 32.2305 | 125.2953 | 0.002 | 1 |
| straight120compat (`physics_mode=0`) | 9,449 | 0.008333 | 2.388340 | 9.245328 | 253.046 | 361.773 | 32.1676 | 125.0819 | 0.002 | 1 |
| straight-uncapped (`t.MaxFPS 0` + `-benchmark`) | 2,363 | **0.033333** | 2.389509 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | 0.002 | 1 |
| straight-variable (no `-benchmark`, `t.MaxFPS 0`) | 151,191 | **0.0005 .. 0.037033** | 2.394440 | **9.255787** (+0.010460 vs baseline, over the 0.010 s tolerance; `PhysicsBench.py` FAIL) | 253.077 | 361.819 | 32.2817 | 125.4019 | 0.002 | 1 |

Contact/ledger notes for all straight captures: `loop_normal_N` vs sum loads
max 0.002 N; `loop_gravity_N` = 23,887.35 N (implied g 9.81, spread 0);
`loop_aero_down_N` vs front+rear max 0.001 N; `loop_aero_drag_N` == `aero_drag_N`;
`loop_tire_fx/fy` == wheel sums (max 0.002 N); flat-attitude `loop_force` closure
max |up residual| 0.326 N / max |fwd residual| 35.043 N; `loop_kerb_N` and
`loop_floor_N` are **0 on every row**; `loop_clamped=0`, `loop_reset_epoch=0`
(legacy straight path is not scheduled through the Chaos callback); max travel
0.0341-0.0348 m; max wheel load 9417.9-9656.6 N; `straight-variable` max
`loop_inner_ms = 71.5692` (frame dt) and 151,191 unique `state_hash` rows.

### 2.4 Step 1 pure-physics performance (`$s\physics-loop-after.json`, `$L\Automated.log`)

`Saved\Logs\Automated.log` (Step 1 Check.cmd run at `2026.12.23-14:15`,
35/35 tests Success) and `$s\physics-loop-after.json`:

| Metric | Step 1 baseline |
|---|---|
| `TOUR VALIDATION perf` | `tire_us=0.0818`, `brake_us=0.1035`, `solver_avg_us=13.3642`, `solver_p99_us=16.9016`, `pass=1` |
| `TOUR RIG perf` | `drivetrain_plus_aero_us_per_step=0.785`, `production_step_us=1.217`, `ratio=0.65` |
| Estimated total physics | **0.0233 ms/frame @120 Hz**, **0.0464 ms/frame @60 Hz**, 0.0926 @30 Hz (Step 1 contract model) |
| Other active logs (pre-Step-1) | `$a\check-final2.log`: solver avg 12.7888 / p99 16.8011, tire 0.0810, brake 0.1068, step 1.101; `$f\check.log`: 12.4368 / 16.6036; `$a\drive-tests.log`: 12.8224 / 17.4977 |

### 2.5 Ground / kerb matrix, C4 fixed mount and replay

Paths: `$s\ground2\matrix{30,60,120}\run.log` + `sweep.csv` (Step 1 passing
set), `$s\ground\matrix{30,60}\run.log`, `$s\ground-check2.log`,
`$s\ground-check.log`; pre-Step-1: `$a\ground-final\matrix{30,60,120}\run.log`,
`$a\ground-check-final.log`, `$a\c4-replay-final\replay.log`,
`$a\c4-replay\replay.log`, `$f\ground-check.log`, `$a\check-final2.log`.

| Run (Step 1 unless noted) | Rate | Frames | `TOUR contact cost` p99 us / max us / worst8 us | `TOUR GROUND` | C4 fixed mount |
|---|---:|---:|---|---|---|
| `$s\ground2\matrix30\run.log` | 30 | 969 | 42.599 / 98.001 / 331.003 | PASS errors=0 | 3072 cases, 0 misses, 0 outside |
| `$s\ground2\matrix60\run.log` | 60 | 1938 | 46.100 / 119.299 / 366.502 | PASS errors=0 | 3072 / 0 / 0 |
| `$s\ground2\matrix120\run.log` | 120 | 3876 | 45.598 / 146.899 / 553.999 | PASS errors=0 | 3072 / 0 / 0 |
| `$s\ground\matrix30\run.log` | 30 | 969 | 51.603 / 208.899 / 621.703 | PASS errors=0 | 3072 / 0 / 0 |
| `$s\ground\matrix60\run.log` | 60 | 1938 | 56.498 / **26225.101** / **27000.502** | **FAIL frames=1938 errors=1** | 3072 / 0 / 0 (host scheduling hitch; rerun as `ground2` passed) |
| `$a\ground-final\matrix30/60/120` | 30/60/120 | 969/1938/3876 | 47.702 / 47.199 / 51.700 p99; 399.802 / 114.802 / 174.601 max; 602.208 / 400.901 / 438.198 worst8 | PASS errors=0 | 3072 / 0 / 0 |
| `$f\ground-check.log` (3 runs) | 30/60/120 | 969/1938/3876 | 46.499 / 46.600 / 44.897 p99; 133.101 / 95.103 / 183.802 max; 408.001 / 361.901 / 395.793 worst8 | PASS errors=0 | 3072 / 0 / 0 |

Common ground evidence (all passing runs): `TOUR sampling` 12 rows per run
(300/350 km/h x 15/90 deg x 30/60/120 Hz): `skipped=0/64` everywhere; worst
`impulseErrorPct=0.749 %` (350 km/h, 90 deg, 60 Hz), worst
`crestErrorCm=0.244 cm`; `UsPerWheel` range in Step 1 `ground2`: **2.611 ..
15.892 us/wheel**; `TOUR seams and crossings samples=101610 mismatches=0
wallRejected=1`; all 3 rates `TOUR GROUND PASS ... errors=0`.

C4 fixed-mount artifact format (`sweep.csv`, 3072 rows, 175,244 bytes):

```
kph,angle,side,hz,stall_ms,phase,rays,hit,peak_cm,ref_cm,positive_Ns,ref_Ns
300,15,-1,30,0,0,8,1,4.07874,4.10930,99.86767,99.87922
```
Matrix: kph {300,350} x angle {15,90} x side {-1,1} x hz {30,60,120} x
stall_ms {0,50,100,200} x phase {0..31} = 3072 cases (1024 per rate, 8 rays).
Step 1 `ground2` sweep analysis (`ContactSweepBench.py`): 0 misses
(0.00 %), max `|peak_cm-ref_cm|` **2.115 mm**, max impulse error
**0.05807 N·s** (0.0116 of the `max(5, 5 %)` tolerance), no kerb-width or
entry/exit columns.

C4 replay determinism baseline (`$a\c4-replay-final\replay.log`, read-only;
run at 30 Hz FPS against `$a\straight120\power.csv`):
`TOUR C4 reference inertia=X=867.915 Y=4920.729 Z=5611.863`;
12 `TOUR C4 Chaos hz=.. stall=.. steps=108 cases=.. failures=0` rows
(30/60/120 Hz x stall 0/50/100/200, cumulative cases 256..3072);
`TOUR C4 replay PASS cases=3072 failures=0`. The pre-Step-1 replay directory
`$a\c4-replay\` shows the same format. Note: the moving C4 replay was **not
rerun on the Step 1 build** (Step 1 doc §5.4); Step 2 must rerun it.

### 2.6 Check.cmd / editor tests, AutoDrive, manual scripted, force graphs

- **35 editor tests (Step 1):** `$L\Automated.log` (`2026.12.23-14:15:09`):
  35 `Test Completed. Result={Success}`, 0 failed; 11/11 Check.cmd named gate
  tests present (`Audio.Bench`, `Audio.Drive`, `Camera.Look`,
  `Camera.Response`, `Display.Telemetry`, `Drive.GripAndTiming`,
  `Drive.Manual`, `Drive.ProductionUltra`, `Drive.RacingPlan`,
  `Track.Circuit`, `Vehicle.Geometry`). Extras: `$L\Smoke.log`
  `TOUR SMOKE PASS contacts=4 ...`; `$L\Probe.log` `TOUR PROBE PASS ...`;
  `$L\LapTest.log` `TOUR LAP PASS time=261.505 s ...`; `$L\AutoDrive.log`
  `TOUR AI PASS laps=2 station=0.4 m time=290.550 s`. Pre-Step-1 snapshot:
  `$a\check-final2.log` 34 tests (no `PhysicsLoop`), `$f\check.log` 33.
- **AutoDrive 2-lap:** `$s\race60\game.log` 145.462 / 145.081 s, maxKph 277.8,
  contactLoss 0, PASS laps=2. Pre-Step-1 `$a\race60\game.log`: 145.460 /
  145.079 s, maxKph 277.5. Compat `$a\race60-compat` (~145.160 / 144.925 s
  from the raw lap lines, `physics_mode=0`).
- **Manual scripted:** `$a\manual-validation-final.log` (4 batches
  `replay14030/60/120/75.csv`, 7 scenarios each: keys, pad, recover, late,
  wall, pulse, advice; all clean per `Tools\TestManual.py`: keys/pad/recover/
  pulse/advice gap > 0 & walls 0; late/wall gap < 0 & walls 1). This log is
  pre-Step-1 (not rerun after Step 1); Step 2 must rerun it.
- **Force graphs:** Step 1 `TOUR FORCE GRAPH PASS` on race60 and straight120,
  committed in `Docs\PhysicsProgram\evidence\Step01\after\`
  (`race60-force-report.md`, `straight120-force-report.md`; generated from
  `$s\force-race60\` and `$s\force-straight120\`). Baseline reports are in
  `Docs\PhysicsProgram\evidence\Step01\` (pre-Step-1). Key Step 1 after
  numbers: race60 longitudinal residual p50 29.8 / p95 140.6 / p99 851.8 N,
  lateral p99 129.9 N, vertical p50 0.90 / p99 8.57 N, yaw p99 319.0 N·m,
  peak load 25,924.4 vs 25,552.4 N, CdA 0.7202 m2, k_down 0.4914; straight120
  longitudinal p99 37.9 N, lateral p99 0.3 N, peak load 27,104.0 vs 27,056.2 N,
  +0.18 %.
- **Physics-loop test:** `$s\physicsloop-final.log`: `UnrealTour.Drive.PhysicsLoop`
  Success; `TOUR LOOP policy` 30/60/120/240/480/960/1920 Hz rows; replay
  digest `8777567193938657577` / force digest `2209294801033672011` identical
  across 7 frame patterns (22..1920 frames, 1920 ticks).

---

## 3. Step 2 before/after measurement protocol

Run everything from the new Step 2 worktree root with:

```powershell
$root = (Get-Location).Path
$env:UE_ROOT = "C:\Program Files\Epic Games\UE_5.9"
$ue = "$env:UE_ROOT\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$py = "$env:UE_ROOT\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
$label = "<after-step2>"
$outRoot = "$root\Saved\PhysicsProgram\Step02\$label"   # NEW directory every run
New-Item -ItemType Directory -Force -Path $outRoot | Out-Null
```

Never overwrite the baseline directories (`e2bf8af` evidence stays in the
parent worktree and in `Docs\PhysicsProgram\evidence\Step01\`). Record the
exact command line, build commit, and a hash of each capture directory.

### 3.1 Build and editor automation

```powershell
cmd /c Build.cmd
cmd /c "Check.cmd -ExistingBuild"       # writes Saved\Logs\{Automated,Smoke,Probe,LapTest,AutoDrive}.log
# copy the logs into the evidence directory
Copy-Item Saved\Logs\Automated.log, Saved\Logs\Smoke.log, Saved\Logs\Probe.log, `
          Saved\Logs\LapTest.log, Saved\Logs\AutoDrive.log "$outRoot\"
```

Focused runs (same pattern; useful for fast iteration; full Check.cmd is
still required for the gate):

```powershell
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.Validation;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Perf-Validation.log"
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.DrivetrainStraightCalibration;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Perf-Rig.log"
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.PhysicsLoop;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\PhysicsLoop.log"
# proposed new test (see §5); must exist before Step 2 acceptance
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.ContactSampling;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\ContactSampling.log"
```

### 3.2 Straight captures: 30/60/120/240 Hz + compat + uncapped/variable

Fresh directories per run (do not reuse the parent baseline dirs):

```powershell
foreach ($fps in 30, 60, 120, 240) {
  $out = "$outRoot\straight$fps"
  New-Item -ItemType Directory -Force -Path $out | Out-Null
  & $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
    -benchmark -UseFixedTimeStep "-FPS=$fps" -TourStraight -TourStraightTest `
    "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
  if ($LASTEXITCODE -ne 0) { throw "straight$fps failed" }
  Select-String -Path "$out\game.log" -SimpleMatch "TOUR STRAIGHT PASS"
}
# compat rollback capture (same as straight120 + -TourPhysicsCompat)
$out = "$outRoot\straight120-compat"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPhysicsCompat `
  "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
if ($LASTEXITCODE -ne 0) { throw "straight120 compat failed" }
Select-String -Path "$out\game.log" -SimpleMatch "TOUR STRAIGHT PASS"
# uncapped: -benchmark form logs fixed 33 ms dt on this machine in Step 1;
# also run the variable-dt form (no -benchmark) and report dt range explicitly.
$out = "$outRoot\straight-uncapped"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark '-ExecCmds="t.MaxFPS 0"' -TourStraight -TourStraightTest `
  "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
$out = "$outRoot\straight-variable"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  '-ExecCmds="t.MaxFPS 0"' -TourStraight -TourStraightTest `
  "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
```

Analyse with the existing untouched tools and the new tools:

```powershell
& $py Tools\PhysicsBench.py "$outRoot\straight30" "$outRoot\straight60" `
  "$outRoot\straight120" "$outRoot\straight240" "$outRoot\straight120-compat" `
  --json-out "$outRoot\physicsbench.json"
foreach ($d in "straight30","straight60","straight120","straight240","straight120-compat") {
  & $py Tools\TestUltra.py "$outRoot\$d"
}
& $py Tools\ContactSweepBench.py "$outRoot\straight30" "$outRoot\straight60" `
  "$outRoot\straight120" "$outRoot\straight240" "$outRoot\straight120-compat" `
  "$outRoot\straight-uncapped" "$outRoot\straight-variable" `
  --json-out "$outRoot\contact-sweep-straights.json"
```

### 3.3 AutoDrive 2-lap race capture (60 Hz) with telemetry and power.csv

```powershell
# Script form (summary.json + telemetry.csv + game.log)
pwsh -File Tools\AutoDrive.ps1 -Laps 2 -Hz 60 -Headless -ExistingBuild `
  -Output "$outRoot\race60-script"
# Direct form with power.csv + telemetry.csv for force graphs and contact bench
$dir = "$outRoot\race60"
New-Item -ItemType Directory -Force -Path $dir | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 `
  "-TourOutput=$dir" "-TourPowerLog=$dir\power.csv" "-abslog=$dir\game.log"
if ($LASTEXITCODE -ne 0) { throw "race60 failed" }
Select-String -Path "$dir\game.log" -Pattern "TOUR AI PASS laps=2 "
& $py Tools\TestRacingDriver.py "$dir"
& $py Tools\ContactSweepBench.py "$dir" --json-out "$outRoot\contact-sweep-race60.json"
```

### 3.4 CheckGround -C4 fixed mount and C4 replay determinism

```powershell
# 30/60/120 Hz ground + kerb + C4 fixed-mount matrix (new OutputRoot)
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$outRoot\ground"
# Replay determinism against a 120 Hz powered runway seed (same script).
# Use the SAME seed as the baseline comparison and record its path:
$seed = "$root\Saved\PhysicsProgram\step1\straight120\power.csv"  # or the new after straight120; state which
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$outRoot\ground-replay" -ReplayLog $seed
# Repeat the replay once more into a second directory to compare digests:
pwsh -File Tools\Vehicle\CheckGround.ps1 -OutputRoot "$outRoot\ground-replay-2" -ReplayLog $seed
```

`CheckGround.ps1` creates `matrix30/matrix60/matrix120` under the output root
(`run.log`, `wheels.csv`, `sweep.csv`) and throws unless `TOUR GROUND PASS` is
in each log; `-ReplayLog` creates `replay.log` with `TOUR C4 reference
inertia=...`, 12 `TOUR C4 Chaos` rows and `TOUR C4 replay PASS cases=3072
failures=0`. Re-run any rate once if the only failure is a host hitch
(`worst8_us` spike) and record both the failed and the rerun log so the host
jitter is documented rather than hidden (see `$s\ground\matrix60\run.log`).

### 3.5 Kerb / contact-sweep test runs (new Step 2 evidence)

Two complementary artifacts:

1. **Existing C4 fixed mount** (already produced by §3.4): `$outRoot\ground\matrix*\sweep.csv`
   -> `& $py Tools\ContactSweepBench.py "$outRoot\ground"`.
2. **New kerb-width sweep protocol** (must be implemented by the lead; spec in
   §5.3). Proposed runner and command shape:

```powershell
# Dedicated game-mode sweep runner (proposed; -TourKerbSweep writes JSON rows)
foreach ($rep in 1, 2) {
  $dir = "$outRoot\kerb-sweep\run$rep"
  New-Item -ItemType Directory -Force -Path $dir | Out-Null
  & $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
    -benchmark -UseFixedTimeStep -FPS=120 -TourKerbSweep `
    "-TourSweepJson=$dir\kerb-sweep.json" "-TourOutput=$dir" "-abslog=$dir\sweep.log"
  if ($LASTEXITCODE -ne 0) { throw "kerb sweep run$rep failed" }
  Select-String -Path "$dir\sweep.log" -SimpleMatch "TOUR KERB PASS"
}
& $py Tools\ContactSweepBench.py "$outRoot\kerb-sweep" `
  --json-out "$outRoot\contact-sweep-kerb.json"
```

The JSON protocol must include one row per `(method, speed_kph, kerb_width_cm,
phase, rate_hz, repeat)` with `detected`, `peak_load_N`, `ref_load_N`,
`peak_travel_m`, `ref_travel_m`, `entry_s`, `exit_s`, `expected_entry_s`,
`expected_exit_s`, `digest`, `clamped`, `anomaly`, `timestamp` (exact schema in
§5.3). Minimum matrix: methods `single_ray` (baseline, informational) and
`footprint_sweep` (candidate); speeds **300, 350, 361.8 km/h**; kerb widths
**5, 7.5, 10, 15, 25, 50 cm** (include the 1.03 m real kerb as a control);
phases **0..31** (1/3840 s phase offsets as in C4); rates **30, 60, 120, 240
Hz** (outer); **2 repeats** per case with digests. Also include the 7-probe or
3-probe alternative if evaluated as a candidate. Pass target: **0 misses for
5 cm at 300 km/h** (and 350/361.8 km/h), worst missed width < 5 cm, load
error <= 10 %, travel error <= 5 mm, entry-exit error <= 1.042 ms (one 1/960 s
inner tick), 0 clamps/anomalies, repeated digests identical.

### 3.6 Manual scripted regression

```powershell
# Runs replay IDs 1000*batch+case for cases 30/60/120/75 (FPS 30/60/120/60, grip 1/1/1/0.75)
pwsh -File Tools\ManualTrials.ps1 -Batch 1
# Validate the seven scenarios per replay CSV and capture the summary table
& $py Tools\TestManual.py 1 2>&1 | Tee-Object -FilePath "$outRoot\manual-validation.log"
# Save replay CSVs if needed (they live in Saved\Manual\replay*.csv)
```

`Tools\TestManual.py` enforces: 7 scenarios per batch; keys/pad/recover/advice
clean with 2 laps and 18 turns; pulse/late/wall clean/wall rules; combined
brake+throttle demand in `late`; reaction-delay window in `advice`. Its
stdout (the `replayNNNNN.csv` + `name gap .. m peak slip .. deg walls N`
table) is parsed by `ContactCostReport.py` (`manual_scripted` gate requires
>= 4 batches x 7 scenarios clean). Do not edit `TestManual.py`.

### 3.7 Force-graph reports

```powershell
& $py Tools\ForceGraphReport.py --self-test
& $py Tools\ForceGraphReport.py "$outRoot\race60" --out "$outRoot\force-race60"
& $py Tools\ForceGraphReport.py "$outRoot\straight120" --out "$outRoot\force-straight120"
```

Expected: `TOUR FORCE GRAPH PASS` for both, with the same checks/tolerances as
Step 1 (`Docs\PhysicsProgram\Step01-BenchmarkProtocol.md` §4.5). Keep
`report.md` (the JSON/SVG can stay in `Saved\`, but both `report.md` files must
be passed to `ContactCostReport.py` or copied into the evidence folder).

### 3.8 Contact cost / regression reports (before and after)

```powershell
& $py Tools\ContactSweepBench.py --self-test
& $py Tools\ContactCostReport.py --self-test

# After-change report (all paths are under $outRoot; add $outRoot\races etc. as produced)
& $py Tools\ContactCostReport.py `
  "$outRoot\Automated.log" "$outRoot\Smoke.log" "$outRoot\Probe.log" `
  "$outRoot\LapTest.log" "$outRoot\AutoDrive.log" `
  "$outRoot\straight30" "$outRoot\straight60" "$outRoot\straight120" `
  "$outRoot\straight240" "$outRoot\straight120-compat" `
  "$outRoot\race60" "$outRoot\ground" "$outRoot\ground-replay" `
  "$outRoot\manual-validation.log" "$outRoot\force-race60\report.md" `
  "$outRoot\force-straight120\report.md" `
  --strict --json-out "$outRoot\contact-cost-after.json"

# Before/after comparison: baseline Step 1 paths (read-only parent) vs after
$step1 = "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1"
& $py Tools\ContactCostReport.py `
  --before "$step1\race60" "$step1\straight30" "$step1\straight60" "$step1\straight120" `
    "$step1\straight240" "$step1\straight120compat" "$step1\ground2" `
  --after "$outRoot\race60" "$outRoot\straight30" "$outRoot\straight60" "$outRoot\straight120" `
    "$outRoot\straight240" "$outRoot\straight120-compat" "$outRoot\ground" `
    "$outRoot\Automated.log" "$outRoot\manual-validation.log" `
    "$outRoot\force-race60\report.md" "$outRoot\force-straight120\report.md" `
  --strict --json-out "$outRoot\contact-cost-before-after.json"

# Coverage bench for the before/after captures and sweep protocol
& $py Tools\ContactSweepBench.py "$outRoot\race60" "$outRoot\straight120" `
  "$outRoot\ground" "$outRoot\kerb-sweep" --json-out "$outRoot\contact-sweep-after.json"
```

`ContactCostReport.py` also accepts `--target KEY=VALUE` overrides for
budgets/gates (e.g. `--target contact_p99_us=750,total_60_ms=2.0,
auto_lap_max_s=146.0,min_editor_tests=35,min_force_graphs=2`).

### 3.9 Minimal run order

1. `Build.cmd` and full `Check.cmd -ExistingBuild`; copy the 5 logs.
2. Focused `Drive.Validation`, `Drive.DrivetrainStraightCalibration`,
   `Drive.PhysicsLoop`, `Drive.ContactSampling` (proposed).
3. Straight captures 30/60/120/240 + compat + uncapped + variable in fresh
   dirs; `PhysicsBench.py`, `TestUltra.py`, `ContactSweepBench.py`.
4. AutoDrive 2-lap at 60 Hz with `-TourPowerLog`; `TestRacingDriver.py`,
   `ContactSweepBench.py`.
5. `CheckGround.ps1 -C4 -OutputRoot <new>` plus `-ReplayLog <seed>` twice.
6. Kerb-width sweep runs (2 repeats) -> `ContactSweepBench.py`.
7. `ManualTrials.ps1 -Batch 1` + `TestManual.py 1 | Tee-Object manual-validation.log`.
8. `ForceGraphReport.py` on race60 and straight120.
9. `ContactCostReport.py --strict` after report and before/after comparison.
10. Optional `-TourPhysicsCompat` A/B runs of steps 3-4.

---

## 4. Data gaps relevant to contact (Step 1 build)

1. **No per-wheel patch/contact sampling telemetry.** `power.csv` (203 cols)
   and `telemetry.csv` (161 cols) have no `fl_patch_*` sample count, coverage,
   swept length, min/max ground height, or chord length; `loop_contact_samples`
   does not exist. Step 2's central claim (footprint sweep) cannot be audited
   from captures without these.
2. **No contact normal telemetry.** No per-wheel `fl_contact_nx/ny/nz` and no
   `loop_contact_normal_x/y/z`; only the force ledger exists. Slope/kerb-edge
   normal work in Step 5 also needs this.
3. **No surface-kind or kerb-fraction telemetry.** `power.csv` has no
   `fl_surface` / `fl_surface_kerb_frac` / `fl_surface_grass_frac` or per-wheel
   `fl_kerb_hit`; `loop_kerb_N` and `loop_floor_N` are 0 on every row of
   `$s\race60` and every straight capture, so kerb coupling is untested by
   gameplay captures. `TourTire::ESurface` is 0 dry, 1 wet, 2 kerb, 3 grass
   (`Source\UnrealTour\Vehicle\Physics\TourTire.h`); `TourContactSim.cpp`
   classifies surface kind internally but `TourContact::FContact::SurfaceKind`
   is not written to CSV (and is -1 unless surface is active).
4. **No high-speed 5 cm kerb width sweep.** Baseline has only the numerical
   42.4 % / 98.2 % miss probabilities (`Step01-NumericsStudy.md` §7) and the
   fixed-mount C4 `sweep.csv` on the 1.03 m kerb geometry. The C4 matrix
   (kph {300,350}, angle {15,90}, side {-1,1}, hz {30,60,120}, stall
   {0,50,100,200}, phase 0..31 = 3072 cases, 8 rays) has no kerb-width or
   entry/exit columns and cannot prove 5 cm coverage.
5. **C4 log format is finite and already parsed.** Current lines:
   `TOUR C4 fixed mount cases=%d misses=%d outsideTolerance=%d`,
   `TOUR C4 Chaos hz=%d stall=%d steps=%d cases=%d failures=%d`,
   `TOUR C4 replay %s cases=%d failures=%d`,
   `TOUR C4 reference inertia=X=... Y=... Z=...`, and `sweep.csv` columns
   `kph,angle,side,hz,stall_ms,phase,rays,hit,peak_cm,ref_cm,positive_Ns,ref_Ns`.
   `TOUR C4 fixed mount`/`TOUR C4 Chaos` have no rate field on the fixed line;
   the rate is inferred from the segment command line or `frames` mapping.
6. **`TOUR contact cost` lacks avg/hz/callback dt/substeps.** Only
   `steps, evaluations, p99_us, max_us, worst8_us`. Also `steps=3876` for all
   three rates while `TOUR GROUND frames=969/1938/3876` at 30/60/120 Hz, i.e.
   the cost is per 1/120 s callback (4/2/1 callbacks per frame), not per frame;
   `ContactCostReport.py` documents this model. No clamp/dropped-callback
   counters in the line.
7. **No gameplay physics-only timing row.** `$s\race60\game.log` has no
   timing lines; `telemetry.csv wall_ms` (0.548 ms mean / 1.218 ms p99 / 11.812
   max) is the whole headless gameplay tick, not physics-only.
8. **Gravity split and init row.** Chaos captures log `loop_gravity_N=23863.0`
   (`m*9.8`), legacy straight captures log `23887.35` (`m*9.81`); row 0 of
   `race60`/`telemetry.csv` is an initialisation sample with
   `loop_substeps_frame=0`, `loop_gravity_N=0`, all wheel loads 0 and must be
   excluded from continuity/ledger checks (both new tools auto-skip/ignore it).
   `loop_clamped` row 0 is 0 but `loop_inner_ms` row 0 is 0.
9. **Straight legacy path bypasses the Chaos contact loop.** Straight captures
   log `solver_substeps=1`, `reset_epoch=0`, `loop_inner_ms=dt`, and
   `straight-uncapped` (with `-benchmark`) logged fixed `dt=0.033333` (identical
   rows to straight30, not truly uncapped); `straight-variable` (no
   `-benchmark`) logged dt 0.0005..0.037033 s and 400 m **9.255787 s**
   (+10.46 ms vs baseline, over the 10 ms tolerance). Step 2 unification must
   decide and re-baseline or fix this; keep it in the acceptance record.
10. **Host-jitter flake.** `$s\ground\matrix60\run.log` failed with
    `p99=56.498 us` but `max=26225.101 us`, `worst8=27000.502 us`,
    `TOUR GROUND FAIL frames=1938 errors=1`, while `matrix30` the same run
    passed; `$s\ground2\matrix60\run.log` rerun passed (p99 46.100, worst8
    366.502). Budgets must be evaluated on a quiet machine and failures
    re-run + recorded (both logs kept).
11. **C4 moving replay and manual validation were not rerun after Step 1.**
    `$a\c4-replay-final\replay.log` and `$a\manual-validation-final.log` are
    pre-Step-1; Step 2 must rerun both (`CheckGround.ps1 -ReplayLog`,
    `ManualTrials.ps1` + `TestManual.py`).
12. **Force graphs and perf rows are per-capture.** Step 1 after reports are
    in `Docs\PhysicsProgram\evidence\Step01\after\`; Step 2 needs fresh
    race60 + straight120 reports and a fresh `TOUR VALIDATION perf` /
    `TOUR RIG perf` / `TOUR contact cost` set.
13. **Uncapped/variable cadence.** `telemetry.csv` has `dt_ms`/`wall_ms` but no
    `fps`/actual frame-rate log; `-FPS=` is only in the command line.
14. **Column count consumers.** Step 1 added 22 `loop_*` columns (181 -> 203
    power, 139 -> 161 telemetry). Step 2 columns must be append-only after
    `loop_reset_epoch` in both `TourPowerLog.cpp` and `TourRecording.cpp` in
    the same order; existing tools (`PhysicsBench.py`, `TestUltra.py`,
    `ForceGraphReport.py`, `TestRacingDriver.py`, `PhysicsLoopBench.py`, and
    both new tools) tolerate extra trailing columns.

---

## 5. Proposed additive Step 2 telemetry and log lines (for the lead)

All names below are **proposals for the lead to implement**; this workstream
edited no C++. Keep them append-only, deterministic, and documented in the
same commit as the code.

### 5.1 New `power.csv` and `telemetry.csv` columns (appended after `loop_reset_epoch`)

Append the identical block, in this exact order, to both
`Source\UnrealTour\TourPowerLog.cpp` (`BeginPowerLog` column string and
`SamplePower` row format) and `Source\UnrealTour\TourRecording.cpp` (telemetry
header and row). `{w}` in `{fl,fr,rl,rr}`, loop order FL, FR, RL, RR, then loop
aggregates.

| # (per wheel) | Column | Format | Meaning / unit |
|---:|---|---|---|
| 1 | `{w}_supported` | `%d` | 1 if the wheel had contact support in at least one inner substep of the frame; else 0 |
| 2 | `{w}_patch_samples` | `%d` | number of height/contact evaluations for this wheel in the frame (sum over substeps/probes) |
| 3 | `{w}_patch_len_m` | `%.5f` | wheel contact patch chord length used for the sweep (m, ~0.270 m static) |
| 4 | `{w}_patch_sweep_m` | `%.5f` | swept footprint distance covered this frame: frame travel + patch chord (m) |
| 5 | `{w}_patch_coverage` | `%.4f` | fraction 0..1 of the frame travel interval covered by sampled footprint segments (1.0000 = no gap) |
| 6 | `{w}_patch_h_min_m` | `%.5f` | minimum ground height sampled across the footprint this frame (m, world Z) |
| 7 | `{w}_patch_h_max_m` | `%.5f` | maximum ground height sampled across the footprint this frame (m, world Z) |
| 8 | `{w}_surface` | `%d` | wheel surface kind at end of frame: -1 unsupported, 0 DryAsphalt, 1 WetAsphalt, 2 Kerb, 3 Grass |
| 9 | `{w}_surface_kerb_frac` | `%.4f` | fraction 0..1 of the wheel's contact samples this frame on kerb |
| 10 | `{w}_surface_grass_frac` | `%.4f` | fraction 0..1 of the wheel's contact samples this frame on grass |
| 11 | `{w}_contact_nx` | `%.5f` | unit ground/contact normal X in world frame (flat road 0,0,1; fallback 0,0,1) |
| 12 | `{w}_contact_ny` | `%.5f` | unit ground/contact normal Y, world frame |
| 13 | `{w}_contact_nz` | `%.5f` | unit ground/contact normal Z, world frame |
| 14 | `{w}_kerb_hit` | `%d` | 1 if this wheel entered kerb contact during the frame (edge event), else 0 |
| 15 | `{w}_kerb_N` | `%.3f` | vertical kerb rumble force applied on this wheel this frame (N, same sign/meaning as the `loop_kerb_N` contribution) |

Loop aggregate columns (after the 4 x 15 per-wheel columns):

| # | Column | Format | Meaning / unit |
|---:|---|---|---|
| 1 | `loop_contact_samples` | `%d` | total contact height evaluations for all four wheels in the frame |
| 2 | `loop_contact_normal_x` | `%.5f` | load-weighted mean contact normal X, world frame |
| 3 | `loop_contact_normal_y` | `%.5f` | load-weighted mean contact normal Y, world frame |
| 4 | `loop_contact_normal_z` | `%.5f` | load-weighted mean contact normal Z, world frame |
| 5 | `loop_kerb_hits` | `%d` | sum of `{w}_kerb_hit` in the frame (kerb entry events) |
| 6 | `loop_kerb_hits_total` | `%llu` | cumulative kerb entry events since `loop_reset_epoch` change |
| 7 | `loop_contact_drops` | `%d` | supported -> unsupported transitions across wheel-substeps in the frame |
| 8 | `loop_contact_drops_total` | `%llu` | cumulative contact drops since reset epoch |
| 9 | `loop_unsupported_force` | `%d` | wheel-substeps in the frame with nonzero force and no support (must be 0) |
| 10 | `loop_sweep_m` | `%.4f` | total swept footprint length across the four wheels in the frame (m) |
| 11 | `loop_clamped_total` | `%llu` | cumulative clamped frames/packets since reset epoch |
| 12 | `loop_dropped_callbacks` | `%d` | stale-epoch/dropped callback packets in the frame |
| 13 | `loop_dropped_callbacks_total` | `%llu` | cumulative dropped callback packets since reset epoch |

Total: 4 x 15 + 13 = **73 appended columns** -> 276 `power.csv` columns and
234 `telemetry.csv` columns (Step 1: 203 / 161). Exact appended header block
(one line, keep this order):

```
,fl_supported,fl_patch_samples,fl_patch_len_m,fl_patch_sweep_m,fl_patch_coverage,fl_patch_h_min_m,fl_patch_h_max_m,fl_surface,fl_surface_kerb_frac,fl_surface_grass_frac,fl_contact_nx,fl_contact_ny,fl_contact_nz,fl_kerb_hit,fl_kerb_N,fr_supported,fr_patch_samples,fr_patch_len_m,fr_patch_sweep_m,fr_patch_coverage,fr_patch_h_min_m,fr_patch_h_max_m,fr_surface,fr_surface_kerb_frac,fr_surface_grass_frac,fr_contact_nx,fr_contact_ny,fr_contact_nz,fr_kerb_hit,fr_kerb_N,rl_supported,rl_patch_samples,rl_patch_len_m,rl_patch_sweep_m,rl_patch_coverage,rl_patch_h_min_m,rl_patch_h_max_m,rl_surface,rl_surface_kerb_frac,rl_surface_grass_frac,rl_contact_nx,rl_contact_ny,rl_contact_nz,rl_kerb_hit,rl_kerb_N,rr_supported,rr_patch_samples,rr_patch_len_m,rr_patch_sweep_m,rr_patch_coverage,rr_patch_h_min_m,rr_patch_h_max_m,rr_surface,rr_surface_kerb_frac,rr_surface_grass_frac,rr_contact_nx,rr_contact_ny,rr_contact_nz,rr_kerb_hit,rr_kerb_N,loop_contact_samples,loop_contact_normal_x,loop_contact_normal_y,loop_contact_normal_z,loop_kerb_hits,loop_kerb_hits_total,loop_contact_drops,loop_contact_drops_total,loop_unsupported_force,loop_sweep_m,loop_clamped_total,loop_dropped_callbacks,loop_dropped_callbacks_total
```

Data source hooks (lead): collect per-wheel frame aggregates in
`TourContact::SolveClassified` (`FPoint` samples already carry `Supported`,
`Travel`, `Ground`; `Result.Tires[I].SurfaceKind` is already computed) and
store in `FTourContactSim`/`TourLoopTelemetry::FValues`; for the legacy
straight path populate from `Patches[I]` with `SurfaceKind`/normals default
`(2 dry / 0,0,1)` until the straight path is unified (Step 2 task 2). The
sweep should add `FPatch.HeightMin/HeightMax`/`SweepLen`/`Samples` fields in
`TourContact.h` rather than reconstructing in the logger. Both new tools
already parse any subset of these columns generically (present columns are
summarized; absent ones print `not logged`).

### 5.2 Extended log lines

1. **`TOUR contact cost`** (keep existing leading fields, append new ones):

```
TOUR contact cost steps=%d evaluations=%d p99_us=%.3f max_us=%.3f worst8_us=%.3f avg_us=%.3f hz=%d callback_dt_ms=%.4f substeps=%d patch_samples=%d sweep_m=%.4f kerb_hits=%d clamp_frames=%d dropped_callbacks=%d
```

Example Step 1-compatible old line remains parseable:
`TOUR contact cost steps=3876 evaluations=32 p99_us=45.598 max_us=146.899 worst8_us=553.999`.
Definitions: `avg_us` mean callback cost; `hz` capture frame rate; `callback_dt_ms`
the Chaos callback delta; `substeps` inner substeps per callback (baseline 8);
`patch_samples`/`sweep_m`/`kerb_hits` from the section 5.1 frame aggregates;
`clamp_frames`/`dropped_callbacks` counts over the run.

2. **`TOUR PERF summary`** (per capture, end of capture and optionally every
   N seconds; also satisfies the Step 1 proposal):

```
TOUR PERF summary frames=%d rate_hz=%d avg_us=%.3f p99_us=%.3f max_us=%.3f contact_p99_us=%.3f contact_worst8_us=%.3f substeps=%d callback_dt_ms=%.4f physics_us=%.3f tire_us=%.3f brake_us=%.3f drivetrain_aero_us=%.3f patch_samples=%d sweep_m=%.4f kerb_hits=%d clamp_frames=%d dropped_callbacks=%d
```

`physics_us` must be the measured total physics CPU per frame (contact
substeps + tire + brake + drivetrain/aero, excluding render/audio/gameplay),
plus the per-component fields so the model can be cross-checked. `ContactCostReport.py`
prefers `physics_us` at 60/120 Hz when present and otherwise uses the Step 1
validation/rig model.

3. **`TOUR contact substep clamp`** (existing warning) stays; add a drop line:

```
TOUR contact drop reason=%s frame=%.5f epoch=%llu dropped_total=%llu
```
with `reason` in `stale_epoch|queue_full|invalid_dt`; log at most once per
capture summary or per N events (do not spam per substep).

4. **Ground/C4 lines** stay exactly as today (`TOUR GROUND PASS frames=%d
   errors=%d`, `TOUR C4 fixed mount cases=%d misses=%d outsideTolerance=%d`,
   `TOUR C4 Chaos hz=%d stall=%d steps=%d cases=%d failures=%d`,
   `TOUR C4 replay PASS cases=%d failures=%d`,
   `TOUR C4 reference inertia=...`). Both new tools parse them.

5. **Kerb-sweep summary marker** (new test/runner):

```
TOUR KERB PASS cases=%d misses=%d worst_miss_cm=%.1f max_load_err_pct=%.3f max_travel_err_mm=%.3f max_entry_exit_err_ms=%.3f digest_unique=%d
```
(or `TOUR KERB FAIL ...`); plus per-row lines if desired:

```
TOUR SWEEP method=%s speed_kph=%.1f kerb_width_cm=%.2f phase=%.3f rate_hz=%d detected=%d peak_load_N=%.1f ref_load_N=%.1f peak_travel_m=%.5f ref_travel_m=%.5f entry_s=%.6f exit_s=%.6f expected_entry_s=%.6f expected_exit_s=%.6f digest=%llu clamped=%d anomaly=%d
```

### 5.3 Contact-sweep JSON schema accepted by `Tools/ContactSweepBench.py`

Root may be a list of row objects or a dict `{"protocol": "kerb_sweep_v1",
"rows": [...], "digests": ["...", "..."]}`. Recognized row fields (canonical
name first; aliases accepted in parentheses, units normalized):

| Canonical | Aliases / units | Required for |
|---|---|---|
| `method` | `model`, `sampler`, `probe_mode`, `algorithm` | grouping/candidate classification |
| `speed_kph` | `kph`, `speed`, `speed_kmh` | target (300 km/h) and tables |
| `kerb_width_cm` | `kerb_cm`, `width_cm`, `kerb_width_m`/`kerb_m` (x100) | target (5 cm), worst missed width |
| `phase` | `phase_index`, `phase_m` | reported/grouping |
| `rate_hz` | `hz`, `fps`, `rate`, `inner_hz` | per-rate tables |
| `detected` | `hit`, `found`, `contacted` (bool/0/1) | miss rate; or `missed`/`miss` |
| `peak_load_N`, `ref_load_N` | `peak_load`, `load_N`, `ref_load`, `reference_load_N` | load error <= 10 % |
| `peak_travel_m`, `ref_travel_m` | `peak_travel`, `travel_m`; `peak_cm`/`ref_cm` (/100); `peak_mm`/`ref_mm` (/1000) | travel error <= 5 mm |
| `load_error_pct` | optional explicit error | overrides computed |
| `travel_error_mm` | optional explicit error | overrides computed |
| `entry_s`, `exit_s`, `expected_entry_s`, `expected_exit_s` | `entry`, `exit`, `expected_entry`, `expected_exit`, `ref_entry_s`, `ref_exit_s` | entry-exit error <= 1.042 ms |
| `entry_exit_error_ms` | `entry_exit_error_s` (x1000) | overrides computed |
| `digest` | `state_digest`, `force_digest`, `run_digest`, `repeat_digest`, `hash` | repeat determinism |
| `repeat` | `run`, `iteration`, `trial`, `rep` | groups repeats for digest check |
| `clamped` | `loop_clamped` | `sweep_clamps` gate (0) |
| `anomaly` | `unsupported_with_force`, `gap_anomaly`, `contact_gap` | `sweep_anomalies` gate (0) |
| `impulse_Ns`, `ref_impulse_Ns` | `positive_Ns`, `ref_Ns` | impulse error (C4 CSV) |
| `timestamp` | `time_s`, `time`, `t` | recorded/reported |

Example minimal JSON:

```json
{
  "protocol": "kerb_sweep_v1",
  "rows": [
    {"method": "single_ray", "speed_kph": 300, "kerb_width_cm": 5, "phase": 0,
     "rate_hz": 960, "repeat": 0, "detected": false,
     "peak_load_N": 9500, "ref_load_N": 11000,
     "peak_travel_m": 0.020, "ref_travel_m": 0.045,
     "entry_s": 0.1, "expected_entry_s": 0.1,
     "exit_s": 0.12, "expected_exit_s": 0.12,
     "digest": "12345", "clamped": 0, "anomaly": 0, "timestamp": 0.0},
    {"method": "footprint_sweep", "speed_kph": 300, "kerb_width_cm": 5, "phase": 0,
     "rate_hz": 960, "repeat": 0, "detected": true,
     "peak_load_N": 11000, "ref_load_N": 11000,
     "peak_travel_m": 0.045, "ref_travel_m": 0.045,
     "entry_s": 0.1, "expected_entry_s": 0.1,
     "exit_s": 0.12, "expected_exit_s": 0.12,
     "digest": "67890", "clamped": 0, "anomaly": 0, "timestamp": 0.0}
  ],
  "digests": ["AA11", "AA11"]
}
```

Default targets (override with `--target KEY=VALUE` or a target JSON file):
`kerb_speed_kph=300`, `kerb_width_cm=5`, `max_misses=0`,
`max_load_error_pct=10`, `max_travel_error_mm=5`, `max_entry_exit_ms=1.042`,
`max_kerb_sweep_clamps=0`, `max_kerb_sweep_anomalies=0`,
`require_sweep_digests=0`; capture targets `max_unsupported_with_force=0`,
`max_contact_gaps=0`, `max_recording_gaps=0`, `max_contacts_mismatch=0`,
`max_loop_clamped=0`, `max_force_lag_frames=1`,
`ledger_normal_p99_pct_weight=1`, `ledger_normal_max_pct_weight=5`,
`ledger_gravity_abs_n=0.05`, `ledger_aero_down_abs_n=50`,
`ledger_aero_drag_abs_n=50`, `ledger_tire_p99_pct_weight=2`,
`ledger_tire_max_pct_weight=10`, `closure_up_abs_n=10`, `closure_fwd_abs_n=50`,
`min_patch_coverage=0.999`, `max_normal_unit_error=0.01`; log targets
`contact_p99_us=750`, `contact_worst8_us=6000`, `sampling_max_impulse_pct=2`,
`sampling_max_crest_cm=0.25`, `c4_cases=3072`.

---

## 6. Acceptance / regression matrix (Step 2)

All gates are enforced by `ContactCostReport.py --strict` except the
coverage/sweep/ledger rows which are enforced by `ContactSweepBench.py`.
`W = m*g = 2435*9.8 = 23,863 N` in the Chaos path (straight ledger uses 9.81:
23,887.35 N; tolerated by auto-detect).

| # | Gate / requirement | Target / budget | Tool & check name | Rollback trigger |
|---:|---|---|---|---|
| 1 | 5 cm kerb @300 km/h, candidate sweep | **0 misses** (all rates/phases, >=2 repeats) | CSB `sweep_target_misses` | any miss |
| 2 | 5 cm kerb @350 / 361.8 km/h | 0 misses | CSB (same matrix; target override) | any miss |
| 3 | Worst-case missed kerb width @300 km/h | **< 5 cm** (0 missed widths >= 5 cm) | CSB `sweep_worst_missed_width` | any width >= 5 cm missed |
| 4 | Sweep load error | <= 10 % peak vs reference | CSB `sweep_load_error_pct` | > 10 % |
| 5 | Sweep travel error | <= 5 mm | CSB `sweep_travel_error_mm` | > 5 mm |
| 6 | Sweep entry/exit timing error | <= 1.042 ms (1/960 s tick) | CSB `sweep_entry_exit_error_ms` | > 1.042 ms |
| 7 | Sweep clamps / anomalies | 0 / 0 | CSB `sweep_clamps`, `sweep_anomalies` | any |
| 8 | Deterministic repeat digests | identical within each scenario (and across repeats) | CSB `sweep_repeat_digests`, `sweep_root_digests` | any digest mismatch |
| 9 | C4 fixed mount (existing kerb) | cases=3072, misses=0, outsideTolerance=0 | CCR `c4_fixed_mount` | any miss/outside |
| 10 | C4 fixed sweep.csv travel/impulse | travel <= 5 mm; impulse <= max(5 Ns, 5 %); 0 misses | CSB sweep CSV gates | any fail |
| 11 | C4 replay determinism (moving, 30 Hz) | PASS cases=3072 failures=0; repeats identical; inertia X=867.915 Y=4920.729 Z=5611.863 | CCR `c4_replay`, `c4_chaos_failures` | any failure/digest split |
| 12 | Ground matrix 30/60/120 Hz | PASS errors=0 all three rates | CCR `ground_matrix_30_60_120` | any rate FAIL/errors |
| 13 | Ground sampling accuracy | skipped=0/64, impulse <= 2 %, crest <= 0.25 cm | CCR `sampling_*` | any exceed |
| 14 | Seams and crossings | mismatches=0, wallRejected=1 | CCR `seams_and_crossings` | any mismatch |
| 15 | Contact callback p99 | **<= 750 us** | CCR `contact_p99_us` | > 750 us (rerun once if a host hitch) |
| 16 | Contact callback worst8 | **<= 6000 us** | CCR `contact_cost_worst8_us` | > 6000 us |
| 17 | Contact frame estimate (contact only) | <= 2.0 ms @60 Hz, <= 1.0 ms @120 Hz | CCR `contact_frame_est_60/120_ms` | > budget |
| 18 | Estimated total physics | **<= 2.0 ms/frame @60 Hz, <= 1.0 ms/frame @120 Hz** (validation model / `TOUR PERF summary`) | CCR `total_physics_60/120_ms` | > budget |
| 19 | Solver avg / tire / brake | <= 200 / 50 / 50 us | CCR `solver_avg_us`, `tire_us`, `brake_us` | > budget |
| 20 | Editor tests | **35 passed, 0 failed**; 11 Check.cmd gate tests present | CCR `editor_tests`, `check_cmd_gate_tests` | < 35 or any fail/missing |
| 21 | Check.cmd extras | SMOKE/PROBE/LAP/AI PASS; AI PASS laps=2 | CCR `check_cmd_smoke_probe_lap`, `autodrive_2lap` | any FAIL |
| 22 | Straight 30/60/120/240 + compat | all present & PASS; compat `physics_mode=0` | CCR `straight_captures_..., straight_compat_mode` | missing/fail |
| 23 | Straight calibration envelope | to100 +-0.020 s, 400 m +-0.010 s (baseline 9.245327), trap +-0.5 kph, peak +-0.5 kph, brake100 +-0.150 m, brake200 +-0.500 m (from `Docs/PhysicsBaseline.json`) | CCR `straight_envelope` | any delta over tolerance |
| 24 | Straight rate spread | 400 m spread across 30/60/120/240 <= 0.010 s (Step 1: 0.009561 s) | CCR `straight_rate_spread_400m` | > 0.010 s (or re-baseline by owner decision for fixed-step unification) |
| 25 | AutoDrive 2-lap | laps=2, each <= 146.000 s (target ~145.4 s; baseline max 145.462 s + 0.50 s), contactLoss=0, `TOUR AI PASS laps=2` | CCR `autodrive_2lap` | any lap > limit or contactLoss>0 |
| 26 | Manual scripted | >= 4 replay batches x 7 scenarios clean (gaps/slip/walls per `TestManual.py`) | CCR `manual_scripted` | any violation/missing batch |
| 27 | Force graphs | race60 + straight120 `TOUR FORCE GRAPH PASS` (strict min 2) | CCR `force_graphs` | any FAIL |
| 28 | Physics-loop replay determinism | identical digest across 7 frame patterns | CCR `physics_loop_replay_digests` | mismatch |
| 29 | Capture contact integrity | unsupported-with-force=0, interior contact gaps=0, recording gaps=0, contacts mismatch=0, loop_clamped=0, force lag <=1 frame | CSB capture checks | any anomaly |
| 30 | Force-ledger consistency | normal vs sum loads p99 <= 1 %W / max <= 5 %W; gravity spread <= 0.05 N; aero_down <= 50 N; aero_drag <= 50 N; tire_fx/fy p99 <= 2 %W / max <= 10 %W; flat straight closure up <= 10 N / fwd <= 50 N | CSB ledger checks | any exceed |
| 31 | New Step 2 telemetry coverage | patch/coverage/normal/surface/kerb/drop/clamp counters present and non-degenerate: patch coverage min >= 0.999; normal |1-nz| <= 0.01; loop_unsupported_force=0; `TOUR PERF summary` present | CSB `patch_coverage_min`, `contact_normal_nz_range`, `loop_unsupported_force`; CCR `contact_cost_avg_us` info | missing/implausible columns |

### 6.1 Budget summary (explicit)

- Contact callback CPU: **p99 <= 750 us**, **worst 8-frame <= 6000 us**
  (baseline Step 1: p99 42.6-46.1 us, worst8 331-554 us; pre-Step-1 p99
  46.5-51.7 us, worst8 361.9-602.2 us; both far below budget).
- Estimated total physics CPU per frame: **<= 2.0 ms @60 Hz (16.67 ms frame),
  <= 1.0 ms @120 Hz (8.33 ms frame)** (baseline Step 1 model 0.0464 / 0.0233 ms;
  contact-frame lower bound 0.092 / 0.046 ms).
- Straight envelope: preserve 400 m 9.245 s +-0.010 s, trap 253.0 km/h,
  peak 361.8 km/h, 100-0 32.17 m, 200-0 125.08 m; compat rollback capture
  continues to pass with `physics_mode=0` (downforce coefficient 0.4800 vs
  active 0.491-0.521).
- AutoDrive 2-lap: keep ~145.4 s (Step 1 145.462 / 145.081 s; <= 146.0 s and
  <= baseline + 0.50 s), contactLoss 0.
- All 35 editor tests, Check.cmd extras, C4 3072/3072 (fixed + replay),
  Ground 30/60/120 PASS, manual 4x7 clean, force graphs PASS.

### 6.2 Rollback criteria and mechanism

Rollback (revert Step 2 contact commit(s) to `e2bf8af`, or disable the new
sampler with the proposed rollback switch) is required if **any** of:

- any coverage gate fails (any 5 cm miss at 300 km/h, worst missed width >= 5 cm,
  repeat digest mismatch, clamp/anomaly > 0, load > 10 %, travel > 5 mm,
  entry/exit > 1.042 ms);
- any C4/Ground gate fails (C4 fixed/replay != 3072/3072, Ground error,
  sampling impulse/crest/skip, seams mismatch);
- contact p99 > 750 us or worst8 > 6000 us on a quiet-machine rerun, or
  estimated total physics > 2.0 ms @60 Hz / > 1.0 ms @120 Hz;
- any of the 35 editor tests fails, Check.cmd gate test/smoke/probe/lap/AI
  fails;
- straight 30/60/120/240 + compat envelope/rate-spread fails without an owner
  re-baseline decision (fixed-step unification may change the continuum: record
  the measured shift and get explicit owner sign-off before loosening any
  straight tolerance);
- AutoDrive 2-lap > 146.0 s or baseline + 0.50 s, or contactLoss > 0;
- manual scripted regression fails or force graph reports FAIL;
- any ledger integrity/anomaly gate fails (unsupported-with-force, gap,
  recording gap, contacts mismatch, loop_normal/gravity/aero/tire residuals,
  clamp/lag).

Mechanisms:

1. **Prefer code rollback:** `git revert` the Step 2 contact commits and rerun
   the same protocol; baseline evidence stays at `e2bf8af`.
2. **Runtime compat switch:** `-TourPhysicsCompat` remains the whole-physics
   rollback (straight path `physics_mode=0`, downforce 0.4800). Step 2 must
   add a dedicated contact-sampling rollback (proposed
   `-TourContactSampling=legacy` or `Tour.Contact.Sweep=0`) that restores the
   single midpoint ray while keeping the Step 1 loop; both switches must be
   captured in the before/after evidence.
3. **Telemetry rollback:** new columns/lines are append-only, so they can stay
   even if the sampler is rolled back; existing tools tolerate them.
4. Keep failed host-hitch logs alongside reruns; only repeated failures count
   as budget regressions.

---

## 7. Before/after record templates

### 7.1 Run manifest

| Run ID | Commit | Build time | Command / flags | Output path | Verdict markers | Notes |
|---|---|---|---|---|---|---|
| step1-before-race60 | `e2bf8af` | existing | `-game -nullrhi ... -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 -TourOutput=... -TourPowerLog=...` | `Saved\PhysicsProgram\step1\race60` | `TOUR AI PASS laps=2` | baseline |
| step2-after-race60 | _fill_ | _fill_ | same flags (new dir) | `Saved\PhysicsProgram\Step02\<label>\race60` | `TOUR AI PASS laps=2` | |

### 7.2 Kerb-width sweep coverage

| Method | Speed km/h | Rate Hz | Width cm | Cases | Misses | Miss % | Worst missed cm | Load err % | Travel err mm | Entry/exit ms | Clamps | Digest | PASS/FAIL |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|---|
| single_ray (baseline, info) | 300 | 960/any | 5 | | | | | | | | | | n/a |
| footprint_sweep (candidate) | 300 | 240 | 5 | | | | | | | | | | |
| footprint_sweep (candidate) | 300 | 120 | 5 | | | | | | | | | | |
| footprint_sweep (candidate) | 350 | 120 | 5 | | | | | | | | | | |
| footprint_sweep (candidate) | 361.8 | 120 | 5 | | | | | | | | | | |

### 7.3 Contact cost and budgets

| Source | Rate Hz | Steps | Avg us | P99 us | Max us | Worst8 us | Contact frame est ms @60/@120 | Total physics ms @60/@120 | Budget verdict |
|---|---:|---:|---:|---:|---:|---:|---|---|---|
| before `$s\ground2\matrix30` | 30 | 3876 | not logged | 42.599 | 98.001 | 331.003 | 0.0852 / 0.0426 | 0.0464 / 0.0233 (Automated.log) | PASS |
| before `$s\ground2\matrix60` | 60 | 3876 | not logged | 46.100 | 119.299 | 366.502 | 0.0922 / 0.0461 | same | PASS |
| before `$s\ground2\matrix120` | 120 | 3876 | not logged | 45.598 | 146.899 | 553.999 | 0.0912 / 0.0456 | same | PASS |
| after _ | | | | | | | | | |

### 7.4 Capture contact / ledger / regression gates

| Capture | Rows | Surface dist | Kerb events | Supported % | Gaps | Unsup+force | Clamps | Ledger normal p99/max N | Gravity implied g | Other ledger | PASS/FAIL |
|---|---:|---|---|---|---:|---:|---:|---|---|---|---|
| before `$s\race60` | 17,432 | not logged | 0 (`loop_kerb_N`=0 all rows) | 100 % all | 0 | 0 | 0 | 36.25 / 329.82 | 9.8000 | aero_down 8.12, aero_drag 7.10, tire_fx 250.22/1208.09, tire_fy 280.08/519.95 | PASS |
| before `$s\straight120` | 9,447 | not logged | 0 | 100 % all | 0 | 0 | 0 | 0.002 / 0.002 | 9.8100 | aero_down 0.001, closure up 0.326 / fwd 35.043 | PASS |
| after _ | | | | | | | | | | | |

### 7.5 Regression gate snapshot

| Category | Gate | Before (Step 1 `e2bf8af`) | After | Verdict |
|---|---|---|---|---|
| budget | contact p99 <= 750 us | 46.100 us (ground2 max; pre-Step-1 51.700) | | |
| budget | worst8 <= 6000 us | 553.999 us (ground2 max; pre-Step-1 602.208) | | |
| budget | total physics @60/@120 | 0.0464 / 0.0233 ms | | |
| ground | Ground 30/60/120 PASS | PASS (ground2) | | |
| ground | C4 fixed / replay | 3072/0/0 each; replay pre-Step-1 3072/0 | | |
| regression | editor tests | 35/35 (Automated.log) | | |
| regression | straight 30/60/120/240+compat | PASS, spread 9.561 ms, envelope max |d400| 5.829 ms | | |
| regression | AutoDrive 2-lap | 145.462 / 145.081 s, contactLoss 0 | | |
| regression | manual scripted | pre-Step-1 28/28 clean (rerun required) | | |
| regression | force graphs | Step 1 after 2/2 PASS (race60, straight120) | | |

---

## 8. Deliverable references and file map

| Item | Path |
|---|---|
| Kerb/contact coverage + contact bench | `Tools\ContactSweepBench.py` (`--self-test`, `--json-out`, `--target`, `--mass`, `--gravity`, `--baseline-method`, `--candidate-method`, `--quiet`) |
| Contact CPU budget + regression gates + before/after | `Tools\ContactCostReport.py` (`--self-test`, `--json-out`, `--before`, `--after`, `--strict`, `--baseline-json`, `--target`, `--quiet`) |
| This plan | `Docs\PhysicsProgram\Step02-BenchmarkAndRegressionPlan.md` |
| Step 2 evidence index + baseline summary | `Docs\PhysicsProgram\evidence\Step02\README.md`, `baseline-contact-cost-summary.md` |
| Step 1 protocol / loop / numerics / audit | `Docs\PhysicsProgram\Step01-BenchmarkProtocol.md`, `Step01-PhysicsLoop.md`, `Step01-NumericsStudy.md` (+ `Step01-NumericsResults.json`), `Step01-CodeAudit.md` |
| Step 1 force-graph evidence | `Docs\PhysicsProgram\evidence\Step01\` (baseline) and `evidence\Step01\after\` (Step 1 after) |
| Parent Step 1 captures / logs (read-only) | `<parent>\Saved\PhysicsProgram\step1\`, `<parent>\Saved\PhysicsOverhaul\`, `<parent>\Saved\Logs\` |
| Existing untouched tools used | `PhysicsBench.py`, `TestUltra.py`, `TestRacingDriver.py`, `TestManual.py`, `ForceGraphReport.py`, `PhysicsLoopBench.py`, `Tools\Vehicle\CheckGround.ps1`, `Tools\AutoDrive.ps1`, `Tools\ManualTrials.ps1`, `Build.cmd`, `Check.cmd` |
| Proposed C++ touch points (lead) | `Source\UnrealTour\Vehicle\Physics\TourContact.h` (patch/sample fields), `TourContactSim.{h,cpp}` (frame aggregates, drops/clamps), `TourPowerLog.cpp` (power columns/rows), `Source\UnrealTour\TourRecording.cpp` (telemetry columns/rows), `TourGroundCheck.cpp` (`TOUR contact cost`/`TOUR KERB` extras), new contact-sampling test/runner |
