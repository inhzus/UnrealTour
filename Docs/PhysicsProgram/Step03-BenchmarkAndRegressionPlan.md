# Step 3 Driver-Assist Benchmark, Telemetry/HUD/CLI Contract and Regression Plan

Workstream S3-W4 (driver-assist benchmark/tooling/UX-contract) for the UnrealTour
physics program, Step 3: ABS/EBD/TCS/ESC/torque-vectoring/launch-control comparison,
telemetry/HUD/CLI/settings contract and regression planning. This document is the
before/after measurement contract for the driver-assist work: exact commands and
baseline numbers on merged `main` (`2dd6429`), data gaps, proposed additive
telemetry/log/HUD/CLI/settings fields compatible with `orca/settings-page`
(`23ca47d`), quantitative acceptance criteria for new integrated scenarios, CPU
and determinism budgets, and rollback switches.

This workstream edited **no C++ source, existing tool or existing document**. New
files committed locally on branch `orca/assist-bench` (worktree
`C:\Users\suun\orca\workspaces\UnrealTour\assist-bench`):

- `Tools/DriverAssistBench.py` — Python 3 stdlib-only driver-assist and regression
  bench; `--self-test`; parses captures, UE logs, force reports and study/sweep
  JSON; summary marker `TOUR ASSIST BENCH PASS/FAIL`.
- `Docs/PhysicsProgram/Step03-BenchmarkAndRegressionPlan.md` — this plan.
- `Docs/PhysicsProgram/evidence/Step03/README.md` — evidence index/placeholder
  with the compact baseline summary (no large captures committed).

The parent worktree `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul`
and all other worktrees (including `settings-page`, `main-menu`, `sketchfab-tools`
and the sibling `assist-*` worktrees) were only read through git/read-only paths
where useful; none were modified.

---

## 1. Environment, tool verification and self-test

| Item | Value |
|---|---|
| Engine | Unreal Engine 5.9, `C:\Program Files\Epic Games\UE_5.9` |
| Project | `<worktree>\UnrealTour.uproject` |
| Python | UE bundled `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe` (**Python 3.13.17**, verified). System `python` is the Windows Store stub; always call the bundled interpreter. |
| Dependencies | `Tools\DriverAssistBench.py`: Python 3 standard library only (`argparse`, `csv`, `json`, `math`, `re`, `shutil`, `sys`, `tempfile`, `pathlib`). No numpy/matplotlib. |
| Self-test | `& $py Tools\DriverAssistBench.py --self-test` -> `TOUR ASSIST BENCH SELF-TEST PASS (181 checks)` (exit 0, deterministic; verified twice). |
| Normal summary marker | `TOUR ASSIST BENCH PASS` / `TOUR ASSIST BENCH FAIL` (exit 0 / 1). |
| JSON output | `--json-out <path>` writes schema `tour_assist_bench_v1`: sources, targets, capture/log/study summaries, coverage, checks, failed/not-logged names, summary marker. Deterministic (no timestamps, no temp paths on success). |
| Flags | `--self-test`, `--json-out`, `--quiet`, `--strict`, `--gates default|none`, `--baseline <PhysicsBaseline.json>`, `--target KEY=VALUE` (repeatable/comma-separated). |

Commands run for this workstream (from the `assist-bench` worktree):

```powershell
$py = "C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
& $py Tools\DriverAssistBench.py --self-test
# Read-only validation on the parent worktree's Step 1/Step 2 branch captures
# (old pre-braking-merge captures; --gates none and old-branch targets for the
# legacy 145 s AutoDrive / 36-test log):
$parent = "C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved"
$s2 = "$parent\PhysicsProgram\step2"
& $py Tools\DriverAssistBench.py "$s2\race60" "$s2\ground-final\matrix30\run.log" `
  "$s2\ground-final\matrix60\run.log" "$s2\ground-final\matrix120\run.log" `
  --gates none --quiet --target min_editor_tests=36,enforce_check_gate_tests=0,autodrive_lap1_max_s=146,autodrive_lap2_max_s=146
& $py Tools\DriverAssistBench.py "$s2\straight30" "$s2\straight60" "$s2\straight120" `
  "$s2\straight240" --gates none --quiet
& $py Tools\DriverAssistBench.py "$parent\Logs\Automated.log" --quiet `
  --target min_editor_tests=36,enforce_check_gate_tests=0
```

All three read-only checks exit 0 (`TOUR ASSIST BENCH PASS`). On those pre-Step-3
captures the tool reports the new Step 3 field groups as `NOT LOGGED` (contract
check lists the missing groups) rather than fabricating values.

### 1.1 Tool behaviour and design choices

- **Generic column discovery.** `power.csv` and `telemetry.csv` columns are
  resolved through alias tables, so existing names (`fl_kappa`, `fl_relax_kappa`,
  `brake_abs_active`, `brake_locked`, `fl_abs_active/duty/cycles`,
  `brake_ebd_front_share`, `assist_tc_cut`, `assist_drive_cut`,
  `assist_tc_active`, `assist_esc_yaw_Nm`, `assist_esc_active`,
  `assist_launch_scale`, `launch_scale`, `brake_ebd_front_share`,
  `fl_surface*`, `fl_patch_*`, `physics_mode`, etc.) and proposed Step 3 names
  (`fl_wheel_omega_rads`, `fl_lockup`, `fl_wheelspin`, `fl_assist_tc_cut`,
  `fl_assist_drive_cut`, `fl_assist_esc_brake_Nm`, `fl_assist_tv_brake_Nm`,
  `fl_abs_target_slip`, `fl_abs_slip`, `fl_abs_scale`, `fl_ebd_brake_delta_Nm`,
  `fl_surface_wet_frac`, `fl_surface_mu_scale`, `fl_drive_torque_Nm`, `abs_mode`,
  `abs_enabled`, `ebd_enabled`, `ebd_base_share`, `ebd_front_delta_Nm`,
  `ebd_rear_delta_Nm`, `assist_tc_level`, `assist_esc_level`,
  `assist_vector_level`, `assist_launch_level`, `assist_vector_Nm`,
  `assist_launch_active/stage/aborted`, `assist_yaw_target_rads`,
  `assist_yaw_error_rads`, `assist_sideslip_rad`, `hud_*_active`, etc.) all
  resolve. Missing columns/markers are reported as `NOT LOGGED`; nothing is
  fabricated.
- **Identity checks.** Force identity (`drive_N - brake_N - rolling_N ==
  sum(Fx wheel)`), battery/energy identity (`dc_kW - 2 -
  drive_kW/(0.97*0.928) + 0.8*regen_kW == 0`), regen cap/share, grip circle
  (relative 1% + 0.5 N tolerance to allow telemetry rounding), loop ledger
  (normal/gravity/aero/tire, clamp=0, lag<=1), and power/telemetry row/time
  alignment (row count diff <=1, max |dt| <=1e-3 s) are checked when present.
  Row-0 all-zero initialisation samples (as documented in Step 2) are excluded
  from the battery identity.
- **Speed resolution.** `power.csv` `vx_mps`/`vy_mps` are world-velocity
  components (on the circuit `vx_mps` alone can be near zero or negative in
  corners), so the tool uses `hypot(vx_mps, vy_mps)` for horizontal speed when
  `vy_mps` is present; `telemetry.csv` uses `speed_kph/3.6`. This matches the
  straight baseline (where lateral velocity is ~0).
- **Capture/feature gates.** Per capture the tool checks straight-line
  acceleration/stopping against embedded `Docs/PhysicsBaseline.json` active
  values (or compat values when `physics_mode=0`), stop monotonicity, per-wheel
  slip vs brake/drive torque sanity, ABS on/off & lockup rules, EBD share range
  / slew / deltas, TC per-wheel cut distribution and spin relation, ESC yaw
  moment bounds/flag/sign/response proxy, torque-vectoring bounds/sign, launch
  stage/scale monotonicity/abort/off-inertness, surface fraction/μ ranges and
  HUD flag consistency. `--gates none` skips straight-baseline comparison while
  keeping identity and assist checks useful for diagnostics/old captures.
- **Level/mode ordering.** Across captures with different configured levels
  (from config columns or log config lines) and in assist-sweep JSON, the tool
  checks `Off <= low <= high` intervention for TC, ESC, vectoring and launch
  (tolerance `level_order_tol=0.005`; level 0 must be neutral), and ABS on/off
  ordering (ABS on active, lockup-free; ABS off lockup observable). It also
  parses the existing `TOUR ASSISTS modes tc=[...] esc=[...] vec=[...]` unit-test
  row (order Wet, Comfort, Sport, Race, Off must be non-increasing with Off=0).
- **Logs.** UE logs and force-graph markdown are parsed for `Test Completed.
  Result={Success/Fail} ... Path={...}`, `TOUR STRAIGHT PASS/FAIL`,
  `TOUR AI lap=.../TOUR AI PASS/FAIL`, `TOUR BRAKESTOP ...` (active gates,
  `abs_off locked=...`, rate spread, fade series), `TOUR BRAKE*` markers,
  `TOUR ASSISTS`/`TOUR ASSIST config/scenario/PASS/FAIL`, `TOUR GROUND`,
  `TOUR sampling`, `TOUR seams and crossings`, `TOUR contact cost`, `TOUR C4`
  fixed/replay/Chaos, `TOUR PROBE/LAP/SMOKE PASS`, and `TOUR FORCE GRAPH
  PASS/FAIL`. Check.cmd gate names are gated (`27` named paths on merged main,
  plus `UnrealTour.Settings.Model/Apply` when settings tests are present);
  editor test count default is `min_editor_tests=48` (override after recording
  the merged-main baseline count).
- **JSON studies/sweeps.** `assist_sweep_v1` rows (`assist`, `level`,
  `intervention`/assist-specific metric, optional `abs_enabled`, `lockup_frac`,
  `status`) are level-ordered and lockup-checked. Kerb-like sweep rows
  (`method`, `speed_kph`, `kerb_width_cm`, `detected`) are summarised and
  candidate methods gated (baseline `single_ray`/legacy informational). Any
  other JSON (including a W3 `Step03-NumericsResults.json`) is traversed for
  numeric finiteness and assist-related keys and summarised without inventing
  missing fields; `NaN`/`Infinity` JSON constants are rejected.
- **Strict coverage.** Default mode tolerates absent optional/new fields (they
  are listed as `NOT LOGGED`). `--strict` additionally requires coverage of:
  `capture, straight, identity, brake, check_cmd, autodrive, c4, ground,
  ground_rates, force_graph, assist, mode_order, abs_on, abs_off, tc, esc,
  vector, launch, ebd, surface, hud, telemetry_contract, telemetry_alignment`.
  `strict_coverage:<category>` checks fail when the category has no evidence.
- **Determinism.** Analysis order is sorted by path at each directory level;
  no wall-clock values are written; check names/details are stable for the same
  inputs; self-test builds synthetic captures/logs/JSON in a temp directory and
  asserts repeated runs produce identical JSON payloads.

---

## 2. Merged-main baseline (commit `2dd6429`)

`local main` (`2dd6429a1eba4a1ebd835aa9c0ae33715037f35e`) merges the Step 2
branch (`937268b`, footprint contact geometry + surface physics + telemetry) into
the braking-overhaul-integrated main (`32f3286`, which merged braking overhaul
`9b97e72` at `6477b1b` on top of the Step 1 loop). Because the two branches
touched the same append-only telemetry blocks, the merged schema is the union.

### 2.1 Merged baseline facts (exact paths)

| Item | Value / path |
|---|---|
| Merged commit | `2dd6429` (`HEAD` of `main` at time of writing); parents `32f3286` + `937268b` |
| Telemetry schema on `2dd6429` | **309 `power.csv` columns / 267 `telemetry.csv` columns**: base 181/139, `loop_*` 22, Step 2 per-wheel contact/patch/surface 52, braking 54 (aggregate 14 + per-wheel 10x4). Last column is `rr_abs_cycles`. Verified in `Source\UnrealTour\TourPowerLog.cpp` lines 34-67 and `Source\UnrealTour\TourRecording.cpp` lines 79-113. |
| Active straight baseline (120 Hz) | `Docs\PhysicsBaseline.json` (from braking final `Saved\BrakeOverhaul\final\straight120`): 0–100 **2.38202 s**, 0–200 5.865264 s, 400 m **9.25365 s / 252.83071 km/h**, peak **361.8365 km/h**, 100–0 **26.8965 m**, 200–0 102.0943 m, 300–100 **186.02 m**, 300–0 212.92 m |
| Compat straight baseline | `Docs\PhysicsBaselineCompat.json`: 0–100 2.38834 s, 400 m 9.24533 s / 253.046 km/h, peak 361.773 km/h, 100–0 32.1676 m, 200–0 125.0819 m, 300–100 236.63 m |
| Braking-overhaul evidence | `Docs\BrakingResults.md`, `Docs\BrakingTestMatrix.md`, `Docs\BrakingTelemetry.md`, `Docs\BrakingCalibration.json`, `Docs\BrakingCalibrationGuide.md`, `Docs\BrakingBaseline.json`, `Docs\BrakingDiagnosis.md`. Raw captures were produced on the braking-overhaul worktree under `Saved\BrakeOverhaul\final\` (branch `9b97e72`, merged `6477b1b`) and are **not present in the current workspace**; the merged-main baseline must be re-captured with §3.2 commands into a fresh `Saved\PhysicsProgram\Step03\baseline\` (do not reuse `step1`/`step2` parent captures as merged baseline). |
| Step 1 baseline/evidence | `Docs\PhysicsProgram\Step01-BenchmarkProtocol.md`, `Step01-PhysicsLoop.md`, `Step01-NumericsResults.json`, `Step01-CodeAudit.md`; parent read-only captures `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1\` (`race60`, `straight{30,60,120,240}`, `straight120compat`, `straight-uncapped`, `straight-variable`, `ground2`, `physicsbench.json`, `physicsloop-final.log`, `physics-loop-after.json`, `force-race60`, `force-straight120`) |
| Step 2 baseline/evidence | `Docs\PhysicsProgram\Step02-BenchmarkAndRegressionPlan.md`, `Step02-ContactGeometryAndSurface.md`, `Step02-NumericsContactValidation.md`, `Step02-NumericsResults.json`, `Docs\PhysicsProgram\evidence\Step02\after\` (`race60-force-report.md`, `straight120-force-report.md`, `kerb_sweep.json`, `contact-sweep-report.log`, `contact-cost-report.log`, `physicsbench.json`, READMEs); parent read-only captures `...\Saved\PhysicsProgram\step2\` (`race60`, `straight{30,60,120,240}`, `straight120compat`, `ground`, `ground2`, `ground-final`, `kerb_sweep.json`, `physicsbench.json`, `contact-*-report.json`, `check-final.log`, `manual-trials.log`). **Caveat:** these parent `step2` captures are from branch `937268b` before the braking merge: 255 power/213 telemetry columns, AutoDrive 145.462/145.081 s, 120 Hz straight 0–100 2.390829 s / 400 m 9.247137 s / 100–0 32.172 m. They are Step 2 evidence, not the merged-main baseline. |
| Automation tests baseline | Braking final `Check.cmd -ExistingBuild` exit 0, **48 automation tests Success, 0 Fail** (`Docs\BrakingResults.md` §3.7, `Docs\BrakingTestMatrix.md` §1). Merged `Check.cmd` gates **27 named test paths** (`Audio.Bench`, `Audio.Drive`, `Camera.Look`, `Camera.Response`, `Display.Telemetry`, `Drive.GripAndTiming`, `Drive.Manual`, `Drive.ProductionUltra`, `Drive.RacingPlan`, `Drive.ActiveDefaults`, `Drive.BrakeHardware`, `Drive.BrakeThermal`, `Drive.BrakeController`, `Drive.BrakeDrivetrain`, `Drive.BrakeAero`, `Drive.BrakeGrip`, `Drive.BrakeModes`, `Drive.BrakeSurface`, `Drive.BrakePlanner`, `Drive.BrakeStopSuite`, `Drive.BrakeOverhaul`, `Drive.BrakeBench`, `Drive.BrakeIntegration`, `Drive.BrakeRobustness`, `Drive.BrakeTelemetry`, `Track.Circuit`, `Vehicle.Geometry`). Merged source also contains `UnrealTour.Drive.ContactFootprint` (Step 2) and other test definitions; record the exact fresh Check.cmd count on `2dd6429` (expected >=49 Success, 0 Fail; gate all 27 named paths). Settings branch adds `Settings.Model`, `Settings.Apply` to `Check.cmd` and `Settings.UI` (client context); `Docs\Settings.md` reports **51** tests on that branch. |
| AutoDrive 2-lap baseline (60 Hz) | **138.436 s / 137.917 s**, minimum corner clearance 0.882/0.875 m, contactLoss 0 (`Docs\BrakingResults.md` §3.7, `Docs\BrakingTestMatrix.md`; `Docs\BrakingCalibration.json` records an earlier pass at 138.506/137.965 s). Acceptance in this plan is against 138.436/137.917 s. |
| Stop harness baseline (120 Hz active) | `TOUR BRAKESTOP active_300_100 dist=188.07 m t=3.446 s avg=1.673 g absCyc=19 duty=0.971 ebd=0.705`; 300→0 214.94 m; 200→0 103.75 m; 100→0 27.65 m; rate spread 0.431 % (300→100) / 1.485 % (100→0); repeated 100→0 ratio 1.000, 6×300→100 ratio 1.004, recovery fade 1.000 (`Docs\BrakingResults.md` §3.3-3.4, `Docs\BrakingCalibration.json`). |
| Ground/C4 baseline | Step 2 final (`Saved\PhysicsProgram\step2\ground-final` / `evidence\Step02\after\contact-cost-report.log`): Ground 30/60/120 Hz PASS frames 969/1938/3876 errors=0; C4 fixed mount 3072/0/0; C4 replay PASS 3072/0; contact cost p99 211.298/206.4/226.7 us, worst8 1699/1637/1972 us; sampling worst impulse 0.749 %, crest 0.244 cm, skipped 0/64; seams 101,610 / 0 mismatches / wallRejected=1. |
| Force graphs baseline | `Docs\PhysicsProgram\evidence\Step02\after\race60-force-report.md` (`TOUR FORCE GRAPH PASS`, 255-col Step 2 capture) and `straight120-force-report.md`; Step 1 evidence in `evidence\Step01\after\`. Re-run on merged 309-col captures per §3.7. |
| Physics-loop baseline | `UnrealTour.Drive.PhysicsLoop` replay digest `8777567193938657577`, force digest `2209294801033672011` identical across 7 frame patterns (`Step01-PhysicsLoop.md`); solver avg/p99 13.3642/16.9016 us; total physics 0.0233 ms @120 Hz / 0.0464 ms @60 Hz. |
| Settings branch contract (read-only) | `orca/settings-page` @ `23ca47d` (base `6477b1b`, **not merged**); `Source\UnrealTour\TourSettings.h/.cpp`, `TourSettingsTests.cpp`, `TourSettingsUiTests.cpp`, `Check.cmd`, `Docs\Settings.md`. Details and compatibility rules in §5.5. |

### 2.2 Active straight capture baseline table (braking final, `Docs\BrakingResults.md` §3.1)

| Capture (documented path on braking branch: `Saved\BrakeOverhaul\final\straight<Hz>`) | Rows/Hz | 0–100 s | 400 m s / km/h | Peak km/h | 300→100 m / g | 100→0 m | 300→0 m |
|---|---:|---:|---|---:|---|---:|---:|
| straight30 | 30 | 2.38022 | 9.24869 / 252.966 | 361.837 | 186.235 / 1.6894 | 26.888 | 213.123 |
| straight60 | 60 | 2.38069 | 9.25127 / 252.876 | 361.837 | 186.218 / 1.6895 | 26.894 | 213.111 |
| straight120 | 120 | 2.38202 | 9.25365 / 252.831 | 361.837 | 186.020 / 1.6913 | 26.897 | 212.917 |
| straight240 | 240 | 2.38332 | 9.25757 / 252.834 | 361.833 | 186.065 / 1.6909 | 26.956 | 213.021 |

Rate spreads: 300→100 0.12 %, 100→0 0.25 %, 0–100 0.13 %, 0–400 m 0.10 %. Force identity max
0.002 N; battery identity max 0.000 kW; drift 0.0003 m; yaw 0.000 °/s.

### 2.3 Step 1 / Step 2 regression evidence relevant to Step 3

- Step 1 (`e2bf8af`): 35/35 editor tests; `PhysicsLoop`/replay digests; active
  changes documented in `Docs\PhysicsProgram\Step01-PhysicsLoop.md`; Step 1
  `straight120` 0–100 2.390829 s / 400 m 9.247137 s / 100–0 32.1720 m; Step 1
  `race60` AutoDrive 145.462/145.081 s, 0 contact loss.
- Step 2 (`937268b`): footprint 5 cm kerb detection 0/192 misses vs legacy 93/192
  (48.44 %); C++ 64-phase footprint 0/64 at 300/350/361.8 km/h vs legacy 27/64,
  32/64, 34/64; C4 fixed/replay 3072/0/0; Ground PASS 969/1938/3876; contact p99
  211/206/227 us / worst8 1.70/1.64/1.97 ms; 36/36 tests on that branch; force
  graphs PASS on 255-col captures.
- **Important merge caveat.** Parent `Saved\PhysicsProgram\step2\` is the Step 2
  branch capture set (pre-braking merge: 255/213 columns, AutoDrive 145.462 /
  145.081 s, 100→0 32.17 m). It must not be mixed with the merged-main baseline
  (309/267 columns, 138.436/137.917 s, 100→0 26.90 m). Before any Step 3 change,
  capture a fresh `Saved\PhysicsProgram\Step03\baseline\` on `2dd6429` with §3
  commands and record its exact schema, test count and capture counts.

---

## 3. Step 3 before/after measurement protocol

Run from the Step 3 worktree root with fresh directories; never overwrite
baseline captures (`Saved\PhysicsProgram\Step03\baseline\`) or the documented
braking/Step1/Step2 evidence. Record command lines, build commit and a hash of
each capture directory.

```powershell
$root = (Get-Location).Path
$env:UE_ROOT = "C:\Program Files\Epic Games\UE_5.9"
$ue = "$env:UE_ROOT\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$py = "$env:UE_ROOT\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"
$label = "baseline"          # then "after-step3"
$outRoot = "$root\Saved\PhysicsProgram\Step03\$label"
New-Item -ItemType Directory -Force -Path $outRoot | Out-Null
```

### 3.1 Build and editor automation

```powershell
cmd /c Build.cmd
cmd /c "Check.cmd -ExistingBuild"   # Saved\Logs\{Automated,Smoke,Probe,LapTest,AutoDrive}.log
Copy-Item Saved\Logs\Automated.log, Saved\Logs\Smoke.log, Saved\Logs\Probe.log, `
          Saved\Logs\LapTest.log, Saved\Logs\AutoDrive.log "$outRoot\"
```

Focused runs (same pattern; full `Check.cmd` is still the gate):

```powershell
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.Assists+UnrealTour.Drive.BrakeStopSuite+UnrealTour.Drive.BrakeController;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Assist-focused.log"
# Proposed new Step 3 test paths (must exist before acceptance; §6):
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Assist.;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Assist.log"
# Settings contract (when orca/settings-page is merged):
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Settings.;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Settings-tests.log"
```

Copy `Automated.log` (and `Assist.log`/`Settings-tests.log` once present) into
`$outRoot`; `DriverAssistBench.py` requires all named Check.cmd paths and reads
`TOUR BRAKE*`, `TOUR ASSISTS*`, `TOUR ASSIST scenario/PASS`, `TOUR C4`,
`TOUR GROUND`, `TOUR sampling`, `TOUR seams`, `TOUR contact cost`, and
`TOUR FORCE GRAPH` markers from them.

### 3.2 Straight captures 30/60/120/240 Hz + compat + assist variants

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
$out = "$outRoot\straight120-compat"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPhysicsCompat `
  "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
if ($LASTEXITCODE -ne 0) { throw "straight120 compat failed" }
Select-String -Path "$out\game.log" -SimpleMatch "TOUR STRAIGHT PASS"
```

Assist-variant straight captures (after the proposed Step 3 CLI flags in §5.5
exist; before that use the settings file / test harness instead). Each variant
uses `straight120` settings and a fresh directory:

```powershell
# Template: repeat for ABS/EBD/TC/ESC/Vector/Launch variants
$variants = @(
  @{name="abs_off";  flags=@("-TourAbs=0")},
  @{name="ebd_off";  flags=@("-TourEbd=0")},
  @{name="tc_off";   flags=@("-TourTc=0")},
  @{name="tc_high";  flags=@("-TourTc=1.0")},
  @{name="esc_off";  flags=@("-TourEsc=0")},
  @{name="esc_high"; flags=@("-TourEsc=1.0")},
  @{name="vec_off";  flags=@("-TourVector=0")},
  @{name="vec_high"; flags=@("-TourVector=1.0")},
  @{name="launch_off"; flags=@("-TourLaunch=0")},
  @{name="wet";      flags=@("-TourBrakeMode=wet")}
)
foreach ($v in $variants) {
  $out = "$outRoot\straight120-$($v.name)"
  New-Item -ItemType Directory -Force -Path $out | Out-Null
  & $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
    -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest @($v.flags) `
    "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
  if ($LASTEXITCODE -ne 0) { throw "straight120-$($v.name) failed" }
}
```

Also capture variable/uncapped dt once per label (same commands as Step 2 §3.2:
`-benchmark '-ExecCmds="t.MaxFPS 0"'` and no `-benchmark` with
`t.MaxFPS 0`) and note the dt range; the variable capture is diagnostic
(`PhysicsBench.py` tolerance may flag 400 m +10 ms as in Step 1/2).

Analyse straight captures with the existing untouched tools and the new bench:

```powershell
& $py Tools\PhysicsBench.py "$outRoot\straight30" "$outRoot\straight60" `
  "$outRoot\straight120" "$outRoot\straight240" "$outRoot\straight120-compat" `
  --json-out "$outRoot\physicsbench.json"
& $py Tools\BrakeAnalysis.py --mode straight --gates active `
  "$outRoot\straight30" "$outRoot\straight60" "$outRoot\straight120" "$outRoot\straight240"
& $py Tools\DriverAssistBench.py "$outRoot\straight30" "$outRoot\straight60" `
  "$outRoot\straight120" "$outRoot\straight240" "$outRoot\straight120-compat" `
  --json-out "$outRoot\driver-assist-straights.json"
```

### 3.3 AutoDrive 2-lap race capture (60 Hz) with both telemetry files

```powershell
# Script summary (exit/markers):
pwsh -File Tools\AutoDrive.ps1 -Laps 2 -Hz 60 -Headless -ExistingBuild `
  -Output "$outRoot\race60-script"
# Direct capture with power.csv + telemetry.csv (needed for alignment + assist bench):
$dir = "$outRoot\race60"
New-Item -ItemType Directory -Force -Path $dir | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 `
  "-TourOutput=$dir" "-TourPowerLog=$dir\power.csv" "-abslog=$dir\game.log"
if ($LASTEXITCODE -ne 0) { throw "race60 failed" }
Select-String -Path "$dir\game.log" -Pattern "TOUR AI PASS laps=2 "
& $py Tools\TestRacingDriver.py "$dir"
& $py Tools\DriverAssistBench.py "$dir" --json-out "$outRoot\driver-assist-race60.json"
```

Baseline expectation: laps 138.436 / 137.917 s (acceptance §6: lap 1 <= 138.936 s,
lap 2 <= 138.417 s, other laps <= 140.0 s, contactLoss 0, `TOUR AI PASS laps=2`).
`race60` supplies `power.csv` + `telemetry.csv` for `telemetry_alignment` and the
new HUD/assist telemetry checks.

### 3.4 Ground/C4 fixed mount and C4 replay determinism

```powershell
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$outRoot\ground"
$seed = "$outRoot\straight120\power.csv"   # record exact seed path and hash
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$outRoot\ground-replay" -ReplayLog $seed
pwsh -File Tools\Vehicle\CheckGround.ps1 -OutputRoot "$outRoot\ground-replay-2" -ReplayLog $seed
```

`CheckGround.ps1` creates `matrix{30,60,120}` under the output root and throws
unless each `run.log` has `TOUR GROUND PASS`; `-ReplayLog` creates `replay.log`
with `TOUR C4 reference inertia=...`, 12 `TOUR C4 Chaos` rows and
`TOUR C4 replay PASS cases=3072 failures=0`. Keep failed host-hitch logs alongside
reruns (Step 1 documented a `ground/matrix60` hitch that passed on rerun).

### 3.5 New integrated assist scenarios (C++ tests / harness; proposed)

Implement new tests (proposed paths under `UnrealTour.Assist.*`; names are
proposals for the lead) that run both the production persistent-state
`TourContact::SolveClassified`/`TourUltra::Step` path and the module harness
with deterministic digests, and emit `TOUR ASSIST scenario name=... status=PASS`
rows plus a `TOUR ASSIST PASS cases=N` summary. Minimum scenarios (details and
quantitative gates in §6):

| Scenario name | What it runs | Key acceptance evidence |
|---|---|---|
| `abs_on_dry` | 300→100 and 100→0 dry stops, 120 Hz + 30/60/240 Hz | distance within baseline envelope (300→100 <=200 m, 100→0 23–30 m), `locked=0`, ABS cycles >=5, duty >0.05, EBD mean share in [0.55,0.76], straight yaw/drift |
| `abs_off` | same with `Abs.bEnabled=false` (`-TourAbs=0`) | `abs_active=0`, cycles=0; lockup observable (`brake_locked`/per-wheel lockup/omega ratio <0.2 or max slip >0.30 on >=1% braking samples); stop stable and >= ABS-on distance |
| `abs_modes` | slip-target vs threshold/off modes (and any added ABS level modes), split-μ | Off <= low <= high intervention ordering; off lockup > on lockup; on lockup 0 samples by default (`max_abs_lock_frac=0.0`); target slip in [0.035, 0.145] |
| `tc_levels` | straight-line launch and corner-exit at TC levels 0, 0.25, 0.5, 1.0 (and split-μ wheel spin) | Off neutral (`cut=0`); max/mean cut non-decreasing with level; per-wheel cut distribution matches slipping wheels; aggregate `assist_tc_cut` == max per-wheel ±0.01; `assist_drive_cut` == max per-wheel ±0.01; braking/low-speed disable; 0–100/400 m preserved at default 0.25 |
| `esc_sine_steer` | 120–140 km/h sine-steer (e.g. ±5° at 0.5 Hz; also ±30° at lower speed) at ESC 0, 0.35, 1.0 | Off neutral; max |yaw moment| <= config max (production 900 Nm, generic 1800 Nm); active flag consistent; yaw moment sign agrees with yaw-error proxy >=0.6 (aim >=0.9); speed gate >= 7.5–8 m/s; deadband idle; yaw/sideslip response observable; level ordering |
| `esc_lift_off` | lift-off mid-corner oversteer at ESC 0, 0.35, 1.0 | same bounds/sign/order; ESC on reduces peak body slip / yaw-rate error vs off (calibrated target, §6) |
| `vector_levels` | steady corner/trail-brake and split-μ at Vector 0, 0.30, 1.0 | Off neutral (no TV yaw/brake delta); per-wheel TV brake deltas sign/bounds; yaw request non-decreasing with level; separate from ESC (`-TourVector=0` leaves ESC response unchanged) |
| `launch_ramp` | standstill full throttle, 0–100 km/h, Launch on/off; overslip abort run | stage sequence 0→1→2→3 (or abort 4) monotone; active flag = stage in {1,2}; scale non-decreasing within episode (tol 0.002) and resets to 1.0; off inert; aborted latches and scale=1; 0–100 2.3820 ±0.03 s |
| `ebd_balance` | load-transfer braking, split-μ, EBD on/off | share in [0.55, 0.76] (on), fixed base 0.668 ±0.001 (off), slew <= 8.0/s *1.05, front/rear delta sum 0 ±5 Nm, delta sign follows share-base, per-wheel delta equals axle deltas ±5 Nm |
| `mixed_surface_wet` | dry/wet/kerb/grass/split-μ 100→0 and wet 300→100 | surface fractions [0,1] and sum <=1; μ ordering dry > kerb > wet > gravel > grass; wet 100→0 35.08 m baseline ±10 %; grass ~72.9 m / gravel ~60.7 m baseline; EBD/ABS stay bounded, stable, finite |
| `hud_cli_settings` | HUD flag snapshot + CLI precedence (`-TourAbs`, `-TourEbd`, `-TourTc`, `-TourEsc`, `-TourVector`, `-TourLaunch`), INI key round-trip, `ApplyPhysics` | HUD flags match underlying states; CLI overrides saved INI; `ApplyPhysics` defaults equal `Reset()`, settings map to `FVehicleState` fields, compat ignores active-only settings |

Commands (after tests exist):

```powershell
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Assist.;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$outRoot\Assist.log"
Select-String -Path "$outRoot\Assist.log" -Pattern "TOUR ASSIST PASS|TOUR ASSIST scenario"
```

Also capture focused standalone runs where the production gameplay path is
exercised with CLI flags (`-TourStraight -TourStraightTest -TourAbs=0`,
`-TourAi -TourAILaps=2 -TourEsc=1.0`, etc.) into
`$outRoot\straight120-<variant>\` / `$outRoot\race60-<variant>\`; copy the small
`game.log`/`Assist.log` summaries into evidence.

### 3.6 Manual scripted regression

```powershell
pwsh -File Tools\ManualTrials.ps1 -Batch 14
& $py Tools\TestManual.py 14 2>&1 | Tee-Object -FilePath "$outRoot\manual-validation.log"
```

`Tools\TestManual.py` must stay untouched; acceptance requires 4 batches × 7
scenarios clean (keys/pad/recover/advice clean, late/wall single wall events,
pulse gap/slip clean, reaction delay in window); baseline exit 0
(`Docs\BrakingResults.md` §3.7).

### 3.7 Force-graph reports

```powershell
& $py Tools\ForceGraphReport.py --self-test
& $py Tools\ForceGraphReport.py "$outRoot\race60" --out "$outRoot\force-race60"
& $py Tools\ForceGraphReport.py "$outRoot\straight120" --out "$outRoot\force-straight120"
```

Expected `TOUR FORCE GRAPH PASS` on both merged 309-column captures; keep
`report.md` (JSON/SVG may stay under `Saved\`). `DriverAssistBench.py` parses
`report.md` (`TOUR FORCE GRAPH PASS`, longitudinal force identity max <=0.5 N).

### 3.8 DriverAssistBench before/after runs

```powershell
& $py Tools\DriverAssistBench.py --self-test

# Before (baseline captured on 2dd6429): default mode reports Step 3 fields as NOT LOGGED.
& $py Tools\DriverAssistBench.py "$outRoot\straight30" "$outRoot\straight60" `
  "$outRoot\straight120" "$outRoot\straight240" "$outRoot\straight120-compat" `
  "$outRoot\race60" "$outRoot\Automated.log" "$outRoot\Smoke.log" "$outRoot\Probe.log" `
  "$outRoot\LapTest.log" "$outRoot\AutoDrive.log" "$outRoot\ground" `
  "$outRoot\force-race60\report.md" "$outRoot\force-straight120\report.md" `
  --json-out "$outRoot\driver-assist-before.json"

# After (Step 3): pass the label root (recurses <=3 levels for captures/logs/JSON)
# or explicit paths; --strict requires the complete Step 3 evidence set.
& $py Tools\DriverAssistBench.py "$afterRoot" --strict `
  --json-out "$afterRoot\driver-assist-after.json"
# Useful diagnostics:
& $py Tools\DriverAssistBench.py "$afterRoot\straight120-abs_off" --gates none --json-out "$env:TEMP\assist_abs_off.json"
& $py Tools\DriverAssistBench.py "$afterRoot\Assist.log" --json-out "$env:TEMP\assist_log.json"
```

Expected after result: `TOUR ASSIST BENCH PASS` (all checks PASS/INFO/NOT
APPLICABLE; no FAIL and no unexpected NOT LOGGED for proposed Step 3 fields);
`--strict` adds missing-coverage failures if any evidence category is absent.
Do not silence a strict failure by deleting checks; rerun the missing scenario
or record an explicit `--target` only with owner sign-off.

---

## 4. Driver-assist data gaps on merged main (`2dd6429`)

1. **No per-wheel TC cut / drive cut logging.** `TourAssists::FOutput` carries
   `DriveCut[4]` and `TcCut`; `UltraDrive.cpp` computes only `MaxCut` and writes
   aggregate `assist_tc_cut`/`assist_drive_cut` (`Out.AssistTcCut = AOut.TcCut`,
   `Out.AssistDriveCut = MaxCut`). Per-wheel cut distribution is not observable
   in captures. (`VS.AssistState.TcCut[4]` exists internally.)
2. **ESC per-wheel brake deltas are not logged; torque vectoring is unwired.**
   `VS.AssistBrakeDeltaNm[4]` is populated from `AOut.BrakeDeltaNm` and fed to
   `TourBrakeController`, but never written to CSV. `FConfig::VectorLevel`
   (default `.30` in `ProductionGT`, applied by `TourSettings::ApplyPhysics`) is
   **never read in `TourAssists::Step`**: ESC yaw moment and brake deltas are
   scaled only by `EscLevel`. Torque vectoring cannot be measured or ordered
   until Step 3 wires it separately and logs its request/brake deltas.
3. **No wheel angular speed/omega or per-wheel lockup flag.** Existing slip
   columns are `{w}_kappa` in `power.csv` and `{w}_relax_kappa` in
   `telemetry.csv` (tire relaxation slip), not wheel omega. `brake_locked` is
   aggregate only; per-wheel `bBrakeLocked` exists in `FWheel`/`FWheelBrakeOutput`
   but is not logged. Emergent ABS-off lockup is currently only visible through
   `TOUR BRAKESTOP abs_off locked=...` in the stop test or via `abs` slip
   thresholds.
4. **No ABS mode/target/slip/scale columns.** Existing per-wheel columns are
   `{w}_abs_active`, `{w}_abs_duty`, `{w}_abs_cycles`; `FControllerOutput`
   computes `AbsTargetSlip`, `EstimatedSlip`, `AbsScale` but they are not written.
   There is no `abs_enabled`/`abs_mode` column, so capture config falls back to
   `physics_mode=1` (active default ABS/EBD on) unless a settings summary line
   exists.
5. **No EBD enabled/base/rear share or axle/per-wheel delta.** Only
   `brake_ebd_front_share` is logged (`TourPowerLog.cpp` line 177); EBD-off state
   and the torque change relative to base split are not directly logged (they can
   only be inferred from share/torque columns).
6. **No launch active/stage/aborted/counter logging; legacy `launch_scale` is
   misleading in the active path.** `assist_launch_scale` is logged, but
   `Out.LaunchScale` (the legacy `launch_scale` column from `Powertrain`) is not
   assigned from the active assist output and remains 1.0. `TourAssists::FOutput`
   has `bLaunchActive`, `bLaunchAborted`; `ProductionGT` uses
   `LaunchInitialScale=1.0`, `LaunchRampSeconds=.5` (neutral ramp), so the
   production capture shows constant scale 1.0 and launch activity is invisible
   without active/stage fields.
7. **No per-wheel drive torque.** Existing `front_Nm`, `rl_Nm`, `rr_Nm` are
   drivetrain-module columns (`Powertrain.TorqueNm[0..2]`); in the active path
   they may be zero/unrelated to the applied drive split. `drive_N` and
   `{w}_fx_N` exist, but per-wheel drive torque is not explicit.
8. **No surface wet fraction / surface μ scale per wheel.** Step 2 logs
   `{w}_surface`, `{w}_surface_kerb_frac`, `{w}_surface_grass_frac`, `{w}_patch_*`;
   `UltraDrive.cpp` computes `TourBrakeSurface::FStepOutput.MuScale[I]` for the
   brake controller but it is not logged. `{w}_mu_scale` is the tire grip scale,
   not the brake surface μ. Mixed-surface/wet audit is therefore limited to
   kerb/grass fractions and existing surface kind.
9. **HUD assist state is minimal.** `FTourTelemetry` has `bBrakeAbs`,
   `bBrakeAssist`, `bBrakeWarning`; `TourMode.cpp` sets `Instruments.bBrakeAbs =
   Powertrain.bBrakeAbsActive`, `bBrakeAssist`, `bBrakeWarning`; `TourDisplay`
   draws only the compact `BRK ... ABS ASSIST` line. There are no EBD/TC/ESC/
   vector/launch HUD flags or telemetry columns for HUD-vs-state consistency.
10. **No config columns in captures on merged main; settings branch not merged.**
    `TourSettings::SettingsSummary` logs `abs=... ebd=... tc=... esc=...
    vector=... launch=...`, but the settings branch is based on `6477b1b` and is
    not in `2dd6429`; without it, captures only carry `physics_mode` and
    `TOUR brake mode=...`. The bench defaults active config to `GT3Race` +
    `ProductionGT` and reports the config source; ABS-off/level sweeps need
    explicit config columns or log config lines in §5.
11. **`UltraDrive.cpp` still passes `CB.bAbsEnabled[I]=true` for all wheels.**
    ABS disable works through `Config.Abs.bEnabled = Settings.bAbs` from
    `ApplyPhysics`/`ResetCompat`; per-wheel enable flags are unused. Document
    this and keep per-wheel override identity/telemetry semantics explicit.
12. **Existing assist unit tests are module-level only.** `UnrealTour.Drive.Assists`
    prints `TOUR ASSISTS modes ...`, TC/ESC/launch rows; `BrakeStopSuite` prints
    `TOUR BRAKESTOP abs_off locked=...`; there are no integrated production-loop
    scenarios for sine steer / lift-off / torque vectoring / EBD balance / level
    sweeps / HUD/CLI contract, and no `TOUR ASSIST scenario/PASS` summary line.
13. **EBD/ABS config documentation nuance.** `TourBrakeController.h` default
    `FAbsConfig::TargetSlip=.095`, `FEbdConfig::SlewRatePerS=.85`, but
    `FControllerConfig::GT3Race()` overrides to `TargetSlip=.10`,
    `LowSlip=.088`, `HighSlip=.135`, `HighSpeedSlipReduction=.008`,
    `HighSpeedRefMps=90`, `LateralSlipPenalty=.25`, `SplitMuGain=.15`,
    `Ebd.SlewRatePerS=8.0`, `BaseFrontShare=.668`, `Min/Max .55/.76`, and
    `Compat()` disables ABS/EBD/regen. Tool defaults use the production GT3
    values (`ebd_slew_per_s=8.0`); other brake modes may differ and should log
    their config or pass `--target`.
14. **Evidence provenance.** `Saved\PhysicsProgram\step2\` in the parent worktree
    is Step 2-branch pre-braking-merge evidence (255/213 columns, AutoDrive
    145.462/145.081 s); raw braking-final captures are not present in this
    workspace, only their summaries in `Docs\Braking*.md/json`. Re-capture the
    merged baseline before comparing Step 3.
15. **`TOUR ASSISTS modes` ordering is preset-only.** It covers
    Wet/Comfort/Sport/Race/Off; settings sliders allow arbitrary 0.05 increments,
    so Step 3 must test explicit level sweeps (0, 0.25, 0.5, 1.0) and log
    level-tagged evidence for `Off <= low <= high` ordering.

---

## 5. Proposed additive Step 3 telemetry, log, HUD, CLI and settings contract

All names below are **proposals for the lead to implement**; this workstream
edited no C++. Rules: append-only; identical block and order in
`Source\UnrealTour\TourPowerLog.cpp` (`BeginPowerLog` column string and
`SamplePower` row `Printf`) and `Source\UnrealTour\TourRecording.cpp` (header and
`RecordFrame` row); deterministic; documented in the implementing commit.
Existing 309 power / 267 telemetry columns and their order/meaning must not
change; `Tools\DriverAssistBench.py` already parses any subset of these names
and reports absent ones as `NOT LOGGED`.

### 5.1 New `power.csv` and `telemetry.csv` columns (appended after `rr_abs_cycles`)

Per-wheel block first (`{w}` in `{fl,fr,rl,rr}`, FL, FR, RL, RR order; 15 columns
per wheel = 60), then aggregate block (31) = **91 appended columns** ->
**400 power columns / 358 telemetry columns** on merged main.

Per-wheel block (identical for each wheel):

| # | Column | Format | Meaning / unit |
|---:|---|---|---|
| 1 | `{w}_wheel_omega_rads` | `%.4f` | Signed wheel angular velocity (rad/s, forward positive); from the wheel-dynamics/omega estimate added by Step 3 (0 at rest) |
| 2 | `{w}_omega_slip_ratio` | `%.5f` | Omega-based slip ratio `(omega*R - v_wheel)/max(|v_wheel|, 1.0)` (negative braking/lock, positive drive/spin) |
| 3 | `{w}_lockup` | `%d` | 1 if omega-based lockup (`omega*R < 0.2*|v|`, `|v|>2 m/s`, braking) or `bBrakeLocked`, else 0 |
| 4 | `{w}_wheelspin` | `%d` | 1 if driven-wheel spin is above the TC target (`omega_slip_ratio > assist_tc_target_slip` with drive torque, `|v|>1 m/s`), else 0 |
| 5 | `{w}_assist_tc_cut` | `%.5f` | Per-wheel TC-only torque cut fraction [0,1] (`FOutput.TcCutWheel` / `State.TcCut[I]`) |
| 6 | `{w}_assist_drive_cut` | `%.5f` | Total drive cut fraction applied on this wheel (`FOutput.DriveCut[I]`, includes TC/ESC/launch) |
| 7 | `{w}_assist_esc_brake_Nm` | `%.3f` | ESC brake-based yaw-moment delta torque at this wheel (`VS.AssistBrakeDeltaNm[I]` passed to the controller; positive adds brake torque) |
| 8 | `{w}_assist_tv_brake_Nm` | `%.3f` | Torque-vectoring brake delta at this wheel (separate from ESC; 0 until TV is wired) |
| 9 | `{w}_abs_target_slip` | `%.4f` | ABS target slip ratio for this wheel (`Wheel[I].AbsTargetSlip`, 0.035–0.145) |
| 10 | `{w}_abs_slip` | `%.4f` | ABS measured/filtered slip estimate (`Wheel[I].EstimatedSlip`, 0..2 braking-positive magnitude) |
| 11 | `{w}_abs_scale` | `%.4f` | ABS applied torque scale [AbsMinScale, 1] (`Wheel[I].AbsScale`) |
| 12 | `{w}_ebd_brake_delta_Nm` | `%.3f` | EBD torque delta at this wheel relative to the fixed base split (`BaseFrontShare .668`): positive matches `share - base` (front axle positive when EBD raises front share, rear negative); front pair sums to `ebd_front_delta_Nm`, rear pair to `ebd_rear_delta_Nm` |
| 13 | `{w}_surface_wet_frac` | `%.4f` | Fraction 0..1 of this wheel's contact samples on wet/water surface (`TourBrakeSurface`/contact wetness) |
| 14 | `{w}_surface_mu_scale` | `%.4f` | Effective brake surface μ multiplier used for this wheel (`SurfOut.MuScale[I]` in `UltraDrive.cpp`) |
| 15 | `{w}_drive_torque_Nm` | `%.3f` | Applied drive torque at this wheel (front: half of front axle drive after cut; rear: per-motor torque after cut; 0 on coast/brake) |

Aggregate block (after the 4 × 15 per-wheel columns):

| # | Column | Format | Meaning / unit |
|---:|---|---|---|
| 1 | `abs_mode` | `%d` | 0 = off/threshold (ABS disabled or threshold mode), 1 = slip-target enabled |
| 2 | `abs_enabled` | `%d` | `BrakeControllerConfig.Abs.bEnabled ? 1 : 0` (active/compat/CLI/settings value actually applied) |
| 3 | `ebd_enabled` | `%d` | `BrakeControllerConfig.Ebd.bEnabled ? 1 : 0` |
| 4 | `ebd_base_share` | `%.4f` | Configured base front share (`Config.Ebd.BaseFrontShare`, GT3 0.668) |
| 5 | `ebd_rear_share` | `%.4f` | `1 - brake_ebd_front_share` |
| 6 | `ebd_front_delta_Nm` | `%.3f` | Front axle EBD torque delta vs fixed base split (`sum(FL,FR) - (sum(FL,FR,RL,RR)) * ebd_base_share`) |
| 7 | `ebd_rear_delta_Nm` | `%.3f` | Rear axle EBD torque delta vs fixed base split (`ebd_front_delta_Nm + ebd_rear_delta_Nm == 0` when total unchanged) |
| 8 | `assist_mode` | `%d` | `AssistConfig.Mode` (`TourDrivetrain::EDriveMode` numeric tag) |
| 9 | `assist_tc_level` | `%.4f` | `AssistConfig.TcLevel` [0,1] |
| 10 | `assist_tc_target_slip` | `%.4f` | `AssistConfig.TcTargetSlipRatio` (ProductionGT 0.11) |
| 11 | `assist_esc_level` | `%.4f` | `AssistConfig.EscLevel` [0,1] |
| 12 | `assist_vector_level` | `%.4f` | `AssistConfig.VectorLevel` [0,1] |
| 13 | `assist_launch_level` | `%.4f` | `AssistConfig.LaunchLevel` (0 or 1 from settings `Launch`) |
| 14 | `assist_vector_Nm` | `%.2f` | Torque-vectoring yaw-moment request (Nm; separate from `assist_esc_yaw_Nm`) |
| 15 | `assist_launch_active` | `%d` | `FOutput.bLaunchActive ? 1 : 0` (true while stage 1/2) |
| 16 | `assist_launch_stage` | `%d` | 0 idle/off/disarmed, 1 armed (first standstill full-throttle), 2 ramping/active, 3 completed, 4 aborted |
| 17 | `assist_launch_aborted` | `%d` | `FOutput.bLaunchAborted ? 1 : 0` (latched on abort; stage 4) |
| 18 | `assist_yaw_target_rads` | `%.5f` | `FOutput.YawRateTargetRad` (rad/s) |
| 19 | `assist_yaw_error_rads` | `%.5f` | `FOutput.YawRateErrorRad` (rad/s) |
| 20 | `assist_sideslip_rad` | `%.5f` | Sideslip input `VS.AssistSideslipRad` (rad) |
| 21 | `assist_tc_events` | `%d` | `AssistState.TcEvents` cumulative |
| 22 | `assist_esc_events` | `%d` | `AssistState.EscEvents` cumulative |
| 23 | `assist_launch_runs` | `%d` | `AssistState.LaunchRuns` cumulative |
| 24 | `assist_launch_aborts` | `%d` | `AssistState.LaunchAborts` cumulative |
| 25 | `hud_abs_active` | `%d` | HUD ABS indicator state (mirrors `brake_abs_active`) |
| 26 | `hud_ebd_active` | `%d` | HUD EBD indicator: EBD enabled && braking && `abs(share - base) > 0.002` |
| 27 | `hud_tc_active` | `%d` | HUD TC indicator (mirrors `assist_tc_active`) |
| 28 | `hud_esc_active` | `%d` | HUD ESC indicator (mirrors `assist_esc_active`) |
| 29 | `hud_vector_active` | `%d` | HUD torque-vectoring indicator (`|assist_vector_Nm| > 1` or TV brake delta active) |
| 30 | `hud_launch_active` | `%d` | HUD launch indicator (mirrors `assist_launch_active`) |
| 31 | `hud_assist_warning` | `%d` | HUD warning: `brake_warning` or any assist fault/floor flag |

Exact appended header block (one line, keep this order; append after
`rr_abs_cycles` in both writers):

```
,fl_wheel_omega_rads,fl_omega_slip_ratio,fl_lockup,fl_wheelspin,fl_assist_tc_cut,fl_assist_drive_cut,fl_assist_esc_brake_Nm,fl_assist_tv_brake_Nm,fl_abs_target_slip,fl_abs_slip,fl_abs_scale,fl_ebd_brake_delta_Nm,fl_surface_wet_frac,fl_surface_mu_scale,fl_drive_torque_Nm,fr_wheel_omega_rads,fr_omega_slip_ratio,fr_lockup,fr_wheelspin,fr_assist_tc_cut,fr_assist_drive_cut,fr_assist_esc_brake_Nm,fr_assist_tv_brake_Nm,fr_abs_target_slip,fr_abs_slip,fr_abs_scale,fr_ebd_brake_delta_Nm,fr_surface_wet_frac,fr_surface_mu_scale,fr_drive_torque_Nm,rl_wheel_omega_rads,rl_omega_slip_ratio,rl_lockup,rl_wheelspin,rl_assist_tc_cut,rl_assist_drive_cut,rl_assist_esc_brake_Nm,rl_assist_tv_brake_Nm,rl_abs_target_slip,rl_abs_slip,rl_abs_scale,rl_ebd_brake_delta_Nm,rl_surface_wet_frac,rl_surface_mu_scale,rl_drive_torque_Nm,rr_wheel_omega_rads,rr_omega_slip_ratio,rr_lockup,rr_wheelspin,rr_assist_tc_cut,rr_assist_drive_cut,rr_assist_esc_brake_Nm,rr_assist_tv_brake_Nm,rr_abs_target_slip,rr_abs_slip,rr_abs_scale,rr_ebd_brake_delta_Nm,rr_surface_wet_frac,rr_surface_mu_scale,rr_drive_torque_Nm,abs_mode,abs_enabled,ebd_enabled,ebd_base_share,ebd_rear_share,ebd_front_delta_Nm,ebd_rear_delta_Nm,assist_mode,assist_tc_level,assist_tc_target_slip,assist_esc_level,assist_vector_level,assist_launch_level,assist_vector_Nm,assist_launch_active,assist_launch_stage,assist_launch_aborted,assist_yaw_target_rads,assist_yaw_error_rads,assist_sideslip_rad,assist_tc_events,assist_esc_events,assist_launch_runs,assist_launch_aborts,hud_abs_active,hud_ebd_active,hud_tc_active,hud_esc_active,hud_vector_active,hud_launch_active,hud_assist_warning
```

Existing columns that remain unchanged and are relied on by the tool:
`{w}_kappa`, `{w}_relax_kappa`, `{w}_abs_active`, `{w}_abs_duty`,
`{w}_abs_cycles`, `{w}_brake_torque_Nm`, `{w}_brake_regen_Nm`, `{w}_brake_bar`,
`{w}_surface`, `{w}_surface_kerb_frac`, `{w}_surface_grass_frac`,
`brake_abs_active`, `brake_locked`, `brake_ebd_front_share`, `assist_tc_cut`,
`assist_drive_cut`, `assist_tc_active`, `assist_esc_yaw_Nm`,
`assist_esc_active`, `assist_launch_scale`, `launch_scale` (legacy),
`brake_warning`.

Data sources (lead): `TourAssists::FOutput` already has `DriveCut[4]`,
`BrakeDeltaNm[4]`, `YawMomentRequestNm`, `LaunchScale`, `bLaunchActive`,
`bLaunchAborted`; add `TcCutWheel[4]` and a separate vectoring request/brake
delta if `VectorLevel` is wired separately. `UltraDrive.cpp` already reads
`CBOut.Wheel[I].AbsTargetSlip/EstimatedSlip/AbsScale`, `friction/regen/handbrake/
esc torque`, `EbdFrontShare`, and `TourBrakeSurface` `MuScale[I]`; copy them into
`FOutput`/`FWheel` (keeping existing fields' meanings) and log in both writers.
Wheel omega/lockup/spin can come from the Step 3 wheel-dynamics state or the
existing omega estimate; if wheel dynamics are not yet simulated, log the
`speed/R` estimate and mark `{w}_omega_slip_ratio` accordingly, and keep
`{w}_lockup`/`{w}_wheelspin` consistent with `bLocked`/TC comparator so the bench
never fabricates evidence.

### 5.2 New / extended log lines

1. **`TOUR ASSIST config`** — log once at startup and on any live settings apply
   (main path, independent of the settings branch):

```
TOUR ASSIST config abs=%d ebd=%d tc=%.4f esc=%.4f vector=%.4f launch=%d mode=%d tc_target_slip=%.4f esc_max_yaw_Nm=%.1f esc_min_speed_mps=%.1f brake_mode=%s physics_mode=%d
```

Example Step 3-compatible line:
`TOUR ASSIST config abs=1 ebd=1 tc=0.2500 esc=0.3500 vector=0.3000 launch=1 mode=3 tc_target_slip=0.1100 esc_max_yaw_Nm=900.0 esc_min_speed_mps=8.0 brake_mode=race physics_mode=1`.
`Tools\DriverAssistBench.py` parses this line (and the existing settings-branch
`TOUR settings ... abs=... ebd=... tc=... esc=... vector=... launch=...`
summary) for config resolution; telemetry config columns take precedence for
per-capture checks.

2. **`TOUR ASSIST scenario`** — one line per integrated scenario, plus a summary
   marker:

```
TOUR ASSIST scenario name=%s status=PASS|FAIL abs_enabled=%d ebd_enabled=%d tc_level=%.2f esc_level=%.2f vector_level=%.2f launch_level=%.0f lockup_frac=%.4f max_slip=%.4f stop_m=%.2f yaw_err_rms=%.5f sideslip_peak_deg=%.2f stage_max=%d notes="%s"
TOUR ASSIST PASS cases=%d
```
(or `TOUR ASSIST FAIL cases=%d failed=%d`). Scenario names include `abs_on_dry`,
`abs_off`, `tc_levels`, `esc_sine_steer`, `esc_lift_off`, `vector_levels`,
`launch_ramp`, `ebd_balance`, `mixed_surface_wet`, `hud_cli_settings`; the tool
uses these to mark `assist` coverage and per-feature categories and fails any
`status=FAIL`/`TOUR ASSIST FAIL`.

3. Existing lines stay unchanged and are parsed: `TOUR BRAKESTOP ...`,
   `TOUR BRAKESTOP abs_off locked=%d stable=%d`,
   `TOUR BRAKESTOP rate_spread ...`, `TOUR ASSISTS modes tc=[...] esc=[...]
   vec=[...]`, `TOUR C4 ...`, `TOUR GROUND PASS ...`, `TOUR sampling ...`,
   `TOUR seams and crossings ...`, `TOUR contact cost ...`, `TOUR AI ...`,
   `TOUR STRAIGHT PASS`, `TOUR PROBE/LAP/SMOKE PASS`,
   `TOUR FORCE GRAPH PASS/FAIL`.

### 5.3 Study / sweep JSON accepted by `Tools\DriverAssistBench.py`

The tool consumes W3/study artifacts generically; no new C++ writer is required.
Two recognized row protocols (top-level list or `{"protocol": ..., "rows": [...]}`):

**`assist_sweep_v1`** (for W3 numerics/level sweeps; one row per assist/level):

```json
{
  "protocol": "assist_sweep_v1",
  "rows": [
    {"assist": "tc", "level": 0.0, "intervention": 0.0, "status": "PASS"},
    {"assist": "tc", "level": 0.25, "intervention": 0.2, "status": "PASS"},
    {"assist": "tc", "level": 1.0, "intervention": 0.6, "status": "PASS"},
    {"assist": "abs", "level": 1.0, "abs_enabled": true, "lockup_frac": 0.0, "intervention": 0.9},
    {"assist": "abs", "level": 0.0, "abs_enabled": false, "lockup_frac": 1.0, "intervention": 0.0},
    {"assist": "ebd", "level": 0.0, "intervention": 0.0, "ebd_share": 0.668},
    {"assist": "ebd", "level": 1.0, "intervention": 0.3, "ebd_share": 0.705}
  ]
}
```

Recognized keys: `assist` (or `aid`/`system`, or infer from `abs`/`tc`/`esc`/
`launch`/`ebd`/`vector` keys), `level`/`setting`/`mode_level`, intervention
metric (`intervention` preferred; aliases `tc_cut_max`, `max_cut`, `esc_yaw_max`,
`yaw_moment_nm`, `vector_yaw_max`, `tv_brake_max`, `launch_intervention`,
`launch_active_frac`, `ebd_share_dev`), `abs_enabled`/`enabled`/`mode`,
`lockup_frac`/`lock_frac`/`lockup`/`max_slip`, `status`/`result`/`pass`.
The tool gates `level 0` neutrality, non-decreasing intervention with level
(tolerance 0.005), and ABS lockup ordering (disabled > enabled; enabled lockup
within tolerance); it reports `mode_order`/`assist`/`abs_on`/`abs_off` coverage.

**Kerb-like sweep JSON** (`kerb_sweep_v1` or list): recognized `method`/`model`,
`speed_kph`/`kph`, `kerb_width_cm`/`width_cm`/`kerb_width_m`, `detected`/`hit`;
the tool summarises misses per method, gates candidate methods (non-baseline)
to 0 misses and reports baseline `single_ray`/`legacy` as informational — this
lets Step 3 consume any W3 kerb-like sweep JSON without editing Step 2 tools.

**Generic `Step03-NumericsResults.json`** (any nested dict/list not matching the
above): numeric finiteness is checked (NaN/Infinity rejected), top-level keys and
assist-related key count are summarised; if no assist-related keys exist the
tool reports `study_assist_fields: NOT LOGGED` rather than inventing values.
W3 can opt into full ordering gates by adding an `assist_sweep_v1` section/rows.

### 5.4 HUD contract

`FTourTelemetry` (`Source\UnrealTour\TourDisplay.h`) additive public fields
(keep existing `bBrakeAbs`, `bBrakeAssist`, `bBrakeWarning` and `Brake*` fields
unchanged):

```cpp
bool bAbsActive=false, bEbdActive=false, bTcActive=false, bEscActive=false,
     bVectorActive=false, bLaunchActive=false;
int32 AbsMode=0, LaunchStage=0;
double TcCut=0., EscYawMomentNm=0., LaunchScale=1.;
```

`TourMode.cpp` populates them from the same `Powertrain`/`FVehicleState` snapshot
as the telemetry columns; `bBrakeAbs` remains populated as `bAbsActive` for
backward compatibility with existing HUD/audio code. `TourDisplay.cpp` draws a
compact assist line (e.g. `ABS EBD TC ESC TV LC` indicators with active/fault
colour) using these fields; when HUD is hidden the Settings overlay still draws.
Mapping to logged columns: `hud_abs_active=brake_abs_active`,
`hud_tc_active=assist_tc_active`, `hud_esc_active=assist_esc_active`,
`hud_launch_active=assist_launch_active`,
`hud_vector_active=(|assist_vector_Nm|>1 || any |assist_tv_brake_Nm|>0.1)`,
`hud_ebd_active=(ebd_enabled && brake>0.05 && |share-base|>0.002)`,
`hud_assist_warning=(brake_warning || any assist fault/floor flag)`.
HUD flags must be binary and match the underlying signals (tool gate mismatch
fraction <=2 %, aim 0).

### 5.5 Settings branch (`orca/settings-page` @ `23ca47d`) read-only verification and compatibility

Verified read-only through `git show 23ca47d:...` (branch based on `6477b1b`,
not merged into `2dd6429`; no settings-page worktree files were modified):

- **Persistent fields** (`TourSettings.h`, `FTourSettings`): `PhysicsMode`
  (`Overhaul` default / `Compat`), `BrakeMode="race"`, `bBrakeAssist=false`,
  `GripScale=1.0`, `bAbs=true`, `bEbd=true`, `TcLevel=0.25`, `EscLevel=0.35`,
  `VectorLevel=0.30`, `bLaunchControl=true` (plus display/audio/controls).
- **Exact option contract** (`TourSettings.cpp` `Options()` / `Validate()`):
  | UI label | Section | Key | Kind | Range/step | Default | `ApplyPhysics` target |
  |---|---|---|---|---|---|---|
  | ABS (Slip-Target) | `Brakes` | `ABS` | Toggle | 0/1 | `1` | `State.BrakeControllerConfig.Abs.bEnabled = Settings.bAbs` |
  | EBD (Brake Balance) | `Brakes` | `EBD` | Toggle | 0/1 | `1` | `State.BrakeControllerConfig.Ebd.bEnabled = Settings.bEbd` |
  | Traction Control | `Assists` | `TC` | Slider | `0.00..1.00` step `0.05` | `0.25` | `State.AssistConfig.TcLevel = Settings.TcLevel` |
  | Stability Control (ESC) | `Assists` | `ESC` | Slider | `0.00..1.00` step `0.05` | `0.35` | `State.AssistConfig.EscLevel = Settings.EscLevel` |
  | Torque Vectoring | `Assists` | `Vector` | Slider | `0.00..1.00` step `0.05` | `0.30` | `State.AssistConfig.VectorLevel = Settings.VectorLevel` |
  | Launch Control | `Assists` | `Launch` | Toggle | 0/1 | `1` | `State.AssistConfig.LaunchLevel = Settings.bLaunchControl ? 1.0 : 0.0` |
  `Validate()` clamps `TcLevel/EscLevel/VectorLevel` to `[0,1]` with fallbacks
  `.25/.35/.30`; `Equals`/`PhysicsEquals` include all six fields.
- **Exact `ApplyPhysics`** (`TourSettings.cpp:964-996`): if
  `Settings.PhysicsMode == EPhysicsMode::Compat`, call `State.ResetCompat()` and
  return immediately (so all active-only assist settings are ignored in compat;
  `TourSettingsTests` asserts compat state has `Abs.bEnabled == false` and
  `AssistConfig` neutral). Otherwise `State.Reset()` (GT3 race brake package +
  `ProductionGT` assists), apply non-`race` brake profile if requested, then
  assign the six fields above. Defaults match `FVehicleState::Reset()` exactly;
  `UnrealTour.Settings.Model`, `UnrealTour.Settings.Apply`, `Settings.UI`
  verify defaults, INI round-trip, CLI precedence, live apply and rollback;
  `Check.cmd` on the branch lists `Settings.Model` and `Settings.Apply`;
  `Docs\Settings.md` reports 51 automation tests on that branch.
- **CLI status on settings branch**: `ParseCommandLine` currently has overrides
  for `-TourPhysicsCompat`, `-TourPhysicsMode=`, `-TourBrakeMode=`,
  `-TourBrakeAssist[=0|1]`, `-TourNoBrakeAssist`, `-TourGripScale=`,
  `-TourCap=`, `-TourNoCue/-TourCue`, display/audio/steering flags and
  `-TourUseUserSettings/-TourIgnoreUserSettings/-TourResetSettings/
  -TourSettingsFile=`; **no CLI overrides exist yet for ABS/EBD/TC/ESC/Vector/
  Launch**. `FCliOverrides` has no fields for them.
- **Proposed additive CLI flags (compatible with the branch)**:
  - Add to `FCliOverrides`: `TOptional<bool> Abs, Ebd, LaunchControl;
    TOptional<double> TcLevel, EscLevel, VectorLevel;`.
  - Parse in `ParseCommandLine`: `-TourAbs=0|1` (+ `-TourNoAbs`),
    `-TourEbd=0|1` (+ `-TourNoEbd`), `-TourTc=0.00..1.00`,
    `-TourEsc=0.00..1.00`, `-TourVector=0.00..1.00`,
    `-TourLaunch=0|1` (+ `-TourNoLaunch`). (If exact bare keys `ABS`, `EBD`,
    `TC`, `ESC`, `Vector`, `Launch` must also be accepted on the command line,
    parse them as aliases of these flags; the required persistent/INI keys remain
    exactly `[Brakes] ABS/EBD` and `[Assists] TC/ESC/Vector/Launch`.)
  - In `Resolve`, apply `Abs/Ebd/TcLevel/EscLevel/VectorLevel/LaunchControl`
    after saved INI values and before defaults unchanged; add each active flag to
    `ActiveOverrides` for the summary line; still let `-TourPhysicsCompat` win
    (compat resets and ApplyPhysics returns early).
  - Precedence stays built-in defaults < saved `UserSettings.ini` < explicit CLI;
    deterministic test/benchmark sessions continue to ignore `UserSettings.ini`
    (so baseline captures do not drift) and `-TourUseUserSettings` /
    `-TourSettingsFile=` still force loading.
- **Adding Step 3 parameters without breaking `ApplyPhysics`**:
  1. Append new tuning fields to `TourAssists::FConfig`/`TourBrakeController::
     FConfig` **after** existing fields with defaults reproducing the current
     merged behavior (`ProductionGT`/`GT3Race`); never reorder/rename existing
     fields.
  2. Append new `FTourSettings` fields after existing ones with defaults that
     keep `ApplyPhysics(Defaults)` identical to `FVehicleState::Reset()` (the
     settings Apply test asserts this equality; if `ProductionGT`/`GT3Race`
     defaults change in Step 3, update settings defaults in lockstep or keep the
     old defaults as the rollback profile).
  3. Add new option descriptors at the end of their sections in `Options()`,
     extend `Validate` clamps/fallbacks, `GetBoolField`/`GetDoubleField`/
     `SetBoolField`/`SetDoubleField`, `Equals` and `PhysicsEquals` (physics-only
     fields must be in `PhysicsEquals` so live apply resets physics only when
     physics changed).
  4. Extend `ApplyPhysics` **appending** assignments after the existing six
     lines; keep the `if (Compat) { ResetCompat(); return; }` early return, and
     keep `State.Reset()` first. Do not change the meaning of the six existing
     assignments or their order.
  5. Append new keys to `SettingsSummary` after `launch=%d` (existing
     `key=value` parsers tolerate additional keys; `DriverAssistBench.py`
     parses `TOUR settings` and `TOUR ASSIST config` by key name, not order).
  6. Keep `TourSettingsTests.cpp` existing assertions passing; add new assertions
     in a new test path or appended checks, and add `Settings.Model/Apply` (and
     new Step 3 assist tests) to `Check.cmd`.
  7. Merge note: settings branch is based on `6477b1b` (pre-Step 2), while Step 3
     merges onto `2dd6429`; conflicts expected in `Check.cmd`,
     `TourMode.cpp`, `TourActiveDefaultsTests.cpp` tolerance and docs; resolve
     by keeping Step 2 contact/telemetry blocks and Step 3 assist columns, and
     do not reorder existing telemetry columns.

---

## 6. Acceptance / regression matrix (Step 3)

All gates are enforced by `Tools\DriverAssistBench.py` (capture/log/JSON
checks) plus the existing untouched tools/tests (`PhysicsBench.py`,
`BrakeAnalysis.py`, `TestUltra.py`, `TestRacingDriver.py`, `TestManual.py`,
`ForceGraphReport.py`, `ContactSweepBench.py`, `ContactCostReport.py`,
`CheckGround.ps1`, `Build.cmd`, `Check.cmd`, `UnrealTour.Settings.*`). Default
target overrides are `--target KEY=VALUE`; baseline Active/Compat tolerances are
embedded from `Docs\PhysicsBaseline*.json`.

### 6.1 Baseline preservation and regression gates

| # | Gate / requirement | Target / budget | Tool / check | Rollback trigger |
|---:|---|---|---|---|
| 1 | Straight captures 30/60/120/240 + compat present & PASS | all `TOUR STRAIGHT PASS`; compat `physics_mode=0` | DB `straight_markers`; `PhysicsBench.py` | missing/fail |
| 2 | Straight acceleration envelope (active) | 0–100 2.38202 ±0.03 s; 0–200 5.865264 ±0.05 s; 0–300 14.01461 ±0.08 s; 400 m 9.25365 ±0.02 s / 252.8307 ±0.8 km/h; peak 361.8365 ±1.0 km/h | DB `straight_baseline:*` | any delta over tolerance |
| 3 | Straight stopping envelope (active) | 300–100 **186.02 ±4 m** (and 170–200 m); 300→0 <=235 m (baseline 212.92); 200→0 88–112 m (102.09); 100–0 23–30 m (**26.90**); abs off/dry gates separate §6.2 | DB `straight_baseline:brake*`, `straight_stop_*_gate` | any exceed |
| 4 | Compat rollback straight | 0–100 2.38834 ±0.02; 400 m 9.24533 ±0.01; peak 361.773 ±0.5; 100–0 32.168 ±0.15; 300–100 236.86 ±1.0; 300→0 269.03 ±1.5 | DB `straight_baseline:*` (compat) + `PhysicsBench.py` | any delta |
| 5 | Straight rate spread | 400 m spread across 30/60/120/240 <=0.012 s (baseline 8.88–9.56 ms); 300→100 spread <=0.5 % (baseline 0.12 %) | DB `straight_rate_spread_400m`; `BrakeAnalysis.py` | > limits |
| 6 | Stop monotonicity | speed never increases >0.2 m/s during brake-only stop | DB `straight_stop_monotonic`; `BrakeAnalysis.py` | violation |
| 7 | Force / energy / grip identities | force identity max <=0.02 N (baseline 0.002); battery identity max <=0.002 kW (baseline 0.000); regen <=400.001 kW and `regen_N<=brake_N+0.1`; grip overshoot <=0.5 N +1 % grip; finite captures | DB `force_identity`, `battery_energy_identity`, `regen_power_cap`, `regen_brake_share`, `grip_circle` | any exceed |
| 8 | Loop ledger (Chaos/straight) | normal p99 <=1 %W / max <=5 %W; gravity spread <=0.05 N and implied g in [9.70,9.90]; aero down/drag <=50 N; tire fx/fy p99 <=2 %W / max <=10 %W; `loop_clamped=0`; force lag <=1 | DB `loop_*` checks | any exceed |
| 9 | Power/telemetry alignment | row diff <=1, max |time diff| <=1e-3 s (baseline 5e-7) | DB `telemetry_alignment` | mismatch |
| 10 | AutoDrive 2-lap 60 Hz | lap 1 <= **138.936 s** (138.436 +0.50), lap 2 <= **138.417 s** (137.917 +0.50), other laps <=140.0 s; contactLoss 0; `TOUR AI PASS laps=2`; `TestRacingDriver.py` exit 0 | DB `autodrive_2lap`; `TestRacingDriver.py` | any lap over or contactLoss |
| 11 | Check.cmd / editor tests | exit 0; 0 failed; all 27 named paths present; count >=48 (record merged count, expect >=49 with ContactFootprint; add `Settings.Model/Apply` when settings merged); Smoke/Probe/LapTest PASS | DB `editor_tests`, `check_cmd_gate_tests`, `check_cmd_extras`, `settings_tests`; `Check.cmd` | any fail/missing |
| 12 | Manual scripted | 4 batches x 7 scenarios clean (`TestManual.py` exit 0) | `ManualTrials.ps1 -Batch 14` + `TestManual.py 14` | any violation |
| 13 | Ground matrix | 30/60/120 Hz `TOUR GROUND PASS errors=0` frames 969/1938/3876 | DB `ground_gates`, `ground_rates`; `CheckGround.ps1` | any FAIL/error |
| 14 | Sampling / seams | skipped 0/64; impulse <=2 % (baseline 0.749 %); crest <=0.25 cm (0.244); seams mismatches 0, wallRejected=1 | DB `sampling_accuracy`, `seams_crossings` | exceed/mismatch |
| 15 | C4 fixed/replay | fixed 3072/0/0; replay PASS cases>=3072 failures=0; Chaos failures=0; repeat replay digests identical | DB `c4_*`; `CheckGround.ps1 -C4 -ReplayLog` | any fail/miss |
| 16 | Contact CPU / total physics | contact p99 <=750 us, worst8 <=6000 us (Step 2 baseline 211/206/227 us, 1.70/1.64/1.97 ms); total physics <=2.0 ms @60 Hz / <=1.0 ms @120 Hz | DB `contact_cost_budget`; `ContactCostReport.py` | exceed (rerun once on quiet machine if host hitch; keep both logs) |
| 17 | Force graphs | race60 + straight120 `TOUR FORCE GRAPH PASS`, identity max <=0.5 N | DB `force_graph`; `ForceGraphReport.py` | FAIL |
| 18 | Physics loop determinism | replay digest/force digest identical across frame patterns (Step 1 baseline 8777567193938657577 / 2209294801033672011) | `UnrealTour.Drive.PhysicsLoop`; DB log checks | mismatch |

### 6.2 Driver-assist behaviour gates

| # | Gate / requirement | Quantitative target | Tool / check | Rollback trigger |
|---:|---|---|---|---|
| 19 | ABS enabled, dry braking | ABS active observed during dry braking; cycles >=5; duty in [0,1] (baseline duty ~0.97, harness 19 cycles / straight ~111); `abs_mode=1`; target slip in [0.035, 0.145]; scale in [0.02,1]; lockup flags 0 and omega-lock fraction <= `max_abs_lock_frac` (default 0.0 = zero locked/omega-lock samples; any looser override requires owner sign-off); 300→100 <=200 m, 100→0 23–30 m | DB `abs_enabled_active_observed`, `abs_enabled_no_lockup`, `abs_per_wheel_ranges`, `abs_mode_consistency`; `TOUR BRAKESTOP active_*` | any lockup on dry / no ABS activity / target out of range |
| 20 | ABS disabled (`-TourAbs=0` / EBD settings) | `abs_active=0`, cycles=0; lockup observable: `brake_locked`/per-wheel `{w}_lockup` observed (>=1 braking sample) OR omega `omega*R/|v| <0.2` on >=1 % braking samples OR max |slip| >0.30; stop distance >= ABS-on distance; stable/straight (finite, drift bounded) | DB `abs_off_no_abs_active`, `abs_off_lockup_observable`, `abs_off_mode_consistency`; log `TOUR BRAKESTOP abs_off locked=1` | no lockup evidence / ABS active when off |
| 21 | ABS mode/level ordering | Off <= low <= high intervention: ABS on active & lockup 0; ABS off lockup > on lockup; `abs_mode` in {0,1} consistent with enable; if ABS level modes added, intervention non-decreasing | DB `abs_on_off_ordering`, `level_ordering_*` (if levels added), `abs_mode_consistency` | ordering violation |
| 22 | TC/TCS levels & per-wheel spin | Level 0: cut=0, `tc_active=0` (neutral, baseline accel unchanged); levels 0.25/0.5/1.0: max/mean per-wheel cut non-decreasing (tol 0.005); `assist_tc_cut` == max per-wheel tc cut ±0.01; `assist_drive_cut` == max per-wheel drive cut ±0.01; cut>0.01 on spinning wheels in >=50 % of wheelspin samples; max-cut wheel has slip >= others' mean in >=50 % rows (target >0.9); cuts in [0,0.95]; braking disables TC; low speed (<2 m/s) no cut; 0–100/400 m preserved at default .25 | DB `tc_*`, `level_ordering_tc`; scenario `tc_levels` | any ordering/bounds violation; off not neutral |
| 23 | ESC modes/sine steer/lift-off | `|assist_esc_yaw_Nm| <= esc_max_yaw` (production 900 Nm, generic 1800 Nm); active flag consistent (`|yaw|>1`); active only speed >=7.5–8 m/s; deadband zero; yaw moment sign matches yaw-error proxy >=0.6 (aim >=0.9); response proxy observable (yaw rate >0.05 dps or sideslip >0.05° or lateral g >0.01); ESC 0 neutral; levels 0/0.35/1.0 ordering; ESC on (default/1.0) reduces peak body slip / yaw-rate error vs off by >=5 % / >=10 % in lift-off/sine-steer scenario (calibrate exact baseline in scenario record) | DB `esc_*`, `level_ordering_esc`; scenario `esc_sine_steer`, `esc_lift_off` | bound/sign/order violation; off not neutral; no response |
| 24 | Torque vectoring (separate from ESC) | `VectorLevel` wired in `TourAssists::Step` separately from ESC; Off (`-TourVector=0`): `assist_vector_Nm=0`, `{w}_assist_tv_brake_Nm=0`; levels 0/0.30/1.0: intervention non-decreasing (tol 0.005); `|assist_tv_brake_Nm| <= 2500 Nm` generic (production target <=350 Nm/wheel from 900*0.35); per-wheel sign produces yaw sign matching `assist_vector_Nm`; `-TourVector=0` does not change ESC baseline | DB `vector_*`, `level_ordering_vector`; scenario `vector_levels` | unwired/ordering/sign/bound failure |
| 25 | Launch control | Levels 0/1: Off neutral (scale=1 ±0.001, active=0, stage=0, no abort); on: stage monotone 0→1→2→3 (or abort 4), `assist_launch_active=1` iff stage 1/2, scale in [0,1] non-decreasing within active episode (tol 0.002), resets to 1.0 after episode (tol 0.01); abort on sustained overslip (>0.45 for 0.15 s) latches stage 4/aborted=1/scale=1; cumulative runs/aborts monotone; 0–100 2.3820 ±0.03 s and 400 m 9.2537 ±0.02 s preserved; activity observable on standstill full-throttle capture | DB `launch_*`, `level_ordering_launch`; scenario `launch_ramp` | scale decrease, wrong stage, off active, abort missing |
| 26 | EBD | Enabled: `brake_ebd_front_share` in [0.55,0.76] (base .668; baseline mean .705), starts near base, responds to load transfer; slew `|d share/dt| <= 8.0/s *1.05`; `ebd_enabled=1`; deltas front+rear sum 0 ±5 Nm, delta sign follows share-base >=95 % rows; per-wheel delta sums match axle deltas ±5 Nm;Disabled: share fixed at base ±0.001, delta 0 ±5 Nm, stopping distance >= enabled baseline envelope | DB `ebd_share_range`, `ebd_disabled_fixed_share`, `ebd_share_slew`, `ebd_delta_sum_zero`, `ebd_delta_sign`, `ebd_per_wheel_delta_sum`, `ebd_disabled_zero_delta`; scenario `ebd_balance` | range/slew/sign failure |
| 27 | Mixed-surface / wet | Surface fractions in [0,1] and kerb+grass+wet sum <=1; surface kind in {-1,0,1,2,3}; surface_mu_scale in [0.05,2.0]; μ ordering dry (1.44) > kerb (1.275) > wet (1.086) > gravel (0.708) > grass (0.590); 100→0 harness: dry 27.65 m, wet 35.08 m (tolerance ±10 %), grass ~72.9 m, gravel ~60.7 m; wet 300→100 ~238.2 m finite; ABS/EBD remain active/bounded on wet, no NaN, stable yaw | DB `surface_*`; scenario `mixed_surface_wet`; `BrakeAnalysis.py` bench groups | out-of-range fraction/μ or stop outside band |
| 28 | HUD flags | `hud_*` binary; `hud_assist_flags` (if used) bitmask matches individual flags; mismatch vs underlying states <=2 % samples (aim 0) for ABS/TC/ESC/launch/EBD/vector/warning; HUD line drawn/updated in display test | DB `hud_*`; scenario `hud_cli_settings`; `Display.Telemetry` / UI smoke | mismatch or missing flag |
| 29 | Telemetry / CLI / settings contract | New schema exactly **400 power / 358 telemetry** columns; existing 309/267 unchanged/order-preserved; new block appended after `rr_abs_cycles` in both files same order; alignment check PASS; `step3_telemetry_contract` PASS and `--strict` PASS; `TourSettings::Apply/Model/UI` PASS; defaults match `Reset()`; INI keys `ABS/EBD/TC/ESC/Vector/Launch` round-trip; CLI flags `-TourAbs/-TourEbd/-TourTc/-TourEsc/-TourVector/-TourLaunch` override INI; compat ignores active settings; `TOUR ASSIST config` summary matches applied values | DB `step3_telemetry_contract`, `telemetry_alignment`, `--strict`; `UnrealTour.Settings.*`; `TOUR settings` / `TOUR ASSIST config` | schema/order break, Apply regression, CLI precedence failure |

### 6.3 Performance and determinism budgets

- **Per-step assist cost:** `UnrealTour.Assist.Perf` (proposed) records
  `TourAssists::Step` <= **2.0 us/call** and 4-wheel `TourBrakeController::Step`
  <= **2.0 us/call** (braking baseline measured 0.834 us in
  `UnrealTour.Drive.BrakeRobustness`); total physics remains <=2.0 ms/frame @60 Hz
  and <=1.0 ms/frame @120 Hz.
- **Capture/telemetry overhead:** 91 appended columns add <=5 % to the gameplay
  tick (reference Step 1 `telemetry.csv wall_ms`: mean 0.548 ms, p99 1.218 ms;
  Step 2 contact p99 budgets 750/6000 us); no dynamic allocation per step, no
  per-frame logging file open/close.
- **Determinism:** repeated stop-harness runs for every scenario produce
  identical digests and metrics within 1e-9 (or 1e-6 for CSV); fixed-timestep
  repeated captures reproduce metrics within 1e-6; straight rate spread budgets
  §6.1 #5; physics-loop replay digests unchanged; level sweeps deterministic
  across repeats.
- **Host-jitter rule:** a single p99/worst8 or timing spike on a busy machine is
  rerun once; keep both logs and only treat repeated exceedance as a budget
  regression (Step 1/2 precedent).

### 6.4 Rollback criteria and switches

Rollback to pre-Step-3 behavior (or disable the affected assist subsystem) is
required if any of:

- any baseline preservation gate (§6.1) fails without an explicit owner
  re-baseline decision (straight envelope, AutoDrive >138.936/138.417 s or
  contactLoss >0, C4/Ground/sampling/seams, contact/total physics budget,
  editor/Check.cmd/Manual/force graph/physics-loop digest, identity/ledger);
- ABS shows lockup on dry while enabled, fails to activate, or ABS-off does not
  produce observable lockup / stays ABS-active;
- TC/ESC/vector/launch level ordering is violated (including level 0 not
  neutral), per-wheel cut distribution is inconsistent with slip/spin, or launch
  scale decreases within an episode / stage jumps invalidly;
- EBD share leaves [0.55,0.76], exceeds 8.0/s slew, deltas violate sum/sign, or
  EBD-off is not fixed at base;
- torque vectoring remains unwired / not level-ordered / not separate from ESC;
- any HUD flag mismatches underlying state beyond tolerance, or omitted from the
  display contract;
- any `TourSettings.Model/Apply/UI` test fails or `ApplyPhysics` defaults no
  longer match `Reset()`, or CLI precedence/compat rollback changes;
- schema/order break in existing 309/267 columns, new 400/358 columns missing or
  misaligned, `--strict` fails, or determinism digest mismatch.

Mechanisms:

1. **Whole-physics rollback:** `-TourPhysicsCompat` / `FVehicleState::ResetCompat()`
   (restores road compound/legacy brakes/no assists; must still pass compat
   baseline captures).
2. **Brake/setup rollback:** `-TourBrakeMode=road` (or `sport/wet/endurance/custom`)
   and `-TourBrakeAssist` unchanged.
3. **Assist subsystem rollback (proposed):** `-TourAssistProfile=legacy`
   (or `-TourAssistLegacy`) restores the exact pre-Step-3 `ProductionGT`
   `Assists::FConfig` + `GT3Race` brake controller behavior while keeping code
   and append-only telemetry; individual overrides `-TourAbs=0`, `-TourEbd=0`,
   `-TourTc=0.25`, `-TourEsc=0.35`, `-TourVector=0.30`, `-TourLaunch=1`
   reproduce the baseline assist levels via the settings/CLI contract; per-test
   flags override for scenario isolation. Settings branch keys remain the
   per-user rollback.
4. **Telemetry rollback:** append-only columns/log lines can remain even if a
   feature is disabled; existing tools tolerate extra trailing columns. Keep
   failed capture/log alongside reruns; record owner re-baseline decisions in the
   evidence README.
5. **Code rollback:** `git revert` the Step 3 commit(s) on top of `2dd6429`,
   rerun the same protocol; baseline evidence in
   `Saved\PhysicsProgram\Step03\baseline\` / committed summaries stays intact.

---

## 7. Before/after record templates

### 7.1 Run manifest

| Run ID | Commit | Build time | Command / flags | Output path | Verdict markers | Notes |
|---|---|---|---|---|---|---|
| step3-before-straight120 | `2dd6429` | _fill_ | `-game -nullrhi ... -benchmark -UseFixedTimeStep -FPS=120 -TourStraight -TourStraightTest -TourPowerLog=... -abslog=...` | `Saved\PhysicsProgram\Step03\baseline\straight120` | `TOUR STRAIGHT PASS` | 309 cols |
| step3-before-race60 | `2dd6429` | _fill_ | `... -FPS=60 -TourAI -TourAILaps=2 -TourOutput=... -TourPowerLog=...` | `...\baseline\race60` | `TOUR AI PASS laps=2` | 138.436/137.917 target |
| step3-after-... | _fill_ | _fill_ | same flags + Step 3 flags | `...\Step03\after-step3\...` | | |

### 7.2 Driver-assist scenario record

| Scenario | Level(s) | Config source | Rows/Hz | Max cut/duty/cycles or yaw/delta | Lockup/order/scale | Stop/response metric | Verdict |
|---|---|---|---|---|---|---|---:|
| `abs_on_dry` | on | telemetry `abs_enabled=1` | | | | | |
| `abs_off` | off | `-TourAbs=0` / `abs_mode=0` | | | | | |
| `tc_levels` | 0/.25/.5/1 | `-TourTc=` | | | | | |
| `esc_sine_steer` | 0/.35/1 | `-TourEsc=` | | | | | |
| `esc_lift_off` | 0/.35/1 | `-TourEsc=` | | | | | |
| `vector_levels` | 0/.30/1 | `-TourVector=` | | | | | |
| `launch_ramp` | 0/1 | `-TourLaunch=` | | | | | |
| `ebd_balance` | 0/1 | `-TourEbd=` | | | | | |
| `mixed_surface_wet` | dry/wet/kerb/grass | `-TourBrakeMode=wet` / harness | | | | | |

### 7.3 Regression gate snapshot

| Category | Gate | Before (`2dd6429` documented) | After | Verdict |
|---|---|---|---|---|
| straight active 120 Hz | 0–100 / 400 m / 300→100 / 100→0 | 2.38202 s / 9.25365 s / 186.02 m / 26.90 m | | |
| straight compat | 400 m / 100→0 | 9.24533 s / 32.168 m | | |
| AutoDrive 2-lap | 60 Hz clean | 138.436 / 137.917 s | | |
| editor/Check.cmd | tests / gate paths | 48 documented, 0 fail; merged count _fill_ | | |
| Ground/C4 | PASS / 3072-0-0 | PASS 30/60/120; 3072/0/0 | | |
| contact CPU | p99 / worst8 | 211/206/227 us; 1.70/1.64/1.97 ms | | |
| force graphs | race60/straight120 | PASS | | |
| assist bench | `--self-test` / `--strict` | self-test PASS (181 checks); before `NOT LOGGED` | | |

---

## 8. Deliverable references and file map

| Item | Path |
|---|---|
| Driver-assist benchmark/regression tool | `Tools\DriverAssistBench.py` (`--self-test`, `--json-out`, `--quiet`, `--strict`, `--gates`, `--baseline`, `--target`) |
| This plan | `Docs\PhysicsProgram\Step03-BenchmarkAndRegressionPlan.md` |
| Step 3 evidence index + compact baseline summary | `Docs\PhysicsProgram\evidence\Step03\README.md` |
| Merged-main baseline docs | `Docs\BrakingResults.md`, `BrakingTestMatrix.md`, `BrakingTelemetry.md`, `BrakingCalibration.json`, `BrakingCalibrationGuide.md`, `PhysicsBaseline.json`, `PhysicsBaselineCompat.json` |
| Step 1/2 program docs/evidence | `Docs\PhysicsProgram\Step01-*`, `Step02-*`, `evidence\Step01\`, `evidence\Step02\` |
| Parent read-only old captures | `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1\`, `...\Saved\PhysicsProgram\step2\`, `...\Saved\Logs\` (Step 2 captures are pre-braking-merge: 255/213 cols) |
| Settings branch contract | `orca/settings-page` @ `23ca47d`: `Source\UnrealTour\TourSettings.h/.cpp`, `TourSettingsTests.cpp`, `TourSettingsUiTests.cpp`, `Check.cmd`, `Docs\Settings.md` |
| Proposed C++ touch points (lead) | `TourAssists.h/.cpp` (per-wheel TcCut, TV wiring), `UltraDrive.h/.cpp` (FOutput/FWheel omega/deltas/ABS fields), `TourBrakeController.h/.cpp` (ABS target/slip/scale output), `TourPowerLog.cpp` + `TourRecording.cpp` (91 appended columns), `TourDisplay.h/.cpp` + `TourMode.cpp` (HUD fields/flags), `TourSettings.h/.cpp` (additive settings/CLI only), new Step 3 assist tests/runner |
| Existing untouched tools used | `PhysicsBench.py`, `BrakeAnalysis.py`, `TestUltra.py`, `TestRacingDriver.py`, `TestManual.py`, `ForceGraphReport.py`, `ContactSweepBench.py`, `ContactCostReport.py`, `Tools\Vehicle\CheckGround.ps1`, `Tools\AutoDrive.ps1`, `Tools\ManualTrials.ps1`, `Build.cmd`, `Check.cmd` |
