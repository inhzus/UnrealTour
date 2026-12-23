# Step 1 Physics-Loop Benchmark Protocol and Baseline

Workstream W4 (tooling + protocol) for the UnrealTour physics overhaul, Step 1
(physics loop). This document is the measurement contract for before/after
evidence: exact commands, fields already logged, baseline numbers extracted
from the active captures, and the new log lines required where a field is
missing. No C++ source was edited by this workstream.

Baseline source: parent worktree
`C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul` on branch
`orca/physics-overhaul` at commit `3b23c2a` ("Activate overhaul physics defaults
with tuning and compat rollback"). Captures and logs were read read-only from
`C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsOverhaul\`.
New tools committed on the working branch: `Tools/ForceGraphReport.py`,
`Tools/PhysicsLoopBench.py`; evidence and this protocol under
`Docs/PhysicsProgram/`.

## 1. Environment and tool verification

| Item | Value |
|---|---|
| Engine | Unreal Engine 5.9, `C:\Program Files\Epic Games\UE_5.9` |
| Project | `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\UnrealTour.uproject` |
| Python used | UE bundled `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe` (3.13.17). Verified. |
| System Python | `C:\Users\suun\AppData\Local\Microsoft\WindowsApps\python.exe` is the Microsoft Store stub (version 0.0.0.0); `py` is not installed. Do not rely on `python` on PATH; always call the UE bundled interpreter. |
| Dependencies | Both new tools use the Python 3 standard library only (`argparse`, `csv`, `json`, `math`, `re`, `pathlib`, `tempfile`, `xml`-free SVG string generation). No matplotlib/numpy. |
| Self-tests | `python Tools\ForceGraphReport.py --self-test` -> `TOUR FORCE GRAPH SELF-TEST PASS`; `python Tools\PhysicsLoopBench.py --self-test` -> `TOUR PHYSICS LOOP SELF-TEST PASS`. |

## 2. Physics model and constants used by the diagnostics

`Tools/ForceGraphReport.py` reconstructs the rigid-body balance from
`power.csv` using the same constants as the active build. Keep these in sync
if tuning changes them (CLI overrides exist for `--mass`, `--gravity`,
`--inertia-zz`, `--angular-damping`):

| Constant | Value | Source |
|---|---|---|
| Vehicle mass | 2435.0 kg (also logged by `TOUR ready, body=1 mass=2435.0`) | `Source/UnrealTour/Vehicle/Physics/UltraDrive.h` `FSpec::Mass`; `active/race60/game.log` |
| Gravity | 9.8 m/s² (UE default `GravityZ=-980`) | `TourMode.cpp` `GetWorld()->GetGravityZ()*.01`; steady straight load sum matches `m*g + downforce` to <0.1 N with 9.8 |
| Wheel layout | wheelbase 3.0 m, track 1.7 m, front arm 1.55 m, rear arm 1.45 m, half track 0.85 m | `Source/UnrealTour/Vehicle/TourCarBody.h` `SU7Layout{155,145,85,36}` |
| Yaw inertia | Izz = 5611.863 kg·m² (Ixx=867.915, Iyy=4920.729) | `Saved/PhysicsOverhaul/active/ground-final/matrix30/run.log`: `TOUR C4 reference inertia=X=867.915 Y=4920.729 Z=5611.863`; box inertia from `Chassis->InitBoxExtent(FVector(244,98,33))` in `TourMode.cpp` |
| Chassis angular damping | 0.68 s⁻¹ | `TourMode.cpp` `Chassis->SetAngularDamping(.68f)` |
| Ackermann steering | wheelbase 3.0, track 1.7, factor 1.0, `front_deg` is centre steer angle (degrees) | `TourContact.h` lines 76–108; `TourSteering.cpp` `Ackermann` |
| Aero reference | air density 1.225 kg/m³, expected CdA 0.72 m², baseline `DownArea` 0.48 m², GT ride-height factor up to ≈1.09 at low ride height | `UltraDrive.h` `FSpec`; `TourAero.h` `GTRoadCar()`; `active/check-final2.log` `TOUR AERO force/peak` rows |
| Drivetrain power identity | `dc_kW = 2.0 + drive_kW/(0.97*0.928) - 0.80*regen_kW` | `UltraDrive.h` `FSpec` (`GearEfficiency=.97`, `InverterMotorEfficiency=.928`, `RegenEfficiency=.80`, `AuxW=2000`); row 0 of `power.csv` is an initialisation sample before Aux is applied |
| Wheel-frame steering | `fl_fx_N/fy_N` etc. are in the wheel frame; `fl_deg..rr_deg` are wheel **spin** angles (not steer); `front_deg` is the applied centre steer angle. `vx_mps,vy_mps,vz_mps` are world-frame velocity. | `TourPowerLog.cpp` `SamplePower`; verified by force-balance residual (`ackermann` fits all race captures: p50 long residual 30.6 N active vs 171.5 N without rotation) |

Residual convention: `power.csv` logs the interval-start force sample against
the velocity change of that interval, so the primary estimator averages rows
`i` and `i+1` (trapezoid) before comparing with `m*a` from
`(v[i+1]-v[i])/dt`. The forward row-`i` residual is also reported for
reference. Spikes therefore occur only at instantaneous pedal/ABS/traction cuts
within a frame. The steering mode is auto-inferred per capture from which
model (Ackermann wheel rotation vs straight wheels) lowers the longitudinal p50
residual; `--steering ackermann|straight` overrides.

## 3. Measured baseline from existing captures and logs

### 3.1 Straight captures — active defaults

Paths: `Saved/PhysicsOverhaul/active/straight{30,60,120,240}/power.csv` and
`game.log`; metrics also in `Saved/PhysicsOverhaul/active/physicsbench.json`,
`physicsbench.log`, `testultra.log` and `Saved/PhysicsOverhaul/active/`. All
four captures contain `TOUR STRAIGHT PASS` and exit 0.

| Rate | 0–100 (s) | 0–200 (s) | 0–300 (s) | 0–350 (s) | 400 m (s) | Trap (km/h) | Peak (km/h) | 100–0 (m) | 200–0 (m) | Force ID max (N) | `state_hash` unique | `solver_substeps` |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 30 Hz | 2.389509 | 5.829074 | 13.966912 | 23.173563 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | 0.002 | 2363 | 1 |
| 60 Hz | 2.389808 | 5.835677 | 13.981161 | 23.194329 | 9.244707 | 253.113 | 361.837 | 32.1706 | 125.1617 | 0.002 | 4725 | 1 |
| 120 Hz | 2.390829 | 5.839853 | 13.989174 | 23.205501 | 9.247137 | 253.067 | 361.837 | 32.1720 | 125.1738 | 0.002 | 9448 | 1 |
| 240 Hz | 2.392066 | 5.842656 | 13.993907 | 23.211842 | 9.251156 | 253.071 | 361.834 | 32.2305 | 125.2953 | 0.002 | 18895 | 1 |

Source: `active/testultra.log` (all values) and `active/physicsbench.json`
(`force_identity_max_N`, `state_hash_unique`, `solver_substeps_min/max`).
`solver_substeps=1` for straight captures because the straight path does not
use the scheduled Chaos contact callback (`TourMode.cpp`: `Scheduled` is false
for `-TourStraight`), so it does **not** validate `PlanSubsteps`.

Force-graph diagnostics (`Tools/ForceGraphReport.py` on those captures):

| Capture | Rows | Long residual p50/p95/p99 (N) | Lat p99 (N) | Vert p50/p99 (N) | Yaw p50/p99 (N·m) | Peak load vs m·g+down (N) | CdA (m²) | Down coeff (m²) |
|---|---|---|---|---|---|---|---|---|
| straight30 | 2363 | 11.3 / 51.6 / 134.0 | 0.1 | 0.03 / 165.35 | 0.0 / 0.0 | 27,126.1 vs 27,053.5 (+72.6) | 0.7200 | 0.5205 |
| straight60 | 4725 | 11.3 / 33.4 / 65.6 | 0.1 | 0.03 / 58.22 | 0.0 / 0.1 | 27,109.9 vs 27,057.5 (+52.4) | 0.7200 | 0.5205 |
| straight120 | 9448 | 11.4 / 22.0 / 37.9 | 0.3 | 0.03 / 22.70 | 0.0 / 0.1 | 27,104.0 vs 27,056.2 (+47.8) | 0.7200 | 0.5205 |
| straight240 | 18895 | 9.9 / 18.2 / 30.9 | 0.5 | 0.03 / 13.13 | 0.0 / 0.0 | 27,102.6 vs 27,055.5 (+47.1) | 0.7200 | 0.5205 |

Static standstill load sum (straight30/120): median `23,876.4 N` vs `m*g =
23,863.0 N` (+0.06 %). Aero: `drag_N == aero_drag_N` exactly;
`down_N == aero_front_N + aero_rear_N` within 0.001 N; front share 0.375.
Friction-circle max utilization 1.0000 on all wheels (saturated rows 800 at
30 Hz, 1592 at 60 Hz, 3182 at 120 Hz, 6366 at 240 Hz).

Compat rollback capture `active/straight120-compat` (`physics_mode=0`, row
count 9449): 0.7200 CdA, downforce coefficient 0.4800 (flat production map,
max downforce 2969.0 N vs 3226.7 N active), 0–100 2.38834 s / 400 m 9.245328 s
(`physicsbench-compat.log`), force ID max 0.002 N.

### 3.2 Active 60 Hz AutoDrive race capture

Paths: `Saved/PhysicsOverhaul/active/race60/{power.csv,telemetry.csv,game.log}`
(same data in `active/race60-final/`). `game.log`: `TOUR physics mode=active`,
`TOUR ready, body=1 mass=2435.0`, lap 1 145.460 s / lap 2 145.079 s,
`TOUR AI PASS laps=2 station=0.6 m time=290.550 s`, maxKph 277.5, contactLoss 0.

| Quantity | Baseline |
|---|---|
| Rows / columns | `power.csv` 17,433 rows (181 cols), `telemetry.csv` 17,433 rows (139 cols), all rows aligned; `physics_mode=1` throughout |
| Sample rate | `dt_s = 0.01666667` s (60 Hz); duration 290.533 s |
| `solver_substeps` | 17,432 rows = **9**, row 0 = 1. **Discrepancy:** `PlanSubsteps(1/60)` should give 16; see §6 data gaps |
| Force identity max | 0.003 N (p99 0.002 N) |
| Longitudinal residual (trapezoid) | p50 30.6 N, p95 141.0 N, p99 873.9 N, max 19,113.9 N at `t=96.13 s` (throttle 1.0→0, brake 0.40, ABS/TC cut); outlier frac >10 %W = 0.43 % |
| Longitudinal residual (forward) | p50 48.1 N, p95 314.5 N, p99 1809.4 N |
| Lateral residual (trapezoid) | p50 21.5 N, p95 64.1 N, p99 130.1 N, max 322.1 N |
| Vertical residual incl. `m*a_z` (trapezoid) | p50 0.90 N, p95 5.17 N, p99 8.52 N; max 10,030 N on row 0 (grid start-up load ramp) |
| Yaw moment residual (trapezoid) | p50 11.9 N·m, p95 91.4 N·m, p99 309.2 N·m, max 3,129.6 N·m (throttle/brake cut at `t=166.68 s`) |
| Peak total tire load | 25,882.6 N at `t=112.70 s`, 269.8 km/h vs `m*g + downforce = 25,552.8 N` (+329.8 N = +1.38 % of weight, transient `m*a_z`) |
| Peak forces | drive 29,630.4 N, brake 29,955.6 N, rolling 334.4 N, drag 2,621.1 N, downforce 1,844.6 N; max speed 277.54 km/h |
| Aero fit (v>15 m/s, 17,354 samples) | CdA 0.7202 m² (p05 0.7198, p95 0.7216); downforce coefficient 0.4912 m² (p05 0.4686, p95 0.5037); front share 0.367; `\|drag-aero_drag\|` max 0; `\|down-(front+rear)\|` max 0.001 N |
| Grip / friction circle | max utilization 1.0000 on all four wheels; saturated wheel-rows 6,594 |
| Per-wheel peak loads | FL 11,205.7 N, FR 10,904.7 N, RL 10,768.6 N, RR 10,882.2 N |
| Segments detected | 38 acceleration, 36 braking, 43 cornering windows (thresholds: throttle>0.5 / brake>0.05 / `\|a_lat\|>3 m/s²` or `\|yaw_rate\|>10 deg/s` or `\|steer\|>2.5°`) |
| Telemetry `wall_ms` (whole gameplay tick, headless) | mean 0.671 ms, p50 0.623 ms, p95 1.188 ms, p99 1.403 ms, max 13.658 ms; sum 11.690 s wall for 290.533 s sim = 24.85× real time under `-benchmark -UseFixedTimeStep -FPS=60 -nullrhi` |

Compat race capture `active/race60-compat` (`physics_mode=0`, 17,406 rows):
force identity max 0.002 N, long residual p50 36.7 / p95 188.3 N, yaw p50
15.6 / p95 125.4 N·m, downforce coefficient 0.4800, saturated rows 9,874.

### 3.3 Pure-physics validation and RIG performance (editor automation)

Paths: `Saved/PhysicsOverhaul/active/check-final2.log`,
`Saved/PhysicsOverhaul/final/check.log`, `active/check.log`,
`active/check-final.log`, `active/drive-tests.log`.

| Log | `tire_us` | `brake_us` | `solver_avg_us` | `solver_p99_us` | `drivetrain+aero us/step` | `production_step_us` | ratio |
|---|---|---|---|---|---|---|---|
| `active/check-final2.log` | 0.0810 | 0.1068 | 12.7888 | 16.8011 | 0.725 | 1.101 | 0.66 |
| `final/check.log` | 0.0858 | 0.1225 | 12.4368 | 16.6036 | 0.778 | 1.125 | 0.69 |
| `active/check.log` | 0.0823 | 0.1047 | 14.2667 | 17.4008 | 0.753 | 1.275 | 0.59 |
| `active/check-final.log` | 0.0823 | 0.1040 | 13.3065 | 20.4034 | 0.750 | 1.096 | 0.68 |
| `active/drive-tests.log` | 0.0825 | 0.1045 | 12.8224 | 17.4977 | 1.011 | 1.253 | 0.81 |

`active/check-final2.log` also contains:
- `TOUR RIG rates spread_to100=0.0503% spread_400m=0.1987% peak_delta_kph=0.000 spread_brake100=1.3071%`
- `TOUR VALIDATION rates launch=0.0047% brake=1.2702% corner=0.1793%`
- `TOUR RIG straight hz=30/60/120/240` rows; `TOUR BENCH straight/launch/brake/corner/slalom/step_steer` rows (pure-physics scenarios).
- `TOUR VALIDATION perf ... pass=1`.

`Tools/PhysicsLoopBench.py` interpretation of `active/check-final2.log`
(120 Hz contract, 8 substeps from `TourValidation::MeasurePerformance`):
solver average 12.789 µs, p99 16.801 µs, per-substep average 1.599 µs / p99
2.100 µs; estimated total physics CPU = 0.0218 ms/frame at 120 Hz
(0.0434 ms at 60 Hz / 16 substeps, 0.0110 ms at 240 Hz / 4 substeps) using
`(contact avg + production_step_us) * substeps + tire + brake`; 0.26 % of the
frame time and 2.2 % of the 1.0 ms 120 Hz budget.

### 3.4 Ground/kerb matrix, contact callback cost and replay determinism

Paths: `Saved/PhysicsOverhaul/active/ground-final/matrix{30,60,120}/run.log`
(aggregate console output in `active/ground-check-final.log`) and
`Saved/PhysicsOverhaul/final/ground-check.log` + `final/Ground/matrix*/run.log`.

| Run | Rate | Frames | `TOUR contact cost` p99 (µs) | max (µs) | worst8 (µs) | C4 fixed cases | Sampling max impulse error | Sampling max crest error | `usPerWheel` range |
|---|---|---|---|---|---|---|---|---|---|
| active `ground-final/matrix30` | 30 Hz | 969 | 47.702 | 399.802 | 602.208 | 3072 misses 0 | 0.749 % | 0.244 cm | 2.616–12.518 |
| active `ground-final/matrix60` | 60 Hz | 1938 | 47.199 | 114.802 | 400.901 | 3072 misses 0 | 0.749 % | 0.244 cm | 2.597–14.576 |
| active `ground-final/matrix120` | 120 Hz | 3876 | 51.700 | 174.601 | 438.198 | 3072 misses 0 | 0.749 % | 0.244 cm | 2.594–12.471 |
| final `ground-check.log` (3 runs) | 30/60/120 | 969/1938/3876 | 46.499 / 46.600 / 44.897 | 133.101 / 95.103 / 183.802 | 408.001 / 361.901 / 395.793 | 3072 misses 0 | 0.749 % | 0.244 cm | 2.6–13.3 |

All active runs: `TOUR GROUND PASS frames=... errors=0`, `TOUR seams and
crossings samples=101610 mismatches=0 wallRejected=1`, 0 skipped kerb phases
across 300/350 km/h and 15°/90° at 30/60/120 Hz. Note that the measured
contact-cost p99 is nearly flat (~47–52 µs) across 30/60/120 Hz, consistent with
the callback running at a fixed internal Chaos step rather than scaling down
with render rate (see the `solver_substeps=9` observation in §6); do not treat
linear substep scaling as a measured rate improvement for the ground callback.

Replay determinism: `Saved/PhysicsOverhaul/active/c4-replay-final/replay.log`
command line `-TourStraight -TourC4Replay=...\active\straight120\power.csv
-TourOutput=...\c4-replay-final -UseFixedTimeStep -FPS=30`; log contains
`TOUR C4 reference inertia=X=867.915 Y=4920.729 Z=5611.863` and
`TOUR C4 replay PASS cases=3072 failures=0`. The pure `UnrealTour.Drive.PhysicsCore`
test also checks deterministic replay equality and digest sensitivity.

## 4. Measurement protocol (before/after)

Run from the worktree root with `$root = (Get-Location).Path`,
`$ue = "$env:UE_ROOT\Engine\Binaries\Win64\UnrealEditor-Cmd.exe"` (with
`$env:UE_ROOT = "C:\Program Files\Epic Games\UE_5.9"`), and
`$py = "$env:UE_ROOT\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe"`.
Use a **new** output directory for every run (never overwrite the baseline
directories).

### 4.1 Build and editor automation tests

```powershell
# Build editor module (UnrealTourEditor Win64 Development)
cmd /c Build.cmd

# Full automation suite + smoke + Probe/LapTest/AutoDrive gates
cmd /c "Check.cmd -ExistingBuild"
```

`Check.cmd` runs `-ExecCmds="Automation RunTests UnrealTour.;Quit"
-TestExit="Automation Test Queue Empty"` and writes
`Saved\Logs\Automated.log`; it then runs `-TourSmoke -UseFixedTimeStep -FPS=120`,
`-TourProbe` / `-TourLapTest` at 120 Hz, and `-TourAI -TourAILaps=2` at 60 Hz.
Focused runs for the performance rows use the same pattern:

```powershell
& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.Validation;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$root\Saved\Logs\Perf-Validation.log"

& $ue "$root\UnrealTour.uproject" -nullrhi -nosound -unattended -nosplash -nop4 -stdout `
  -ExecCmds="Automation RunTests UnrealTour.Drive.DrivetrainStraightCalibration;Quit" `
  -TestExit="Automation Test Queue Empty" -abslog="$root\Saved\Logs\Perf-Rig.log"
```

Expected rows: `TOUR VALIDATION perf ... pass=1` (Validation),
`TOUR RIG perf drivetrain_plus_aero_us_per_step=... production_step_us=... ratio=...`
(DrivetrainStraightCalibration), `TOUR RIG rates ...` and `TOUR RIG straight
hz=30/60/120/240` (same test), `TOUR BENCH ...` (PhysicsCore), `TOUR ACTIVE ...`
(ActiveDefaults). A full-suite log like `active/check-final2.log` contains all
of them.

### 4.2 Straight captures at 30/60/120/240 Hz and uncapped

Exact active capture flags (from `active/straight120/game.log` command line):

```powershell
$outRoot = "$root\Saved\PhysicsOverhaul\after-<label>"
foreach ($fps in 30, 60, 120, 240) {
  $out = "$outRoot\straight$fps"
  New-Item -ItemType Directory -Force -Path $out | Out-Null
  & $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
    -benchmark -UseFixedTimeStep "-FPS=$fps" -TourStraight -TourStraightTest `
    "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
  if ($LASTEXITCODE -ne 0) { throw "straight$fps failed" }
  Select-String -Path "$out\game.log" -SimpleMatch "TOUR STRAIGHT PASS"
}
```

Uncapped capture (proposed; **no uncapped baseline capture exists**): omit
`-UseFixedTimeStep` and `-FPS=...` and override the project `t.MaxFPS=120` from
`Config/DefaultEngine.ini`, e.g. add `-ExecCmds="t.MaxFPS 0"`; verify the log
command line has no `-FPS=` and that `dt_s` varies in `power.csv`:

```powershell
$out = "$outRoot\straight-uncapped"
New-Item -ItemType Directory -Force -Path $out | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark '-ExecCmds="t.MaxFPS 0"' -TourStraight -TourStraightTest `
  "-TourPowerLog=$out\power.csv" "-abslog=$out\game.log"
Select-String -Path "$out\game.log" -SimpleMatch "TOUR STRAIGHT PASS"
```

Then: `& $py Tools\PhysicsBench.py $outRoot\straight30 $outRoot\straight60
$outRoot\straight120 $outRoot\straight240 --json-out $outRoot\physicsbench.json`
and `& $py Tools\TestUltra.py <straight dir>` for each rate (existing scripts;
do not overwrite them).

### 4.3 AutoDrive 2-lap race capture (60 Hz)

Script form (creates a new timestamped output dir; writes `game.log`,
`telemetry.csv`, `summary.json`, optional screenshots):

```powershell
pwsh -File Tools\AutoDrive.ps1 -Laps 2 -Hz 60 -Headless -ExistingBuild -Output "$root\Saved\AutoDrive\race-after"
```

The script does not pass `-TourPowerLog`, so to get `power.csv` for force
graphs use the exact direct command from `active/race60/game.log` (fresh
directory):

```powershell
$dir = "$root\Saved\PhysicsOverhaul\after-<label>\race60"
New-Item -ItemType Directory -Force -Path $dir | Out-Null
& $ue "$root\UnrealTour.uproject" -game -nullrhi -nosound -unattended -nosplash -nop4 -NoLiveCoding `
  -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 `
  "-TourOutput=$dir" "-TourPowerLog=$dir\power.csv" "-abslog=$dir\game.log"
```

Expected: `TOUR AI PASS laps=2 ...`, `telemetry.csv` and `power.csv` row counts
agree, `physics_mode=1` (active) or `0` (`-TourPhysicsCompat`), and
`& $py Tools\TestRacingDriver.py $dir` exits 0.

### 4.4 Ground/kerb matrix and replay determinism

```powershell
# 30/60/120 Hz ground + kerb + C4 fixed-mount matrix (new OutputRoot)
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$root\Saved\PhysicsOverhaul\after-<label>\ground"

# Replay determinism against a 120 Hz powered runway seed (same script)
pwsh -File Tools\Vehicle\CheckGround.ps1 -C4 -OutputRoot "$root\Saved\PhysicsOverhaul\after-<label>\ground-replay" `
  -ReplayLog "$root\Saved\PhysicsOverhaul\active\straight120\power.csv"
```

`CheckGround.ps1` creates `matrix30/matrix60/matrix120` under the output root,
runs `UnrealEditor-Cmd.exe ... -game -FPS=<rate> -TourGroundCheck -TourOutput=<matrix dir> -abslog=run.log`
and throws unless `TOUR GROUND PASS` is in each log. With `-ReplayLog` it runs
`-TourStraight -TourC4Replay=<seed> -FPS=30 -TourOutput=<output root>` and
requires `TOUR C4 replay PASS`; the seed must be a 120 Hz powered runway log.
Expected rows: `TOUR contact cost ...`, `TOUR sampling ...`, `TOUR seams and
crossings ...`, `TOUR C4 fixed mount ...`, `TOUR GROUND PASS frames=... errors=0`,
`TOUR C4 replay PASS cases=3072 failures=0`. For a second determinism check, run
the 120 Hz straight capture twice and compare `state_hash` sequences and force
columns (same `state_hash_unique` count, identical values); the pure-physics
`UnrealTour.Drive.PhysicsCore` test covers digest equality/sensitivity.

### 4.5 Force graph report (run after every straight/race capture)

```powershell
& $py Tools\ForceGraphReport.py --self-test
& $py Tools\ForceGraphReport.py "$root\Saved\PhysicsOverhaul\active\race60" `
  --out "$root\Saved\PhysicsProgram\Step01\race60"
& $py Tools\ForceGraphReport.py "$root\Saved\PhysicsOverhaul\active\straight120" `
  --out "$root\Saved\PhysicsProgram\Step01\straight120"
```

For a new capture directory `<dir>` containing `power.csv` (+ optional
`game.log`; `--log` overrides), use
`& $py Tools\ForceGraphReport.py <dir> --out <out_dir>`. It prints
`TOUR FORCE GRAPH PASS/FAIL` plus one summary row per check and exits 0/1.
Outputs: `report.md`, `<capture>-force-report.json`, and four standalone SVGs
(`longitudinal_vs_speed.svg`, `lateral_yaw_vs_speed.svg`,
`per_wheel_corner.svg`, `force_residuals.svg`). Checks and tolerances:
schema/time integrity; force identity max <= 0.5 N; longitudinal p50<=1 %W,
p95<=3 %W, p99<=8 %W, outliers(>10 %W)<=1 %; lateral p95<=2 %W, p99<=5 %W;
vertical p50<=0.5 %W, p99<=2 %W, outliers<=0.5 %; peak load vs `m*g+down`
within 5 %W; yaw p50<=150 N·m, p95<=500, p99<=1500; aero CdA in [0.60,0.85]
m², downforce coefficient in [0.40,0.56] m², front share [0.25,0.55], cross
checks <=1 N; max grip utilization <=1.01; yaw-rate consistency p99<=2 deg/s,
wheel speed p99<=1.5 m/s, `|kappa|,|slip|<=1.5`, controls in [0,1], battery
power identity <=0.05 kW (row 0 init excluded). `W = m*g = 23,863 N`.

Pass `--self-test` before using a changed tool; it generates a synthetic
capture (full 181-column-style header with an extra column, a legacy header
without aero/assist/physics_mode columns, and a reordered/BOM header), proves
PASS on all three, and proves missing required columns fail cleanly.

### 4.6 Physics-loop performance report

```powershell
& $py Tools\PhysicsLoopBench.py --self-test
& $py Tools\PhysicsLoopBench.py `
  "$base\active\check-final2.log" "$base\final\check.log" `
  "$base\active\ground-final" "$base\active\ground-check-final.log" `
  "$base\active\race60" "$base\active\straight120" `
  --json-out "$root\Saved\PhysicsProgram\Step01\physics-loop-baseline.json"
```

where `$base = "$root\Saved\PhysicsOverhaul"`. It accepts `.log` files/directories
(recursive) and JSON perf dumps (positional or `--json`). Output tables:
(1) per source: rate/FPS, substeps, contact avg/p99/max/worst8 µs, per-substep
avg/p99, estimated total physics ms/frame, % of 60/120/240 FPS frame budget,
budget verdict; (2) per-check PASS/FAIL; (3) substep scaling at
30/60/120/240 Hz + uncapped (360/1000 FPS examples) using
`PlanSubsteps(dt)=clamp(ceil(dt/(1/960)),1,32)`; (4) ground sampling, replay,
power.csv substeps metadata; (5) logs with no timing rows. Missing fields are
printed as `not logged`. Exit 0 = `TOUR PHYSICS LOOP PASS`, 1 = FAIL
(including the case where an explicit log contains no timing evidence).

Budgets enforced: total physics <= 2.0 ms/frame @60 FPS, <= 1.0 ms/frame @120
FPS; contact callback p99 <= 750 µs; worst8 <= 6000 µs; solver avg <= 200 µs;
tire <= 50 µs; brake <= 50 µs. CLI overrides:
`--total-60-ms --total-120-ms --contact-p99-us --contact-worst8-us --solver-avg-us --tire-us --brake-us`.
JSON perf dump schema: either a list of records or `{"records":[...]}`; each
record accepts `source`, `capture_rate_hz`/`hz`/`fps`, `solver_substeps`,
`contact_avg_us`/`solverAvgUs`, `contact_p99_us`/`solverP99Us`,
`contact_max_us`, `contact_worst8_us`, `tire_us`/`tireEvalUs`,
`brake_us`/`brakeStepUs`, `production_step_us`/`drivetrain_plus_aero_us_per_step`,
`validation_pass`, `notes` (nested `"performance"` objects are flattened).

### 4.7 How to record CPU cost in before/after runs

Record **all four** of these, each labelled with its source and methodology:

1. **Pure-physics solver cost (comparable across builds):**
   `TOUR VALIDATION perf tire_us=... brake_us=... solver_avg_us=...
   solver_p99_us=...` from `UnrealTour.Drive.Validation`. These are per 120 Hz
   outer step with 8 substeps on a fixed synthetic body (no Chaos, no render).
   Baseline `active/check-final2.log`: 0.0810 / 0.1068 / 12.7888 / 16.8011 µs.
2. **Drivetrain+aero per-step cost:** `TOUR RIG perf
   drivetrain_plus_aero_us_per_step=... production_step_us=... ratio=...` from
   `UnrealTour.Drive.DrivetrainStraightCalibration`. Baseline 0.725 / 1.101 µs
   per step (ratio 0.66). Multiply by substeps in the cost model.
3. **Ground contact callback cost:** `TOUR contact cost steps=... p99_us=...
   max_us=... worst8_us=...` from `CheckGround.ps1` at 30/60/120 Hz. Baseline
   p99 47.7 / 47.2 / 51.7 µs, worst8 602.2 / 400.9 / 438.2 µs. The log does
   **not** include avg or callback dt/substeps.
4. **Gameplay wall time (whole tick, not physics-only):**
   `telemetry.csv` `wall_ms` (`dt_ms` is the fixed sim step). Baseline active
   `race60/telemetry.csv`: mean 0.671 ms, p50 0.623 ms, p99 1.403 ms, max
   13.658 ms. This is headless `-nullrhi -benchmark -UseFixedTimeStep -FPS=60`
   running 24.85× faster than real time, so it must not be compared with a
   rendered interactive session and it is not a physics-only measurement.

Do not mix `-benchmark` fixed-timestep headless results with rendered/real-time
measurements; keep the exact command line in the manifest.

### 4.8 Minimal run order

1. `Build.cmd` (or `Check.cmd -ExistingBuild`).
2. Full `Check.cmd -ExistingBuild` and/or focused `Drive.Validation`,
   `Drive.DrivetrainStraightCalibration`, `Drive.PhysicsCore` tests -> keep
   the log (e.g. `check-after.log`).
3. Straight captures 30/60/120/240 Hz (+ uncapped) in fresh dirs ->
   `PhysicsBench.py` + `TestUltra.py`.
4. 60 Hz AutoDrive 2-lap with `-TourPowerLog` in a fresh dir ->
   `TestRacingDriver.py`.
5. `CheckGround.ps1 -C4 -OutputRoot <new>` and `-ReplayLog <straight120 power.csv>`.
6. `ForceGraphReport.py` on race60 and straight120 (+ self-test).
7. `PhysicsLoopBench.py` over the new logs/captures (+ self-test, `--json-out`).
8. Optional `-TourPhysicsCompat` rollback runs of steps 3–4 for A/B evidence.

## 5. Field provenance, current status and proposed new log lines

| Field | Existing command / log line | Status in baseline | Gap / proposed new line |
|---|---|---|---|
| Capture rate / FPS | Log command line `-FPS=NN`; `telemetry.csv dt_ms`; `AutoDrive` `summary.json fixed_hz` | Present | For uncapped, log actual measured FPS (currently only `wall_ms`/`dt_ms`) |
| Solver substeps (Chaos callback) | `power.csv` / `telemetry.csv` `solver_substeps`; `TOUR GROUND` frames; `TOUR sampling` `hz` | Present in CSVs, **not in `game.log`**; straight captures log 1 (non-Chaos); race60 logs 9 (see §6) | Emit `substeps=.. callback_dt_ms=..` in a per-capture/per-frame `TOUR PERF` summary line |
| Contact solve avg / p99 / worst µs | `TOUR VALIDATION perf` (avg/p99, pure physics, 120 Hz, 8 substeps); `TOUR contact cost` (p99/max/worst8, no avg) | p99/worst present; callback avg missing | Add `avg_us=...` to `TOUR contact cost`; add callback dt/substeps/hz |
| Per-substep cost | Not logged directly; derived from above / substeps | Derived | Log `substeps` with timing or per-substep field explicitly |
| Total physics CPU ms per frame in gameplay | None in `race60/game.log`; `telemetry.csv wall_ms` is whole tick | **Missing** | Add `TOUR PERF summary frames=... rate_hz=... avg_us=... p99_us=... max_us=... substeps=... callback_dt_ms=... physics_us=... tire_us=... brake_us=... drivetrain_aero_us=...` emitted at end of capture (and optionally every N frames) |
| Drivetrain+aero per-step cost | `TOUR RIG perf ...` in DrivetrainStraightCalibration | Present (no hz/substep context) | Add `hz=... substeps=...` or a documented `us per 1/120 s Step` note |
| Ground/kerb sampling accuracy & cost | `TOUR sampling kph=... hz=... angle=... skipped=... impulseErrorPct=... crestErrorCm=... raysPerWheel=... usPerWheel=...` | Present | None |
| Ground/kerb C4 replay determinism | `TOUR C4 replay PASS cases=... failures=...`; `TOUR C4 reference inertia=...` | Present | None |
| Power/replay state digest | `power.csv`/`telemetry.csv` `state_hash`; `Drive.PhysicsCore` test | Present | None |
| Gameplay kernel physics cost (suspension/tire/brake breakdown) | Only validation pure-physics totals | **Missing** | Include per-component µs in `TOUR PERF summary`; optionally emit a JSON perf file (`-TourPerfJson=<path>`) instead of only log text |
| Aero side/yaw, assist, FFB, physics_mode columns | Active `power.csv` has 181 cols (`aero_side_N`, `aero_yaw_Nm`, `assist_*`, `physics_mode`) | Present in active build; absent in older 110/146/170-col builds | Keep column names stable; ForceGraphReport ignores unknown extra columns and reports missing optional ones |
| Per-wheel surface / kerb state | Not in `power.csv` | **Missing** | Add e.g. `fl_surface,fr_surface,rl_surface,rr_surface` (0 dry/2 kerb/3 grass) and/or `fl_kerb_amount` to allow a kerb-classified per-wheel window |
| GPU timing / rendered frame cost | `AutoDrive.ps1` marks `gpu_ms` unavailable; `-nullrhi` baseline | **Missing** | Render-offscreen run with UE profiling or add explicit GPU/CPU frame timing instrumentation; keep separate from headless numbers |
| Uncapped straight capture | None in baseline (`t.MaxFPS=120` in `Config/DefaultEngine.ini`) | **Missing** | Run §4.2 uncapped command with `t.MaxFPS 0` and record actual `dt_s` range |

## 6. Known baseline data gaps and observations

1. **`solver_substeps=9` at 60 Hz race capture:** `power.csv`/`telemetry.csv`
   for `active/race60*`, `final/race60`, `stage3/race60` all log 9 (row 0 is
   1), whereas `PlanSubsteps(1/60)` yields 16. The most likely cause is the
   Chaos simulation callback advancing at ~1/120 s (or float dt rounding just
   above 8/960 s) while render frames advance at 1/60 s; the callback delta
   time is not logged. The `TOUR contact cost` lines in CheckGround also show a
   near-flat ~47–52 µs p99 across 30/60/120 Hz, consistent with a fixed
   internal solver tick. Add `callback_dt_ms=...` and `substeps=...` to the
   proposed `TOUR PERF` line to make this explicit.
2. **No gameplay physics-only timing row:** `active/race60/game.log` has only
   command line, `TOUR ready`, `TOUR AI lap/PASS`; `PhysicsLoopBench.py`
   therefore reports all timing fields for it as `not logged`. `telemetry.csv`
   `wall_ms` is the only gameplay timing data and covers the whole tick.
3. **`TOUR contact cost` lacks avg:** only p99/max/worst8 are logged; the tool
   reports `not logged` for contact avg on ground-check rows and uses p99 as a
   conservative per-frame estimate when scaling.
4. **`TOUR VALIDATION perf` JSON is only internally checked:** `TourValidation::ToJson`
   is not written to disk by the current test; the tool parses the log line.
   Adding a file write (or `TOUR PERF JSON {...}`) would make archiving exact.
5. **Straight captures bypass the Chaos contact solver** (`solver_substeps=1`):
   substep-policy and contact-callback budgets must come from race/CheckGround
   logs, not straight captures.
6. **Uncapped capture and rendered/GPU cost are absent** from the baseline.
7. **Kerb/surface classification is not in `power.csv`**; the per-wheel corner
   plot selects the peak-lateral corner window (`t=278.13–287.98 s` in race60),
   not a kerb window.
8. **Pre-activation builds logged fewer columns** (`stage1` 110 cols, `stage3`
   146, `final` 170; active 181). `ForceGraphReport.py` degrades gracefully:
   missing optional aero/assist/physics_mode columns are reported as not logged
   and older captures (stage1/stage3/final) were verified `PASS` on their
   available checks.
9. **Row 0 initialisation/settling frames** produce the largest single-sample
   residual (e.g. race60 vertical -10,030 N at `t=0`; straight captures
   longitudinal max ~14.6 kN during the ABS stop transition). Robust p50/p95/p99
   checks are used and the worst event timestamps/controls are reported in the
   Markdown/JSON.

## 7. Before/after record templates

### 7.1 Run manifest (one row per capture/test)

| Run ID | Commit | Build timestamp | Command / flags | Output path | Verdict markers | Notes |
|---|---|---|---|---|---|---|
| before-race60 | `3b23c2a` | (existing) | `-game -nullrhi ... -benchmark -UseFixedTimeStep -FPS=60 -TourAI -TourAILaps=2 -TourOutput=... -TourPowerLog=...` | `Saved/PhysicsOverhaul/active/race60` | `TOUR AI PASS laps=2` | baseline |
| after-<label>-race60 | _fill_ | _fill_ | same flags (new dir) | `Saved/PhysicsOverhaul/after-<label>/race60` | `TOUR AI PASS laps=2` | |

### 7.2 Straight envelope and force consistency

| Capture | Commit | 0–100 s | 0–200 s | 400 m s | Trap km/h | Peak km/h | 100–0 m | 200–0 m | Force ID max N | Long p95/p99 N | Lat p99 N | Vert p99 N | Yaw p99 N·m | Peak load vs m·g+down N | CdA / down coeff m² | PASS/FAIL |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| before straight30 | `3b23c2a` | 2.389509 | 5.829074 | 9.241595 | 253.203 | 361.837 | 32.1668 | 125.1374 | 0.002 | 51.6 / 134.0 | 0.1 | 165.35 | 0.0 | 27,126.1 vs 27,053.5 | 0.7200 / 0.5205 | PASS |
| before straight60 | `3b23c2a` | 2.389808 | 5.835677 | 9.244707 | 253.113 | 361.837 | 32.1706 | 125.1617 | 0.002 | 33.4 / 65.6 | 0.1 | 58.22 | 0.1 | 27,109.9 vs 27,057.5 | 0.7200 / 0.5205 | PASS |
| before straight120 | `3b23c2a` | 2.390829 | 5.839853 | 9.247137 | 253.067 | 361.837 | 32.1720 | 125.1738 | 0.002 | 22.0 / 37.9 | 0.3 | 22.70 | 0.1 | 27,104.0 vs 27,056.2 | 0.7200 / 0.5205 | PASS |
| before straight240 | `3b23c2a` | 2.392066 | 5.842656 | 9.251156 | 253.071 | 361.834 | 32.2305 | 125.2953 | 0.002 | 18.2 / 30.9 | 0.5 | 13.13 | 0.0 | 27,102.6 vs 27,055.5 | 0.7200 / 0.5205 | PASS |
| before race60 | `3b23c2a` | laps 145.460 / 145.079 s | — | — | — | 277.54 | — | — | 0.003 | 141.0 / 873.9 | 130.1 | 8.52 | 309.2 | 25,882.6 vs 25,552.8 | 0.7202 / 0.4912 | PASS |
| after _ | | | | | | | | | | | | | | | | |

### 7.3 Physics-loop performance and budgets

| Source | Rate Hz | Substeps | Contact avg µs | Contact p99 µs | Max µs | Worst8 µs | Per-sub avg/p99 µs | Est total ms/frame @rate | Est @60/120/240 ms | % frame @60/120/240 | Contact p99<=750 µs | Total <=2.0/1.0 ms | PASS/FAIL |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| before `active/check-final2.log` (Validation) | 120 | 8 | 12.789 | 16.801 | not logged | not logged | 1.599 / 2.100 | 0.0218 | 0.0434 / 0.0218 / 0.0110 | 0.26 / 0.26 / 0.26 | PASS | PASS | PASS |
| before `active/ground-final/matrix30/run.log` | 30 | 32 (policy) | not logged | 47.702 | 399.802 | 602.208 | n/a / 1.491 | 0.0477 (p99 basis) | 0.0239 / 0.0119 / 0.0060 | 0.14 / 0.14 / 0.14 | PASS | PASS (scaled) | PASS |
| before `active/ground-final/matrix60/run.log` | 60 | 16 (policy) | not logged | 47.199 | 114.802 | 400.901 | n/a / 2.950 | 0.0472 (p99 basis) | 0.0472 / 0.0236 / 0.0118 | 0.28 / 0.28 / 0.28 | PASS | PASS (scaled) | PASS |
| before `active/ground-final/matrix120/run.log` | 120 | 8 (policy) | not logged | 51.700 | 174.601 | 438.198 | n/a / 6.463 | 0.0517 (p99 basis) | 0.1034 / 0.0517 / 0.0259 | 0.62 / 0.62 / 0.62 | PASS | PASS (scaled) | PASS |
| before `active/race60/game.log` | 60 | 9 (power.csv) | not logged | not logged | not logged | not logged | not logged | not logged | not logged | not logged | not logged | not logged | not evaluated |
| after _ | | | | | | | | | | | | | |

Baseline `Tools\PhysicsLoopBench.py` command (§4.6) output:
`TOUR PHYSICS LOOP PASS`; `active/check-final2.log` pure-physics estimate
0.0218 ms/frame at 120 Hz (0.0434 / 0.0110 ms at 60 / 240 Hz), ground callback
p99 47.7 / 47.2 / 51.7 µs and worst8 602.2 / 400.9 / 438.2 µs at 30/60/120 Hz;
`active/race60/game.log` and `active/straight120/game.log` have no timing rows
and are reported as `not logged`.

### 7.4 Ground/kerb and determinism

| Run | Output path | Rate(s) | `TOUR GROUND` | Contact p99 / worst8 µs | C4 fixed / replay | Sampling worst impulse / crest | PASS/FAIL |
|---|---|---|---|---|---|---|---|
| before CheckGround `-C4` | `Saved/PhysicsOverhaul/active/ground-final` | 30/60/120 | PASS frames 969/1938/3876, errors 0 | 47.7/47.2/51.7 ; 602.2/400.9/438.2 | 3072 misses 0 | 0.749 % / 0.244 cm | PASS |
| before C4 replay | `Saved/PhysicsOverhaul/active/c4-replay-final` | 30 | — | — | replay PASS cases=3072 failures=0 | — | PASS |
| after _ | | | | | | | |

## 8. Deliverable references

- `Tools/ForceGraphReport.py` — force/torque diagnostics + Markdown/JSON + four standalone SVGs; `--self-test`.
- `Tools/PhysicsLoopBench.py` — log/JSON timing extraction + budget tables + substep scaling; `--self-test`.
- `Docs/PhysicsProgram/evidence/Step01/README.md` and committed evidence (`race60-*`, `straight120-*` Markdown/SVGs).
- Existing untouched tools used by this protocol: `Tools/PhysicsBench.py`, `Tools/TestUltra.py`, `Tools/TestRacingDriver.py`, `Tools/Vehicle/CheckGround.ps1`, `Tools/AutoDrive.ps1`, `Tools/DrivetrainAeroReport.py`, `Check.cmd`, `Build.cmd`.
- Physics source references (read-only): `Source/UnrealTour/Vehicle/Physics/{UltraDrive.h,UltraDrive.cpp,TourContact.h,TourContactSim.cpp,TourParticle.h,TourPhysicsCore.cpp,TourGroundCheck.cpp,TourValidation.cpp,TourPowerLog.cpp}` and `Source/UnrealTour/TourMode.cpp`, `Source/UnrealTour/Vehicle/TourCarBody.h`, `Source/UnrealTour/Vehicle/Physics/TourSteering.cpp`, `Tools/Vehicle/CheckGround.ps1`.
