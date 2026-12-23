# Braking telemetry reference

Status: companion to [BrakingResults.md](BrakingResults.md) and
[BrakingCalibrationGuide.md](BrakingCalibrationGuide.md). This document lists the braking-overhaul
telemetry columns, their units, meaning and how to read them, plus the formats written by the stop
harness and analysis tools.

## 1. Where telemetry is written

| Artifact | Writer | When | Format |
|---|---|---|---|
| `Saved/BrakeOverhaul/final/straight<Hz>/power.csv` | `ATourDriver::SamplePower` (`TourPowerLog.cpp`) | `-TourStraight -TourStraightTest` (in `Check.cmd`, `Measure.cmd`, `BrakeOwnerCheck.ps1`) | 235 columns, one row per tick |
| `Saved/<race>/power.csv` | same | `-TourAI -TourAILaps=N -TourPowerLog=...` | 235 columns |
| `Saved/<race>/telemetry.csv` | `ATourDriver::RecordFrame` (`TourRecording.cpp`) | `-TourAI ... -TourOutput=<dir>` | 193 columns |
| `Saved/Manual/replay<id>.csv` | `ATourDriver::RecordManual` (`TourManual.cpp`) | `-TourManualReplay` | manual log schema (unchanged by the overhaul) |
| `Saved/BrakeOverhaul/brake_bench.csv` | `UnrealTour.Drive.BrakeBench` (`TourBrakeStopTests.cpp`) | automation test run | long format `path,metric,value,unit` |
| `Saved/BrakeOverhaul/stop_300_100_trace.csv` | same | automation test run | per-sample stop trace |
| `Saved/BrakeOverhaul/final/brake-analysis-active.json` | `Tools/BrakeAnalysis.py` | straight capture analysis | JSON metrics, slices, gates |
| `Saved/BrakeOverhaul/final/physicsbench.json` | `Tools/PhysicsBench.py` | straight capture validation | JSON per capture with deltas |

`Saved/BrakeOverhaul/final/race60/` is the canonical 2-lap AutoDrive telemetry capture; `racing-validation.log`
holds the `TestRacingDriver.py` summary. `Saved/BrakeOverhaul/final/check.log` records the full
`Check.cmd` output (Smoke, Probe, LapTest, AutoDrive, 48 automation tests).

## 2. New `power.csv` / `telemetry.csv` columns (appended after `physics_mode`)

Existing columns (0..`physics_mode`, 181 in `power.csv`, 139 in `telemetry.csv`) keep their order and
meaning. The following columns are appended. Columns exist in both files with the same names; values
are zero/default in `-TourPhysicsCompat` except where noted.

### 2.1 Aggregate columns

| Column | Unit | Meaning |
|---|---:|---|
| `brake_eff_pedal` | 0..1 | Effective brake pedal after keyboard ramp / analog curve / brake assist, before thermal or ABS |
| `brake_assist` | 0/1 | Emergency brake assist active this step |
| `brake_ebd_front_share` | 0..1 | Dynamic front brake torque share requested by EBD (clamped 0.55–0.76; follows front tire capacity share) |
| `regen_blend` | 0..1 | Regen low-speed handoff blend scale (1 at speed, →0 near rest) |
| `brake_pad_fade_min` | 0..1 | Minimum pad μ scale across all four corners (1 = full race pad bite, drops above 560 °C pad) |
| `brake_disc_fade_min` | 0..1 | Minimum disc fade scale (drops above 800 °C surface) |
| `brake_fluid_fade_min` | 0..1 | Minimum fluid pressure scale (1 below 290 °C, down to 0.22 at 340 °C) |
| `brake_fluid_max_C` | °C | Hottest brake fluid node across corners |
| `aero_brake_deploy` | 0..1 | Active braking aero actuator state (0 coasting, ramps to 1 under sustained braking) |
| `aero_brake_down_N` | N | Extra downforce from active braking aero (excluding base ClA 0.48) |
| `aero_brake_drag_N` | N | Extra drag from active braking aero (excluding base CdA 0.72) |
| `brake_abs_active` | 0/1 | Any wheel ABS active this step |
| `brake_locked` | 0/1 | Any wheel lock detected by the controller (threshold/ABS-off mode or fault) |
| `brake_warning` | 0/1 | Any pad fade, disc glow or fluid warning active |

### 2.2 Per-wheel columns (`fl`, `fr`, `rl`, `rr` prefix)

| Column suffix | Unit | Meaning |
|---|---:|---|
| `_brake_bar` | bar | Hydraulic line pressure after ABS modulation (front/rear proportioned + EBD) |
| `_brake_torque_Nm` | Nm | Total brake torque at the wheel (friction + regen + handbrake, after ABS) |
| `_brake_regen_Nm` | Nm | Portion of the total brake torque supplied by regen (blended, handoff-limited) |
| `_brake_surface_C` | °C | Disc surface node temperature |
| `_brake_pad_C` | °C | Pad node temperature |
| `_brake_caliper_C` | °C | Caliper node temperature |
| `_brake_fluid_C` | °C | Brake fluid node temperature |
| `_brake_pad_fade` | 0..1 | Pad μ scale at this corner (1 = optimal plateau) |
| `_abs_duty` | 0..1 | Smoothed ABS active fraction for this wheel |
| `_abs_cycles` | count | Cumulative ABS pressure direction-change cycles (hysteresis-filtered at 0.012 scale) |

### 2.3 Existing braking columns that changed meaning/values

| Column | Baseline | Overhaul active meaning |
|---|---:|---|
| `brake_disc_C` | single-node disc temp | Disc **bulk** node temperature (surface and pad are the new columns above) |
| `brake_fade` | single fade factor | Combined friction scale (`pad_fade × disc_fade × fluid_fade`); 1.0 means full bite, cold pad starts near 0.99 |
| `abs_active` | ideal capacity clamp active (always 1 under full brake) | Real slip-target ABS active on that wheel |
| `brake_N` | friction + regen brake force request (tire-capped) | Same semantic: sum of transmitted brake forces from `TotalTorqueNm`, still capped by tire capacity; force identity unchanged |
| `regen_N` | regen portion of transmitted brake force | Same, now limited through `TourBrakeDrivetrain` per-wheel availability + handoff |
| `brake_kW` | unused/0 | unchanged |
| `down_N`, `drag_N` | base aero | Base + active braking aero while deployed; equal to base when `aero_brake_deploy = 0` |
| `aero_front_N`, `aero_rear_N`, `aero_cop_m` | 40/60 base | Base plus active braking aero distribution (44 % front of the extra part) |
| `physics_mode` | 0 compat / 1 active | Same: 0 selects `Docs/PhysicsBaselineCompat.json` in `PhysicsBench.py`, 1 selects `Docs/PhysicsBaseline.json` |

### 2.4 Reading a 300→100 stop from `power.csv`

```powershell
$py='C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe'
& $py Tools\BrakeAnalysis.py --gates active Saved\BrakeOverhaul\final\straight120
```

Expected 120 Hz active values: `brake` command at t = 72.0 s, v ≈ 301.8 km/h; 300→100 = 186.02 m /
3.422 s / 1.691 g; speed at 200 m after 300 km/h = 68.99 km/h; `aero_brake_deploy` rises to 1.0 by
~250 km/h; `fl_brake_bar` reaches ~101 bar while `brake_eff_pedal` = 1.0 (ABS modulates pressure
below the 150 bar line); `fl_brake_surface_C` peaks ~273 °C, bulk ~190 °C, pad ~184 °C, fluid ~39 °C;
`fl_brake_fade` stays ≥ 0.998 after warm-up; `fl_abs_cycles` grows through the stop (21–111 depending
on rate, hysteresis threshold 0.012); `brake_ebd_front_share` sits near 0.70 under load transfer;
`regen_kW` peaks at the 400 kW cap without altering the tire-limited force.

## 3. Stop harness bench CSV (`Saved/BrakeOverhaul/brake_bench.csv`)

Long format `path,metric,value,unit` written by `UnrealTour.Drive.BrakeBench`; validated with:

```powershell
& $py Tools\BrakeAnalysis.py --mode bench Saved\BrakeOverhaul\brake_bench.csv
```

| Group | Metrics |
|---|---|
| `active` | `active_300_100_m/g/s/peak_g/at200_kph`, `active_300_0_m`, `active_200_0_m`, `active_100_0_m`, `active_200_100_m`, `active_peak_disc_C/bulk_C/pad_C/fluid_C`, `active_min_fade`, `active_abs_cycles`, `active_abs_duty`, `active_regen_kJ`, `active_max_aero_deploy`, `active_planner_estimate_m`, `active_time400_s`, `active_trap400_kph`, `active_peak_kph` |
| `compat` | `compat_300_100_m/g`, `compat_300_0_m`, `compat_200_0_m`, `compat_100_0_m` |
| `rates` | `rate{30,60,120,240}_300_100_m/g`, `rate{...}_100_0_m`, `rate{...}_trace_cycles` |
| `fade` | 10 × 100→0 with 15 s cooldown: `stopN_100_0_m`, `stopN_peak_pad_C`, `stopN_min_fade`, `recovery_fade`, `recovery_pad_C` |
| `fade300` | 6 × 300→100 with 8 s cooldown: `stopN_300_100_m`, `stopN_peak_pad_C`, `stopN_min_fade` |

`Tools/BrakeAnalysis.py --mode bench` gates: active 300→100 ≤ 200 m and ≥ 1.55 g, 300→0 ≤ 235 m,
100→0 23–30 m, 200→0 88–112 m, 0–400 m 9.245 ± 0.02 s, peak 361.77 ± 1.0 km/h; compat 100→0 and
200→0 within 0.5/1.0 m; repeated 100→0 last/first ≤ 1.15×.

## 4. Stop trace CSV (`Saved/BrakeOverhaul/stop_300_100_trace.csv`)

Per-sample header (`WriteTraceCsv` in `TourBrakeValidation.cpp`):

```
time_s,dist_m,speed_mps,decel_g,pedal_raw,pedal_eff,down_N,drag_N,aero_deploy,regen_N,ebd_share,yaw_rads,lateral_m,any_abs,any_locked,
<fl|fr|rl|rr>_load_N,_grip_N,_fx_N,_brake_torque_Nm,_pressure_bar,_slip,_disc_surface_C,_disc_bulk_C,_pad_C,_fluid_C,_fade,_abs_active
```

Summary with `Tools/BrakeAnalysis.py --mode trace <csv>`; the bench trace has 300→100 samples at
120 Hz and is used for the deceleration/load/thermal plots and owner review.

## 5. Analysis tools

| Tool | Purpose | Usage |
|---|---|---|
| `Tools/BrakeAnalysis.py` | Straight capture metrics/slices/gates, bench CSV gates, trace summary, JSON compare | `--mode straight --gates active DIR...`, `--mode bench CSV`, `--mode trace CSV`, `--mode compare A.json B.json` |
| `Tools/PhysicsBench.py` | Compare straight captures against active/compat baseline (auto-selects by `physics_mode`), adds 300→100/300→0 metrics | `python Tools/PhysicsBench.py <dir...>` |
| `Tools/TestUltra.py` | Straight capture identities, battery/SOC/regen balance, rate sensitivity | `python Tools/TestUltra.py DIR...` (run active and compat separately) |
| `Tools/TestRacingDriver.py` | AutoDrive lap validity, clearance, sector/exit analysis | `python Tools/TestRacingDriver.py <race60-dir>` |
| `Tools/BrakeOwnerCheck.ps1` | End-to-end owner/CI matrix (build, captures, tests, bench, gates) | `pwsh -File Tools/BrakeOwnerCheck.ps1 -SkipBuild` |
| `Tools/BrakeReport.py` | Generates a markdown summary from the latest artifacts | `python Tools/BrakeReport.py --root Saved/BrakeOverhaul/final --out Saved/BrakeOverhaul/final/summary.md` |

## 6. Cross-checks and identities (what should never break)

- `power.csv` force identity: `AppliedDriveN − BrakeN − RollingN == Σ Fx` within 0.005 N (measured
  max 0.002 N on the final captures).
- Battery identity: `dc_kW − 2 − drive_kW/(0.97·0.928) + 0.8·regen_kW == 0` within 0.001 kW.
- Regen cap: `regen_kW ≤ 400.001`, `regen_N ≤ brake_N`, no regen on coast.
- Grip circle: `hypot(fx_N, fy_N) ≤ grip_N + 0.01` per wheel.
- Stop speed monotonicity: `vx_mps` decreases monotonically during the stop (no re-acceleration
  under brake-only input).
- Determinism: repeated stop harness runs give identical `Digest`; repeated runs on the same build
  reproduce the same `power.csv` metrics within 1e-6 for fixed timestep.
- Compat rollback: `physics_mode = 0` captures match `Docs/PhysicsBaselineCompat.json` (0–100
  2.38834 s, 400 m 9.24533 s, peak 361.773 km/h, 300→100 236.63 m, 100→0 32.168 m).

## 7. Owner-facing HUD and audio hooks

`TourDisplay.cpp` draws a compact Ultra brake line using `FTourTelemetry` fields populated in
`TourMode.cpp`: `BRK <front>/<rear> BAR DISC <front surface> C PAD <front pad> C FLUID <max> C
FADE <min pad fade %> [ABS] [ASSIST]`. The line turns red on a pad-fade/fluid warning and amber when
ABS is active. `TourBrakeModes::UpdateAudioCues` produces bounded cue levels (`SquealLevel`,
`GrindLevel`, `AbsPulseHz`, `AbsPulseLevel`, `FadeBeep`, `FluidAlert`) for a future audio hook; no
audio assets or playback code were modified by this overhaul.
