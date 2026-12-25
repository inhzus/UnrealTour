# RFC-AI-2.0 Phase 2A (`physics` Domain) — Smooth Downshift, Continuous Brake-Priority & `AeroDraft` / `AdvisoryShiftRequest` Plumbing

Status: **Complete & Verified on `orca/physics-overhaul` (branched from canonical `main` `eaddfc5`; ready for `infra` Phase 3 acceptance)**.

## Summary of Changes (Strictly Within RFC Phase 2A Ownership)
Touched ONLY `UltraDrive.h`, `UltraDrive.cpp`, `TourContact.h`, `TourDriverAssistTests.cpp`, `Check.cmd`, and `CheckFast.cmd` (zero overlap with Step 11B `TourHaptics`/`TourSteering`/`TourFfbChannel`/`TourWheelDevice` or `ai` files; canonical `main` untouched):

1. **P1 — Downshift Negative Clutch Cap & Tight Closed-Loop Rev-Match (`UltraDrive.{h,cpp}`)**:
   - Added symmetric negative clutch engagement cap (`DownshiftClutchCapFactor = 1.15`, `DownshiftClutchMinNm = 40.0 N·m`, scaled by `ShiftTorqueScale`) eliminating `-3.2 to -4.6 kN` single-frame rear `Fx` downshift slams.
   - Tightened rev-match blip (`BlipPropBandRpm = 600.0`, `BlipMatchTolRpm = 60.0`, `ShiftBlipDurationS = 0.080 s` matching real 60–80 ms FIA GT3 pneumatic blip and preserving `GT3GearboxAndStep4`'s 10-step `120 Hz` test with zero loosened thresholds; exit condition `BlipErr <= BlipMatchTolRpm` prevents coarse-step window skipping).
2. **P2 — Downshift Blip Torsional Unload & Continuous All-`Qy` / Coasting Longitudinal Relaxation (`UltraDrive.{h,cpp}`)**:
   - Added symmetric `ShiftBlipUnloadTauS = 0.020 s` exponential axle-torque decay during `ShiftBlipTimer > 0.` (no single-frame step to `0 N·m`).
   - Removed the coasting longitudinal-relaxation bypass above standstill (`CoastRelaxResetSpeedMps = 1.0 m/s`).
   - Fed `RelaxedRequest = Sign(RelaxKappa) * SlipShape(|RelaxKappa| / PeakSlipRatio) * GripN` into `CombinedForcesRequest` so `FxBase` is physically relaxed across ALL `|Qy|` (eliminating the `|Qy| >= 0.17` discontinuity while staying bit-exact at steady state for `ForceGraphReport 10/10`).
3. **P3 — Corner-Aware Auto-Downshift Inhibit/Hysteresis & `AdvisoryShiftRequest` (`UltraDrive.{h,cpp}`)**:
   - Replaced `Stop > 0.20` bypass with `AutoDownLatGBrakeBypass = 0.55` and added `AutoDownHysteresisRpm = 250.0` at high lateral G (`> 8.5 m/s²`), keeping heavy-brake (`> 55%`) and lugging (`< 3,500 rpm`) downshifts intact.
   - Added `FVehicleState::AdvisoryShiftRequest` separate from manual `PendingShiftRequest`: obeys auto-shift safety/over-rev (`96%`) & cooldown guards without setting `ManualShiftHoldTimer`.
4. **P4 — Continuous Brake-Priority Ramp `[0.04, 0.12]` (`UltraDrive.{h,cpp}`)**:
   - Unified `BrakePriorityStart = 0.04` (aligned with `GT3Race().Pedal.AnalogDeadzone`) to `BrakePriorityFull = 0.12` via `SmoothStep`, removing binary `Brake > 0` / `Stop > 0.02` cliffs in active mode while keeping `-TourPhysicsCompat` binary bit-exact and `DriveN <= 0` for `Brake >= 0.12`.
5. **P5 — `TourContact::FControls` Plumbing (`TourContact.h`)**:
   - Appended `double AeroDraft = 0.` (`[0, 1]` normalized, forwarded to `Vehicle->AeroDraft`) and `int32 AdvisoryShiftRequest = 0` to `TourContact::FControls`.
6. **P6 — Dedicated Automation Suite (`TourDriverAssistTests.cpp`, `Check.cmd`, `CheckFast.cmd`)**:
   - Added `UnrealTour.Drive.GT3Phase2ASmoothDrivetrain` covering all 6 assertions and registered it in `Check.cmd` & `CheckFast.cmd` (50 required tests).

## BEFORE vs AFTER Quantitative Results

| Metric | BEFORE (`eaddfc5` / RFC `04b4514`) | AFTER (Phase 2A Verified) | Gate / Status |
|---|---:|---:|---|
| Corner `3→2` downshift (`1.33 g`, `|Qy|=0.42`, `Brk=0.25`) rear jerk | `15.8–21.3 g/s` (`-3.2..-4.6 kN` slam) | **`1.31 g/s`** (`drv=-314 N`, `49.1 RPM` err, `0` lockup) | `<= 5.0 g/s` **PASS** |
| Silverstone Lap 2 braking downshifts (`10` events incl. Loop `1.26 g` & Brooklands `1.37 g`) | `11.7–21.3 g/s` | **`0.79–3.92 g/s`** (Loop `2.56 g/s`, Brooklands `3.92 g/s`) | `<= 5.0 g/s` **PASS** |
| Continuous brake-priority crossover (`Pedal=0.50`, `Brk 0.25→0`) | `25–31/lap` binary spikes up to `37.5 g/s` | **`1.49 g/s`** unit test (`0` binary spikes; live AI 1.0 `>10 g/s` drops to `3`) | `<= 6.0 g/s` **PASS** |
| Straight `GT3RollAndShiftQuality` (`upJerk` / `downRpmErr` / `downRearSlip`) | `15.1 g/s` / `9 RPM` / `0.07` | **`14.0 g/s`** / **`5 RPM`** / **`0.068`** | **Improved / PASS** |
| `AeroDraft = 0.7` drag scaling (`GT3Race DraftingStrength = 0.36`) | Not wired on `FControls` | `2576.6 → 1927.8 N` (**`0.7482`** vs exact `0.7480`) | **PASS** |
| `AdvisoryShiftRequest = -1` isolation | Not available | Shifts `4→3` with **`ManualShiftHoldTimer = 0.000`** + `overRevProtected = 1` | **PASS** |
| `ForceGraphReport.py` (GT3 & SU7) | `10/10` both cars | **GT3 `10/10 PASS`** (`0.0020 N`, `saturated_rows=0`), **SU7 `10/10 PASS`** (`0.0020 N`) | **PASS** |
| `CheckFast.cmd -ExistingBuild -FullAuto -WithSmoke` | `77/77` | **`78/78` Automation PASS (`50/50` req) + GT3 Smoke PASS** | **PASS** |
| Full `Check.cmd -ExistingBuild` | `49/49` | **`50/50` req + Smoke/Probe/LapTest/SU7 2-lap (`139.127/138.594 s`) PASS** | **PASS** |

> **Integration Note for `infra` & `ai` Phase 2B**: On legacy AI 1.0 (pre-Phase 2B), `AutoDownLatGBrakeBypass = 0.55` cleanly eliminates mid-corner braking downshifts, which causes AI 1.0 (not yet sending `AdvisoryShiftRequest = -1` in straight-line braking) to execute 3 full-throttle (`thr = 1.0, brk = 0.0`) exit kickdowns (`stn = 1898 / 2138 / 3952 m`, positive acceleration ramps `15.5–19.8 g/s`, shifting AI 1.0 GT3 Lap 2 from `132.08` to `133.39 s`). Once `ai` Phase 2B pre-downshifts via `Controls.AdvisoryShiftRequest = -1` in straight-line braking, those full-throttle exit kickdowns disappear completely.
