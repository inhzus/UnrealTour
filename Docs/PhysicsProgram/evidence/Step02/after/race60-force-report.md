# Force graph report — race60

**Verdict: `TOUR FORCE GRAPH PASS`**

- Capture: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step2\race60\power.csv`
- Log: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step2\race60\game.log`
- Rows: 17433 — schema columns: 255 — profile: active
- Physics mode flag: `active`; command-line flags: FPS=60.0, fixed_timestep=True, benchmark=True, compat=False
- Steering model: ackermann (inferred by longitudinal residual p50 (ackermann vs straight wheels))
- Mass: 2435.0 kg (game.log mass=2435.0); g=9.8 m/s²; Izz=5611.863 kg·m²; angular damping=0.68 s⁻¹
- Tool: ForceGraphReport.py v1.0 (Python stdlib only)

## Check summary

| Check | Status | Key metrics | Tolerance |
|---|---|---|---|
| Header schema, row integrity and time base | **PASS** | rows=17433, cols=255, misaligned=0, invalid=0, rate=60.00 Hz | misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s |
| Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel) | **PASS** | p99=0.0020 N, max=0.0020 N | max abs residual <= 0.5 N |
| sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces) | **PASS** | p50=29.8 N (0.59%W p95, 3.57%W p99), max=19258 N | p50<=1%W, p95<=3%W, p99<=8%W, frac(\|r\|>10%W)<=1% |
| sum(Fy_body) + aero_side_N == m * a_lat | **PASS** | p95=64.5 N (0.27%W), p99=129.9 N (0.54%W) | p95<=2%W, p99<=5%W |
| sum(load_N) == m*g + down_N + m*a_z | **PASS** | p50=0.90 N, p95=5.22 N, p99=8.57 N (0.04%W), max=10018 N | p50<=0.5%W, p99<=2%W, frac(\|r\|>10%W)<=0.5% |
| Peak total tire load vs m*g + downforce at the same instant | **PASS** | peak=25924 N vs m·g+down=25552 N (excess +372 N, +1.56%W) at t=112.717 s, 269.7 km/h | \|peak_load - (m*g + down_N)\| <= 5%W at peak instant |
| Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r | **PASS** | p50=11.8 N·m, p95=94.6 N·m, p99=319.0 N·m, max=3162 N·m | p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm |
| Aero drag/downforce scale with v^2 | **PASS** | CdA=0.7202 m² (p05..p95 0.7197..0.7217); down coeff=0.4914 m²; front share=0.367; \|drag-aero_drag\|max=0.0000 N | CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N |
| Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N | **PASS** | max util=1.0000, saturated rows=6637, neg load/grip=0/0 | max utilization <= 1.01; grip_N/load_N >= 0 |
| Unit/sign checks (yaw rate, wheel speed, slips, controls, power) | **PASS** | yaw-rate p99=0.197 deg/s; wheel vx p99=0.502 m/s; max\|kappa\|=0.100; max\|slip\|=0.086; power max=0.0000 kW | yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; \|kappa\|,\|slip\|<=1.5; controls [0,1]; power identity <=0.05 kW |

## Statistical detail (absolute residuals)

| Residual | n | mean abs | p50 | p95 | p99 | max | units |
|---|---|---|---|---|---|---|---|
| Force identity drive-brake-rolling-ΣFx(wheel) | 17433 | 0.000 | 0.000 | 0.001 | 0.002 | 0.002 | N |
| Longitudinal balance (trapezoid) | 17432 | 90.315 | 29.790 | 140.565 | 851.832 | 19258.302 | N |
| Lateral balance (trapezoid) | 17432 | 27.378 | 21.612 | 64.512 | 129.946 | 329.791 | N |
| Vertical load balance (trapezoid, incl. m·az) | 17432 | 2.133 | 0.900 | 5.223 | 8.573 | 10018.357 | N |
| Yaw moment balance (trapezoid) | 17432 | 29.609 | 11.797 | 94.590 | 319.013 | 3162.473 | N·m |
| Longitudinal balance (forward sample) | 17432 | 172.173 | 47.848 | 313.743 | 1780.886 | 39728.157 | N |
| Lateral balance (forward sample) | 17432 | 72.144 | 48.726 | 222.302 | 373.211 | 805.637 | N |
| Vertical balance (forward sample) | 17432 | 4.598 | 1.300 | 12.378 | 41.486 | 20363.906 | N |
| Yaw balance (forward sample) | 17432 | 64.852 | 23.641 | 250.920 | 724.747 | 4657.835 | N·m |

Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the
interval-start force sample against the velocity change of that interval; the forward
column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous
throttle/brake/ABS cuts within one frame.

Worst residual sample per channel (trapezoid estimator):

| Residual | time (s) | value | speed (km/h) | throttle | brake |
|---|---|---|---|---|---|
| longitudinal | 96.13 | +19258.3 N | 142.3 | 0.00 | 0.41 |
| lateral | 195.95 | +329.8 N | 135.3 | 0.00 | 0.71 |
| vertical | 0.00 | -10018.4 N | 0.0 | 1.00 | 0.00 |
| yaw moment | 166.68 | +3162.5 N*m | 116.6 | 0.00 | 0.35 |

Row 0 is the grid start-up frame where suspension loads ramp from zero; driving
events are the remaining peaks at abrupt pedal/ABS transitions.

## Force and load peaks

| Channel | min | max |
|---|---|---|
| drive_N | -1.9 | 29638.4 |
| brake_N | 0.0 | 30287.1 |
| rolling_N | 0.0 | 334.5 |
| drag_N | 0.0 | 2626.3 |
| down_N | 0.0 | 1851.4 |
| sum_load_N | 0.0 | 25924.4 |
| sum_fx_body_N | -30405.4 | 29282.9 |
| sum_fy_body_N | -26465.7 | 26927.1 |
| sum_mz_tire_Nm | -8271.6 | 6894.0 |
| solver_substeps_values | [1.0, 8.0] | |

## Per-wheel summary

| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |
|---|---|---|---|---|---|---|---|
| FL | 11206.5 | -10142.0..5035.5 | -4536.8..11528.0 | 12722.8 | 1.0000 | 1.0000 | 1673 |
| FR | 10910.3 | -10107.6..5031.2 | -11284.4..4452.6 | 12439.1 | 1.0000 | 1.0000 | 2374 |
| RL | 10768.0 | -6258.9..10958.0 | -4003.4..11261.9 | 12301.8 | 1.0000 | 1.0000 | 1282 |
| RR | 10864.5 | -6247.8..10731.1 | -10863.7..3977.3 | 12394.9 | 1.0000 | 1.0000 | 1308 |

## Segments

### Accelerating — 38 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.02 | 5.18 | 5.17 | 0.6→184.0 | 184.0 | 29638 | 2 | 0.213 | 1.004 | 6.6 | 3.21 |
| 2 | 8.35 | 11.70 | 3.35 | 115.5→183.9 | 183.9 | 19262 | 103 | 1.042 | 0.597 | 18.5 | 3.39 |
| 3 | 14.03 | 16.38 | 2.35 | 143.7→189.0 | 189.0 | 17138 | 38 | 1.086 | 0.563 | 13.0 | 2.49 |
| 4 | 20.98 | 23.88 | 2.90 | 63.1→115.7 | 115.7 | 18551 | 15 | 0.993 | 0.528 | 30.8 | 6.83 |
| 5 | 27.62 | 31.75 | 4.13 | 58.3→151.8 | 151.8 | 25799 | 13 | 0.992 | 0.647 | 34.2 | 8.17 |
| 6 | 34.17 | 42.55 | 8.38 | 110.4→264.7 | 264.7 | 19563 | 489 | 1.020 | 0.526 | 17.3 | 2.69 |
| 7 | 50.33 | 52.35 | 2.02 | 84.1→133.9 | 133.9 | 21708 | 14 | 0.992 | 0.712 | 22.6 | 4.19 |
| 8 | 59.60 | 64.53 | 4.93 | 86.6→200.8 | 200.8 | 21036 | 14 | 1.029 | 0.665 | 25.2 | 5.02 |
| 9 | 66.70 | 67.63 | 0.93 | 164.3→174.9 | 174.9 | 12074 | 10 | 0.909 | 0.341 | 11.9 | 1.99 |
| 10 | 68.12 | 72.42 | 4.30 | 177.0→247.3 | 247.3 | 16385 | 6 | 1.021 | 0.468 | 12.1 | 1.56 |
| 11 | 77.50 | 84.80 | 7.30 | 115.4→246.2 | 246.2 | 18642 | 38 | 1.062 | 0.519 | 18.5 | 3.59 |
| 12 | 89.95 | 92.13 | 2.18 | 111.1→161.2 | 161.2 | 21125 | 211 | 1.104 | 0.666 | 21.1 | 2.82 |

(26 further accelerating windows are listed in the JSON report.)

### Braking — 36 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.30 | 8.22 | 2.92 | 184.3→115.5 | 184.3 | 110 | 21864 | 1.045 | -0.646 | 18.0 | 1.40 |
| 2 | 11.72 | 13.77 | 2.05 | 184.2→144.8 | 184.2 | 16464 | 21571 | 1.110 | -0.499 | 16.8 | 1.40 |
| 3 | 16.40 | 20.65 | 4.25 | 189.1→63.0 | 189.1 | 7251 | 28438 | 1.045 | -0.832 | 32.8 | 6.23 |
| 4 | 23.90 | 26.75 | 2.85 | 116.1→58.6 | 116.1 | 17196 | 22060 | 1.012 | -0.562 | 34.0 | 6.89 |
| 5 | 31.77 | 34.08 | 2.32 | 152.2→110.7 | 152.2 | 16440 | 15421 | 1.026 | -0.470 | 17.7 | 1.60 |
| 6 | 42.57 | 48.73 | 6.17 | 264.8→90.2 | 264.8 | 9437 | 27613 | 1.074 | -0.782 | 22.4 | 2.63 |
| 7 | 52.37 | 55.07 | 2.70 | 134.4→83.9 | 134.4 | 21838 | 22468 | 1.091 | -0.503 | 25.3 | 3.42 |
| 8 | 64.58 | 66.22 | 1.63 | 200.9→164.7 | 200.9 | 91 | 15668 | 1.115 | -0.572 | 17.6 | 1.84 |
| 9 | 72.43 | 77.30 | 4.87 | 247.5→115.4 | 247.5 | 11148 | 27014 | 1.077 | -0.744 | 18.8 | 1.42 |
| 10 | 84.82 | 87.50 | 2.68 | 246.4→167.1 | 246.4 | 11290 | 28328 | 1.019 | -0.812 | 12.4 | 0.42 |
| 11 | 87.73 | 89.82 | 2.08 | 168.5→111.3 | 168.5 | 9670 | 26971 | 1.104 | -0.749 | 21.2 | 2.30 |
| 12 | 92.15 | 94.55 | 2.40 | 161.4→107.4 | 161.4 | 8474 | 25041 | 1.063 | -0.606 | 19.7 | 1.57 |

(24 further braking windows are listed in the JSON report.)

### Cornering — 42 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.90 | 11.10 | 5.20 | 169.8→169.7 | 169.8 | 19262 | 21864 | 1.049 | 0.026 | 18.5 | 3.39 |
| 2 | 11.68 | 16.75 | 5.07 | 183.5→175.5 | 189.1 | 17138 | 26550 | 1.110 | -0.018 | 16.9 | 2.49 |
| 3 | 17.48 | 24.05 | 6.57 | 144.6→112.2 | 144.6 | 18551 | 25909 | 1.047 | -0.132 | 32.9 | 6.83 |
| 4 | 24.40 | 30.77 | 6.37 | 100.8→119.1 | 119.1 | 25010 | 21114 | 1.013 | 0.090 | 35.4 | 8.21 |
| 5 | 31.48 | 36.75 | 5.27 | 143.9→169.7 | 169.7 | 22307 | 15421 | 1.027 | 0.164 | 17.7 | 2.69 |
| 6 | 38.87 | 39.38 | 0.52 | 213.6→222.2 | 222.2 | 13576 | 0 | 0.332 | 0.471 | 3.3 | 0.44 |
| 7 | 42.92 | 43.77 | 0.85 | 250.3→216.6 | 250.3 | 91 | 26224 | 0.414 | -1.120 | 3.8 | 0.31 |
| 8 | 45.10 | 52.50 | 7.40 | 161.2→131.4 | 161.2 | 21838 | 25440 | 1.074 | -0.092 | 24.6 | 4.19 |
| 9 | 52.95 | 62.50 | 9.55 | 116.5→155.6 | 155.6 | 21036 | 20942 | 1.091 | 0.138 | 27.6 | 5.38 |
| 10 | 63.58 | 69.13 | 5.55 | 182.9→194.2 | 201.1 | 16600 | 15668 | 1.115 | 0.090 | 17.6 | 1.99 |
| 11 | 72.15 | 72.87 | 0.72 | 243.9→231.1 | 247.5 | 11383 | 25201 | 0.338 | -0.514 | 6.0 | 0.71 |
| 12 | 73.73 | 81.33 | 7.60 | 195.3→190.6 | 195.3 | 18642 | 24978 | 1.077 | 0.010 | 18.8 | 3.59 |

(30 further cornering windows are listed in the JSON report.)

## Aero

- Fit samples (v > 15.0 m/s): 17354
- Effective CdA: median 0.7202 m² (p05 0.7197, p95 0.7217); expected 0.72 m²
- Downforce coefficient down_N/(0.5ρv²): median 0.4914 m² (p05 0.4689, p95 0.5040); baseline DownArea 0.48 m² (GT ride-height factor raises it up to ~1.09×)
- Front downforce share median: 0.3668
- max |drag_N − aero_drag_N|: 0.0000 N; max |down_N − (aero_front_N + aero_rear_N)|: 0.0010 N

## Extras

- assist_tc_active_rows: 0
- assist_esc_active_rows: 10150
- max_assist_tc_cut: 0.000
- max_assist_esc_yaw_Nm: 111.380
- aero_cop_m_median: 1.900

## Artifacts

- `force_residuals.svg` — standalone SVG
- `lateral_yaw_vs_speed.svg` — standalone SVG
- `longitudinal_vs_speed.svg` — standalone SVG
- `per_wheel_corner.svg` — standalone SVG
- `race60-force-report.json` — machine-readable report

## Warnings and data gaps

- 74 unknown column(s) ignored: loop_inner_ms, loop_clamped, loop_force_fwd_N, loop_force_right_N, loop_force_up_N, loop_torque_fwd_Nm, loop_torque_right_Nm, loop_torque_yaw_Nm ...
- Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.

