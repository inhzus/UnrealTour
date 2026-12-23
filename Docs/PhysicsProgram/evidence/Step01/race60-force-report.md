# Force graph report — race60

**Verdict: `TOUR FORCE GRAPH PASS`**

- Capture: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsOverhaul\active\race60\power.csv`
- Log: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsOverhaul\active\race60\game.log`
- Rows: 17433 — schema columns: 181 — profile: active
- Physics mode flag: `active`; command-line flags: FPS=60.0, fixed_timestep=True, benchmark=True, compat=False
- Steering model: ackermann (inferred by longitudinal residual p50 (ackermann vs straight wheels))
- Mass: 2435.0 kg (game.log mass=2435.0); g=9.8 m/s²; Izz=5611.863 kg·m²; angular damping=0.68 s⁻¹
- Tool: ForceGraphReport.py v1.0 (Python stdlib only)

## Check summary

| Check | Status | Key metrics | Tolerance |
|---|---|---|---|
| Header schema, row integrity and time base | **PASS** | rows=17433, cols=181, misaligned=0, invalid=0, rate=60.00 Hz | misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s |
| Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel) | **PASS** | p99=0.0020 N, max=0.0030 N | max abs residual <= 0.5 N |
| sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces) | **PASS** | p50=30.6 N (0.59%W p95, 3.66%W p99), max=19114 N | p50<=1%W, p95<=3%W, p99<=8%W, frac(\|r\|>10%W)<=1% |
| sum(Fy_body) + aero_side_N == m * a_lat | **PASS** | p95=64.1 N (0.27%W), p99=130.1 N (0.55%W) | p95<=2%W, p99<=5%W |
| sum(load_N) == m*g + down_N + m*a_z | **PASS** | p50=0.90 N, p95=5.17 N, p99=8.52 N (0.04%W), max=10030 N | p50<=0.5%W, p99<=2%W, frac(\|r\|>10%W)<=0.5% |
| Peak total tire load vs m*g + downforce at the same instant | **PASS** | peak=25883 N vs m·g+down=25553 N (excess +330 N, +1.38%W) at t=112.7 s, 269.8 km/h | \|peak_load - (m*g + down_N)\| <= 5%W at peak instant |
| Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r | **PASS** | p50=11.9 N·m, p95=91.4 N·m, p99=309.2 N·m, max=3130 N·m | p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm |
| Aero drag/downforce scale with v^2 | **PASS** | CdA=0.7202 m² (p05..p95 0.7198..0.7216); down coeff=0.4912 m²; front share=0.367; \|drag-aero_drag\|max=0.0000 N | CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N |
| Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N | **PASS** | max util=1.0000, saturated rows=6594, neg load/grip=0/0 | max utilization <= 1.01; grip_N/load_N >= 0 |
| Unit/sign checks (yaw rate, wheel speed, slips, controls, power) | **PASS** | yaw-rate p99=0.195 deg/s; wheel vx p99=0.502 m/s; max\|kappa\|=0.100; max\|slip\|=0.086; power max=0.0000 kW | yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; \|kappa\|,\|slip\|<=1.5; controls [0,1]; power identity <=0.05 kW |

## Statistical detail (absolute residuals)

| Residual | n | mean abs | p50 | p95 | p99 | max | units |
|---|---|---|---|---|---|---|---|
| Force identity drive-brake-rolling-ΣFx(wheel) | 17433 | 0.000 | 0.000 | 0.001 | 0.002 | 0.003 | N |
| Longitudinal balance (trapezoid) | 17432 | 90.750 | 30.642 | 141.006 | 873.854 | 19113.949 | N |
| Lateral balance (trapezoid) | 17432 | 27.305 | 21.511 | 64.119 | 130.073 | 322.131 | N |
| Vertical load balance (trapezoid, incl. m·az) | 17432 | 2.123 | 0.897 | 5.166 | 8.515 | 10030.326 | N |
| Yaw moment balance (trapezoid) | 17432 | 29.375 | 11.866 | 91.417 | 309.202 | 3129.551 | N·m |
| Longitudinal balance (forward sample) | 17432 | 172.239 | 48.064 | 314.518 | 1809.437 | 39473.272 | N |
| Lateral balance (forward sample) | 17432 | 71.668 | 48.541 | 220.544 | 371.006 | 788.994 | N |
| Vertical balance (forward sample) | 17432 | 4.594 | 1.304 | 12.289 | 40.788 | 20386.989 | N |
| Yaw balance (forward sample) | 17432 | 64.325 | 23.666 | 248.614 | 711.433 | 4595.362 | N·m |

Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the
interval-start force sample against the velocity change of that interval; the forward
column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous
throttle/brake/ABS cuts within one frame.

Worst residual sample per channel (trapezoid estimator):

| Residual | time (s) | value | speed (km/h) | throttle | brake |
|---|---|---|---|---|---|
| longitudinal | 96.13 | +19114.0 N | 142.2 | 0.00 | 0.40 |
| lateral | 195.95 | +322.1 N | 135.3 | 0.00 | 0.72 |
| vertical | 0.00 | -10030.3 N | 0.0 | 1.00 | 0.00 |
| yaw moment | 166.68 | +3129.6 N*m | 116.5 | 0.00 | 0.34 |

Row 0 is the grid start-up frame where suspension loads ramp from zero; driving
events are the remaining peaks at abrupt pedal/ABS transitions.

## Force and load peaks

| Channel | min | max |
|---|---|---|
| drive_N | -3.2 | 29630.4 |
| brake_N | 0.0 | 29955.6 |
| rolling_N | 0.0 | 334.4 |
| drag_N | 0.0 | 2621.1 |
| down_N | 0.0 | 1844.6 |
| sum_load_N | 0.0 | 25882.6 |
| sum_fx_body_N | -30120.5 | 29275.0 |
| sum_fy_body_N | -26454.2 | 26917.3 |
| sum_mz_tire_Nm | -8262.7 | 6827.9 |
| solver_substeps_values | [1.0, 9.0] | |

## Per-wheel summary

| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |
|---|---|---|---|---|---|---|---|
| FL | 11205.7 | -9734.3..5033.6 | -4533.1..11526.6 | 12722.0 | 1.0000 | 1.0000 | 1661 |
| FR | 10904.7 | -10100.1..5029.3 | -11285.5..4450.0 | 12433.7 | 1.0000 | 1.0000 | 2371 |
| RL | 10768.6 | -5983.8..10955.2 | -4002.5..11234.4 | 12302.3 | 1.0000 | 1.0000 | 1277 |
| RR | 10882.2 | -5991.8..10728.2 | -10925.7..3977.3 | 12412.0 | 1.0000 | 1.0000 | 1285 |

## Segments

### Accelerating — 38 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.02 | 5.18 | 5.17 | 0.6→184.0 | 184.0 | 29630 | 2 | 0.213 | 1.004 | 6.6 | 3.21 |
| 2 | 8.35 | 11.70 | 3.35 | 115.5→183.9 | 183.9 | 19262 | 103 | 1.042 | 0.597 | 18.5 | 3.39 |
| 3 | 14.03 | 16.38 | 2.35 | 143.7→189.0 | 189.0 | 17138 | 38 | 1.086 | 0.563 | 13.0 | 2.49 |
| 4 | 20.98 | 23.88 | 2.90 | 63.1→115.7 | 115.7 | 18548 | 15 | 0.993 | 0.528 | 30.8 | 6.83 |
| 5 | 27.62 | 31.75 | 4.13 | 58.3→151.8 | 151.8 | 25799 | 13 | 0.992 | 0.647 | 34.2 | 8.17 |
| 6 | 34.17 | 42.55 | 8.38 | 110.4→264.6 | 264.6 | 19563 | 489 | 1.020 | 0.526 | 17.3 | 2.69 |
| 7 | 50.33 | 52.35 | 2.02 | 84.1→133.9 | 133.9 | 21705 | 14 | 0.992 | 0.712 | 22.6 | 4.19 |
| 8 | 59.60 | 64.53 | 4.93 | 86.6→200.8 | 200.8 | 21036 | 14 | 1.029 | 0.665 | 25.2 | 5.02 |
| 9 | 66.70 | 67.63 | 0.93 | 164.3→174.9 | 174.9 | 12069 | 10 | 0.909 | 0.340 | 11.9 | 1.99 |
| 10 | 68.12 | 72.42 | 4.30 | 177.0→247.3 | 247.3 | 16386 | 6 | 1.022 | 0.468 | 12.1 | 1.56 |
| 11 | 77.50 | 84.80 | 7.30 | 115.4→246.2 | 246.2 | 18644 | 38 | 1.062 | 0.519 | 18.5 | 3.60 |
| 12 | 89.95 | 92.13 | 2.18 | 110.9→161.3 | 161.3 | 21058 | 212 | 1.101 | 0.669 | 21.0 | 2.81 |

(26 further accelerating windows are listed in the JSON report.)

### Braking — 36 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.30 | 8.22 | 2.92 | 184.3→115.5 | 184.3 | 110 | 21864 | 1.045 | -0.646 | 18.0 | 1.40 |
| 2 | 11.72 | 13.77 | 2.05 | 184.2→144.8 | 184.2 | 16464 | 21564 | 1.110 | -0.498 | 16.8 | 1.40 |
| 3 | 16.40 | 20.65 | 4.25 | 189.1→63.0 | 189.1 | 7256 | 28436 | 1.045 | -0.832 | 32.8 | 6.23 |
| 4 | 23.90 | 26.75 | 2.85 | 116.1→58.6 | 116.1 | 17201 | 22050 | 1.012 | -0.562 | 34.0 | 6.89 |
| 5 | 31.77 | 34.08 | 2.32 | 152.1→110.7 | 152.1 | 16448 | 15400 | 1.026 | -0.470 | 17.7 | 1.60 |
| 6 | 42.57 | 48.73 | 6.17 | 264.8→90.2 | 264.8 | 9440 | 27611 | 1.074 | -0.782 | 22.4 | 2.63 |
| 7 | 52.37 | 55.07 | 2.70 | 134.4→83.9 | 134.4 | 21835 | 22451 | 1.091 | -0.503 | 25.3 | 3.42 |
| 8 | 64.58 | 66.22 | 1.63 | 200.9→164.7 | 200.9 | 90 | 15654 | 1.115 | -0.571 | 17.6 | 1.84 |
| 9 | 72.43 | 77.30 | 4.87 | 247.5→115.4 | 247.5 | 11149 | 27005 | 1.078 | -0.744 | 18.8 | 1.41 |
| 10 | 84.82 | 87.52 | 2.70 | 246.4→166.9 | 246.4 | 11290 | 28269 | 1.020 | -0.809 | 12.4 | 0.44 |
| 11 | 87.73 | 89.82 | 2.08 | 168.2→111.3 | 168.2 | 9719 | 26734 | 1.102 | -0.746 | 21.2 | 2.25 |
| 12 | 92.15 | 94.55 | 2.40 | 161.5→107.4 | 161.5 | 8180 | 25092 | 1.063 | -0.607 | 19.7 | 1.56 |

(24 further braking windows are listed in the JSON report.)

### Cornering — 43 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.90 | 11.10 | 5.20 | 169.8→169.7 | 169.8 | 19262 | 21864 | 1.049 | 0.026 | 18.5 | 3.39 |
| 2 | 11.68 | 16.75 | 5.07 | 183.5→175.5 | 189.1 | 17138 | 26545 | 1.110 | -0.018 | 16.9 | 2.49 |
| 3 | 17.48 | 24.05 | 6.57 | 144.6→112.2 | 144.6 | 18548 | 25909 | 1.047 | -0.132 | 32.9 | 6.83 |
| 4 | 24.40 | 30.77 | 6.37 | 100.8→119.1 | 119.1 | 25008 | 21110 | 1.013 | 0.090 | 35.4 | 8.21 |
| 5 | 31.48 | 36.75 | 5.27 | 143.9→169.7 | 169.7 | 22308 | 15400 | 1.027 | 0.164 | 17.7 | 2.69 |
| 6 | 38.87 | 39.38 | 0.52 | 213.6→222.2 | 222.2 | 13576 | 0 | 0.332 | 0.471 | 3.3 | 0.44 |
| 7 | 42.92 | 43.77 | 0.85 | 250.3→216.6 | 250.3 | 92 | 26220 | 0.413 | -1.120 | 3.8 | 0.31 |
| 8 | 45.10 | 52.50 | 7.40 | 161.2→131.4 | 161.2 | 21835 | 25439 | 1.074 | -0.092 | 24.6 | 4.19 |
| 9 | 52.95 | 62.50 | 9.55 | 116.5→155.6 | 155.6 | 21036 | 20933 | 1.091 | 0.138 | 27.6 | 5.38 |
| 10 | 63.58 | 69.13 | 5.55 | 182.8→194.1 | 201.1 | 16602 | 15654 | 1.115 | 0.090 | 17.6 | 1.99 |
| 11 | 72.15 | 72.87 | 0.72 | 243.8→231.1 | 247.5 | 11383 | 25182 | 0.338 | -0.513 | 6.0 | 0.71 |
| 12 | 73.73 | 81.33 | 7.60 | 195.3→190.6 | 195.3 | 18644 | 24974 | 1.078 | 0.009 | 18.8 | 3.60 |

(31 further cornering windows are listed in the JSON report.)

## Aero

- Fit samples (v > 15.0 m/s): 17354
- Effective CdA: median 0.7202 m² (p05 0.7198, p95 0.7216); expected 0.72 m²
- Downforce coefficient down_N/(0.5ρv²): median 0.4912 m² (p05 0.4686, p95 0.5037); baseline DownArea 0.48 m² (GT ride-height factor raises it up to ~1.09×)
- Front downforce share median: 0.3669
- max |drag_N − aero_drag_N|: 0.0000 N; max |down_N − (aero_front_N + aero_rear_N)|: 0.0010 N

## Extras

- assist_tc_active_rows: 0
- assist_esc_active_rows: 10148
- max_assist_tc_cut: 0.000
- max_assist_esc_yaw_Nm: 110.450
- aero_cop_m_median: 1.900

## Artifacts

- `force_residuals.svg` — standalone SVG
- `lateral_yaw_vs_speed.svg` — standalone SVG
- `longitudinal_vs_speed.svg` — standalone SVG
- `per_wheel_corner.svg` — standalone SVG
- `race60-force-report.json` — machine-readable report

## Warnings and data gaps

- Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.

