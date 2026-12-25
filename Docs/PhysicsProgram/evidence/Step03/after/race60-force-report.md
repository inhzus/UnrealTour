# Force graph report — race60

**Verdict: `TOUR FORCE GRAPH PASS`**

- Capture: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step3\race60\power.csv`
- Log: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step3\race60\game.log`
- Rows: 16594 — schema columns: 400 — profile: active
- Physics mode flag: `active`; command-line flags: FPS=60.0, fixed_timestep=True, benchmark=True, compat=False
- Steering model: ackermann (inferred by longitudinal residual p50 (ackermann vs straight wheels))
- Mass: 2435.0 kg (game.log mass=2435.0); g=9.8 m/s²; Izz=5611.863 kg·m²; angular damping=0.68 s⁻¹
- Tool: ForceGraphReport.py v1.0 (Python stdlib only)

## Check summary

| Check | Status | Key metrics | Tolerance |
|---|---|---|---|
| Header schema, row integrity and time base | **PASS** | rows=16594, cols=400, misaligned=0, invalid=0, rate=60.00 Hz | misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s |
| Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel) | **PASS** | p99=0.0020 N, max=0.0020 N | max abs residual <= 0.5 N |
| sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces) | **PASS** | p50=47.0 N (1.75%W p95, 5.98%W p99), max=14147 N | p50<=1%W, p95<=3%W, p99<=8%W, frac(\|r\|>10%W)<=1% |
| sum(Fy_body) + aero_side_N == m * a_lat | **PASS** | p95=82.6 N (0.35%W), p99=161.3 N (0.68%W) | p95<=2%W, p99<=5%W |
| sum(load_N) == m*g + down_N + m*a_z | **PASS** | p50=0.95 N, p95=6.54 N, p99=12.37 N (0.05%W), max=10020 N | p50<=0.5%W, p99<=2%W, frac(\|r\|>10%W)<=0.5% |
| Peak total tire load vs m*g + downforce at the same instant | **PASS** | peak=28078 N vs m·g+down=27413 N (excess +665 N, +2.79%W) at t=108.25 s, 251.1 km/h | \|peak_load - (m*g + down_N)\| <= 5%W at peak instant |
| Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r | **PASS** | p50=25.6 N·m, p95=186.3 N·m, p99=434.9 N·m, max=1514 N·m | p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm |
| Aero drag/downforce scale with v^2 | **PASS** | CdA=0.7201 m² (p05..p95 0.7197..0.7748); down coeff=0.4999 m²; front share=0.366; \|drag-aero_drag\|max=0.0000 N | CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N |
| Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N | **PASS** | max util=1.0000, saturated rows=5157, neg load/grip=0/0 | max utilization <= 1.01; grip_N/load_N >= 0 |
| Unit/sign checks (yaw rate, wheel speed, slips, controls, power) | **PASS** | yaw-rate p99=0.228 deg/s; wheel vx p99=0.551 m/s; max\|kappa\|=0.100; max\|slip\|=0.092; power max=0.0000 kW | yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; \|kappa\|,\|slip\|<=1.5; controls [0,1]; power identity <=0.05 kW |

## Statistical detail (absolute residuals)

| Residual | n | mean abs | p50 | p95 | p99 | max | units |
|---|---|---|---|---|---|---|---|
| Force identity drive-brake-rolling-ΣFx(wheel) | 16594 | 0.000 | 0.000 | 0.001 | 0.002 | 0.002 | N |
| Longitudinal balance (trapezoid) | 16593 | 132.223 | 47.041 | 418.661 | 1425.922 | 14146.566 | N |
| Lateral balance (trapezoid) | 16593 | 32.306 | 26.433 | 82.610 | 161.305 | 435.349 | N |
| Vertical load balance (trapezoid, incl. m·az) | 16593 | 2.459 | 0.946 | 6.540 | 12.373 | 10019.729 | N |
| Yaw moment balance (trapezoid) | 16593 | 54.636 | 25.586 | 186.345 | 434.918 | 1513.744 | N·m |
| Longitudinal balance (forward sample) | 16593 | 273.833 | 71.867 | 908.251 | 3299.109 | 38417.755 | N |
| Lateral balance (forward sample) | 16593 | 88.214 | 59.412 | 276.570 | 459.984 | 945.401 | N |
| Vertical balance (forward sample) | 16593 | 6.119 | 1.427 | 20.058 | 71.101 | 20375.155 | N |
| Yaw balance (forward sample) | 16593 | 105.407 | 43.194 | 413.286 | 1010.167 | 4200.452 | N·m |

Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the
interval-start force sample against the velocity change of that interval; the forward
column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous
throttle/brake/ABS cuts within one frame.

Worst residual sample per channel (trapezoid estimator):

| Residual | time (s) | value | speed (km/h) | throttle | brake |
|---|---|---|---|---|---|
| longitudinal | 49.77 | +14146.6 N | 143.3 | 0.00 | 0.24 |
| lateral | 221.10 | +435.4 N | 171.2 | 0.00 | 0.71 |
| vertical | 0.00 | -10019.7 N | 0.0 | 1.00 | 0.00 |
| yaw moment | 147.70 | -1513.7 N*m | 182.9 | 0.00 | 0.43 |

Row 0 is the grid start-up frame where suspension loads ramp from zero; driving
events are the remaining peaks at abrupt pedal/ABS transitions.

## Force and load peaks

| Channel | min | max |
|---|---|---|
| drive_N | -395.2 | 30570.6 |
| brake_N | 0.0 | 39192.4 |
| rolling_N | 0.0 | 364.7 |
| drag_N | 0.0 | 2561.8 |
| down_N | 0.0 | 3597.0 |
| sum_load_N | 0.0 | 28077.7 |
| sum_fx_body_N | -39560.3 | 30208.9 |
| sum_fy_body_N | -32022.6 | 32621.4 |
| sum_mz_tire_Nm | -9682.0 | 8371.3 |
| solver_substeps_values | [1.0, 8.0] | |

## Per-wheel summary

| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |
|---|---|---|---|---|---|---|---|
| FL | 12681.1 | -14768.9..3585.9 | -5649.1..15660.6 | 17251.3 | 1.0000 | 1.0000 | 1366 |
| FR | 12214.7 | -14887.4..3564.6 | -15363.2..5508.8 | 16691.3 | 1.0000 | 1.0000 | 2069 |
| RL | 11264.4 | -9949.6..12375.7 | -3864.7..14747.0 | 15532.8 | 1.0000 | 1.0000 | 851 |
| RR | 11429.0 | -10600.3..11732.2 | -14518.5..3830.4 | 15735.0 | 1.0000 | 1.0000 | 871 |

## Segments

### Accelerating — 36 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 0.02 | 5.38 | 5.37 | 0.5→189.6 | 189.6 | 30571 | 0 | 0.211 | 0.996 | 6.1 | 3.11 |
| 2 | 8.05 | 11.47 | 3.42 | 125.3→192.7 | 192.7 | 18725 | 21 | 1.222 | 0.576 | 19.6 | 3.23 |
| 3 | 13.43 | 15.80 | 2.37 | 156.2→199.7 | 199.7 | 16361 | 15 | 1.254 | 0.539 | 12.8 | 2.23 |
| 4 | 19.95 | 22.77 | 2.82 | 68.8→122.6 | 122.6 | 21940 | 8 | 1.217 | 0.551 | 34.2 | 6.86 |
| 5 | 26.17 | 30.32 | 4.15 | 63.3→159.6 | 159.6 | 26178 | 7 | 1.189 | 0.659 | 37.8 | 7.97 |
| 6 | 32.37 | 40.92 | 8.55 | 120.4→270.7 | 270.7 | 20043 | 22 | 1.188 | 0.502 | 18.4 | 2.88 |
| 7 | 47.75 | 49.75 | 2.00 | 92.1→142.8 | 142.8 | 22786 | 9 | 1.200 | 0.730 | 24.8 | 4.04 |
| 8 | 56.23 | 61.42 | 5.18 | 92.7→208.4 | 208.4 | 21642 | 10 | 1.212 | 0.640 | 26.8 | 4.86 |
| 9 | 62.98 | 63.97 | 0.98 | 173.0→188.1 | 188.1 | 15796 | 13 | 1.122 | 0.449 | 11.8 | 1.81 |
| 10 | 64.60 | 68.92 | 4.32 | 187.8→254.6 | 254.6 | 15575 | 26 | 1.217 | 0.442 | 11.1 | 1.30 |
| 11 | 73.33 | 80.70 | 7.37 | 125.3→253.5 | 253.5 | 19546 | 19 | 1.261 | 0.503 | 18.7 | 3.29 |
| 12 | 85.12 | 87.37 | 2.25 | 119.8→170.5 | 170.5 | 21067 | 17 | 1.268 | 0.656 | 20.1 | 3.11 |

(24 further accelerating windows are listed in the JSON report.)

### Braking — 38 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.48 | 7.98 | 2.50 | 189.8→125.6 | 189.8 | 140 | 25738 | 1.219 | -0.704 | 19.3 | 1.91 |
| 2 | 11.52 | 13.23 | 1.72 | 192.9→156.7 | 192.9 | 81 | 28928 | 1.298 | -0.541 | 19.7 | 1.93 |
| 3 | 15.82 | 19.75 | 3.93 | 200.0→68.6 | 200.0 | 14742 | 36348 | 1.266 | -0.939 | 36.5 | 6.57 |
| 4 | 22.78 | 25.73 | 2.95 | 123.1→62.6 | 123.1 | 22345 | 27795 | 1.241 | -0.575 | 38.8 | 8.26 |
| 5 | 30.33 | 32.28 | 1.95 | 159.8→120.6 | 159.8 | 9537 | 22223 | 1.198 | -0.527 | 20.8 | 1.80 |
| 6 | 40.97 | 47.50 | 6.53 | 270.9→91.7 | 270.9 | 3442 | 37111 | 1.275 | -0.752 | 26.8 | 3.90 |
| 7 | 49.77 | 52.42 | 2.65 | 143.3→90.5 | 143.3 | 22307 | 33490 | 1.292 | -0.534 | 27.9 | 4.02 |
| 8 | 52.83 | 53.35 | 0.52 | 88.9→87.0 | 88.9 | -0 | 499 | 1.247 | -0.079 | 28.8 | 4.37 |
| 9 | 61.47 | 62.77 | 1.30 | 208.5→173.3 | 208.5 | 3805 | 25766 | 1.387 | -0.699 | 19.2 | 1.76 |
| 10 | 68.93 | 73.22 | 4.28 | 254.8→125.2 | 254.8 | 10717 | 34324 | 1.280 | -0.828 | 20.2 | 1.50 |
| 11 | 80.72 | 82.90 | 2.18 | 253.7→181.7 | 253.7 | 10806 | 35114 | 1.167 | -0.906 | 13.8 | 0.86 |
| 12 | 83.15 | 85.05 | 1.90 | 183.2→120.0 | 183.2 | 8920 | 36085 | 1.273 | -0.912 | 21.3 | 2.12 |

(26 further braking windows are listed in the JSON report.)

### Cornering — 42 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 5.73 | 10.72 | 4.98 | 184.6→176.1 | 184.6 | 18725 | 25738 | 1.224 | -0.023 | 19.6 | 3.23 |
| 2 | 11.23 | 15.93 | 4.70 | 187.8→194.7 | 200.0 | 16361 | 31489 | 1.298 | 0.068 | 19.7 | 2.23 |
| 3 | 16.72 | 22.88 | 6.17 | 152.8→119.5 | 152.8 | 22345 | 31799 | 1.266 | -0.149 | 36.5 | 6.86 |
| 4 | 23.22 | 29.27 | 6.05 | 106.2→127.3 | 127.3 | 26178 | 26109 | 1.241 | 0.104 | 40.3 | 8.49 |
| 5 | 29.78 | 34.82 | 5.03 | 144.8→176.1 | 176.1 | 22115 | 22223 | 1.200 | 0.202 | 20.8 | 2.88 |
| 6 | 36.82 | 37.38 | 0.57 | 216.2→225.3 | 225.3 | 13354 | 0 | 0.340 | 0.459 | 3.3 | 0.43 |
| 7 | 40.87 | 41.72 | 0.85 | 270.2→232.0 | 270.9 | 9890 | 34033 | 0.486 | -1.276 | 6.0 | 0.46 |
| 8 | 42.75 | 49.82 | 7.07 | 175.4→142.2 | 175.4 | 22786 | 31707 | 1.275 | -0.111 | 26.8 | 4.04 |
| 9 | 50.20 | 59.12 | 8.92 | 125.0→161.7 | 161.7 | 21642 | 27702 | 1.292 | 0.139 | 29.6 | 5.25 |
| 10 | 60.10 | 65.35 | 5.25 | 185.5→200.0 | 208.5 | 16282 | 25766 | 1.387 | 0.112 | 19.2 | 1.81 |
| 11 | 68.30 | 68.90 | 0.60 | 246.9→254.4 | 254.4 | 11183 | 0 | 0.345 | 0.354 | 2.9 | 0.36 |
| 12 | 69.83 | 77.00 | 7.17 | 210.1→197.4 | 210.1 | 19546 | 29701 | 1.280 | -0.023 | 20.2 | 3.29 |

(30 further cornering windows are listed in the JSON report.)

## Aero

- Fit samples (v > 15.0 m/s): 16517
- Effective CdA: median 0.7201 m² (p05 0.7197, p95 0.7748); expected 0.72 m²
- Downforce coefficient down_N/(0.5ρv²): median 0.4999 m² (p05 0.4845, p95 0.9914); baseline DownArea 0.48 m² (GT ride-height factor raises it up to ~1.09×)
- Front downforce share median: 0.3662
- max |drag_N − aero_drag_N|: 0.0000 N; max |down_N − (aero_front_N + aero_rear_N)|: 0.0010 N

## Extras

- assist_tc_active_rows: 0
- assist_esc_active_rows: 8344
- max_assist_tc_cut: 0.000
- max_assist_esc_yaw_Nm: 124.520
- aero_cop_m_median: 1.902

## Artifacts

- `force_residuals.svg` — standalone SVG
- `lateral_yaw_vs_speed.svg` — standalone SVG
- `longitudinal_vs_speed.svg` — standalone SVG
- `per_wheel_corner.svg` — standalone SVG
- `race60-force-report.json` — machine-readable report

## Warnings and data gaps

- 219 unknown column(s) ignored: loop_inner_ms, loop_clamped, loop_force_fwd_N, loop_force_right_N, loop_force_up_N, loop_torque_fwd_Nm, loop_torque_right_Nm, loop_torque_yaw_Nm ...
- Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.

