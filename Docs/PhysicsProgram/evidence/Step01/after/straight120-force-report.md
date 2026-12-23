# Force graph report — straight120

**Verdict: `TOUR FORCE GRAPH PASS`**

- Capture: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1\straight120\power.csv`
- Log: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step1\straight120\game.log`
- Rows: 9448 — schema columns: 203 — profile: active
- Physics mode flag: `active`; command-line flags: FPS=120.0, fixed_timestep=True, benchmark=True, compat=False
- Steering model: ackermann (inferred by longitudinal residual p50 (ackermann vs straight wheels))
- Mass: 2435.0 kg (game.log mass=2435.0); g=9.8 m/s²; Izz=5611.863 kg·m²; angular damping=0.68 s⁻¹
- Tool: ForceGraphReport.py v1.0 (Python stdlib only)

## Check summary

| Check | Status | Key metrics | Tolerance |
|---|---|---|---|
| Header schema, row integrity and time base | **PASS** | rows=9448, cols=203, misaligned=0, invalid=0, rate=120.00 Hz | misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s |
| Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel) | **PASS** | p99=0.0020 N, max=0.0020 N | max abs residual <= 0.5 N |
| sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces) | **PASS** | p50=11.4 N (0.09%W p95, 0.16%W p99), max=14633 N | p50<=1%W, p95<=3%W, p99<=8%W, frac(\|r\|>10%W)<=1% |
| sum(Fy_body) + aero_side_N == m * a_lat | **PASS** | p95=0.1 N (0.00%W), p99=0.3 N (0.00%W) | p95<=2%W, p99<=5%W |
| sum(load_N) == m*g + down_N + m*a_z | **PASS** | p50=0.03 N, p95=0.36 N, p99=22.70 N (0.10%W), max=1755 N | p50<=0.5%W, p99<=2%W, frac(\|r\|>10%W)<=0.5% |
| Peak total tire load vs m*g + downforce at the same instant | **PASS** | peak=27104 N vs m·g+down=27056 N (excess +48 N, +0.20%W) at t=62.158 s, 360.7 km/h | \|peak_load - (m*g + down_N)\| <= 5%W at peak instant |
| Static load sum at standstill vs m*g | **PASS** | median=23876.38 N vs m·g=23863.0 N (182 rows) | \|median - m*g\| <= 1%W |
| Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r | **PASS** | p50=0.0 N·m, p95=0.0 N·m, p99=0.1 N·m, max=0 N·m | p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm |
| Aero drag/downforce scale with v^2 | **PASS** | CdA=0.7200 m² (p05..p95 0.7200..0.7200); down coeff=0.5205 m²; front share=0.375; \|drag-aero_drag\|max=0.0000 N | CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N |
| Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N | **PASS** | max util=1.0000, saturated rows=3182, neg load/grip=0/0 | max utilization <= 1.01; grip_N/load_N >= 0 |
| Unit/sign checks (yaw rate, wheel speed, slips, controls, power) | **PASS** | yaw-rate p99=0.000 deg/s; wheel vx p99=0.005 m/s; max\|kappa\|=0.100; max\|slip\|=0.000; power max=0.0000 kW | yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; \|kappa\|,\|slip\|<=1.5; controls [0,1]; power identity <=0.05 kW |

## Statistical detail (absolute residuals)

| Residual | n | mean abs | p50 | p95 | p99 | max | units |
|---|---|---|---|---|---|---|---|
| Force identity drive-brake-rolling-ΣFx(wheel) | 9448 | 0.001 | 0.001 | 0.001 | 0.002 | 0.002 | N |
| Longitudinal balance (trapezoid) | 9447 | 16.470 | 11.358 | 21.956 | 37.889 | 14633.460 | N |
| Lateral balance (trapezoid) | 9447 | 0.021 | 0.000 | 0.053 | 0.258 | 0.292 | N |
| Vertical load balance (trapezoid, incl. m·az) | 9447 | 2.072 | 0.030 | 0.357 | 22.702 | 1754.893 | N |
| Yaw moment balance (trapezoid) | 9447 | 0.004 | 0.000 | 0.022 | 0.100 | 0.132 | N·m |
| Longitudinal balance (forward sample) | 9447 | 10.024 | 11.326 | 15.939 | 26.136 | 35.375 | N |
| Lateral balance (forward sample) | 9447 | 0.021 | 0.000 | 0.053 | 0.258 | 0.292 | N |
| Vertical balance (forward sample) | 9447 | 1.396 | 0.030 | 0.266 | 0.328 | 1660.133 | N |
| Yaw balance (forward sample) | 9447 | 0.004 | 0.000 | 0.023 | 0.102 | 0.119 | N·m |

Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the
interval-start force sample against the velocity change of that interval; the forward
column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous
throttle/brake/ABS cuts within one frame.

Worst residual sample per channel (trapezoid estimator):

| Residual | time (s) | value | speed (km/h) | throttle | brake |
|---|---|---|---|---|---|
| longitudinal | 71.99 | -14633.5 N | 301.8 | 0.00 | 0.00 |
| lateral | 13.28 | +0.3 N | 275.9 | 1.00 | 0.00 |
| vertical | 0.33 | +1754.9 N | 0.0 | 0.00 | 0.00 |
| yaw moment | 38.33 | +0.1 N*m | 361.8 | 1.00 | 0.00 |

Row 0 is the grid start-up frame where suspension loads ramp from zero; driving
events are the remaining peaks at abrupt pedal/ABS transitions.

## Force and load peaks

| Channel | min | max |
|---|---|---|
| drive_N | -4595.0 | 28996.3 |
| brake_N | 0.0 | 31237.1 |
| rolling_N | -0.2 | 352.4 |
| drag_N | 0.0 | 4455.1 |
| down_N | 0.0 | 3226.7 |
| sum_load_N | 20066.3 | 27104.0 |
| sum_fx_body_N | -31237.1 | 28680.9 |
| sum_fy_body_N | -0.1 | 0.1 |
| sum_mz_tire_Nm | -0.0 | 0.0 |
| solver_substeps_values | [1.0] | |

## Per-wheel summary

| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |
|---|---|---|---|---|---|---|---|
| FL | 9427.4 | -10975.8..5000.2 | -0.0..0.0 | 10975.8 | 1.0000 | 1.0000 | 797 |
| FR | 9427.4 | -10975.8..5000.2 | -0.0..0.0 | 10975.8 | 1.0000 | 1.0000 | 797 |
| RL | 9102.5 | -7231.2..10527.4 | -0.0..0.0 | 10645.7 | 1.0000 | 1.0000 | 794 |
| RR | 9102.5 | -7231.2..10527.4 | -0.0..0.0 | 10645.7 | 1.0000 | 1.0000 | 794 |

## Segments

### Accelerating — 1 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 2.00 | 61.99 | 59.99 | 0.0→361.8 | 361.8 | 28996 | 0 | 0.000 | 0.171 | 0.0 | 0.00 |

### Braking — 1 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 72.00 | 78.72 | 6.72 | 301.8→0.1 | 301.8 | 0 | 31237 | 0.000 | -1.270 | 0.0 | 0.00 |

### Cornering — 0 window(s)

No windows detected with the segment thresholds (throttle>0.5 / brake>0.05 / |a_lat|>3 m/s² or |yaw rate|>10 deg/s or |steer|>2.5°).

## Aero

- Fit samples (v > 15.0 m/s): 8895
- Effective CdA: median 0.7200 m² (p05 0.7200, p95 0.7200); expected 0.72 m²
- Downforce coefficient down_N/(0.5ρv²): median 0.5205 m² (p05 0.4703, p95 0.5216); baseline DownArea 0.48 m² (GT ride-height factor raises it up to ~1.09×)
- Front downforce share median: 0.3755
- max |drag_N − aero_drag_N|: 0.0000 N; max |down_N − (aero_front_N + aero_rear_N)|: 0.0010 N

## Extras

- assist_tc_active_rows: 0
- assist_esc_active_rows: 0
- max_assist_tc_cut: 0.000
- max_assist_esc_yaw_Nm: 0.000
- aero_cop_m_median: 1.874

## Artifacts

- `force_residuals.svg` — standalone SVG
- `lateral_yaw_vs_speed.svg` — standalone SVG
- `longitudinal_vs_speed.svg` — standalone SVG
- `per_wheel_corner.svg` — standalone SVG
- `straight120-force-report.json` — machine-readable report

## Warnings and data gaps

- 22 unknown column(s) ignored: loop_inner_ms, loop_clamped, loop_force_fwd_N, loop_force_right_N, loop_force_up_N, loop_torque_fwd_Nm, loop_torque_right_Nm, loop_torque_yaw_Nm ...
- Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.

