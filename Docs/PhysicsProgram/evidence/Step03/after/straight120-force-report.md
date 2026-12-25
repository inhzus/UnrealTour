# Force graph report — straight120

**Verdict: `TOUR FORCE GRAPH PASS`**

- Capture: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step3\straight120\power.csv`
- Log: `C:\Users\suun\orca\workspaces\UnrealTour\physics-overhaul\Saved\PhysicsProgram\step3\straight120\game.log`
- Rows: 9296 — schema columns: 400 — profile: active
- Physics mode flag: `active`; command-line flags: FPS=120.0, fixed_timestep=True, benchmark=True, compat=False
- Steering model: ackermann (inferred by longitudinal residual p50 (ackermann vs straight wheels))
- Mass: 2435.0 kg (game.log mass=2435.0); g=9.8 m/s²; Izz=5611.863 kg·m²; angular damping=0.68 s⁻¹
- Tool: ForceGraphReport.py v1.0 (Python stdlib only)

## Check summary

| Check | Status | Key metrics | Tolerance |
|---|---|---|---|
| Header schema, row integrity and time base | **PASS** | rows=9296, cols=400, misaligned=0, invalid=0, rate=120.00 Hz | misaligned=0, invalid=0, monotonic time, dt_s matches time diff <=1e-4 s |
| Longitudinal force identity: drive_N - brake_N - rolling_N == sum(Fx_wheel) | **PASS** | p99=0.0020 N, max=0.0020 N | max abs residual <= 0.5 N |
| sum(Fx_body) - drag_N == m * a_long (trapezoid interval forces) | **PASS** | p50=11.3 N (0.12%W p95, 0.54%W p99), max=10283 N | p50<=1%W, p95<=3%W, p99<=8%W, frac(\|r\|>10%W)<=1% |
| sum(Fy_body) + aero_side_N == m * a_lat | **PASS** | p95=0.1 N (0.00%W), p99=0.3 N (0.00%W) | p95<=2%W, p99<=5%W |
| sum(load_N) == m*g + down_N + m*a_z | **PASS** | p50=0.03 N, p95=0.73 N, p99=29.81 N (0.12%W), max=1755 N | p50<=0.5%W, p99<=2%W, frac(\|r\|>10%W)<=0.5% |
| Peak total tire load vs m*g + downforce at the same instant | **PASS** | peak=30056 N vs m·g+down=29122 N (excess +934 N, +3.91%W) at t=72.233 s, 288.4 km/h | \|peak_load - (m*g + down_N)\| <= 5%W at peak instant |
| Static load sum at standstill vs m*g | **PASS** | median=23876.38 N vs m·g=23863.0 N (182 rows) | \|median - m*g\| <= 1%W |
| Mz_tire + aero_yaw_Nm == Izz*alpha + Izz*angular_damping*r | **PASS** | p50=0.0 N·m, p95=0.0 N·m, p99=0.1 N·m, max=0 N·m | p50<=150 Nm, p95<=500 Nm, p99<=1500 Nm |
| Aero drag/downforce scale with v^2 | **PASS** | CdA=0.7200 m² (p05..p95 0.7200..0.8075); down coeff=0.5215 m²; front share=0.375; \|drag-aero_drag\|max=0.0000 N | CdA in [0.60,0.85]; down coeff in [0.40,0.56]; front share [0.25,0.55]; cross-checks <=1 N |
| Per-wheel friction-circle utilization hypot(Fx,Fy)/grip_N | **PASS** | max util=1.0000, saturated rows=2312, neg load/grip=0/0 | max utilization <= 1.01; grip_N/load_N >= 0 |
| Unit/sign checks (yaw rate, wheel speed, slips, controls, power) | **PASS** | yaw-rate p99=0.000 deg/s; wheel vx p99=0.005 m/s; max\|kappa\|=0.100; max\|slip\|=0.000; power max=0.0000 kW | yaw-rate p99<=2 deg/s; wheel speed p99<=1.5 m/s; \|kappa\|,\|slip\|<=1.5; controls [0,1]; power identity <=0.05 kW |

## Statistical detail (absolute residuals)

| Residual | n | mean abs | p50 | p95 | p99 | max | units |
|---|---|---|---|---|---|---|---|
| Force identity drive-brake-rolling-ΣFx(wheel) | 9296 | 0.001 | 0.001 | 0.001 | 0.002 | 0.002 | N |
| Longitudinal balance (trapezoid) | 9295 | 19.890 | 11.309 | 29.130 | 129.267 | 10283.145 | N |
| Lateral balance (trapezoid) | 9295 | 0.023 | 0.000 | 0.056 | 0.255 | 0.292 | N |
| Vertical load balance (trapezoid, incl. m·az) | 9295 | 2.288 | 0.030 | 0.726 | 29.807 | 1754.893 | N |
| Yaw moment balance (trapezoid) | 9295 | 0.006 | 0.000 | 0.034 | 0.113 | 0.130 | N·m |
| Longitudinal balance (forward sample) | 9295 | 11.929 | 11.308 | 16.593 | 89.239 | 129.806 | N |
| Lateral balance (forward sample) | 9295 | 0.024 | 0.000 | 0.060 | 0.256 | 0.292 | N |
| Vertical balance (forward sample) | 9295 | 1.438 | 0.029 | 0.293 | 1.222 | 1660.133 | N |
| Yaw balance (forward sample) | 9295 | 0.006 | 0.000 | 0.039 | 0.113 | 0.120 | N·m |

Trapezoid residuals average force rows *i* and *i+1* because `power.csv` logs the
interval-start force sample against the velocity change of that interval; the forward
column is the unsmoothed row-*i* comparison. Spikes coincide with instantaneous
throttle/brake/ABS cuts within one frame.

Worst residual sample per channel (trapezoid estimator):

| Residual | time (s) | value | speed (km/h) | throttle | brake |
|---|---|---|---|---|---|
| longitudinal | 1.99 | +10283.1 N | 0.0 | 0.00 | 0.00 |
| lateral | 71.41 | -0.3 N | 304.8 | 0.00 | 0.00 |
| vertical | 0.33 | +1754.9 N | 0.0 | 0.00 | 0.00 |
| yaw moment | 38.17 | +0.1 N*m | 361.8 | 1.00 | 0.00 |

Row 0 is the grid start-up frame where suspension loads ramp from zero; driving
events are the remaining peaks at abrupt pedal/ABS transitions.

## Force and load peaks

| Channel | min | max |
|---|---|---|
| drive_N | -6389.4 | 29558.4 |
| brake_N | 0.0 | 42189.1 |
| rolling_N | -0.2 | 390.6 |
| drag_N | 0.0 | 4455.1 |
| down_N | 0.0 | 5311.1 |
| sum_load_N | 20066.3 | 30056.5 |
| sum_fx_body_N | -42189.1 | 29242.9 |
| sum_fy_body_N | -0.1 | 0.1 |
| sum_mz_tire_Nm | -0.1 | 0.1 |
| solver_substeps_values | [1.0] | |

## Per-wheel summary

| Wheel | max load (N) | Fx min..max (N) | Fy min..max (N) | max grip (N) | max util | p99 util | saturated rows |
|---|---|---|---|---|---|---|---|
| FL | 11280.1 | -15552.2..3491.3 | -0.0..0.0 | 15552.2 | 1.0000 | 1.0000 | 578 |
| FR | 11280.1 | -15552.2..3491.3 | -0.0..0.0 | 15552.2 | 1.0000 | 1.0000 | 578 |
| RL | 9161.2 | -8259.9..11141.6 | -0.0..0.0 | 12885.0 | 1.0000 | 1.0000 | 578 |
| RR | 9161.2 | -8259.9..11141.6 | -0.0..0.0 | 12885.0 | 1.0000 | 1.0000 | 578 |

## Segments

### Accelerating — 1 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 2.00 | 61.99 | 59.99 | 0.0→361.8 | 361.8 | 29558 | 0 | 0.000 | 0.171 | 0.0 | 0.00 |

### Braking — 1 window(s)

| # | start (s) | end (s) | dur (s) | speed start→end (km/h) | peak (km/h) | peak drive (N) | peak brake (N) | max \|a_lat\| (g) | mean a_long (g) | max \|yaw rate\| (deg/s) | max \|steer\| (deg) |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 1 | 72.00 | 77.46 | 5.46 | 301.8→0.1 | 301.8 | 0 | 42189 | 0.000 | -1.565 | 0.0 | 0.00 |

### Cornering — 0 window(s)

No windows detected with the segment thresholds (throttle>0.5 / brake>0.05 / |a_lat|>3 m/s² or |yaw rate|>10 deg/s or |steer|>2.5°).

## Aero

- Fit samples (v > 15.0 m/s): 8771
- Effective CdA: median 0.7200 m² (p05 0.7200, p95 0.8075); expected 0.72 m²
- Downforce coefficient down_N/(0.5ρv²): median 0.5215 m² (p05 0.5036, p95 1.3105); baseline DownArea 0.48 m² (GT ride-height factor raises it up to ~1.09×)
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

- 219 unknown column(s) ignored: loop_inner_ms, loop_clamped, loop_force_fwd_N, loop_force_right_N, loop_force_up_N, loop_torque_fwd_Nm, loop_torque_right_Nm, loop_torque_yaw_Nm ...
- Per-wheel align_torque_Nm is logged but is telemetry/FFB only (not applied to chassis yaw); yaw balance matches chassis motion without it.

