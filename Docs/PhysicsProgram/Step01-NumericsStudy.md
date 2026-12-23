# Step 1 — Physics-loop numerical study (Workstream W2)

Branch: `orca/loop-numerics` (based on `3b23c2a`). This workstream is a quantitative numerical study only; **no C++ source was edited**. Deliverables are `Tools/PhysicsLoopNumerics.py` (standard-library Python 3, headless), `Docs/PhysicsProgram/Step01-NumericsResults.json` (raw measured numbers, 206 KB) and this document.

## 1. Executive summary

- The production loop's inner step of `1/960 s` with semi-implicit Euler is **stable** with comfortable margins on the current sprung-only model, and it is **accurate enough for a 100–0 stopping proxy (0.35% error)** but **not for narrow-kerb peak accelerations**: a 5 cm, 0.30 m kerb at 30 m/s (10 ms) produces **5.19% peak-acceleration error at 1/960 s** and 2.41% at 1/1920 s with semi-implicit Euler. Explicit RK4 at 1/960 s gives 0.012% on the same kerb.
- With a future 45 kg unsprung mass and a 220 kN/m tire, the governing wheel-hop mode is 13.37 Hz and the semi-implicit Euler stability limit falls to **h_crit = 7.395 ms (135 Hz), only 7.10× below the 1/960 s step**. Running the outer frame directly at 30/60/120 Hz without substeps is **unstable** for the quarter-car; 1/240 Hz is marginally stable (1.77× margin). Substeps are mandatory.
- **Force application mismatch is the dominant outer-frame error**: applying the inner-substep averaged force once per outer frame gives **-71.5% peak acceleration error at 30 Hz** on the kerb model (quarter-car) and **-99.5% heave-acceleration error** on the coupled 3-DOF body at 30 Hz (-38.6% at 240 Hz); braking proxy distance error is -1.38% at 30 Hz. Yaw rate is far less sensitive (peak yaw error < 0.001%, 90% rise-time shift -9.23 ms at 30 Hz) because yaw is a slow mode. **Recommendation: integrate the body per inner substep, not with an outer-frame averaged force.**
- **Contact tunneling**: at 300 km/h (83.33 m/s) a single center ray at 1/960 s advances 8.68 cm per substep; it has a **42.4% miss probability for a 5 cm kerb** and 13.6% for a 7.5 cm kerb. At 30 Hz outer frames it misses 98.2% of 5 cm kerbs. The static contact-patch chord is ~0.27 m, so a footprint **segment sweep per substep** overlaps continuously at ≥480 Hz and detects any kerb width; a center ray needs ≥1,667 Hz for a guaranteed 5 cm hit.
- **Multi-rate**: contact/suspension/tire and wheel spin need the inner rate (960 Hz); a simple bang-bang ABS controller at 120 Hz gives **22.4% stopping-distance error**, at 60 Hz 63.5%, and at 240 Hz 4.60%. Explicit tire relaxation is unstable at 30–120 Hz (longitudinal, 100 km/h; critical 173.6 Hz) unless the exact exponential law is used; exact-exponential relaxation still needs ~480 Hz for <0.5% stopping error. Drivetrain torque updates are low-frequency and can run at 60–120 Hz.
- **Determinism**: same-machine repeated runs are bit-identical (digest `0x3894e46d672d1d5c`). With per-substep body integration the 30/60/120/240 Hz outer groupings map exactly to a common 1/960 s grid (verified bit-identical). Non-divisor frame times (57/75/144 Hz) make `PlanSubsteps` ceil produce different inner steps (969/975/1008 Hz) and trajectories diverge. Cross-machine bit-identical Chaos replay is not guaranteed and must be tested/engineered.

The full machine-readable results are in `Step01-NumericsResults.json`; the script prints `TOUR NUM ...` rows plus a final `TOUR LOOP NUMERICS` summary block.

## 2. Environment, command and runtime

- Python: **UE bundled Python 3.13.17** at `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe`. System `python` is not usable on this machine (WindowsApps stub exits 9009); numpy is not installed, so the script uses **standard library only** (`math`, `json`, `struct`, `time`, `argparse`, `pathlib`).
- Exact command used to generate the committed JSON:

```powershell
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe' `
  Tools\PhysicsLoopNumerics.py --json-out Docs\PhysicsProgram\Step01-NumericsResults.json
```

- Runtime: **4.33 s** (well under the 2-minute limit), deterministic, no network/background processes.
- Optional flags: `--json-out <path>`, `--only exp1,exp2,...`.

## 3. Parameters and assumptions (SI)

All constants mirror the current production defaults; assumptions that are not in production are marked _assumed_.

| Quantity | Value | Source / note |
|---|---:|---|
| Total mass | 2,435 kg | `TourUltra::FSpec::Mass` |
| Mass ratio | 1.8731 | `Mass / 1300` |
| Wheelbase / CG arms | 3.0 m; front 1.55 m, rear 1.45 m | `SU7Layout` (`Front=155 cm`, `Rear=145 cm`) |
| Track / half-track | 1.70 m / 0.85 m | `SU7Layout.HalfTrack=85 cm` |
| Static corner loads | front 5,772.8 N, rear 6,170.9 N | `Mass*g*arm/wheelbase/2` (front share 48.3%) |
| Corner sprung mass (average) | 608.75 kg | `2435/4`, matches task ~609 kg |
| Wheel rate base / effective | 51,000 N/m at 1300 kg → **95,526.9 N/m** at contact | `TourVehicle::WheelRateBase * Mass/1300`; sprung frequency **1.9937 Hz**, damping ratio **0.6141** with average damper |
| Dampers (low speed) | 4,400 Ns/m bump, 5,600 Ns/m rebound, knee 0.18 m/s, high-speed 0.75/0.50 | `TourVehicle::Damper*`; linearized average = 9,365.4 Ns/m scaled |
| Anti-roll bars | 14,000 / 11,000 N/m base → 26,223 / 20,604 N/m scaled | `TourVehicle::AntiRoll*` |
| Bump stop | starts 0.085 m; 2.8e6 N/m² × over² × ratio | `TourVehicle::BumpStop*`; travel limit 0.12 m |
| Tire vertical stiffness / damping | **220,000 N/m** (range 200–250 kN/m), damping 1,000 Ns/m _assumed_ | wheel-hop model; unsprung mass **45 kg** _assumed_ |
| Tire radius / wheel inertia | 0.35 m / 1.2 kg m² | `FSpec::Radius`; `TourTire` StepWheel default |
| Box inertia (Ixx, Iyy, Izz) | 867.81, 4,920.68, 5,615.50 kg m² | `TourPhysicsCore.h` FReplayOptions box (4.88×1.96×0.66 m) |
| Brake torque caps | 4,500 / 2,500 Nm per front/rear wheel | `TourBrakes::FBrakeSpec` compatibility defaults |
| Aero drag / downforce area / rolling | CdA 0.72, DownArea 0.48 m², Crr 0.013 | `UltraDrive::FSpec`, `TourAero` production scalar map |
| Tire friction / slip law | dry µ 1.22, load sensitivity 0.08/6000 N clamp [0.72,1.10], peak κ 0.10, peak α 0.125 rad, slide 0.82, width 0.8 | `TourTire` / `UltraDrive` compatibility defaults |
| Relaxation lengths | longitudinal 0.08 m, lateral 0.40 m; speed floor 3.0 m/s; slip denominator floor 1.5 m/s | `TourTire::FParams` |
| CG height | 0.52 m _assumed_ | braking load-transfer proxy |

Model limitations are listed in section 10; all models are reduced-order analytical/numeric proxies, not full UnrealTour C++ replays.

## 4. Models and equations

### 4.1 1-DOF sprung corner and forcing

`m_s = 608.75 kg`, `k = 95,526.9 N/m`, `c = 9,365.4 Ns/m` (mass-scaled average of bump/rebound low-speed dampers). Free vibration 10 s (undamped for energy test) and a 2 kN smooth step (20 ms raised-cosine rise) for overshoot/settling/damping metrics. Reference: RK4 at `h = 1/7680 s`.

Equations: `m_s x'' + c x' + k x = F_step(t)`. Analytical natural frequency 12.5269 rad/s (1.9937 Hz), ζ = 0.6141, damped frequency 1.5736 Hz, step overshoot 8.679% (reference sampled 8.666%).

### 4.2 2-DOF quarter-car

Sprung 608.75 kg + unsprung 45 kg, suspension `k_s = 95,526.9 N/m`, `c_s = 9,365.4 Ns/m` linearized (production nonlinear variant uses the digressive asymmetric damper and progressive bump stop from `TourVehicle.h`), tire `k_t = 220,000 N/m`, `c_t = 1,000 Ns/m`:

```
m_s s'' = k_s (u - s) + c_s (u' - s') + nonlinear(u - s, u' - s')
m_u u'' = -[suspension force] + k_t (g - u) + c_t (g' - u')
```

Steady travel `travel0 = 0.0625 m`, static tire deflection 0.0271 m. Two scenarios: (a) 4 cm step bump with 20 ms rise for the integrator table; (b) 5 cm, 0.30 m raised-cosine kerb at 30 m/s (10 ms pulse) for the rate/bump-peak table. Peak accelerations/travels use parabolic sub-step interpolation.

Undamped coupled eigenfrequencies at 220 kN/m: body mode 10.424 rad/s (1.6591 Hz), wheel-hop mode 84.024 rad/s (**13.3728 Hz**, 71.8 samples/period at 1/960 s). At 200/250 kN/m the wheel-hop mode is 12.948/13.986 Hz.

### 4.3 Coupled 3-DOF heave/pitch/roll rigid body

Generalized coordinates `q = [z, θ, φ]`, corner vertical displacement `z_i = z + x_i θ + y_i φ` at `x = ±1.55/1.45 m`, `y = ±0.85 m`. Corner force on body `f_i = k(g_i - a_i·q) + c(ġ_i - a_i·q̇)` (linear) with `a_i = [1, x_i, y_i]`; ARB adds `K_arb b b^T` with `b = a_L - a_R` per axle. Matrices:

`K = Σ k a_i a_i^T + Σ K_arb b b^T`, `C = Σ c a_i a_i^T`, `M = diag(2435, 4920.68, 867.81)`

A 3 cm step on the front-left corner (30 ms rise) excites heave, pitch and roll; 13.5 kg-scale ARB roll stiffness is included. Undamped energy over 10 s uses initial `q = [0.03, 0.01, 0.01]` and zero velocities.

### 4.4 Integrators compared

1. **Semi-implicit Euler (SIE)** — production `FBody.Advance`: `v_{n+1} = v_n + h a(q_n, v_n,t_n)`, `q_{n+1} = q_n + h v_{n+1}` (first order, symplectic for conservative systems).
2. **Explicit RK4** — standard four-stage first-order RK4 on `[q, v]` (fourth order; one force evaluation per stage, 4 per step).
3. **Velocity Verlet (damped split)** — Strang splitting: exact half-step of the homogeneous damping matrix `exp(-M⁻¹C h/2)` (computed by scaling/squaring Taylor matrix exponential), conservative velocity Verlet on positions/external forcing, second exact damping half-step. Second order, time-reversible, handles velocity-dependent damping correctly (no ad-hoc damping approximation).
4. **Implicit midpoint / trapezoidal** — `(I - hA/2) y_{n+1} = (I + hA/2)y_n + h b(t + h/2)` using precomputed matrix inverse; A-stable, second order, no numerical damping on oscillatory modes. For linear models; it is the implicit/trapezoidal alternative requested.

Energy drift over 10 s on undamped models, damped step/free metrics (overshoot, settling, effective damping ratio/frequency via parabolic peak interpolation), and peak response vs RK4 at `1/7680 s` are reported in JSON.

### 4.5 Braking proxy

4 wheels in two symmetric axles. States: vehicle speed `v`, distance `x`, per-axle wheel spin `ω`, relaxed longitudinal slip, ABS flags, previous acceleration. Per wheel:

- `κ = (ω R - v) / max(v, 1.5)`, clamped ±2; exact-exponential longitudinal relaxation `τ = 0.08 / max(v, 3.0)` (or explicit Euler for the stability test).
- Tire force `F_x = Grip(N) · SlipShape(|κ_relax|/0.10) · sign(κ_relax)`, `Grip = N·µ·clamp(1 − 0.08(N/6000 − 1), 0.72, 1.10)`, using the exact `TourTire::SlipShape` (`1 − (1 − r)³` for r ≤ 1; `0.82 + 0.18/(1 + ((r−1)/0.8)²)` for r > 1).
- Load transfer `N_f = Mg·(1.45/3) − M a_x·0.52/3 + 0.4·downforce`, `N_r = Mg + downforce − N_f`; `downforce = ½·1.225·0.48·v²`, drag `½·1.225·0.72·v²`, rolling `0.013·(Mg+downforce)`.
- Wheel spin: `I_w ω̇ = −F_x R − T_b·sign(ω)` (backward-Euler tire-slope damping exactly as `TourTire::StepWheel`: `Damp = max(0.25, 1 + (h/I_w)R²(K_long/denom))`, `K_long = 30·Grip`), lock clamp at zero.
- ABS: per-axle hysteresis on raw measured slip, release above 0.15, reapply below 0.075, window target 0.105, held brake on below 2.5 m/s; brake caps 4,500/2,500 Nm per wheel; ABS update rate is a separate parameter.
- Stop criterion: `v ≤ 0.5 m/s`, then residual `v²/(2|a_x|)` added. Reference: `h = 1/7680 s` with ABS at 960 Hz, exact relaxation at 7680 Hz → **32.2069 m**, 2.3598 s (calibrated 100–0 envelope 32.17 m).

### 4.6 Yaw proxy

2-DOF bicycle: `M(vẏ + vx r) = F_yf cosδ + F_yr`, `Izz ṙ = a F_yf cosδ − b F_yr`, `α_f = atan((vy + a r)/vx) − δ`, `α_r = atan((vy − b r)/vx)`, lateral axle force `−Grip_axle·SlipShape(|α|/0.125)·sign(α)`, lateral relaxation length 0.40 m → τ = 0.0144 s at 27.78 m/s, exact exponential. Steering: 2.0° smooth step (20 ms rise) at 100 km/h; 3 s run. Metrics: peak/final yaw rate, 90% rise time, peak sideslip.

### 4.7 Rotation and determinism models

- Production angular damping `W *= 1 − 0.68 h` compared with exact `exp(−0.68 h)`.
- First-order normalized quaternion update `R = normalize(quat(½W h, 1) ⊗ R)` against the exact Rodrigues rotation for constant world `ω = (1.5, 0.5, 2.0) rad/s` over 10 s.
- Torque-free asymmetric box stress case: production `FBody.Advance` (no gyroscopic term, world `W` constant with zero torque) vs RK4 integration of Euler's equations `I ω̇_b + ω_b × (I ω_b) = 0` with `q̇ = ½ q ⊗ (0, ω_b)` at `1/7680 s`; initial body-frame `ω_b = (0.8, 1.5, 0.3) rad/s`, 5 s.
- Determinism: FNV-1a 64-bit over canonicalized IEEE-754 doubles (same style as `TourPhysics::HashDoubles`), repeated runs, same inner `h` with different outer groupings (canonical vs outer clock), non-divisor frame rates, and 32-term force summation order.

## 5. Experiment 1 — integrator comparison

### 5.1 Headline integrator table at `h = 1/960 s`

Quarter-car linear step bump (4 cm/20 ms), coupled 3-DOF front-left step (3 cm/30 ms), 1-DOF 2 kN step. Errors vs RK4 at `1/7680 s`.

| Model (1/960 s) | Scheme | Peak acceleration error | Other measured errors |
|---|---|---:|---|
| 1-DOF sprung | SIE | +0.697% | overshoot 8.530% vs 8.666%, settle -1.95 ms, ζ_eff 0.6165 vs 0.6141, damped freq error +0.159% |
| 1-DOF sprung | RK4 | -0.0003% | overshoot 8.666%, settle -0.91 ms, ζ_eff 0.61406 |
| 1-DOF sprung | Verlet | +0.0034% | ζ_eff 0.61405, freq error +0.0028% |
| 1-DOF sprung | Implicit midpoint | +0.0015% | ζ_eff 0.61405 |
| Quarter-car linear | SIE | +1.986% | peak travel -0.450%, overshoot 51.234% vs 51.012%, settle -2.21 ms |
| Quarter-car linear | RK4 | +0.0002% | peak travel +0.0006% |
| Quarter-car linear | Verlet | -0.356% | peak travel +0.279% |
| Quarter-car linear | Implicit midpoint | +0.147% | peak travel +0.0046% |
| Quarter-car production nonlinear | SIE | +1.159% | peak force = peak acceleration error (same force/M ratio) |
| Quarter-car production nonlinear | RK4 | -0.0031% | |
| Coupled 3-DOF heave/pitch/roll | SIE | +0.736% | pitch -0.107%, roll -0.184%, settle -1.43 ms |
| Coupled 3-DOF | RK4 | -0.00003% | pitch +0.0030%, roll +0.0033% |
| Coupled 3-DOF | Verlet | +0.0185% | pitch -0.0120%, roll -0.0069% |
| Coupled 3-DOF | Implicit midpoint | -0.0055% | pitch +0.0123%, roll +0.0134% |

Convergence over `h = 1/240, 1/480, 1/960, 1/1920` (quarter-car linear peak acceleration): SIE 8.935%, 4.276%, 1.986%, 0.957% (clean first order); RK4 -0.181%, -0.032%, +0.0002%, -0.0003%; Verlet -6.165%, -1.447%, -0.356%, -0.0898%; Implicit midpoint +2.040%, +0.592%, +0.147%, +0.0363%. On the coupled 3-DOF model SIE gives 3.160%, 1.520%, 0.736%, 0.362% peak-heave error; RK4 is ≤0.08% even at 1/240. Production nonlinear quarter-car SIE 5.947%, 2.508%, 1.159%, 0.552%; RK4 -0.681%, +0.019%, -0.003%, +0.0002%.

### 5.2 Damped 1-DOF table at all requested rates

| h | Scheme | Peak accel error | Overshoot | Settle error | ζ_eff | Damped freq error |
|---:|---|---:|---:|---:|---:|---:|
| 1/240 | SIE | +1.022% | 8.117% | -7.16 ms | 0.62419 | +0.645% |
| 1/240 | RK4 | -1.809% | 8.666% | -3.00 ms | 0.61406 | -0.001% |
| 1/240 | Verlet | -1.730% | 8.678% | -3.00 ms | 0.61389 | +0.044% |
| 1/240 | ImplicitMid | -1.792% | 8.675% | -3.00 ms | 0.61389 | +0.011% |
| 1/480 | SIE | +1.421% | 8.393% | -5.08 ms | 0.61905 | +0.319% |
| 1/480 | RK4 | +0.012% | 8.666% | -0.91 ms | 0.61406 | +0.0002% |
| 1/480 | Verlet | +0.027% | 8.669% | -0.91 ms | 0.61402 | +0.012% |
| 1/480 | ImplicitMid | +0.019% | 8.668% | -0.91 ms | 0.61402 | +0.003% |
| 1/960 | SIE | +0.697% | 8.530% | -1.95 ms | 0.61654 | +0.159% |
| 1/960 | RK4 | -0.0003% | 8.666% | -0.91 ms | 0.61406 | 0.000% |
| 1/960 | Verlet | +0.0034% | 8.667% | -0.91 ms | 0.61405 | +0.003% |
| 1/960 | ImplicitMid | +0.0015% | 8.667% | -0.91 ms | 0.61405 | +0.001% |
| 1/1920 | SIE | +0.346% | 8.598% | -0.91 ms | 0.61530 | +0.079% |
| 1/1920 | RK4 | -0.0001% | 8.666% | -0.39 ms | 0.61406 | 0.000% |
| 1/1920 | Verlet | +0.0009% | 8.667% | -0.39 ms | 0.61406 | +0.001% |
| 1/1920 | ImplicitMid | +0.0004% | 8.666% | -0.39 ms | 0.61406 | 0.000% |

SIE slightly increases effective damping at coarse `h` (ζ_eff 0.6242 at 1/240, 0.6165 at 1/960, 0.6153 at 1/1920): +1.6% damping at 1/240, +0.40% at 1/960, +0.20% at 1/1920 for this model. The other three schemes match ζ to <0.03% at 1/240. The 1-DOF peak acceleration error is dominated by sampling the 20 ms forcing ramp at coarse rates (hence RK4 shows -1.8% at 1/240); substep/interpolated metrics are used for the quarter-car and coupled models.

### 5.3 Energy drift over 10 s (undamped, max excursion / end drift)

| Model | h | SIE | RK4 | Verlet | Implicit midpoint |
|---|---:|---:|---:|---:|---:|
| 1-DOF | 1/240 | 2.6797% / 1.8194% | 6.74e-5% / 6.74e-5% | 0.0681% / 0.00940% | 3.1e-11% / 3.1e-11% |
| 1-DOF | 1/960 | 0.6567% / 0.4637% | 6.58e-8% / 6.58e-8% | 0.00426% / 0.000627% | 6.9e-11% / 6.9e-11% |
| 1-DOF | 1/1920 | 0.3273% / 0.2318% | 2.06e-9% / 2.06e-9% | 0.00106% / 0.000157% | 2.5e-11% / 2.5e-11% |
| Quarter-car | 1/960 | 1.8022% / 0.1271% | 0.00187% / 0.00187% | 0.0618% / 0.0594% | 4.2e-11% / 4.2e-11% |
| Coupled 3-DOF | 1/960 | 0.7092% / 0.0862% | 2.26e-7% / 2.26e-7% | 0.00512% / 0.00346% | 3.9e-11% / 3.9e-11% |

SIE's energy error is a **bounded oscillation proportional to h**, not secular growth; it reaches 2.68% max excursion on the 1-DOF at 1/240 but 0.66% at 1/960 and has no monotonic drift (end drift 0.46% at 1/960, 0.23% at 1/1920). Verlet is ~100× lower (symplectic), RK4 decays extremely slowly over 10 s (O(h⁴)), implicit midpoint preserves energy to machine precision on linear oscillators. On the quarter-car with 220 kN/m tire, SIE energy excursion is 8.15% at 1/240, 1.80% at 1/960 and 0.886% at 1/1920.

### 5.4 Stability limits and CFL/eigenfrequency margins at 1/960 s

| Model | Mode / frequency | SIE h_crit | SIE margin at 1/960 | RK4 h_crit | Verlet h_crit | ImplicitMid |
|---|---|---:|---:|---:|---:|---|
| 1-DOF sprung | 1.9937 Hz | 0.0893 s | **85.7×** | 0.2104 s | 0.1597 s | unconditional |
| Quarter-car 2-DOF | body 1.659 Hz / wheel-hop 13.373 Hz | **0.007395 s** | **7.10×** | 0.01313 s (12.6×) | 0.02375 s (22.8×) | unconditional |
| Quarter-car, k_t=200 kN/m | wheel-hop 12.948 Hz | 0.007395 s | 7.10× | — | — | — |
| Quarter-car, k_t=250 kN/m | wheel-hop 13.986 Hz | 0.007334 s | 7.04× | — | — | — |
| Coupled 3-DOF | heave/pitch/roll, 1.66 Hz body + roll | 0.04719 s | **45.3×** | 0.1241 s (119×) | 0.09187 s (88.2×) | unconditional |

- Sprung-mode CFL at 1/960 s: 481.5 samples per 1.9937 Hz period; `h ω_n = 0.0130`. Wheel-hop at 1/960 s: **71.8 samples per 13.373 Hz period**, `h ω = 0.0875`; undamped `2/ω` limit = 0.02380 s (22.85× margin). The **damped SIE limit is lower (0.007395 s, 7.10×)** because the production suspension damper (9.37 kN s/m) is very stiff relative to a 45 kg unsprung mass: the wheel-hop relative mode is strongly overdamped (ζ > 1), and SIE's stability condition with damping `h²k/m + 2hc/m < 4` is tighter than the undamped 2/ω limit.
- SIE analytic 1-DOF critical step `2(√(1+ζ²) − ζ)/ω_n = 0.08932 s` matches the bisection 0.08930 s.
- **Outer frame without substeps** on the quarter-car: SIE is unstable at 30/60/120 Hz and stable only at 240 Hz (h = 4.17 ms < 7.395 ms; 1.77× margin) with 8.94% peak acceleration error. RK4 is unstable at 30/60 Hz, stable at 120/240 Hz (h_crit 13.13 ms). This is the direct justification for the 1/960 s substep policy when the unsprung/wheel-hop mode is added.
- Current production has no unsprung mass integrated, so the relevant current-mode stability is the 45–86× margin of the sprung/body modes; the 7.1× wheel-hop margin is the design margin for the planned Stage 4 unsprung/wheel dynamics.

## 6. Experiment 2 — substep rate and multi-rate comparison

### 6.1 Narrow-kerb bump peak (5 cm, 0.30 m at 30 m/s = 10 ms; production nonlinear 2-DOF quarter-car)

| Inner h | SIE peak accel error | RK4 peak accel error | SIE peak travel error | RK4 peak travel error |
|---:|---:|---:|---:|---:|
| 1/240 | +34.08% | -3.23% | -0.273% | +0.043% |
| 1/480 | +13.32% | -1.69% | -0.137% | -0.003% |
| 1/960 | **+5.19%** | **+0.012%** | -0.047% | +0.0005% |
| 1/1920 | +2.41% | -0.004% | -0.023% | -0.0005% |
| 1/3840 | +1.17% | +0.0002% | -0.011% | +0.0001% |
| 1/7680 | +0.57% | 0.000% | -0.006% | 0.000% |

- The SIE error is first order in h and is driven by the sharp 10 ms pulse: **to keep peak acceleration error < 1% requires ~1/7680 s with SIE** (measured 0.574% at 1/7680, 1.17% at 1/3840), whereas **RK4 crosses < 1% at 1/960 s** (0.0118%) and is already 1.69% at 1/480 s. SIE peak suspension **travel** errors stay below 0.5% at 1/960 in this scenario (peak travel 7.34 cm, near the bump-stop start) even though acceleration/force peaks are much more sensitive.
- A 1/960 s substep inner integration is accurate for body motion but not for the force spike of a narrow kerb at 30 m/s if SIE is kept. Options: raise inner rate for contact/suspension, or upgrade the suspension/contact integrator (RK4 or implicit midpoint already <0.15% at 1/960 on the smooth step and ~0.01% RK4 on the 10 ms kerb). A longer real kerb (e.g., 0.5–1 m, or lower speed) is correspondingly less demanding; see limitations.

### 6.2 Braking proxy (100–0 km/h)

Reference (h = 1/7680, ABS 960 Hz, relaxation 7680 Hz): **32.2069 m**, 2.3598 s, 534 ABS release events, peak decel 12.195 m/s².

| Scheme | Stopping distance | Error vs 1/7680 ref |
|---|---:|---:|
| Monolithic 1/240 (all subsystems 240 Hz) | 40.290 m | +25.10% |
| Monolithic 1/480 | 33.969 m | +5.47% |
| Monolithic 1/960 | **32.318 m** | **+0.346%** |
| Monolithic 1/1920 | 32.170 m | -0.115% |
| Integration sweep 1/240..1/1920, ABS fixed 960 Hz | 40.290 / 33.969 / 32.318 / 32.192 m | +25.10 / +5.47 / +0.346 / -0.046% |

ABS/brake controller rate sweep (contact/wheel/relax dynamics at 960 Hz):

| ABS rate | 30 Hz | 60 Hz | 120 Hz | 240 Hz | 480 Hz | 960 Hz |
|---|---:|---:|---:|---:|---:|---:|
| Stop distance | 50.658 m | 52.648 m | 39.421 m | 33.689 m | 32.519 m | 32.318 m |
| Error vs 1/7680 ref | +57.29% | +63.47% | +22.40% | +4.60% | +0.97% | +0.35% |
| Mean / max abs slip | 0.415 / 2.0 | 0.253 / 2.0 | 0.186 / 1.60 | 0.161 / 1.10 | 0.151 / 1.0 | 0.154 / 1.0 |
| ABS releases | 106 | 169 | 212 | 217 | 288 | 342 |

The hysteresis bang-bang ABS controller is very sensitive to update rate (60 Hz is worse than 30 Hz due to phase interaction with the ~11 Hz wheel/slip dynamics); below ~480 Hz it cannot hold the 0.075–0.15 slip window tightly. Production ABS uses tire-capacity feed-forward plus feedback, which should be more robust, but the cost of running ABS at the inner rate is small compared with contact/tire, so keep ABS/brake at the inner rate.

Tire relaxation update rate sweep (contact/wheel/ABS at 960 Hz, exact exponential relaxation):

| Relax rate | 30 Hz | 60 Hz | 120 Hz | 240 Hz | 480 Hz | 960 Hz |
|---|---:|---:|---:|---:|---:|---:|
| Stop distance | 34.135 m | 33.341 m | 32.743 m | 32.491 m | 32.342 m | 32.318 m |
| Error vs 1/7680 ref | +5.99% | +3.52% | +1.66% | +0.88% | +0.42% | +0.35% |

(The 960 Hz row still has the +0.346% dynamics-discretization error; updates at 480 Hz are within 0.42%, i.e. <0.1% beyond the 960 Hz baseline.) Exact-exponential relaxation is unconditionally stable at any rate, but a zero-order-held relaxed slip at 30–240 Hz lags the wheel-slip transient and lengthens the stop; keep relaxation at the inner rate (or at least ≥480 Hz). Explicit Euler relaxation has a hard stability limit `h λ < 2`, `λ = max(v, 3)/L`:

| Relaxation / speed | λ | τ | Explicit-Euler h_crit | f_crit | Margin at 1/960 | Explicit-Euler unstable at |
|---|---:|---:|---:|---:|---:|---|
| Longitudinal, 100 km/h | 347.2 s⁻¹ | 2.88 ms | 5.76 ms | 173.6 Hz | 5.53× | 30, 60, 120 Hz |
| Longitudinal, 300 km/h | 1,041.7 s⁻¹ | 0.96 ms | 1.92 ms | 520.8 Hz | 1.84× | 30–480 Hz |
| Longitudinal, 3 m/s floor | 37.5 s⁻¹ | 26.7 ms | 53.3 ms | 18.75 Hz | 51.2× | none of 30–1920 Hz |
| Lateral, 100 km/h | 69.44 s⁻¹ | 14.4 ms | 28.8 ms | 34.72 Hz | 27.6× | 30 Hz |
| Lateral, 300 km/h | 208.3 s⁻¹ | 4.80 ms | 9.60 ms | 104.2 Hz | 9.22× | 30, 60 Hz |
| Lateral, 3 m/s floor | 7.5 s⁻¹ | 133 ms | 267 ms | 3.75 Hz | 256× | none |

A linear slip ramp (0→0.10 over 0.04 s, ZOH exact exponential) gives lateral relaxed-slip errors of -1.95% at 30 Hz, -0.531% at 60 Hz, -0.185% at 120 Hz, -0.086% at 240 Hz, -0.040% at 480 Hz, -0.0196% at 960 Hz (longitudinal is <0.001% because τ=2.9 ms at 100 km/h is much faster than the 40 ms ramp). The lateral yaw step-steer proxy is insensitive in peak yaw rate (<0.001% error) but rise time shifts by -3.07 ms at 30 Hz relaxation update vs 960 Hz (-0.68 ms at 120 Hz). Production's exact exponential evaluated inside each inner substep is the right choice; do not move it to the outer frame as explicit Euler.

### 6.3 Multi-rate schemes and CPU cost proxy

Cost proxy: contact/tire force evaluations per wheel per second = contact rate; wheel-spin evaluations = dynamics rate; ABS/brake evaluations = effective ABS rate (per wheel; model is axle-symmetric); drivetrain/vehicle-level controller counted as `drive_hz/4` per wheel. Total = sum.

| Scheme | Contact Hz | ABS Hz | Relax Hz | Drive Hz | Bump peak err | Stop err | Evals/wheel/s |
|---|---:|---:|---:|---:|---:|---:|---:|
| mono_240 | 240 | 240 | 240 | 0 | +34.08% | +25.10% | 720 |
| mono_480 | 480 | 480 | 480 | 0 | +13.32% | +5.47% | 1,440 |
| mono_960 | 960 | 960 | 960 | 0 | +5.19% | +0.346% | 2,880 |
| mono_1920 | 1920 | 1920 | 1920 | 0 | +2.41% | -0.115% | 5,760 |
| outer 30 Hz + 32 substeps to 960 | 960 | 960 | 960 | 960 | +5.19% | +0.346% | 3,120 |
| outer 60/120/240 + substeps to 960 | 960 | 960 | 960 | 960 | +5.19% | +0.346% | 3,120 |
| fast960_abs120_drive60 | 960 | 120 | 960 | 60 | +5.19% | +22.40% | 2,055 |
| fast960_abs60_drive60 | 960 | 60 | 960 | 60 | +5.19% | +63.47% | 1,995 |
| fast960_abs30_drive60 | 960 | 30 | 960 | 60 | +5.19% | +57.29% | 1,965 |
| fast1920_abs120_drive60 | 1920 | 120 | 1920 | 60 | +2.41% | +29.52% | 3,975 |
| fast1920_abs240_drive120 | 1920 | 240 | 1920 | 120 | +2.41% | +6.88% | 4,110 |
| fast960_abs240_relax120 | 960 | 240 | 120 | 120 | +5.19% | +9.85% | 2,190 |

- **Fixed outer frame with substeps** (per-substep body integration) is identical in bump/braking error to the monolithic inner-rate run as long as the inner h is the same; outer rate only changes input/controller sampling and bookkeeping. With body integration moved into the fixed-step solver, 30/60/120/240 Hz outer frames all run at inner 960 Hz with ~3,120 force evaluations/wheel/s (the extra vs mono_960 is just the vehicle-level drive bookkeeping counted at inner rate; if drivetrain runs at outer frame, cost drops ~230/wheel/s and braking is unaffected).
- **Multi-rate saves little unless contact rate is reduced**: slowing ABS to 120 Hz cuts the cost proxy by only ~29% (2,055 vs 2,880) while destroying braking accuracy (+22.4%). Drivetrain at 60 Hz costs 15 evals/wheel/s and is safe because motor torque/battery state changes over tens of ms; keep brake/ABS/wheel spin/relaxation at the inner ~960 Hz.
- **Minimum inner rate meeting the stated tolerances** on the realistic-stiffness models: stopping distance <0.5% → **1/960 s** (0.346%; 1/480 is +5.47%); bump peak <1% → **1/7680 s with SIE** (0.574%) or **1/960 s with RK4** (0.012%), with implicit midpoint likely similar (see section 5). If the project keeps SIE, 1/960 s is adequate for stopping/body dynamics and 1/1920 s halves the kerb peak error to 2.41%, but strict <1% kerb acceleration accuracy is not reached until ~1/7680 s — a strong case for either an RK4/Verlet/implicit-midpoint upgrade or a higher contact inner rate.

## 7. Experiment 3 — contact/kerb sampling and tunneling at 300 km/h

Speed `v = 83.3333 m/s`, radius `R = 0.35 m`. Tire static deflection `δ = N/k_t`: front 0.02624 m, rear 0.02805 m (at 220 kN/m); contact-patch chord `2√(2Rδ − δ²)`: **front 0.2659 m, rear 0.2746 m, mean 0.2703 m** (0.283 m at 200 kN/m, 0.254 m at 250 kN/m).

### 7.1 Sampling distances per outer frame and per substep

| Outer Hz | Policy substeps | Outer-frame travel | Inner h / substep Hz | Substep travel | Footprint overlap if one probe/substep (chord 0.2703 m) |
|---:|---:|---:|---|---:|---:|
| 30 | 32 | **2.7778 m** | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 60 | 16 | 1.3889 m | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 120 | 8 | 0.6944 m | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 240 | 4 | 0.3472 m | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 480 | 2 | 0.1736 m | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 960 | 1 | 0.0868 m | 1/960 s, 960 Hz | 0.08681 m | 67.9% |
| 1920 | 1 | 0.0434 m | 1/1920 s, 1920 Hz | 0.04340 m | 83.9% |

Monolithic fixed-step travel per step: 2.7778 m at 30 Hz, 1.3889 at 60, 0.6944 at 120, 0.3472 at 240, 0.1736 at 480, **0.08681 at 960**, 0.04340 at 1920. Motion blur per outer frame at 30 Hz is 10.28 footprint chords.

### 7.2 Single center ray — miss probability and maximum missed width

A point lattice with spacing `d` has a guaranteed hit for any feature of width `w ≥ d`; a feature of width `w < d` is missed with probability `1 − w/d` for random alignment. The maximum feature width that can be missed is `d` (2.778 m at 30 Hz, 0.0868 m at 960 Hz; see table).

| Rate | Spacing d | Miss 5 cm | Miss 7.5 cm | Miss 10 cm | Expected samples in 10 cm | Max guaranteed-missed width |
|---:|---:|---:|---:|---:|---:|---:|
| 30 Hz | 2.778 m | 98.20% | 97.30% | 96.40% | 0.036 | 2.778 m |
| 60 Hz | 1.389 m | 96.40% | 94.60% | 92.80% | 0.072 | 1.389 m |
| 120 Hz | 0.694 m | 92.80% | 89.20% | 85.60% | 0.144 | 0.694 m |
| 240 Hz | 0.347 m | 85.60% | 78.40% | 71.20% | 0.288 | 0.347 m |
| 480 Hz | 0.174 m | 71.20% | 56.80% | 42.40% | 0.576 | 0.174 m |
| **960 Hz** | **0.0868 m** | **42.40%** | **13.60%** | 0.00% | 1.152 | 0.0868 m |
| 1920 Hz | 0.0434 m | 0.00% | 0.00% | 0.00% | 2.304 | 0.0434 m |

At the policy 1/960 s inner step a single center ray still misses 42.4% of 5 cm kerbs and 13.6% of 7.5 cm kerbs; 1920 Hz is the first table rate that guarantees a 5 cm hit (and only 1.15 samples on average in it).

### 7.3 Footprint probing (2–3 samples vs 4–7 vs segment sweep)

Probes are equally spaced over the 0.2703 m chord and repeated each substep at travel `d`; worst-case coverage gap is the largest gap in the union of probe positions modulo d.

| Probes | Probe spacing | Max gap at 240 Hz | Max gap at 960 Hz | Max gap at 1920 Hz | Guaranteed feature width (single footprint) |
|---:|---:|---:|---:|---:|---:|
| 1 (center ray) | — | 0.3472 m | 0.0868 m | 0.0434 m | equal to spacing |
| 2 | 0.2703 m | 0.2703 m | 0.0770 m | 0.0336 m | 0.2703 m |
| 3 | 0.1351 m | 0.1351 m | **0.0385 m** | 0.0336 m | 0.1351 m |
| 4 | 0.0901 m | 0.0901 m | 0.0770 m | 0.0336 m | 0.0901 m |
| 7 | 0.0450 m | 0.0770 m | 0.0352 m | 0.0336 m | 0.0450 m |

- **3 probes across the chord at 960 Hz** (spacing 13.5 cm) interleave with the 8.68 cm substep advance so the largest effective gap is 3.85 cm; any 5 cm kerb is caught, though only 2–3 probes (without interleaving) would conservatively miss features <13.5 cm. **2 probes** leave a 7.7 cm effective gap at 960 Hz and 27 cm at 240 Hz.
- **Conservative footprint probing** to guarantee any 5 cm feature regardless of alignment/rate requires probe spacing ≤ 5 cm: **7 probes across the 0.2703 m chord**; for 10 cm features **4 probes** (spacing 9.0 cm). At 240 Hz even 7 probes leave a 7.7 cm gap between successive footprints because travel 0.347 m > chord 0.270 m.
- **Footprint segment sweep** (evaluate min/max or effective height over the whole contact interval `[x − L/2, x + L/2]` each substep) has zero gap when travel per substep < chord. That holds at **≥480 Hz** (960 Hz: overlap 18.3 cm, continuous; 480 Hz: overlap 9.7 cm; 240 Hz: gap 7.7 cm, not continuous). At 960 Hz the swept footprint overlaps 67.9% between substeps, so any kerb width (including <5 cm) is touched; the vertical force response still depends on substep integration accuracy (section 6.1).

### 7.4 Required sampling / probing

| Feature | Single-ray min rate for guaranteed hit (`v/w`) | Point samples per 1/960 substep | Point samples per 1/1920 substep | Uniform probes across 0.2703 m patch (spacing ≤ w) |
|---|---:|---:|---:|---:|
| 5 cm kerb/step | **1,666.7 Hz** | 2 | 1 | **7** |
| 10 cm kerb/step | **833.3 Hz** | 1 | 1 | **4** |

Recommended contact sampling: **footprint segment sweep per substep at 1/960 s**, or at minimum 3 evenly spaced probes across the chord at 1/960 s (effective max gap 3.85 cm) / 7 probes if a conservative no-interleaving guarantee is required; a single center ray must run at ≥1,667 Hz (or 1/1920 s substeps are still insufficient for 5 cm kerbs, 42% miss probability) and does not represent leading-edge contact of a real tire.

## 8. Experiment 4 — integration / force-application mismatch

Current pattern modelled exactly: predictor starts from the outer-frame body state, runs N inner semi-implicit Euler substeps at 1/960 s sampling acceleration at each substep, accumulates `a_avg = (1/N)Σ a_j`, and the actual body is advanced once per outer frame with `a_avg` (outer semi-implicit Euler). Persistent wheel/spin/relax/ABS state is taken from the predictor output and the predictor is re-seeded from the body at the next frame. Reference: true per-substep body integration at 1/960 s (`N=1` gives exact equality: 960 Hz rows are 0.000%).

### 8.1 Braking proxy (100–0 km/h), averaged outer force vs true substep 1/960 body

| Outer Hz | Substeps/frame | Averaged stop distance | Error vs true 1/960 (32.3184 m) | Stopping time | Time error | ABS releases |
|---:|---:|---:|---:|---:|---:|---:|
| 30 | 32 | 31.873 m | **-1.379%** | 2.3880 s | -0.012% | 342 |
| 60 | 16 | 32.104 m | -0.663% | 2.3883 s | -0.003% | 342 |
| 120 | 8 | 32.219 m | -0.308% | 2.3883 s | +0.0001% | 342 |
| 240 | 4 | 32.276 m | -0.132% | 2.3883 s | -0.001% | 342 |
| 480 | 2 | 32.304 m | -0.044% | 2.3883 s | -0.0003% | 342 |
| 960 | 1 | 32.318 m | 0.000% | 2.3883 s | 0.000% | 342 |

At 30 Hz the -0.445 m distance error matches the outer semi-implicit position-integration bias `½|a|T·dt ≈ 0.5·11.9·2.39·0.0333 = 0.474 m`; the force average and predictor-body mismatch contribute the remainder. Stopping time is essentially unchanged (momentum/impulse preserved), so the mismatch is mainly a **position/phase integration error**, not a lost impulse.

### 8.2 Kerb response mismatch (5 cm, 0.30 m at 30 m/s; front-left single-wheel kerb on coupled 3-DOF; front pair modeled in production 2-DOF)

Production 2-DOF quarter-car (true 1/960: peak sprung acceleration 18.803 m/s², peak travel 0.07344 m):

| Outer Hz | Applied peak acceleration | Peak accel error | Peak travel error |
|---:|---:|---:|---:|
| 30 | 5.352 m/s² | **-71.54%** | -6.59% |
| 60 | 8.196 m/s² | -56.41% | -2.24% |
| 120 | 12.009 m/s² | -36.13% | -1.58% |
| 240 | 17.159 m/s² | -8.74% | -0.87% |
| 480 | 17.531 m/s² | -6.76% | -0.28% |
| 960 | 18.642 m/s² | -0.85% | 0.00% |

Coupled 3-DOF linear heave/pitch/roll (true 1/960: peak heave accel 49.16 m/s², pitch 5.6e-4 rad, roll 1.69e-3 rad):

| Outer Hz | Heave accel error | Pitch error | Roll error |
|---:|---:|---:|---:|
| 30 | **-99.49%** | -41.12% | -24.90% |
| 60 | -98.99% | -49.18% | -47.34% |
| 120 | -84.55% | -33.15% | -39.18% |
| 240 | -38.57% | +5.24% | +3.60% |
| 480 | -7.24% | +2.26% | +2.07% |
| 960 | -0.67% | 0.00% | 0.00% |

Averaging a 10 ms kerb force over a 33 ms outer frame smears the impulse and removes most of the high-frequency acceleration/force peak; body displacement (heave travel -6.6% at 30 Hz) and low-frequency pitch/roll are affected less, but still by tens of percent. This is the single largest numerical error in the current loop.

### 8.3 Yaw response mismatch (2° step steer at 100 km/h; 2-DOF bicycle)

True 1/960: peak yaw rate 0.32798 rad/s (18.792°/s), 90% rise time 0.41549 s, peak sideslip 1.7501°.

| Outer Hz | Peak yaw error | Final yaw error | 90% rise-time error | Peak sideslip error |
|---:|---:|---:|---:|---:|
| 30 | -0.00001% | -0.00002% | **-9.23 ms** | -0.0005% |
| 60 | -0.00000% | -0.00001% | -4.76 ms | -0.0002% |
| 120 | -0.00000% | -0.00000% | -2.31 ms | -0.0001% |
| 240 | -0.00000% | -0.00000% | -1.01 ms | -0.00004% |
| 480 | -0.00000% | -0.00000% | -0.34 ms | -0.00001% |
| 960 | 0.000% | 0.000% | 0.00 ms | 0.000% |

Yaw response is a slow 2–3 Hz mode compared with 30–240 Hz outer frames, so outer-frame force averaging changes peak/steady yaw rate by <0.001% and sideslip by <0.001%; only the rise-time phase shifts by O(dt) (about one-quarter of an outer frame at 30 Hz). The mismatch is not symmetric across channels: it is critical for kerb/suspension/ABS transients and negligible for steady yaw (though sharp yaw transients/saturation were not stressed here).

### 8.4 Recommendation for force application in Chaos

**Apply force per inner substep to the body; do not average forces over an outer frame.** Concretely:

1. **Preferred**: own the chassis rigid-body integration at the fixed inner step (1/960 s or 1/1920 s) in the pure-physics solver (the predictor already has the same force laws), and mirror pose/velocity into Chaos as the collision proxy (kinematic/teleport) — or drive Chaos at the same tick rate. This removes the averaging mismatch entirely and also enables deterministic reduction order.
2. **If Chaos must own the dynamic body**: raise the Chaos solver tick/substep rate for the vehicle (or use the async physics tick callback at a fixed inner rate) and call `SetLinearImpulse`/`SetAngularImpulse` (as `TourContact::Commit` does) once per inner substep, ensuring the callback actually executes at inner granularity for the project's substepping settings in UE 5.9. Verify with a replay digest.
3. **Fallback only**: if one impulse per outer frame is unavoidable, evaluate the predictor at the outer-frame midpoint and apply the impulse once at the frame end; this reduces time smearing but does not remove the within-frame body-state lag and is not equivalent to per-substep integration. Any outer-frame force application leaves the measured kerb/braking errors above.

## 9. Experiment 5 — numerical damping, stability, rotation, determinism

### 9.1 Rate robustness without substeps at 30–240 Hz

1-DOF sprung step response (SIE, no substep):

| Rate | Peak accel error | Overshoot error vs 8.666% | Settle time | ζ_eff | ζ error |
|---:|---:|---:|---:|---:|---:|
| 1/30 | +17.15% | -54.56% (3.94% vs 8.67%) | 0.400 s | 0.7196 | +17.2% |
| 1/60 | +15.10% | -25.88% (6.42% vs 8.67%) | 0.450 s | 0.6587 | +7.3% |
| 1/120 | +7.71% | -12.78% (7.56% vs 8.67%) | 0.467 s | 0.6349 | +3.4% |
| 1/240 | +1.02% | -6.34% (8.12% vs 8.67%) | 0.479 s | 0.6242 | +1.6% |

At 30 Hz the 1-DOF SIE response is heavily over-damped (ζ_eff 0.72 vs 0.614, overshoot 3.94% vs 8.67%); RK4/Verlet/implicit midpoint keep ζ within ~1% at 30 Hz, but their peak acceleration errors are still 5–33% because the 20 ms forcing ramp is under-resolved. On the quarter-car without substeps, SIE is unstable at 30/60/120 Hz and stable at 240 Hz with 8.94% peak acceleration error; RK4 is unstable at 30/60 Hz, stable at 120 Hz (0.303% accel error) and 240 Hz (-0.181%). This is why fixed 1/960 s substeps are essential at 30–240 Hz outer rates.

### 9.2 Production angular damping `W *= 1 − 0.68 h`

| Rate | Retention per second | Error vs exact exp(-0.68) | Error vs 960 inner step |
|---:|---:|---:|---:|
| 30 Hz | 0.502668 | -0.779% | -0.756% |
| 60 Hz | 0.504654 | -0.388% | -0.364% |
| 120 Hz | 0.505638 | -0.193% | -0.169% |
| 240 Hz | 0.506128 | -0.0965% | -0.0724% |
| 480 Hz | 0.506373 | -0.0482% | -0.0241% |
| 960 Hz | 0.506495 | -0.0241% | 0.000% |
| 1920 Hz | 0.506556 | -0.0120% | +0.0121% |

Exact `exp(-0.68) = 0.506617`. Applying the first-order damping once per outer frame at 30 Hz makes rotation decay 0.78% too fast per second relative to continuous damping (0.76% vs the 960 Hz substep value); at 960 Hz the rate error is already -0.024%/s. Prefer `exp(-0.68 h)` or applying damping inside the substep; the error is small compared with suspension effects but is a deterministic rate-dependent bias.

### 9.3 Quaternion / angular-velocity / inertia integration

| Rate | First-order quaternion orientation error after 10 s (ω=2.55 rad/s) | Step angle |
|---:|---:|---:|
| 30 Hz | **0.8782°** | 0.08498 rad |
| 60 Hz | 0.2197° | 0.04249 rad |
| 120 Hz | 0.0549° | 0.02125 rad |
| 240 Hz | 0.01374° | 0.01062 rad |
| 480 Hz | 0.00343° | 0.00531 rad |
| 960 Hz | **0.000859°** | 0.00266 rad |
| 1920 Hz | 0.000215° | 0.00133 rad |

The production quaternion update `normalize(quat(½W h, 1) ⊗ R)` is first order with orientation error O(h²): 0.878° over 10 s at 30 Hz for a fast 2.55 rad/s rotation; at 1/960 s it is 0.00086° over 10 s (negligible for normal car rates). Replacing it with the exact exponential map (Rodrigues / sin-half-angle quaternion step) would eliminate this truncation error for constant ω.

**Rigid-body inertia/gyroscopic coupling stress case**: production `FBody.Advance` with zero torque keeps world `W` constant and ignores the gyroscopic term `ω × (Iω)`; the reference RK4 Euler-equation solution (box inertia `Ixx=867.8, Iyy=4920.7, Izz=5615.5`, initial body ω `(0.8, 1.5, 0.3) rad/s`, torque-free 5 s) has orientation error **160.96° at every rate** (30 Hz 160.89°, 960 Hz 160.96°) because this is a model-formulation error, not a time-step error; the exact reference conserves energy and angular momentum to ~5e-13%. Production's implied energy/momentum are constant for its own fixed-axis rotation (0.000% error), but they differ from the tumbling solution: the missing gyroscopic coupling and the fixed body-frame inertia treatment diverge independent of `h`. For a car with modest yaw/roll rates this is usually small (box inertia nearly axisymmetric in yaw/pitch? here Iyy≈Izz but Ixx is much smaller), but if wheel/tire/body angular rates grow or the inertia tensor changes (loads, unsprung wheels), update `I_world = R I_body Rᵀ` and include the gyroscopic term in the rigid-body integrator rather than only `R (I⁻¹ (Rᵀ τ))`.

### 9.4 Determinism and floating-point grouping

Measured (quarter-car linear step, SIE, inner 1/960 s, 2 s, FNV-1a digest over final state doubles):

| Test | Result |
|---|---|
| Repeat identical run | **bit-identical**, digest `0x3894e46d672d1d5c` (max diff 0.0) |
| Same inner h=1/960, outer grouping 30/60/120/240 Hz, canonical inner clock | **bit-identical across all four outer rates** (`0x3894e46d672d1d5c`); each grouping uses h=1/960 exactly |
| Outer clock `t = frame*outer_dt + j*h_planned` at 30/60/120/240 Hz | **bit-identical** to canonical (h_planned == 1/960 bitwise; grouped time grid coincides) |
| Non-divisor outer rates 57 / 75 / 144 Hz under `PlanSubsteps` ceil | h_planned = 1.032 / 1.026 / 0.992 ms (inner 969 / 975 / 1008 Hz); digests differ; max state diff 9.6e-8 / 1.7e-7 / 5.3e-7 |
| 32-term force sum order (representative values ~4e5) | forward vs reversed = 3 ULP (4.33e-16 relative), forward vs pairwise = 1 ULP (1.44e-16 relative), not bit-identical |
| dt division check 30/60/120/240/480 Hz | outer/inner ratios exactly 32/16/8/4/2 and `h_planned == 1/960` bitwise for all five |

- **Same inner h across outer rates**: bit-identical achievable only if all physics state (body, wheels, tires, relaxation, ABS, battery, inputs sampled at inner ticks) advances per inner tick with identical operation order and the inner time is an integer tick count. The outer frame must be a pure view/input boundary. Note that `PlanSubsteps` computes `SubstepDt = Dt / ceil(Dt / (1/960))`: for exact divisor rates 30/60/120/240/480 Hz this equals 1/960 bitwise; for real variable frame times (e.g., 57/75/144 Hz) the inner step changes with frame duration. Either quantize `Dt` to integer inner ticks in a fixed-step accumulator (preferred) or accumulate fractional time and step fixed 1/960 s ticks, so a frame delay/frame-rate change cannot alter the physics path.
- **Outer averaging / variable N**: summing N substep forces in an outer loop produces different low-order bits for different N even if per-substep body integration is not used; avoid outer force averaging if bit-identical replay is a contract.
- **Cross-machine**: same binary/same machine repeats are bit-identical, but Chaos' rigid-body solver (multithreaded reduction order, SIMD/FMA, compiler flags) is not guaranteed bit-identical across machines/builds; libm transcendental differences (`sin`, `cos`, `atan2`, `exp`) also affect last bits. Achievable contract: deterministic pure-physics inner loop (own fixed-step body + canonical hash at inner boundaries) and same-machine deterministic replay; for cross-machine, keep the authoritative vehicle state in the pure fixed-step solver, validate the digest on each target build/hardware, or use a canonicalized quantized hash for gameplay replay tolerance rather than raw bit equality.

## 10. Alternatives comparison table (summary)

| Option | Accuracy at 1/960 s (measured) | Stability / margin | Cost | Verdict |
|---|---|---|---|---|
| **SIE (production)** | 1-DOF peak accel +0.70%, quarter-car linear +1.99%, production nonlinear +1.16%, coupled 3-DOF +0.74%; 10 ms kerb +5.19%; braking +0.35% at 1/960 | quarter-car h_crit 7.40 ms (7.10× margin); A-stable? no; 30/60/120 Hz outer-only unstable | 1 force eval/substep; cheap | Keep as baseline for body/braking; insufficient alone for <1% narrow-kerb peak; tie to 1/1920–1/7680 or higher-order contact integrator |
| **RK4** | 0.0002–0.01% on step/kerb at 1/960; 1/480 kerb 1.69%; 4th order | quarter-car h_crit 13.13 ms (12.6×); stable only ≥120 Hz outer-only | 4 force evals/step (4× SIE) | Best accuracy/cost if contact/suspension force eval is cheap; strongly preferred for 10 ms kerb accuracy at 1/960 |
| **Velocity Verlet (damped split)** | 0.003–0.36% at 1/960; energy excursion 0.004–0.06% vs SIE 0.66–1.80% | quarter-car h_crit 23.75 ms (22.8× undamped limit); stable splitting | 1 eval/step + matrix exponential prep | Good energy behaviour and stability; damping splitting needs matrix exponential for coupled/corner dampers; accuracy at 1/960 ~0.4% coupled |
| **Implicit midpoint/trapezoidal** | 0.0015–0.15% at 1/960; energy conserved to 1e-10% | A-stable unconditional on linear models | matrix inverse/Newton per step | Most robust for stiff wheel-hop/bump-stop; needs nonlinear Newton/linearization for production nonlinearities; no numerical damping on oscillatory modes |
| **Monolithic 240/480/960/1920 Hz** | bump peak +34.1 / +13.3 / +5.19 / +2.41% (SIE); braking +25.1 / +5.47 / +0.346 / -0.115% | 240 Hz SIE outer-only on quarter-car 1.77× margin | 240→1920 force evals/wheel/s | 1/960 meets <0.5% stopping; 1/1920 halves bump peak; 1/960 RK4 meets <1% |
| **Outer frame + substeps to 960 Hz (per-substep body)** | same as monolithic 960: bump +5.19% SIE / +0.012% RK4, stop +0.346% | same as 1/960 | ~960 contact+wheel + ABS + drive; outer bookkeeping | Required structure: fixed inner h independent of outer rate; outer rate only input/telemetry |
| **Multi-rate contact 960 + ABS/drivetrain slower** | ABS 120 Hz stop +22.4%, 240 Hz +4.6%, 480 Hz +0.97%; drivetrain 60–120 Hz negligible effect | ABS hysteresis unstable/oscillatory below ~240 Hz | saves only ~0.3–0.8k evals/wheel/s | Keep ABS/brake/wheel/relax at inner rate; drivetrain may be slow |
| **Contact: single center ray** | 42.4% miss for 5 cm at 1/960; 98.2% at 30 Hz; needs ≥1667 Hz or 2 samples/substep at 1/960 | none | 1 height eval/substep | Reject alone at 300 km/h; needs footprint or ≥1667 Hz |
| **Contact: footprint probing 2–3 samples** | 8.68 cm effective gap for 1 ray at 960; 2 probes gap 7.7 cm; 3 probes gap 3.85 cm (interleaving, 960 Hz), 13.5 cm at 240 Hz | — | 2–3 height evals/substep | 3 probes/960 Hz catches 5 cm kerbs in this lattice, but alignment/rate-dependent; not conservative at 240 Hz or non-divisor rates; use segment sweep |
| **Contact: footprint segment sweep** | continuous coverage at ≥480 Hz (960 Hz overlap 18.3 cm, 0.0 gap); at 240 Hz gap 7.7 cm | requires travel < chord | 1 interval query (min/max height) per substep | **Recommended** contact/kerb representation |
| **Force application: averaged per outer frame (current)** | braking -1.38% at 30 Hz, -0.66% at 60 Hz; kerb peak -71.5% (qc) / -99.5% heave (3-DOF) at 30 Hz; yaw peak <0.001% but rise-time -9.2 ms | — | outer only | Reject for kerb/braking; acceptable only in slow yaw channels |
| **Force application: per inner substep** | accurate to inner-solver error (0.346% braking at 960 SIE, 0.012% RK4 bump) | inner stability governs | inner force evals | **Recommended**: integrate body per substep or move body to fixed-step solver |

## 11. Recommendation

1. **Structure**: keep the inner step fixed at `h = 1/960 s` as the stability baseline and **advance the rigid body every inner substep with the force evaluated at that same substep state** (no outer-frame force average). If Chaos can only receive impulses at outer frames, move the authoritative vehicle body into the fixed-step pure-physics loop and mirror pose/velocity to Chaos, or raise the Chaos/async tick for the vehicle to the inner rate; a midpoint-evaluated single outer impulse is only a fallback.
2. **Inner rate / integrator**: 1/960 s is safe (7.1× stability margin with the future 45 kg unsprung + 220 kN/m tire; 85.7×/45.3× on current sprung/body modes) and meets <0.5% 100–0 stopping proxy (+0.346%). For kerb/suspension **peak force/acceleration**, SIE at 1/960 gives 5.19% error on a 10 ms kerb; choose either:
   - **RK4 (or implicit midpoint) for contact/suspension forces at 1/960 s** (RK4 kerb error 0.012%, A-stable implicit midpoint if Newton/linearization added), or
   - **SIE at 1/1920 s** (kerb error 2.41%) and accept ~2.4% narrow-kerb peak error; strict <1% with SIE needs ~1/7680 s (0.574%) on this 10 ms pulse.
   Given the production cost budget, RK4 at 1/960 s or SIE at 1/1920 s are the two practical candidates; the coupled body/1-DOF errors are already <1% with SIE at 1/960 s, so the integrator upgrade is only strictly needed for the fast contact/tire path.
3. **Contact/kerb**: replace the single center ray with a **footprint segment sweep over the ~0.27 m contact chord per substep** (cheap min/max/height sample over the interval), which guarantees detection of any kerb width for travel < chord (at ≥480 Hz; 1/960 s gives 18.3 cm overlap). If point probes are cheaper, use at least **3 probes across the chord at 1/960 s** (measured effective max gap 3.85 cm) or **7 probes** (spacing 4.5 cm) for a conservative guarantee independent of rate/alignment; 10 cm kerbs need 4 probes. A single ray requires ≥1,667 Hz for a guaranteed 5 cm hit and still misses 42.4% at 1/960 s.
4. **Subsystem rates**: run **contact/tire, wheel spin, tire relaxation and ABS/brake at the inner 960 Hz** (or 1920 Hz for contact); keep exact exponential relaxation (never explicit Euler at 30–120 Hz: longitudinal λ=347 s⁻¹ at 100 km/h, 1,042 s⁻¹ at 300 km/h; explicit unstable below 173.6/520.8 Hz). Exact-exponential relaxation at 480+ Hz is within 0.42% stopping error (960 Hz 0.35%), and at 960 Hz is the production-correct choice. Drivetrain torque/energy can run at **60–120 Hz** (low-frequency state, negligible stopping/kerb effect and only ~15 evals/wheel/s). Keep the ABS controller at inner rate or use the production feed-forward/feedback ABS rather than a low-rate bang-bang; the slow-rate ABS test produced +22% to +63% stopping error.
5. **Rotation/damping**: replace `1 − 0.68 h` with `exp(-0.68 h)` (30 Hz damping bias -0.78%/s → 0.012% at 1920 Hz); replace the first-order normalized quaternion with the exact exponential-map quaternion (or RK4 rotation) to remove the measured 0.878°/10 s at 30 Hz / 0.00086° at 1/960 s; include the gyroscopic term and body-to-world inertia `R I_body Rᵀ` in the rigid-body integrator (torque-free tumbling stress case differs by 160.96° over 5 s independent of h due to the missing term; exact reference conserves E and L to ~5e-13%).
6. **Determinism**: quantize physics time to a fixed inner tick accumulator rather than `Dt / ceil(Dt/(1/960))` per variable frame (non-divisor frame rates 57/75/144 Hz change inner h to 969/975/1008 Hz and diverge in the test); use a canonical integer inner-step clock and fixed force-summation order; keep persistent state in the inner loop; hash at inner boundaries with canonicalized doubles. Same-machine replay is bit-identical (verified), and 30/60/120/240 Hz outer groupings with equal inner h are bit-identical when body integration is per substep. Cross-machine bit-identity with Chaos is not guaranteed; keep the authoritative vehicle fixed-step state pure/deterministic or validate the digest on each target build/hardware.

## 12. Limitations and reproducibility notes

- All models are reduced-order Python proxies built from production constants, not the full UnrealTour C++/Chaos simulation. No C++ files were edited or built by this workstream.
- Assumed values not fixed by the codebase: unsprung mass 45 kg, tire vertical stiffness 220 kN/m (range tested 200–250 kN/m), tire damping 1,000 Ns/m, CG height 0.52 m, wheel inertia 1.2 kg m², aero downforce area 0.48 m², simple hysteresis ABS (production uses feed-forward tire-capacity + feedback ABS), linearized suspension damping for the integrator comparison, and a 2-DOF yaw bicycle without longitudinal/roll coupling. The braking proxy reference stops in 32.2069 m (0.11% from the calibrated 32.17 m), so it is representative but not a calibrated C++ replay.
- The 5 cm, 0.30 m at 30 m/s kerb is a 10 ms pulse; it is deliberately harsh to expose narrow-feature sampling and SIE peak error. Longer/lower-speed kerbs reduce the required rate; a 0.04 m step with 20 ms rise gives SIE 1.159% at 1/960 s on the production nonlinear quarter-car (section 5), confirming the result depends on the feature shape.
- Peak acceleration/travel metrics use parabolic sub-step interpolation of the model output; settling times use the last sample outside a 2% band, so settling errors are quantized at about one sample interval.
- The stability bisection uses linear growth over 4,000 steps with two seed vectors; implicit midpoint is reported as unconditionally stable for linear models (nonlinear Newton convergence not tested here). Damped Verlet uses a linear homogeneous damping split; nonlinear asymmetric dampers would require re-evaluating the split force.
- The force-application pattern assumption approximates Chaos outer-frame integration with semi-implicit Euler; real Chaos rigid-body integration may differ in absolute numbers but the averaging/timing mismatch mechanism and measured magnitudes stand. Yaw mismatch used a smooth 20 ms step steer at 100 km/h; sharper saturation/ABS-in-turn transients would increase high-frequency mismatch.
- No background processes or temporary artifacts are left in the worktree; JSON is generated by the committed script (`runtime 4.33 s` on the UE-bundled Python 3.13.17, Windows x64).
