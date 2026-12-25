# Step 3 — Driver-assist / wheel-DOF numerical prototype and validation (Workstream S3-W3)

Branch: `orca/assist-numerics` (local child worktree of `UnrealTour` at merged `main` `2dd6429`). This is a standalone numerical prototype and validation study only; **no C++ source, existing tool or existing document was modified**. Deliverables are `Tools/DriverAssistStudy.py` (Python 3 standard library only), `Docs/PhysicsProgram/Step03-NumericsResults.json` (raw measured results, ~248 KB) and this document. The script prints `TOUR ASSIST STUDY ...` rows and writes the JSON.

## 1. Executive summary

- **The reduced quasi-static (QS) production model is validated against the captured baselines.** At 1/960 s the QS request/capacity + relaxation path reproduces the active straight capture within **-0.17% to +1.84%** (100–0 26.97 m vs 26.90 m, 200–0 102.30 vs 102.09 m, 300–100 189.44 vs 186.02 m, 0–100 2.378 vs 2.382 s, 400 m 9.256 vs 9.254 s, trap 252.75 vs 252.83 km/h), and the compat baseline within **-0.23% to +0.25%** (100–0 32.25 vs 32.17 m, 200–0 125.28 vs 125.08 m, 300–100 237.10 vs 236.86 m, 0–100 2.383 vs 2.388 s). The 300–100 active residual (+1.84%) is largest because active braking aero/pitch details are reduced-order; it remains inside the production tolerance band.
- **Wheel rotational DOF changes transients, lockup and combined slip, not the ABS-on baseline stops.** With ABS on at 1/960 s, full DOF stops are **27.37 m vs 27.21 m** at 100–0 (+0.59%), **103.13 vs 103.05 m** at 200–0 (+0.08%) and **187.77 vs 187.70 m** at 300–100 (+0.04%), while wheel slip/cycling becomes physical: moving peak slip 0.170 vs QS 0.100, 12 vs 2 ABS cycles, min ω·R/v 0.830, mean slip 0.0948 vs 0.0990. With **ABS off**, QS stays at its ideal peak-slip cap (**27.03 m**, peak κ 0.100, 2 cycles of no lock because there is no ω state) while full DOF locks all four wheels for **1.894 s** and stops in **32.39 m (+19.8%)** with sliding slip κ=−1.0. Launch is the biggest ABS-on difference: full DOF reaches 100 km/h in **2.574 s vs 2.378 s (+8.2%)** and 400 m in **9.412 vs 9.256 s (+1.7%)** because transient wheelspin (0.362 peak drive slip, launch/TC cut 0.60) is real and the launch controller response is rate-dependent.
- **Combined slip is where quasi-static and full DOF diverge most.** At a fixed 2° slip angle and 7,000 N load, lateral force retention at peak braking (κ=−0.10) is **91.5% for QS** vs **42.9% for full DOF**; at lock (κ=−1.0) DOF retains only **3.7%**, and at κ=−0.30 **12.5%**. In a dynamic 0.8-brake, 2° trail-braking run at 100 km/h ABS holds slip near 0.044 in both models, so the measured window lateral-force retention is close (**88.3% QS vs 87.1% DOF**): the difference shows up as lockup/steering-loss risk, not normal ABS trail braking. Locked-wheel recovery after release takes **0.026 s** (DOF).
- **A calibrated hybrid/observer is the best fit for a production upgrade.** Integrating a physical wheel ω while blending the vehicle force 90% along the production request/capacity path and 10% along the physical slip force (**β = 0.10**) matches QS across **100–0, 200–0, 300–100, 0–100 and 400 m within 1.06%** (max brake error 1.06%), gives physical wheel speed/ABS cycling (13–14 cycles) and lockup detection, and — with a lock-aware override that switches β→1 when slip passes 1.5×peak or ω locks — reproduces the DOF ABS-off lockup distance almost exactly (**32.32 vs 32.39 m, −0.2%**). Its limitation is high-rate ABS chatter: at 1920 Hz the observer runs 64 cycles and 28.48 m vs 13 cycles/27.51 m at 960 Hz (−3.4% relative), so keep the observer at the fixed 1/960 tick or add hysteresis/damping.
- **Per-wheel/per-motor TC preserves dry launch and materially improves split-μ launch.** With launch control off to isolate TC, dry 0–100/400 m are **2.563 s / 9.4008 s** (global max-cut) vs **2.5644 s / 9.4023 s** (per-wheel PI TC, +0.05%/+0.02%, effectively preserved; all dry TC levels Off..Strong give the same 2.563/9.4008 because TC target 0.11 is above the 0.10 peak and production demand is launch-envelope capped). On split-μ (left dry/right wet) per-wheel TC cuts 0–100 from **2.860 to 2.795 s (−2.3%)**, cuts yaw rate from 0.0554 to 0.0407 rad/s, and shifts motor energy shares from 25.3/40.8/33.9% to 26.4/40.1/33.4% (front/RL/RR). On split dry/kerb it improves 0–100 from **2.672 to 2.624 s (−1.8%)** and yaw 0.0257→0.0105 rad/s. Rear-left/right TV further cuts split-wet yaw to **0.0307 rad/s (−25%)** and lateral drift from 5.13 to **3.94 m (−23%)** at a +1.9% 0–100 cost (2.847 s). On full-throttle corner exit the tri-motor TV authority is capacity-limited: a ±1,200 Nm request realizes only ~±300 Nm average drive-yaw change (1,407→2,007 Nm) and changes yaw rate only 0.345→0.350 rad/s.
- **Production ESC brake-delta allocation under-delivers its own request.** With `TourAssists::ProductionGT`, the brake-delta torque formula uses `TorqueDelta = ForceDelta * 0.35` and a 55/45 front/rear split, so commanded brake yaw moment is **~50% of the requested moment** (e.g. 98.9 vs 197.7 Nm in the power-understeer case; 331.4 vs 662.8 Nm in severe power-oversteer; 450 vs 900 Nm at saturation). A constrained per-wheel allocator that uses wheel radius R and explicitly caps each wheel by `min(tire capacity, hardware max) − hydraulic torque` (ABS and thermal headroom) delivers the full request when headroom exists (**197.7 vs 98.9 Nm**), and automatically reduces under ABS braking (**123.2 of 155.6 Nm**; strong 938.9 of 1,154.6 Nm). Production ESC authority is deliberately subtle: in the severe oversteer-power case (rear grip 0.76) max sideslip is 0.2694 / 0.2646 / 0.2593 rad at Off / Sport (.35) / On (.75) (−1.8% / −3.7%); the constrained allocator with the same .75 level reaches 0.2495 rad (−7.4%) and a stronger constrained ESC (level 1.0, gains 2400/4000, max 1800 Nm) cuts sideslip to **0.2078 rad (−22.9%)** and yaw rate 1.070→0.945 rad/s.
- **Mode maps preserve the calibrated baseline at defaults.** ABS Default is 27.37 m dry / 36.42 m wet; Weak (target 0.12) is 29.19 m dry (+6.6%, 77 cycles, slip 0.469) but 36.09 m wet (−0.9%, slip 0.456); Strong (target 0.09) is 27.34 m dry (−0.1%) and 37.33 m wet (+2.5%) with lower slip/cycles. TC Off makes wet 0–100 **3.425 s vs 3.147 s with TC (+8.8%)** and moving slip 2.0 vs 0.0665; Weak/Default/Strong/WetMap wet 0–100 are 3.149/3.147/3.157/3.157 s (dry identical). Launch Default is neutral (`InitialScale=1.0`, so Default and Aggressive are identical: 2.574 s/9.412 s); Soft slows dry to 2.683 s (+4.2%); WetTuned slows dry to 2.764 s and wet to 3.207 s. On grass, Default launch aborts once and then struggles (peak slip 2.0, 81.6 km/h after 7 s, no 0–100) whereas Soft/WetTuned do not abort and reach 100 km/h in **5.93 / 5.97 s** with slip 0.055 — the abort threshold/target map needs a surface-aware map if low-μ launches are to be robust. EBD Off vs Default is nearly identical (dry 27.362 vs 27.366 m, wet 36.425 vs 36.423 m); per-wheel EBD improves split-wet **34.501→34.414 m (−0.25%)** and lateral drift 2.292→2.206 m. Keep all current defaults to preserve calibration; make alternatives opt-in or map only at explicit levels.
- **Surface/weather:** 100–0 dry/wet/kerb/grass/gravel = **27.37 / 36.42 / 30.78 / 65.27 / 54.53 m**; dry with wetness 0.5 = 30.43 m. For 50/50 per-wheel mixed surfaces, linear area blending gives **28.94 m (dry/kerb)** vs single-surface dry 27.37 m (−5.4%) and kerb 30.78 m (+6.4%), and **38.49 m (dry/grass)** vs dry 27.37 m (−28.9%) and grass 65.27 m (+69.6%). Dominant-surface selection swings stopping distance by 5–70%; linear blending of μ/rolling/relaxation is the recommended first-order rule. Split-μ braking shows ABS is essential: dry/wet ABS on vs off = **34.50 / 37.84 m**, yaw rate 0.128 vs 1.039 rad/s, sideslip 0.040 vs 1.426 rad, locked time 0 vs 2.305 s; dry/kerb on vs off = 30.32/34.51 m, yaw 0.062 vs 0.536 rad/s. ABS speed scheduling costs only 0.6% wet 300–100 distance (246.92 vs 245.41 m without high-speed reduction) while surface-scheduled conservative wet/kerb targets cost +2.4%/+2.0% at 100–0 and +3.0% at wet 300–100 without reducing slip.
- **Sensor/actuator latency materially matters for the current ABS; TC is robust.** Relative to the 27.37 m exact-sensor baseline: 100 Hz CAN command hold 27.72 m (+1.3%), 50 Hz pump-like hold **30.67 m (+12.1%, 53 cycles, slip 1.0)**, 1-tick (1.04 ms) slip latency **29.10 m (+6.3%, 82 cycles)**, 2-tick 29.91 m (+9.3%), 5-tick 30.82 m (+12.6%), 0.005 slip quantisation 27.37 m (0%, cycles 12→15), 0.005 slip noise 27.43 m (+0.2%, cycles 12→52), 20 ms pressure lag **32.64 m (+19.3%)**, and the combined case 32.64 m (+19.3%). For launch/TC, all sensor/rate cases stay within 0.5% of 2.574 s dry and within 0.1% of 3.147 s wet; TC cut remains 0.60 with 2 events. Approximate sensor latency is therefore **not** cosmetic for a 0.10-slip-target ABS with 5/35 per-second slew rates, but is negligible for TC.
- **Determinism and rate stability are exact with tick-indexed inputs.** 30/60/120/240 Hz outer frames, an irregular frame tick pattern, and 57/75/144 Hz accumulator cadences all executing the same 1,920 inner 1/960 ticks produce bit-identical state and digest **`0xc16dc55b88d00c4c`** (max final-state difference 0.0), repeat run identical, removing one tick changes the digest to `0xf1c486a6f06638cf`. Frame-sampled controls differ across rates (30 Hz final vx 2.604 m/s / 13.60 m vs 240 Hz 1.865 m/s / 13.04 m), confirming inputs must be tick-indexed. Inner-rate sensitivity: QS stays within **±0.07%** on braking and **±0.13%** on cornering/launch from 240 to 1920 Hz; full DOF braking/lockup are stable within 0.38%/0.03%, but full DOF launch is not rate-converged at 960 Hz (**3.044 s @240 Hz (+22.2%), 2.719 @480 (+9.2%), 2.574 @960 (+3.3%), 2.491 @1920 reference**) and DOF corner exit is −2.73% @240 Hz vs 1920. Controller update-rate stability: ABS at 30/60 Hz gives **31.63 / 30.48 m** (+15.6% / +11.4%) with 38/51 cycles and 0.74 scale peak-to-peak; 120/240/960 Hz gives 27.50/27.43/27.37 m (+0.5%/+0.23%/0); all bounded/finite, no limit-cycle explosion. TC wet launch is bounded across 30–960 Hz (max slip 0.066, cut 0.60, zero window chatter).

## 2. Environment, command and runtime

- Python: **UE bundled Python 3.13.17** at `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe`. Standard library only (`argparse`, `json`, `math`, `struct`, `sys`, `time`, `pathlib`); no numpy, network or background processes.
- Exact command used to generate the committed JSON (run from the worktree root):

```powershell
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe' `
  Tools\DriverAssistStudy.py
```

- Runtime **98.6 s** (final committed run; exp1 30.1 s, exp2 14.0 s, exp3 24.8 s, exp4 15.0 s, exp5 14.9 s; ~1.4 M inner steps; well under the ~3 minute budget). `--json-out <path>` and `--only exp1,exp2,...` are supported; default JSON path is `Docs/PhysicsProgram/Step03-NumericsResults.json`.
- Machine-dependent fields: `exp1.cpu_proxy` (Python µs/inner step, relative cost only) and `meta.runtime_s`; they affect no digest or physical result. All other numbers are deterministic.

## 3. Extracted parameters and assumptions (SI)

| Quantity | Value used | Source in merged code (`2dd6429`) |
|---|---:|---|
| Mass / gravity | 2,435 kg / 9.81 m/s² | `TourUltra::FSpec::Mass`, `Gravity` (`UltraDrive.h:18-19`) |
| Wheel radius / wheel inertia | 0.350 m / 1.2 kg·m² | `FSpec::Radius`; `TourTireBrakeSim.h:40`, `TourTire::StepWheel` fallback (`TourTire.cpp:506`) |
| Wheelbase / CG arms / track | 3.0 m; 1.55 m CG-from-front, 1.45 m rear arm; track 1.70 m | `SU7Layout{155,145,85,36}` (`TourCarBody.h:20`) |
| Static corner loads | **5,772.8 N front / 6,170.9 N rear** | `Mass*g*(I<2?Rear:Front)/(2*Base)` (`TourContact.h:412`, `TourTireBrakeSim.cpp:125`) |
| CG height (assumption) | 0.50 m | Step 1 used 0.52, Step 2 0.50, `TourBrakeGrip::WeightTransferN` default 0.45; 0.50 used throughout |
| Roll stiffness split (assumption) | 52% front / 48% rear | reduction assumption for lateral load transfer |
| Aero base | CdA 0.72, ClA 0.48, front share 0.40, density 1.225 | `UltraDrive.h:19`, `UltraDrive.cpp:171-174` |
| Active braking aero | +ΔClA 0.95, +ΔCdA 0.10, front share 0.44, pedal ≥0.06, speed >6 m/s, blend 8–28 m/s, τ 0.12/0.18 s | `TourBrakeAero::FActiveAeroSpec::GT3Race` (`TourBrakeAero.cpp:46-66`) |
| `TourTire::FParams` module table | Dry μ 1.22, load ref 6,000 N, slope 0.08, clamps 0.72/1.10; peak κ 0.10, peak α 0.125 rad, slide grip 0.82/width 0.8; surface μ {1.22, 0.92, 1.08, 0.50, 0.60}; rolling {.013,.016,.015,.045,.060}; relax scales {1,1.15,.85,1.35,1.5}; relax .08/.40 m default, reset to **.03/.26 m**; low-speed floor 3.0; slip denominator floor 1.5 | `TourTire.h:44-115`, `UltraDrive.h:160-187` |
| Active production compound | `RaceSlickGT3`: dry μ 1.44, surface table scaled 1.44/1.22, load ref 6,600 N, slope 0.06, clamps 0.74/1.08, peak κ 0.10, relax .03/.24 m | `TourBrakeGrip.cpp:34-56`, applied in `UltraDrive.h:229-232` |
| Launch envelope | Road μ 1.22, ref 6,000, slope 0.08, clamps 0.72/1.10, traction gain 1.02, applied only to forward drive demand with throttle blend smoothstep(0.25,0.85) | `TourBrakeGrip.h:37-48`, `UltraDrive.cpp:231-248` |
| Tri-motor maps | Front {ratio 7.5, 21,000 rpm, stall 500 Nm, 288 kW}; rear ×2 {9.5, 27,200 rpm, 635 Nm, 425 kW}; power falloff 0.20 | `TourUltra::FrontMotor/RearMotor` (`UltraDrive.h:41-42`), torque map `UltraDrive.cpp:12-22` |
| Battery/drivetrain efficiency | usable 90 kWh, rated 600 kW, peak 1,330 kW, aux 2,000 W, burst (peak−rated)×15 s, inverter 0.928, gear 0.97, regen 0.80 | `UltraDrive.h:20-23`, `UltraDrive.cpp:24-36` |
| Regen spec | peak 400 kW, 0.6 g, handoff 0–1.4 m/s, SOC taper span 0.04 | `TourBrakeDrivetrain.h:14-50` |
| GT3RaceSprint hardware (computed) | **front 7,286.57 Nm**, rear raw 3,662.71 Nm, rear EBD-trimmed **3,621.47 Nm** at full pedal; raw front share **66.55%**, EBD target 66.80%; EBD range 0.55–0.76; 410 mm 6-piston front, 390 mm 4-piston rear, 150/123 bar, pad μ .60/.58, pad radius .15375/.14625 m, clamp efficiency .97 | `TourBrakeHardware.cpp:257-320`, formulas 153–166, 369–409; pad cold scale .996 at 40 °C |
| Legacy compat brakes | 4,500 Nm front / 2,500 Nm rear per wheel, linear pedal, no ABS/EBD/fade | `TourBrakes.cpp:28-46` |
| ABS GT3Race | target κ .10, low .088, high .135, apply 5/s, release 35/s, FF 1.0, FB 10, min scale .02, min speed 2 m/s, high-speed reduction .008 at 90 m/s, lateral penalty .25, split-μ gain .15, duty smoothing 20/s, cycling on | `TourBrakeController.cpp:24-75`, `155-167`, `304-383` |
| EBD GT3Race | base front share .668, range .55–.76, load-transfer gain .55, capacity gain .35, reference share .60, slew 8/s | `TourBrakeController.cpp:57-65`, `222-254` |
| Pedal/assist controller | deadzone .04, exponent 1.0, keyboard attack 9/s release 14/s, analog 24/18, brake assist arm ≥.72/release <.30, press rate 5/s, target 1.0; master cylinder dead travel .035, exponent .94 | `TourBrakeController.cpp:24-40`; `TourBrakeHardware.cpp:305-306` |
| `TourAssists::ProductionGT` | TC level .25, target slip .11, slew 12/5, max cut .60, min speed 2; ESC level .35, yaw gain 900 Nm/(rad/s), sideslip gain 1,800 Nm/rad, max yaw 900 Nm, filter τ .04, sideslip threshold .075 rad, min speed 8, yaw deadband .02, brake share .55, brake front share .55, max drive cut .35; understeer gradient .0022, wheelbase 3.0, track 1.70; launch level 1, initial 1.0, ramp .5 s, abort slip .45/.15 s, end speed 28 m/s; vector level .30 | `TourAssists.cpp:36-73`, step rules `103-247` |
| TourDrivetrain presets | Off/Comfort/Sport/Race/Wet: TC .00/.75/.45/.20/.90, target .10/.09/.10/.12/.07, vector .00/.50/.40/.30/.60, launch off/on/on/on/off, ramps 0/1.4/.8/.5/2.0 s, initial 1/.55/.65/.75/.35, abort .35/.32/.38/.45/.28; traction PI default gains P3/I8/I-limit3, max cut .95, slew 16/6 | `TourDrivetrain.cpp:510-594`, `TourDrivetrain.h:217-228` |
| Surface brake layer | μ scale dry 1.0, wet .7541, standing water .58, kerb .8852, painted .84, gravel .4918, grass .4098, debris .72; rolling .013/.016/.020/.015/.013/.060/.045/.020; hydroplane wet onset 61.75 m/s, standing 35.75 m/s | `TourBrakeSurface.cpp:20-37`, `63-90` |
| Wheel/force integration | `TourTire::StepWheel`: max substep 1/960 s, backward-Euler damping `1 + (H/I)R²K_long/denom`, brake lock clamp at ω=0; exact exponential relaxation; FrictionEllipse combined slip; rolling torque and force; `UltraDrive` request/capacity κ target + relaxation + combined blend | `TourTire.cpp:93-198`, `322-339`, `498-566`; `UltraDrive.cpp:283-343`, `469-608` |
| Assist wiring in active path | UltraDrive takes only `max` per-wheel TC cut as global `Demand` scaling and passes ESC brake deltas to controller; `AssistYawMomentRequestNm` is not used for torque vectoring on the active path | `UltraDrive.cpp:209-215`, `364`; `TourAssists.cpp:142-188` |

Model limitations are in section 12. All values are reduced-order numerical proxies, not full UnrealTour/Chaos replays.

## 4. Models and equations

### 4.1 Quasi-static production request/capacity path (QS)

Per wheel, with `Request = DriveForce − BrakeForce − RollingResistance` and `GripN = load · μ_surface · load_sensitivity`:

```
Y       = clamp(Request / GripN, −1, 1)
κ_target= sign(Y) · (1 − (1 − |Y|)^(1/3)) · κ_peak      (|Y| < 1)
          sign(Y) · κ_peak                               (|Y| ≥ 1)
τ_κ     = RelaxLongM · relax_scale / max(|v_long|, 3.0)
κ_relax ← κ_relax + (κ_target − κ_relax)(1 − exp(−h/τ_κ))
```

The production combined-slip blend (`UltraDrive.cpp:518-555`) is reproduced: `Qy = −α_eff/α_peak`, `Capacity = GripN·sqrt(1−g(|Qy|)²)`, request/capacity `FxBase = sign(Request)·min(|Request|, Capacity)`, `FyBase = GripN·g(|Qy|)·sign(Qy)`, FrictionEllipse `(TO_Fx, TO_Fy)` from `(κ_relax, α_eff)`, `LatBlend = clamp((|Qy|−.02)/.13,0,1)`, `Fx = lerp(TO_Fx, FxBase, LatBlend)`, `Fy = lerp(FyBase, TO_Fy, .15)·1.016`, followed by a hard friction-circle clamp. The compat profile uses pure lateral-priority `CombinedForcesRequest` (`FxBase, FyBase`). `g(r) = 1−(1−r)³` for r≤1 and `0.82 + 0.18/(1+((r−1)/0.8)²)` for r>1.

There is **no wheel ω state**, so a locked wheel cannot be represented: with ABS off, κ saturates at κ_peak and `Fx` stays at GripN (the "ideal capacity clamp" documented in `Docs/BrakingDiagnosis.md`).

### 4.2 Full wheel rotational DOF

State per wheel ω_i, relaxation κ_i/α_i, tyre thermal grip = 1 (single stops are inside the flat 75–110 °C calibration window):

```
I dω_i/dt = T_drive,i − T_brake,i − F_x,i(κ_relax, α_eff)·R + T_roll,i
κ_meas,i = clamp((ω_i R − v_long,i) / max(|v_long,i|, 1.5), −2, 2)
T_roll,i = −sign(ω_i)·|F_roll,i|·R
```

The wheel update uses the production backward-Euler slope damping `D = max(.25, 1 + (h/I)R²·K_long/denom)` with `K_long = GripN·3/κ_peak`, evaluated while `|κ| ≤ 1.05 κ_peak`, and clamps ω=0 with `bLocked=true` whenever brake torque crosses zero (`TourTire::StepWheel`, `TourTire.cpp:498-566`). Tire forces are pure FrictionEllipse: `Sx = κ/κ_peak`, `Sy = −tan α / tan α_peak`, `ρ = √(Sx²+Sy²)`, `Fx = GripN·g(ρ)·Sx/ρ`, `Fy = GripN·g(ρ)·Sy/ρ`, with `Fx_total = Fx + F_roll` friction-circle clamped. Brake torque comes from the same controller/ABS/EBD hardware as QS and reads the physical measured slip.

### 4.3 Calibrated hybrid / observer

The hybrid integrates a physical wheel ω (same wheel ODE and lock clamp) but the force transmitted to the vehicle is an observer blend:

```
F_x,vehicle = (1 − β)·F_x,QS(vehicle request/capacity path) + β·(F_x,phys + F_roll)
F_y,vehicle = (1 − β)·F_y,QS + β·F_y,ellipse
```

`β = 0.10` was calibrated by minimising the maximum relative error against the QS baseline over 100–0, 200–0, 300–100, 0–100 and 400 m. The **lock-aware** variant sets `β_eff → 1` when `max(|κ_relax|, |κ_meas|) > 1.5 κ_peak` (ramp over the next 1.0 κ_peak) or when `ω_locked` is set, so normal ABS slip stays on the calibrated request path while lockup/steering-loss transitions to the physical sliding tire. Wheel torque always uses `F_x,phys`, so the wheel can physically lock and the ABS/TC sensor sees true wheel slip.

### 4.4 Four-wheel / 3-DOF vehicle and loads

Body state `(vx, vy, r, x, y, yaw)`; wheel positions `x = +1.55 m front, −1.45 m rear`, `y = ±0.85 m`. Corner velocity `(vx − r·y_i, vy + r·x_i)`, front wheels rotated by steer δ. Forces rotate front wheel forces into body axes; `m(ax − r vy) = ΣFx`, `m(ay + r vx) = ΣFy`, `Izz dr/dt = Σ(x_i Fy_i − y_i Fx_i)` with `Izz = 5,615.5 kg·m²` (Step 1 box inertia). Loads:

```
Fz_front_axle = 2·5,772.8 + down_f − M·ax·h_cg/L
Fz_rear_axle  = 2·6,170.9 + down_r + M·ax·h_cg/L
ΔFz_front = roll_share_front·M·ay·h_cg/track ; ΔFz_rear = ...
Fz_left/right = axle/2 ± ΔFz_axle/2 , clamped ≥ 0
```

Aero drag opposes forward motion; active braking aero deploy follows `TourBrakeAero::DeployTarget` (pedal ≥.06, speed >6 m/s, speed blend 8–28 m/s) with 0.12/0.18 s attack/release. Wheel slip angle uses the production regularisation `atan2(v_lat, max(|v_long|, 9.0))` (`TourVehicle.h:28,79-82`).

### 4.5 Brake controller, ABS, EBD, assists, drivetrain

- **Brake hardware/controller:** exact `TourBrakeController::Step` port for `GT3Race`: pedal map/deadzone/progressive 9/14 per-s keyboard ramp/brake assist, EBD dynamic front share and rear-pressure ratio clamp, per-wheel ABS feed-forward/feedback/cycling/duty/cycles, regen blend, lumped disc thermal proxy (15,000 J/K, 9 + 1.35 v W/K). Legacy compat uses 4,500/2,500 Nm linear pedal.
- **Assists:** exact `TourAssists::Step` port with `ProductionGT` gains; optional per-wheel PI TC (`Kp 2·level`, `Ki 4·level`, limit 0.5, max cut 0.95, slew 16/6, min speed 0 for study) and optional closed-loop TV rear-motor yaw controller (`16,000 Nm/(rad/s)` on yaw-rate error + `6,000 Nm/rad` sideslip, max 1,800 Nm; study alternative, not a production gain).
- **Tri-motor allocation:** the `UltraDrive` 18-iteration binary search per motor with power shares 0.253/0.373/0.373, front open diff (min of both front capacities), independent rear motors, battery `AvailableW`/`BoostJ` exact model, motor torque map, and launch envelope.
- **ESC brake allocation:** production uses `TourAssists::Step` brake deltas (request divided by track, `×0.35`, `×55/45`, clamped ±315 Nm). The constrained alternative uses `torque = force·R`, distributes on the required side with 55/45 front/rear and redistributes leftovers, capped per wheel by `min(tire capacity torque, hardware max) − estimated hydraulic torque`, thermal margin below 560 °C, and `esc_constrained_max_nm` 2,500 Nm; the resulting deltas go through the same ABS scaling as production.
- **Regen:** `TourBrakeDrivetrain` available-force formula (motor torque map × reduction / group wheels, power share, 0.6 g, SOC taper, low-speed handoff), blended into controller total torque so total brake force is unchanged; per-motor recovered energy tracked separately.

### 4.6 Surface, mixed-surface, sensor and determinism models

- Surface: active profile uses `TourTire::GripAtLoad(DryAsphalt, TP) × TourBrakeSurface::MuScale` (mu scale includes wetness and hydroplaning); compat uses `TourTire::SurfaceMu` directly. Surface relax scales multiply all relaxation lengths; rolling resistance comes from the brake surface table.
- Mixed surface: `μ_eff = f·μ_A + (1−f)·μ_B` (also rolling and relax scales), compared with dominant-A and dominant-B single-surface runs (ties split into both single-surface alternatives).
- Sensor/actuator: quantise measured slip to `quant_slip`, add deterministic uniform noise with standard deviation `noise_std` (hash of tick/wheel), delay slip by `latency_ticks` inner ticks, hold the entire controller/assist command at `controller_rate_hz` (100 Hz CAN / 50 Hz pump analogue), and/or pass brake torque through a first-order actuator with time constant `pressure_tau`.
- Determinism: FNV-1a 64-bit over `[t, vx, vy, r, x, y, yaw, κ_relax(4), ω(4), pedal, EBD share, ABS scales(4), TC cuts(4), filtered yaw, launch timer, SOC, boost, aero deploy]` every inner tick; outer frames only group ticks and never alter the tick-indexed input sequence.

## 5. Experiment 1 — wheel rotational DOF vs quasi-static force request

### 5.1 Validation against captured production baselines (QS, 1/960 s)

| Metric | Active captured | Active QS calc | Error | Compat captured | Compat QS calc | Error |
|---|---:|---:|---:|---:|---:|---:|
| 300→100 m | 186.02 | 189.44 | +1.84% | 236.86 | 237.10 | +0.10% |
| 300→0 m | 212.92 | 216.42 | +1.64% | 269.03 | 269.35 | +0.12% |
| 200→0 m | 102.09 | 102.30 | +0.20% | 125.08 | 125.28 | +0.16% |
| 100→0 m | 26.90 | 26.97 | +0.28% | 32.17 | 32.25 | +0.25% |
| 0–100 s | 2.3820 | 2.3781 | −0.17% | 2.3883 | 2.3828 | −0.23% |
| 0–200 s | 5.8653 | 5.8657 | +0.01% | 5.8388 | 5.8392 | +0.01% |
| 400 m s / trap | 9.2537 / 252.83 | 9.2557 / 252.75 | +0.02% / −0.03% | 9.2453 / 253.05 | 9.2469 / 252.98 | +0.02% / −0.03% |

Active validation used the keyboard 9/s pedal ramp from 300→0 and extracted speed slices; compat used direct legacy pedal. The reduced model reproduces all calibrated baseline metrics within the production tolerances.

### 5.2 Hybrid β calibration vs QS baseline (1/960 s, presaturated pedal)

| β | 100–0 m | 200–0 m | 300–100 m | 0–100 s | 400 m s | max brake err | max all err |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.00 | 27.56 | 103.10 | 187.6 | 2.356 | 9.148 | 1.31% | 1.31% |
| 0.05 | 27.51 | 103.10 | 187.6 | 2.366 | 9.161 | 1.11% | 1.11% |
| **0.10** | **27.49** | **103.10** | **187.6** | **2.376** | **9.174** | **1.06%** | **1.06%** |
| 0.15 | 27.51 | 103.10 | 187.6 | 2.387 | 9.186 | 1.11% | 1.11% |
| 0.20 | 27.51 | 103.10 | 187.6 | 2.397 | 9.199 | 1.10% | 1.10% |
| 0.40 | 27.44 | 103.11 | 187.7 | 2.439 | 9.250 | 0.86% | 2.58% |

QS reference for these rows: 100–0 27.21 m, 200–0 103.05 m, 300–100 187.70 m, 0–100 2.378 s, 400 m 9.256 s. **β = 0.10** is selected.

### 5.3 Model comparison (active profile, presaturated full pedal, 1/960 s)

| Scenario | Model | Distance m | Time s | Avg g | Moving peak brake slip | Mean brake slip | Min ωR/v | Locked s | ABS cycles max | Duty |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 100→0 | QS | 27.206 | 1.9885 | 1.446 | 0.100 | 0.0990 | 1.000 | 0 | 2 | 1.0 |
| 100→0 | full DOF | 27.367 | 1.9896 | 1.437 | 0.170 | 0.0948 | 0.830 | 0 | 12 | 1.0 |
| 100→0 | hybrid β=.10 | 27.494 | 1.9927 | 1.430 | 0.172 | 0.0944 | 0.828 | 0 | 14 | 1.0 |
| 100→0 | hybrid lock-aware | 27.511 | 1.9958 | 1.430 | 0.172 | 0.0944 | 0.828 | 0 | 13 | 1.0 |
| 200→0 | QS | 103.050 | 3.8125 | 1.527 | 0.100 | 0.0994 | 1.000 | 0 | 3 | 1.0 |
| 200→0 | full DOF | 103.133 | 3.8094 | 1.525 | 0.135 | 0.0962 | 0.865 | 0 | 6 | 1.0 |
| 200→0 | hybrid β=.10 | 103.100 | 3.8062 | 1.526 | 0.135 | 0.0961 | 0.865 | 0 | 6 | 1.0 |
| 200→0 | hybrid lock-aware | 103.121 | 3.8094 | 1.526 | 0.135 | 0.0961 | 0.865 | 0 | 6 | 1.0 |
| 300→100 | QS | 187.695 | 3.4411 | 1.676 | 0.100 | 0.0976 | 1.000 | 0 | 13 | 1.0 |
| 300→100 | full DOF | 187.772 | 3.4419 | 1.676 | 0.115 | 0.0950 | 0.885 | 0 | 5 | 1.0 |
| 300→100 | hybrid β=.10 | 187.630 | 3.4403 | 1.677 | 0.116 | 0.0950 | 0.884 | 0 | 5 | 1.0 |
| 300→100 | hybrid lock-aware | 187.630 | 3.4403 | 1.677 | 0.116 | 0.0950 | 0.884 | 0 | 5 | 1.0 |
| **ABS off 100→0** | QS | **27.027** | 1.9823 | 1.455 | 0.100 | 0.1000 | 1.000 | 0 | 0 | 0 |
| **ABS off 100→0** | full DOF | **32.388** | 2.3406 | 1.214 | 1.000 | 0.9882 | 0.000 | 1.894 | 0 | 0 |
| **ABS off 100→0** | hybrid β=.10 | 27.478 | 2.0063 | 1.431 | 1.000 | 0.9840 | 0.000 | 1.600 | 0 | 0 |
| **ABS off 100→0** | **hybrid lock-aware** | **32.324** | 2.3375 | 1.217 | 1.000 | 0.9876 | 0.000 | 1.891 | 0 | 0 |

Notes: (a) ABS-off QS has no wheel state, so it cannot lock or lose sliding grip; its 27.03 m is an ideal peak-slip upper bound, not a physical lockup result. (b) ABS-on `locked_final` is true for DOF/hybrid only because the wheel is clamped at ω=0 after the car stops; moving locked time is 0. (c) ABS target slip range was 0.0931–0.100 across stops (speed schedule active above 40 m/s); ABS duty is 1.0 because feed-forward <0.999 keeps the active flag latched, while cycles reflect actual scale direction reversals. (d) Full DOF mean brake slip 0.0948 is slightly below QS 0.0990 because finite wheel inertia/filter dynamics act as extra damping.

### 5.4 Launch (full throttle, ProductionGT assists, 0–400 m)

| Model | 0–100 s | 0–200 s | 400 m s | Trap km/h | Peak drive slip (after 0.5 s / overall) | Drive cut max | Launch aborts | Energy share F/RL/RR | ΔSOC |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|
| QS | 2.3781 | 5.8657 | 9.2557 | 252.75 | 0.0556 / 0.0574 | 0.0 | 0 | .262/.369/.369 | −2.289% |
| full DOF | 2.5738 | 6.0113 | 9.4117 | 252.70 | 0.0534 / 0.3624 | 0.60 | 0 | .256/.372/.372 | −2.454% |
| hybrid β=.10 | 2.3765 | 5.6834 | 9.1737 | 255.92 | 0.0517 / 0.2864 | 0.60 | 0 | .256/.372/.372 | −2.416% |
| hybrid lock-aware | 2.3764 | 5.6834 | 9.1736 | 255.92 | 0.0517 / 0.2864 | 0.60 | 0 | .256/.372/.372 | −2.416% |

Full DOF loses 8.2% to 100 km/h because the physical wheel spins to κ=0.362 before launch/TC cut reacts; hybrid β=0.10 tracks QS to 100 km/h (−0.08%) and is 0.9% faster over 400 m (motor-speed/compliance difference: hybrid evaluates motor speed from actual ω·R while QS adds compliance slip speed), still inside the 1.06% calibration objective.

### 5.5 Combined-slip analytic trade-off (2° slip angle, 7,000 N load, dry RaceSlickGT3)

| Model | κ used | Fx (N) | Fy (N) | Lateral retention vs zero-brake |
|---|---|---:|---:|---:|
| QS | 0.00 | 0 | −6,380 | 100.0% |
| QS | −0.05 | −7,835 | −6,111 | 95.8% |
| QS | −0.10 (peak cap) | −7,835 | −5,836 | **91.5%** |
| DOF | 0.00 | 0 | −6,262 | 100.0% |
| DOF | −0.05 | −8,090 | −4,497 | 71.8% |
| DOF | −0.10 | −9,673 | −2,688 | **42.9%** |
| DOF | −0.30 | −8,446 | −782 | 12.5% |
| DOF | −1.00 (locked) | −8,247 | −229 | **3.7%** |

Dynamic trail braking (100 km/h, steer 0.035 rad, brake 0.8, 1.0 s, window 0.4–1.0 s; coast reference with 0.22 throttle to hold speed):

| Model | Coast lat g | Trail lat g | Trail final km/h | Window lateral-force retention | Max yaw rate rad/s | Max sideslip rad |
|---|---:|---:|---:|---:|---:|---:|
| QS | 0.846 | 0.747 | 58.1 | 88.3% | 0.378 | 0.020 |
| full DOF | 0.847 | 0.738 | 61.2 | 87.1% | 0.358 | 0.027 |
| hybrid β=.10 | 0.845 | 0.754 | 58.8 | 89.2% | 0.377 | 0.021 |
| hybrid lock-aware | 0.845 | 0.754 | 58.8 | 89.2% | 0.377 | 0.021 |

Because ABS holds slip near 0.044 in this maneuver, both models retain ~87–89% lateral force dynamically; the 91.5% vs 42.9% analytic difference is the *lockup/off-ABS* risk that QS hides. Lockup recovery (full brake to 0.8 s then release, DOF): speed at release 60.9 km/h, ωR/v 0.774 before release, ωR/v 0.902 at release, and **0.026 s** to recover to 95% after release (hybrid lock-aware 0.028 s).

### 5.6 Step/rate sensitivity and CPU proxy

100–0 s braking at inner rates (distance error vs 1920 Hz reference):

| Model | 240 Hz | 480 Hz | 960 Hz | 1920 Hz | Max abs error 240–960 | Stability |
|---|---:|---:|---:|---:|---:|---|
| QS | 27.183 (−0.07%) | 27.193 (−0.03%) | 27.206 (+0.02%) | 27.201 | 0.07% | all finite |
| full DOF | 27.482 (+0.21%) | 27.323 (−0.37%) | 27.367 (−0.22%) | 27.426 | 0.37% | all finite |
| hybrid lock-aware | not run (trimmed) | not run (trimmed) | 27.511 (−3.39%) | 28.476 | 4.57% (vs 1920) | all finite; ABS chatter at 1920 Hz (64 cycles vs 13 at 960 Hz) |

CPU proxy (Python wall clock, single 100–0 stop; relative only): QS 101.9 µs/inner step, DOF 92.7 µs, hybrid 102.1 µs, hybrid lock-aware 116.8 µs (≈1.10–1.26× DOF cost; this Python loop is dominated by interpreter overhead, so it is not a C++ timing estimate).

## 6. Experiment 2 — per-wheel TC, tri-motor torque vectoring and ESC allocation

### 6.1 Dry straight launch / 400 m preservation (full DOF, 1/960 s)

| Configuration | 0–100 s | 400 m s | Trap km/h | Moving peak slip | Mean slip | Drive cut max | TC events | Energy share F/RL/RR | ΔSOC |
|---|---:|---:|---:|---:|---:|---:|---:|---|---:|
| ProductionGT launch (global) | 2.5738 | 9.4117 | 252.70 | 0.0534 | 0.0237 | 0.60 | 0 | .256/.372/.372 | −2.454% |
| Global TC only (launch off) | 2.5630 | 9.4008 | 252.70 | 0.0534 | 0.0237 | 0.00 | 0 | .256/.372/.372 | −2.454% |
| Per-wheel PI TC (launch off) | 2.5644 | 9.4023 | 252.70 | 0.0534 | 0.0237 | 0.0667 | 2 | .256/.372/.372 | −2.454% |
| Per-wheel TC + rear TV (launch off) | 2.5644 | 9.4023 | 252.70 | 0.0534 | 0.0237 | 0.0667 | 2 | .256/.372/.372 | −2.454% |

Per-wheel TC preserves dry 0–100/400 m within 0.05%/0.02%; on dry straight the production launch envelope and per-wheel capacity caps keep slip at ~0.053, so TC barely intervenes (cut 0.067, 2 events) and the global/per-wheel/TV choices are identical.

### 6.2 Split-μ launch (left dry / right wet or kerb, lateral 4-wheel model, 4 s)

| Surface / mode | 0–100 s | Speed @4 s km/h | Per-wheel peak slip FL/FR/RL/RR | Drive yaw moment max Nm | Yaw rate max rad/s | Sideslip max rad | Lateral offset m | Energy share F/RL/RR | ΔSOC |
|---|---:|---:|---|---:|---:|---:|---:|---|---:|
| wet, ProductionGT launch | 2.7935 | 142.6 | .042/.065/.330/.303 | 2367 | 0.0407 | 0.0048 | 5.07 | .264/.401/.334 | −0.745% |
| wet, global TC only | 2.8601 | 140.4 | .042/.066/2.0/2.0 | 2345 | 0.0554 | 0.0286 | 5.04 | .253/.408/.339 | −0.754% |
| wet, per-wheel TC only | **2.7946** | 142.5 | .042/.066/.365/1.467 | 5794 | 0.0407 | 0.0048 | 5.13 | .264/.401/.334 | −0.745% |
| wet, per-wheel TC + rear TV | 2.8469 | 140.3 | .042/.066/.365/1.637 | 5597 | **0.0307** | **0.0034** | **3.94** | .269/.390/.341 | −0.721% |
| kerb, ProductionGT launch | 2.6289 | 149.7 | .042/.046/.335/.198 | 1100 | 0.0105 | 0.0011 | 1.32 | .251/.379/.371 | −0.817% |
| kerb, global TC only | 2.6719 | 148.4 | .042/.046/2.0/2.0 | 1076 | 0.0257 | 0.0128 | 1.38 | .242/.383/.375 | −0.833% |
| kerb, per-wheel TC only | **2.6243** | 149.8 | .042/.046/.370/.248 | 1096 | 0.0105 | 0.0010 | 1.30 | .251/.379/.371 | −0.819% |

Per-wheel TC: wet −2.3% to 100 km/h, kerb −1.8%; less yaw and cleaner slip control. Rear TV trades 1.9% of 0–100 time on wet for −25% yaw rate and −23% lateral drift. Note the production launch control's slip-cut law saturates at 0.60 on both rear wheels during the initial transient, which is why production-launch and per-wheel-TC-only wet times are nearly identical until launch ends; the benefit appears when launch cuts are replaced or TC is isolated.

### 6.3 Corner exit and TV authority sweep

| Mode | Final km/h | Lat g window | Max sideslip rad | Max yaw rad/s | Window yaw error | TV request max Nm | Drive yaw moment max Nm | Lateral offset m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| global | 122.26 | 1.025 | 0.0396 | 0.360 | −0.0452 | 0 | 2689 | 22.68 |
| perwheel | 122.26 | 1.025 | 0.0396 | 0.360 | −0.0452 | 0 | 2689 | 22.68 |
| perwheel + TV | 122.61 | 1.007 | 0.0399 | 0.361 | −0.0403 | 1800 | 2690 | 22.43 |

Open-loop TV authority sweep on the same corner exit (perwheel TC, ESC off, extra yaw request added to rear motor bias):

| Requested extra yaw Nm | Drive yaw moment max / avg Nm | Window yaw rad/s | Lateral offset m | Final heading rad | Final km/h |
|---:|---|---:|---:|---:|---:|
| −1200 | 2689 / 1407 | 0.3445 | 22.02 | 0.735 | 122.6 |
| 0 | 2688 / 1829 | 0.3494 | 22.68 | 0.757 | 122.3 |
| +1200 | 2688 / 2007 | 0.3495 | 23.03 | 0.765 | 122.3 |

At full throttle in a steady corner the rear motors are capacity-limited, so a ±1,200 Nm request changes average realized drive yaw moment by only **~600 Nm total (≈±300 Nm)**, or ~25% of the command, and barely changes yaw rate (±0.0025 rad/s). TV is an effective *stability/balance trim* on split-μ launch but not a large yaw authority on a dry, fully saturated corner exit.

### 6.4 Coast / regen energy distribution

Coast 0.5 s at 100 km/h then 0.25 brake for 3 s (full DOF, dry):

| Quantity | Global / perwheel+TV (identical) |
|---|---:|
| Final speed / distance | 32.68 km/h / 68.71 m |
| Regenerated mechanical energy | 411.3 kJ |
| DC energy recovered (0.80 eff) | 323.0 kJ |
| ΔSOC | +0.099% |
| Per-motor regen front / RL / RR | 54.27 / 29.99 / 29.99 Wh |
| Per-motor regen share | **47.5% / 26.3% / 26.3%** |

The front motor receives 47.5% of recovered energy even though its power share is 25.3%, because light pedal braking biases brake torque 66.8% front (controller caps regen at 65% of total brake torque per wheel, so front is availability-limited while rear is brake-torque-limited). TC/TV modes do not alter coast/regen at all (no drive demand; the perwheel_tv run is copied from the identical global run). Regen yaw-moment potential from `AvailableRegenForceN` at SOC 0.96: per-wheel available force front 1,814 N / rear 5,353 N at 50–100 km/h, total 14,332 N, and max one-sided rear regen-difference yaw moment **4,550 Nm** at 100 km/h (2,286 Nm at 200 km/h) — currently unused; usable as a future regen-vectoring aid if split rear regen is enabled.

### 6.5 ESC brake-delta allocation and drive cut

`EscMaxYawMomentNm` = 900 Nm for ProductionGT; requested moment and commanded brake yaw moment (`ESC cmd` = moment from applied brake-delta torques / R):

| Scenario | Mode | Max sideslip rad | Max yaw rad/s | Window yaw error | ESC request max Nm | ESC cmd max Nm | Max wheel delta Nm (FL/FR/RL/RR) | Drive cut max |
|---|---|---:|---:|---:|---:|---:|---|---:|
| understeer_power | off | 0.128 | 0.705 | 0.2546 | 0 | 0 | 0/0/0/0 | 0.105 |
| understeer_power | production | 0.128 | 0.705 | 0.2520 | 197.7 | 98.9 | 5.2/22.4/4.3/18.3 | 0.105 |
| understeer_power | production_on (.75) | 0.128 | 0.705 | 0.2491 | 423.7 | 211.9 | 11.3/48.0/9.2/39.3 | 0.186 |
| understeer_power | constrained (.35) | 0.128 | 0.705 | 0.2494 | 197.7 | **197.7** | 5.3/22.4/4.3/18.3 | 0.105 |
| understeer_power | constrained_on (.75) | 0.128 | 0.706 | 0.2436 | 423.7 | **423.7** | 11.4/48.0/9.3/39.3 | 0.187 |
| understeer_power | constrained_strong* | 0.129 | 0.710 | 0.2180 | 1506.6 | 1506.6 | 34.7/170.6/28.4/139.6 | 0.251 |
| oversteer_power | off | 0.2694 | 1.070 | −0.4565 | 0 | 0 | 0/0/0/0 | 0.296 |
| oversteer_power | production | 0.2646 | 1.059 | −0.4511 | 662.8 | 331.4 | 75.1/7.0/61.4/5.7 | 0.287 |
| oversteer_power | production_on | 0.2593 | 1.048 | −0.4451 | 900.0 | 450.0 | 101.9/15.0/83.4/12.3 | 0.277 |
| oversteer_power | constrained | 0.2598 | 1.049 | −0.4458 | 641.8 | 641.8 | 72.7/7.0/59.5/5.7 | 0.278 |
| oversteer_power | constrained_on | 0.2495 | 1.027 | −0.4340 | 900.0 | 900.0 | 101.9/15.0/83.4/12.3 | 0.263 |
| oversteer_power | constrained_strong* | 0.2078 | 0.945 | −0.3840 | 1800.0 | 1800.0 | 203.8/53.4/166.8/43.7 | 0.350 |
| understeer_brake (ABS active) | off | 0.1058 | 0.809 | −0.3403 | 0 | 0 | 0/0/0/0 | 0 |
| understeer_brake | production | 0.1058 | 0.808 | −0.3403 | 155.5 | 77.7 | 17.6/14.0/14.4/11.4 | 0.050 |
| understeer_brake | constrained | 0.1058 | 0.809 | −0.3403 | 155.6 | 123.2 | 17.6/14.0/14.4/11.4 | 0.050 |
| understeer_brake | constrained_strong* | 0.1061 | 0.810 | −0.3406 | 1154.6 | 938.9 | 130.7/106.3/107.0/87.0 | 0.145 |

\*`constrained_strong` is a study profile: EscLevel 1.0, yaw gain 2,400 Nm/(rad/s), sideslip gain 4,000 Nm/rad, max yaw 1,800 Nm, constrained allocator; not a production default. Production ESC brake command is ~50% of its own requested moment because `TorqueDelta = ForceDelta·0.35` with R=0.35 m and front/rear shares sum to 1; the constrained allocator uses `TorqueDelta = ForceDelta·R`, delivering 100% when headroom exists. Under ABS braking, headroom shrinks: constrained command is 123.2 of 155.6 Nm at level .35 and 938.9 of 1,154.6 Nm at strong. Peak disc proxy temperature in all ESC cases stayed ≤45.7 °C, so thermal was not the binding constraint; ABS/capacity was.

## 7. Experiment 3 — multi-level ABS / TC / ESC / launch / EBD mode maps

### 7.1 ABS modes (100–0, full DOF, dry/wet)

| Mode | Dry m | Dry time s | Dry slip | Dry cycles | Wet m | Wet time s | Wet slip | Wet cycles | Duty (both) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Off | 32.388 | 2.341 | 1.000 (locked 1.894 s) | 0 | 42.438 | 3.068 | 1.000 (locked 2.497 s) | 0 | 0 |
| Weak (target .12, FB7, release30) | 29.185 | 2.180 | 0.469 | 77 | **36.086** | 2.624 | 0.456 | 5 | 1.0 |
| **Default (production: target .10, FB10, release35)** | **27.366** | **1.990** | **0.170** | **12** | **36.423** | **2.653** | **0.373** | **5** | 1.0 |
| Strong (target .09, FB14, release45) | **27.343** | **1.989** | **0.147** | **9** | 37.330 | 2.719 | 0.265 | 6 | 1.0 |

Weak dry is +6.6% longer with 77 cycles (poor dry stability); Weak wet is 0.9% shorter but at much higher slip (0.456 vs 0.373). Strong dry is 0.1% shorter with lower slip/cycles; Strong wet is 2.5% longer. Default is the most balanced dry/wet compromise and is the calibrated baseline.

### 7.2 TC modes (launch control off to isolate TC, full DOF)

| Mode | Dry 0–100 s | Dry 400 m s | Dry slip | Dry TC cut max | Wet 0–100 s | Wet slip | Wet TC cut max | Wet TC events |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Off | 2.5630 | 9.4008 | 0.0534 | 0 | 3.4252 | 2.000 | 0 | 0 |
| Weak (.15/.13/.60, slew10/4) | 2.5630 | — | 0.0534 | 0 | 3.1494 | 0.0665 | 0.60 | 2 |
| **Default (.25/.11/.60, slew12/5)** | **2.5630** | **9.4008** | **0.0534** | 0 | **3.1465** | **0.0665** | **0.60** | **2** |
| Strong (.60/.10/.75, slew16/6) | 2.5630 | 9.4008 | 0.0534 | 0 | 3.1572 | 0.0665 | 0.75 | 2 |
| WetMap (.50, target dry .11/wet .085/kerb .075/grass .12) | 2.5630 | — | 0.0534 | 0 | 3.1572 | 0.0665 | 0.75 | 2 |

Dry is insensitive to TC mode because the launch envelope caps demand at the road traction curve and the calibrated peak slip 0.10 is below target 0.11; on wet, TC cuts 0.60 immediately after the start and saves **0.279 s (8.1%)** over Off while removing the 2.0-slip spin-up. Strong/WetMap cut harder (0.75) and are 0.3% slower than Default on wet. Production Default is recommended; WetMap is not justified as a default on these numbers.

### 7.3 ESC modes (oversteer rear grip scale 0.76 at 22 m/s; understeer at 27 m/s, steer 0.11)

| Mode | Oversteer max sideslip rad | Oversteer yaw rad/s | Oversteer window yaw error | Oversteer ESC request Nm | Understeer window yaw error | Understeer ESC request Nm | Final km/h (over/under) |
|---|---:|---:|---:|---:|---:|---:|---|
| Off (0) | 0.2694 | 1.070 | −0.4565 | 0 | 0.2546 | 0 | 100.6 / 102.7 |
| **Sport/Default (.35)** | **0.2646** | **1.059** | **−0.4511** | **662.8** | **0.2520** | **197.7** | **100.5 / 102.5** |
| On (.75) | 0.2593 | 1.048 | −0.4451 | 900.0 | 0.2491 | 423.7 | 100.4 / 102.2 |

ESC intervention is subtle by design: sideslip reduction is 1.8% at Sport and 3.7% at On in this severe case. The recorded drive_cut_max (0.296 Off, 0.287 Sport, 0.277 On) is dominated by the TC/launch slip cut; the ESC-specific drive cut is folded into the same per-wheel output. The constrained_strong result in section 6.5 shows the potential of a stronger On/Competition mode (sideslip 0.2078 rad, -22.9% vs Off; yaw 1.070 to 0.945 rad/s) if the owner wants a more arcade/wet-capable ESC map.

### 7.4 Launch modes (dry/wet/grass 0–100 and dry 400 m, full DOF)

| Mode (level/initial/ramp/abort slip/abort s) | Dry 0–100 s | Dry 400 m s | Dry slip | Wet 0–100 s | Wet aborts | Grass 0–100 s | Grass aborts | Grass max slip |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Off (launch off, TC on) | 2.5630 | 9.4008 | 0.0534 | 3.1465 | 0 | — | — | — |
| Soft (.5/.70/.8/.35/.08) | 2.6832 | 9.5182 | 0.0534 | 3.1356 | 0 | **5.93** | 0 | 0.055 |
| **Default ProductionGT (1/1.0/.5/.45/.15)** | **2.5738** | **9.4117** | **0.0534** | **3.0889** | **0** | no (81.6 km/h @7 s) | **1** | **2.000** |
| Aggressive (1/1.0/.2/.55/.20) | 2.5738 | 9.4117 | 0.0534 | 3.0889 | 0 | — | — | — |
| WetTuned (.8/.50/.8/.28/.08) | 2.7642 | 9.5984 | 0.0534 | 3.2068 | 0 | **5.97** | 0 | 0.055 |
| Staged pre-stage (brake held 0.6 s) | 3.2183 (incl. 0.6 s hold) | 10.0561 | 0.0534 | — | — | — | — | — |

Findings: ProductionGT `InitialScale=1.0` makes the ramp neutral, so Default and Aggressive are identical; Soft/WetTuned slow dry launch by 4.2%/7.4%. Default/WetTuned wet launches do not abort because launch slip cuts hold slip near target. On grass (μ≈0.41 of dry), Default exceeds abort slip 0.45 and aborts once, yet the fallback TC leaves the car spinning (peak moving slip 2.0, 81.6 km/h after 7 s), whereas Soft/WetTuned avoid abort and reach 100 km/h in 5.93/5.97 s with slip 0.055. A surface-aware abort/target map is therefore recommended if grass/off-track launches matter; keep the dry default neutral to preserve baseline. Staged pre-stage adds the 0.6 s hold to 0–100 time; subtracting the hold gives 2.618 s (still slower than 2.574 s because brake release lag ~0.07 s delays launch), so pre-stage is not recommended as a default.

### 7.5 EBD modes (100–0, full DOF)

| Mode | Dry m | Wet m | Split-wet m | Split-wet yaw rad/s | Split-wet lateral m | Dry cycles | EBD share range dry / wet |
|---|---:|---:|---:|---:|---:|---:|---|
| Off (fixed .668) | 27.362 | 36.425 | 34.501 | 0.1276 | 2.292 | 12 | .668 / .668 |
| **Default** | **27.366** | **36.423** | **34.499** | **0.1276** | **2.292** | **12** | **.643–.714 / .603–.660** |
| Front-biased (.72, .62–.80) | 27.373 | 36.384 | 34.467 | 0.1273 | 2.270 | 11 | .659–.714 / .620–.712 |
| Rear-biased (.60, .50–.68) | 27.404 | 36.460 | 34.523 | 0.1276 | 2.296 | 12 | .583–.680 / .575–.657 |
| Per-wheel | 27.366 | 36.423 | **34.414** | **0.1262** | **2.206** | 12 | .643–.714 / .603–.660 |

EBD has small effects on straight stops because ABS already caps each wheel at capacity. Dynamic EBD moves the front share from 0.668 to ~0.707 dry / 0.655 wet; front-bias slightly helps wet/split, rear-bias hurts slightly. Per-wheel EBD is the only variant that improves split-μ (distance −0.09 m, lateral drift −0.086 m) with no straight-line penalty; keep Default to preserve calibration and expose per-wheel EBD as an optional race/wet variant.

### 7.6 Compact mode comparison and recommended default map

| Group / mode | Dry 100–0 m | Wet 100–0 m | Dry 0–100 s | Wet 0–100 s | Corner/oversteer slip or yaw | Notes |
|---|---:|---:|---:|---:|---|---|
| ABS Off | 32.39 | 42.44 | — | — | lock 1.89 / 2.50 s | not recommended |
| ABS Weak | 29.19 | 36.09 | — | — | dry slip 0.469, 77 cycles | reject dry |
| **ABS Default** | **27.37** | **36.42** | — | — | slip .170/.373, cycles 12/5 | **keep calibrated default** |
| ABS Strong | 27.34 | 37.33 | — | — | slip .147/.265, cycles 9/6 | optional wet-stability trade |
| TC Off | — | — | 2.563 | 3.425 | wet slip 2.0 | reject low-μ |
| TC Weak | — | — | 2.563 | 3.149 | slip .0665, cut .60 | safe conservative |
| **TC Default** | — | — | **2.563** | **3.147** | slip .0665, cut .60 | **keep calibrated default** |
| TC Strong / WetMap | — | — | 2.563 | 3.157 | cut .75 | no default benefit measured |
| ESC Off | — | — | — | — | oversteer slip .2694 | baseline freedom |
| **ESC Sport (.35)** | — | — | — | — | oversteer slip .2646, yaw err −.451 | **keep calibrated default** |
| ESC On (.75) | — | — | — | — | oversteer slip .2593, yaw err −.445 | optional stability mode |
| Launch Off | — | — | 2.563 | 3.147 | — | no launch ramp |
| Launch Soft | — | — | 2.683 | 3.136 | grass 5.93 s, no abort | optional wet/grass |
| **Launch Default** | — | — | **2.574** | **3.089** | grass abort → 81.6 kph | **keep calibrated default** |
| Launch WetTuned | — | — | 2.764 | 3.207 | grass 5.97 s, no abort | optional grass/wet map |
| EBD Off | 27.362 | 36.425 | — | — | split 34.501, lat 2.292 | — |
| **EBD Default** | **27.366** | **36.423** | — | — | split 34.499, lat 2.292 | **keep calibrated default** |
| EBD Per-wheel | 27.366 | 36.423 | — | — | split 34.414, lat 2.206 | optional race/wet |

Recommended default map preserves current production values: **TC .25 / target .11 / max cut .60 / slew 12 & 5; ESC .35 with ProductionGT gains; Vector .30; Launch level 1 / initial 1.0 / ramp .5 s / abort .45 over .15 s; ABS target .10 / low .088 / high .135 / apply 5 / release 35 / FF 1 / FB 10 / HSR .008 / split gain .15; EBD base .668 / range .55–.76 / slew 8.** Surface maps, per-wheel EBD, stronger ESC and launch pre-stage should be opt-in modes only.

## 8. Experiment 4 — surface/weather, mixed-surface blending, sensor/actuator realism

### 8.1 Surface μ and rolling tables (extracted)

| Surface | Tire μ dry (RaceSlickGT3) | Brake μ scale dry | Brake μ scale wet (100 km/h) | Brake μ scale wet (300 km/h) | Rolling dry | Relax scale | Hydroplaning wet @300 km/h |
|---|---:|---:|---:|---:|---:|---:|---|
| Dry | 1.440 | 1.000 | 0.791 | 0.791 | 0.013 | 1.00 | no |
| Wet | 1.086 | 0.754 | 0.641 | 0.490 | 0.016 | 1.15 | yes (`true`) |
| Kerb | 1.275 | 0.885 | 0.814 | 0.814 | 0.015 | 0.85 | no |
| Grass | 0.590 | 0.410 | 0.287 | 0.287 | 0.045 | 1.35 | no |
| Gravel | 0.708 | 0.492 | 0.344 | 0.344 | 0.060 | 1.50 | no |

### 8.2 Surface and mixed-surface 100–0 stops (full DOF, dry ABS/EBD defaults)

| Case | Distance m | Time s | Avg g | Moving peak slip | ABS cycles | Note |
|---|---:|---:|---:|---:|---:|---|
| Dry | 27.366 | 1.990 | 1.437 | 0.170 | 12 | reference |
| Wet | 36.423 | 2.653 | 1.080 | 0.373 | 5 | +33.1% distance |
| Kerb | 30.779 | 2.241 | 1.278 | 0.242 | 6 | +12.5% |
| Grass | 65.268 | 4.748 | 0.603 | 0.706 | 3 | +138.5% |
| Gravel | 54.531 | 3.962 | 0.721 | 0.641 | 3 | +99.3% |
| Dry, wetness 0.5 | 30.433 | 2.216 | 1.292 | 0.234 | 6 | +11.2% |
| 50/50 dry/kerb, **blended** | **28.935** | 2.106 | 1.359 | 0.195 | 6 | between bounds |
| 50/50 dry/kerb, dominant dry | 27.366 | 1.990 | 1.437 | 0.170 | 12 | −5.4% vs blend |
| 50/50 dry/kerb, dominant kerb | 30.779 | 2.241 | 1.278 | 0.242 | 6 | +6.4% vs blend |
| 50/50 dry/grass, **blended** | **38.486** | 2.800 | 1.022 | 0.442 | 5 | linear area μ |
| 50/50 dry/grass, dominant dry | 27.366 | 1.990 | 1.437 | 0.170 | 12 | −28.9% vs blend |
| 50/50 dry/grass, dominant grass | 65.268 | 4.748 | 0.603 | 0.706 | 3 | +69.6% vs blend |

Mixed-surface recommendation: with 50 cm-scale footprint fractions, use linear area blending of μ, rolling and relaxation scale. Dominant-surface selection biases stopping distance by −5% to −29% (toward high grip) or +6% to +70% (toward low grip) depending on the tie-break/dominant wheel, which is unacceptable for a consistent physics contract; blending is O(1) per wheel and matches the per-sample fraction data already produced by Step 2.

### 8.3 Split-μ braking (100–0, full DOF, lateral 4-wheel model)

| Case | Distance m | Time s | Max yaw rad/s | Max sideslip rad | Lateral offset m | ABS cycles FL/FR/RL/RR | Locked s | EBD range |
|---|---:|---:|---:|---:|---:|---|---:|---|
| Dry/wet ABS on | 34.499 | 2.495 | **0.128** | **0.040** | 2.29 | 8/5/4/3 | 0 | .642–.690 |
| Dry/wet ABS off | 37.844 | 2.823 | **1.039** | **1.426** | 1.85 | 0/0/0/0 | **2.305** | .550–.760 |
| Dry/wet EBD off | 34.501 | 2.495 | 0.128 | 0.040 | 2.29 | 8/5/6/3 | 0 | .668 |
| Dry/kerb ABS on | 30.323 | 2.199 | 0.062 | 0.022 | 0.81 | 7/4/4/4 | 0 | .643–.700 |
| Dry/kerb ABS off | 34.513 | 2.599 | 0.536 | 1.246 | 1.21 | 0/0/0/0 | 2.030 | .550–.760 |
| Dry/grass ABS on | 49.441 | 3.659 | 0.301 | 0.083 | 12.60 | 9/3/4/3 | 0 | .550–.760 |

ABS is the dominant stability mechanism on split μ: with ABS off the low-grip side locks for 2.0–2.3 s, sideslip reaches 1.25–1.43 rad (70–82°) and yaw rate 0.54–1.04 rad/s; ABS on keeps yaw ≤0.30 rad/s even dry/grass. EBD changes are small because ABS already limits each wheel; per-wheel EBD is the best EBD variant on split μ (distance −0.09 m and lateral drift −0.086 m).

### 8.4 ABS/TC speed and surface gain schedules

| Config | 100–0 dry | 100–0 wet | 100–0 kerb | 100–0 grass | 300–100 dry | 300–100 wet | 0–100 dry | 0–100 wet |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| **Production baseline** | 27.366 | 36.424 | 30.779 | 65.269 | 187.772 | **246.918** | 2.574 | 3.089 |
| No high-speed schedule (HSR 0) | 27.366 | 36.424 | 30.779 | 65.269 | 187.691 | **245.408** | 2.574 | 3.089 |
| Surface-scheduled* | 27.366 | **37.290** | **31.402** | 65.252 | 187.831 | **254.328** | **2.567** | 3.093 |

\*surface schedule: ABS target dry .10/wet .09/kerb .085/grass .11, HSR .012; TC level .50, target dry .11/wet .085/kerb .075/grass .12, max cut .75, slew 16/6. Production high-speed reduction costs +0.61% wet 300–100 distance (246.92 vs 245.41 m) and +0.04% dry (187.77 vs 187.69 m); it slows slip/improves high-speed margin slightly (max slip dry 0.115 vs 0.129). The surface-scheduled conservative map adds +2.4% wet, +2.0% kerb and +3.0% wet 300–100 distance without reducing ABS cycles, and only improves dry 0–100 by 0.25%; it is not recommended as a default (only as a wet/amateur opt-in). Keep the current speed schedule fixed to the production values.

### 8.5 Sensor quantisation, noise, latency and hydraulic update rate

100–0 dry stop (full DOF, exact = 27.366 m / 12 cycles):

| Case | Distance m | Δ vs exact | Time s | Moving peak slip | ABS cycles max | ABS scale min | Locked s |
|---|---:|---:|---:|---:|---:|---:|---:|
| Exact baseline | 27.366 | 0% | 1.990 | 0.170 | 12 | 0.328 | 0 |
| 100 Hz CAN command hold | 27.719 | +1.29% | 2.003 | 0.369 | 11 | 0.316 | 0 |
| 50 Hz pump-like hold | **30.673** | **+12.09%** | 2.277 | 1.000 | 53 | 0.284 | 0.005 |
| 1-tick (1.04 ms) slip latency | **29.097** | **+6.32%** | 2.164 | 0.391 | 82 | 0.245 | 0 |
| 2-tick (2.08 ms) latency | 29.906 | +9.28% | 2.238 | 0.501 | 86 | 0.240 | 0 |
| 5-tick (5.21 ms) latency | 30.818 | +12.62% | 2.300 | 0.697 | 74 | 0.232 | 0 |
| 0.005 slip quantisation | 27.369 | +0.01% | 1.990 | 0.170 | 15 | 0.328 | 0 |
| 0.005 slip noise | 27.429 | +0.23% | 1.993 | 0.272 | 52 | 0.312 | 0 |
| 20 ms pressure lag | **32.643** | **+19.28%** | 2.394 | 0.918 | 54 | 0.235 | 0 |
| Combined 100 Hz + lat1 + quant + noise + 20 ms lag | **32.642** | **+19.28%** | 2.403 | 1.000 | 42 | 0.266 | 0.005 |

Launch 0–100 (dry, ProductionGT launch; exact 2.5738 s) and TC wet launch (launch off; exact 3.1465 s):

| Sensor/rate case | Dry launch 0–100 s | Dry peak slip | Dry drive-cut mean | Wet TC 0–100 s | Wet TC slip | Wet TC cut max / events |
|---|---:|---:|---:|---:|---:|---|
| Baseline | 2.5738 | 0.0534 | 0.600 | 3.1465 | 0.0665 | 0.60 / 2 |
| 100 Hz CAN hold | 2.5752 | 0.0534 | 0.593 | — | — | — |
| 50 Hz hold | 2.5630 | 0.0534 | 0.000 | 3.1497 | 0.0665 | 0.60 / 2 |
| 1-tick latency (+quant+noise in wet TC) | 2.5709 | 0.0534 | 0.507 | 3.1477 | 0.0665 | 0.60 / 2 |
| quant + noise | 2.5739 | 0.0534 | 0.315 | — | — | — |
| Combined 100 Hz + lat1 + quant + noise + 20 ms lag | 2.5761 | 0.0534 | 0.600 | 3.1466 | 0.0665 | 0.60 / 2 |

Interpretation: the production ABS targets slip 0.10 with fast release (35/s) and feed-forward capacity ratio; adding 1–2 ms slip delay or 20 ms brake torque lag causes repeated deep releases/lock excursions and lengthens 100–0 by **6–19%**. 100 Hz CAN command hold costs only +1.3%, and 240 Hz control would be near-exact (see Exp 5: 240 Hz 27.43 m, +0.23%). Quantisation 0.005 and noise 0.005 change distance ≤0.23% but increase cycle counts (12→15/52). TC/launch are robust: dry 0–100 varies ≤0.5% and wet TC ≤0.1% because slip is already limited by the torque cap/launch envelope near target. Recommended sensor/actuator model: keep the inner 960 Hz physics tick; model wheel-speed measurement quantisation (0.005 slip) and modest noise (0.005) plus a **≤1 tick latency** and a **≤5 ms first-order hydraulic lag** if ABS calibration will be re-tuned; do not introduce 20 ms lag or 50 Hz torque hold on top of the current ABS gains, and keep TC at 100 Hz or inner rate (no material effect).

## 9. Experiment 5 — determinism and rate sensitivity

### 9.1 Inner-rate sensitivity (errors vs 1/1920 s reference)

| Model / maneuver | 240 Hz | 480 Hz | 960 Hz | 1920 Hz | Max err 240–960 | Finite |
|---|---:|---:|---:|---:|---:|---|
| QS, 100–0 | 27.183 (−0.07%) | 27.193 (−0.03%) | 27.206 (+0.02%) | 27.201 | 0.07% | all |
| QS, ABS-off lockup | 26.980 (−0.21%) | 27.011 (−0.10%) | 27.027 (−0.04%) | 27.038 | 0.21% | all |
| QS, 0–100 | 2.3770 (−0.05%) | 2.3777 (−0.03%) | 2.3781 (−0.01%) | 2.3783 | 0.05% | all |
| QS, corner exit final km/h | 111.74 (+0.13%) | 111.67 (+0.06%) | 111.63 (+0.02%) | 111.60 | 0.13% | all |
| Full DOF, 100–0 | 27.482 (+0.21%) | 27.323 (−0.37%) | 27.367 (−0.22%) | 27.426 | 0.37% | all |
| Full DOF, ABS-off lockup | 32.383 (−0.02%) | 32.388 (−0.01%) | 32.388 (−0.01%) | 32.391 | 0.02% | all |
| Full DOF, 0–100 | **3.044 (+22.20%)** | **2.719 (+9.15%)** | **2.574 (+3.33%)** | 2.491 | 22.2% | all |
| Full DOF, corner exit final km/h | 103.26 (−2.73%) | 104.92 (−1.16%) | 105.75 (−0.38%) | 106.15 | 2.73% | all |

QS is essentially rate-insensitive across 240–1920 Hz because its slip-target relaxation is an exact exponential and no wheel state exists. Full DOF braking/lockup are stable thanks to the backward-Euler damping, but **DOF launch is not converged at 960 Hz**: the discrete launch/TC cut reacts to slip once per step, and at low rate the wheel spins further before the cut arrives (3.044 s at 240 Hz vs 2.491 s at 1920 Hz). DOF corner exit speed has a similar 2.7% rate sensitivity at 240 Hz, shrinking to 0.38% at 960 Hz. For production, 1/960 s is acceptable for DOF braking and near-acceptable for DOF cornering, but if full DOF drive torque is introduced, either raise the wheel/TC substep to 1920 Hz, use a slip-target controller with continuous/feed-forward cut, or use the hybrid observer for the force layer.

### 9.2 Frame-rate determinism (2 s combined launch + brake + 0.02 rad steer, 1,920 inner ticks)

| Outer cadence | Frames | Inner ticks | Digest | Matches 30 Hz | Max final-state diff |
|---|---:|---:|---|---:|---:|
| 30 Hz | 60 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 60 Hz | 120 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 120 Hz | 240 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 240 Hz | 480 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| Irregular ticks `[1,7,23,4,31,2,11,50,3,19]` | 128 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 57 Hz accumulator | 114 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 75 Hz accumulator | 150 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| 144 Hz accumulator | 288 | 1,920 | `0xc16dc55b88d00c4c` | yes | 0.0 |
| Repeat 120 Hz | 240 | 1,920 | `0xc16dc55b88d00c4c` | yes | — |
| Minus one tick (1,919) | 239 | 1,919 | `0xf1c486a6f06638cf` | differs | — |
| Frame-sampled 30 Hz | 60 | 1,920 | `0x90c06e2ae14cc8d3` | no | final vx 2.604 m/s, 13.60 m |
| Frame-sampled 60 Hz | 120 | 1,920 | `0x4ce17a50a022e0a3` | no | final vx 2.176 m/s, 13.28 m |
| Frame-sampled 120 Hz | 240 | 1,920 | `0x598d7996210a02c2` | no | final vx 1.963 m/s, 13.12 m |
| Frame-sampled 240 Hz | 480 | 1,920 | `0x2cb39f6016acca50` | no | final vx 1.865 m/s, 13.04 m |

Tick-indexed inputs give bit-identical state/digest across every outer cadence including irregular and prime-rate accumulators, while frame-sampled controls diverge (a 0.02 rad steer/brake transition placed at tick 1,153 lands in different frames at different rates). This confirms the Step 1/Step 2 determinism contract applies unchanged to the wheel/assist prototype.

### 9.3 Assist-controller update-rate stability (physics at 1/960 s, controller updated at 30–960 Hz)

| Controller rate | Brake 100–0 m | Brake cycles | Brake peak slip | ABS scale p2p | Locked s | Launch final km/h (0–3 s) | Wet TC final km/h @2.5 s | Wet TC slip | Split launch yaw rad/s | Corner exit sideslip rad | Finite |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| 30 Hz | **31.626** | 38 | 1.000 | 0.744 | 0.035 | 117.05 | 78.18 | 0.0657 | 0.0407 | 0.0341 | yes |
| 60 Hz | **30.481** | 51 | 0.864 | 0.735 | 0 | 117.05 | 78.33 | 0.0657 | 0.0407 | 0.0341 | yes |
| 120 Hz | 27.501 | 13 | 0.314 | 0.402 | 0 | 116.36 | 78.24 | 0.0657 | 0.0407 | 0.0341 | yes |
| 240 Hz | 27.429 | 13 | 0.209 | 0.393 | 0 | 116.39 | 78.29 | 0.0657 | 0.0407 | 0.0341 | yes |
| 960 Hz | 27.367 | 12 | 0.170 | 0.393 | 0 | 116.63 | 78.27 | 0.0657 | 0.0407 | 0.0341 | yes |

Wet TC is stable across 30–960 Hz: final speed at 2.5 s is 78.18–78.33 km/h, moving slip 0.0657, cut 0.60, two events, zero window cut peak-to-peak; separate 100 km/h wet TC runs in Exp 4 were 3.1465–3.1497 s (≤0.1%). All controller-rate cases are finite and bounded — no limit-cycle explosion — but **ABS at 30–60 Hz is materially degraded** (+15.6% / +11.4% distance, 38/51 cycles, 0.74 scale peak-to-peak). **120–240 Hz** is within +0.5% / +0.23%; 960 Hz has the lowest distance and cycles. Launch timing is almost insensitive to assist update rate (≤0.4%), and split-launch yaw/corner sideslip are unchanged in this maneuver.

## 10. Alternatives comparison (with numbers)

| Alternative | Baseline fidelity (distance/time) | Lockup / combined-slip fidelity | Stability / rate | Cost | Verdict for UnrealTour |
|---|---|---|---|---|---|
| **QS request/capacity + relaxation (current)** | Validated −0.17..+1.84% active, −0.23..+0.25% compat | Cannot lock: ABS-off stays 27.03 m / slip 0.10; 91.5% lateral at peak brake vs DOF 42.9% | 240–1920 Hz ≤0.07–0.21%; deterministic | Cheapest, no ω state | Keep as calibrated baseline/rollback; insufficient for ABS-off, wheelspin, lockup steering loss |
| **Full wheel DOF** | ABS-on 100–0 +0.59%, 200–0 +0.08%, 300–100 +0.04%; launch 0–100 **+8.2%**, 400 m +1.7% | Correct: 32.39 m lockup (+19.8%), sliding slip 1.0, recovery 0.026 s, 42.9% lateral at peak | Braking 240–1920 ≤0.37%; **launch 240 Hz +22.2%, 960 Hz +3.3% vs 1920**; corner 240 Hz −2.7% | 1.0–1.1× Python step cost; adds wheel state + TC/launch retune | Good physics reference; do not switch straight-line force to full DOF without retuning launch/TC and resolution |
| **Hybrid observer β=0.10** | 100–200–300–0–100–400 m within **1.06%** of QS; 27.49/103.10/187.6/2.376/9.174 | Physical ω/ABS cycles 14; lockup not captured without override (27.48 m) | ABS chatter at 1920 Hz (64 cycles, 28.48 m, −3.4% vs 960); 240–960 ±4.6% vs 1920 | 1.09× Python step cost; no C++ complexity | **Recommended transition design** if wheel ω is added in Step 4 |
| **Hybrid lock-aware β=0.10** | Same baseline ≤1.5% (27.51/103.12/187.6/2.376) | ABS-off **32.32 vs DOF 32.39 m (−0.2%)**, lock 1.891 s, recovery 0.028 s; normal ABS unchanged | Same 1920 chatter; latch/hysteresis needed above 960 Hz | ~1.11× | Recommended observer with rate guard/hysteresis |
| **Per-wheel/per-motor TC (PI)** | Dry 0–100/400 m preserved within 0.05%/0.02%; split wet **−2.3%**, split kerb **−1.8%** | TC cut per wheel; wet TC Off 3.425 s vs 3.147 s Default (−8.1%) | Bounded 30–960 Hz; wet TC 3.1465–3.1497 s, no chatter | Low; maps to existing `TourDrivetrain` TC PI | **Adopt** for split-μ/low-μ; keep ProductionGT TC/launch default maps |
| **Rear-axle TV (closed loop, max 1,800 Nm)** | Dry launch identical; split wet +1.9% 0–100; corner exit ≤±300 Nm realized avg (capacity-limited) | Improves split-wet yaw −25%, lateral −23% | Bounded; no chatter | Low; uses independent rear motors already present | **Adopt as stability trim** (split/wet/ESC); not as corner-exit pace tool |
| **Constrained ESC per-wheel brake allocator** | No straight-line change; delivers 100% request vs production 50%; ABS-limited 123/156 Nm in threshold braking | Thermal not binding in single events (≤45.7 °C); capacity/ABS is binding | Bounded; all finite | Low–medium | **Adopt** for correct allocation; keep ProductionGT gains default, expose On/Strong maps |
| **Surface-scheduled conservative ABS/TC** | Wet 100–0 +2.4%, kerb +2.0%, wet 300–100 +3.0% distance; dry 0–100 −0.25% | No slip/cycle reduction measured | Stable | Low | Opt-in wet/amateur only; keep production schedule |
| **Dominant single-surface instead of blend** | −5.4%..−28.9% or +6.4%..+69.6% distance vs blend on 50/50 cases | Wrong lockup/ABS risk on mixed patches | Deterministic | Lowest | Reject; use linear area blend |
| **Sensor/actuator 50–100 Hz + 1-tick latency + 20 ms lag** | ABS 100–0 +1.3% (100 Hz) to +19.3% (20 ms lag) | Cycles 12→42–86, slip 1.0 | Bounded but degraded | Low to model | Do not add raw 20 ms lag/50 Hz hold without ABS retune; model ≤1 tick/≤5 ms or keep 960 Hz loop |

## 11. Recommended production design

1. **Keep the calibrated QS request/capacity force layer as the authoritative vehicle force for now.** It is within 1.84% of all captured baselines, is rate-insensitive across 240–1920 Hz, and preserves the existing outer-frame determinism contract. Do not replace straight-line drive force with full DOF directly: full DOF changes 0–100 by +8.2% and 400 m by +1.7% at 1/960 s and is not rate-converged for launch at 960 Hz.
2. **Introduce a physical wheel-ω observer/state in Step 4 with the hybrid force mapping.** Recommended initial parameters: wheel inertia 1.2 kg·m², physical ω/lock state integrated with `TourTire::StepWheel`-style backward-Euler damping, `β = 0.10` force blend against the production request/capacity path, and lock-aware override (`β_eff → 1` above 1.5×peak slip or when ω is locked) with hysteresis/time filtering. This matches the QS baseline within 1.1%, reproduces ABS-off lockup distance within 0.2%, gives true wheel slip/cycle telemetry (12–14 cycles vs 2), and keeps the current force calibration when ABS is active. Run the observer at 1/960 s or add damping/hysteresis if the loop is raised to 1920 Hz (the 1920 Hz observer currently chatters: 64 cycles, +3.4% distance).
3. **Implement per-wheel/per-motor TC cuts rather than global max-cut demand scaling.** The production `TourAssists::Step` already produces per-wheel `DriveCut[4]`; the active `UltraDrive` discards this by taking only `max`. Route front-unit cut = `max(FL, FR)` (open front differential) and rear-left/rear-right cuts independently to the three motors, using the existing `TourDrivetrain` PI pattern (target slip maps per surface; limit per motor; slew 16/6). Measured benefit: dry launch preserved within 0.05%, split wet 0–100 −2.3%, split kerb −1.8%, yaw reduced. Keep `TcLevel .25`, target slip .11, max cut .60, slew 12/5 as default; do not raise to Strong/WetMap by default (no dry gain, 0.3% wet loss measured).
4. **Use independent rear motors for closed-loop rear torque vectoring as a stability trim, not a pace tool.** Feed the ESC yaw-moment request through a yaw-rate + sideslip controller (bias `±Mz/(2·half_track)` per rear motor) and clamp by rear capacity. On split-μ launch this cuts yaw rate 25% and lateral drift 23% at a 1.9% 0–100 cost; on dry corner exit the realized authority is saturated at ~±300 Nm average, so do not expect it to rotate the car or replace ESC braking.
5. **Fix ESC brake-delta allocation to match its requested yaw moment and expose level maps.** Replace the production `TorqueDelta = ForceDelta·0.35` shortcut with `TorqueDelta = ForceDelta·R` and per-wheel allocation subject to `min(tire capacity torque, hardware max) − hydraulic torque`, ABS scale, and a thermal margin below ~560 °C. Keep `ProductionGT` ESC level .35 gains as the default feel; map ESC Off=0, Sport=.35 (current), On=.75; offer an optional Strong/Competition profile (level 1.0, yaw gain 2400, sideslip 4000, max 1800 Nm) which cuts severe-oversteer sideslip from 0.269 to 0.208 rad (−22.8%). Remember production ESC authority is deliberately subtle — do not claim large stability gains from the default .35 map (1.8% sideslip reduction measured in the severe oversteer case, rear grip 0.76; 3.7% at On .75).
6. **Keep existing default maps to preserve the calibrated baseline; expose alternatives only as explicit modes.** Recommended default table: ABS Default (target .10, low .088, high .135, apply 5/s, release 35/s, FB 10, HSR .008, split gain .15) with Weak/Strong/Off modes; TC Default (.25/.11/.60/12/5) with Weak/Strong/WetMap; ESC Sport .35 default, On .75, Off 0; Launch Default neutral (initial 1.0, ramp .5 s, abort .45/.15, end 28 m/s), with Soft (.5/.7/.8/.35/.08) and WetTuned (.8/.5/.8/.28/.08) as opt-ins (the latter avoids the grass abort/spin: 5.97 s vs Default abort and 81.6 km/h at 7 s); EBD Default dynamic .668 (range .55–.76, slew 8) with per-wheel EBD as a race/wet opt-in (split distance −0.09 m, drift −0.086 m, no straight-line penalty). Do not default pre-stage launch (adds 0.6 s hold; 2.618 s release-to-100 with brake lag).
7. **Adopt linear mixed-surface blending in the next surface step.** For 50/50 dry/kerb and dry/grass, blending gives 28.94 m and 38.49 m; dominant dry/Kerb/grass single-surface choices span 27.37–65.27 m (−29% to +70%). Blend μ, rolling and relax scale by contact fraction per wheel; treat the current dominant-surface selection as a short-term only approximation and report the fraction in telemetry.
8. **Sensor/actuator contract.** Keep physics/ABS at the fixed 1/960 s tick (120–240 Hz controller still within +0.5%/+0.23%, but 30–60 Hz loses 11–16%); if CAN/pump realism is required, model 100–120 Hz command update (ABS +1.3% at 100 Hz), 0.005 slip quantisation and 0.005 noise (distance ≤0.23%, cycles 12→15/52), ≤1 tick latency and ≤5 ms hydraulic lag, and retune the ABS feed-forward/release if longer delays are introduced. Do not add 20 ms lag or 50 Hz torque hold to the current ABS gains (100–0 +19.3%). TC/launch are insensitive (≤0.5%); a 100 Hz TC update is sufficient.
9. **Determinism contract remains fixed-tick, tick-indexed inputs.** All outer frame rates, irregular groupings and prime-rate accumulators reproduced digest `0xc16dc55b88d00c4c`; frame-sampled controls diverged. Do not sample controls/assists at outer frames or average/commit wheel state per outer frame.

## 12. Limitations and assumptions

- Reduced-order 4-wheel longitudinal / 3-DOF bicycle-body model: no suspension pitch/roll dynamics, no unsprung/wheel-hop coupling, no steering compliance/Ackermann difference, no lateral aero side force/yaw coupling, no 6-DOF body, no tyre thermal/wear/grain evolution (single stops are in the flat grip window; brake thermal is only a lumped disc proxy with 15,000 J/K and 9 + 1.35 v W/K, not the full `TourBrakeThermal` node model). ESC thermal constraints therefore use a simple 560 °C proxy and were non-binding in the short tests.
- CG height 0.50 m and 52/48 roll split are assumptions (production contact pitch/roll and active aero ride-height sensitivities are not modelled); this contributes to the 300–100 active +1.84% residual.
- The 4-wheel model uses equal front steer angle (no Ackermann), a simplified vertical load transfer with clamp-to-zero (no load redistribution after wheel lift), and a fixed Izz 5,615.5 kg·m² from Step 1.
- QS has no wheel ω state by design; its ABS-off result is an ideal peak-slip cap, not a physical lockup result, and its lateral-priority blend hides the combined-slip lateral loss of a locked/peaking tire. Comparisons should be read as design-alternative proxies, not production replay.
- The hybrid observer's β calibration is against this reduced-order QS model; applying it in production requires re-running the C++ straight captures and `Check.cmd` gates. Its 1920 Hz ABS chatter is a reduced-order switching interaction; hysteresis/damping or keeping the fixed 1/960 tick is required.
- Surface blending uses linear area fractions of μ/rolling/relax scale at the wheel level, not per-sample footprint forces; mixed-surface fraction mapping from Step 2 telemetry is assumed to be available per wheel. Hydroplaning/wetness uses the current `TourBrakeSurface` curve; standing-water/painted/debris surfaces and gradient/cross-slope were not separately swept.
- Sensor noise is a deterministic uniform hash sequence, not a physical wheel-speed sensor model; quantisation, latency, pressure lag and CAN/pump hold are reduced-order. `controller_rate_hz` holds the complete assist + brake controller command, which is a conservative proxy for pump/CAN update rates.
- Brake hardware uses cold GT3 pad scale (0.996 at 40 °C) and ideal EBD pressure ratio; pad/disc fade and fluid boil are not evolved because all single stops stayed far below fade thresholds; peak disc proxy temperatures are therefore indicative only.
- Regen uses `AvailableRegenForceN`-style availability with SOC taper and 0.80 efficiency; battery thermal derate and pack temperature evolution are not modelled (SOC changes are small in these short maneuvers).
- Launch pre-stage, per-wheel EBD, TV controller gains and constrained ESC strong profile are study alternatives designed here from the source gain structure, not production C++ features; their numbers are conditional on these definitions.
- CPU proxy is Python interpreter wall clock (77–86 µs/inner step on this machine) and is not a C++ performance measurement; production `TourBrakeController`/`TourAssists` cost should be measured in engine after any C++ integration.
- Captured baselines come from `Docs/PhysicsBaseline.json`, `Docs/BrakingResults.md` and `Docs/BrakingCalibrationGuide.md` at `2dd6429`; the study did not re-run Unreal/Chaos captures.

## 13. Files and commit

- Added `Tools/DriverAssistStudy.py` (Python 3 standard library only; UE 3.13.17; final full runtime 98.6 s; deterministic experiments; JSON + `TOUR ASSIST STUDY` rows).
- Added `Docs/PhysicsProgram/Step03-NumericsResults.json` (raw measured results for all 5 experiments, parameters with sources, ~248 KB).
- Added `Docs/PhysicsProgram/Step03-Numerics-AssistValidation.md` (this document).
- No C++ or existing tool/doc was modified; committed locally on `orca/assist-numerics`, not pushed; worktree clean after commit.
