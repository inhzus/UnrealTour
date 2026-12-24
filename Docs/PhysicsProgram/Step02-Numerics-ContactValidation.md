# Step 2 — Contact footprint/sweep numerical prototype and validation study (Workstream S2-W3)

Branch: `orca/contact-numerics` (child worktree of `orca/physics-overhaul`, based on Step 1 commit `e2bf8af`). This is a standalone numerical validation study only; **no C++ source or existing tool/doc was modified**. Deliverables are `Tools/ContactFootprintStudy.py` (Python 3 standard library only), `Docs/PhysicsProgram/Step02-NumericsResults.json` (raw measured results, ~324 KB) and this document.

## 1. Executive summary

- **Single ray is not viable at 300+ km/h.** At 1/960 s the exact phase-miss fraction for a 5 cm, 2.2 cm kerb is **42.40% at 300 km/h, 50.63% at 350 km/h and 52.24% at 361.8 km/h** (substep travel 8.68 / 10.13 / 10.47 cm). A 1920 Hz ray fixes 300 km/h (0% miss) but still misses **1.26% at 350 km/h and 4.48% at 361.8 km/h** (travel 5.06 / 5.23 cm > 5 cm). The widest feature a 960 Hz ray can miss is the full substep travel: **8.68 / 10.13 / 10.47 cm**.
- **Longitudinal probes are fragile and lateral resolution is mandatory.** A 3-probe longitudinal lattice happens to interleave with the 960 Hz lattice and gives **0% straight/diagonal miss for a 5 cm rectangular kerb**, but 2 and 4 probes are *worse* than 3 (**31.1% / 17.5% / 10.4%** miss for 2 or 4 probes; effective max gap 7.70 / 6.77 / 6.09 cm because 4 probes at 9.01 cm spacing alias against the 8.68 cm travel). Every single-row probe method (ray, 2/3/4/7 longitudinal probes) still has **100% miss when the footprint only clips the lateral edge of a kerb** (1 cm lateral overlap); lateral footprint rows are required. For a **raised-cosine** 5 cm kerb the 1 mm detection support shrinks to 4.32 cm, so even 3 probes miss **0.62% at 361.8 km/h** while 7 probes give 0%.
- **Swept footprint overlap is the smallest robust design.** A single swept interval/oriented-rectangle query per substep gives **0% miss for every kerb width at 300/350/361.8 km/h**, including straight, 15° diagonal and lateral edge clip, because the chord (27.03 cm) exceeds substep travel at all three speeds (continuous coverage, **overlap 18.34 / 16.90 / 16.56 cm, gap 0**). The minimum inner rate for continuous coverage at 361.8 km/h is **371.9 Hz**; at 1920 Hz the overlap is 21.8-22.7 cm. The exact always-caught width threshold is `max(0, v/f − L)` = **0** for all three speeds at 960 Hz; a feature narrower than the gap `G=max(0, v/f−L)` can slip (e.g. 240 Hz: gap 7.70/13.48/14.85 cm, 5 cm miss 7.77% at 300 km/h).
- **Max envelope is the right support height; min and uniform mean are not.** Compared with a 1/7680 s continuous swept-max reference on a 1.03 m / 0.30 m raised-cosine kerb at 300 km/h, `swept_max_960` has peak-excess error **+0.19% / -11.03%** (1.03 m / 0.30 m), travel error **-0.13% / +0.33%**, impulse error **+1.37% / +2.99%**, and entry/exit timing error **-0.16 ms / -0.36 ms**. `swept_min` never lifts the wheel on a 0.30 m kerb (75-87.5% of phases have <100 N load response) and lags entry by +2.5-3.1 ms; uniform `swept_weighted` smears the bump (peak -8.1% on 1.03 m, **-64.2%** on 0.30 m, travel -69% on 0.30 m). A point ray is late/early by **+1.0-1.5 ms / -1.0-1.5 ms** and under-reads travel by **-31.6% to -47.2%** and impulse by **-33.7% to -45.2%** because it misses leading/trailing chord contact.
- **Even with swept geometry, 960 Hz temporal sampling limits narrow-kerb peak force.** At 300 km/h a 0.30 m kerb (2.2 cm high, only 3 cm longer than the chord) has a max-envelope plateau of `(w−L)/v = 0.36 ms` — shorter than the 1.04 ms substep — so `swept_max_960` peak-excess error averages **-11.0% at 300 km/h and -15.9% at 361.8 km/h** (max 31.8-44.1% over phases) and `swept_max_1920` **-2.55% to -3.80%** (max 7.3-11.0%). On the 1.03 m kerb (plateau 9.1 ms) 960 Hz peak error is only ±0.3% (max 2.9%). **This is a separate inner-rate / contact-interpolation problem from hit/miss**: geometry coverage is solved at 960 Hz, peak load on short kerbs is not.
- **Multi-point force distribution works and is well-posed.** On flat ground a 5×3 footprint bed reproduces the single-point center result exactly: total force **0.0 N difference**, moment difference **3.6e-12 Nm**, ledger closure residuals **0.0 N / 0.0 Nm**, contact centroid offset **≤8e-16 m**. On a 5°/10° slope or bank the normal bed produces **exactly Mg·cosθ** normal load (23,796.5 N / 23,524.4 N) and the expected downhill acceleration magnitude **g·sinθ** (0.8550 / 1.7035 m/s²); a single footprint centroid on a 1 cm kerb edge clip differs in force by **2.8-3.4 kN** and moment by **1.6-1.8 kNm** due to a single tilted-normal contact point. A naive heightfield wall collision produces **5.6-37.8× static vertical load** and false vertical launch speeds of **5.5-18.3 m/s**; wall-aware classification keeps vertical load at 1.00× static and returns a horizontal barrier force only (31.0 MN peak, 5.4 cm crush penetration at 30 m/s into a 0.3-1.0 m wall).
- **Rate/frame determinism is exact for tick-indexed inner contact.** 30/60/120/240 Hz, an irregular tick-grouping cadence, uncapped jittered frame times, and real 57/75/144 Hz accumulator cadences that execute the same 480 inner 1/960 ticks all produce bit-identical state and per-tick digests **`0xc7c7eb7fbfe8e321`** (max final-state difference 0.0). Repeat runs are identical; removing one tick changes the digest (`0xcda007026d5beb99`). Small 1 mm alignment shifts flip 2.29% of ray_960 phases for a 5 cm kerb (hit set boundary) while swept coverage flips 0%; probe3 peak load is up to 24.2% sensitive to a 1 mm shift vs 2.2% for swept_max on a smooth 0.30 m kerb.
- **Low speed / stationary.** A 5 cm kerb is caught by a ray at 0.5/5/15 m/s (0% miss, substep travel ≤1.56 cm; ray guarantees 5 cm below 48 m/s = 172.8 km/h). For a **stationary** wheel (v=0), a ray detects only **15.6%** of overlapping 5 cm kerb placements and only **2.9%** of 2-D 5×5 cm patch placements anywhere under the footprint; 3×3 footprint **21.5%**, 5×5 **57.2%**, **7×7 (49 samples) 100%**, swept rectangle **100%** with one query. The footprint must therefore be a coverage query, not a center-speed-only feature.
- **Edge cases.** 15°/90° crossing: when the wheel crosses a kerb strip at 15° to the strip direction, the normal substep travel drops to 2.25 cm at 300 km/h so every method hits a 5 cm kerb (0% miss), but a ray still has **+7.85 ms entry timing error** and **-25.6% / -61.4%** travel error (kerb103/kerb030) vs swept_max (-0.04 ms, -0.02%/-0.08%). Rumble strip: 5 cm ribs on 16 cm pitch need a 7680 Hz ray to resolve at 300-361.8 km/h; a 960 Hz ray aliases 520.8/607.6/628.1 Hz to 439.2/352.4/331.9 Hz and reads **9.3-10.6× static peak load** (55.6-63.4 kN) because a point follows the sharp rib; swept-weighted reads **1.52-1.62× static** peak and is converged between 960 and 7680 Hz (RMS excess 1503 vs 1497 N at 300 km/h), while swept-max treats the 16 cm-pitched ribs as a constant 1.08× static lift. Grass 5 cm lower drops the tire to 0 N and the footprint spreads the contact-loss transition across **0.28 m** (the tire width) vs an abrupt step for a ray; return over a 5 cm step at 30 m/s gives ray peak-load error **+1.46%** vs **-0.017%** for a 5-point bed. Floor contact (0.12 m crest at 15 m/s, 0.10 m clearance) engages simultaneously with tire contact for 3.4 ms, carries 0.65-0.71 MN peak floor force, reduces floor penetration from 4.76-5.23 mm to 2.4-2.5 mm and reduces suspension travel from ~5.34 cm to ~4.66 cm.
- **Recommendation:** replace the single center height probe with a **per-substep swept footprint query over the contact chord** (1-D interval for straight motion / oriented rectangle/capsule for heading), with **max-envelope support height**, **wall/step classification** (height jump > ~0.12 m or slope > ~45° → horizontal barrier normal, no vertical support), and **ground-normal force direction** from the local heightfield gradient. For force distribution/normals on uneven ground use a small bed (3×3 or 5×3 samples) only where the extra 9-15 height samples are justified; keep the swept query as the coverage guarantee and wall/step gate. Keep the fixed 1/960 s inner tick; 960 Hz is sufficient for geometry coverage at 361.8 km/h (travel 10.47 cm < chord 27.03 cm), but add sub-tick contact interpolation or raise only the contact-rate/integrator for narrow-kerb peak force (<1% desired vs -11% mean at 960 Hz on a 0.30 m kerb).

The full machine-readable results are in `Step02-NumericsResults.json`; the script prints `TOUR CONTACT STUDY ...` rows plus a final summary row.

## 2. Environment, command and runtime

- Python: **UE bundled Python 3.13.17** at `C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe`. Standard library only (`argparse`, `json`, `math`, `struct`, `sys`, `time`, `pathlib`); no numpy/network/background processes.
- Exact command used to generate the committed JSON (run from the worktree root):

```powershell
& 'C:\Program Files\Epic Games\UE_5.9\Engine\Binaries\ThirdParty\Python3\3.13\Win64\python.exe' `
  Tools\ContactFootprintStudy.py
```

- Runtime: **4.1-6.1 s** measured (final committed run 6.08 s; well under the ~3 minute budget), deterministic experiment results. `--json-out <path>` and `--only exp1,exp2,...` are supported; default JSON path is `Docs/PhysicsProgram/Step02-NumericsResults.json`.
- One machine-dependent field is intentionally present in `cpu_proxy` (`measured_ns_per_query_python`, 372-2055 ns per query for 1-49 samples on this machine in the committed run); it does not affect any digest or physical result. All digests are bit-identical across repeated runs.

## 3. Parameters and assumptions (SI)

| Quantity | Value used | Source / note |
|---|---:|---|
| Total mass / gravity | 2,435 kg / 9.81 m/s² | `TourUltra::FSpec::Mass` |
| Corner sprung mass | 608.75 kg | `Mass/4` |
| Wheelbase / front & rear arms | 3.0 m / 1.55 m, 1.45 m | `SU7Layout` (`Front=155 cm`, `Rear=145 cm`) |
| Track / half-track | 1.70 m / 0.85 m | `SU7Layout.HalfTrack=85 cm` |
| Static corner loads (repo formula) | **5,772.8 N front, 6,170.9 N rear**, mean 5,971.8 N | `Mass*g*arm/wheelbase/2`; task summary quotes ~5,959/~6,368 N (would give chord 0.2700/0.2787 m; repo-consistent values give the measured mean 0.2703 m quoted as 27.0 cm, so repo-consistent values are used throughout) |
| Wheel radius / tire width | 0.35 m / 0.28 m (range 0.25-0.30) | `FSpec::Radius`; width _assumed_ mid-range |
| Tire vertical stiffness / damping | 220,000 N/m / 1,000 Ns/m _assumed_ | Step 1 quarter-car model (range 200-250 kN/m) |
| Suspension wheel rate | 95,526.9 N/m | `51,000 * 2435/1300` |
| Damper (mass-scaled average) | 9,365.4 Ns/m | 0.5×(4,400+5,600)×2435/1300; low-speed linearized |
| Unsprung mass | 45 kg _assumed_ | Step 1 wheel-hop model |
| Contact chord (front / rear / mean) | **0.26593 / 0.27458 / 0.27025 m** | `2√(2Rδ−δ²)`, `δ=N/k_t` |
| CG height | 0.50 m | task ~0.5 m (Step 1 used 0.52 m) |
| Kerb height / widths | 2.2 cm; 5 cm, 10 cm, 1.03 m | task; 5/10 cm sharp rectangular strips (hardest tunneling), 1.03 m raised-cosine |
| Rumble strip | 5 cm raised-cosine rib, 16 cm pitch, 1.0 cm high | task (5 cm rib / 16 cm pitch; raised-cosine for smooth ground velocity) |
| Detection / timing thresholds | 1.0 mm height / 0.5 mm timing | stated assumption |
| Inner / outer rates | 1/960 s at 30/60/120/240 Hz outer (1/1920 and 1/7680 references) | Step 1 fixed inner tick; substep travel 8.6806 / 10.1273 / 10.4688 cm at 300/350/361.8 km/h |

Model limitations are in section 9. All models are reduced-order analytical/numeric proxies, not UnrealTour C++ replays.

## 4. Models and equations

### 4.1 Contact geometry and exact phase-miss calculation

Road features are 1-D profiles extruded laterally: rectangular strip `h(x)=H` on `[x0,x0+w]`, raised cosine `h(x)=H/2(1−cos(2π(x−x0)/w))` on `[x0,x0+w]`, and periodic rumble ribs (raised cosine, 5 cm rib / 16 cm pitch). A footprint is a rectangle `L×W` with longitudinal probe lattice `u_j` and lateral rows `v_k`, oriented at heading θ to the feature normal. The wheel center moves along a straight path `c(s)=c0+s·e`, with inner-tick sampling spacing `d=v/f_inner` along the path; a phase φ∈[0,d) slides the sampling lattice relative to the feature.

The miss fraction is computed **analytically over one full phase period**, not by Monte Carlo:

- For a point probe offset `q_j`, the set of path coordinates `s` for which the probe lies inside an axis-aligned support rectangle is an interval (line-vs-rectangle clipping). For a pointed footprint the support intervals are projected onto the phase circle of length `d` (`[a,b] mod d`), and the covered arc length / d is the hit fraction; miss = 1 − covered/d. For `swept_min` geometric support is also max-height overlap; its load-support failure is measured separately.
- For a swept oriented rectangle, SAT on the four axes `(x, y, u, v)` gives a single `s` interval where the footprint overlaps each support rectangle, with projected half-extent `Xh = ½(L|sinθ|+|cosθ|·W)` along the feature normal for angled strips.
- For a point lattice with longitudinal offsets `u_j`, the worst-case longitudinal gap is the largest gap between `u_j mod d` on a circle of length `d`; for a swept interval with chord L, the uncovered gap is `G=max(0, d−L)`. A feature of width `w` has miss fraction `max(0, d−L−w)/d` for a swept interval and `max(0, d−w)/d` for a single ray. Features wider than `G` are guaranteed caught; features narrower than `G` can slip for some phases.
- Crossing angle α relative to a strip direction (Experiment 5) maps to normal speed `v_n=v·sinα` and normal lattice spacing `d_n=d·sinα`, with footprint normal half-extent `½(L|sinα|+W|cosα|)`; at α=15° `d_n=2.25 cm` at 300 km/h, at α=90° `d_n=d`.

### 4.2 Effective height and quarter-car load validation

Tested effective-height operators on the swept footprint:
- **max** `g(x)=max_{x'∈[x−L/2,x+L/2]} h(x')` — rigid-chord envelope (recommended support height);
- **min** `g(x)=min_{x'∈[x−L/2,x+L/2]} h(x')` — only lifts when the whole chord is on the raised feature;
- **weighted** `g(x)= (1/L)∫ h dx'` — uniform area mean (smoothing/enveloping variant).

Derivatives are exact analytically for raised-cosine profiles: for the max envelope the active edge/peak derivative times path speed; for weighted `dg/dx=(h(x+L/2)−h(x−L/2))/L`; probe lattice derivative at the active sample. The quarter-car model is the Step 1 linear 2-DOF (sprung 608.75 kg, unsprung 45 kg, `k_s=95,526.9`, `c_s=9,365.4`, `k_t=220,000`, `c_t=1,000`):

```
m_s s'' = k_s(u−s) + c_s(u'−s')
m_u u'' = ΔN_tire − [k_s(u−s)+c_s(u'−s')]
ΔN_tire = max(0, N0 + k_t(g−u) + c_t(g'−u')) − N0
```

Production samples one height probe per wheel per inner substep, so contact is queried **once per inner tick** at tick-indexed `x_k=x_start+k·v·h` and held for that substep; the state is integrated with RK4 at the method's rate and Hermite sub-samples (4/tick) are used only for peak/impulse metrics. Reference is a continuous swept-max footprint at **1/7680 s** (convergence check vs 1/15360: peak-excess -0.07%, travel -0.25%, impulse -0.40%). Metrics are peak contact load, peak excess load `ΔN_peak`, peak dynamic suspension compression `u−s`, excess vertical impulse `∫(N−N0)dt` over a fixed window around crossing, and entry/exit times where effective height crosses 0.5 mm; 8 phases span one substep lattice period.

### 4.3 Multi-point footprint bed and lever arms (Experiment 2)

Ground is a heightfield `H(x,y)` with analytic gradient and unit normal `n=(-∂H/∂x,-∂H/∂y,1)/|·|`. A footprint uses `n_u×n_v` sample points, each with unilateral normal spring `k_i=k_t/(n_u n_v)`, vertical compression `δ_i=δ_target+(h_i−h_ref)`, force magnitude `N_i=max(0,k_i δ_i)` and force vector `F_i=N_i n_i` applied at ground point `p_i`. Moments are `M=Σ(p_i−r_cg)×F_i`; contact centroid is `ΣN_i p_i/ΣN_i`. `h_ref=0` for frozen suspension/uneven snapshots; for uniform slopes `δ_target=δ0 cosθ`, `h_ref=H(center)` so a settled car has normal load `Mg cosθ` and downhill acceleration `g sinθ`. Wall-aware classification treats a sample with `|h_i−h_ref|>0.12 m` or local slope `>1.2` as a **wall** (horizontal normal force `k_wall·penetration`, no vertical tire support); naive heightfield mode feeds the step height into the vertical tire compression instead.

### 4.4 Determinism replay (Experiment 3)

A fixed inner-tick tick-indexed replay runs RK4 at `h=1/960 s` with contact queried at `x_k=x_start+k·v·h` and no outer-frame averaging; outer frames only group ticks and read telemetry. The digest is FNV-1a 64-bit over `(s,u,vs,vu,N,k,x,g)` every inner tick plus final state. Cadences tested: 30/60/120/240 Hz (32/16/8/4 ticks/frame), an irregular tick pattern `[1,7,23,4,31,2,11,50,3,19]` repeated to 480 ticks, uncapped jittered real frame times 4-40 ms through a fixed-step accumulator, and real 57/75/144 Hz frame times through the same accumulator (integrating to the same 480 inner ticks).

### 4.5 Rumble-strip FRF and edge/floor/wall models (Experiment 5)

- **Frequency response:** quarter-car transfer functions from ground displacement amplitude to body acceleration `ω²|S|`, tire-force perturbation `|(k_t+iωc_t)(1−U)|` and travel `|U−S|` from the 2×2 complex system; fundamental Fourier amplitude of the periodic raised-cosine rib profile is 2.933 mm (mean lift 1.5625 mm). Time-domain steady tests query the same held-per-tick contact on a long periodic rib profile and report RMS excess load, peak load ratio, RMS sprung acceleration and sampling alias frequency `|f−round(f/f_s)f_s|`.
- **Multi-sample edge/drop/floor dynamics:** quarter-car with 1-D longitudinal bed weights (`ray`, 3/5/7 samples at 960 Hz, 15-sample continuous reference at 7680 Hz), spring-only tire samples with unilateral compression and suspension spring/damper; optional body-floor penalty contact `F_floor=max(0, k_f·pen−c_f·v_s)` when `clearance=C0+s−H(x)` goes negative (C0=0.10 m, `k_f=5e8 N/m`, `c_f=5e5 Ns/m`). Drops 5/10 cm at 30 m/s, return over a 5 cm step at 30 m/s, 0.12 m high × 2.0 m smooth crest at 15 m/s.
- **Barrier collision:** horizontal 1-D mass 2,435 kg at 30 m/s with wall penalty `k_w=1e8 N/m`, `c_w=1e6 Ns/m`, parallel vertical quarter-car. Wall-aware: wall plane at leading edge of footprint produces horizontal normal force only and road ground stays flat; naive: footprint overlap feeds the wall height into vertical tire compression with no horizontal wall force.

## 5. Experiment 1 — kerb hit/miss sweep and load validation

### 5.1 Exact miss rates for a 5 cm kerb (2.2 cm high, rectangular support)

| Method (960 Hz unless noted) | Straight 300 / 350 / 361.8 km/h | Lateral edge clip (1 cm overlap) | 15° diagonal 300 / 350 / 361.8 | Max missed width 300 / 350 / 361.8 (cm) |
|---|---:|---:|---:|---:|
| Single ray 960 | **42.40% / 50.63% / 52.24%** | 100% | 40.37% / 48.89% / 50.55% | **8.68 / 10.13 / 10.47** |
| Single ray 1920 | 0% / 1.26% / 4.48% | 100% | 0% / 0% / 1.11% | 4.34 / 5.06 / 5.23 |
| 2 longitudinal probes | 31.07% / 17.48% / 10.39% | 100% | 29.04% / 15.74% / 8.70% | 7.70 / 6.77 / 6.09 |
| 3 longitudinal probes | **0% / 0% / 0%** | 100% | **0% / 0% / 0%** | 3.85 / 3.39 / 4.38 |
| 4 longitudinal probes | 31.07% / 17.48% / 10.39% | 100% | 29.04% / 15.74% / 8.70% | 7.70 / 6.77 / 6.09 |
| 7 longitudinal probes | **0% / 0% / 0%** | 100% | 0% / 0% / 0% | 3.52 / 2.27 / 1.58 |
| Footprint 3×3 (9 samples) | 0% / 0% / 0% | **0%** | 0% / 0% / 0% | 3.85 / 3.39 / 4.38 |
| Footprint 3×5, 5×3, 5×5 | 0% / 0% / 0% | 0% | 0% / 0% / 0% | 3.85 / 3.39 / 4.38 (long.) |
| Footprint 7×7 (49 samples) | 0% / 0% / 0% | 0% | 0% / 0% / 0% | 3.52 / 2.27 / 1.58 |
| **Swept interval/footprint** | **0% / 0% / 0%** | **0%** | **0% / 0% / 0%** | **0.00 / 0.00 / 0.00** |

Notes: (a) 4 probes fail because their 9.01 cm spacing and the 8.68 cm 960 Hz travel alias into clustered residues; `probe4` is not an improvement over 2. (b) Point methods need lateral rows: all `nv=1` methods miss a kerb that only overlaps the footprint laterally by 1 cm (the center path never crosses the kerb band), while any `nv≥3` footprint catches it. (c) For a **raised-cosine** 5 cm kerb the 1 mm detection support is 4.32 cm (threshold shrinks each edge by 0.34 cm): ray_960 misses **50.28% / 57.38% / 58.77%**, ray_1920 **0.56% / 14.76% / 17.54%**, probe3 **0% / 0% / 0.62%**, probe7 0%, swept 0% across 300/350/361.8 km/h. (d) 10 cm kerb: ray_960 0% / 1.26% / 4.48%; probe3/probe7/swept 0%. 1.03 m kerb and 10-rib rumble strip: all methods 0% miss over the crossing (rumble has 10 ribs spanning 1.6 m; a single 5 cm rib is the 5 cm kerb case). (e) Exact phase method; boundaries are measure-zero.

### 5.2 Inner-rate coverage table at 300 km/h (5 cm / 10 cm straight)

| Rate | Substep travel | Swept overlap / gap | Ray miss 5 / 10 cm | Probe3 miss 5 / 10 cm | Swept miss 5 / 10 cm | Swept max missed width |
|---:|---:|---:|---:|---:|---:|---:|
| 240 Hz | 34.72 cm | 0 / 7.70 cm | 85.60% / 71.20% | 56.80% / 20.23% | 7.77% / 0% | 7.70 cm |
| 480 Hz | 17.36 cm | 9.66 / 0 cm | 71.20% / 42.40% | 26.86% / 0% | 0% / 0% | 0 cm |
| **960 Hz** | **8.68 cm** | **18.34 / 0 cm** | **42.40% / 0%** | **0% / 0%** | **0% / 0%** | **0 cm** |
| 1920 Hz | 4.34 cm | 22.68 / 0 cm | 0% / 0% | 0% / 0% | 0% / 0% | 0 cm |

At 300 km/h swept coverage is already continuous from 480 Hz; at 361.8 km/h the minimum continuous rate is 100.5/0.27025 = **371.9 Hz**. At 240 Hz the swept gap is 7.70 cm (5 cm miss 7.77% because 2.67 cm of a 5 cm feature can fit inside the gap).

### 5.3 Load, travel, impulse and timing vs 1/7680 s continuous swept reference

**1.03 m raised-cosine kerb, 2.2 cm high** (reference peak load 14,058 / 14,958 / 15,169 N at 300/350/361.8 km/h; peak dynamic travel 3.79 / 3.34 / 3.25 mm):

| Method | Speed | Peak-excess err (mean / max abs) | Travel err mean | Impulse err mean | Entry / exit timing err mean |
|---|---:|---:|---:|---:|---:|
| ray_960 | 300 / 350 / 361.8 | +0.17/-0.21/-0.31% (max 1.4/2.3/2.9%) | **-31.56 / -32.03 / -32.12%** | **-33.73 / -33.71 / -33.72%** | **+1.45 / +1.20 / +1.14 ms** |
| ray_1920 | 300 / 350 / 361.8 | +0.26/+0.14/+0.13% | -31.47 / -31.92 / -32.01% | -34.16 / -34.15 / -34.14% | +1.58 / +1.35 / +1.30 ms |
| probe3_960 | 300 / 350 / 361.8 | +0.19/-0.22/-0.26% (max 1.0/2.5/2.4%) | -0.95 / -0.24 / -0.69% | +0.46 / +1.70 / +1.00% | -0.16 / -0.19 / -0.20 ms |
| probe7_960 | 300 / 350 / 361.8 | +0.19/-0.22/-0.26% | -0.16 / -0.24 / -0.32% | +1.36 / +1.48 / +1.45% | -0.16 / -0.19 / -0.20 ms |
| fp3x3_960 | 300 / 350 / 361.8 | +0.19/-0.22/-0.26% | -0.95 / -0.24 / -0.69% | +0.46 / +1.70 / +1.00% | -0.16 / -0.19 / -0.20 ms |
| **swept_max_960** | 300 / 350 / 361.8 | **+0.19/-0.22/-0.26%** (max 1.0/2.5/2.4%) | **-0.13 / -0.17 / -0.18%** | **+1.37 / +1.60 / +1.66%** | **-0.16 / -0.19 / -0.20 ms** |
| swept_max_1920 | 300 / 350 / 361.8 | +0.25/+0.14/+0.14% (max 0.47/0.46/0.46%) | -0.03 / -0.05 / -0.05% | +0.49 / +0.50 / +0.50% | -0.04 / -0.04 / -0.05 ms |
| swept_min_960 | 300 / 350 / 361.8 | +0.19/-0.18/-0.26% | **-63.77 / -63.74 / -65.28%** | **-66.22 / -65.36 / -68.38%** | **+3.08 / +2.59 / +2.49 ms** |
| swept_weighted_960 | 300 / 350 / 361.8 | **-8.07 / -8.64 / -8.79%** | **-32.55 / -32.91 / -32.97%** | **-33.70 / -33.68 / -33.68%** | +0.81 / +0.67 / +0.64 ms |

**0.30 m raised-cosine kerb, 2.2 cm high** (reference peak load 27,466 / 30,665 / 31,314 N — 4.6-5.2× static; peak dynamic travel 2.60 / 2.42 / 2.38 mm):

| Method | Speed | Peak-excess err mean (max abs) | Travel err mean | Impulse err mean | Entry timing err | Load-miss phases |
|---|---:|---:|---:|---:|---:|---:|
| ray_960 | 300 / 350 / 361.8 | **-10.86 / -15.29 / -15.95%** (29.4/41.6/42.4%) | **-47.19 / -42.77 / -41.46%** | -45.22 / -40.69 / -39.28% | +1.27/+1.00/+0.96 ms | 0 |
| ray_1920 | 300 / 350 / 361.8 | -2.54 / -3.72 / -3.64% (6.9/9.3/10.3%) | -47.05 / -42.86 / -41.53% | -45.34 / -41.11 / -39.71% | +1.50/+1.25/+1.21 ms | 0 |
| probe3_960 | 300 / 350 / 361.8 | -6.50 / -5.13 / -5.35% (23.8/16.4/18.3%) | +14.79 / +25.11 / +21.34% | +21.28 / +31.95 / +27.56% | -0.36/-0.37/-0.38 ms | 0 |
| probe7_960 | 300 / 350 / 361.8 | -11.03 / -15.52 / -15.89% (31.8/44.1/40.9%) | +3.18 / +0.09 / +5.15% | +4.01 / +1.99 / +7.35% | -0.36/-0.37/-0.38 ms | 0 |
| **swept_max_960** | 300 / 350 / 361.8 | **-11.03 / -15.52 / -15.89%** (31.8/44.1/40.9%) | **+0.33 / +0.37 / +0.31%** | **+2.99 / +3.81 / +4.01%** | **-0.36/-0.37/-0.38 ms** | 0 |
| swept_max_1920 | 300 / 350 / 361.8 | **-2.55 / -3.80 / -3.66%** (7.3/11.0/10.8%) | -0.25 / -0.13 / +0.30% | +0.21 / +0.47 / +1.05% | -0.12/-0.14/-0.14 ms | 0 |
| swept_min_960 | 300 / 350 / 361.8 | -98.2 / -97.4 / -96.5% | -98.2 / -97.6 / -96.9% | -100.8 / -99.1 / -97.5% | — | **75% / 87.5% / 75%** |
| swept_weighted_960 | 300 / 350 / 361.8 | **-64.16 / -65.22 / -65.34%** | **-68.74 / -70.60 / -70.76%** | **-75.86 / -76.40 / -76.11%** | +0.29/+0.18/+0.17 ms | 0 |

The ray timing error is exactly one half-chord `L/(2v)=1.62 ms` at 300 km/h minus half a substep of quantization; the swept footprint recovers leading/trailing chord contact. The 0.30 m kerb peak-excess error at 960 Hz (even for swept_max) is temporal under-resolution of the 0.36 ms envelope plateau (`(w−L)/v`), not a coverage miss; 1920 Hz cuts it to -2.6 to -3.8%.

## 6. Experiment 2 — multi-point load/force distribution and lever arms

5×3 footprint (15 equal unilateral normal springs `k_t/15`), CG at 0.50 m, front/rear static loads 5,772.8 / 6,170.9 N.

### 6.1 Flat ground equivalence and ledger closure (4 wheels)

| Quantity | Multi 5×3 | Single center | Difference |
|---|---:|---:|---:|
| Total normal force (vertical) | 23,887.35 N | 23,887.35 N | **0.0 N** (0.000%) |
| Total moment about CG | 0 Nm (symmetric) | 0 Nm | **3.64e-12 Nm** |
| Per-wheel normal force FL/FR/RL/RR | 5,772.78 / 5,772.78 / 6,170.90 / 6,170.90 N | identical | 0.0 N |
| Contact centroid offset from wheel center | ≤ 8.0e-16 m | 0 | ≤ 8.0e-16 m |
| Per-wheel ledger force / moment closure residual | 0.0 N / 0.0 Nm | — | reverse-order sample sum vs direct = 0.0 |

Flat ground reproduces the single-point center result exactly to floating-point rounding.

### 6.2 Uneven ground — single front wheel (5,772.8 N static, frozen ride height, 5×3 bed vs center ray)

| Case | Multi normal sum / force Fx,Fy,Fz (N) | Multi moment Mx,My,Mz about CG (Nm) | Multi centroid (x,y,z) m | Single center force (N) / moment (Nm) | Multi−single force / moment |
|---|---:|---:|---:|---:|---:|
| Kerb edge lateral (2.2 cm ramp halfspace, 3 rows) | 8,192.8 / Fy -1,363.0, Fz 7,828.3 | -440.6, 0, 0 | (0, 0.0276, 0.0132) | Fy -4,089.0, Fz 7,099.4 / Mx -1,999.5 | 2,821.8 N / 1,558.9 Nm |
| Kerb edge longitudinal | 8,192.8 / Fx -817.8, Fz 7,974.1 | 0, 203.7, 0 | (0.0239, 0, 0.0136) | Fx -4,089.0, Fz 7,099.4 / My 1,999.5 | 3,386.1 N / 1,795.8 Nm |
| 25° diagonal raised strip | 7,586.1 / Fx 89.3, Fy -191.6, Fz 7,291.8 | -68.0, -36.7, 62.1 | (0.0019, 0.0043, 0.0111) | 10,612.8 N vertical / 0,0,0 | 3,327.7 N / 99.1 Nm |

The single center ray sits on the ramp midpoint and applies the full static load through one tilted normal, over-estimating lateral force 3× and roll moment 4.5× on the lateral kerb edge (moment +1,999.5 Nm vs distributed -440.6 Nm); the multi-point bed shifts the contact centroid **2.8-3.4 cm toward the kerb** and produces the expected pitch/roll/yaw moments (diagonal strip Mz = 62 Nm from ramp-normal lever arms). On a linear ramp with 3 symmetric lateral rows the height average equals the midpoint height, so total normal force happens to match the single ray (8,192.8 N both) while the load distribution, contact normal and moments differ substantially — this is exactly why footprint normals/distribution matter beyond a scalar height.

### 6.3 Slope and bank equilibrium (full car, 5×3 bed, settled normal load)

| Case | Normal load multi (N) | Expected Mg·cosθ (N) | Error | Net accel magnitude (m/s²) | Expected g·sinθ | Lateral force vector (N) | Multi−single force / moment |
|---|---:|---:|---:|---:|---:|---:|---:|
| 5° long slope | 23,796.45 | 23,796.45 | 0.000% | 0.8550 | 0.8550 | (-2,074.0, 0) | 3.6e-12 N / 705.6 Nm |
| 5° bank | 23,796.45 | 23,796.45 | 0.000% | 0.8550 | 0.8550 | (0, -2,074.0) | 0.0 N / 1,009.8 Nm |
| 10° long slope | 23,524.45 | 23,524.45 | 0.000% | 1.7035 | 1.7035 | (-4,085.0, 0) | 1.1e-11 N / 1,438.5 Nm |
| 10° bank | 23,524.45 | 23,524.45 | 0.000% | 1.7035 | 1.7035 | (0, -4,085.0) | 4.5e-13 N / 2,058.8 Nm |

The normal bed yields exact `Mg cosθ` normal load and `g sinθ` downhill acceleration; accel components at 10° are `(-1.6776, 0, -0.2958)` (long) / `(0, -1.6776, -0.2958)` (bank), magnitude 1.7035 = g·sin10°. A single frozen-hub center ray on the same slope has normal-load magnitude Mg (23,887 N, +1.54% at 10°) and lateral force 4,148 N vs the settled 4,085 N; a pure vertical-support contact would produce zero lateral force. Multi-point vs single-point **force** matches on a uniform plane, but the distributed pressure shift produces a **rolling/pitching moment** of 0.71-2.06 kNm about CG that single-point misses.

### 6.4 Grass edge 5 cm lower and vertical wall/step

- **Grass drop:** sweeping a 5 cm × 0.30 m lateral edge across the footprint, contact load falls from 1.0 to 0 over a **90%-10% transition width of 0.28 m** for a 5×5 bed (0.288 m for 3×3, i.e. quantized by lateral rows) versus a step change (interpolated 0.016 m on the 2 cm sweep grid) for a center ray; at zero edge overlap the 5×5 bed retains **0.400** of static load (2 of 5 lateral rows still on road) while the ray reads 0.
- **Vertical wall/step (static footprint overlap, wheel center 6 cm before wall, 6 of 15 samples over wall):**

| Wall height | Naive heightfield vertical force / ratio | Wall-aware vertical force / ratio | Wall-aware horizontal force | Wall-aware wall samples |
|---:|---:|---:|---:|---:|
| 0.3 m | 32,173 N / **5.57×** | 3,464 N / **0.60×** | -37,563 N | 6 |
| 0.5 m | 49,773 N / **8.62×** | 3,464 N / 0.60× | -37,563 N | 6 |
| 1.0 m | 93,773 N / **16.24×** | 3,464 N / 0.60× | -37,563 N | 6 |

Naive heightfield vertical support scales with wall height (5.6-16.2× static) — a false upward launch; wall-aware removes vertical support from the 6 wall samples (remaining 9 road samples carry 0.60× static at fixed ride height) and returns only a horizontal barrier reaction.

## 7. Experiment 3 — rate/frame robustness, determinism, sensitivity, low speed

### 7.1 Tick-indexed replay determinism (480 inner 1/960 ticks, 300 km/h, swept_max 1.03 m kerb)

| Cadence | Ticks | Frames | State+tick digest | Matches 30 Hz | Max final-state diff |
|---|---:|---:|---|---|---:|
| 30 Hz (32 ticks/frame) | 480 | 15 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| 60 Hz (16 ticks/frame) | 480 | 30 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| 120 Hz (8 ticks/frame) | 480 | 60 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| 240 Hz (4 ticks/frame) | 480 | 120 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| Irregular tick grouping | 480 | 33 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| Uncapped jitter (4-40 ms real dt) | 480 | 20 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| Real 57 Hz (accumulator) | 480 | 29 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| Real 75 Hz (accumulator) | 480 | 38 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |
| Real 144 Hz (accumulator) | 480 | 72 | `0xc7c7eb7fbfe8e321` | yes | 0.0 |

Repeat run identical (`0xc7c7eb7fbfe8e321`); 479 ticks differs (`0xcda007026d5beb99`); 1/1920 s run digest differs (`0xa651a5314c7e50ee`). The contract is: quantize frame time to an integer inner-tick accumulator, index **all** contact/input positions by tick count, and keep outer-frame work read-only/input-only; then any outer cadence that executes the same tick sequence is bit-identical.

### 7.2 Small phase/alignment sensitivity (300 km/h)

Smooth 0.30 m kerb peak-excess change for a 1 mm shift (mean / max over 16 phases), and 5 cm kerb detection flip fraction over 2048 phases:

| Method | Smooth kerb peak change mean / max (1 mm) | Smooth kerb peak change max (1 cm) | 5 cm kerb hit fraction | Detection flips (1 mm) | Detection flips (1 cm) |
|---|---:|---:|---:|---:|---:|
| ray_960 | 0.99% / **2.12%** | 18.2% | 0.5762 | **2.29%** | 23.05% |
| probe3_960 | **2.02% / 24.19%** | 22.8% | 1.0000 | 0% | 0% |
| swept_max_960 | 0.99% / **2.16%** | 17.8% | 1.0000 | 0% | 0% |
| swept_weighted_960 | 0.41% / 0.83% | 6.7% | — | — | — |
| probe2_960 | — | — | 0.6895 | 2.29% | 23.05% |
| ray_1920 | — | — | 1.0000 | 0% | 0% |

A sparse 3-probe lattice has no coverage miss on a rectangular 5 cm kerb but its peak load is phase-sensitive up to **24%** for a 1 mm shift (discrete sample scalloping/peak skipping); swept_max is smooth (max 2.2% per mm, hit set never flips). A ray's hit set flips on 2.29% of phases for a 1 mm shift (and 23% for 1 cm), which is unacceptable for reproducibility/near-edge gameplay; swept coverage is phase-continuous.

### 7.3 Inner rate 960 vs 1920 Hz

| Speed | Method | Substep travel | 5 cm kerb miss | Max missed width | 0.30 m kerb peak-excess err mean | Travel err | Impulse err | Entry err |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 300 km/h | ray_960 / ray_1920 | 8.68 / 4.34 cm | 42.40% / 0% | 8.68 / 4.34 cm | -10.86% / -2.54% | -47.19% / -47.05% | -45.22% / -45.34% | +1.27 / +1.50 ms |
| 300 km/h | swept_max_960 / 1920 | 8.68 / 4.34 cm | 0% / 0% | 0 / 0 | -11.03% / -2.55% | +0.33% / -0.25% | +2.99% / +0.21% | -0.36 / -0.12 ms |
| 350 km/h | ray_960 / ray_1920 | 10.13 / 5.06 cm | 50.63% / **1.26%** | 10.13 / 5.06 cm | -15.29% / -3.72% | -42.77% / -42.86% | -40.69% / -41.11% | +1.00 / +1.25 ms |
| 350 km/h | swept_max_960 / 1920 | 10.13 / 5.06 cm | 0% / 0% | 0 / 0 | -15.52% / -3.80% | +0.37% / -0.13% | +3.81% / +0.47% | -0.37 / -0.14 ms |
| 361.8 km/h | ray_960 / ray_1920 | 10.47 / 5.23 cm | 52.24% / **4.48%** | 10.47 / 5.23 cm | -15.95% / -3.64% | -41.46% / -41.53% | -39.28% / -39.71% | +0.96 / +1.21 ms |
| 361.8 km/h | swept_max_960 / 1920 | 10.47 / 5.23 cm | 0% / 0% | 0 / 0 | -15.89% / -3.66% | +0.31% / +0.30% | +4.01% / +1.05% | -0.38 / -0.14 ms |

1920 Hz single ray still fails 5 cm kerbs above ~345 km/h (travel > 5 cm); 1920 Hz halves swept temporal peak error (still ~3-4% mean on a 0.30 m kerb) and doubles height evaluations. 960 Hz swept geometry is sufficient for coverage; use the extra rate only if narrow-kerb peak force accuracy is required.

### 7.4 Low-speed and stationary 5 cm kerb detection

- Moving crossing miss rates (kerb5 straight): at **0.5 / 5 / 15 m/s** the substep travel is **0.052 / 0.521 / 1.563 cm**; ray_960, probe2/3/7 and swept_max all have **0% miss** (single ray guarantees 5 cm up to 48 m/s = **172.8 km/h**).
- **Stationary** wheel (v=0), exact placement coverage over all positions where the kerb/patch overlaps the footprint:

| Method | Longitudinal 5 cm kerb placement detect | 2-D 5 cm × 5 cm patch anywhere under footprint | Samples/query |
|---|---:|---:|---:|
| ray_960 | 15.62% | **2.92%** | 1 |
| probe2_960 | 31.25% | 5.00% | 2 |
| probe3_960 | 46.88% | 7.91% | 3 |
| probe4_960 | 62.50% | 9.99% | 4 |
| probe7_960 | 100% | 17.07% | 7 |
| fp3x3_960 | 46.88% | 21.48% | 9 |
| fp3x5_960 | 46.88% | 35.04% | 15 |
| fp5x3_960 | 78.12% | 35.04% | 15 |
| fp5x5_960 | 78.12% | 57.17% | 25 |
| **fp7x7_960** | **100%** | **100%** | 49 |
| **swept_max_960** | **100%** | **100%** | **1 query** |
| swept_min_960 | 100% geometric, **0% load support** | 100% geometric | 1 query |

A stationary wheel needs the footprint itself to be the coverage query: swept rectangle guarantees any 5 cm kerb/patch under any part of the footprint (100%) for one query; the smallest point lattice that does the same in 2-D is **7×7 = 49 samples** (spacing 4.51 cm longitudinal × 4.67 cm lateral < 5 cm).

## 8. Experiment 4 — swept/continuous design variants, coverage and CPU cost

### 8.1 Coverage overlap/gap vs speed, chord and rate

`L_mean = 0.27025 m`, `d = v/f`, overlap `max(0, L−d)`, gap `max(0, d−L)`, always-caught width threshold `G = gap` (features wider than G are guaranteed caught; features narrower can slip; for a point ray `G=d`).

| Speed | Rate | d | Overlap | Gap / G | Continuous | Ray max missed | Swept 5 cm miss |
|---:|---:|---:|---:|---:|---|---:|---:|
| 300 km/h | 240 Hz | 34.72 cm | 0 | 7.70 cm | no | 34.72 cm | 7.77% |
| 300 km/h | 480 Hz | 17.36 cm | 9.66 cm | 0 | yes | 17.36 cm | 0% |
| 300 km/h | **960 Hz** | **8.68 cm** | **18.34 cm** | **0** | **yes** | **8.68 cm** | **0%** |
| 300 km/h | 1920 Hz | 4.34 cm | 22.68 cm | 0 | yes | 4.34 cm | 0% |
| 350 km/h | 240 Hz | 40.51 cm | 0 | 13.48 cm | no | 40.51 cm | — |
| 350 km/h | 480 Hz | 20.25 cm | 6.77 cm | 0 | yes | 20.25 cm | 0% |
| 350 km/h | **960 Hz** | **10.13 cm** | **16.90 cm** | **0** | **yes** | **10.13 cm** | **0%** |
| 350 km/h | 1920 Hz | 5.06 cm | 21.96 cm | 0 | yes | 5.06 cm | 0% |
| 361.8 km/h | 240 Hz | 41.88 cm | 0 | 14.85 cm | no | 41.88 cm | — |
| 361.8 km/h | 480 Hz | 20.94 cm | 6.09 cm | 0 | yes | 20.94 cm | 0% |
| 361.8 km/h | **960 Hz** | **10.47 cm** | **16.56 cm** | **0** | **yes** | **10.47 cm** | **0%** |
| 361.8 km/h | 1920 Hz | 5.23 cm | 21.79 cm | 0 | yes | 5.23 cm | 0% |

Front chord (26.59 cm) / rear (27.46 cm) shift the continuous-coverage threshold slightly: at 361.8 km/h minimum swept rate is 377.9 Hz (front) / 366.0 Hz (rear) / 371.9 Hz (mean); 960 Hz has 2.54× margin (front) to 2.62× (rear). The swept segment is continuously overlapping at 300-361.8 km/h at 960 Hz, so the exact max always-caught feature width is **0 m** (any positive width is caught). At 240 Hz the gap is 7.7-14.85 cm and features narrower than that can be missed.

### 8.2 Design variants at 960 Hz — coverage, cost and load

Point samples/query and measured Python query time (ns/query, this machine); all coverage exact over phase:

| Design | Evals/substep | Evals/s/wheel | 5 cm straight 300/350/361.8 | 5 cm edge clip | 5 cm 15° diagonal | 5 cm 15° edge | Raised-cos 5 cm 361.8 | Max missed width 300/350/361.8 | Measured ns/query |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| ray_960 | 1 | 960 | 42.4/50.6/52.2% | 100% | 40.4/48.9/50.6% | 100% | 58.8% | 8.68/10.13/10.47 cm | 372 |
| probe2_960 | 2 | 1,920 | 31.1/17.5/10.4% | 100% | 29.0/15.7/8.7% | 100% | — | 7.70/6.77/6.09 cm | 716 |
| probe3_960 | 3 | 2,880 | 0/0/0% | 100% | 0/0/0% | 100% | 0.62% | 3.85/3.39/4.38 cm | 1,029 |
| probe4_960 | 4 | 3,840 | 31.1/17.5/10.4% | 100% | 29.0/15.7/8.7% | 100% | — | 7.70/6.77/6.09 cm | 1,358 |
| probe7_960 | 7 | 6,720 | 0/0/0% | 100% | 0/0/0% | 100% | 0% | 3.52/2.27/1.58 cm | 2,055 |
| fp3x3_960 | 9 | 8,640 | 0/0/0% | 0% | 0/0/0% | 0% | 0.62% | 3.85/3.39/4.38 cm | 1,741 |
| fp3x5 / fp5x3 | 15 | 14,400 | 0/0/0% | 0% | 0/0/0% | 0% | 0% | longitudinal same as nu | 1,194 / 1,651 |
| fp5x5_960 | 25 | 24,000 | 0/0/0% | 0% | 0/0/0% | 0% | 0% | 1.92/3.37/3.04 cm | 1,575 |
| fp7x7_960 | 49 | 47,040 | 0/0/0% | 0% | 0/0/0% | 0% | 0% | 3.52/2.27/1.58 cm | 1,679 |
| **swept_max_960** | **1 query** (1-D analytic; heightfield cells below) | 960 queries | **0/0/0%** | **0%** | **0/0/0%** | **0%** | **0%** | **0/0/0** | **530** |
| swept_min_960 | 1 query | 960 queries | 0/0/0% geometric | 0% | 0% | 0% | 0% | 0 geometric; **load support fails** (75-87.5% miss 0.30 m kerb) | 519 |
| swept_weighted_960 | 1 query | 960 queries | 0/0/0% geometric | 0% | 0% | 0% | 0% | 0 geometric; peak -8/-64% | 1,006 |

Load validation at 300 km/h (8 phases, 1/7680 ref): `swept_max_960` travel/impulse errors on 1.03 m are -0.13%/+1.37% and on 0.30 m +0.33%/+2.99%; `fp3x3_960` matches probe3 on full strips (travel -0.95% 1.03 m, +14.8% 0.30 m, impulse +21.3%); `swept_weighted_960` peak-excess -8.1% / -64.2%, travel -32.6% / -68.7%; `swept_min_960` load-miss 75% on 0.30 m. The 1.03 m/0.30 m timing errors are -0.16 ms / -0.36 ms for swept_max vs +1.45 / +1.27 ms for ray_960.

### 8.3 Heightfield cell / triangle query cost vs point samples

For a 0.270 × 0.280 m footprint against a regular heightfield grid (2 triangles/cell), the oriented rectangle overlaps (SAT, three grid offsets):

| Cell size | Heading 0° cells mean / max | Heading 15° cells mean / max | Heading 90° cells mean / max | Triangles max | Comparable point samples |
|---:|---:|---:|---:|---:|---:|
| 5 cm | 40.3 / 49 | 45.0 / 46 | 40.3 / 49 | **98** | 3 / 7 / 15 points = 3-15 cell lookups |
| 10 cm | 13.7 / 16 | 16.0 / 17 | 13.7 / 16 | **32-34** | same |
| 25 cm | 4.0 / 4 | 4.0 / 4 | 4.0 / 4 | **8** | same |

An exact rectangle-overlap heightfield query touches ~14-17 cells (28-34 triangles) at a 10 cm terrain grid and ~40-49 cells (80-98 triangles) at 5 cm, versus 1-3 triangle/cell lookups per point sample. Thus swept rectangle overlap is **cheaper than a 3×3-5×5 point footprint** at coarse grids (25 cm: 4 cells vs 9-25 sample lookups) and comparable to 7 points at 10 cm grids, while being exact and phase-continuous. The single-query 1-D interval version (profile/strip or road ribbon) is O(1) analytic and costs about 1 height sample.

### 8.4 Smallest robust design summary

| Design | Hits 5 cm kerb at 300-361.8 km/h, straight + 15° + edge clip | Hits arbitrary 5 cm patch at v=0 | Evals/substep | Verdict |
|---|---|---:|---:|---|
| ray_960 | No (42-52% miss, 100% edge) | 2.9% 2-D | 1 | Reject |
| probe3_960 | No (100% edge, 0.62% raised-cos 361.8) | 7.9% 2-D / 46.9% long. | 3 | Reject alone |
| fp3x3_960 | Yes for full strip & 1 cm edge at 4 speeds | 21.5% 2-D | 9 | Minimum point footprint for edge clip, not stationary-robust |
| fp7x7_960 | Yes | 100% | 49 | Point-only conservative but expensive |
| **swept_max_960** | **Yes (0% everywhere, including raised-cos & edge)** | **100%** | **1 query** | **Recommended smallest robust design** |

## 9. Experiment 5 — edge cases

### 9.1 Kerb entry/exit at 15° and 90° (strip direction crossing angle)

- **Miss rates at 15°** (cross-section profile along strip normal, normal speed `v sin15° = 0.259v`): ray_960, ray_1920, probe3/7 and swept all have **0% miss** for 5 cm and 10 cm kerbs at 300/350/361.8 km/h (normal substep travel 2.25 / 2.62 / 2.71 cm < 5 cm). At **90°** (perpendicular, normal speed = v) miss rates equal the straight Exp 1 values: ray_960 **42.40% / 50.63% / 52.24%** (5 cm), ray_1920 0% / 1.26% / 4.48%, probe3/7/swept 0%; for 10 cm ray_960 0% / 1.26% / 4.48%, ray_1920 0%, probe/swept 0%.
- **Load/timing at 300 km/h** (reference continuous swept 7680 Hz):

| Angle | Kerb | Method | Peak-excess err mean | Travel err mean | Impulse err mean | Entry / exit err |
|---:|---|---|---:|---:|---:|---:|
| 15° | 1.03 m | ray_960 | +1.05% | **-25.63%** | -40.20% | **+7.85 / -7.86 ms** |
| 15° | 1.03 m | probe3_960 | +1.05% | -18.95% | -31.87% | +6.23 / -6.23 ms |
| 15° | 1.03 m | **swept_max_960** | **+1.05%** | **-0.02%** | **+1.49%** | **-0.04 / +0.04 ms** |
| 15° | 0.30 m | ray_960 | +0.35% | **-61.45%** | -69.30% | **+7.75 / -7.74 ms** |
| 15° | 0.30 m | swept_max_960 | +0.35% | -0.08% | +1.28% | -0.15 / +0.15 ms |
| 90° | 1.03 m | ray_960 | +0.10% | **-31.55%** | -33.69% | **+1.45 / -1.45 ms** |
| 90° | 1.03 m | swept_max_960 | +0.20% | -0.16% | +1.34% | -0.18 / +0.16 ms |
| 90° | 0.30 m | ray_960 | **-11.27%** | **-46.45%** | -44.37% | +1.30 / -1.26 ms |
| 90° | 0.30 m | swept_max_960 | -11.74% | -0.60% | +2.10% | -0.36 / +0.34 ms |

At 15° the footprint chord projects to a much longer effective contact (`L + W cot15° = 1.315 m`), so the ray's shape/timing error grows to 7.8 ms and 61% travel error even though it never misses; swept-max matches the reference.

### 9.2 Rumble strip resonance and aliasing

- Periodic rib fundamental Fourier amplitude = **2.933 mm** (mean lift 1.5625 mm); excitation frequency `f = v / 0.16 m`: 13.37 Hz at 7.70 km/h (wheel-hop region ~13.37 Hz), 2.45 Hz at 1.41 km/h (body region ~2 Hz), 520.8 Hz at 300 km/h, 607.6 Hz at 350, 628.1 Hz at 361.8.
- Quarter-car FRF: body acceleration peaks at **22.4 Hz / 12.9 km/h (1.021 m/s²)** and **2.47 Hz / 1.42 km/h (0.961 m/s²)**; tire-force amplitude peaks at **2.45 Hz / 1.41 km/h (609 N, 0.102× static)** near body bounce. At the wheel-hop 7.7 km/h excitation tire force amplitude is 679 N (0.114× static) and body accel 1.014 m/s²; at 300/350/361.8 km/h the linear tire-force amplitude per fundamental is **9,620 / 11,217 / 11,594 N (1.61 / 1.88 / 1.94× static)** because `ω c_t` dominates above ~300 Hz.
- Time-domain (0.25 s steady, 0.05 s warm-up; ray_960 aliases 520.8/607.6/628.1 Hz to 439.2/352.4/331.9 Hz):

| Speed | Method | RMS excess load | Peak load / ratio | RMS sprung accel | Alias Hz |
|---:|---|---:|---:|---:|---:|
| 300 km/h | ray_960 | 14,176 N | 55,609 N / **9.31×** | **5.27 m/s²** | 439.2 |
| 300 km/h | ray_1920 | 13,931 N | 55,566 N / 9.31× | 2.65 m/s² | 520.8 (under-resolved) |
| 300 km/h | ray_7680 | 13,772 N | 55,436 N / 9.28× | 1.51 m/s² | — |
| 300 km/h | swept_max_960 | 445 N | 6,475 N / 1.08× | 0.71 m/s² | 439.2 |
| 300 km/h | swept_weighted_960 | 1,503 N | 9,055 N / 1.52× | 0.66 m/s² | 439.2 |
| 300 km/h | swept_weighted_7680 | 1,497 N | 9,073 N / 1.52× | 0.17 m/s² | — |
| 350 km/h | ray_960 / ray_7680 | 15,280 / 15,326 N | 62,416 / 63,210 N (10.45/10.59×) | 4.96 / 1.30 m/s² | 352.4 |
| 350 km/h | swept_weighted_960 / 7680 | 1,746 / 1,750 N | 9,627 / 9,599 N (1.61×) | 0.40 / 0.17 m/s² | 352.4 |
| 361.8 km/h | ray_960 / ray_7680 | 15,508 / 15,656 N | 63,415 / 65,242 N (10.62/10.93×) | 8.30 / 1.29 m/s² | 331.9 |
| 361.8 km/h | swept_weighted_960 / 7680 | 1,812 / 1,809 N | 9,673 / 9,741 N (1.62/1.63×) | 0.44 / 0.17 m/s² | 331.9 |
| 7.7 km/h | ray_960 / ray_7680 | 894 / 885 N | 8,455 / 8,439 N (1.42/1.41×) | 1.08 / 1.09 m/s² | 13.37 |
| 7.7 km/h | swept_weighted_960 | 90 N | 6,109 N / 1.02× | 0.13 m/s² | 13.37 |

A point ray at 300-361.8 km/h is physically wrong for a ribbed rumble strip (it follows 5 cm rib edges with ~52 m/s ground vertical velocity, producing 10× static load spikes and badly aliased body acceleration); the footprint envelope is essential. Weighted enveloping is converged between 960 and 7680 Hz; max envelope over-lifts the whole strip to 1.08× static. Resonance itself is mild with the stiff tire damper (peak load ratio ~1.4 at 7.7 km/h).

### 9.3 Road edge 5 cm lower, wheel drop/landing, floor contact

- **Grass 5 cm lower (driving off edge at 54 km/h / 300 km/h):** all methods see tire load drop to **0 N**; airborne time is **38.3 ms** for ray_960 vs **29.1 ms** for bed5/ref at 54 km/h (ray loses support when its center leaves the edge; the footprint supports partially across 0.28 m, reducing airborne time by 9.2 ms), and 38.3 vs 36.5 ms at 300 km/h. Peak load after landing is 9,015 N (5 cm drop) with errors 0.138% ray / -0.051% bed5 (reference 9,010.9 N) at 54 km/h.
- **Drop and return step at 30 m/s:**

| Scenario | Ray_960 peak (err) | Bed3_960 | Bed5_960 | Bed7_960 | Ref bed15_7680 | Peak travel |
|---|---:|---:|---:|---:|---:|---:|
| 5 cm drop | 9,015.1 N (+0.034%) | 9,013.5 (-0.017%) | 9,013.9 (-0.004%) | 9,013.9 (-0.004%) | 9,014.0 N | 17.00 mm |
| 10 cm drop | 11,624.5 N (+0.019%) | 11,622.8 (-0.009%) | 11,623.2 (-0.002%) | 11,623.3 (-0.002%) | 11,623.4 N | 31.89 mm |
| 5 cm drop then 2 m grass then 5 cm step back up | 15,239.1 N (**+1.460%**) | 15,069.3 (-0.398%) | 15,104.1 (**-0.017%**) | 15,111.7 (+0.066%) | 15,105.7 N | 18.22 mm |

- **Floor contact (0.12 m high × 2.0 m smooth crest, 15 m/s, 0.10 m static floor clearance):**

| Case | Method | Peak tire load | Peak travel | Peak floor force | Max floor penetration | Simultaneous tire+floor time |
|---|---|---:|---:|---:|---:|---:|
| No floor contact | ray_960 | 21,426 N | 54.68 mm | 0 | 5.23 mm (geometric) | 0 |
| No floor contact | bed5_960 | 20,861 N | 53.35 mm | 0 | 4.76 mm (geometric) | 0 |
| No floor contact | bed15 ref | 20,826 N | 53.67 mm | 0 | 4.54 mm (geometric) | 0 |
| Floor enabled | ray_960 | 21,426 N | 47.27 mm | 706,718 N | 2.49 mm | 3.39 ms |
| Floor enabled | bed5_960 | 20,861 N | 46.59 mm | 650,507 N | 2.40 mm | 3.39 ms |
| Floor enabled | bed7_960 | 20,923 N | 46.67 mm | 656,707 N | 2.41 mm | 3.39 ms |
| Floor enabled | bed15 ref | 20,826 N | 47.11 mm | 337,178 N | 1.86 mm | 3.29 ms |

Floor contact engages while the wheel is still on the crest, carries 0.65-0.71 MN peak (reference 0.34 MN at 7680 Hz), cuts forced floor penetration by ~half and reduces suspension travel by ~6.7 mm; it prevents the body passing through the ground plane without adding energy. (Body-floor penalty at 960 Hz is stiff: `k=5e8 N/m`, `ωh≈0.93` in RK4, stable and converged to within ~25% of the 7680 Hz peak force on this 2.5 ms event.)

### 9.4 Barrier wall collision (large height discontinuity, 30 m/s, 960 Hz)

| Wall height | Mode | Peak vertical load / ratio to static | Peak vertical travel | Max vertical speed | Final vx | Peak wall force | Max wall penetration | Wall impulse |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 0.3 m | naive heightfield | 71,972 N / **12.05×** | 140.4 mm | **5.51 m/s** | 30.0 m/s (passes through) | 0 | 0 | 0 |
| 0.3 m | **wall-aware** | **5,972 N / 1.000×** | **0** | **0** | -4.34 m/s (rebound) | 31.01 MN | 53.9 mm | 83.6 kNs |
| 0.5 m | naive heightfield | 115,972 N / **19.42×** | 234.0 mm | **9.18 m/s** | 30.0 m/s | 0 | 0 | 0 |
| 0.5 m | wall-aware | 5,972 N / 1.000× | 0 | 0 | -4.34 m/s | 31.01 MN | 53.9 mm | 83.6 kNs |
| 1.0 m | naive heightfield | 225,972 N / **37.84×** | 468.0 mm | **18.35 m/s** | 30.0 m/s | 0 | 0 | 0 |
| 1.0 m | wall-aware | 5,972 N / 1.000× | 0 | 0 | -4.34 m/s | 31.01 MN | 53.9 mm | 83.6 kNs |

Naive footprint-height support falsely launches the car with 5.5-18.3 m/s vertical speed and 12-38× static vertical load while providing no horizontal stopping force. Wall-aware classification keeps the vertical tire load at exactly static (1.000×), zero vertical travel/speed, and resolves the collision horizontally (31 MN peak, 5.4 cm crush, 83.6 kNs impulse, truck rebounds at 4.3 m/s). Barrier contact must never be represented as drivable ground height.

## 10. Alternatives comparison (summary)

| Alternative | 5 cm kerb miss at 300/350/361.8 (straight) | Lateral edge / stationary 2-D patch | Load/timing vs 1/7680 ref (300 km/h) | Cost | Verdict |
|---|---|---|---|---|---|
| **Single center ray 960** | 42.4 / 50.6 / 52.2% | 100% / 2.9% | travel -31.6% (1.03 m), -47.2% (0.30 m); entry +1.45 ms; peak -10.9% on 0.30 m | 1 eval | Reject: tunneling, late/early contact, no footprint normals |
| Single ray 1920 | 0 / 1.26 / 4.48% | 100% / — | peak -2.54% on 0.30 m; travel still -47%; entry +1.50 ms | 2 evals | Still misses 5 cm above ~345 km/h; phase flips at edge; reject |
| 2/4 longitudinal probes | 31.1/17.5/10.4% | 100% / 5-10% | worse or similar to 3 probes | 2-4 evals | Reject (aliasing with 960 Hz travel) |
| 3 longitudinal probes | 0 / 0 / 0% (rect), 0.62% raised-cos 361.8 | 100% / 7.9% | travel -0.95% (1.03 m), +14.8% (0.30 m); impulse +21.3% on 0.30 m; peak sensitivity 24% per 1 mm shift | 3 evals | Reject alone: no lateral edge coverage, stationary gaps, phase sensitivity |
| 7 longitudinal probes | 0 / 0 / 0% | 100% / 17.1% | travel -0.16% (1.03 m), +3.2% (0.30 m) | 7 evals | Conservative longitudinal only; still no lateral edge/2-D stationary guarantee |
| **3×3..5×5 footprint probes** | 0 / 0 / 0% | 0% edge / 21-57% 2-D | fp3x3: travel -0.95% (1.03 m), +14.8% (0.30 m) | 9-25 evals | Minimum point design for edge clip; not stationary-robust; 5-25× ray cost |
| 7×7 footprint probes | 0 / 0 / 0% | 0% edge / 100% 2-D | similar to probe7 | 49 evals | Point-only conservative guarantee but 49× ray cost |
| Swept max envelope 960 | **0 / 0 / 0%** | **0% edge / 100% 2-D** | travel -0.13% (1.03 m), +0.33% (0.30 m); impulse +1.4-3.0%; entry -0.16/-0.36 ms; peak -11.0/-15.9% on 0.30 m (temporal) | **1 query** (~0.5 µs Python; 8-34 triangles at 10-25 cm grid) | **Recommended coverage/support height**, add wall classification; needs sub-tick interpolation or 1920 Hz for <3% short-kerb peak |
| Swept min envelope 960 | 0% geometric | 0% geom / load fails | load-miss 75-87.5% on 0.30 m; travel -64%, impulse -66%; entry +3.1 ms | 1 query | Reject: never lifts for narrow features; delays entry/exit |
| Swept weighted mean 960 | 0% geometric | 0% geom | peak -8.1% (1.03 m), -64.2% (0.30 m); travel -33%/-69%; impulse -34%/-76% | 1 query | Reject as support height; acceptable only as smoothing/filtering variant |
| Floor/wall naive vertical support | — | — | wall: 12-38× static false vertical launch, 0 horizontal impulse; floor needs explicit contact | — | Must classify steep discontinuities/walls and floor separately |

## 11. Recommendation for UnrealTour Step 2

1. **Replace the single center height probe with a footprint swept query per inner substep.** For straight/planar motion a 1-D interval `[x−L/2, x+L/2]` query against road strips/profiles (O(1) analytic) or a capsule/oriented rectangle `L×W` query against heightfield cells (8-34 triangles at 10-25 cm grids) gives **0% miss for any kerb width ≥ 0 at 300-361.8 km/h at 960 Hz** (overlap 16.6-18.3 cm, gap 0, continuous coverage margin 2.54-2.60× in travel vs chord). Return the **max-envelope support height** over the footprint, not min or uniform mean. If point sampling must be kept for interface reasons, do not use fewer than 7 longitudinal probes × 3 lateral rows (21 samples) for straight+edge coverage, or 7×7 (49) for any 5 cm patch stationary; both are far more costly than the swept query.
2. **Add wall/step classification in the same footprint pass.** If a sample's height jump exceeds ~0.12 m or local ground slope exceeds ~1.2 (45°), classify it as a barrier wall: produce a horizontal normal reaction at the wall plane and **exclude it from vertical tire support**. Without this, a footprint max-envelope on a 0.3-1.0 m wall gives 5.6-37.8× static vertical load and a 5.5-18.3 m/s vertical launch. Use a separate floor-contact constraint/penalty at ride-height clearance rather than treating the underbody as tire contact.
3. **Use ground-normal force directions and a small point bed only for distribution/moments.** For uneven ground, slope/bank, kerb edges and force-ledger moments, place 3×3-5×3 bed samples inside the already-detected swept footprint; each sample uses its local ground normal `n=(-∂H/∂x,-∂H/∂y,1)/|·|` and unilateral normal force, giving exact flat-ground equivalence (0 N / ~1e-12 Nm difference), exact `Mg cosθ` / `g sinθ` on slopes, and realistic contact centroids/moments. Do not use a single tilted ray on a kerb edge (3× lateral force, 4.5× roll-moment error) or a vertical-only contact on slopes (zero lateral force).
4. **Keep the fixed 1/960 s inner tick for coverage, and address narrow-kerb peak force separately.** At 960 Hz continuous coverage holds through 361.8 km/h with 2.5× margin. However a 0.30 m kerb at 300+ km/h has only a 0.36 ms envelope plateau; held-per-tick contact gives -11% mean / up to 44% max peak-excess error even for swept_max, while 1920 Hz reduces it to -2.6 to -3.8% mean (max 11%). Add sub-tick contact interpolation (evaluate the swept envelope at RK4 stage positions or at least a half-tick sample) and/or keep the Step 1 recommendation of RK4/implicit-midpoint for contact/suspension, or use 1920 Hz only for the contact path if <3% short-kerb peaks are required. Do not raise the whole loop rate blindly: 1920 Hz doubles contact evals and still only halves, not eliminates, the held-contact error.
5. **Determinism contract:** quantize frame time to an integer 1/960 tick accumulator, index contact/inputs by integer tick, and do not average/commit bodies at outer frames. All outer cadences that execute the same tick sequence then produce bit-identical state/tick digests (verified 30/60/120/240, irregular, uncapped jitter, 57/75/144 Hz → `0xc7c7eb7fbfe8e321`).
6. **Special cases:** on a ribbed rumble strip, envelop the footprint (weighted mean or a filtered max with known lift) rather than using a point ray; a point ray at 300+ km/h aliases and reports ~10× static load spikes. At 15° shallow crossings the normal travel is small enough that a ray hits, but footprint timing/shape errors remain large (7.8 ms, 61% travel error); the swept max matches the reference. For a stationary/low-speed wheel the footprint query is mandatory (ray covers only 15.6% longitudinal / 2.9% 2-D placements; swept covers 100%).

## 12. Limitations and assumptions

- Models are reduced-order: linear suspension (no progressive bump stop/digressive damper or ARB in the quarter-car load runs; bump-stop and nonlinear production suspension were covered in Step 1), independent unilateral tire springs, no tire horizontal slip/combined slip, no wheel spin/ABS, no unsprung gyroscopic effects, no 6-DOF coupled body in Dynamic runs (Exp 2 computes full-car force/moment ledger statically; Exp 1/3/5 use 2-DOF quarter-car). Results are contact-geometry/numerical proxies, not full Chaos/UnrealTour replays.
- Tire damping `c_t=1000 Ns/m` is assumed; on very sharp rectangular kerbs/ribs (5 cm) it produces extreme force spikes when a point follows the edge, which is itself evidence for enveloping rather than a calibrated peak load. Irregular/narrow feature peak forces should be re-validated with the production tire model after Step 2 code changes.
- Reference is 1/7680 s swept-max; convergence vs 1/15360 s is -0.07% peak-excess, -0.25% travel, -0.40% impulse. Reported peak/impulse errors on the 0.30 m kerb inherit that ~0.4% reference uncertainty, far below the 11-16% temporal error being measured.
- The task's approximate static corner loads (~5,959 N front / ~6,368 N rear) differ from the repo SU7Layout-derived values (5,772.8 / 6,170.9 N); using the task values would change the chord to 0.2700/0.2787 m (mean 0.2744 m) and shift load magnitudes ~3%; the repo-consistent values match Step 1's 27.0 cm mean chord. Kerb/rumble heights/widths are assumptions stated in section 3; real track kerbs have varying profiles.
- Wall/floor contact uses penalty/impulse models tuned for this study (`k_wall=1e8`, wall-aware classification 0.12 m/45°, floor `k=5e8 N/m` at 960 Hz). Peak wall force/penetration is a function of the penalty stiffness, not a vehicle crashworthiness result; the invariant tested is the absence of false vertical support/launch and the presence of horizontal reaction. Floor contact at 960 Hz is stiff (`ωh≈0.93`); production should use a constraint or sub-stepped floor solver.
- Ground heightfields are analytic idealizations (flat, smooth ramp/strip, vertical step, sinusoidal rib); no triangle-mesh quantization, cell-boundary bias, texture/roughness, or multiple simultaneous obstacle interactions beyond the 4-wheel ledger and single-wheel edge tests.
- Frequency-response resonance calculations are linearized around static preload (unilateral contact clamp omitted); time-domain rumble tests include the unilateral clamp and held-per-tick contact. Real-track rumble excitation is not purely periodic; pitch/level variations will smear the discrete excitation line.

## 13. Files and commit

- Added `Tools/ContactFootprintStudy.py` (standard-library Python 3; UE bundled 3.13.17; ~4 s; deterministic experiments; JSON + `TOUR CONTACT STUDY` rows).
- Added `Docs/PhysicsProgram/Step02-NumericsResults.json` (raw measured results, all experiments, exact phase coverage and tables).
- Added `Docs/PhysicsProgram/Step02-Numerics-ContactValidation.md` (this document).
- No C++/existing tool/doc edits; committed locally on `orca/contact-numerics`, not pushed; worktree clean after commit.
