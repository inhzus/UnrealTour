# Production SU7 Ultra · 400 m calibration

**Recommendation** — integrate the revised shaft envelope provisionally. On the shared gameplay path at 120 Hz it changes the 400 m result from **8.972 s at 272.32 km/h** to **9.248 s at 253.07 km/h**. That leaves +0.118 s and −0.18 km/h against Autohome under a standing-start, instantaneous-speed interpretation. Under a last-66-ft average the speed residual is −1.97 km/h. Treat the agreement as approximate. The published run lacks enough instrumentation detail to distinguish those cases.

This supersedes the performance figures in `UltraRuntime.md` and `UltraRacing.md`. Both remain historical baselines. This follow-up changes one motor-map function and its parameters. It leaves inputs, simulation mass, contact code, AI, limits, thermal proxy, HUD and fixtures alone.

## What the references support

| Source | Observation | How to use it |
|---|---|---|
| [Autohome production test](https://www.autohome.com.cn/drive/202503/1304491.html) | SU7 Ultra, 2.36 t curb. Straight-line mode, indicated 96% SOC before 0–100, wheelspin. Best 2.36 s to 100 and 5.82 s to 200. | Subtract best splits for a **proxy** 3.46 s interval. Separate best runs can bias it. Grip was already calibrated on launch. |
| [Same test, different venue](https://www.autohome.com.cn/drive/202503/1304491.html) | Badaling airport lacked braking room. Autohome moved the **400 m** test to Shougang Racing Valley, Qinhuangdao. 9.13 s, 253.25 km/h. | Distance and reported finish speed are explicit. Actual test weight, 400 m SOC, pack temperature, software/mode, tire option and pressure, slope, wind, launch trigger, instrument and averaging window remain unverified. Never combine these into one measured trace. |
| [Yiche test](https://www.yiche.com/zhai/2286078) · [published summary](https://auto.ifeng.com/c/8hPDIptuDM9) | 2025 Ultra 630 km variant, Jingang strip, sunny 10 °C, 0.6 m/s wind, 2.9 bar P Zero Elect XM. 2.50/5.94 s, 7.89 s and maximum 235.16 km/h over **300 metres**. | Separate outlet and distance. Interval proxy 3.44 s. No verified SOC, wind direction, payload, launch trigger or speed filter. Maximum and endpoint coincide in our monotonic run. |
| [Xiaomi production announcement](https://www.mi.com/uk/discover/article/?id=4361) · [later clarification](https://www.mi.com/ke/discover/article/?id=5205) · [launch results, slide 28](https://ir.mi.com/system/files-encrypted/nasdaq_kms/assets/2025/03/18/6-16-00/Xiaomi%20Corp_24Q4_ER_ENG%20vF.pdf#page=28) | 1548 PS, design 350 km/h, later >359, 1.98 s with a foot subtracted, 5.86 s to 200, 30.8 m stop. [Contemporary press](https://www.autohome.com.cn/news/202502/1303982.html) also quotes 9.23 s over 400 m. | Production claims. No confirmed common rollout for 200 or 400. Exclude Max, prototype and track-record runs. No equivalent full speed trace. |

**Timing sensitivity at 120 Hz.** Time starts on the first full-pedal frame after settling. Interpolate time and chassis velocity at world-X crossings. A foot is 0.3048 m, or 0.230 s here. [Racelogic explains selectable rollout](https://support-centre.racelogic.co.uk/motorsport/kb/one-foot-rollout/). [NHRA documents 66 ft between beams](https://media.nhra.com/wp-content/uploads/CWDRS21-MediaGuide.pdf#page=374). The latter is a sensitivity test only. Neither describes Autohome's actual configuration.

| Interpretation | Before s | Before km/h | After s | After km/h |
|---|---:|---:|---:|---:|
| Rest to 400 m, instantaneous | 8.972 | 272.32 | 9.248 | 253.07 |
| Same, final 20.1168 m divided by traversal time | 8.972 | 270.14 | 9.248 | 251.28 |
| Start after a foot, same finish | 8.742 | 272.32 | 9.018 | 253.07 |
| Start after a foot, then measure a full 400 m | 8.746 | 272.39 | 9.023 | 253.13 |
| Quarter mile, 402.336 m, instantaneous | 9.003 | 272.83 | 9.281 | 253.49 |
| Quarter mile, last 66 ft average | 9.003 | 270.66 | 9.281 | 251.70 |

Averaging removes only 2.18 km/h of the original +19.07 km/h at 400 m. Extending the distance increases the discrepancy. Rollout mainly affects time. The raw 0–100 is +0.029 s against Autohome. With rollout it is 2.159 s, +0.179 s against Xiaomi. To 200 the revised model gives 5.839 s raw and 5.610 s with rollout. Comparison to Xiaomi depends on the unknown 200 timing convention.

## Why change the map

The old model delivered 1104 kW at the wheels from about 140 through 350 km/h. Its 100–200 took only 2.991 s. Neither its pack nor its overload allowance bound acceleration at 400 m. A peak specification does not establish that all three drives maintain peak power to 97% of maximum rpm. [Traction motor design literature](https://www.sciencedirect.com/science/article/abs/pii/S0196890409000260) describes a reduced-power region at high speed. [PMSM field weakening](https://www.mdpi.com/1996-1073/15/19/7254) explains current and voltage limits. Neither source supplies a Xiaomi map.

**Empirical approximation.** Keep each shaft's torque and power peaks and the existing final 3% smooth RPM taper. Use angular speed ω in rad/s, base speed ωb = Ppeak/Tstall, and one dimensionless coefficient shared by all three machines.

```text
r = max(0, |ω| / ωb − 1)
Pavailable = Ppeak / (1 + a × r)
Tlimit = taper × min(Tstall, Pavailable / |ω|)    [stall limit at zero]
```

This compresses the unknown plateau and reduced-power regions into a single smooth power decline above the knee. It bounds torque and converges toward inverse-square torque at high RPM before cutoff. It also bounds regen. The separate 400 kW regen budget still governs hard stops. `Step` solves at loaded tread speed and `FullDriveN` uses the same map in the racing envelope. No distance, elapsed time, controller or track selector enters the map.

`Tools/EstimateUltra.py` uses a 10 ms, two-axle, straight-line calculation with 0.50 m effective force height, 3.00 m wheelbase, static front fraction 1.45/3, load transfer, saturation, slip and power limits. It excludes redline taper, transient suspension and thermal history, so use it only through 400 m. Choose **a = 0.20** on a 0.00–0.30 grid spaced by 0.05 using only absolute error to the 3.46 s interval. The grid predicts 3.334, 3.450 and 3.567 s at 0.15, 0.20 and 0.25. At 0.20 it predicts 9.246 s and 253.07 km/h. At zero it reproduces 8.970 s and 272.33 km/h. Gameplay below provides the actual comparison.

The 300 m and 400 m observations were visible during investigation and excluded from the numerical fit. Blind validation would require a new independent run. The single coefficient can absorb separate causes including rotating inertia, control strategy, tire slip and speed-dependent losses. Do not infer a measured inverter or motor characteristic from this fit.

## Parameter and force audit

- **Published.** [2025 standard Ultra specification](https://ai.autohome.com.cn/series/7915/params) lists 2360 kg curb, 265/35 R21 and 305/30 R21 tires, 93.7 kWh nominal, 288 kW/500 N·m front and 850 kW/1270 N·m rear. The two rear drives are modeled identically at 425 kW/635 N·m each. Total 1138 kW agrees with 1548 metric PS within rounding. [Test car plate and axle figures](https://www2.autoimg.cn/chejiahaodfs/g31/M03/4E/2D/620x0_1_autohomecar__ChtlyGfILXWAbhsXAAdqAfDC-1g410.jpg) confirm 1138 kW and 1770 N·m. [The acceleration plot](https://www2.autoimg.cn/chejiahaodfs/g31/M06/6E/3C/620x0_1_autohomecar__ChxoHWfJAgSAE-M8AAL4ToYRixg072.jpg) ends at 100 km/h. [Xiaomi](https://www.mi.com/uk/discover/article/?id=4361) gives 27,200 rpm V8s and pack maxima of 1330 kW and 800 kW at 20% charge. [Earlier family data, p. 117](https://ir.mi.com/system/files-encrypted/nasdaq_kms/assets/2024/04/25/5-36-08/2023%20Annual%20Report.pdf#page=117) supports 21,000 rpm for V6s but describes a 275 kW motor. Treat that front rpm limit as provisional on this 288 kW car.
- **Inferred and estimated.** Shaft knees are 5500/6391 rpm front/rear. Assumed reductions 7.5/9.5 and loaded radius 0.350 m versus nominal unloaded 0.359/0.358 m imply zero-slip redlines near 369/378 km/h. Wheel torque is shaft torque × ratio × 0.97 efficiency. The front splits equally. Add 75 kg driver. Dry μ = 1.22 at 6 kN, load-sensitive, combined-circle limit with steering priority. Slip ratio = 0.10 × longitudinal drive force / available grip in acceleration. No independent wheel inertia. No measured coast trace supports changing CdA 0.72 m², Crr 0.013, downforce area 0.48 m² or density 1.225 kg/m³. At 350 the last two aero assumptions imply 2779 N down, near the published maximum equivalent to 285 kg at unspecified speed.
- **Energy proxy.** 90 kWh usable, 2 kW auxiliaries, 0.928 motor/inverter efficiency, 0.80 recovery, 600 kW assumed sustained DC. Excess-energy capacity (1330 − 600) kW × 15 s = 10.95 MJ, recovering at up to 50 kW. No pack temperature model. At 400 m the original and revised runs retain about 6.73 and 8.14 MJ and 93.17% and 93.55% SOC. Both still have a 1330 kW limit. A lower continuous limit alone cannot explain the original result while that allowance remains. Regen is part of braking. Friction fills the difference.

**One input varied at a time** in the offline solver. Ranges below are engineering stress cases, with all other variables fixed. They give no statistical confidence interval. Ratios that would contradict the observed top speed are useful for local sensitivity only.

| Input range | Old 400 m km/h | Revised 400 m km/h |
|---|---:|---:|
| Mass 2360–2535 kg | 269.3–274.6 | 250.6–255.0 |
| CdA 0.62–0.82 m² | 271.1–273.6 | 251.9–254.2 |
| Rolling coefficient 0.010–0.016 | 271.9–272.7 | 252.7–253.5 |
| Peak slip 6–14% | 270.5–274.2 | 251.3–255.0 |
| Radius 0.34–0.36 m | 272.3–272.3 | 252.3–253.8 |
| Both gear ratios ±5% | 272.3–272.3 | 251.8–254.4 |
| Gear efficiency 94–99% | 269.8–274.0 | 250.9–254.5 |
| Reference dry μ 1.15–1.30 | 271.2–273.3 | 252.2–253.9 |
| DC ceiling fixed at 800 / 600 kW from launch | 238.4 / 217.3 | 238.4 / 217.3 |
| Map coefficient 0.15–0.25 | — | 249.6–257.0 |

The fixed DC cases extend the modeled 100–200 to 4.50 / 6.10 s. A flat battery ceiling would also suppress mid-speed power. Retain the published high-charge ceiling. A change of one grid step in the fitted coefficient moves finish speed by around 4 km/h. That alone exceeds the residual.

**Force audit from gameplay at 120 Hz.** Drive is gross tractive force. Wheel power includes slip. Forward power before road load is drive × chassis speed.

| Point | Drive N | Drag N | Rolling N | Driven wheel kW | DC kW |
|---|---:|---:|---:|---:|---:|
| Old 400 m | 13913 | 2524 | 332 | 1104 | 1228 |
| Revised 400 m | 10952 | 2179 | 329 | 800 | 891 |
| Revised 300 km/h | 8673 | 3063 | 337 | 745 | 830 |
| Revised 350 km/h | 6969 | 4168 | 346 | 694 | 773 |
| Revised terminal | 4794 | 4453 | 349 | 491 | 547 |

At a matched 253.25 km/h the nearest frames show 14.91 → 10.94 kN gross drive. At the revised 400 m crossing a representative front wheel carries 5.18 kN and a rear wheel 7.48 kN. Slip is 2.28% front and 4.49% rear. At about 14,714/19,042 rpm, front shaft torque is 140 N·m and each rear 153 N·m, roughly 1.46 and 4.02 kN drive per wheel. Useful power ≈770 kW, ≈30 kW slip loss. The plateau needs ≈482 kW at ground speed, below the assumed sustained capability. The scalar force residual of about −8 N comes from applying downforce along the pitched body axis. No forced velocity or raised cap.

## Isolated gameplay results

NullRHI, UE 5.9 Win64 Development Editor. Same 10 km level dry runway, still air, settled from rest, 96% initial SOC, full regular throttle for 60 s, coast 10 s, brake to <0.05 m/s. No controller steering. Times in simulation seconds from pedal. Velocity is longitudinal world X checked against frame displacement. This is a physics test without rendered or keyboard automation.

| Metric, 120 Hz | Before | Revised | External check |
|---|---:|---:|---|
| 0–100 / 200 s | 2.389 / 5.380 | 2.389 / 5.839 | Autohome 2.36 / 5.82 |
| 100–200 s | 2.991 | 3.450 | Yiche proxy 3.44 |
| 300 m s / km/h | 7.590 / 248.00 | 7.768 / 232.88 | Yiche 7.89 / 235.16, residual −0.122 s / −2.28 km/h |
| 400 m s / km/h | 8.972 / 272.32 | 9.248 / 253.07 | Autohome 9.13 / 253.25 |
| 0–300 / 350 s | 10.816 / 15.174 | 13.992 / 23.214 | No matched timed reference verified |
| Peak / last 5 s mean km/h | 363.70 / 363.70 | 361.77 / 361.77 | Production claim >359 |
| Continuous >300 s / m under power | 49.175 / 4918.49 | 46.000 / 4529.65 | Required ≥5 s |
| Coast 10 s final km/h / m | 303.14 / 921.42 | 301.76 / 916.89 | Different initial speeds |
| Matched coast 350→320 s | 4.885 | 4.885 | Same road loads |
| Brake 100→0 / 200→0 m | 32.226 / 125.198 | 32.225 / 125.198 | Autohome asphalt 33.98, concrete 35.67 from 100 |
| Peak DC / regen kW | 1228 / 400 | 1122 / 400 | Regen is mechanical absorption before recovery efficiency |

These stopping distances are interpolated parts of a single full-brake stop from just over 300. Independent 110/210 approaches, fade and actual tire-specific braking remain unverified. The model stops 1.75 m shorter than the asphalt test and 1.43 m longer than Xiaomi's best claim. Retain this difference until surfaces and protocols are matched.

| Revised Hz | 0–200 s | 400 m s | 400 m km/h | 0–300 s | 0–350 s | Peak km/h | >300 s | Brake 100 / 200 m |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 30 | 5.831 | 9.244 | 253.19 | 13.972 | 23.185 | 361.772 | 45.967 | 32.18 / 125.09 |
| 60 | 5.837 | 9.246 | 253.11 | 13.985 | 23.204 | 361.772 | 45.983 | 32.20 / 125.15 |
| 120 | 5.839 | 9.248 | 253.07 | 13.992 | 23.214 | 361.770 | 46.000 | 32.23 / 125.20 |
| 240 | 5.841 | 9.249 | 253.05 | 13.995 | 23.219 | 361.770 | 46.000 | 32.23 / 125.20 |

Four contacts throughout. Maximum drift <1 mm. Largest yaw rate 0.041°/s occurred at 30 Hz near rest. Speed spread at 400 m 0.143 km/h. Fixed-rate consistency says nothing about stalls or discontinuous surfaces.

## Silverstone regression

Nine launches, 25 complete laps on the same flattened geometry. All passed `TestRacingDriver.py` including four contacts, no chassis impacts or recovery, valid sectors and positive estimated 5 × 2 m footprint clearance. The test uses the shared car for both drivers. Uncapped unless stated. The original driver uses its normal 173 km/h benchmark.

| Mode | Old first flying s | New standing s | New flying s | New peak km/h | Min gap m |
|---|---:|---:|---|---:|---:|
| Racing 30 Hz | 156.050 | 157.250 | 155.447 / 156.137 | 267.65 | 0.792 |
| Racing 60 Hz | 156.083 | 157.212 | 155.481 / 156.170 / 156.127 | 267.49 | 0.776 |
| Racing 120 Hz | 156.097 | 157.220 | 155.487 / 156.193 | 267.34 | 0.770 |
| Racing 173, 60 Hz | 162.289 | 164.543 | 162.357 / 162.357 / 162.356 | 172.22 | 0.778 |
| Original 173, 60 Hz | 224.167 | 226.407 | 224.350 | 172.28 | 5.013 |
| Racing 120 cap, 60 Hz | 193.488 | 194.837 | 193.341 | 118.69 | 0.779 |
| Racing grip ×0.8, 60 Hz | 195.266 | 198.590 | 195.337 / 195.333 | 235.19 | 0.988 |
| Racing offset −4 m, 60 Hz | 156.079 | 157.633 | 155.443 | 267.46 | 0.781 |
| Racing offset +4 m, 60 Hz | 156.074 | 157.394 | 155.450 | 267.32 | 0.780 |

At 60 Hz the uncapped standing peak fell from 281.77 to 267.49 km/h. Median flying time changed from 156.040 to 156.127 s. Flying spread **increased from 0.114 to 0.688 s**. Lower early power delays the first empty overload allowance from 133.05 to 244.47 s, moving the transition into the first flying lap. The three flying peaks are 247.85, 243.25 and 243.21 km/h. End charge changed from 56.41% to 56.12%. First flying sectors changed from 47.432 / 64.038 / 44.613 to 47.104 / 63.738 / 44.640 s, with braking above 3% for 75.95 → 76.75 s. The thermal proxy strongly affects lap comparisons. Match starting charge and overload state for future steady-lap tests. No 300 km/h circuit target.

## Reproduce and integrate

Apply **4f47fb7** (measurement and sensitivity tools) then **db207c1** (gameplay and editor tests) on top of **b18ad47**. Only `Vehicle/Physics/UltraDrive.h`, `UltraDrive.cpp` and `UltraDriveTests.cpp` change at runtime or build time. Retain the shared torque map in both planning and tire-force evaluation. Revert the second commit to restore the old curve while keeping the audit tools. Do not apply a second derating in the racing driver.

Use `Build.cmd`, then the unattended commands in `Docs/UltraRuntime.md` and `Docs/UltraRacing.md` with fresh output paths. For this run each UE process used a separate worktree from the playable build, NullRHI, fixed dt and a local `-ModelContextProtocolPort` of 19837 or 19838. Use the table's rates, offsets, caps and lap counts. The original driver uses `-TourAILaps=2` alone. Others use `-TourAI` and `-TourAILaps=N` with optional `-TourAIGridOffsetM`, `-TourCap` and `-TourGripScale`.

```powershell
.\Check.cmd -ExistingBuild
python Tools/EstimateUltra.py
python Tools/TestUltra.py Saved/Ultra/straight30 Saved/Ultra/straight60 Saved/Ultra/straight120 Saved/Ultra/straight240
python Tools/TestUltra.py --reference Saved/Ultra/map30 Saved/Ultra/map60 Saved/Ultra/map120 Saved/Ultra/map240
python Tools/TestRacingDriver.py Saved/Ultra/maprace60 Saved/Ultra/mapmatched60 Saved/Ultra/mapless60 Saved/Ultra/maprace30 Saved/Ultra/maprace120 Saved/Ultra/mapdefault60 Saved/Ultra/mapcap60 Saved/Ultra/mapleft60 Saved/Ultra/mapright60
```

- Build succeeded. `Check.cmd -ExistingBuild` exited 0, eight editor tests succeeded including ProductionUltra and RacingPlan. Smoke, lane probe (157.18 km/h peak, 75.15 m braking) and lap (261.254 s) passed. As in the baseline, the check script logged a startup condition error and port 8000 listener conflicts. No completed automation test reported failure. No running games were stopped.
- Both straight batches passed rate, continuity, grip, force-sum, shaft, DC and energy checks. Optional `--reference` applies the prior V1 bands 9.13 ±0.45 s, 253.25 ±8 km/h and 33.98 ±3 m. Original 120 Hz fails the speed band as expected. Revised passes at all four rates. These screens assume an instantaneous endpoint and approximate brake comparability.
- Local evidence under `Saved/Ultra` includes each directory above with `game.log` and `power.csv`, plus race `telemetry.csv`. Summaries are `before.txt`, `after.txt`, `prior-reference.log`, `sensitivity.csv`, `calibration-races.txt`, `followupbuild.log` and `check-followup.log`. The original `straight120` and integrated `confirm120` power captures have identical SHA-256 `ab722eec6947f987ce3975d2c4daf9f18d20088144338f2a78e82ab5374bd8fe`. Revised `map120` is `5eeae44ae7d71198005448d0d6dc91a220c2377a4abddebb6bbafc6349ad7f6f`.
- Next, seek synchronized wheel or hub power, GPS, pack current/voltage, temperature, SOC, actual ratios, road grade, tire pressures and timing configuration from a standard production car. Freeze this map before comparing additional runs, particularly 200–300 km/h, coastdown in both directions and repeated laps. Rerun straight and circuit checks after merging wheel support. All 3072 raised-kerb cases still require the merged sampling branch.
