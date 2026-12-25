# AI 2.0 深度根因诊断与系统架构设计报告

- **诊断基准**：`main` (`5f5e50c`)，银石 GP 赛道（含 `ada7abe` FIA 拓宽弯角与 `efedcb7` 49.5 mm 3D 路肩），Huracán GT3 EVO2（Step 10 物理与 BoP），60 Hz 固定步长无头遥测采集（`Saved/AI2Diag/`，复现脚本见 [AI2Diag.py](Tools/AI2Diag.py)）。
- **任务范围**：纯诊断与架构设计（零 C++ 生产代码改动，不触碰 canonical `main`）。

---

## 0. 归因裁决（Attribution Verdict）

> ### **裁决结论：`CROSS_TEAM_PHYSICS_AND_AI`（建议立即升级至 `infra` 团队主导 `physics` + `ai` 跨团队统一架构设计）**

依据 Owner 的严格归因原则（不许在 AI 内部写 hack 绕过物理缺陷），60 Hz 实测遥测证实两个问题具有清晰的跨部门边界：

| 问题 | 根因归属 | 核心证据摘要 | 是否需 `infra` 跨团队立项 |
|---|---|---|---|
| **问题 1A：弯道降档严重顿挫** | **物理主导 + AI 放大（`physics` + `ai`）** | 物理端存在 4 处显式不连续（降档无负向离合器限幅导致后轴 `Fx` 单帧暴冲 `-3,178 N` / `21.3 g/s`、弯道 `|Qy|≥0.17` 旁路轮胎纵向松弛、高侧向 G 下仍自动降档、三套互不一致的刹车优先断油死区导致 `37.5 g/s` 阶跃）；AI 端 `TrailTrim` 抖动（154–232 次/圈）叠加放大。 | **必须升级 `infra`**（需 `physics` 与 `ai` 统一接口与验收指标） |
| **问题 1B：弯道速度潜力未挖尽** | **纯 AI 规划与控制（`ai` 主导；赛道几何差异属 `track` 基准背景）** | `TourMode` 额外叠加 7 Hz 转向滤波（143 ms 滞后）+ `Recovery/Confidence/OverspeedBlend` 构成**欠转向-满刹死亡螺旋**，导致 `High` 竟比 `Medium` 慢 `0.65 s`（Stowe `-27.4 km/h`、Copse `-19.3 km/h`、Brooklands `-18.2 km/h`）；`ExitCurvatureWeight` 过高引发曲率尖峰。纯弯道弧段即留有 **~8.1 s/圈** 物理可挖空间。 | 可由 `ai` 主导实现，纳入 `infra` 统一 AI 2.0 验收 |
| **问题 2：相近 AI 一圈差距 >1 秒** | **纯 AI 赛事控制与性格标定（`ai` 主导；尾流接口需复用 `physics` 已有 `AeroDraft`）** | **两台 100% 完全相同的车**第 1 圈差距高达 **`+1.82~+2.27 s`**（第 2 圈仅 `0.000~0.010 s`）！其中 `8 m` 发车交错仅占 **`0.136 s`**，**93%（`1.7~2.1 s`）** 来自发车后 1 秒内触发 `EvaluateRacecraft` 并将 `EffectiveAccelPlan` 强制清零（起步松油/制动）；另有 `PrecisionPace` 与 `ApexHunter` 净空速差高达 **`4.23 s/圈`**（本应等圈速不同风格）。 | `ai` 主导改造，复用 `UltraDrive` 既有 `VS.AeroDraft` 接口接入尾流 |

---

## 1. 问题一诊断：弯道降档顿挫与弯道速度潜力

### 1.1 弯道降档顿挫实测数据（Silverstone GT3 Lap 2，60 Hz）

通过 [AI2Diag.py](Tools/AI2Diag.py) 同步读取 Chaos 子步合力账本（`loop_force_fwd_N`）与刚体运动学加速度（`ax_kin_g`），两者计算的纵向加加速度（Jerk `|da_x/dt|`）完全一致（误差 `<0.03 g/s`）：

| 工况窗口（Lap 2） | GT3 Medium 均值 / P95 / 峰值 (`g/s`) | GT3 High 均值 / P95 / 峰值 (`g/s`) | 物理/工程对照参考 |
|---|---|---|---|
| **降档窗口 `[-100, +200 ms]`** | `1.87` / **`7.85`** / **`21.34`** | `0.98` / `3.54` / **`17.66`** | 成熟赛车仿真/实车 GT3 顺畅降档目标：`≤ 3.5–5.0 g/s` |
| **升档窗口 `[-67, +133 ms]`** | `5.25` / `15.23` / `37.53` | `5.10` / `16.30` / `35.68` | 含部分出弯油门-刹车死区跳变叠加 |
| **非换挡制动段** | `1.59` / `6.29` / `32.67` | `1.78` / `7.01` / `43.14` | 峰值由刹车优先硬断油与踏板抖动造成 |
| **全圈非换挡基线** | `0.57` / `2.44` / `32.67` | `0.73` / `2.57` / `43.14` | — |
| **刹车优先死区跳变次数（`brake` 跨 `0.02` 且 `thr>0.05`）** | **25 次/圈**（峰值 **`37.53 g/s`**） | **31 次/圈**（峰值 **`35.68 g/s`**） | 应为 **0 次/圈** |
| **弯中踏板方向反转（抖动）** | 刹车 **154 次** / 油门 **41 次** | 刹车 **232 次** / 油门 **26 次** | 成熟平滑控制器应 `< 15 次/圈` |

#### 关键弯道降档事件逐弯对比（GT3 Medium Lap 2）

| 弯角 | 桩号 (`m`) | 挡位 | 车速 (`km/h`) | 刹车 | 侧向 `\|ay\|` (`g`) | 后轮侧滑 `\|Qy\|` | 转速 `RPM0→1` | 后轴 `Fx`（前→补油→接合, `kN`） | `Δax` (`g`) | 峰值 `\|jx\|` (`g/s`) | 特征归类 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| Vale (T16) | 5324.7 | 5→4 | 142.8 | 0.51 | **0.06** | **0.02** | 5031→5823 | `-7.53 → -7.44 → -8.35` | 0.11 | **6.7** | 直线降档（有松弛滤波） |
| Vale (T16) | 5342.2 | 4→3 | 118.1 | 0.50 | **0.03** | **0.01** | 5019→5911 | `-7.16 → -7.11 → -7.78` | 0.09 | **3.6** | 直线降档（有松弛滤波） |
| **Village (T3)** | **729.5** | **3→2** | **91.6** | **0.26** | **0.98** | **0.27** | **4744→5907** | **`-4.12 → -3.39 → -7.07`** | **0.41** | **21.3** | **弯中离合器负向猛砸 + 无松弛** |
| **Vale (T16)** | **5360.4** | **3→2** | **91.5** | **0.27** | **0.74** | **0.18** | **4816→6037** | **`-4.89 → -4.29 → -7.14`** | **0.39** | **17.3** | **弯中离合器负向猛砸 + 无松弛** |
| **The Loop (T4)** | **869.2** | **3→2** | **91.0** | **0.31** | **1.04** | **0.29** | **4804→5898** | **`-4.34 → -4.09 → -6.56`** | **0.30** | **15.8** | **弯中离合器负向猛砸 + 无松弛** |
| **Maggotts (T10-11)** | **3589.8** | **5→4** | **134.8** | **0.21** | **1.40** | **0.43** | **4660→5461** | **`-3.15 → -2.74 → -4.35`** | **0.63** | **15.6** | **高 G 弯中降档 + 踏板跳变** |
| **Luffield (T7)** | **1983.0** | **4→3** | **112.0** | **0.21** | **1.30** | **0.35** | **4654→5518** | **`-2.91 → -2.53 → -5.32`** | **0.23** | **12.3** | **高 G 弯中降档** |
| **Brooklands (T6)** | **1831.5** | **4→3** | **103.6** | **0.15** | **1.29** | **0.44** | **4305→5183** | **`-2.37 → -2.16 → -4.27`** | **0.36** | **11.7** | **高 G 弯中降档** |
| **The Loop (High)** | **898.2** | **2→1** | **67.1** | **0.24** | **1.25** | **0.38** | **4554→6078** | **`-1.57 → -1.46 → -6.21`** | **0.55** | **17.7** | **离合器猛砸 + AI 刹车抖动叠加** |

#### 60 Hz 逐帧铁证：`Village (T3) 3→2`（GT3 Medium）

```text
df    t_s    S_m  G   RPM ShCut  Thr  Brk  V_kph  RearFx  FrontFx  axF_g    jxF  ay_g   Qy
-4 150.350 727.8  3  4804  1.00 0.00 0.25   93.4   -4049    -5594  -0.81   +0.1  0.94 0.25  <- 降档前稳态循迹刹车
-3 150.367 728.2  3  5114  1.00 0.00 0.25   92.9   -3388    -4808  -0.70   +6.8  0.95 0.25  <- [物理1] ShiftBlipTimer>0，发动机制动硬阶跃归零 (+661 N)
+0 150.417 729.5  2  5907  0.26 0.00 0.26   91.6   -3896    -5096  -0.76   -2.0  0.98 0.27  <- 2 档犬齿接合，进入 ShiftEngageTimer
+1 150.433 729.9  2  6029  0.43 0.00 0.22   91.0   -7074    -5156  -1.01  -15.3  0.97 0.27  <- [物理2] 刹车反而减小(0.26->0.22)，RearFx 暴冲 -3,178 N!!
+2 150.450 730.3  2  6033  0.72 0.00 0.23   90.6   -3437    -4247  -0.66  +21.3  0.99 0.27  <- [物理3] 单帧回弹 +3,637 N -> +21.3 g/s 剧烈顿挫!!
```

#### 降档顿挫精确代码根因（`file:line` 证据链）

1. **[Physics — P0] 降档接合缺少负向离合器惯性扭矩限幅**（[UltraDrive.cpp:1082-1093](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L1082-L1093)）：
   - 升档接合时 L1087 对正向飞轮冲击做了限幅：`if (VS.ShiftEngageTimer > 0. && RawClutch > 0.) RawClutch = FMath::Min(RawClutch, FMath::Max(CombTorqueNm * 1.08, 40.));`。
   - 但**降档接合时 `RawClutch < 0` 没有任何限幅**！当 72 ms 自动补油（`ShiftBlipDurationS = 0.072 s`, `BlipMatchTolRpm = 140 rpm`, L833/L842）在 `-140 rpm` 欠匹配或超时状态下接合，且 `Stop > 0.02` 已将 `TargetThrottle = 0`（L995），弹簧阻尼耦合 `KClutch = EngineInertia / max(Dt, 0.008) ≈ 27.5 N·m/(rad/s)` 将转速差直接放大成巨大的负向离合器反拖扭矩，再经 1–2 档总速比（`12.45× / 8.52×`）成倍放大砸向后轴，制造出 `-3,178 N`（Village）至 `-4,640 N`（Loop 2→1）的瞬时后轮制动力尖峰。
2. **[Physics — P0] 弯道高侧向滑移旁路纵向轮胎松弛 + 降档起始无扭转卸载滤波**（[UltraDrive.cpp:1110-1118](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L1110-L1118), [UltraDrive.cpp:1179](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L1179), [UltraDrive.cpp:1210-1212](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L1210-L1212)）：
   - 升档断火有 `ShiftCutDrivelineTauS = 0.020 s` 传动轴扭转卸载平滑（L1114），但降档补油 `VS.ShiftBlipTimer > 0.` 直接跳过 `if` 块将 `AxleTorqueNm` 硬阶跃清零（L1110）。
   - 更关键的是 L1210–1212：`LatBlend = clamp((|Qy| - 0.04) / 0.13, 0, 1); Fx = Lerp(TO.Fx * Scale, FxBase, LatBlend);`。一旦进入弯道（`|Qy| ≥ 0.17`，Medium 14/17 次、High 22/25 次降档全部满足），**纵向轮胎松弛 `TS.RelaxKappa` 被 100% 旁路**，`Fx` 直接等于瞬时 `FxBase`，把上述 `±3,500 N` 的轴扭矩尖峰毫无缓冲地砸进 Chaos 刚体！这与实测“直线降档仅 `3.6–6.7 g/s`，弯道降档飙至 `11.7–21.3 g/s`”完全吻合。
3. **[Physics — P1] 自动变速箱在弯心高侧向 G 下仍频繁降档**（[UltraDrive.cpp:976-978](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L976-L978)）：
   - `DownThresh = Lerp(4400, 5600, Stop)` 且条件 `(!bHighLatG || Stop > .20 || EngineRpm < 3500)` 在循迹刹车 `Stop > 0.20` 时直接绕过 `bHighLatG`（`> 8.5 m/s²`）抑制，导致 80% 以上降档发生在 `|ay| = 1.0–1.71 g` 弯心而非入弯直线重刹段。
4. **[Physics + AI 边界 — P0] 三套互不一致的刹车优先死区导致出弯/衔接剧烈顿挫**（[UltraDrive.cpp:218](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L218), [UltraDrive.cpp:995](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L995), [TourBrakeController.cpp:100](Source/UnrealTour/Vehicle/Physics/TourBrakeController.cpp#L100), [TourRacingDriver.cpp:959-971](Source/UnrealTour/TourRacingDriver.cpp#L959-L971)）：
   - `TourBrakeController` 踏板死区 `0.04`，`UltraDrive:995` 断油阈值 `0.02`，`UltraDrive:218` 硬断油阈值 `Brake > 0.`；而 AI 在 `TargetBrake <= 0.04` 即抬升 `PrevThrottle`，此时 `PrevBrake` 仍在以 `6/s` 拖尾下降。当 `PrevBrake` 跨过 `0.02 → 0.00` 时，`Gas` 从 `0` 瞬跳至 `0.10–0.40`，造成每圈 **25–31 次**、最高 **`37.53 g/s`** 的弯心/出弯冲击！
5. **[AI — P1] 弯中 `TrailTrim` 抖动与高比例速度反馈放大踏板振荡**（[TourRacingDriver.cpp:896](Source/UnrealTour/TourRacingDriver.cpp#L896), [TourRacingDriver.cpp:940-949](Source/UnrealTour/TourRacingDriver.cpp#L940-L949)）：
   - `TrailTrim` 随瞬时欠转向角速度误差阶跃叠加最高 `+0.32` 刹车踏板，叠加 `SpeedFeedbackGainPerS = 3.2`，在 `The Loop 2→1` 制造 `0.11→0.26→0.11→0.26→0.08→0.24` 锯齿刹车（每圈 154–232 次反转），反复拉动 `DownThresh` 并触发 `16.5–17.7 g/s` 连续顿挫。

---

### 1.2 弯道速度潜力实测量化（GT3 Lap 2 逐弯对比）

对比 `Med(Balanced)`、`High(Balanced)`、`Med(ApexHunter)`、`Med(PrecisionPace)` 与当前赛道轨迹半径下的 Step 10 物理极限（`PhysLim`，[SilverstoneCornerBench.py](Tools/SilverstoneCornerBench.py)）及真实 FIA GT3 银石参考（排位 `1:56.602` / 正赛 `1:57.9–1:59.5`）：

| 配置（GT3 Silverstone Lap 2） | 单圈时间 (`s`) | 相对 `Med(Apx)` | 峰值车速 (`km/h`) | 峰值侧向 G | 峰值制动 G | 胎温终值 (`°C`) | 峰值前轮转角 (`°`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| **Med (ApexHunter, 净空)** | **`130.410`** | `0.000 s` | `263.9` | `1.62 g` | `1.83 g` | `76.5` | `9.3°` |
| **Med (Balanced, Solo)** | **`132.089`** | `+1.679 s` | `262.7` | `1.64 g` | `1.75 g` | `75.0` | `8.9°` |
| **High (Balanced, Solo)** | **`132.740`** | **`+2.330 s` (倒挂!)** | `264.6` | `1.86 g` | `1.93 g` | `83.2` | **`13.5°`** |
| **Med (PrecisionPace, 净空)** | **`134.638`** | **`+4.228 s`** | `261.3` | `1.67 g` | `1.62 g` | `74.7` | **`13.2°`** |

#### 逐弯实际轨迹半径 `R_act`、弯心最低速 `V_min` 与物理极限对比

| 弯角 | 中心线 `R_ctr` (`m`) | `Med(Bal)` `R_act` / `V_min` | **`High(Bal)` `R_act` / `V_min`** | `Med(Apx)` `R_act` / `V_min` | **`Med(Prec)` `R_act` / `V_min`** | 当前半径物理极限 `PhysLim` (`Med`/`Hi`) | 真实 FIA GT3 (`km/h`) |
|---|---:|---:|---:|---:|---:|---:|---:|
| Abbey (T1) | 94.2 | 105.8m / 136.7 | 102.8m / 138.3 | 105.3m / 138.0 | 105.2m / 139.0 | 151.5 / 149.0 | 180–210 |
| Village (T3) | 23.0 | 30.9m / 69.1 | 29.7m / 66.4 | 33.8m / **72.7** | **25.5m / 52.7** | 77.6 / 76.0 | 75–90 |
| The Loop (T4) | 20.4 | 25.3m / 61.8 | 23.8m / 59.1 | 28.0m / **65.6** | **22.4m / 51.1** | 70.0 / 67.8 | 75–88 |
| **Brooklands (T6)** | **35.3** | **53.7m / 93.2** | **36.3m / 75.0 (-18.2!)** | **56.4m / 96.5** | **38.2m / 75.1 (-21.4!)** | **103.9 / 84.4** | 95–110 |
| Luffield (T7) | 50.1 | 47.5m / 86.8 | **37.8m / 77.2 (-9.6)** | 46.9m / 87.2 | 46.0m / 85.6 | 97.2 / 86.2 | 90–105 |
| **Copse (T9)** | **93.8** | **111.3m / 143.0** | **87.0m / 123.7 (-19.3!)** | **115.4m / 146.9** | 103.5m / 137.6 | **156.1 / 135.4** | 175–190 |
| **Maggotts (T10-11)** | **94.3** | **100.5m / 133.2** | **82.4m / 120.3 (-12.9!)** | **101.4m / 135.1** | 100.5m / 135.3 | **147.1 / 131.4** | 195–220 |
| Becketts (T12-13) | 78.2 | 70.6m / 111.9 | **63.8m / 103.4 (-8.5)** | 73.7m / 114.7 | 69.2m / 110.7 | 120.6 / 114.1 | 135–160 |
| **Stowe (T15)** | **82.6** | **85.8m / 120.9** | **53.7m / 93.5 (-27.4!)** | **86.9m / 122.5** | 77.8m / 116.7 | **134.4 / 103.9** | 115–140 |
| Vale (T16) | 18.9 | 29.9m / 67.1 | 30.2m / 66.6 | 32.2m / 70.0 | 27.3m / 63.9 | 76.3 / 76.6 | 75–88 |
| Club (T17-18) | 30.1 | 34.3m / 69.3 | 35.2m / 71.6 | 38.3m / 73.9 | 31.5m / 66.6 | 81.9 / 83.1 | 90–102 |

#### 弯道速度潜力被锁死的 3 大 AI 根因

1. **[AI 控制稳定性 Bug — P0] 二次串联 7 Hz 转向滤波 + `Recovery/OverspeedBlend` 欠转向死亡螺旋**：
   - [TourMode.cpp:1205](Source/UnrealTour/TourMode.cpp#L1205) 与 [TourMode.cpp:2390](Source/UnrealTour/TourMode.cpp#L2390) 在 `FRacingDriver` 已做 `SteerBandwidthHz`（16–24 Hz）低通滤波之后，**再次串联了 `Steer = FInterpTo(Steer, Input*Limit, Dt, 7.f)`（`τ = 143 ms` 相位滞后）**，在 180 km/h 下等效入弯晚打 `7.2 m`！
   - 实测 `High` 过 Stowe（`S = 4865..4958 m`）：入弯偏宽（`off` 反向飘至 `-0.86 m`）→ `Confidence`（最高 `-30%`, [TourRacingDriver.cpp:748](Source/UnrealTour/TourRacingDriver.cpp#L748)）与 `Recovery`（最高 `-24%`, [TourRacingDriver.cpp:876](Source/UnrealTour/TourRacingDriver.cpp#L876)）将目标车速从 `158.9` 断崖砍至 **`94.3 km/h`** → `V - Goal` 触发 **`OverspeedBlend = 1.0`**（[TourRacingDriver.cpp:935-938](Source/UnrealTour/TourRacingDriver.cpp#L935-L938)）**强行废除摩擦圆限制并拍下 `Brake = 1.00`** → 前轮纵向饱和彻底推头（前轮转角飙升至 `9.36°–13.5°`！）→ 轨迹被死锁在极小半径（Stowe `53.7 m`、Brooklands `36.3 m`）。这直接导致 `High` 倒挂慢于 `Medium` `+0.65 s`，同时把 `PrecisionPace` 的 Village/Brooklands 最低速砍掉 `20 km/h`！
2. **[AI 规划器缺陷 — P1] `SolveOutInOutLine` 非均匀权重挤出曲率尖峰 + 过保守的路面/抓地余量**：
   - [TourBrakePlanner.cpp:385-419](Source/UnrealTour/Vehicle/Physics/TourBrakePlanner.cpp#L385-L419) 用固定步长 Nesterov 梯度求解非均匀权重 `min ∫ w(s) k^2 ds`。当 `ExitCurvatureWeight` 偏高（`High = 0.95`、`PrecisionPace = 1.15`）时，曲率被挤压到弯心前段形成 V 型折角。
   - Medium 预设留出 `EdgeMarginM = 1.80 m`（双侧浪费 `3.6 m` 宽度）、`LateralUse = 0.82`、`DownforceUse = 0.74`，仅在 15 个弯道纯弧段内就较物理极限 `PhysLim` 闲置了 **`~8.1 s/圈`**（若计入更晚制动点与更高出弯带速，总计可挖回 **`~6–9 s/圈`**，将银石 GT3 High AI 推进至 **`~122–124 s`**）。
3. **[背景区分 — 非 AI 缺陷] 赛道中心线曲率基准**：
   - 对比 `R_ctr` 与真实银石等效半径（如 Copse `93.8 m` vs 真实 `~116 m`、Maggotts `94.3 m` vs 真实 `~150 m`），`122–124 s` 与真实 GT3 `116.6–119.5 s` 之间剩余的 `~4–6 s` 属于 `Silverstone.inl` 几何基准差异（`track` 域），AI 2.0 必须严格在当前赛道+Step 10 物理包络内追求极限，不作弊。

---

## 2. 问题二诊断：相近 AI 一圈差距 >1 秒（毫秒级拆解）

### 2.1 多车对照实验实测表（Silverstone GT3，60 Hz）

| 实验组 | 车辆与发车顺位 | 性格 | Lap 1 (`s`) | **Lap 1 差距** | Lap 2 (`s`) | **Lap 2 差距** | `rcActive` (帧) | `Overtake` (帧) | `OffComp` (帧) | `maxRcOff` (`m`) | 备注 |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| **对照 1（100% 相同车）** | C0 P1 / C1 P2 | `Balanced` vs `Balanced` | `135.667` / `137.934` | **`+2.267 s`** | `132.087` / `132.089` | **`+0.002 s`** | 0 / 545 | 0 / 516 | 0 / 18 | 0 / 5.40 | **完全相同 AI，第 1 圈差 2.27 s！** |
| **对照 2（100% 相同车）** | C0 P1 / C1 P2 | `Precision` vs `Precision` | `138.284` / `140.334` | **`+2.050 s`** | `134.638` / `134.638` | **`+0.000 s`** | 0 / 644 | 0 / 563 | 0 / 56 | 0 / 5.58 | 第 2 圈精确到 0 ms 相等 |
| **对照 3（100% 相同车）** | C0 P1 / C1 P2 | `ApexHunter` vs `ApexHunter` | `134.024` / `135.845` | **`+1.821 s`** | `130.410` / `130.420` | **`+0.010 s`** | 0 / 473 | 0 / 451 | 0 / 0 | 0 / 4.71 | 第 1 圈仍差 1.82 s |
| **默认 2 车 (Med)** | C0 P1 / C1 P2 | `Precision` vs `ApexHunter` | `138.482` / `139.882` | **`+1.400 s`** | `135.657` / `135.571` | `-0.086 s` | 403 / 2774 | 0 / 1896 | 102 / 333 | 1.56 / 4.81 | 快 4.2 s 的后车被堵死整场 |
| **反转 2 车 (Med)** | C0 P1 / C1 P2 | `ApexHunter` vs `Precision` | `134.024` / `139.700` | **`+5.676 s`** | `130.410` / `134.638` | **`+4.228 s`** | 0 / 506 | 0 / 471 | 0 / 15 | 0 / 5.71 | 暴露 **4.23 s/圈** 真实性格速差 |
| **默认 2 车 (High)** | C0 P1 / C1 P2 | `Precision` vs `ApexHunter` | `137.974` / `138.940` | **`+0.966 s`** | `133.872` / `134.196` | `+0.324 s` | 912 / 2130 | 0 / 1904 | 67 / 696 | 1.53 / 5.46 | 同样全程卡死无法超车 |
| **4 车编队 (Med)** | P1..P4 | Prec / Apx / Apx2 / Prec2 | FAIL @22.15s | — | — | — | 0/679/922/1010 | 0/513/795/973 | 0/18/53/0 | 5.60 | T1-T2 集体大偏置超车，C1 腾空 1 帧 |

### 2.2 `+1.82 ~ +2.27 s` 差距的精确毫秒级拆解

以 **100% 相同的 `Balanced vs Balanced`（Lap 1 差 `+2.267 s`，Lap 2 差 `+0.002 s`）** 及 **默认 2 车** 为基准，逐项拆解到毫秒：

| 差距来源 | 实测耗时贡献 (`ms`) | 占比（相同车） | 代码根因位置（`file:line`） | 机理解释 |
|---|---:|---:|---|---|
| **1. 发车 8.0 m 纵向交错（纯几何）** | **`+136 ms`** | `6.0%` | [TourRaceSession.h:22](Source/UnrealTour/TourRaceSession.h#L22), [TourRoute.h:113](Source/UnrealTour/TourRoute.h#L113) | Lap 1 冲线速度 `211.0 km/h (58.61 m/s)`，`8.0 m / 58.61 = 0.136 s`（P4 `24 m` 也仅 `0.409 s`）。绝非主因。 |
| **2. P1 静态发车横向偏置（`-2.2 m`）** | **`+68 ms`** | — | [TourRaceSession.cpp:234](Source/UnrealTour/TourRaceSession.cpp#L234) | `mc2_same_bal` C0 (`135.667 s`) vs `Solo` (`135.599 s`) 仅差 `68 ms`。 |
| **3. 【主因 A】发车即误触发跟车限速 + `EffectiveAccelPlan=0` 前馈清零** | **`+1,680 ~ +2,130 ms`** | **`93.9%`** | [TourRaceSession.cpp:458-484](Source/UnrealTour/TourRaceSession.cpp#L458-L484), [TourRacingDriver.cpp:893-895](Source/UnrealTour/TourRacingDriver.cpp#L893-L895) | 发车时两车保险杠间距仅 `3.41 m`（`< DesiredFollowGapM = 6.5~8.5 m`）。`t=0.5 s` P1 立刻右打 `+8.93°` 回归赛车线横切至 P2 正前方 → `bStillInline` 成立 → 触发 `SpeedCapMps` → **`TourRacingDriver.cpp:893-895` 强制把 `EffectiveAccelPlan = min(AccelPlan, 0.) = 0`**，在全油门起步阶段直接砍掉 `+8.5 m/s²` 前馈加速度！P2 连续 `7.9~10.7 s` 被压制并大幅横移（`maxRcOff=4.71~5.58 m`）进 1 号弯，仅前 10 秒就白丢 **`~2.0 s`**！ |
| **4. 【主因 B】性格参数未做等圈速标定（叠加欠转向螺旋）** | **`+4,228 ms/圈`**（净空） | 混排主因 | [TourRacingDriver.cpp:171-225](Source/UnrealTour/TourRacingDriver.cpp#L171-L225) | `PrecisionPace` 的 `ExitCurvatureWeight+0.50` + `SteerBandwidth×0.80` + `SlipReserve-0.008` 触发欠转向螺旋，导致 Village/Brooklands 慢 `20 km/h`，全圈净空比 `ApexHunter` 慢 **`4.23 s`**（反转发车直接拉出 `+5.68 s`！）。 |
| **5. 【主因 C】超车离线惩罚过严 + 防守自伤 + 缺失尾流** | **`+1,019 ms`（防守） / `+4,300 ms`（堵车）** | 缠斗主因 | [TourRacingDriver.cpp:855-875](Source/UnrealTour/TourRacingDriver.cpp#L855-L875), [UltraDrive.cpp:190](Source/UnrealTour/Vehicle/Physics/UltraDrive.cpp#L190) | 内线半径惩罚系数 `2.2 * InsideM` + `OffsetTrim`（最高 `-15%`）过严，且未向物理层写入 `VS.AeroDraft` 尾流降阻；`mc2_default` 中 `ApexHunter` 虽快 4.2 s 却因每次抽头都被离线刹车按回（Stowe 最低速 `89.5` vs `122.5 km/h`），全程超不过去，P1 也因 `Defending` 403 帧自损 `1.02 s`。 |
| **6. Car 0 vs Car 1+ 框架不对称性核查** | **`0~2 ms`** | `0%` | [TourMode.cpp:1170-1325](Source/UnrealTour/TourMode.cpp#L1170-L1325) | `mc2_same_bal` / `mc2_same_prec` Lap 2 差 `0~2 ms`，确认 Car 0 与 Participant 物理/计圈管道高度一致，无隐藏性能不对称。 |

---

## 3. 跨团队边界与 `infra` 升级架构契约

因问题 1A 的直接力学根因位于 `UltraDrive.cpp`，且问题 2 需打通物理尾流接口，建议由 **`infra` 团队立项《AI 2.0 × GT3 传动平滑化跨部门设计》**，明确 `physics` 与 `ai` 的职责边界和端到端验收标准：

### 3.1 `physics` 团队契约（不得由 AI 侧绕过）

1. **降档离合器负向惯性限幅 + 补油闭环升级**（`UltraDrive.cpp:912-932, 1082-1093`）：
   - 对降档接合期（`ShiftEngageTimer > 0`）的负向离合器扭矩施加平滑斜坡上限（匹配发动机制动目标力矩，消除 `KClutch * Δω` 的无界负向猛砸），并允许补油按转速差自适应窗口（或带前馈转速预测），使接合转速差 `< 60 rpm`。
2. **降档起始扭转卸载滤波 + 弯道保留低通轮胎松弛**（`UltraDrive.cpp:1110-1118, 1210-1212`）：
   - 降档补油起始复用 `ShiftCutDrivelineTauS`（~`15–20 ms`）平滑卸载后轴发动机制动，禁止硬阶跃归零。
   - 修正 `LatBlend` 逻辑：保留弯道侧向联合滑移的力幅精度，但对**换挡/驱动扭矩突变**保留物理轮胎纵向松弛（`RelaxKappa`），防止弯中换挡脉冲直接穿透为刚体冲击。
3. **自动变速箱弯中保护与防拉锯迟滞**（`UltraDrive.cpp:976-978`）：
   - 仅在直线重刹或即将出弯低转速欠扭时降档；在高侧向 G（`|ay| > 0.85 g`）轻/中度循迹刹车段增加降档滞回与转速门槛分离，避免弯心极限频繁触发降档；提供可选的 AI/ECU 换挡建议接口（允许 AI 2.0 提前在直线重刹末段完成目标挡位预降档）。
4. **统一连续油门-刹车过渡（消除硬二值断油台阶）**（`UltraDrive.cpp:218, 995`, `TourBrakeController.cpp:100`）：
   - 统一刹车有效死区（例如与 `AnalogDeadzone = 0.04` 对齐），并用连续斜坡衰减（如 `Brake ∈ [0.04, 0.12]` 线性衰减油门权限）替代 `Brake > 0.` / `Stop > 0.02` 的硬阶跃断油；既保住安全刹车优先，又彻底消除弯心衔接的 `30+ g/s` 阶跃冲击。
5. **开放多车空气动力尾流输入**（`UltraDrive.cpp:190`）：
   - 在 `ATourDriver` / `TourContactSim` 暴露只读/受控 `AeroDraft`（`[0, 0.28]`，按前车纵横距衰减，参考 GT3 实测 10–30 m 尾流减阻 10–22% 与轻度前下压力衰减），使超车基于真实物理而非虚拟加速作弊。

### 3.2 `ai` 团队契约（AI 2.0 架构与实现边界）

- 严格通过正规车辆控制量（转向、油门、刹车、可选换挡请求）与 Chaos 刚体碰撞驾驶，绝不修改物理内核或施加外力作弊。

---

## 4. 行业对齐的 AI 2.0 系统架构蓝图

对标成熟赛车工程与 Sim-Racing AI 方法论（**TUMFTM 最小曲率 QP + ggv 前后向最优速度规划**、**曲率前馈 + 预览 Stanley/LTV-MPC 横向控制**、**扭矩域纵向控制 + 换挡感知平滑衔接**、**分层近身缠斗状态机**），设计 AI 2.0 四层解耦架构：

```mermaid
flowchart LR
    T["Track Survey + Width + Kerbs"] --> P1["1. Minimum-Curvature QP<br/>(TUMFTM-style Smooth Spline)"]
    V["Vehicle Physics Envelope<br/>(Step10 Tire+Aero+Brake+Gears)"] --> P2["2. Coupled ggv Velocity Solver<br/>(Forward-Backward + Gear Map)"]
    P1 --> P2
    P2 --> C1["3A. Lateral Controller<br/>(Curvature FF + Preview Stanley/LTV-MPC<br/>Single-Stage Steer Filter)"]
    P2 --> C2["3B. Longitudinal Controller<br/>(Torque-Domain FF + Smooth Brake-Throttle<br/>+ Shift-Aware Jerk Limiter)"]
    S["Multi-Car Perception<br/>(ds, dn, dv, Draft, Launch Gate)"] --> RC["4. Pack-Racing FSM<br/>(Launch Corridor / Draft / Pass / Side-by-Side)"]
    RC --> C1
    RC --> C2
    C1 --> PHY["Physics Vehicle<br/>(UltraDrive + Chaos)"]
    C2 --> PHY
```

### 模块 1：TUMFTM 风格平滑最小曲率规划器（替代固定步长非均匀梯度）

- **算法升级**：将 `SolveOutInOutLine` 从固定步长 Nesterov 梯度升级为**带二阶曲率平滑正则项的带约束二次规划 / 阻尼高斯-牛顿求解器**（$\min \int (k^2 + \lambda (dk/ds)^2)\,ds$，约束 $n(s) \in [-n_L(s), +n_R(s)]$），彻底消灭 `ExitCurvatureWeight` 导致的曲率尖峰与弯心半径塌陷。
- **晚弯心实现方式**：不再靠突变权重 `P.Weight ∈ [1.0, 2.45]` 扭曲曲线，而是通过**平滑低频入口/出口曲率微偏置（幅度 `≤ 0.20`）**或速度加权迭代（2 轮 line↔speed 外循环），确保任何配置下 `R_act ≥ R_ctr` 且曲率一阶导连续。
- **充分利用合法路宽**：High  tier 合法利用 FIA 4 轮出界规则下的路肩与路沿（`EdgeMarginM` 匹配车宽+安全余量，不再浪费 3.6 m 路面），Medium 保持清晰分层的稳健边际。

### 模块 2：耦合 ggv 包络 + 挡位感知前后向速度规划器

- **真实速度相关 ggv 图**：精确纳入 GT3 随车速变化的下压力（`ClA = 2.40`）、轮胎载荷敏感度（前后轴 `LoadRefN / RearLoadRefN` 分离）与 Brembo 制动力矩上限，输出**同时满足弯心侧向极限、循迹制动摩擦圆与出弯后轮牵引极限**的平滑 $v^*(s)$、$a_x^*(s)$。
- **前瞻换挡点规划**：结合 6 速齿比图预计算每个重刹区的最优直线降档窗口，供控制器提前于入弯前在低侧向 G 段完成降档，避免弯心降档。

### 模块 3：无双滤波滞后的高精度横纵耦合控制器

1. **横向控制（消灭 7 Hz 双重滞后与欠转向死亡螺旋）**：
   - **移除 `TourMode.cpp` 对 AI 路径的 7 Hz `FInterpTo` 二次滤波**（统一由 `FRacingDriver` 单级物理舵机带宽 + 转向角速度限幅控制，相位滞后从 `~200 ms` 降至 `< 35 ms`）。
   - **曲率前馈 + 预览误差反馈**：$\delta = \delta_{\text{Ackermann+UndersteerFF}}(k_{\text{preview}}, v) + \delta_{\text{Stanley}}(e_y, e_\psi, v) + \delta_{\text{Countersteer}}(\alpha_r)$，前馈项直接提供 85% 稳态转角，Stanley 仅负责小误差闭环修正。
   - **安全退化替代死亡螺旋**：当发生轻微推头（前轮滑移角 $\alpha_f > \alpha_{\text{peak}}$）时，**禁止 `OverspeedBlend` 在弯心拍满刹车！** 改为先释放部分制动释放前轮侧向力（摩擦圆保护），温和降低目标速度并维持前轮在峰值滑移角附近（`PeakFrontSlipRad` 硬钳位），彻底终结 High / PrecisionPace 弯心崩盘。
2. **纵向控制（彻底消除踏板抖动与降档/衔接顿挫）**：
   - **移除阶跃型 `TrailTrim` 扰动**，改用平滑前馈 $F_{\text{ff}} = m a_x^* + F_{\text{aero+roll}}$ + 弱阻尼 PI 速度反馈（降低高频比例增益，引入目标加速度 jerk 限幅 `|da_x/dt| ≤ 12 g/s`）。
   - **单一连续油门-刹车融合带**：以净驱动力需求 $F_{\text{cmd}}$ 经平滑死区映射到油门/刹车，确保 `Throttle` 与 `Brake` 绝不跨物理断油阈值互相打架。
   - **换挡感知阻尼**：在变速箱执行降档补油/离合器接合窗口内短暂冻结积分与高频刹车微调，与物理侧平滑离合器无缝衔接。

### 模块 4：成熟多车缠斗与近身编队状态机（解决 1 圈 >1 秒差距与 4 车稳定性）

1. **发车走廊期（Launch Corridor Phase，发车前 `0 ~ 180 m` / `0 ~ 5.5 s`）**：
   - 发车阶段各车**保持各自发车纵列通道**平滑汇入 1 号弯（禁止 P1 在 `t = 0.5 s` 以 `+8.9°` 横切挡住 P2！）。
   - **修复 `EffectiveAccelPlan` 清零缺陷**：跟车限速模式下，允许正向前馈加速度按 `min(AccelPlan, LeadAccel + k_gap * Δgap)` 跟踪前车加速，**严禁把起步加速前馈一刀切清零**！发车直道两台同调教车应维持 `~0.15–0.35 s` 紧密贴身进 1 号弯。
2. **等圈速、异风格的性格标定体系（Iso-Pace Personality Calibration）**：
   - 行业成熟赛车游戏（ACC / iRacing / Gran Turismo）的核心铁律：**同难度下不同驾驶性格的净空单圈圈速差应控制在 `≤ 0.25–0.40 s/圈`**，差异体现在**刹车点、弯心速度、出弯加速度、线路选择与攻防倾向**，而非一方因为控制不稳定慢 4 秒！
   - 对 `ApexHunter`（晚刹深循迹、高弯心攻弯、偏好内线突袭）与 `PrecisionPace`（早刹稳车身、早全油门出弯、偏好外线/交叉反超）执行**分段圈速平衡校准**，确保两者在不同赛道段互有胜负（例如 ApexHunter 在 Brooklands/Vale 制动段占优，PrecisionPace 在 Chapel/Club 出弯直道追回），形成持续多圈的真实攻防拉锯。
3. **基于真实尾流（`AeroDraft`）与合理离线惩罚的进攻/防守状态机**：
   - 将内线有效半径折损从过严的 `2.2 * InsideM` 校准为几何真实的 `~1.0–1.2 * InsideM`（且仅在真正偏离最佳弯心线时生效，移除重复叠加的 `OffsetTrim` 双重扣减）。
   - 接入 `UltraDrive` 已有 `VS.AeroDraft` 尾流降阻，使后车在 Wellington / Hangar / Hamilton 三条大直道自然获得 `+3–6 km/h` 尾流吸近，在制动区完成果断抽头并排（Side-by-Side）或交叉反超，而不是徒劳抽头 1896 帧原地降速。
   - **多车安全包络约束（4–8 车编队）**：多车避让目标横向偏移严格限制在 `SafeBound` 沥青内（不逼迫后车跨上 49.5 mm 路肩导致腾空 `contactLoss`），并引入相邻双车防夹击居中仲裁（解决 `mc4_med` 22 秒处 3 车争道问题）。

---

## 5. AI 2.0 量化验收目标（供 `infra` 立项评审）

| 验收维度 | 指标 | 当前基线（`5f5e50c`） | **AI 2.0 目标（`infra` 验收门禁）** |
|---|---|---|---|
| **问题 1A：弯道平顺性** | 弯道降档峰值纵向 Jerk `\|da_x/dt\|` | `15.8–21.3 g/s` | **`≤ 5.0 g/s`**（降幅 `>70%`） |
| **问题 1A：踏板衔接** | 刹车优先死区跳变次数 / 峰值 Jerk | `25–31 次/圈` / `37.5 g/s` | **`0 次/圈` / `≤ 6.0 g/s`** |
| **问题 1A：控制平顺** | 弯中刹车方向反转次数 | `154–232 次/圈` | **`≤ 20 次/圈`** |
| **问题 1B：弯道速度潜力** | GT3 Silverstone Flying Lap (`Medium` / `High`) | `132.09 s` / `132.74 s`（倒挂！） | **`Medium ~126–127 s` / `High ~122–124 s`**（严格单调：`High < Med < Low`，且较现状挖回 `~8–10 s`） |
| **问题 1B：横向抓地利用** | High 难度核心弯角侧向 G 利用率（vs `PhysLim`） | 68%–82%（Stowe/Copse 崩盘） | **`≥ 90%–95%`**（零弯心欠转向崩盘） |
| **问题 2：同调教 1 圈差距** | 相同性格 2 车 Lap 1 冲线差距 | **`+1.82 ~ +2.27 s`** | **`≤ 0.35 s`**（其中发车交错 `0.14 s` + 首弯交通 `<0.20 s`） |
| **问题 2：异性格净空平衡** | `PrecisionPace` vs `ApexHunter` 净空圈速差 | **`4.23 s/圈`** | **`≤ 0.35 s/圈`**（保持显著刹车点/线路/出弯风格差异） |
| **问题 2：多车缠斗与规模** | 2 车及 4 车 GT3 2 圈观战赛 | 2 车超车失败；4 车 22 s `FAIL` | **2 车与 4 车均 `PASS`**（0 碰撞、0 腾空、真实位置交替/并排攻防） |

---

## 6. 建议执行路径（供 Coordinator 与 `infra` 决策）

1. **立即交由 `infra` 团队牵头**，基于本报告第 3–5 节发布《AI 2.0 × GT3 传动平滑化跨团队接口与验收规格书》。
2. **并行拆分落地**：
   - `physics` 团队按 3.1 节交付：降档离合器负向限幅、弯道换挡松弛保护、连续刹车-油门过渡与 `AeroDraft` 尾流输入；
   - `ai` 团队按第 4 节分两阶段交付：**Phase 1**（平滑最小曲率规划器 + 去 7 Hz 双滤波 + 曲率前馈/防死亡螺旋控制 + 发车走廊与前馈修复 + 等圈速性格标定）与 **Phase 2**（对接物理平滑变速箱/换挡请求与真实尾流超车状态机）。
3. **端到端验收**：由 `infra` 统一运行 [AI2Diag.py](Tools/AI2Diag.py) + 2 车/4 车 GT3 银石 2 圈赛 + 全量 `Check.cmd` 回归，对照第 5 节门禁签收。
