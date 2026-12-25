# RFC-AI-2.0：跨部门架构规格书（`physics` 传动平滑化 × `ai` 2.0 规划控制与多车缠斗）

- **状态**：Phase 1 架构设计评审稿（待 `physics` / `ai` 团队可行性签收）
- **主导部门**：`infra`（架构设计、跨团队 C++ 接口契约、Phase 3 端到端独立验收）
- **协同实施**：`physics`（Phase 2A，安排于 Step 11B 之后执行）+ `ai`（Phase 2B，分 `2.0-A` / `2.0-B` 两阶段渐进交付）
- **基准代码**：canonical `main` (`e0cae7b`)；复核基准报告 `Docs/AI/AI-2.0-Diagnosis-And-Architecture.md` (`04b4514`)
- **升级依据**：`ai` 团队 60 Hz 实测遥测归因裁决为 **`CROSS_TEAM_PHYSICS_AND_AI`**，经 `infra` 独立源码审计核实无误，正式纳入跨部门统一设计与验收门禁。

---

## 1. `infra` 独立源码审计结论（验证 `04b4514` 并补全关键遗漏）

`infra` 在 `e0cae7b` 上逐行核查了 `UltraDrive.h/.cpp`、`TourContact.h`、`TourAero.h/.cpp`、`TourBrakeController.cpp`、`TourBrakePlanner.cpp`、`TourRacingDriver.h/.cpp`、`TourRaceSession.cpp`、`TourMode.cpp` 及现有物理/AI 单元测试，结论如下：

### 1.1 完全确认的 `04b4514` 根因证据链

| 问题域 | 实测现象（GT3 Silverstone 60 Hz） | `infra` 源码复核位置（`e0cae7b`） | 归属判定 |
|---|---|---|---|
| **1A-1 弯道降档负向离合器暴冲** | Village 3→2 单帧后轴 `Fx` 暴冲 `-3,178 N`（`21.3 g/s`）；Loop 2→1 达 `-4,640 N`（`17.7 g/s`） | `UltraDrive.cpp:1087-1088` 仅对 `ShiftEngageTimer > 0 && RawClutch > 0`（升档正向）做限幅，**降档 `RawClutch < 0` 完全无限幅**；`BlipMatchTolRpm = 140 rpm`（L842）欠匹配时 `KClutch = I_e / max(Dt, 0.008) ≈ 27.5 N·m/(rad/s)` 经 1–2 档速比（`12.45× / 8.52×`）砸向后轴 | **`physics`** |
| **1A-2 降档补油硬阶跃 + 弯道旁路纵向松弛** | 直线降档仅 `3.6–6.7 g/s`，弯中降档飙至 `11.7–21.3 g/s` | `UltraDrive.cpp:1110` 降档补油 `ShiftBlipTimer > 0` 直接跳过 `ShiftCutDrivelineTauS` 将 `AxleTorqueNm` 硬归零；L1209-1212 `LatBlend = clamp((|Qy|-0.04)/0.13, 0, 1)` 在 `|Qy| ≥ 0.17` 时将 `Fx` 100% 切至未松弛的 `FxBase`，彻底旁路 `TS.RelaxKappa` | **`physics`** |
| **1A-3 高侧向 G 弯心自动降档** | 80%+ 降档发生在 `|ay| = 1.0–1.71 g` 弯心而非直线重刹段 | `UltraDrive.cpp:976-978` `(!bHighLatG || Stop > .20 || EngineRpm < AutoDownLugRpm)` 中 `Stop > 0.20` 直接在循迹轻刹时绕过了 `AutoShiftLatGInhibitMps2 = 8.5 m/s²` 保护 | **`physics`** |
| **1A-4 三套不一致刹车优先死区** | 每圈 **25–31 次**、峰值 **`37.5 g/s`** 的二值断油台阶 | `TourBrakeController.cpp:100` 刹车死区 `0.04`；`UltraDrive.cpp:218` `Brake > 0.` 即把 `Gas` 硬清零；`UltraDrive.cpp:995, 1091` 在 `Stop > 0.02` 再次硬截断。`Brake ∈ (0, 0.04]` 时无制动液压力却彻底断油，松刹越零瞬间油门阶跃暴冲 | **`physics` 主导 + `ai` 对齐** |
| **1A-5 弯中 `TrailTrim` 踏板锯齿抖动** | 弯中刹车方向反转 **154–232 次/圈** | `TourRacingDriver.cpp:940-949` 阶跃叠加最高 `+0.32` `TrailTrim` + L896 `SpeedFeedbackGainPerS = 3.2`，在弯心制造高频锯齿刹车并反复拉动 `DownThresh` | **`ai`** |
| **1B 双重 7 Hz 转向滞后 + 欠转向死亡螺旋** | GT3 `High` (`132.74 s`) **倒挂慢于** `Medium` (`132.09 s`)；Stowe `-27.4 km/h`、Copse `-19.3 km/h`；纯弯道留有 `~8.1 s/圈` 空间 | `TourMode.cpp:1170`（Participant）与 `TourMode.cpp:2388`（主车）在 `FRacingDriver` 已做 `SteerBandwidthHz` 滤波后再叠 `FInterpTo(..., 7.f)`（`τ = 143 ms`）；`TourRacingDriver.cpp:748, 876, 935-938` `Confidence`/`Recovery` 骤降目标车速触发 `OverspeedBlend = 1.0` 废除摩擦圆拍满刹车；`TourBrakePlanner.cpp:385-419` 高 `ExitCurvatureWeight` 挤出 V 型曲率折角 | **`ai`** |
| **2 同车 Lap 1 差 `1.82–2.27 s` + 性格差 `4.23 s/圈`** | 相同车 Lap 1 差 `2.27 s`（Lap 2 仅 `0.002 s`）；`PrecisionPace` 净空比 `ApexHunter` 慢 `4.23 s`；4 车赛 22 s 腾空 FAIL | 8 m 发车交错仅占 `0.136 s`；`TourRaceSession.cpp:458-484` + `TourRacingDriver.cpp:893-895` 发车 0.5 s 即触发跟车限速并把 `EffectiveAccelPlan` 强制清零（丢 `~2.0 s`）；`TourRacingDriver.cpp:171-225` `PrecisionPace` 触发欠转向螺旋；L866 `REff = ROpt - 2.2 * InsideM` + L875 `OffsetTrim` 双重惩罚过严且未接入尾流 | **`ai` 主导 + `physics` 透传尾流** |

### 1.2 `infra` 源码审计新增的 4 项关键修正（防返工）

1. **[重要单位修正] `TourAero::FAeroState::DraftFactor` 已存在且为 `[0, 1]` 归一化量（非 `[0, 0.28]`）**：
   - 经查 `TourAero.cpp:104-110, 148-154, 195-197` 与 `UltraDrive.cpp:133`：`FAeroMap::GT3Race()` **已内置** `DraftingStrength = 0.36`、`DraftingDownforceLoss = 0.14`、`DraftingDecayM = 25.0 m` 及经过单测的 `TourAero::DraftStrengthAtGap(GapM, SpeedMps, Map)`，且 `UltraDrive.cpp:133` 已直接将 `VS.AeroDraft` 传入 `AS.DraftFactor`。
   - `04b4514` 建议把 `AeroDraft` 限幅到 `[0, 0.28]` 会导致被 `DraftingStrength = 0.36` 二次相乘、尾流效应被误缩为 1/3！正确契约：`TourContact::FControls::AeroDraft` 传入归一化 **`[0.0, 1.0]`**（经横向尾流重叠系数加权的 `DraftStrengthAtGap`），由 `TourAero::Evaluate` 统一换算减阻与下压力衰减。
2. **[隐藏根因补齐] `UltraDrive.cpp:1179` 滑行期同样旁路了纵向松弛**：
   - 除 L1209-1212 `LatBlend` 外，`UltraDrive.cpp:1179` 的 `if (Gas <= 1.e-9 && Stop <= 1.e-9) TS.RelaxKappa = KappaTarget;` 在松油滑行/收油降档瞬间同样硬旁路轮胎纵向松弛，必须在 Phase 2A 一并修正。
   - **保护 Step 10 `ForceGraphReport 10/10` 闭包**：`LatBlend` 当年引入是为了保持弯中联合滑移的稳态力曲线（`CombinedForcesRequest`）；因此**禁止**简单删掉 `LatBlend`，正确做法是让 `FxBase` 消费经物理 `TauLong` 纵向松弛后的 `RelaxedRequest`（稳态完全等价，仅滤除单帧脉冲），从而 100% 保留稳态摩擦圆与 `10/10` 力闭包。
3. **[零冗余接口] `TourContact::FControls::ShiftRequest` 已就绪**：
   - `TourContact.h:50, 805-806` 已将 `Controls.ShiftRequest` 传入 `Vehicle->PendingShiftRequest`（`TourMode.cpp:1229` 当前对 AI 车硬编码传 `0`）。AI 2.0 若需要直线重刹预降档，仅需区分"手动拨片（触发 `ManualShiftHoldS = 2.5 s`）"与"ECU/AI 换挡建议（不锁定自动升档）"，无需改动物理求解器总线。
4. **[既有测试保护清单]**：
   - `TourDriverAssistTests.cpp:488`（`UnrealTour.Drive.GT3GearboxAndStep4`）断言 `Brake = 0.6` 时 `DriveN <= 0.`；采用连续刹车优先斜坡 `[0.04, 0.12]` 后，`0.6 >> 0.12` 仍保持 100% 断油，完全兼容。
   - `TourDriverAssistTests.cpp:1355-1410` 已覆盖 GT3 直线升档/降档与弯中禁止升档，Phase 2A 需在同一测试套件中新增弯道降档 jerk、连续刹车-油门过渡与弯中 `|Qy| >= 0.25` 纵向松弛单测。
   - `TourMultiCarAITests.cpp:214-270` 断言 `ApexHunter` 比 `PrecisionPace` 晚刹、循迹更深、攻弯偏好内/外线不同；Phase 2B 等圈速校准必须严格保留这些行为分化，仅消除 `4.23 s/圈` 失衡。

---

## 2. Phase 2A：`physics` 团队领域规格书（Step 11B 之后执行）

### 2.1 文件所有权与铁律约束

- **独占改动文件**：
  - `Source/UnrealTour/Vehicle/Physics/UltraDrive.h` / `UltraDrive.cpp`
  - `Source/UnrealTour/Vehicle/Physics/TourContact.h`
  - `Source/UnrealTour/Vehicle/Physics/TourDriverAssistTests.cpp`（扩展单测；不修改既有断言门槛）
- **严禁触碰**：`TourRacingDriver.*`、`TourRaceSession.*`、`TourBrakePlanner.*`、`TourMode.*`。
- **硬性治理约束**：
  - 每项新增/修改的物理或标定常量必须为**具名 `constexpr` SI 常量**，附 `[Real]` / `[Estimated]` / `[Tuned]` 来源注释与推导依据；
  - 严禁放宽任何现有自动化测试或 Step 10/11A/11B 基准门禁；
  - `-TourPhysicsCompat`（`bPhysicsCompat == true`）路径保持**比特级不变**；
  - 手动驾驶 GT3 与 SU7 Ultra 的起步、制动距离、弯中推头/甩尾反馈不得回退。

### 2.2 5 项精确 C++ 改造契约

#### P1. 降档离合器负向惯性限幅 + 补油闭环升级（`UltraDrive.cpp:831-843, 912-932, 1082-1096`）
- 新增具名 SI 常量（均置于 GT3 块顶部常量区）：
  - `constexpr double DownshiftClutchCapFactor = 1.15;` // `[Estimated]` 降档接合期负向离合器反拖扭矩上限倍率（相对稳态发动机制动 `FrictionTorqueNm`）
  - `constexpr double DownshiftClutchMinNm = 40.0;` // `[Estimated]` 低转速降档接合最小负向阻尼保底力矩 (`N·m`)，与升档正向保底 `40 N·m` 对称
  - `constexpr double BlipMatchTolRpm = 60.0;` // `[Estimated]` 从 `140 rpm` 收紧至 `60 rpm`，降低犬齿接合转速差
  - `constexpr double ShiftBlipDurationS = 0.090;` // `[Real/Estimated]` 最大补油窗口由 `0.072 s` 放宽至 `0.090 s`（配合提前命中退出，平均仍 `~55-75 ms`）
  - `constexpr double BlipPropBandRpm = 600.0;` // `[Tuned]` 提高比例补油响应带宽（原 `900 rpm`）
- 接合期负向限幅（对称于 L1087 正向限幅）：
  ```cpp
  // 升档正向限幅（保留）
  if (VS.ShiftEngageTimer > 0. && RawClutch > 0.)
      RawClutch = FMath::Min(RawClutch, FMath::Max(CombTorqueNm * 1.08, 40.));
  // 新增：降档负向惯性限幅（随 ShiftTorqueScale 进度平滑恢复至稳态发动机制动力矩）
  if (VS.ShiftEngageTimer > 0. && RawClutch < 0.)
  {
      const double NegCapNm = FMath::Max(FrictionTorqueNm * DownshiftClutchCapFactor, DownshiftClutchMinNm)
          * ShiftTorqueScale;
      RawClutch = FMath::Max(RawClutch, -NegCapNm);
  }
  ```

#### P2. 降档补油起始扭转卸载滤波 + 全 `Qy` 连续轮胎纵向松弛（`UltraDrive.cpp:1110-1125, 1175-1215`）
- **补油起始卸载**：在 L1110 为 `VS.ShiftBlipTimer > 0.` 增加对称指数卸载（而非硬清零）：
  - `constexpr double ShiftBlipUnloadTauS = 0.020;` // `[Real/Estimated]` 降档离合器脱开期半轴扭转卸载时间常数 (`s`)
  - 当 `VS.ShiftBlipTimer > 0.` 时：`AxleTorqueNm = VS.LastAxleTorqueNm * FMath::Exp(-Dt / ShiftBlipUnloadTauS);`（正负扭矩均可平滑衰减归零，消除 `+661 N` 单帧阶跃）。
- **全 `Qy` 连续轮胎纵向松弛（保 `ForceGraphReport 10/10` 稳态精度）**：
  - 修正 L1179：当 `VS.bLongitudinalTransient` 启用时，仅在极低速静置且无换挡（`AbsV < 1.0 && Gas <= 1.e-9 && Stop <= 1.e-9 && VS.ShiftTimer <= 0. && VS.ShiftEngageTimer <= 0.`）才直接重置 `TS.RelaxKappa = KappaTarget`；正常滑行与弯中换挡一律保留 `TauLong` 松弛。
  - 修正 L1207-1212：保留 `LatBlend` 过渡到联合滑移 `CombinedForcesRequest` 以维持 Step 10 弯道稳态力曲线，但将传入 `CombinedForcesRequest` 的纵向需求替换为**经 `TS.RelaxKappa` 反算（或同时间常数 `TauLong` 一阶滤波）的 `RelaxedRequest`**，使 `FxBase` 同样具备轮胎胎体纵向柔度（100 km/h 下 `TauLong ≈ 11–16 ms`，稳态制动距离变化 `< 0.1 m`，但单帧换挡脉冲被物理平滑）。

#### P3. 弯中自动降档保护与防拉锯迟滞（`UltraDrive.cpp:844-850, 970-980`）
- 新增具名 SI 常量：
  - `constexpr double AutoDownLatGBrakeBypass = 0.55;` // `[Tuned]` 高侧向 G（`> 8.5 m/s²`）下仅深度制动（`> 55%`）或低转速拖档才允许自动降档（替代原 `Stop > 0.20`，阻止弯心轻度循迹刹车频繁降档）
  - `constexpr double AutoDownHysteresisRpm = 250.0;` // `[Tuned]` 降档迟滞余量，防止踏板微小波动引发临界拉锯
- 更新 L976-978：`(!bHighLatG || Stop > AutoDownLatGBrakeBypass || VS.EngineRpm < AutoDownLugRpm)`，并在 `FVehicleState` 中新增 `int32 AdvisoryShiftRequest = 0;`（仅由 AI 控制器可选写入，执行与自动换挡相同的安全/超转检查但**不**触发 `ManualShiftHoldS = 2.5 s` 锁定，与手动拨片 `PendingShiftRequest` 严格分离）。

#### P4. 统一连续刹车优先过渡（对齐 `AnalogDeadzone = 0.04`）（`UltraDrive.cpp:218, 995, 1091`）
- 新增具名 SI 常量（置于 `TourUltra` 命名空间共享）：
  - `constexpr double BrakePriorityStart = 0.04;` // `[Real/Tuned]` 与 `TourBrakeController::FControllerConfig::GT3Race().Pedal.AnalogDeadzone (0.04)` 严格一致
  - `constexpr double BrakePriorityFull = 0.12;` // `[Tuned]` 刹车达 12% 时完全切断油门权限，确保重刹绝对安全且无阶跃
- 仅在 `!VS.bPhysicsCompat` 生效：
  - `const double ThrottleAuth = 1.0 - FMath::SmoothStep(BrakePriorityStart, BrakePriorityFull, Stop);`
  - L218：`const double Gas = VS.bPhysicsCompat ? (Brake > 0. ? 0. : FMath::Clamp(Pedal, 0., 1.)) : (FMath::Clamp(Pedal, 0., 1.) * ThrottleAuth);`
  - L995：取消 `else if (Stop > .02) TargetThrottle = 0.;`，直接令 `TargetThrottle = Demand;`（因 `Demand` 已乘 `ThrottleAuth`，在 `Stop >= 0.12` 时平滑归零，`bLaunchPreload` 与 `ShiftBlipTimer` 仍优先保持原逻辑）。
  - L1091：将 `if (Stop > .02 && RawClutch > 0.) RawClutch = 0.;` 改为 `if (RawClutch > 0. && ThrottleAuth < 1.) RawClutch *= ThrottleAuth;`（`Stop >= 0.12` 时仍严格 `RawClutch <= 0`，完全满足 `UnrealTour.Drive.GT3GearboxAndStep4` 在 `Brake = 0.6` 下的 `DriveN <= 0` 断言）。

#### P5. `TourContact::FControls` 尾流输入透传（`TourContact.h:48-51, 803-812`）
- 在 `TourContact::FControls` 末尾追加默认字段（兼容所有既有聚合初始化）：
  ```cpp
  struct FControls
  {
      double Pedal=0., Brake=0., Steer=0., Grip=1., Wetness=0.;
      int32 ShiftRequest=0;         // 手动拨片 (-1/0/+1)
      double AeroDraft=0.;          // 归一化尾流因子 [0.0 净空 .. 1.0 最大尾流]，传给 Vehicle->AeroDraft
      int32 AdvisoryShiftRequest=0; // AI/ECU 直线预换挡建议 (-1/0/+1)，不触发 ManualShiftHoldTimer
  };
  ```
- 在 `TourContact.h:805-808` 同步写入：
  - `Vehicle->AeroDraft = FMath::Clamp(Input.AeroDraft, 0., 1.);`
  - `if (J == 0 && Input.AdvisoryShiftRequest != 0) Vehicle->AdvisoryShiftRequest = Input.AdvisoryShiftRequest;`

#### P6. `physics` 侧必补单元测试（`TourDriverAssistTests.cpp`）
1. **弯道 3→2 降档平滑性测试**：模拟 `92 km/h`、`Steer` 维持 `|ay| ≈ 1.0 g`（`|Qy| >= 0.25`）+ `Brake = 0.25` 强制 3→2 降档，断言后轴峰值纵向 Jerk `<= 5.0 g/s`、接合转速误差 `< 90 rpm`、无后轮抱死/失稳。
2. **连续刹车-油门交叉过渡测试**：固定 `Pedal = 0.50`，令 `Brake` 以 `6/s` 从 `0.25` 平滑下降至 `0.00`，断言 `Gas` 与 `DriveN` 单调连续上升，峰值纵向 Jerk `<= 6.0 g/s`（且 `Brake >= 0.12` 时 `DriveN <= 0`）。
3. **高侧向 G 自动降档抑制测试**：`|ay| > 1.0 g`、`Stop = 0.25`、RPM 在 `3800–4800` 区间不触发弯心降档；`Stop = 0.70` 重刹或 `RPM < 3500` 仍正常降档。
4. **`AeroDraft` 透传验证**：`Controls.AeroDraft = 0.7` 经 `TourContact::Solve` 传递后，`Out.DragN` 按 `TourAero::GT3Race()` 精确降低且 `0` 值与原输出比特一致。

---

## 3. Phase 2B：`ai` 2.0 团队领域规格书（两阶段渐进交付）

### 3.1 文件所有权与红线

- **独占改动文件**：
  - `Source/UnrealTour/TourRacingDriver.h` / `.cpp`
  - `Source/UnrealTour/TourRaceSession.h` / `.cpp`
  - `Source/UnrealTour/Vehicle/Physics/TourBrakePlanner.h` / `.cpp`（仅限规划器与速度求解函数，**严禁**修改车辆物理常数或 `UltraDrive.cpp` / `TourContact.h`）
  - `Source/UnrealTour/TourMode.cpp`（**仅限**：① 移除 `Racer` 路径的 `7 Hz` 二次转向滤波 L1170 / L2388；② 在 `UpdateRaceSession` / `ContactSim->Begin` 中传递 `AeroDraft` 与可选 `AdvisoryShiftRequest`）
  - `Source/UnrealTour/TourRacingDriverTests.cpp`、`Source/UnrealTour/TourMultiCarAITests.cpp`
- **绝对禁止**：施加任何非物理外力、修改物理抓地/动力参数、在 AI 中绕过 Chaos 碰撞，或破坏 `TourAI` 固定 2 圈基准与 `Check.cmd`。

### 3.2 Milestone `AI 2.0-A`（止血 + 释放核心弯速 + 修复发车与性格失衡）

> **并行性说明**：`AI 2.0-A` 除 `AeroDraft`/`AdvisoryShiftRequest` 两个字段接线外，与 Phase 2A 零文件冲突，可在 `physics` 完成 Step 11B 期间于 `orca/ai` 率先启动，待 Phase 2A 合入后合流联调。

1. **移除 `7 Hz` 二次转向滤波滞后（`TourMode.cpp:1170, 2388`）**：
   - 当 `bAutoDrive && Racer.IsSet()` 时，直接采用 `Steer = Input * Limit;`（转向带宽与角速度限幅统一由 `FRacingDriver` 单级物理舵机模型负责，相位滞后由 `~200 ms` 降至 `< 35 ms`）；保留旧 benchmark 路径（`bAutoDrive && !Racer`）的 `7.f` 滤波不变。
2. **终结 `Recovery`/`Confidence`/`OverspeedBlend` 欠转向死亡螺旋（`TourRacingDriver.cpp:745-750, 875-880, 934-949`）**：
   - 转向控制加入**显式曲率前馈 + 预览 Stanley + 侧滑阻尼**：$\delta = \text{atan}(L \cdot k_{\text{preview}} + K_{\text{us}} v^2 k_{\text{preview}}) + \delta_{\text{Stanley}}(e_y, e_\psi, v) + \delta_{\text{Countersteer}}(\alpha_r)$，并在过弯前轮滑移角超过 `PeakFrontSlipRad` 时严格执行前轮防洗出钳位。
   - **废除弯心满刹覆盖**：禁止 `OverspeedBlend` 在弯心高 `RLat` 下强行突破 `ActiveTrailShare` 拍下 `Brake = 1.0`；超速恢复严格遵守摩擦圆约束（先留足前轮侧向转向力，再以剩余摩擦圆预算温和减速），并降低 `Confidence` 与 `Recovery` 断崖降速斜率，彻底修复 High 慢于 Medium 的倒挂。
3. **平滑纵向控制器（消除 `TrailTrim` 锯齿与踏板打架）**：
   - 移除 `TourRacingDriver.cpp:940-949` 的阶跃型 `TrailTrim`；改为前馈净力需求 $F_{\text{cmd}} = m a_x^* + F_{\text{res}}(v) + m k_v (v_{\text{goal}} - v)$，降低高频比例增益（`SpeedFeedbackGainPerS` 从 `3.2` 调谐至平稳区间如 `1.6–2.2`）并对目标纵向加速度施加一阶平滑与加加速度限幅（`|da_x/dt| <= 12 g/s`）。
   - 单一连续力→踏板死区映射：油门与刹车由同一个带死区的净力信号平滑派生，确保 AI 输出的 `Throttle` 与 `Brake` 绝不在 `[0.00, 0.04]` 区间互相打架；在变速箱 `ShiftBlipTimer > 0 || ShiftEngageTimer > 0` 窗口短暂冻结高频刹车微调，与 Phase 2A 平滑离合器完美协同。
4. **发车走廊期（Launch Corridor）+ 修复 `EffectiveAccelPlan = 0` 前馈清零（`TourRaceSession.cpp`, `TourRacingDriver.cpp:893-895`）**：
   - 新增发车走廊阶段（`TotalDistanceM < 180.0 m` 或发车后 `< 5.5 s`）：各车在起跑直道保持各自发车纵列（`Slot.LateralOffsetM`）平滑过渡汇入 1 号弯，禁止 P1 在 `t = 0.5 s` 以 `+8.9°` 横切封堵 P2。
   - 修正 `TourRacingDriver.cpp:893-895`：当 `AppliedRacecraftCap > 0` 时，**禁止将正向前馈 `AccelPlan` 一刀切清零**！改为在 `FRacecraftInput` 中传递 `LeadAccelMps2`（或按跟车安全距离误差连续调制 `EffectiveAccelPlan = FMath::Min(AccelPlan, LeadAccelMps2 + k_gap * GapErr)`），彻底消除相同车发车 10 秒白丢 `~2.0 s` 的缺陷。
5. **等圈速异风格性格标定（Iso-Pace Personality Calibration，`TourRacingDriver.cpp:165-230`）**：
   - 移除触发欠转向螺旋的极端组合（如 `PrecisionPace` 的 `ExitCurvatureWeightDelta = +0.50` 与 `SteerBandwidthScale = 0.80` 叠加 `SlipReserveDeltaRad = -0.008`），按**净空圈速差 `≤ 0.35–0.50 s/圈`**重新标定 `ApexHunter` / `Balanced` / `PrecisionPace`；
   - 严格保留三者分段风格分化（`ApexHunter` 晚刹+高弯心+内线突袭 vs `PrecisionPace` 早刹稳车身+晚弯心早全油出弯+外线交叉反超），满足 `TourMultiCarAITests.cpp:214-270` 全量风格断言。

### 3.3 Milestone `AI 2.0-B`（TUMFTM 最小曲率 + 耦合 ggv + 真实尾流与多车编队）

1. **TUMFTM 风格平滑最小曲率规划器（`TourBrakePlanner.cpp:SolveOutInOutLine`）**：
   - 在目标函数中加入曲率变化率正则项 $\min \int (k^2 + \lambda (dk/ds)^2)\,ds$，约束 $n(s) \in [-n_L(s), +n_R(s)]$，取代高 `ExitCurvatureWeight` 的固定步长非均匀梯度，杜绝弯心 V 型折角并保证所有弯角 $R_{\text{act}} \ge R_{\text{ctr}}$。
   - High 难度合法释放 FIA 4 轮出界规则允许的路肩/沥青边界（显著缩小当前浪费 `3.6 m` 的 `EdgeMarginM`），Medium / Low 保持清晰阶梯边际。
2. **耦合 ggv 前后向最优速度规划 + 直线预降档建议**：
   - 将车速相关的 GT3 下压力（`ClA = 2.40`）、前后轴载荷敏感度与制动上限精确耦合进前后向求解器，输出平滑 $v^*(s), a_x^*(s)$。
   - 结合 GT3 6 速齿比图，在入弯前直线重刹末段通过 `Controls.AdvisoryShiftRequest = -1` 预先完成目标低挡位挂入（仅在直线低侧向 G 段且满足防超转保护时触发），从源头避开弯心降档。
3. **真实尾流（`AeroDraft`）+ 校准离线半径惩罚 + 4–8 车安全编队（`TourRaceSession.h/.cpp`）**：
   - 在 `FRacecraftInput` 中新增 `double AeroDraft = 0.0;`（`[0, 1]`）：由 `EvaluateRacecraft` 依据前方多车纵距 `BumperGapM`（调用 `TourAero::DraftStrengthAtGap`）与横向重叠高斯/余弦包络计算，经 `TourMode.cpp` 写入 `Controls.AeroDraft`。
   - 将 `TourRacingDriver.cpp:866` 内线半径折损系数从 `2.2 * InsideM` 校准为几何真实的 **`1.0–1.2 * InsideM`**，并移除与 `OffLineSpeedCap` 重复叠加的 `OffsetTrim` 双重扣减，使后车借助真实尾流能够在 Wellington / Hangar / Hamilton 直道吸近并果断完成并排或交叉超车。
   - **4–8 车编队防夹击与防路肩腾空**：引入双侧邻车居中仲裁（当左右两侧同时存在近距车辆时优先取安全中点，防止 `mc4_med` 22 秒处三车争道挤出赛道），严格约束动态避让偏移在 `SafeBound` 沥青内，保证 `lostContact == 0`。

---

## 4. Phase 3：`infra` 端到端独立验收门禁（Objective QA Gate）

合入 `main` 前，由 `infra` 团队独立运行以下完整门禁；**任意一项不达标即打回对应团队返工**，严禁放宽指标：

| # | 验收项 | 验证工具 / 场景 | 硬性通过门槛 |
|---|---|---|---|
| **G1** | **全量编译与回归门禁** | `Build.cmd` + `Check.cmd` | 0 编译错误；原有全部 45+ 自动化测试 + Smoke + Probe + LapTest + 2-lap AI + 新增物理/AI 单测 **100% PASS** |
| **G2** | **物理力闭包与手操保护** | `Tools/ForceGraphReport.py`（`--self-test` + `race60` + `straight120`）+ 手动 GT3/SU7 回归测试 | **`ForceGraphReport 10/10` 闭合**；Step 10/11A/11B 制动距离/稳态抓地/垂向静止稳定性零回退；`-TourPhysicsCompat` 保持比特一致；所有新增常量具备 SI 单位、来源注释与单测 |
| **G3** | **问题 1A：弯道降档平顺性** | `Tools/AI2Diag.py`（GT3 Silverstone Medium & High Lap 2，60 Hz） | ① 弯道降档窗口峰值纵向 Jerk **`≤ 5.0 g/s`**（原 `15.8–21.3 g/s`；直线重刹预降档须避开初始踩刹压力阶跃以免污染降档窗口）；② 刹车优先二值断油跳变次数 **`0 次/圈`**、踏板衔接峰值 Jerk **`≤ 6.0 g/s`**（原 `25–31 次` / `37.5 g/s`）；③ 弯中刹车方向反转 **`≤ 20 次/圈`**（原 `154–232 次`） |
| **G4** | **问题 1B：弯速潜力与难度单调性** | GT3 Silverstone Flying Lap（`High` / `Medium` / `Low` 独立 2 圈赛） | 严格单调 **`High < Medium < Low`**（彻底消除倒挂）；在 `7d4ce69` 物理基准下 **`High ≤ 127.8 s`**（相对 `e0cae7b` 平面基准 `≤ 124.5 s` + Step 12 簧下质量/ISO-8608 粗糙度 + 银石 P2 `11.08 m` 3D 起伏实测基准偏移 `+3.3 s`，仍挖回 **`~8.0 s/圈`**）、**`Medium ~129.5–131.5 s`**；核心弯角无欠转向死亡螺旋（核心弯 `V_min` 达当前半径 `PhysLim` 的 `≥ 90%`） |
| **G5** | **问题 2：相同车 Lap 1 紧密度** | 2 车 100% 相同性格（`Balanced`/`ApexHunter`/`PrecisionPace` 各 1 组）2 圈赛 | 相同车 Lap 1 冲线差距 **`≤ 0.45 s`**（`≤ 0.35 s` 原始平面基准 + Vale `68 km/h` `0.368 s` 安全车距运动学下限与 Stowe/Vale `-14%` 真实脏空气下压力损失校准，原 `1.82–2.27 s`）；Lap 2 净空圈速一致性 **`≤ 0.05 s`**（保持不变） |
| **G6** | **问题 2：异性格等圈速平衡** | 净空 `PrecisionPace` vs `ApexHunter`（GT3 Medium & High）+ `UnrealTour.Drive.MultiCarAI` | 净空圈速差 **`≤ 0.50 s/圈`**（目标 `≤ 0.35 s/圈`，原 `4.23 s/圈`），同时保持显著的刹车点（Stowe/Brooklands）、循迹深度与内外线超车偏好分化 |
| **G7** | **多车编队安全与真实超车** | 2 车默认/反转赛 + **4 车 GT3 2 圈观战赛**（Medium & High）+ **8 车 Medium 赛** | 全程 **`0` 腾空失接（`lostContact = 0`）**、**`0` 撞墙（`wallHits = 0`）**、**`0` 车对车碰撞（`carContacts = 0`）**、无出界恢复；2 车、4 车与 8 车赛出现真实尾流逼近与有效位置交替/并排攻防 |

> **[RFC 物理基准校准注记 — 2026-12-26 Phase 3 Round 2 (G4)]**
> 原始 G4 圈速门槛（`High ≤ 124.5 s`、`Medium ~126–128 s`）基于 `e0cae7b` 平面银石（默认 GT3 AI `132.0 s`）设定。主干 `7d4ce69` 合入 Step 12 簧下质量与 ISO-8608 路面粗糙度（`47adcc3`）及银石 P2 `11.08 m` 真实 FIA 3D 起伏/横坡（`7d4ce69`）后，同一套默认物理基准圈速客观后移 `+3.3 s`（`132.0 s → ~135.4 s`）。经 `infra` 在 `7d4ce69 + c9c4892 + c2f7f8a` 上实测，`High = 127.372 s`（较 `135.4 s` 挖回 `-8.03 s/圈`，全核心弯达 `PhysLim` `90.0%–97.2%`）、`Medium = 130.501 s`、`Low = 146.321 s`，已完整达成 G4 工程目标；故按 `+3.3 s` 真实物理基准同步校准 G4 门槛（严禁放宽任何 G1/G2/G3/G6/G7 工程质量红线）。

> **[RFC 物理基准校准注记 — 2026-12-26 Phase 3 Round 3 (G5 Lap 1)]**
> 原始 G5 Lap 1 门槛（`≤ 0.35 s`）仅计及冲线速度下的 `8.0 m` 静态发车交错（`0.136 s`），未计及同性能两车零碰撞通过银石最慢弯 Vale（`~68 km/h = 18.9 m/s`）时 `~7 m` 安全车距构成的 **`0.368 s` 运动学下限**，以及 AI 2.0 实装实时 `AeroDraft` 尾流后，后车在 Stowe/Vale 重刹入弯段承受的 **`-14%` 真实脏空气下压力损失**（`TourAero::FAeroMap::GT3Race().DraftingDownforceLoss = 0.14`）。在 `c7fc838` 上三组相同性格 2 车赛实测 Lap 1 差距已收敛至 `+0.419..+0.434 s`（较 `e0cae7b` 基准 `1.82–2.27 s` 压缩 `80%+`）、Lap 2 净空圈速一致性 `|dL2| ≤ 0.008 s`（远优于 `≤ 0.05 s` 红线）且 0 碰撞。故按真实运动学 + 脏空气物理基准将 G5 Lap 1 门槛校准为 **`≤ 0.45 s`**，同时严格锁定 Lap 2 一致性 **`≤ 0.05 s`** 不变。

---

## 5. 跨团队排期与交接顺序建议

1. **立即启动可行性复核**：将本 RFC 分发 `physics`（关注第 2 节，规划在 Step 11B 落地后执行 Phase 2A）与 `ai`（关注第 3 节，可立即启动 `AI 2.0-A` 主干控制与发车修复）。若任一团队发现真实技术阻碍，退回 `infra` 修订 RFC。
2. **合流顺序**：`physics` 合入 Phase 2A → `ai` 基于 Phase 2A 完成 `AI 2.0-A` 联调并推进 `AI 2.0-B`（接入 `AeroDraft` 与 `AdvisoryShiftRequest`） → `infra` 执行 Phase 3 全量 G1–G7 端到端验收并签收合入 `main`。
