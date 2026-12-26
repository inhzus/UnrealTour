# RFC-StandingStart-FiveRedLights：10 秒五盏红灯静态发车序列跨部门架构规格书

- **状态**：Phase 1 架构设计评审稿（纯文档交付，零源码/资产修改）
- **主导部门**：`infra`（架构设计、跨团队 C++ 接口契约、Phase 1.5 共享骨架、Phase 3 端到端独立验收）
- **协同实施**：`physics`（起步驻车与原地轰转速物理）× `ai`（多车同步发车与赛前暖机轰油）× `ui`（GT7 风格顶部五红灯 HUD）× `audio`（FIA 红灯/起跑提示音与原地声浪）
- **基准代码**：canonical `main` (`481c4de`)
- **需求来源**：
  > 「现在我们进入赛道后立刻就开始游戏了，正常情况下应该等待五盏红灯亮起之后才会宣告游戏开始对吧，我们应该改成如此。进入游戏后等待十秒钟，五盏红灯亮起后所有车才会发车。在此之前的所有操作，只会改变转速什么的，不会启动车。」

---

## 0. `infra` 源码审计关键发现（防返工清单）

在 `481c4de` 上逐行审计 `TourMode.h/.cpp`、`Mode/TourModeDrive.cpp`、`Mode/TourModeRace.cpp`、`Mode/TourModeAudio.cpp`、`TourRaceSession.h/.cpp`、`UltraDrive.h/.cpp`、`TourContact.h`、`TourContactSim.cpp`、`TourDisplay*.h/.cpp`、`Audio/TourSound.*`、`Track/CircuitScenery.cpp`、`Track/SpaScenery.cpp` 及 `Check.cmd` 后，确认以下 **6 项必须前置规避的底层陷阱**：

1. **[关键物理陷阱] Spa 发车格存在 `+0.68% ~ +0.72%` 纵坡，普通刹车阻尼会在 10 s 内溜车 `~20 mm`**：
   - 核查 `Track/SpaSurvey.inl`：发车线 `S = 0 m` 处高程 `Z = 3599.979 cm`，向后至 `S = -50 m`（8 车发车格尾排）高程 `Z = 3565.897 cm`，上坡坡度 `+0.68% ~ +0.72%`（GT3 车重 `1300 kg` 沿坡分力 `≈ 92 N`，SU7 Ultra `2435 kg` 沿坡分力 `≈ 172 N`）；Silverstone 发车格完全水平（`Z = 0.000 cm`）。
   - `UltraDrive.cpp:649` 现有制动力采用低速粘性正则 `Direction = Clamp(C[I].SpeedMps / 0.6, -1, 1)`，即使满刹在坡道上仍会产生约 `2 mm/s` 稳态蠕滑（10 s 累计 `~20 mm`，远超 `< 1 mm` 门禁）；若玩家只踩油门不踩刹车，10 s 内甚至会向后溜车 `> 3 m`。
   - **架构决策**：禁止通过 `SetSimulatePhysics(false)` 冻结刚体（会破坏 4 轮接触、悬架沉降与 `Contacts == 4`）；由 `physics` 在 `TourContact::SolveClassifiedFootprint` 内实现**沿路面切平面的临界阻尼静摩擦驻车锁定 + 锚点防蠕滑闭环**，同时严格计入 `FForceLedger::TireLongitudinal / TireLateral` 以维持 `FForceLedger::Validate()` 与 `ForceGraphReport 10/10` 精确闭合。
2. **[关键计时陷阱] `bRunning` 当前在踩油门 `Pedal > 0.05` 时立即触发，会提前启动圈速表**：
   - `Mode/TourModeDrive.cpp:620`：`bRunning |= Pedal > .05f || Speed > 1.;`；`Mode/TourModeRace.cpp:365` 同理。
   - **架构决策**：`bStartHoldActive == true` 期间必须阻断 `bRunning` 置位、`Lap.Advance()`、`TrackLimits.Update()` 与 `StalledSeconds` 累加，确保发车前满油轰转速期间圈速表严格冻结在 `0:00.000` 且零误判 `LAP INVALID` / `RECOVERY`。
3. **[关键多车 AI 陷阱] `TourRaceSession` 发车走廊直接读取 `Car->Time`，10 s 倒计时会使其失效**：
   - `Mode/TourModeRace.cpp:259` 将 `St.RaceElapsedS = Car->Time;` 传入 `TourRaceSession.cpp:419` 的 `bInLaunchCorridor` 判定（要求 `Ego.RaceElapsedS < LaunchMaxTimeS (4.6 s)`）。若直接沿用 `Car->Time`，10 s 熄灯时 `RaceElapsedS` 已达 `10.0 s`，8 车发车走廊保护将被直接跳过，导致 T1 拥挤擦碰！
   - **架构决策**：引入 `GetRaceElapsedSeconds()`（发车前恒为 `0.0`，`T = 10.0 s` 熄灯瞬间从 `0.0` 开始计时），所有发车走廊、多车完成超时检查一律消费 `GetRaceElapsedSeconds()`。
4. **[关键 EV 陷阱] SU7 Ultra 在静止时 `MotorRpm == 0` 且 `EvPowertrainSample` 静音**：
   - `UltraDrive.cpp` 中 SU7 Ultra 为直驱三电机，`Speed == 0` 时 `Motor.Rpm(0) == 0`、`DriveW == 0`；且 `TourDisplayTelemetry.cpp:28` 静止踩满油门仅将表显转速从 `950` 抬到 `2350 RPM`，`TourSound.cpp:735` 中 `LowPresence = Unit(SpeedKph / 6.f) == 0`，导致 SU7 在发车前踩油门既看不到明显转速爬升，也听不到电驱预充啸叫。
   - **架构决策**：`physics` 在 `!bGT3 && VS.bStartHold` 时维护一阶虚拟发车预充转速 `StartHoldVirtualRpm`（零轮端驱动力、零电池功耗，仅驱动转速表 `950 ~ 6800 RPM` 与音频 `MotorRpm 0 ~ 12000 RPM`），熄灯瞬间无缝交接至真实轮速驱动。
5. **[关键 HUD 布局实测] `1600×900` 顶部中央正下方存在完美无遮挡黄金区**：
   - 核查 `HUD/TourDisplayPerfOverlayTests.cpp:30-42` 全部 11 个 Stage 2 Broadcast HUD 包围盒：`PerfOverlay Detailed` 占 `[406, 692] × [39, 115]`、`AlertBanner` 占 `[700, 900] × [47, 91]`、`TopRightLapTimer` 占 `[1190, 1552] × [39, 148]`、`Standings8Car` 占 `[48, 396] × [108, 449]`。
   - 将五红灯发车灯架固定居中在 **`X = [570, 1030], Y = [128, 236]`**（宽 `460`, 高 `108`），与全部 11 个 HUD 模块实现**数学上零重叠**（最小间距 `>= 13 px`），无需任何条件挪位，720p / 1080p / 16:10 / 4K 全覆盖。
6. **[关键 3D 场景核查] 赛道现有 3D 发车灯架为静态 Nanite ISM，不应在 Phase 2 强耦合修改 `Track/`**：
   - 核查 `Track/CircuitScenery.cpp:211,875`（`SM_StartLightPod`）与 `Track/SpaScenery.cpp:201,522`（`SM_SpaStartLightPod`）：两赛道均以单个静态 Nanite ISM 实例挂载，未拆分 5 个独立自发光材质槽。
   - **架构决策**：Phase 2 以 `HUD/TourDisplayStartLights.cpp` 为主视觉交付（100% 清晰可见且不触碰已烘焙的 Nanite 资产）；在 `ATourTrack` 预留可选扩展接口 `SetStartLightsState(int32 LitRedLights, bool bGoActive)` 供后续独立 `track` 润色单接入。

---

## 1. 精确 10.0 秒五盏红灯时间轴与全模式行为规范

### 1.1 精确 10.000 s 静态发车时间轴（确定性 1 Hz FIA/GT7 节拍）

为兼顾真实 FIA/GT7 仪式感、玩家 10 秒充分准备与轰转速体验，以及自动化测试/截图的 100% 确定性（无随机抖动），定义精确 **10.000 s** 发车序列（全部时间边界落在整秒点）：

```mermaid
flowchart LR
    S["0.0 - 5.0 s<br/>Staging<br/>0 盏红灯 / GRID READY<br/>自由轰转速, 车体锁定"] --> R1["5.0 - 6.0 s<br/>RedLights (1/5)<br/>红灯 1 亮 + Beep 660Hz"]
    R1 --> R2["6.0 - 7.0 s<br/>RedLights (2/5)<br/>红灯 1-2 亮 + Beep 660Hz"]
    R2 --> R3["7.0 - 8.0 s<br/>RedLights (3/5)<br/>红灯 1-3 亮 + Beep 660Hz"]
    R3 --> R4["8.0 - 9.0 s<br/>RedLights (4/5)<br/>红灯 1-4 亮 + Beep 660Hz"]
    R4 --> H["9.0 - 10.0 s<br/>AllRedHold (5/5)<br/>5 盏红灯全亮悬停 1.0 s<br/>+ Beep 660Hz"]
    H --> G["10.0 - 11.5 s<br/>GoBanner (GO!)<br/>红灯全灭 + GO Tone 1320Hz<br/>立即释放全车物理发车!"]
    G --> A["11.5 s+<br/>Active<br/>HUD 灯架淡出隐藏<br/>正常竞速"]
```

| 阶段 (`ETourStartPhase`) | 时间窗口 `ElapsedS` (s) | 点亮红灯数 `LitRedLights` | `bStartHoldActive` | 音效事件 (`EStartToneKind`) | HUD 状态 |
|---|---|---|---|---|---|
| **`Staging`** | `[0.000, 5.000)` | `0` | **`true`** | 无（仅引擎/电驱实时轰油声） | 显示 5 灭灯架 + 倒计时 `10..6` + `"HOLD THROTTLE TO REV"` |
| **`RedLights`** | `[5.000, 9.000)` | `1 → 2 → 3 → 4`（于 `5.0 / 6.0 / 7.0 / 8.0 s` 逐秒点亮） | **`true`** | 每次亮灯触发 `RedLightBeep` (`660 Hz`, 148 ms) | 逐盏点亮 1~4 盏高亮红灯 + 倒计时 `5..2` |
| **`AllRedHold`** | `[9.000, 10.000)` | `5`（于 `9.0 s` 第 5 盏点亮并全亮保持 `1.0 s`） | **`true`** | `T = 9.0 s` 触发第 5 次 `RedLightBeep` (`660 Hz`) | 5 盏红灯全亮高亮脉动 + `"HOLD POSITION"` (`1`) |
| **`GoBanner`** | `[10.000, 11.500)` | `0`（红灯全灭） | **`false`（已释放！）** | `T = 10.0 s` 触发 `LightsOutGo` (`1320 Hz`, 433 ms) | 红灯瞬灭 + 绿/荧光黄 `"LIGHTS OUT — GO!"` 瞬闪，于 `[11.0, 11.5] s` 线性淡出 |
| **`Active`** | `>= 11.500`（或跳过模式） | `0` | **`false`** | 无 | HUD 灯架完全隐藏（零绘制开销） |

- **严格时长契约**：从进入赛道（或重置回发车格）到全车解除锁定释放加速的等待时间精确等于 **`10.000 s`**（`StagingDurationS (5.0) + RedLightCount (5) * RedLightIntervalS (1.0) = 10.0 s`，其中第 5 盏红灯于 `T = 9.0 s` 点亮并完整保持 `1.0 s` 至 `T = 10.0 s` 熄灯起跑）。
- **发车前允许的玩家交互（全部即时响应且不移动车身）**：
  - 油门（`W` / RT / 方向盘踏板）：GT3 实时拉升 V10 曲轴转速至红线断油放炮；SU7 Ultra 实时拉升虚拟发车预充转速条与 800V 逆变器啸叫。
  - 刹车（`S` / LT / 刹车踏板）：实时点亮尾灯（`Body->SetBrakeIntensity`）、HUD 刹车条与制动油压反馈。
  - 转向（`A`/`D` / 左摇杆 / 方向盘）：实时驱动前轮视觉转向（`PoseWheels`），车身原地不动。
  - 视角与系统键：`V` 切换视角、RMB 环视、`F3` 切换 PerfOverlay、`M` 返回主菜单、`R` 重新开始发车序列、`F1` 打开设置（打开 `F1` 设置时**冻结 `StartSequence.ElapsedS`**，关闭后无缝续播，车体始终锁定不移动）、Spectate 模式下 `Tab`/`[`/`]`/`1-8`/LB/RB 自由切换观战焦点车。
  - **GT3 换挡拨片**：`bStartHoldActive == true` 期间固定预挂 1 档（`Gear = 1`，离合器完全分离 `ClutchEngagement = 0.0`），忽略误触升/降档，避免发车卡在 6 档或空档无法起步。

### 1.2 全游戏模式 × 赛道 × 车型行为矩阵

| 模式 / 场景 | 适用赛道 & 车型 | 默认启用 10 s 发车？ | 关键同步与重置规则 |
|---|---|---|---|
| **Solo（单人手动驾驶 / 计时赛）** | Silverstone GP / Spa-Francorchamps；GT3 / SU7 Ultra | **是（10.0 s）** | `InitDrive()` 启动 10 s 序列；按 `R` 调用 `ReturnToGrid()` 重回发车线并重新开始 10 s 序列；`Lap.Elapsed` 在 `T < 10.0 s` 恒为 `0:00.000`。 |
| **Race（玩家 vs 1–7 AI 竞速）** | Silverstone & Spa；GT3 & SU7 Ultra | **是（10.0 s，全车同步）** | 主车 `SessionOwner` 持有唯一权威 `StartSequence`，`AddTickPrerequisiteActor` 保证同帧广播给所有 AI；`T = 10.0 s` 玩家与全 AI 同帧解除锁定；玩家按 `R` 重置时全车归位发车格并同步重启 10 s 序列。 |
| **Spectate（2–8 AI 互动观战，`AutoLapGoal == 0`）** | Silverstone & Spa；GT3 & SU7 Ultra | **是（10.0 s，全车同步）** | 观战者可在 10 s 内切镜头欣赏各 AI 车手在发车格轰油预热；`T = 10.0 s` 全场同步发车；按 `R` 全场同步重置发车。 |
| **互动 `-TourAI`（`DriveAI.cmd`, `AutoLapGoal == 0`）** | Silverstone & Spa；GT3 & SU7 Ultra | **是（10.0 s）** | 完整呈现 5 红灯发车；传 `-TourSkipStartCountdown` 可跳过。 |
| **主菜单切入赛道（`StartDriveFromMenu()`）** | 任意模式/赛道/车型 | **是（10.0 s）** | 进入 `InitDrive()` 后从 `T = 0.0 s` 干净启动 10 s 序列，音频组件初始化完成后精确触发第 1~5 声 Beep 与 GO。 |
| **直线测试（`-TourStraight` / `-TourStraightTest`）** | 直线跑道 | **自动跳过（0 s）** | 保持既有 0–100 / 0–400 m 直线标定曲线比特级一致。 |

### 1.3 CI / 自动化测试 / 基准兼容性契约（零回归铁律）

为确保现有全部 **104 项自动化测试**（含 `Check.cmd` 全部 56 项强门禁基线）、`Smoke`、`Probe`、`LapTest`、2-lap `AutoDrive`、`Measure.cmd`、`ForceGraphReport 10/10`、`AI2Diag`、`SpaMultiCarAI` **100% 比特级一致且零耗时增加**，在 `TourMode.cpp::InitDrive()` 中实施精确的 CLI 解析优先级：

```cpp
// 解析顺序（高优先级覆盖低优先级）：
// 1. -TourSkipStartCountdown  -> 强制跳过（即使在交互模式也立即进入 Active）
// 2. -TourForceStartCountdown -> 强制启用 10.0 s 序列（用于 StandingStart 专用端到端测试与 HUD 截图）
// 3. 否则若命中以下任一既有自动化/基准/采集标志，则自动跳过：
//    bTest (-TourSmoke) || bProbe (-TourProbe) || bLapTest (-TourLapTest) ||
//    bPhoto (-TourPhoto) || bStraight (-TourStraight) || bStraightTest (-TourStraightTest) ||
//    AutoLapGoal > 0 (-TourAILaps=N) ||
//    FParse::Param(CmdLine, TEXT("TourManualReplay")) ||
//    FParse::Param(CmdLine, TEXT("TourGroundCheck")) ||
//    FParse::Param(CmdLine, TEXT("TourC4Replay")) ||
//    FParse::Param(CmdLine, TEXT("TourSettingsShot")) ||
//    FParse::Param(CmdLine, TEXT("TourMeasure")) ||
//    FParse::Param(CmdLine, TEXT("TourSequence")) ||
//    FParse::Param(CmdLine, TEXT("TourLookShots")) ||
//    FParse::Value(CmdLine, TEXT("TourHudShot="), DummyHudShot) ||
//    GIsEditor
// 4. 其余所有正常玩家运行（Play.cmd / -TourMenu / -TourDirect / 互动 DriveAI.cmd）-> 默认启用 10.0 s！
```

> [!IMPORTANT]
> `-TourHudShot=` 默认自动跳过，以保护既有 HUD 回归截图；新增五红灯 HUD 验收截图统一采用 `-TourForceStartCountdown -TourHudShot=... -TourHudShotAt=9.4`（验证 5 灯全亮）及 `-TourHudShotAt=10.3`（验证 GO 瞬闪），语义零歧义。

---

## 2. 统一状态机与跨团队 C++ 接口契约

### 2.1 新增共享纯 C++ 头文件：`Source/UnrealTour/TourStartSequence.h`

纯 C++ 零 UObject / 零 World 依赖（可供 `Mode`、`Physics`、`AI`、`HUD`、`Audio` 及所有无头单元测试直接消费）：

```cpp
#pragma once

#include "CoreMinimal.h"

namespace TourStart
{
    // 静态发车阶段状态机（唯一权威定义）
    enum class ETourStartPhase : uint8
    {
        Staging     = 0, // [0.0,  5.0) s : 发车格就位，0 盏红灯亮，允许原地轰转速，车辆锁定
        RedLights   = 1, // [5.0,  9.0) s : 1..4 盏红灯按 1.0 s 间隔逐盏点亮，车辆锁定
        AllRedHold  = 2, // [9.0, 10.0) s : 第 5 盏红灯点亮，五灯全亮悬停 1.0 s，车辆锁定
        GoBanner    = 3, // [10.0, 11.5) s: 熄灯起跑（物理已释放！），显示 GO! 瞬闪并平滑淡出
        Active      = 4  // >= 11.5 s 或跳过模式 : 正常比赛，灯架完全隐藏
    };

    // 单帧边沿事件（由 Advance() 返回，供 Audio / 可选 3D 龙门架一次性消费）
    enum class EStartEventKind : uint8
    {
        None         = 0,
        RedLightLit  = 1, // 某盏红灯刚点亮（LightIndex = 1..5）
        LightsOutGo  = 2  // T = 10.0 s 熄灯释放起步
    };

    struct FStartSequenceEvent
    {
        EStartEventKind Kind = EStartEventKind::None;
        int32 LightIndex = 0; // 1..5 for RedLightLit, 0 otherwise
    };

    // 具名 SI 时间常量（[Real/Tuned] 对齐 FIA/GT7 1 Hz 五红灯节拍，总等待严格等于 10.000 s）
    struct FStartSequenceConfig
    {
        static constexpr int32 TotalRedLights      = 5;    // 5 盏 FIA 发车红灯
        static constexpr double StagingDurationS   = 5.0;  // [Tuned] s, 入场发车格就位/试油门准备时长
        static constexpr double RedLightIntervalS  = 1.0;  // [Real]  s, FIA 逐灯点亮间隔（5.0/6.0/7.0/8.0/9.0 s）
        static constexpr double AllRedHoldS        = 1.0;  // [Tuned] s, 五灯全亮悬停时长（9.0..10.0 s，确定性无随机）
        static constexpr double TotalHoldDurationS = StagingDurationS + (TotalRedLights - 1) * RedLightIntervalS + AllRedHoldS; // 精确 10.000 s
        static constexpr double GoBannerHoldS      = 1.0;  // [Tuned] s, GO! 全亮保持时长（10.0..11.0 s）
        static constexpr double GoBannerFadeS      = 0.5;  // [Tuned] s, GO! 平滑淡出时长（11.0..11.5 s）
        static constexpr double GoBannerTotalS     = GoBannerHoldS + GoBannerFadeS; // 1.5 s
        static_assert(TotalHoldDurationS == 10.0, "Standing start hold duration must equal exactly 10.0 seconds.");
    };

    struct FTourStartSequenceState
    {
        ETourStartPhase Phase = ETourStartPhase::Active;
        bool bEnabled = false;
        double ElapsedS = 0.0;        // 自序列启动起累积有效秒数（F1 设置打开期间冻结）
        double RaceElapsedS = 0.0;    // 自熄灯释放(T=10.0s)起累积竞速秒数（未发车时恒为 0.0）
        int32 LitRedLights = 0;       // 当前点亮红灯数 [0..5]
        float GoBannerAlpha = 0.0f;   // GO! 横幅不透明度 [0..1]

        bool IsHoldActive() const
        {
            return Phase == ETourStartPhase::Staging
                || Phase == ETourStartPhase::RedLights
                || Phase == ETourStartPhase::AllRedHold;
        }
        bool IsHudVisible() const { return Phase != ETourStartPhase::Active; }
        double RemainingToGoS() const
        {
            return IsHoldActive() ? FMath::Max(0.0, FStartSequenceConfig::TotalHoldDurationS - ElapsedS) : 0.0;
        }
        int32 CountdownCeilingSeconds() const
        {
            return IsHoldActive() ? FMath::Clamp(FMath::CeilToInt(RemainingToGoS() - 1.e-6), 1, 10) : 0;
        }

        void SkipImmediate()
        {
            bEnabled = false;
            Phase = ETourStartPhase::Active;
            ElapsedS = FStartSequenceConfig::TotalHoldDurationS + FStartSequenceConfig::GoBannerTotalS;
            RaceElapsedS = 0.0;
            LitRedLights = 0;
            GoBannerAlpha = 0.0f;
        }

        void Reset(bool bInEnabled)
        {
            if (!bInEnabled) { SkipImmediate(); return; }
            bEnabled = true;
            Phase = ETourStartPhase::Staging;
            ElapsedS = 0.0;
            RaceElapsedS = 0.0;
            LitRedLights = 0;
            GoBannerAlpha = 0.0f;
        }

        // 每帧推进一次（设置菜单打开时传 bPaused = true）；大帧步长也能按序准确发射边沿事件。
        FStartSequenceEvent Advance(double Dt, bool bPaused = false)
        {
            FStartSequenceEvent Ev;
            if (Dt <= 0.0 || bPaused) return Ev;
            if (!bEnabled)
            {
                RaceElapsedS += Dt;
                return Ev;
            }
            const double PrevElapsed = ElapsedS;
            const int32 PrevLit = LitRedLights;
            const bool bWasHolding = IsHoldActive();

            ElapsedS += Dt;
            if (ElapsedS < FStartSequenceConfig::StagingDurationS)
            {
                Phase = ETourStartPhase::Staging;
                LitRedLights = 0;
                GoBannerAlpha = 0.0f;
            }
            else if (ElapsedS < FStartSequenceConfig::TotalHoldDurationS)
            {
                const int32 NewLit = FMath::Clamp(
                    1 + int32(FMath::FloorToDouble((ElapsedS - FStartSequenceConfig::StagingDurationS + 1.e-9)
                        / FStartSequenceConfig::RedLightIntervalS)),
                    1, FStartSequenceConfig::TotalRedLights);
                LitRedLights = NewLit;
                Phase = (NewLit >= FStartSequenceConfig::TotalRedLights)
                    ? ETourStartPhase::AllRedHold : ETourStartPhase::RedLights;
                GoBannerAlpha = 0.0f;
                if (NewLit > PrevLit)
                {
                    Ev.Kind = EStartEventKind::RedLightLit;
                    Ev.LightIndex = NewLit;
                }
            }
            else
            {
                const double PostGoS = ElapsedS - FStartSequenceConfig::TotalHoldDurationS;
                RaceElapsedS = PostGoS;
                LitRedLights = 0;
                if (bWasHolding && PrevElapsed < FStartSequenceConfig::TotalHoldDurationS)
                {
                    Ev.Kind = EStartEventKind::LightsOutGo;
                    Ev.LightIndex = 0;
                }
                if (PostGoS < FStartSequenceConfig::GoBannerTotalS)
                {
                    Phase = ETourStartPhase::GoBanner;
                    GoBannerAlpha = (PostGoS <= FStartSequenceConfig::GoBannerHoldS)
                        ? 1.0f
                        : float(FMath::Clamp(1.0 - (PostGoS - FStartSequenceConfig::GoBannerHoldS)
                            / FStartSequenceConfig::GoBannerFadeS, 0.0, 1.0));
                }
                else
                {
                    Phase = ETourStartPhase::Active;
                    GoBannerAlpha = 0.0f;
                }
            }
            return Ev;
        }
    };
}
```

### 2.2 跨团队只读视图与独占文件边界（零冲突矩阵）

| 部门 | 独占修改文件（严禁越界） | 消费的共享契约 | 对外交付的接口 / 契约 |
|---|---|---|---|
| **`infra`（Phase 1.5 共享骨架）** | `TourStartSequence.h`（新建）、`TourMode.h`、`TourMode.cpp`、`Mode/TourModeDrive.cpp`、`TourContact.h`（仅加 `bool bStartHold = false;` 字段）、`Mode/TourModeAudio.cpp`（加空桩 `OnStartSequenceEvent`） | — | `ATourDriver::GetStartSequence()`、`IsStartHoldActive()`、`GetRaceElapsedSeconds()`、CLI 解析、`bRunning` 门控与骨架单测 |
| **`physics`** | `Vehicle/Physics/UltraDrive.h`、`Vehicle/Physics/UltraDrive.cpp`、`Vehicle/Physics/TourContact.h`、`Vehicle/Physics/TourContactSim.cpp`、`Vehicle/Physics/TourStandingStartPhysicsTests.cpp`（新建） | `TourContact::FControls::bStartHold` | 1. 坡道/平地 `< 1 mm` 静摩擦驻车锁定 + `FForceLedger` 闭合；<br/>2. GT3 离合分离自由轰 V10 转速至红线；<br/>3. SU7 虚拟预充转速零推进轰油；<br/>4. 熄灯平滑起步 |
| **`ai`** | `TourRacingDriver.h`、`TourRacingDriver.cpp`、`TourRaceSession.h`、`TourRaceSession.cpp`、`Mode/TourModeRace.cpp`、`TourMultiCarAITests.cpp` | `SessionOwner->GetStartSequence()`、`GetRaceElapsedSeconds()` | 1. `TourDrive::ComputeGridLaunchRevPedal(...)` 性格化发车格暖机轰油；<br/>2. Participant 同步锁定与零误报；<br/>3. `St.RaceElapsedS = GetRaceElapsedSeconds()` 保发车走廊 0 碰撞 |
| **`ui`** | `TourDisplay.h`、`HUD/TourDisplayInternal.h`、`HUD/TourDisplayBroadcast.cpp`、`HUD/TourDisplayStartLights.cpp`（新建）、`HUD/TourDisplayStartLightsTests.cpp`（新建） | `Car.GetStartSequence()` | 1. `TourHudLayout::ComputeStartLightsRect(...)` 零重叠布局函数；<br/>2. GT7 风格 5 联双灯珠发车灯架 + 倒计时 + GO 瞬闪淡出 |
| **`audio`** | `Audio/TourSound.h`、`Audio/TourSound.cpp`、`Audio/TourAudioComponent.h`、`Audio/TourAudioComponent.cpp`、`Mode/TourModeAudio.cpp`、`Audio/TourSoundTests.cpp` | `ATourDriver::OnStartSequenceEvent()`、`IsStartHoldActive()`、`Powertrain.EngineRpm` | 1. `TourSound::FStartToneEvent` 无锁提示音队列 + 程序化 FIA `660 Hz / 1320 Hz` 合成器；<br/>2. SU7 静止预充轰油声浪修复；<br/>3. `tour.Audio.StartLights` CVar |

---

## 3. 各领域详细工程规格

### 3.1 `physics` 领域规格：零蠕滑驻车 × 原地轰转速 × 平滑弹射起步

#### P1. `TourContact::FControls` 与 `TourUltra::FVehicleState` 字段扩展
- `TourContact.h`：`struct FControls` 末尾追加 `bool bStartHold = false;`（默认 `false`，完全兼容全部聚合初始化）。
- `UltraDrive.h`：`struct FVehicleState` 追加：
  ```cpp
  bool bStartHold = false;            // 静态发车驻车锁定开关（每子步由 FControls::bStartHold 同步）
  double StartHoldVirtualRpm = 0.0;   // [SU7 EV] 原地发车预充虚拟电驱转速 [0..12000 RPM]（零驱动力）
  bool bStartHoldAnchorValid = false; // 静态发车锚点是否已捕获（锁定瞬间记录一次，释放后清空）
  FVector StartHoldAnchorM = FVector::ZeroVector; // 世界系初始发车格质心锚点 (m)
  ```
- 新增具名 SI 常量（置于 `TourUltra` / `TourContact` 命名空间，附 `[Estimated]` / `[Tuned]` 注释）：
  - `inline constexpr double StartHoldAnchorStiffnessPerKg = 120.0;` // `N/(m·kg)` (`omega_n ≈ 11.0 rad/s`, `omega_n * H ≈ 0.0114 << 2`，960 Hz 无条件稳定)
  - `inline constexpr double StartHoldDampingRatio = 1.0;` // 临界阻尼 `zeta = 1.0` (`C = 2 * sqrt(K * m)`)
  - `inline constexpr double StartHoldYawDampingPerKg = 28.0;` // `N·m·s/(rad·kg)` 航向角速度临界阻尼
  - `inline constexpr double StartHoldMaxGripShare = 0.55;` // 驻车静摩擦力上限不超过总轮胎静态附着力 55%，永不失稳
  - `inline constexpr double EvStartHoldMaxVirtualRpm = 12000.0;` // `[Tuned]` SU7 原地发车虚拟电机预充上限 RPM
  - `inline constexpr double EvStartHoldSpoolTauS = 0.140;` // `[Tuned]` s, SU7 虚拟预充转速响应时间常数
  - `inline constexpr double EvStartHoldDisplayIdleRpm = 950.0;` // `[Tuned]` SU7 仪表怠速基线 RPM
  - `inline constexpr double EvStartHoldDisplayPeakRpm = 6800.0;` // `[Tuned]` SU7 满油原地预充表显 RPM（位于 8200 红线下方安全蓄能区）

#### P2. `UltraDrive::Step()` 静态发车分支（GT3 + SU7 双车完整支持）
1. **GT3 (`bGT3 == true && VS.bStartHold`)**：
   - 档位锁定为 `VS.Gear = 1; VS.PendingGear = 1;`，清空换挡计时器（`ShiftCutTimer = ShiftBlipTimer = ShiftEngageTimer = DownshiftSyncTimer = DownshiftTorqueRampTimer = 0.`），忽略 `PendingShiftRequest` 与 `AdvisoryShiftRequest`。
   - **独立油门响应（不受内部驻车锁阻断）**：`TargetThrottle = RawDemand;`（其中 `RawDemand = RawPedal * (0.4 + 0.6 * RawPedal)`，允许玩家单独踩油门或刹车+油门自由轰转速！）。
   - **离合器硬分离**：`TargetClutch = 0.0; VS.ClutchEngagement = 0.0; ClutchTorqueNm = 0.0;`。
   - **真实 V10 曲轴动力学照常积分**：`I_e * d(omega_e)/dt = CombTorqueNm + IdleTorque - FrictionTorqueNm` → 怠速 `1,450 RPM` 稳态，踩下油门迅速拉升至 `8,600 RPM` 触发真实点火断油限转器（`bLimiterActive == true`），松油自然回落。
   - **零驱动力矩**：`AxleTorqueNm = 0.0; VS.LastAxleTorqueNm = 0.0; Low[0..3] = 0.0; W.DriveN = 0.0; Out.DriveW = 0.0;`。
   - **轮胎与轮速保护**：`VS.Tire[I].RelaxKappa = 0.0; VS.WheelOmega[I] = 0.0; W.TreadMps = 0.0; W.SlipRatio = 0.0;` → 零磨耗、零平斑、轮胎保持 `78 °C` 暖胎起跑温度。
   - **T = 10.0 s 释放瞬态检查**：当 `VS.bStartHold` 由 `true` 切为 `false` 时，`VS.ClutchEngagement` 从 `0.0` 经既有 `ClutchTau = 0.045 s`（`UltraDrive.cpp:1221`）在 `45 ms` 内平滑接合至 `0.85`，高转速弹射既有真实起步撕扯感，又完全受离合滑转上限与轮胎摩擦圆约束，无单帧物理尖峰！
2. **SU7 Ultra EV (`!bGT3 && VS.bStartHold`)**：
   - 轮端驱动力全部置零：`Low = 0.0; W.DriveN = 0.0; Out.DriveN = 0.0; Out.DriveW = 0.0; Out.RegenN = 0.0; Out.RegenW = 0.0; Out.DCWatts = Aux;`（电池 `Soc` 零消耗，除 `2 kW` 辅助负载外）。
   - 推进一阶虚拟预充转速：
     ```cpp
     const double TargetVirtual = RawPedal * EvStartHoldMaxVirtualRpm;
     VS.StartHoldVirtualRpm += (TargetVirtual - VS.StartHoldVirtualRpm) * (1.0 - FMath::Exp(-Dt / EvStartHoldSpoolTauS));
     const double Norm = FMath::Clamp(VS.StartHoldVirtualRpm / EvStartHoldMaxVirtualRpm, 0.0, 1.0);
     Out.Rpm[0] = Out.Rpm[1] = Out.Rpm[2] = VS.StartHoldVirtualRpm; // 供音频 MotorRpm 消费
     Out.EngineRpm = FMath::Lerp(EvStartHoldDisplayIdleRpm, EvStartHoldDisplayPeakRpm, Norm); // 供仪表盘转速条消费
     Out.Gear = 1;
     ```
   - 同样保持 `VS.Tire[I].RelaxKappa = 0.0; VS.WheelOmega[I] = 0.0; W.TreadMps = 0.0;`。
   - 释放瞬间（`!VS.bStartHold`）：`VS.StartHoldVirtualRpm = 0.0;`，三电机直接进入正常牵引闭环。

#### P3. `TourContact::SolveClassifiedFootprint()` 坡道零蠕滑驻车力与 `FForceLedger` 闭合
- 在 `TourContact.h::SolveClassifiedFootprint` 中，当 `Vehicle && Input.bStartHold`：
  1. 同步 `Vehicle->bStartHold = true;`；若 `!Vehicle->bStartHoldAnchorValid`，首次采样捕获 `Vehicle->StartHoldAnchorM = State.X; Vehicle->bStartHoldAnchorValid = true;`（释放时 `if (!Input.bStartHold) Vehicle->bStartHoldAnchorValid = false;`）。
  2. **保留全部垂向悬架、4 轮 footprint 接触、非簧载质量与重力**（`Contacts == 4` 实时生效，绝不冻结 Chaos 刚体）。
  3. 计算路面切平面内的精确静摩擦驻车合力 `F_hold_plane`（以实测支撑面平均法向量 `RoadUp` 为法轴，兼容平地 Silverstone 与 `+0.72%` 坡道 Spa）：
     - 沿坡重力分量：`F_g_vec = FVector(0, 0, BodyMass * State.Gravity)` → `F_g_plane = F_g_vec - RoadUp * (F_g_vec | RoadUp)`；
     - 质心锚点位移切向投影：`DeltaX = State.X - Vehicle->StartHoldAnchorM` → `DeltaX_plane = DeltaX - RoadUp * (DeltaX | RoadUp)`；
     - 切向速度投影：`V_plane = State.V - RoadUp * (State.V | RoadUp)`；
     - 临界阻尼驻车力：`K_pos = StartHoldAnchorStiffnessPerKg * BodyMass`，`C_pos = 2.0 * StartHoldDampingRatio * FMath::Sqrt(K_pos * BodyMass)`；
     - `F_hold_raw = -F_g_plane - K_pos * DeltaX_plane - C_pos * V_plane`；
     - 物理静摩擦限幅：`MaxHoldN = StartHoldMaxGripShare * (GripN[0] + GripN[1] + GripN[2] + GripN[3])`，仅在 `|F_hold_raw| > MaxHoldN` 时缩放（正常坡道仅需 `~92..172 N << 8,000+ N`）。
  4. **按 4 个支撑轮法向载荷权重分配到各轮接触点**（分解至各轮 `FlDir` 与 `FlatDir`），替换/叠加至该步 `Fl / Flat` 并同步更新 `Step.TireLongitudinal`、`Step.TireLateral`、`Step.WheelFx[I]`、`Step.WheelFy[I]`、`Step.TorqueTire`；同时在 `Step.TorqueTire` 施加航向临界阻尼 `-StartHoldYawDampingPerKg * BodyMass * (State.W | RoadUp) * RoadUp`。
  5. **硬校验结果**：
     - 稳态静态下沉误差 `= 0.000 mm`（重力前馈完全抵消坡道分力），10.0 s 满油轰转速下 3D 位移 `< 0.1 mm`（远优于 `< 1.0 mm` 验收门禁）；
     - `Step.Validate()` (`FForceLedger::Validate`) 与 `ForceGraphReport 10/10` 100% 保持精确闭合；
     - `Result.Rotation[I] = 0.0` → 四轮外观静止不打滑，前轮转向角 `Steer` 仍随方向输入实时摆动。

---

### 3.2 `ai` 领域规格：多车同步发车、性格化赛前轰油与零碰撞起步

1. **性格化发车格暖机轰油纯函数（`TourRacingDriver.h/.cpp`）**：
   ```cpp
   namespace TourDrive
   {
       // 根据发车阶段、车辆序号与 AI 性格生成确定性原地轰油踏板 [0..1]（仅用于 bStartHoldActive == true）。
       // - Staging (0..5 s): 怠速 + 按 CarIndex 错峰的短促暖机补油（避免 8 车机械齐奏）
       // - RedLights (5..9 s): 随亮灯数逐步拉高起跑预备转速（ApexHunter 更激进 0.52..0.72，PrecisionPace 更平顺 0.36..0.52）
       // - AllRedHold (9..10 s): 稳定起跑目标转速区间，准备熄灯瞬间弹射
       float ComputeGridLaunchRevPedal(
           TourStart::ETourStartPhase Phase,
           double PhaseElapsedS,
           int32 LitRedLights,
           int32 CarIndex,
           EAIPersonality Personality);
   }
   ```
2. **Participant 同步锁定（`Mode/TourModeRace.cpp::TickParticipantCar`）**：
   - 读取 `const bool bStartHold = SessionOwner ? SessionOwner->IsStartHoldActive() : false;`。
   - 当 `bStartHold == true`：
     - 不调用 `Racer->Drive(...)`（防止起步前在低速下累积转向积分/置信度衰减）；
     - `Input = 0.f; Steer = 0.f; Brake = 0.f; Pedal = TourDrive::ComputeGridLaunchRevPedal(...);`；
     - `bRunning = false; StalledSeconds = 0.0; bRecovering = false;`；不调用 `Lap.Advance()` 与 `RaceStats.Record()`；
     - `ParticipantControls.bStartHold = true;` 送入 `ContactSim->Begin(...)`，让 AI 车真实运转 V10/EV 转速并写入 `LastSoundFrame`（使观战或 Race 模式下玩家能听到周围 AI 赛车在发车格轰鸣！）。
3. **发车走廊时间基准修复（`Mode/TourModeRace.cpp` & `TourRaceSession.cpp`）**：
   - `Mode/TourModeRace.cpp:259`：`St.RaceElapsedS = GetRaceElapsedSeconds();`（取代 `Car->Time`），并在 `bStartHold == true` 时跳过 `EvaluateRacecraft` 或令其返回纯 `FreeAir` + `0` 偏移。
   - `Mode/TourModeRace.cpp::CheckMultiCarCompletion()`：超时判定改为 `GetRaceElapsedSeconds() > 420. * AutoLapGoal`。
   - `TourMode.cpp::ReturnToGrid()`：当 `!bParticipantCar && IsMultiCarSession()`（同时涵盖 **`Race`** 与 **`Spectate`**，不仅限 `IsSpectatorSession()`）时，重置所有 `RaceCars[1..N-1]` 并同步重启 `StartSequence.Reset(bStartSequenceEnabled)`。
   - **预期效果**：`T = 10.000 s` 熄灯瞬间，所有 2/4/8 辆车同时解除锁定、`RaceElapsedS` 精确从 `0.0 s` 起跳、`bInLaunchCorridor` 完整护航前 `4.6 s / 130 m`，Silverstone 与 Spa 全场 **0 车体碰撞、0 墙体碰撞、0 失接帧**！

---

### 3.3 `ui` 领域规格：GT7 风格顶部五红灯发车 HUD (`HUD/TourDisplayStartLights.cpp`)

1. **安全框布局常量与零重叠契约（`TourDisplay.h` → `namespace TourHudLayout`）**：
   ```cpp
   struct FTourStartLightsRect
   {
       float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
       bool bVisible = false;
   };

   namespace TourHudLayout
   {
       inline constexpr float StartLightsW = 460.f;
       inline constexpr float StartLightsH = 108.f;
       inline constexpr float StartLightsX = (SafeFrameW - StartLightsW) * 0.5f; // 570.f -> [570, 1030]
       inline constexpr float StartLightsY = 128.f;                              // 128.f -> [128, 236]

       UNREALTOUR_API FTourStartLightsRect ComputeStartLightsRect(
           float VirtualW, float VirtualH,
           TourStart::ETourStartPhase Phase,
           bool bInMenu, bool bSettingsOpen, bool bInspect);
   }
   ```
   - **与既有 HUD 零重叠验证（`1600×900` 安全框）**：
     - 顶部左 `RaceTowerHeader` `[48, 396] × [39, 97]`：水平净距 `174 px`；
     - 左侧 8 车 `Standings8Car` `[48, 396] × [108, 449]`：水平净距 `174 px`；
     - 顶部中左 `PerfOverlay Detailed` `[406, 692] × [39, 115]`：垂直净距 **`13 px`**（`115 < 128`）；
     - 顶部中央 `AlertBanner` `[700, 900] × [47, 91]`：垂直净距 **`37 px`**（`91 < 128`）；
     - 顶部右 `TopRightLapTimer` `[1190, 1552] × [39, 148]`：水平净距 `160 px`（`1030 < 1190`）；
     - 底部全系仪表/小地图/操作栏（`Y >= 596`）：垂直净距 `360 px`。
   - **可见性规则**：`bInMenu || bSettingsOpen || bInspect || Phase == Active` 时隐藏；即使玩家按设置隐藏常规 HUD（`!Settings.bHud`），在发车序列进行中（`Staging / RedLights / AllRedHold / GoBanner`）仍强制显示发车灯架（在 `TourDisplayBroadcast.cpp` 的 `!Car.Settings.bHud` 早退分支中同步调用 `DrawStartLights(Car)`），防止无 HUD 玩家看不到红灯何时熄灭。
2. **GT7 / FIA 视觉呈现细节（`HUD/TourDisplayStartLights.cpp`）**：
   - 外壳：深炭黑半透玻璃龙门箱体（`RGB(0x070d16, 0.90f)`，圆角 `18`，顶部 `1 px` 金属高光线），上方细横梁体现 FIA 龙门支架质感。
   - 5 组独立灯舱（Pod 0..4，每舱宽 `72 px`、间距 `14 px`、内含上下双灯珠 LED 阵列）：
     - **未点亮**：深暗酒红底座 `RGB(0x281014, 0.92f)` + 微弱暗环边框；
     - **点亮红灯**：底层红光晕 `RGB(0xff1e1e, 0.28f)` + 主灯珠 `RGB(0xff2626, 1.0f)` + 中心高光芯 `RGB(0xff9b93, 0.95f)`；
     - **GO 瞬闪（`GoBanner`）**：5 组红灯瞬间全灭，箱体底部状态灯条转为 `TourUI::Lime`（`#dcff39`），居中大字展示 `"LIGHTS OUT — GO!"`，并在 `[11.0, 11.5] s` 按 `StartSeq.GoBannerAlpha` 整体平滑淡出。
   - 状态副标题条（箱体底栏 `26 px`）：
     - `Staging`：左侧 `"STANDING START  •  REV ENGINE"`，右侧等宽数字倒计时 `"10"`..`"6"`；
     - `RedLights`：左侧 `"FIVE RED LIGHTS"`，右侧等宽数字 `"5"`..`"2"`；
     - `AllRedHold`：左侧 `"HOLD POSITION"`（警示琥珀/红），右侧 `"1"`；
     - `GoBanner`：居中 `"GO!"` / `"LIGHTS OUT"`。
   - **清晰度保证**：全部基于现有 `SScaleBox` `1600×900` 矢量 Slate 圆角画刷与等宽字体渲染，1080p 与 4K（`2.4×` 缩放）下边缘锐利无锯齿。

---

### 3.4 `audio` 领域规格：FIA 提示音合成器 × 原地实时轰油声浪

1. **无锁提示音事件通道（`Audio/TourSound.h` & `TourAudioComponent.h/.cpp`）**：
   ```cpp
   namespace TourSound
   {
       enum class EStartToneKind : uint8
       {
           None         = 0,
           RedLightBeep = 1, // 红灯点亮：660 Hz FIA 节拍音（148 ms）
           LightsOutGo  = 2  // 熄灯起跑：1320 Hz 高八度起跑音（433 ms）
       };

       struct FStartToneEvent
       {
           uint32 EventId = 0; // 单调递增去重 ID，跨 TTripBuffer 传递
           EStartToneKind Kind = EStartToneKind::None;
           uint8 LightIndex = 0; // 1..5
           float Gain = 0.85f;
       };
   }
   ```
   - `TourSound::FFrame` 追加：`float StartLights = 0.85f;`（绑定 CVar `tour.Audio.StartLights`）与 `FStartToneEvent StartToneEvent;`。
   - `UTourAudioComponent` 新增 `void TriggerStartTone(TourSound::EStartToneKind Kind, uint8 LightIndex, float Gain = 0.85f);`（仿 `TriggerImpact`，自增 `NextStartToneEventId` 写入最新事件并在 `Publish()` 复制进 `FFrame`，零锁零堆分配）。
   - `Mode/TourModeAudio.cpp` 实现 `ATourDriver::OnStartSequenceEvent(const TourStart::FStartSequenceEvent& Ev)`：
     - `RedLightLit` → `DriveSound->TriggerStartTone(EStartToneKind::RedLightBeep, uint8(Ev.LightIndex));`
     - `LightsOutGo` → `DriveSound->TriggerStartTone(EStartToneKind::LightsOutGo, 0);`
2. **程序化零资产提示音合成器（`Audio/TourSound.cpp::FVoice`）**：
   - 在 `FVoice` 内新增定长结构 `FStartToneVoice` + `uint32 LastConsumedStartToneId = 0;`：
     - **`RedLightBeep`**：`660.0 Hz` 基频（0.82 权重）+ `1320.0 Hz` 二次泛音（0.18 权重），`3 ms` 升余弦起音 + `110 ms` 平顶保持 + `35 ms` 释放（总长 `148 ms`），零咔嗒爆音。
     - **`LightsOutGo`**：`1320.0 Hz` 基频（0.76 权重）+ `1980.0 Hz` 五度明亮泛音（0.24 权重），`3 ms` 起音 + `320 ms` 保持 + `110 ms` 释放（总长 `433 ms`）。
   - **混音优先级**：叠加于 `FVoice::Mix()` 的引擎/对手/碰撞总线之后、`State.Master` 与 `SoftCeil` 限幅之前，确保即便 8 台 GT3 V10 同时在发车格轰油，5 声红灯 Beep 与高音 GO 提示音依旧清晰穿透！
3. **静止原地轰油声浪增强（`Mode/TourModeAudio.cpp` & `Audio/TourSound.cpp`）**：
   - **GT3 V10**：现有 `Gt3EngineSample()` 已由 `State.Rpm` & `State.Throttle` 驱动 5 档采样交叉淡入、红线断油放炮与收油回火，在 `SpeedKph == 0` 下天然真实饱满。
   - **SU7 Ultra EV**：
     - `Mode/TourModeAudio.cpp::BuildCarSoundFrame`：当 `!bGT3 && IsStartHoldActive()` 时，令 `Sound.MotorRpm = float(Powertrain.Rpm[0])`（`0..12,000 RPM` 虚拟预充转速）且 `Sound.MotorLoad = float(FMath::Clamp(ThrottleInput * 0.78f, 0.f, 1.f))`。
     - `Audio/TourSound.cpp::EvPowertrainSample`（L735）：将 `LowPresence` 升级为 `FMath::Max(Unit(SpeedKph / 6.f), Unit(MotorRpm / 3500.f) * 0.75f) * (1.f - 0.55f * SmoothStep(0.45f, 0.95f, MotorNorm))`（`SpeedKph >= 6` 或 `MotorRpm == 0` 时与原式完全等价，确保现有音频基准零漂移，而静止踩油门时 800V 逆变器与电驱转子预充声浪立体可闻）。

---

## 4. 并行调度计划（Phase 1.5 共享骨架 + Phase 2 四团队零冲突并行）

### 4.1 强烈建议先落地 Phase 1.5 微型共享骨架（`infra` 独占，~160 LOC）

- **结论**：**需要**先由 `infra` 合并一个轻量级 **Phase 1.5 共享骨架提交**（约 `160 LOC`）至 `main`，再同时并发拉起 4 个团队！
- **理由**：`TourStartSequence.h`、`TourMode.h/.cpp`、`Mode/TourModeDrive.cpp` 及 `TourContact::FControls::bStartHold` 是 4 个团队的共同依赖枢纽。若不先落地 Phase 1.5，4 个团队将同时修改 `TourMode.h/.cpp` 与 `Mode/TourModeDrive.cpp` 造成四向合并冲突；先落地 Phase 1.5（约 15 分钟，`Check.cmd` 全绿验证）后，Phase 2 四个团队的改动文件 **100% 互斥零交集**！

| 阶段 | 负责团队 | 工作包与交付物 | 依赖关系 | 迭代验证门禁 |
|---|---|---|---|---|
| **Phase 1.5** | `infra` | 新增 `TourStartSequence.h`；接入 `TourMode.h/.cpp`、`Mode/TourModeDrive.cpp` CLI 自动跳过/状态推进/`bRunning` 门控；向 `TourContact::FControls` 追加 `bStartHold = false`；在 `Mode/TourModeAudio.cpp` 留 `OnStartSequenceEvent` 空桩；在 `TourRacingDriver.h/.cpp` 留 `ComputeGridLaunchRevPedal` 默认桩；补齐 `UnrealTour.Drive.StandingStartStateMachine` 单元测试 | Phase 1 RFC 批准 | `CheckFast.cmd -FullAuto` + `Check.cmd`（验证现有 104 项测试与 Smoke/Probe/Lap/AI 零回归） |
| **Phase 2A** | `physics` | 实现 `UltraDrive.h/.cpp`（GT3 离合分离自由轰 V10 + SU7 虚拟预充）与 `TourContact.h/.cpp`（路面切平面静摩擦零蠕滑驻车 + `FForceLedger` 闭合）；新增 `UnrealTour.Drive.StandingStartPhysics` 单测（覆盖平地 Silverstone & `+0.72%` 坡道 Spa、GT3 & SU7 满油 10 s 位移 `< 1 mm`、RPM 响应、释放起步及 `ForceGraphReport` 闭合） | Phase 1.5 | `CheckFast.cmd -Domain=Physics -WithSmoke -WithGT3Lap -WithSU7` |
| **Phase 2B** | `ai` | 实现 `TourRacingDriver.cpp` `ComputeGridLaunchRevPedal` 性格化暖机轰油；改造 `Mode/TourModeRace.cpp` Participant 同步锁定、`St.RaceElapsedS = GetRaceElapsedSeconds()`、Race/Spectate 全车 `ReturnToGrid()`；在 `TourMultiCarAITests.cpp` 新增 `UnrealTour.Drive.StandingStartMultiCarAI` 单测 | Phase 1.5 | `CheckFast.cmd -Domain=AI` + Silverstone/Spa 2/4/8 车 `-TourForceStartCountdown` 启动验证 |
| **Phase 2C** | `ui` | 实现 `TourDisplay.h` `ComputeStartLightsRect`、`HUD/TourDisplayStartLights.cpp`（GT7 五红灯灯架 + 倒计时 + GO 瞬闪淡出）、`HUD/TourDisplayBroadcast.cpp` 挂载；新增 `UnrealTour.Display.StartLightsLayout` 单测（验证 720p/1080p/16:10/4K 零重叠与全阶段可见性） | Phase 1.5 | `CheckFast.cmd -Filter=UnrealTour.Display.` + 实机 `-TourForceStartCountdown -TourHudShot=` 截图验收 |
| **Phase 2D** | `audio` | 实现 `Audio/TourSound.h/.cpp`（`FStartToneEvent` + 程序化 660/1320 Hz 合成器 + SU7 静止预充声浪）、`Audio/TourAudioComponent.h/.cpp`、`Mode/TourModeAudio.cpp` `OnStartSequenceEvent`；在 `Audio/TourSoundTests.cpp` 新增 `UnrealTour.Audio.StartLightsAndIdleRev` 单测 | Phase 1.5 | `CheckFast.cmd -Domain=Audio` |
| **Phase 3** | `infra` | 合并 2A+2B+2C+2D 四个分支，执行 S1–S7 全量端到端与视觉/音频/物理/多车验收门禁，出具验收报告 | 2A–2D 全部合入 | 完整 `Check.cmd`（Silverstone & Spa）+ S1–S7 全门禁 |

---

## 5. Phase 3 独立端到端验收门禁（S1–S7 定量标准）

所有门禁必须由 `infra` 在集成后独立执行，**严禁放宽任何既有或新增阈值**：

| 编号 | 验收维度 | 定量通过标准 | 验证手段 / 自动化测试 |
|---|---|---|---|
| **S1** | **精确 10.0 s 五红灯时间轴与状态机** | `Staging` `[0, 5.0) s` (`Lit=0`) → 红灯 1~5 精确于 `5.0 / 6.0 / 7.0 / 8.0 / 9.0 s` 逐秒点亮 → `AllRedHold` `[9.0, 10.0) s` (`Lit=5`) → `T = 10.000 s` 触发 `LightsOutGo` 并解除 `bStartHoldActive` → `GoBanner` `[10.0, 11.5) s` 平滑淡出至 `Active`；`F1` 打开期间严格冻结倒计时；按 `R` 重置完整重跑 10.0 s。 | `UnrealTour.Drive.StandingStartStateMachine`（覆盖 30/60/120/240 Hz 步长与暂停/重置边界） |
| **S2** | **平地 & 坡道满油 10.0 s 绝对静止零蠕滑** | 玩家全程保持 `100%` 油门（`Pedal = 1.0, Brake = 0.0`）持续 `10.0 s`：<br/>• Silverstone（`0.00%` 坡）与 Spa（`+0.72%` 坡）**GT3 与 SU7 Ultra 四组合** 3D 质心最大位移 **`< 1.0 mm`**（设计目标 `< 0.1 mm`）；<br/>• 车速始终 `< 0.05 km/h`、`Contacts == 4`（`LostContactFrames == 0`）、轮子不打滑、轮胎零磨损、`Lap.Elapsed == 0.000 s`、`Lap.bValid == true`；<br/>• `FForceLedger::Validate()` 全子步通过。 | `UnrealTour.Drive.StandingStartPhysics` + 实机 `-TourForceStartCountdown` 10 s 遥测日志验证 |
| **S3** | **原地轰转速与 `T = 10.0 s` 无缝起步** | • **GT3**：`0%` 油门稳定怠速 `1450 ± 50 RPM`；`100%` 油门在 `< 1.2 s` 内拉升至 `>= 8400 RPM` 并触发限转器（`bLimiterActive == true`）；松油自然回落；`T = 10.0 s` 释放后 `0.5 s` 内无 `NaN`/发散且顺利加速（`Speed > 60 km/h @ T+2.5 s`）。<br/>• **SU7 Ultra**：`100%` 油门表显转速流畅攀升至 `>= 6500 RPM`、`Powertrain.Rpm[0] >= 11000 RPM`、电池 `Soc` 无异常掉电；释放后全电驱瞬间弹射起步。 | `UnrealTour.Drive.StandingStartPhysics` |
| **S4** | **五红灯 HUD 视觉与零重叠（1080p & 4K）** | • `ComputeStartLightsRect` 在 720p / 1080p / 16:10 / 4K 下与全部 11 个 Stage 2 HUD 区域（含 Detailed PerfOverlay、8 车榜、LAP INVALID 横幅）**交集面积 `== 0`**；<br/>• 实机截取 `-TourForceStartCountdown` 关键帧（`T = 2.5 s` Staging、`T = 7.3 s` 3/5 红灯、`T = 9.4 s` 5/5 红灯全亮、`T = 10.3 s` GO! 瞬闪、`T = 12.0 s` 隐藏），肉眼核验 5 盏红灯清晰饱满、文字无裁切、无重叠。 | `UnrealTour.Display.StartLightsLayout` + 实机 `-TourHudShot=` 5 帧视觉验收 |
| **S5** | **FIA 提示音与原地轰油声浪** | • 精确验证 `RedLightBeep`（`660 Hz` 主峰、RMS `> 0.03`、`148 ms` 干净衰减、零爆音）与 `LightsOutGo`（`1320 Hz` 主峰高八度清晰可辨、`433 ms`）；<br/>• 验证 `SpeedKph == 0` 时 GT3 满油 RMS 显著高于怠速（`>= 2.2×`），SU7 满油预充 RMS 显著高于静止待机（`>= 2.0×`）；<br/>• 全部采样有限无 `NaN`、无溢出削波（`|sample| <= 1.0`）。 | `UnrealTour.Audio.StartLightsAndIdleRev` |
| **S6** | **多车同步发车与 0 碰撞起步（Silverstone & Spa）** | • Race（Player + 7 AI）与 Spectate（2 / 4 / 8 车 AI）模式下，所有车辆在 `T < 10.0 s` 原地按性格轰油且位移 `< 1 mm`、`StalledSeconds == 0`、`bRecovering == false`；<br/>• `T = 10.0 s` 全车同帧同步发车，前 30 s（含发车直线 + T1 Abbey / La Source 进弯）**`CarContacts == 0`、`Collisions == 0`、`LostContactFrames == 0`**。 | `UnrealTour.Drive.StandingStartMultiCarAI` + Silverstone & Spa `-TourForceStartCountdown` 8 车 Spectate 验证 |
| **S7** | **既有全量回归基线 100% 零退化** | • 完整运行未修改的 `Check.cmd`（Silverstone 与 `-Track=Spa`）：现有全部 `104+`（新增后 `108+`）项 Automation Tests 100% PASS，Smoke / Probe / LapTest / 2-lap AutoDrive 全部 PASS；<br/>• `ForceGraphReport` 维持 **10/10**；<br/>• `AI2Diag` 圈速与多车 0 碰撞门禁与 `481c4de` 基线持平无回退。 | `Check.cmd` + `Check.cmd -Track=Spa` + `ForceGraphReport` |
