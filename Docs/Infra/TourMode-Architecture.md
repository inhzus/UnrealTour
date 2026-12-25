# `TourMode` 分域解耦架构说明（开发者速查图）

- **主导部门**：`infra`
- **重构基线**：canonical `main` (`dab503c`)
- **重构性质**：**100% 纯结构性解耦（零行为变化）**——物理、AI、相机、光照/EV、音频、UI/Slate 布局、Settings 键值与全部 CLI 自动化测试标志均保持完全一致。

---

## 1. 重构前后行数对比（BEFORE → AFTER）

原 `Source/UnrealTour/TourMode.cpp` 单文件高达 **3,265 行**，承载了主菜单、Settings、多车竞速、主车输入/物理/FFB 桥接、相机与 LookDev、3D 对手音频遥测、性能浮层生命周期、截图自动化及单元测试，导致多部门高频冲突。拆分后，**`TourMode.cpp` 缩减至 491 行（减少 85.0%）**，各领域按职责独立落盘：

| 文件路径 | 重构前 (`dab503c`) | 重构后 | 职责摘要 |
|---|---:|---:|---|
| `Source/UnrealTour/TourMode.h` | 270 行 | **311 行** | 精简协调者头文件：保留 `ATourMode` / `ATourDriver` 全部既有公开接口与 UHT 反射，按领域分组声明内部入口 |
| `Source/UnrealTour/TourMode.cpp` | **3,265 行** | **491 行** | 生命周期顶层协调者：`ATourMode`、`ATourDriver` 构造/`BeginPlay`/`InitDrive`/`EndPlay`/`ReturnToGrid`/`ExitAutoDrive`/`GetPerfOverlayStats`/顶层 `Tick` 调度 |
| `Source/UnrealTour/Mode/TourModeInternal.h` | — | **42 行** | 仅限 `Mode/*.cpp` 内部共享的纯常量与查表辅助函数（`namespace TourModeInternal`，UE Unity Build 安全） |
| `Source/UnrealTour/Mode/TourModeSettings.cpp` | — | **354 行** | `F1` Settings 开关与输入、INI/CLI 加载、物理/显示/音量/DLSS 超分与 `PerfOverlay` 运行时同步、多车广播与 `RebuildSharedBrakePlan` |
| `Source/UnrealTour/Mode/TourModeMenu.cpp` | — | **439 行** | 主菜单状态机与页签切换、`EnterMenu`/`StartDriveFromMenu`（含菜单态暂停 `PerfOverlay`）、展厅/赛道预览联动、菜单截图与帧时基准 |
| `Source/UnrealTour/Mode/TourModeRace.cpp` | — | **457 行** | 多车发车网格生成与销毁、`InitParticipantCar`、`TickParticipantCar`、实时排名/缠斗更新与 Spectator 视角焦点切换 |
| `Source/UnrealTour/Mode/TourModeDrive.cpp` | — | **788 行** | 驾驶态按键（含 `F3` 性能浮层循环）与手柄输入路由、转向/刹车辅助/FFB 扭矩与 ABS/TC 脉冲桥接、`ContactSim`/轮姿更新、FIA 四轮赛道边界、仪表遥测与 Smoke/Probe/Lap/AI 门禁 |
| `Source/UnrealTour/Mode/TourModeCamera.cpp` | — | **173 行** | `CalcCamera`、主菜单/展厅/赛道俯视相机、追尾/车头/自由环视与防穿围栏（`ClearFence`）、车辆检视与拍照机位 |
| `Source/UnrealTour/Mode/TourModeAudio.cpp` | — | **197 行** | `UTourAudioComponent` 生命周期、单车 `TourSound::FFrame` 构建、监听者位姿/速度、碰撞冲击音效触发（`TriggerImpactAudio`）与 4 路 3D 空间对手混合音频发布 |
| `Source/UnrealTour/Mode/TourModeCapture.cpp` | — | **271 行** | `-TourSettingsShot`、`GroundCheck`、`-TourKerbGrass`、`-TourSilverstone` 与 `-TourPhoto` 多机位抓拍自动化 |
| `Source/UnrealTour/TourDriveTests.cpp` | — | **158 行** | 从原 `TourMode.cpp` 迁出的核心驾驶单测：`UnrealTour.Drive.GripAndTiming` 与 `UnrealTour.Drive.TrackLimits` |
| *(既有独立单元)* `TourPowerLog.cpp` / `TourRecording.cpp` | 274 / 382 行 | 不变 | 直线/赛道 CSV 功耗遥测日志、碰撞回调 `NotifyHit`（触发 `TriggerImpactAudio`）与手动/AI 录制 |

---

## 2. 模块依赖与执行流

```mermaid
flowchart TD
    TM["TourMode.cpp<br/>(BeginPlay / InitDrive / Tick 顶层调度)"]
    TM --> MENU["Mode/TourModeMenu.cpp<br/>(主菜单与展厅流程)"]
    TM --> SET["Mode/TourModeSettings.cpp<br/>(F1 Settings / 物理与超分同步)"]
    TM --> CAP["Mode/TourModeCapture.cpp<br/>(LookDev / Track 抓拍自动化)"]
    TM --> RACE["Mode/TourModeRace.cpp<br/>(多车会话 / AI 车 Tick / 观战切换)"]
    TM --> DRV["Mode/TourModeDrive.cpp<br/>(主车输入 / 物理 ContactSim / FFB / 门禁)"]
    DRV --> CAM["Mode/TourModeCamera.cpp<br/>(追尾 / 环视 / 检视相机)"]
    DRV --> AUD["Mode/TourModeAudio.cpp<br/>(音频帧构建与焦点发布)"]
    RACE --> DRV
    RACE --> AUD
    MENU --> CAM
    INT["Mode/TourModeInternal.h<br/>(内部纯常量/工具)"] -.-> TM & SET & MENU & RACE & DRV
```

- **无循环依赖**：所有 `Mode/*.cpp` 仅单向 `#include "TourMode.h"`（及按需 `#include "Mode/TourModeInternal.h"`），外部模块仍只需 `#include "TourMode.h"`，公开签名 100% 兼容。
- **UE Unity Build 安全**：所有文件私有辅助函数均位于唯一命名空间（`TourModeInternal`、`TourModeCameraInternal`、`TourModeDriveInternal`），禁止在 `Mode/*.cpp` 顶层使用易撞名的匿名 `namespace` 函数或文件级 `using namespace`。

---

## 3. 各部门日常修改文件地图（8 团队分工）

后续任何需求请严格按以下边界定位文件，避免多人反复争抢同一源码文件：

| 团队 | 优先编辑文件 | 典型改动场景 |
|---|---|---|
| **`physics`** | `Mode/TourModeDrive.cpp`<br/>`Mode/TourModeSettings.cpp` | Step 11B 方向盘 FFB/震动触觉挂钩、手动/踏板/拨片输入接入 `ContactSim`、物理参数与多车同步 |
| **`ai`** | `Mode/TourModeRace.cpp`<br/>`Mode/TourModeDrive.cpp`（仅 AI 控制段） | AI 2.0 发车编队与 `AeroDraft`/预换挡接线、`UpdateRaceSession`、`TickParticipantCar`、移除 7 Hz 二次转向滤波、Spectator 切换与多车验收日志 |
| **`ui`** | `Mode/TourModeMenu.cpp`<br/>`Mode/TourModeSettings.cpp`（UI 输入段） | 主菜单页签/快捷键/Showroom 切换、`F1` Settings 输入与状态反馈（HUD/Slate 绘制仍在 `TourDisplay.cpp` / `Menu/TourSlate.cpp`） |
| **`visuals`** | `Mode/TourModeCamera.cpp`<br/>`Mode/TourModeCapture.cpp` | 追尾/车头/展厅相机参数、`FTourLookDev` 后处理切换、LookDev 参考抓拍机位 |
| **`audio`** | `Mode/TourModeAudio.cpp` | `UTourAudioComponent` 初始化、`BuildCarSoundFrame`、多车 3D 对手声源实时喂入 |
| **`performance`** | `Mode/TourModeSettings.cpp`<br/>`TourMode.cpp`（轻量级 Tick 挂钩） | DLSS/TSR/Reflex/FG 运行时应用、Item 103 性能浮层采集器 `FTourPerfOverlayCollector` 生命周期与 `F3` 快捷键 |
| **`track`** | `Mode/TourModeCapture.cpp`<br/>`TourDriveTests.cpp` | `-TourKerbGrass` / `-TourSilverstone` 赛道验收抓拍、FIA 四轮赛道边界单测 |
| **`infra`** | `TourMode.h`、`TourMode.cpp`<br/>`Mode/TourModeInternal.h` | 跨团队公共接口扩展、顶层会话生命周期治理、架构防腐与统一验收 |

---

## 4. 维护守则

1. **禁止回流臃肿**：不要向 `TourMode.cpp` 堆砌具体业务实现；新功能优先放入对应 `Mode/TourMode*.cpp` 或独立的纯 C++ 领域模块。
2. **保持 `TourMode.h` 稳定**：新增跨文件协作函数尽量设为 `private` 并在对应域分组注释下声明；避免在 `TourMode.h` 中引入重型引擎或模块实现头（优先前向声明）。
3. **Unity Build 自检**：任何在 `Mode/*.cpp` 新增的本地工具函数必须放进对应具名内部命名空间（如 `TourModeAudioInternal`），并完整通过 `Build.cmd` 与 `Check.cmd`。
