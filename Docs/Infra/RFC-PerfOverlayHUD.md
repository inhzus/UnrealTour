# RFC-103：游戏内左上角实时性能浮层 HUD（In-Game Top-Left Performance Overlay HUD）

- **状态**：Phase 1 设计评审稿（待 `performance` / `ui` 团队确认可行性）
- **责任部门**：`infra`（架构设计、接口契约与 Phase 3 端到端验收）
- **协同实施**：`performance`（Phase 2A 后端遥测采集与配置持久化）→ `ui`（Phase 2B 左上角小字 HUD 渲染与 Settings 开关）
- **基准代码**：canonical `main` (`cd45357`，含 `25c2aed` DLSS 4.5/TSR、`778905c` 多车 Spectator `TourRaceSession`、`b592566` HUD 三角形合批）
- **需求原文**：「我们现在需要在进入游戏之后，左上角小字显示帧数、GPU 利用率等数据，能够实时刻画游戏的性能表现。」

---

## 1. 现状审计与关键技术结论

在对 `cd45357` 及 UE 5.9 引擎源码进行核查后，以下事实直接约束本设计：

1. **现有 HUD 架构与 UI Stage 2 演进**：
   - 当前游戏内 HUD 位于 `Source/UnrealTour/TourDisplay.cpp` (`ATourDisplay::DrawHUD()`)，采用 `1600×900` 虚拟坐标系（`S = min(Canvas->SizeX / 1600.f, Canvas->SizeY / 900.f)`，`W = Canvas->SizeX / S >= 1600`，`H = Canvas->SizeY / S >= 900`，`Mid = W * 0.5f >= 800`），背景通过单个合批 `FOverlay` (`FCanvasTriangleItem`) 绘制，数字采用 `FSlateFontInfo`（`bForceMonospaced = true`）。
   - `Docs/UIRebuild2020/UI-2020-Rebuild-Plan.md` 尚未合入 `cd45357`。为兼容后续 UI Stage 2 向 Slate + `SBackgroundBlur` 演进，**后端采集器与数据结构 `TourPerf::FTourPerfOverlayStats` 必须与 `AHUD`/`UCanvas` 完全解耦**，未来迁移至 `STourPerfOverlay` 时后端零改动。
2. **左上角现有占位分析（决定零重叠方案）**：
   - 左上角已有 Race Tower：`X=[26, 224]`（Solo，`TowerW=198`）或 `X=[26, 262]`（多车/观战，`TowerW=236`），`Y=[22, 98]`。
   - 多车/观战积分榜（最多 `TourMenu::MaxGridCars = 8` 辆车）位于 `X=[26, 262]`、`Y=[102, 304]`，并注册 `SpectateCar0..7` 点击热区；其下 `EXIT AI` / `EXIT SPECTATE` 按钮位于 `Y=[NextTowerY, NextTowerY+34]`（8 车时底部达 `Y=348`，注册 `ExitAutoDrive` 热区）。
   - 顶部中央圈速条位于 `X=[Mid-158, Mid+158]`（16:9 与 16:10 下恒为 `X=[642, 958]`，`Y=[22, 98]`），下方 `S1/Delta` / `LAP INVALID` / `WRONG WAY` 横幅位于 `X=[Mid-72, Mid+72]`（`[728, 872]`）、`Y=[98, 121]`。
   - **关键几何结论**：Race Tower 右侧（`X=262`）与中央圈速条左侧（`X=642`）之间恒定存在 **`380` 虚拟单位**的顶部净空（1080p 下 `456 px`，4K 下 `912 px`）。将性能浮层停靠在 **`X = 26 + TowerW + 10, Y = 22`**（与 Race Tower 顶部齐平），可保证在 8 车 Spectator 模式下既不向下漂移到屏幕中部，也与积分榜、按钮热区、`LAP INVALID` 永不重叠。
3. **UE 5.9 Windows GPU 利用率与帧耗时核查（避坑点）**：
   - UE 5.9 `RenderTimer.h` (`RenderCore` 模块，已在 `UnrealTour.Build.cs` 中依赖) 的 `GGameThreadTime`、`GRenderThreadTime`、`GRHIThreadTime` 由引擎在 `FViewport::Draw` 每帧无条件更新（不依赖开启 `STAT UNIT`）；`DynamicRHI.h` (`RHI`) 的 `RHIGetGPUFrameCycles(0)` 可直接获取 GPU 帧耗时。
   - **重要避坑**：经查 UE 5.9 `Runtime/D3D12RHI` 源码，Windows D3D12 RHI **未实现** `GRHISupportsGPUUsage`（`FStatUnitData::GPUUsageFraction` 恒为 `0`），因此 **不可**依赖 `FStatUnitData` 获取 GPU 利用率。
   - **多 GPU 避坑**：当前开发机为 AMD Ryzen 7 9700X（含核显）+ NVIDIA RTX 5070 Ti（独显），本机 `C:\Windows\System32\nvml.dll` 已验证存在且导出 `nvmlInit_v2` / `nvmlDeviceGetCount_v2` / `nvmlDeviceGetHandleByIndex_v2` / `nvmlDeviceGetPciInfo_v3` / `nvmlDeviceGetUtilizationRates`（注意：**未导出** `nvmlDeviceGetLuid`）。必须通过 `ID3D12Device::GetAdapterLuid()` 绑定游戏实际使用的 DXGI Adapter，再按 `VendorId/DeviceId` 匹配 NVML 或按 `LUID` 匹配 PDH，严禁硬编码读取 0 号 GPU。
4. **Upscaler 运行时状态缺口**：
   - `FTourLookDev::ApplyUpscaling()`（`Rendering/TourLookDev.cpp`）目前在完成 DLSS/RR/Reflex/FG 实际回退判定后仅输出 `UE_LOG`，未持久化实际生效状态。需补齐只读查询接口，确保浮层显示的是**真实生效模式**（例如 offscreen/无插件回退 TSR 时的实际状态），而非仅读取 INI 配置。

---

## 2. 总体架构与数据流

```
[Game Thread / 每帧 O(1), 零堆分配]
  FApp::GetCurrentTime() - LastTime ──► FrameRing[180] (inline)
  GGameThreadTime / GRenderThreadTime / GRHIThreadTime (RenderTimer.h)
  RHIGetGPUFrameCycles(0) (DynamicRHI.h)
  FTourLookDev::GetActiveUpscalingState()
                 │
                 ▼ (3 Hz / 333ms 节流发布 + TryLock 读取后台快照)
        FTourPerfOverlayStats (纯 POD / 定长 TCHAR[48], 只读)
                 ▲
                 │ (2 Hz / 500ms 独立低优先级 FRunnable 线程，永不阻塞 GT)
[Win64 Hardware Telemetry Worker]
  1) DXGI IDXGIAdapter3::QueryVideoMemoryInfo (按 D3D12 AdapterLuid 匹配) ─► VRAM Used / Budget
  2) NVIDIA (VendorId==0x10DE): 动态加载 nvml.dll ─► GPU Util %
  3) 非 NVIDIA / NVML 不可用: 动态加载 pdh.dll (按 LUID 过滤 engtype_3D) ─► GPU Util %
  4) NullRHI / Headless / 失败: 静默回退 N/A (-1.0f)
                 │
                 ▼ (ATourDriver::GetPerfOverlayStats())
[UI Presentation — ATourDisplay::DrawPerfOverlay() / 未来 Slate STourPerfOverlay]
  左上角小字浮层 (Compact / Detailed / Off) + F1 Settings 开关 + F3 快捷循环
```

---

## 3. `performance` 团队交付规范（Phase 2A：后端遥测采集与配置契约）

### 3.1 文件所有权边界（零冲突划分）

- **新增文件（`performance` 独占）**：
  - `Source/UnrealTour/Rendering/TourPerfOverlay.h`
  - `Source/UnrealTour/Rendering/TourPerfOverlay.cpp`
  - `Source/UnrealTour/Rendering/TourPerfOverlayTests.cpp`（自动化测试 `UnrealTour.PerfOverlay.Collector`）
- **最小改动现有文件（`performance` 负责）**：
  - `Source/UnrealTour/Rendering/TourLookDev.h` / `.cpp`：缓存并暴露 `FTourUpscalingState`
  - `Source/UnrealTour/TourSettings.h` / `.cpp` / `TourSettingsTests.cpp`：新增 `EPerfOverlayMode`、Settings 项、INI 持久化与 CLI 覆盖
  - `Source/UnrealTour/TourMode.h` / `.cpp`：在主控 `ATourDriver`（仅 `!bParticipantCar`）上持有 `TUniquePtr<TourPerf::FTourPerfOverlayCollector>`，接入 `Tick` / `ApplyRuntimeSettings` / `EndPlay`、`F3` 快捷键与 `GetPerfOverlayStats()` 只读访问器
  - `Source/UnrealTour/UnrealTour.Build.cs`：若使用静态导入 DXGI，仅在 `Target.Platform == UnrealTargetPlatform.Win64` 添加 `PublicSystemLibraries.Add("dxgi.lib")`（`nvml.dll` 与 `pdh.dll` 强制运行期动态加载，**禁止**任何编译/链接期 SDK 依赖）

### 3.2 精确 C++ 数据接口契约

#### (1) `Source/UnrealTour/Rendering/TourLookDev.h` 补充
```cpp
namespace TourLookDev
{
    struct FTourUpscalingState
    {
        TourSettings::EUpscaler ResolvedMode = TourSettings::EUpscaler::Native;
        bool bActiveDlss = false;
        bool bRayReconstruction = false;
        bool bReflex = false;
        int32 FrameGenMultiplier = 0; // 0 (off), 2, 3, or 4
        float ScreenPercentage = 100.0f;
    };
}
// FTourLookDev 新增静态只读接口：
static TourLookDev::FTourUpscalingState GetActiveUpscalingState();
```
在 `FTourLookDev::ApplyUpscaling()` 末尾写入上述实际生效值（包括回退到 TSR 或在 offscreen/fixed-step 下关闭 Reflex/FG 后的真实值）。

#### (2) `Source/UnrealTour/Rendering/TourPerfOverlay.h` 契约
```cpp
#pragma once

#include "CoreMinimal.h"
#include "Rendering/TourLookDev.h"

namespace TourPerf
{
    enum class EGpuUtilSource : uint8
    {
        None = 0, // Headless / NullRHI / 不可用 -> UI 显示 N/A
        Nvml = 1, // NVIDIA nvml.dll（按 DXGI Adapter VendorId/DeviceId 匹配）
        Pdh  = 2  // Windows PDH GPU Engine 3D（按 DXGI Adapter LUID 匹配）
    };

    // 纯 POD / 固定栈缓冲快照：每帧零堆分配。
    // 作为 performance -> ui (ATourDisplay / 未来 Slate STourPerfOverlay) 的唯一只读接口。
    struct FTourPerfOverlayStats
    {
        // 帧率与耗时（ms），按 ~3 Hz (333 ms) 节流刷新以保证数字清晰可读
        float FpsSmoothed = 0.0f;       // 窗口均值渲染 FPS（1000 / FrameTimeMs）
        float FpsOnePercentLow = 0.0f;  // 1% Low FPS（最近 180 帧 p99 帧耗时的倒数，与 PerformanceReport/DLSS4 口径一致）
        float FrameTimeMs = 0.0f;       // 实际帧墙钟耗时 (ms)
        float GameThreadMs = 0.0f;      // GGameThreadTime (ms)
        float RenderThreadMs = 0.0f;    // GRenderThreadTime (ms)
        float RhiThreadMs = 0.0f;       // GRHIThreadTime (ms)
        float GpuTimeMs = 0.0f;         // RHIGetGPUFrameCycles(0) (ms)

        // Windows 硬件遥测（由后台线程以 2 Hz 异步采样；< 0 表示不可用，UI 渲染 "N/A"）
        float GpuUtilPercent = -1.0f;   // 0.0 .. 100.0
        float VramUsedMb = -1.0f;       // DXGI CurrentUsage (MiB)
        float VramBudgetMb = -1.0f;     // DXGI Budget (MiB)
        EGpuUtilSource GpuUtilSource = EGpuUtilSource::None;

        // Upscaler / Reflex / RR / FG 状态
        int32 FrameGenMultiplier = 0;   // 0, 2, 3, 4
        float OutputFpsEstimate = 0.0f; // FG 启用时的输出帧率估计（未启用为 0）
        float ScreenPercentage = 100.0f;
        TCHAR ModeTag[48] = TEXT("TSR 100%"); // 如 "DLSS Q · RR · FG 2x" / "TSR Q 75%" / "TSR 100%"

        bool bHasValidTiming = false;   // 至少采集 >= 4 帧后置 true
        bool bGpuUtilValid = false;
        bool bVramValid = false;
        uint32 SampleCount = 0;         // 环形缓冲内有效样本数（0..180）
        double LastPublishWallSec = 0.0;
    };

    // 单帧输入结构（便于纯单元测试注入确定性合成序列，不依赖真实 RHI）
    struct FFrameSampleInput
    {
        double WallTimeSec = 0.0;
        float FrameTimeMs = 0.0f;
        float GameThreadMs = 0.0f;
        float RenderThreadMs = 0.0f;
        float RhiThreadMs = 0.0f;
        float GpuTimeMs = 0.0f;
    };

    // 格式化 ModeTag 到固定缓冲区（零堆分配），便于单测覆盖全部组合
    void FormatUpscalingTag(const TourLookDev::FTourUpscalingState& State, TCHAR* OutBuf, int32 BufChars);

    class UNREALTOUR_API FTourPerfOverlayCollector
    {
    public:
        explicit FTourPerfOverlayCollector(bool bEnableHardwareWorker = true);
        ~FTourPerfOverlayCollector();

        FTourPerfOverlayCollector(const FTourPerfOverlayCollector&) = delete;
        FTourPerfOverlayCollector& operator=(const FTourPerfOverlayCollector&) = delete;

        // 启用/暂停后台 GPU 轮询线程：PerfOverlay == Off 时零后台开销
        void SetEnabled(bool bInEnabled);
        bool IsEnabled() const { return bEnabled; }

        // 游戏线程每帧调用（严格 O(1)，零堆分配，不阻塞）
        void RecordFrameFromEngine(float FallbackDeltaSeconds);
        // 确定性注入接口（供单元测试使用）
        void RecordSample(const FFrameSampleInput& Sample, const TourLookDev::FTourUpscalingState& Upscaling);
        void Reset();

        const FTourPerfOverlayStats& GetStats() const { return Published; }

    private:
        static constexpr int32 RingCapacity = 180;      // 固定内联环形缓冲
        static constexpr double PublishIntervalSec = 0.333; // ~3 Hz 刷新
        // 成员：float FrameRing[RingCapacity]、环形索引、窗口累加器、FTourPerfOverlayStats Published、
        //       TUniquePtr<FHardwareSamplerWorker> Worker（Win64 非 NullRHI 时创建）
        bool bEnabled = false;
        FTourPerfOverlayStats Published;
    };
}
```

### 3.3 核心实现约束（必须严格遵守）

1. **零每帧堆分配**：
   - `FrameRing[180]` 为内联数组；计算 1% Low（p99 帧耗时）时在发布周期内（每 333 ms 一次）复制到栈上 `float Scratch[RingCapacity]` 并调用 `std::nth_element`（`idx = FMath::Clamp(FMath::FloorToInt(0.99f * (N - 1)), 0, N - 1)`，`FpsOnePercentLow = 1000.0f / FMath::Max(Scratch[idx], 0.1f)`），时间复杂度 `O(N)`（`< 1 μs`），零 `TArray` 扩容或 `FString` 临时分配。
   - `ModeTag[48]` 仅在 `Publish` 时通过 `FCString::Snprintf` 原地写入；格式规范：
     - `Native` → `TSR 100%`（若 `r.ScreenPercentage` 被外部修改则显示实际百分比整数，如 `TSR 85%`）
     - `TsrQuality` → `TSR Q 75%`；`TsrBalanced` → `TSR B 67%`
     - `DlssQuality`（生效）→ `DLSS Q`；`DlssBalanced`（生效）→ `DLSS B`（未生效回退则按 TSR 显示）
     - 后缀按需以 ` · ` 拼接：`RR`、`RFLX`、`FG 2x/3x/4x`（示例：`DLSS Q · RR · FG 2x`、`DLSS Q · RFLX`）。
   - 异常帧耗时过滤：`FrameTimeMs` 钳位至 `[0.1f, 2000.0f]`，过滤 `NaN`/`Inf` 及切屏/断点导致的瞬时毛刺。
   - FG 输出帧率：若 `TOUR_WITH_NVIDIA && State.FrameGenMultiplier >= 2`，在 `Publish` 时（3 Hz）可调用 `UStreamlineLibraryDLSSG::GetDLSSGFrameTiming(Hz, Presented)`（失败或为 0 时回退 `FpsSmoothed * State.FrameGenMultiplier`），写入 `OutputFpsEstimate`，保留 `FpsSmoothed` 为真实渲染帧率。
2. **后台硬件采样线程（Win64 专用，绝对零 Game Thread 卡顿）**：
   - **触发条件**：仅当 `PLATFORM_WINDOWS && !GUsingNullRHI && !GIsAutomationTesting && bEnableHardwareWorker && bEnabled` 时启动 `FRunnable` 线程（线程优先级 `TPri_BelowNormal`）；Headless/CI (`-nullrhi`) 与单元测试环境完全不加载任何 GPU/PDH DLL。
   - **Adapter LUID 绑定**：在启动线程前于 Game Thread 检查 `GDynamicRHI && RHIGetInterfaceType() == ERHIInterfaceType::D3D12`，通过 `static_cast<ID3D12Device*>(GDynamicRHI->RHIGetNativeDevice())->GetAdapterLuid()` 获取值类型 `LUID` 传入线程（不跨线程持有 `ID3D12Device*`）。
   - **VRAM 采集（所有 DX12 显卡通用）**：线程内 `CreateDXGIFactory1` → `IDXGIFactory4::EnumAdapterByLuid(AdapterLuid, IID_PPV_ARGS(&Adapter3))`（降级 `EnumAdapters1` 逐个比对 `Desc.AdapterLuid`），每 `500 ms` 调用 `Adapter3->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &MemInfo)` 读取 `CurrentUsage` 与 `Budget`（转换为 MiB）。
   - **GPU 利用率采集优先级链（每 `500 ms`）**：
     1. **NVML（NVIDIA 独显优先）**：仅当 `DXGI_ADAPTER_DESC1::VendorId == 0x10DE` 时，动态 `FPlatformProcess::GetDllHandle(TEXT("nvml.dll"))`，解析 `nvmlInit_v2`、`nvmlShutdown`、`nvmlDeviceGetCount_v2`、`nvmlDeviceGetHandleByIndex_v2`、`nvmlDeviceGetPciInfo_v3`、`nvmlDeviceGetUtilizationRates`。遍历设备以 `(pciDeviceId >> 16) == Desc.DeviceId` 匹配对应独显（单卡回退 index 0），读取 `util.gpu` (`0..100`)。
     2. **PDH（AMD / Intel / 非 NVIDIA / NVML 失败回退）**：动态 `FPlatformProcess::GetDllHandle(TEXT("pdh.dll"))`，解析 `PdhOpenQueryW`、`PdhAddEnglishCounterW`、`PdhCollectQueryData`、`PdhGetFormattedCounterArrayW`、`PdhCloseQuery`。构造带 LUID 过滤的计数器路径 `\GPU Engine(*luid_0x%08X_0x%08X*engtype_3D)\Utilization Percentage`（注意 Windows 性能计数器需首轮预热采样，自第 2 轮起汇总所有匹配实例并钳位 `[0, 100]`）。
     3. **优雅降级**：任一阶段失败均静默回退 `bGpuUtilValid = false, GpuUtilPercent = -1.0f, GpuUtilSource = None`，最多输出 1 条 `LogTemp` Display 日志，严禁每帧刷日志或触发 `check()` 崩溃。
   - **无阻塞数据交换与快速退出**：后台线程写入 `FHardwareSnapshot` 使用小型 `FCriticalSection`，Game Thread 侧仅调用 **`TryLock()`**（拿不到锁则直接复用上一份快照，保证 GT 耗时严格 `< 0.005 ms`、永不等待）；线程等待使用 `FEvent::Wait(500)`，`Stop()` 时置位 `bStopRequested` 并 `Trigger()`，析构/退出耗时 `< 10 ms`。

### 3.4 `TourSettings` 配置项与持久化契约

在 `Source/UnrealTour/TourSettings.h` / `.cpp` 中新增：
- **枚举与字段**：
  ```cpp
  enum class EPerfOverlayMode : uint8 { Off = 0, Compact = 1, Detailed = 2 };
  // FTourSettings (Camera & display 区块):
  EPerfOverlayMode PerfOverlay = EPerfOverlayMode::Compact; // 默认进入游戏即显示小字 Compact 浮层
  ```
- **Settings 选项注册**：
  - `ESettingId::PerfOverlay`，归属 `ECategory::CameraDisplay`（紧邻 `ESettingId::Hud` 之后），`EOptionKind::Choice`。
  - Label：`TEXT("Performance Overlay")`；Section：`TEXT("Display")`；Key：`TEXT("PerfOverlay")`。
  - Choice Keys：`{ "off", "compact", "detailed" }`；Labels：`{ "Off", "Compact (Default)", "Detailed" }`。
  - Description：`TEXT("Real-time top-left performance telemetry (FPS, 1% low, frame times, GPU load & VRAM). Press F3 in-game to cycle.")`。
- **CLI 覆盖（`FCliOverrides`）**：
  - 支持 `-TourPerfOverlay=off|compact|detailed`（大小写不敏感）与 `-TourNoPerfOverlay`（等价于 `off`），优先级高于 `Saved/UserSettings.ini`。
- **对现有单测的同步更新**：
  - `TourSettingsTests.cpp`：`Options().Num()` 从 `32` 更新为 `33`，`CategoryOptions(ECategory::CameraDisplay).Num()` 从 `11` 更新为 `12`，补充 `PerfOverlay` 默认值、`UserSettings.ini` 往返序列化、非法值回退 `Compact` 及 `-TourPerfOverlay=` CLI 解析断言。
  - 确认：`UnrealTour.Settings.UI` (`TourSettingsUiTests.cpp`) 操作 Category 0 与 Category 5，新增 Category 2 选项不破坏该测试。
- **主控生命周期与 `F3` 快捷键（`TourMode.h/.cpp`）**：
  - `ATourDriver`（仅主控 `!bParticipantCar`）提供 `const TourPerf::FTourPerfOverlayStats& GetPerfOverlayStats() const;`。
  - `ApplyRuntimeSettings()` 根据 `Settings.PerfOverlay != Off && !bMenu` 控制 `PerfOverlay->SetEnabled(...)`（进入 Main Menu 时暂停后台采样，进入驾驶时开启）。
  - `Tick()` 中在 `!GIsEditor && !bMenuBlocking && !bMenu && PC->WasInputKeyJustPressed(EKeys::F3)` 时循环切换当前会话模式 `Compact → Detailed → Off → Compact`（同 `V` 切换视角 / `B` 切换 Corner Advice 的会话级行为，不静默覆写 `UserSettings.ini`，持久化统一经 `F1` Settings `Save & Apply`）。

---

## 4. `ui` 团队交付规范（Phase 2B：左上角小字浮层与 Settings 集成）

### 4.1 文件所有权边界

- **改动文件（`ui` 独占）**：
  - `Source/UnrealTour/TourDisplay.h` / `Source/UnrealTour/TourDisplay.cpp`：新增 `DrawPerfOverlay(...)` 及纯布局计算辅助函数 `ComputePerfOverlayLayout(...)`（便于自动化几何零重叠测试直接调用！）
  - `Source/UnrealTour/TourPerfOverlayUiTests.cpp`（新增自动化测试 `UnrealTour.Display.PerfOverlayLayout`）
  - （可选）`Source/UnrealTour/Rendering/TourDisplayProbe.cpp`：仅在需要复用 `-TourHudShot` 拍摄多车/性能浮层截图时按需协调，默认无需修改即可直接配合 `-TourHudShot -TourPerfOverlay=compact|detailed` 使用。

### 4.2 显示条件与精确坐标规范（1600×900 虚拟坐标系）

沿用 `ATourDisplay::DrawHUD()` 的缩放定义：
`S = FMath::Min(Canvas->SizeX / 1600.f, Canvas->SizeY / 900.f)`，`W = Canvas->SizeX / S`，`H = Canvas->SizeY / S`，`Mid = W * 0.5f`。

1. **显示与隐藏矩阵**：
   | 场景 | 是否显示性能浮层 | 说明 |
   |---|---|---|
   | 正常游戏内驾驶 / AI / 多车 Race / 多车 Spectate（`bHud == true`） | **是**（默认 `Compact`） | 停靠在左上角 Race Tower 右侧紧邻处 |
   | 游戏内隐藏 HUD（`bHud == false` 且 `PerfOverlay != Off`） | **是** | 自动贴合至纯左上角 `(26, 22)`，满足关闭游戏 HUD 测性能需求 |
   | Main Menu / Showroom / Circuit Select（`Car->IsInMenu()`） | **否** | 保持展厅纯净，且保证 `UnrealTour.Menu.Flow` 零影响 |
   | `F1` Settings 界面打开（`Car->SettingsMenu.bOpen`） | **否** | 不遮挡 Settings 顶栏 |
   | 车辆检视模式（`Car->bInspect`）或 `PerfOverlay == Off` | **否** | 保持检视/关闭状态干净 |
   | 现有无 UI 截图（`-TourLookShots`/`-TourSequence`/`-TourScaleShot`） | **否** | 这些命令 `RequestScreenshot(..., bShowUI=false)` 本身不渲染 HUD |

   > **实现注意**：当前 `DrawHUD()` 第 777 行 `if (!Car->Settings.bHud || Car->bInspect || Car->Route.Length <= 0.) return;` 会在 `bHud == false` 时直接返回。`ui` 团队应调整为：先判断 `if (Car->bInspect || Car->Route.Length <= 0.) return;`；当 `!Car->Settings.bHud` 时跳过常规驾驶 HUD，但若 `Car->Settings.PerfOverlay != EPerfOverlayMode::Off`，仍绘制 `DrawPerfOverlay(..., /*bHudVisible=*/false)` 于 `(26, 22)` 后返回。

2. **精确几何坐标与尺寸**：
   - 锚点：
     - `bHudVisible == true`：`PerfX = 26.f + TowerW + 10.f`（Solo `TowerW = 198` → **`PerfX = 234.f`**；多车/观战 `TowerW = 236` → **`PerfX = 272.f`**），**`PerfY = 22.f`**（与顶部三大模块严格顶对齐）。
     - `bHudVisible == false`：**`PerfX = 26.f`**，**`PerfY = 22.f`**。
   - 尺寸：
     - **`Compact` 模式**：`PerfW = 248.f`，`PerfH = 40.f`（1080p 下 `298×48 px`，4K 下 `595×96 px`，精致紧凑小字条）。
     - **`Detailed` 模式**：`PerfW = 286.f`，`PerfH = 76.f`（与左侧 Race Tower `H=76` 及中央圈速条 `H=76` 完全等高齐平！）。

3. **零重叠数学证明（所有分辨率与模式）**：
   - 因 `S = min(ResX/1600, ResY/900)`，对所有纵横比恒有 `W >= 1600`、`H >= 900`、`Mid >= 800`。
   - **左侧净距**：`PerfX - (26 + TowerW) = +10.0f`（1080p `12 px`），与 Race Tower、8 车 Spectator 积分榜（`X=[26,262], Y=[102,304]`、`SpectateCar0..7` 热区）及 `EXIT AI/SPECTATE`（`X=[26,262], Y=[310,348]`、`ExitAutoDrive` 热区）**完全水平分离、零重叠**。
   - **右侧净距**：最宽情况为多车 + `Detailed`：`PerfRight = 272 + 286 = 558.f`；中央圈速条左缘 `Mid - 158 >= 642.f`，净距 **`>= 84.0f`**（1080p 与 16:10 `1920×1200` 下均 `>= 100 px`，4K 下 `>= 201 px`）。
   - **与 `LAP INVALID` / `WRONG WAY` 横幅净距**：横幅位于 `X >= 728, Y = [98, 121]`，水平净距 `>= 170f` 且垂直互不交叠（`PerfBottom <= 98`）。
   - **热区隔离**：性能浮层为纯展示元素，**禁止注册任何 `AddHitBox`**，确保绝不截获 `SpectateCar*`、`ExitAutoDrive`、`Settings` 或 `Menu` 的鼠标事件。

### 4.3 排版、色彩与高对比度规范（适配晴朗银石天空与深色柏油）

- **背景与合批**：
  - 将浮层背景直接加入 `ATourDisplay::DrawHUD()` 现有的 `FOverlay` 单次合批 `FCanvasTriangleItem`（`Overlay.QuadH(PerfX*S, PerfY*S, PerfW*S, PerfH*S, HudSrgb(6, 9, 14, 0.82f), HudSrgb(6, 9, 14, 0.64f))`），**零额外背景 Draw Call**。
  - 左侧绘制 `2.5f` 状态色竖条（FPS `>= 60` 用 `Mint`，`30–59` 用 `Amber`，`< 30` 用 `HudRed`，预热期用 `Ice`），顶部绘制 `1.0f` 镜面高光细线 `HudSpec`，确保在明亮白云天空与深色看台/路面下均具备清晰边缘。
- **字体与防抖动**：
  - 所有数字统一使用 `GEngine->GetLargeFont()` + `Font.bForceMonospaced = true`（等宽数字，杜绝刷新时文本左右抖动）+ `Text.EnableShadow(HudShadow, FVector2D(0, FMath::Max(1.f, 1.3f * S)))` 阴影描边。
  - 字号遵循 `FMath::Max(6.f, FMath::RoundToFloat(Size * S))`，确保 720p / 1080p / 16:10 / 4K DPI 自适应清晰可读。
- **两档内容排版规格**：
  - **`Compact`（2 行，`248 × 40`）**：
    - 第 1 行（`Y = PerfY + 13`，`Size = 9.5f` Bold Mono，左对齐 `PerfX + 10`）：
      - `FPS 120`（状态色）`  8.3ms`（`White`）`  1%L 98`（`Mist`）
      - 若 FG 启用（`FrameGenMultiplier >= 2`）：改为 `FPS 55→110`（清晰区分真实渲染帧率与 FG 输出帧率）`  18.2ms`
    - 第 2 行（`Y = PerfY + 29`，`Size = 8.2f` Bold Mono，左对齐 `PerfX + 10`）：
      - `GPU 84%`（`Ice`，不可用显示 `GPU N/A` 用 `HudDim`）` · 4.2/14.8G`（不可用省略或 `VRAM N/A`）` · DLSS Q`（截断至浮层右缘内留 `8f` 内边距）
  - **`Detailed`（4 行，`286 × 76`）**：
    - 第 1 行（`Y = PerfY + 13`，`Size = 9.5f` Bold Mono）：`FPS 120.4  ·  1%L 98.2  ·  8.3 ms`（FG 时：`FPS 55→110  ·  1%L 50  ·  18.2 ms`）
    - 分隔细线（`Y = PerfY + 23`，`HudLine`）
    - 第 2 行（`Y = PerfY + 33`，`Size = 8.0f` Bold Mono）：`GT 3.1  RT 6.4  RHI 1.2  GPU 6.9 ms`
    - 第 3 行（`Y = PerfY + 49`，`Size = 8.0f` Bold Mono）：`GPU 84%  ·  VRAM 4.2 / 14.8 GB`（不可用时 `N/A`）
    - 第 4 行（`Y = PerfY + 65`，`Size = 8.0f` Regular/Bold Mono）：`DLSS Q · RR · RFLX · FG 2x`（或 `TSR 100%`）
- **Settings 页面 12 行校验**：
  - `ECategory::CameraDisplay` 增加 `Performance Overlay` 后共 `12` 行；现有 `FSettingsPointer` 公式 `Pitch = Min(55, 550 / 12) = 45.83f`，底部 `229 + 12 * 45.83 = 779 <= 790`（位于统一面板 `Y=[162,790]` 内），无需改动面板高度；需通过 `-TourSettingsShot` 目视确认 12 行文字与右侧 Choice 控件无裁切重叠。

### 4.4 纯几何布局导出接口（供自动化测试复用）

在 `TourDisplay.h`（或 `namespace TourHudLayout`）中暴露纯函数：
```cpp
struct FTourPerfOverlayRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    bool bVisible = false;
};
// 输入虚拟画布宽/高、模式、HUD/多车状态，返回精确虚拟坐标框
FTourPerfOverlayRect ComputePerfOverlayRect(
    float VirtualW, float VirtualH,
    TourSettings::EPerfOverlayMode Mode,
    bool bHudVisible, bool bMultiCar, bool bInMenu, bool bSettingsOpen, bool bInspect);
```

---

## 5. 推荐实施顺序与并行策略

为确保 **0 文件冲突、0 返工**：
1. **Phase 2A（`performance` 先行合并）**：实现 `TourPerfOverlay.*`、`TourLookDev.*`、`TourSettings.*`、`TourMode.*`、`TourPerfOverlayTests.cpp`、`TourSettingsTests.cpp`，通过 `Build.cmd` 与 `Check.cmd`。
2. **Phase 2B（`ui` 基于 Phase 2A 实现）**：仅改动 `TourDisplay.h/.cpp` 与 `TourPerfOverlayUiTests.cpp`，接入 `Car->GetPerfOverlayStats()`，通过 `Check.cmd`、`UnrealTour.Settings.UI`、`UnrealTour.Menu.Flow` 与多分辨率截图自检。
3. **Phase 3（`infra` 独立端到端验收）**：合入前由 `infra` 按第 6 节 QA Gate 执行自动化测试、实机多分辨率/多模式截图审查与 4K 性能开销实测；任何一项未达标均退回对应团队返工。

---

## 6. `infra` Phase 3 端到端验收标准（Objective QA Gate）

所有条款均为硬门槛（全部 PASS 方可放行合入 `main`）：

| # | 验收项 | 验证方式与命令 | 通过门槛（客观指标） |
|---|---|---|---|
| **G1** | **全量编译与回归门禁** | `Build.cmd` + `Check.cmd` | 0 编译错误；原有全部自动化测试 + Smoke + Probe + LapTest + 2-lap AI 全绿 |
| **G2** | **后端采集器单测** | `UnrealTour.PerfOverlay.Collector` | 覆盖：① 合成帧时间序列的均值 FPS / p99 1% Low 数学精度（误差 `< 0.05`）；② 333 ms 节流发布稳定性；③ NaN/0/极大 `Dt` 钳位；④ 全部 `ModeTag` 组合格式化；⑤ Headless/NullRHI 下安全回退 `N/A` 且 `Stop()` `< 50 ms` 无死锁 |
| **G3** | **配置持久化与 CLI 单测** | `UnrealTour.Settings.Model` + `UnrealTour.Settings.UI` + `UnrealTour.Menu.Flow` | 默认 `PerfOverlay == Compact`；`UserSettings.ini` `[Display] PerfOverlay=` 往返一致；`-TourPerfOverlay=off\|compact\|detailed` 与 `-TourNoPerfOverlay` 覆盖生效；Menu/Settings 流程全绿 |
| **G4** | **多分辨率零重叠几何单测** | `UnrealTour.Display.PerfOverlayLayout` | 在 `1280×720`、`1920×1080`、`1920×1200` (16:10)、`3840×2160` (4K) 下，对 Solo / 4车 Race / 8车 Spectate × `Compact`/`Detailed` × `bHud=true/false` 断言与 Race Tower、8 车积分榜、`EXIT SPECTATE`、中央圈速条、`LAP INVALID`、右上角小地图、左下角按键提示均严格零交集（`!Intersect`），且 MainMenu/Settings/Inspect 下 `bVisible == false` |
| **G5** | **实机多场景视觉与数值验收** | 实机 GPU 窗口截图（`-TourHudShot` / `-TourSettingsShot` / `-TourMenu`） | 人工核查 6 张实机截图：① 1080p Solo `Compact`（默认进游戏即见，蓝天与深色路面均清晰）；② 1080p Solo `Detailed`；③ 16:10 `1920×1200` `Detailed` + `BRAKE`/`LAP INVALID`；④ 1080p 8 车 **Spectator** `Detailed`（零遮挡积分榜与按钮）；⑤ 4K `3840×2160` `Compact` DPI 锐利；⑥ Main Menu 不可见 + `F1` Settings `CAMERA & DISPLAY` 12 行无裁切。同时核查 RTX 5070 Ti 上 FPS / GT / RT / GPU ms / GPU Util % (`0..100`) / VRAM Used & Budget MB / Upscaler 模式字符串均为真实有效读数 |
| **G6** | **GPU 开销与零 GT 卡顿门禁** | 4K Epic (`3840×2160`) `-TourAI -TourMeasure -csvcaptureframes=380 -csvGpuStats` 对比 `PerfOverlay=Detailed` vs `PerfOverlay=Off` | ① **GPU 帧耗时增量 `< 0.10 ms`**；② **Game Thread 平均耗时增量 `< 0.05 ms`**；③ 无后台 GPU-Util 轮询引发的周期性 GT 尖峰（p99 GT 增量 `< 0.30 ms`） |
