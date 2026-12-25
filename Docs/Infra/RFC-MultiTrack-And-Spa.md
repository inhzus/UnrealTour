# RFC：多赛道解耦框架架构规格书与 Spa-Francorchamps（比利时）分阶段实施总方案

- **文档编号**：`RFC-MultiTrack-And-Spa`（对应协调项 **Item 128 — New Circuit Stage 0**）
- **主导部门**：`infra`（架构设计、跨团队 C++ 接口契约、Stage 0.5 骨架脚手架、Stage 5 端到端双赛道验收）
- **协同部门**：`track`（Stages 1 / 3 / 4 / 5）、`ai`（Stage 2）、`ui`（Stage 2）、`physics`（3D 坡度/压缩验证配合）、`visuals`（阿登森林光照预设配合）、`audio`（路肩/碎石音效复用）
- **基准代码**：canonical `main`（`f428c35`）；同步前瞻对齐 `orca/track` 即将合入的银石 P0（`d187d05` 抗涂抹 2K PBR）与 P1（`9312f96` 表面风化 `CircuitWeathering` + FIA 微设施 `BuildSilverstoneFurniture.py`）规范
- **目标第二赛道**：**Circuit de Spa-Francorchamps（比利时，FIA Grade 1 / GT3 24h GP 布局）**——全长 **7.004 km**、**19 弯**、**102.2 m 高低落差**，全场仅 **2 处低速弯**（T1 La Source 发卡弯、T18–19 Bus Stop 减速弯），其余全部为标志性中高速流畅组合弯（Eau Rouge / Raidillon、Pouhon 双弯心、Campus / Stavelot、Blanchimont），与平坦高速的银石 GP 形成极致视觉与驾驶反差，并执行与银石完全一致的 **FIA 物理真实度、AI 零碰撞与 4K Epic 65+ FPS 质量红线**。
- **阶段性质**：Stage 0 纯架构 RFC 与工程规格交付（仅新增文档，不改动 `Source/` 与 `Content/`，不触碰 canonical `main`）。

---

## 目录

1. [现状审计：银石单赛道硬编码全景清单](#1-现状审计银石单赛道硬编码全景清单)
2. [多赛道解耦核心架构（`FTourTrackDescriptor` 与 `TourTrackRegistry`）](#2-多赛道解耦核心架构ftourtrackdescriptor-与-tourtrackregistry)
3. [资产、材质与 Python 工具链命名空间隔离规范](#3-资产材质与-python-工具链命名空间隔离规范)
4. [运行时切换契约、UI 入口与 CLI/CI 门禁设计](#4-运行时切换契约ui-入口与-clici-门禁设计)
5. [跨团队所有权边界与 Stage 0.5（`infra` 前置脚手架 PR）决议](#5-跨团队所有权边界与-stage-05infra-前置脚手架-pr决议)
6. [Spa-Francorchamps FIA 工程参数权威规格表（7.004 km / 19 弯 / 102.2 m 落差）](#6-spa-francorchamps-fia-工程参数权威规格表7004-km--19-弯--1022-m-落差)
7. [Spa-Francorchamps 分阶段实施总计划（Stages 1–5 / Items 129–133）](#7-spa-francorchamps-分阶段实施总计划stages-15--items-129133)
8. [Stage 5 端到端双赛道定量验收矩阵（G1–G8）](#8-stage-5-端到端双赛道定量验收矩阵g1g8)

---

## 1. 现状审计：银石单赛道硬编码全景清单

通过对 `Source/UnrealTour/`、`Tools/Track/`、`Config/` 及根脚本逐行源码审计，识别出当前代码库中 **9 大子系统、共 34 处银石单赛道硬编码与 2D 平面假设**。其中标有 **`[3D高危]`** 的项目在引入 102.2 m 起伏的 Spa 时会直接引发物理穿地、悬架失地、误判出界或制动规划失效，必须在多赛道架构中根治。

### 1.1 赛道几何、样条与 3D 碰撞基础层

| 编号 | 文件与行号 | 现状硬编码 / 隐式假设 | 对多赛道与 Spa（102 m 落差）的影响 |
| :--- | :--- | :--- | :--- |
| **A-01** | `Source/UnrealTour/Track/CircuitLayout.h:6-32`<br>`Source/UnrealTour/Track/CircuitLayout.cpp:5-53` | `constexpr int32 Samples = 2946;`；`static constexpr FSurveyRow Survey[] = { #include "Silverstone.inl" };`；`Spacing = 589100. / Samples`；`Line.Emplace(Row.X, Row.Y, 0)`（**强写 `Z = 0`**）；硬编码银石 18 弯 `Bends`；静态方法 `FLayout::Width(I)` 与 `FLayout::Wall(I, Side)` 直接索引静态数组。 | **`[3D高危]`** 无法支持不同采样数（Spa 2 m 步距约 3,502 点）、无法承载 3D 高程 `Z` 与弯道横向倾斜 `CamberRad`；所有静态调用点都锁死银石。 |
| **A-02** | `Source/UnrealTour/Track/TourTrack.h:35-40`<br>`Source/UnrealTour/Track/CircuitLayout.cpp:56-93` | `ATourTrack::BuildCenterline()` 与 `ATourTrack::ProjectOnCircuit()` 为**静态函数**，内部构造 `static const FLayout Course`；`Radius = 10000.0`、`HalfWidth = 750.0` 为编译期常量。 | 静态接口无法区分当前激活赛道；`ProjectOnCircuit` 强制把输入点拍平到 `Z = 0`。 |
| **A-03** | `Source/UnrealTour/Track/TourTrack.cpp:47-60, 164-173` | `UBoxComponent* Ground` 为单一平面盒体（`InitBoxExtent(201600, 160000, 100)`，位于 `X=48000, Z=FieldHeight-100`）；`TraceGround` 在 `LandscapeMesh` 失败时回落到平面 `Ground`。 | **`[3D高危]`** Spa 高程跨度 102.2 m，水平盒体会要么悬在半空挡车、要么在低谷下方 100 m 失效；Spa 必须由 3D 连续碰撞网格覆盖全部可行驶面与缓冲区，并按赛道开关平面 `Ground` 兜底。 |
| **A-04** | `Source/UnrealTour/Track/CircuitRoad.cpp:19-256` | 硬编码 `Samples` 循环、银石红白路肩色 `KerbRed/KerbWhite`、银石 49.5 mm 锯齿截面、`PeriodShift = 3000. * ...` 双 3 km UV 周期、Hamilton Straight 起跑格位于 `GridY = -10000` 且 `Z = 0.45` 平面。 | Spa 需红黄双色 FIA 路肩、3D 路肩随道路纵坡/横坡法线抬升、发车格贴合 La Source 前直道坡面且按 `LengthCm` 自适应 UV 周期。 |
| **A-05** | `Source/UnrealTour/Track/CircuitVenue.cpp:20-501`<br>`Source/UnrealTour/Track/CookSilverstoneNanite.h/.cpp` | 写死读取 `Content/Silverstone/Venue.bin`、`Content/Silverstone/VenueNanite.manifest`、`/Game/Track/Silverstone/Nanite/`、`/Game/Track/Silverstone/T_SS_%d`、`/Game/Track/Silverstone/M_Venue` & `M_Wire`；写死银石 57 层 `LayerTint(Id)` 与 `Solid == 6` 校验。 | 无法加载 `Content/Spa/Venue.bin` 或 Spa 专属层定义/贴图/Nanite 清单；离线烘焙命令仅面向银石。 |
| **A-06** | `Source/UnrealTour/Track/CircuitCollisions.h/.cpp` | `ClassifyVenueLayer(int32 LayerId)` 按银石 GLB 的 57 个层 ID 分类 `Ground / HardWall / TyreWall / SolidStructure / KnockableBoard`。 | Spa 的 `Venue.bin` 层编号需走统一**语义 LayerRole 字段**或每赛道 `FLayerRoleTable` 映射，不能复用银石硬编码 ID。 |
| **A-07** | `Source/UnrealTour/Track/CircuitVerge.h/.cpp` | `FVenueGroundMask` 写死银石世界包围盒 `MinX=-70000..MaxX=160000, MinY=-90000..MaxY=90000`；`BuildVergeApronSkirt` 与 `ScatterTracksideGrass` 写死 `Z = FieldHeight (-5 cm)` 平面高程。 | **`[3D高危]`** Spa 占地约 `3.1 km × 2.4 km` 且高程 0–102.2 m，`FVenueGroundMask` 必须动态按赛道 `Bounds` 分配，草簇与路肩裙边必须采样局部 3D 路面/地形高程。 |
| **A-08** | `Source/UnrealTour/Track/CircuitScenery.cpp:1-886`<br>`Source/UnrealTour/Track/CircuitWeathering.h/.cpp` *(P1)* | `Countryside` 写死北安普敦郡丘陵、RAF 十字跑道、Wing/National Paddock、银石 6 块大屏/9 座裁判亭/6 段轮胎墙/内场树林；`orca/track` P1 的 `CircuitWeathering` 写死银石 6 个刹车区、18 弯胎印与 L55 缓冲区。 | 需抽象出 `ITourCircuitBuilder`（按赛道分派 `SilverstoneCircuitBuilder` vs `SpaCircuitBuilder`），复用通用路肩/风化/草簇/微设施工具函数，但数据表与场景编排完全隔离。 |

### 1.2 960 Hz 物理接触仿真、车辆出界保护与路线系统

| 编号 | 文件与行号 | 现状硬编码 / 隐式假设 | 对多赛道与 Spa（102 m 落差）的影响 |
| :--- | :--- | :--- | :--- |
| **P-01** | `Source/UnrealTour/Vehicle/Physics/TourContactSim.cpp:33-118, 378` | **`FTourTiles`** 在 960 Hz Chaos 物理线程中直接调用 `TourCircuit::FLayout::Width(Patch.Edge)`；写死银石地面范围 `Abs(P.X - 48000) <= 201600 && Abs(P.Y) <= 160000` 及平面兜底高度 `TourCircuit::FieldHeight * 0.01 (-0.05 m)`；调用 `TourContactSim::ClassifyTrackSurface` -> `FTourChaseCamera::KerbAt`（内部静态银石 `FLayout`）。 | **`[3D高危]`** 物理线程严禁访问 UObject 或可变全局状态。`FTourTiles` 必须持有不可变 `TSharedRef<const FTourCircuitSurvey>` 快照（含每点宽、弯道区间、包围盒与 3D 兜底高程网格），否则在 Spa 任意边缘缺失点会骤降至 `-0.05 m` 触发 100 m 自由落体或弹飞！ |
| **P-02** | `Source/UnrealTour/TourRoute.h:16-86` | `FRoute` 在 `Init(const TArray<FVector>& Samples, double Width)` 中丢弃 `Sample.Z`，仅保留 `TArray<FVector2D> Points`。 | **`[3D高危]`** 失去 3D 高程、纵坡 `dz/ds` 与横向倾角，无法为发车格 3D 姿态、坡度制动规划与相对坠落检测提供高度基准。 |
| **P-03** | `Source/UnrealTour/Mode/TourModeDrive.cpp:566`<br>`Source/UnrealTour/Mode/TourModeRace.cpp:397` | 坠落失控检测写死 `if (!Lap.bValid || Position.Z < -300. || StalledSeconds > 5.)`。 | **`[3D高危]`** 若新赛道任何路段低于 `-3 m` 会立刻误判坠落并作废圈速！必须改为相对路面高程判据 `Position.Z < ExpectedGroundZCm - 600.`（同时 Spa 采用最低点 Eau Rouge 谷底归一化 `Z = 0 m` 作为双保险）。 |
| **P-04** | `Source/UnrealTour/Mode/TourModeDrive.cpp:191-194, 659-665` | 直接调用 `TourCircuit::FLayout::Width(Edge)` 与 `FTourChaseCamera::KerbAt(...)`。 | 必须改为读取当前 `Circuit` / `ActiveSurvey` 的宽度与路肩包络。 |
| **P-05** | `Source/UnrealTour/Camera/TourChaseCamera.cpp:29-45` | `FTourChaseCamera::KerbAt` 内部持有 `static const TourCircuit::FLayout Course`，且假设 103 cm 路肩宽。 | 需新增重载 `KerbAt(const FTourCircuitSurvey& Survey, double Station, double SignedOffset, double HalfWidth)`，保留无参旧签名委托给默认银石以兼容旧单测。 |
| **P-06** | `Source/UnrealTour/Vehicle/Physics/TourHaptics.h:21-27` | `KerbBlockPitchM = 0.60`、`KerbHeightOnsetM = 0.008` 为全局常量。 | 银石与 Spa 同属 FIA Grade 1 50 mm 路肩（0.60–0.67 m 节距），默认直接兼容；`FTourKerbStyle` 暴露 `BlockPitchM` 供未来赛道按需覆盖。 |

### 1.3 发车格、会话控制、计时扇区与 AI 规划

| 编号 | 文件与行号 | 现状硬编码 / 隐式假设 | 对多赛道与 Spa 的影响 |
| :--- | :--- | :--- | :--- |
| **M-01** | `Source/UnrealTour/Mode/TourModeInternal.h:13`<br>`Source/UnrealTour/TourMode.cpp:33, 43, 205, 226, 418, 423`<br>`Source/UnrealTour/Mode/TourModeMenu.cpp:233` | `GridOrigin(0.0, -ATourTrack::Radius, 51.0)` 写死银石起跑点；`ATourMode::InitGame` 无参 `SpawnActor<ATourTrack>()`；`StartDriveFromMenu()` 直接沿用旧 `Circuit`，**不会按菜单所选赛道重建 `ATourTrack`**。 | 必须从 `Circuit->GetSurvey()` 读取 `StartGridTransform`；`ATourDriver` 需提供 `EnsureActiveTrack(ETourCircuitId)` 在菜单切换或开跑前安全重建 `ATourTrack` 与 `FTourTiles`。 |
| **M-02** | `Source/UnrealTour/TourRaceSession.h:54-65, 160-175`<br>`Source/UnrealTour/TourRaceSession.cpp:200-214, 608-638` | `ComputeGridTransform(..., double BaseZCm = 51.0)` 写死水平高度与 0 俯仰；`FCarTelemetryStats::Record` 写死银石三弯监测区间（Abbey 120–300 m、Brooklands 1550–2020 m、Stowe 4620–5020 m）。 | **`[3D高危]`** Spa 发车直道有纵坡，8 车交错发车格必须按各格站位采样 3D `Z` 与切向 Pitch 姿态，防止车头钻地或悬空；遥测基准弯需改读 `Descriptor.TelemetryZones[3]`。 |
| **M-03** | `Source/UnrealTour/TourDisplay.h:43`<br>`Source/UnrealTour/HUD/TourDisplayTelemetry.cpp:77-78` | `static constexpr int32 SplitOne = 178, SplitTwo = 419;`（银石 30% / 70% 扇区切分）。 | Spa 实际 FIA 3 扇区切分为 **31.6% / 74.0%**（`Bin 189 / 444`），`FTourTelemetry` 必须支持 `ConfigureSectorFractions(double S1, double S2)`。 |
| **AI-01** | `Source/UnrealTour/TourRacingDriver.cpp:15-61` | `BuildCircuitInputs` 通过 `N == TourCircuit::Samples` 判断是否为实测赛道，并直接读 `static const TourCircuit::FLayout Course` 提取路肩加成与每点宽度。 | 传入 `Spa`（3,502 点）时 `bMatchesSurvey` 会误判为 `false`，退化为等宽无路肩路径！必须直接从 `FRoute` 关联的 `FTourCircuitSurvey` 读取每点宽与内外侧路肩包络。 |
| **AI-02** | `Source/UnrealTour/Vehicle/Physics/TourBrakePlanner.h/.cpp` | `DecelAtSpeed` 已支持 `GradientDeg` 参数，但 `SolveSpeedProfile` 与 `BuildRouteBrakePlan` **未输入沿程纵坡 `Grade` 与垂向压缩曲率 `KappaZ`**。 | **`[3D高危]`** Spa 拥有 Kemmel +7% 上坡、Eau Rouge 18% 陡坡压缩与 Bruxelles/Blanchimont 下坡重刹；不计入重力分量 $g\sin\theta$ 会导致下坡刹车点偏晚冲墙、上坡过早减速丢圈速！ |
| **AI-03** | `Source/UnrealTour/TourManual.cpp:11-26, 254` | `Turns()` 与 `BendWindowsM()` 缓存静态银石 `FLayout`；`RecordManual` 静态调用 `FLayout::Width`。 | 手动刹车提示 `FBrakeCue` 与手动遥测日志必须从当前赛道 `FTourCircuitSurvey` 获取弯道窗口与路宽。 |

### 1.4 主菜单、小地图、HUD、截图与自动化测试

| 编号 | 文件与行号 | 现状硬编码 / 隐式假设 | 对多赛道与 Spa 的影响 |
| :--- | :--- | :--- | :--- |
| **UI-01** | `Source/UnrealTour/Menu/TourMenuModel.cpp:39-54, 127-166, 214-224` | `BuildTracks()` 仅注册银石单条 `FTrackEntry`；`MapViewDescription` 硬编码银石文字（`"Silverstone GP"`, `"Maggotts & Becketts"`, `"The Wing & Abbey"`）。 | 改为由 `TourTrackRegistry::All()` 动态填充 `TourMenu::Tracks()`，并读取每赛道的 `ShowcaseCameras[View].Description`。 |
| **UI-02** | `Source/UnrealTour/Menu/TourMenuMap.h:33`<br>`Source/UnrealTour/Menu/TourMenuMap.cpp:198-200` | `BuildTrackVisualData` 显式拒绝 `TrackId != "silverstone-2024-gp"`；`SectorFractions` 写死 `{178/600, 419/600}`；地形高度仅用伪正弦 `MapHeightAt`。 | 改为从 `TourTrackRegistry::Find(Entry.Id)` 取 `Survey` 与 `SectorFractions`；若赛道自带真实 3D 高程（如 Spa 102 m），3D 沙盘直接按等比缩放渲染真实地形起伏！ |
| **UI-03** | `Source/UnrealTour/Menu/TourMenuStage.cpp:316-365, 411-420` | `TickCamera()` 写死银石三组世界坐标（Wing/Abbey、全场地、Maggotts–Becketts）；`GetCircuitCameraCaption()` 写死银石标题；`MapOriginX = 600000.`（距原点 6 km）。 | 改为消费 `Descriptor.ShowcaseCameras[View]`；需校验 Spa 世界坐标范围（居中于原点 ±1.8 km）与 `MapOriginX = 600000.`（6 km）保有 > 4 km 净空，确保展厅零穿插。 |
| **UI-04** | `Source/UnrealTour/Menu/TourCircuitDiagram.h/.cpp`<br>`Source/UnrealTour/HUD/TourDisplayMinimap.cpp:9-31` | `DiagramPoints()` 无参单例，内部静态读银石 `FLayout`；`TourDisplayMinimap.cpp` 无 `TrackId` 参数且硬编码 `FTourTelemetry::SplitOne`。 | 改为 `DiagramPoints(ETourCircuitId Id)` 按赛道缓存归一化 2D 轮廓，`FPanel::Map` 接收当前 `TrackId` 与动态 `SectorFractions[0]`。 |
| **UI-05** | `Source/UnrealTour/HUD/TourSlateMenu.cpp:35, 76` | 第 35 行硬编码 `"GREAT BRITAIN     /     GRAND PRIX"`；第 76 行硬编码 `"5.891 KM     /     18 TURNS     /     3 SECTORS"`。 | 改为格式化 `GetTrack(M)` 动态字段（如 `"BELGIUM     /     FIA 24H GP"` 与 `"7.004 KM     /     19 TURNS     /     102 M ELEV"`）。 |
| **T-01** | `Source/UnrealTour/Mode/TourModeCapture.cpp:50-165`<br>`Source/UnrealTour/TourSettings.cpp:1439` | `-TourSilverstone` 与 `-TourKerbGrass` 写死银石站位与 `FLayout::Width`。 | 通用化 `-TourCircuitPhotos`（保留 `-TourSilverstone` 别名），从 `Descriptor.PhotoAuditViews` 驱动多赛道自动拍图对比板。 |
| **T-02** | `TourTrack.cpp` / `TourBarrierTests.cpp` / `TourKerbTests.cpp` / `TourGroundCheck.cpp` / `TourDriveTests.cpp` / `TourRacingDriverTests.cpp` / `TourMultiCarAITests.cpp` / `TourMenuTests.cpp` / `TourMenuGameTests.cpp` | 既有测试全部默认构造银石，且部分断言 `Tracks.Num() == 1` 或 `Course.Bends.Num() == 18`。 | 既有银石测试保持 100% 不放松（仅显式指定或通过默认 `SilverstoneGP` 运行）；为 Spa 新增对称测试路径 `UnrealTour.Track.SpaCircuit` / `SpaBarrierCollisions` / `SpaKerbsAndGrass` 及 AI/Menu 多赛道单测。 |
| **T-03** | `Check.cmd` / `CheckFast.cmd` | 无 `-Track=Silverstone|Spa` 切换参数。 | `CheckFast.cmd` 与 `Check.cmd` 增加可选 `-Track=Silverstone|Spa|All`（默认 `Silverstone`，保现有 CI 零回归）。 |

---

## 2. 多赛道解耦核心架构（`FTourTrackDescriptor` 与 `TourTrackRegistry`）

参照项目内已验证成功的 `TourVehicleRegistry`（`Source/UnrealTour/Vehicle/TourVehicleRegistry.h`）范式，在 `Source/UnrealTour/Track/` 建立 **零循环依赖、物理线程绝对只读安全、可无限扩展新赛道** 的统一注册与数据层。

### 2.1 分层架构图

```mermaid
flowchart TD
    CLI["CLI / INI / Main Menu\n(-TourTrack= / MainMenu.ini)"] --> REG["TourTrackRegistry\n(ETourCircuitId -> FTourTrackDescriptor)"]
    REG --> DESC["FTourTrackDescriptor\n(元数据 / 资产路径 / 路肩 / 光照 / 相机 / 扇区)"]
    REG --> SURVEY["TSharedRef&lt;const FTourCircuitSurvey&gt;\n(不可变 3D 样条 / 宽 / 墙距 / 坡度 / 倾角 / 弯道)"]

    SURVEY --> TRACK["ATourTrack\n(ITourCircuitBuilder: Silverstone / Spa)"]
    DESC --> TRACK
    TRACK --> LOOKDEV["FTourLookDev\n(AtmospherePreset)"]

    SURVEY --> TILES["FTourTiles (不可变快照)\n960 Hz Chaos Physics Thread"]
    TRACK --> TILES

    SURVEY --> ROUTE["TourDrive::FRoute (3D Z + Grade + Camber)"]
    ROUTE --> AI["TourRacingDriver + TourBrakePlanner\n(坡度/压缩耦合速度规划)"]
    ROUTE --> RACE["TourRaceSession\n(3D 交错发车格 + 赛道基准弯遥测)"]
    SURVEY --> CAM["TourChaseCamera / TourManual\n(路肩震动 + 刹车提示)"]

    DESC --> MENU["TourMenuModel / TourMenuStage / TourSlateMenu\n(一站式赛道卡 + 3D 实时预览相机)"]
    SURVEY --> MAP["TourCircuitDiagram / TourDisplayMinimap / TourMenuMap\n(动态归一化轮廓 + 3 扇区着色 + 3D 高程沙盘)"]
```

### 2.2 核心 C++ 头文件与接口签名

#### 2.2.1 `Source/UnrealTour/Track/TourCircuitSurvey.h`（纯 C++，零 UObject，可供 960 Hz 物理线程与单元测试直接消费）

```cpp
#pragma once

#include "CoreMinimal.h"

namespace TourCircuit
{
    // 7 列 3D 实测断面行（单位：cm / rad）。
    // 兼容银石 5 列历史数据（Z = 0, CamberRad = 0），原生支持 Spa 102 m 落差与弯道横坡。
    struct FSurveyRow3D
    {
        double X = 0.0;          // 世界 X (cm)
        double Y = 0.0;          // 世界 Y (cm)
        double Z = 0.0;          // 世界高程 Z (cm)，Spa 归一化为 Eau Rouge 谷底 Z = 0
        double HalfWidth = 750.; // 半路宽 (cm)
        double LeftWall = 1500.; // 左侧护墙距中心线距离 (cm)
        double RightWall = 1500.;// 右侧护墙距中心线距离 (cm)
        double CamberRad = 0.0;  // 路面横向倾斜角 (rad，+ = 向右倾斜 / 右弯内倾)
    };

    struct FBendSpec
    {
        FName Name;                    // 如 TEXT("LaSource"), TEXT("EauRouge"), TEXT("Pouhon")
        double EntryCm = 0.0;          // 入弯站位 (cm)
        double ExitCm = 0.0;           // 出弯站位 (cm)
        double SignedAngleRad = 0.0;   // 有符号偏转角 (+ = 右弯, - = 左弯)
        double MinRadiusM = 0.0;       // FIA 参考最小半径 (m)，用于回归断言
        bool bHasInnerKerb = true;
        bool bHasOuterKerb = true;
    };

    struct FKerbStyle
    {
        double WidthCm = 103.0;        // FIA 物理路肩宽度 (cm)
        double PeakHeightCm = 4.95;    // 路肩峰值高度 (cm)
        double RibPitchCm = 66.7;      // 锯齿筋节距 (cm，影响网格与 TourHaptics)
        double InnerLipCm = 14.0;      // 内侧倒角宽度 (cm)
        FLinearColor PrimaryColor   = FLinearColor(0.58f, 0.028f, 0.020f); // 银石红 / Spa 红
        FLinearColor SecondaryColor = FLinearColor(0.76f, 0.750f, 0.700f); // 银石白 / Spa 黄 (0.85, 0.62, 0.02)
        FLinearColor AntiCutColor   = FLinearColor(0.026f, 0.138f, 0.076f);// 防切弯人工草/绿漆
        bool bUseAntiCutAstro = true;
    };

    // 不可变赛道几何快照：构建完成后只读，可安全跨 GT / 960 Hz Chaos PT 共享。
    struct UNREALTOUR_API FTourCircuitSurvey
    {
        TArray<FVector> Line;          // 3D 中心线采样点 (cm)，不含重复终点
        TArray<double> StationsCm;     // 累计弧长 (cm)，长度 = Samples + 1
        TArray<double> HalfWidthsCm;   // 每点半路宽 (cm)
        TArray<double> LeftWallsCm;    // 每点左护墙距 (cm)
        TArray<double> RightWallsCm;   // 每点右护墙距 (cm)
        TArray<double> CamberRad;      // 每点路面横坡 (rad)
        TArray<double> Grade;          // 每点纵坡 dz/ds (无量纲，上坡为正)
        TArray<double> VerticalCurvInvM;// 纵断面曲率 1/R_v (1/m，正=凹谷压缩如 Eau Rouge，负=凸坡失重如 Raidillon 顶)
        TArray<FBendSpec> Bends;

        double LengthCm = 0.0;
        double SpacingCm = 200.0;
        double NominalHalfWidthCm = 750.0;
        FBox BoundsCm = FBox(ForceInit);
        double MinZCm = 0.0;
        double MaxZCm = 0.0;
        double FieldHeightCm = -5.0;        // 仅平地赛道有效（bHasFlatFallbackGround == true）
        bool bHasFlatFallbackGround = true; // 银石 true；Spa false（全 3D 碰撞地形，不用平盒兜底）
        FBox2D GroundFallbackBoundsCm = FBox2D(ForceInit);
        double OutOfWorldDropMarginCm = 600.0; // 低于局部期望路面高程 > 6 m 才判定坠落

        // 起跑线（Station = 0）的 3D 变换（含起始高程与纵坡俯仰角）
        FTransform StartLineTransform = FTransform::Identity;
        FKerbStyle KerbStyle;

        int32 NumSamples() const { return Line.Num(); }
        int32 WrapIndex(int32 I) const { const int32 N = Line.Num(); return N > 0 ? ((I % N) + N) % N : 0; }
        FVector At(int32 I) const { return Line[WrapIndex(I)]; }
        double Width(int32 I) const { return HalfWidthsCm[WrapIndex(I)]; }
        double Wall(int32 I, int32 Side) const { return Side ? RightWallsCm[WrapIndex(I)] : LeftWallsCm[WrapIndex(I)]; }
        double GradeAt(int32 I) const { return Grade[WrapIndex(I)]; }
        double CamberAt(int32 I) const { return CamberRad[WrapIndex(I)]; }
        FVector Along(int32 I) const { return (At(I + 1) - At(I - 1)).GetSafeNormal(); }
        FVector Along2D(int32 I) const { return (At(I + 1) - At(I - 1)).GetSafeNormal2D(); }
        FVector Right(int32 I) const;      // 结合横坡 CamberRad 的 3D 路面横向单位向量
        FVector RoadUp(int32 I) const;     // 结合纵坡 + 横坡的 3D 路面法线
        FVector Offset(int32 I, double LateralCm, double NormalUpCm = 0.0) const;
        int32 SampleIndex(double DistanceCm) const;
        double ElevationAtStationCm(double DistanceCm) const;
        FTransform TransformAtStationCm(double DistanceCm, double LateralCm, double NormalUpCm = 51.0) const;

        // 统一路肩强度查询（替代静态 FTourChaseCamera::KerbAt 与 CircuitRoad 内联重复逻辑）
        double KerbEnvelopeAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const;
        double KerbRumbleAt(double StationCm, double SignedLateralCm, double HalfWidthCm) const;
        bool ProjectOnCircuit(const FVector& PositionCm, double& OutPhaseRad, double* OutStationCm = nullptr) const;
    };
}
```

#### 2.2.2 `Source/UnrealTour/Track/TourTrackRegistry.h`（赛道总注册表）

```cpp
#pragma once

#include "CoreMinimal.h"
#include "TourCircuitSurvey.h"

class ATourTrack;

namespace TourTrackRegistry
{
    enum class ETourCircuitId : uint8
    {
        SilverstoneGP = 0,
        SpaFrancorchamps = 1,
        Count
    };

    // 主菜单 3D 实景预览相机（Orbit / TopDown / Cinematic）
    struct FShowcaseCameraPreset
    {
        FVector TargetCm = FVector::ZeroVector;
        double AzimuthBaseDeg = 0.0;
        double AzimuthSwingDeg = 18.0;
        double AzimuthFreqRadS = 0.16;
        double DistanceCm = 30000.0;
        double AltitudeCm = 8000.0;
        double AltitudeSwingCm = 600.0;
        double RightFrameBiasCm = 5000.0;
        double TargetZBiasCm = 300.0;
        float FovDeg = 46.f;
        const TCHAR* Caption = TEXT("");
        const TCHAR* ShortDescription = TEXT("");
    };

    // 大气光照预设（馈送 FTourLookDev::ConfigureWorldAtmosphere）
    struct FAtmospherePreset
    {
        float SunPitchDeg = -31.f;
        float SunYawDeg = 134.f;
        float SunIntensityLux = 10.5f;
        FLinearColor SunTint = FLinearColor(1.0f, 0.96f, 0.90f);
        float FogDensity = 0.0018f;
        float FogHeightFalloff = 0.22f;
        float CloudCoverage = 0.42f;
        float SkyIntensity = 1.0f;
    };

    // 多车/单车 AI 遥测基准监测弯（消除 TourRaceSession.cpp 中银石三弯硬编码）
    struct FTelemetryCornerZone
    {
        const TCHAR* Label = TEXT("");
        double BrakeWindowStartM = 0.0;
        double BrakeWindowEndM = 0.0;
        double ApexWindowStartM = 0.0;
        double ApexWindowEndM = 0.0;
        double ExitWindowEndM = 0.0;
    };

    // 自动化截图审查机位（通用化 -TourCircuitPhotos / -TourKerbGrass）
    struct FPhotoAuditView
    {
        const TCHAR* ShotName = TEXT("");
        double StationM = 0.0;
        double YawOffsetDeg = 0.0;
        double PitchDeg = 18.0;
        double RangeCm = 4000.0;
        float FovDeg = 70.f;
        bool bOverview = false;
    };

    // 赛道完整描述符（只读元数据 + 工厂钩子）
    struct FTourTrackDescriptor
    {
        ETourCircuitId CircuitId = ETourCircuitId::SilverstoneGP;
        FName TrackId;                         // 如 TEXT("silverstone-2024-gp"), TEXT("spa-francorchamps-gp")
        const TCHAR* DisplayName = TEXT("");   // 如 TEXT("Circuit de Spa-Francorchamps")
        const TCHAR* ShortName = TEXT("");     // 如 TEXT("Spa-Francorchamps")
        const TCHAR* CountryTag = TEXT("");    // 如 TEXT("BELGIUM")
        const TCHAR* Region = TEXT("");        // 如 TEXT("Stavelot, Ardennes, Belgium")
        const TCHAR* LayoutName = TEXT("");    // 如 TEXT("FIA GT3 24h Grand Prix")
        const TCHAR* LayoutTag = TEXT("");     // 如 TEXT("FIA 24H GP")
        const TCHAR* Direction = TEXT("Clockwise");
        const TCHAR* Description = TEXT("");
        const TCHAR* LayoutSource = TEXT("");
        TArray<FString> Aliases;               // CLI 别名: {"spa", "spa-gp", "spa-francorchamps"}

        // 关键 FIA 指标
        double LengthM = 0.0;                  // 5891.0 / 7004.0
        double ElevationGainM = 0.0;           // 0.0 / 102.2
        int32 CornerCount = 0;                 // 18 / 19
        int32 SectorCount = 3;
        double SectorFractions[2] = {0.30, 0.70}; // 银石 {178/600, 419/600}；Spa {2210/7004, 5180/7004}
        bool bUseRealElevationInDiorama = false;  // 银石 false（cosmetic relief）；Spa true（真实 102 m 地形）

        // 资产命名空间
        const TCHAR* ContentBinDir = TEXT("");    // "Silverstone" vs "Spa"
        const TCHAR* ContentTrackRoot = TEXT(""); // "/Game/Track/Silverstone" vs "/Game/Track/Spa"
        const TCHAR* AsphaltMaterial = TEXT("/Game/Track/M_Circuit.M_Circuit");
        const TCHAR* VergeMaterial   = TEXT("/Game/Track/M_Verge.M_Verge");
        const TCHAR* WeatheringMaterial = TEXT("/Game/Track/M_TrackWeathering.M_TrackWeathering");

        // 风格、光照、UI 展示与基准遥测配置
        TourCircuit::FKerbStyle KerbStyle;
        FAtmospherePreset Atmosphere;
        FShowcaseCameraPreset ShowcaseCameras[3]; // [0]=Orbit, [1]=TopDown, [2]=Cinematic
        TArray<FString> CornerNames;
        TArray<FString> BendLabels;               // 与 Survey.Bends 一一对应
        FTelemetryCornerZone TelemetryZones[3];   // 如 Spa: La Source / Les Combes / Bus Stop
        TArray<FPhotoAuditView> PhotoAuditViews;
        double MinimapAspectBias = 1.48;          // 归一化小地图外框比例修正

        // 工厂回调：懒加载不可变 Survey + 按赛道构建 ATourTrack 几何/场馆/风景
        TFunction<TSharedRef<const TourCircuit::FTourCircuitSurvey>()> BuildSurvey;
        TFunction<void(ATourTrack&, const TourCircuit::FTourCircuitSurvey&)> BuildWorldTrack;
    };

    UNREALTOUR_API const TArray<FTourTrackDescriptor>& All();
    UNREALTOUR_API FString NormalizeId(const FString& Raw);
    UNREALTOUR_API const FTourTrackDescriptor* Find(const FString& IdOrAlias);
    UNREALTOUR_API const FTourTrackDescriptor& ById(ETourCircuitId Id);
    // CLI 优先级：-TourTrack= > -Track= > 默认 SilverstoneGP（保证 100% 既有自动化零回归）
    UNREALTOUR_API const FTourTrackDescriptor& SelectedFromCommandLine();
    UNREALTOUR_API TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey(ETourCircuitId Id);
}
```

#### 2.2.3 `ATourTrack` 与 `ITourCircuitBuilder` 演进签名

- `ATourTrack` 新增：
  - `void SetTrackId(TourTrackRegistry::ETourCircuitId InId);`（必须在 `SpawnActorDeferred` 后、`FinishSpawning` 前调用；未显式调用时默认 `TourTrackRegistry::SelectedFromCommandLine().CircuitId`，保零破坏兼容）。
  - `TourTrackRegistry::ETourCircuitId GetTrackId() const;`
  - `const TourTrackRegistry::FTourTrackDescriptor& GetDescriptor() const;`
  - `TSharedRef<const TourCircuit::FTourCircuitSurvey> GetSurvey() const;`
  - `FTransform GetStartGridTransform() const;`
  - `bool TraceGround(FHitResult& Hit, const FVector& Start, double Length) const;`（仅当 `Survey->bHasFlatFallbackGround == true` 时启用平盒 `Ground` 回落；Spa 下直接走全覆盖 3D `LandscapeMesh` 碰撞）。
  - 既有静态方法 `ATourTrack::BuildCenterline(OutPoints)` 与 `ProjectOnCircuit(...)` 保留作为**默认银石兼容重载**，同时新增带 `ETourCircuitId` 参数的显式重载，确保全部 81+ 既有单测无需大改即可编译通过。

#### 2.2.4 `FTourTiles`（960 Hz 物理线程安全升级）与 `FRoute` 3D 升级

1. **`TourDrive::FRoute`（`Source/UnrealTour/TourRoute.h`）**：
   - 保留既有 `Points`（`FVector2D`）与 `Stations`（`double`）零改动语义，新增并行数组 `TArray<double> ElevationsCm;`、`TArray<double> Grades;`、`TArray<double> CambersRad;` 与可选 `TSharedPtr<const TourCircuit::FTourCircuitSurvey> Survey;`。
   - 新增方法：`double ElevationAt(double AlongCm) const;`、`double GradeAt(double AlongCm) const;`、`double CamberAt(double AlongCm) const;`、`double HalfWidthAtEdge(int32 Edge) const;`。
   - `Init(const TArray<FVector>& Samples, double Width)` 自动保留 `Sample.Z` 并计算平滑纵坡 `Grade`，旧调用者零改动即获 3D 高程能力！
2. **`FTourTiles`（`Source/UnrealTour/Vehicle/Physics/TourContactSim.cpp`）**：
   - 持有 `TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey;`（从 `ATourTrack::GetSurvey()` 获取，构建后永不变更）。
   - `Width(Edge)`、`KerbAt(...)`、`bHasFlatFallbackGround`、`GroundFallbackBoundsCm` 全部读取 `Survey`，彻底消除 960 Hz 回调对静态银石 `FLayout` 的任何引用。
   - 对 3D 起伏赛道（Spa），在 `FTourTiles` 构造时同步构建轻量 2D 粗网格高程兜底表（`FGridElevationFallback`，例如 8 m 步距、约 400×300 × 4 B ≈ 480 KB），当车轮冲出 `LandscapeMesh` 极边缘时仍返回连续 3D 地形高度而非 `-0.05 m`！

---

## 3. 资产、材质与 Python 工具链命名空间隔离规范

核心铁律：**银石现有全部资产路径与脚本路径保持 100% 原地不动，零重命名、零 `.uasset` 重导、零回归风险。**

### 3.1 `Content/` 目录命名空间契约

```text
Content/
├── Silverstone/                       # [锁定不动] 银石现有二进制场馆与清单
│   ├── Venue.bin
│   └── VenueNanite.manifest
├── Spa/                               # [新增] Spa 二进制场馆、Nanite 清单与 3D 地形网格
│   ├── Venue.bin                      # 统一格式 v2026（含每层 SemanticRole，消除硬编码层 ID）
│   ├── VenueNanite.manifest           # 由通用 CookCircuitNaniteCommandlet 生成
│   └── TerrainFallback.bin            # 8 m 步距 3D 地形兜底高程（供 FTourTiles 物理线程加载）
└── Track/
    ├── Common/                        # [新建逻辑共享层；既有 /Game/Track/SM_* 与 P0 2K 贴图保留原位供双赛道共用]
    │   ├── Textures/                  # 通用 2K PBR 地表（骨料法线、泥土、混凝土缝、磨损遮罩）
    │   ├── Furniture/                 # 共享 FIA 微设施（刹车牌、LED 旗语板、维修区墙架、轮胎串）
    │   └── Foliage/                   # 共享 3D Nanite 植被（SM_AlpineFir、新增 SM_ArdennesSpruce 挪威云杉）
    ├── Silverstone/                   # [锁定不动] 银石专属材质/贴图/Nanite 分块/风化
    │   ├── M_Venue.uasset / M_Wire.uasset
    │   ├── T_SS_*.uasset
    │   └── Nanite/SM_Venue*.uasset
    └── Spa/                           # [新增] Spa 全隔离资产命名空间
        ├── Materials/
        │   ├── M_SpaCircuit.uasset    # 或 MI_SpaCircuit（基于 P0 M_Circuit 主材质，切换深灰比利时沥青 + 红黄路肩）
        │   ├── M_SpaVerge.uasset      # 阿登深绿冷调草坪 + 2K Height-Lerp + 苔藓页岩坡面
        │   ├── M_SpaVenue.uasset      # 双平面抗涂抹场馆主材质（支持 Nanite + Lumen Surface Cache）
        │   ├── M_SpaWire.uasset       # 遮罩铁丝安全网
        │   └── M_SpaWeathering.uasset # Spa 刹车胎印/橡胶/砂石拖带/红黄路肩擦痕
        ├── Textures/                  # 2K PBR 贴图集（T_Spa_Asphalt_* / T_Spa_Gravel_* / T_Spa_Turf_* / T_Spa_GroundMask_2K）
        ├── Buildings/                 # 标志性地标（SM_SpaF1PitComplex / SM_SpaEndurancePits / SM_SpaEauRougeStand / SM_SpaRaidillonChalet / SM_SpaLaSourceStand）
        ├── Props/                     # Spa 专属护墙涂装、制动距离牌（150/100/50m）、红黄路肩端头、维修区龙门
        └── Nanite/                    # 离线烘焙的 600 m 空间分块 Nanite 场馆与护栏（SM_SpaVenue*.uasset）
```

### 3.2 `Tools/Track/` Python 与 Commandlet 工具链命名空间

- **银石脚本保持原路径不动**：`Tools/Track/BuildSilverstone*.py`、`ImportSilverstone*.py`、`RefineSilverstoneCorners.py`、`CookSilverstoneNanite.py`、`BuildTrackPBRTextures.py`、`CreateTrackMaterials.py` 全部维持兼容。
- **Spa 脚本独立置于 `Tools/Track/Spa/`**：
  - `Tools/Track/Spa/BuildSpaSurvey.py`：生成 `Source/UnrealTour/Track/SpaSurvey.inl`（3,502 行 7 列 3D 实测断面，含 FIA 19 弯站位、半径、宽度、102.2 m 高程曲线、Eau Rouge 垂直曲率 $C^2$ 光滑约束与弯道倾角）并输出验证报告与高程纵断面图。
  - `Tools/Track/Spa/BuildSpaVenue.py`：Blender 无头脚本生成 Spa 完整场馆建筑、F1/耐力维修区、Eau Rouge/La Source 看台、安全围网、Armco 与轮胎墙，导出 `Content/Spa/Venue.bin`（格式 v2026，每层直接携带 `EVenueLayerRole` 字节，零硬编码 ID）。
  - `Tools/Track/Spa/BuildSpaPBRTextures.py`：生成/定制 2K 比利时深色沥青、阿登冷调草坪、页岩碎石、红黄路肩漆与 2K `GroundMask` 贴图集（复用 `BuildTrackPBRTextures.py` 数学管线）。
  - `Tools/Track/Spa/BuildSpaFurniture.py`：生成 Spa FIA 微设施（制动牌、LED 裁判灯、维修区墙架、阿登松林 `SM_ArdennesSpruce`）。
  - `Tools/Track/Spa/ImportSpaAssets.py`：UE 无头 Python 导入所有 Spa 贴图、材质实例与 Nanite 静态网格至 `/Game/Track/Spa/...`。
  - `Tools/Track/Spa/BuildSpaTerrain.py`：Stage 5 离线生成近场 Nanite 阿登岩石切坡、排水沟与远景谷地地形分块。
- **离线 Nanite 烘焙 Commandlet 通用化**：
  - 将 `CookSilverstoneNanite.cpp` 的核心分块/Nanite 烘焙逻辑抽为 `CookCircuitNanite.cpp`（支持 `-Track=Silverstone|Spa` 参数），并保留 `UCookSilverstoneNaniteCommandlet` 转发调用，确保现有 `Tools/Track/CookSilverstoneNanite.py` 100% 零改动通过。

---

## 4. 运行时切换契约、UI 入口与 CLI/CI 门禁设计

### 4.1 一站式主菜单 -> 运行时切换数据流

```mermaid
flowchart LR
    A["Main Menu Circuit Selector\n(Home 快捷箭头 / Circuit 专属页)"] -->|写入 TrackId| B["TourMenu::FMenuState\n(Saved/Config/MainMenu.ini)"]
    B -->|实时预览切换| C["ATourDriver::EnsureActiveTrack(Id)\n重建 ATourTrack + FTourLookDev"]
    C --> D["ATourMenuStage\n切换 Descriptor.ShowcaseCameras\n更新 3D 沙盘 + DiagramPoints(Id)"]
    B -->|点击 START DRIVE / RACE / SPECTATE| E["ATourDriver::StartDriveFromMenu()"]
    E --> F["InitDrive()\nRoute(3D) -> FTourTiles(960Hz)\nGridTransform(3D) -> Racer -> HUD Minimap"]
```

1. **配置持久化与优先级（严格沿用现有 `TourMenu` 规范）**：
   - 优先级：`Config/DefaultMenu.ini`（默认 `Track=silverstone-2024-gp`） < `Saved/Config/MainMenu.ini`（玩家上次选择） < CLI（`-TourTrack=` / `-Track=`）。
   - 自动化测试模式（`-TourSmoke`, `-TourAI`, `-TourLapTest`, `-TourProbe`, `-TourIgnoreUserSettings`）**自动忽略 `MainMenu.ini`**，仅认默认值 + 显式 CLI，确保 CI 100% 确定性。
2. **运行时赛道热切换契约（`ATourDriver::EnsureActiveTrack`）**：
   - 当主菜单用户在 Home 或 Circuit 页切换赛道（Silverstone ↔ Spa）或从菜单启动驾驶时，检查 `Circuit && Circuit->GetTrackId() == TargetId`：
     - **一致**：零开销跳过（当前已加载）。
     - **不一致**：
       1. 停止当前 `ContactSim` / `DestroyGridParticipants()`（如存在）；
       2. 销毁旧 `ATourTrack`（`Circuit->Destroy()`）并触发组件反注册；
       3. `GetWorld()->SpawnActorDeferred<ATourTrack>()` -> `NewTrack->SetTrackId(TargetId)` -> `FinishSpawning(FTransform::Identity)`；
       4. 由 `ATourTrack::PostInitializeComponents()` 自动应用目标赛道的 `FTourLookDev::ConfigureWorldAtmosphere(World, Components, Descriptor.Atmosphere)`；
       5. 通知 `MenuStage->ApplyState(Menu)` 刷新 `ShowcaseCameras` 与 `TourCircuitDiagram::DiagramPoints(TargetId)`；
       6. 开跑进入 `InitDrive()` 时，由新 `Circuit->GetSurvey()` 初始化 `Route`、`FTourTiles`（新 960 Hz 三角面片树）、`Lap`、`FTourTelemetry::ConfigureSectorFractions(...)`、`GridOrigin/ComputeGridTransform`（3D 坡面姿态）、`Racer`（新赛道赛车线与坡度速度规划）与 `TourDisplayMinimap`。
   - **主菜单展厅隔离保障**：`ATourMenuStage::MapOriginX = 600000.`（6,000 m）。Spa 中心化于世界原点 `(0, 0)` 后水平包络约 `[-1600 m, +1600 m] × [-1300 m, +1300 m]`，即便叠加 2.5 km 远景阿登群山，距展厅仍有 **> 1.9 km** 净空，且 Home/Garage 页通过 `Circuit->SetTrackRenderingVisible(false)` 关闭赛道渲染，零性能串扰、零几何穿插。

### 4.2 CLI 与 CI 脚本切换契约

- **游戏与编辑器统一 CLI 开关**：
  - `-TourTrack=Silverstone` / `-TourTrack=silverstone-2024-gp`（默认）
  - `-TourTrack=Spa` / `-TourTrack=spa-francorchamps-gp`
  - 兼容短别名 `-Track=Silverstone|Spa`（`TourTrackRegistry::SelectedFromCommandLine()` 统一解析，`-TourTrack=` 优先）。
- **`CheckFast.cmd` 扩展**（Stage 0.5 落地）：
  - 新增可选参数 `-Track=Silverstone|Spa`（默认 `Silverstone`）。
  - `-Track=Spa` 时自动将 `-TourTrack=Spa` 透传给 `-WithSmoke`、`-WithGT3Lap`、`-WithSU7`，且日志文件名带赛道后缀（如 `CheckFast_Lap_GT3_Spa.log`），避免覆盖银石日志。
- **`Check.cmd` 保护策略**：
  - 无参数运行 `Check.cmd` **100% 维持银石既有全套门禁（0 修改既有行为）**；
  - Stage 5 新增可选 `Check.cmd -Track=Spa`（及 `-Track=All` 双赛道总验收）路径，独立校验 Spa 全套 Automation + Smoke + Probe + LapTest + GT3/SU7 2-lap AutoDrive，严格复用 `Tools\WithGpuLock.ps1`。

---

## 5. 跨团队所有权边界与 Stage 0.5（`infra` 前置脚手架 PR）决议

### 5.1 七大部门数据与文件所有权边界

| 部门 | 独占 / 主导所有权 | 消费的共享契约 | 严禁擅改边界 |
| :--- | :--- | :--- | :--- |
| **`infra`** | `TourCircuitSurvey.h/.cpp`、`TourTrackRegistry.h/.cpp`、`ATourTrack` 调度外壳、`TourMode` 热切换、`TourRoute.h` 3D 扩展、`FTourTiles` 快照接入、`Check.cmd` / `CheckFast.cmd` `-Track=`、Stage 5 E2E 验收脚本 | 所有子系统注册接口 | 不手写具体赛道美术资产与 AI 赛道精调参数 |
| **`track`** | `SilverstoneCircuitBuilder.*`、`SpaSurvey.inl`、`SpaCircuitBuilder.*`、`CircuitRoad/Verge/Venue/Scenery/Weathering`、`CookCircuitNanite.*`、`Content/Track/Spa/*`、`Content/Spa/*`、`Tools/Track/Spa/*`、`TourBarrierTests` / `TourKerbTests` | `FTourCircuitSurvey`、`FTourTrackDescriptor`、`EVenueLayerRole` | 不破坏 `TourTrackRegistry` 公共签名、不改动银石既有资产路径 |
| **`ai`** | `TourBrakePlanner`（坡度/压缩扩展）、`TourRacingDriver`（多赛道 `Survey` 接入与 Spa 赛车线/超车区校准）、`TourRaceSession`（3D 发车格 + 通用 `TelemetryZones`）、`TourManual`、`TourRacingDriverTests` / `TourMultiCarAITests` | `FRoute`（3D Z/Grade/Camber）、`FTourCircuitSurvey` | 不硬编码赛道 ID 分支参数（一切以物理几何/坡度/宽度驱动！） |
| **`ui`** | `TourMenuModel`、`TourMenuMap`、`TourMenuStage`、`TourCircuitDiagram`、`TourSlateMenu`、`TourDisplayMinimap`、`TourDisplayTelemetry`（动态扇区）、`TourMenuTests` / `TourMenuGameTests` | `TourTrackRegistry::All()`、`FTourTrackDescriptor`、`FTourCircuitSurvey` | 不直接 `#include "Silverstone.inl"` 或硬编码赛道国名/长度文案 |
| **`physics`** | `TourContactSim`（960 Hz 接触/坡度法向力验证）、`TourHaptics`（50 mm 路肩节距）、`ForceGraphReport.py` 双赛道闭合校验 | `FTourTiles`、`FTourCircuitSurvey` | 不在物理核内添加任何赛道特判（真实物理学应自动适应银石与 Spa） |
| **`visuals`** | `TourLookDev`（支持 `FAtmospherePreset` 参数化，提供阿登午后清冽森林光照与银石暖金午后光照双预设） | `FTourTrackDescriptor::Atmosphere` | 保持银石默认预设像素级不变 |
| **`audio`** | `TourSound` / `TourAudioComponent`（按表面类型 `Asphalt/Kerb/Grass/Gravel` 与路肩节距自动响应） | `TourContactSim` 表面分类输出 | 无需赛道硬编码；仅在 Stage 5 验证 Eau Rouge 压缩胎噪与路肩轰鸣无爆音 |

### 5.2 架构决议：是否在 Stage 1 前先行合入 `infra` Stage 0.5 C++ 骨架 PR？

**强烈建议：是（YES）！在 `track` 合并完银石 P0+P1+P2 后、正式开工 Item 129（Spa Stage 1）之前，由 `infra` 优先落地一个精简、零回归的「Stage 0.5 Multi-Track Registry Scaffolding PR」。**

#### 为什么必须先做 Stage 0.5？
1. **彻底消除跨团队合并冲突**：多赛道抽象需触碰 `TourTrack.*`、`TourMode.*`、`TourContactSim.cpp`、`TourRoute.h`、`TourRacingDriver.cpp`、`TourManual.cpp`、`TourChaseCamera.cpp`、`TourDisplay.*`、`TourMenuModel.*`、`TourCircuitDiagram.*` 等 12+ 共享热点文件。若 `track` 在 Stage 1 边造 Spa 边重构骨架，将与并行中的 `ai`、`ui`、`physics` 产生大规模冲突。
2. **解耦银石与 Spa 并行交付**：骨架就位后，银石无缝迁移为 `ETourCircuitId::SilverstoneGP` 的 1 号实现，`SpaFrancorchamps` 预留干净的注册槽位与构建器接口；随后 `track`（Stage 1/3/4/5）、`ai`（Stage 2）、`ui`（Stage 2）只需各自在专属文件内实现，**零冲突插件式接入**。
3. **提前排雷 3D 高程致命陷阱**：Stage 0.5 一次性把 `FRoute` 3D 高程/纵坡、`FTourTiles` 不可变 `FTourCircuitSurvey` 快照、`OutOfWorldDropMarginCm` 相对坠落检测、3D `ComputeGridTransform`、`FTourTelemetry` 动态扇区与 `CheckFast.cmd -Track=` 全部打通，确保 `track` Stage 1 第一脚就能把车放上 102 m 起伏的 Spa 正常行驶。

#### Stage 0.5 脚手架 PR 精确范围（预计 ~650–850 LOC，1–2 小时内完成并全绿合入）
1. 新增 `Source/UnrealTour/Track/TourCircuitSurvey.h/.cpp` 与 `Source/UnrealTour/Track/TourTrackRegistry.h/.cpp`（注册 `SilverstoneGP` 完整实现；暂不向主菜单暴露未完工的 Spa，仅在 `track` Stage 1 完成后打开 `bExposedInMenu = true` 或注册 `SpaFrancorchamps`）。
2. 将 `CircuitLayout.cpp` 的银石静态数据包装为 `SilverstoneGP` 的 `FTourCircuitSurvey` 提供者，并保留旧静态调用转发（保 100% 既有单测源码兼容）。
3. 升级 `ATourTrack`（`SetTrackId` / `GetSurvey` / `bHasFlatFallbackGround` 开关）、`TourRoute.h`（保留 `Z/Grade/Camber`）、`TourContactSim.cpp`（`FTourTiles` 持有 `TSharedRef<const FTourCircuitSurvey>` + 3D 兜底网格接口）、`TourModeDrive/Race.cpp`（相对路面坠落检测 + `EnsureActiveTrack` 热切换框架）、`TourDisplay.h/.cpp`（动态扇区）、`TourMenuModel/Diagram/Stage/SlateMenu`（全面改读 `FTourTrackDescriptor`，清除银石硬编码文案）。
4. `CheckFast.cmd` 新增 `-Track=Silverstone|Spa` 支持；新增 `UnrealTour.Track.Registry` 单元测试。
5. **Stage 0.5 验收门禁**：完整未修改 `Check.cmd` 全绿（81+/81+ Automation + Smoke + Probe + LapTest + SU7 2-lap AutoDrive + GT3 Smoke），**银石零行为、零视觉、零圈速回归**。

---

## 6. Spa-Francorchamps FIA 工程参数权威规格表（7.004 km / 19 弯 / 102.2 m 落差）

### 6.1 坐标系与高程基准设计规范

- **原点与朝向约定**：
  - 世界原点 `(0, 0)` 位于 Spa 赛道水平包围盒几何中心（使赛道完全落在 `X ∈ [-1650 m, +1650 m]`、`Y ∈ [-1350 m, +1350 m]` 内，远离位于 `X = +6000 m` 的主菜单展厅）。
  - 赛道行驶方向：**顺时针（Clockwise）**；发车线（`Station = 0 m`，F1 维修区大直道，距 T1 La Source 约 265 m）坐标与切向由 `Survey->StartLineTransform` 给出，不再强迫发车线位于 `(0, -10000)`。
- **高程归一化基准（工程关键决策）**：
  - 真实海拔：最低点 **Eau Rouge 谷底 ≈ 370.0 m ASL**，最高点 **Les Combes / Malmedy ≈ 472.2 m ASL**，总落差 **`102.2 m`**；F1 发车线 ≈ **406.0 m ASL**。
  - **引擎世界高程归一化**：令 **Eau Rouge 谷底 = `Z = 0.0 m`（`0 cm`）**，则全赛道高程严格落在 **`Z ∈ [0.0 m, +102.2 m]`**（`[0 cm, +10220 cm]`），F1 发车线位于 **`Z = +36.0 m`（`+3600 cm`）**。
  - **三大优势**：(1) 全程无负 `Z`，与 UE `ExponentialHeightFog` 谷底薄雾高度衰减天然契合（清晨/午后阿登低谷薄雾自然聚在 Eau Rouge 与 Stavelot 溪谷）；(2) 避免远距负高程引起的浮点与阴影偏移；(3) 配合相对路面坠落阈值 `RoadZ - 6.0 m`，永不误触发出界重置。
- **3 个 FIA 官方计时扇区**：
  - **Sector 1**：`0 m → 2,210 m`（**31.55%**，`Bin 189 / 600`）——F1 直道 → T1 La Source → 耐力维修区下坡 → Eau Rouge → Raidillon → Kemmel 直道末端（Les Combes 刹车区前）。
  - **Sector 2**：`2,210 m → 5,180 m`（**42.40%**，`Bin 444 / 600`）——Les Combes → Malmedy → Bruxelles → Speaker's Corner → Pouhon → Fagnes → Campus → Stavelot。
  - **Sector 3**：`5,180 m → 7,004 m`（**26.05%**，`Bin 600 / 600`）——Paul Frère → Blanchimont 1 & 2 → Bus Stop 减速弯 → 冲线。

### 6.2 全场 19 弯 FIA 工程参数表（供 Stage 1 `BuildSpaSurvey.py` 直接编码）

> 注：半径为路面中心线近似几何半径；**标注 ★ 为全场仅有的 2 处低速弯**，其余 17 弯均为中高速流畅弯或全油门高速弯。采样步距 `2.0 m`（共 **3,502** 行，闭合弧长误差 `< ±1.0 m`）。

| 弯号 | 官方弯名 | 站位区间 (m) | 方向 | 弯型 / GT3 过弯参考速 | 中心线最小半径 (m) | 路宽 (m) | 高程 Z (m) | 纵坡 (%) | 横坡倾角 (°) | 路肩规格 & 缓冲区类型 |
| :--- | :--- | :--- | :---: | :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| **T1 ★** | **La Source** | 235 – 325 | R | **低速发卡弯** (~62–72 km/h) | 18 | 14.5 | 38.5 → 35.0 | -3.5% | +2.0° | 红黄 50 mm 路肩；外侧宽沥青缓冲区 + 轮胎墙（2022 翻新砂石过渡） |
| **T2** | **Eau Rouge (左折)** | 785 – 845 | L | **高速谷底压缩** (~240–255 km/h) | 95 | 13.0 | 2.5 → 0.0 | -10% → +4% | +3.0° | 内侧低轮廓安全路肩（防高车速弹跳）；外侧宽沥青 + 防护栏 |
| **T3** | **Raidillon (右爬)** | 855 – 965 | R | **高速盲顶爬坡** (~235–250 km/h) | 105 | 13.0 | 0.0 → 26.0 | **+14% → +18%** | +2.5° | 标志性红黄路肩；2022 加宽左外侧碎石+沥青缓冲区、上方红顶看台 |
| **T4** | **Raidillon Exit (左顶)** | 980 – 1,095 | L | **高速出坡全油** (~245–265 km/h) | 130 | 12.5 | 28.0 → 44.5 | +12% → +6% | +1.5° | 外侧宽红黄出弯路肩 + 绿漆防切区；接 850 m Kemmel 爬坡直道 |
| **T5** | **Les Combes (右入)** | 2,185 – 2,265 | R | **中高速重刹** (~125–140 km/h) | 42 | 12.0 | 98.5 → 101.0 | +3.0% | +2.0° | 红黄 50 mm 路肩；左外侧大片沥青+砂石缓冲区（超车决胜区） |
| **T6** | **Les Combes (左中)** | 2,280 – 2,360 | L | **中速 S 衔接** (~120–135 km/h) | 46 | 11.5 | 101.5 → 102.2 | +0.5% | +1.5° | 双侧红黄 50 mm 锯齿路肩；内侧防切草带 |
| **T7** | **Malmedy (右出)** | 2,400 – 2,520 | R | **中高速释放** (~155–175 km/h) | 72 | 12.0 | 102.0 → 98.0 | -3.5% | +2.0° | 外侧长红黄路肩 + 砂石带；开始长段下坡 |
| **T8** | **Bruxelles (Rivage)** | 2,795 – 2,970 | R | **中低速下坡 180°** (~95–110 km/h) | 38 | 13.0 | 84.0 → 73.5 | **-7.5%** | +3.5° | 宽内侧红黄路肩；外侧大型深砂石池 + 2022 扩建安全带 |
| **T9** | **Speaker's Corner (No Name)** | 3,130 – 3,240 | L | **中高速下坡左弯** (~155–170 km/h) | 68 | 12.0 | 67.0 → 61.0 | -5.5% | +2.0° | 内外侧红黄路肩；外侧砂石缓冲区 |
| **T10** | **Pouhon 1 (入口)** | 3,610 – 3,735 | L | **极速双弯心左弯** (~200–218 km/h) | 105 | 13.0 | 44.0 → 37.5 | -5.0% | +3.0° | 内侧红黄 50 mm 路肩；标志性外侧巨幅沥青+蓝红缓冲区+砂石 |
| **T11** | **Pouhon 2 (出弯)** | 3,750 – 3,890 | L | **高速二次收紧** (~190–210 km/h) | 98 | 13.0 | 37.0 → 34.0 | -2.5% | +2.5° | 长出弯红黄路肩 + 宽阔柏油/砂石双重缓冲 |
| **T12** | **Fagnes 1 (右)** | 4,295 – 4,385 | R | **中高速右左弯** (~140–155 km/h) | 52 | 12.0 | 32.0 → 30.0 | -2.0% | +2.0° | 红黄路肩；外侧砂石缓冲区 |
| **T13** | **Fagnes 2 (左)** | 4,405 – 4,515 | L | **中高速流畅衔接** (~145–160 km/h) | 58 | 12.0 | 30.0 → 27.5 | -2.0% | +2.0° | 红黄路肩；外侧沥青+草坪过渡 |
| **T14** | **Campus (Stavelot 1)** | 4,760 – 4,870 | R | **中高速右弯** (~135–150 km/h) | 50 | 12.0 | 20.5 → 18.0 | -2.5% | +2.5° | 红黄 50 mm 路肩；外侧砂石池 + 轮胎墙 |
| **T15** | **Stavelot 2 (Paul Frère 入)** | 4,940 – 5,115 | R | **高速全油右弯** (~205–225 km/h) | 115 | 12.5 | 18.0 → 16.5 | -0.8% | +2.0° | 外侧长出弯红黄路肩，决定整条 Blanchimont 尾速 |
| **T16** | **Blanchimont 1** | 5,690 – 5,860 | L | **极速全油左折** (~255–272 km/h) | 210 | 12.5 | 21.0 → 24.5 | +2.0% | +2.0° | 低侵入红黄路肩；外侧宽沥青缓冲 + 高墙 |
| **T17** | **Blanchimont 2** | 5,950 – 6,160 | L | **极速全油左弯** (~255–270 km/h) | 165 | 12.5 | 25.5 → 29.0 | +1.8% | +2.5° | 外侧长出弯红黄路肩 + 2022 扩建砂石与柏油缓冲，紧接 Bus Stop 重刹 |
| **T18 ★** | **Bus Stop (右入)** | 6,625 – 6,685 | R | **低速重刹减速弯** (~68–78 km/h) | 22 | 13.5 | 33.0 → 33.8 | +1.5% | +1.0° | 高对比红黄 50 mm 路肩 + 内侧防切区；右侧维修区入口分岔 |
| **T19 ★** | **Bus Stop (左出)** | 6,695 – 6,760 | L | **低速出弯加速** (~72–85 km/h) | 24 | 14.0 | 33.8 → 34.8 | +1.8% | +1.0° | 外侧宽出弯路肩 + 绿漆缓冲区，冲刺 244 m 过终点线 |

### 6.3 Eau Rouge / Raidillon 垂直曲率物理安全约束（防止 GT3 托底/悬架离地）

- 实车 GT3 前铲离地间隙仅 `~55–70 mm`，在 Eau Rouge 谷底（`Station ≈ 810 m`）时速达 `250 km/h`（`69.4 m/s`）时，垂向向心过载为 $a_z = v^2 / R_v$：
  - 若垂直凹弧曲率半径 $R_v < 200\text{ m}$，将产生 $> 2.4\text{ g}$ 额外压缩，使单轮法向载荷瞬时翻倍并在顶坡失重；
  - **硬性几何约束**：`BuildSpaSurvey.py` 必须用 $C^2$ 三次周期样条（Periodic Cubic Spline）平滑高程曲线，强制保证：
    1. Eau Rouge 谷底最小凹弧半径 **$R_{v,\text{valley}} \ge 280\text{ m}$**（在 250 km/h 下约 `+1.75 g` 真实压缩感，既还原标志性压头/方向盘变沉体验，又严格不打穿 GT3 悬架限位与前铲地板）；
    2. Raidillon 顶坡最小凸弧半径 **$R_{v,\text{crest}} \ge 320\text{ m}$**（在 245 km/h 下卸载约 `-1.45 g` 留有充足气动下压力余量，确保 **4 轮接地 `Contacts == 4`、`LostContactFrames == 0`**）；
    3. 任意相邻 2 m 断面的坡度变化 $|\Delta \text{Grade}| \le 0.006$，全线法线 $N_z \ge 0.96$，消除任何多边形折棱导致的 960 Hz 轮胎冲击尖峰。

---

## 7. Spa-Francorchamps 分阶段实施总计划（Stages 1–5 / Items 129–133）

```mermaid
flowchart LR
    S0["Stage 0 (Item 128)\ninfra: 本 RFC"] --> S05["Stage 0.5\ninfra: C++ Registry 骨架 PR\n(Check.cmd 银石零回归)"]
    S05 --> S1["Stage 1 (Item 129)\ntrack: Spa 7.004 km 3D 几何\n+ 102 m 落差 + 路肩/护墙碰撞"]
    S1 --> S2A["Stage 2-AI (Item 130)\nai: 坡度耦合规划 + Spa 赛车线\n+ GT3/SU7 2-lap 零碰撞基线"]
    S1 --> S2U["Stage 2-UI (Item 130)\nui: 主菜单双赛道选择器\n+ 动态小地图 + 实景机位"]
    S1 --> S3["Stage 3 (Item 131)\ntrack: Visuals P0 抗涂抹 2K PBR\n+ 红黄路肩 + 阿登草坪/光照"]
    S3 --> S4["Stage 4 (Item 132)\ntrack: Details P1 风化胎印\n+ FIA 微设施 + 标志看台 + 3D 松林"]
    S2A --> S5["Stage 5 (Item 133)\ntrack + infra: Terrain P2 近场 Nanite 岩坡\n+ 双赛道 E2E 验收 (G1-G8)"]
    S2U --> S5
    S4 --> S5
```

> **并行提速优势**：一旦 Stage 1（可驾驶 3D 物理核心）落地，**Stage 2（`ai` + `ui`）与 Stage 3（`track` Visuals P0）可以完全并行推进**，大幅压缩整体夜间自主交付周期。

---

### Stage 1（`track`，Item 129）：Spa FIA 7.004 km 3D 几何、102 m 高程与零穿透可驾驶核心

- **前置依赖**：Stage 0.5 `infra` Registry 骨架合入 `main`。
- **核心交付物**：
  1. `Tools/Track/Spa/BuildSpaSurvey.py` + 生成 `Source/UnrealTour/Track/SpaSurvey.inl`（3,502 行 7 列 3D 断面），内建自动化几何自检脚本（闭合误差 `< 1.0 m`、19 弯最小半径校验、Eau Rouge $R_{v,\text{valley}} \ge 280\text{ m}$ / Raidillon $R_{v,\text{crest}} \ge 320\text{ m}$、无自交检测）。
  2. `Source/UnrealTour/Track/SpaCircuitBuilder.h/.cpp`：
     - 复用 `CircuitRoad.cpp` 参数化铺路器（支持 3D 路面法线 `RoadUp`、横坡 `CamberRad`、红黄 50 mm FIA 锯齿路肩、Eau Rouge 低轮廓安全路肩、La Source 3D 坡面发车格）；
     - 构建全覆盖 3D 可驾驶路面 + 柏油/砂石缓冲区 + 外延草坪碰撞网格（写入 `LandscapeMesh` 碰撞段，同时关闭 `Ground` 平面盒体碰撞）；
     - 构建全封闭 3D Armco 护栏（`Guardrails`）、弯道外侧橡胶轮胎墙（`TyreBarriers`）及 F1/耐力维修区隔离墙（贴合 3D 路面高程，零悬空、零路面侵入）；
     - 生成 `Content/Spa/TerrainFallback.bin`（8 m 步距 3D 高程兜底网格供 `FTourTiles` 加载）。
  3. 单元测试扩展（`Source/UnrealTour/Track/TourSpaTests.cpp`）：
     - `UnrealTour.Track.SpaCircuit`：校验 7,004 ± 5 m 全长、19 弯数量、102.2 ± 2 m 落差、Eau Rouge 垂向曲率约束、全线 `ProjectOnCircuit` 内外边界精度与路面法线连续性；
     - `UnrealTour.Track.SpaBarrierCollisions`：复刻银石 `BarrierCollisions` 标准——GT3 质量动体以高速斜撞 La Source / Eau Rouge / Les Combes / Pouhon / Blanchimont 护栏与轮胎墙，验证 **0 穿透、轮胎墙吸能 > 95%、零赛道内侵入**；
     - `UnrealTour.Track.SpaKerbsAndGrass`：复刻银石 `KerbsAndGrass` 标准——实测 Eau Rouge、Pouhon、Les Combes、Bus Stop 3D 路肩高度/锯齿截面与 4 轮连续贴地，**0 失地帧（`LostContactFrames == 0`）**。
- **阶段验收门禁**：
  - `Build.cmd` 0 错 0 警；
  - `CheckFast.cmd -ExistingBuild -Domain=Track -Track=Spa -WithSmoke` 全绿；
  - 银石 `UnrealTour.Track.Circuit / BarrierCollisions / KerbsAndGrass` 零回归。

---

### Stage 2（`ai` + `ui`，Item 130）：Spa 坡度耦合 AI 赛车线/双车基线 + 主菜单双赛道选择器与动态小地图

#### Track A：`ai` 团队交付
1. **坡度与垂直压缩耦合速度规划（`TourBrakePlanner.h/.cpp`）**：
   - 扩展 `BuildRouteBrakePlan` / `SolveSpeedProfile` 接收可选 `TArray<double> Grades`（默认全 0，银石比特级不变）与 `VerticalCurvInvM`：
     - 纵向加速/减速方程计入真实重力分量 $-mg\sin\theta$（Kemmel +7% 上坡加速修正、Bruxelles -7.5% 与 Pouhon -5% 下坡制动距离拉长）；
     - 弯道侧向极限方程计入垂直曲率有效法向载荷缩放 $N_{\text{eff}} = N_{\text{static}}\cos\theta + m v^2 \kappa_z + F_{\text{down}}$（Eau Rouge 谷底增强附着力，Raidillon 盲顶保守留余量，严禁失重漂移出界）。
2. **多赛道 AI 接入与遥测解耦（`TourRacingDriver.cpp` / `TourRaceSession.cpp` / `TourManual.cpp`）**：
   - `BuildCircuitInputs` 直接消费 `Route.Survey` 的真实每点宽度与 19 弯路肩包络，支持任意采样数；
   - `TourRaceSession::ComputeGridTransform` 升级为调用 `Survey->TransformAtStationCm(...)`，使 8 车交错发车格精确贴合 Spa 发车直道 3D 坡面（含 Pitch/Roll）；
   - `FCarTelemetryStats` 改为依据 `Descriptor.TelemetryZones[3]`（Spa：La Source、Les Combes、Bus Stop）记录重刹点与弯心最低速；
   - 校准 Spa 超车/防守窗口（Kemmel 直道尾流抽头攻 Les Combes、Blanchimont 尾流攻 Bus Stop）。
3. **AI 单元测试与双车 2 圈基线**：
   - 扩展 `UnrealTour.Drive.RacingPlan`、`UnrealTour.Drive.RacingAI`、`UnrealTour.Drive.MultiCarAI` 覆盖 `SpaFrancorchamps`；
   - 实跑验收：
     - **GT3 2-lap AutoDrive (`-TourTrack=Spa -TourCar=GT3 -TourAI -TourAILaps=2`)**：PASS，0 撞墙、0 失地帧、0 圈速作废、`MaxDeviation < 5.5 m`，飞驰圈目标 **2:15–2:23**（对标真实 GT3 24h Spa 2:16–2:20）；
     - **SU7 Ultra 2-lap AutoDrive (`-TourTrack=Spa -TourAI -TourAILaps=2`)**：PASS，0 撞墙、0 失地帧、0 圈速作废；
     - **4 车 AI Spectate 2-lap (`-TourTrack=Spa -TourCar=GT3 -TourSpectate -TourAICount=4 -TourAILaps=2`)**：PASS，0 严重车碰、0 撞墙、Kemmel/Bus Stop 产生真实超车缠斗。

#### Track B：`ui` 团队交付
1. **主菜单一站式双赛道选择器（`TourMenuModel.cpp` / `TourSlateMenu.cpp` / `TourSlate.cpp`）**：
   - `TourMenu::Tracks()` 正式开放 `Silverstone Circuit` 与 `Circuit de Spa-Francorchamps` 两张完整赛道卡；
   - Home 页底栏赛道卡片与 Circuit 专属页均支持左右箭头 / 点击卡片 / `Q`/`E` / `LB`/`RB` 一键切换，动态展示：
     - 国别与赛制标签（`GREAT BRITAIN / GRAND PRIX` vs `BELGIUM / FIA 24H GP`）；
     - 真实参数条（`5.891 KM / 18 TURNS / 3 SECTORS` vs `7.004 KM / 19 TURNS / 102 M ELEV`）；
     - Circuit Guide（Tab）展示 19 弯简介与海拔落差概要。
2. **实时 3D 赛道预览与动态小地图（`TourMenuStage.cpp` / `TourMenuMap.cpp` / `TourCircuitDiagram.cpp` / `TourDisplayMinimap.cpp` / `TourDisplayTelemetry.cpp`）**：
   - 切换赛道时调用 `ATourDriver::EnsureActiveTrack(...)` 热更新 3D 赛道、天空光照与 3 组 Spa 专属实景机位（`Orbit`：Eau Rouge / Raidillon 仰拍大纵深、`TopDown`：阿登全景航拍、`Cinematic`：Pouhon / Blanchimont 贴地高速掠影）；
   - `TourMenuMap` 为 Spa 启用 `bUseRealElevationInDiorama = true`，按真实 102 m 落差渲染 3D 地形沙盘；
   - `TourCircuitDiagram::DiagramPoints(TrackId)` 与 `TourDisplayMinimap` 动态绘制 Spa 精确轮廓，并按 FIA 真实比例（`31.6% / 74.0%`）高亮 Sector 1/2/3 与全部赛车实时圆点。
3. **UI 自动化测试与截图**：
   - 扩展 `UnrealTour.Menu.Registry / State / Map / Config` 与 `Menu.Flow` 覆盖双赛道切换、持久化和来回往返进出驾驶；
   - 输出 `Docs/UI/SpaSelector/` 实拍对比图（Home 选 Spa、Circuit 页 3 视角、赛中小地图 16:9 & 16:10）。

---

### Stage 3（`track`，Item 131 — Visuals P0）：抗涂抹 2K PBR 地表、红黄 FIA 路肩、碎石与阿登草坪 Height-Lerp

完全对标 `orca/track` 银石 P0（`d187d05`）已验证的 3A 抗涂抹技术栈，彻底杜绝任何 `64×64` 噪声涂抹：

1. **2K PBR 贴图集与材质栈（`Tools/Track/Spa/BuildSpaPBRTextures.py` + `ImportSpaAssets.py`）**：
   - **比利时深色骨料沥青（`M_SpaCircuit` / `MI_SpaCircuit`）**：2K 真实 SMA 粗骨料反照率/法线/粗糙度贴图（有效密度 $\ge 256\text{ px/m}$），叠加宏观沥青补丁变化、轮胎橡胶槽光洁度对比与细微纵向排水纹理；
   - **标志性 Spa 红黄 FIA 路肩**：高饱和耐候红（`#B81814`）与比利时黄（`#D99B08`）油漆剥落磨损遮罩、混凝土锯齿沟槽 AO、路肩外缘混凝土排水沟；
   - **砂石缓冲区（`T_Spa_Gravel_2K_*`）**：世界空间对齐（消除 UV 扇形拉伸）、耙纹法线深度 + 卵石高度图，覆盖 La Source、Les Combes、Bruxelles、Pouhon、Stavelot；
   - **阿登冷调草坪与 2K `GroundMask` Height-Lerp（`M_SpaVerge`）**：将 `FVenueGroundMask` 导出为 2K 运行时/烘焙纹理 `T_Spa_GroundMask_2K`（替代低分辨率顶点插值），驱动草坪 ↔ 湿润阿登腐殖土 ↔ 砂石/沥青边缘的 10 cm 级锐利 Height-Lerp 过渡，**零绒布涂抹**；
   - **场馆双平面抗涂抹材质（`M_SpaVenue`）**：为大面积护墙、混凝土基座与看台提供世界空间双平面微观法线/粗糙度细节，消除低清底图拉丝。
2. **阿登森林专属大气光照预设（联合 `visuals` 在 `TourLookDev` 配置）**：
   - 相对银石暖金英伦午后，Spa 采用**阿登高原清冽微凉午后光**（太阳高度角 `28°`、方位角 `152°` 使 Eau Rouge 坡面与看台形成强烈立体明暗塑形、略高的低谷空气透视薄雾凸显 102 m 山谷层次）。
3. **Stage 3 门禁**：
   - 4K Epic（3840×2160 `Scalability 3`）实测 **avg FPS ≥ 65 FPS**；
   - 产出 10 机位 Before/After 高清对比板 `Docs/TrackUpgrade/Spa/p0-anti-smearing-before-after.jpg`；
   - `CheckFast.cmd -ExistingBuild -Domain=Track -Track=Spa -WithSmoke` 全绿。

---

### Stage 4（`track`，Item 132 — Details P1）：风化胎印、FIA 微设施、标志性看台与阿登 3D 松林带

完全对标 `orca/track` 银石 P1（`9312f96`）的细节密度与零碰撞性能预算：

1. **数据驱动表面风化贴花网格（扩展 `CircuitWeathering` 支持 Spa 配置）**：
   - **不对称重刹抱死胎印**：重点铺设在 T1 La Source、T5 Les Combes、T8 Bruxelles、T14 Campus 与 T18 Bus Stop 重刹区；
   - **19 弯弯心红黄路肩黑色橡胶擦痕** + **Eau Rouge/Raidillon 谷底高速深色橡胶走线**；
   - **砂石拖带痕迹**：Bruxelles、Pouhon、Stavelot 出弯砂石带边缘的碎石粉尘溢出轨迹；
   - **双维修区油污与碳粉污染**：F1 维修区（La Source 前）与 Endurance 维修区（La Source 后至 Eau Rouge 前下坡）；
   - **FIA 防滑缓冲区涂装**：Les Combes、Pouhon、Bus Stop 外侧红/黄/蓝比利时配色反滑斜纹涂装。
2. **Nanite ISM FIA 微设施（`Tools/Track/Spa/BuildSpaFurniture.py`）**：
   - 150 m / 100 m / 50 m 泡沫制动距离牌（沿用 `SpawnKnockableStaticProps` 可撞飞刚体）；
   - 橡胶传送带护墙贴面、护栏顶端 FIA 彩色 LED 裁判电子旗语板、维修区墙指挥台（Pit Wall Stands）、龙门计时架与电视转播吊臂；
   - 护栏外侧 3D 路边无缝草簇（沿用 `ScatterTracksideGrass` 3D 地形贴合升级版，近景 3D 草与中远景 `M_SpaVerge` 无缝渐变消融）。
3. **Spa 标志性建筑与阿登 3D 针叶林墙（100% 真 3D Nanite，0 张 2D 纸片树）**：
   - **标志性地标（离线烘焙至 `/Game/Track/Spa/Nanite/`，带 Lumen Surface Cache 与 MDF）**：
     - **F1 维修区大楼（现代斜顶玻璃幕墙）** + **历史红顶木构耐力维修区（Endurance Pit Complex）**；
     - **Eau Rouge / Raidillon 坡顶红顶大看台 & 经典木屋（Raidillon Chalet）**；
     - **La Source 外侧主看台 & Raidillon 计时塔**；
   - **阿登密集 3D 松林/云杉林带（`SM_ArdennesSpruce` + `SM_AlpineFir` + `SM_EnglishBeech` Nanite ISM）**：
     - 沿 Kemmel 直道两侧、Malmedy–Bruxelles 下坡、Pouhon 碗形山谷、Stavelot–Blanchimont 全油林荫隧道布置高密度 3D 针叶林墙，塑造 Spa 最具辨识度的「绿海森林赛道」视觉基因；
     - 远景树林关闭动态阴影投射（仅保留近/中景主林带静态 VSM 缓存），严守 4K 65+ FPS 预算。
4. **Stage 4 门禁**：
   - 4K Epic 实测 **avg FPS ≥ 65 FPS**（1% low ≥ 52 FPS）；
   - 产出 Before/After 对比板 `Docs/TrackUpgrade/Spa/p1-weathering-furniture-before-after.jpg`；
   - 验证所有新增地标/微设施/松林 **100% 严格位于护栏之外**，零侵入赛道与缓冲区。

---

### Stage 5（`track` + `infra`，Item 133 — Terrain P2 & 双赛道端到端验收）

1. **Near-Field Nanite 阿登地形切坡与排水沟（`track`）**：
   - 沿 Eau Rouge 右侧岩壁、Kemmel 两侧路堑、Bruxelles/Pouhon 阶梯山坡构建近场高精度 **Nanite 3D 地形与阿登页岩露头（`SM_SchistLedge` / `SM_SchistFold` 复刻升级）**，消除远景低密地形在陡坡处的锯齿折面；
   - 补齐护栏外侧混凝土排水明沟、观众草坡护堤与阿登连绵谷地远山天际线，确保航拍与 Raidillon 盲顶俯瞰 360° 无穿帮、无世界边缘断层。
2. **双赛道端到端验收与 CI 固化（`infra` 主导）**：
   - 将 `Check.cmd` 扩展为支持 `-Track=Silverstone|Spa|All`（无参数默认仍为银石）；
   - 逐项执行下节 **G1–G8 定量门禁矩阵**，生成完整双赛道验收报告 `Docs/Infra/Acceptance-MultiTrack-Spa.md` 并附 4K 性能遥测与 10 机位实拍证物。

---

## 8. Stage 5 端到端双赛道定量验收矩阵（G1–G8）

所有门禁均为 **硬性 Pass/Fail 标准，严禁事后放宽阈值**。

| 门禁 | 名称 | 定量通过标准 | 标准验证命令 / 证据 | 责任方 |
| :--- | :--- | :--- | :--- | :---: |
| **G1** | **银石零回归门禁** | 未修改的 `Check.cmd` **100% PASS**（全部发现的 81+ 自动化测试 + Smoke + Probe + LapTest + SU7 2 圈 AutoDrive）；GT3 银石 2 圈 AutoDrive PASS；银石圈速/4K FPS 相对 `f428c35` 退化 `< 1.5%` | `.\Check.cmd`<br>`.\CheckFast.cmd -ExistingBuild -WithSmoke -WithGT3Lap` | `infra` |
| **G2** | **Spa 物理与力图闭包** | `ForceGraphReport.py` 在 Spa 上 **10/10 PASS**（GT3 与 SU7 双车）；`UnrealTour.Track.SpaCircuit`、`SpaBarrierCollisions`、`SpaKerbsAndGrass`、`Track.Registry` 全部 PASS | `.\CheckFast.cmd -ExistingBuild -Domain=Track -Track=Spa`<br>`python Tools/ForceGraphReport.py --track spa` | `infra` + `physics` + `track` |
| **G3** | **Eau Rouge / Raidillon 3D 接触完整性** | 全程（含 240+ km/h 通过 Eau Rouge 谷底压缩与 Raidillon 盲顶）**`LostContactFrames == 0`**；悬架无硬限位连续打底振荡；4 轮法向载荷连续无 `NaN`/单帧负脉冲；无误判坠落重置 | GT3 & SU7 Spa 2-lap `telemetry.csv` 自动脚本断言（Eau Rouge `760–1120 m` 专项检查） | `infra` + `track` + `physics` |
| **G4** | **Spa AI 双车单圈 & 多车缠斗基线** | **GT3 Solo 2-lap**：`TOUR AI PASS laps=2`、`walls=0`、`contactLoss=0`、`maxError < 5.5 m`、飞驰圈 `135–145 s`；<br>**SU7 Solo 2-lap**：`TOUR AI PASS laps=2`、`walls=0`、`contactLoss=0`；<br>**GT3 4 车 Spectate 2-lap**：`TOUR MULTI AI PASS`、`severe=0`、`walls=0` | `.\CheckFast.cmd -ExistingBuild -Track=Spa -WithGT3Lap -WithSU7`<br>`UnrealEditor-Cmd ... -TourTrack=Spa -TourCar=GT3 -TourSpectate -TourAICount=4 -TourAILaps=2` | `ai` + `infra` |
| **G5** | **4K Epic 性能红线** | 3840×2160 Epic（`Scalability 3`）下 GT3 Spa 实跑与主菜单 Spa 3D 预览：**平均帧率 `≥ 65.0 FPS`**（帧时间 `≤ 15.38 ms`）、**`1% low ≥ 52.0 FPS`**；VSM/Nanite/Lumen 显存与帧耗不超银石基线 `+10%` | `PerfOverlay` 汇总日志（`TOUR perf overlay summary`）+ `Tools/WithGpuLock.ps1` 独占 4K 压测 | `track` + `infra` |
| **G6** | **3A 视觉与抗涂抹对等性** | 0 张 2D 纸片树（100% 3D Nanite 松林与植被）；赛道周边 PBR 纹素密度 `≥ 256 px/m`；红黄路肩/碎石/阿登草坪/地标建筑/风化胎印完整；10 大典型机位（La Source、Eau Rouge 谷底、Raidillon 顶、Kemmel、Les Combes、Bruxelles、Pouhon、Stavelot、Blanchimont、Bus Stop）实拍无穿帮/悬空/涂抹 | `Docs/TrackUpgrade/Spa/p0-*.jpg` + `p1-*.jpg` + `p2-final-10views.jpg` 视觉审图签收 | `track` + `visuals` |
| **G7** | **主菜单一站式切换 & 端到端闭环** | `UnrealTour.Menu.*` 全部 PASS；实机无崩溃完成 **`Silverstone -> 切 Spa -> 开跑 -> 返回菜单 -> 切回 Silverstone -> 开跑`** 往返闭环；小地图轮廓、3 扇区切分（31.6%/74.0%）、光照预设、`MainMenu.ini` 持久化与 `-TourTrack=` CLI 优先级全部正确 | `UnrealTour.Menu.*` + 自动化往返切换用例 `UnrealTour.Menu.MultiTrackSwitch` | `ui` + `infra` |
| **G8** | **构建卫生与双赛道 CI 契约** | `Build.cmd` **0 errors, 0 warnings**（含 Unity Build 检查）；`Check.cmd -Track=Spa` 与 `Check.cmd -Track=All` 全绿；银石资产目录 `git diff` 零非预期改动 | `.\Build.cmd` + `.\Check.cmd -ExistingBuild -Track=All` | `infra` |

---

## 附录：建议执行顺序与立即下一步

1. **立即解锁**：`track` 完成当前银石 P0 + P1 合入 `main` 与 P2 Nanite 地形后，协调器立即派发 **`infra` Stage 0.5（Multi-Track Registry C++ 骨架 PR）**；
2. **Stage 0.5 合入 `main` 后**：按顺序派发 **Item 129（Spa Stage 1，`track`）**；
3. **Stage 1 合入 `main` 后**：并行派发 **Item 130（Spa Stage 2，`ai` + `ui`）** 与 **Item 131（Spa Stage 3 Visuals P0，`track`）**，随后推进 **Item 132（Stage 4 Details P1）** 与 **Item 133（Stage 5 Terrain P2 + G1–G8 端到端双赛道验收）**。
