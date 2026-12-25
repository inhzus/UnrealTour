# Item 122 热点文件拆分

以包含 Item 101 与 Step 11B 的 `6a96ee3` 为基准。保留 `TourDisplay.h` 接口、绘制顺序、点击区域、菜单流程及自动化测试名。

## 物理测试

`Source/UnrealTour/Vehicle/Physics/` 中原有 11 个测试按领域分为六个文件，测试体原样迁移。

| 文件 | 内容 |
| --- | --- |
| `TourDriverAssistTests.cpp`（2359 → 416 行） | 驾驶辅助控制、车辆与契约 |
| `TourGT3GearboxTests.cpp` | 变速箱、滑行与换挡品质 |
| `TourGT3HandlingTests.cpp` | 转向验收、极限与瞬态 |
| `TourGT3ChassisSlickTests.cpp` | 悬架、长距离运行、限滑差速器与光头胎 |
| `TourGT3BrakingFeelTests.cpp` | 手感、稳定性与制动 |
| `TourGT3Step11Tests.cpp` | Step 11A 缺陷回归 |

`Check.cmd` 使用 `UnrealTour.` 前缀，核对 UE 报告的数量、发现清单与成功路径。少于 81 项、缺失、重复或失败均阻断。原有 51 项必测名单（含 Step 11B 两项测试）仍独立校验，防止删掉必测项后由新增项补足总数。新增编辑器测试无需修改脚本。Smoke、Probe、LapTest 和双圈 AI 门禁保持不变。客户端测试需单独使用 `-game` 运行。

## 显示层

`TourDisplay.cpp`（167 → 37 行）保留点击分发。`Menu/TourSlate.cpp`（883 → 249 行）保留 Slate 根控件、生命周期、命中区域注册和设置点击处理。其余文件位于 `Source/UnrealTour/HUD/`。

| 文件 | 职责 |
| --- | --- |
| `TourDisplayInternal.h` | 共享调色板、安全框、面板声明和基础图元 |
| `TourDisplayTelemetry.cpp` | 胎温、挡位、转速、分段计时与遥测测试 |
| `TourDisplayBroadcast.cpp` | 选择焦点车并按原顺序调度绘制 |
| `TourDisplayRaceOrder.cpp` | 排名塔、观赛切车条、退出按钮和驾驶提示栏 |
| `TourDisplayInstruments.cpp` | 圈速、无效圈警告、仪表、轮胎及制动提示 |
| `TourDisplayMinimap.cpp` | 赛道图、分段和车辆位置 |
| `TourSlateMenu.cpp` | 页头、首页、车库及赛道选择 |
| `TourSlateSettings.cpp` | 设置抽屉、实时画质选项与致谢列表 |

Item 103 Phase 2B 可在 `TourDisplayInternal.h` 声明 `FPanel::DrawPerfOverlay`，在新文件 `TourDisplayPerfOverlay.cpp` 实现，并在 `FPanel::Broadcast` 末尾调用。共享头文件的函数与常量采用内联定义，避免 Unity 合并时重复定义。
