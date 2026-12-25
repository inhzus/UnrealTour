# UnrealTour｜让车和赛道占满画面

**阶段一 · 待视觉签核**　[总览](concept-board.jpg)　[首页](concept-home.png)　[车库](concept-garage.png)　[赛道](concept-circuit.png)　[设置](concept-settings.png)　[观战 HUD](concept-hud.png)

基线为工作分支上的 `fa5b164`。五张 1920×1080 合成稿取自此提交内 `Docs/ShowroomAndTrackVisuals/after-*.png` 的 showroom-su7-silver、showroom-gt3-arancio、track-club 和 track-hamilton。展厅从旧预览裁出，放大并延展上下背景，原图车头裁切仍可见。并未重新拍摄该提交的实机画面。模糊为离线模拟，缩写徽标、车手、圈时和性能选项是设计示例。地图由 `Track/Silverstone.inl` 中线缩放描绘，原作者 Dave Love SketchFab，CC BY 4.0，详见[署名与改动](../../CREDITS.md)。

## 视觉决策

Pass 2 更新了颜色和字重，左侧纵列仍主导视线，首页 368×224 预览承载不了车身反射和镜头运动。Canvas 矩形把信息和场景隔开，操作焦点只能依赖色块。新方案让顶部回答“在哪里”，底部回答“下一步”，中间留给实时场景。

| 研究参照 | 在本项目的取舍 |
|---|---|
| [GT7 车库手册](https://eu.gran-turismo.com/us/gt7/manual/home/01) | 将看车和管理车辆放在同一场景，技术参数按需展开。 |
| [Forza Motorsport 2023](https://support.forza.net/hc/en-us/articles/17466893801619-Forza-Motorsport-June-2023-Update) | 首页保留车辆、赛道与比赛条件摘要，只有一个主启动动作。 |
| [F1 24 玩家对转播图形的反馈](https://forums.ea.com/discussions/f1-24-general-discussion-en/make-the-official-hud--tv-broadcast-graphics/8374070) | 区分驾驶需求与转播需求，观战突出车手和差距，驾驶突出档位与转速。 |
| [Assetto Corsa EVO](https://assettocorsa.gg/assetto-corsa-evo/) | 把车漆和自然光作为选车反馈，尽量减少常驻参数。 |

以上是独立设计取舍。以 1080p 为基准，左右安全边距 72，顶栏 112，底部操作条高 112。深墨玻璃、1 px 描边、白色选中面、荧光黄绿 #DCFF39 主操作。车名 76 px 斜粗体，操作 22–29 px，数字等宽，中文回退到有授权的黑体。车库横向选车，色环双描边，预览即时换材质，确认落盘、返回还原。镜头按车辆包围盒与安全区取景，车体投影至少 85% 不被 UI 遮挡。超宽屏限制控件最大间距，窄屏收起次要规格，背景始终铺满。

## UE 5.9 实施边界

1. **场景与生命周期**　`UnrealTour.Build.cs` 已私有依赖 Slate、SlateCore、ApplicationCore。`TourMode.cpp` 已按 Track 切换 MenuStage、调用 GetCircuitCameraView。保留主相机，移除首页特殊预览构图，Home / Garage 共用展厅，Circuit 沿用 Orbit、Top Down、Cinematic。由本地控制器绑定的 presenter 在视口就绪时通过 AddViewportWidgetContent 挂载一个 STourRoot（SCompoundWidget），EndPlay 对称移除并解除订阅，弱引用世界对象，避免切图重挂。
2. **状态与输入**　SOverlay 依序承载渐变、页面、HUD、模态层。共用 STourNav、SActionDock、SSessionPicker、SGlassPanel。presenter 将 TourMenuModel 和 TourSettings 的只读快照投给视图，鼠标、键盘、手柄统一派发语义动作，复用原确认、取消、存档和启动路径。模型不引入 Slate。模态开启锁定焦点并禁用下层命中，关闭恢复原焦点，驾驶时释放光标，HUD 默认不可命中。
3. **材质与动效**　SGlassPanel 内以 [SBackgroundBlur](https://dev.epicgames.com/documentation/unreal-engine/API/Runtime/Slate/Widgets/Layout/SBackgroundBlur) 采样背板，再叠加圆角染色与边线。底栏合并采样，设置打开时停用底栏模糊，低配用不透明深色刷。FSlateStyleSet 集中注册复合字体和 FSlateVectorImageBrush，打包字体及 SVG 并核验授权。[FCurveSequence](https://dev.epicgames.com/documentation/en-us/unreal-engine/API/Runtime/SlateCore/FCurveSequence) 驱动 120 ms 焦点滑移、220 ms 页面淡入上移 12 px；减弱动态时直接切换。公开文档仅供接口参考，编译以本机 5.9 头文件为准。
4. **HUD**　从 TourDisplay.cpp 分离遥测快照，速度、档位、转速按帧局部刷新，排名和时间差按计时事件刷新。驾驶保留圈时、无效圈提示、辅助状态与踏板，隐藏切车条。观战使用相同仪表，左上显示领跑者与焦点附近排名，左下切换车辆，赛道中央留空。

## 跨组契约（提案，待联调）

- **ai / Item 91**　提交前校验 Mode、AI 数量、EAIDifficulty、赛道、车辆与涂装。Solo 为 1 人 0 AI，Race vs AI 为 1 人加 N 台 AI，AI Spectator 为 0 人加 N 台 AI，N ≥ 1，上限由 ai 返回。观战切换控件文案为 Cars / Start watching，禁止创建玩家赛车。沿用 02 Driving 的 AI Difficulty（Low / Medium / High），赛道页修改本局草稿，取消不改默认值。首页胶囊直达同一编辑器。未支持的模式禁用并解释原因。
- ai 输出稳定 CarId、排名、显示名、性格、圈数、对领跑者差距及遥测。Prev / Next 按当前排名循环，排序变化时跟随原 ID，车辆退出转下一台，无目标回赛道远景。缺失差距显示 —，套圈显示圈差。UI 只请求切换观察目标。
- **performance**　03 Camera & Display 读取能力表及不可用原因，候选 TSR / DLSS 4 以实际支持为准，应用失败恢复上次有效值。保留七类及 07 Credits。用相同机位采集 1080p / 4K 下无模糊、底栏、设置层 GPU 时间与 Slate Insights 失效范围，双方确认预算后确定降级阈值。

## 签核后顺序与验收

1. 先冻结旧版测试基线。Menu.Flow 直接向 SceneViewport 注入按 1600×900 缩放的坐标，并断言 FHUDHitBox 名称、Contains、模态清理和 LastHUDRenderTime。保留 AHUD 生命周期，在开发自动化兼容路径沿用旧命中几何和 HandleMenuHitBox，转入同一命令层。正式交互仅启用 Slate 命中，避免幽灵点击。Settings.UI 继续使用原输入、UiTest.ini、暂停与恢复流程。两个原测试文件和断言均保持不变。
2. 先落地根层、主题与全屏相机，再迁移首页、车库、赛道和设置，最后接入 Item 91 和驾驶 / 观战 HUD。逐页替换 TourDisplayMenu.h 的 FSurface 与 TourDisplay.cpp 手绘，验证完毕删除旧绘制。
3. 原测试覆盖不了新控件实际位置，另加真实 Slate 焦点、点击、手柄、模态穿透、切车与零玩家用例。逐阶段跑 UnrealTour.Menu.Flow 和 UnrealTour.Settings.UI，比较 720p、1080p、16:10、21:9、4K 截图及 GPU 开销。当前阶段未改源码、未执行实机回归。
