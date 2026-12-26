# UnrealTour 赛中仪表 V3 ｜ 设计签核稿

**待车主确认。** 本轮交付限于 [离线交互稿](hud-mockup.html) 与本规格。浏览器全屏按 H 隐藏预览工具，复按恢复。1–7 对应 GT3 巡航、立即刹车、重刹 ABS、升挡、SU7 刹车、准备入弯、出弯 TCS。G 显示安全区，A 切换双轴，B 模拟关闭或恢复弯道建议。以上仅为预览快捷键，不占用游戏按键。背景是为本稿生成并内嵌的 Spa 风格座舱图，所有工况使用同一视点方便比对，非游戏实录。数据、尾迹和峰值为演示快照。

**驾驶时的第一眼是挡位和车速。** 挡位落在屏幕中线，车速在左，转速和两枚辅助图标在右。两翼与中央共用一块无外框的玻璃底。仪表从 V1 的 1184×204 缩到 **768×124**，底距从 48 收到 **28**，包围面积减少 60.6%。没有常驻分区标题、数字底盒或大面积警示色。制动建议与踏板、ABS 各自独立，升挡只改变灯列、挡位和转速颜色。

### 设计依据

- 参考 [GT7 赛事界面手册](https://www.gran-turismo.com/hk/gt7/manual/race/02) 的车速、挡位和转速组合，以及 [ACC 胎压示例](https://www.trophi.ai/post/why-tyre-pressures-are-crucial-in-acc) 的单轮信息组织。四轮读数沿车身镜像，主驾驶信息只占一个视线中心。
- 对照 [Forza Motorsport 实机画面](https://www.analogstickgaming.com/game-reviews/2023/10/30/forza-motorsport-2023) 和 [F1 车载转播图形](https://www.autosport.com/f1/news/formula-1-to-experiment-more-with-new-halo-tv-graphics-5319054/5319054/)，本稿用相邻的细踏板条表达驾驶动作，保留路面与前车轮廓。下述尺寸和配色均为 UnrealTour 的设计值。
- 延续 [UI 2020 方案](../UIRebuild2020/UI-2020-Rebuild-Plan.md)、[观战概念](../UIRebuild2020/concept-hud.png) 与 [Spa 实机](../UIRebuild2020/spa-stage2/inrace-spa-minimap-perf.png) 的斜体主数字和 Lime 挡位。深色来自 TourDisplayPerfOverlay.cpp，颜色名称沿用 TourDisplayInternal.h。仅把驾驶者需要立即辨识的数据放大。

### V3 现有界面清点与去向

审计基线为 orca/hud 的 8b27250。此版本 HUD/ 共十个文件。TourDisplay.h 在 Source/UnrealTour 根目录，通用画笔在 TourDisplayInternal.h，警报在 TourDisplayInstruments.cpp，排名在 TourDisplayRaceOrder.cpp。没有独立的 TourDisplayCommon.h、TourDisplayAlerts.cpp、TourDisplayStandings.cpp、TourDisplayStartLights.cpp。五灯只预留位置。以下覆盖实际绘制项，网页专门演示底条，G 显示其余控件占位。

|当前文件与内容|V3 去向及保留条件|
|---|---|
|TourDisplayBroadcast.cpp|保留 HUD 开关，隐藏时仅绘 F3。竞赛顺序、圈时、地图、控制条、仪表、性能层依原顺序。驾驶模式和设置取 Car，焦点车取 GetFocusedCar()，为空退回 Car。|
|TourDisplayRaceOrder.cpp 头部|左上 LIVE / AUTO / DRIVE、LAP 圈数、单车 S1–3 或多人 GAP 不移。多人保留名次、PLAYER / 短名、AI 个性、领跑或落圈或秒差、焦点高亮。EXIT AI / EXIT SPECTATE 仍在塔下。|
|同文件控制条|左下 M 菜单、V 视角、手动时 RMB 自由观察、F1 设置、F3 性能。观战独立一行保留 Prev / Next car、SPECTATING P、车手短名、个性、TAB、方括号、1–8、LB/RB 和点击区。|
|TourDisplayInstruments.cpp 圈时与警报|右上 LAP TIME、无效圈琥珀、BEST 及占位、正负 Delta 与 SPLIT 空值。顶部中央沿用 WRONG WAY > LAP INVALID > RECOVERY 优先级，不与刹车抢同一位置。|
|同文件旧弯道条|删除原 (600,794,418,64) 独立玻璃条。NEXT / BRAKE、T 编号、左右方向、目标 km/h、带符号余量 m 全部进入中央转速带下方；新增目标挡独立小字。|
|同文件右下仪表|26 段转速、速度、挡位、RPM、GT3 DriveW、EV SOC 与 DCWatts 进入主表。四个估算热块升级为左翼压力与胎温。踏板和原绝对 LAT G 进入右翼，A 可看带符号双轴，默认显示合成 G。|
|同文件 Aids|ABS / TC 归中央图标。LIMIT、CUT、BLIP、OVR-REV（缩写 PROTECT）归传动状态，新增 SHIFT。BRAKE TEMP、LOCK、ESC、LAUNCH、GT3 FADE 归右侧独立警示区，禁止混入 BRAKE 指令。|
|TourDisplayMinimap.cpp|左下地图、分段路线、自车与他车点保留。观战或直线路段隐藏，地图卡片与地标绘制逻辑不变。|
|TourDisplayPerfOverlay.cpp|左上 F3 Compact / Detailed / Off 原位。保留 FPS 与插帧前后值、1% Low、帧时间、GPU 利用率、显存、升频模式及比例，详细版保留 CPU / RT / RHI / GPU 帧耗时、显存总量、F3 与无采样占位。|
|TourDisplayTelemetry.cpp / TourDisplayPerfOverlayTests.cpp|继续用赛道分段、有效圈参考和 Delta。EV 展示挡与估算胎热仅作旧逻辑保留。布局断言更新见验收表。|
|TourDisplayInternal.h / TourSlateMenu.cpp / TourSlateSettings.cpp|复用画笔、颜色、字型。菜单车库、赛道、车手、设置及应用/重置控件保留原页面，阻塞菜单时不叠赛中仪表。|

### 弯道提示设计依据

[GT7 比赛手册](https://www.gran-turismo.com/hk/gt7/manual/race/02) 的闪红提醒启发了中央单词和目标挡的相邻关系。[Forza 的制动提示](https://support.forza.net/hc/en-us/articles/20964254277267-Forza-Motorsport-Accessibility-Support) 用赛道红线指示制动位置。本稿把红色留在驾驶视线下缘，避免遮挡路肩。另对照 [ACC 辅助选项](https://simracingsetup.com/assetto-corsa/assetto-corsa-competizione-beginners-guide/) 与 [F1 驾驶辅助说明](https://www.ea.com/games/f1/news/f1-25-2026-season-edition-tips-and-tricks)，区分建议、实际操作和车辆介入。下述动画频率、响应阈值、目标挡推导均为本稿提案。

## 1　构图、坐标与安全区

左上原点，矩形按 x,y,w,h。归一化值以 16∶9 安全框为基准。以下分区是**布局范围**，实际只绘制一次底板。

|区域|1920×1080|3840×2160|归一化 xywh|
|---|---|---|---|
|整条|576,928,768,124|1152,1856,1536,248|.300000,.859259,.400000,.114815|
|四轮|576,928,200,124|1152,1856,400,248|.300000,.859259,.104167,.114815|
|主表|776,928,368,124|1552,1856,736,248|.404167,.859259,.191667,.114815|
|动态|1144,928,200,124|2288,1856,400,248|.595833,.859259,.104167,.114815|
|下边距|28|56|.025926|

2560×1440 用 4/3 倍，整条 (768,1237⅓,1024,165⅓)，底距 37⅓。所有局部尺寸含线宽、模糊半径与字号等比缩放。**第 2 节的坐标全部相对整条左上角**，恢复屏幕坐标用 (576+x,928+y)；4K 为 (1152+2x,1856+2y)。固定基线和左右锚点，不随数值变宽或辅助介入重排。

Menu/TourSlate.cpp 中 SScaleBox ScaleToFit 包住 1600×900 根节点。交给 FPanel 的设计坐标乘 5/6，外层负责最终缩放，不重复乘系统 DPI。FPanel::Path 已按累积变换处理物理线宽。若使用 UCanvas，s=min(W/1920,H/1080)，偏移 ((W−1920s)/2,(H−1080s)/2)。先换算端点再取整，奇数像素线居中于半像素。HTML 用 16∶9 容器、动态可视高度上限和绝对定位，不产生滚动条。宽屏与 16∶10 留边，仪表始终对准安全框中心。

### 现有 HUD 避让（此表仅用 1600×900 Slate 单位）

新条带占 x480–1120、y773⅓–876⅔。保留 TourDisplayBroadcast.cpp::Broadcast 的 HUD 可见性、View 回退与性能层顺序。替换 DrawInstrumentCluster 的旧右下仪表。下列改动为通过签核后给实现组的指引。

|对象|位置与规则|
|---|---|
|左上与计时|8 车塔及退出 (48,39,348,466)，详细 F3 (406,39,286,76)，紧凑 248×40。LAP INVALID 等共用 (700,47,200,44)，计时 (1190,39,362,109)。HUD 关闭时照旧保留独立 F3|
|起步灯、地图|拟预留五灯 (640,132,320,76)，小地图沿用 (48,596,226,169)|
|驾驶控制条|原 (48,798,523,60) 收入 (48,774,408,84)，两行行心 800 与 832，13 号保留原键位。右侧距新仪表 24|
|观战控制条|原 (48,774,615,84) 平移 (+444,−106) 至 (492,668,615,84)。同步移动 Menu/TourSlate.cpp 的 PrevCar、NextCar 点击区到 (492,668,120,84)、(962,668,145,84)|
|弯道提示|直接进入主表 y28–50，原上方预留仅供观战条使用|
|辅助告警|原 Aids 其余信息使用右侧 (1140,774,412,84)，与新条带间隔 20。BRAKE TEMP、FADE、LOCK 优先，ESC、LAUNCH 次行。无警告不画底板。ABS、TCS 与换挡仅在新条内出现|

## 2　绘制规范

### 共用玻璃与四级字型

单块圆角 16，背后可合并一次约 8 px 模糊。纵向渐变从顶部 Glass 到 45% 处的深色，再到下缘。关闭模糊时用 Perf 深色 A=.88。上缘 (16,0,736,1) 亮度沿宽度 0/30/70/100% 取白色 A=0/.20/.20/0。下缘 y123 复用此线并乘 .45。两根分隔线 x200、568，y20–104，宽 1。Slate 可用 SBackgroundBlur、裁切圆角渐变、MakeBox、MakeLines 与 MakeText。纯 Canvas 用分段顶点色渐变、圆角扇形和线段，禁止给三区分别描边。

|用途|sRGB RGBA，A 为 0–1|用途|sRGB RGBA|
|---|---|---|---|
|Glass 顶|25,37,49,.78|中 / 底|11,19,31,.925 与 7,13,22,.85|
|Paper|255,255,255,1|Mist|209,217,226,1|
|Lime 挡位|220,255,57,1|Ice 轨迹与 TCS|99,210,255,1|
|Amber ABS|255,152,70,1|Crimson 制动|255,77,79,1|
|油门与正常温区|80,229,174,1|Muted 关闭|100,116,139,1|
|Rule|255,255,255,.275|踏板底轨|255,255,255,.16|

用 TourUI::RGB 或 FromSRGBColor 转线性后单独设 A。一级挡位 **52/104** 粗斜体 900，二级车速 **36/72** 粗斜体 700，三级转速与胎压 **14/28**、合成 G **13/26**、双轴及转向 **12/24**，四级标签 **9–10/18–20**。斜杠前后分别为 1080p 与 4K em 像素。预览用 Arial 数字等宽特性，Slate 选 FCoreStyle BoldItalic / Bold，数字固定字宽。主速度字距 −.8，其他数字 0，标签 +.8，KM/H +1.2。按字体度量把下表基线转换成 FPanel::Text 行中心，不能直接把 em 当引擎磅数。按最宽字符预留，禁止每帧缩字号。

### 中心主表

|元素|1080p 局部坐标|4K 局部坐标|样式|
|---|---|---|---|
|15 灯，i=0…14|(295+12i,7,10,3)|(590+24i,14,20,6)|两端圆，空灯 Rule|
|转速带|(218,15,332,6)|(436,30,664,12)|半径 3/6，底轨白 A=.16|
|速度、单位基线|(304,92)、(304,110)|(608,184)、(608,220)|白，KM/H 用 Mist|
|挡位、模式基线|(384,94)、(384,110)|(768,188)、(768,220)|Lime，AUTO / MAN 或 DRIVE|
|挡位左短线|x354，y57–95|x708，y114–190|Rule，宽 1/2|
|轮端动力 / 电驱标识|(238,84)、(238,102)|(476,168)、(476,204)|GT3 取 P.DriveW/1000 与 kW；EV 显示 EV / AWD|
|动力、单位基线|(458,84)、(458,102)|(916,168)、(916,204)|白，RPM 或 DC kW|
|ABS 与 TCS 中心|(504,79)、(544,79)|(1008,158)、(1088,158)|图标尺寸见下|
|传动状态基线|(524,110)|(1048,220)|Mist，告警变色|

- r=clamp(Rpm/Redline,0,1)。带宽 332r，渐变坐标始终锁定全长，0/68/84/94/100% 用 Mist、白、Amber、Crimson、Crimson。尾端 30 px 留红底 A=.4。刻度 x=218+33.2j，j=0…10，顶 y22，宽 1，常规高 2、每五格高 4，Mist A=.55。
- r≥.70+.02i 点亮对应 LED，前 6 Lime、中 5 Amber、末 4 Crimson。达到 UpshiftRpm 且 1–5 挡提示 SHIFT，灯列脉冲，挡位和数字转红。6 挡不提示升挡。成功换挡白字 100 ms，不提前显示 PendingGear。状态优先 LIMIT > PROTECT > BLIP > CUT > SHIFT > HOLD > RWD，LIMIT 红，保护和升挡琥珀。
- SU7 显示 D/R、AWD、SOC 整数百分比。正功率按 FSpec::PeakW 的 1330 kW 左起填 Ice，灯列为功率段，不闪。负功率保留负号，改 REGEN，按 PeakRegenW×RegenEfficiency 的 320 kW 右起绿填，无红区。固定量程与即时可用功率 LimitW 分开。

### 弯道提示 · 只占用主表内部 y28–50

该行永久预留，直道不绘底色、文字或轮廓。当前挡和车速在所有阶段保持原位。T 编号后接弯向折箭头，左组余量保留正负号。目标速度右对齐，数值和单位同时显示。

|元素|1080p 局部|4K 局部|
|---|---|---|
|弯号、箭头原点、余量|左锚 (224,43)、(263,39)、右锚 (315,43)| (448,86)、(526,78)、(630,86)|
|提示底，圆角 4|334,28,100,22|668,56,200,44|
|NEXT / BRAKE，粗体 14、字距 1.7|384,44|768,88|
|TARGET 9、速度 12|左锚 (453,43)，右锚 (546,43)| (906,86)、(1092,86)|
|目标挡，圆角 4，描边 1.5|412,57,22,25，18 号基线 (423,76)|824,114,44,50，36 号基线 (846,152)|

箭头宽 2，右弯路径 M−8 5 V−3 H6 M2 −7 L6 −3 L2 1，左弯镜像。目标挡底色 A=.16，边线跟随提示色。实挡始终是 52 号大字；目标挡表示到弯时的预计挡位，不能提示驾驶者立刻连降。两者同挡、小于目标挡、R/N、EV、无有效比例时不画小字。

**数据链与可见性。** Mode/TourModeSettings.cpp 将 Settings.bCornerAdvice 写入 bShowCue，Mode/TourModeDrive.cpp 中 B 键可切换。在 Live && !bStraight && bUltra 分支，Cue.Update 接受道路站距、偏移、速度、抓地、动力与制动包络。TourManual.cpp 的 TourDrive::FBrakeCue::Update 通过 TourBrakePlanner::EvaluateRouteBrakeCue 取 FBrakeCueQuery，或走本地弯道计算。两条路径最终都只读 ATourDriver::Cue。按原条件 Car.bShowCue && Cue.Turn && !Car.bWrongWay && Car.IsManualDrive()，并要求当前焦点就是本车、数值有效、当前会话有新样本。切车、复位、异常、关闭建议时清掉旧值与脉冲。不要为 AI 或观战复用玩家提示。

|原字段|含义及处理|
|---|---|
|Turn、bRight|从 1 开始，0 不显示。true 右箭头，false 左箭头。|
|TargetKph|规划目标车速，整数 km/h。正有限值才可派生目标挡。|
|MarginM|距离余量，计算已扣除反应距离与制动距离。正值有余，负值不足，不是到弯心距离。显示四舍五入的有符号米数，避免负零。|
|bBrake|唯一红色请求。规划器按速度超过目标 0.6 m/s 且余量≤0 或同弯已触发作保持。不可用余量、制动输入或 ABS 自行替代此布尔值。|
|bSharedPlanActive、BrakePointStationM、ApexStationM|标识共享解与两处沿程站距，仅诊断，回退路径可能为零。TourManual.cpp 的 BendWindowsM 从默认 FLayout 构造，跨赛道编号须实机核验。网页 T3 右弯只演示布局。|

**按顺序判定状态**

1. 无有效弯道时完全留空。有效但未要求减速时用 Mist 静态 NEXT 和弯道数据，不给目标挡。
2. bBrake 为假、MarginM>0 且 Speed>TargetKph+2.16 时，NEXT 用 Amber，底色 A=.13，出现目标挡。余量仅控制准备提示，不提前点亮 BRAKE。
3. bBrake 为真时立即绘纯白 BRAKE。底色 (213,31,52,1)，顶边 (255,131,145,1)，背景 A 在 .48–1 间缓动。周期 600 ms，MarginM≤−8 时 400 ms。字始终不闪灭。抑制 SHIFT 和升挡闪光，真实转速、挡位、断油与保护仍可见。
4. bBrake 仍真且 BrakeInput≥.20 或 ABS 介入时，文字保留，背景稳定 A=.38，底边 Crimson 2 px。踏板按输入填，ABS 按实际介入独立脉冲。BrakeInput 是驾驶请求量，不能解释成液压值。松开且规划仍要求制动则恢复脉冲。bBrake 清除立即退回 NEXT 或空白；单踩刹车不创建警示。减弱动态时全亮常驻至响应。

**GT3 目标挡为新增显示推导。** FBrakeCueQuery 与 FBrakeCue 都没有目标挡。建议把目标车速换算为轮速，按 1 至 6 顺序计算 n(g)=TargetKph/3.6×60/(2π×V.Profile.WheelRadiusM)×V.Profile.FinalDrive×V.Profile.GearRatios[g−1]，取首个 n≤.90×RedlineRpm 的挡位。参数非正、非有限或无候选均隐藏。示例用半径 .34 m、终传 4.37、1/2 挡 2.85/1.95，92 km/h 对应约 8940/6116 rpm，故预览显示 2。车辆运行时读取本车参数。此估计忽略滑移和赛道坡度，不写 ShiftRequest、AdvisoryShiftRequest、PendingGear 或控制器。SU7 保留弯向、速度与余量。

**辅助图标。** 以各中心为零点，圆 36 段，弧步长≤7.5°。ABS 圆 r11、描边 1.3，ABS 字号 9、基线 +3、字距 −.35。侧弧与 TCS 车身、轮迹线宽 1.5。路径坐标如下。

```text
ABS   M-11 -10 A15 15 0 0 0 -11 10 M11 -10 A15 15 0 0 1 11 10
TCS   M-10 1 V-4 L-7 -6 L-5 -10 H5 L7 -6 L10 -4 V1 Z
      M-7 -5 H7 M-8 -2 H-5 M5 -2 H8
      M-6 3 L-10 6 L-5 8 L-9 11 M7 3 L3 6 L8 8 L4 11
```

OFF 用 Muted 加 Mist 斜杠 (−14,12)→(14,−12)，宽 1.6。ARMED 仅保留 Mist 轮廓。ACTIVE 用 Amber / Ice 图形、居中 38×28 半径 14 同色底 A=.20、3 px 柔光。仅介入时出现胶囊，左右净距 2。ABS 同步点亮制动条边线。透明度 .825+.175cos(2πt/.8)，退出延留 120 ms，关闭立即清空。减弱动态模式常亮。

### 左侧四轮

- 轮心行 y38/86（4K 76/172），左列 x60 右对齐、右列 x140 左对齐（4K 120/280）。FL/FR/RL/RR 基线 y−5、字号 9.5，压力基线 y+12、字号 14。BAR 在 (100,65)，字号 9。只换算一次，round(kPa)/100 显示两位小数，如 186→1.86。
- 胎块 (73 或 111,y−16,16,32)，4K (146 或 222,2y−32,32,64)，圆角 4。轴线 x90–110，两轴之间 x100 连线。三肋各 4×30，内缩 1，步长 5，圆角 1.4，A=.88。从车身向外依次 I/M/O，左侧屏幕顺序 O/M/I。单温区合为 14×30 一块。低于 75°C 用 Ice，75–105°C 绿，超过 105 且低于 120°C 用 Amber，≥120°C 用 Crimson。前两界随 MF6.2 的 OptimalLowC/HighC，120 为显示预警值。SU7 使用同一视觉参考温带，不宣称为其物理最佳区间。
- 每轮贴边寿命槽 (68 或 130,y−14,2,28)，4K (136 或 260,2y−28,4,56)。首版满格 Mist A=.9，仅占位。确认磨损口径后从下填 round(28×clamp(1−W.Wear,0,1))，剩余 >50% 绿，20–50% 琥珀，≤20% 红。若未来有独立损伤事件，在胎内叠红色交叉线，不从压力或温度推断爆胎。

### 右侧动态

- 圆心 (626,50)，半径 19/38 分别 1/2 g；4K 圆心 (1252,100)，半径 38/76。内圈 Rule，外圈白 A=.50，十字轴各向延至 42。点位 = 圆心 + 19×(LAT,−LONG)，右转向右，加速向上。模长超过 2 g 等比裁至外圈，数字不截断。青点半径 3.5、白边 1、光晕半径 7。30 Hz 保留最近 12 点，半径 1.3，A 从 0 到 .9。过去 1 s 模长峰值画半径 5.5 的 Amber 空心圈。先尾迹、再峰值、最后实时点。
- 默认在 (626,110) 显示 hypot(LAT,LONG) 两位小数带 G。双轴版在 x603/649、基线 102 标 LAT/LONG，基线 117 显示带符号两位小数。4K 各值翻倍。两个版本不改变圆心或底板。
- 制动在左、油门在右，x700/732（4K 1400/1464）。BRK/THR 基线 24。轨 (x−4,29,8,56)，4K (2x−8,58,16,112)。y85 起向上填 56×clamp(input,0,1)，制动 Crimson，油门绿。外侧五根 4×1 刻线间距 14。ABS 边框 (694,27,12,60)，线宽 1.5。
- 转向轨 (683,96,66,3)，4K (1366,192,132,6)。中心 x716、y92–103 白线宽 1。输入 a 限 [−1,1]，青色从中心填至 716+33a，游标宽 3、高 7。基线 (716,115) 显示带符号的前轮指令角，精度 0.1°。该角含平滑，允许与归一化输入短暂不同。


## 3　物理数据契约

本分支的类型名是 **`FTourTelemetry`**（TourDisplay.h），不存在名为 FTourDisplayTelemetry 的现成桥接层。以下别名 D=View->Instruments，P=View->Powertrain（TourUltra::FOutput），V=View->TireState（TourUltra::FVehicleState），W=P.Wheel[i]（TourUltra::FWheel）。建议游戏线程在 `Mode/TourModeDrive.cpp::UpdateCarInstruments` 结束时复制同车同帧的显示值；绘制只读。下表明确列出需要新增的显示快照，避免把私有成员当成现有公开 API。

|项目|读取、派生与约束|
|---|---|
|车型与速度|View->IsGT3() 分支。View->Speed 已是 Chassis 线速度水平模长 ×3.6 的 km/h，显示整数，无须再乘 3.6。|
|GT3 挡位、转速|D.Gear 来自 P.Gear，−1/0/1…6 对应 R/N/数字。D.Rpm 来自 P.EngineRpm，当前回退 P.Rpm[0]。以 V.Profile.RedlineRpm（默认 8600）、UpshiftRpm（8400）为准，缺红线才用正值 D.DisplayRedline。车型若设 8500 则按 8500 重算。不得硬编码示例。|
|换挡|V.bManualShiftMode 为真显示 MAN，否则 AUTO。自动模式拨片临时接管 V.ManualShiftHoldTimer>0 可显示 HOLD 替代 RWD。D.bLimiterActive、D.bOverRevProtected、D.ShiftBlip>.1、D.ShiftCut<.5 依次触发上述状态。TourContact::FControls 的 ShiftRequest 和 AdvisoryShiftRequest 是请求，不能当成完成换挡。|
|EV|P.DCWatts/1000 和 View->Battery.Soc×100。电池端放电为正，回充为负。TourDisplayTelemetry.cpp::UpdateGear 为速度推演的展示档，可到 7，SU7 不用此表和合成 Rpm。新增同帧有符号速度快照 Velocity.Dot(Forward)×3.6，低于 −.8 显示 R，其余 D，表示运动方向；未提供真实空挡选择时不虚构 N。若以后另加电机转速，P.Rpm[0..2] 分属前桥、左后、右后，须注明轴位。|
|压力与热量|W.TirePressureKPa、W.TireTempInnerC/MidC/OuterC（完整字段分别为 TireTempInnerC、TireTempMidC、TireTempOuterC）。UltraDrive.cpp 的 GT3 && V.bUseTireMF62 && !V.bPhysicsCompat 路径把 TourTireMF62::FThermal3ZoneState 的 PressureKPa 与 TreadC[0..2] 写到 W。其余路径采用 V.Tire[i].PressureKPa 和 W.TempC，三字段同源，合并绘制。V.bThermal 关闭时不显示实时读数。不得用 FTourTelemetry::FTire::Heat、负荷、标称 186 或冷充 155 代替实测模型输出。|
|ABS|V.bBrakePackage 时 P.AbsMode!=0 为待命使能，P.AbsLevel 为等级，P.bBrakeAbsActive 即 D.bBrakeAbs。旧 TourBrakes 路径 P.AbsMode 为 0，当前逐轮允许，按 V.BrakeSpec.bEnableAbs 判待命。两条路径均取总介入或任一 W.bAbsActive。锁轮、制动压力、脚刹强度不作为介入证据。|
|TCS|V.bAssists 且 P.AssistTcLevel>1e−6 为待命，P.bAssistTcActive 为真实介入。D.bAssistTc 还混入 AssistDriveCut>.01，不能据此单独点亮。两图标各自判定，实际介入优先，其次待命，余为 OFF。|
|驾驶输入|View->ThrottleInput、BrakeInput、SteeringInput。另在 ATourDriver 内向 D 新增 SteerDeg 快照，取私有 Steer，和 TourContact::FControls::Steer 同为度，TourContact.h 内才转弧度。TourVehicle.h 负责悬架等辅助，不能用轮行程代替转向或压力。|
|双轴 G|D.LateralG、LongitudinalG 可作兼容回退。主车现有 Chase 分支先限幅，另一分支由力和偏航估计，无法完整覆盖重刹。为精确圆图新增每车的 HUD 加速度快照。用 UpdateCarInstruments 已有米/秒世界 Velocity 作差，除以前一有效物理采样间隔和 9.81，再以车身水平 Forward 的 yaw 反旋转，局部 Y 为 LAT、X 为 LONG。与 TourChaseCamera.cpp 的限幅前计算一致。先差分再投影；不能对旋转坐标中的速度直接差分。以 45 ms 时间常数进行指数滤波，点和数字同源，不改相机调校。|
|辅助告警|D.bBrakeWarning、D.BrakeFadeMin<.95、D.bWheelLocked、D.bAssistEsc、D.bAssistLaunch。保持现有功能。|

快照首次有效前、非有限值、压力≤0 或有效物理采样中断超过 250 ms，受影响数字置短横，轨为空、图标隐藏，禁止展示默认初始化压力。暂停冻结时钟。切换观战车、重置、瞬移和恢复时清除上一车轨迹、峰值、脉冲与差分历史，首个速度样本只初始化。压力按最新帧换算至 0.01 bar，介入原始信号逐帧读取，短脉冲允许在采集侧按帧 OR。静态几何缓存，历史固定长度，禁止每帧读日志或创建纹理。

## 4　实施验收

- [ ] 比对 TourManual.cpp 日志的 Turn、TargetKph、MarginM、bBrake。验证同弯余量回正但 bBrake 保持、单踩踏板、无 ABS、ABS 介入、B 键关闭、逆行、切车、回退路径、EV 无目标挡和 BRAKE 压制 SHIFT。切换时车速与挡位基线不动，旧 Cue 条消失。

- [ ] 对照 HTML 七种工况。巡航 172 km/h、4 挡、6830 rpm；T3 右弯准备 +42 m，5 挡提示 2；余量 −4 m 时 BRAKE 脉冲；重刹 97% 与 ABS 同亮；出弯 双轴模式 LAT +1.46、转向 −4.3°、TCS 亮；8450 rpm 升挡提示、TCS 斜杠；SU7 显示 D、418 DC kW、82% SOC、单区胎面。样例可用测试快照注入，正式构建禁用演示值。
- [ ] 在 1920×1080、2560×1440、3840×2160 与超宽屏核对边界，左右对称，端点误差≤1 物理像素。实测明暗赛道、暂停、菜单、隐藏 HUD、F3 三态、8 车观战和切车、违规、五灯预留、地图与 Cue，所有可见矩形两两无交叠。验证 PrevCar / NextCar 新位置可点，原位置无残留。更新 TourDisplayPerfOverlayTests.cpp 的旧 Instruments、SpectateBar 和 DriveBar 断言。
- [ ] 用 TourPowerLog.cpp 同帧日志核对四轮 tire_pressure_kPa、三肋温度、tire_wear_pct、逐轮 ABS、gear、shift_cut、Steer、DC 功率与 SOC。胎压误差≤.5 kPa；人为设置左右不同温度检查镜像，关闭热模型验证缺省。寿命占位满格，测试 50%、20%、0% 不移位。
- [ ] GT3 覆盖倒挡、空挡、1→6、拒挡、降挡补油、自动临时接管和断油。EV 覆盖静止、倒车、放电与回充，不出现模拟七挡。分别验证 ABS/TCS 的关、待命、介入，单纯 ESC 限扭不得触发 TCS。
- [ ] 直线制动点向下，右转向右，超过 2 g 不越界；逐车对照世界速度差分，稳定段数字误差≤.01 g（同滤波）。验证 30/60/120 fps 下峰值与脉冲按时间保持。检查禁用动效后仍可分辨所有介入。
