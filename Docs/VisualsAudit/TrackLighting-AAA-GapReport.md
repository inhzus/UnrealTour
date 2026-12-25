# UnrealTour 银石赛道光照与 3A 画质差距深度审计报告

- **审查基准**：`main` 分支 commit `73f6a28`（UE 5.9 / DX12 / Lumen HWRT + VSM + TSR / 1600×900 默认画质档位）
- **实景采样覆盖**：Huracan GT3（Iron Dames #83）与 Xiaomi SU7 Ultra，实拍 49 张多航向实机截图，涵盖侧光（Hamilton Straight / Abbey / Copse / Stowe）、逆光（Maggotts / Becketts）、顺光（Club）、贴地掠射沥青与航拍全景
- **标注诊断图谱**：[`current-track-lighting-audit.jpg`](./current-track-lighting-audit.jpg)
- **本阶段性质**：纯诊断与规划报告，**未修改任何 `Source/` 或 `Content/` 代码与资产**，待确认优先级路线图后执行

---

## 一、执行摘要：为什么银石赛道光照现在“感觉很奇怪”？

当前版本在展厅（`0ea9212` 玻璃中庭）和 3D 场景资产（3,541 棵 3D Nanite 树木、内场建筑）上已取得显著进步，但**进入银石赛道实景驾驶后，画面依然带有明显的“CG 沙盘感 / 塑料感 / 阴阳割裂感”**。

经对 49 张实机截图的像素亮度/色度采样，以及对 `TourLookDev.cpp`、`DefaultEngine.ini`、`CreateTrackMaterials.py`、`CreateSurfaces.py`、`CreateGT3Materials.py`、`CircuitRoad.cpp`、`CircuitVenue.cpp`、`ImportSilverstone.py`、`ImportSilverstoneInfield.py` 的逐参数核查，我们定位出 **7 个直接导致“光照奇怪”的底层技术根因**：

1. **[P0 致命] 五重叠蓝 + 程序化网格无 Lumen Surface Cache 漫反射反弹 → “电光深蓝阴影 + 建筑纯黑洞”**
   - 实测 Hamilton Straight 建筑阴影内沥青 `sRGB = (6.6, 22.7, 43.2)`，**蓝/红通道比高达 `6.56 : 1`**（真实晴朗午后阴影仅 `1.25–1.55 : 1`）；Hilton 酒店背光墙、Club/Hamilton 看台顶棚下方呈无反弹的**纯黑洞**。
2. **[P0 致命] 固定手动曝光 (`AEM_Manual`) 无眼适应 + 蓝雾双重叠加 → “逆光白屏、车尾死黑”**
   - 实测 Maggotts/Becketts 逆光时，天空地平线过曝至 `L = 223`，路面眩光 `L = 165`，而 GT3 车尾扩散器死黑至 `L = 2.1`（不足 1% 亮度）。
3. **[P0 致命] 沥青 PBR 标定与微法线频率失真 → “侧光粉笔灰砂纸、逆光保龄球反光带”**
   - `Asphalt` 线性反照率 `0.081` 偏亮且 `Specular = 0.34`、`Roughness = 0.72–0.85`，法线噪声周期长达 `54 cm`（`1.85 cycles/m`），导致侧光死哑无掠射高光，逆光却在光滑橡胶带炸成 `L = 159` 的白金反光条。
4. **[P0 致命] 车辆在赛道上全面逊色于展厅（GT3 清漆 Bug + 玻璃无前层反射 + 轮拱黑洞 + `M_ContactAO` 双重死黑）**
   - GT3 默认 #83 涂装的 **`CoatRoughness = 0.19`、`ClearCoat = 0.38`**（变成哑光贴膜），且 `M_GT3Glass` 漏开前层反射；赛道缺失暖地面反弹使四轮/底盘成黑洞，`M_ContactAO` 再以 `0.94` 透明度相乘雪上加霜。
5. **[P1 严重] 场馆建筑/护墙/砂石缺少法线、粗糙度与接地 AO → “乐高积木塑料感”**
   - `M_Venue` 零法线贴图、零细节扰动；The Wing 幕墙玻璃无竖梃像深青塑料镜；砂石缓冲区亮度高达 `L = 171` 且存在扇形 UV 拉伸条纹。
6. **[P1 严重] 3,541 棵 3D Nanite 树光照断层（逆光死黑 + 荧光绿异常株 + 远景树无影漂浮）**
   - 树叶无球形树冠法线混合、背光透射弱导致黑团；随机色相上限过高刷出刺眼荧光绿孤株；远景 3D 树 `bCastShadow = false` 漂浮在草坪上。
7. **[P2 中等] 体积云稀薄平淡 + 草坪路缘接缝像台球桌**
   - 体积云密度仅 `0.007` 缺乏立体积云反射层次；贴地草坪无过渡与边缘体积感。

---

## 二、逐项硬核技术诊断（实机像素实测 + 代码精确归因）

### 1. [P0] 阴影极端泛蓝 (`B/R = 6.56`) 与建筑/看台/车底“纯黑洞”

| 采样区域（1600×900 实拍） | 实测均值 `sRGB (R, G, B)` | 亮度 `L` | 蓝红比 `B/R` | 真实 3A 参考区间 |
| :--- | :--- | :---: | :---: | :--- |
| Hamilton 阳光沥青 (`gt3_hamilton_00`) | `(89.1, 82.6, 76.1)` | `83.5` | `0.85` | `L ≈ 45–68`, `B/R ≈ 0.88–0.96` |
| **Hamilton The Wing 阴影沥青** (`gt3_hamilton_00`) | **`(6.6, 22.7, 43.2)`** | **`20.7`** | **`6.56`** | `L ≈ 24–38`, **`B/R ≈ 1.25–1.55`** |
| **Hamilton 阴影草坪** (`gt3_hamilton_00`) | **`(9.5, 29.1, 45.0)`** | `26.1` | **`4.74`** | `B/R ≈ 1.10–1.45` |
| **Hilton 酒店背光底墙** (`gt3_silverstone_00`) | **`(22.0, 23.0, 21.1)`** | **`22.6`** | `0.96` | `L ≈ 45–70`（应有暖路面反射） |
| **Becketts 逆光 GT3 车尾扩散器** (`gt3_becketts_00`) | **`(0.9, 2.2, 4.7)`** | **`2.1`** | **`5.07`** | `L ≈ 15–30`（结构清晰可读） |

**精确代码根因（两套机制叠乘）：**

1. **渲染管线级缺陷——程序化网格没有 Lumen Surface Cache 漫反射 GI**：
   - `TourTrack.cpp` 将整条赛道路面、草地地形、`Venue.bin` 中的 The Wing、Hilton 酒店、全部看台与护墙均建在 `UProceduralMeshComponent`（`LandscapeMesh` / `Guardrails`）上，这类组件**没有 Mesh Distance Field，也没有 Lumen Surface Cache 卡片**。
   - 核查 UE 5.9 源码（`LumenHardwareRayTracingCommon.cpp` & `Scene.h`）确认：`Config/DefaultEngine.ini` 中的 `r.Lumen.HardwareRayTracing.LightingMode=2` 以及 `TourLookDev.cpp:270` 中的 `ELumenRayLightingModeOverride::HitLightingForReflections` **只对镜面反射启用 HitLighting，漫反射 GI（`ScreenProbeGather`）及二次反弹仍然回退到 Lumen Surface Cache**。
   - 结果：光线击中 The Wing、看台或阳光沥青时，Surface Cache 返回 **`0`（纯黑）**！整个银石赛道**几乎完全丧失阳光路面→建筑顶棚/车身下部的暖色漫反射二次反弹**。
2. **五重蓝移参数叠加 (`TourLookDev.cpp`)**：
   - `Atmosphere->SetRayleighScatteringScale(0.043f)`（高于地球物理基准 `0.0331` 约 +30%，天顶过度深蓝）；
   - `Atmosphere->SetSkyLuminanceFactor(0.76f, 0.88f, 1.07f)`（强压红通道 24%、拉高蓝通道，直接将 `B/R` 推到 `1.41`）；
   - `SkyLight->SetIntensity(2.5f)` + `SetLightColor(0.975f, 0.99f, 1.03f)`（以 2.5 倍强度向阴影灌入深蓝天光）；
   - `SkyLight->bLowerHemisphereIsBlack = true` + `LowerHemisphereColor(0.065f, 0.070f, 0.080f)`（关闭下半球暖地反光，反而填冷灰蓝）；
   - 后处理叠蓝压暗：`PP.ColorGammaShadows = (0.985, 1.00, 1.015)` + `ColorSaturationShadows = 1.04` + `ColorContrast = 1.06` + `FilmToe = 0.52`。
   - 当 The Wing 遮挡半个天空半球（返回黑洞），仅剩的天顶纯蓝光经过 5 重蓝移与暗部对比度拉伸，红通道被彻底压碎至 `R = 6.6`，造就极其刺眼的“电光深蓝阴影”。

---

### 2. [P0] 曝光机制 (`AEM_Manual`) 与大气/高度雾双重冲突

- **代码定位**：
  - `TourLookDev.cpp:211-216`：`AutoExposureMethod = AEM_Manual`、`AutoExposureApplyPhysicalCameraExposure = false`、`AutoExposureBias = -0.16f`。
  - `TourLookDev.cpp:187-199`：在已开启 `SkyAtmosphere`（`AerialPerspectiveViewDistanceScale = 1.16f`、`MieScatteringScale = 0.0024f`）之上，又叠加硬编码钴蓝 `ExponentialHeightFog`（`FogDensity = 0.0050f`、`StartDistance = 17000`、`FogInscatteringColor = (0.24, 0.37, 0.60)`、`DirectionalInscatteringColor = (0.50, 0.46, 0.38)`、`VolumetricFog = true`）。
- **视觉症状**：
  - **逆光失衡（Panel 02 `gt3_becketts_00`）**：直视太阳方位（相对太阳 `-29°`）时，手动曝光无法自适应，天空地平线过曝成无细节白墙（`L = 223`），左侧路面眩光高达 `L = 165`，同时车尾阴影完全死黑（`L = 2.1`）。
  - **顺光泛冷青（Panel 03 `gt3_club_00`）**：背向太阳时，硬编码蓝雾将远景树林与丘陵染成不自然的冷青灰。
  - **白昼 VolumetricFog 浪费 GPU**：晴朗干地白天赛道启用 `VolumetricFog = true` 几乎没有体积光柱收益，却在 4K 下额外消耗约 **1.0–2.0 ms** 帧时间。

---

### 3. [P0] 沥青 PBR 标定失真、法线频率错误与“贴纸起跑线”

- **代码定位**：
  - `CircuitRoad.cpp:80`：`const FLinearColor Asphalt(.081f, .080f, .079f);`
  - `CreateTrackMaterials.py:85-185`（`M_Circuit`）：
    - `SPECULAR = 0.34`（人为低于正常电介质 `0.50`）；
    - `ROUGHNESS = clamp(baseRough - polish + ..., 0.40, 0.96)`，其中 `baseRough = 0.78..0.89`，直道非橡胶区高达 `0.76–0.85`，橡胶带骤降至 `~0.44`；
    - `NORMAL` 仅采样 `Fine`（`1.85 cycles/m`，周期 `54 cm`）与 `Stone`（`1.0 cycles/m`），法线振幅 `scale = 0.85`。
  - `CircuitRoad.cpp:113-124` & `TourTrack.cpp:161-170`：起跑线黑白方格与发车位线是直接生成在路面上方 `0.6 cm` 厚的 3D 实心方块，使用 `M_Car`（`Chalk = 0.85` 线性、`Roughness = 0.52`、`ClearCoat = 0.08`），**完全无沥青穿透磨损**。
- **视觉症状**：
  - **侧光/贴地视角（Panel 06 `gt3_hamilton_06`）**：线性反照率 `0.081` 在 `Sun=11.8 + SkyLight=2.5` 下呈现发白粉笔灰（`L=83.5`）；`0.80+` 高粗糙度 + `0.34` 低 Specular 彻底杀死掠射天光反射；54 cm 周期大噪声像粗糙水泥拉毛/砂纸。
  - **逆光俯视（Panel 04 `gt3_silverstone_01`）**：当镜头对准太阳方向，连续光滑的 `0.44` 粗糙度橡胶带缺乏厘米级微骨料法线打散，太阳 GGX 高光直接拉出一条 `L = 159` 的**白金色“保龄球道/湿冰面”反光带**。
  - **起跑线（Panel 01）**：纯白块阳光下过曝、阴影里发亮青，缺乏真实赛道漆面的胎印擦痕和颗粒透底。

---

### 4. [P0] 车辆在赛道与展厅的巨大落差（材质 Bug + 接地阴影过重）

将最新玻璃中庭展厅（`after-showroom-gt3-arancio.png`）与银石赛道实拍（Panel 07 `gt3_hamilton_01` / Panel 08 `su7_becketts_00`）对照，差异一目了然：

1. **GT3 默认 #83 涂装清漆参数 Bug（`CreateGT3Materials.py:185-186`）**：
   - 当 `Repaint == 0`（默认 Iron Dames #83）时，代码写死了 **`ClearCoat = 0.38`、`CoatRoughness = 0.19`**！
   - 真车赛用清漆应为 `ClearCoat = 0.85–1.0`、`CoatRoughness = 0.02–0.045`（参考 SU7 的 `ClearCoat = 1.0, CoatRoughness = 0.016`）。`0.19` 的清漆粗糙度将原本锐利的天空/建筑倒影糊成廉价的“半哑光塑料贴膜”。
2. **GT3 挡风玻璃漏开前层反射（`CreateGT3Materials.py:217-222`）**：
   - 对比 `CreateSurfaces.py:77-78` 中 SU7 的 `M_Glazing`（显式开启 `allow_front_layer_translucency = True`、`screen_space_reflections = True` 与菲涅尔透明曲线），`M_GT3Glass` **两项均未开启**，导致 Panel 07 中 GT3 玻璃发雾无清晰天空反射，而 Panel 08 中 SU7 玻璃反射非常干净。
3. **SU7 碳纤维尾翼高光泛霜白（`CreateCoachwork.py:155`）**：
   - `cMul = lerp(0.26, 2.00, weaveVal) * ... * 1.70` 在高角度天光与逆光下将暗碳纤乘得过亮，导致 Panel 08 中 SU7 碳纤维尾翼顶面泛起不自然的银灰霜色。
4. **轮毂/底盘黑洞 + `M_ContactAO` 双重死黑与悬浮灰斑（`CreateSurfaces.py:107-152`）**：
   - 展厅有 `StudioWheelFill` 柔光灯 + 浅色石灰岩地面（StaticMesh，带 Lumen GI 反弹）照亮轮毂卡钳；赛道既无地面暖反弹，又在硬日影之上叠加 `M_ContactAO`（`BLEND_MODULATE`、`ShadowTint = 0.014`、最高 `0.94` 遮罩、范围 `580×300 cm`），导致侧视与 3/4 视角的轮毂/轮胎成纯黑洞，并在车头车尾阳光区边缘溢出不自然的灰色贴花雾边。

---

### 5. [P1] 场馆建筑、护墙、看台与砂石缓冲区材质简陋（塑料玩具感）

- **代码定位**：`ImportSilverstone.py`（`M_Venue` / `M_Wire`）、`CircuitVenue.cpp`（`Styles[]`）、`TourTrack.cpp:161-170`（The Wing 玻璃用 `M_Car`）。
- **核心缺陷**：
  - `M_Venue` 全场几十层建筑、混凝土墙、红白护墙、砂石层共用极简着色器：**无任何法线贴图、无细节噪声、无粗糙度变化、无高度接地 AO**；
  - **The Wing 幕墙玻璃（Panel 07）**：大块纯平单色（`Glass=(0.025,0.068,0.084)`、`Roughness=0.05`），无幕墙分格竖梃、无建筑内部层次、无玻璃微曲率，像一整块深青色塑料镜；
  - **砂石缓冲区（Panel 04/05）**：亮度高达 `L = 171`（`sRGB 181,171,144`），像发光米色地板革；Stowe 外侧砂石存在明显的扇形三角形 UV 拉伸条纹；砂石与草坪交界为刀切多边形直线；
  - **蓝色看台座椅（Panel 05）**：高度饱和的纯电光蓝且零表面粗糙度/磨损变化；红白护墙（Panel 02）像无污渍的全新积木。

---

### 6. [P1] 3,541 棵 3D Nanite 树木光照断层

- **代码定位**：`ImportSilverstoneInfield.py:210-270`（`M_ParklandLeaf`）、`CircuitScenery.cpp:66-68`（远景树木实例）。
- **视觉症状（Panel 03 / 05 / 09）**：
  1. **逆光树冠成团死黑**：`M_ParklandLeaf` 虽启用 `MSM_TWO_SIDED_FOLIAGE`，但 `SubsurfaceColor = Col * (0.62, 0.85, 0.34)` 乘在本身偏暗的叶色上透射强度不足，且缺乏**球形树冠法线混合（Bent Normals）**，导致叶片网格各自朝向杂乱，阴影侧结成黑块；
  2. **荧光嫩绿异常株（Panel 09）**：`warmLeaf = (1.10, 1.02, 0.74)` 叠加 `lum = 0.82 + 0.34 * frac(Rand * 3.71)` 使部分树株反照率偏高发黄绿，在背光树林里显得极为突兀；
  3. **远景树漂浮感（Panel 05）**：`FarBeeches`、`FarOldOaks`、`FarFirs` 设置了 `bCastShadow = false` 以节省阴影开销，但树根下缺乏地面暗化或 Contact AO，导致远景树木“飘”在平草地上。

---

### 7. [P2] 天空体积云层次与草坪贴地过渡

- **体积云偏薄发虚**：`TourLookDev.cpp:47-50` 将 `Cloud_GlobalDensity = 0.007f`、`Cloud_GlobalCoverage = -0.10f`，云层几乎呈均匀淡白薄雾，既缺少真实银石英伦多云晴空的立体积云（亮白向阳顶 + 冷灰云底），也让车身清漆与风挡少了一层最具“3A 摄影感”的高对比度天空倒影。
- **草坪贴地平整**：`M_Verge` 远景航拍田野（`gt3_silverstone_04`）效果很好，但贴地视角是纯平面（`Roughness = 0.93`），路肩混凝土到草坪是一条生硬几何边，缺少泥土边缘、压痕与近景 3D 草簇过渡。

---

## 三、与真实 3A 赛车大作的结构化横向对比

| 评估维度 | 真实 3A 赛车标杆（GT7 / Forza Motorsport / ACC / F1 24） | UnrealTour 当前现状（`73f6a28`） | 代码级精确根因 | 严重度 |
| :--- | :--- | :--- | :--- | :---: |
| **1. 太阳与天光配比** | 物理日光比例（Sun:Sky 约 5–7:1），晴朗中性微暖日光（5600–6000K）配自然浅蓝天光 | 太阳偏强且天光过蓝（`Sun=11.8`, `SkyLight=2.5`, 蓝红压偏） | `TourLookDev.cpp` `Rayleigh=0.043` + `SkyLuminanceFactor=(0.76,0.88,1.07)` | **P0 致命** |
| **2. 阴影色温与间接反弹** | 暖沥青/地面二次反弹自然中和天光，阴影清透有层次（`B/R ≈ 1.25–1.55`），看台下细节清晰 | 阴影呈极端电光深蓝（`B/R = 6.56`），酒店/看台顶棚下与车底为纯黑洞 | 程序化网格无 Lumen Surface Cache + `HitLightingForReflections` 仅管反射 + `bLowerHemisphereIsBlack=true` + 后处理叠蓝 | **P0 致命** |
| **3. 曝光与眼适应** | 受限直方图自动曝光（±0.5–0.8 EV 窄幅平滑适应），逆光不死黑、顺光不发白 | 固定 `AEM_Manual`（`Bias=-0.16`），逆光天空过曝 `L=223`、车尾 `L=2.1` | `TourLookDev.cpp:211-216` 关闭自动曝光 | **P0 致命** |
| **4. ACES 曲线与调色** | 柔和黑阶滚落（保留轮胎/碳纤暗部纹理）、中性暗部色温、克制高光压缩 | `FilmToe=0.52` + `Contrast=1.06` + `GammaShadows` 偏蓝，严重吞噬暗部红通道与轮胎细节 | `TourLookDev.cpp:219-245` 暗部参数叠加过度 | **P0 致命** |
| **5. 沥青 PBR 与掠射高光** | 炭黑基色（线性 `0.035–0.055`）、厘米级多频骨料微法线、`Specular≈0.50`、赛车线细腻丝绸光泽 | 发白粉笔灰（`0.081`）、54 cm 粗噪点、`Specular=0.34`；侧光死哑、逆光成 `L=159` 白金冰道 | `CircuitRoad.cpp:80` + `CreateTrackMaterials.py` (`M_Circuit`) | **P0 致命** |
| **6. 车身清漆、玻璃与接地** | 高光清漆（`CoatRough 0.02–0.04`）、锐利风挡前层倒影、柔和物理接触阴影 + 地面漫反射照亮轮毂 | GT3 #83 `CoatRough=0.19` 发哑、玻璃无前层反射、四轮黑洞、`M_ContactAO` 双重死黑溢出 | `CreateGT3Materials.py:185,217` + `CreateSurfaces.py:107-152` + `CreateCoachwork.py:155` | **P0 致命** |
| **7. 场馆建筑与赛道护墙** | 带微法线/粗糙度贴图/墙脚污渍 AO 的混凝土与金属幕墙，玻璃有分格与内景深度 | 零法线/零 AO 平滑贴图，红白墙像积木，The Wing 玻璃像平塑料镜，看台座椅电光蓝 | `ImportSilverstone.py` (`M_Venue`) + `TourTrack.cpp:161` | **P1 严重** |
| **8. 砂石与草坪路缘** | 低反照率耙纹砂石（`L≈95–125`）+ 柔和过渡边缘；近景草坪带微起伏与路缘枯草泥土 | 砂石亮至 `L=171` 且 UV 扇形拉伸；草坪如平绿台球桌，与路肩/砂石呈刀切硬边 | `CircuitVenue.cpp` + `BuildSilverstoneVenue.py` + `M_Verge` | **P1 严重** |
| **9. 3D 植被光照与透射** | 球形树冠法线柔和过渡 + 强背光次表面透射 + 统一自然英伦植被色域 + 远景接地影 | 逆光结黑块、偶发荧光绿异常株、远景 `bCastShadow=false` 树体漂浮 | `ImportSilverstoneInfield.py` (`M_ParklandLeaf`) + `CircuitScenery.cpp:66` | **P1 严重** |
| **10. 天空体积云与大气雾** | 层次分明的雕塑感积云（强化车漆倒影）+ 物理统一的单一 `SkyAtmosphere` 空气透视 | 云层过薄（`Density=0.007`）；`SkyAtmosphere` 与硬编码蓝 `HeightFog`+`VolumetricFog` 双重叠加 | `TourLookDev.cpp:47-50,187-199` | **P1/P2** |

---

## 四、分优先级画质升级路线图（对齐 4K 65+ FPS 预算）

所有方案均严格遵守 **`performance` 组 4K 65+ FPS 性能红线**：**P0 阶段不仅画质飞跃最大，且通过移除冗余白昼 `VolumetricFog` 反而可净省 ~1.0–1.5 ms GPU 耗时！**

### 阶段 P0：光照物理校准 + 沥青与车身核心修补（最高性价比，净 GPU 开销 ≤ 0 ms）

1. **P0.1 太阳 / 大气 / 天光 / 阴影色温物理重标定（`TourLookDev.cpp`）**
   - **消除五重叠蓝**：`RayleighScatteringScale` 回归自然物理值 `0.0331–0.035`；`SkyLuminanceFactor` 调回接近中性 `(0.94, 0.98, 1.03)`；`SkyLight` 强度降至 `1.20–1.45`、颜色 `(0.99, 0.995, 1.01)`；
   - **恢复暖地面反弹（零开销替代缺失的 ProceduralMesh GI）**：关闭 `SkyLight->bLowerHemisphereIsBlack = false`，或将 `LowerHemisphereColor` 标定为温暖的 sunlit 沥青/草地综合反照色（如线性 `(0.15, 0.145, 0.135)`），立即把看台顶棚、酒店墙体、车轮与扩散器从“纯黑洞”中解救出来，同时将阴影 `B/R` 压回真实摄影区间 **`1.30–1.55`**；
   - **统一空气透视并省帧**：开启 `r.SupportSkyAtmosphereAffectsHeightFog=1`（将 `FogInscatteringColor` 交由 SkyAtmosphere 自动驱动，消除冷青色断层），同时**关闭晴朗白昼的 `VolumetricFog`（`SetVolumetricFog(false)`）**，释放 4K 下约 1–2 ms 算力余量；
   - 柔化太阳半影：`LightSourceAngle` 从 `1.3°` 微调至 `1.8°–2.2°`（大建筑投影不再像 CG 刀片般死硬）。
2. **P0.2 窄幅直方图自动曝光与中性 ACES 曲线（`TourLookDev.cpp`）**
   - 将赛道相机切换为受限 `AEM_Histogram`：锁定极窄动态范围（约 `±0.55 EV`），设置 `AutoExposureLowPercent = 45%`、`AutoExposureHighPercent = 90%`、`SpeedUp = 2.5`、`SpeedDown = 1.2`，确保逆光不过曝、顺光不发闷、车尾暗部细节完整可读；
   - 将 `ColorGammaShadows` 回调至中性 `(1.0, 1.0, 1.0)`、`FilmToe` 从 `0.52` 放松至 `0.45–0.48`、`ColorContrast` 从 `1.06` 回调至 `1.02–1.03`，释放轮胎、碳纤和阴影层次。
3. **P0.3 车辆赛道材质同步至展厅级水准（`CreateGT3Materials.py` / `CreateCoachwork.py` / `CreateSurfaces.py`）**
   - **GT3 默认 #83 涂装清漆修复**：`ClearCoat: 0.38 → 0.85`、`CoatRoughness: 0.19 → 0.035`；
   - **GT3 玻璃开启前层反射**：为 `M_GT3Glass` 补齐 `allow_front_layer_translucency = True`、`screen_space_reflections = True` 与菲涅尔反射增强；
   - **SU7 碳纤维校准**：`CreateCoachwork.py` 碳纤维 `cMul` 末端倍率从 `1.70` 降至 `1.05–1.15`，消除逆光尾翼霜白；
   - **`M_ContactAO` 重标定**：收紧贴花扩散边界、将最大不透明度从 `0.94` 下调至 `0.68–0.75`（改用更柔和的轮胎四点接触芯 + 浅底盘柔影），消除与 VSM 阴影叠加的“双重黑洞”与阳光外溢灰边。
4. **P0.4 银石赛级沥青 `M_Circuit` 重标定 + 起跑线融合（`CircuitRoad.cpp` / `CreateTrackMaterials.py`）**
   - 沥青线性反照率从 `0.081` 压深至真实陈化炭灰 **`0.044–0.056`**；
   - `Specular` 恢复真实电介质 **`0.48–0.52`**；
   - 增加**高频厘米级骨料微法线层（`12–28 cycles/m`）**，降低旧 54 cm 低频粗噪点法线权重（`0.85 → 0.25`），并把粗糙度曲线重整为：非走线区 `0.64–0.76`、橡胶走线区 `0.48–0.58` —— **既让侧光贴地出现细腻天光掠射高光，又彻底消除逆光“保龄球白金反光条”**；
   - 起跑格与发车位白线（`Trim.Box` / 路面顶点色）压低线性白度至 `0.58–0.65` 并混入沥青颗粒磨损，去除塑料贴纸感。

### 阶段 P1：场馆材质质感、3D 植被光照与英伦立体云层（高视觉收益，GPU 开销 ≤ 0.3 ms）

1. **P1.1 `M_Venue` / `M_Wire` 与 The Wing 玻璃升级（`ImportSilverstone.py` / `CircuitVenue.cpp`）**
   - 在共享材质 `M_Venue` 中注入轻量世界空间程序化细节：混凝土/护墙微法线、粗糙度风化起伏、以及基于局部高度 `Z` 的**墙脚接地 AO 暗化**（让红白护墙、看台基座与地面真正“咬合”）；
   - 将砂石层（`Style 4`）的 `LayerTint` 亮度压低约 30%（目标 `L ≈ 105–125`）并加高颗粒法线；适度降低蓝色看台座椅饱和度；
   - 为 The Wing 大玻璃增加程序化幕墙竖梃网格与极微弱面板法线起伏，打破“平整塑料镜”感。
2. **P1.2 3,541 棵 3D Nanite 树木光照打磨（`ImportSilverstoneInfield.py` / `CircuitScenery.cpp`）**
   - 在 `M_ParklandLeaf` 中混合**球形/上扬树冠法线**（柔化碎叶块杂乱阴影）、增强 `SubsurfaceColor` 背光暖绿透射（防止逆光结黑团），并收窄 `PerInstanceRandom` 的亮/色相范围（彻底消除荧光嫩绿异常株）；
   - 为远景树木（`FarBeeches` 等）补充轻量化根部接触暗化或适度距离阴影（与 `performance` 组联调 CSM/VSM 距离），消除漂浮感。
3. **P1.3 英伦立体积云升级（`TourLookDev.cpp`）**
   - 将体积云 `Cloud_GlobalDensity` 从 `0.007` 提升至 `0.018–0.025`、`Cloud_GlobalCoverage` 从 `-0.10` 调至 `0.02–0.08`，塑造亮顶暗底的英伦积云，同步为车身清漆与风挡提供极具 3A 质感的环境倒影。

### 阶段 P2：架构级次时代跃升（中长期，需跨组协同）

1. **P2.1 核心场馆建筑静态化 + Nanite 迁移（`visuals` + `track` + `performance`）**
   - 将 `Venue.bin` 中的大型地标建筑（The Wing、Hilton 酒店、主看台、桥体）从运行时 `UProceduralMeshComponent` 转为离线烘焙的 **Nanite `UStaticMesh`**（与新建的内场 `SM_InfieldPavilion` 同构）。
   - **一举双得**：自动获得完整的 **Lumen Surface Cache 真实二次漫反射 GI**（彻底告别建筑黑洞与近似补偿），同时显著降低主线程与 VSM 阴影渲染压力。
2. **P2.2 路肩 / 砂石 / 草坪边缘柔和化与近景 3D 植被（联动 `track` 组）**
   - 配合 `track` 组即将进行的路肩与草坪升级：修复 Stowe/Becketts 砂石缓冲区 UV 拉伸、增加草坪-砂石-路肩的柔和过渡带与近景低矮 3D 草簇，彻底消除“台球桌硬边界”。

---

## 五、跨组依赖与协作边界

| 协作团队 | 涉及阶段 | 具体依赖与协同事项 |
| :--- | :---: | :--- |
| **`performance` 组** | P0 / P1 / P2 | 1. 验证 P0 关闭白昼 `VolumetricFog` 后的 4K 帧率盈余（目标稳守 4K 65+ FPS）；<br>2. 审核 P1 体积云密度提升与远景树阴影距离的 GPU 耗时；<br>3. 配合 P2 核心场馆迁移 Nanite `UStaticMesh` 的 VSM/DrawCall 基准对比。 |
| **`track` 组** | P0.4 / P1.1 / P2 | 1. 协同 P0.4 路面起跑线与新路肩材质参数接口（避免与 `track` 组即将进行的路肩/草坪 Pass 冲突）；<br>2. 协同修复 Stowe/Becketts 砂石区 UV 拉伸及草坪-砂石刀切硬边界；<br>3. 共同推进 P2 `Venue.bin` 静态地标建筑向 Nanite `UStaticMesh` 拆分。 |

---

## 六、建议下一步行动

1. **等待 Owner 审阅本报告与标注图谱 [`current-track-lighting-audit.jpg`](./current-track-lighting-audit.jpg)**；
2. 获批后，建议由 `visuals` 组立即先行落地 **P0 阶段（4 项零/负性能开销高收益改动）**，产出同机位 Before/After 实机对比图谱与 `performance` 组 4K FPS 回归数据，确认满意后再推进 **P1** 与跨组 **P2**。
