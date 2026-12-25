# UnrealTour 多 Worktree 工程效率与合入工具链指南（Item 121）

本文档汇总面向多 Agent / 多 Worktree 并行开发的 5 项标准工程工具与约定，确保：
- 主仓库 `C:\Users\suun\code\UnrealTour`（`main`）合入过程原子、串行、可回滚、零竞态；
- GPU 视觉/性能基准测试互斥执行，互不干扰帧率与显存；
- 各团队按域执行快速迭代门禁（`CheckFast.cmd -Domain=...`），同时保持完整合并门禁 `Check.cmd` 原样不变；
- 跨 Worktree 共享内容寻址的 UE 5.9 DerivedDataCache（DDC），**严禁共享 `Intermediate/`**；
- 非主仓库 Worktree 默认关闭 DLSS 编译，主仓库及显式开启 DLSS 的 Worktree 自动复用预编译 DLSS 4.5 二进制缓存。

---

## 1. 一键合入主分支：`Tools/LandMain.ps1`

当任务通过评审并获得 `main` 合入锁授权后，在**特性 Worktree 目录**下执行：

```powershell
# 先试跑（真实校验锁获取/释放、工作区洁净度、UnrealEditor 占用与僵尸 Worktree，不修改 main）
.\Tools\LandMain.ps1 -DryRun

# 标准合入（默认 Full：在 Worktree 执行 Build.cmd + 完整 Check.cmd -ExistingBuild）
.\Tools\LandMain.ps1

# 已在当前 Worktree 编译完成，跳过重复 Build，直接跑完整 Check.cmd 后合入
.\Tools\LandMain.ps1 -SkipWorktreeBuild -CheckMode Full

# 快速模式（仅限明确获批场景）并自动清理已合入且干净的僵尸 Worktree
.\Tools\LandMain.ps1 -CheckMode Fast -FastDomain Physics -PruneMergedWorktrees
```

### 执行流水线与安全保障

| 阶段 | 行为说明 |
|---|---|
| 1. 排他锁 | 获取 Windows 命名互斥量 `Global\UnrealTourMainMerge` + 写入 `%LOCALAPPDATA%\UnrealTour\Locks\main-merge.lock.json`（含 PID/分支/时间戳）；若遗留锁进程已退出或超时（默认 90 分钟）自动回收。 |
| 2. 前置检查 | 校验当前 Worktree 与主仓库 `C:\Users\suun\code\UnrealTour` 均无未提交改动、主仓库处于 `main`，并检查是否有正在运行的主仓库 `UnrealEditor.exe` 锁定 DLL（仅报错退出，**绝不强杀**用户游戏窗口）。 |
| 3. 线性 Rebase | 将当前分支 rebase 到主仓库 `main`；若发生冲突，自动执行 `git rebase --abort` 并在 `finally` 中释放锁、以非零码退出。 |
| 4. Worktree 门禁 | 触碰主仓库前先在 Worktree 验证：默认 `-CheckMode Full` 执行 `Build.cmd` + 完整未改动的 `Check.cmd -ExistingBuild`。 |
| 5. 主仓库落地 | 对主仓库执行 `git merge --ff-only`，运行主仓库 `Build.cmd`（自动启用 DLSS 4.5），并串行执行主仓库 SU7 与 GT3 双车 `-TourSmoke` 冒烟验证。 |
| 6. 自动推送 | 释放锁前自动清除临时子环境 `GITHUB_TOKEN`/`GH_TOKEN`，使用 Windows OpenSSL + `gh auth git-credential` 配方执行 `git push origin main`。网络瞬断失败时仅输出清晰告警与重试命令，**不回滚本地 `main`**，仍正常释放锁。 |
| 7. 僵尸 Worktree 巡检 | 默认仅只读列出已合并/缺失的僵尸 Worktree；传入 `-PruneMergedWorktrees` 时仅清理**已合并且完全干净、未加锁、无活跃 UE 进程**的 Worktree，绝不删除脏或活跃目录。 |
| 8. 自动释放 | `finally {}` 保证无论成功、失败还是冲突，均清理本进程锁文件并释放 OS 互斥量。 |

---

## 2. GPU 与视觉基准互斥锁：`Tools/WithGpuLock.ps1`

用于串行化任何会占用 GPU 渲染管线或采集画面/帧时的命令（如 `RenderStability.py`、截图回归、带渲染的 Smoke/AI 测试），避免多 Agent 并发导致帧率抖动或显存争抢。

```powershell
# 推荐用法：通过 -- 透传任意可执行程序与参数
.\Tools\WithGpuLock.ps1 -- cmd /c "CheckFast.cmd -ExistingBuild -WithSmoke"

# 指定超时（默认 15 分钟）
.\Tools\WithGpuLock.ps1 -TimeoutMinutes 20 -- mise exec -- python Tools\RenderStability.py

# PowerShell ScriptBlock 方式
.\Tools\WithGpuLock.ps1 -ScriptBlock { & .\CheckFast.cmd -ExistingBuild -WithSmoke }

# 双进程并发串行化自检（验证严格互斥、释放与退出码透传）
.\Tools\WithGpuLock.ps1 -SelfTest
```

### 关键特性
- 使用跨进程命名互斥量 `Global\UnrealTourGpuBench`（默认等待超时 15 分钟，超时返回退出码 `124`）。
- 捕获 `AbandonedMutexException`：即使前一个持锁进程异常崩溃，后续进程也能安全接管，永不死锁。
- 执行前检测主仓库 `C:\Users\suun\code\UnrealTour` 是否存在全屏/运行中的 `UnrealEditor.exe` 并输出温和警告，不干扰用户窗口。
- `finally {}` 确保释放互斥量，并精确透传子进程原始退出码。

---

## 3. 分域快速验证门禁：`CheckFast.cmd`

在 100% 兼容原有参数（`-ExistingBuild`、`-Filter=...`、`-FullAuto`、`-WithSmoke`、`-WithGT3Lap`、`-WithSU7`、`-DryRun`、`-Help`）且**完全不改动 `Check.cmd`** 的前提下，新增按团队域划分的 `-Domain=` 预设与 `-WithGpuLock` 开关：

| `-Domain` | 映射的 UE Automation 测试前缀 |
|---|---|
| `Physics` | `UnrealTour.Drive.` |
| `UI` | `UnrealTour.Menu.+UnrealTour.Settings.` |
| `Audio` | `UnrealTour.Audio.` |
| `Track` | `UnrealTour.Track.` |
| `AI` | `UnrealTour.Drive.Racing+UnrealTour.Drive.MultiCar+UnrealTour.Drive.BrakeCue+UnrealTour.Drive.TrackLimits` |
| `Perf` | `UnrealTour.PerfOverlay.+UnrealTour.Settings.` |

### 常用示例

```bat
rem 查看帮助
CheckFast.cmd -Help

rem 按域运行（支持 -Domain=UI 或 -Domain UI，兼容 PowerShell 与 cmd）
CheckFast.cmd -ExistingBuild -Domain=Physics
CheckFast.cmd -ExistingBuild -Domain=UI
CheckFast.cmd -ExistingBuild -Domain=Audio
CheckFast.cmd -ExistingBuild -Domain=Track
CheckFast.cmd -ExistingBuild -Domain=AI
CheckFast.cmd -ExistingBuild -Domain=Perf

rem 带冒烟测试并自动通过 WithGpuLock.ps1 串行化
CheckFast.cmd -ExistingBuild -Domain=AI -WithSmoke -WithGpuLock

rem 干跑检查解析后的命令与参数
CheckFast.cmd -ExistingBuild -Domain=Perf -WithSmoke -WithGpuLock -DryRun
```

> **合并红线**：`CheckFast.cmd` 仅用于开发期快速迭代；合入 `main` 前仍须通过完整未改动的 `Check.cmd`。

---

## 4. 多 Worktree 共享本地 UE 5.9 DDC

UE 5.9 安装版默认同时支持本地 Zen DDC（`ZenLocal`）与文件系统 DDC。本项目在 `Config/DefaultEngine.ini` 中配置了 `UnrealTourShared` 存储节点，并将其接入 `Installed` / `InstalledDerivedDataBackendGraph`：

```ini
[DerivedDataCacheStores]
UnrealTourShared=(Type=FileSystem, UnusedFileAge=30, FoldersToClean=10, ConsiderSlowAt=70, DeleteUnused=true, DeprecationWarning=false, Path="%ENGINEVERSIONAGNOSTICUSERDIR%UnrealTour/SharedDDC", EnvPathOverride=UE-SharedDataCachePath, EditorOverrideSetting=SharedDerivedDataCache, CommandLineOverride=SharedDataCachePath)

[DerivedDataCacheGraphs]
Installed=(ProjectPak, InstalledProjectPak, EnginePak=InstalledEnginePak, EnterprisePak, ZenLocal, UnrealTourShared, ZenShared, Cloud)
InstalledDerivedDataBackendGraph=(ProjectPak, InstalledProjectPak, EnginePak=InstalledEnginePak, EnterprisePak, ZenLocal, UnrealTourShared, ZenShared, Cloud)
```

### 一键初始化与状态巡检：`Tools/SetupSharedDDC.ps1`

```powershell
# 创建 %LOCALAPPDATA%\UnrealTour\SharedDDC 并写入用户环境变量 UE-SharedDataCachePath
.\Tools\SetupSharedDDC.ps1

# 仅查看当前 DDC 配置、ZenLocal 与 SharedDDC 占用大小（只读）
.\Tools\SetupSharedDDC.ps1 -Status

# 干跑预览
.\Tools\SetupSharedDDC.ps1 -DryRun
```

- `Build.cmd` 与 `CheckFast.cmd` 也会在未设置 `UE-SharedDataCachePath` 时自动指向 `%LOCALAPPDATA%\UnrealTour\SharedDDC`。
- **严格隔离原则**：仅共享内容寻址的 UE DerivedDataCache（Shader / 贴图 / Nanite 派生数据）；各 Worktree 的 `Intermediate/` 与 `Binaries/` **永远独立**，严禁符号链接或共享，避免多分支编译产物相互污染。

---

## 5. 非主仓库默认关闭 DLSS 与预编译二进制缓存复用

NVIDIA DLSS 4.5 / Streamline 插件包含 5 个本地插件（20 个模块、约 91 个 UBT C++ 编译/链接动作）。为大幅降低日常多 Worktree 开发编译开销，同时保证主仓库开箱即用 DLSS 4.5：

### 5.1 默认策略（`Build.cmd`）

| 场景 | 默认 DLSS 行为 | 覆写方式 |
|---|---|---|
| **主仓库** `C:\Users\suun\code\UnrealTour`（`.git` 为目录） | **默认开启（DLSS 4.5 生效）** | 传 `-NoDLSS` 或设 `TOUR_NO_DLSS=1` 可临时关闭 |
| **非主仓库特性 Worktree**（`.git` 为文件） | **默认关闭（`TOUR_NO_DLSS=1`，使用原生 TSR）** | 传 `-WithDLSS` 或设 `TOUR_WITH_DLSS=1` 开启 DLSS 4.5 |

```bat
rem 非主仓库常规开发（默认跳过 91 个 DLSS 编译动作）
Build.cmd

rem 性能 / 渲染 / DLSS 专项 Worktree 显式启用 DLSS 4.5
Build.cmd -WithDLSS

rem 干跑查看 Build.cmd 解析结果（不触发 UBT）
Build.cmd -DryRun
Build.cmd -WithDLSS -DryRun
```

> 若某非主仓库 Worktree 之前已经解压过 `Plugins/DLSS` 等目录，运行 `Tools\InstallDLSS.ps1 -Remove` 即可干净移除本地插件目录（均在 `.gitignore` 内，不影响 Git 状态）。

### 5.2 预编译 DLSS 二进制缓存（`Tools/InstallDLSS.ps1`）

当任意启用了 DLSS 的仓库（尤其是主仓库 `Build.cmd`）编译成功后，`Build.cmd` 会自动调用：

```powershell
.\Tools\InstallDLSS.ps1 -SavePrecompiledCache
```

将与当前 **UE 5.9 版本 + Changelist + 插件压缩包 SHA-256** 严格绑定的编译产物原子保存到：

```text
%LOCALAPPDATA%\UnrealTour\Cache\DLSSPrecompiled\UE<Major>.<Minor>.<Patch>-CL<Changelist>-Win64-Development-<Sha12>\
```

缓存内容仅包含该 5 个 NVIDIA 插件的：
- `Binaries\Win64\`（`*.dll`、`*.pdb`、`UnrealEditor.modules`、`UnrealEditor.uclasses`）
- `Intermediate\Build\Win64\UnrealEditor\Inc\`（UHT 生成头文件）
- `Intermediate\Build\Win64\x64\UnrealEditor\Development\<Module>\UnrealEditor-<Module>.lib`（MSVC 导入库）
- `manifest.json`（UE CL、SHA-256 与模块数校验清单）

当其他 Worktree（开启 `-WithDLSS`）或重建主仓库执行 `InstallDLSS.ps1 -Ensure` 时：
1. 若命中匹配当前 UE CL 与 SHA-256 的有效缓存，自动恢复上述二进制与导入库，并在本地未入库的插件 `.Build.cs` 中为 `Win64 + Development + Editor` 注入 `bUsePrecompiled = true;` 标记，**跳过全部 91 个 DLSS C++ 编译动作**；
2. 若 UE 5.9 升级导致 Changelist 变化，缓存键自动失效并平滑回退为源码编译一次后刷新缓存；
3. 如需强制绕过预编译缓存从源码编译，可设置 `TOUR_NO_DLSS_CACHE=1` 或传入 `-NoPrecompiledCache`。

```powershell
# 查看当前机器的预编译 DLSS 缓存状态（只读）
.\Tools\InstallDLSS.ps1 -CacheStatus

# 手动从已编译好的仓库保存缓存
.\Tools\InstallDLSS.ps1 -SavePrecompiledCache

# 手动移除当前 Worktree 本地未入库的 DLSS 插件目录
.\Tools\InstallDLSS.ps1 -Remove
```
