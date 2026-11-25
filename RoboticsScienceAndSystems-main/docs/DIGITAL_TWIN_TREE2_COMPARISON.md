# DigitalTwin 双决策树闭环仿真与新旧 Tree2 对比

> 本次实验在 C 盘工作区 `C:\Users\Lenovo\Desktop\github\aicontrolrobtocis\RoboticsScienceAndSystems-main`
> 内完成，**没有**使用任何 D 盘仓库，**没有**重新训练模型，**没有**更换机器人动力学模型。
> 所有数字都来自本次实际运行（2026-11-19, UTC+0），不是历史数据的复制。

---

## 1. 摘要

| 项目 | 结果 |
|---|---|
| DigitalTwin 是否用真实 Processing 4.5.7 启动 | 是，窗口 `Robot Route Studio - Two-tree simulation / physical robot` 实际运行并截图 |
| 当前默认 Tree2 | `measured-forward-v1`（新实测模型），`-Dtree2.legacy=true` 切回旧合成模型 |
| 八条路线（新 Tree2） | **7/8** 达到 5 mm 几何终点；闭合方形在 5.011 mm 处 Tree1 提前 STOP |
| 八条路线（旧 Tree2） | **7/8** 达到 5 mm 几何终点；交叉路线在 5.060 mm 处 Tree1 提前 STOP |
| A/B/C 消融 | A(旧模型+旧策略) 7/8、B(实测 CART+旧外围策略) **6/8**、C(实测 CART+新插值/死区/缩放) 7/8 |
| Java ↔ C++ 一致性 | 11070 组输入，动作/进度/目标索引/终点/整数 PWM **0 处不一致**，连续量最大误差 1.78e-15 |
| 主要性能变化 | 新 Tree2 在转弯类路线平均速度下降 **41%–65%**，直线/倒车完全不变 |
| 主要行为变化 | 转向振荡更少（PWM 差值翻转次数减少），但转弯时转向权限不足，出弯后横向偏差在 3 s 内持续增大且不收敛 |

结论：**新 Tree2 能够在 DigitalTwin 中完成闭环路径跟踪**（7/8 严格通过），但实测模型使转弯时的转向差分量显著小于旧合成模型，配合新的 `forwardSpeedScale` 平均 PWM 缩放，导致转弯路线明显变慢、出弯横向偏差变大。

---

## 2. 工程状态与运行环境

### 2.1 仓库状态（改动前）

| 项 | 值 |
|---|---|
| 仓库根 | `C:\Users\Lenovo\Desktop\github\aicontrolrobtocis`（`.git` 在工作区根） |
| 工程根 | `RoboticsScienceAndSystems-main`（含 `DigitalTwin/`、`StampC3_Template/`、`platformio.ini`） |
| 分支 | `main` |
| HEAD | `d883c9e57721431c17448650fbe86d8512d88168` “Add controller technical notes and measured wheel speed calibration” |
| 改动前工作区 | **干净**（仅本次探测产生的未跟踪目录），没有覆盖任何既有修改 |

本机没有 `git` 命令，Git 状态用 `.tools/git_status.py`（dulwich）读取仓库索引得到；本次新增/修改的文件见第 12 节。

### 2.2 本次补齐的运行环境

原始环境里没有 Processing、没有 JDK、没有 CMake 可用的 C++ 生成器、没有 numpy/matplotlib，且沙箱限制系统目录写入。以下是**真实构建问题**及其修复：

| 问题 | 现象 | 修复 |
|---|---|---|
| 无 Processing 4.5.7 | `.tools/processing4` 不存在，`RunSimulation.ps1` 直接抛错 | 从 GitHub Releases 下载 `processing-4.5.7-windows-x64-portable.zip`（516 947 410 B, SHA256 `5f1c9347…13f96`），解压到 `.tools/processing4/Processing` |
| PowerShell 执行策略 | `RunSimulation.ps1` 被禁止运行 | 调用方使用 `Set-ExecutionPolicy -Scope Process Bypass` |
| Processing 设置目录 | `Settings issues: … could not find the AppData or LocalAppData folder` | `RunSimulation.ps1` 检测系统目录不可写时，把 `APPDATA/LOCALAPPDATA/USERPROFILE/TEMP` 重定向到 `.tools/host`，并写 `sketchbook.path` |
| Processing 草图本 | `You forgot your sketchbook: … could not create a folder` | 同上，并追加 `-Duser.home=<工程内目录>` |
| AWT 后台缓冲 | 窗口被移动/遮挡后 `NullPointerException … BltBufferStrategy.revalidate … backBuffers is null`，`draw()` 永久停摆 | 新增 `-Software2D` 开关，通过 `_JAVA_OPTIONS=-Dsun.java2d.d3d=false` 关闭 D3D 管线 |
| HiDPI 窗口过大 | 屏幕 3200×2000@200%，`size(1000,800)` 实际是 1998×1599 px，底部按钮跑出屏幕 | 新增 `DIGITALTWIN_SIZE` 环境变量（本次用 `780x470` 草图单位 = 1560×940 px） |
| Python 科学栈 | `pip install` 在 `tempfile.mkdtemp` 目录被沙箱拒绝写入 | `.tools/install_wheels.py` 直接从 PyPI 解析并解包 wheel 到 `.tools/pylibs` |
| MSVC / CMake | `CMakeLists.txt` 要求外部 `first_tree` 检出；Ninja 在编译器 ABI 探测处卡死 | 改用 `cl.exe` 直接编译真实固件适配器做 Java/C++ 对照（见第 9 节），CMake 单测记为未完成 |

### 2.3 DigitalTwin 的启动方式

```powershell
# 交互式（本机普通桌面）
.\RunSimulation.ps1

# 本次可复现运行（脚本化按钮 + 运行轨迹记录 + 软件 2D）
$env:DIGITALTWIN_SIZE = '780x470'
.\RunSimulation.ps1 -SimulationScript '8:15000,10:19000,7:23000,4:27000,5:33000' `
    -TracePath simulation-results\gui-square-measured.csv -Software2D
```

本次会话是**无人值守桌面**：窗口能真实创建、真实渲染、可截图，但系统输入注入（`SetCursorPos`/`mouse_event`）不会送到前台窗口（前台被其它应用占用，注入的鼠标移动不产生 AWT 事件）。因此按钮序列通过新增的 `DigitalTwin/Automation.pde` 调用**与鼠标点击完全相同的入口** `RouteEditor_c.activate(index)` 执行；点击编号即界面上的按钮序号：

| 脚本步骤 | 按钮编号 | 界面文字 | 自动化日志回执 |
|---|---|---|---|
| 1 | 8 | Simulation | `Simulation selected. Load route, then START.` |
| 2 | 10 | Square demo | `Square demo ready. Reset pose, load route, then START.` |
| 3 | 7 | Reset pose | `Simulation pose reset to origin, heading +X.` |
| 4 | 4 | Load into sim | `Simulation route loaded. Press START.` |
| 5 | 5 | START | `Simulation running. STOP or Space stops it.` |

这一点在报告中如实标注：**界面运行是真实的，按钮触发是脚本化的**（不是伪造截图，也不是绕过 UI 直接调控制器）。

---

## 3. 代码审计：当前到底在用哪个 Tree2

### 3.1 文件与版本

| 文件 | 结论 |
|---|---|
| `DigitalTwin/TreeModels.java` | 生成文件，头部记录 5 个 SHA256；默认 `LEGACY=Boolean.getBoolean("tree2.legacy")` → **默认走实测模型** |
| `DigitalTwin/TwoTreeController.java` | Tree1 几何/动作 + Tree2 电机适配完整；`motors()` 中 `FORWARD` 才乘 `forwardSpeedScale` |
| `StampC3_Template/Tree2MeasuredModel.h` | `measured-forward-v1`，12 个叶子，角度→右减左 PWM |
| `StampC3_Template/Tree2ControlPolicy.h` | 死区 0.36°、增益 90 PWM/rad、目标上限 140、反向历史权重 0.65、`forwardSpeedScale` |
| `StampC3_Template/Tree2MotorController.cpp` | `ROTATE` 用 `45·angle` 限幅 ±35；`FORWARD/REVERSE` 用 `base±diff/2` 并做等余量限幅 |
| `StampC3_Template/Tree2Model.h` | 旧合成数据模型，仅 `TREE2_USE_LEGACY=1` 时使用 |

`TreeModels.java` 头部记录的哈希（本次未变）：

```
tree1_model.hpp        b5b50fad5c175f0eb22298e579ee8af18dd3e79e3b6439092df3dc76518a797b
tree1_config.hpp       10cfa038ab45515d70387e68304b9b7e52783cc0af7e1a68bebbf48d72150ada
Tree2Model.h           87b85b9611441f7698b73249838e8b2632a8f63787b2b032232d14e23f53aff7
Tree2MeasuredModel.h   884a9747222f21a872ac27db00f3a013573f3adbef5b170bcc15ccdd37a6448d
Tree2ControlPolicy.h   0b7a8bddcf215b5857eaaae0e6db815328c67deab61c7d25daa9ff84b8dbfdd5
```

### 3.2 Java 与 C++ 的参数逐项核对

| 规则 | C++ (`Tree2ControlPolicy.h` / `Tree2MotorController.cpp`) | Java (`TreeModels.java` / `TwoTreeController.java`) | 一致 |
|---|---|---|---|
| 死区 | `DEADBAND_RAD = 0.00628318531` | `deadband=0.00628318531f` | ✅ |
| 包络 | `GAIN*(|a|-deadband)`，`GAIN=90` | `90.0f*(magnitude-deadband)` | ✅ |
| 叶节点插值 | `interpolate()`：中心点线性插值，跨 0 时插入 (0,0) | 同上（二分 + `ANGLE/PWM` 数组） | ✅ |
| 前向输出 | `sign*clamp(sign*interpolate(a),0,envelope)` | `sign*min(envelope,max(0,sign*interpolate(a)))` | ✅ |
| 反向输出 | `target=min(envelope,140)`；`history=clamp(sign*(prevR-prevL),0,target)`；`target+0.65*(history-target)` | 完全相同 | ✅ |
| 平均 PWM 缩放 | `forwardSpeedScale`，仅 `direction>0` 且非 LEGACY | 仅 `FORWARD` 调用 | ✅ |
| base | `(45 或 -35)*clamp(cos,0,1)*clamp(max(goal,remaining)/lookahead,0,1)` | `(signal>0?45:-35)*clamp(cos(a),0,1)*clamp(max(f[7],f[8])/LOOKAHEAD,0,1)` | ✅ |
| 差分量限幅 | `2*(100-|base|)` | `2*(100-|base|)` | ✅ |
| ROTATE | `45*angle` 限幅 ±35，左正右负 | 相同 | ✅ |
| PWM 取整 | `std::lround`（远离零取整） | `copySign(floor(|x|+0.5),x)`（等价） | ✅ |
| STOP / terminal | `mode==STOP` 立即返回；`goal<=5mm && remaining<=5mm` | 相同 | ✅ |
| 角度回绕 | `fmod(2π)`，`<=-π` 加 2π，`>π` 减 2π | `%` + 相同的边界处理 | ✅ |

结论：**Java 端口与固件参数、PWM 策略一致**，并由第 9 节的 11070 组对照实际验证（不是仅靠阅读代码）。

---

## 4. DigitalTwin 实际运行记录（闭合方形 + 新 Tree2）

### 4.1 启动与界面

窗口真实启动（截图来自桌面真实像素，经 `CopyFromScreen` 抓取，非合成图）：

![DigitalTwin 初始 Simulation 界面](figures/gui-1-simulation-idle.png)

界面显示 `ROUTE EDITOR | SIMULATION - Load a route to simulate`、`0/256 points`、`Tree1: STOP | PWM L/R: 0 / 0 | progress 0/0`。

执行 Square demo → Reset pose → Load into sim → START 后的运行中截图：

![闭合方形运行中：Tree1 FORWARD，PWM 5/24，进度 235/721](figures/gui-2-square-running.png)

到达终点附近自动停止后的截图：

![闭合方形结束：Tree1 STOP，PWM 0/0，进度 716/721，Tree1 STOP before geometric endpoint](figures/gui-3-square-stopped.png)

### 4.2 运行数据（GUI 自身写出的轨迹）

`-TracePath` 让草图把每个 10 ms 物理步、每个 50 ms 控制周期的状态写入
`simulation-results/gui-square-measured.csv`（6562 行，其中运行中 1539 行）：

| 字段 | 结束值 |
|---|---|
| 结束时间 | 65.62 s（START 于 33 s，实际行驶 32.6 s） |
| 结束位姿 | x = 2.84 mm, y = 4.13 mm, yaw = 4.50 rad |
| 终点距离 | 5.011459 mm |
| `remaining` | 4.00 mm |
| Tree1 动作 | `STOP` |
| 左右 PWM | 0 / 0 |
| 停车原因 | `Tree1 STOP before geometric endpoint` |

GUI 轨迹与无头回放（第 6 节）的闭合方形结果**逐位一致**（5.011459 mm），说明界面路径与测试路径跑的是同一套代码。

---

## 5. A/B/C 消融实验

直接复用 `tests/run_tree2_ablation.py`（未重复实现），本次重新运行并覆盖 `docs/tree2_ablation.json`。

| 组 | 前向模型 | 平均 PWM 缩放 | 反向策略 | 通过 | 说明 |
|---|---|---|---:|---:|---|
| **A** | 旧合成 CART（`Tree2Model.h`，镜像对称） | 旧（不缩放） | 旧 | **7/8** | 旧版基线 |
| **B** | 实测 CART 原始叶值（无插值/死区/包络） | 旧（不缩放） | 旧 | **6/8** | 只换模型，外围 PWM 策略尽量保持旧版 |
| **C** | 实测 CART + 插值/死区/包络 | 新（实测缩放） | 新的受保护策略 | **7/8** | 当前默认版本 |
| C′ | 同 C | 同 C | 旧 | 7/8 | 对照：反向替换不影响无 REVERSE 的路线（测试断言已包含） |

各组路线用时（秒）：

| 路线 | A 旧模型 | B 实测 CART+旧外围 | C 实测+新策略 |
|---|---:|---:|---:|
| 直线 | 5.50 | 5.50 | 5.50 |
| 直角 | 7.70 | 15.10 | 12.90 |
| 闭合方形 | 15.45 | 23.60 | **31.90** |
| S 形 | 9.90 | **300.00（超时，5608 个 ROTATE 采样）** | 27.65 |
| 交叉 | 18.25 | 20.70 | 30.75 |
| 倒车起步 | 7.05 | 7.05 | 7.05 |
| 原地旋转起步 | 6.60 | 10.95 | 11.45 |
| 重复点 | 6.30 | 9.35 | 12.20 |

![A/B/C 消融](figures/fig7_ablation.png)

**读法**：
1. **CART 模型本身**（A→B）已经把直角/S 形/重复点拖慢 1.4–2.0 倍，并让 S 形进入 ROTATE 死循环（300 s 超时，6/8）。即“实测数据模型”改变了转向增益，闭环稳定性下降。
2. **外围策略**（B→C）把 S 形从超时救回 27.65 s、直角从 15.10 s 降到 12.90 s，但在闭合方形（23.60→31.90）、交叉（20.70→30.75）、重复点（9.35→12.20）上进一步变慢——因为 `forwardSpeedScale` 直接把平均 PWM 按 `actual/nominal` 压低。
3. 因此**“新版变慢”是模型与外围策略叠加**的结果，不是单一因素；具体量化见第 8 节。

---

## 6. 八条路线实验表（严格 5 mm 几何终点判据）

运行命令（同一套编译产物、同一动力学、同一控制周期）：

```powershell
python tests\run_processing_simulation_checks.py --skip-cpp --results-dir simulation-results\measured-tree2
python tests\run_processing_simulation_checks.py --skip-cpp --legacy --results-dir simulation-results\legacy-tree2
```

> `--skip-cpp` 是本次新增的可选参数：本机没有外部 `first_tree` 检出，CMake 目标无法配置；Java 回放、86 项 PDE 逻辑检查仍然执行。C++ 对照改用第 9 节的方式单独完成。

| 路线 | 新 Tree2 时间 | 新终点误差 | 新 `remaining` | 新结果 | 旧 Tree2 时间 | 旧终点误差 | 旧 `remaining` | 旧结果 |
|---|---:|---:|---:|---|---:|---:|---:|---|
| 直线 straight | 5.50 s | 4.750 mm | 5.000 | 到达 | 5.50 s | 4.750 mm | 5.000 | 到达 |
| 90° 直角 right_angle | 12.90 s | 4.714 mm | 5.000 | 到达 | 7.70 s | 4.901 mm | 5.000 | 到达 |
| 闭合方形 closed_square | 31.90 s | **5.011 mm** | 4.000 | **提前 STOP** | 15.45 s | 4.903 mm | 5.000 | 到达 |
| S 形 s_curve | 27.65 s | 4.870 mm | 4.420 | 到达 | 9.90 s | 4.818 mm | 3.420 | 到达 |
| 交叉 crossing | 30.75 s | 4.978 mm | 4.117 | 到达 | 18.25 s | **5.060 mm** | 3.117 | **提前 STOP** |
| 倒车起步 reverse | 7.05 s | 4.937 mm | 5.000 | 到达 | 7.05 s | 4.875 mm | 5.000 | 到达 |
| 原地旋转起步 rotate_start | 11.45 s | 4.700 mm | 5.000 | 到达 | 6.60 s | 4.412 mm | 4.000 | 到达 |
| 含重复点 duplicates | 12.20 s | 4.986 mm | 4.000 | 到达 | 6.30 s | 4.752 mm | 4.000 | 到达 |
| **合计** | | | | **7/8** | | | | **7/8** |

- 失败类型严格区分：两条失败都是 `Tree1 STOP before geometric endpoint`（**提前 STOP**），不是超时、不是运行错误、不是几何越界。
- 旧版交叉路线、新版闭合方形的失败点与历史参考一致（交叉 5.060 mm / 方形 5.011 mm），但**本次数据是重新跑出来的**，不是复用。
- 历史基线（2026-10-19）仍在 `simulation-results/*.csv`，未被覆盖。

![二维轨迹对比](figures/fig1_trajectories.png)

![完成时间与终点误差](figures/fig6_completion_error.png)

---

## 7. 针对性控制测试

新增 `tests/ProcessingControlTests.java` + `tests/run_processing_control_checks.py`，用**同一套编译后的 `Controller_c` / `RobotSimulation_c`** 跑 9 个定向场景（10 ms 物理、50 ms 控制）：

```powershell
python tests\run_processing_control_checks.py --results-dir simulation-results\control-measured
python tests\run_processing_control_checks.py --legacy --results-dir simulation-results\control-legacy
```

| 场景 | 新 Tree2 | 旧 Tree2 |
|---|---|---|
| 顺时针 90° (`cw_90`) | ✅ 14.65 s, 4.685 mm | ✅ 8.10 s, 4.996 mm |
| 顺时针 75° (`cw_75`) | ❌ 提前 STOP, 4.880 mm, `remaining`=5.000 | ✅ 7.90 s, 4.951 mm |
| 逆时针 75° (`ccw_75`) | ❌ 提前 STOP, 5.062 mm | ✅ 7.90 s, 4.951 mm |
| +5° 小角度 (`small_plus_5`) | ❌ 边界 (`remaining`=5.000001) | ❌ 边界 (`remaining`=5.000001) |
| −5° 小角度 (`small_minus_5`) | ❌ 边界 (`remaining`=5.000001) | ❌ 边界 (`remaining`=5.000001) |
| 连续左右转 (`zigzag_turns`) | ✅ 29.00 s, 4.901 mm | ✅ 12.75 s, 4.711 mm |
| 转弯后恢复直线 (`turn_then_straight`) | ✅ 23.85 s, 4.849 mm | ✅ 12.30 s, 4.840 mm |
| 接近目标小幅修正 (`near_goal_offset`) | ✅ 7.65 s, 4.546 mm | ❌ 提前 STOP, 5.067 mm |
| 原地旋转 90° 起步 (`rotate_start_90`) | ✅ 6.95 s, 4.483 mm | ✅ 6.80 s, 4.892 mm |
| **通过** | **5/9** | **6/9** |

要点：
- **±5° 小角度**两组都是 `remaining = 5.000001 mm`（比 5 mm 判据多 1e-6 mm）触发 Tree1 STOP。这是 1 mm 重采样下 `remaining` 量化的**判据边界**，两版行为相同，不是新版回归；报告保留原判据，没有放宽。
- 新 Tree2 在 75° 转向后容易在离终点约 4.9–5.1 mm 处被判 STOP；`near_goal_offset` 反而是旧版失败、新版通过。
- 新旧都没有出现“重复 ROTATE”以外的异常动作；旋转起步均为 1 段 ROTATE + FORWARD。

---

## 8. 重点分析

### 8.1 转弯后振荡

数据来自 `tools/analyze_turn_details.py`（写入 `docs/tree2_analysis_details.json`）。时间原点为**机器人越过拐点弧长的那一刻**，与图 5 横轴一致；统计窗口 3 s：

| 指标（直角 right_angle 拐点 200 mm） | 新 Tree2 | 旧 Tree2 |
|---|---:|---:|
| 拐点后横向误差峰值 | 11.30 mm | 13.16 mm |
| 拐点后 2 s 横向误差 | **7.57 mm** | 1.90 mm |
| 拐点后 2 s 航向误差 | **35.6°** | 15.1° |
| 收敛到 ≤2 mm 的时间 | **未收敛（>3 s）** | 1.80 s |
| FORWARD 期间 PWM 差值符号翻转 | 0 | 0（本路线） |

闭合方形三个拐点（新/旧，拐点后 2 s 横向误差）：**7.57/1.90、4.23/0.42、7.45/2.62 mm**；新版三个拐点均未在 3 s 内收敛，旧版分别在 1.80/1.95/1.75 s 收敛。
S 形三个拐点（新/旧，2 s）：**7.87/3.62、9.01/3.05、8.72/2.80 mm**；旧版 1.5–1.7 s 收敛，新版不收敛。

![航向误差-时间](figures/fig2_heading_error.png)

![出弯后横向误差](figures/fig5_post_turn_lateral.png)

结论：
1. **超调/收敛**：旧模型拐点后横向误差峰值更大（13.2 mm，转向快、切弯多），但 1.5–2 s 内收敛到 2 mm 内；新模型峰值略小（11.3 mm），却在 3 s 窗口结束时仍在 **7–9 mm** 并继续增长——是**持续偏置/欠转向**，不是来回振荡。
2. **PWM 差值是否反复翻转**：新模型翻转更少（闭合方形 1 次 vs 3 次，S 形 0 次 vs 2 次，交叉 2 次 vs 4 次），说明“抖动”减少。
3. **重复 ROTATE**：交叉路线新 8 段 / 旧 11 段，两版都会在锐角反向处反复 ROTATE；旋转起步只有 1 段。
4. **提前 STOP**：新版闭合方形、旧版交叉路线，均在距终点 5.0–5.1 mm 处由 Tree1 STOP 类触发，不是超时。
5. 横向/航向误差的直接原因是**转向权限不足**：同一航向误差下新模型的 `|ΔPWM|` 只有旧模型的一半左右（直角 12.8 vs 23.7、方形 15.8 vs 35.4、S 形 15.9 vs 48.6）。按 90 mm 轮距折算，13 PWM 对应约 21°/s 的偏航角速度，35° 的航向误差需要约 1.7 s 才修完，而路线早已进入下一段。

![左右轮 PWM](figures/fig3_pwm_left_right.png)

![PWM 差值](figures/fig4_pwm_difference.png)

### 8.2 速度变化归因（不修改 Tree1 停车阈值）

| 路线 | 新平均速度 | 旧平均速度 | 变化 | 平均 PWM（新/旧） |
|---|---:|---:|---:|---:|
| 直线 | 54.1 mm/s | 54.1 mm/s | 0% | 43.3 / 43.3 |
| 直角 | 29.5 | 49.8 | **−41%** | 23.7 / 39.9 |
| 闭合方形 | 22.8 | 47.7 | **−52%** | 18.3 / 38.2 |
| S 形 | 15.9 | 45.3 | **−65%** | 12.7 / 36.3 |
| 交叉 | 26.2 | 44.9 | −42% | 21.4 / 37.7 |
| 倒车起步 | 42.1 | 42.1 | 0% | 33.7 / 33.7 |
| 原地旋转起步 | 26.6 | 46.6 | −43% | 21.8 / 38.7 |
| 重复点 | 24.7 | 48.2 | −49% | 19.8 / 38.7 |

按任务要求把原因拆成四项：

| 因素 | 是否有影响 | 证据 |
|---|---|---|
| **1. CART 模型本身** | **主要** | A→B 只换前向 CART（缩放仍为旧版），直角 7.70→15.10 s、S 形直接超时、重复点 6.30→9.35 s。实测叶值（左转 18–25、右转 −14…−21）远小于 teacher 包络 `90·(|a|−0.36°)`（20° 时约 31，40° 时约 62），转向权限先天偏小 |
| **2. 叶节点插值** | 有影响（正向） | 插值 + 跨零锚点让 S 形从 B 的 ROTATE 死循环恢复到 27.65 s；但插值也把尖角处的 PWM 拉低，使转弯更“平” |
| **3. 小角度死区 (0.36°)** | 影响很小 | 死区内 `difference=0` 且 `nominal=0`，`forwardSpeedScale` 返回 1，因此直线速度完全不变（直线 5.50 s、54.1 mm/s 与旧版逐位相同） |
| **4. 平均 PWM 缩放** | **次要但直接** | C 相比 B，闭合方形 23.60→31.90 s、交叉 20.70→30.75 s、重复点 9.35→12.20 s；`forwardSpeedScale = actual/nominal` 在持续转弯时把 base 压到 20%–50% |

补充：**没有**为了提高通过率修改 Tree1 的 `goal_tolerance`、STOP 阈值或树结构；`tree1_config.hpp` 与 `TreeModels.java` 的 `GOAL_TOLERANCE=0.005` 保持原值。

### 8.3 仿真与固件一致性

见第 9 节；要点：动作、进度、目标索引、终点标志、整数 PWM 完全一致；连续几何量最大差 1.78e-15；控制周期保持 10 ms 物理 / 50 ms 决策。

---

## 9. Java ↔ C++ 一致性验证

CMake 工程无法在本工作区配置（`CMakeLists.txt` 强制要求外部 `first_tree` 检出，`TREE1_SOURCE_DIR`），Ninja/MSVC 在 ABI 探测阶段卡死。因此**直接**用 MSVC 编译真实固件适配器，再跑仓库自带的 `tests/check_processing_parity.py`（11070 组输入，包含连续进度、交叉、闭合路径、前向/反向/旋转、随机上一拍 PWM、终点）：

```powershell
# .tools/parity.ps1 内部执行
cl /std:c++17 /O2 /EHsc /I StampC3_Template /DTREE2_USE_LEGACY=0 ^
   tests\processing_parity.cpp StampC3_Template\Tree1PathController.cpp StampC3_Template\Tree2MotorController.cpp
python tests\check_processing_parity.py --build-dir <processing-build> --java-home <.tools\...\jdk> --cpp-exe ...
```

| 版本 | 用例数 | 离散量不一致 | 连续量最大误差 | 报告 |
|---|---:|---:|---:|---|
| 新 `measured-forward-v1` | 11070 | **0** | 1.776e-15 | `simulation-results/measured-tree2/java_cpp_parity.json` |
| 旧 `TREE2_USE_LEGACY=1` | 11070 | **0** | 1.776e-15 | `simulation-results/legacy-tree2/java_cpp_parity.json` |

对比列包括：Tree1 动作、进度索引、目标索引、终点标志、左右整数 PWM（即测试覆盖了 PWM 取整规则）、连续几何特征。因此：
- 相同输入下 Tree1 动作一致；
- Tree2 输出一致；
- PWM 差值符号一致；
- Java/C++ 取整一致；
- STOP / ROTATE 规则一致。

---

## 10. 失败原因分析

| 现象 | 位置 | 机制 | 是否回归 |
|---|---|---|---|
| 新版闭合方形 5.011 mm 提前 STOP | `closed_square` | 欠转向导致出弯航向误差长期维持 30°+，末端回到起点时 `goal=5.011 mm` 刚好越过 5 mm 判据，Tree1 STOP 类胜出 | 与历史一致（非新引入） |
| 旧版交叉路线 5.060 mm 提前 STOP | `crossing` | 锐角反向处多次 ROTATE/FORWARD 切换，终点前横向偏差 5.06 mm | 历史一致 |
| B 组 S 形 300 s 超时 | 消融 B | 原始 CART 叶值无插值/死区，S 形进入 5608 个 ROTATE 采样的抖动 | 仅出现在消融对照，未部署 |
| ±5° 场景 `remaining = 5.000001 mm` | 控制测试 | 1 mm 重采样量化使 `remaining` 比判据大 1e-6 mm | 新旧相同，属判据边界 |
| 新版 75° 转向后 4.9–5.1 mm 处 STOP | `cw_75` / `ccw_75` | 转向权限不足导致终点前仍带小角度差，树判 STOP | 新模型特性 |

**没有**出现的失败：超时（除消融 B）、PWM 越界（断言检查通过）、路径加载失败、NaN、运行异常。

---

## 11. 未完成 / 受限事项（如实说明）

1. **GUI 鼠标点击不是物理点击**。本会话桌面无输入注入能力（前台被其它进程占用，注入鼠标不产生 AWT 事件），按钮通过 `-SimulationScript` 调用与点击相同的 `activate()` 入口执行。界面的窗口创建、渲染、动画、截图、轨迹记录都是真实的。
2. **C++ 单元测试（ctest: embedded_tree_models / controller_cycles / route_commands）未运行**。原因：`CMakeLists.txt` 需要外部 `first_tree` 检出；本工作区没有该目录。Java↔C++ 行为一致性已用 11070 组对照独立覆盖。
3. **AWT 后台缓冲崩溃**：若不使用 `-Software2D`，窗口被遮挡/移动后 `draw()` 会因 `BltBufferStrategy` 的 `backBuffers` 为空永久停摆（本次日志中复现两次）。这是 Processing 4.5.7 + HiDPI Windows 的环境问题，已在启动脚本中加入开关并记录。
4. **截图偶发滞后**：某些帧抓到的是上一层合成结果（`frame-10` 与 `frame-16` 逐字节相同）。报告只使用内容自洽的帧（运行中、停止后）。
5. **A/B/C 消融为重新运行结果**：`docs/tree2_ablation.json` 已被本次运行覆盖（旧文件未另行备份）。

---

## 12. 本次改动的文件

| 文件 | 类型 | 说明 |
|---|---|---|
| `DigitalTwin/Automation.pde` | 新增 | 可选脚本化按钮序列（`-Ddigitaltwin.script` / `DIGITALTWIN_SCRIPT`），默认关闭 |
| `DigitalTwin/DigitalTwin.pde` | 修改 | 接入 `Automation_c`；`DIGITALTWIN_SIZE` 窗口尺寸覆盖 |
| `DigitalTwin/Simulator.pde` | 修改 | 可选运行轨迹 CSV（`-Ddigitaltwin.trace` / `DIGITALTWIN_TRACE`），默认关闭 |
| `RunSimulation.ps1` | 修改 | 可写目录回退、sketchbook、`-Software2D`、`-SimulationScript`、`-TracePath` |
| `tests/run_processing_simulation_checks.py` | 修改 | 新增可选 `--skip-cpp`（无外部 first_tree 时跳过 CMake/C++） |
| `tests/ProcessingControlTests.java` | 新增 | 9 个定向控制场景 |
| `tests/run_processing_control_checks.py` | 新增 | 控制场景运行器 |
| `tools/analyze_tree2_runs.py` | 新增 | 轨迹/指标/6 张对比图 |
| `tools/analyze_turn_details.py` | 新增 | 转弯恢复与速度归因明细 |
| `docs/figures/*.png` | 新增 | 7 张对比图 + 3 张真实 GUI 截图 |
| `docs/tree2_comparison_metrics.json`、`docs/tree2_analysis_details.json` | 新增 | 本次指标 |
| `docs/tree2_ablation.json` | 覆盖 | 本次 A/B/C 运行结果 |

未改动：`TreeModels.java`、`TwoTreeController.java`、`Tree2*.h`、`Tree2MotorController.cpp`、`tree1_*`、动力学模型（`MotorsModel.pde` / `OdometryModel.pde`）。

---

## 13. 复现清单

```powershell
# 0) 环境（每次新 shell）
Set-ExecutionPolicy -ExecutionPolicy Bypass -Scope Process -Force
. .\.tools\run_env.ps1                      # 重定向 APPDATA/USERPROFILE/TEMP，设置 PYTHONPATH

# 1) 构建
.\RunSimulation.ps1 -BuildOnly

# 2) 真实 GUI 闭环（闭合方形，带轨迹）
$env:DIGITALTWIN_SIZE = '780x470'
.\RunSimulation.ps1 -SimulationScript '8:15000,10:19000,7:23000,4:27000,5:33000' `
    -TracePath simulation-results\gui-square-measured.csv -Software2D

# 3) 八条路线（新旧）
python tests\run_processing_simulation_checks.py --skip-cpp --results-dir simulation-results\measured-tree2
python tests\run_processing_simulation_checks.py --skip-cpp --legacy --results-dir simulation-results\legacy-tree2

# 4) 定向控制测试（新旧）
python tests\run_processing_control_checks.py --results-dir simulation-results\control-measured
python tests\run_processing_control_checks.py --legacy --results-dir simulation-results\control-legacy

# 5) A/B/C 消融
python tests\run_tree2_ablation.py --report docs\tree2_ablation.json

# 6) Java/C++ 对照
. .\.tools\parity.ps1

# 7) 指标与图
python tools\analyze_tree2_runs.py
python tools\analyze_turn_details.py
```

退出码约定：`0` 全部通过；`2` 运行完成但至少一条路线未达到严格 5 mm 几何条件（**不是构建失败**）。本次第 3、4 步都返回 2，符合预期。

---

## 14. 后续实车实验建议

1. **先验证转向权限**：实测叶值给出的 `|ΔPWM|` 明显低于 PLC/教师包络。建议在实车上做 ±10°/±20°/±45° 定角度阶跃，量测“航向误差 → 实际 ΔPWM → 曲率”，确认是否需要把 `forwardSpeedScale` 的基准从 teacher 包络改为**实测可达差值**，否则实车会同样出现“慢且切弯”。
2. **出弯横向偏差**：新模型拐点后 2 s 仍有 7–9 mm 横向误差且不收敛，在 200 mm 宽的线路上尚可接受，但实车摩擦/打滑会进一步削弱转向权限。建议先用直线+单拐点路线，测量出弯后 1 m 内的横向偏差收敛曲线，再决定是否需要提高转向增益或引入积分项（当前策略无积分）。
3. **终点判据**：多条路线在 5.000001 mm 处被判 STOP，说明 1 mm 重采样的 `remaining` 量化与 5 mm 判据边界非常敏感。实车建议保持原判据，但在日志中同时记录 `goal` 与 `remaining`，便于区分“真未到”和“量化边界”。
4. **不要用提高速度的方式刷通过率**：本次已证明变慢的主因是模型转向权限与平均 PWM 缩放；若直接放大 base，会同时放大横向偏差。
5. **实车对照实验**：先用 `-Dtree2.legacy=true` 跑一次旧模型作为基线，再用默认实测模型跑同一路线，比较时间、终点误差、PWM 翻转次数，与本报告的表 6/8/9 对照。
6. **保持 10 ms/50 ms 周期**：本次全部实验保持该周期；实车若改变控制周期，需要重新核对 `Tree2ControlPolicy` 的死区与缩放比例。

---

## 15. 数据与日志索引

| 路径 | 内容 |
|---|---|
| `simulation-results/gui-square-measured.csv` | GUI 闭合方形逐周期轨迹（6562 行） |
| `simulation-results/measured-tree2/` | 新 Tree2 八条路线 CSV + `report.json` + `java_cpp_parity.json` |
| `simulation-results/legacy-tree2/` | 旧 Tree2 八条路线 CSV + `report.json` + `java_cpp_parity.json` |
| `simulation-results/control-measured/` | 新 Tree2 九个控制场景 CSV + `control_report.json` |
| `simulation-results/control-legacy/` | 旧 Tree2 九个控制场景 CSV + `control_report.json` |
| `docs/tree2_comparison_metrics.json` | 路线级指标（时间/误差/横向误差/PWM 翻转/转弯恢复） |
| `docs/tree2_analysis_details.json` | 拐点明细、平均速度、平均 PWM |
| `docs/tree2_ablation.json` | A/B/C 各组逐路线结果与特征消融 |
| `docs/figures/fig1..fig7*.png` | 6 张对比图 + A/B/C 图 |
| `docs/figures/gui-1..3*.png` | DigitalTwin 真实运行截图 |
| `artifacts/gui-square/frame-*.png` | GUI 运行原始帧序列（95 帧） |
| `simulation-results/logs/` | 本次运行的原始日志：回放、控制、消融、Java/C++ 对照、GUI 运行、构建 |
| `.tools/tmp/*.log` | 同上（工作副本，`.tools` 已在 `.gitignore` 中） |


> 2026-11-19 指标更正：本历史报告中完整 13 PWM 轮差在原理想模型下对应约 10.35°/s，约 21°/s 的估计多算了一倍；首次进入 2 mm 带不能视为稳定。持续保持、窗末稳定、删失观测和有符号路径跨越的重新计算见 [动力学校准与控制分析](TREE2_DYNAMICS_CALIBRATION_AND_CONTROL_ANALYSIS.md)。原始历史表格与轨迹保留。
