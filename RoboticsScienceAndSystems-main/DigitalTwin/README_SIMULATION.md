# Processing 4 双树路线仿真

默认运行 **Simulation**。灰色小车由 Tree 1 + Tree 2 控制，紫色线显示仿真运动轨迹；课程原有的二维差速运动模型保留。物理更新周期 10 ms，双树决策周期 50 ms。地图上的黑线不决定路线，也不代表障碍物。

## 物理环境（2026-12-01 起为默认）

Simulation 默认使用**校准孪生体 + 物理环境**（`PhysicalEnvironment.java`）。课程原来的理想模型——线性电机、16/90 几何、直接读真值位姿——仍可按键切回。

物理环境包含以下内容，全部取自已有记录：

* 实测电机速度表 `MotorCalibration`；
* 死区：起步 23/25、维持 20/23、起步长尾，30 ms 起步、25 ms 速度滞后；
* 倒车速度为前进的 0.9 倍；
* 50 ms 执行延迟；
* 左轮速度 ×1.059；
* 位姿由整数编码器计数积分得到，与固件相同。

仿真停止时按键切换（切换后重新 Load into sim）：

| 键 | 孪生体 | 环境 |
|---|---|---|
| 1 | 未校准（r 16 mm, B 90 mm） | 理想 |
| 2 | 未校准 | 物理 |
| 3 | 校准（r 16.85 mm, B 86.888 mm） | 理想 |
| 4 | 校准 | 物理（默认） |

启动前也可以用环境变量设置：`DIGITALTWIN_TWIN=uncalibrated|calibrated`、`DIGITALTWIN_ENV=ideal|physical`、`DIGITALTWIN_PHYS_PROFILE=data|s1130`。`s1130` 使用 2026-11-30 实车日志中更高的、与负载相关的起步阈值。

界面中的物理环境与离线工具 `tests/offline_sim/FeedbackRollouts.java`（`est=counts dz.model=on dz.reverseScale=0.9 pert.actuationDelayMs=50 pert.leftGain=1.059`）逐决策一致。离线工具和自动测试不设置环境时，行为与以前完全相同。详见 `../../Not calibrated/reports/Uncalibrated_Digital_Twin_Reconstruction_Report.md` §10。

## 打开与操作

用 Processing 4 打开 `DigitalTwin.pde` 并点击运行。当前电脑也可以在上一级目录的 PowerShell 中运行 `./RunSimulation.ps1`，使用项目 `.tools` 内已从本机安装包解出的 Processing 4.5.7；无需安装 Gazebo。

1. 保持 **Simulation**，点击 **Square demo** 可加载方形示例，或用 **Points / Freehand** 自己画路线。
2. 点击 **Reset pose**，使仿真小车回到原点、车头朝 +X。
3. 点击 **Load into sim → START**。灰色小车执行路线，底部显示 Tree 1 动作、左右 PWM 和路线进度。
4. **STOP / 空格**立即停仿真。修改路线后重新 Load；按 **Reset pose** 后可重跑。

左键添加点、拖动点，右键删除点，Undo 撤销，中键平移，滚轮缩放。每条路线最多 256 个控制点、总长 4 米。车端和仿真均按 1 mm 重采样。STOP 重置进度，属于停止后重启，不是保持进度的暂停。运行中的路线不能编辑；**Load into sim** 可以停止当前仿真并重新加载草稿。

## 路线的前进与倒车方向

默认的连续路径控制器在每次开始时，用第一个有效位姿选择整趟行进方向。车头与所在路段的行进方向相差超过 105° 时倒车，其余情况以前进方式跟踪。垂直起步可以先原地转向。后续弯角的前视点仍可触发转向或单轮反转，整趟的前进或倒车选择保持一致。STOP 与重新加载会让下次起步重新判断。协议里的路线点仅含 x、y。

若需要在同一条路径中由控制器自行切换前进和倒车，仿真使用 JVM 参数 `-Dtree1.keepRouteDirection=false`，固件编译时使用 `-DTREE1_KEEP_ROUTE_DIRECTION=0`。历史回滚配置默认采用原来的逐步选择。

中途的锐角可能把沿路径 20 mm 的前视点折回车身附近。若剩余路线超过 40 mm 且前视点离车不足 10 mm，控制器可沿同一条路线再向前查找，总前视弧长最多 40 mm，路线进度仍由原算法决定。

在最后一个前视点，若车辆正接近终点且已进入容差外的最后一个采样间隔，控制器可继续接近最多 10 个决策周期。几何终点仍需同时满足目标距离和剩余路程均不超过 5 mm。手动 STOP、断连停车与电机限幅由原有控制流程处理。

## 实车连接与操作

点击 **Physical TCP** 才会尝试连接机器人。默认仿真模式不会连接实车；切换目标前必须停车。实车使用 **Upload route → START**，重新选择目标后需要重新加载或上传。原有 WiFi/TCP 遥测、橙色实车轨迹、G 键遥测图保留。模拟小车不会因收到实车启动信号而自行启动。

## 实测 Tree2 与旧版仿真

默认版本为 `measured-forward-v1`。八条理想动力学路线中，新旧版各有七条达到几何终点，新版闭合方形在 5.011 mm 处收到 Tree1 STOP。两版的路线时间、误差和复现命令见[训练报告](../docs/TREE2_RETRAINING_REPORT.md)。

## 2026-10-19 合成 Tree2 基线

已使用真实 Processing 4.5.7 编译器编译完整草图；自动闭环测试直接调用编译后的 `Controller_c`、`RobotSimulation_c`、`MotorsModel_c` 和 `OdometryModel_c`，不使用另一套 Python 动力学。

| 路线 | 严格 5 mm 终点检查 | 仿真用时 | 终点距离 |
|---|---|---:|---:|
| 直线 | 通过 | 5.50 s | 4.750 mm |
| 直角转弯 | 通过 | 7.70 s | 4.901 mm |
| 闭合方形 | 通过 | 15.45 s | 4.903 mm |
| S 形折线 | 通过 | 9.90 s | 4.818 mm |
| 交叉路线 | **未通过**，Tree 1 提前 STOP | 18.25 s | 5.060 mm |
| 初始车头反向、倒车 | 通过 | 7.05 s | 4.875 mm |
| 初始原地转向 | 通过 | 6.60 s | 4.412 mm |
| 含重复点的折线 | 通过 | 6.30 s | 4.752 mm |

本轮 **7/8** 达到严格终点条件。交叉路线并未跳过交叉路段；它在终点附近由已训练 Tree 1 的 STOP 类提前停车，约比 5 mm 条件多 0.06 mm。保留此结果，没有修改阈值或忽略失败。界面会显示 `Tree1 STOP before geometric endpoint`。

Java 与实际 C++ 适配器对照 **11070 组**：动作、进度、目标索引、终点状态、整数 PWM 均无差异；连续几何量最大误差约 1.78e-15。另有 **86 项**鼠标、模式选择和 TCP 协议逻辑检查及原有 3 组 C++ 测试。

该历史基线的逐步轨迹位于上一级 `simulation-results/`。课程运动模型采用理想线性电机响应，实车的摩擦、打滑和时延需要独立测量。

## 重跑检查和同步模型

在上一级项目目录运行（Python 路径按本机布局）：

```powershell
& ../../second_decision_tree/.venv/Scripts/python.exe tests/run_processing_simulation_checks.py --tree1-source ../../first_tree --cpp-build-dir build-host/tree2-v1 --results-dir build-host/tree2-v1/verification
```

退出码 2 表示测试完成但至少一条路线未达到严格终点条件，失败详情仍会写入报告。其他编译或断言错误会中止检查。

训练命令会调用 `tools/export_processing_models.py` 更新 `TreeModels.java` 并记录 C++ 模型和控制规则的 SHA256。`TwoTreeController.java` 实现与固件对应的连续进度、特征和 PWM 分配。

## 可复现的 GUI 运行与运行轨迹

`RunSimulation.ps1` 增加了三个可选参数，默认行为不变：

```powershell
# 脚本化按钮 + 轨迹 CSV + 软件 2D（无人值守桌面 / 远程会话）
$env:DIGITALTWIN_SIZE = '780x470'
.\RunSimulation.ps1 -SimulationScript '8:15000,10:19000,7:23000,4:27000,5:33000' `
    -TracePath simulation-results\gui-square-measured.csv -Software2D
```

| 参数 / 环境变量 | 作用 |
|---|---|
| `-SimulationScript "编号:延时ms,..."`（`DIGITALTWIN_SCRIPT`） | 按延时调用与鼠标点击相同的 `RouteEditor_c.activate()`，编号即界面按钮顺序（8 Simulation、10 Square demo、7 Reset pose、4 Load into sim、5 START） |
| `-TracePath PATH`（`DIGITALTWIN_TRACE`） | 每个 10 ms 物理步写一行 `t_ms,x_mm,y_mm,yaw_rad,tree1_action,left_pwm,right_pwm,diff_pwm,progress,...` |
| `-Software2D` | 通过 `_JAVA_OPTIONS=-Dsun.java2d.d3d=false` 关闭 D3D 管线；Processing 4.5.7 在 HiDPI 桌面上移动/遮挡窗口后会出现 `BltBufferStrategy ... backBuffers is null` 崩溃，`draw()` 会永久停摆 |
| `DIGITALTWIN_SIZE=WIDTHxHEIGHT` | 覆盖窗口尺寸（草图单位）。200% 缩放下 `780x470` 等于 1560×940 物理像素，能完整显示底部按钮 |

`RunSimulation.ps1` 在系统 `%APPDATA%` / `HOME` 不可写时会自动把 Processing 设置目录和 sketchbook 重定向到 `.tools/host`，避免 `Settings issues` / `You forgot your sketchbook` 启动失败。

新旧模型对照的完整结果、A/B/C 消融和 Java/C++ 一致性数据见上一级 `docs/DIGITAL_TWIN_TREE2_COMPARISON.md`。
