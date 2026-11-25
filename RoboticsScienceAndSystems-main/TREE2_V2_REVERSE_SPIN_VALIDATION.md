# Tree2 修复 v2：倒车防死锁 + 原地转圈（离线验证）

日期：2026‑11‑25。基础版本：git `e666378`（v1，前进方向的 LIFT/PIVOT）。
范围：源代码修改、编译、单元测试、DigitalTwin 离线闭环仿真。**没有烧录，没有连接小车。** Tree1 和 Tree2 的权重未改动，没有训练或调参。历史结果全部保留，本次结果在 `simulation-results/tree2-v2-reverse-spin-validation/`。

> ⚠ **倒车阈值没有经过验证。** 仓库里没有任何倒车地面数据，`REVERSE_LIMITS` 暂时按前进阈值镜像（左 26/22、右 27/25）。原地转圈时向后转的那个轮子也用这组值。上实车前必须先做架空阈值测量（`TREE2_PHYSICAL_FAILURE_ANALYSIS.md` 第 10 节第 1 阶段），再替换这组数值。

---

## 1. 修改内容

| 功能 | 规则 | 位置 |
|---|---|---|
| **倒车防死锁** | REVERSE 指令先取反，转到"行进方向"坐标系，用和前进完全相同的规则分配（爬行、LIFT、PIVOT、SPIN、停滞增益），阈值改用 `REVERSE_LIMITS`，最后再取反。离终点很近时以倒车爬行速度（≥ 26/27）继续后退，不会再掉进 −19/−19 这样的死区。 | `Tree2MotorFeasibility.h`：`allocateReverse()`（镜像实现）、`allocateAlong()`（方向无关的核心函数） |
| **原地转圈 SPIN（FORWARD/REVERSE）** | 当策略要求的曲率 c_req = \|d\|/(2·base) > 1，也就是内轮必须反转时，改为原地转圈：内轮向后、外轮向前，各自取 max(\|请求值\|, 该方向的最低值)。机器人绕中心转，弯角处不再积累横向偏移。例如实车停滞时的 (−4,16)，从静止起步时变为 (−26, 27)。 | `allocateAlong()` 中的 SPIN 分支 |
| **ROTATE 地板值** | Tree1 输出 ROTATE 时，两个轮子都至少达到各自方向的最低值，并带停滞增益。原来的 ±35 已经高于阈值，所以不变；只有小角度 ROTATE（例如 45×0.3 ≈ 14）会被抬到 (26/−27)。 | `allocateRotation()`；`Tree2MotorController.cpp` 的 ROTATE 分支 |
| **方向相关的最低值** | 每个轮子按自己的指令方向判断是否"正在这个方向转"（编码器增量符号一致）。正在转用 sustain 值，否则用 start 值；方向反转后必须重新起步。 | `wheelMinimum()` |
| 编译开关 | `TREE2_FEASIBILITY_SPIN`、`TREE2_FEASIBILITY_REVERSE`，默认都是 1，只在 `TREE2_MOTOR_FEASIBILITY=1` 时起作用。两者都设为 0 时，就是 v1（与 `e666378` 逐字节一致）。 | `Tree2MotorController.h` |
| Java 镜像 | `MotorFeasibility.java`（`allocateReverse`、`allocateRotation`、带 spin 参数的 `allocateForward`）；`TwoTreeController.java` 的 ROTATE 和 REVERSE 分支。系统属性 `tree2.feasibility.spin`、`tree2.feasibility.reverse`。 | `DigitalTwin/` |
| 仿真策略 | `AblationPolicy` 的 feasibility 字段从 0/1 扩展为 0/1/2（关闭 / v1 / v2） | `tests/offline_sim/` |

STOP 仍然最先处理，直接输出 (0,0) 并清空停滞状态。终点判据和 Tree1 没有改动。完整 diff：`simulation-results/tree2-v2-reverse-spin-validation/code_changes_v2.diff`。

---

## 2. 编译与一致性（`tests/test_results.txt`）

| 检查 | 结果 |
|---|---|
| C++ 完整 v2 构建 | 控制周期 263 项、路线协议 402 项、可行性 39,808 项，全部通过（`-Wall -Wextra -Wpedantic -fno-exceptions`，无警告） |
| v1 构建（SPIN=0，REVERSE=0） | 通过；在 11,070 组输入上与提交 `e666378` 的固件**逐字节相同** |
| 关闭可行性层 / legacy 构建 | 通过；关闭时与原始固件逐字节相同 |
| Java 与 C++ 一致性 | v2、v1、关闭三种配置各 11,070 例，离散差异均为 0 |
| 仿真策略与部署控制器 | 3 种动力学 × 3 个控制器，9/9 逐字节相同（`equivalence/equivalence.csv`） |
| v1 回归 | 本次 fix_v1 的 340 条轨迹与上一轮验证完全相同 |
| 未运行 | ESP32‑C3 交叉编译。请在 Windows 上执行 `pio run -e stampc3`，只编译，不上传 |

v2 相对 v1 改变的指令：11,070 组输入中，FORWARD 465 例（SPIN）、REVERSE 809 例；ROTATE 为 0 例（±35 本来就高于阈值）。

---

## 3. 闭环仿真结果

设置与上一轮完全相同：4 组 PWM 参数 × 5 种动力学 × 17 条路线；物理步长 10 ms，控制周期 50 ms，超时 300 s，终点 5 mm 严格判据。三个控制器同场对比：original（关闭）、fix_v1、fix_v2，共 1,020 次运行。

### 3.1 通过数（共 17 条）

| 参数组 | 动力学 | original | fix_v1 | **fix_v2** |
|---|---|---:|---:|---:|
| A 45/35 | ideal | 12 | 14 | 13 |
| | calibrated | 15 | 14 | **15** |
| | deadzone 20/23 | 0 | 10 | **15** |
| | deadzone evidence | 0 | 10 | **15** |
| | deadzone harsh | 0 | 13 | **16** |
| B 60/45 | ideal / calibrated | 11 / 13 | 11 / 14 | **15 / 16** |
| | 三种死区 | 1 / 1 / 0 | 10 / 10 / 12 | **16 / 16 / 15** |
| C 80/45 | ideal / calibrated | 8 / 14 | 8 / 12 | **11 / 16** |
| | 三种死区 | 4 / 4 / 4 | 8 / 8 / 13 | **16 / 16 / 15** |
| D 80/60 | ideal / calibrated | 8 / 13 | 9 / 12 | **11 / 16** |
| | 三种死区 | 4 / 4 / 4 | 8 / 8 / 13 | **16 / 16 / 16** |

**fix_v2 的所有失败都是 Tree1 提前 STOP**：Tree1 在目标距离 ≤ 5.07 mm 时判 STOP，但终点距离或剩余弧长略大于 5.0 mm，这是原有的终点边界问题。**倒车死锁 0 次，前进死锁 0 次，超时 0 次。**

### 3.2 各参数组汇总（5 种动力学合计，`config_ranking.csv`）

| 参数组 | 控制器 | 通过 /85 | 完成转弯 /110（其中倒车完成） | RMSE 中位数 mm | 最大横向 mm | 振荡合计 | FORWARD 停滞 s | REVERSE 停滞 s | 倒车死锁 | 提前 STOP | 超时 | ROTATE↔FORWARD | LIFT↔PIVOT | 倒车行驶 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A 45/35 | original | 27 | 51 (5) | 0.4* | 20.7 | 14 | 13,427 | 1,760 | 6 | 7 | 45 | 31 | 0 | 1,851 |
| A 45/35 | fix_v1 | 61 | 105 (21) | 11.7 | 25.4 | 66 | 125 | 3,172 | 11 | 13 | 11 | 372 | 347 | 3,340 |
| A 45/35 | **fix_v2** | **74** | **106 (12)** | **4.4** | **18.3** | 79 | 94 | **13.7** | **0** | 11 | **0** | **11** | 214 | **149** |
| B 60/45 | fix_v2 | **78** | 105 (14) | 6.3 | 18.9 | 77 | 93 | 13.8 | 0 | 7 | 0 | 13 | 185 | 159 |
| C 80/45 | fix_v2 | 74 | 106 (18) | 7.7 | 19.6 | 63 | 90 | 13.6 | 0 | 11 | 0 | 22 | 178 | 178 |
| D 80/60 | fix_v2 | 75 | 106 (16) | 7.7 | 21.1 | 65 | 93 | 6.6 | 0 | 10 | 0 | 23 | 173 | 160 |

\* 原控制器的 RMSE 很低，是因为在三种死区模型下车停在起步段附近，没有走到弯道，不代表跟踪精度好。
停滞时间：fix_v2 剩下的停滞秒数都发生在 harsh 假设（阈值高于控制器常数），以及刚换向后需要重新起步的短暂时刻，全部靠停滞增益恢复，**没有一次演变成死锁**。

### 3.3 重点路线（A 45/35，deadzone 20/23，fix_v2）

| 路线 | 结果 | 时间 s | 终点 mm | RMSE mm | 最大横向 mm | 航向超调 ° | 振荡 | 原地转圈 s | 倒车行驶 s |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| right_angle（左 90°） | PASS | 4.4 | 2.4 | 4.5 | 10.4 | 13.4 | 1 | 1.0 | 0 |
| cw_90（右 90°） | PASS | 5.0 | 3.1 | 4.5 | 10.1 | 13.5 | 1 | 0.8 | 0 |
| s_curve | PASS | 8.6 | 4.3 | 5.8 | 10.1 | 13.3 | 3 | 2.2 | 0 |
| zigzag_turns | PASS | 9.4 | 3.8 | 5.4 | 10.3 | 13.4 | 4 | 1.8 | 0 |
| turn_then_straight | PASS | 8.0 | 4.3 | 4.8 | 10.2 | 13.6 | 4 | 1.9 | 0 |
| closed_square | PASS（v1 倒车死锁） | 10.2 | 4.6 | 5.4 | 11.3 | 29.4 | 4 | 3.4 | 0 |
| crossing | PASS（v1 倒车死锁） | 19.6 | 4.5 | 3.5 | 9.7 | 0 | 3 | 1.6 | 16.4 |
| reverse | PASS（v1 倒车死锁） | 6.9 | 4.7 | 0 | 0 | 0 | 0 | 0 | 6.8 |
| rotate_start_90 | PASS（v1 倒车死锁） | 7.0 | 4.4 | 3.3 | 7.2 | 0 | 0 | 0.3 | 6.9 |
| straight | PASS | 2.2 | 4.7 | 0.4 | 0.6 | 0 | 0 | 0 | 0 |

对比 A 组 calibrated 下同一条 90° 弯：

| 控制器 | 最大横向 mm | 航向超调 ° |
|---|---:|---:|
| original | 18.0 | 22.5 |
| fix_v1 | 24.5 | 29.6 |
| fix_v2 | 10.4 | 13.4 |

v2 用时也更短（4.4 s，对比 6.6 s 和 5.5 s）。另外，在不进入倒车的路线上，v2 在死区模型下的轨迹与 calibrated 下逐值相同，说明死区从未被触发。

---

## 4. 上一轮新问题的状态

| 编号 | 问题 | v2 状态 |
|---|---|---|
| N1 | PIVOT 转过头后 Tree1 改走倒车（closed_square） | **基本消除。** 原地转圈不再积累偏移。A 组倒车行驶时间从 3,340 s 降到 149 s，剩下的是 reverse、rotate_start_90 和 crossing 这几条本来就需要倒车的路线；closed_square 全程前进通过 |
| N2 | LIFT↔PIVOT 来回切换 | **仍然存在。** A 组从 347 次降到 214 次，但根因（判据没有迟滞）没有改动 |
| N3 | ROTATE↔FORWARD 频繁切换 | **基本消除。** A 组从 372 次降到 11 次，原控制器是 31 次 |
| N4 | 倒车死锁 | **已消除。** 所有组合中均为 0 次（前提是倒车阈值假设成立） |
| N5 | Tree1 提前 STOP | **仍然存在。** 每组 7–11 次，是 fix_v2 唯一的失败原因 |
| N6 | 80 参数下终点横向偏差导致超时 | **在仿真中消除。** C、D 组超时为 0，因为弯道偏移从 75 mm 以上降到约 20 mm |
| 新 | crossing 的 135° 弯在 ideal 下航向超调 51°；closed_square 约 30° | 已记录。这两个都是急弯后接短路段的情况，尚未分析 |

**参数选择：** A 组（45/35，即仓库默认值）跟踪精度最好，RMSE 中位数 4.4 mm；B 组（60/45）通过数最多，78 对 74。两者的差别主要来自 Tree1 终点边界的偶然性。建议实车先用 A 组。

---

## 5. 可视化

- 340 张三控制器对照图：`figures/<参数组>/<动力学>/<路线>.png`。蓝色为 original，橙色为 fix_v1，绿色为 fix_v2；feasibility 状态子图新增 SPIN。
- 动画（gif 和 mp4，三个控制器并排）：`figures/animations/` 下的 `right_angle_…`、`cw_90_…`、`reverse_…`、`closed_square_A_45_35_deadzone_20_23`。
- 汇总图：`figures/summary_pass_counts.png`、`summary_tradeoffs.png`。
- 数据：`all_runs_metrics.csv`、`group_summary.csv`、`config_ranking.csv`、`all_turns.csv`，以及每次运行的完整轨迹 CSV。

---

## 6. 修改后的代码入口

### 固件

```
StampC3_Template.ino:56  controller.update()
└ Controller.cpp:211     runDecisionTrees()                 每 50 ms
  ├ Tree1PathController::step()                             FORWARD / REVERSE / ROTATE / STOP
  ├ Controller.cpp:234   tree2_motor::predict(..., 编码器增量, 停滞状态, 调试信息)
  │  └ Tree2MotorController.cpp
  │     ├ ROTATE  → tree2_feasibility::allocateRotation()   原地旋转地板值
  │     ├ FORWARD → allocateForward(..., allowSpin)         LIFT / PIVOT / SPIN
  │     └ REVERSE → allocateReverse(..., allowSpin)         镜像规则，防倒车死锁
  │        （以上都在 Tree2MotorFeasibility.h；核心为 allocateAlong()、wheelMinimum()）
  └ Controller.cpp:256   publishDebug()                     DBG 行，feasibility 字段含 SPIN_IN_PLACE
```

| 要改什么 | 位置 |
|---|---|
| 前进阈值 | `Tree2MotorFeasibility.h`：`FORWARD_LIMITS{{26,22},{27,25},2,10,3}` |
| **倒车阈值（未验证，实测后替换）** | `Tree2MotorFeasibility.h`：`REVERSE_LIMITS` |
| 开关 | `Tree2MotorController.h`：`TREE2_MOTOR_FEASIBILITY`、`TREE2_FEASIBILITY_SPIN`、`TREE2_FEASIBILITY_REVERSE` |
| 回滚到 v1 | 编译参数加 `-DTREE2_FEASIBILITY_SPIN=0 -DTREE2_FEASIBILITY_REVERSE=0` |
| 回滚到原版 | 使用 `stampc3_no_feasibility` 环境 |

### DigitalTwin

`Controller.pde:47` → `TwoTreeController.step()` → `motors()`。ROTATE、FORWARD 和 REVERSE 三个分支都会调用 `MotorFeasibility.java`。启动参数：`-Dtree2.feasibility.spin=false` 关闭原地转圈，`-Dtree2.feasibility.reverse=false` 关闭倒车约束。

### 复现

```
python3 tests/run_tree2_postfix_validation.py build --v2
python3 tests/run_tree2_postfix_validation.py equivalence --v2
python3 tests/run_tree2_postfix_validation.py rollouts --v2 --config A_45_35
python3 tests/run_tree2_postfix_validation.py metrics --v2 --config A_45_35
python3 tests/run_tree2_postfix_validation.py aggregate --v2
python3 tools/plot_tree2_postfix.py routes --v2 --config A_45_35 --dynamics deadzone_20_23
```
