# Tree2 实车转弯停滞故障分析报告

日期：2026-11-25。工程：`RoboticsScienceAndSystems-main`。
范围：代码审计、源代码修改、离线仿真、编译与单元测试。**本次没有烧录固件，没有连接小车，没有发送任何电机指令，也没有运行硬件测试。** 原始标定数据、实车日志、模型权重（`Tree2MeasuredModel.h`）和历史实验结果均未修改。

证据等级标注（贯穿全文）：

- **【数据证实】**：由实车日志或标定数据直接计算得出，可复算。
- **【代码证实】**：用仓库中的真实代码重放或单元测试确认。
- **【推断】**：由数据和代码推出，但缺少直接观测（例如没有拿到实车所用的固件源码）。
- **【未验证假设】**：仿真用的模型假设，需要实车数据确认。

---

## 0. 结论摘要

1. **【代码证实】停滞指令的来源。** 停滞时的 (−4,16) 和 (−3,18) 来自 FORWARD 分支，而不是 ROTATE。用仓库中的 `Tree1PathController` 和 measured‑forward‑v1 Tree2 重放日志位姿，两次实车运行分别有 **98.7%**（296/300）和 **98.5%**（203/206）的指令逐值一致；停滞段 100% 一致，其余全部在 ±2 以内。
2. **【代码证实】停滞时的分支和数值。** 航向误差为 −66.90°（PWM 80 那次）和 −62.76°（另一次），落在 CART 叶节点 2，Tree2 原始预测 19.55 / 20.14 PWM。
   - 基础 PWM 由四项相乘得到：`FORWARD_PWM × cos(δ) × 距离缩放 × forwardSpeedScale`，即 `80 × 0.392 × 1 × 0.187 = 5.87`。
   - 左右轮按 `base ∓ diff/2` 分配，得到 (−4,16)，两个轮子都落在死区（20/23）以内。
3. **【代码证实】停滞会永久持续。** 车停住后，位姿不再变化，Tree1 和 Tree2 每 50 ms 收到完全相同的输入，输出同一条无效指令。原控制链中没有任何死区补偿，也没有停滞检测或恢复逻辑。
4. **【数据+代码证实】提高基础 PWM 解决不了问题。** 在 −66.9° 时 base = 0.0734 × FORWARD_PWM。要让内轮 base − 9.77 ≥ 20，FORWARD_PWM 需要 ≥ 406。
5. **【推断】实车固件参数与仓库不同。** 实车运行的固件为 FORWARD_PWM=80，ROTATE_PWM_LIMIT 分别为 45 和 60；仓库是 45/35。依据是参数辨识：只有 FORWARD_PWM=80 能复现日志，45 或 60 的匹配率只有 0–2.4%。
   - 你称为"PWM 60"的那份日志（`physical-1795627938649.csv`），直行同样约 80/80，60 是旋转限幅。
   - 它与原需求表中"PWM 60"一行的数值（−6/13 出现 763 次、停滞 37.597 s、最终 50.37°）不符。该行引用的 `physical-1795627526363.csv` 没有提供，**未核实**。
6. **【数据+代码证实】仿真为什么正常。** ideal 和 calibrated 两种动力学都没有静摩擦或死区，任何非零 PWM 都会转动。把实车同样的 PWM 序列开环回放进去，两个模型分别会继续转到 240° 和 446°，而实车停在 38°。
7. **修复方式。** 在 PWM 分配层加入基于实测阈值的可行性约束（`Tree2MotorFeasibility.h`）。不改 Tree2 权重，不重新训练，也不改倒车策略。新增 `DBG` 调试遥测行。
   - 离线结果：在三种死区假设下，**FORWARD 停滞时间从约 4,475 s 降为 0 s**（17 条路线合计；阈值高于控制器常数的 harsh 假设下降为 125 s）；严格 5 mm 判据下的通过数从 0/17 提高到 10–13/17。
   - 剩余失败来自两类：没有标定数据、因而未改动的 REVERSE 死区，以及原有的 Tree1 终点边界提前 STOP。
   - 代价：无死区模型下，跟踪 RMSE 和转弯后的振荡次数有所上升，详见第 9 节。

---

## 1. 实车故障现象及复现条件

### 1.1 数据文件

| 文件 | SHA‑256 | 文件名时间戳 (UTC) | 本报告称呼 |
|---|---|---|---|
| `hardware_tests/tree2_physical_runs/physical-1795627750891.csv` | `490e41b52d5916892e1b762acd3f24b6ca3b7f7a03cee9bc293253f5c216a59d` | 2026‑11‑25 17:29:10 | Run 80/45（你标注为 PWM 80） |
| `hardware_tests/tree2_physical_runs/physical-1795627938649.csv` | `942935e7a3421422809971364fbf8966f52e3f232295a184724699dfdf82555c` | 2026‑11‑25 17:32:18 | Run 80/60（你标注为 PWM 60） |
| `physical-1795627526363.csv`（需求中提到） | — | 17:25:26 | **未提供，未分析** |

列含义与固件 `Controller.cpp::publishTelemetry` 的 14 字段一致：`t_ms, x_mm, y_mm, yaw_rad, left_pwm, right_pwm, encoder_left, encoder_right, sensor1..5, signal`。

- `left_pwm/right_pwm` 是上一次成功写入底盘的指令。
- `yaw_rad` 是里程计车体航向（逆时针为正）。**它不是 Tree2 的输入。** Tree2 的输入是 Tree1 计算的、指向 20 mm 前视目标点的顺时针航向误差，本报告用重放得到这个值（第 4 节）。

### 1.2 复现条件（两次相同）

- 路线：(0,0)→(200,0)→(200,180)，即左转 90°。这是重放匹配率最高的路线【推断】，与 DigitalTwin 的 `right_angle` 路线相同。
- 过程：直行段 PWM 约 80，速度约 270 mm/s（每 50 ms 约 13.5 mm）。到达拐角后 Tree1 进入 ROTATE，输出 −45/45 或 −60/60，持续 4 个决策周期（200 ms）。然后 Tree1 切回 FORWARD，PWM 跳到 (−5,14)，随后稳定在 (−4,16) 或 (−3,18)。
- 停滞：约 200–250 ms 后编码器完全停止，直到操作者把 signal 置 0。

---

## 2. 两次运行的定量对比【数据证实】

计算脚本：`tools/analyze_physical_runs.py`；结果：`simulation-results/tree2-stall-fix/physical/physical_runs.json`。

| 指标 | Run 80/45（"PWM 80"） | Run 80/60（"PWM 60"） |
|---|---:|---:|
| 直行段平均指令 L/R | 81.2 / 78.1 | 81.6 / 78.2 |
| 直行速度（编码器，中位数） | 269 mm/s | 272 mm/s |
| 原地旋转指令 L/R | −45 / 45（4 行） | −60 / 60（4 行） |
| 旋转期间平均 yaw 速率 | 133 °/s | 188 °/s |
| 进入旋转时 yaw | 1.43° | 0.36° |
| 退出旋转时 yaw | **34.65°** | **47.33°** |
| 退出时 Tree1 航向误差（重放） | −72.31° | −71.22° |
| 退出后第一条指令 | (−5, 14) | (−5, 14) |
| 主要低 PWM 指令 | **(−4, 16)，279 行** | **(−3, 18)，183 行** |
| 编码器开始持续静止的时刻 | START 后 1.20 s | START 后 1.21 s |
| 双轮编码器连续静止时长 | 13.76 s（276 行） | 9.06 s（182 行） |
| 旋转后惯性滑行（左/右 counts） | −27 / +34 | −31 / +43 |
| 停滞时 yaw = 最终 yaw | 38.22° | 51.26° |
| 是否完成转弯 | 否 | 否 |

停滞时长的口径是"最后一次编码器变化之后、到 signal=0 之前"。你给出的 13.811 s 与本表的 13.761 s 相差一个采样周期（50 ms），属于起点定义不同。

**提高 ROTATE 限幅（45→60）的效果：** 旋转更快，滑行更远，退出时 yaw 多出约 13°。但退出时的 Tree1 航向误差几乎相同（−72° 对 −71°），因为退出条件是 Tree1 的固定阈值。之后两次都进入同一个 FORWARD 死锁。

---

## 3. 图表

- `docs/figures/tree2_physical/fig1_physical_timeseries_zoom.png`：两次运行开始后 4 s 的四行图。
  - 第一行：PWM（实线为日志，圆点为仓库代码重放结果，浅色带为 ±20 和 ±23 死区）。
  - 第二行：车体 yaw 与 Tree1 航向误差（含 76.56° ROTATE 阈值线）。
  - 第三行：yaw 速率。
  - 第四行：左右编码器每 50 ms 增量。
  - 灰色区间为 Tree1 ROTATE。
- `fig2_physical_full_run.png`：全程 PWM 与累计编码器。
- `fig3_open_loop_model_vs_physical.png`：同一 PWM 序列在 ideal、calibrated、死区三种模型中的 yaw，与实车对比（第 7 节）。
- `fig4_sim_right_angle_physical_80_45.png`、`fig4_sim_right_angle_repo_45_35.png`：直角路线的仿真闭环对比，A 为原策略，B 为加入约束后。
- `fig5_ablation_repo_45_35.png`、`fig5_ablation_physical_80_45.png`：消融实验的通过数。

---

## 4. PWM 突变时刻与源代码分支的对应关系【代码证实】

### 4.1 方法

`tests/offline_sim/physical_replay_probe.cpp` 链接仓库中真实的 `Tree1PathController.cpp`、`Tree2ControlPolicy.h` 和 `Tree2MeasuredModel.h`，把日志位姿（mm→m，yaw 原样）按时间顺序输入。FORWARD_PWM 和 ROTATE 限幅作为参数（实车固件与仓库不同）。

- 当参数取 45/35 时，每一行都与真实的 `tree2_motor::predict()` 逐值核对，全部一致，用来证明重放代码本身和固件相同。
- 决策与遥测并不在同一个 10 ms 时刻，因此在日志位姿之间线性插值，并搜索 0–40 ms 的决策提前量。

参数辨识结果（每组参数在最佳提前量下的逐值匹配率；文件 `*_parameter_fit.csv`）：

| FORWARD_PWM \ ROTATE 限幅 | 35 | 45 | 60 |
|---|---:|---:|---:|
| Run 80/45：45 | 0.0% | 1.3% | 0.0% |
| Run 80/45：60 | 0.0% | 1.3% | 0.0% |
| Run 80/45：**80** | 97.7% | **98.7%** | 97.7% |
| Run 80/60：45 | 0.0% | 0.0% | 1.9% |
| Run 80/60：60 | 0.5% | 0.5% | 2.4% |
| Run 80/60：**80** | 96.6% | 96.6% | **98.5%** |

不匹配的行全部出现在状态切换的那一帧，例如进入 ROTATE 那一行：重放得到 −75.0°，刚好低于 76.56° 阈值。这是时间对齐误差，不是公式差异。逐行结果见 `*_branch_trace.csv`，其中包含动作、航向误差、叶节点、原始预测、包络、各缩放因子、base 和预测指令，对应需求中的全部调试量。

### 4.2 Run 80/45 时间线（START = 30539 ms）

| 时刻 | 日志 L/R | Tree1 动作 / 航向误差 δ（顺时针为正） | 分支与公式 |
|---|---|---|---|
| 0–0.70 s | 82/77 … 75/84 | FORWARD，\|δ\| < 12.5° | 叶节点 4/5，δ 很小时 forwardSpeedScale = 1，base ≈ 80·cos δ |
| 0.75 s | 13/32 | FORWARD，δ ≈ −33° | base 降到约 22：forwardSpeedScale = 18.4/51.5 ≈ 0.36 |
| 0.80–0.95 s | −45/45 ×4 | ROTATE，δ ≈ −85° | `Tree2MotorController.cpp:35-41`，turn = clamp(45·δ, ±45) |
| 1.00 s | −5/14 | FORWARD，δ = −72.3° | 退出 ROTATE：Tree1 节点 3（`tree1_model.hpp:18`），\|δ\| ≤ 1.3362 rad = 76.56° |
| 1.05 s 起 | −4/16 ×279 | FORWARD，δ = −66.90°（恒定） | 叶节点 2；base = 80×0.3923×1×0.1870 = 5.87 |

### 4.3 停滞点的逐级数值（Run 80/45，δ = −1.16765 rad）

| 步骤 | 代码位置（修改前，HEAD） | 数值 |
|---|---|---|
| 角度规约 | `Tree2MotorController.cpp:28-31` | −1.16765 rad（左转为负） |
| 叶节点查找 | `Tree2ControlPolicy.h:17-25`，`leafIndex` | 叶节点 2：(−1.2264, −0.9287]，叶均值 20.471（`Tree2MeasuredModel.h:9`） |
| 叶间插值 | `Tree2ControlPolicy.h:29-41` | 叶节点 1（中心 −1.3484，值 18.064）与叶节点 2（中心 −1.0547，值 20.471），t = 0.615，结果 **19.545** |
| 包络 | `Tree2ControlPolicy.h:48,50` | 90×(1.1677−0.00628) = 104.52，不起作用 |
| Tree2 预测（右轮减左轮） | `Tree2ControlPolicy.h:50` | **+19.55**（右轮快，左转方向正确） |
| 余弦缩放 | `Tree2MotorController.cpp:61-63` | cos(−66.9°) = **0.3923** |
| 距离缩放 | 同上 | max(goal, remaining)/20 mm，取上限 1 → **1** |
| forwardSpeedScale | `Tree2ControlPolicy.h:62-66` | nominal = min(90·(\|δ\|−0.00628), 140) = 104.52；actual = 19.55；**0.1870** |
| base | `Tree2MotorController.cpp:61-65` | 80 × 0.3923 × 1 × 0.1870 = **5.87** |
| 差速限幅 | `Tree2MotorController.cpp:70-71` | ±2·(100−5.87) = ±188，不起作用 |
| 左右轮分配与取整 | `Tree2MotorController.cpp:72`，`lround` | (5.87 − 9.77, 5.87 + 9.77) = (−3.90, 15.64) → **(−4, 16)** |
| 死区补偿 | — | **原代码中不存在** |
| 写入底盘 | `Controller.cpp:218-224` | `setMotorPWM(−4, 16)` |

Run 80/60 停滞点：δ = −62.76°，叶节点 2，插值 20.14，cos = 0.4578，S = 0.2055，base = 7.52 → (−2.55, 17.59) → **(−3, 18)**。

---

## 5. 根本原因分析

### 5.1 直接原因【代码证实】

`forwardSpeedScale`（`Tree2ControlPolicy.h:62-66`，`nominal = min(90·(|δ|−deadband), 140)`，`scale = |diff|/nominal`）和余弦缩放（`Tree2MotorController.cpp:62`）在大航向误差时把 base 压到个位数。与此同时，Tree2 的差速保持在训练标签的量级（约 15–25）。`base ∓ diff/2` 于是产生一个负的内轮和一个约 15 的外轮，两个轮子都低于死区，车停住。

三种缩放各自的贡献（FORWARD_PWM=80，δ = −66.9°）：

| 变体 | base | 指令 | 结果 |
|---|---:|---|---|
| 全部缩放（原代码） | 5.87 | (−4, 16) | 双轮死区 |
| 去掉 forwardSpeedScale | 31.38 | (22, 41) | 左轮 22，仅高于死区 2 PWM |
| 去掉 cos | 14.96 | (5, 25) | 左轮在死区内 |
| 距离缩放 | 1（远离终点时不起作用） | — | 只在离终点 20 mm 以内起作用 |

以仓库参数 45 在全角度网格上计算（`audit/speed_scale_contribution.csv`）：原代码在 |δ| ≥ 30–35° 时双轮都低于实际运行下限；去掉 S 后要到 75° 才出现；只去掉 cos 则从 35–40° 开始。**forwardSpeedScale 是主要因素，cos 是次要因素。**

### 5.2 逐项回答需求中的问题

**Q1 为什么原地旋转输出总是 −45/45，不随基础 PWM 变化？【代码证实】**
ROTATE 分支（`Tree2MotorController.cpp:35-41`）的公式是 `turn = clamp(45·δ, ±ROTATE_PWM_LIMIT)`，不含 FORWARD_PWM。Tree1 只在 |δ| > 76.56° 时选 ROTATE，此时 45·|δ| ≥ 60.1，因此只要限幅 ≤ 60，输出就恒等于限幅值。仓库中限幅为 35（`Tree2MotorController.h:21`）；日志中出现 45 和 60，说明实车固件改过这个常数【推断】。

**Q2 为什么转弯没完成就退出了高 PWM 旋转？【代码证实】**
退出条件是 Tree1 的 `|heading_error| ≤ 1.3362 rad`（`tree1_model.hpp:18`，节点 3）。这里的 heading error 指向 20 mm 前视目标点，并不表示转弯已经完成。另外，直行时车速约 270 mm/s，越过拐角 5.5 mm 和 8.9 mm，目标方向因此变成 105°/114°，而不是 90°。所以车体 yaw 才转到 34.65°/47.33° 时，误差就已经低于 76.56°。ROTATE 只持续了 200 ms。

**Q3 −45/45 突降到 −6/13 或 −4/16，由哪个分支、哪个叶节点、哪个公式造成？【代码证实】**
FORWARD 分支，measured CART 叶节点 2（在叶节点 1 和 2 之间插值），base 公式见 `Tree2MotorController.cpp:61-65`，forwardSpeedScale 见 `Tree2ControlPolicy.h:62-66`，逐级数值见 4.3 节。第一条 (−5,14) 对应 δ = −72.3°；需求文档列出的 (−6,13) 在仓库参数 45 下对应 δ ≈ −65.5°（`audit/anomaly_match_measured_v1.csv`）。8 组异常指令在距离缩放为 1 时全部能由 measured‑v1 产生；legacy 模型只有在离终点 1–5 mm 处才可能产生这些值。

**Q4 有没有归一化、反归一化、整数截断、错误缩放、符号翻转或限幅问题？**

- 符号：没有翻转【代码证实】。左转 δ<0 → diff>0 → 右轮快，与里程计约定一致，两次运行都在朝正确方向转。
- 取整：`lround` 对称取整，误差 ≤ 0.5 PWM，不是原因。
- 限幅：差速限幅（±188）在停滞点不起作用。
- **错误缩放：存在【代码证实，语义判断属推断】。** forwardSpeedScale 用 Tree2 的实测预测值（约 20，来自真实采集标签）除以合成教师模型的包络 nominal（90 PWM/rad，约 105）。两者单位都是 PWM，但来自不同模型，这个比值并不代表真实曲率不足的程度，却被当作曲率补偿把 base 缩小了 5 倍。
- 没有发现单位或归一化错误：Tree1 输出 rad，叶节点阈值也是 rad；里程计 mm→m 在 `Controller.cpp:209-211` 正确换算。

**Q5 训练数据是否被污染？【数据证实】** 没有发现污染，结果见 `audit/phase1_audit.json`。

- 重复：1 组三联文件 `L_05(1)` 与原文件逐字节相同，已被加载器排除。
- 泄漏：36 个会话按目标角度整块划分，没有会话跨集合。
- 方向错误标签：0 条。
- 无效 PWM：全部为 ±100 以内的整数（加载器已校验）。
- 失速样本：TURN 段 43,198 行中，内轮速度为 0 的只有 2 行；STRAIGHT 段有 2,854 行（左）和 2,934 行（右）速度为 0，都是起步阶段遥测滞后约 100 ms 所致，不是持续失速。
- 低于电机死区的样本：没有。所有非零 PWM 都 ≥ 22（左）和 ≥ 25（右），高于 20/23。

**真正的问题是覆盖范围和标签含义，不是污染**，详见第 6 节。

**Q6 死区补偿是缺失、未执行，还是被后续逻辑覆盖？【代码证实】** 完全缺失。原链路是 Tree1 → `tree2_motor::predict` → `setMotorPWM`，中间没有任何最小 PWM 处理。`Robot.cpp` 写 I²C 时也没有。所以不存在"被覆盖"的情况。

**Q7 控制器会不会一直输出无效 PWM、又无法主动恢复？【代码+数据证实】** 会。

- measured‑v1 的前进分支不使用历史 PWM（`Tree2ControlPolicy.h:49-50`），是一个无记忆的映射。
- 车停住后位姿不变，Tree1 的进度和前视目标也不变，于是每 50 ms 得到同一个 δ 和同一条指令，形成固定点。日志中 276 行和 182 行里 δ 和指令都恒定。
- `Controller.cpp` 只会在以下情况离开 FOLLOWING_PATH：到达终点（STOP）、出错、远程心跳超时、或 signal=0。编码器可读却不动，不在其中。

**Q8 仿真是否忽略了静摩擦、电机死区和启动转矩？【代码+数据证实】** 是。

- ideal 模型是 `map(PWM, ±200, ±0.25 mm/ms)`，过原点的直线（`MotorsModel.pde`）。
- calibrated 模型在 0 到支持区下限之间用经过原点的直线桥接；负 PWM 退回 ideal（`MotorCalibration.java`）。
- 两者都没有停止状态、起步阈值和滑行。把日志 PWM 开环回放（第 7 节），两个模型都在 (−4,16) 下持续转动。

### 5.3 根因层级

1. **控制设计【代码证实】。** 前进 base 的乘法缩放链（cos × 距离 × forwardSpeedScale）没有任何物理可行性下限。forwardSpeedScale 用跨模型的比值缩小 base。
2. **状态切换【代码证实】。** Tree1 在 |δ| = 76.56° 时把仍然很大的航向误差交给 FORWARD，而 FORWARD 在 60–76° 区间恰好输出最小的 base。
3. **缺少执行器约束和故障恢复【代码证实】。** 没有死区补偿，没有起步和持续阈值的区分，也没有编码器停滞检测。
4. **验证盲区【数据证实】。** 两种仿真动力学都不能产生停滞，所以闭环仿真"通过"并不代表实车能通过。
5. **固件参数漂移【推断】。** 实车固件把 FORWARD_PWM 和 ROTATE 限幅改成了 80/45、80/60，仓库是 45/35；而且 80 在仿真中还会导致冲过终点（9.3 节）。

---

## 6. 训练数据质量与模型有效性【数据证实】

- 采集控制器在整个 TURN 段固定目标轮速：左转为左 40 / 右 120 mm/s，720 次试验全部如此。内轮 PWM 被钉在下限（左 22、右 25，在全部 43,198 行 TURN 中），外轮做速度闭环调节。
- 因此标签"右轮减左轮 PWM"只是这个速度调节器的输出，和剩余角度几乎无关：单次试验内两者相关系数的中位数是 −0.11；按角度分箱，左转均值从 18.3（0–10°）缓慢升到 23.3（80–95°）。这就是 12 个叶节点数值几乎平坦（14–25）的原因。
- 训练时的工作点：base 为 31–32 PWM（左转 p01–p99 为 29.5–35.5），内轮 ≥ 22/25 且始终在转。
- 部署时的工作点（原策略，仓库参数，FORWARD 且 |δ|>2°）：
  - base 中位数为 8.5（ideal）和 7.5（calibrated）。
  - 82–86% 的样本中内轮低于训练下限，48–53% 的样本中内轮反转，65–67% 的样本中两轮都低于下限。
  - **训练与部署的分布严重失配。** 同样的 diff 在 base≈31 时是一条平缓的弧线，在 base≈6 时却变成要求反向差速的急转，而后者从未出现在训练数据中。
- 结论：CART 本身拟合得没有问题（标签干净），但它学到的是"左转约 +19 / 右转约 −15"这个常数，并不包含"剩余角度 → 曲率"的关系。它的有效使用范围只限于 base≈30、两轮前进的工况。这属于训练工况覆盖不足和语义错配，**不是数据污染**。

起步阈值的证据（720 次起步斜坡，`identification/startup_ramp_events.csv`）：首个编码器运动出现时的 PWM，左轮中位数 24、p90 为 26，右轮中位数 26、p90 为 27。斜坡起点固定为左 23、右 25。持续转动的下限证据是 TURN 内轮的 22/25。你报告的死区 20/23 低于这两组数值，三者相互一致；但仓库中**没有低于 22/25 的地面数据**，无法区分真实的静摩擦阈值和持续转动阈值，这一点属于【未验证】。

---

## 7. 仿真与实车行为差异【数据+代码证实】

`tests/offline_sim/PhysicalCommandReplay.java` 把日志中的 PWM 原样（零阶保持，10 ms 物理步长）输入 DigitalTwin 的真实电机和里程计类：

| 运行 | 实车最终 yaw | ideal | calibrated | 死区模型 20/23【假设】 |
|---|---:|---:|---:|---:|
| Run 80/45 | 38.2° | 239.9° | 446.0° | 23.2° |
| Run 80/60 | 51.3° | 175.7° | 333.8° | 29.0° |
| 低 PWM 指令时的模型轮速 L/R | 0 / 0 mm/s（实车编码器） | −5 / 20 | −5 / 43 | 0 / 0 |

- ideal 和 calibrated 在 (−4,16) 下持续转向，与实车完全相反。只有加入静摩擦/死区后才能复现"停住"。
- 死区模型的最终 yaw 偏小 15–22°，因为模型没有惯性滑行，而倒车方向使用了未标定的 ideal 1.25 mm/s/PWM，旋转速度偏慢。实车旋转速度为 133–188°/s，旋转后还滑行了 30–40 counts。这说明**倒车标定和滑行动态仍是建模空白**【数据证实】。
- 新增的 `deadzone` 动力学（`DigitalTwin/MotorStiction.java`）是显式的假设模型：静止轮在 |PWM| ≥ start 才起动，运动中的轮在 |PWM| < sustain 或换向时立即停止；倒车使用相同阈值。它不是实测模型，只用于让仿真具备"会停住"的能力。

---

## 8. 修改前后的控制逻辑对比

### 8.1 修改内容

| 文件 | 修改 |
|---|---|
| `StampC3_Template/Tree2MotorFeasibility.h`（新增） | FORWARD 可行性层：`allocateForward()` |
| `StampC3_Template/Tree2MotorController.h/.cpp` | 新增 `Diagnostics`、带编码器反馈的 `predict` 重载，接入可行性层。原公式逐字保留；宏 `TREE2_MOTOR_FEASIBILITY=0` 时与原固件逐字节一致 |
| `StampC3_Template/Controller.h/.cpp` | 计算每个决策周期的编码器增量，维护每次运行的停滞状态（STOP 和启动时复位），输出 `DBG` 行 |
| `DigitalTwin/MotorFeasibility.java`（新增）、`TwoTreeController.java`、`Controller.pde` | Java 镜像。与 C++ 在三种构建配置下各 11,070 例零差异 |
| `DigitalTwin/MotorStiction.java`（新增）、`MotorsModel.pde` | 新增 `deadzone` 动力学选项。ideal 和 calibrated 完全不变 |
| `platformio.ini` | legacy 环境显式关闭可行性层；新增回滚环境 `stampc3_no_feasibility` |
| `CMakeLists.txt` | 新增 `TREE2_MOTOR_FEASIBILITY` 选项和 `tree2_feasibility_tests` |
| `tests/controller_cycle_tests.cpp` | 2 处原断言恰好要求输出 75° 时的死区指令，已改为"补偿前保持原公式；补偿后不进入死区、方向不变、差速保留"。关闭可行性层的构建仍执行原断言 |

完整 diff：`simulation-results/tree2-stall-fix/code_changes.diff`，包含 10 个修改文件和 4 个新增源文件。

### 8.2 新的 FORWARD 分配规则（`Tree2MotorFeasibility.h`）

```text
输入：原公式得到的 base、diff（Tree2 输出，已做差速限幅）、上次指令、编码器增量
每个轮子的最低 PWM：
    编码器显示正在前进 → sustain（左 22 / 右 25）
    否则（静止或正在倒滑） → start（左 26 / 右 27）
    + 停滞增益：指令 ≥ sustain 但编码器连续 3 个周期不动，之后每周期 +2，上限 +10；一检测到运动立即清零
L0 = base − diff/2,  R0 = base + diff/2
若 (L0,R0) = (0,0)                  → 不变（不凭空制造运动）
若 L0 ≥ minL 且 R0 ≥ minR             → 不变（正常工况完全不改动）
否则：
    c_req  = |diff| / (2·base)            # 原策略要求的曲率（PWM 代理）；c=1 为以内轮为支点，c>1 要求内轮反转
    base_min = max(minL + diff/2, minR − diff/2)
    c_lift = |diff| / (2·base_min)
    若 base_min ≤ max(FORWARD_PWM·距离缩放, 爬行速度) 且 c_req ≤ 1 且 c_req² ≤ c_lift：
        LIFT：抬高 base 到 base_min，diff 保持不变
    否则：
        PIVOT：内轮精确输出 0（真实停止），外轮 = max(|diff|, 外轮最低值)
```

- **转向方向**：任何情况下都不翻转。可行性测试（共 36,814 项检查，其中大部分是角度 × 距离 × 历史指令的网格）已验证。
- **Tree2 差速**：LIFT 时完全保留（只有 ±1 取整误差）；PIVOT 时保留或放大到外轮的最低值。
- **不靠整体提高 PWM 掩盖问题**：LIFT 的 base 不超过该距离下直行时的请求值；当曲率在电机约束下无法实现（c_req > 1，例如实车停滞点 c_req = 1.66）时，不会"开一条更宽更快的弧线"，而是改为以内轮为支点。早期版本只用 LIFT，结果在 calibrated 仿真中出现了大半径冲出弯角、随后陷入 REVERSE 循环的问题，所以才加入曲率判据。
- **STOP 优先级**：STOP 在进入本层之前就直接返回 (0,0)，并清除停滞状态。
- **5 mm 终点**：终点判据和 Tree1 完全没有改。靠近终点时的最低 PWM 为爬行速度（约 22–27），每 50 ms 移动约 2.7–3.3 mm，小于 10 mm 的终点窗口；在 ideal 和 calibrated 下，B 组的终点误差中位数为 4.6–4.7 mm。
- **ROTATE 和 REVERSE 不改动**：没有倒车标定数据。风险见 9.4 节。

在实车停滞点上的效果（单元测试 `physicalStallInputs`）：(−4,16) 改为 (0, 27)，(−3,18) 改为 (0, 27)，以内轮为支点左转，外轮高于起步阈值 27 和死区 23。

### 8.3 调试输出（`Controller.cpp::publishDebug`，宏 `TREE2_DEBUG_TELEMETRY`，默认开启）

每个决策周期在 TCP 和串口各输出一行，原有的 14 字段遥测行不变。Processing 只解析恰好 14 个字段的行，现有 CSV 记录工具会自动忽略这一行。

```text
DBG,t_ms,action,branch,target_heading_ccw_deg,heading_error_cw_deg,leaf_id,leaf_value,interpolated,
envelope,tree2_difference,speed_scale,cos_scale,distance_scale,base,pre_left,pre_right,feasibility,
min_left,min_right,boost_left,boost_right,moving_left,moving_right,base_min,final_left,final_right,
enc_delta_left,enc_delta_right,reason
```

对应需求的各项：

- 目标航向和航向误差：`target_heading_ccw_deg` 和 `heading_error_cw_deg`。
- Tree2 分支和叶节点：`branch` 和 `leaf_id`。
- 模型原始预测：`leaf_value`、`interpolated` 和 `tree2_difference`。
- 补偿前后的 PWM：`pre_*` 和 `final_*`。
- 状态及切换原因：`action`、`feasibility`，以及 `reason`（`TREE1_ACTION_CHANGE`、`FEASIBILITY_STATUS_CHANGE` 或 `STALL_RECOVERY_BOOST`）。
- 左右编码器增量：`enc_delta_*`。

如果 `remote_connected` 时 TCP 写入失败，会和现有遥测一样按断线处理。

---

## 9. 离线验证结果

### 9.1 编译与单元测试（`simulation-results/tree2-stall-fix/tests/test_results.txt`）

| 构建 | 控制周期 | 路线协议 | 可行性 | 备注 |
|---|---|---|---|---|
| 默认（measured‑v1 + 可行性层） | 263 项通过 | 402 项通过 | 36,814 项通过 | `-Wall -Wextra -Wpedantic -fno-exceptions`，无警告 |
| `TREE2_MOTOR_FEASIBILITY=0` | 233 项通过（原断言） | 402 项通过 | 跳过 | 11,070 组输入的输出与 HEAD 固件**逐字节相同** |
| legacy | 233 项通过 | 402 项通过 | 跳过 | — |

- Java 与 C++ 一致性：开启可行性层、关闭可行性层、legacy 三种配置各 11,070 例，离散差异均为 0。
- 无头 DigitalTwin 与归档的 Processing 4 轨迹对比（原策略，34 条轨迹，16,356 行）：最大差异为 0。

**未运行：** ESP32‑C3 的 PlatformIO 交叉编译（离线环境没有工具链）；`tree_models_tests`（需要外部的 `first_tree` 仓库）。烧录前请在 Windows 上执行 `pio run -e stampc3 -e stampc3_no_feasibility`，**只编译，不上传**。

### 9.2 消融实验（`simulation-results/tree2-stall-fix/ablation/`）

设置与原实验相同：物理步长 10 ms，控制周期 50 ms，超时 300 s，严格 5 mm 判据（控制器已停止、Tree1 terminal、端点距离 ≤ 5.0 mm），17 条路线。Tree2 权重和 Tree1 均未改动。

- 策略组（cos, S, 可行性层）：A 原策略；B 原策略 + 约束；C 去掉 S；D 去掉 S + 约束；E 去掉 cos；F 去掉 cos + 约束。
- 动力学：ideal；calibrated；`deadzone_reported_20_23`（start = sustain = 20/23）；`deadzone_evidence`（sustain 22/25，start 24/26）；`deadzone_harsh`（sustain 25/27，start 30/32，阈值高于控制器常数，用来检验停滞恢复）。
- 每个组合的完整 CSV 在 `rollouts/<config>/<dynamics>/<group>/`，所有指标在 `all_runs_metrics.csv` 和 `group_summary.csv`。

**仓库参数（FORWARD 45 / ROTATE 35）通过数（/17）：**

| 动力学 | A | **B** | C | D | E | F |
|---|---:|---:|---:|---:|---:|---:|
| ideal | 12 | **14** | 8 | 12 | 12 | 14 |
| calibrated | 15 | **14** | 12 | 10 | 16 | 16 |
| 死区 20/23 | 0 | **10** | 0 | 6 | 0 | 13 |
| 死区 evidence | 0 | **10** | 0 | 6 | 0 | 12 |
| 死区 harsh | 0 | **13** | 0 | 7 | 0 | 13 |

**A 与 B 的停滞时间（17 条路线合计，秒）：**

| 动力学 | A：FORWARD 停滞 | B：FORWARD 停滞 | B：REVERSE 停滞 | A：双轮死区指令时长 | B：双轮死区指令时长 |
|---|---:|---:|---:|---:|---:|
| 死区 20/23 | 4,475.4 | **0.0** | 1,154.1 | 5,062.2 | 1,154.1（全部为 REVERSE） |
| 死区 evidence | 4,475.8 | **0.0** | 1,153.9 | 5,062.6 | 0.0 |
| 死区 harsh | 4,476.2 | 124.7 | 863.8 | 5,062.9 | 890.7 |

**跟踪质量（中位数或合计）：**

| 动力学 | 组 | 跟踪 RMSE 中位数 (mm) | 最大横向偏移 (mm) | 前进航向超调最大值 (°) | 转弯后振荡次数合计 | 转弯半径中位数 (mm) | 终点误差中位数 (mm) |
|---|---|---:|---:|---:|---:|---:|---:|
| ideal | A | 6.50 | 14.3 | 31.9 | 4 | 33.0 | 4.85 |
| ideal | B | 10.69 | 25.1 | 39.1 | 5 | 45.0 | 4.73 |
| calibrated | A | 8.49 | 20.7 | 23.8 | 7 | 43.3 | 4.56 |
| calibrated | B | 11.69 | 24.7 | 30.9 | 19 | 45.0 | 4.63 |
| 死区 20/23 | A | 0.34（大多停在起点附近） | 13.9 | 2.1 | 1 | 45.0 | 189.9 |
| 死区 20/23 | B | 11.69 | 24.7 | 30.9 | 19 | 45.0 | 4.67 |

解读：

- **B 消除了所有死区模型中的 FORWARD 停滞**（harsh 除外：阈值高于控制器常数，需要停滞增益逐步恢复，所以剩下约 125 s）。
- **B 在仓库参数下剩余的失败只有两类**（逐条核对过 `all_runs_metrics.csv`）：
  1. REVERSE 在接近终点时进入死区（例如 −19/−19、−16/−22），按要求未改动。
  2. Tree1 在终点前 5.0–5.07 mm 处提前 STOP（`tree1_model.hpp:21`，节点 6），这是修改前就存在的终点边界问题，A 组在 ideal 下也有 5 条。
- **代价【数据证实，仿真】：** 在没有死区的 ideal 和 calibrated 模型里，原策略的"反向差速急转"本来可以执行；B 把它换成支点转向，弯角处的横向偏移增大约 4–11 mm，calibrated 下的振荡计数从 7 增至 19（以 ±0.5 mm 迟滞计的路径穿越次数）。calibrated 下通过数从 15 降为 14，两边失败的都是 Tree1 提前 STOP 的边界用例，场景不同。
- **F 组（去掉 cos + 约束）在多种动力学下最好**（calibrated 16，死区 12–13）。但它改的是策略本身，不是分配层，因此**作为候选方案提出、没有部署**，需要实车 A/B 对比后再决定。
- **单独去掉 S（C、D 组）效果更差**：大角度时 base 变大，弧线变宽，在没有死区的模型下转弯半径中位数为 73–75 mm，跟踪更差。所以"只删 forwardSpeedScale"不是正确的修复。

### 9.3 实车参数（FORWARD 80 / ROTATE 45）下的仿真【仿真结果】

| 动力学 | A | B | C | D | E | F |
|---|---:|---:|---:|---:|---:|---:|
| ideal | 8 | 8 | 6 | 5 | 10 | 10 |
| calibrated | 14 | 12 | 9 | 10 | 10 | 11 |
| 死区 20/23 | 4 | 8 | 6 | 5 | 4 | 5 |
| 死区 evidence | 4 | 8 | 7 | 5 | 4 | 5 |
| 死区 harsh | 4 | 13 | 6 | 8 | 4 | 13 |

- 在死区 20/23 下，A 组直角路线在拐角处停住并永久死锁（fig4 右列），与实车现象一致。B 组的 FORWARD 停滞为 0 s（harsh 下为 86 s）。
- **在 80/45 参数下，即使没有死区，A 和 B 的直角路线都会冲过终点**，然后在 ROTATE/REVERSE 之间来回切换直到超时（fig4 中列）。原因是车速约 250 mm/s，每个 50 ms 控制周期移动约 12.5 mm，超过了 10 mm 宽的终点窗口。**这说明把基础 PWM 提高到 80 不仅没有解决停滞，在仿真中还引入了冲过终点的问题**【仿真结果；实车上会否发生，取决于实车的终点行为，未验证】。

### 9.4 ROTATE 和 REVERSE 的死区风险（只审计，未修改）

- **ROTATE【代码证实】**：|δ| > 76.56° 时，输出恒为 ±限幅（35/45/60），高于正向阈值。但倒转的那个轮子**没有任何地面标定**。2026‑11‑23 的架空测试中，REV −40 出现了"抖动后停转"（`hardware_runs_summary.csv`，当时疑似电池电压不足）。旋转后的减速和滑行同样没有建模。
- **REVERSE【仿真结果】**：base = −35·cos·距离缩放，在离终点 20 mm 以内降到 −20 以下，死区模型下必然停滞（B 组剩余停滞的全部来源）。**建议**：先完成第 10 节第 1 阶段的倒车阈值测量，再给 REVERSE 加上同样的约束。目前没有修改，等待数据。

---

## 10. 后续实车验证方案（等待你明确批准后才执行）

**第 0 阶段（编译，不上传）**

- 在 Windows 上执行 `pio run -e stampc3 -e stampc3_no_feasibility -e stampc3_legacy`，记录三个镜像的 SHA‑256。
- 决定实车使用的常数：**建议恢复仓库值 FORWARD_PWM 45、ROTATE_PWM_LIMIT 35**。80 在仿真中会冲过终点，45/60 的旋转限幅也没有带来收益。
- 确认 DBG 行能被你的记录工具完整保存。如有需要，我可以给 Processing 加一个 DBG 记录开关。

**第 1 阶段（架空，车轮离地，每步需操作者确认）**

- 每个轮子分别测试正向和反向：
  - 从静止起，PWM 从 10 每次 +1 升到 35，每档保持 500 ms，记录首次编码器运动，得到 start 阈值。
  - 从 40 每次 −1 降到 10，记录停转点，得到 sustain 阈值。
  - 每组重复 5 次，记录电池电压。
- 用测得的值替换 `FORWARD_LIMITS`（目前是左 26/22、右 27/25），并首次得到**倒车阈值**。

**第 2 阶段（地面，静态动作）**

- 从静止出发执行单个动作，各 5 次：(0,27)、(26,0)、(22,41)、(41,22)。要求 150 ms 内出现编码器运动。

**第 3 阶段（闭环，直角左转和右转）**

- 新固件（B）与回滚固件（`stampc3_no_feasibility`）交替运行，各 10 次，使用同一块电池、同一块地面，顺序随机。
- 记录：完成率；终点误差（≤ 5 mm）；FORWARD 停滞事件（指令非零且编码器 ≥ 300 ms 不动）；死区指令时长（来自 DBG）；转弯半径；航向超调；振荡次数；`feasibility` 状态序列。

**第 4 阶段（回归）**

- 直线、S 形、闭合方形，各 5 次。

**通过标准**

- 第 3 阶段 FORWARD 停滞事件为 0。
- 每条路线完成次数 ≥ 9/10。
- 没有反方向转向的指令。
- REVERSE 停滞单独记录为已知残余风险。

**安全措施**

- 急停开关有人值守，限定场地，保持心跳。
- 首次闭环前先确认 STOP 指令能立即让两轮归零。
- 任何异常立即 signal=0。

---

## 11. 证据分级清单

| 结论 | 等级 |
|---|---|
| 两次停滞指令由 FORWARD 分支、叶节点 2、base = 5.87 / 7.52 产生 | 代码证实（重放 98.5–98.7%，停滞段 100%） |
| ROTATE 输出等于限幅，与 FORWARD_PWM 无关 | 代码证实 |
| ROTATE 在 \|δ\| ≤ 76.56° 时退出（节点 3） | 代码证实 |
| 停滞后输入不变、输出不变（固定点） | 代码+数据证实 |
| 原链路没有死区补偿和停滞恢复 | 代码证实 |
| 训练数据没有污染；标签是采集调节器输出，与剩余角度几乎无关；训练与部署的 base 分布失配 | 数据证实 |
| ideal 和 calibrated 仿真无法复现停滞 | 代码+数据证实（开环回放） |
| 实车固件为 FORWARD 80、ROTATE 45/60 | 推断（参数辨识，源码未提供） |
| 路线为 (0,0)→(200,0)→(200,180) | 推断（重放匹配） |
| "PWM 60"表格一行（−6/13 ×763，37.6 s，50.37°） | 未核实（文件未提供） |
| 电机死区 20/23；起步和持续阈值的区分；倒车阈值 | 未验证（仓库没有低于 22/25 的数据，也没有倒车地面数据） |
| `deadzone` 动力学模型 | 未验证假设（显式参数化） |
| 修复后实车不再停滞 | 未验证（仅离线仿真，需按第 10 节执行实车验证） |
| FORWARD_PWM=80 导致冲过终点 | 仿真结果，未在实车验证 |

---

## 12. 输出文件

- 报告：`TREE2_PHYSICAL_FAILURE_ANALYSIS.md`（本文件）。
- 实车日志（原样保存）：`hardware_tests/tree2_physical_runs/`。
- 实车分析：`simulation-results/tree2-stall-fix/physical/`，包括 `physical_runs.json`、`*_branch_trace.csv`、`*_parameter_fit.csv`、`open_loop_replay/`。
- 第一阶段审计：`simulation-results/tree2-stall-fix/audit/`，包括 `phase1_audit.json`、`stepwise_forward_chain.csv`、`speed_scale_contribution.csv`、`anomaly_match_*.csv`、`tree1_action_regions.csv`。
- 消融实验：`simulation-results/tree2-stall-fix/ablation/`，包括 1,020 条完整轨迹 CSV、`all_runs_metrics.csv`、`group_summary.csv`、`run_config.json`、`source_sha256.json`。
- 图表：`docs/figures/tree2_physical/`。
- 代码 diff：`simulation-results/tree2-stall-fix/code_changes.diff`；测试日志：`simulation-results/tree2-stall-fix/tests/test_results.txt`。
- 工具：
  - `tools/audit_tree2_stall.py`、`tools/analyze_physical_runs.py`、`tools/tree2_stall_metrics.py`、`tools/plot_tree2_stall.py`；
  - `tests/run_tree2_stall_ablation.py`、`tests/tree2_feasibility_tests.cpp`；
  - `tests/offline_sim/`：无头编译、重放探针、开环回放。
