# 回归测试报告

全部离线运行（本机 Linux VM，g++ C++17，OpenJDK 11）。原始输出在 `regression/`。

## 1. 主机测试（C++，实际固件源码）

| 构建 | controller_cycle | tree1_feedback | route_protocol | tree2_feasibility |
|---|---|---|---|---|
| full（默认） | PASS 337 | PASS 1685 | PASS 402 | PASS 42694 |
| pwm45（实车环境 45/35/35） | PASS 337 | PASS 1685 | PASS 402 | PASS 41983 |
| fboff（`TREE1_HEADING_FEEDBACK=0`） | PASS 347 | PASS 1685 | PASS 402 | PASS 42694 |
| odo0（课程默认几何） | PASS 337 | PASS 1685 | PASS 402 | PASS 42694 |
| off（`TREE2_MOTOR_FEASIBILITY=0`） | PASS 253 | SKIP | PASS 402 | SKIP |
| legacy_env | PASS 253 | SKIP | PASS 402 | SKIP |
| v1（`SPIN=0 REVERSE=0`） | PASS 337 | PASS 1685 | PASS 402 | **FAIL** "predict refuses (safe stop) after a stall abort" |
| 本轮改动全部关闭 + **修改前的测试源码** | PASS 317 | PASS 1284 | — | PASS 42658 |

* v1 的失败是**既有问题**：用修改前的源码和修改前的测试编译 v1 得到同样的失败（该测试假设 ROTATE 经过可行性层，而 v1 关闭了自旋可行性）。不是本轮引入。
* 上一轮的检查数（317 / 1284 / 42658）在新增测试之后变为 337 / 1685 / 42694；新增内容见 IMPLEMENTATION_REPORT §7。
* 编译选项 `-Wall -Wextra -Wpedantic`：无警告。

## 2. Java ↔ C++ 一致性

2026-12-01 起 Java 默认 PWM 为 45/35/35（与实车 `stampc3_pwm45` 一致），因此一致性测试按下表配对：

| 检查（Java 设置 ↔ C++ 构建） | 结果 |
|---|---|
| 11,070 例决策一致性：Java 默认 ↔ pwm45 | 通过，离散不一致 0，几何最大误差 1.8e-15 |
| Java 默认 + 反馈关 ↔ pwm45 + `TREE1_HEADING_FEEDBACK=0` | 通过 |
| Java 80/60 参数 ↔ full（80/35/60） | 通过 |
| Java 80/60 + 反馈关 ↔ fboff | 通过 |
| Java 80/60 + legacy ↔ legacy_env | 通过 |
| Java 80/60 + 可行性层关 ↔ off | 通过 |
| 反向检查：Java 默认 ↔ full（80） | 按预期失败（第 0 例 45 vs 80） |
| 48,000 步有状态序列（400 次 × 120 步，含 `infeasible/pivotStall/pivotHold`） | C++ 与 Java 输出逐字节相同；其中 156 步为 LIFT_PIVOT_FALLBACK |

一致性测试曾发现一处不一致（fboff 第 9469 例左轮 −45 vs −46）：Java 在没有编码器反馈的调用中仍带运动状态，于是补偿天花板生效，而 C++ 对应重载不带状态。已改为与 C++ 相同（无反馈 → 无状态），然后全部通过。

## 3. 340 组基准（4 PWM 组 × 5 电机模型 × 17 路线，真值位姿）

| 控制器 | 上一轮 | 本轮 |
|---|---|---|
| 部署配置（方向锁 + 监督器，fix_v2_path_fb） | 340/340 | **340/340** |
| 横向 RMSE 均值 / 中位数 (mm) | 3.545 / 2.528 | 3.563 / 2.609 |
| 最大横向 (mm) | 25.93 | 25.93 |
| 最大航向超调 (°) | 90.17 | 90.17 |
| 总运行时间 (s) | 2065.7 | 2060.4 |
| 卡住时间 (s) | 25.1 | 22.2 |
| 转后振荡（次） | 257 | 260 |
| 终点误差均值 (mm) | 3.738 | 3.712 |
| 无监督器配置（fix_v2_path） | 340/340 | **339/340** |

* 680 次运行中 583 次与上一轮运行时间和终点误差完全相同；不同的 97 次全部在 `deadzone_harsh` 模型下（理想/标定模型下逐次相同）。
* **退化 1 次（非部署配置）**：C_80_45 / deadzone_harsh / fix_v2_path / closed_square，训练的 Tree1 在终点前给出 STOP，终点误差 **5.018 mm**（> 5 mm），17.4 s；上一轮该次在 138.8 s 后完成。没有放宽 5 mm 容差，也没有为此调参。部署配置（带监督器）在同一条件下完成。
* 明细：`regression/benchmark340/all_runs_metrics.csv`、`comparison_with_previous_round.csv`、`changed_outcomes.csv`。

## 4. 等价性与恒等检查

* 本轮仿真工具（负载相关阈值未设置）+ 冻结的 G-DZ 与上一轮最终仿真结果逐轨迹相同：dz 路线 17 个文件、bench+team 26 个文件（`dz_v3`、`dz_all`）。
* G-DZ-V2 关闭全部新模块（`V2_off`）与冻结的 G-DZ 逐轨迹相同：rv 路线（`dz_data`、`s1130_low`）、bench+team（`s1130_low`、以及消融表全部 6 个工况的通过数）。
* 修改 Java 无反馈路径后重建的仿真与修改前的结果逐轨迹相同（bench+team，3 个工况）。

## 5. 遥测与记录

* DBG 行最坏 284 字节（原缓冲区 256 会断开会话）→ 缓冲区 384；DBX 最坏 157，CFG 最坏 189（`regression/line_length_bound.txt`）。
* 控制器循环测试：CFG 紧跟 ACK START；每个 DBG 后恰好一个 DBX；DBG 仍 36 个字段；所有记录 < 384 字节。
* Processing 记录器（从 `.pde` 原文抽取编译）：L 键自动重复与 800 ms 内的二次按键被忽略；TX/DBG/DBX/CFG/ACK/STATUS/遥测写入；meta.json 有效；用户的 `convert_tsv.py` 仍能转换（DBG 1 行、遥测 1 行，新行进入 events）。
* `convert_tsv_v2.py` 转换全部 8 个历史 TSV（输出在 `data/converted_v2/`，原文件未动）。

## 6. 未验证

* **`pio run -e stampc3_pwm45` 未执行**（无 PlatformIO、无网络）。固件未经目标编译验证。
* Processing IDE 中的完整 GUI 未运行。
* 无任何实车验证。
