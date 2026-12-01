# 实现报告

完整补丁：`real_vehicle_feedback_v2.patch`（相对 `code_snapshot/before/`，即 04a9f5a4a 时的工作区源码）；修改后的文件副本：`code_snapshot/after/`。
C++（固件）与 Java（数字孪生）同步修改；Java/C++ 一致性测试见 REGRESSION_TEST_REPORT。
**未烧录、未连接实车、未发送任何运动指令。** 未改动训练好的 Tree1/Tree2 权重、路径离散化、方向锁、STOP、通信看门狗和卡死安全停止。

## 1. 运动证据 ≥ 2 计数（Tree2）

* C++ `Tree2MotorFeasibility.h`：`Compensation::movingCounts`（宏 `TREE2_DZ_MOVING_COUNTS`，默认 2）；`wheelMinimum()` 中 `moving = delta >= movingMin`，仅在补偿开启且有运动状态时生效（无状态调用与上一轮逐位相同）。
* Java `MotorFeasibility.java`：`Comp.movingCounts`（`-Dtree2.dz.movingCounts`）。
* 修复场景 A 中"1 计数抖动 → 清零补偿 → 同步上限把 −39 压到 −25"。单元测试用 A 的输入序列复现旧行为（−25）并验证新行为（保持 ≤ −37，补偿不清零）。

## 2. 枢轴卡死回退 `LIFT_PIVOT_FALLBACK`（Tree2）

* 新状态 `Status::LiftFallback = 6`，名称 `LIFT_PIVOT_FALLBACK`。
* `MotionState` 新增 `pivotStall`、`pivotHold`、`lastPivotOuter`、`infeasible`。
* `allocateAlong()`：上一决策的 PIVOT 外轮被驱动却没动 → `pivotStall++`；达到 `TREE2_DZ_PIVOT_FALLBACK_DECISIONS`（2）后，`TREE2_DZ_PIVOT_FALLBACK_HOLD`（10）个决策用 LIFT 分配；之后恢复正常选择。
* 所有出口统一经 `finish()` 更新 `infeasible`（PIVOT/回退 +1，其它清零）；`allocateRotation()` 清零全部回退状态。
* REVERSE 通过镜像共用同一逻辑。

## 3. 补偿天花板（第 4 层 PWM）

* `TREE2_DZ_COMP_CEILING`（默认 45；0 关闭）：`applyCeiling()` 使补偿后的轮子 |u| ≤ max(|名义|, 天花板)，作用于 SPIN、LIFT、回退、PIVOT 外轮；从不降低名义命令。仅在有运动状态时生效（固件路径总有状态）。
* 没有提高任何 PWM 上限；最大补偿 `TREE2_DZ_STALL_BOOST_MAX` 仍为 12。

## 4. Tree2 → Tree1 可行性反馈

* `Tree1PathController.h/.cpp`：`HeadingFeedbackConfig` 新增 `feas_decisions / feas_speed_mps / feas_slow_decisions / feas_min_hold / feas_cooldown`（宏 `TREE1_FB_FEAS_*`，默认 6 / 0.010 / 4 / 4 / 20；`TREE1_HEADING_FEEDBACK=0` 时全部关闭）；`setMotionReport(unsigned)`；`Supervisor::Feasibility = 7`；`Output` 新增 `speed_mps`、`feasibility_rotation`、`feasibility_cooldown`。逻辑见 CONTROL_THEORY §3.3。
* `Controller.cpp`：每个决策前 `path_controller.setMotionReport(motion_state.infeasible)`；切换原因 `TREE2_INFEASIBLE_ROTATE`。
* Java `TwoTreeController.java`：同一逻辑，读取共享的 `motionState.infeasible`（`-Dtree1.fb.feas*` 可单独关闭）。另：无编码器反馈的 `step()` 调用不再携带运动状态，与 C++ `predict(decision, l, r, cmd)` 的无状态重载一致（发现于一致性测试，见 REGRESSION §2）。

## 4b. 仿真 PWM 与实车一致（2026-12-01）

* `TwoTreeController.java` 的默认 `FORWARD_PWM / REVERSE_PWM / ROTATE_PWM_LIMIT` 从 80 / 35 / 60（固件默认环境 `stampc3`）改为 **45 / 35 / 35**（实车所用的 `stampc3_pwm45`）。Processing 界面中的仿真不传 JVM 参数，所以此前它前进用 80，实车用 45。
* 固件未改：`platformio.ini` 中 `stampc3` 仍为 80/35/60，`stampc3_pwm45` 为 45/35/35。
* 验证：仿真默认控制器与显式 45/35 策略逐字节相同（OfflineRollouts 理想 / 标定模型各 17 条；FeedbackRollouts 计数里程计 + 死区模型 13 条）；Java 默认值与 C++ `pwm45` 构建 11,070 例一致；Java 默认值与 C++ 80 构建对比会失败（反向检查，确认默认值确实改了）。
* 本轮批量仿真、消融、WHAT-IF 与 340 组基准都显式指定 PWM，不受影响。

## 5. 遥测与缓冲区

* `RobotWifiAP.cpp`：`printf` 缓冲区 256 → 384 字节（DBG 最坏 284 字节；超出时原实现返回 false 并断开会话）。
* 36 字段 DBG 行**格式不变**（旧解析器继续可用）。
* 新增 `DBX` 行（每个 DBG 之后一行，宏 `TREE2_DEBUG_EXTENDED`，默认开）：状态、名义 PWM、最小有效 PWM、学习偏移、补偿、最终 PWM、天花板、左右卡死计数、无运动计数、枢轴卡死/回退计数、不可行计数、里程计速度、监督器状态、可行性转向标志、冷却、切换原因。最坏 157 字节。
* 新增 `CFG` 行（每次 `ACK START` 之后）：固件标签 `TREE_FIRMWARE_TAG`（默认 `real_vehicle_feedback_v2`）、45/35/35、地板、补偿与回退参数、天花板、安全停止窗口、门限、可行性反馈参数。最坏 189 字节。
* 用户的 `convert_tsv.py` 把 DBX/CFG/TX 行归入 events.csv，不报错（已用脚本验证）。

## 6. Processing 记录（保留你的 L 键功能，只做增量修改）

`DigitalTwin.pde`：
* L 键去抖：按住时的自动重复不再触发；两次切换至少间隔 800 ms（`keyReleased()` 解除按住状态）。
* `recordPhysicalTxLine()` / `PhysicalTcpLogger.recordTx()`：发送的命令以 `TX <命令>` 写入同一 TSV（含 `ROUTE_POINT x y`，单位米）。
* 每次开始/停止写 `<run>.meta.json`：实验 ID（= 文件名）、开始时间、最后一次上传的路线（mm）、固件 CFG 行、各类行计数（TX、遥测、DBG、DBX、ACK、STATUS、错误）。
* 原有的文件命名（不覆盖）、250 ms 刷新、模拟模式自动停止、`dispose` 保持不变。

`RouteEditor.pde`：4 处 `telemetryClient.write` 前调用 `recordPhysicalTxLine()`（PING、STOP、`send()`、断开时的 STOP）。

`scripts/check_logger.py`：把 `.pde` 中的记录器原文抽出，用最小桩编译运行，验证去抖、TX/DBG/DBX/CFG/STATUS 行、meta.json 与旧转换器兼容（通过）。**Processing IDE 本身未在本环境运行。**

`scripts/convert_tsv_v2.py`：旧格式与新格式通用；输出 telemetry/debug（与旧转换器同列）、dbx、config、tx、route（由 TX ROUTE_POINT 重建）、status、acks、events、meta.json、run_index.csv；短记录也保留。

## 7. 测试改动

* `tests/tree2_feasibility_tests.cpp`：新增 `realVehicleFeedback()`（场景 A 抖动、2 计数判据、场景 B 枢轴→回退→保持→恢复、不可行计数、回退不干扰会动的枢轴、天花板三种情况）；一处旧测试的"会动"输入从 1 计数改为 3 计数。
* `tests/tree1_feedback_tests.cpp`：新增 `feasibilityFeedback()`（阈值以下不触发、关闭开关、静止触发、方向、最短保持压过残差带、冷却、移动中不触发、退出带内不触发、终点附近不触发）。
* `tests/controller_cycle_tests.cpp`：新增 `diagnosticLines()`（CFG 紧跟 ACK START、每个 DBG 后一个 DBX、DBG 仍 36 个字段、所有行 < 384 字节）。
* `tests/dz_sequence_parity.cpp` / `DzSequenceParity.java`：输出增加 `infeasible / pivotStall / pivotHold` 三列。
* `tests/offline_sim/FeedbackRollouts.java`（仿真工具，非控制器）：负载相关阈值 `dz.<轮>.pivot.*`、`dz.<轮>.spin.*`（默认等于直线阈值）；`start.x_mm/start.y_mm`。

## 8. 回滚

| 目的 | 编译宏 / Java 属性 |
|---|---|
| 关闭全部本轮控制改动 | `-DTREE2_DZ_MOVING_COUNTS=1 -DTREE2_DZ_PIVOT_FALLBACK_DECISIONS=0 -DTREE2_DZ_COMP_CEILING=0 -DTREE1_FB_FEAS_DECISIONS=0` |
| 关闭 DBX | `-DTREE2_DEBUG_EXTENDED=0` |
| Java 同上 | `-Dtree2.dz.movingCounts=1 -Dtree2.dz.pivotFallbackDecisions=0 -Dtree2.dz.compCeiling=0 -Dtree1.fb.feasDecisions=0` |

用这组宏编译、跑**修改前**的三套主机测试：317 / 1284 / 42658 全部通过；Java 用这组属性的仿真与冻结的 G-DZ 逐轨迹一致。

## 9. 固件编译状态

本环境没有 PlatformIO（`pio` 不存在，网络关闭），**`pio run -e stampc3_pwm45` 未执行，固件未经目标编译验证**。主机 g++ -std=c++17 -Wall -Wextra -Wpedantic 编译 Tree1PathController、Tree2MotorController、RouteCommandParser、OdometryModel、TaskTimer 和（通过 Arduino 桩）Controller.cpp，无警告；`RobotWifiAP.cpp` 依赖 ESP32 WiFi 库，主机测试不编译它（本轮只改了缓冲区数组长度）。请在你的电脑上先编译，再决定是否烧录。
