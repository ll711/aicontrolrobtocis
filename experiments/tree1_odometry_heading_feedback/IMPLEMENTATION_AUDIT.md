# 第一阶段：历史修复实现审计

审计日期 2026-11-30。全部为离线检查，未烧录、未连接实车。

## 0. Git 状态与修复合入情况（实测，不假设）

| 项 | 实际状态 |
|---|---|
| 当前分支 / HEAD | `main` / `baf0d50`（2026-11-28，ll711 "technology document"） |
| 代码最后一次变更 | `4bbf8b9`（2026-11-25）。之后 `038a395…baf0d50` 只增加文档、截图、实车/仿真日志，不改代码 |
| 原版 `127c76f` | 存在于历史，v2 倒车防死锁 + 原地转圈，45/35 PWM，无方向锁定 |
| 修复版 `453e371`、分支 `fix/route-travel-direction` | **本仓库中不存在**（`git cat-file` 找不到该对象，本地与 origin 均无该分支）。修复以补丁 `Path_Reproduction_方向修正/path-reproduction-direction.patch` 的形式存在，并已在 `4bbf8b9` 中合入 `main` |
| 合入是否完整 | 是。将补丁应用到 `127c76f` 的源码后，与 `Path_Reproduction_方向修正/` 随附的 7 个修正版文件逐字一致（仅换行符差异）；随附的其余 54 个文件与 HEAD 相同 |
| 额外改动 | `4bbf8b9` 另含 PWM 由 45/35 改为 80/60（上一轮按用户要求修改） |

基准约定：本报告和消融实验中的 **A 组 = 真实 `127c76f` 源码**（用 `git archive` 取出后单独编译）。关闭方向锁定（`TREE1_KEEP_ROUTE_DIRECTION=0`）只作为独立消融组。另外实测了二者的等价性：在 17 条路线 × 理想/死区动力学下，`127c76f` 与“当前代码 + 方向锁定关闭 + 新监督器关闭”的逐周期轨迹完全相同（`tests/regression_extra.txt`）。

## 1. 弯角意外倒行（3.1）

| 检查项 | 结论 | 源码位置 | 方法与证据 |
|---|---|---|---|
| 整趟行进方向锁定 | PASS | `Tree1PathController.cpp`：`if (keep_direction && !have_previous_position_) route_reverse_ = …` | 单元测试 `routeTravelDirectionRegression`；7 条组内路线、340 基准逐字复现 |
| 起步 105° 判定 | PASS | 同上，`kPi - rotate_threshold`；`tree1_config.hpp` 中 `rotate_threshold_deg = 75` 即 180°−75° = 105° | 单元测试：正后方路线判为倒车、垂直起步先转向 |
| FORWARD / REVERSE 切换 | PASS | `reverse != proposed_reverse` 分支：误差 >75° 时改为 ROTATE，否则按锁定方向输出 | 同上，并经 Java/C++ 11,070 组一致性检查 |
| 锐角附近意外倒行 | 仿真 PASS；实车 NOT VERIFIED | — | B…G 各组在全部仿真中“非倒车路线上的 REVERSE 指令时间”= 0 s（A 组：45/35 为 80.1 s，80/60 为 114.3 s）。实车旧固件交叉路线确实倒行：45 个采样两轮同时为负，4.35 s 车体后退（见 ODOMETRY_DATA_AUDIT §3）。新固件未上车 |
| 方形第四边反转 | 仿真 PASS；实车 NOT VERIFIED | — | 仿真：A 在第三个弯角选择 REVERSE，B/G 不会。注意：旧固件的**实车**方形记录本身就没有倒行（0 个后退采样），所以该现象只在仿真中复现过 |
| S 形方向错误 | 仿真 PASS | — | 实车旧固件 S 形同样没有倒行 |
| 交叉路线方向错误 | 仿真 PASS；实车 NOT VERIFIED | — | 见上一行 |
| 原地转向时左右轮反转 | PASS | `Tree2MotorFeasibility.h` `allocateRotation` | 单元测试；实车记录中有 157 个两轮反向（spin）采样，未出现车体后退 |
| 专门倒车路线 | PASS | — | 倒车路线在所有组中保持 6.85 s REVERSE；4 条新生成的反向起步路线全部通过 |
| 新任务状态重置 | PASS | `reset()` 清除 `have_previous_position_`，下一步重新判断方向；本次新增状态同样在 `reset()` 中清零 | 单元测试“reset re-evaluates direction” |

统计时严格区分三件事：

- **控制器主动选择 REVERSE**：`action == REVERSE`。
- **车体实际纵向后退**：车体速度 < −10 mm/s（实车由编码器计算，仿真由真实位姿计算）。
- **单轮负 PWM**：原地转向或 pivot 时的单轮反转，不计为倒行。

## 2. 交叉路线与提前停车（3.2）

| 检查项 | 结论 | 证据 |
|---|---|---|
| 默认前视 20 mm | PASS | `tree1_config.hpp` `lookahead_distance = 0.02` |
| 前视点 <10 mm 且剩余 >40 mm 时延长，最多看到前方 40 mm | PASS | `Tree1PathController.cpp` 折返延长代码；单元测试 `foldedLookaheadRegression` |
| 路径进度有序 | PASS | A/B/G 共 720 次运行：进度回退 0 次；每个决策周期的进度增量始终不超过 2×位移 + 20 mm 额度 |
| 交叉点误选分支 | PASS（仿真） | 按有序进度计算的误差与最近线段误差基本相同（例如 G 在 45/35 下为 3.26 vs 3.16 mm），未出现跳到另一分支的情况 |
| 前视目标落到车后、目标航向突变 | **发现并已修复** | 新监督器在发夹弯顶点原地转向时，机器人与前视点的距离在折返阈值 10 mm 附近来回穿越，目标在两点之间翻转，航向相差约 140°。曾导致 16 次安全释放、74 s 反复转向。修复为“目标锁存”（见 TREE1_IMPLEMENTATION_REPORT §2.4）。这个问题只在原地转向时暴露，B 版本直接驶过该区域，不会触发 |
| 低 PWM 停滞 | PARTIAL | 实车旧固件 7 条路线中为 0 次（v2 可行性层生效）。仿真严酷死区模型下 B 有 1126 次、G 有 816 次（45/35）。根因是 Tree2 原地转向的下限 PWM（26/27）低于严酷模型的起转阈值（30/32），属于 Tree2 侧问题，已记录，未改 Tree2 |
| FORWARD 与 TURN 反复切换 | PARTIAL | 实车：Tree1 98% 的时间输出 FORWARD，转弯实际由 Tree2 在 FORWARD 内部完成（spin ↔ pivot 切换）。G 的 ROTATE↔FORWARD 切换更多，但每个弯角基本只有一次“转—走”。弯后振荡次数不变（340 基准中为 278 vs 278） |

## 3. 终点控制（3.3）

| 检查项 | 结论 | 证据 |
|---|---|---|
| 终点距离 ≤5 mm 且剩余 ≤5 mm | PASS | `terminal = goal <= tol && remaining <= tol`；容差未放宽，仍为 5 mm |
| 最多额外 10 个决策周期接近终点 | PASS | `kMaxFinishDecisions = 10`；单元测试 `approachingEndpointRegression` |
| 终点提前停车 | PARTIAL | 仍有少量 Tree1 学习得到的 STOP 发生在 5.04–5.07 mm 处（理想模型下 D/E/B_hold 组各 1 次，fresh 路线上 B 有 2 次）。补近机制只在“正在接近终点”时生效 |
| 终点越过与反复振荡 | PARTIAL（仿真模型问题 + 80/60 速度问题） | **画圈**：标定电机模型下，80/60 时会在终点周围画圈直到超时（B 在 fresh 路线上 5 次，G 在组内 rotate_start 上 1 次）。原因已查明：DigitalTwin 的 `MotorCalibration` 对负 PWM 使用了“未标定回退”公式 `1.25×PWM` mm/s，−35 PWM 只有 −44 mm/s，而实车约为 −98~−100 mm/s，导致仿真中的原地转向严重不对称。改用“镜像前进标定 × 0.9”（与实车倒车数据一致）后，所有组、所有路线集的画圈超时为 0。**越过终点**：80/60 且加入一个决策周期反馈延迟时，B 与 G 都会停在终点之后 5.5–9 mm（≈270 mm/s × 50 ms ≈ 13.5 mm/周期），G 比 B 更多。45/35 下没有这一问题 |
| 终点车头方向 | 已记录 | `end_yaw_deg` 列；本任务没有终点方向要求 |

## 4. 历史回归测试（3.4）

| 项目 | 结论 | 证据 |
|---|---|---|
| 组内七条路线 | PASS | 监督器关闭时，`replay_80_60/fixed/*.csv` 7/7 逐字节复现 |
| 28 组组合 | PASS（核实） | `127c76f` 为 24/28，方向修复版为 28/28，与更新日志一致 |
| 340 组基准 | PASS（核实） | 用当前代码（监督器关闭）重跑到临时目录：40/40 汇总、680/680 轨迹与已提交结果完全相同；方向修复版 340/340 |
| 11,070 组 Java/C++ 一致性 | PASS | 6 种编译配置全部 0 个离散不一致，几何误差 ≤1.8e-15 |
| StampC3 固件编译 | NOT VERIFIED（本环境） | 本机没有 PlatformIO，也无法联网下载。队友记录 `firmware_build.json` 显示 PASS，但那是在 `127c76f` + 方向补丁上，不包含本次修改 |
