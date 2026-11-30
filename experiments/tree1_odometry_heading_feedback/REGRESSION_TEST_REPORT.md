# 回归测试报告（最终代码）

全部在本机离线执行（Linux x86-64，g++ C++17，Java 11 headless），未烧录、未连接实车。

日志位于 `tests/`：

- `final_builds.txt`、`final_parity.txt`、`final_identity.txt`
- `final_parity_*.json`
- `regression_extra.txt`

## 1. C++ 主机测试

脚本 `scripts/host_build_and_test.sh`。适配器按嵌入式方式编译：`-fno-exceptions -Wall -Wextra -Wpedantic`，无警告。

| 构建配置 | controller_cycle | tree1_feedback（新） | route_protocol | tree2_feasibility |
|---|---|---|---|---|
| 默认（方向锁定 + 监督器 + 标定里程计，80/60） | 317 PASS | 936 PASS | 402 PASS | 40,519 PASS |
| `stampc3_pwm45`（45/35/35） | 317 PASS | 936 PASS | 402 PASS | 39,808 PASS |
| `-DTREE1_HEADING_FEEDBACK=0` | 327 PASS | 936 PASS | 402 PASS | 40,519 PASS |
| `-DODOMETRY_CALIBRATED_GEOMETRY=0` | 317 PASS | 936 PASS | 402 PASS | 40,519 PASS |
| `-DTREE1_KEEP_ROUTE_DIRECTION=0` | 263 PASS | SKIP（需方向锁定） | 402 PASS | 40,519 PASS |
| v1（`SPIN=0 REVERSE=0`） | 317 PASS | 936 PASS | 402 PASS | 47,268 PASS |
| `-DTREE2_MOTOR_FEASIBILITY=0` | 233 PASS | SKIP | 402 PASS | SKIP |
| `stampc3_legacy` 环境 | 233 PASS | SKIP | 402 PASS | SKIP |
| `TREE1_HEADING_FEEDBACK=1` 且 `TREE1_KEEP_ROUTE_DIRECTION=0` | 按设计**编译报错** | — | — | — |

说明：

- controller_cycle 在默认构建中比关闭监督器时少 10 项：75° 夹具在监督器开启时改为断言“原地转向”，不再检查 FORWARD 专用的 10 项 Tree2 断言。
- `TREE2_USE_LEGACY=1` 同时开启可行性层，这一组合在本次修改之前就会失败 1 项，任何 platformio 环境都不使用它，未改动。

## 2. Java / C++ 控制器一致性（11,070 组输入 × 7 种配置）

full、feedback off、keep0、v1、off、legacy、pwm45：全部 PASS。离散不一致（动作、进度、目标索引、终点状态、整数 PWM）为 0，几何误差 ≤1.8e-15。

一致性输入在监督器开启时会改变 5,276/11,039 个输出（另一组加压输入下），说明监督器在一致性测试中被充分覆盖。

## 3. 回退开关的逐位一致性

- **监督器关闭的固件 ≡ 已提交代码（HEAD，代码同 4bbf8b9）：** 11,039 个控制输出逐字节相同。
- **`127c76f` 真实源码 ≡ 当前代码关闭方向锁定和监督器：** 17 条路线 × 理想 / 死区动力学，汇总与逐周期轨迹完全相同。
- **新仿真工具 FeedbackRollouts（无扰动）≡ OfflineRollouts：** 汇总一致。

## 4. 历史结果复现

| 历史结果 | 复现方式 | 结论 |
|---|---|---|
| 组内七条路线（replay_80_60/fixed） | `UserRouteReplay`，监督器关闭 | 7/7 逐字节一致 |
| 28 组组合（更新日志：24/28 → 28/28） | 真实 `127c76f` 与当前代码 | 24/28 与 28/28，与更新日志一致 |
| 340 组基准（tree1-route-direction-validation） | 当前代码、监督器关闭，用 `--out` 输出到临时目录 | 40/40 汇总、680/680 轨迹一致 |
| 11,070 组一致性 | 见 §2 | 一致 |

**关于是否覆盖历史结果：** 一次 `run_tree2_postfix_validation.py build --pathfix` 曾重写已提交结果目录中的 `source_sha256.json` 和 `git_head.txt`。已从 git 恢复，并确认与 HEAD 一致。之后为脚本加了 `--out` 参数，所有历史模式的复跑都写到临时目录。新结果放在新目录：

- `simulation-results/tree1-heading-feedback-validation`
- `experiments/tree1_odometry_heading_feedback/`

## 5. 新功能的扩展测试（`tests/tree1_feedback_tests.cpp`，936 项）

覆盖内容：

- 门限进入与迟滞保持
- 角速度数值；预测误差公式
- 滑行；预测越过目标时的停止
- 稳定退出
- 间隔异常、跳变、时钟回绕、无时间戳调用
- 安全释放
- STOP 与终点优先、终点豁免
- 倒车路线先转向、再恢复 REVERSE
- 弯道速度需求、动态前视的上下限
- 发夹弯处的目标锁存：扫描找到真实的翻转位置
- 稳定后进度未前进时仍保持锁存；进度前进后重新选择
- 开到锁存点附近时解除，且不会提前 STOP
- `off()` 为中性
- Tree2 速度需求：缩放、非有限值拒绝、上限截断

## 6. 未执行

- **`pio run -e stampc3` 与 `pio run -e stampc3_pwm45`：** 本机没有 PlatformIO 且无法联网安装，见 FIRMWARE_BUILD_REPORT。
- **任何实车测试。**
