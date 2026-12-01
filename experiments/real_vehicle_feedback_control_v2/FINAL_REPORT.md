# 最终报告：基于 2026-11-30 实车数据修复双决策树的死区与运动可行性问题

**状态**：代码已修改（C++ 固件与 Java 数字孪生同步），主机测试、Java/C++ 一致性、340 组基准与新的仿真对比已完成。
**未完成 / 未验证**：固件未经 `pio run -e stampc3_pwm45` 编译（本环境无 PlatformIO）；没有任何实车验证。**仿真结果不等于实车修复。**
**未做**：未烧录、未连接实车、未发送运动指令；未重训或替换 Tree1/Tree2；未放宽 5 mm 容差；未取消或延长卡死安全停止；未提高硬件或补偿上限；未覆盖任何历史数据和你的 Processing 记录功能。

## 1. 发生了什么（实车观测）

* **场景 A**：159° 原地转。名义 35/−35，补偿升到 38/−39，两轮约 1 s 没有任何计数；右轮一次 1 计数抖动被当成"在动"，导致它的补偿清零并被压到 −25；1.15 s 后单轮卡死安全停止。
* **场景 B**：180 mm 方形（由点数与轨迹推断）。直线正常；在第一个拐角，速度缩放把基础 PWM 降到 11 而差分仍为 19，Tree2 选择单轮枢轴；外轮在 27–41 起不来；误差停在 −26.9°，低于 40° 门限，Tree1 一直 FORWARD；3.94 s 后安全停止。
* 本次会话的起步阈值远高于上一轮辨识值：直线左轮 47–51、右轮 41–45、枢轴 > 41、自旋 > 39（上一轮 23–27）。原因未知（电池、地面、机械均未记录）。

详见 REAL_DATA_AUDIT.md。

## 2. 根因（ROOT_CAUSE_ANALYSIS.md）

1. 本次会话中枢轴/自旋所需扭矩高于补偿上限（只有下界，不能当作已验证的起步 PWM）。
2. Tree2 的"做不到"没有反馈给 Tree1；8°–40° 之间存在死锁区。
3. 速度缩放只缩小基础不缩小差分，把可两轮执行的弯推成单轮枢轴。
4. 1 计数抖动被判为运动。
5. 上一轮数字孪生的阈值与负载无关，所以预测"能恢复"；加入负载相关阈值后，冻结的 G-DZ 在仿真中复现了两次失败（A：1.05 s、ROTATE 38/−39；B：拐角枢轴、误差 −22°、FORWARD）。
6. 潜在故障：DBG 最坏 284 字节 > 256 字节缓冲区，会断开会话。
7. 记录不含路线和发送命令；L 键无去抖（文件夹中 6 个 < 0.5 s 的空记录）。

## 3. 修改（IMPLEMENTATION_REPORT.md、CONTROL_THEORY.md）

| 修改 | 解决 |
|---|---|
| 运动证据 ≥ 2 计数 | 4 |
| 枢轴卡死 → 两轮 LIFT 回退（2 个决策检测，保持 10 个） | 1、3（在 Tree2 层先处理） |
| Tree2 → Tree1 可行性反馈（K=6、v<10 mm/s×4、最短保持 4、冷却 20；40° 门限不变） | 2 |
| 补偿天花板 max(名义, 45) | 四层 PWM 明确分离，补偿有上界 |
| 发送缓冲区 384、DBX/CFG 行 | 6 + 诊断 |
| Processing：L 键去抖、TX 命令与路线、meta.json；`convert_tsv_v2.py` | 7 |
| 仿真默认 PWM 80/35/60 → 45/35/35，与实车 `stampc3_pwm45` 一致（2026-12-01） | GUI 仿真与实车不可比 |

## 4. 结果（SIM-ONLY，ABLATION_REPORT.md）

bench + team 24 条路线，通过数（G-DZ → **G-DZ-V2**）：

| 上一轮 DT | 上一轮严苛 | 起步 30 | 只有枢轴更难 | 只有自旋更难 | 2026-11-30 区间下限 |
|---|---|---|---|---|---|
| 24 → **24** | 17 → **21** | 21 → **23** | 13 → **24** | 7 → **7** | 1 → **1** |

* 改进集中在"枢轴起不来"的情形（场景 B 的类型）：卡死安全停止从 11 次降到 0 次。
* 在本次会话的区间内，V2 和所有对照一样以卡死安全停止结束：协调逻辑消除了死锁，但不能替代不足的扭矩。
* WHAT-IF（未部署）：若阶梯标定确认自旋起步在 40–45，把最大补偿 12 → 19（仍受 45 天花板限制）后，区间下限工况 23/24。若起步 > 45，45 以内没有可用配置。
* 回归：部署配置 340/340；一致性全部通过；主机测试全部通过（v1 构建的 1 个失败为既有问题）。非部署配置（无监督器）退化 1 次：终点误差 5.018 mm。

## 5. 下一步（需要你决定）

1. 在你的电脑上 `pio run -e stampc3_pwm45`，确认编译。
2. 批准并执行 实车复测方案.md 的第 1 步（有限阶梯，上限 45，保留安全停止）。枢轴阶梯需要一个单独的标定固件，本轮没有编写，如需要请告诉我。
3. 根据阶梯结果决定是否启用 `TREE2_DZ_STALL_BOOST_MAX=19`，再做第 2 步的场景复测（默认 V2 / 回滚 / V2+boost19 对比）。

## 6. 文件

* 报告：REAL_DATA_AUDIT、ROOT_CAUSE_ANALYSIS、CONTROL_THEORY、IMPLEMENTATION_REPORT、DIGITAL_TWIN_CALIBRATION、ABLATION_REPORT、REGRESSION_TEST_REPORT、FINAL_REPORT（本文件）、更新日志、实车复测方案
* 补丁：`real_vehicle_feedback_v2.patch`；修改前后源码：`code_snapshot/before`、`code_snapshot/after`
* 数据：`data/parsed`、`data/converted_v2`、`data/rv_routes.csv`
* 仿真：`sim/main_rv`、`sim/main_dz`、`sim/main_all`、`sim/whatif_rv`、`sim/whatif_all`、`sim/identity`（每决策轨迹与 `all_runs.csv`）
* 表格：`tables/*.csv|md`、`tables/T5_failed_runs.csv`（全部失败运行）
* 图：`figures/F1–F6`
* 回归：`regression/`（主机测试、一致性 JSON、48,000 步序列、340 组基准、行长上界）
* 脚本：`scripts/`（parse_runs、convert_tsv_v2、rv_campaign、make_tables、make_figures、compare_traces、check_logger、line_length_bound、run_benchmark340）
