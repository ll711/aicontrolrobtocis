# 第六阶段：代码修改实现报告

**分支说明。** 建议的分支 `fix/tree1-odometry-heading-feedback` 没能创建：本工作文件夹不允许删除文件，而 git 创建分支或提交时都要删除自己的锁文件。改动保留在 `main` 的工作区中，**未提交**。完整补丁在 `patch/tree1-odometry-heading-feedback.patch`，共 15 个文件，含 2 个新文件。已验证该补丁可干净地应用到 HEAD，应用后与工作区一致。在可写的检出中执行：

```
git checkout -b fix/tree1-odometry-heading-feedback
git apply experiments/tree1_odometry_heading_feedback/patch/tree1-odometry-heading-feedback.patch
```

## 1. 修改的文件

| 文件 | 修改 |
|---|---|
| `StampC3_Template/Tree1PathController.h` | `HeadingFeedbackConfig`（各模块取中性值即关闭；`off()` 与旧版逐位一致）；部署参数宏 `TREE1_FB_*`；开关 `TREE1_HEADING_FEEDBACK`（默认跟随方向锁定），二者不一致时编译报错；`stepAt(pose, now_ms, out)`；`Output` 新增 `speed_scale`、`heading_rate_cw`、`heading_rate_valid`、`predicted_delta`、`lookahead_m`、`supervisor`；保持、锁存相关状态 |
| `StampC3_Template/Tree1PathController.cpp` | 航向率测量与有效性判断；速度自适应前视；目标锁存；监督器（门限、迟滞、预测、滑行、安全释放、终点豁免）；弯道速度需求。冻结树 `tree1_model.hpp` 与 `tree1_config.hpp` 未改动 |
| `StampC3_Template/Tree2MotorController.h/.cpp` | `Diagnostics::demandScale`；base 与直线上限乘以 Tree1 的速度需求（取值 1 时逐位不变，非有限值时拒绝）。PWM 改为可在编译时选择（`TREE2_FORWARD_PWM` / `TREE2_REVERSE_PWM` / `TREE2_ROTATE_PWM_LIMIT`，默认仍为 80/35/60）。**Tree2 模型和权重未改** |
| `StampC3_Template/Controller.h/.cpp` | 里程计几何宏 `ODOMETRY_CALIBRATED_GEOMETRY`（默认 1：r = 16.85、B = 86.888；设为 0 恢复 16/90）；决策改用 `stepAt(pose, now, …)`；DBG 遥测末尾追加 6 个字段（见 §4） |
| `DigitalTwin/TwoTreeController.java` | 上述逻辑的 Java 镜像，参数由 `-Dtree1.feedback` 与 `-Dtree1.fb.*` 控制；PWM 由 `-Dtree2.forwardPwm` 等控制 |
| `DigitalTwin/Controller.pde` | 调用带时间戳的 `step(…, now)` |
| `platformio.ini` | 新增环境 `stampc3_pwm45`（45/35/35 PWM） |
| `CMakeLists.txt` | 新增测试目标 `tree1_feedback_tests` |
| `tests/tree1_feedback_tests.cpp`（新） | 监督器单元测试，936 项检查 |
| `tests/controller_cycle_tests.cpp` | 75° 夹具：监督器开启时改为断言原地转向，关闭时保留原断言 |
| `tests/offline_sim/AblationPolicy.java` | 同步支持 Tree1 速度需求 |
| `tests/offline_sim/FeedbackRollouts.java`（新） | 真实位姿与控制器位姿分离的闭环仿真工具（几何、计数、噪声、延迟、抖动、不对称、倒车镜像）。无扰动时与 `OfflineRollouts` 结果一致 |
| `tests/run_tree2_postfix_validation.py` | 旧模式固定关闭监督器（保证历史结果可复现）；新增 `--feedback`（输出到新目录）与 `--out`（避免覆盖历史结果） |

## 2. 代码入口

**固件调用链：**

1. `StampC3_Template.ino`：`controller.update()`
2. `Controller.cpp`：`update()` → `runDecisionTrees()`
3. `path_controller.stepAt(pose, now, decision)`，即 `Tree1PathController::stepImpl`。依次经过：冻结树 → 方向锁定 → 监督器 → 速度需求
4. `tree2_motor::predict(decision, …)`：Tree2 模型 + 可行性层，base 乘以 `decision.speed_scale`
5. `robot.setMotorPWM`

**仿真调用链：** `Controller.pde` 中的 `core.step(…, now)` → `TwoTreeController.step` → `motors()`

**离线实验：**

- `experiments/tree1_odometry_heading_feedback/scripts/sim_campaign.py`
- `tests/run_tree2_postfix_validation.py --feedback`

## 3. 控制器参数对照表

| 参数 | A 原版（127c76f） | B 方向修复（4bbf8b9） | 本次部署值（G） | 宏 / Java 属性 | 依据 |
|---|---|---|---|---|---|
| 前视距离 | 20 mm | 20 mm（折返时延长至 40 mm） | 20 mm，速度高时最长 40 mm（v·0.2 s） | `TREE1_FB_LOOKAHEAD_TIME_S`、`_MAX_M` / `lookaheadTimeS`、`lookaheadMaxM` | 调参 stage 4 |
| 行进方向 | 逐周期选择 | 整趟锁定（105°） | 同 B | `TREE1_KEEP_ROUTE_DIRECTION` | 历史修复 |
| ROTATE 进入 | 树：\|e\| > 76.6° | 同 A | 树，或 \|e\| > **40°** | `TREE1_FB_GATE_DEG` / `gateDeg` | 实车约 42° 平台 + 调参 stage 0 |
| ROTATE 退出 | 树：\|e\| ≤ 76.6° | 同 A | \|e_pred\| ≤ **8°** 且 \|ω\| ≤ **30°/s** | `TREE1_FB_EXIT_DEG`、`_EXIT_RATE_DEG_S` | stage 1 + 实车惯性滑行数据 |
| 预测时间 τ | — | — | **0.11 s** | `TREE1_FB_PREDICT_S` / `predictS` | 实车滞后 0.05–0.11 s + stage 2 |
| 保持上限 | — | — | 100 个决策（5 s） | `TREE1_FB_MAX_ROTATE_DECISIONS` | 安全释放 |
| 弯道速度需求 | 1 | 1 | 30 mm 内转 90° 时为 0.6 | `TREE1_FB_CORNER_PREVIEW_M`、`_MIN_SCALE` | stage 3 |
| 终点豁免 | — | — | 目标为终点且 < 50 mm | `near_goal_m`（结构体字段） | L_max + 10 mm |
| 锁存释放距离 | — | — | 8 mm（0.4·L_0） | 代码常数 | 高于树的最大 STOP 距离 7.0 mm |
| 终点容差 / 补近 | 5 mm | 5 mm / 10 个周期 | 不变 | — | 不放宽 |
| 里程计几何 | 16 / 90 mm | 16 / 90 mm | **16.85 / 86.888 mm** | `ODOMETRY_CALIBRATED_GEOMETRY` | 独立标定，留出验证 RMSE 1.9° |
| PWM（前进 / 倒车 / 旋转上限） | 45 / 35 / 35 | 80 / 35 / 60 | 默认 80 / 35 / 60；**推荐 45 / 35 / 35**（`pio run -e stampc3_pwm45`） | `TREE2_*_PWM` / `tree2.*Pwm` | 见 FINAL_REPORT |

所有参数调参记录见 `sim/tuning/best.json`，各配置得分在 `sim/tuning/*/score.json`。调参只使用 11 条调参路线；验证路线、组内路线和 fresh 路线都未参与计分。

## 4. 遥测与调试

DBG 行原有 30 个字段，末尾追加 6 个，旧解析器不受影响：

```
heading_rate_cw_deg_s, rate_valid, predicted_error_cw_deg, tree1_speed_scale, lookahead_mm, supervisor
```

`supervisor` 取值：0 无动作，1 门限，2 保持，3 稳定退出，4 安全释放，5 滑行。

实车复测时应以 DBG 行为主要记录，它补齐了历史数据缺少的 Tree1 动作、目标航向与航向误差。

## 5. 数值、边界与实时性检查

| 项 | 处理方式 | 测试 |
|---|---|---|
| 单位 | m / rad / s，wrap 处理 ±π | 单元测试中的 60°/s 精确值检查 |
| 时钟回绕 | 无符号差 | `ULONG_MAX−19 → 30` 计为 50 ms |
| 采样间隔异常、数值跳变 | 标记为无效 | 500 ms 间隔、700°/s 跳变 |
| 速度需求非有限、越界 | 拒绝；限制在 [0, 1] | `tree2SpeedDemand` |
| 保持不退出 | 100 个周期后安全释放 | `safetyRelease` |
| STOP / 终点 | 不覆盖，并清除状态 | `stopPriorityAndNearGoal` |
| PWM 上下限 | 未改动，仍为 ±100 限幅与可行性层 | 仿真每步检查 \|PWM\| ≤ 100 |
| 运行耗时 | 桌面 x86 上 Tree1+Tree2 每次决策约 0.19 µs，开关监督器没有差别；新增计算为 2 次 atan2 和最多 30 次循环 | `scripts/controller_runtime_bench.cpp`。**ESP32-C3（无浮点单元）未测** |
| 内存 | 新增约 12 个标量成员，无堆分配 | — |

## 6. 开发过程中发现并修复的问题（均保留了中间结果）

| # | 现象 | 根因 | 处理 | 存档 |
|---|---|---|---|---|
| 1 | 调参中门限 25°/30° 出现安全释放 | 严酷死区模型下 spin 退化成 pivot，车一边转一边前移 | 规定“释放计为失败”（事先确定的规则），选定 40° | `sim/tuning` |
| 2 | 交叉路线发夹弯处 16 次释放、反复转向 | 原地转向时穿过 10 mm 折返阈值，目标翻转 | 转向期间锁存目标 | `sim/pilot` |
| 3 | 80/60 下 rotate_start 在终点画圈超时 | 仿真倒车回退模型（§HEADING_RESPONSE 3.4）+ 终点几何 | 终点豁免扩大到 50 mm（结果无明显变化）；“终点限制转向幅度”无效，**已撤回** | `sim/ablation_v1_before_neargoal_fix`，H / B_final 组 |
| 4 | 交叉路线稳定后蠕动又触发翻转（74 s 转向） | 锁存只在转向期间生效 | 锁存一直保持到进度前进 | `sim/*_v2_rotation_only_latch` |
| 5 | F/G 在交叉和 fresh_14 路线中途 STOP（离终点 173 / 445 mm） | 车直接开到冻结的目标点上，命中树的“近目标 STOP”叶子 | 进入锁存点 8 mm 内时解除锁存 | `sim/*_v3_progress_latch_no_release` |

问题 4 和 5 是在**验证集**上发现的。修复之后另外生成了从未参与调试的 fresh 路线集作为最终独立检验（ABLATION_REPORT §4）。
