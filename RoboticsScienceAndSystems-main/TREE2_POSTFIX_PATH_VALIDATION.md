# Tree2 修复后 DigitalTwin 闭环路径验证报告

日期：2026‑11‑25。代码版本：git `e666378`（你 18:19 的提交），提交后的源码哈希与上一轮验证完全一致（20 个文件）。
范围：只做离线仿真和结果分析。**没有烧录固件，没有连接小车。** 没有修改控制器算法、Tree1 或 Tree2 权重，没有重新训练，也没有调参。历史结果全部保留，本次所有新结果都在 `simulation-results/tree2-postfix-path-validation/`。

证据等级：本报告的所有结论都来自 DigitalTwin 仿真。"死区"动力学是参数化的假设模型，不是实测模型。凡是和实车相关的判断，都标注为【推断】或【未验证】。

---

## 0. 结论摘要

1. **90° 转弯能完整完成，不只是消除了停滞。** 判据：在新路段上行进航向误差 ≤ 5°，且已沿新路段前进 ≥ min(50 mm, 半段长)。
   - 开启 feasibility 层后，4 组 PWM × 5 种动力学下，22 个转弯中都完成了 21 个。剩下 1 个是 s_curve 的第 3 个弯，原控制器同样判为未完成，属于判据本身的局限。
   - 死区动力学下，原控制器只完成 3/22，而且每条转弯路线都停在拐角处。
   - right_angle、cw_90、turn_then_straight、zigzag_turns 和 s_curve 在三种死区假设下全部通过（PWM 组 A）。
2. **PIVOT 不会让转弯半径或横向偏移过大，但比原控制器明显大一些。** PIVOT 的转弯半径固定为 45 mm（半个轮距）。90° 弯的最大横向偏移约 24–25 mm，原控制器在不会停滞的模型里是 14–19 mm；航向超调从 17–23° 增加到 28–30°。
3. **LIFT 与 PIVOT 之间存在频繁切换（新问题 N2）。** 转弯后的修正阶段会出现 LIFT↔PIVOT 交替，每秒最多 9 次，指令在 (22,0) 和 (42,27) 之间跳。同时，ROTATE↔FORWARD 的切换次数大幅增加（新问题 N3），例如 ideal 动力学下从 16 次增至 145 次。
4. **转弯后的反向修正和振荡：** 每条路线的路径穿越振荡只有 0–3 次。但出现了一个更严重的现象（新问题 N1）：在闭合方形和 crossing 路线上，第一个弯以内轮为支点转过了头，之后 Tree1 改用 REVERSE，后面的路段是倒着开完的。
5. **倒车死锁和终点提前停车仍然存在。**
   - 死区模型下，"reverse" 和 "rotate_start_90" 两条路线的倒车死锁两种控制器都有。
   - 修改后，closed_square 和 crossing 也因为 N1 改走倒车，随后在终点前进入倒车死锁。
   - Tree1 在终点前 5.0–5.07 mm 提前 STOP 的问题，两种控制器都存在，而且失败的路线有所变化。
6. **最佳参数组是 A（FORWARD 45 / ROTATE 35）+ feasibility 层。** 85 次运行中通过 61 次，四组里最多；跟踪 RMSE 中位数 11.7 mm，四组里最低；最大横向偏移 25.4 mm（B、C、D 组为 75–116 mm）；也没有出现"不停滞却超时"的情况。
   - 60 和 80 的基础 PWM 没有带来任何好处，反而引入了终点横向偏差导致的超时循环（新问题 N6）。
   - **勘误：** 上一份报告第 9.3 节把 80 参数下的终点失败归因于"每步走得太远、跳过了 10 mm 终点窗口"。逐帧检查后发现这个推断不成立：到达终点时剩余弧长已经 ≤ 5 mm，但车有 7–11 mm 的横向偏差，到终点的距离一直 > 5 mm，terminal 条件永远不满足，随后陷入 ROTATE/REVERSE 循环（见 N6）。

---

## 1. 实验设置

| 项 | 设置 |
|---|---|
| PWM 参数组 | A 45/35，B 60/45，C 80/45，D 80/60（FORWARD_PWM / ROTATE_PWM_LIMIT） |
| 控制器 | original：关闭 feasibility 层；feasibility：开启 feasibility 层 |
| 动力学 | ideal；calibrated；deadzone 20/23（start = sustain = 20/23）；deadzone evidence（sustain 22/25，start 24/26）；deadzone harsh（sustain 25/27，start 30/32） |
| 路线 | 现有全部 17 条，路线定义与 `tests/ProcessingSimulationTests.java`、`tests/ProcessingControlTests.java` 相同 |
| 时序 | 物理步长 10 ms，控制周期 50 ms，超时 300 s |
| 成功判据 | 控制器已停止，且 Tree1 terminal，且端点距离 ≤ 5.0 mm（未放宽） |
| 运行总数 | 4 × 2 × 5 × 17 = 680 次 |

**可信度检查【代码证实】：** 实验用的是可参数化的仿真策略 `tests/offline_sim/AblationPolicy.java`。在 45/35 参数下，它与 DigitalTwin 实际部署的 `TwoTreeController` 在开启和关闭 feasibility 层时，在 ideal、calibrated 和 deadzone 三种动力学下的 6 × 19 个输出文件**逐字节相同**（`equivalence/equivalence.csv`）。A 组和 C 组的通过数与上一轮消融实验完全一致。

运行方法：`python3 tests/run_tree2_postfix_validation.py build|equivalence|rollouts|metrics|aggregate`。

---

## 2. 总体结果

### 2.1 通过数（共 17 条）

| 参数组 | 动力学 | original | feasibility |
|---|---|---:|---:|
| A 45/35 | ideal | 12 | **14** |
| | calibrated | **15** | 14 |
| | deadzone 20/23 | 0 | **10** |
| | deadzone evidence | 0 | **10** |
| | deadzone harsh | 0 | **13** |
| B 60/45 | ideal | 11 | 11 |
| | calibrated | 13 | **14** |
| | deadzone 20/23 | 1 | **10** |
| | deadzone evidence | 1 | **10** |
| | deadzone harsh | 0 | **12** |
| C 80/45 | ideal | 8 | 8 |
| | calibrated | **14** | 12 |
| | deadzone 20/23 | 4 | **8** |
| | deadzone evidence | 4 | **8** |
| | deadzone harsh | 4 | **13** |
| D 80/60 | ideal | 8 | **9** |
| | calibrated | **13** | 12 |
| | deadzone 20/23 | 4 | **8** |
| | deadzone evidence | 4 | **8** |
| | deadzone harsh | 4 | **13** |

图：`figures/summary_pass_counts.png`、`figures/summary_tradeoffs.png`。

### 2.2 各参数组汇总（5 种动力学合计，`config_ranking.csv`）

| 参数组 | 控制器 | 通过 /85 | 完成转弯 /110 | RMSE 中位数 mm | 最大横向 mm | 最大航向超调 ° | 振荡合计 | FORWARD 停滞 s | 倒车死锁 | Tree1 提前 STOP | 无停滞超时 | ROTATE↔FORWARD | LIFT↔PIVOT | 运行时间中位数 s | 终点误差中位数 mm |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| A 45/35 | original | 27 | 51 | 0.4* | 20.7 | 31.9 | 14 | 13,427 | 6 | 7 | 0 | 31 | 0 | 300 | 186.6 |
| A 45/35 | **feasibility** | **61** | **105** | 11.7 | **25.4** | 39.1 | 66 | **125** | 11 | 13 | **0** | 372 | 347 | 5.8 | 4.7 |
| B 60/45 | original | 26 | 51 | 0.5* | 73.7 | 23.5 | 24 | 12,252 | 6 | 11 | 1 | 22 | 0 | 300 | 190.9 |
| B 60/45 | feasibility | 57 | 105 | 12.9 | 75.2 | 39.1 | 74 | 112 | 11 | 9 | 8 | 395 | 264 | 9.1 | 4.9 |
| C 80/45 | original | 34 | 52 | 0.9* | 75.0 | 53.9 | 18 | 9,876 | 6 | 9 | 3 | 67 | 0 | 300 | 192.7 |
| C 80/45 | feasibility | 49 | 105 | 13.9 | 76.7 | 37.3 | 66 | 86 | 12** | 8 | 16 | 508 | 155 | 9.0 | 4.9 |
| D 80/60 | original | 33 | 52 | 0.9* | 113.6 | 53.6 | 22 | 9,876 | 6 | 10 | 3 | 59 | 0 | 300 | 192.7 |
| D 80/60 | feasibility | 50 | 105 | 14.0 | 115.8 | 37.9 | 62 | 88 | 11** | 5 | 19 | 462 | 160 | 11.6 | 4.8 |

\* 原控制器的 RMSE 很低，是因为在三种死区模型里车停在起步段附近，没有走到弯道，**这不代表跟踪精度好**。
\*\* C 和 D 的 harsh 组各有 1 次 closed_square，被统计成"FORWARD 死锁"：前进方向先停滞约 5.5 s 后靠停滞增益恢复，最终仍死锁在倒车段，实际应归为倒车死锁。
振荡：转弯后 3 s 窗口内、以 ±0.5 mm 迟滞计的路径穿越次数，17 条路线 × 5 种动力学合计。

### 2.3 重点路线（参数组 A；`focus_routes.csv` 包含全部组合）

| 动力学 | 路线 | 控制器 | 结果 | 时间 s | 终点 mm | RMSE mm | 最大横向 mm | 超调 ° | 振荡 | 半径 mm | 停滞 s | R↔F | L↔P |
|---|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| calibrated | right_angle（左 90°） | original | PASS | 6.6 | 4.6 | 9.2 | 18.0 | 22.5 | 0 | 35.5 | 0 | 0 | 0 |
| calibrated | right_angle | feasibility | PASS | 5.5 | 4.6 | 12.4 | 24.5 | 29.6 | 1 | 45.0 | 0 | 6 | 7 |
| calibrated | cw_90（右 90°） | original | PASS | 7.8 | 4.4 | 9.5 | 17.7 | 22.2 | 0 | 35.7 | 0 | 0 | 0 |
| calibrated | cw_90 | feasibility | PASS | 5.9 | 3.5 | 13.1 | 24.5 | 29.9 | 1 | 45.0 | 0 | 8 | 4 |
| calibrated | s_curve | original | EARLY | 15.0 | 4.9 | 10.3 | 18.8 | 23.6 | 0 | 35.7 | 0 | 0 | 0 |
| calibrated | s_curve | feasibility | PASS | 10.5 | 2.8 | 14.9 | 24.3 | 30.9 | 2 | 45.0 | 0 | 14 | 8 |
| calibrated | zigzag_turns | original | PASS | 12.7 | 4.4 | 9.8 | 18.9 | 23.5 | 2 | 45.0 | 0 | 2 | 0 |
| calibrated | zigzag_turns | feasibility | PASS | 10.5 | 4.3 | 11.7 | 24.7 | 30.3 | 3 | 45.0 | 0 | 4 | 8 |
| calibrated | closed_square | original | PASS | 17.4 | 4.8 | 10.5 | 19.0 | 23.8 | 0 | 35.5 | 0 | 8 | 0 |
| calibrated | closed_square | feasibility | PASS（2 个弯倒车完成） | 14.8 | 4.6 | 8.4 | 24.5 | 29.6 | 3 | 45.0 | 0 | 7 | 7 |
| calibrated | straight | 两者 | PASS | 2.2–2.3 | 3.8 / 4.7 | 0.4 | 0.6 | 0 | 0 | — | 0 | 0 | 0 |
| deadzone 20/23 | right_angle | original | TIMEOUT | 300 | 180.5 | — | — | — | — | — | 298.6 | 0 | 0 |
| deadzone 20/23 | right_angle | feasibility | PASS | 5.5 | 4.6 | 12.4 | 24.5 | 29.6 | 1 | 45.0 | 0 | 6 | 7 |
| deadzone 20/23 | cw_90 / s_curve / zigzag / turn_then_straight | original | 全部 TIMEOUT（停在拐角） | 300 | — | — | — | — | — | — | ≈299 | — | — |
| deadzone 20/23 | 同上 | feasibility | 全部 PASS | 5.9–10.5 | 2.8–4.9 | — | 24.3–24.7 | 29–31 | 1–3 | 45 | 0 | — | — |
| deadzone 20/23 | closed_square | feasibility | TIMEOUT（倒车死锁） | 300 | 10.8 | — | 24.5 | — | — | — | 285（倒车） | 7 | 7 |
| deadzone 20/23 | straight | original | TIMEOUT（终点前减速停滞） | 300 | 7.7 | — | — | — | — | — | 297.8 | — | — |
| deadzone 20/23 | straight | feasibility | PASS | 2.2 | 4.7 | — | — | — | — | — | 0 | — | — |

**观察【仿真结果】：** 开启 feasibility 层后，在不进入倒车的路线上（right_angle、cw_90、s_curve、zigzag_turns、turn_then_straight、straight），死区模型下的整条轨迹与 calibrated 下**逐值相同**。原因是所有前进指令都落在阈值之上，死区从来不会被触发。只有进入 REVERSE 的路线（例如 closed_square）会出现分歧。

---

## 3. 对六个重点问题的回答

**Q1 能否完整通过 90° 转弯？** 能【仿真】。

- right_angle、cw_90、turn_then_straight、duplicates 中的 90° 弯，在所有 PWM 组和所有动力学下都完成了。
- 死区模型下，原控制器在这些路线上全部停在拐角，从未完成转弯；修改后 A 组用时 5.5–9.8 s 通过，终点误差 3.5–4.9 mm。
- 有一处例外：A 组 ideal 下 right_angle 判为 EARLY，终点距离 5.07 mm，属于 Tree1 提前 STOP，转弯本身是完成的。
- 动画：
  - `figures/animations/right_angle_A_45_35_deadzone_20_23.gif/.mp4`
  - `cw_90_A_45_35_deadzone_20_23.*`
  - `right_angle_A_45_35_calibrated.*`
  - `right_angle_C_80_45_deadzone_20_23.*`

**Q2 PIVOT 会不会造成过大的转弯半径或横向偏移？** 不算过大，但比原控制器大【仿真】。

- PIVOT 的瞬时半径等于半个轮距（45 mm）。原控制器（在没有死区的模型里）用反向差速转，半径为 31–36 mm。
- 90° 弯外侧最大横向偏移约 24–25 mm，原来为 14–19 mm；航向超调约 30°，原来为 17–23°。
- 原因：PIVOT 只能以内轮为圆心转。偏移出现后，纯追踪的前视点在路径内侧，Tree1 的航向误差仍然很大，于是 PIVOT 持续到车头转过目标方向（right_angle 中 yaw 最高到约 116°），然后再反向修正。逐帧数据见 `rollouts/A_45_35/calibrated/feasibility/right_angle.csv` 的 1.40–3.90 s。

**Q3 LIFT 与 PIVOT 是否频繁切换？** 是（新问题 N2）。

- A 组 17 条路线 × 5 种动力学合计 347 次切换，单条路线最多 16 次；最密集时 1 s 内 9 次。
- 典型片段在转弯后的反向修正阶段：(22,0) PIVOT → (42,27) LIFT → (22,0) …，每 50–150 ms 换一次。
- 原因见 N2。

**Q4 转弯后是否有明显的反向修正和振荡？**

- 路径穿越振荡每条路线 0–3 次，没有发散。
- 但每个 90° 弯都有约 30° 的航向超调和一次反向修正（横向误差从 −24 mm 回到 +7 mm 左右），比原控制器明显。
- 更严重的是 N1：在闭合方形和 crossing 路线上，超调使下一个弯的切向误差超过 88.9°，Tree1 改为 REVERSE。
  - A 组 calibrated 下 closed_square 的第 2 和第 3 条边全部是倒车走完的，用时 9.6 s；原控制器全程前进。
  - 有死区时，这段倒车最终在终点前进入倒车死锁。

**Q5 倒车死锁和终点提前停车是否仍然存在？** 都存在。

- 倒车死锁：两种控制器都有 reverse 和 rotate_start_90 这两条路线（REVERSE 分支没有改动，接近终点时 base = −35 × 距离缩放，落入死区）。
- 修改后新增了 closed_square 和 crossing（经 N1 进入倒车）。A 组合计倒车死锁从 6 次增至 11 次，倒车行驶时间从 600 s 增至约 1,191 s（三种死区模型合计）。
- Tree1 提前 STOP：原控制器 7–11 次，修改后 5–13 次。都是 Tree1 节点 6 在目标距离 ≤ 5.07 mm 时判 STOP、但剩余弧长或终点距离略大于 5 mm 的边界用例，失败的路线随轨迹变化而变化。

**Q6 哪组 PWM 参数最好？** A（45/35）+ feasibility 层（见 2.2 节）。

- 通过数最多（61/85），RMSE 中位数最低（11.7 mm），最大横向偏移最小（25.4 mm），无停滞超时次数为 0，FORWARD 停滞只出现在 harsh 假设下（125 s，靠停滞增益恢复）。
- B、C、D 提高基础 PWM 后，通过数依次下降（57、49、50），并新增 8–19 次"不停滞却超时"（N6），最大横向偏移扩大到 75–116 mm。
- ROTATE 限幅从 45 提高到 60（C→D）基本没有影响。
- **建议实车验证使用 A 组参数（即仓库默认值）。** 这一点只是仿真结论，没有在实车上验证。

---

## 4. 新发现的问题（只记录和分析，按要求未修复）

| 编号 | 现象【仿真证据】 | 原因分析 | 影响 | 后续建议（未实施） |
|---|---|---|---|---|
| N1 | closed_square 和 crossing 在第一个弯 PIVOT 过头后，后续路段改为 REVERSE 行驶（`rollouts/A_45_35/calibrated/feasibility/closed_square.csv`，5.1 s 以后；`figures/A_45_35/calibrated/closed_square.png`） | PIVOT 半径固定，修正又慢，航向超调约 26°；下一个弯的切向误差 = 90° + 26° > 88.9°，命中 Tree1 节点 4→10→12（`tree1_model.hpp:19,25`，\|切向误差\| > 1.5511 rad = 88.9°）的 REVERSE 区 | 死区模型下这两条路线变成倒车死锁；倒车行驶时间翻倍 | 在 PIVOT 判据中加入"航向误差减小时提前退出"的条件，或在路线层面限制超调；需要先评估对 Q2 的影响 |
| N2 | LIFT↔PIVOT 来回切换，每秒最多 9 次 | 选择判据 `c_req² ≤ c_lift` 没有迟滞；最低 PWM 又随编码器状态切换（停止用 start 27，运动用 sustain 25）。PIVOT 让外轮转起来后，最低值变成 sustain，判据翻到 LIFT；LIFT 后内轮刚起步被判为停止，最低值又回到 start，再翻回 PIVOT | 指令在 (22,0) 和 (42,27) 之间大幅跳变，实车上可能带来机械冲击和电流尖峰【推断】 | 为模式选择加入迟滞，或规定最短保持时间（例如 150 ms） |
| N3 | ROTATE↔FORWARD 切换次数大幅增加：ideal 下 A 组 16→145，C 组 26→260 | PIVOT 的角速度比原来的反向差速慢，航向误差会在 Tree1 的 76.56° 阈值（`tree1_model.hpp:18`）附近停留，Tree1 本身没有迟滞，每 50 ms 切换一次 | 实车上相当于 ±35 PWM 和 PIVOT 指令交替，可能产生抖动【推断】 | 在 Tree1 输出之后加动作保持时间；属于 Tree1 层面的修改，需要另行批准 |
| N4 | 倒车死锁依然存在，且因 N1 变多 | REVERSE 分支未修改（没有倒车标定数据） | 死区模型下有 2–4 条路线超时 | 先完成倒车阈值测量（上一份报告第 10 节第 1 阶段），再把同样的约束扩展到 REVERSE |
| N5 | Tree1 提前 STOP 依然存在 | Tree1 节点 6：目标距离 ≤ 5.07 mm 且误差小时判 STOP，而 terminal 要求 ≤ 5.0 mm | 每组有 5–13 条路线 EARLY | 与本次修改无关，属于原有的终点边界问题 |
| N6 | 80/45、80/60（以及部分 60/45）参数下，right_angle、duplicates、zigzag_turns、ccw_75 即使不停滞也会超时 | 高速转弯后到达终点时仍有 7–11 mm 横向偏差；剩余弧长 ≤ 5 mm，但终点距离 > 5 mm，terminal 永远不满足；之后 Tree1 进入 ROTATE/REVERSE 循环（倒车教师规则未标定），越走越远。**两种控制器都有**，feasibility 层略多（C 组 3→4 条路线） | 提高基础 PWM 有害 | 保持 FORWARD_PWM = 45。另外，上一份报告第 9.3 节"跳过终点窗口"的说法**不成立**，以本报告为准 |
| N7 | s_curve 第 3 个弯在两种控制器下都判为"未完成" | 判据要求 ±5°，而 S 形路线是连续的 ±45° 弯，在前进 50 mm 之前就进入了终点段 | 只影响统计 | 判据局限，结论不受影响 |

---

## 5. 可视化输出

- **每条路线的修改前后对照图：** `figures/<参数组>/<动力学>/<路线>.png`，4 × 5 × 17 = 340 张。
  - 左侧：目标路径和实际 XY 轨迹叠加。标记含义：△ 转向开始（|航向误差| 升过 15°），□ ROTATE→FORWARD，✕ 最大横向偏移（附数值），● 最终停车位置，★ 终点。
  - 右侧 6 个子图：左右轮 PWM（实线为左轮，虚线为右轮；浅色带为 ±20/±23 死区）；yaw 和 Tree1 航向误差；左右编码器每 50 ms 增量；有符号横向误差；Tree1 状态；feasibility 状态（UNCHANGED / LIFT / PIVOT），以及停滞增益（如有）。
  - 原控制器为蓝色，修改后为橙色。图下方附有两种控制器的关键指标。
- **直角转弯动画：** `figures/animations/*.gif` 和 `*.mp4`，原控制器和修改后左右并排，每帧 100 ms，显示 Tree1 动作、PWM、feasibility 状态和航向误差，停滞时标出 "WHEELS STALLED"。
- **汇总图：** `figures/summary_pass_counts.png`、`figures/summary_tradeoffs.png`。

---

## 6. 数据文件

| 文件 | 内容 |
|---|---|
| `rollouts/<参数组>/<动力学>/<控制器>/<路线>.csv` | 680 条完整轨迹，每 50 ms 一行：位姿、PWM（含补偿前）、Tree1 动作和航向误差、轮速、编码器、feasibility 状态、最低 PWM、停滞增益、路段、横向误差、航向误差 |
| `all_runs_metrics.csv` | 每次运行一行，含全部指标 |
| `all_turns.csv` | 每个转弯是否完成、完成时间和行驶方式 |
| `group_summary.csv`、`config_ranking.csv`、`focus_routes.csv`、`reverse_and_rotate_switching.csv` | 汇总表 |
| `equivalence/` | 可参数化策略与部署控制器逐字节一致的证明 |
| `run_config.json`、`source_sha256.json`、`git_head.txt` | 实验配置、源码哈希、git 版本 |

---

## 7. 修改后的代码入口

### 7.1 固件（StampC3）调用链

```
StampC3_Template.ino:56        controller.update(robot, server)
 └ Controller.cpp:173          Controller_c::update()          每 10 ms 读编码器、更新里程计
   └ Controller.cpp:211        runDecisionTrees()              每 50 ms：Tree1 → 编码器增量 → Tree2
     ├ Tree1PathController::step()                             航向误差、FORWARD/ROTATE/REVERSE/STOP
     ├ Controller.cpp:234      tree2_motor::predict(…, &feedback, &motion_state, command, &diagnostics)
     │  └ Tree2MotorController.cpp:37   predict()              原 measured-v1 公式（逐字保留）
     │     └ Tree2MotorController.cpp:125  tree2_feasibility::allocateForward()  ← 新增的可行性层
     │        └ Tree2MotorFeasibility.h:112                     LIFT / PIVOT / 停滞增益
     ├ robot.setMotorPWM(command)
     └ Controller.cpp:256      publishDebug()                  "DBG,..." 调试行（TCP 和串口）
```

| 要改什么 | 位置 |
|---|---|
| 开关 feasibility 层 | `Tree2MotorController.h:14`，`TREE2_MOTOR_FEASIBILITY`（默认 1） |
| 起步和持续阈值、停滞增益 | `Tree2MotorFeasibility.h:59`，`FORWARD_LIMITS{{26,22},{27,25},2,10,3}` |
| 基础 PWM 和旋转限幅 | `Tree2MotorController.h:26,28`（仓库值 45 / 35） |
| 调试输出开关 | `Controller.h` 中的 `TREE2_DEBUG_TELEMETRY`（默认 1） |
| 构建环境 | `platformio.ini`：`stampc3`（新版）、`stampc3_no_feasibility`（回滚）、`stampc3_legacy` |

### 7.2 DigitalTwin（Processing）

```
DigitalTwin/Controller.pde:47     core.step(x, y, yaw, prevL, prevR, feedback)
 └ TwoTreeController.java:81      step()
   └ TwoTreeController.java:128   motors()
     └ :149  MotorFeasibility.allocateForward()   （DigitalTwin/MotorFeasibility.java:25，与 C++ 逐值一致）
```

- 关闭可行性层：启动参数 `-Dtree2.feasibility=false`。
- 选择动力学：`DIGITALTWIN_DYNAMICS=ideal|calibrated|deadzone`；死区阈值用 `-Dstiction.left.start=…` 等参数设置（`DigitalTwin/MotorStiction.java`）。
- 注意：DigitalTwin GUI 里的基础 PWM 和旋转限幅仍然写死为 45 / 35（`TwoTreeController.java`）。如果要测其他参数，请使用离线脚本中的 `AblationPolicy`。

### 7.3 离线验证与测试

| 用途 | 命令 / 文件 |
|---|---|
| 本次全部实验 | `python3 tests/run_tree2_postfix_validation.py build`，然后依次运行 `equivalence`、`rollouts --config A_45_35`、`metrics --config A_45_35`、`aggregate` |
| 单次运行 | `java -cp build-host/tree2-postfix-validation/sketch OfflineRollouts ablation:1:1:1:45:35 deadzone <输出目录>`（spec 格式：cos : speedScale : feasibility : FORWARD : ROTATE） |
| 出图和动画 | `python3 tools/plot_tree2_postfix.py routes` / `summary` / `animate …` |
| 单元测试 | `tests/tree2_feasibility_tests.cpp`、`tests/controller_cycle_tests.cpp`（CMake 目标：`tree2_feasibility_tests`、`controller_cycle_tests`） |
| ESP32 编译（只编译，不上传） | `pio run -e stampc3 -e stampc3_no_feasibility -e stampc3_legacy` |
