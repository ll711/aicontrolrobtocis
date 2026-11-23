# Tree2 实测动力学辨识、DigitalTwin 校准与控制分析

日期：2026-11-19。工程：`RoboticsScienceAndSystems-main`。本报告引用本机实际运行的 CSV/JSON，不将仿真称为独立实车测量。

## 1. 结果与工程决定

本轮完成原始数据审计、分组静态辨识、两种动力学下的 32 组合外围策略消融、差速增益试验、同指令开环回放和 Java/C++ 验证。主实验为 **78 组 × 17 场景 = 1,326 次闭环运行**，另有低 PWM 假设敏感性实验 **136 次**。没有删除超时、提前 STOP 或终点边界失败。

**默认硬件控制器保持 measured-forward-v1；实验增益未部署。** Tree1、12 叶 CART、原始标签、原始数据、90 mm 轮距、10 ms 物理步长、50 ms 控制周期和 5 mm 几何终点条件均未更改。

1. 旧报告把完整 13 PWM 轮差算成约 21°/s，多算了一倍；原理想模型实际为约 10.35°/s。
2. 旧“settling time”只取首次入带，不证明持续稳定。新口径区分首次入带、连续保持 0.5 s、持续至 3 s 窗末以及删失观测。
3. 实测静态轮速响应显著高于默认 1.25 mm/s/PWM；命令模仿 MAE 好并不意味着路径控制更好。
4. 1.5 倍差速实验在两种动力学下均有 8/8 标准路线通过，但部分小角/75° 场景仍失败；3 倍增益在两种动力学下结果分歧较大。
5. 校准模型大量使用未测低 PWM 和负 PWM 区域。它可用于解释与敏感性研究，尚不足以预测实体车闭环性能。

| 动力学 | 策略 | 标准路线 | 全部场景 | 直角时间 s | 直角有符号横误差 RMS mm | S 形时间 s |
|---|---|---|---|---|---|---|
| ideal | legacy | 7/8 | 13/17 | 7.70 | 4.83 | 9.90 |
| ideal | deployed | 7/8 | 12/17 | 12.90 | 6.50 | 27.65 |
| ideal | gain1p5 | 8/8 | 13/17 | 10.40 | 4.33 | 19.50 |
| ideal | gain3 | 5/8 | 11/17 | 8.50 | 2.30 | 12.90 |
| calibrated | legacy | 6/8 | 12/17 | 300.00 | 27.91 | 300.00 |
| calibrated | deployed | 7/8 | 15/17 | 6.65 | 9.19 | 15.00 |
| calibrated | gain1p5 | 8/8 | 15/17 | 5.20 | 7.38 | 10.25 |
| calibrated | gain3 | 8/8 | 17/17 | 3.90 | 5.32 | 6.20 |

时间均包括失败的观测时长，300 s 表示超时。通过必须同时满足真实 Controller 已停止、Tree1 `terminal=true`、终点距离 ≤5.000 mm。某些距离已小于 5 mm 的提前 STOP 仍失败，原因可能是剩余弧长略大于 5 mm。没有放宽该条件。

## 2. 原始指标及控制链路审计

### 2.1 单位、轮差与运动学

`MotorsModel.pde` 原映射为 `map(PWM,-200,200,-0.25,+0.25)`，单位 mm/ms，即 `v=1.25 PWM` mm/s。`OdometryModel.pde` 使用 `distance=(dL+dR)/2`、`deltaTheta=(dR-dL)/90`，先用旧航向积分位置，再更新航向。半径 16 mm、358.3 count/rev，对应 0.280578 mm/count；90 mm 是沿用的名义轮距，未用外部测量重新标定。

$$\omega=\frac{v_R-v_L}{90}=\frac{13\times1.25}{90}=0.180556\ \mathrm{rad/s}=10.345\ ^\circ/\mathrm{s}.$$

Tree2 输出是 **right minus left 的完整 PWM 差值**。实际混合为 `L=base-diff/2`、`R=base+diff/2`。只有把左右分别改成 `base±13` 才会形成 26 PWM 差值和约 20.69°/s，现有代码没有这样做。正的顺时针误差要求负轮差；里程计 yaw 逆时针为正。

### 2.2 前进平均 PWM、插值和外围规则

前进基准为 `45*cos(angle)*clamp(max(goal,remaining)/20mm,0,1)`；倒车为 −35。新版前进另乘 `min(|diff|/nominal,1)`，`nominal=min(90*(|angle|-0.36°),140)`；死区内 difference=0，速度缩放返回 1。ROTATE 为原来的 `clamp(45*angle,±35)` 及左右反号。最终轮差头部余量 `±2*(100-|base|)`、单轮 ±100 和整数四舍五入始终保留。

新前进模型与历史 PWM 无关。12 个原始叶先插值，再在跨零区加入 (0,0) 锚点、±0.36° 死区及 `90*(|angle|-deadband)` 角度包络。倒车仍为原部署的带方向保护教师规则，没有用前进数据冒充倒车辨识。

平均 PWM 缩放只有在左右速度相同、过原点且成比例时，才直接保持“差速/平均值”对应的曲率关系。实测仿射截距、左右差异、低区桥接及反转回退会破坏这个简化关系。

### 2.3 稳定、横误差和振荡口径

- 主指标为原 Tree1 单调 `progress` 对应**当前路线段**的有符号横误差：`e=tangent_x*(y-y0)-tangent_y*(x-x0)`。不在交叉点按最近路径跳到另一条支路。另报最近有限线段距离 RMS 和当前有限段距离 RMS；二者与有符号支撑直线距离不是同一个量。
- 航向同时报告车体相对路线切线误差与倒车时补 π 的行进航向误差；详细 CSV 含实际角误差、PWM、编码器、路线段和目标索引。
- 路径跨越采用 ±0.5 mm 迟滞，在相同段和移动模式内累计；换段清空跨越状态。单次在出弯参考线上换边不等于反复振荡。另报峰值之后的跨越，排除角点进入过程的影响。
- PWM 总换号、同段移动换号、目标误差符号不变时的非预期换号、命令与误差方向相反的样本分别报告。S 形正常换段和预期左右转向不计入“非预期换号”。这些仍是操作性指标，不替代物理振荡幅度。
- ROTATE 进入次数、涉及 ROTATE 的模式转换次数，以及 ROTATE↔FORWARD 次数单独报告。
- 每个角点观察后续当前段的最多 3 s，遇到下一角点或停车就截断。首次 `|e|≤2 mm`、首次连续保持 0.5 s 的开始/确认时刻、最后一次入带后持续到窗末的时刻分别保存。持续窗末稳定要求至少保持 0.5 s；完整窗口稳定要求整个 3 s 都在带内。短窗口标 `insufficient_observation`，不外推缺失的 1/2/3 s 数据。

旧路线测试源码曾含 `error<=5.1` 的外围评分，但还要求 Tree1 原 5 mm terminal。此次新 harness 明确按 `<=5.0` 评分；旧测试源码和结果保留作历史参考，没有借用该 0.1 mm 余量。

| 动力学 | 策略 | 首次入带 s | 峰值后首次入带 s | 连续保持起点 s | 确认 s | 持续到窗末起点 s | 实际窗长 s | 状态 |
|---|---|---|---|---|---|---|---|---|
| ideal | legacy | 0.00 | 1.80 | — | — | — | 3.00 | not_settled |
| ideal | deployed | 0.00 | — | 0.00 | 0.50 | — | 3.00 | not_settled |
| ideal | gain1p5 | 0.00 | — | 0.00 | 0.50 | — | 3.00 | not_settled |
| ideal | gain3 | 0.10 | 2.25 | 2.25 | 2.75 | — | 3.00 | not_settled |
| calibrated | legacy | 0.00 | 0.95 | — | — | — | 3.00 | not_settled |
| calibrated | deployed | 0.00 | — | — | — | — | 3.00 | not_settled |
| calibrated | gain1p5 | 0.00 | 2.25 | — | — | — | 3.00 | not_settled |
| calibrated | gain3 | 0.00 | 1.20 | — | — | — | 2.20 | insufficient_observation |

理想模型旧版在约 2 s 接近 2 mm 后又增大，因此原报告的首次入带数字不能叫稳定时间。新版在角点附近短暂入带，随后偏离，也不能因为首次入带为 0 s 或曾保持 0.5 s 就宣称已收敛。校准模型 3 倍增益的直角路线结束较早，窗口不足 3 s，明确删失。

## 3. 实测电机动力学辨识

### 3.1 数据、批次及分组

111 个 CSV 中，3 个为逐字节相同的副本；其余为 36 组 raw/summary/angle_bins 三联表。仅原始时序用于动力学。去重得到 323,825 行、720 轮，所有原始字段完整，时间单调。阶段数：WAIT 141,543；STRAIGHT 103,060；TURN 43,198；SETTLE 35,988；DONE 36。

使用左右 PWM、左右轮速、theta、timestamp、phase 和左右 count。左右编码器与 theta 的增量关系 RMS 差约 2.22e−6 rad，说明与名义 16 mm/90 mm 换算一致；它们共享编码器来源，不能证明物理轮距准确，也不能验证滑移。

训练为 5/10/25/30/35/40/55/60/65/70/90° 的完整 22 会话/440 轮；验证为 15/45/80° 的 6 会话/120 轮；测试为 20/50/75/85° 的 8 会话/160 轮。会话及其全部相邻样本不跨集合。沿用原先预分配，不随机拆行。动力学拟合含 STRAIGHT 和 TURN，且排除阶段开始后前 500 ms，100 ms 时间窗只接受 100–110 ms 长度；拟合行数为训练 66,661、验证 18,509、测试 26,554。

左转全部来自 11 月 17 日，右转 5° 来自 11 月 18 日，其余右转来自 11 月 19 日。方向与日期、电池/地面等未记录因素混淆；左右转差异不能全部归因于方向。留一日期压力测试和左右方向留出误差已保存。

### 3.2 测量与模型

多数行间隔 20 ms（320,856 个会话内间隔），轮速遥测变化间隔中位数约 100 ms、90 分位约 200 ms。使用 count 在前 100 ms 的增量算速度，配对这段区间开始处的历史命令平均值，避免拿当前刚变更的 PWM 去解释此前运动。拟合用每轮等总权重；比较过原点比例模型与仿射模型，仅按验证会话 RMSE 选择。最终两轮均选择仿射模型。测试只用于报告，没有回填模型。

| 轮 | 斜率 mm/s/PWM | 截距 mm/s | 密集支持 PWM | 原理想测试 MAE | 校准测试 MAE | 校准测试 RMSE | 测试每轮等权 MAE |
|---|---|---|---|---|---|---|---|
| left | 3.841193 | -29.623763 | 22–41 | 51.096 | 3.447 | 4.306 | 3.454 |
| right | 3.602191 | -23.596224 | 25–41 | 50.106 | 2.752 | 3.531 | 2.752 |

上表基于准稳态样本，不能套用于所有起步/制动行。负截距的零交点落在未采样低区，**不能解释成已测得的启动死区**。密集支持区按训练命令四舍五入后每档 ≥100 行确定；稀疏瞬态正 PWM 虽最高到左 72/右 73，也不视为稳态高端已验证。

日志带有目标轮速且 PWM 随时序调节；当前仓库未找到原采集反馈程序，不能独立确认其完整反馈实现。数据不是独立开环随机阶跃。因此这是低复杂度经验响应映射，不能从良好的相关拟合声称已辨识摩擦、电池、惯性或完整因果传递函数。

| 轮 | 斜率会话 bootstrap 95% | 截距会话 bootstrap 95% | 20/100 ms 编码器速度差 RMS | 遥测/100 ms 编码器差 RMS |
|---|---|---|---|---|
| left | 3.615–3.984 | -34.112–-22.586 | 6.283 | 3.291 |
| right | 3.356–3.740 | -27.968–-15.827 | 6.279 | 3.035 |

bootstrap 为 160 次完整训练会话重采样，seed=42；重采样副本使用独立组名，保留其抽中次数。它描述批次内不确定性，不包括未测环境偏移。

### 3.3 启动、方向、滞后和噪声

没有 0 与左 22/右 25 之间的非零稳态 PWM，也没有负 PWM。启动是递增 PWM 的闭环斜坡，首个编码器运动时的 PWM/延迟已逐轮保存到 `startup_ramp_events.csv`；这不能区分启转阈值、加速滞后和调节器动作。TURN 中低速内轮已在运动，也不能当作静止启转实验。

对持续至少 800 ms、实际速度变化 ≥15 mm/s 的 TURN 事件，按 20 ms count 速度的三点平均和 60 ms 保持测半响应。左转两轮中位数约 60 ms；右转左轮约 60 ms、右轮约 80 ms，右转右轮有效事件较少。此值包含观测平均/反馈动作，不能直接作为纯电机时间常数。另以相同样本比较 0–200 ms 命令延迟的验证残差；不同轮的最优值不一致，已保存全部候选。**没有把这些诊断强行变成惯性或延迟参数写进仿真。**

WAIT 零命令段存在编码器变化，其来源未独立确认；SETTLE 中也有零命令后余动记录。静态校准不声称预测停车滑行；后续必须独立采集启停动态。

## 4. 两种 DigitalTwin 动力学及同指令对比

模式 A `ideal` 为原课程线性模型，默认启用，浮点积分与历史版本相同。模式 B `calibrated` 为显式选择的经验前进静态模型：

- 密集支持区内用上表左右独立仿射映射。
- `0<PWM<min` 用 (0,0) 到支持下边界的直线桥接，属于未验证假设，没有添加死区。
- 高于支持上界时按边界速度/PWM 比例延伸，属于未验证高端假设。
- 负 PWM 回退原理想映射，明确未校准；零 PWM 即刻零速，没有凭空加入制动或余动。
- 每条轨迹保存双轮负指令和超出支持区的物理采样比例，任何闭环结论必须连同该比例阅读。

选择示例：在启动 Processing 前设置 `$env:DIGITALTWIN_DYNAMICS='calibrated'`，然后运行原 `RunSimulation.ps1`；设为 `ideal` 或清除此变量回到课程模型。Java 也支持 `-Ddigitaltwin.dynamics=ideal|calibrated`。实验 harness 显式选择动力学，不受用户环境变量影响。

| 相同 2 s PWM | 模型 | 左速 mm/s | 右速 mm/s | 转角 ° | 终点 x mm | 终点 y mm |
|---|---|---|---|---|---|---|
| constant_30_30 | ideal | 37.50 | 37.50 | 0.00 | 75.00 | 0.00 |
| constant_30_30 | calibrated | 85.61 | 84.47 | -1.45 | 170.06 | -2.15 |
| constant_22_35 | ideal | 27.50 | 43.75 | 20.69 | 69.72 | 12.66 |
| constant_22_35 | calibrated | 54.88 | 102.48 | 60.60 | 129.82 | 75.41 |
| constant_35_25 | ideal | 43.75 | 31.25 | -15.92 | 74.05 | -10.30 |
| constant_35_25 | calibrated | 104.82 | 66.46 | -48.84 | 151.42 | -68.36 |

三组常值 PWM 均在密集正向支持范围内。13 PWM 的 (22,35) 在理想模型中为约 10.35°/s，经验映射约 30.30°/s；相同 PWM 的位移与转角明显不同。相等 (30,30) 命令在经验映射下出现轻微方向偏置，体现拟合到的左右不对称。

另将 8 个留出会话的第 1 轮完整命令（STRAIGHT→TURN→SETTLE 至首条 WAIT）送入真实 Processing motor/odometry 类，与日志的编码器里程计比较。PWM 零阶保持到下一个 10 ms 物理区间，更新对齐误差 <10 ms；没有添加观测噪声或动态参数。平均值是八轮等权，未当作独立外部位姿验证。

| 同原始命令回放 | 位置 RMS mm（对记录里程计） | 末端差 mm | 航向 RMS ° |
|---|---|---|---|
| ideal | 130.56 | 189.20 | 21.01 |
| calibrated | 13.90 | 15.36 | 1.85 |

经验映射减少了这八轮的系统性速度/转角差，但仍有起步、停车和轨迹残差。回放只有每个测试会话第 1 轮，不能以此代替全部 160 轮动态验证；全部测试轮的准稳态轮速误差另见第 3 节。

## 5. Tree2 控制消融实验

### 5.1 可独立控制的机制

使用固定原 Tree1 和固定原 CART 表，以 5 位 mask 控制：bit0 叶间插值 I、bit1 零点锚定 Z、bit2 ±0.36° 死区 D、bit3 角度 PWM 包络 E、bit4 `forwardSpeedScale` S。遍历全部 32 组合，另跑无保护的原始 CART、旧版和正式新版。Z 仅在 I 打开时生效；D 在 E 开启时可能被包络的零区覆盖，重复轨迹属于机制重叠的真实结果，不将它说成额外贡献。最终单轮限幅和混合余量始终保留。

32 组合中都保留当前角误差的方向保护，使实验不重新引入历史差速翻号；`raw_cart` 单独给出未保护原始叶值。倒车固定原正式新版规则；因此 `raw_cart` 与先前 B 的倒车分支不同，不能把它们叫同一实验。旧 A/B/C 和旧失败记录完整保留，新主表明确记录自身设置。

`f31` 为 I/Z/D/E/S 全开，已与正式默认新版在两种动力学下所有 34 条完整轨迹逐字节一致。以下为从完整策略一次关闭一个机制；只改变指定开关，其余一致。

| 动力学 | 版本 | 变化 | 标准 | 全部 | 直角 s | S 形 s | 直角 RMS mm |
|---|---|---|---|---|---|---|---|
| ideal | deployed | 完整新版 | 7/8 | 12/17 | 12.90 | 27.65 | 6.50 |
| ideal | f30 | 关 I；Z 因此不生效 | 8/8 | 12/17 | 12.95 | 27.75 | 6.53 |
| ideal | f29 | 仅关 Z | 2/8 | 3/17 | 300.00 | 300.00 | 6.56 |
| ideal | f27 | 仅关 D | 7/8 | 12/17 | 12.90 | 27.65 | 6.50 |
| ideal | f23 | 仅关 E | 8/8 | 11/17 | 12.85 | 27.60 | 6.49 |
| ideal | f15 | 仅关 S | 5/8 | 8/17 | 300.00 | 300.00 | 3.22 |
| ideal | raw_cart | 原始叶，无保护 | 6/8 | 9/17 | 15.10 | 300.00 | 13.47 |
| calibrated | deployed | 完整新版 | 7/8 | 15/17 | 6.65 | 15.00 | 9.19 |
| calibrated | f30 | 关 I；Z 因此不生效 | 7/8 | 16/17 | 6.70 | 15.00 | 9.20 |
| calibrated | f29 | 仅关 Z | 1/8 | 2/17 | 300.00 | 300.00 | 0.07 |
| calibrated | f27 | 仅关 D | 7/8 | 15/17 | 6.65 | 15.00 | 9.19 |
| calibrated | f23 | 仅关 E | 7/8 | 16/17 | 6.65 | 14.95 | 9.18 |
| calibrated | f15 | 仅关 S | 7/8 | 12/17 | 300.00 | 8.85 | 31.89 |
| calibrated | raw_cart | 原始叶，无保护 | 7/8 | 10/17 | 300.00 | 8.90 | 31.76 |

零点锚定关闭且速度缩放开启时，插值零交点偏离原点；方向保护可能把一段非零角误差的差速截成 0，缩放随后把平均 PWM 也降成 0，从而停滞。某些超时轨迹 RMS 很小，不能用小 RMS 掩盖未完成。去掉速度缩放在理想模型下会显著改变曲率并诱发 ROTATE/FORWARD 反复切换；这与简单地提高基准速度是同一类风险，未作为默认修复。

### 5.2 全部 32 组合结果

mask 按 I/Z/D/E/S 位编码。以下给出标准/全部通过数；每组 17 条轨迹和全部指标在 `route_metrics.csv` 与 `closed_loop_results.json` 中。

| mask | I Z D E S | ideal 标准/全部 | calibrated 标准/全部 |
|---|---|---|---|
| f00 | 0 0 0 0 0 | 5/8; 8/17 | 7/8; 10/17 |
| f01 | 1 0 0 0 0 | 5/8; 8/17 | 7/8; 12/17 |
| f02 | 0 1 0 0 0 | 5/8; 8/17 | 7/8; 10/17 |
| f03 | 1 1 0 0 0 | 6/8; 8/17 | 7/8; 12/17 |
| f04 | 0 0 1 0 0 | 5/8; 8/17 | 6/8; 10/17 |
| f05 | 1 0 1 0 0 | 5/8; 8/17 | 7/8; 12/17 |
| f06 | 0 1 1 0 0 | 5/8; 8/17 | 6/8; 10/17 |
| f07 | 1 1 1 0 0 | 6/8; 8/17 | 7/8; 12/17 |
| f08 | 0 0 0 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f09 | 1 0 0 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f10 | 0 1 0 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f11 | 1 1 0 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f12 | 0 0 1 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f13 | 1 0 1 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f14 | 0 1 1 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f15 | 1 1 1 1 0 | 5/8; 8/17 | 7/8; 12/17 |
| f16 | 0 0 0 0 1 | 8/8; 12/17 | 8/8; 14/17 |
| f17 | 1 0 0 0 1 | 2/8; 3/17 | 1/8; 2/17 |
| f18 | 0 1 0 0 1 | 8/8; 12/17 | 8/8; 14/17 |
| f19 | 1 1 0 0 1 | 8/8; 11/17 | 7/8; 16/17 |
| f20 | 0 0 1 0 1 | 8/8; 12/17 | 7/8; 14/17 |
| f21 | 1 0 1 0 1 | 2/8; 3/17 | 1/8; 2/17 |
| f22 | 0 1 1 0 1 | 8/8; 12/17 | 7/8; 14/17 |
| f23 | 1 1 1 0 1 | 8/8; 11/17 | 7/8; 16/17 |
| f24 | 0 0 0 1 1 | 8/8; 12/17 | 7/8; 16/17 |
| f25 | 1 0 0 1 1 | 2/8; 3/17 | 1/8; 2/17 |
| f26 | 0 1 0 1 1 | 8/8; 12/17 | 7/8; 16/17 |
| f27 | 1 1 0 1 1 | 7/8; 12/17 | 7/8; 15/17 |
| f28 | 0 0 1 1 1 | 8/8; 12/17 | 7/8; 16/17 |
| f29 | 1 0 1 1 1 | 2/8; 3/17 | 1/8; 2/17 |
| f30 | 0 1 1 1 1 | 8/8; 12/17 | 7/8; 16/17 |
| f31 | 1 1 1 1 1 | 7/8; 12/17 | 7/8; 15/17 |

### 5.3 差速增益实验

独立版本测试 gain=1.5/2/3/4，只在前进差速上增益，随后仍受角度包络与轮 PWM 余量约束。平均 PWM 的速度缩放仍使用 **gain=1 的参考差速**：在相同角误差/剩余距离时，放大差速不会偷偷提高平均 PWM。轨迹中平均 PWM 可以因后续角误差不同而变化；这不是修改基准 PWM。没有历史差速输入，也没有更改标签。

| 动力学 | 增益版本 | 标准 | 全部 | 直角 s | 直角 RMS mm | 出弯 2 s 有符号误差 mm | S 形 s |
|---|---|---|---|---|---|---|---|
| ideal | deployed | 7/8 | 12/17 | 12.90 | 6.50 | -7.57 | 27.65 |
| ideal | gain1p5 | 8/8 | 13/17 | 10.40 | 4.33 | -8.91 | 19.50 |
| ideal | gain2 | 6/8 | 11/17 | 9.30 | 3.15 | -8.03 | 15.65 |
| ideal | gain3 | 5/8 | 11/17 | 8.50 | 2.30 | -3.53 | 12.90 |
| ideal | gain4 | 7/8 | 13/17 | 8.40 | 2.24 | -3.33 | 12.70 |
| calibrated | deployed | 7/8 | 15/17 | 6.65 | 9.19 | -16.51 | 15.00 |
| calibrated | gain1p5 | 8/8 | 15/17 | 5.20 | 7.38 | -12.43 | 10.25 |
| calibrated | gain2 | 8/8 | 15/17 | 4.50 | 6.15 | 3.29 | 8.15 |
| calibrated | gain3 | 8/8 | 17/17 | 3.90 | 5.32 | -0.77 | 6.20 |
| calibrated | gain4 | 8/8 | 16/17 | 3.65 | 4.91 | -1.11 | 5.55 |

1.5 倍增益改善理想模型的总体直角 RMS 与耗时，但其 2 s 横误差可能比 gain=1 更大，不能声称所有转弯指标改善。3 倍在理想模型下仍有多条标准路线提前 STOP；校准主假设下则 17/17。这是模型依赖和终点边界敏感性，不能挑选最好的一列用于硬件推广。

## 6. 全部标准路线及指定场景

除八条标准路线外，复用九个原指定场景：cw_90、cw_75、ccw_75、±5° 小角、zigzag_turns、turn_then_straight、near_goal_offset、rotate_start_90。路线点和初始 yaw 逐组保存于 routes.csv。以下终点行为用“通过”或真实原因标注；标准与小角失败均保留。

### ideal：旧版、默认新版与 1.5 倍差速

| 路线/场景 | 旧版 | 默认新版 | gain1.5 |
|---|---|---|---|
| straight | 5.50 s / 4.750 mm / 通过 | 5.50 s / 4.750 mm / 通过 | 5.50 s / 4.750 mm / 通过 |
| right_angle | 7.70 s / 4.901 mm / 通过 | 12.90 s / 4.714 mm / 通过 | 10.40 s / 4.917 mm / 通过 |
| closed_square | 15.45 s / 4.903 mm / 通过 | 31.90 s / 5.011 mm / 提前 STOP | 23.70 s / 4.966 mm / 通过 |
| s_curve | 9.90 s / 4.818 mm / 通过 | 27.65 s / 4.870 mm / 通过 | 19.50 s / 4.557 mm / 通过 |
| crossing | 18.25 s / 5.060 mm / 提前 STOP | 30.75 s / 4.978 mm / 通过 | 28.80 s / 4.986 mm / 通过 |
| reverse | 7.05 s / 4.875 mm / 通过 | 7.05 s / 4.937 mm / 通过 | 7.05 s / 4.937 mm / 通过 |
| rotate_start | 6.60 s / 4.412 mm / 通过 | 11.45 s / 4.700 mm / 通过 | 9.15 s / 4.471 mm / 通过 |
| duplicates | 6.30 s / 4.752 mm / 通过 | 12.20 s / 4.986 mm / 通过 | 9.10 s / 4.698 mm / 通过 |
| cw_90 | 8.10 s / 4.996 mm / 通过 | 14.65 s / 4.685 mm / 通过 | 11.90 s / 4.781 mm / 通过 |
| cw_75 | 7.90 s / 4.951 mm / 通过 | 13.55 s / 4.880 mm / 提前 STOP | 11.15 s / 4.764 mm / 提前 STOP |
| ccw_75 | 7.90 s / 4.951 mm / 通过 | 12.25 s / 5.062 mm / 提前 STOP | 10.10 s / 5.010 mm / 提前 STOP |
| small_plus_5 | 9.05 s / 4.843 mm / 提前 STOP | 9.05 s / 4.759 mm / 提前 STOP | 9.05 s / 4.759 mm / 提前 STOP |
| small_minus_5 | 9.05 s / 4.843 mm / 提前 STOP | 9.05 s / 4.759 mm / 提前 STOP | 9.05 s / 4.759 mm / 提前 STOP |
| zigzag_turns | 12.75 s / 4.711 mm / 通过 | 29.00 s / 4.901 mm / 通过 | 21.00 s / 4.832 mm / 通过 |
| turn_then_straight | 12.30 s / 4.840 mm / 通过 | 23.85 s / 4.849 mm / 通过 | 18.75 s / 4.963 mm / 通过 |
| near_goal_offset | 7.65 s / 4.625 mm / 提前 STOP | 7.65 s / 4.546 mm / 通过 | 7.65 s / 4.546 mm / 通过 |
| rotate_start_90 | 6.80 s / 4.892 mm / 通过 | 6.95 s / 4.483 mm / 通过 | 6.95 s / 4.483 mm / 通过 |

### calibrated：旧版、默认新版与 1.5 倍差速

| 路线/场景 | 旧版 | 默认新版 | gain1.5 |
|---|---|---|---|
| straight | 2.30 s / 3.981 mm / 通过 | 2.30 s / 3.828 mm / 通过 | 2.30 s / 3.828 mm / 通过 |
| right_angle | 300.00 s / 120.335 mm / 超时 | 6.65 s / 4.557 mm / 通过 | 5.20 s / 3.718 mm / 通过 |
| closed_square | 7.55 s / 4.142 mm / 通过 | 17.35 s / 4.757 mm / 通过 | 12.55 s / 3.834 mm / 通过 |
| s_curve | 300.00 s / 120.159 mm / 超时 | 15.00 s / 4.930 mm / 提前 STOP | 10.25 s / 4.558 mm / 通过 |
| crossing | 16.45 s / 4.814 mm / 通过 | 18.70 s / 4.748 mm / 通过 | 17.95 s / 4.838 mm / 通过 |
| reverse | 7.05 s / 4.875 mm / 通过 | 7.05 s / 4.937 mm / 通过 | 7.05 s / 4.937 mm / 通过 |
| rotate_start | 3.20 s / 4.933 mm / 通过 | 5.40 s / 3.993 mm / 通过 | 4.40 s / 4.657 mm / 通过 |
| duplicates | 2.90 s / 3.926 mm / 通过 | 6.50 s / 4.873 mm / 通过 | 4.60 s / 4.653 mm / 通过 |
| cw_90 | 300.00 s / 121.460 mm / 超时 | 7.75 s / 4.388 mm / 通过 | 6.00 s / 4.827 mm / 通过 |
| cw_75 | 300.00 s / 121.574 mm / 超时 | 6.75 s / 3.980 mm / 通过 | 5.35 s / 4.651 mm / 提前 STOP |
| ccw_75 | 300.00 s / 118.122 mm / 超时 | 5.90 s / 4.841 mm / 提前 STOP | 4.70 s / 5.012 mm / 提前 STOP |
| small_plus_5 | 3.75 s / 3.856 mm / 通过 | 3.75 s / 3.742 mm / 通过 | 3.75 s / 3.742 mm / 通过 |
| small_minus_5 | 3.75 s / 4.438 mm / 通过 | 3.75 s / 3.987 mm / 通过 | 3.75 s / 3.987 mm / 通过 |
| zigzag_turns | 5.75 s / 3.998 mm / 通过 | 12.70 s / 4.401 mm / 通过 | 9.70 s / 4.351 mm / 通过 |
| turn_then_straight | 5.65 s / 4.069 mm / 通过 | 12.35 s / 4.737 mm / 通过 | 9.55 s / 4.788 mm / 通过 |
| near_goal_offset | 3.15 s / 4.359 mm / 通过 | 3.15 s / 4.303 mm / 通过 | 3.15 s / 4.303 mm / 通过 |
| rotate_start_90 | 6.60 s / 4.658 mm / 通过 | 6.75 s / 4.708 mm / 通过 | 6.75 s / 4.708 mm / 通过 |

每组另统计有符号误差范围、最大横偏、车体及行进航向 RMS、PWM 差值/换号、ROTATE 进入/转换次数、稳定窗、停车原因与剩余弧长；不是只给成功率。绝对误差和有符号误差不得混读，倒车车体朝向与行进方向相差 π 也不能当作控制振荡。

## 7. 欠转向、振荡与低区不确定性

### 7.1 欠转向的解释

原实验以固定左右轮速设定完成弧线，到角后才进入零 PWM 的 SETTLE。接近目标时记录标签仍保持非零轮差。CART 学到的是这一采集控制器的 PWM 分配，不是“给动态前视目标跟踪器选择最优曲率”。较大角误差时新叶值约 14–25 PWM，而旧教师的角增益会请求更大轮差。把它送进默认低轮速系数的仿真，转向权限明显偏小；平均 PWM 缩放虽减小曲率失配，也拉长路线时间。1.5 倍差速提高响应而不抬高基准，说明转向权限是因素之一；仍未解决所有终点与小角案例。

### 7.2 有符号跨越和指令异常

| 动力学 | 策略 | 全段路径跨越 | 3 s 窗峰值后跨越 | PWM 全换号 | 同误差符号非预期换号 | PWM 方向不符样本 | ROTATE 进入 | ROTATE↔FORWARD |
|---|---|---|---|---|---|---|---|---|
| ideal | legacy | 3 | 1 | 2 | 2 | 2 | 0 | 0 |
| ideal | deployed | 2 | 0 | 1 | 0 | 0 | 0 | 0 |
| ideal | gain1p5 | 2 | 0 | 2 | 1 | 0 | 0 | 0 |
| ideal | gain3 | 2 | 1 | 1 | 1 | 0 | 0 | 0 |
| calibrated | legacy | 3 | 2 | 2839 | 1421 | 1421 | 1419 | 3 |
| calibrated | deployed | 2 | 0 | 2 | 0 | 0 | 0 | 0 |
| calibrated | gain1p5 | 4 | 1 | 2 | 0 | 0 | 0 | 0 |
| calibrated | gain3 | 3 | 2 | 2 | 0 | 0 | 0 | 0 |

旧版在部分理想工况耗时更短，保留这一结论。校准假设下旧版某些路线出现持续循环/超时，也保留这些失败；它们受到未测区回退及闭环延迟缺失的影响，不宣称实体旧车一定会发生同样现象。原始 CART 可以在几何误差很小的同时频繁 PWM 换号，命令抖动与车身摆幅需要分别报告。

### 7.3 校准模型支持范围与敏感性

| 策略 | 路线 | 左超支持采样 | 右超支持采样 | 左负 PWM | 右负 PWM |
|---|---|---|---|---|---|
| legacy | straight | 93.5% | 93.5% | 0.0% | 0.0% |
| legacy | right_angle | 92.3% | 75.8% | 48.0% | 74.7% |
| legacy | s_curve | 92.6% | 75.8% | 47.9% | 74.8% |
| legacy | reverse | 99.3% | 99.3% | 99.3% | 99.3% |
| deployed | straight | 93.5% | 93.5% | 0.0% | 0.0% |
| deployed | right_angle | 81.2% | 90.2% | 44.4% | 0.0% |
| deployed | s_curve | 89.0% | 87.0% | 24.3% | 38.7% |
| deployed | reverse | 99.3% | 99.3% | 99.3% | 99.3% |
| gain1p5 | straight | 93.5% | 93.5% | 0.0% | 0.0% |
| gain1p5 | right_angle | 87.5% | 81.7% | 42.3% | 0.0% |
| gain1p5 | s_curve | 79.5% | 86.3% | 23.4% | 41.0% |
| gain1p5 | reverse | 99.3% | 99.3% | 99.3% | 99.3% |
| gain3 | straight | 93.5% | 93.5% | 0.0% | 0.0% |
| gain3 | right_angle | 87.2% | 59.0% | 29.5% | 0.0% |
| gain3 | s_curve | 45.2% | 66.1% | 21.0% | 33.9% |
| gain3 | reverse | 99.3% | 99.3% | 99.3% | 99.3% |

超支持比例按所有 10 ms 物理采样计算，分母包括起步等待和 STOP 周期；零命令作为静态锚点计在支持内。低 PWM 可能是当前速度缩放导致，高端则因基准 45 超过密集支持 41，内轮反转及 REVERSE 使用未校准回退。不能由这一模式的高成功率直接推断实车效果。

为检验低区假设，额外把 `0<PWM<min` 从直线桥接改为原理想映射，正支持区、负区、高区和控制器都不变。这个刻意保守的替代会在边界不连续，**只是敏感性假设，不是第二个已测模型**。先用相同匿名子类但不改映射，验证全部 68 条桥接对照轨迹与主实验逐字节相同，再只切换低区规则。

| 低区假设 | 策略 | 标准 | 全部 | 直角时间 s | 直角 RMS mm |
|---|---|---|---|---|---|
| bridge | legacy | 6/8 | 12/17 | 300.00 | 27.91 |
| bridge | deployed | 7/8 | 15/17 | 6.65 | 9.19 |
| bridge | gain1p5 | 8/8 | 15/17 | 5.20 | 7.38 |
| bridge | gain3 | 8/8 | 17/17 | 3.90 | 5.32 |
| ideal_low | legacy | 5/8 | 10/17 | 300.00 | 25.02 |
| ideal_low | deployed | 8/8 | 14/17 | 8.75 | 7.09 |
| ideal_low | gain1p5 | 7/8 | 12/17 | 6.10 | 4.28 |
| ideal_low | gain3 | 8/8 | 13/17 | 3.90 | 5.28 |

上述差异是未测区对结论的影响，应据此决定下一轮采样范围，而不是任选一个更好看的假设。尚未辨识的电池效应、摩擦、惯性、原地旋转和负 PWM 没有被伪装成实测参数。

## 8. 工程修改、隔离与回滚

| 文件 | 作用 |
|---|---|
| `DigitalTwin/MotorsModel.pde` | 显式 ideal/calibrated 选择、原 ideal 默认不变、支持区统计 |
| `DigitalTwin/MotorCalibration.java` | 自动生成的静态经验正向映射，含明确域外假设 |
| `DigitalTwin/TwoTreeController.java` | 可选 MotorPolicy 注入；无参构造仍走原部署适配器 |
| `DigitalTwin/ExperimentalTree2Policy.java` | 仅仿真的独立开关和固定基准差速增益 |
| `models/motor_forward_empirical_v1.json` | 动力学训练参数、系数、支持区及 seed |
| `tools/analyze_motor_dynamics.py` | 去重、分组拟合、采样/滞后/方向/启动审计、导出 |
| `tools/tree2_dynamics_metrics.py` | 有符号误差、换向、删失稳定窗定义 |
| `tools/analyze_turn_details.py` | 修正旧分析，输出独立 corrected JSON，保留旧 JSON |
| `tools/report_tree2_dynamics.py` | 从实际输出生成本报告与图 |
| `tests/ProcessingDynamicsExperiments.java` | 真实 Processing 草图类、原 Tree1、17 场景严格评分 |
| `tests/run_tree2_dynamics_experiments.py` | 32 组合与增益、完整轨迹、历史等价检查、仅重算指标 |
| `tests/ProcessingMotorReplay.java`、`tests/run_motor_replays.py` | 同 PWM 和留出原命令开环回放 |
| `tests/experimental_tree2_policy.hpp` 等 parity 测试 | 桌面独立 C++ 实验镜像，未包含进固件 |
| `tests/run_dynamics_host_checks.py` | 不依赖 first_tree 的真实 C++ 适配器和周期/协议检查 |
| `tests/run_low_pwm_sensitivity.py` | 单独低区假设子类及桥接控制检查 |
| `tests/test_tree2_dynamics_metrics.py` | 防止首次入带误判、窗口删失与 S 弯误计的回归检查 |
| `tests/verify_dynamics_artifacts.py` | 全轨迹时间戳、严格终点、输入范围和固定角平均 PWM 检查 |

`StampC3_Template/Tree2MotorController.cpp`、`Tree2ControlPolicy.h`、Tree1 和旧模型/旧固件完全保留，实验类没有写入 Arduino 工程或 PlatformIO 默认配置。没有烧录、未声称实车验证。恢复仿真基线只需 ideal + 无实验策略；硬件仍可用原 `stampc3_legacy` 回滚环境和既有二进制。

开始时已有用户修改与上一轮未跟踪成果。保存于 `baseline/git_status.txt`、`baseline/preexisting.patch`、`baseline/source_sha256.json` 及相关源码副本；没有 git reset/checkout 或覆盖旧实验目录。数据、Tree1、原 CART 和默认固件源的最终完整性检查另见 `integrity.json`。

## 9. 实际验证及未完成项

| 检查 | 结果 | 证据 |
|---|---|---|
| cycles_measured | 通过 | PASS: 233 controller cycle checks using actual Controller.cpp and odometry |
| cycles_legacy | 通过 | PASS: 233 controller cycle checks using actual Controller.cpp and odometry |
| routes | 通过 | PASS: 402 route protocol checks |
| java_cpp_measured | 通过 | 11070 例；离散差异 0；最大几何差 1.78e-15 |
| java_cpp_legacy | 通过 | 11070 例；离散差异 0；最大几何差 1.78e-15 |
| experimental_java_cpp | 通过 | 18118 例；整数 PWM 差异 0；±75° 共 802 历史探针反号 0 |
| processing_logic | 通过 | PASS: 86 checks executing actual RouteEditor/TCPTelemetry PDE source with Java API stubs；PASS: sketch mouse/telemetry/world-view wiring checks; headless PDE logic only (no GUI rendering). |
| 指标回归 | 通过 | 5 个测试：首次入带/保持/删失/S 弯/迟滞 |
| 默认仿真回归 | 通过 | A/C 原八条路线逐样本位置、动作、PWM、进度与历史数据一致 |
| 完整策略/实验注入 | 通过 | f31 与正式版本 34 条完整轨迹逐字节一致 |
| 低区控制组 | 通过 | 68 条完整轨迹与主校准版本逐字节一致 |

最终全轨迹复核另见 `final_validation.json`：1,326 条完整轨迹、1,833,840 个控制采样点通过结构及终点评分检查，488 条失败均保留；45 组固定角增益输入的平均 PWM 变化不超过整数取整的 0.5 PWM。

外部 `first_tree/cpp/tree1_runtime.hpp` 不在工作区，因此 CMake 独立原始 Tree1 对照的 `tree_models_tests` / 完整 CTest 未执行；没有用当前复制源码假造外部独立参考。已用 MSVC 直接编译真实固件适配器，执行新旧版各 233 个 Controller 周期断言、402 个协议断言和上述完整 Java/C++ 几何/PWM 一致性检查。GUI/协议逻辑 86 项是有 API 替身的逻辑检查，不称 GUI 实际渲染测试。

低区敏感性 harness 首次编译因覆写方法访问级别而失败，修正为 public 后重新编译并完成全部运行；这不影响主实验。实体板不存在，烧录、轮速阶跃、外部位姿、停止余动、倒车/原地旋转动态、板上周期与功耗均未验证。全矩阵中的超时/提前 STOP 在 JSON、CSV 中保留，未列为“测试程序崩溃”。

## 10. 图表与复现

![真实同命令与留出回放](../simulation-results/dynamics-calibration/figures/heldout_command_replay.png)

![新旧闭环路径](../simulation-results/dynamics-calibration/figures/closed_loop_paths.png)

![有符号出弯恢复](../simulation-results/dynamics-calibration/figures/signed_turn_recovery.png)

![各机制独立消融](../simulation-results/dynamics-calibration/figures/mechanism_ablation.png)

![差速增益权衡](../simulation-results/dynamics-calibration/figures/gain_tradeoffs.png)

![低 PWM 不确定性](../simulation-results/dynamics-calibration/figures/low_pwm_sensitivity.png)

其余图：`identification/motor_mapping.png`、`figures/identical_pwm_paths.png`、`figures/recorded_turn_response.png`。

从工程根目录运行（已有 Processing 4.5.7 和本地依赖）：

```powershell
. .\.tools\run_env.ps1
$env:PYTHONIOENCODING='utf-8'
python tests/test_tree2_dynamics_metrics.py
python tests/run_tree2_dynamics_experiments.py
python tests/run_motor_replays.py
python tests/run_dynamics_host_checks.py
python tests/run_low_pwm_sensitivity.py
python tools/analyze_turn_details.py
python tools/report_tree2_dynamics.py
# 只改指标时：复用原完整轨迹，不重复物理仿真
python tests/run_tree2_dynamics_experiments.py --analyze-only
```

完整运行入口默认对 1,326 条路线保留逐控制周期 CSV（含初始/末态），物理仍以 10 ms 积分，控制 50 ms。物理支持区计数使用全部 10 ms 步。主程序把路线未达标返回码 2 当成实验结果保存，不删除失败。每组 Java 原始输出在 logs 中；所有输入、系数、raw hashes、编译源码 hashes、mask、gain、split 和随机种子可查。

| 输出 | 内容 |
|---|---|
| `simulation-results/dynamics-calibration/closed_loop_results.json` | 两种动力学全部 78 组/1,326 条路线、角点指标及默认回归 |
| `route_metrics.csv` | 每条路线的平面统计，包含失败、终点和换向 |
| `rollouts/ideal/`、`rollouts/calibrated/` | 全部命令、运动、误差与段索引 CSV |
| `identification/identification.json`、`session_splits.csv` | 原始审计、会话分组、候选拟合、留日期与滞后诊断 |
| `identification/*_pwm_bins.csv`、`trial_fit_summary.csv` | 分箱轮速与逐轮拟合摘要 |
| `identification/startup_ramp_events.csv`、`turn_response_events.csv` | 起步与长转弯响应事件 |
| `models/motor_forward_empirical_v1.json` | 固定训练参数与导出系数 |
| `open_loop/` | 三组常命令与八轮原始命令回放、观测输入及误差 |
| `low_pwm_sensitivity/` | 假设替换与桥接控制的 136 条完整轨迹、隔离 Java 源码 |
| `host_checks.json`、`java_cpp_*.json` | 实际 C++/Java/控制周期/协议测试 |
| `logs/` | 各组执行日志、校准、回放、主机检查日志 |
| `integrity.json`、`artifact_manifest.json` | 受保护输入完整性和结果 SHA256 清单 |
| `docs/tree2_analysis_details_corrected.json` | 修正后的历史出弯指标；旧 JSON 未覆盖 |

## 11. 后续实车验证

1. 原硬件默认版本继续保留。先完成正反向低 PWM 阶梯/随机阶跃：左右轮分别从静止递增、再从运行递减，覆盖 0–50，增加 1–20 的密集采样；单独记录停止余动。正负与左右方向都要采集，不能以正向镜像代替。
2. 同一日期随机交错左右转与各增益，固定电源、地面、负载和采样设置，记录电池电压及会话编号。记录原始 count、实际发送 PWM、接收/采样时间和轮速更新时刻，分离 20 ms 采样、100 ms 速度估计、通信延迟及电机响应。
3. 先以轮离地、限流和急停核对通道/符号，确认 STOP 与断连行为；再用低速地面 A/B：默认新版与隔离 gain1.5，包含左右 75°、±5°、单直角、S 形、出弯回直和近终点。若不满足启转/停止要求，不据此增大发车基准。
4. 外部相机/标记或独立测量给出位姿。用相同 5 mm 终点和 2 mm/0.5 s/3 s 稳定定义分析有符号横误差、转向峰值、反复跨越、非预期 PWM 换号、ROTATE 切换、完成时间及停车余动，保留未收敛/不足窗案例。
5. 用独立会话检验新动力学后，再决定是否增加已辨识滞后、重新设计曲率映射或进入固件候选版本。当前结果支持继续研究差速权限和低 PWM 动态，不支持宣称已完成实体路径性能提升。
