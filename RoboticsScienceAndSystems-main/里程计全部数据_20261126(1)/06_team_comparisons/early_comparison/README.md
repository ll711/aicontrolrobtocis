# Path reproduction：转弯跑偏从哪里来？

我用自己的小车做了手推实验，再把同一段编码器数据按两套固定参数重算。团队代码默认轮半径为 16.00 mm。我的直线标定得到有效半径 16.85 mm。下表两列都保持轮距 90 mm、每圈 358.3 个计数。数据整理至 11 月 25 日。

| 手推实验 | 外部参照 | 默认半径的均方根误差 | 有效半径的均方根误差 |
| --- | --- | ---: | ---: |
| 直线 10 次，前进和倒退各 5 次 | 车头同一点沿直尺的实际位移，约 ±100 mm | 4.88 mm | 1.54 mm |
| 转角 10 次，左转和右转各 5 次 | 车身中心线对准纸上的两条垂直轴，约 ±90° | 7.72° | 3.67° |

默认参数在 10/10 次转动中低估了转角幅值。例如右转第 3 次，纸面读数约为 −90°。编码器先后算出 −77.70° 和 −81.83°。所以，里程计尺度可能影响控制器对剩余转角的判断。即使换成 16.85 mm，这一次仍差约 8.17°。

我随后固定有效半径 16.85 mm，用全部 10 次左右轮行程差和带符号的纸面转角拟合一个共同轮距。离线冻结的候选值为 **86.888 mm**，尚未写入小车。按这个轮距回算同一批数据，转角均方根误差是 **2.02°**。这是样本内误差。纸面对线精度尚未量化，±180° 留出验证目前完成 0/10 次。

![逐次绝对误差，蓝圈为代码默认半径，橙色菱形为个人标定有效半径](odometry_error_by_trial.png)

## 如何读两个 CSV

- `translation_100mm.csv` 中前进为正，倒退为负。`reference_mm` 是实际尺读位移，所以有 +103 和 −102 mm。`x_*` 是沿起始朝向的位移。计算过程逐行更新位姿，用每一步更新前的朝向投影到 x 轴。
- `turns_90deg.csv` 中左转为正，右转为负。每行包含两轮净计数、两种半径在 90 mm 轮距下的转角，以及冻结轮距的组内回算值（`yaw_fitted_deg`）。`gyro_corrected_deg` 是按各次会话静止偏置（`gyro_bias_dps`，单位 °/s）修正后积分得到的陀螺仪角度。所有角度误差均以纸面方向为参照。
- 前 6 次由原记录固件采集。11 月 25 日的后 4 次使用顶部指示灯常亮的记录固件，保存完整串口数据，再按首次轮动截取预先约定的 60 秒。两批都用手转车，按同一几何公式和首尾静止条件核对结果。每次会话保留自己的陀螺仪偏置。`firmware_profile` 和 `parent_capture_id` 可追溯固件和完整记录。
- 两表的 `residual_*` 均为「模型估计 − 带符号的外部参照」，图中比较前两种固定参数的绝对误差。`capture_id` 对应本地 `_checks` 下的数据。直线取自 `individual-completion-20261116/bidirectional100-final-summary.json`。转角取自 `angle-resume-20261125/angular-series.json` 的全部 10 条合格标定记录，并核对了每次的 `manual-rotation-confirmed-check.json`。轮距取自该会话的 `manual-wheelbase-candidate/candidate-manifest.json`。

将 MATLAB 当前目录设为本文件夹即可复核。

```matlab
D = readtable("translation_100mm.csv");
A = readtable("turns_90deg.csv");
sqrt(mean([D.residual_r16_mm, D.residual_r16_85_mm].^2, 1))   % mm
sqrt(mean([A.residual_r16_deg, A.residual_r16_85_deg, A.residual_fitted_deg].^2, 1)) % deg
```

## 下一次实车重点看什么

团队固件用两轮计数计算位姿。转角取决于两轮走过的距离差与轮距的比值。因此，同一段计数既能用来核对代码，也能用来比较参数。团队车的实际烧录版本和构建选项还需核实。这里对照的是主干提交 `57b0a63` 的默认构建。[默认几何参数](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/OdometryModel.h#L35) · [位姿更新](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/OdometryModel.cpp#L53-L67)

路径控制器瞄准沿路线前方 20 mm 的点。例如，车沿直线行驶，距一个直角还剩 10 mm 时，目标点就已经进入下一段约 10 mm。此时目标方位偏约 45°，所以即使定位准确，车也可能提前转向。控制器再根据方向误差计算左右轮 PWM。[前瞻距离](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/tree1_config.hpp#L5-L7) · [目标点计算](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/Tree1PathController.cpp#L171-L183) · [轮命令](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/Tree2MotorController.cpp#L53-L72)

这批资料目前缺少团队车同一次带电转弯的路线、遥测和独立轨迹。拿到数据后，可以把三者按时间对齐。如果俯拍轨迹和里程计都显示提前入弯，先查前瞻目标和模式切换。如果俯拍朝向与编码器朝向分开，先查几何参数和轮胎滑移。如果左右 PWM 差先变化，但两轮计数差的变化滞后，再查电机响应。固件输出的 PWM 是命令，轮速可以用两次计数之差除以时间再换算。[遥测字段](https://github.com/ll711/aicontrolrobtocis/blob/57b0a6300dd1714adc9326031f95b8e3159a6d8b/RoboticsScienceAndSystems-main/StampC3_Template/Controller.cpp#L229-L266)

[查看轮距拟合图](wheelbase_fit.png)。上图显示各次转动对应的有效轮距，下图显示同一组记录在拟合前后的带符号转角误差。
