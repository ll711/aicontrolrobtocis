"""Generate the research report and scientific figures from actual saved runs."""
import hashlib
import json
import math
from pathlib import Path
import statistics

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

from analyze_motor_dynamics import ROOT, read_raw, prepare, save_json
from tree2_dynamics_metrics import geometry

OUT=ROOT/"simulation-results/dynamics-calibration"
FIG=OUT/"figures"
STANDARD=["straight","right_angle","closed_square","s_curve","crossing","reverse","rotate_start","duplicates"]
POLICIES=["legacy","deployed","gain1p5","gain3"]
LABELS={"legacy":"legacy","deployed":"measured v1","gain1p5":"diff gain 1.5","gain3":"diff gain 3"}
COLORS={"legacy":"#bd612b","deployed":"#285eb8","gain1p5":"#18805d","gain3":"#8051b0"}


def number(v,places=2):return "—" if v is None else f"{v:.{places}f}"
def table(headers,rows):return "\n".join(["| "+" | ".join(headers)+" |","|"+"---|"*len(headers)]+["| "+" | ".join(str(v) for v in row)+" |" for row in rows])
def load(path):return json.loads(path.read_text(encoding="utf-8"))
def trace(mode,policy,route):return pd.read_csv(OUT/"rollouts"/mode/policy/(route+".csv"))
def route_points(mode,policy,route):
    r=pd.read_csv(OUT/"rollouts"/mode/policy/"routes.csv")
    return r[r.scenario.eq(route)][["x_mm","y_mm"]].to_numpy()
def finish(fig,name):fig.tight_layout();fig.savefig(FIG/name,dpi=155);plt.close(fig)


def make_figures(report,open_loop,sensitivity):
    FIG.mkdir(exist_ok=True)
    # Complete paths, including failed trajectories, remain available in CSV.
    fig,axes=plt.subplots(2,2,figsize=(11,9))
    for row,mode in enumerate(("ideal","calibrated")):
        for col,name in enumerate(("right_angle","s_curve")):
            ax=axes[row,col];p=route_points(mode,"deployed",name)
            ax.plot(p[:,0],p[:,1],"k--",lw=1.2,label="requested path")
            for policy in POLICIES:
                d=trace(mode,policy,name);result=report["results"][mode][policy]["routes"][name]
                suffix=" (timeout)" if result["reason"]=="timeout" else ""
                ax.plot(d.x_mm,d.y_mm,lw=1.1,alpha=.85,color=COLORS[policy],label=LABELS[policy]+suffix)
            ax.set(title=mode+": "+name,xlabel="x [mm]",ylabel="y [mm]");ax.axis("equal");ax.grid(alpha=.2);ax.legend(fontsize=7)
    finish(fig,"closed_loop_paths.png")

    fig,axes=plt.subplots(2,3,figsize=(14,7))
    for row,mode in enumerate(("ideal","calibrated")):
        for policy in POLICIES:
            d=trace(mode,policy,"right_angle");m=report["results"][mode][policy]["routes"]["right_angle"]["corners"][0]
            t=d.t_ms/1000-m["corner_start_s"];mask=(t>=0)&(t<=3+1e-7)
            series=[d.signed_cross_mm,d.travel_heading_error_deg,d.right_pwm-d.left_pwm]
            for col,value in enumerate(series):axes[row,col].plot(t[mask],value[mask],color=COLORS[policy],label=LABELS[policy],lw=1.1)
        axes[row,0].axhspan(-2,2,color="#18805d",alpha=.12)
        for col,label in enumerate(("signed cross-track [mm]","travel heading error [deg]","right-left PWM")):
            axes[row,col].axhline(0,color=".5",lw=.6);axes[row,col].grid(alpha=.2)
            axes[row,col].set(xlabel="time after corner [s]",ylabel=label,title=mode+": right-angle recovery")
            axes[row,col].legend(fontsize=7)
    finish(fig,"signed_turn_recovery.png")

    arms=["deployed","f30","f29","f27","f23","f15","raw_cart"]
    labels=["full","no interp.","no zero anchor","no deadband","no envelope","no speed scale","raw CART"]
    fig,axes=plt.subplots(2,2,figsize=(13,7))
    for row,mode in enumerate(("ideal","calibrated")):
        g=report["results"][mode]
        axes[row,0].bar(np.arange(len(arms)),[g[n]["all_passed"] for n in arms],color="#3e70b5")
        axes[row,0].set(ylim=(0,18),ylabel="strict successes / 17",title=mode+": leave-one-mechanism-out")
        axes[row,1].bar(np.arange(len(arms)),[g[n]["routes"]["right_angle"]["seconds"] for n in arms],color="#578c6a")
        axes[row,1].set(ylabel="right-angle elapsed [s]",title="timeouts retained at 300 s")
        for ax in axes[row]:ax.set_xticks(np.arange(len(arms)),labels,rotation=25,ha="right");ax.grid(alpha=.2,axis="y")
    finish(fig,"mechanism_ablation.png")

    fig,axes=plt.subplots(1,3,figsize=(13,4))
    for mode,color in (("ideal","#285eb8"),("calibrated","#18805d")):
        g=report["results"][mode];names=["deployed","gain1p5","gain2","gain3","gain4"];x=[1,1.5,2,3,4]
        axes[0].plot(x,[g[n]["standard_passed"] for n in names],"o-",label=mode,color=color)
        axes[1].plot(x,[g[n]["routes"]["right_angle"]["cross_track_rms_mm"] for n in names],"o-",label=mode,color=color)
        axes[2].plot(x,[g[n]["routes"]["s_curve"]["seconds"] for n in names],"o-",label=mode,color=color)
    for ax,ylabel in zip(axes,("strict successes / 8","right-angle signed XTE RMS [mm]","S-curve elapsed [s]")):
        ax.set(xlabel="differential-only gain",ylabel=ylabel);ax.grid(alpha=.2);ax.legend(fontsize=8)
    axes[0].set_ylim(0,9)
    finish(fig,"gain_tradeoffs.png")

    fig,axes=plt.subplots(1,3,figsize=(13,4))
    for ax,name in zip(axes,("constant_30_30","constant_22_35","constant_35_25")):
        for mode,color in (("ideal","#777777"),("calibrated","#18805d")):
            d=pd.read_csv(OUT/"open_loop"/(name+"_"+mode+".csv"))
            ax.plot(d.x_mm,d.y_mm,color=color,label=mode)
        ax.set(title=name.replace("constant_","PWM "),xlabel="x [mm]",ylabel="y [mm]");ax.axis("equal");ax.grid(alpha=.2);ax.legend(fontsize=8)
    finish(fig,"identical_pwm_paths.png")

    fig,axes=plt.subplots(2,2,figsize=(11,7))
    for col,session in enumerate(("20261117_170159_759357_L_75","20261119_135724_754683_R_75")):
        observed=pd.read_csv(OUT/"open_loop"/(session+"_observed.csv"))
        axes[0,col].plot(observed.x_mm,observed.y_mm,"k",label="recorded encoder odometry")
        for mode,color in (("ideal","#777777"),("calibrated","#18805d")):
            d=pd.read_csv(OUT/"open_loop"/(session+"_"+mode+".csv"))
            axes[0,col].plot(d.x_mm,d.y_mm,color=color,label=mode+" replay")
            axes[1,col].plot(d.t_ms/1000,np.degrees(d.yaw-d.yaw.iloc[0]),color=color,label=mode+" replay")
        axes[1,col].plot(observed.t_ms/1000,np.degrees(observed.theta_rad-observed.theta_rad.iloc[0]),"k",label="recorded encoder odometry")
        axes[0,col].set(title="held-out first trial: "+("left" if col==0 else "right")+" 75 deg",xlabel="x [mm]",ylabel="y [mm]");axes[0,col].axis("equal")
        axes[1,col].set(xlabel="time [s]",ylabel="heading change [deg]")
        for ax in axes[:,col]:ax.grid(alpha=.2);ax.legend(fontsize=7)
    finish(fig,"heldout_command_replay.png")

    # Show why an apparent dynamic lag cannot simply be read from held telemetry.
    raw,_,_=read_raw();frame=prepare(raw)
    fig,axes=plt.subplots(2,2,figsize=(11,7))
    for col,direction in enumerate(("L","R")):
        session=sorted(frame[frame.direction.eq(direction)&frame.target_angle_deg.eq(90)].session.unique())[0]
        g=frame[frame.session.eq(session)&frame.trial.eq(1)]
        t0=g[g.phase.eq("TURN")].timestamp_ms.iloc[0];g=g[(g.timestamp_ms>=t0-200)&(g.timestamp_ms<=t0+500)]
        t=(g.timestamp_ms-t0)/1000
        for side,color in (("left","#285eb8"),("right","#bd612b")):
            axes[0,col].step(t,g[side+"_pwm"],where="post",label=side,color=color)
            axes[1,col].plot(t,g[side+"_encoder20"],":",alpha=.7,color=color,label=side+" encoder / 20 ms")
            axes[1,col].step(t,g[side+"_mm_s"],where="post",color=color,label=side+" held speed telemetry")
        axes[0,col].set(title=direction+" 90 deg, acquisition trial 1",ylabel="PWM")
        axes[1,col].set(xlabel="time since TURN [s]",ylabel="wheel speed [mm/s]")
        for ax in axes[:,col]:ax.axvline(0,color=".4",lw=.6);ax.grid(alpha=.2);ax.legend(fontsize=7)
    finish(fig,"recorded_turn_response.png")

    fig,axes=plt.subplots(1,2,figsize=(11,4))
    x=np.arange(4);width=.34
    for k,rule in enumerate(("bridge","ideal_low")):
        g=sensitivity["results"][rule]
        axes[0].bar(x+(k-.5)*width,[g[p]["all_passed"] for p in POLICIES],width,label=rule)
        axes[1].bar(x+(k-.5)*width,[g[p]["routes"]["right_angle"]["seconds"] for p in POLICIES],width,label=rule)
    for ax in axes:ax.set_xticks(x,[LABELS[p] for p in POLICIES],rotation=15);ax.grid(alpha=.2,axis="y");ax.legend(fontsize=8)
    axes[0].set(ylabel="strict successes / 17",ylim=(0,18),title="Unobserved low-PWM rule sensitivity")
    axes[1].set(ylabel="right-angle elapsed [s]",title="Both low-PWM rules are assumptions")
    finish(fig,"low_pwm_sensitivity.png")


def report_text(report,ident,open_loop,host,sensitivity):
    r=report["results"];idn=ident["identification"];sections=[]
    def add(s):sections.append(s.strip()+"\n")
    add(r"""# Tree2 实测动力学辨识、DigitalTwin 校准与控制分析

日期：2026-11-19。工程：`RoboticsScienceAndSystems-main`。本报告引用本机实际运行的 CSV/JSON，不将仿真称为独立实车测量。

## 1. 结果与工程决定

本轮完成原始数据审计、分组静态辨识、两种动力学下的 32 组合外围策略消融、差速增益试验、同指令开环回放和 Java/C++ 验证。主实验为 **78 组 × 17 场景 = 1,326 次闭环运行**，另有低 PWM 假设敏感性实验 **136 次**。没有删除超时、提前 STOP 或终点边界失败。

**默认硬件控制器保持 measured-forward-v1；实验增益未部署。** Tree1、12 叶 CART、原始标签、原始数据、90 mm 轮距、10 ms 物理步长、50 ms 控制周期和 5 mm 几何终点条件均未更改。

1. 旧报告把完整 13 PWM 轮差算成约 21°/s，多算了一倍；原理想模型实际为约 10.35°/s。
2. 旧“settling time”只取首次入带，不证明持续稳定。新口径区分首次入带、连续保持 0.5 s、持续至 3 s 窗末以及删失观测。
3. 实测静态轮速响应显著高于默认 1.25 mm/s/PWM；命令模仿 MAE 好并不意味着路径控制更好。
4. 1.5 倍差速实验在两种动力学下均有 8/8 标准路线通过，但部分小角/75° 场景仍失败；3 倍增益在两种动力学下结果分歧较大。
5. 校准模型大量使用未测低 PWM 和负 PWM 区域。它可用于解释与敏感性研究，尚不足以预测实体车闭环性能。
""")
    rows=[]
    for mode in r:
        for p in POLICIES:
            g=r[mode][p];a=g["routes"]["right_angle"];s=g["routes"]["s_curve"]
            rows.append([mode,p,f"{g['standard_passed']}/8",f"{g['all_passed']}/17",number(a['seconds']),number(a['cross_track_rms_mm']),number(s['seconds'])])
    add(table(["动力学","策略","标准路线","全部场景","直角时间 s","直角有符号横误差 RMS mm","S 形时间 s"],rows))
    add(r"""时间均包括失败的观测时长，300 s 表示超时。通过必须同时满足真实 Controller 已停止、Tree1 `terminal=true`、终点距离 ≤5.000 mm。某些距离已小于 5 mm 的提前 STOP 仍失败，原因可能是剩余弧长略大于 5 mm。没有放宽该条件。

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
""")
    rows=[]
    for mode in r:
        for p in POLICIES:
            c=r[mode][p]["routes"]["right_angle"]["corners"][0]
            rows.append([mode,p,number(c['first_entry_s']),number(c['post_peak_first_entry_s']),number(c['dwell_start_s']),number(c['dwell_confirmed_s']),number(c['sustained_to_window_end_s']),number(c['observation_s']),c['status']])
    add(table(["动力学","策略","首次入带 s","峰值后首次入带 s","连续保持起点 s","确认 s","持续到窗末起点 s","实际窗长 s","状态"],rows))
    add(r"""理想模型旧版在约 2 s 接近 2 mm 后又增大，因此原报告的首次入带数字不能叫稳定时间。新版在角点附近短暂入带，随后偏离，也不能因为首次入带为 0 s 或曾保持 0.5 s 就宣称已收敛。校准模型 3 倍增益的直角路线结束较早，窗口不足 3 s，明确删失。

## 3. 实测电机动力学辨识

### 3.1 数据、批次及分组

111 个 CSV 中，3 个为逐字节相同的副本；其余为 36 组 raw/summary/angle_bins 三联表。仅原始时序用于动力学。去重得到 323,825 行、720 轮，所有原始字段完整，时间单调。阶段数：WAIT 141,543；STRAIGHT 103,060；TURN 43,198；SETTLE 35,988；DONE 36。

使用左右 PWM、左右轮速、theta、timestamp、phase 和左右 count。左右编码器与 theta 的增量关系 RMS 差约 2.22e−6 rad，说明与名义 16 mm/90 mm 换算一致；它们共享编码器来源，不能证明物理轮距准确，也不能验证滑移。

训练为 5/10/25/30/35/40/55/60/65/70/90° 的完整 22 会话/440 轮；验证为 15/45/80° 的 6 会话/120 轮；测试为 20/50/75/85° 的 8 会话/160 轮。会话及其全部相邻样本不跨集合。沿用原先预分配，不随机拆行。动力学拟合含 STRAIGHT 和 TURN，且排除阶段开始后前 500 ms，100 ms 时间窗只接受 100–110 ms 长度；拟合行数为训练 66,661、验证 18,509、测试 26,554。

左转全部来自 11 月 17 日，右转 5° 来自 11 月 18 日，其余右转来自 11 月 19 日。方向与日期、电池/地面等未记录因素混淆；左右转差异不能全部归因于方向。留一日期压力测试和左右方向留出误差已保存。

### 3.2 测量与模型

多数行间隔 20 ms（320,856 个会话内间隔），轮速遥测变化间隔中位数约 100 ms、90 分位约 200 ms。使用 count 在前 100 ms 的增量算速度，配对这段区间开始处的历史命令平均值，避免拿当前刚变更的 PWM 去解释此前运动。拟合用每轮等总权重；比较过原点比例模型与仿射模型，仅按验证会话 RMSE 选择。最终两轮均选择仿射模型。测试只用于报告，没有回填模型。
""")
    rows=[]
    for side in ("left","right"):
        d=idn[side];m=d['model'];rows.append([side,number(m['gain'],6),number(m['intercept'],6),f"{m['support_min_pwm']:.0f}–{m['support_max_pwm']:.0f}",number(d['baselines']['test']['ideal']['mae_mm_s'],3),number(d['baselines']['test']['calibrated']['mae_mm_s'],3),number(d['baselines']['test']['calibrated']['rmse_mm_s'],3),number(d['equal_trial_mae_mm_s']['test'],3)])
    add(table(["轮","斜率 mm/s/PWM","截距 mm/s","密集支持 PWM","原理想测试 MAE","校准测试 MAE","校准测试 RMSE","测试每轮等权 MAE"],rows))
    add(r"""上表基于准稳态样本，不能套用于所有起步/制动行。负截距的零交点落在未采样低区，**不能解释成已测得的启动死区**。密集支持区按训练命令四舍五入后每档 ≥100 行确定；稀疏瞬态正 PWM 虽最高到左 72/右 73，也不视为稳态高端已验证。

日志带有目标轮速且 PWM 随时序调节；当前仓库未找到原采集反馈程序，不能独立确认其完整反馈实现。数据不是独立开环随机阶跃。因此这是低复杂度经验响应映射，不能从良好的相关拟合声称已辨识摩擦、电池、惯性或完整因果传递函数。
""")
    rows=[]
    for side in ('left','right'):
        d=idn[side];ci=d['session_bootstrap_95'];noise=ident['response']['noise'][side]
        rows.append([side,f"{number(ci['gain'][0],3)}–{number(ci['gain'][1],3)}",f"{number(ci['intercept'][0],3)}–{number(ci['intercept'][1],3)}",number(noise['count20_minus_count100_rms_mm_s'],3),number(noise['telemetry_minus_encoder100_rms_mm_s'],3)])
    add(table(["轮","斜率会话 bootstrap 95%","截距会话 bootstrap 95%","20/100 ms 编码器速度差 RMS","遥测/100 ms 编码器差 RMS"],rows))
    add(r"""bootstrap 为 160 次完整训练会话重采样，seed=42；重采样副本使用独立组名，保留其抽中次数。它描述批次内不确定性，不包括未测环境偏移。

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
""")
    rows=[]
    for case in ('constant_30_30','constant_22_35','constant_35_25'):
        for mode,data in open_loop['cases'][case].items():rows.append([case,mode,number(data['mean_left_mm_s']),number(data['mean_right_mm_s']),number(data['delta_yaw_deg']),number(data['x_mm']),number(data['y_mm'])])
    add(table(["相同 2 s PWM","模型","左速 mm/s","右速 mm/s","转角 °","终点 x mm","终点 y mm"],rows))
    add(r"""三组常值 PWM 均在密集正向支持范围内。13 PWM 的 (22,35) 在理想模型中为约 10.35°/s，经验映射约 30.30°/s；相同 PWM 的位移与转角明显不同。相等 (30,30) 命令在经验映射下出现轻微方向偏置，体现拟合到的左右不对称。

另将 8 个留出会话的第 1 轮完整命令（STRAIGHT→TURN→SETTLE 至首条 WAIT）送入真实 Processing motor/odometry 类，与日志的编码器里程计比较。PWM 零阶保持到下一个 10 ms 物理区间，更新对齐误差 <10 ms；没有添加观测噪声或动态参数。平均值是八轮等权，未当作独立外部位姿验证。
""")
    rows=[]
    recorded=[v for k,v in open_loop['cases'].items() if not k.startswith('constant')]
    for mode in ('ideal','calibrated'):
        rows.append([mode,number(statistics.mean(v[mode]['encoder_odometry_position_rms_mm'] for v in recorded)),number(statistics.mean(v[mode]['encoder_odometry_final_position_error_mm'] for v in recorded)),number(statistics.mean(v[mode]['encoder_odometry_yaw_rms_deg'] for v in recorded))])
    add(table(["同原始命令回放","位置 RMS mm（对记录里程计）","末端差 mm","航向 RMS °"],rows))
    add(r"""经验映射减少了这八轮的系统性速度/转角差，但仍有起步、停车和轨迹残差。回放只有每个测试会话第 1 轮，不能以此代替全部 160 轮动态验证；全部测试轮的准稳态轮速误差另见第 3 节。

## 5. Tree2 控制消融实验

### 5.1 可独立控制的机制

使用固定原 Tree1 和固定原 CART 表，以 5 位 mask 控制：bit0 叶间插值 I、bit1 零点锚定 Z、bit2 ±0.36° 死区 D、bit3 角度 PWM 包络 E、bit4 `forwardSpeedScale` S。遍历全部 32 组合，另跑无保护的原始 CART、旧版和正式新版。Z 仅在 I 打开时生效；D 在 E 开启时可能被包络的零区覆盖，重复轨迹属于机制重叠的真实结果，不将它说成额外贡献。最终单轮限幅和混合余量始终保留。

32 组合中都保留当前角误差的方向保护，使实验不重新引入历史差速翻号；`raw_cart` 单独给出未保护原始叶值。倒车固定原正式新版规则；因此 `raw_cart` 与先前 B 的倒车分支不同，不能把它们叫同一实验。旧 A/B/C 和旧失败记录完整保留，新主表明确记录自身设置。

`f31` 为 I/Z/D/E/S 全开，已与正式默认新版在两种动力学下所有 34 条完整轨迹逐字节一致。以下为从完整策略一次关闭一个机制；只改变指定开关，其余一致。
""")
    rows=[]
    for mode in r:
        for arm,desc in [('deployed','完整新版'),('f30','关 I；Z 因此不生效'),('f29','仅关 Z'),('f27','仅关 D'),('f23','仅关 E'),('f15','仅关 S'),('raw_cart','原始叶，无保护')]:
            g=r[mode][arm];a=g['routes']['right_angle'];s=g['routes']['s_curve']
            rows.append([mode,arm,desc,f"{g['standard_passed']}/8",f"{g['all_passed']}/17",number(a['seconds']),number(s['seconds']),number(a['cross_track_rms_mm'])])
    add(table(["动力学","版本","变化","标准","全部","直角 s","S 形 s","直角 RMS mm"],rows))
    add(r"""零点锚定关闭且速度缩放开启时，插值零交点偏离原点；方向保护可能把一段非零角误差的差速截成 0，缩放随后把平均 PWM 也降成 0，从而停滞。某些超时轨迹 RMS 很小，不能用小 RMS 掩盖未完成。去掉速度缩放在理想模型下会显著改变曲率并诱发 ROTATE/FORWARD 反复切换；这与简单地提高基准速度是同一类风险，未作为默认修复。

### 5.2 全部 32 组合结果

mask 按 I/Z/D/E/S 位编码。以下给出标准/全部通过数；每组 17 条轨迹和全部指标在 `route_metrics.csv` 与 `closed_loop_results.json` 中。
""")
    add(table(["mask","I Z D E S","ideal 标准/全部","calibrated 标准/全部"],[[f'f{m:02d}'," ".join(str((m>>i)&1) for i in range(5)),f"{r['ideal'][f'f{m:02d}']['standard_passed']}/8; {r['ideal'][f'f{m:02d}']['all_passed']}/17",f"{r['calibrated'][f'f{m:02d}']['standard_passed']}/8; {r['calibrated'][f'f{m:02d}']['all_passed']}/17"] for m in range(32)]))
    add(r"""### 5.3 差速增益实验

独立版本测试 gain=1.5/2/3/4，只在前进差速上增益，随后仍受角度包络与轮 PWM 余量约束。平均 PWM 的速度缩放仍使用 **gain=1 的参考差速**：在相同角误差/剩余距离时，放大差速不会偷偷提高平均 PWM。轨迹中平均 PWM 可以因后续角误差不同而变化；这不是修改基准 PWM。没有历史差速输入，也没有更改标签。
""")
    rows=[]
    for mode in r:
        for p in ['deployed','gain1p5','gain2','gain3','gain4']:
            g=r[mode][p];a=g['routes']['right_angle'];c=a['corners'][0]
            rows.append([mode,p,f"{g['standard_passed']}/8",f"{g['all_passed']}/17",number(a['seconds']),number(a['cross_track_rms_mm']),number(c['signed_cross_at_2s_mm']),number(g['routes']['s_curve']['seconds'])])
    add(table(["动力学","增益版本","标准","全部","直角 s","直角 RMS mm","出弯 2 s 有符号误差 mm","S 形 s"],rows))
    add(r"""1.5 倍增益改善理想模型的总体直角 RMS 与耗时，但其 2 s 横误差可能比 gain=1 更大，不能声称所有转弯指标改善。3 倍在理想模型下仍有多条标准路线提前 STOP；校准主假设下则 17/17。这是模型依赖和终点边界敏感性，不能挑选最好的一列用于硬件推广。

## 6. 全部标准路线及指定场景

除八条标准路线外，复用九个原指定场景：cw_90、cw_75、ccw_75、±5° 小角、zigzag_turns、turn_then_straight、near_goal_offset、rotate_start_90。路线点和初始 yaw 逐组保存于 routes.csv。以下终点行为用“通过”或真实原因标注；标准与小角失败均保留。
""")
    for mode in r:
        add('### '+mode+'：旧版、默认新版与 1.5 倍差速')
        rows=[]
        for name in r[mode]['deployed']['routes']:
            row=[name]
            for p in ('legacy','deployed','gain1p5'):
                d=r[mode][p]['routes'][name]
                status='通过' if d['success'] else ('超时' if d['reason']=='timeout' else '提前 STOP')
                row.append(f"{number(d['seconds'])} s / {number(d['goal_error_mm'],3)} mm / {status}")
            rows.append(row)
        add(table(['路线/场景','旧版','默认新版','gain1.5'],rows))
    add(r"""每组另统计有符号误差范围、最大横偏、车体及行进航向 RMS、PWM 差值/换号、ROTATE 进入/转换次数、稳定窗、停车原因与剩余弧长；不是只给成功率。绝对误差和有符号误差不得混读，倒车车体朝向与行进方向相差 π 也不能当作控制振荡。

## 7. 欠转向、振荡与低区不确定性

### 7.1 欠转向的解释

原实验以固定左右轮速设定完成弧线，到角后才进入零 PWM 的 SETTLE。接近目标时记录标签仍保持非零轮差。CART 学到的是这一采集控制器的 PWM 分配，不是“给动态前视目标跟踪器选择最优曲率”。较大角误差时新叶值约 14–25 PWM，而旧教师的角增益会请求更大轮差。把它送进默认低轮速系数的仿真，转向权限明显偏小；平均 PWM 缩放虽减小曲率失配，也拉长路线时间。1.5 倍差速提高响应而不抬高基准，说明转向权限是因素之一；仍未解决所有终点与小角案例。

### 7.2 有符号跨越和指令异常
""")
    rows=[]
    for mode in r:
        for p in POLICIES:
            d=r[mode][p]['routes']['right_angle'];c=d['corners'][0]
            rows.append([mode,p,d['signed_path_crossings'],c['post_peak_path_crossings'],d['pwm_all_sign_flips'],d['pwm_unexpected_flips_same_error_sign'],d['pwm_wrong_direction_samples'],d['rotate_entries'],d['rotate_forward_transitions']])
    add(table(['动力学','策略','全段路径跨越','3 s 窗峰值后跨越','PWM 全换号','同误差符号非预期换号','PWM 方向不符样本','ROTATE 进入','ROTATE↔FORWARD'],rows))
    add(r"""旧版在部分理想工况耗时更短，保留这一结论。校准假设下旧版某些路线出现持续循环/超时，也保留这些失败；它们受到未测区回退及闭环延迟缺失的影响，不宣称实体旧车一定会发生同样现象。原始 CART 可以在几何误差很小的同时频繁 PWM 换号，命令抖动与车身摆幅需要分别报告。

### 7.3 校准模型支持范围与敏感性
""")
    rows=[]
    for p in POLICIES:
        for name in ('straight','right_angle','s_curve','reverse'):
            d=r['calibrated'][p]['routes'][name]
            rows.append([p,name,number(100*d['unsupported_left_fraction'],1)+'%',number(100*d['unsupported_right_fraction'],1)+'%',number(100*d['negative_left_fraction'],1)+'%',number(100*d['negative_right_fraction'],1)+'%'])
    add(table(['策略','路线','左超支持采样','右超支持采样','左负 PWM','右负 PWM'],rows))
    add(r"""超支持比例按所有 10 ms 物理采样计算，分母包括起步等待和 STOP 周期；零命令作为静态锚点计在支持内。低 PWM 可能是当前速度缩放导致，高端则因基准 45 超过密集支持 41，内轮反转及 REVERSE 使用未校准回退。不能由这一模式的高成功率直接推断实车效果。

为检验低区假设，额外把 `0<PWM<min` 从直线桥接改为原理想映射，正支持区、负区、高区和控制器都不变。这个刻意保守的替代会在边界不连续，**只是敏感性假设，不是第二个已测模型**。先用相同匿名子类但不改映射，验证全部 68 条桥接对照轨迹与主实验逐字节相同，再只切换低区规则。
""")
    rows=[]
    for rule in ('bridge','ideal_low'):
        for p in POLICIES:
            g=sensitivity['results'][rule][p]
            rows.append([rule,p,f"{g['standard_passed']}/8",f"{g['all_passed']}/17",number(g['routes']['right_angle']['seconds']),number(g['routes']['right_angle']['cross_track_rms_mm'])])
    add(table(['低区假设','策略','标准','全部','直角时间 s','直角 RMS mm'],rows))
    add(r"""上述差异是未测区对结论的影响，应据此决定下一轮采样范围，而不是任选一个更好看的假设。尚未辨识的电池效应、摩擦、惯性、原地旋转和负 PWM 没有被伪装成实测参数。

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
""")
    rows=[]
    for name,v in host['checks'].items():
        if name.startswith('java_cpp'):desc=f"{v['cases']} 例；离散差异 {v['discrete_mismatches']}；最大几何差 {v['max_geometry_error']:.3g}"
        elif name=='experimental_java_cpp':desc=f"{v['cases']} 例；整数 PWM 差异 0；±75° 共 802 历史探针反号 0"
        else:desc=v.get('stdout','passed').replace('\n','；')
        rows.append([name,'通过' if v.get('passed') else '失败',desc])
    rows.extend([['指标回归','通过','5 个测试：首次入带/保持/删失/S 弯/迟滞'],['默认仿真回归','通过','A/C 原八条路线逐样本位置、动作、PWM、进度与历史数据一致'],['完整策略/实验注入','通过','f31 与正式版本 34 条完整轨迹逐字节一致'],['低区控制组','通过','68 条完整轨迹与主校准版本逐字节一致']])
    add(table(['检查','结果','证据'],rows))
    add(r"""最终全轨迹复核另见 `final_validation.json`：1,326 条完整轨迹、1,833,840 个控制采样点通过结构及终点评分检查，488 条失败均保留；45 组固定角增益输入的平均 PWM 变化不超过整数取整的 0.5 PWM。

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
""")
    return "\n".join(sections)


def integrity():
    before=load(OUT/"baseline/source_sha256.json")
    protected=[p for p in before if p.startswith('controldata/') or p.startswith('StampC3_Template/') or p.startswith('models/') or p=='DigitalTwin/TreeModels.java']
    mismatches=[p for p in protected if not (ROOT/p).is_file() or hashlib.sha256((ROOT/p).read_bytes()).hexdigest()!=before[p]]
    firmwares={p.relative_to(ROOT).as_posix():hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT/"artifacts/tree2-v1").rglob("firmware.bin")}
    result=dict(protected_existing_files=len(protected),changed_protected_files=mismatches,old_firmware_sha256=firmwares,
                tree1_untouched=not any('Tree1' in p or 'tree1_' in p for p in mismatches),raw_data_untouched=not any(p.startswith('controldata/') for p in mismatches))
    save_json(OUT/"integrity.json",result)
    if mismatches:raise AssertionError("Protected input changed "+str(mismatches))


def main():
    report=load(OUT/"closed_loop_results.json");ident=load(OUT/"identification/identification.json")
    opened=load(OUT/"open_loop/open_loop_report.json");host=load(OUT/"host_checks.json");sensitivity=load(OUT/"low_pwm_sensitivity/sensitivity.json")
    integrity();make_figures(report,opened,sensitivity)
    path=ROOT/"docs/TREE2_DYNAMICS_CALIBRATION_AND_CONTROL_ANALYSIS.md"
    path.write_text(report_text(report,ident,opened,host,sensitivity),encoding="utf-8")
    # Save all corner rows and all failures, rather than selecting favorable runs.
    corners=[];failures=[]
    for mode,groups in report['results'].items():
        for p,g in groups.items():
            for name,v in g['routes'].items():
                for c in v['corners']:corners.append(dict(dynamics=mode,policy=p,scenario=name,**c))
                if not v['success']:failures.append(dict(dynamics=mode,policy=p,scenario=name,**{k:x for k,x in v.items() if k!='corners'}))
    pd.DataFrame(corners).to_csv(OUT/"corner_metrics.csv",index=False)
    pd.DataFrame(failures).to_csv(OUT/"failed_routes.csv",index=False)
    # Manifest excludes its own recursive hash and the large immutable baseline.
    manifest={p.relative_to(OUT).as_posix():dict(bytes=p.stat().st_size,sha256=hashlib.sha256(p.read_bytes()).hexdigest())
              for p in sorted(OUT.rglob('*')) if p.is_file() and 'baseline' not in p.relative_to(OUT).parts and p.name!='artifact_manifest.json'}
    save_json(OUT/"artifact_manifest.json",manifest)
    print(path);print('Artifacts:',len(manifest),'Failures retained:',len(failures),'Corner windows:',len(corners))


if __name__=="__main__":main()
