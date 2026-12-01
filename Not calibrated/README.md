# Not calibrated — Uncalibrated vs Calibrated Digital Twin

独立的对照实验目录：从 Git 历史中恢复"实车里程计校准之前"的 Digital Twin，把它放进当前仿真环境，并与当前的校准孪生体及 2026-11-26 实车数据比较。目录之外的项目文件都没有被修改。

* **未校准孪生体**：车体和固件估计器都用课程默认几何，轮半径 16.00 mm、轮距 90.00 mm（校准前最后版本 `0a54d0eb3`）
* **校准孪生体**：16.85 mm、86.888 mm（首次校准 `8bbd9cc02`，至今未变）
* 除这 4 个几何参数外，控制器、物理仿真、路线、时间步长、初始条件、终止条件、随机种子完全相同

* 两个孪生体都有**理想环境**和**物理环境**两个版本。物理环境包括：实测电机速度、死区、50 ms 执行延迟、左右不对称、倒车速度 0.9 倍、编码器计数里程计。

报告：`reports/Uncalibrated_Digital_Twin_Reconstruction_Report.md`（物理环境见 §10）

## 在 Processing 里看

用 Processing 4 打开 `simulation/gui/DigitalTwin/DigitalTwin.pde`。这是原 Simulation 的副本，原项目里的文件没有改动。仿真停止时按键切换：

| 键 | 孪生体 | 环境 |
|---|---|---|
| 1 | 未校准 (16 / 90) | 理想 |
| 2 | 未校准 (16 / 90) | 物理 |
| 3 | 校准 (16.85 / 86.888) | 理想 |
| 4 | 校准 (16.85 / 86.888) | 物理（默认） |

切换后小车回到原点，请重新点 "Load into sim"。状态栏会显示当前的孪生体和环境。也可以在启动前用环境变量设置：`DIGITALTWIN_TWIN=uncalibrated|calibrated`、`DIGITALTWIN_ENV=ideal|physical`、`DIGITALTWIN_PHYS_PROFILE=data|s1130`。界面里的物理环境与批量实验逐决策一致（`scripts/check_gui_equivalence.py`，42/42）。

## 复现

```bash
python scripts/build_and_run.py build
python scripts/build_and_run.py closed
python scripts/build_and_run.py replay
python scripts/check_gui_equivalence.py check
python scripts/metrics.py
cd scripts && python figures.py
```

需要 JDK 11+ 与 Python 3（pandas、numpy、matplotlib）。运行时只读取本目录内的文件。

## 目录

| 目录 | 内容 |
|---|---|
| `historical_source/` | 校准前 / 首次校准 / 电机映射三个提交中相关文件的原样导出 |
| `git_history/` | 提交、分支、文件历史、校准差异、审计命令 |
| `simulation/` | 当前仿真源码副本（`src/`）、兼容层 `src/extras/TwinReplay.java`、带物理环境的界面副本（`gui/`）、编译结果、源码哈希 |
| `configurations/` | `uncalibrated.json`、`calibrated.json`、`shared.json` |
| `odometry_data/` | 手推里程计试验（外部参照）、2026-11-26 七组实车日志、路线顶点 |
| `scripts/` | 构建运行、指标、图、轨迹比较 |
| `results/raw` | 闭环每决策轨迹（2 个孪生体 × 4 个条件 × 7 个场景）、开环回放 |
| `results/metrics` | 每次运行的指标（失败运行全部保留）、手推验证、确定性检查 |
| `results/comparison` | 实车 / 未校准 / 校准三方比较 |
| `figures/` | F1 轨迹，F2 回放误差曲线，F3 指标对比，F4 路径指标 |
| `reports/` | 最终报告 |
