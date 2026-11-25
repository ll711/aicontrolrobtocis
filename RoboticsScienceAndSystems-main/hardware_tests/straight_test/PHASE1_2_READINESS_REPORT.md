# 直线前进 / 倒车实车测试 — Phase 1–2 准备情况报告

2026-11-23。本报告只包含**静态检查、编译验证和桌面逻辑测试**。没有烧录任何固件，没有向小车发送任何串口或 I²C 指令，电机从未被启动。

| 证据等级 | 本报告是否包含 |
|---|---|
| 仿真预测 | 仅引用已有数据拟合出的速度预测，作为"目标/预测值"，不作为实车结论 |
| 编译验证 | ✅ ESP32-C3 目标固件编译成功；桌面状态机测试 99/99 通过 |
| 架空实测 | ❌ 未进行（等待批准） |
| 地面实测 | ❌ 未进行（等待架空测试通过 + 再次批准） |

---

## Phase 1 — 硬件与工程检查

### 1.1 工程与连接结构

```
PC ──USB(CH9102, COM3)── StampC3 (ESP32-C3, Arduino)
                            │  I²C 400 kHz, 地址 0x08
                            ▼
                         3pi+ 32U4 "robot middleware"（本仓库中无源码）
                            │
                         左右电机驱动 + 编码器
```

- StampC3 固件：`StampC3_Template/`（Tree1 + Tree2），PlatformIO `env:stampc3`，回滚 `env:stampc3_legacy`。
- 32U4 侧只有协议定义 `i2c_datatypes.h`。**32U4 中间件源码不在本仓库**，其内部行为（PWM 量程、看门狗、刹车/滑行）无法静态验证。
- 串口：`pio device list` 实测只有 **COM3**，`USB-Enhanced-SERIAL CH9102`，VID:PID 1A86:55D4。
  ⚠ 默认 `platformio.ini` 写的是 `upload_port = COM6`，与实际不符；本测试固件不使用该配置，上传时必须显式指定端口。

### 1.2 校准报告

**`TREE2_DYNAMICS_CALIBRATION_AND_CONTROL_ANALYSIS.md` 不存在。** 已检查：已连接的仓库目录、git 全部分支与历史、以及 `D:\Github` 下全部子目录（`dir /s`）。1,326 次闭环仿真 / 136 次敏感性试验的结果因此无法核对。
本报告改用仓库内实际存在的两组实测数据确定 PWM 范围：

| 数据 | 内容 | PWM 覆盖 | 方向覆盖 |
|---|---|---|---|
| `data/转速（正常）.csv` | 左右轮稳定转速 (counts/s)，9 档 | \|PWM\| 40–200 | **左轮只有 +PWM，右轮只有 −PWM**（原地旋转式采集） |
| `controldata/*.csv` | 720 次地面前进转弯试验（含 STRAIGHT 段），20 ms 采样 | 稳态 STRAIGHT 段 1–99 分位 PWM 28–35 | **只有前进**，无任何负 PWM 行 |

从数据得到的关键数值：

| 量 | 数值 | 来源 |
|---|---|---|
| 地面前进稳态，PWM 30 | 中位 84.2 mm/s（左 22,742 / 右 25,766 个样本） | controldata |
| 地面前进线性拟合 | 左 v = 2.911·PWM + 0.34，右 v = 3.077·PWM − 5.95 mm/s → PWM 30 时 87.7 / 86.3 | controldata, elapsed ≥ 600 ms |
| 起步首个编码器计数 | 前一固件起步时 PWM 23–25，约 60 ms 后出现首计数 | controldata，720 次 |
| 旋转校准线性拟合 | 左 cps = 13.955·PWM − 72.3，右 cps = 13.505·\|PWM\| − 59.2；外推零速点 ≈ 5 PWM | 转速 csv |
| PWM 30 外推（旋转校准） | ≈ 97 mm/s（**低于 40 属外推**） | 转速 csv |
| 里程换算 | 0.28058 mm/count（r = 16 mm 名义值，358.3 counts/rev，未校准） | OdometryModel.h |

**低 PWM 不确定区：** \|PWM\| < 28 没有稳态数据（23–25 只是起步瞬间）；旋转校准从 40 起，28–40 之间只有地面前进数据。
**倒车不确定区：** 地面倒车数据为零；左轮反转在任何 PWM 下都没有测过；右轮反转只在旋转校准中测过（≥ 40）。**倒车的所有预测都是外推。**

### 1.3 符号约定与协议（已静态核实）

| 项 | 约定 | 依据 |
|---|---|---|
| 电机指令 | I²C 0x08，寄存器 0x06，`int16 pwm[2]`，索引 0 = 左，1 = 右 | `Robot.cpp` / `i2c_datatypes.h` |
| PWM 正方向 | 正值请求轮子前进 | 集成报告；controldata 中 +PWM 时 x 增加 |
| 编码器 | 寄存器 0x03，`int32 count[2]`，0 = 左，1 = 右；正计数 = 前进 | `OdometryModel.h`；controldata：+30 PWM 时一次 238 mm 直行 ΔL = +851、ΔR = +848 |
| 航向 | 逆时针为正，Δθ = (右 − 左) / 轮距 | `OdometryModel.cpp` |
| 量程 | Tree 固件限幅 ±100；旋转校准用到 ±200，中间件上限未知 | — |

前进方向的符号有历史实车数据支持；**倒车方向的 PWM→编码器符号没有任何实测**，必须在架空测试中确认。

### 1.4 备份与不覆盖保证

- 新测试固件是**独立 PlatformIO 工程** `hardware_tests/straight_test/`，自己的 `platformio.ini` 和 `.pio/` 输出目录，**没有 `upload_port`**。
- 复用的 `Robot.cpp`、`RobotWifiAP.cpp` 通过 `#include "../../../StampC3_Template/..."` 编译，原文件未改动。
- 51 个受保护文件（`StampC3_Template/` 全部、默认 `platformio.ini`、`artifacts/` 下 Tree2 新版与回滚 `firmware.bin`、`.pio/build/stampc3*/firmware.bin`、`DigitalTwin/`）编译前后 SHA-256 **完全一致**，清单见 `BASELINE_SHA256_before.txt` / `BASELINE_SHA256_after_build.txt`。
  - Tree2 新版 `5898864a…f6ec834`，回滚 `33c7c8e7…66ad2`，与集成报告记录一致。
- ⚠ **StampC3 当前运行的是哪个固件未知**（可能不是仓库里的 Tree2 版本）。烧录前建议先用 esptool `read_flash` 读出完整 4 MB 备份（命令见下文），这一步需要你批准。
- 32U4 固件**完全不动**，测试固件只烧到 StampC3。

### 1.5 现有安全机制检查

| 机制 | 现有 Tree1/Tree2 固件 | 新测试固件 |
|---|---|---|
| STOP 指令 | 有 | 有，任何通道、任何状态都接受 |
| 通信超时 | 3,000 ms 心跳 | **400 ms**（宿主每 50 ms 发 PING） |
| 断线停车 | TCP 断开 → 停车 | TCP 断开或重连 → 停车；串口靠心跳 |
| PWM 限幅 | ±100 | **\|PWM\| 只接受 28–40**，否则拒绝并撤销 ARM |
| 最长运行时间 | 无（跟到路线结束） | **≤ 2,000 ms**，另有 1,100 counts（约 309 mm）行程上限 |
| 显式 ARM | 无（START 即运行） | **必须先 ARM，10 s 内同一通道下发；每次运行后自动解除** |
| 本地硬件急停 | 远程接管后按键不起作用 | **StampC3 按键（GPIO3）每 10 ms 直接读取 → ESTOP 锁存** |
| 方向/编码器检查 | 编码器读失败 → 停车 | 反向计数 ≥ 15 → 停；500 ms 无计数 → 停；超速 > 1,200 cps → 停；连续 2 次读失败 → 停；I²C 写失败 → 停 |

**不能静态证明的部分（必须实测）：**
1. 32U4 中间件在 StampC3 复位、死机或 I²C 断开时是否保持最后一个 PWM。**若保持，所有 StampC3 侧的停车机制都会失效。**
2. PWM = 0 是刹车还是滑行。

因此唯一可靠的紧急停车方式是**物理断电**：3pi+ 电源开关（或拔电池），加上手扶/提起车体。无线 STOP 和 StampC3 按键都只是辅助手段。

---

## Phase 2 — 最小实车测试固件

### 2.1 文件

```
hardware_tests/straight_test/
  platformio.ini                      独立工程，无 upload_port
  src/StraightTestCore.{h,cpp}        纯 C++17 安全状态机（可桌面测试）
  src/main.cpp                        ESP32 入口：串口/TCP 读行、10 ms 控制周期
  src/reuse_robot.cpp, reuse_wifi.cpp 原样编译 StampC3_Template 中的接口
  test/core_tests.cpp                 状态机单元测试（99 项）
  test/fake_robot_tcp.cpp             桌面假机器人，用于协议/记录脚本端到端测试
  host/straight_test_host.py          宿主记录脚本（check / air / ground）
  PHASE2_compile_only_NO_UPLOAD.bat   仅编译 + 枚举串口
```

### 2.2 协议（ASCII 行，串口 115200 或 WiFi `StraightTest` / 192.168.4.1:80）

| 指令 | 作用 |
|---|---|
| `ID` | 返回版本、限幅和遥测表头 |
| `STOP` | 立即零 PWM；清除 FAULT；ESTOP 需先松开按键 |
| `ARM` | 允许下一次运动，10 s 有效，绑定发出通道 |
| `FWD <pwm> <ms>` / `REV <pwm> <ms>` | 左右同为 ±pwm，pwm 28–40，ms 100–2000 |
| `PING` | 心跳 |
| `TELEM` | 立即发一行遥测 |
| `DISARM` | 取消 ARM |

状态：`DISARMED → ARMED → RUNNING → POST(零 PWM, 1.5 s 记录滑行) → DISARMED`，异常进入 `FAULT`（需 STOP 清除），按键进入 `ESTOP`。LED：蓝 = 未武装，黄 = 已武装，绿 = 运行，红 = 故障/急停。

遥测 `T,...`：运行中 50 Hz，其余 2 Hz。字段：时间、test_id、状态、方向、**指令 PWM**、**I²C 已确认 PWM**、写入成功、读取成功、左右编码器绝对值与本次增量、左右 counts/s（50 ms 窗口）、运行时间、故障原因。
事件 `E,...`：START、FIRST_COUNT（左/右起步延迟）、END、FAULT、ESTOP、STILL（停车响应时间和滑行计数）、DISARMED。

> "实际 PWM"只能记录为**StampC3 发出且 32U4 在 I²C 层确认收到的指令值**。32U4 内部的真实占空比无法读取。

### 2.3 验证结果

| 检查 | 结果 | 等级 |
|---|---|---|
| ESP32-C3 目标编译（espressif32 6.8.1，Arduino 3.20017.241212，riscv32 8.4.0，与 Tree 固件同一工具链） | **SUCCESS**，`-Wall` 零警告；RAM 39,844 B (12.2%)，Flash 769,068 B (58.7%) | 编译验证 |
| 测试固件 `firmware.bin` | 789,824 B，SHA-256 `c076b147db8ed7ec8bdf3d1219cdfab7103eafd240cf34d7cab45067f277acc9` | 编译验证 |
| 状态机单元测试（g++ 17，AddressSanitizer + UBSan） | **99/99 通过**：未 ARM 拒绝、限幅边界、ARM 过期、心跳超时、跨通道、STOP、未知指令、超长行、方向反、无计数、编码器失败、I²C 写失败、超速、行程上限、按键急停锁存、TCP 断开/重连、遥测内容 | 桌面逻辑 |
| 宿主脚本 + 假机器人端到端（TCP 回环） | air 序列正常完成；右轮编码器反号时 85 ms 内停车（15 counts ≈ 4 mm），倒车未被执行；静默宿主在 408 ms 停车 | 桌面逻辑（**不代表电机动力学**） |
| Tree1/Tree2 文件 | 51 个文件 SHA-256 前后一致 | 静态 |

**未验证：** 在真实 StampC3 上的运行、I²C 与 32U4 的交互、电机方向、按键急停的电气有效性、WiFi 时延下的心跳表现。

---

## 建议的 Phase 3 测试值（待批准）

| 项 | 建议 | 理由 |
|---|---|---|
| \|PWM\| | **30**（前进 +30/+30，倒车 −30/−30） | 地面前进数据最密集的档位（约 84 mm/s），高于起步阈值 23–25，留有余量 |
| 持续时间 | 0.5 s | 按你的要求 |
| 前进与倒车之间的 STOP | 1.5 s | 固件 POST 窗口，满足"≥ 1 s"；POST 结束前拒绝 ARM |
| 预测值（记录为目标） | 地面前进拟合 87.7 / 86.3 mm/s；旋转校准外推 97 mm/s。架空无负载时实测应高于地面值 | 两个模型都写进 CSV |

倒车 −30 在倒车方向上**没有任何数据支持**。如果你希望倒车落在已测幅值范围内（右轮反转 ≥ 40），可以选择倒车用 40。固件允许 28–40。

## 运行步骤（每一步都需要你批准；我不会自动执行）

**A. 备份 StampC3 当前固件**（不启动电机，会复位 StampC3；建议先架空车轮）
```powershell
cd D:\Github\aicontrolrobtocis\RoboticsScienceAndSystems-main
python "$env:USERPROFILE\.platformio\packages\tool-esptoolpy\esptool.py" --chip esp32c3 --port COM3 --baud 460800 read_flash 0 0x400000 hardware_tests\straight_test\stampc3_backup_before_straight_test.bin
```

**B. 烧录测试固件**（只写 StampC3）
```powershell
pio run -d hardware_tests\straight_test -t upload --upload-port COM3
```

**C. 静态检查（不动电机）**
```powershell
python hardware_tests\straight_test\host\straight_test_host.py check --serial COM3
```

**D. 架空测试**（脚本要求输入 `LIFTED`；前进不干净或编码器符号不对时不会执行倒车）
```powershell
python hardware_tests\straight_test\host\straight_test_host.py air --serial COM3 --pwm 30
```

**恢复原固件：** 写回步骤 A 的备份（`esptool.py --chip esp32c3 --port COM3 write_flash 0 <备份.bin>`），或 `pio run -e stampc3 -t upload --upload-port COM3` 烧回 Tree2。

## 需要你确认的事项

1. 是否批准 A（读备份）→ B（烧录）→ C（静态检查）。
2. 现场急停方式：手放在 3pi+ 电源开关上并确认能一次关断；车体用支架架空，两轮离开所有表面。
3. 测试值：前进/倒车 \|PWM\| 30（推荐），或倒车改用 40。
4. 校准报告如果在别处（其他电脑、网盘、聊天记录），请提供，我会用它重新核对 PWM 范围。
