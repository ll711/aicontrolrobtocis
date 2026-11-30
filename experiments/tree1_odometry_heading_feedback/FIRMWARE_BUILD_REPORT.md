# 固件编译报告

## 结论：`pio run -e stampc3` 在本环境 **NOT VERIFIED**

| 检查 | 结果 |
|---|---|
| `which pio platformio`、`~/.platformio`、`import platformio` | 均不存在 |
| `pip download platformio` | 失败（本环境没有包下载网络） |
| 刷写 / 串口 / 实车 | 未执行（任务明确禁止） |

## 已完成的替代检查（不等于 ESP32 交叉编译）

1. **主机编译。** 固件中所有被修改的 C++ 文件都按嵌入式方式编译：`-std=c++17 -fno-exceptions -Wall -Wextra -Wpedantic`，零警告。包括：
   - `Tree1PathController.cpp/.h`、`Tree2MotorController.cpp/.h`
   - `Controller.cpp/.h`：通过 `controller_cycle_tests` 与 Arduino 桩一起编译，使用真实的 `Controller.cpp` 与 `OdometryModel.cpp`
2. **未引入新依赖。** 只用了 `<cstdint>` 与已在用的 `<cmath>` / `<algorithm>`。没有堆分配，没有异常，没有新的 Arduino API。
3. **`unsigned long` 位宽。** ESP32-C3 上是 32 位，主机上是 64 位。时间差采用无符号减法，两种位宽下都正确；单元测试用主机的 `ULONG_MAX` 验证了回绕。
4. **ESP32-C3 没有硬件浮点单元。** 原代码已大量使用 double。新增的每次决策开销为：2 次 `atan2`、1 次 `hypot`、最多 30 次循环迭代。桌面 x86 上整个 Tree1+Tree2 每次决策约 0.19 µs，开关监督器没有差别。**目标板上的耗时未测**，需要在实车复测时，用 DBG 时间戳确认 50 ms 周期没有超时。
5. **补丁可用性。** `patch/tree1-odometry-heading-feedback.patch` 可干净应用到 HEAD（已用 `git apply --check` 与实际应用验证）。

## 历史参考（队友记录，非本次）

`Path_Reproduction_方向修正/validation/firmware_build.json`：在 `127c76f` + 方向补丁上 PASS。环境为 PlatformIO Core 6.1.18、espressif32 6.8.1、Arduino-ESP32 2.0.17；Flash 808,658 / 1,310,720 字节，RAM 142,780 / 327,680 字节。

该记录还说明：已安装的 M5Stack Arduino-ESP32 3.3.9 因 RMT 接口不同，原版和修正版**都**无法编译。请使用仓库指定的 espressif32 6.8.1。

## 请在您的电脑上执行（只编译，不上传）

```
cd D:\Github\aicontrolrobtocis\RoboticsScienceAndSystems-main
pio run -e stampc3          # 默认 80/60 PWM
pio run -e stampc3_pwm45    # 推荐的首次实车配置：45/35/35
```

需要确认：

- 编译成功、无新警告；
- Flash 与 RAM 只比 808,658 / 142,780 字节略有增加（新增代码约 1–2 KB，静态 RAM 约增加 100 字节）——这只是预估，以实际编译输出为准。

如果编译失败，可以先关闭新功能分段排查。PowerShell：

```
$env:PLATFORMIO_BUILD_FLAGS="-DTREE1_HEADING_FEEDBACK=0"; pio run -e stampc3
```

也可以直接在 `platformio.ini` 中该环境的 `build_flags` 里加入该宏。
