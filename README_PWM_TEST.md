# M2 上电持续 PWM 正转（可选测试模式）

启用方式为将 `src/main.cpp` 的 `APP_MODE` 改为 `APP_MODE_PWM_TEST` 并重新烧录。当前默认使用串口角度闭环，详见 `README_SINGLE_SERVO.md`。

启用本测试模式后，板子上电或按 RST，初始化完成便自动启动 M2，以固定 25% 运行低电平占空比持续正转。GPIO12 输出 20kHz PWM，GPIO11 固定 CW，GPIO13 运行时高、停止时低。运行持续到收到 STOP/S 或断电。

本模式使用纯 PWM 输出，SPI 编码器和位置闭环处于停用状态。25% 指运行低电平占空比。停止指令会保持停止，RUN/P 可重新启动，重新上电也会自动启动。

## 操作

1. 在 `D:\code_data\ESP_32\davinc_foc\davinc_foc` 工程执行 Upload。
2. 关闭并重新打开 `host_gui/start_gui.bat`，连接原 J1 USB-TTL 的 COM 口，115200。
3. 板子启动后自动输出 PWM。上位机收到 `[PWM-TEST]` 后显示“持续运行”，可点击“停止运动”，停止后可点击 **PWM持续运行 25%** 重新启动。

上位机关闭或断开时会发送 STOP。脱离电脑运行时，板子仍会在上电后自动启动。

也可在串口助手发送带 CR/LF 的 ASCII 指令。

| 操作 | ASCII | HEX发送（含回车换行） |
| --- | --- | --- |
| 25% PWM 持续运行 | `RUN\r\n` | `52 55 4E 0D 0A` |
| 同样的运行指令 | `P\r\n` | `50 0D 0A` |
| 停止 | `STOP\r\n` | `53 54 4F 50 0D 0A` |

上位机和串口助手不能同时占用同一个 COM 口。上位机会自动发送正确的换行。

## 接线与日志

- 电机接 M2 插座。红线接额定电源，黑线 GND 与 ESP32 共地；白 DIR=GPIO11，蓝 PWM=GPIO12，绿 BRK=GPIO13；黄 FG 不接。
- J1 板 TX=GPIO40 接 USB-TTL RXD，板 RX=GPIO39 接 USB-TTL TXD，GND 共地。
- `state=IDLE` 表示停止，`RUNNING` 表示持续运行，`ready=0` 表示 PWM 初始化失败。
- 正常运行应看到 `motor=2 dutyLow=25.0 durationMs=0 continuous=1 pwmHz=20000 pwmRaw=767 PWM=12 DIR_PIN=11 DIR=0 BRK_PIN=13 BRAKE=1`（10位PWM，Arduino-ESP32 2.x）。`durationMs=0` 表示持续运行，首次自动启动为 `rx=boot_auto_run`。
- 停止时 `BRAKE=0`，PWM 为停止高电平。该版本核心会把全高占空比读回为1024，这是正常的。

`pwmHz/pwmRaw` 来自 PWM 外设读回。电机端的实际供电、BRK 和 PWM 信号仍需实测确认。

## 改参数或恢复闭环

- 本模式的电机编号、三个控制引脚和运行占空比位于 `include/PwmOnlyTest.h`，当前为 M2、PWM12/DIR11/BRK13、25%。
- 恢复保留的单电机闭环：`src/main.cpp` 中将 `APP_MODE_PWM_TEST` 改为 `APP_MODE_SERVO`，再编译烧录。不要改 `APP_MODE_PWM_TEST` 的数值定义，只改 `APP_MODE` 那一行。
- 本次测试直接使用 LEDC 和三个控制 GPIO，未调用旧电机驱动封装，以便把问题缩小到 PWM/制动/电机连接。
