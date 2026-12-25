# M2 + E2 单电机串口闭环与上位机

**当前默认是 M2 + E2 串口角度闭环**，`APP_MODE=APP_MODE_SERVO`。编码器按用户确认的旧版底板接线，E2 的 MISO 为 GPIO17，CS 为 GPIO9。上位机发送编号 02 的目标角度。

单电机闭环沿用先前的位置 P、速度 PI 控制、减速比 107:1、30% 输出上限和 60°/s 输出轴速度上限。上电等待有效反馈并建立相对零点，不自动运动。`davincfoc_testspi` 独立测试工程没有改动。

## 接线（新底板）

| 信号 | GPIO / 连接 |
| --- | --- |
| M2 白线 DIR | GPIO11 |
| M2 蓝线 PWM | GPIO12，20kHz，低电平运行 |
| M2 绿线 BRK | GPIO13，高运行，低制动 |
| M2 红线 / 黑线 | 电机额定电源 / GND；按电机铭牌确认供电 |
| M2 黄线 FG | 不接 |
| E2 第1脚 V / 第2脚 G | 3.3V / GND |
| E2 第3脚 C | GPIO9 |
| E2 第4脚 S | GPIO15，SCK |
| E2 第5脚 M | GPIO17，旧版共用 MISO |
| E2 第6脚 MO | GPIO16，MOSI |
| J1 板 TX | GPIO40 → USB-TTL RXD |
| J1 板 RX | GPIO39 ← USB-TTL TXD |
| J1 GND | 接 USB-TTL GND，使用 3.3V 逻辑 |

本次单电机调试只插 E2 编码器。此前实测多个模块在旧版共用 MISO 上会互相加载，额外模块需要断开后再验证本模式。程序把 CS=4/9/1/38 初始置高，读取时仅选中 E2。M1/M3/M4 的 PWM、BRK 初始化为停止状态。

## 烧录与连接

1. 在本目录执行 PlatformIO 的 Upload，默认环境为 `esp32s3_usb`，上传串口继续自动识别。也可运行 `pio run -e esp32s3_usb -t upload`。
2. 烧录使用板载上传接口；**角度命令和反馈使用 J1 外接 USB-TTL 的串口**，不要把这两个 COM 口混淆。程序不通过原生 USB CDC 接收运动命令。
3. 先关闭串口助手、PlatformIO Monitor 等占用 USB-TTL 的程序，再启动上位机。同一串口只能由一个程序打开。
4. 初次启动时静止等待约 1 秒有效反馈；日志出现 `[SINGLE-MOTOR MANUAL V3] M2+E2`，随后 `[SERVO] ... DONE axis=02` 表示进入等待命令状态。若只有 SPI 或 PWM 测试日志，需要烧录当前工程。

若上位机显示“当前为 SPI 测试固件”且运动按钮灰色：串口已接通，但板上运行的还是测试程序。关闭上位机，在本工程目录 `D:\code_data\ESP_32\davinc_foc\davinc_foc` 执行 Upload，不能在同级 `davincfoc_testspi` 目录执行。上传成功后重开上位机，收到 `[SERVO]` 反馈会自动启用控制按钮。

## 打开 Python 上位机

双击 `host_gui/start_gui.bat`。需要 Windows Python 3（含 tkinter）；启动脚本在缺少 pyserial 时自动安装依赖。首次安装需联网。也可以手动运行：

```powershell
cd host_gui
python -m pip install -r requirements.txt
python motor_gui.py
```

选择 J1 外接 USB-TTL 对应 COM 口并连接，波特率固定 115200。界面收到 `[SERVO]` 实时反馈后开放控制。连接本身不会发送目标，软件也不会自动连接设备。

- 拖动滑条：范围 0–360°，勾选“拖动实时发送”时最多每秒发送 10 次；中间目标会被合并，只保留最新目标。
- 不勾选实时发送时：拖动只改变请求值，点击“发送目标”才运动。
- 输入框可输入小数，按回车发送；“到 0°/90°/180°/270°/360°”按钮会直接发送对应目标。
- “实际输出轴角度”来自固件 `pos`，“固件已接受的目标”来自 `target`；黄色指针是上位机请求值，蓝色是反馈值。两者不同且 `rx=blocked_reference_check` 表示新指令被故障状态拒绝，不能把请求值直接冒充固件已接受的目标。
- “停止运动”发送 `STOP`，清空未发送目标、取消实时拖动；固件制动并保留零点，重新发送目标可继续。
- FAULT 会暂停实时发送，并仅取消上位机尚未发送的目标，不额外补发 STOP。固件自身负责故障制动，`target` 保留故障时已接受的目标，`reason` 保留最初的故障原因，后续重试不能覆盖它。
- `canRetry=1` 时可手动点击“重试目标”，按原恢复规则尝试；`canRetry=0` 时需要先检查故障原因，再按板上 RST 重新建立本次零点。仅断开重连上位机不会复位固件，也不会清除故障。恢复条件与原闭环一致，没有关闭保护。
- 反馈超过 1.5 秒未更新时，上位机取消实时发送并尝试发送 STOP。断开或关闭窗口时也尝试发送 STOP；串口断线时不能保证停机指令送达，关闭软件不等于切断电机电源。

## 角度含义

目标是**输出轴相对本次上电建立零点的角度**，不是编码器单圈原始角度。编码器装在电机轴，固件连续累计电机转数后除以 107 得到输出轴角度。

0→360 表示正向转完整一圈，360→0 表示反向回到本次零点，不按最短圆周路径回绕。达到目标后制动停止；不会自动往返，也不执行持续位置保持补偿。换向沿用原程序的停稳等待，所以快速来回拖动时会出现换向等待。

重启后重新建立零点，单圈编码器本身不能恢复此前断电时的累计圈数。现有精度容差约 1°，上位机小数输入不代表机械精度也达到小数位。

## 串口协议（AA02 地址）

发送 **ASCII 文本**，末尾带 CR/LF；上位机自动处理，无需手动转 HEX。

| 目标 | ASCII 指令 |
| --- | --- |
| 输出轴到 0° | `AA020\r\n` |
| 输出轴到 90° | `AA0290\r\n` |
| 输出轴到 180.5° | `AA02180.5\r\n` |
| 输出轴到 360° | `AA02360\r\n` |
| 制动停止、保留零点 | `STOP\r\n` |

当前启用编号 02，01/03/04 返回 `axis_not_enabled`。小于 0 或大于 360 的目标返回 `target_out_of_range`。

修订固件启动时有 `[FAULT-TARGET-FIX]` 标记，日志增加 `requested`（最后收到的目标请求）和 `canRetry`（当前故障是否允许按原规则手动重试）。例如 `requested=90 target=180 rx=blocked_reference_check` 表示收到了 90° 请求，但因故障拒绝，仍保留此前 180° 目标。`STOP` 在正常运动中把目标设为当前位置；在 FAULT 中只保持制动，不修改原目标或故障原因。

若看到 `out=30% BRAKE=1` 但 `pos/vel` 持续不变，说明控制器已计算出输出，尚不能证明电机端确实收到 PWM。需核对电机插座的实际供电、BRK 高电平和蓝线 PWM；本次故障显示修复不会直接解决外部驱动或接线问题，也不会让堵转状态自动反复重启。

## 修改位置与调试

- `include/FourSpiTest.h`：`FOUR_SPI_TEST_ENABLED=0`，恢复闭环入口。
- `include/MotorConfig.h`、`EncoderConfig.h`、`DebugConfig.h`：M2/E2/J1 引脚，E2 使用旧版共用 MISO=17。
- `include/ControlConfig.h`：既有控制参数与 0–360° 指令范围。
- `src/ServoTask.cpp`：接收 AA02 / STOP，串口任务与控制任务隔离。
- `src/PositionServo.cpp`：原闭环主体；新增保留零点的 STOP，以及每个新目标单独计时。
- `host_gui/`：Python GUI、串口线程、协议与无硬件测试。

修改前的固件已备份到 `single_servo_restore_backup_20261210_211151/`。本次仅编译和软件测试，不自动烧录、不发送实机运动指令。

上位机测试：`python -m unittest -v test_host.py test_gui.py`（在 `host_gui` 目录运行，界面测试需要可用的 tkinter）。串口处理参考 [pySerial 官方 API](https://pyserial.readthedocs.io/en/latest/pyserial_api.html) 与 [端口枚举说明](https://pyserial.readthedocs.io/en/latest/tools.html)。
