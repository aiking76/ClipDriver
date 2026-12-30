# ClipDriver — davinc_foc 四轴闭环固件与上位机

ESP32-S3 四轴无刷关节位置闭环（SPI 磁编码器 + 电机驱动器）及 Python/Tkinter 桌面上位机。当前主线版本 **V0.2 键盘控制四轴联动**。

> 协作约定：**任何人（包括 AI）改代码前先读本文件与 [CHANGELOG.md](CHANGELOG.md)；改完必须更新 CHANGELOG 并提交。**

## 快速开始

| 用途 | 命令 / 连接 |
| --- | --- |
| 编译 | `pio run -e esp32s3_usb` |
| 烧录 | `pio run -e esp32s3_usb -t upload --upload-port COM7`（ESP32-S3 原生 USB，VID 303A） |
| 无线上位机 | `py -3 host_gui/motor_gui.py --port BLE` 或双击 `host_gui/start_gui.bat` 选 BLE 后连接 |
| 测试 | `cd host_gui && python -m unittest test_jaw` |

## BLE 台架使用

本机已配置。保持控制板独立供电，打开 Windows 蓝牙，关闭其他占用 ClipDriver 的程序。无需切换 WLAN 或手工配对。连接后检查实时反馈 4/4 和各轴状态。掉线后手动点连接，重新确认状态，不自动恢复动作。只有静止台架通信经过验证，保留硬件停机手段。

新工作区先执行 `py -3 -m pip install -r host_gui/requirements.txt`。首次为新板配置时用 `py -3 host_gui/setup_ble.py` 创建本机私钥文件 `.codex-local/clip_key.h`（拒绝覆盖），再 `pio run -e esp32s3_usb -t clean` 并编译烧录。确认电机动力隔离、当前芯片和原生 USB 端口后再复位烧录，表中 COM7 仅为示例。保护本地共享密钥和含密钥的固件，不要上传。换机须安全迁移同一密钥，或更换密钥并重新烧录。无此文件的干净构建沿用旧 UART 模式，此时可用 `--port COM12` 等实际 J1 端口。BLE 构建的 J1 只输出 115200 日志。

- `src/Radio.cpp` 和 `host_gui/ble_link.py` 通过 GATT 写入命令、通知返回原有四轴文本，要求 MTU ≥ 80。双端各生成 16 字节随机数，以 HMAC-SHA256 派生会话密钥。AES-256-GCM 认证加密，方向和递增序号区分包，命令携带最近板端时间戳，超过 400 ms 拒绝。只允许一个连接，未认证连接约 10 s 后释放。无法防止射频干扰、连接占用或物理读取固件。
- 心跳约 100 ms。板端断连或 500 ms 未收到有效包会清队列并停止四轴。上位机心跳超过 400 ms 或任一轴遥测超过 500 ms 会断开。写入成功只代表传输，动作结果看反馈。
- 关闭上位机后运行 `py -3 host_gui/bench_ble.py 90` 测心跳和遥测，追加 `--axes 1 3` 只统计 M1/M3，或用 `--pause` 测停发心跳后断连。测试只发送回声请求，要求四轴初始 cmd=0、输出为零。通知序号缺口、各轴帧间隔和编码器 badT 分开统计。

## 目录结构

```
davinc_foc/
├─ platformio.ini          构建环境 esp32s3_usb（默认）/ esp32s3box
├─ README.md               本文件：说明、结构、接口、协作规范
├─ CHANGELOG.md            改动记录（多人和多 AI 同步用）
├─ include/                固件头文件与配置
├─ src/                    ESP32 固件源码
├─ host_gui/               Python 上位机与测试
├─ test/                   历史测试目录
├─ *_backup_*/             历史备份目录（不参与构建）
├─ 90度闭环测试.md / 编码器测量与闭环步骤.md / 接线与调试说明.md / 正反转角度核对.md
└─ README_PWM_TEST.md / README_SINGLE_SERVO.md   早期专项说明
```

### include/ 与 src/

| 文件 | 职责与主要函数 / 声明 |
| --- | --- |
| `include/AxisPins.h` | `axes[]` 四轴引脚表（DIR/PWM/BRAKE/CS/MISO），`axisCount` |
| `include/EncoderConfig.h` | 编码器参数、零点、方向、减速比 |
| `include/AbsEncoder.h` `src/AbsEncoder.cpp` | SPI 磁编码器驱动：`begin()` `attach()` `read()` `readReg()` `xferRaw()` `angleDeg()` `jointDeg()` `contDeg()` `magnetOk()` `badTotal()` 等 |
| `include/BldcMotor.h` `src/BldcMotor.cpp` | 无刷驱动器 PWM/方向/刹车：`begin()` `run()` `applySpeedDirect()` `applyServoDuty()` `stop()` `setDirection()` `emergencyStop()` `rpm()` |
| `include/PositionServo.h` `src/PositionServo.cpp` | 单轴位置环（P + 速度 PI + 斜坡/加速度限制）：`begin()` `setTargetDeg()` `update(waitPartner,pathScale,speedScale)` `restorePosition()` `stopMotion()` `clearFault()` `canClearFault()` `disable()` 及状态枚举 `WAIT_FEEDBACK/TRACK/WAIT_DIRECTION/SETTLING/DONE/FAULT/SERVO_DISABLED` |
| `include/ControlConfig.h` | 全部闭环参数与限位：KP/VEL/ACCEL/OUT_MAX/DUTY_SLEW、换向等待 `SERVO_REVERSE_DELAY_MS`、到位/稳定阈值、`SERVO_TARGET_MIN/MAX_DEG`、`servoLimitDeg[]`、`SERVO_AXIS_MASK` |
| `include/ServoTask.h` `src/ServoTask.cpp` | 四轴任务与串口协议：`ServoTask_Start()`；内部 `parseCommand()` `dispatch()` `servoRxTask()` `handleCommand()` `extendJog()` `endJog()` `beginJaw()` `checkJaw()` `stopJaw()` `referenceCommand()` `verifyBoot()` `storeRest()` `allowMotion()` `quiet()` `servoControlTask()` `servoLogTask()` |
| `include/DebugConfig.h` | 调试串口：UART1 GPIO40/39 115200（`DbgSerial`） |
| `src/main.cpp` | 入口：`setup()` `loop()`，`APP_MODE=APP_MODE_SERVO`（四轴闭环）；另有 0–7 历史测试模式开关 |
| `include/MotorConfig.h` `src/MotorTask.cpp` | 旧单轴开环模式参数与任务（当前闭环路径不使用） |
| `AxisSpinTest.*` `EncoderTest.*` `FourSpiTest.*` `MotorEncSweep.*` `PwmOnlyTest.*` `RawSpiLog.*` `Shadow90Task.*` `SimpleServo.*` | 历史诊断/测试模式，默认 `APP_MODE_SERVO` 下不参与运行 |

### host_gui/

| 文件 | 职责与主要函数 / 类 |
| --- | --- |
| `motor_gui.py` | 入口与旧版单轴界面：`main()`、`MotorApp`（连接、滑块、发送、日志） |
| `dashboard.py` | 四轴主界面：`motion_key()`、`AxisPanel`（`send() stop() receive() draw()`）、`JawBar`（`select() send() stop()` 夹爪联动）、`Dashboard`（`key_press() key_release() repeat_key() end_key() change_speed() show_speed() stop_all() refresh() poll()`） |
| `protocol.py` | 协议编解码：`encode_target()` `parse_feedback()` `parse_pwm_feedback()` `encode_jaw()` `jog_target()`；`LIMITS`、`KEYS` |
| `serial_link.py` | 后台串口线程 `SerialLink`：`target()` `cancel_target()` `set_speed()` `stop_motor()` `close_link()` `run()`；目标帧节流 30ms |
| `test_jaw.py` | 四轴/限位/键盘/调速/遥测测试（14 项） |
| `test_host.py` `test_gui.py` | 旧单轴协议与界面测试 |
| `start_gui.bat` | 双击启动上位机 |

## 串口协议（115200，`\r\n` 结尾）

| 方向 | 帧 | 说明 |
| --- | --- | --- |
| 上位机 → 固件 | `AA<两位轴号><角度>` | 例 `AA01150.00`；绝对目标，须在限位内 |
| 上位机 → 固件 | `HOLD <key>` | 长按推进，key ∈ `1 2 w s a d q e` |
| 上位机 → 固件 | `SPEED <25..250>` | 调速倍率，不触发运动、不刷新 HOLD 超时 |
| 上位机 → 固件 | `JAW <角度...>` | 夹爪双轴联动目标 |
| 上位机 → 固件 | `STOP` / `STOP<两位轴号>` | 全停 / 单轴停 |
| 上位机 → 固件 | `HOME` / `MARKZERO` | 参考点操作 |
| 固件 → 上位机 | `[SERVO] ...` | 遥测：状态、`axis=`、`pos=`、`target=`、`ref=`、`speed=`、`jog=`、`home=`、`jaw=` |

## 键盘与界面

| 按键 | 轴 | 方向 |
| --- | --- | --- |
| `1` / `2` | M1 主轴 | 正 / 反 |
| `W` / `S` | M2 | 正 / 反 |
| `A` / `D` | M3/M4 夹爪联动 | 偏航开合 |
| `Q` / `E` | M3/M4 夹爪联动 | 开合 |
| `Esc` | 全部 | 停止 |

- 点按步长 **5°**，夹爪两轴按剩余行程联动缩短，不允许单边越界。
- 长按：按下先发点按目标，**30ms** 后每 **30ms** 发一次 `HOLD`；串口目标帧节流 **30ms**；固件每拍推进 `8° × 速度%`，lead 上限 30°。
- 调速滑块 **25%–250%**（默认 100%），显示上限 `百分比 × 0.9 °/s`，同时缩放长按步进。
- 限位：M1 **-150°~150°**，M2 -60°~60°，M3/M4 -80°~80°。固件 `ControlConfig.h` 与 `protocol.py` 的 `LIMITS` 必须同步。

## 当前运动参数与启动行为

- `SERVO_KP_POS=4.0`、`SERVO_VEL_MAX_DPS=90°/s`（× 速度倍率）、`SERVO_ACCEL_DPS2=400°/s²`
- `SERVO_DUTY_SLEW_PCT_S=400%/s`、输出/积分上限 45%
- `SERVO_POS_TOL_DEG=0.5°`、`SERVO_SETTLE_MS=150ms`
- 换向：固定等待 50ms + 实测 `|vel|≤1.5°/s` 持续 20ms
- 上电不做角度核对、不等四轴同时就绪：每轴进入 DONE 后直接恢复 NVS 保存位置；仅 NVS 版本不符标 `lost`
- 夹爪双轴保留联动保护；M2（E2）故障不阻塞 M1/M3/M4 独立控制
- “全部回零”结束条件：M3/M4 联动回零完成，且 M1/M2 到位或处于无法驱动状态（FAULT/WAIT_FEEDBACK/SERVO_DISABLED），最长 15s 超时解除；回零结束后自动恢复之前开启的键盘控制
- 已知硬件现象：M2 编码器可能处于 `WAIT_FEEDBACK`（坏帧持续增加），属于编码器/接线问题，待查

## 协作与改动规则

1. **开始前**：`git pull` 并读 `README.md`、`CHANGELOG.md`，确认当前提交与未提交改动。
2. **改代码**：小步修改；固件与上位机的限位、步长、调速范围必须同时改并同步 `test_jaw.py`。
3. **验证**：固件 `pio run -e esp32s3_usb` 编译；上位机 `python -m unittest test_jaw` 必须通过；需要实机时再烧录 COM7 并重启上位机。
4. **记录**：在 `CHANGELOG.md` 顶部新增一条，包含日期、提交/分支、改动文件、改了什么、验证结果、未提交/待确认事项。
5. **提交推送**：提交信息写清版本+要点；推送需代理 `git -c http.proxy=http://127.0.0.1:7897 push`。
6. **不要提交**：`.pio/`、`*_backup_*/`、日志与临时文件（已在 `.gitignore` 排除的不要强行加回）。
