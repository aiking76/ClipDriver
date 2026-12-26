# ClipDriver — davinc_foc 四轴闭环固件与上位机

ESP32-S3 四轴无刷关节闭环（SPI 磁编码器 + 24V 电机驱动器）及 Python/Tkinter 桌面上位机。

- 固件：`include/`、`src/`，PlatformIO 工程，默认环境 `esp32s3_usb`
- 上位机：`host_gui/`（`motor_gui.py` 入口，`dashboard.py` 主界面）
- 主线版本：**V0.2 键盘控制四轴联动**

## 硬件与串口

| 用途 | 连接 |
| --- | --- |
| 烧录 / 重启 | ESP32-S3 原生 USB（常见为 COM7，VID 303A），环境 `esp32s3_usb` |
| 上位机角度命令与遥测 | J1 调试 UART1（GPIO40/39，115200），常见为 CH340 COM12 |

两个口不要混用：上位机连 J1，烧录连原生 USB。

## 编译与烧录

```powershell
pio run -e esp32s3_usb                       # 编译
pio run -e esp32s3_usb -t upload --upload-port COM7
```

## 启动上位机

```powershell
cd host_gui
python motor_gui.py --port COM12
```

依赖 `pyserial` 与 `tkinter`；若默认 Python 缺 `pyserial`，可使用 `C:\ProgramData\miniconda3\python.exe` 并清空环境变量 `PYTHONNOUSERSITE`。修改 Python 代码后需重启上位机才能生效。

## 键盘控制（V0.2）

| 按键 | 轴 | 方向 |
| --- | --- | --- |
| `1` / `2` | M1 主轴 | 正 / 反 |
| `W` / `S` | M2 | 正 / 反 |
| `A` / `D` | M3/M4 夹爪联动 | 开合（偏航）/ 另一组联动 |
| `Q` / `E` | M3/M4 夹爪联动 | 开合 / 反向 |
| `Esc` | 全部 | 停止 |

- **点按**：单次目标步长 **5°**（夹爪两轴按剩余行程联动缩短，不允许单边越界）。
- **长按**：按住后先发一次点按目标，**30ms** 后开始每 **30ms** 发送一次 `HOLD <key>`；串口目标帧节流 **30ms**。固件每拍最多推进 `8° × 速度百分比`，目标超前（lead）上限 30°。
- 长按期间若目标已到位，再次 `HOLD` 会重新进入 TRACK，不会中断。

## 调速滑块

- 上位机滑块与 `SPEED` 命令范围：**25% – 250%**，默认 100%。
- 标签显示“上限 = 百分比 × 0.9 °/s”（100% 时 90°/s，250% 时 225°/s）。
- 滑块改变的是速度倍率（`speedPct`），会等比缩放固件中的限速，并影响长按步进 `8° × speedPct/100`。
- 速度命令本身不会触发运动，也不会刷新 `HOLD` 超时。

## 软限位

| 轴 | 范围 |
| --- | --- |
| M1 主轴 | **-150° ~ 150°** |
| M2 | -60° ~ 60° |
| M3 / M4 夹爪 | -80° ~ 80° |

上位机 `host_gui/protocol.py` 的 `LIMITS` 与固件 `ControlConfig.h` 中的 `SERVO_TARGET_MIN/MAX_DEG`、`servoLimitDeg[]` 必须同步。

## 运动参数与启动行为（当前）

- 位置误差比例 `SERVO_KP_POS = 4.0`
- 速度上限 `SERVO_VEL_MAX_DPS = 90°/s`（× 速度倍率）
- 加速度 `SERVO_ACCEL_DPS2 = 400°/s²`
- 占空比爬升 `SERVO_DUTY_SLEW_PCT_S = 400%/s`，输出/积分上限 45%
- 到位窗口 `SERVO_POS_TOL_DEG = 0.5°`，稳定判定 `SERVO_SETTLE_MS = 150ms`
- 换向：固定等待 `SERVO_REVERSE_DELAY_MS = 50ms`，且需实测 `|vel| ≤ 1.5°/s` 持续 20ms 后才切方向
- **上电不再比对角核对角度，也不等四轴同时就绪**：每轴各自进入 DONE 后直接沿用 NVS 保存位置；仅 NVS 版本不符才标 `lost`
- 夹爪双轴保持联动保护；M2 故障（E2）不阻塞 M1/M3/M4 独立控制
- 软限位 + 单步/最大角速度兜底，异常时告警不直接锁四轴

## 遥测关键字段

`[SERVO]` 行包含 `DONE/TRACK/WAIT_DIRECTION/SETTLING/FAULT`、`axis=`、`pos=`、`target=`、`ref=saved/boot/lost/...`、`speed=`、`jog=1`、`home=`、`jaw=`。

## 本轮变更摘要（V0.2 之后）

- 上电去掉角度核对与四轴就绪等待，逐轴直接恢复保存位置
- 全局提速：KP、限速、加速度、占空比爬升、输出上限、到位窗口
- M1 限位由 ±180° 收紧为 **±150°**（固件、协议、测试同步）
- 调速范围由 25–150% 扩到 **25–250%**，上位机步长提示更新为 5°
- 键盘长按优化：首次 HOLD 100→30ms、发送间隔 100→30ms、串口节流 100→30ms；固件 `extendJog` 支持 DONE 状态、`HOLD` 8°×速度、lead 30°
- 长按响应延迟：换向固定等待 1500→50ms，停稳判定 100→20ms

## 测试

```powershell
cd host_gui
python -m unittest test_jaw
```

共 14 项，覆盖限位、点按步长、夹爪联动、调速与遥测解析。