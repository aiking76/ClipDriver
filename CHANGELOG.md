# 改动记录（CHANGELOG）

供多人 / 多 AI 协作同步：每条记录对应一次已提交的改动快照。**新改动加在最上面，写完再提交。**

## 记录模板

```markdown
## [版本/日期] 标题
- 提交：`<commit>`（`<分支>`）
- 来源：用户 / ChatGPT / 执行 AI
- 改了什么：
  - 文件：具体改动点
- 验证：编译 / 单元测试 / 实机烧录与读数
- 未做 / 待确认：未烧录、未提交、硬件疑点、需要审查的决定
```

## [2026-12-26] 修复“全部回零”后四轴卡死：returning 不再依赖 quiet()
- 提交：见本次提交（`main`）
- 来源：用户反馈点击“全部回零”后所有滑块拖不动、键盘也用不了
- 根因：`HOME` 把 `returning=true`，原逻辑只有 `quiet()`（四轴同时到位+无坏帧+磁铁正常）才解除；任一轴（如 M2 `WAIT_FEEDBACK`/坏帧）不满足就永久卡在回零态，固件丢弃后续 TARGET/HOLD，遥测 `home=1` 又把上位机面板和键盘全部禁用；同时 `reference_action()` 一开始就 `keys_off()` 且回零结束不恢复
- 改了什么：
  - `src/ServoTask.cpp`：回零完成改为“M3/M4 联动结束 + M1/M2 到位或 FAULT/WAIT_FEEDBACK/SERVO_DISABLED 无法驱动”，新增 `SERVO_HOME_TIMEOUT_MS=15000` 超时 `stopJaw("home_timeout")` 兜底
  - `include/ControlConfig.h`：新增 `SERVO_HOME_TIMEOUT_MS 15000`
  - `host_gui/dashboard.py`：`reference_action()` 先判按钮/确认再停键盘；`enable_keys()` 复用；回零结束后自动恢复回零前开启的键盘控制（1.5s 兜底）；`home_timeout` 提示
  - `host_gui/test_jaw.py`：新增 `test_home_restores_keys`，用例数 14→15
- 验证：`pio run -e esp32s3_usb` 编译成功；`python -m unittest test_jaw` 15 项 OK；上位机已重启（PID 91508，COM12）
- 未做 / 待确认：固件已通过 COM7 烧录（2026-12-26 用户插上原生 USB 后，`esp32s3_usb -t upload --upload-port COM7` SUCCESS）；当时 J1 CH340 COM12 未枚举，上位机需重新插好 J1 后以 `motor_gui.py --port COM12` 启动；实机回零/键盘手感待用户复测

## [2026-12-26] 项目管理文档：README 结构与函数声明 + CHANGELOG
- 提交：见本次提交（`main`）
- 来源：用户要求，执行 AI 整理
- 改了什么：
  - `README.md`：补充快速开始、完整目录结构、固件/上位机文件与函数声明表、串口协议、协作与改动规则
  - `CHANGELOG.md`：新建，作为共同工作同步用的改动记录
- 验证：纯文档改动，不影响构建；`test_jaw` 仍为 14 项 OK（上一提交已验证）
- 未做 / 待确认：无代码改动

## [2026-12-26] V0.2 优化：上电直接恢复、提速、M1 ±150、长按 30ms、换向 50ms
- 提交：`474fc48`（`main`，已推送 origin）
- 来源：用户反馈“上电一直核对位置 / 速度太慢 / 长按要等 1 秒 / M1 改 ±150”
- 改了什么：
  - `src/ServoTask.cpp`：`verifyBoot()` 去掉角度核对与四轴就绪等待，逐轴进 DONE 即 `restorePosition()`，仅 NVS 版本不符记 `lost`；`SPEED` 允许 25..250；`extendJog()` 支持 DONE 状态、每拍 `8°×速度%`、lead 上限 30°、用 `allowMotion()` 判断
  - `include/ControlConfig.h`：KP 2→4、VEL_MAX 60→90、ACCEL 150→400、DUTY_SLEW 150→400、OUT_MAX/INT_MAX 30→45、MAX_MEASURED 120→300、POS_TOL 0.4→0.5、SETTLE 300→150；M1 限位先 ±180 再改 ±150；`SERVO_REVERSE_DELAY_MS` 1500→200→50
  - `src/PositionServo.cpp`：换向前停稳判定持续时间 100→20ms（仍需 `|vel|≤1.5°/s`）
  - `host_gui/dashboard.py`：滑块 25..250，显示 `pct×0.9°/s`，点按 5°；长按首次/间隔 100→30ms
  - `host_gui/serial_link.py`：目标帧节流 100→30ms；`set_speed()` 范围 25..250
  - `host_gui/protocol.py`：`LIMITS` M1 ±150、单轴点按 5°、夹爪步长 5°
  - `host_gui/test_jaw.py`：断言同步（±150、5°、调速范围等）
  - `README.md`：新建项目说明
- 验证：`pio run -e esp32s3_usb` 编译成功；COM7 烧录成功；`python -m unittest test_jaw` 14 项 OK；上位机重启连 COM12（PID 75912）
- 未做 / 待确认：M2 编码器上电仍 `WAIT_FEEDBACK`（硬件/接线疑点）；ChatGPT 的 `ClipDriver-4687956.patch`（分支 `test/independent-axis-start`）未应用到本仓库；夹爪/长按实机手感需用户确认

## [2026-12-25] 上电直接沿用保存位置，去掉角度核对与四轴就绪等待
- 提交：`4687956`（`main`）
- 来源：用户反馈上电一直显示“正在核对位置”，M2 `WAIT_FEEDBACK` 导致全轴永远不就绪
- 改了什么：
  - `ServoTask.cpp`：`verifyBoot()` 不再比对角核对；每轴各自进入 DONE 后直接 `restorePosition(rest.pos[i])`；移除 `rest.moving` 判据；`Rest.raw[4]` 保留旧 NVS 记录长度兼容
  - 用 `quiet()` 限制的旧启动路径被解除，E2 故障不再阻塞 M1/M3/M4
- 验证：实机读回 M1/M3/M4 `DONE ref=saved`，M2 仍 `WAIT_FEEDBACK`
- 未做 / 待确认：M2 编码器问题待硬件排查

## [2026-12-25] V0.2 键盘控制四轴联动
- 提交：`721a3de`（`main`）
- 来源：恢复键盘控制 + M3/M4 夹爪联动版本
- 改了什么：键盘控制 1/2/W/S/A/D/Q/E、长按、夹爪双轴联动与保护、上位机四轴面板
- 验证：模拟测试通过（历史记录）
- 未做 / 待确认：长按速度与换向延迟为后续 474fc48 修复

## [2026-12-25] 初始备份
- 提交：`d76a005`（`main`）
- 改了什么：完整的 davinc_foc 四轴 ESP32-S3 固件与 Python 上位机首次提交