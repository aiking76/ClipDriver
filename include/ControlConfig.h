#pragma once
#include "Common.h"

// All angles and speeds below refer to the gearbox OUTPUT shaft.
// Optional tuning limits. Invalid feedback always stops and latches FAULT.
#define SERVO_TRIPS_ENABLE 1

/* 0x05 位3 = Over_Speed。107:1 减速下电机轴只要真转起来就超过编码器电转速,
 * 该位会置位并锁存(电机停下后仍为 1)。角度帧本身仍然有效, 真正的坏反馈由
 * MAX_STEP_DEG / MAX_MEASURED_DPS 兜底, 所以默认只当告警、不锁 FAULT。
 * 要做严格超速保护就改成 1。 */
#define SERVO_TRIP_ON_OVERSPEED 0

#define SERVO_CTRL_HZ 1000
#define SERVO_CTRL_PERIOD_US (1000000 / SERVO_CTRL_HZ)
/* 已锁 FAULT 的轴每这么多拍才读一次编码器(只为日志保留 raw/status)。
 * 一条读失败的轴每拍要吃掉 (1+ENC_RETRY_MAX)×3 帧 SPI, 两条同时坏就会把
 * 1kHz 控制环顶过 1ms, 让本来健康的轴 sample_gap 连锁进 FAULT。 */
#define SERVO_FAULT_POLL_DIV 10
#define SERVO_KP_POS 4.0f
#define SERVO_VEL_MAX_DPS 90.0f
#define SERVO_ACCEL_DPS2 400.0f
#define SERVO_POS_TOL_DEG 0.5f
#define SERVO_POS_HYST_DEG 1.0f      // 已进容差后, 涨到这么大才退出(防止边界抖动)
#define SERVO_STOP_VEL_DPS 1.5f
#define SERVO_SETTLE_MS 150
#define SERVO_KP_VEL 1.2f
#define SERVO_KI_VEL 2.0f
#define SERVO_VEL_LPF_HZ 15.0f
#define SERVO_OUT_MAX_PCT 45.0f
#define SERVO_INT_MAX_PCT 45.0f
#define SERVO_MIN_PCT 12.0f
#define SERVO_DUTY_SLEW_PCT_S 400.0f

// The user's CW logs show decreasing joint angle with ENC_DIR_SIGN=+1.
// This sign describes corrected joint angle, including ENC_DIR_SIGN.
#define SERVO_CW_ANGLE_SIGN (-1)
#define SERVO_REVERSE_DELAY_MS 50    // 反向固定等待；另需实测 |vel|<=1.5°/s 持续 20ms 才换向
#define SERVO_REVERSE_TIMEOUT_MS 5000
#define SERVO_HOME_TIMEOUT_MS 15000   // 全部回零最长等待，超时自动解除 returning 防止卡死
#define SERVO_READY_MS 1000
#define SERVO_READY_TIMEOUT_MS 10000
/* 启动校验允许零星坏帧: 连续这么多拍(1kHz -> 10ms)都读不到才把已累计的
 * 稳定窗口清零重来。原来的判据是"任何一帧坏就清零", 一个有噪声的编码器
 * 永远凑不满连续 1 秒 -> 上电 10 秒后必然 startup_feedback_timeout。 */
#define SERVO_READY_BAD_RUN 10
/* 连续这么多拍(1kHz 下 2000 拍 = 2 秒)一个有效帧都读不到, 就不是噪声而是断线:
 * 照实报 encoder_read_failed, 让复检按钮可用, 而不是静静停在"校验反馈中"
 * 让界面看起来一切正常(实测 E2 那一路 bad=37855 却没有任何提示)。*/
#define SERVO_DEAD_FRAMES 2000
/* 轴使能掩码, bit0=M1 bit1=M2 bit2=M3 bit3=M4。
 * 屏蔽的轴进 SERVO_DISABLED, update() 开头直接 return, 不读 SPI ——
 * 坏轴每拍要啃 12 帧(约 144µs)重试, 两条坏轴就吃掉 288µs/ms,
 * 会把健康轴的读窗口挤掉。E2/E4 修好之前先用 0x05 (只开 M1/M3)。*/
#define SERVO_AXIS_MASK 0x0F
/* 启动校验的静止判据: 相邻两个有效帧之间, 输出轴的角度增量不得超过这个值。
 * 0.005° 输出轴 = 0.535° 电机轴 = 24 LSB, 远大于编码器噪声(~0.2 LSB),
 * 又远小于任何真实转动 —— 比原来的 |Δ|/dt <= 1.5°/s 抗采样抖动。 */
#define SERVO_READY_STEP_DEG 0.005f
/* 超过这个间隔(50ms)的两帧不再比较静止, 只重新计时 */
#define SERVO_READY_MAX_GAP_US 50000UL
/* 整个 READY_MS 窗口内, 角度相对窗口起点的偏移不得超过这个值:
 * 逐帧判据挡不住"每帧只挪一点点"的缓慢下滑, 这一条专门挡它。 */
#define SERVO_READY_HOLD_DEG 0.02f
#define SERVO_MAX_SAMPLE_GAP_US 2400UL  // one missed 1 ms tick plus jitter
#define SERVO_MAX_STEP_DEG 0.8f
#define SERVO_MAX_MEASURED_DPS 300.0f
#define SERVO_WRONG_WAY_DEG 0.5f
#define SERVO_TRAVEL_MARGIN_DEG 5.0f
#define SERVO_STALL_MS 2500
#define SERVO_STALL_PROGRESS_DEG 0.1f
#define SERVO_TEST_TIMEOUT_MS 20000
#define SERVO_TEST_TARGET_DEG 90.0f
#define SERVO_TEST_HOLD_MS 1500
#define SERVO_AUTO_START 0           // 0: wait for AA target commands; 1: run the automatic sequence.
#define SERVO_TARGET_MIN_DEG (-150.0f)   // M1 正负 150°，绝对目标不回绕。
#define SERVO_TARGET_MAX_DEG 150.0f
constexpr float servoLimitDeg[] = {SERVO_TARGET_MAX_DEG,60.f,80.f,80.f};
#define SERVO_STEP_DEG 90.0f          // 自动序列步距(输出轴)
#define SERVO_STEP_COUNT 4            // 前进几步(之后同数回退)

