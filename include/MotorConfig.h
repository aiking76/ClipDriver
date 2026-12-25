#pragma once
#include "Common.h"

/* ================================================================
 *  BLDC 驱动板接线与参数配置
 *  驱动板接口: P1 Vcc(红) / P2 FG(黄) / P3 CW/CCW(白)
 *             P4 GND(黑) / P5 PWM(蓝) / P6 BRAKE(绿)
 *  只改这个文件即可换引脚/改限速
 * ================================================================ */

/* ---------- 1. 引脚(按实际接线修改) ---------- */
#define MOTOR_AXIS_ID        2   // 串口地址 02，对应 M2。
#define MOTOR_PWM_PIN       12   // 底板 M2，蓝线，PWM 低电平运行。
#define MOTOR_DIR_PIN       11   // 底板 M2，白线 CW/CCW 方向。
#define MOTOR_BRAKE_PIN     13   // 底板 M2，绿线，高运行、低制动。
#define MOTOR_FG_PIN        -1   // FG 未接，不占用 GPIO。

/* ---------- 2. PWM(LEDC) ---------- */
#define MOTOR_PWM_FREQ       20000            // Hz, 手册推荐 20k~30k
#define MOTOR_PWM_RES_BITS   10               // 10bit -> 0~1023
#define MOTOR_PWM_MAX_DUTY   ((1u << MOTOR_PWM_RES_BITS) - 1u)

/* 手册: PWM 低电平=运行, 高电平=停止
 * 所以"高电平占空比" = 100% - 转速百分比
 * 若上电后电机不动/一直全速, 把这里改成 0 再试 */
#define MOTOR_PWM_LOGIC_RUN_LOW   1

/* ---------- 3. 方向 / 使能电平 ---------- */
#define MOTOR_DIR_CCW_HIGH   1   // 白线高=CCW, 低=CW
#define MOTOR_BRAKE_RUN_HIGH 1   // 绿线高=启动, 低=急停

/* ---------- 4. 安全与软启动 ---------- */
#define MOTOR_MAX_SPEED_PCT        60.0f  // 调试限速上限(%), 先别给满, 必须 >= SERVO_OUT_MAX_PCT
#define MOTOR_MIN_SPEED_PCT        5.0f   // 低于此值直接停机
#define MOTOR_RAMP_STEP_PCT        2.0f   // 每个控制周期加减多少 %
#define MOTOR_RAMP_PERIOD_MS       20     // 控制周期(ms) -> 2%/20ms 约 0.5s 到 50%
#define MOTOR_DIR_SWITCH_DELAY_MS  1000   // 换向前必须停机并等转子停稳; 200ms 不足以让惯性消失

/* ---------- 5. FG 转速反馈 ---------- */
/* 黄线为开漏输出, 板上无上拉 -> 用 ESP32 内部上拉(3.3V)。
 * 若你的板子 FG 是 5V 推挽输出, 不要直连, 先加分压/电平转换, 并保持此项为 0 */
#define MOTOR_FG_ENABLE            0     // 不使用 FG，速度反馈由 SPI 编码器计算。
#define MOTOR_FG_PULSE_PER_REV     6.0f

/* ---------- 6. FreeRTOS 任务 ---------- */
#define MOTOR_TASK_STACK           4096
#define MOTOR_TASK_PRIO            5
#define MOTOR_TASK_CORE            1

/* ---------- 7. 演示动作 ---------- */
#define MOTOR_TEST_REPEAT          1     // 1=循环跑, 0=只跑一轮
#define MOTOR_TEST_SPEED_LOW       25.0f // 第一档转速 %
#define MOTOR_TEST_SPEED_HIGH      40.0f // 第二档转速 %
#define MOTOR_TEST_HOLD_MS         2000  // 每档保持时间
#define MOTOR_TEST_IDLE_MS         3000  // 每轮间隔
