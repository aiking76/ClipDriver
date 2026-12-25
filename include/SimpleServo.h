#pragma once
#include "Common.h"

/* 位置闭环往复: CW 走 90° -> 停 1.5s -> CCW 走 90° -> 停 1.5s -> 循环
 * 控制: 远距离连续出力, 接近目标改脉冲点动; 越过目标立即停机换向回拉 */

#define SIMPLE_STROKE_DEG       90.0f    // 单程位移(输出轴, 度)
#define SIMPLE_KP_PCT_PER_DEG   0.9f     // 远距离: 每 1 度误差给多少 % 占空比
#define SIMPLE_MIN_PCT          12.0f    // 起步占空比, 低于此驱动板不启动
#define SIMPLE_MAX_PCT          30.0f    // 限速
#define SIMPLE_TOL_DEG          1.0f     // 到位判定(输出轴, 度) 太紧会因背隙来回追
#define SIMPLE_TOL_HYST_DEG     1.6f     // 迟滞: 已在容差内, 涨到这么大才重新修正
#define SIMPLE_SETTLE_MS        300      // 误差在容差内持续多久算到位
#define SIMPLE_APPROACH_DEG     8.0f     // 进入这个范围改脉冲点动
#define SIMPLE_PULSE_ON_MS      25       // 点动通电时长(太长会推过头)
#define SIMPLE_PULSE_OFF_MS     200      // 点动间隔(刹车后等停稳)
#define SIMPLE_REVERSE_DELAY_MS 900      // 换向前停机等待(转子停稳)
#define SIMPLE_DWELL_MS         1500     // 每程之间停留(电机已停)
#define SIMPLE_MOVE_TIMEOUT_MS  20000UL  // 单程超时保护
#define SIMPLE_PRINT_MS         200      // 日志周期

/* 实测: 电机 CW 使关节角减小 -> -1
 * 若某天电机相线或编码器安装方向变了, 改成 +1 */
#define SIMPLE_CW_JOINT_SIGN    (-1)

#define SIMPLE_TASK_STACK       4096
#define SIMPLE_TASK_PRIO        5
#define SIMPLE_TASK_CORE        1

void SimpleServo_Start();
