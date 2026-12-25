#pragma once
#include <Arduino.h>

/* ================================================================
 *  开环点动测试 (AxisSpinTest)
 *  目的: 完全绕开编码器和位置环, 只给电机固定占空比让它转。
 *        转得起来 -> 驱动板/相线/电源这条链是好的, 问题在编码器;
 *        转不起来 -> 驱动板、相线、刹车线或供电的问题, 与代码无关。
 *  串口: STOP / S  停止;   RUN / P  继续;   D  反方向。
 * ================================================================ */

/* bit0=M1 bit1=M2 bit2=M3 bit3=M4。0x0F = 四轴全转 */
#ifndef AXIS_SPIN_MASK
#define AXIS_SPIN_MASK 0x0F
#endif
/* 占空比百分比, 上限 30 (和 PwmOnlyTest 一致, 保护电机) */
#ifndef AXIS_SPIN_PCT
#define AXIS_SPIN_PCT 25.0f
#endif
/* 0 = 一直转; 大于 0 = 到时间自动停, 例如 20000 = 20 秒 */
#ifndef AXIS_SPIN_TIMEOUT_MS
#define AXIS_SPIN_TIMEOUT_MS 0UL
#endif

void AxisSpinTest_Begin();
void AxisSpinTest_Loop();
