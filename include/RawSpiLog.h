#pragma once
#include "Common.h"

/* 原始寄存器记录: 只打角度 + 三个寄存器原值 + 状态位
 * 不做拼接校验的额外噪声, 便于自己核对协议 */

#define RAW_LOG_PERIOD_MS   50       // 打印周期
#define RAW_LOG_RUN_MS      4000     // 每个方向转多久
#define RAW_LOG_MOTOR       1        // 1=电机来回摆动并同时打印, 0=纯静态
#define RAW_LOG_TASK_STACK  4096
#define RAW_LOG_TASK_PRIO   5
#define RAW_LOG_TASK_CORE   1

void RawSpiLog_Start();
