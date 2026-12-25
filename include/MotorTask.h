#pragma once
#include "Common.h"

/* 电机任务: 创建 FreeRTOS 任务并跑当前演示序列
 * 后续要接上层接口时, 把 MotorTask.cpp 里的演示序列换成
 * 队列/命令解析即可, 驱动层不用动 */
void MotorTask_Start();
