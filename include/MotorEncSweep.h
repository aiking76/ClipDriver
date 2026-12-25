#pragma once
#include "Common.h"
#ifndef SWEEP_SPEED_PCT
#define SWEEP_SPEED_PCT 25.0f
#endif
#define SWEEP_HOLD_MS 4000
#define SWEEP_STOP_MS 1500
#define SWEEP_PRINT_MS 100
#define SWEEP_TASK_STACK 4096
#define SWEEP_TASK_PRIO 5
#define SWEEP_TASK_CORE 1
void MotorEncSweep_Start();

