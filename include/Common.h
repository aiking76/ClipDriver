#ifndef _COMMON_H_
#define _COMMON_H_

#include <stdint.h>   // 标准类型
#include <stdbool.h>  // 布尔类型
#include <Arduino.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>

typedef char s8;
typedef unsigned char u8;
typedef unsigned short u16;
typedef short s16;
typedef unsigned long u32;
typedef long s32;

/* 调试串口映射(必须放在 Arduino.h 之后, 避免和核心声明打架) */
#include "DebugConfig.h"

#endif
