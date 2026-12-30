#include "FourSpiTest.h"
#if FOUR_SPI_TEST_ENABLED
void setup() { FourSpiTest_Begin(); }
void loop() { FourSpiTest_Loop(); }
#else
#include "Common.h"
#include "MotorConfig.h"
#include "AxisPins.h"
#include "EncoderConfig.h"
#include "MotorTask.h"
#include "EncoderTest.h"
#include "MotorEncSweep.h"
#include "RawSpiLog.h"
#include "SimpleServo.h"
#include "ServoTask.h"
#include "Radio.h"
#include "PwmOnlyTest.h"
#include "AxisSpinTest.h"

/* ================================================================
 *  运行模式
 *  0 = 开环转电机
 *  1 = 编码器统计监视
 *  2 = 位置闭环(PositionServo, 约束多)
 *  3 = 电机慢转 + 编码器同步采样
 *  4 = 纯原始帧记录
 *  5 = 最简位置闭环: 上电自判方向, 走 +90 度并保持
 *  6 = M2 上电以25%运行占空比持续正转，串口STOP停止。
 *  7 = 多轴开环点动: 上电即按 AXIS_SPIN_MASK 持续转, 同步采集四路编码器
 * ================================================================ */
#define APP_MODE_OPENLOOP   0
#define APP_MODE_ENC_TEST   1
#define APP_MODE_SERVO      2
#define APP_MODE_SWEEP      3
#define APP_MODE_RAW_LOG    4
#define APP_MODE_SIMPLE     5
#define APP_MODE_PWM_TEST   6
#define APP_MODE_SPIN       7

// 四轴位置闭环，上电静止建立零点，等待串口目标。
#define APP_MODE            APP_MODE_SERVO

static void initializeWiring()
{
    for (const auto &pins : axes) {
        digitalWrite(pins.brake, LOW);
        pinMode(pins.brake, OUTPUT);
        digitalWrite(pins.brake, LOW);
        digitalWrite(pins.pwm, HIGH);
        pinMode(pins.pwm, OUTPUT);
        digitalWrite(pins.pwm, HIGH);
        digitalWrite(pins.cs, HIGH);
        pinMode(pins.cs, OUTPUT);
        digitalWrite(pins.cs, HIGH);
    }
}

void setup()
{
    initializeWiring();
    DBG_BEGIN();              // 调试口 J1: UART1, TX=GPIO40 / RX=GPIO39。
    delay(300);

#if APP_MODE == APP_MODE_PWM_TEST
    PwmOnlyTest_Begin();
#elif APP_MODE == APP_MODE_SPIN
    AxisSpinTest_Begin();
#else

    DbgSerial.println();
    DbgSerial.println("=== ESP32-S3 BLDC + SPI 绝对编码器 (FreeRTOS) ===");
#if CLIP_BLE && APP_MODE == APP_MODE_SERVO
    DbgSerial.println("[HOST] ClipDriver BLE | J1 log only");
#else
    DbgSerial.println("[HOST] UART1 115200 | AA0190 ... AA0490 | STOP01 ... STOP04 | STOP");
#endif

#if   APP_MODE == APP_MODE_OPENLOOP
    MotorTask_Start();
#elif APP_MODE == APP_MODE_ENC_TEST
    EncoderTest_Start();
#elif APP_MODE == APP_MODE_SERVO
    ServoTask_Start();
#elif APP_MODE == APP_MODE_SWEEP
    MotorEncSweep_Start();
#elif APP_MODE == APP_MODE_RAW_LOG
    RawSpiLog_Start();
#elif APP_MODE == APP_MODE_SIMPLE
    SimpleServo_Start();
#endif
#endif
}

void loop()
{
#if APP_MODE == APP_MODE_PWM_TEST
    PwmOnlyTest_Loop();
#elif APP_MODE == APP_MODE_SPIN
    AxisSpinTest_Loop();
#else
    vTaskDelay(pdMS_TO_TICKS(1000));
#endif
}
#endif



