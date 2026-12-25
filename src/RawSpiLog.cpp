#include "RawSpiLog.h"
#include "AbsEncoder.h"
#include "EncoderConfig.h"
#if RAW_LOG_MOTOR
#include "BldcMotor.h"
#include "MotorEncSweep.h"    // 复用 SWEEP_SPEED_PCT
#include "MotorConfig.h"
#endif

static AbsEncoder s_enc;
static uint32_t   s_pcBad = 0;

#if RAW_LOG_MOTOR
/* 来回摆动状态机: 转 -> 停机等停稳 -> 换向 -> 再转 */
enum SpinPhase { SP_CW, SP_CCW, SP_SETTLE };

static SpinPhase gp_phase = SP_CW;
static uint32_t gp_t0 = 0;
static bool     gp_nextIsCCW = true;     // 下一次要换到哪个方向(回绕用)

static void spinStep()
{
    uint32_t now = millis();

    switch (gp_phase) {
    case SP_CW:
    case SP_CCW:
        if (now - gp_t0 >= RAW_LOG_RUN_MS) {
            motor.stop(true);
            DbgSerial.printf("---- 停机, 等转子停稳 %dms ----\n", MOTOR_DIR_SWITCH_DELAY_MS);
            gp_phase = SP_SETTLE;
            gp_t0 = now;
        }
        break;

    case SP_SETTLE:
        if (now - gp_t0 >= MOTOR_DIR_SWITCH_DELAY_MS) {
            if (!motor.setDirection(gp_nextIsCCW)) {
                DbgSerial.println("---- 换向被拒(未停稳), 再等 ----");
                gp_t0 = now;
                break;
            }
            motor.run(SWEEP_SPEED_PCT);
            gp_phase = gp_nextIsCCW ? SP_CCW : SP_CW;
            gp_nextIsCCW = !gp_nextIsCCW;
            DbgSerial.printf("---- %s %.0f%% ----\n",
                             (gp_phase == SP_CCW) ? "CCW 反转" : "CW 正转", SWEEP_SPEED_PCT);
            gp_t0 = now;
        }
        break;
    }
}
#endif

static void RawSpiLogTask(void *pvParameters)
{
    (void)pvParameters;

    s_enc.begin();

    DbgSerial.println();
    DbgSerial.println("[RAW] 原始寄存器记录");
    DbgSerial.printf("[RAW] CS=GPIO%d SCK=GPIO%d MISO=GPIO%d MOSI=GPIO%d  %luHz Mode3\n",
                     ENC_CS_PIN, ENC_SCK_PIN, ENC_MISO_PIN, ENC_MOSI_PIN,
                     (unsigned long)ENC_SPI_HZ);
    DbgSerial.printf("[RAW] 减速比 %.1f:1  ->  输出轴 1 度 = 电机轴 %.1f 度\n",
                     ENC_GEAR_RATIO, ENC_GEAR_RATIO);
#if RAW_LOG_MOTOR
    motor.begin();
    DbgSerial.printf("[RAW] 电机来回摆动: %.0f%%, 每向 %dms\n", SWEEP_SPEED_PCT, RAW_LOG_RUN_MS);
    for (uint32_t t = 0; t < 1000; t += MOTOR_RAMP_PERIOD_MS) {
        motor.update();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_RAMP_PERIOD_MS));
    }
    gp_nextIsCCW = true;
    gp_t0 = millis();
    gp_phase = SP_SETTLE;          // 先走一次换向逻辑, 从 CW 起转
#else
    DbgSerial.println("[RAW] 电机未驱动(纯静态观察)");
#endif
    DbgSerial.println("[RAW] 字段: ang=14位角度 deg=度 | 03/04/05=寄存器原值 | NoMag PC=实际/期望 OS=超速 | pcbad=PC不符累计");

    uint32_t n = 0;
    uint32_t prevAng = 0;
    bool     first = true;

    for (;;) {
        uint8_t doH = s_enc.xferRaw(0x8300) & 0xFF;    // 0x03
        uint8_t doL = s_enc.xferRaw(0x8400) & 0xFF;    // 0x04
        uint8_t doS = s_enc.xferRaw(0x8500) & 0xFF;    // 0x05

        uint32_t ang = (((uint32_t)doH) << 6) | (uint32_t)(doL >> 2);
        float    deg = (float)ang * 360.0f / 16384.0f;

        /* 多圈累计(电机轴), 再除以减速比得到输出轴角度 */
        static int32_t  s_cont = 0;
        static uint16_t s_prev = 0;
        static bool     s_first = true;
        int16_t dlsb = 0;
        if (!s_first) {
            /* 差分必须显式回绕: |d|>8192 说明跨过了 0/16383 */
            int32_t d32 = (int32_t)ang - (int32_t)s_prev;
            if (d32 > 8192)       d32 -= 16384;
            else if (d32 < -8192) d32 += 16384;
            dlsb = (int16_t)d32;
            s_cont += d32;
        }
        s_prev = (uint16_t)ang;
        s_first = false;

        float totDeg   = (float)s_cont * 360.0f / 16384.0f;
        float jointDeg = totDeg / ENC_GEAR_RATIO;

        uint8_t pcExpect = (uint8_t)__builtin_parity(ang & ENC_ANGLE_MAX);
        uint8_t pcActual = (uint8_t)(doL & 0x01);
        if (pcActual != pcExpect) s_pcBad++;

        n++;
        DbgSerial.printf("#%04lu ang=%05lu %7.2f d=%+5d | tot=%+9.1f joint=%+7.2f | 03=%02X 04=%02X 05=%02X | NoMag=%d PC=%d/%d OS=%d pcbad=%lu\n",
                         (unsigned long)n,
                         (unsigned long)ang, deg, (int)dlsb,
                         totDeg, jointDeg,
                         doH, doL, doS,
                         (doL & 0x02) ? 1 : 0, pcActual, pcExpect,
                         (doS & 0x08) ? 1 : 0,
                         (unsigned long)s_pcBad);

#if RAW_LOG_MOTOR
        motor.update();
        spinStep();
#endif
        vTaskDelay(pdMS_TO_TICKS(RAW_LOG_PERIOD_MS));
    }
}

void RawSpiLog_Start()
{
    xTaskCreatePinnedToCore(RawSpiLogTask, "RawSpiLog", RAW_LOG_TASK_STACK,
                            nullptr, RAW_LOG_TASK_PRIO, nullptr, RAW_LOG_TASK_CORE);
}
