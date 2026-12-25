#include "EncoderTest.h"
#include "MotorConfig.h"
#include "EncoderConfig.h"
#include "AbsEncoder.h"
#include <SPI.h>

static AbsEncoder s_enc;

#if ENC_SPI_SCAN
/* 接线体检用: 直接发一帧 16 时钟读, 扫描不同模式/频率
 * 协议已由手册确定为 Mode3, 这里只为排查 MISO/MOSI 接反 */
static uint8_t probeRead(uint8_t addr, uint32_t hz, uint8_t mode)
{
    SPI.beginTransaction(SPISettings(hz, MSBFIRST, mode));
    digitalWrite(ENC_CS_PIN, LOW);
    delayMicroseconds(2);
    SPI.transfer((uint8_t)(0x80 | addr));      // 0x83 = 读 0x03
    uint8_t d = SPI.transfer(0x00);
    digitalWrite(ENC_CS_PIN, HIGH);
    SPI.endTransaction();
    return d;
}

static void scanSpi()
{
    const uint32_t freqs[3] = { 500000UL, 1000000UL, 4000000UL };

    DbgSerial.println("[ENC] SPI 参数扫描, 每格是 0x03/0x04 的读回值");
    DbgSerial.println("       频率     Mode0    Mode1    Mode2    Mode3");

    for (uint8_t f = 0; f < 3; f++) {
        DbgSerial.printf("  %6luHz ", (unsigned long)freqs[f]);
        for (uint8_t m = 0; m < 4; m++) {
            uint8_t a = probeRead(ENC_REG_ANGLE_H, freqs[f], m);
            uint8_t b = probeRead(ENC_REG_ANGLE_L, freqs[f], m);
            DbgSerial.printf("  %02X/%02X ", a, b);
        }
        DbgSerial.println();
    }
    DbgSerial.println("[ENC] 判定: 有效组合不该全 00 或全 FF, 转动时 0x03 会变化");
}
#endif

static void EncoderTestTask(void *pvParameters)
{
    (void)pvParameters;

    s_enc.begin();
#if ENC_SPI_SCAN
    scanSpi();
#endif
    DbgSerial.println();

    /* 上电寄存器快照: 全 00/FF 说明芯片没应答(供电或接线断了),
     * 有非 00 值说明芯片活着 */
    DbgSerial.print("[ENC] 寄存器快照 0x00~0x08:");
    for (uint8_t a = 0x00; a <= 0x08; a++) {
        DbgSerial.printf(" %02X=%02X", a, s_enc.readReg(a));
    }
    DbgSerial.println();

    DbgSerial.println("[ENC] 14bit 绝对值编码器监视 —— 手转轴一整圈, 看度数是否连续");
    DbgSerial.printf("[ENC] SCK=%d MISO=%d MOSI=%d CS=%d  %luHz  Mode3(CPOL1,CPHA1)\n",
                  ENC_SCK_PIN, ENC_MISO_PIN, ENC_MOSI_PIN, ENC_CS_PIN,
                  (unsigned long)ENC_SPI_HZ);

    uint32_t tStart = millis();
    uint32_t n = 0, rMin = 0xFFFFFFFF, rMax = 0, sum = 0, prev = 0;
    uint64_t sumSq = 0;
    uint32_t minStep = 0xFFFFFFFF, jumps = 0;
    bool first = true;

    for (;;) {
        bool ok = s_enc.read();
        uint32_t r = s_enc.raw();

        if (!first) {
            uint32_t d = (r > prev) ? (r - prev) : (prev - r);
            if (d > 0 && d < minStep) minStep = d;
            if (d > 200 && d < 8192) jumps++;      // 半圈以上跳变不算
        }
        prev = r;
        first = false;

        if (r < rMin) rMin = r;
        if (r > rMax) rMax = r;
        sum  += r;
        sumSq += (uint64_t)r * r;
        n++;

        if (millis() - tStart >= 1000) {
            float mean = n ? (float)sum / n : 0.0f;
            float var  = n ? (float)((double)sumSq / n - (double)mean * mean) : 0.0f;
            float sd   = sqrtf(var > 0 ? var : 0);

            DbgSerial.printf("[ENC] raw=%5lu deg=%7.2f | r03=%02X r04=%02X r05=%02X | "
                          "min=%lu max=%lu sd=%.1fLSB %.3fdeg step=%lu jump=%lu "
                          "retry=%lu bad=%lu %s%s\n",
                          (unsigned long)r, s_enc.angleDeg(),
                          s_enc.regH(), s_enc.regL(), s_enc.regS(),
                          (unsigned long)rMin, (unsigned long)rMax,
                          sd, sd * 360.0f / 16384.0f,
                          (unsigned long)(minStep == 0xFFFFFFFF ? 0 : minStep),
                          (unsigned long)jumps,
                          (unsigned long)s_enc.retries(), (unsigned long)s_enc.badFrames(),
                          s_enc.magnetOk() ? "" : "NO_MAG ",
                          s_enc.overSpeed() ? "OVER_SPEED" : "");

            if (!ok) DbgSerial.println("[ENC] 本帧高低字节校验失败(转速过高), 已重读");

            tStart = millis();
            n = 0; sum = 0; sumSq = 0;
            rMin = 0xFFFFFFFF; rMax = 0;
            minStep = 0xFFFFFFFF; jumps = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void EncoderTest_Start()
{
    xTaskCreatePinnedToCore(EncoderTestTask, "EncTest", 4096, nullptr, 4, nullptr,
                            MOTOR_TASK_CORE);
}
