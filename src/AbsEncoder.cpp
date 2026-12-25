#include "AbsEncoder.h"
#include "Common.h"
#include <SPI.h>
#include "driver/gpio.h"

void AbsEncoder::attach(uint8_t cs, uint8_t miso)
{
    _independent = true;
    _cs = cs;
    _miso = miso;
    /* 上拉而不是纯输入: 从机没被选中/断线时 MISO 悬空, 会读回一个
     * "稳定的假值"(例如恒定的 0x01/0x00), hi-lo-hi 一致性校验照样通过,
     * 位置就静默冻住了, 只能等 no_position_progress 兜底。
     * 加上拉后悬空读回 0xFFFF, 立刻被 suspiciousFF 拒掉。*/
    pinMode(_miso, INPUT_PULLUP);
}

void AbsEncoder::begin()
{
    pinMode(_cs, OUTPUT);
    digitalWrite(_cs, HIGH);
#if ENC_USE_SOFT_SPI
    /* 软件 SPI: 绝对不能调 SPI.begin(), 否则 SCK/MOSI 被外设接管,
     * digitalWrite 打出来的电平会被外设覆盖掉, 位翻转直接失效。 */
    pinMode(ENC_SCK_PIN, OUTPUT);
    digitalWrite(ENC_SCK_PIN, HIGH);   // Mode3 空闲高
    pinMode(ENC_MOSI_PIN, OUTPUT);
    digitalWrite(ENC_MOSI_PIN, HIGH);
#else
    SPI.begin(ENC_SCK_PIN, ENC_MISO_PIN, ENC_MOSI_PIN);
    SPI.setDataMode(ENC_SPI_MODE); // 初始化即建立 SCK 空闲高，不等待第一帧才切换。
#endif
    delay(10);                 // 上电稳定
    read();
}

uint8_t AbsEncoder::readReg(uint8_t addr)
{
    /* bit15=1 读; bit14~8 = A6~A0; 低 8 位读模式下不用填 */
    uint16_t word = 0x8000u | ((uint16_t)(addr & 0x7Fu) << 8);
    return (uint8_t)(xferRaw(word) & 0xFF);
}

/* 原始帧: 发出 tx 的 16 位, 返回线上收到的 16 位(前 8 位一般无意义, 后 8 位=DO7~DO0) */
uint16_t AbsEncoder::xferRaw(uint16_t tx)
{
#if ENC_USE_SOFT_SPI
    /* ---- 纯软件位翻转 (Mode3: CPOL=1, CPHA=1) ----
     * 空闲 SCK 高。每个时钟周期:
     *   SCK↓ (前导沿) 从机把下一位摆到 MISO, 我们同时把 MOSI 摆好
     *   SCK↑ (后沿)   从机采 MOSI
     *   SCK↑ 之后等半个周期再读 MISO  -> 采样点落在高电平正中间,
     *   比硬件 SPI 在边沿采样多出一倍的建立时间, 这是它唯一的优势。*/
    digitalWrite(_cs, LOW);
    delayMicroseconds(2);
    uint16_t rx = 0;
    for (int8_t i = 15; i >= 0; --i) {
        digitalWrite(ENC_MOSI_PIN, (tx >> i) & 1);
        digitalWrite(ENC_SCK_PIN, LOW);
        delayMicroseconds(ENC_SOFT_HALF_US);
        digitalWrite(ENC_SCK_PIN, HIGH);
        delayMicroseconds(ENC_SOFT_HALF_US);
        rx = (uint16_t)((rx << 1) | (digitalRead(_miso) ? 1u : 0u));
    }
    delayMicroseconds(2);                        // 末位 SCK↑ 到 CSN↑
    digitalWrite(_cs, HIGH);
    delayMicroseconds(6);                        // CSN 高恢复(同硬件路径)
    return rx;
#else
    SPI.beginTransaction(SPISettings(ENC_SPI_HZ, MSBFIRST, ENC_SPI_MODE));
    digitalWrite(_cs, LOW);
    delayMicroseconds(1);                        // CSN↓ 到首 SCK↓ >= 100ns
    uint16_t rx = SPI.transfer16(tx); // One continuous MSB-first 16-clock frame.
    /* 手册: 末位 SCK↑ 到 CSN↑ 的延时 = 0.5×TSCK.
     * 1MHz 时要 500ns, 直接拉高 CS 会违反时序 -> 违反后芯片可能丢掉本次帧 */
    delayMicroseconds(1);
    digitalWrite(_cs, HIGH);
    delayMicroseconds(2);                        // CSN 高电平恢复时间, 下一帧前
    SPI.endTransaction();

    return rx;
#endif
}

bool AbsEncoder::read(float maxJointDps, uint32_t maxGapUs)
{
    // The control task switches the hardware SPI input before selecting this axis.
#if ENC_USE_SOFT_SPI
    /* 软件 SPI 不存在"切换外设输入"这回事: 每个轴的 MISO 是各自独立的
     * 普通输入脚, digitalRead 直接读, 上拉在 attach() 里设好就永久有效。 */
#else
    if (_independent) {
        spiAttachMISO(SPI.bus(), _miso);
        /* spiAttachMISO() 源码里有一句 pinMode(miso, INPUT), 每次调用都会把
         * 上拉清掉 —— 这就是"悬空读死值还能一路绿灯"的根源, 必须每次补回来。
         * gpio_pullup_en 只是改一个寄存器位, 比 pinMode(INPUT_PULLUP) 便宜得多。*/
        gpio_pullup_en((gpio_num_t)_miso);
    }
#endif
    uint8_t hi1 = 0, hi2 = 0, lo = 0;
    _readFailure = ReadFailure{};

    for (uint8_t i = 0; i <= ENC_RETRY_MAX; i++) {
        // High-low-high: allow the low six angle bits to change during motion.
        // Equal high bytes bracket the low read without an observed carry/borrow.
        // This is a software consistency check, not a hardware snapshot guarantee.
        hi1 = readReg(ENC_REG_ANGLE_H);
        lo  = readReg(ENC_REG_ANGLE_L);
        hi2 = readReg(ENC_REG_ANGLE_H);

        // All-zero is a legal zero angle. All-FF also has No_Mag set;
        // reject that suspicious response, without claiming a proven bus fault.
        bool suspiciousFF = (hi1 == 0xFF && lo == 0xFF);

        /* 保留历史 parity 统计，不按未确认的模块 PC 算法拒帧。 */
        uint32_t angTry = (((uint32_t)hi1) << 6) | ((uint32_t)(lo >> 2));
        uint8_t  pcExpectTry = (uint8_t)__builtin_parity(angTry & ENC_ANGLE_MAX);
        if ((lo & 0x01) != pcExpectTry) _pcBad++;

        if (hi1 == hi2 && !suspiciousFF) { _ok = true; break; }
        if (hi1 != hi2) ++_highRejects;
        if (suspiciousFF) ++_ffRejects;
        _ok = false;
        _retries++;
    }
    if (!_ok) {
        ++_badFrames;                    // 连续失败数: 下一次读成功会清零
        ++_badTotal;                     // 累计失败数: 只增, 用来判断"历史上坏过多少"
        _readFailure.code = (hi1 != hi2 ? 1 : 0) | (hi1 == 0xFF && lo == 0xFF ? 2 : 0);
        _readFailure.hi1 = hi1; _readFailure.lo = lo; _readFailure.hi2 = hi2;
        return false;                    // 保持上一次有效角度, 不做更新
    }


    _regH = hi1;
    _regL = lo;

#if ENC_STATUS_ENABLE
    _regS = readReg(ENC_REG_STATUS);
    /* 0x05 位3 = Over_Speed, 其余 NA。
     * 这个寄存器的读回值不可靠(实测低位恒为 00, 值域和角度字节重叠),
     * 单帧 bit3 置位不代表真超速 -> 连续 ENC_OVERSPEED_FRAMES 帧才认。*/
    if ((_regS & 0x08) != 0) {
        if (_overSpeedFrames < ENC_OVERSPEED_FRAMES) ++_overSpeedFrames;
    } else {
        _overSpeedFrames = 0;
    }
    _overSpeed = (_overSpeedFrames >= ENC_OVERSPEED_FRAMES);
#endif

    // One exact zero is legal at wrap. Repeated blank replies cannot arm a motor.
    if (_independent && !_regH && !_regL && !_regS) {
        if (_zeroFrames < 3) ++_zeroFrames;
        if (_zeroFrames >= 3) {
            _readFailure.code = 4;
            ++_badTotal;
            ++_badFrames;
            return false;
        }
    } else {
        _zeroFrames = 0;
    }
    _noMag = (_regL & 0x02) != 0;

    /* 0x03 位7~0 = Angle<13:6> (8 位);
     * 0x04 位7~2 = Angle<5:0>  (6 位), 位1 = No_Mag, 位0 = PC
     * 8 + 6 = 14 位, 用满 0~16383 */
    uint32_t ang = (((uint32_t)_regH) << 6) | ((uint32_t)(_regL >> 2));
    const uint16_t candidate = ang & ENC_ANGLE_MAX;
    const uint32_t nowUs = micros();
    const uint32_t gapUs = _contInit ? nowUs - _contUs : 0;
    int32_t d = (int32_t)candidate - _prevRaw;
    if (d > 8192) d -= 16384;
    else if (d < -8192) d += 16384;
    // Servo only: never advance the unwrap reference on a suspect sample.
    // The next accepted delta includes the motion during the missed tick.
    if (maxJointDps > 0 && _contInit && gapUs <= maxGapUs &&
        (_noMag || !gapUs || fabsf(d * 360.0f / (16384.0f * ENC_GEAR_RATIO)) >
                              maxJointDps * gapUs * 1e-6f)) {
        _readFailure.code = _noMag ? 8 : 16;
        _readFailure.hi1 = hi1; _readFailure.lo = lo; _readFailure.hi2 = hi2;
        ++_badFrames;
        ++_badTotal;
        return false;
    }
    _badFrames = 0;
    _raw = candidate;

    /* 历史 parity 统计只用于观察，不作为已验证的通信校验。 */
    uint8_t pcExpect = (uint8_t)__builtin_parity(_raw & ENC_ANGLE_MAX);
    if ((_regL & 0x01) != pcExpect) _pcBad++;

    /* 多圈累计: 差分必须显式回绕, |d|>8192 说明跨过了 0/16383
     * 采样断档(丢帧期间电机在转)时差分不可信 -> 直接跳过, 不做累加 */
    _lastGapUs = gapUs;
    _lastDeltaLsb = 0;
    if (!_contInit) {
        _contInit = true;
    } else if (gapUs > maxGapUs) {
        _gapSkips++;                     // 断档: 这段转过的量已丢失
    } else {
        _lastDeltaLsb = d;
        _contLsb += d;
    }
    _prevRaw = (uint16_t)_raw;
    _contUs  = nowUs;

    return _ok;
}

float AbsEncoder::angleDeg() const
{
    float a = (float)_raw * 360.0f / 16384.0f;   // θ = value / 16384 × 360°

#if (ENC_DIR_SIGN < 0)
    a = 360.0f - a;
#endif

    a += ENC_ZERO_OFFSET_DEG;
    a = fmodf(a, 360.0f);
    if (a < 0.0f) a += 360.0f;
    return a;
}
