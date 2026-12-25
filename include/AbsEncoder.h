#pragma once
#include "Common.h"
#include "EncoderConfig.h"

/* 14 位绝对角度读取层
 * High-low-high consistency check; matching high bytes bracket the low read.
 * This assumes the high field cannot cycle fully between reads and does not
 * establish an undocumented hardware register-latch guarantee. */

class AbsEncoder
{
public:
    struct ReadFailure {
        uint8_t code = 0; // 1=high bytes differ, 2=suspicious FF; bits can combine.
        uint8_t hi1 = 0, lo = 0, hi2 = 0;
    };
    void    begin();
    void attach(uint8_t cs, uint8_t miso);
    bool    read(float maxJointDps = 0, uint32_t maxGapUs = ENC_MAX_GAP_US);                       // 读一帧, 返回本次是否校验通过
    uint8_t readReg(uint8_t addr);        // 单寄存器读(16 时钟帧)
    uint16_t xferRaw(uint16_t tx);        // 原始 16 时钟帧: 返回收到的完整 16 位

    uint32_t raw()       const { return _raw; }
    float angleDeg()     const;           // 电机轴 0~360(单圈), 已做方向/零点修正
    float angleRad()     const { return angleDeg() * DEG_TO_RAD; }
    float jointDeg()     const { return angleDeg() / ENC_GEAR_RATIO; }
    float jointRad()     const { return jointDeg() * DEG_TO_RAD; }

    /* 多圈累计: 相邻帧差分累加, 不受单圈回绕限制
     * 减速比 >1 时唯一可用于位置闭环的量; 要求采样足够快(单帧转不到半圈) */
    int64_t contLsb()    const { return _contLsb; }
    int32_t lastDeltaLsb() const { return _lastDeltaLsb; }
    float   contDeg()    const { return (float)_contLsb * 360.0f / 16384.0f; }
    float   jointContDeg() const { return contDeg() / ENC_GEAR_RATIO; }
    void    resetCont()        { _contLsb = 0; _contInit = false; _contUs = 0; }

    bool  magnetOk()     const { return !_noMag; }      // bit1=1 表示磁场异常
    bool  overSpeed()    const { return _overSpeed; }
    uint32_t retries()   const { return _retries; }      // 原子性校验重读次数
    uint32_t badFrames() const { return _badFrames; }    // 连续校验失败帧数(成功即清零)
    uint32_t badTotal() const { return _badTotal; }      // 累计失败帧数(只增, 用于判历史)
    uint32_t pcMismatch() const { return _pcBad; }       // PC 位与角度奇校验不一致的次数
    uint32_t gapSkips()  const { return _gapSkips; }     // 因采样断档跳过的差分次数(位置可能失真)
    uint32_t lastGapUs() const { return _lastGapUs; }  // Gap between successful angle reads.
    ReadFailure readFailure() const { return _readFailure; }
    uint32_t highRejects() const { return _highRejects; }
    uint32_t ffRejects() const { return _ffRejects; }
    uint8_t regH()       const { return _regH; }
    uint8_t regL()       const { return _regL; }
    uint8_t regS()       const { return _regS; }

private:
    uint8_t _cs = ENC_CS_PIN, _miso = ENC_MISO_PIN;
    bool _independent = false;
    uint8_t _zeroFrames = 0;
    uint32_t _raw = 0;
    uint8_t  _regH = 0, _regL = 0, _regS = 0;
    bool     _noMag = false, _overSpeed = false, _ok = false;
    uint8_t  _overSpeedFrames = 0;       // 0x05 位3 连续置位计数
    uint32_t _retries = 0, _badFrames = 0, _badTotal = 0, _pcBad = 0;
    int64_t  _contLsb = 0;               // 多圈累计(LSB)
    int32_t  _lastDeltaLsb = 0;
    uint16_t _prevRaw = 0;
    bool     _contInit = false;
    uint32_t _contUs = 0;                // 上次有效帧时间戳(us)
    uint32_t _gapSkips = 0;              // 因采样间隔过长而跳过的差分次数
    uint32_t _lastGapUs = 0;
    ReadFailure _readFailure;
    uint32_t _highRejects = 0, _ffRejects = 0;
};

/* 角度差归一化到 [-180, 180), 处理 0/360 跨界 */
inline float encWrap180(float d)
{
    d = fmodf(d, 360.0f);
    if (d >= 180.0f)  d -= 360.0f;
    if (d < -180.0f)  d += 360.0f;
    return d;
}
