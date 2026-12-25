#pragma once
#include "Common.h"
#include "AbsEncoder.h"
#include "BldcMotor.h"

// Relative output-shaft position P -> velocity PI -> PWM.
// update() keeps sampling during all stop/reversal waits; no blocking delay.
class PositionServo {
public:
    enum State { WAIT_FEEDBACK, TRACK, WAIT_DIRECTION, SETTLING, DONE, FAULT, SERVO_DISABLED };
    void begin(AbsEncoder *enc, BldcMotor *mot);
    void setAxisIndex(uint8_t index) { _axisIndex = index; }
    void setTargetDeg(float deg); // Same startup zero for all legs; DONE can accept the next target.
    void update(bool waitPartner = false, float pathScale = 1.0f, float speedScale = 1.0f);
    // Only called by the control task while all four axes are stationary.
    void restorePosition(float pos);
    void afterStationaryWrite() { _afterWrite = true; }
    void disable();
    void stopMotion(); // 停止运动但保留上电零点，下一条目标指令可继续；不解除故障。
    bool clearFault();   // Recover only while the established position reference is still trusted.
    bool canClearFault() const; // 只读恢复条件；拒绝重试不能覆盖最初故障原因。
    float targetDeg() const { return _target; }
    float posDeg() const { return _pos; }
    float velDps() const { return _vel; }
    float outPct() const { return _out; }
    float refVelDps() const { return _signedVelRef; }
    float velocityError() const { return _velocityError; }
    float piDutyPct() const { return _piDuty; }
    uint32_t outputCuts() const { return _outputCuts; }
    uint32_t sampleGapUs() const { return _sampleGapUs; }
    AbsEncoder::ReadFailure faultReadFailure() const { return _faultRead; }
    bool inPosition() const { return _state == DONE; }
    State state() const { return _state; }
    const char *stateName() const;
    const char *faultReason() const { return _faultReason; }
private:
    uint8_t _axisIndex = 0;
    bool _checkingReverse = false;
    uint32_t _reverseSince = 0;
    float _reversePeak = 0, _reverseSign = 0;
    AbsEncoder *_enc = nullptr;
    BldcMotor *_mot = nullptr;
    State _state = SERVO_DISABLED;
    const char *_faultReason = "none";
    float _target = 0, _pos = 0, _vel = 0, _out = 0;
    float _zeroJoint = 0, _lastJoint = 0, _holdJoint = 0, _integ = 0, _velRef = 0;
    float _wrongWay = 0, _progressPos = 0, _legStartPos = 0;
    float _signedVelRef = 0, _velocityError = 0, _piDuty = 0;
    uint32_t _armedGapSkips = 0, _outputCuts = 0, _sampleGapUs = 0;
    AbsEncoder::ReadFailure _faultRead;
    bool _afterWrite = false;
    bool _sampleInit = false, _dirCCW = false, _pendingCCW = false;
    bool _healthyTiming = false, _settleTiming = false, _stoppedTiming = false;
    bool _inTol = false;                 // 迟滞: 已在容差内
    bool _keepZeroAfterRecover = false;  // 清故障后重新武装时不要重置零点
    bool _hasOrigin = false;
    bool _hasTarget = false; // No motion request until setTargetDeg() is called.
    uint32_t _lastUs = 0, _startMs = 0, _healthyMs = 0, _moveMs = 0;
    uint8_t  _faultPoll = 0;             // FAULT 下的读节流计数
    uint8_t  _badRun = 0;                // 启动校验里连续坏帧计数
    uint16_t _deadRun = 0;               // 连续无有效帧拍数(判断线用)
    uint32_t _directionMs = 0, _settleMs = 0, _stoppedMs = 0, _progressMs = 0;
    void stopOutput();
    void trip(const char *reason);
    void feedbackFault(const char *reason);
};

