#include "PositionServo.h"
#include "ControlConfig.h"
#include <math.h>
#include <string.h>

static float clampValue(float value, float low, float high) {
    return fmaxf(low, fminf(high, value));
}
static float approach(float value, float target, float step) {
    return value + clampValue(target - value, -step, step);
}
static_assert(SERVO_CW_ANGLE_SIGN == 1 || SERVO_CW_ANGLE_SIGN == -1, "Invalid CW angle sign");
static_assert(SERVO_OUT_MAX_PCT <= MOTOR_MAX_SPEED_PCT, "Servo exceeds motor PWM limit");
static_assert(1.5f * SERVO_VEL_MAX_DPS < SERVO_MAX_MEASURED_DPS, "Speed fault threshold must exceed commanded speed");
static_assert(SERVO_MAX_SAMPLE_GAP_US * 660.0f * ENC_GEAR_RATIO < 180e6f, "Half turn at rated 110 rpm");

/* trip 关闭时只记原因, 继续算控制; 打开时停机并锁 FAULT */
#if SERVO_TRIPS_ENABLE
#define TRIP_RET(reason) do { trip(reason); return; } while (0)
#else
#define TRIP_RET(reason) do { _faultReason = (reason); } while (0)
#endif

const char *PositionServo::stateName() const {
    const char *names[] = {"WAIT_FEEDBACK", "TRACK", "WAIT_DIRECTION", "SETTLING", "DONE", "FAULT", "SERVO_DISABLED"};
    return names[_state];
}
void PositionServo::stopOutput() {
    _mot->emergencyStop();
    _out = 0;
    _integ = 0;
    _velRef = 0;
    _signedVelRef = _velocityError = _piDuty = 0;
    _wrongWay = 0;
    _checkingReverse = false;
    _progressMs = millis();
    _progressPos = _pos;
}
void PositionServo::trip(const char *reason) {
#if SERVO_TRIPS_ENABLE
    stopOutput();
    _faultReason = reason;
    _state = FAULT;
#else
    /* trip 已关闭: 只记录原因, 不锁死, 本拍不动作 */
    _faultReason = reason;
#endif
}
void PositionServo::feedbackFault(const char *reason) {
    // Invalid feedback must never be bypassed by the optional tuning-trip switch.
    stopOutput();
    _faultReason = reason;
    _state = FAULT;
}
void PositionServo::begin(AbsEncoder *enc, BldcMotor *mot) {
    _enc = enc; _mot = mot;
    _pos = _vel = _target = 0;
    _sampleInit = _healthyTiming = _settleTiming = _stoppedTiming = false;
    _dirCCW = false; // BldcMotor::begin() selects CW.
    _faultReason = "none";
    _startMs = millis();
    _lastUs = micros();
    _keepZeroAfterRecover = false;
    _hasOrigin = false;
    _hasTarget = false;
    _faultRead = AbsEncoder::ReadFailure{};
    _faultPoll = 0;
    _badRun = 0;
    _deadRun = 0;
    _state = WAIT_FEEDBACK;
    stopOutput();
}

// Manual revalidation never resumes the previous motion target.
bool PositionServo::canClearFault() const {
    return _state == FAULT;
}
bool PositionServo::clearFault() {
    if (_state != FAULT) return false;
    stopOutput();
    // 保留原始 reason；是否允许恢复通过 canRetry/rx 单独报告。
    if (!canClearFault()) return false;
    _sampleInit = false;
    _healthyTiming = _settleTiming = _stoppedTiming = false;
    _inTol = false;
    // 采样没断档才敢沿用旧零点; 断过档就必须重建成新的, 否则零点本身是错的。
    _keepZeroAfterRecover = _hasOrigin && _enc && _enc->gapSkips() == _armedGapSkips;
    _faultRead = AbsEncoder::ReadFailure{};
    _faultReason = "fault_cleared";
    _faultPoll = 0;
    _badRun = 0;
    _deadRun = 0;
    _lastUs = micros();
    _startMs = millis();
    _state = WAIT_FEEDBACK;
    return true;
}
void PositionServo::setTargetDeg(float deg) {
    if (_state == FAULT || _state == SERVO_DISABLED) return; // Never clear a latched fault by changing target.
    if (!isfinite(deg)) { feedbackFault("nonfinite_target"); return; }
    // Do not wrap: 90 output degrees requires 26.75 motor revolutions.
    const bool changed = deg != _target;
    _target = deg;
    _hasTarget = true;
    _legStartPos = _pos;
    _inTol = false;
    // 滑条连续给新目标时，每个新目标单独计算运动超时；相同目标不续期。
    if (changed && _state != WAIT_FEEDBACK) _moveMs = millis();
    if (_state == DONE) {
        stopOutput();
        _settleTiming = _stoppedTiming = false;
        _moveMs = millis();
        _state = TRACK;
    }
}
void PositionServo::restorePosition(float pos) {
    if (_state != DONE) return;
    _zeroJoint = _lastJoint - pos;
    _pos = _target = _legStartPos = _progressPos = pos;
    _vel = 0;
    _hasTarget = false;
}
void PositionServo::disable() {
    if (_mot) stopOutput();
    _state = SERVO_DISABLED;
}
void PositionServo::stopMotion() {
    if (_mot) stopOutput();
    // 故障时电机已经停止。STOP 不得把故障发生时的目标改为当前位置，
    // 否则 target/err 会归零，掩盖真正未完成的运动。
    if (_state == FAULT || _state == SERVO_DISABLED) return;
    _target = _pos;
    _hasTarget = false;
    _inTol = false;
    _settleTiming = _stoppedTiming = false;
    // 保留启动检查/故障状态；STOP 不能伪造有效反馈或清除故障。
    if (_state != FAULT && _state != SERVO_DISABLED && _state != WAIT_FEEDBACK)
        _state = DONE;
}
void PositionServo::update(bool waitPartner, float pathScale, float speedScale) {
    if (_state == SERVO_DISABLED) return;
    uint32_t nowMs = millis();
    /* FAULT 已锁死的轴不再每拍读编码器: 读失败的轴每拍要占掉
     * (1+ENC_RETRY_MAX)×3 帧 SPI, 多条同时坏就会把 1kHz 环顶过 1ms,
     * 把健康的轴拖成 sample_gap。降到每 SERVO_FAULT_POLL_DIV 拍读一次。*/
    if (_state == FAULT) {
        if (++_faultPoll < SERVO_FAULT_POLL_DIV) {
            _mot->emergencyStop();
            return;
        }
        _faultPoll = 0;
    }
    const bool tracking = _state != WAIT_FEEDBACK && _state != FAULT;
    // Flash may stall both cores. Only the stationary write can extend one
    // sample, and even then a displacement over 0.05 degree is rejected.
    const bool afterWrite = _afterWrite;
    _afterWrite = false;
    const uint32_t gapLimit = afterWrite ? 150000U : SERVO_MAX_SAMPLE_GAP_US;
    bool ok = tracking ? _enc->read(SERVO_MAX_MEASURED_DPS, gapLimit)
                       : _enc->read();
    // Confirm a suspect angle with a fresh SPI read before handling a missed tick.
    // read() retains its last accepted unwrap reference on rejection.
    if (tracking && !afterWrite && !ok && _enc->readFailure().code == 16)
        ok = _enc->read(SERVO_MAX_MEASURED_DPS, SERVO_MAX_SAMPLE_GAP_US);
    uint32_t nowUs = micros();
#if SERVO_TRIP_ON_OVERSPEED
    bool healthy = ok && _enc->magnetOk() && !_enc->overSpeed();
#else
    bool healthy = ok && _enc->magnetOk();
#endif
    uint32_t gapUs = nowUs - _lastUs;
    /* 每拍都刷新时间戳: 否则反馈不健康时 gapUs 会无限增长,
     * 使 WAIT_FEEDBACK 的静止判据永远不成立 -> startup_feedback_timeout 锁死 */
    if (tracking) {
        // Keep the last accepted timestamp and PWM through one missed update.
        if (!ok) {
            if (++_badRun == 1 && gapUs <= SERVO_MAX_SAMPLE_GAP_US) return;
        } else {
            _badRun = 0;
            gapUs = _enc->lastGapUs();
        }
    }
    _lastUs = nowUs;
    float dt = (afterWrite ? SERVO_CTRL_PERIOD_US : gapUs) * 1e-6f;
    float joint = ENC_DIR_SIGN * _enc->jointContDeg();

    // Fault is latched; a new target cannot restart it.
    if (_state == FAULT) {
        _mot->emergencyStop();
        return;
    }
    _sampleGapUs = gapUs;

    if (_state == WAIT_FEEDBACK) {
        /* 校验期间把"卡在哪一步"写进 reason, 否则界面一片空白,
         * 只能靠猜 —— 之前 E2 停在"校验反馈中"就完全看不出原因。*/
        _faultReason = "wait_frames";
        if (_keepZeroAfterRecover && _enc->gapSkips() != _armedGapSkips) {
            feedbackFault("position_reference_lost"); return;
        }
#if SERVO_TRIPS_ENABLE
        /* 启动校验阶段电机的输出一直是 0 (全程只 return, 不下发占空比),
         * 反馈不干净没有任何危险, 所以这里不再把整轴锁进 FAULT:
         * 凑不满 READY_MS 就重新计时继续等, 抖动的编码器也能自己缓过来。*/
        if (nowMs - _startMs >= SERVO_READY_TIMEOUT_MS) _startMs = nowMs;
#endif
        if (!healthy || !isfinite(joint)) {
            // 容忍零星坏帧: 连续 SERVO_READY_BAD_RUN 拍都坏才清零重来
            if (++_badRun >= SERVO_READY_BAD_RUN) {
                _badRun = 0;
                _healthyTiming = false;
                _sampleInit = false;
            }
            /* 连续 2 秒一个好帧都没有 -> 不是噪声, 是断线/没供电/CS 没选中。
             * 照实报出来, 否则界面只会停在"校验反馈中", 看起来一切正常
             * (实测 E2 那一路 bad=37855 却什么提示都没有)。*/
            if (_deadRun < 0xFFFF) ++_deadRun;
            _faultReason = "wait_frames";
            if (_deadRun >= SERVO_DEAD_FRAMES) { feedbackFault("encoder_read_failed"); return; }
            return; // Motor is stopped throughout startup validation.
        }
        _badRun = 0;
        _deadRun = 0;
        if (!_sampleInit) {
            _lastJoint = joint; _sampleInit = true;
            _healthyMs = nowMs; _healthyTiming = true;
            return;
        }
        /* 静止判据改成"相邻有效帧的角度增量", 不再除以 dt:
         * 原来的 |Δ|/dt 会被采样抖动放大 (dt 从 1ms 掉到 0.6ms, 同样大小的
         * 噪声算出来的"速度"就翻倍), 还会被 gapUs>2ms 一票否决, 于是一颗
         * 能正常读数的编码器也可能永远凑不满连续 1 秒。这里只看轴真的转没转。*/
        bool stationary = gapUs > 0 && gapUs <= SERVO_READY_MAX_GAP_US &&
            fabsf(joint - _lastJoint) <= SERVO_READY_STEP_DEG;
        _lastJoint = joint;
        _faultReason = "wait_moving";
        if (!stationary) { _healthyTiming = false; return; }
        _faultReason = "wait_ready";
        if (!_healthyTiming) { _healthyMs = nowMs; _healthyTiming = true; _holdJoint = joint; }
        // 1 秒窗口内不许跑开: 挡住"每帧只挪一点点"的缓慢下滑(负载带着轴溜)
        if (fabsf(joint - _holdJoint) > SERVO_READY_HOLD_DEG) {
            _healthyTiming = false;
            _faultReason = "wait_drift";
            return;
        }
        if (nowMs - _healthyMs >= SERVO_READY_MS) {
            if (_keepZeroAfterRecover) {
                _keepZeroAfterRecover = false;      // 清故障恢复: 保留原零点
                _pos = joint - _zeroJoint;
            } else {
                _zeroJoint = joint; _pos = 0;
            }
            _vel = 0;
            _hasOrigin = true;
            _armedGapSkips = _enc->gapSkips();
            _legStartPos = _pos;
            _moveMs = _progressMs = nowMs; _progressPos = _pos;
            _state = _hasTarget ? TRACK : DONE;
        }
        return;
    }
    // No stale or warning-marked angle is used to calculate a motor command.
    if (!ok) {
        _faultRead = _enc->readFailure(); // Freeze the rejected frame at this fault.
        feedbackFault(_faultRead.code == 16 ? "angle_jump" :
                      _faultRead.code == 8 ? "encoder_no_magnet" : "encoder_read_failed");
        return;
    }
    if (!_enc->magnetOk()) { feedbackFault("encoder_no_magnet"); return; }
#if SERVO_TRIP_ON_OVERSPEED
    // Over_Speed 是芯片状态位, 不是测量无效。默认只当告警(状态字节在日志 status= 里能看)。
    if (_enc->overSpeed()) { feedbackFault("encoder_overspeed"); return; }
#endif
    if (!isfinite(joint)) { feedbackFault("nonfinite_feedback"); return; }
    // read() can succeed after discarding motion across a long gap.
    // Such a position has lost information and must not drive this loop.
    if (_enc->gapSkips() != _armedGapSkips) { feedbackFault("encoder_position_gap"); return; }
    if (!gapUs || gapUs > gapLimit) { feedbackFault("sample_gap"); return; }
    float delta = joint - _lastJoint;
    if (afterWrite && fabsf(delta) > 0.05f) { feedbackFault("reference_shift"); return; }
    if (fabsf(delta) > SERVO_MAX_STEP_DEG) { feedbackFault("angle_jump"); return; }
    _lastJoint = joint;
    _pos = joint - _zeroJoint;
    float measured = delta / dt;
    if (fabsf(measured) > SERVO_MAX_MEASURED_DPS) { feedbackFault("measured_speed_limit"); return; }
    float alpha = clampValue(2.0f * (float)M_PI * SERVO_VEL_LPF_HZ * dt, 0, 1);
    _vel += alpha * (measured - _vel);
    // Keep timestamps, velocity and health checks live during endpoint dwell.
    // Only an explicit setTargetDeg() starts the next leg.
    if (_state == DONE) { _mot->emergencyStop(); return; }
    // At an endpoint cut drive even if momentum carried the shaft past
    // the target. A later inward command is still allowed.
    const float limit = servoLimitDeg[_axisIndex];
    if ((_pos >= limit && _target >= limit) || (_pos <= -limit && _target <= -limit)) {
        stopMotion();
        return;
    }
    if (_checkingReverse) {
        // M1 only: brake first, then distinguish a transient from real reverse travel.
        if (nowMs - _reverseSince < 25) return;
        _checkingReverse = false;
        if ((_reversePeak - _pos)*_reverseSign > SERVO_WRONG_WAY_DEG) {
            feedbackFault("feedback_direction_wrong");
            return;
        }
    }
    if (nowMs - _moveMs >= SERVO_TEST_TIMEOUT_MS)   TRIP_RET("move_timeout");
    float lowerTravel = fminf(_legStartPos, _target) - SERVO_TRAVEL_MARGIN_DEG;
    float upperTravel = fmaxf(_legStartPos, _target) + SERVO_TRAVEL_MARGIN_DEG;
    if (_pos < lowerTravel || _pos > upperTravel)   TRIP_RET("travel_limit");
    float error = _target - _pos;

    if (_state == WAIT_DIRECTION) {
        // Output was stopped on entry. Continue acquiring position while waiting.
        if (nowMs - _directionMs >= SERVO_REVERSE_TIMEOUT_MS) TRIP_RET("direction_stop_timeout");
        if (fabsf(_vel) <= SERVO_STOP_VEL_DPS) {
            if (!_stoppedTiming) { _stoppedTiming = true; _stoppedMs = nowMs; }
        } else _stoppedTiming = false;
        if (nowMs - _directionMs >= SERVO_REVERSE_DELAY_MS && _stoppedTiming && nowMs - _stoppedMs >= 100) {
            if (!_mot->setDirection(_pendingCCW)) {
#if SERVO_TRIPS_ENABLE
                trip("direction_rejected"); return;
#else
                return;                  // 电机仍在转, 本拍不动, 下拍重试
#endif
            }
            _dirCCW = _pendingCCW;
            _state = TRACK;
        }
        return;
    }
    if (_inTol) {
        if (fabsf(error) > SERVO_POS_HYST_DEG) _inTol = false;     // 涨出迟滞才重新出力
    } else if (fabsf(error) <= SERVO_POS_TOL_DEG) {
        _inTol = true;
    }
    if (_inTol) {
        if (_state != SETTLING) { stopOutput(); _state = SETTLING; _settleTiming = false; }
        if (fabsf(_vel) <= SERVO_STOP_VEL_DPS) {
            if (!_settleTiming) { _settleTiming = true; _settleMs = nowMs; }
            if (nowMs - _settleMs >= SERVO_SETTLE_MS) _state = DONE;
        } else _settleTiming = false;
        return;
    }
    if (_state == SETTLING) { _state = TRACK; _settleTiming = false; }
    float sign = error > 0 ? 1.0f : -1.0f;
    bool wantCCW = (sign != SERVO_CW_ANGLE_SIGN);
    if (wantCCW != _dirCCW) {
        stopOutput();
        _pendingCCW = wantCCW; _directionMs = nowMs; _stoppedTiming = false;
        _state = WAIT_DIRECTION;
        return;
    }
    // 先让两路都完成换向，再允许输出。等待时仍持续采样。
    if (waitPartner) { stopOutput(); return; }
    if (fabsf(_out) >= SERVO_MIN_PCT) {
        _wrongWay = fmaxf(0.0f, _wrongWay - delta * sign);
        if (_wrongWay > SERVO_WRONG_WAY_DEG) {
            if (_axisIndex == 0) {
                _reversePeak = _pos + sign * _wrongWay;
                _reverseSign = sign;
                stopOutput();
                _reverseSince = nowMs;
                _checkingReverse = true;
                return;
            }
            TRIP_RET("feedback_direction_wrong");
        }
        if (fabsf(_pos - _progressPos) >= SERVO_STALL_PROGRESS_DEG) {
            _progressMs = nowMs; _progressPos = _pos;
        } else if (nowMs - _progressMs >= SERVO_STALL_MS) TRIP_RET("no_position_progress");
    } else { _progressMs = nowMs; _progressPos = _pos; }

    float desiredVel = speedScale * fminf(SERVO_VEL_MAX_DPS * pathScale, SERVO_KP_POS * fabsf(error));
    _velRef = approach(_velRef, desiredVel, SERVO_ACCEL_DPS2 * pathScale * dt);
    float velocityError = _velRef - sign * _vel;
    _signedVelRef = sign * _velRef;
    _velocityError = velocityError;
    float nextIntegral = clampValue(_integ + SERVO_KI_VEL * velocityError * dt, 0, SERVO_INT_MAX_PCT);
    float candidate = SERVO_KP_VEL * velocityError + nextIntegral;
    if (!((candidate > SERVO_OUT_MAX_PCT && velocityError > 0) || (candidate < 0 && velocityError < 0)))
        _integ = nextIntegral;
    _piDuty = SERVO_KP_VEL * velocityError + _integ;
    float duty = clampValue(_piDuty, 0, SERVO_OUT_MAX_PCT);
    if (_velRef > 0.5f && fabsf(_vel) < 0.5f && duty > 0) duty = fmaxf(duty, SERVO_MIN_PCT);
    duty = approach(fabsf(_out), duty, SERVO_DUTY_SLEW_PCT_S * dt);
    if (fabsf(_out) >= 0.5f && duty < 0.5f) ++_outputCuts;
    _out = sign * duty;
    _mot->applyServoDuty(duty); // Speed modulation; explicit stopOutput() still applies BRAKE.
}

