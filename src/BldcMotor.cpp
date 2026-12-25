#include "BldcMotor.h"

BldcMotor motor;

/* ---------- LEDC 兼容层: arduino-esp32 2.x / 3.x ---------- */
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
#define MOTOR_LEDC_NEW_API 1
#else
#define MOTOR_LEDC_NEW_API 0
#endif


bool BldcMotor::pwmInit()
{
#if MOTOR_LEDC_NEW_API
    return ledcAttach(_pwmPin, MOTOR_PWM_FREQ, MOTOR_PWM_RES_BITS);
#else
    if (!ledcSetup(_channel, MOTOR_PWM_FREQ, MOTOR_PWM_RES_BITS)) return false;
    ledcAttachPin(_pwmPin, _channel);
    return true;
#endif
}

void BldcMotor::pwmWrite(uint32_t duty)
{
#if MOTOR_LEDC_NEW_API
    ledcWrite(_pwmPin, duty);
#else
    ledcWrite(_channel, duty);
#endif
}

#if MOTOR_FG_ENABLE
static volatile uint32_t s_fgPulses = 0;
static void IRAM_ATTR fgIsr() { s_fgPulses++; }
#endif

/* ---------- 私有 ---------- */

void BldcMotor::setBrake(bool enable)
{
#if MOTOR_BRAKE_RUN_HIGH
    digitalWrite(_brakePin, enable ? HIGH : LOW);
#else
    digitalWrite(_brakePin, enable ? LOW : HIGH);
#endif
}

void BldcMotor::applyDuty(float speedPct)
{
    if (speedPct < 0.0f)   speedPct = 0.0f;
    if (speedPct > 100.0f) speedPct = 100.0f;

    uint32_t highLevel = (uint32_t)lroundf(speedPct * MOTOR_PWM_MAX_DUTY / 100.0f);
#if MOTOR_PWM_LOGIC_RUN_LOW
    /* 手册: 高电平=停止 -> 低电平占比 = 转速 */
    uint32_t duty = MOTOR_PWM_MAX_DUTY - highLevel;
#else
    uint32_t duty = highLevel;
#endif
    pwmWrite(duty);
}

/* ---------- 公共 ---------- */

bool BldcMotor::begin(int dir, int pwm, int brake, int channel)
{
    _dirPin = dir;
    _pwmPin = pwm;
    _brakePin = brake;
    _channel = channel;
    pinMode(_dirPin, OUTPUT);
    pinMode(_brakePin, OUTPUT);

    setBrake(false);          // 先确保电机不动
    setDirection(false);      // 默认 CW

    if (!pwmInit()) return false;
    applyDuty(0.0f);

#if MOTOR_FG_ENABLE
    pinMode(MOTOR_FG_PIN, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(MOTOR_FG_PIN), fgIsr, RISING);
#endif

    _currentPct   = 0.0f;
    _targetPct    = 0.0f;
    _lastUpdateMs = millis();
    _lastRpmMs    = _lastUpdateMs;
    _began        = true;
    return true;
}

bool BldcMotor::setDirection(bool ccw)
{
    if (isRunning() || _currentPct > 0.0f) return false;   // 运行中严禁换向
#if MOTOR_DIR_CCW_HIGH
    digitalWrite(_dirPin, ccw ? HIGH : LOW);
#else
    digitalWrite(_dirPin, ccw ? LOW : HIGH);
#endif
    return true;
}

void BldcMotor::run(float speedPct)
{
    if (!_began) return;
    if (speedPct < MOTOR_MIN_SPEED_PCT) { stop(true); return; }
    if (speedPct > MOTOR_MAX_SPEED_PCT) speedPct = MOTOR_MAX_SPEED_PCT;

    setBrake(true);
    _targetPct = speedPct;
}

/* 闭环输出用: 不做斜坡, 直接落到占空比
 * 带符号时只取幅值写 PWM, 方向切换由调用方(伺服层)负责,
 * 因为驱动板禁止运行中换向 */
void BldcMotor::applySpeedDirect(float speedPct)
{
    if (!_began) return;

    float mag = fabsf(speedPct);
    if (mag > 100.0f) mag = 100.0f;

    if (mag < 0.5f) {                 // 小于 0.5% 视为停机
        _targetPct  = 0.0f;
        _currentPct = 0.0f;
        applyDuty(0.0f);
        setBrake(false);
        return;
    }

    _targetPct  = mag;
    _currentPct = mag;
    setBrake(true);
    applyDuty(mag);
}

void BldcMotor::stop(bool immediate)
{
    if (immediate) {
        emergencyStop();
    } else {
        _targetPct = 0.0f;      // 交给 update() 走斜坡减速
    }
}

void BldcMotor::applyServoDuty(float speedPct)
{
    if (!_began) return;
    if (!isfinite(speedPct)) { emergencyStop(); return; }
    float mag = fminf(fabsf(speedPct), MOTOR_MAX_SPEED_PCT);
    _targetPct = _currentPct = mag;
    // PWM high commands stop per the interface. Do not additionally pulse
    // the active-low emergency BRAKE on every velocity-PI zero crossing.
    // This does not assume any undocumented coast/regenerative behavior.
    applyDuty(mag);
    setBrake(true);
}

void BldcMotor::emergencyStop()
{
    _targetPct  = 0.0f;
    _currentPct = 0.0f;
    applyDuty(0.0f);
    setBrake(false);
}

void BldcMotor::update()
{
    if (!_began) return;

    uint32_t now = millis();
    if (now - _lastUpdateMs < MOTOR_RAMP_PERIOD_MS) return;
    _lastUpdateMs = now;

    /* 软启动/软停止斜坡 */
    if (_currentPct < _targetPct) {
        _currentPct += MOTOR_RAMP_STEP_PCT;
        if (_currentPct > _targetPct) _currentPct = _targetPct;
    } else if (_currentPct > _targetPct) {
        _currentPct -= MOTOR_RAMP_STEP_PCT;
        if (_currentPct < _targetPct) _currentPct = _targetPct;
    }
    applyDuty(_currentPct);

    /* 斜坡到 0 之后断开使能, 避免长时间通电发热 */
    if (_targetPct <= 0.0f && _currentPct <= 0.0f) setBrake(false);

#if MOTOR_FG_ENABLE
    if (now - _lastRpmMs >= 200) {
        uint32_t pulses = s_fgPulses;      // 32bit 读改写, 近似值足够用
        s_fgPulses = 0;
        float dt = (now - _lastRpmMs) / 1000.0f;
        _lastRpmMs = now;
        _rpm = (pulses / MOTOR_FG_PULSE_PER_REV) / dt * 60.0f;
    }
#endif
}

float BldcMotor::rpm()
{
#if MOTOR_FG_ENABLE
    return _rpm;
#else
    return 0.0f;
#endif
}
