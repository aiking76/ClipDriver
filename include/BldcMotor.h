#pragma once
#include "Common.h"
#include "MotorConfig.h"

/* 无刷驱动板硬件抽象层
 * 只负责: PWM 调速 / 方向 / 使能 / 软启动 / FG 测速
 * 不涉及上层业务, 后续做接口直接调用 run() / stop() 即可 */

class BldcMotor
{
public:
    bool begin(int dir = MOTOR_DIR_PIN, int pwm = MOTOR_PWM_PIN,
               int brake = MOTOR_BRAKE_PIN, int channel = 0);                 // 初始化 GPIO + LEDC, 默认停机
    void update();                // 周期调用(建议 10~20ms): 软启动斜坡 + 输出 + 测速

    void run(float speedPct);     // 设定目标转速百分比 0~100, 内部限幅 + 软启动
    void applySpeedDirect(float speedPct);  // 闭环用: 直接写占空比, 跳过软启动斜坡(可带符号, 负=CCW)
    // Normal servo speed modulation: zero PWM command keeps BRAKE released.
    // Direction remains the caller's responsibility; explicit stop() brakes.
    void applyServoDuty(float speedPct);
    void stop(bool immediate = true);  // 停机: true=直接断使能, false=按斜坡降到 0

    bool setDirection(bool ccw);  // 换向, 仅在停机状态生效; 运行中调用返回 false
    void emergencyStop();         // 立即拉低 BRAKE

    bool  isRunning()  const { return _targetPct > 0.0f; }
    float currentPct() const { return _currentPct; }
    float targetPct()  const { return _targetPct; }
    float rpm();                  // FG 换算转速(rpm), FG 未启用时返回 0

private:
    int _dirPin = MOTOR_DIR_PIN, _pwmPin = MOTOR_PWM_PIN;
    int _brakePin = MOTOR_BRAKE_PIN, _channel = 0;
    bool pwmInit();
    void pwmWrite(uint32_t duty);
    void    applyDuty(float speedPct);
    void    setBrake(bool enable);

    volatile float _currentPct = 0.0f;
    volatile float _targetPct  = 0.0f;

    uint32_t _lastUpdateMs = 0;
    uint32_t _lastRpmMs    = 0;
    float    _rpm          = 0.0f;
    bool     _began        = false;
};

extern BldcMotor motor;
