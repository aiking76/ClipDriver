#pragma once

// M2 上电持续正转，STOP/S 停止，RUN/P 恢复持续运行，指令以 CR/LF 结束。
// 纯 PWM 测试通道，按底板 M2 插座配置。
constexpr int PWM_ONLY_MOTOR_NUMBER = 2;
constexpr int PWM_ONLY_PWM_PIN = 12;   // 蓝线 PWM
constexpr int PWM_ONLY_DIR_PIN = 11;   // 白线方向
constexpr int PWM_ONLY_BRAKE_PIN = 13; // 绿线 BRK
// 25% 指运行低电平占空比；20kHz 来自 MotorConfig.h。
constexpr float PWM_ONLY_TEST_PCT = 25.0f;

void PwmOnlyTest_Begin();
void PwmOnlyTest_Loop();
