#include "SimpleServo.h"
#include "BldcMotor.h"
#include "AbsEncoder.h"
#include "EncoderConfig.h"

static AbsEncoder s_enc;
static bool       s_dirCCW = false;      // 电机当前方向

static float jointDeg()
{
    return s_enc.contDeg() / ENC_GEAR_RATIO;
}

/* 边等边采样, 保证 contDeg 连续 */
static void idleWithSample(uint32_t ms)
{
    uint32_t t0 = millis();
    while (millis() - t0 < ms) {
        s_enc.read();
        vTaskDelay(1);
    }
}

/* 换向: 必须停机 -> 等转子停稳 -> 改方向 */
static void switchDirection(bool wantCCW, uint32_t settleMs)
{
    motor.emergencyStop();
    if (settleMs) idleWithSample(settleMs);
    motor.setDirection(wantCCW);
    s_dirCCW = wantCCW;
}

/* 走到 target 并停稳. 返回 true = 收敛到容差, false = 超时/顶死 */
static bool runToTarget(int legNo, float target)
{
    uint32_t moveT0     = millis();
    uint32_t printT0    = millis();
    uint32_t inTolMs    = 0;
    uint32_t pulseT0    = 0;
    uint32_t progressT0 = millis();
    float    lastAbsErr = 1e9f;
    bool     pulseOn    = false;

    for (;;) {
        s_enc.read();
        float joint  = jointDeg();
        float e      = target - joint;
        float absErr = fabsf(e);

        bool needMove = (absErr > SIMPLE_TOL_DEG);

        /* 方向: 误差正负决定该转哪边(允许越过目标后回拉) */
        if (needMove) {
            bool wantCCW = (SIMPLE_CW_JOINT_SIGN > 0) ? (e < 0.0f) : (e > 0.0f);
            if (wantCCW != s_dirCCW) {
                DbgSerial.printf("[SIMPLE] #%d 换向 -> %s (误差 %+.2f)\n",
                                 legNo, wantCCW ? "CCW" : "CW ", e);
                switchDirection(wantCCW, SIMPLE_REVERSE_DELAY_MS);
                moveT0 = millis();
                pulseOn = false;
                continue;
            }
        }

        if (!needMove) {
            if (inTolMs == 0) { inTolMs = millis(); motor.emergencyStop(); }
            if (millis() - inTolMs >= SIMPLE_SETTLE_MS) {
                motor.emergencyStop();
                DbgSerial.printf("[SIMPLE] #%d 到位 %.2f 度 (误差 %+.3f)\n", legNo, joint, e);
                return true;
            }
        } else {
            inTolMs = 0;

            /* 误差 2.5s 不改善 -> 顶到限位, 停 */
            if (absErr < lastAbsErr - 0.02f) {
                lastAbsErr = absErr;
                progressT0 = millis();
            } else if (millis() - progressT0 > 2500) {
                motor.emergencyStop();
                DbgSerial.printf("[SIMPLE] #%d 无进展, 停机 (err=%+.2f)\n", legNo, e);
                return false;
            }

            if (absErr > SIMPLE_APPROACH_DEG) {
                /* 远距离: 连续出力 */
                float duty = SIMPLE_KP_PCT_PER_DEG * absErr;
                if (duty < SIMPLE_MIN_PCT) duty = SIMPLE_MIN_PCT;
                if (duty > SIMPLE_MAX_PCT) duty = SIMPLE_MAX_PCT;
                motor.applySpeedDirect(duty);
                pulseOn = false;
            } else {
                /* 接近: 脉冲点动, 走一点停一下, 给刹车时间 */
                if (!pulseOn) {
                    if (millis() - pulseT0 >= SIMPLE_PULSE_OFF_MS) {
                        motor.applySpeedDirect(SIMPLE_MIN_PCT);
                        pulseOn = true;
                        pulseT0 = millis();
                    } else {
                        motor.emergencyStop();
                    }
                } else if (millis() - pulseT0 >= SIMPLE_PULSE_ON_MS) {
                    motor.emergencyStop();
                    pulseOn = false;
                    pulseT0 = millis();
                }
            }
        }

        if (millis() - printT0 >= SIMPLE_PRINT_MS) {
            printT0 = millis();
            DbgSerial.printf("[SIMPLE] #%d joint=%8.2f err=%+7.2f dir=%s %s\n",
                             legNo, joint, e, s_dirCCW ? "CCW" : "CW ",
                             needMove ? (absErr > SIMPLE_APPROACH_DEG ? "连续" : "点动") : "保持");
        }

        if (millis() - moveT0 > SIMPLE_MOVE_TIMEOUT_MS) {
            motor.emergencyStop();
            DbgSerial.printf("[SIMPLE] #%d 超时 (当前 %.2f, 目标 %.2f)\n", legNo, joint, target);
            return false;
        }

        vTaskDelay(1);                       // ~1kHz
    }
}

static void SimpleServoTask(void *pvParameters)
{
    (void)pvParameters;

    s_enc.begin();
    motor.begin();
    vTaskDelay(pdMS_TO_TICKS(500));

    DbgSerial.println();
    DbgSerial.println("[SIMPLE] 位置闭环往复: 90 度 / 停 1.5s / 反向 90 度");
    DbgSerial.printf("[SIMPLE] 减速比 %.1f:1  KP=%.2f%%/deg  PWM %.0f~%.0f%%  点动 %.0f/%.0fms\n",
                     ENC_GEAR_RATIO, SIMPLE_KP_PCT_PER_DEG, SIMPLE_MIN_PCT, SIMPLE_MAX_PCT,
                     SIMPLE_PULSE_ON_MS, SIMPLE_PULSE_OFF_MS);

    motor.emergencyStop();
    idleWithSample(1000);
    s_enc.resetCont();
    s_enc.read();

    const float cwSign = SIMPLE_CW_JOINT_SIGN;
    s_dirCCW = false;
    motor.setDirection(false);            // 从 CW 起

    for (int legNo = 1;; legNo++) {
        /* 方向按程号定: #1 CW, #2 CCW, #3 CW ... 不沿用上一程末态 */
        bool  legCCW  = (legNo % 2 == 0);
        float legSign = legCCW ? -cwSign : cwSign;
        switchDirection(legCCW, 0);       // 前面已停留 1.5s, 这里直接改向

        float start  = jointDeg();
        float target = start + legSign * SIMPLE_STROKE_DEG;

        DbgSerial.printf("[SIMPLE] #%d 起点 %.2f  目标 %.2f (%s, 位移 %+.0f)\n",
                         legNo, start, target, legCCW ? "CCW" : "CW ",
                         target - start);

        runToTarget(legNo, target);

        idleWithSample(SIMPLE_DWELL_MS);
        switchDirection(!legCCW, 0);      // 把方向拨到下一程需要的那一侧
    }
}

void SimpleServo_Start()
{
    xTaskCreatePinnedToCore(SimpleServoTask, "SimpleServo", SIMPLE_TASK_STACK,
                            nullptr, SIMPLE_TASK_PRIO, nullptr, SIMPLE_TASK_CORE);
}
