#include "MotorTask.h"
#include "BldcMotor.h"

/* 任务内"边等边更新": 保证 update() 的软启动节奏不被 delay 打断 */
static void holdWithUpdate(uint32_t ms)
{
    uint32_t t0    = millis();
    uint32_t print = t0;

    while (millis() - t0 < ms) {
        motor.update();
        vTaskDelay(pdMS_TO_TICKS(MOTOR_RAMP_PERIOD_MS));

        if (millis() - print >= 500) {
            print = millis();
            DbgSerial.printf("    speed=%.0f%%  rpm=%.0f\n", motor.currentPct(), motor.rpm());
        }
    }
}

static void MotorTask(void *pvParameters)
{
    (void)pvParameters;

    DbgSerial.println("[Motor] 初始化驱动板");
    motor.begin();
    holdWithUpdate(500);           // 上电静置

    for (;;) {
        DbgSerial.println("[Motor] ---- CW 正转 ----");
        motor.setDirection(false);
        DbgSerial.printf("[Motor] 目标 %.0f%%\n", MOTOR_TEST_SPEED_LOW);
        motor.run(MOTOR_TEST_SPEED_LOW);
        holdWithUpdate(MOTOR_TEST_HOLD_MS);

        DbgSerial.printf("[Motor] 目标 %.0f%%\n", MOTOR_TEST_SPEED_HIGH);
        motor.run(MOTOR_TEST_SPEED_HIGH);
        holdWithUpdate(MOTOR_TEST_HOLD_MS);

        DbgSerial.println("[Motor] 停机换向");
        motor.stop(true);
        holdWithUpdate(MOTOR_DIR_SWITCH_DELAY_MS);

        DbgSerial.println("[Motor] ---- CCW 反转 ----");
        motor.setDirection(true);
        DbgSerial.printf("[Motor] 目标 %.0f%%\n", MOTOR_TEST_SPEED_LOW);
        motor.run(MOTOR_TEST_SPEED_LOW);
        holdWithUpdate(MOTOR_TEST_HOLD_MS);

        DbgSerial.printf("[Motor] 目标 %.0f%%\n", MOTOR_TEST_SPEED_HIGH);
        motor.run(MOTOR_TEST_SPEED_HIGH);
        holdWithUpdate(MOTOR_TEST_HOLD_MS);

        DbgSerial.println("[Motor] 停机");
        motor.stop(true);
        holdWithUpdate(MOTOR_TEST_IDLE_MS);

#if !MOTOR_TEST_REPEAT
        DbgSerial.println("[Motor] 单轮测试结束, 任务退出");
        vTaskDelete(NULL);
#endif
    }
}

void MotorTask_Start()
{
    xTaskCreatePinnedToCore(MotorTask, "MotorTask", MOTOR_TASK_STACK, nullptr,
                            MOTOR_TASK_PRIO, nullptr, MOTOR_TASK_CORE);
}
