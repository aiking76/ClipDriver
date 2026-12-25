#include "MotorEncSweep.h"
#include "BldcMotor.h"
#include "AbsEncoder.h"
#include "MotorConfig.h"
#include "EncoderConfig.h"
#include "Shadow90Task.h"

// Motor timing is independent of SPI acquisition and serial printing.
enum Phase { READY, CW, STOP_CW, CCW, STOP_CCW, DIR_ERROR };
static volatile uint8_t motorPhase = READY;
static AbsEncoder enc;
static QueueHandle_t logQueue;
struct Snapshot {
    uint32_t ms, raw, bad, maxGapUs;
    float single, motorDeg, jointDeg;
    uint8_t phase, warn, now;
    uint8_t regH, regL, regS;
    bool haveZero;
    float segmentDeg;
    uint32_t segmentBad, segmentGapUs;
    int32_t delta;
};

static void directionError() {
    motor.stop(true);
    motorPhase = DIR_ERROR;
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}

static void pwmTask(void *) {
    motor.begin();
    vTaskDelay(pdMS_TO_TICKS(SWEEP_STOP_MS));
    for (;;) {
        // Both direction changes occur only after a stopped waiting period.
        if (!motor.setDirection(false)) directionError();
        motor.applySpeedDirect(SWEEP_SPEED_PCT); // Immediately write fixed PWM.
        motorPhase = CW;
        vTaskDelay(pdMS_TO_TICKS(SWEEP_HOLD_MS));
        motor.stop(true);
        motorPhase = STOP_CW;
        vTaskDelay(pdMS_TO_TICKS(SWEEP_STOP_MS));

        if (!motor.setDirection(true)) directionError();
        motor.applySpeedDirect(SWEEP_SPEED_PCT);
        motorPhase = CCW;
        vTaskDelay(pdMS_TO_TICKS(SWEEP_HOLD_MS));
        motor.stop(true);
        motorPhase = STOP_CCW;
        vTaskDelay(pdMS_TO_TICKS(SWEEP_STOP_MS));
    }
}

static void logTask(void *) {
    Snapshot s;
    const char *names[] = {"READY", "CW", "STOP_CW", "CCW", "STOP_CCW", "DIR_ERROR"};
    DbgSerial.printf("[PWM-ANGLE-V2] REPEAT CW %lums -> STOP %lums -> CCW %lums -> STOP. PWM %.1f%% low-active.\n",
        (unsigned long)SWEEP_HOLD_MS, (unsigned long)SWEEP_STOP_MS,
        (unsigned long)SWEEP_HOLD_MS, SWEEP_SPEED_PCT);
    DbgSerial.println("[PWM-ANGLE-V2] SPI warnings NEVER gate PWM. warn: 1=read failed 2=no magnet 4=overspeed. angleValid=0 means unverified.");
    DbgSerial.println("[ENC-HLH] segment=joint movement since this phase began; segBad/segGap=phase read errors/max success gap; dRaw=signed last successful step (0 if read failed).");
    for (;;) {
        if (xQueueReceive(logQueue, &s, portMAX_DELAY) == pdTRUE) {
            bool running = s.phase == CW || s.phase == CCW;
            DbgSerial.printf("%lu %s pwmCmd=%.0f%% BRAKE=%d single=%.2f motor=%+.2f joint=%+.3f bad=%lu maxGap=%luus warn=%02X now=%02X regs=%02X/%02X/%02X angleValid=%u segment=%+.3f segBad=%lu segGap=%luus dRaw=%ld\n",
                (unsigned long)s.ms, names[s.phase], running ? SWEEP_SPEED_PCT : 0.0f,
                digitalRead(MOTOR_BRAKE_PIN), s.single, s.motorDeg, s.jointDeg,
                (unsigned long)s.bad, (unsigned long)s.maxGapUs,
                (unsigned int)s.warn, (unsigned int)s.now,
                (unsigned int)s.regH, (unsigned int)s.regL, (unsigned int)s.regS,
                (unsigned int)(s.haveZero && s.warn == 0), s.segmentDeg,
                (unsigned long)s.segmentBad, (unsigned long)s.segmentGapUs, (long)s.delta);
        }
    }
}

static void sampleTask(void *) {
    enc.begin();
    bool haveZero = false;
    float zero = 0;
    uint8_t warnings = 0;
    uint32_t lastValidUs = 0, maxGapUs = 0, lastPrint = millis();
    uint8_t previousPhase = motorPhase;
    float segmentStart = enc.contDeg();
    uint32_t segmentBadStart = enc.badFrames(), segmentGapUs = 0;
    for (;;) {
        uint8_t phase = motorPhase;
        if (phase != previousPhase) {
            segmentStart = enc.contDeg();
            segmentBadStart = enc.badFrames();
            segmentGapUs = 0;
            previousPhase = phase;
        }
        bool ok = enc.read();
        uint32_t nowUs = micros(), now = millis();
        uint8_t flags = !ok ? 1 : ((!enc.magnetOk() ? 2 : 0) | (enc.overSpeed() ? 4 : 0));
        warnings |= flags;
        if (ok) {
            if (!haveZero) { zero = enc.contDeg(); haveZero = true; }
            if (lastValidUs) {
                uint32_t gap = nowUs - lastValidUs;
                if (gap > maxGapUs) maxGapUs = gap;
                if (gap > segmentGapUs) segmentGapUs = gap;
            }
            lastValidUs = nowUs;
        }
        if (now - lastPrint >= SWEEP_PRINT_MS) {
            float motorDeg = ENC_DIR_SIGN * (enc.contDeg() - zero);
            Snapshot s = {now, enc.raw(), enc.badFrames(), maxGapUs,
                enc.angleDeg(), motorDeg, motorDeg / ENC_GEAR_RATIO,
                phase, warnings, flags, enc.regH(), enc.regL(), enc.regS(), haveZero};
            s.segmentDeg = ENC_DIR_SIGN * (enc.contDeg() - segmentStart) / ENC_GEAR_RATIO;
            s.segmentBad = enc.badFrames() - segmentBadStart;
            s.segmentGapUs = segmentGapUs;
            s.delta = ok ? ENC_DIR_SIGN * enc.lastDeltaLsb() : 0;
            Shadow90Task_Publish(s.jointDeg, ok && haveZero, haveZero && warnings == 0);
            xQueueOverwrite(logQueue, &s);
            lastPrint = now;
        }
        vTaskDelay(1);
    }
}

void MotorEncSweep_Start() {
    logQueue = xQueueCreate(1, sizeof(Snapshot));
    if (!logQueue) { DbgSerial.println("[PWM-ANGLE-V2] Queue allocation failed"); return; }
    if (!Shadow90Task_Start()) {
        DbgSerial.println("[SHADOW90] Diagnostic task creation failed");
        return;
    }
    if (xTaskCreatePinnedToCore(logTask, "AngleLog", 4096, nullptr, 2, nullptr, SWEEP_TASK_CORE) != pdPASS) {
        DbgSerial.println("[PWM-ANGLE-V2] Logger creation failed"); return;
    }
    if (xTaskCreatePinnedToCore(sampleTask, "AngleSample", SWEEP_TASK_STACK, nullptr, SWEEP_TASK_PRIO, nullptr, SWEEP_TASK_CORE) != pdPASS) {
        DbgSerial.println("[PWM-ANGLE-V2] Sampler creation failed"); return;
    }
    if (xTaskCreatePinnedToCore(pwmTask, "PwmRepeat", 4096, nullptr, SWEEP_TASK_PRIO + 1, nullptr, SWEEP_TASK_CORE) != pdPASS)
        DbgSerial.println("[PWM-ANGLE-V2] Motor task creation failed");
}
