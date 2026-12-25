#include "Shadow90Task.h"
#include "Common.h"
#include <math.h>

namespace {
struct Measurement {
    float jointDeg;
    uint32_t timestampMs;
    bool accepted, healthy;
};
QueueHandle_t measurements = nullptr;

// An illustrative P controller, not tuned or validated for this mechanism.
// Its computed output is printed only. There is deliberately no motor handle.
void shadowTask(void *) {
    float origin = 0.0f, relative = 0.0f;
    bool initialized = false, havePrint = false;
    uint32_t lastPrint = 0;
    DbgSerial.println("[SHADOW90] DIAGNOSTIC ONLY. Target=+90deg from first accepted sample. PWM IS NOT APPLIED. Motor remains on its independent timed test.");
    for (;;) {
        Measurement sample;
        if (xQueueReceive(measurements, &sample, pdMS_TO_TICKS(1000)) != pdTRUE) {
            DbgSerial.println("[SHADOW90] No fresh sample. PWM IS NOT APPLIED.");
            continue;
        }
        if (sample.accepted && !initialized && isfinite(sample.jointDeg)) {
            origin = sample.jointDeg;
            initialized = true;
        }
        if (sample.accepted && initialized && isfinite(sample.jointDeg))
            relative = sample.jointDeg - origin;

        uint32_t now = millis();
        if (havePrint && now - lastPrint < 250) continue;
        lastPrint = now;
        havePrint = true;
        if (!initialized) {
            DbgSerial.println("[SHADOW90] Waiting for first accepted angle. PWM IS NOT APPLIED.");
            continue;
        }
        float error = 90.0f - relative;
        float proposed = fmaxf(-25.0f, fminf(25.0f, 0.4f * error));
        bool readingNearTarget = fabsf(error) <= 0.5f;
        if (readingNearTarget) proposed = 0.0f;
        bool usable = sample.accepted && sample.healthy &&
                      isfinite(sample.jointDeg) && now - sample.timestampMs <= 250;
        DbgSerial.printf("[SHADOW90] target=+90.00 rel=%+.2f err=%+.2f demoPwm=%+.1f%% feedbackOK=%u nearByReading=%u OUTPUT_NOT_APPLIED\n",
            relative, error, proposed, (unsigned int)usable,
            (unsigned int)readingNearTarget);
    }
}
}

bool Shadow90Task_Start() {
    if (measurements) return true;
    measurements = xQueueCreate(1, sizeof(Measurement));
    if (!measurements) return false;
    if (xTaskCreatePinnedToCore(shadowTask, "Shadow90", 4096, nullptr, 2, nullptr, 1) != pdPASS) {
        vQueueDelete(measurements);
        measurements = nullptr;
        return false;
    }
    return true;
}

void Shadow90Task_Publish(float jointDeg, bool sampleAccepted, bool feedbackHealthy) {
    if (!measurements) return;
    Measurement sample = {jointDeg, millis(), sampleAccepted, feedbackHealthy};
    xQueueOverwrite(measurements, &sample);
}
