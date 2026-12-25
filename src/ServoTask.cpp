#include "ServoTask.h"
#include "MotorConfig.h"
#include "AbsEncoder.h"
#include "BldcMotor.h"
#include "PositionServo.h"
#include "ControlConfig.h"
#include <stdlib.h>
#include <math.h>

#include "AxisPins.h"
#include <SPI.h>
#include <esp_timer.h>

struct Axis {
    AbsEncoder encoder;
    BldcMotor motor;
    PositionServo servo;
    QueueHandle_t commands;
    const char *rx = "none";
    uint32_t count = 0;
    uint8_t status = 0;
    float requested = 0;
};
static Axis channels[axisCount];
static QueueHandle_t telemetry;

struct Command {
    enum Type { TARGET, STOP, RETRY } type;
    float degrees;
};

struct Snapshot {
    uint32_t ms, count, bad, badTotal, gap, raw;
    float pos, target, velocity, duty, requested;
    bool canRetry;
    uint8_t status;
    uint8_t frm[3];                  // 故障那一拍冻结的三帧原始字节 hi1/lo/hi2
    const char *state, *reason, *rx;
};
struct Frame { Snapshot data[axisCount]; };

static bool parseCommand(const char *s, uint8_t *motorOut, float *degOut)
{
    if (strlen(s) < 5) return false;
    if ((s[0] != 'A' && s[0] != 'a') || (s[1] != 'A' && s[1] != 'a')) return false;
    if (s[2] < '0' || s[2] > '9' || s[3] < '0' || s[3] > '9') return false;
    uint8_t motorId = (uint8_t)((s[2] - '0') * 10 + (s[3] - '0'));
    if (motorId < 1 || motorId > 4) return false;
    const char *p = s + 4;
    while (*p == ' ' || *p == '=' || *p == ':') p++;
    if (*p == '\0') return false;
    char *end = nullptr;
    float v = strtof(p, &end);
    if (end == p || !isfinite(v)) return false;
    while (*end == ' ' || *end == '\r' || *end == '\n') end++;
    if (*end != '\0') return false;
    *degOut = v;
    *motorOut = motorId;
    return true;
}


// Discard old slider targets on STOP. A retry only validates feedback, never moves.
static void dispatch(const char *line)
{
    Command cmd = {};
    uint8_t id = 0;
    if (!strcasecmp(line, "STOP")) {
        cmd.type = Command::STOP;
    } else if (!strncasecmp(line, "STOP", 4) || !strncasecmp(line, "RETRY", 5)) {
        bool retry = !strncasecmp(line, "RETRY", 5);
        const char *suffix = line + (retry ? 5 : 4);
        if (strlen(suffix) != 2 || suffix[0] != '0' || suffix[1] < '1' || suffix[1] > '4') return;
        id = suffix[1] - '0';
        cmd.type = retry ? Command::RETRY : Command::STOP;
    } else if (!parseCommand(line, &id, &cmd.degrees) ||
               cmd.degrees < SERVO_TARGET_MIN_DEG || cmd.degrees > SERVO_TARGET_MAX_DEG) {
        return;
    }
    for (uint8_t i = 0; i < axisCount; ++i) {
        if (id && id != i + 1) continue;
        auto queue = channels[i].commands;
        if (cmd.type == Command::STOP) xQueueReset(queue);
        if (xQueueSend(queue, &cmd, 0) != pdTRUE)
            DbgSerial.printf("[RX] axis=%02u queue_full\n", unsigned(i + 1));
    }
}

static void servoRxTask(void *)
{
    char buf[32];
    size_t length = 0;
    bool discard = false;
    for (;;) {
        for (int n = 0; n < 128 && DbgSerial.available(); ++n) {
            int ch = DbgSerial.read();
            if (ch < 0) break;
            if (ch == '\r' || ch == '\n') {
                buf[length] = 0;
                if (length && !discard) dispatch(buf);
                length = 0;
                discard = false;
            } else if (ch < 32 || ch > 126 || length >= sizeof(buf) - 1) {
                discard = true;
            } else if (!discard) {
                buf[length++] = char(ch);
            }
        }
        vTaskDelay(1);
    }
}

static void handleCommand(Axis &axis, const Command &cmd)
{
    auto &servo = axis.servo;
    ++axis.count;
    if (cmd.type == Command::STOP) {
        servo.stopMotion();
        axis.rx = "stopped";
    } else if (cmd.type == Command::RETRY) {
        if (servo.canClearFault()) {
            servo.clearFault();
            servo.stopMotion();
            axis.rx = "revalidating";
        } else axis.rx = "blocked";
    } else {
        axis.requested = cmd.degrees;
        if (servo.state() == PositionServo::FAULT || servo.state() == PositionServo::WAIT_FEEDBACK ||
            servo.state() == PositionServo::SERVO_DISABLED) {
            axis.rx = "blocked";
            return;
        }
        servo.setTargetDeg(cmd.degrees);
        axis.rx = "accepted";
    }
}

// One complete frame per update, so a busy logger cannot starve a particular axis.
static void servoLogTask(void *)
{
    Frame frame;
    for (;;) {
        xQueueReceive(telemetry, &frame, portMAX_DELAY);
        for (uint8_t i = 0; i < axisCount; ++i) {
            const auto &s = frame.data[i];
            DbgSerial.printf("[SERVO] %lu %s axis=%02u pos=%.2f target=%.2f vel=%.2f out=%.1f%% "
                             "reason=%s rx=%s requested=%.2f canRetry=%u cmd=%lu bad=%lu badT=%lu egap=%lu raw=%lu status=%02X "
                             "frm=%02X,%02X,%02X axes=4\n",
                             (unsigned long)s.ms, s.state, unsigned(i+1), s.pos, s.target,
                             s.velocity, s.duty, s.reason, s.rx, s.requested, unsigned(s.canRetry),
                             (unsigned long)s.count, (unsigned long)s.bad, (unsigned long)s.badTotal,
                             (unsigned long)s.gap,
                             (unsigned long)s.raw, unsigned(s.status),
                             unsigned(s.frm[0]), unsigned(s.frm[1]), unsigned(s.frm[2]));
        }
    }
}

static void servoControlTask(void *)
{
    esp_timer_create_args_t timerConfig = {};
    timerConfig.callback = [](void *task) { xTaskNotifyGive(static_cast<TaskHandle_t>(task)); };
    timerConfig.arg = xTaskGetCurrentTaskHandle();
    timerConfig.name = "servoTick";
    esp_timer_handle_t timer;
    if (esp_timer_create(&timerConfig, &timer) != ESP_OK ||
        esp_timer_start_periodic(timer, SERVO_CTRL_PERIOD_US) != ESP_OK) {
        DbgSerial.println("[ERROR] servo timer");
        vTaskDelete(nullptr);
        return;
    }
    uint32_t lastLog = millis();
    for (;;) {
        for (auto &axis : channels) {
            Command cmd;
            if (xQueueReceive(axis.commands, &cmd, 0) == pdTRUE) handleCommand(axis, cmd);
            bool latched = axis.servo.state() == PositionServo::FAULT;
            axis.servo.update();
            if (!latched) axis.status = axis.encoder.regS();
        }
        uint32_t now = millis();
        if (now - lastLog >= 100) {
            Frame frame;
            for (uint8_t i = 0; i < axisCount; ++i) {
                auto &axis = channels[i];
                auto &s = axis.servo;
                auto &enc = axis.encoder;
                const auto fr = s.faultReadFailure();
                frame.data[i] = {now, axis.count, enc.badFrames(), enc.badTotal(),
                    enc.lastGapUs(), enc.raw(),
                    s.posDeg(), s.targetDeg(), s.velDps(), s.outPct(), axis.requested,
                    s.canClearFault(), axis.status,
                    {fr.hi1, fr.lo, fr.hi2},
                    s.stateName(), s.faultReason(), axis.rx};
            }
            xQueueOverwrite(telemetry, &frame);
            lastLog = now;
        }
        // Coalesce late ticks. Never replay missed motion from stale samples.
        if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(5))) {
            for (auto &axis : channels) axis.servo.disable();
        }
    }
}

void ServoTask_Start()
{
    telemetry = xQueueCreate(1, sizeof(Frame));
    if (!telemetry) { DbgSerial.println("[ERROR] telemetry queue"); return; }
#if !ENC_USE_SOFT_SPI
    SPI.begin(ENC_SCK_PIN, axes[0].miso, ENC_MOSI_PIN);
    if (!SPI.bus()) { DbgSerial.println("[ERROR] SPI init"); return; }
    SPI.setDataMode(ENC_SPI_MODE);
#endif
    for (uint8_t i = 0; i < axisCount; ++i) {
        auto &axis = channels[i];
        const auto &pins = axes[i];
        axis.commands = xQueueCreate(8, sizeof(Command));
        if (!axis.commands || !axis.motor.begin(pins.dir, pins.pwm, pins.brake, i)) {
            DbgSerial.printf("[ERROR] M%u init\n", unsigned(i+1));
            return;
        }
        axis.encoder.attach(pins.cs, pins.miso);
        axis.servo.begin(&axis.encoder, &axis.motor);
        /* 屏蔽掉的轴: 直接 SERVO_DISABLED, update() 会在函数开头就 return,
         * 一拍 SPI 都不读。坏轴每拍要啃 12 帧(约 144µs)的重试, 两条坏轴
         * 就吃掉 288µs/ms, 那是健康轴读不到数据的直接原因之一。*/
        if (!(SERVO_AXIS_MASK & (1u << i))) {
            axis.servo.disable();
            DbgSerial.printf("[SERVO] axis=%02u masked off\n", unsigned(i + 1));
        }
    }
    if (xTaskCreatePinnedToCore(servoLogTask, "ServoLog", 4096, nullptr, 2, nullptr, 0) != pdPASS ||
        xTaskCreatePinnedToCore(servoRxTask, "ServoRx", 4096, nullptr, 3, nullptr, 0) != pdPASS ||
        xTaskCreatePinnedToCore(servoControlTask, "Servo", 8192, nullptr, 6, nullptr, MOTOR_TASK_CORE) != pdPASS)
        DbgSerial.println("[ERROR] servo task init");
}
