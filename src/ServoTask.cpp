#include "ServoTask.h"
#include "Radio.h"
#include "MotorConfig.h"
#include "AbsEncoder.h"
#include "BldcMotor.h"
#include "PositionServo.h"
#include "ControlConfig.h"
#include <stdlib.h>
#include <math.h>

#include "AxisPins.h"
#include <SPI.h>
#include <Preferences.h>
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
static QueueHandle_t telemetry, jawQueue, referenceQueue, jogQueue;
static QueueHandle_t speedQueue;
static int speedPct = 100;  // owned by servoControlTask, reset at boot
static char heldKey;
static uint32_t lastJog;
enum RefCmd : uint8_t { MARK, HOME };
static bool returning = false;
static uint32_t returningMs;
static bool inRange(int i, float value) {
    return isfinite(value) && fabsf(value) <= servoLimitDeg[i];
}

// One NVS blob commits all four axes together. Keep the last resting position,
// never a requested target. raw[] is no longer checked at boot, kept so the
// blob stays the same size as records already stored in flash.
struct Rest {
    uint32_t version;
    float pos[4];
    uint16_t raw[4];
    uint8_t marked, moving;
};
static Preferences prefs;
static Rest rest = {};
static bool bootChecked, dirty, marked, uncertain, storageOK;
static uint32_t quietSince;
static const char *refState() {
    if (!storageOK) return "error";
    if (!bootChecked) return "boot";
    if (uncertain) return "lost";
    if (dirty) return marked ? "saving" : "temporary";
    return marked ? "saved" : "unset";
}
static bool quiet() {
    for (auto &a : channels)
        if (!a.servo.inPosition() || fabsf(a.servo.velDps()) > 0.25f ||
            a.encoder.badFrames() || !a.encoder.magnetOk()) return false;
    return true;
}
static bool storeRest(bool moving, bool zero = false) {
    Rest next = {1};
    next.moving = moving;
    next.marked = marked || zero;
    for (int i=0; i<4; ++i) {
        next.pos[i] = zero ? 0 : channels[i].servo.posDeg();
        next.raw[i] = channels[i].encoder.raw();
    }
    storageOK = prefs.putBytes("rest", &next, sizeof(next)) == sizeof(next);
    for (auto &a : channels) a.servo.afterStationaryWrite();
    if (!storageOK) return false;
    rest = next;
    dirty = moving;
    quietSince = 0;
    return true;
}
static bool allowMotion() {
    if (!bootChecked || !storageOK) return false;
    if (dirty) return true;
    return quiet() && storeRest(true);
}
// 上电不做角度核对，也不等全部轴同时就绪：每个轴完成自己的启动校验进入 DONE 后，
// 直接套用上次保存的静止位置。某一轴卡住或故障只影响它自己，不再让整机停在 boot。
static bool bootApplied[4];
static void verifyBoot() {
    if (!storageOK) return;
    if (!bootChecked) {
        bootChecked = true;
        if (!rest.version) {
            // Temporary coordinates only. A first boot is never a mechanical mark.
            if (!uncertain) storeRest(false);
            return;
        }
        // 掉电时是否在运动都不再作为判据：轴基本不动，上电一律沿用保存位置。
        uncertain = uncertain || rest.version != 1;
        if (uncertain) return;
        marked = rest.marked;
    }
    if (uncertain || rest.version != 1) return;
    for (int i=0; i<4; ++i) {
        if (bootApplied[i] || !channels[i].servo.inPosition()) continue;
        channels[i].servo.restorePosition(rest.pos[i]);
        bootApplied[i] = true;
    }
}

struct Command {
    enum Type { TARGET, STOP, RETRY } type;
    float degrees;
};

// JAW G Y：一次性输出轴增量，单位度。仅供脱开器械的台架标定。
struct JawStep { float g, y; };
struct JawMotion {
    bool active, preparing;
    float start[2], ratio[2];
};
static JawMotion jaw;
static constexpr float jawSkewLimit = 1.0f;  // 台架轨迹偏差阈值，非力矩限制

struct Snapshot {
    bool linked, homing;
    const char *reference;
    uint32_t ms, count, bad, badTotal, gap, raw;
    float pos, target, velocity, duty, requested;
    bool canRetry;
    uint8_t status;
    uint8_t frm[3];                  // 故障那一拍冻结的三帧原始字节 hi1/lo/hi2
    const char *state, *reason, *rx;
};
struct Frame { int speed; Snapshot data[axisCount]; };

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
    // Speed alone never starts a move or refreshes the HOLD timeout.
    if (!strncmp(line,"SPEED ",6)) {
        char *end;
        long value = strtol(line+6,&end,10);
        if (!*end && value>=25 && value<=250) {
            int pct = int(value);
            xQueueOverwrite(speedQueue,&pct);
        }
        return;
    }
    // HOLD only extends an already accepted step. STOP cancels pending repeats.
    if (!strncmp(line,"HOLD ",5) && strlen(line)==6 && strchr("12wsadqe",line[5])) {
        xQueueOverwrite(jogQueue,line+5);
        return;
    }
    xQueueReset(jogQueue);
    if (!strcmp(line, "MARKZERO") || !strcmp(line, "HOME")) {
        RefCmd action = !strcmp(line, "HOME") ? HOME : MARK;
        xQueueOverwrite(referenceQueue, &action);
        return;
    }
    if (!strncmp(line, "JAW ", 4)) {
        char *end;
        JawStep step;
        step.g = strtof(line + 4, &end);
        if (end == line + 4 || *end != ' ') return;
        const char *second = end + 1;
        step.y = strtof(second, &end);
        if (end == second || *end || !isfinite(step.g) || !isfinite(step.y)) return;
        float span = fabsf(step.g) + fabsf(step.y);
        if (span >= 0.5f && span <= 5.001f) xQueueOverwrite(jawQueue, &step);
        return;
    }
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
               !inRange(id-1,cmd.degrees)) {
        return;
    }
    if (!id || id >= 3) xQueueReset(jawQueue);
    xQueueReset(referenceQueue);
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

static void stopJaw(const char *reason)
{
    if (returning) {
        channels[0].servo.stopMotion();
        channels[1].servo.stopMotion();
        returning = false;
    }
    jaw.active = false;
    xQueueReset(jawQueue);
    for (int i : {2,3}) {
        channels[i].servo.stopMotion();
        channels[i].rx = reason;
    }
}

static void beginJaw(JawStep step, bool home=false)
{
    const float delta[] = {home ? -channels[2].servo.posDeg() : step.g + step.y,
                           home ? -channels[3].servo.posDeg() : step.g - step.y};
    const float span = fmaxf(fabsf(delta[0]), fabsf(delta[1]));
    for (int j = 0; j < 2; ++j) {
        auto &s = channels[j+2].servo;
        jaw.start[j] = s.posDeg();
        if (!inRange(j+2,jaw.start[j] + delta[j])) return; // 两侧都不动
        if (!s.inPosition() || fabsf(s.velDps()) > SERVO_STOP_VEL_DPS) {
            channels[2].rx = channels[3].rx = "jaw_blocked";
            return;
        }
    }
    if (!allowMotion()) return;
    jaw.active = jaw.preparing = true;
    for (int j = 0; j < 2; ++j) {
        jaw.ratio[j] = span > 0 ? delta[j] / span : 0;
        handleCommand(channels[j+2], {Command::TARGET, jaw.start[j] + delta[j]});
    }
}

static void checkJaw()
{
    auto &a = channels[2].servo;
    auto &b = channels[3].servo;
    for (auto *s : {&a, &b}) {
        if (s->state() == PositionServo::FAULT || s->state() == PositionServo::SERVO_DISABLED) {
            stopJaw("jaw_fault");
            return;
        }
    }
    // 在共同直线路径上，两路位移应与指令增量成比例。零行程也无需做除法。
    float skew = (a.posDeg()-jaw.start[0])*jaw.ratio[1] -
                 (b.posDeg()-jaw.start[1])*jaw.ratio[0];
    if (fabsf(skew) > jawSkewLimit) stopJaw("jaw_skew");
    else if (a.inPosition() && b.inPosition()) jaw.active = false;
    else jaw.preparing = a.state()==PositionServo::WAIT_DIRECTION ||
                         b.state()==PositionServo::WAIT_DIRECTION;
}

static int jogAxis(char key) {
    return key=='1'||key=='2' ? 0 : key=='w'||key=='s' ? 1 : 2;
}

static void endJog() {
    int i = jogAxis(heldKey);
    heldKey = 0;
    if (i==2) stopJaw("stopped");
    else handleCommand(channels[i],{Command::STOP,0});
}

// One heartbeat moves the reference forward by up to 8 degrees (x speed).
// Bound the lead so a long press can reach full speed without running away.
// Do not reset the jaw path origin.
static void extendJog(char key) {
    const int first=jogAxis(key);
    const int count=first==2 ? 2 : 1;
    if (returning || (heldKey && key!=heldKey) || (first==2 && !jaw.active)) return;
    if (!allowMotion()) return;
    float sign=strchr("1waq",key) ? 1.f : -1.f;
    float dirs[]={sign, (key=='a'||key=='d') ? -sign : sign};
    float step=8.f * speedPct / 100.f;
    for (int j=0;j<count;++j) {
        auto &axis=channels[first+j];
        auto &s=axis.servo;
        auto st=s.state();
        if (st!=PositionServo::TRACK && st!=PositionServo::WAIT_DIRECTION &&
            st!=PositionServo::SETTLING && st!=PositionServo::DONE) return;
        if (first==2 && fabsf(jaw.ratio[j]-dirs[j])>.001f) return;
        float lead=dirs[j]*(s.targetDeg()-s.posDeg());
        if (lead < -.4f) return;
        step=fminf(step, fminf(30.f-lead,servoLimitDeg[first+j]-dirs[j]*s.targetDeg()));
    }
    heldKey=key;
    lastJog=millis();
    if (step<.01f) return;
    for (int j=0;j<count;++j) {
        auto &axis=channels[first+j];
        handleCommand(axis,{Command::TARGET,axis.servo.targetDeg()+dirs[j]*step});
    }
}

static void referenceCommand(RefCmd cmd) {
    if (!bootChecked || !quiet() || !storageOK || returning || jaw.active) return;
    if (cmd == MARK) {
        if (!storeRest(false,true)) return;
        marked = true;
        uncertain = false;
        for (auto &a : channels) {
            a.servo.restorePosition(0);
            a.requested = 0;
            a.rx = "marked";
            ++a.count;
        }
    } else if (marked && !uncertain && allowMotion()) {
        beginJaw({},true);
        if (!jaw.active) return;
        returning = true;
        returningMs = millis();
        for (int i=0;i<2;++i) handleCommand(channels[i],{Command::TARGET,0});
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
            char line[384];
            snprintf(line,sizeof line,"[SERVO] %lu %s axis=%02u pos=%.2f target=%.2f vel=%.2f out=%.1f%% "
                             "reason=%s rx=%s requested=%.2f canRetry=%u cmd=%lu bad=%lu badT=%lu egap=%lu raw=%lu status=%02X "
                             "frm=%02X,%02X,%02X axes=4 jaw=%u ref=%s home=%u jog=1 speed=%d\n",
                             (unsigned long)s.ms, s.state, unsigned(i+1), s.pos, s.target,
                             s.velocity, s.duty, s.reason, s.rx, s.requested, unsigned(s.canRetry),
                             (unsigned long)s.count, (unsigned long)s.bad, (unsigned long)s.badTotal,
                             (unsigned long)s.gap,
                             (unsigned long)s.raw, unsigned(s.status),
                             unsigned(s.frm[0]), unsigned(s.frm[1]), unsigned(s.frm[2]), unsigned(s.linked), s.reference, unsigned(s.homing), frame.speed);
#if CLIP_BLE
            radioLog(line);
#endif
            DbgSerial.print(line);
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
        // 同一拍先处理命令，再采样控制。独立调试与联动不可同时接管 M3/M4。
        verifyBoot();
#if CLIP_BLE
        char line[32];
        int status=radioPoll(line);
        if (status<0) {
            heldKey=0;
            xQueueReset(referenceQueue);
            xQueueReset(speedQueue);
            xQueueReset(jogQueue);
            stopJaw("link_lost");
            for (auto &axis : channels) {
                xQueueReset(axis.commands);
                axis.servo.stopMotion();
                axis.rx="link_lost";
            }
        } else if (status>0) dispatch(line);
#endif
        xQueueReceive(speedQueue,&speedPct,0);
        RefCmd action;
        bool hasRef = xQueueReceive(referenceQueue,&action,0) == pdTRUE;
        JawStep step;
        bool pending = xQueueReceive(jawQueue, &step, 0) == pdTRUE;
        char repeat = 0;
        xQueueReceive(jogQueue,&repeat,0);
        if (heldKey && millis()-lastJog>350) { endJog(); repeat=0; }
        if (heldKey && (hasRef || pending)) endJog();
        const bool wasLinked = jaw.active;
        const bool wasReturning = returning;
        if (returning) pending = false;
        for (int i=0; i<axisCount; ++i) {
            Command cmd;
            if (xQueueReceive(channels[i].commands, &cmd, 0) != pdTRUE) continue;
            hasRef = false;
            repeat = 0;
            if (heldKey && (i==jogAxis(heldKey) || (i==3 && jogAxis(heldKey)==2))) {
                endJog();
            }
            if (wasReturning) {
                if (cmd.type == Command::STOP) stopJaw("stopped");
                continue;
            }
            if (cmd.type == Command::RETRY && channels[i].servo.canClearFault()) {
                marked = false;
                uncertain = true;
            }
            if (i >= 2) {
                pending = false;
                if (wasLinked) {
                    if (cmd.type == Command::STOP) stopJaw("stopped");
                    continue;
                }
            }
            if (cmd.type == Command::TARGET && !allowMotion()) {
                channels[i].rx = "blocked";
                continue;
            }
            handleCommand(channels[i], cmd);
        }
        if (hasRef && !pending) referenceCommand(action);
        else if (pending && !jaw.active) beginJaw(step);
        else if (repeat) extendJog(repeat);
        const float scale = (returning && speedPct>100 ? 100 : speedPct) / 100.f;
        for (int i=0; i<axisCount; ++i) {
            auto &axis = channels[i];
            bool latched = axis.servo.state() == PositionServo::FAULT;
            if (i >= 2 && jaw.active) {
                axis.servo.update(jaw.preparing, fabsf(jaw.ratio[i-2]), scale);
                if (axis.servo.state() == PositionServo::FAULT) stopJaw("jaw_fault");
            } else axis.servo.update(false, 1.f, scale);
            if (!latched) axis.status = axis.encoder.regS();
        }
        if (jaw.active) checkJaw();
        if (heldKey) {
            int i=jogAxis(heldKey);
            auto state=channels[i].servo.state();
            if ((i==2 && !jaw.active) || (i<2 && (state==PositionServo::DONE ||
                state==PositionServo::FAULT || state==PositionServo::SERVO_DISABLED))) heldKey=0;
        }
        if (returning) {
            for (auto &a : channels)
                if (a.servo.state()==PositionServo::FAULT || a.servo.state()==PositionServo::SERVO_DISABLED)
                    stopJaw("home_fault");
            // 回零结束只看本轴是否到位或无法驱动，不再要求 quiet() 全轴就绪：
            // 任一轴编码器 WAIT_FEEDBACK/坏帧会让 quiet() 永远为假，把 returning 永久卡住。
            if (returning && !jaw.active) {
                bool settled = true;
                for (int i=0;i<2;++i) {
                    auto st = channels[i].servo.state();
                    if (channels[i].servo.inPosition()) continue;
                    if (st==PositionServo::FAULT || st==PositionServo::WAIT_FEEDBACK ||
                        st==PositionServo::SERVO_DISABLED) continue;
                    settled = false;
                    break;
                }
                if (settled) returning = false;
                else if (millis()-returningMs >= SERVO_HOME_TIMEOUT_MS) stopJaw("home_timeout");
            }
        }
        uint32_t now = millis();
        if (dirty && storageOK && !uncertain && !returning && !jaw.active && quiet()) {
            if (!quietSince) quietSince = now;
            if (now - quietSince >= 500) storeRest(false);
        } else quietSince = 0;
        if (now - lastLog >= 100) {
            Frame frame;
            for (uint8_t i = 0; i < axisCount; ++i) {
                auto &axis = channels[i];
                auto &s = axis.servo;
                auto &enc = axis.encoder;
                const auto fr = s.faultReadFailure();
                frame.data[i] = {jaw.active, returning, refState(), now, axis.count, enc.badFrames(), enc.badTotal(),
                    enc.lastGapUs(), enc.raw(),
                    s.posDeg(), s.targetDeg(), s.velDps(), s.outPct(), axis.requested,
                    s.canClearFault(), axis.status,
                    {fr.hi1, fr.lo, fr.hi2},
                    s.stateName(), s.faultReason(), axis.rx};
            }
            frame.speed = speedPct;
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
    storageOK = prefs.begin("axis04", false);
    if (storageOK && prefs.isKey("rest") && prefs.getBytes("rest",&rest,sizeof(rest)) != sizeof(rest))
        uncertain = true;
    speedQueue = xQueueCreate(1,sizeof(int));
    jogQueue = xQueueCreate(1,sizeof(char));
    referenceQueue = xQueueCreate(1,sizeof(RefCmd));
    telemetry = xQueueCreate(1, sizeof(Frame));
    jawQueue = xQueueCreate(1, sizeof(JawStep));
    if (!speedQueue || !jogQueue || !referenceQueue || !jawQueue || !telemetry) { DbgSerial.println("[ERROR] telemetry queue"); return; }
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
        axis.servo.setAxisIndex(i);
        /* 屏蔽掉的轴: 直接 SERVO_DISABLED, update() 会在函数开头就 return,
         * 一拍 SPI 都不读。坏轴每拍要啃 12 帧(约 144µs)的重试, 两条坏轴
         * 就吃掉 288µs/ms, 那是健康轴读不到数据的直接原因之一。*/
        if (!(SERVO_AXIS_MASK & (1u << i))) {
            axis.servo.disable();
            DbgSerial.printf("[SERVO] axis=%02u masked off\n", unsigned(i + 1));
        }
    }
#if CLIP_BLE
    radioStart();
#endif
    if (xTaskCreatePinnedToCore(servoLogTask, "ServoLog", 6144, nullptr, 2, nullptr, 0) != pdPASS ||
#if !CLIP_BLE
        xTaskCreatePinnedToCore(servoRxTask, "ServoRx", 4096, nullptr, 3, nullptr, 0) != pdPASS ||
#endif
        xTaskCreatePinnedToCore(servoControlTask, "Servo", 8192, nullptr, 6, nullptr, MOTOR_TASK_CORE) != pdPASS)
        DbgSerial.println("[ERROR] servo task init");
}
