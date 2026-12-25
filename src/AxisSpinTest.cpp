#include "AxisSpinTest.h"
#include "Common.h"
#include "AxisPins.h"
#include "MotorConfig.h"
#include "BldcMotor.h"
#include "AbsEncoder.h"
#include <SPI.h>
#include <esp_timer.h>
#include <string.h>
#include <stdio.h>
#include <ctype.h>
#include <driver/gpio.h>

static_assert(AXIS_SPIN_PCT > 0.0f && AXIS_SPIN_PCT <= 30.0f, "spin test must stay within 30 percent");

namespace {

BldcMotor gMotors[4];
AbsEncoder enc[4];
bool ready[4] = {};
bool encOn = true;
SemaphoreHandle_t encLock;
esp_timer_handle_t sampleTimer;
bool running = false;
bool reverseDir = false;
uint32_t lastPrintMs = 0, startMs = 0;
char command[32] = {};
size_t commandLength = 0;
bool discard = false;

/* --- 引脚探测: 2.5s 一步, 逐步把 DIR/BRAKE/PWM 摆到不同状态, 方便万用表读 --- */
bool probe = false;
bool probeHold = false;
uint8_t phase = 0;
uint32_t lastPhaseMs = 0;
const uint32_t PHASE_MS = 2500;

/* --- 每个打印窗口内的编码器统计 --- */
struct EncStat {
    uint32_t ok = 0, fail = 0, maxGapUs = 0;
    float mn = 0.0f, mx = 0.0f;
    bool have = false;
};
EncStat stat[4];

inline bool masked(uint8_t i) { return (AXIS_SPIN_MASK >> i) & 1u; }

/* 把引脚设成 INPUT_OUTPUT 后回读真实焊盘电平:
 * 若软件写 1 而回读 0, 说明该脚被拉死/短路/内部损坏 */
int pinLevel(int pin)
{
    gpio_set_direction((gpio_num_t)pin, GPIO_MODE_INPUT_OUTPUT);
    return gpio_get_level((gpio_num_t)pin);
}

void drive(float pct)
{
    for (uint8_t i = 0; i < 4; ++i) {
        if (!masked(i) || !ready[i]) continue;
        gMotors[i].setDirection(reverseDir);
        /* applySpeedDirect: 直接写占空比, 不经过软启动斜坡, 不碰编码器 */
        gMotors[i].applySpeedDirect(pct);
    }
}

void stopAll()
{
    for (uint8_t i = 0; i < 4; ++i) {
        if (ready[i]) gMotors[i].emergencyStop();   // 刹车吸合 + 占空比归零
    }
    running = false;
}

/* 只读编码器, 不做任何判断/不做位置环: 纯观测 SPI 线上到底有没有数据 */
void pollEncoders()
{
    if (!encOn) return;
    for (uint8_t i = 0; i < 4; ++i) {
        const bool ok = enc[i].read();
        EncStat &s = stat[i];
        if (ok) {
            ++s.ok;
            if (enc[i].lastGapUs() > s.maxGapUs) s.maxGapUs = enc[i].lastGapUs();
            const float a = enc[i].angleDeg();
            if (!s.have) { s.mn = s.mx = a; s.have = true; }
            else { if (a < s.mn) s.mn = a; if (a > s.mx) s.mx = a; }
        } else {
            ++s.fail;
        }
    }
}

// 定时器只唤醒任务。四路顺序读取，共享 SPI 时钟，每路有独立的 MISO。
void sampleTask(void *)
{
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        xSemaphoreTake(encLock, portMAX_DELAY);
        pollEncoders();
        xSemaphoreGive(encLock);
        // Discard ticks accumulated during SPI work. Wait for the next new tick,
        // so a slow read cannot keep this high-priority task running forever.
        ulTaskNotifyTake(pdTRUE, 0);
    }
}

bool startSampling()
{
    encLock = xSemaphoreCreateMutex();
    if (!encLock) return false;
    TaskHandle_t sampler;
    if (xTaskCreatePinnedToCore(sampleTask, "SpinSample", 4096, nullptr, 6,
                                &sampler, MOTOR_TASK_CORE) != pdPASS) return false;
    esp_timer_create_args_t cfg = {};
    cfg.callback = [](void *task) { xTaskNotifyGive(static_cast<TaskHandle_t>(task)); };
    cfg.arg = sampler;
    cfg.name = "spinTick";
    if (esp_timer_create(&cfg, &sampleTimer) != ESP_OK) return false;
    return esp_timer_start_periodic(sampleTimer, 1000000UL / ENC_SAMPLE_HZ) == ESP_OK;
}

const char *phaseName(uint8_t p)
{
    switch (p) {
        case 0: return "DIR=0 BRK=1 PWM=OFF";
        case 1: return "DIR=1 BRK=1 PWM=OFF";
        case 2: return "DIR=0 BRK=0 PWM=OFF";
        default: return "DIR=0 BRK=1 PWM=ON ";
    }
}

void probeApply()
{
    const int dirLvl = (phase == 1) ? 1 : 0;
    const int brkLvl = (phase == 2) ? 0 : 1;

    for (uint8_t i = 0; i < 4; ++i) {
        if (!masked(i) || !ready[i]) continue;
        const auto &p = axes[i];

        if (phase == 3) gMotors[i].applySpeedDirect(AXIS_SPIN_PCT);
        else            gMotors[i].emergencyStop();      // 占空比归零(高电平=停) + 刹车吸合

        digitalWrite(p.dir,   dirLvl ? HIGH : LOW);
        digitalWrite(p.brake, brkLvl ? HIGH : LOW);

        DbgSerial.printf("[PROBE] ms=%lu ph=%u M%u %s | pin dir=%d(%d) brk=%d(%d) pwm=%d(pct=%.0f)\n",
            static_cast<unsigned long>(millis()), unsigned(phase), unsigned(i + 1), phaseName(phase),
            p.dir, pinLevel(p.dir), p.brake, pinLevel(p.brake), p.pwm,
            (phase == 3) ? AXIS_SPIN_PCT : 0.0f);
    }
    lastPhaseMs = millis();
}

void printStatus()
{
    // 快照只在复制时持锁，串口输出不阻塞采样。
    AbsEncoder snapshot[4];
    EncStat window[4];
    xSemaphoreTake(encLock, portMAX_DELAY);
    for (uint8_t i = 0; i < 4; ++i) {
        snapshot[i] = enc[i];
        window[i] = stat[i];
        stat[i] = EncStat();
    }
    xSemaphoreGive(encLock);
    for (uint8_t i = 0; i < 4; ++i) {
        if (!masked(i)) continue;
        const auto &p = axes[i];
        const EncStat &s = window[i];
        const AbsEncoder &e = snapshot[i];
        DbgSerial.printf(
            "[SPIN] M%u run=%u rdy=%u dir=%d:%d brk=%d:%d pwm=%d | ENC ok=%lu f=%lu deg=%s%.2f~%.2f cur=%.2f "
            "cont=%.1f joint=%.3f maxUs=%lu valid=%u badT=%lu gs=%lu rx=%lu mag=%u os=%u h=%02X l=%02X s=%02X\n",
            unsigned(i + 1), static_cast<unsigned>(running), static_cast<unsigned>(ready[i]),
            p.dir, digitalRead(p.dir), p.brake, digitalRead(p.brake), p.pwm,
            static_cast<unsigned long>(s.ok), static_cast<unsigned long>(s.fail),
            s.have ? "" : "(抽) ", s.have ? s.mn : 0.0f, s.have ? s.mx : 0.0f, e.angleDeg(),
            static_cast<double>(e.contDeg()), e.jointContDeg(),
            static_cast<unsigned long>(s.maxGapUs), unsigned(s.have && e.gapSkips() == 0),
            static_cast<unsigned long>(e.badTotal()), static_cast<unsigned long>(e.gapSkips()),
            static_cast<unsigned long>(e.retries()), static_cast<unsigned>(e.magnetOk()),
            static_cast<unsigned>(e.overSpeed()), e.regH(), e.regL(), e.regS());
    }
    lastPrintMs = millis();
}

/* 原始帧转储: 连读 6 帧, 把 hi1/lo/hi2 三个字节和失败码直接打出来。
 * code=0 通过; code=1 前后两个高字节不一致(数据帧中途变了 = 时钟/数据被打乱);
 * code=2 收到 0xFF(从机没驱动); code=4 三帧全零(总线被拉低)。 */
void dumpRaw(uint8_t i)
{
    DbgSerial.printf("[RAW] E%u cs=%d miso=%d hz=%lu ---\n", unsigned(i + 1),
        axes[i].cs, axes[i].miso, static_cast<unsigned long>(ENC_SPI_HZ));
    for (int k = 0; k < 6; ++k) {
        xSemaphoreTake(encLock, portMAX_DELAY);
        const bool ok = enc[i].read();
        const AbsEncoder::ReadFailure f = enc[i].readFailure();
        const float angle = enc[i].angleDeg();
        xSemaphoreGive(encLock);
        DbgSerial.printf("[RAW] #%d ok=%u code=%u hi1=%02X lo=%02X hi2=%02X ang=%.2f\n",
            k, static_cast<unsigned>(ok), unsigned(f.code), f.hi1, f.lo, f.hi2,
            angle);
        delay(2);
    }
}

void probeEnter()
{    stopAll();
    probe = true;
    probeHold = false;
    phase = 0;
    DbgSerial.println("[PROBE] === 进入引脚探测: 每 2.5s 换一个状态, 拿万用表量板子排针 ===");
    DbgSerial.println("[PROBE] 看 pin(x) 括号里的回读值: 写 1 回读 0 = 该脚被拉死");
    probeApply();
}

void handleCommand()
{
    command[commandLength] = '\0';
    int a = 0, d = 0, pw = 0, b = 0;

    if (discard) {
        DbgSerial.println("[SPIN] invalid_or_long_command");
    } else if (!strcmp(command, "STOP") || !strcmp(command, "S")) {
        probe = false;
        stopAll();
        DbgSerial.println("[SPIN] stopped");
    } else if (!strcmp(command, "RUN") || !strcmp(command, "P")) {
        probe = false;
        drive(AXIS_SPIN_PCT);
        running = true;
        DbgSerial.println("[SPIN] resumed");
    } else if (!strcmp(command, "D")) {
        probe = false;
        reverseDir = !reverseDir;
        stopAll();
        delay(300);
        drive(AXIS_SPIN_PCT);
        running = true;
        DbgSerial.println(reverseDir ? "[SPIN] reversed -> CCW" : "[SPIN] reversed -> CW");
    } else if (!strcmp(command, "E")) {
        xSemaphoreTake(encLock, portMAX_DELAY);
        encOn = !encOn;
        xSemaphoreGive(encLock);
        DbgSerial.printf("[SPIN] encoder polling %s\n", encOn ? "ON" : "OFF");
    } else if (command[0] == 'R' && command[1] >= '1' && command[1] <= '4' && command[2] == '\0') {
        dumpRaw(static_cast<uint8_t>(command[1] - '1'));
        commandLength = 0;
        return;
    } else if (!strcmp(command, "PROBE")) {
        probeEnter();
        commandLength = 0;
        return;
    } else if (!strcmp(command, "G")) {
        if (probe) { probeHold = false; DbgSerial.println("[PROBE] auto advance on"); }
    } else if (command[0] == 'H' && command[1] >= '0' && command[1] <= '3' && command[2] == '\0') {
        if (!probe) probeEnter();
        probeHold = true;
        phase = static_cast<uint8_t>(command[1] - '0');
        DbgSerial.printf("[PROBE] hold phase=%u\n", unsigned(phase));
        probeApply();
    } else if (sscanf(command, "MAP %d %d %d %d", &a, &d, &pw, &b) == 4) {
        /* 飞线测试: MAP 4 <dir> <pwm> <brake> 把某轴改到空闲 IO 上重新初始化 */
        if (a >= 1 && a <= 4) {
            probe = false;
            stopAll();
            const uint8_t i = static_cast<uint8_t>(a - 1);
            ready[i] = gMotors[i].begin(d, pw, b, i);
            DbgSerial.printf("[MAP] M%u -> dir=%d pwm=%d brk=%d ok=%u\n",
                unsigned(a), d, pw, b, static_cast<unsigned>(ready[i]));
        } else {
            DbgSerial.println("[MAP] usage: MAP 4 14 3 45");
        }
    } else {
        DbgSerial.println("[SPIN] commands: RUN / STOP / D / E / R1..R4 / PROBE / H0..H3 / G / MAP <axis> <dir> <pwm> <brake>");
    }
    commandLength = 0;
    discard = false;
    if (!probe) printStatus();
}

} // namespace

void AxisSpinTest_Begin()
{
    for (uint8_t i = 0; i < 4; ++i) {
        const auto &p = axes[i];
        ready[i] = gMotors[i].begin(p.dir, p.pwm, p.brake, i);
        if (masked(i)) {
            DbgSerial.printf("[SPIN] M%u begin=%u dir=%d pwm=%d brk=%d\n",
                unsigned(i + 1), static_cast<unsigned>(ready[i]), p.dir, p.pwm, p.brake);
        }
    }

    /* 编码器: 只 attach(cs, miso) 后 begin(), 每轴独立 MISO 由 read() 内部重路由 */
    for (uint8_t i = 0; i < 4; ++i) {
        enc[i].attach(axes[i].cs, axes[i].miso);
    }
    for (uint8_t i = 0; i < 4; ++i) {
        enc[i].begin();
        DbgSerial.printf("[SPIN] E%u attach cs=%d miso=%d\n",
            unsigned(i + 1), axes[i].cs, axes[i].miso);
    }

    DbgSerial.println("[SPIN] === 开环点动 + 编码器观测: 不跑位置环, 不做任何保护 ===");
    DbgSerial.printf("[SPIN] mask=0x%02X pct=%.1f timeoutMs=%lu spiHz=%lu\n",
        static_cast<unsigned>(AXIS_SPIN_MASK), AXIS_SPIN_PCT,
        static_cast<unsigned long>(AXIS_SPIN_TIMEOUT_MS),
        static_cast<unsigned long>(ENC_SPI_HZ));
    delay(200);
    // 忽略四路初始化与上电等待产生的时间间隔，在启动前建立第一组基准。
    for (auto &sensor : enc) sensor.resetCont();
    if (!startSampling()) {
        stopAll();
        DbgSerial.println("[SPIN] sampler init failed");
        return;
    }
    DbgSerial.printf("[SPIN] sampleHz=%u gapLimitUs=%u\n", unsigned(ENC_SAMPLE_HZ), unsigned(ENC_MAX_GAP_US));
    delay(5);
    drive(AXIS_SPIN_PCT);
    running = true;
    startMs = millis();
    printStatus();
}

void AxisSpinTest_Loop()
{
    if (!sampleTimer || !esp_timer_is_active(sampleTimer)) { delay(100); return; }
    for (int i = 0; i < 64 && DbgSerial.available() > 0; ++i) {
        int v = DbgSerial.read();
        if (v < 0) break;
        char c = static_cast<char>(v);
        if (c == '\r' || c == '\n') {
            if (commandLength || discard) handleCommand();
        } else if (!discard) {
            if (c < 0x20 || c > 0x7e || commandLength >= sizeof(command) - 1) discard = true;
            else {
                if (commandLength < 2) c = static_cast<char>(toupper(static_cast<unsigned char>(c)));
                command[commandLength++] = c;
            }
        }
    }

    if (probe) {
        if (!probeHold && millis() - lastPhaseMs >= PHASE_MS) {
            phase = static_cast<uint8_t>((phase + 1) & 0x03);
            probeApply();
        }
        vTaskDelay(1);
        return;
    }

#if AXIS_SPIN_TIMEOUT_MS > 0
    if (running && millis() - startMs >= AXIS_SPIN_TIMEOUT_MS) {
        stopAll();
        DbgSerial.println("[SPIN] timeout -> stopped");
    }
#endif

    /* 每 10ms 重新下发一次, 防止别的路径把它清掉 */
    static uint32_t lastDriveMs = 0;
    if (running && millis() - lastDriveMs >= 10) {
        drive(AXIS_SPIN_PCT);
        lastDriveMs = millis();
    }

    if (millis() - lastPrintMs >= 250) printStatus();
    vTaskDelay(1);
}
