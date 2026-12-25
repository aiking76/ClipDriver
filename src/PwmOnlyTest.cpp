#include "PwmOnlyTest.h"
#include "Common.h"
#include "MotorConfig.h"
#include <math.h>
#include <string.h>

namespace {
constexpr int PWM_CHANNEL = 0;
bool ready = false, running = false;
uint32_t lastPrintMs = 0, commandCount = 0;
const char *state = "IDLE", *rx = "none";
char command[24] = {};
size_t commandLength = 0;
bool discard = false;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
#define PWM_ONLY_NEW_API 1
#else
#define PWM_ONLY_NEW_API 0
#endif

void writeDuty(uint32_t highDuty) {
#if PWM_ONLY_NEW_API
    ledcWrite(PWM_ONLY_PWM_PIN, highDuty);
#else
    ledcWrite(PWM_CHANNEL, highDuty);
#endif
}

uint32_t readDuty() {
    if (!ready) return 0;
#if PWM_ONLY_NEW_API
    return ledcRead(PWM_ONLY_PWM_PIN);
#else
    return ledcRead(PWM_CHANNEL);
#endif
}

uint32_t readFrequency() {
    if (!ready) return 0;
#if PWM_ONLY_NEW_API
    return static_cast<uint32_t>(ledcReadFreq(PWM_ONLY_PWM_PIN));
#else
    return ledcReadFreq(PWM_CHANNEL);
#endif
}

void stopOutput() {
    // 高电平停止 PWM，同时拉低绿线 BRK；不依赖任何编码器状态。
    digitalWrite(PWM_ONLY_BRAKE_PIN, MOTOR_BRAKE_RUN_HIGH ? LOW : HIGH);
    if (ready) writeDuty(MOTOR_PWM_LOGIC_RUN_LOW ? MOTOR_PWM_MAX_DUTY : 0);
    else digitalWrite(PWM_ONLY_PWM_PIN, MOTOR_PWM_LOGIC_RUN_LOW ? HIGH : LOW);
    running = false;
}

void startOutput() {
    // 固定 CW，启动后持续输出，直到收到停止指令或断电。
    digitalWrite(PWM_ONLY_DIR_PIN, MOTOR_DIR_CCW_HIGH ? LOW : HIGH);
    uint32_t runDuty = static_cast<uint32_t>(lroundf(PWM_ONLY_TEST_PCT * MOTOR_PWM_MAX_DUTY / 100.0f));
    digitalWrite(PWM_ONLY_BRAKE_PIN, MOTOR_BRAKE_RUN_HIGH ? HIGH : LOW);
    writeDuty(MOTOR_PWM_LOGIC_RUN_LOW ? MOTOR_PWM_MAX_DUTY - runDuty : runDuty);
    running = true;
    state = "RUNNING";
}

void printStatus() {
    // durationMs=0 表示持续运行，保留时间字段供上位机识别运行模式。
    DbgSerial.printf("[PWM-TEST] ms=%lu state=%s motor=%d testPct=%.1f dutyLow=%.1f durationMs=0 remainingMs=0 continuous=1 pwmHz=%lu pwmRaw=%lu PWM=%d DIR_PIN=%d DIR=%d BRK_PIN=%d BRAKE=%d ready=%u rx=%s cmd=%lu\n",
        static_cast<unsigned long>(millis()), state, PWM_ONLY_MOTOR_NUMBER, PWM_ONLY_TEST_PCT,
        running ? PWM_ONLY_TEST_PCT : 0.0f, static_cast<unsigned long>(readFrequency()),
        static_cast<unsigned long>(readDuty()), PWM_ONLY_PWM_PIN, PWM_ONLY_DIR_PIN,
        digitalRead(PWM_ONLY_DIR_PIN), PWM_ONLY_BRAKE_PIN, digitalRead(PWM_ONLY_BRAKE_PIN),
        static_cast<unsigned>(ready), rx, static_cast<unsigned long>(commandCount));
    lastPrintMs = millis();
}

void handleCommand() {
    command[commandLength] = '\0';
    if (discard) rx = "invalid_or_long_command";
    else if (!strcmp(command, "STOP") || !strcmp(command, "S")) {
        ++commandCount;
        stopOutput();
        state = ready ? "IDLE" : "FAULT";
        rx = "stopped";
    } else if (!strcmp(command, "RUN") || !strcmp(command, "P")) {
        ++commandCount;
        if (!ready) rx = "pwm_init_failed";
        else if (running) rx = "already_running";
        else {
            startOutput();
            rx = "run_accepted";
        }
    } else rx = "use_RUN_or_STOP";
    commandLength = 0;
    discard = false;
    printStatus();
}
} // namespace

static_assert(PWM_ONLY_TEST_PCT > 0 && PWM_ONLY_TEST_PCT <= 30.0f, "PWM test must stay within 30 percent");

void PwmOnlyTest_Begin() {
    pinMode(PWM_ONLY_PWM_PIN, OUTPUT);
    pinMode(PWM_ONLY_DIR_PIN, OUTPUT);
    pinMode(PWM_ONLY_BRAKE_PIN, OUTPUT);
    stopOutput();
    digitalWrite(PWM_ONLY_DIR_PIN, MOTOR_DIR_CCW_HIGH ? LOW : HIGH);
#if PWM_ONLY_NEW_API
    ready = ledcAttach(PWM_ONLY_PWM_PIN, MOTOR_PWM_FREQ, MOTOR_PWM_RES_BITS);
#else
    ready = ledcSetup(PWM_CHANNEL, MOTOR_PWM_FREQ, MOTOR_PWM_RES_BITS) > 0;
    if (ready) ledcAttachPin(PWM_ONLY_PWM_PIN, PWM_CHANNEL);
#endif
    stopOutput();
    if (ready) {
        startOutput();
        rx = "boot_auto_run";
    } else {
        state = "FAULT";
        rx = "pwm_init_failed";
    }
    DbgSerial.printf("[M%d-PWM-ONLY] AUTO RUN at boot; continuous CW PWM; SPI and position loop OFF.\n", PWM_ONLY_MOTOR_NUMBER);
    DbgSerial.printf("[M%d-PWM-ONLY] STOP or S + CR/LF: stop; RUN or P + CR/LF: resume continuous CW. durationMs=0 means continuous.\n", PWM_ONLY_MOTOR_NUMBER);
    printStatus();
}

void PwmOnlyTest_Loop() {
    // 限量处理串口输入，每次循环继续检查指令并更新运行日志。
    for (int i = 0; i < 64 && DbgSerial.available() > 0; ++i) {
        int value = DbgSerial.read();
        if (value < 0) break;
        char c = static_cast<char>(value);
        if (c == '\r' || c == '\n') {
            if (commandLength || discard) handleCommand();
        } else if (!discard) {
            if (c < 0x20 || c > 0x7e || commandLength >= sizeof(command) - 1) discard = true;
            else command[commandLength++] = c;
        }
    }
    if (millis() - lastPrintMs >= 250) printStatus();
    vTaskDelay(1);
}
