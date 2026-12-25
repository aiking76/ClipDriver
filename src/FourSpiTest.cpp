#include "FourSpiTest.h"
#if FOUR_SPI_TEST_ENABLED
#include <Arduino.h>
#include <SPI.h>
#include <stdarg.h>

static uint32_t unstableCount[TEST_SPI_COUNT] = {};
static uint32_t ffCount[TEST_SPI_COUNT] = {};
static bool idleProbeMode = false;

static void logBoth(const char *format, ...) {
    char line[300];
    va_list args;
    va_start(args, format);
    vsnprintf(line, sizeof(line), format, args);
    va_end(args);
    Serial1.print(line);
    if (Serial) Serial.print(line);
}

static void deselectAll() {
    for (int pin : TEST_SPI_CS) digitalWrite(pin, HIGH);
}

static void startSpi() {
    SPI.begin(TEST_SPI_SCK, TEST_SPI_MISO, TEST_SPI_MOSI);
    SPI.setDataMode(SPI_MODE3); // Manual requires SCK HIGH even before first read.
}

static void handleCommand(int ch) {
    if ((ch == 'Z' || ch == 'z') && !idleProbeMode) {
        deselectAll();
        SPI.end();
        // No clocks or transfers during this probe. Never drive MISO as an output.
        digitalWrite(TEST_SPI_SCK, HIGH);
        pinMode(TEST_SPI_SCK, OUTPUT);
        digitalWrite(TEST_SPI_SCK, HIGH);
        digitalWrite(TEST_SPI_MOSI, LOW);
        pinMode(TEST_SPI_MOSI, OUTPUT);
        digitalWrite(TEST_SPI_MOSI, LOW);
        pinMode(TEST_SPI_MISO, INPUT);
        idleProbeMode = true;
        logBoth("[MISO-IDLE] probe ON; all CS HIGH; no SPI clocks. R resumes reads.\n");
    } else if ((ch == 'R' || ch == 'r') && idleProbeMode) {
        pinMode(TEST_SPI_MISO, INPUT);
        deselectAll();
        startSpi();
        idleProbeMode = false;
        logBoth("[MISO-IDLE] probe OFF; encoder reads resumed.\n");
    }
}

static int sampleHighCount(uint8_t mode) {
    pinMode(TEST_SPI_MISO, mode);
    delay(10);
    int highCount = 0;
    for (int i = 0; i < 32; ++i) {
        if (digitalRead(TEST_SPI_MISO) == HIGH) ++highCount;
        delayMicroseconds(100);
    }
    return highCount;
}

static void probeMisoIdle() {
    deselectAll();
    int up = sampleHighCount(INPUT_PULLUP);
    int down = sampleHighCount(INPUT_PULLDOWN);
    pinMode(TEST_SPI_MISO, INPUT);
    const char *result = up == 32 && down == 0 ? "FOLLOWS_WEAK_PULL" :
        up == 0 && down == 0 ? "HELD_LOW_OR_PULLDOWN" :
        up == 32 && down == 32 ? "HELD_HIGH_OR_PULLUP" : "INDETERMINATE";
    logBoth("[MISO-IDLE] CS_command=HIGH SCK=HIGH UP_high=%d/32 DOWN_high=%d/32 %s; screening only, not proof of Hi-Z\n",
        up, down, result);
}

static uint8_t readReg(int cs, uint8_t reg) {
    const bool holdLow = TEST_SPI_HOLD_LOW_ENCODER > 0 &&
        cs == TEST_SPI_CS[TEST_SPI_HOLD_LOW_ENCODER - 1];
    SPI.beginTransaction(SPISettings(TEST_SPI_HZ, MSBFIRST, SPI_MODE3));
    if (!holdLow) digitalWrite(cs, LOW);
    delayMicroseconds(TEST_SPI_CS_SETUP_US);
    uint16_t rx = SPI.transfer16(0x8000u | ((uint16_t)reg << 8));
    delayMicroseconds(TEST_SPI_CS_HOLD_US);
    if (!holdLow) digitalWrite(cs, HIGH);
    delayMicroseconds(TEST_SPI_CS_HIGH_US);
    SPI.endTransaction();
    return (uint8_t)rx;
}

void FourSpiTest_Begin() {
    // Do not run the old motor pin initialization: it conflicts with this PCB.
    // Motor power must remain disconnected for this wiring test.
    for (int pin : TEST_SPI_CS) {
        digitalWrite(pin, HIGH);
        pinMode(pin, OUTPUT);
        digitalWrite(pin, HIGH);
    }
    Serial.begin(115200);
    Serial1.begin(115200, SERIAL_8N1, TEST_UART_RX, TEST_UART_TX);
    startSpi();
    if (TEST_SPI_HOLD_LOW_ENCODER > 0) {
        // Assert once after configuring SPI; readReg never deasserts this pin.
        digitalWrite(TEST_SPI_CS[TEST_SPI_HOLD_LOW_ENCODER - 1], LOW);
        delay(500);
        return;
    }
    delay(500);
    if (TEST_SPI_IDLE_PROBE_ON_BOOT) handleCommand('Z');
}

void FourSpiTest_Loop() {
    if (TEST_SPI_HOLD_LOW_ENCODER == 0) {
        while (Serial1.available()) handleCommand(Serial1.read());
        while (Serial.available()) handleCommand(Serial.read());
    }
    if (idleProbeMode) {
        probeMisoIdle();
        delay(500);
        return;
    }
    logBoth("\n[SPI4] ms=%lu SCK=%d MOSI=%d MISO=%d CS=%d/%d/%d/%d UART_TX=%d; motor tasks OFF\n",
        (unsigned long)millis(), TEST_SPI_SCK, TEST_SPI_MOSI, TEST_SPI_MISO,
        TEST_SPI_CS[0], TEST_SPI_CS[1], TEST_SPI_CS[2], TEST_SPI_CS[3], TEST_UART_TX);
    logBoth("SPI_HZ=%lu CS_setup=%uus CS_hold=%uus CS_high=%uus\n",
        TEST_SPI_HZ, TEST_SPI_CS_SETUP_US, TEST_SPI_CS_HOLD_US, TEST_SPI_CS_HIGH_US);
    if (TEST_SPI_HOLD_LOW_ENCODER > 0) {
        logBoth("[SPI-CS-HOLD] readOnly=%d GPIO%d continuously LOW; other CS HIGH; clocks ACTIVE; EXPERIMENTAL_UNFRAMED angle, verify externally\n",
            TEST_SPI_HOLD_LOW_ENCODER, TEST_SPI_CS[TEST_SPI_HOLD_LOW_ENCODER - 1]);
    } else {
        logBoth("readOnly=%d (0=all); other CS commanded HIGH\n", TEST_SPI_READ_ENCODER);
        logBoth("Commands: Z (HEX 5A) = idle MISO weak-pull probe; R (HEX 52) = resume; no Enter needed\n");
    }
    for (int i = 0; i < TEST_SPI_COUNT; ++i) {
        const int selected = TEST_SPI_HOLD_LOW_ENCODER > 0 ?
            TEST_SPI_HOLD_LOW_ENCODER : TEST_SPI_READ_ENCODER;
        if (selected != 0 && i + 1 != selected) continue;
        uint8_t hi1 = 0, lo = 0, hi2 = 0;
        bool stable = false;
        int tries = 0;
        for (int attempt = 0; attempt < 4; ++attempt) {
            ++tries;
            hi1 = readReg(TEST_SPI_CS[i], 0x03);
            lo = readReg(TEST_SPI_CS[i], 0x04);
            hi2 = readReg(TEST_SPI_CS[i], 0x03);
            if (hi1 == hi2) { stable = true; break; }
        }
        uint8_t status = readReg(TEST_SPI_CS[i], 0x05);
        uint16_t raw = ((uint16_t)hi1 << 6) | (lo >> 2);
        bool allFF = hi1 == 0xFF && lo == 0xFF && hi2 == 0xFF;
        bool allZero = hi1 == 0 && lo == 0 && hi2 == 0 && status == 0;
        if (!stable) ++unstableCount[i];
        if (allFF) ++ffCount[i];
        const char *result = !stable ? "UNSTABLE" : allFF ? "ALL_FF" :
            allZero ? "ZERO_CHECK" : (lo & 2) ? "MAG_WARN" :
            TEST_SPI_HOLD_LOW_ENCODER > 0 ? "EXPERIMENTAL_UNFRAMED" : "READ_CANDIDATE";
        logBoth("E%d CS=%d regs=%02X/%02X/%02X H2=%02X raw=%u angle=%.2f stable=%d tries=%d noMag=%d overSpeed=%d unstable=%lu ff=%lu %s\n",
            i + 1, TEST_SPI_CS[i], hi1, lo, status, hi2, raw,
            raw * (360.0 / 16384.0), stable, tries, !!(lo & 2), !!(status & 8),
            (unsigned long)unstableCount[i], (unsigned long)ffCount[i], result);
    }
    delay(500);
}
#endif
