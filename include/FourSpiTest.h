#pragma once

// 0：运行 main.cpp 所选模式（当前 M2+E2 串口角度闭环）；1：四路 SPI 测试。
#define FOUR_SPI_TEST_ENABLED 0

// Wiring CSV supplied on 2026-12-08: all four ports use V/G/C/S/M/MO.
// Connector pads: 1=3V3, 2=GND, 3=individual CS, 4=SCK, 5=MISO, 6=MOSI.
constexpr int TEST_SPI_SCK = 15;
constexpr int TEST_SPI_MOSI = 16;
constexpr int TEST_SPI_MISO = 17;
constexpr int TEST_SPI_COUNT = 4;
constexpr int TEST_SPI_CS[TEST_SPI_COUNT] = {4, 9, 1, 38};
// Low-speed comparison. CS hold must remain >= half a clock period.
constexpr unsigned long TEST_SPI_HZ = 100000UL;
constexpr unsigned int TEST_SPI_CS_SETUP_US = 10;
constexpr unsigned int TEST_SPI_CS_HOLD_US = 10;
constexpr unsigned int TEST_SPI_CS_HIGH_US = 20;
static_assert(TEST_SPI_CS_HOLD_US * 2ULL * TEST_SPI_HZ >= 1000000ULL,
              "CS hold must be at least half the SPI clock period");
// 0 = poll all; 1..4 = read only that encoder, keep all other CS HIGH.
constexpr int TEST_SPI_READ_ENCODER = 0;
// Automatic idle-bus screening; no serial command is needed after reset.
constexpr bool TEST_SPI_IDLE_PROBE_ON_BOOT = false;
// Experimental angle reads: 0 = normal CS frames; 1..4 = keep that CS LOW
// across all transfers. Only that encoder is read; Z/R commands are bypassed.
// Continuous CS is outside the manual's per-frame timing; angle is unverified.
constexpr int TEST_SPI_HOLD_LOW_ENCODER = 0;
static_assert(TEST_SPI_HOLD_LOW_ENCODER >= 0 && TEST_SPI_HOLD_LOW_ENCODER <= TEST_SPI_COUNT,
              "TEST_SPI_HOLD_LOW_ENCODER must be 0..4");
static_assert(TEST_SPI_READ_ENCODER >= 0 && TEST_SPI_READ_ENCODER <= TEST_SPI_COUNT,
              "TEST_SPI_READ_ENCODER must be 0..4");
constexpr int TEST_UART_TX = 40;
constexpr int TEST_UART_RX = 39;

void FourSpiTest_Begin();
void FourSpiTest_Loop();
