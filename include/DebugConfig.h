#pragma once

/* ================================================================
 *  调试串口: 用引脚 UART, 不依赖板载 USB
 *
 *  改这三行就能换口:
 *    DBG_UART_NUM  0=UART0  1=UART1  2=UART2
 *    DBG_TX_PIN    板子上的 TX 输出脚(接 USB-TTL 的 RXD)
 *    DBG_RX_PIN    板子上的 RX 输入脚(接 USB-TTL 的 TXD)
 *
 *  ESP32-S3 的 UART 走 GPIO 矩阵, 任何空闲 GPIO 都能当 TX/RX,
 *  不需要 SoftwareSerial 库, 也不受 IOMUX 默认脚限制。
 *
 *  新底板 J1：GPIO40(TX) / GPIO39(RX)，通过 GPIO 矩阵映射到 UART1。
 *  USB-TTL RXD 接 GPIO40，TXD 接 GPIO39，GND 共地，使用 3.3V 逻辑。
 *  换口只需改上面 DBG_UART_NUM / DBG_TX_PIN / DBG_RX_PIN 三行。
 * ================================================================ */

#define DBG_UART_NUM    1
#define DBG_TX_PIN      40
#define DBG_RX_PIN      39
#define DBG_BAUD        115200

#if DBG_UART_NUM == 0
    #define DBG_SERIAL  Serial0
#elif DBG_UART_NUM == 1
    #define DBG_SERIAL  Serial1
#elif DBG_UART_NUM == 2
    #define DBG_SERIAL  Serial2
#endif

/* 初始化调试口(指定引脚) */
#define DBG_BEGIN() do { \
    DBG_SERIAL.setTxBufferSize(2048); \
    DBG_SERIAL.begin(DBG_BAUD, SERIAL_8N1, DBG_RX_PIN, DBG_TX_PIN); \
} while (0)

/* 所有调试输出统一用这个名字, 一眼能看出走的是哪个 UART */
#define DbgSerial  DBG_SERIAL
