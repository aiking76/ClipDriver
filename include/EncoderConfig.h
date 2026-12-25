#pragma once
#include "Common.h"

/* ================================================================
 *  14 位 MR 绝对值编码器 (EC16-SPI) 配置
 *  协议: 4 线 SPI, 16 时钟帧, 寄存器读写
 *    bit15 = R/W (1=读, 0=写)
 *    bit14~8 = A6~A0 寄存器地址
 *    bit7~0  = 写模式 DI7~DI0 / 读模式返回 DO7~DO0(第9~16时钟)
 *  SCK 空闲高电平, 下降沿翻转, 上升沿采样 -> SPI Mode 3
 * ================================================================ */

#define ENC_SCK_PIN     15             // 旧版底板 E2，第4脚 S。
#define ENC_MISO_PIN    17             // 用户确认旧版共用 MISO，第5脚 M。
#define ENC_MOSI_PIN    16             // 旧版底板 E2，第6脚 MO。
#define ENC_CS_PIN       9             // 旧版底板 E2，第3脚 C。

#define ENC_SPI_HZ       2000000UL     // 回到基线 2MHz。降速会拉长"读窗口"(2MHz 时
                                       // 每轴 36µs, 500kHz 时 78µs), 窗口越长, 与电机
                                       // PWM 边沿撞车的概率越大 -> 运动中读失败反而更多。

/* ===== SPI 实现方式 =====
 * 0 = 硬件 SPI (默认)。时钟/移位全由外设完成, CPU 占用≈0, 走 GPIO 矩阵
 *     动态切换 MISO。注意 spiAttachMISO() 内部有 pinMode(miso, INPUT),
 *     每拍会把上拉清掉, 已在 read() 里用 gpio_pullup_en() 补回。
 * 1 = 纯软件位翻转 (诊断用)。好处: 采样点放在时钟高电平正中间(建立时间
 *     比硬件沿采样多一倍), 且上拉永久有效、不存在被清掉的问题。
 *     坏处: CPU 占用大 —— 4 轴 12 帧 ≈ 460µs/1ms, 会把控制环挤到边。
 *     只在排查信号完整性时打开。 */
#define ENC_USE_SOFT_SPI   0
/* 软件 SPI 的半周期(µs)。1 ≈ 400kHz, 2 ≈ 250kHz (更慢更稳) */
#define ENC_SOFT_HALF_US   1
#define ENC_SPI_MODE    SPI_MODE3      // CPOL=1, CPHA=1

/* ---------- 寄存器 ---------- */
#define ENC_REG_ANGLE_H   0x03         // 位7~0 = Angle<13:6> (整字节都是角度高位)
#define ENC_REG_ANGLE_L   0x04         // 位7~2 = Angle<5:0>, 位1 = No_Mag_Warning, 位0 = PC
#define ENC_REG_STATUS    0x05         // 位3 = Over_Speed, 其余 NA
#define ENC_STATUS_ENABLE 1            // 每次采样多读一次状态寄存器(查丢磁/超速)
/* 实测 0x05 读回值不稳定: 低位恒为 00, 数值与角度字节重叠, bit3 会随机置位。
 * 连续这么多帧都置位才认作真实超速, 否则一次误读就把整轴永久锁在 FAULT。
 * 20 帧 @1kHz = 20ms; 随机置位(约 1/8)连续 20 帧的概率可忽略。 */
#define ENC_OVERSPEED_FRAMES 20

#define ENC_ANGLE_BITS    14
#define ENC_ANGLE_MAX     16383u

/* ---------- 标定 ---------- */
#define ENC_DIR_SIGN        1          // +1: 角度随电机 CW 增大, 反了改 -1
#define ENC_ZERO_OFFSET_DEG 0.0f       // 机械零点补偿(度), 想读 0 就填 -当前读数
#define ENC_GEAR_RATIO      107.0f     // 已确认减速比；输出一圈对应电机轴 107 圈。

/* ---------- 采样 ---------- */
#define ENC_SAMPLE_HZ       1000
#define ENC_RETRY_MAX       3          // 高低字节不一致时的重读次数
// At the stated 110 output rpm and 107:1, a motor half-turn takes ~2549us.
// Keep the acquisition budget below that nominal half-turn interval.
#define ENC_MAX_GAP_US      2000       // Excess gap invalidates accumulated position for the servo.

/* 上电时的 SPI 模式/频率扫描: 协议已由手册确定为 Mode3,
 * 这里只在怀疑接线错(MISO/MOSI 接反)时才需要, 正常跑保持 0 */
#define ENC_SPI_SCAN        0
