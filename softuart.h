/* =========================================================================
 * softuart.h - 多路软件模拟串口 (8N1)
 *   只占用 GPIO + TIM3 一个定时器, 收发全中断驱动, 不阻塞主循环。
 * ========================================================================= */
#ifndef __SOFTUART_H
#define __SOFTUART_H

#include "board.h"

/* ---- 容量 ---- */
#define SU_MAX_CH          2u       /* 通道数: 2 够用(GPS + 备用), 可加到 4 */
#define SU_RX_BUF_SIZE     256u     /* 必须是 2 的幂, 且 <= 256 */
#define SU_TX_BUF_SIZE     64u      /* 必须是 2 的幂, 且 <= 128 */

/* ---- 过采样倍数 ----
 * 定时器中断频率 = baud * SU_OS。
 *   SU_OS = 3 : 中断最少, 采样点容差 +/-1/3 位, 9600 下可用
 *   SU_OS = 4 : 默认, 容差 +/-1/4 位, 9600 时中断 38400Hz
 *   SU_OS = 8 : 最稳, 中断 76800Hz, CPU 占用约翻倍
 * 改这个宏以后不用改别的地方, 半位偏移和位宽都按它算。
 */
#define SU_OS              4u

/* 起始沿之后到第一个采样点的 tick 数 = 1.5 个位宽 */
#define SU_START_TICKS     ((SU_OS * 3u) / 2u)

/* ---- 生命周期 ----
 * 顺序: su_init()  -> su_attach() x N  -> 收发。
 * su_attach() 只允许在 su_init() 之后、开始收数据之前调用。
 * 返回通道号 >= 0, 失败返回 -1。
 */
int8_t   su_init(uint32_t baud);
int8_t   su_attach(GPIO_TypeDef *port, uint32_t rx_mask, uint32_t tx_mask);

/* ---- 运行时改波特率 (改 GPS 模块波特率时两边要同步改) ---- */
void     su_set_baud(uint32_t baud);
uint32_t su_get_baud(void);

/* ---- 接收 ---- */
uint16_t su_available(uint8_t ch);
int16_t  su_read(uint8_t ch);                       /* 返回 0..255, -1 = 空 */
uint16_t su_read_buf(uint8_t ch, uint8_t *dst, uint16_t max);
void     su_flush(uint8_t ch);

/* ---- 发送 (非阻塞, 入队即返回) ---- */
int      su_write(uint8_t ch, const uint8_t *src, uint16_t len);
int      su_putc(uint8_t ch, uint8_t byte);
int      su_puts(uint8_t ch, const char *s);
uint8_t  su_tx_free(uint8_t ch);

/* ---- 诊断 ---- */
uint16_t su_ovf_count(uint8_t ch);                  /* RX 缓冲溢出次数 */
uint16_t su_ferr_count(uint8_t ch);                 /* 停止位错次数     */

#endif /* __SOFTUART_H */
