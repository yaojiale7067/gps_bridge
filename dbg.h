/* =========================================================================
 * dbg.h - 调试串口 USART3 (PB10=TX, PB11=RX), 自带精简 printf
 *   USART1 让给 ESP32 主机链路, 调试口挪到 USART3。
 *   不用标准库 printf, 不受 microlib / semihosting 影响。
 * ========================================================================= */
#ifndef __DBG_H
#define __DBG_H

#include "board.h"

void dbg_init(uint32_t baud);
void dbg_putc(char c);
void dbg_puts(const char *s);
void dbg_printf(const char *fmt, ...);   /* 支持 %s %c %d %u %x %ld %lu %lx %0Nu */

#endif /* __DBG_H */
