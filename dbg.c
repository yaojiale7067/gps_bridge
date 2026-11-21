/* =========================================================================
 * dbg.c - USART3 (PB10=TX, PB11=RX) 输出 + 精简 printf
 *         USART1 已经让给 ESP32 主机链路, 调试口换到 USART3。
 * ========================================================================= */
#include "dbg.h"
#include <stdarg.h>

static void u3_init(uint32_t baud)
{
    uint32_t brr;
    uint32_t v;

    RCC->APB2ENR |= RCC_APB2ENR_IOPBEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART3EN;

    /* PB10 TX: 复用推挽 50MHz -> CRH bits[11:8] = 0xB
       PB11 RX: 浮空输入     -> CRH bits[15:12] = 0x4 */
    v = GPIOB->CRH;
    v &= ~(0xFuL << 8);
    v |=  (0xBuL << 8);
    v &= ~(0xFuL << 12);
    v |=  (0x4uL << 12);
    GPIOB->CRH = v;

    /* BRR 是 12.4 定点: 36MHz/115200 = 312.5 -> 313 = 0x139 */
    brr = (APB1_CLK_HZ + (baud / 2u)) / baud;
    USART3->BRR = (uint16_t)brr;
    USART3->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
}

void dbg_putc(char c)
{
    uint32_t guard = 0u;

    while ((USART3->SR & USART_SR_TXE) == 0u) {
        if (++guard > 200000u) {
            return;                     /* 没初始化/USART 异常, 不卡死 */
        }
    }
    USART3->DR = (uint16_t)(uint8_t)c;
}

void dbg_puts(const char *s)
{
    while (s != 0 && *s != '\0') {
        dbg_putc(*s++);
    }
}

static void put_num(uint32_t v, uint32_t base, uint8_t is_signed,
                    uint8_t width, uint8_t zero)
{
    static const char digits[17] = "0123456789abcdef";
    char    tmp[12];
    uint8_t n   = 0u;
    uint8_t neg = 0u;
    uint8_t pad;
    uint32_t x = v;

    if (is_signed != 0u && (int32_t)v < 0) {
        neg = 1u;
        x = (uint32_t)(~v + 1u);        /* 不用 -v, 避开 INT32_MIN 溢出 */
    }
    do {
        tmp[n++] = digits[x % base];
        x /= base;
    } while (x != 0u && n < 11u);

    if (width > (uint8_t)(n + neg)) {
        pad = (uint8_t)(width - n - neg);
    } else {
        pad = 0u;
    }

    if (neg != 0u) {
        dbg_putc('-');
    }
    while (pad != 0u) {
        dbg_putc(zero != 0u ? '0' : ' ');
        pad--;
    }
    while (n != 0u) {
        dbg_putc(tmp[--n]);
    }
}

void dbg_printf(const char *fmt, ...)
{
    va_list ap;

    va_start(ap, fmt);

    while (*fmt != '\0') {
        uint8_t zero;
        uint8_t width;

        if (*fmt != '%') {
            dbg_putc(*fmt++);
            continue;
        }
        fmt++;
        if (*fmt == '%') {
            dbg_putc('%');
            fmt++;
            continue;
        }

        zero  = 0u;
        width = 0u;
        if (*fmt == '0') {
            zero = 1u;
            fmt++;
        }
        while (*fmt >= '0' && *fmt <= '9') {
            width = (uint8_t)(width * 10u + (uint8_t)(*fmt - '0'));
            fmt++;
        }
        if (*fmt == 'l') {
            fmt++;                          /* 32 位平台上 long 与 int 同宽 */
        }

        switch (*fmt) {
        case 'd':
            put_num((uint32_t)va_arg(ap, int), 10u, 1u, width, zero);
            break;
        case 'u':
            put_num((uint32_t)va_arg(ap, uint32_t), 10u, 0u, width, zero);
            break;
        case 'x':
            put_num((uint32_t)va_arg(ap, uint32_t), 16u, 0u, width, zero);
            break;
        case 's': {
            const char *s = va_arg(ap, const char *);
            if (s == 0) {
                dbg_puts("(null)");
            } else {
                dbg_puts(s);
            }
            break;
        }
        case 'c':
            dbg_putc((char)va_arg(ap, int));
            break;
        default:
            break;
        }
        fmt++;
    }
    va_end(ap);
}

void dbg_init(uint32_t baud)
{
    u3_init(baud);
}
