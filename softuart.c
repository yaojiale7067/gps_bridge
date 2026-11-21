/* =========================================================================
 * softuart.c - 多路软件模拟串口 (8N1), 单定时器收发
 *
 * 【采样原理】
 *   TIM3 以 baud*SU_OS 溢出 (9600 x 4 = 38400Hz, 26.04us 一次)。
 *   每个 tick 对所有通道推进一次状态机:
 *
 *     IDLE : 轮询 RX 引脚, 低电平 = 起始位下降沿 -> 进入 RECV,
 *            倒计时置 SU_START_TICKS (= 1.5 位), 正好落在 bit0 的中心。
 *     RECV : 每倒数到 0 采一次引脚, 然后重装 SU_OS。
 *            第 1..8 次 = D0..D7 (LSB first), 第 9 次 = 停止位,
 *            停止位为高才入缓冲, 否则计一次帧错误并丢弃整字节。
 *
 *   采样点相对起始沿固定, 误差只有起始沿被 tick 量化带来的
 *   +/-1 tick (= +/-1/4 位), 不随位数累积, 所以 9600 足够稳。
 *
 * 【发送原理】
 *   移位寄存器 = [停止位1][D7..D0][起始位0] 共 10 位, 每 SU_OS 个 tick
 *   右移一位并从 BSRR/BRR 输出。字节从 TX 环形队列自动装载, 背靠背无间隙。
 *
 * 【资源】
 *   RAM  : 2 通道 x (256B RX + 64B TX + 控制块) 约 700B
 *   CPU  : 9600bps 时 TIM3 中断 38400Hz, 2 通道约占 3%~4%
 *   注意 : TIM3 中断必须是最高优先级, 不能被 SysTick / 其他中断抢占;
 *          主循环里也不要长时间关中断 (Flash 擦写期间会丢字节)。
 * ========================================================================= */
#include "softuart.h"

/* ------------------------------ 通道控制块 ------------------------------ */
typedef struct {
    /* ---- RX ---- */
    GPIO_TypeDef     *rx_port;
    uint32_t          rx_mask;
    volatile uint8_t  rx_state;      /* 0 = 等起始沿, 1 = 接收中       */
    volatile uint8_t  rx_cnt;        /* 距下一次采样的 tick 数         */
    volatile uint8_t  rx_bit;        /* 已采样位数 0..9 (9 = 停止位)   */
    volatile uint8_t  rx_data;
    volatile uint8_t  rx_head;       /* 中断写                         */
    volatile uint8_t  rx_tail;       /* 主循环写                       */
    volatile uint16_t rx_ovf;
    volatile uint16_t rx_ferr;
    uint8_t           rx_buf[SU_RX_BUF_SIZE];

    /* ---- TX ---- */
    GPIO_TypeDef     *tx_port;
    uint32_t          tx_mask;
    volatile uint8_t  tx_busy;
    volatile uint8_t  tx_cnt;
    volatile uint8_t  tx_bit;
    volatile uint16_t tx_shift;
    volatile uint8_t  tx_head;
    volatile uint8_t  tx_tail;
    uint8_t           tx_buf[SU_TX_BUF_SIZE];
} su_ch_t;

static su_ch_t  s_ch[SU_MAX_CH];
static uint8_t  s_ch_cnt;
static uint32_t s_baud = 9600UL;

/* ------------------------------ GPIO 小工具 ------------------------------ */

/* 单引脚掩码 -> 位号 (0..15)。调用前已保证掩码只有一位。 */
static uint8_t pin_bit(uint32_t mask)
{
    uint8_t i = 0u;
    while (i < 15u && ((mask >> i) & 1u) == 0u) {
        i++;
    }
    return i;
}

/* 输入 + 上拉: CRx 段写 1000 (CNF=10 上下拉输入, MODE=00 输入) */
static void gpio_in_pullup(GPIO_TypeDef *p, uint32_t mask)
{
    uint8_t            i  = pin_bit(mask);
    uint32_t           sh = (uint32_t)(i & 7u) * 4u;
    volatile uint32_t *cr = (i < 8u) ? &p->CRL : &p->CRH;

    *cr = (*cr & ~(0xFuL << sh)) | (0x8uL << sh);
    p->ODR |= (1uL << i);                   /* ODR=1 选上拉 */
}

/* 推挽输出 50MHz: CRx 段写 0011 (CNF=00, MODE=11), 空闲置高 */
static void gpio_out_pp(GPIO_TypeDef *p, uint32_t mask)
{
    uint8_t            i  = pin_bit(mask);
    uint32_t           sh = (uint32_t)(i & 7u) * 4u;
    volatile uint32_t *cr = (i < 8u) ? &p->CRL : &p->CRH;

    *cr = (*cr & ~(0xFuL << sh)) | (0x3uL << sh);
    p->BSRR = (1uL << i);
}

/* ------------------------------ 定时器配置 ------------------------------ */
static void tim_apply(uint32_t baud)
{
    uint32_t tick_hz = baud * SU_OS;
    uint32_t cen     = TIM3->CR1 & TIM_CR1_CEN;   /* 原来是否在跑 */
    uint32_t arr;

    if (tick_hz == 0u) {
        return;
    }
    /* 四舍五入求 ARR, 例如 72MHz / 38400 = 1875 -> ARR = 1874 */
    arr = (TIM_CLK_HZ + (tick_hz / 2u)) / tick_hz;
    if (arr < 2u) {
        arr = 2u;
    }
    if (arr > 65536u) {
        arr = 65536u;
    }

    TIM3->CR1  = 0u;
    TIM3->PSC  = 0u;
    TIM3->ARR  = (uint16_t)(arr - 1u);
    TIM3->CNT  = 0u;
    TIM3->EGR  = TIM_EGR_UG;      /* 立即装入 ARR */
    TIM3->SR   = 0u;
    TIM3->DIER = TIM_DIER_UIE;
    TIM3->CR1  = cen;             /* 没有通道时不空转 */
}

/* ------------------------------ 位状态机 ------------------------------ */

/*
 * 单通道 RX 推进一个 tick。
 *   level: 本 tick 采样到的引脚电平 (0/1)
 *   返回 1 表示本 tick 产出了一个完整字节 (已压入缓冲)
 *
 * 采样点: 起始沿 -> 等 SU_START_TICKS (1.5 位) -> 采第 1 位 -> 每 SU_OS 个
 *         tick 采一位, 共 8 数据位 + 1 停止位。
 */
static uint8_t su_rx_step(su_ch_t *c, uint8_t level)
{
    uint8_t nx;

    if (c->rx_state == 0u) {
        if (level == 0u) {                     /* 空闲线上的下降沿 = 起始位 */
            c->rx_state = 1u;
            c->rx_cnt   = (uint8_t)SU_START_TICKS;
            c->rx_bit   = 0u;
            c->rx_data  = 0u;
        }
        return 0u;
    }

    if (--c->rx_cnt != 0u) {
        return 0u;                             /* 还没到采样点 */
    }
    c->rx_cnt = (uint8_t)SU_OS;

    if (c->rx_bit < 8u) {                      /* 数据位, LSB first */
        if (level != 0u) {
            c->rx_data |= (uint8_t)(1u << c->rx_bit);
        }
        c->rx_bit++;
        return 0u;
    }

    /* 第 9 次采样 = 停止位 */
    c->rx_state = 0u;
    if (level == 0u) {
        c->rx_ferr++;                          /* 停止位错: 波特率偏/干扰/断线 */
        return 0u;
    }
    nx = (uint8_t)(c->rx_head + 1u);
    if (nx == c->rx_tail) {
        c->rx_ovf++;                           /* 主循环没跟上 */
        return 0u;
    }
    c->rx_buf[c->rx_head] = c->rx_data;
    c->rx_head = nx;
    return 1u;
}

/*
 * 从 TX 队列装载一个字节到移位寄存器。
 * 移位寄存器 = [停止位1][D7..D0][起始位0], 每 SU_OS 个 tick 右移一位。
 */
static void su_tx_load(su_ch_t *c)
{
    uint8_t d = c->tx_buf[c->tx_tail];

    c->tx_tail  = (uint8_t)((c->tx_tail + 1u) & (SU_TX_BUF_SIZE - 1u));
    c->tx_shift = (uint16_t)(((uint16_t)d << 1) | 0x0200u);
    c->tx_bit   = 0u;
    c->tx_cnt   = (uint8_t)SU_OS;
    c->tx_busy  = 1u;
}

/*
 * 单通道 TX 推进一个 tick, 返回本 tick 之后应输出的引脚电平。
 * 一帧发完的同一个 tick 里若队列还有数据, 立刻装载下一帧,
 * 这样连续字节严格背靠背, 中间没有多余间隙。
 */
static uint8_t su_tx_step(su_ch_t *c)
{
    if (c->tx_busy == 0u) {
        if (c->tx_head == c->tx_tail) {
            return 1u;                         /* 队列空, 空闲高 */
        }
        su_tx_load(c);
        return 0u;                             /* 立刻拉低 = 起始位 */
    }

    if (--c->tx_cnt != 0u) {
        return (uint8_t)(c->tx_shift & 1u);    /* 本位还没走完 */
    }
    c->tx_cnt = (uint8_t)SU_OS;

    if (c->tx_bit >= 9u) {                     /* 停止位也走完了 */
        c->tx_busy = 0u;
        if (c->tx_head != c->tx_tail) {
            su_tx_load(c);
            return 0u;                         /* 下一帧起始位, 无间隙 */
        }
        return 1u;
    }
    c->tx_bit++;
    c->tx_shift >>= 1;
    return (uint8_t)(c->tx_shift & 1u);
}

/* ------------------------------ 中断服务 ------------------------------ */
void TIM3_IRQHandler(void)
{
    uint8_t  i;
    uint8_t  lvl;
    su_ch_t *c;

    if ((TIM3->SR & TIM_SR_UIF) == 0u) {
        return;
    }
    TIM3->SR = (uint16_t)~TIM_SR_UIF;        /* rc_w0: 写 0 清零 */

    for (i = 0u; i < s_ch_cnt; i++) {
        c = &s_ch[i];

        if (c->rx_port != 0) {
            lvl = ((c->rx_port->IDR & c->rx_mask) != 0u) ? 1u : 0u;
            (void)su_rx_step(c, lvl);
        }

        if (c->tx_port != 0) {
            lvl = su_tx_step(c);
            if (lvl != 0u) {
                c->tx_port->BSRR = c->tx_mask;
            } else {
                c->tx_port->BRR  = c->tx_mask;
            }
        }
    }
}

/* ------------------------------ 对外接口 ------------------------------ */
int8_t su_init(uint32_t baud)
{
    uint8_t  i;
    uint16_t j;
    su_ch_t *c;

    if (baud == 0u) {
        return -1;
    }

    for (i = 0u; i < SU_MAX_CH; i++) {
        c = &s_ch[i];
        c->rx_port  = 0;
        c->rx_mask  = 0u;
        c->rx_state = 0u;
        c->rx_cnt   = 0u;
        c->rx_bit   = 0u;
        c->rx_data  = 0u;
        c->rx_head  = 0u;
        c->rx_tail  = 0u;
        c->rx_ovf   = 0u;
        c->rx_ferr  = 0u;
        c->tx_port  = 0;
        c->tx_mask  = 0u;
        c->tx_busy  = 0u;
        c->tx_cnt   = 0u;
        c->tx_bit   = 0u;
        c->tx_shift = 0u;
        c->tx_head  = 0u;
        c->tx_tail  = 0u;
        for (j = 0u; j < SU_RX_BUF_SIZE; j++) {
            c->rx_buf[j] = 0u;
        }
        for (j = 0u; j < SU_TX_BUF_SIZE; j++) {
            c->tx_buf[j] = 0u;
        }
    }
    s_ch_cnt = 0u;
    s_baud   = baud;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_IOPCEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    TIM3->CR1 = 0u;                        /* 先停, 重复初始化也安全 */
    tim_apply(baud);

    NVIC_SetPriority(TIM3_IRQn, 0u);      /* 最高优先级, 时序敏感 */
    NVIC_EnableIRQ(TIM3_IRQn);
    return 0;
}

int8_t su_attach(GPIO_TypeDef *port, uint32_t rx_mask, uint32_t tx_mask)
{
    su_ch_t *c;

    if (s_ch_cnt >= SU_MAX_CH) {
        return -1;
    }
    if (rx_mask == 0u && tx_mask == 0u) {
        return -1;
    }
    /* 每路只支持一个接收脚 + 一个发送脚 */
    if (rx_mask != 0u && (rx_mask & (rx_mask - 1u)) != 0u) {
        return -1;
    }
    if (tx_mask != 0u && (tx_mask & (tx_mask - 1u)) != 0u) {
        return -1;
    }

    c = &s_ch[s_ch_cnt];

    if (rx_mask != 0u) {
        gpio_in_pullup(port, rx_mask);
        c->rx_port = port;
        c->rx_mask = rx_mask;
    }
    if (tx_mask != 0u) {
        gpio_out_pp(port, tx_mask);
        c->tx_port = port;
        c->tx_mask = tx_mask;
    }

    /*
     * 中断已经在跑, 改通道数要原子。
     * 只在初始化阶段调用, 这里直接关/开中断即可, 不必保存 PRIMASK。
     */
    __disable_irq();
    s_ch_cnt++;
    TIM3->CR1 |= TIM_CR1_CEN;              /* 有通道了, 定时器开始跑 */
    __enable_irq();

    return (int8_t)(s_ch_cnt - 1u);
}

void su_set_baud(uint32_t baud)
{
    uint8_t i;

    if (baud == 0u) {
        return;
    }
    TIM3->CR1 = 0u;
    for (i = 0u; i < s_ch_cnt; i++) {
        s_ch[i].rx_state = 0u;            /* 丢弃半帧 */
    }
    s_baud = baud;
    tim_apply(baud);
}

uint32_t su_get_baud(void)
{
    return s_baud;
}

uint16_t su_available(uint8_t ch)
{
    su_ch_t *c;

    if (ch >= s_ch_cnt) {
        return 0u;
    }
    c = &s_ch[ch];
    return (uint16_t)(uint8_t)(c->rx_head - c->rx_tail);
}

int16_t su_read(uint8_t ch)
{
    su_ch_t *c;
    uint8_t  b;

    if (ch >= s_ch_cnt) {
        return -1;
    }
    c = &s_ch[ch];
    if (c->rx_head == c->rx_tail) {
        return -1;
    }
    b = c->rx_buf[c->rx_tail];
    c->rx_tail = (uint8_t)(c->rx_tail + 1u);
    return (int16_t)b;
}

uint16_t su_read_buf(uint8_t ch, uint8_t *dst, uint16_t max)
{
    uint16_t n = 0u;
    int16_t  b;

    while (n < max) {
        b = su_read(ch);
        if (b < 0) {
            break;
        }
        dst[n++] = (uint8_t)b;
    }
    return n;
}

void su_flush(uint8_t ch)
{
    su_ch_t *c;

    if (ch >= s_ch_cnt) {
        return;
    }
    c = &s_ch[ch];
    c->rx_tail  = c->rx_head;
    c->rx_ovf   = 0u;
    c->rx_ferr  = 0u;
    c->rx_state = 0u;
}

uint8_t su_tx_free(uint8_t ch)
{
    su_ch_t *c;

    if (ch >= s_ch_cnt) {
        return 0u;
    }
    c = &s_ch[ch];
    return (uint8_t)((SU_TX_BUF_SIZE - 1u) - (uint8_t)(c->tx_head - c->tx_tail));
}

int su_write(uint8_t ch, const uint8_t *src, uint16_t len)
{
    su_ch_t *c;
    uint16_t n = 0u;
    uint8_t  nx;
    uint16_t guard;

    if (ch >= s_ch_cnt || src == 0) {
        return -1;
    }
    c = &s_ch[ch];
    if (c->tx_port == 0) {
        return -1;
    }

    while (n < len) {
        nx = (uint8_t)((c->tx_head + 1u) & (SU_TX_BUF_SIZE - 1u));
        if (nx == c->tx_tail) {
            /* 队列满, 等发送消耗; 约 3 个字节的时间上限, 超时返回已写数 */
            guard = 0u;
            while (nx == c->tx_tail) {
                if (++guard > 60000u) {
                    return (int)n;
                }
                nx = (uint8_t)((c->tx_head + 1u) & (SU_TX_BUF_SIZE - 1u));
            }
        }
        c->tx_buf[c->tx_head] = src[n++];
        c->tx_head = nx;
    }
    return (int)n;
}

int su_putc(uint8_t ch, uint8_t byte)
{
    return su_write(ch, &byte, 1u);
}

int su_puts(uint8_t ch, const char *s)
{
    uint16_t n = 0u;

    if (s == 0) {
        return 0;
    }
    while (s[n] != '\0') {
        n++;
    }
    return su_write(ch, (const uint8_t *)s, n);
}

uint16_t su_ovf_count(uint8_t ch)
{
    return (ch < s_ch_cnt) ? s_ch[ch].rx_ovf : 0u;
}

uint16_t su_ferr_count(uint8_t ch)
{
    return (ch < s_ch_cnt) ? s_ch[ch].rx_ferr : 0u;
}
