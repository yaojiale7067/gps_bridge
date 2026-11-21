/* =========================================================================
 * link.c - ESP32-S3(主机) <-> STM32F103(从机) 串口指令集实现
 *
 * 从机行为:
 *   1. 平时完全不发数据, 只收主机的帧。
 *   2. 收到合法帧 -> 立即回 CMD|0x80 应答。
 *   3. 主机 CMD_STREAM_ON 之后, 按周期主动推 CMD_FIX_REPORT。
 *   4. 任何时刻都可以 CMD_STREAM_OFF 让从机闭嘴。
 *
 * 中断分配:
 *   TIM3   优先级 0  - 软串口采样, 绝对不能被拖
 *   USART1 优先级 2  - 只做"入环形缓冲", 解析放主循环
 *   SysTick 优先级 15
 * ========================================================================= */
#include "link.h"
#include "softuart.h"
#include "gps.h"
#include "dbg.h"

#define FW_VERSION_MAJOR    1u
#define FW_VERSION_MINOR    0u
#define FW_VERSION_PATCH    0u
#define FW_FLAG_STREAM      0x01u      /* bit0: 支持主动上报 */

/* ------------------------------ 状态 ------------------------------ */
static uint8_t   s_gps_ch;
static uint8_t   s_proto    = 2u;          /* 1=CASIC 2=u-blox (NEO-6M 用 2) */
static uint32_t  s_gps_baud = GPS_BAUD;
static uint16_t  s_gps_rate = 1000u;
static uint16_t  s_stream_ms;              /* 0 = 关闭                */
static uint32_t  s_stream_last;
static uint8_t   s_evt_seq;

/* ------------------------------ 缓冲 ------------------------------ */
static volatile uint8_t  s_ring[LINK_RX_RING];
static volatile uint16_t s_ring_head;
static volatile uint16_t s_ring_tail;

static uint8_t  s_rx[LINK_MAX_FRAME];
static uint16_t s_rx_len;

static uint8_t  s_pl[LINK_MAX_PAYLOAD];
static uint8_t  s_tx[LINK_MAX_FRAME];
static char     s_txt[LINK_MAX_PAYLOAD + 2u];

/* 链路自身统计 */
static volatile uint16_t s_uart_ovf;
static volatile uint16_t s_crc_err;
static volatile uint32_t s_rx_frames;

/* ------------------------------ 小工具 ------------------------------ */
static uint16_t rd_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0]
         | ((uint32_t)p[1] << 8)
         | ((uint32_t)p[2] << 16)
         | ((uint32_t)p[3] << 24);
}

static void wr_u16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)(v >> 8);
}

static void wr_u32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
    p[2] = (uint8_t)((v >> 16) & 0xFFu);
    p[3] = (uint8_t)((v >> 24) & 0xFFu);
}

/* CRC-16/MODBUS: poly 0xA001(反射), init 0xFFFF, 无最终异或 */
uint16_t link_crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFFu;
    uint8_t  i;

    while (n != 0u) {
        crc ^= (uint16_t)(*p);
        p++;
        n--;
        for (i = 0u; i < 8u; i++) {
            if ((crc & 1u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ------------------------------ 收发 ------------------------------ */
static int link_tx(const uint8_t *p, uint16_t n)
{
    uint32_t guard;
    uint16_t i;

    for (i = 0u; i < n; i++) {
        guard = 0u;
        while ((USART1->SR & USART_SR_TXE) == 0u) {
            if (++guard > 300000u) {
                return -1;                       /* 波特率配错/断线 */
            }
        }
        USART1->DR = (uint16_t)p[i];
    }
    return 0;
}

static int link_send(uint8_t cmd, uint8_t seq, const uint8_t *pl, uint16_t len)
{
    uint16_t n = 0u;
    uint16_t i;
    uint16_t crc;

    if (len > LINK_MAX_PAYLOAD) {
        return -1;
    }
    s_tx[n++] = LINK_SYNC1;
    s_tx[n++] = LINK_SYNC2;
    s_tx[n++] = cmd;
    s_tx[n++] = seq;
    s_tx[n++] = (uint8_t)(len & 0xFFu);
    s_tx[n++] = (uint8_t)((len >> 8) & 0xFFu);
    for (i = 0u; i < len; i++) {
        s_tx[n++] = pl[i];
    }
    crc = link_crc16(&s_tx[2], (uint16_t)(4u + len));
    s_tx[n++] = (uint8_t)(crc & 0xFFu);
    s_tx[n++] = (uint8_t)((crc >> 8) & 0xFFu);

    return link_tx(s_tx, n);
}

/* 应答: payload = 状态码 + 数据 */
static void link_reply(uint8_t cmd, uint8_t seq, uint8_t status,
                       const uint8_t *data, uint16_t len)
{
    uint16_t i;
    uint16_t n = 1u;

    if (len > (uint16_t)(LINK_MAX_PAYLOAD - 1u)) {
        len = (uint16_t)(LINK_MAX_PAYLOAD - 1u);
    }
    s_pl[0] = status;
    for (i = 0u; i < len; i++) {
        s_pl[n++] = data[i];
    }
    (void)link_send((uint8_t)(cmd | CMD_REPLY_FLAG), seq, s_pl, n);
}

/* ------------------------------ fix 编解码 ------------------------------ */
void link_fix_encode(const link_fix_t *f, uint8_t out[LINK_FIX_BYTES])
{
    out[0] = f->fix;
    out[1] = f->dim;
    out[2] = f->sats;
    out[3] = f->hdop_x10;
    wr_u32(&out[4],  (uint32_t)f->lat_e7);
    wr_u32(&out[8],  (uint32_t)f->lon_e7);
    wr_u32(&out[12], (uint32_t)f->alt_mm);
    wr_u32(&out[16], (uint32_t)f->speed_mmps);
    wr_u32(&out[20], (uint32_t)f->course_mdeg);
    wr_u32(&out[24], f->utc_ms);
    wr_u16(&out[28], f->year);
    out[30] = f->month;
    out[31] = f->day;
    wr_u32(&out[32], f->age_ms);
}

void link_fix_decode(const uint8_t in[LINK_FIX_BYTES], link_fix_t *f)
{
    f->fix         = in[0];
    f->dim         = in[1];
    f->sats        = in[2];
    f->hdop_x10    = in[3];
    f->lat_e7      = (int32_t)rd_u32(&in[4]);
    f->lon_e7      = (int32_t)rd_u32(&in[8]);
    f->alt_mm      = (int32_t)rd_u32(&in[12]);
    f->speed_mmps  = (int32_t)rd_u32(&in[16]);
    f->course_mdeg = (int32_t)rd_u32(&in[20]);
    f->utc_ms      = rd_u32(&in[24]);
    f->year        = rd_u16(&in[28]);
    f->month       = in[30];
    f->day         = in[31];
    f->age_ms      = rd_u32(&in[32]);
}

/* 把解析器里的定位结果搬进线上结构 */
static void fill_fix(link_fix_t *f)
{
    f->fix         = g_gps.fix;
    f->dim         = g_gps.dim;
    f->sats        = g_gps.sats;
    f->hdop_x10    = g_gps.hdop_x10;
    f->lat_e7      = g_gps.lat_e7;
    f->lon_e7      = g_gps.lon_e7;
    f->alt_mm      = g_gps.alt_mm;
    f->speed_mmps  = g_gps.speed_mmps;
    f->course_mdeg = g_gps.course_mdeg;
    f->utc_ms      = g_gps.utc_ms;
    f->year        = g_gps.year;
    f->month       = g_gps.month;
    f->day         = g_gps.day;
    f->age_ms      = (g_gps.valid != 0u)
                   ? (uint32_t)(millis() - g_gps.stamp_ms)
                   : 0xFFFFFFFFu;               /* 从未定位 */
}

/* ------------------------------ 命令分发 ------------------------------ */
static int gps_apply_baud(uint32_t baud)
{
    if (s_proto == 1u) {
        if (gps_casic_baud(s_gps_ch, baud) < 0) {
            return -1;
        }
    } else {
        if (gps_ubx_cfg_prt(s_gps_ch, baud) < 0) {
            return -1;
        }
    }
    delay_ms(50);                 /* 等模块切过去 */
    su_set_baud(baud);            /* 软串口必须同步, 否则全乱 */
    su_flush(s_gps_ch);
    return 0;
}

static int gps_apply_rate(uint16_t ms)
{
    if (s_proto == 1u) {
        return (gps_casic_rate(s_gps_ch, ms) < 0) ? -1 : 0;
    }
    return (gps_ubx_cfg_rate(s_gps_ch, ms) < 0) ? -1 : 0;
}

static void build_stats(uint8_t *out)
{
    wr_u32(&out[0],  g_gps_stat.frame_ok);
    wr_u32(&out[4],  g_gps_stat.cksum_err);
    wr_u32(&out[8],  (uint32_t)(g_gps_stat.field_err + g_gps_stat.line_ovf));
    wr_u16(&out[12], su_ovf_count(s_gps_ch));
    wr_u16(&out[14], su_ferr_count(s_gps_ch));
    wr_u16(&out[16], s_uart_ovf);
    wr_u16(&out[18], s_crc_err);
    wr_u32(&out[20], s_rx_frames);
    wr_u32(&out[24], millis());
}

#define LINK_STATS_BYTES  28u

static void report_fix(void)
{
    link_fix_t f;
    uint8_t    buf[LINK_FIX_BYTES];

    fill_fix(&f);
    link_fix_encode(&f, buf);
    (void)link_send(CMD_FIX_REPORT, s_evt_seq, buf, LINK_FIX_BYTES);
    s_evt_seq++;
}

static void handle_cmd(uint8_t cmd, uint8_t seq, const uint8_t *p, uint16_t len)
{
    uint8_t     buf[LINK_FIX_BYTES];
    uint16_t    i;
    uint16_t    n;
    uint16_t    u16v;
    uint32_t    u32v;
    link_fix_t  f;

    s_rx_frames++;

    switch (cmd) {

    /* ---------------- 链路管理 ---------------- */
    case CMD_PING:
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_GET_VERSION:
        buf[0] = FW_VERSION_MAJOR;
        buf[1] = FW_VERSION_MINOR;
        buf[2] = FW_VERSION_PATCH;
        buf[3] = FW_FLAG_STREAM;
        link_reply(cmd, seq, ST_OK, buf, 4u);
        break;

    case CMD_SOFT_RESET:
        link_reply(cmd, seq, ST_OK, 0, 0u);
        delay_ms(10);                      /* 让最后一个字节发完 */
        NVIC_SystemReset();
        break;

    /* ---------------- GPS 配置 ---------------- */
    case CMD_SET_BAUD:
        if (len != 4u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        u32v = rd_u32(p);
        if (u32v != 4800u && u32v != 9600u && u32v != 19200u &&
            u32v != 38400u && u32v != 57600u && u32v != 115200u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        if (gps_apply_baud(u32v) != 0) {
            link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
            break;
        }
        s_gps_baud = u32v;
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_SET_RATE:
        if (len != 2u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        u16v = rd_u16(p);
        if (u16v != 100u && u16v != 200u && u16v != 500u && u16v != 1000u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        if (gps_apply_rate(u16v) != 0) {
            link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
            break;
        }
        s_gps_rate = u16v;
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_SET_MODE:
        if (len != 1u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        if (s_proto != 1u) {
            link_reply(cmd, seq, ST_UNSUPPORTED, 0, 0u);   /* UBX 没有等价命令 */
            break;
        }
        if (p[0] < 1u || p[0] > 3u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        if (gps_casic_mode(s_gps_ch, p[0]) < 0) {
            link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
            break;
        }
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_SAVE_CFG:
        if (s_proto == 1u) {
            if (gps_casic_save(s_gps_ch) < 0) {
                link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
                break;
            }
        } else {
            if (gps_ubx_cfg_save(s_gps_ch) < 0) {
                link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
                break;
            }
        }
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_RAW_CMD:
        /* 主机只给句子正文, 从机负责补 '$' 和 '*hh\r\n' */
        if (len == 0u || len > (uint16_t)(LINK_MAX_PAYLOAD - 1u)) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        for (i = 0u; i < len; i++) {
            s_txt[i] = (char)p[i];
        }
        s_txt[len] = '\0';
        if (gps_send_nmea(s_gps_ch, s_txt) < 0) {
            link_reply(cmd, seq, ST_GPS_FAIL, 0, 0u);
            break;
        }
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_SET_PROTO:
        if (len != 1u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        if (p[0] != 1u && p[0] != 2u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        s_proto = p[0];
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_GET_CFG:
        buf[0] = s_proto;
        wr_u32(&buf[1], s_gps_baud);
        wr_u16(&buf[5], s_gps_rate);
        wr_u16(&buf[7], s_stream_ms);
        link_reply(cmd, seq, ST_OK, buf, 9u);
        break;

    /* ---------------- 数据 ---------------- */
    case CMD_GET_FIX:
        fill_fix(&f);
        link_fix_encode(&f, buf);
        link_reply(cmd, seq, ST_OK, buf, LINK_FIX_BYTES);
        break;

    case CMD_STREAM_ON:
        if (len != 2u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        u16v = rd_u16(p);
        if (u16v > 60000u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        s_stream_ms   = u16v;              /* 0 等同关闭 */
        s_stream_last = millis();
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_STREAM_OFF:
        s_stream_ms = 0u;
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    case CMD_GET_RAW:
        if (len != 1u) {
            link_reply(cmd, seq, ST_BAD_LEN, 0, 0u);
            break;
        }
        if (p[0] < 2u) {
            link_reply(cmd, seq, ST_BAD_PARAM, 0, 0u);
            break;
        }
        n = nmea_last_line(s_txt, p[0]);
        if (n == 0u) {
            link_reply(cmd, seq, ST_NO_FIX, 0, 0u);
            break;
        }
        link_reply(cmd, seq, ST_OK, (const uint8_t *)s_txt, n);
        break;

    /* ---------------- 诊断 ---------------- */
    case CMD_GET_STATS:
        build_stats(buf);
        link_reply(cmd, seq, ST_OK, buf, LINK_STATS_BYTES);
        break;

    case CMD_CLEAR_STATS:
        gps_clear_stats();
        s_uart_ovf = 0u;
        s_crc_err  = 0u;
        s_rx_frames = 0u;
        link_reply(cmd, seq, ST_OK, 0, 0u);
        break;

    /*
     * 系统状态直读。排查"时基不动 / 中断不响应"这类问题用,
     * 一次就能看出 SysTick 到底启动了没有、时钟跑在什么档位。
     * 32 字节, 小端:
     *   [0..3]  millis()         应为不断增长; 恒 0 = SysTick 没进中断
     *   [4..7]  SysTick->CTRL    bit0 ENABLE, bit1 TICKINT, bit2 CLKSOURCE
     *   [8..11] SysTick->VAL     在变说明在计数
     *   [12..15] SysTick->LOAD   应为 (HCLK/1000 - 1)
     *   [16..19] SCB->ICSR
     *   [20..23] RCC->CFGR       SWS[3:2] 2=HSE 8=PLL; PPRE1[10:8]
     *   [24..27] RCC->CR         HSERDY bit17, PLLRDY bit25
     *   [28..31] PRIMASK         非 0 = 全局中断被关
     */
    case CMD_GET_DIAG:
        wr_u32(&buf[0],  millis());
        wr_u32(&buf[4],  SysTick->CTRL);
        wr_u32(&buf[8],  SysTick->VAL);
        wr_u32(&buf[12], SysTick->LOAD);
        wr_u32(&buf[16], SCB->ICSR);
        wr_u32(&buf[20], RCC->CFGR);
        wr_u32(&buf[24], RCC->CR);
        wr_u32(&buf[28], __get_PRIMASK());
        link_reply(cmd, seq, ST_OK, buf, 32u);
        break;

    default:
        link_reply(cmd, seq, ST_UNKNOWN_CMD, 0, 0u);
        break;
    }
}

/* ------------------------------ 帧解析 ------------------------------ */
static void rx_drop(uint16_t n)
{
    uint16_t i;

    if (n >= s_rx_len) {
        s_rx_len = 0u;
        return;
    }
    for (i = 0u; i < (uint16_t)(s_rx_len - n); i++) {
        s_rx[i] = s_rx[i + n];
    }
    s_rx_len = (uint16_t)(s_rx_len - n);
}

/* 对齐失败时一次跳到下一个可能的同步头, 别逐字节搬 */
static void rx_resync(void)
{
    uint16_t i;

    for (i = 1u; i < s_rx_len; i++) {
        if (s_rx[i] == LINK_SYNC1) {
            if ((uint16_t)(i + 1u) >= s_rx_len || s_rx[i + 1u] == LINK_SYNC2) {
                rx_drop(i);
                return;
            }
        }
    }
    if (s_rx_len > 0u) {
        s_rx[0] = s_rx[s_rx_len - 1u];     /* 末尾可能是半个同步头 */
        s_rx_len = 1u;
    }
}

static void rx_parse(void)
{
    uint16_t len;
    uint16_t total;
    uint16_t crc;

    while (s_rx_len >= 6u) {
        if ((s_rx[0] != LINK_SYNC1) || (s_rx[1] != LINK_SYNC2)) {
            rx_resync();
            continue;
        }
        len = rd_u16(&s_rx[4]);
        if (len > LINK_MAX_PAYLOAD) {
            rx_resync();
            continue;
        }
        total = (uint16_t)(6u + len + 2u);
        if (s_rx_len < total) {
            return;                        /* 帧还没收完 */
        }
        crc = link_crc16(&s_rx[2], (uint16_t)(4u + len));
        if (crc != rd_u16(&s_rx[total - 2u])) {
            s_crc_err++;
            rx_resync();                   /* CRC 错: 静默丢弃, 不回 NAK */
            continue;
        }
        handle_cmd(s_rx[2], s_rx[3], &s_rx[6], len);
        rx_drop(total);
    }
}

static void rx_feed(uint8_t b)
{
    if (s_rx_len >= LINK_MAX_FRAME) {
        rx_drop(1u);
    }
    s_rx[s_rx_len++] = b;
    rx_parse();
}

/* ------------------------------ 中断 ------------------------------ */
void USART1_IRQHandler(void)
{
    uint16_t sr = USART1->SR;
    uint8_t  b;
    uint16_t nx;

    if ((sr & (uint16_t)(USART_SR_RXNE | USART_SR_ORE)) == 0u) {
        return;
    }
    b = (uint8_t)USART1->DR;               /* 读 DR 清 RXNE / ORE */

    if ((sr & USART_SR_ORE) != 0u) {
        s_uart_ovf++;
        return;
    }
    nx = (uint16_t)((s_ring_head + 1u) & (LINK_RX_RING - 1u));
    if (nx == s_ring_tail) {
        s_uart_ovf++;
        return;
    }
    s_ring[s_ring_head] = b;
    s_ring_head = nx;
}

/* ------------------------------ 对外接口 ------------------------------ */
void link_set_gps_ch(uint8_t ch)
{
    s_gps_ch = ch;
}

void link_init(uint32_t baud)
{
    uint32_t brr;
    uint32_t v;

    for (v = 0u; v < LINK_RX_RING; v++) {
        s_ring[v] = 0u;
    }
    s_ring_head = 0u;
    s_ring_tail = 0u;
    s_rx_len    = 0u;
    s_uart_ovf  = 0u;
    s_crc_err   = 0u;
    s_rx_frames = 0u;
    s_stream_ms = 0u;
    s_evt_seq   = 0u;

    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_USART1EN;

    /* PA9  TX: 复用推挽 50MHz (0xB)   PA10 RX: 浮空输入 (0x4) */
    v = GPIOA->CRH;
    v &= ~(0xFuL << 4);
    v |=  (0xBuL << 4);
    v &= ~(0xFuL << 8);
    v |=  (0x4uL << 8);
    GPIOA->CRH = v;

    brr = (APB2_CLK_HZ + (baud / 2u)) / baud;
    USART1->BRR = (uint16_t)brr;
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE | USART_CR1_RXNEIE;

    NVIC_SetPriority(USART1_IRQn, 2u);
    NVIC_EnableIRQ(USART1_IRQn);
}

void link_poll(void)
{
    uint8_t  b;
    uint32_t now;

    /* 1. 把中断收到的字节搬到解析器 */
    while (s_ring_tail != s_ring_head) {
        b = s_ring[s_ring_tail];
        s_ring_tail = (uint16_t)((s_ring_tail + 1u) & (LINK_RX_RING - 1u));
        rx_feed(b);
    }

    /* 2. 主机要了周期上报 */
    if (s_stream_ms != 0u) {
        now = millis();
        if ((uint32_t)(now - s_stream_last) >= s_stream_ms) {
            s_stream_last = now;
            report_fix();
        }
    }
}
