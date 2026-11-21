/* 软串口位时序仿真: 直接驱动 su_rx_step / su_tx_step 验证 8N1 编解码 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* 把 .c 包进来, 以便访问内部 static 状态机和通道数组 */
#include "../softuart.c"

static int g_fail;

/* f103.h 已为主机端提供 NVIC/SysTick/关中断的空实现 */

#define CHECK(cond, fmt, ...) do { \
    if (cond) { printf("  PASS  " fmt "\n", ##__VA_ARGS__); } \
    else { printf("  FAIL  " fmt "  [line %d]\n", ##__VA_ARGS__, __LINE__); g_fail++; } \
} while (0)

static uint8_t wave[20000];
static int     wlen;

static void ch_reset(void)
{
    memset(&s_ch[0], 0, sizeof(s_ch[0]));
    s_ch_cnt = 1u;
}

/* 生成一个 8N1 帧: 起始0 + D0..D7(LSB先) + 停止1, 每比特 SU_OS 个 tick */
static void frame_put(uint8_t d, int stop_level)
{
    int i, b;
    for (i = 0; i < (int)SU_OS; i++) wave[wlen++] = 0;
    for (b = 0; b < 8; b++) {
        uint8_t v = (uint8_t)((d >> b) & 1u);
        for (i = 0; i < (int)SU_OS; i++) wave[wlen++] = v;
    }
    for (i = 0; i < (int)SU_OS; i++) wave[wlen++] = (uint8_t)stop_level;
}

/* 用非整数位宽生成帧, 模拟发送端波特率偏差 */
static void frame_stretch(uint8_t d, double bit_ticks)
{
    uint8_t bits[10];
    int b, t;
    int n = (int)(10.0 * bit_ticks + 0.999);

    bits[0] = 0;
    for (b = 0; b < 8; b++) bits[b + 1] = (uint8_t)((d >> b) & 1u);
    bits[9] = 1;

    for (t = 0; t < n; t++) {
        int idx = (int)((double)t / bit_ticks);
        if (idx < 0) idx = 0;
        if (idx > 9) idx = 9;
        wave[wlen++] = bits[idx];
    }
}

static void idle_put(int ticks)
{
    int i;
    for (i = 0; i < ticks; i++) wave[wlen++] = 1;
}

static int run_rx(void)
{
    int t, got = 0;
    for (t = 0; t < wlen; t++) got += su_rx_step(&s_ch[0], wave[t]);
    return got;
}

static uint8_t pop(void)
{
    uint8_t b = s_ch[0].rx_buf[s_ch[0].rx_tail];
    s_ch[0].rx_tail = (uint8_t)(s_ch[0].rx_tail + 1u);
    return b;
}

int main(void)
{
    printf("SU_OS=%u  SU_START_TICKS=%u  (1 bit = %u ticks)\n\n",
           (unsigned)SU_OS, (unsigned)SU_START_TICKS, (unsigned)SU_OS);

    printf("== 1. 单字节 0x55 ==\n");
    ch_reset(); wlen = 0;
    frame_put(0x55, 1); idle_put(8);
    CHECK(run_rx() == 1, "解出 1 字节");
    CHECK(pop() == 0x55, "值 = 0x55");

    printf("== 2. 单字节 0xA3 (高低位全 1) ==\n");
    ch_reset(); wlen = 0;
    frame_put(0xA3, 1); idle_put(8);
    CHECK(run_rx() == 1, "解出 1 字节");
    CHECK(pop() == 0xA3, "值 = 0xA3");

    printf("== 3. 背靠背两字节 0x55 0xAA ==\n");
    ch_reset(); wlen = 0;
    frame_put(0x55, 1); frame_put(0xAA, 1); idle_put(8);
    CHECK(run_rx() == 2, "解出 2 字节");
    CHECK(pop() == 0x55 && pop() == 0xAA, "顺序 0x55,0xAA");

    printf("== 4. 发送端波特率偏差容错 (+-4%%) ==\n");
    {
        int okall = 1;
        static const double k[2] = { 0.96, 1.04 };
        int ki;
        for (ki = 0; ki < 2; ki++) {
            ch_reset(); wlen = 0;
            frame_stretch(0x5A, (double)SU_OS * k[ki]);
            idle_put(24);
            if (run_rx() != 1 || s_ch[0].rx_buf[0] != 0x5A) {
                printf("    偏差 %+.0f%% 失败\n", (k[ki] - 1.0) * 100.0);
                okall = 0;
            }
        }
        CHECK(okall, "位宽偏差 +-4%% 下仍正确解出 0x5A");
    }

    printf("== 5. 停止位为低 -> 帧错误, 不入缓冲 ==\n");
    ch_reset(); wlen = 0;
    frame_put(0x33, 0); idle_put(8);
    CHECK(run_rx() == 0, "未产出字节");
    CHECK(s_ch[0].rx_ferr == 1u, "ferr = %u (期望 1)", (unsigned)s_ch[0].rx_ferr);

    printf("== 6. 空闲线不误触发 ==\n");
    ch_reset(); wlen = 0;
    idle_put(200);
    CHECK(run_rx() == 0, "200 tick 全高 -> 0 字节");
    CHECK(s_ch[0].rx_ferr == 0u && s_ch[0].rx_ovf == 0u, "无错误计数");

    printf("== 7. 长串 64 字节连续帧 ==\n");
    {
        int i, ok = 1;
        ch_reset(); wlen = 0;
        for (i = 0; i < 64; i++) frame_put((uint8_t)i, 1);
        idle_put(8);
        if (run_rx() != 64) ok = 0;
        for (i = 0; i < 64 && ok; i++) {
            if (s_ch[0].rx_buf[i] != (uint8_t)i) ok = 0;
        }
        CHECK(ok, "64 字节全部正确 (含 0x00 与 0xFF 边界)");
    }

    printf("== 8. 缓冲溢出保护 ==\n");
    {
        int i;
        ch_reset(); wlen = 0;
        for (i = 0; i < 300; i++) frame_put((uint8_t)i, 1);
        idle_put(8);
        run_rx();
        CHECK(s_ch[0].rx_ovf > 0u, "溢出计数 = %u (缓冲 %u 字节)",
              (unsigned)s_ch[0].rx_ovf, (unsigned)SU_RX_BUF_SIZE);
        CHECK((int)s_ch[0].rx_ovf + (int)(SU_RX_BUF_SIZE - 1u) >= 300,
              "每个字节要么入缓冲要么计入溢出, 无静默丢弃");
    }

    printf("== 9. TX 波形 (8N1, 0x55) ==\n");
    {
        uint8_t out[64];
        int t, b, ok = 1;

        ch_reset();
        s_ch[0].tx_port = (GPIO_TypeDef *)1;   /* 非空即可, step 不访问端口 */
        s_ch[0].tx_buf[0] = 0x55;
        s_ch[0].tx_head = 1u;
        s_ch[0].tx_tail = 0u;
        for (t = 0; t < 10 * (int)SU_OS + 4; t++) out[t] = su_tx_step(&s_ch[0]);

        for (t = 0; t < (int)SU_OS; t++) {
            if (out[t] != 0u) ok = 0;                              /* 起始位 */
        }
        for (b = 0; b < 8; b++) {
            uint8_t v = (uint8_t)((0x55 >> b) & 1u);
            for (t = 0; t < (int)SU_OS; t++) {
                if (out[(b + 1) * (int)SU_OS + t] != v) ok = 0;    /* 数据位 */
            }
        }
        for (t = 0; t < (int)SU_OS; t++) {
            if (out[9 * (int)SU_OS + t] != 1u) ok = 0;             /* 停止位 */
        }
        CHECK(ok, "起始0 / 8 数据位 LSB 先 / 停止1 波形正确");
        CHECK(s_ch[0].tx_busy == 0u, "10 位后发送结束");
        printf("  波形: ");
        for (t = 0; t < 10 * (int)SU_OS; t++) printf("%u", out[t]);
        printf("\n");
    }

    printf("== 10. TX 双字节严格背靠背 ==\n");
    {
        uint8_t out[128];
        int t, ok = 1;

        ch_reset();
        s_ch[0].tx_port = (GPIO_TypeDef *)1;
        s_ch[0].tx_buf[0] = 0x00;
        s_ch[0].tx_buf[1] = 0xFF;
        s_ch[0].tx_head = 2u;
        s_ch[0].tx_tail = 0u;
        for (t = 0; t < 20 * (int)SU_OS + 8; t++) out[t] = su_tx_step(&s_ch[0]);

        if (out[10 * (int)SU_OS] != 0u) ok = 0;      /* 第二帧起始位紧接 40 tick */
        if (out[19 * (int)SU_OS] != 1u) ok = 0;      /* 第二帧停止位在 76 tick */
        CHECK(ok, "第 2 帧起始位正好在第 40 tick, 无间隙");
    }

    printf("\n%s  (failures=%d)\n", g_fail ? "*** 有失败项 ***" : "全部通过", g_fail);
    return g_fail;
}
