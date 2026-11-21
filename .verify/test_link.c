/* 协议层测试: CRC 正确性 + fix 结构字节布局与文档样例一致 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>

/* gps.c / softuart.c 的桩, 使 link.c 可以单独链接 */
#include "gps.h"
#include "softuart.h"

gps_fix_t  g_gps;
gps_stat_t g_gps_stat;

int      gps_casic_baud(uint8_t ch, uint32_t b) { (void)ch; (void)b; return 0; }
int      gps_ubx_cfg_prt(uint8_t ch, uint32_t b) { (void)ch; (void)b; return 0; }
int      gps_casic_rate(uint8_t ch, uint16_t p) { (void)ch; (void)p; return 0; }
int      gps_ubx_cfg_rate(uint8_t ch, uint16_t p) { (void)ch; (void)p; return 0; }
int      gps_casic_mode(uint8_t ch, uint8_t m) { (void)ch; (void)m; return 0; }
int      gps_casic_save(uint8_t ch) { (void)ch; return 0; }
int      gps_ubx_cfg_save(uint8_t ch) { (void)ch; return 0; }
int      gps_send_nmea(uint8_t ch, const char *body) { (void)ch; (void)body; return 0; }
uint16_t nmea_last_line(char *d, uint16_t m) { if (m) d[0] = '\0'; return 0; }
void     gps_clear_stats(void) { }
uint16_t su_ovf_count(uint8_t ch) { (void)ch; return 0; }
uint16_t su_ferr_count(uint8_t ch) { (void)ch; return 0; }
void     su_set_baud(uint32_t b) { (void)b; }
void     su_flush(uint8_t ch) { (void)ch; }
uint32_t millis(void) { return 0; }
void     delay_ms(uint32_t ms) { (void)ms; }
/* f103.h 已为主机端提供 NVIC/SysTick/关中断的空实现 */

#include "../link.c"

static int g_fail;

#define CHECK(cond, fmt, ...) do { \
    if (cond) { printf("  PASS  " fmt "\n", ##__VA_ARGS__); } \
    else { printf("  FAIL  " fmt "  [line %d]\n", ##__VA_ARGS__, __LINE__); g_fail++; } \
} while (0)

static void dump(const char *tag, const uint8_t *p, int n)
{
    int i;
    printf("  %-10s ", tag);
    for (i = 0; i < n; i++) printf("%02X ", p[i]);
    printf("\n");
}

int main(void)
{
    printf("== 1. CRC-16/MODBUS 标准向量 ==\n");
    {
        static const uint8_t v[] = { 0x01, 0x03, 0x00, 0x00, 0x00, 0x01 };
        uint16_t c = link_crc16(v, 6);
        CHECK(c == 0x0A84, "01 03 00 00 00 01 -> 0x%04X (期望 0x0A84)", c);
    }

    printf("== 2. 文档示例帧的 CRC 必须能重算出来 ==\n");
    {
        /* PING 请求 */
        static const uint8_t f1[] = { 0xAA,0x55,0x01,0x01,0x00,0x00,0x50,0x18 };
        /* PING 应答 */
        static const uint8_t f2[] = { 0xAA,0x55,0x81,0x01,0x01,0x00,0x00,0x48,0x22 };
        /* STREAM_ON(200) */
        static const uint8_t f3[] = { 0xAA,0x55,0x22,0x02,0x02,0x00,0xC8,0x00,0x29,0x21 };
        /* SET_BAUD(9600) */
        static const uint8_t f4[] = { 0xAA,0x55,0x10,0x04,0x04,0x00,0x80,0x25,0x00,0x00,0x3D,0x48 };
        /* GET_FIX 请求 */
        static const uint8_t f5[] = { 0xAA,0x55,0x20,0x03,0x00,0x00,0xFB,0xE4 };

        CHECK(link_crc16(&f1[2], 4) == 0x1850, "PING req CRC");
        CHECK(link_crc16(&f2[2], 5) == 0x2248, "PING resp CRC");
        CHECK(link_crc16(&f3[2], 6) == 0x2129, "STREAM_ON CRC");
        CHECK(link_crc16(&f4[2], 8) == 0x483D, "SET_BAUD CRC");
        CHECK(link_crc16(&f5[2], 4) == 0xE4FB, "GET_FIX req CRC");
    }

    printf("== 3. fix 结构字节布局 (36 字节) ==\n");
    {
        link_fix_t f;
        uint8_t    out[LINK_FIX_BYTES];
        static const uint8_t expect[LINK_FIX_BYTES] = {
            0x01, 0x03, 0x08, 0x0A,
            0x36, 0x33, 0xD0, 0x17,     /* lat  = 399520566 */
            0x30, 0xB3, 0x5A, 0x45,     /* lon  = 1163572016 */
            0xB4, 0xD6, 0x01, 0x00,     /* alt  = 120500 */
            0x02, 0x00, 0x00, 0x00,     /* spd  = 2 */
            0x00, 0x00, 0x00, 0x00,     /* crs  = 0 */
            0x48, 0x7C, 0x07, 0x02,     /* utc  = 34045000 */
            0xEA, 0x07,                 /* year = 2026 */
            0x0B, 0x15,                 /* 11-21 */
            0x96, 0x00, 0x00, 0x00      /* age  = 150 */
        };

        f.fix = 1; f.dim = 3; f.sats = 8; f.hdop_x10 = 10;
        f.lat_e7 = 399520566; f.lon_e7 = 1163572016;
        f.alt_mm = 120500; f.speed_mmps = 2; f.course_mdeg = 0;
        f.utc_ms = 34045000u; f.year = 2026; f.month = 11; f.day = 21;
        f.age_ms = 150;

        link_fix_encode(&f, out);
        dump("encode", out, LINK_FIX_BYTES);
        CHECK(sizeof(link_fix_t) == 36u, "结构体 sizeof = %u", (unsigned)sizeof(link_fix_t));
        CHECK(memcmp(out, expect, LINK_FIX_BYTES) == 0, "字节与文档样例逐字节一致");
    }

    printf("== 4. fix 编解码往返 ==\n");
    {
        link_fix_t a, b;
        uint8_t    out[LINK_FIX_BYTES];

        a.fix = 4; a.dim = 3; a.sats = 15; a.hdop_x10 = 7;
        a.lat_e7 = -338666666; a.lon_e7 = -1512000000;   /* 南纬西经 */
        a.alt_mm = -8600; a.speed_mmps = 18520; a.course_mdeg = 274500;
        a.utc_ms = 86399999u; a.year = 2099; a.month = 12; a.day = 31;
        a.age_ms = 0xFFFFFFFFu;

        link_fix_encode(&a, out);
        link_fix_decode(out, &b);
        CHECK(memcmp(&a, &b, sizeof(a)) == 0, "负坐标/极值往返无损");
    }

    printf("== 5. GET_FIX 应答整帧 ==\n");
    {
        /* 文档里的完整帧, 用 link_crc16 复核尾部 */
        static const uint8_t frame[] = {
            0xAA,0x55,0xA0,0x03,0x25,0x00,
            0x00, 0x01,0x03,0x08,0x0A, 0x36,0x33,0xD0,0x17,
            0x30,0xB3,0x5A,0x45, 0xB4,0xD6,0x01,0x00,
            0x02,0x00,0x00,0x00, 0x00,0x00,0x00,0x00,
            0x48,0x7C,0x07,0x02, 0xEA,0x07,0x0B,0x15,
            0x96,0x00,0x00,0x00,
            0xF2,0x13
        };
        uint16_t body = (uint16_t)(4u + 37u);
        uint16_t c = link_crc16(&frame[2], body);
        CHECK(c == 0x13F2, "GET_FIX resp CRC = 0x%04X (期望 0x13F2)", c);
        CHECK(sizeof(frame) == (size_t)(6u + 37u + 2u), "帧长 = 45 字节");
    }

    printf("\n%s  (failures=%d)\n", g_fail ? "*** 有失败项 ***" : "全部通过", g_fail);
    return g_fail;
}
