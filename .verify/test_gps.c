/* 主机端行为测试: 验证 NMEA 解析 / 校验和 / 下行帧组包 */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "gps.h"

static int g_fail;
static char g_sent[512];
static int  g_sent_len;

/* ---- 被 gps.c 依赖的桩 ---- */
uint32_t millis(void) { static uint32_t t = 1000u; t += 100u; return t; }
int16_t  su_read(uint8_t ch) { (void)ch; return -1; }
int su_write(uint8_t ch, const uint8_t *src, uint16_t len)
{
    int i;
    (void)ch;
    for (i = 0; i < (int)len && g_sent_len < (int)sizeof(g_sent) - 1; i++)
        g_sent[g_sent_len++] = (char)src[i];
    g_sent[g_sent_len] = '\0';
    return (int)len;
}

#define CHECK(cond, fmt, ...) do { \
    if (cond) { printf("  PASS  " fmt "\n", ##__VA_ARGS__); } \
    else { printf("  FAIL  " fmt "  [line %d]\n", ##__VA_ARGS__, __LINE__); g_fail++; } \
} while (0)

static void feed(const char *s) { while (*s) nmea_feed((uint8_t)*s++); }

int main(void)
{
    gps_reset();

    printf("== 1. GGA 解析 ==\n");
    feed("$GPGGA,092725.00,3957.1234,N,11621.4321,E,1,08,0.95,120.5,M,-8.6,M,,*4B\r\n");
    CHECK(g_gps.fix == 1, "fix = %u", g_gps.fix);
    CHECK(g_gps.sats == 8, "sats = %u", g_gps.sats);
    CHECK(g_gps.hdop_x10 == 10, "hdop_x10 = %u (期望 10)", g_gps.hdop_x10);
    CHECK(g_gps.alt_mm == 120500, "alt_mm = %ld (期望 120500)", (long)g_gps.alt_mm);
    CHECK(g_gps.lat_e7 == 399520566, "lat_e7 = %ld (期望 399520566)", (long)g_gps.lat_e7);
    CHECK(g_gps.lon_e7 == 1163572016, "lon_e7 = %ld (期望 1163572016)", (long)g_gps.lon_e7);
    CHECK(g_gps.utc_ms == (9u*3600000u + 27u*60000u + 25u*1000u),
          "utc_ms = %lu (期望 34045000)", (unsigned long)g_gps.utc_ms);
    CHECK(g_gps.valid == 1, "valid = %u", g_gps.valid);
    CHECK(g_gps_stat.frame_ok == 1, "frame_ok = %lu", (unsigned long)g_gps_stat.frame_ok);

    printf("== 2. 校验和必须被拒绝 ==\n");
    feed("$GPGGA,092725.00,3957.1234,N,11621.4321,E,1,08,0.95,120.5,M,-8.6,M,,*00\r\n");
    CHECK(g_gps_stat.cksum_err == 1, "cksum_err = %lu (期望 1)",
          (unsigned long)g_gps_stat.cksum_err);
    CHECK(g_gps_stat.frame_ok == 1, "frame_ok 未增加 = %lu",
          (unsigned long)g_gps_stat.frame_ok);

    printf("== 3. RMC: 速度/航向/日期 ==\n");
    feed("$GNRMC,092725.00,A,3957.1234,N,11621.4321,E,0.004,,211126,,,A*6B\r\n");
    CHECK(g_gps.speed_mmps == 2, "speed_mmps = %ld (期望 2)", (long)g_gps.speed_mmps);
    CHECK(g_gps.day == 21 && g_gps.month == 11 && g_gps.year == 2026,
          "date = %u-%02u-%02u", g_gps.year, g_gps.month, g_gps.day);

    printf("== 4. RMC 的 V 状态应被忽略 ==\n");
    {
        int32_t before = g_gps.lat_e7;
        feed("$GNRMC,092725.00,V,,,,,,,211126,,,N*6F\r\n");
        CHECK(g_gps.lat_e7 == before, "V 状态不覆盖位置 (%ld)", (long)g_gps.lat_e7);
    }

    printf("== 5. GSA: 2D/3D ==\n");
    feed("$GNGSA,A,3,01,02,03,,,,,,,,,,1.2,0.9,0.8*2E\r\n");
    CHECK(g_gps.dim == 3, "dim = %u (期望 3)", g_gps.dim);

    printf("== 6. 南纬/西经为负 ==\n");
    feed("$GPGGA,120000.00,3352.0000,S,15112.0000,W,1,05,1.0,10.0,M,0.0,M,,*64\r\n");
    CHECK(g_gps.lat_e7 < 0, "lat_e7 = %ld 应为负", (long)g_gps.lat_e7);
    CHECK(g_gps.lon_e7 < 0, "lon_e7 = %ld 应为负", (long)g_gps.lon_e7);
    CHECK(g_gps.lat_e7 == -338666666, "lat_e7 = %ld (期望 -338666666)", (long)g_gps.lat_e7);

    printf("== 7. 下行帧: $PCAS02,200*1D ==\n");
    g_sent_len = 0; g_sent[0] = '\0';
    gps_casic_rate(0, 200);
    printf("  实际发出: %s", g_sent);
    CHECK(strcmp(g_sent, "$PCAS02,200*1D\r\n") == 0, "组帧与校验正确");

    printf("== 8. 下行帧: $PCFG,RATE,200*22 ==\n");
    g_sent_len = 0; g_sent[0] = '\0';
    gps_pcfg_send(0, "PCFG,RATE,200");
    printf("  实际发出: %s", g_sent);
    CHECK(strcmp(g_sent, "$PCFG,RATE,200*22\r\n") == 0, "自定义控制帧正确");

    printf("== 9. u-blox CFG-PRT 二进制帧 ==\n");
    g_sent_len = 0; g_sent[0] = '\0';
    gps_ubx_cfg_prt(0, 9600);
    {
        int i;
        int ok = (g_sent_len == 28);
        printf("  实际发出(%d 字节): ", g_sent_len);
        for (i = 0; i < g_sent_len; i++) printf("%02X ", (unsigned char)g_sent[i]);
        printf("\n");
        ok = ok && (unsigned char)g_sent[0] == 0xB5 && (unsigned char)g_sent[1] == 0x62;
        ok = ok && (unsigned char)g_sent[2] == 0x06 && (unsigned char)g_sent[3] == 0x00;
        ok = ok && (unsigned char)g_sent[4] == 0x14 && (unsigned char)g_sent[5] == 0x00;
        /* payload 从帧头 6 字节之后开始: [6]=portID [10..13]=mode [14..17]=baud */
        ok = ok && (unsigned char)g_sent[6] == 0x01;
        ok = ok && (unsigned char)g_sent[10] == 0xD0 && (unsigned char)g_sent[11] == 0x08;
        ok = ok && (unsigned char)g_sent[14] == 0x80 && (unsigned char)g_sent[15] == 0x25;
        CHECK(ok, "sync/class/id/len/portID/mode/baud 正确");
        /* Fletcher 复核 */
        {
            unsigned char a = 0, b = 0, cka, ckb;
            for (i = 2; i < 26; i++) { a += g_sent[i]; b += a; }
            cka = (unsigned char)g_sent[26];
            ckb = (unsigned char)g_sent[27];
            CHECK(a == cka && b == ckb, "Fletcher 校验 %02X%02X vs %02X%02X",
                  cka, ckb, a, b);
        }
    }

    printf("\n%s  (failures=%d)\n", g_fail ? "*** 有失败项 ***" : "全部通过", g_fail);
    return g_fail;
}
