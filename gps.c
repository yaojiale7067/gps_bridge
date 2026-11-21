/* =========================================================================
 * gps.c - NMEA-0183 解析 + 模块控制
 * ========================================================================= */
#include "gps.h"
#include "softuart.h"
#include "board.h"

/* ------------------------------ 内部状态 ------------------------------ */
#define NMEA_LINE_MAX   100u
#define NMEA_MAX_FLD    20u
#define NMEA_BODY_MAX   80u

static char     s_line[NMEA_LINE_MAX + 1u];
static uint8_t  s_len;
static char    *s_fld[NMEA_MAX_FLD];
static uint8_t  s_nfld;

/* 最近一帧校验通过的 NMEA 原文(含 '$' 和 '*hh', 不含 CRLF), 供 CMD_GET_RAW 回传 */
static char     s_last[NMEA_LINE_MAX + 1u];
static uint16_t s_last_len;

gps_fix_t   g_gps;
gps_stat_t  g_gps_stat;

static const uint32_t s_pow10[8] = {
    1u, 10u, 100u, 1000u, 10000u, 100000u, 1000000u, 10000000u
};

/* ------------------------------ 小工具 ------------------------------ */
static uint8_t str_len(const char *s)
{
    uint8_t n = 0u;
    while (s[n] != '\0' && n < 200u) {
        n++;
    }
    return n;
}

static uint8_t str_eq(const char *a, const char *b)
{
    while (*a != '\0' && *b != '\0') {
        if (*a != *b) {
            return 0u;
        }
        a++;
        b++;
    }
    return (uint8_t)(*a == *b);
}

/* 判断 "$GNGGA" 这类语句名的最后 3 个字符 */
static uint8_t sentence_is(const char *s, const char *tail)
{
    uint8_t n = str_len(s);
    if (n < 6u) {
        return 0u;
    }
    return str_eq(&s[n - 3u], tail);
}

static char hex_char(uint8_t v)
{
    if (v < 10u) {
        return (char)('0' + (char)v);
    }
    return (char)('A' + (char)(v - 10u));
}

static uint8_t hex_val(char c)
{
    if (c >= '0' && c <= '9') {
        return (uint8_t)(c - '0');
    }
    if (c >= 'A' && c <= 'F') {
        return (uint8_t)(c - 'A' + 10u);
    }
    if (c >= 'a' && c <= 'f') {
        return (uint8_t)(c - 'a' + 10u);
    }
    return 0xFFu;
}

static uint8_t hex_byte(const char *p, uint8_t *out)
{
    uint8_t hi = hex_val(p[0]);
    uint8_t lo = hex_val(p[1]);

    if (hi == 0xFFu || lo == 0xFFu) {
        return 0u;
    }
    *out = (uint8_t)((hi << 4) | lo);
    return 1u;
}

/* "08" -> 8; ok=0 表示字段为空/非法 */
static uint32_t parse_u32(const char *s, uint8_t *ok)
{
    uint32_t v   = 0u;
    uint8_t  any = 0u;

    if (s == 0) {
        *ok = 0u;
        return 0u;
    }
    while (*s >= '0' && *s <= '9') {
        v = v * 10u + (uint32_t)(*s - '0');
        s++;
        any = 1u;
    }
    *ok = any;
    return v;
}

/* "120.5" + frac=3 -> 120500; "-8.6" + frac=3 -> -8600; 空 -> ok=0 */
static int32_t parse_fixed(const char *s, uint8_t frac, uint8_t *ok)
{
    int32_t ip  = 0;
    int32_t fp  = 0;
    uint8_t n   = 0u;
    uint8_t neg = 0u;
    uint8_t any = 0u;

    *ok = 0u;
    if (s == 0 || *s == '\0') {
        return 0;
    }
    if (frac > 7u) {
        frac = 7u;
    }
    if (*s == '-') {
        neg = 1u;
        s++;
    } else if (*s == '+') {
        s++;
    }
    while (*s >= '0' && *s <= '9') {
        ip = ip * 10 + (int32_t)(*s - '0');
        s++;
        any = 1u;
    }
    if (*s == '.') {
        s++;
        while (*s >= '0' && *s <= '9' && n < frac) {
            fp = fp * 10 + (int32_t)(*s - '0');
            s++;
            n++;
            any = 1u;
        }
    }
    if (any == 0u) {
        return 0;
    }
    while (n < frac) {
        fp *= 10;
        n++;
    }
    *ok = 1u;
    {
        int32_t v = ip * (int32_t)s_pow10[frac] + fp;
        return neg ? -v : v;
    }
}

/*
 * ddmm.mmmm -> 1e-7 度
 *   deg_digits: 纬度 2 位, 经度 3 位
 *   换算: v = deg*1e7 + (min*1e4 + frac) * 1000 / 60
 *   精度损失 < 1 个单位 (约 1cm), 足够
 */
static int32_t parse_coord(const char *s, uint8_t deg_digits, char hemi)
{
    uint32_t deg  = 0u;
    uint32_t minu = 0u;
    uint32_t frac = 0u;
    uint8_t  i;
    uint8_t  nd = 0u;
    uint8_t  dot = 0u;
    int32_t  v;

    if (s == 0 || s[0] == '\0') {
        return 0;
    }
    for (i = 0u; i < deg_digits; i++) {
        if (s[i] < '0' || s[i] > '9') {
            return 0;
        }
        deg = deg * 10u + (uint32_t)(s[i] - '0');
    }
    s += deg_digits;

    while (*s != '\0') {
        if (*s == '.') {
            dot = 1u;
        } else if (*s >= '0' && *s <= '9') {
            if (dot == 0u) {
                minu = minu * 10u + (uint32_t)(*s - '0');
            } else if (nd < 4u) {
                frac = frac * 10u + (uint32_t)(*s - '0');
                nd++;
            }
        }
        s++;
    }
    while (nd < 4u) {
        frac *= 10u;
        nd++;
    }

    v = (int32_t)(deg * 10000000u + ((minu * 10000u + frac) * 1000u) / 60u);
    if (hemi == 'S' || hemi == 'W') {
        v = -v;
    }
    return v;
}

static void parse_utc(const char *s)
{
    uint8_t i;

    if (s == 0 || str_len(s) < 6u) {
        return;
    }
    for (i = 0u; i < 6u; i++) {
        if (s[i] < '0' || s[i] > '9') {
            return;
        }
    }
    g_gps.utc_ms = (uint32_t)((s[0] - '0') * 10 + (s[1] - '0')) * 3600000u
                 + (uint32_t)((s[2] - '0') * 10 + (s[3] - '0')) * 60000u
                 + (uint32_t)((s[4] - '0') * 10 + (s[5] - '0')) * 1000u;
}

static void parse_date(const char *s)
{
    uint8_t i;

    if (s == 0 || str_len(s) < 6u) {
        return;
    }
    for (i = 0u; i < 6u; i++) {
        if (s[i] < '0' || s[i] > '9') {
            return;
        }
    }
    g_gps.day   = (uint8_t)((s[0] - '0') * 10 + (s[1] - '0'));
    g_gps.month = (uint8_t)((s[2] - '0') * 10 + (s[3] - '0'));
    g_gps.year  = (uint16_t)(2000 + (s[4] - '0') * 10 + (s[5] - '0'));
}

/* ------------------------------ 字段切分 ------------------------------ */
static void nmea_split(char *s)
{
    s_nfld = 0u;
    if (*s == '\0') {
        return;
    }
    s_fld[s_nfld++] = s;

    for (; *s != '\0'; s++) {
        if (*s == ',') {
            *s = '\0';
            if (s_nfld < NMEA_MAX_FLD) {
                s_fld[s_nfld++] = s + 1;
            }
        } else if (*s == '*') {
            *s = '\0';
            break;
        }
    }
}

/* ------------------------------ 语句处理 ------------------------------ */
static void handle_gga(void)
{
    uint8_t  ok;
    uint32_t q;
    int32_t  t;

    if (s_nfld < 10u) {
        g_gps_stat.field_err++;
        return;
    }
    parse_utc(s_fld[1]);

    q = parse_u32(s_fld[6], &ok);
    if (ok == 0u) {
        return;
    }
    g_gps.fix = (uint8_t)q;

    if (q == 0u) {
        /* 无定位: 位置字段无意义, 保留旧值, 只更新状态 */
        g_gps.sats = 0u;
        return;
    }

    g_gps.lat_e7 = parse_coord(s_fld[2], 2u, s_fld[3][0]);
    g_gps.lon_e7 = parse_coord(s_fld[4], 3u, s_fld[5][0]);
    g_gps.sats   = (uint8_t)parse_u32(s_fld[7], &ok);

    /* HDOP: 先按 2 位小数解析再四舍五入到 1 位, "0.95" -> 10 (即 1.0) */
    t = parse_fixed(s_fld[8], 2u, &ok);
    if (ok != 0u) {
        g_gps.hdop_x10 = (uint8_t)((t + 5) / 10);
    }

    g_gps.alt_mm = parse_fixed(s_fld[9], 3u, &ok);

    g_gps.gga_ms   = millis();
    g_gps.stamp_ms = g_gps.gga_ms;
    g_gps.valid    = 1u;
}

static void handle_rmc(void)
{
    uint8_t  ok;
    int32_t  kn_x1000;
    int32_t  cog;

    if (s_nfld < 10u) {
        g_gps_stat.field_err++;
        return;
    }
    /* [2] 状态位: A 有效, V 无效 */
    if (s_fld[2][0] != 'A') {
        return;
    }
    parse_utc(s_fld[1]);
    parse_date(s_fld[9]);

    g_gps.lat_e7 = parse_coord(s_fld[3], 2u, s_fld[4][0]);
    g_gps.lon_e7 = parse_coord(s_fld[5], 3u, s_fld[6][0]);

    /* 地速: 节 -> mm/s, 1kn = 514.444mm/s, 用 /1000 消掉定点小数 */
    kn_x1000 = parse_fixed(s_fld[7], 3u, &ok);
    if (ok != 0u) {
        g_gps.speed_mmps = (kn_x1000 * 514) / 1000;
    }

    /* 航向: 度 -> 0.001 度 */
    cog = parse_fixed(s_fld[8], 3u, &ok);
    if (ok != 0u) {
        g_gps.course_mdeg = cog;
    }

    g_gps.rmc_ms = millis();
}

static void handle_gsa(void)
{
    uint8_t ok;
    uint32_t t;

    if (s_nfld < 4u) {
        return;
    }
    t = parse_u32(s_fld[2], &ok);
    if (ok != 0u) {
        g_gps.dim = (uint8_t)t;         /* 1=无解 2=2D 3=3D */
    }
}

static void nmea_handle(char *s)
{
    char    *star;
    uint8_t  sum = 0u;
    uint8_t  got = 0u;
    uint8_t  i;

    if (s[0] != '$') {
        return;
    }

    star = 0;
    for (i = 1u; s[i] != '\0'; i++) {
        if (s[i] == '*') {
            star = &s[i];
            break;
        }
    }
    if (star == 0) {
        g_gps_stat.field_err++;
        return;
    }

    for (i = 1u; &s[i] != star; i++) {
        sum ^= (uint8_t)s[i];
    }

    if (star[1] == '\0' || star[2] == '\0') {
        g_gps_stat.cksum_err++;
        return;
    }
    if (hex_byte(&star[1], &got) == 0u || got != sum) {
        g_gps_stat.cksum_err++;
        return;
    }

    g_gps_stat.frame_ok++;

    /* 存档原文: 必须在 nmea_split 破坏字段之前 */
    {
        uint8_t k;
        for (k = 0u; k < s_len && k < (uint8_t)NMEA_LINE_MAX; k++) {
            s_last[k] = s_line[k];
        }
        s_last[k]    = '\0';
        s_last_len   = (uint16_t)k;
    }

    *star = '\0';                        /* 截掉校验段 */
    nmea_split(s);

    if (s_nfld == 0u) {
        return;
    }

    if (sentence_is(s_fld[0], "GGA")) {
        handle_gga();
    } else if (sentence_is(s_fld[0], "RMC")) {
        handle_rmc();
    } else if (sentence_is(s_fld[0], "GSA")) {
        handle_gsa();
    }
    /* GSV / GLL / VTG / TXT 等: 不需要, 直接丢 */
}

/* ------------------------------ 接收接口 ------------------------------ */
void gps_reset(void)
{
    uint8_t  *p = (uint8_t *)&g_gps;
    uint8_t  *q = (uint8_t *)&g_gps_stat;
    uint16_t  i;
    uint16_t  n;

    n = (uint16_t)sizeof(g_gps);
    for (i = 0u; i < n; i++) {
        p[i] = 0u;
    }
    n = (uint16_t)sizeof(g_gps_stat);
    for (i = 0u; i < n; i++) {
        q[i] = 0u;
    }
    s_len      = 0u;
    s_last_len = 0u;
    s_last[0]  = '\0';
}

void gps_clear_stats(void)
{
    uint8_t *q = (uint8_t *)&g_gps_stat;
    uint16_t i;

    for (i = 0u; i < (uint16_t)sizeof(g_gps_stat); i++) {
        q[i] = 0u;
    }
}

uint16_t nmea_last_line(char *dst, uint16_t max)
{
    uint16_t n = s_last_len;
    uint16_t i;

    if (dst == 0 || max < 2u) {
        return 0u;
    }
    if (n > (uint16_t)(max - 1u)) {
        n = (uint16_t)(max - 1u);
    }
    for (i = 0u; i < n; i++) {
        dst[i] = s_last[i];
    }
    dst[n] = '\0';
    return n;
}

void nmea_feed(uint8_t byte)
{
    char c = (char)byte;

    if (c == '$') {
        s_len = 0u;
        s_line[s_len++] = c;
    } else if (c == '\r') {
        /* 丢弃 */
    } else if (c == '\n') {
        if (s_len > 0u) {
            s_line[s_len] = '\0';
            nmea_handle(s_line);
        }
        s_len = 0u;
    } else {
        if (s_len < NMEA_LINE_MAX) {
            s_line[s_len++] = c;
        } else {
            g_gps_stat.line_ovf++;
            s_len = 0u;
        }
    }
}

void gps_poll(uint8_t ch)
{
    int16_t b;

    while ((b = su_read(ch)) >= 0) {
        nmea_feed((uint8_t)b);
    }
}

/* ------------------------------ 发送接口 ------------------------------ */
int gps_send_nmea(uint8_t ch, const char *body)
{
    uint8_t     buf[NMEA_BODY_MAX + 8u];
    uint8_t     n  = 0u;
    uint8_t     ck = 0u;
    const char *p;

    if (body == 0) {
        return -1;
    }

    buf[n++] = '$';
    for (p = body; *p != '\0'; p++) {
        if (n >= (uint8_t)NMEA_BODY_MAX) {
            return -1;
        }
        buf[n++] = (uint8_t)*p;
        ck ^= (uint8_t)*p;
    }
    buf[n++] = '*';
    buf[n++] = (uint8_t)hex_char((uint8_t)(ck >> 4));
    buf[n++] = (uint8_t)hex_char((uint8_t)(ck & 0x0Fu));
    buf[n++] = '\r';
    buf[n++] = '\n';

    return su_write(ch, buf, n);
}

int gps_pcfg_send(uint8_t ch, const char *body)
{
    return gps_send_nmea(ch, body);
}

/* 拼 "PREFIX" + 数字 */
static uint8_t u32_put(char *dst, uint8_t pos, uint32_t v)
{
    char    tmp[11];
    uint8_t n = 0u;

    if (v == 0u) {
        tmp[n++] = '0';
    } else {
        while (v != 0u && n < 10u) {
            tmp[n++] = (char)('0' + (v % 10u));
            v /= 10u;
        }
    }
    while (n != 0u) {
        dst[pos++] = tmp[--n];
    }
    return pos;
}

static uint8_t str_put(char *dst, uint8_t pos, const char *src)
{
    while (*src != '\0' && pos < 40u) {
        dst[pos++] = *src++;
    }
    return pos;
}

/* ------------------------------ CASIC / 中科微 ------------------------------ */
int gps_casic_baud(uint8_t ch, uint32_t baud)
{
    char    body[24];
    uint8_t n = 0u;
    uint8_t code;

    switch (baud) {
    case 4800:   code = 0u; break;
    case 9600:   code = 1u; break;
    case 19200:  code = 2u; break;
    case 38400:  code = 3u; break;
    case 57600:  code = 4u; break;
    case 115200: code = 5u; break;
    default:     return -1;
    }
    n = str_put(body, n, "PCAS01,");
    n = u32_put(body, n, (uint32_t)code);
    body[n] = '\0';
    return gps_send_nmea(ch, body);
}

int gps_casic_rate(uint8_t ch, uint16_t period_ms)
{
    char    body[24];
    uint8_t n = 0u;

    n = str_put(body, n, "PCAS02,");
    n = u32_put(body, n, (uint32_t)period_ms);
    body[n] = '\0';
    return gps_send_nmea(ch, body);
}

int gps_casic_mode(uint8_t ch, uint8_t mode)
{
    char    body[24];
    uint8_t n = 0u;

    n = str_put(body, n, "PCAS04,");
    n = u32_put(body, n, (uint32_t)mode);
    body[n] = '\0';
    return gps_send_nmea(ch, body);
}

int gps_casic_save(uint8_t ch)
{
    return gps_send_nmea(ch, "PCAS00");
}

int gps_casic_version(uint8_t ch)
{
    return gps_send_nmea(ch, "PCAS06,0");
}

/* ------------------------------ u-blox UBX ------------------------------ */
int gps_ubx_send(uint8_t ch, uint8_t cls, uint8_t id,
                 const uint8_t *payload, uint16_t len)
{
    uint8_t  hdr[6];
    uint8_t  ck[2];
    uint8_t  a = 0u;
    uint8_t  b = 0u;
    uint16_t i;

    hdr[0] = 0xB5u;
    hdr[1] = 0x62u;
    hdr[2] = cls;
    hdr[3] = id;
    hdr[4] = (uint8_t)(len & 0xFFu);
    hdr[5] = (uint8_t)(len >> 8);

    /* Fletcher: 同步字节 B5 62 不参与 */
    for (i = 2u; i < 6u; i++) {
        a = (uint8_t)(a + hdr[i]);
        b = (uint8_t)(b + a);
    }
    for (i = 0u; i < len; i++) {
        a = (uint8_t)(a + payload[i]);
        b = (uint8_t)(b + a);
    }
    ck[0] = a;
    ck[1] = b;

    if (su_write(ch, hdr, 6u) != 6) {
        return -1;
    }
    if (len != 0u && su_write(ch, payload, len) != (int)len) {
        return -1;
    }
    if (su_write(ch, ck, 2u) != 2) {
        return -1;
    }
    return 0;
}

/* CFG-PRT: 配置 UART1 波特率和帧格式 */
int gps_ubx_cfg_prt(uint8_t ch, uint32_t baud)
{
    uint8_t p[20];

    p[0]  = 1u;               /* portID: 1 = UART1 */
    p[1]  = 0u;               /* reserved */
    p[2]  = 0u;               /* txReady */
    p[3]  = 0u;
    p[4]  = 0xD0u;            /* mode = 0x000008D0: 8 数据位, 无校验, 1 停止位 */
    p[5]  = 0x08u;
    p[6]  = 0u;
    p[7]  = 0u;
    p[8]  = (uint8_t)(baud);  /* baudRate, 小端 */
    p[9]  = (uint8_t)(baud >> 8);
    p[10] = (uint8_t)(baud >> 16);
    p[11] = (uint8_t)(baud >> 24);
    p[12] = 0x07u;            /* inProtoMask: UBX | NMEA | RTCM */
    p[13] = 0x00u;
    p[14] = 0x03u;            /* outProtoMask: UBX | NMEA */
    p[15] = 0x00u;
    p[16] = 0u;               /* flags */
    p[17] = 0u;
    p[18] = 0u;               /* reserved5 */
    p[19] = 0u;

    return gps_ubx_send(ch, 0x06u, 0x00u, p, 20u);
}

/* CFG-RATE: 更新周期 (ms) */
int gps_ubx_cfg_rate(uint8_t ch, uint16_t period_ms)
{
    uint8_t p[6];

    p[0] = (uint8_t)(period_ms & 0xFFu);
    p[1] = (uint8_t)(period_ms >> 8);
    p[2] = 0x01u;             /* navRate = 1 */
    p[3] = 0x00u;
    p[4] = 0x01u;             /* timeRef = 1 (GPS time) */
    p[5] = 0x00u;

    return gps_ubx_send(ch, 0x06u, 0x08u, p, 6u);
}

/* CFG-CFG: 把当前配置写进模块 Flash, 掉电保留 (NEO-6M 需要这条) */
int gps_ubx_cfg_save(uint8_t ch)
{
    uint8_t p[12];

    p[0]  = 0x00u; p[1]  = 0x00u;   /* clearMask = 0 */
    p[2]  = 0x00u; p[3]  = 0x00u;
    p[4]  = 0xFFu; p[5]  = 0xFFu;   /* saveMask  = 0xFFFF, 全部保存 */
    p[6]  = 0x00u; p[7]  = 0x00u;
    p[8]  = 0x00u; p[9]  = 0x00u;   /* loadMask  = 0 */
    p[10] = 0x00u; p[11] = 0x00u;

    return gps_ubx_send(ch, 0x06u, 0x09u, p, 12u);
}

/* ------------------------------ 输出辅助 ------------------------------ */
int32_t gps_lat_e7(void)
{
    return g_gps.lat_e7;
}

int32_t gps_lon_e7(void)
{
    return g_gps.lon_e7;
}

float gps_lat_deg(void)
{
    return (float)g_gps.lat_e7 / 10000000.0f;
}

float gps_lon_deg(void)
{
    return (float)g_gps.lon_e7 / 10000000.0f;
}
