/* =========================================================================
 * gps.h - NMEA-0183 解析 + GPS 模块控制帧
 *
 * ============================ 帧格式约定 ============================
 *
 * 【A. 上行 GPS -> MCU】  NMEA-0183 文本帧, 9600 8N1
 *
 *   $<talker><type>,<f1>,<f2>,...,<fn>*<hh>\r\n
 *
 *   '$'      帧头
 *   talker   2 字符: GP=GPS, GN=GNSS 组合, BD=北斗, GL=GLONASS
 *   type     3 字符语句类型, 本驱动解析 GGA / RMC / GSA
 *   ','      字段分隔, 空字段表示该项无效
 *   '*'      校验分隔符
 *   hh       校验和 = '$' 与 '*' 之间所有字节的逐字节异或, 2 位大写十六进制
 *   \r\n     帧尾
 *
 *   本驱动实际使用的字段位置:
 *
 *   GGA  $--GGA,utc,lat,N/S,lon,E/W,q,sats,hdop,alt,M,sep,M,age,stn*hh
 *         [1]utc  [2]lat [3]半球 [4]lon [5]半球 [6]定位质量 [7]卫星数
 *         [8]HDOP [9]海拔(米)
 *
 *   RMC  $--RMC,utc,status,lat,N/S,lon,E/W,kn,cog,date,mv,mvE,mode*hh
 *         [1]utc  [2]A=有效/V=无效 [7]地速(节) [8]航向(度) [9]日期ddmmyy
 *
 *   GSA  $--GSA,mode,fixtype,prn01..prn12,pdop,hdop,vdop*hh
 *         [2]1=无解 2=2D 3=3D
 *
 * 【B. 下行 MCU -> GPS】  三类, 按模块型号选一种
 *
 *   B1. 自定义控制帧 (本工程定义, 供调试口/上位机统一入口)
 *       $PCFG,<CMD>,<ARG0>,<ARG1>*<hh>\r\n
 *       以下校验和都是实算值, 可直接发:
 *         $PCFG,RATE,200*22\r\n
 *         $PCFG,NMEA,GGA,RMC*24\r\n
 *         $PCFG,BAUD,38400*3F\r\n
 *
 *   B2. CASIC / 中科微 (ATGM336H、ATGM332D 等, 默认)
 *       $PCAS01,<0..5>*hh   波特率 0=4800 1=9600 2=19200 3=38400 4=57600 5=115200
 *       $PCAS02,<ms>*hh     更新周期 1000/500/200/100
 *       $PCAS03,<掩码>*hh   NMEA 语句输出使能
 *       $PCAS04,<1|2|3>*hh  1=GPS 2=BDS 3=GPS+BDS
 *       $PCAS00*hh          参数存 Flash
 *       实例: $PCAS02,200*1D\r\n  $PCAS04,3*1A\r\n  $PCAS00*01\r\n
 *
 *   B3. u-blox (NEO-6M/7M/8M、MAX-M8 等), UBX 二进制帧
 *       B5 62 <cls> <id> <lenL> <lenH> <payload...> <ckA> <ckB>
 *       校验: Fletcher, ckA/ckB 累加范围 = cls..payload 末字节
 * ====================================================================
 */
#ifndef __GPS_H
#define __GPS_H

#include <stdint.h>

/* ---------------------------- 解析结果 ---------------------------- */
typedef struct {
    /* 位置: 全部整型定点, Cortex-M3 无 FPU 也不吃性能 */
    int32_t  lat_e7;         /* 纬度  1e-7 度, 南纬为负 */
    int32_t  lon_e7;         /* 经度  1e-7 度, 西经为负 */
    int32_t  alt_mm;         /* 海拔  mm (相对大地水准面) */
    int32_t  speed_mmps;     /* 地速  mm/s */
    int32_t  course_mdeg;    /* 航向  0.001 度, 正北 0, 顺时针 */

    /* 时间 */
    uint32_t utc_ms;         /* 当日 UTC 毫秒 */
    uint16_t year;           /* 20xx */
    uint8_t  month;
    uint8_t  day;

    /* 状态 */
    uint8_t  fix;            /* 0=无解 1=单点 2=差分 4=RTK固定 5=RTK浮点 */
    uint8_t  dim;            /* 0=未知 2=2D 3=3D (来自 GSA) */
    uint8_t  sats;           /* 参与解算卫星数 */
    uint8_t  hdop_x10;       /* HDOP x10 */
    uint8_t  valid;          /* 至少成功解出过一次有效定位 */

    /* 本机时间戳 */
    uint32_t stamp_ms;       /* 最近一次 GGA 有效定位 */
    uint32_t rmc_ms;         /* 最近一次 RMC 有效帧   */
    uint32_t gga_ms;         /* 最近一次 GGA 有效帧   */
} gps_fix_t;

/* ---------------------------- 统计 ---------------------------- */
typedef struct {
    uint32_t frame_ok;       /* 校验通过的帧 */
    uint32_t cksum_err;      /* 校验和错 */
    uint32_t field_err;      /* 缺 '*', 字段不足 */
    uint32_t line_ovf;       /* 单行超长丢弃 */
} gps_stat_t;

extern gps_fix_t  g_gps;
extern gps_stat_t g_gps_stat;

/* ---------------------------- 接收 ---------------------------- */
void gps_reset(void);
void gps_clear_stats(void);
void nmea_feed(uint8_t byte);              /* 逐字节喂入解析器 */
void gps_poll(uint8_t ch);                 /* 从软串口 ch 拉空数据并解析 */

/* 取最近一帧校验通过的 NMEA 原文(含 '$' 与 '*hh', 不含 CRLF)。
 * 返回写入 dst 的字节数(不含结尾 0), 0 表示还没收到过。 */
uint16_t nmea_last_line(char *dst, uint16_t max);

/* ---------------------------- 发送 ---------------------------- */
/* 组 "$<body>*<hh>\r\n" 并发出, 自动算 XOR 校验。返回实际入队字节数。 */
int  gps_send_nmea(uint8_t ch, const char *body);

/* 自定义控制帧 $PCFG,... 的两个便捷封装 */
int  gps_pcfg_send(uint8_t ch, const char *body);

/* CASIC / 中科微 */
int  gps_casic_baud(uint8_t ch, uint32_t baud);
int  gps_casic_rate(uint8_t ch, uint16_t period_ms);
int  gps_casic_mode(uint8_t ch, uint8_t mode);
int  gps_casic_save(uint8_t ch);
int  gps_casic_version(uint8_t ch);

/* u-blox UBX */
int  gps_ubx_send(uint8_t ch, uint8_t cls, uint8_t id,
                  const uint8_t *payload, uint16_t len);
int  gps_ubx_cfg_prt(uint8_t ch, uint32_t baud);
int  gps_ubx_cfg_rate(uint8_t ch, uint16_t period_ms);
int  gps_ubx_cfg_save(uint8_t ch);         /* CFG-CFG, 写模块 Flash */

/* ---------------------------- 输出 ---------------------------- */
int32_t gps_lat_e7(void);
int32_t gps_lon_e7(void);
float   gps_lat_deg(void);                 /* 需要浮点, 不用可删 */
float   gps_lon_deg(void);

#endif /* __GPS_H */
