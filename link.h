/* =========================================================================
 * link.h - ESP32-S3(主机) <-> STM32F103(从机) 串口指令集
 *
 * 【角色】ESP32 是主机, 主动发指令; STM32 是从机, 只做应答和按需上报。
 *         STM32 绝不主动发送任何字节, 除非主机开了 STREAM。
 *
 * 【物理层】USART1, 115200 8N1
 *         ESP32 TX -> PA10 (USART1_RX)
 *         ESP32 RX <- PA9  (USART1_TX)
 *
 * 【帧格式】
 *         0     1     2    3     4      5      6..5+LEN     6+LEN  7+LEN
 *       +-----+-----+----+-----+------+------+------------+------+------+
 *       |0xAA |0x55 |CMD | SEQ |LEN_L |LEN_H |  PAYLOAD   |CRC_L |CRC_H |
 *       +-----+-----+----+-----+------+------+------------+------+------+
 *       CRC-16/MODBUS, 初值 0xFFFF, 多项式 0xA001(反射), 覆盖 CMD..PAYLOAD
 *
 * 【应答】主机发 CMD, 从机回 CMD|0x80, payload 第 0 字节是状态码。
 *       CRC 错的帧静默丢弃(不回 NAK), 由主机超时重发。
 * ========================================================================= */
#ifndef __LINK_H
#define __LINK_H

#include "board.h"

/* ---------------------------- 帧常量 ---------------------------- */
#define LINK_SYNC1          0xAAu
#define LINK_SYNC2          0x55u
#define LINK_MAX_PAYLOAD    128u
#define LINK_MAX_FRAME      (6u + LINK_MAX_PAYLOAD + 2u)
#define LINK_RX_RING        256u

/* ---------------------------- 命令码 ---------------------------- */
/* 链路管理 */
#define CMD_PING            0x01u   /* 无 payload -> 空应答               */
#define CMD_GET_VERSION     0x02u   /* 无 -> 4 字节版本                   */
#define CMD_SOFT_RESET      0x03u   /* 无 -> 空, 然后复位                 */

/* GPS 配置 */
#define CMD_SET_BAUD        0x10u   /* u32 波特率                         */
#define CMD_SET_RATE        0x11u   /* u16 更新周期 ms                    */
#define CMD_SET_MODE        0x12u   /* u8  1=GPS 2=北斗 3=双模            */
#define CMD_SAVE_CFG        0x13u   /* 无 -> 写模块 Flash                 */
#define CMD_RAW_CMD         0x14u   /* char[] NMEA body, 不含 $ 和校验    */
#define CMD_SET_PROTO       0x15u   /* u8  1=CASIC(中科微) 2=u-blox       */
#define CMD_GET_CFG         0x16u   /* 无 -> 当前配置回读                 */

/* 数据 */
#define CMD_GET_FIX         0x20u   /* 无 -> fix 结构体                   */
#define CMD_FIX_REPORT      0x21u   /* 从机主动上报用, 主机不发           */
#define CMD_STREAM_ON       0x22u   /* u16 周期 ms (0 等于关闭)           */
#define CMD_STREAM_OFF      0x23u   /* 无                                 */
#define CMD_GET_RAW         0x24u   /* u8 最大长度 -> 最近一帧 NMEA 原文  */

/* 诊断 */
#define CMD_GET_STATS       0x30u   /* 无 -> 统计结构体                   */
#define CMD_CLEAR_STATS     0x31u   /* 无                                 */
#define CMD_GET_DIAG        0x33u   /* 无 -> 32 字节系统状态(排查时基用)  */

#define CMD_REPLY_FLAG      0x80u

/* ---------------------------- 状态码 ---------------------------- */
#define ST_OK               0x00u   /* 成功                               */
#define ST_UNKNOWN_CMD      0x01u   /* 不认识的命令                       */
#define ST_BAD_LEN          0x02u   /* payload 长度不对                   */
#define ST_BAD_PARAM        0x03u   /* 参数越界                           */
#define ST_GPS_FAIL         0x04u   /* GPS 模块无响应/配置失败            */
#define ST_NO_FIX           0x05u   /* 还没定位                           */
#define ST_BUSY             0x06u   /* 上一条配置还在进行                 */
#define ST_UNSUPPORTED      0x07u   /* 当前模块协议不支持                 */

/* ---------------------------- 数据结构 ---------------------------- */
/* fix 应答的 36 字节体, 小端, 无 padding */
typedef struct {
    uint8_t  fix;          /* 0 无解 / 1 单点 / 2 差分 / 4 RTK 固定 / 5 RTK 浮点 */
    uint8_t  dim;          /* 0 未知 / 2 2D / 3 3D                    */
    uint8_t  sats;         /* 参与解算的卫星数                        */
    uint8_t  hdop_x10;     /* HDOP x10                                */
    int32_t  lat_e7;       /* 纬度 1e-7 度, 南纬为负                  */
    int32_t  lon_e7;       /* 经度 1e-7 度, 西经为负                  */
    int32_t  alt_mm;       /* 海拔 mm                                 */
    int32_t  speed_mmps;   /* 地速 mm/s                               */
    int32_t  course_mdeg;  /* 航向 0.001 度                           */
    uint32_t utc_ms;       /* 当日 UTC 毫秒                           */
    uint16_t year;
    uint8_t  month;
    uint8_t  day;
    uint32_t age_ms;       /* 距最近一次有效定位的毫秒数, 主机用它判过期 */
} link_fix_t;

#define LINK_FIX_BYTES      36u
typedef char link_fix_size_check[(sizeof(link_fix_t) == LINK_FIX_BYTES) ? 1 : -1];

/* 统计应答体, 小端 */
typedef struct {
    uint32_t nmea_ok;      /* 校验通过的 NMEA 帧数                    */
    uint32_t nmea_ck;      /* NMEA 校验错                             */
    uint32_t nmea_fld;     /* NMEA 字段错/超长                        */
    uint16_t su_ovf;       /* 软串口 RX 缓冲溢出                      */
    uint16_t su_ferr;      /* 软串口停止位错                          */
    uint16_t uart_ovf;     /* USART1 硬件溢出                         */
    uint16_t crc_err;      /* 主机帧 CRC 错                           */
    uint32_t rx_frames;    /* 收到合法命令帧数                        */
    uint32_t uptime_ms;    /* 运行时长                                */
} link_stats_t;

/* ---------------------------- 接口 ---------------------------- */
void link_init(uint32_t baud);
void link_set_gps_ch(uint8_t ch);       /* main 里 su_attach 后调用   */
void link_poll(void);                   /* 主循环里高频调用           */

/* 反查: 把 36 字节体编成线上格式 */
void link_fix_encode(const link_fix_t *f, uint8_t out[LINK_FIX_BYTES]);
void link_fix_decode(const uint8_t in[LINK_FIX_BYTES], link_fix_t *f);

uint16_t link_crc16(const uint8_t *p, uint16_t n);

#endif /* __LINK_H */
