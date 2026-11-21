/* =========================================================================
 * main.c - STM32F103C8T6 作为 ESP32-S3 的 UART 从机 + GPS 桥
 *
 * 数据流:
 *
 *   ESP32-S3  --USART1 115200-->  STM32F103  --软串口 9600-->  GPS 模块
 *   (主机)    <--指令/应答--------  (从机)    <--NMEA 数据----
 *
 * 从机职责:
 *   - 收 ESP32 的二进制命令帧 (协议见 link.h / PROTOCOL.md)
 *   - 转发成 GPS 模块认识的 NMEA 配置命令
 *   - 解析 GPS 回传的 NMEA, 打包成定长二进制结构回给 ESP32
 *   - 严格被动: 只有收到请求或主机开了 STREAM 才发送
 *
 * 上电后不主动配置 GPS 模块, 完全听主机安排。
 * ========================================================================= */
#include "board.h"
#include "softuart.h"
#include "gps.h"
#include "link.h"
#include "dbg.h"

/* 1 = 每 5 秒往调试口打一行状态, 排查用; 正式固件可以关掉 */
#define DBG_HEARTBEAT       1

static int8_t s_gps_ch = -1;

int main(void)
{
    uint32_t t_hb;

    clock_config();
    systick_init();
    dbg_init(DBG_BAUD);

    dbg_printf("\r\n");
    dbg_printf("=== F103 GPS bridge (slave) ===\r\n");
    dbg_printf("sysclk=%luHz  esp=%lubps  gps=%lubps  tick=%luHz\r\n",
               (uint32_t)SYS_CLK_HZ, (uint32_t)ESP_BAUD,
               (uint32_t)GPS_BAUD, (uint32_t)(GPS_BAUD * SU_OS));

    /* ---- GPS 侧软串口 ---- */
    if (su_init(GPS_BAUD) != 0) {
        dbg_printf("su_init failed\r\n");
        while (1) {
        }
    }
    s_gps_ch = su_attach(GPS_PORT, GPS_RX_MASK, GPS_TX_MASK);
    if (s_gps_ch < 0) {
        dbg_printf("su_attach failed\r\n");
        while (1) {
        }
    }
    dbg_printf("soft-uart ch%u: RX=PA1 TX=PA2\r\n", (unsigned)s_gps_ch);

    /* ---- ESP32 侧硬件串口 + 协议 ---- */
    gps_reset();
    link_set_gps_ch((uint8_t)s_gps_ch);
    link_init(ESP_BAUD);
    dbg_printf("usart1: PA9(TX) PA10(RX) 115200, waiting for host\r\n");

    t_hb = millis();

    while (1) {
        /* 1. 把 GPS 的 NMEA 全部吃掉并解析 */
        gps_poll((uint8_t)s_gps_ch);

        /* 2. 处理 ESP32 的命令帧 + 周期上报 */
        link_poll();

#if DBG_HEARTBEAT
        /* 3. 低频心跳, 不参与协议 */
        if ((uint32_t)(millis() - t_hb) >= 5000u) {
            t_hb = millis();
            dbg_printf("[hb] fix=%u sats=%u ok=%lu ck=%lu | su ovf=%u ferr=%u\r\n",
                       g_gps.fix, g_gps.sats,
                       g_gps_stat.frame_ok, g_gps_stat.cksum_err,
                       su_ovf_count((uint8_t)s_gps_ch),
                       su_ferr_count((uint8_t)s_gps_ch));
        }
#endif
    }
}

/* =========================================================================
 * 主机没接上时的自测:
 *   把 PA9 和 PA10 短接 (自发自收), 用串口助手往 PA9 发
 *     AA 55 01 01 00 00 50 18      -> PING, 应回复 AA 55 81 01 01 00 00 48 22
 *     AA 55 20 03 00 00 FB E4      -> GET_FIX
 *     AA 55 22 02 02 00 C8 00 29 21 -> STREAM_ON 200ms, 之后每 200ms 收到 0x21
 *   这些字节都是实算 CRC, 直接抄进串口助手的 HEX 发送框即可。
 * ========================================================================= */
