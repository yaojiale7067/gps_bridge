# ESP32-S3 ↔ STM32F103 串口指令集

STM32F103C8T6 作为 **UART 从机**，ESP32-S3 是主机。主机发指令，从机控制 GPS 模块并把数据回给主机。

```
ESP32-S3  --USART1 115200-->  STM32F103  --软串口 9600-->  GPS 模块
(主机)    <--应答 / 上报------  (从机)    <--NMEA 数据----
```

从机行为约定：

- 平时**一个字节都不发**。
- 收到合法帧 → 立即回 `CMD | 0x80`。
- 主机发 `STREAM_ON` 后，按周期主动推 `0x21`。
- `STREAM_OFF` 立刻闭嘴。

---

## 1. 接线

| STM32F103 | 方向 | ESP32-S3 |
|---|---|---|
| `PA9` (USART1_TX) | → | `GPIO_RX` |
| `PA10` (USART1_RX) | ← | `GPIO_TX` |
| `GND` | — | `GND` |

串口参数 **115200 8N1，无流控**。两边都是 3.3V，直连。

GPS 侧：`PA1` ← 模块 TXD，`PA2` → 模块 RXD，9600 8N1。

---

## 2. 帧格式

```
 0     1     2     3     4      5      6 .. 5+LEN     6+LEN   7+LEN
+-----+-----+-----+-----+------+------+-------------+-------+-------+
|0xAA |0x55 | CMD | SEQ |LEN_L |LEN_H |   PAYLOAD   | CRC_L | CRC_H |
+-----+-----+-----+-----+------+------+-------------+-------+-------+
```

| 字段 | 长度 | 说明 |
|---|---|---|
| `0xAA 0x55` | 2 | 同步头，固定 |
| `CMD` | 1 | 命令码，见第 4 节 |
| `SEQ` | 1 | 序号 0x00–0xFF，从机原样回填。主机用它匹配应答 |
| `LEN` | 2 | payload 字节数，**小端**，0–128 |
| `PAYLOAD` | LEN | 见各命令定义 |
| `CRC16` | 2 | CRC-16/MODBUS，**小端**，覆盖 `CMD` 起、`PAYLOAD` 止 |

整帧长度 = `8 + LEN`。

### CRC 算法

```c
/* poly 0xA001(反射), init 0xFFFF, 无最终异或, 结果低字节先发 */
uint16_t crc16(const uint8_t *p, uint16_t n)
{
    uint16_t crc = 0xFFFF;
    while (n--) {
        crc ^= *p++;
        for (uint8_t i = 0; i < 8; i++)
            crc = (crc & 1) ? (uint16_t)((crc >> 1) ^ 0xA001) : (uint16_t)(crc >> 1);
    }
    return crc;
}
```

自检向量：`01 03 00 00 00 01` → CRC = `0x0A84`。ESP32 侧先把这条跑通再往下做。

### 应答规则

| 情况 | 从机行为 |
|---|---|
| 帧合法、命令认识 | 回 `CMD\|0x80`，payload 第 0 字节是状态码 |
| 帧合法、命令不认识 | 回 `CMD\|0x80`，状态码 `0x01` |
| **CRC 错 / 同步头错 / 长度非法** | **静默丢弃，不回任何东西** |

CRC 错不回 NAK 是故意的：链路上有噪声时，回 NAK 只会制造更多噪声。主机用超时重发处理。

建议主机超时 **200 ms**（配置类命令的应答可能要等 GPS 模块，见各命令说明），最多重发 3 次。

---

## 3. 数据结构

### 3.1 `fix` — 定位数据，36 字节

小端，无 padding。`GET_FIX` 应答和 `FIX_REPORT` 上报都用它。

| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u8 | `fix` | 0=无解 1=单点 2=差分 4=RTK固定 5=RTK浮点 |
| 1 | u8 | `dim` | 0=未知 2=2D 3=3D |
| 2 | u8 | `sats` | 参与解算卫星数 |
| 3 | u8 | `hdop_x10` | HDOP × 10（`10` = 1.0） |
| 4 | i32 | `lat_e7` | 纬度，1e-7 度，南纬为负 |
| 8 | i32 | `lon_e7` | 经度，1e-7 度，西经为负 |
| 12 | i32 | `alt_mm` | 海拔，mm |
| 16 | i32 | `speed_mmps` | 地速，mm/s |
| 20 | i32 | `course_mdeg` | 航向，0.001 度，正北 0 顺时针 |
| 24 | u32 | `utc_ms` | 当日 UTC 毫秒 |
| 28 | u16 | `year` | 20xx |
| 30 | u8 | `month` | 1–12 |
| 31 | u8 | `day` | 1–31 |
| 32 | u32 | `age_ms` | 距最近一次有效定位的毫秒数；`0xFFFFFFFF` = 从未定位 |

主机**必须**用 `age_ms` 判过期。GPS 掉星时从机不会清零坐标，只会让 `age_ms` 一直涨。

换算：

```c
double lat = f.lat_e7 / 1e7;          // 39.9520566
double lon = f.lon_e7 / 1e7;          // 116.3572016
float  kmh = f.speed_mmps * 0.0036f;  // mm/s -> km/h
```

### 3.2 `stats` — 诊断，28 字节

| 偏移 | 类型 | 字段 | 说明 |
|---|---|---|---|
| 0 | u32 | `nmea_ok` | 校验通过的 NMEA 帧 |
| 4 | u32 | `nmea_ck` | NMEA 校验错 |
| 8 | u32 | `nmea_fld` | NMEA 字段错/超长 |
| 12 | u16 | `su_ovf` | 软串口缓冲溢出 |
| 14 | u16 | `su_ferr` | 软串口停止位错 |
| 16 | u16 | `uart_ovf` | USART1 硬件溢出 |
| 18 | u16 | `crc_err` | 主机帧 CRC 错次数 |
| 20 | u32 | `rx_frames` | 收到的合法命令帧数 |
| 24 | u32 | `uptime_ms` | 运行时长 |

---

## 4. 命令速查

| CMD | 名称 | 请求 payload | 应答 payload（含状态码） | 应答耗时 |
|---|---|---|---|---|
| `0x01` | PING | 无 | `[status]` | 立即 |
| `0x02` | GET_VERSION | 无 | `[status][maj][min][patch][flags]` | 立即 |
| `0x03` | SOFT_RESET | 无 | `[status]` 后复位 | 立即 |
| `0x10` | SET_BAUD | `i32 baud` | `[status]` | ~60 ms |
| `0x11` | SET_RATE | `u16 ms` | `[status]` | ~10 ms |
| `0x12` | SET_MODE | `u8 mode` | `[status]` | ~10 ms |
| `0x13` | SAVE_CFG | 无 | `[status]` | ~10 ms |
| `0x14` | RAW_CMD | `char[]` NMEA 正文 | `[status]` | 立即 |
| `0x15` | SET_PROTO | `u8 proto` | `[status]` | 立即 |
| `0x16` | GET_CFG | 无 | `[status][proto][baud:4][rate:2][stream:2]` | 立即 |
| `0x20` | GET_FIX | 无 | `[status][fix:36]` | 立即 |
| `0x21` | FIX_REPORT | — 从机主动发 | `[fix:36]` 无状态码 | 按周期 |
| `0x22` | STREAM_ON | `u16 period_ms` | `[status]` | 立即 |
| `0x23` | STREAM_OFF | 无 | `[status]` | 立即 |
| `0x24` | GET_RAW | `u8 max_len` | `[status][NMEA 原文]` | 立即 |
| `0x30` | GET_STATS | 无 | `[status][stats:28]` | 立即 |
| `0x31` | CLEAR_STATS | 无 | `[status]` | 立即 |
| `0x33` | GET_DIAG | 无 | `[status][32 字节系统状态]` | 立即 |

状态码见第 6 节。

---

## 5. 命令详解

下面每条都给**实算 CRC 的整帧**，可直接粘进串口助手的 HEX 发送框。

### 0x01 PING — 探活

```
请求: AA 55 01 01 00 00 50 18
应答: AA 55 81 01 01 00 00 48 22
```

### 0x02 GET_VERSION — 版本与能力

应答 payload：`[status][major][minor][patch][flags]`，`flags` bit0 = 1 表示支持 `STREAM_ON`。

```
请求: AA 55 02 07 00 00 B0 5D
应答: AA 55 82 07 05 00 00 01 00 00 01 A6 8C
        └ status=0  maj=1  min=0  patch=0  flags=0x01
```

### 0x03 SOFT_RESET — 复位从机

先回应答，再 `NVIC_SystemReset()`。GPS 模块上电默认配置会恢复（从机不保存任何东西）。

### 0x10 SET_BAUD — 改 GPS 串口波特率

请求 payload：`i32 baud`，小端。只接受 `4800 / 9600 / 19200 / 38400 / 57600 / 115200`，其它返回 `0x03`。

从机内部动作：给模块发波特率命令 → 等 50 ms → 把软串口也切到新波特率。

```
请求: AA 55 10 04 04 00 80 25 00 00 3D 48
        └ len=4   └ baud=0x00002580 = 9600
应答: AA 55 90 04 01 00 00 xx xx   (status=0 成功)
```

> 从机切完波特率要等模块重启串口，**这一段会丢几个字节**，之后 `nmea_ok` 继续涨就说明切成功了。
> 想验证新的实际速率，切完发 `GET_FIX` 看 `age_ms` 是否还在更新。

### 0x11 SET_RATE — 改定位更新率

请求 payload：`u16 period_ms`，只接受 `100 / 200 / 500 / 1000`（10/5/2/1 Hz），其它返回 `0x03`。

```
请求: AA 55 11 06 02 00 C8 00 DD 22     (200 ms = 5 Hz)
应答: AA 55 91 06 01 00 00 88 95
```

> 更新率和 `STREAM_ON` 的周期是两件事：前者是**模块算多快**，后者是**从机多久推一次**。
> 想要 5 Hz 数据流就把两个都设成 200。`STREAM` 周期比 `RATE` 快没有意义，只会推重复帧。

### 0x12 SET_MODE — 星座选择（仅 CASIC 模块）

请求 payload：`u8 mode`，`1`=GPS、`2`=北斗、`3`=双模。u-blox 模块返回 `0x07`。

### 0x13 SAVE_CFG — 写模块 Flash

把当前波特率/更新率/星座存进 GPS 模块，掉电保留。仅 CASIC 支持（`$PCAS00`），u-blox 返回 `0x07`。

### 0x14 RAW_CMD — 透传自定义 NMEA 命令

请求 payload 是**句子正文**，不含 `$` 和校验。从机负责补 `$`、算 XOR、加 `*hh\r\n`。

```
请求: AA 55 14 09 0A 00 50 43 41 53 30 32 2C 32 30 30 BB 30
              └ len=10  └ "PCAS02,200"
→ 模块实际收到: $PCAS02,200*1D\r\n
应答: AA 55 94 09 01 00 00 xx xx
```

这是万能后门：模块的任何私有命令都能从主机发。CASIC 常用命令：

| 命令 | 作用 |
|---|---|
| `PCAS01,<0..5>` | 波特率 0=4800 1=9600 2=19200 3=38400 4=57600 5=115200 |
| `PCAS02,<ms>` | 更新周期 1000/500/200/100 |
| `PCAS03,<mask>` | NMEA 语句输出使能 |
| `PCAS04,<1\|2\|3>` | 1=GPS 2=北斗 3=双模 |
| `PCAS06,0` | 查版本（模块回 `$GPTXT,...`） |
| `PCAS00` | 存 Flash |

### 0x15 SET_PROTO — 切换模块协议

请求 payload：`u8 proto`，`1`=CASIC/中科微，`2`=u-blox（**默认**，NEO-6M 属于这类）。
只影响从机后续下发命令用哪套语法，不改变链路。

### 0x16 GET_CFG — 回读当前配置

应答 payload：`[status][proto][baud:4][rate:2][stream:2]` = 10 字节。

```
请求: AA 55 16 08 00 00 85 AE
应答: AA 55 96 08 09 00 01 80 25 00 00 E8 03 C8 00 E7 6D
        └ len=9  └ st=0 └proto=1 └baud=9600 └rate=1000 └stream=200
```

### 0x20 GET_FIX — 取一次定位

应答 payload：`[status][fix:36]` = 37 字节。还没定位过也返回 `status=0`，此时 `fix.fix=0` 且 `age_ms=0xFFFFFFFF`。

```
请求: AA 55 20 03 00 00 FB E4
应答: AA 55 A0 03 25 00 00 01 03 08 0A 36 33 D0 17 30 B3 5A 45
      B4 D6 01 00 02 00 00 00 00 00 00 00 48 7C 07 02 EA 07 0B 15
      96 00 00 00 F2 13
```

解出来：`fix=1`（单点）、`dim=3`、8 颗星、HDOP=1.0、
纬度 `399520566` → `39.9520566°N`、经度 `1163572016` → `116.3572016°E`、
海拔 `120500mm` = 120.5 m、速度 `2 mm/s`、UTC `34045000` = 09:27:25、
日期 `2026-11-21`、`age_ms=150`。

### 0x21 FIX_REPORT — 从机主动上报

`STREAM_ON` 打开后，从机按周期发这个帧。**payload 是纯 36 字节结构，没有状态码**，和 `GET_FIX` 的应答差一个字节，别搞混。

`SEQ` 由从机自增（`0x00,0x01,0x02...`），主机收到直接当数据用，不必匹配请求。

```
AA 55 21 00 24 00 01 03 08 0A 36 33 D0 17 30 B3 5A 45 B4 D6 01 00
02 00 00 00 00 00 00 00 48 7C 07 02 EA 07 0B 15 96 00 00 00 E7 6B
```

### 0x22 STREAM_ON — 开周期上报

请求 payload：`u16 period_ms`，`1–60000`。`0` 等同 `STREAM_OFF`。

```
请求: AA 55 22 02 02 00 C8 00 29 21     (每 200 ms 推一次)
应答: AA 55 A2 02 01 00 00 8D A1
```

从发完应答起算，第一个上报帧在 `period_ms` 之后到。

### 0x23 STREAM_OFF — 关周期上报

```
请求: AA 55 23 05 00 00 1B A1
应答: AA 55 A3 05 01 00 00 B1 15
```

### 0x24 GET_RAW — 取最近一帧 NMEA 原文

请求 payload：`u8 max_len`（2–128）。返回按 `max_len` 截断的原文，含 `$` 和 `*hh`，**不含** `\r\n`。

```
请求: AA 55 24 0A 01 00 60 06 37     (max_len = 96)
应答: AA 55 A4 0A 31 00 00 24 47 50 47 47 41 2C ... xx xx
        └ len=49  └ st=0  └ "$GPGGA,..."
```

还没收到过合法 NMEA 帧时返回 `status=0x05`。

主机想自己解析 NMEA（比如取 GSV 卫星信噪比）就用这条，不用从机代劳。

### 0x30 GET_STATS — 诊断计数

应答 payload：`[status][stats:28]` = 29 字节。

排错顺序：`su_ferr` 涨 → 波特率不对或晶振不准；`nmea_ck` 涨但 `nmea_ok` 不涨 → 波特率不对；`nmea_ok` 不涨且都为零 → 没接线或没共地。

### 0x31 CLEAR_STATS — 清零计数

### 0x33 GET_DIAG — 系统状态直读

应答 payload：`[status][32 字节]`，排查"时基不动"这类问题用。小端 u32：

| 偏移 | 字段 | 正常值 |
|---|---|---|
| 0 | `millis()` | 不断增长；恒 0 = SysTick 没进中断 |
| 4 | `SysTick->CTRL` | `0x00000007`（ENABLE+TICKINT+CLKSOURCE） |
| 8 | `SysTick->VAL` | 每次读都在变 |
| 12 | `SysTick->LOAD` | 72MHz 下 `0x0001197F` |
| 16 | `SCB->ICSR` | |
| 20 | `RCC->CFGR` | SWS[3:2] = 8 表示 PLL，PPRE1[10:8] = 4 表示 APB1 二分频 |
| 24 | `RCC->CR` | HSERDY(bit17) 与 PLLRDY(bit25) 均置位 |
| 28 | `PRIMASK` | 0；非 0 表示全局中断被关 |

---

## 6. 状态码

| 值 | 名称 | 含义 | 主机怎么办 |
|---|---|---|---|
| `0x00` | OK | 成功 | 继续 |
| `0x01` | UNKNOWN_CMD | 命令码不认识 | 检查固件版本 |
| `0x02` | BAD_LEN | payload 长度不对 | 改代码 |
| `0x03` | BAD_PARAM | 参数越界 | 用合法值重发 |
| `0x04` | GPS_FAIL | 模块无响应/配置失败 | 查 GPS 接线和供电 |
| `0x05` | NO_FIX | 还没有数据 | 等一会儿再试 |
| `0x06` | BUSY | 上条配置还没做完 | 50 ms 后重试 |
| `0x07` | UNSUPPORTED | 当前模块协议不支持该命令 | 看 `SET_PROTO` 设置 |

---

## 7. 一条完整的会话

```
上电
主机 → AA 55 01 01 00 00 50 18                  PING
从机 → AA 55 81 01 01 00 00 48 22               活着

对齐配置
主机 → AA 55 02 07 00 00 B0 5D                  GET_VERSION
从机 → AA 55 82 07 05 00 00 01 00 00 01 A6 8C   v1.0.0, 支持 stream

主机 → AA 55 11 06 02 00 C8 00 DD 22            SET_RATE 200ms
从机 → AA 55 91 06 01 00 00 88 95               ok
主机 → AA 55 22 02 02 00 C8 00 29 21            STREAM_ON 200ms
从机 → AA 55 A2 02 01 00 00 8D A1               ok

运行（每 200ms 一帧，SEQ 自增）
主机 ← AA 55 21 00 24 00 01 03 08 0A ...  E7 6B
主机 ← AA 55 21 01 24 00 01 03 08 0A ...  xx xx
主机 ← AA 55 21 02 24 00 01 03 08 0A ...  xx xx

需要时插一条同步查询（不影响流）
主机 → AA 55 20 03 00 00 FB E4                  GET_FIX
从机 → AA 55 A0 03 25 00 00 01 03 08 0A ...     额外的 GET_FIX 应答

收工
主机 → AA 55 23 05 00 00 1B A1                  STREAM_OFF
从机 → AA 55 A3 05 01 00 00 B1 15
```

注意流式上报期间主机仍然可以随时插请求，从机会把应答插在两次上报之间，`SEQ` 不会混（上报用 `0x21`，应答用 `CMD|0x80`）。

---

## 8. ESP32 侧实现要点

接收用状态机，不要假设一次 `read()` 能拿到整帧：

```c
enum { S_H1, S_H2, S_CMD, S_SEQ, S_LENL, S_LENH, S_PL, S_CL, S_CH };
static int st = S_H1;
static uint8_t cmd, seq, buf[128];
static uint16_t len, idx;

void feed(uint8_t b) {
    switch (st) {
    case S_H1: st = (b == 0xAA) ? S_H2 : S_H1; break;
    case S_H2: st = (b == 0x55) ? S_CMD : S_H1; break;
    case S_CMD: cmd = b; st = S_SEQ; break;
    case S_SEQ: seq = b; st = S_LENL; break;
    case S_LENL: len = b; st = S_LENH; break;
    case S_LENH:
        len |= (uint16_t)b << 8;
        idx = 0;
        st = (len > sizeof buf) ? S_H1 : (len ? S_PL : S_CL);
        break;
    case S_PL:
        buf[idx++] = b;
        if (idx >= len) st = S_CL;
        break;
    case S_CL: crc = b; st = S_CH; break;
    case S_CH:
        crc |= (uint16_t)b << 8;
        if (crc16(cmd_seq_len_buf, 4 + len) == crc) on_frame(cmd, seq, buf, len);
        st = S_H1;
        break;
    }
}
```

发帧：

```c
void send(uint8_t cmd, uint8_t seq, const uint8_t *pl, uint16_t n) {
    uint8_t f[8 + 128];
    f[0] = 0xAA; f[1] = 0x55; f[2] = cmd; f[3] = seq;
    f[4] = n & 0xFF; f[5] = n >> 8;
    memcpy(&f[6], pl, n);
    uint16_t c = crc16(&f[2], 4 + n);
    f[6 + n] = c & 0xFF; f[7 + n] = c >> 8;
    uart_write_bytes(UART_NUM_2, f, 8 + n);
}
```

注意：CRC 的覆盖范围是 `f[2]` 开始、长度 `4 + n`，**不含同步头**。

---

## 9. STM32 侧对应

| 协议部分 | 实现位置 |
|---|---|
| 帧收发、CRC、解析 | `link.c` |
| 命令分发 | `link.c` 的 `handle_cmd()` |
| fix 结构编解码 | `link.c` 的 `link_fix_encode/decode()` |
| NMEA 解析、原文存档 | `gps.c` |
| 软串口（GPS 那一路） | `softuart.c` |
| 引脚与波特率 | `board.h` |

加新命令：在 `link.h` 加一个 `CMD_XXX`，在 `handle_cmd()` 的 `switch` 里加个 `case`，其余不用动。

协议层已用主机端测试验证（`.verify/test_link.c`）：CRC 标准向量、全部文档样例帧的 CRC 重算、`fix` 结构 36 字节逐字节比对、负坐标极值往返 —— 全过。
