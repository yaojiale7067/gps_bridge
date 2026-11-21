# STM32F103C8T6 — ESP32-S3 的 UART 从机 + GPS 桥

```
ESP32-S3  --USART1 115200-->  STM32F103  --软串口 9600-->  GPS 模块
(主机)    <--应答 / 周期上报--  (从机)    <--NMEA-0183----
```

ESP32 发指令，F103 控制 GPS 模块并把数据打包回传。**指令集见 [PROTOCOL.md](PROTOCOL.md)**，含每条命令的字节布局和实算 CRC 的样例帧，可直接交给 ESP32 那边实现。

从机严格被动：平时一个字节都不发，只有收到请求或主机开了周期上报才发送。

---

## 1. 文件

| 文件 | 作用 |
|---|---|
| [PROTOCOL.md](PROTOCOL.md) | **指令集规格**（帧格式、命令表、字节样例、状态码） |
| [gps_console.py](gps_console.py) | **PC 端主机工具**，CH340 接上就能发指令、看定位 |
| [gps_bridge.uvprojx](gps_bridge.uvprojx) | **Keil MDK5 工程**，双击打开即可编译 |
| [startup_stm32f10x_md.s](startup_stm32f10x_md.s) | 启动文件，自带完整向量表 |
| [f103.h](f103.h) | **自包含寄存器头**，不依赖 DFP / CMSIS |
| [main.c](main.c) | 从机主循环：喂 GPS、喂链路 |
| [link.h](link.h) / [link.c](link.c) | USART1 收发、CRC、帧解析、命令分发、周期上报 |
| [gps.h](gps.h) / [gps.c](gps.c) | NMEA-0183 解析 + GPS 模块控制命令组帧 |
| [softuart.h](softuart.h) / [softuart.c](softuart.c) | **软串口**：GPIO + TIM3 模拟 8N1，接 GPS |
| [board.h](board.h) / [board.c](board.c) | 时钟、1ms 时基、引脚与波特率定义 |
| [dbg.h](dbg.h) / [dbg.c](dbg.c) | USART3 调试输出，自带精简 printf |
| `.verify/` | 主机端测试（CMSIS 桩 + 3 套用例），**不属于固件** |

---

## 2. 接线

| STM32F103 | 方向 | 对方 |
|---|---|---|
| `PA9` USART1_TX | → | ESP32 `GPIO_RX` |
| `PA10` USART1_RX | ← | ESP32 `GPIO_TX` |
| `PA1` 软串口 RX | ← | GPS `TXD` |
| `PA2` 软串口 TX | → | GPS `RXD` |
| `PB10` USART3_TX | → | 调试口 RX（可选，115200） |
| `GND` | — | **全部共地** |

ESP32-S3 与 F103 都是 3.3V，直连。GPS 模块若为 5V TTL，PA1 需分压（PA1 不是 5V 容忍脚）。

改引脚或波特率只动 `board.h` 顶部，不用碰 `.c`。

---

## 3. Keil 工程

**双击 [gps_bridge.uvprojx](gps_bridge.uvprojx) 打开，直接 Build。**

工程里已经配好：

| 项 | 值 |
|---|---|
| 器件 | STM32F103C8（IRAM 0x20000000/20K，IROM 0x08000000/64K） |
| 编译器 | ARM Compiler 6（`uAC6=1`），语言标准 C99 |
| 优化 | `-O1` |
| 运行库 | MicroLIB |
| Include Paths | `.`（工程根目录） |
| 启动文件 | 自带的 [startup_stm32f10x_md.s](startup_stm32f10x_md.s) |
| 输出 | `Objects\gps_bridge.axf` + `.hex` |

启动文件里 `SystemInit` 是**弱引用**：工程里有 `system_stm32f10x.c` 就调它，没有就直接进 `main`（时钟由 `board.c` 的 `clock_config()` 负责）。所以加不加 `system_stm32f10x.c` 都能链接。

### 打开时可能遇到的两件事

**`Device not found` 或包版本不符** —— 机器上没装 STM32F1 的器件包。开 `Pack Installer`，搜 `STM32F1`，装 `Keil::STM32F1xx_DFP`，然后 `Options for Target → Device` 重选一次 `STM32F103C8`。工程里写的包版本是 2.4.1，装更高版本不会影响编译。

**`ARM Compiler 6 not installed`** —— 装 MDK 时没勾 AC6。跑 `Keil_v5\ARM\installer\...` 或重装 MDK 时选上 ARM Compiler 6。你机器上是 v6 就没这问题。

**`'core_cm3.h' file not found`** —— 这是官方 `stm32f10x.h` 的老毛病：它第 486 行要 `core_cm3.h`，而那个文件在 CMSIS 包里，路径随 MDK 版本挪来挪去，工程没配就是编译不过。本工程默认用自带的 [f103.h](f103.h) 绕开了，**不需要配任何额外 Include Paths**。

想切回官方头（比如以后要接 SPL / HAL）：

1. `board.h` 里 `#include "f103.h"` 改成 `#include "stm32f10x.h"`
2. `Options → C/C++ → Include Paths` 补上 CMSIS 的 Include 目录：
   - MDK 5.2x：`C:\Keil_v5\ARM\CMSIS\Include`
   - MDK 5.3x+：`%LOCALAPPDATA%\Arm\Packs\ARM\CMSIS\<版本>\CMSIS\Include`
3. 你的安装是 `D:\mdk\keil`，先看 `D:\mdk\keil\ARM\CMSIS\Include\core_cm3.h` 在不在，在就用这个

`f103.h` 和官方头用同一个 `__STM32F10X_H` 宏守卫，两个都 include 也不会重复定义，谁先来用谁。

**中文注释显示成乱码** —— C 源文件是 UTF-8 无 BOM，工程里注释是中文。Keil 默认按 ANSI 打开时注释会花掉，但不影响编译（注释被跳过）。想看正常就设一次：`Edit → Configuration → Editor → Encoding` 选 `Encode in UTF-8 without signature`，**别选 ANSI 然后保存**，那样会把文件转成 GBK。

启动文件 `startup_stm32f10x_md.s` 是**纯 ASCII**（英文注释）。armasm 是单字节汇编器，对 UTF-8 中文不友好，这个文件刻意没留中文。

### 手动建工程的保底步骤

万一工程文件打不开，六步重建，两分钟：

1. `Project → New uVision Project`，器件选 **STM32F103C8**
2. 弹窗问要不要拷 startup，选 **否**（用自带的）
3. 把 `main.c` `board.c` `softuart.c` `gps.c` `link.c` `dbg.c` `startup_stm32f10x_md.s` 全部 Add 进去
4. `Options → Target`：ARM Compiler 选 V6，Xtal 填 `8.0`
5. `Options → C/C++`：C99，`-O1`，Include Paths 加 `.`，勾 `Use MicroLIB`
6. Build

**板子没有外部晶振**：`Options → C/C++ → Define` 里加 `BOARD_USE_HSE=0`，时钟降到 HSI 64MHz，软串口照样准（`TIM_CLK_HZ` 跟着宏自动算）。代价是 HSI 温漂大，长时间跑 9600 可能偶发 `ferr` 增长。

### 关于代码的编译器兼容性

代码是按 **C89 + CMSIS 标准内联函数**写的：不用 `__attribute__`、不用 GCC 内建、不用 `//` 注释、不在语句中间声明变量、不依赖任何编译器扩展。AC5 和 AC6 都能直接吃。

在 PC 上用 `gcc -std=c89 -Wall -Wextra` 把 6 个翻译单元全过了一遍（HSE 72MHz 和 HSI 64MHz 两种时钟分支），**零警告零错误**。armclang 对 C89 的接受度只会更宽。

> 说清楚一点：这台机器上没有 Keil/armclang，我没法替你实际跑一次 `Build`。上面这句"C89 严格模式零警告"是我能做到的最强静态保证。你按 F7 之后如果冒出任何 warning，把原文贴给我。

---

## 4. 从机怎么用

最简流程（ESP32 侧）：

```
PING 探活
  → SET_RATE(200)    模块按 5Hz 算
  → STREAM_ON(200)   从机每 200ms 推一帧 fix
  → 收 0x21 帧, 解 36 字节结构
  → STREAM_OFF       收工
```

或者不要流、每次 `GET_FIX` 主动问一次。

三条都能直接抄的帧（HEX，含实算 CRC）：

```
PING          AA 55 01 01 00 00 50 18
SET_RATE 200  AA 55 11 06 02 00 C8 00 DD 22
STREAM_ON 200 AA 55 22 02 02 00 C8 00 29 21
GET_FIX       AA 55 20 03 00 00 FB E4
```

`0x14 RAW_CMD` 是万能后门：从机负责补 `$` 和 XOR 校验，ESP32 只管句子正文。

### 4.1 用电脑顶替 ESP32（CH340）

**CH340 接 PA9/PA10 就是在当 ESP32 用**——同一个口、同一套帧、同一个 115200。
固件不用改，接线换一下就行：

| STM32 | CH340 |
|---|---|
| `PA9` USART1_TX | `RXD` |
| `PA10` USART1_RX | `TXD` |
| `GND` | `GND` |

配套的 PC 工具是 [gps_console.py](gps_console.py)（已装 pyserial 3.5）：

```bash
python gps_console.py                      自动列出串口让你选
python gps_console.py -p COM5              指定口, 进交互
python gps_console.py -p COM5 -c ping      跑一条就退出
python gps_console.py -p COM5 stream 200   直接开 5Hz 上报
python gps_console.py --selftest           没硬件时验证工具本身
```

进去以后：

```
> ver        v1.0.0  flags=0x01
> rate 200   设模块 5Hz
> stream on  开始推
[STREAM] single 3D sats=8 hdop=1.0 age=150ms
         39°57.1234'N  116°21.4321'E
         alt 120.500m  spd 0.01km/h  crs 0.0°
         utc 09:27:25  date 2026-11-21
> stats     看 su_ferr / nmea_ck 判断软串口和模块波特率对不对
```

工具会把坐标转成度分形式，`age_ms` 直接显示成毫秒——掉星时它会一直涨，比盯原始字节快得多。

**注意区分两个口**：CH340 插 PA9/PA10 是**协议口**（二进制帧，电脑当主机）。
固件自己的日志走 **USART3（PB10/PB11）**，那是 `dbg.c` 的 printf，纯文本。
不想接第二个 USB-TTL 就把 `main.c` 里的 `DBG_HEARTBEAT` 设 0，协议口提供的信息足够排错。

没接 ESP32 也没接 CH340 时怎么自测：把 `PA9` 和 `PA10` 短接（自发自收），
用串口助手 115200 开 HEX 发送，发上面四条，应该收到对应应答。这一步能验证整条链路。

---

## 5. 软串口（GPS 那一路）

TIM3 以 `9600 × 4 = 38400Hz` 溢出，`72MHz / 1875` 正好整除 —— 波特率零误差。

| tick | 事件 |
|---|---|
| 0 | 采到 RX 低 = 起始沿，倒计时置 6（1.5 位） |
| 1–5 | 只倒数，不看线（跳过边沿抖动区） |
| 6 | 采 D0，正落在位中心 |
| 10/14/…/34 | 采 D1…D7，每 4 tick 一位 |
| 38 | 采停止位，为高才入缓冲 |

采样点相对起始沿固定，误差只有 ±1 tick 的量化，**不随位数累积**。仿真验证 ±4% 的发送端波特率偏差仍能正确解码。

发送用同一套 tick 驱动移位寄存器，一帧结束的同一 tick 里若队列还有数据就立刻装载下一帧，连续字节严格背靠背。

资源：2 通道 700B RAM，9600bps 下 CPU 约 3–4%。TIM3 中断优先级必须最高（0），USART1 是 2，SysTick 是 15。

限制：固定 8N1；不低于 1200、不高于 38400 比较稳（115200 时 ARR 取整误差 0.48%，接近极限）。

---

## 6. 验证

主机上三套测试，gcc 直接跑，不需要 Keil：

```bash
gcc -std=gnu99 -O1 -I. -I.verify .verify/test_softuart.c -o t1 && ./t1
gcc -std=gnu99 -O1 -I. -I.verify .verify/test_gps.c gps.c -o t2 && ./t2
gcc -std=gnu99 -O1 -I. -I.verify .verify/test_link.c  -o t3 && ./t3
```

| 套件 | 覆盖 | 结果 |
|---|---|---|
| `test_softuart` | 单字节 / 背靠背 / ±4% 波特率偏差 / 停止位错 / 64 字节长串 / 缓冲溢出 / TX 波形 / 帧间无间隙 | 10 项全过 |
| `test_gps` | GGA 坐标海拔 / 错误校验和被拒 / RMC 速度日期 / `V` 状态不覆盖位置 / GSA 2D-3D / 南纬西经取负 / PCAS 与 UBX 组帧 | 9 项全过 |
| `test_link` | CRC 标准向量 / 全部文档样例帧的 CRC 重算 / fix 结构 36 字节逐字节比对 / 负坐标极值往返 | 全过 |

整个固件在 `-std=c89 -Wall -Wextra` 下零警告（HSE 与 HSI 两种时钟分支都验过）。

---

## 7. 排错

| 现象 | 原因 | 处理 |
|---|---|---|
| ESP32 发的帧从机没反应 | 波特率不对 / 没共地 | 先发 PING，用示波器看 PA10 有没有波形 |
| 偶发丢帧，`crc_err` 涨 | 115200 下杜邦线太长 | 缩短走线，或降到 57600 |
| `su_ferr` 一直涨 | 晶振不准 / 用了内部 HSI | 换 8MHz 晶振，`BOARD_USE_HSE=1` |
| `nmea_ck` 涨但 `nmea_ok` 不涨 | GPS 波特率不是 9600 | `SET_BAUD` 试 4800 / 38400 |
| `nmea_ok` 全零、`su_ferr` 也零 | PA1 没接到模块 TXD | 量模块 TXD 空闲电平应为 3.3V |
| `age_ms` 一直涨到 0xFFFFFFFF | 没定位（室内/天线） | 看 `sats`，室内通常 0 |
| `SET_BAUD` 后 `nmea_ok` 停了 | 模块没响应切换 | 断电重启模块回到默认 9600 |
| 改动率后数据还是 1Hz | 只发了 `SET_RATE`，没发 `SAVE_CFG` | 模块没存就断电会回默认 |

---

## 8. 扩展

- **加命令**：`link.h` 里加 `CMD_XXX`，`link.c` 的 `handle_cmd()` 加一个 `case`，其余不用动。
- **加第二路软串口**：`SU_MAX_CH` 改 3，再 `su_attach(GPIOB, (1<<0), (1<<1))`。
- **提高采样精度**：`SU_OS` 改 8，中断 76800Hz，容差 ±1/8 位（CPU 占用翻倍）。
- **要 GSV 卫星信噪比**：主机用 `GET_RAW` 拿原文自己解，比改固件快。
