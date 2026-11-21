/* =========================================================================
 * board.h - 板级时钟 / 引脚绑定 / 毫秒时基
 * 目标: STM32F103C8T6 (Cortex-M3, ARMv7-M), Keil MDK5 + ARM Compiler 5/6
 * ========================================================================= */
#ifndef __BOARD_H
#define __BOARD_H

/*
 * 自包含的寄存器定义, 不依赖 DFP 的 stm32f10x.h 和 CMSIS 的 core_cm3.h,
 * 任何 Keil 版本都不需要额外配 Include Paths。
 * 想改回官方头: 换成 #include "stm32f10x.h", 并把 CMSIS 的 Include 路径
 * 加进工程 (见 README 第 3 节)。
 */
#include "f103.h"
#include <stdint.h>

/* ------------------------------------------------------------------ */
/* 系统时钟                                                            */
/*   BOARD_USE_HSE = 1 : 外部 8MHz 晶振, PLL x9  -> 72MHz  (推荐)      */
/*   BOARD_USE_HSE = 0 : 内部 HSI 8MHz/2, PLL x16 -> 64MHz (无晶振)    */
/* 软串口对时钟精度敏感: 无源晶振误差 < 50ppm 才能稳定跑 9600。        */
/* 可以用 Keil 的 C/C++ -> Define 覆盖, 不必改本文件。                  */
/* ------------------------------------------------------------------ */
#ifndef BOARD_USE_HSE
#define BOARD_USE_HSE       1
#endif

#if BOARD_USE_HSE
  #define SYS_CLK_HZ        72000000UL
#else
  #define SYS_CLK_HZ        64000000UL
#endif

#define APB1_CLK_HZ         (SYS_CLK_HZ / 2UL)     /* APB1 = SYSCLK/2   */
#define APB2_CLK_HZ         (SYS_CLK_HZ)           /* APB2 = SYSCLK     */
#define TIM_CLK_HZ          (APB1_CLK_HZ * 2UL)    /* 定时器时钟 x2     */

/* ------------------------------------------------------------------ */
/* 引脚分配                                                            */
/*                                                                     */
/*   USART1  PA9/PA10   <-> ESP32-S3   主机链路, 115200 8N1            */
/*            PA9  = STM32 发 (接 ESP32 RX)                            */
/*            PA10 = STM32 收 (接 ESP32 TX)                            */
/*                                                                     */
/*   软串口  PA1/PA2    <-> GPS 模块    9600 8N1                       */
/*            PA1  = MCU 接收 (接 GPS TXD)                             */
/*            PA2  = MCU 发送 (接 GPS RXD)                             */
/*                                                                     */
/*   USART3  PB10/PB11  -> 调试口, 115200 8N1, 只发                    */
/* ------------------------------------------------------------------ */
#define ESP_BAUD            115200UL

#define GPS_PORT            GPIOA
#define GPS_RX_MASK         (1UL << 1)
#define GPS_TX_MASK         (1UL << 2)
#define GPS_BAUD            9600UL

#define DBG_BAUD            115200UL

/* ------------------------------------------------------------------ */
void     clock_config(void);    /* 保证 SYSCLK = SYS_CLK_HZ          */
void     systick_init(void);    /* 1ms 节拍                          */
uint32_t millis(void);
void     delay_ms(uint32_t ms);

#endif /* __BOARD_H */
