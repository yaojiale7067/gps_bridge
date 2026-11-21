/* =========================================================================
 * f103.h - STM32F103 最小寄存器定义（自包含）
 *
 * 【为什么不用官方 stm32f10x.h】
 *   官方头第 486 行 #include "core_cm3.h"，而 core_cm3.h 属于 CMSIS，
 *   它的位置随 Keil 版本和 Packs 布局变化：
 *     MDK 5.2x : <Keil>\ARM\CMSIS\Include\core_cm3.h
 *     MDK 5.3x+: <Packs>\ARM\CMSIS\5.x.x\CMSIS\Include\core_cm3.h
 *   工程没把这条路径加进 Include Paths 就是
 *     error: 'core_cm3.h' file not found
 *   本文件只定义本项目真正用到的寄存器，零外部依赖，任何 Keil 版本都能编。
 *
 * 【和官方头的共存】
 *   沿用官方宏守卫 __STM32F10X_H：
 *     - 工程先引入官方 stm32f10x.h  -> 本文件整体让位
 *     - 本文件先引入                -> 官方头再进来时自动跳过
 *   两者不会重复定义。
 *
 * 【以后要用 SPL / HAL / 别的外设】
 *   把 board.h 里的 #include "f103.h" 换成 #include "stm32f10x.h"，
 *   再把 CMSIS 的 Include 路径加进工程即可。本文件按需淘汰。
 * ========================================================================= */
#ifndef __STM32F10X_H
#define __STM32F10X_H

#include <stdint.h>

/* ==========================================================================
 * 外设寄存器结构体（字段顺序与偏移严格对应 RM0008）
 * ========================================================================== */

/* GPIO: 0x00 CRL, 0x04 CRH, 0x08 IDR, 0x0C ODR, 0x10 BSRR, 0x14 BRR, 0x18 LCKR */
typedef struct {
    volatile uint32_t CRL;
    volatile uint32_t CRH;
    volatile uint32_t IDR;
    volatile uint32_t ODR;
    volatile uint32_t BSRR;
    volatile uint32_t BRR;
    volatile uint32_t LCKR;
} GPIO_TypeDef;

/* TIM2..TIM5 通用定时器 */
typedef struct {
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t SMCR;
    volatile uint32_t DIER;
    volatile uint32_t SR;
    volatile uint32_t EGR;
    volatile uint32_t CCMR1;
    volatile uint32_t CCMR2;
    volatile uint32_t CCER;
    volatile uint32_t CNT;
    volatile uint32_t PSC;
    volatile uint32_t ARR;
    volatile uint32_t RCR;
    volatile uint32_t CCR1;
    volatile uint32_t CCR2;
    volatile uint32_t CCR3;
    volatile uint32_t CCR4;
    volatile uint32_t BDTR;
    volatile uint32_t DCR;
    volatile uint32_t DMAR;
} TIM_TypeDef;

typedef struct {
    volatile uint32_t SR;
    volatile uint32_t DR;
    volatile uint32_t BRR;
    volatile uint32_t CR1;
    volatile uint32_t CR2;
    volatile uint32_t CR3;
    volatile uint32_t GTPR;
} USART_TypeDef;

typedef struct {
    volatile uint32_t CR;
    volatile uint32_t CFGR;
    volatile uint32_t CIR;
    volatile uint32_t APB2RSTR;
    volatile uint32_t APB1RSTR;
    volatile uint32_t AHBENR;
    volatile uint32_t APB2ENR;
    volatile uint32_t APB1ENR;
    volatile uint32_t BDCR;
    volatile uint32_t CSR;
} RCC_TypeDef;

typedef struct {
    volatile uint32_t ACR;
    volatile uint32_t KEYR;
    volatile uint32_t OPTKEYR;
    volatile uint32_t SR;
    volatile uint32_t CR;
    volatile uint32_t AR;
    volatile uint32_t OBR;
    volatile uint32_t WRPR;
} FLASH_TypeDef;

/* Cortex-M3 内核外设（原 CMSIS 的 core_cm3.h 内容，这里只留用得到的） */
typedef struct {
    volatile uint32_t ISER[8];
    uint32_t          RESERVED0[24];
    volatile uint32_t ICER[8];
    uint32_t          RESERVED1[24];
    volatile uint32_t ISPR[8];
    uint32_t          RESERVED2[24];
    volatile uint32_t ICPR[8];
    uint32_t          RESERVED3[24];
    volatile uint32_t IABR[8];
    uint32_t          RESERVED4[56];
    volatile uint8_t  IP[240];
    uint32_t          RESERVED5[644];
    volatile uint32_t STIR;
} NVIC_Type;

typedef struct {
    volatile uint32_t CPUID;
    volatile uint32_t ICSR;
    volatile uint32_t VTOR;
    volatile uint32_t AIRCR;
    volatile uint32_t SCR;
    volatile uint32_t CCR;
    volatile uint8_t  SHP[12];
    volatile uint32_t SHCSR;
    volatile uint32_t CFSR;
    volatile uint32_t HFSR;
    volatile uint32_t DFSR;
    volatile uint32_t MMFAR;
    volatile uint32_t BFAR;
    volatile uint32_t AFSR;
} SCB_Type;

typedef struct {
    volatile uint32_t CTRL;
    volatile uint32_t LOAD;
    volatile uint32_t VAL;
    volatile uint32_t CALIB;
} SysTick_Type;

/* ==========================================================================
 * 外设基址
 * ========================================================================== */
#define PERIPH_BASE         0x40000000UL
#define APB1PERIPH_BASE     (PERIPH_BASE)
#define APB2PERIPH_BASE     (PERIPH_BASE + 0x00010000UL)
#define AHBPERIPH_BASE      (PERIPH_BASE + 0x00020000UL)

#define GPIOA_BASE          (APB2PERIPH_BASE + 0x00000800UL)
#define GPIOB_BASE          (APB2PERIPH_BASE + 0x00000C00UL)
#define GPIOC_BASE          (APB2PERIPH_BASE + 0x00001000UL)
#define USART1_BASE         (APB2PERIPH_BASE + 0x00003800UL)
#define TIM3_BASE           (APB1PERIPH_BASE + 0x00000400UL)
#define USART3_BASE         (APB1PERIPH_BASE + 0x00004800UL)
#define RCC_BASE            (AHBPERIPH_BASE + 0x00001000UL)
#define FLASH_R_BASE        (AHBPERIPH_BASE + 0x00002000UL)

#define SCS_BASE            0xE000E000UL
/*
 * 注意偏移: SCS 的 0x0000 是保留区, SysTick 落在 0xE000E010。
 * 写成 +0x0000 的话 CTRL/LOAD/VAL 全被写进保留区并被忽略,
 * SysTick 静默不启动 —— 现象是 millis() 恒 0、周期上报永不触发,
 * 而其他外设一切正常, 极难从表象看出来。
 */
#define SysTick_BASE        (SCS_BASE + 0x0010UL)
#define NVIC_BASE           (SCS_BASE + 0x0100UL)
#define SCB_BASE            (SCS_BASE + 0x0D00UL)

#define GPIOA       ((GPIO_TypeDef  *) GPIOA_BASE)
#define GPIOB       ((GPIO_TypeDef  *) GPIOB_BASE)
#define GPIOC       ((GPIO_TypeDef  *) GPIOC_BASE)
#define TIM3        ((TIM_TypeDef   *) TIM3_BASE)
#define USART1      ((USART_TypeDef *) USART1_BASE)
#define USART3      ((USART_TypeDef *) USART3_BASE)
#define RCC         ((RCC_TypeDef   *) RCC_BASE)
#define FLASH       ((FLASH_TypeDef *) FLASH_R_BASE)
#define NVIC        ((NVIC_Type     *) NVIC_BASE)
#define SCB         ((SCB_Type      *) SCB_BASE)
#define SysTick     ((SysTick_Type  *) SysTick_BASE)

/* ==========================================================================
 * 编译期地址自检
 * 基址写错是"编译通过、语法正确、上板静默失效"的典型来源 —— SysTick 偏移
 * 少写 0x10 就曾让 millis() 恒 0。这里用负长度数组把每个地址钉死在编译期，
 * 一旦有人改错任何一个常量, 立刻编不过。
 * ========================================================================== */
typedef char f103_chk_systick[((SysTick_BASE  == 0xE000E010UL) ? 1 : -1)];
typedef char f103_chk_nvic   [((NVIC_BASE     == 0xE000E100UL) ? 1 : -1)];
typedef char f103_chk_scb    [((SCB_BASE      == 0xE000ED00UL) ? 1 : -1)];
typedef char f103_chk_flash  [((FLASH_R_BASE  == 0x40022000UL) ? 1 : -1)];
typedef char f103_chk_rcc    [((RCC_BASE      == 0x40021000UL) ? 1 : -1)];
typedef char f103_chk_gpioa  [((GPIOA_BASE    == 0x40010800UL) ? 1 : -1)];
typedef char f103_chk_gpiob  [((GPIOB_BASE    == 0x40010C00UL) ? 1 : -1)];
typedef char f103_chk_tim3   [((TIM3_BASE     == 0x40000400UL) ? 1 : -1)];
typedef char f103_chk_usart1 [((USART1_BASE   == 0x40013800UL) ? 1 : -1)];
typedef char f103_chk_usart3 [((USART3_BASE   == 0x40004800UL) ? 1 : -1)];

/* ==========================================================================
 * 位定义（只列本项目用到的，需要别的照 RM0008 补）
 * ========================================================================== */
/* RCC->CR */
#define RCC_CR_HSEON            ((uint32_t)0x00010000)
#define RCC_CR_HSERDY           ((uint32_t)0x00020000)
#define RCC_CR_PLLON            ((uint32_t)0x01000000)
#define RCC_CR_PLLRDY           ((uint32_t)0x02000000)

/* RCC->CFGR */
#define RCC_CFGR_SW             ((uint32_t)0x00000003)
#define RCC_CFGR_SW_HSI         ((uint32_t)0x00000000)
#define RCC_CFGR_SW_HSE         ((uint32_t)0x00000001)
#define RCC_CFGR_SW_PLL         ((uint32_t)0x00000002)
#define RCC_CFGR_SWS            ((uint32_t)0x0000000C)
#define RCC_CFGR_SWS_PLL        ((uint32_t)0x00000008)
#define RCC_CFGR_HPRE_DIV1      ((uint32_t)0x00000000)
#define RCC_CFGR_PPRE1_DIV2     ((uint32_t)0x00000400)
#define RCC_CFGR_PPRE2_DIV1     ((uint32_t)0x00000000)
#define RCC_CFGR_PLLSRC         ((uint32_t)0x00010000)
#define RCC_CFGR_PLLMULL9       ((uint32_t)0x001C0000)
#define RCC_CFGR_PLLMULL16      ((uint32_t)0x00380000)

/* RCC->APB2ENR */
#define RCC_APB2ENR_AFIOEN      ((uint32_t)0x00000001)
#define RCC_APB2ENR_IOPAEN      ((uint32_t)0x00000004)
#define RCC_APB2ENR_IOPBEN      ((uint32_t)0x00000008)
#define RCC_APB2ENR_IOPCEN      ((uint32_t)0x00000010)
#define RCC_APB2ENR_USART1EN    ((uint32_t)0x00004000)

/* RCC->APB1ENR */
#define RCC_APB1ENR_TIM3EN      ((uint32_t)0x00000002)
#define RCC_APB1ENR_USART3EN    ((uint32_t)0x00040000)

/* FLASH->ACR */
#define FLASH_ACR_PRFTBE        ((uint32_t)0x00000010)
#define FLASH_ACR_LATENCY_0     ((uint32_t)0x00000000)
#define FLASH_ACR_LATENCY_1     ((uint32_t)0x00000001)
#define FLASH_ACR_LATENCY_2     ((uint32_t)0x00000002)

/* TIM */
#define TIM_CR1_CEN             ((uint16_t)0x0001)
#define TIM_DIER_UIE            ((uint16_t)0x0001)
#define TIM_SR_UIF              ((uint16_t)0x0001)
#define TIM_EGR_UG              ((uint16_t)0x0001)

/* USART */
#define USART_CR1_RE            ((uint16_t)0x0004)
#define USART_CR1_TE            ((uint16_t)0x0008)
#define USART_CR1_RXNEIE        ((uint16_t)0x0020)
#define USART_CR1_UE            ((uint16_t)0x2000)
#define USART_SR_ORE            ((uint16_t)0x0008)
#define USART_SR_RXNE           ((uint16_t)0x0020)
#define USART_SR_TXE            ((uint16_t)0x0080)
#define USART_SR_TC             ((uint16_t)0x0040)

/* ==========================================================================
 * 中断号
 * ========================================================================== */
#define TIM3_IRQn               29
#define USART1_IRQn             37
#define USART3_IRQn             39
#define SysTick_IRQn            (-1)

/* ==========================================================================
 * NVIC / SysTick / SCB 操作
 *   __disable_irq() / __enable_irq() 直接用编译器内建，不在这里定义，
 *   免得和 armcc / armclang 的内建符号打架。
 * ========================================================================== */

/* 优先级: F103 是 4 位, 0 最高。数值直接是抢占优先级。 */
static __inline void NVIC_SetPriority(int32_t irq, uint32_t pri)
{
    if (irq < 0) {
        /* 系统异常走 SCB->SHP, SysTick(-1) -> SHP[11], PendSV(-2) -> SHP[10] */
        SCB->SHP[(((uint32_t)irq) & 0x0Fu) - 4u] = (uint8_t)((pri << 4) & 0xFFu);
    } else {
        NVIC->IP[(uint32_t)irq] = (uint8_t)((pri << 4) & 0xFFu);
    }
}

static __inline void NVIC_EnableIRQ(int32_t irq)
{
    if (irq >= 0) {
        NVIC->ISER[((uint32_t)irq) >> 5] = (uint32_t)1UL << (((uint32_t)irq) & 0x1Fu);
    }
}

static __inline void NVIC_DisableIRQ(int32_t irq)
{
    if (irq >= 0) {
        NVIC->ICER[((uint32_t)irq) >> 5] = (uint32_t)1UL << (((uint32_t)irq) & 0x1Fu);
    }
}

/* 置位 SYSRESETREQ 触发整片复位, 写法与 ST 标准库一致 */
static __inline void NVIC_SystemReset(void)
{
    SCB->AIRCR = ((uint32_t)0x05FAu << 16) | ((uint32_t)1u << 2);
}

/* 装 1ms 之类的节拍。ticks 上限 0x00FFFFFF。返回 0 成功。 */
static __inline uint32_t SysTick_Config(uint32_t ticks)
{
    if (ticks > 0x00FFFFFFu) {
        return 1u;
    }
    SysTick->LOAD = ticks - 1u;
    SysTick->VAL  = 0u;
    SysTick->CTRL = (uint32_t)0x00000007u;   /* CLKSOURCE=HCLK, TICKINT=1, ENABLE=1 */
    return 0u;
}

/* ==========================================================================
 * PRIMASK 读写
 *   armclang 和 armcc 都【没有】__get_PRIMASK/__set_PRIMASK/__disable_irq
 *   的内建函数 —— CMSIS 里那几个是 core_cm3.h 自己用内联汇编写的。
 *   这里自己实现，且两代编译器的内联汇编语法不通用，必须分支：
 *     armcc(AC5)  : 寄存器变量 __ASM("primask")，不支持 GNU 操作数约束
 *     armclang(AC6): GNU 风格 __asm volatile + MRS/MSR
 * ========================================================================== */
#if defined(__CC_ARM)
static __inline uint32_t __get_PRIMASK(void)
{
    register uint32_t r0 __ASM("primask");
    return r0;
}
static __inline void __set_PRIMASK(uint32_t p)
{
    register uint32_t r0 __ASM("primask");
    r0 = p;
}
#elif defined(__arm__) || defined(__ARM_ARCH) || defined(__aarch64__)
static __inline uint32_t __get_PRIMASK(void)
{
    uint32_t r0;
    __asm volatile ("MRS %0, primask" : "=r" (r0) :: "memory");
    return r0;
}
static __inline void __set_PRIMASK(uint32_t p)
{
    __asm volatile ("MSR primask, %0" :: "r" (p) : "memory");
}
#else
/* 主机端跑单元测试用的空实现, 真实固件走不到这里 */
static __inline uint32_t __get_PRIMASK(void)
{
    return 0u;
}
static __inline void __set_PRIMASK(uint32_t p)
{
    (void)p;
}
#endif

/*
 * 关/开全局中断，等价于 CPSID I / CPSIE I。
 * 复用上面的 __set_PRIMASK，这样不必再写第三套内联汇编。
 * 注意：和 CMSIS 的语义一样，__enable_irq 是无条件开中断，不恢复之前的 PRIMASK。
 */
static __inline void __disable_irq(void)
{
    __set_PRIMASK(1u);
}
static __inline void __enable_irq(void)
{
    __set_PRIMASK(0u);
}

#endif /* __STM32F10X_H */
