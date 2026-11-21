/* =========================================================================
 * board.c - 时钟 / 毫秒时基
 * ========================================================================= */
#include "board.h"

static volatile uint32_t s_ms;

/* -------------------------------------------------------------------------
 * 时钟配置。SystemInit() 若已经配好同样的频率，这里重复配置是幂等的。
 * 某些工程模板没有启用 SYSCLK_FREQ_72MHz，或者板子换过晶振，靠这个兜底。
 * ------------------------------------------------------------------------- */
void clock_config(void)
{
    uint32_t guard;

    /*
     * SystemInit() 通常已经把系统配到 72MHz 了。如果已经跑在 PLL 上就直接返回,
     * 避免切回 HSI 再切回来造成一次时钟抖动 (SysTick / 外设波特率会受影响)。
     */
    if ((RCC->CFGR & RCC_CFGR_SWS) == RCC_CFGR_SWS_PLL) {
        return;
    }

#if BOARD_USE_HSE
    /* 1. 开 HSE */
    RCC->CR |= RCC_CR_HSEON;
    guard = 0;
    while ((RCC->CR & RCC_CR_HSERDY) == 0u) {
        if (++guard > 0x30000u) break;          /* 晶振不起振: 不死等 */
    }
    if ((RCC->CR & RCC_CR_HSERDY) == 0u) {
        /* HSE 没起来, 退到 HSI 默认 8MHz, 软串口会不准, 但程序能跑 */
        return;
    }

    /* 2. Flash 等待周期: 48MHz < SYSCLK <= 72MHz 需要 2 WS + 预取 */
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;

    /* 3. AHB=72M, APB1=36M, APB2=72M, PLL = HSE x 9 */
    RCC->CFGR = RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV2
              | RCC_CFGR_PPRE2_DIV1
              | RCC_CFGR_PLLSRC
              | RCC_CFGR_PLLMULL9;

    RCC->CR |= RCC_CR_PLLON;
    guard = 0;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
        if (++guard > 0x30000u) break;
    }

    /* 4. 切到 PLL */
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    guard = 0;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        if (++guard > 0x30000u) break;
    }
#else
    /* HSI/2 = 4MHz, PLL x16 = 64MHz */
    FLASH->ACR = FLASH_ACR_PRFTBE | FLASH_ACR_LATENCY_2;
    RCC->CFGR = RCC_CFGR_HPRE_DIV1
              | RCC_CFGR_PPRE1_DIV2
              | RCC_CFGR_PPRE2_DIV1
              | RCC_CFGR_PLLMULL16;
    RCC->CR |= RCC_CR_PLLON;
    guard = 0;
    while ((RCC->CR & RCC_CR_PLLRDY) == 0u) {
        if (++guard > 0x30000u) break;
    }
    RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_PLL;
    guard = 0;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL) {
        if (++guard > 0x30000u) break;
    }
#endif
}

/* -------------------------------------------------------------------------
 * 1ms SysTick
 * 优先级设最低 (15), 绝不能高于 TIM3: 软串口采样被打断就会丢字节。
 * ------------------------------------------------------------------------- */
void systick_init(void)
{
    SysTick_Config(SYS_CLK_HZ / 1000UL);
    NVIC_SetPriority(SysTick_IRQn, 15u);
}

void SysTick_Handler(void)
{
    s_ms++;
}

uint32_t millis(void)
{
    return s_ms;
}

void delay_ms(uint32_t ms)
{
    uint32_t t0 = s_ms;
    while ((uint32_t)(s_ms - t0) < ms) {
        /* 空转 */
    }
}
