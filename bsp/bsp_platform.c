/**
 * @file    bsp_platform.c
 * @brief   板级公共服务：基于 Cortex-M7 DWT 的微秒计时与延时。
 *
 *  DWT->CYCCNT 是 32 位、按 SystemCoreClock 递增。这里维护一个 64 位累加器,
 *  每次读取补上自上次以来的增量(含整 32 位回绕),换算成 us 返回。
 */
#include "bsp_platform.h"
#include "main.h"

static uint32_t s_cyc_per_us  = 1;   /* 每微秒周期数,init 时刷新 */
static uint64_t s_accum_cyc   = 0;   /* 64 位累计周期 */
static uint32_t s_last_cyc    = 0;   /* 上次读到的 CYCCNT */

void bsp_time_init(void)
{
    /* 使能 trace + DWT 周期计数器 */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U; /* Cortex-M7 unlock, including standalone boot */
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;

    __DSB();
    __ISB();
    uint32_t check = DWT->CYCCNT;
    for (unsigned i = 0; i < 32U; ++i) { __NOP(); }
    if (DWT->CYCCNT == check) {
        Error_Handler(); /* Do not enter a busy wait with a stopped timer. */
    }

    s_cyc_per_us = SystemCoreClock / 1000000U;
    if (s_cyc_per_us == 0U) {
        s_cyc_per_us = 1U;
    }
    s_last_cyc  = DWT->CYCCNT;
    s_accum_cyc = 0;
}

uint64_t bsp_time_us(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    uint32_t now   = DWT->CYCCNT;
    s_accum_cyc   += (uint32_t)(now - s_last_cyc);   /* 自然回绕 */
    s_last_cyc     = now;
    uint64_t us    = s_accum_cyc / s_cyc_per_us;

    if (!primask) {
        __enable_irq();
    }
    return us;
}

void bsp_delay_us(uint32_t us)
{
    /* DWT 忙等。init 序列里最长约 60ms;在 480MHz 下 ~2.9e7 周期 < 32 位范围,安全。 */
    uint32_t start  = DWT->CYCCNT;
    uint32_t target = us * s_cyc_per_us;
    while ((uint32_t)(DWT->CYCCNT - start) < target) {
        /* busy wait */
    }
}
