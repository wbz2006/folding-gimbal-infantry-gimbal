/**
 ******************************************************************************
 * @file	bsp_dwt.c
 * @author  Wang Hongxi
 * @author modified by Neo with annotation
 * @version V1.1.0
 * @date    2022/3/8
 * @brief
 */

#include "bsp_dwt.h"
#include "main.h"
#include "cmsis_os.h"

static DWT_Time_t SysTime;
static uint32_t CPU_FREQ_Hz, CPU_FREQ_Hz_ms, CPU_FREQ_Hz_us;
static uint32_t CYCCNT_RountCount;
static uint32_t CYCCNT_LAST;
static uint64_t CYCCNT64;

static uint64_t DWT_GetCYCCNT64(void)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t cnt_now = DWT->CYCCNT;
    if (cnt_now < CYCCNT_LAST)
        CYCCNT_RountCount++;
    CYCCNT_LAST = cnt_now;
    uint64_t total = ((uint64_t)CYCCNT_RountCount << 32) | (uint64_t)cnt_now;
    CYCCNT64 = total;
    __set_PRIMASK(primask);
    return total;
}

void DWT_Init(uint32_t CPU_Freq_mHz)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = (uint32_t)0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    CPU_FREQ_Hz = CPU_Freq_mHz * 1000000U;
    CPU_FREQ_Hz_ms = CPU_FREQ_Hz / 1000U;
    CPU_FREQ_Hz_us = CPU_FREQ_Hz / 1000000U;
    CYCCNT_RountCount = 0;
    CYCCNT_LAST = 0;
    CYCCNT64 = 0;

    (void)DWT_GetCYCCNT64();
}

float DWT_GetDeltaT(uint32_t *cnt_last)
{
    uint64_t total = DWT_GetCYCCNT64();
    uint32_t cnt_now = (uint32_t)total;
    float dt = ((uint32_t)(cnt_now - *cnt_last)) / ((float)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;
    return dt;
}

double DWT_GetDeltaT64(uint32_t *cnt_last)
{
    uint64_t total = DWT_GetCYCCNT64();
    uint32_t cnt_now = (uint32_t)total;
    double dt = ((uint32_t)(cnt_now - *cnt_last)) / ((double)(CPU_FREQ_Hz));
    *cnt_last = cnt_now;
    return dt;
}

void DWT_SysTimeUpdate(void)
{
    uint64_t total = DWT_GetCYCCNT64();
    if (CPU_FREQ_Hz == 0U || CPU_FREQ_Hz_ms == 0U || CPU_FREQ_Hz_us == 0U)
        return;

    uint64_t sec = total / CPU_FREQ_Hz;
    uint64_t rem_s = total - sec * CPU_FREQ_Hz;
    uint64_t msec = rem_s / CPU_FREQ_Hz_ms;
    uint64_t rem_ms = rem_s - msec * CPU_FREQ_Hz_ms;
    uint64_t usec = rem_ms / CPU_FREQ_Hz_us;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    SysTime.s = (uint32_t)sec;
    SysTime.ms = (uint16_t)msec;
    SysTime.us = (uint16_t)usec;
    __set_PRIMASK(primask);
}

float DWT_GetTimeline_s(void)
{
    uint64_t total = DWT_GetCYCCNT64();
    if (CPU_FREQ_Hz == 0U)
        return 0.0f;
    return (float)((double)total / (double)CPU_FREQ_Hz);
}

float DWT_GetTimeline_ms(void)
{
    uint64_t total = DWT_GetCYCCNT64();
    if (CPU_FREQ_Hz_ms == 0U)
        return 0.0f;
    return (float)((double)total / (double)CPU_FREQ_Hz_ms);
}

uint64_t DWT_GetTimeline_us(void)
{
    uint64_t total = DWT_GetCYCCNT64();
    if (CPU_FREQ_Hz_us == 0U)
        return 0ULL;
    return total / CPU_FREQ_Hz_us;
}

void DWT_Delay(float Delay)
{
    if (Delay <= 0.0f || CPU_FREQ_Hz == 0U)
        return;
    uint64_t start = DWT_GetCYCCNT64();
    uint64_t wait_cycles = (uint64_t)((double)Delay * (double)CPU_FREQ_Hz);

    while ((DWT_GetCYCCNT64() - start) < wait_cycles)
        ;
}
