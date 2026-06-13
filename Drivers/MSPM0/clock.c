#include "clock.h"

#include "ti_msp_dl_config.h"

static uint16_t s_usec_last_low;
static uint32_t s_usec_high;

static uint16_t mspm0_usec_timer_low(void)
{
#if defined TIMER_USEC_INST
    const uint32_t load = TIMER_USEC_INST_LOAD_VALUE;
    const uint32_t count = DL_TimerG_getTimerCount(TIMER_USEC_INST);

    return (uint16_t)((load - count) & 0xFFFFu);
#else
    return 0u;
#endif
}

/* 原裸机实现是忙等循环，FreeRTOS 下改成 vTaskDelay 让出 CPU。
 * 若在调度器启动前误调用，则直接返回，避免在 main() 初始化阶段卡死。 */
int mspm0_delay_ms(unsigned long num_ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) {
        return 0;
    }
    vTaskDelay(pdMS_TO_TICKS(num_ms));
    return 0;
}

int mspm0_get_clock_ms(unsigned long *count)
{
    if (!count) return 1;
    *count = tick_ms;
    return 0;
}

void mspm0_clock_start_usec_timer(void)
{
#if defined TIMER_USEC_INST
    DL_TimerG_setTimerCount(TIMER_USEC_INST, TIMER_USEC_INST_LOAD_VALUE);
    s_usec_last_low = 0u;
    s_usec_high = 0u;
    DL_TimerG_startCounter(TIMER_USEC_INST);
#endif
}

uint32_t mspm0_now_us(void)
{
#if defined TIMER_USEC_INST
    uint16_t low;
    uint32_t now;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    low = mspm0_usec_timer_low();
    if (low < s_usec_last_low) {
        s_usec_high += 0x10000u;
    }
    s_usec_last_low = low;
    now = s_usec_high + (uint32_t)low;
    if (primask == 0u) {
        __enable_irq();
    }

    return now;
#else
    return (uint32_t)(mspm0_now_ms() * 1000UL);
#endif
}
