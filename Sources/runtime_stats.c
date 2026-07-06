#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "clock.h"

void vMainConfigureRunTimeStats(void)
{
    /* TIMER_USEC is started before the scheduler in main(). */
}

uint32_t ulMainGetRunTimeCounterValue(void)
{
    return mspm0_now_us();
}
