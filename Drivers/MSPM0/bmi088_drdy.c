#include "bmi088_drdy.h"

#include "clock.h"

static volatile TaskHandle_t s_waiting_task;
static volatile uint32_t s_latest_timestamp_us;
static volatile uint32_t s_sequence;

void Bmi088Drdy_BindCurrentTask(void)
{
    taskENTER_CRITICAL();
    s_waiting_task = xTaskGetCurrentTaskHandle();
    s_latest_timestamp_us = 0u;
    s_sequence = 0u;
    taskEXIT_CRITICAL();

    while (ulTaskNotifyTake(pdTRUE, 0u) != 0u) {
    }
}

void Bmi088Drdy_UnbindTask(void)
{
    taskENTER_CRITICAL();
    s_waiting_task = NULL;
    taskEXIT_CRITICAL();
}

uint32_t Bmi088Drdy_Wait(bmi088_drdy_event_t *event, TickType_t timeout_ticks)
{
    uint32_t notification_count;

    notification_count = ulTaskNotifyTake(pdTRUE, timeout_ticks);
    taskENTER_CRITICAL();
    notification_count += ulTaskNotifyTake(pdTRUE, 0u);
    if (event != NULL) {
        event->timestamp_us = s_latest_timestamp_us;
        event->sequence = s_sequence;
        event->notification_count = notification_count;
    }
    taskEXIT_CRITICAL();

    return notification_count;
}

void Bmi088Drdy_OnEdgeIRQ(void)
{
    BaseType_t higher_priority_task_woken = pdFALSE;
    TaskHandle_t waiting_task = (TaskHandle_t)s_waiting_task;

    s_latest_timestamp_us = mspm0_now_us();
    ++s_sequence;

    if (waiting_task != NULL) {
        vTaskNotifyGiveFromISR(waiting_task, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}
