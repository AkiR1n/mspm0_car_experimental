#include "signal_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "signal_driver.h"
#include "app_state.h"

#define SIGNAL_TASK_PERIOD_MS 10U

void signal_task(void *arg)
{
    TickType_t next;
    uint8_t calibration_active = 0u;

    (void)arg;
    next = xTaskGetTickCount();

    signal_driver_init();

    for (;;) {
        uint8_t calibration_requested =
            app_state_get_imu_calibration_active();

        if (calibration_requested != 0u) {
            if (calibration_active == 0u) {
                signal_driver_init();
                calibration_active = 1u;
            }
        } else {
            calibration_active = 0u;
            signal_driver_update(SIGNAL_TASK_PERIOD_MS);
        }
        vTaskDelayUntil(&next, pdMS_TO_TICKS(SIGNAL_TASK_PERIOD_MS));
    }
}
