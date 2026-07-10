#ifndef BMI088_DRDY_H_
#define BMI088_DRDY_H_

#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

typedef struct {
    uint32_t timestamp_us;
    uint32_t sequence;
    uint32_t notification_count;
} bmi088_drdy_event_t;

void Bmi088Drdy_BindCurrentTask(void);
void Bmi088Drdy_UnbindTask(void);
uint32_t Bmi088Drdy_Wait(bmi088_drdy_event_t *event, TickType_t timeout_ticks);
void Bmi088Drdy_OnEdgeIRQ(void);

#endif /* BMI088_DRDY_H_ */
