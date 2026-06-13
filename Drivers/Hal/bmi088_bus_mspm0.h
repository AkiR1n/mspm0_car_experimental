#ifndef BMI088_BUS_MSPM0_H_
#define BMI088_BUS_MSPM0_H_

#include <stdint.h>

typedef enum {
    BMI088_BUS_TARGET_ACCEL = 0,
    BMI088_BUS_TARGET_GYRO = 1,
} bmi088_bus_target_t;

void Bmi088Bus_Init(void);
int8_t Bmi088Bus_Read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr);
int8_t Bmi088Bus_Write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr);
void Bmi088Bus_DelayUs(uint32_t period_us, void *intf_ptr);

#endif /* BMI088_BUS_MSPM0_H_ */
