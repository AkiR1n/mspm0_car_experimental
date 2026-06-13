#include "bmi088_bus_mspm0.h"

#include <stddef.h>

#include <cmsis_gcc.h>

#include "bmi08_defs.h"
#include "ti_msp_dl_config.h"

#define BMI088_SPI_TIMEOUT_ITERATIONS  (100000u)
#define BMI088_DELAY_LOOP_PER_US       (16u)

#if defined(SPI_BMI088_INST) && \
    defined(GPIO_BMI088_PORT) && \
    defined(GPIO_BMI088_BMI088_ACC_CS_PIN) && \
    defined(GPIO_BMI088_BMI088_GYRO_CS_PIN)
#define BMI088_BUS_HAS_SYSCFG  1
#else
/* TODO: Regenerate SysConfig after the .syscfg BMI088 SPI/GPIO changes so the
 * SPI_BMI088/GPIO_BMI088 macros exist and the real MSPM0 bus path is enabled. */
#define BMI088_BUS_HAS_SYSCFG  0
#endif

#if BMI088_BUS_HAS_SYSCFG
static void Bmi088Bus_AllCsHigh(void)
{
    uint32_t pins = GPIO_BMI088_BMI088_ACC_CS_PIN |
        GPIO_BMI088_BMI088_GYRO_CS_PIN;

#if defined(GPIO_BMI088_FLASH_CS_PIN)
    pins |= GPIO_BMI088_FLASH_CS_PIN;
#endif

    DL_GPIO_setPins(GPIO_BMI088_PORT, pins);
}

static int8_t Bmi088Bus_GetTarget(void *intf_ptr, bmi088_bus_target_t *target)
{
    if ((intf_ptr == NULL) || (target == NULL)) {
        return BMI08_E_NULL_PTR;
    }

    *target = *((bmi088_bus_target_t *)intf_ptr);
    if ((*target != BMI088_BUS_TARGET_ACCEL) &&
        (*target != BMI088_BUS_TARGET_GYRO)) {
        return BMI08_E_INVALID_INPUT;
    }

    return BMI08_OK;
}

static void Bmi088Bus_Select(bmi088_bus_target_t target)
{
    Bmi088Bus_AllCsHigh();

    if (target == BMI088_BUS_TARGET_ACCEL) {
        DL_GPIO_clearPins(GPIO_BMI088_PORT, GPIO_BMI088_BMI088_ACC_CS_PIN);
    } else {
        DL_GPIO_clearPins(GPIO_BMI088_PORT, GPIO_BMI088_BMI088_GYRO_CS_PIN);
    }
}

static void Bmi088Bus_Unselect(void)
{
    Bmi088Bus_AllCsHigh();
}

static int8_t Bmi088Bus_WaitNotBusy(void)
{
    uint32_t timeout = BMI088_SPI_TIMEOUT_ITERATIONS;

    while (DL_SPI_isBusy(SPI_BMI088_INST)) {
        if (timeout-- == 0u) {
            return BMI08_E_COM_FAIL;
        }
    }

    return BMI08_OK;
}

static void Bmi088Bus_DrainRx(void)
{
    while (!DL_SPI_isRXFIFOEmpty(SPI_BMI088_INST)) {
        (void)DL_SPI_receiveData8(SPI_BMI088_INST);
    }
}

static int8_t Bmi088Bus_TransferByte(uint8_t tx, uint8_t *rx)
{
    uint32_t timeout;
    uint8_t rx_byte;

    timeout = BMI088_SPI_TIMEOUT_ITERATIONS;
    while (DL_SPI_isTXFIFOFull(SPI_BMI088_INST)) {
        if (timeout-- == 0u) {
            return BMI08_E_COM_FAIL;
        }
    }

    DL_SPI_transmitData8(SPI_BMI088_INST, tx);

    timeout = BMI088_SPI_TIMEOUT_ITERATIONS;
    while (DL_SPI_isRXFIFOEmpty(SPI_BMI088_INST)) {
        if (timeout-- == 0u) {
            return BMI08_E_COM_FAIL;
        }
    }

    rx_byte = DL_SPI_receiveData8(SPI_BMI088_INST);
    if (rx != NULL) {
        *rx = rx_byte;
    }

    return BMI08_OK;
}
#endif

void Bmi088Bus_Init(void)
{
#if BMI088_BUS_HAS_SYSCFG
    Bmi088Bus_AllCsHigh();
    Bmi088Bus_DrainRx();
#endif
}

int8_t Bmi088Bus_Read(uint8_t reg_addr, uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
#if BMI088_BUS_HAS_SYSCFG
    bmi088_bus_target_t target;
    int8_t rslt;
    uint32_t i;

    if ((reg_data == NULL) && (len != 0u)) {
        return BMI08_E_NULL_PTR;
    }

    rslt = Bmi088Bus_GetTarget(intf_ptr, &target);
    if (rslt != BMI08_OK) {
        return rslt;
    }

    Bmi088Bus_Select(target);
    Bmi088Bus_DrainRx();

    rslt = Bmi088Bus_TransferByte(reg_addr, NULL);
    for (i = 0u; (i < len) && (rslt == BMI08_OK); i++) {
        rslt = Bmi088Bus_TransferByte(0x00u, &reg_data[i]);
    }

    if (rslt == BMI08_OK) {
        rslt = Bmi088Bus_WaitNotBusy();
    }
    Bmi088Bus_Unselect();

    return rslt;
#else
    (void)reg_addr;
    (void)reg_data;
    (void)len;
    (void)intf_ptr;

    return BMI08_E_COM_FAIL;
#endif
}

int8_t Bmi088Bus_Write(uint8_t reg_addr, const uint8_t *reg_data, uint32_t len, void *intf_ptr)
{
#if BMI088_BUS_HAS_SYSCFG
    bmi088_bus_target_t target;
    int8_t rslt;
    uint32_t i;

    if ((reg_data == NULL) && (len != 0u)) {
        return BMI08_E_NULL_PTR;
    }

    rslt = Bmi088Bus_GetTarget(intf_ptr, &target);
    if (rslt != BMI08_OK) {
        return rslt;
    }

    Bmi088Bus_Select(target);
    Bmi088Bus_DrainRx();

    rslt = Bmi088Bus_TransferByte(reg_addr, NULL);
    for (i = 0u; (i < len) && (rslt == BMI08_OK); i++) {
        rslt = Bmi088Bus_TransferByte(reg_data[i], NULL);
    }

    if (rslt == BMI08_OK) {
        rslt = Bmi088Bus_WaitNotBusy();
    }
    Bmi088Bus_Unselect();

    return rslt;
#else
    (void)reg_addr;
    (void)reg_data;
    (void)len;
    (void)intf_ptr;

    return BMI08_E_COM_FAIL;
#endif
}

void Bmi088Bus_DelayUs(uint32_t period_us, void *intf_ptr)
{
    (void)intf_ptr;

    while (period_us-- > 0u) {
        uint32_t loops = BMI088_DELAY_LOOP_PER_US;

        while (loops-- > 0u) {
            __NOP();
        }
    }
}
