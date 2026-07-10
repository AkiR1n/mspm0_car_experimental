#include "bmi088_drv.h"

#include <string.h>

#include "bmi08.h"
#include "bmi08_defs.h"
#include "bmi08x.h"
#include "bmi088_bus_mspm0.h"

#define BMI088_ACCEL_CHIP_ID_EXPECTED  (0x1Eu)
#define BMI088_GYRO_CHIP_ID_EXPECTED   (0x0Fu)
/* Current Phase 3 config: BMI088_ACCEL_RANGE_6G -> +/-6 g full scale. */
#define BMI088_ACCEL_RANGE_G           (6.0f)
/* Current Phase 3 config: BMI08_GYRO_RANGE_500_DPS -> +/-500 dps full scale. */
#define BMI088_GYRO_RANGE_DPS          (500.0f)
#define BMI088_GRAVITY_MPS2            (9.80665f)
#define BMI088_RAW_FULL_SCALE          (32768.0f)
/* Conversion factors for the configured ranges above. */
#define BMI088_ACCEL_MPS2_PER_LSB      ((BMI088_ACCEL_RANGE_G * BMI088_GRAVITY_MPS2) / BMI088_RAW_FULL_SCALE)
#define BMI088_GYRO_DPS_PER_LSB        (BMI088_GYRO_RANGE_DPS / BMI088_RAW_FULL_SCALE)

static struct bmi08_dev s_bmi088;
static bmi088_bus_target_t s_accel_target = BMI088_BUS_TARGET_ACCEL;
static bmi088_bus_target_t s_gyro_target = BMI088_BUS_TARGET_GYRO;
static uint8_t s_ready;
static uint8_t s_temperature_valid;
static float s_temperature_c;
static bmi088_diag_t s_diag;

static void Bmi088_BindDevice(void)
{
    memset(&s_bmi088, 0, sizeof(s_bmi088));

    s_bmi088.intf = BMI08_SPI_INTF;
    s_bmi088.variant = BMI088_VARIANT;
    s_bmi088.read = Bmi088Bus_Read;
    s_bmi088.write = Bmi088Bus_Write;
    s_bmi088.delay_us = Bmi088Bus_DelayUs;
    s_bmi088.intf_ptr_accel = &s_accel_target;
    s_bmi088.intf_ptr_gyro = &s_gyro_target;
    s_bmi088.read_write_len = 32u;
}

static int Bmi088_CheckResult(int8_t rslt)
{
    return (rslt == BMI08_OK) ? 0 : (int)rslt;
}

static bmi088_diag_error_t Bmi088_ClassifyApiError(int8_t rslt,
                                                   bmi088_diag_stage_t stage,
                                                   bmi088_diag_error_t fallback)
{
    if (rslt == BMI08_OK) {
        return BMI088_DIAG_OK;
    }
    if (rslt == BMI08_E_COM_FAIL) {
        return BMI088_DIAG_SPI_TIMEOUT;
    }
    return fallback;
}

static void Bmi088_SetDiag(bmi088_diag_error_t error,
                           bmi088_diag_stage_t stage,
                           int result)
{
    s_diag.error = error;
    s_diag.stage = stage;
    s_diag.result = result;
    s_diag.ready = s_ready;
    s_diag.accel_chip_id = s_bmi088.accel_chip_id;
    s_diag.gyro_chip_id = s_bmi088.gyro_chip_id;
    s_diag.expected_accel_chip_id = BMI088_ACCEL_CHIP_ID_EXPECTED;
    s_diag.expected_gyro_chip_id = BMI088_GYRO_CHIP_ID_EXPECTED;
}

int Bmi088_Init(void)
{
    struct bmi08_gyro_int_channel_cfg gyro_drdy;
    int8_t rslt;

    s_ready = 0u;
    s_temperature_valid = 0u;
    s_temperature_c = 0.0f;
    memset(&s_diag, 0, sizeof(s_diag));
    s_diag.expected_accel_chip_id = BMI088_ACCEL_CHIP_ID_EXPECTED;
    s_diag.expected_gyro_chip_id = BMI088_GYRO_CHIP_ID_EXPECTED;
    s_diag.stage = BMI088_DIAG_STAGE_BUS_INIT;
    Bmi088Bus_Init();
    Bmi088_BindDevice();

    rslt = bmi08xa_init(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_ACCEL_INIT,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_ACCEL_INIT,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }
    if (s_bmi088.accel_chip_id != BMI088_ACCEL_CHIP_ID_EXPECTED) {
        Bmi088_SetDiag(BMI088_DIAG_ACCEL_ID_MISMATCH,
                       BMI088_DIAG_STAGE_ACCEL_ID,
                       BMI08_E_DEV_NOT_FOUND);
        return BMI08_E_DEV_NOT_FOUND;
    }
    Bmi088_SetDiag(BMI088_DIAG_OK, BMI088_DIAG_STAGE_ACCEL_ID, 0);

    rslt = bmi08g_init(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_GYRO_INIT,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_GYRO_INIT,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }
    if (s_bmi088.gyro_chip_id != BMI088_GYRO_CHIP_ID_EXPECTED) {
        Bmi088_SetDiag(BMI088_DIAG_GYRO_ID_MISMATCH,
                       BMI088_DIAG_STAGE_GYRO_ID,
                       BMI08_E_DEV_NOT_FOUND);
        return BMI08_E_DEV_NOT_FOUND;
    }
    Bmi088_SetDiag(BMI088_DIAG_OK, BMI088_DIAG_STAGE_GYRO_ID, 0);

    s_bmi088.accel_cfg.power = BMI08_ACCEL_PM_ACTIVE;
    rslt = bmi08a_set_power_mode(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_ACCEL_POWER,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_ACCEL_POWER,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    s_bmi088.accel_cfg.odr = BMI08_ACCEL_ODR_400_HZ;
    s_bmi088.accel_cfg.bw = BMI08_ACCEL_BW_NORMAL;
    s_bmi088.accel_cfg.range = BMI088_ACCEL_RANGE_6G;
    rslt = bmi08xa_set_meas_conf(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_ACCEL_CONFIG,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_ACCEL_CONFIG,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    s_bmi088.gyro_cfg.power = BMI08_GYRO_PM_NORMAL;
    rslt = bmi08g_set_power_mode(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_GYRO_POWER,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_GYRO_POWER,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    s_bmi088.gyro_cfg.odr = BMI08_GYRO_BW_47_ODR_400_HZ;
    s_bmi088.gyro_cfg.bw = BMI08_GYRO_BW_47_ODR_400_HZ;
    s_bmi088.gyro_cfg.range = BMI08_GYRO_RANGE_500_DPS;
    rslt = bmi08g_set_meas_conf(&s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_GYRO_CONFIG,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_GYRO_CONFIG,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    memset(&gyro_drdy, 0, sizeof(gyro_drdy));
    gyro_drdy.int_channel = BMI08_INT_CHANNEL_3;
    gyro_drdy.int_type = BMI08_GYRO_INT_DATA_RDY;
    gyro_drdy.int_pin_cfg.lvl = BMI08_INT_ACTIVE_HIGH;
    gyro_drdy.int_pin_cfg.output_mode = BMI08_INT_MODE_PUSH_PULL;
    gyro_drdy.int_pin_cfg.enable_int_pin = BMI08_ENABLE;
    rslt = bmi08g_set_int_config(&gyro_drdy, &s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_GYRO_INTERRUPT,
                                               BMI088_DIAG_INIT_CONFIG_FAILED),
                       BMI088_DIAG_STAGE_GYRO_INTERRUPT,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    s_ready = 1u;
    Bmi088_SetDiag(BMI088_DIAG_OK, BMI088_DIAG_STAGE_GYRO_INTERRUPT, 0);
    return 0;
}

int Bmi088_ReadRaw(bmi088_sample_t *sample)
{
    struct bmi08_sensor_data accel;
    struct bmi08_sensor_data gyro;
    int8_t rslt;

    if (sample == NULL) {
        Bmi088_SetDiag(BMI088_DIAG_NULL_ARG, BMI088_DIAG_STAGE_NONE, BMI08_E_NULL_PTR);
        return BMI08_E_NULL_PTR;
    }
    if (s_ready == 0u) {
        Bmi088_SetDiag(BMI088_DIAG_NOT_READY, BMI088_DIAG_STAGE_NONE, BMI08_E_DEV_NOT_FOUND);
        return BMI08_E_DEV_NOT_FOUND;
    }

    memset(sample, 0, sizeof(*sample));

    rslt = bmi08a_get_data(&accel, &s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_READ_ACCEL,
                                               BMI088_DIAG_READ_FAILED),
                       BMI088_DIAG_STAGE_READ_ACCEL,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    rslt = bmi08g_get_data(&gyro, &s_bmi088);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(rslt,
                                               BMI088_DIAG_STAGE_READ_GYRO,
                                               BMI088_DIAG_READ_FAILED),
                       BMI088_DIAG_STAGE_READ_GYRO,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    sample->accel_raw[0] = accel.x;
    sample->accel_raw[1] = accel.y;
    sample->accel_raw[2] = accel.z;
    sample->gyro_raw[0] = gyro.x;
    sample->gyro_raw[1] = gyro.y;
    sample->gyro_raw[2] = gyro.z;

    sample->accel_mps2[0] = (float)accel.x * BMI088_ACCEL_MPS2_PER_LSB;
    sample->accel_mps2[1] = (float)accel.y * BMI088_ACCEL_MPS2_PER_LSB;
    sample->accel_mps2[2] = (float)accel.z * BMI088_ACCEL_MPS2_PER_LSB;
    sample->gyro_dps[0] = (float)gyro.x * BMI088_GYRO_DPS_PER_LSB;
    sample->gyro_dps[1] = (float)gyro.y * BMI088_GYRO_DPS_PER_LSB;
    sample->gyro_dps[2] = (float)gyro.z * BMI088_GYRO_DPS_PER_LSB;
    sample->temperature_c = s_temperature_c;
    sample->temperature_valid = s_temperature_valid;

    sample->accel_chip_id = s_bmi088.accel_chip_id;
    sample->gyro_chip_id = s_bmi088.gyro_chip_id;
    sample->ready = s_ready;

    s_diag.last_sample = *sample;
    Bmi088_SetDiag(BMI088_DIAG_OK, BMI088_DIAG_STAGE_READ_GYRO, 0);
    return 0;
}

int Bmi088_ReadTemperature(float *temperature_c)
{
    int32_t temperature_millic;
    int8_t rslt;

    if (temperature_c == NULL) {
        Bmi088_SetDiag(BMI088_DIAG_NULL_ARG,
                       BMI088_DIAG_STAGE_READ_TEMPERATURE,
                       BMI08_E_NULL_PTR);
        return BMI08_E_NULL_PTR;
    }
    if (s_ready == 0u) {
        Bmi088_SetDiag(BMI088_DIAG_NOT_READY,
                       BMI088_DIAG_STAGE_READ_TEMPERATURE,
                       BMI08_E_DEV_NOT_FOUND);
        return BMI08_E_DEV_NOT_FOUND;
    }

    rslt = bmi08a_get_sensor_temperature(&s_bmi088, &temperature_millic);
    if (rslt != BMI08_OK) {
        Bmi088_SetDiag(Bmi088_ClassifyApiError(
                           rslt,
                           BMI088_DIAG_STAGE_READ_TEMPERATURE,
                           BMI088_DIAG_TEMPERATURE_READ_FAILED),
                       BMI088_DIAG_STAGE_READ_TEMPERATURE,
                       Bmi088_CheckResult(rslt));
        return Bmi088_CheckResult(rslt);
    }

    s_temperature_c = (float)temperature_millic / 1000.0f;
    s_temperature_valid = 1u;
    *temperature_c = s_temperature_c;
    Bmi088_SetDiag(BMI088_DIAG_OK, BMI088_DIAG_STAGE_READ_TEMPERATURE, 0);
    return 0;
}

uint8_t Bmi088_IsReady(void)
{
    return s_ready;
}

void Bmi088_GetDiag(bmi088_diag_t *diag)
{
    if (diag != NULL) {
        *diag = s_diag;
    }
}

const char *Bmi088_DiagErrorName(bmi088_diag_error_t error)
{
    switch (error) {
    case BMI088_DIAG_OK:
        return "ok";
    case BMI088_DIAG_SPI_TIMEOUT:
        return "spi_timeout";
    case BMI088_DIAG_ACCEL_ID_MISMATCH:
        return "accel_id_mismatch";
    case BMI088_DIAG_GYRO_ID_MISMATCH:
        return "gyro_id_mismatch";
    case BMI088_DIAG_INIT_CONFIG_FAILED:
        return "init_config_failed";
    case BMI088_DIAG_READ_FAILED:
        return "read_failed";
    case BMI088_DIAG_NOT_READY:
        return "not_ready";
    case BMI088_DIAG_NULL_ARG:
        return "null_arg";
    case BMI088_DIAG_TEMPERATURE_READ_FAILED:
        return "temperature_read_failed";
    default:
        return "unknown";
    }
}

const char *Bmi088_DiagStageName(bmi088_diag_stage_t stage)
{
    switch (stage) {
    case BMI088_DIAG_STAGE_NONE:
        return "none";
    case BMI088_DIAG_STAGE_BUS_INIT:
        return "bus_init";
    case BMI088_DIAG_STAGE_ACCEL_INIT:
        return "accel_init";
    case BMI088_DIAG_STAGE_ACCEL_ID:
        return "accel_id";
    case BMI088_DIAG_STAGE_GYRO_INIT:
        return "gyro_init";
    case BMI088_DIAG_STAGE_GYRO_ID:
        return "gyro_id";
    case BMI088_DIAG_STAGE_ACCEL_POWER:
        return "accel_power";
    case BMI088_DIAG_STAGE_ACCEL_CONFIG:
        return "accel_config";
    case BMI088_DIAG_STAGE_GYRO_POWER:
        return "gyro_power";
    case BMI088_DIAG_STAGE_GYRO_CONFIG:
        return "gyro_config";
    case BMI088_DIAG_STAGE_GYRO_INTERRUPT:
        return "gyro_interrupt";
    case BMI088_DIAG_STAGE_READ_ACCEL:
        return "read_accel";
    case BMI088_DIAG_STAGE_READ_GYRO:
        return "read_gyro";
    case BMI088_DIAG_STAGE_READ_TEMPERATURE:
        return "read_temperature";
    default:
        return "unknown";
    }
}
