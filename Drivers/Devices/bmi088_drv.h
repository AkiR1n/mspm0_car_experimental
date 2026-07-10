#ifndef BMI088_DRV_H_
#define BMI088_DRV_H_

#include <stdint.h>

typedef struct {
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    float accel_mps2[3];
    float gyro_dps[3];
    float temperature_c;
    uint8_t accel_chip_id;
    uint8_t gyro_chip_id;
    uint8_t ready;
    uint8_t temperature_valid;
} bmi088_sample_t;

typedef enum {
    BMI088_DIAG_OK = 0,
    BMI088_DIAG_SPI_TIMEOUT,
    BMI088_DIAG_ACCEL_ID_MISMATCH,
    BMI088_DIAG_GYRO_ID_MISMATCH,
    BMI088_DIAG_INIT_CONFIG_FAILED,
    BMI088_DIAG_READ_FAILED,
    BMI088_DIAG_NOT_READY,
    BMI088_DIAG_NULL_ARG,
    BMI088_DIAG_TEMPERATURE_READ_FAILED,
} bmi088_diag_error_t;

typedef enum {
    BMI088_DIAG_STAGE_NONE = 0,
    BMI088_DIAG_STAGE_BUS_INIT,
    BMI088_DIAG_STAGE_ACCEL_INIT,
    BMI088_DIAG_STAGE_ACCEL_ID,
    BMI088_DIAG_STAGE_GYRO_INIT,
    BMI088_DIAG_STAGE_GYRO_ID,
    BMI088_DIAG_STAGE_ACCEL_POWER,
    BMI088_DIAG_STAGE_ACCEL_CONFIG,
    BMI088_DIAG_STAGE_GYRO_POWER,
    BMI088_DIAG_STAGE_GYRO_CONFIG,
    BMI088_DIAG_STAGE_GYRO_INTERRUPT,
    BMI088_DIAG_STAGE_READ_ACCEL,
    BMI088_DIAG_STAGE_READ_GYRO,
    BMI088_DIAG_STAGE_READ_TEMPERATURE,
} bmi088_diag_stage_t;

typedef struct {
    bmi088_diag_error_t error;
    bmi088_diag_stage_t stage;
    int result;
    uint8_t ready;
    uint8_t accel_chip_id;
    uint8_t gyro_chip_id;
    uint8_t expected_accel_chip_id;
    uint8_t expected_gyro_chip_id;
    bmi088_sample_t last_sample;
} bmi088_diag_t;

int Bmi088_Init(void);
int Bmi088_ReadRaw(bmi088_sample_t *sample);
int Bmi088_ReadTemperature(float *temperature_c);
uint8_t Bmi088_IsReady(void);
void Bmi088_GetDiag(bmi088_diag_t *diag);
const char *Bmi088_DiagErrorName(bmi088_diag_error_t error);
const char *Bmi088_DiagStageName(bmi088_diag_stage_t stage);

#endif /* BMI088_DRV_H_ */
