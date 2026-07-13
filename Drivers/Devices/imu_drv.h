#ifndef IMU_DRV_H_
#define IMU_DRV_H_

#include <stddef.h>
#include <stdint.h>

typedef enum {
    IMU_BACKEND_WIT_UART = 0,
    IMU_BACKEND_BMI088 = 1,
} imu_backend_t;

typedef enum {
    IMU_AXIS_X = 0,
    IMU_AXIS_Y = 1,
    IMU_AXIS_Z = 2,
} imu_axis_t;

typedef enum {
    IMU_BIAS_SOURCE_NONE = 0,
    IMU_BIAS_SOURCE_STARTUP = 1,
    IMU_BIAS_SOURCE_MANUAL = 2,
    IMU_BIAS_SOURCE_FALLBACK = 3,
    IMU_BIAS_SOURCE_AUTO = 4,
} imu_bias_source_t;

typedef struct {
    imu_backend_t backend;
    uint8_t auto_calibration;
    uint16_t warmup_ms;
    float stable_gyro_threshold;
    uint16_t stable_hold_ms;
    uint8_t estimate_gyro_bias;
    uint8_t apply_dmp_bias;
    uint8_t zero_yaw_on_stable;
    uint8_t integrate_gyro_yaw;
    uint16_t gyro_bias_sample_ms;
    uint8_t track_gyro_bias;
    float gyro_bias_track_threshold_dps;
    uint16_t gyro_bias_track_hold_ms;
    float gyro_bias_track_alpha;
    float gyro_bias_startup_std_limit_dps;
    float gyro_bias_startup_abs_limit_dps;
    uint8_t use_gyro_z_bias_fallback;
    float gyro_z_bias_fallback;
    float gyro_z_nominal_bias_fallback;
    /* body axis i = sensor axis map[i] * sign[i]; sign values are normalized to +/-1. */
    uint8_t accel_axis_map[3];
    int8_t accel_axis_sign[3];
    uint8_t gyro_axis_map[3];
    int8_t gyro_axis_sign[3];
    /* Multiplicative calibration after nominal LSB-to-dps conversion. */
    float   gyro_scale[3];
    float   gyro_z_sign;
    /* Legacy compatibility only; explicit gyro_scale[] is preferred. */
    float   gyro_sens_override;
} imu_cfg_t;

typedef struct {
    uint8_t ready;
    uint8_t stable;
    float   yaw_deg;
    float   pitch_deg;
    float   roll_deg;
    float   gyro_x;
    float   gyro_y;
    float   gyro_z;
    float   accel_x;
    float   accel_y;
    float   accel_z;
    int16_t accel_raw_counts[3];
    int16_t gyro_raw_counts[3];
    float   temperature_c;
    uint8_t temperature_valid;
    int32_t temperature_last_status;
    uint32_t temperature_read_error_count;
    uint32_t sample_timestamp_us;
    uint32_t sample_sequence;
    uint32_t sample_dt_us;
    uint32_t sample_read_count;
    uint32_t sample_read_error_count;
    int32_t sample_last_status;
    uint8_t sample_valid;
    uint32_t uptime_ms;
    uint32_t uptime_us_remainder;
    uint32_t stable_ms;
    uint32_t stable_hold_accum_ms;
    uint8_t bias_committed;
    uint8_t yaw_zeroed;
    imu_bias_source_t bias_source;
    uint32_t gyro_bias_sample_count;
    uint32_t gyro_bias_elapsed_ms;
    uint32_t gyro_bias_retry_count;
    uint32_t gyro_bias_track_still_ms;
    uint32_t gyro_z_bias_track_still_ms;
    float yaw_deg_raw;
    float yaw_nominal_deg;
    float yaw_unwrapped_deg;
    float yaw_nominal_unwrapped_deg;
    float yaw_zero_deg;
    float yaw_rel_deg;
    float gyro_sens_lsb_per_dps;
    float gyro_scale[3];
    float gyro_bias_stddev[3];
    float gyro_x_bias;
    float gyro_y_bias;
    float gyro_z_bias;
    float gyro_x_raw;
    float gyro_y_raw;
    float gyro_z_raw;
    float gyro_z_nominal;
    float gyro_z_nominal_bias;
    float gyro_z_nominal_bias_accum;
    float gyro_x_bias_accum_sq;
    float gyro_y_bias_accum_sq;
    float gyro_z_bias_accum_sq;
    float gyro_bias_accum_max_abs;
    float gyro_x_bias_accum;
    float gyro_y_bias_accum;
    float gyro_z_bias_accum;
    imu_cfg_t cfg;
} imu_t;

extern const imu_cfg_t IMU_CONFIG_DEFAULT;

int Imu_Init(imu_t *imu, const imu_cfg_t *cfg);
void Imu_Refresh(imu_t *imu, uint32_t dt_ms);
void Imu_RefreshUs(imu_t *imu, uint32_t dt_us);
int Imu_RefreshUsAt(imu_t *imu,
                    uint32_t dt_us,
                    uint32_t timestamp_us,
                    uint32_t sequence);
int Imu_UpdateTemperature(imu_t *imu);
void Imu_SetGyroZSign(imu_t *imu, float sign);
void Imu_SetGyroSensOverride(imu_t *imu, float sens);
void Imu_SetGyroScaleZ(imu_t *imu, float scale);
void Imu_ApplyGyroZBiasRefinement(imu_t *imu,
                                   float gyro_z_residual_dps,
                                   float gyro_z_nominal_residual_dps);
void Imu_ApplyGyroZBiasRefinementWithSource(imu_t *imu,
                                             float gyro_z_residual_dps,
                                             float gyro_z_nominal_residual_dps,
                                             imu_bias_source_t source);
const char *Imu_BackendName(imu_backend_t backend);
const char *Imu_BiasSourceName(imu_bias_source_t source);

#endif
