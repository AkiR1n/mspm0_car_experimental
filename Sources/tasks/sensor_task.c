#include "sensor_task.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_state.h"
#include "chassis_system.h"
#include "clock.h"
#include "imu_drv.h"
#include "line_sensor.h"
#include "uart_printf.h"
#include "yaw_estimator.h"
#include "yaw_mathacl.h"
#include "yaw_quat_ekf.h"

#define SENSOR_TASK_PERIOD_MS  10U
#define SENSOR_TASK_ENABLE_IMU 1U
#define SENSOR_TASK_GYRO_Z_ABS_MAX_DPS 450.0f
#define SENSOR_TASK_BMI088_DEFAULT_DT_US (SENSOR_TASK_PERIOD_MS * 1000U)
#define SENSOR_TASK_BMI088_MAX_DT_US     50000U
#define SENSOR_TASK_GYRO_Z_FILTER_ALPHA  0.30f
#define SENSOR_TASK_GYRO_Z_SPIKE_DPS     150.0f
#define SENSOR_TASK_BMI088_GYRO_Z_SIGN   (-1.0f)
#define SENSOR_TASK_BMI088_GYRO_SENS_OVERRIDE 66.35f
#define SENSOR_TASK_BMI088_GYRO_Z_BIAS_FALLBACK (-0.0550f)
#define SENSOR_TASK_BMI088_GYRO_Z_NOMINAL_BIAS_FALLBACK (-0.0558f)
#define SENSOR_TASK_BMI088_STARTUP_BIAS_STD_LIMIT_DPS 0.25f
#define SENSOR_TASK_BMI088_STARTUP_BIAS_ABS_LIMIT_DPS 2.0f
#define SENSOR_TASK_YAW_ESTIMATOR_ENABLE 1U
#define SENSOR_TASK_QUAT_EKF_ENABLE      1U
#define SENSOR_TASK_QUAT_EKF_YAWRATE_ENABLE 1U
#define SENSOR_TASK_AUTO_BIAS_ENABLE     0U
#define SENSOR_TASK_STILL_SPEED_MAX_MPS  0.015f
#define SENSOR_TASK_STILL_GYRO_MAX_DPS   0.25f
#define SENSOR_TASK_STILL_GYRO_STD_MAX_DPS 0.12f
#define SENSOR_TASK_STILL_HOLD_MS        1200U
#define SENSOR_TASK_AUTO_BIAS_ALPHA      0.002f
#define SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS 0.0005f
#define SENSOR_TASK_ACCEL_NORM_MIN_SQ    (8.30f * 8.30f)
#define SENSOR_TASK_ACCEL_NORM_MAX_SQ    (11.30f * 11.30f)

static const yaw_estimator_cfg_t k_yaw_estimator_cfg = {
    .process_yaw_var = 0.0005f,
    .process_bias_var = 0.0000005f,
    .static_rate_var = 0.0025f,
};

static const yaw_quat_ekf_cfg_t k_yaw_quat_ekf_cfg = {
    .process_var = 0.00008f,
    .accel_var = 0.030f,
    .accel_norm_min = 8.30f,
    .accel_norm_max = 11.30f,
    .accel_residual_max = 0.35f,
    .max_correction_rad = 0.030f,
};

static const imu_cfg_t k_main_imu_cfg = {
    .backend = IMU_BACKEND_BMI088,
    .auto_calibration = 0u,
    .warmup_ms = 300u,
    .stable_gyro_threshold = 2.0f,
    .stable_hold_ms = 300u,
    .estimate_gyro_bias = 1u,
    .apply_dmp_bias = 0u,
    .zero_yaw_on_stable = 0u,
    .integrate_gyro_yaw = 1u,
    .gyro_bias_sample_ms = 5000u,
    .track_gyro_bias = 0u,
    .gyro_bias_track_threshold_dps = 0.30f,
    .gyro_bias_track_hold_ms = 1000u,
    .gyro_bias_track_alpha = 0.005f,
    .gyro_bias_startup_std_limit_dps = SENSOR_TASK_BMI088_STARTUP_BIAS_STD_LIMIT_DPS,
    .gyro_bias_startup_abs_limit_dps = SENSOR_TASK_BMI088_STARTUP_BIAS_ABS_LIMIT_DPS,
    .use_gyro_z_bias_fallback = 1u,
    .gyro_z_bias_fallback = SENSOR_TASK_BMI088_GYRO_Z_BIAS_FALLBACK,
    .gyro_z_nominal_bias_fallback = SENSOR_TASK_BMI088_GYRO_Z_NOMINAL_BIAS_FALLBACK,
    .accel_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .accel_axis_sign = { 1, 1, 1 },
    .gyro_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .gyro_axis_sign = { 1, 1, 1 },
    .gyro_z_sign = SENSOR_TASK_BMI088_GYRO_Z_SIGN,
    .gyro_sens_override = SENSOR_TASK_BMI088_GYRO_SENS_OVERRIDE,
};

static float absf_local(float value)
{
    return (value < 0.0f) ? -value : value;
}

#if SENSOR_TASK_AUTO_BIAS_ENABLE
static float clampf_local(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}
#endif

static uint8_t command_is_stationary(const chassis_command_t *command)
{
    if (command == NULL) {
        return 0u;
    }
    if (command->stop != 0u) {
        return 1u;
    }
    if ((absf_local(command->v_mps) <= 0.005f) &&
        (absf_local(command->w_radps) <= 0.005f) &&
        (absf_local(command->left_duty) <= 0.005f) &&
        (absf_local(command->right_duty) <= 0.005f) &&
        (absf_local(command->left_speed_mps) <= 0.005f) &&
        (absf_local(command->right_speed_mps) <= 0.005f)) {
        return 1u;
    }
    return 0u;
}

static uint8_t accel_norm_is_static(const imu_t *imu)
{
    float norm_sq;

    if (imu == NULL) {
        return 0u;
    }

    norm_sq = (imu->accel_x * imu->accel_x) +
              (imu->accel_y * imu->accel_y) +
              (imu->accel_z * imu->accel_z);
    return ((norm_sq >= SENSOR_TASK_ACCEL_NORM_MIN_SQ) &&
            (norm_sq <= SENSOR_TASK_ACCEL_NORM_MAX_SQ)) ? 1u : 0u;
}

static float sensor_task_stddev_from_sums(float sum, float sum_sq, uint32_t count)
{
    float mean;
    float variance;

    if (count == 0u) {
        return 0.0f;
    }
    mean = sum / (float)count;
    variance = (sum_sq / (float)count) - (mean * mean);
    if (variance < 0.0f) {
        variance = 0.0f;
    }

    return YawMathAcl_SqrtfNonNegative(variance);
}

static uint32_t sensor_task_get_imu_faults(const imu_t *imu,
                                           float gyro_z_delta,
                                           uint8_t dt_invalid)
{
    uint32_t flags = 0u;

    if (imu == NULL) {
        return APP_IMU_FAULT_NOT_READY | APP_IMU_FAULT_NOT_STABLE;
    }
    if (imu->ready == 0u) {
        flags |= APP_IMU_FAULT_NOT_READY;
    }
    if (imu->stable == 0u) {
        flags |= APP_IMU_FAULT_NOT_STABLE;
    }
    if (imu->bias_committed == 0u) {
        flags |= APP_IMU_FAULT_BIAS_PENDING;
    }
    if (!((imu->yaw_deg >= -181.0f) && (imu->yaw_deg <= 181.0f))) {
        flags |= APP_IMU_FAULT_YAW_INVALID;
    }
    if (imu->gyro_z != imu->gyro_z) {
        flags |= APP_IMU_FAULT_GYRO_INVALID;
    } else if (absf_local(imu->gyro_z) > SENSOR_TASK_GYRO_Z_ABS_MAX_DPS) {
        flags |= APP_IMU_FAULT_GYRO_SATURATED;
    }
    if (absf_local(gyro_z_delta) > SENSOR_TASK_GYRO_Z_SPIKE_DPS) {
        flags |= APP_IMU_FAULT_GYRO_SPIKE;
    }
    if (dt_invalid != 0u) {
        flags |= APP_IMU_FAULT_DT_INVALID;
    }
    return flags;
}

void sensor_task(void *arg)
{
    TickType_t next;
    TickType_t last_retry_tick = 0;
    uint32_t retry_count = 0u;
    uint32_t last_imu_us = 0u;
    float last_gyro_z = 0.0f;
    float gyro_z_filt = 0.0f;
    float still_gyro_sum = 0.0f;
    float still_gyro_sum_sq = 0.0f;
    uint32_t still_sample_count = 0u;
    uint32_t still_hold_ms = 0u;
    yaw_estimator_t yaw_estimator;
    yaw_quat_ekf_t yaw_quat_ekf;
    uint8_t have_last_gyro_z = 0u;
    uint8_t gyro_z_filter_ready = 0u;
    uint8_t yaw_estimator_ready = 0u;
    uint8_t yaw_quat_ekf_ready = 0u;
    uint8_t imu_initialized = 0u;
    imu_t *imu;
    line_sensor_t *line_sensor;
    encoder_t *left_encoder;
    encoder_t *right_encoder;

    (void)arg;

    chassis_system_init();
    imu = chassis_system_get_imu();
    line_sensor = chassis_system_get_line_sensor();
    left_encoder = chassis_system_get_left_encoder();
    right_encoder = chassis_system_get_right_encoder();

    next = xTaskGetTickCount();
    memset(&yaw_estimator, 0, sizeof(yaw_estimator));
    YawMathAcl_Init();
    memset(&yaw_quat_ekf, 0, sizeof(yaw_quat_ekf));

    for (;;) {
        chassis_feedback_t feedback;
        chassis_command_t command_snapshot;
        float gyro_z_delta = 0.0f;
        float gyro_z_scaled = 0.0f;
        float estimator_yaw_deg = 0.0f;
        float estimator_bias_z = 0.0f;
        float estimator_confidence = 0.0f;
        uint8_t yaw_stationary = 0u;
        uint32_t imu_dt_us_for_estimator = SENSOR_TASK_BMI088_DEFAULT_DT_US;
        uint8_t imu_dt_invalid = 0u;
        float gyro_z_for_yaw = 0.0f;

        memset(&feedback, 0, sizeof(feedback));
        memset(&command_snapshot, 0, sizeof(command_snapshot));
        app_state_get_command(&command_snapshot);

#if SENSOR_TASK_ENABLE_IMU
        if (imu_initialized == 0u) {
            TickType_t now = xTaskGetTickCount();

            if ((retry_count == 0u) ||
                ((now - last_retry_tick) >= pdMS_TO_TICKS(1000))) {
                if (Imu_Init(imu, &k_main_imu_cfg) == 0) {
                    imu_initialized = 1u;
                    last_imu_us = mspm0_now_us();
                    retry_count = 0u;
                    uart_printf("sensor: imu init ok backend=%s quat=%u mathacl=%u\r\n",
                                Imu_BackendName(imu->cfg.backend),
                                (unsigned)SENSOR_TASK_QUAT_EKF_ENABLE,
                                YawMathAcl_IsHardwarePathEnabled());
                } else {
                    ++retry_count;
                    uart_printf("sensor: imu init failed, retry=%u\r\n",
                                (unsigned)retry_count);
                }
                last_retry_tick = now;
            }
        } else {
            if (imu->cfg.backend == IMU_BACKEND_BMI088) {
                uint32_t now_us = mspm0_now_us();
                uint32_t dt_us = now_us - last_imu_us;

                if ((last_imu_us == 0u) ||
                    (dt_us == 0u) ||
                    (dt_us > SENSOR_TASK_BMI088_MAX_DT_US)) {
                    dt_us = SENSOR_TASK_BMI088_DEFAULT_DT_US;
                    imu_dt_invalid = 1u;
                }
                last_imu_us = now_us;
                imu_dt_us_for_estimator = dt_us;
                Imu_RefreshUs(imu, dt_us);
            } else {
                Imu_Refresh(imu, SENSOR_TASK_PERIOD_MS);
            }
            if ((imu->ready == 0u) &&
                !((imu->cfg.backend == IMU_BACKEND_BMI088) &&
                  (imu->cfg.estimate_gyro_bias != 0u) &&
                  (imu->bias_committed == 0u)) &&
                !(imu->cfg.backend == IMU_BACKEND_WIT_UART)) {
                imu_initialized = 0u;
            }
        }
#else
        (void)last_retry_tick;
        (void)retry_count;
        (void)imu_initialized;
        imu->ready = 0u;
        imu->stable = 0u;
        imu->yaw_deg = 0.0f;
        imu->gyro_z = 0.0f;
        imu->pitch_deg = 0.0f;
        imu->roll_deg = 0.0f;
        imu->accel_x = 0.0f;
        imu->accel_y = 0.0f;
        imu->accel_z = 0.0f;
        imu->gyro_x = 0.0f;
        imu->gyro_y = 0.0f;
        imu->uptime_ms = 0u;
        imu->stable_ms = 0u;
#endif

        if ((imu->ready != 0u) && (imu->bias_committed != 0u)) {
            gyro_z_for_yaw = imu->gyro_z;
#if SENSOR_TASK_QUAT_EKF_ENABLE
            if (imu->cfg.backend == IMU_BACKEND_BMI088) {
                float dt_s = (float)imu_dt_us_for_estimator / 1000000.0f;

                if (yaw_quat_ekf_ready == 0u) {
                    YawQuatEkf_Init(&yaw_quat_ekf);
                    yaw_quat_ekf_ready = 1u;
                }
                YawQuatEkf_Update(&yaw_quat_ekf,
                                  &k_yaw_quat_ekf_cfg,
                                  imu->gyro_x,
                                  imu->gyro_y,
                                  imu->gyro_z,
                                  imu->accel_x,
                                  imu->accel_y,
                                  imu->accel_z,
                                  dt_s);
#if SENSOR_TASK_QUAT_EKF_YAWRATE_ENABLE
                gyro_z_for_yaw =
                    YawQuatEkf_ProjectYawRateDps(&yaw_quat_ekf,
                                                 imu->gyro_x,
                                                 imu->gyro_y,
                                                 imu->gyro_z);
#endif
            }
#endif
            if (have_last_gyro_z != 0u) {
                gyro_z_delta = gyro_z_for_yaw - last_gyro_z;
            }
            last_gyro_z = gyro_z_for_yaw;
            have_last_gyro_z = 1u;

            if (gyro_z_filter_ready == 0u) {
                gyro_z_filt = gyro_z_for_yaw;
                gyro_z_filter_ready = 1u;
            } else {
                gyro_z_filt += SENSOR_TASK_GYRO_Z_FILTER_ALPHA *
                               (gyro_z_for_yaw - gyro_z_filt);
            }
        } else {
            gyro_z_delta = 0.0f;
            last_gyro_z = 0.0f;
            gyro_z_filt = 0.0f;
            have_last_gyro_z = 0u;
            gyro_z_filter_ready = 0u;
            still_gyro_sum = 0.0f;
            still_gyro_sum_sq = 0.0f;
            still_sample_count = 0u;
            still_hold_ms = 0u;
            yaw_estimator_ready = 0u;
            yaw_quat_ekf_ready = 0u;
            memset(&yaw_estimator, 0, sizeof(yaw_estimator));
            memset(&yaw_quat_ekf, 0, sizeof(yaw_quat_ekf));
        }

#if SENSOR_TASK_YAW_ESTIMATOR_ENABLE
        if ((imu->ready != 0u) &&
            (imu->bias_committed != 0u) &&
            (imu->cfg.backend == IMU_BACKEND_BMI088)) {
            float dt_s = (float)imu_dt_us_for_estimator / 1000000.0f;
            uint8_t still_candidate;

            gyro_z_scaled = gyro_z_for_yaw + imu->gyro_z_bias;
            if (yaw_estimator_ready == 0u) {
                YawEstimator_Init(&yaw_estimator, imu->yaw_deg, imu->gyro_z_bias);
                yaw_estimator_ready = 1u;
            }
            YawEstimator_Predict(&yaw_estimator,
                                 &k_yaw_estimator_cfg,
                                 gyro_z_scaled,
                                 dt_s);

            still_candidate =
                ((command_is_stationary(&command_snapshot) != 0u) &&
                 (absf_local(Encoder_GetSpeedMps(left_encoder)) <= SENSOR_TASK_STILL_SPEED_MAX_MPS) &&
                 (absf_local(Encoder_GetSpeedMps(right_encoder)) <= SENSOR_TASK_STILL_SPEED_MAX_MPS) &&
                 (absf_local(gyro_z_for_yaw) <= SENSOR_TASK_STILL_GYRO_MAX_DPS) &&
                 (accel_norm_is_static(imu) != 0u)) ? 1u : 0u;

            if (still_candidate != 0u) {
                float stddev;

                if (still_hold_ms < SENSOR_TASK_STILL_HOLD_MS) {
                    still_hold_ms += SENSOR_TASK_PERIOD_MS;
                }
                still_gyro_sum += gyro_z_for_yaw;
                still_gyro_sum_sq += gyro_z_for_yaw * gyro_z_for_yaw;
                ++still_sample_count;

                stddev = sensor_task_stddev_from_sums(still_gyro_sum,
                                                       still_gyro_sum_sq,
                                                       still_sample_count);
                if ((still_hold_ms >= SENSOR_TASK_STILL_HOLD_MS) &&
                    (stddev <= SENSOR_TASK_STILL_GYRO_STD_MAX_DPS)) {
                    yaw_stationary = 1u;
                    YawEstimator_UpdateStaticRate(&yaw_estimator,
                                                  &k_yaw_estimator_cfg,
                                                  gyro_z_scaled);
#if SENSOR_TASK_AUTO_BIAS_ENABLE
                    float bias_step = clampf_local(imu->gyro_z * SENSOR_TASK_AUTO_BIAS_ALPHA,
                                                   -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                                   SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);
                    float nominal_step = clampf_local(imu->gyro_z_nominal * SENSOR_TASK_AUTO_BIAS_ALPHA,
                                                      -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                                      SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);

                    Imu_ApplyGyroZBiasRefinementWithSource(imu,
                                                            bias_step,
                                                            nominal_step,
                                                            IMU_BIAS_SOURCE_AUTO);
                    yaw_estimator.bias_z_dps = imu->gyro_z_bias;
#endif
                }
            } else {
                still_gyro_sum = 0.0f;
                still_gyro_sum_sq = 0.0f;
                still_sample_count = 0u;
                still_hold_ms = 0u;
            }

            estimator_yaw_deg = yaw_estimator.yaw_deg;
            estimator_bias_z = yaw_estimator.bias_z_dps;
            estimator_confidence = yaw_estimator.confidence;
#if SENSOR_TASK_QUAT_EKF_ENABLE
            if (yaw_quat_ekf_ready != 0u) {
                estimator_confidence *= YawQuatEkf_GetConfidence(&yaw_quat_ekf);
            }
#endif
        } else
#endif
        {
            estimator_yaw_deg = imu->yaw_deg;
            estimator_bias_z = imu->gyro_z_bias;
            estimator_confidence = 0.0f;
            yaw_stationary = 0u;
        }

        LineSensor_Refresh(line_sensor);

        feedback.dt_s = (float)SENSOR_TASK_PERIOD_MS / 1000.0f;
        feedback.left_speed_mps = Encoder_GetSpeedMps(left_encoder);
        feedback.right_speed_mps = Encoder_GetSpeedMps(right_encoder);
        feedback.left_count = Encoder_GetCount(left_encoder);
        feedback.right_count = Encoder_GetCount(right_encoder);
        feedback.imu_backend = (uint8_t)imu->cfg.backend;
        feedback.imu_ready = imu->ready;
        feedback.imu_stable = imu->stable;
        feedback.imu_bias_committed = imu->bias_committed;
        feedback.imu_bias_source = (uint8_t)imu->bias_source;
        feedback.imu_fault_flags = sensor_task_get_imu_faults(imu,
                                                              gyro_z_delta,
                                                              imu_dt_invalid);
        feedback.yaw_deg = estimator_yaw_deg;
        feedback.yaw_est_deg = estimator_yaw_deg;
        feedback.yaw_confidence = estimator_confidence;
        feedback.yaw_raw_deg = imu->yaw_deg_raw;
        feedback.yaw_rel_deg = imu->yaw_rel_deg;
        feedback.gyro_z = gyro_z_for_yaw;
        feedback.gyro_z_filt = gyro_z_filt;
        feedback.gyro_z_delta = gyro_z_delta;
        feedback.yaw_bias_est_dps = estimator_bias_z;
        feedback.yaw_stationary = yaw_stationary;
        feedback.yaw_source =
            ((yaw_quat_ekf_ready != 0u) && (imu->cfg.backend == IMU_BACKEND_BMI088)) ? 1u : 0u;
        feedback.gyro_z_raw = imu->gyro_z_raw;
        feedback.gyro_z_bias = imu->gyro_z_bias;
        feedback.pitch_deg = imu->pitch_deg;
        feedback.roll_deg = imu->roll_deg;
        feedback.accel_x = imu->accel_x;
        feedback.accel_y = imu->accel_y;
        feedback.accel_z = imu->accel_z;
        feedback.gyro_x = imu->gyro_x;
        feedback.gyro_y = imu->gyro_y;
        feedback.imu_uptime_ms = imu->uptime_ms;
        feedback.imu_stable_ms = imu->stable_ms;
        feedback.line_bits = line_sensor->bits;
        feedback.line_detected = line_sensor->detected;
        feedback.line_position = line_sensor->position;
        app_state_set_feedback(&feedback);

        vTaskDelayUntil(&next, pdMS_TO_TICKS(SENSOR_TASK_PERIOD_MS));
    }
}
