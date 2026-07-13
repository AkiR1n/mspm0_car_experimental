#include "sensor_task.h"

#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "app_state.h"
#include "bmi088_drdy.h"
#include "chassis_system.h"
#include "clock.h"
#include "imu_drv.h"
#include "line_sensor.h"
#include "uart_printf.h"
#include "yaw_estimator.h"
#include "yaw_mathacl.h"
#include "yaw_quat_ekf.h"
#if BMI088_ATTITUDE_USE_XIO_FUSION
#include "xio_fusion_yaw.h"
#endif

#ifndef BMI088_ATTITUDE_USE_XIO_FUSION
#define BMI088_ATTITUDE_USE_XIO_FUSION 0
#endif

#define SENSOR_TASK_PERIOD_MS  10U
#define SENSOR_TASK_ENABLE_IMU 1U
#define SENSOR_TASK_GYRO_Z_ABS_MAX_DPS 450.0f
#define SENSOR_TASK_BMI088_DEFAULT_DT_US 2500U
#define SENSOR_TASK_BMI088_MAX_DT_US     50000U
#define SENSOR_TASK_BMI088_WAIT_TIMEOUT_MS 10U
#define SENSOR_TASK_BMI088_STALE_US      7500U
#define SENSOR_TASK_BMI088_TEMPERATURE_PERIOD_US 1000000U
#define SENSOR_TASK_PUBLISH_PERIOD_US    (SENSOR_TASK_PERIOD_MS * 1000U)
#define SENSOR_TASK_GYRO_Z_FILTER_TAU_US 23333.0f
#define SENSOR_TASK_GYRO_Z_SPIKE_DPS     150.0f
#define SENSOR_TASK_BMI088_GYRO_Z_SIGN   (-1.0f)
/* QGimbal pooled fit: 66.3149 LSB/dps effective Z-axis sensitivity. */
#define SENSOR_TASK_BMI088_GYRO_SCALE_Z  0.9882550f
#define SENSOR_TASK_BMI088_STARTUP_BIAS_STD_LIMIT_DPS 0.15f
#define SENSOR_TASK_BMI088_STARTUP_BIAS_ABS_LIMIT_DPS 2.0f
#if BMI088_ATTITUDE_USE_XIO_FUSION
#define SENSOR_TASK_YAW_ESTIMATOR_ENABLE 0U
#define SENSOR_TASK_QUAT_EKF_ENABLE      0U
#define SENSOR_TASK_QUAT_EKF_YAWRATE_ENABLE 0U
#else
#define SENSOR_TASK_YAW_ESTIMATOR_ENABLE 1U
#define SENSOR_TASK_QUAT_EKF_ENABLE      1U
#define SENSOR_TASK_QUAT_EKF_YAWRATE_ENABLE 1U
#endif
#define SENSOR_TASK_YAW_SOURCE_LEGACY_QUAT 1U
#define SENSOR_TASK_YAW_SOURCE_XIO_FUSION  2U
#if BMI088_ATTITUDE_USE_XIO_FUSION
#define SENSOR_TASK_ATTITUDE_NAME "xio_fusion"
#else
#define SENSOR_TASK_ATTITUDE_NAME "legacy_quat"
#endif
#define SENSOR_TASK_AUTO_BIAS_ENABLE     1U
#define SENSOR_TASK_STILL_SPEED_MAX_MPS  0.015f
#define SENSOR_TASK_STILL_GYRO_MAX_DPS   0.35f
#define SENSOR_TASK_STILL_GYRO_NORM_MAX_DPS 0.50f
#define SENSOR_TASK_STILL_GYRO_STD_MAX_DPS 0.12f
#define SENSOR_TASK_STILL_HOLD_US        1500000U
#define SENSOR_TASK_STILL_GYRO_RELEASE_DPS 1.50f
#define SENSOR_TASK_STILL_GYRO_NORM_RELEASE_DPS 2.00f
#define SENSOR_TASK_STILL_GYRO_REJECT_GRACE_US 25000U
#define SENSOR_TASK_AUTO_BIAS_TAU_US     20000000.0f
#define SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS 0.00005f
#define SENSOR_TASK_ACCEL_NORM_MIN_SQ    (8.30f * 8.30f)
#define SENSOR_TASK_ACCEL_NORM_MAX_SQ    (11.30f * 11.30f)
#define SENSOR_TASK_STILL_REJECT_COMMAND    (1u << 0)
#define SENSOR_TASK_STILL_REJECT_ENCODER    (1u << 1)
#define SENSOR_TASK_STILL_REJECT_GYRO_Z     (1u << 2)
#define SENSOR_TASK_STILL_REJECT_GYRO_NORM  (1u << 3)
#define SENSOR_TASK_STILL_REJECT_ACCEL_NORM (1u << 4)
#define SENSOR_TASK_STILL_REJECT_VARIANCE   (1u << 5)

typedef struct {
    uint32_t drdy_count;
    uint32_t lost_sample_count;
    uint32_t drdy_timeout_count;
    uint32_t acq_overrun_count;
    uint32_t last_sequence;
    uint32_t last_timestamp_us;
    uint32_t last_temperature_us;
    uint8_t window_sequence_gap;
    uint8_t window_drdy_timeout;
    uint8_t window_read_error;
    uint8_t window_acq_overrun;
    uint8_t window_dt_invalid;
} sensor_imu_acq_t;

#if !BMI088_ATTITUDE_USE_XIO_FUSION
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
#endif

static const imu_cfg_t k_main_imu_cfg = {
    .backend = IMU_BACKEND_BMI088,
    .auto_calibration = 0u,
    .warmup_ms = 1000u,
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
    .use_gyro_z_bias_fallback = 0u,
    .gyro_z_bias_fallback = 0.0f,
    .gyro_z_nominal_bias_fallback = 0.0f,
    .accel_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .accel_axis_sign = { 1, 1, 1 },
    .gyro_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .gyro_axis_sign = { 1, 1, 1 },
    .gyro_scale = { 1.0f, 1.0f, SENSOR_TASK_BMI088_GYRO_SCALE_Z },
    .gyro_z_sign = SENSOR_TASK_BMI088_GYRO_Z_SIGN,
    .gyro_sens_override = 0.0f,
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

static float sensor_task_gyro_filter_alpha(uint32_t dt_us)
{
    float dt = (float)dt_us;

    return dt / (SENSOR_TASK_GYRO_Z_FILTER_TAU_US + dt);
}

#if BMI088_ATTITUDE_USE_XIO_FUSION
static float sensor_task_wrap_yaw(float yaw_deg)
{
    while (yaw_deg > 180.0f) {
        yaw_deg -= 360.0f;
    }
    while (yaw_deg < -180.0f) {
        yaw_deg += 360.0f;
    }
    return yaw_deg;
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

static uint8_t sensor_task_update_stationary(
    const chassis_command_t *command,
    const encoder_t *left_encoder,
    const encoder_t *right_encoder,
    const imu_t *imu,
    float gyro_z_dps,
    uint32_t dt_us,
    uint8_t was_stationary,
    float *gyro_sum,
    float *gyro_sum_sq,
    uint32_t *sample_count,
    uint32_t *hold_us,
    uint32_t *motion_reject_us,
    uint8_t *reject_flags)
{
    float left_speed;
    float right_speed;
    float gyro_norm_sq;
    uint8_t current_reject_flags = 0u;
    uint8_t still_candidate;

    left_speed = Encoder_GetSpeedMps(left_encoder);
    right_speed = Encoder_GetSpeedMps(right_encoder);
    gyro_norm_sq = (imu->gyro_x * imu->gyro_x) +
                   (imu->gyro_y * imu->gyro_y) +
                   (imu->gyro_z * imu->gyro_z);
    if (command_is_stationary(command) == 0u) {
        current_reject_flags |= SENSOR_TASK_STILL_REJECT_COMMAND;
    }
    if ((absf_local(left_speed) > SENSOR_TASK_STILL_SPEED_MAX_MPS) ||
        (absf_local(right_speed) > SENSOR_TASK_STILL_SPEED_MAX_MPS)) {
        current_reject_flags |= SENSOR_TASK_STILL_REJECT_ENCODER;
    }
    if (absf_local(gyro_z_dps) > SENSOR_TASK_STILL_GYRO_MAX_DPS) {
        current_reject_flags |= SENSOR_TASK_STILL_REJECT_GYRO_Z;
    }
    if (gyro_norm_sq > (SENSOR_TASK_STILL_GYRO_NORM_MAX_DPS *
                        SENSOR_TASK_STILL_GYRO_NORM_MAX_DPS)) {
        current_reject_flags |= SENSOR_TASK_STILL_REJECT_GYRO_NORM;
    }
    if (accel_norm_is_static(imu) == 0u) {
        current_reject_flags |= SENSOR_TASK_STILL_REJECT_ACCEL_NORM;
    }
    still_candidate = (current_reject_flags == 0u) ? 1u : 0u;

    if (still_candidate == 0u) {
        uint8_t gyro_only =
            ((current_reject_flags &
              (uint8_t)~(SENSOR_TASK_STILL_REJECT_GYRO_Z |
                         SENSOR_TASK_STILL_REJECT_GYRO_NORM)) == 0u) ? 1u : 0u;
        uint8_t hard_gyro_motion =
            ((absf_local(gyro_z_dps) > SENSOR_TASK_STILL_GYRO_RELEASE_DPS) ||
             (gyro_norm_sq >
              (SENSOR_TASK_STILL_GYRO_NORM_RELEASE_DPS *
               SENSOR_TASK_STILL_GYRO_NORM_RELEASE_DPS))) ? 1u : 0u;

        if ((was_stationary != 0u) && (gyro_only != 0u) &&
            (hard_gyro_motion == 0u)) {
            uint32_t remaining = SENSOR_TASK_STILL_GYRO_REJECT_GRACE_US -
                                 *motion_reject_us;

            *motion_reject_us += (dt_us < remaining) ? dt_us : remaining;
            *reject_flags = current_reject_flags;
            if (*motion_reject_us < SENSOR_TASK_STILL_GYRO_REJECT_GRACE_US) {
                return 1u;
            }
        }
        *gyro_sum = 0.0f;
        *gyro_sum_sq = 0.0f;
        *sample_count = 0u;
        *hold_us = 0u;
        *motion_reject_us = 0u;
        *reject_flags = current_reject_flags;
        return 0u;
    }

    *motion_reject_us = 0u;

    if (*hold_us < SENSOR_TASK_STILL_HOLD_US) {
        uint32_t remaining = SENSOR_TASK_STILL_HOLD_US - *hold_us;
        *hold_us += (dt_us < remaining) ? dt_us : remaining;
    }
    *gyro_sum += gyro_z_dps;
    *gyro_sum_sq += gyro_z_dps * gyro_z_dps;
    ++(*sample_count);

    if ((*hold_us >= SENSOR_TASK_STILL_HOLD_US) &&
        (sensor_task_stddev_from_sums(*gyro_sum,
                                      *gyro_sum_sq,
                                      *sample_count) <=
         SENSOR_TASK_STILL_GYRO_STD_MAX_DPS)) {
        *reject_flags = 0u;
        return 1u;
    }
    if (*hold_us >= SENSOR_TASK_STILL_HOLD_US) {
        *reject_flags |= SENSOR_TASK_STILL_REJECT_VARIANCE;
    }
    return 0u;
}

static uint32_t sensor_task_get_imu_faults(const imu_t *imu,
                                           float active_yaw_deg,
                                           float gyro_z_delta,
                                           uint8_t attitude_ready,
                                           uint8_t attitude_recovery,
                                           uint8_t sample_stale,
                                           const sensor_imu_acq_t *acq)
{
    uint32_t flags = 0u;

    if (imu == NULL) {
        return APP_IMU_FAULT_NOT_READY | APP_IMU_FAULT_NOT_STABLE;
    }
    if (attitude_ready == 0u) {
        flags |= APP_IMU_FAULT_NOT_READY;
    }
    if (imu->stable == 0u) {
        flags |= APP_IMU_FAULT_NOT_STABLE;
    }
    if (imu->bias_committed == 0u) {
        flags |= APP_IMU_FAULT_BIAS_PENDING;
    }
    if (!((active_yaw_deg >= -181.0f) && (active_yaw_deg <= 181.0f))) {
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
    if (sample_stale != 0u) {
        flags |= APP_IMU_FAULT_SAMPLE_STALE;
    }
    if (attitude_recovery != 0u) {
        flags |= APP_IMU_FAULT_ATTITUDE_RECOVERY;
    }
    if (acq != NULL) {
        if (acq->window_dt_invalid != 0u) {
            flags |= APP_IMU_FAULT_DT_INVALID;
        }
        if (acq->window_sequence_gap != 0u) {
            flags |= APP_IMU_FAULT_SEQUENCE_GAP;
        }
        if (acq->window_drdy_timeout != 0u) {
            flags |= APP_IMU_FAULT_DRDY_TIMEOUT;
        }
        if (acq->window_read_error != 0u) {
            flags |= APP_IMU_FAULT_READ_ERROR;
        }
        if (acq->window_acq_overrun != 0u) {
            flags |= APP_IMU_FAULT_ACQ_OVERRUN;
        }
    }
    return flags;
}

static void sensor_task_clear_window_faults(sensor_imu_acq_t *acq)
{
    acq->window_sequence_gap = 0u;
    acq->window_drdy_timeout = 0u;
    acq->window_read_error = 0u;
    acq->window_acq_overrun = 0u;
    acq->window_dt_invalid = 0u;
}

void sensor_task(void *arg)
{
    TickType_t last_retry_tick = 0u;
    uint32_t retry_count = 0u;
    uint32_t last_publish_us = 0u;
    uint32_t still_hold_us = 0u;
    float last_gyro_z = 0.0f;
    float gyro_z_for_yaw = 0.0f;
    float gyro_z_delta = 0.0f;
    float gyro_z_filt = 0.0f;
    float still_gyro_sum = 0.0f;
    float still_gyro_sum_sq = 0.0f;
    uint32_t still_sample_count = 0u;
    uint32_t still_motion_reject_us = 0u;
    float estimator_yaw_deg = 0.0f;
    float estimator_yaw_unwrapped_deg = 0.0f;
    float fusion_raw_yaw_unwrapped_deg = 0.0f;
    float heading_offset_deg = 0.0f;
#if BMI088_ATTITUDE_USE_XIO_FUSION
    float heading_hold_deg = 0.0f;
#endif
    float estimator_bias_z = 0.0f;
    float estimator_confidence = 0.0f;
#if !BMI088_ATTITUDE_USE_XIO_FUSION
    yaw_estimator_t yaw_estimator;
    yaw_quat_ekf_t yaw_quat_ekf;
#endif
    sensor_imu_acq_t acq;
    uint8_t have_last_gyro_z = 0u;
    uint8_t gyro_z_filter_ready = 0u;
#if !BMI088_ATTITUDE_USE_XIO_FUSION
    uint8_t yaw_estimator_ready = 0u;
    uint8_t yaw_quat_ekf_ready = 0u;
#endif
    uint8_t yaw_stationary = 0u;
    uint8_t yaw_stationary_reject_flags = 0u;
    uint8_t imu_initialized = 0u;
    uint8_t attitude_ready = 0u;
    uint8_t attitude_recovery = 0u;
#if BMI088_ATTITUDE_USE_XIO_FUSION
    uint8_t heading_hold_active = 0u;
    xio_fusion_yaw_t xio_fusion;
    uint8_t xio_fusion_active = 0u;
#endif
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

#if !BMI088_ATTITUDE_USE_XIO_FUSION
    memset(&yaw_estimator, 0, sizeof(yaw_estimator));
    memset(&yaw_quat_ekf, 0, sizeof(yaw_quat_ekf));
#endif
    memset(&acq, 0, sizeof(acq));
#if BMI088_ATTITUDE_USE_XIO_FUSION
    XioFusionYaw_Init(&xio_fusion);
#endif
    YawMathAcl_Init();
    Bmi088Drdy_BindCurrentTask();
    last_publish_us = mspm0_now_us();

    for (;;) {
        chassis_feedback_t feedback;
        chassis_command_t command_snapshot;
        bmi088_drdy_event_t event;
        uint32_t imu_dt_us = SENSOR_TASK_BMI088_DEFAULT_DT_US;
        uint32_t now_us;
        uint32_t sample_age_us = UINT32_MAX;
        uint8_t fresh_sample = 0u;
        uint8_t force_publish = 0u;
        uint8_t sample_stale = 0u;
        uint8_t published_attitude_ready;

        memset(&command_snapshot, 0, sizeof(command_snapshot));
        memset(&event, 0, sizeof(event));
        app_state_get_command(&command_snapshot);

#if SENSOR_TASK_ENABLE_IMU
        if (imu_initialized == 0u) {
            TickType_t now_tick = xTaskGetTickCount();

            if ((retry_count == 0u) ||
                ((now_tick - last_retry_tick) >= pdMS_TO_TICKS(1000u))) {
                Bmi088Drdy_BindCurrentTask();
                acq.last_sequence = 0u;
                acq.last_timestamp_us = 0u;
                if (Imu_Init(imu, &k_main_imu_cfg) == 0) {
                    /* Discard DRDY notifications produced during blocking init. */
                    Bmi088Drdy_BindCurrentTask();
                    acq.last_sequence = 0u;
                    acq.last_timestamp_us = 0u;
                    imu_initialized = 1u;
                    retry_count = 0u;
                    uart_printf("sensor: imu init ok backend=%s attitude=%s mathacl=%u drdy=1\r\n",
                                Imu_BackendName(imu->cfg.backend),
                                SENSOR_TASK_ATTITUDE_NAME,
                                YawMathAcl_IsHardwarePathEnabled());
                } else {
                    ++retry_count;
                    force_publish = 1u;
                    uart_printf("sensor: imu init failed, retry=%u\r\n",
                                (unsigned)retry_count);
                }
                last_retry_tick = now_tick;
            }
            if (imu_initialized == 0u) {
                vTaskDelay(pdMS_TO_TICKS(SENSOR_TASK_PERIOD_MS));
            }
        } else if (imu->cfg.backend == IMU_BACKEND_BMI088) {
            uint32_t notification_count =
                Bmi088Drdy_Wait(&event,
                                pdMS_TO_TICKS(SENSOR_TASK_BMI088_WAIT_TIMEOUT_MS));

            if (notification_count == 0u) {
                ++acq.drdy_timeout_count;
                acq.window_drdy_timeout = 1u;
                force_publish = 1u;
            } else {
                uint32_t sequence_delta;
                uint8_t first_event = (acq.last_sequence == 0u) ? 1u : 0u;

                fresh_sample = 1u;
                if (first_event != 0u) {
                    sequence_delta = 1u;
                } else {
                    sequence_delta = event.sequence - acq.last_sequence;
                }
                if (sequence_delta == 0u) {
                    acq.window_sequence_gap = 1u;
                    acq.window_dt_invalid = 1u;
                } else {
                    acq.drdy_count += sequence_delta;
                    if (sequence_delta > 1u) {
                        acq.lost_sample_count += sequence_delta - 1u;
                        acq.window_sequence_gap = 1u;
                    }
                }
                if ((first_event == 0u) && (notification_count > 1u)) {
                    acq.acq_overrun_count += notification_count - 1u;
                    acq.window_acq_overrun = 1u;
                }

                if (acq.last_timestamp_us != 0u) {
                    imu_dt_us = event.timestamp_us - acq.last_timestamp_us;
                    if ((imu_dt_us == 0u) ||
                        (imu_dt_us > SENSOR_TASK_BMI088_MAX_DT_US)) {
                        imu_dt_us = SENSOR_TASK_BMI088_DEFAULT_DT_US;
                        acq.window_dt_invalid = 1u;
                    }
                }
                acq.last_sequence = event.sequence;
                acq.last_timestamp_us = event.timestamp_us;

                if (Imu_RefreshUsAt(imu,
                                    imu_dt_us,
                                    event.timestamp_us,
                                    event.sequence) != 0) {
                    acq.window_read_error = 1u;
                    force_publish = 1u;
                } else if ((acq.last_temperature_us == 0u) ||
                           ((event.timestamp_us - acq.last_temperature_us) >=
                            SENSOR_TASK_BMI088_TEMPERATURE_PERIOD_US)) {
                    acq.last_temperature_us = event.timestamp_us;
                    (void)Imu_UpdateTemperature(imu);
                }
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(SENSOR_TASK_PERIOD_MS));
            Imu_Refresh(imu, SENSOR_TASK_PERIOD_MS);
            fresh_sample = 1u;
            imu_dt_us = SENSOR_TASK_PUBLISH_PERIOD_US;
        }

        if ((imu->ready == 0u) &&
            !((imu->cfg.backend == IMU_BACKEND_BMI088) &&
              (imu->cfg.estimate_gyro_bias != 0u) &&
              (imu->bias_committed == 0u)) &&
            !(imu->cfg.backend == IMU_BACKEND_WIT_UART)) {
            imu_initialized = 0u;
        }
#else
        imu->ready = 0u;
        imu->stable = 0u;
        imu->bias_committed = 0u;
        vTaskDelay(pdMS_TO_TICKS(SENSOR_TASK_PERIOD_MS));
#endif

        if ((fresh_sample != 0u) &&
            ((imu->cfg.backend != IMU_BACKEND_BMI088) ||
             (imu->sample_valid != 0u)) &&
            (imu->ready != 0u) &&
            (imu->bias_committed != 0u)) {
            float filter_alpha;

            gyro_z_for_yaw = imu->gyro_z;
#if SENSOR_TASK_QUAT_EKF_ENABLE
            if (imu->cfg.backend == IMU_BACKEND_BMI088) {
                float dt_s = (float)imu_dt_us / 1000000.0f;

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

            filter_alpha = sensor_task_gyro_filter_alpha(imu_dt_us);
            if (gyro_z_filter_ready == 0u) {
                gyro_z_filt = gyro_z_for_yaw;
                gyro_z_filter_ready = 1u;
            } else {
                gyro_z_filt += filter_alpha * (gyro_z_for_yaw - gyro_z_filt);
            }

#if BMI088_ATTITUDE_USE_XIO_FUSION
            if (imu->cfg.backend == IMU_BACKEND_BMI088) {
                float dt_s = (float)imu_dt_us / 1000000.0f;

                XioFusionYaw_Update(&xio_fusion,
                                    imu->gyro_x,
                                    imu->gyro_y,
                                    imu->gyro_z,
                                    imu->accel_x,
                                    imu->accel_y,
                                    imu->accel_z,
                                    dt_s);
                xio_fusion_active = 1u;
                attitude_ready = xio_fusion.ready;
                attitude_recovery = xio_fusion.angular_rate_recovery;
                estimator_bias_z = imu->gyro_z_bias;
                yaw_stationary =
                    sensor_task_update_stationary(&command_snapshot,
                                                  left_encoder,
                                                  right_encoder,
                                                  imu,
                                                  gyro_z_for_yaw,
                                                  imu_dt_us,
                                                  yaw_stationary,
                                                  &still_gyro_sum,
                                                  &still_gyro_sum_sq,
                                                  &still_sample_count,
                                                  &still_hold_us,
                                                  &still_motion_reject_us,
                                                  &yaw_stationary_reject_flags);
#if SENSOR_TASK_AUTO_BIAS_ENABLE
                if ((yaw_stationary != 0u) &&
                    (yaw_stationary_reject_flags == 0u)) {
                    float alpha = (float)imu_dt_us /
                        (SENSOR_TASK_AUTO_BIAS_TAU_US + (float)imu_dt_us);
                    float bias_step =
                        clampf_local(imu->gyro_z * alpha,
                                     -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                     SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);
                    float nominal_step =
                        clampf_local(imu->gyro_z_nominal * alpha,
                                     -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                     SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);

                    Imu_ApplyGyroZBiasRefinementWithSource(
                        imu,
                        bias_step,
                        nominal_step,
                        IMU_BIAS_SOURCE_AUTO);
                    estimator_bias_z = imu->gyro_z_bias;
                }
#endif
            } else
#endif
#if SENSOR_TASK_YAW_ESTIMATOR_ENABLE
            if (imu->cfg.backend == IMU_BACKEND_BMI088) {
                float gyro_z_scaled = gyro_z_for_yaw + imu->gyro_z_bias;
                float dt_s = (float)imu_dt_us / 1000000.0f;

                if (yaw_estimator_ready == 0u) {
                    YawEstimator_Init(&yaw_estimator, imu->yaw_deg, imu->gyro_z_bias);
                    yaw_estimator_ready = 1u;
                }
                YawEstimator_Predict(&yaw_estimator,
                                     &k_yaw_estimator_cfg,
                                     gyro_z_scaled,
                                     dt_s);

                yaw_stationary =
                    sensor_task_update_stationary(&command_snapshot,
                                                  left_encoder,
                                                  right_encoder,
                                                  imu,
                                                  gyro_z_for_yaw,
                                                  imu_dt_us,
                                                  yaw_stationary,
                                                  &still_gyro_sum,
                                                  &still_gyro_sum_sq,
                                                  &still_sample_count,
                                                  &still_hold_us,
                                                  &still_motion_reject_us,
                                                  &yaw_stationary_reject_flags);
                if ((yaw_stationary != 0u) &&
                    (yaw_stationary_reject_flags == 0u)) {
                    YawEstimator_UpdateStaticRate(&yaw_estimator,
                                                  &k_yaw_estimator_cfg,
                                                  gyro_z_scaled,
                                                  dt_s);
#if SENSOR_TASK_AUTO_BIAS_ENABLE
                    {
                        float alpha = (float)imu_dt_us /
                            (SENSOR_TASK_AUTO_BIAS_TAU_US + (float)imu_dt_us);
                        float bias_step =
                            clampf_local(imu->gyro_z * alpha,
                                         -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                         SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);
                        float nominal_step =
                            clampf_local(imu->gyro_z_nominal * alpha,
                                         -SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS,
                                         SENSOR_TASK_AUTO_BIAS_STEP_MAX_DPS);

                        Imu_ApplyGyroZBiasRefinementWithSource(imu,
                                                              bias_step,
                                                              nominal_step,
                                                              IMU_BIAS_SOURCE_AUTO);
                        yaw_estimator.bias_z_dps = imu->gyro_z_bias;
                    }
#endif
                }

                estimator_yaw_deg = yaw_estimator.yaw_deg;
                estimator_yaw_unwrapped_deg = estimator_yaw_deg;
                estimator_bias_z = yaw_estimator.bias_z_dps;
                estimator_confidence = yaw_estimator.confidence;
                attitude_ready = imu->ready;
                attitude_recovery = 0u;
#if SENSOR_TASK_QUAT_EKF_ENABLE
                if (yaw_quat_ekf_ready != 0u) {
                    estimator_confidence *= YawQuatEkf_GetConfidence(&yaw_quat_ekf);
                }
#endif
            } else
#endif
            {
                estimator_yaw_deg = imu->yaw_deg;
                estimator_yaw_unwrapped_deg = estimator_yaw_deg;
                estimator_bias_z = imu->gyro_z_bias;
                estimator_confidence = 0.0f;
                yaw_stationary = 0u;
                yaw_stationary_reject_flags = 0u;
                attitude_ready = imu->ready;
                attitude_recovery = 0u;
            }
        } else if ((imu->ready == 0u) || (imu->bias_committed == 0u)) {
            gyro_z_for_yaw = 0.0f;
            gyro_z_delta = 0.0f;
            last_gyro_z = 0.0f;
            gyro_z_filt = 0.0f;
            have_last_gyro_z = 0u;
            gyro_z_filter_ready = 0u;
            still_gyro_sum = 0.0f;
            still_gyro_sum_sq = 0.0f;
            still_sample_count = 0u;
            still_hold_us = 0u;
            still_motion_reject_us = 0u;
#if !BMI088_ATTITUDE_USE_XIO_FUSION
            yaw_estimator_ready = 0u;
            yaw_quat_ekf_ready = 0u;
#endif
            yaw_stationary = 0u;
            yaw_stationary_reject_flags = 0u;
            estimator_yaw_deg = imu->yaw_deg;
            estimator_bias_z = imu->gyro_z_bias;
            estimator_confidence = 0.0f;
            estimator_yaw_unwrapped_deg = estimator_yaw_deg;
            attitude_ready = 0u;
            attitude_recovery = 0u;
#if !BMI088_ATTITUDE_USE_XIO_FUSION
            memset(&yaw_estimator, 0, sizeof(yaw_estimator));
            memset(&yaw_quat_ekf, 0, sizeof(yaw_quat_ekf));
#endif
#if BMI088_ATTITUDE_USE_XIO_FUSION
            if (xio_fusion_active != 0u) {
                XioFusionYaw_Reset(&xio_fusion);
                xio_fusion_active = 0u;
            }
            fusion_raw_yaw_unwrapped_deg = 0.0f;
            heading_offset_deg = 0.0f;
            heading_hold_deg = 0.0f;
            heading_hold_active = 0u;
#endif
        }

        now_us = mspm0_now_us();
        if ((force_publish == 0u) &&
            ((now_us - last_publish_us) < SENSOR_TASK_PUBLISH_PERIOD_US)) {
            continue;
        }
        last_publish_us = now_us;

        if ((imu->cfg.backend == IMU_BACKEND_BMI088) &&
            (imu->sample_valid != 0u) &&
            (imu->sample_timestamp_us != 0u)) {
            sample_age_us = now_us - imu->sample_timestamp_us;
        }
        if ((imu->cfg.backend == IMU_BACKEND_BMI088) &&
            ((imu->sample_valid == 0u) ||
             (sample_age_us > SENSOR_TASK_BMI088_STALE_US))) {
            sample_stale = 1u;
        }

#if BMI088_ATTITUDE_USE_XIO_FUSION
        if ((imu->cfg.backend == IMU_BACKEND_BMI088) &&
            (xio_fusion_active != 0u)) {
            XioFusionYaw_Publish(&xio_fusion);
            fusion_raw_yaw_unwrapped_deg = xio_fusion.yaw_unwrapped_deg;
            if (yaw_stationary != 0u) {
                if (heading_hold_active == 0u) {
                    heading_hold_deg =
                        fusion_raw_yaw_unwrapped_deg + heading_offset_deg;
                    heading_hold_active = 1u;
                }
                heading_offset_deg =
                    heading_hold_deg - fusion_raw_yaw_unwrapped_deg;
            } else {
                heading_hold_active = 0u;
            }
            estimator_yaw_unwrapped_deg =
                fusion_raw_yaw_unwrapped_deg + heading_offset_deg;
            estimator_yaw_deg = sensor_task_wrap_yaw(estimator_yaw_unwrapped_deg);
            estimator_confidence = xio_fusion.confidence;
            estimator_bias_z = imu->gyro_z_bias;
            attitude_ready = xio_fusion.ready;
            attitude_recovery = xio_fusion.angular_rate_recovery;
            imu->roll_deg = xio_fusion.roll_deg;
            imu->pitch_deg = xio_fusion.pitch_deg;
        }
#endif

        published_attitude_ready = attitude_ready;
        if ((imu->cfg.backend == IMU_BACKEND_BMI088) &&
            ((sample_stale != 0u) ||
             (acq.window_dt_invalid != 0u) ||
             (acq.window_sequence_gap != 0u) ||
             (acq.window_drdy_timeout != 0u) ||
             (acq.window_read_error != 0u) ||
             (acq.window_acq_overrun != 0u))) {
            published_attitude_ready = 0u;
        }

        if (app_state_get_imu_calibration_active() == 0u) {
            LineSensor_Refresh(line_sensor);
        }
        memset(&feedback, 0, sizeof(feedback));
        feedback.dt_s = (float)SENSOR_TASK_PERIOD_MS / 1000.0f;
        feedback.left_speed_mps = Encoder_GetSpeedMps(left_encoder);
        feedback.right_speed_mps = Encoder_GetSpeedMps(right_encoder);
        feedback.left_count = Encoder_GetCount(left_encoder);
        feedback.right_count = Encoder_GetCount(right_encoder);
        feedback.imu_backend = (uint8_t)imu->cfg.backend;
        feedback.imu_ready = published_attitude_ready;
        feedback.imu_stable = imu->stable;
        feedback.imu_bias_committed = imu->bias_committed;
        feedback.imu_bias_source = (uint8_t)imu->bias_source;
        feedback.imu_sample_valid = imu->sample_valid;
        feedback.imu_temperature_valid = imu->temperature_valid;
        feedback.imu_sample_timestamp_us = imu->sample_timestamp_us;
        feedback.imu_sample_sequence = imu->sample_sequence;
        feedback.imu_sample_dt_us = imu->sample_dt_us;
        feedback.imu_sample_age_us = sample_age_us;
        feedback.imu_drdy_count = acq.drdy_count;
        feedback.imu_lost_sample_count = acq.lost_sample_count;
        feedback.imu_drdy_timeout_count = acq.drdy_timeout_count;
        feedback.imu_read_error_count = imu->sample_read_error_count;
        feedback.imu_acq_overrun_count = acq.acq_overrun_count;
        feedback.imu_temperature_c = imu->temperature_c;
        feedback.imu_fault_flags = sensor_task_get_imu_faults(imu,
                                                              estimator_yaw_deg,
                                                              gyro_z_delta,
                                                              published_attitude_ready,
                                                              attitude_recovery,
                                                              sample_stale,
                                                              &acq);
        feedback.yaw_deg = estimator_yaw_deg;
        feedback.yaw_est_deg = estimator_yaw_deg;
        feedback.yaw_confidence = estimator_confidence;
        feedback.yaw_raw_deg = imu->yaw_deg_raw;
        feedback.yaw_rel_deg = imu->yaw_rel_deg;
        feedback.yaw_unwrapped_deg = estimator_yaw_unwrapped_deg;
        feedback.yaw_fusion_raw_unwrapped_deg = fusion_raw_yaw_unwrapped_deg;
        feedback.yaw_heading_offset_deg = heading_offset_deg;
        feedback.yaw_nominal_unwrapped_deg = imu->yaw_nominal_unwrapped_deg;
        feedback.gyro_z = gyro_z_for_yaw;
        feedback.gyro_z_nominal = imu->gyro_z_nominal;
        feedback.gyro_z_filt = gyro_z_filt;
        feedback.gyro_z_delta = gyro_z_delta;
        feedback.yaw_bias_est_dps = estimator_bias_z;
        feedback.yaw_stationary = yaw_stationary;
        feedback.yaw_stationary_reject_flags = yaw_stationary_reject_flags;
#if BMI088_ATTITUDE_USE_XIO_FUSION
        feedback.yaw_source =
            ((xio_fusion_active != 0u) &&
             (imu->cfg.backend == IMU_BACKEND_BMI088)) ?
                SENSOR_TASK_YAW_SOURCE_XIO_FUSION : 0u;
        feedback.fusion_startup = xio_fusion.startup;
        feedback.fusion_angular_rate_recovery =
            xio_fusion.angular_rate_recovery;
        feedback.fusion_acceleration_recovery =
            xio_fusion.acceleration_recovery;
        feedback.fusion_accelerometer_ignored =
            xio_fusion.accelerometer_ignored;
        feedback.fusion_acceleration_error_deg =
            xio_fusion.acceleration_error_deg;
#else
        feedback.yaw_source =
            ((yaw_quat_ekf_ready != 0u) &&
             (imu->cfg.backend == IMU_BACKEND_BMI088)) ?
                SENSOR_TASK_YAW_SOURCE_LEGACY_QUAT : 0u;
#endif
        feedback.gyro_z_raw = imu->gyro_z_raw;
        feedback.gyro_z_bias = imu->gyro_z_bias;
        feedback.gyro_z_nominal_bias = imu->gyro_z_nominal_bias;
        feedback.gyro_scale_z = imu->gyro_scale[2];
        feedback.gyro_bias_retry_count = imu->gyro_bias_retry_count;
        feedback.gyro_bias_stddev_x = imu->gyro_bias_stddev[0];
        feedback.gyro_bias_stddev_y = imu->gyro_bias_stddev[1];
        feedback.gyro_bias_stddev_z = imu->gyro_bias_stddev[2];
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
        sensor_task_clear_window_faults(&acq);
    }
}
