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

#define SENSOR_TASK_PERIOD_MS  10U
#define SENSOR_TASK_ENABLE_IMU 1U
#define SENSOR_TASK_GYRO_Z_ABS_MAX_DPS 450.0f
#define SENSOR_TASK_BMI088_DEFAULT_DT_US (SENSOR_TASK_PERIOD_MS * 1000U)
#define SENSOR_TASK_BMI088_MAX_DT_US     50000U
#define SENSOR_TASK_GYRO_Z_FILTER_ALPHA  0.30f
#define SENSOR_TASK_GYRO_Z_SPIKE_DPS     150.0f
#define SENSOR_TASK_BMI088_GYRO_Z_SIGN   (-1.0f)
#define SENSOR_TASK_BMI088_GYRO_SENS_OVERRIDE 0.0f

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
    uint8_t have_last_gyro_z = 0u;
    uint8_t gyro_z_filter_ready = 0u;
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

    for (;;) {
        chassis_feedback_t feedback;
        float gyro_z_delta = 0.0f;
        uint8_t imu_dt_invalid = 0u;

        memset(&feedback, 0, sizeof(feedback));

#if SENSOR_TASK_ENABLE_IMU
        if (imu_initialized == 0u) {
            TickType_t now = xTaskGetTickCount();

            if ((retry_count == 0u) ||
                ((now - last_retry_tick) >= pdMS_TO_TICKS(1000))) {
                if (Imu_Init(imu, &k_main_imu_cfg) == 0) {
                    imu_initialized = 1u;
                    last_imu_us = mspm0_now_us();
                    retry_count = 0u;
                    uart_printf("sensor: imu init ok backend=%s\r\n",
                                Imu_BackendName(imu->cfg.backend));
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
            if (have_last_gyro_z != 0u) {
                gyro_z_delta = imu->gyro_z - last_gyro_z;
            }
            last_gyro_z = imu->gyro_z;
            have_last_gyro_z = 1u;

            if (gyro_z_filter_ready == 0u) {
                gyro_z_filt = imu->gyro_z;
                gyro_z_filter_ready = 1u;
            } else {
                gyro_z_filt += SENSOR_TASK_GYRO_Z_FILTER_ALPHA *
                               (imu->gyro_z - gyro_z_filt);
            }
        } else {
            gyro_z_delta = 0.0f;
            last_gyro_z = 0.0f;
            gyro_z_filt = 0.0f;
            have_last_gyro_z = 0u;
            gyro_z_filter_ready = 0u;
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
        feedback.imu_fault_flags = sensor_task_get_imu_faults(imu,
                                                              gyro_z_delta,
                                                              imu_dt_invalid);
        feedback.yaw_deg = imu->yaw_deg;
        feedback.yaw_raw_deg = imu->yaw_deg_raw;
        feedback.yaw_rel_deg = imu->yaw_rel_deg;
        feedback.gyro_z = imu->gyro_z;
        feedback.gyro_z_filt = gyro_z_filt;
        feedback.gyro_z_delta = gyro_z_delta;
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
