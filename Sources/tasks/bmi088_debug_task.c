#include "bmi088_debug_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "bmi088_drv.h"
#include "bt_uart.h"
#include "clock.h"
#include "imu_drv.h"
#include "uart_printf.h"

#define BMI088_DEBUG_REFRESH_PERIOD_MS 10U
#define BMI088_DEBUG_REPORT_PERIOD_MS  50U
#define BMI088_DEBUG_RETRY_PERIOD_MS   1000U
#define BMI088_DEBUG_FLOAT_SCALE       1000
/* Set to a measured lsb/dps value to correct dynamic yaw scale; 0 keeps BMI088 nominal 65.536. */
#define BMI088_DEBUG_GYRO_SENS_OVERRIDE 65.3f

typedef struct {
    const char *sign;
    int32_t whole;
    int32_t frac;
} bmi088_debug_fixed_t;

static int32_t scaled_float(float value, int32_t scale)
{
    float scaled = value * (float)scale;

    return (int32_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

static int32_t abs_i32(int32_t value)
{
    return (value < 0) ? -value : value;
}

static bmi088_debug_fixed_t fixed3_from_scaled(int32_t scaled)
{
    bmi088_debug_fixed_t fixed;
    int32_t abs_scaled = abs_i32(scaled);

    fixed.sign = (scaled < 0) ? "-" : "";
    fixed.whole = abs_scaled / BMI088_DEBUG_FLOAT_SCALE;
    fixed.frac = abs_scaled % BMI088_DEBUG_FLOAT_SCALE;

    return fixed;
}

static void bmi088_debug_send_imu_monitor(const imu_t *imu,
                                          uint32_t dt_ms,
                                          uint32_t dt_us,
                                          bmi088_debug_fixed_t yaw_fixed,
                                          bmi088_debug_fixed_t yaw_nominal_fixed,
                                          bmi088_debug_fixed_t gyro_x_fixed,
                                          bmi088_debug_fixed_t gyro_y_fixed,
                                          bmi088_debug_fixed_t gyro_z_fixed,
                                          bmi088_debug_fixed_t gyro_z_nominal_fixed,
                                          bmi088_debug_fixed_t accel_x_fixed,
                                          bmi088_debug_fixed_t accel_y_fixed,
                                          bmi088_debug_fixed_t accel_z_fixed,
                                          bmi088_debug_fixed_t bias_z_fixed)
{
    char line[256];
    int len;

    len = snprintf(line,
                   sizeof(line),
                   "imu: yaw=%s%ld.%03ld yawn=%s%ld.%03ld "
                   "gz=%s%ld.%03ld gzn=%s%ld.%03ld gx=%s%ld.%03ld gy=%s%ld.%03ld "
                   "ax=%s%ld.%03ld ay=%s%ld.%03ld az=%s%ld.%03ld "
                   "pitch=0.000 roll=0.000 rdy=%u stb=%u biasok=%u "
                   "sign=%s%ld.%03ld sens=%lu up=%lu sms=%lu dus=%lu bz=%s%ld.%03ld\r\n",
                   yaw_fixed.sign,
                   (long)yaw_fixed.whole,
                   (long)yaw_fixed.frac,
                   yaw_nominal_fixed.sign,
                   (long)yaw_nominal_fixed.whole,
                   (long)yaw_nominal_fixed.frac,
                   gyro_z_fixed.sign,
                   (long)gyro_z_fixed.whole,
                   (long)gyro_z_fixed.frac,
                   gyro_z_nominal_fixed.sign,
                   (long)gyro_z_nominal_fixed.whole,
                   (long)gyro_z_nominal_fixed.frac,
                   gyro_x_fixed.sign,
                   (long)gyro_x_fixed.whole,
                   (long)gyro_x_fixed.frac,
                   gyro_y_fixed.sign,
                   (long)gyro_y_fixed.whole,
                   (long)gyro_y_fixed.frac,
                   accel_x_fixed.sign,
                   (long)accel_x_fixed.whole,
                   (long)accel_x_fixed.frac,
                   accel_y_fixed.sign,
                   (long)accel_y_fixed.whole,
                   (long)accel_y_fixed.frac,
                   accel_z_fixed.sign,
                   (long)accel_z_fixed.whole,
                   (long)accel_z_fixed.frac,
                   (unsigned)imu->ready,
                   (unsigned)imu->stable,
                   (unsigned)imu->bias_committed,
                   (imu->cfg.gyro_z_sign < 0.0f) ? "-" : "",
                   (long)abs_i32(scaled_float(imu->cfg.gyro_z_sign, BMI088_DEBUG_FLOAT_SCALE)) / BMI088_DEBUG_FLOAT_SCALE,
                   (long)abs_i32(scaled_float(imu->cfg.gyro_z_sign, BMI088_DEBUG_FLOAT_SCALE)) % BMI088_DEBUG_FLOAT_SCALE,
                   (unsigned long)scaled_float(imu->gyro_sens_lsb_per_dps, 1),
                   (unsigned long)imu->uptime_ms,
                   (unsigned long)dt_ms,
                   (unsigned long)dt_us,
                   bias_z_fixed.sign,
                   (long)bias_z_fixed.whole,
                   (long)bias_z_fixed.frac);
    if (len <= 0) {
        return;
    }
    if ((uint32_t)len >= sizeof(line)) {
        len = (int)(sizeof(line) - 1u);
    }

    for (int i = 0; i < len; ++i) {
        DL_UART_transmitDataBlocking(UART0_INST, (uint8_t)line[i]);
    }
    bt_uart_send((const uint8_t *)line, (uint32_t)len);
}

void bmi088_debug_task(void *arg)
{
    TickType_t next;
    int init_result;
    uint32_t refresh_count = 0u;
    uint32_t report_count = 0u;
    uint32_t report_elapsed_us = 0u;
    uint32_t last_refresh_us;
    imu_t imu;
    bmi088_diag_t diag;
    const imu_cfg_t cfg = {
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
        .gyro_z_sign = 1.0f,
        .gyro_sens_override = BMI088_DEBUG_GYRO_SENS_OVERRIDE,
    };

    (void)arg;

    uart_printf("\r\nbmi088: debug task start\r\n");

    do {
        init_result = Imu_Init(&imu, &cfg);
        if (init_result != 0) {
            Bmi088_GetDiag(&diag);
            uart_printf("bmi088,err,init,result=%d,error=%s,stage=%s,accel_id=0x%02X,gyro_id=0x%02X,retry_ms=%u\r\n",
                        init_result,
                        Bmi088_DiagErrorName(diag.error),
                        Bmi088_DiagStageName(diag.stage),
                        (unsigned)diag.accel_chip_id,
                        (unsigned)diag.gyro_chip_id,
                        (unsigned)BMI088_DEBUG_RETRY_PERIOD_MS);
            vTaskDelay(pdMS_TO_TICKS(BMI088_DEBUG_RETRY_PERIOD_MS));
        }
    } while (init_result != 0);

    uart_printf("bmi088 imu backend: init ok backend=%s\r\n",
                Imu_BackendName(imu.cfg.backend));
    uart_printf("bmi088 imu backend: cfg acc=400Hz normal 6G, gyro=400Hz/47Hz 500dps\r\n");
    uart_printf("bmi088 imu backend: gyro bias sampling %u ms; keep the board still\r\n",
                (unsigned)cfg.gyro_bias_sample_ms);
    uart_printf("bmi088 imu backend: dynamic mode, online bias tracking off\r\n");
    uart_printf("bmi088 imu backend: imu-monitor log at %u ms on UART0 and UART1\r\n",
                (unsigned)BMI088_DEBUG_REPORT_PERIOD_MS);
    uart_printf("bmi088 imu backend: yaw is gyro_z integration only and will drift\r\n");
    uart_printf("bmi088 imu backend: sanity still: one accel axis about 9.807 m/s^2, gyro about 0 dps\r\n");

    next = xTaskGetTickCount();
    last_refresh_us = mspm0_now_us();

    for (;;) {
        uint32_t now_us;
        uint32_t dt_us;
        uint32_t dt_ms;
        int32_t gx;
        int32_t gy;
        int32_t gz;
        int32_t ax;
        int32_t ay;
        int32_t az;
        int32_t yaw;
        int32_t yaw_nominal;
        int32_t bz;
        int32_t gz_nominal;
        bmi088_debug_fixed_t gx_fixed;
        bmi088_debug_fixed_t gy_fixed;
        bmi088_debug_fixed_t gz_fixed;
        bmi088_debug_fixed_t gz_nominal_fixed;
        bmi088_debug_fixed_t ax_fixed;
        bmi088_debug_fixed_t ay_fixed;
        bmi088_debug_fixed_t az_fixed;
        bmi088_debug_fixed_t yaw_fixed;
        bmi088_debug_fixed_t yaw_nominal_fixed;
        bmi088_debug_fixed_t bz_fixed;

        now_us = mspm0_now_us();
        dt_us = now_us - last_refresh_us;
        if (dt_us == 0u) {
            vTaskDelay(pdMS_TO_TICKS(1));
            continue;
        }
        dt_ms = dt_us / 1000u;
        if (dt_ms == 0u) {
            dt_ms = 1u;
        }
        last_refresh_us = now_us;

        Imu_RefreshUs(&imu, dt_us);
        Bmi088_GetDiag(&diag);
        ++refresh_count;
        report_elapsed_us += dt_us;

        if (report_elapsed_us < (BMI088_DEBUG_REPORT_PERIOD_MS * 1000u)) {
            vTaskDelayUntil(&next, pdMS_TO_TICKS(BMI088_DEBUG_REFRESH_PERIOD_MS));
            continue;
        }
        report_elapsed_us = 0u;

        gx = scaled_float(imu.gyro_x, BMI088_DEBUG_FLOAT_SCALE);
        gy = scaled_float(imu.gyro_y, BMI088_DEBUG_FLOAT_SCALE);
        gz = scaled_float(imu.gyro_z, BMI088_DEBUG_FLOAT_SCALE);
        ax = scaled_float(imu.accel_x, BMI088_DEBUG_FLOAT_SCALE);
        ay = scaled_float(imu.accel_y, BMI088_DEBUG_FLOAT_SCALE);
        az = scaled_float(imu.accel_z, BMI088_DEBUG_FLOAT_SCALE);
        yaw = scaled_float(imu.yaw_deg, BMI088_DEBUG_FLOAT_SCALE);
        yaw_nominal = scaled_float(imu.yaw_nominal_deg, BMI088_DEBUG_FLOAT_SCALE);
        bz = scaled_float(imu.gyro_z_bias, BMI088_DEBUG_FLOAT_SCALE);
        gz_nominal = scaled_float(imu.gyro_z_nominal, BMI088_DEBUG_FLOAT_SCALE);
        gx_fixed = fixed3_from_scaled(gx);
        gy_fixed = fixed3_from_scaled(gy);
        gz_fixed = fixed3_from_scaled(gz);
        gz_nominal_fixed = fixed3_from_scaled(gz_nominal);
        ax_fixed = fixed3_from_scaled(ax);
        ay_fixed = fixed3_from_scaled(ay);
        az_fixed = fixed3_from_scaled(az);
        yaw_fixed = fixed3_from_scaled(yaw);
        yaw_nominal_fixed = fixed3_from_scaled(yaw_nominal);
        bz_fixed = fixed3_from_scaled(bz);

        bmi088_debug_send_imu_monitor(&imu,
                                      dt_ms,
                                      dt_us,
                                      yaw_fixed,
                                      yaw_nominal_fixed,
                                      gx_fixed,
                                      gy_fixed,
                                      gz_fixed,
                                      gz_nominal_fixed,
                                      ax_fixed,
                                      ay_fixed,
                                      az_fixed,
                                      bz_fixed);
        ++report_count;

        vTaskDelayUntil(&next, pdMS_TO_TICKS(BMI088_DEBUG_REFRESH_PERIOD_MS));
    }
}
