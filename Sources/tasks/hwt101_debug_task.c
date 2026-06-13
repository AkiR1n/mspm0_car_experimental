#include "hwt101_debug_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "imu_drv.h"
#include "uart_printf.h"
#include "wit_imu_uart.h"

#define HWT101_DEBUG_REFRESH_PERIOD_MS 10U
#define HWT101_DEBUG_REPORT_PERIOD_MS  50U

void hwt101_debug_task(void *arg)
{
    TickType_t next;
    uint32_t report_elapsed_ms = 0u;
    imu_t imu;
    const imu_cfg_t cfg = {
        .backend = IMU_BACKEND_WIT_UART,
        .auto_calibration = 0u,
        .warmup_ms = 300u,
        .stable_gyro_threshold = 2.0f,
        .stable_hold_ms = 300u,
        .estimate_gyro_bias = 0u,
        .apply_dmp_bias = 0u,
        .zero_yaw_on_stable = 1u,
        .integrate_gyro_yaw = 0u,
        .gyro_bias_sample_ms = 0u,
        .track_gyro_bias = 0u,
        .gyro_bias_track_threshold_dps = 0.30f,
        .gyro_bias_track_hold_ms = 1000u,
        .gyro_bias_track_alpha = 0.005f,
        .accel_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
        .accel_axis_sign = { 1, 1, 1 },
        .gyro_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
        .gyro_axis_sign = { 1, 1, 1 },
        .gyro_z_sign = 1.0f,
        .gyro_sens_override = 0.0f,
    };

    (void)arg;

    uart_printf("\r\nhwt101: debug task start\r\n");
    if (Imu_Init(&imu, &cfg) != 0) {
        uart_printf("hwt101,err,init\r\n");
        for (;;) {
            vTaskDelay(pdMS_TO_TICKS(1000U));
        }
    }

    WitImuUart_ClearStats();
    uart_printf("hwt101 imu backend: init ok backend=%s\r\n",
                Imu_BackendName(imu.cfg.backend));
    uart_printf("hwt101 imu backend: UART_IMU=UART2 tx=PB15 rx=PB16 baud=115200 8N1\r\n");
    uart_printf("hwt101 imu backend: imu-monitor log at %u ms on UART0 and UART1\r\n",
                (unsigned)HWT101_DEBUG_REPORT_PERIOD_MS);
    uart_printf("hwt101 imu backend: send WIT 0x55 angle(0x53) and gyro(0x52) frames\r\n");

    next = xTaskGetTickCount();
    for (;;) {
        wit_imu_uart_stats_t stats;

        Imu_Refresh(&imu, HWT101_DEBUG_REFRESH_PERIOD_MS);
        report_elapsed_ms += HWT101_DEBUG_REFRESH_PERIOD_MS;

        if (report_elapsed_ms >= HWT101_DEBUG_REPORT_PERIOD_MS) {
            report_elapsed_ms = 0u;
            WitImuUart_GetStats(&stats);

            uart_printf(
                "imu: backend=hwt101 yaw=%.3f yaw_raw=%.3f yaw_rel=%.3f "
                "gz=%.3f gz_raw=%.3f gx=%.3f gy=%.3f "
                "pitch=%.3f roll=%.3f rdy=%u stb=%u biasok=%u up=%lu "
                "rx=%lu angle=%lu gyro=%lu other=%lu sumerr=%lu sync=%lu of=%lu hw=%lu\r\n",
                imu.yaw_deg,
                imu.yaw_deg_raw,
                imu.yaw_rel_deg,
                imu.gyro_z,
                imu.gyro_z_raw,
                imu.gyro_x,
                imu.gyro_y,
                imu.pitch_deg,
                imu.roll_deg,
                (unsigned)imu.ready,
                (unsigned)imu.stable,
                (unsigned)imu.bias_committed,
                (unsigned long)imu.uptime_ms,
                (unsigned long)stats.rx_bytes,
                (unsigned long)stats.frame_angle,
                (unsigned long)stats.frame_gyro,
                (unsigned long)stats.frame_other,
                (unsigned long)stats.checksum_error,
                (unsigned long)stats.sync_drop,
                (unsigned long)stats.rx_overflow,
                (unsigned long)stats.hw_overrun);
        }

        vTaskDelayUntil(&next, pdMS_TO_TICKS(HWT101_DEBUG_REFRESH_PERIOD_MS));
    }
}
