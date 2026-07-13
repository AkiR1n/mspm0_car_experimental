#ifndef XIO_FUSION_YAW_H_
#define XIO_FUSION_YAW_H_

#include <stdint.h>

#include "FusionAhrs.h"

typedef struct {
    FusionAhrs ahrs;
    uint8_t initialized;
    uint8_t ready;
    uint8_t have_published_yaw;
    uint8_t startup;
    uint8_t angular_rate_recovery;
    uint8_t acceleration_recovery;
    uint8_t accelerometer_ignored;
    float yaw_deg;
    float yaw_unwrapped_deg;
    float roll_deg;
    float pitch_deg;
    float acceleration_error_deg;
    float confidence;
} xio_fusion_yaw_t;

void XioFusionYaw_Init(xio_fusion_yaw_t *fusion);
void XioFusionYaw_Reset(xio_fusion_yaw_t *fusion);
void XioFusionYaw_Update(xio_fusion_yaw_t *fusion,
                         float gyro_x_dps,
                         float gyro_y_dps,
                         float gyro_z_dps,
                         float accel_x_mps2,
                         float accel_y_mps2,
                         float accel_z_mps2,
                         float dt_s);
void XioFusionYaw_Publish(xio_fusion_yaw_t *fusion);

#endif /* XIO_FUSION_YAW_H_ */
