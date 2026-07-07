#ifndef YAW_QUAT_EKF_H_
#define YAW_QUAT_EKF_H_

#include <stdint.h>

typedef struct {
    float process_var;
    float accel_var;
    float accel_norm_min;
    float accel_norm_max;
    float accel_residual_max;
    float max_correction_rad;
} yaw_quat_ekf_cfg_t;

typedef struct {
    uint8_t initialized;
    float q0;
    float q1;
    float q2;
    float q3;
    float p_roll;
    float p_pitch;
    float p_yaw;
    float accel_residual;
    float confidence;
} yaw_quat_ekf_t;

void YawQuatEkf_Init(yaw_quat_ekf_t *ekf);
void YawQuatEkf_Update(yaw_quat_ekf_t *ekf,
                       const yaw_quat_ekf_cfg_t *cfg,
                       float gyro_x_dps,
                       float gyro_y_dps,
                       float gyro_z_dps,
                       float accel_x_mps2,
                       float accel_y_mps2,
                       float accel_z_mps2,
                       float dt_s);
float YawQuatEkf_ProjectYawRateDps(const yaw_quat_ekf_t *ekf,
                                   float gyro_x_dps,
                                   float gyro_y_dps,
                                   float gyro_z_dps);
float YawQuatEkf_GetConfidence(const yaw_quat_ekf_t *ekf);

#endif
