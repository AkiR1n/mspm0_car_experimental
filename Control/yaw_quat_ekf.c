#include "yaw_quat_ekf.h"

#include "yaw_mathacl.h"

#define YAW_QUAT_EKF_DEG_TO_RAD 0.017453292519943295f
#define YAW_QUAT_EKF_RAD_TO_DEG 57.29577951308232f
#define YAW_QUAT_EKF_REFERENCE_DT_S 0.010f

static float yaw_quat_absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float yaw_quat_clampf(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static void yaw_quat_normalize(yaw_quat_ekf_t *ekf)
{
    float norm_sq;
    float inv_norm;

    norm_sq = (ekf->q0 * ekf->q0) + (ekf->q1 * ekf->q1) +
              (ekf->q2 * ekf->q2) + (ekf->q3 * ekf->q3);
    if (norm_sq <= 0.000001f) {
        ekf->q0 = 1.0f;
        ekf->q1 = 0.0f;
        ekf->q2 = 0.0f;
        ekf->q3 = 0.0f;
        return;
    }

    inv_norm = 1.0f / YawMathAcl_SqrtfNonNegative(norm_sq);
    ekf->q0 *= inv_norm;
    ekf->q1 *= inv_norm;
    ekf->q2 *= inv_norm;
    ekf->q3 *= inv_norm;
}

static void yaw_quat_apply_small_angle(yaw_quat_ekf_t *ekf,
                                       float dx,
                                       float dy,
                                       float dz)
{
    float dq0 = 1.0f;
    float dq1 = 0.5f * dx;
    float dq2 = 0.5f * dy;
    float dq3 = 0.5f * dz;
    float q0 = ekf->q0;
    float q1 = ekf->q1;
    float q2 = ekf->q2;
    float q3 = ekf->q3;

    ekf->q0 = (q0 * dq0) - (q1 * dq1) - (q2 * dq2) - (q3 * dq3);
    ekf->q1 = (q0 * dq1) + (q1 * dq0) + (q2 * dq3) - (q3 * dq2);
    ekf->q2 = (q0 * dq2) - (q1 * dq3) + (q2 * dq0) + (q3 * dq1);
    ekf->q3 = (q0 * dq3) + (q1 * dq2) - (q2 * dq1) + (q3 * dq0);
    yaw_quat_normalize(ekf);
}

void YawQuatEkf_Init(yaw_quat_ekf_t *ekf)
{
    if (ekf == 0) {
        return;
    }

    ekf->initialized = 1u;
    ekf->q0 = 1.0f;
    ekf->q1 = 0.0f;
    ekf->q2 = 0.0f;
    ekf->q3 = 0.0f;
    ekf->p_roll = 0.05f;
    ekf->p_pitch = 0.05f;
    ekf->p_yaw = 0.20f;
    ekf->accel_residual = 0.0f;
    ekf->confidence = 1.0f;
}

void YawQuatEkf_Update(yaw_quat_ekf_t *ekf,
                       const yaw_quat_ekf_cfg_t *cfg,
                       float gyro_x_dps,
                       float gyro_y_dps,
                       float gyro_z_dps,
                       float accel_x_mps2,
                       float accel_y_mps2,
                       float accel_z_mps2,
                       float dt_s)
{
    float wx;
    float wy;
    float wz;
    float q0;
    float q1;
    float q2;
    float q3;
    float process_var;
    float accel_var;
    float accel_norm_min;
    float accel_norm_max;
    float accel_residual_max;
    float max_correction_rad;
    float accel_norm_sq;
    float accel_norm;
    float ax;
    float ay;
    float az;
    float gx;
    float gy;
    float gz;
    float ex;
    float ey;
    float ez;
    float residual_norm;
    float k_roll;
    float k_pitch;
    float k_yaw;
    float dx;
    float dy;
    float dz;
    float correction_norm;
    float measurement_scale;

    if ((ekf == 0) || (dt_s <= 0.0f)) {
        return;
    }
    if (ekf->initialized == 0u) {
        YawQuatEkf_Init(ekf);
    }

    process_var = (cfg != 0) ? cfg->process_var : 0.00005f;
    accel_var = (cfg != 0) ? cfg->accel_var : 0.020f;
    accel_norm_min = (cfg != 0) ? cfg->accel_norm_min : 8.30f;
    accel_norm_max = (cfg != 0) ? cfg->accel_norm_max : 11.30f;
    accel_residual_max = (cfg != 0) ? cfg->accel_residual_max : 0.35f;
    max_correction_rad = (cfg != 0) ? cfg->max_correction_rad : 0.035f;
    measurement_scale = YAW_QUAT_EKF_REFERENCE_DT_S / dt_s;
    accel_var *= measurement_scale;
    max_correction_rad *= dt_s / YAW_QUAT_EKF_REFERENCE_DT_S;

    wx = gyro_x_dps * YAW_QUAT_EKF_DEG_TO_RAD;
    wy = gyro_y_dps * YAW_QUAT_EKF_DEG_TO_RAD;
    wz = gyro_z_dps * YAW_QUAT_EKF_DEG_TO_RAD;

    q0 = ekf->q0;
    q1 = ekf->q1;
    q2 = ekf->q2;
    q3 = ekf->q3;

    ekf->q0 += 0.5f * (-(q1 * wx) - (q2 * wy) - (q3 * wz)) * dt_s;
    ekf->q1 += 0.5f * ((q0 * wx) + (q2 * wz) - (q3 * wy)) * dt_s;
    ekf->q2 += 0.5f * ((q0 * wy) - (q1 * wz) + (q3 * wx)) * dt_s;
    ekf->q3 += 0.5f * ((q0 * wz) + (q1 * wy) - (q2 * wx)) * dt_s;
    yaw_quat_normalize(ekf);

    ekf->p_roll += process_var * dt_s;
    ekf->p_pitch += process_var * dt_s;
    ekf->p_yaw += process_var * dt_s;

    accel_norm_sq = (accel_x_mps2 * accel_x_mps2) +
                    (accel_y_mps2 * accel_y_mps2) +
                    (accel_z_mps2 * accel_z_mps2);
    if (accel_norm_sq <= 0.000001f) {
        return;
    }
    accel_norm = YawMathAcl_SqrtfNonNegative(accel_norm_sq);
    if ((accel_norm < accel_norm_min) || (accel_norm > accel_norm_max)) {
        return;
    }

    ax = accel_x_mps2 / accel_norm;
    ay = accel_y_mps2 / accel_norm;
    az = accel_z_mps2 / accel_norm;

    q0 = ekf->q0;
    q1 = ekf->q1;
    q2 = ekf->q2;
    q3 = ekf->q3;

    gx = 2.0f * ((q1 * q3) - (q0 * q2));
    gy = 2.0f * ((q0 * q1) + (q2 * q3));
    gz = (q0 * q0) - (q1 * q1) - (q2 * q2) + (q3 * q3);

    ex = (gy * az) - (gz * ay);
    ey = (gz * ax) - (gx * az);
    ez = (gx * ay) - (gy * ax);
    residual_norm = YawMathAcl_SqrtfNonNegative((ex * ex) + (ey * ey) + (ez * ez));
    ekf->accel_residual = residual_norm;
    if (residual_norm > accel_residual_max) {
        return;
    }

    k_roll = ekf->p_roll / (ekf->p_roll + accel_var);
    k_pitch = ekf->p_pitch / (ekf->p_pitch + accel_var);
    k_yaw = ekf->p_yaw / (ekf->p_yaw + (accel_var * 8.0f));

    dx = k_roll * ex;
    dy = k_pitch * ey;
    dz = k_yaw * ez;
    correction_norm = YawMathAcl_SqrtfNonNegative((dx * dx) + (dy * dy) + (dz * dz));
    if ((correction_norm > max_correction_rad) && (correction_norm > 0.0f)) {
        float scale = max_correction_rad / correction_norm;

        dx *= scale;
        dy *= scale;
        dz *= scale;
    }

    yaw_quat_apply_small_angle(ekf, dx, dy, dz);
    ekf->p_roll *= (1.0f - k_roll);
    ekf->p_pitch *= (1.0f - k_pitch);
    ekf->p_yaw *= (1.0f - k_yaw);
    ekf->confidence =
        1.0f / (1.0f + ekf->p_roll + ekf->p_pitch + ekf->p_yaw +
                (residual_norm * 4.0f));
}

float YawQuatEkf_ProjectYawRateDps(const yaw_quat_ekf_t *ekf,
                                   float gyro_x_dps,
                                   float gyro_y_dps,
                                   float gyro_z_dps)
{
    float q0;
    float q1;
    float q2;
    float q3;
    float roll_x;
    float roll_y;
    float roll_norm;
    float sin_roll;
    float cos_roll;
    float sin_pitch;
    float cos_pitch;

    (void)gyro_x_dps;

    if ((ekf == 0) || (ekf->initialized == 0u)) {
        return gyro_z_dps;
    }

    q0 = ekf->q0;
    q1 = ekf->q1;
    q2 = ekf->q2;
    q3 = ekf->q3;

    roll_x = 1.0f - (2.0f * ((q1 * q1) + (q2 * q2)));
    roll_y = 2.0f * ((q0 * q1) + (q2 * q3));
    roll_norm = YawMathAcl_SqrtfNonNegative((roll_x * roll_x) + (roll_y * roll_y));
    if (roll_norm <= 0.0001f) {
        return gyro_z_dps;
    }

    sin_roll = roll_y / roll_norm;
    cos_roll = roll_x / roll_norm;
    sin_pitch = yaw_quat_clampf(2.0f * ((q0 * q2) - (q3 * q1)), -0.98f, 0.98f);
    cos_pitch = YawMathAcl_SqrtfNonNegative(1.0f - (sin_pitch * sin_pitch));
    if (yaw_quat_absf(cos_pitch) < 0.30f) {
        return gyro_z_dps;
    }

    return ((gyro_y_dps * sin_roll) + (gyro_z_dps * cos_roll)) / cos_pitch;
}

float YawQuatEkf_GetConfidence(const yaw_quat_ekf_t *ekf)
{
    if ((ekf == 0) || (ekf->initialized == 0u)) {
        return 0.0f;
    }
    return ekf->confidence;
}
