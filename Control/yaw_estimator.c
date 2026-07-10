#include "yaw_estimator.h"

#define YAW_ESTIMATOR_REFERENCE_DT_S 0.010f

static float yaw_estimator_wrap_deg(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float yaw_estimator_confidence(float p00, float p11)
{
    float uncertainty = p00 * 0.01f + p11;

    if (uncertainty < 0.0f) {
        uncertainty = 0.0f;
    }
    return 1.0f / (1.0f + uncertainty);
}

void YawEstimator_Init(yaw_estimator_t *estimator,
                       float yaw_deg,
                       float bias_z_dps)
{
    if (estimator == 0) {
        return;
    }

    estimator->initialized = 1u;
    estimator->yaw_deg = yaw_estimator_wrap_deg(yaw_deg);
    estimator->bias_z_dps = bias_z_dps;
    estimator->yaw_rate_dps = 0.0f;
    estimator->confidence = 1.0f;
    estimator->p00 = 0.25f;
    estimator->p01 = 0.0f;
    estimator->p11 = 0.0025f;
}

void YawEstimator_Predict(yaw_estimator_t *estimator,
                          const yaw_estimator_cfg_t *cfg,
                          float gyro_z_scaled_dps,
                          float dt_s)
{
    float p00;
    float p01;
    float p11;
    float q_yaw;
    float q_bias;
    float dt_scale;

    if ((estimator == 0) || (estimator->initialized == 0u) || (dt_s <= 0.0f)) {
        return;
    }

    q_yaw = (cfg != 0) ? cfg->process_yaw_var : 0.0005f;
    q_bias = (cfg != 0) ? cfg->process_bias_var : 0.0000005f;
    dt_scale = dt_s / YAW_ESTIMATOR_REFERENCE_DT_S;
    q_yaw *= dt_scale;
    q_bias *= dt_scale;

    estimator->yaw_rate_dps = gyro_z_scaled_dps - estimator->bias_z_dps;
    estimator->yaw_deg = yaw_estimator_wrap_deg(estimator->yaw_deg +
                                                estimator->yaw_rate_dps * dt_s);

    p00 = estimator->p00;
    p01 = estimator->p01;
    p11 = estimator->p11;

    estimator->p00 = p00 - (2.0f * dt_s * p01) + (dt_s * dt_s * p11) + q_yaw;
    estimator->p01 = p01 - (dt_s * p11);
    estimator->p11 = p11 + q_bias;
    estimator->confidence = yaw_estimator_confidence(estimator->p00, estimator->p11);
}

void YawEstimator_UpdateStaticRate(yaw_estimator_t *estimator,
                                   const yaw_estimator_cfg_t *cfg,
                                   float gyro_z_scaled_dps,
                                   float dt_s)
{
    float r;
    float residual;
    float s;
    float k0;
    float k1;
    float p00;
    float p01;
    float p11;

    if ((estimator == 0) ||
        (estimator->initialized == 0u) ||
        (dt_s <= 0.0f)) {
        return;
    }

    r = (cfg != 0) ? cfg->static_rate_var : 0.0025f;
    r *= YAW_ESTIMATOR_REFERENCE_DT_S / dt_s;
    residual = estimator->bias_z_dps - gyro_z_scaled_dps;
    s = estimator->p11 + r;
    if (s <= 0.0f) {
        return;
    }

    k0 = -estimator->p01 / s;
    k1 = -estimator->p11 / s;

    estimator->yaw_deg = yaw_estimator_wrap_deg(estimator->yaw_deg + (k0 * residual));
    estimator->bias_z_dps += k1 * residual;

    p00 = estimator->p00;
    p01 = estimator->p01;
    p11 = estimator->p11;

    estimator->p00 = p00 - (k0 * k0 * s);
    estimator->p01 = p01 - (k0 * k1 * s);
    estimator->p11 = p11 - (k1 * k1 * s);
    if (estimator->p00 < 0.0f) {
        estimator->p00 = 0.0f;
    }
    if (estimator->p11 < 0.0f) {
        estimator->p11 = 0.0f;
    }
    estimator->yaw_rate_dps = gyro_z_scaled_dps - estimator->bias_z_dps;
    estimator->confidence = yaw_estimator_confidence(estimator->p00, estimator->p11);
}
