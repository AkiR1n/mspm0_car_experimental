#ifndef YAW_ESTIMATOR_H_
#define YAW_ESTIMATOR_H_

#include <stdint.h>

typedef struct {
    float process_yaw_var;
    float process_bias_var;
    float static_rate_var;
} yaw_estimator_cfg_t;

typedef struct {
    uint8_t initialized;
    float yaw_deg;
    float bias_z_dps;
    float yaw_rate_dps;
    float confidence;
    float p00;
    float p01;
    float p11;
} yaw_estimator_t;

void YawEstimator_Init(yaw_estimator_t *estimator,
                       float yaw_deg,
                       float bias_z_dps);
void YawEstimator_Predict(yaw_estimator_t *estimator,
                          const yaw_estimator_cfg_t *cfg,
                          float gyro_z_scaled_dps,
                          float dt_s);
void YawEstimator_UpdateStaticRate(yaw_estimator_t *estimator,
                                   const yaw_estimator_cfg_t *cfg,
                                   float gyro_z_scaled_dps,
                                   float dt_s);

#endif
