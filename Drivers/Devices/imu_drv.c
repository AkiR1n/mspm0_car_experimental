#include "imu_drv.h"

#include "bmi088_drv.h"
#include "wit_imu_uart.h"

#define IMU_AXIS_COUNT                                      (3u)
#define IMU_BMI088_DEFAULT_GYRO_BIAS_SAMPLE_MS             (1000u)
#define IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_THRESHOLD_DPS   (0.30f)
#define IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_HOLD_MS         (1000u)
#define IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_ALPHA           (0.005f)
#define IMU_BMI088_MAX_GYRO_BIAS_TRACK_ALPHA               (0.05f)
#define IMU_BMI088_DEFAULT_STARTUP_BIAS_STD_LIMIT_DPS      (0.25f)
#define IMU_BMI088_DEFAULT_STARTUP_BIAS_ABS_LIMIT_DPS      (2.0f)
#define IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS           (65.536f)

const imu_cfg_t IMU_CONFIG_DEFAULT = {
    .backend = IMU_BACKEND_WIT_UART,
    .auto_calibration = 0u,
    .warmup_ms = 300u,
    .stable_gyro_threshold = 2.0f,
    .stable_hold_ms = 300u,
    .estimate_gyro_bias = 0u,
    .apply_dmp_bias = 0u,
    .zero_yaw_on_stable = 1u,
    .integrate_gyro_yaw = 0u,
    .gyro_bias_sample_ms = IMU_BMI088_DEFAULT_GYRO_BIAS_SAMPLE_MS,
    .track_gyro_bias = 0u,
    .gyro_bias_track_threshold_dps = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_THRESHOLD_DPS,
    .gyro_bias_track_hold_ms = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_HOLD_MS,
    .gyro_bias_track_alpha = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_ALPHA,
    .gyro_bias_startup_std_limit_dps = IMU_BMI088_DEFAULT_STARTUP_BIAS_STD_LIMIT_DPS,
    .gyro_bias_startup_abs_limit_dps = IMU_BMI088_DEFAULT_STARTUP_BIAS_ABS_LIMIT_DPS,
    .use_gyro_z_bias_fallback = 0u,
    .gyro_z_bias_fallback = 0.0f,
    .gyro_z_nominal_bias_fallback = 0.0f,
    .accel_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .accel_axis_sign = { 1, 1, 1 },
    .gyro_axis_map = { IMU_AXIS_X, IMU_AXIS_Y, IMU_AXIS_Z },
    .gyro_axis_sign = { 1, 1, 1 },
    .gyro_scale = { 1.0f, 1.0f, 1.0f },
    .gyro_z_sign = -1.0f,
    .gyro_sens_override = 0.0f,
};

static uint32_t s_wit_last_sample_seq;

static float Imu_WrapAngleDeg(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

static float Imu_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static float Imu_MaxAbs3(const float value[IMU_AXIS_COUNT])
{
    float max_value = Imu_AbsFloat(value[0]);
    float abs_value = Imu_AbsFloat(value[1]);

    if (abs_value > max_value) {
        max_value = abs_value;
    }
    abs_value = Imu_AbsFloat(value[2]);
    if (abs_value > max_value) {
        max_value = abs_value;
    }
    return max_value;
}

static int8_t Imu_NormalizeAxisSign(int8_t sign)
{
    return (sign < 0) ? -1 : 1;
}

static uint8_t Imu_AxisMapIsValid(const uint8_t map[IMU_AXIS_COUNT])
{
    uint8_t seen[IMU_AXIS_COUNT] = { 0u, 0u, 0u };
    uint8_t i;

    for (i = 0u; i < IMU_AXIS_COUNT; ++i) {
        if (map[i] >= IMU_AXIS_COUNT) {
            return 0u;
        }
        if (seen[map[i]] != 0u) {
            return 0u;
        }
        seen[map[i]] = 1u;
    }

    return 1u;
}

static void Imu_SetIdentityAxisConfig(uint8_t map[IMU_AXIS_COUNT], int8_t sign[IMU_AXIS_COUNT])
{
    map[0] = IMU_AXIS_X;
    map[1] = IMU_AXIS_Y;
    map[2] = IMU_AXIS_Z;
    sign[0] = 1;
    sign[1] = 1;
    sign[2] = 1;
}

static void Imu_NormalizeAxisConfig(uint8_t map[IMU_AXIS_COUNT], int8_t sign[IMU_AXIS_COUNT])
{
    uint8_t i;

    if (Imu_AxisMapIsValid(map) == 0u) {
        Imu_SetIdentityAxisConfig(map, sign);
        return;
    }

    for (i = 0u; i < IMU_AXIS_COUNT; ++i) {
        sign[i] = Imu_NormalizeAxisSign(sign[i]);
    }
}

static void Imu_NormalizeConfig(imu_cfg_t *cfg)
{
    uint8_t axis;

    if (cfg == NULL) {
        return;
    }

    Imu_NormalizeAxisConfig(cfg->accel_axis_map, cfg->accel_axis_sign);
    Imu_NormalizeAxisConfig(cfg->gyro_axis_map, cfg->gyro_axis_sign);

    if (cfg->gyro_bias_sample_ms == 0u) {
        cfg->gyro_bias_sample_ms = IMU_BMI088_DEFAULT_GYRO_BIAS_SAMPLE_MS;
    }
    if (cfg->gyro_bias_track_threshold_dps <= 0.0f) {
        cfg->gyro_bias_track_threshold_dps = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_THRESHOLD_DPS;
    }
    if (cfg->gyro_bias_track_hold_ms == 0u) {
        cfg->gyro_bias_track_hold_ms = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_HOLD_MS;
    }
    if (cfg->gyro_bias_track_alpha <= 0.0f) {
        cfg->gyro_bias_track_alpha = IMU_BMI088_DEFAULT_GYRO_BIAS_TRACK_ALPHA;
    } else if (cfg->gyro_bias_track_alpha > IMU_BMI088_MAX_GYRO_BIAS_TRACK_ALPHA) {
        cfg->gyro_bias_track_alpha = IMU_BMI088_MAX_GYRO_BIAS_TRACK_ALPHA;
    }
    if (cfg->gyro_bias_startup_std_limit_dps <= 0.0f) {
        cfg->gyro_bias_startup_std_limit_dps =
            IMU_BMI088_DEFAULT_STARTUP_BIAS_STD_LIMIT_DPS;
    }
    if (cfg->gyro_bias_startup_abs_limit_dps <= 0.0f) {
        cfg->gyro_bias_startup_abs_limit_dps =
            IMU_BMI088_DEFAULT_STARTUP_BIAS_ABS_LIMIT_DPS;
    }
    for (axis = 0u; axis < IMU_AXIS_COUNT; ++axis) {
        if (cfg->gyro_scale[axis] <= 0.0f) {
            cfg->gyro_scale[axis] = 1.0f;
        }
    }
    cfg->gyro_z_sign = (cfg->gyro_z_sign < 0.0f) ? -1.0f : 1.0f;
}

static void Imu_MapVector(const float sensor[IMU_AXIS_COUNT],
                          const uint8_t map[IMU_AXIS_COUNT],
                          const int8_t sign[IMU_AXIS_COUNT],
                          float body[IMU_AXIS_COUNT])
{
    uint8_t i;

    for (i = 0u; i < IMU_AXIS_COUNT; ++i) {
        body[i] = sensor[map[i]] * (float)sign[i];
    }
}

static void Imu_ResetBmi088BiasAccum(imu_t *imu)
{
    imu->gyro_bias_sample_count = 0u;
    imu->gyro_bias_elapsed_ms = 0u;
    imu->gyro_z_nominal_bias_accum = 0.0f;
    imu->gyro_x_bias_accum_sq = 0.0f;
    imu->gyro_y_bias_accum_sq = 0.0f;
    imu->gyro_z_bias_accum_sq = 0.0f;
    imu->gyro_bias_accum_max_abs = 0.0f;
    imu->gyro_x_bias_accum = 0.0f;
    imu->gyro_y_bias_accum = 0.0f;
    imu->gyro_z_bias_accum = 0.0f;
}

static uint8_t Imu_Bmi088StartupBiasQualityOk(imu_t *imu,
                                               const float mean_dps[IMU_AXIS_COUNT])
{
    const float sum_sq[IMU_AXIS_COUNT] = {
        imu->gyro_x_bias_accum_sq,
        imu->gyro_y_bias_accum_sq,
        imu->gyro_z_bias_accum_sq,
    };
    float std_limit_sq;
    uint8_t axis;

    if ((imu == NULL) || (imu->gyro_bias_sample_count == 0u)) {
        return 0u;
    }

    std_limit_sq = imu->cfg.gyro_bias_startup_std_limit_dps *
                   imu->cfg.gyro_bias_startup_std_limit_dps;
    for (axis = 0u; axis < IMU_AXIS_COUNT; ++axis) {
        float variance =
            (sum_sq[axis] / (float)imu->gyro_bias_sample_count) -
            (mean_dps[axis] * mean_dps[axis]);

        if (variance < 0.0f) {
            variance = 0.0f;
        }
        imu->gyro_bias_stddev[axis] = __builtin_sqrtf(variance);
        if (variance > std_limit_sq) {
            return 0u;
        }
    }
    if (imu->gyro_bias_accum_max_abs > imu->cfg.gyro_bias_startup_abs_limit_dps) {
        return 0u;
    }
    return 1u;
}

static void Imu_UpdateBmi088StableState(imu_t *imu,
                                        const float gyro_corrected[IMU_AXIS_COUNT],
                                        uint32_t dt_ms)
{
    if ((imu == NULL) ||
        (imu->ready == 0u) ||
        (imu->bias_committed == 0u) ||
        (imu->stable != 0u)) {
        return;
    }

    if ((imu->uptime_ms >= imu->cfg.warmup_ms) &&
        (Imu_MaxAbs3(gyro_corrected) <= imu->cfg.stable_gyro_threshold)) {
        if (imu->stable_hold_accum_ms < imu->cfg.stable_hold_ms) {
            imu->stable_hold_accum_ms += dt_ms;
        }
        if (imu->stable_hold_accum_ms >= imu->cfg.stable_hold_ms) {
            imu->stable = 1u;
            imu->stable_ms = imu->uptime_ms;
        }
    } else {
        imu->stable_hold_accum_ms = 0u;
    }
}

static void Imu_ResetData(imu_t *imu)
{
    uint8_t axis;

    imu->ready = 0u;
    imu->stable = 0u;
    imu->yaw_deg = 0.0f;
    imu->yaw_deg_raw = 0.0f;
    imu->yaw_nominal_deg = 0.0f;
    imu->yaw_unwrapped_deg = 0.0f;
    imu->yaw_nominal_unwrapped_deg = 0.0f;
    imu->yaw_rel_deg = 0.0f;
    imu->pitch_deg = 0.0f;
    imu->roll_deg = 0.0f;
    imu->gyro_x = 0.0f;
    imu->gyro_y = 0.0f;
    imu->gyro_z = 0.0f;
    imu->accel_x = 0.0f;
    imu->accel_y = 0.0f;
    imu->accel_z = 0.0f;
    for (axis = 0u; axis < IMU_AXIS_COUNT; ++axis) {
        imu->accel_raw_counts[axis] = 0;
        imu->gyro_raw_counts[axis] = 0;
    }
    imu->temperature_c = 0.0f;
    imu->temperature_valid = 0u;
    imu->temperature_last_status = 0;
    imu->temperature_read_error_count = 0u;
    imu->sample_timestamp_us = 0u;
    imu->sample_sequence = 0u;
    imu->sample_dt_us = 0u;
    imu->sample_read_count = 0u;
    imu->sample_read_error_count = 0u;
    imu->sample_last_status = 0;
    imu->sample_valid = 0u;
    imu->uptime_ms = 0u;
    imu->uptime_us_remainder = 0u;
    imu->stable_ms = 0u;
    imu->stable_hold_accum_ms = 0u;
    imu->bias_committed = 1u;
    imu->yaw_zeroed = 0u;
    imu->bias_source = IMU_BIAS_SOURCE_NONE;
    imu->gyro_bias_sample_count = 0u;
    imu->gyro_bias_elapsed_ms = 0u;
    imu->gyro_bias_retry_count = 0u;
    imu->gyro_bias_track_still_ms = 0u;
    imu->gyro_z_bias_track_still_ms = 0u;
    imu->yaw_zero_deg = 0.0f;
    imu->gyro_sens_lsb_per_dps = 0.0f;
    for (axis = 0u; axis < IMU_AXIS_COUNT; ++axis) {
        imu->gyro_scale[axis] = 1.0f;
        imu->gyro_bias_stddev[axis] = 0.0f;
    }
    imu->gyro_x_bias = 0.0f;
    imu->gyro_y_bias = 0.0f;
    imu->gyro_z_bias = 0.0f;
    imu->gyro_x_raw = 0.0f;
    imu->gyro_y_raw = 0.0f;
    imu->gyro_z_raw = 0.0f;
    imu->gyro_z_nominal = 0.0f;
    imu->gyro_z_nominal_bias = 0.0f;
    imu->gyro_z_nominal_bias_accum = 0.0f;
    imu->gyro_x_bias_accum_sq = 0.0f;
    imu->gyro_y_bias_accum_sq = 0.0f;
    imu->gyro_z_bias_accum_sq = 0.0f;
    imu->gyro_bias_accum_max_abs = 0.0f;
    imu->gyro_x_bias_accum = 0.0f;
    imu->gyro_y_bias_accum = 0.0f;
    imu->gyro_z_bias_accum = 0.0f;
}

static int Imu_InitWitUart(imu_t *imu)
{
    s_wit_last_sample_seq = 0u;
    WitImuUart_Init();

    /* UART is initialized here; ready becomes true after the first valid frame. */
    imu->ready = 1u;
    return 0;
}

static int Imu_InitBmi088(imu_t *imu)
{
    int rslt = Bmi088_Init();

    if (rslt != 0) {
        imu->ready = 0u;
        return rslt;
    }

    imu->ready = 1u;
    imu->stable = 0u;
    imu->stable_ms = 0u;
    imu->stable_hold_accum_ms = 0u;
    imu->bias_committed = (imu->cfg.estimate_gyro_bias != 0u) ? 0u : 1u;
    imu->gyro_sens_lsb_per_dps =
        IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS /
        imu->cfg.gyro_scale[2];
    return 0;
}

int Imu_Init(imu_t *imu, const imu_cfg_t *cfg)
{
    if (imu == NULL) {
        return -1;
    }

    imu->cfg = (cfg != NULL) ? *cfg : IMU_CONFIG_DEFAULT;
    Imu_NormalizeConfig(&imu->cfg);
    Imu_ResetData(imu);

    switch (imu->cfg.backend) {
    case IMU_BACKEND_BMI088:
        return Imu_InitBmi088(imu);
    case IMU_BACKEND_WIT_UART:
    default:
        imu->cfg.backend = IMU_BACKEND_WIT_UART;
        return Imu_InitWitUart(imu);
    }
}

static void Imu_RefreshWitUart(imu_t *imu, uint32_t dt_ms)
{
    wit_imu_sample_t sample;
    uint8_t have_sample;
    uint8_t fresh_sample;
    float raw_relative_yaw;
    float abs_gyro_z;

    imu->uptime_ms += dt_ms;

    have_sample = WitImuUart_ReadLatest(&sample);
    fresh_sample = ((have_sample != 0u) && (sample.sample_seq != s_wit_last_sample_seq)) ? 1u : 0u;
    if (fresh_sample == 0u) {
        return;
    }
    s_wit_last_sample_seq = sample.sample_seq;

    imu->ready = ((sample.has_angle != 0u) || (sample.has_gyro != 0u)) ? 1u : 0u;
    if (sample.has_angle != 0u) {
        imu->yaw_deg_raw = sample.yaw_deg;
        imu->pitch_deg = sample.pitch_deg;
        imu->roll_deg = sample.roll_deg;
    }
    if (sample.has_gyro != 0u) {
        imu->gyro_x = sample.gyro_x_dps;
        imu->gyro_y = sample.gyro_y_dps;
        imu->gyro_z = sample.gyro_z_dps * imu->cfg.gyro_z_sign;
        imu->gyro_x_raw = sample.gyro_x_dps;
        imu->gyro_y_raw = sample.gyro_y_dps;
        imu->gyro_z_raw = sample.gyro_z_dps;
    }

    raw_relative_yaw = Imu_WrapAngleDeg(imu->yaw_deg_raw - imu->yaw_zero_deg);
    imu->yaw_rel_deg = raw_relative_yaw * imu->cfg.gyro_z_sign;
    imu->yaw_deg = Imu_WrapAngleDeg(imu->yaw_rel_deg);

    abs_gyro_z = Imu_AbsFloat(imu->gyro_z);
    if ((sample.has_angle != 0u) &&
        (sample.has_gyro != 0u) &&
        (imu->uptime_ms >= imu->cfg.warmup_ms) &&
        (abs_gyro_z <= imu->cfg.stable_gyro_threshold)) {
        if (imu->stable_hold_accum_ms < imu->cfg.stable_hold_ms) {
            imu->stable_hold_accum_ms += dt_ms;
        }
        if ((imu->stable == 0u) &&
            (imu->stable_hold_accum_ms >= imu->cfg.stable_hold_ms)) {
            imu->stable = 1u;
            imu->stable_ms = imu->uptime_ms;
            if ((imu->cfg.zero_yaw_on_stable != 0u) &&
                (imu->yaw_zeroed == 0u)) {
                imu->yaw_zero_deg = imu->yaw_deg_raw;
                imu->yaw_zeroed = 1u;
                imu->yaw_rel_deg = 0.0f;
                imu->yaw_deg = 0.0f;
            }
        }
    } else if (imu->stable == 0u) {
        imu->stable_hold_accum_ms = 0u;
    }
}

static int Imu_RefreshBmi088Us(imu_t *imu,
                               uint32_t dt_us,
                               uint32_t timestamp_us,
                               uint32_t sequence)
{
    bmi088_sample_t sample;
    float accel_body[IMU_AXIS_COUNT];
    float gyro_body_nominal[IMU_AXIS_COUNT];
    float gyro_body_scaled[IMU_AXIS_COUNT];
    float effective_gyro_scale[IMU_AXIS_COUNT];
    float gyro_corrected[IMU_AXIS_COUNT];
    float gyro_z_nominal_corrected;
    uint32_t accumulated_us;
    uint32_t dt_ms;
    int rslt;

    accumulated_us = dt_us + imu->uptime_us_remainder;
    dt_ms = accumulated_us / 1000u;
    imu->uptime_us_remainder = accumulated_us % 1000u;
    imu->uptime_ms += dt_ms;

    rslt = Bmi088_ReadRaw(&sample);
    imu->sample_last_status = rslt;
    if (rslt != 0) {
        imu->sample_valid = 0u;
        ++imu->sample_read_error_count;
        imu->ready = 0u;
        return rslt;
    }

    imu->sample_timestamp_us = timestamp_us;
    imu->sample_sequence = sequence;
    imu->sample_dt_us = dt_us;
    imu->sample_valid = 1u;
    ++imu->sample_read_count;
    imu->accel_raw_counts[0] = sample.accel_raw[0];
    imu->accel_raw_counts[1] = sample.accel_raw[1];
    imu->accel_raw_counts[2] = sample.accel_raw[2];
    imu->gyro_raw_counts[0] = sample.gyro_raw[0];
    imu->gyro_raw_counts[1] = sample.gyro_raw[1];
    imu->gyro_raw_counts[2] = sample.gyro_raw[2];
    if (sample.temperature_valid != 0u) {
        imu->temperature_c = sample.temperature_c;
        imu->temperature_valid = 1u;
    }

    Imu_MapVector(sample.accel_mps2,
                  imu->cfg.accel_axis_map,
                  imu->cfg.accel_axis_sign,
                  accel_body);
    Imu_MapVector(sample.gyro_dps,
                  imu->cfg.gyro_axis_map,
                  imu->cfg.gyro_axis_sign,
                  gyro_body_nominal);
    gyro_body_nominal[2] *= imu->cfg.gyro_z_sign;
    effective_gyro_scale[0] = imu->cfg.gyro_scale[0];
    effective_gyro_scale[1] = imu->cfg.gyro_scale[1];
    effective_gyro_scale[2] = imu->cfg.gyro_scale[2];
    if ((imu->cfg.gyro_sens_override > 0.0f) &&
        (imu->cfg.gyro_sens_override != IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS)) {
        float gyro_scale = IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS / imu->cfg.gyro_sens_override;

        effective_gyro_scale[0] = gyro_scale;
        effective_gyro_scale[1] = gyro_scale;
        effective_gyro_scale[2] = gyro_scale;
        imu->gyro_sens_lsb_per_dps = imu->cfg.gyro_sens_override;
    } else {
        imu->gyro_sens_lsb_per_dps =
            IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS /
            imu->cfg.gyro_scale[2];
    }
    gyro_body_scaled[0] = gyro_body_nominal[0] * effective_gyro_scale[0];
    gyro_body_scaled[1] = gyro_body_nominal[1] * effective_gyro_scale[1];
    gyro_body_scaled[2] = gyro_body_nominal[2] * effective_gyro_scale[2];
    imu->gyro_scale[0] = effective_gyro_scale[0];
    imu->gyro_scale[1] = effective_gyro_scale[1];
    imu->gyro_scale[2] = effective_gyro_scale[2];

    imu->accel_x = accel_body[0];
    imu->accel_y = accel_body[1];
    imu->accel_z = accel_body[2];
    imu->gyro_x_raw = gyro_body_nominal[0];
    imu->gyro_y_raw = gyro_body_nominal[1];
    imu->gyro_z_raw = gyro_body_nominal[2];

    if ((imu->cfg.estimate_gyro_bias != 0u) &&
        (imu->bias_committed == 0u)) {
        imu->ready = 0u;
        imu->stable = 0u;
        imu->gyro_x = 0.0f;
        imu->gyro_y = 0.0f;
        imu->gyro_z = 0.0f;

        if (imu->uptime_ms < imu->cfg.warmup_ms) {
            return 0;
        }

        imu->gyro_x_bias_accum += gyro_body_scaled[0];
        imu->gyro_y_bias_accum += gyro_body_scaled[1];
        imu->gyro_z_bias_accum += gyro_body_scaled[2];
        imu->gyro_x_bias_accum_sq += gyro_body_scaled[0] * gyro_body_scaled[0];
        imu->gyro_y_bias_accum_sq += gyro_body_scaled[1] * gyro_body_scaled[1];
        imu->gyro_z_bias_accum_sq += gyro_body_scaled[2] * gyro_body_scaled[2];
        imu->gyro_z_nominal_bias_accum += gyro_body_nominal[2];
        {
            float max_abs = Imu_MaxAbs3(gyro_body_scaled);
            if (max_abs > imu->gyro_bias_accum_max_abs) {
                imu->gyro_bias_accum_max_abs = max_abs;
            }
        }
        ++imu->gyro_bias_sample_count;
        imu->gyro_bias_elapsed_ms += dt_ms;

        if ((imu->gyro_bias_elapsed_ms >= imu->cfg.gyro_bias_sample_ms) &&
            (imu->gyro_bias_sample_count > 0u)) {
            const float inv_count = 1.0f / (float)imu->gyro_bias_sample_count;
            float startup_bias[IMU_AXIS_COUNT];
            uint8_t startup_bias_ok;

            startup_bias[0] = imu->gyro_x_bias_accum * inv_count;
            startup_bias[1] = imu->gyro_y_bias_accum * inv_count;
            startup_bias[2] = imu->gyro_z_bias_accum * inv_count;
            imu->gyro_x_bias = startup_bias[0];
            imu->gyro_y_bias = startup_bias[1];
            imu->gyro_z_bias = startup_bias[2];
            imu->gyro_z_nominal_bias = imu->gyro_z_nominal_bias_accum * inv_count;
            startup_bias_ok = Imu_Bmi088StartupBiasQualityOk(imu, startup_bias);

            if (startup_bias_ok != 0u) {
                imu->ready = sample.ready;
                imu->bias_committed = 1u;
                imu->bias_source = IMU_BIAS_SOURCE_STARTUP;
                imu->stable = 1u;
                imu->stable_ms = imu->uptime_ms;
                imu->stable_hold_accum_ms = imu->gyro_bias_elapsed_ms;
                imu->yaw_zeroed = (imu->cfg.zero_yaw_on_stable != 0u) ? 1u : imu->yaw_zeroed;
            } else if (imu->cfg.use_gyro_z_bias_fallback != 0u) {
                imu->gyro_x_bias = 0.0f;
                imu->gyro_y_bias = 0.0f;
                imu->gyro_z_bias = imu->cfg.gyro_z_bias_fallback;
                imu->gyro_z_nominal_bias = imu->cfg.gyro_z_nominal_bias_fallback;
                imu->ready = sample.ready;
                imu->bias_committed = 1u;
                imu->bias_source = IMU_BIAS_SOURCE_FALLBACK;
                imu->stable = 0u;
                imu->stable_ms = 0u;
                imu->stable_hold_accum_ms = 0u;
                imu->yaw_zeroed = (imu->cfg.zero_yaw_on_stable != 0u) ? 1u : imu->yaw_zeroed;
            } else {
                ++imu->gyro_bias_retry_count;
                Imu_ResetBmi088BiasAccum(imu);
            }
        }
        return 0;
    }

    gyro_corrected[0] = gyro_body_scaled[0] - imu->gyro_x_bias;
    gyro_corrected[1] = gyro_body_scaled[1] - imu->gyro_y_bias;
    gyro_corrected[2] = gyro_body_scaled[2] - imu->gyro_z_bias;
    gyro_z_nominal_corrected = gyro_body_nominal[2] - imu->gyro_z_nominal_bias;

    imu->ready = sample.ready;
    if ((imu->cfg.track_gyro_bias != 0u) &&
        (imu->ready != 0u) &&
        (imu->bias_committed != 0u)) {
        if (Imu_MaxAbs3(gyro_corrected) <= imu->cfg.gyro_bias_track_threshold_dps) {
            if (imu->gyro_bias_track_still_ms < imu->cfg.gyro_bias_track_hold_ms) {
                imu->gyro_bias_track_still_ms += dt_ms;
            }
            if (imu->gyro_bias_track_still_ms >= imu->cfg.gyro_bias_track_hold_ms) {
                const float alpha = imu->cfg.gyro_bias_track_alpha;

                imu->gyro_x_bias += gyro_corrected[0] * alpha;
                imu->gyro_y_bias += gyro_corrected[1] * alpha;
                imu->bias_source = IMU_BIAS_SOURCE_AUTO;
                gyro_corrected[0] = gyro_body_scaled[0] - imu->gyro_x_bias;
                gyro_corrected[1] = gyro_body_scaled[1] - imu->gyro_y_bias;
            }
        } else {
            imu->gyro_bias_track_still_ms = 0u;
        }

        if (Imu_AbsFloat(gyro_corrected[2]) <= imu->cfg.gyro_bias_track_threshold_dps) {
            if (imu->gyro_z_bias_track_still_ms < imu->cfg.gyro_bias_track_hold_ms) {
                imu->gyro_z_bias_track_still_ms += dt_ms;
            }
            if (imu->gyro_z_bias_track_still_ms >= imu->cfg.gyro_bias_track_hold_ms) {
                const float alpha = imu->cfg.gyro_bias_track_alpha;

                imu->gyro_z_bias += gyro_corrected[2] * alpha;
                imu->gyro_z_nominal_bias += gyro_z_nominal_corrected * alpha;
                imu->bias_source = IMU_BIAS_SOURCE_AUTO;
                gyro_corrected[2] = gyro_body_scaled[2] - imu->gyro_z_bias;
                gyro_z_nominal_corrected = gyro_body_nominal[2] - imu->gyro_z_nominal_bias;
            }
        } else {
            imu->gyro_z_bias_track_still_ms = 0u;
        }
    } else {
        imu->gyro_bias_track_still_ms = 0u;
        imu->gyro_z_bias_track_still_ms = 0u;
    }

    imu->gyro_x = gyro_corrected[0];
    imu->gyro_y = gyro_corrected[1];
    imu->gyro_z = gyro_corrected[2];
    imu->gyro_z_nominal = gyro_z_nominal_corrected;
    Imu_UpdateBmi088StableState(imu, gyro_corrected, dt_ms);

    /*
     * BMI088 is a 6-axis IMU and has no DMP yaw output. This optional yaw path
     * is only gyro_z integration, so it will drift and is not a fused heading.
     */
    if ((imu->cfg.integrate_gyro_yaw != 0u) &&
        (imu->ready != 0u) &&
        (imu->bias_committed != 0u)) {
        const float dt_s = (float)dt_us / 1000000.0f;

        imu->yaw_unwrapped_deg += imu->gyro_z * dt_s;
        imu->yaw_nominal_unwrapped_deg += imu->gyro_z_nominal * dt_s;
        imu->yaw_deg = Imu_WrapAngleDeg(imu->yaw_deg +
                                        (imu->gyro_z * dt_s));
        imu->yaw_nominal_deg = Imu_WrapAngleDeg(imu->yaw_nominal_deg +
                                                (imu->gyro_z_nominal * dt_s));
        imu->yaw_rel_deg = imu->yaw_deg;
        imu->yaw_deg_raw = imu->yaw_deg;
    }
    return 0;
}

void Imu_Refresh(imu_t *imu, uint32_t dt_ms)
{
    if (imu == NULL) {
        return;
    }

    switch (imu->cfg.backend) {
    case IMU_BACKEND_BMI088:
        (void)Imu_RefreshBmi088Us(imu,
                                  dt_ms * 1000u,
                                  0u,
                                  imu->sample_sequence + 1u);
        break;
    case IMU_BACKEND_WIT_UART:
    default:
        Imu_RefreshWitUart(imu, dt_ms);
        break;
    }
}

void Imu_RefreshUs(imu_t *imu, uint32_t dt_us)
{
    uint32_t dt_ms;

    if (imu == NULL) {
        return;
    }

    switch (imu->cfg.backend) {
    case IMU_BACKEND_BMI088:
        (void)Imu_RefreshBmi088Us(imu,
                                  dt_us,
                                  0u,
                                  imu->sample_sequence + 1u);
        break;
    case IMU_BACKEND_WIT_UART:
    default:
        dt_ms = dt_us / 1000u;
        if ((dt_ms == 0u) && (dt_us != 0u)) {
            dt_ms = 1u;
        }
        Imu_RefreshWitUart(imu, dt_ms);
        break;
    }
}

int Imu_RefreshUsAt(imu_t *imu,
                    uint32_t dt_us,
                    uint32_t timestamp_us,
                    uint32_t sequence)
{
    uint32_t dt_ms;

    if (imu == NULL) {
        return -1;
    }

    switch (imu->cfg.backend) {
    case IMU_BACKEND_BMI088:
        return Imu_RefreshBmi088Us(imu, dt_us, timestamp_us, sequence);
    case IMU_BACKEND_WIT_UART:
    default:
        dt_ms = dt_us / 1000u;
        if ((dt_ms == 0u) && (dt_us != 0u)) {
            dt_ms = 1u;
        }
        Imu_RefreshWitUart(imu, dt_ms);
        return 0;
    }
}

int Imu_UpdateTemperature(imu_t *imu)
{
    float temperature_c;
    int status;

    if ((imu == NULL) || (imu->cfg.backend != IMU_BACKEND_BMI088)) {
        return -1;
    }

    status = Bmi088_ReadTemperature(&temperature_c);
    imu->temperature_last_status = status;
    if (status != 0) {
        ++imu->temperature_read_error_count;
        return status;
    }

    imu->temperature_c = temperature_c;
    imu->temperature_valid = 1u;
    return 0;
}

void Imu_SetGyroZSign(imu_t *imu, float sign)
{
    if (imu != NULL) {
        imu->cfg.gyro_z_sign = (sign >= 0.0f) ? 1.0f : -1.0f;
    }
}

void Imu_SetGyroSensOverride(imu_t *imu, float sens)
{
    if (imu != NULL) {
        float scale;

        imu->cfg.gyro_sens_override = (sens > 0.0f) ? sens : 0.0f;
        scale = (imu->cfg.gyro_sens_override > 0.0f) ?
            (IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS /
             imu->cfg.gyro_sens_override) : 1.0f;
        imu->gyro_scale[0] = scale;
        imu->gyro_scale[1] = scale;
        imu->gyro_scale[2] = scale;
        imu->gyro_sens_lsb_per_dps =
            (imu->cfg.gyro_sens_override > 0.0f) ?
                imu->cfg.gyro_sens_override :
                IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS;
    }
}

void Imu_SetGyroScaleZ(imu_t *imu, float scale)
{
    if ((imu == NULL) || (scale <= 0.0f)) {
        return;
    }

    imu->cfg.gyro_sens_override = 0.0f;
    imu->cfg.gyro_scale[2] = scale;
    imu->gyro_scale[2] = scale;
    imu->gyro_sens_lsb_per_dps =
        IMU_BMI088_DEFAULT_GYRO_SENS_LSB_PER_DPS / scale;
}

void Imu_ApplyGyroZBiasRefinement(imu_t *imu,
                                   float gyro_z_residual_dps,
                                   float gyro_z_nominal_residual_dps)
{
    Imu_ApplyGyroZBiasRefinementWithSource(imu,
                                           gyro_z_residual_dps,
                                           gyro_z_nominal_residual_dps,
                                           IMU_BIAS_SOURCE_MANUAL);
}

void Imu_ApplyGyroZBiasRefinementWithSource(imu_t *imu,
                                             float gyro_z_residual_dps,
                                             float gyro_z_nominal_residual_dps,
                                             imu_bias_source_t source)
{
    if ((imu == NULL) || (imu->cfg.backend != IMU_BACKEND_BMI088)) {
        return;
    }

    imu->gyro_z_bias += gyro_z_residual_dps;
    imu->gyro_z_nominal_bias += gyro_z_nominal_residual_dps;
    imu->gyro_z -= gyro_z_residual_dps;
    imu->gyro_z_nominal -= gyro_z_nominal_residual_dps;
    imu->gyro_z_bias_track_still_ms = 0u;
    imu->bias_source = source;
}

const char *Imu_BackendName(imu_backend_t backend)
{
    switch (backend) {
    case IMU_BACKEND_BMI088:
        return "bmi088";
    case IMU_BACKEND_WIT_UART:
    default:
        return "hwt101";
    }
}

const char *Imu_BiasSourceName(imu_bias_source_t source)
{
    switch (source) {
    case IMU_BIAS_SOURCE_STARTUP:
        return "startup";
    case IMU_BIAS_SOURCE_MANUAL:
        return "manual";
    case IMU_BIAS_SOURCE_FALLBACK:
        return "fall";
    case IMU_BIAS_SOURCE_AUTO:
        return "auto";
    case IMU_BIAS_SOURCE_NONE:
    default:
        return "none";
    }
}
