#include "xio_fusion_yaw.h"

#include <string.h>

#include "FusionMath.h"

#define XIO_FUSION_SAMPLE_RATE_HZ       400.0f
#define XIO_FUSION_GAIN                 0.25f
#define XIO_FUSION_GYRO_RANGE_DPS       500.0f
#define XIO_FUSION_ACCEL_REJECTION_DEG  10.0f
#define XIO_FUSION_RECOVERY_SAMPLES     2000u
#define XIO_FUSION_GRAVITY_MPS2         9.80665f

static float XioFusionYaw_WrapDelta(float delta_deg)
{
    while (delta_deg > 180.0f) {
        delta_deg -= 360.0f;
    }
    while (delta_deg < -180.0f) {
        delta_deg += 360.0f;
    }
    return delta_deg;
}

void XioFusionYaw_Init(xio_fusion_yaw_t *fusion)
{
    FusionAhrsSettings settings;

    if (fusion == NULL) {
        return;
    }

    memset(fusion, 0, sizeof(*fusion));
    FusionAhrsInitialise(&fusion->ahrs);
    settings.sampleRate = XIO_FUSION_SAMPLE_RATE_HZ;
    settings.convention = FusionConventionNwu;
    settings.gain = XIO_FUSION_GAIN;
    settings.gyroscopeRange = XIO_FUSION_GYRO_RANGE_DPS;
    settings.accelerationRejection = XIO_FUSION_ACCEL_REJECTION_DEG;
    settings.magneticRejection = 0.0f;
    settings.recoveryTriggerPeriod = XIO_FUSION_RECOVERY_SAMPLES;
    FusionAhrsSetSettings(&fusion->ahrs, &settings);
    fusion->initialized = 1u;
    fusion->startup = 1u;
}

void XioFusionYaw_Reset(xio_fusion_yaw_t *fusion)
{
    XioFusionYaw_Init(fusion);
}

void XioFusionYaw_Update(xio_fusion_yaw_t *fusion,
                         float gyro_x_dps,
                         float gyro_y_dps,
                         float gyro_z_dps,
                         float accel_x_mps2,
                         float accel_y_mps2,
                         float accel_z_mps2,
                         float dt_s)
{
    FusionVector gyroscope;
    FusionVector accelerometer;
    FusionAhrsFlags flags;

    if ((fusion == NULL) || (dt_s <= 0.0f)) {
        return;
    }
    if (fusion->initialized == 0u) {
        XioFusionYaw_Init(fusion);
    }

    gyroscope.axis.x = gyro_x_dps;
    gyroscope.axis.y = gyro_y_dps;
    gyroscope.axis.z = gyro_z_dps;
    accelerometer.axis.x = accel_x_mps2 / XIO_FUSION_GRAVITY_MPS2;
    accelerometer.axis.y = accel_y_mps2 / XIO_FUSION_GRAVITY_MPS2;
    accelerometer.axis.z = accel_z_mps2 / XIO_FUSION_GRAVITY_MPS2;

    FusionAhrsSetSamplePeriod(&fusion->ahrs, dt_s);
    /*
     * The upstream no-magnetometer wrapper forces heading to zero on every
     * startup sample. Passing a zero magnetic vector to the core update keeps
     * the same six-axis correction without discarding yaw integration or
     * running heading trigonometry at 400 Hz.
     */
    FusionAhrsUpdate(&fusion->ahrs,
                     gyroscope,
                     accelerometer,
                     FUSION_VECTOR_ZERO);
    flags = FusionAhrsGetFlags(&fusion->ahrs);
    fusion->startup = flags.startup ? 1u : 0u;
    fusion->angular_rate_recovery = flags.angularRateRecovery ? 1u : 0u;
    fusion->acceleration_recovery = flags.accelerationRecovery ? 1u : 0u;
    fusion->ready = (fusion->startup == 0u) &&
                    (fusion->angular_rate_recovery == 0u);
}

void XioFusionYaw_Publish(xio_fusion_yaw_t *fusion)
{
    FusionEuler euler;
    FusionAhrsInternalStates states;
    float wrapped_yaw;

    if ((fusion == NULL) || (fusion->initialized == 0u)) {
        return;
    }

    euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&fusion->ahrs));
    states = FusionAhrsGetInternalStates(&fusion->ahrs);
    wrapped_yaw = euler.angle.yaw;
    if (fusion->have_published_yaw == 0u) {
        fusion->yaw_unwrapped_deg = wrapped_yaw;
        fusion->have_published_yaw = 1u;
    } else {
        fusion->yaw_unwrapped_deg +=
            XioFusionYaw_WrapDelta(wrapped_yaw - fusion->yaw_deg);
    }

    fusion->yaw_deg = wrapped_yaw;
    fusion->roll_deg = euler.angle.roll;
    fusion->pitch_deg = euler.angle.pitch;
    fusion->acceleration_error_deg = states.accelerationError;
    fusion->accelerometer_ignored = states.accelerometerIgnored ? 1u : 0u;
    if (fusion->ready == 0u) {
        fusion->confidence = 0.0f;
    } else if ((fusion->accelerometer_ignored != 0u) ||
               (fusion->acceleration_recovery != 0u)) {
        fusion->confidence = 0.5f;
    } else {
        fusion->confidence = 1.0f / (1.0f + (0.05f * states.accelerationError));
    }
}
