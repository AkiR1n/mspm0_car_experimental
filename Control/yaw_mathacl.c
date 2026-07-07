#include "yaw_mathacl.h"

#include <stdint.h>

#include <ti/driverlib/dl_mathacl.h>

#define YAW_MATHACL_Q24_SCALE_F 16777216.0f
#define YAW_MATHACL_Q24_MAX_F   127.999f

#if defined(YAW_MATHACL_USE_IQMATH) && defined(__MSPM0_HAS_MATHACL__)
extern int32_t _IQ24sqrt(int32_t value);
#endif

static uint8_t s_yaw_mathacl_ready;

#if !(defined(YAW_MATHACL_USE_IQMATH) && defined(__MSPM0_HAS_MATHACL__))
static float yaw_mathacl_sqrtf_fallback(float value)
{
    float estimate;
    uint8_t i;

    if (value <= 0.0f) {
        return 0.0f;
    }

    estimate = value;
    if (estimate < 0.0001f) {
        estimate = 0.01f;
    }
    for (i = 0u; i < 4u; ++i) {
        estimate = 0.5f * (estimate + (value / estimate));
    }
    return estimate;
}
#endif

void YawMathAcl_Init(void)
{
#if defined(YAW_MATHACL_USE_IQMATH) && defined(__MSPM0_HAS_MATHACL__)
    if (s_yaw_mathacl_ready == 0u) {
        DL_MathACL_enablePower(MATHACL);
        s_yaw_mathacl_ready = 1u;
    }
#else
    s_yaw_mathacl_ready = 0u;
#endif
}

float YawMathAcl_SqrtfNonNegative(float value)
{
#if defined(YAW_MATHACL_USE_IQMATH) && defined(__MSPM0_HAS_MATHACL__)
    int32_t q24_value;
    int32_t q24_result;

    if (value <= 0.0f) {
        return 0.0f;
    }
    if (s_yaw_mathacl_ready == 0u) {
        YawMathAcl_Init();
    }
    if (value > YAW_MATHACL_Q24_MAX_F) {
        value = YAW_MATHACL_Q24_MAX_F;
    }
    q24_value = (int32_t)((value * YAW_MATHACL_Q24_SCALE_F) + 0.5f);
    if (q24_value <= 0) {
        return 0.0f;
    }

    q24_result = _IQ24sqrt(q24_value);
    return (float)q24_result / YAW_MATHACL_Q24_SCALE_F;
#else
    return yaw_mathacl_sqrtf_fallback(value);
#endif
}

unsigned YawMathAcl_IsHardwarePathEnabled(void)
{
#if defined(YAW_MATHACL_USE_IQMATH) && defined(__MSPM0_HAS_MATHACL__)
    return 1u;
#else
    return 0u;
#endif
}
