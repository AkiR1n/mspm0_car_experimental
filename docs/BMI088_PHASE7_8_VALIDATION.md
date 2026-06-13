# BMI088 Phase 7/8 Validation Notes

## Scope

Current safe scope is gyro/yaw bench validation with the car not moving.
`APP_BMI088_BRINGUP_ONLY` may stay enabled for this scope. Full vehicle tasks
should only be re-enabled after the Phase 7 checklist passes.

## Field Meaning

- `backend`: active IMU backend, `bmi088` or `wit`.
- `ready`: IMU sample is valid for consumers.
- `stable`: warmup/bias condition is satisfied.
- `bias`: gyro bias has been committed. BMI088 yaw control must not use gyro
  before this is true.
- `yaw`: heading used by control code, degrees in `[-180, 180]`.
- `yaw_raw`: backend raw yaw. For BMI088 this is the same gyro integral, not
  fused DMP yaw.
- `yaw_rel`: yaw relative to configured zero. For BMI088 this is the gyro
  integral path.
- `gyro_z`: bias-corrected body-frame Z angular rate in deg/s.
- `gyro_z_raw`: body-frame Z angular rate before bias subtraction, deg/s.
- `gyro_z_bias`: estimated Z gyro bias in deg/s.
- `target_yaw`: current heading target used by route/basic straight control.
- `turn_error`: target yaw minus measured yaw, wrapped to `[-180, 180]`.
- `imu_fault`: bitmask. Nonzero means yaw-dependent motion must stay stopped.

Fault bits:

- `0x00000001`: not ready.
- `0x00000002`: not stable.
- `0x00000004`: yaw invalid.
- `0x00000008`: gyro invalid.
- `0x00000010`: gyro saturated or implausible.
- `0x00000020`: gyro bias still pending.

## Phase 7 Bench Checklist

Do these before any wheel-on-ground closed-loop motion:

1. Static 10 s gyro drift:
   - Keep the board still.
   - Confirm `ready=1`, `stable=1`, `bias=1`, `imu_fault=0`.
   - Confirm `gyro_z` is near 0 deg/s and yaw drift is slow enough for the intended short run.
2. Manual yaw sign:
   - Rotate the chassis by hand around Z.
   - Confirm the GUI yaw circle and `gyro_z` sign match the sign expected by `MAIN_HEADING_STEER_SIGN`.
   - If the sign is wrong, change BMI088 `gyro_z_sign` or the heading steer sign before motor testing.
3. Small angle response:
   - Rotate a small angle left/right by hand.
   - Confirm `yaw`, `yaw_raw`, and `yaw_rel` move smoothly without jumps.
4. Ready failure downgrade:
   - Unplug or misconfigure BMI088 only on the bench.
   - Confirm `imu_fault != 0` and yaw-dependent commands remain stopped.

## Phase 8 Low-Risk Vehicle Sequence

Only start after Phase 7 passes.

1. Wheels lifted, low-speed motor test:
   - Use low speed only.
   - Stop if `imu_fault != 0`, motor duty is unexpected, or `gyro_z` jumps.
2. Ground low-speed straight:
   - Run a short straight command.
   - Stop if yaw sign is opposite, `turn_error` grows immediately, or motor duty saturates.
3. Small angle steering:
   - Command a small turn or short heading correction.
   - Stop if `gyro_z` sign is wrong or yaw changes discontinuously.
4. In-place or low-speed turn:
   - Increase only one step at a time.
   - Stop on `imu_fault`, large yaw jump, or unexpected motor command.
5. Full route:
   - Keep the previous backend selectable as rollback.
   - Record every parameter change and keep each change small.

## Current Recommendation

For gyro-only bench work, no more motor-side work is required. Keep the car still
and use the BMI088 dashboard plus `bmi088,diag`/`imu` logs. Do not start Phase 8
until the yaw sign, bias, and drift checks above are documented.
