# BMI088 Optimization Plan

## Current Wiring

| BMI088 pin | MSPM0G3507 pin | Current role |
|---|---:|---|
| VCC | 3V3 | Power |
| GND | GND | Ground |
| MISO | PB7 | SPI1 POCI |
| MOSI | PB8 | SPI1 PICO |
| SCLK | PB9 | SPI1 SCLK |
| CSB1 | PB10 | Accel CS |
| CSB2 | PB13 | Gyro CS |
| INT1 | PA27 | Available for BMI088 interrupt / sync |
| INT3 | PB26 | Available for BMI088 gyro data-ready |

The onboard flash shares SPI1. Keep `FLASH_CS` on PB6 high when BMI088 is active.

## Decisions

- Keep the Bosch BMI08x SensorAPI backend. The project already uses the same style as the referenced port: official API plus MSPM0 SPI/CS/delay adaptation.
- Do not enable Bosch data synchronization immediately. First remove MCU-side timing error and SPI latency.
- Treat BMI088 yaw as gyro integration only. It has no absolute yaw source, so long-term yaw drift is expected.

## Execution Order

1. Use real microsecond `dt_us` in the main BMI088 path.
   - Do not assume the FreeRTOS task always runs every 10 ms.
   - Cap abnormal `dt_us` after long stalls to avoid one large yaw jump.

2. Raise SPI_BMI088 from 1 MHz to 4 MHz.
   - If 4 MHz is unstable, fall back to 2 MHz.
   - Keep SPI mode 3, 8-bit, MSB first, manual CS.

3. Retest static and dynamic yaw.
   - Static 60-180 s drift.
   - 360/720 degree positive and negative turns.
   - Compare `yaw`, `gyro_z`, `gyro_z_bias`, and read failure counters.

4. Add INT3 gyro data-ready timestamping if step 1-3 are stable.
   - Configure PB26 as rising-edge GPIO input.
   - ISR only records timestamp / count.
   - A task performs SPI reads and yaw integration.

5. Consider Bosch data synchronization only after INT3 timestamping.
   - Requires BMI088 gyro DRDY to feed accel sync input. If using INT3/INT1, keep both MCU pins high impedance if the two signals are tied together.
   - Use `bmi08a_load_config_file()`, `bmi08xa_configure_data_synchronization()`, and `bmi08a_get_synchronized_data()`.
   - Start with 1 kHz sync.

6. Add static-only online bias tracking.
   - Only update bias when motors are stopped, encoder speed is near zero, and gyro variance is low.
   - Never update yaw bias while the car is moving.

## Current Implementation Status

- [x] Bosch BMI08x SensorAPI backend exists.
- [x] SPI1 wiring and manual CS are configured.
- [x] Startup gyro bias calibration exists.
- [x] Main BMI088 path uses real `dt_us`.
- [x] SPI_BMI088 runs at 4 MHz.
- [x] RAM-only static `imubias,<sec>` Z gyro bias refinement.
- [x] INT3 data-ready timestamping implemented on the experiment branches; hardware validation pending.
- [ ] Bosch data synchronization mode.
- [ ] Static-only online bias tracking.

## First Execution Log

- Firmware built after `dt_us` and 4 MHz SPI changes.
- Firmware flashed with J-Link at SWD 1 MHz.
- Short serial check with `imu,200`:
  - `backend=bmi088`
  - `ready=1`
  - `stable=1`
  - `biasok=1`
  - `imuf=0x00000000`
  - Approximate quick-check yaw delta: `+0.106 deg` over about 8 s.
- This short run only verifies that the link and backend are alive. Use 60-180 s static tests for drift judgment.

## Validation Gate Before INT3 Timestamping

Do not enable INT3 timestamping until the current `dt_us + 4 MHz SPI` path has
passed these checks:

- Static 60 s test: no BMI088 read failure, `ready=1`, `stable=1`, `biasok=1`.
- Static 180 s test: yaw drift recorded with board fixed by weight.
- Dynamic yaw test: positive and negative `360/720 deg` turns recorded.
- If the 4 MHz SPI path shows read errors or unstable output, fall back to
  2 MHz before changing interrupt/timestamp logic.

## Second Execution Log

- Re-ran build after the plan was written: `cmake --build build` returned
  `ninja: no work to do`.
- Updated `tools/measure_bmi088_drift.py` so the static drift test can read the
  current `imu:` log format as well as the older `bmi088,` diagnostic format.
  By default it sends `imu,<period-ms>` on connect and disables IMU output when
  it exits.
- Verified the updated script with `python3 -m py_compile`.
- Checked INT wiring status in generated SysConfig:
  - PB26 / BMI088 INT3 is not configured as a GPIO interrupt yet.
  - PA27 / BMI088 INT1 is not configured yet.
- Attempted a short `/dev/ttyACM0` serial sample for `status` + `imu,200`.
  The device node was present briefly but Python/pyserial could not open it
  consistently, and `lsusb` only showed the J-Link. Treat this as a host/device
  enumeration issue, not a BMI088 performance result.
- Re-tested with the updated drift script for a 5 s sample; `/dev/ttyACM0`
  still failed to open.
- Because the serial validation gate did not complete, INT3 timestamping remains
  intentionally unimplemented in this pass.

Recommended next command once the board's serial port is stable:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyACM0 --duration 180 --period-ms 200
```

## Third Execution Log: UART1 / `/dev/ttyUSB0`

The CH340 USB serial adapter appeared as `/dev/ttyUSB0`. Python serial access
must run outside the filesystem sandbox because sandboxed Python cannot see
`/dev/ttyUSB0`.

Commands used:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 10 --period-ms 200 --json
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 60 --period-ms 200 --json
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 180 --period-ms 200 --json
```

Results:

| Duration | Samples | Stable/bias samples | Yaw drift | Endpoint drift rate | Fit drift rate | gyro_z mean | gyro_z max abs |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 9.702 s | 50 | 50 | +0.015 deg | +0.00155 dps | +0.00306 dps | -0.00168 dps | 0.178 dps |
| 59.796 s | 303 | 303 | -0.179 deg | -0.00299 dps | -0.00318 dps | -0.00014 dps | 0.707 dps |
| 179.981 s | 910 | 910 | -1.162 deg | -0.00646 dps | -0.00646 dps | -0.00211 dps | 0.524 dps |

Observations:

- `/dev/ttyUSB0` is usable for UART1 IMU logging.
- BMI088 stayed `ready=1`, `stable=1`, and `biasok=1` for all collected samples.
- The 180 s static drift is larger than the earlier manually observed
  `0.20 deg / 180 s`, so do not treat this as a final calibration number.
- Before moving to INT3 timestamping or dynamic scale tuning, repeat one more
  180 s test after confirming the board and cable are mechanically still.

## Fourth Execution Log: J-Link Reset + 180 s Static Test

Reset command:

```sh
JLinkExe -CommandFile /tmp/jlink-reset.jlink
```

J-Link reset succeeded:

- Target: `MSPM0G3507`
- SWD speed: `1000 kHz`
- VTref: `3.319 V`
- Program resumed with `g`

After reset, waited 8 s for firmware startup and BMI088 startup bias sampling,
then ran:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 180 --period-ms 200 --json
```

Result:

| Duration | Samples | Stable/bias samples | Yaw drift | Endpoint drift rate | Fit drift rate | gyro_z mean | gyro_z max abs | gyro_z bias |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 178.556 s | 909 | 909 | -1.291 deg | -0.00723 dps | -0.00683 dps | -0.00677 dps | 0.520 dps | -0.047 dps |

Comparison with the previous 180 s run:

- Previous: `-1.162 deg / 179.981 s`, fit drift `-0.00646 dps`,
  `gyro_z_mean=-0.00211 dps`, bias `-0.051 dps`.
- After reset: `-1.291 deg / 178.556 s`, fit drift `-0.00683 dps`,
  `gyro_z_mean=-0.00677 dps`, bias `-0.047 dps`.

Conclusion:

- Reset did not remove the static yaw drift.
- BMI088 remained `ready=1`, `stable=1`, and `biasok=1` for all samples.
- Current drift is consistent with a small residual Z gyro bias after startup
  calibration. This should be addressed by bias calibration/learning before
  blaming SPI speed or moving directly to INT3 timestamping.

## Fifth Execution Log: RAM Bias Refinement

Implemented a RAM-only command:

```text
imubias
imubias,<sec>
imubias,stop
```

Behavior:

- Default duration: `60 s`.
- Accepted range: `5..180 s`.
- Starts by publishing a stop command.
- Requires BMI088 backend with `ready=1`, `stable=1`, and `biasok=1`.
- Samples corrected `gyro_z` every test task cycle.
- Rejects the update if:
  - IMU becomes not ready,
  - instantaneous `abs(gyro_z) > 2.0 dps`,
  - final `abs(mean) > 0.25 dps`,
  - final standard deviation `> 0.25 dps`.
- Applies only RAM bias:
  - `gyro_z_bias += mean(gyro_z)`
  - `gyro_z_nominal_bias += mean(gyro_z_nominal)`
- Does not save to flash.
- Does not change INT3 / data synchronization.

Build and flash:

- `cmake --build build`: passed.
- `JLinkExe -CommandFile /tmp/jlink-flash-1000.jlink`: passed.

Command run after flashing and startup:

```sh
imubias,60
```

Result:

```text
imubias,done,applied=1,count=1201,mean=-0.004553,std=0.074773,max=0.243866,old_bias=-0.046051,new_bias=-0.050604,old_nominal_bias=-0.046051,new_nominal_bias=-0.050604
```

Then ran:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 180 --period-ms 200 --json
```

Result after `imubias,60`:

| Duration | Samples | Stable/bias samples | Yaw drift | Endpoint drift rate | Fit drift rate | gyro_z mean | gyro_z max abs | gyro_z bias |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 181.600 s | 909 | 909 | -0.156 deg | -0.000859 dps | -0.000910 dps | +0.001836 dps | 0.255 dps | -0.051 dps |

Comparison:

- Before reset/refine: about `-1.16..-1.29 deg / 180 s`.
- After `imubias,60`: `-0.156 deg / 181.6 s`.

Conclusion:

- Static yaw drift is now inside the provisional target of
  `<0.3..0.5 deg / 180 s`.
- The main remaining work before vehicle yaw tuning is dynamic rotation testing:
  positive and negative `360/720 deg` turns using the nominal `yawn` field first.

## Conservative Branch Plan

Branch: `feature/yaw-conservative`

Purpose:

- Keep the verified `imubias,60` static baseline.
- Add low-risk yaw hardening for vehicle tests.
- Avoid Kalman, encoder correction, INT3, and Bosch data sync in this branch.

Implemented additions:

- New IMU fault flags:
  - `APP_IMU_FAULT_GYRO_SPIKE`
  - `APP_IMU_FAULT_DT_INVALID`
- `sensor_task` now tracks:
  - `gyro_z_filt`: light IIR yaw-rate observation, `alpha=0.30`
  - `gyro_z_delta`: sample-to-sample corrected gyro_z change
- `sensor_task` flags:
  - `abs(gyro_z) > 450 dps` as saturated
  - `abs(gyro_z_delta) > 150 dps` as spike
  - `dt_us == 0` or `dt_us > 50 ms` as invalid dt
- Yaw integration still uses corrected `gyro_z`.
- Yaw controller rate feed-forward now uses `gyro_z_filt`.
- BMI088 `imu:` log includes:
  - `gzf`
  - `dgz`
  - `imuf`
- Main BMI088 yaw tuning parameters are centralized in `sensor_task.c`:
  - `SENSOR_TASK_BMI088_GYRO_Z_SIGN`
  - `SENSOR_TASK_BMI088_GYRO_SENS_OVERRIDE`
  - `SENSOR_TASK_GYRO_Z_FILTER_ALPHA`
  - `SENSOR_TASK_GYRO_Z_SPIKE_DPS`

Build:

```sh
cmake --build build
```

Result: passed.

Still intentionally not implemented in this branch:

- Static online bias learning.
- Encoder yaw-rate correction.
- Two-state yaw Kalman.
- INT3 timestamping.

## Assisted Estimator Branch Plan

Branch: `feature/yaw-assisted-estimator`

Purpose:

- Start from `feature/yaw-conservative`.
- Add a small yaw-only estimator for experiments after the conservative branch is
  proven on the car.
- Keep the algorithm focused on yaw; do not add roll/pitch/quaternion fusion.

Implemented additions:

- Added `Control/yaw_estimator.c/.h`.
- Estimator state:
  - `yaw_deg`
  - `bias_z_dps`
  - `yaw_rate_dps`
  - `confidence`
  - 2x2 covariance terms
- Prediction:
  - `yaw += (gyro_z_scaled - bias_z) * dt`
  - `bias_z` is modeled as slowly varying.
- Static observation:
  - when the car is confidently still, observe `gyro_z_scaled - bias_z = 0`.
- `sensor_task` assisted stillness gate:
  - stop or zero command,
  - left/right encoder speed near zero,
  - `abs(gyro_z) <= 0.25 dps`,
  - accel norm near 1g,
  - static gyro window std <= `0.12 dps`,
  - continuous stillness >= `1200 ms`.
- Automatic estimator bias learning:
  - enabled only after the stillness gate passes,
  - updates the estimator's internal `bias_z_dps` through the static-rate
    observation,
  - does not modify the driver RAM bias by default,
  - no flash writes.
- Manual driver RAM bias refinement remains `imubias,<sec>`.
- Feedback additions:
  - `yaw_est_deg`
  - `yaw_confidence`
  - `yaw_bias_est_dps`
  - `yaw_stationary`
- In this branch, `feedback.yaw_deg` is the estimator yaw; `yaw_raw_deg`
  remains the underlying BMI088 gyro integral for comparison.
- BMI088 `imu:` log includes:
  - `ye`
  - `yc`
  - `yb`
  - `ys`

Build:

```sh
cmake --build build
```

Result: passed after changing the Control source glob to `CONFIGURE_DEPENDS` so
the new estimator source is picked up by CMake.

Still intentionally not implemented:

- Encoder yaw-rate observation in the Kalman update.
- Known-angle action correction.
- INT3 timestamping.
- Automatic driver-bias mutation during normal operation. This is deliberately
  off by default so it does not compete with manual `imubias,<sec>`.

## Assisted Estimator Static Validation

Firmware:

- Branch: `feature/yaw-assisted-estimator`
- Commit: `8f5bd88`
- Flashed with `JLinkExe -CommandFile /tmp/jlink-flash-1000.jlink`
- J-Link VTref during flash: `3.320 V`

Manual refinement after reset:

```text
imubias,done,applied=1,count=1201,mean=-0.003591,std=0.076038,max=0.238800,old_bias=-0.051117,new_bias=-0.054708,old_nominal_bias=-0.051117,new_nominal_bias=-0.054708
```

Static drift command:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyUSB0 --duration 180 --period-ms 200 --json
```

Result:

| Duration | Samples | Stable/bias samples | Yaw drift | Endpoint drift rate | Fit drift rate | gyro_z mean | gyro_z max abs | gyro_z bias |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 181.800 s | 910 | 910 | -0.021 deg | -0.000116 dps | -0.000133 dps | +0.005185 dps | 0.238 dps | -0.055 dps |

Notes:

- `yaw_deg` in this branch is estimator yaw.
- `yaw_raw_deg` remains the underlying BMI088 gyro integral for comparison.
- The result is better than the baseline `imubias,60` static test
  (`-0.156 deg / 181.6 s`), but this branch still needs dynamic testing before
  it should be trusted for closed-loop turns.
- Dynamic tests are intentionally left for manual vehicle handling:
  positive/negative `360 deg` and `720 deg` at low speed first.
