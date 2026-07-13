# BMI088 Final Hybrid Implementation

## Selected architecture

The final BMI088 path combines:

- Bosch BMI08x SensorAPI and the G356-style observable sample contract.
- Gyro INT3 data-ready acquisition at 400 Hz with an IRQ microsecond timestamp.
- x-io Fusion v1.3.0 as the default six-axis attitude backend.
- A vehicle-gated zero-rate constraint for stationary bias learning and yaw hold.
- A compile-time legacy quaternion/yaw-estimator fallback.

BMI088 has no absolute yaw observation. The final yaw is a short-term relative
heading and still needs an external reference for long-duration absolute
heading.

## Sensor and calibration configuration

| Setting | Value |
| --- | --- |
| SPI | mode 3, 4 MHz |
| Gyro | 400 Hz, 47 Hz bandwidth, +/-500 dps |
| Accel | 400 Hz, normal bandwidth, +/-6 g |
| Nominal gyro conversion | 65.536 LSB/dps |
| Z scale | 0.9882550 |
| Equivalent Z sensitivity | about 66.3149 LSB/dps |
| Startup warmup | 1000 ms |
| Startup bias window | 5000 ms |
| Startup gyro stddev limit | 0.15 dps on every axis |

The old sensitivity override remains available only for compatibility. New
calibration uses an explicit multiplicative `gyro_scale[2]` after the nominal
conversion. Startup calibration failure resets the calibration window and
keeps IMU-dependent control not-ready; no fixed fallback bias is accepted.

## Yaw outputs

- `y`: final continuous control yaw, including the stationary heading offset.
- `yf`: raw continuous Fusion yaw before stationary hold.
- `yi`: direct integration after scale and bias correction.
- `yn`: direct integration using nominal scale, for dynamic calibration.
- `ho`: stationary heading offset applied to `yf`.

The final wrapped control yaw is `wrap(yf + ho)`. Fusion's internal quaternion
is not rewritten by stationary hold.

## Stationary constraint

Stationary state requires all of the following for 1.5 seconds:

- stop or zero chassis command;
- both measured wheel speeds within 0.015 m/s;
- corrected gyro Z within 0.35 dps;
- corrected three-axis gyro norm within 0.50 dps;
- acceleration norm within the configured gravity window;
- gyro Z standard deviation within 0.12 dps.

While stationary, Z bias follows the measured residual with a 20-second time
constant and a bounded per-sample step. The heading offset is adjusted to keep
the published yaw continuous and fixed. Any motion immediately freezes bias
and heading-offset updates.

The `imucal` stream reports `ys` for active stationary heading hold and `sr`
for the latched rejection reason. `sr` bits are command `0x01`, encoder speed
`0x02`, gyro Z `0x04`, gyro norm `0x08`, acceleration norm `0x10`, and gyro
window variance `0x20`. The latch clears after the 1.5-second stationary gate
passes again.

After stationary hold is active, command, encoder, acceleration, or obvious
gyro motion releases it immediately. A low-amplitude gyro-only threshold
crossing must persist for 25 ms; this rejects isolated noise-tail samples
without weakening the strict 1.5-second stationary-entry test. Bias learning
is paused during this grace interval.

## Backend builds

Hardware-validation Fusion build:

```sh
cmake -S . -B build-final-fusion -GNinja -DCMAKE_BUILD_TYPE=Debug \
  -DBMI088_ATTITUDE_BACKEND=FUSION
cmake --build build-final-fusion
```

Legacy fallback:

```sh
cmake -S . -B build-final-legacy -GNinja -DCMAKE_BUILD_TYPE=Debug \
  -DBMI088_ATTITUDE_BACKEND=LEGACY
cmake --build build-final-legacy
```

Production images should use `MinSizeRel` on the 128 KiB MSPM0G3507:

```sh
cmake -S . -B build-final-fusion-minsize -GNinja \
  -DCMAKE_BUILD_TYPE=MinSizeRel -DBMI088_ATTITUDE_BACKEND=FUSION
cmake --build build-final-fusion-minsize
```

The measured MinSizeRel footprints are 116160 bytes Flash for Fusion (88.62%)
and 106320 bytes for Legacy (81.12%), with 22952 bytes linked SRAM for either
backend. The larger OLED task reserves an additional 256 bytes from the
FreeRTOS heap at runtime.
The speed-optimised `Release` configuration must not be used for Fusion: GCC
inlining expands it beyond the 128 KiB Flash region by 4472 bytes. The board
currently retains the hardware-validated Debug Fusion image; changing build
type requires a separate runtime regression before deployment.

## Dynamic calibration

Use the QGimbal speed profile without resetting between runs:

```sh
python3 tools/qgimbal_bmi088_auto_calibration.py \
  --turns 4 --speeds 5,10,20
```

The joint robust fit is:

```text
reference_deg = scale_z * nominal_integral_deg
              + bias_correction_dps * duration_s
```

`session.json` records the fitted scale, equivalent sensitivity, residual
bias, direction mismatch, robust weights, RMSE, and maximum residual.

Existing sessions can be re-fitted without connecting hardware:

```sh
python3 tools/qgimbal_bmi088_auto_calibration.py \
  --fit-session logs/qgimbal_bmi088_cal/20260710_203907 \
  --fit-session logs/qgimbal_bmi088_cal/20260710_205201 \
  --fit-session logs/qgimbal_bmi088_cal/20260710_210415
```

The pooled 17-run historical fit gave `scale_z=0.9855385`, effective
sensitivity `66.4977 LSB/dps`, direction mismatch `0.0071%`, and RMSE `0.406
degree`. A later independent six-run, four-turn matrix at 5/10/20 rpm produced
`scale_z=0.9891279`, effective sensitivity `66.2563 LSB/dps`, direction
mismatch `0.0285%`, RMSE `0.362 degree`, and maximum four-turn residual `0.673
degree`. A first post-flash six-run regression reduced the old 5--6 degree
four-turn error to 0.25--1.75 degrees and refined the fit to
`scale_z=0.9882550`, effective sensitivity `66.3149 LSB/dps`, direction
mismatch `0.0148%`, RMSE `0.433 degree`, and maximum fitted residual `0.769
degree`. This second small correction is the deployed value and is verified by
an independent post-flash direction-pair test below.

## Hardware acceptance gates

1. Three 180-second static tests with raw Fusion and direct-integration drift
   reported separately from held yaw.
2. Zero post-initialisation DRDY loss, timeout, read error, acquisition
   overrun, UART drop, and OLED write error. Notifications generated during
   blocking sensor setup are discarded before the acquisition baseline.
3. Positive and negative 1440-degree runs at 5, 10, and 20 rpm.
4. Direction mismatch below 0.2%, 360-degree mean absolute error below 0.5
   degree, and 720-degree error below 1.0 degree.
5. Repeat dynamic checks at a fixed small roll/pitch tilt.
6. Repeat timing and fault checks with all vehicle tasks enabled.

## Current bench result

The Fusion build was flashed and exercised with all normal vehicle tasks
enabled. The 60-second stationary run in
`logs/final_hybrid_static_hysteresis_60s.log` produced:

- 303/303 stationary samples and zero final-yaw drift;
- raw Fusion drift of -0.0079 degree and direct-integral drift of -0.0136
  degree, both retained independently from held yaw;
- 2524.91 us mean sample interval, 2499..2538 us range;
- zero loss, timeout, read-error, and overrun delta.

After correcting the startup acquisition baseline, the 20-second run in
`logs/final_hybrid_startup_counter_20s.log` had absolute `lost`, `timeout`,
`read_error`, and `overrun` counters of zero from its first sample through its
last. UART0/1 overflow, UART0 TX drop, and OLED I2C errors were also zero. CPU
idle time was about 71%, and no task stack overflow occurred.

The QGimbal multi-speed bidirectional matrix is complete. Long-duration
absolute yaw still requires an external heading observation because BMI088 is
a six-axis IMU.

The three independent-reset 180-second repeats were subsequently completed:

| Run | Startup stddev XYZ (dps) | Held yaw delta | Raw Fusion delta | Direct integral delta | Link errors |
| --- | --- | ---: | ---: | ---: | --- |
| 1 | 0.0786 / 0.1117 / 0.0755 | -0.0010 deg | -0.0734 deg | -0.0940 deg | 0 |
| 2 | 0.0801 / 0.1192 / 0.0754 | 0.0000 deg | -0.0227 deg | +0.0278 deg | 0 |
| 3 | 0.0753 / 0.1191 / 0.0755 | -0.0414 deg | +0.0461 deg | +0.0380 deg | 0 |

Run 3 contained two sustained gyro-gate release intervals around 57 and 66
seconds. The heading changed only while the stationary constraint was
correctly released; this is intentionally preserved because the system cannot
distinguish a physical external rotation from a genuine gyro-indicated
rotation using a six-axis IMU alone. UART overflow, UART TX drop, OLED I2C
errors, and task stack overflows remained zero after the long runs.

The final dynamic evidence is:

- pre-update six-run nominal fit:
  `logs/qgimbal_bmi088_cal/20260713_120702` and
  `logs/qgimbal_bmi088_cal/20260713_121038`;
- first post-flash 5/10/20 rpm six-run regression:
  `logs/qgimbal_bmi088_cal/20260713_145522`;
- final independent 10 rpm direction-pair verification:
  `logs/qgimbal_bmi088_cal/20260713_150151`.

With the frozen `scale_z=0.9882550`, the independent four-turn errors were
`+0.566` and `+0.872` degree. This corresponds to about `0.180 degree` mean
absolute error per 360 degrees and `0.283/0.436 degree` per 720 degrees. The
direction mismatch was `0.102%`, all acquisition counter deltas were zero,
and the verification fit (`0.9881955`) differed from the frozen scale by only
about 60 ppm. QGimbal ended disabled at 0 rpm. UART0/1 overflow, UART0 TX
drop, and OLED I2C errors remained zero; CPU idle was 69.8% and no task stack
overflow occurred.

The automatic calibration tool now requires explicit auto-start flags, exits
disabled on completion or failure, persists failure status, debounces isolated
speed-feedback spikes while retaining a hard overspeed stop, and detects a
three-second in-motion stall. Four-turn tests still require physically free
cable travel; software protection cannot replace cable management.

## Final reconnect regression

After reconnecting both USB links, the Debug Fusion image was verified against
the board with J-Link. Flash contents already matched the selected ELF, so the
board was reset without an erase/rewrite.

The post-reset 60-second static run in
`logs/final_hybrid_reconnect_static_60s.log` produced:

- final held-yaw drift `-0.0034 degree` over `60.65 seconds`;
- raw Fusion and direct-integral drift `+0.0590/+0.0596 degree`;
- `2501..2541 us` sample interval and `578 us` maximum published age;
- zero lost samples, DRDY timeouts, read errors, and acquisition overruns;
- unchanged `scale_z=0.9882550` and no startup-bias retry.

The independent 10 rpm bidirectional four-turn run is stored in
`logs/qgimbal_bmi088_cal/20260713_152140`. Its endpoint errors were `+2.022`
and `+0.533 degree`, equivalent to `0.319 degree` mean absolute error per 360
degrees. Direction mismatch was `0.175%` and all acquisition counter deltas
were zero. The larger endpoint is also limited by the QGimbal feedback angle
quantisation of about `1.146 degree` per count.

A robust pooled fit across the latest 10 completed runs from sessions
`20260713_145522`, `20260713_150151`, and `20260713_152140` produced
`scale_z=0.9882965`, effective sensitivity `66.3121 LSB/dps`, and direction
mismatch `0.0642%`. This is only about 42 ppm from the frozen
`scale_z=0.9882550`, so the deployed scale remains unchanged. QGimbal was
confirmed disabled at 0 rpm after the test.

The remaining vehicle-specific validation is a fixed small roll/pitch tilt
repeat and the staged low-speed on-car flow. Those checks should validate the
mechanical installation and controller signs; they are not reasons to retune
the already converged gyro scale.

After the calibration-mode cleanup and OLED stack increase, a final 20-second
run in `logs/final_hybrid_post_cleanup_static_20s.log` held yaw exactly, kept
all 200 samples stationary, and again reported zero acquisition errors. UART0
and UART1 overflow, UART0 TX drop, and OLED I2C error counters were all zero.
CPU idle was `70.8%`; the OLED stack allocation was increased from 384 to 448
words because the previous measured high-water reserve was only 40 words. The
final flashed image raised the measured OLED reserve to 104 words; its
10-second run in `logs/final_hybrid_final_image_static_10s.log` again held yaw
exactly and reported zero acquisition, UART, and OLED errors.
