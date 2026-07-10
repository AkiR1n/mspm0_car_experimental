# BMI088 x-io Fusion Experiment

## Scope

Branch: `experiment/bmi088-xio-fusion`

This branch shares the timestamped 400 Hz BMI088 acquisition path with
`experiment/bmi088-g356-pipeline`, but replaces the active attitude/yaw path
with x-io Fusion v1.3.0. The previous `YawQuatEkf + YawEstimator` remains
available as a compile-time fallback.

Fusion is a six-axis attitude algorithm in this project. It improves
roll/pitch tracking and tilt compensation but has no magnetometer or other
absolute heading observation. It cannot remove long-term yaw drift caused by
gyro bias or scale error.

## Build Selection

Fusion is the branch default:

```sh
cmake -S . -B build-fusion -GNinja -DCMAKE_BUILD_TYPE=Debug \
  -DBMI088_ATTITUDE_BACKEND=FUSION
cmake --build build-fusion
```

Legacy fallback:

```sh
cmake -S . -B build-fusion-legacy -GNinja -DCMAKE_BUILD_TYPE=Debug \
  -DBMI088_ATTITUDE_BACKEND=LEGACY
cmake --build build-fusion-legacy
```

## Fusion Configuration

```text
convention=Nwu
sampleRate=400 Hz
gain=0.25
gyroscopeRange=500 dps
accelerationRejection=10 degrees
magneticRejection=0
recoveryTriggerPeriod=2000 samples
```

Each update uses the actual DRDY timestamp delta through
`FusionAhrsSetSamplePeriod`. Gyroscope input is calibrated dps. Accelerometer
input is converted from m/s^2 to g. Quaternion updates run at 400 Hz; Euler
conversion, internal-state inspection, and continuous yaw unwrapping run only
at the 100 Hz publication boundary.

The adapter calls `FusionAhrsUpdate` with a zero magnetometer vector instead of
the convenience `FusionAhrsUpdateNoMagnetometer` wrapper. Upstream's wrapper
forces heading to zero on every startup sample, which discards the yaw history
and executes heading trigonometry at 400 Hz. A zero magnetometer vector keeps
the same six-axis correction without that startup behavior.

The existing startup bias calibration and vehicle-gated stationary detector
remain authoritative. `FusionBias` is vendored but not used because its default
stationary threshold can classify slow vehicle turns as stationary.

## Ready and Fault Semantics

Control sees `imu_ready=1` only when all conditions hold:

- BMI088 sample is valid and fresh
- startup gyro bias has been committed
- Fusion startup ramp has completed
- Fusion is not in angular-rate recovery
- the current acquisition window has no invalid dt, sequence gap, timeout,
  read error, or overrun

Fusion startup and recovery flags are logged. Acceleration rejection/recovery
does not directly invalidate yaw, but remains visible for vibration and dynamic
testing.

## Output Contract

- `yaw`: wrapped active Fusion yaw in degrees
- `yuw`: continuous unwrapped Fusion yaw in degrees
- `yaw_raw`: independent BMI088 gyro integration for comparison only
- `roll/pitch`: Fusion Euler output
- `alg=xio_fusion`: identifies the active algorithm
- `fusion=(s,ar,xr,ai,ae)`: startup, angular-rate recovery, acceleration
  recovery, accelerometer ignored, and acceleration error

Fusion yaw is never fed into `YawEstimator`, so there is no double integration.

## Build Evidence

Builds completed on 2026-07-10 without flashing:

```text
FUSION: FLASH=118400/131072 bytes (90.33%), SRAM=22048/32768 bytes (67.29%)
LEGACY: FLASH=108408/131072 bytes (82.71%), SRAM=22048/32768 bytes (67.29%)
```

These results prove compile/link fit only. Runtime deadline, stack headroom,
axis direction, and estimator quality still require bench testing.

## Comparison Gate

Use the same board position, gyro scale override, startup wait, UART period,
and manual angle reference for both branches.

1. Verify 400 Hz `dt`, sample age, and zero acquisition counters.
2. Run static 10/60/180 second drift tests with temperature logging.
3. Run positive and negative 360/720 degree turns at matched speed.
4. Repeat at slow and fast turn rates.
5. Repeat with a small fixed roll/pitch tilt to test yaw coupling.
6. Enable OLED and 50 ms UART logging and confirm no lost samples.
7. Confirm Fusion startup and forced DRDY failure both prevent closed-loop use.
8. Compare endpoint error, direction asymmetry, repeatability, task deadlines,
   and stack high-water marks before selecting a branch.

Do not perform high-speed closed-loop testing before these checks pass.
