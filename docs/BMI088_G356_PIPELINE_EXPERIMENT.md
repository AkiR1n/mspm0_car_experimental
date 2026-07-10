# BMI088 G356-Style Pipeline Experiment

## Scope

Branch: `experiment/bmi088-g356-pipeline`

This experiment keeps the Bosch BMI08x SensorAPI and the existing
`YawQuatEkf + YawEstimator` path. The G356 repository is used only as a model
for a complete observable sample: raw counts, engineering units, temperature,
timing, validity, and transport status. G356 attitude output and protocol code
are not used because G356 performs fusion on its own module.

## Data Path

- BMI088 gyro and accel remain at 400 Hz, gyro range remains +/-500 dps.
- Gyro INT3 on PB26 is active-high push-pull data ready.
- The GPIO ISR records a microsecond timestamp and sequence, then wakes
  `sensor_task`; all SPI and attitude work remains in task context.
- BMI088 samples and attitude are updated at each DRDY edge.
- Encoder, line sensor, and control feedback are published every 10 ms.
- Temperature is read at 1 Hz.
- UART/OLED consume the published snapshot and cannot hold up acquisition.

PB26 shares the GPIOB interrupt vector with the encoders. The ISR dispatches
the encoder and BMI088 pin masks independently and clears only the source it
has handled.

## Sample Contract

The BMI088/IMU layers retain:

- raw accel and gyro counts
- calibrated accel in m/s^2 and gyro in dps
- DRDY timestamp, sequence, actual dt, and published sample age
- sample validity and read status
- temperature and temperature read status
- cumulative read, timeout, lost-sample, and acquisition-overrun counters

Transient acquisition faults are held until at least one 10 ms feedback
publication. The control layer therefore sees a sequence gap, stale sample,
DRDY timeout, read error, or overrun instead of silently reusing old IMU data.

## Legacy Rate Normalization

The previous estimator parameters were applied once per 10 ms call. At 400 Hz:

- yaw and bias process variance are scaled by actual dt
- static gyro measurement variance is scaled by sample period
- quaternion accel measurement variance and maximum correction are scaled to
  preserve the previous correction strength per second
- gyro display/control low-pass uses a time constant instead of a fixed alpha
- stationary hold time accumulates actual microseconds

The gyro scale override remains `66.35 LSB/dps`; this experiment does not mix a
new scale calibration with the acquisition change.

## Telemetry

The `imu:` line includes:

```text
backend yaw ye yc yb ys gz gzf dgz bias rdy stb biasok bias_src
seq dt age drdy lost dto rerr ov temp tv terr gzc imuf note
```

## Build Evidence

Clean build command:

```sh
cmake -S . -B build-g356 -GNinja -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build-g356
arm-none-eabi-size build-g356/mspm0_school_2026.elf
```

Build result on 2026-07-10:

```text
text=107448 data=528 bss=21504
FLASH=107976/131072 bytes (82.38%)
SRAM=22032/32768 bytes (67.24%)
```

This proves compilation and link fit only. The branch has not been flashed or
bench-validated yet.

## Hardware Validation Gate

1. Confirm `dt` clusters around 2500 us and `age < 7500 us`.
2. Confirm `lost=dto=rerr=ov=0` for a 180 s static run.
3. Record static yaw drift and temperature for 10, 60, and 180 s.
4. Record positive and negative 360/720 degree endpoint errors.
5. Repeat the same angle at slow and fast manual rotation rates.
6. Enable 50 ms UART logging and OLED together; counters must remain zero.
7. Disconnect or suppress INT3 and confirm `APP_IMU_FAULT_DRDY_TIMEOUT` stops
   IMU-dependent motion.

Do not use this branch for a high-speed closed-loop run before these checks.
