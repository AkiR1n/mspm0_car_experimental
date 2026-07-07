# MSPM0 Car Experimental

MSPM0G3507 智能小车工程，当前主线面向 2026 校赛调试，题目流程基于 2024 电赛 H 题。工程运行在 FreeRTOS 上，主控制链路为：

```text
BMI088 yaw / gyro_z
+ encoder wheel speed
+ 7-channel line sensor
+ differential-drive wheel PID
+ challenge state machine
```

当前 `main` 是实车调试主线，已合入 BMI088 yaw 优化、MathACL yaw 计算路径、Q1-Q4 赛题流程和按键角度测试入口。

## Current Status

- MCU: `MSPM0G3507`
- RTOS: `FreeRTOS`
- Main IMU backend: `BMI088`
- Fallback IMU backend kept in code: `HWT101 / WIT UART`
- Primary build target: `mspm0_school_2026.elf`
- Current branch policy: `main` is the practical integration branch; topic branches are kept for traceability.

Recent mainline focus:

- BMI088 SPI1 backend with Bosch BMI08x SensorAPI
- BMI088 yaw scale override: `66.35f`
- startup gyro bias quality gate
- fallback gyro Z bias for failed startup calibration
- yaw estimator + quaternion yaw-rate projection
- MathACL / IQmath sqrt path when SDK library is present
- key-driven angle test mode for 180/360 degree yaw validation

## Repository Layout

```text
Control/              PID, wheel, chassis, line, yaw estimator/control
Drivers/              MSPM0 HAL, devices, BMI088, HWT101, OLED, line tracker
Sources/              app_state, system init, FreeRTOS tasks, UART helpers
SysConfig/            TI SysConfig project and generated MSPM0 config
third_party/bmi08x    Bosch BMI08x SensorAPI sources
tools/                Serial monitor, drift test, calibration and probe tools
docs/                 Wiring plans, validation logs, tuning notes and reports
archive/legacy/       Historical code kept for reference only
```

## Runtime Tasks

The active application is split into these FreeRTOS tasks:

| Task | Role |
|---|---|
| `sensor_task` | Reads BMI088, encoders, line sensors; publishes `chassis_feedback_t` |
| `control_task` | Runs wheel speed closed loop and applies motor outputs |
| `main_task` | Runs Q1-Q4 challenge state machine |
| `test_task` | Handles keys, UART commands, diagnostics and angle tests |
| `oled_task` | Shows current task/status, IMU state and yaw |
| `signal_task` | Handles buzzer / indicator signaling |

Shared runtime state is centralized in:

- `Sources/app_state.h`
- `Sources/app_state.c`

## Hardware Wiring

### BMI088

Current BMI088 wiring:

| BMI088 pin | MSPM0G3507 pin | Role |
|---|---:|---|
| `VCC` | `3V3` | Power |
| `GN` / `GND` | `GND` | Ground |
| `MISO` | `PB7` | `SPI1_POCI` |
| `MOSI` | `PB8` | `SPI1_PICO` |
| `SCLK` | `PB9` | `SPI1_SCLK` |
| `CSB1` | `PB10` | BMI088 accel CS |
| `CSB2` | `PB13` | BMI088 gyro CS |
| `INT1` | `PA27` | reserved / optional |
| `INT3` | `PB26` | reserved / optional gyro data-ready |

Notes:

- `PA2`/`PA3`/`PA4`/`PA5`/`PA6` are not exposed on this board and are not used.
- Onboard W25Q128 flash shares SPI1; the project keeps `PB6 / FLASH_CS` high.
- Current BMI088 SPI setting is SPI1, mode 3, manual CS, 4 MHz.

Full GPIO plan:

- [docs/BMI088_GPIO_FINAL_PLAN.md](docs/BMI088_GPIO_FINAL_PLAN.md)

### Motor / Encoder Summary

Motor direction pins were moved off SPI1:

| Signal | Pin |
|---|---:|
| `PIN_AIN1` | `PB0` |
| `PIN_AIN2` | `PB1` |
| `PIN_BIN1` | `PB23` |
| `PIN_BIN2` | `PB24` |
| `PWM_MOTOR_C0` | `PB14` |
| `PWM_MOTOR_C1` | `PA7` |

Encoder pins:

| Signal | Pin |
|---|---:|
| `PIN_A1` | `PB11` |
| `PIN_A2` | `PB4` |
| `PIN_B1` | `PB12` |
| `PIN_B2` | `PB5` |

## IMU / Yaw Design

BMI088 is a 6-axis IMU, so yaw has no absolute reference. The current implementation treats yaw as a short-to-medium duration gyro integration problem:

```text
gyro_z raw
 -> axis/sign/scale correction
 -> startup bias / fallback bias
 -> dt_us integration
 -> yaw estimator
 -> optional quaternion yaw-rate projection
 -> fault/status reporting
```

Current mainline constants are in `Sources/tasks/sensor_task.c`:

```c
#define SENSOR_TASK_BMI088_GYRO_Z_SIGN   (-1.0f)
#define SENSOR_TASK_BMI088_GYRO_SENS_OVERRIDE 66.35f
#define SENSOR_TASK_BMI088_GYRO_Z_BIAS_FALLBACK (-0.0550f)
#define SENSOR_TASK_BMI088_GYRO_Z_NOMINAL_BIAS_FALLBACK (-0.0558f)
```

Bias source is reported as:

```text
startup | manual | fall | auto | none
```

`fall` means fallback bias was used because startup bias quality was not trusted.

## Key Controls

The four onboard keys are handled in `test_task`.

| Key | Single click | Double click | Long press |
|---|---|---|---|
| `KEY1` | clockwise `180 deg` | counter-clockwise `180 deg` | clockwise `180 deg`, then counter-clockwise `180 deg` |
| `KEY2` | clockwise `360 deg` | counter-clockwise `360 deg` | clockwise `360 deg`, then counter-clockwise `360 deg` |
| `KEY3` | return to recorded yaw | return to recorded yaw | record current yaw |
| `KEY4` | start `Q2` | start `Q2` | start `Q2` |

Angle test behavior:

- uses continuous yaw accumulation, so `360 deg` is not wrapped to `0 deg`
- stop condition per step: yaw error `<= 3 deg` and `|gyro_z_filt| <= 8 dps` for `300 ms`
- timeout per step: `12 s`
- active mode name: `ANGLE`

If turn direction is reversed on hardware, adjust:

```c
#define MODE_ANGLE_HEADING_STEER_SIGN (-1.0f)
```

in `Sources/tasks/test_task.c`.

## UART Commands

Default debug port is usually `/dev/ttyACM0` through the board/J-Link CDC. UART1 / external adapter may appear as `/dev/ttyUSB0`.

Useful commands:

```text
status                 print current mode, yaw, IMU state and motor summary
imu,200                enable IMU-only log every 200 ms
bmi088,once            print one BMI088 diagnostic line
bmi088,500             enable BMI088 diagnostic log every 500 ms
imubias,60             run 60 s RAM-only gyro Z bias refinement
imubias,stop           cancel imubias
taskstat               print FreeRTOS task usage
uartstat               print UART overrun/drop counters
report,on / report,off enable or disable human status stream
stop                   stop motors and clear active challenge runtime
q1 / q2 / q3 / q4      select challenge
run                    run selected challenge
```

Example serial check:

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyACM0 --duration 30 --period-ms 200 --json
```

Expected healthy BMI088 fields:

```text
rdy=1 stb=1 biasok=1 imuf=0x00000000
```

## Build Environment

Recommended host:

- Linux
- `arm-none-eabi-gcc`
- CMake + Ninja
- TI MSPM0 SDK
- TI SysConfig CLI
- J-Link tools or TI DSLite

Paths currently assumed by the CMake/tooling setup:

| Component | Path |
|---|---|
| Arm GCC | `/usr/bin/arm-none-eabi-gcc` |
| MSPM0 SDK | `~/ti/mspm0_sdk_2_10_00_04/` |
| SysConfig CLI | `/opt/ccstudio/ccs/utils/sysconfig_1.26.0/sysconfig_cli.sh` |
| DSLite | `/opt/ccstudio/ccs/ccs_base/DebugServer/bin/DSLite` |

## Build

Configure:

```sh
cmake -S . -B build -GNinja \
  -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

Build ELF:

```sh
cmake --build build
```

Build HEX:

```sh
cmake --build build --target hex
```

Build BIN:

```sh
cmake --build build --target bin
```

Artifacts:

```text
build/mspm0_school_2026.elf
build/mspm0_school_2026.hex
build/mspm0_school_2026.bin
build/memory.map
```

## SysConfig Regeneration

After changing `SysConfig/mspm0-school-2026.syscfg`, regenerate with:

```sh
bash /opt/ccstudio/ccs/utils/sysconfig_1.26.0/sysconfig_cli.sh \
  --product ~/ti/mspm0_sdk_2_10_00_04/.metadata/product.json \
  --device MSPM0G3507 \
  --package "LQFP-64(PM)" \
  --compiler gcc \
  --script SysConfig/mspm0-school-2026.syscfg \
  --output SysConfig
```

Do not hand-edit generated `SysConfig/ti_msp_dl_config.c` or `SysConfig/ti_msp_dl_config.h` unless explicitly debugging generation output.

## Flashing

J-Link:

```sh
JLinkExe -CommandFile /tmp/jlink-flash-1000.jlink
```

TI DSLite:

```sh
/opt/ccstudio/ccs/ccs_base/DebugServer/bin/DSLite load \
  -c targetConfigs/MSPM0G3507.ccxml \
  -f build/mspm0_school_2026.elf
```

The project has also used J-Link reset scripts during testing:

```sh
JLinkExe -CommandFile /tmp/jlink-reset-run.jlink
```

## Validation Checklist

Before real closed-loop driving:

1. Power on with the car still.
2. Wait until OLED/serial shows IMU ready.
3. Confirm:

   ```text
   rdy=1 stb=1 biasok=1 imuf=0x00000000
   ```

4. If needed, run:

   ```text
   imubias,60
   ```

5. Check static yaw drift:

   ```sh
   python3 tools/measure_bmi088_drift.py --port /dev/ttyACM0 --duration 180 --period-ms 200 --json
   ```

6. Test angle mode with wheels lifted first:
   - `KEY1` 180-degree tests
   - `KEY2` 360-degree tests
   - `KEY3` record/return yaw

7. Only then test on the ground at low speed.

Stop conditions:

- IMU not ready
- `imuf != 0`
- yaw sign is reversed
- gyro spike/saturation
- motor output is abnormal
- angle test timeout

## Useful Tools

```sh
python3 tools/measure_bmi088_drift.py --port /dev/ttyACM0 --duration 60 --period-ms 200 --json
python3 tools/calibrate_bmi088_yaw_scale.py --angle 720 --duration 12
python3 tools/imu_monitor.py --port /dev/ttyACM0
python3 tools/vehicle_dashboard.py --port /dev/ttyACM0
```

Use `/dev/ttyUSB0` instead of `/dev/ttyACM0` when using the external USB-UART adapter.

## Important Documents

- [docs/BMI088_GPIO_FINAL_PLAN.md](docs/BMI088_GPIO_FINAL_PLAN.md)
- [docs/BMI088_OPTIMIZATION_PLAN.md](docs/BMI088_OPTIMIZATION_PLAN.md)
- [docs/BMI088_PHASE7_8_VALIDATION.md](docs/BMI088_PHASE7_8_VALIDATION.md)
- [docs/H_PROBLEM_PLAN.md](docs/H_PROBLEM_PLAN.md)
- [docs/CONTROL_CODE_SUMMARY.md](docs/CONTROL_CODE_SUMMARY.md)
- [docs/STAGE_SUMMARY.md](docs/STAGE_SUMMARY.md)
- [docs/report.md](docs/report.md)

## Git Notes

Useful historical branches/tags are kept for comparison:

- `feature/yaw-assisted-estimator`
- `feature/yaw-quat-ekf-experiment`
- `feature/yaw-quat-ekf-mathacl`
- `feature/2024-h-hwt101-integration`
- `feature/2024-h-bmi088-integration`
- `stable-q1-q4-20260521`

The repository intentionally keeps tuning branches because motor, line tracking and yaw behavior were validated incrementally on hardware.
