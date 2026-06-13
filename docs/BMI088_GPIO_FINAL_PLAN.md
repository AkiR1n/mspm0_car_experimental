# BMI088 GPIO Final Plan

Source basis:

- `天猛星MSPM0G3507开发板引脚图.pdf`
- Current project SysConfig: `SysConfig/mspm0-school-2026.syscfg`
- Current motor HAL assumption: all motor direction GPIOs share `GPIO_MOTOR_PORT`

## Constraints

- `PA2`/`PA3`/`PA4`/`PA5`/`PA6` are not exposed on this board, so do not use the earlier `SPI0 PA4/PA5/PA6` plan.
- Use the exposed `SPI1` pins on `PB7`/`PB8`/`PB9` for BMI088.
- The onboard W25Q128 Flash is physically connected to the same SPI1 bus:
  - `PB6`: Flash CS
  - `PB7`: SPI1 MISO/POCI
  - `PB8`: SPI1 MOSI/PICO
  - `PB9`: SPI1 SCLK
- The project does not use the onboard Flash, but `PB6` must still be kept high as `FLASH_CS` to prevent the Flash from being selected.
- Keep all four motor direction pins on GPIOB so current `motor_hal.c` can keep using one `GPIO_MOTOR_PORT`.

## BMI088 Wiring

| BMI088 pin | MSPM0G3507 pin | SysConfig name | Notes |
|---|---:|---|---|
| `VCC` | `3V3` | - | Confirm BMI088 module supports 3.3 V |
| `GN` / `GND` | `GND` | - | Common ground |
| `MISO` | `PB7 / SPI1_POCI` | `SPI_BMI088_POCI` | Shared SPI1 MISO |
| `MOSI` | `PB8 / SPI1_PICO` | `SPI_BMI088_PICO` | Shared SPI1 MOSI |
| `SCLK` | `PB9 / SPI1_SCLK` | `SPI_BMI088_SCLK` | Shared SPI1 clock |
| `CSB1` | `PB10 / GPIO output` | `BMI088_ACC_CS` | Default high |
| `CSB2` | `PB13 / GPIO output` | `BMI088_GYRO_CS` | Default high |
| `INT1` | `PA27 / GPIO input` | `BMI088_INT1` | Optional; Phase 0 can leave unconfigured |
| `INT3` | `PB26 / GPIO input` | `BMI088_INT3` | Optional; Phase 0 can leave unconfigured |

## SPI SysConfig Target

| Item | Value |
|---|---|
| Peripheral | `SPI1` |
| Suggested name | `SPI_BMI088` |
| Role | Controller |
| Protocol | Motorola SPI |
| Mode | Mode 3, CPOL = 1, CPHA = 1 |
| Frame size | 8 bit |
| Bit order | MSB first |
| Initial bit rate | 1 MHz |
| Hardware CS | Disabled / unused |
| CS control | Manual GPIO: `BMI088_ACC_CS`, `BMI088_GYRO_CS` |

## Motor Direction Pin Migration

Keep the SysConfig GPIO group name `GPIO_MOTOR` and keep the associated pin names unchanged. Only change the assigned pins:

| Motor direction signal | Current pin | Final pin | Notes |
|---|---:|---:|---|
| `PIN_AIN1` | `PB9` | `PB0` | Frees SPI1 SCLK |
| `PIN_AIN2` | `PB10` | `PB1` | Frees BMI088 CS candidate |
| `PIN_BIN1` | `PB7` | `PB23` | Frees SPI1 MISO |
| `PIN_BIN2` | `PB6` | `PB24` | Frees Flash CS |

PWM pins stay unchanged:

| PWM signal | Pin |
|---|---:|
| `PWM_MOTOR_C0` | `PB14` |
| `PWM_MOTOR_C1` | `PA7` |

Encoder pins stay unchanged:

| Encoder signal | Pin |
|---|---:|
| `PIN_A1` | `PB11` |
| `PIN_A2` | `PB4` |
| `PIN_B1` | `PB12` |
| `PIN_B2` | `PB5` |

## Additional GPIO

| Signal | Pin | Direction | Initial state | Notes |
|---|---:|---|---|---|
| `FLASH_CS` | `PB6` | Output | High | Keeps onboard W25Q128 deselected |
| `BMI088_ACC_CS` | `PB10` | Output | High | BMI088 accel chip select |
| `BMI088_GYRO_CS` | `PB13` | Output | High | BMI088 gyro chip select |

## Implementation Notes

- Modify only `.syscfg` through CCS Theia / SysConfig.
- Do not hand-edit `SysConfig/ti_msp_dl_config.c` or `SysConfig/ti_msp_dl_config.h`.
- After saving `.syscfg`, let CCS Theia regenerate `ti_msp_dl_config.*`.
- Because motor direction wiring changes, verify left/right wheel direction on hardware after regeneration. If a wheel direction is inverted, either swap that motor's `IN1`/`IN2` wiring or adjust the existing software direction sign.
