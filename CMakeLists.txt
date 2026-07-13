cmake_minimum_required(VERSION 3.30)
include(mspm0g350x_base.cmake)

project(mspm0_school_2026 C CXX ASM)

include_directories(
    ./Includes
    ./Sources
    ./Sources/tasks
    ./FreeRTOS/include
    ./FreeRTOS/portable/GCC/ARM_CM0/
    ./Control
    ./Drivers/Hal
    ./Drivers/Devices
    ./Drivers/MSPM0
    ./Drivers/LineTracker
    ./Drivers/MPU6050
    ./Drivers/OLED_Hardware_I2C
    ./third_party/bmi08x
    ./third_party/Fusion
)

set(BMI088_ATTITUDE_BACKEND "FUSION" CACHE STRING
    "BMI088 attitude backend: FUSION or LEGACY")
set_property(CACHE BMI088_ATTITUDE_BACKEND PROPERTY STRINGS FUSION LEGACY)

if (BMI088_ATTITUDE_BACKEND STREQUAL "FUSION")
    set(BMI088_ATTITUDE_USE_XIO_FUSION 1)
elseif (BMI088_ATTITUDE_BACKEND STREQUAL "LEGACY")
    set(BMI088_ATTITUDE_USE_XIO_FUSION 0)
else()
    message(FATAL_ERROR
        "BMI088_ATTITUDE_BACKEND must be FUSION or LEGACY, got '${BMI088_ATTITUDE_BACKEND}'")
endif()

set(APP_SOURCES
    ./Sources/main.c
    ./Sources/sysmem.c
    ./Sources/runtime_stats.c
    ./Sources/uart_rx.c
    ./Sources/uart_printf.c
    ./Sources/bt_uart.c
    ./Sources/app_state.c
    ./Sources/signal_driver.c
    ./Sources/chassis_system.c
    ./Sources/tasks/sensor_task.c
    ./Sources/tasks/control_task.c
    ./Sources/tasks/main_task.c
    ./Sources/tasks/signal_task.c
    ./Sources/tasks/test_task.c
    ./Sources/tasks/oled_task.c
    ./Sources/tasks/bmi088_debug_task.c
    ./Sources/tasks/hwt101_debug_task.c
)
file(GLOB MSPM0_SUPPORT_SOURCES "./Drivers/MSPM0/*.c")
file(GLOB HAL_SOURCES "./Drivers/Hal/*.c")
file(GLOB DEVICE_SOURCES "./Drivers/Devices/*.c")
file(GLOB CONTROL_SOURCES CONFIGURE_DEPENDS "./Control/*.c")
set(LINE_SENSOR_SOURCES ./Drivers/LineTracker/linetracker.c)
file(GLOB MPU6050_SOURCES "./Drivers/MPU6050/*.c")
set(OLED_SOURCES ./Drivers/OLED_Hardware_I2C/oled_hardware_i2c.c)
set(BMI08X_SOURCES
    ./third_party/bmi08x/bmi08a.c
    ./third_party/bmi08x/bmi08g.c
    ./third_party/bmi08x/bmi08xa.c
)
set(FUSION_SOURCES
    ./third_party/Fusion/FusionAhrs.c
    ./third_party/Fusion/FusionBias.c
    ./third_party/Fusion/FusionCompass.c
)
set(IQMATH_MATHACL_LIB
    ${MSPM0_SDK_PATH}/source/ti/iqmath/lib/gcc/m0p/mathacl/mspm0g1x0x_g3x0x/iqmath.a
)
file(GLOB FREERTOS_C_SOURCES "./FreeRTOS/*.c")
file(GLOB FREERTOS_MEMMANG_C_SOURCES "./FreeRTOS/portable/MemMang/heap_4.c")
file(GLOB_RECURSE FREERTOS_PORTABLE_C_SOURCES "./FreeRTOS/portable/GCC/ARM_CM0/*.c")

add_executable(${CMAKE_PROJECT_NAME}.elf
    ${SYSCONFIG_SOURCES}
    ${MSPM0_SDK_SOURCES}
    ${MSPM0_STARTUP}
    ${FREERTOS_C_SOURCES}
    ${FREERTOS_PORTABLE_C_SOURCES}
    ${FREERTOS_MEMMANG_C_SOURCES}
    ${APP_SOURCES}
    ${MSPM0_SUPPORT_SOURCES}
    ${HAL_SOURCES}
    ${DEVICE_SOURCES}
    ${CONTROL_SOURCES}
    ${LINE_SENSOR_SOURCES}
    ${MPU6050_SOURCES}
    ${OLED_SOURCES}
    ${BMI08X_SOURCES}
    ${FUSION_SOURCES}
)

target_compile_definitions(${CMAKE_PROJECT_NAME}.elf PRIVATE
    BMI088_ATTITUDE_USE_XIO_FUSION=${BMI088_ATTITUDE_USE_XIO_FUSION}
)

if (EXISTS ${IQMATH_MATHACL_LIB})
    target_compile_definitions(${CMAKE_PROJECT_NAME}.elf PRIVATE YAW_MATHACL_USE_IQMATH=1)
    target_link_libraries(${CMAKE_PROJECT_NAME}.elf PRIVATE ${IQMATH_MATHACL_LIB})
endif()

# 库顺序很重要：libm 提供 atan2f/asinf；libnosys 提供 _sbrk/_close 等 syscall stub。
# 用 --start-group 容忍循环依赖。
target_link_libraries(${CMAKE_PROJECT_NAME}.elf PRIVATE
    -Wl,--start-group
    m
    c
    nosys
    gcc
    -Wl,--end-group
)

set(HEX_FILE ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex)
set(BIN_FILE ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin)

add_custom_command(
    OUTPUT ${HEX_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> ${HEX_FILE}
    DEPENDS ${CMAKE_PROJECT_NAME}.elf
    VERBATIM
)

add_custom_command(
    OUTPUT ${BIN_FILE}
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}.elf> ${BIN_FILE}
    DEPENDS ${CMAKE_PROJECT_NAME}.elf
    VERBATIM
)

add_custom_target(hex DEPENDS ${HEX_FILE})
add_custom_target(bin DEPENDS ${BIN_FILE})
