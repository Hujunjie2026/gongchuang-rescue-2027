cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Firmware)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# 我方源码（按 README 第 2 节分层：app 任务 / bsp 对 HAL 的薄封装 / devices 器件驱动 / protocol 纯逻辑）
set(FW_USER_SOURCES
    app/app.c
    app/cli_task.c
    app/archive_clock.c
    app/run_archive_cmd.c
    app/tf_archive.c
    app/dts_task.c
    app/heartbeat.c
    app/i2c_cmd.c
    app/nrf_cmd.c
    app/nrf_diag.c
    app/params.c
    app/route_test.c
    app/route_runner.c
    app/run_store.c
    app/sample_log.c
    app/safety_task.c
    app/selftest.c
    app/sensor_cmd.c
    app/sensors.c
    app/sys_cmd.c
    app/telemetry.c
    app/uart_loop.c
    app/vision_link.c
    bsp/exti_cb.c
    bsp/i2c_bus.c
    bsp/log.c
    bsp/spi1.c
    bsp/sysboot.c
    bsp/time_us.c
    bsp/uart_cb.c
    bsp/uart_port.c
    bsp/uart_rx.c
    bsp/uart_tx.c
    devices/battery.c
    devices/battery_calc.c
    devices/bmi323.c
    devices/bmi323_calc.c
    devices/dts_rear.c
    devices/dts_uart.c
    devices/encoder.c
    devices/encoder_calc.c
    devices/hwt101.c
    devices/motor.c
    devices/motor_calc.c
    devices/nrf24.c
    devices/sen0628.c
    devices/sen0628_calc.c
    devices/w25q16.c
    protocol/cli.c
    protocol/crc16.c
    protocol/line_asm.c
    protocol/loop_pkt.c
    protocol/maix_link.c
    protocol/maix_msg.c
    protocol/nrf_msg.c
    protocol/hwt101_parse.c
    protocol/param_blob.c
    protocol/time_sync.c
    estimation/run_stats.c
    safety/match_lock.c
    safety/wdg_monitor.c
    control/speed_pi.c
    control/route_control.c
    control/field5.c
    control/route_feedback.c
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    ${FW_USER_SOURCES}
    Middlewares/Third_Party/FatFs/src/ff.c
    bsp/tf_disk.c
)

# 我方源码比 CubeMX 生成代码多开 -Wextra（未用参数、有无符号比较等），生成代码保持原样不受影响
set_source_files_properties(${FW_USER_SOURCES} PROPERTIES COMPILE_OPTIONS "-Wextra")

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Middlewares/Third_Party/FatFs/src
    app
    bsp
    devices
    protocol
    safety
    estimation
    control
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# 编译后额外生成 Firmware.hex（串口 Bootloader 烧录用，见 README 第 7 节）和 Firmware.bin，
# 与 Firmware.elf 放在同一目录（build/Debug 或 build/Release）
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_PROJECT_NAME}.bin
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex and ${CMAKE_PROJECT_NAME}.bin"
)
