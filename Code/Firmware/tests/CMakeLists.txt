# 纯逻辑模块的电脑端单元测试（主机 gcc + Unity + ctest），不链接 HAL、不需要硬件。
# 用法见 Code/Firmware/README.md 第 3 节（在仓库根目录执行，需要主机 gcc）：
#   cmake -S Code/Firmware/tests -B Code/Firmware/build/tests -G Ninja -DCMAKE_C_COMPILER=gcc
#   cmake --build Code/Firmware/build/tests
#   ctest --test-dir Code/Firmware/build/tests --output-on-failure
cmake_minimum_required(VERSION 3.22)
project(firmware_tests C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

# 被测模块所在目录（Code/Firmware/）
set(FW_DIR ${CMAKE_CURRENT_SOURCE_DIR}/..)

# Unity 框架（ThrowTheSwitch v2.6.1，MIT 协议，见 vendor/unity/LICENSE.txt）
add_library(unity STATIC vendor/unity/unity.c)
# 差速仿真的位姿为 double，框架和测试调用方须用相同精度。
target_compile_definitions(unity PUBLIC UNITY_INCLUDE_DOUBLE)
target_include_directories(unity PUBLIC vendor/unity)

enable_testing()

# 注册一个测试可执行文件：名字、测试源文件、被测源文件
function(fw_add_test name)
    add_executable(${name} ${ARGN})
    target_include_directories(${name} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR} ${FW_DIR}/protocol ${FW_DIR}/devices ${FW_DIR}/safety ${FW_DIR}/estimation ${FW_DIR}/control)
    # 测试代码和被测代码都开全警告，并把警告当错误，保证纯逻辑模块在主机上也干净
    target_compile_options(${name} PRIVATE -Wall -Wextra -Werror)
    # 金标准测试向量目录（C 与 Python 实现共用），测试运行时按这个绝对路径打开文件
    target_compile_definitions(${name} PRIVATE VECTORS_DIR="${FW_DIR}/protocol/vectors")
    target_link_libraries(${name} PRIVATE unity)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

fw_add_test(test_dts_uart test_dts_uart.c ${FW_DIR}/devices/dts_uart.c)
fw_add_test(test_tf_disk test_tf_disk.c ${FW_DIR}/bsp/tf_disk.c)
fw_add_test(test_tf_archive test_tf_archive.c tf_volume_host.c ${FW_DIR}/app/tf_archive.c
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src/ff.c)
target_compile_definitions(test_tf_archive PRIVATE TF_SEGMENT_FRAMES=4)
target_link_options(test_tf_archive PRIVATE "-Wl,--wrap=disk_status" "-Wl,--wrap=disk_read")
target_include_directories(test_tf_archive PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src)
fw_add_test(test_tf_recording_span test_tf_recording_span.c tf_volume_host.c
    ${FW_DIR}/app/tf_archive.c ${FW_DIR}/Middlewares/Third_Party/FatFs/src/ff.c)
target_include_directories(test_tf_recording_span PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src)
target_compile_definitions(test_tf_recording_span PRIVATE TF_SEGMENT_FRAMES=32768)
target_sources(test_tf_disk PRIVATE ${FW_DIR}/app/tf_archive.c ${FW_DIR}/Middlewares/Third_Party/FatFs/src/ff.c)
target_include_directories(test_tf_disk PRIVATE tf_disk_host ${FW_DIR}/app ${FW_DIR}/bsp
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src)
fw_add_test(test_uart_rx test_uart_rx.c ${FW_DIR}/bsp/uart_rx.c ${FW_DIR}/bsp/uart_port.c
    ${FW_DIR}/protocol/hwt101_parse.c)
target_include_directories(test_uart_rx PRIVATE uart_rx_host ${FW_DIR}/bsp)
fw_add_test(test_dts_rear test_dts_rear.c ${FW_DIR}/devices/dts_rear.c)
target_include_directories(test_dts_rear PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/dts_rear_hal ${FW_DIR}/bsp)

fw_add_test(test_cli test_cli.c ${FW_DIR}/protocol/cli.c)
fw_add_test(test_archive_clock test_archive_clock.c ${FW_DIR}/bsp/time_us.c ${FW_DIR}/protocol/cli.c)
target_include_directories(test_archive_clock PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp clock_host params_host
    ${FW_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)
fw_add_test(test_line_asm test_line_asm.c ${FW_DIR}/protocol/line_asm.c)
fw_add_test(test_motor_calc test_motor_calc.c ${FW_DIR}/devices/motor_calc.c)
fw_add_test(test_motor_test_wheels test_motor_test_wheels.c ${FW_DIR}/devices/motor.c ${FW_DIR}/devices/motor_calc.c)
target_include_directories(test_motor_test_wheels PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/motor_hal)
fw_add_test(test_encoder_calc test_encoder_calc.c ${FW_DIR}/devices/encoder_calc.c)
fw_add_test(test_battery_calc test_battery_calc.c ${FW_DIR}/devices/battery_calc.c)
fw_add_test(test_crc16 test_crc16.c vec_util.c ${FW_DIR}/protocol/crc16.c)
fw_add_test(test_loop_pkt test_loop_pkt.c vec_util.c ${FW_DIR}/protocol/loop_pkt.c ${FW_DIR}/protocol/crc16.c)
fw_add_test(test_maix_link test_maix_link.c vec_util.c ${FW_DIR}/protocol/maix_link.c ${FW_DIR}/protocol/crc16.c)
fw_add_test(test_maix_msg test_maix_msg.c vec_util.c ${FW_DIR}/protocol/maix_msg.c)
fw_add_test(test_time_sync test_time_sync.c ${FW_DIR}/protocol/time_sync.c)
fw_add_test(test_match_lock test_match_lock.c ${FW_DIR}/safety/match_lock.c)

fw_add_test(test_params_lock test_params_lock.c ${FW_DIR}/app/params.c ${FW_DIR}/protocol/param_blob.c ${FW_DIR}/protocol/crc16.c ${FW_DIR}/safety/match_lock.c)
target_include_directories(test_params_lock PRIVATE ${FW_DIR}/app ${CMAKE_CURRENT_SOURCE_DIR}/params_host)

fw_add_test(test_nrf_msg test_nrf_msg.c vec_util.c ${FW_DIR}/protocol/nrf_msg.c ${FW_DIR}/safety/match_lock.c)
fw_add_test(test_nrf24 test_nrf24.c ${FW_DIR}/devices/nrf24.c ${FW_DIR}/app/nrf_cmd.c ${FW_DIR}/protocol/cli.c)
target_include_directories(test_nrf24 PRIVATE nrf24_host ${FW_DIR}/bsp ${FW_DIR}/app
    ${FW_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)
fw_add_test(test_nrf_diag test_nrf_diag.c ${FW_DIR}/app/nrf_diag.c)
target_include_directories(test_nrf_diag PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp)
fw_add_test(test_bmi323_calc test_bmi323_calc.c ${FW_DIR}/devices/bmi323_calc.c)
fw_add_test(test_sen0628_calc test_sen0628_calc.c ${FW_DIR}/devices/sen0628_calc.c)
fw_add_test(test_sen0628_read test_sen0628_read.c ${FW_DIR}/devices/sen0628.c ${FW_DIR}/devices/sen0628_calc.c)
target_include_directories(test_sen0628_read PRIVATE ${FW_DIR}/bsp
    ${FW_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)
fw_add_test(test_run_stats test_run_stats.c ${FW_DIR}/estimation/run_stats.c)
# run_stats 用到 sqrtf：主机 gcc 在 Linux / MSYS2 下要显式链接数学库（Windows 原生 CRT 里本来就有，加上也无害）
target_link_libraries(test_run_stats PRIVATE m)
fw_add_test(test_wdg_monitor test_wdg_monitor.c ${FW_DIR}/safety/wdg_monitor.c)
fw_add_test(test_param_blob test_param_blob.c ${FW_DIR}/protocol/param_blob.c ${FW_DIR}/protocol/crc16.c)
# 速度环仿真：固件 speed_pi + 电机模型（一阶 + 死区 + 编码器量化），检查阶跃、负载、饱和恢复
fw_add_test(test_speed_sim test_speed_sim.c ${FW_DIR}/control/speed_pi.c)
target_link_libraries(test_speed_sim PRIVATE m)
fw_add_test(test_hwt101_parse test_hwt101_parse.c ${FW_DIR}/protocol/hwt101_parse.c)
fw_add_test(test_odometry test_odometry.c ${FW_DIR}/estimation/odometry.c ${FW_DIR}/estimation/gyro_heading.c)
target_link_libraries(test_odometry PRIVATE m)
# 运动层 + 差速底盘闭环仿真（sim_chassis 与 test_speed_sim 同一电机模型）
fw_add_test(test_motion_sim test_motion_sim.c sim_chassis.c ${FW_DIR}/control/motion.c ${FW_DIR}/control/speed_pi.c ${FW_DIR}/estimation/odometry.c)
target_link_libraries(test_motion_sim PRIVATE m)

fw_add_test(test_route_runner test_route_runner.c ${FW_DIR}/app/route_runner.c ${FW_DIR}/control/route_control.c ${FW_DIR}/control/field5.c)
fw_add_test(test_route_mailbox test_route_mailbox.c ${FW_DIR}/app/route_test.c)
target_include_directories(test_route_mailbox PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp sample_log_host
    ${FW_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2 params_host)
target_include_directories(test_route_runner PRIVATE ${FW_DIR}/app)
target_link_libraries(test_route_runner PRIVATE m)
target_sources(test_route_runner PRIVATE ${FW_DIR}/control/route_feedback.c)
fw_add_test(test_route_control test_route_control.c ${FW_DIR}/control/route_control.c)
fw_add_test(test_field5 test_field5.c ${FW_DIR}/control/field5.c ${FW_DIR}/control/route_control.c)
target_include_directories(test_field5 PRIVATE ${FW_DIR}/app)
target_link_libraries(test_field5 PRIVATE m)
target_sources(test_field5 PRIVATE ${FW_DIR}/control/route_feedback.c)
target_compile_definitions(test_field5 PRIVATE T7_FIELD_RECORD="${FW_DIR}/../../Docs/tests/data/T7/run-6b05dd31.csv")
fw_add_test(test_run_store test_run_store.c ${FW_DIR}/app/run_store.c)
target_sources(test_run_store PRIVATE test_sample_log.c sample_log_host/card.c ${FW_DIR}/app/sample_log.c
    test_archive_cmd.c ${FW_DIR}/app/run_archive_cmd.c ${FW_DIR}/protocol/cli.c)
target_compile_definitions(test_run_store PRIVATE SAMPLE_LOG_HOST_TEST RUN_STORE_LEGACY_FIXTURE)
target_include_directories(test_run_store PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp
    sample_log_host motor_hal params_host ${FW_DIR}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)

# 32 GB 十进制稀疏卷，链接生产 FatFs 和 SDIO 块驱动，HAL 边界观测实际 LBA。
fw_add_test(test_tf_32gb_sparse test_tf_32gb_sparse.c ${FW_DIR}/bsp/tf_disk.c
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src/ff.c)
target_include_directories(test_tf_32gb_sparse PRIVATE tf_disk_host ${FW_DIR}/bsp
    ${FW_DIR}/Middlewares/Third_Party/FatFs/src)
