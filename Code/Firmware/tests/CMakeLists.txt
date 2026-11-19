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

fw_add_test(test_cli test_cli.c ${FW_DIR}/protocol/cli.c)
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
fw_add_test(test_nrf_diag test_nrf_diag.c ${FW_DIR}/app/nrf_diag.c)
target_include_directories(test_nrf_diag PRIVATE ${FW_DIR}/app ${FW_DIR}/bsp)
fw_add_test(test_bmi323_calc test_bmi323_calc.c ${FW_DIR}/devices/bmi323_calc.c)
fw_add_test(test_sen0628_calc test_sen0628_calc.c ${FW_DIR}/devices/sen0628_calc.c)
fw_add_test(test_run_stats test_run_stats.c ${FW_DIR}/estimation/run_stats.c)
# run_stats 用到 sqrtf：主机 gcc 在 Linux / MSYS2 下要显式链接数学库（Windows 原生 CRT 里本来就有，加上也无害）
target_link_libraries(test_run_stats PRIVATE m)
fw_add_test(test_wdg_monitor test_wdg_monitor.c ${FW_DIR}/safety/wdg_monitor.c)
fw_add_test(test_param_blob test_param_blob.c ${FW_DIR}/protocol/param_blob.c ${FW_DIR}/protocol/crc16.c)
# 速度环仿真：固件 speed_pi + 电机模型（一阶 + 死区 + 编码器量化），检查阶跃、负载、饱和恢复
fw_add_test(test_speed_sim test_speed_sim.c ${FW_DIR}/control/speed_pi.c)
target_link_libraries(test_speed_sim PRIVATE m)
fw_add_test(test_hwt101_parse test_hwt101_parse.c ${FW_DIR}/protocol/hwt101_parse.c)
