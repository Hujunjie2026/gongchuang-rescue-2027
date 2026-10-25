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
    target_include_directories(${name} PRIVATE ${FW_DIR}/protocol ${FW_DIR}/devices)
    # 测试代码和被测代码都开全警告，并把警告当错误，保证纯逻辑模块在主机上也干净
    target_compile_options(${name} PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(${name} PRIVATE unity)
    add_test(NAME ${name} COMMAND ${name})
endfunction()

fw_add_test(test_cli test_cli.c ${FW_DIR}/protocol/cli.c)
fw_add_test(test_line_asm test_line_asm.c ${FW_DIR}/protocol/line_asm.c)
fw_add_test(test_motor_calc test_motor_calc.c ${FW_DIR}/devices/motor_calc.c)
fw_add_test(test_encoder_calc test_encoder_calc.c ${FW_DIR}/devices/encoder_calc.c)
fw_add_test(test_battery_calc test_battery_calc.c ${FW_DIR}/devices/battery_calc.c)
