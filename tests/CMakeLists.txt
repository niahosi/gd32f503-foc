cmake_minimum_required(VERSION 3.22)
project(encoder_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(FW_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../firmware")
set(FW_INCLUDES
    "${FW_ROOT}/common"
    "${FW_ROOT}/app/main"
    "${FW_ROOT}/app/config"
    "${FW_ROOT}/app/motor"
    "${FW_ROOT}/app/comm"
    "${FW_ROOT}/app/debug"
)

enable_testing()
add_executable(encoder_tests 编码器测试.cpp "${FW_ROOT}/app/motor/encoder.cpp")
target_include_directories(encoder_tests PRIVATE ${FW_INCLUDES})
target_compile_options(encoder_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME encoder_tests COMMAND encoder_tests)

add_executable(current_sense_tests 电流采样测试.cpp "${FW_ROOT}/app/motor/current_sense.cpp")
target_include_directories(current_sense_tests PRIVATE ${FW_INCLUDES})
target_compile_options(current_sense_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME current_sense_tests COMMAND current_sense_tests)

set(AXIS_SOURCES
    "${FW_ROOT}/app/motor/axis.cpp"
    "${FW_ROOT}/app/motor/controller.cpp"
    "${FW_ROOT}/app/motor/trapezoid_trajectory.cpp"
    "${FW_ROOT}/app/motor/encoder.cpp"
    "${FW_ROOT}/app/motor/current_sense.cpp"
    "${FW_ROOT}/app/motor/foc.cpp"
    "${FW_ROOT}/app/motor/rotor_calibration.cpp"
)
add_executable(foc_tests FOC数学与闭环测试.cpp "${FW_ROOT}/app/motor/foc.cpp")
target_include_directories(foc_tests PRIVATE ${FW_INCLUDES})
target_compile_options(foc_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME foc_tests COMMAND foc_tests)

add_executable(axis_current_tests 轴状态与电流闭环测试.cpp ${AXIS_SOURCES})
target_include_directories(axis_current_tests PRIVATE ${FW_INCLUDES})
target_compile_options(axis_current_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME axis_current_tests COMMAND axis_current_tests)

add_executable(axis_protocol_tests 三环与通信测试.cpp 支持/Flash模拟.cpp
    "${FW_ROOT}/bsp/gd32f503/identity.c"
    ${AXIS_SOURCES}
    "${FW_ROOT}/app/comm/legacy_protocol.cpp"
    "${FW_ROOT}/app/main/device_config.cpp"
)
target_include_directories(axis_protocol_tests PRIVATE ${FW_INCLUDES})
target_compile_options(axis_protocol_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME axis_protocol_tests COMMAND axis_protocol_tests)

add_executable(boot_upgrade_tests 升级链路测试.cpp 支持/Flash模拟.cpp
    "${FW_ROOT}/bsp/gd32f503/identity.c"
    "${FW_ROOT}/boot/src/boot_protocol.c"
    "${FW_ROOT}/boot/src/boot_flash.c"
    "${FW_ROOT}/boot/src/boot_crc.c"
)
target_include_directories(boot_upgrade_tests PRIVATE ${FW_INCLUDES} "${FW_ROOT}/boot/include")
target_compile_options(boot_upgrade_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME boot_upgrade_tests COMMAND boot_upgrade_tests)

add_executable(trapezoid_tests 梯形轨迹测试.cpp "${FW_ROOT}/app/motor/trapezoid_trajectory.cpp")
target_include_directories(trapezoid_tests PRIVATE ${FW_INCLUDES})
target_compile_options(trapezoid_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME trapezoid_tests COMMAND trapezoid_tests)

add_executable(identity_tests 电机身份测试.cpp 支持/Flash模拟.cpp "${FW_ROOT}/bsp/gd32f503/identity.c")
target_include_directories(identity_tests PRIVATE ${FW_INCLUDES})
target_compile_definitions(identity_tests PRIVATE MOTOR_SLOT=1)
target_compile_options(identity_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME identity_tests COMMAND identity_tests)

add_executable(identity_left_tests 电机身份测试.cpp 支持/Flash模拟.cpp "${FW_ROOT}/bsp/gd32f503/identity.c")
target_include_directories(identity_left_tests PRIVATE ${FW_INCLUDES})
target_compile_definitions(identity_left_tests PRIVATE MOTOR_SLOT=4 DEVICE_ID_REVERSED=1)
target_compile_options(identity_left_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME identity_left_tests COMMAND identity_left_tests)

add_executable(identity_generic_tests 通用身份测试.cpp 支持/Flash模拟.cpp "${FW_ROOT}/bsp/gd32f503/identity.c")
target_include_directories(identity_generic_tests PRIVATE ${FW_INCLUDES})
target_compile_options(identity_generic_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME identity_generic_tests COMMAND identity_generic_tests)

add_executable(rtt_debug_tests RTT调试协议测试.cpp 支持/Flash模拟.cpp
    "${FW_ROOT}/bsp/gd32f503/identity.c"
    ${AXIS_SOURCES}
    "${FW_ROOT}/app/main/device_config.cpp"
    "${FW_ROOT}/app/debug/debug_link.cpp"
)
target_include_directories(rtt_debug_tests PRIVATE ${FW_INCLUDES})
target_compile_options(rtt_debug_tests PRIVATE -Wall -Wextra -Werror)
add_test(NAME rtt_debug_tests COMMAND rtt_debug_tests)
