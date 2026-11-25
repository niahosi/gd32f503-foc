cmake_minimum_required(VERSION 3.22)
project(O30i_GD32F503 LANGUAGES C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 应用和板级目标共用编译约定，芯片参数由工具链与板级目标提供。
add_library(firmware_options INTERFACE)
target_compile_options(firmware_options INTERFACE
    -Wall -Wextra -ffunction-sections -fdata-sections
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti;-fno-threadsafe-statics>
)

set(MOTOR_SLOT "0" CACHE STRING "电机序号：0为通用ID99，1～5为专用身份默认值")
if(NOT MOTOR_SLOT MATCHES "^[0-5]$")
    message(FATAL_ERROR "MOTOR_SLOT 必须是 0～5")
endif()
# 基础 ID 在首次烧录时由电机序号确定；左右手仅由 Flash 参数控制。
if(MOTOR_SLOT STREQUAL "0")
    set(MOTOR_DEVICE_ID 99)
    set(MOTOR_OUTPUT_LABEL "通用程序_ID99")
else()
    math(EXPR MOTOR_DEVICE_ID "4 * ${MOTOR_SLOT} - 1")
    set(MOTOR_OUTPUT_LABEL "电机${MOTOR_SLOT}_基础ID${MOTOR_DEVICE_ID}")
endif()
set(FIRMWARE_OUTPUT_DIR "${PROJECT_SOURCE_DIR}/固件输出" CACHE PATH "分类固件输出目录")
message(STATUS "默认电机${MOTOR_SLOT}，基础 ID=${MOTOR_DEVICE_ID}；左右手由上位机配置")
add_subdirectory(firmware/bsp/gd32f503)

# 程序入口与业务代码按模块组织在 firmware/app，共用分区与身份契约在 firmware/common。
add_executable(${PROJECT_NAME}
    firmware/app/main/main.c
    firmware/app/main/app.cpp
    firmware/app/main/device_config.cpp
    firmware/app/motor/encoder.cpp
    firmware/app/motor/current_sense.cpp
    firmware/app/motor/foc.cpp
    firmware/app/motor/rotor_calibration.cpp
    firmware/app/motor/axis.cpp
    firmware/app/motor/controller.cpp
    firmware/app/motor/trapezoid_trajectory.cpp
    firmware/app/comm/legacy_protocol.cpp
    firmware/app/comm/uart.cpp
    firmware/app/debug/debug_link.cpp
    firmware/app/debug/rtt_debug.cpp
    third_party/SEGGER_RTT/SEGGER_RTT.c
)
# 30 kHz 路径在 Debug 中也优化，保留调试信息；避免软件浮点辅助与状态机挤占采样窗口。
set_source_files_properties(
    firmware/app/debug/debug_link.cpp
    firmware/app/main/app.cpp
    firmware/app/motor/current_sense.cpp
    firmware/app/motor/foc.cpp
    firmware/app/motor/rotor_calibration.cpp
    firmware/app/motor/axis.cpp
    firmware/app/motor/controller.cpp
    firmware/app/motor/trapezoid_trajectory.cpp
    PROPERTIES COMPILE_OPTIONS "-O2")
set_target_properties(${PROJECT_NAME} PROPERTIES SUFFIX ".elf")
target_include_directories(${PROJECT_NAME} PRIVATE
    firmware/common
    firmware/app/main
    firmware/app/config
    firmware/app/motor
    firmware/app/comm
    firmware/app/debug
    third_party/SEGGER_RTT
)
target_link_libraries(${PROJECT_NAME} PRIVATE gd32f503_platform m)

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:${PROJECT_NAME}>" "${PROJECT_NAME}.bin"
    COMMAND "${CMAKE_SIZE}" "$<TARGET_FILE:${PROJECT_NAME}>"
    BYPRODUCTS "${PROJECT_NAME}.hex" "${PROJECT_NAME}.bin"
    COMMENT "生成烧录文件并报告容量"
    VERBATIM
)

add_subdirectory(firmware/boot)

find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_custom_target(firmware_package ALL
    COMMAND "${Python3_EXECUTABLE}" "${PROJECT_SOURCE_DIR}/tools/firmware/合并固件.py" "${PROJECT_BINARY_DIR}"
        --slot "${MOTOR_SLOT}"
        --output "${FIRMWARE_OUTPUT_DIR}/${CMAKE_BUILD_TYPE}/${MOTOR_OUTPUT_LABEL}"
    DEPENDS ${PROJECT_NAME} O30i_GD32F503_Boot
    BYPRODUCTS "${PROJECT_BINARY_DIR}/O30i_GD32F503_Full.bin" "${PROJECT_BINARY_DIR}/O30i_GD32F503_Full.hex"
    COMMENT "生成 Boot、App、完整固件与 Flash 身份参数并分类输出"
    VERBATIM)

add_custom_target(firmware_all
    COMMAND "${CMAKE_COMMAND}"
        "-DSOURCE_DIR=${PROJECT_SOURCE_DIR}" "-DMATRIX_DIR=${PROJECT_SOURCE_DIR}/build/Matrix/${CMAKE_BUILD_TYPE}"
        "-DTOOLCHAIN=${CMAKE_TOOLCHAIN_FILE}" "-DBUILD_TYPE=${CMAKE_BUILD_TYPE}"
        "-DOUTPUT_DIR=${FIRMWARE_OUTPUT_DIR}"
        -P "${PROJECT_SOURCE_DIR}/cmake/生成全部电机固件.cmake"
    COMMENT "构建五种固定基础 ID 固件，左右手共用"
    USES_TERMINAL VERBATIM)
