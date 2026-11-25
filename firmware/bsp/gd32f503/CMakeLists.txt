# 使用与 GDC 生成工程一致的固件库，两套旧下载包已删除。
set(FIRMWARE_ROOT "${PROJECT_SOURCE_DIR}/third_party/GD32F50x_GDC/firmware")
set(CMSIS_ROOT "${FIRMWARE_ROOT}/cmsis")
set(PERIPH_ROOT "${FIRMWARE_ROOT}/GD32F50x_standard_peripheral")
set(GENERATED_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/generated")
set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/linker/gd32f503_app.ld")

# 使用对象库，确保向量表和弱定义的启动入口进入最终固件。
add_library(gd32f503_platform OBJECT
    board.cpp
    serial_port.cpp
    identity.c
    flash_storage.c
    encoder_irq.c
    fault_irq.c
    runtime.c
    system_startup.c
    "${GENERATED_ROOT}/src/gd32f50x_init.c"
    "${GENERATED_ROOT}/src/gd32f50x_it.c"
    "${GENERATED_ROOT}/startup/startup_gd32f50x.S"
    "${CMSIS_ROOT}/src/system_gd32f50x.c"
    "${CMSIS_ROOT}/src/syscalls.c"
    "${CMSIS_ROOT}/src/gd32f50x_err_report.c"
    "${PERIPH_ROOT}/Source/gd32f50x_rcu.c"
    "${PERIPH_ROOT}/Source/gd32f50x_gpio.c"
    "${PERIPH_ROOT}/Source/gd32f50x_misc.c"
    "${PERIPH_ROOT}/Source/gd32f50x_adc.c"
    "${PERIPH_ROOT}/Source/gd32f50x_timer.c"
    "${PERIPH_ROOT}/Source/gd32f50x_usart.c"
    "${PERIPH_ROOT}/Source/gd32f50x_fmc.c"
    "${PERIPH_ROOT}/Source/gd32f50x_exti.c"
    "${PERIPH_ROOT}/Source/gd32f50x_syscfg.c"
    "${PERIPH_ROOT}/Source/gd32f50x_dbg.c"
    "${PERIPH_ROOT}/Source/gd32f50x_trigsel.c"
)
target_compile_definitions(gd32f503_platform PUBLIC GD32F50X GD32F503 HXTAL_VALUE=8000000U APP_FLASH_GUARD=1 MOTOR_SLOT=${MOTOR_SLOT})
target_include_directories(gd32f503_platform
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
        "${GENERATED_ROOT}/include"
        "${CMSIS_ROOT}/inc"
        "${PERIPH_ROOT}/Include"
    PRIVATE
        "${PROJECT_SOURCE_DIR}/firmware/common"
        "${PROJECT_SOURCE_DIR}/firmware/app/main"
        "${PROJECT_SOURCE_DIR}/firmware/app/config"
        "${PROJECT_SOURCE_DIR}/firmware/app/motor"
        "${PROJECT_SOURCE_DIR}/firmware/app/comm"
        "${PROJECT_SOURCE_DIR}/firmware/app/debug"
)
target_link_libraries(gd32f503_platform PUBLIC firmware_options)
# 板级比较值提交和关断也位于 30 kHz 路径，Debug 中保留优化。
set_source_files_properties(board.cpp PROPERTIES COMPILE_OPTIONS "-O2")

# 链接脚本及裸机运行时选项随板级目标传递给最终可执行文件。
target_link_options(gd32f503_platform INTERFACE
    "-T${LINKER_SCRIPT}" -nostartfiles --specs=nano.specs --specs=nosys.specs
    "-Wl,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map"
    -Wl,--gc-sections -Wl,--print-memory-usage
)
set_property(TARGET gd32f503_platform APPEND PROPERTY INTERFACE_LINK_DEPENDS "${LINKER_SCRIPT}")

# 只重命名厂商入口，自己的入口在时钟初始化后按链接向量地址设置 VTOR。
set_source_files_properties("${CMSIS_ROOT}/src/system_gd32f50x.c"
    PROPERTIES COMPILE_DEFINITIONS "SystemInit=gd32_vendor_system_init")
