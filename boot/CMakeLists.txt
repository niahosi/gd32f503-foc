# Boot 不链接电机应用和应用中断；只使用共用芯片库、时钟、串口与 Flash 驱动。
set(BOOT_FIRMWARE_ROOT "${PROJECT_SOURCE_DIR}/third_party/GD32F50x_GDC/firmware")
set(BOOT_CMSIS "${BOOT_FIRMWARE_ROOT}/cmsis")
set(BOOT_PERIPH "${BOOT_FIRMWARE_ROOT}/GD32F50x_standard_peripheral")
set(BOOT_GENERATED "${PROJECT_SOURCE_DIR}/platform/gd32f503/generated")
set(BOOT_LINKER "${PROJECT_SOURCE_DIR}/platform/gd32f503/linker/gd32f503_boot.ld")
add_executable(O30i_GD32F503_Boot
    src/main.c src/boot_protocol.c src/boot_flash.c src/boot_crc.c
    ../platform/gd32f503/flash_storage.c ../platform/gd32f503/identity.c ../platform/gd32f503/runtime.c ../platform/gd32f503/system_startup.c
    "${BOOT_GENERATED}/startup/startup_gd32f50x.S"
    "${BOOT_GENERATED}/src/gd32f50x_init.c"
    "${BOOT_CMSIS}/src/system_gd32f50x.c"
    "${BOOT_PERIPH}/Source/gd32f50x_rcu.c"
    "${BOOT_PERIPH}/Source/gd32f50x_misc.c"
    "${BOOT_PERIPH}/Source/gd32f50x_gpio.c"
    "${BOOT_PERIPH}/Source/gd32f50x_usart.c"
    "${BOOT_PERIPH}/Source/gd32f50x_fmc.c")
target_include_directories(O30i_GD32F503_Boot PRIVATE include ../include
    "${BOOT_GENERATED}/include" "${BOOT_CMSIS}/inc" "${BOOT_PERIPH}/Include")
target_compile_definitions(O30i_GD32F503_Boot PRIVATE GD32F50X GD32F503 HXTAL_VALUE=8000000U MOTOR_SLOT=${MOTOR_SLOT})
target_compile_options(O30i_GD32F503_Boot PRIVATE -Os -ffunction-sections -fdata-sections -Wall -Wextra)
target_link_options(O30i_GD32F503_Boot PRIVATE "-T${BOOT_LINKER}" -nostartfiles --specs=nano.specs --specs=nosys.specs
    -Wl,--gc-sections "-Wl,-Map=${PROJECT_BINARY_DIR}/O30i_GD32F503_Boot.map" -Wl,--print-memory-usage)
set_target_properties(O30i_GD32F503_Boot PROPERTIES SUFFIX ".elf" RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
set_property(TARGET O30i_GD32F503_Boot APPEND PROPERTY LINK_DEPENDS "${BOOT_LINKER}")
add_custom_command(TARGET O30i_GD32F503_Boot POST_BUILD
    COMMAND "${CMAKE_OBJCOPY}" -O ihex "$<TARGET_FILE:O30i_GD32F503_Boot>" "${PROJECT_BINARY_DIR}/O30i_GD32F503_Boot.hex"
    COMMAND "${CMAKE_OBJCOPY}" -O binary "$<TARGET_FILE:O30i_GD32F503_Boot>" "${PROJECT_BINARY_DIR}/O30i_GD32F503_Boot.bin")

set_source_files_properties("${BOOT_CMSIS}/src/system_gd32f50x.c"
    PROPERTIES COMPILE_DEFINITIONS "SystemInit=gd32_vendor_system_init")
