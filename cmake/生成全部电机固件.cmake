# 每个基础 ID 独立构建，左右手通过同一固件的 Flash 参数切换。
foreach(slot RANGE 1 5)
    set(directory "${MATRIX_DIR}/motor-${slot}")
    message(STATUS "构建电机${slot}（左右手共用）")
    execute_process(COMMAND "${CMAKE_COMMAND}" -S "${SOURCE_DIR}" -B "${directory}" -G Ninja
        "-DCMAKE_TOOLCHAIN_FILE=${TOOLCHAIN}" "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}"
        "-DMOTOR_SLOT=${slot}" "-DFIRMWARE_OUTPUT_DIR=${OUTPUT_DIR}"
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "配置电机${slot}失败：${output}\n${error}")
    endif()
    execute_process(COMMAND "${CMAKE_COMMAND}" --build "${directory}" --target firmware_package --parallel 4
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_VARIABLE error)
    if(NOT result EQUAL 0)
        message(FATAL_ERROR "编译电机${slot}失败：${output}\n${error}")
    endif()
endforeach()
message(STATUS "五种固件已输出到 ${OUTPUT_DIR}/${BUILD_TYPE}")
