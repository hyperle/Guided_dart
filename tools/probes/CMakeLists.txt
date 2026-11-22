# Standalone board diagnostics. They are separate processes, never libraries.
# vision_probe.cpp is not built: it still targets the retired executor
# interfaces and needs a port to the frame-owner model before re-enabling.
if(DART_IMU_K230)
    # Finite board diagnostic for initialization timing comparisons. Run alone.
    add_executable(imu_init_probe imu_init_probe.c)
    target_compile_options(imu_init_probe PRIVATE -Wall -Wextra -Werror)
    target_link_libraries(imu_init_probe PRIVATE dart_iim42652 k230_rtos_app m)
    set_target_properties(imu_init_probe PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/imu_init_probe")

    # Continuous SPI scope test. Deliberately does not link the IMU driver.
    add_executable(imu_raw_probe imu_raw_probe.cpp)
    target_compile_options(imu_raw_probe PRIVATE
        -Wall -Wextra -Wpedantic -Werror -fno-exceptions -fno-rtti)
    target_link_libraries(imu_raw_probe PRIVATE dart_platform k230_rtos_app)
    set_target_properties(imu_raw_probe PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/imu_raw_probe")
endif()
