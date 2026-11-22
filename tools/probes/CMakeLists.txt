# Standalone board diagnostics. They are separate processes, never libraries.
# vision_probe.cpp is not built: it still targets the retired executor
# interfaces and needs a port to the frame-owner model before re-enabling.
if(DART_CAMERA_K230)
    # Exclusive sensor/receiver timing probe; restores documented HTS/VTS.
    add_executable(camera_timing_probe camera_timing_probe.c
        "${K230_SDK_ROOT}/src/rtsmart/mpp/userapps/src/sensor/mpi_sensor.c")
    # The shared SDK library can be rebuilt for another board. Compile its
    # original sensor MPI with this diagnostic's verified CSI2/SC038HGS mode.
    set_source_files_properties(
        "${K230_SDK_ROOT}/src/rtsmart/mpp/userapps/src/sensor/mpi_sensor.c"
        PROPERTIES COMPILE_OPTIONS
        "-include${CMAKE_CURRENT_SOURCE_DIR}/camera_timing_config.h;-Wno-error=overflow;-Wno-error=unused-variable")
    target_compile_options(camera_timing_probe PRIVATE -Wall -Wextra -Wpedantic -Werror)
    target_link_libraries(camera_timing_probe PRIVATE dart_camera_k230 k230_rtos_app)
    set_target_properties(camera_timing_probe PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/camera_timing_probe")
endif()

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
