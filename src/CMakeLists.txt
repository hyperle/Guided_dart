# Domain components. Each owns one wire::Component hidden behind its factory.
dart_add_cpp_library(dart_detection
    detector/color.cpp detector/target.cpp detector/track.cpp detector/detect.cpp detector/detector.cpp)
target_link_libraries(dart_detection PUBLIC dart_camera_acl Threads::Threads)

dart_add_cpp_library(dart_recording recorder/recorder.cpp recorder/buffered_storage.cpp
    recorder/frame_channel.cpp)
add_library(dart_recorder ALIAS dart_recording)
target_link_libraries(dart_recording PUBLIC dart_recording_formats dart_camera_acl dart_platform
    Threads::Threads)

dart_add_cpp_library(dart_control control/servo.cpp)
target_link_libraries(dart_control PUBLIC dart_pwm dart_platform Threads::Threads)

dart_add_cpp_library(dart_streaming_component streaming/streaming.cpp)
target_link_libraries(dart_streaming_component PUBLIC dart_streaming dart_platform Threads::Threads)

# C ABI for CanMV: link the same detector implementation into the interpreter.
if(DART_BUILD_TOOLS)
    add_library(dart_canmv_detector STATIC "${PROJECT_SOURCE_DIR}/tools/canmv_tuning/detector_bridge.cpp")
    target_link_libraries(dart_canmv_detector PUBLIC dart_detection)
    target_compile_options(dart_canmv_detector PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Process entry: explicit build-time wiring in one file; no runtime registry.
if(DART_CAMERA_K230)
    add_executable(dart_app app/main.cpp app/arguments.cpp app/recording_trigger.cpp)
    target_compile_options(dart_app PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(dart_app PRIVATE
        dart_detection dart_recording dart_control dart_streaming_component
        dart_frame_owner dart_imu_owner dart_imu_logging dart_imu
        dart_board dart_camera_k230_adapter dart_pwm dart_platform Threads::Threads)
    set_target_properties(dart_app PROPERTIES
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/dart_app")
endif()

# Board boot supervisor. It reads a list, forks/execs children and reaps them;
# it is a board runtime dependency, so it is declared here with the other
# board-facing targets.
add_executable(launcher launcher/main.c)
target_include_directories(launcher PRIVATE "${PROJECT_SOURCE_DIR}/include/firmware/src")
target_compile_features(launcher PRIVATE c_std_11)
target_compile_options(launcher PRIVATE -Wall -Wextra -Wpedantic
    -ffunction-sections -fdata-sections)
if(CMAKE_CROSSCOMPILING)
    # The board ELF must link k230_rtos_app for the RT-Smart linker script and
    # static linking; otherwise RT-Smart user space cannot load it.
    target_link_libraries(launcher PRIVATE k230_rtos_app)
endif()
set_target_properties(launcher PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/launcher")

