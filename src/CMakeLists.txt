# Domain components. Each owns one wire::Component hidden behind its factory.
# 颜色空间、目标、跟踪、检测都是 detector.cpp 调用的方法类，实现在各自头文件里。
dart_add_cpp_library(dart_detection detector/detector.cpp)
target_link_libraries(dart_detection PUBLIC dart_camera_types dart_platform Threads::Threads)
# 全图扫描是这颗核上最热的循环：工具链默认 -Os 会关掉向量化与循环展开，
# 只在这一个目标上抬到 -O2（板上实测扫描耗时与帧率直接相关）。
target_compile_options(dart_detection PRIVATE -O2)

# 队列与写盘都在 recorder.cpp 调用的方法类头文件里（frame_channel、buffered_storage）。
dart_add_cpp_library(dart_recording recorder/recorder.cpp)
add_library(dart_recorder ALIAS dart_recording)
target_link_libraries(dart_recording PUBLIC dart_recording_formats dart_camera_types dart_platform
    Threads::Threads)

dart_add_cpp_library(dart_control control/servo.cpp)
target_link_libraries(dart_control PUBLIC dart_pwm dart_camera_types dart_platform Threads::Threads)

dart_add_cpp_library(dart_streaming_component streaming/streaming.cpp)
target_link_libraries(dart_streaming_component PUBLIC dart_streaming dart_camera_types dart_platform Threads::Threads)

# CanMV（MicroPython）桥不在本轮范围：它是相机 C ABI 的消费者，而这条 ABI 已随
# hardware layer 重写删除。恢复该工作流需要一层 extern "C" 适配包住新的 C++ 接口，
# 届时再重新启用 tools/canmv_tuning。

# Process entry: explicit build-time wiring in one file; no runtime registry.
if(DART_CAMERA_K230)
    # 组件是 main.cpp；config.hpp 是编译期配置，recording_trigger、frame_router 是方法类。
    add_executable(dart_app app/main.cpp)
    target_compile_options(dart_app PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(dart_app PRIVATE
        dart_detection dart_recording dart_control dart_streaming_component
        dart_frame_owner dart_imu_owner dart_imu_logging dart_imu
        dart_board dart_pwm dart_platform Threads::Threads)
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

