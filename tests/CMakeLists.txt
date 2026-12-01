# ===========================================================================
# tests/ —— 按 tests/DESIGN.md 分两段
#
#   host 段（未开 DART_BUILD_TESTS 时可能为空）：component 层回归，进 ctest。
#   board 段（仅交叉编译）：板端探针，一个进程、阶段串行、退出码即结论，
#                          不进 ctest，用 build-rtos/deploy-rtos 手工运行。
#
# 本文件只声明当期确实要编的目标；测试跟着"要改的东西"走（DESIGN.md §6）。
#
# 板端 ELF 必须链 k230_rtos_app：它提供 link.lds 与 --static。少了它产物会
# 变成动态 ELF，RT-Smart 加载时报 "Can't open elf file /lib/ld.so"。
# ===========================================================================

if(NOT CMAKE_CROSSCOMPILING)
    # 主机 component 测试在需要时加在这里；当前没有有效目标，保持空。
    return()
endif()

# ---------------------------------------------------------------------------
# 板端探针
# ---------------------------------------------------------------------------
set(_board_probe_dir "${CMAKE_CURRENT_SOURCE_DIR}/hardware/board")

# png_rate：录像编码（灰度/彩色 PNG）与逐帧落盘速率、单帧字节数。
add_executable(board_png_rate "${_board_probe_dir}/png_rate.cpp")
target_compile_options(board_png_rate PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_png_rate PRIVATE
    dart_recording_formats dart_frame_owner dart_platform Threads::Threads)
set_target_properties(board_png_rate PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_png_rate")

# storage：写入路径归因（statvfs 开销、每文件元数据、write 分块、目录布局、删除）。
add_executable(board_storage "${_board_probe_dir}/storage_rate.cpp")
target_compile_options(board_storage PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_storage PRIVATE dart_platform k230_rtos_app Threads::Threads)
set_target_properties(board_storage PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_storage")

# camera_bringup：VICAP 链路分段 bring-up，逐步打印返回码（卡死时最后一行即位置）。
add_executable(board_camera_bringup "${_board_probe_dir}/camera_bringup.cpp")
target_compile_options(board_camera_bringup PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_camera_bringup PRIVATE
    "${PROJECT_SOURCE_DIR}/include/firmware/include")
# 同时链 dart_frame_owner：--via-class 走产品类 camera::create_frame_owner 做 A/B。
target_link_libraries(board_camera_bringup PRIVATE dart_camera_k230 dart_frame_owner dart_platform Threads::Threads)
set_target_properties(board_camera_bringup PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_camera_bringup")

# jpeg_rate：硬件 VENC MJPEG 质量扫描 vs CPU 灰度 JPEG，回答"多少质量能到 30fps"。
add_executable(board_jpeg_rate "${_board_probe_dir}/jpeg_rate.cpp")
target_compile_options(board_jpeg_rate PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_jpeg_rate PRIVATE
    dart_recording_formats dart_streaming_data dart_camera_k230 dart_platform Threads::Threads)
target_include_directories(board_jpeg_rate PRIVATE
    "${PROJECT_SOURCE_DIR}/include/firmware/include" "${PROJECT_SOURCE_DIR}/include/firmware/src")
set_target_properties(board_jpeg_rate PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_jpeg_rate")

# jpeg_record：用合成帧走真实 recorder 流水线（编码→队列→逐帧 .jpg），不需要相机。
add_executable(board_jpeg_record "${_board_probe_dir}/jpeg_record.cpp")
target_compile_options(board_jpeg_record PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_jpeg_record PRIVATE
    "${PROJECT_SOURCE_DIR}/include/firmware/include" "${PROJECT_SOURCE_DIR}/include/firmware/src")
target_link_libraries(board_jpeg_record PRIVATE
    dart_board dart_recording dart_platform Threads::Threads)
set_target_properties(board_jpeg_record PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_jpeg_record")

# venc_2d：录像链路 2D 硬件 CSC（RGB565/RGB888→YUV420SP）→ VENC 直接编码的可行性。
add_executable(board_venc_2d "${_board_probe_dir}/venc_2d.cpp")
target_compile_options(board_venc_2d PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_venc_2d PRIVATE dart_camera_k230 Threads::Threads)
set_target_properties(board_venc_2d PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_venc_2d")

# record_2d：合帧走真实 recorder 硬件 2D 路径（2D CSC → VENC），测录像吞吐上限。
add_executable(board_record_2d "${_board_probe_dir}/record_2d.cpp")
target_compile_options(board_record_2d PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_record_2d PRIVATE
    "${PROJECT_SOURCE_DIR}/include/firmware/include" "${PROJECT_SOURCE_DIR}/include/firmware/src")
target_link_libraries(board_record_2d PRIVATE
    dart_board dart_recording dart_platform Threads::Threads)
set_target_properties(board_record_2d PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_record_2d")

# 2d_parallel：相机 2D 与录像 2D 并行吞吐（识别帧率是否被录像拖慢）。
add_executable(board_2d_parallel "${_board_probe_dir}/2d_parallel.cpp")
target_compile_options(board_2d_parallel PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_2d_parallel PRIVATE dart_camera_k230 Threads::Threads)
set_target_properties(board_2d_parallel PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_2d_parallel")

# camera_i2c：不经 VICAP，直接用 HAL 的 i2c/gpio 检查相机总线、地址、芯片 ID。
add_executable(board_camera_i2c "${_board_probe_dir}/camera_i2c.cpp")
target_compile_options(board_camera_i2c PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_camera_i2c PRIVATE "${PROJECT_SOURCE_DIR}/include/firmware/include")
target_link_libraries(board_camera_i2c PRIVATE k230_rtos_app Threads::Threads)
set_target_properties(board_camera_i2c PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_camera_i2c")

# dump_rate：VICAP 裸 dump 帧率（区分 sensor 实际出帧速率与采集处理开销）。
add_executable(board_dump_rate "${_board_probe_dir}/dump_rate.cpp")
target_compile_options(board_dump_rate PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(board_dump_rate PRIVATE dart_camera_k230 Threads::Threads)
set_target_properties(board_dump_rate PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_dump_rate")

# pool_probe：VICAP 输出池（外建/驱动自建）+ 块映射的真实行为与 MMZ 归因。
add_executable(board_pool_probe "${_board_probe_dir}/pool_probe.cpp")
target_compile_options(board_pool_probe PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(board_pool_probe PRIVATE "${PROJECT_SOURCE_DIR}/include/firmware/include")
target_link_libraries(board_pool_probe PRIVATE dart_camera_k230 Threads::Threads)
set_target_properties(board_pool_probe PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_pool_probe")

# memory：page/heap/MMZ 真实可用量，以及按录像预算做一次真实分配。
add_executable(board_memory "${_board_probe_dir}/memory.cpp")
target_compile_options(board_memory PRIVATE -Wall -Wextra -Wpedantic)
# 探针引用 src/app/config.hpp，它经 camera/interface.hpp 拉入共享 status.h。
target_include_directories(board_memory PRIVATE
    "${PROJECT_SOURCE_DIR}/include/firmware/include")
target_link_libraries(board_memory PRIVATE dart_platform k230_rtos_app Threads::Threads)
set_target_properties(board_memory PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/board_memory")
