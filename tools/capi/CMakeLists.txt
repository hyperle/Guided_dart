cmake_minimum_required(VERSION 3.28)

# ============================================================================
# tools/capi —— 工具侧 C 封装（独立工程）
#
# 业务工程（仓库根 CMakeLists.txt）**不引用**本目录；本目录只"读"业务目标，
# 不修改业务源码。工具专用的头文件放在本目录的 include/，不进业务 include/。
#
# 构建（交叉，需要板端相机后端）：
#   cmake -S tools/capi -B build-capi \
#     -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/toolchain-riscv64-musl.cmake \
#     -DK230_TOOLCHAIN_DIR=<toolchain>/bin -DK230_SDK_ROOT=/mnt/mydata/kRTOSSDK
#   cmake --build build-capi
#
# 产物：libdart_capi.a（由解释器侧模块或工具链接）
# ============================================================================

project(dart_capi LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_CROSSCOMPILING)
  message(FATAL_ERROR
      "tools/capi wraps the K230 camera backend; configure with cmake/toolchain-riscv64-musl.cmake")
endif()

# 业务根目录：默认是 <repo>/tools/capi/../..；换工作区时用 -DDART_ROOT= 覆盖。
get_filename_component(_default_root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(DART_ROOT "${_default_root}" CACHE PATH "业务仓库根目录（只读引用）")

# 复用业务目标。这里只是把业务工程当依赖引入，不修改它的任何声明。
add_subdirectory("${DART_ROOT}" "${CMAKE_BINARY_DIR}/dart-business")

# 业务工程在它自己的目录里 find_package(Threads)；导入目标不向父目录传播，
# 所以本工程要自己再查一次。
find_package(Threads REQUIRED)

add_library(dart_capi STATIC src/camera_port.cpp)
target_include_directories(dart_capi PUBLIC "${CMAKE_CURRENT_LIST_DIR}/include")
target_link_libraries(dart_capi PRIVATE dart_frame_owner dart_platform Threads::Threads)
target_compile_options(dart_capi PRIVATE
    -Wall -Wextra -Wpedantic -fno-exceptions -fno-rtti)
