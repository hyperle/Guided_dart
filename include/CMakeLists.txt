# ===========================================================================
# include/ —— 当前 L3/L2 接口和实现库目标
#
# 当前 camera/、spi/、imu/ 等下层库目标集中在本文件声明。
# 各目录是否需要说明文档，按实际使用需要决定。
# 本文件里的路径一律以 include/ 为基准，通过下面的模块目录变量拼接。
#
# 节的先后顺序有意义：spi/ 声明 DART_IMU_K230 并提供 dart_iim42652，imu/ 的
# C++ 适配器链接它，因此 spi 一节必须排在 imu 之前。
# ===========================================================================

set(_dart_include "${CMAKE_CURRENT_SOURCE_DIR}/firmware/include")
set(_dart_src "${CMAKE_CURRENT_SOURCE_DIR}/firmware/src")
set(_camera_dir "${_dart_src}/camera")
set(_spi_dir "${_dart_src}/spi")
set(_imu_dir "${_dart_src}/imu")

# ---------------------------------------------------------------------------
# inference —— 模型输入预处理契约
#
# 只有接口，header-only：实现走 nncase 的 AI2D（帧 → 张量、resize/crop/pad/
# 归一化），等模型接入时再落，且不在 dart_camera_* 的依赖里——相机不该知道
# 模型想要什么形状。
# ---------------------------------------------------------------------------
add_library(dart_inference_types INTERFACE)
target_include_directories(dart_inference_types INTERFACE
    "${PROJECT_SOURCE_DIR}" "${_dart_src}" "${_dart_include}")
target_compile_features(dart_inference_types INTERFACE cxx_std_23)
target_link_libraries(dart_inference_types INTERFACE dart_camera_types)

# ---------------------------------------------------------------------------
# camera —— 只读帧契约 + K230 硬件层 + 交付池
#
# 硬件层全部是 C++ 类：Vicap / NonAi2d / SensorSc132gs 各自独占一个硬件块，
# 由 FrameOwner 串成一条采集线程。没有 C ABI、没有 ABI 版本握手、没有运行期
# 传感器探测：几何、格式与型号都在编译期固定。
# ---------------------------------------------------------------------------
option(DART_CAMERA_K230 "Build the K230 camera hardware layer" OFF)

# 只读帧视图与交付契约：header-only、不含 SDK、不含厂商头。
# 检测、录像、推流只依赖它拿帧，不链接硬件层。
add_library(dart_camera_types INTERFACE)
# status.h 是全仓共享的 C 状态词汇，随契约一起传播给消费者。
target_include_directories(dart_camera_types INTERFACE
    "${PROJECT_SOURCE_DIR}" "${_dart_src}" "${_dart_include}")
target_compile_features(dart_camera_types INTERFACE cxx_std_23)

if(DART_CAMERA_K230)
    if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "riscv")
        message(FATAL_ERROR "DART_CAMERA_K230 requires a RISC-V cross toolchain")
    endif()
    set(K230_MPP_LIB_DIR "${K230_SDK_ROOT}/src/rtsmart/mpp/userapps/lib"
        CACHE PATH "K230 MPP static library directory")
    foreach(_library vicap vb sensor isp sys framework)
        if(NOT EXISTS "${K230_MPP_LIB_DIR}/lib${_library}.a")
            message(FATAL_ERROR "Missing K230 MPP library: lib${_library}.a")
        endif()
    endforeach()
    if(NOT EXISTS "${K230_LINK_SCRIPT}")
        message(FATAL_ERROR "Missing RT-Smart linker script: ${K230_LINK_SCRIPT}")
    endif()

    # 硬件层只有头文件（三个类各自独占一个硬件块，实现在类里内联）。
    # SDK 编译配置与 MPP 归档随它传播给唯一的消费者 dart_frame_owner。
    add_library(dart_camera_k230 INTERFACE)
    target_link_libraries(dart_camera_k230 INTERFACE dart_camera_types k230_rtos_app
        -Wl,--start-group
        "${K230_MPP_LIB_DIR}/libvicap.a"
        "${K230_MPP_LIB_DIR}/libvb.a"
        "${K230_MPP_LIB_DIR}/libsensor.a"
        "${K230_MPP_LIB_DIR}/libisp.a"
        "${K230_MPP_LIB_DIR}/libsys.a"
        "${K230_MPP_LIB_DIR}/libframework.a"
        # 本 SDK 把 NONAI_2D 的实现编进了 libvenc.a（kd_mpi_nonai_2d_*），
        # 采集链必须带上它，否则 frame_owner 在只链相机库的目标里链接失败。
        "${K230_MPP_LIB_DIR}/libvenc.a"
        -Wl,--end-group pthread m)

    # 采集线程与交付池：进程内唯一的 VICAP / 2D 调用线程。
    dart_add_cpp_library(dart_frame_owner "${_camera_dir}/frame_owner.cpp")
    target_link_libraries(dart_frame_owner PUBLIC dart_camera_k230 Threads::Threads)
endif()


# ---------------------------------------------------------------------------
# spi —— 底层 C 封装：IIM-42652 SPI 硬件驱动
#
# iim42652.h 是稳定 C ABI（只有固定宽度整数和 POD），iim42652.c 是本仓库唯一
# 包含 K230 SDK 厂商头（drv_spi）的翻译单元，负责 SPI 总线
# 句柄、寄存器配置、原始值换算和厂商状态码翻译。本模块不引入 C++。
# ---------------------------------------------------------------------------
option(DART_IMU_K230 "Build the K230 IIM-42652 SPI backend" OFF)

if(DART_IMU_K230)
    if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "riscv")
        message(FATAL_ERROR "DART_IMU_K230 requires a RISC-V cross toolchain")
    endif()
    add_library(dart_iim42652 STATIC "${_spi_dir}/iim42652.c")
    # 驱动按 C 数据面约束编译：显式 gnu11，严格告警。
    target_compile_options(dart_iim42652 PRIVATE -Wall -Wextra -Wpedantic -std=gnu11)
    target_include_directories(dart_iim42652 PUBLIC "${_dart_src}")
    target_link_libraries(dart_iim42652 PRIVATE k230_rtos_app m)
endif()

# ---------------------------------------------------------------------------
# imu —— 设备抽象（IImu）、估计器与 K230 适配器
#
# 纯 C++，不含厂商头文件：
#   sample.hpp / interface.hpp   IMU 数据类与抽象接口
#   estimator.cpp               姿态/速度估计器，纯计算、无分配
#   k230/iim42652.cpp            C 驱动到 IImu 的适配器
# ---------------------------------------------------------------------------
dart_add_cpp_library(dart_imu
    "${_imu_dir}/math_types.hpp" "${_imu_dir}/sample.hpp"
    "${_imu_dir}/interface.hpp" "${_imu_dir}/estimator.cpp")
if(DART_IMU_K230)
    dart_add_cpp_library(dart_imu_k230 "${_imu_dir}/k230/iim42652.cpp")
    target_link_libraries(dart_imu_k230 PUBLIC dart_imu dart_iim42652)
endif()


# ---------------------------------------------------------------------------
# PWM: platform-neutral device interface and independent output task.
# Vendor headers stay in the board backend, below L4.
# ---------------------------------------------------------------------------
option(DART_PWM_K230 "Build the K230 four-channel servo PWM backend" ${DART_CAMERA_K230})

# Process, filesystem and logging modules do not select any device backend.
file(GLOB_RECURSE _platform_sources CONFIGURE_DEPENDS
    "${_dart_src}/system/*.cpp" "${_dart_src}/logging/*.cpp" "${_dart_src}/storage/*.cpp")
dart_add_cpp_library(dart_platform ${_platform_sources})
target_link_libraries(dart_platform PUBLIC Threads::Threads)

# IMU service owner: one device, one sampling session, one latest-pose port.
dart_add_cpp_library(dart_imu_logging "${_imu_dir}/session.cpp")
target_link_libraries(dart_imu_logging PUBLIC dart_imu dart_platform Threads::Threads)
dart_add_cpp_library(dart_imu_owner "${_imu_dir}/owner.cpp")
target_link_libraries(dart_imu_owner PUBLIC dart_imu_logging dart_platform Threads::Threads)

# 只有一个接口头和它的内联校验；没有需要独立编译单元的实现。
add_library(dart_pwm INTERFACE)
target_include_directories(dart_pwm INTERFACE "${PROJECT_SOURCE_DIR}" "${_dart_src}")
target_compile_features(dart_pwm INTERFACE cxx_std_23)
if(DART_PWM_K230)
    if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "riscv")
        message(FATAL_ERROR "DART_PWM_K230 requires a RISC-V cross toolchain")
    endif()
    dart_add_cpp_library(dart_pwm_k230 "${_dart_src}/pwm/k230/output.cpp")
    target_link_libraries(dart_pwm_k230 PUBLIC dart_pwm PRIVATE k230_rtos_app)
endif()

# 板级工厂的链接聚合：只把设备抽象库凑齐，本身不再声明设备选择契约
# （相机型号已在编译期固定，没有运行期工厂回调）。
add_library(dart_device_services INTERFACE)
target_include_directories(dart_device_services INTERFACE "${PROJECT_SOURCE_DIR}" "${_dart_src}")
target_link_libraries(dart_device_services INTERFACE dart_camera_types dart_imu dart_pwm dart_platform)

# Shared recording values and DBV decoding have no execution loop.
file(GLOB_RECURSE _recording_sources CONFIGURE_DEPENDS "${_dart_src}/recorder/*.cpp")
list(FILTER _recording_sources EXCLUDE REGEX "/k230/")
dart_add_cpp_library(dart_recording_formats ${_recording_sources})
if(CMAKE_CROSSCOMPILING)
    set(DART_ZLIB_INCLUDE_DIR "${K230_SDK_ROOT}/src/rtsmart/libs/3rd-party/libwebsockets/libwebsockets/win32port/zlib"
        CACHE PATH "SDK zlib headers (stable zlib 1.x ABI)")
    set(DART_ZLIB_LIBRARY "${K230_SDK_ROOT}/src/rtsmart/libs/opencv/lib/opencv4/3rdparty/libzlib.a"
        CACHE FILEPATH "RT-Smart zlib static library")
    if(NOT EXISTS "${DART_ZLIB_INCLUDE_DIR}/zlib.h" OR NOT EXISTS "${DART_ZLIB_LIBRARY}")
        message(FATAL_ERROR "PNG recording needs DART_ZLIB_INCLUDE_DIR and DART_ZLIB_LIBRARY")
    endif()
    add_library(dart_zlib INTERFACE)
    target_include_directories(dart_zlib SYSTEM INTERFACE "${DART_ZLIB_INCLUDE_DIR}")
    target_link_libraries(dart_zlib INTERFACE "${DART_ZLIB_LIBRARY}")
else()
    find_package(ZLIB REQUIRED)
    add_library(dart_zlib ALIAS ZLIB::ZLIB)
endif()
target_link_libraries(dart_recording_formats PUBLIC dart_zlib)
if(DART_CAMERA_K230)
    dart_add_cpp_library(dart_video_encoder_k230
        "${_dart_src}/recorder/k230/h264.cpp" "${_dart_src}/recorder/k230/jpeg.cpp")
    target_link_libraries(dart_video_encoder_k230 PUBLIC dart_recording_formats
        PRIVATE k230_rtos_app "${K230_MPP_LIB_DIR}/libvenc.a"
        "${K230_MPP_LIB_DIR}/libvb.a" "${K230_MPP_LIB_DIR}/libsys.a")
endif()

# JPEG CPU data plane and bounded streaming workers. Device selection is injected.
add_library(dart_streaming_data STATIC
    "${_dart_src}/streaming/jpeg.c" "${_dart_src}/streaming/http.c")
target_include_directories(dart_streaming_data PUBLIC "${_dart_include}" "${_dart_src}")
target_compile_features(dart_streaming_data PUBLIC c_std_11)
target_compile_options(dart_streaming_data PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(dart_streaming_data PUBLIC m)
dart_add_cpp_library(dart_streaming "${_dart_src}/streaming/interface.cpp"
    "${_dart_src}/streaming/session.cpp")
target_link_libraries(dart_streaming PUBLIC dart_camera_types dart_streaming_data Threads::Threads)
option(DART_WIFI_K230 "Build the SDIO Wi-Fi streaming transport" ${DART_CAMERA_K230})
if(DART_WIFI_K230)
    if(NOT CMAKE_CROSSCOMPILING OR NOT CMAKE_SYSTEM_PROCESSOR MATCHES "riscv")
        message(FATAL_ERROR "DART_WIFI_K230 requires a RISC-V cross toolchain")
    endif()
    add_library(dart_wifi_radio STATIC "${_dart_src}/streaming/k230/radio.c")
    target_link_libraries(dart_wifi_radio PRIVATE k230_rtos_app)
    target_include_directories(dart_wifi_radio PRIVATE "${_dart_src}")
    target_include_directories(dart_wifi_radio SYSTEM PRIVATE
        "${_hal_root}/include"
        "${K230_SDK_ROOT}/src/rtsmart/libs/rtsmart_hal/components/netmgmt")
    target_compile_options(dart_wifi_radio PRIVATE -Wall -Wextra -Wpedantic)
    dart_add_cpp_library(dart_streaming_k230 "${_dart_src}/streaming/k230/transport.cpp")
    target_link_libraries(dart_streaming_k230 PUBLIC dart_streaming
        PRIVATE dart_wifi_radio k230_rtos_app netmgmt)
endif()

# The composition root selects actual backends only when they are enabled.
dart_add_cpp_library(dart_board "${_dart_src}/board/k230.cpp")
target_link_libraries(dart_board PUBLIC dart_device_services dart_imu_logging dart_streaming)
if(DART_CAMERA_K230)
    target_link_libraries(dart_board PUBLIC dart_frame_owner)
    target_compile_definitions(dart_board PRIVATE DART_APP_VIDEO_K230=1)
    target_link_libraries(dart_board PUBLIC dart_video_encoder_k230)
endif()
if(DART_WIFI_K230)
    target_compile_definitions(dart_board PRIVATE DART_APP_WIFI_K230=1)
    target_link_libraries(dart_board PUBLIC dart_streaming_k230)
endif()
if(DART_PWM_K230)
    target_compile_definitions(dart_board PRIVATE DART_APP_PWM_K230=1)
    target_link_libraries(dart_board PUBLIC dart_pwm_k230)
endif()
if(DART_IMU_K230)
    target_compile_definitions(dart_board PRIVATE DART_APP_IMU_K230=1)
    target_link_libraries(dart_board PUBLIC dart_imu_k230)
endif()

# ---------------------------------------------------------------------------
# 编辑器用的编译命令（不产出制品）
#
# 板端目标只在交叉配置下存在，所以 host 配置里这些源文件拿不到编译命令，
# clangd 就无法解析它们包含的厂商头（mpi_*、k_*、drv_*、nncase）。本目标只
# 负责产出命令：EXCLUDE_FROM_ALL、不编译、不链接、无产物。SDK 路径由
# k230_rtos_app 解析，这里不硬编码。
# ---------------------------------------------------------------------------
option(DART_EDITOR_COMMANDS "Emit compile commands for SDK-dependent sources" ON)

if(DART_EDITOR_COMMANDS)
    set(_editor_sources)
    set(_editor_c_headers)
    set(_editor_cxx_headers)

    if(NOT DART_CAMERA_K230)
        # dart_app 只在 DART_CAMERA_K230 下存在；host 配置里补上入口的编译命令，
        # 否则 clangd 只能从别的源文件推断命令。
        list(APPEND _editor_sources
            "${_camera_dir}/frame_owner.cpp"
            "${PROJECT_SOURCE_DIR}/src/app/main.cpp"
            "${_dart_src}/recorder/k230/h264.cpp")
        list(APPEND _editor_cxx_headers
            "${_camera_dir}/k230/vicap.hpp"
            "${_camera_dir}/k230/nonai_2d.hpp"
            "${_camera_dir}/k230/sensor_sc132gs.hpp"
            "${_dart_src}/inference/tensor_prep.hpp"
            "${_dart_src}/recorder/k230/h264.hpp")
    endif()
    if(NOT DART_PWM_K230)
        list(APPEND _editor_sources "${_dart_src}/pwm/k230/output.cpp")
        list(APPEND _editor_cxx_headers "${_dart_src}/pwm/k230/output.hpp")
    endif()
    if(NOT DART_WIFI_K230)
        list(APPEND _editor_sources
            "${_dart_src}/streaming/k230/transport.cpp"
            "${_dart_src}/streaming/k230/radio.c")
        list(APPEND _editor_c_headers "${_dart_src}/streaming/k230/radio.h")
    endif()
    if(NOT DART_IMU_K230)
        list(APPEND _editor_sources
            "${_spi_dir}/iim42652.c"
            "${_imu_dir}/k230/iim42652.cpp")
        list(APPEND _editor_c_headers "${_spi_dir}/iim42652.h")
    endif()

    if(_editor_sources)
        add_library(dart_editor_commands OBJECT EXCLUDE_FROM_ALL ${_editor_sources})
        target_link_libraries(dart_editor_commands PRIVATE k230_rtos_app)
        target_compile_features(dart_editor_commands PRIVATE cxx_std_23)
        target_compile_options(dart_editor_commands PRIVATE
            -Wall -Wextra -Wpedantic
            $<$<COMPILE_LANGUAGE:C>:-std=gnu11>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions;-fno-rtti>)
        target_include_directories(dart_editor_commands PRIVATE
            "${PROJECT_SOURCE_DIR}" "${_dart_src}" "${_dart_include}" "${_hal_root}/include")
        # 头文件本身没有编译命令，标记语言后 clangd 才会拿到本目标的包含路径。
        if(_editor_c_headers)
            set_source_files_properties(${_editor_c_headers} PROPERTIES LANGUAGE C)
            target_sources(dart_editor_commands PRIVATE ${_editor_c_headers})
        endif()
        if(_editor_cxx_headers)
            set_source_files_properties(${_editor_cxx_headers} PROPERTIES LANGUAGE CXX)
            target_sources(dart_editor_commands PRIVATE ${_editor_cxx_headers})
        endif()
    endif()
endif()
