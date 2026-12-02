#pragma once

#include <cstdint>

#include "camera/interface.hpp"
#include "recorder/config.hpp"

/* 应用装配的编译期配置：本次构建装哪些组件、路径与板级事实都在这里。
 *
 * 这里出现的每个值都是唯一真值：组件自身参数的默认值住在各自的 Config 类型
 * （camera::FrameOwnerConfig、recorder::Config、component::ServoConfig、
 * detection::Detect::Config、imu::OwnerConfig），装配层不复制、也不从 argv 改写。
 * 进程不读 argv：运行时长、参数与路径全部编译期确定。 */
namespace dart::app::config {

/* 组件装配开关。关掉一个组件就等于本次构建没有它；没有运行期开关。 */
inline constexpr bool kEnableVision = true;
inline constexpr bool kEnablePwm = true;
inline constexpr bool kEnableRecorder = true;
inline constexpr bool kEnableWifi = false;
inline constexpr bool kEnableImu = false;
/* 需要 IMU 加速度触发录像；零值表示未标定，开启前必须实测门限。 */
inline constexpr bool kEnableAutoRecord = false;

/* 运行期资源路径（不是组件算法参数）。空字符串表示关闭该输出。 */
inline constexpr const char* kLogPath = "/data/app/logs/dart_app.log";
inline constexpr bool kLogConsole = false;
inline constexpr const char* kDetectionCsv = "/data/app/records/detection.csv";
inline constexpr const char* kServoCsv = "/data/app/records/servo.csv";
inline constexpr const char* kRecordRoot = "/data/app/records";
inline constexpr const char* kImuLogPath = "/data/app/logs/imu.log";
inline constexpr const char* kWifiConfig = "/data/app/wifi.conf";
inline constexpr const char* kWifiPauseFile = "/sdcard/app/control/stream.pause";

/* 板级事实：IMU 接线（与 board/k230.cpp 的时序参数配套，仅 kEnableImu 时使用）。 */
inline constexpr int kImuBus = 1;
inline constexpr int kImuCs = 14;
inline constexpr bool kImuIgnoreId = false;

/* 自动录像触发门限（仅 kEnableAutoRecord 时使用；0 = 未标定）。 */
inline constexpr std::uint32_t kTriggerAccel = 0; /* m/s² */
inline constexpr std::uint32_t kTriggerMs = 0;
inline constexpr std::uint32_t kTriggerDurationMs = 0;

/* 一次上电的运行时长：0 = 运行到 SIGINT/SIGTERM。
 * 测量轮用非零值让每轮自动干净收尾（launcher 拉起的实例无法从 msh Ctrl-C）。 */
inline constexpr std::uint32_t kRunSeconds = 30;

/* 应用状态行周期。 */
inline constexpr std::uint32_t kStatusPeriodMs = 1000;

/* ---------------------------------------------------------------- 录像策略 */

/* 逐帧 JPEG：1080×1280、硬件 VENC MJPEG，每帧一个 .jpg 文件。
 * 板端实测（board_jpeg_rate，1088×1280）：编码 5.2~5.3 ms/帧（上限约 190 fps），
 * q_factor=20 时单帧约 218 KiB ⇒ 30 fps 只需 6.4 MiB/s，落在存储实测 9.5 MiB/s 之内。
 * 逐帧 PNG 同分辨率是 208~229 ms/帧，因此录像格式选 JPEG。 */
inline constexpr recorder::ImageFormat kRecordFormat = recorder::ImageFormat::kH264;
/* MJPEG 画质档位（q_factor，1..99）：这颗 VENC 上数值越大文件越小。 */
inline constexpr std::uint32_t kRecordJpegQuality = 20;
/* 目标录像帧率。相机交付 120 fps，采样按本值降频。
 * 彩色 1080×1280 PNG 在板上实测约 208~229 ms/帧（板端探针 board_png_rate），
 * 所以这里先按 2 fps 起测：先确认识别帧率与录像是否互相挤占，再往上调。 */
inline constexpr std::uint32_t kRecordFps = 30;
/* 队列槽数：每槽一帧编码上界（JPEG 512 KiB），是内存预算的主要项。 */
inline constexpr std::uint32_t kRecordQueueSlots = 6;

/* ------------------------------------------------------------ 录像容量保护 */

/* 单个会话的字节上限。撞顶会正常关闭会话（limit_reached），不会写满存储。 */
inline constexpr std::uint64_t kRecordSessionBytes = 400ULL * 1024ULL * 1024ULL;
/* 整个数据分区的已用字节上限（含日志、旧会话与其它文件）。 */
inline constexpr std::uint64_t kRecordStorageBytes = 1536ULL * 1024ULL * 1024ULL;
/* 保留的会话数：开新会话前删掉更旧的 rec_NNNN（0 = 从不删除）。 */
inline constexpr std::uint32_t kRecordKeepSessions = 2;

/* 逐帧 PNG 每写一帧就复核一次剩余空间：一帧就是一次独立的文件创建，
 * 检查间隔大于 1 会让"预留余量"按帧数被穿透。 */
inline constexpr std::uint32_t kRecordSpaceCheckFrames = 1;

/* 录像配置本身：几何与格式来自编译期常量，其余沿用 recorder::Config 默认值；
 * 这里只做装配，不复制参数真值。 */
constexpr recorder::Config recording_config() noexcept {
    recorder::Config config{};
    config.width = camera::kFrameInfo.width;
    config.height = camera::kFrameInfo.height;
    config.image_format = kRecordFormat;
    config.fps = kRecordFps;
    config.jpeg_quality = kRecordJpegQuality;
    config.queue_slots = kRecordQueueSlots;
    config.storage_check_frames = kRecordSpaceCheckFrames;
    config.keep_sessions = kRecordKeepSessions;
    config.max_file_bytes = kRecordSessionBytes;
    config.output_directory = kRecordRoot;
    /* /data 上的总量上限；其它根目录不做总量约束（只留物理余量）。 */
    constexpr std::string_view root{kRecordRoot};
    if constexpr (root == "/data" || root.starts_with("/data/"))
        config.max_storage_bytes = kRecordStorageBytes;
    return config;
}

inline constexpr recorder::Config kRecordingConfig = recording_config();

/* 录像的内存开销**不做编译期预算**。
 *
 * 曾经这里有一套 `memory_budget.hpp` 的模型 + static_assert，按 PNG 路径推导槽位
 * 大小。换成 H264 之后没重推，模型比实际小 2.04×（6 槽少算 8.66 MB），断言等于失效，
 * 还每次启动打一条假 ERROR。更关键的是：板端真正踩到的内存故障是**所有权/API 语义**
 * （驱动忽略 buffer_pool_id 导致同尺寸池建两份、MMZ 总量只有 69 MB、通道块每加一块
 * 就多 4.18 MB 映射），编译期算术模型看不见这些。
 *
 * 现在的做法是"只实测、不预算"：启动时打印 platform::query_memory() 的页池/内核堆
 * 实测值与录像自己上报的真实占用（`op=memory`），内存不足时录像初始化失败、
 * 记 `action=disable_record` 后进程继续跑。两条硬边界（本固件实测）：
 *   用户页池 ≈ 45.9 MB（46,059,520 B，canmv_misc 读页）
 *   MMZ      = 69 MB（70,656 KB，zone 0x03A00000–0x07EFFFFF）
 */

} // namespace dart::app::config
