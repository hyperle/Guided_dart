#pragma once

#include <cstdint>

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

/* 一次上电的运行时长：0 = 运行到 SIGINT/SIGTERM。 */
inline constexpr std::uint32_t kRunSeconds = 0;

/* 应用状态行周期。 */
inline constexpr std::uint32_t kStatusPeriodMs = 1000;

} // namespace dart::app::config
