#pragma once

#include <cstdint>
#include <expected>
#include <memory>

#include "camera/frame_lease.hpp"
#include "camera/frame_view.hpp"
#include "status.h"

namespace dart::camera {

/* 相机统一失败的形状：站点码 + 厂商原生码。与 streaming::Error 同构，
 * 分类由调用点决定，不额外维护一套错误种类枚举。
 */
struct Status {
    dart_status_t code = DART_OK;
    std::int32_t native = 0; /* 厂商返回码；没有时为 0 */
};

/* 交付几何与格式在编译期固定：SC132GS 原生 1080×1280，ISP 不缩放，
 * NONAI_2D 只换格式，因此像素是方的。运行期不查询、不校验。
 */
struct FrameInfo {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    PixelFormat format = PixelFormat::kRgb565;
    float pixel_aspect = 1.0F;
};

inline constexpr FrameInfo kFrameInfo{1080U, 1280U, PixelFormat::kRgb565, 1.0F};

/* 交付池的槽数：识别双缓冲 2 + 录像 1 + 推流 1。
 * 这也是"识别满帧率"的预算来源：识别从拿到帧到交还必须在一个帧周期内完成。
 */
inline constexpr std::uint32_t kFrameSlots = 4;

/* 采集线程对外的三个端口。
 *
 * on_frame 在采集线程上调用，只允许入队（不可阻塞、不可 I/O）；
 * release_frame / try_offer 可在任意线程调用，实现方只做非阻塞动作。
 */
class FrameConsumer {
public:
    virtual ~FrameConsumer() = default;
    /* 返回 false 表示不收这一帧，租约随即归还（按策略丢帧）。 */
    virtual bool on_frame(FrameLease&& lease) noexcept = 0;
};

class FrameReleasePort {
public:
    virtual ~FrameReleasePort() = default;
    virtual void release_frame(FrameLease&& lease) noexcept = 0;
};

/* 下游接收端口（录像、推流）。返回 false 时**不得**移动租约，
 * 由转交方继续找下一个接收者；全拒就让租约析构（池槽入队归还）。
 */
class FrameOfferPort {
public:
    virtual ~FrameOfferPort() = default;
    virtual bool try_offer(FrameLease&& lease) noexcept = 0;
};

struct FrameStats {
    std::uint64_t frames = 0;
    std::uint64_t timeouts = 0;
    std::uint64_t exhausted = 0;
    std::uint64_t dropped = 0;
    std::uint64_t errors = 0;
};

/* 相机对外的组件接口。实现留在 frame_owner.cpp，调用方只经由本接口和
 * create_frame_owner()，因此组件的内部形状（硬件类、线程、池）不外露。
 */
class FrameSource {
public:
    virtual ~FrameSource() = default;
    virtual std::expected<void, Status> start() = 0;
    /* 仍有租约在外时返回 DART_E_BUSY：停流要求消费者先停止并交还帧。 */
    virtual std::expected<void, Status> stop() = 0;
    virtual FrameStats stats() const noexcept = 0;

    /* 曝光/增益请求。任意线程可调：只写请求槽，由采集线程在下一帧前生效，
     * 因此请求方始终知道自己看到的帧用的是哪个曝光。 */
    virtual void request_exposure(std::uint32_t lines, std::uint32_t gain_milli) noexcept = 0;
    virtual std::uint32_t exposure_lines() const noexcept = 0;
    virtual std::uint32_t gain_milli() const noexcept = 0;
};

struct FrameOwnerConfig {
    /* 启动后应用一次的固定曝光；0 保留传感器初始化值。 */
    std::uint32_t initial_exposure_lines = 400;
    std::uint32_t initial_gain_milli = 0;
    std::uint32_t acquire_timeout_ms = 200;
    std::uint32_t convert_timeout_ms = 20;
    /* 连续取帧失败达到这个数就停止采集。 */
    std::uint32_t max_consecutive_errors = 8;
};

/* 进程内唯一的 VICAP / 2D 所有者与采集线程。consumer 必须活得比返回值久。 */
std::expected<std::unique_ptr<FrameSource>, Status>
    create_frame_owner(const FrameOwnerConfig& config, FrameConsumer& consumer);

} // namespace dart::camera
