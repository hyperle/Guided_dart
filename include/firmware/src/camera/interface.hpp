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
/* 固定白平衡增益（各通道相对量，绿色通道为 1.0）。
 *
 * 白平衡的**唯一真值在 ISP 参数文件**：板端 `/bin/sc132gs-1080x1280_manual.json`
 * 的 `CManualWb`，只在开机时解析，前提是 `pipe_ctrl` 的 `wb_enable`/`awb_enable`
 * 为 0（打开自适应会覆盖它）。见 `camera/README.md` 的"白平衡与色彩"。
 *
 * 这里保留增益只为一个用途：**不改固件**也能临时纠偏。`detection::ColorTable::Prepare()`
 * 建表时把桶中心 RGB 缩放到等效中性再换算 Lab（4096 项表只建一次，成本为零）；
 * 代价是只有识别侧生效——2D CSC 是纯矩阵、没有增益，录像画面不跟着变。
 *
 * 默认必须是 1:1:1：ISP 已经做过固定增益，这里再乘一次就是重复校正。
 * 板端实测（2026-11-30）：改 `CManualWb` 后重启，画面 R/G 由 1.105 变 1.836、
 * B/G 由 2.403 变 0.629，证明生效的是那份文件；其出厂值
 * `[1.1227, 1, 1, 2.5118]` 正是画面偏蓝的原因。换镜头/换光源/改曝光后要重测。 */
struct WhiteBalance {
    float r = 1.0F;
    float g = 1.0F;
    float b = 1.0F;
};

struct FrameInfo {
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    PixelFormat format = PixelFormat::kRgb565;
    float pixel_aspect = 1.0F;
    WhiteBalance white_balance{};
};

inline constexpr FrameInfo kFrameInfo{1080U, 1280U, PixelFormat::kRgb888, 1.0F};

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
    /* 取帧尝试次数：超时与失败也算一次。attempts - frames 就是没交付的次数。 */
    std::uint64_t attempts = 0;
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
     * 因此请求方始终知道自己看到的帧用的是哪个曝光。
     *
     * 曝光单位是**微秒**（物理量）。驱动内部按"行"量化（本传感器 1 行 = 6.1728 µs，
     * 增量 1/16 行 ≈ 0.386 µs），这层换算完全收在传感器适配层里，接口上看不到行。
     * 换成微秒之前，只有传感器自己知道 1 行值多少时间，标定脚本与上位机拿到"400"
     * 无法换算成物理量，标定工况也就没法写进文档。 */
    virtual void request_exposure(std::uint32_t exposure_us, std::uint32_t gain_milli) noexcept = 0;
    virtual std::uint32_t exposure_us() const noexcept = 0;
    virtual std::uint32_t gain_milli() const noexcept = 0;
};

struct FrameOwnerConfig {
    /* 启动后应用一次的固定曝光，单位微秒；0 保留传感器初始化值。
     * 2500 µs ≈ 旧的"400 行"（本传感器 1 行 = 6.1728 µs，120 fps 下一帧 8.33 ms）。
     * 1000 µs 以下属于短曝光，灯条标定常用 500 µs 一档。 */
    std::uint32_t initial_exposure_us = 2500;
    std::uint32_t initial_gain_milli = 0;
    std::uint32_t acquire_timeout_ms = 200;
    std::uint32_t convert_timeout_ms = 20;
    /* 连续取帧失败达到这个数就停止采集。 */
    std::uint32_t max_consecutive_errors = 8;
    /* 连续取帧超时达到这个数就停止采集。超时本身是正常现象（传感器没出帧），
     * 但驱动处于坏状态时 dump 会一直被立刻判超时，没有上限就会无限空转：
     * 板上实测过控制台被 VB 报错刷屏、CPU 被吃满。默认值 ≈ 2 分钟。 */
    std::uint32_t max_consecutive_timeouts = 600;
    /* bring-up 阶段回调（可为空）：每次设备调用之前触发一次，参数是编译期字面量。
     * 板端 bring-up 卡死或崩在内核里时，日志里最后一条 stage 就是出事的位置。 */
    void (*trace)(void* context, const char* stage) noexcept = nullptr;
    void* trace_context = nullptr;
};

/* 进程内唯一的 VICAP / 2D 所有者与采集线程。consumer 必须活得比返回值久。 */
std::expected<std::unique_ptr<FrameSource>, Status>
    create_frame_owner(const FrameOwnerConfig& config, FrameConsumer& consumer);

} // namespace dart::camera
