#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>

#include "camera/frame_view.hpp"

namespace dart::recorder {

// One encode call produces one complete access unit, including any codec headers.
// Returned bytes belong to the encoder until the next encode/reset. The input is
// only borrowed during encode; no camera lease is retained by the device adapter.
class IVideoEncoder {
public:
    virtual ~IVideoEncoder() = default;
    /* quality 只有静止图像编码器（MJPEG 的 q_factor，1..99）会用；
     * 视频编码器忽略它。0 表示编码器的默认档位。 */
    virtual bool prepare(std::uint32_t width, std::uint32_t height, std::uint32_t fps,
                         std::uint32_t quality = 0) noexcept = 0;
    // Bound for a complete access unit after prepare(), including codec headers.
    virtual std::size_t max_output_bytes() const noexcept = 0;
    virtual bool reset() noexcept = 0;
    /* 两段式：absorb() 是唯一允许读相机像素的一步（可以含硬件 CSC），返回后
     * 调用方即可归还相机租约；encode() 只处理编码器自己吸收过的缓冲。
     *
     * 为什么必须分段：相机通道只有 kChannelBuffers 块缓冲，租约多占一块就让
     * VICAP 拿不到可写的块。板上实测（2026-11-30，1080×1280/120 fps）：一次调用
     * 里连做 2D CSC + H264 编码（约 20 ms/帧）时相机交付掉到 41 fps；拆开并在
     * absorb() 之后立即归还租约，交付回到 113 fps。 */
    virtual bool absorb(const camera::FrameView& frame) noexcept = 0;
    virtual std::span<const std::byte> encode() noexcept = 0;
    /* 便利入口：两步连做（等价于旧的一次调用语义）。 */
    std::span<const std::byte> encode(const camera::FrameView& frame) noexcept {
        return absorb(frame) ? encode() : std::span<const std::byte>{};
    }
};

using VideoEncoderFactory = std::unique_ptr<IVideoEncoder> (*)() noexcept;

} // namespace dart::recorder
