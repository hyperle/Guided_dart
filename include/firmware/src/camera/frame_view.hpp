#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <span>

namespace dart::camera {

/* 一帧的像素布局。相机对外只交付 kRgb565；kRgb888 只用于后端内部的
 * 原始帧（ISP 通道输出）描述，kY8 由消费者在工作区里自行产生。
 */
enum class PixelFormat : std::uint8_t {
    kY8 = 0,
    kRgb565 = 1,
    kRgb888 = 2,
};

constexpr std::uint32_t bytes_per_pixel(PixelFormat format) noexcept {
    return format == PixelFormat::kRgb565 ? 2U : (format == PixelFormat::kRgb888 ? 3U : 1U);
}

/* 帧的硬件描述（可选）：把帧再交给硬件（2D CSC、VENC）时才需要。
 * 只由相机交付池填写；检测器不读、也不应依赖它的语义。
 * 物理地址与池号用来让下游把同一块内存直接送进硬件，避免整帧拷贝。 */
struct FrameHardware {
    std::uint64_t physical = 0;    /* 第一平面物理地址；0 表示没有硬件描述 */
    std::uint32_t pool_id = 0;     /* 所属 VB 池（相机 2D 输出池） */
    std::uint32_t coded_width = 0; /* 硬件可读的行像素数（16 对齐，>= width） */
};

/* 只读帧视图。stride 是**真实**行跨度：ISP 和 2D 引擎都会按对齐填充行尾，
 * 所以它可能大于 width * bytes_per_pixel(format)。消费者不得假设密集存储。
 *
 * 视图本身不拥有像素：像素由相机池中的一块持有，有效期等于其 FrameLease。
 */
class FrameView {
public:
    std::span<const std::byte> pixels{};
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::uint32_t stride = 0; /* 字节，含对齐填充 */
    PixelFormat format = PixelFormat::kRgb565;
    /* 帧身份：池槽的单调计数。缺口说明该次取帧没有拿到帧，可据此发现丢帧。 */
    std::uint64_t sequence = 0;
    std::uint64_t source_pts = 0; /* SDK 原始值；timebase 未标定 */
    bool source_pts_timebase_validated = false;
    /* 本机单调时钟的接收时刻，不是曝光时刻。 */
    std::chrono::microseconds received{};
    /* 可选：让下游把帧直接送硬件。检测器不使用这些字段。 */
    FrameHardware hardware{};

    std::uint32_t row_bytes() const noexcept { return width * bytes_per_pixel(format); }

    /* 几何与缓冲一致：每一行的每个像素都落在 pixels 内。 */
    bool valid() const noexcept {
        if (width == 0 || height == 0 || pixels.data() == nullptr)
            return false;
        const std::uint64_t row = static_cast<std::uint64_t>(row_bytes());
        return stride >= row
            && static_cast<std::uint64_t>(height - 1U) * stride + row <= pixels.size();
    }

    /* 每帧检查一次 valid() 之后使用；row() 本身不做越界检查。 */
    const std::byte* row(std::uint32_t y) const noexcept {
        return pixels.data() + static_cast<std::size_t>(y) * stride;
    }
};

} // namespace dart::camera
