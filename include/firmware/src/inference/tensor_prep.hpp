#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>

#include "camera/interface.hpp"

namespace dart::inference {

/* 模型输入的形状与语义。它描述的是张量，不是图像——和相机交付格式无关。 */
enum class Layout : std::uint8_t { kChw = 0, kHwc = 1 };
enum class DataType : std::uint8_t { kUint8 = 0, kFloat32 = 1 };

struct TensorDesc {
    std::uint32_t channels = 3;
    std::uint32_t height = 0;
    std::uint32_t width = 0;
    Layout layout = Layout::kChw;
    DataType dtype = DataType::kUint8;
    /* 归一化：pixel' = (pixel - mean) * scale，逐通道。 */
    std::array<float, 4> mean{};
    std::array<float, 4> scale{};
};

/* 相机视野通常不是模型输入的比例，取景方式要先定下来。 */
enum class FitMode : std::uint8_t {
    kStretch = 0,     /* 直接拉伸，最省事但会改变目标形状 */
    kCenterCrop = 1,  /* 居中裁剪再缩放，不引入边框 */
    kLetterbox = 2,   /* 等比缩放后补边，保持形状 */
};

struct CropBox {
    std::uint32_t x = 0;
    std::uint32_t y = 0;
    std::uint32_t width = 0;  /* 0 表示整幅 */
    std::uint32_t height = 0;
};

/* 帧 → 模型输入张量。
 *
 * 两段式：configure 在构造期把缩放/裁剪/填充/格式全部算完并固化成硬件配置，
 * run 在热路径上只换地址。把这堆参数放进 run 就等于每帧重建配置，加速没有意义。
 *
 * 输出缓冲由调用方预分配——张量是每次推理前被覆盖的工作区，只有一个消费者、
 * 寿命等于一次推理，和要跨多个消费者共享的帧不是一回事。
 *
 * 实现位于 k230/ 之下并链接 nncase 运行时，因此本接口刻意不引入任何厂商类型。
 */
class ITensorPreparer {
public:
    virtual ~ITensorPreparer() = default;

    virtual bool configure(
        const camera::FrameInfo& in, const TensorDesc& out, CropBox crop,
        FitMode fit) noexcept = 0;

    virtual std::expected<void, camera::Status>
        run(const camera::FrameView& in, std::span<std::byte> out) noexcept = 0;
};

/* 输出张量的字节数，供调用方分配工作区。 */
constexpr std::size_t tensor_bytes(const TensorDesc& desc) noexcept {
    const std::size_t element = desc.dtype == DataType::kFloat32 ? sizeof(float) : sizeof(std::uint8_t);
    return element * desc.channels * desc.height * desc.width;
}

} // namespace dart::inference
