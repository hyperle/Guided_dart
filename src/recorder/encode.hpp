#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <new>
#include <span>
#include <zlib.h>

#include "camera/frame_view.hpp"
#include "recorder/config.hpp"
#include "recorder/encoding/encoders.hpp"
#include "recorder/encoding/pixels.hpp"

namespace dart::recorder {

// Views refer either to the held camera frame or to this encoder's workspace.
// They remain valid until the next encode/reset; borrowed_input retains the lease.
// Camera frames are Y8 or RGB565. The video encoder takes either directly (color
// H.264); the still-image formats store luma, converted here from RGB565.
class Encoder final {
public:
    using Image = EncodedImage;

    explicit Encoder(const Config& config) noexcept : config_(config) {}
    bool prepare() noexcept {
        /* 逐帧 JPEG：硬件 VENC MJPEG，输入由编码器自己做 NV12 转换。 */
        if (config_.image_format == ImageFormat::kJpeg) {
            jpeg_ = config_.jpeg_encoder_factory != nullptr ? config_.jpeg_encoder_factory() : nullptr;
            return jpeg_ && jpeg_->prepare(config_.width, config_.height, config_.fps,
                                           config_.jpeg_quality);
        }
        if (config_.image_format == ImageFormat::kH264) {
            video_ = config_.video_encoder_factory != nullptr ? config_.video_encoder_factory() : nullptr;
            return video_ && video_->prepare(config_.width, config_.height, config_.fps);
        }
        /* Color PNG reads RGB565 rows directly, so no luma workspace is kept. */
        if (config_.image_format == ImageFormat::kPngColor)
            return png_.prepare(config_.width, config_.height, true);
        luma_.reset(new (std::nothrow) std::byte[static_cast<std::size_t>(config_.width) * config_.height]);
        if (!luma_) return false;
        if (config_.image_format == ImageFormat::kPng
            || config_.image_format == ImageFormat::kPngStream)
            return png_.prepare(config_.width, config_.height);
        if (config_.image_format == ImageFormat::kDbv)
            return binary_.prepare(config_.width, config_.height, config_.pbm_threshold);
        const bool pbm = config_.image_format == ImageFormat::kPbm;
        const int length = pbm
            ? std::snprintf(header_, sizeof(header_), "P4\n%u %u\n", config_.width, config_.height)
            : std::snprintf(header_, sizeof(header_), "P5\n%u %u\n255\n", config_.width, config_.height);
        if (length <= 0 || static_cast<std::size_t>(length) >= sizeof(header_)) return false;
        header_bytes_ = static_cast<std::size_t>(length);
        if (pbm) {
            packed_bytes_ = ((static_cast<std::size_t>(config_.width) + 7U) / 8U) * config_.height;
            packed_.reset(new (std::nothrow) std::byte[packed_bytes_]);
            return packed_ != nullptr;
        }
        return true;
    }
    bool reset() noexcept {
        binary_.reset();
        if (jpeg_)
            return jpeg_->reset(); /* MJPEG 无参考帧状态，保持通道即可 */
        return !video_ || video_->reset();
    }
    bool valid_view(const camera::FrameView& view) const noexcept {
        return config_.width != 0 && config_.height != 0
            && (view.format == camera::PixelFormat::kY8 || view.format == camera::PixelFormat::kRgb565
     || view.format == camera::PixelFormat::kRgb888)
            && view.valid() && view.width == config_.width && view.height == config_.height;
    }
    std::size_t record_bytes() const noexcept {
        if (config_.variable_record_size()) return 0;
        return header_bytes_ + (config_.image_format == ImageFormat::kPbm
            ? packed_bytes_ : static_cast<std::size_t>(config_.width) * config_.height);
    }
    std::size_t max_output_bytes() const noexcept {
        if (jpeg_) return jpeg_->max_output_bytes();
        if (video_) return video_->max_output_bytes();
        if (config_.image_format == ImageFormat::kPng || config_.image_format == ImageFormat::kPngStream
            || config_.image_format == ImageFormat::kPngColor)
            return png_.max_output_bytes();
        if (config_.image_format == ImageFormat::kDbv) return binary_.max_output_bytes();
        return record_bytes();
    }
    /* Working memory owned after prepare(); the assembly layer budgets with it. */
    std::size_t memory_bytes() const noexcept {
        /* 硬件编码器的缓冲在媒体内存里，不占用户堆。 */
        if (video_ || jpeg_) return 0;
        const auto luma = luma_ ? static_cast<std::size_t>(config_.width) * config_.height : 0U;
        return luma + png_.memory_bytes() + (packed_ ? packed_bytes_ : 0U);
    }
    /* 两段式：absorb() 负责读相机像素（可含硬件 CSC），返回后调用方即可归还
     * 相机租约；store() 只处理编码器自己的缓冲。只有视频/JPEG 编码器支持分段，
     * 其余图像格式仍是一步出结果（它们本来就只读一遍像素、开销很小）。 */
    bool absorb(const camera::FrameView& source) noexcept {
        absorbed_ = {};
        borrowed_absorbed_ = false;
        if (!valid_view(source)) return false;
        if (jpeg_) return jpeg_->absorb(source);
        if (video_) return video_->absorb(source);
        absorbed_ = encode_image(source);
        borrowed_absorbed_ = absorbed_.borrowed_input;
        return true;
    }

    /* absorb() 之后的结果是否仍引用相机像素（真值时调用方不能提前归还租约）。 */
    bool borrows_source() const noexcept { return borrowed_absorbed_; }

    Image store() noexcept {
        Image image{};
        if (jpeg_) {
            image.pixels = jpeg_->encode();
            return image;
        }
        if (video_) {
            image.pixels = video_->encode();
            return image;
        }
        image = absorbed_;
        absorbed_ = {};
        return image;
    }

    Image encode(const camera::FrameView& source) noexcept {
        return absorb(source) ? store() : Image{};
    }

private:
    Image encode_image(const camera::FrameView& source) noexcept {
        if (!valid_view(source)) return {};
        if (config_.image_format == ImageFormat::kPngColor) {
            const bool gray = source.format == camera::PixelFormat::kY8;
            return {{}, png_.encode_color(source.pixels.data(), source.stride, gray)};
        }
        // Still formats store luma; a color frame is converted into the workspace.
        const bool borrowed = source.format == camera::PixelFormat::kY8;
        const camera::FrameView view = borrowed ? source : luma_view(source);
        if (config_.image_format == ImageFormat::kPng || config_.image_format == ImageFormat::kPngStream)
            return {{}, png_.encode(view.pixels, view.stride)};
        if (config_.image_format == ImageFormat::kDbv)
            return {{}, binary_.encode(view.pixels, view.stride)};
        const auto header = std::span<const std::byte>{reinterpret_cast<const std::byte*>(header_), header_bytes_};
        if (config_.image_format == ImageFormat::kPgm)
            return {header, view.pixels, view.width, view.height, view.stride, borrowed};
        const auto row_bytes = (static_cast<std::size_t>(view.width) + 7U) / 8U;
        for (std::uint32_t y = 0; y < view.height; ++y) {
            const auto* row = view.row(y);
            for (std::uint32_t x = 0; x < view.width; x += 8U) {
                unsigned value = 0;
                for (unsigned bit = 0; bit < std::min(8U, view.width - x); ++bit)
                    value |= (std::to_integer<unsigned>(row[x + bit]) < config_.pbm_threshold) << (7U - bit);
                packed_[static_cast<std::size_t>(y) * row_bytes + x / 8U] = std::byte(value);
            }
        }
        return {header, {packed_.get(), packed_bytes_}};
    }

    camera::FrameView luma_view(const camera::FrameView& source) noexcept {
        pixels::to_luma(source, luma_.get());
        camera::FrameView view = source;
        view.format = camera::PixelFormat::kY8;
        view.stride = view.width;
        view.pixels = {luma_.get(), static_cast<std::size_t>(view.width) * view.height};
        return view;
    }

    const Config& config_;
    std::unique_ptr<IVideoEncoder> jpeg_{};
    std::unique_ptr<IVideoEncoder> video_{};
    Image absorbed_{};        // 非视频格式一步到位的结果
    bool borrowed_absorbed_ = false;
    std::unique_ptr<std::byte[]> luma_{};
    PngEncoder png_{};
    BinaryEncoder binary_{};
    std::unique_ptr<std::byte[]> packed_{};
    std::size_t packed_bytes_ = 0, header_bytes_ = 0;
    char header_[64]{};
};

} // namespace dart::recorder
