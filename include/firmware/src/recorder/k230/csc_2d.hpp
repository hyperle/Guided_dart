#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <new>
#include <utility>

#include "camera/frame_view.hpp"

#include "k_nonai_2d_comm.h"
#include "k_vb_comm.h"
#include "mpi_nonai_2d_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"

namespace dart::recorder::k230 {

/* 录像线程独占的 NONAI_2D CSC 通道：RGB565 → YUV420SP（NV12）。
 *
 * 输入帧直接引用相机交付池的同一块内存（FrameView::hardware），不拷贝；
 * 输出块在通道自建池里，get 回来直接作为 VENC 编码通道的输入帧（真零拷贝）。
 * 通道在第一次拿到硬件帧时才创建，创建失败由编码器回退 CPU 转换。
 *
 * 线程约定：本对象的方法只在录像线程上调用，内部不加锁。
 * 与相机采集线程的 2D 通道并行（通道号动态申请，互不共享）。
 *
 * 板端验证（venc_2d 探针，2026-11-29）：输入 RGB565 1088×1280（stride 2176）、
 * 输出 NV12 1088×1280（stride 1088），send→get 约 3.5 ms/帧，输出帧可直接
 * send_frame 给 1088 宽的 MJPEG 编码通道。
 */
class Csc2d final {
public:
    struct Frame {
        k_video_frame_info info{};
    };

    Csc2d() = default;
    Csc2d(const Csc2d&) = delete;
    Csc2d& operator=(const Csc2d&) = delete;
    Csc2d(Csc2d&&) = delete;
    Csc2d& operator=(Csc2d&&) = delete;
    ~Csc2d() { close(); }

    /* 编码宽（16 对齐，1088）与高（1280）。创建通道与输出池。 */
    bool prepare(std::uint32_t coded_width, std::uint32_t height) noexcept {
        if (open_ || coded_width == 0 || height == 0 || coded_width % 16U != 0)
            return false;
        coded_width_ = coded_width;
        height_ = height;
        const auto frame_bytes = static_cast<std::size_t>(coded_width) * height;
        output_bytes_ = align_page(frame_bytes + frame_bytes / 2U);

        k_vb_pool_config pool{};
        pool.blk_cnt = kOutputBlocks;
        pool.blk_size = output_bytes_;
        /* 输出只给 VENC 的 DMA 读：CPU 从不读像素，NOCACHE 免去缓存维护。 */
        pool.mode = VB_REMAP_MODE_NOCACHE;
        pool_id_ = kd_mpi_vb_create_pool(&pool);
        if (pool_id_ < 0) {
            pool_id_ = -1;
            return false;
        }

        k_u32 channel = 0;
        if (kd_mpi_nonai_2d_request_chn(&channel) != 0) {
            close();
            return false;
        }
        channel_ = channel;
        /* 顺序由驱动强制（与相机 NonAi2d 同款）：先建池、attach、再 create。 */
        if (kd_mpi_nonai_2d_attach_vb_pool(channel_, static_cast<k_u32>(pool_id_)) != 0) {
            close();
            return false;
        }
        k_nonai_2d_chn_attr attr{};
        attr.dst_fmt = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
        attr.mode = K_NONAI_2D_CALC_MODE_CSC;
        if (kd_mpi_nonai_2d_create_chn(channel_, &attr) != 0
            || kd_mpi_nonai_2d_start_chn(channel_) != 0) {
            close();
            return false;
        }
        open_ = true;
        return true;
    }

    bool active() const noexcept { return open_; }

    /* 送一帧 RGB565 并取回 NV12。view.hardware 必须有效（相机交付池填写）。
     * 成功时 out 指向本通道输出池里的一块；编码完成后由 release() 归还。 */
    bool convert(
        const camera::FrameView& view, std::chrono::milliseconds budget,
        Frame& out) noexcept {
        if (!open_ || !view.valid() || view.hardware.physical == 0)
            return false;
        const bool rgb888 = view.format == camera::PixelFormat::kRgb888;
        const std::uint32_t bytes_per_pixel = rgb888 ? 3U : 2U;
        if (view.width == 0 || view.width > coded_width_
            || view.stride < coded_width_ * bytes_per_pixel)
            return false;

        k_video_frame_info input{};
        input.mod_id = K_ID_NONAI_2D;
        input.pool_id = view.hardware.pool_id;
        /* 按 16 对齐的编码宽描述输入：2D 输出行宽随之对齐到编码通道的 pic_width。 */
        input.v_frame.width = coded_width_;
        input.v_frame.height = height_;
        input.v_frame.stride[0] = view.stride;
        input.v_frame.phys_addr[0] = view.hardware.physical;
        input.v_frame.virt_addr[0] = reinterpret_cast<k_u64>(view.pixels.data());
        input.v_frame.pixel_format = rgb888 ? PIXEL_FORMAT_RGB_888 : PIXEL_FORMAT_RGB_565;
        input.v_frame.pts = static_cast<k_u64>(view.received.count());

        const auto timeout = static_cast<k_s32>(budget.count());
        if (kd_mpi_nonai_2d_send_frame(channel_, &input, timeout) != 0)
            return false;
        out = Frame{};
        if (kd_mpi_nonai_2d_get_frame(channel_, &out.info, timeout) != 0) {
            /* 输入已被消费，通道状态不确定：标记重建，调用方回退 CPU。 */
            open_ = false;
            return false;
        }
        const auto& frame = out.info.v_frame;
        if (frame.pixel_format != PIXEL_FORMAT_YUV_SEMIPLANAR_420
            || frame.width != coded_width_ || frame.height != height_
            || frame.stride[0] != coded_width_ || frame.phys_addr[0] == 0) {
            (void)kd_mpi_nonai_2d_release_frame(channel_, &out.info);
            out = Frame{};
            return false;
        }
        return true;
    }

    /* 编码通道已经读完输出帧之后归还。 */
    void release(const Frame& frame) noexcept {
        if (open_)
            (void)kd_mpi_nonai_2d_release_frame(
                channel_, const_cast<k_video_frame_info*>(&frame.info));
    }

    /* 通道超时后重建（输入已被消费，不能重发）。 */
    void reset() noexcept {
        close();
        if (coded_width_ != 0 && height_ != 0)
            (void)prepare(coded_width_, height_);
    }

private:
    static constexpr std::uint32_t kOutputBlocks = 4U;

    static std::uint32_t align_page(std::size_t bytes) noexcept {
        constexpr std::size_t kPage = 4096U;
        return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
    }

    void close() noexcept {
        if (channel_ != 0) {
            if (open_)
                (void)kd_mpi_nonai_2d_stop_chn(channel_);
            (void)kd_mpi_nonai_2d_detach_vb_pool(channel_);
            (void)kd_mpi_nonai_2d_destroy_chn(channel_);
            (void)kd_mpi_nonai_2d_release_chn(channel_);
            channel_ = 0;
        }
        if (pool_id_ >= 0) {
            (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(pool_id_));
            pool_id_ = -1;
        }
        open_ = false;
    }

    bool open_ = false;
    k_u32 channel_ = 0;
    std::int32_t pool_id_ = -1;
    std::uint32_t coded_width_ = 0, height_ = 0;
    std::uint32_t output_bytes_ = 0;
};

} // namespace dart::recorder::k230
