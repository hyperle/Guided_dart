#include "recorder/k230/jpeg.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <new>
#include <span>

#include "recorder/encoding/pixels.hpp"
#include "recorder/k230/csc_2d.hpp"

#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_venc_api.h"

namespace dart::recorder::k230 {
namespace {

/* 单帧 JPEG 的上限。板端实测（board_jpeg_rate）1088×1280、q_factor=20 时
 * 约 218 KiB，q=30 时约 52 KiB；录像队列为每帧预留这块空间，因此它同时
 * 是"内存预算的槽位大小"和"超出即视为编码失败"的判据。 */
constexpr std::size_t kMaxFrameBytes = 512U * 1024U;
/* 硬件编码的输出块池深：写盘落后时给编码器几帧的余量。 */
constexpr std::uint32_t kStreamBlocks = 4U;

std::uint32_t align_page(std::size_t bytes) noexcept {
    constexpr std::size_t kPage = 4096U;
    return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
}

} // namespace

/* VENC 的 MJPEG 通道。输入按 NV12 放在自有 VB 块里（CPU 写、DMA 读），
 * 输出 JPEG 拷进本对象缓冲区后立刻释放码流，因此返回的 span 在下次 encode
 * 之前一直有效，正是 IVideoEncoder 的契约。
 */
class JpegEncoder final : public IVideoEncoder {
public:
    ~JpegEncoder() override { (void)close(); }

    bool prepare(std::uint32_t width, std::uint32_t height, std::uint32_t fps,
                 std::uint32_t quality) noexcept override {
        if (opened_)
            return false;
        if (width == 0 || height == 0 || width > 1920 || height > 1920
            || static_cast<std::uint64_t>(width) * height > 1920U * 1080U
            || width % 2 != 0 || height % 2 != 0 || fps == 0 || fps > 120)
            return false;
        width_ = width;
        height_ = height;
        fps_ = fps;
        quality_ = quality == 0 ? 20U : std::min(quality, 99U);
        /* VENC 从 pic_width 推导输入行跨度，并忽略 frame 里给的 stride；
         * 1080 宽必须补到 16 对齐（1088），否则 VPU 的 MMU 映射会出错
         * （与 H.264 适配器同一结论，板端已验证）。 */
        stride_ = (width + 15U) & ~15U;
        uv_offset_ = align_page(static_cast<std::size_t>(stride_) * height_);
        input_bytes_ = uv_offset_ + align_page(static_cast<std::size_t>(stride_) * height_ / 2U);
        output_.reset(new (std::nothrow) std::byte[kMaxFrameBytes]);
        if (!output_)
            return fail("output_buffer", ENOMEM);

        k_vb_pool_config input_config{};
        input_config.blk_cnt = 1;
        input_config.blk_size = input_bytes_;
        input_config.mode = VB_REMAP_MODE_CACHED;
        input_pool_ = kd_mpi_vb_create_pool(&input_config);
        if (input_pool_ < 0)
            return fail("input_pool", input_pool_);
        input_block_ = kd_mpi_vb_get_block(static_cast<k_u32>(input_pool_), input_bytes_, nullptr);
        if (input_block_ == VB_INVALID_HANDLE)
            return fail("input_block", ENOMEM);
        input_physical_ = kd_mpi_vb_handle_to_phyaddr(input_block_);
        if (input_physical_ == 0)
            return fail("input_physical", EFAULT);
        input_ = kd_mpi_sys_mmap_cached(input_physical_, input_bytes_);
        if (input_ == nullptr || input_ == reinterpret_cast<void*>(-1)) {
            input_ = nullptr;
            return fail("input_map", errno);
        }
        std::memset(input_, 0, input_bytes_);

        k_vb_pool_config stream_config{};
        stream_config.blk_cnt = kStreamBlocks;
        stream_config.blk_size = align_page(kMaxFrameBytes);
        stream_config.mode = VB_REMAP_MODE_NOCACHE;
        stream_pool_ = kd_mpi_vb_create_pool(&stream_config);
        if (stream_pool_ < 0)
            return fail("stream_pool", stream_pool_);

        int rc = kd_mpi_venc_request_chn(&channel_);
        if (rc != 0)
            return fail("request_channel", rc);
        requested_ = true;
        rc = kd_mpi_venc_attach_vb_pool(channel_, static_cast<k_u32>(stream_pool_));
        if (rc != 0)
            return fail("attach_pool", rc);
        attached_ = true;

        k_venc_chn_attr attr{};
        attr.venc_attr.type = K_PT_JPEG;
        attr.venc_attr.profile = VENC_PROFILE_NONE;
        attr.venc_attr.pic_width = stride_;
        attr.venc_attr.pic_height = height_;
        attr.rc_attr.rc_mode = K_VENC_RC_MODE_MJPEG_FIXQP;
        attr.rc_attr.mjpeg_fixqp.src_frame_rate = fps_;
        attr.rc_attr.mjpeg_fixqp.dst_frame_rate = fps_;
        attr.rc_attr.mjpeg_fixqp.q_factor = quality_;
        rc = kd_mpi_venc_create_chn(channel_, &attr);
        if (rc != 0)
            return fail("create_channel", rc);
        created_ = true;
        rc = kd_mpi_venc_start_chn(channel_);
        if (rc != 0)
            return fail("start_channel", rc);
        started_ = true;
        opened_ = true;
        std::fprintf(
            stdout,
            "level=INFO module=recorder op=jpeg_start width=%u height=%u coded_width=%u fps=%u "
            "q_factor=%u channel=%u max_frame_bytes=%zu\n",
            width_, height_, stride_, fps_, quality_, channel_, kMaxFrameBytes);
        return true;
    }

    std::size_t max_output_bytes() const noexcept override { return kMaxFrameBytes; }

    /* 不重建通道：板上验证过同一进程反复销毁/重建 VENC 池会让后续调用卡死。
     * 会话切换时保持通道存在即可（MJPEG 没有 GOP/参考帧状态）。 */
    bool reset() noexcept override { return opened_; }

    /* MJPEG 的 absorb 仍是"读像素 + 立刻编好"，因为它本来就是逐帧独立帧内编码，
     * 没有可延后的部分；两段式接口在这里只保证契约一致。
     * （H264 才需要拆开，见 h264.cpp 的说明。） */
    bool absorb(const camera::FrameView& view) noexcept override {
        encoded_ = {};
        if (!opened_ || !view.valid() || view.width != width_ || view.height != height_
            || (view.format != camera::PixelFormat::kRgb565
                && view.format != camera::PixelFormat::kRgb888)) {
            (void)fail("input_frame", EINVAL);
            return false;
        }
        /* 有硬件描述时走 2D 硬件 CSC：CPU 不做颜色转换，2D 输出块直接给编码通道。 */
        if (view.hardware.physical != 0) {
            const std::size_t bytes = encode_hardware(view);
            if (bytes != 0) {
                encoded_ = {output_.get(), bytes};
                return true;
            }
            /* 2D 不可用/失败：回退 CPU，保证录像不断流。 */
        }
        const std::size_t bytes = encode_cpu(view);
        if (bytes == 0) return false;
        encoded_ = {output_.get(), bytes};
        return true;
    }

    std::span<const std::byte> encode() noexcept override {
        const auto bytes = encoded_;
        encoded_ = {};
        return bytes;
    }

private:
    std::size_t encode_hardware(const camera::FrameView& view) noexcept {
        if (!csc_ready_) {
            if (csc_failed_)
                return 0;
            if (!csc_.prepare(stride_, height_)) {
                csc_failed_ = true;
                (void)fail("csc_prepare", errno);
                return 0;
            }
            csc_ready_ = true;
        }
        Csc2d::Frame frame{};
        if (!csc_.convert(view, std::chrono::milliseconds{100}, frame)) {
            (void)fail("csc_convert", errno);
            if (!csc_.active()) {
                /* 通道超时后输入已被消费，重建再试下一帧。 */
                csc_.reset();
            }
            return 0;
        }
        const std::size_t bytes = send_and_drain(&frame.info);
        csc_.release(frame);
        return bytes;
    }

    std::size_t encode_cpu(const camera::FrameView& view) noexcept {
        auto* y = static_cast<std::uint8_t*>(input_);
        auto* uv = y + uv_offset_;
        pixels::to_nv12(view, y, stride_, uv, stride_);
        pad_columns(y, uv);
        const std::size_t written =
            uv_offset_ + static_cast<std::size_t>(stride_) * height_ / 2U;
        if (kd_mpi_sys_mmz_flush_cache(input_physical_, input_, static_cast<k_u32>(written)) != 0) {
            (void)fail("input_flush", errno);
            return 0;
        }
        k_video_frame_info frame{};
        frame.pool_id = static_cast<k_u32>(input_pool_);
        frame.mod_id = K_ID_VENC;
        frame.v_frame.width = stride_;
        frame.v_frame.height = height_;
        frame.v_frame.pixel_format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
        frame.v_frame.stride[0] = frame.v_frame.stride[1] = stride_;
        frame.v_frame.phys_addr[0] = input_physical_;
        frame.v_frame.phys_addr[1] = input_physical_ + uv_offset_;
        frame.v_frame.virt_addr[0] = reinterpret_cast<k_u64>(input_);
        frame.v_frame.virt_addr[1] = frame.v_frame.virt_addr[0] + uv_offset_;
        frame.v_frame.pts = static_cast<k_u64>(view.received.count());
        frame.v_frame.time_ref = ++sequence_;
        return send_and_drain(&frame);
    }

    /* 送一帧给编码通道并取回落盘的完整访问单元。 */
    std::size_t send_and_drain(const k_video_frame_info* frame) noexcept {
        const int sent = kd_mpi_venc_send_frame(
            channel_, const_cast<k_video_frame_info*>(frame), 200);
        if (sent != 0) {
            (void)fail("send_frame", sent);
            return 0;
        }
        /* 一张 JPEG 可能被拆成多包（头 + 数据），全部拷完才算一帧。 */
        std::size_t bytes = 0;
        for (unsigned batch = 0; batch < 4; ++batch) {
            k_venc_chn_status status{};
            int rc = kd_mpi_venc_query_status(channel_, &status);
            if (rc != 0) {
                (void)fail("query_stream", rc);
                return 0;
            }
            std::array<k_venc_pack, 32> packs{};
            const k_u32 count = status.cur_packs != 0 ? status.cur_packs : 1U;
            if (count > packs.size()) {
                (void)fail("packet_capacity", EOVERFLOW);
                return 0;
            }
            k_venc_stream stream{packs.data(), count};
            rc = kd_mpi_venc_get_stream(channel_, &stream, 200);
            if (rc != 0) {
                (void)fail("get_stream", rc);
                return 0;
            }
            bool ok = stream.pack_cnt <= packs.size();
            for (k_u32 i = 0; ok && i < stream.pack_cnt; ++i) {
                const auto& pack = packs[i];
                if (pack.len == 0 || pack.len > kMaxFrameBytes - bytes) {
                    ok = false;
                    break;
                }
                void* data = kd_mpi_sys_mmap(pack.phys_addr, pack.len);
                if (data == nullptr || data == reinterpret_cast<void*>(-1)) {
                    ok = false;
                    break;
                }
                std::memcpy(output_.get() + bytes, data, pack.len);
                bytes += pack.len;
                if (kd_mpi_sys_munmap(data, pack.len) != 0)
                    ok = false;
            }
            rc = kd_mpi_venc_release_stream(channel_, &stream);
            if (!ok || rc != 0) {
                (void)fail("copy_release_stream", rc != 0 ? rc : EIO);
                return 0;
            }
            if (bytes != 0)
                return bytes;
        }
        (void)fail("picture_missing", ETIMEDOUT);
        return 0;
    }

private:
    bool fail(const char* operation, int code) noexcept {
        std::fprintf(stderr, "level=ERROR module=recorder op=jpeg_fail step=%s code=%d\n",
                     operation, code);
        return false;
    }

    /* 把 width_..stride_ 的补列填成最后一列，避免编码画面出现边缘亮条。 */
    void pad_columns(std::uint8_t* y, std::uint8_t* uv) const noexcept {
        if (stride_ == width_)
            return;
        for (std::uint32_t row = 0; row < height_; ++row) {
            auto* line = y + static_cast<std::size_t>(row) * stride_;
            std::memset(line + width_, line[width_ - 1U], stride_ - width_);
        }
        for (std::uint32_t row = 0; row < height_ / 2U; ++row) {
            auto* line = uv + static_cast<std::size_t>(row) * stride_;
            for (std::uint32_t x = width_; x < stride_; x += 2U) {
                line[x] = line[width_ - 2U];
                line[x + 1U] = line[width_ - 1U];
            }
        }
    }

    bool close() noexcept {
        if (started_) (void)kd_mpi_venc_stop_chn(channel_);
        if (created_) (void)kd_mpi_venc_destroy_chn(channel_);
        if (attached_ || requested_) (void)kd_mpi_venc_release_chn(channel_);
        started_ = created_ = attached_ = requested_ = false;
        if (input_ != nullptr) {
            (void)kd_mpi_sys_munmap(input_, input_bytes_);
            input_ = nullptr;
        }
        if (input_block_ != VB_INVALID_HANDLE) {
            (void)kd_mpi_vb_release_block(input_block_);
            input_block_ = VB_INVALID_HANDLE;
        }
        if (stream_pool_ >= 0) {
            (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(stream_pool_));
            stream_pool_ = -1;
        }
        if (input_pool_ >= 0) {
            (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(input_pool_));
            input_pool_ = -1;
        }
        output_.reset();
        opened_ = false;
        return true;
    }

    /* absorb() 已编好的 MJPEG 帧（有效期到 encode() 取走为止）。 */
    std::span<const std::byte> encoded_{};
    std::uint32_t width_ = 0, height_ = 0, stride_ = 0, fps_ = 0, quality_ = 20;
    std::size_t uv_offset_ = 0;
    std::uint32_t input_bytes_ = 0;
    std::uint32_t channel_ = 0;
    std::int32_t input_pool_ = -1, stream_pool_ = -1;
    k_vb_blk_handle input_block_ = VB_INVALID_HANDLE;
    std::uint64_t input_physical_ = 0;
    void* input_ = nullptr;
    std::unique_ptr<std::byte[]> output_{};
    std::uint64_t sequence_ = 0;
    bool requested_ = false, attached_ = false, created_ = false, started_ = false, opened_ = false;
    /* 硬件 2D 通道：第一次拿到带硬件描述的帧时创建；创建/转换失败时回退 CPU。 */
    Csc2d csc_{};
    bool csc_ready_ = false, csc_failed_ = false;
};

std::unique_ptr<IVideoEncoder> create_jpeg_encoder() noexcept {
    return std::unique_ptr<IVideoEncoder>{new (std::nothrow) JpegEncoder};
}

} // namespace dart::recorder::k230
