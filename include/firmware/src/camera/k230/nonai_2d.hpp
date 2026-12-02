#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <utility>

#include "camera/interface.hpp"
#include "camera/k230/vicap.hpp"

#include "camera/k230/vicap.hpp"
#include "k_nonai_2d_comm.h"
#include "k_vb_comm.h"
#include "mpi_nonai_2d_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"

namespace dart::camera::k230 {

/* 2D 引擎交出的一帧 RGB565。pixels 指向本对象自建池里的块（cached 映射），
 * 有效期到 release() 为止。 */
struct ConvertedFrame {
    k_video_frame_info info{};
    const std::byte* pixels = nullptr;
    std::uint32_t stride = 0;
};

/* 进程内唯一的 NONAI_2D 所有者，只做一件事：RGB888 → RGB565 的颜色空间转换。
 *
 * 与 Vicap 同一条线程（采集线程）调用，内部不加锁。
 * 通道号由 request_chn 动态申请，生命周期由本对象独占。
 */
class NonAi2d {
public:
    static std::expected<NonAi2d, Status> create() {
        NonAi2d self;
        self.block_bytes_ = kOutputBlockBytes;
        auto opened = self.open_channel();
        if (!opened)
            return std::unexpected(opened.error());
        return self;
    }

    NonAi2d(NonAi2d&& other) noexcept
        : open_(std::exchange(other.open_, false))
        , channel_(other.channel_)
        , pool_id_(std::exchange(other.pool_id_, -1))
        , block_bytes_(other.block_bytes_)
        , mappings_(other.mappings_) {
        other.mappings_ = {};
    }

    NonAi2d& operator=(NonAi2d&& other) noexcept {
        if (this == &other)
            return *this;
        close_channel();
        open_ = std::exchange(other.open_, false);
        channel_ = other.channel_;
        pool_id_ = std::exchange(other.pool_id_, -1);
        block_bytes_ = other.block_bytes_;
        mappings_ = other.mappings_;
        other.mappings_ = {};
        return *this;
    }

    NonAi2d(const NonAi2d&) = delete;
    NonAi2d& operator=(const NonAi2d&) = delete;
    ~NonAi2d() { close_channel(); }

    /* 送一帧原始帧，有界等待转换结果。
     * 送出成功但取回超时时通道状态不确定（输入已被消费，不能重发），
     * 返回 DART_E_TIMEOUT 并置为不可用，调用方应 reset() 后再继续。
     */
    std::expected<ConvertedFrame, Status>
        convert(const RawFrame& raw, std::chrono::milliseconds budget) {
        if (!open_)
            return std::unexpected(Status{DART_E_STATE, 0});

        const auto timeout = static_cast<k_s32>(budget.count());
        /* 输入帧按 16 对齐的编码宽描述：VICAP 的 RGB888 行跨度恰好是
         * 1088*3=3264，2D 读满一行不出界；输出 RGB565 行宽随之变成 2176，
         * 与录像编码通道的 1088 宽、16 对齐输入直接对齐（板端已验证）。 */
        /* VICAP 在这版驱动里把 stride[0] 报成"像素宽度"（1080），而不是字节跨度；
         * 实际 DMA 行跨度由通道 buffer_size 决定，是 16 像素对齐后的 3264 字节。
         * 两种语义都接受，然后统一改写为真实字节跨度，避免 2D 按 1080 字节取数。
         * 板端证据：拒收日志里 w=1080 h=1280 stride0=1080 fmt=3(RGB888)。 */
        constexpr std::uint32_t kInputPitchBytes = kPitchPixels * 3U;
        const std::uint32_t reported = raw.info.v_frame.stride[0];
        if (reported != 0 && reported != kSensorWidth && reported != kInputPitchBytes
            && reported != kPitchPixels) {
            camera_trace(
                "[camera] 2d input rejected w=%u h=%u stride0=%u fmt=%d need=%u phys0=%llx\n",
                raw.info.v_frame.width, raw.info.v_frame.height, reported,
                static_cast<int>(raw.info.v_frame.pixel_format),
                static_cast<unsigned>(kInputPitchBytes),
                static_cast<unsigned long long>(raw.info.v_frame.phys_addr[0]));
            return std::unexpected(Status{DART_E_ARGUMENT, 0});
        }
        /* 帧描述原样透传（这版驱动自己知道行跨度），只把 width 扩到 16 对齐的
         * 编码宽：2D 输出行宽随之变成 1088×2=2176，录像编码通道 1088 宽可直接吃。
         * 板端验证：同一驱动下 RGB888 1088 宽输入 → RGB565 1088 宽/stride 2176 输出。 */
        k_video_frame_info input = raw.info;
        input.v_frame.width = kPitchPixels;
        k_s32 rc = kd_mpi_nonai_2d_send_frame(channel_, &input, timeout);
        if (rc != 0)
            return std::unexpected(hardware(rc)); /* 未送出：调用方仍持有原始帧 */

        ConvertedFrame out{};
        rc = kd_mpi_nonai_2d_get_frame(channel_, &out.info, timeout);
        if (rc != 0) {
            open_ = false;
            return std::unexpected(Status{DART_E_TIMEOUT, rc});
        }

        const k_video_frame& source = out.info.v_frame;
        const std::uint32_t row = kPitchPixels * bytes_per_pixel(PixelFormat::kRgb565);
        if (!is_rgb565(source.pixel_format) || source.width != kPitchPixels
            || source.height != kSensorHeight || source.stride[0] < row
            || source.phys_addr[0] == 0) {
            camera_trace(
                "[camera] 2d output rejected w=%u h=%u stride0=%u fmt=%d phys0=%llx row=%u\n",
                source.width, source.height, source.stride[0],
                static_cast<int>(source.pixel_format),
                static_cast<unsigned long long>(source.phys_addr[0]),
                static_cast<unsigned>(row));
            (void)kd_mpi_nonai_2d_release_frame(channel_, &out.info);
            return std::unexpected(Status{DART_E_HARDWARE, 0});
        }

        for (const Mapping& mapping : mappings_) {
            if (mapping.address == nullptr || source.phys_addr[0] < mapping.physical)
                continue;
            const std::uint64_t offset = source.phys_addr[0] - mapping.physical;
            if (offset + static_cast<std::uint64_t>(source.stride[0]) * source.height
                > block_bytes_) {
                continue;
            }
            /* CPU 要读 DMA 刚写入的内容：整块失效一次，之后不再重复。 */
            if (kd_mpi_sys_mmz_invalidate_cache(
                    mapping.physical, mapping.address, block_bytes_)
                != 0) {
                (void)kd_mpi_nonai_2d_release_frame(channel_, &out.info);
                return std::unexpected(Status{DART_E_HARDWARE, 0});
            }
            out.pixels = static_cast<const std::byte*>(mapping.address) + offset;
            out.stride = source.stride[0];
            return out;
        }

        (void)kd_mpi_nonai_2d_release_frame(channel_, &out.info);
        return std::unexpected(Status{DART_E_HARDWARE, 0});
    }

    std::expected<void, Status> release(const ConvertedFrame& frame) {
        if (!open_)
            return std::unexpected(Status{DART_E_STATE, 0});
        const k_s32 rc = kd_mpi_nonai_2d_release_frame(
            channel_, const_cast<k_video_frame_info*>(&frame.info));
        return rc == 0 ? std::expected<void, Status>{} : std::unexpected(hardware(rc));
    }

    /* 重建 2D 通道以从不确定状态恢复。 */
    std::expected<void, Status> reset() {
        close_channel();
        return open_channel();
    }

private:
    NonAi2d() = default;

    struct Mapping {
        std::uint64_t physical = 0;
        void* address = nullptr;
    };

    static Status hardware(int native) noexcept { return Status{DART_E_HARDWARE, native}; }

    /* 输出块按最坏行跨度预留（4096 字节对齐）：2D 引擎的对齐规则不由我们决定，
     * 实际 stride 从返回的 frame_info 读取后再校验。
     * 这里直接写对齐表达式，因为类内 constexpr 初始化器不能调用本类的 constexpr 成员。
     */
    static constexpr std::uint32_t kOutputBlockBytes =
        (kPitchPixels * 2U * kSensorHeight + 4095U) & ~4095U;

    static bool is_rgb565(k_pixel_format format) noexcept {
        return format == PIXEL_FORMAT_RGB_565 || format == PIXEL_FORMAT_RGB_565_LE;
    }

    std::expected<void, Status> open_channel() {
        k_u32 channel = 0;
        k_s32 rc = kd_mpi_nonai_2d_request_chn(&channel);
        if (rc != 0)
            return std::unexpected(hardware(rc));
        channel_ = channel;

        /* 顺序是驱动强制的（SDK sample_csc 同款）：先建池、再 attach、最后
         * create_chn。反过来 attach 会以 "ch N created fail: state 1" 被拒——
         * 通道一旦创建就不再接受挂池。 */
        k_vb_pool_config pool{};
        pool.blk_size = block_bytes_;
        pool.blk_cnt = kFrameSlots;
        pool.mode = VB_REMAP_MODE_CACHED;
        pool_id_ = kd_mpi_vb_create_pool(&pool);
        if (pool_id_ < 0) {
            const k_s32 native = pool_id_;
            pool_id_ = -1;
            close_channel();
            return std::unexpected(hardware(native));
        }
        rc = kd_mpi_nonai_2d_attach_vb_pool(channel_, static_cast<k_u32>(pool_id_));
        if (rc != 0) {
            close_channel();
            return std::unexpected(hardware(rc));
        }

        k_nonai_2d_chn_attr attr{};
        attr.dst_fmt = PIXEL_FORMAT_RGB_565;
        attr.mode = K_NONAI_2D_CALC_MODE_CSC;
        rc = kd_mpi_nonai_2d_create_chn(channel_, &attr);
        if (rc != 0) {
            close_channel();
            return std::unexpected(hardware(rc));
        }

        /* 预先映射每一块：CPU 只在下游读取输出，热路径里不做 mmap。 */
        for (std::uint32_t i = 0; i < kFrameSlots; ++i) {
            const k_vb_blk_handle block = (static_cast<k_u32>(pool_id_) << 16U) | i;
            if (kd_mpi_vb_handle_to_pool_id(block) != pool_id_) {
                close_channel();
                return std::unexpected(Status{DART_E_HARDWARE, 0});
            }
            const std::uint64_t physical = kd_mpi_vb_handle_to_phyaddr(block);
            if (physical == 0 || kd_mpi_vb_phyaddr_to_handle(physical) != block) {
                close_channel();
                return std::unexpected(Status{DART_E_HARDWARE, 0});
            }
            void* const address = kd_mpi_sys_mmap_cached(physical, block_bytes_);
            if (address == nullptr) {
                close_channel();
                return std::unexpected(Status{DART_E_HARDWARE, 0});
            }
            mappings_[i] = Mapping{physical, address};
        }

        rc = kd_mpi_nonai_2d_start_chn(channel_);
        if (rc != 0) {
            close_channel();
            return std::unexpected(hardware(rc));
        }
        open_ = true;
        return {};
    }

    void close_channel() noexcept {
        if (open_)
            (void)kd_mpi_nonai_2d_stop_chn(channel_);
        open_ = false;
        for (Mapping& mapping : mappings_) {
            if (mapping.address != nullptr)
                (void)kd_mpi_sys_munmap(mapping.address, block_bytes_);
            mapping = Mapping{};
        }
        if (channel_ != 0) {
            (void)kd_mpi_nonai_2d_destroy_chn(channel_);
            (void)kd_mpi_nonai_2d_release_chn(channel_);
            channel_ = 0;
        }
        if (pool_id_ >= 0) {
            (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(pool_id_));
            pool_id_ = -1;
        }
    }

    bool open_ = false;
    k_u32 channel_ = 0;
    k_s32 pool_id_ = -1;
    std::uint32_t block_bytes_ = 0;
    std::array<Mapping, kFrameSlots> mappings_{};
};

} // namespace dart::camera::k230
