/* record_2d —— 录像硬件 2D 路径端到端探针（合成帧，不需要相机）
 *
 * 目的：在相机不可用（传感器 I2C 不稳定）时，验证方案二的录像链路：
 *   合成 RGB565 帧（放在 VB 块里，模拟相机 2D 输出，带硬件描述）
 *     → 真实 recorder::Encoder（2D 硬件 CSC → VENC MJPEG，CPU 不转换）
 *     → BufferedStorage 逐帧 .jpg 落盘
 *
 * 回答：去掉 CPU 的 to_nv12（约 9.2 ms/帧）后，录像在 15/30/45/60 fps 下
 * 每帧耗时（2D 转换 + 编码 + 拷码流）与落盘是否跟得上；单帧耗时的上限
 * 决定能跑多高的帧率。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_record_2d                       30fps × 10 秒
 *   /sdcard/app/board_record_2d --fps 60 --seconds 10
 *   /sdcard/app/board_record_2d --fps 15 --seconds 20
 */

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <span>
#include <thread>
#include <vector>

#include <unistd.h>

#include "camera/frame_view.hpp"
#include "recorder/config.hpp"
#include "src/recorder/buffered_storage.hpp"
#include "src/recorder/encode.hpp"
#include "src/recorder/frame_channel.hpp"
#include "src/recorder/record.hpp"

#include "k_sys_comm.h"
#include "k_vb_comm.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"

#include "board/k230.hpp"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = 1080;
constexpr std::uint32_t kHeight = 1280;
/* 相机交付的 RGB565 帧：1088 宽、stride 2176（相机 2D 输出的编码尺寸）。 */
constexpr std::uint32_t kPitch = (kWidth + 15U) & ~15U;
constexpr std::uint32_t kStride = kPitch * 2U;
constexpr const char* kRoot = "/data/app/records_2d_probe";

std::uint32_t align_page(std::size_t bytes) noexcept {
    constexpr std::size_t kPage = 4096U;
    return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
}

struct Rng {
    std::uint32_t state = 0xC0FFEEU;
    std::uint32_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return state;
    }
    int noise(int amplitude) noexcept {
        return amplitude == 0 ? 0
                              : static_cast<int>(next() % static_cast<unsigned>(2 * amplitude + 1))
                                    - amplitude;
    }
};

/* 整帧填充一次：渐变 + 每行噪声（近似真实场景的纹理密度）。 */
void fill(std::uint8_t* pixels, std::uint32_t stride) noexcept {
    Rng rng{};
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        auto* row = pixels + static_cast<std::size_t>(y) * stride;
        const int jitter = rng.noise(2);
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const int r = std::clamp(static_cast<int>(x * 31U / kWidth) + jitter, 0, 31);
            const int g = std::clamp(static_cast<int>(y * 63U / kHeight) + jitter, 0, 63);
            const int b = std::clamp(16 + jitter * 2, 0, 31);
            const auto value = static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
            row[x * 2U + 0U] = static_cast<std::uint8_t>(value & 0xFFU);
            row[x * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
        }
        /* 1080..1087 列是编码 padding：填黑（与现有 pad_columns 的语义一致）。 */
        for (std::uint32_t x = kWidth; x < kPitch; ++x) {
            row[x * 2U + 0U] = 0;
            row[x * 2U + 1U] = 0;
        }
    }
}

/* 每帧只改前 kStripRows 行（模拟运动），其余行保持首帧内容：
 * 合成帧的 CPU 填充不能成为录像吞吐测试的节拍瓶颈。 */
constexpr std::uint32_t kStripRows = 64U;

void fill_strip(std::uint8_t* pixels, std::uint32_t stride, std::uint32_t index) noexcept {
    Rng rng{};
    rng.state ^= 0x9E3779B9U * (index + 1U);
    for (std::uint32_t y = 0; y < kStripRows; ++y) {
        auto* row = pixels + static_cast<std::size_t>(y) * stride;
        const int jitter = rng.noise(4);
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const int r = std::clamp(static_cast<int>(x * 31U / kWidth) + jitter
                                         + static_cast<int>(index & 3U),
                                     0, 31);
            const int g = std::clamp(static_cast<int>(y * 63U / kStripRows) + jitter, 0, 63);
            const int b = std::clamp(16 + jitter * 2, 0, 31);
            const auto value = static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
            row[x * 2U + 0U] = static_cast<std::uint8_t>(value & 0xFFU);
            row[x * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
        }
    }
}

int run(std::uint32_t fps, int seconds, std::uint32_t space_check, std::uint32_t quality) noexcept {
    /* 配置先于 VB：validate 失败时不能在 VB 已初始化的情况下静默退出，
     * 否则内核 VB 状态会留给下一次运行（板端踩过这个坑）。 */
    dart::recorder::Config config{};
    config.width = kWidth;
    config.height = kHeight;
    config.fps = fps;
    config.image_format = dart::recorder::ImageFormat::kJpeg;
    config.jpeg_quality = quality;
    config.jpeg_encoder_factory = &dart::board::create_jpeg_encoder;
    config.queue_slots = 6;
    config.storage_check_frames = std::min(space_check, 32U);
    config.keep_sessions = 1;
    config.max_file_bytes = 400ULL * 1024ULL * 1024ULL;
    config.output_directory = kRoot;
    if (dart::recorder::Record::validate(config) != dart::recorder::Error::kNone) {
        std::printf("LEVEL=ERROR stage=validate\n");
        return 1;
    }

    /* VB（内核级资源）：先退出再配置，允许在跑过相机的板子上反复运行。 */
    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    if (kd_mpi_vb_set_config(&vb) != 0) {
        std::printf("LEVEL=INFO stage=vb_already_initialized\n");
        (void)kd_mpi_vb_exit();
        if (kd_mpi_vb_set_config(&vb) != 0) {
            std::printf("LEVEL=ERROR stage=vb_set_config\n");
            return 1;
        }
    }
    if (kd_mpi_vb_init() != 0) {
        std::printf("LEVEL=ERROR stage=vb_init\n");
        return 1;
    }

    /* 输入池：模拟相机 2D 输出池（CPU 写、2D 读）。 */
    const auto block_bytes = align_page(static_cast<std::size_t>(kStride) * kHeight);
    k_vb_pool_config in_config{};
    in_config.blk_cnt = 3;
    in_config.blk_size = block_bytes;
    in_config.mode = VB_REMAP_MODE_CACHED;
    const std::int32_t in_pool = kd_mpi_vb_create_pool(&in_config);
    if (in_pool < 0) {
        std::printf("LEVEL=ERROR stage=in_pool rc=%d\n", in_pool);
        (void)kd_mpi_vb_exit();
        return 1;
    }
    const k_vb_blk_handle block = kd_mpi_vb_get_block(in_pool, block_bytes, nullptr);
    if (block == VB_INVALID_HANDLE) {
        std::printf("LEVEL=ERROR stage=in_block\n");
        (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(in_pool));
        (void)kd_mpi_vb_exit();
        return 1;
    }
    const std::uint64_t physical = kd_mpi_vb_handle_to_phyaddr(block);
    auto* pixels = static_cast<std::uint8_t*>(kd_mpi_sys_mmap_cached(physical, block_bytes));
    if (pixels == nullptr || pixels == reinterpret_cast<void*>(-1)) {
        std::printf("LEVEL=ERROR stage=in_map\n");
        (void)kd_mpi_vb_release_block(block);
        (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(in_pool));
        (void)kd_mpi_vb_exit();
        return 1;
    }

    int result = 1;
    {
        dart::recorder::RecorderStatus status{};
        dart::recorder::FrameChannel channel{};
        if (!channel.prepare(config, status)) {
            std::printf("LEVEL=ERROR stage=channel_prepare\n");
            return 1;
        }

        {
            dart::recorder::Encoder encoder{config};
            const auto area = static_cast<std::size_t>(kWidth) * kHeight;
            if (!encoder.prepare()) {
                std::printf("LEVEL=ERROR stage=encoder_prepare\n");
                return 1;
            }
            dart::recorder::BufferedStorage storage{config, channel, status, nullptr};
            if (!storage.prepare(area, encoder.max_output_bytes())) {
                std::printf("LEVEL=ERROR stage=storage_prepare\n");
                return 1;
            }
            status.reset_session();
            if (!storage.open()) {
                std::printf("LEVEL=ERROR stage=storage_open\n");
                return 1;
            }
            channel.open();
            std::printf("INFO recording root=%s fps=%u seconds=%d\n", kRoot, fps, seconds);

            /* 整帧先填一次并刷出去；之后每帧只刷新 64 行的修改。 */
            fill(pixels, kStride);
            if (kd_mpi_sys_mmz_flush_cache(physical, pixels, block_bytes) != 0) {
                std::printf("LEVEL=ERROR stage=flush_init\n");
                return 1;
            }
            const auto strip_bytes = static_cast<std::uint32_t>(kStride) * kStripRows;
            const auto period = std::chrono::microseconds{1'000'000 / static_cast<long long>(fps)};
            const auto deadline = Clock::now() + std::chrono::seconds{seconds};
            auto next = Clock::now();
            std::uint64_t attempts = 0, submitted = 0, rejected = 0, encoded_bytes = 0;
            double encode_total_ms = 0.0, encode_max_ms = 0.0;
            while (Clock::now() < deadline) {
                fill_strip(pixels, kStride, static_cast<std::uint32_t>(attempts));
                if (kd_mpi_sys_mmz_flush_cache(physical, pixels, strip_bytes) != 0) {
                    std::printf("LEVEL=ERROR stage=flush\n");
                    break;
                }
                dart::camera::FrameView view;
                view.width = kWidth;
                view.height = kHeight;
                view.stride = kStride;
                view.format = dart::camera::PixelFormat::kRgb565;
                view.pixels = std::span<const std::byte>(
                    reinterpret_cast<const std::byte*>(pixels),
                    static_cast<std::size_t>(kStride) * kHeight);
                view.sequence = ++attempts;
                view.received = std::chrono::duration_cast<std::chrono::microseconds>(
                    Clock::now().time_since_epoch());
                /* 硬件描述：与相机交付池一致（物理地址 + 池 + 编码宽）。 */
                view.hardware.physical = physical;
                view.hardware.pool_id = static_cast<std::uint32_t>(in_pool);
                view.hardware.coded_width = kPitch;

                const auto begin = Clock::now();
                auto image = encoder.encode(view);
                const double encode_ms =
                    std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
                encode_total_ms += encode_ms;
                encode_max_ms = std::max(encode_max_ms, encode_ms);
                if (image.valid()) {
                    encoded_bytes += image.size();
                    dart::recorder::FrameEvent event{};
                    event.input_index = attempts;
                    event.source_sequence = view.sequence;
                    event.received_us = view.received.count();
                    event.decision = dart::recorder::EventDecision::kAccepted;
                    if (storage.submit(image, event))
                        ++submitted;
                    else
                        ++rejected;
                } else {
                    ++rejected;
                }
                next += period;
                std::this_thread::sleep_until(next);
            }
            storage.close();
            const auto stats = status.stats();
            const auto details = status.details();
            const double encode_mean =
                attempts != 0 ? encode_total_ms / static_cast<double>(attempts) : 0.0;
            std::printf(
                "RESULT stage=record fps=%u attempts=%llu submitted=%llu rejected=%llu "
                "encoded_bytes=%llu written=%llu buffer_full=%llu write_fail=%llu data_bytes=%llu "
                "encode_mean_ms=%.2f encode_max_ms=%.2f io_mean_us=%llu io_max_us=%llu "
                "fps_limit=%.1f dir=%s errno=%d\n",
                fps, static_cast<unsigned long long>(attempts),
                static_cast<unsigned long long>(submitted),
                static_cast<unsigned long long>(rejected),
                static_cast<unsigned long long>(encoded_bytes),
                static_cast<unsigned long long>(stats.written),
                static_cast<unsigned long long>(stats.buffer_dropped),
                static_cast<unsigned long long>(stats.write_fail),
                static_cast<unsigned long long>(stats.bytes), encode_mean, encode_max_ms,
                static_cast<unsigned long long>(stats.write_attempts == 0
                    ? 0
                    : stats.io_total_us / stats.write_attempts),
                static_cast<unsigned long long>(stats.io_max_us),
                encode_mean > 0.0 ? 1000.0 / encode_mean : 0.0, details.directory.data(),
                details.system_error);
            result = rejected == 0 ? 0 : 3;
        }
    }
    (void)kd_mpi_sys_munmap(pixels, block_bytes);
    (void)kd_mpi_vb_release_block(block);
    (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(in_pool));
    (void)kd_mpi_vb_exit();
    std::printf("RESULT stage=done\n");
    return result;
}

} // namespace

int main(int argc, char** argv) {
    std::uint32_t fps = 30;
    int seconds = 10;
    std::uint32_t space_check = 1;
    std::uint32_t quality = 20;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--space-check") == 0 && i + 1 < argc) {
            space_check = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--quality") == 0 && i + 1 < argc) {
            quality = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            std::printf("usage: %s [--fps N] [--seconds N] [--space-check N] [--quality N]\n",
                        argv[0]);
            return 0;
        }
    }
    if (fps == 0 || fps > 120 || seconds <= 0 || quality == 0 || quality > 99) {
        std::printf("LEVEL=ERROR op=args\n");
        return 2;
    }
    return run(fps, seconds, space_check == 0 ? 1 : space_check, quality);
}
