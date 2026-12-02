/* jpeg_record —— 板端 JPEG 逐帧录像流水线验证（合成帧，不需要相机）
 *
 * 目的：在相机不可用（传感器 I2C 不稳定）时，仍然验证"30fps 逐帧 JPEG 录像"
 * 这条软件链路的真实行为：
 *   硬件 VENC MJPEG 编码 → 有界队列拷贝 → 逐帧 .jpg 落盘 → frames.csv 事件
 * 用的就是产品里的 Encoder / BufferedStorage / ImageWriter，不是重写的替身。
 *
 * 合成帧按目标帧率供给（默认 30），因此报告的 accepted/written 速率可以直接
 * 与"30fps 验收"对照；每帧耗时与落盘耗时同时给出。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_jpeg_record                    默认 30fps × 20 秒
 *   /sdcard/app/board_jpeg_record --fps 30 --seconds 20 --quality 20
 *   /sdcard/app/board_jpeg_record --seconds 5        快速烟测
 */

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <span>
#include <string_view>
#include <thread>
#include <vector>

#include <unistd.h>

#include "camera/frame_view.hpp"
#include "recorder/config.hpp"
#include "recorder/encoding/pixels.hpp"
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
constexpr std::uint32_t kStride = kWidth * 2U; /* RGB565 密集行 */
constexpr const char* kRoot = "/data/app/records_probe";

struct Rng {
    std::uint32_t state = 0xC0FFEEU;
    std::uint32_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return state;
    }
    int noise(int amplitude) noexcept {
        return amplitude == 0 ? 0 : static_cast<int>(next() % static_cast<unsigned>(2 * amplitude + 1)) - amplitude;
    }
};

void fill(std::vector<std::uint16_t>& frame, std::uint32_t index) noexcept {
    Rng rng{};
    rng.state ^= 0x9E3779B9U * (index + 1U);
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const int jitter = rng.noise(2);
            const int r = std::clamp(static_cast<int>(x * 31U / kWidth) + jitter + static_cast<int>(index & 3U), 0, 31);
            const int g = std::clamp(static_cast<int>(y * 63U / kHeight) + jitter, 0, 63);
            const int b = std::clamp(16 + jitter * 2, 0, 31);
            frame[static_cast<std::size_t>(y) * kWidth + x] =
                static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
        }
    }
}

dart::camera::FrameView view_of(const std::vector<std::uint16_t>& frame, std::uint64_t sequence) noexcept {
    dart::camera::FrameView view;
    view.pixels = std::span<const std::byte>(
        reinterpret_cast<const std::byte*>(frame.data()),
        static_cast<std::size_t>(kStride) * kHeight);
    view.width = kWidth;
    view.height = kHeight;
    view.stride = kStride;
    view.format = dart::camera::PixelFormat::kRgb565;
    view.sequence = sequence;
    view.received = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch());
    return view;
}

/* 把流水线里两个可疑环节单独量出来：
 *   to_nv12   RGB565 → NV12 的 CPU 转换（编码器内部每帧都要做一次）
 *   写文件    写入一个 JPEG 大小的文件（分块 4K/64K/整块），看小文件的真实吞吐 */
void run_diagnose(std::vector<std::uint16_t>& frame) noexcept {
    const auto view = view_of(frame, 1);
    std::vector<std::uint8_t> nv12(static_cast<std::size_t>(kStride) * kHeight * 3U / 2U);
    auto* y = nv12.data();
    auto* uv = y + static_cast<std::size_t>(kStride) * kHeight;
    {
        double total = 0.0, worst = 0.0;
        for (int i = 0; i < 10; ++i) {
            const auto begin = Clock::now();
            dart::recorder::pixels::to_nv12(view, y, kStride, uv, kStride);
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
            total += ms;
            worst = std::max(worst, ms);
        }
        std::printf("RESULT stage=diagnose op=to_nv12 mean_ms=%.2f max_ms=%.2f\n", total / 10.0, worst);
    }
    /* 每帧都要对 NV12 输入块做一次全量 cache flush：量一下它值多少钱。 */
    {
        k_vb_pool_config cached{};
        cached.blk_cnt = 1;
        cached.blk_size = static_cast<k_u32>(nv12.size());
        cached.mode = VB_REMAP_MODE_CACHED;
        const std::int32_t pool = kd_mpi_vb_create_pool(&cached);
        if (pool >= 0) {
            const k_vb_blk_handle block =
                kd_mpi_vb_get_block(static_cast<k_u32>(pool), static_cast<k_u32>(nv12.size()), nullptr);
            const std::uint64_t physical = kd_mpi_vb_handle_to_phyaddr(block);
            void* mapped = kd_mpi_sys_mmap_cached(physical, static_cast<k_u32>(nv12.size()));
            if (block != VB_INVALID_HANDLE && mapped != nullptr) {
                std::memcpy(mapped, nv12.data(), nv12.size());
                double total = 0.0, worst = 0.0;
                for (int i = 0; i < 10; ++i) {
                    const auto begin = Clock::now();
                    (void)kd_mpi_sys_mmz_flush_cache(physical, mapped,
                                                     static_cast<k_u32>(nv12.size()));
                    const double ms =
                        std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
                    total += ms;
                    worst = std::max(worst, ms);
                }
                std::printf("RESULT stage=diagnose op=mmz_flush_cache bytes=%zu mean_ms=%.2f max_ms=%.2f\n",
                            nv12.size(), total / 10.0, worst);
            }
            if (mapped != nullptr) (void)kd_mpi_sys_munmap(mapped, static_cast<k_u32>(nv12.size()));
            if (block != VB_INVALID_HANDLE) (void)kd_mpi_vb_release_block(block);
            (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(pool));
        }
    }

    /* 写文件：用与录像相同的大小与路径形状。 */
    constexpr std::size_t kBytes = 218U * 1024U;
    std::vector<std::uint8_t> payload(kBytes, 0x5A);
    if (mkdir("/data/probe", 0777) != 0 && errno != EEXIST) {
        std::printf("LEVEL=ERROR diagnose mkdir_failed\n");
        return;
    }
    const std::array<std::size_t, 3> chunks{4096U, 65536U, kBytes};
    for (const std::size_t chunk : chunks) {
        double total = 0.0, worst = 0.0;
        for (int i = 0; i < 5; ++i) {
            char path[96]{};
            std::snprintf(path, sizeof(path), "/data/probe/diag_%zu_%d.bin", chunk, i);
            const auto begin = Clock::now();
            const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
            if (fd < 0) {
                std::printf("LEVEL=ERROR diagnose open_failed errno=%d\n", errno);
                return;
            }
            std::size_t offset = 0;
            while (offset < kBytes) {
                const auto piece = std::min(chunk, kBytes - offset);
                const auto written = ::write(fd, payload.data() + offset, piece);
                if (written <= 0) break;
                offset += static_cast<std::size_t>(written);
            }
            (void)::close(fd);
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
            total += ms;
            worst = std::max(worst, ms);
            (void)::unlink(path);
        }
        const double mibs = (static_cast<double>(kBytes) / (1024.0 * 1024.0)) / (total / 5.0 / 1000.0);
        std::printf("RESULT stage=diagnose op=write_218k chunk=%zu mean_ms=%.2f max_ms=%.2f mibs=%.2f\n",
                    chunk, total / 5.0, worst, mibs);
    }
}

} // namespace

namespace {

/* 录像主体：Encoder / BufferedStorage / FrameChannel 都在这个作用域里，
 * 返回时先析构（释放 VENC 通道与 VB 池），再让调用方退出 VB。 */
int run_record(dart::recorder::Config& config, std::uint32_t fps, std::uint32_t quality,
               int seconds) noexcept {
    dart::recorder::RecorderStatus status{};
    dart::recorder::FrameChannel channel{};
    if (!channel.prepare(config, status)) {
        std::printf("LEVEL=ERROR channel_prepare_failed\n");
        return 1;
    }
    int result = 0;
    {
        dart::recorder::Encoder encoder{config};
        const auto area = static_cast<std::size_t>(kWidth) * kHeight;
        if (!encoder.prepare()) {
            std::printf("LEVEL=ERROR encoder_prepare_failed\n");
            return 1;
        }
        std::printf("INFO encoder ready slot_bytes=%zu\n", encoder.max_output_bytes());
        dart::recorder::BufferedStorage storage{config, channel, status, nullptr};
        if (!storage.prepare(area, encoder.max_output_bytes())) {
            std::printf("LEVEL=ERROR storage_prepare_failed\n");
            return 1;
        }
        status.reset_session();
        if (!storage.open()) {
            std::printf("LEVEL=ERROR storage_open_failed\n");
            return 1;
        }
        channel.open();
        std::printf("INFO recording root=%s fps=%u quality=%u seconds=%d\n", kRoot, fps, quality,
                    seconds);

        std::vector<std::uint16_t> frame(static_cast<std::size_t>(kWidth) * kHeight);
        const auto period = std::chrono::microseconds{1'000'000 / static_cast<long long>(fps)};
        const auto deadline = Clock::now() + std::chrono::seconds{seconds};
        auto next = Clock::now();
        std::uint64_t offered = 0, rejected = 0, encoded_bytes = 0, attempts = 0;
        double encode_total_ms = 0.0, encode_max_ms = 0.0;
        while (Clock::now() < deadline) {
            fill(frame, static_cast<std::uint32_t>(attempts));
            const auto view = view_of(frame, attempts + 1U);
            const auto begin = Clock::now();
            auto image = encoder.encode(view);
            const double encode_ms =
                std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
            ++attempts;
            if (image.valid()) {
                encoded_bytes += image.size();
                encode_total_ms += encode_ms;
                encode_max_ms = std::max(encode_max_ms, encode_ms);
                dart::recorder::FrameEvent event{};
                event.input_index = attempts;
                event.source_sequence = view.sequence;
                event.received_us = view.received.count();
                event.decision = dart::recorder::EventDecision::kAccepted;
                if (storage.submit(image, event))
                    ++offered;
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
            "RESULT stage=record attempts=%llu submitted=%llu rejected=%llu encoded_bytes=%llu "
            "written=%llu buffer_full=%llu write_fail=%llu bytes=%llu encode_mean_ms=%.2f "
            "encode_max_ms=%.2f io_mean_us=%llu io_max_us=%llu dir=%s error=%d errno=%d\n",
            static_cast<unsigned long long>(attempts),
            static_cast<unsigned long long>(offered),
            static_cast<unsigned long long>(rejected),
            static_cast<unsigned long long>(encoded_bytes),
            static_cast<unsigned long long>(stats.written),
            static_cast<unsigned long long>(stats.buffer_dropped),
            static_cast<unsigned long long>(stats.write_fail),
            static_cast<unsigned long long>(stats.bytes), encode_mean, encode_max_ms,
            static_cast<unsigned long long>(stats.write_attempts == 0
                ? 0
                : stats.io_total_us / stats.write_attempts),
            static_cast<unsigned long long>(stats.io_max_us), details.directory.data(),
            static_cast<int>(status.last_error()), details.system_error);
    }
    return result;
}

} // namespace

int main(int argc, char** argv) {
    std::uint32_t fps = 30;
    std::uint32_t quality = 20;
    int seconds = 20;
    bool diagnose = false;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--fps" && i + 1 < argc) fps = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        else if (arg == "--quality" && i + 1 < argc) quality = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        else if (arg == "--seconds" && i + 1 < argc) seconds = std::atoi(argv[++i]);
        else if (arg == "--diagnose") diagnose = true;
        else if (arg == "-h" || arg == "--help") {
            std::printf("usage: board_jpeg_record [--fps N] [--quality N] [--seconds N] [--diagnose]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    if (fps == 0 || fps > 120 || seconds <= 0 || quality == 0 || quality > 99) {
        std::printf("LEVEL=ERROR op=args\n");
        return 2;
    }

    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    /* VB 是内核级资源：上一个进程退出不会释放它。检测到"已初始化"就先显式退出，
     * 让探针可以在一台已经跑过相机的板子上反复运行（不必每次 DC 断电）。 */
    if (kd_mpi_vb_set_config(&vb) != 0) {
        (void)kd_mpi_vb_exit();
        if (kd_mpi_vb_set_config(&vb) != 0) {
            std::printf("LEVEL=ERROR vb_set_config_failed\n");
            return 1;
        }
    }
    if (kd_mpi_vb_init() != 0) {
        std::printf("LEVEL=ERROR vb_init_failed\n");
        return 1;
    }

    if (diagnose) {
        std::vector<std::uint16_t> frame(static_cast<std::size_t>(kWidth) * kHeight);
        fill(frame, 0);
        run_diagnose(frame);
        (void)kd_mpi_vb_exit();
        return 0;
    }

    dart::recorder::Config config{};
    config.width = kWidth;
    config.height = kHeight;
    config.fps = fps;
    config.image_format = dart::recorder::ImageFormat::kJpeg;
    config.jpeg_quality = quality;
    config.jpeg_encoder_factory = &dart::board::create_jpeg_encoder;
    config.queue_slots = 6;
    config.storage_check_frames = 1;
    config.keep_sessions = 1;
    config.max_file_bytes = 400ULL * 1024ULL * 1024ULL;
    config.output_directory = kRoot;
    if (dart::recorder::Record::validate(config) != dart::recorder::Error::kNone) {
        std::printf("LEVEL=ERROR validate_failed\n");
        (void)kd_mpi_vb_exit();
        return 1;
    }

    const int result = run_record(config, fps, quality, seconds);
    std::printf("RESULT stage=done\n");
    (void)kd_mpi_vb_exit();
    return result;
}
