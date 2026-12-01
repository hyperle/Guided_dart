/* 2d_parallel —— 相机 2D 与录像 2D 并行吞吐探针
 *
 * 背景：方案二在录像线程里加了一个 NONAI_2D 通道（RGB565→NV12），而相机
 * 采集线程的 2D 通道（RGB888→RGB565）同时在跑。两者共享同一个 2D 引擎
 * （K_NONAI_2D_MAX_DEV_NUMS=1）。需要回答：
 *   1. 两个通道能否长期并行（不互相超时/死锁）？
 *   2. 并行时各自每帧耗时与单独运行时差多少？
 *   3. 相机通道（识别帧率的来源）吞吐是否被录像通道拖慢？
 *
 * 做法：合成帧，两个线程各自 send→get→release 自己的 2D 通道：
 *   A（相机）：RGB888 1088×1280（stride 3264）→ RGB565（stride 2176）
 *   B（录像）：RGB565 1088×1280（stride 2176）→ NV12（stride 1088）
 * A 全速跑，B 按 --fps 节拍（默认 60）。跑 --seconds 秒后打印统计。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_2d_parallel                    A 全速 + B 60fps，5 秒
 *   /sdcard/app/board_2d_parallel --fps 30 --seconds 10
 *   /sdcard/app/board_2d_parallel --solo-b           只跑 B（基线：单独 2D 耗时）
 *   /sdcard/app/board_2d_parallel --solo-a           只跑 A（相机基线）
 */

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>
#include <vector>

#include <unistd.h>

#include "k_module.h"
#include "k_nonai_2d_comm.h"
#include "k_sys_comm.h"
#include "k_vb_comm.h"
#include "k_video_comm.h"
#include "mpi_nonai_2d_api.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = 1080;
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kPitch = (kWidth + 15U) & ~15U; /* 1088 */
constexpr std::uint32_t kRgb888Stride = kPitch * 3U;     /* 3264 */
constexpr std::uint32_t kRgb565Stride = kPitch * 2U;     /* 2176 */

std::uint32_t align_page(std::size_t bytes) noexcept {
    constexpr std::size_t kPage = 4096U;
    return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
}

double ms_since(Clock::time_point begin) noexcept {
    return std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
}

struct Timing {
    std::uint64_t count = 0;
    double total_ms = 0.0, max_ms = 0.0;
    void add(double ms) {
        ++count;
        total_ms += ms;
        max_ms = std::max(max_ms, ms);
    }
    double mean() const noexcept { return count != 0 ? total_ms / static_cast<double>(count) : 0.0; }
};

void fill_rgb888(std::uint8_t* pixels, std::uint32_t stride) noexcept {
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        auto* row = pixels + static_cast<std::size_t>(y) * stride;
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            row[x * 3U + 0U] = static_cast<std::uint8_t>(x * 255U / kWidth);
            row[x * 3U + 1U] = static_cast<std::uint8_t>(y * 255U / kHeight);
            row[x * 3U + 2U] = static_cast<std::uint8_t>(32U + (x & 0x3FU));
        }
    }
}

void fill_rgb565(std::uint8_t* pixels, std::uint32_t stride) noexcept {
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        auto* row = pixels + static_cast<std::size_t>(y) * stride;
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const auto r = static_cast<std::uint16_t>(x * 31U / kWidth);
            const auto g = static_cast<std::uint16_t>(y * 63U / kHeight);
            const auto b = static_cast<std::uint16_t>(16U + (x & 0x1FU));
            const auto value = static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
            row[x * 2U + 0U] = static_cast<std::uint8_t>(value & 0xFFU);
            row[x * 2U + 1U] = static_cast<std::uint8_t>(value >> 8U);
        }
    }
}

/* 创建 2D 通道：输入池（可选，给本线程的帧用）+ 输出池（attach 给通道）。 */
struct Channel {
    k_u32 chn = 0xFFFFFFFFU;
    std::int32_t pool = -1;
    std::int32_t in_pool = -1;
    k_vb_blk_handle block = VB_INVALID_HANDLE;
    std::uint64_t physical = 0;
    void* virt = nullptr;
    std::uint32_t bytes = 0;
};

bool make_channel(
    Channel& ch, std::uint32_t out_stride_bytes, std::uint32_t out_size,
    k_pixel_format out_format) noexcept {
    ch.bytes = align_page(static_cast<std::size_t>(out_stride_bytes) * kHeight);
    k_vb_pool_config pool{};
    pool.blk_cnt = 4;
    pool.blk_size = ch.bytes;
    pool.mode = VB_REMAP_MODE_NOCACHE;
    ch.pool = kd_mpi_vb_create_pool(&pool);
    if (ch.pool < 0)
        return false;
    if (kd_mpi_nonai_2d_request_chn(&ch.chn) != 0)
        return false;
    if (kd_mpi_nonai_2d_attach_vb_pool(ch.chn, static_cast<k_u32>(ch.pool)) != 0)
        return false;
    k_nonai_2d_chn_attr attr{};
    attr.mode = K_NONAI_2D_CALC_MODE_CSC;
    attr.dst_fmt = out_format;
    if (kd_mpi_nonai_2d_create_chn(ch.chn, &attr) != 0)
        return false;
    if (kd_mpi_nonai_2d_start_chn(ch.chn) != 0)
        return false;
    return true;
}

void destroy_channel(Channel& ch) noexcept {
    if (ch.chn != 0xFFFFFFFFU) {
        (void)kd_mpi_nonai_2d_stop_chn(ch.chn);
        (void)kd_mpi_nonai_2d_detach_vb_pool(ch.chn);
        (void)kd_mpi_nonai_2d_destroy_chn(ch.chn);
        (void)kd_mpi_nonai_2d_release_chn(ch.chn);
        ch.chn = 0xFFFFFFFFU;
    }
    /* 先交还输入块与映射，再销毁池：块被占用时 destroy_pool 会失败，
     * 内核 VB 状态留给下一个进程（板端踩过）。 */
    if (ch.virt != nullptr) {
        (void)kd_mpi_sys_munmap(ch.virt, ch.bytes);
        ch.virt = nullptr;
    }
    if (ch.block != VB_INVALID_HANDLE) {
        (void)kd_mpi_vb_release_block(ch.block);
        ch.block = VB_INVALID_HANDLE;
    }
    if (ch.pool >= 0) {
        (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(ch.pool));
        ch.pool = -1;
    }
    if (ch.in_pool >= 0) {
        (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(ch.in_pool));
        ch.in_pool = -1;
    }
}

/* 输入块：本通道的源帧（cached，CPU 写一次后 flush）。 */
bool make_input(Channel& ch, std::uint32_t stride) noexcept {
    ch.bytes = align_page(static_cast<std::size_t>(stride) * kHeight);
    k_vb_pool_config pool{};
    pool.blk_cnt = 2;
    pool.blk_size = ch.bytes;
    pool.mode = VB_REMAP_MODE_CACHED;
    ch.in_pool = kd_mpi_vb_create_pool(&pool);
    if (ch.in_pool < 0)
        return false;
    ch.block = kd_mpi_vb_get_block(static_cast<k_u32>(ch.in_pool), ch.bytes, nullptr);
    if (ch.block == VB_INVALID_HANDLE)
        return false;
    ch.physical = kd_mpi_vb_handle_to_phyaddr(ch.block);
    ch.virt = kd_mpi_sys_mmap_cached(ch.physical, ch.bytes);
    if (ch.virt == nullptr || ch.virt == reinterpret_cast<void*>(-1))
        return false;
    return true;
}

/* 处理循环：send 输入帧 → get 输出帧 → release；记录耗时。 */
void run_channel(
    const Channel& ch, const Channel& input, k_pixel_format in_format, std::uint32_t in_stride,
    std::chrono::microseconds period, const std::atomic<bool>& stop, Timing& timing,
    std::uint32_t& errors) noexcept {
    k_video_frame_info in{};
    in.mod_id = K_ID_NONAI_2D;
    in.pool_id = static_cast<k_u32>(input.in_pool);
    in.v_frame.width = kPitch;
    in.v_frame.height = kHeight;
    in.v_frame.stride[0] = in_stride;
    in.v_frame.phys_addr[0] = input.physical;
    in.v_frame.virt_addr[0] = reinterpret_cast<k_u64>(input.virt);
    in.v_frame.pixel_format = in_format;

    auto next = Clock::now();
    while (!stop.load(std::memory_order_acquire)) {
        const auto begin = Clock::now();
        k_video_frame_info out{};
        if (kd_mpi_nonai_2d_send_frame(ch.chn, &in, 100) == 0
            && kd_mpi_nonai_2d_get_frame(ch.chn, &out, 100) == 0) {
            (void)kd_mpi_nonai_2d_release_frame(ch.chn, &out);
            timing.add(ms_since(begin));
        } else {
            ++errors;
        }
        if (period.count() > 0) {
            next += period;
            std::this_thread::sleep_until(next);
        }
    }
}

} // namespace

int main(int argc, char** argv) {
    std::uint32_t fps = 60;
    int seconds = 5;
    bool solo_a = false, solo_b = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--fps") == 0 && i + 1 < argc) {
            fps = static_cast<std::uint32_t>(std::atoi(argv[++i]));
        } else if (std::strcmp(argv[i], "--seconds") == 0 && i + 1 < argc) {
            seconds = std::atoi(argv[++i]);
        } else if (std::strcmp(argv[i], "--solo-a") == 0) {
            solo_a = true;
        } else if (std::strcmp(argv[i], "--solo-b") == 0) {
            solo_b = true;
        } else if (std::strcmp(argv[i], "-h") == 0 || std::strcmp(argv[i], "--help") == 0) {
            std::printf("usage: %s [--fps N] [--seconds N] [--solo-a|--solo-b]\n", argv[0]);
            return 0;
        }
    }
    if (fps == 0 || fps > 120 || seconds <= 0) {
        std::printf("LEVEL=ERROR op=args\n");
        return 2;
    }

    k_vb_config vb{};
    vb.max_pool_cnt = 64;
    if (kd_mpi_vb_set_config(&vb) != 0) {
        (void)kd_mpi_vb_exit();
        if (kd_mpi_vb_set_config(&vb) != 0)
            return 1;
    }
    if (kd_mpi_vb_init() != 0)
        return 1;

    Channel ch_a{}, ch_b{};
    Channel in_a{}, in_b{};
    int result = 1;
    do {
        /* 输入块：A = RGB888 3264 stride，B = RGB565 2176 stride。 */
        if (!make_input(in_a, kRgb888Stride) || !make_input(in_b, kRgb565Stride)) {
            std::printf("LEVEL=ERROR stage=input_block\n");
            break;
        }
        fill_rgb888(static_cast<std::uint8_t*>(in_a.virt), kRgb888Stride);
        fill_rgb565(static_cast<std::uint8_t*>(in_b.virt), kRgb565Stride);
        if (kd_mpi_sys_mmz_flush_cache(in_a.physical, in_a.virt, in_a.bytes) != 0
            || kd_mpi_sys_mmz_flush_cache(in_b.physical, in_b.virt, in_b.bytes) != 0) {
            std::printf("LEVEL=ERROR stage=flush\n");
            break;
        }
        if (!make_channel(ch_a, kRgb565Stride, 0, PIXEL_FORMAT_RGB_565)
            || !make_channel(ch_b, kPitch, 0, PIXEL_FORMAT_YUV_SEMIPLANAR_420)) {
            std::printf("LEVEL=ERROR stage=channel\n");
            break;
        }
        /* 通道 A 的输出宽 = 1088（输入描述 1088 宽），行宽 2176；
         * 通道 B 的输出宽 1088，行宽 1088。 */
        std::printf("INFO channels a=%u b=%u fps=%u seconds=%d solo_a=%d solo_b=%d\n",
                    ch_a.chn, ch_b.chn, fps, seconds, solo_a ? 1 : 0, solo_b ? 1 : 0);

        const auto period = std::chrono::microseconds{1'000'000 / static_cast<long long>(fps)};
        std::atomic<bool> stop{false};
        Timing ta, tb;
        std::uint32_t ea = 0, eb = 0;
        const auto deadline = Clock::now() + std::chrono::seconds{seconds};
        std::thread thread_a, thread_b;
        if (!solo_b)
            thread_a = std::thread([&] {
                run_channel(ch_a, in_a, PIXEL_FORMAT_RGB_888, kRgb888Stride,
                            std::chrono::microseconds{0}, stop, ta, ea);
            });
        if (!solo_a)
            thread_b = std::thread([&] {
                run_channel(ch_b, in_b, PIXEL_FORMAT_RGB_565, kRgb565Stride, period, stop, tb, eb);
            });
        while (Clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds{50});
        stop.store(true, std::memory_order_release);
        if (thread_a.joinable()) thread_a.join();
        if (thread_b.joinable()) thread_b.join();

        std::printf(
            "RESULT stage=parallel fps=%u seconds=%d a_frames=%llu a_mean_ms=%.2f a_max_ms=%.2f "
            "a_err=%u a_throughput=%.1f b_frames=%llu b_mean_ms=%.2f b_max_ms=%.2f b_err=%u "
            "b_throughput=%.1f\n",
            fps, seconds, static_cast<unsigned long long>(ta.count), ta.mean(), ta.max_ms, ea,
            seconds > 0 ? static_cast<double>(ta.count) / static_cast<double>(seconds) : 0.0,
            static_cast<unsigned long long>(tb.count), tb.mean(), tb.max_ms, eb,
            seconds > 0 ? static_cast<double>(tb.count) / static_cast<double>(seconds) : 0.0);
        result = (ea == 0 && eb == 0) ? 0 : 3;
    } while (false);

    destroy_channel(ch_a);
    destroy_channel(ch_b);
    destroy_channel(in_a);
    destroy_channel(in_b);
    (void)kd_mpi_vb_exit();
    std::printf("RESULT stage=done\n");
    return result;
}
