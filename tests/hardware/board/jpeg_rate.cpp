/* jpeg_rate —— 板端 JPEG 编码速率探针（硬件 VENC MJPEG + CPU 灰度基线）
 *
 * 问题：彩色 1080×1280 逐帧 PNG 在这块板上是 208~229 ms/帧（≈4.5 fps），
 * 差 30 fps 一个数量级。这一轮只回答一个问题：**JPEG 用哪种实现、什么质量，
 * 能到 30 fps**，以及对应的单帧字节数与需要的写盘带宽。
 *
 * 不碰相机：输入是合成 RGB565 帧（渐变 + 噪声），因此不需要 VICAP/传感器，
 * 也不会有"相机驱动被反复 init/exit 弄坏"的风险。
 *
 * 阶段（--only 可单独跑）：
 *   convert  RGB565 → NV12 的 CPU 转换耗时（硬件 JPEG 的输入准备）
 *   hw       硬件 VENC MJPEG，按质量扫描：每帧 send→get 的耗时与字节数
 *   sw       CPU 基线灰度 JPEG（streaming/jpeg.c），只报数（预期很慢）
 *
 * 判据说明：录像流水线里编码（组件线程）与写盘（文件线程）是并行的，
 * 所以"能到 30 fps"要求 max(编码, 写盘) ≤ 33.3 ms，并且存储能持续吃下
 * 字节数 × 30。这里同时打印 fps 上限与 30 fps 所需的 MiB/s。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_jpeg_rate
 *   /sdcard/app/board_jpeg_rate --only hw --frames 12
 *   /sdcard/app/board_jpeg_rate --only sw
 */

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <vector>

#include <unistd.h>

#include "k_sys_comm.h"
#include "k_vb_comm.h"
#include "k_venc_comm.h"
#include "mpi_sys_api.h"
#include "mpi_vb_api.h"
#include "mpi_venc_api.h"

#include "camera/frame_view.hpp"
#include "recorder/encoding/pixels.hpp"
#include "streaming/jpeg.h"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = 1080;   /* 相机交付宽度 */
constexpr std::uint32_t kHeight = 1280;
constexpr std::uint32_t kStride = (kWidth + 15U) & ~15U; /* VENC 要求 16 对齐（1088） */
constexpr std::uint32_t kFramePeriodUs = 33333U;         /* 30 fps */

double elapsed_ms(Clock::time_point begin, Clock::time_point end) noexcept {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

std::uint32_t align_page(std::size_t bytes) noexcept {
    constexpr std::size_t kPage = 4096U;
    return static_cast<std::uint32_t>((bytes + kPage - 1U) & ~(kPage - 1U));
}

struct Timing {
    std::vector<double> samples;
    void add(double ms) { samples.push_back(ms); }
    double mean() const {
        double total = 0.0;
        for (const double value : samples) total += value;
        return samples.empty() ? 0.0 : total / static_cast<double>(samples.size());
    }
    double percentile(double fraction) const {
        if (samples.empty()) return 0.0;
        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        const auto index =
            static_cast<std::size_t>(fraction * static_cast<double>(sorted.size() - 1U) + 0.5);
        return sorted[std::min(index, sorted.size() - 1U)];
    }
    double max() const {
        return samples.empty() ? 0.0 : *std::max_element(samples.begin(), samples.end());
    }
};

struct Rng {
    std::uint32_t state = 0x12345678U;
    std::uint32_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return state;
    }
    int noise(int amplitude) noexcept {
        if (amplitude <= 0) return 0;
        return static_cast<int>(next() % static_cast<unsigned>(2 * amplitude + 1)) - amplitude;
    }
};

/* 合成一帧 RGB565：渐变 + 小噪声（近似真实场景的细节密度），
 * 与 board_png_rate 用同一套生成器，方便横向比较。 */
void fill_frame(std::vector<std::uint16_t>& frame, int noise_amplitude) noexcept {
    Rng rng{};
    for (std::uint32_t y = 0; y < kHeight; ++y) {
        for (std::uint32_t x = 0; x < kWidth; ++x) {
            const int jitter = rng.noise(noise_amplitude);
            const int r = std::clamp(static_cast<int>(x * 31U / kWidth) + jitter, 0, 31);
            const int g = std::clamp(static_cast<int>(y * 63U / kHeight) + jitter, 0, 63);
            const int b = std::clamp(16 + jitter * 2, 0, 31);
            frame[static_cast<std::size_t>(y) * kWidth + x] =
                static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
        }
    }
}

dart::camera::FrameView view_of(const std::vector<std::uint16_t>& frame) noexcept {
    dart::camera::FrameView view;
    view.pixels = std::span<const std::byte>(
        reinterpret_cast<const std::byte*>(frame.data()),
        static_cast<std::size_t>(kWidth) * 2U * kHeight);
    view.width = kWidth;
    view.height = kHeight;
    view.stride = kWidth * 2U;
    view.format = dart::camera::PixelFormat::kRgb565;
    return view;
}

void report(const char* stage, double quality, const Timing& timing, std::size_t bytes,
            const char* extra = "") noexcept {
    const double mean = timing.mean();
    const double fps = mean > 0.0 ? 1000.0 / mean : 0.0;
    const double mibs_at_30 = static_cast<double>(bytes) * 30.0 / (1024.0 * 1024.0);
    std::printf(
        "RESULT stage=%s q=%.0f frames=%zu mean_ms=%.2f p50_ms=%.2f p95_ms=%.2f max_ms=%.2f "
        "bytes=%zu kib=%.1f fps_ceiling=%.2f mibs_at_30fps=%.2f %s\n",
        stage, quality, timing.samples.size(), mean, timing.percentile(0.5),
        timing.percentile(0.95), timing.max(), bytes, static_cast<double>(bytes) / 1024.0, fps,
        mibs_at_30, extra);
}

/* ------------------------------------------------------------ NV12 转换成本 */

int run_convert(std::vector<std::uint16_t>& frame, int rounds) {
    const auto view = view_of(frame);
    std::vector<std::uint8_t> y(static_cast<std::size_t>(kStride) * kHeight);
    std::vector<std::uint8_t> uv(static_cast<std::size_t>(kStride) * kHeight / 2U);
    dart::recorder::pixels::to_nv12(view, y.data(), kStride, uv.data(), kStride); /* 预热 */
    Timing timing{};
    for (int i = 0; i < rounds; ++i) {
        const auto begin = Clock::now();
        dart::recorder::pixels::to_nv12(view, y.data(), kStride, uv.data(), kStride);
        timing.add(elapsed_ms(begin, Clock::now()));
    }
    report("convert", 0.0, timing, 0, "op=rgb565_to_nv12");
    return 0;
}

/* --------------------------------------------------- 硬件 VENC MJPEG 编码 */

struct VencChannel {
    std::uint32_t channel = 0;
    std::int32_t input_pool = -1, stream_pool = -1;
    k_vb_blk_handle input_block = VB_INVALID_HANDLE;
    std::uint64_t input_physical = 0;
    void* input = nullptr;
    std::uint32_t input_bytes = 0, uv_offset = 0;
    bool requested = false, attached = false, created = false, started = false;
};

int open_venc(VencChannel& ch, std::uint32_t quality) {
    ch.uv_offset = align_page(static_cast<std::size_t>(kStride) * kHeight);
    ch.input_bytes = ch.uv_offset + align_page(static_cast<std::size_t>(kStride) * kHeight / 2U);

    k_vb_pool_config input_config{};
    input_config.blk_cnt = 1;
    input_config.blk_size = ch.input_bytes;
    input_config.mode = VB_REMAP_MODE_CACHED;
    ch.input_pool = kd_mpi_vb_create_pool(&input_config);
    std::printf("STEP hw input_pool=%d blk=%u\n", static_cast<int>(ch.input_pool),
                static_cast<unsigned>(ch.input_bytes));
    if (ch.input_pool < 0) return 1;
    ch.input_block = kd_mpi_vb_get_block(static_cast<k_u32>(ch.input_pool), ch.input_bytes, nullptr);
    if (ch.input_block == VB_INVALID_HANDLE) {
        std::printf("LEVEL=ERROR hw input_block_failed\n");
        return 1;
    }
    ch.input_physical = kd_mpi_vb_handle_to_phyaddr(ch.input_block);
    if (ch.input_physical == 0) {
        std::printf("LEVEL=ERROR hw input_physical_zero\n");
        return 1;
    }
    ch.input = kd_mpi_sys_mmap_cached(ch.input_physical, ch.input_bytes);
    if (ch.input == nullptr) {
        std::printf("LEVEL=ERROR hw input_map_failed\n");
        return 1;
    }

    k_vb_pool_config stream_config{};
    stream_config.blk_cnt = 4;
    /* 压缩输出块：给足 NV12 整帧大小，避免高质量 JPEG 超出块尺寸。 */
    stream_config.blk_size = align_page(static_cast<std::size_t>(kStride) * kHeight * 3U / 2U);
    stream_config.mode = VB_REMAP_MODE_NOCACHE;
    ch.stream_pool = kd_mpi_vb_create_pool(&stream_config);
    std::printf("STEP hw stream_pool=%d blk=%u\n", static_cast<int>(ch.stream_pool),
                static_cast<unsigned>(stream_config.blk_size));
    if (ch.stream_pool < 0) return 1;

    k_s32 rc = kd_mpi_venc_request_chn(&ch.channel);
    std::printf("STEP hw request_chn rc=%d chn=%u\n", static_cast<int>(rc), ch.channel);
    if (rc != 0) return 1;
    ch.requested = true;
    rc = kd_mpi_venc_attach_vb_pool(ch.channel, static_cast<k_u32>(ch.stream_pool));
    std::printf("STEP hw attach_pool rc=%d\n", static_cast<int>(rc));
    if (rc != 0) return 1;
    ch.attached = true;

    k_venc_chn_attr attr{};
    attr.venc_attr.type = K_PT_JPEG;
    attr.venc_attr.profile = VENC_PROFILE_NONE;
    attr.venc_attr.pic_width = kStride;
    attr.venc_attr.pic_height = kHeight;
    attr.rc_attr.rc_mode = K_VENC_RC_MODE_MJPEG_FIXQP;
    attr.rc_attr.mjpeg_fixqp.src_frame_rate = 30;
    attr.rc_attr.mjpeg_fixqp.dst_frame_rate = 30;
    attr.rc_attr.mjpeg_fixqp.q_factor = quality;
    rc = kd_mpi_venc_create_chn(ch.channel, &attr);
    std::printf("STEP hw create_chn rc=%d q=%u\n", static_cast<int>(rc), quality);
    if (rc != 0) return 1;
    ch.created = true;
    rc = kd_mpi_venc_start_chn(ch.channel);
    std::printf("STEP hw start_chn rc=%d\n", static_cast<int>(rc));
    if (rc != 0) return 1;
    ch.started = true;
    return 0;
}

void close_venc(VencChannel& ch) {
    if (ch.started) (void)kd_mpi_venc_stop_chn(ch.channel);
    if (ch.created) (void)kd_mpi_venc_destroy_chn(ch.channel);
    if (ch.requested) (void)kd_mpi_venc_release_chn(ch.channel);
    if (ch.input != nullptr) (void)kd_mpi_sys_munmap(ch.input, ch.input_bytes);
    if (ch.stream_pool >= 0) (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(ch.stream_pool));
    if (ch.input_pool >= 0) (void)kd_mpi_vb_destory_pool(static_cast<k_u32>(ch.input_pool));
    ch = VencChannel{};
}

int encode_once(VencChannel& ch, std::size_t& bytes) {
    k_video_frame_info frame{};
    frame.pool_id = static_cast<k_u32>(ch.input_pool);
    frame.mod_id = K_ID_VENC;
    frame.v_frame.width = kStride;
    frame.v_frame.height = kHeight;
    frame.v_frame.pixel_format = PIXEL_FORMAT_YUV_SEMIPLANAR_420;
    frame.v_frame.stride[0] = frame.v_frame.stride[1] = kStride;
    frame.v_frame.phys_addr[0] = ch.input_physical;
    frame.v_frame.phys_addr[1] = ch.input_physical + ch.uv_offset;
    frame.v_frame.time_ref = 1;
    int rc = kd_mpi_venc_send_frame(ch.channel, &frame, 200);
    if (rc != 0) {
        std::printf("LEVEL=ERROR hw send_frame rc=%d\n", rc);
        return 1;
    }
    for (unsigned batch = 0; batch < 8; ++batch) {
        k_venc_chn_status status{};
        rc = kd_mpi_venc_query_status(ch.channel, &status);
        if (rc != 0) {
            std::printf("LEVEL=ERROR hw query_status rc=%d\n", rc);
            return 1;
        }
        std::array<k_venc_pack, 32> packs{};
        const k_u32 count = status.cur_packs != 0 ? status.cur_packs : 1U;
        if (count > packs.size()) {
            std::printf("LEVEL=ERROR hw pack_overflow\n");
            return 1;
        }
        k_venc_stream stream{packs.data(), count};
        rc = kd_mpi_venc_get_stream(ch.channel, &stream, 200);
        if (rc != 0) {
            std::printf("LEVEL=ERROR hw get_stream rc=%d\n", rc);
            return 1;
        }
        std::size_t total = 0;
        bool picture = false;
        for (k_u32 i = 0; i < stream.pack_cnt; ++i) {
            total += packs[i].len;
            picture = picture || packs[i].type != K_VENC_HEADER;
        }
        rc = kd_mpi_venc_release_stream(ch.channel, &stream);
        if (rc != 0) {
            std::printf("LEVEL=ERROR hw release_stream rc=%d\n", rc);
            return 1;
        }
        if (picture) {
            bytes = total;
            return 0;
        }
    }
    std::printf("LEVEL=ERROR hw picture_missing\n");
    return 1;
}

int run_hw(std::vector<std::uint16_t>& frame, int frames, const std::vector<int>& qualities) {
    const auto view = view_of(frame);
    std::vector<std::uint8_t> nv12(static_cast<std::size_t>(kStride) * kHeight * 3U / 2U);
    /* 先把 NV12 准备好（转换成本单独报，不混进编码耗时）。 */
    dart::recorder::pixels::to_nv12(view, nv12.data(), kStride, nv12.data() + static_cast<std::size_t>(kStride) * kHeight, kStride);

    for (const int quality : qualities) {
        VencChannel ch{};
        if (open_venc(ch, static_cast<std::uint32_t>(quality)) != 0) {
            close_venc(ch);
            std::printf("RESULT stage=hw q=%d skipped=open_failed\n", quality);
            continue;
        }
        std::memcpy(ch.input, nv12.data(), ch.uv_offset + static_cast<std::size_t>(kStride) * kHeight / 2U);
        (void)kd_mpi_sys_mmz_flush_cache(ch.input_physical, ch.input, ch.input_bytes);
        Timing timing{};
        std::size_t bytes = 0;
        bool failed = false;
        /* 预热一帧（首帧含编码器启用的定值开销，单独去掉）。 */
        if (encode_once(ch, bytes) != 0) failed = true;
        for (int i = 0; !failed && i < frames; ++i) {
            const auto begin = Clock::now();
            if (encode_once(ch, bytes) != 0) {
                failed = true;
                break;
            }
            timing.add(elapsed_ms(begin, Clock::now()));
        }
        if (!failed) report("hw", static_cast<double>(quality), timing, bytes, "codec=venc-mjpeg");
        else std::printf("RESULT stage=hw q=%d failed=1\n", quality);
        if (qualities.size() > 1)
            close_venc(ch); /* 多质量扫描才需要回收；单次测量由 --no-cleanup 直接退出 */
        ::usleep(50 * 1000);
    }
    return 0;
}

/* ------------------------------------------------------ CPU 灰度 JPEG 基线 */

int run_sw(std::vector<std::uint16_t>& frame) {
    const auto view = view_of(frame);
    std::vector<std::uint8_t> gray(static_cast<std::size_t>(kWidth) * kHeight);
    std::vector<std::uint8_t> out(static_cast<std::size_t>(kWidth) * kHeight + 65536U);
    /* 复用产品里的灰度转换：RGB565 → Y8。 */
    std::vector<std::byte> luma(gray.size());
    dart::recorder::pixels::to_luma(view, luma.data());
    std::memcpy(gray.data(), luma.data(), gray.size());

    for (const std::uint32_t quality : {50U, 75U}) {
        dart_jpeg_encoder_t encoder{};
        if (dart_jpeg_init(&encoder, quality) != DART_OK) {
            std::printf("RESULT stage=sw q=%u init_failed=1\n", quality);
            continue;
        }
        std::size_t written = 0;
        Timing timing{};
        const int rounds = 2; /* CPU 基线很慢，只取两帧就够定性 */
        bool failed = false;
        for (int i = 0; i < rounds; ++i) {
            const auto begin = Clock::now();
            const auto status = dart_jpeg_encode(&encoder, gray.data(), gray.size(), kWidth, kHeight,
                                                 kWidth, kWidth, kHeight, out.data(), out.size(),
                                                 &written);
            timing.add(elapsed_ms(begin, Clock::now()));
            if (status != DART_OK) {
                failed = true;
                break;
            }
        }
        if (!failed) report("sw", static_cast<double>(quality), timing, written, "codec=cpu-gray-jpeg");
        else std::printf("RESULT stage=sw q=%u failed=1\n", quality);
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const char* only = nullptr;
    int frames = 10;
    bool no_cleanup = false;
    std::vector<int> qualities{20, 30, 40, 50, 60, 70};
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--only" && i + 1 < argc) {
            only = argv[++i];
        } else if (arg == "--frames" && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
        } else if (arg == "--no-cleanup") {
            no_cleanup = true;
        } else if (arg == "--q" && i + 1 < argc) {
            qualities.clear();
            const char* text = argv[++i];
            int value = 0;
            while (*text != '\0') {
                if (*text >= '0' && *text <= '9') {
                    value = value * 10 + (*text - '0');
                } else if (value > 0) {
                    qualities.push_back(value);
                    value = 0;
                }
                ++text;
            }
            if (value > 0) qualities.push_back(value);
        } else if (arg == "-h" || arg == "--help") {
            std::printf(
                "usage: board_jpeg_rate [--only convert|hw|sw] [--frames N] [--q 20,40,60]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    std::printf("INFO stage=start width=%u height=%u coded_width=%u only=%s frames=%d\n", kWidth,
                kHeight, kStride, only == nullptr ? "all" : only, frames);

    std::vector<std::uint16_t> frame(static_cast<std::size_t>(kWidth) * kHeight);
    fill_frame(frame, 2);
    ::usleep(50 * 1000);

    const auto want = [&](const char* name) {
        return only == nullptr || std::strcmp(only, name) == 0;
    };

    if (want("convert")) (void)run_convert(frame, 10);
    if (want("hw") || want("sw")) {
        /* 硬件编码需要 VB 初始化。 */
        k_vb_config vb{};
        vb.max_pool_cnt = 64;
        k_s32 rc = kd_mpi_vb_set_config(&vb);
        std::printf("STEP vb set_config rc=%d\n", static_cast<int>(rc));
        if (rc != 0) return 1;
        rc = kd_mpi_vb_init();
        std::printf("STEP vb init rc=%d\n", static_cast<int>(rc));
        if (rc != 0) return 1;
        if (want("hw")) (void)run_hw(frame, frames, qualities);
        if (want("sw")) (void)run_sw(frame);
        if (no_cleanup) {
            /* 板上验证：同一进程里销毁/重建 VENC 池会让后续调用卡死。
             * 单质量测量时直接退出，把池留给进程退出时回收。 */
            std::fflush(stdout);
            ::_exit(0);
        }
        rc = kd_mpi_vb_exit();
        std::printf("STEP vb exit rc=%d\n", static_cast<int>(rc));
    }
    std::printf("RESULT stage=done\n");
    return 0;
}
