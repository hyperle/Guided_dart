/* png_rate —— 板端录像编码与落盘速率探针
 *
 * 目的：在决定"录像几何/格式/帧率/队列"之前，先拿到这台板子的真实上限。
 * 它只报数、不判分（tests/DESIGN.md §5.3）：退出码只表示各阶段是否跑完。
 *
 * 阶段（--only 可单独重跑）：
 *   synthetic  合成 RGB565 帧（smooth=渐变+小噪声，noise=均匀噪声）分别走
 *              灰度 PNG 与彩色 PNG 的真实编码路径（recorder::Encoder），
 *              报每帧耗时 p50/p95/max、输出字节数、raw 吞吐。
 *   camera     从真实相机取帧（独占 VICAP，跑前先停 dart_app），
 *              对真实帧走同样两条编码路径，并把样张写到 /data/probe/png_rate。
 *   io         把编码结果按逐帧 PNG 的方式写到 /data，量 open+write+close
 *              的耗时与 statvfs 变化（录像吞吐与容量保护的实际输入）。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_png_rate                      全部阶段
 *   /sdcard/app/board_png_rate --only synthetic
 *   /sdcard/app/board_png_rate --only camera --frames 24
 *   /sdcard/app/board_png_rate --only io --files 30
 */

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <optional>
#include <span>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

#include "camera/interface.hpp"
#include "recorder/encoding/encoders.hpp"
#include "src/recorder/encode.hpp"

namespace {

using Clock = std::chrono::steady_clock;

constexpr std::uint32_t kWidth = dart::camera::kFrameInfo.width;
constexpr std::uint32_t kHeight = dart::camera::kFrameInfo.height;
constexpr std::uint32_t kStride = dart::camera::kFrameInfo.width * 2U; /* RGB565, dense rows */
constexpr const char* kProbeDirectory = "/data/probe/png_rate";

double elapsed_ms(Clock::time_point begin, Clock::time_point end) noexcept {
    return std::chrono::duration<double, std::milli>(end - begin).count();
}

struct Timing {
    std::vector<double> samples;

    void add(double ms) { samples.push_back(ms); }
    double percentile(double fraction) const {
        if (samples.empty()) return 0.0;
        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        const auto index = static_cast<std::size_t>(fraction * static_cast<double>(sorted.size() - 1U) + 0.5);
        return sorted[std::min(index, sorted.size() - 1U)];
    }
    double mean() const {
        double total = 0.0;
        for (const double value : samples) total += value;
        return samples.empty() ? 0.0 : total / static_cast<double>(samples.size());
    }
    double max() const { return samples.empty() ? 0.0 : *std::max_element(samples.begin(), samples.end()); }
};

// Deterministic xorshift; the same pattern on every run so rounds stay comparable.
struct Rng {
    std::uint32_t state = 0x12345678U;
    std::uint32_t next() noexcept {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        return state;
    }
    unsigned noise(int amplitude) noexcept {
        if (amplitude <= 0) return 0;
        return static_cast<unsigned>(static_cast<int>(next() % static_cast<unsigned>(2 * amplitude + 1)) - amplitude);
    }
};

// One RGB565 frame, either a smooth gradient with small sensor-like noise or
// uniform noise (the incompressible worst case for RLE).
void fill_frame(std::vector<std::uint16_t>& frame, bool smooth) noexcept {
    Rng rng{};
    const auto width = static_cast<unsigned>(kWidth);
    const auto height = static_cast<unsigned>(kHeight);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            unsigned r = 0, g = 0, b = 0;
            if (smooth) {
                const int jitter = static_cast<int>(rng.noise(2));
                r = static_cast<unsigned>(std::clamp(static_cast<int>(x * 31U / width) + jitter, 0, 31));
                g = static_cast<unsigned>(std::clamp(static_cast<int>(y * 63U / height) + jitter, 0, 63));
                b = static_cast<unsigned>(std::clamp(static_cast<int>(16 + jitter), 0, 31));
            } else {
                r = rng.next() % 32U;
                g = rng.next() % 64U;
                b = rng.next() % 32U;
            }
            frame[y * width + x] = static_cast<std::uint16_t>((r << 11U) | (g << 5U) | b);
        }
    }
}

dart::camera::FrameView view_of(const std::vector<std::uint16_t>& frame) noexcept {
    dart::camera::FrameView view;
    view.pixels = std::span<const std::byte>(
        reinterpret_cast<const std::byte*>(frame.data()),
        static_cast<std::size_t>(kStride) * kHeight);
    view.width = kWidth;
    view.height = kHeight;
    view.stride = kStride;
    view.format = dart::camera::PixelFormat::kRgb565;
    return view;
}

const char* format_name(dart::recorder::ImageFormat format) noexcept {
    switch (format) {
    case dart::recorder::ImageFormat::kPng: return "png-gray";
    case dart::recorder::ImageFormat::kPngColor: return "png-color";
    default: return "other";
    }
}

struct EncodeResult {
    bool ok = false;
    std::size_t bytes = 0;
    double ms = 0.0;
};

struct EncoderSlot {
    dart::recorder::Config config{};
    std::unique_ptr<dart::recorder::Encoder> encoder{};
    std::vector<std::byte> copy{};

    bool prepare(dart::recorder::ImageFormat format) noexcept {
        config.width = kWidth;
        config.height = kHeight;
        config.image_format = format;
        encoder = std::make_unique<dart::recorder::Encoder>(config);
        if (!encoder->prepare()) {
            std::printf("LEVEL=ERROR stage=prepare format=%s\n", format_name(format));
            return false;
        }
        std::printf(
            "INFO format=%s workspace_bytes=%zu slot_bytes=%zu\n", format_name(format),
            encoder->memory_bytes(), encoder->max_output_bytes());
        return true;
    }

    EncodeResult run(const dart::camera::FrameView& view) noexcept {
        const auto begin = Clock::now();
        const auto image = encoder->encode(view);
        const auto end = Clock::now();
        EncodeResult result{};
        result.ms = elapsed_ms(begin, end);
        result.bytes = image.size();
        result.ok = image.valid();
        return result;
    }

    // Copy the encoded bytes out of the encoder workspace so the I/O stage can
    // write what the encoder really produced.
    bool keep(const dart::camera::FrameView& view) noexcept {
        const auto image = encoder->encode(view);
        if (!image.valid()) return false;
        copy.assign(image.pixels.begin(), image.pixels.end());
        return true;
    }
};

void report(const char* stage, const char* pattern, dart::recorder::ImageFormat format, const Timing& timing,
            std::size_t bytes) noexcept {
    const double raw_mb = static_cast<double>(kWidth) * kHeight * 2.0 / (1024.0 * 1024.0);
    const double seconds = timing.mean() / 1000.0;
    std::printf(
        "RESULT stage=%s pattern=%s format=%s frames=%zu mean_ms=%.2f p50_ms=%.2f p95_ms=%.2f max_ms=%.2f "
        "out_bytes=%zu out_mib=%.2f raw_mibs=%.1f fps_ceiling=%.2f\n",
        stage, pattern, format_name(format), timing.samples.size(), timing.mean(), timing.percentile(0.5),
        timing.percentile(0.95), timing.max(), bytes, static_cast<double>(bytes) / (1024.0 * 1024.0), raw_mb,
        seconds > 0.0 ? 1.0 / seconds : 0.0);
}

int run_synthetic(int frames) {
    std::vector<std::uint16_t> smooth(static_cast<std::size_t>(kWidth) * kHeight);
    std::vector<std::uint16_t> noise(smooth.size());
    fill_frame(smooth, true);
    fill_frame(noise, false);

    const std::array<std::pair<const char*, const std::vector<std::uint16_t>*>, 2> patterns{{
        {"smooth", &smooth}, {"noise", &noise}}};
    const std::array<dart::recorder::ImageFormat, 2> formats{
        dart::recorder::ImageFormat::kPng, dart::recorder::ImageFormat::kPngColor};

    for (const auto& [pattern, frame] : patterns) {
        const auto view = view_of(*frame);
        for (const auto format : formats) {
            EncoderSlot slot{};
            if (!slot.prepare(format)) continue;
            // One untimed pass so first-touch page faults do not bias the median.
            (void)slot.run(view);
            Timing timing{};
            std::size_t bytes = 0;
            for (int i = 0; i < frames; ++i) {
                const auto result = slot.run(view);
                if (!result.ok) {
                    std::printf("LEVEL=ERROR stage=synthetic format=%s encode_failed\n", format_name(format));
                    return 1;
                }
                timing.add(result.ms);
                bytes = result.bytes;
            }
            report("synthetic", pattern, format, timing, bytes);
        }
    }
    return 0;
}

// Pulls a handful of real frames. The capture thread only parks the lease; the
// main thread encodes it and lets it go, exactly like the recorder's handoff.
class FramePark final : public dart::camera::FrameConsumer {
public:
    bool on_frame(dart::camera::FrameLease&& lease) noexcept override {
        if (taken_.has_value()) return false; /* drop; the pool returns this one */
        taken_ = std::move(lease);
        return true;
    }

    dart::camera::FrameLease take() noexcept {
        dart::camera::FrameLease lease = std::move(*taken_);
        taken_.reset();
        return lease;
    }

    bool pending() const noexcept { return taken_.has_value(); }

private:
    std::optional<dart::camera::FrameLease> taken_{};
};

int run_camera(int frames) {
    std::printf("INFO stage=camera acquire_frames=%d\n", frames);
    FramePark park;
    auto created = dart::camera::create_frame_owner(dart::camera::FrameOwnerConfig{}, park);
    if (!created) {
        std::printf("LEVEL=ERROR stage=camera create_failed code=%d native=%d\n",
                    created.error().code, created.error().native);
        return 1;
    }
    std::unique_ptr<dart::camera::FrameSource> source = std::move(*created);
    if (const auto started = source->start(); !started) {
        std::printf("LEVEL=ERROR stage=camera start_failed code=%d\n", started.error().code);
        return 1;
    }

    EncoderSlot gray{};
    EncoderSlot color{};
    if (!gray.prepare(dart::recorder::ImageFormat::kPng)) return 1;
    if (!color.prepare(dart::recorder::ImageFormat::kPngColor)) return 1;

    Timing gray_timing{}, color_timing{};
    std::size_t gray_bytes = 0, color_bytes = 0;
    int collected = 0;
    const auto deadline = Clock::now() + std::chrono::seconds{20};
    while (collected < frames && Clock::now() < deadline) {
        if (!park.pending()) {
            std::this_thread::sleep_for(std::chrono::milliseconds{2});
            continue;
        }
        auto lease = park.take();
        const auto view = lease.view();
        if (!view.valid()) continue;
        const auto first = gray.run(view);
        const auto second = color.run(view);
        if (first.ok && second.ok) {
            gray_timing.add(first.ms);
            color_timing.add(second.ms);
            gray_bytes = first.bytes;
            color_bytes = second.bytes;
            ++collected;
        }
        // Keep two sample images on /data for host-side inspection.
        if (collected == 1 || collected == 2) {
            if (color.keep(view)) {
                char path[128]{};
                std::snprintf(path, sizeof(path), "%s/camera_%d_color.png", kProbeDirectory, collected);
                if (::mkdir("/data/probe", 0777) != 0 && errno != EEXIST) { /* reported by io stage */ }
                (void)::mkdir(kProbeDirectory, 0777);
                const int fd = ::open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
                if (fd >= 0) {
                    (void)::write(fd, color.copy.data(), color.copy.size());
                    (void)::close(fd);
                    std::printf("INFO stage=camera sample=%s bytes=%zu\n", path, color.copy.size());
                }
            }
            if (gray.keep(view)) {
                char path[128]{};
                std::snprintf(path, sizeof(path), "%s/camera_%d_gray.png", kProbeDirectory, collected);
                const int fd = ::open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
                if (fd >= 0) {
                    (void)::write(fd, gray.copy.data(), gray.copy.size());
                    (void)::close(fd);
                    std::printf("INFO stage=camera sample=%s bytes=%zu\n", path, gray.copy.size());
                }
            }
        }
    }

    const auto stats = source->stats();
    std::printf("INFO stage=camera collected=%d frames=%llu timeouts=%llu exhausted=%llu dropped=%llu errors=%llu\n",
                collected, static_cast<unsigned long long>(stats.frames),
                static_cast<unsigned long long>(stats.timeouts),
                static_cast<unsigned long long>(stats.exhausted),
                static_cast<unsigned long long>(stats.dropped),
                static_cast<unsigned long long>(stats.errors));
    const auto stopped = source->stop();
    if (!stopped) {
        std::printf("LEVEL=ERROR stage=camera stop_failed code=%d\n", stopped.error().code);
        return 1;
    }
    if (gray_timing.samples.empty() || color_timing.samples.empty()) {
        std::printf("LEVEL=ERROR stage=camera no_frames\n");
        return 1;
    }
    report("camera", "real", dart::recorder::ImageFormat::kPng, gray_timing, gray_bytes);
    report("camera", "real", dart::recorder::ImageFormat::kPngColor, color_timing, color_bytes);
    return 0;
}

std::uint64_t free_bytes() noexcept {
    struct statvfs storage {};
    if (::statvfs("/data", &storage) != 0) return 0;
    const auto block = storage.f_frsize != 0 ? storage.f_frsize : storage.f_bsize;
    return static_cast<std::uint64_t>(storage.f_bavail) * block;
}

int run_io(int files) {
    std::vector<std::uint16_t> frame(static_cast<std::size_t>(kWidth) * kHeight);
    fill_frame(frame, false); /* noise: the pessimistic per-frame size */
    const auto view = view_of(frame);
    EncoderSlot slot{};
    if (!slot.prepare(dart::recorder::ImageFormat::kPngColor)) return 1;
    if (!slot.keep(view)) {
        std::printf("LEVEL=ERROR stage=io encode_failed\n");
        return 1;
    }
    if (::mkdir("/data/probe", 0777) != 0 && errno != EEXIST) {
        std::printf("LEVEL=ERROR stage=io mkdir_probe failed errno=%d\n", errno);
        return 1;
    }
    if (::mkdir(kProbeDirectory, 0777) != 0 && errno != EEXIST) {
        std::printf("LEVEL=ERROR stage=io mkdir_target failed errno=%d\n", errno);
        return 1;
    }

    const std::uint64_t before = free_bytes();
    Timing timing{};
    std::uint64_t written = 0;
    int failures = 0;
    for (int i = 0; i < files; ++i) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/write_%04d.png", kProbeDirectory, i);
        const auto begin = Clock::now();
        const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        bool ok = fd >= 0;
        if (ok) {
            std::size_t offset = 0;
            while (offset < slot.copy.size()) {
                const auto count = ::write(fd, slot.copy.data() + offset, slot.copy.size() - offset);
                if (count <= 0) {
                    ok = false;
                    break;
                }
                offset += static_cast<std::size_t>(count);
            }
            if (::close(fd) != 0) ok = false;
        }
        const auto end = Clock::now();
        if (!ok) {
            ++failures;
            (void)::unlink(path);
            continue;
        }
        timing.add(elapsed_ms(begin, end));
        written += slot.copy.size();
    }
    const std::uint64_t after = free_bytes();
    double total_seconds = 0.0;
    for (const double sample : timing.samples) total_seconds += sample / 1000.0;
    const double mibs = total_seconds > 0.0
        ? static_cast<double>(written) / (1024.0 * 1024.0) / total_seconds
        : 0.0;
    std::printf(
        "RESULT stage=io files_ok=%zu failures=%d frame_bytes=%zu written_bytes=%llu mean_ms=%.2f p50_ms=%.2f "
        "p95_ms=%.2f max_ms=%.2f throughput_mibs=%.2f free_before=%llu free_after=%llu\n",
        timing.samples.size(), failures, slot.copy.size(), static_cast<unsigned long long>(written),
        timing.mean(), timing.percentile(0.5), timing.percentile(0.95), timing.max(), mibs,
        static_cast<unsigned long long>(before), static_cast<unsigned long long>(after));

    // The probe owns these files; remove them so it never fills the volume.
    for (int i = 0; i < files; ++i) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/write_%04d.png", kProbeDirectory, i);
        (void)::unlink(path);
    }
    (void)::rmdir(kProbeDirectory);
    std::printf("RESULT stage=io cleanup=done\n");
    return timing.samples.empty() ? 1 : 0;
}

} // namespace

int main(int argc, char** argv) {
    const char* only = nullptr;
    int frames = 16;
    int files = 30;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--only" && i + 1 < argc) {
            only = argv[++i];
        } else if (arg == "--frames" && i + 1 < argc) {
            frames = std::atoi(argv[++i]);
        } else if (arg == "--files" && i + 1 < argc) {
            files = std::atoi(argv[++i]);
        } else if (arg == "-h" || arg == "--help") {
            std::printf(
                "usage: board_png_rate [--only synthetic|camera|io] [--frames N] [--files N]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    std::printf("INFO stage=start width=%u height=%u stride=%u only=%s\n", kWidth, kHeight, kStride,
                only == nullptr ? "all" : only);

    if (only == nullptr || std::strcmp(only, "synthetic") == 0) {
        if (run_synthetic(frames) != 0) return 1;
    }
    if (only == nullptr || std::strcmp(only, "camera") == 0) {
        if (run_camera(frames) != 0) return 1;
    }
    if (only == nullptr || std::strcmp(only, "io") == 0) {
        if (run_io(files) != 0) return 1;
    }
    std::printf("RESULT stage=done\n");
    return 0;
}
