/* storage_rate —— 板端存储写入路径探针
 *
 * 目的：把"逐帧 PNG 落盘慢"拆成可归因的分项——媒体吞吐、DFS/FAT 元数据、
 * statvfs 查询、每次 write 的同步代价、目录规模影响——而不是把它当成
 * "文件太大"一个笼统结论。只报数、不判分（tests/DESIGN.md §5.3）。
 *
 * 阶段（--only 可单独重跑）：
 *   statvfs   一次 statvfs 的耗时（录像每帧做空间校验时就是它在关键路径上）。
 *   breakdown 单个文件的 open / write / fsync / close 分项耗时。
 *   chunks    同一份数据 4 KiB / 64 KiB / 256 KiB / 一次写完 的吞吐对比：
 *             如果小块明显更慢，说明每次 write 都带同步提交。
 *   single    一个连续大文件的吞吐（隔离掉每文件元数据开销）。
 *   many      N 个小文件（与 single 同总量）→ 每文件元数据开销 = many − single。
 *   nested    按录像真实布局 img/b0000001/p0000001/XXXXXXXX.png 建文件，
 *             看目录规模/深度是否额外加价。
 *   unlink    删除成本（会话轮转要删旧目录）。
 *
 * 用法（板端 msh）：
 *   /sdcard/app/board_storage
 *   /sdcard/app/board_storage --only chunks
 *   /sdcard/app/board_storage --only many --files 32 --mib 2
 */

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string_view>
#include <vector>

#include <fcntl.h>
#include <sys/stat.h>
#include <sys/statvfs.h>
#include <unistd.h>

namespace {

using Clock = std::chrono::steady_clock;

constexpr const char* kRoot = "/data/probe/storage";
constexpr std::size_t kMebibyte = 1024U * 1024U;

double now_ms() noexcept {
    return std::chrono::duration<double, std::milli>(Clock::now().time_since_epoch()).count();
}

struct Stats {
    std::vector<double> samples;
    void add(double value) { samples.push_back(value); }
    double mean() const {
        double total = 0.0;
        for (const double value : samples) total += value;
        return samples.empty() ? 0.0 : total / static_cast<double>(samples.size());
    }
    double percentile(double fraction) const {
        if (samples.empty()) return 0.0;
        std::vector<double> sorted = samples;
        std::sort(sorted.begin(), sorted.end());
        const auto index = static_cast<std::size_t>(fraction * static_cast<double>(sorted.size() - 1U) + 0.5);
        return sorted[std::min(index, sorted.size() - 1U)];
    }
    double max() const { return samples.empty() ? 0.0 : *std::max_element(samples.begin(), samples.end()); }
};

std::vector<std::uint8_t>& payload() {
    static std::vector<std::uint8_t> data;
    if (data.empty()) {
        data.resize(8U * kMebibyte);
        std::uint32_t state = 0x9E3779B9U;
        for (auto& byte : data) {
            state ^= state << 13U;
            state ^= state >> 17U;
            state ^= state << 5U;
            byte = static_cast<std::uint8_t>(state & 0xFFU);
        }
    }
    return data;
}

bool ensure(const char* path) noexcept {
    if (::mkdir(path, 0777) == 0) return true;
    return errno == EEXIST;
}

bool make_dirs() noexcept {
    return ensure("/data/probe") && ensure(kRoot) && ensure("/data/probe/storage/flat")
        && ensure("/data/probe/storage/nested") && ensure("/data/probe/storage/nested/b0000001")
        && ensure("/data/probe/storage/nested/b0000001/p0000001");
}

bool write_chunked(int fd, std::size_t bytes, std::size_t chunk) noexcept {
    const auto& data = payload();
    std::size_t written = 0;
    while (written < bytes) {
        const auto piece = std::min(chunk, bytes - written);
        const auto count = ::write(fd, data.data() + (written % data.size()), piece);
        if (count <= 0) return false;
        written += static_cast<std::size_t>(count);
    }
    return true;
}

void report(const char* stage, const Stats& timing, const char* unit, std::uint64_t bytes) noexcept {
    double total_seconds = 0.0;
    for (const double sample : timing.samples) total_seconds += sample / 1000.0;
    const double mibs = total_seconds > 0.0 ? static_cast<double>(bytes) / kMebibyte / total_seconds : 0.0;
    std::printf(
        "RESULT stage=%s samples=%zu mean_%s=%.2f p50_%s=%.2f p95_%s=%.2f max_%s=%.2f bytes=%llu mibs=%.2f\n",
        stage, timing.samples.size(), unit, timing.mean(), unit, timing.percentile(0.5), unit,
        timing.percentile(0.95), unit, timing.max(), static_cast<unsigned long long>(bytes), mibs);
}

int run_statvfs(int samples) {
    Stats data{}, sdcard{};
    struct statvfs info {};
    for (int i = 0; i < samples; ++i) {
        double begin = now_ms();
        const int rc = ::statvfs("/data", &info);
        data.add(now_ms() - begin);
        if (rc != 0) {
            std::printf("LEVEL=ERROR stage=statvfs path=/data errno=%d\n", errno);
            return 1;
        }
        begin = now_ms();
        const int sd = ::statvfs("/sdcard", &info);
        sdcard.add(now_ms() - begin);
        if (sd != 0) {
            std::printf("LEVEL=ERROR stage=statvfs path=/sdcard errno=%d\n", errno);
            return 1;
        }
    }
    report("statvfs_data", data, "ms", 0);
    report("statvfs_sdcard", sdcard, "ms", 0);
    return 0;
}

int run_breakdown(int files, std::size_t bytes) {
    if (!make_dirs()) return 1;
    Stats open_ms{}, write_ms{}, sync_ms{}, close_ms{}, total{};
    for (int i = 0; i < files; ++i) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/flat/break_%03d.bin", kRoot, i);
        const double begin = now_ms();
        const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        const double opened = now_ms();
        if (fd < 0) {
            std::printf("LEVEL=ERROR stage=breakdown open errno=%d\n", errno);
            return 1;
        }
        const bool ok = write_chunked(fd, bytes, 256U * 1024U);
        const double wrote = now_ms();
        const int sync = ::fsync(fd);
        const double synced = now_ms();
        const int closed = ::close(fd);
        const double ended = now_ms();
        open_ms.add(opened - begin);
        write_ms.add(wrote - opened);
        sync_ms.add(synced - wrote);
        close_ms.add(ended - synced);
        total.add(ended - begin);
        (void)::unlink(path);
        if (!ok || sync != 0 || closed != 0) {
            std::printf("LEVEL=ERROR stage=breakdown io errno=%d\n", errno);
            return 1;
        }
    }
    report("breakdown_open", open_ms, "ms", 0);
    report("breakdown_write", write_ms, "ms", static_cast<std::uint64_t>(bytes) * files);
    report("breakdown_fsync", sync_ms, "ms", 0);
    report("breakdown_close", close_ms, "ms", 0);
    report("breakdown_total", total, "ms", static_cast<std::uint64_t>(bytes) * files);
    return 0;
}

int run_chunks(std::size_t bytes) {
    if (!make_dirs()) return 1;
    const std::size_t chunk_sizes[] = {4096U, 16U * 1024U, 64U * 1024U, 256U * 1024U, bytes};
    for (const auto chunk : chunk_sizes) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/flat/chunk_%zu.bin", kRoot, chunk);
        const double begin = now_ms();
        const int fd = ::open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (fd < 0) return 1;
        const bool ok = write_chunked(fd, bytes, chunk);
        const double wrote = now_ms();
        (void)::close(fd);
        const double ended = now_ms();
        (void)::unlink(path);
        if (!ok) return 1;
        Stats write_stats{}, full{};
        write_stats.add(wrote - begin);
        full.add(ended - begin);
        char name[48]{};
        std::snprintf(name, sizeof(name), "chunks_%zuK", chunk / 1024U);
        report(name, write_stats, "ms", bytes);
        std::printf("  => %s total_including_open_close=%.2f ms\n", name, full.mean());
    }
    return 0;
}

int run_single(std::size_t bytes) {
    if (!make_dirs()) return 1;
    char path[128]{};
    std::snprintf(path, sizeof(path), "%s/flat/single.bin", kRoot);
    Stats timing{};
    const double begin = now_ms();
    const int fd = ::open(path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd < 0) return 1;
    const bool ok = write_chunked(fd, bytes, 1024U * 1024U);
    const double wrote = now_ms();
    (void)::close(fd);
    timing.add(wrote - begin);
    (void)::unlink(path);
    if (!ok) return 1;
    report("single_file", timing, "ms", bytes);
    return 0;
}

int run_many(int files, std::size_t bytes) {
    if (!make_dirs()) return 1;
    Stats open_close{}, full{};
    std::uint64_t total_bytes = 0;
    for (int i = 0; i < files; ++i) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/flat/many_%03d.bin", kRoot, i);
        const double begin = now_ms();
        const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        const double opened = now_ms();
        if (fd < 0) return 1;
        const bool ok = write_chunked(fd, bytes, 1024U * 1024U);
        (void)::close(fd);
        const double ended = now_ms();
        open_close.add(opened - begin + (ended - opened) * 0.0);
        full.add(ended - begin);
        total_bytes += bytes;
        if (!ok) return 1;
    }
    report("many_metadata", open_close, "ms", 0);
    report("many_total", full, "ms", total_bytes);
    for (int i = 0; i < files; ++i) {
        char path[128]{};
        std::snprintf(path, sizeof(path), "%s/flat/many_%03d.bin", kRoot, i);
        (void)::unlink(path);
    }
    return 0;
}

int run_nested(int files, std::size_t bytes) {
    if (!make_dirs()) return 1;
    Stats full{};
    std::uint64_t total_bytes = 0;
    for (int i = 0; i < files; ++i) {
        char path[160]{};
        std::snprintf(path, sizeof(path), "%s/nested/b0000001/p0000001/%08d.png", kRoot, i);
        const double begin = now_ms();
        const int fd = ::open(path, O_WRONLY | O_CREAT | O_EXCL, 0666);
        if (fd < 0) {
            std::printf("LEVEL=ERROR stage=nested open errno=%d index=%d\n", errno, i);
            return 1;
        }
        const bool ok = write_chunked(fd, bytes, 1024U * 1024U);
        (void)::close(fd);
        full.add(now_ms() - begin);
        total_bytes += bytes;
        if (!ok) return 1;
    }
    report("nested_total", full, "ms", total_bytes);

    Stats unlink_timing{};
    for (int i = 0; i < files; ++i) {
        char path[160]{};
        std::snprintf(path, sizeof(path), "%s/nested/b0000001/p0000001/%08d.png", kRoot, i);
        const double begin = now_ms();
        (void)::unlink(path);
        unlink_timing.add(now_ms() - begin);
    }
    report("unlink", unlink_timing, "ms", 0);
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const char* only = nullptr;
    int files = 16;
    int mib = 2;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--only" && i + 1 < argc) {
            only = argv[++i];
        } else if (arg == "--files" && i + 1 < argc) {
            files = std::atoi(argv[++i]);
        } else if (arg == "--mib" && i + 1 < argc) {
            mib = std::atoi(argv[++i]);
        } else if (arg == "-h" || arg == "--help") {
            std::printf(
                "usage: board_storage [--only statvfs|breakdown|chunks|single|many|nested] "
                "[--files N] [--mib N]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    if (files <= 0 || mib <= 0 || mib > 8) {
        std::printf("LEVEL=ERROR op=args files=%d mib=%d\n", files, mib);
        return 2;
    }
    const auto bytes = static_cast<std::size_t>(mib) * kMebibyte;
    std::printf("INFO stage=start root=%s files=%d mib=%d only=%s\n", kRoot, files, mib,
                only == nullptr ? "all" : only);

    int result = 0;
    const auto want = [&](const char* name) { return only == nullptr || std::strcmp(only, name) == 0; };
    if (!ensure("/data/probe")) {
        std::printf("LEVEL=ERROR stage=start mkdir /data/probe errno=%d\n", errno);
        return 1;
    }
    if (want("statvfs")) result = std::max(result, run_statvfs(10));
    if (want("breakdown")) result = std::max(result, run_breakdown(std::min(files, 8), bytes));
    if (want("chunks")) result = std::max(result, run_chunks(bytes));
    if (want("single")) result = std::max(result, run_single(static_cast<std::size_t>(files) * bytes));
    if (want("many")) result = std::max(result, run_many(files, bytes));
    if (want("nested")) result = std::max(result, run_nested(files, bytes));
    std::printf("RESULT stage=done\n");
    return result;
}
