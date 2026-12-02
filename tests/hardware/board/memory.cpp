/* memory —— 板端内存探针
 *
 * 目的：把"用户进程页池到底有多少、录像的真实槽位分不分得出来"从估算变成实测。
 * 它只报告实测数字，不判分；退出码表示各阶段是否跑完。
 * alloc 阶段用显式槽位大小（默认就是 H264 编码器的真实 capacity）做一次真实分配，
 * 不再依赖任何"预算模型"。
 *
 * 阶段（--only 可单独重跑）：
 *   info     读 /dev/canmv_misc 的页池/内核堆与 /proc/media-mem 的 MMZ。
 *   alloc    按显式槽位真实分配一次（默认 H264 capacity × kRecordQueueSlots），
 *            触页后复核页池回落量，然后释放。
 *   ceiling  以 1 MiB 为单位逐块申请触页，直到失败，给出可用页池上界；
 *            申请前只看一次读数，最多占报告的剩余量的 3/4，避免把板子逼死。
 *
 * 用法（板端 msh，先停 dart_app）：
 *   /sdcard/app/board_memory
 *   /sdcard/app/board_memory --only alloc
 */

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <new>
#include <string_view>
#include <vector>

#include "camera/interface.hpp"
#include "src/app/config.hpp"
#include "system/memory_status.hpp"

namespace {

void print_memory(const char* stage, const dart::platform::MemoryInfo& info) noexcept {
    std::printf(
        "RESULT stage=%s page_total=%llu page_free=%llu page_used=%llu heap_total=%llu "
        "heap_free=%llu mmz_total=%llu mmz_used=%llu page_valid=%d heap_valid=%d mmz_valid=%d\n",
        stage, static_cast<unsigned long long>(info.page_total_bytes),
        static_cast<unsigned long long>(info.page_free_bytes),
        static_cast<unsigned long long>(info.page_used_bytes()),
        static_cast<unsigned long long>(info.heap_total_bytes),
        static_cast<unsigned long long>(info.heap_free_bytes),
        static_cast<unsigned long long>(info.mmz_total_bytes),
        static_cast<unsigned long long>(info.mmz_used_bytes), info.page_valid ? 1 : 0,
        info.heap_valid ? 1 : 0, info.mmz_valid ? 1 : 0);
}

int run_info() {
    dart::platform::MemoryInfo info{};
    if (!dart::platform::query_memory(info)) {
        std::printf("LEVEL=ERROR stage=info query_failed action=exit\n");
        return 1;
    }
    print_memory("info", info);
    return 0;
}

/* Touch every page so the reading reflects committed pages, not reservations. */
void touch(std::byte* data, std::size_t size) noexcept {
    for (std::size_t offset = 0; offset < size; offset += 4096U) data[offset] = std::byte{0x5A};
    if (size != 0) data[size - 1U] = std::byte{0x5A};
}

int run_alloc(std::size_t slot_bytes, std::uint32_t slots) {
    /* 默认值就是本机 H264 编码器的真实槽位（recorder/k230/h264.cpp:
     * capacity = width*height*2 + 64 KiB），不是从别处推导的"模型"。
     * 要试别的格式/几何就直接给 --slot-bytes/--slots。 */
    const std::size_t workspace_bytes = 0; /* 硬件编码器的工作区在媒体内存里 */
    std::printf("INFO stage=alloc slot_bytes=%zu slots=%u workspace=%zu total=%zu\n", slot_bytes,
                slots, workspace_bytes, workspace_bytes + slot_bytes * slots);

    dart::platform::MemoryInfo before{};
    (void)dart::platform::query_memory(before);
    print_memory("alloc_before", before);

    std::vector<std::byte*> blocks;
    blocks.reserve(slots);
    for (std::uint32_t i = 0; i < slots; ++i) {
        auto* block = new (std::nothrow) std::byte[slot_bytes];
        if (block == nullptr) break;
        blocks.push_back(block);
    }
    const bool complete = blocks.size() == slots;
    std::printf("INFO stage=alloc slots_allocated=%zu/%u\n", blocks.size(), slots);
    for (std::byte* block : blocks) touch(block, slot_bytes);

    dart::platform::MemoryInfo during{};
    (void)dart::platform::query_memory(during);
    print_memory("alloc_during", during);
    const auto committed = during.page_used_bytes() >= before.page_used_bytes()
        ? during.page_used_bytes() - before.page_used_bytes()
        : 0U;
    std::printf("RESULT stage=alloc requested=%zu committed=%llu complete=%d\n",
                slot_bytes * slots, static_cast<unsigned long long>(committed), complete ? 1 : 0);

    for (std::byte* block : blocks) delete[] block;

    dart::platform::MemoryInfo after{};
    (void)dart::platform::query_memory(after);
    print_memory("alloc_after", after);
    return complete ? 0 : 1;
}

int run_ceiling() {
    dart::platform::MemoryInfo info{};
    if (!dart::platform::query_memory(info) || !info.page_valid) {
        std::printf("LEVEL=ERROR stage=ceiling query_failed action=exit\n");
        return 1;
    }
    constexpr std::size_t kChunk = 1024U * 1024U;
    const std::size_t limit = static_cast<std::size_t>(info.page_free_bytes / 4U * 3U);
    std::printf("INFO stage=ceiling reported_free=%llu limit=%zu\n",
                static_cast<unsigned long long>(info.page_free_bytes), limit);

    std::vector<std::byte*> blocks;
    std::size_t total = 0;
    while (total + kChunk <= limit) {
        auto* block = new (std::nothrow) std::byte[kChunk];
        if (block == nullptr) break;
        touch(block, kChunk);
        blocks.push_back(block);
        total += kChunk;
    }
    dart::platform::MemoryInfo during{};
    (void)dart::platform::query_memory(during);
    std::printf("RESULT stage=ceiling allocated=%zu blocks=%zu page_free_now=%llu\n", total,
                blocks.size(), static_cast<unsigned long long>(during.page_free_bytes));
    for (std::byte* block : blocks) delete[] block;
    std::printf("RESULT stage=ceiling released=1\n");
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    const char* only = nullptr;
    /* H264 编码器的真实槽位：recorder/k230/h264.cpp 的 capacity_ = w*h*2 + 64 KiB，
     * 槽数取装配层配置的 kRecordQueueSlots。两个数都直接可指认，不再有"模型"。 */
    const auto& frame = dart::camera::kFrameInfo;
    std::size_t slot_bytes =
        static_cast<std::size_t>(frame.width) * frame.height * 2U + 65536U;
    std::uint32_t slots = dart::app::config::kRecordQueueSlots;
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        if (arg == "--only" && i + 1 < argc) {
            only = argv[++i];
        } else if (arg == "--slot-bytes" && i + 1 < argc) {
            slot_bytes = static_cast<std::size_t>(std::strtoull(argv[++i], nullptr, 0));
        } else if (arg == "--slots" && i + 1 < argc) {
            slots = static_cast<std::uint32_t>(std::strtoul(argv[++i], nullptr, 0));
        } else if (arg == "-h" || arg == "--help") {
            std::printf("usage: board_memory [--only info|alloc|ceiling] [--slot-bytes N] "
                        "[--slots N]\n");
            return 0;
        } else {
            std::printf("LEVEL=ERROR op=parse arg=%s\n", argv[i]);
            return 2;
        }
    }
    std::printf("INFO stage=start only=%s\n", only == nullptr ? "all" : only);
    int result = 0;
    if (only == nullptr || std::strcmp(only, "info") == 0) result = std::max(result, run_info());
    if (only == nullptr || std::strcmp(only, "alloc") == 0)
        result = std::max(result, run_alloc(slot_bytes, slots));
    if (only == nullptr || std::strcmp(only, "ceiling") == 0) result = std::max(result, run_ceiling());
    std::printf("RESULT stage=done\n");
    return result;
}
