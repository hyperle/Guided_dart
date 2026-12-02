#include "system/memory_status.hpp"

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace dart::platform {
namespace {

/* 与 SDK rtsmart_hal/canmv_misc 完全相同的设备 ABI：命令号是 _IOWR('M', n, void*)，
 * 结构体是三个 size_t。这里不包含 SDK 头，避免把厂商头带进平台层，但编码必须
 * 逐位一致。 */
struct MiscMemoryInfo {
    std::size_t total_size;
    std::size_t free_size;
    std::size_t used_size;
};

constexpr unsigned long kCommandReadHeap = _IOWR('M', 0x00, void*);
constexpr unsigned long kCommandReadPage = _IOWR('M', 0x01, void*);
constexpr const char* kMiscDevice = "/dev/canmv_misc";

bool query_misc(unsigned long command, std::uint64_t& total, std::uint64_t& free_bytes) noexcept {
    const int fd = ::open(kMiscDevice, O_RDWR);
    if (fd < 0)
        return false;
    MiscMemoryInfo info{};
    const int result = ::ioctl(fd, command, &info);
    (void)::close(fd);
    if (result != 0)
        return false;
    total = static_cast<std::uint64_t>(info.total_size);
    free_bytes = static_cast<std::uint64_t>(info.free_size);
    return free_bytes <= total;
}

/* /proc/media-mem 的实际文本（板端 2026-11-30 实测）：
 *
 *   +---ZONE: PHYS(0x03A00000, 0x07EFFFFF), GFP=0, nBYTES=70656KB, NAME="anonymous"
 *   ---MMZ_USE_INFO:
 *    total size=70656KB(69MB),used=32640KB(31MB + 896KB),remain=38016KB(37MB + 128KB),...
 *
 * 注意不是 "total:<KB>"：旧的 sscanf 格式在本板上永远匹配失败，于是应用日志里的
 * mmz_total/mmz_used 一直是 0，内存压力只能靠猜。这里逐字段取值而不是按
 * 位置 sscanf，MB 后缀与括号里的分解值都不参与解析。 */
std::uint64_t read_kb_field(const char* text, const char* name) noexcept {
    const char* mark = text == nullptr ? nullptr : std::strstr(text, name);
    if (mark == nullptr)
        return 0;
    long long value = 0;
    if (std::sscanf(mark + std::strlen(name), "%lld", &value) != 1 || value < 0)
        return 0;
    return static_cast<std::uint64_t>(value) * 1024U;
}

bool query_mmz(std::uint64_t& total, std::uint64_t& used) noexcept {
    const int fd = ::open("/proc/media-mem", O_RDONLY);
    if (fd < 0)
        return false;
    char buffer[1024]{};
    const auto count = ::read(fd, buffer, sizeof(buffer) - 1U);
    (void)::close(fd);
    if (count <= 0)
        return false;
    buffer[count] = '\0';
    const std::uint64_t total_bytes = read_kb_field(buffer, "total size=");
    if (total_bytes == 0)
        return false;
    total = total_bytes;
    used = read_kb_field(buffer, ",used=");
    return true;
}

} // namespace

bool query_memory(MemoryInfo& info) noexcept {
    info = MemoryInfo{};
    if (query_misc(kCommandReadPage, info.page_total_bytes, info.page_free_bytes))
        info.page_valid = true;
    if (query_misc(kCommandReadHeap, info.heap_total_bytes, info.heap_free_bytes))
        info.heap_valid = true;
    if (query_mmz(info.mmz_total_bytes, info.mmz_used_bytes))
        info.mmz_valid = true;
    return info.page_valid || info.heap_valid || info.mmz_valid;
}

} // namespace dart::platform
