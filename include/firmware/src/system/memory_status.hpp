#pragma once

#include <cstdint>

namespace dart::platform {

/* 板端内存的真实可用量。三个池子互相独立，录像/识别只吃第一个：
 *
 *   page —— 用户进程页池。lwp 的 brk/mmap 从这里按页分配，dart_app 的全部堆
 *           （PNG 工作区、队列槽、检测工作区、日志环）都在这里。内核通过
 *           /dev/canmv_misc 的读页命令报告总量与剩余。
 *   heap —— 内核堆。pthread 栈、DFS 对象、内核临时分配。同样经 canmv_misc 读取。
 *   mmz  —— 媒体内存（VB 池、VICAP 原始帧、2D 通道、硬件编码器缓冲），
 *           不是用户堆，但同样有限；由 /proc/media-mem 报告。
 *
 * 读取失败时对应字段保持 0 且 *_valid 为 false：调用方按"未知"处理，不得
 * 据此推断内存充足。
 */
struct MemoryInfo {
    std::uint64_t page_total_bytes = 0;
    std::uint64_t page_free_bytes = 0;
    std::uint64_t heap_total_bytes = 0;
    std::uint64_t heap_free_bytes = 0;
    std::uint64_t mmz_total_bytes = 0;
    std::uint64_t mmz_used_bytes = 0;
    bool page_valid = false;
    bool heap_valid = false;
    bool mmz_valid = false;

    std::uint64_t page_used_bytes() const noexcept {
        return page_total_bytes >= page_free_bytes ? page_total_bytes - page_free_bytes : 0;
    }
    std::uint64_t mmz_free_bytes() const noexcept {
        return mmz_total_bytes >= mmz_used_bytes ? mmz_total_bytes - mmz_used_bytes : 0;
    }
};

/* 读取当前快照。不抛异常、不分配堆内存，可在采集启动前的装配阶段调用。 */
bool query_memory(MemoryInfo& info) noexcept;

} // namespace dart::platform
