#pragma once

#include <cstddef>
#include <pthread.h>

namespace dart::platform {

/* RT-Smart 的 pthread 默认栈是 2048 B（内核 pthread_attr.c 的 DEFAULT_STACK_SIZE），
 * 而且栈从 8 MiB 内核堆里 rt_malloc 出来。本仓库的写盘线程会在栈上放两三个
 * 512 B 的路径缓冲，日志行缓冲也是栈上的 640 B 槽位，snprintf 的浮点格式化还要
 * 额外吃栈——2 KiB 是"平时能跑、踩到就静默踩坏相邻内存"的量级，而且溢出不会有
 * 任何报错。所以所有后台线程都在这里统一声明栈大小，创建时显式设置。
 *
 * 数量级参考：约 10 个线程 × 16 KiB ≈ 160 KiB，占 8 MiB 内核堆的 2%，代价可忽略。
 */
inline constexpr std::size_t kWorkerStackBytes = 16U * 1024U;

/* 需要同时持有多个路径缓冲/整行缓冲的 I/O 线程（录像写盘、日志、CSV）。 */
inline constexpr std::size_t kIoStackBytes = 32U * 1024U;

/* 以显式栈大小创建线程。返回 false 表示 attr 或 create 失败（线程未创建）。 */
inline bool start_thread(
    pthread_t* thread, void* (*entry)(void*), void* context,
    std::size_t stack_bytes = kWorkerStackBytes) noexcept {
    if (thread == nullptr || entry == nullptr)
        return false;
    pthread_attr_t attributes;
    if (::pthread_attr_init(&attributes) != 0)
        return false;
    const bool sized = ::pthread_attr_setstacksize(&attributes, stack_bytes) == 0;
    const int status = sized ? ::pthread_create(thread, &attributes, entry, context) : -1;
    (void)::pthread_attr_destroy(&attributes);
    return status == 0;
}

} // namespace dart::platform
