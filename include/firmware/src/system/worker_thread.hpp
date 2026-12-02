#pragma once

#include <cstddef>
#include <pthread.h>

#include "system/thread_stack.hpp"

namespace dart::platform {

/* 不抛异常的线程句柄。
 *
 * 为什么需要它：`src/` 不允许直接包含平台实现头（`pthread.h`），而
 * `std::thread` 在 `-fno-exceptions` 下构造失败会直接 abort，丢掉"创建失败
 * 转成自己的错误码"这条正常路径。这里只包 pthread 的 create/join，语言标准库
 * 之外的依赖为零。
 *
 * 生命周期：start 成功后才拥有线程；join 幂等，析构时自动 join。
 */
class WorkerThread final {
public:
    using Entry = void* (*)(void*);

    WorkerThread() noexcept = default;
    ~WorkerThread() { join(); }
    WorkerThread(const WorkerThread&) = delete;
    WorkerThread& operator=(const WorkerThread&) = delete;

    bool start(Entry entry, void* context) noexcept {
        if (started_)
            return false;
        if (entry == nullptr)
            return false;
        if (!start_thread(&thread_, entry, context, kIoStackBytes))
            return false;
        started_ = true;
        return true;
    }

    bool started() const noexcept { return started_; }

    void join() noexcept {
        if (!started_)
            return;
        (void)::pthread_join(thread_, nullptr);
        started_ = false;
    }

private:
    pthread_t thread_{};
    bool started_ = false;
};

} // namespace dart::platform
