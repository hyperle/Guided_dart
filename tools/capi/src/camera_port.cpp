#include "dart_capi.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>

#include "camera/interface.hpp"
#include "status.h"

namespace dart::capi {

/* push → pull 的转换点。
 *
 * 业务相机在采集线程上调用 on_frame（只能入队、不能阻塞），本封装保留最新一帧；
 * 覆盖旧帧时旧租约析构，按业务的代际规则归还池槽。解释器侧通过 acquire 拉取。
 */
class Mailbox final : public dart::camera::FrameConsumer {
public:
    bool on_frame(dart::camera::FrameLease&& lease) noexcept override {
        std::lock_guard lock(mutex_);
        latest_ = std::move(lease);
        ready_ = latest_.valid();
        wake_.notify_one();
        return true;
    }

    bool take(dart::camera::FrameLease& out, std::chrono::milliseconds timeout) noexcept {
        std::unique_lock lock(mutex_);
        if (!ready_)
            (void)wake_.wait_for(lock, timeout, [this] { return ready_; });
        if (!ready_)
            return false;
        out = std::move(latest_);
        ready_ = false;
        return out.valid();
    }

    void discard() noexcept {
        std::lock_guard lock(mutex_);
        latest_ = dart::camera::FrameLease{};
        ready_ = false;
    }

private:
    std::mutex mutex_;
    std::condition_variable wake_;
    dart::camera::FrameLease latest_{};
    bool ready_ = false;
};

/* 进程内单例：相机是进程级唯一资源，解释器侧也只有一个实例。 */
struct State {
    std::unique_ptr<dart::camera::FrameSource> source{};
    Mailbox mailbox{};
    dart::camera::FrameLease borrowed{};
    int last_native = 0;
    bool started = false;
};

State& state() noexcept {
    static State instance;
    return instance;
}

/* 业务 Status 的 { code, native } 直接映射到 C ABI 的返回值 + 原生码查询。 */
int from_status(dart::camera::Status status) noexcept {
    state().last_native = status.native;
    return static_cast<int>(status.code);
}

} // namespace dart::capi

extern "C" {

int dart_capi_version(void) { return DART_CAPI_VERSION; }

int dart_capi_open(uint32_t exposure_us, uint32_t gain_milli, uint32_t acquire_timeout_ms) {
    using namespace dart::capi;
    State& s = state();
    if (s.source != nullptr)
        return DART_E_BUSY;

    dart::camera::FrameOwnerConfig config{};
    config.initial_exposure_us = exposure_us;
    config.initial_gain_milli = gain_milli;
    if (acquire_timeout_ms != 0U)
        config.acquire_timeout_ms = acquire_timeout_ms;

    auto created = dart::camera::create_frame_owner(config, s.mailbox);
    if (!created)
        return from_status(created.error());
    s.source = std::move(*created);
    s.borrowed = dart::camera::FrameLease{};
    s.started = false;
    return DART_OK;
}

int dart_capi_start(void) {
    using namespace dart::capi;
    State& s = state();
    if (s.source == nullptr)
        return DART_E_STATE;
    if (s.started)
        return DART_OK;
    const auto started = s.source->start();
    if (!started)
        return from_status(started.error());
    s.started = true;
    return DART_OK;
}

int dart_capi_stop(void) {
    using namespace dart::capi;
    State& s = state();
    if (s.source == nullptr)
        return DART_E_STATE;
    /* 业务要求停流前消费者先交还帧，否则返回 DART_E_BUSY。 */
    s.borrowed = dart::camera::FrameLease{};
    s.mailbox.discard();
    const auto stopped = s.source->stop();
    s.started = false;
    return stopped ? DART_OK : from_status(stopped.error());
}

void dart_capi_close(void) {
    using namespace dart::capi;
    State& s = state();
    s.borrowed = dart::camera::FrameLease{};
    s.mailbox.discard();
    if (s.source != nullptr) {
        (void)s.source->stop();
        s.source.reset(); /* 析构里再 stop 一次并拆掉硬件 */
    }
    s.started = false;
}

int dart_capi_acquire(dart_capi_frame* out, uint32_t timeout_ms) {
    using namespace dart::capi;
    if (out == nullptr)
        return DART_E_ARGUMENT;
    State& s = state();
    if (s.source == nullptr)
        return DART_E_STATE;
    if (s.borrowed.valid())
        return DART_E_BUSY; /* 上一帧还没归还 */

    dart::camera::FrameLease lease;
    if (!s.mailbox.take(lease, std::chrono::milliseconds{timeout_ms}))
        return DART_E_TIMEOUT;

    const dart::camera::FrameView& view = lease.view();
    if (!view.valid()) {
        lease.retire();
        return DART_E_HARDWARE;
    }
    s.borrowed = std::move(lease);

    out->pixels = view.pixels.data();
    out->width = view.width;
    out->height = view.height;
    out->stride = view.stride;
    out->sequence = view.sequence;
    out->received_us = static_cast<std::uint64_t>(view.received.count());
    return DART_OK;
}

int dart_capi_release(void) {
    dart::capi::state().borrowed = dart::camera::FrameLease{};
    return DART_OK;
}

int dart_capi_set_exposure(uint32_t exposure_us, uint32_t gain_milli) {
    dart::capi::State& s = dart::capi::state();
    if (s.source == nullptr)
        return DART_E_STATE;
    if (exposure_us == 0U)
        return DART_E_ARGUMENT; /* 业务层用 0 表示"不请求"，这里视为调用错误 */
    s.source->request_exposure(exposure_us, gain_milli);
    return DART_OK;
}

uint32_t dart_capi_exposure_us(void) {
    const dart::capi::State& s = dart::capi::state();
    return s.source != nullptr ? s.source->exposure_us() : 0U;
}

uint32_t dart_capi_gain_milli(void) {
    const dart::capi::State& s = dart::capi::state();
    return s.source != nullptr ? s.source->gain_milli() : 0U;
}

void dart_capi_stats_get(dart_capi_stats* out) {
    if (out == nullptr)
        return;
    const dart::capi::State& s = dart::capi::state();
    if (s.source == nullptr) {
        *out = dart_capi_stats{0, 0, 0, 0, 0};
        return;
    }
    const dart::camera::FrameStats stats = s.source->stats();
    out->frames = stats.frames;
    out->timeouts = stats.timeouts;
    out->exhausted = stats.exhausted;
    out->dropped = stats.dropped;
    out->errors = stats.errors;
}

int dart_capi_last_native(void) { return dart::capi::state().last_native; }

const char* dart_capi_error_text(int status) {
    switch (static_cast<dart_status_t>(status)) {
    case DART_OK: return "ok";
    case DART_E_ARGUMENT: return "argument";
    case DART_E_STATE: return "state";
    case DART_E_TIMEOUT: return "timeout";
    case DART_E_UNSUPPORTED: return "unsupported";
    case DART_E_BUSY: return "busy";
    case DART_E_HARDWARE: return "hardware";
    case DART_E_NO_MEMORY: return "no_memory";
    }
    return "unknown";
}

} // extern "C"
