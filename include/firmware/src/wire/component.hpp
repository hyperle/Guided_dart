#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <pthread.h>
#include <thread>

#include "system/thread_stack.hpp"

namespace dart::wire {

// First step failure of one component. Strings are static storage; the
// application entry logs the ERROR line and decides what remains running.
struct ErrorInfo {
    const char* module = "";
    const char* operation = "";
    const char* detail = "";
    int code = 0;
};

enum class Action {
    kContinue,
    kStopAll,
};

// Owned by the application entry. Components never decide process policy; the
// handler logs the error and returns whether the rest of the application keeps
// running after this component stops.
class ErrorHandler {
public:
    virtual ~ErrorHandler() = default;
    virtual Action report(const ErrorInfo& error) noexcept = 0;
};

// Minimal active component: one worker thread and one fixed period. rate_hz == 0
// runs the worker without sleeping; rate_hz < 0 makes the component passive
// (no worker, step() driven elsewhere). The component owns no other
// infrastructure.
//
// Lifecycle: initialize() binds ports and prepares resources; start() launches
// the worker; stop() joins it and runs on_shutdown() once. step() is public so
// tests and the worker can drive one tick without threads. Never call step()
// from two threads at once.
class Component {
public:
    Component(const char* name, double rate_hz, ErrorHandler& errors) noexcept
        : name_(name), period_(period_of(rate_hz)), valid_rate_(rate_valid(rate_hz)),
          passive_(rate_hz < 0.0), errors_(errors) {}

    // Derived destructors must call stop() before their own members are
    // destroyed; the base destructor only joins a still-running worker.
    virtual ~Component() { stop_worker(); }
    Component(const Component&) = delete;
    Component& operator=(const Component&) = delete;

    const char* name() const noexcept { return name_; }
    bool failed() const noexcept { return failed_.load(std::memory_order_acquire); }
    const ErrorInfo& last_error() const noexcept { return error_; }
    bool passive() const noexcept { return passive_; }

    bool initialize() noexcept {
        if (initialized_ || failed_)
            return false;
        if (!valid_rate_) {
            (void)fail("initialize", "invalid rate_hz", 0);
            return false;
        }
        if (!on_initialize()) {
            if (!recorded_)
                (void)fail("initialize", "on_initialize failed", 0);
            return false;
        }
        initialized_ = true;
        return true;
    }

    bool start() noexcept {
        if (!initialized_ || worker_started_ || failed_ || shutdown_done_)
            return false;
        if (passive_)
            return true;
        stopping_.store(false, std::memory_order_release);
        if (!platform::start_thread(&worker_, &Component::entry, this)) {
            (void)fail("start", "pthread_create failed", 0);
            return false;
        }
        worker_started_ = true;
        return true;
    }

    bool step() noexcept {
        if (!initialized_ || failed_ || shutdown_done_)
            return false;
        recorded_ = false;
        if (on_step())
            return true;
        if (!recorded_)
            (void)fail("step", "on_step failed", 0);
        return false;
    }

    void stop() noexcept {
        on_stop_request();
        stop_worker();
        if (!shutdown_done_ && initialized_) {
            shutdown_done_ = true;
            on_shutdown();
        }
    }

protected:
    // Bind ports and prepare resources; called once before start().
    virtual bool on_initialize() noexcept = 0;
    // One tick; may call fail() to describe a specific failure.
    virtual bool on_step() noexcept = 0;
    // Wakes step() waits; called before the worker is joined.
    virtual void on_stop_request() noexcept {}
    virtual void on_shutdown() noexcept {}

    // Records the failure and returns false, so it can be used as
    // `return fail("acquire", "read failed", code);`.
    [[nodiscard]] bool fail(const char* operation, const char* detail, int code = 0) noexcept {
        recorded_ = true;
        error_ = ErrorInfo{name_, operation, detail, code};
        failed_.store(true, std::memory_order_release);
        (void)errors_.report(error_);
        return false;
    }

private:
    static void* entry(void* context) noexcept {
        static_cast<Component*>(context)->loop();
        return nullptr;
    }

    void loop() noexcept {
        auto next = Clock::now();
        while (!stop_requested()) {
            if (!step() || failed_)
                return;
            if (period_.count() <= 0) {
                std::this_thread::yield();
                continue;
            }
            next += period_;
            std::unique_lock lock(wake_mutex_);
            wake_.wait_until(lock, next, [this] { return stop_requested(); });
        }
    }

    bool stop_requested() const noexcept {
        return stopping_.load(std::memory_order_acquire);
    }

    void stop_worker() noexcept {
        if (!worker_started_)
            return;
        stopping_.store(true, std::memory_order_release);
        {
            std::lock_guard lock(wake_mutex_);
            wake_.notify_all();
        }
        (void)::pthread_join(worker_, nullptr);
        worker_started_ = false;
    }

    static bool rate_valid(double rate_hz) noexcept {
        return rate_hz < 0.0 || (rate_hz >= 0.0 && rate_hz <= 100'000.0);
    }

    static std::chrono::nanoseconds period_of(double rate_hz) noexcept {
        if (rate_hz <= 0.0 || rate_hz > 100'000.0)
            return std::chrono::nanoseconds::zero();
        const double ns = 1'000'000'000.0 / rate_hz;
        return std::chrono::nanoseconds{static_cast<std::int64_t>(ns + 0.5)};
    }

    using Clock = std::chrono::steady_clock;

    const char* name_;
    std::chrono::nanoseconds period_;
    bool valid_rate_;
    bool passive_;
    ErrorHandler& errors_;
    ErrorInfo error_{};
    bool recorded_ = false;
    bool initialized_ = false;
    bool worker_started_ = false;
    bool shutdown_done_ = false;
    std::atomic<bool> failed_{false};
    std::atomic<bool> stopping_{false};
    std::mutex wake_mutex_;
    std::condition_variable wake_;
    pthread_t worker_{};
};

} // namespace dart::wire
