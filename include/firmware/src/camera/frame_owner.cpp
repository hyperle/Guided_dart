#include "camera/interface.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <mutex>
#include <new>
#include <pthread.h>
#include <span>
#include <thread>
#include <utility>

#include "camera/frame_lease.hpp"
#include "camera/k230/nonai_2d.hpp"
#include "camera/k230/sensor_sc132gs.hpp"
#include "camera/k230/vicap.hpp"

namespace dart::camera {

static std::chrono::microseconds now_us() noexcept {
    const auto now = std::chrono::steady_clock::now().time_since_epoch();
    return std::chrono::duration_cast<std::chrono::microseconds>(now);
}

/* 采集线程 + 交付池：进程内唯一的 VICAP / NONAI_2D 所有者，也是唯一调用它们的线程。
 *
 * 一帧的路径：dump(RGB888) → 硬件转换(RGB565) → 归还原始帧 → 交付租约。
 * CPU 不参与颜色转换，也不做整帧拷贝。
 *
 * 池槽只在采集线程上归还原通道；其他线程的归还只入队，由采集线程每圈开头排空。
 */
class FrameOwner final : public FrameSource, public FramePool {
public:
    FrameOwner(const FrameOwnerConfig& config, FrameConsumer& consumer) noexcept
        : config_(config)
        , consumer_(consumer) {}

    ~FrameOwner() override {
        (void)stop();
        converter_.reset();
        sensor_.reset();
        vicap_.reset();
    }

    FrameOwner(const FrameOwner&) = delete;
    FrameOwner& operator=(const FrameOwner&) = delete;

    std::expected<void, Status> initialize() {
        auto vicap = k230::Vicap::create();
        if (!vicap)
            return std::unexpected(vicap.error());
        vicap_.reset(new (std::nothrow) k230::Vicap(std::move(*vicap)));
        if (vicap_ == nullptr)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});

        auto started = vicap_->start();
        if (!started)
            return std::unexpected(started.error());

        auto converter = k230::NonAi2d::create();
        if (!converter)
            return std::unexpected(converter.error());
        converter_.reset(new (std::nothrow) k230::NonAi2d(std::move(*converter)));
        if (converter_ == nullptr)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});

        auto sensor = k230::SensorSc132gs::create(vicap_->sensor_fd(), vicap_->sensor_type());
        if (!sensor)
            return std::unexpected(sensor.error());
        sensor_.reset(new (std::nothrow) k230::SensorSc132gs(std::move(*sensor)));
        if (sensor_ == nullptr)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});

        /* 固定曝光在这里应用一次；之后由 request_exposure 驱动。 */
        if (config_.initial_exposure_lines != 0U) {
            const auto applied =
                sensor_->set(config_.initial_exposure_lines, config_.initial_gain_milli);
            if (applied) {
                exposure_lines_.store(sensor_->exposure_lines(), std::memory_order_release);
                gain_milli_.store(sensor_->gain_milli(), std::memory_order_release);
            } else {
                /* 曝光没配上不阻止取帧：调用方按 Status 决定是否降级运行。 */
                exposure_lines_.store(config_.initial_exposure_lines, std::memory_order_release);
            }
        } else if (config_.initial_gain_milli != 0U) {
            (void)sensor_->set(1U, config_.initial_gain_milli);
            gain_milli_.store(sensor_->gain_milli(), std::memory_order_release);
        }
        return {};
    }

    std::expected<void, Status> start() override {
        if (running_)
            return std::unexpected(Status{DART_E_STATE, 0});
        stopping_.store(false, std::memory_order_release);
        if (::pthread_create(&thread_, nullptr, &FrameOwner::entry, this) != 0)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});
        running_ = true;
        return {};
    }

    std::expected<void, Status> stop() override {
        if (running_) {
            stopping_.store(true, std::memory_order_release);
            (void)::pthread_join(thread_, nullptr);
            running_ = false;
        }
        if (outstanding() != 0U)
            return std::unexpected(Status{DART_E_BUSY, static_cast<std::int32_t>(outstanding())});
        drain_retired();
        if (vicap_ != nullptr) {
            const auto stopped = vicap_->stop();
            if (!stopped)
                return std::unexpected(stopped.error());
        }
        return {};
    }

    FrameStats stats() const noexcept override {
        return FrameStats{frames_.load(std::memory_order_relaxed),
                          timeouts_.load(std::memory_order_relaxed),
                          exhausted_.load(std::memory_order_relaxed),
                          dropped_.load(std::memory_order_relaxed),
                          errors_.load(std::memory_order_relaxed)};
    }

    void request_exposure(std::uint32_t lines, std::uint32_t gain_milli) noexcept override {
        if (lines == 0U)
            return; /* 0 表示"不请求"，保留当前曝光 */
        exposure_request_.store((static_cast<std::uint64_t>(gain_milli) << 32U) | lines,
                                std::memory_order_release);
    }

    std::uint32_t exposure_lines() const noexcept override {
        return exposure_lines_.load(std::memory_order_acquire);
    }

    std::uint32_t gain_milli() const noexcept override {
        return gain_milli_.load(std::memory_order_acquire);
    }

    /* FramePool：池槽只由采集线程归还原通道，所以这里一律入队。 */
    dart_status_t release(std::uint32_t index, std::uint32_t generation) noexcept override {
        retire(index, generation);
        return DART_OK;
    }

    void retire(std::uint32_t index, std::uint32_t generation) noexcept override {
        std::lock_guard lock(retired_mutex_);
        if (retired_count_ == retired_.size())
            return; /* 池槽最多 kFrameSlots 个在外，正常情况下不会溢出 */
        const std::uint32_t tail = (retired_head_ + retired_count_) % kFrameSlots;
        retired_[tail] = Retired{index, generation};
        ++retired_count_;
    }

private:
    struct Slot {
        k230::ConvertedFrame frame{};
        std::uint32_t generation = 0;
        bool held = false;
    };
    struct Retired {
        std::uint32_t index = 0;
        std::uint32_t generation = 0;
    };

    static void* entry(void* context) noexcept {
        static_cast<FrameOwner*>(context)->loop();
        return nullptr;
    }

    std::uint32_t outstanding() const noexcept {
        std::uint32_t held = 0;
        for (const Slot& slot : slots_) {
            if (slot.held)
                ++held;
        }
        return held;
    }

    void apply_requested_exposure() noexcept {
        const std::uint64_t request = exposure_request_.exchange(0, std::memory_order_acquire);
        if (request == 0U || sensor_ == nullptr)
            return;
        const auto lines = static_cast<std::uint32_t>(request & 0xffffffffU);
        const auto gain = static_cast<std::uint32_t>(request >> 32U);
        /* 失败不回滚：曝光/增益是尽力而为的控制量，下一帧的请求会覆盖它。 */
        (void)sensor_->set(lines, gain);
        exposure_lines_.store(sensor_->exposure_lines(), std::memory_order_release);
        gain_milli_.store(sensor_->gain_milli(), std::memory_order_release);
    }

    void drain_retired() noexcept {
        for (;;) {
            Retired entry{};
            {
                std::lock_guard lock(retired_mutex_);
                if (retired_count_ == 0U)
                    return;
                entry = retired_[retired_head_];
                retired_head_ = (retired_head_ + 1U) % kFrameSlots;
                --retired_count_;
            }
            (void)free_slot(entry.index, entry.generation);
        }
    }

    std::int32_t reserve_slot() noexcept {
        for (std::uint32_t i = 0; i < kFrameSlots; ++i) {
            if (slots_[i].held)
                continue;
            slots_[i].held = true;
            ++slots_[i].generation;
            return static_cast<std::int32_t>(i);
        }
        return -1;
    }

    dart_status_t free_slot(std::uint32_t index, std::uint32_t generation) noexcept {
        if (index >= kFrameSlots)
            return DART_E_ARGUMENT;
        Slot& slot = slots_[index];
        if (!slot.held || slot.generation != generation)
            return DART_E_BUSY; /* 过期租约：槽已被复用 */
        dart_status_t result = DART_OK;
        if (converter_ != nullptr) {
            const auto released = converter_->release(slot.frame);
            if (!released)
                result = released.error().code;
        }
        slot.frame = k230::ConvertedFrame{};
        slot.held = false;
        return result;
    }

    void loop() noexcept {
        while (!stopping_.load(std::memory_order_acquire)) {
            drain_retired();
            apply_requested_exposure();

            const std::int32_t index = reserve_slot();
            if (index < 0) {
                /* 池满：完全不碰硬件，帧留在驱动里被回收。 */
                ++exhausted_;
                std::this_thread::sleep_for(std::chrono::milliseconds{1});
                continue;
            }

            auto raw = vicap_->dump(std::chrono::milliseconds{config_.acquire_timeout_ms});
            if (!raw) {
                slots_[static_cast<std::uint32_t>(index)].held = false;
                if (raw.error().code == DART_E_TIMEOUT) {
                    ++timeouts_;
                    continue;
                }
                ++errors_;
                if (++consecutive_errors_ >= config_.max_consecutive_errors)
                    stopping_.store(true, std::memory_order_release);
                continue;
            }

            auto converted = converter_->convert(
                *raw, std::chrono::milliseconds{config_.convert_timeout_ms});
            (void)vicap_->release(*raw);
            if (!converted) {
                slots_[static_cast<std::uint32_t>(index)].held = false;
                ++errors_;
                if (converted.error().code == DART_E_TIMEOUT)
                    (void)converter_->reset(); /* 输入已被消费，通道需重建 */
                if (++consecutive_errors_ >= config_.max_consecutive_errors)
                    stopping_.store(true, std::memory_order_release);
                continue;
            }

            consecutive_errors_ = 0;
            Slot& slot = slots_[static_cast<std::uint32_t>(index)];
            slot.frame = *converted;

            FrameView view;
            view.pixels = std::span<const std::byte>(
                converted->pixels,
                static_cast<std::size_t>(converted->stride) * k230::kSensorHeight);
            view.width = k230::kSensorWidth;
            view.height = k230::kSensorHeight;
            view.stride = converted->stride;
            view.format = PixelFormat::kRgb565;
            view.sequence = ++sequence_;
            view.source_pts = converted->info.v_frame.pts;
            view.source_pts_timebase_validated = false;
            view.received = now_us();

            FrameLease lease(*this, static_cast<std::uint32_t>(index), slot.generation, view);
            if (consumer_.on_frame(std::move(lease)))
                ++frames_;
            else
                ++dropped_; /* 租约在 on_frame 返回时析构并入队，下一圈回收 */
        }
        drain_retired();
    }

    FrameOwnerConfig config_;
    FrameConsumer& consumer_;
    std::unique_ptr<k230::Vicap> vicap_;
    std::unique_ptr<k230::NonAi2d> converter_;
    std::unique_ptr<k230::SensorSc132gs> sensor_;
    std::array<Slot, kFrameSlots> slots_{};
    std::array<Retired, kFrameSlots> retired_{};
    std::mutex retired_mutex_;
    std::uint32_t retired_head_ = 0;
    std::uint32_t retired_count_ = 0;
    std::atomic<bool> stopping_{false};
    bool running_ = false;
    pthread_t thread_{};
    std::uint32_t consecutive_errors_ = 0;
    std::uint64_t sequence_ = 0;
    /* 曝光请求槽：低 32 位行数、高 32 位增益，0 表示没有新请求。 */
    std::atomic<std::uint64_t> exposure_request_{0};
    std::atomic<std::uint32_t> exposure_lines_{0};
    std::atomic<std::uint32_t> gain_milli_{0};
    std::atomic<std::uint64_t> frames_{0};
    std::atomic<std::uint64_t> timeouts_{0};
    std::atomic<std::uint64_t> exhausted_{0};
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::uint64_t> errors_{0};
};

std::expected<std::unique_ptr<FrameSource>, Status>
    create_frame_owner(const FrameOwnerConfig& config, FrameConsumer& consumer) {
    std::unique_ptr<FrameOwner> owner(new (std::nothrow) FrameOwner(config, consumer));
    if (owner == nullptr)
        return std::unexpected(Status{DART_E_NO_MEMORY, 0});
    auto initialized = owner->initialize();
    if (!initialized)
        return std::unexpected(initialized.error());
    return std::unique_ptr<FrameSource>{std::move(owner)};
}

} // namespace dart::camera
