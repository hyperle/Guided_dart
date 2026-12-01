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
#include "camera/k230/sensor_sc132gs.hpp"
#include "camera/k230/vicap.hpp"
#include "system/thread_stack.hpp"

#include "mpi_sys_api.h"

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
        sensor_.reset();
        vicap_.reset();
        /* VB 是本对象在 initialize() 里打开的，销毁顺序的最后一步关掉它。 */
        k230::Vicap::close_pools();
    }

    FrameOwner(const FrameOwner&) = delete;
    FrameOwner& operator=(const FrameOwner&) = delete;

    void trace(const char* stage) const noexcept {
        if (config_.trace != nullptr)
            config_.trace(config_.trace_context, stage);
    }

    std::expected<void, Status> initialize() {
        /* 顺序：VB → 2D 自有输出池 → VICAP 设备/通道 → 传感器 → 开流。
         * 板端结论：在 vicap_init 之后再建 VB 池会在内核里崩溃，所以先把自己
         * 的池申请好，再让 VICAP 建它自己的通道池。 */
        trace("vb_pools");
        if (const auto pools = k230::Vicap::open_pools(); !pools)
            return std::unexpected(pools.error());

        trace("vicap_create");
        auto vicap = k230::Vicap::create();
        if (!vicap)
            return std::unexpected(vicap.error());
        vicap_.reset(new (std::nothrow) k230::Vicap(std::move(*vicap)));
        if (vicap_ == nullptr)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});

        /* 先取传感器 fd（init 后就有），开流放到最后一步：任何前置失败都在
         * 未开流状态下回滚。 */
        trace("sensor_fd");
        const auto sensor_ready = vicap_->acquire_sensor_fd();
        if (!sensor_ready)
            return std::unexpected(sensor_ready.error());

        trace("sensor_create");
        auto sensor = k230::SensorSc132gs::create(vicap_->sensor_fd(), vicap_->sensor_type());
        if (!sensor)
            return std::unexpected(sensor.error());
        sensor_.reset(new (std::nothrow) k230::SensorSc132gs(std::move(*sensor)));
        if (sensor_ == nullptr)
            return std::unexpected(Status{DART_E_NO_MEMORY, 0});

        /* 初始曝光不做"开流前直接写寄存器"：板端实测那样会让
         * kd_mpi_vicap_start_stream 卡死在驱动里，而探针从不开流前写曝光。
         * 改成走请求槽，由采集线程在开流后的第一圈生效——语义与"固定曝光"
         * 一致（请求方始终知道看到的帧用哪个曝光），且不在流未启动时碰传感器。 */
        if (config_.initial_exposure_us != 0U)
            request_exposure(config_.initial_exposure_us, config_.initial_gain_milli);
        else if (config_.initial_gain_milli != 0U)
            request_exposure(1U, config_.initial_gain_milli);

        /* 开流前先查一次 sensor mode：驱动在启动流时会用到 mode 信息，
         * 板端实测（探针 vs 产品类的唯一差异）查询过一次再开流才不阻塞。 */
        (void)sensor_->range();

        /* 开流；2D 输出池必须在 VICAP 初始化并开流之后再申请。
         * 板端结论（三种顺序都试过）：VICAP init 之前建池会被 VICAP 内部的 VB
         * 配置作废（VB 刷屏/挂死），init 之后建池会让内核在 __vb_create_pool 空指针
         * 崩溃，只有 init → start_stream → 建池 这条顺序能稳定跑通（探针反复验证过）。 */
        trace("capture_stream_start");
        const auto started = vicap_->start();
        if (!started)
            return std::unexpected(started.error());
        trace("capture_stream_started");

        /* 开流后先取放一帧：探针里"init → start → 取一帧 → 建 2D 池"是唯一
         * 稳定跑通的顺序，这一步与探针逐条对齐（超时不阻止后续，只是预热）。 */
        trace("capture_warmup_dump");
        if (auto warmup = vicap_->dump(std::chrono::milliseconds{500}))
            (void)vicap_->release(*warmup);

        return {};
    }

    std::expected<void, Status> start() override {
        if (running_)
            return std::unexpected(Status{DART_E_STATE, 0});
        stopping_.store(false, std::memory_order_release);
        if (!platform::start_thread(&thread_, &FrameOwner::entry, this, platform::kWorkerStackBytes))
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
                          errors_.load(std::memory_order_relaxed),
                          attempts_.load(std::memory_order_relaxed)};
    }

    void request_exposure(std::uint32_t exposure_us, std::uint32_t gain_milli) noexcept override {
        if (exposure_us == 0U)
            return; /* 0 表示"不请求"，保留当前曝光 */
        exposure_request_.store((static_cast<std::uint64_t>(gain_milli) << 32U) | exposure_us,
                                std::memory_order_release);
    }

    std::uint32_t exposure_us() const noexcept override {
        return exposure_us_.load(std::memory_order_acquire);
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
    /* 交付的是 VICAP 原始 RGB888 帧（无 2D 转换）：租约持有期间由本对象负责
     * 延迟到归还时 release，避免驱动回收后检测器/录像还在读。 */
    struct Slot {
        k_video_frame_info vicap{};
        const std::byte* pixels = nullptr;
        std::uint32_t stride = 0;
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
        const auto exposure_us = static_cast<std::uint32_t>(request & 0xffffffffU);
        const auto gain = static_cast<std::uint32_t>(request >> 32U);
        /* 失败不回滚：曝光/增益是尽力而为的控制量，下一帧的请求会覆盖它。 */
        (void)sensor_->set(exposure_us, gain);
        /* 记一次实际生效值（微秒 + milli）：标定工况是否等于运行时工况，
         * 这是唯一能直接对上的一行。 */
        k230::camera_trace("[camera] exposure request_us=%u applied_us=%u gain_milli=%u\n",
                           exposure_us, sensor_->exposure_us(), sensor_->gain_milli());
        exposure_us_.store(sensor_->exposure_us(), std::memory_order_release);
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
        if (slot.vicap.v_frame.phys_addr[0] != 0 && vicap_ != nullptr) {
            const auto released = vicap_->release(k230::RawFrame{slot.vicap});
            if (!released)
                result = released.error().code;
        }
        slot = Slot{};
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

            ++attempts_;
            auto raw = vicap_->dump(std::chrono::milliseconds{config_.acquire_timeout_ms});
            if (!raw) {
                slots_[static_cast<std::uint32_t>(index)].held = false;
                if (errors_ < 3 && raw.error().code != DART_E_TIMEOUT)
                    k230::camera_trace("[camera] dump failed code=%d native=%d\n",
                                 static_cast<int>(raw.error().code),
                                 static_cast<int>(raw.error().native));
                if (raw.error().code == DART_E_TIMEOUT) {
                    ++timeouts_;
                    if (++consecutive_timeouts_ >= config_.max_consecutive_timeouts)
                        stopping_.store(true, std::memory_order_release);
                    /* 节流：驱动坏掉时 dump 会立刻返回超时，不睡就是忙等。 */
                    std::this_thread::sleep_for(std::chrono::milliseconds{1});
                    continue;
                }
                ++errors_;
                if (++consecutive_errors_ >= config_.max_consecutive_errors)
                    stopping_.store(true, std::memory_order_release);
                continue;
            }

            const std::byte* const pixels =
                vicap_->map_frame(raw->info.v_frame.phys_addr[0]);
            if (pixels == nullptr) {
                (void)vicap_->release(*raw);
                slots_[static_cast<std::uint32_t>(index)].held = false;
                ++errors_;
                if (errors_ < 3)
                    k230::camera_trace("[camera] map failed phys=0x%llx\n",
                                       static_cast<unsigned long long>(raw->info.v_frame.phys_addr[0]));
                if (++consecutive_errors_ >= config_.max_consecutive_errors)
                    stopping_.store(true, std::memory_order_release);
                continue;
            }

            consecutive_errors_ = 0;
            consecutive_timeouts_ = 0;
            Slot& slot = slots_[static_cast<std::uint32_t>(index)];
            slot.vicap = raw->info;
            slot.pixels = static_cast<const std::byte*>(pixels);
            slot.stride = k230::kRgb888PitchBytes;

            FrameView view;
            view.pixels = std::span<const std::byte>(
                slot.pixels, static_cast<std::size_t>(slot.stride) * k230::kSensorHeight);
            view.width = k230::kSensorWidth;
            view.height = k230::kSensorHeight;
            view.stride = slot.stride;
            view.format = PixelFormat::kRgb888;
            view.sequence = ++sequence_;
            view.source_pts = raw->info.v_frame.pts;
            view.source_pts_timebase_validated = false;
            view.received = now_us();
            /* 硬件描述：录像线程拿同一块内存直接送 2D（RGB888→YUV420），不做整帧拷贝。 */
            view.hardware.physical = raw->info.v_frame.phys_addr[0];
            view.hardware.pool_id = raw->info.pool_id;
            view.hardware.coded_width = k230::kPitchPixels;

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
    std::unique_ptr<k230::SensorSc132gs> sensor_;
    struct PoolMap {
        std::uint64_t physical = 0;
        void* address = nullptr;
    };
    std::array<PoolMap, kFrameSlots + 2> pool_maps_{};
    std::array<Slot, kFrameSlots> slots_{};
    std::array<Retired, kFrameSlots> retired_{};
    std::mutex retired_mutex_;
    std::uint32_t retired_head_ = 0;
    std::uint32_t retired_count_ = 0;
    std::atomic<bool> stopping_{false};
    bool running_ = false;
    pthread_t thread_{};
    std::uint32_t consecutive_errors_ = 0;
    std::uint32_t consecutive_timeouts_ = 0;
    std::uint64_t sequence_ = 0;
    /* 曝光请求槽：低 32 位微秒、高 32 位增益，0 表示没有新请求。 */
    std::atomic<std::uint64_t> exposure_request_{0};
    std::atomic<std::uint32_t> exposure_us_{0};
    std::atomic<std::uint32_t> gain_milli_{0};
    std::atomic<std::uint64_t> frames_{0};
    std::atomic<std::uint64_t> attempts_{0};
    std::atomic<std::uint64_t> timeouts_{0};
    std::atomic<std::uint64_t> exhausted_{0};
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<std::uint64_t> errors_{0};
};

std::expected<std::unique_ptr<FrameSource>, Status>
    create_frame_owner(const FrameOwnerConfig& config, FrameConsumer& consumer) {
    /* 上一次拆解被放弃（停流失败）时 VB 仍被占用：直接报忙，不再碰硬件。 */
    if (k230::Vicap::teardown_aborted())
        return std::unexpected(Status{DART_E_BUSY, 0});
    std::unique_ptr<FrameOwner> owner(new (std::nothrow) FrameOwner(config, consumer));
    if (owner == nullptr)
        return std::unexpected(Status{DART_E_NO_MEMORY, 0});
    auto initialized = owner->initialize();
    if (!initialized)
        return std::unexpected(initialized.error());
    return std::unique_ptr<FrameSource>{std::move(owner)};
}

} // namespace dart::camera
