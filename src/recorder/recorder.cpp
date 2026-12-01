#include "src/component.hpp"

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <memory>
#include <new>
#include <utility>

#include "src/recorder/buffered_storage.hpp"
#include "src/recorder/encode.hpp"
#include "src/recorder/frame_channel.hpp"

namespace dart::component {

class Recorder final : public wire::Component, public camera::FrameOfferPort {
public:
    Recorder(const recorder::Config& config, recorder::RecorderStatus& status,
             platform::WriteControl* writes, wire::ErrorHandler& errors) noexcept
        : wire::Component("recorder", 240.0, errors), settings_(config), channel_(),
          status_(status), writes_(writes), record_(settings_), encoder_(settings_),
          storage_(settings_, channel_, status, writes) {}

    ~Recorder() override { stop(); }

    bool try_offer(camera::FrameLease&& lease) noexcept override {
        return channel_.offer(std::move(lease));
    }

private:
    bool on_initialize() noexcept override {
        const auto area = static_cast<std::size_t>(settings_.width) * settings_.height;
        if (!channel_.prepare(settings_, status_) || !encoder_.prepare()
            || !storage_.prepare(area, encoder_.max_output_bytes()))
            return fail("prepare", "recorder prepare failed", 0);
        /* 把真实占用报给装配层，用于核对编译期预算模型。 */
        status_.set_memory(encoder_.memory_bytes(), encoder_.max_output_bytes(), settings_.queue_slots);
        return true;
    }

    bool on_step() noexcept override {
        output_ = {};
        wanted_ = (writes_ == nullptr || writes_->recording_enabled());
        if (!wanted_) {
            channel_.close();
            attempted_ = false;
        } else if (!session_open_ && !attempted_ && channel_.quiescent()) {
            attempted_ = true;
            (void)open_session();
        }
        frame_ = channel_.take();
        if (!frame_.handle.valid())
            return true;

        if (!wanted_ || !session_open_ || status_.limit_reached()
            || status_.last_error() != recorder::Error::kNone) {
            frame_.event.decision = recorder::EventDecision::kStopped;
        } else if (record_.expired(frame_.queued_at)) {
            frame_.event.decision = recorder::EventDecision::kTimedOut;
            status_.count_timed_out();
        } else if (!storage_.available()) {
            frame_.event.decision = recorder::EventDecision::kBufferFull;
            status_.count_buffer_dropped();
        } else {
            const auto begin = std::chrono::steady_clock::now();
            status_.count_encode_attempt();
            /* 两段式：absorb 读像素（硬件 CSC 也在这里），读完整帧后立即归还相机
             * 租约；编码/取码流/落盘都在释放之后。相机通道只有几块缓冲，
             * 租约多占一块就让 VICAP 拿不到可写的块（板上实测：连做 CSC+编码
             * 约 20 ms/帧时相机交付掉到 41 fps）。 */
            const auto& view = frame_.handle.view();
            if (encoder_.absorb(view)) {
                if (!encoder_.borrows_source())
                    frame_.handle = camera::FrameLease{};
                output_ = encoder_.store();
            }
            const auto elapsed = static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - begin).count());
            status_.record_pack_time(elapsed);
            if (!output_.valid()) {
                errno = EIO;
                write_error();
                frame_.event.decision = recorder::EventDecision::kWriteError;
            } else {
                status_.count_encoded();
            }
        }
        // Encoded formats no longer read the camera pixels during storage I/O.
        if (!output_.borrowed_input)
            frame_.handle = camera::FrameLease{};

        bool buffered = false;
        if (output_.valid()) {
            buffered = storage_.submit(output_, frame_.event);
            if (!buffered) {
                if (errno == EAGAIN)
                    errno = EIO;
                write_error();
                frame_.event.decision = recorder::EventDecision::kWriteError;
            }
        }
        frame_.handle = camera::FrameLease{};
        if (!buffered && frame_.event.input_index != 0 && session_open_) {
            if (frame_.event.decision == recorder::EventDecision::kStopped)
                status_.count_stopped();
            channel_.record_event(frame_.event);
        }
        frame_ = {};
        output_ = {};
        if (session_open_
            && (!wanted_ || status_.limit_reached()
                || status_.last_error() != recorder::Error::kNone))
            close_session(wanted_ ? recorder::RecorderStatus::SessionEvent::Reason::kShutdown
                                  : recorder::RecorderStatus::SessionEvent::Reason::kPaused);
        channel_.complete();
        return true;
    }

    void on_shutdown() noexcept override {
        channel_.close();
        close_session();
    }

    bool open_session() noexcept {
        status_.reset_session();
        if (!encoder_.reset()) {
            errno = EIO;
            write_error();
            status_.publish_session(recorder::RecorderStatus::SessionEvent::Kind::kStartFailed,
                                    recorder::RecorderStatus::SessionEvent::Reason::kError);
            return false;
        }
        if (!storage_.open()) {
            status_.publish_session(recorder::RecorderStatus::SessionEvent::Kind::kStartFailed,
                                    recorder::RecorderStatus::SessionEvent::Reason::kError);
            return false;
        }
        session_open_ = true;
        status_.next_generation();
        status_.publish_session(recorder::RecorderStatus::SessionEvent::Kind::kStarted,
                                recorder::RecorderStatus::SessionEvent::Reason::kRequested);
        channel_.open();
        return true;
    }

    void close_session(
        recorder::RecorderStatus::SessionEvent::Reason reason =
            recorder::RecorderStatus::SessionEvent::Reason::kShutdown) noexcept {
        channel_.close();
        if (!session_open_)
            return;
        const auto begin = std::chrono::steady_clock::now();
        storage_.close();
        status_.set_drain_us(static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - begin).count()));
        session_open_ = false;
        if (status_.last_error() != recorder::Error::kNone)
            reason = recorder::RecorderStatus::SessionEvent::Reason::kError;
        else if (status_.limit_reached())
            reason = recorder::RecorderStatus::SessionEvent::Reason::kLimit;
        status_.publish_session(recorder::RecorderStatus::SessionEvent::Kind::kStopped, reason);
    }

    void write_error() noexcept {
        storage_.fail(errno);
    }

    /* 自己持有配置副本：Config 很小（路径是 static 字面量），这样组件不再依赖
     * 装配层的局部对象活多久。之前存 const& 时，装配层把配置放在 if 块里，
     * 块结束就悬垂，板上表现为初始化阶段读到垃圾。 */
    recorder::Config settings_;
    recorder::FrameChannel channel_;
    recorder::RecorderStatus& status_;
    platform::WriteControl* writes_;
    recorder::Record record_;
    recorder::Encoder encoder_;
    recorder::BufferedStorage storage_;
    recorder::FrameChannel::Frame frame_{};
    recorder::Encoder::Image output_{};
    bool session_open_ = false, attempted_ = false, wanted_ = false;
};

RecorderInstance create_recorder(
    const recorder::Config& config, recorder::RecorderStatus& status,
    platform::WriteControl* writes, wire::ErrorHandler& errors) noexcept {
    RecorderInstance instance{};
    if (recorder::Record::validate(config) != recorder::Error::kNone)
        return instance;
    auto* component = new (std::nothrow) Recorder(config, status, writes, errors);
    if (component == nullptr)
        return instance;
    instance.port = component;
    instance.component = std::unique_ptr<wire::Component>{component};
    return instance;
}

} // namespace dart::component
