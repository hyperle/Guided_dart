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

class Recorder final : public wire::Component, public wire::FrameSink {
public:
    Recorder(const recorder::Config& config, wire::FrameSource& frames,
             recorder::RecorderStatus& status, platform::WriteControl* writes,
             wire::ErrorHandler& errors) noexcept
        : wire::Component("recorder", 240.0, errors), settings_(config), frames_(frames),
          channel_(), status_(status), writes_(writes), record_(config), encoder_(config),
          storage_(config, channel_, status, writes) {}

    ~Recorder() override { stop(); }

    void on_frame(const wire::FrameHandle& handle) noexcept override {
        channel_.offer(handle);
    }

private:
    bool on_initialize() noexcept override {
        const auto area = static_cast<std::size_t>(settings_.width) * settings_.height;
        if (!channel_.prepare(settings_, status_) || !encoder_.prepare()
            || !storage_.prepare(area, encoder_.max_output_bytes()))
            return fail("prepare", "recorder prepare failed", 0);
        if (!subscription_.activate(frames_, *this))
            return fail("subscribe", "frame subscription failed", 0);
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
            output_ = encoder_.encode(frame_.handle.view());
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
            frame_.handle.reset();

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
        frame_.handle.reset();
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
        subscription_.reset();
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

    const recorder::Config& settings_;
    wire::FrameSource& frames_;
    recorder::FrameChannel channel_;
    recorder::RecorderStatus& status_;
    platform::WriteControl* writes_;
    recorder::Record record_;
    recorder::Encoder encoder_;
    recorder::BufferedStorage storage_;
    wire::Subscription subscription_{};
    recorder::FrameChannel::Frame frame_{};
    recorder::Encoder::Image output_{};
    bool session_open_ = false, attempted_ = false, wanted_ = false;
};

std::unique_ptr<wire::Component> create_recorder(
    const recorder::Config& config, wire::FrameSource& frames,
    recorder::RecorderStatus& status, platform::WriteControl* writes,
    wire::ErrorHandler& errors) noexcept {
    if (recorder::Record::validate(config) != recorder::Error::kNone)
        return {};
    auto* component = new (std::nothrow) Recorder(config, frames, status, writes, errors);
    if (component == nullptr)
        return {};
    return std::unique_ptr<wire::Component>{component};
}

} // namespace dart::component
