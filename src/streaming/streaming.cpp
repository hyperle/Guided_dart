#include "src/component.hpp"

#include <new>

#include "streaming/session.hpp"

namespace dart::component {

class Uploader final : public wire::Component, public wire::FrameSink {
public:
    Uploader(const char* config_path, const char* pause_path, std::uint32_t width,
             std::uint32_t height, streaming::TransportFactory transport,
             wire::FrameSource& frames, wire::ErrorHandler& errors) noexcept
        : wire::Component("streaming", -1.0, errors), config_path_(config_path),
          pause_path_(pause_path), width_(width), height_(height), transport_(transport),
          frames_(frames) {}
    ~Uploader() override { stop(); }

    void on_frame(const wire::FrameHandle& handle) noexcept override {
        (void)session_.try_submit(handle.view());
    }

private:
    bool on_initialize() noexcept override {
        if (!subscription_.activate(frames_, *this))
            return fail("subscribe", "frame subscription failed", 0);
        if (!session_.start_controlled(config_path_, width_, height_, transport_, pause_path_))
            return fail("wifi", "stream start failed", 0);
        return true;
    }

    bool on_step() noexcept override { return true; } // passive; frames drive it

    void on_shutdown() noexcept override {
        subscription_.reset();
        session_.stop();
    }

    const char* config_path_;
    const char* pause_path_;
    std::uint32_t width_;
    std::uint32_t height_;
    streaming::TransportFactory transport_;
    wire::FrameSource& frames_;
    streaming::Session session_;
    wire::Subscription subscription_{};
};

std::unique_ptr<wire::Component> create_streaming(
    const char* config_path, const char* pause_path, std::uint32_t width,
    std::uint32_t height, streaming::TransportFactory transport,
    wire::FrameSource& frames, wire::ErrorHandler& errors) noexcept {
    auto* component = new (std::nothrow) Uploader(
        config_path, pause_path, width, height, transport, frames, errors);
    if (component == nullptr)
        return {};
    return std::unique_ptr<wire::Component>{component};
}

} // namespace dart::component
