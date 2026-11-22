#include "src/component.hpp"

#include <new>

#include "streaming/session.hpp"

namespace dart::component {

class Uploader final : public wire::Component, public camera::FrameOfferPort {
public:
    Uploader(const char* config_path, const char* pause_path, std::uint32_t width,
             std::uint32_t height, streaming::TransportFactory transport,
             wire::ErrorHandler& errors) noexcept
        : wire::Component("streaming", -1.0, errors), config_path_(config_path),
          pause_path_(pause_path), width_(width), height_(height), transport_(transport) {}
    ~Uploader() override { stop(); }

    /* 现行行为是"接收即拷贝"，所以接走之后租约可以由调用方归还。
     * 改成持有租约（零拷贝）是后续单独一轮的事。 */
    bool try_offer(camera::FrameLease&& lease) noexcept override {
        return session_.try_submit(lease.view());
    }

private:
    bool on_initialize() noexcept override {
        if (!session_.start_controlled(config_path_, width_, height_, transport_, pause_path_))
            return fail("wifi", "stream start failed", 0);
        return true;
    }

    bool on_step() noexcept override { return true; } // passive; frames drive it

    void on_shutdown() noexcept override { session_.stop(); }

    const char* config_path_;
    const char* pause_path_;
    std::uint32_t width_;
    std::uint32_t height_;
    streaming::TransportFactory transport_;
    streaming::Session session_;
};

StreamingInstance create_streaming(
    const char* config_path, const char* pause_path, std::uint32_t width,
    std::uint32_t height, streaming::TransportFactory transport,
    wire::ErrorHandler& errors) noexcept {
    StreamingInstance instance{};
    auto* component = new (std::nothrow) Uploader(
        config_path, pause_path, width, height, transport, errors);
    if (component == nullptr)
        return instance;
    instance.port = component;
    instance.component = std::unique_ptr<wire::Component>{component};
    return instance;
}

} // namespace dart::component
