#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <utility>

#include "camera/interface.hpp"

namespace dart::app {

/* 帧转交策略：detector 处理完把租约交回这里，按注册顺序转交给下游
 * （recorder 优先，其次 wifi），都不接收就归还池槽。
 *
 * 运行位置：detector 线程。这里不允许任何阻塞调用——下游的 try_offer 都是
 * 非阻塞尝试，拒绝就换下一个，全拒就让租约析构（池槽入队归还）。
 * 它只认"有没有人接"，不认识具体是录像还是推流。
 */
class FrameRouter final : public camera::FrameReleasePort {
public:
    static constexpr std::uint32_t kMaxDownstream = 2;

    struct Stats {
        std::uint64_t routed = 0;   /* 被下游接走的帧数 */
        std::uint64_t released = 0; /* 无人接收、直接归还的帧数 */
    };

    /* 注册顺序就是优先级。返回 false 表示槽位已满。 */
    bool attach(camera::FrameOfferPort& port) noexcept {
        if (count_ == ports_.size())
            return false;
        ports_[count_++] = &port;
        return true;
    }

    void release_frame(camera::FrameLease&& lease) noexcept override {
        for (std::uint32_t i = 0; i < count_; ++i) {
            /* try_offer 拒绝时不会移动租约，所以可以继续试下一个。 */
            if (ports_[i]->try_offer(std::move(lease))) {
                routed_.fetch_add(1, std::memory_order_relaxed);
                return;
            }
        }
        /* 谁都不接：租约在作用域结束时归还池槽。 */
        released_.fetch_add(1, std::memory_order_relaxed);
    }

    Stats stats() const noexcept {
        return Stats{routed_.load(std::memory_order_relaxed),
                     released_.load(std::memory_order_relaxed)};
    }

private:
    std::array<camera::FrameOfferPort*, kMaxDownstream> ports_{};
    std::uint32_t count_ = 0;
    std::atomic<std::uint64_t> routed_{0};
    std::atomic<std::uint64_t> released_{0};
};

} // namespace dart::app
