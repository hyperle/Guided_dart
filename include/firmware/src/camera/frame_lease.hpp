#pragma once

#include <cstdint>
#include <utility>

#include "camera/frame_view.hpp"
#include "status.h"

namespace dart::camera {

/* 池的归还端口。租约只认识这两个方法，不认识池的实现者是谁——
 * 所以 leasing 这个值类型可以留在头文件里，不必链接组件。
 *
 * release 与 retire 的区别：
 *   release  立刻归还（仅当调用者就在池的所属线程上时可用）；
 *   retire   只入队，由池的所属线程稍后归还（跨线程用这个）。
 */
class FramePool {
public:
    virtual ~FramePool() = default;
    virtual dart_status_t release(std::uint32_t index, std::uint32_t generation) noexcept = 0;
    virtual void retire(std::uint32_t index, std::uint32_t generation) noexcept = 0;
};

/* 已交付帧的所有权。析构即归还；只能移动，不能复制。
 *
 * 为什么不是引用计数：交付链严格顺序（识别 → 转交 → 录像/推流），
 * 同一时刻只有一个持有者，"移动所有权"就够。
 */
class FrameLease {
public:
    FrameLease() noexcept = default;

    /* 由池的所有者构造：index 是池槽号，generation 挡住槽被复用后的过期归还。 */
    FrameLease(
        FramePool& pool, std::uint32_t index, std::uint32_t generation,
        const FrameView& view) noexcept
        : pool_(&pool)
        , index_(index)
        , generation_(generation)
        , view_(view) {}

    FrameLease(FrameLease&& other) noexcept
        : pool_(std::exchange(other.pool_, nullptr))
        , index_(other.index_)
        , generation_(other.generation_)
        , view_(other.view_) {
        other.view_ = FrameView{};
    }

    FrameLease& operator=(FrameLease&& other) noexcept {
        if (this == &other)
            return *this;
        drop();
        pool_ = std::exchange(other.pool_, nullptr);
        index_ = other.index_;
        generation_ = other.generation_;
        view_ = other.view_;
        other.view_ = FrameView{};
        return *this;
    }

    FrameLease(const FrameLease&) = delete;
    FrameLease& operator=(const FrameLease&) = delete;
    ~FrameLease() { drop(); }

    bool valid() const noexcept { return pool_ != nullptr; }

    /* 无效租约返回一个静态空视图，调用方不必先判空。 */
    const FrameView& view() const noexcept {
        static const FrameView empty{};
        return pool_ != nullptr ? view_ : empty;
    }

    /* 立刻归还；只在池的所属线程上调用。 */
    dart_status_t release() noexcept {
        if (pool_ == nullptr)
            return DART_OK;
        const dart_status_t result = pool_->release(index_, generation_);
        if (result == DART_OK) {
            pool_ = nullptr;
            view_ = FrameView{};
        }
        return result;
    }

    /* 入队归还；任意线程可用。 */
    void retire() noexcept {
        if (pool_ == nullptr)
            return;
        pool_->retire(index_, generation_);
        pool_ = nullptr;
        view_ = FrameView{};
    }

private:
    void drop() noexcept {
        if (pool_ != nullptr)
            retire(); /* 析构无法报告失败，也不能跨线程释放，统一入队 */
    }

    FramePool* pool_ = nullptr;
    std::uint32_t index_ = 0;
    std::uint32_t generation_ = 0;
    FrameView view_{};
};

} // namespace dart::camera
