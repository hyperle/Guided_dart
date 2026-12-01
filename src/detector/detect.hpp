#pragma once

#include <chrono>
#include <cstdint>
#include <cstring>
#include <expected>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string_view>

#include "camera/interface.hpp"
#include "src/detector/color.hpp"
#include "src/detector/target.hpp"
#include "src/detector/track.hpp"
#include <algorithm>
#include <array>

#if defined(__riscv_vector)
# include <riscv_vector.h>
#endif
#include <cmath>
#include <limits>
#include <new>

namespace dart::detection {

class Detect final {
public:
    // Bounded extraction of single-color regions from RGB565 frames. Every
    // buffer is allocated by Prepare(); scanning a frame never allocates.
    class Workspace {
    public:
        struct Config {
            static constexpr std::uint32_t kMaxCandidates = 256;
            std::uint32_t max_candidates = kMaxCandidates; // Overflow is an error.
            std::uint32_t max_spans = 16384;               // Pending fill spans.
        };
        struct Request {
            Rect window{};
            ColorMask colors = 0;
            /* 采样步长与相位：只按 y % step == phase 的行放种子，行内每 step 个像素
             * 放一次。连通域填充（Fill）始终逐像素，所以候选形状不会因降采样而失真，
             * 降采样只影响"种子落在哪里"。
             *
             * 相位轮换的用处：同一帧只扫 1/step 的行，但相邻帧换相位，
             * 连续 step 帧内覆盖完整画面。120 fps 下 step=3 意味着每帧
             * 只读 1/3 的行（≈1.4 MB/帧），25 ms 内完成一次全画面覆盖。
             * 板上实测：这颗核上全图扫描的成本几乎全是"把行读进来"的内存带宽，
             * step=2 每帧 2.09 MB 就吃掉 4.2 ms。 */
            std::uint32_t step = 1;
            std::uint32_t phase = 0;    // 0 < phase < step：本帧扫哪一组行。
            std::uint32_t min_area = 1; // Pixel count and bounding-box area floor.
            /* 面积上限（0 = 不限）：超过它的区域是弥散光源/整片反光，不可能是灯。
             * 这个上界必须在做凸包之前就判掉——大区域的凸包点数上千，
             * 旋转卡尺是 O(n²)，板上实测一个整片绿色区域能吃掉几十毫秒。 */
            std::uint64_t max_area = 0;
            /* 每帧最多做多少次连通域填充（Fill）。这个是性能护栏，不是算法参数：
             * 极端画面下宁可少扫一部分，也不能让单帧成本失去上界。 */
            std::uint32_t max_regions = 4096;
        };

        std::expected<void, DetectionError> Prepare(
            std::uint32_t max_width, std::uint32_t max_height, float pixel_aspect,
            Config config) noexcept;
        // Candidates stay valid until the next Scan.
        std::expected<std::span<const Blob>, DetectionError> Scan(
            const camera::FrameView& frame, const ColorTable& table, const Request& request,
            ScanCounters& counters) noexcept;
        std::uint32_t span_high_water() const noexcept { return span_high_water_; }

    private:
        struct Span {
            std::uint32_t y = 0, x0 = 0, x1 = 0;
        };
        struct Region {
            std::uint64_t area = 0, sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0;
            std::int64_t l = 0, a = 0, b = 0;
            std::uint32_t x0 = 0, x1 = 0, y0 = 0, y1 = 0;
        };
        struct Corner {
            std::int32_t x = 0, y = 0;
        };
        struct Rectangle {
            Point axis{1.0F, 0.0F};
            Point center{};
            float length = 0.0F, thickness = 0.0F; // Center-to-center extents.
            bool degenerate = true;
        };

        bool Fill(
            const camera::FrameView& frame, const ColorTable& table, Rect window, ColorMask color,
            std::uint32_t seed_x, std::uint32_t seed_y, Region& region) noexcept;
        Rectangle MinimumRectangle(const Region& region) noexcept;
        Blob Measure(const Region& region, Rectangle box, Rect window, Color color,
                     const ColorTable& table) const noexcept;
        bool visited(std::uint32_t color, std::uint32_t x, std::uint32_t y) const noexcept {
            return (visited_[color * slice_ + y * words_ + x / 64U] >> (x % 64U)) & 1U;
        }
        void ClearVisited(std::uint32_t color, Rect window) noexcept;
        /* 复位区域跨过的行极值表。MinimumRectangle 顺手做这件事；
         * 被粗筛掉的区域没有走到那里，必须自己复位，否则下个区域继承脏值。 */
        void ResetRows(const Region& region) noexcept;

        std::unique_ptr<std::uint64_t[]> visited_{};
        /* 被写过的 visited 字索引（每色一份）：清标记只碰真正写过的字，
         * 不再每帧按窗口 memset 1.5 MB（1080×1280 三个颜色）。 */
        std::unique_ptr<std::uint32_t[]> dirty_{};
        std::unique_ptr<std::uint32_t[]> dirty_count_{};
        std::unique_ptr<Span[]> spans_{};
        std::unique_ptr<std::uint32_t[]> row_min_{}, row_max_{};
        std::unique_ptr<Corner[]> points_{}, hull_{};
        std::unique_ptr<Blob[]> candidates_{};
        std::uint32_t max_width_ = 0, max_height_ = 0, words_ = 0;
        std::uint32_t dirty_capacity_ = 0;
        std::size_t slice_ = 0; /* 每色 visited 分片大小（words × height） */
        std::uint32_t max_spans_ = 0, max_candidates_ = 0, span_high_water_ = 0;
        /* 候选表满时用来定位"最小的那一个"，以便用更大的区域替换它。 */
        std::uint64_t smallest_area_ = 0;
        std::uint32_t smallest_index_ = 0;
        float pixel_aspect_ = 1.0F;
    };

    struct Config {
        Workspace::Config workspace{};
        ColorTable::Config color{};
        Light::Config light{};
        Armor::Config armor{};
        Track::Config track{};
        Track::Window roi{};
    };

    explicit Detect(Config config) noexcept
        : config_(config), light_(config.light), armor_(config.armor) {}
    Detect() noexcept : Detect(Config{}) {}
    Detect(const Detect&) = delete;
    Detect& operator=(const Detect&) = delete;

    static bool Supports(camera::PixelFormat format) noexcept {
        return format == camera::PixelFormat::kRgb565 || format == camera::PixelFormat::kRgb888;
    }
    // Validates the configuration and allocates every table and buffer for
    // frames up to the given geometry. The pixel aspect corrects lamp shape.
    std::expected<void, DetectionError> Prepare(const camera::FrameInfo& geometry) noexcept;

    // Pure calculation on a borrowed frame: the caller holds its lease and
    // owns Track. One Detect / Track pair serves one in-order frame stream.
    std::expected<DetectResult, DetectionError>
        update(const camera::FrameView& frame, Track& track) noexcept;

    std::uint32_t span_high_water() const noexcept { return workspace_.span_high_water(); }
    // Field paths as in Config, e.g. "light.min_area", "color.green.l_min",
    // "armor.colors" (bit mask: 1 green, 2 red, 4 blue).
    static bool set_parameter(Config& config, std::string_view name, double value) noexcept;

private:
    /* 跟踪扫描的种子步长：目标越大越可以稀疏地落种子（填充仍是逐像素）。 */
    static std::uint32_t tracking_step(const Target& predicted) noexcept {
        const float size = predicted.valid
            ? std::max(predicted.radius * 2.0F,
                       static_cast<float>(std::max(predicted.bounds.width, predicted.bounds.height)))
            : 0.0F;
        if (size >= 32.0F)
            return 4U;
        if (size >= 16.0F)
            return 2U;
        return 1U;
    }

    std::expected<void, DetectionError> measure(
        const camera::FrameView& frame, Rect window, const Track::Search& search, bool tracking,
        bool validate, const Track& track, DetectResult& result) noexcept;

    Config config_;
    Light light_;
    Armor armor_;
    ColorTable colors_{};
    Workspace workspace_{};
    camera::FrameInfo prepared_{};
};


inline std::expected<void, DetectionError> Detect::Workspace::Prepare(
    std::uint32_t max_width, std::uint32_t max_height, float pixel_aspect, Config config) noexcept {
    if (max_width == 0 || max_height == 0 || max_width > 65535 || max_height > 65535
        || !Numeric::IsPositive(pixel_aspect) || config.max_candidates == 0
        || config.max_candidates > Config::kMaxCandidates || config.max_spans == 0
        || config.max_spans > (1U << 20U))
        return std::unexpected(DetectionError::kInvalidConfig);
    const std::uint32_t words = (max_width + 63U) / 64U;
    const std::size_t corners = 2U * static_cast<std::size_t>(max_height);
    const std::size_t slice = std::size_t{words} * max_height;
    std::unique_ptr<std::uint64_t[]> visited(
        new (std::nothrow) std::uint64_t[slice * kColorCount]());
    const std::size_t dirty_capacity = slice + 1U;
    std::unique_ptr<std::uint32_t[]> dirty(
        new (std::nothrow) std::uint32_t[dirty_capacity * kColorCount]());
    std::unique_ptr<std::uint32_t[]> dirty_count(
        new (std::nothrow) std::uint32_t[kColorCount]());
    std::unique_ptr<Span[]> spans(new (std::nothrow) Span[config.max_spans]);
    std::unique_ptr<std::uint32_t[]> row_min(new (std::nothrow) std::uint32_t[max_height]);
    std::unique_ptr<std::uint32_t[]> row_max(new (std::nothrow) std::uint32_t[max_height]);
    std::unique_ptr<Corner[]> points(new (std::nothrow) Corner[corners]);
    std::unique_ptr<Corner[]> hull(new (std::nothrow) Corner[2U * corners + 1U]);
    std::unique_ptr<Blob[]> candidates(new (std::nothrow) Blob[config.max_candidates]);
    if (!visited || !dirty || !dirty_count || !spans || !row_min || !row_max || !points || !hull
        || !candidates)
        return std::unexpected(DetectionError::kNoMemory);
    std::fill_n(row_min.get(), max_height, std::numeric_limits<std::uint32_t>::max());
    std::fill_n(row_max.get(), max_height, 0U);
    visited_ = std::move(visited);
    dirty_ = std::move(dirty);
    dirty_count_ = std::move(dirty_count);
    dirty_capacity_ = dirty_capacity;
    spans_ = std::move(spans);
    row_min_ = std::move(row_min);
    row_max_ = std::move(row_max);
    points_ = std::move(points);
    hull_ = std::move(hull);
    candidates_ = std::move(candidates);
    max_width_ = max_width;
    max_height_ = max_height;
    words_ = words;
    slice_ = slice;
    max_spans_ = config.max_spans;
    max_candidates_ = config.max_candidates;
    span_high_water_ = 0;
    pixel_aspect_ = pixel_aspect;
    return {};
}

inline void Detect::Workspace::ResetRows(const Region& region) noexcept {
    for (std::uint32_t y = region.y0; y <= region.y1; ++y) {
        row_min_[y] = std::numeric_limits<std::uint32_t>::max();
        row_max_[y] = 0;
    }
}

inline void Detect::Workspace::ClearVisited(std::uint32_t color, Rect) noexcept {
    /* 只清本颜色这一轮真正置过位的字。跨颜色共用的窗口不需要按矩形清零：
     * 每个颜色独占 visited_ 的一段切片，脏字列表按颜色分开记。 */
    std::uint64_t* base = visited_.get() + color * slice_;
    std::uint32_t& count = dirty_count_[color];
    for (std::uint32_t i = 0; i < count; ++i)
        base[dirty_[color * dirty_capacity_ + i]] = 0;
    count = 0;
}

inline bool Detect::Workspace::Fill(
    const camera::FrameView& frame, const ColorTable& table, Rect window, ColorMask color,
    std::uint32_t seed_x, std::uint32_t seed_y, Region& region) noexcept {
    // Scanline fill, 8-connected, confined to the window. Every span is
    // marked when pushed, so each pixel enters the region exactly once.
    const std::uint32_t right = window.x + window.width, bottom = window.y + window.height;
    const std::uint32_t color_index = static_cast<std::uint32_t>(color);
    const auto open = [&](const std::byte* row, std::uint32_t x, std::uint32_t y) {
        return !visited(color_index, x, y)
            && (table.classify(ColorTable::Pixel(frame, row, x)) & color) != 0;
    };
    const auto sum_squares = [](std::uint64_t n) { return n * (n + 1U) * (2U * n + 1U) / 6U; };
    std::uint32_t top = 0;
    const auto add = [&](std::uint32_t y, std::uint32_t x0, std::uint32_t x1) {
        if (top == max_spans_)
            return false;
        spans_[top++] = {y, x0, x1};
        span_high_water_ = std::max(span_high_water_, top);
        const auto* row = frame.row(y);
        for (std::uint32_t x = x0; x <= x1; ++x) {
            std::uint64_t& word = visited_[color_index * slice_ + y * words_ + x / 64U];
            if (word == 0)
                dirty_[color_index * dirty_capacity_ + dirty_count_[color_index]++] =
                    y * words_ + x / 64U;
            word |= std::uint64_t{1} << (x % 64U);
            const auto* lab = table.lab(ColorTable::Pixel(frame, row, x));
            region.l += lab[0];
            region.a += lab[1];
            region.b += lab[2];
        }
        const std::uint64_t n = x1 - x0 + 1U;
        const std::uint64_t sum_x = (std::uint64_t{x0} + x1) * n / 2U;
        region.area += n;
        region.sx += sum_x;
        region.sy += n * y;
        region.sxx += sum_squares(x1) - (x0 > 0 ? sum_squares(x0 - 1U) : 0U);
        region.syy += n * y * y;
        region.sxy += sum_x * y;
        region.x0 = std::min(region.x0, x0);
        region.x1 = std::max(region.x1, x1);
        region.y0 = std::min(region.y0, y);
        region.y1 = std::max(region.y1, y);
        row_min_[y] = std::min(row_min_[y], x0);
        row_max_[y] = std::max(row_max_[y], x1);
        return true;
    };
    const auto extend = [&](const std::byte* row, std::uint32_t x, std::uint32_t y,
                            std::uint32_t& x0, std::uint32_t& x1) {
        x0 = x1 = x;
        while (x0 > window.x && open(row, x0 - 1U, y))
            --x0;
        while (x1 + 1U < right && open(row, x1 + 1U, y))
            ++x1;
    };
    region = {};
    region.x0 = region.x1 = seed_x;
    region.y0 = region.y1 = seed_y;
    std::uint32_t x0 = 0, x1 = 0;
    extend(frame.row(seed_y), seed_x, seed_y, x0, x1);
    if (!add(seed_y, x0, x1))
        return false;
    while (top > 0) {
        const Span span = spans_[--top];
        for (const bool up : {true, false}) {
            if ((up && span.y == window.y) || (!up && span.y + 1U >= bottom))
                continue;
            const std::uint32_t y = up ? span.y - 1U : span.y + 1U;
            const auto* row = frame.row(y);
            const std::uint32_t last = std::min(span.x1 + 1U, right - 1U);
            for (std::uint32_t x = span.x0 > window.x ? span.x0 - 1U : span.x0; x <= last; ++x) {
                if (!open(row, x, y))
                    continue;
                extend(row, x, y, x0, x1);
                if (!add(y, x0, x1))
                    return false;
                x = x1;
            }
        }
    }
    return true;
}

inline Detect::Workspace::Rectangle Detect::Workspace::MinimumRectangle(const Region& region) noexcept {
    // Collect each row's extreme pixel centers, already ordered by (y, x),
    // and restore the row tables for the next region.
    std::size_t count = 0;
    for (std::uint32_t y = region.y0; y <= region.y1; ++y) {
        if (row_min_[y] <= row_max_[y]) {
            points_[count++] = {static_cast<std::int32_t>(row_min_[y]), static_cast<std::int32_t>(y)};
            if (row_max_[y] != row_min_[y])
                points_[count++] = {static_cast<std::int32_t>(row_max_[y]), static_cast<std::int32_t>(y)};
        }
        row_min_[y] = std::numeric_limits<std::uint32_t>::max();
        row_max_[y] = 0;
    }
    Rectangle box{};
    if (count < 2)
        return box;
    // Monotone-chain convex hull; collinear points are dropped.
    const auto turn = [](Corner o, Corner a, Corner b) {
        return static_cast<std::int64_t>(a.x - o.x) * (b.y - o.y)
             - static_cast<std::int64_t>(a.y - o.y) * (b.x - o.x);
    };
    std::size_t size = 0;
    for (std::size_t i = 0; i < count; ++i) {
        while (size >= 2 && turn(hull_[size - 2], hull_[size - 1], points_[i]) <= 0)
            --size;
        hull_[size++] = points_[i];
    }
    for (std::size_t i = count - 1, lower = size + 1; i-- > 0;) {
        while (size >= lower && turn(hull_[size - 2], hull_[size - 1], points_[i]) <= 0)
            --size;
        hull_[size++] = points_[i];
    }
    --size; // The last point repeats the first.
    // Rotating calipers, quadratic in the (small) hull size: the minimum-area
    // rectangle has one side collinear with a hull edge.
    double best_area = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < size; ++i) {
        const Corner a = hull_[i], b = hull_[(i + 1) % size];
        const double ex = b.x - a.x, ey = b.y - a.y, norm = std::hypot(ex, ey);
        if (norm == 0.0)
            continue;
        const double ux = ex / norm, uy = ey / norm;
        double u0 = std::numeric_limits<double>::infinity(), u1 = -u0, v0 = u0, v1 = -u0;
        for (std::size_t k = 0; k < size; ++k) {
            const double u = hull_[k].x * ux + hull_[k].y * uy;
            const double v = -hull_[k].x * uy + hull_[k].y * ux;
            u0 = std::min(u0, u);
            u1 = std::max(u1, u);
            v0 = std::min(v0, v);
            v1 = std::max(v1, v);
        }
        const double area = (u1 - u0) * (v1 - v0);
        if (area >= best_area)
            continue;
        best_area = area;
        const double um = (u0 + u1) * 0.5, vm = (v0 + v1) * 0.5;
        box.center = {static_cast<float>(um * ux - vm * uy), static_cast<float>(um * uy + vm * ux)};
        if (u1 - u0 >= v1 - v0) {
            box.axis = {static_cast<float>(ux), static_cast<float>(uy)};
            box.length = static_cast<float>(u1 - u0);
            box.thickness = static_cast<float>(v1 - v0);
        } else {
            box.axis = {static_cast<float>(-uy), static_cast<float>(ux)};
            box.length = static_cast<float>(v1 - v0);
            box.thickness = static_cast<float>(u1 - u0);
        }
        box.degenerate = false;
    }
    return box;
}

inline Blob Detect::Workspace::Measure(
    const Region& region, Rectangle box, Rect window, Color color, const ColorTable& table) const noexcept {
    Blob blob{};
    const double n = static_cast<double>(region.area);
    blob.area = static_cast<std::uint32_t>(region.area);
    blob.color = color;
    blob.bounds = {region.x0, region.y0, region.x1 - region.x0 + 1U, region.y1 - region.y0 + 1U};
    blob.lab = {static_cast<float>(region.l / n), static_cast<float>(region.a / n),
                static_cast<float>(region.b / n)};
    const double mx = region.sx / n, my = region.sy / n;
    blob.center = {static_cast<float>(mx), static_cast<float>(my)};
    // Second moments of unit pixels (each adds 1/12): a single pixel is round.
    const double xx = region.sxx / n - mx * mx + 1.0 / 12.0;
    const double yy = region.syy / n - my * my + 1.0 / 12.0;
    const double xy = region.sxy / n - mx * my;
    const double box_area = static_cast<double>(blob.bounds.width) * blob.bounds.height;
    blob.fill = static_cast<float>(std::min(1.0, n / box_area));
    // Undo the camera's horizontal pixel scale before judging roundness. A
    // square also has equal axes, so penalize fills away from a disk's pi/4.
    const double s = pixel_aspect_;
    const double sxx = xx * s * s, sxy = xy * s;
    const double spread = std::hypot(sxx - yy, 2.0 * sxy);
    const double axis_ratio = std::sqrt(std::max(0.0, sxx + yy - spread) / std::max(1e-9, sxx + yy + spread));
    const double disk = std::numbers::pi / 4.0;
    const double fill_score = std::min({1.0, blob.fill / disk, disk / std::max(1e-9, double{blob.fill})});
    blob.circularity = static_cast<float>(axis_ratio * fill_score);
    blob.aspect = static_cast<float>(blob.bounds.width * s / blob.bounds.height);
    if (box.degenerate || box.length == 0.0F) {
        const double angle = 0.5 * std::atan2(2.0 * xy, xx - yy);
        box.axis = {static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle))};
        box.center = box.degenerate ? blob.center : box.center;
    }
    blob.length = box.length + 1.0F;
    blob.thickness = box.thickness + 1.0F;
    blob.axis = box.axis;
    blob.box_center = box.center;
    blob.oriented_fill = std::min(1.0F, static_cast<float>(n) / (blob.length * blob.thickness));
    // Color quality is a tuning score: chroma, then centrality in the profile.
    const float chroma_score =
        std::min(1.0F, blob.lab.chroma() / std::max(24.0F, 2.0F * table.config().min_chroma));
    blob.color_quality = chroma_score * (0.5F + 0.5F * table.range(color).centrality(blob.lab));
    blob.clipped = region.x0 <= window.x || region.y0 <= window.y
                || region.x1 + 1U >= window.x + window.width
                || region.y1 + 1U >= window.y + window.height;
    return blob;
}

inline constexpr std::uint32_t kMaxLineSamples = 1080U;

/* 2D 一致性预筛：种子必须在**上一扫描行**的同一横坐标附近也有同色采样点。
 *
 * 为什么要求跨行而不是同行：板上实测原始 RGB888 帧的色度噪声是**行相关**的
 * （同一行里相邻采样点常常一起越界，跨行几乎不相关）。只查同行等于不查——
 * 每帧仍然产生 1.8 万个 1~2 像素的"区域"，连通域填充把它们逐个摸一遍，
 * 单帧 20 ms 以上。要求跨行以后，横向噪声条纹全部在种子阶段被丢掉，
 * 只有真正有竖直延展的光斑才进 Fill。真实灯条高度远大于扫描步长，
 * 不会因为这条预筛漏掉。第一行没有"上一行"，退化为只查同行。 */
inline bool same_color_neighbour(
    const std::uint8_t* line, const std::uint8_t* above, bool has_above, std::uint32_t i,
    std::uint32_t samples) noexcept {
    /* 同行也要有邻居：与"上一行 2/3 同色"一起构成 2D 块状判据。
     * 只差这一点时，两行色度噪声的对角交叉仍然会通过，实测每帧仍有近千个
     * 1~2 像素的区域被 Fill 一遍（每帧 8.5 ms）。真实灯条是成片的，两个方向
     * 都有邻居；噪声两个方向同时成立的很少。 */
    const bool same_row = (i > 0 && line[i - 1U] != 0) || (i + 1U < samples && line[i + 1U] != 0);
    if (has_above) {
        /* 上一扫描行里至少两个相邻采样点同色：只认"成片"的光斑。
         * 一个点就够会让两行色度噪声的对角交叉也通过，实测仍有上千个碎区域。 */
        std::uint32_t count = 0;
        if (above[i] != 0)
            ++count;
        if (i > 0 && above[i - 1U] != 0)
            ++count;
        if (i + 1U < samples && above[i + 1U] != 0)
            ++count;
        return same_row && count >= 2U;
    }
    return same_row;
}

/* 计算一行采样点的颜色位（classify & 全色）。RVV 可用时向量化读取/转换/查表；
 * 否则逐点标量。line_mask 需要 kMaxLineSamples 字节。 */
inline void fill_line_mask(
    const camera::FrameView& frame, const ColorTable& table, const std::byte* row, Rect window,
    std::uint32_t step, std::uint32_t samples, std::uint8_t* line_mask) noexcept {
    if (frame.format == camera::PixelFormat::kRgb565) {
        for (std::uint32_t i = 0; i < samples; ++i)
            line_mask[i] = table.classify(ColorTable::Pixel(frame, row, window.x + i * step));
        return;
    }
    /* RGB888：逐点取 3 字节 → RGB444 索引 → 查 4 KiB 掩码表。 */
    const auto* base = reinterpret_cast<const std::uint8_t*>(row)
        + static_cast<std::size_t>(window.x) * 3U;
    const std::size_t lane_stride = 3U * step;
#if defined(__riscv_vector)
    /* 只有 step == 1 才向量化：`vlseg3e8` 取的是**连续**像素，只能服务
     * "每个像素都要"的跟踪扫描。降采样扫描必须按 3*step 字节跨过去，段加载做
     * 不到——板上实测这个不匹配的表现是"行掩码与连通域看的是不同像素"：
     * 种子只填出 1 个像素的区域，每帧上万个碎块，识别直接失效。
     *
     * 三条实现都在板端对测过（1080×1280、单帧全图、step=1 等价工作量）：
     *   vlseg3e8 + vluxei16 查表           : 7.8 ms  ← step=1 用它
     *   标量逐点读 3 字节 + 查表           : 9.5 ms  ← step>1 用它（必须正确优先）
     *   vlse8 带步长取三平面 + 栈上标量查表 : 10.0 ms
     * 三者接近说明成本主要在"把像素读进内存"这条通路，换指令收益有限；
     * 要提速只能减少每帧的采样量（见 Workspace::Request::step / phase）。 */
    if (step == 1U) {
        std::uint32_t i = 0;
        while (i < samples) {
            const std::size_t vl = vsetvl_e8m1(samples - i);
            const std::uint8_t* lane_base = base + static_cast<std::size_t>(i) * 3U;
            vuint8m1_t r8, g8, b8;
            vlseg3e8_v_u8m1(&r8, &g8, &b8, lane_base, vl);
            const vuint16m2_t r = vzext_vf2_u16m2(r8, vl);
            const vuint16m2_t g = vzext_vf2_u16m2(g8, vl);
            const vuint16m2_t b = vzext_vf2_u16m2(b8, vl);
            const vuint16m2_t idx = vor_vv_u16m2(
                vor_vv_u16m2(
                    vsll_vx_u16m2(vand_vx_u16m2(vsrl_vx_u16m2(r, 4, vl), 0x0F, vl), 8, vl),
                    vsll_vx_u16m2(vand_vx_u16m2(vsrl_vx_u16m2(g, 4, vl), 0x0F, vl), 4, vl), vl),
                vand_vx_u16m2(vsrl_vx_u16m2(b, 4, vl), 0x0F, vl), vl);
            vse8_v_u8m1(line_mask + i, vluxei16_v_u8m1(table.masks(), idx, vl), vl);
            i += static_cast<std::uint32_t>(vl);
        }
        return;
    }
#endif
    for (std::uint32_t i = 0; i < samples; ++i) {
        const std::uint8_t* p = base + static_cast<std::size_t>(i) * lane_stride;
        line_mask[i] = table.classify888(p[0], p[1], p[2]);
    }
}

inline std::expected<std::span<const Blob>, DetectionError> Detect::Workspace::Scan(
    const camera::FrameView& frame, const ColorTable& table, const Request& request,
    ScanCounters& counters) noexcept {
    const Rect window = request.window;
    if (!visited_ || !table.prepared())
        return std::unexpected(DetectionError::kNotPrepared);
    if (window.empty() || window.x >= frame.width || window.y >= frame.height
        || window.width > frame.width - window.x || window.height > frame.height - window.y
        || frame.width > max_width_ || frame.height > max_height_)
        return std::unexpected(DetectionError::kInvalidWindow);
    const std::uint32_t step = std::clamp(request.step, 1U, 8U);
    const std::uint32_t bottom = window.y + window.height;
    const float min_chroma = table.config().min_chroma;
    /* 单遍扫描：每个像素只读一次，三种颜色的查表结果一起判断；visited 按色
     * 独立分片，等价于原来的"每色一遍全图"，但省掉 2/3 的帧读取与循环开销。 */
    std::array<std::uint32_t, kColorCount> active{};
    std::uint32_t active_count = 0;
    for (std::uint32_t index = 0; index < kColorCount; ++index) {
        if ((request.colors & (1U << index)) == 0)
            continue;
        active[active_count++] = index;
        ClearVisited(index, window);
    }
    /* 本行采样点的颜色位 + 上一扫描行的同一份数据（做 2D 一致性预筛）。
     * 窗口宽/step 最大 1080，两行共 2 KB 栈。 */
    std::uint8_t line_mask[kMaxLineSamples];
    std::uint8_t above_mask[kMaxLineSamples];
    bool has_above = false;
    const std::uint32_t samples = (window.width + step - 1U) / step;
    if (samples > kMaxLineSamples)
        return std::unexpected(DetectionError::kInvalidWindow);
    std::uint32_t count = 0, extracted = 0;
    smallest_area_ = 0;
    smallest_index_ = 0;
    for (std::uint32_t y = window.y + std::min(request.phase, step - 1U); y < bottom; y += step) {
        const auto* row = frame.row(y);
        fill_line_mask(frame, table, row, window, step, samples, line_mask);
        for (std::uint32_t i = 0; i < samples; ++i) {
            const std::uint32_t x = window.x + i * step;
            if (line_mask[i] == 0)
                continue;
            /* 2D 一致性预筛（降采样扫描时启用）：种子必须有"本行或上一扫描行的
             * 相邻采样点也同色"。孤立的单点噪声直接跳过，不进 Fill。
             *
             * 为什么必须在这里拦：Fill 会去摸该区域的上下两行，而那两行不在
             * 扫描的缓存里，每次都是内存延迟。板上实测：满屏弥散绿色时
             * 每帧 1.8 万个碎片区域 × 约 1.3 µs ≈ 24 ms，帧率掉到 20 fps；
             * 只查同行的邻点不够（step=3 时相隔 6 px 的两个碎片也算相邻），
             * 加上"上一扫描行"才真正区分"成片的光斑"与"零散噪声"。
             * 尺寸 ≥ step+1 的有效灯条在两行里都能落下采样点，不会被漏掉。 */
            if (!same_color_neighbour(line_mask, above_mask, has_above, i, samples)) {
                ++counters.rejected_speckle;
                continue;
            }
            const ColorMask mask = line_mask[i];
            for (std::uint32_t k = 0; k < active_count; ++k) {
                const std::uint32_t color_index = active[k];
                const ColorMask bit = static_cast<ColorMask>(1U << color_index);
                if ((mask & bit) == 0 || visited(color_index, x, y))
                    continue;
                /* 每帧 Fill 次数上限：极端画面（整片反光、外接强光）也不许
                 * 把一帧的预算吃穿。到上限就停止本帧收集，已有候选照常返回。 */
                if (extracted + count >= request.max_regions) {
                    ++counters.truncated;
                    break;
                }
                const auto color = static_cast<Color>(color_index);
                Region region{};
                /* 注意：这里**不要**在候选级读时钟。板上实测每个候选两次
                 * steady_clock::now() 就让 10k 候选的帧从 2 ms 涨到 157 ms
                 * （RT-Smart 上这次读取远不是一条 rdtime），
                 * 于是"测量"本身就是被测量的瓶颈。 */
                const bool filled = Fill(frame, table, window, bit, x, y, region);
                if (!filled) {
                    ResetRows(region);
                    return std::unexpected(DetectionError::kWorkspaceExhausted);
                }
                /* 便宜的几何粗筛放在凸包之前。Fill 已经给出了面积与包围盒，
                 * 而 MinimumRectangle（凸包 + 旋转卡尺）才是热点：
                 * 板上实测过"每帧上万个候选、box=39 ms/帧"的形态。 */
                const std::uint64_t box_area =
                    std::uint64_t{region.x1 - region.x0 + 1U} * (region.y1 - region.y0 + 1U);
                if (region.area < request.min_area || box_area < request.min_area) {
                    ++counters.rejected_tiny;
                    ResetRows(region);
                    continue;
                }
                if (request.max_area != 0 && region.area > request.max_area) {
                    ++counters.rejected_huge;
                    ResetRows(region);
                    continue;
                }
                ++counters.raw_blobs;
                const double n = static_cast<double>(region.area);
                if (Lab{static_cast<float>(region.l / n), static_cast<float>(region.a / n),
                        static_cast<float>(region.b / n)}.chroma() < min_chroma) {
                    ++counters.rejected_color;
                    ResetRows(region);
                    continue;
                }
                /* 候选表满时的策略：**保留最大的**那些区域，而不是"先到先得"。
                 * 先到先得会让整表的候选全落在画面顶部（板上实测：表格被前几行的
                 * 碎块占满，目标灯永远轮不到）；灯就是画面上占比可观的那几块，
                 * 按面积保留才是对的量纲。以前这里是返回 kWorkspaceExhausted，
                 * 画面一有整片彩色就整帧判失败。 */
                if (count >= max_candidates_ && region.area <= smallest_area_) {
                    ++counters.truncated;
                    ResetRows(region);
                    continue;
                }
                const Rectangle box = MinimumRectangle(region); /* 顺带复位行表 */
                const Blob blob = Measure(region, box, window, color, table);
                if (count < max_candidates_) {
                    candidates_[count] = blob;
                    if (blob.area <= smallest_area_ || count == 0) {
                        smallest_area_ = blob.area;
                        smallest_index_ = count;
                    }
                    ++count;
                } else {
                    candidates_[smallest_index_] = blob;
                    /* 重新找最小项（有界：最多 max_candidates 次比较）。 */
                    smallest_area_ = candidates_[0].area;
                    smallest_index_ = 0;
                    for (std::uint32_t k = 1; k < count; ++k) {
                        if (candidates_[k].area < smallest_area_) {
                            smallest_area_ = candidates_[k].area;
                            smallest_index_ = k;
                        }
                    }
                    ++counters.truncated;
                }
                ++extracted;
            }
        }
        std::memcpy(above_mask, line_mask, samples);
        has_above = true;
    }
    return std::span<const Blob>(candidates_.get(), count);
}

inline std::expected<void, DetectionError> Detect::Prepare(const camera::FrameInfo& geometry) noexcept {
    if (!Supports(geometry.format))
        return std::unexpected(DetectionError::kUnsupportedFormat);
    const Track probe{config_.light, config_.armor, config_.track, config_.roi};
    if (!probe.valid_config() || !ColorTable::ValidConfig(config_.color))
        return std::unexpected(DetectionError::kInvalidConfig);
    if (const auto prepared = workspace_.Prepare(
            geometry.width, geometry.height, geometry.pixel_aspect, config_.workspace); !prepared)
        return prepared;
    if (!colors_.Prepare(config_.color, geometry.white_balance))
        return std::unexpected(DetectionError::kNoMemory);
    prepared_ = geometry;
    return {};
}

inline std::expected<DetectResult, DetectionError>
    Detect::update(const camera::FrameView& frame, Track& track) noexcept {
    if (!colors_.prepared() || prepared_.width == 0)
        return std::unexpected(DetectionError::kNotPrepared);
    if (frame.format != prepared_.format)
        return std::unexpected(DetectionError::kUnsupportedFormat);
    if (!frame.valid() || frame.width > prepared_.width || frame.height > prepared_.height)
        return std::unexpected(DetectionError::kInvalidFrame);
    const auto search = track.plan(frame);
    if (!search)
        return std::unexpected(search.error());
    DetectResult result{};
    result.source = {frame.sequence, frame.source_pts, frame.received, frame.source_pts_timebase_validated};
    result.scan.gap_reset = search->gap_reset;
    auto measured = measure(frame, search->window, *search, search->tracking, search->validate, track, result);
    if (measured && search->tracking && !result.scan.full_frame
        && (!result.light.valid || result.light.clipped || (result.armor.valid && result.armor.clipped))) {
        // A lost or edge-clipped tracked target is re-measured on the whole frame
        // in this cycle, still bound to its identity. Counters accumulate.
        result.light = result.armor = {};
        result.scan.rescanned = true;
        measured = measure(frame, Rect::full(frame.width, frame.height), *search, true, true, track, result);
    }
    if (!measured) {
        track.Abort();
        return std::unexpected(measured.error());
    }
    track.finish(result, search->tracking);
    return result;
}

inline std::expected<void, DetectionError> Detect::measure(
    const camera::FrameView& frame, Rect window, const Track::Search& search, bool tracking,
    bool validate, const Track& track, DetectResult& result) noexcept {
    auto& scan = result.scan;
    auto& counters = scan.counters;
    scan.phase = tracking ? DetectionPhase::kTrack : DetectionPhase::kDetect;
    scan.search_window = window;
    scan.full_frame = window.is_full(frame.width, frame.height);
    const auto frame_area = std::uint64_t{frame.width} * frame.height;
    /* 跟踪阶段的种子步长随预测尺寸放宽：连通域填充始终逐像素，
     * 所以区域的面积/中心/外形不受影响，变的只是"种子多久落一次"。
     * 板上实测：跟踪一个 ~150 px 的灯时用 step=1 要扫 1.38 M 个采样点
     * （约 10 ms/帧），把 120 fps 的预算吃光；按尺寸放宽到 4 之后
     * 采样点数降到 1/16，而测量精度不变。 */
    const std::uint32_t step = tracking ? tracking_step(search.predicted_light)
                                        : config_.light.search_step;
    /* 采集相位随帧号轮换：每帧只扫 1/step 的行，连续 step 帧覆盖全画面。
     * 跟踪阶段 step=1，相位恒为 0。 */
    /* 相位轮换只用于全画面捕获；跟踪窗口小，窗内必须每帧整窗扫到，
     * 否则目标会在相位之间"闪断"。 */
    const std::uint32_t phase = tracking || step <= 1U
        ? 0U
        : static_cast<std::uint32_t>(frame.sequence % step);
    /* 灯的绝对面积上限：超过画面这个比例的区域是整片反光/弥散光源。
     * 交给 Scan 在凸包之前判掉，避免为大区域付 O(n²) 的最小外接矩形。 */
    const auto max_area = static_cast<std::uint64_t>(
        static_cast<double>(frame_area) * static_cast<double>(config_.light.max_area_fraction));
    const auto lights = workspace_.Scan(
        frame, colors_,
        {window, config_.light.colors, step, phase, config_.light.min_area, max_area, 4096U}, counters);
    if (!lights)
        return std::unexpected(lights.error());
    counters.light_candidates += static_cast<std::uint32_t>(lights->size());

    float best = kInvalidCost;
    for (const auto& blob : *lights) {
        switch (light_.Check(blob, frame_area)) {
        case Light::Rejection::kNone: break;
        case Light::Rejection::kSmall:
        case Light::Rejection::kArea: ++counters.rejected_light_area; continue;
        default: ++counters.rejected_light_shape; continue;
        }
        const Target candidate = Light::ToTarget(blob);
        // Acquisition takes the strongest lamp; tracking keeps the same identity.
        const float score = tracking ? track.light_cost(candidate, search.predicted_light)
                                     : -light_.Score(blob);
        if (!std::isfinite(score)) {
            ++counters.rejected_association;
            continue;
        }
        if (score < best) {
            best = score;
            result.light = candidate;
        }
    }

    validate = !tracking || validate || track.quality_dropped(result.light);
    scan.full_validation = validate;
    scan.armor_scanned = result.light.valid && (search.predicted_armor.valid || validate);
    if (scan.armor_scanned) {
        const Rect area = armor_.SearchWindow(result.light, frame.width, frame.height);
        if (!area.empty()) {
            /* 装甲板搜索窗口同样按目标预测尺寸放宽种子步长：灯大时窗口也大，
             * 逐像素落种子会把帧预算吃光（板上实测这一路单独约 9.5 ms/帧）。
             * 连通域填充仍逐像素，条形的长度/厚度测量精度不变。 */
            const auto bars = workspace_.Scan(
                frame, colors_,
                {area, config_.armor.colors, tracking ? tracking_step(result.light) : 1U, 0U,
                 config_.armor.area_floor, 0U, 1024U},
                counters);
            if (!bars)
                return std::unexpected(bars.error());
            counters.armor_candidates += static_cast<std::uint32_t>(bars->size());
            result.armor = armor_.Select(
                *bars,
                {result.light, search.predicted_armor, track.armor_reference(), track.association(),
                 frame, colors_},
                counters);
        }
    }
    scan.candidates = counters.light_candidates + counters.armor_candidates;
    return {};
}

class ParameterValue final {
public:
    static bool Assign(std::uint32_t& field, double value) noexcept {
        if (value < 0 || value > std::numeric_limits<std::uint32_t>::max() || std::floor(value) != value)
            return false;
        field = static_cast<std::uint32_t>(value);
        return true;
    }
    static bool Assign(float& field, double value) noexcept {
        if (std::fabs(value) > std::numeric_limits<float>::max())
            return false;
        field = static_cast<float>(value);
        return true;
    }
    static bool AssignMask(ColorMask& field, double value) noexcept {
        if (value < 1 || value > kAllColors || std::floor(value) != value)
            return false;
        field = static_cast<ColorMask>(value);
        return true;
    }
    static bool AssignLab(int& field, double value) noexcept {
        // Range order and channel limits are checked with the whole profile.
        if (value < -128 || value > 127 || std::floor(value) != value)
            return false;
        field = static_cast<int>(value);
        return true;
    }
    static bool AssignColor(ColorTable::Config& config, std::string_view name, double value) noexcept {
        constexpr std::array<std::string_view, kColorCount> kNames{"green", "red", "blue"};
        for (std::size_t index = 0; index < kNames.size(); ++index) {
            if (!name.starts_with(kNames[index]) || name.size() <= kNames[index].size()
                || name[kNames[index].size()] != '.')
                continue;
            const auto field = name.substr(kNames[index].size() + 1U);
            auto& range = config.ranges[index];
            if (field == "l_min") return AssignLab(range.l_min, value);
            if (field == "l_max") return AssignLab(range.l_max, value);
            if (field == "a_min") return AssignLab(range.a_min, value);
            if (field == "a_max") return AssignLab(range.a_max, value);
            if (field == "b_min") return AssignLab(range.b_min, value);
            if (field == "b_max") return AssignLab(range.b_max, value);
            return false;
        }
        return false;
    }
};

inline bool Detect::set_parameter(Config& config, std::string_view name, double value) noexcept {
    if (!std::isfinite(value))
        return false;
    // Names are the Config field paths; defaults live only in the Config types.
#define DART_DETECT_FIELD(path) \
    if (name == #path)          \
        return ParameterValue::Assign(config.path, value);
    DART_DETECT_FIELD(workspace.max_candidates)
    DART_DETECT_FIELD(workspace.max_spans)
    DART_DETECT_FIELD(color.min_chroma)
    DART_DETECT_FIELD(light.min_area)
    DART_DETECT_FIELD(light.far_area_threshold)
    DART_DETECT_FIELD(light.far_size_px)
    DART_DETECT_FIELD(light.search_step)
    DART_DETECT_FIELD(light.confirm_frames)
    DART_DETECT_FIELD(light.far_confirm_frames)
    DART_DETECT_FIELD(light.far_jump_k)
    DART_DETECT_FIELD(light.far_jump_min_px)
    DART_DETECT_FIELD(light.deadband_px)
    DART_DETECT_FIELD(light.min_fill)
    DART_DETECT_FIELD(light.min_circularity)
    DART_DETECT_FIELD(light.circularity_weight)
    DART_DETECT_FIELD(light.aspect_min)
    DART_DETECT_FIELD(light.aspect_max)
    DART_DETECT_FIELD(light.max_area_fraction)
    DART_DETECT_FIELD(armor.length_floor)
    DART_DETECT_FIELD(armor.area_floor)
    DART_DETECT_FIELD(armor.length_min_k)
    DART_DETECT_FIELD(armor.length_max_k)
    DART_DETECT_FIELD(armor.tiny_px)
    DART_DETECT_FIELD(armor.aspect_min)
    DART_DETECT_FIELD(armor.fill_min)
    DART_DETECT_FIELD(armor.flat_deg)
    DART_DETECT_FIELD(armor.parallel_deg)
    DART_DETECT_FIELD(armor.thickness_ratio)
    DART_DETECT_FIELD(armor.length_ratio)
    DART_DETECT_FIELD(armor.overlap)
    DART_DETECT_FIELD(armor.gap_max_k)
    DART_DETECT_FIELD(armor.diagonal_min_sin)
    DART_DETECT_FIELD(armor.border_penalty)
    DART_DETECT_FIELD(armor.window_width_k)
    DART_DETECT_FIELD(armor.window_height_k)
    DART_DETECT_FIELD(armor.window_gap_k)
    DART_DETECT_FIELD(armor.span_min_k)
    DART_DETECT_FIELD(armor.span_max_k)
    DART_DETECT_FIELD(armor.plate_up_lo_pct)
    DART_DETECT_FIELD(armor.plate_up_hi_pct)
    DART_DETECT_FIELD(armor.plate_offx_pct)
    DART_DETECT_FIELD(armor.association_k)
    DART_DETECT_FIELD(armor.association_min_px)
    DART_DETECT_FIELD(armor.track_hold)
    DART_DETECT_FIELD(armor.confirm_frames)
    DART_DETECT_FIELD(armor.max_lab_distance)
    DART_DETECT_FIELD(armor.max_gap_color_fraction)
    DART_DETECT_FIELD(track.association_k)
    DART_DETECT_FIELD(track.association_min_px)
    DART_DETECT_FIELD(track.min_size_ratio)
    DART_DETECT_FIELD(track.min_color_ratio)
    DART_DETECT_FIELD(track.max_lab_distance)
    DART_DETECT_FIELD(track.validation_interval)
    DART_DETECT_FIELD(track.quality_drop_ratio)
    DART_DETECT_FIELD(track.velocity_alpha)
    DART_DETECT_FIELD(track.prediction_max_ms)
    DART_DETECT_FIELD(roi.min_width)
    DART_DETECT_FIELD(roi.min_height)
    DART_DETECT_FIELD(roi.size_k)
    DART_DETECT_FIELD(roi.margin)
    DART_DETECT_FIELD(roi.grow_per_miss)
    DART_DETECT_FIELD(roi.full_area_fraction)
    DART_DETECT_FIELD(roi.reset_after_misses)
    DART_DETECT_FIELD(roi.full_scan_interval)
#undef DART_DETECT_FIELD
    if (name == "light.colors")
        return ParameterValue::AssignMask(config.light.colors, value);
    if (name == "armor.colors")
        return ParameterValue::AssignMask(config.armor.colors, value);
    if (name == "roi.max_gap") {
        std::uint32_t milliseconds = 0;
        if (!ParameterValue::Assign(milliseconds, value) || milliseconds == 0)
            return false;
        config.roi.max_gap = std::chrono::milliseconds{milliseconds};
        return true;
    }
    if (name.starts_with("color."))
        return ParameterValue::AssignColor(config.color, name.substr(6), value);
    return false;
}

} // namespace dart::detection