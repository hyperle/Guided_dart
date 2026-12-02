#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numbers>
#include <span>

#include "camera/frame_view.hpp"
#include "src/detector/color.hpp"
#include <utility>

namespace dart::detection {

struct Point {
    float x = 0.0F;
    float y = 0.0F;

    static constexpr Point missing() noexcept { return {-1.0F, -1.0F}; }
};

struct Rect {
    std::uint32_t x = 0, y = 0, width = 0, height = 0;

    static constexpr Rect full(std::uint32_t width, std::uint32_t height) noexcept {
        return {0, 0, width, height};
    }
    bool empty() const noexcept { return width == 0 || height == 0; }
    bool is_full(std::uint32_t frame_width, std::uint32_t frame_height) const noexcept {
        return x == 0 && y == 0 && width == frame_width && height == frame_height;
    }
    Rect unite(Rect other) const noexcept {
        if (empty())
            return other;
        if (other.empty())
            return *this;
        const auto left = std::min(x, other.x), top = std::min(y, other.y);
        return {
            left, top, std::max(x + width, other.x + other.width) - left,
            std::max(y + height, other.y + other.height) - top};
    }
    // Floor/ceil a floating rectangle into [0, width) x [0, height).
    static Rect Clip(float x, float y, float w, float h, std::uint32_t width,
                     std::uint32_t height) noexcept;
};

class Numeric final {
public:
    static bool IsPositive(float value) noexcept { return std::isfinite(value) && value > 0; }
    static bool IsFraction(float value) noexcept {
        return std::isfinite(value) && value >= 0 && value <= 1;
    }
    static void IncrementSaturated(std::uint32_t& value) noexcept {
        if (value != std::numeric_limits<std::uint32_t>::max())
            ++value;
    }
};

inline constexpr float kPi = std::numbers::pi_v<float>;
inline constexpr float kInvalidCost = std::numeric_limits<float>::infinity();

enum class DetectionError : int {
    kInvalidConfig = 1,
    kNoMemory,
    kNotPrepared,
    kInvalidFrame,
    kInvalidWindow,
    kWorkspaceExhausted,
    kOutOfOrderFrame,
    kUnsupportedFormat,
};

// One connected region of a single color profile, measured on full-resolution
// pixels. Coordinates are frame pixels; shape values use the camera pixel aspect.
class Blob {
public:
    Point center{};       // Pixel centroid.
    Rect bounds{};
    std::uint32_t area = 0;
    Color color = Color::kGreen;
    Lab lab{};            // Mean Lab of the region's pixels.
    float color_quality = 0.0F;
    float fill = 0.0F;    // area / bounding-box area.
    float circularity = 0.0F;
    float aspect = 0.0F;  // Corrected bounding-box width / height.
    // Minimum-area rectangle around the pixel centers, extents in pixels.
    float length = 0.0F, thickness = 0.0F;
    Point axis{1.0F, 0.0F};
    Point box_center{};
    float oriented_fill = 0.0F; // area / (length * thickness).
    bool clipped = false;       // Touches the scanned window border.
};

class Target {
public:
    bool valid = false;
    Point center = Point::missing();
    Rect bounds{};
    std::uint32_t area = 0;
    float radius = 0.0F;
    float quality = 0.0F;
    bool clipped = false;
    Color color = Color::kGreen;
    Lab lab{};
    float color_quality = 0.0F;
    float circularity = 0.0F;      // Light only.
    // Armor only: the two bar centers and the pair color evidence.
    bool has_bars = false;
    std::array<Point, 2> bars{};
    float bar_lab_distance = 0.0F;
    float gap_color_fraction = 0.0F;
};

class FrameMetadata {
public:
    std::uint64_t frame_id = 0;
    std::uint64_t source_pts = 0;
    std::chrono::microseconds received{};
    bool source_pts_timebase_validated = false;
};

// Per-frame candidate counts. Each rejection names the first failed gate.
class ScanCounters {
public:
    std::uint32_t raw_blobs = 0;        // Regions above the area floor, before color quality.
    std::uint32_t light_candidates = 0, armor_candidates = 0;
    std::uint32_t rejected_color = 0;   // Mean chroma below color.min_chroma.
    /* 粗筛（凸包之前）判掉的区域：太小、或大到不可能是灯（整片反光/弥散光源）。 */
    std::uint32_t rejected_tiny = 0, rejected_huge = 0;
    /* 候选表已满，后续区域不再收集（不是错误：粗筛过的候选已经够用）。 */
    std::uint32_t truncated = 0;
    /* 单点噪声预筛跳过的种子（本行没有相邻采样点同色）。 */
    std::uint32_t rejected_speckle = 0;
    std::uint32_t rejected_light_area = 0, rejected_light_shape = 0;
    std::uint32_t rejected_bar_shape = 0;
    std::uint32_t rejected_pair_color = 0, rejected_pair_geometry = 0, rejected_pair_lab = 0;
    std::uint32_t rejected_gap = 0, rejected_anchor = 0, rejected_association = 0;
};

enum class DetectionPhase : std::uint8_t { kDetect, kTrack };

class ScanMetadata {
public:
    Rect search_window{};
    bool full_frame = false;
    bool rescanned = false;
    bool gap_reset = false;
    bool full_validation = false;
    bool armor_scanned = false;
    std::uint32_t candidates = 0; // light_candidates + armor_candidates.
    DetectionPhase phase = DetectionPhase::kDetect;
    ScanCounters counters{};
};

enum class TargetKind : std::uint8_t { kNone, kLight, kArmor };

// Why the published target is what it is, in pipeline order.
enum class DetectReason : std::uint8_t {
    kNoLightColor,      // No candidate of a light color.
    kLightColorQuality, // Only low-chroma regions of a light color.
    kLightRejected,     // Shape or association rejected every light.
    kLightConfirm,      // A light awaits consecutive confirmation.
    kLightLocked,       // Light tracked; armor not searched this frame.
    kNoArmorColor,      // Armor window had no bar-colored candidate.
    kArmorRejected,     // Bars found, no acceptable pair.
    kArmorConfirm,      // An armor pair awaits confirmation.
    kArmorLocked,
};

class DetectResult {
public:
    TargetKind kind = TargetKind::kNone;
    Target target{}; // Armor center when available, otherwise light center.
    Target light{};
    Target armor{};
    FrameMetadata source{};
    ScanMetadata scan{};
    std::uint32_t missed_frames = 0;
    std::uint32_t light_hits = 0, armor_hits = 0;
    DetectReason reason = DetectReason::kNoLightColor;

    void select_target() noexcept {
        target = armor.valid ? armor : light;
        kind = armor.valid ? TargetKind::kArmor
             : light.valid ? TargetKind::kLight
                           : TargetKind::kNone;
    }
    Point coordinate() const noexcept { return target.valid ? target.center : Point::missing(); }
};

// Identity test between a measurement and a predicted/previous target.
class Association final {
public:
    struct Config {
        float association_k = 1.5F;
        float association_min_px = 6.0F;
        float min_size_ratio = 0.5F;
        float min_color_ratio = 0.35F; // Current / previous color-quality similarity.
        float max_lab_distance = 30.0F;
    };
    static bool ValidConfig(const Config& config) noexcept;
    // Lower is better; kInvalidCost when color, size, color quality, Lab or
    // position falls outside the gates. The radius follows `reference` size.
    static float Cost(
        const Target& value, const Target& predicted, const Target& reference,
        const Config& config) noexcept;
    // Both bar centers lie within tolerance, in either order. Targets without
    // bars impose no constraint.
    static bool SameBars(const Target& value, const Target& reference, float tolerance) noexcept;
};

class Light final {
public:
    struct Config {
        ColorMask colors = mask_of(Color::kGreen);
        std::uint32_t min_area = 3;
        std::uint32_t far_area_threshold = 30;
        std::uint32_t far_size_px = 8;
        /* 全画面捕获的种子步长：同一帧只扫 1/search_step 的行，相位按帧号轮换，
         * 因此连续 search_step 帧覆盖完整画面（120 fps 下 step=3 ≈ 25 ms）。
         * 板上实测：这颗核上扫描成本主要是把行读进内存带宽（1080×1280 RGB888，
         * 每帧读 2.09 MB 约 4.2 ms），所以这个值是 120 fps 帧周期里最主要的旋钮。
         * 连通域填充始终逐像素，降采样只影响种子位置，不改变候选形状。 */
        std::uint32_t search_step = 3;
        std::uint32_t confirm_frames = 2;
        std::uint32_t far_confirm_frames = 3;
        float far_jump_k = 1.5F;
        std::uint32_t far_jump_min_px = 6;
        std::uint32_t deadband_px = 2;
        float min_fill = 0.5F;
        float min_circularity = 0.6F; // Every lamp size, far lamps included.
        float circularity_weight = 5.0F;
        float aspect_min = 0.7F;
        float aspect_max = 1.4F;
        float max_area_fraction = 0.25F;
    };
    enum class Rejection : std::uint8_t { kNone, kSmall, kArea, kCircularity, kFill, kAspect };

    explicit Light(Config config) noexcept : config_(config) {}
    bool ValidConfig() const noexcept;
    Rejection Check(const Blob& blob, std::uint64_t frame_area) const noexcept;
    // Acquisition ranking: area, weighted roundness and color quality.
    float Score(const Blob& blob) const noexcept;
    bool Far(const Target& target) const noexcept;
    static Target ToTarget(const Blob& blob) noexcept;

private:
    Config config_;
};

class Armor final {
public:
    struct Config {
        ColorMask colors = kAllColors; // Both bars must match the same profile.
        std::uint32_t length_floor = 2;
        std::uint32_t area_floor = 2;
        float length_min_k = 0.2F;
        float length_max_k = 8.0F;
        float tiny_px = 8.0F;
        float aspect_min = 2.0F;
        float fill_min = 0.5F;
        float flat_deg = 12.0F;
        float parallel_deg = 15.0F;
        float thickness_ratio = 0.3F;
        float length_ratio = 0.4F;
        float overlap = 0.4F;
        float gap_max_k = 10.0F;
        float diagonal_min_sin = 0.30F;
        float border_penalty = 0.0F;
        float window_width_k = 12.0F;
        float window_height_k = 12.0F;
        float window_gap_k = 0.0F;
        float span_min_k = 0.2F;
        float span_max_k = 12.0F;
        std::uint32_t plate_up_lo_pct = 0;
        std::uint32_t plate_up_hi_pct = 1200;
        std::uint32_t plate_offx_pct = 600;
        float association_k = 0.6F;
        float association_min_px = 4.0F;
        std::uint32_t track_hold = 2;
        std::uint32_t confirm_frames = 2;
        float max_lab_distance = 25.0F;       // Between the two bars.
        float max_gap_color_fraction = 0.4F;  // Gap samples matching the bar color.
    };

    // Inputs of one pair search. `predicted` and `reference` are valid only
    // while an armor is tracked; the search then accepts only that identity.
    struct Search {
        const Target& light;
        const Target& predicted;
        const Target& reference;
        const Association::Config& association;
        const camera::FrameView& frame;
        const ColorTable& colors;
    };

    explicit Armor(Config config) noexcept : config_(config) {}
    bool ValidConfig() const noexcept;
    // The window above the light where its armor plate may appear.
    static Rect SearchWindow(
        const Config& config, const Target& light, std::uint32_t width,
        std::uint32_t height) noexcept;
    Rect SearchWindow(const Target& light, std::uint32_t width, std::uint32_t height) const noexcept {
        return SearchWindow(config_, light, width, height);
    }
    Target Select(std::span<const Blob> blobs, const Search& search, ScanCounters& counters) const noexcept;
    float AssociationTolerance(const Target& target) const noexcept {
        return std::max(
            config_.association_min_px,
            config_.association_k * static_cast<float>(std::max(target.bounds.width, target.bounds.height)));
    }

private:
    struct Bar {
        const Blob* blob = nullptr;
        Point center{};
        Point axis{};
        float length = 0.0F;
        float thickness = 0.0F;
        Point first{}, last{}; // Long-axis endpoints.
    };

    bool MakeBar(const Blob& blob, float scale, Bar& bar) const noexcept;
    bool PairCenter(const Bar& a, const Bar& b, Point& center) const noexcept;
    static float GapColorFraction(
        const Bar& a, const Bar& b, float separation, const camera::FrameView& frame,
        const ColorTable& colors) noexcept;

    Config config_;
};


inline Rect Rect::Clip(float x, float y, float w, float h, std::uint32_t width, std::uint32_t height) noexcept {
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) || !std::isfinite(h))
        return {};
    const auto fw = static_cast<double>(width), fh = static_cast<double>(height);
    const double x0 = std::clamp(std::floor(static_cast<double>(x)), 0.0, fw);
    const double y0 = std::clamp(std::floor(static_cast<double>(y)), 0.0, fh);
    const double x1 = std::clamp(std::ceil(static_cast<double>(x) + w), x0, fw);
    const double y1 = std::clamp(std::ceil(static_cast<double>(y) + h), y0, fh);
    return {
        static_cast<std::uint32_t>(x0), static_cast<std::uint32_t>(y0),
        static_cast<std::uint32_t>(x1 - x0), static_cast<std::uint32_t>(y1 - y0)};
}

inline bool Association::ValidConfig(const Config& c) noexcept {
    return Numeric::IsPositive(c.association_k) && Numeric::IsPositive(c.association_min_px)
        && Numeric::IsPositive(c.min_size_ratio) && c.min_size_ratio <= 1.0F
        && Numeric::IsFraction(c.min_color_ratio) && Numeric::IsPositive(c.max_lab_distance);
}

inline float Association::Cost(
    const Target& value, const Target& predicted, const Target& reference,
    const Config& c) noexcept {
    if (!value.valid || !predicted.valid || !reference.valid || value.color != reference.color
        || reference.bounds.empty())
        return kInvalidCost;
    const float wr = static_cast<float>(value.bounds.width) / static_cast<float>(reference.bounds.width);
    const float hr = static_cast<float>(value.bounds.height) / static_cast<float>(reference.bounds.height);
    const float low = std::min(value.color_quality, reference.color_quality);
    const float high = std::max(value.color_quality, reference.color_quality);
    const float lab_distance = Lab::distance(value.lab, reference.lab);
    const float minimum = c.min_size_ratio;
    if (wr < minimum || wr > 1.0F / minimum || hr < minimum || hr > 1.0F / minimum
        || low < c.min_color_ratio * high || lab_distance > c.max_lab_distance)
        return kInvalidCost;
    const float radius = std::max(
        c.association_min_px,
        c.association_k * static_cast<float>(std::max(reference.bounds.width, reference.bounds.height)));
    const float dx = value.center.x - predicted.center.x, dy = value.center.y - predicted.center.y;
    const float position = (dx * dx + dy * dy) / (radius * radius);
    if (!(position <= 1.0F))
        return kInvalidCost;
    return position + 0.1F * (std::fabs(1.0F - wr) + std::fabs(1.0F - hr))
         + 0.1F * lab_distance / c.max_lab_distance;
}

inline bool Association::SameBars(const Target& value, const Target& reference, float tolerance) noexcept {
    if (!value.valid || !reference.valid)
        return false;
    if (!value.has_bars || !reference.has_bars)
        return true;
    const auto squared = [](Point p, Point q) {
        return (p.x - q.x) * (p.x - q.x) + (p.y - q.y) * (p.y - q.y);
    };
    const auto& [a, b] = value.bars;
    const auto& [old_a, old_b] = reference.bars;
    const float direct = std::max(squared(a, old_a), squared(b, old_b));
    const float reverse = std::max(squared(a, old_b), squared(b, old_a));
    return std::min(direct, reverse) <= tolerance * tolerance;
}

inline bool Light::ValidConfig() const noexcept {
    const auto& c = config_;
    return c.colors != 0 && (c.colors & ~kAllColors) == 0 && c.min_area > 0
        && c.far_area_threshold > 0 && c.far_size_px > 0 && c.search_step > 0
        && c.search_step <= 8 && c.confirm_frames > 0 && c.far_confirm_frames > 0
        && Numeric::IsPositive(c.far_jump_k) && c.far_jump_min_px > 0
        && Numeric::IsFraction(c.min_fill) && Numeric::IsFraction(c.min_circularity)
        && std::isfinite(c.circularity_weight) && c.circularity_weight >= 0.0F
        && Numeric::IsPositive(c.aspect_min) && Numeric::IsPositive(c.aspect_max)
        && c.aspect_min <= c.aspect_max && Numeric::IsPositive(c.max_area_fraction)
        && c.max_area_fraction <= 1.0F;
}

inline Light::Rejection Light::Check(const Blob& blob, std::uint64_t frame_area) const noexcept {
    if (blob.area < config_.min_area)
        return Rejection::kSmall;
    if (static_cast<double>(blob.area) > static_cast<double>(frame_area) * config_.max_area_fraction)
        return Rejection::kArea;
    // Small / far lamps must pass circularity as well; it is corrected for pixel aspect.
    if (blob.circularity < config_.min_circularity)
        return Rejection::kCircularity;
    const bool far = blob.area < config_.far_area_threshold
                  || std::max(blob.bounds.width, blob.bounds.height) < config_.far_size_px;
    if (!far) {
        if (blob.fill < config_.min_fill)
            return Rejection::kFill;
        if (blob.aspect < config_.aspect_min || blob.aspect > config_.aspect_max)
            return Rejection::kAspect;
    }
    return Rejection::kNone;
}

inline float Light::Score(const Blob& blob) const noexcept {
    const float roundness = std::max(0.05F, blob.circularity);
    return static_cast<float>(blob.area) * std::pow(roundness, config_.circularity_weight)
         * std::max(0.05F, blob.color_quality);
}

inline bool Light::Far(const Target& target) const noexcept {
    return target.area < config_.far_area_threshold
        || std::max(target.bounds.width, target.bounds.height) < config_.far_size_px;
}

inline Target Light::ToTarget(const Blob& blob) noexcept {
    Target target{};
    target.valid = true;
    target.center = blob.center;
    target.bounds = blob.bounds;
    target.area = blob.area;
    target.radius = std::sqrt(static_cast<float>(blob.area) / kPi);
    target.quality = blob.color_quality * blob.circularity * (blob.clipped ? 0.25F : 1.0F);
    target.clipped = blob.clipped;
    target.color = blob.color;
    target.lab = blob.lab;
    target.color_quality = blob.color_quality;
    target.circularity = blob.circularity;
    return target;
}

inline bool Armor::ValidConfig() const noexcept {
    const auto& c = config_;
    const std::array positive{
        c.length_min_k, c.length_max_k,   c.tiny_px,         c.aspect_min,
        c.gap_max_k,    c.diagonal_min_sin, c.window_width_k, c.window_height_k,
        c.span_min_k,   c.span_max_k,     c.association_k,   c.association_min_px,
        c.max_lab_distance, c.parallel_deg};
    return c.colors != 0 && (c.colors & ~kAllColors) == 0
        && std::all_of(positive.begin(), positive.end(), Numeric::IsPositive)
        && c.length_floor > 0 && c.area_floor > 0 && c.length_min_k <= c.length_max_k
        && c.span_min_k <= c.span_max_k && c.diagonal_min_sin <= 1.0F
        && c.plate_up_lo_pct <= c.plate_up_hi_pct && c.plate_offx_pct > 0 && c.track_hold > 0
        && c.confirm_frames > 0 && Numeric::IsFraction(c.fill_min)
        && Numeric::IsFraction(c.thickness_ratio) && Numeric::IsFraction(c.length_ratio)
        && Numeric::IsFraction(c.overlap) && Numeric::IsFraction(c.max_gap_color_fraction)
        && std::isfinite(c.window_gap_k) && c.window_gap_k >= 0.0F
        && std::isfinite(c.border_penalty) && c.border_penalty >= 0.0F
        && std::isfinite(c.flat_deg) && c.flat_deg >= 0.0F && c.flat_deg <= 45.0F
        && c.parallel_deg < 90.0F;
}

inline Rect Armor::SearchWindow(
    const Config& c, const Target& light, std::uint32_t width, std::uint32_t height) noexcept {
    if (!light.valid || !Numeric::IsPositive(light.radius))
        return {};
    const float diameter = 2.0F * light.radius;
    const float w = c.window_width_k * diameter, h = c.window_height_k * diameter;
    return Rect::Clip(
        light.center.x - w * 0.5F, light.center.y - light.radius - c.window_gap_k * diameter - h,
        w, h, width, height);
}

inline bool Armor::MakeBar(const Blob& blob, float scale, Bar& bar) const noexcept {
    // Bars are filled rectangles; lamp circularity is never a bar gate.
    const auto& c = config_;
    const float minimum = std::max(static_cast<float>(c.length_floor), std::floor(c.length_min_k * scale));
    const float maximum = std::max(minimum, std::floor(c.length_max_k * scale));
    if (static_cast<float>(blob.area) < std::max(static_cast<float>(c.area_floor), std::floor(minimum * 0.5F)))
        return false;
    // Tiny bars may relax the scale-dependent length, but must stay rectangular.
    if (static_cast<float>(std::max(blob.bounds.width, blob.bounds.height)) >= c.tiny_px
        && (blob.length < minimum || blob.length > maximum))
        return false;
    if (blob.length < c.aspect_min * blob.thickness || blob.oriented_fill < c.fill_min)
        return false;
    Point axis = blob.axis;
    const bool vertical = std::fabs(axis.y) >= std::fabs(axis.x);
    if ((vertical && axis.y < 0.0F) || (!vertical && axis.x < 0.0F))
        axis = {-axis.x, -axis.y};
    const float skew = std::atan2(
        std::min(std::fabs(axis.x), std::fabs(axis.y)), std::max(std::fabs(axis.x), std::fabs(axis.y)))
        * 180.0F / kPi;
    float span = std::max(0.0F, blob.length - 1.0F);
    if (skew <= c.flat_deg) {
        axis = vertical ? Point{0.0F, 1.0F} : Point{1.0F, 0.0F};
        span = static_cast<float>((vertical ? blob.bounds.height : blob.bounds.width) - 1U);
    }
    bar.blob = &blob;
    bar.center = blob.box_center;
    bar.axis = axis;
    bar.length = blob.length;
    bar.thickness = blob.thickness;
    bar.first = {bar.center.x - axis.x * span * 0.5F, bar.center.y - axis.y * span * 0.5F};
    bar.last = {bar.center.x + axis.x * span * 0.5F, bar.center.y + axis.y * span * 0.5F};
    return true;
}

inline bool Armor::PairCenter(const Bar& a, const Bar& b, Point& center) const noexcept {
    // The plate center is the intersection of the endpoint quadrilateral's diagonals.
    const auto cross = [](Point p, Point q) { return static_cast<double>(p.x) * q.y - static_cast<double>(p.y) * q.x; };
    Point b0 = b.first, b1 = b.last;
    if ((a.last.x - a.first.x) * (b1.x - b0.x) + (a.last.y - a.first.y) * (b1.y - b0.y) < 0.0F)
        std::swap(b0, b1);
    const Point u{b1.x - a.first.x, b1.y - a.first.y}, v{b0.x - a.last.x, b0.y - a.last.y};
    const Point offset{a.last.x - a.first.x, a.last.y - a.first.y};
    const double determinant = cross(u, v);
    const double lengths = std::sqrt(
        (static_cast<double>(u.x) * u.x + static_cast<double>(u.y) * u.y)
        * (static_cast<double>(v.x) * v.x + static_cast<double>(v.y) * v.y));
    if (lengths <= 0.0 || std::fabs(determinant) < config_.diagonal_min_sin * lengths)
        return false;
    const double t = cross(offset, v) / determinant, s = cross(offset, u) / determinant;
    if (t < 0.0 || t > 1.0 || s < 0.0 || s > 1.0)
        return false;
    center = {static_cast<float>(a.first.x + t * u.x), static_cast<float>(a.first.y + t * u.y)};
    return std::isfinite(center.x) && std::isfinite(center.y);
}

inline float Armor::GapColorFraction(
    const Bar& a, const Bar& b, float separation, const camera::FrameView& frame,
    const ColorTable& colors) noexcept {
    // Nine samples between the bars, away from both bars and their end caps.
    const float dx = b.center.x - a.center.x, dy = b.center.y - a.center.y;
    const float low = std::min(0.45F, a.thickness * 0.5F / separation);
    const float high = 1.0F - std::min(0.45F, b.thickness * 0.5F / separation);
    const ColorMask bar_color = mask_of(a.blob->color);
    const auto max_x = static_cast<float>(frame.width - 1U), max_y = static_cast<float>(frame.height - 1U);
    unsigned matched = 0;
    for (int row = -1; row <= 1; ++row) {
        const float along = static_cast<float>(row) * std::min(a.length, b.length) * 0.25F;
        for (int col = 1; col <= 3; ++col) {
            const float t = low + (high - low) * static_cast<float>(col) * 0.25F;
            const auto x = static_cast<std::uint32_t>(
                std::clamp(std::nearbyint(a.center.x + dx * t + a.axis.x * along), 0.0F, max_x));
            const auto y = static_cast<std::uint32_t>(
                std::clamp(std::nearbyint(a.center.y + dy * t + a.axis.y * along), 0.0F, max_y));
            if ((colors.classify(ColorTable::Pixel(frame, frame.row(y), x)) & bar_color) != 0)
                ++matched;
        }
    }
    return static_cast<float>(matched) / 9.0F;
}

inline Target Armor::Select(std::span<const Blob> blobs, const Search& search, ScanCounters& counters) const noexcept {
    const auto& c = config_;
    const Target& light = search.light;
    const Target& predicted = search.predicted;
    if (!light.valid || !Numeric::IsPositive(light.radius))
        return {};
    const float scale = 2.0F * light.radius;
    std::array<Bar, 256> bars{};
    std::size_t count = 0;
    for (const auto& blob : blobs) {
        if (count == bars.size())
            break;
        if (predicted.valid) {
            // A tracked plate keeps its bars: candidates must touch the predicted box.
            const float margin = AssociationTolerance(predicted);
            const float px0 = static_cast<float>(predicted.bounds.x) - margin;
            const float py0 = static_cast<float>(predicted.bounds.y) - margin;
            const float px1 = static_cast<float>(predicted.bounds.x + predicted.bounds.width) + margin;
            const float py1 = static_cast<float>(predicted.bounds.y + predicted.bounds.height) + margin;
            const float bx0 = static_cast<float>(blob.bounds.x), by0 = static_cast<float>(blob.bounds.y);
            const float bx1 = bx0 + static_cast<float>(blob.bounds.width);
            const float by1 = by0 + static_cast<float>(blob.bounds.height);
            if (std::min(px1, bx1) - std::max(px0, bx0) <= 0.0F
                || std::min(py1, by1) - std::max(py0, by0) <= 0.0F) {
                ++counters.rejected_association;
                continue;
            }
        }
        if (MakeBar(blob, scale, bars[count]))
            ++count;
        else
            ++counters.rejected_bar_shape;
    }

    const float parallel = std::cos(c.parallel_deg * kPi / 180.0F);
    const float anchor = static_cast<float>(std::max(light.bounds.width, light.bounds.height));
    Target best{};
    float best_score = kInvalidCost;
    for (std::size_t i = 0; i < count; ++i) {
        for (std::size_t j = i + 1; j < count; ++j) {
            const Bar& a = bars[i];
            const Bar& b = bars[j];
            const Blob& ba = *a.blob;
            const Blob& bb = *b.blob;
            if (ba.color != bb.color) {
                ++counters.rejected_pair_color;
                continue;
            }
            const float dot = a.axis.x * b.axis.x + a.axis.y * b.axis.y;
            const float longest = std::max(a.length, b.length), shortest = std::min(a.length, b.length);
            const Point offset{b.center.x - a.center.x, b.center.y - a.center.y};
            const float separation = std::fabs(offset.x * a.axis.y - offset.y * a.axis.x);
            const float along = std::fabs(offset.x * a.axis.x + offset.y * a.axis.y);
            Point center{};
            if (std::fabs(dot) < parallel || shortest < c.length_ratio * longest
                || std::min(a.thickness, b.thickness) < c.thickness_ratio * std::max(a.thickness, b.thickness)
                || (a.length + b.length) * 0.5F - along < c.overlap * shortest
                || separation <= (a.thickness + b.thickness) * 0.5F || separation > c.gap_max_k * longest
                || separation < c.span_min_k * scale || separation > c.span_max_k * scale
                || !PairCenter(a, b, center)) {
                ++counters.rejected_pair_geometry;
                continue;
            }
            const float up = light.center.y - center.y;
            const float off_x = std::fabs(center.x - light.center.x);
            if (up * 100.0F < static_cast<float>(c.plate_up_lo_pct) * anchor
                || up * 100.0F > static_cast<float>(c.plate_up_hi_pct) * anchor
                || off_x * 100.0F > static_cast<float>(c.plate_offx_pct) * anchor) {
                ++counters.rejected_anchor;
                continue;
            }
            const float lab_distance = Lab::distance(ba.lab, bb.lab);
            if (lab_distance > c.max_lab_distance) {
                ++counters.rejected_pair_lab;
                continue;
            }
            const float gap = GapColorFraction(a, b, separation, search.frame, search.colors);
            if (gap > c.max_gap_color_fraction) {
                ++counters.rejected_gap;
                continue;
            }
            const float similarity = std::max(0.0F, 1.0F - lab_distance / c.max_lab_distance);
            Target target{};
            target.valid = true;
            target.center = center;
            target.bounds = ba.bounds.unite(bb.bounds);
            target.area = ba.area + bb.area;
            target.radius = std::sqrt(static_cast<float>(target.area) / kPi);
            target.clipped = ba.clipped || bb.clipped;
            target.color = ba.color;
            target.color_quality = std::min(ba.color_quality, bb.color_quality);
            target.quality = target.color_quality * (0.5F + 0.5F * similarity) * (1.0F - gap)
                           * (target.clipped ? 0.25F : 1.0F);
            target.lab = {(ba.lab.l + bb.lab.l) * 0.5F, (ba.lab.a + bb.lab.a) * 0.5F,
                          (ba.lab.b + bb.lab.b) * 0.5F};
            target.has_bars = true;
            target.bars = {a.center, b.center};
            target.bar_lab_distance = lab_distance;
            target.gap_color_fraction = gap;
            float score = ((longest - shortest) + along) * 100.0F / longest
                        + (1.0F - similarity) * 25.0F + gap * 25.0F
                        + c.border_penalty * static_cast<float>(int{ba.clipped} + int{bb.clipped});
            if (predicted.valid) {
                const float tolerance = std::max(c.association_min_px, c.association_k * longest);
                const float change = (center.x - predicted.center.x) * (center.x - predicted.center.x)
                                   + (center.y - predicted.center.y) * (center.y - predicted.center.y);
                if (change > tolerance * tolerance
                    || !Association::SameBars(target, predicted, tolerance)
                    || !std::isfinite(Association::Cost(target, predicted, search.reference, search.association))) {
                    ++counters.rejected_association;
                    continue;
                }
                score += 100.0F * change / (tolerance * tolerance);
            }
            if (score < best_score || (score == best_score && target.area > best.area)) {
                best = target;
                best_score = score;
            }
        }
    }
    return best;
}

} // namespace dart::detection