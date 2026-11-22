#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <algorithm>
#include <new>

namespace dart::detection {

// Named color profiles. Masks select several profiles at once, one bit each.
enum class Color : std::uint8_t { kGreen = 0, kRed = 1, kBlue = 2 };
inline constexpr std::size_t kColorCount = 3;
using ColorMask = std::uint8_t;
inline constexpr ColorMask kAllColors = (1U << kColorCount) - 1U;

constexpr ColorMask mask_of(Color color) noexcept {
    return static_cast<ColorMask>(1U << static_cast<unsigned>(color));
}

// CIE Lab in the CanMV/OpenMV convention: L 0..100, a/b -128..127.
struct Lab {
    float l = 0.0F, a = 0.0F, b = 0.0F;

    float chroma() const noexcept { return std::hypot(a, b); }
    static float distance(Lab x, Lab y) noexcept {
        const float dl = x.l - y.l, da = x.a - y.a, db = x.b - y.b;
        return std::sqrt(dl * dl + da * da + db * db);
    }
};

// One inclusive CanMV threshold tuple (L0, L1, a0, a1, b0, b1).
struct LabRange {
    int l_min = 0, l_max = 100, a_min = -128, a_max = 127, b_min = -128, b_max = 127;

    bool valid() const noexcept {
        return 0 <= l_min && l_min <= l_max && l_max <= 100 && -128 <= a_min && a_min <= a_max
            && a_max <= 127 && -128 <= b_min && b_min <= b_max && b_max <= 127;
    }
    bool contains(Lab lab) const noexcept {
        return l_min <= lab.l && lab.l <= l_max && a_min <= lab.a && lab.a <= a_max
            && b_min <= lab.b && lab.b <= b_max;
    }
    // 1 at the interval center, 0 at its boundary or outside.
    float centrality(Lab lab) const noexcept;
};

// Per-pixel color evidence for RGB565 frames. Prepare() fills two lookup
// tables (64 KiB profile masks, 192 KiB Lab values); the frame path only reads.
class ColorTable {
public:
    struct Config {
        // A blob's mean Lab needs at least this sqrt(a*a + b*b); white
        // highlights pass most L ranges but are no evidence of a color.
        float min_chroma = 10.0F;
        // Defaults from the SC132GS AWB 480x640 tuning; calibrate on the target.
        std::array<LabRange, kColorCount> ranges{{
            {56, 96, -83, -43, 7, 47},  // green
            {15, 100, 20, 127, 0, 127}, // red
            {50, 80, -20, 10, -70, 10}, // blue
        }};
    };

    static bool ValidConfig(const Config& config) noexcept;
    // Returns false when the tables cannot be allocated.
    bool Prepare(const Config& config) noexcept;
    bool prepared() const noexcept { return masks_ != nullptr; }

    ColorMask classify(std::uint16_t pixel) const noexcept { return masks_[pixel]; }
    const std::int8_t* lab(std::uint16_t pixel) const noexcept { return &labs_[pixel * 3U]; }
    const Config& config() const noexcept { return config_; }
    const LabRange& range(Color color) const noexcept {
        return config_.ranges[static_cast<std::size_t>(color)];
    }

    // The OpenMV imlib conversion: RGB565 expanded to RGB888, sRGB D65, floored.
    static std::array<std::int8_t, 3> ToLab(std::uint16_t pixel) noexcept;

    static std::uint16_t Rgb565(const std::byte* row, std::uint32_t x) noexcept {
        return static_cast<std::uint16_t>(
            std::to_integer<std::uint16_t>(row[2U * x])
            | std::to_integer<std::uint16_t>(row[2U * x + 1U]) << 8U);
    }

private:
    Config config_{};
    std::unique_ptr<ColorMask[]> masks_{};
    std::unique_ptr<std::int8_t[]> labs_{};
};


inline float LabRange::centrality(Lab lab) const noexcept {
    if (!contains(lab))
        return 0.0F;
    const auto distance = [](float value, int low, int high) {
        const float half = std::max(1.0F, static_cast<float>(high - low) * 0.5F);
        return std::fabs(value - static_cast<float>(low + high) * 0.5F) / half;
    };
    const float worst = std::max({
        distance(lab.l, l_min, l_max), distance(lab.a, a_min, a_max),
        distance(lab.b, b_min, b_max)});
    return 1.0F - std::min(1.0F, worst);
}

inline bool ColorTable::ValidConfig(const Config& config) noexcept {
    return std::isfinite(config.min_chroma) && config.min_chroma >= 0.0F
        && std::all_of(config.ranges.begin(), config.ranges.end(),
                       [](const LabRange& range) { return range.valid(); });
}

inline bool ColorTable::Prepare(const Config& config) noexcept {
    if (!masks_)
        masks_.reset(new (std::nothrow) ColorMask[1U << 16U]);
    if (!labs_)
        labs_.reset(new (std::nothrow) std::int8_t[(1U << 16U) * 3U]);
    if (!masks_ || !labs_) {
        masks_.reset();
        labs_.reset();
        return false;
    }
    config_ = config;
    for (std::uint32_t pixel = 0; pixel < (1U << 16U); ++pixel) {
        const auto lab = ToLab(static_cast<std::uint16_t>(pixel));
        std::copy(lab.begin(), lab.end(), &labs_[pixel * 3U]);
        const Lab value{static_cast<float>(lab[0]), static_cast<float>(lab[1]), static_cast<float>(lab[2])};
        ColorMask mask = 0;
        for (std::size_t color = 0; color < kColorCount; ++color)
            if (config_.ranges[color].contains(value))
                mask |= static_cast<ColorMask>(1U << color);
        masks_[pixel] = mask;
    }
    return true;
}

inline std::array<std::int8_t, 3> ColorTable::ToLab(std::uint16_t pixel) noexcept {
    // Same bit replication as COLOR_RGB565_TO_R8/G8/B8.
    const unsigned r5 = (pixel >> 11U) & 0x1FU, g6 = (pixel >> 5U) & 0x3FU, b5 = pixel & 0x1FU;
    const unsigned r8 = (r5 << 3U) | (r5 >> 2U), g8 = (g6 << 2U) | (g6 >> 4U),
                   b8 = (b5 << 3U) | (b5 >> 2U);
    const auto linear = [](unsigned value) {
        const float c = static_cast<float>(value) / 255.0F;
        return 100.0F * (c > 0.04045F ? std::pow((c + 0.055F) / 1.055F, 2.4F) : c / 12.92F);
    };
    const float r = linear(r8), g = linear(g8), b = linear(b8);
    const auto f = [](float t) { return t > 0.008856F ? std::cbrt(t) : t * 7.787037F + 0.137931F; };
    const float x = f((r * 0.4124F + g * 0.3576F + b * 0.1805F) / 95.047F);
    const float y = f((r * 0.2126F + g * 0.7152F + b * 0.0722F) / 100.0F);
    const float z = f((r * 0.0193F + g * 0.1192F + b * 0.9505F) / 108.883F);
    const auto clamp = [](float value, float low, float high) {
        return static_cast<std::int8_t>(std::clamp(std::floor(value), low, high));
    };
    return {clamp(116.0F * y - 16.0F, 0.0F, 100.0F), clamp(500.0F * (x - y), -128.0F, 127.0F),
            clamp(200.0F * (y - z), -128.0F, 127.0F)};
}

} // namespace dart::detection