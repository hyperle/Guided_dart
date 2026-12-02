#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <algorithm>
#include <new>

/* `camera::WhiteBalance` / `camera::FrameView` / `PixelFormat` 的唯一定义都在相机契约里，
 * 这里只引用不重定义：同名的第二份定义会让包含两条头文件的 TU 直接编译失败。 */
#include "camera/interface.hpp"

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

// Per-pixel color evidence. Prepare() fills two lookup tables and the frame
// path only reads them.
//
// 掩码表按 **RGB444**（12 bit）索引，4096 × 1 B = 4 KiB，正好驻留 L1。
// 板上实测（2026-11-30，1080×1280 RGB888，全图 step=2）：按 RGB565 的 16 bit
// 索引查 64 KiB 表时，全帧扫描 11.5 ms/帧（远超声振 8.33 ms 的帧周期），
// 瓶颈就是每像素一次 64 KiB 随机查表（L1 命中率极低）；同一份代码改用
// 4 KiB 表后每像素只需一次 L1 命中。
//
// 代价是颜色量化到每通道 4 bit：表项取桶中心（r4<<4|8）的 Lab 做判定。
// 阈值取的是 LED 灯条的宽色域，4 bit 量化不会改变"这是不是绿色灯"的判断。
class ColorTable {
public:
    static constexpr std::uint32_t kIndexBits = 12U;
    static constexpr std::uint32_t kIndexCount = 1U << kIndexBits;
    struct Config {
        // A blob's mean Lab needs at least this sqrt(a*a + b*b); white
        // highlights pass most L ranges but are no evidence of a color.
        float min_chroma = 10.0F;
        /* 480x640 实拍调参得到的初始值（那一版相机 AWB 是开的）。当前 ISP 走固定
         * CManualWb、识别侧白平衡为中性，所以这套阈值只对应"ISP 原始色偏"；
         * 重新标定白平衡、换镜头/光源或改曝光后必须重测，见 detector/README.md。 */
        std::array<LabRange, kColorCount> ranges{{
            {56, 96, -83, -43, 7, 47},  // green
            {15, 100, 20, 127, 0, 127}, // red
            {50, 80, -20, 10, -70, 10}, // blue
        }};
    };

    static bool ValidConfig(const Config& config) noexcept;
    /* 按固定白平衡增益建表：先把桶中心 RGB 缩放到等效中性，再换算 Lab。
     * 校正因此是零成本的（表只建一次），识别看到的是"已白平衡"的颜色。 */
    bool Prepare(const Config& config, const camera::WhiteBalance& white = {}) noexcept;
    bool prepared() const noexcept { return masks_ != nullptr; }

    /* RGB888 → RGB444 掩码索引。热路径用的就是这个算术，不含查表。 */
    static std::uint32_t index888(unsigned r, unsigned g, unsigned b) noexcept {
        return ((r >> 4U) << 8U) | ((g >> 4U) << 4U) | (b >> 4U);
    }
    /* RGB565 → 同一索引（与 5/6/5 位的高 4 位一致）。 */
    static std::uint32_t index565(std::uint16_t pixel) noexcept {
        const unsigned r5 = (pixel >> 11U) & 0x1FU, g6 = (pixel >> 5U) & 0x3FU, b5 = pixel & 0x1FU;
        return ((r5 >> 1U) << 8U) | ((g6 >> 2U) << 4U) | (b5 >> 1U);
    }

    ColorMask classify(std::uint16_t pixel) const noexcept { return masks_[index565(pixel)]; }
    ColorMask classify888(unsigned r, unsigned g, unsigned b) const noexcept {
        return masks_[index888(r, g, b)];
    }
    const std::uint8_t* masks() const noexcept { return masks_.get(); }
    /* Lab 同样按 RGB444 索引：12 KiB，连通域逐像素累加 Lab 时命中 L1。
     * 之前用 16 bit 索引（192 KiB），每像素一次随机查表，是候选一多就慢的
     * 主要原因（板上 1 万个候选时 fill=50 ms/帧）。 */
    const std::int8_t* lab(std::uint16_t pixel) const noexcept {
        return &labs_[index565(pixel) * 3U];
    }
    const std::int8_t* lab888(unsigned r, unsigned g, unsigned b) const noexcept {
        return &labs_[index888(r, g, b) * 3U];
    }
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

    /* RGB888 行（VICAP 原始帧）按 R>>3/G>>2/B>>3 压成 RGB565 查表索引。 */
    static std::uint16_t Rgb888(const std::byte* row, std::uint32_t x) noexcept {
        const auto r = std::to_integer<unsigned>(row[3U * x + 0U]);
        const auto g = std::to_integer<unsigned>(row[3U * x + 1U]);
        const auto b = std::to_integer<unsigned>(row[3U * x + 2U]);
        return static_cast<std::uint16_t>(((r >> 3U) << 11U) | ((g >> 2U) << 5U) | (b >> 3U));
    }

    /* 按帧格式取 RGB565 索引：相机直接交付 RGB888 时省掉一次 CPU 转换。 */
    static std::uint16_t Pixel(
        const camera::FrameView& frame, const std::byte* row, std::uint32_t x) noexcept {
        return frame.format == camera::PixelFormat::kRgb888 ? Rgb888(row, x) : Rgb565(row, x);
    }

private:
    Config config_{};
    std::unique_ptr<ColorMask[]> masks_{}; // RGB444 → 颜色位，4 KiB
    std::unique_ptr<std::int8_t[]> labs_{}; // RGB444 → Lab，12 KiB（仅连通域求均值）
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

inline bool ColorTable::Prepare(const Config& config, const camera::WhiteBalance& white) noexcept {
    if (!masks_)
        masks_.reset(new (std::nothrow) ColorMask[kIndexCount]);
    if (!labs_)
        labs_.reset(new (std::nothrow) std::int8_t[kIndexCount * 3U]);
    if (!masks_ || !labs_) {
        masks_.reset();
        labs_.reset();
        return false;
    }
    config_ = config;
    /* 掩码表与 Lab 表都按 RGB444 索引：每项用桶中心的 RGB888（r4<<4|8）判定。 */
    for (std::uint32_t r4 = 0; r4 < 16U; ++r4) {
        for (std::uint32_t g4 = 0; g4 < 16U; ++g4) {
            for (std::uint32_t b4 = 0; b4 < 16U; ++b4) {
                /* 桶中心的 RGB888 → 固定白平衡 → 再压回 RGB565 供 ToLab 使用。
                 * 白平衡必须在量化成 Lab 之前施加：这样 4 bit 桶与 16 bit 像素
                 * 两条路径看到的是同一个"已校正"颜色。 */
                const auto clamp8 = [](float value) {
                    const float scaled = value < 0.0F ? 0.0F : value;
                    return static_cast<std::uint32_t>(scaled > 255.0F ? 255.0F : scaled + 0.5F);
                };
                const std::uint32_t r8 = clamp8(static_cast<float>((r4 << 4U) | 8U) * white.r);
                const std::uint32_t g8 = clamp8(static_cast<float>((g4 << 4U) | 8U) * white.g);
                const std::uint32_t b8 = clamp8(static_cast<float>((b4 << 4U) | 8U) * white.b);
                const auto lab = ToLab(static_cast<std::uint16_t>(
                    ((r8 >> 3U) << 11U) | ((g8 >> 2U) << 5U) | (b8 >> 3U)));
                const Lab value{static_cast<float>(lab[0]), static_cast<float>(lab[1]),
                                static_cast<float>(lab[2])};
                ColorMask mask = 0;
                for (std::size_t color = 0; color < kColorCount; ++color)
                    if (config_.ranges[color].contains(value))
                        mask |= static_cast<ColorMask>(1U << color);
                const std::uint32_t index = (r4 << 8U) | (g4 << 4U) | b4;
                masks_[index] = mask;
                std::copy(lab.begin(), lab.end(), &labs_[index * 3U]);
            }
        }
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