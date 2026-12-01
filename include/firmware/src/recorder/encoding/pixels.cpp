#include "recorder/encoding/pixels.hpp"

#include <cstring>

#if defined(__riscv_vector)
# include <riscv_vector.h>
#endif

namespace dart::recorder::pixels {

struct Rgb {
    int r, g, b;
};

static Rgb expand(const std::byte* pixel) noexcept {
    const auto value = static_cast<unsigned>(std::to_integer<unsigned>(pixel[0])
                                             | (std::to_integer<unsigned>(pixel[1]) << 8U));
    const unsigned r = (value >> 8U) & 0xF8U, g = (value >> 3U) & 0xFCU, b = (value << 3U) & 0xF8U;
    return {static_cast<int>(r | (r >> 5U)), static_cast<int>(g | (g >> 6U)),
            static_cast<int>(b | (b >> 5U))};
}

/* RGB888（VICAP 原始帧）逐像素展开。 */
static Rgb expand888(const std::byte* pixel) noexcept {
    return {std::to_integer<int>(pixel[0]), std::to_integer<int>(pixel[1]),
            std::to_integer<int>(pixel[2])};
}

static std::uint8_t clamp8(int value) noexcept {
    return static_cast<std::uint8_t>(value < 0 ? 0 : (value > 255 ? 255 : value));
}

static std::uint8_t limited_y(const Rgb& c) noexcept {
    return clamp8(((66 * c.r + 129 * c.g + 25 * c.b + 128) >> 8) + 16);
}

#if defined(__riscv_vector)
// RVV versions of the scalar formulas below, bit-identical to them. This
// toolchain (GCC 12, T-Head) provides the unprefixed intrinsic API; RVV values
// cannot be aggregate members, so each channel has its own helper. Rows of a
// valid RGB565 view are 2-byte aligned: camera slots are dense even-width rows.
static vuint16m2_t red_rvv(vuint16m2_t p, std::size_t vl) noexcept {
    return vor_vv_u16m2(vand_vx_u16m2(vsrl_vx_u16m2(p, 8, vl), 0xF8, vl), vsrl_vx_u16m2(p, 13, vl), vl);
}
static vuint16m2_t green_rvv(vuint16m2_t p, std::size_t vl) noexcept {
    return vor_vv_u16m2(vand_vx_u16m2(vsrl_vx_u16m2(p, 3, vl), 0xFC, vl),
                        vand_vx_u16m2(vsrl_vx_u16m2(p, 9, vl), 0x3, vl), vl);
}
static vuint16m2_t blue_rvv(vuint16m2_t p, std::size_t vl) noexcept {
    return vor_vv_u16m2(vand_vx_u16m2(vsll_vx_u16m2(p, 3, vl), 0xF8, vl),
                        vand_vx_u16m2(vsrl_vx_u16m2(p, 2, vl), 0x7, vl), vl);
}

// ((66R + 129G + 25B + 128) >> 8) + 16; the sum stays below 2^16.
static vuint8m1_t limited_y_rvv(vuint16m2_t r, vuint16m2_t g, vuint16m2_t b, std::size_t vl) noexcept {
    vuint16m2_t sum = vmul_vx_u16m2(r, 66, vl);
    sum = vmacc_vx_u16m2(sum, 129, g, vl);
    sum = vmacc_vx_u16m2(sum, 25, b, vl);
    sum = vadd_vx_u16m2(sum, 128, vl);
    return vadd_vx_u8m1(vnsrl_wx_u8m1(sum, 8, vl), 16, vl);
}

// ((kr R + kg G + kb B + 128) >> 8) + 128 with |sum| < 2^15; result 16..240.
static vuint8m1_t chroma_rvv(vint16m2_t r, vint16m2_t g, vint16m2_t b, std::int16_t kr,
                             std::int16_t kg, std::int16_t kb, std::size_t vl) noexcept {
    vint16m2_t sum = vmul_vx_i16m2(r, kr, vl);
    sum = vmacc_vx_i16m2(sum, kg, g, vl);
    sum = vmacc_vx_i16m2(sum, kb, b, vl);
    sum = vadd_vx_i16m2(vsra_vx_i16m2(vadd_vx_i16m2(sum, 128, vl), 8, vl), 128, vl);
    return vnsrl_wx_u8m1(vreinterpret_v_i16m2_u16m2(sum), 0, vl);
}

// (sum + 2) >> 2 of four channel values, as signed 16-bit.
static vint16m2_t mean4_rvv(vuint16m2_t sum, std::size_t vl) noexcept {
    return vreinterpret_v_u16m2_i16m2(vsrl_vx_u16m2(vadd_vx_u16m2(sum, 2, vl), 2, vl));
}

static void luma_row_rvv(const std::uint16_t* row, std::uint8_t* out, std::size_t pixels) noexcept {
    while (pixels > 0) {
        const std::size_t vl = vsetvl_e16m2(pixels);
        const vuint16m2_t p = vle16_v_u16m2(row, vl);
        vuint16m2_t sum = vmul_vx_u16m2(red_rvv(p, vl), 38, vl);
        sum = vmacc_vx_u16m2(sum, 75, green_rvv(p, vl), vl);
        sum = vmacc_vx_u16m2(sum, 15, blue_rvv(p, vl), vl);
        vse8_v_u8m1(out, vnsrl_wx_u8m1(sum, 7, vl), vl);
        row += vl;
        out += vl;
        pixels -= vl;
    }
}

// Two rows of `pairs` horizontal pixel pairs: Y for each pixel, one Cb/Cr pair per 2x2 block.
static void nv12_rows_rvv(const std::uint16_t* top, const std::uint16_t* bottom, std::uint8_t* y0,
                          std::uint8_t* y1, std::uint8_t* uv, std::size_t pairs) noexcept {
    while (pairs > 0) {
        const std::size_t vl = vsetvl_e16m2(pairs);
        vuint16m2_t even, odd;
        vlseg2e16_v_u16m2(&even, &odd, top, vl);
        vuint16m2_t r = red_rvv(even, vl), g = green_rvv(even, vl), b = blue_rvv(even, vl);
        vuint16m2_t rs = r, gs = g, bs = b;
        const vuint8m1_t ya = limited_y_rvv(r, g, b, vl);
        r = red_rvv(odd, vl);
        g = green_rvv(odd, vl);
        b = blue_rvv(odd, vl);
        rs = vadd_vv_u16m2(rs, r, vl);
        gs = vadd_vv_u16m2(gs, g, vl);
        bs = vadd_vv_u16m2(bs, b, vl);
        vsseg2e8_v_u8m1(y0, ya, limited_y_rvv(r, g, b, vl), vl);

        vlseg2e16_v_u16m2(&even, &odd, bottom, vl);
        r = red_rvv(even, vl);
        g = green_rvv(even, vl);
        b = blue_rvv(even, vl);
        rs = vadd_vv_u16m2(rs, r, vl);
        gs = vadd_vv_u16m2(gs, g, vl);
        bs = vadd_vv_u16m2(bs, b, vl);
        const vuint8m1_t yc = limited_y_rvv(r, g, b, vl);
        r = red_rvv(odd, vl);
        g = green_rvv(odd, vl);
        b = blue_rvv(odd, vl);
        rs = vadd_vv_u16m2(rs, r, vl);
        gs = vadd_vv_u16m2(gs, g, vl);
        bs = vadd_vv_u16m2(bs, b, vl);
        vsseg2e8_v_u8m1(y1, yc, limited_y_rvv(r, g, b, vl), vl);

        const vint16m2_t rm = mean4_rvv(rs, vl), gm = mean4_rvv(gs, vl), bm = mean4_rvv(bs, vl);
        vsseg2e8_v_u8m1(uv, chroma_rvv(rm, gm, bm, -38, -74, 112, vl),
                        chroma_rvv(rm, gm, bm, 112, -94, -18, vl), vl);
        top += 2U * vl;
        bottom += 2U * vl;
        y0 += 2U * vl;
        y1 += 2U * vl;
        uv += 2U * vl;
        pairs -= vl;
    }
}

static const std::uint16_t* words(const std::byte* row) noexcept {
    return reinterpret_cast<const std::uint16_t*>(static_cast<const void*>(row));
}

static bool aligned(const camera::FrameView& view) noexcept {
    return (reinterpret_cast<std::uintptr_t>(view.pixels.data()) & 1U) == 0U && (view.stride & 1U) == 0U;
}
#endif

void to_luma(const camera::FrameView& view, std::byte* luma) noexcept {
    for (std::uint32_t y = 0; y < view.height; ++y) {
        const auto* row = view.row(y);
        auto* out = luma + static_cast<std::size_t>(y) * view.width;
        if (view.format == camera::PixelFormat::kY8) {
            std::memcpy(out, row, view.width);
            continue;
        }
        if (view.format == camera::PixelFormat::kRgb888) {
            for (std::uint32_t x = 0; x < view.width; ++x) {
                const Rgb c = expand888(row + 3U * x);
                out[x] = std::byte(static_cast<std::uint8_t>((c.r * 38 + c.g * 75 + c.b * 15) >> 7));
            }
            continue;
        }
#if defined(__riscv_vector)
        if (aligned(view)) {
            luma_row_rvv(words(row), reinterpret_cast<std::uint8_t*>(out), view.width);
            continue;
        }
#endif
        for (std::uint32_t x = 0; x < view.width; ++x) {
            const Rgb c = expand(row + 2U * x);
            out[x] = std::byte(static_cast<std::uint8_t>((c.r * 38 + c.g * 75 + c.b * 15) >> 7));
        }
    }
}

void to_nv12(const camera::FrameView& view, std::uint8_t* y_plane, std::uint32_t y_stride,
             std::uint8_t* uv_plane, std::uint32_t uv_stride) noexcept {
    for (std::uint32_t y = 0; y < view.height; y += 2U) {
        const auto* top = view.row(y);
        const auto* bottom = view.row(y + 1U);
        auto* y0 = y_plane + static_cast<std::size_t>(y) * y_stride;
        auto* y1 = y0 + y_stride;
        auto* uv = uv_plane + static_cast<std::size_t>(y / 2U) * uv_stride;
        if (view.format == camera::PixelFormat::kY8) {
            std::memcpy(y0, top, view.width);
            std::memcpy(y1, bottom, view.width);
            std::memset(uv, 128, view.width);
            continue;
        }
        if (view.format == camera::PixelFormat::kRgb888) {
            for (std::uint32_t x = 0; x < view.width; x += 2U) {
                const Rgb a = expand888(top + 3U * x), b = expand888(top + 3U * (x + 1U));
                const Rgb c = expand888(bottom + 3U * x), d = expand888(bottom + 3U * (x + 1U));
                y0[x] = limited_y(a);
                y0[x + 1U] = limited_y(b);
                y1[x] = limited_y(c);
                y1[x + 1U] = limited_y(d);
                const int r = (a.r + b.r + c.r + d.r + 2) >> 2;
                const int g = (a.g + b.g + c.g + d.g + 2) >> 2;
                const int bl = (a.b + b.b + c.b + d.b + 2) >> 2;
                uv[x] = clamp8(((-38 * r - 74 * g + 112 * bl + 128) >> 8) + 128);
                uv[x + 1U] = clamp8(((112 * r - 94 * g - 18 * bl + 128) >> 8) + 128);
            }
            continue;
        }
#if defined(__riscv_vector)
        if (aligned(view)) {
            nv12_rows_rvv(words(top), words(bottom), y0, y1, uv, view.width / 2U);
            continue;
        }
#endif
        for (std::uint32_t x = 0; x < view.width; x += 2U) {
            const Rgb a = expand(top + 2U * x), b = expand(top + 2U * x + 2U);
            const Rgb c = expand(bottom + 2U * x), d = expand(bottom + 2U * x + 2U);
            y0[x] = limited_y(a);
            y0[x + 1U] = limited_y(b);
            y1[x] = limited_y(c);
            y1[x + 1U] = limited_y(d);
            const int r = (a.r + b.r + c.r + d.r + 2) >> 2;
            const int g = (a.g + b.g + c.g + d.g + 2) >> 2;
            const int bl = (a.b + b.b + c.b + d.b + 2) >> 2;
            uv[x] = clamp8(((-38 * r - 74 * g + 112 * bl + 128) >> 8) + 128);
            uv[x + 1U] = clamp8(((112 * r - 94 * g - 18 * bl + 128) >> 8) + 128);
        }
    }
}

} // namespace dart::recorder::pixels
