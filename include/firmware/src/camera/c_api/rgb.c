#include "camera/c_api/rgb.h"

#include <stddef.h>
#include <stdint.h>

static void pack_row(const uint8_t* src, uint16_t* dst, size_t pixels) {
#if defined(__riscv_vector)
    /* CanMV's RVV loop: segment-load R/G/B planes, widen, shift and merge. */
    while (pixels > 0) {
        size_t vl;
        __asm__ volatile(
            "vsetvli   %0, %3, e8, m1, ta, ma\n\t"
            "vlseg3e8.v v0, (%1)\n\t"
            "vwaddu.vx v4, v0, x0\n\t"
            "vwaddu.vx v6, v1, x0\n\t"
            "vwaddu.vx v8, v2, x0\n\t"
            "vsetvli   zero, zero, e16, m2, ta, ma\n\t"
            "vsrl.vi   v4, v4, 3\n\t"
            "vsll.vi   v4, v4, 11\n\t"
            "vsrl.vi   v6, v6, 2\n\t"
            "vsll.vi   v6, v6, 5\n\t"
            "vsrl.vi   v8, v8, 3\n\t"
            "vor.vv    v4, v4, v6\n\t"
            "vor.vv    v4, v4, v8\n\t"
            "vse16.v   v4, (%2)\n\t"
            : "=&r"(vl)
            : "r"(src), "r"(dst), "r"(pixels)
            : "v0", "v1", "v2", "v4", "v5", "v6", "v7", "v8", "v9", "memory");
        src += vl * 3u;
        dst += vl;
        pixels -= vl;
    }
#else
    for (size_t i = 0; i < pixels; ++i, src += 3) {
        dst[i] = (uint16_t)(((src[0] & 0xf8u) << 8) | ((src[1] & 0xfcu) << 3) | (src[2] >> 3));
    }
#endif
}

int dart_camera_rgb888_to_rgb565(
    const uint8_t* rgb, size_t rgb_bytes, uint32_t width, uint32_t height, uint32_t src_stride,
    uint16_t* rgb565, size_t rgb565_bytes) {
    const uint64_t row_bytes = (uint64_t)width * 3u;
    if (rgb == NULL || rgb565 == NULL || width == 0u || height == 0u || src_stride < row_bytes
        || (uint64_t)src_stride * (height - 1u) + row_bytes > rgb_bytes
        || (uint64_t)width * height * 2u > rgb565_bytes) {
        return -1;
    }
    if (src_stride == row_bytes) {
        pack_row(rgb, rgb565, (size_t)width * height);
        return 0;
    }
    for (uint32_t y = 0; y < height; ++y)
        pack_row(rgb + (size_t)y * src_stride, rgb565 + (size_t)y * width, width);
    return 0;
}
