#ifndef DART_CAMERA_RGB_H
#define DART_CAMERA_RGB_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Pack ISP RGB888 rows (bytes R, G, B per pixel) into dense little-endian
 * RGB565 words by truncation: R[7:3] -> 15..11, G[7:2] -> 10..5, B[7:3] -> 4..0.
 * This is bit-identical to the CanMV/OpenMV cvt_565 conversion that produced
 * the frames the detector thresholds were tuned on. Rows of the source may be
 * padded (src_stride bytes); the output has exactly width words per row.
 * Input and output must not overlap. Returns 0, or -1 for invalid geometry.
 */
int dart_camera_rgb888_to_rgb565(
    const uint8_t* rgb, size_t rgb_bytes, uint32_t width, uint32_t height, uint32_t src_stride,
    uint16_t* rgb565, size_t rgb565_bytes);

#ifdef __cplusplus
}
#endif
#endif
