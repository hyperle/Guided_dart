#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "camera/c_api/rgb.h"

/* CanMV/OpenMV COLOR_R8_G8_B8_TO_RGB565, the reference the detector was tuned on. */
static uint16_t reference(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xf8u) << 8) | ((g & 0xfcu) << 3) | (b >> 3));
}

enum { WIDTH = 37, HEIGHT = 3, PITCH = 48 * 3 };

int main(void) {
    uint8_t rgb[PITCH * HEIGHT];
    uint16_t out[WIDTH * HEIGHT];
    /* Byte order R, G, B; every value of each channel appears; poison padding. */
    memset(rgb, 0xa5, sizeof(rgb));
    for (uint32_t y = 0; y < HEIGHT; ++y) {
        for (uint32_t x = 0; x < WIDTH; ++x) {
            uint8_t* p = rgb + y * PITCH + x * 3u;
            p[0] = (uint8_t)(x * 7u + y * 85u);
            p[1] = (uint8_t)(x * 13u + y * 3u);
            p[2] = (uint8_t)(255u - x * 5u - y);
        }
    }
    memset(out, 0, sizeof(out));
    assert(dart_camera_rgb888_to_rgb565(rgb, sizeof(rgb), WIDTH, HEIGHT, PITCH, out, sizeof(out)) == 0);
    for (uint32_t y = 0; y < HEIGHT; ++y) {
        for (uint32_t x = 0; x < WIDTH; ++x) {
            const uint8_t* p = rgb + y * PITCH + x * 3u;
            assert(out[y * WIDTH + x] == reference(p[0], p[1], p[2]));
        }
    }
    /* Pure primaries keep their channel: R high bits, B low bits. */
    const uint8_t red[3] = {255, 0, 0}, blue[3] = {0, 0, 255};
    uint16_t one = 0;
    assert(dart_camera_rgb888_to_rgb565(red, 3, 1, 1, 3, &one, 2) == 0 && one == 0xf800u);
    assert(dart_camera_rgb888_to_rgb565(blue, 3, 1, 1, 3, &one, 2) == 0 && one == 0x001fu);

    /* Dense rows take the single-run path and must match the padded result. */
    uint8_t dense[WIDTH * 3 * HEIGHT];
    uint16_t dense_out[WIDTH * HEIGHT];
    for (uint32_t y = 0; y < HEIGHT; ++y)
        memcpy(dense + y * WIDTH * 3u, rgb + y * PITCH, WIDTH * 3u);
    assert(dart_camera_rgb888_to_rgb565(dense, sizeof(dense), WIDTH, HEIGHT, WIDTH * 3, dense_out,
                                        sizeof(dense_out)) == 0);
    assert(memcmp(dense_out, out, sizeof(out)) == 0);

    /* Geometry the buffers cannot hold is rejected. */
    assert(dart_camera_rgb888_to_rgb565(rgb, sizeof(rgb), WIDTH, HEIGHT, WIDTH * 3 - 1, out, sizeof(out)) == -1);
    /* The last row needs no padding, but every one of its pixels. */
    assert(dart_camera_rgb888_to_rgb565(rgb, PITCH * (HEIGHT - 1) + WIDTH * 3, WIDTH, HEIGHT, PITCH, out, sizeof(out)) == 0);
    assert(dart_camera_rgb888_to_rgb565(rgb, PITCH * (HEIGHT - 1) + WIDTH * 3 - 1, WIDTH, HEIGHT, PITCH, out, sizeof(out)) == -1);
    assert(dart_camera_rgb888_to_rgb565(rgb, sizeof(rgb), WIDTH, HEIGHT, PITCH, out, sizeof(out) - 2) == -1);
    assert(dart_camera_rgb888_to_rgb565(NULL, sizeof(rgb), WIDTH, HEIGHT, PITCH, out, sizeof(out)) == -1);
    return 0;
}
